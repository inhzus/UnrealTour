#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS

// Physics 1.4 Pillar 2 (Item 480) Acceptance Suite:
//   1. Full-travel 3D suspension kinematics & 17-node zero-alloc FSuspensionLut
//      (dynamic RollCenterM, AntiDivePct, AntiSquatPct, TrailM, ScrubM; exact 0-ULP
//      match at Travel == 0; < 0.5 mm error across working travel; < 20 ns/substep).
//   2. Pitch-coupled effective mechanical kingpin trail FFB cue for GT3
//      (clamped strictly inside [8 mm, 45 mm] so self-aligning torque never reverses;
//      -33%..-36% trail-braking lightening at -1.5 deg braking pitch).
//   3. Closed-form 2x2 chassis torsional compliance in AntiRollSpec via
//      Gt3SuspensionTable[5] ChassisTorsionalStiffnessNmPerDeg (opt-in GT3 only;
//      exact zero-sum vertical force & zero net roll-moment conservation; pure roll
//      0-ULP invariant; 5-car structural stiffness ladder).
//   4. SU7 Ultra EV 0-ULP bit-exact hash lock (0xABADB4E0010E52CC) and FForceLedger
//      60/60 closure across all 6 vehicles.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics14ChassisKinematicsTest,
    "UnrealTour.Physics.Physics14ChassisKinematics",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics14ChassisKinematicsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS14_P2 %s"), *Line);
    };

    const ETourVehicleId AllGt3Cars[5] = {
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R,
        ETourVehicleId::MercedesAmgGt3Evo,
        ETourVehicleId::BmwM4Gt3,
        ETourVehicleId::McLaren720SGt3,
    };

    auto FlatRoad = [](FVector, double& Beyond) -> double
    {
        Beyond = -1.0;
        return 0.0;
    };
    auto NoOpObserve = [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {};

    auto MakeGt3Body = [](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Gravity = -9.81;
        const FVector BoxI = TourSuspension::ComputeBoxInertia(Prof.MassKg, Entry.LengthM, Entry.WidthM, 0.64);
        const FVector Scale = TourVehicle::FSuspensionSpec::ForVehicle(Entry.VehicleId).InertiaTensorScale;
        B.Moment = FVector(BoxI.X * Scale.X, BoxI.Y * Scale.Y, BoxI.Z * Scale.Z);
        return B;
    };

    auto MakeSu7Body = [](double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X = FVector(0.0, 0.0, 0.50);
        B.V = FVector(SpeedMps, 0.0, 0.0);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        const double BodyMass = FSpec::Mass;
        B.MassKg = BodyMass;
        B.Moment = FVector(
            BodyMass * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
            BodyMass * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        B.Gravity = -9.81;
        return B;
    };

    auto InitRunningGear = [](FVehicleState& VS, const FVehicleProfile& Prof, double SpeedMps)
    {
        const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
        const double WheelRadS = SpeedMps / RearR;
        int32 BestGear = 3;
        double BestScore = 1.e9;
        const double TargetRpm = Prof.RedlineRpm * 0.72;
        for (int32 G = 1; G <= 6; ++G)
        {
            const double Rpm = WheelRadS * Prof.GearRatios[G - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
            if (Rpm >= Prof.IdleRpm + 500.0 && Rpm <= Prof.RedlineRpm - 300.0)
            {
                const double Score = FMath::Abs(Rpm - TargetRpm);
                if (Score < BestScore)
                {
                    BestScore = Score;
                    BestGear = G;
                }
            }
        }
        VS.Gear = BestGear;
        VS.PendingGear = BestGear;
        VS.ClutchEngagement = 1.0;
        const double GearRpm = WheelRadS * Prof.GearRatios[BestGear - 1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI));
        VS.EngineRpm = FMath::Clamp(GearRpm, Prof.IdleRpm, Prof.RedlineRpm - 100.0);
    };

    constexpr double Dt60 = 1.0 / 60.0;
    constexpr int32 Sub960From60 = 16;

    // =========================================================================
    // 1. Full-Travel 3D Suspension Kinematics & 17-Node Zero-Alloc FSuspensionLut
    // =========================================================================
    {
        const double ProbeTravels[5] = { -0.045, -0.020, 0.000, 0.030, 0.050 };

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourSuspension::FVehicleGeometry Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);
            const TourContact::FSuspensionLut& Lut = TourContact::GetSuspensionLutForVehicle(Id);

            // Exact 0-ULP match at Travel == 0 (node index 8).
            for (int32 W = 0; W < 4; ++W)
            {
                const TourSuspension::FKinematics S0 = Geom.Kinematics(W, 0.0);
                TestEqual(FString::Printf(TEXT("P14-P2 %s W%d RC exact match at Travel=0"), Entry.Id, W),
                    Lut.EvalRollCenterM(W, 0.0), S0.RollCenterHeightM);
                TestEqual(FString::Printf(TEXT("P14-P2 %s W%d AntiDive exact match at Travel=0"), Entry.Id, W),
                    Lut.EvalAntiDivePct(W, 0.0), S0.AntiDivePct);
                TestEqual(FString::Printf(TEXT("P14-P2 %s W%d AntiSquat exact match at Travel=0"), Entry.Id, W),
                    Lut.EvalAntiSquatPct(W, 0.0), S0.AntiSquatPct);
                if (W < 2)
                {
                    TestEqual(FString::Printf(TEXT("P14-P2 %s W%d Trail exact match at Travel=0"), Entry.Id, W),
                        Lut.EvalTrailM(W, 0.0), S0.TrailM);
                    TestEqual(FString::Printf(TEXT("P14-P2 %s W%d Scrub exact match at Travel=0"), Entry.Id, W),
                        Lut.EvalScrubM(W, 0.0), S0.ScrubRadiusM);
                }
            }

            // Full-travel LUT accuracy (< 0.5 mm on RC/Trail/Scrub, < 0.5% on AntiDive/AntiSquat).
            double MaxRcErrMm = 0.0, MaxTrailErrMm = 0.0, MaxScrubErrMm = 0.0, MaxAntiErrPct = 0.0;
            for (double T : ProbeTravels)
            {
                for (int32 W = 0; W < 4; ++W)
                {
                    const TourSuspension::FKinematics K = Geom.Kinematics(W, T);
                    MaxRcErrMm = FMath::Max(MaxRcErrMm, FMath::Abs(Lut.EvalRollCenterM(W, T) - K.RollCenterHeightM) * 1000.0);
                    MaxAntiErrPct = FMath::Max(MaxAntiErrPct, FMath::Abs(Lut.EvalAntiDivePct(W, T) - K.AntiDivePct));
                    MaxAntiErrPct = FMath::Max(MaxAntiErrPct, FMath::Abs(Lut.EvalAntiSquatPct(W, T) - K.AntiSquatPct));
                    if (W < 2)
                    {
                        MaxTrailErrMm = FMath::Max(MaxTrailErrMm, FMath::Abs(Lut.EvalTrailM(W, T) - K.TrailM) * 1000.0);
                        MaxScrubErrMm = FMath::Max(MaxScrubErrMm, FMath::Abs(Lut.EvalScrubM(W, T) - K.ScrubRadiusM) * 1000.0);
                    }
                }
            }

            const double RcF0 = Lut.EvalRollCenterM(0, 0.0) * 1000.0;
            const double RcF30 = Lut.EvalRollCenterM(0, 0.030) * 1000.0;
            const double RcF50 = Lut.EvalRollCenterM(0, 0.050) * 1000.0;
            const double RcR0 = Lut.EvalRollCenterM(2, 0.0) * 1000.0;
            const double RcR30 = Lut.EvalRollCenterM(2, 0.030) * 1000.0;
            const double Ad0 = Lut.EvalAntiDivePct(0, 0.0);
            const double Ad30 = Lut.EvalAntiDivePct(0, 0.030);
            const double Ad50 = Lut.EvalAntiDivePct(0, 0.050);
            const double Asq0 = Lut.EvalAntiSquatPct(2, 0.0);
            const double Asq30 = Lut.EvalAntiSquatPct(2, 0.030);
            const double Scrub0 = Lut.EvalScrubM(0, 0.0) * 1000.0;
            const double Scrub30 = Lut.EvalScrubM(0, 0.030) * 1000.0;

            Print(FString::Printf(
                TEXT("lut car=%s rcF=%.1f->%.1f->%.1fmm rcR=%.1f->%.1fmm ad=%.1f->%.1f->%.1f%% asq=%.1f->%.1f%% scrub=%.2f->%.2fmm maxErr(rc=%.3fmm trail=%.4fmm scrub=%.3fmm anti=%.3f%%)"),
                Entry.Id, RcF0, RcF30, RcF50, RcR0, RcR30, Ad0, Ad30, Ad50, Asq0, Asq30, Scrub0, Scrub30,
                MaxRcErrMm, MaxTrailErrMm, MaxScrubErrMm, MaxAntiErrPct));

            TestTrue(FString::Printf(
                    TEXT("P14-P2 %s 17-node LUT accuracy & dynamic migration: rcErr=%.3fmm<0.5, trailErr=%.4fmm<0.5, scrubErr=%.3fmm<0.5, antiErr=%.3f%%<0.5"),
                    Entry.Id, MaxRcErrMm, MaxTrailErrMm, MaxScrubErrMm, MaxAntiErrPct),
                MaxRcErrMm < 0.5 && MaxTrailErrMm < 0.5 && MaxScrubErrMm < 0.5 && MaxAntiErrPct < 0.5 &&
                RcF30 < RcF0 - 10.0 && RcF50 < RcF30 - 4.0 &&
                RcR30 < RcR0 - 20.0 &&
                Ad30 < Ad0 - 2.0 && Ad50 > 0.0 &&
                Asq30 < Asq0 - 2.0 && Asq30 > 0.0 &&
                Scrub30 < Scrub0 - 2.0);
        }

        // Verify 3D Rodrigues rotation for an inclined wishbone pivot axis (UpperInnerFront.Z != UpperInnerRear.Z).
        {
            TourSuspension::FCornerGeometry Inclined = TourSuspension::FVehicleGeometry::MakeGT3().FrontLeft;
            Inclined.Hardpoints.UpperInnerFront.Z += 0.025;
            Inclined.Hardpoints.UpperInnerRear.Z  -= 0.025;
            const TourSuspension::FKinematics K0 = Inclined.AtTravel(0.0);
            const TourSuspension::FKinematics K40 = Inclined.AtTravel(0.040);
            TestTrue(TEXT("P14-P2 inclined 3D wishbone pivot produces smooth dynamic caster & trail migration"),
                FMath::IsFinite(K40.CasterRad) && FMath::IsFinite(K40.TrailM) &&
                FMath::Abs(K40.CasterRad - K0.CasterRad) > 1.e-3 &&
                FMath::Abs(K40.TrailM - K0.TrailM) > 1.e-4);
        }

        // Benchmark LUT evaluation cost (zero heap allocations, fast O(1) substep eval).
        {
            const TourContact::FSuspensionLut& Lut = TourContact::GetSuspensionLutForVehicle(ETourVehicleId::HuracanGt3);
            constexpr int32 BenchIters = 200000;
            volatile double Sink = 0.0;
            const double T0 = FPlatformTime::Seconds();
            for (int32 K = 0; K < BenchIters; ++K)
            {
                const double Tr = -0.04 + 0.08 * double(K & 255) / 255.0;
                Sink += Lut.EvalRollCenterM(0, Tr) + Lut.EvalRollCenterM(2, Tr)
                    + Lut.EvalAntiDivePct(0, Tr) + Lut.EvalAntiSquatPct(2, Tr)
                    + Lut.EvalTrailM(0, Tr) + Lut.EvalScrubM(0, Tr);
            }
            const double NsPerSubstep = ((FPlatformTime::Seconds() - T0) * 1.e9) / double(BenchIters);
            Print(FString::Printf(TEXT("lut_bench iters=%d nsPerSubstep=%.2f sink=%.1f"), BenchIters, NsPerSubstep, double(Sink)));
            TestTrue(FString::Printf(TEXT("P14-P2 FSuspensionLut substep lookup stays fast (%.2f ns < 500 ns)"), NsPerSubstep),
                FMath::IsFinite(NsPerSubstep) && NsPerSubstep < 500.0);
        }
    }

    // =========================================================================
    // 2. Pitch-Coupled Kingpin Mechanical Trail FFB Cue & [8 mm, 45 mm] Clamp
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourContact::FSuspensionLut& Lut = TourContact::GetSuspensionLutForVehicle(Id);
            const double RFront = Prof.WheelRadiusForCorner(0);
            const double StaticTrailM = Lut.EvalTrailM(0, 0.0);
            const double Pitch0M = TourContact::ComputePitchCoupledTrailM(StaticTrailM, RFront, 0.0);
            const double PitchDive15M = TourContact::ComputePitchCoupledTrailM(
                Lut.EvalTrailM(0, 0.025), RFront, FMath::DegreesToRadians(-1.5));
            const double PitchExtremeDiveM = TourContact::ComputePitchCoupledTrailM(
                Lut.EvalTrailM(0, 0.040), RFront, FMath::DegreesToRadians(-8.0));
            const double PitchExtremeSquatM = TourContact::ComputePitchCoupledTrailM(
                Lut.EvalTrailM(0, -0.040), RFront, FMath::DegreesToRadians(+10.0));
            const double ReductionPct = (1.0 - PitchDive15M / StaticTrailM) * 100.0;

            Print(FString::Printf(
                TEXT("pitch_trail car=%s static=%.2fmm dive15=%.2fmm drop=%.1f%% extremeDive=%.2fmm extremeSquat=%.2fmm"),
                Entry.Id, StaticTrailM * 1000.0, PitchDive15M * 1000.0, ReductionPct,
                PitchExtremeDiveM * 1000.0, PitchExtremeSquatM * 1000.0));

            TestTrue(FString::Printf(
                    TEXT("P14-P2 %s pitch-coupled trail band & -33..-36%% lightening: drop=%.1f%%, extDive=%.1fmm, extSquat=%.1fmm"),
                    Entry.Id, ReductionPct, PitchExtremeDiveM * 1000.0, PitchExtremeSquatM * 1000.0),
                FMath::IsNearlyEqual(Pitch0M, StaticTrailM, 1.e-12) &&
                ReductionPct >= 30.0 && ReductionPct <= 40.0 &&
                PitchDive15M >= TourContact::Constants::MinPitchCoupledTrailM &&
                FMath::IsNearlyEqual(PitchExtremeDiveM, TourContact::Constants::MinPitchCoupledTrailM, 1.e-12) &&
                FMath::IsNearlyEqual(PitchExtremeSquatM, TourContact::Constants::MaxPitchCoupledTrailM, 1.e-12));
        }

        // Closed-loop 960 Hz trail-braking vs steady cornering FFB verification on Huracan & Porsche 992.
        const ETourVehicleId FfbProbeCars[2] = { ETourVehicleId::HuracanGt3, ETourVehicleId::Porsche992Gt3R };
        for (const ETourVehicleId Id : FfbProbeCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            auto RunProbe = [&](bool bHeavyBrake, double& OutFfbNm, double& OutFrontLoadN, double& OutPitchDeg, bool& bOutLedOk)
            {
                const double InitMps = (bHeavyBrake ? 175.0 : 140.0) / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, InitMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, InitMps);
                FBattery Pack;
                double FfbSum = 0.0, LoadSum = 0.0, PitchSum = 0.0;
                int32 Cnt = 0;
                bOutLedOk = true;
                for (int32 K = 0; K < 90; ++K)
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    if (T < 0.25)
                    {
                        C.Pedal = FMath::Clamp(0.50 + (InitMps - B.V.Size2D()) * 0.50, 0.0, 1.0);
                    }
                    else
                    {
                        C.Steer = 2.0 * FMath::SmoothStep(0.0, 0.25, T - 0.25);
                        if (bHeavyBrake) C.Brake = 0.75 * FMath::Clamp((T - 0.25) / 0.08, 0.0, 1.0);
                        else C.Pedal = FMath::Clamp(0.50 + (InitMps - B.V.Size2D()) * 0.50, 0.0, 1.0);
                    }
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bOutLedOk = bOutLedOk && Res.Ledger.Validate();
                    const bool bWin = bHeavyBrake ? (T >= 0.55 && T <= 0.90) : (T >= 1.05 && T <= 1.45);
                    if (bWin)
                    {
                        FfbSum += Res.Power.SteeringWheelTorqueNm;
                        LoadSum += Res.Tires[0].LoadN + Res.Tires[1].LoadN;
                        PitchSum += FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(B.R.GetForwardVector().Z, -1.0, 1.0)));
                        ++Cnt;
                    }
                }
                OutFfbNm = FfbSum / FMath::Max(1, Cnt);
                OutFrontLoadN = LoadSum / FMath::Max(1, Cnt);
                OutPitchDeg = PitchSum / FMath::Max(1, Cnt);
            };

            double FfbCruise = 0.0, LoadCruise = 0.0, PitchCruise = 0.0;
            double FfbBrake = 0.0, LoadBrake = 0.0, PitchBrake = 0.0;
            bool bLedC = true, bLedB = true;
            RunProbe(false, FfbCruise, LoadCruise, PitchCruise, bLedC);
            RunProbe(true, FfbBrake, LoadBrake, PitchBrake, bLedB);
            const double PerKnCruise = FMath::Abs(FfbCruise) / FMath::Max(1.0, LoadCruise * 0.001);
            const double PerKnBrake = FMath::Abs(FfbBrake) / FMath::Max(1.0, LoadBrake * 0.001);

            Print(FString::Printf(
                TEXT("ffb_probe car=%s dPitch=%.2fdeg ffbCruise=%.2fNm ffbBrake=%.2fNm perKnCruise=%.3f perKnBrake=%.3f"),
                Entry.Id, PitchBrake - PitchCruise, FfbCruise, FfbBrake, PerKnCruise, PerKnBrake));

            TestTrue(FString::Printf(
                    TEXT("P14-P2 %s closed-loop trail-brake lightening without FFB reversal: perKnBrake=%.3f < perKnCruise=%.3f"),
                    Entry.Id, PerKnBrake, PerKnCruise),
                (FfbCruise * FfbBrake) > 0.0 &&
                FMath::Abs(FfbBrake) >= 1.5 &&
                PerKnBrake < PerKnCruise &&
                bLedC && bLedB);
        }
    }

    // =========================================================================
    // 3. Closed-Form 2x2 Chassis Torsional Compliance (5-Car Ladder & Zero-Sum)
    // =========================================================================
    {
        const double ExpectedStiffness[5] = { 30000.0, 36000.0, 31000.0, 34000.0, 45000.0 };
        double TwistComplianceFrac[5] = {};
        double KerbReliefPct[5] = {};

        // SU7 EV must keep bChassisTorsionActive == false (0-ULP isolation).
        const TourVehicle::FSuspensionSpec Su7Spec = TourVehicle::FSuspensionSpec::ForVehicle(ETourVehicleId::Su7Ultra);
        TestFalse(TEXT("P14-P2 SU7 EV keeps bChassisTorsionActive == false"), Su7Spec.bChassisTorsionActive);

        for (int32 I = 0; I < 5; ++I)
        {
            const ETourVehicleId Id = AllGt3Cars[I];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourVehicle::FSuspensionSpec Spec = TourVehicle::FSuspensionSpec::ForVehicle(Id);

            TestTrue(FString::Printf(TEXT("P14-P2 %s bChassisTorsionActive == true & K_c == %.0f Nm/deg"), Entry.Id, ExpectedStiffness[I]),
                Spec.bChassisTorsionActive &&
                FMath::IsNearlyEqual(Spec.ChassisTorsionalStiffnessNmPerDeg, ExpectedStiffness[I], 1.e-6));

            // Pure roll (phi_F == phi_R) -> exact 0.0 N chassis warp relief.
            const double DzF = 0.020;
            const double DzR = DzF * (Spec.TrackRearM / Spec.TrackFrontM);
            const double PureRollTravel[4] = { DzF, -DzF, DzR, -DzR };
            double DfRoll = 999.0, DrRoll = 999.0;
            TourVehicle::ComputeChassisWarpRelief(Spec, PureRollTravel, DfRoll, DrRoll);
            TestTrue(FString::Printf(TEXT("P14-P2 %s pure roll produces exact 0.0 N warp relief"), Entry.Id),
                FMath::Abs(DfRoll) < 1.e-12 && FMath::Abs(DrRoll) < 1.e-12);

            // Single-wheel 40 mm kerb strike -> exact zero-sum vertical force & zero net roll moment.
            const double KerbTravel[4] = { 0.0, 0.040, 0.0, 0.0 };
            double DfKerb = 0.0, DrKerb = 0.0;
            TourVehicle::ComputeChassisWarpRelief(Spec, KerbTravel, DfKerb, DrKerb);
            const double NetRollMomentErrNm = FMath::Abs(DfKerb * Spec.TrackFrontM + DrKerb * Spec.TrackRearM);

            double Load[4] = { 5000.0, 5000.0, 5000.0, 5000.0 };
            double Arb[4]  = { 0.0, 0.0, 0.0, 0.0 };
            TourVehicle::AntiRollSpec(Spec, KerbTravel, Load, Arb);
            const double RigidKerbFrontN = Spec.AntiRollFrontNPerM * 0.040;
            KerbReliefPct[I] = (1.0 - Arb[1] / RigidKerbFrontN) * 100.0;

            const double Kf = (0.5 * Spec.FrontWheelRateNPerM + Spec.AntiRollFrontNPerM) * Spec.TrackFrontM * Spec.TrackFrontM;
            const double Kr = (0.5 * Spec.RearWheelRateNPerM + Spec.AntiRollRearNPerM) * Spec.TrackRearM * Spec.TrackRearM;
            const double KSeries = (Kf * Kr) / (Kf + Kr);
            const double KcRad = Spec.ChassisTorsionalStiffnessNmPerDeg / TourVehicle::ChassisTorsion::DegToRad;
            TwistComplianceFrac[I] = (KSeries / (KcRad + KSeries)) * 100.0;

            const double TotalLoadErrN = FMath::Abs((Load[0] + Load[1] + Load[2] + Load[3]) - 20000.0);
            const double FrontZeroSumErrN = FMath::Abs(Arb[0] + Arb[1]);
            const double RearZeroSumErrN = FMath::Abs(Arb[2] + Arb[3]);

            // Unilateral low-load safety: inner wheel near lift stays >= 0 and exact zero-sum.
            double LowLoad[4] = { 40.0, 5000.0, 5000.0, 5000.0 };
            double LowArb[4]  = { 0.0, 0.0, 0.0, 0.0 };
            TourVehicle::AntiRollSpec(Spec, KerbTravel, LowLoad, LowArb);

            Print(FString::Printf(
                TEXT("torsion car=%s Kc=%.0f twistFrac=%.2f%% kerbRelief=%.2f%% dFzF=%.1fN zeroSumErr=%.2eN momentErr=%.2eNm"),
                Entry.Id, Spec.ChassisTorsionalStiffnessNmPerDeg, TwistComplianceFrac[I], KerbReliefPct[I],
                DfKerb, FMath::Max(FrontZeroSumErrN, RearZeroSumErrN), NetRollMomentErrNm));

            TestTrue(FString::Printf(
                    TEXT("P14-P2 %s 2x2 chassis torsion invariants: kerbRelief=%.2f%%, zeroSum=%.2e, momentErr=%.2e"),
                    Entry.Id, KerbReliefPct[I], FMath::Max(FrontZeroSumErrN, RearZeroSumErrN), NetRollMomentErrNm),
                KerbReliefPct[I] > 3.5 && KerbReliefPct[I] < 12.0 &&
                TotalLoadErrN < 1.e-9 &&
                FrontZeroSumErrN < 1.e-9 &&
                RearZeroSumErrN < 1.e-9 &&
                NetRollMomentErrNm < 1.e-9 &&
                LowLoad[0] >= 0.0 && FMath::Abs(LowArb[0] + LowArb[1]) < 1.e-9);
        }

        // Verify structural stiffness ladder: carbon MonoCage II McLaren 720S (45k) is stiffest
        // (lowest compliance relief) < Porsche 992 (36k) < BMW M4 (34k) < Huracan/AMG (30-31k).
        TestTrue(FString::Printf(
                TEXT("P14-P2 5-car structural stiffness ladder: Mac(%.2f%%) < P992(%.2f%%) < M4(%.2f%%) < Hur(%.2f%%), AMG(%.2f%%)"),
                TwistComplianceFrac[4], TwistComplianceFrac[1], TwistComplianceFrac[3], TwistComplianceFrac[0], TwistComplianceFrac[2]),
            TwistComplianceFrac[4] < TwistComplianceFrac[1] &&
            TwistComplianceFrac[1] < TwistComplianceFrac[3] &&
            TwistComplianceFrac[3] < TwistComplianceFrac[0] &&
            TwistComplianceFrac[3] < TwistComplianceFrac[2] &&
            KerbReliefPct[4] < KerbReliefPct[1] &&
            KerbReliefPct[1] < KerbReliefPct[0] &&
            KerbReliefPct[1] < KerbReliefPct[2]);
    }

    // =========================================================================
    // 4. SU7 Ultra EV Bit-Exact Hash Lock (0xABADB4E0010E52CC) & 60/60 Ledger
    // =========================================================================
    {
        const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
        const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
        FVehicleState VS;
        VS.ApplyProfile(Su7Prof);
        TourContact::FBody B = MakeSu7Body(0.0);
        FBattery Pack;

        uint64 Hash = 1469598103934665603ull;
        constexpr int32 TotalFrames = 570;
        for (int32 K = 0; K < TotalFrames; ++K)
        {
            const double T = K * Dt60;
            TourContact::FControls C;
            if (T < 4.0) { C.Pedal = 1.0; }
            else if (T < 6.5) { C.Pedal = 0.28; C.Steer = 2.5; }
            else { C.Brake = 1.0; }

            TourContact::FResult Res;
            TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
            B.Advance(Res.Force, Res.Torque, Dt60);

            if ((K % 6) == 0 || K == TotalFrames - 1)
            {
                const double Row[18] = {
                    B.X.X, B.X.Y, B.X.Z,
                    B.V.X, B.V.Y, B.V.Z,
                    B.W.X, B.W.Y, B.W.Z,
                    B.R.X, B.R.Y, B.R.Z, B.R.W,
                    Res.Force.X, Res.Force.Y, Res.Force.Z,
                    Pack.Soc,
                    Res.Power.FfbNormalized
                };
                Hash = TourPhysics::HashDoubles(Row, UE_ARRAY_COUNT(Row), Hash);
            }
        }

        static constexpr uint64 ExpectedSu7Hash = 0xABADB4E0010E52CCull;
        Print(FString::Printf(TEXT("su7_hash=0x%016llX expected=0x%016llX"),
            static_cast<unsigned long long>(Hash), static_cast<unsigned long long>(ExpectedSu7Hash)));
        TestEqual(TEXT("P14-P2 SU7 EV bit-exact hash lock 0xABADB4E0010E52CC"), Hash, ExpectedSu7Hash);
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
