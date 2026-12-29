#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeSurface.h"
#include "TourContact.h"
#include "TourHaptics.h"
#include "TourPhysicsCore.h"
#include "TourSurface.h"
#include "TourSurfaceTable.h"
#include "TourTireMF62.h"
#include "TourWetPhysics.h"
#include "TourWheelModal.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Item 490 — Physics 1.5 Option A Acceptance & Verification Suite:
//   1. ABI & Default Constants Consolidation (sizeof(FTourFfbSnapshot) == 64, POD layouts)
//   2. Direction 1A: Front-Axle Unsprung Modal High-Pass FFB (<= +/-1.4 N*m, steady flat road == 0)
//   3. Direction 1B: Lockup Flatspot 1x Phase Harmonic FFB (<= +/-2.2 N*m), <= +/-5% Fz Perturbation,
//      FForceLedger::Validate() Closure, High-Speed ABS Non-Chatter, & 0-ULP Flatspot==0 Skip
//   4. Direction 1C: Gamepad Haptics Puddle Impulse, Hydroplane > 0.25 Float Attenuation,
//      Flatspot 1x Pulse, & Modal RMS Mapping
//   5. Direction 2: Wet Tire Tread-Groove Wear Coupling (ResolveWornDrainSpec, V_p Curve,
//      -20% Groove Evaporative Cooling, EffectiveTreadDepthMm[4] Telemetry)
//   6. Hard Gates: SU7 EV Hash 0xABADB4E0010E52CC (0 ULP), FForceLedger 60/60 + Flatspot Closure,
//      & 960 Hz Step Performance Measurement
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics15OptionATests,
    "UnrealTour.Physics.Physics15OptionA",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics15OptionATests::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourVehicleRegistry;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS15 %s"), *Line);
    };

    constexpr double Dt960 = 1.0 / 960.0;
    constexpr double Dt60  = 1.0 / 60.0;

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

    // =========================================================================
    // 1. ABI & Consolidated Struct Defaults Verification
    // =========================================================================
    {
        static_assert(sizeof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must remain 64 bytes.");
        static_assert(alignof(FTourFfbSnapshot) == 64, "FTourFfbSnapshot must remain 64-byte aligned.");
        static_assert(std::is_trivially_copyable_v<TourWheelModal::FState>, "TourWheelModal::FState must be POD.");

        TestEqual(TEXT("P15-1 sizeof(FTourFfbSnapshot) == 64"), static_cast<int32>(sizeof(FTourFfbSnapshot)), 64);
        TestEqual(TEXT("P15-1 alignof(FTourFfbSnapshot) == 64"), static_cast<int32>(alignof(FTourFfbSnapshot)), 64);

        const TourSurfaceTable::FSurfaceRow DefRow{};
        TestEqual(TEXT("P15-1 FSurfaceRow::RollingCrr"), DefRow.RollingCrr, 0.013);
        TestEqual(TEXT("P15-1 FSurfaceRow::WetRollingMult"), DefRow.WetRollingMult, 1.18);
        TestEqual(TEXT("P15-1 FSurfaceRow::HydroplaneSpeedMps"), DefRow.HydroplaneSpeedMps, 80.0);
        TestEqual(TEXT("P15-1 FSurfaceRow::Restitution"), DefRow.Restitution, 0.15);
        TestEqual(TEXT("P15-1 FSurfaceRow::WallFriction"), DefRow.WallFriction, 0.40);

        const TourSurface::FFloorConfig DefFloor{};
        TestEqual(TEXT("P15-1 FFloorConfig::ClearanceM"), DefFloor.ClearanceM, 0.025);
        TestEqual(TEXT("P15-1 FFloorConfig::StiffnessNPerM"), DefFloor.StiffnessNPerM, 180000.0);
        TestEqual(TEXT("P15-1 FFloorConfig::DamperNsPerM"), DefFloor.DamperNsPerM, 9000.0);
        TestEqual(TEXT("P15-1 FFloorConfig::MaxForceN"), DefFloor.MaxForceN, 60000.0);
        TestEqual(TEXT("P15-1 FFloorConfig::FrictionMu"), DefFloor.FrictionMu, 0.55);

        const TourBrakeSurface::FSurfaceBrakeSpec DefBrakeSpec{};
        TestEqual(TEXT("P15-1 FSurfaceBrakeSpec::Rolling"), DefBrakeSpec.Rolling, 0.013);
        TestEqual(TEXT("P15-1 FSurfaceBrakeSpec::WetnessDerate"), DefBrakeSpec.WetnessDerate, 0.85);
        TestEqual(TEXT("P15-1 FSurfaceBrakeSpec::HydroplaneSpeedMps"), DefBrakeSpec.HydroplaneSpeedMps, 80.0);
        TestEqual(TEXT("P15-1 FSurfaceBrakeSpec::KerbFreqHzPerMps"), DefBrakeSpec.KerbFreqHzPerMps, 0.60);
    }

    // =========================================================================
    // 2. Direction 1A: Front-Axle Unsprung Modal High-Pass FFB (<= +/-1.4 N*m)
    // =========================================================================
    {
        // 2a. Steady flat road outputs strictly 0.0 N*m; steady cornering load transfer decays to ~0.
        TourWheelModal::FState St;
        TourWheelModal::FStepInput FlatIn;
        FlatIn.VehicleSpeedMps = 45.0;
        for (int32 W = 0; W < 4; ++W)
        {
            FlatIn.WheelLoadN[W] = 3500.0;
            FlatIn.WheelSpeedMps[W] = 45.0;
            FlatIn.UnsprungVzMps[W] = 0.0;
        }
        double MaxFlatAbsNm = 0.0;
        for (int32 K = 0; K < 480; ++K)
        {
            const TourWheelModal::FStepOutput Out = TourWheelModal::Step(St, FlatIn, Dt960);
            MaxFlatAbsNm = FMath::Max(MaxFlatAbsNm, FMath::Abs(Out.ModalFfbNm));
        }
        TestEqual(TEXT("P15-2a Steady flat road outputs strictly 0.0 N*m"), MaxFlatAbsNm, 0.0);

        // Apply constant steady cornering load transfer (FR +2500 N, FL -2500 N) and verify 5 Hz HPF settles.
        TourWheelModal::FStepInput CornerIn = FlatIn;
        CornerIn.WheelLoadN[0] = 1500.0;
        CornerIn.WheelLoadN[1] = 6500.0;
        double CornerFinalNm = 0.0;
        for (int32 K = 0; K < 960; ++K) // 1.0 s (~31 time constants of 5 Hz HPF)
        {
            CornerFinalNm = TourWheelModal::Step(St, CornerIn, Dt960).ModalFfbNm;
        }
        TestTrue(FString::Printf(TEXT("P15-2a Steady cornering HPF settles to 0 (final=%.6f N*m)"), CornerFinalNm),
            FMath::Abs(CornerFinalNm) <= 1.0e-4);

        // 2b. 12 Hz asymmetric right-front wheel-hop excitation: tracks frequency & stays <= 1.40 N*m.
        TourWheelModal::FState HopSt;
        constexpr double TestFreqHz = 12.0;
        double PeakHopNm = 0.0;
        double PrevVal = 0.0;
        int32 RisingZeroCrossings = 0;
        constexpr int32 HopSteps = 960; // 1.0 s
        for (int32 K = 0; K < HopSteps; ++K)
        {
            const double T = K * Dt960;
            TourWheelModal::FStepInput HopIn = FlatIn;
            const double S = FMath::Sin(UE_DOUBLE_TWO_PI * TestFreqHz * T);
            HopIn.UnsprungVzMps[1] = 0.75 * S;
            HopIn.WheelLoadN[1] = 3500.0 + 1800.0 * S;
            const TourWheelModal::FStepOutput Out = TourWheelModal::Step(HopSt, HopIn, Dt960);
            PeakHopNm = FMath::Max(PeakHopNm, FMath::Abs(Out.ModalFfbNm));
            if (K > 160 && PrevVal <= 0.0 && Out.ModalFfbNm > 0.0)
            {
                ++RisingZeroCrossings;
            }
            PrevVal = Out.ModalFfbNm;
        }
        const double MeasuredHz = double(RisingZeroCrossings) / (double(HopSteps - 160) * Dt960);

        // Extreme shock soft-clamp ceiling test.
        TourWheelModal::FStepInput ShockIn = FlatIn;
        ShockIn.UnsprungVzMps[1] = 15.0;
        ShockIn.WheelLoadN[1] = 35000.0;
        const double ShockRightNm = TourWheelModal::Step(HopSt, ShockIn, Dt960).ModalFfbNm;
        ShockIn.UnsprungVzMps[1] = 0.0;
        ShockIn.WheelLoadN[1] = 3500.0;
        ShockIn.UnsprungVzMps[0] = 15.0;
        ShockIn.WheelLoadN[0] = 35000.0;
        const double ShockLeftNm = TourWheelModal::Step(HopSt, ShockIn, Dt960).ModalFfbNm;

        Print(FString::Printf(
            TEXT("modal_hpf flatMaxNm=%.6f cornerSettleNm=%.6f hop12HzPeakNm=%.4f measHz=%.2f shockRNm=%.4f shockLNm=%.4f"),
            MaxFlatAbsNm, CornerFinalNm, PeakHopNm, MeasuredHz, ShockRightNm, ShockLeftNm));

        TestTrue(TEXT("P15-2b 12 Hz wheel-hop peak FFB in (0.3, 1.40] N*m"),
            PeakHopNm > 0.30 && PeakHopNm <= TourWheelModal::Constants::ModalFfbMaxNm);
        TestTrue(FString::Printf(TEXT("P15-2b Measured HPF wheel-hop frequency %.2f Hz matches 12 Hz"), MeasuredHz),
            FMath::Abs(MeasuredHz - TestFreqHz) <= 1.5);
        TestTrue(TEXT("P15-2b Extreme shock strictly soft-clamped <= +/-1.40 N*m with opposite L/R polarity"),
            ShockRightNm > 1.0 && ShockRightNm <= TourWheelModal::Constants::ModalFfbMaxNm &&
            ShockLeftNm < -1.0 && ShockLeftNm >= -TourWheelModal::Constants::ModalFfbMaxNm);

        // 2c. Closed-loop 960 Hz TourContact::Solve over asymmetric 35 mm right-front kerb bump vs flat road.
        const FVehicleEntry& Huracan = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile Prof = MakeProfile(Huracan);
        FVehicleState FlatVS;
        FlatVS.ApplyProfile(Prof);
        TourContact::FBody FlatBody = MakeGt3Body(Huracan, Prof, 35.0);
        FBattery FlatPack;
        TourContact::FControls CruiseC;
        CruiseC.Pedal = 0.25;
        double ClosedFlatPeakModalNm = 0.0;
        for (int32 F = 0; F < 30; ++F)
        {
            TourContact::FResult FlatRes;
            TourContact::Solve(FlatBody, CruiseC, FlatPack, Dt60, 16, FlatRoad,
                [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&)
                {
                    if (F >= 15)
                    {
                        ClosedFlatPeakModalNm = FMath::Max(ClosedFlatPeakModalNm, FMath::Abs(FlatVS.WheelModalState.LastModalFfbNm));
                    }
                }, FlatRes, &FlatVS);
            FlatBody.Advance(FlatRes.Force, FlatRes.Torque, Dt60);
        }

        FVehicleState KerbVS;
        KerbVS.ApplyProfile(Prof);
        TourContact::FBody KerbBody = MakeGt3Body(Huracan, Prof, 35.0);
        FBattery KerbPack;
        double ClosedKerbPeakModalNm = 0.0;
        double ClosedKerbRmsR = 0.0;
        double ClosedKerbRmsL = 0.0;
        auto RightKerbRoad = [](FVector P, double& Beyond) -> double
        {
            Beyond = -1.0;
            // Right-side (Y > 0.2 m) sinusoidal 35 mm FIA kerb strip starting at X = 22 m (after initial settle).
            if (P.Y > 0.2 && P.X > 22.0 && P.X < 36.0)
            {
                return 0.035 * 0.5 * (1.0 - FMath::Cos(UE_DOUBLE_TWO_PI * (P.X - 22.0) / 1.6));
            }
            return 0.0;
        };
        for (int32 F = 0; F < 65; ++F)
        {
            TourContact::FResult KerbRes;
            TourContact::Solve(KerbBody, CruiseC, KerbPack, Dt60, 16, RightKerbRoad,
                [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&)
                {
                    // Sample strictly after initial chassis settle (F >= 25, X >= ~15 m) so kerb RMS is isolated from spawn drop.
                    if (F >= 25)
                    {
                        ClosedKerbPeakModalNm = FMath::Max(ClosedKerbPeakModalNm, FMath::Abs(KerbVS.WheelModalState.LastModalFfbNm));
                        ClosedKerbRmsL = FMath::Max(ClosedKerbRmsL, KerbVS.WheelModalState.WheelModalRms[0]);
                        ClosedKerbRmsR = FMath::Max(ClosedKerbRmsR, KerbVS.WheelModalState.WheelModalRms[1]);
                    }
                }, KerbRes, &KerbVS);
            KerbBody.Advance(KerbRes.Force, KerbRes.Torque, Dt60);
        }
        Print(FString::Printf(
            TEXT("modal_closed flatPeakNm=%.6f kerbPeakNm=%.4f rmsL=%.4f rmsR=%.4f"),
            ClosedFlatPeakModalNm, ClosedKerbPeakModalNm, ClosedKerbRmsL, ClosedKerbRmsR));

        TestTrue(TEXT("P15-2c Closed-loop flat road settled modal FFB ~ 0"), ClosedFlatPeakModalNm < 0.01);
        TestTrue(TEXT("P15-2c Closed-loop asymmetric kerb excites bounded modal FFB <= 1.40 N*m"),
            ClosedKerbPeakModalNm > 0.15 && ClosedKerbPeakModalNm <= TourWheelModal::Constants::ModalFfbMaxNm);
        TestTrue(TEXT("P15-2c Right kerb produces higher FR modal RMS than FL"), ClosedKerbRmsR > ClosedKerbRmsL * 1.5);
    }

    // =========================================================================
    // 3. Direction 1B: Lockup Flatspot 1x Phase Harmonic, <= +/-5% Fz,
    //    FForceLedger Closure, High-Speed ABS Stability, & 0-ULP Flatspot==0
    // =========================================================================
    {
        // 3a. Analytic zero-mean & threshold skip.
        double PulseSum = 0.0;
        constexpr int32 PhaseSamples = 4096;
        for (int32 K = 0; K < PhaseSamples; ++K)
        {
            PulseSum += TourWheelModal::EvaluateFlatspotPulse((UE_DOUBLE_TWO_PI * K) / double(PhaseSamples));
        }
        const double PulseMean = PulseSum / double(PhaseSamples);
        TestTrue(FString::Printf(TEXT("P15-3a Flatspot pulse zero-mean (mean=%.8f)"), PulseMean), FMath::Abs(PulseMean) < 1.0e-6);
        TestEqual(TEXT("P15-3a Flatspot pulse peaks at +1.0 for theta=0"), TourWheelModal::EvaluateFlatspotPulse(0.0), 1.0);

        TestEqual(TEXT("P15-3a Flatspot == 0.0 FFB strictly 0"),
            TourWheelModal::EvaluateFlatspotFfbNm(0.0, 0.0, 0.0, 0.0, 50.0, 50.0, 4000.0, 4000.0), 0.0);
        TestEqual(TEXT("P15-3a Flatspot == 0.05 threshold FFB strictly 0"),
            TourWheelModal::EvaluateFlatspotFfbNm(0.05, 0.05, 0.0, 0.0, 50.0, 50.0, 4000.0, 4000.0), 0.0);
        TestEqual(TEXT("P15-3a Flatspot == 0.05 load perturbation strictly 0"),
            TourWheelModal::EvaluateFlatspotLoadPerturbationFrac(0.05, 0.0, 50.0), 0.0);

        // Mirror L/R polarity & dual-front non-cancellation + <= +/-2.20 N*m clamp.
        const double FfbLeftOnly = TourWheelModal::EvaluateFlatspotFfbNm(0.80, 0.0, 0.0, 0.0, 45.0, 45.0, 4000.0, 4000.0);
        const double FfbRightOnly = TourWheelModal::EvaluateFlatspotFfbNm(0.0, 0.80, 0.0, 0.0, 45.0, 45.0, 4000.0, 4000.0);
        const double FfbBothSame = TourWheelModal::EvaluateFlatspotFfbNm(0.80, 0.80, 0.0, 0.0, 45.0, 45.0, 4000.0, 4000.0);
        const double FfbFullClamp = TourWheelModal::EvaluateFlatspotFfbNm(1.0, 1.0, UE_DOUBLE_PI, 0.0, 80.0, 80.0, 8000.0, 8000.0);
        TestTrue(TEXT("P15-3a Exact L/R mirror polarity for single-wheel flatspot"),
            FfbLeftOnly < -1.0 && FMath::Abs(FfbLeftOnly + FfbRightOnly) < 1.0e-12);
        TestTrue(TEXT("P15-3a Dual identical front flatspot does not cancel to zero"),
            FMath::Abs(FfbBothSame) > 0.5 && FMath::Abs(FfbBothSame) <= TourWheelModal::Constants::FlatspotFfbMaxNm);
        TestTrue(TEXT("P15-3a Peak flatspot FFB clamped <= +/-2.20 N*m"),
            FMath::Abs(FfbFullClamp) <= TourWheelModal::Constants::FlatspotFfbMaxNm + 1.0e-12);

        // Load perturbation strictly <= +/-5% Fz.
        double MaxLoadPerturb = 0.0;
        for (int32 K = 0; K < 256; ++K)
        {
            const double P = (UE_DOUBLE_TWO_PI * K) / 256.0;
            MaxLoadPerturb = FMath::Max(MaxLoadPerturb,
                FMath::Abs(TourWheelModal::EvaluateFlatspotLoadPerturbationFrac(1.0, P, 80.0)));
        }
        TestTrue(FString::Printf(TEXT("P15-3a Load perturbation <= 5%% Fz (max=%.5f)"), MaxLoadPerturb),
            MaxLoadPerturb > 0.049 && MaxLoadPerturb <= 0.05 + 1.0e-12);

        // 3b. 1x frequency tracking linearly with speed (100 / 180 / 250 km/h).
        const double TestSpeedsKph[3] = { 100.0, 180.0, 250.0 };
        constexpr double WheelR = 0.340;
        double MeasHzArr[3] = {};
        double ExpectedHzArr[3] = {};
        for (int32 SIdx = 0; SIdx < 3; ++SIdx)
        {
            const double V = TestSpeedsKph[SIdx] / 3.6;
            const double Omega = V / WheelR;
            ExpectedHzArr[SIdx] = Omega / UE_DOUBLE_TWO_PI;
            double Phase = 0.0;
            double PrevTorque = 0.0;
            int32 Crossings = 0;
            constexpr int32 NSteps = 1920; // 2.0 s at 960 Hz
            for (int32 K = 0; K < NSteps; ++K)
            {
                Phase = TourWheelModal::AdvanceWheelPhaseRad(Phase, Omega, Dt960);
                const double Tq = TourWheelModal::EvaluateFlatspotFfbNm(0.0, 0.70, 0.0, Phase, V, V, 4000.0, 4000.0);
                if (K > 0 && PrevTorque <= 0.0 && Tq > 0.0)
                {
                    ++Crossings;
                }
                PrevTorque = Tq;
            }
            MeasHzArr[SIdx] = double(Crossings) / (double(NSteps) * Dt960);
            const double RelErr = FMath::Abs(MeasHzArr[SIdx] - ExpectedHzArr[SIdx]) / ExpectedHzArr[SIdx];
            TestTrue(FString::Printf(TEXT("P15-3b Flatspot 1x frequency at %.0f km/h: meas=%.2f Hz vs exp=%.2f Hz"),
                    TestSpeedsKph[SIdx], MeasHzArr[SIdx], ExpectedHzArr[SIdx]),
                RelErr < 0.04);
        }
        Print(FString::Printf(
            TEXT("flatspot_1x f100=%.2f/%.2fHz f180=%.2f/%.2fHz f250=%.2f/%.2fHz maxPerturb=%.4f"),
            MeasHzArr[0], ExpectedHzArr[0], MeasHzArr[1], ExpectedHzArr[1], MeasHzArr[2], ExpectedHzArr[2], MaxLoadPerturb));

        // 3c. Closed-loop 960 Hz high-speed (220 km/h) heavy braking with ABS ON + Flatspot:
        // Verify FForceLedger::Validate() 100% closed, no ABS false chatter, and 0-ULP when Flatspot == 0.
        const FVehicleEntry& Huracan = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile Prof = MakeProfile(Huracan);

        auto RunBrakeProbe = [&](double FlatFL, double FlatFR, bool bPerturbFlag,
            double& OutEndV, double& OutPeakFlatFfbNm, int32& OutAbsCycles, int32& OutLedgerFail)
        {
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bFlatspotLoadPerturbation = bPerturbFlag;
            VS.BrakeSurfaceState.bInitialized = true;
            VS.BrakeSurfaceState.Flatspot[0] = FlatFL;
            VS.BrakeSurfaceState.Flatspot[1] = FlatFR;
            TourContact::FBody Body = MakeGt3Body(Huracan, Prof, 220.0 / 3.6);
            FBattery Pack;
            TourContact::FControls C;
            C.Brake = 0.85;
            OutPeakFlatFfbNm = 0.0;
            OutLedgerFail = 0;
            int32 LastAbsCycles = 0;
            for (int32 F = 0; F < 90; ++F) // 1.5 s heavy braking
            {
                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad,
                    [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& StepR)
                    {
                        if (!StepR.Ledger.Validate()) ++OutLedgerFail;
                        OutPeakFlatFfbNm = FMath::Max(OutPeakFlatFfbNm, FMath::Abs(VS.WheelModalState.LastFlatspotFfbNm));
                    }, Res, &VS);
                if (!Res.Ledger.Validate()) ++OutLedgerFail;
                Body.Advance(Res.Force, Res.Torque, Dt60);
                LastAbsCycles = Res.Power.Wheel[0].BrakeAbsCycles + Res.Power.Wheel[1].BrakeAbsCycles;
            }
            OutEndV = Body.V.X;
            OutAbsCycles = LastAbsCycles;
        };

        double ZeroEndVOn = 0.0, ZeroFfbOn = 0.0;
        int32 ZeroAbsOn = 0, ZeroFailOn = 0;
        RunBrakeProbe(0.0, 0.0, true, ZeroEndVOn, ZeroFfbOn, ZeroAbsOn, ZeroFailOn);

        double ZeroEndVOff = 0.0, ZeroFfbOff = 0.0;
        int32 ZeroAbsOff = 0, ZeroFailOff = 0;
        RunBrakeProbe(0.0, 0.0, false, ZeroEndVOff, ZeroFfbOff, ZeroAbsOff, ZeroFailOff);

        double FlatEndV = 0.0, FlatFfb = 0.0;
        int32 FlatAbs = 0, FlatFail = 0;
        RunBrakeProbe(0.55, 0.30, true, FlatEndV, FlatFfb, FlatAbs, FlatFail);

        Print(FString::Printf(
            TEXT("flatspot_abs zeroEndV=%.6f/%.6f zeroFfb=%.6f flatEndV=%.4f flatFfbNm=%.4f absCycles=%d/%d ledgerFail=%d"),
            ZeroEndVOn, ZeroEndVOff, ZeroFfbOn, FlatEndV, FlatFfb, ZeroAbsOn, FlatAbs, FlatFail));

        TestEqual(TEXT("P15-3c Flatspot==0 with perturbation enabled vs disabled is 0-ULP identical"), ZeroEndVOn, ZeroEndVOff);
        TestEqual(TEXT("P15-3c Flatspot==0 produces exact 0.0 N*m flatspot FFB"), ZeroFfbOn, 0.0);
        TestEqual(TEXT("P15-3c FForceLedger::Validate() 0 failures with flatspot vertical load perturbation"), FlatFail, 0);
        TestTrue(TEXT("P15-3c High-speed braking with flatspot excites bounded 1x FFB <= 2.20 N*m"),
            FlatFfb > 0.40 && FlatFfb <= TourWheelModal::Constants::FlatspotFfbMaxNm);
        TestTrue(FString::Printf(TEXT("P15-3c High-speed ABS with flatspot stays stable without false chatter (cycles %d vs base %d)"), FlatAbs, ZeroAbsOn),
            FlatEndV < 45.0 && FlatEndV > 10.0 && FlatAbs <= ZeroAbsOn + 24);
    }

    // =========================================================================
    // 4. Direction 1C: Gamepad Haptics Puddle / Hydroplane / Flatspot / Modal
    // =========================================================================
    {
        TourHaptics::FHapticsConfig Cfg;

        // 4a. Asymmetric deep puddle on left side (FL=4.5 mm, FR=0.0 mm).
        TourHaptics::FHapticsState PudSt;
        TourHaptics::FHapticsInput PudIn;
        PudIn.SpeedMps = 35.0;
        PudIn.WheelWaterDepthMm[0] = 4.5;
        PudIn.WheelWaterDepthMm[1] = 0.0;
        TourHaptics::FHapticsOutput PudOut;
        for (int32 K = 0; K < 20; ++K)
        {
            PudOut = TourHaptics::Step(PudIn, Dt60, Cfg, PudSt);
        }
        TestTrue(FString::Printf(TEXT("P15-4a Left deep puddle drives LeftLarge (%.3f) while RightLarge stays 0 (%.3f)"),
                PudOut.LeftLarge, PudOut.RightLarge),
            PudOut.LeftLarge > 0.15f && PudOut.LeftLarge <= 1.0f && PudOut.RightLarge <= 1e-4f);

        // 4b. HydroplaneFactor > 0.25 attenuates front light-motor grip warning (float sensation).
        auto EvalSlipHaptics = [&](double HydroFactor) -> float
        {
            TourHaptics::FHapticsState St;
            TourHaptics::FHapticsInput In;
            In.SpeedMps = 30.0;
            for (int32 W = 0; W < 4; ++W)
            {
                In.WheelLoadN[W] = 3500.0;
            }
            In.WheelSlipAngleRad[0] = 0.16; // > 1.25x PeakSlipAngleRad
            In.WheelSlipAngleRad[1] = 0.16;
            In.WheelHydroplane[0] = HydroFactor;
            In.WheelHydroplane[1] = HydroFactor;
            TourHaptics::FHapticsOutput Out;
            for (int32 K = 0; K < 30; ++K)
            {
                Out = TourHaptics::Step(In, Dt60, Cfg, St);
            }
            return Out.LeftSmall;
        };
        const float SlipDry = EvalSlipHaptics(0.0);
        const float SlipAt25 = EvalSlipHaptics(0.25);
        const float SlipAt65 = EvalSlipHaptics(0.65);
        const float SlipAt95 = EvalSlipHaptics(0.95);
        TestEqual(TEXT("P15-4b HydroplaneFactor == 0.25 matches 0.0 (0 ULP at onset threshold)"), SlipAt25, SlipDry);
        TestTrue(FString::Printf(TEXT("P15-4b Hydroplane > 0.25 attenuates front light motor (dry=%.3f, h65=%.3f, h95=%.3f)"),
                SlipDry, SlipAt65, SlipAt95),
            SlipDry > 0.30f && SlipAt65 < SlipDry * 0.70f && SlipAt95 < SlipDry * 0.25f);

        // 4c. Flatspot & Modal RMS gamepad channels.
        TourHaptics::FHapticsState FlatSt;
        TourHaptics::FHapticsInput FlatIn;
        FlatIn.SpeedMps = 30.0;
        for (int32 W = 0; W < 4; ++W)
        {
            FlatIn.WheelLoadN[W] = 3500.0;
            FlatIn.WheelOmegaRad[W] = 30.0 / 0.34;
        }
        FlatIn.WheelFlatspot[0] = 0.75;
        float PeakFlatLL = 0.0f, PeakFlatRL = 0.0f;
        for (int32 K = 0; K < 40; ++K)
        {
            const TourHaptics::FHapticsOutput Out = TourHaptics::Step(FlatIn, Dt60, Cfg, FlatSt);
            PeakFlatLL = FMath::Max(PeakFlatLL, Out.LeftLarge);
            PeakFlatRL = FMath::Max(PeakFlatRL, Out.RightLarge);
        }
        TestTrue(FString::Printf(TEXT("P15-4c Left front flatspot excites LeftLarge (%.3f) > RightLarge (%.3f) > 0"),
                PeakFlatLL, PeakFlatRL),
            PeakFlatLL > 0.10f && PeakFlatLL > PeakFlatRL && PeakFlatRL > 0.01f);

        TourHaptics::FHapticsState ModSt;
        TourHaptics::FHapticsInput ModIn;
        ModIn.SpeedMps = 30.0;
        ModIn.WheelModalRms[1] = 0.85;
        TourHaptics::FHapticsOutput ModOut;
        for (int32 K = 0; K < 25; ++K)
        {
            ModOut = TourHaptics::Step(ModIn, Dt60, Cfg, ModSt);
        }
        TestTrue(FString::Printf(TEXT("P15-4c Right wheel modal RMS excites RightLarge/Small (%.3f/%.3f)"),
                ModOut.RightLarge, ModOut.RightSmall),
            ModOut.RightLarge > 0.10f && ModOut.RightSmall > 0.08f && ModOut.LeftLarge <= 1e-4f);

        Print(FString::Printf(
            TEXT("haptics_p15 puddleLL=%.3f puddleRL=%.3f slipDry=%.3f slipH65=%.3f slipH95=%.3f flatLL=%.3f modalRL=%.3f"),
            PudOut.LeftLarge, PudOut.RightLarge, SlipDry, SlipAt65, SlipAt95, PeakFlatLL, ModOut.RightLarge));
    }

    // =========================================================================
    // 5. Direction 2: Wet Tire Tread-Groove Wear Coupling & EffectiveTreadDepthMm[4]
    // =========================================================================
    {
        // 5a. Slicks return Base verbatim (0 ULP); WHB degrades monotonically to 1.0 mm / 0.65 mm floor.
        const TourWetPhysics::FTireWetDrainSpec SlickBase = TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
        const TourWetPhysics::FTireWetDrainSpec SlickWorn = TourWetPhysics::ResolveWornDrainSpec(SlickBase, 0.80);
        TestEqual(TEXT("P15-5a Slick TreadDepthMm unchanged (0 ULP)"), SlickWorn.TreadDepthMm, SlickBase.TreadDepthMm);
        TestEqual(TEXT("P15-5a Slick DrainThresholdMm unchanged (0 ULP)"), SlickWorn.DrainThresholdMm, SlickBase.DrainThresholdMm);
        TestEqual(TEXT("P15-5a Slick wet cooling scale == 1.0"),
            TourWetPhysics::EvaluateWornWetCoolingScale(SlickBase, 1.0), 1.0);

        const TourWetPhysics::FTireWetDrainSpec WhbBase = TourWetPhysics::FTireWetDrainSpec::Gt3FullWet();
        const double WearPts[5] = { 0.0, 0.25, 0.50, 0.80, 1.00 };
        const double ExpDepth[5] = { 6.50, 5.125, 3.75, 2.10, 1.00 };
        const double ExpDrain[5] = { 2.40, 1.9625, 1.525, 1.00, 0.65 };
        double PrevVp = 1.0e9;
        double VpPts[5] = {};
        for (int32 K = 0; K < 5; ++K)
        {
            const TourWetPhysics::FTireWetDrainSpec Spec = TourWetPhysics::ResolveWornDrainSpec(WhbBase, WearPts[K]);
            TestTrue(FString::Printf(TEXT("P15-5a WHB wear=%.0f%% depth=%.3f (exp %.3f)"),
                    WearPts[K] * 100.0, Spec.TreadDepthMm, ExpDepth[K]),
                FMath::Abs(Spec.TreadDepthMm - ExpDepth[K]) < 1.0e-9);
            TestTrue(FString::Printf(TEXT("P15-5a WHB wear=%.0f%% drain=%.4f (exp %.4f)"),
                    WearPts[K] * 100.0, Spec.DrainThresholdMm, ExpDrain[K]),
                FMath::Abs(Spec.DrainThresholdMm - ExpDrain[K]) < 1.0e-9);
            const double Vp = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(
                Spec.NominalPressureKPa, 4000.0, 4000.0, Spec.VoidFraction, Spec.TreadDepthMm);
            const double ExpVp = TourWetPhysics::Constants::NasaBaseSpeedCoeff
                * FMath::Sqrt(Spec.NominalPressureKPa)
                * (1.0 + TourWetPhysics::Constants::TreadSpeedCoeffPerMm * Spec.VoidFraction * ExpDepth[K]);
            TestTrue(FString::Printf(TEXT("P15-5a WHB wear=%.0f%% Vp=%.4f vs analytic %.4f"),
                    WearPts[K] * 100.0, Vp, ExpVp),
                FMath::Abs(Vp - ExpVp) < 1.0e-4 && Vp < PrevVp);
            PrevVp = Vp;
            VpPts[K] = Vp;
        }
        TestTrue(TEXT("P15-5a WHB full-wear wet cooling scale == 0.80 (-20%)"),
            FMath::Abs(TourWetPhysics::EvaluateWornWetCoolingScale(WhbBase, 1.0) - 0.80) < 1.0e-12);

        Print(FString::Printf(
            TEXT("wet_drain_curve vp0=%.2f vp25=%.2f vp50=%.2f vp80=%.2f vp100=%.2f mps"),
            VpPts[0], VpPts[1], VpPts[2], VpPts[3], VpPts[4]));

        // 5b. Live UltraDrive::Step integration: EffectiveTreadDepthMm[4], worn WHB hydroplaning & -20% wet cooling.
        const FVehicleEntry& Huracan = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const FVehicleProfile Prof = MakeProfile(Huracan);
        auto ProbeWhbWearStep = [&](double Wear01, double WaterMm, double SpeedKph,
            double& OutTreadMm, double& OutHydroFactor, double& OutEndTreadC)
        {
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.Compound = TourBrakeGrip::FCompoundSpec::PirelliWhbGT3();
            TourBrakeGrip::ApplyCompound(VS.Compound, VS.Params);
            VS.TireMF62Front = TourTireMF62::FMF62Params::PirelliWhbGT3Front();
            VS.TireMF62Rear = TourTireMF62::FMF62Params::PirelliWhbGT3Rear();
            VS.Thermal3ZoneParams = TourTireMF62::FThermal3ZoneParams::PirelliWhbGT3();
            for (int32 W = 0; W < 4; ++W)
            {
                VS.Thermal3Zone[W].Init(75.0, 55.0, VS.Thermal3ZoneParams);
                VS.Tire[W].TreadC = 75.0;
                VS.Tire[W].Wear = Wear01;
                for (int32 Z = 0; Z < 3; ++Z) VS.Thermal3Zone[W].ZoneWear[Z] = Wear01;
            }
            const double V = SpeedKph / 3.6;
            FContact C[4];
            for (int32 W = 0; W < 4; ++W)
            {
                C[W].LoadN = 3500.0;
                C[W].SpeedMps = V;
                C[W].SlipAngleRad = 0.04;
                C[W].Asphalt = true;
                C[W].GripScale = 1.0;
                C[W].SurfaceKind = 1; // WetAsphalt
                C[W].Wetness = 1.0;
                C[W].WaterDepthMm = WaterMm;
            }
            FBattery Pack;
            FOutput Out;
            for (int32 K = 0; K < 960; ++K) // 1.0 s at 960 Hz
            {
                Out = TourUltra::Step(C, V, 0.25, 0.0, Pack, &VS, Dt960);
            }
            OutTreadMm = VS.EffectiveTreadDepthMm[0];
            TestEqual(TEXT("P15-5b FOutput::EffectiveTreadDepthMm matches FVehicleState"),
                Out.EffectiveTreadDepthMm[0], VS.EffectiveTreadDepthMm[0]);
            TestEqual(TEXT("P15-5b FWheel::EffectiveTreadDepthMm matches FVehicleState"),
                Out.Wheel[0].EffectiveTreadDepthMm, VS.EffectiveTreadDepthMm[0]);
            OutHydroFactor = Out.Wheel[0].HydroplaneFactor;
            OutEndTreadC = Out.Wheel[0].TempC;
        };

        double Tread0 = 0.0, Hydro0 = 0.0, Temp0 = 0.0;
        double Tread50 = 0.0, Hydro50 = 0.0, Temp50 = 0.0;
        double Tread80 = 0.0, Hydro80 = 0.0, Temp80 = 0.0;
        ProbeWhbWearStep(0.0,  2.2, 145.0, Tread0,  Hydro0,  Temp0);
        ProbeWhbWearStep(0.50, 2.2, 145.0, Tread50, Hydro50, Temp50);
        ProbeWhbWearStep(0.80, 2.2, 145.0, Tread80, Hydro80, Temp80);

        // Shallow wet film (0.5 mm, below drain threshold for all wears so hydroplaning == 0 and slip power is identical)
        // isolates the -20% worn-groove evaporative cooling loss cleanly.
        double CoolTread0 = 0.0, CoolHydro0 = 0.0, CoolTemp0 = 0.0;
        double CoolTread50 = 0.0, CoolHydro50 = 0.0, CoolTemp50 = 0.0;
        double CoolTread100 = 0.0, CoolHydro100 = 0.0, CoolTemp100 = 0.0;
        ProbeWhbWearStep(0.0,  0.5, 145.0, CoolTread0,   CoolHydro0,   CoolTemp0);
        ProbeWhbWearStep(0.50, 0.5, 145.0, CoolTread50,  CoolHydro50,  CoolTemp50);
        ProbeWhbWearStep(1.00, 0.5, 145.0, CoolTread100, CoolHydro100, CoolTemp100);

        Print(FString::Printf(
            TEXT("wet_live_whb depth=%.2f/%.2f/%.2fmm hydro=%.4f/%.4f/%.4f coolTempC=%.3f/%.3f/%.3f"),
            Tread0, Tread50, Tread80, Hydro0, Hydro50, Hydro80, CoolTemp0, CoolTemp50, CoolTemp100));

        // On 2.2 mm water at 145 km/h: new WHB (drain 2.40 mm) has 0 hydroplaning; 50%/80% worn hydroplane progressively.
        TestTrue(TEXT("P15-5b EffectiveTreadDepthMm[4] exposed accurately (6.50 / 3.75 / 2.10 mm)"),
            FMath::Abs(Tread0 - 6.50) < 0.02 && FMath::Abs(Tread50 - 3.75) < 0.02 && FMath::Abs(Tread80 - 2.10) < 0.02);
        TestTrue(TEXT("P15-5b Worn WHB hydroplanes progressively on 2.2 mm water while new WHB drains cleanly"),
            Hydro0 == 0.0 && Hydro50 > 0.05 && Hydro80 > Hydro50);
        TestTrue(TEXT("P15-5b Worn WHB retains higher tread temperature due to -20% groove evaporative cooling loss"),
            CoolHydro0 == 0.0 && CoolHydro100 == 0.0 && CoolTemp100 > CoolTemp50 && CoolTemp50 > CoolTemp0);
    }

    // =========================================================================
    // 6. Hard Gates: SU7 EV Hash 0xABADB4E0010E52CC (0 ULP),
    //    FForceLedger 60/60 + Flatspot Closure, & 960 Hz Single-Step Benchmark
    // =========================================================================
    {
        // 6a. Xiaomi SU7 Ultra EV bit-exact deterministic FNV-1a telemetry hash (matches Physics 1.0-1.4 canonical lock).
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
            FVehicleState Su7VS;
            Su7VS.ApplyProfile(Su7Prof);
            TourContact::FBody Body = MakeSu7Body(0.0);
            FBattery Pack;
            uint64 Hash = 1469598103934665603ull;
            constexpr int32 TotalFrames = 570; // 9.50 s at 60 Hz outer / 960 Hz inner
            for (int32 K = 0; K < TotalFrames; ++K)
            {
                const double T = K * Dt60;
                TourContact::FControls C;
                if (T < 4.0)      { C.Pedal = 1.0; }
                else if (T < 6.5) { C.Pedal = 0.28; C.Steer = 2.5; }
                else              { C.Brake = 1.0; }

                TourContact::FResult Res;
                TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, Res, &Su7VS);
                Body.Advance(Res.Force, Res.Torque, Dt60);
                if ((K % 6) == 0 || K == TotalFrames - 1)
                {
                    const double Row[18] = {
                        Body.X.X, Body.X.Y, Body.X.Z,
                        Body.V.X, Body.V.Y, Body.V.Z,
                        Body.W.X, Body.W.Y, Body.W.Z,
                        Body.R.X, Body.R.Y, Body.R.Z, Body.R.W,
                        Res.Force.X, Res.Force.Y, Res.Force.Z,
                        Pack.Soc,
                        Res.Power.FfbNormalized
                    };
                    Hash = TourPhysics::HashDoubles(Row, UE_ARRAY_COUNT(Row), Hash);
                }
            }
            static constexpr uint64 ExpectedSu7Hash = 0xABADB4E0010E52CCull;
            Print(FString::Printf(TEXT("su7_hash actual=0x%016llX expected=0x%016llX"), Hash, ExpectedSu7Hash));
            TestEqual(TEXT("P15-6a SU7 EV deterministic FNV-1a telemetry hash strictly 0xABADB4E0010E52CC (0 ULP)"),
                Hash, ExpectedSu7Hash);
        }

        // 6b. FForceLedger::Validate() 60/60 (6 cars x 10 dry/wet cases) + 5 GT3 flatspot cases = 65/65.
        {
            const ETourVehicleId All6Cars[6] = {
                ETourVehicleId::Su7Ultra,
                ETourVehicleId::HuracanGt3,
                ETourVehicleId::Porsche992Gt3R,
                ETourVehicleId::MercedesAmgGt3Evo,
                ETourVehicleId::BmwM4Gt3,
                ETourVehicleId::McLaren720SGt3,
            };
            int32 TotalCases = 0;
            int32 PassedCases = 0;
            for (const ETourVehicleId Id : All6Cars)
            {
                const FVehicleEntry& Entry = GetVehicleSpec(Id);
                const bool bIsGt3 = (Id != ETourVehicleId::Su7Ultra);
                const FVehicleProfile Prof = MakeProfile(Entry);
                for (int32 CaseIdx = 0; CaseIdx < 10; ++CaseIdx)
                {
                    ++TotalCases;
                    FVehicleState VS;
                    if (bIsGt3) VS.ApplyProfile(Prof); else VS.Reset();
                    const bool bWet = (CaseIdx >= 5);
                    if (bWet && bIsGt3)
                    {
                        VS.Compound = TourBrakeGrip::FCompoundSpec::PirelliWhbGT3();
                        TourBrakeGrip::ApplyCompound(VS.Compound, VS.Params);
                    }
                    const double V0 = 15.0 + 12.0 * double(CaseIdx % 5);
                    TourContact::FBody Body = bIsGt3 ? MakeGt3Body(Entry, Prof, V0) : MakeSu7Body(V0);
                    FBattery Pack;
                    TourContact::FControls C;
                    C.Pedal = (CaseIdx % 5 < 2) ? 0.8 : 0.0;
                    C.Brake = (CaseIdx % 5 >= 3) ? 0.9 : 0.0;
                    C.Steer = (CaseIdx % 5 == 2) ? 8.0 : 0.0;
                    C.Wetness = bWet ? 0.8 : 0.0;
                    bool bCaseOk = true;
                    for (int32 F = 0; F < 10; ++F)
                    {
                        TourContact::FResult Res;
                        TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad,
                            [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& StepR)
                            {
                                if (!StepR.Ledger.Validate()) bCaseOk = false;
                            }, Res, &VS);
                        if (!Res.Ledger.Validate()) bCaseOk = false;
                        Body.Advance(Res.Force, Res.Torque, Dt60);
                    }
                    if (bCaseOk) ++PassedCases;
                }
                if (bIsGt3)
                {
                    ++TotalCases;
                    FVehicleState VS;
                    VS.ApplyProfile(Prof);
                    VS.BrakeSurfaceState.bInitialized = true;
                    VS.BrakeSurfaceState.Flatspot[0] = 0.65;
                    VS.BrakeSurfaceState.Flatspot[1] = 0.40;
                    TourContact::FBody Body = MakeGt3Body(Entry, Prof, 50.0);
                    FBattery Pack;
                    TourContact::FControls C;
                    C.Brake = 0.70;
                    C.Steer = 4.0;
                    bool bCaseOk = true;
                    for (int32 F = 0; F < 15; ++F)
                    {
                        TourContact::FResult Res;
                        TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad,
                            [&](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult& StepR)
                            {
                                if (!StepR.Ledger.Validate()) bCaseOk = false;
                            }, Res, &VS);
                        if (!Res.Ledger.Validate()) bCaseOk = false;
                        Body.Advance(Res.Force, Res.Torque, Dt60);
                    }
                    if (bCaseOk) ++PassedCases;
                }
            }
            Print(FString::Printf(TEXT("force_ledger passed=%d/%d"), PassedCases, TotalCases));
            TestEqual(TEXT("P15-6b FForceLedger::Validate() 65/65 (60 dry/wet + 5 GT3 flatspot) closed"), PassedCases, TotalCases);
        }

        // 6c. 960 Hz single-step & 16-substep frame microbenchmark (Huracan GT3 active production path).
        {
            const FVehicleEntry& Huracan = GetVehicleSpec(ETourVehicleId::HuracanGt3);
            const FVehicleProfile Prof = MakeProfile(Huracan);
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            TourContact::FBody Body = MakeGt3Body(Huracan, Prof, 50.0);
            FBattery Pack;
            TourContact::FControls C;
            C.Pedal = 0.85;
            C.Steer = 3.0;

            // Warmup
            for (int32 W = 0; W < 64; ++W)
            {
                TourContact::FResult WarmRes;
                TourContact::Solve(Body, C, Pack, Dt60, 16, FlatRoad, NoOpObserve, WarmRes, &VS);
            }

            constexpr int32 BenchFrames = 1000;
            constexpr int32 SubstepsPerFrame = 16;
            const double T0 = FPlatformTime::Seconds();
            for (int32 F = 0; F < BenchFrames; ++F)
            {
                TourContact::FResult BenchRes;
                TourContact::Solve(Body, C, Pack, Dt60, SubstepsPerFrame, FlatRoad, NoOpObserve, BenchRes, &VS);
            }
            const double ElapsedUs = (FPlatformTime::Seconds() - T0) * 1.0e6;
            const double UsPerFrame = ElapsedUs / double(BenchFrames);
            const double UsPerStep = ElapsedUs / double(BenchFrames * SubstepsPerFrame);

            // Also measure TourUltra::Step alone (matches TourDrivetrainAeroRigTests production_step_us methodology).
            FContact BenchC[4];
            for (int32 W = 0; W < 4; ++W)
            {
                BenchC[W].LoadN = 3800.0;
                BenchC[W].SpeedMps = 50.0;
                BenchC[W].SlipAngleRad = 0.04;
                BenchC[W].Asphalt = true;
                BenchC[W].GripScale = 1.0;
                BenchC[W].SurfaceKind = 0;
            }
            constexpr int32 UltraIters = 10000;
            double Sink = 0.0;
            const double TU0 = FPlatformTime::Seconds();
            for (int32 K = 0; K < UltraIters; ++K)
            {
                const FOutput Out = TourUltra::Step(BenchC, 50.0, 0.85, 0.0, Pack, &VS, Dt960);
                Sink += Out.Wheel[0].Fx;
            }
            const double UltraStepUs = ((FPlatformTime::Seconds() - TU0) * 1.0e6) / double(UltraIters);

            Print(FString::Printf(
                TEXT("perf_960hz solveFrame16Us=%.3f solveStepUs=%.3f ultraStepUs=%.3f sink=%.1f"),
                UsPerFrame, UsPerStep, UltraStepUs, Sink));
        }
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
