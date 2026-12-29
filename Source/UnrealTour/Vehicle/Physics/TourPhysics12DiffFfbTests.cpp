#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourContact.h"
#include "TourDrivetrain.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../Input/TourFfbChannel.h"
#include "../../Input/TourWheelDevice.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 450 — Physics 1.2 Pillar 2 Verification Suite:
//   1. Drexler Multi-Plate LSD SSOT (FGt3DiffTable[5]) & Hairpin Zero-Torque Drag Reduction (-52%..-57%)
//   2. Smooth C^infinity tanh Engagement vs Legacy C^0 Clamp Parity (0 ULP default isolation)
//   3. 2nd-Gear Full-Throttle Exit Ramp Differentiation (unclamped above legacy 660-700 N*m ceilings)
//   4. 5-GT3 Per-Car EHPS Clip-Free FFB at 120 / 180 / 240 km/h, Over-Peak Lightening, & 400 Hz Peak Torque Sync
//   5. Xiaomi SU7 Ultra EV Bit-Exact Telemetry Hash Lock (0xABADB4E0010E52CC)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics12DiffFfbTest,
    "UnrealTour.Physics.Physics12DiffFfb",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics12DiffFfbTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS12_DIFF_FFB %s"), *Line);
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
    constexpr double Dt960 = 1.0 / 960.0;
    constexpr int32 Sub960From60 = 16;

    // =========================================================================
    // 1. Drexler LSD SSOT (FGt3DiffTable[5]) & Hairpin Zero-Torque Reduction
    // =========================================================================
    {
        constexpr double HairpinSpeedMps = 65.0 / 3.6;
        constexpr double ExitSpeedMps = 80.0 / 3.6;
        constexpr double HairpinDeltaOmega = 3.72; // rad/s (La Source / Club Ackermann split)
        constexpr double LegacyViscousNmPerRadS = 40.0;
        constexpr double LegacyLockRefRadS = 1.5;

        auto ProbeLiveLsd = [&](const FVehicleProfile& Prof, int32 Gear, double SpeedMps,
            double Pedal, double DeltaOmegaRadS, bool bPreSpoolTurbo,
            double& OutAxleNm, double& OutLockNm)
        {
            const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
            const double BaseOmega = SpeedMps / RearR;

            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bManualShiftMode = true;
            VS.AssistConfig.TcLevel = 0.0;
            VS.AssistConfig.EscLevel = 0.0;
            VS.Gear = Gear;
            VS.PendingGear = Gear;
            VS.ClutchEngagement = (Gear == 0) ? 0.0 : 1.0;
            VS.EngineThrottle = Pedal;
            if (Gear > 0)
            {
                const double Ratio = Prof.GearRatios[Gear - 1] * Prof.FinalDrive;
                const double SyncRpm = BaseOmega * Ratio * (60.0 / (2.0 * UE_DOUBLE_PI));
                VS.EngineRpm = FMath::Clamp(SyncRpm, Prof.IdleRpm, Prof.RedlineRpm - 100.0);
            }
            if (bPreSpoolTurbo && Prof.bTurbocharged)
            {
                VS.TurboBoostNorm = 1.0;
            }

            FContact C[4];
            for (int32 W = 0; W < 4; ++W)
            {
                C[W].LoadN = (W < 2) ? 3200.0 : 5200.0;
                C[W].SpeedMps = SpeedMps;
                C[W].SlipAngleRad = 0.0;
                C[W].Asphalt = true;
                C[W].GripScale = 1.0;
                C[W].SurfaceKind = 0;
            }
            FBattery Pack;

            const int32 Steps = (Gear == 0) ? 1 : 30;
            FOutput LastOut;
            for (int32 K = 0; K < Steps; ++K)
            {
                VS.bWheelDynamics = true;
                VS.WheelDynInitialized[2] = true;
                VS.WheelDynInitialized[3] = true;
                VS.WheelOmega[2] = BaseOmega + 0.5 * DeltaOmegaRadS;
                VS.WheelOmega[3] = BaseOmega - 0.5 * DeltaOmegaRadS;
                if (bPreSpoolTurbo && Prof.bTurbocharged)
                {
                    VS.TurboBoostNorm = 1.0;
                }
                LastOut = TourUltra::Step(C, SpeedMps, Pedal, 0.0, Pack, &VS, Dt960);
            }
            OutAxleNm = VS.LastAxleTorqueNm;
            OutLockNm = LastOut.LsdLockTorqueNm;
        };

        // 1A. Verify default FDifferentialConfig keeps bSmoothEngagementTanh == false (0 ULP legacy parity).
        {
            TourDrivetrain::FDifferentialConfig LegacyCfg;
            LegacyCfg.Mode = TourDrivetrain::FDifferentialConfig::EMode::Lsd;
            LegacyCfg.PreloadNm = 90.0;
            LegacyCfg.PowerLock = 0.45;
            LegacyCfg.CoastLock = 0.60;
            LegacyCfg.ViscousNmPerRadPerSec = 12.0;
            LegacyCfg.LockSpeedRefRadPerSec = 1.5;
            LegacyCfg.LockingTorqueCapNm = 1600.0;

            TestFalse(TEXT("Default FDifferentialConfig::bSmoothEngagementTanh is false for SU7/legacy parity"),
                LegacyCfg.bSmoothEngagementTanh);

            const auto OutClamp = TourDrivetrain::Split(LegacyCfg, nullptr, 0.0, 81.5, 80.0, 3000.0, 3000.0, 0.34, 0.0, 0.80);
            const double ExpectedLegacy = 90.0 + 12.0 * 1.5; // Clamp(1.5/1.5) == 1.0
            TestEqual(TEXT("Legacy C^0 clamp saturates exact 1.0 at SpeedDiff == Ref"), OutClamp.LockTorqueNm, ExpectedLegacy, 1.e-12);

            TourDrivetrain::FDifferentialConfig TanhCfg = LegacyCfg;
            TanhCfg.bSmoothEngagementTanh = true;
            const auto OutTanh = TourDrivetrain::Split(TanhCfg, nullptr, 0.0, 81.5, 80.0, 3000.0, 3000.0, 0.34, 0.0, 0.80);
            const double ExpectedTanh = (90.0 + 12.0 * 1.5) * FMath::Tanh(1.0);
            TestEqual(TEXT("Opt-in C^infinity tanh matches exact (Preload+Viscous*|dw|)*tanh(dw/ref)"),
                OutTanh.LockTorqueNm, ExpectedTanh, 1.e-12);

            // Odd symmetry check
            const auto OutPos = TourDrivetrain::Split(TanhCfg, nullptr, 0.0, 82.0, 80.0, 3000.0, 3000.0, 0.34, 0.0, 0.80);
            const auto OutNeg = TourDrivetrain::Split(TanhCfg, nullptr, 0.0, 80.0, 82.0, 3000.0, 3000.0, 0.34, 0.0, 0.80);
            TestTrue(TEXT("C^infinity tanh LSD is strictly odd-symmetric across SpeedDiff sign"),
                FMath::IsNearlyEqual(OutPos.TorqueLeftNm, -OutNeg.TorqueLeftNm, 1.e-12) &&
                FMath::IsNearlyEqual(OutPos.LockTorqueNm, OutNeg.LockTorqueNm, 1.e-12));
        }

        // 1B. Verify all 5 GT3s against FGt3DiffTable, hairpin reduction (-52%..-57%), C^infinity continuity,
        //     and 2nd-gear WOT exit ramp differentiation.
        double ExitLockAt1900ByCar[5] = {};
        for (int32 CarIdx = 0; CarIdx < 5; ++CarIdx)
        {
            const ETourVehicleId Id = AllGt3Cars[CarIdx];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const FGt3DiffProfile& Diff = FGt3DiffTable::Find(Id);

            TestTrue(FString::Printf(TEXT("LSD SSOT %s binds Registry/Profile to FGt3DiffTable"), Entry.Id),
                Diff.VehicleId == Id &&
                FMath::IsNearlyEqual(Prof.LsdPreloadNm, Diff.PreloadNm, 1.e-9) &&
                FMath::IsNearlyEqual(Prof.LsdPowerLock, Diff.PowerLock, 1.e-9) &&
                FMath::IsNearlyEqual(Prof.LsdCoastLock, Diff.CoastLock, 1.e-9) &&
                FMath::IsNearlyEqual(Diff.ViscousNmPerRadS, 6.0, 1.e-9) &&
                Diff.LockSpeedRefRadS >= 1.8 && Diff.LockSpeedRefRadS <= 2.3 &&
                Diff.LockCapNm >= 1020.0 && Diff.LockCapNm <= 1120.0);

            // Hairpin zero-torque reduction vs legacy (40 Nm/(rad/s), C^0 Ref=1.5)
            const double LegacyHairpinZeroNm = (Prof.LsdPreloadNm + LegacyViscousNmPerRadS * HairpinDeltaOmega)
                * FMath::Clamp(HairpinDeltaOmega / LegacyLockRefRadS, -1.0, 1.0);
            double ZeroAxle = 0.0, ZeroLock = 0.0;
            ProbeLiveLsd(Prof, 0, HairpinSpeedMps, 0.0, HairpinDeltaOmega, false, ZeroAxle, ZeroLock);
            const double ReductionPct = 100.0 * (ZeroLock - LegacyHairpinZeroNm) / LegacyHairpinZeroNm;

            // Smooth tanh sweep across LockSpeedRefRadS (0..4.0 rad/s, 0.05 rad/s step)
            constexpr int32 FineSteps = 80;
            constexpr double StepDw = 0.05;
            TArray<double> FineLock;
            FineLock.Reserve(FineSteps + 1);
            bool bFineMono = true;
            double MaxSlopeJump = 0.0;
            for (int32 S = 0; S <= FineSteps; ++S)
            {
                const double Dw = S * StepDw;
                double DumAx = 0.0, L = 0.0;
                ProbeLiveLsd(Prof, 0, HairpinSpeedMps, 0.0, Dw, false, DumAx, L);
                FineLock.Add(L);
                if (S > 0 && L < FineLock[S - 1] - 1.e-9) bFineMono = false;
            }
            for (int32 S = 1; S < FineSteps; ++S)
            {
                const double SlopePrev = (FineLock[S] - FineLock[S - 1]) / StepDw;
                const double SlopeNext = (FineLock[S + 1] - FineLock[S]) / StepDw;
                MaxSlopeJump = FMath::Max(MaxSlopeJump, FMath::Abs(SlopeNext - SlopePrev));
            }
            // Legacy C^0 clamp had a sharp slope cliff > 55 Nm/(rad/s) right at dw == 1.5 rad/s.
            TestTrue(FString::Printf(
                    TEXT("LSD %s hairpin zero-torque %.2fNm (legacy %.2fNm, delta=%+.2f%% in [-57.5%%, -52.0%%]), smooth tanh maxSlopeJump=%.2f < 5.0"),
                    Entry.Id, ZeroLock, LegacyHairpinZeroNm, ReductionPct, MaxSlopeJump),
                FineLock[0] < 1.e-9 &&
                bFineMono &&
                ZeroLock >= 98.0 && ZeroLock <= 122.0 &&
                ReductionPct <= -52.0 && ReductionPct >= -57.5 &&
                MaxSlopeJump < 5.0);

            // Standardized +1900 Nm 2nd-gear full-throttle differentiation across all 5 GT3s
            TourDrivetrain::FDifferentialConfig Gt3Cfg;
            Gt3Cfg.Mode = TourDrivetrain::FDifferentialConfig::EMode::Lsd;
            Gt3Cfg.PreloadNm = Diff.PreloadNm;
            Gt3Cfg.PowerLock = Diff.PowerLock;
            Gt3Cfg.CoastLock = Diff.CoastLock;
            Gt3Cfg.LockingTorqueCapNm = Diff.LockCapNm;
            Gt3Cfg.ViscousNmPerRadPerSec = Diff.ViscousNmPerRadS;
            Gt3Cfg.LockSpeedRefRadPerSec = Diff.LockSpeedRefRadS;
            Gt3Cfg.bSmoothEngagementTanh = true;
            const auto Out1900 = TourDrivetrain::Split(
                Gt3Cfg, nullptr, 1900.0, 65.0 + 0.5 * HairpinDeltaOmega, 65.0 - 0.5 * HairpinDeltaOmega,
                5000.0, 5000.0, Prof.WheelRadiusForCorner(2), 0.0, Prof.HalfTrackM);
            ExitLockAt1900ByCar[CarIdx] = Out1900.LockTorqueNm;

            // Live 2nd-gear WOT exit probe through TourUltra::Step (must exceed legacy 660-700 Nm cap!)
            double ExitAxle = 0.0, ExitLock = 0.0;
            ProbeLiveLsd(Prof, 2, ExitSpeedMps, 1.0, HairpinDeltaOmega, true, ExitAxle, ExitLock);

            Print(FString::Printf(
                TEXT("lsd_p12 car=%s zeroLegacy=%.1fNm zeroNew=%.1fNm delta=%+.2f%% maxSlopeJump=%.2f lock1900=%.1fNm liveExitAxle=%.1fNm liveExitLock=%.1fNm"),
                Entry.Id, LegacyHairpinZeroNm, ZeroLock, ReductionPct, MaxSlopeJump,
                Out1900.LockTorqueNm, ExitAxle, ExitLock));

            TestTrue(FString::Printf(
                    TEXT("LSD %s 2nd-gear WOT exit lock %.1fNm (at +1900Nm: %.1fNm) rises cleanly above legacy 700Nm cap"),
                    Entry.Id, ExitLock, Out1900.LockTorqueNm),
                Out1900.LockTorqueNm > 820.0 && Out1900.LockTorqueNm < Diff.LockCapNm &&
                ExitLock > 760.0 && ExitLock <= Diff.LockCapNm + 1.e-6);
        }

        // Verify per-car 2nd-gear power-ramp ordering at +1900 Nm: 992 (0.50) > 720S (0.46) > Huracan (0.45) > M4 (0.44) > AMG (0.42)
        TestTrue(FString::Printf(
                TEXT("LSD 2nd-gear +1900Nm ramp differentiation: 992(%.1f) > 720S(%.1f) > Hur(%.1f) > M4(%.1f) > AMG(%.1f)"),
                ExitLockAt1900ByCar[1], ExitLockAt1900ByCar[4], ExitLockAt1900ByCar[0],
                ExitLockAt1900ByCar[3], ExitLockAt1900ByCar[2]),
            ExitLockAt1900ByCar[1] > ExitLockAt1900ByCar[4] &&
            ExitLockAt1900ByCar[4] > ExitLockAt1900ByCar[0] &&
            ExitLockAt1900ByCar[0] > ExitLockAt1900ByCar[3] &&
            ExitLockAt1900ByCar[3] > ExitLockAt1900ByCar[2] &&
            (ExitLockAt1900ByCar[1] - ExitLockAt1900ByCar[2]) > 140.0);
    }

    // =========================================================================
    // 2. 5-GT3 Per-Car EHPS Clip-Free FFB (120 / 180 / 240 km/h) + Over-Peak
    //    Lightening + 400 Hz DirectInput8 Peak Torque Sync
    // =========================================================================
    {
        // 2A. Default FEpsParams{} and SU7 EV lookup remain 100% untouched.
        const TourSteering::FEpsParams DefaultEps;
        const TourSteering::FEpsParams Su7Eps = TourSteering::FEpsParams::ForVehicle(ETourVehicleId::Su7Ultra);
        TestTrue(TEXT("Default FEpsParams{} and ForVehicle(Su7Ultra) stay bit-exact untouched"),
            FMath::IsNearlyEqual(DefaultEps.AssistLowSpeed, 0.72, 1.e-12) &&
            FMath::IsNearlyEqual(DefaultEps.AssistHighSpeed, 0.54, 1.e-12) &&
            FMath::IsNearlyEqual(DefaultEps.MaxAssistTorqueNm, 26.0, 1.e-12) &&
            FMath::IsNearlyEqual(DefaultEps.FfbPeakTorqueNm, 18.0, 1.e-12) &&
            FMath::IsNearlyEqual(Su7Eps.AssistLowSpeed, DefaultEps.AssistLowSpeed, 1.e-12) &&
            FMath::IsNearlyEqual(Su7Eps.AssistHighSpeed, DefaultEps.AssistHighSpeed, 1.e-12) &&
            FMath::IsNearlyEqual(Su7Eps.MaxAssistTorqueNm, DefaultEps.MaxAssistTorqueNm, 1.e-12) &&
            FMath::IsNearlyEqual(Su7Eps.FfbPeakTorqueNm, DefaultEps.FfbPeakTorqueNm, 1.e-12));

        struct FSpeedPoint
        {
            double Kph;
            double TargetLatG;
            double InitSteerDeg;
        };
        const FSpeedPoint Points[3] = {
            { 120.0, 1.30, 3.6 },
            { 180.0, 1.45, 2.0 },
            { 240.0, 1.75, 1.4 },
        };

        for (int32 CarIdx = 0; CarIdx < 5; ++CarIdx)
        {
            const ETourVehicleId Id = AllGt3Cars[CarIdx];
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourSteering::FEpsParams CarEps = TourSteering::FEpsParams::ForVehicle(Id);

            // Verify Gt3EpsTable match
            TestTrue(FString::Printf(TEXT("EHPS table %s matches FEpsParams::ForVehicle"), Entry.Id),
                TourSteering::Gt3EpsTable[CarIdx].VehicleId == Id &&
                FMath::IsNearlyEqual(CarEps.AssistLowSpeed, TourSteering::Gt3EpsTable[CarIdx].AssistLowSpeed, 1.e-12) &&
                FMath::IsNearlyEqual(CarEps.AssistHighSpeed, TourSteering::Gt3EpsTable[CarIdx].AssistHighSpeed, 1.e-12) &&
                FMath::IsNearlyEqual(CarEps.MaxAssistTorqueNm, TourSteering::Gt3EpsTable[CarIdx].MaxAssistTorqueNm, 1.e-12) &&
                FMath::IsNearlyEqual(CarEps.FfbPeakTorqueNm, TourSteering::Gt3EpsTable[CarIdx].FfbPeakTorqueNm, 1.e-12));

            // 2B. Closed-loop 120 / 180 / 240 km/h steady cornering zero-clipping verification
            double RimAtSpeed[3] = {};
            double PctAtSpeed[3] = {};
            for (int32 PIdx = 0; PIdx < 3; ++PIdx)
            {
                const double SpeedMps = Points[PIdx].Kph / 3.6;
                const double TargetG = Points[PIdx].TargetLatG;

                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, SpeedMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
                FBattery Pack;

                double SteerCmd = Points[PIdx].InitSteerDeg;
                double LatGSum = 0.0;
                double RimSum = 0.0;
                double NormSum = 0.0;
                int32 SteadyCnt = 0;
                bool bLedgerOk = true;

                for (int32 K = 0; K < 150; ++K)
                {
                    const double T = K * Dt60;
                    const double CurLatG = FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                    if (T >= 0.30)
                    {
                        SteerCmd = FMath::Clamp(SteerCmd + (TargetG - CurLatG) * 0.14, 0.3, 9.0);
                    }
                    const double Ramp = FMath::SmoothStep(0.0, 0.30, T);
                    TourContact::FControls C;
                    C.Steer = SteerCmd * Ramp;
                    C.Pedal = FMath::Clamp(0.55 + (SpeedMps - B.V.Size2D()) * 0.45, 0.0, 1.0);

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedgerOk = bLedgerOk && Res.Ledger.Validate();

                    if (T >= 1.90)
                    {
                        LatGSum += CurLatG;
                        RimSum += FMath::Abs(Res.Power.SteeringWheelTorqueNm);
                        NormSum += FMath::Abs(Res.Power.FfbNormalized);
                        ++SteadyCnt;
                    }
                }

                const double SteadyLatG = LatGSum / FMath::Max(1, SteadyCnt);
                const double SteadyRimNm = RimSum / FMath::Max(1, SteadyCnt);
                const double SteadyNorm = NormSum / FMath::Max(1, SteadyCnt);
                const double PeakPct = 100.0 * SteadyRimNm / CarEps.FfbPeakTorqueNm;
                RimAtSpeed[PIdx] = SteadyRimNm;
                PctAtSpeed[PIdx] = PeakPct;

                Print(FString::Printf(
                    TEXT("ehps_ffb car=%s kph=%.0f g=%.3f rim=%.2fNm peakRef=%.1fNm pct=%.1f%% norm=%.4f"),
                    Entry.Id, Points[PIdx].Kph, SteadyLatG, SteadyRimNm, CarEps.FfbPeakTorqueNm, PeakPct, SteadyNorm));

                TestTrue(FString::Printf(
                        TEXT("EHPS %s @ %.0f km/h steady G=%.3f ledger=%d"),
                        Entry.Id, Points[PIdx].Kph, SteadyLatG, bLedgerOk ? 1 : 0),
                    FMath::Abs(SteadyLatG - TargetG) < 0.12 && bLedgerOk);
            }

            // Strict RFC Pillar 2B gates:
            //  - 180 km/h (1.45g): linear in [58%, 76%]
            //  - 240 km/h (1.75g): strictly < 100% (zero hard-clamp flat-topping at 35 Nm)
            //  - Strictly builds with speed/downforce: 120 < 180 < 240
            TestTrue(FString::Printf(
                    TEXT("EHPS %s clip-free curve: 120=%.1f%%, 180=%.1f%% in [58%%,76%%], 240=%.1f%% < 100%% (rim=%.2f < %.1f)"),
                    Entry.Id, PctAtSpeed[0], PctAtSpeed[1], PctAtSpeed[2], RimAtSpeed[2], CarEps.FfbPeakTorqueNm),
                PctAtSpeed[0] >= 40.0 && PctAtSpeed[0] <= 60.0 &&
                PctAtSpeed[1] >= 58.0 && PctAtSpeed[1] <= 76.0 &&
                PctAtSpeed[2] > PctAtSpeed[1] && PctAtSpeed[2] < 100.0 &&
                RimAtSpeed[0] < RimAtSpeed[1] && RimAtSpeed[1] < RimAtSpeed[2] &&
                RimAtSpeed[2] < CarEps.FfbPeakTorqueNm);

            // 2C. Analytic 1.35*Fz0 & 2.0*Fz0 front-axle over-peak lightening with per-car EHPS
            {
                const TourTireMF62::FMF62Params FrontTire = TourTireMF62::FMF62Params::ForGt3Axle(Id, true);
                const auto& SuspLut = TourContact::GetSuspensionLutForVehicle(Id);
                TourSteering::FSteerGeometry Geo;
                Geo.WheelbaseM = Prof.WheelbaseM;
                Geo.TrackM = Prof.TrackM;
                Geo.SteeringRatio = Entry.SteeringRatio;
                Geo.MechanicalTrailM = 0.5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
                Geo.ScrubRadiusM = 0.5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);

                const double LoadN = FrontTire.NominalLoadN * 1.35;
                double PeakFy = 0.0, AlphaFy = 0.0, PeakFfb = 0.0, AlphaFfb = 0.0;
                constexpr int32 NumSteps = 64;
                TArray<double> FfbCurve;
                FfbCurve.Reserve(NumSteps + 1);
                for (int32 S = 0; S <= NumSteps; ++S)
                {
                    const double AlphaDeg = S * 0.25;
                    TourTireMF62::FMF62Input Tin;
                    Tin.LoadN = LoadN;
                    Tin.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
                    Tin.ForwardSpeedMps = 50.0;
                    const TourTireMF62::FMF62Output Tout = TourTireMF62::Evaluate(Tin, FrontTire);

                    TourSteering::FAxleSteerForces Axle;
                    Axle.LeftFyN = Tout.FyN;
                    Axle.RightFyN = Tout.FyN;
                    Axle.LeftAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.RightAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.MeanSlipAngleRad = Tin.SlipAngleRad;
                    const TourSteering::FSteerFeedback Fb = TourSteering::FeedbackFromFrontAxle(Axle, Geo, 50.0, CarEps);

                    FfbCurve.Add(Fb.SteeringWheelTorqueNm);
                    if (Tout.FyN > PeakFy) { PeakFy = Tout.FyN; AlphaFy = AlphaDeg; }
                    if (Fb.SteeringWheelTorqueNm > PeakFfb) { PeakFfb = Fb.SteeringWheelTorqueNm; AlphaFfb = AlphaDeg; }
                }

                const int32 PeakIdx = FMath::RoundToInt32(AlphaFfb / 0.25);
                const int32 EndIdx = FMath::Min(NumSteps, FMath::RoundToInt32((AlphaFy + 3.0) / 0.25));
                int32 Reversals = 0;
                double Prev = FfbCurve[PeakIdx];
                for (int32 Idx = PeakIdx + 1; Idx <= EndIdx; ++Idx)
                {
                    if (FfbCurve[Idx] > Prev + 1.e-4) ++Reversals;
                    Prev = FfbCurve[Idx];
                }
                const double DropPct = 100.0 * (PeakFfb - FfbCurve[EndIdx]) / FMath::Max(1.e-6, PeakFfb);
                const double LeadDeg = AlphaFy - AlphaFfb;

                Print(FString::Printf(
                    TEXT("ehps_overpeak car=%s peakFfb=%.2fNm@%.2fdeg peakFy@%.2fdeg lead=%.2fdeg drop=%.1f%% rev=%d"),
                    Entry.Id, PeakFfb, AlphaFfb, AlphaFy, LeadDeg, DropPct, Reversals));

                TestTrue(FString::Printf(
                        TEXT("EHPS %s over-peak lightening: lead=%.2fdeg >= 1.5, drop=%.1f%% >= 60%%, unclipped %.2f < %.1f, rev=%d"),
                        Entry.Id, LeadDeg, DropPct, PeakFfb, CarEps.FfbPeakTorqueNm, Reversals),
                    LeadDeg >= 1.50 &&
                    DropPct >= 60.0 &&
                    PeakFfb < CarEps.FfbPeakTorqueNm &&
                    Reversals == 0);
            }

            // 2D. 400 Hz DirectInput8 FTourFfbChannel peak torque sync verification
            {
                FTourFfbChannel Channel;
                FTourFfbSnapshot PubSnap{};
                PubSnap.TimestampS = 10.0;
                PubSnap.bActive = 1;
                PubSnap.Gain = 1.0;
                PubSnap.Damping = 0.0;
                PubSnap.FfbPeakTorqueNm = CarEps.FfbPeakTorqueNm;
                PubSnap.SteeringWheelTorqueNm = 0.5 * CarEps.FfbPeakTorqueNm;
                PubSnap.SpeedMps = 50.0;
                Channel.Publish(PubSnap);

                FTourFfbSnapshot ReadSnap{};
                const bool bReadOk = Channel.ReadLatest(ReadSnap);
                FTourFfbWorkerConfig WorkerCfg;
                double WatchdogScale = 1.0;
                const double WheelNorm = EvaluateWheelFfbCommand(ReadSnap, 10.0025, 0.0, WorkerCfg, WatchdogScale);
                // Also verify that 18.0 Nm rim torque normalizes to 18.0 / 18.5 = 0.973 on AMG/M4 vs 1.0 on Huracan/992/720S.
                FTourFfbSnapshot Ref18Snap = ReadSnap;
                Ref18Snap.SteeringWheelTorqueNm = 18.0;
                const double NormAt18Nm = EvaluateWheelFfbCommand(Ref18Snap, 10.0025, 0.0, WorkerCfg, WatchdogScale);
                const bool bHigherPeakCar = (CarEps.FfbPeakTorqueNm > 18.1);
                TestTrue(FString::Printf(
                        TEXT("400 Hz FFB channel %s syncs FfbPeakTorqueNm=%.1fNm -> half-peak=%.4f, 18Nm=%.4f"),
                        Entry.Id, ReadSnap.FfbPeakTorqueNm, WheelNorm, NormAt18Nm),
                    bReadOk &&
                    FMath::IsNearlyEqual(ReadSnap.FfbPeakTorqueNm, CarEps.FfbPeakTorqueNm, 1.e-9) &&
                    FMath::IsNearlyEqual(WheelNorm, 0.5, 1.e-6) &&
                    (!bHigherPeakCar || NormAt18Nm < 0.99));
            }
        }
    }

    // =========================================================================
    // 3. Xiaomi SU7 Ultra EV Bit-Exact Telemetry Hash Lock (0xABADB4E0010E52CC)
    // =========================================================================
    {
        const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
        const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);

        FVehicleState VS;
        VS.ApplyProfile(Su7Prof);
        TourContact::FBody B = MakeSu7Body(0.0);
        FBattery Pack;

        uint64 Hash = 1469598103934665603ull;
        constexpr int32 TotalFrames = 570; // 9.50 s at 60 Hz outer / 960 Hz inner
        for (int32 K = 0; K < TotalFrames; ++K)
        {
            const double T = K * Dt60;
            TourContact::FControls C;
            if (T < 4.0)
            {
                C.Pedal = 1.0;
            }
            else if (T < 6.5)
            {
                C.Pedal = 0.28;
                C.Steer = 2.5;
            }
            else
            {
                C.Brake = 1.0;
            }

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

        static constexpr uint64 ExpectedSu7EvTelemetryHash = 0xABADB4E0010E52CCull;
        Print(FString::Printf(TEXT("su7_hash=0x%016llX expected=0x%016llX"),
            static_cast<unsigned long long>(Hash),
            static_cast<unsigned long long>(ExpectedSu7EvTelemetryHash)));
        TestEqual(TEXT("SU7 Ultra EV bit-exact telemetry hash 0xABADB4E0010E52CC (0 ULP drift)"),
            Hash, ExpectedSu7EvTelemetryHash);
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
