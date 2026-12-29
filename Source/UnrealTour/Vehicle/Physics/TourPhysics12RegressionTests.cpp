#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourContact.h"
#include "TourDrivetrain.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSuspensionGeometry.h"
#include "TourTireMF62.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 448 — Physics 1.2 Step 0: Pre-Upgrade Baseline Regression & Brake/LSD/FFB
// Guardrail Suite (RFC Item 444 Section 4 Step 0, zero production code edits).
//
// Locks all pre-upgrade non-regression invariants across all 5 FIA GT3 cars
// (Huracan GT3 EVO2, Porsche 992 GT3 R, Mercedes-AMG GT3 Evo, BMW M4 GT3,
// McLaren 720S GT3) + Xiaomi SU7 Ultra EV bit-exact hash lock, while recording exact
// pre-upgrade telemetry baselines so Pillars 1 & 2 (Mechanical Balance Bar, Drexler
// LSD ramp/tanh, 5-car EHPS unclipped FFB) pass 100% unchanged without modifying this test:
//   1. P12-G1 Baseline: Brake hardware & non-EBD clamping audit (992/720S 1.50x clamp),
//      omniscient EBD drift logging, 200->0 & 100->0 stopping bands, & trail-braking stability.
//   2. P12-G2 Baseline: Drexler LSD zero-torque hairpin viscous drag (40 N*m/(rad/s) audit),
//      DeltaOmega continuity sweep, coast lock, & 2nd-gear WOT exit cap audit.
//   3. P12-G3 Baseline: Closed-loop 120 / 180 / 240 km/h FFB clipping audit, 180 km/h
//      over-driven post-peak lightening audit, & 1.35*Fz0 FFB peak-lead readability.
//   4. P12-G4 Baseline: Rain Wave 1B dry / wet WHB (1.0 mm) / split-mu 160->0 heavy braking
//      compatibility & cast-iron vs CCB rotor wet-film wipe verification.
//   5. P12-G5 Baseline: 5-GT3 playable-feel 180 km/h step-steer & 65 km/h hairpin guardrails.
//   6. P12-G6 Baseline: FForceLedger 60/60 closure, SU7 Ultra EV bit-exact hash
//      0xABADB4E0010E52CC, and SU7 road-EBD + default FEpsParams{} isolation lock.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics12BaselineGuardrailsTest,
    "UnrealTour.Physics.Physics12BaselineGuardrails",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics12BaselineGuardrailsTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS12_BASE %s"), *Line);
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
    // SECTION 1 (P12-G1 Baseline): Brake Balance, EBD Drift, Hardware Clamping
    // Audit, 200->0 & 100->0 Stopping Bands, & Trail-Braking Stability (5 GT3s)
    // =========================================================================
    {
        const TourSettings::FTourSettings DefaultSettings;
        const TourSettings::FTourSettings AiSettings = TourSettings::MakeAiParticipantSettings(DefaultSettings);

        auto RunStraightStop = [&](const FVehicleEntry& Entry, const FVehicleProfile& Prof, double TargetKph,
            double& OutDistM, double& OutEntryKph, double& OutPeakDecelG,
            int32& OutEbdEnabled, double& OutMeanEbdShare, double& OutPeakEbdShare,
            double& OutMaxYawDps, double& OutMaxSlipDeg, bool& bOutAbsActive, bool& bOutLedgerOk)
        {
            const double TargetMps = TargetKph / 3.6;
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            InitRunningGear(VS, Prof, TargetMps);
            TourContact::FBody B = MakeGt3Body(Entry, Prof, TargetMps);
            FBattery Pack;

            constexpr int32 SettleFrames = 21; // 0.35 s aero/suspension settle
            double BrakeStartX = 0.0;
            double PrevX = 0.0;
            double PrevVx = TargetMps;
            bool bBraking = false;
            OutDistM = 0.0;
            OutEntryKph = TargetKph;
            OutPeakDecelG = 0.0;
            OutEbdEnabled = VS.BrakeControllerConfig.Ebd.bEnabled ? 1 : 0;
            double EbdSum = 0.0;
            int32 EbdCnt = 0;
            OutPeakEbdShare = 0.0;
            OutMaxYawDps = 0.0;
            OutMaxSlipDeg = 0.0;
            bOutAbsActive = false;
            bOutLedgerOk = true;

            for (int32 K = 0; K < 420; ++K) // up to 7.0 s
            {
                TourContact::FControls C;
                if (K < SettleFrames)
                {
                    C.Pedal = FMath::Clamp(0.45 + (TargetMps - B.V.X) * 0.65, 0.0, 1.0);
                }
                else
                {
                    if (!bBraking)
                    {
                        bBraking = true;
                        BrakeStartX = B.X.X;
                        OutEntryKph = B.V.X * 3.6;
                    }
                    const double BrakeT = (K - SettleFrames) * Dt60;
                    C.Brake = FMath::Clamp(BrakeT / 0.05, 0.0, 1.0);
                }

                PrevX = B.X.X;
                PrevVx = B.V.X;

                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                bOutLedgerOk = bOutLedgerOk && Res.Ledger.Validate();

                if (bBraking)
                {
                    const double DecelG = -(Res.Force.X) / (Prof.MassKg * 9.81);
                    OutPeakDecelG = FMath::Max(OutPeakDecelG, DecelG);
                    OutEbdEnabled = Res.Power.bEbdEnabled ? 1 : 0;
                    if (B.V.X > 5.0)
                    {
                        OutPeakEbdShare = FMath::Max(OutPeakEbdShare, Res.Power.BrakeEbdFrontShare);
                        EbdSum += Res.Power.BrakeEbdFrontShare;
                        ++EbdCnt;
                    }
                    OutMaxYawDps = FMath::Max(OutMaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                    if (B.V.X > 3.0)
                    {
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        OutMaxSlipDeg = FMath::Max(OutMaxSlipDeg, SlipDeg);
                    }
                    if (Res.Power.bBrakeAbsActive)
                    {
                        bOutAbsActive = true;
                    }
                    if (B.V.X <= 0.25)
                    {
                        const double Frac = (PrevVx > B.V.X + 1.e-6)
                            ? FMath::Clamp((PrevVx - 0.25) / (PrevVx - B.V.X), 0.0, 1.0)
                            : 1.0;
                        const double StopX = FMath::Lerp(PrevX, B.X.X, Frac);
                        OutDistM = StopX - BrakeStartX;
                        break;
                    }
                }
            }
            if (OutDistM <= 0.0)
            {
                OutDistM = B.X.X - BrakeStartX;
            }
            OutMeanEbdShare = (EbdCnt > 0) ? (EbdSum / EbdCnt) : VS.BrakeControllerConfig.Ebd.BaseFrontShare;
        };

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourBrakeController::FGt3BrakeProfile& BrakeProf = TourBrakeController::FGt3BrakeTable::Find(Id);
            const TourBrakeController::FControllerConfig BrakeCfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);

            // --- 1A: Hardware Inherent Bias, Non-EBD Clamping Audit & Suspension FrontBrakeShare ---
            const double HwBaseShare = TourBrakeHardware::FrontTorqueShare(BrakeCfg.Hardware);
            TourBrakeHardware::FThermalContext WarmThermal;
            WarmThermal.PadTempC = 250.0;
            WarmThermal.DiscSurfaceC = 250.0;
            WarmThermal.FluidTempC = 40.0;
            const TourBrakeHardware::FCornerHydraulics EvalF = TourBrakeHardware::EvaluateCorner(
                BrakeCfg.Hardware, true, 1.0, BrakeProf.EbdBaseFrontShare, 1.0, WarmThermal);
            const TourBrakeHardware::FCornerHydraulics EvalR = TourBrakeHardware::EvaluateCorner(
                BrakeCfg.Hardware, false, 1.0, BrakeProf.EbdBaseFrontShare, 1.0, WarmThermal);
            const double NoEbdActualShare = EvalF.TorqueAtPressureNm
                / FMath::Max(1.e-6, EvalF.TorqueAtPressureNm + EvalR.TorqueAtPressureNm);
            const double NoEbdErrPct = (NoEbdActualShare - BrakeProf.EbdBaseFrontShare) * 100.0;
            const double GeomFrontBrakeShare = TourSuspension::FVehicleGeometry::MakeForVehicle(Id).FrontLeft.Hardpoints.BrakeShare;

            FVehicleState VsPlayer;
            VsPlayer.ApplyProfile(Prof);
            TourSettings::InitializePhysics(DefaultSettings, VsPlayer);
            FVehicleState VsAi;
            VsAi.ApplyProfile(Prof);
            TourSettings::InitializePhysics(AiSettings, VsAi);

            Print(FString::Printf(
                TEXT("p12_brake_hw car=%s targetBias=%.2f%% hwBaseShare=%.2f%% noEbdShare=%.2f%% noEbdErr=%+.2f%% frontBar=%.1f rearBar=%.1f frontNm=%.0f rearNm=%.0f geomShare=%.3f cfgEbd=%d cfgPerWhl=%d playerEbd=%d aiEbd=%d"),
                Entry.Id, BrakeProf.EbdBaseFrontShare * 100.0, HwBaseShare * 100.0,
                NoEbdActualShare * 100.0, NoEbdErrPct,
                EvalF.LinePressureBar, EvalR.LinePressureBar,
                EvalF.TorqueAtPressureNm, EvalR.TorqueAtPressureNm,
                GeomFrontBrakeShare,
                BrakeCfg.Ebd.bEnabled ? 1 : 0, BrakeCfg.Ebd.bPerWheel ? 1 : 0,
                VsPlayer.BrakeControllerConfig.Ebd.bEnabled ? 1 : 0,
                VsAi.BrakeControllerConfig.Ebd.bEnabled ? 1 : 0));

            TestTrue(FString::Printf(
                    TEXT("P12-G1 %s brake hardware finite & in GT3 envelope (noEbd=%.2f%%, err=%+.2f%%, F=%.0fNm R=%.0fNm)"),
                    Entry.Id, NoEbdActualShare * 100.0, NoEbdErrPct, EvalF.TorqueAtPressureNm, EvalR.TorqueAtPressureNm),
                FMath::IsFinite(EvalF.TorqueAtPressureNm) && FMath::IsFinite(EvalR.TorqueAtPressureNm) &&
                EvalF.LinePressureBar > 80.0 && EvalR.LinePressureBar > 60.0 &&
                EvalF.TorqueAtPressureNm > 3000.0 && EvalR.TorqueAtPressureNm > 1800.0 &&
                NoEbdActualShare >= 0.54 && NoEbdActualShare <= 0.68 &&
                FMath::Abs(NoEbdErrPct) < 2.0 &&
                FMath::Abs(GeomFrontBrakeShare - BrakeProf.EbdBaseFrontShare) <= 0.035);

            // --- 1B: Closed-Loop 200->0 & 100->0 Heavy Straight-Line Braking ---
            double Dist200 = 0.0, Entry200 = 0.0, PeakG200 = 0.0, MeanEbd200 = 0.0, PeakEbd200 = 0.0, Yaw200 = 0.0, Slip200 = 0.0;
            int32 EbdOn200 = 0;
            bool bAbs200 = false, bLed200 = true;
            RunStraightStop(Entry, Prof, 200.0, Dist200, Entry200, PeakG200,
                EbdOn200, MeanEbd200, PeakEbd200, Yaw200, Slip200, bAbs200, bLed200);

            double Dist100 = 0.0, Entry100 = 0.0, PeakG100 = 0.0, MeanEbd100 = 0.0, PeakEbd100 = 0.0, Yaw100 = 0.0, Slip100 = 0.0;
            int32 EbdOn100 = 0;
            bool bAbs100 = false, bLed100 = true;
            RunStraightStop(Entry, Prof, 100.0, Dist100, Entry100, PeakG100,
                EbdOn100, MeanEbd100, PeakEbd100, Yaw100, Slip100, bAbs100, bLed100);

            const double EbdDriftPct200 = (PeakEbd200 - BrakeProf.EbdBaseFrontShare) * 100.0;

            Print(FString::Printf(
                TEXT("p12_brake_stop car=%s dist200=%.2fm entry200=%.2fkph dist100=%.2fm entry100=%.2fkph peakDecelG=%.2f ebdOn=%d targetBias=%.2f%% meanEbd200=%.2f%% peakEbd200=%.2f%% drift200=%+.2f%% maxYaw200=%.3fdps maxSlip200=%.3fdeg abs200=%d"),
                Entry.Id, Dist200, Entry200, Dist100, Entry100, PeakG200,
                EbdOn200, BrakeProf.EbdBaseFrontShare * 100.0,
                MeanEbd200 * 100.0, PeakEbd200 * 100.0, EbdDriftPct200,
                Yaw200, Slip200, bAbs200 ? 1 : 0));

            TestTrue(FString::Printf(
                    TEXT("P12-G1 %s straight stop band: 200->0=%.2fm [88..115], 100->0=%.2fm [23..34], yaw=%.3fdps < 2.0, abs=%d, ledger=%d"),
                    Entry.Id, Dist200, Dist100, FMath::Max(Yaw200, Yaw100), bAbs200 ? 1 : 0, (bLed200 && bLed100) ? 1 : 0),
                Dist200 >= 88.0 && Dist200 <= 115.0 &&
                Dist100 >= 23.0 && Dist100 <= 34.0 &&
                Yaw200 < 2.0 && Yaw100 < 2.0 &&
                Slip200 < 2.0 && Slip100 < 2.0 &&
                bAbs200 && bLed200 && bLed100);

            // --- 1C: Closed-Loop 180 km/h Trail-Braking Corner Entry (Bosch M5 Yaw-Aware ABS) ---
            {
                const double EntryMps = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, EntryMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, EntryMps);
                FBattery Pack;

                double PeakYawDps = 0.0;
                double FinalYawDps = 0.0;
                double MaxSlipDeg = 0.0;
                double PeakFlTrim = 0.0;
                double PeakRlTrim = 0.0;
                bool bTrailAbs = false;
                bool bTrailLedger = true;

                for (int32 K = 0; K < 114; ++K) // 0.25 s settle + 1.65 s trail-brake turn-in
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    if (T < 0.25)
                    {
                        C.Pedal = FMath::Clamp(0.50 + (EntryMps - B.V.Size2D()) * 0.45, 0.0, 1.0);
                    }
                    else
                    {
                        const double TB = T - 0.25;
                        const double BrakeRamp = FMath::Clamp(TB / 0.06, 0.0, 1.0);
                        const double TrailFrac = FMath::Lerp(0.85, 0.20, FMath::Clamp((TB - 0.15) / 1.15, 0.0, 1.0));
                        C.Brake = BrakeRamp * TrailFrac;
                        C.Steer = 2.2 * FMath::SmoothStep(0.0, 0.30, TB);
                    }

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bTrailLedger = bTrailLedger && Res.Ledger.Validate();

                    if (T >= 0.25)
                    {
                        const double YawDps = FMath::Abs(FMath::RadiansToDegrees(B.W.Z));
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        PeakYawDps = FMath::Max(PeakYawDps, YawDps);
                        MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);
                        PeakFlTrim = FMath::Max(PeakFlTrim, FMath::Abs(Res.Power.EbdFrontLeftTrim));
                        PeakRlTrim = FMath::Max(PeakRlTrim, FMath::Abs(Res.Power.EbdRearLeftTrim));
                        if (Res.Power.bBrakeAbsActive) bTrailAbs = true;
                        if (K == 113) FinalYawDps = YawDps;
                    }
                }

                Print(FString::Printf(
                    TEXT("p12_trail_brake car=%s peakYaw=%.2fdps finalYaw=%.2fdps maxSlip=%.2fdeg endKph=%.1f flTrim=%.4f rlTrim=%.4f abs=%d"),
                    Entry.Id, PeakYawDps, FinalYawDps, MaxSlipDeg, B.V.Size2D() * 3.6,
                    PeakFlTrim, PeakRlTrim, bTrailAbs ? 1 : 0));

                TestTrue(FString::Printf(
                        TEXT("P12-G1 %s trail-braking stability: yaw %.2fdps in (5, 55), slip %.2fdeg < 12deg, ledger=%d"),
                        Entry.Id, PeakYawDps, MaxSlipDeg, bTrailLedger ? 1 : 0),
                    PeakYawDps > 5.0 && PeakYawDps < 55.0 &&
                    MaxSlipDeg < 12.0 &&
                    bTrailLedger);
            }
        }
    }

    // =========================================================================
    // SECTION 2 (P12-G2 Baseline): Drexler LSD Hairpin Viscous Drag, DeltaOmega
    // Continuity Sweep, Coast Lock, & 2nd-Gear WOT Exit Cap Audit (All 5 GT3s)
    // =========================================================================
    {
        constexpr double HairpinSpeedMps = 65.0 / 3.6;
        constexpr double ExitSpeedMps = 80.0 / 3.6;
        constexpr double HairpinDeltaOmega = 3.72; // rad/s (La Source / Club Ackermann wheel-speed split)
        constexpr double Dt960 = 1.0 / 960.0;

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

            // Settle engine/clutch torque over 30 ms for loaded 2nd-gear probes; 1 step for Neutral zero-torque.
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

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            double ZeroAxle = 0.0, ZeroLock = 0.0;
            ProbeLiveLsd(Prof, 0, HairpinSpeedMps, 0.0, HairpinDeltaOmega, false, ZeroAxle, ZeroLock);

            double CoastAxle = 0.0, CoastLock = 0.0;
            ProbeLiveLsd(Prof, 2, HairpinSpeedMps, 0.0, HairpinDeltaOmega, false, CoastAxle, CoastLock);

            double ExitAxle = 0.0, ExitLock = 0.0;
            ProbeLiveLsd(Prof, 2, ExitSpeedMps, 1.0, HairpinDeltaOmega, true, ExitAxle, ExitLock);

            // DeltaOmega continuity sweep 0.00..4.00 rad/s (0.25 rad/s step) in Neutral (zero torque).
            constexpr int32 NumSweep = 16;
            TArray<double> SweepLock;
            SweepLock.Reserve(NumSweep + 1);
            bool bMonotonic = true;
            double MaxSlopeJump = 0.0;
            for (int32 S = 0; S <= NumSweep; ++S)
            {
                const double Dw = S * 0.25;
                double DummyAxle = 0.0, L = 0.0;
                ProbeLiveLsd(Prof, 0, HairpinSpeedMps, 0.0, Dw, false, DummyAxle, L);
                SweepLock.Add(L);
                if (S > 0 && L < SweepLock[S - 1] - 1.e-6)
                {
                    bMonotonic = false;
                }
            }
            for (int32 S = 1; S < NumSweep; ++S)
            {
                const double SlopeBefore = (SweepLock[S] - SweepLock[S - 1]) / 0.25;
                const double SlopeAfter = (SweepLock[S + 1] - SweepLock[S]) / 0.25;
                MaxSlopeJump = FMath::Max(MaxSlopeJump, FMath::Abs(SlopeAfter - SlopeBefore));
            }

            Print(FString::Printf(
                TEXT("p12_lsd car=%s preload=%.0f pwr=%.2f cst=%.2f lockAt0=%.2f lockAt1=%.2f lockAt15=%.2f lockAt2=%.2f zeroTq372=%.2fNm coastAxle=%.1fNm coastLock=%.2fNm exitAxle=%.1fNm exitLock=%.2fNm maxSlopeJump=%.2f"),
                Entry.Id, Prof.LsdPreloadNm, Prof.LsdPowerLock, Prof.LsdCoastLock,
                SweepLock[0], SweepLock[4], SweepLock[6], SweepLock[8],
                ZeroLock, CoastAxle, CoastLock, ExitAxle, ExitLock, MaxSlopeJump));

            TestTrue(FString::Printf(
                    TEXT("P12-G2 %s LSD invariants: lock(0)=%.3f, monotonic=%d, zeroTq=%.1fNm [60..300], coast=%.1f > zeroTq, exit=%.1fNm [600..1250]"),
                    Entry.Id, SweepLock[0], bMonotonic ? 1 : 0, ZeroLock, CoastLock, ExitLock),
                FMath::IsFinite(ZeroLock) && FMath::IsFinite(CoastLock) && FMath::IsFinite(ExitLock) &&
                SweepLock[0] < 1.e-6 &&
                bMonotonic &&
                ZeroLock >= 60.0 && ZeroLock <= 300.0 &&
                CoastLock > ZeroLock + 10.0 &&
                ExitAxle > 1200.0 &&
                ExitLock >= 600.0 && ExitLock <= 1250.0 &&
                ExitLock > ZeroLock + 200.0);
        }
    }

    // =========================================================================
    // SECTION 3 (P12-G3 Baseline): 5-Car Closed-Loop 120 / 180 / 240 km/h FFB
    // Clipping Audit, 180 km/h Over-Driven Lightening, & 1.35*Fz0 Readability
    // =========================================================================
    {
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

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            double RimAtSpeed[3] = {};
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
                double FrontLoadSum = 0.0;
                int32 SteadyCnt = 0;
                double MaxSlipDeg = 0.0;
                bool bLedgerOk = true;

                for (int32 K = 0; K < 150; ++K) // 2.50 s
                {
                    const double T = K * Dt60;
                    const double CurLatG = FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                    if (T >= 0.30)
                    {
                        const double ErrG = TargetG - CurLatG;
                        SteerCmd = FMath::Clamp(SteerCmd + ErrG * 0.14, 0.3, 9.0);
                    }
                    const double Ramp = FMath::SmoothStep(0.0, 0.30, T);
                    TourContact::FControls C;
                    C.Steer = SteerCmd * Ramp;
                    C.Pedal = FMath::Clamp(0.55 + (SpeedMps - B.V.Size2D()) * 0.45, 0.0, 1.0);

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedgerOk = bLedgerOk && Res.Ledger.Validate();

                    const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                    MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);

                    if (T >= 1.90)
                    {
                        LatGSum += CurLatG;
                        RimSum += FMath::Abs(Res.Power.SteeringWheelTorqueNm);
                        NormSum += FMath::Abs(Res.Power.FfbNormalized);
                        FrontLoadSum += (Res.Tires[0].LoadN + Res.Tires[1].LoadN);
                        ++SteadyCnt;
                    }
                }

                const double SteadyLatG = LatGSum / FMath::Max(1, SteadyCnt);
                const double SteadyRimNm = RimSum / FMath::Max(1, SteadyCnt);
                const double SteadyNorm = NormSum / FMath::Max(1, SteadyCnt);
                const double FrontLoadN = FrontLoadSum / FMath::Max(1, SteadyCnt);
                const double ClipPct18 = 100.0 * SteadyRimNm / TourSteering::DefaultFfbPeakTorqueNm;
                RimAtSpeed[PIdx] = SteadyRimNm;

                Print(FString::Printf(
                    TEXT("p12_ffb_speed car=%s kph=%.0f targetG=%.2f actualG=%.3f frontLoadN=%.0f rimNm=%.2f ffbNorm=%.4f clipPct18=%.1f%% maxSlip=%.2fdeg"),
                    Entry.Id, Points[PIdx].Kph, TargetG, SteadyLatG, FrontLoadN,
                    SteadyRimNm, SteadyNorm, ClipPct18, MaxSlipDeg));

                TestTrue(FString::Printf(
                        TEXT("P12-G3 %s @ %.0f km/h (%.2fg): actualG=%.3f, rim=%.2fNm in [5..35], norm=%.3f in [0.25..1], slip=%.2fdeg < 12, ledger=%d"),
                        Entry.Id, Points[PIdx].Kph, TargetG, SteadyLatG, SteadyRimNm, SteadyNorm, MaxSlipDeg, bLedgerOk ? 1 : 0),
                    FMath::Abs(SteadyLatG - TargetG) < 0.12 &&
                    SteadyRimNm >= 5.0 && SteadyRimNm <= TourSteering::DefaultServoTorqueLimitNm + 1.e-6 &&
                    SteadyNorm >= 0.25 && SteadyNorm <= 1.0 + 1.e-6 &&
                    MaxSlipDeg < 12.0 &&
                    bLedgerOk);
            }

            TestTrue(FString::Printf(
                    TEXT("P12-G3 %s FFB builds with speed/downforce: 120(%.2f) <= 180(%.2f) <= 240(%.2f)"),
                    Entry.Id, RimAtSpeed[0], RimAtSpeed[1], RimAtSpeed[2]),
                RimAtSpeed[1] >= RimAtSpeed[0] * 0.95 &&
                RimAtSpeed[2] >= RimAtSpeed[1] * 0.95);

            // --- 3B: Closed-Loop 180 km/h Over-Driven Ramp (Post-Peak FFB Lightening Audit) ---
            {
                const double Speed180 = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, Speed180);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed180);
                FBattery Pack;

                double PeakRimNm = 0.0;
                double MinPostPeakRimNm = 1.e9;
                double PeakNorm = 0.0;
                double MinPostPeakNorm = 1.e9;
                double PeakAlphaDeg = 0.0;
                int32 PeakRimK = 0;

                TArray<double> RimHist;
                TArray<double> NormHist;
                RimHist.Reserve(120);
                NormHist.Reserve(120);

                for (int32 K = 0; K < 120; ++K) // 2.00 s ramp 0 -> 5.8 deg road wheel
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    C.Steer = 5.8 * FMath::Clamp(T / 1.80, 0.0, 1.0);
                    C.Pedal = FMath::Clamp(0.65 + (Speed180 - B.V.Size2D()) * 0.45, 0.0, 1.0);

                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    const double Rim = FMath::Abs(Res.Power.SteeringWheelTorqueNm);
                    const double Norm = FMath::Abs(Res.Power.FfbNormalized);
                    const double FrontAlphaDeg = FMath::RadiansToDegrees(
                        0.5 * (FMath::Abs(Res.Tires[0].SlipAngleRad) + FMath::Abs(Res.Tires[1].SlipAngleRad)));
                    RimHist.Add(Rim);
                    NormHist.Add(Norm);
                    PeakAlphaDeg = FMath::Max(PeakAlphaDeg, FrontAlphaDeg);
                    if (Rim > PeakRimNm)
                    {
                        PeakRimNm = Rim;
                        PeakRimK = K;
                    }
                    PeakNorm = FMath::Max(PeakNorm, Norm);
                }

                for (int32 K = PeakRimK; K < RimHist.Num(); ++K)
                {
                    MinPostPeakRimNm = FMath::Min(MinPostPeakRimNm, RimHist[K]);
                    MinPostPeakNorm = FMath::Min(MinPostPeakNorm, NormHist[K]);
                }
                const double RimDropPct = 100.0 * FMath::Max(0.0, PeakRimNm - MinPostPeakRimNm) / FMath::Max(1.e-6, PeakRimNm);
                const double NormDropPct = 100.0 * FMath::Max(0.0, PeakNorm - MinPostPeakNorm) / FMath::Max(1.e-6, PeakNorm);

                Print(FString::Printf(
                    TEXT("p12_ffb_overdrive car=%s peakAlpha=%.2fdeg peakRim=%.2fNm postRim=%.2fNm rimDrop=%.1f%% peakNorm=%.3f postNorm=%.3f normDrop=%.1f%%"),
                    Entry.Id, PeakAlphaDeg, PeakRimNm, MinPostPeakRimNm, RimDropPct,
                    PeakNorm, MinPostPeakNorm, NormDropPct));
            }

            // --- 3C: Analytic 1.35 * Fz0 Front-Axle FFB Readability Invariant ---
            {
                const TourTireMF62::FMF62Params FrontTire = TourTireMF62::FMF62Params::ForGt3Axle(Id, true);
                const auto& SuspLut = TourContact::GetSuspensionLutForVehicle(Id);
                TourSteering::FSteerGeometry Geo;
                Geo.WheelbaseM = Prof.WheelbaseM;
                Geo.TrackM = Prof.TrackM;
                Geo.SteeringRatio = Entry.SteeringRatio;
                Geo.MechanicalTrailM = 0.5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
                Geo.ScrubRadiusM = 0.5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);
                const TourSteering::FEpsParams DefaultEps;

                const double LoadN = FrontTire.NominalLoadN * 1.35;
                double PeakFy = 0.0, AlphaFy = 0.0, PeakFfb = 0.0, AlphaFfb = 0.0;
                constexpr int32 NumSteps = 64; // 0..16 deg
                TArray<double> FfbCurve;
                FfbCurve.Reserve(NumSteps + 1);
                for (int32 S = 0; S <= NumSteps; ++S)
                {
                    const double AlphaDeg = S * 0.25;
                    TourTireMF62::FMF62Input Tin;
                    Tin.LoadN = LoadN;
                    Tin.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
                    Tin.ForwardSpeedMps = 45.0;
                    const TourTireMF62::FMF62Output Tout = TourTireMF62::Evaluate(Tin, FrontTire);

                    TourSteering::FAxleSteerForces Axle;
                    Axle.LeftFyN = Tout.FyN;
                    Axle.RightFyN = Tout.FyN;
                    Axle.LeftAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.RightAlignTorqueNm = Tout.AlignTorqueNm;
                    Axle.MeanSlipAngleRad = Tin.SlipAngleRad;
                    const TourSteering::FSteerFeedback Fb = TourSteering::FeedbackFromFrontAxle(Axle, Geo, 45.0, DefaultEps);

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

                TestTrue(FString::Printf(
                        TEXT("P12-G3 %s analytic 1.35*Fz0 FFB readability: lead=%.2fdeg >= 0.5, drop=%.1f%% >= 15%%, rev=%d"),
                        Entry.Id, AlphaFy - AlphaFfb, DropPct, Reversals),
                    (AlphaFy - AlphaFfb) >= 0.50 && PeakFfb > 2.5 && DropPct >= 15.0 && Reversals == 0);
            }
        }
    }

    // =========================================================================
    // SECTION 4 (P12-G4 Baseline): Rain Wave 1B Dry / Wet WHB (1.0 mm) /
    // Split-Mu Heavy Braking & Cast-Iron vs CCB Rotor Wet-Film Compatibility
    // =========================================================================
    {
        auto RunRainStop160 = [&](const FVehicleEntry& Entry, const FVehicleProfile& Prof,
            bool bUseWhb, double LeftDepthMm, double RightDepthMm,
            double& OutDistM, double& OutMaxYawDps, double& OutMaxSlipDeg, bool& bOutLedgerOk)
        {
            const double SpeedMps = 160.0 / 3.6;
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            if (bUseWhb)
            {
                TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
            }
            InitRunningGear(VS, Prof, SpeedMps);
            TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
            FBattery Pack;

            constexpr int32 SettleFrames = 18; // 0.30 s
            double StartX = 0.0;
            bool bBraking = false;
            OutDistM = 0.0;
            OutMaxYawDps = 0.0;
            OutMaxSlipDeg = 0.0;
            bOutLedgerOk = true;

            for (int32 K = 0; K < 420; ++K)
            {
                for (int32 W = 0; W < 4; ++W)
                {
                    const bool bRight = (W % 2) == 1;
                    const double Depth = bRight ? RightDepthMm : LeftDepthMm;
                    VS.BrakeSurfaceState.LiveSubstepWet[W].bValid = (Depth > 0.0);
                    VS.BrakeSurfaceState.LiveSubstepWet[W].SurfaceWetness = (Depth > 0.0) ? 1.0 : 0.0;
                    VS.BrakeSurfaceState.LiveSubstepWet[W].WaterDepthMm = Depth;
                    VS.BrakeSurfaceState.LiveSubstepWet[W].RubberDensity = 0.0;
                    VS.BrakeSurfaceState.LiveSubstepWet[W].PaintFraction = 0.0;
                }

                TourContact::FControls C;
                C.Wetness = (LeftDepthMm > 0.0 && RightDepthMm > 0.0) ? 1.0 : 0.0;
                if (K < SettleFrames)
                {
                    C.Pedal = FMath::Clamp(0.45 + (SpeedMps - B.V.X) * 0.55, 0.0, 1.0);
                }
                else
                {
                    if (!bBraking)
                    {
                        bBraking = true;
                        StartX = B.X.X;
                    }
                    C.Brake = FMath::Clamp(((K - SettleFrames) * Dt60) / 0.05, 0.0, 1.0);
                }

                const double PrevX = B.X.X;
                const double PrevVx = B.V.X;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                bOutLedgerOk = bOutLedgerOk && Res.Ledger.Validate();

                if (bBraking)
                {
                    OutMaxYawDps = FMath::Max(OutMaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                    if (B.V.X > 3.0)
                    {
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        OutMaxSlipDeg = FMath::Max(OutMaxSlipDeg, SlipDeg);
                    }
                    if (B.V.X <= 0.25)
                    {
                        const double Frac = (PrevVx > B.V.X + 1.e-6)
                            ? FMath::Clamp((PrevVx - 0.25) / (PrevVx - B.V.X), 0.0, 1.0)
                            : 1.0;
                        OutDistM = FMath::Lerp(PrevX, B.X.X, Frac) - StartX;
                        break;
                    }
                }
            }
            if (OutDistM <= 0.0) OutDistM = B.X.X - StartX;
        };

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            double Dry160 = 0.0, DryYaw = 0.0, DrySlip = 0.0;
            bool bDryLed = true;
            RunRainStop160(Entry, Prof, false, 0.0, 0.0, Dry160, DryYaw, DrySlip, bDryLed);

            double Wet160 = 0.0, WetYaw = 0.0, WetSlip = 0.0;
            bool bWetLed = true;
            RunRainStop160(Entry, Prof, true, 1.0, 1.0, Wet160, WetYaw, WetSlip, bWetLed);

            double Split160 = 0.0, SplitYaw = 0.0, SplitSlip = 0.0;
            bool bSplitLed = true;
            RunRainStop160(Entry, Prof, true, 0.0, 1.0, Split160, SplitYaw, SplitSlip, bSplitLed);

            Print(FString::Printf(
                TEXT("p12_rain_brake car=%s dry160=%.2fm wet160=%.2fm split160=%.2fm wetYaw=%.3fdps splitYaw=%.2fdps splitSlip=%.2fdeg"),
                Entry.Id, Dry160, Wet160, Split160, WetYaw, SplitYaw, SplitSlip));

            TestTrue(FString::Printf(
                    TEXT("P12-G4 %s Rain Wave 1B braking: dry=%.2fm < wet=%.2fm, wetYaw=%.3f<2.5, splitYaw=%.2f<35, splitSlip=%.2f<12, led=%d"),
                    Entry.Id, Dry160, Wet160, WetYaw, SplitYaw, SplitSlip, (bDryLed && bWetLed && bSplitLed) ? 1 : 0),
                Dry160 >= 50.0 && Dry160 <= 82.0 &&
                Wet160 > Dry160 + 5.0 && Wet160 <= 150.0 &&
                WetYaw < 2.5 && WetSlip < 3.0 &&
                SplitYaw < 35.0 && SplitSlip < 12.0 &&
                bDryLed && bWetLed && bSplitLed);
        }

        // Cast-iron (GT3) vs Carbon-Ceramic (SU7) rotor wet-film wipe verification.
        TourBrakeHardware::FDiscWetFilmState IronState;
        TourBrakeHardware::FDiscWetFilmState CcbState;
        IronState.FilmFraction = 1.0;
        CcbState.FilmFraction = 1.0;
        const double IronInitBite = TourBrakeHardware::StepDiscWetFilm(
            IronState, TourBrakeHardware::EDiscMaterial::CastIron, 0.0, 60.0, 0.0, 40.0, 0.0);
        const double CcbInitBite = TourBrakeHardware::StepDiscWetFilm(
            CcbState, TourBrakeHardware::EDiscMaterial::CarbonCeramic, 0.0, 60.0, 0.0, 40.0, 0.0);
        for (int32 K = 0; K < 15; ++K) // 0.15 s at 60 bar, 40 m/s
        {
            TourBrakeHardware::StepDiscWetFilm(
                IronState, TourBrakeHardware::EDiscMaterial::CastIron, 0.0, 60.0, 60.0, 40.0, 0.01);
            TourBrakeHardware::StepDiscWetFilm(
                CcbState, TourBrakeHardware::EDiscMaterial::CarbonCeramic, 0.0, 60.0, 60.0, 40.0, 0.01);
        }
        TestTrue(TEXT("P12-G4 Cast-Iron wet film loses ~5% initial bite and wipes > 98.5% in 0.15s; CCB loses ~16%"),
            FMath::IsNearlyEqual(IronInitBite, 0.95, 0.002) &&
            FMath::IsNearlyEqual(CcbInitBite, 0.84, 0.002) &&
            IronState.BiteScale > 0.985 &&
            IronState.BiteScale > CcbState.BiteScale);
    }

    // =========================================================================
    // SECTION 5 (P12-G5 Baseline): 5-GT3 Playable-Feel Step-Steer & 65 km/h
    // Hairpin Cornering Guardrails
    // =========================================================================
    {
        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);

            // 5A: 180 km/h ISO 7401 step-steer transient
            double StepOvPct = 0.0;
            double StepSettleS = 0.0;
            double StepMaxSlipDeg = 0.0;
            {
                const double Speed180 = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, Speed180);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed180);
                FBattery Pack;

                TArray<double> YawHist;
                YawHist.Reserve(150);
                double PeakYaw = 0.0;
                double SteadySum = 0.0;
                int32 SteadyCnt = 0;
                for (int32 K = 0; K < 150; ++K)
                {
                    const double T = K * Dt60;
                    const double Ramp = FMath::Clamp((T - 0.25) / 0.15, 0.0, 1.0);
                    TourContact::FControls C;
                    C.Pedal = FMath::Clamp(0.60 + (Speed180 - B.V.Size2D()) * 0.45, 0.0, 1.0);
                    C.Steer = 1.1 * FMath::SmoothStep(0.0, 1.0, Ramp);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);

                    YawHist.Add(B.W.Z);
                    const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                    StepMaxSlipDeg = FMath::Max(StepMaxSlipDeg, SlipDeg);
                    if (T >= 0.25) PeakYaw = FMath::Max(PeakYaw, B.W.Z);
                    if (T >= 1.90) { SteadySum += B.W.Z; ++SteadyCnt; }
                }
                const double SteadyYaw = SteadySum / FMath::Max(1, SteadyCnt);
                StepOvPct = (SteadyYaw > 1.e-6) ? FMath::Max(0.0, 100.0 * (PeakYaw / SteadyYaw - 1.0)) : 999.0;
                const double Band = FMath::Max(0.05 * FMath::Abs(SteadyYaw), 0.015);
                const int32 StartK = FMath::RoundToInt32(0.25 / Dt60);
                int32 LastOut = StartK;
                for (int32 K = StartK; K < YawHist.Num(); ++K)
                {
                    if (FMath::Abs(YawHist[K] - SteadyYaw) > Band) LastOut = K;
                }
                StepSettleS = FMath::Max(0.0, (LastOut + 1) * Dt60 - 0.25);
            }

            // 5B: 65 km/h Hairpin Turn-In & Mid-Corner Stability (LSD viscous push audit)
            double HairpinLatG = 0.0;
            double HairpinYawDps = 0.0;
            double HairpinCoastLsdNm = 0.0;
            double HairpinMaxSlipDeg = 0.0;
            bool bHairpinLed = true;
            {
                const double Speed65 = 65.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                VS.Gear = 2;
                VS.PendingGear = 2;
                VS.ClutchEngagement = 1.0;
                const double RearR = FMath::Max(0.1, Prof.WheelRadiusForCorner(2));
                VS.EngineRpm = FMath::Clamp(
                    (Speed65 / RearR) * Prof.GearRatios[1] * Prof.FinalDrive * (60.0 / (2.0 * UE_DOUBLE_PI)),
                    Prof.IdleRpm, Prof.RedlineRpm - 100.0);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, Speed65);
                FBattery Pack;

                double LatSum = 0.0;
                double YawSum = 0.0;
                double CoastLsdSum = 0.0;
                int32 CoastCnt = 0;
                int32 SteadyCnt = 0;

                for (int32 K = 0; K < 150; ++K) // 2.50 s
                {
                    const double T = K * Dt60;
                    TourContact::FControls C;
                    C.Steer = 9.5 * FMath::SmoothStep(0.0, 0.35, T);
                    // 0.35..0.95 s coast turn-in (zero pedal), then steady throttle hold
                    C.Pedal = (T >= 0.35 && T < 0.95)
                        ? 0.0
                        : FMath::Clamp(0.28 + (Speed65 - B.V.Size2D()) * 0.25, 0.0, 0.85);
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bHairpinLed = bHairpinLed && Res.Ledger.Validate();

                    const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                    HairpinMaxSlipDeg = FMath::Max(HairpinMaxSlipDeg, SlipDeg);

                    if (T >= 0.55 && T < 0.95)
                    {
                        CoastLsdSum += Res.Power.LsdLockTorqueNm;
                        ++CoastCnt;
                    }
                    if (T >= 1.80)
                    {
                        LatSum += FMath::Abs((B.W ^ B.V) | B.R.GetRightVector()) / 9.81;
                        YawSum += FMath::Abs(FMath::RadiansToDegrees(B.W.Z));
                        ++SteadyCnt;
                    }
                }
                HairpinCoastLsdNm = CoastLsdSum / FMath::Max(1, CoastCnt);
                HairpinLatG = LatSum / FMath::Max(1, SteadyCnt);
                HairpinYawDps = YawSum / FMath::Max(1, SteadyCnt);
            }

            Print(FString::Printf(
                TEXT("p12_handling car=%s stepOv=%.2f%% stepSet=%.3fs stepSlip=%.2fdeg hairpinLatG=%.3f hairpinYaw=%.2fdps hairpinCoastLsd=%.1fNm hairpinSlip=%.2fdeg"),
                Entry.Id, StepOvPct, StepSettleS, StepMaxSlipDeg,
                HairpinLatG, HairpinYawDps, HairpinCoastLsdNm, HairpinMaxSlipDeg));

            TestTrue(FString::Printf(
                    TEXT("P12-G5 %s playable-feel: stepOv=%.2f%%<=18, set=%.3fs<0.85, slip=%.2f<12, hairpinLatG=%.3f [1.05..1.75], hairpinSlip=%.2f<12"),
                    Entry.Id, StepOvPct, StepSettleS, StepMaxSlipDeg, HairpinLatG, HairpinMaxSlipDeg),
                StepOvPct <= 18.0 && StepSettleS < 0.85 && StepMaxSlipDeg < 12.0 &&
                HairpinLatG >= 1.05 && HairpinLatG <= 1.75 &&
                HairpinYawDps > 25.0 && HairpinYawDps < 75.0 &&
                HairpinMaxSlipDeg < 12.0 && bHairpinLed);
        }
    }

    // =========================================================================
    // SECTION 6 (P12-G6 Baseline): Force Closure 60/60, SU7 Ultra EV Bit-Exact
    // Hash Lock 0xABADB4E0010E52CC, & SU7 Road-EBD / Default FEpsParams Isolation
    // =========================================================================
    {
        int32 LedgerPassed = 0;
        int32 LedgerTotal = 0;
        const ETourVehicleId AllSixCars[6] = {
            ETourVehicleId::Su7Ultra,
            ETourVehicleId::HuracanGt3,
            ETourVehicleId::Porsche992Gt3R,
            ETourVehicleId::MercedesAmgGt3Evo,
            ETourVehicleId::BmwM4Gt3,
            ETourVehicleId::McLaren720SGt3,
        };
        const struct { double Pedal; double Brake; double Steer; double Wetness; } Regimes[10] = {
            { 1.0, 0.0,  0.0, 0.0 },
            { 1.0, 0.0,  1.5, 0.0 },
            { 0.6, 0.0,  4.0, 0.0 },
            { 0.4, 0.0, -4.0, 0.0 },
            { 0.0, 0.4,  3.0, 0.0 },
            { 0.0, 0.8,  1.5, 0.0 },
            { 0.0, 1.0,  0.0, 0.0 },
            { 0.0, 1.0, -1.0, 0.5 },
            { 0.5, 0.0,  2.5, 1.0 },
            { 0.8, 0.0,  0.0, 1.0 },
        };

        for (const ETourVehicleId Id : AllSixCars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const bool bIsSu7 = (Id == ETourVehicleId::Su7Ultra);

            FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bAeroGT = true;
            if (!bIsSu7)
            {
                InitRunningGear(VS, Prof, 40.0);
            }
            TourContact::FBody B = bIsSu7 ? MakeSu7Body(40.0) : MakeGt3Body(Entry, Prof, 40.0);
            FBattery Pack;

            int32 CarPassed = 0;
            for (int32 R = 0; R < 10; ++R)
            {
                TourContact::FControls C;
                C.Pedal = Regimes[R].Pedal;
                C.Brake = Regimes[R].Brake;
                C.Steer = Regimes[R].Steer;
                C.Wetness = Regimes[R].Wetness;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt60);
                ++LedgerTotal;
                if (Res.Ledger.Validate())
                {
                    ++CarPassed;
                    ++LedgerPassed;
                }
            }
            TestEqual(FString::Printf(TEXT("P12-G6 Ledger %s exact 10/10 closure"), Entry.Id), CarPassed, 10);
        }
        TestEqual(TEXT("P12-G6 FForceLedger::Validate() 60/60 closure across all 6 vehicles"), LedgerPassed, 60);

        // SU7 Ultra EV road EBD & default FEpsParams{} isolation invariants
        {
            const TourBrakeController::FControllerConfig RoadBrake = TourBrakeController::FControllerConfig::Road();
            FVehicleState Su7State;
            Su7State.ApplyProfile(MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra)));
            const TourSteering::FEpsParams DefaultEps;

            TestTrue(TEXT("P12-G6 SU7 Ultra EV road EBD stays enabled by default"),
                RoadBrake.Ebd.bEnabled && Su7State.BrakeControllerConfig.Ebd.bEnabled);
            TestTrue(TEXT("P12-G6 Default FEpsParams{} remains untouched for SU7 EV & legacy tests"),
                FMath::IsNearlyEqual(DefaultEps.AssistLowSpeed, 0.72, 1.e-9) &&
                FMath::IsNearlyEqual(DefaultEps.AssistHighSpeed, 0.54, 1.e-9) &&
                FMath::IsNearlyEqual(DefaultEps.MaxAssistTorqueNm, 26.0, 1.e-9) &&
                FMath::IsNearlyEqual(DefaultEps.FfbPeakTorqueNm, 18.0, 1.e-9) &&
                FMath::IsNearlyEqual(DefaultEps.ServoTorqueLimitNm, 35.0, 1.e-9));
        }

        // Bit-exact Xiaomi SU7 Ultra EV FNV-1a telemetry hash lock (0xABADB4E0010E52CC)
        {
            const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
            const FVehicleProfile Su7Prof = MakeProfile(Su7Entry);

            auto RunSu7Snapshot = [&]() -> uint64
            {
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
                return Hash;
            };

            const uint64 Su7HashA = RunSu7Snapshot();
            const uint64 Su7HashB = RunSu7Snapshot();
            static constexpr uint64 ExpectedSu7EvTelemetryHash = 0xABADB4E0010E52CCull;

            Print(FString::Printf(
                TEXT("p12_su7_lock hash=0x%016llX expected=0x%016llX ledger=%d/%d"),
                static_cast<unsigned long long>(Su7HashA),
                static_cast<unsigned long long>(ExpectedSu7EvTelemetryHash),
                LedgerPassed, LedgerTotal));

            TestEqual(TEXT("P12-G6 SU7 EV telemetry hash is 100% deterministic"), Su7HashA, Su7HashB);
            TestEqual(TEXT("P12-G6 SU7 EV telemetry hash matches locked 0xABADB4E0010E52CC (0 ULP drift)"),
                Su7HashA, ExpectedSu7EvTelemetryHash);
        }
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
