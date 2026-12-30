#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourBrakeController.h"
#include "TourBrakeHardware.h"
#include "TourContact.h"
#include "TourPhysicsCore.h"
#include "TourSuspensionGeometry.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 449 — Physics 1.2 Pillar 1: FIA Mechanical Dual-Master-Cylinder Balance Bar,
// Non-Omniscient GT3 Braking (EBD Off by Default + Manual Override Toggle), Bosch M5
// Yaw-Aware ABS Stability, Rain Wave 1B Wet/Split-Mu Compatibility, and SU7 EV Bit-Exact Lock.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysics12BrakeBalanceTest,
    "UnrealTour.Physics.Physics12BrakeBalance",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysics12BrakeBalanceTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;
    using namespace TourUltra;

    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR PHYSICS12_BRAKE %s"), *Line);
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
    // 1. Exact 5-GT3 Mechanical Dual-Master-Cylinder Balance Bar (0% Clamping
    //    Error on 992/720S) + Suspension Geometry FrontBrakeShare Alignment
    // =========================================================================
    {
        // Legacy / Road / SU7 hardware packages must keep bMechanicalBalanceBar = false.
        const TourBrakeHardware::FPackageSpec CompatPkg = TourBrakeHardware::FPackageSpec::CompatLegacy();
        const TourBrakeHardware::FPackageSpec RoadPkg = TourBrakeHardware::FPackageSpec::RoadCarbonCeramic();
        const TourBrakeHardware::FPackageSpec SprintPkg = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
        TestFalse(TEXT("CompatLegacy keeps bMechanicalBalanceBar = false"), CompatPkg.Master.bMechanicalBalanceBar);
        TestFalse(TEXT("RoadCarbonCeramic keeps bMechanicalBalanceBar = false"), RoadPkg.Master.bMechanicalBalanceBar);
        TestFalse(TEXT("GT3RaceSprint (SU7 EV path) keeps bMechanicalBalanceBar = false"), SprintPkg.Master.bMechanicalBalanceBar);

        TourBrakeHardware::FThermalContext Warm;
        Warm.PadTempC = 250.0;
        Warm.DiscSurfaceC = 250.0;
        Warm.FluidTempC = 40.0;

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const TourBrakeController::FGt3BrakeProfile& BrakeProf = TourBrakeController::FGt3BrakeTable::Find(Id);
            const TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::ForGt3Vehicle(Id);

            TestTrue(FString::Printf(TEXT("%s enables bMechanicalBalanceBar and disables dynamic/per-wheel EBD by default"), Entry.Id),
                Cfg.Hardware.Master.bMechanicalBalanceBar &&
                !Cfg.Ebd.bEnabled &&
                !Cfg.Ebd.bPerWheel &&
                Cfg.Abs.bEnabled);

            const TourBrakeHardware::FCornerHydraulics F = TourBrakeHardware::EvaluateCorner(
                Cfg.Hardware, true, 1.0, BrakeProf.EbdBaseFrontShare, 1.0, Warm);
            const TourBrakeHardware::FCornerHydraulics R = TourBrakeHardware::EvaluateCorner(
                Cfg.Hardware, false, 1.0, BrakeProf.EbdBaseFrontShare, 1.0, Warm);
            const double ActualShare = F.TorqueAtPressureNm / FMath::Max(1.e-6, F.TorqueAtPressureNm + R.TorqueAtPressureNm);
            const double ShareErrPct = FMath::Abs(ActualShare - BrakeProf.EbdBaseFrontShare) * 100.0;
            const double HwShare = TourBrakeHardware::FrontTorqueShare(Cfg.Hardware);
            const double PressureRatio = R.LinePressureBar / FMath::Max(1.e-6, F.LinePressureBar);

            const TourSuspension::FVehicleGeometry Geom = TourSuspension::FVehicleGeometry::MakeForVehicle(Id);
            const double GeomFrontShare = Geom.FrontLeft.Hardpoints.BrakeShare;
            const double GeomRearShare = Geom.RearLeft.Hardpoints.BrakeShare;

            Print(FString::Printf(
                TEXT("balance_bar car=%s target=%.2f%% actual=%.4f%% err=%.5f%% hwShare=%.4f%% Pf=%.1fbar Pr=%.1fbar Pr/Pf=%.4f F=%.0fNm R=%.0fNm geom=%.3f/%.3f"),
                Entry.Id, BrakeProf.EbdBaseFrontShare * 100.0, ActualShare * 100.0, ShareErrPct,
                HwShare * 100.0, F.LinePressureBar, R.LinePressureBar, PressureRatio,
                F.TorqueAtPressureNm, R.TorqueAtPressureNm, GeomFrontShare, GeomRearShare));

            TestTrue(FString::Printf(TEXT("%s exact unclamped mechanical bias (err=%.5f%% < 0.01%%)"), Entry.Id, ShareErrPct),
                ShareErrPct < 0.01 &&
                HwShare > 0.65 && HwShare < 0.74 &&
                FMath::IsNearlyEqual(R.MaxTorqueNm, R.TorqueAtPressureNm, 1.e-3) &&
                PressureRatio >= TourBrakeHardware::Constants::BalanceBarMinPressureRatio &&
                PressureRatio <= TourBrakeHardware::Constants::BalanceBarMaxPressureRatio);

            TestTrue(FString::Printf(TEXT("%s suspension FrontBrakeShare/RearBrakeShare aligned with FGt3BrakeTable (%.3f/%.3f)"),
                    Entry.Id, GeomFrontShare, GeomRearShare),
                FMath::IsNearlyEqual(GeomFrontShare, BrakeProf.EbdBaseFrontShare, 1.e-9) &&
                FMath::IsNearlyEqual(GeomFrontShare + GeomRearShare, 1.0, 1.e-9));
        }

        // Verify explicit 992 (57.50% @ ~144.2 bar) & 720S (60.50% @ ~139.7 bar) unclamped targets
        // plus safe balance-bar bounds [0.40, 1.65] under extreme share requests.
        {
            const TourBrakeController::FControllerConfig P992 = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::Porsche992Gt3R);
            const TourBrakeHardware::FCornerHydraulics P992F = TourBrakeHardware::EvaluateCorner(P992.Hardware, true, 1.0, 0.575, 1.0, Warm);
            const TourBrakeHardware::FCornerHydraulics P992R = TourBrakeHardware::EvaluateCorner(P992.Hardware, false, 1.0, 0.575, 1.0, Warm);
            const double P992Share = P992F.TorqueAtPressureNm / (P992F.TorqueAtPressureNm + P992R.TorqueAtPressureNm);
            TestTrue(TEXT("Porsche 992 GT3 R achieves exact 57.50% bias (~144.2 bar rear, zero 1.50x clamp)"),
                FMath::IsNearlyEqual(P992Share, 0.575, 1.e-6) &&
                FMath::IsNearlyEqual(P992F.LinePressureBar, 112.0, 0.05) &&
                FMath::IsNearlyEqual(P992R.LinePressureBar, 144.2, 0.25));

            const TourBrakeController::FControllerConfig Mac = TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::McLaren720SGt3);
            const TourBrakeHardware::FCornerHydraulics MacF = TourBrakeHardware::EvaluateCorner(Mac.Hardware, true, 1.0, 0.605, 1.0, Warm);
            const TourBrakeHardware::FCornerHydraulics MacR = TourBrakeHardware::EvaluateCorner(Mac.Hardware, false, 1.0, 0.605, 1.0, Warm);
            const double MacShare = MacF.TorqueAtPressureNm / (MacF.TorqueAtPressureNm + MacR.TorqueAtPressureNm);
            TestTrue(TEXT("McLaren 720S GT3 achieves exact 60.50% bias (~139.7 bar rear, zero 1.50x clamp)"),
                FMath::IsNearlyEqual(MacShare, 0.605, 1.e-6) &&
                FMath::IsNearlyEqual(MacF.LinePressureBar, 112.0, 0.05) &&
                FMath::IsNearlyEqual(MacR.LinePressureBar, 139.7, 0.25));

            // Extreme share bounds probe: ratio must stay strictly within [0.40, 1.65].
            TourBrakeHardware::FPackageSpec ExtremePkg = P992.Hardware;
            ExtremePkg.Master.EbdMinShare = 0.20;
            ExtremePkg.Master.EbdMaxShare = 0.90;
            const TourBrakeHardware::FCornerHydraulics LowShareR = TourBrakeHardware::EvaluateCorner(ExtremePkg, false, 1.0, 0.20, 1.0, Warm);
            const TourBrakeHardware::FCornerHydraulics HighShareR = TourBrakeHardware::EvaluateCorner(ExtremePkg, false, 1.0, 0.90, 1.0, Warm);
            TestTrue(TEXT("Balance bar rear pressure ratio strictly respects safe [0.40, 1.65] bounds"),
                FMath::IsNearlyEqual(LowShareR.LinePressureBar / P992F.LinePressureBar, 1.65, 1.e-6) &&
                FMath::IsNearlyEqual(HighShareR.LinePressureBar / P992F.LinePressureBar, 0.40, 1.e-6));
        }
    }

    // =========================================================================
    // 2. TourSettings bEbdOverridden: GT3 Default Mechanical Balance Bar,
    //    Player Manual Toggle, CLI Override, AI Isolation, & SU7 EV Default
    // =========================================================================
    {
        TourSettings::FTourSettings Defaults;
        TourSettings::ResetToDefaults(Defaults);
        TestTrue(TEXT("Default FTourSettings has bEbd=true and bEbdOverridden=false"),
            Defaults.bEbd && !Defaults.bEbdOverridden);

        // GT3 player & AI default to mechanical balance bar (EBD disabled).
        const TourSettings::FTourSettings AiDefaults = TourSettings::MakeAiParticipantSettings(Defaults);
        TestTrue(TEXT("AI participant settings keep bEbd=true (for SU7/isolation) and bEbdOverridden=false (for GT3)"),
            AiDefaults.bEbd && !AiDefaults.bEbdOverridden);

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleProfile Prof = MakeProfile(GetVehicleSpec(Id));
            FVehicleState VsPlayer, VsAi;
            VsPlayer.ApplyProfile(Prof);
            VsAi.ApplyProfile(Prof);
            TourSettings::InitializePhysics(Defaults, VsPlayer);
            TourSettings::InitializePhysics(AiDefaults, VsAi);
            TestTrue(FString::Printf(TEXT("%s player & AI default to EBD off under TourSettings"), GetVehicleSpec(Id).Id),
                !VsPlayer.BrakeControllerConfig.Ebd.bEnabled &&
                !VsPlayer.BrakeControllerConfig.Ebd.bPerWheel &&
                !VsAi.BrakeControllerConfig.Ebd.bEnabled &&
                !VsAi.BrakeControllerConfig.Ebd.bPerWheel);
        }

        // SU7 EV keeps EBD enabled by default.
        {
            FVehicleState Su7State;
            Su7State.ApplyProfile(MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra)));
            TourSettings::InitializePhysics(Defaults, Su7State);
            TestTrue(TEXT("SU7 Ultra EV keeps dynamic EBD enabled by default under TourSettings"),
                Su7State.BrakeControllerConfig.Ebd.bEnabled &&
                !Su7State.BrakeControllerConfig.Hardware.Master.bMechanicalBalanceBar);
        }

        // Player manual EBD override toggle (live + init + CLI).
        {
            FVehicleState P992State;
            P992State.ApplyProfile(MakeProfile(GetVehicleSpec(ETourVehicleId::Porsche992Gt3R)));
            TourSettings::InitializePhysics(Defaults, P992State);
            TestFalse(TEXT("GT3 starts with EBD off before manual override"), P992State.BrakeControllerConfig.Ebd.bEnabled);

            TourSettings::FTourSettings ManualOn = Defaults;
            ManualOn.bEbd = true;
            ManualOn.bEbdOverridden = true;
            TestFalse(TEXT("PhysicsEquals distinguishes bEbdOverridden"), Defaults.PhysicsEquals(ManualOn));
            TourSettings::UpdateLivePhysicsSettings(ManualOn, P992State);
            TestTrue(TEXT("Player manual bEbdOverridden=true + bEbd=true enables EBD on GT3 live"),
                P992State.BrakeControllerConfig.Ebd.bEnabled && P992State.BrakeControllerConfig.Ebd.bPerWheel);

            TourSettings::FTourSettings ManualOff = ManualOn;
            ManualOff.bEbd = false;
            TourSettings::UpdateLivePhysicsSettings(ManualOff, P992State);
            TestTrue(TEXT("Player manual bEbdOverridden=true + bEbd=false disables EBD on GT3 live"),
                !P992State.BrakeControllerConfig.Ebd.bEnabled && !P992State.BrakeControllerConfig.Ebd.bPerWheel);

            // CLI -TourEBD=1 sets bEbdOverridden=true and enables EBD on GT3.
            const TourSettings::FCliOverrides CliOn = TourSettings::ParseCommandLine(TEXT("-TourEBD=1"));
            const TourSettings::FTourSettings ResolvedOn = TourSettings::Resolve(Defaults, Defaults, CliOn);
            TestTrue(TEXT("CLI -TourEBD=1 sets bEbd=true & bEbdOverridden=true"),
                ResolvedOn.bEbd && ResolvedOn.bEbdOverridden);
            TourSettings::InitializePhysics(ResolvedOn, P992State);
            TestTrue(TEXT("CLI -TourEBD=1 enables EBD on GT3"),
                P992State.BrakeControllerConfig.Ebd.bEnabled && P992State.BrakeControllerConfig.Ebd.bPerWheel);

            // CLI -TourEBD=0 disables EBD on SU7 EV as well.
            const TourSettings::FCliOverrides CliOff = TourSettings::ParseCommandLine(TEXT("-TourEBD=0"));
            const TourSettings::FTourSettings ResolvedOff = TourSettings::Resolve(Defaults, Defaults, CliOff);
            FVehicleState Su7Off;
            Su7Off.ApplyProfile(MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra)));
            TourSettings::InitializePhysics(ResolvedOff, Su7Off);
            TestTrue(TEXT("CLI -TourEBD=0 disables EBD on SU7 EV"),
                !ResolvedOff.bEbd && ResolvedOff.bEbdOverridden && !Su7Off.BrakeControllerConfig.Ebd.bEnabled);
        }
    }

    // =========================================================================
    // 3. Closed-Loop 5-GT3 Straight-Line 200->0 FIA Band (95-108 m), Zero EBD
    //    Drift, & Bosch M5 Yaw-Aware ABS Trail-Braking Stability
    // =========================================================================
    {
        // Unit proof of Bosch M5 yaw-aware per-wheel ABS target slip modulation.
        const TourBrakeController::FControllerConfig P992Cfg =
            TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::Porsche992Gt3R);
        const double StraightSlip = TourBrakeController::TargetSlipForWheelYaw(
            P992Cfg.Abs, 0, 50.0, 0.3, 0.0, 0.0, 0.0, 0.0);
        const double RightTurnOutFront = TourBrakeController::TargetSlipForWheelYaw(
            P992Cfg.Abs, 0, 50.0, 0.3, 0.0, 0.12, 0.50, 0.02); // FL = outside in right turn
        const double RightTurnInFront = TourBrakeController::TargetSlipForWheelYaw(
            P992Cfg.Abs, 1, 50.0, 0.3, 0.0, 0.12, 0.50, 0.02); // FR = inside in right turn
        const double OversteerRear = TourBrakeController::TargetSlipForWheelYaw(
            P992Cfg.Abs, 2, 50.0, 0.3, 0.0, 0.12, 0.50, 0.18); // RL = rear under heavy sideslip
        TestTrue(TEXT("Bosch M5 yaw-aware ABS tightens outside front, frees inside front, and protects rear under oversteer"),
            RightTurnOutFront < StraightSlip - 0.002 &&
            RightTurnInFront > StraightSlip + 0.002 &&
            OversteerRear < StraightSlip - 0.008);

        for (const ETourVehicleId Id : AllGt3Cars)
        {
            const FVehicleEntry& Entry = GetVehicleSpec(Id);
            const FVehicleProfile Prof = MakeProfile(Entry);
            const TourBrakeController::FGt3BrakeProfile& BrakeProf = TourBrakeController::FGt3BrakeTable::Find(Id);

            // 3A: 200 -> 0 km/h straight-line heavy stop (EBD off, mechanical balance bar + Bosch M5 ABS)
            {
                const double TargetMps = 200.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, TargetMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, TargetMps);
                FBattery Pack;

                constexpr int32 SettleFrames = 21;
                double BrakeStartX = 0.0;
                double DistM = 0.0;
                double MaxBiasDriftPct = 0.0;
                double MaxYawDps = 0.0;
                double MaxSlipDeg = 0.0;
                bool bAnyEbdOn = false;
                bool bAbsActive = false;
                bool bLedgerOk = true;
                bool bBraking = false;

                for (int32 K = 0; K < 420; ++K)
                {
                    TourContact::FControls C;
                    if (K < SettleFrames)
                    {
                        C.Pedal = FMath::Clamp(0.45 + (TargetMps - B.V.X) * 0.65, 0.0, 1.0);
                    }
                    else
                    {
                        if (!bBraking) { bBraking = true; BrakeStartX = B.X.X; }
                        C.Brake = FMath::Clamp(((K - SettleFrames) * Dt60) / 0.05, 0.0, 1.0);
                    }
                    const double PrevX = B.X.X;
                    const double PrevVx = B.V.X;
                    TourContact::FResult Res;
                    TourContact::Solve(B, C, Pack, Dt60, Sub960From60, FlatRoad, NoOpObserve, Res, &VS);
                    B.Advance(Res.Force, Res.Torque, Dt60);
                    bLedgerOk = bLedgerOk && Res.Ledger.Validate();

                    if (bBraking)
                    {
                        if (Res.Power.bEbdEnabled) bAnyEbdOn = true;
                        if (B.V.X > 5.0)
                        {
                            MaxBiasDriftPct = FMath::Max(MaxBiasDriftPct,
                                FMath::Abs(Res.Power.BrakeEbdFrontShare - BrakeProf.EbdBaseFrontShare) * 100.0);
                        }
                        MaxYawDps = FMath::Max(MaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                        if (B.V.X > 3.0)
                        {
                            const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                                FMath::Atan2(B.V | B.R.GetRightVector(),
                                    FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                            MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);
                        }
                        if (Res.Power.bBrakeAbsActive) bAbsActive = true;
                        if (B.V.X <= 0.25)
                        {
                            const double Frac = (PrevVx > B.V.X + 1.e-6)
                                ? FMath::Clamp((PrevVx - 0.25) / (PrevVx - B.V.X), 0.0, 1.0)
                                : 1.0;
                            DistM = FMath::Lerp(PrevX, B.X.X, Frac) - BrakeStartX;
                            break;
                        }
                    }
                }
                if (DistM <= 0.0) DistM = B.X.X - BrakeStartX;

                Print(FString::Printf(
                    TEXT("stop200 car=%s dist=%.2fm ebdOn=%d maxBiasDrift=%.4f%% maxYaw=%.3fdps maxSlip=%.3fdeg abs=%d"),
                    Entry.Id, DistM, bAnyEbdOn ? 1 : 0, MaxBiasDriftPct, MaxYawDps, MaxSlipDeg, bAbsActive ? 1 : 0));

                // Physics 2.1 Pillar 1: Removing the cascaded 7.36% brake deadzone (single 1.5% clearance)
                // and fixing staggered 0.352 m rear wheel radius parity in TourBrakeController reduces
                // BMW M4 GT3 200->0 stopping distance by ~0.35 m (95.05 -> 94.7 m, well within real FIA GT3 93-108 m).
                TestTrue(FString::Printf(
                        TEXT("%s 200->0 FIA stop: dist=%.2fm in [94..108], ebdOn=%d, drift=%.4f%%<0.01%%, yaw=%.3f<2, abs=%d, led=%d"),
                        Entry.Id, DistM, bAnyEbdOn ? 1 : 0, MaxBiasDriftPct, MaxYawDps, bAbsActive ? 1 : 0, bLedgerOk ? 1 : 0),
                    DistM >= 94.0 && DistM <= 108.0 &&
                    !bAnyEbdOn &&
                    MaxBiasDriftPct < 0.01 &&
                    MaxYawDps < 2.0 && MaxSlipDeg < 2.0 &&
                    bAbsActive && bLedgerOk);
            }

            // 3B: 180 km/h heavy trail-braking corner entry (zero per-wheel EBD, Bosch M5 yaw ABS stability)
            {
                const double EntryMps = 180.0 / 3.6;
                FVehicleState VS;
                VS.ApplyProfile(Prof);
                InitRunningGear(VS, Prof, EntryMps);
                TourContact::FBody B = MakeGt3Body(Entry, Prof, EntryMps);
                FBattery Pack;

                double PeakYawDps = 0.0;
                double MaxSlipDeg = 0.0;
                double MaxEbdTrim = 0.0;
                bool bAnyEbdOn = false;
                bool bLedgerOk = true;

                for (int32 K = 0; K < 114; ++K)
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
                    bLedgerOk = bLedgerOk && Res.Ledger.Validate();

                    if (T >= 0.25)
                    {
                        if (Res.Power.bEbdEnabled) bAnyEbdOn = true;
                        MaxEbdTrim = FMath::Max3(MaxEbdTrim,
                            FMath::Abs(Res.Power.EbdFrontLeftTrim),
                            FMath::Abs(Res.Power.EbdRearLeftTrim));
                        PeakYawDps = FMath::Max(PeakYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(),
                                FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
                        MaxSlipDeg = FMath::Max(MaxSlipDeg, SlipDeg);
                    }
                }

                Print(FString::Printf(
                    TEXT("trail180 car=%s peakYaw=%.2fdps maxSlip=%.2fdeg ebdOn=%d maxTrim=%.5f"),
                    Entry.Id, PeakYawDps, MaxSlipDeg, bAnyEbdOn ? 1 : 0, MaxEbdTrim));

                TestTrue(FString::Printf(
                        TEXT("%s trail-brake stable without omniscient EBD: yaw=%.2f in (5..50), slip=%.2f<10, trim=%.5f==0, led=%d"),
                        Entry.Id, PeakYawDps, MaxSlipDeg, MaxEbdTrim, bLedgerOk ? 1 : 0),
                    !bAnyEbdOn && MaxEbdTrim < 1.e-9 &&
                    PeakYawDps > 5.0 && PeakYawDps < 50.0 &&
                    MaxSlipDeg < 10.0 && bLedgerOk);
            }
        }
    }

    // =========================================================================
    // 4. Rain Wave 1B Wet & Split-Mu Braking (Mechanical Balance Bar + Bosch M5)
    // =========================================================================
    {
        auto RunRain160 = [&](const FVehicleEntry& Entry, const FVehicleProfile& Prof,
            bool bWetTire, double LeftDepthMm, double RightDepthMm,
            double& OutDistM, double& OutMaxYawDps, double& OutMaxSlipDeg,
            bool& bOutAnyEbdOn, bool& bOutLedgerOk)
        {
            const double SpeedMps = 160.0 / 3.6;
            FVehicleState VS;
            VS.ApplyProfile(Prof);
            if (bWetTire) TourSettings::ApplyTireCompound(ETourTireCompound::Wet, VS, true);
            InitRunningGear(VS, Prof, SpeedMps);
            TourContact::FBody B = MakeGt3Body(Entry, Prof, SpeedMps);
            FBattery Pack;

            constexpr int32 SettleFrames = 18;
            double StartX = 0.0;
            bool bBraking = false;
            OutDistM = 0.0;
            OutMaxYawDps = 0.0;
            OutMaxSlipDeg = 0.0;
            bOutAnyEbdOn = false;
            bOutLedgerOk = true;

            for (int32 K = 0; K < 420; ++K)
            {
                for (int32 W = 0; W < 4; ++W)
                {
                    const double Depth = ((W % 2) == 1) ? RightDepthMm : LeftDepthMm;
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
                    if (!bBraking) { bBraking = true; StartX = B.X.X; }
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
                    if (Res.Power.bEbdEnabled) bOutAnyEbdOn = true;
                    OutMaxYawDps = FMath::Max(OutMaxYawDps, FMath::Abs(FMath::RadiansToDegrees(B.W.Z)));
                    if (B.V.X > 3.0)
                    {
                        const double SlipDeg = FMath::RadiansToDegrees(FMath::Abs(
                            FMath::Atan2(B.V | B.R.GetRightVector(),
                                FMath::Max(1.0, FMath::Abs(B.V | B.R.GetForwardVector().GetSafeNormal2D())))));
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
            double DryDist = 0.0, DryYaw = 0.0, DrySlip = 0.0;
            double WetDist = 0.0, WetYaw = 0.0, WetSlip = 0.0;
            double SplitDist = 0.0, SplitYaw = 0.0, SplitSlip = 0.0;
            bool bDryEbd = false, bWetEbd = false, bSplitEbd = false;
            bool bDryLed = true, bWetLed = true, bSplitLed = true;

            RunRain160(Entry, Prof, false, 0.0, 0.0, DryDist, DryYaw, DrySlip, bDryEbd, bDryLed);
            RunRain160(Entry, Prof, true, 1.0, 1.0, WetDist, WetYaw, WetSlip, bWetEbd, bWetLed);
            RunRain160(Entry, Prof, true, 0.0, 1.0, SplitDist, SplitYaw, SplitSlip, bSplitEbd, bSplitLed);

            Print(FString::Printf(
                TEXT("rain160 car=%s dry=%.2fm wet=%.2fm split=%.2fm wetYaw=%.3fdps splitYaw=%.2fdps splitSlip=%.2fdeg"),
                Entry.Id, DryDist, WetDist, SplitDist, WetYaw, SplitYaw, SplitSlip));

            TestTrue(FString::Printf(
                    TEXT("%s Rain Wave 1B braking with mechanical balance bar: dry=%.2fm < wet=%.2fm <= 145m, wetYaw=%.3f<2.5, splitYaw=%.2f<35, splitSlip=%.2f<12"),
                    Entry.Id, DryDist, WetDist, WetYaw, SplitYaw, SplitSlip),
                !bDryEbd && !bWetEbd && !bSplitEbd &&
                DryDist >= 50.0 && DryDist <= 82.0 &&
                WetDist > DryDist + 5.0 && WetDist <= 145.0 &&
                WetYaw < 2.5 && WetSlip < 3.0 &&
                SplitYaw < 35.0 && SplitSlip < 12.0 &&
                bDryLed && bWetLed && bSplitLed);
        }
    }

    // =========================================================================
    // 5. SU7 Ultra EV Bit-Exact Telemetry Hash Lock (0xABADB4E0010E52CC)
    // =========================================================================
    {
        const FVehicleProfile Su7Prof = MakeProfile(GetVehicleSpec(ETourVehicleId::Su7Ultra));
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
        static constexpr uint64 ExpectedSu7EvHash = 0xABADB4E0010E52CCull;
        Print(FString::Printf(TEXT("su7_hash actual=0x%016llX expected=0x%016llX"),
            static_cast<unsigned long long>(Hash), static_cast<unsigned long long>(ExpectedSu7EvHash)));
        TestEqual(TEXT("SU7 Ultra EV telemetry hash matches locked 0xABADB4E0010E52CC (0 ULP drift)"),
            Hash, ExpectedSu7EvHash);
    }

    return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
