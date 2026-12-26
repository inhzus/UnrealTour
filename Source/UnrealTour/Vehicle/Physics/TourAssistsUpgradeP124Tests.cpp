#include "TourAssists.h"
#include "TourBrakeController.h"
#include "TourContact.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourSettings.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Item 169 P1 + P2 + P4 acceptance tests:
// - P1: Wet/grass TC slip target scales < 1.0 (no double-multiplication), GT3 wet sync,
//   removal of hidden Capacity pre-clamp under active TC (controlled 10-18% Sport exit slip
//   at low TC vs spin protection at high TC), ESC EscBrakeShare & WheelRadiusM fixes,
//   GT3 EBA disabled & authentic ESC/TV defaults.
// - P2: Non-omniscient ABS (zero CapTorque peeking, ~2-4% threshold-vs-ABS stopping distance
//   & flash-thermal trade-off), yaw-aware trail-braking (no 0.035 clamp at 14.4% lat util),
//   and monotonic per-vehicle relative ABS mode scaling.
// - P4: Huracan GT3 dual-stage TC1/TC2 discrete 20 ms ignition-cut modulation vs
//   Xiaomi SU7 Ultra smooth 60/s (~15 ms) EV eTCS + clean HUD telemetry contract.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAssistsUpgradeP124Test, "UnrealTour.Drive.AssistsUpgradeP124",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAssistsUpgradeP124Test::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourAssists;
    using namespace TourBrakeController;
    const auto Print = [](const FString& Text) { UE_LOG(LogTemp, Display, TEXT("TOUR P124 %s"), *Text); };
    const FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const FVehicleProfile Su7Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));
    auto Flat = [](FVector, double& Beyond) { Beyond = -1.; return 0.; };
    auto MakeBody = [](const FVehicleProfile& Prof, double SpeedMps)
    {
        TourContact::FBody B;
        B.X = FVector(0., 0., .50);
        B.V = FVector(SpeedMps, 0., 0.);
        B.W = FVector::ZeroVector;
        B.R = FQuat::Identity;
        B.MassKg = Prof.MassKg;
        B.Moment = Prof.bGT3() ? FVector(472.3, 2331.3, 2725.7) : FVector(950., 5200., 5700.);
        B.Gravity = -9.81;
        return B;
    };

    // --- P1-1: Wet/Grass/Kerb TC target slip scales < 1.0 with zero double-multiplication ---
    {
        const TourAssists::FConfig C = TourAssists::FConfig::ProductionGT();
        TestTrue(TEXT("P1-1: Named TC surface slip scales are strictly < 1.0"),
            C.TcWetTargetSlipScale == TourAssists::Constants::TcWetTargetSlipScale &&
            C.TcKerbTargetSlipScale == TourAssists::Constants::TcKerbTargetSlipScale &&
            C.TcGrassTargetSlipScale == TourAssists::Constants::TcGrassTargetSlipScale &&
            C.TcGrassTargetSlipScale < C.TcWetTargetSlipScale &&
            C.TcWetTargetSlipScale < C.TcKerbTargetSlipScale &&
            C.TcKerbTargetSlipScale < 1.0);
        TourAssists::FState S;
        TourAssists::FInput In;
        In.SpeedMps = 30.;
        In.Throttle = 1.;
        In.Dt = 1. / 120.;
        // Simultaneous Wetness=1 + SurfaceKind=WetAsphalt (wheel 0), Kerb (wheel 1),
        // simultaneous Grass + low SurfaceMuScale=0.40 (wheel 2), Dry (wheel 3).
        In.Wetness = 1.0;
        In.SurfaceKind[0] = 1; // wet asphalt
        In.SurfaceKind[1] = 2; // kerb (wetness=1 -> min(0.68, 0.88) = 0.68)
        In.SurfaceKind[2] = 3; // grass
        In.SurfaceMuScale[2] = 0.40;
        In.SurfaceKind[3] = 0; // dry kind under wetness=1 -> 0.68
        const auto OutWet = TourAssists::Step(S, C, In);
        const double ExpectedWet = C.TcTargetSlipRatio * TourAssists::Constants::TcWetTargetSlipScale;
        const double ExpectedGrass = C.TcTargetSlipRatio * TourAssists::Constants::TcGrassTargetSlipScale;
        Print(FString::Printf(TEXT("p1_wet_grass dry=%.4f wetBoth=%.4f expectedWet=%.4f grassBoth=%.4f expectedGrass=%.4f"),
            C.TcTargetSlipRatio, OutWet.TcTargetSlip[0], ExpectedWet, OutWet.TcTargetSlip[2], ExpectedGrass));
        TestTrue(TEXT("P1-1: Wetness=1 + SurfaceKind=Wet does not double-multiply"),
            FMath::IsNearlyEqual(OutWet.TcTargetSlip[0], ExpectedWet, 1e-6));
        TestTrue(TEXT("P1-1: Grass + low SurfaceMuScale does not double-multiply"),
            FMath::IsNearlyEqual(OutWet.TcTargetSlip[2], ExpectedGrass, 1e-6));
        // Dry kerb check (Wetness = 0).
        In.Wetness = 0.0;
        In.SurfaceKind[0] = 0;
        In.SurfaceKind[1] = 2;
        const auto OutDryKerb = TourAssists::Step(S, C, In);
        TestTrue(TEXT("P1-1: Dry kerb scales by TcKerbTargetSlipScale (< 1.0)"),
            FMath::IsNearlyEqual(OutDryKerb.TcTargetSlip[1],
                C.TcTargetSlipRatio * TourAssists::Constants::TcKerbTargetSlipScale, 1e-6));
    }

    // --- P1-2: ESC EscBrakeShare & In.WheelRadiusM bug fixes ---
    {
        TourAssists::FConfig C1 = TourAssists::FConfig::ProductionGT();
        C1.EscLevel = 0.80;
        C1.EscBrakeShare = 0.30;
        TourAssists::FConfig C2 = C1;
        C2.EscBrakeShare = 0.60;
        TourAssists::FState S1, S2;
        TourAssists::FInput In;
        In.SpeedMps = 35.;
        In.SteerRad = 0.08;
        In.YawRateRad = 0.0;
        In.Throttle = 0.5;
        In.Dt = 1. / 120.;
        In.WheelRadiusM = 0.34;
        TourAssists::FOutput O1, O2;
        for (int32 K = 0; K < 15; ++K)
        {
            O1 = TourAssists::Step(S1, C1, In);
            O2 = TourAssists::Step(S2, C2, In);
        }
        Print(FString::Printf(TEXT("p1_esc_share brake30=%.1fNm brake60=%.1fNm ratio=%.3f"),
            O1.BrakeDeltaNm[1], O2.BrakeDeltaNm[1], O2.BrakeDeltaNm[1] / FMath::Max(1e-6, O1.BrakeDeltaNm[1])));
        TestTrue(TEXT("P1-2: EscBrakeShare scales ESC brake delta torque proportionally"),
            O1.BrakeDeltaNm[1] > 5. && FMath::IsNearlyEqual(O2.BrakeDeltaNm[1] / O1.BrakeDeltaNm[1], 2.0, 0.02));
        // WheelRadiusM scaling check (0.30 m vs 0.40 m -> 4/3 ratio).
        TourAssists::FState SR1, SR2;
        TourAssists::FInput IR1 = In, IR2 = In;
        IR1.WheelRadiusM = 0.30;
        IR2.WheelRadiusM = 0.40;
        TourAssists::FOutput OR1, OR2;
        for (int32 K = 0; K < 15; ++K)
        {
            OR1 = TourAssists::Step(SR1, C2, IR1);
            OR2 = TourAssists::Step(SR2, C2, IR2);
        }
        TestTrue(TEXT("P1-2: ESC brake torque uses In.WheelRadiusM instead of hardcoded 0.35 m"),
            OR1.BrakeDeltaNm[1] > 5. &&
            FMath::IsNearlyEqual(OR2.BrakeDeltaNm[1] / OR1.BrakeDeltaNm[1], 0.40 / 0.30, 0.02));
    }

    // --- P1-3: GT3 Motorsport Authenticity & Controlled Sport Exit Slip (No Capacity Cliff!) ---
    {
        FVehicleState Gt3Def, Su7Def;
        Gt3Def.ApplyProfile(Gt3Prof);
        Su7Def.ApplyProfile(Su7Prof);
        TestTrue(TEXT("P1-3: Huracan GT3 disables EBA and defaults ESC=0, Vector=0; SU7 keeps EBA, ESC=0.35, Vector=0.30"),
            !Gt3Def.BrakeControllerConfig.Pedal.bBrakeAssist &&
            FMath::IsNearlyZero(Gt3Def.AssistConfig.EscLevel, 1e-9) &&
            FMath::IsNearlyZero(Gt3Def.AssistConfig.VectorLevel, 1e-9) &&
            Su7Def.BrakeControllerConfig.Pedal.bBrakeAssist &&
            FMath::IsNearlyEqual(Su7Def.AssistConfig.EscLevel, 0.35, 1e-6) &&
            FMath::IsNearlyEqual(Su7Def.AssistConfig.VectorLevel, 0.30, 1e-6));

        // GT3 corner-exit throttle sweep: low TC (0.15) unlocks genuine 10-18% Sport slip
        // without a binary 0% vs 5% cliff, while high TC (0.90) tightly limits slip and yaw.
        auto RunGt3CornerExit = [&](double Tc1, double Tc2)
        {
            FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.AssistConfig.TcLevel = Tc1;
            VS.AssistConfig.Tc2Level = Tc2;
            VS.AssistConfig.EscLevel = 0.0;
            VS.Gear = 2;
            VS.PendingGear = 2;
            VS.ClutchEngagement = 1.0;
            VS.EngineRpm = 6200.;
            TourContact::FBody B = MakeBody(Gt3Prof, 110. / 3.6);
            FBattery Pack;
            double PeakRearSlip = 0., PeakBetaDeg = 0.;
            int32 IgnitionPulses = 0;
            const double Dt = 1. / 60.;
            for (int32 K = 0; K < 120; ++K)
            {
                const double T = K * Dt;
                TourContact::FControls Ctrl;
                Ctrl.Steer = 7.5;
                Ctrl.Pedal = (T < 0.25) ? 0.35 : 1.0;
                TourContact::FResult Res;
                TourContact::Solve(B, Ctrl, Pack, Dt, 16, Flat,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt);
                if (T >= 0.25)
                {
                    PeakRearSlip = FMath::Max(PeakRearSlip,
                        FMath::Max(Res.Power.Wheel[2].WheelSlipMeasured, Res.Power.Wheel[3].WheelSlipMeasured));
                    const double BetaDeg = FMath::RadiansToDegrees(FMath::Abs(
                        FMath::Atan2(B.V | B.R.GetRightVector(), FMath::Max(1., B.V | B.R.GetForwardVector()))));
                    PeakBetaDeg = FMath::Max(PeakBetaDeg, BetaDeg);
                    if (Res.Power.bAssistTcIgnitionCutPulse) ++IgnitionPulses;
                }
            }
            return TTuple<double, double, int32>(PeakRearSlip, PeakBetaDeg, IgnitionPulses);
        };
        const auto ExitOff = RunGt3CornerExit(0.0, 0.5);
        const auto ExitLow = RunGt3CornerExit(0.15, 0.40);
        const auto ExitHigh = RunGt3CornerExit(0.90, 0.85);
        Print(FString::Printf(TEXT("p1_exit_slip off=%.3f(beta=%.1f) lowTC=%.3f(beta=%.1f,pulses=%d) highTC=%.3f(beta=%.1f,pulses=%d)"),
            ExitOff.Get<0>(), ExitOff.Get<1>(),
            ExitLow.Get<0>(), ExitLow.Get<1>(), ExitLow.Get<2>(),
            ExitHigh.Get<0>(), ExitHigh.Get<1>(), ExitHigh.Get<2>()));
        TestTrue(TEXT("P1-3: Low TC allows controlled Sport exit slip (> 9%) with smooth progression vs TC off & high TC spin protection"),
            ExitLow.Get<0>() >= 0.09 && ExitLow.Get<0>() <= 0.28 &&
            ExitOff.Get<0>() > ExitLow.Get<0>() &&
            ExitHigh.Get<0>() < ExitLow.Get<0>() &&
            ExitHigh.Get<1>() < ExitOff.Get<1>());
    }

    // --- P2-1: Non-Omniscient ABS (Zero CapTorque Peeking + Threshold Braking Reward) ---
    {
        // Direct non-omniscience check: changing ground-truth TireCapacityN while holding
        // measured SlipRatio constant must NOT alter ABS pressure Scale!
        FControllerConfig AbsCfg = FControllerConfig::GT3Race();
        FControllerState SLo, SHi;
        ResetState(SLo, AbsCfg);
        ResetState(SHi, AbsCfg);
        FControllerInput InLo, InHi;
        InLo.Pedal = InHi.Pedal = 1.0;
        InLo.SpeedMps = InHi.SpeedMps = 50.;
        InLo.Dt = InHi.Dt = 1. / 240.;
        for (int32 I = 0; I < 4; ++I)
        {
            InLo.WheelSpeedMps[I] = InHi.WheelSpeedMps[I] = 43.0; // 14% wheel slip
            InLo.SlipRatio[I] = InHi.SlipRatio[I] = -0.14;
            InLo.TireLoadN[I] = InHi.TireLoadN[I] = 6000.;
            InLo.TireCapacityN[I] = 4000.;
            InHi.TireCapacityN[I] = 18000.; // 4.5x higher ground-truth capacity!
        }
        FControllerOutput OLo, OHi;
        for (int32 K = 0; K < 40; ++K)
        {
            OLo = TourBrakeController::Step(SLo, AbsCfg, InLo);
            OHi = TourBrakeController::Step(SHi, AbsCfg, InHi);
        }
        Print(FString::Printf(TEXT("p2_non_omniscient scale_loCap=%.4f scale_hiCap=%.4f active=%d/%d"),
            OLo.Wheel[0].AbsScale, OHi.Wheel[0].AbsScale,
            int32(OLo.Wheel[0].bAbsActive), int32(OHi.Wheel[0].bAbsActive)));
        TestTrue(TEXT("P2-1: ABS pressure scale is non-omniscient (independent of ground-truth TireCapacityN)"),
            OLo.Wheel[0].bAbsActive && OHi.Wheel[0].bAbsActive &&
            OLo.Wheel[0].AbsScale < 0.90 &&
            FMath::IsNearlyEqual(OLo.Wheel[0].AbsScale, OHi.Wheel[0].AbsScale, 1e-4));

        // Full GT3 200->0 km/h stop: disciplined threshold braking vs 100% full-stomp ABS vs ABS-off lockup.
        auto RunGt3BrakeStop = [&](int32 Mode) // 0=FullStompABS, 1=DisciplinedThreshold, 2=FullStompAbsOffLockup
        {
            FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            if (Mode != 0)
            {
                TourBrakeController::ApplyAbsMode(VS.BrakeControllerConfig.Abs, EAbsMode::Off);
            }
            VS.Gear = 4;
            VS.PendingGear = 4;
            VS.ClutchEngagement = 1.0;
            const double StartMps = 200. / 3.6;
            const double TotalRatio = Gt3Prof.GearRatios[3] * Gt3Prof.FinalDrive;
            VS.EngineRpm = FMath::Clamp((StartMps / Gt3Prof.WheelRadiusM) * TotalRatio * 60. / (2. * UE_DOUBLE_PI),
                Gt3Prof.IdleRpm, Gt3Prof.RedlineRpm);
            TourContact::FBody B = MakeBody(Gt3Prof, StartMps);
            FBattery Pack;
            const double X0 = B.X.X;
            const double Dt = 1. / 240.;
            double PeakFlashC = 0.;
            int32 AbsCycles = 0;
            bool bLocked = false;
            double SkillPedal = 0.72;
            for (int32 K = 0; K < 2400 && B.V.X > 0.1; ++K)
            {
                TourContact::FControls Ctrl;
                Ctrl.Brake = (Mode == 1) ? SkillPedal : 1.0;
                TourContact::FResult Res;
                TourContact::Solve(B, Ctrl, Pack, Dt, 4, Flat,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    Res, &VS);
                B.Advance(Res.Force, Res.Torque, Dt);
                PeakFlashC = FMath::Max(PeakFlashC,
                    FMath::Max(Res.Power.Wheel[0].TireFlashTempC, Res.Power.Wheel[1].TireFlashTempC));
                AbsCycles = FMath::Max(AbsCycles, Res.Power.Wheel[0].BrakeAbsCycles);
                bLocked = bLocked || Res.Power.bBrakeLocked || Res.Power.WheelLockedCount > 0.5;
                if (Mode == 1)
                {
                    // Skilled driver modulates brake pedal cleanly in the MF6.2
                    // threshold window (~94-95.5% front grip, slip < 0.068) without
                    // overshooting peak grip into lockup-onset or ABS dump troughs.
                    const double FrontCapNm = 0.5 * (Res.Power.Wheel[0].GripN + Res.Power.Wheel[1].GripN) * Gt3Prof.WheelRadiusM;
                    const double FrontTorqNm = 0.5 * (Res.Power.Wheel[0].BrakeTotalTorqueNm + Res.Power.Wheel[1].BrakeTotalTorqueNm);
                    const double FrontSlip = FMath::Max(
                        FMath::Abs(Res.Power.Wheel[0].WheelSlipMeasured),
                        FMath::Abs(Res.Power.Wheel[1].WheelSlipMeasured));
                    const double Util = FrontCapNm > 1. ? (FrontTorqNm / FrontCapNm) : 0.;
                    if (FrontSlip > 0.068 || Util > 0.960)
                        SkillPedal = FMath::Clamp(SkillPedal * 0.965, 0.20, 0.96);
                    else if (Util < 0.940 && FrontSlip < 0.058)
                        SkillPedal = FMath::Clamp(SkillPedal + 0.018, 0.20, 0.96);
                }
            }
            return TTuple<double, double, int32, bool>(B.X.X - X0, PeakFlashC, AbsCycles, bLocked);
        };
        const auto Stomp = RunGt3BrakeStop(0);
        const auto Skill = RunGt3BrakeStop(1);
        const auto Lockup = RunGt3BrakeStop(2);
        const double StopDiffPct = 100. * (Stomp.Get<0>() - Skill.Get<0>()) / FMath::Max(1., Skill.Get<0>());
        Print(FString::Printf(TEXT("p2_stop200 stomp=%.2fm(flash=%.1fC,cyc=%d,lock=%d) threshold=%.2fm(flash=%.1fC,lock=%d) lockup=%.2fm(flash=%.1fC,lock=%d) penalty=+%.2f%%"),
            Stomp.Get<0>(), Stomp.Get<1>(), Stomp.Get<2>(), int32(Stomp.Get<3>()),
            Skill.Get<0>(), Skill.Get<1>(), int32(Skill.Get<3>()),
            Lockup.Get<0>(), Lockup.Get<1>(), int32(Lockup.Get<3>()), StopDiffPct));
        TestTrue(TEXT("P2-1: Full-stomp ABS stays lockup-free in GT3 95-108 m band with real cycling"),
            !Stomp.Get<3>() && Stomp.Get<2>() >= 4 && Stomp.Get<0>() >= 95. && Stomp.Get<0>() <= 108.);
        TestTrue(TEXT("P2-1: Disciplined threshold braking beats full-stomp ABS by ~1.5-5.5% (no lockup) while ABS prevents lockup distance & flash-thermal spike"),
            !Skill.Get<3>() && StopDiffPct >= 1.5 && StopDiffPct <= 5.5 &&
            Lockup.Get<3>() && Lockup.Get<0>() > Stomp.Get<0>() * 1.05 &&
            Lockup.Get<1>() > Stomp.Get<1>() + 15.0 &&
            Lockup.Get<1>() > Skill.Get<1>() + 15.0);
    }

    // --- P2-2: Yaw-Aware Trail-Braking & Monotonic Relative ABS Scaling ---
    {
        FVehicleState Gt3State, Su7State;
        Gt3State.ApplyProfile(Gt3Prof);
        Su7State.ApplyProfile(Su7Prof);
        // Verify 14.4% lateral utilization no longer clamps GT3 target slip to 0.035!
        const double Gt3Lat14 = TargetSlipForWheel(Gt3State.BrakeControllerConfig.Abs, 50., 0.144, 0.);
        Print(FString::Printf(TEXT("p2_gt3_lat144 targetSlip=%.4f (old buggy floor=0.0350)"), Gt3Lat14));
        TestTrue(TEXT("P2-2: GT3 at 14.4% lateral util does not slam into 0.035 floor"),
            Gt3Lat14 > 0.062 && Gt3Lat14 < Gt3State.BrakeControllerConfig.Abs.TargetSlip);

        // Right-turn trail-braking (Steer > 0, Yaw > 0, small sideslip):
        // Outside front (FL=0) tightens; inside front (FR=1) gets progressive trail-brake bonus.
        const double NeutralF = TargetSlipForWheelYaw(Gt3State.BrakeControllerConfig.Abs, 0, 45., 0.40, 0., 0., 0., 0.);
        const double OutsideF = TargetSlipForWheelYaw(Gt3State.BrakeControllerConfig.Abs, 0, 45., 0.40, 0., 0.10, 0.55, 0.02);
        const double InsideF = TargetSlipForWheelYaw(Gt3State.BrakeControllerConfig.Abs, 1, 45., 0.40, 0., 0.10, 0.55, 0.02);
        // High oversteer sideslip (0.14 rad) tightens rear axle (RL=2, RR=3).
        const double NeutralR = TargetSlipForWheelYaw(Gt3State.BrakeControllerConfig.Abs, 2, 45., 0.40, 0., 0., 0., 0.);
        const double OversteerR = TargetSlipForWheelYaw(Gt3State.BrakeControllerConfig.Abs, 2, 45., 0.40, 0., 0.10, 0.55, 0.14);
        Print(FString::Printf(TEXT("p2_yaw_trail neutralF=%.4f outF=%.4f inF=%.4f | neutralR=%.4f oversteerR=%.4f"),
            NeutralF, OutsideF, InsideF, NeutralR, OversteerR));
        TestTrue(TEXT("P2-2: Yaw-aware trail-braking protects outside front, frees inside front, and tightens rear under oversteer"),
            OutsideF < NeutralF && InsideF > NeutralF && InsideF > OutsideF && OversteerR < NeutralR * 0.92);

        // Monotonic relative scaling preserves GT3 base (0.071) vs SU7 base (0.100).
        FAbsConfig Gt3Comp = Gt3State.BrakeControllerConfig.Abs;
        FAbsConfig Gt3Def = Gt3State.BrakeControllerConfig.Abs;
        FAbsConfig Gt3Str = Gt3State.BrakeControllerConfig.Abs;
        ApplyAbsMode(Gt3Comp, EAbsMode::Competition);
        ApplyAbsMode(Gt3Def, EAbsMode::Default);
        ApplyAbsMode(Gt3Str, EAbsMode::Strong);
        FAbsConfig Su7Comp = Su7State.BrakeControllerConfig.Abs;
        FAbsConfig Su7Def = Su7State.BrakeControllerConfig.Abs;
        ApplyAbsMode(Su7Comp, EAbsMode::Competition);
        ApplyAbsMode(Su7Def, EAbsMode::Default);
        TestTrue(TEXT("P2-2: ApplyAbsMode scales monotonically relative to each vehicle's calibrated base slip"),
            Gt3Comp.TargetSlip > Gt3Def.TargetSlip && Gt3Def.TargetSlip > Gt3Str.TargetSlip &&
            FMath::IsNearlyEqual(Gt3Def.TargetSlip, 0.071, 1e-6) &&
            FMath::IsNearlyEqual(Su7Def.TargetSlip, 0.100, 1e-6) &&
            Gt3Comp.TargetSlip < Su7Def.TargetSlip);
    }

    // --- P4: Distinct GT3 TC1/TC2 20 ms Ignition Cut vs SU7 Ultra 60/s Smooth EV eTCS ---
    {
        // A. GT3 ICE dual-stage TC1/TC2 discrete 20 ms ignition-cut modulation.
        FVehicleState Gt3VS;
        Gt3VS.ApplyProfile(Gt3Prof);
        TourAssists::FConfig IceCfg = Gt3VS.AssistConfig;
        IceCfg.TcLevel = 0.50;
        IceCfg.Tc2Level = 0.80;
        TourAssists::FState IceS;
        TourAssists::FInput In;
        In.SpeedMps = 30.;
        In.Throttle = 1.0;
        In.Dt = 0.002; // 500 Hz
        In.bDrivenWheel[0] = In.bDrivenWheel[1] = false;
        In.bDrivenWheel[2] = In.bDrivenWheel[3] = true;
        In.WheelSlipRatio[2] = In.WheelSlipRatio[3] = 0.20;
        In.WheelSlipRatioMeasured[2] = In.WheelSlipRatioMeasured[3] = 0.20;
        int32 PulseTrue = 0, PulseFalse = 0, Edges = 0;
        bool bPrevPulse = false;
        double CutSum = 0.;
        for (int32 K = 0; K < 100; ++K) // 200 ms = 10 x 20 ms periods
        {
            const auto O = TourAssists::Step(IceS, IceCfg, In);
            if (K >= 20) // steady state after 40 ms onset
            {
                if (O.bTcIgnitionCutPulse) ++PulseTrue;
                else ++PulseFalse;
                if (O.bTcIgnitionCutPulse != bPrevPulse) ++Edges;
                CutSum += O.DriveCut[2];
            }
            bPrevPulse = O.bTcIgnitionCutPulse;
        }
        // Check TC2 severity separation: TC2=0.80 cuts harder than TC2=0.20 at same TC1=0.50.
        TourAssists::FConfig IceMild = IceCfg;
        IceMild.Tc2Level = 0.20;
        TourAssists::FState MildS;
        double MildSum = 0.;
        for (int32 K = 0; K < 100; ++K)
        {
            const auto O = TourAssists::Step(MildS, IceMild, In);
            if (K >= 20) MildSum += O.DriveCut[2];
        }
        // Check crisp post-kerb recovery (<= 25 ms drop after slip returns to 0).
        In.WheelSlipRatio[2] = In.WheelSlipRatio[3] = 0.0;
        In.WheelSlipRatioMeasured[2] = In.WheelSlipRatioMeasured[3] = 0.0;
        double RecoverTimeS = -1.;
        for (int32 K = 1; K <= 30; ++K)
        {
            const auto O = TourAssists::Step(IceS, IceCfg, In);
            if (RecoverTimeS < 0. && O.TcCut < 0.05) RecoverTimeS = K * In.Dt;
        }
        Print(FString::Printf(TEXT("p4_gt3_ice pulsesOn=%d pulsesOff=%d edges=%d meanCutHi=%.3f meanCutLo=%.3f recoverMs=%.1f"),
            PulseTrue, PulseFalse, Edges, CutSum / 80., MildSum / 80., RecoverTimeS * 1000.));
        TestTrue(TEXT("P4: GT3 ICE TC1/TC2 fires discrete 20 ms ignition-cut pulses, scales with TC2, and recovers within 25 ms"),
            PulseTrue > 10 && PulseFalse > 10 && Edges >= 10 &&
            (CutSum / 80.) > (MildSum / 80.) * 1.25 &&
            RecoverTimeS > 0. && RecoverTimeS <= 0.026);

        // B. SU7 Ultra EV eTCS: 60/s (~15-17 ms) rapid smooth response, ZERO ignition-cut pulses!
        FVehicleState Su7VS;
        Su7VS.ApplyProfile(Su7Prof);
        TourAssists::FConfig EvCfg = Su7VS.AssistConfig;
        EvCfg.TcLevel = 0.60;
        TourAssists::FState EvS;
        TourAssists::FInput EvIn = In;
        EvIn.bDrivenWheel[0] = EvIn.bDrivenWheel[1] = EvIn.bDrivenWheel[2] = EvIn.bDrivenWheel[3] = true;
        for (int32 I = 0; I < 4; ++I) EvIn.WheelSlipRatio[I] = EvIn.WheelSlipRatioMeasured[I] = 0.25;
        bool bAnyEvPulse = false;
        double EvCutAt16ms = 0.;
        for (int32 K = 1; K <= 20; ++K)
        {
            const auto O = TourAssists::Step(EvS, EvCfg, EvIn);
            bAnyEvPulse = bAnyEvPulse || O.bTcIgnitionCutPulse;
            if (K == 8) EvCutAt16ms = O.TcCut; // 16 ms
        }
        Print(FString::Printf(TEXT("p4_su7_etcs slewUp=%.1f/s cutAt16ms=%.3f anyPulse=%d"),
            EvCfg.TcSlewUpPerS, EvCutAt16ms, int32(bAnyEvPulse)));
        TestTrue(TEXT("P4: SU7 Ultra EV eTCS achieves ~60/s (15-17 ms) smooth response with zero ignition-cut pulses"),
            FMath::IsNearlyEqual(EvCfg.TcSlewUpPerS, TourAssists::Constants::EvEtcsSlewUpPerS, 1e-6) &&
            EvCutAt16ms > 0.45 && !bAnyEvPulse);

        // C. Clean HUD telemetry contract fields on TourUltra::FOutput for GT3 vs SU7.
        FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = 3500.;
            C[I].SpeedMps = 30.;
            C[I].Asphalt = true;
            C[I].GripScale = 1.0;
        }
        FBattery Pack1, Pack2;
        const auto Gt3Out = TourUltra::Step(C, 30., 0.5, 0., Pack1, &Gt3VS, 1. / 120.);
        const auto Su7Out = TourUltra::Step(C, 30., 0.5, 0., Pack2, &Su7VS, 1. / 120.);
        TestTrue(TEXT("HUD Telemetry Contract: GT3 exposes TC1/TC2 and TorqueVectoringSupported=false"),
            Gt3Out.AssistTc1Level > 0. && Gt3Out.AssistTc2Level > 0. &&
            FMath::IsNearlyZero(Gt3Out.AssistEtcsLevel, 1e-9) &&
            !Gt3Out.bTorqueVectoringSupported &&
            FMath::IsNearlyZero(Gt3Out.AssistEscLevel, 1e-9) &&
            Gt3Out.AbsLevel == int32(EAbsMode::Default));
        TestTrue(TEXT("HUD Telemetry Contract: SU7 exposes eTCS, ESC, and TorqueVectoringSupported=true"),
            Su7Out.AssistEtcsLevel > 0. &&
            FMath::IsNearlyZero(Su7Out.AssistTc1Level, 1e-9) &&
            FMath::IsNearlyZero(Su7Out.AssistTc2Level, 1e-9) &&
            Su7Out.bTorqueVectoringSupported &&
            Su7Out.AssistEscLevel > 0.30 &&
            Su7Out.AssistVectorLevel > 0.25);
    }

    return true;
}
#endif
