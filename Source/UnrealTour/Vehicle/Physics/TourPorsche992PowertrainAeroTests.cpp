#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "../TourVehicleRegistry.h"
#include "UltraDrive.h"
#include "TourAero.h"
#include "TourBrakeController.h"

#if WITH_DEV_AUTOMATION_TESTS

// Item 189B (physics-2): Deterministic unit tests for Porsche 911 GT3 R (992)
// 4.2L NA Flat-6 powertrain, closer-ratio 6-speed sequential gearbox, LSD,
// swan-neck aero, AP Racing 390/370 mm cast-iron brakes, 57.5% front bias,
// Bosch M5 ABS, TC1/TC2, FIA GT3 BoP registry & 100% zero regression for Huracan/SU7.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPorsche992PowertrainAeroTest, "UnrealTour.Physics.Porsche992PowertrainAero",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPorsche992PowertrainAeroTest::RunTest(const FString&)
{
    using namespace TourVehicleRegistry;

    const FVehicleEntry& Su7Entry = GetVehicleSpec(ETourVehicleId::Su7Ultra);
    const FVehicleEntry& HuracanEntry = GetVehicleSpec(ETourVehicleId::HuracanGt3);
    const FVehicleEntry& P992Entry = GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);

    const TourUltra::FVehicleProfile Su7Prof = MakeProfile(Su7Entry);
    const TourUltra::FVehicleProfile HuracanProf = MakeProfile(HuracanEntry);
    const TourUltra::FVehicleProfile P992Prof = MakeProfile(P992Entry);

    constexpr double RpmToRadS = 2.0 * UE_DOUBLE_PI / 60.0;

    // =========================================================================
    // 1. 4.2L NA Flat-6 Torque & Power Differentiation vs 5.2L V10 + BoP Registry
    // =========================================================================
    {
        const TourUltra::FEngineTorqueCurve Flat6 = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        const TourUltra::FEngineTorqueCurve V10 = TourUltra::FEngineTorqueCurve::ForVehicle(ETourVehicleId::HuracanGt3);

        TestEqual(TEXT("Porsche 992 Flat-6 curve has 14 points"), Flat6.Count, 14);
        TestTrue(TEXT("4.2L Flat-6 mid-range torque at 4000 RPM (420 Nm) is leaner than 5.2L V10 (502 Nm)"),
            FMath::IsNearlyEqual(Flat6.Evaluate(4000.0), 420.0, 1.e-6) &&
            FMath::IsNearlyEqual(V10.Evaluate(4000.0), 502.0, 1.e-6) &&
            Flat6.Evaluate(4000.0) < V10.Evaluate(4000.0));

        double Flat6PeakTorque = 0.0, Flat6PeakTorqueRpm = 0.0;
        double Flat6PeakPowerW = 0.0, Flat6PeakPowerRpm = 0.0;
        for (int32 RpmInt = 1000; RpmInt <= 9400; RpmInt += 50)
        {
            const double Rpm = double(RpmInt);
            const double T = Flat6.Evaluate(Rpm);
            const double P = T * Rpm * RpmToRadS;
            if (T > Flat6PeakTorque) { Flat6PeakTorque = T; Flat6PeakTorqueRpm = Rpm; }
            if (P > Flat6PeakPowerW) { Flat6PeakPowerW = P; Flat6PeakPowerRpm = Rpm; }
        }

        double V10PeakPowerW = 0.0, V10PeakPowerRpm = 0.0;
        for (int32 RpmInt = 1000; RpmInt <= 8700; RpmInt += 50)
        {
            const double Rpm = double(RpmInt);
            const double P = V10.Evaluate(Rpm) * Rpm * RpmToRadS;
            if (P > V10PeakPowerW) { V10PeakPowerW = P; V10PeakPowerRpm = Rpm; }
        }

        TestTrue(TEXT("Porsche 992 peak torque is 499 Nm @ 6750 RPM (leaner than V10 554 Nm)"),
            FMath::IsNearlyEqual(Flat6PeakTorque, 499.0, 0.1) &&
            FMath::IsNearlyEqual(Flat6PeakTorqueRpm, 6750.0, 1.0) &&
            Flat6PeakTorque < HuracanProf.PeakTorqueNm);
        TestTrue(TEXT("Porsche 992 peak power is 426.6 +/- 1.0 kW @ 8400 RPM (+600 RPM above V10 7800 RPM)"),
            FMath::IsNearlyEqual(Flat6PeakPowerW * 0.001, 426.6, 1.0) &&
            FMath::IsNearlyEqual(Flat6PeakPowerRpm, 8400.0, 1.0) &&
            FMath::IsNearlyEqual(Flat6PeakPowerRpm - V10PeakPowerRpm, 600.0, 1.0));
        const double BoPPowerRelDiff = FMath::Abs(Flat6PeakPowerW - V10PeakPowerW) / FMath::Max(1.0, V10PeakPowerW);
        TestTrue(TEXT("Porsche 992 & Huracan GT3 peak power lie within 1.5% FIA BoP restrictor window"),
            BoPPowerRelDiff <= 0.015);

        const double Power9250W = Flat6.Evaluate(9250.0) * 9250.0 * RpmToRadS;
        TestTrue(TEXT("Porsche 992 sustains > 395 kW up to 9250 RPM redline"),
            Power9250W > 395000.0 && FMath::IsNearlyEqual(Flat6.Evaluate(9250.0), 414.0, 1.e-6));
        TestTrue(TEXT("Porsche 992 tapers cleanly at 9400 RPM (380 Nm finite)"),
            FMath::IsFinite(Flat6.Evaluate(9400.0)) &&
            FMath::IsNearlyEqual(Flat6.Evaluate(9400.0), 380.0, 1.e-6) &&
            Flat6.Evaluate(9400.0) < Flat6.Evaluate(9250.0));

        // Registry BoP parameters check.
        TestTrue(TEXT("Porsche 992 registry FIA BoP mass 1305 kg, boxer CG 0.41 m, 0.18 inertia"),
            FMath::IsNearlyEqual(P992Prof.MassKg, 1305.0, 1.e-6) &&
            FMath::IsNearlyEqual(P992Prof.CgHeightM, 0.41, 1.e-6) &&
            FMath::IsNearlyEqual(P992Prof.EngineInertiaKgM2, 0.18, 1.e-6) &&
            P992Prof.Powertrain.EvaluateCoastDragNm(6000.0, 0.0) > 40.0 &&
            FMath::IsNearlyEqual(P992Prof.ClutchMaxTorqueNm, 860.0, 1.e-6));
        TestTrue(TEXT("Porsche 992 mechanical LSD (100 Nm preload, 0.50 power, 0.55 coast)"),
            FMath::IsNearlyEqual(P992Prof.LsdPreloadNm, 100.0, 1.e-6) &&
            FMath::IsNearlyEqual(P992Prof.LsdPowerLock, 0.50, 1.e-6) &&
            FMath::IsNearlyEqual(P992Prof.LsdCoastLock, 0.55, 1.e-6));
        TestTrue(TEXT("Porsche 992 display metrics 3.12 s / 288 km/h / 2.05 g"),
            FMath::IsNearlyEqual(P992Entry.DisplayZeroTo100S, 3.12, 1.e-6) &&
            FMath::IsNearlyEqual(P992Entry.DisplayTopSpeedKph, 288.0, 1.e-6) &&
            FMath::IsNearlyEqual(P992Entry.EstMaxLatG, 2.05, 1.e-6));
    }

    // =========================================================================
    // 2. Closer-Ratio 6-Speed Gearbox & Wheel Torque Parity
    // =========================================================================
    {
        const double P992WheelTorque1st = P992Prof.PeakTorqueNm * P992Prof.GearRatios[0] * P992Prof.FinalDrive * P992Prof.DrivetrainEfficiency;
        const double HuracanWheelTorque1st = HuracanProf.PeakTorqueNm * HuracanProf.GearRatios[0] * HuracanProf.FinalDrive * HuracanProf.DrivetrainEfficiency;
        const double TorqueParityRel = FMath::Abs(P992WheelTorque1st - HuracanWheelTorque1st) / HuracanWheelTorque1st;
        TestTrue(FString::Printf(TEXT("1st-gear wheel torque parity within +/-3%% (P992=%.1f vs Huracan=%.1f Nm, diff=%.2f%%)"),
            P992WheelTorque1st, HuracanWheelTorque1st, TorqueParityRel * 100.0),
            TorqueParityRel <= 0.03);

        const double WheelCircM = 2.0 * UE_DOUBLE_PI * P992Prof.WheelRadiusForCorner(2);
        const double TopSpeed6thMps = (P992Prof.RedlineRpm / 60.0) / (P992Prof.GearRatios[5] * P992Prof.FinalDrive) * WheelCircM;
        const double TopSpeed6thKph = TopSpeed6thMps * 3.6;
        TestTrue(FString::Printf(TEXT("6th-gear theoretical redline speed %.2f km/h lies in [295, 304] km/h"), TopSpeed6thKph),
            TopSpeed6thKph >= 295.0 && TopSpeed6thKph <= 304.0);

        for (int32 G = 0; G < 5; ++G)
        {
            const double PostShiftRpm = P992Prof.UpshiftRpm * (P992Prof.GearRatios[G + 1] / P992Prof.GearRatios[G]);
            TestTrue(FString::Printf(TEXT("Upshift %d->%d from 9050 RPM lands at %.1f RPM inside [6300, 7600] RPM"),
                G + 1, G + 2, PostShiftRpm),
                PostShiftRpm >= 6300.0 && PostShiftRpm <= 7600.0);
        }

        const TourUltra::FShiftTuning P992Shift = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::Porsche992Gt3R);
        const TourUltra::FShiftTuning HuracanShift = TourUltra::FShiftTuning::ForVehicle(ETourVehicleId::HuracanGt3);
        TestTrue(TEXT("Porsche 992 shift tuning has shorter cut/engage/blip durations than Huracan"),
            P992Shift.ShiftCutDurationS < HuracanShift.ShiftCutDurationS &&
            P992Shift.ShiftEngageDurationS < HuracanShift.ShiftEngageDurationS &&
            P992Shift.ShiftBlipDurationS < HuracanShift.ShiftBlipDurationS &&
            FMath::IsNearlyEqual(P992Shift.ShiftCutDurationS, 0.032, 1.e-9) &&
            FMath::IsNearlyEqual(P992Shift.ShiftEngageDurationS, 0.056, 1.e-9) &&
            FMath::IsNearlyEqual(P992Shift.ShiftBlipDurationS, 0.070, 1.e-9));
        TestTrue(TEXT("Porsche 992 shift tuning has higher auto-up/auto-down/launch RPMs & 1120 Nm Drexler LSD cap"),
            P992Shift.AutoUpMinRpm > HuracanShift.AutoUpMinRpm &&
            P992Shift.AutoDownBaseRpm > HuracanShift.AutoDownBaseRpm &&
            P992Shift.AutoDownLugRpm > HuracanShift.AutoDownLugRpm &&
            P992Shift.AutoDownBrakeRpm > HuracanShift.AutoDownBrakeRpm &&
            P992Shift.LaunchPreloadRpm > HuracanShift.LaunchPreloadRpm &&
            FMath::IsNearlyEqual(TourUltra::FGt3DiffTable::Find(ETourVehicleId::Porsche992Gt3R).LockCapNm, 1120.0, 1.e-6));
    }

    // =========================================================================
    // 3. 992 Swan-Neck Aero & Positive Weathervane Stability
    // =========================================================================
    {
        const TourAero::FAeroMap P992Aero = TourAero::FAeroMap::ForVehicle(P992Prof);
        const TourAero::FAeroMap HuracanAero = TourAero::FAeroMap::ForVehicle(HuracanProf);

        TestTrue(TEXT("Porsche 992 aero map geometry & coefficients match spec"),
            FMath::IsNearlyEqual(P992Aero.DownArea, 2.45, 1.e-9) &&
            FMath::IsNearlyEqual(P992Aero.CdA, 0.956, 1.e-9) &&
            FMath::IsNearlyEqual(P992Aero.FrontBalance, 0.368, 1.e-9) &&
            FMath::IsNearlyEqual(P992Aero.WheelbaseM, 2.519, 1.e-4) &&
            FMath::IsNearlyEqual(P992Aero.CgFromFrontAxleM, 1.5366, 1.e-4) &&
            FMath::IsNearlyEqual(P992Aero.TrackM, 1.630, 1.e-4) &&
            FMath::IsNearlyEqual(P992Aero.RideHeightSensitivity, 0.62, 1.e-9) &&
            FMath::IsNearlyEqual(P992Aero.PitchSensitivity, 0.42, 1.e-9) &&
            FMath::IsNearlyEqual(P992Aero.StallRideHeightM, 0.017, 1.e-9) &&
            FMath::IsNearlyEqual(P992Aero.SideArea, 2.12, 1.e-9));

        const TourAero::FAeroState P992Level = TourAero::LevelState(65.0, P992Aero);
        const TourAero::FAeroState HuracanLevel = TourAero::LevelState(65.0, HuracanAero);
        const TourAero::FAeroOutput P992Out = TourAero::Evaluate(P992Level, P992Aero);
        const TourAero::FAeroOutput HuracanOut = TourAero::Evaluate(HuracanLevel, HuracanAero);

        TestTrue(FString::Printf(TEXT("Porsche 992 level aero at 65 m/s has positive weathervane CpBehindCgM=%.4f m (> +0.05 m)"), P992Out.CpBehindCgM),
            P992Out.CpBehindCgM > 0.05 && FMath::IsNearlyEqual(P992Out.CpBehindCgM, 0.0554, 0.002));
        TestTrue(TEXT("Porsche 992 swan-neck total downforce exceeds Huracan at 65 m/s"),
            P992Out.DownforceN > HuracanOut.DownforceN);

        // Nose-down braking pitch (-1.0 deg) shifts front aero balance forward MORE strongly on 992 than Huracan.
        TourAero::FAeroState P992Dive = P992Level;
        TourAero::FAeroState HuracanDive = HuracanLevel;
        const double NoseDownRad = -FMath::DegreesToRadians(1.0);
        P992Dive.PitchRad = NoseDownRad;
        HuracanDive.PitchRad = NoseDownRad;
        const TourAero::FAeroOutput P992DiveOut = TourAero::Evaluate(P992Dive, P992Aero);
        const TourAero::FAeroOutput HuracanDiveOut = TourAero::Evaluate(HuracanDive, HuracanAero);
        const double P992BalanceShift = P992DiveOut.FrontBalanceEff - P992Out.FrontBalanceEff;
        const double HuracanBalanceShift = HuracanDiveOut.FrontBalanceEff - HuracanOut.FrontBalanceEff;
        TestTrue(FString::Printf(TEXT("Nose-down -1 deg pitch shifts front balance forward more on Porsche (+%.5f) than Huracan (+%.5f)"),
            P992BalanceShift, HuracanBalanceShift),
            P992BalanceShift > HuracanBalanceShift && P992BalanceShift > 0.0);

        // FIA GT3 95 m slipstream wake & asymmetric dirty-air front washout (Item 327 Wave 2).
        const double WakeAt30 = TourAero::DraftStrengthAtGap(30.0, 65.0, P992Aero);
        const double WakeAtMax = TourAero::DraftStrengthAtGap(TourAero::Gt3DraftingMaxRangeM, 65.0, P992Aero);
        TestTrue(TEXT("Porsche 992 inherits FIA GT3 calibrated slipstream wake cutoff"),
            WakeAt30 > 0.35 && FMath::IsNearlyZero(WakeAtMax, 1.e-12));

        TourAero::FAeroState P992Draft = P992Level;
        P992Draft.DraftFactor = 0.7;
        const TourAero::FAeroOutput P992DraftOut = TourAero::Evaluate(P992Draft, P992Aero);
        TestTrue(TEXT("Asymmetric dirty-air front washout active at Draft=0.7"),
            P992DraftOut.DraftDragFactor < 0.80 &&
            P992DraftOut.DraftFrontDownforceFactor < P992DraftOut.DraftRearDownforceFactor &&
            P992DraftOut.FrontBalanceEff < P992Out.FrontBalanceEff);
    }

    // =========================================================================
    // 4. AP Racing 390/370 mm Cast-Iron Brakes, 57.5% Bias, Bosch M5 ABS & TC1/TC2
    // =========================================================================
    {
        const TourBrakeController::FControllerConfig P992Brake =
            TourBrakeController::FControllerConfig::ForGt3Vehicle(ETourVehicleId::Porsche992Gt3R);

        TestTrue(TEXT("Porsche 992 AP Racing 390/370 mm cast-iron discs & 460 cp"),
            P992Brake.Hardware.Front.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
            P992Brake.Hardware.Rear.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Front.Disc.DensityKgM3, 7200.0, 1.e-6) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Front.Disc.SpecificHeatJPerKgK, 460.0, 1.e-6) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Front.Disc.OuterRadiusM, 0.195, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Rear.Disc.OuterRadiusM, 0.185, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Front.Caliper.PadMeanRadiusM, 0.155, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Rear.Caliper.PadMeanRadiusM, 0.145, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Front.Caliper.PistonDiameterM, 0.0240, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Rear.Caliper.PistonDiameterM, 0.0235, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Master.AttackTauS, 0.028, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Hardware.Master.ReleaseTauS, 0.028, 1.e-9) &&
            !P992Brake.Hardware.Master.bBrakeByWire);

        TestTrue(TEXT("Porsche 992 57.5% front brake bias, Bosch M5 ABS & no regen/EBA"),
            FMath::IsNearlyEqual(P992Brake.Ebd.BaseFrontShare, 0.575, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Ebd.MinFrontShare, 0.40, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Ebd.MaxFrontShare, 0.74, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Ebd.ReferenceShare, 0.39, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Abs.TargetSlip, 0.068, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Abs.LowSlip, 0.056, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Abs.HighSlip, 0.104, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Abs.ApplyRatePerS, 13.5, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Abs.ReleaseRatePerS, 34.0, 1.e-9) &&
            FMath::IsNearlyEqual(P992Brake.Abs.LateralSlipPenalty, 0.22, 1.e-9) &&
            !P992Brake.Regen.bEnabled &&
            !P992Brake.Pedal.bBrakeAssist);

        // Verify ApplyAbsMode scales cleanly around Porsche 0.068 base.
        TourBrakeController::FAbsConfig ScaledAbs = P992Brake.Abs;
        TourBrakeController::ApplyAbsMode(ScaledAbs, TourBrakeController::EAbsMode::Competition);
        const double CompSlip = ScaledAbs.TargetSlip;
        TourBrakeController::ApplyAbsMode(ScaledAbs, TourBrakeController::EAbsMode::Strong);
        const double StrongSlip = ScaledAbs.TargetSlip;
        TestTrue(TEXT("ApplyAbsMode scales monotonically around Porsche 0.068 base target slip"),
            CompSlip > 0.068 && StrongSlip < 0.068);

        // Verify ApplyProfile preserves exact Porsche brake config (zero inline clobbering!) & sets TC1/TC2.
        TourUltra::FVehicleState P992State;
        P992State.ApplyProfile(P992Prof);
        TestTrue(TEXT("FVehicleState::ApplyProfile preserves Porsche 992 brake config without clobbering"),
            FMath::IsNearlyEqual(P992State.BrakeControllerConfig.Hardware.Front.Disc.OuterRadiusM, 0.195, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.BrakeControllerConfig.Hardware.Rear.Disc.OuterRadiusM, 0.185, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.BrakeControllerConfig.Ebd.BaseFrontShare, 0.575, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.BrakeControllerConfig.Ebd.ReferenceShare, P992Prof.StaticFrontShare, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.BrakeControllerConfig.Abs.TargetSlip, 0.068, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.BrakeControllerConfig.Abs.LateralSlipPenalty, 0.22, 1.e-9) &&
            !P992State.BrakeControllerConfig.Regen.bEnabled);

        TestTrue(TEXT("FVehicleState::ApplyProfile configures Porsche 992 dual-stage TC1/TC2 & zero ESC/TV"),
            FMath::IsNearlyEqual(P992State.AssistConfig.TcTargetSlipRatio, 0.125, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.AssistConfig.Tc2Level, 0.45, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.AssistConfig.TcIgnitionCutPeriodS, 0.018, 1.e-9) &&
            P992State.AssistConfig.bIceIgnitionCut &&
            FMath::IsNearlyEqual(P992State.AssistConfig.EscLevel, 0.0, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.AssistConfig.VectorLevel, 0.0, 1.e-9));

        TestTrue(TEXT("FrontLoadRefN & RearLoadRefN sync directly from TireMF62 NominalLoadN"),
            FMath::IsNearlyEqual(P992State.FrontLoadRefN, P992State.TireMF62Front.NominalLoadN, 1.e-9) &&
            FMath::IsNearlyEqual(P992State.RearLoadRefN, P992State.TireMF62Rear.NominalLoadN, 1.e-9));
    }

    // =========================================================================
    // 5. 100% Bit-Identical Zero Regression (HuracanGt3 & Su7Ultra) + Sim
    // =========================================================================
    {
        // Huracan GT3 EVO2 zero-regression bit-identity checks.
        TourUltra::FVehicleState HuracanState;
        HuracanState.ApplyProfile(HuracanProf);
        const auto& HB = HuracanState.BrakeControllerConfig;
        TestTrue(TEXT("Huracan GT3 brake controller config 100% bit-identical to baseline"),
            HB.Hardware.Front.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
            HB.Hardware.Rear.Disc.Material == TourBrakeHardware::EDiscMaterial::CastIron &&
            HB.Hardware.Front.Disc.DensityKgM3 == 7200.0 &&
            HB.Hardware.Front.Disc.SpecificHeatJPerKgK == 480.0 &&
            HB.Hardware.Front.Disc.OuterRadiusM == 0.190 &&
            HB.Hardware.Rear.Disc.OuterRadiusM == 0.1775 &&
            HB.Hardware.Front.Caliper.PadMeanRadiusM == 0.1425 &&
            HB.Hardware.Rear.Caliper.PadMeanRadiusM == 0.133 &&
            HB.Hardware.Front.Caliper.PistonDiameterM == 0.0235 &&
            HB.Hardware.Rear.Caliper.PistonDiameterM == 0.0225 &&
            HB.Hardware.Master.MaxLinePressureBar == 112.0 &&
            HB.Hardware.Master.AttackTauS == 0.030 &&
            HB.Hardware.Master.ReleaseTauS == 0.030 &&
            !HB.Hardware.Master.bBrakeByWire &&
            HB.Pedal.KeyboardAttackPerS == 22.0 &&
            HB.Pedal.KeyboardReleasePerS == 20.0 &&
            HB.Pedal.AnalogAttackPerS == 32.0 &&
            !HB.Pedal.bBrakeAssist &&
            HB.Abs.ApplyRatePerS == 12.5 &&
            HB.Abs.ReleaseRatePerS == 32.0 &&
            HB.Abs.TargetSlip == 0.071 &&
            HB.Abs.LowSlip == 0.059 &&
            HB.Abs.HighSlip == 0.108 &&
            HB.Abs.FeedForwardGain == 0.90 &&
            HB.Abs.LateralSlipPenalty == 0.25 &&
            HB.Abs.BaseTargetSlip == 0.071 &&
            HB.Abs.BaseLowSlip == 0.059 &&
            HB.Abs.BaseHighSlip == 0.108 &&
            HB.Abs.BaseApplyRatePerS == 12.5 &&
            HB.Abs.BaseReleaseRatePerS == 32.0 &&
            HB.Abs.BaseFeedbackGain == 18.0 &&
            HB.Abs.BaseLateralSlipPenalty == 0.25 &&
            HB.Ebd.BaseFrontShare == 0.61 &&
            HB.Ebd.MinFrontShare == 0.42 &&
            HB.Ebd.MaxFrontShare == 0.78 &&
            !HB.Regen.bEnabled);

        TestTrue(TEXT("Huracan GT3 AssistConfig & tire load refs 100% bit-identical"),
            HuracanState.AssistConfig.TcTargetSlipRatio == 0.12 &&
            HuracanState.AssistConfig.Tc2Level == TourAssists::Constants::Gt3DefaultTc2Level &&
            HuracanState.AssistConfig.TcIgnitionCutPeriodS == TourAssists::Constants::IceIgnitionCutPeriodS &&
            HuracanState.AssistConfig.EscLevel == 0.0 &&
            HuracanState.AssistConfig.VectorLevel == 0.0 &&
            HuracanState.FrontLoadRefN == 2915.0 &&
            HuracanState.RearLoadRefN == 3725.0);

        const TourAero::FAeroMap HuracanAero = TourAero::FAeroMap::ForVehicle(HuracanProf);
        const TourAero::FAeroMap Gt3RaceAero = TourAero::FAeroMap::GT3Race();
        TestTrue(TEXT("Huracan GT3 aero map 100% bit-identical to GT3Race()"),
            HuracanAero.CdA == Gt3RaceAero.CdA &&
            HuracanAero.DownArea == Gt3RaceAero.DownArea &&
            HuracanAero.FrontBalance == Gt3RaceAero.FrontBalance &&
            HuracanAero.RideHeightSensitivity == Gt3RaceAero.RideHeightSensitivity &&
            HuracanAero.PitchSensitivity == Gt3RaceAero.PitchSensitivity &&
            HuracanAero.StallRideHeightM == Gt3RaceAero.StallRideHeightM &&
            HuracanAero.SideArea == Gt3RaceAero.SideArea);

        // FControllerConfig::GT3Race() & SU7 Ultra 100% untouched.
        const TourBrakeController::FControllerConfig Gt3RaceCfg = TourBrakeController::FControllerConfig::GT3Race();
        TestTrue(TEXT("FControllerConfig::GT3Race() remains 100% untouched for SU7 & brake tests"),
            Gt3RaceCfg.Abs.TargetSlip == 0.10 &&
            Gt3RaceCfg.Ebd.BaseFrontShare == 0.668 &&
            Gt3RaceCfg.Regen.bEnabled &&
            Gt3RaceCfg.Pedal.bBrakeAssist);

        TourUltra::FVehicleState Su7State;
        Su7State.ApplyProfile(Su7Prof);
        TestTrue(TEXT("SU7 Ultra profile & brake config 100% untouched"),
            !Su7State.Profile.bGT3() &&
            Su7State.Profile.PeakPowerW == TourUltra::FSpec::PeakW &&
            Su7State.BrakeControllerConfig.Ebd.BaseFrontShare == 0.668 &&
            Su7State.BrakeControllerConfig.Regen.bEnabled);

        // Deterministic acceleration (gears 1->4 past 8800 RPM) + heavy braking + downshift sim for Porsche 992.
        TourUltra::FVehicleState SimState;
        SimState.ApplyProfile(P992Prof);
        TourUltra::FBattery Pack;
        const double Dt = 1.0 / 240.0;
        const double StaticF = P992Prof.MassKg * 9.81 * P992Prof.StaticFrontShare * 0.5;
        const double StaticR = P992Prof.MassKg * 9.81 * (1.0 - P992Prof.StaticFrontShare) * 0.5;
        double V = 0.0, MaxRpm = 0.0;
        int32 MaxGear = 1;
        bool bNaN = false;

        // Phase A: 11 s full-throttle acceleration through gears 1 -> 4+.
        for (int32 Tick = 0; Tick < 240 * 11; ++Tick)
        {
            const double Down = 0.5 * 1.225 * P992Prof.BaseClA * V * V;
            TourUltra::FContact C[4];
            for (int32 I = 0; I < 4; ++I)
            {
                C[I].LoadN = (I < 2 ? StaticF + Down * P992Prof.FrontAeroBalance * 0.5
                                    : StaticR + Down * (1.0 - P992Prof.FrontAeroBalance) * 0.5);
                C[I].SpeedMps = V;
                C[I].Asphalt = true;
                C[I].GripScale = 1.0;
                C[I].SurfaceKind = 0;
            }
            const TourUltra::FOutput O = TourUltra::Step(C, V, 1.0, 0.0, Pack, &SimState, Dt);
            double SumFx = 0.0;
            for (int32 I = 0; I < 4; ++I)
            {
                if (!FMath::IsFinite(O.Wheel[I].Fx) || !FMath::IsFinite(O.Wheel[I].LateralN)) bNaN = true;
                SumFx += O.Wheel[I].Fx;
            }
            if (!FMath::IsFinite(O.EngineRpm) || !FMath::IsFinite(O.DragN) || O.Wheel[0].DriveN != 0.0 || O.Wheel[1].DriveN != 0.0)
                bNaN = true;
            V = FMath::Max(0.0, V + (SumFx - O.DragN) / P992Prof.MassKg * Dt);
            MaxRpm = FMath::Max(MaxRpm, SimState.EngineRpm);
            MaxGear = FMath::Max(MaxGear, SimState.Gear);
        }

        TestFalse(TEXT("Porsche 992 acceleration sim has zero NaN and strictly RWD"), bNaN);
        TestTrue(FString::Printf(TEXT("Porsche 992 accelerates cleanly through gears 1->4+ past 8800 RPM (gear=%d maxRpm=%.0f V=%.1f km/h)"),
            MaxGear, MaxRpm, V * 3.6),
            MaxGear >= 4 && MaxRpm >= 8800.0 && MaxRpm <= P992Prof.RedlineRpm + 120.0);

        // Phase B: Heavy braking with realistic longitudinal weight transfer & auto-downshifts.
        const int32 GearBeforeBrake = SimState.Gear;
        int32 MinGearDuringBrake = GearBeforeBrake;
        double FrontShareAccum = 0.0;
        int32 FrontShareSamples = 0;
        double PrevAx = 0.0;
        for (int32 Tick = 0; Tick < 240 * 4 && V > 10.0; ++Tick)
        {
            const double Down = 0.5 * 1.225 * P992Prof.BaseClA * V * V;
            const double TransferAxleN = FMath::Clamp(
                P992Prof.MassKg * (-PrevAx) * P992Prof.CgHeightM / P992Prof.WheelbaseM,
                0.0, StaticR * 1.4);
            TourUltra::FContact C[4];
            for (int32 I = 0; I < 4; ++I)
            {
                C[I].LoadN = (I < 2 ? StaticF + Down * P992Prof.FrontAeroBalance * 0.5 + TransferAxleN * 0.5
                                    : FMath::Max(400.0, StaticR + Down * (1.0 - P992Prof.FrontAeroBalance) * 0.5 - TransferAxleN * 0.5));
                C[I].SpeedMps = V;
                C[I].Asphalt = true;
                C[I].GripScale = 1.0;
                C[I].SurfaceKind = 0;
            }
            const TourUltra::FOutput O = TourUltra::Step(C, V, 0.0, 0.90, Pack, &SimState, Dt);
            double SumFx = 0.0;
            for (int32 I = 0; I < 4; ++I)
            {
                if (!FMath::IsFinite(O.Wheel[I].Fx) || !FMath::IsFinite(O.Wheel[I].BrakeTotalTorqueNm)) bNaN = true;
                SumFx += O.Wheel[I].Fx;
            }
            const double FrontTq = O.Wheel[0].BrakeTotalTorqueNm + O.Wheel[1].BrakeTotalTorqueNm;
            const double RearTq = O.Wheel[2].BrakeTotalTorqueNm + O.Wheel[3].BrakeTotalTorqueNm;
            if (Tick >= 30 && (FrontTq + RearTq) > 500.0)
            {
                FrontShareAccum += FrontTq / (FrontTq + RearTq);
                ++FrontShareSamples;
            }
            PrevAx = (SumFx - O.DragN) / P992Prof.MassKg;
            V = FMath::Max(0.0, V + PrevAx * Dt);
            MinGearDuringBrake = FMath::Min(MinGearDuringBrake, SimState.Gear);
        }
        const double MeanFrontBrakeShare = FrontShareSamples > 0 ? FrontShareAccum / double(FrontShareSamples) : 0.0;

        TestFalse(TEXT("Porsche 992 heavy-braking sim has zero NaN"), bNaN);
        TestTrue(FString::Printf(TEXT("Porsche 992 downshifts cleanly under heavy braking (%d -> %d)"),
            GearBeforeBrake, MinGearDuringBrake),
            MinGearDuringBrake < GearBeforeBrake);
        TestTrue(FString::Printf(TEXT("Porsche 992 braking torque split is realistic rear-biased GT3 (front share %.3f in [0.50, 0.68])"),
            MeanFrontBrakeShare),
            FrontShareSamples > 20 && MeanFrontBrakeShare >= 0.50 && MeanFrontBrakeShare <= 0.68);
    }

    return !HasAnyErrors();
}

#endif
