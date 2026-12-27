#include "TourTireMF62.h"
#include "TourTire.h"
#include "TourContact.h"
#include "TourVehicle.h"
#include "TourPhysicsCore.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Bot Item 324: Option A — Full P1 + P2 Tire Thermal Physics Calibration deterministic unit suite:
//   P1-1: Unfrozen Xiaomi SU7 Ultra thermal, brake-to-rim cavity gas, hot pressure (2.55-2.70 bar),
//         active PressureGripSensitivity, wear rate, and non-frozen live MuScale dynamics.
//   P1-2: GT3 rolling/deflection carcass & tread hysteresis warming front tires into 82-95 C +
//         C1-smooth Pirelli DHE cold/peak/overheat grip curve.
//   P1-3: Strengthened MF6.2 pressure grip sensitivity (+0.30 bar -> -3..5% MuY), rim ambient
//         convective cooling reaching multi-lap equilibrium (~1.86-1.92 bar), and pressure-coupled Kz.
//   P1-4: Physically signed cold-vs-hot viscoelastic slip stiffness (cold 40 C stiffer KyAlpha &
//         narrower alpha_peak; hot 140 C softer/mushier; surface compliance decoupled).
//   P2-1: Contact-patch load/camber-weighted 3-zone grip evaluation vs flat 1/3 average.
//   P2-2: Unified GT3 graining window, W.MuScale including PressMuY, road conduction, wet cooling,
//         and 30-240 Hz bit-identical determinism across GT3 & SU7 Ultra.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireThermalOptionATest, "UnrealTour.Physics.TireThermalOptionA",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireThermalOptionATest::RunTest(const FString&)
{
    using namespace TourTireMF62;
    const auto Print = [](const FString& Msg)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR THERMAL_OPTA %s"), *Msg);
    };

    const FMF62Params Gt3Front = FMF62Params::PirelliDheGT3Front();
    const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const TourUltra::FVehicleProfile Su7Prof = TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));

    // =========================================================================
    // 1. Named SI Constants & Dual-Model Window Alignment (P2-2)
    // =========================================================================
    {
        TestEqual(TEXT("MF6.2 PPx4 = -1.30"), Constants::PPx4, -1.30, 1e-9);
        TestEqual(TEXT("MF6.2 PPy4 = -1.45"), Constants::PPy4, -1.45, 1e-9);
        TestEqual(TEXT("GT3 RimCoolBaseWPerK = 1.5"), Constants::RimCoolBaseWPerK, 1.5, 1e-9);
        TestEqual(TEXT("GT3 RimCoolSpeedWPerKPerMps = 0.085"), Constants::RimCoolSpeedWPerKPerMps, 0.085, 1e-9);
        TestEqual(TEXT("GT3 RollingHysteresisCarcassFraction = 0.50"), Constants::RollingHysteresisCarcassFraction, 0.50, 1e-9);
        TestEqual(TEXT("GT3 RollingHysteresisTreadFraction = 0.32"), Constants::RollingHysteresisTreadFraction, 0.32, 1e-9);
        TestEqual(TEXT("GT3 OptimalLowC = 76.0"), Constants::Gt3OptimalLowC, 76.0, 1e-9);
        TestEqual(TEXT("GT3 OptimalHighC = 100.0"), Constants::Gt3OptimalHighC, 100.0, 1e-9);
        TestEqual(TEXT("GT3 ColdGrip = 0.76"), Constants::ColdGrip, 0.76, 1e-9);
        TestEqual(TEXT("GT3 HotGrip = 0.78"), Constants::HotGrip, 0.78, 1e-9);
        TestEqual(TEXT("Unsprung PressureStiffnessSensitivity = 0.45"),
            TourVehicle::Unsprung::PressureStiffnessSensitivity, 0.45, 1e-9);

        TourUltra::FVehicleState Gt3VS;
        Gt3VS.ApplyProfile(Gt3Prof);
        TestEqual(TEXT("P2-2: GT3 TourTire WindowLowC unified with MF6.2 OptimalLowC"),
            Gt3VS.Params.WindowLowC, Gt3VS.Thermal3ZoneParams.OptimalLowC, 1e-9);
        TestEqual(TEXT("P2-2: GT3 TourTire WindowHighC unified with MF6.2 OptimalHighC"),
            Gt3VS.Params.WindowHighC, Gt3VS.Thermal3ZoneParams.OptimalHighC, 1e-9);

        TourUltra::FVehicleState Su7VS;
        Su7VS.ApplyProfile(Su7Prof);
        TestEqual(TEXT("P1-1: SU7 TreadHeatCapacity = 14000 J/K"),
            Su7VS.Params.TreadHeatCapacityJPerK, TourUltra::Su7TreadHeatCapacityJPerK, 1e-9);
        TestEqual(TEXT("P1-1: SU7 CarcassHeatCapacity = 30000 J/K"),
            Su7VS.Params.CarcassHeatCapacityJPerK, TourUltra::Su7CarcassHeatCapacityJPerK, 1e-9);
        TestTrue(TEXT("P1-1: SU7 HeatFraction in [0.22, 0.28], PressureGripSensitivity in [1.2, 1.6], WearRatePerMJ = 0.002"),
            Su7VS.Params.HeatFraction >= 0.22 && Su7VS.Params.HeatFraction <= 0.28 &&
            Su7VS.Params.PressureGripSensitivity >= 1.2 && Su7VS.Params.PressureGripSensitivity <= 1.6 &&
            FMath::IsNearlyEqual(Su7VS.Params.WearRatePerMJ, 0.002, 1e-9));
        TestTrue(TEXT("P1-1: SU7 grid pressure starts authentically in [245, 265] kPa (not 300 kPa)"),
            Su7VS.Tire[0].PressureKPa >= 245.0 && Su7VS.Tire[0].PressureKPa <= 265.0);
    }

    // =========================================================================
    // 2. [P1-2] GT3 Rolling Hysteresis Warms Into 82-95 C + Pirelli DHE Curve
    // =========================================================================
    {
        FThermal3ZoneParams TP;

        // 2a. Pirelli DHE curve shape: cold floor, warm-blanket start, peak at 91 C, hot falloff.
        auto EvalIso = [&](double TempC)
        {
            FThermal3ZoneState S;
            S.Init(TempC, TempC, TP);
            return S.EffectiveGripScale;
        };
        const double G20 = EvalIso(20.0);
        const double G40 = EvalIso(40.0);
        const double G68 = EvalIso(68.0);
        const double G75 = EvalIso(75.0);
        const double G76 = EvalIso(76.0);
        const double G88 = EvalIso(88.0);
        const double G100 = EvalIso(100.0);
        const double G130 = EvalIso(130.0);
        const double G145 = EvalIso(145.0);
        Print(FString::Printf(
            TEXT("dhe_curve 20C=%.4f 40C=%.4f 68C=%.4f 75C=%.4f 76C=%.4f 88C=%.4f 100C=%.4f 130C=%.4f 145C=%.4f"),
            G20, G40, G68, G75, G76, G88, G100, G130, G145));
        TestEqual(TEXT("P1-2: 20 C bulk grip matches ColdGrip 0.76"), G20, 0.76, 1e-6);
        TestTrue(TEXT("P1-2: 40 C cold grip in [0.87, 0.91] and strictly rising to 88 C peak"),
            G40 >= 0.87 && G40 <= 0.91 && G40 < G68 && G68 < G75 && G75 < G76 && G76 < G88);
        TestTrue(TEXT("P1-2: 75-76 C warm-blanket launch predictable (>= 0.994) with genuine cold warm-up below 70 C"),
            G75 >= 0.994 && G76 < 0.999 && G68 < 0.990);
        TestEqual(TEXT("P1-2: 88 C peak grip = 1.0000"), G88, 1.0, 1e-9);
        TestTrue(TEXT("P1-2: Symmetric window edges (76/100 C) taper smoothly and hot falloff lowers grip"),
            FMath::IsNearlyEqual(G76, G100, 1e-9) && G100 > G130 && G130 > G145 && G145 < 0.75);

        // 2b. Rolling hysteresis warms GT3 front tire cleanly into 82-95 C over 2-lap duty cycle (~260 s)
        //     instead of cooling down like the old RollingPowerW=0 path.
        FThermal3ZoneState WithHyst, NoHyst;
        WithHyst.Init(78.0, 72.0, TP);
        NoHyst.Init(78.0, 72.0, TP);
        FThermal3ZoneInput SilverstoneFront;
        SilverstoneFront.SlipPowerW = 7200.0;       // W, Silverstone average loaded front cornering slip power
        SilverstoneFront.ForwardSpeedMps = 46.0;    // m/s (~165 km/h average Silverstone lap speed)
        SilverstoneFront.InwardCamberRad = FMath::DegreesToRadians(1.4);
        SilverstoneFront.BrakeRotorTempC = 310.0;   // C, typical Silverstone lap-average front rotor temp
        SilverstoneFront.LateralLoadShift = 0.35;
        SilverstoneFront.RollingPowerW = 0.013 * 3600.0 * 46.0; // W (~2153 W Crr*Fz*|V|)
        SilverstoneFront.RoadTempC = Constants::DefaultRoadTempC;
        SilverstoneFront.Wetness = 0.0;

        FThermal3ZoneInput NoHystIn = SilverstoneFront;
        NoHystIn.RollingPowerW = 0.0;

        for (int32 K = 0; K < 260; ++K)
        {
            StepThermal3Zone(WithHyst, SilverstoneFront, TP, 1.0);
            StepThermal3Zone(NoHyst, NoHystIn, TP, 1.0);
        }
        Print(FString::Printf(
            TEXT("gt3_2lap_hyst withHyst=%.2fC(P=%.3fbar) vs noHyst=%.2fC(P=%.3fbar)"),
            WithHyst.MeanTreadC(), WithHyst.PressureKPa * 0.01,
            NoHyst.MeanTreadC(), NoHyst.PressureKPa * 0.01));
        TestTrue(TEXT("P1-2: GT3 rolling hysteresis warms front tire cleanly into [82, 95] C working sweet spot"),
            WithHyst.MeanTreadC() >= 82.0 && WithHyst.MeanTreadC() <= 95.0 &&
            WithHyst.MeanTreadC() > NoHyst.MeanTreadC() + 8.0);
    }

    // =========================================================================
    // 3. [P1-3] +0.30 Bar Pressure Sensitivity, Rim Cooling Equilibrium & Kz Coupling
    // =========================================================================
    {
        // 3a. +0.30 bar over-inflation drops GT3 peak MuY by 3-5% and MuX by ~3-4%.
        FMF62Input NomIn;
        NomIn.LoadN = Gt3Front.NominalLoadN;
        NomIn.SlipAngleRad = -FMath::DegreesToRadians(7.0);
        NomIn.ForwardSpeedMps = 45.0;
        NomIn.PressureKPa = Constants::Gt3NominalPressureKPa; // 186 kPa
        const FMF62Output NomOut = Evaluate(NomIn, Gt3Front);

        FMF62Input OverIn = NomIn;
        OverIn.PressureKPa = Constants::Gt3NominalPressureKPa + 30.0; // +0.30 bar (216 kPa)
        const FMF62Output OverOut = Evaluate(OverIn, Gt3Front);

        const double MuYDropPct = 100.0 * (1.0 - OverOut.MuY / NomOut.MuY);
        const double MuXDropPct = 100.0 * (1.0 - OverOut.MuX / NomOut.MuX);
        const double NomKz = TourVehicle::Unsprung::PressureScaledTireRateNPerM(NomIn.PressureKPa, Gt3Front.NominalPressureKPa);
        const double OverKz = TourVehicle::Unsprung::PressureScaledTireRateNPerM(OverIn.PressureKPa, Gt3Front.NominalPressureKPa);
        const double KzGainPct = 100.0 * (OverKz / NomKz - 1.0);
        Print(FString::Printf(
            TEXT("pressure_+0.30bar MuYDrop=%.2f%% MuXDrop=%.2f%% Kz=%.0f->%.0fN/m (+%.2f%%)"),
            MuYDropPct, MuXDropPct, NomKz, OverKz, KzGainPct));
        TestTrue(TEXT("P1-3: +0.30 bar over-inflation drops GT3 peak MuY by 3-5%"),
            MuYDropPct >= 3.0 && MuYDropPct <= 5.0);
        TestTrue(TEXT("P1-3: +0.30 bar over-inflation drops GT3 peak MuX by 2.5-4.5%"),
            MuXDropPct >= 2.5 && MuXDropPct <= 4.5);
        TestTrue(TEXT("P1-3: +0.30 bar over-inflation raises vertical tire spring rate Kz by +5..10%"),
            OverKz > NomKz && KzGainPct >= 5.0 && KzGainPct <= 10.0);

        // 3b. Rim ambient convective cooling stabilizes GasRimC & hot pressure over 10-minute stint
        //     around ~1.86-1.93 bar instead of creeping upward indefinitely.
        FThermal3ZoneParams TP;
        FThermal3ZoneState StintWithCool, StintNoCool;
        StintWithCool.Init(78.0, 72.0, TP);
        FThermal3ZoneParams NoRimCoolP = TP;
        NoRimCoolP.RimCoolBaseWPerK = 0.0;
        NoRimCoolP.RimCoolSpeedWPerKPerMps = 0.0;
        StintNoCool.Init(78.0, 72.0, NoRimCoolP);

        FThermal3ZoneInput StintIn;
        StintIn.SlipPowerW = 7000.0;
        StintIn.ForwardSpeedMps = 46.0;
        StintIn.BrakeRotorTempC = 320.0;
        StintIn.RollingPowerW = 0.013 * 3600.0 * 46.0;

        double PAt15Min = 0.0, PAt20Min = 0.0;
        for (int32 S = 1; S <= 1200; ++S)
        {
            StepThermal3Zone(StintWithCool, StintIn, TP, 1.0);
            StepThermal3Zone(StintNoCool, StintIn, NoRimCoolP, 1.0);
            if (S == 900) PAt15Min = StintWithCool.PressureKPa;
            if (S == 1200) PAt20Min = StintWithCool.PressureKPa;
        }
        Print(FString::Printf(
            TEXT("rim_equil 15min=%.2fkPa 20min=%.2fkPa gasRim=%.1fC vs noRimCool=%.1fC(%.2fkPa)"),
            PAt15Min, PAt20Min, StintWithCool.GasRimC, StintNoCool.GasRimC, StintNoCool.PressureKPa));
        TestTrue(TEXT("P1-3: Rim ambient cooling stabilizes GasRimC and hot pressure near equilibrium [186, 195] kPa"),
            PAt20Min >= 186.0 && PAt20Min <= 195.0 &&
            FMath::Abs(PAt20Min - PAt15Min) < 1.5 &&
            StintWithCool.GasRimC < StintNoCool.GasRimC - 15.0);
    }

    // =========================================================================
    // 4. [P1-4] Physically Signed Cold-vs-Hot Slip Stiffness (KyAlpha, KxKappa)
    // =========================================================================
    {
        FMF62Input BaseIn;
        BaseIn.LoadN = Gt3Front.NominalLoadN;
        BaseIn.SlipAngleRad = -FMath::DegreesToRadians(3.0);
        BaseIn.SlipRatio = 0.04;
        BaseIn.ForwardSpeedMps = 45.0;
        BaseIn.PressureKPa = Constants::Gt3NominalPressureKPa;
        BaseIn.SurfaceMuScale = 1.0;

        FMF62Input ColdIn = BaseIn;
        ColdIn.ThermalMuScale = 0.87;
        ColdIn.RubberTempC = 40.0;

        FMF62Input OptIn = BaseIn;
        OptIn.ThermalMuScale = 1.00;
        OptIn.RubberTempC = 91.0;

        FMF62Input HotIn = BaseIn;
        HotIn.ThermalMuScale = 0.82;
        HotIn.RubberTempC = 140.0;

        const FMF62Output ColdOut = Evaluate(ColdIn, Gt3Front);
        const FMF62Output OptOut = Evaluate(OptIn, Gt3Front);
        const FMF62Output HotOut = Evaluate(HotIn, Gt3Front);

        const double ColdKyRatio = ColdOut.CorneringStiffnessNPerRad / OptOut.CorneringStiffnessNPerRad;
        const double HotKyRatio = HotOut.CorneringStiffnessNPerRad / OptOut.CorneringStiffnessNPerRad;
        const double ColdKxRatio = ColdOut.LongSlipStiffnessN / OptOut.LongSlipStiffnessN;
        const double HotKxRatio = HotOut.LongSlipStiffnessN / OptOut.LongSlipStiffnessN;

        // Grass low-mu surface compliance remains strictly decoupled and softens KyAlpha.
        FMF62Input GrassIn = OptIn;
        GrassIn.SurfaceMuScale = 0.30;
        const FMF62Output GrassOut = Evaluate(GrassIn, Gt3Front);

        Print(FString::Printf(
            TEXT("modulus Ky(40C/91C)=%.3f Ky(140C/91C)=%.3f Kx(40C/91C)=%.3f Kx(140C/91C)=%.3f alphaPk(40/91/140)=%.2f/%.2f/%.2fdeg grassKy=%.3f"),
            ColdKyRatio, HotKyRatio, ColdKxRatio, HotKxRatio,
            FMath::RadiansToDegrees(ColdOut.EffectiveAlphaPeakRad),
            FMath::RadiansToDegrees(OptOut.EffectiveAlphaPeakRad),
            FMath::RadiansToDegrees(HotOut.EffectiveAlphaPeakRad),
            GrassOut.CorneringStiffnessNPerRad / OptOut.CorneringStiffnessNPerRad));

        TestTrue(TEXT("P1-4: Cold tire (40 C) has +6..12% HIGHER KyAlpha & KxKappa than optimal (91 C)"),
            ColdKyRatio >= 1.06 && ColdKyRatio <= 1.12 &&
            ColdKxRatio >= 1.06 && ColdKxRatio <= 1.12);
        TestTrue(TEXT("P1-4: Cold tire (40 C) has narrower, snappier breakaway alpha_peak than optimal (91 C)"),
            ColdOut.EffectiveAlphaPeakRad < OptOut.EffectiveAlphaPeakRad - FMath::DegreesToRadians(0.8));
        TestTrue(TEXT("P1-4: Overheated tire (140 C) has -12..-22% LOWER KyAlpha & KxKappa than optimal (91 C)"),
            HotKyRatio >= 0.78 && HotKyRatio <= 0.88 &&
            HotKxRatio >= 0.78 && HotKxRatio <= 0.88);
        TestTrue(TEXT("P1-4: Low-mu surface (grass 0.30) still softens KyAlpha proportionally"),
            FMath::IsNearlyEqual(GrassOut.CorneringStiffnessNPerRad / OptOut.CorneringStiffnessNPerRad, 0.30, 0.01));
    }

    // =========================================================================
    // 5. [P2-1 & P2-2] Load-Weighted 3-Zone Grip, Wet Evaporative Cooling & W.MuScale Truth
    // =========================================================================
    {
        FThermal3ZoneParams TP;

        // 5a. Load-weighted 3-zone grip differs properly from flat 1/3 when outer shoulder is hot under load.
        FThermal3ZoneState UniformState;
        UniformState.Init(91.0, 85.0, TP);
        UniformState.TreadC[0] = 91.0;  // Inner optimal
        UniformState.TreadC[1] = 91.0;  // Mid optimal
        UniformState.TreadC[2] = 135.0; // Outer severely overheated
        UniformState.FlashC[0] = 91.0;
        UniformState.FlashC[1] = 91.0;
        UniformState.FlashC[2] = 145.0;
        UniformState.ZoneLoadShare[0] = 1.0 / 3.0;
        UniformState.ZoneLoadShare[1] = 1.0 / 3.0;
        UniformState.ZoneLoadShare[2] = 1.0 / 3.0;
        const double FlatThirdGrip = EvaluateThermal3ZoneGripScale(UniformState, TP);

        FThermal3ZoneState OuterLoadedState = UniformState;
        OuterLoadedState.ZoneLoadShare[0] = 0.14; // unloaded inside rib
        OuterLoadedState.ZoneLoadShare[1] = 0.33; // mid rib
        OuterLoadedState.ZoneLoadShare[2] = 0.53; // heavily loaded outer shoulder!
        const double OuterLoadedGrip = EvaluateThermal3ZoneGripScale(OuterLoadedState, TP);

        FThermal3ZoneState InnerLoadedState = UniformState;
        InnerLoadedState.ZoneLoadShare[0] = 0.53; // heavily loaded cool inner rib
        InnerLoadedState.ZoneLoadShare[1] = 0.33;
        InnerLoadedState.ZoneLoadShare[2] = 0.14;
        const double InnerLoadedGrip = EvaluateThermal3ZoneGripScale(InnerLoadedState, TP);

        Print(FString::Printf(
            TEXT("load_weighted_3zone outerLoaded=%.4f < flat1/3=%.4f < innerLoaded=%.4f"),
            OuterLoadedGrip, FlatThirdGrip, InnerLoadedGrip));
        TestTrue(TEXT("P2-1: Heavy outer-shoulder load weights hot outer shoulder more heavily than flat 1/3"),
            OuterLoadedGrip < FlatThirdGrip - 0.025 && InnerLoadedGrip > FlatThirdGrip + 0.025);

        // 5b. Wetness evaporative cooling: Wetness=1 cools markedly faster than Wetness=0 (dry).
        FThermal3ZoneState DryS, WetS;
        DryS.Init(95.0, 85.0, TP);
        WetS.Init(95.0, 85.0, TP);
        FThermal3ZoneInput DryIn;
        DryIn.SlipPowerW = 4000.0;
        DryIn.ForwardSpeedMps = 45.0;
        DryIn.RollingPowerW = 1800.0;
        DryIn.BrakeRotorTempC = 200.0;
        DryIn.Wetness = 0.0;
        FThermal3ZoneInput WetIn = DryIn;
        WetIn.Wetness = 1.0;
        for (int32 K = 0; K < 60; ++K)
        {
            StepThermal3Zone(DryS, DryIn, TP, 1.0);
            StepThermal3Zone(WetS, WetIn, TP, 1.0);
        }
        Print(FString::Printf(
            TEXT("wet_cooling dryTread=%.1fC(flash=%.1fC) vs wetTread=%.1fC(flash=%.1fC)"),
            DryS.MeanTreadC(), DryS.MeanFlashC(), WetS.MeanTreadC(), WetS.MeanFlashC()));
        TestTrue(TEXT("P2-2: Wetness=1 evaporative cooling cools tread/flash markedly faster than dry"),
            WetS.MeanTreadC() < DryS.MeanTreadC() - 10.0 && WetS.MeanFlashC() < DryS.MeanFlashC() - 15.0);

        // 5c. GT3 W.MuScale telemetry includes PressMuY (matches exact MF6.2 solver truth!).
        TourUltra::FVehicleState Gt3VS;
        Gt3VS.ApplyProfile(Gt3Prof);
        // Simulate genuine +0.30 bar over-inflated cold fill (~180 kPa cold -> ~216 kPa hot at 89 C).
        Gt3VS.Thermal3ZoneParams.ColdPressureKPa = 180.0;
        Gt3VS.Thermal3Zone[0].Init(89.0, 89.0, Gt3VS.Thermal3ZoneParams);
        Gt3VS.Tire[0].TreadC = Gt3VS.Thermal3Zone[0].MeanTreadC();
        Gt3VS.LastSyncedTreadC[0] = Gt3VS.Tire[0].TreadC;
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I].LoadN = 3200.0;
            C[I].SpeedMps = 40.0;
            C[I].Asphalt = true;
            C[I].GripScale = 1.0;
        }
        TourUltra::FBattery Pack;
        const TourUltra::FOutput Out = TourUltra::Step(C, 40.0, 0.2, 0.0, Pack, &Gt3VS, 1.0 / 960.0);
        const double ExpectedPressMuY = EvaluatePressureGripScaleY(
            Out.Wheel[0].TirePressureKPa, Gt3VS.TireMF62Front);
        Print(FString::Printf(
            TEXT("gt3_overinflated_muscale P=%.1fkPa PressMuY=%.4f W.MuScale=%.4f"),
            Out.Wheel[0].TirePressureKPa, ExpectedPressMuY, Out.Wheel[0].MuScale));
        TestTrue(TEXT("P2-2: GT3 W.MuScale reflects PressMuY penalty on +0.30 bar over-inflation"),
            ExpectedPressMuY < 0.97 && Out.Wheel[0].MuScale < 0.97);
    }

    // =========================================================================
    // 6. [P1-1] SU7 Ultra Unfrozen 2-Lap Duty Cycle: Warmup, FL>FR, Hot Bar, Live MuScale
    // =========================================================================
    {
        TourUltra::FVehicleState Su7VS;
        Su7VS.ApplyProfile(Su7Prof);
        const double InitTempC = Su7VS.Tire[0].TreadC;
        const double InitPressBar = Su7VS.Tire[0].PressureKPa * 0.01;
        TourUltra::FBattery Pack;
        double MinMuScale = 1.0, MaxMuScale = 0.0;
        TourUltra::FOutput LastOut;

        // Simulate 2 laps (~240 s) of alternating Silverstone cornering (FL loaded > FR) + straights.
        for (int32 Sec = 0; Sec < 240; ++Sec)
        {
            const bool bRightCorner = (Sec % 12) < 7;
            TourUltra::FContact C[4];
            for (int32 I = 0; I < 4; ++I)
            {
                const bool bLeft = (I == 0 || I == 2);
                C[I].LoadN = bRightCorner ? (bLeft ? 7400.0 : 4600.0) : 6000.0;
                C[I].SpeedMps = bRightCorner ? 38.0 : 58.0;
                C[I].SlipAngleRad = bRightCorner ? -FMath::DegreesToRadians(5.2) : 0.0;
                C[I].Asphalt = true;
                C[I].GripScale = 1.0;
            }
            // Simulate hot carbon-ceramic front rotors (450 C) and warm rears (220 C).
            Su7VS.BrakeControllerState.Thermal[0].DiscBulkC = 450.0;
            Su7VS.BrakeControllerState.Thermal[1].DiscBulkC = 430.0;
            Su7VS.BrakeControllerState.Thermal[2].DiscBulkC = 220.0;
            Su7VS.BrakeControllerState.Thermal[3].DiscBulkC = 210.0;
            for (int32 K = 0; K < 10; ++K)
            {
                LastOut = TourUltra::Step(C, C[0].SpeedMps, bRightCorner ? 0.45 : 0.75, 0.0, Pack, &Su7VS, 0.1);
                MinMuScale = FMath::Min(MinMuScale, LastOut.Wheel[0].MuScale);
                MaxMuScale = FMath::Max(MaxMuScale, LastOut.Wheel[0].MuScale);
            }
            Pack.Soc = 0.90;
        }
        const double FlTempC = LastOut.Wheel[0].TempC;
        const double FrTempC = LastOut.Wheel[1].TempC;
        const double FlPressBar = LastOut.Wheel[0].TirePressureKPa * 0.01;
        const double FlWear = LastOut.Wheel[0].Wear;
        Print(FString::Printf(
            TEXT("su7_2lap init=%.1fC(%.3fbar) -> FL=%.1fC FR=%.1fC (d=%.1fC) P=%.3fbar GasRim=%.1fC Wear=%.4f%% MuScale=%.4f..%.4f"),
            InitTempC, InitPressBar, FlTempC, FrTempC, FlTempC - FrTempC,
            FlPressBar, LastOut.Wheel[0].TireGasRimC, FlWear * 100.0, MinMuScale, MaxMuScale));

        TestTrue(TEXT("P1-1: SU7 Ultra genuinely warms up over 2 hard laps into realistic track range (> init + 5 C)"),
            FlTempC > InitTempC + 5.0 && FlTempC < 125.0);
        TestTrue(TEXT("P1-1: SU7 Ultra exhibits clear FL > FR asymmetry on clockwise cornering (> +3 C)"),
            FlTempC > FrTempC + 3.0);
        TestTrue(TEXT("P1-1: SU7 Ultra hot pressure lands authentically in [2.55, 2.78] bar (not 3.00 bar)"),
            FlPressBar >= 2.55 && FlPressBar <= 2.78 && FlPressBar > InitPressBar + 0.03);
        TestTrue(TEXT("P1-1: SU7 Ultra live MuScale is active and dynamic (no longer frozen at 1.0000)"),
            MinMuScale < 0.999 && FlWear > 0.001);
    }

    // =========================================================================
    // 7. 30-240 Hz Bit-Identical Determinism Across Both GT3 and SU7 Ultra
    // =========================================================================
    {
        auto Flat = [](FVector, double& Beyond) { Beyond = -1.0; return 0.0; };
        const int32 Rates[] = { 30, 60, 120, 240 };
        TourPhysics::FStepPolicy Policy;
        Policy.MaxSubstep = 1.0 / 960.0;
        Policy.MaxSubsteps = TourContact::MaxSubsteps;

        for (int32 CarIdx = 0; CarIdx < 2; ++CarIdx)
        {
            const bool bIsGt3 = (CarIdx == 0);
            const TourUltra::FVehicleProfile& Prof = bIsGt3 ? Gt3Prof : Su7Prof;
            uint64 Digests[4] = {};
            for (int32 R = 0; R < 4; ++R)
            {
                const int32 Hz = Rates[R];
                const TourPhysics::FSubstepPlan Plan = TourPhysics::PlanSubsteps(1.0 / double(Hz), Policy);
                TourUltra::FVehicleState VS;
                VS.ApplyProfile(Prof);
                if (bIsGt3)
                {
                    VS.Gear = 4; VS.PendingGear = 4; VS.ClutchEngagement = 1.0; VS.EngineRpm = 6400.0;
                }
                TourContact::FBody B;
                B.X = FVector(0.0, 0.0, 0.50);
                B.V = FVector(48.0, 0.0, 0.0);
                B.W = FVector::ZeroVector;
                B.R = FQuat::Identity;
                B.Moment = FVector(472.3, 2331.3, 2725.7);
                B.Gravity = -9.81;
                B.MassKg = Prof.MassKg;
                TourUltra::FBattery Pack;
                uint64 Hash = 14695981039346656037ull;
                for (int32 F = 0; F < Hz; ++F)
                {
                    for (int32 S = 0; S < Plan.Substeps; ++S)
                    {
                        TourContact::FControls C; C.Pedal = 0.45; C.Steer = 4.0;
                        TourContact::FResult Res;
                        TourContact::Solve(B, C, Pack, Plan.SubstepDt, 1, Flat,
                            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                            Res, &VS);
                        B.Advance(Res.Force, Res.Torque, Plan.SubstepDt);
                        const double Vals[8] = {
                            B.X.X, B.X.Y, B.X.Z,
                            Res.Power.Wheel[0].TempC,
                            Res.Power.Wheel[0].TirePressureKPa,
                            Res.Power.Wheel[0].TireGasRimC,
                            Res.Power.Wheel[0].MuScale,
                            Res.Power.Wheel[0].TireTempOuterC
                        };
                        Hash = TourPhysics::HashDoubles(Vals, UE_ARRAY_COUNT(Vals), Hash);
                    }
                }
                Digests[R] = Hash;
            }
            TestTrue(bIsGt3
                ? TEXT("Determinism: GT3 Option A thermal + pressure + Kz is bit-identical across 30-240 Hz")
                : TEXT("Determinism: SU7 Ultra Option A thermal + pressure + Kz is bit-identical across 30-240 Hz"),
                Digests[0] == Digests[1] && Digests[1] == Digests[2] && Digests[2] == Digests[3]);
        }
    }

    return true;
}
#endif
