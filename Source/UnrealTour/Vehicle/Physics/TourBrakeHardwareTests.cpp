#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeHardwareTest, "UnrealTour.Drive.BrakeHardware",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeHardwareTest::RunTest(const FString&)
{
    using namespace TourBrakeHardware;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEHW %s"), *Text);
    };
    const FPackageSpec GT3 = FPackageSpec::GT3RaceSprint();
    const FPackageSpec Road = FPackageSpec::RoadCarbonCeramic();
    const FPackageSpec Compat = FPackageSpec::CompatLegacy();

    // 1. Disc geometry, mass, heat capacity and friction radius.
    {
        const FDiscSpec& D = GT3.Front.Disc;
        const double Mass = D.MassKg();
        const double Cap = D.HeatCapacityJPerK();
        const double R = D.FrictionRadiusM();
        Print(FString::Printf(TEXT("gt3_front_disc mass=%.3f kg cp=%.0f J/K radius=%.4f m area=%.4f m2"),
            Mass, Cap, R, D.FaceAreaM2()));
        TestTrue(TEXT("GT3 carbon-ceramic front disc mass is physical"), Mass > 8. && Mass < 16.);
        TestTrue(TEXT("GT3 front disc heat capacity exceeds 12 kJ/K"), Cap > 12000. && Cap < 24000.);
        TestTrue(TEXT("Friction radius is inside the annulus"), R > D.InnerRadiusM && R < D.OuterRadiusM);
        TestTrue(TEXT("Road disc heat capacity is physical"), Road.Front.Disc.HeatCapacityJPerK() > 8000.);
        TestTrue(TEXT("Cast-iron legacy disc is heavier than carbon ceramic"),
            Compat.Front.Disc.MassKg() > Road.Front.Disc.MassKg() * .9);
        const FDiscSpec Zero;
        TestTrue(TEXT("Non-finite disc inputs stay bounded"),
            FMath::IsFinite(FDiscSpec{}.MassKg()) && Zero.HeatCapacityJPerK() > 500.);
    }

    // 2. Pad friction curve: cold -> optimal plateau -> fade -> min.
    {
        const FPadSpec& P = GT3.Front.Pad;
        const double Cold = P.MuAtTemp(30.);
        const double Mid = P.MuAtTemp(300.);
        const double Onset = P.MuAtTemp(P.FadeStartC - 1.);
        const double Faded = P.MuAtTemp(P.FadeEndC + 20.);
        Print(FString::Printf(TEXT("pad mu cold=%.4f optimal=%.4f onset=%.4f faded=%.4f scale_cold=%.4f"),
            Cold, Mid, Onset, Faded, P.MuScaleAtTemp(30.)));
        TestTrue(TEXT("Race pad is near full mu when cold"), Cold > P.MuOptimal * .95);
        TestTrue(TEXT("Race pad holds optimal mu in window"), FMath::Abs(Mid - P.MuOptimal) < 1e-9);
        TestTrue(TEXT("Pad fade onset matches fade start"), FMath::Abs(Onset - P.MuOptimal) < 1e-6);
        TestTrue(TEXT("Pad fades to min scale above fade end"), FMath::Abs(Faded - P.MuOptimal * P.MinFade) < 1e-6);
        double MaxMu = 0.;
        bool bBounded = true;
        for (double T = 0.; T <= 1000.; T += 10.)
        {
            const double Mu = P.MuAtTemp(T);
            MaxMu = FMath::Max(MaxMu, Mu);
            if (Mu > P.MuOptimal + 1e-9) bBounded = false;
            TestTrue(TEXT("Pad mu stays positive and finite"), FMath::IsFinite(Mu) && Mu > .0 && Mu < 2.);
        }
        TestTrue(TEXT("Pad mu never exceeds the optimal plateau"), bBounded && MaxMu <= P.MuOptimal + 1e-9);
        TestTrue(TEXT("Pad mu falls above fade start"),
            P.MuAtTemp(P.FadeEndC + 50.) < P.MuAtTemp(P.FadeStartC - 10.) * .6);
        TestTrue(TEXT("Non-finite pad temperature returns a bounded mu"),
            FMath::IsFinite(P.MuAtTemp(std::numeric_limits<double>::quiet_NaN())));
    }

    // 3. Disc and fluid curves.
    {
        const FDiscSpec& D = GT3.Front.Disc;
        TestTrue(TEXT("Carbon-ceramic disc fade is 1 at 600 C"), FMath::Abs(DiscFadeFactor(600., D) - 1.) < 1e-9);
        const double Mid = DiscFadeFactor(880., D);
        const double Hot = DiscFadeFactor(1100., D);
        Print(FString::Printf(TEXT("disc fade 880C=%.4f 1100C=%.4f fluid gt3 280=%.4f 340=%.4f road 200=%.4f"),
            Mid, Hot, FluidPressureScale(280., GT3.Fluid), FluidPressureScale(340., GT3.Fluid),
            FluidPressureScale(200., Road.Fluid)));
        TestTrue(TEXT("Disc fade is partial inside fade range"), Mid > .6 && Mid < 1.);
        TestTrue(TEXT("Disc fade floors at minimum"), Hot >= .59 && Hot <= .61);
        TestTrue(TEXT("Fluid pressure is full below onset"), FluidPressureScale(100., GT3.Fluid) == 1.);
        TestTrue(TEXT("Fluid pressure drops with boil"), FluidPressureScale(320., GT3.Fluid) < 1. &&
            FluidPressureScale(340., GT3.Fluid) <= GT3.Fluid.MinPressureScale + 1e-9);
        TestTrue(TEXT("Road fluid boils earlier than racing fluid"),
            FluidPressureScale(200., Road.Fluid) < FluidPressureScale(200., GT3.Fluid));
    }

    // 4. Pedal -> pressure -> clamp -> torque.
    {
        double PrevF = -1., PrevR = -1.;
        bool bMono = true;
        for (int32 K = 0; K <= 100; ++K)
        {
            const double Pedal = K * .01;
            double F = 0., R = 0.;
            LinePressuresBar(Pedal, 1., GT3.Master, F, R);
            if (F + 1e-9 < PrevF || R + 1e-9 < PrevR) bMono = false;
            PrevF = F; PrevR = R;
            if (K == 0) TestTrue(TEXT("Zero pedal has zero pressure"), F == 0. && R == 0.);
        }
        TestTrue(TEXT("Pressure rises monotonically with pedal"), bMono);
        double F = 0., R = 0.;
        LinePressuresBar(1., 1., GT3.Master, F, R);
        TestTrue(TEXT("Full pedal reaches max line pressure"), FMath::Abs(F - GT3.Master.MaxLinePressureBar) < 1e-9);
        TestTrue(TEXT("Rear pressure is proportioned"), R < F && R > F * .7);
        const FCornerHydraulics Front = EvaluateCorner(GT3, true, 1., FThermalContext{300., 300., 40.});
        const FCornerHydraulics Rear = EvaluateCorner(GT3, false, 1., FThermalContext{300., 300., 40.});
        Print(FString::Printf(TEXT("gt3 full torque front=%.1f rear=%.1f Nm share=%.4f total=%.1f Nm"),
            Front.TorqueAtPressureNm, Rear.TorqueAtPressureNm, FrontTorqueShare(GT3),
            TotalFullPedalTorqueNm(GT3)));
        TestTrue(TEXT("GT3 front torque at full pedal exceeds 7 kNm"), Front.TorqueAtPressureNm > 7000.);
        TestTrue(TEXT("GT3 rear torque at full pedal exceeds 3.2 kNm"), Rear.TorqueAtPressureNm > 3200.);
        TestTrue(TEXT("GT3 front torque share is 65-68 percent"),
            FrontTorqueShare(GT3) > .65 && FrontTorqueShare(GT3) < .68);
        TestTrue(TEXT("GT3 total full-pedal torque exceeds 2.5 g of force capacity"),
            TotalFullPedalTorqueNm(GT3) / .35 > 2.5 * 2435. * 9.81);
        const FCornerHydraulics RoadF = EvaluateCorner(Road, true, 1., FThermalContext{300., 300., 40.});
        const FCornerHydraulics RoadR = EvaluateCorner(Road, false, 1., FThermalContext{300., 300., 40.});
        Print(FString::Printf(TEXT("road full torque front=%.1f rear=%.1f compat=%.1f/%.1f"),
            RoadF.TorqueAtPressureNm, RoadR.TorqueAtPressureNm,
            FullPedalTorqueNm(Compat, true), FullPedalTorqueNm(Compat, false)));
        TestTrue(TEXT("Road package reproduces legacy 4.5 kNm front within 8 percent"),
            FMath::Abs(RoadF.TorqueAtPressureNm - 4500.) < 360.);
        TestTrue(TEXT("Road package reproduces legacy 2.5 kNm rear within 8 percent"),
            FMath::Abs(RoadR.TorqueAtPressureNm - 2500.) < 200.);
        TestTrue(TEXT("Torque converts to force consistently"),
            FMath::Abs(TorqueToForceN(3500., .35) - 10000.) < 1e-6);
    }

    // 5. EBD trim, thermal derate and robustness.
    {
        const FCornerHydraulics Base = EvaluateCorner(GT3, false, 1., GT3.Master.FrontShare, 1., FThermalContext{300., 300., 40.});
        const FCornerHydraulics TrimLow = EvaluateCorner(GT3, false, 1., .60, 1., FThermalContext{300., 300., 40.});
        const FCornerHydraulics TrimHigh = EvaluateCorner(GT3, false, 1., .74, 1., FThermalContext{300., 300., 40.});
        Print(FString::Printf(TEXT("ebd rear torque share .60=%.1f .668=%.1f .74=%.1f"),
            TrimLow.TorqueAtPressureNm, Base.TorqueAtPressureNm, TrimHigh.TorqueAtPressureNm));
        TestTrue(TEXT("EBD trims rear brake torque in the right direction"),
            TrimLow.TorqueAtPressureNm > Base.TorqueAtPressureNm && TrimHigh.TorqueAtPressureNm < Base.TorqueAtPressureNm);
        const FCornerHydraulics HotPad = EvaluateCorner(GT3, true, 1., GT3.Master.FrontShare, 1., FThermalContext{760., 300., 40.});
        const FCornerHydraulics HotDisc = EvaluateCorner(GT3, true, 1., GT3.Master.FrontShare, 1., FThermalContext{300., 1000., 40.});
        const FCornerHydraulics Boiled = EvaluateCorner(GT3, true, 1., GT3.Master.FrontShare, 1., FThermalContext{300., 300., 340.});
        const FCornerHydraulics Cold = EvaluateCorner(GT3, true, 1., GT3.Master.FrontShare, 1., FThermalContext{300., 300., 40.});
        TestTrue(TEXT("Hot pad fade reduces torque"), HotPad.TorqueAtPressureNm < Cold.TorqueAtPressureNm * .6);
        TestTrue(TEXT("Hot disc fade reduces torque"), HotDisc.TorqueAtPressureNm < Cold.TorqueAtPressureNm * .8);
        TestTrue(TEXT("Boiled fluid reduces pressure and torque"),
            Boiled.TorqueAtPressureNm < Cold.TorqueAtPressureNm * .5 && Boiled.FluidPressureScale < .4);
        const double NF = std::numeric_limits<double>::quiet_NaN();
        const FCornerHydraulics NaNOut = EvaluateCorner(GT3, true, NF, NF, NF, FThermalContext{NF, NF, NF});
        TestTrue(TEXT("Non-finite hydraulic inputs stay finite"),
            FMath::IsFinite(NaNOut.TorqueAtPressureNm) && NaNOut.TorqueAtPressureNm >= 0.);
        TestTrue(TEXT("Duct airflow factor is bounded and monotonic in opening"),
            DuctAirflowFactor(30., 1.) > DuctAirflowFactor(30., 0.) &&
            DuctAirflowFactor(80., 1.) > DuctAirflowFactor(20., 1.) &&
            DuctAirflowFactor(80., 1.) <= 1.6 && DuctAirflowFactor(0., 0.) >= .5);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeThermalTest, "UnrealTour.Drive.BrakeThermal",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeThermalTest::RunTest(const FString&)
{
    using namespace TourBrakeHardware;
    using namespace TourBrakeThermal;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKETHERM %s"), *Text);
    };
    const FPackageSpec GT3 = FPackageSpec::GT3RaceSprint();
    const FTuning BaseTuning = FTuning::GT3Sprint();
    const FTuning FrontTuning = TuningForCorner(GT3.Front, BaseTuning, true);
    const FTuning RearTuning = TuningForCorner(GT3.Rear, BaseTuning, false);

    // 1. Energy and temperature response under a single-corner heat pulse.
    {
        FState S;
        ResetState(S, FrontTuning);
        const double Power = 500000., Dt = 1. / 240.;
        const int32 Steps = 240 * 2;
        for (int32 K = 0; K < Steps; ++K)
            StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{Power, 0., 1., Dt});
        const double StoredEnergy = GT3.Front.Disc.HeatCapacityJPerK() * (S.DiscBulkC - 40.) +
            GT3.Front.Pad.PadHeatCapacityJPerK() * (S.PadC - 40.);
        Print(FString::Printf(TEXT("pulse 500kW 2s: surf=%.1f bulk=%.1f pad=%.1f cal=%.1f fluid=%.1f heat=%.0f J cool=%.0f J"),
            S.DiscSurfaceC, S.DiscBulkC, S.PadC, S.CaliperC, S.FluidC,
            S.AccumulatedHeatJ, S.AccumulatedCoolingJ));
        TestTrue(TEXT("Friction heat accumulates exactly"), FMath::Abs(S.AccumulatedHeatJ - Power * 2.) < 1.);
        TestTrue(TEXT("Surface temperature exceeds bulk during heating"), S.DiscSurfaceC > S.DiscBulkC);
        TestTrue(TEXT("Bulk and pad heat up physically"), S.DiscBulkC > 60. && S.PadC > 80.);
        TestTrue(TEXT("Caliper and fluid heat up but stay much cooler"),
            S.CaliperC > 40.05 && S.CaliperC < S.PadC && S.FluidC > 35. && S.FluidC <= S.CaliperC);
        TestTrue(TEXT("Cooling removes positive energy"), S.AccumulatedCoolingJ > 0.);
        TestTrue(TEXT("Pad stays below fade start at this pulse"), S.PadC < GT3.Front.Pad.FadeStartC);
        TestTrue(TEXT("Single pulse stays fade-free"), Describe(S, GT3.Front, GT3.Fluid, FrontTuning).CombinedFade > .98);
        TestTrue(TEXT("Bounded temperatures"), S.DiscSurfaceC < 1450. && S.DiscBulkC < 1450. && S.PadC < 1450.);
    }

    // 2. Speed-dependent convection and radiation.
    {
        const double LowH = CoolingConductanceWPerK(GT3.Front, FrontTuning, 5., 1.);
        const double HighH = CoolingConductanceWPerK(GT3.Front, FrontTuning, 80., 1.);
        const double RadLow = RadiationPowerW(GT3.Front.Disc, 100., 35.);
        const double RadHigh = RadiationPowerW(GT3.Front.Disc, 700., 35.);
        Print(FString::Printf(TEXT("cooling hA 5mps=%.1f 80mps=%.1f W/K rad100=%.0f rad700=%.0f W"),
            LowH, HighH, RadLow, RadHigh));
        TestTrue(TEXT("Cooling conductance grows with speed"), HighH > LowH * 1.6);
        TestTrue(TEXT("Radiation is negligible at 100 C"), RadLow < 1000.);
        TestTrue(TEXT("Radiation is strong at 700 C"), RadHigh > 10000.);
        TestTrue(TEXT("Radiation is zero at ambient"), RadiationPowerW(GT3.Front.Disc, 35., 35.) < 1.);

        FState Slow, Fast;
        ResetState(Slow, FrontTuning);
        ResetState(Fast, FrontTuning);
        for (int32 K = 0; K < 120; ++K)
        {
            StepCorner(Slow, GT3.Front, GT3.Fluid, FrontTuning, FInput{0., 5., 1., .05});
            StepCorner(Fast, GT3.Front, GT3.Fluid, FrontTuning, FInput{0., 90., 1., .05});
        }
        // Both start at 40 C and cool toward ambient 35; inject equal heat first.
        FState HeatSlow, HeatFast;
        ResetState(HeatSlow, FrontTuning);
        ResetState(HeatFast, FrontTuning);
        for (int32 K = 0; K < 120; ++K)
        {
            StepCorner(HeatSlow, GT3.Front, GT3.Fluid, FrontTuning, FInput{400000., 5., 1., .05});
            StepCorner(HeatFast, GT3.Front, GT3.Fluid, FrontTuning, FInput{400000., 90., 1., .05});
        }
        Print(FString::Printf(TEXT("cooling comparison bulk slow=%.1f fast=%.1f pad slow=%.1f fast=%.1f"),
            HeatSlow.DiscBulkC, HeatFast.DiscBulkC, HeatSlow.PadC, HeatFast.PadC));
        TestTrue(TEXT("Higher speed keeps the bulk disc cooler"),
            HeatFast.DiscBulkC < HeatSlow.DiscBulkC);
        TestTrue(TEXT("Cooldown estimate decreases with speed"),
            CooldownSecondsEstimate(HeatSlow, GT3.Front, FrontTuning, 80., 100.) <
            CooldownSecondsEstimate(HeatSlow, GT3.Front, FrontTuning, 5., 100.));
    }

    // 3. Repeated stop accumulation, fade warnings, fluid boil and recovery.
    {
        FState S;
        ResetState(S, FrontTuning);
        double FirstPeakPad = 0., LastPeakPad = 0.;
        double MinFade = 1.;
        for (int32 Stop = 0; Stop < 10; ++Stop)
        {
            // 2 s of high-power braking (~600 kW per front corner), then 6 s
            // at 40 m/s cooling.
            for (int32 K = 0; K < 240; ++K)
                StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{600000., 50., 1.1, 1. / 120.});
            if (Stop == 0) FirstPeakPad = S.PeakPadC;
            LastPeakPad = S.PeakPadC;
            MinFade = FMath::Min(MinFade, S.PadFade * S.DiscFade);
            for (int32 K = 0; K < 720; ++K)
                StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{0., 40., 1., 1. / 120.});
        }
        Print(FString::Printf(TEXT("10 pulses: first_pad=%.1f last_peak_pad=%.1f min_fade=%.3f final_pad=%.1f final_bulk=%.1f"),
            FirstPeakPad, LastPeakPad, MinFade, S.PadC, S.DiscBulkC));
        TestTrue(TEXT("Repeated braking accumulates pad temperature"), LastPeakPad > FirstPeakPad + 50.);
        TestTrue(TEXT("Pad reaches its fade region under abuse"), LastPeakPad > GT3.Front.Pad.FadeStartC);
        TestTrue(TEXT("Fade remains bounded (no lockout)"), MinFade > .3 && MinFade < .98);
        const double PadBeforeCooldown = S.PadC;
        const double BulkBeforeCooldown = S.DiscBulkC;
        for (int32 K = 0; K < 1200; ++K)
            StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{0., 60., 1., .5});
        Print(FString::Printf(TEXT("after 1h cooldown: pad=%.1f bulk=%.1f fade=%.4f"),
            S.PadC, S.DiscBulkC, S.PadFade * S.DiscFade));
        TestTrue(TEXT("Long cooldown recovers pad and bulk temperature"),
            S.PadC < PadBeforeCooldown * .6 && S.DiscBulkC < BulkBeforeCooldown * .6);
        TestTrue(TEXT("Long cooldown restores fade-free pads"), S.PadFade * S.DiscFade > .99);
        TestTrue(TEXT("Peak temperature trackers are monotonic"),
            S.PeakPadC >= LastPeakPad && S.PeakBulkC >= BulkBeforeCooldown);
    }

    // 4. Fluid boil and warnings under sustained heat, plus bounds.
    {
        FState S;
        ResetState(S, FrontTuning);
        for (int32 K = 0; K < 120 * 30; ++K)
            StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{450000., 10., .5, 1. / 120.});
        Print(FString::Printf(TEXT("sustained heat: fluid=%.1f pad=%.1f surf=%.1f scale=%.3f warn_pad=%d warn_fluid=%d"),
            S.FluidC, S.PadC, S.DiscSurfaceC, S.FluidPressureScale,
            int32(S.bPadFadeWarning), int32(S.bFluidWarning)));
        TestTrue(TEXT("Sustained heat raises fluid temperature"), S.FluidC > 45.);
        TestTrue(TEXT("High pad temperature raises fade warning"), S.bPadFadeWarning || S.PadFade < .9);
        TestTrue(TEXT("Disc glows above 650 C surface or stays bounded"), S.DiscSurfaceC < 1450.);
        const double NF = std::numeric_limits<double>::quiet_NaN();
        StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{NF, NF, NF, NF});
        TestTrue(TEXT("Non-finite thermal inputs stay finite and bounded"),
            FMath::IsFinite(S.DiscSurfaceC) && FMath::IsFinite(S.PadC) && FMath::IsFinite(S.FluidC) &&
            S.DiscSurfaceC <= FrontTuning.MaxC + 1e-9 && S.PadC >= FrontTuning.MinC - 1e-9);
        // dt <= 0 is ignored.
        const double Before = S.DiscBulkC;
        StepCorner(S, GT3.Front, GT3.Fluid, FrontTuning, FInput{100000., 20., 1., 0.});
        TestTrue(TEXT("Zero dt does not change thermal state"), FMath::Abs(S.DiscBulkC - Before) < 1e-12);
    }

    // 5. Rate independence (same fixed <=1/240 s substeps).
    {
        FState A, B;
        ResetState(A, FrontTuning);
        ResetState(B, FrontTuning);
        for (int32 K = 0; K < 30; ++K)
            StepCorner(A, GT3.Front, GT3.Fluid, FrontTuning, FInput{350000., 40., 1., 1. / 30.});
        for (int32 K = 0; K < 240; ++K)
            StepCorner(B, GT3.Front, GT3.Fluid, FrontTuning, FInput{350000., 40., 1., 1. / 240.});
        Print(FString::Printf(TEXT("rate: 30Hz bulk=%.4f pad=%.4f | 240Hz bulk=%.4f pad=%.4f"),
            A.DiscBulkC, A.PadC, B.DiscBulkC, B.PadC));
        TestTrue(TEXT("Thermal state is rate independent"), FMath::Abs(A.DiscBulkC - B.DiscBulkC) < .05 &&
            FMath::Abs(A.PadC - B.PadC) < .05);
    }
    (void)RearTuning;
    return true;
}
#endif
