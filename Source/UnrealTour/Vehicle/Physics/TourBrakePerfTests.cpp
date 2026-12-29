#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"
#include "TourBrakeController.h"
#include "TourBrakeDrivetrain.h"
#include "TourBrakeAero.h"
#include "TourBrakeGrip.h"
#include "TourBrakeModes.h"
#include "TourBrakeSurface.h"
#include "TourBrakePlanner.h"
#include "TourPhysicsCore.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

namespace
{
struct FLcg
{
    uint32 State = 0x1234567u;
    uint32 Next()
    {
        State = State * 1664525u + 1013904223u;
        return State;
    }
    double Unit()
    {
        return double(Next() & 0xffffffu) / double(0x1000000u);
    }
    double Range(double Lo, double Hi)
    {
        return Lo + (Hi - Lo) * Unit();
    }
    double Chaos(double Normal)
    {
        const double U = Unit();
        if (U < .015) return std::numeric_limits<double>::quiet_NaN();
        if (U < .03) return std::numeric_limits<double>::infinity();
        if (U < .045) return -std::numeric_limits<double>::infinity();
        if (U < .06) return 1.e9 * (Unit() < .5 ? -1. : 1.);
        return Normal;
    }
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeRobustnessTest, "UnrealTour.Drive.BrakeRobustness",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeRobustnessTest::RunTest(const FString&)
{
    using namespace TourBrakeHardware;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEROBUST %s"), *Text);
    };
    const FPackageSpec GT3 = FPackageSpec::GT3RaceSprint();
    const TourBrakeThermal::FTuning FrontTuning = TourBrakeThermal::TuningForCorner(GT3.Front,
        TourBrakeThermal::FTuning::GT3Sprint(), true);
    const TourBrakeController::FControllerConfig Cfg = TourBrakeController::FControllerConfig::GT3Race();
    const TourBrakeDrivetrain::FRegenSpec RegenSpec = TourBrakeDrivetrain::FRegenSpec::Production();
    const TourBrakeAero::FActiveAeroSpec AeroSpec = TourBrakeAero::FActiveAeroSpec::Su7ActiveAero();
    const TourBrakePlanner::FBrakeEnvelope Env = TourBrakePlanner::FBrakeEnvelope::GT3Race();
    FLcg Rng;

    // 1. Deterministic randomized fuzz across all braking modules.
    {
        FCornerHydraulics Hyd;
        TourBrakeThermal::FState Ther;
        TourBrakeThermal::ResetState(Ther, FrontTuning);
        TourBrakeController::FControllerState Ctrl;
        TourBrakeController::ResetState(Ctrl, Cfg);
        TourBrakeDrivetrain::FRegenState Regen;
        TourBrakeDrivetrain::ResetState(Regen, RegenSpec);
        TourBrakeAero::FAeroBrakeState Aero;
        TourBrakeAero::ResetState(Aero);
        TourBrakeSurface::FState Surf;
        TourBrakeSurface::ResetState(Surf);
        TourBrakeModes::FHudState Hud;
        TourBrakeModes::FAudioCueState Cue;
        TourBrakeModes::FAutoBrakeState Auto;
        Auto.bEnabled = true;
        int32 FiniteFailures = 0;
        for (int32 K = 0; K < 1500; ++K)
        {
            if (K % 250 == 0)
            {
                TourBrakeThermal::ResetState(Ther, FrontTuning);
                TourBrakeController::ResetState(Ctrl, Cfg);
                TourBrakeDrivetrain::ResetState(Regen, RegenSpec);
                TourBrakeAero::ResetState(Aero);
                TourBrakeSurface::ResetState(Surf);
            }
            const double Dt = Rng.Range(.001, .05);
            const double Speed = Rng.Chaos(Rng.Range(0., 110.));
            const double Pedal = Rng.Chaos(Rng.Range(-.2, 1.2));
            const double TempPad = Rng.Range(-40., 850.);
            const double TempDisc = Rng.Range(-40., 1000.);
            const double TempFluid = Rng.Range(-20., 380.);

            const FThermalContext Ctx{TempPad, TempDisc, TempFluid};
            Hyd = EvaluateCorner(GT3, (K & 1) == 0, Pedal, Rng.Range(.4, .9), Rng.Range(.1, 1.2), Ctx);
            if (!FMath::IsFinite(Hyd.TorqueAtPressureNm) || Hyd.TorqueAtPressureNm < 0. ||
                Hyd.TorqueAtPressureNm > 20000. || Hyd.PadMu < 0. || Hyd.PadMu > 2.)
                ++FiniteFailures;

            const TourBrakeThermal::FInput TIn{Rng.Chaos(Rng.Range(0., 800000.)), Speed,
                Rng.Range(.1, 1.8), Dt};
            TourBrakeThermal::StepCorner(Ther, GT3.Front, GT3.Fluid, FrontTuning, TIn);
            if (!FMath::IsFinite(Ther.DiscSurfaceC) || !FMath::IsFinite(Ther.DiscBulkC) ||
                !FMath::IsFinite(Ther.PadC) || !FMath::IsFinite(Ther.FluidC) ||
                Ther.DiscSurfaceC < -20.1 || Ther.DiscSurfaceC > 1450.1 ||
                Ther.FluidC < -20.1 || Ther.FluidC > 1450.1)
                ++FiniteFailures;

            TourBrakeController::FControllerInput In;
            In.Pedal = Pedal;
            In.SpeedMps = Speed;
            In.Dt = Dt;
            In.Handbrake = Rng.Range(0., 1.);
            In.TireCapacityN[0] = Rng.Range(0., 20000.);
            In.TireCapacityN[1] = Rng.Range(0., 20000.);
            In.TireCapacityN[2] = Rng.Range(0., 12000.);
            In.TireCapacityN[3] = Rng.Range(0., 12000.);
            In.TireLoadN[0] = Rng.Range(0., 12000.);
            In.TireLoadN[1] = In.TireLoadN[0];
            In.TireLoadN[2] = Rng.Range(0., 8000.);
            In.TireLoadN[3] = In.TireLoadN[2];
            for (int32 I = 0; I < 4; ++I)
            {
                In.WheelSpeedMps[I] = Speed;
                In.SlipRatio[I] = Rng.Range(-.8, .1);
                In.LateralUtilization[I] = Rng.Range(0., 1.);
                In.AvailableRegenTorqueNm[I] = Rng.Range(0., 3000.);
                In.EscTorqueDeltaNm[I] = Rng.Range(-3000., 3000.);
                In.CoolingScale[I] = Rng.Range(.2, 1.4);
            }
            In.bThresholdMode = (K % 17 == 0);
            const auto Out = TourBrakeController::Step(Ctrl, Cfg, In);
            for (int32 I = 0; I < 4; ++I)
            {
                const auto& W = Out.Wheel[I];
                if (!FMath::IsFinite(W.TotalTorqueNm) || W.TotalTorqueNm < 0. ||
                    W.TotalTorqueNm > 40000. || W.AbsScale < 0. || W.AbsScale > 1.0001 ||
                    W.DiscSurfaceC < -20.1 || W.DiscSurfaceC > 1450.1 || W.PadC < -20.1)
                    ++FiniteFailures;
            }
            if (!FMath::IsFinite(Out.EffectivePedal) || Out.EffectivePedal < 0. || Out.EffectivePedal > 1.)
                ++FiniteFailures;

            const double Brake[4] = {Rng.Range(0., 12000.), Rng.Range(0., 12000.),
                Rng.Range(0., 8000.), Rng.Range(0., 8000.)};
            const double Cap[4] = {12000., 12000., 6000., 6000.};
            const auto ROut = TourBrakeDrivetrain::Step(Regen, RegenSpec, Speed, Rng.Range(0., 1.), Brake, Cap, Dt);
            if (!FMath::IsFinite(ROut.TotalRegenN) || !FMath::IsFinite(ROut.RegenEnergyJ) ||
                !FMath::IsFinite(Regen.BatteryTempC) || ROut.TotalRegenN < 0.)
                ++FiniteFailures;

            TourBrakeAero::FAeroBrakeInput AIn;
            AIn.SpeedMps = Speed;
            AIn.BrakePedal = Pedal;
            AIn.PitchRad = Rng.Range(-.2, .2);
            AIn.RollRad = Rng.Range(-.2, .2);
            AIn.YawRad = Rng.Range(-.6, .6);
            AIn.RideHeightFrontM = Rng.Range(.01, .4);
            AIn.RideHeightRearM = Rng.Range(.01, .4);
            AIn.Dt = Dt;
            const auto AOut = TourBrakeAero::Step(Aero, AeroSpec, AIn);
            if (!FMath::IsFinite(AOut.DragN) || !FMath::IsFinite(AOut.DownforceN) ||
                AOut.DragN < 0. || AOut.DownforceN < 0. || AOut.Deploy < 0. || AOut.Deploy > 1.)
                ++FiniteFailures;

            TourBrakeSurface::FStepInput SIn;
            SIn.SpeedMps = Speed;
            SIn.Dt = Dt;
            SIn.Wetness = Rng.Range(0., 1.);
            SIn.GradientDeg = Rng.Range(-20., 20.);
            SIn.CrossSlopeDeg = Rng.Range(-10., 10.);
            for (int32 I = 0; I < 4; ++I)
            {
                SIn.LoadN[I] = Rng.Range(0., 10000.);
                SIn.SlipRatio[I] = Rng.Range(-.8, .3);
                SIn.Surface[I] = int32(Rng.Next() % TourBrakeSurface::SurfaceCount);
                SIn.Kerb[I] = Rng.Range(0., 1.);
            }
            const auto SOut = TourBrakeSurface::Step(Surf, SIn);
            for (int32 I = 0; I < 4; ++I)
                if (!FMath::IsFinite(SOut.MuScale[I]) || SOut.MuScale[I] <= 0. || SOut.MuScale[I] > 2.)
                    ++FiniteFailures;
            if (!FMath::IsFinite(SOut.GradeAccelMps2))
                ++FiniteFailures;

            const auto Dec = TourBrakePlanner::DecelAtSpeed(Env, Speed, Rng.Range(-.2, 1.2),
                Rng.Range(.3, 1.2), SIn.GradientDeg);
            if (!FMath::IsFinite(Dec.DecelMps2) || !FMath::IsFinite(Dec.DownforceN))
                ++FiniteFailures;

            TourBrakeModes::UpdateHud(Hud, Out, Env, Speed, AOut.Deploy, ROut.BlendScale, Dt);
            TourBrakeModes::UpdateAudioCues(Cue, Hud, Out, Speed, Dt);
            const double AutoPedal = TourBrakeModes::AutoBrakePedal(Auto, Env, Speed,
                Rng.Range(5., 40.), Rng.Range(0., 400.), Dt);
            if (!FMath::IsFinite(AutoPedal) || AutoPedal < 0. || AutoPedal > 1. ||
                !FMath::IsFinite(Cue.SquealLevel) || Cue.SquealLevel < 0. || Cue.SquealLevel > 1. ||
                !FMath::IsFinite(Hud.StopDistanceToZeroM))
                ++FiniteFailures;
        }
        Print(FString::Printf(TEXT("fuzz iterations=1500 finite_failures=%d"), FiniteFailures));
        TestEqual(TEXT("Randomized fuzz produces only finite, bounded braking outputs"), FiniteFailures, 0);
    }

    // 2. Extreme inputs are clamped safely.
    {
        const double NF = std::numeric_limits<double>::quiet_NaN();
        const double Inf = std::numeric_limits<double>::infinity();
        for (double Bad : {NF, Inf, -Inf, 1.e12, -1.e12})
        {
            const FThermalContext Ctx{Bad, Bad, Bad};
            const auto Hyd = EvaluateCorner(GT3, true, Bad, Bad, Bad, Ctx);
            TestTrue(TEXT("Extreme hardware inputs stay finite"),
                FMath::IsFinite(Hyd.TorqueAtPressureNm) && Hyd.TorqueAtPressureNm >= 0.);
            const auto Grip = TourBrakeGrip::GripAtLoad(Bad, Bad, Bad, Bad);
            TestTrue(TEXT("Extreme grip inputs stay finite"), FMath::IsFinite(Grip) && Grip >= 0.);
            const auto Dec = TourBrakePlanner::DecelAtSpeed(Env, Bad, Bad, Bad, Bad);
            TestTrue(TEXT("Extreme planner inputs stay finite"), FMath::IsFinite(Dec.DecelMps2));
            const auto AeroOut = TourBrakeAero::StaticEvaluate(AeroSpec, Bad, TourBrakeAero::FAeroBrakeInput{});
            TestTrue(TEXT("Extreme aero inputs stay finite"),
                FMath::IsFinite(AeroOut.DragN) && FMath::IsFinite(AeroOut.DownforceN));
        }
    }

    // 3. Rate consistency for thermal, aero, controller and regen.
    {
        TourBrakeThermal::FState T30, T240;
        TourBrakeThermal::ResetState(T30, FrontTuning);
        TourBrakeThermal::ResetState(T240, FrontTuning);
        TourBrakeAero::FAeroBrakeState A30, A240;
        TourBrakeAero::ResetState(A30);
        TourBrakeAero::ResetState(A240);
        for (int32 K = 0; K < 30; ++K)
            TourBrakeThermal::StepCorner(T30, GT3.Front, GT3.Fluid, FrontTuning,
                TourBrakeThermal::FInput{300000., 50., 1.1, 1. / 30.});
        for (int32 K = 0; K < 240; ++K)
            TourBrakeThermal::StepCorner(T240, GT3.Front, GT3.Fluid, FrontTuning,
                TourBrakeThermal::FInput{300000., 50., 1.1, 1. / 240.});
        TourBrakeAero::FAeroBrakeInput In;
        In.SpeedMps = 70.;
        In.BrakePedal = 1.;
        for (int32 K = 0; K < 30; ++K) { In.Dt = 1. / 30.; TourBrakeAero::Step(A30, AeroSpec, In); }
        for (int32 K = 0; K < 240; ++K) { In.Dt = 1. / 240.; TourBrakeAero::Step(A240, AeroSpec, In); }
        Print(FString::Printf(TEXT("rates: thermal bulk %.2f/%.2f pad %.2f/%.2f | aero deploy %.4f/%.4f"),
            T30.DiscBulkC, T240.DiscBulkC, T30.PadC, T240.PadC, A30.Deploy, A240.Deploy));
        TestTrue(TEXT("Thermal state agrees between 30 and 240 Hz"),
            FMath::Abs(T30.DiscBulkC - T240.DiscBulkC) < .05 && FMath::Abs(T30.PadC - T240.PadC) < .05);
        TestTrue(TEXT("Aero deploy agrees between 30 and 240 Hz"), FMath::Abs(A30.Deploy - A240.Deploy) < .01);

        // Controller without slip feedback (open capacity) should agree on pedal/effective torque.
        TourBrakeController::FControllerState C30, C240;
        TourBrakeController::ResetState(C30, Cfg);
        TourBrakeController::ResetState(C240, Cfg);
        TourBrakeController::FControllerInput CIn;
        CIn.Pedal = 1.;
        CIn.SpeedMps = 40.;
        for (int32 I = 0; I < 4; ++I)
        {
            CIn.TireCapacityN[I] = 50000.;
            CIn.TireLoadN[I] = 6000.;
            CIn.WheelSpeedMps[I] = 40.;
        }
        TourBrakeController::FControllerOutput O30, O240;
        for (int32 K = 0; K < 30; ++K) { CIn.Dt = 1. / 30.; O30 = TourBrakeController::Step(C30, Cfg, CIn); }
        for (int32 K = 0; K < 240; ++K) { CIn.Dt = 1. / 240.; O240 = TourBrakeController::Step(C240, Cfg, CIn); }
        Print(FString::Printf(TEXT("controller rates: pedal %.4f/%.4f torque %.1f/%.1f"),
            O30.EffectivePedal, O240.EffectivePedal, O30.Wheel[0].TotalTorqueNm, O240.Wheel[0].TotalTorqueNm));
        TestTrue(TEXT("Pedal ramp agrees between 30 and 240 Hz"),
            FMath::Abs(O30.EffectivePedal - O240.EffectivePedal) < .01);
        TestTrue(TEXT("Brake torque agrees between 30 and 240 Hz within 3 percent"),
            FMath::Abs(O30.Wheel[0].TotalTorqueNm - O240.Wheel[0].TotalTorqueNm) /
            FMath::Max(1., O30.Wheel[0].TotalTorqueNm) < .03);

        TourBrakeDrivetrain::FRegenState R30, R240;
        TourBrakeDrivetrain::ResetState(R30, RegenSpec);
        TourBrakeDrivetrain::ResetState(R240, RegenSpec);
        const double Brake[4] = {4000., 4000., 3000., 3000.};
        const double Cap[4] = {10000., 10000., 6000., 6000.};
        TourBrakeDrivetrain::FRegenOutput RO30, RO240;
        for (int32 K = 0; K < 30; ++K) RO30 = TourBrakeDrivetrain::Step(R30, RegenSpec, 40., .9, Brake, Cap, 1. / 30.);
        for (int32 K = 0; K < 240; ++K) RO240 = TourBrakeDrivetrain::Step(R240, RegenSpec, 40., .9, Brake, Cap, 1. / 240.);
        TestTrue(TEXT("Regen energy agrees across frame rates within 2 percent"),
            FMath::Abs(RO30.RegenEnergyJ - RO240.RegenEnergyJ) / FMath::Max(1., RO30.RegenEnergyJ) < .02);
    }

    // 4. State reset determinism.
    {
        TourBrakeController::FControllerState A, B;
        TourBrakeController::ResetState(A, Cfg, 55.);
        TourBrakeController::ResetState(B, Cfg, 55.);
        TourBrakeController::FControllerInput In;
        In.Pedal = .8;
        In.SpeedMps = 60.;
        In.Dt = 1. / 120.;
        for (int32 I = 0; I < 4; ++I)
        {
            In.TireCapacityN[I] = 12000.;
            In.TireLoadN[I] = 7000.;
            In.WheelSpeedMps[I] = 60.;
            In.SlipRatio[I] = -.08;
        }
        TourBrakeController::FControllerOutput OA, OB;
        for (int32 K = 0; K < 60; ++K)
        {
            OA = TourBrakeController::Step(A, Cfg, In);
            OB = TourBrakeController::Step(B, Cfg, In);
        }
        const double ValuesA[] = {OA.TotalBrakeTorqueNm, OA.Wheel[0].DiscBulkC, OA.Wheel[0].PadC};
        const double ValuesB[] = {OB.TotalBrakeTorqueNm, OB.Wheel[0].DiscBulkC, OB.Wheel[0].PadC};
        TestEqual(TEXT("Reset controller state is deterministic"),
            TourPhysics::HashDoubles(ValuesA, 3), TourPhysics::HashDoubles(ValuesB, 3));
        TestTrue(TEXT("Custom initial temperature is applied to thermal nodes"),
            FMath::Abs(A.Thermal[0].DiscBulkC - 55.) < 1. || A.Thermal[0].DiscBulkC > 55. - 1e-9);
    }

    // 5. CPU cost budgets for the braking stack.
    {
        const int32 N = 4000;
        double Sink = 0.;
        const double StartHW = FPlatformTime::Seconds();
        for (int32 K = 0; K < N; ++K)
        {
            const auto H = EvaluateCorner(GT3, (K & 1) == 0, .8, .67, 1., FThermalContext{200., 300., 80.});
            Sink += H.TorqueAtPressureNm;
        }
        const double HwUs = (FPlatformTime::Seconds() - StartHW) * 1.e6 / N;

        TourBrakeThermal::FState Ther;
        TourBrakeThermal::ResetState(Ther, FrontTuning);
        const double StartTh = FPlatformTime::Seconds();
        for (int32 K = 0; K < N; ++K)
        {
            TourBrakeThermal::StepCorner(Ther, GT3.Front, GT3.Fluid, FrontTuning,
                TourBrakeThermal::FInput{200000., 50., 1., 1. / 960.});
            Sink += Ther.DiscBulkC;
        }
        const double ThUs = (FPlatformTime::Seconds() - StartTh) * 1.e6 / N;

        TourBrakeController::FControllerState Ctrl;
        TourBrakeController::ResetState(Ctrl, Cfg);
        TourBrakeController::FControllerInput In;
        In.Pedal = .8;
        In.SpeedMps = 50.;
        In.Dt = 1. / 960.;
        for (int32 I = 0; I < 4; ++I)
        {
            In.TireCapacityN[I] = 12000.;
            In.TireLoadN[I] = 7000.;
            In.WheelSpeedMps[I] = 50.;
            In.SlipRatio[I] = -.09;
            In.AvailableRegenTorqueNm[I] = 500.;
        }
        const double StartCt = FPlatformTime::Seconds();
        for (int32 K = 0; K < N / 4; ++K)
        {
            const auto O = TourBrakeController::Step(Ctrl, Cfg, In);
            Sink += O.TotalBrakeTorqueNm;
        }
        const double CtUs = (FPlatformTime::Seconds() - StartCt) * 1.e6 / (N / 4);

        TourBrakeAero::FAeroBrakeState Aero;
        TourBrakeAero::ResetState(Aero);
        TourBrakeAero::FAeroBrakeInput AIn;
        AIn.SpeedMps = 70.;
        AIn.BrakePedal = 1.;
        AIn.Dt = 1. / 960.;
        const double StartAe = FPlatformTime::Seconds();
        for (int32 K = 0; K < N; ++K)
        {
            const auto O = TourBrakeAero::Step(Aero, AeroSpec, AIn);
            Sink += O.DownforceN;
        }
        const double AeUs = (FPlatformTime::Seconds() - StartAe) * 1.e6 / N;

        TourBrakeDrivetrain::FRegenState Regen;
        TourBrakeDrivetrain::ResetState(Regen, RegenSpec);
        const double Brake[4] = {4000., 4000., 3000., 3000.};
        const double Cap[4] = {10000., 10000., 6000., 6000.};
        const double StartDr = FPlatformTime::Seconds();
        for (int32 K = 0; K < N / 4; ++K)
        {
            const auto O = TourBrakeDrivetrain::Step(Regen, RegenSpec, 40., .9, Brake, Cap, 1. / 120.);
            Sink += O.TotalRegenN;
        }
        const double DrUs = (FPlatformTime::Seconds() - StartDr) * 1.e6 / (N / 4);

        const double StartPl = FPlatformTime::Seconds();
        for (int32 K = 0; K < N; ++K)
        {
            const auto D = TourBrakePlanner::DecelAtSpeed(Env, 80., 1., 1., 0.);
            Sink += D.DecelMps2;
        }
        const double PlUs = (FPlatformTime::Seconds() - StartPl) * 1.e6 / N;
        Print(FString::Printf(TEXT("perf us: hardware=%.3f thermal=%.3f controller4w=%.3f aero=%.3f drivetrain4w=%.3f planner=%.3f sink=%.0f"),
            HwUs, ThUs, CtUs, AeUs, DrUs, PlUs, Sink));
        TestTrue(TEXT("Hardware corner step under 3 us"), HwUs < 3.);
        TestTrue(TEXT("Thermal corner step under 8 us"), ThUs < 8.);
        TestTrue(TEXT("Controller four-wheel step under 15 us"), CtUs < 15.);
        TestTrue(TEXT("Aero step under 4 us"), AeUs < 4.);
        TestTrue(TEXT("Drivetrain four-wheel step under 4 us"), DrUs < 4.);
        TestTrue(TEXT("Planner decel step under 3 us"), PlUs < 3.);
        TestTrue(TEXT("All performance numbers are finite"), FMath::IsFinite(Sink));
    }
    return true;
}
#endif
