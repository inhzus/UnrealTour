#include "TourBrakeController.h"
#include "TourBrakeDrivetrain.h"
#include "TourBrakeModes.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeControllerTest, "UnrealTour.Drive.BrakeController",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeControllerTest::RunTest(const FString&)
{
    using namespace TourBrakeController;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKECTRL %s"), *Text);
    };
    const FControllerConfig Cfg = FControllerConfig::GT3Race();
    const double Dt = 1. / 120.;

    // 1. Pedal map, keyboard ramp, analog curve and brake assist.
    {
        TestTrue(TEXT("Pedal map is zero in the deadzone"), MapPedal(.02, Cfg.Pedal) == 0.);
        TestTrue(TEXT("Pedal map is monotonic and reaches 1"),
            MapPedal(.5, Cfg.Pedal) > .3 && MapPedal(.5, Cfg.Pedal) < .7 &&
            MapPedal(1., Cfg.Pedal) == 1.);
        FControllerState State;
        ResetState(State, Cfg);
        FControllerInput In;
        In.SpeedMps = 30.;
        In.Dt = Dt;
        In.bThresholdMode = true;
        double TimeTo90 = -1.;
        double Prev = 0.;
        bool bMono = true;
        for (int32 K = 0; K < 120; ++K)
        {
            In.Pedal = 1.;
            const auto Out = Step(State, Cfg, In);
            if (Out.EffectivePedal + 1e-9 < Prev) bMono = false;
            Prev = Out.EffectivePedal;
            if (TimeTo90 < 0. && Out.EffectivePedal >= .9) TimeTo90 = (K + 1) * Dt;
        }
        const auto Full = Step(State, Cfg, In);
        Print(FString::Printf(TEXT("keyboard 0->90%% in %.3f s, assist=%d"), TimeTo90, int32(Full.bBrakeAssistActive)));
        TestTrue(TEXT("Keyboard brake ramps progressively"), TimeTo90 >= .08 && TimeTo90 <= .16 && bMono);
        TestTrue(TEXT("Full press reaches full pedal"), Full.EffectivePedal > .999);
        TestTrue(TEXT("Brake assist recognises an emergency press"), Full.bBrakeAssistActive);
        TestTrue(TEXT("Digital input is detected"), Full.bDigitalInput);
        // Release is faster than attack.
        double TimeTo10 = -1.;
        for (int32 K = 0; K < 60; ++K)
        {
            In.Pedal = 0.;
            const auto Out = Step(State, Cfg, In);
            if (TimeTo10 < 0. && Out.EffectivePedal <= .1) TimeTo10 = (K + 1) * Dt;
        }
        TestTrue(TEXT("Release is fast"), TimeTo10 > 0. && TimeTo10 < TimeTo90);
        // Analog curve.
        TestTrue(TEXT("Gamepad curve applies deadzone and exponent"),
            TourBrakeModes::GamepadBrakeCurve(0., .05, 1.35) == 0. &&
            TourBrakeModes::GamepadBrakeCurve(1., .05, 1.35) == 1. &&
            TourBrakeModes::GamepadBrakeCurve(.5, .05, 1.35) > .35 &&
            TourBrakeModes::GamepadBrakeCurve(.5, .05, 1.35) < .5);
    }

    // 2. ABS slip control: cycling, duty, capacity bound, no lockup.
    {
        FControllerState State;
        ResetState(State, Cfg);
        FControllerInput In;
        In.SpeedMps = 70.;
        In.Dt = 1. / 240.;
        In.Pedal = 1.;
        for (int32 I = 0; I < 4; ++I)
        {
            In.TireCapacityN[I] = I < 2 ? 12000. : 6500.;
            In.TireLoadN[I] = I < 2 ? 8800. : 4000.;
            In.WheelSpeedMps[I] = 70.;
            In.SlipRatio[I] = -.10;
        }
        double MaxTotal = 0., MaxScale = 0.;
        bool bAnyLock = false;
        FControllerOutput Out;
        double SlipSim = .03;
        double ScaleSim = 1.;
        for (int32 K = 0; K < 240 * 2; ++K)
        {
            // Closed-loop slip response: more pressure raises slip with a
            // relaxation lag, so the ABS must cycle around the target.
            SlipSim += (.02 + .16 * ScaleSim - SlipSim) * .18;
            for (int32 I = 0; I < 4; ++I) In.SlipRatio[I] = -SlipSim;
            Out = Step(State, Cfg, In);
            ScaleSim = Out.Wheel[0].AbsScale;
            MaxTotal = FMath::Max(MaxTotal, Out.Wheel[0].TotalTorqueNm);
            MaxScale = FMath::Max(MaxScale, Out.Wheel[0].AbsScale);
            bAnyLock = bAnyLock || Out.bAnyLocked;
        }
        Print(FString::Printf(TEXT("ABS front scale=%.3f cycles=%d duty=%.3f pressure=%.1f bar torque=%.0f Nm max=%.0f"),
            Out.Wheel[0].AbsScale, Out.Wheel[0].AbsCycles, Out.Wheel[0].AbsDuty,
            Out.Wheel[0].PressureBar, Out.Wheel[0].TotalTorqueNm, MaxTotal));
        TestTrue(TEXT("ABS is active and cycling"), Out.Wheel[0].bAbsActive && Out.Wheel[0].AbsCycles >= 3);
        TestTrue(TEXT("ABS duty is populated in a physical range"), Out.Wheel[0].AbsDuty > .1 && Out.Wheel[0].AbsDuty <= 1.);
        TestTrue(TEXT("ABS torque stays inside tire capacity"),
            MaxTotal <= In.TireCapacityN[0] * .35 + 1.);
        TestTrue(TEXT("ABS pressure is modulated below line pressure"), Out.Wheel[0].PressureBar < 150.);
        TestFalse(TEXT("ABS prevents lockup"), bAnyLock);
        TestTrue(TEXT("ABS target slip adapts to speed"),
            TargetSlipForWheel(Cfg.Abs, 90., 0.) < TargetSlipForWheel(Cfg.Abs, 10., 0.) &&
            TargetSlipForWheel(Cfg.Abs, 50., .8) < TargetSlipForWheel(Cfg.Abs, 50., 0.));
        // No ABS needed when capacity exceeds hardware torque.
        FControllerState Open;
        ResetState(Open, Cfg);
        FControllerInput OpenIn = In;
        for (int32 I = 0; I < 4; ++I) { OpenIn.TireCapacityN[I] = 50000.; OpenIn.SlipRatio[I] = 0.; }
        for (int32 K = 0; K < 240; ++K) Out = Step(Open, Cfg, OpenIn);
        Print(FString::Printf(TEXT("open capacity scale=%.3f torque=%.0f Nm active=%d"),
            Out.Wheel[0].AbsScale, Out.Wheel[0].TotalTorqueNm, int32(Out.Wheel[0].bAbsActive)));
        TestTrue(TEXT("ABS releases when tires have spare capacity"),
            Out.Wheel[0].AbsScale > .99 && !Out.Wheel[0].bAbsActive &&
            Out.Wheel[0].TotalTorqueNm > 4000.);
    }

    // 3. ABS-off / threshold mode lockup detection.
    {
        FControllerState State;
        ResetState(State, Cfg);
        FControllerInput In;
        In.SpeedMps = 40.;
        In.Pedal = 1.;
        In.Dt = 1. / 120.;
        In.bThresholdMode = true;
        for (int32 I = 0; I < 4; ++I)
        {
            In.TireCapacityN[I] = 5000.;
            In.WheelSpeedMps[I] = 40.;
            In.SlipRatio[I] = -.55;
        }
        FControllerOutput Out;
        for (int32 K = 0; K < 120; ++K) Out = Step(State, Cfg, In);
        Print(FString::Printf(TEXT("threshold mode scale=%.2f locked=%d torque=%.0f"),
            Out.Wheel[0].AbsScale, int32(Out.Wheel[0].bLocked), Out.Wheel[0].TotalTorqueNm));
        TestTrue(TEXT("Threshold mode bypasses ABS and detects lockup"),
            Out.Wheel[0].AbsScale == 1. && Out.Wheel[0].bLocked && !Out.Wheel[0].bAbsActive);
        FControllerState Off;
        ResetState(Off, Cfg);
        for (int32 K = 0; K < 120; ++K) Out = Step(Off, Cfg, In);
        TestTrue(TEXT("ABS-off via per-wheel enable locks"), Out.Wheel[0].bLocked ||
            Out.Wheel[1].bLocked || Out.Wheel[2].bLocked || Out.Wheel[3].bLocked);
    }

    // 4. EBD balance and split-mu targets.
    {
        FControllerState State;
        ResetState(State, Cfg);
        FControllerInput In;
        In.SpeedMps = 50.;
        In.Pedal = .35;
        In.Dt = Dt;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 50.;
            In.SlipRatio[I] = -.03;
        }
        In.TireLoadN[0] = In.TireLoadN[1] = 9000.;
        In.TireLoadN[2] = In.TireLoadN[3] = 4000.;
        In.TireCapacityN[0] = In.TireCapacityN[1] = 13000.;
        In.TireCapacityN[2] = In.TireCapacityN[3] = 6000.;
        FControllerOutput Out;
        for (int32 K = 0; K < 120; ++K) Out = Step(State, Cfg, In);
        const double FrontBiased = Out.EbdFrontShare;
        Print(FString::Printf(TEXT("EBD front share loaded=%.4f"), FrontBiased));
        TestTrue(TEXT("EBD moves bias toward the loaded front axle"),
            FMath::Abs(FrontBiased - (26000. / 38000.)) < .03);
        In.TireLoadN[0] = In.TireLoadN[1] = 4000.;
        In.TireLoadN[2] = In.TireLoadN[3] = 8000.;
        In.TireCapacityN[0] = In.TireCapacityN[1] = 6000.;
        In.TireCapacityN[2] = In.TireCapacityN[3] = 12000.;
        for (int32 K = 0; K < 240; ++K) Out = Step(State, Cfg, In);
        Print(FString::Printf(TEXT("EBD front share rear-loaded=%.4f"), Out.EbdFrontShare));
        TestTrue(TEXT("EBD reduces front share under rearward load"),
            Out.EbdFrontShare < FrontBiased - .05 && Out.EbdFrontShare >= Cfg.Ebd.MinFrontShare - 1e-9);
        // Split-mu per-wheel target slip differences.
        FControllerState Split;
        ResetState(Split, Cfg);
        FControllerInput SIn = In;
        SIn.Pedal = 1.;
        for (int32 I = 0; I < 4; ++I)
        {
            SIn.TireCapacityN[I] = 6000.;
            SIn.TireLoadN[I] = 4000.;
            SIn.SlipRatio[I] = -.10;
            SIn.SurfaceMuScale[I] = (I % 2 == 0) ? 1.0 : .55;
        }
        for (int32 K = 0; K < 120; ++K) Out = Step(Split, Cfg, SIn);
        TestTrue(TEXT("Split-mu wheels get different ABS slip targets"),
            FMath::Abs(Out.Wheel[0].AbsTargetSlip - Out.Wheel[1].AbsTargetSlip) > .002);
    }

    // 5. Regen blend, handbrake, ESC delta bounds.
    {
        FControllerState State;
        ResetState(State, Cfg);
        FControllerInput In;
        In.SpeedMps = 40.;
        In.Pedal = .8;
        In.Dt = Dt;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 40.;
            In.SlipRatio[I] = -.04;
            In.TireCapacityN[I] = 15000.;
            In.TireLoadN[I] = 6000.;
            In.AvailableRegenTorqueNm[I] = 1200.;
        }
        In.Handbrake = 0.;
        In.EscTorqueDeltaNm[0] = 100000.;
        FControllerOutput Out;
        for (int32 K = 0; K < 120; ++K) Out = Step(State, Cfg, In);
        Print(FString::Printf(TEXT("regen blend=%.3f regen=%.1f friction=%.1f esc=%.1f total=%.1f handbrake=%.1f"),
            Out.RegenBlendScale, Out.Wheel[0].RegenTorqueNm, Out.Wheel[0].FrictionTorqueNm,
            Out.Wheel[0].EscTorqueNm, Out.Wheel[0].TotalTorqueNm, Out.Wheel[0].HandbrakeNm));
        TestTrue(TEXT("Regen is blended up to available torque"),
            Out.Wheel[0].RegenTorqueNm > 1000. && Out.Wheel[0].RegenTorqueNm <= 1201. &&
            Out.Wheel[0].FrictionTorqueNm > 0.);
        TestTrue(TEXT("Regen blend is near one at speed"), Out.RegenBlendScale > .95);
        TestTrue(TEXT("ESC torque delta is bounded by MaxEscDeltaNm"),
            FMath::Abs(Out.Wheel[0].EscTorqueNm) <= Cfg.MaxEscDeltaNm + 1e-6);
        TestTrue(TEXT("Friction + regen equals total without handbrake"),
            FMath::Abs(Out.Wheel[0].FrictionTorqueNm + Out.Wheel[0].RegenTorqueNm -
                Out.Wheel[0].TotalTorqueNm) < 1e-6);
        // Low-speed handoff reduces regen.
        FControllerState Low;
        ResetState(Low, Cfg);
        FControllerInput LIn = In;
        LIn.SpeedMps = 1.0;
        LIn.EscTorqueDeltaNm[0] = 0.;
        for (int32 I = 0; I < 4; ++I) { LIn.WheelSpeedMps[I] = 1.0; LIn.AvailableRegenTorqueNm[I] = 500.; }
        for (int32 K = 0; K < 120; ++K) Out = Step(Low, Cfg, LIn);
        Print(FString::Printf(TEXT("low speed handoff=%.3f regen=%.1f"), Out.RegenBlendScale, Out.Wheel[0].RegenTorqueNm));
        TestTrue(TEXT("Low-speed handoff cuts regen"), Out.RegenBlendScale < .25 && Out.Wheel[0].RegenTorqueNm < 150.);
        // Handbrake applies rear only.
        FControllerState Hb;
        ResetState(Hb, Cfg);
        FControllerInput HIn = In;
        HIn.Pedal = 0.;
        HIn.Handbrake = 1.;
        HIn.EscTorqueDeltaNm[0] = 0.;
        for (int32 I = 0; I < 4; ++I) HIn.AvailableRegenTorqueNm[I] = 0.;
        for (int32 K = 0; K < 10; ++K) Out = Step(Hb, Cfg, HIn);
        TestTrue(TEXT("Handbrake acts on rear wheels only"),
            Out.Wheel[0].HandbrakeNm == 0. && Out.Wheel[2].HandbrakeNm > 1000.);
    }

    // 6. Thermal coupling and robustness.
    {
        FControllerState State;
        ResetState(State, Cfg);
        FControllerInput In;
        In.SpeedMps = 55.;
        In.Pedal = 1.;
        In.Dt = Dt;
        for (int32 I = 0; I < 4; ++I)
        {
            In.WheelSpeedMps[I] = 55.;
            In.SlipRatio[I] = -.10;
            In.TireCapacityN[I] = 16000.;
            In.TireLoadN[I] = 8000.;
        }
        FControllerOutput Out;
        for (int32 K = 0; K < 120 * 3; ++K) Out = Step(State, Cfg, In);
        Print(FString::Printf(TEXT("thermal: surf=%.1f bulk=%.1f pad=%.1f cal=%.1f fluid=%.1f fade=%.3f"),
            Out.Wheel[0].DiscSurfaceC, Out.Wheel[0].DiscBulkC, Out.Wheel[0].PadC,
            Out.Wheel[0].CaliperC, Out.Wheel[0].FluidC, Out.Wheel[0].CombinedFade));
        TestTrue(TEXT("Controller heats disc surface, bulk, pad, caliper and fluid"),
            Out.Wheel[0].DiscSurfaceC > 100. && Out.Wheel[0].DiscBulkC > 50. &&
            Out.Wheel[0].PadC > 50. && Out.Wheel[0].CaliperC > 40. && Out.Wheel[0].FluidC >= 40.);
        const double NF = std::numeric_limits<double>::quiet_NaN();
        FControllerInput Bad;
        Bad.Pedal = NF;
        Bad.SpeedMps = NF;
        Bad.Dt = Dt;
        for (int32 I = 0; I < 4; ++I)
        {
            Bad.TireCapacityN[I] = NF;
            Bad.TireLoadN[I] = NF;
            Bad.WheelSpeedMps[I] = NF;
            Bad.SlipRatio[I] = NF;
            Bad.AvailableRegenTorqueNm[I] = NF;
            Bad.EscTorqueDeltaNm[I] = NF;
        }
        const auto BadOut = Step(State, Cfg, Bad);
        TestTrue(TEXT("Non-finite controller inputs stay finite"),
            FMath::IsFinite(BadOut.EffectivePedal) && BadOut.EffectivePedal >= 0. &&
            FMath::IsFinite(BadOut.Wheel[0].TotalTorqueNm));
        const auto Zero = Step(State, Cfg, FControllerInput{});
        TestTrue(TEXT("Zero dt returns a safe zero output"), Zero.TotalBrakeTorqueNm == 0.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakeDrivetrainTest, "UnrealTour.Drive.BrakeDrivetrain",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBrakeDrivetrainTest::RunTest(const FString&)
{
    using namespace TourBrakeDrivetrain;
    const auto Print = [](const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR BRAKEDRIVE %s"), *Text);
    };
    const FRegenSpec Spec = FRegenSpec::Production();

    // 1. Motor map and limits.
    {
        const double Rpm30 = MotorRpm(30., 7.5, .35);
        const double Rpm100 = MotorRpm(100., 9.5, .35);
        Print(FString::Printf(TEXT("rpm 30mps front=%.1f 100mps rear=%.1f"), Rpm30, Rpm100));
        TestTrue(TEXT("Motor rpm scales with speed and ratio"),
            FMath::Abs(Rpm30 - 30. * 7.5 * 30. / (UE_DOUBLE_PI * .35)) < 1e-6 &&
            Rpm100 > Rpm30);
        const double Stall = MotorTorqueNm(0., 500., 288000., 21000.);
        const double Base = MotorTorqueNm(8000., 500., 288000., 21000.);
        const double High = MotorTorqueNm(15000., 500., 288000., 21000.);
        TestTrue(TEXT("Motor torque respects stall, base speed and taper"),
            FMath::Abs(Stall - 500.) < 1. && Base < 500. && Base > 200. && High < Base);
        TestTrue(TEXT("Non-finite motor inputs stay finite"),
            FMath::IsFinite(MotorTorqueNm(std::numeric_limits<double>::quiet_NaN(), 500., 288000., 21000.)));
    }

    // 2. Regen availability: speed, SOC taper, thermal derate, handoff.
    {
        const double Mid = AvailableRegenForceN(2, 50., 1. / 120., .90, 35., Spec);
        const double NearFull = AvailableRegenForceN(2, 50., 1. / 120., .995, 35., Spec);
        const double Full = AvailableRegenForceN(2, 50., 1. / 120., 1.0, 35., Spec);
        const double Hot = AvailableRegenForceN(2, 50., 1. / 120., .90, 58., Spec);
        const double HighSpeed = AvailableRegenForceN(2, 80., 1. / 120., .90, 35., Spec);
        Print(FString::Printf(TEXT("regen avail rear: mid=%.1f nearFull=%.1f full=%.1f hot=%.1f 80mps=%.1f"),
            Mid, NearFull, Full, Hot, HighSpeed));
        TestTrue(TEXT("Regen available is positive at mid SOC"), Mid > 1000.);
        TestTrue(TEXT("SOC charge taper reduces regen near full"), NearFull < Mid * .3 && Full == 0.);
        TestTrue(TEXT("Battery thermal derate reduces regen"), Hot < Mid && Hot >= Mid * Spec.MinThermalDerate);
        TestTrue(TEXT("Regen limit shrinks with speed"), HighSpeed < Mid);
        TestTrue(TEXT("Handoff factor rises with speed"),
            HandoffFactor(0., Spec) == 0. && HandoffFactor(10., Spec) == 1. &&
            HandoffFactor(.7, Spec) > 0. && HandoffFactor(.7, Spec) < 1.);
        TestTrue(TEXT("Thermal derate is monotonic"),
            BatteryThermalDerate(35., Spec) == 1. && BatteryThermalDerate(50., Spec) < 1. &&
            BatteryThermalDerate(65., Spec) == Spec.MinThermalDerate);
    }

    // 3. Blend and conservation with brake force and tire capacity.
    {
        FRegenState State;
        ResetState(State, Spec);
        const double Brake[4] = {4000., 4000., 3000., 3000.};
        const double Cap[4] = {10000., 10000., 6000., 6000.};
        FRegenOutput Out;
        double EnergySum = 0.;
        for (int32 K = 0; K < 120; ++K)
        {
            Out = Step(State, Spec, 40., .90, Brake, Cap, 1. / 120.);
            EnergySum += Out.RegenPowerW * (1. / 120.);
        }
        Print(FString::Printf(TEXT("blend: regen=[%.1f %.1f %.1f %.1f] friction=[%.1f %.1f %.1f %.1f] power=%.0f W energy=%.0f J"),
            Out.RegenForceN[0], Out.RegenForceN[1], Out.RegenForceN[2], Out.RegenForceN[3],
            Out.FrictionFillN[0], Out.FrictionFillN[1], Out.FrictionFillN[2], Out.FrictionFillN[3],
            Out.RegenPowerW, Out.RegenEnergyJ));
        TestTrue(TEXT("Regen never exceeds transmitted brake force or tire capacity"),
            Out.RegenForceN[0] <= Brake[0] + 1e-6 && Out.RegenForceN[1] <= Brake[1] + 1e-6 &&
            Out.RegenForceN[2] <= Brake[2] + 1e-6 && Out.RegenForceN[3] <= Brake[3] + 1e-6 &&
            Out.RegenForceN[0] <= Cap[0] + 1e-6);
        TestTrue(TEXT("Regen is positive with transmission available"), Out.TotalRegenN > 1000.);
        TestTrue(TEXT("Friction fills the remainder"), FMath::Abs(Out.FrictionFillN[0] - (Brake[0] - Out.RegenForceN[0])) < 1e-6);
        TestTrue(TEXT("Energy accounting matches power integral"),
            FMath::Abs(Out.RegenEnergyJ - EnergySum) < 1.);
        TestTrue(TEXT("Battery temperature rises with regen"), State.BatteryTempC > 35.);
        // Low speed handoff.
        FRegenState Low;
        ResetState(Low, Spec);
        FRegenOutput LOut;
        for (int32 K = 0; K < 120; ++K) LOut = Step(Low, Spec, .05, .90, Brake, Cap, 1. / 120.);
        Print(FString::Printf(TEXT("low speed regen=%.1f handoff=%.4f"), LOut.TotalRegenN, LOut.Handoff));
        TestTrue(TEXT("Low speed handoff reduces regen force"), LOut.TotalRegenN < 100. && LOut.Handoff < .05);
        FRegenState Mid;
        ResetState(Mid, Spec);
        FRegenOutput MidOut;
        for (int32 K = 0; K < 120; ++K) MidOut = Step(Mid, Spec, .7, .90, Brake, Cap, 1. / 120.);
        TestTrue(TEXT("Mid handoff is about half at half of the handoff speed"),
            MidOut.Handoff > .4 && MidOut.Handoff < .6 && MidOut.TotalRegenN < Out.TotalRegenN * .7);
        // Zero and non-finite inputs are safe.
        FRegenState Safe;
        ResetState(Safe, Spec);
        const double NF = std::numeric_limits<double>::quiet_NaN();
        const double BadBrake[4] = {NF, NF, NF, NF};
        const double BadCap[4] = {NF, NF, NF, NF};
        const auto Bad = Step(Safe, Spec, NF, NF, BadBrake, BadCap, 1. / 120.);
        TestTrue(TEXT("Non-finite drivetrain inputs stay finite"),
            FMath::IsFinite(Bad.TotalRegenN) && FMath::IsFinite(Bad.RegenEnergyJ));
        const auto Zero = Step(Safe, Spec, 30., .9, Brake, Cap, 0.);
        TestTrue(TEXT("Zero dt returns zero regen"), Zero.TotalRegenN == 0.);
    }

    // 4. Optional engine braking path.
    {
        FRegenSpec Engine = Spec;
        Engine.EngineBrakeNm = 250.;
        TestTrue(TEXT("Engine brake is disabled by default"), EngineBrakeForceN(50., Spec) == 0.);
        const double EbLow = EngineBrakeForceN(2., Engine);
        const double EbHigh = EngineBrakeForceN(50., Engine);
        TestTrue(TEXT("Engine brake builds above its minimum speed"), EbLow == 0. && EbHigh > 1000.);
    }
    return true;
}
#endif
