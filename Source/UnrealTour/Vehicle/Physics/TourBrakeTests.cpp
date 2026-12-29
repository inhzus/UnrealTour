#include "TourBrakes.h"
#include "TourContact.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
void PrintBrake(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR BRAKE %s %s"), Group, *Text);
}

double Sum(const double* Values, int32 Count)
{
    double Total = 0.;
    for (int32 I = 0; I < Count; ++I) Total += Values[I];
    return Total;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBrakingSystemTest, "UnrealTour.Drive.Braking",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourBrakingSystemTest::RunTest(const FString&)
{
    using namespace TourBrakes;

    // 1. Production compatibility caps: exact 4,500 / 2,500 Nm per wheel and
    // linear pedal response.
    {
        const FBrakeSpec Compat = FBrakeSpec::ProductionCompat();
        for (double Pedal : {0., .1, .25, .5, .75, .9, 1.})
        {
            FBrakeState State;
            ResetState(State, Compat);
            FBrakeInput In;
            In.Pedal = Pedal;
            In.SpeedMps = 30.;
            const FBrakeOutput Out = Step(State, Compat, In, 1. / 120.);
            const double Front = Pedal * 4500.;
            const double Rear = Pedal * 2500.;
            TestTrue(TEXT("Compat front torque matches production cap"),
                FMath::Abs(Out.TorqueNm[0] - Front) < 1.e-6 && FMath::Abs(Out.TorqueNm[1] - Front) < 1.e-6);
            TestTrue(TEXT("Compat rear torque matches production cap"),
                FMath::Abs(Out.TorqueNm[2] - Rear) < 1.e-6 && FMath::Abs(Out.TorqueNm[3] - Rear) < 1.e-6);
            TestTrue(TEXT("Compat torque is pure friction with no regen"),
                FMath::Abs(Out.FrictionTorqueNm[0] - Front) < 1.e-6 && Out.RegenTorqueNm[0] == 0. && !Out.bAbsActive[0]);
        }
        // Plan-compatible convenience overload produces the same caps.
        FBrakeState State;
        ResetState(State, Compat);
        const double Slip[4] = {0., 0., 0., 0.};
        const FBrakeOutput Out = Step(State, Compat, 1., 0., 30., Slip, 1. / 120.);
        TestTrue(TEXT("Convenience Step overload matches caps"),
            FMath::Abs(Out.TorqueNm[0] - 4500.) < 1.e-6 && FMath::Abs(Out.TorqueNm[2] - 2500.) < 1.e-6);
    }

    // 2. Pedal torque curve, pad bite and bias/balance.
    {
        const FBrakeSpec Spec;
        TestTrue(TEXT("Pedal curve endpoints"), PedalTorqueCurve(0., Spec) == 0. && PedalTorqueCurve(1., Spec) == 1.);
        TestTrue(TEXT("Pad bite gives more initial torque than linear"), PedalTorqueCurve(.25, Spec) > .25 && PedalTorqueCurve(.5, Spec) > .5);
        double Previous = 0.;
        bool bMono = true;
        FBrakeState State;
        ResetState(State, Spec);
        for (int32 K = 0; K <= 100; ++K)
        {
            const double Pedal = K * .01;
            FBrakeInput In;
            In.Pedal = Pedal;
            In.SpeedMps = 20.;
            const FBrakeOutput Out = Step(State, Spec, In, 1. / 120.);
            if (Out.TorqueNm[0] + 1.e-9 < Previous) bMono = false;
            Previous = Out.TorqueNm[0];
            if (K == 0) TestTrue(TEXT("Zero pedal gives zero torque"), Out.TorqueNm[0] == 0.);
        }
        TestTrue(TEXT("Brake torque increases monotonically with pedal"), bMono);

        FBrakeSpec Spec62 = FBrakeSpec{};
        FBrakeSpec Spec70 = FBrakeSpec{};
        Spec62.PedalExponent = 1.;
        Spec70.PedalExponent = 1.;
        Spec70.FrontBias = .70;
        FBrakeState S62, S70;
        ResetState(S62, Spec62);
        ResetState(S70, Spec70);
        FBrakeInput In;
        In.Pedal = .5;
        In.SpeedMps = 20.;
        const FBrakeOutput O62 = Step(S62, Spec62, In, 1. / 120.);
        const FBrakeOutput O70 = Step(S70, Spec70, In, 1. / 120.);
        const double Share62 = O62.TorqueNm[0] / (O62.TorqueNm[0] + O62.TorqueNm[2]);
        const double Share70 = O70.TorqueNm[0] / (O70.TorqueNm[0] + O70.TorqueNm[2]);
        PrintBrake(TEXT("bias"), FString::Printf(TEXT("bias=0.62 front_share=%.4f rear_Nm=%.1f bias=0.70 front_share=%.4f rear_Nm=%.1f"),
            Share62, O62.TorqueNm[2], Share70, O70.TorqueNm[2]));
        TestTrue(TEXT("Front bias changes front axle share"), FMath::Abs(Share62 - .62) < .01 && FMath::Abs(Share70 - .70) < .01);
        TestTrue(TEXT("Higher front bias lowers rear torque"), O70.TorqueNm[2] < O62.TorqueNm[2]);
        TestTrue(TEXT("Front torque unchanged by rear bias while under cap"), FMath::Abs(O62.TorqueNm[0] - O70.TorqueNm[0]) < 1.e-6);
        // Per-wheel caps still clamp at full pedal.
        FBrakeState Full;
        ResetState(Full, Spec);
        FBrakeInput FullIn;
        FullIn.Pedal = 1.;
        FullIn.SpeedMps = 20.;
        const FBrakeOutput OFull = Step(Full, Spec, FullIn, 1. / 120.);
        TestTrue(TEXT("Full pedal saturates at per-wheel caps"),
            FMath::Abs(OFull.TorqueNm[0] - 4500.) < 1.e-6 && FMath::Abs(OFull.TorqueNm[2] - 2500.) < 1.e-6);
    }

    // 3. Pad bite pressure attack / release lag and rate independence.
    {
        FBrakeSpec Spec;
        Spec.PressureAttackTau = 0.;
        Spec.PressureReleaseTau = .08;
        const double Target = PedalTorqueCurve(.5, Spec);
        FBrakeState State;
        ResetState(State, Spec);
        FBrakeInput In;
        In.Pedal = .5;
        In.SpeedMps = 20.;
        const FBrakeOutput Applied = Step(State, Spec, In, 1. / 120.);
        TestTrue(TEXT("Instant attack reaches target pressure"), FMath::Abs(Applied.PressureFront - Target) < 1.e-9);
        In.Pedal = 0.;
        const FBrakeOutput Release1 = Step(State, Spec, In, 1. / 120.);
        const double Expected = Target * FMath::Exp(-(1. / 120.) / .08);
        TestTrue(TEXT("Release follows exact exponential decay"),
            FMath::Abs(Release1.PressureFront - Expected) < 1.e-9 && Release1.PressureFront < Target);
        double FinalPressure[4] = {};
        int32 Index = 0;
        for (int32 Hz : {30, 60, 120, 240})
        {
            FBrakeState S;
            ResetState(S, Spec);
            FBrakeInput I;
            I.Pedal = .5;
            I.SpeedMps = 20.;
            Step(S, Spec, I, 1. / Hz);
            I.Pedal = 0.;
            const int32 Steps = FMath::RoundToInt32(.2 * Hz);
            for (int32 K = 0; K < Steps; ++K)
                Step(S, Spec, I, 1. / Hz);
            FinalPressure[Index++] = S.PressureFront;
        }
        const double ExpectedSparse = Target * FMath::Exp(-.2 / .08);
        bool bRate = true;
        for (double P : FinalPressure)
            if (FMath::Abs(P - ExpectedSparse) > 1.e-9) bRate = false;
        TestTrue(TEXT("Pressure release is identical across 30-240 Hz"), bRate);

        FBrakeSpec Slow;
        Slow.PedalExponent = 1.;
        Slow.PressureAttackTau = .05;
        Slow.PressureReleaseTau = .08;
        FBrakeState SA;
        ResetState(SA, Slow);
        FBrakeInput IA;
        IA.Pedal = 1.;
        IA.SpeedMps = 20.;
        Step(SA, Slow, IA, .05);
        PrintBrake(TEXT("lag"), FString::Printf(TEXT("attack_tau=0.05 pressure_after_tau=%.5f"), SA.PressureFront));
        TestTrue(TEXT("Attack lag reaches 63.2 percent after one time constant"), FMath::Abs(SA.PressureFront - (1. - FMath::Exp(-1.))) < .01);
    }

    // 4. Fade curve, thermal rate independence and recovery.
    {
        FBrakeSpec Spec;
        TestTrue(TEXT("Fade inactive below threshold"), FadeFactor(40., Spec) == 1. && FadeFactor(Spec.FadeStartC, Spec) == 1.);
        const double FadeMid1 = Spec.FadeStartC + .3 * (Spec.FadeEndC - Spec.FadeStartC);
        const double FadeMid2 = Spec.FadeStartC + .7 * (Spec.FadeEndC - Spec.FadeStartC);
        TestTrue(TEXT("Fade falls monotonically through the window"),
            FadeFactor(FadeMid2, Spec) < FadeFactor(FadeMid1, Spec) && FadeFactor(FadeMid1, Spec) < 1.);
        TestTrue(TEXT("Fade floors at MinFade"), FMath::Abs(FadeFactor(Spec.FadeEndC, Spec) - Spec.MinFade) < 1.e-9
            && FMath::Abs(FadeFactor(Spec.FadeEndC + 250., Spec) - Spec.MinFade) < 1.e-9);
        TestTrue(TEXT("Cooling power rises with speed"), CoolingWPerK(0., Spec) < CoolingWPerK(30., Spec)
            && CoolingWPerK(30., Spec) < CoolingWPerK(90., Spec));

        FBrakeSpec RateSpec;
        RateSpec.FadeStartC = 1.e9;
        RateSpec.FadeEndC = 2.e9;
        RateSpec.PedalExponent = 1.;
        double Temps[4] = {};
        int32 Index = 0;
        for (int32 Hz : {30, 60, 120, 240})
        {
            FBrakeState S;
            ResetState(S, RateSpec);
            FBrakeInput I;
            I.Pedal = 1.;
            I.SpeedMps = 20.;
            const int32 Steps = FMath::RoundToInt32(1. * Hz);
            for (int32 K = 0; K < Steps; ++K)
                TourBrakes::Step(S, RateSpec, I, 1. / Hz);
            Temps[Index++] = S.DiscTempC[0];
        }
        double MinT = 1.e9, MaxT = -1.e9;
        for (double T : Temps) { MinT = FMath::Min(MinT, T); MaxT = FMath::Max(MaxT, T); }
        PrintBrake(TEXT("thermal"), FString::Printf(TEXT("1s_brake_disc_C min=%.4f max=%.4f spread=%.6f"), MinT, MaxT, (MaxT - MinT) / MinT));
        TestTrue(TEXT("Disc thermal integration is rate independent"), (MaxT - MinT) / MinT < 1.e-6);
        TestTrue(TEXT("Braking heats the disc"), Temps[0] > RateSpec.InitialDiscC + 10.);
    }

    // 5. ABS slip-based modulation (feed-forward and fallback paths), lock and
    // low-speed release.
    {
        FBrakeSpec Spec;
        FBrakeState S;
        ResetState(S, Spec);
        FBrakeInput In;
        In.Pedal = 1.;
        In.SpeedMps = 20.;
        In.WheelSlipRatio[0] = In.WheelSlipRatio[1] = In.WheelSlipRatio[2] = In.WheelSlipRatio[3] = -.12;
        In.TireLongitudinalCapacityN[0] = In.TireLongitudinalCapacityN[1] = In.TireLongitudinalCapacityN[2] = In.TireLongitudinalCapacityN[3] = 4000.;
        In.RadiusM = .35;
        const FBrakeOutput Mod = Step(S, Spec, In, 1. / 240.);
        PrintBrake(TEXT("abs"), FString::Printf(TEXT("feedforward scale=%.4f active=%d torque_Nm=%.1f"), Mod.AbsScale[0], Mod.bAbsActive[0] ? 1 : 0, Mod.TorqueNm[0]));
        TestTrue(TEXT("ABS feed-forward limits torque to tire capacity"), Mod.AbsScale[0] < .6 && Mod.bAbsActive[0]);
        TestTrue(TEXT("ABS torque stays near tire capacity"), Mod.TorqueNm[0] <= 4000. * .35 * 1.6);
        // Large capacity means no intervention at low slip.
        In.TireLongitudinalCapacityN[0] = In.TireLongitudinalCapacityN[1] = In.TireLongitudinalCapacityN[2] = In.TireLongitudinalCapacityN[3] = 100000.;
        In.WheelSlipRatio[0] = In.WheelSlipRatio[1] = In.WheelSlipRatio[2] = In.WheelSlipRatio[3] = -.05;
        FBrakeState SFree;
        ResetState(SFree, Spec);
        const FBrakeOutput Full = Step(SFree, Spec, In, 1. / 240.);
        TestTrue(TEXT("ABS leaves full torque when slip and demand are below capacity"), Full.AbsScale[0] == 1. && Full.TorqueNm[0] == 4500. && !Full.bAbsActive[0]);

        // Fallback pure slip feedback path (no tire capacity supplied).
        FBrakeSpec Fallback = Spec;
        Fallback.bEnableAbs = true;
        FBrakeState SF;
        ResetState(SF, Fallback);
        FBrakeInput IF;
        IF.Pedal = 1.;
        IF.SpeedMps = 25.;
        IF.WheelSlipRatio[0] = IF.WheelSlipRatio[1] = IF.WheelSlipRatio[2] = IF.WheelSlipRatio[3] = -.25;
        FBrakeOutput FOut;
        for (int32 K = 0; K < 4; ++K)
            FOut = Step(SF, Fallback, IF, 1. / 240.);
        TestTrue(TEXT("Fallback ABS releases pressure on excessive slip"), FOut.AbsScale[0] < .4 && FOut.bAbsActive[0]);
        IF.WheelSlipRatio[0] = IF.WheelSlipRatio[1] = IF.WheelSlipRatio[2] = IF.WheelSlipRatio[3] = 0.;
        const double BeforeApply = SF.AbsScale[0];
        FOut = Step(SF, Fallback, IF, 1. / 240.);
        TestTrue(TEXT("Fallback ABS re-applies pressure when slip recovers"), FOut.AbsScale[0] > BeforeApply);
        // Low-speed release.
        IF.WheelSlipRatio[0] = -.8;
        IF.SpeedMps = 1.;
        FOut = Step(SF, Fallback, IF, 1. / 240.);
        TestTrue(TEXT("ABS releases at low speed"), FOut.AbsScale[0] == 1. && !FOut.bAbsActive[0]);
        // Disabled ABS never intervenes.
        FBrakeState SOff;
        ResetState(SOff, Spec);
        FBrakeInput IOff;
        IOff.Pedal = 1.;
        IOff.SpeedMps = 25.;
        IOff.bAbsEnabled[0] = IOff.bAbsEnabled[1] = IOff.bAbsEnabled[2] = IOff.bAbsEnabled[3] = false;
        IOff.WheelSlipRatio[0] = IOff.WheelSlipRatio[1] = IOff.WheelSlipRatio[2] = IOff.WheelSlipRatio[3] = -1.;
        IOff.TireLongitudinalCapacityN[0] = IOff.TireLongitudinalCapacityN[1] = IOff.TireLongitudinalCapacityN[2] = IOff.TireLongitudinalCapacityN[3] = 4000.;
        const FBrakeOutput OffOut = Step(SOff, Spec, IOff, 1. / 240.);
        TestTrue(TEXT("ABS off allows full lock-up torque"), OffOut.AbsScale[0] == 1. && OffOut.TorqueNm[0] == 4500. && !OffOut.bAbsActive[0]);
    }

    // 6. Handbrake, ESC delta bounds and regen blending.
    {
        const FBrakeSpec Spec;
        // Handbrake: rear only.
        FBrakeState SH;
        ResetState(SH, Spec);
        FBrakeInput IH;
        IH.Pedal = 0.;
        IH.Handbrake = 1.;
        IH.SpeedMps = 15.;
        const FBrakeOutput OH = Step(SH, Spec, IH, 1. / 120.);
        TestTrue(TEXT("Handbrake applies rear-only torque"),
            OH.HandbrakeNm[0] == 0. && OH.HandbrakeNm[1] == 0. && OH.HandbrakeNm[2] > 4000. && OH.HandbrakeNm[3] > 4000.);
        TestTrue(TEXT("Handbrake torque is included in total rear torque"),
            FMath::Abs(OH.TorqueNm[2] - OH.HandbrakeNm[2]) < 1.e-6 && OH.TorqueNm[0] == 0.);
        TestTrue(TEXT("Handbrake is not reported as service friction"),
            OH.FrictionTorqueNm[2] == 0. && OH.FrictionTorqueNm[3] == 0.);

        // ESC deltas are bounded per wheel and do not make torque negative.
        FBrakeState SE;
        ResetState(SE, Spec);
        FBrakeInput IE;
        IE.Pedal = .5;
        IE.SpeedMps = 20.;
        IE.EscTorqueDeltaNm[0] = 5000.;
        IE.EscTorqueDeltaNm[1] = -5000.;
        IE.EscTorqueDeltaNm[2] = 1500.;
        IE.EscTorqueDeltaNm[3] = -100.;
        const FBrakeOutput OE = Step(SE, Spec, IE, 1. / 120.);
        TestTrue(TEXT("ESC deltas respect MaxEscDeltaNm"),
            FMath::Abs(OE.EscTorqueNm[0] - 2000.) < 1.e-6 && FMath::Abs(OE.EscTorqueNm[1] - (-2000.)) < 1.e-6
            && FMath::Abs(OE.EscTorqueNm[2] - 1500.) < 1.e-6 && FMath::Abs(OE.EscTorqueNm[3] - (-100.)) < 1.e-6);
        TestTrue(TEXT("ESC brake output stays non-negative"),
            OE.TorqueNm[0] > 0. && OE.TorqueNm[1] >= 0. && OE.TorqueNm[2] > 0. && OE.TorqueNm[3] >= 0.);

        // Regen: displacement, tire-capacity limit, low-speed blend, energy.
        FBrakeSpec RS = Spec;
        RS.bEnableAbs = false;
        FBrakeState SR;
        ResetState(SR, RS);
        FBrakeInput IR;
        IR.Pedal = 1.;
        IR.SpeedMps = 20.;
        IR.RadiusM = .35;
        for (int32 I = 0; I < 4; ++I)
        {
            IR.TireLongitudinalCapacityN[I] = 4000.; // 1,400 Nm per wheel
            IR.AvailableRegenTorqueNm[I] = 500.;
        }
        const FBrakeOutput OR = Step(SR, RS, IR, 1. / 120.);
        const double CapTorque = 4000. * .35;
        bool bRegenOk = true;
        for (int32 I = 0; I < 4; ++I)
        {
            if (FMath::Abs(OR.RegenTorqueNm[I] - 500.) > 1.e-6) bRegenOk = false;
            if (OR.RegenTorqueNm[I] + OR.FrictionTorqueNm[I] > CapTorque + 1.e-6) bRegenOk = false;
            if (OR.FrictionTorqueNm[I] <= 0.) bRegenOk = false;
        }
        TestTrue(TEXT("Regen blends within tire capacity and friction fills the shortfall"), bRegenOk);
        PrintBrake(TEXT("regen"), FString::Printf(TEXT("cap_Nm=%.1f regen_Nm=%.1f friction_Nm=%.1f power_kW=%.2f"), CapTorque, OR.RegenTorqueNm[0], OR.FrictionTorqueNm[0], OR.RegenPowerW * .001));

        // Regen larger than capacity: total stays capped, friction drops to zero.
        FBrakeInput IR2 = IR;
        for (int32 I = 0; I < 4; ++I) IR2.AvailableRegenTorqueNm[I] = 5000.;
        FBrakeState SR2;
        ResetState(SR2, RS);
        const FBrakeOutput OR2 = Step(SR2, RS, IR2, 1. / 120.);
        TestTrue(TEXT("Large regen is limited to tire capacity"),
            FMath::Abs(OR2.RegenTorqueNm[0] - CapTorque) < 1.e-6 && OR2.FrictionTorqueNm[0] == 0.);

        // Low-speed regen blend matches the 0..1.4 m/s smoothstep, friction fills.
        FBrakeInput IR3 = IR;
        IR3.SpeedMps = .7;
        IR3.WheelSpeedMps[0] = IR3.WheelSpeedMps[1] = IR3.WheelSpeedMps[2] = IR3.WheelSpeedMps[3] = .7;
        IR3.TireLongitudinalCapacityN[0] = IR3.TireLongitudinalCapacityN[1] = IR3.TireLongitudinalCapacityN[2] = IR3.TireLongitudinalCapacityN[3] = 0.;
        FBrakeState SR3;
        ResetState(SR3, RS);
        const FBrakeOutput OR3 = Step(SR3, RS, IR3, 1. / 120.);
        const double Factor = FMath::SmoothStep(0., 1.4, .7);
        TestTrue(TEXT("Low-speed regen blends smoothly to zero"),
            FMath::Abs(OR3.RegenTorqueNm[0] - 500. * Factor) < .1 && OR3.RegenTorqueNm[0] > 100. && OR3.RegenTorqueNm[0] < 400.);
        TestTrue(TEXT("Friction fills the regen shortfall at low speed"),
            FMath::Abs(OR3.RegenTorqueNm[0] + OR3.FrictionTorqueNm[0] - 4500.) < .1);
        IR3.SpeedMps = 0.;
        IR3.WheelSpeedMps[0] = IR3.WheelSpeedMps[1] = IR3.WheelSpeedMps[2] = IR3.WheelSpeedMps[3] = 0.;
        const FBrakeOutput OR0 = Step(SR3, RS, IR3, 1. / 120.);
        TestTrue(TEXT("Regen is zero at rest"), OR0.RegenTorqueNm[0] == 0. && FMath::Abs(OR0.FrictionTorqueNm[0] - 4500.) < .1);

        // Energy accounting over a short interval.
        FBrakeState SR4;
        ResetState(SR4, RS);
        FBrakeInput IR4 = IR;
        IR4.Pedal = .5;
        IR4.SpeedMps = 20.;
        IR4.WheelSpeedMps[0] = IR4.WheelSpeedMps[1] = IR4.WheelSpeedMps[2] = IR4.WheelSpeedMps[3] = 20.;
        double RegenEnergy = 0.;
        FBrakeOutput Last;
        for (int32 K = 0; K < 120; ++K)
        {
            Last = Step(SR4, RS, IR4, 1. / 120.);
            RegenEnergy += Last.RegenPowerW / 120.;
        }
        TestTrue(TEXT("Regen energy accumulates consistently"),
            FMath::Abs(Last.RegenEnergyJ - RegenEnergy) < 1.e-3 + RegenEnergy * 1.e-9 && Last.RegenEnergyJ > 0.);
        TestTrue(TEXT("Regen power matches torque times wheel speed"),
            FMath::Abs(Last.RegenPowerW - 4. * Last.RegenTorqueNm[0] * 20. / .35) < .1);

        // Compatibility with TourUltra's existing regen limits.
        const double PeakRegenW = TourUltra::FSpec::PeakRegenW;
        const double PeakRegenForce = TourUltra::FSpec::PeakRegenG * TourUltra::FSpec::Mass * TourUltra::FSpec::Gravity;
        const double Speed = 20.;
        const double PowerTorquePerWheel = PeakRegenW / (Speed / .35) / 4.;
        const double ForceTorquePerWheel = PeakRegenForce * .35 / 4.;
        const double Avail = FMath::Min(PowerTorquePerWheel, ForceTorquePerWheel);
        FBrakeState SL;
        ResetState(SL, RS);
        FBrakeInput IL = IR;
        for (int32 I = 0; I < 4; ++I) IL.AvailableRegenTorqueNm[I] = Avail;
        const FBrakeOutput OL = Step(SL, RS, IL, 1. / 120.);
        const double RegenPower = Sum(OL.RegenTorqueNm, 4) * Speed / .35;
        const double RegenForce = Sum(OL.RegenTorqueNm, 4) / .35;
        TestTrue(TEXT("Regen respects PeakRegenW and PeakRegenG limits"),
            RegenPower <= PeakRegenW + .1 && RegenForce <= PeakRegenForce + .1 && RegenPower > 1.e5);
        bool bSum = true;
        for (int32 I = 0; I < 4; ++I)
            if (OL.RegenTorqueNm[I] + OL.FrictionTorqueNm[I] > CapTorque + 1.e-6) bSum = false;
        TestTrue(TEXT("Regen plus friction never exceeds tire capacity"), bSum);
    }

    // 7. Repeated 100-0 stops through production TourContact::Solve heat the
    // brakes, fade increases stopping distance, and a long high-speed coast
    // recovers at least 90 % of the fade loss.
    {
        TourUltra::FVehicleState VS;
        VS.ResetCompat();
        VS.bBrakePackage = false;
        VS.bBrakeV2 = true;
        VS.BrakeSpec = TourBrakes::FBrakeSpec();
        TourBrakes::ResetState(VS.BrakeState, VS.BrakeSpec);

        auto MakeBody100 = []()
        {
            TourContact::FBody B;
            B.X = FVector(0., 0., .50);
            B.V = FVector(100. / 3.6, 0., 0.);
            B.W = FVector::ZeroVector;
            B.R = FQuat::Identity;
            const double M = TourUltra::FSpec::Mass;
            B.Moment = FVector(M * (1.96 * 1.96 + .66 * .66) / 12.,
                M * (4.88 * 4.88 + .66 * .66) / 12., M * (4.88 * 4.88 + 1.96 * 1.96) / 12.);
            B.Gravity = -9.81;
            return B;
        };
        auto Flat = [](FVector, double& Beyond) { Beyond = -1.; return 0.; };
        const double Dt = 1. / 120.;

        double Distances[10] = {};
        double TempsAfter[10] = {};
        double FadeAfter[10] = {};
        for (int32 StopIndex = 0; StopIndex < 10; ++StopIndex)
        {
            TourContact::FBody Body = MakeBody100();
            TourUltra::FBattery Pack;
            TourContact::FControls C;
            C.Brake = 1.;
            const double X0 = Body.X.X;
            for (int32 K = 0; K < 120 * 8 && FMath::Abs(Body.V.X) > .05; ++K)
            {
                TourContact::FResult R;
                TourContact::Solve(Body, C, Pack, Dt, 8, Flat,
                    [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                    R, &VS);
                Body.Advance(R.Force, R.Torque, Dt);
            }
            Distances[StopIndex] = Body.X.X - X0;
            TempsAfter[StopIndex] = VS.BrakeState.DiscTempC[0];
            FadeAfter[StopIndex] = VS.BrakeState.Fade[0];
            if (StopIndex + 1 < 10)
            {
                FBrakeInput Coast;
                Coast.Pedal = 0.;
                Coast.SpeedMps = 25.;
                for (int32 I = 0; I < 4; ++I) Coast.WheelSpeedMps[I] = 25.;
                for (int32 K = 0; K < 120 * 5; ++K)
                    TourBrakes::Step(VS.BrakeState, VS.BrakeSpec, Coast, Dt);
            }
        }
        PrintBrake(TEXT("fade"), FString::Printf(TEXT("stops=10 d1=%.3f d10=%.3f increase_pct=%.2f disc1_C=%.1f disc10_C=%.1f fade10=%.3f"),
            Distances[0], Distances[9], 100. * (Distances[9] / FMath::Max(1.e-6, Distances[0]) - 1.),
            TempsAfter[0], TempsAfter[9], FadeAfter[9]));
        TestTrue(TEXT("Repeated stops heat the front discs"), TempsAfter[9] > TempsAfter[0] + 100.);
        TestTrue(TEXT("Last repeated stop fades the brakes"), FadeAfter[9] < .95);
        TestTrue(TEXT("Fade increases 100-0 stopping distance by at least 5 percent"),
            Distances[9] > Distances[0] * 1.05 && Distances[0] > 29. && Distances[0] < 37.);
        // Long high-speed coast recovers at least 90 % of the fade loss.
        const double FadeBeforeCooldown = VS.BrakeState.Fade[0];
        FBrakeInput Cool;
        Cool.Pedal = 0.;
        Cool.SpeedMps = 35.;
        for (int32 I = 0; I < 4; ++I) Cool.WheelSpeedMps[I] = 35.;
        for (int32 K = 0; K < 120 * 180; ++K)
            TourBrakes::Step(VS.BrakeState, VS.BrakeSpec, Cool, 1. / 120.);
        const double LossBefore = 1. - FadeBeforeCooldown;
        const double LossAfter = 1. - VS.BrakeState.Fade[0];
        PrintBrake(TEXT("fade"), FString::Printf(TEXT("cooldown fade_before=%.3f fade_after=%.3f loss_remaining_pct=%.2f disc_C=%.1f"),
            FadeBeforeCooldown, VS.BrakeState.Fade[0], LossBefore > 1.e-6 ? 100. * LossAfter / LossBefore : 0., VS.BrakeState.DiscTempC[0]));
        TestTrue(TEXT("Cooldown recovers at least 90 percent of fade"), LossBefore > .01 && LossAfter <= .10 * LossBefore);
    }
    return true;
}
#endif
