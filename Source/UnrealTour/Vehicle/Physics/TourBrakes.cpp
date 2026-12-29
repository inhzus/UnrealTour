#include "TourBrakes.h"

namespace TourBrakes
{
namespace
{
inline double FiniteOr(double Value, double Fallback)
{
    return FMath::IsFinite(Value) ? Value : Fallback;
}

inline double Clamp01(double Value)
{
    return FMath::Clamp(Value, 0., 1.);
}

double AdvancePressure(double Current, double Target, double Dt, double AttackTau, double ReleaseTau)
{
    const bool bRising = Target >= Current;
    const double Tau = bRising ? AttackTau : ReleaseTau;
    if (!(Tau > 0.) || !FMath::IsFinite(Tau))
        return Target;
    const double Alpha = 1. - FMath::Exp(-Dt / Tau);
    return Current + (Target - Current) * Alpha;
}
}

FBrakeSpec FBrakeSpec::ProductionCompat()
{
    FBrakeSpec S;
    S.MaxTorqueFrontNm = Constants::MaxTorqueFrontNm;
    S.MaxTorqueRearNm = Constants::MaxTorqueRearNm;
    // With MaxTorqueFront/Bias = total axle capacity, this bias yields exactly
    // 4,500 Nm front and 2,500 Nm rear per wheel at full pedal.
    S.FrontBias = Constants::MaxTorqueFrontNm / Constants::CompatTotalAxleTorqueNm;
    S.PedalExponent = 1.;
    S.PressureAttackTau = 0.;
    S.PressureReleaseTau = 0.;
    S.bEnableAbs = false;
    S.FadeStartC = Constants::CompatNoFadeStartC;
    S.FadeEndC = Constants::CompatNoFadeEndC;
    S.MinFade = 1.;
    S.HandbrakeTorqueRearNm = 0.;
    S.MaxEscDeltaNm = 0.;
    return S;
}

double PedalTorqueCurve(double Pedal, const FBrakeSpec& Spec)
{
    const double P = Clamp01(FiniteOr(Pedal, 0.));
    if (P <= 0.) return 0.;
    if (P >= 1.) return 1.;
    const double Exp = FMath::Clamp(Spec.PedalExponent, Constants::MinPedalExp, Constants::MaxPedalExp);
    return FMath::Clamp(FMath::Pow(P, Exp), 0., 1.);
}

double FadeFactor(double DiscTempC, const FBrakeSpec& Spec)
{
    if (!FMath::IsFinite(DiscTempC)) return 1.;
    const double Start = Spec.FadeStartC;
    const double End = FMath::Max(Spec.FadeEndC, Start + Constants::MinFadeSpanC);
    if (DiscTempC <= Start) return 1.;
    if (DiscTempC >= End) return FMath::Clamp(Spec.MinFade, 0., 1.);
    const double T = (DiscTempC - Start) / (End - Start);
    return FMath::Clamp(FMath::Lerp(1., Spec.MinFade, T), 0., 1.);
}

double CoolingWPerK(double SpeedMps, const FBrakeSpec& Spec)
{
    const double Speed = FMath::Abs(FiniteOr(SpeedMps, 0.));
    return FMath::Max(0., Spec.CoolBaseWPerK + Spec.CoolSpeedWPerKPerMps * Speed);
}

double RegenSpeedFactor(double SpeedMps, const FBrakeSpec& Spec)
{
    const double Speed = FiniteOr(SpeedMps, 0.);
    if (!(Speed > 0.)) return 0.;
    const double End = FMath::Max(Spec.RegenMinSpeedMps, Constants::MinRegenEndMps);
    return FMath::Clamp(FMath::SmoothStep(0., End, Speed), 0., 1.);
}

void ResetState(FBrakeState& State, const FBrakeSpec& Spec)
{
    const double Temp = FMath::Clamp(Spec.InitialDiscC, Spec.MinDiscC, Spec.MaxDiscC);
    State = FBrakeState{};
    State.PressureFront = 0.;
    State.PressureRear = 0.;
    for (int32 I = 0; I < 4; ++I)
    {
        State.DiscTempC[I] = Temp;
        State.Fade[I] = FadeFactor(Temp, Spec);
        State.AbsScale[I] = 1.;
        State.bAbsActive[I] = false;
        State.AbsDirection[I] = 0.;
        State.AbsCycles[I] = 0;
        State.BrakePowerW[I] = 0.;
    }
    State.RegenEnergyJ = 0.;
    State.bInitialized = true;
}

FBrakeOutput Step(FBrakeState& State, const FBrakeSpec& Spec, const FBrakeInput& In, double Dt)
{
    FBrakeOutput Out;
    if (!FMath::IsFinite(Dt) || !(Dt > 0.)) return Out;
    if (!State.bInitialized) ResetState(State, Spec);

    const double Radius = FMath::Clamp(
        (In.RadiusM > 0. ? In.RadiusM : Spec.RadiusM) > 0. ? (In.RadiusM > 0. ? In.RadiusM : Spec.RadiusM) : Constants::DefaultRadiusM,
        Constants::MinRadiusM, Constants::MaxRadiusM);
    const double Pedal = Clamp01(FiniteOr(In.Pedal, 0.));
    const double Handbrake = Clamp01(FiniteOr(In.Handbrake, 0.));
    const double Speed = FiniteOr(In.SpeedMps, 0.);

    // Pedal curve (pad bite) and axle bias.
    const double PedalEff = PedalTorqueCurve(Pedal, Spec);
    const double FrontMax = FMath::Max(0., Spec.MaxTorqueFrontNm);
    const double RearMax = FMath::Max(0., Spec.MaxTorqueRearNm);
    const double Bias = FMath::Clamp(Spec.FrontBias, Constants::MinFrontBias, Constants::MaxFrontBias);
    const double RearRatio = FrontMax * (1. - Bias) / FMath::Max(Bias * RearMax, Constants::SmallDenomEps);
    const double TargetFront = PedalEff;
    const double TargetRear = Clamp01(PedalEff * RearRatio);

    State.PressureFront = AdvancePressure(State.PressureFront, TargetFront, Dt,
        Spec.PressureAttackTau, Spec.PressureReleaseTau);
    State.PressureRear = AdvancePressure(State.PressureRear, TargetRear, Dt,
        Spec.PressureAttackTau, Spec.PressureReleaseTau);

    double FadeUsed[4] = {1., 1., 1., 1.};
    double BaseTorque[4] = {};
    for (int32 I = 0; I < 4; ++I)
    {
        if (!FMath::IsFinite(State.DiscTempC[I]))
            State.DiscTempC[I] = FMath::Clamp(Spec.InitialDiscC, Spec.MinDiscC, Spec.MaxDiscC);
        FadeUsed[I] = FadeFactor(State.DiscTempC[I], Spec);
        State.Fade[I] = FadeUsed[I];
        const double Pressure = I < 2 ? State.PressureFront : State.PressureRear;
        const double MaxTorque = I < 2 ? FrontMax : RearMax;
        BaseTorque[I] = FMath::Max(0., Pressure * MaxTorque * FadeUsed[I]);
    }

    double FrictionService[4] = {};
    double AppliedEsc[4] = {};
    double HandbrakeTorque[4] = {};
    double RegenTorque[4] = {};
    double WheelSpeed[4] = {};
    double RegenPower = 0.;
    const double RegenFactor = RegenSpeedFactor(Speed, Spec);

    for (int32 I = 0; I < 4; ++I)
    {
        // ABS: feed-forward tire capacity plus proportional slip feedback when
        // capacity is available; otherwise exponential release / linear apply.
        const double SlipBrake = FMath::Clamp(-FiniteOr(In.WheelSlipRatio[I], 0.), 0., 2.);
        const bool bAbsWanted = Spec.bEnableAbs && In.bAbsEnabled[I] && Pedal > Constants::ActiveGateEps && Speed > Spec.AbsMinSpeedMps;
        bool bActive = false;
        if (bAbsWanted)
        {
            const double OldScale = FMath::Clamp(FiniteOr(State.AbsScale[I], 1.), Spec.AbsMinScale, 1.);
            const double CapN = FMath::Max(0., FiniteOr(In.TireLongitudinalCapacityN[I], 0.));
            double NewScale = OldScale;
            if (CapN > 0. && BaseTorque[I] > Constants::ActiveGateEps)
            {
                const double FeedForwardTorque = FMath::Max(0., Spec.AbsFeedForwardFraction) * CapN * Radius;
                const double FfScale = FMath::Clamp(FeedForwardTorque / BaseTorque[I], Spec.AbsMinScale, 1.);
                const double Error = SlipBrake - Spec.AbsTargetSlip;
                const double Feedback = FMath::Clamp(1. - Spec.AbsFeedbackGain * Error, Constants::AbsFeedbackMin, Constants::AbsFeedbackMax);
                NewScale = FMath::Clamp(FfScale * Feedback, Spec.AbsMinScale, 1.);
            }
            else
            {
                if (SlipBrake > Spec.AbsSlipHigh)
                    NewScale = FMath::Max(Spec.AbsMinScale, OldScale * FMath::Exp(-FMath::Max(0., Spec.AbsReleaseRatePerSec) * Dt));
                else if (SlipBrake < Spec.AbsSlipLow)
                    NewScale = FMath::Min(1., OldScale + FMath::Max(0., Spec.AbsApplyRatePerSec) * Dt);
            }
            const double Delta = NewScale - OldScale;
            const double Dir = Delta < -Constants::ActiveGateEps ? -1. : (Delta > Constants::ActiveGateEps ? 1. : 0.);
            if (Dir != 0.)
            {
                if (State.AbsDirection[I] != 0. && Dir != State.AbsDirection[I])
                    State.AbsCycles[I] += 1;
                State.AbsDirection[I] = Dir;
            }
            State.AbsScale[I] = NewScale;
            bActive = (SlipBrake > Spec.AbsSlipLow) || (NewScale < Constants::AbsActiveScaleCeil);
        }
        else
        {
            // ABS off or low-speed release: full torque is available.
            State.AbsScale[I] = 1.;
            State.AbsDirection[I] = 0.;
            bActive = false;
        }
        State.bAbsActive[I] = bActive;

        // Regen displaces service friction; friction fills any shortfall.
        const double ServiceRequest = BaseTorque[I] * State.AbsScale[I];
        const double CapN = FMath::Max(0., FiniteOr(In.TireLongitudinalCapacityN[I], 0.));
        const double CapTorque = CapN > 0. ? CapN * Radius : -1.;
        const double RegenPotential = FMath::Max(0., FiniteOr(In.AvailableRegenTorqueNm[I], 0.)) * RegenFactor;
        double TotalAllowed = ServiceRequest;
        // When regen is active, cap the combined friction+regen torque by the
        // transmitted tire capacity. With no regen, friction is left uncapped so
        // ABS-off lockup remains possible.
        if (CapTorque >= 0. && RegenPotential > 0.)
            TotalAllowed = FMath::Min(TotalAllowed, CapTorque);
        const double Regen = FMath::Clamp(FMath::Min(RegenPotential, TotalAllowed), 0., FMath::Max(0., TotalAllowed));
        const double FrictionServiceTorque = RegenPotential > 0.
            ? FMath::Max(0., TotalAllowed - Regen)
            : FMath::Max(0., ServiceRequest);
        RegenTorque[I] = Regen;

        // ESC brake delta is bounded and can only modulate friction torque.
        const double EscRequest = FMath::Clamp(FiniteOr(In.EscTorqueDeltaNm[I], 0.),
            -FMath::Max(0., Spec.MaxEscDeltaNm), FMath::Max(0., Spec.MaxEscDeltaNm));
        const double FrictionWithEsc = FMath::Max(0., FrictionServiceTorque + EscRequest);
        AppliedEsc[I] = FrictionWithEsc - FrictionServiceTorque;
        FrictionService[I] = FrictionWithEsc;

        // Rear-only handbrake bypasses ABS.
        if (I >= 2)
            HandbrakeTorque[I] = FMath::Max(0., Handbrake * FMath::Max(0., Spec.HandbrakeTorqueRearNm) * FadeUsed[I]);

        WheelSpeed[I] = FMath::IsFinite(In.WheelSpeedMps[I]) && In.WheelSpeedMps[I] >= 0.
            ? In.WheelSpeedMps[I] : Speed;
        const double TotalFrictionTorque = FrictionService[I] + HandbrakeTorque[I];
        const double PowerW = FMath::Abs(TotalFrictionTorque) * FMath::Abs(WheelSpeed[I]) / Radius;
        const double RegenW = RegenTorque[I] * FMath::Max(0., WheelSpeed[I]) / Radius;

        Out.FrictionTorqueNm[I] = FrictionService[I];
        Out.EscTorqueNm[I] = AppliedEsc[I];
        Out.HandbrakeNm[I] = HandbrakeTorque[I];
        Out.TorqueNm[I] = TotalFrictionTorque;
        Out.RegenTorqueNm[I] = RegenTorque[I];
        Out.AbsScale[I] = State.AbsScale[I];
        Out.bAbsActive[I] = State.bAbsActive[I];
        Out.BrakePowerW[I] = PowerW;

        // Exact exponential disc thermal update with speed-dependent cooling.
        const double Cap = FMath::Max(Spec.DiscHeatCapacityJPerK, Constants::MinDiscHeatCapJPerK);
        const double Cool = CoolingWPerK(Speed, Spec);
        const double Heat = PowerW * FMath::Max(0., Spec.DiscHeatFraction);
        double Temp = State.DiscTempC[I];
        if (Cool > Constants::SmallDenomEps)
        {
            const double Equilibrium = Spec.AmbientC + Heat / Cool;
            Temp = Equilibrium + (Temp - Equilibrium) * FMath::Exp(-Cool * Dt / Cap);
        }
        else
        {
            Temp += Heat * Dt / Cap;
        }
        State.DiscTempC[I] = FMath::Clamp(FiniteOr(Temp, Spec.AmbientC), Spec.MinDiscC, Spec.MaxDiscC);
        State.Fade[I] = FadeFactor(State.DiscTempC[I], Spec);
        State.BrakePowerW[I] = PowerW;
        RegenPower += RegenW;
        Out.DiscTempC[I] = State.DiscTempC[I];
        Out.Fade[I] = State.Fade[I];
        Out.TotalTorqueNm += TotalFrictionTorque;
        Out.TotalRegenNm += RegenTorque[I];
    }

    State.RegenEnergyJ += RegenPower * Dt;
    Out.RegenPowerW = RegenPower;
    Out.RegenEnergyJ = State.RegenEnergyJ;
    Out.PressureFront = State.PressureFront;
    Out.PressureRear = State.PressureRear;
    return Out;
}

FBrakeOutput Step(FBrakeState& State, const FBrakeSpec& Spec, double Pedal, double Handbrake,
    double SpeedMps, const double WheelSlip[4], double Dt)
{
    FBrakeInput In;
    In.Pedal = Pedal;
    In.Handbrake = Handbrake;
    In.SpeedMps = SpeedMps;
    if (WheelSlip)
    {
        for (int32 I = 0; I < 4; ++I)
            In.WheelSlipRatio[I] = WheelSlip[I];
    }
    return Step(State, Spec, In, Dt);
}
}
