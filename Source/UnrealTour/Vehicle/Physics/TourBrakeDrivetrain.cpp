#include "TourBrakeDrivetrain.h"

namespace TourBrakeDrivetrain
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}
}

FRegenSpec FRegenSpec::Production()
{
    FRegenSpec S;
    S.PeakRegenW = Constants::PeakRegenW;
    S.PeakRegenG = Constants::PeakRegenG;
    S.UsableJ = Constants::UsableJ;
    S.RegenEfficiency = Constants::RegenEfficiency;
    S.MassKg = Constants::MassKg;
    S.RadiusM = Constants::RadiusM;
    S.ChargeTaperSpanSoc = Constants::ChargeTaperSpanSoc;
    S.HandoffStartMps = 0.;
    S.HandoffEndMps = Constants::HandoffEndMps;
    S.FrontMotorPeakW = Constants::FrontMotorPeakW;
    S.RearMotorPeakW = Constants::RearMotorPeakW;
    S.FrontMotorStallNm = Constants::FrontMotorStallNm;
    S.RearMotorStallNm = Constants::RearMotorStallNm;
    S.FrontMotorRatio = Constants::FrontMotorRatio;
    S.RearMotorRatio = Constants::RearMotorRatio;
    S.FrontMotorMaxRpm = Constants::FrontMotorMaxRpm;
    S.RearMotorMaxRpm = Constants::RearMotorMaxRpm;
    S.PowerFalloff = Constants::PowerFalloff;
    return S;
}

double MotorRpm(double TreadMps, double Ratio, double RadiusM)
{
    const double R = FMath::Clamp(FiniteOr(RadiusM, Constants::RadiusM), Constants::MinRadiusM, Constants::MaxRadiusM);
    return FMath::Abs(FiniteOr(TreadMps, 0.)) * FMath::Max(0., FiniteOr(Ratio, 1.)) * Constants::RpmHalfFactor /
        (UE_DOUBLE_PI * R);
}

double MotorTorqueNm(double RpmValue, double StallNm, double PeakW, double MaxRpm,
    double PowerFalloff)
{
    const double Speed = FMath::Abs(FiniteOr(RpmValue, 0.));
    const double Max = FMath::Max(1., FiniteOr(MaxRpm, Constants::FallbackMaxRpm));
    const double Taper = 1. - FMath::SmoothStep(Constants::RedlineTaperStartFrac * Max, Max, Speed);
    const double Omega = Speed * UE_DOUBLE_PI / Constants::RpmHalfFactor;
    const double Stall = FMath::Max(0., FiniteOr(StallNm, Constants::FrontMotorStallNm));
    const double Power = FMath::Max(1., FiniteOr(PeakW, Constants::FallbackPeakW));
    const double AboveBase = FMath::Max(0., Omega * Stall / Power - 1.);
    const double AvailableW = Power / (1. + FMath::Max(0., PowerFalloff) * AboveBase);
    return Taper * FMath::Min(Stall, AvailableW / FMath::Max(1., Omega));
}

double SocTaper(double Soc, const FRegenSpec& Spec)
{
    const double S = FMath::Clamp(FiniteOr(Soc, Constants::DefaultSoc), 0., 1.);
    const double Span = FMath::Max(Constants::MinSocTaperSpan, FiniteOr(Spec.ChargeTaperSpanSoc, Constants::ChargeTaperSpanSoc));
    return FMath::Clamp((1. - S) / Span, 0., 1.);
}

double BatteryThermalDerate(double TempC, const FRegenSpec& Spec)
{
    if (!FMath::IsFinite(TempC)) return 1.;
    const double Start = FMath::Max(0., FiniteOr(Spec.BatteryTempDerateStartC, Constants::BatteryTempDerateStartC));
    const double End = FMath::Max(Start + 1., FiniteOr(Spec.BatteryTempDerateEndC, Constants::BatteryTempDerateEndC));
    if (TempC <= Start) return 1.;
    if (TempC >= End) return FMath::Clamp(FiniteOr(Spec.MinThermalDerate, Constants::MinThermalDerate), Constants::MinThermalClamp, 1.);
    const double X = (TempC - Start) / (End - Start);
    return FMath::Clamp(FMath::Lerp(1., FiniteOr(Spec.MinThermalDerate, Constants::MinThermalDerate), X * X * (Constants::SmoothstepCubicA - 2. * X)), Constants::MinThermalClamp, 1.);
}

double HandoffFactor(double SpeedMps, const FRegenSpec& Spec)
{
    const double Start = FMath::Max(0., FiniteOr(Spec.HandoffStartMps, 0.));
    const double End = FMath::Max(Start + Constants::MinHandoffSpanMps, FiniteOr(Spec.HandoffEndMps, Constants::HandoffEndMps));
    return FMath::Clamp(FMath::SmoothStep(Start, End, FMath::Abs(FiniteOr(SpeedMps, 0.))), 0., 1.);
}

double GroupShare(const FRegenSpec& Spec, bool bFront)
{
    const double F = FMath::Max(0., FiniteOr(Spec.FrontMotorPeakW, Constants::FrontMotorPeakW));
    const double R = FMath::Max(0., FiniteOr(Spec.RearMotorPeakW, Constants::RearMotorPeakW));
    const double Total = FMath::Max(1., F + 2. * R);
    return bFront ? F / Total : R / Total;
}

double EngineBrakeForceN(double SpeedMps, const FRegenSpec& Spec)
{
    const double V = FMath::Abs(FiniteOr(SpeedMps, 0.));
    const double Torque = FMath::Max(0., FiniteOr(Spec.EngineBrakeNm, 0.));
    if (!(Torque > 0.) || V < FMath::Max(0., Spec.EngineBrakeMinSpeedMps)) return 0.;
    return Torque * FMath::Max(Constants::MinEngineBrakeRatio, FiniteOr(Spec.EngineBrakeRatio, Constants::EngineBrakeRatio)) *
        FMath::Clamp(FiniteOr(Spec.EngineBrakeEfficiency, Constants::EngineBrakeEfficiency), Constants::MinEngineBrakeEff, Constants::MaxEngineBrakeEff) /
        FMath::Clamp(FiniteOr(Spec.RadiusM, Constants::RadiusM), Constants::MinRadiusM, Constants::MaxRadiusM);
}

double AvailableRegenForceN(int32 WheelIndex, double TreadMps, double Dt, double Soc,
    double BatteryTempC, const FRegenSpec& Spec)
{
    const int32 I = FMath::Clamp(WheelIndex, 0, 3);
    const bool bFront = I < 2;
    const int32 WheelsInGroup = bFront ? 2 : 1;
    const double Tread = FMath::Max(0., FiniteOr(TreadMps, 0.));
    const double S = FMath::Clamp(FiniteOr(Soc, Constants::DefaultSoc), 0., 1.);
    const double Charge = FMath::Clamp((1. - S) / FMath::Max(Constants::MinSocTaperSpan, FiniteOr(Spec.ChargeTaperSpanSoc, Constants::ChargeTaperSpanSoc)), 0., 1.);
    const double PeakRegen = FMath::Max(0., Spec.PeakRegenW) * Charge;
    const double StepDt = FMath::Max(Constants::MinRegenDtS, FiniteOr(Dt, Constants::FallbackRegenDtS));
    const double EnergyLimit = FMath::Max(0., 1. - S) * FMath::Max(0., Spec.UsableJ) /
        (StepDt * FMath::Max(Constants::MinRegenEfficiency, Spec.RegenEfficiency));
    const double RegenLimit = FMath::Min(PeakRegen, EnergyLimit);
    const double Ratio = bFront ? Spec.FrontMotorRatio : Spec.RearMotorRatio;
    const double Radius = FMath::Clamp(FiniteOr(Spec.RadiusM, Constants::RadiusM), Constants::MinRadiusM, Constants::MaxRadiusM);
    const double Rpm = MotorRpm(Tread, Ratio, Radius);
    const double MotorTorque = MotorTorqueNm(Rpm,
        bFront ? Spec.FrontMotorStallNm : Spec.RearMotorStallNm,
        bFront ? Spec.FrontMotorPeakW : Spec.RearMotorPeakW,
        bFront ? Spec.FrontMotorMaxRpm : Spec.RearMotorMaxRpm, Spec.PowerFalloff);
    const double MotorLimit = MotorTorque * Ratio / (Radius * double(WheelsInGroup));
    const double Share = GroupShare(Spec, bFront);
    const double PowerLimit = Share * RegenLimit / (double(WheelsInGroup) * FMath::Max(1., Tread));
    const double GLimit = Share * FMath::Max(0., Spec.PeakRegenG) *
        FMath::Max(0., Spec.MassKg) * Constants::GravityMps2 / double(WheelsInGroup);
    const double Raw = FMath::Max(0., FMath::Min3(MotorLimit, PowerLimit, GLimit));
    return Raw * BatteryThermalDerate(BatteryTempC, Spec);
}

void ResetState(FRegenState& State, const FRegenSpec& Spec)
{
    State = FRegenState{};
    State.BatteryTempC = FMath::Clamp(Spec.BatteryAmbientC, Constants::MinBatteryTempC, Constants::MaxBatteryTempC);
    State.ThermalDerate = 1.;
    State.SocTaper = 1.;
    State.Handoff = HandoffFactor(0., Spec);
    State.BlendScale = 1.;
    State.bInitialized = true;
}

FRegenOutput Step(FRegenState& State, const FRegenSpec& Spec, double SpeedMps, double Soc,
    const double BrakeForceN[4], const double CapacityN[4], double Dt)
{
    FRegenOutput Out;
    if (!FMath::IsFinite(Dt) || !(Dt > 0.)) return Out;
    if (!State.bInitialized) ResetState(State, Spec);
    const double Speed = FMath::Abs(FiniteOr(SpeedMps, 0.));
    const double S = FMath::Clamp(FiniteOr(Soc, Constants::DefaultSoc), 0., 1.);
    const double Temp = State.BatteryTempC;
    Out.ThermalDerate = BatteryThermalDerate(Temp, Spec);
    Out.SocTaper = SocTaper(S, Spec);
    Out.Handoff = HandoffFactor(Speed, Spec);
    Out.BlendScale = Out.Handoff;
    Out.bSocLimited = S > 1. - FMath::Max(Constants::MinSocTaperSpan, Spec.ChargeTaperSpanSoc);

    double FrontAvailable[2] = {};
    double RearAvailable[2] = {};
    for (int32 I = 0; I < 4; ++I)
    {
        Out.AvailableForceN[I] = AvailableRegenForceN(I, Speed, Dt, S, Temp, Spec);
    }
    // Brake forces transmitted on each corner and the shared front axle pair.
    const double Brake[4] = {
        FMath::Max(0., FiniteOr(BrakeForceN[0], 0.)), FMath::Max(0., FiniteOr(BrakeForceN[1], 0.)),
        FMath::Max(0., FiniteOr(BrakeForceN[2], 0.)), FMath::Max(0., FiniteOr(BrakeForceN[3], 0.))};
    const double Cap[4] = {
        FMath::Max(0., FiniteOr(CapacityN[0], 0.)), FMath::Max(0., FiniteOr(CapacityN[1], 0.)),
        FMath::Max(0., FiniteOr(CapacityN[2], 0.)), FMath::Max(0., FiniteOr(CapacityN[3], 0.))};
    const double FrontShared = FMath::Min(Brake[0], Brake[1]);
    const double FrontAvail = FMath::Min(Out.AvailableForceN[0], Out.AvailableForceN[1]);
    FrontAvailable[0] = FrontAvailable[1] = FMath::Min(FrontShared, FrontAvail) * Out.Handoff;
    RearAvailable[0] = FMath::Min(Brake[2], Out.AvailableForceN[2]) * Out.Handoff;
    RearAvailable[1] = FMath::Min(Brake[3], Out.AvailableForceN[3]) * Out.Handoff;
    for (int32 I = 0; I < 4; ++I)
    {
        double Regen = I < 2 ? FrontAvailable[I] : RearAvailable[I - 2];
        if (Cap[I] > 0.) Regen = FMath::Min(Regen, Cap[I]);
        // Optional engine braking is reported separately and never exceeds the
        // remaining tire capacity after regen and friction request.
        Regen = FMath::Clamp(Regen, 0., Brake[I]);
        Out.RegenForceN[I] = Regen;
        Out.FrictionFillN[I] = FMath::Max(0., Brake[I] - Regen);
        Out.RegenPowerW += Regen * Speed;
        Out.TotalRegenN += Regen;
        Out.TotalAvailableN += Out.AvailableForceN[I];
    }
    Out.EngineBrakeN = FMath::Min(EngineBrakeForceN(Speed, Spec),
        FMath::Max(0., Cap[0] + Cap[1] + Cap[2] + Cap[3] - Out.TotalRegenN));
    State.RegenEnergyJ += Out.RegenPowerW * Dt;
    State.LastRegenPowerW = Out.RegenPowerW;
    State.LastAvailableForceN = Out.TotalAvailableN;
    State.BlendScale = Out.BlendScale;
    State.ThermalDerate = Out.ThermalDerate;
    State.SocTaper = Out.SocTaper;
    State.Handoff = Out.Handoff;
    const double MassHeat = FMath::Max(Constants::MinBatteryHeatCapJPerK, Spec.BatteryHeatCapacityJPerK);
    const double Cool = FMath::Max(0., Spec.BatteryCoolWPerK) * (Temp - Spec.BatteryAmbientC);
    const double Heat = Out.RegenPowerW * FMath::Max(0., Spec.BatteryHeatFraction);
    State.BatteryTempC = FMath::Clamp(Temp + (Heat - Cool) * Dt / MassHeat, Constants::MinBatteryTempC, Constants::MaxBatteryTempC);
    Out.RegenEnergyJ = State.RegenEnergyJ;
    return Out;
}
}
