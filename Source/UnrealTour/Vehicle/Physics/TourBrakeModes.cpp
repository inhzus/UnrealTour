#include "TourBrakeModes.h"

namespace TourBrakeModes
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}
}

FSetupProfile FSetupProfile::Road()
{
    FSetupProfile P;
    P.Preset = ESetupPreset::RoadCarbonCeramic;
    P.Compound = TourBrakeGrip::FCompoundSpec::RoadPS4S();
    P.Hardware = TourBrakeHardware::FPackageSpec::RoadCarbonCeramic();
    P.Thermal = TourBrakeThermal::FTuning::RoadCarbonCeramic();
    P.Aero = TourBrakeAero::FActiveAeroSpec::Baseline();
    P.Regen = TourBrakeDrivetrain::FRegenSpec::Production();
    P.Controller = TourBrakeController::FControllerConfig::Road();
    P.Launch = TourBrakeGrip::FLaunchEnvelopeSpec::Default();
    P.Launch.bEnabled = false;
    P.InitialTempC = 40.;
    P.GripScale = 1.;
    return P;
}

FSetupProfile FSetupProfile::GT3Race()
{
    FSetupProfile P;
    P.Preset = ESetupPreset::GT3Sprint;
    P.Compound = TourBrakeGrip::FCompoundSpec::RaceSlickGT3();
    P.Hardware = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
    P.Thermal = TourBrakeThermal::FTuning::GT3Sprint();
    P.Aero = TourBrakeAero::FActiveAeroSpec::GT3Race();
    P.Regen = TourBrakeDrivetrain::FRegenSpec::Production();
    P.Controller = TourBrakeController::FControllerConfig::GT3Race();
    P.Launch = TourBrakeGrip::FLaunchEnvelopeSpec::Default();
    P.InitialTempC = 40.;
    P.GripScale = 1.;
    return P;
}

FSetupProfile FSetupProfile::GT3Endurance()
{
    FSetupProfile P = GT3Race();
    P.Preset = ESetupPreset::GT3Endurance;
    P.Compound = TourBrakeGrip::FCompoundSpec::EnduranceSlick();
    P.Thermal.SurfaceMassShare = .25;
    P.Thermal.DiscToAirBaseWPerK = 15.;
    P.Thermal.DiscToAirSpeedWPerKPerMps = 2.25;
    P.Thermal.FadeWarnFraction = .18;
    P.Controller.Thermal = P.Thermal;
    P.Controller.Abs.TargetSlip = .09;
    P.Controller.Pedal.AssistPressThreshold = .78;
    return P;
}

FSetupProfile FSetupProfile::Wet()
{
    FSetupProfile P = GT3Race();
    P.Preset = ESetupPreset::Wet;
    P.Compound = TourBrakeGrip::FCompoundSpec::WetIntermediate();
    P.Aero.BrakeDeltaClA = .35;
    P.Aero.BrakeDeltaCdA = .06;
    P.Wetness = 1.;
    P.Surface = int32(TourBrakeSurface::EBrakeSurface::WetAsphalt);
    P.Controller.bWetMode = true;
    P.Controller.Abs.TargetSlip = .11;
    P.Controller.Abs.LowSlip = .095;
    P.Controller.Abs.HighSlip = .15;
    P.Controller.Pedal.AssistPressThreshold = .65;
    P.Controller.Pedal.bBrakeAssist = true;
    return P;
}

FSetupProfile FSetupProfile::ForMode(EBrakeMode Mode, double GripScale)
{
    FSetupProfile P;
    switch (Mode)
    {
    case EBrakeMode::Road:
    case EBrakeMode::Sport: P = Road(); break;
    case EBrakeMode::Wet: P = Wet(); break;
    case EBrakeMode::Endurance: P = GT3Endurance(); break;
    case EBrakeMode::Race:
    case EBrakeMode::Custom:
    default: P = GT3Race(); break;
    }
    P.GripScale = FMath::Clamp(FiniteOr(GripScale, 1.), .5, 1.2);
    return P;
}

const TCHAR* FSetupProfile::ModeName(EBrakeMode Mode)
{
    switch (Mode)
    {
    case EBrakeMode::Road: return TEXT("road");
    case EBrakeMode::Sport: return TEXT("sport");
    case EBrakeMode::Race: return TEXT("race");
    case EBrakeMode::Wet: return TEXT("wet");
    case EBrakeMode::Endurance: return TEXT("endurance");
    case EBrakeMode::Custom: return TEXT("custom");
    default: return TEXT("race");
    }
}

EBrakeMode FSetupProfile::ParseMode(const FString& Name)
{
    const FString Lower = Name.ToLower();
    if (Lower == TEXT("road")) return EBrakeMode::Road;
    if (Lower == TEXT("sport")) return EBrakeMode::Sport;
    if (Lower == TEXT("race")) return EBrakeMode::Race;
    if (Lower == TEXT("wet")) return EBrakeMode::Wet;
    if (Lower == TEXT("endurance")) return EBrakeMode::Endurance;
    return EBrakeMode::Custom;
}

void UpdateHud(FHudState& Hud, const TourBrakeController::FControllerOutput& Out,
    const TourBrakePlanner::FBrakeEnvelope& Env, double SpeedMps, double AeroDeploy,
    double RegenBlend, double Dt)
{
    (void)Dt;
    const auto& WF = Out.Wheel[0];
    const auto& WR = Out.Wheel[2];
    Hud.SpeedMps = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    Hud.DiscSurfaceFrontC = FMath::Max(WF.DiscSurfaceC, Out.Wheel[1].DiscSurfaceC);
    Hud.DiscSurfaceRearC = FMath::Max(WR.DiscSurfaceC, Out.Wheel[3].DiscSurfaceC);
    Hud.DiscBulkFrontC = FMath::Max(WF.DiscBulkC, Out.Wheel[1].DiscBulkC);
    Hud.DiscBulkRearC = FMath::Max(WR.DiscBulkC, Out.Wheel[3].DiscBulkC);
    Hud.PadFrontC = FMath::Max(WF.PadC, Out.Wheel[1].PadC);
    Hud.PadRearC = FMath::Max(WR.PadC, Out.Wheel[3].PadC);
    Hud.FluidC = FMath::Max(FMath::Max(WF.FluidC, Out.Wheel[1].FluidC),
        FMath::Max(WR.FluidC, Out.Wheel[3].FluidC));
    Hud.FadeMin = Out.ThermalFadeMin;
    Hud.PadFadeMin = FMath::Min(FMath::Min(WF.PadFade, Out.Wheel[1].PadFade),
        FMath::Min(WR.PadFade, Out.Wheel[3].PadFade));
    Hud.DiscFadeMin = FMath::Min(FMath::Min(WF.DiscFade, Out.Wheel[1].DiscFade),
        FMath::Min(WR.DiscFade, Out.Wheel[3].DiscFade));
    Hud.FluidFadeMin = FMath::Min(FMath::Min(WF.FluidFade, Out.Wheel[1].FluidFade),
        FMath::Min(WR.FluidFade, Out.Wheel[3].FluidFade));
    Hud.PressureFrontBar = .5 * (WF.PressureBar + Out.Wheel[1].PressureBar);
    Hud.PressureRearBar = .5 * (WR.PressureBar + Out.Wheel[3].PressureBar);
    Hud.EffectivePedal = Out.EffectivePedal;
    Hud.AbsDuty = .25 * (WF.AbsDuty + Out.Wheel[1].AbsDuty + WR.AbsDuty + Out.Wheel[3].AbsDuty);
    Hud.AbsCycles = double(FMath::Max(FMath::Max(WF.AbsCycles, Out.Wheel[1].AbsCycles),
        FMath::Max(WR.AbsCycles, Out.Wheel[3].AbsCycles)));
    Hud.EbdFrontShare = Out.EbdFrontShare;
    Hud.AeroDeploy = FMath::Clamp(FiniteOr(AeroDeploy, 0.), 0., 1.);
    Hud.RegenBlend = FMath::Clamp(FiniteOr(RegenBlend, 0.), 0., 1.);
    Hud.bAbsActive = Out.bAnyAbsActive;
    Hud.bPadFadeWarning = WF.bPadFadeWarning || Out.Wheel[1].bPadFadeWarning ||
        WR.bPadFadeWarning || Out.Wheel[3].bPadFadeWarning;
    Hud.bFluidWarning = WF.bFluidWarning || Out.Wheel[1].bFluidWarning ||
        WR.bFluidWarning || Out.Wheel[3].bFluidWarning;
    Hud.bDiscGlow = WF.bDiscGlow || Out.Wheel[1].bDiscGlow || WR.bDiscGlow || Out.Wheel[3].bDiscGlow;
    Hud.WarningLevel = (Hud.bFluidWarning || WF.bPadFadeWarning || WR.bPadFadeWarning) ? 2 :
        (Hud.bDiscGlow ? 1 : 0);
    Hud.StopDistanceTo100M = Hud.SpeedMps > 100. / 3.6
        ? TourBrakePlanner::StopDistanceM(Env, Hud.SpeedMps, 100. / 3.6) : 0.;
    Hud.StopDistanceToZeroM = TourBrakePlanner::StopDistanceM(Env, Hud.SpeedMps, 0.);
}

void UpdateAudioCues(FAudioCueState& Cue, const FHudState& Hud,
    const TourBrakeController::FControllerOutput& Out, double SpeedMps, double Dt)
{
    (void)Dt;
    const double V = FMath::Abs(FiniteOr(SpeedMps, 0.));
    const double Braking = Out.EffectivePedal;
    const double Slip = FMath::Max(0., FMath::Max(FMath::Max(Out.Wheel[0].EstimatedSlip, Out.Wheel[1].EstimatedSlip),
        FMath::Max(Out.Wheel[2].EstimatedSlip, Out.Wheel[3].EstimatedSlip)));
    // Light cold-brake squeal fades as the pads warm into their window.
    const double Cold = FMath::Clamp((120. - Hud.PadFrontC) / 120., 0., 1.);
    Cue.SquealLevel = FMath::Clamp(Cold * Braking * FMath::Clamp(1. - V / 30., 0., 1.) * .6, 0., 1.);
    Cue.GrindLevel = FMath::Clamp((1. - Hud.DiscFadeMin) * 1.8 + (Hud.bDiscGlow ? .2 : 0.) +
        FMath::Clamp((Slip - .30) * 2., 0., .5), 0., 1.);
    Cue.AbsPulseLevel = FMath::Clamp(Hud.AbsDuty, 0., 1.);
    Cue.AbsPulseHz = Cue.AbsPulseLevel > .02 ? 4. + 8. * Cue.AbsPulseLevel : 0.;
    Cue.FadeBeep = Hud.bPadFadeWarning ? FMath::Clamp((1. - Hud.PadFadeMin) * 4., .2, 1.) : 0.;
    Cue.FluidAlert = Hud.bFluidWarning ? FMath::Clamp((Hud.FluidC - 180.) / 80., .25, 1.) : 0.;
    Cue.TcPulseLevel = Hud.bTcActive ? FMath::Clamp(Hud.TcCut, 0., 1.) : 0.;
    Cue.EscBeep = Hud.bEscActive ? FMath::Clamp(FMath::Abs(Hud.EscYawMomentNm) / 900., .15, 1.) : 0.;
    Cue.LaunchBeep = Hud.bLaunchActive ? .6 : 0.;
    Cue.bActive = Cue.SquealLevel > .02 || Cue.GrindLevel > .02 || Cue.AbsPulseLevel > .02 ||
        Cue.FadeBeep > 0. || Cue.FluidAlert > 0. || Cue.TcPulseLevel > .02 ||
        Cue.EscBeep > 0. || Cue.LaunchBeep > 0.;
}

double AutoBrakePedal(FAutoBrakeState& State, const TourBrakePlanner::FBrakeEnvelope& Env,
    double SpeedMps, double CornerSpeedMps, double DistanceToCornerM, double Dt)
{
    if (!State.bEnabled || !FMath::IsFinite(Dt) || !(Dt > 0.))
    {
        State.bActive = false;
        State.TargetDecelMps2 = 0.;
        State.OutputPedal = 0.;
        return 0.;
    }
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Vc = FMath::Clamp(FiniteOr(CornerSpeedMps, 0.), 0., V);
    const double Dist = FMath::Max(0., FiniteOr(DistanceToCornerM, 0.));
    State.CornerSpeedMps = Vc;
    State.DistanceToCornerM = Dist;
    if (V <= Vc + .5 || Dist < 1.)
    {
        State.bActive = false;
        State.TargetDecelMps2 = 0.;
        State.OutputPedal = 0.;
        return 0.;
    }
    const double Reaction = FMath::Max(.1, Env.ReactionTimeS);
    const double BrakeDist = FMath::Max(1., Dist - V * Reaction);
    const double Need = (V * V - Vc * Vc) / (2. * BrakeDist);
    State.TargetDecelMps2 = Need;
    const double Available = FMath::Max(.5, TourBrakePlanner::DecelAtSpeed(Env, V, 1., 1.
        ).DecelMps2 * Env.BrakeUse);
    const double Target = FMath::Clamp(Need / Available, 0., 1.);
    State.bActive = Target > .02;
    // Smooth the pedal toward the required deceleration (no slider chatter).
    const double Rate = Target > State.OutputPedal ? 8. : 12.;
    const double MaxStep = Rate * Dt;
    State.OutputPedal = FMath::Clamp(State.OutputPedal +
        FMath::Clamp(Target - State.OutputPedal, -MaxStep, MaxStep), 0., 1.);
    return State.OutputPedal;
}

double FAutoBrakeState::Limit()
{
    return FMath::Clamp(OutputPedal, 0., 1.);
}

double GamepadBrakeCurve(double Raw, double Deadzone, double Exponent)
{
    const double Dead = FMath::Clamp(FiniteOr(Deadzone, .05), 0., .4);
    const double X = FMath::Clamp((FiniteOr(Raw, 0.) - Dead) / FMath::Max(.05, 1. - Dead), 0., 1.);
    return FMath::Clamp(FMath::Pow(X, FMath::Clamp(FiniteOr(Exponent, 1.35), .5, 3.)), 0., 1.);
}

double KeyboardBrakeStep(double Current, double Target, double Dt, double AttackPerS,
    double ReleasePerS)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.)) return FMath::Clamp(Current, 0., 1.);
    const double Cur = FMath::Clamp(FiniteOr(Current, 0.), 0., 1.);
    const double Tgt = FMath::Clamp(FiniteOr(Target, 0.), 0., 1.);
    const double Rate = Tgt >= Cur ? FMath::Max(0., FiniteOr(AttackPerS, 9.)) :
        FMath::Max(0., FiniteOr(ReleasePerS, 14.));
    return FMath::Clamp(Cur + FMath::Clamp(Tgt - Cur, -Rate * Dt, Rate * Dt), 0., 1.);
}
}
