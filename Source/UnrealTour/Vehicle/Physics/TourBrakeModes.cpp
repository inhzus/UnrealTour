#include "TourBrakeModes.h"
#include "TourSteering.h"

namespace TourBrakeModes
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}
}

FSetupProfile FSetupProfile::GT3Race()
{
    FSetupProfile P;
    P.Preset = ESetupPreset::GT3Sprint;
    P.Compound = TourBrakeGrip::FCompoundSpec::RaceSlickGT3();
    P.Hardware = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
    P.Thermal = TourBrakeThermal::FTuning::GT3Sprint();
    P.Aero = TourBrakeAero::FActiveAeroSpec::Su7ActiveAero();
    P.Regen = TourBrakeDrivetrain::FRegenSpec::Production();
    P.Controller = TourBrakeController::FControllerConfig::GT3Race();
    P.Launch = TourBrakeGrip::FLaunchEnvelopeSpec::Default();
    P.InitialTempC = Constants::InitialBrakeTempC;
    P.GripScale = 1.;
    return P;
}

FSetupProfile FSetupProfile::Wet()
{
    FSetupProfile P = GT3Race();
    P.Preset = ESetupPreset::Wet;
    P.Compound = TourBrakeGrip::FCompoundSpec::WetIntermediate();
    P.Aero.BrakeDeltaClA = Constants::WetAeroBrakeDeltaClA;
    P.Aero.BrakeDeltaCdA = Constants::WetAeroBrakeDeltaCdA;
    P.Wetness = 1.;
    P.Surface = int32(TourBrakeSurface::EBrakeSurface::WetAsphalt);
    P.Controller.bWetMode = true;
    P.Controller.Abs.TargetSlip = Constants::WetAbsTargetSlip;
    P.Controller.Abs.LowSlip = Constants::WetAbsLowSlip;
    P.Controller.Abs.HighSlip = Constants::WetAbsHighSlip;
    P.Controller.Pedal.AssistPressThreshold = Constants::WetAssistPressThreshold;
    P.Controller.Pedal.bBrakeAssist = true;
    return P;
}

FSetupProfile FSetupProfile::ForMode(EBrakeMode Mode, double GripScale)
{
    // GT3 track setup is the sole production vehicle package; Wet overlays
    // wet-track weather conditions on the GT3 package.
    FSetupProfile P = (Mode == EBrakeMode::Wet) ? Wet() : GT3Race();
    P.GripScale = FMath::Clamp(FiniteOr(GripScale, 1.), Constants::MinGripScale, Constants::MaxGripScale);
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
    Hud.AbsDuty = Constants::QuarterWheelAvg * (WF.AbsDuty + Out.Wheel[1].AbsDuty + WR.AbsDuty + Out.Wheel[3].AbsDuty);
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
    const double RefSpeedMps = Constants::HudStopRefKph / Constants::KphPerMps;
    Hud.StopDistanceTo100M = Hud.SpeedMps > RefSpeedMps
        ? TourBrakePlanner::StopDistanceM(Env, Hud.SpeedMps, RefSpeedMps) : 0.;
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
    const double Cold = FMath::Clamp((Constants::SquealColdCeilingC - Hud.PadFrontC) / Constants::SquealColdCeilingC, 0., 1.);
    Cue.SquealLevel = FMath::Clamp(Cold * Braking * FMath::Clamp(1. - V / Constants::SquealSpeedCeilingMps, 0., 1.) * Constants::SquealMaxGain, 0., 1.);
    Cue.GrindLevel = FMath::Clamp((1. - Hud.DiscFadeMin) * Constants::GrindFadeGain + (Hud.bDiscGlow ? Constants::GrindGlowBonus : 0.) +
        FMath::Clamp((Slip - Constants::GrindSlipOnset) * 2., 0., Constants::GrindSlipMax), 0., 1.);
    Cue.AbsPulseLevel = FMath::Clamp(Hud.AbsDuty, 0., 1.);
    Cue.AbsPulseHz = Cue.AbsPulseLevel > Constants::AudioCueActiveThreshold ? Constants::AbsPulseBaseHz + Constants::AbsPulseSpanHz * Cue.AbsPulseLevel : 0.;
    Cue.FadeBeep = Hud.bPadFadeWarning ? FMath::Clamp((1. - Hud.PadFadeMin) * Constants::FadeBeepGain, Constants::FadeBeepMin, 1.) : 0.;
    Cue.FluidAlert = Hud.bFluidWarning ? FMath::Clamp((Hud.FluidC - Constants::FluidAlertOnsetC) / Constants::FluidAlertSpanC, Constants::FluidAlertMin, 1.) : 0.;
    Cue.TcPulseLevel = Hud.bTcActive ? FMath::Clamp(Hud.TcCut, 0., 1.) : 0.;
    Cue.EscBeep = Hud.bEscActive ? FMath::Clamp(FMath::Abs(Hud.EscYawMomentNm) / Constants::EscBeepRefMomentNm, Constants::EscBeepMin, 1.) : 0.;
    Cue.LaunchBeep = Hud.bLaunchActive ? Constants::LaunchBeepLevel : 0.;
    Cue.bActive = Cue.SquealLevel > Constants::AudioCueActiveThreshold || Cue.GrindLevel > Constants::AudioCueActiveThreshold ||
        Cue.AbsPulseLevel > Constants::AudioCueActiveThreshold || Cue.FadeBeep > 0. || Cue.FluidAlert > 0. ||
        Cue.TcPulseLevel > Constants::AudioCueActiveThreshold || Cue.EscBeep > 0. || Cue.LaunchBeep > 0.;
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
    if (V <= Vc + AutoBrakeConstants::ReleaseSpeedMarginMps || Dist < AutoBrakeConstants::MinDistanceM)
    {
        State.bActive = false;
        State.TargetDecelMps2 = 0.;
        State.OutputPedal = 0.;
        return 0.;
    }
    const double Reaction = FMath::Max(AutoBrakeConstants::MinReactionTimeS, FiniteOr(Env.ReactionTimeS, AutoBrakeConstants::MinReactionTimeS));
    const double BrakeDist = FMath::Max(AutoBrakeConstants::MinDistanceM, Dist - V * Reaction);
    const double Need = (V * V - Vc * Vc) / (2. * BrakeDist);
    State.TargetDecelMps2 = Need;
    const double Available = FMath::Max(AutoBrakeConstants::AvailableDecelFloorMps2,
        TourBrakePlanner::DecelAtSpeed(Env, V, 1., 1.).DecelMps2 * Env.BrakeUse);
    const double Target = FMath::Clamp(Need / Available, 0., 1.);
    State.bActive = Target > AutoBrakeConstants::ActivePedalThreshold;
    // Smooth the pedal toward the required deceleration (no slider chatter).
    const double Rate = Target > State.OutputPedal
        ? AutoBrakeConstants::PedalAttackRatePerS
        : AutoBrakeConstants::PedalReleaseRatePerS;
    const double MaxStep = Rate * Dt;
    State.OutputPedal = FMath::Clamp(State.OutputPedal +
        FMath::Clamp(Target - State.OutputPedal, -MaxStep, MaxStep), 0., 1.);
    return State.OutputPedal;
}

double CornerBrakeAssistPedal(FAutoBrakeState& State, const TourBrakePlanner::FBrakeEnvelope& Env,
    bool bCueBrake, double SpeedMps, double CornerSpeedMps, double DistanceToCornerM,
    double MarginM, double Dt)
{
    if (!State.bEnabled || !FMath::IsFinite(Dt) || !(Dt > 0.))
    {
        State.bActive = false;
        State.TargetDecelMps2 = 0.;
        State.OutputPedal = 0.;
        return 0.;
    }
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Vc = FMath::Max(0., FiniteOr(CornerSpeedMps, 0.));
    const double Dist = FMath::Max(0., FiniteOr(DistanceToCornerM, 0.));
    const double SafeMargin = FiniteOr(MarginM, Constants::AssistMarginFallbackM);
    State.CornerSpeedMps = Vc;
    State.DistanceToCornerM = Dist;

    auto SmoothRelease = [&]() -> double
    {
        State.TargetDecelMps2 = 0.;
        const double MaxStep = AutoBrakeConstants::PedalReleaseRatePerS * Dt;
        State.OutputPedal = FMath::Clamp(State.OutputPedal - MaxStep, 0., 1.);
        State.bActive = State.OutputPedal > AutoBrakeConstants::ActivePedalThreshold;
        return State.OutputPedal;
    };

    if (Vc <= 0. || V <= Vc + AutoBrakeConstants::ReleaseSpeedMarginMps || Dist < AutoBrakeConstants::MinDistanceM)
        return SmoothRelease();

    const double EngageWeight = (bCueBrake || SafeMargin <= 0.)
        ? 1.0
        : (SafeMargin < AutoBrakeConstants::EngageLeadMarginM
            ? (1.0 - FMath::SmoothStep(0., AutoBrakeConstants::EngageLeadMarginM, SafeMargin))
            : 0.0);
    if (EngageWeight <= Constants::EngageWeightEps)
        return SmoothRelease();

    TourBrakePlanner::FBrakeEnvelope AssistEnv = Env;
    AssistEnv.ReactionTimeS = FMath::Max(AutoBrakeConstants::MinReactionTimeS,
        FMath::Min(FiniteOr(Env.ReactionTimeS, AutoBrakeConstants::AssistReactionTimeS),
            AutoBrakeConstants::AssistReactionTimeS));

    if (EngageWeight >= 1. - Constants::EngageWeightEps)
        return AutoBrakePedal(State, AssistEnv, V, Vc, Dist, Dt);

    // Pre-cue proportional lead-in: evaluate AutoBrakePedal demand and blend smoothly by EngageWeight.
    const double PrevPedal = State.OutputPedal;
    FAutoBrakeState Probe = State;
    Probe.OutputPedal = 0.;
    AutoBrakePedal(Probe, AssistEnv, V, Vc, Dist, 1.0); // 1.0 s step reads un-slewed proportional target
    const double Available = FMath::Max(AutoBrakeConstants::AvailableDecelFloorMps2,
        TourBrakePlanner::DecelAtSpeed(AssistEnv, V, 1., 1.).DecelMps2 * AssistEnv.BrakeUse);
    const double Target = FMath::Clamp((Probe.TargetDecelMps2 / Available) * EngageWeight, 0., 1.);
    State.TargetDecelMps2 = Probe.TargetDecelMps2 * EngageWeight;
    const double Rate = Target > PrevPedal
        ? AutoBrakeConstants::PedalAttackRatePerS
        : AutoBrakeConstants::PedalReleaseRatePerS;
    const double MaxStep = Rate * Dt;
    State.OutputPedal = FMath::Clamp(PrevPedal +
        FMath::Clamp(Target - PrevPedal, -MaxStep, MaxStep), 0., 1.);
    State.bActive = State.OutputPedal > AutoBrakeConstants::ActivePedalThreshold;
    return State.OutputPedal;
}

double FAutoBrakeState::Limit()
{
    return FMath::Clamp(OutputPedal, 0., 1.);
}

double GamepadBrakeCurve(double Raw, double Deadzone, double Exponent)
{
    // Converged onto TourSteering::ApplyPedalCurve single source of truth (0-ULP bit-exact).
    const double Dead = FMath::Clamp(FiniteOr(Deadzone, Constants::GamepadDefaultDeadzone), 0., Constants::GamepadMaxDeadzone);
    const double Exp = FMath::Clamp(FiniteOr(Exponent, Constants::GamepadDefaultExponent), .5, Constants::GamepadMaxExponent);
    return TourSteering::ApplyPedalCurve(Raw, Exp, Dead);
}

double KeyboardBrakeStep(double Current, double Target, double Dt, double AttackPerS,
    double ReleasePerS)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.)) return FMath::Clamp(Current, 0., 1.);
    const double Cur = FMath::Clamp(FiniteOr(Current, 0.), 0., 1.);
    const double Tgt = FMath::Clamp(FiniteOr(Target, 0.), 0., 1.);
    const double Rate = Tgt >= Cur ? FMath::Max(0., FiniteOr(AttackPerS, Constants::KeyboardDefaultAttackPerS)) :
        FMath::Max(0., FiniteOr(ReleasePerS, Constants::KeyboardDefaultReleasePerS));
    return FMath::Clamp(Cur + FMath::Clamp(Tgt - Cur, -Rate * Dt, Rate * Dt), 0., 1.);
}
}
