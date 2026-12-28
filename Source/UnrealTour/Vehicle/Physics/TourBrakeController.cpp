#include "TourBrakeController.h"

namespace TourBrakeController
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}
}

const TCHAR* AbsModeName(EAbsMode Mode)
{
    switch (Mode)
    {
    case EAbsMode::Off: return TEXT("off");
    case EAbsMode::Competition: return TEXT("competition");
    case EAbsMode::Weak: return TEXT("weak");
    case EAbsMode::Default: return TEXT("default");
    case EAbsMode::Strong: return TEXT("strong");
    default: return TEXT("default");
    }
}

const TCHAR* AbsModeLabel(EAbsMode Mode)
{
    switch (Mode)
    {
    case EAbsMode::Off: return TEXT("OFF");
    case EAbsMode::Competition: return TEXT("COMP");
    case EAbsMode::Weak: return TEXT("WEAK");
    case EAbsMode::Default: return TEXT("DEFAULT");
    case EAbsMode::Strong: return TEXT("STRONG");
    default: return TEXT("DEFAULT");
    }
}

EAbsMode ParseAbsMode(const FString& Name)
{
    const FString Key = Name.TrimStartAndEnd().ToLower();
    if (Key == TEXT("off") || Key == TEXT("0")) return EAbsMode::Off;
    if (Key == TEXT("competition") || Key == TEXT("comp") || Key == TEXT("race") || Key == TEXT("1"))
        return EAbsMode::Competition;
    if (Key == TEXT("weak") || Key == TEXT("low") || Key == TEXT("sport") || Key == TEXT("2"))
        return EAbsMode::Weak;
    if (Key == TEXT("strong") || Key == TEXT("high") || Key == TEXT("wet") || Key == TEXT("4"))
        return EAbsMode::Strong;
    return EAbsMode::Default;
}

void ApplyAbsMode(FAbsConfig& Abs, EAbsMode Mode)
{
    // Snapshot the vehicle's calibrated base parameters on first ApplyAbsMode so
    // switching maps scales relative to GT3 (0.071) or SU7 (0.100) without clobbering.
    if (Abs.BaseTargetSlip <= 1e-6) Abs.BaseTargetSlip = Abs.TargetSlip > 1e-6 ? Abs.TargetSlip : .10;
    if (Abs.BaseLowSlip <= 1e-6) Abs.BaseLowSlip = Abs.LowSlip > 1e-6 ? Abs.LowSlip : Abs.BaseTargetSlip * .85;
    if (Abs.BaseHighSlip <= 1e-6) Abs.BaseHighSlip = Abs.HighSlip > 1e-6 ? Abs.HighSlip : Abs.BaseTargetSlip * 1.35;
    if (Abs.BaseApplyRatePerS <= 1e-6) Abs.BaseApplyRatePerS = Abs.ApplyRatePerS > 1e-6 ? Abs.ApplyRatePerS : 5.;
    if (Abs.BaseReleaseRatePerS <= 1e-6) Abs.BaseReleaseRatePerS = Abs.ReleaseRatePerS > 1e-6 ? Abs.ReleaseRatePerS : 35.;
    if (Abs.BaseFeedbackGain <= 1e-6) Abs.BaseFeedbackGain = Abs.FeedbackGain > 1e-6 ? Abs.FeedbackGain : 10.;
    if (Abs.BaseLateralSlipPenalty <= 1e-6) Abs.BaseLateralSlipPenalty = Abs.LateralSlipPenalty > 1e-6 ? Abs.LateralSlipPenalty : .25;

    Abs.Mode = Mode;
    double SlipScale = Constants::AbsScaleDefault;
    double ApplyScale = 1.0;
    double ReleaseScale = 1.0;
    double FbScale = 1.0;
    double LatScale = 1.0;
    switch (Mode)
    {
    case EAbsMode::Off:
        Abs.bEnabled = false;
        SlipScale = Constants::AbsScaleDefault;
        break;
    case EAbsMode::Competition:
        Abs.bEnabled = true;
        SlipScale = Constants::AbsScaleCompetition;
        ApplyScale = 1.25; ReleaseScale = 0.90; FbScale = 0.80; LatScale = 0.70;
        Abs.MinScale = .04;
        break;
    case EAbsMode::Weak:
        Abs.bEnabled = true;
        SlipScale = Constants::AbsScaleWeak;
        ApplyScale = 1.10; ReleaseScale = 0.95; FbScale = 0.90; LatScale = 0.85;
        Abs.MinScale = .03;
        break;
    case EAbsMode::Default:
        Abs.bEnabled = true;
        SlipScale = Constants::AbsScaleDefault;
        ApplyScale = 1.00; ReleaseScale = 1.00; FbScale = 1.00; LatScale = 1.00;
        Abs.MinScale = .02;
        break;
    case EAbsMode::Strong:
        Abs.bEnabled = true;
        SlipScale = Constants::AbsScaleStrong;
        ApplyScale = 0.85; ReleaseScale = 1.25; FbScale = 1.30; LatScale = 1.35;
        Abs.MinScale = .01;
        break;
    default:
        break;
    }
    Abs.TargetSlip = FMath::Clamp(Abs.BaseTargetSlip * SlipScale, Constants::AbsMinTargetSlipFloor, Constants::AbsMaxTargetSlipCeiling);
    Abs.LowSlip = FMath::Clamp(Abs.BaseLowSlip * SlipScale, Constants::AbsMinTargetSlipFloor * .8, Abs.TargetSlip * .95);
    Abs.HighSlip = FMath::Clamp(Abs.BaseHighSlip * SlipScale, Abs.TargetSlip * 1.10, Constants::AbsMaxTargetSlipCeiling * 1.35);
    Abs.ApplyRatePerS = Abs.BaseApplyRatePerS * ApplyScale;
    Abs.ReleaseRatePerS = Abs.BaseReleaseRatePerS * ReleaseScale;
    Abs.FeedbackGain = Abs.BaseFeedbackGain * FbScale;
    Abs.LateralSlipPenalty = FMath::Clamp(Abs.BaseLateralSlipPenalty * LatScale, .05, .55);
}

namespace
{
inline double Clamp(double V, double Lo, double Hi)
{
    return FMath::Clamp(FiniteOr(V, Lo), Lo, Hi);
}

double SmoothStep01(double X)
{
    const double C = FMath::Clamp(X, 0., 1.);
    return C * C * (3. - 2. * C);
}
}

FControllerConfig FControllerConfig::GT3Race()
{
    FControllerConfig C;
    C.Hardware = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
    C.Thermal = TourBrakeThermal::FTuning::GT3Sprint();
    C.Pedal.AnalogDeadzone = .04;
    C.Pedal.AnalogExponent = 1.0;
    C.Pedal.KeyboardAttackPerS = 9.;
    C.Pedal.KeyboardReleasePerS = 14.;
    C.Pedal.AnalogAttackPerS = 24.;
    C.Pedal.AnalogReleasePerS = 18.;
    C.Pedal.bProgressiveDigital = true;
    C.Pedal.bBrakeAssist = true;
    C.Pedal.AssistPressThreshold = .72;
    C.Pedal.AssistReleaseThreshold = .30;
    C.Pedal.AssistPressRatePerS = 5.;
    C.Pedal.AssistTargetPedal = 1.;
    C.Abs.bEnabled = true;
    C.Abs.TargetSlip = .10;
    C.Abs.LowSlip = .090;
    C.Abs.HighSlip = .135;
    C.Abs.ApplyRatePerS = 36.;
    C.Abs.ReleaseRatePerS = 40.;
    C.Abs.FeedForwardGain = 1.0;
    C.Abs.FeedbackGain = 18.;
    C.Abs.MinScale = .02;
    C.Abs.MinSpeedMps = Constants::AbsMinActiveSpeedMps;
    C.Abs.HighSpeedSlipReduction = .008;
    C.Abs.HighSpeedRefMps = 90.;
    C.Abs.LateralSlipPenalty = .25;
    C.Abs.SplitMuGain = .15;
    C.Abs.DutySmoothingPerS = 20.;
    C.Abs.bCycling = true;
    C.Abs.Mode = EAbsMode::Default;
    C.Abs.bAllowEscWithoutPedal = true;
    C.Abs.bUseWheelSlipSensor = true;
    C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
    C.Abs.BaseLowSlip = C.Abs.LowSlip;
    C.Abs.BaseHighSlip = C.Abs.HighSlip;
    C.Abs.BaseApplyRatePerS = C.Abs.ApplyRatePerS;
    C.Abs.BaseReleaseRatePerS = C.Abs.ReleaseRatePerS;
    C.Abs.BaseFeedbackGain = C.Abs.FeedbackGain;
    C.Abs.BaseLateralSlipPenalty = C.Abs.LateralSlipPenalty;
    C.Ebd.bEnabled = true;
    C.Ebd.BaseFrontShare = .668;
    C.Ebd.MinFrontShare = .55;
    C.Ebd.MaxFrontShare = .76;
    C.Ebd.LoadTransferGain = .55;
    C.Ebd.CapacityGain = .35;
    C.Ebd.ReferenceShare = .60;
    C.Ebd.SlewRatePerS = 8.;
    C.Ebd.RearSlipProtection = .90;
    C.Ebd.bPerWheel = true;
    C.Ebd.LeftRightGain = .35;
    C.Ebd.MaxLeftRightTrim = .20;
    C.Ebd.LeftRightSlewPerS = 6.0;
    C.Regen.bEnabled = true;
    C.Regen.HandoffStartMps = 0.;
    C.Regen.HandoffEndMps = 5.;
    C.Regen.MaxRegenShare = .65;
    C.Regen.SmoothTauS = .04;
    C.bEnableThermal = true;
    C.bHardwarePackage = true;
    C.MaxEscDeltaNm = 2500.;
    return C;
}

FControllerConfig FControllerConfig::ForGt3Vehicle(ETourVehicleId VehicleId)
{
    FControllerConfig C = GT3Race();
    C.Hardware.Front.Disc.Material = TourBrakeHardware::EDiscMaterial::CastIron;
    C.Hardware.Rear.Disc.Material = TourBrakeHardware::EDiscMaterial::CastIron;
    // P1-9: Authentic vented FIA GT3 cast-iron rotor dimensions (36 mm F / 32 mm R,
    // 0.62 vane-core ventilation factor) instead of inherited 44/40 mm solid CCB volume.
    C.Hardware.Front.Disc.ThicknessM = Constants::Gt3CastIronFrontThicknessM;
    C.Hardware.Rear.Disc.ThicknessM = Constants::Gt3CastIronRearThicknessM;
    C.Hardware.Front.Disc.VentilationFactor = Constants::Gt3CastIronVentilationFactor;
    C.Hardware.Rear.Disc.VentilationFactor = Constants::Gt3CastIronVentilationFactor;
    C.Hardware.Master.bBrakeByWire = false;
    C.Pedal.bBrakeAssist = false;
    C.Abs.bUseWheelSlipSensor = true;
    C.Regen.bEnabled = false;

    switch (VehicleId)
    {
    case ETourVehicleId::Porsche992Gt3R:
    {
        using namespace Constants::Porsche992;
        C.Hardware.Front.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Rear.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Front.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Rear.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Front.Disc.OuterRadiusM = FrontDiscRadiusM;
        C.Hardware.Rear.Disc.OuterRadiusM = RearDiscRadiusM;
        C.Hardware.Front.Pad.MuOptimal = FrontPadMuOptimal;
        C.Hardware.Rear.Pad.MuOptimal = RearPadMuOptimal;
        C.Hardware.Front.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Rear.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Front.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Rear.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Front.Caliper.PadMeanRadiusM = FrontPadMeanRadiusM;
        C.Hardware.Rear.Caliper.PadMeanRadiusM = RearPadMeanRadiusM;
        C.Hardware.Front.Caliper.PistonDiameterM = FrontPistonDiameterM;
        C.Hardware.Rear.Caliper.PistonDiameterM = RearPistonDiameterM;
        C.Hardware.Front.WheelRadiusM = WheelRadiusM;
        C.Hardware.Rear.WheelRadiusM = WheelRadiusM;
        C.Hardware.Master.MaxLinePressureBar = MasterMaxPressureBar;
        C.Hardware.Master.AttackTauS = BrakeAttackTauS;
        C.Hardware.Master.ReleaseTauS = BrakeReleaseTauS;
        C.Pedal.KeyboardAttackPerS = KeyboardBrakeAttackPerS;
        C.Pedal.KeyboardReleasePerS = KeyboardBrakeReleasePerS;
        C.Pedal.AnalogAttackPerS = AnalogBrakeAttackPerS;
        C.Abs.ApplyRatePerS = AbsApplyRatePerS;
        C.Abs.ReleaseRatePerS = AbsReleaseRatePerS;
        C.Abs.TargetSlip = AbsTargetSlip;
        C.Abs.LowSlip = AbsLowSlip;
        C.Abs.HighSlip = AbsHighSlip;
        C.Abs.FeedForwardGain = AbsFeedForwardGain;
        C.Abs.LateralSlipPenalty = AbsLateralSlipPenalty;
        C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
        C.Abs.BaseLowSlip = C.Abs.LowSlip;
        C.Abs.BaseHighSlip = C.Abs.HighSlip;
        C.Abs.BaseApplyRatePerS = C.Abs.ApplyRatePerS;
        C.Abs.BaseReleaseRatePerS = C.Abs.ReleaseRatePerS;
        C.Abs.BaseFeedbackGain = C.Abs.FeedbackGain;
        C.Abs.BaseLateralSlipPenalty = C.Abs.LateralSlipPenalty;
        C.Ebd.BaseFrontShare = EbdBaseFrontShare;
        C.Ebd.MinFrontShare = EbdMinFrontShare;
        C.Ebd.MaxFrontShare = EbdMaxFrontShare;
        C.Ebd.ReferenceShare = EbdReferenceShare;
        break;
    }
    case ETourVehicleId::MercedesAmgGt3Evo:
    {
        using namespace Constants::MercedesAmg;
        C.Hardware.Front.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Rear.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Front.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Rear.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Front.Disc.OuterRadiusM = FrontDiscRadiusM;
        C.Hardware.Rear.Disc.OuterRadiusM = RearDiscRadiusM;
        C.Hardware.Front.Pad.MuOptimal = FrontPadMuOptimal;
        C.Hardware.Rear.Pad.MuOptimal = RearPadMuOptimal;
        C.Hardware.Front.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Rear.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Front.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Rear.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Front.Caliper.PadMeanRadiusM = FrontPadMeanRadiusM;
        C.Hardware.Rear.Caliper.PadMeanRadiusM = RearPadMeanRadiusM;
        C.Hardware.Front.Caliper.PistonDiameterM = FrontPistonDiameterM;
        C.Hardware.Rear.Caliper.PistonDiameterM = RearPistonDiameterM;
        C.Hardware.Front.WheelRadiusM = WheelRadiusM;
        C.Hardware.Rear.WheelRadiusM = WheelRadiusM;
        C.Hardware.Master.MaxLinePressureBar = MasterMaxPressureBar;
        C.Hardware.Master.AttackTauS = BrakeAttackTauS;
        C.Hardware.Master.ReleaseTauS = BrakeReleaseTauS;
        C.Pedal.KeyboardAttackPerS = KeyboardBrakeAttackPerS;
        C.Pedal.KeyboardReleasePerS = KeyboardBrakeReleasePerS;
        C.Pedal.AnalogAttackPerS = AnalogBrakeAttackPerS;
        C.Abs.ApplyRatePerS = AbsApplyRatePerS;
        C.Abs.ReleaseRatePerS = AbsReleaseRatePerS;
        C.Abs.TargetSlip = AbsTargetSlip;
        C.Abs.LowSlip = AbsLowSlip;
        C.Abs.HighSlip = AbsHighSlip;
        C.Abs.FeedForwardGain = AbsFeedForwardGain;
        C.Abs.LateralSlipPenalty = AbsLateralSlipPenalty;
        C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
        C.Abs.BaseLowSlip = C.Abs.LowSlip;
        C.Abs.BaseHighSlip = C.Abs.HighSlip;
        C.Abs.BaseApplyRatePerS = C.Abs.ApplyRatePerS;
        C.Abs.BaseReleaseRatePerS = C.Abs.ReleaseRatePerS;
        C.Abs.BaseFeedbackGain = C.Abs.FeedbackGain;
        C.Abs.BaseLateralSlipPenalty = C.Abs.LateralSlipPenalty;
        C.Ebd.BaseFrontShare = EbdBaseFrontShare;
        C.Ebd.MinFrontShare = EbdMinFrontShare;
        C.Ebd.MaxFrontShare = EbdMaxFrontShare;
        C.Ebd.ReferenceShare = EbdReferenceShare;
        break;
    }
    case ETourVehicleId::BmwM4Gt3:
    {
        using namespace Constants::BmwM4;
        C.Hardware.Front.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Rear.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Front.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Rear.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Front.Disc.OuterRadiusM = FrontDiscRadiusM;
        C.Hardware.Rear.Disc.OuterRadiusM = RearDiscRadiusM;
        C.Hardware.Front.Pad.MuOptimal = FrontPadMuOptimal;
        C.Hardware.Rear.Pad.MuOptimal = RearPadMuOptimal;
        C.Hardware.Front.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Rear.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Front.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Rear.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Front.Caliper.PadMeanRadiusM = FrontPadMeanRadiusM;
        C.Hardware.Rear.Caliper.PadMeanRadiusM = RearPadMeanRadiusM;
        C.Hardware.Front.Caliper.PistonDiameterM = FrontPistonDiameterM;
        C.Hardware.Rear.Caliper.PistonDiameterM = RearPistonDiameterM;
        C.Hardware.Front.WheelRadiusM = WheelRadiusM;
        C.Hardware.Rear.WheelRadiusM = WheelRadiusM;
        C.Hardware.Master.MaxLinePressureBar = MasterMaxPressureBar;
        C.Hardware.Master.AttackTauS = BrakeAttackTauS;
        C.Hardware.Master.ReleaseTauS = BrakeReleaseTauS;
        C.Pedal.KeyboardAttackPerS = KeyboardBrakeAttackPerS;
        C.Pedal.KeyboardReleasePerS = KeyboardBrakeReleasePerS;
        C.Pedal.AnalogAttackPerS = AnalogBrakeAttackPerS;
        C.Abs.ApplyRatePerS = AbsApplyRatePerS;
        C.Abs.ReleaseRatePerS = AbsReleaseRatePerS;
        C.Abs.TargetSlip = AbsTargetSlip;
        C.Abs.LowSlip = AbsLowSlip;
        C.Abs.HighSlip = AbsHighSlip;
        C.Abs.FeedForwardGain = AbsFeedForwardGain;
        C.Abs.LateralSlipPenalty = AbsLateralSlipPenalty;
        C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
        C.Abs.BaseLowSlip = C.Abs.LowSlip;
        C.Abs.BaseHighSlip = C.Abs.HighSlip;
        C.Abs.BaseApplyRatePerS = C.Abs.ApplyRatePerS;
        C.Abs.BaseReleaseRatePerS = C.Abs.ReleaseRatePerS;
        C.Abs.BaseFeedbackGain = C.Abs.FeedbackGain;
        C.Abs.BaseLateralSlipPenalty = C.Abs.LateralSlipPenalty;
        C.Ebd.BaseFrontShare = EbdBaseFrontShare;
        C.Ebd.MinFrontShare = EbdMinFrontShare;
        C.Ebd.MaxFrontShare = EbdMaxFrontShare;
        C.Ebd.ReferenceShare = EbdReferenceShare;
        break;
    }
    case ETourVehicleId::McLaren720SGt3:
    {
        using namespace Constants::McLaren720S;
        C.Hardware.Front.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Rear.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Front.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Rear.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Front.Disc.OuterRadiusM = FrontDiscRadiusM;
        C.Hardware.Rear.Disc.OuterRadiusM = RearDiscRadiusM;
        C.Hardware.Front.Pad.MuOptimal = FrontPadMuOptimal;
        C.Hardware.Rear.Pad.MuOptimal = RearPadMuOptimal;
        C.Hardware.Front.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Rear.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Front.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Rear.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Front.Caliper.PadMeanRadiusM = FrontPadMeanRadiusM;
        C.Hardware.Rear.Caliper.PadMeanRadiusM = RearPadMeanRadiusM;
        C.Hardware.Front.Caliper.PistonDiameterM = FrontPistonDiameterM;
        C.Hardware.Rear.Caliper.PistonDiameterM = RearPistonDiameterM;
        C.Hardware.Front.WheelRadiusM = WheelRadiusM;
        C.Hardware.Rear.WheelRadiusM = WheelRadiusM;
        C.Hardware.Master.MaxLinePressureBar = MasterMaxPressureBar;
        C.Hardware.Master.AttackTauS = BrakeAttackTauS;
        C.Hardware.Master.ReleaseTauS = BrakeReleaseTauS;
        C.Pedal.KeyboardAttackPerS = KeyboardBrakeAttackPerS;
        C.Pedal.KeyboardReleasePerS = KeyboardBrakeReleasePerS;
        C.Pedal.AnalogAttackPerS = AnalogBrakeAttackPerS;
        C.Abs.ApplyRatePerS = AbsApplyRatePerS;
        C.Abs.ReleaseRatePerS = AbsReleaseRatePerS;
        C.Abs.TargetSlip = AbsTargetSlip;
        C.Abs.LowSlip = AbsLowSlip;
        C.Abs.HighSlip = AbsHighSlip;
        C.Abs.FeedForwardGain = AbsFeedForwardGain;
        C.Abs.LateralSlipPenalty = AbsLateralSlipPenalty;
        C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
        C.Abs.BaseLowSlip = C.Abs.LowSlip;
        C.Abs.BaseHighSlip = C.Abs.HighSlip;
        C.Abs.BaseApplyRatePerS = C.Abs.ApplyRatePerS;
        C.Abs.BaseReleaseRatePerS = C.Abs.ReleaseRatePerS;
        C.Abs.BaseFeedbackGain = C.Abs.FeedbackGain;
        C.Abs.BaseLateralSlipPenalty = C.Abs.LateralSlipPenalty;
        C.Ebd.BaseFrontShare = EbdBaseFrontShare;
        C.Ebd.MinFrontShare = EbdMinFrontShare;
        C.Ebd.MaxFrontShare = EbdMaxFrontShare;
        C.Ebd.ReferenceShare = EbdReferenceShare;
        break;
    }
    case ETourVehicleId::HuracanGt3:
    default:
    {
        using namespace Constants::HuracanGt3;
        C.Hardware.Front.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Rear.Disc.DensityKgM3 = CastIronDensityKgM3;
        C.Hardware.Front.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Rear.Disc.SpecificHeatJPerKgK = CastIronCpJPerKgK;
        C.Hardware.Front.Disc.OuterRadiusM = FrontDiscRadiusM;
        C.Hardware.Rear.Disc.OuterRadiusM = RearDiscRadiusM;
        C.Hardware.Front.Pad.MuOptimal = FrontPadMuOptimal;
        C.Hardware.Rear.Pad.MuOptimal = RearPadMuOptimal;
        C.Hardware.Front.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Rear.Pad.ColdFraction = PadColdFraction;
        C.Hardware.Front.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Rear.Pad.OptimalLowC = PadOptimalLowC;
        C.Hardware.Front.Caliper.PadMeanRadiusM = FrontPadMeanRadiusM;
        C.Hardware.Rear.Caliper.PadMeanRadiusM = RearPadMeanRadiusM;
        C.Hardware.Front.Caliper.PistonDiameterM = FrontPistonDiameterM;
        C.Hardware.Rear.Caliper.PistonDiameterM = RearPistonDiameterM;
        C.Hardware.Front.WheelRadiusM = WheelRadiusM;
        C.Hardware.Rear.WheelRadiusM = WheelRadiusM;
        C.Hardware.Master.MaxLinePressureBar = MasterMaxPressureBar;
        C.Hardware.Master.AttackTauS = BrakeAttackTauS;
        C.Hardware.Master.ReleaseTauS = BrakeReleaseTauS;
        C.Pedal.KeyboardAttackPerS = KeyboardBrakeAttackPerS;
        C.Pedal.KeyboardReleasePerS = KeyboardBrakeReleasePerS;
        C.Pedal.AnalogAttackPerS = AnalogBrakeAttackPerS;
        C.Abs.ApplyRatePerS = AbsApplyRatePerS;
        C.Abs.ReleaseRatePerS = AbsReleaseRatePerS;
        C.Abs.TargetSlip = AbsTargetSlip;
        C.Abs.LowSlip = AbsLowSlip;
        C.Abs.HighSlip = AbsHighSlip;
        C.Abs.FeedForwardGain = AbsFeedForwardGain;
        C.Abs.LateralSlipPenalty = AbsLateralSlipPenalty;
        C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
        C.Abs.BaseLowSlip = C.Abs.LowSlip;
        C.Abs.BaseHighSlip = C.Abs.HighSlip;
        C.Abs.BaseApplyRatePerS = C.Abs.ApplyRatePerS;
        C.Abs.BaseReleaseRatePerS = C.Abs.ReleaseRatePerS;
        C.Abs.BaseFeedbackGain = C.Abs.FeedbackGain;
        C.Abs.BaseLateralSlipPenalty = C.Abs.LateralSlipPenalty;
        C.Ebd.BaseFrontShare = EbdBaseFrontShare;
        C.Ebd.MinFrontShare = EbdMinFrontShare;
        C.Ebd.MaxFrontShare = EbdMaxFrontShare;
        C.Ebd.ReferenceShare = EbdReferenceShare;
        break;
    }
    }
    // P1-9: Synchronize master cylinder front share and EBD bounds with each GT3's
    // per-vehicle Ebd configuration so non-EBD / direct EvaluateCorner paths use
    // authentic vehicle bias (57.5%..64.5%) instead of stale 66.8%.
    C.Hardware.Master.FrontShare = C.Ebd.BaseFrontShare;
    C.Hardware.Master.EbdMinShare = C.Ebd.MinFrontShare;
    C.Hardware.Master.EbdMaxShare = C.Ebd.MaxFrontShare;
    return C;
}

FControllerConfig FControllerConfig::Road()
{
    FControllerConfig C = GT3Race();
    C.Hardware = TourBrakeHardware::FPackageSpec::RoadCarbonCeramic();
    C.Thermal = TourBrakeThermal::FTuning::RoadCarbonCeramic();
    C.Abs.TargetSlip = .105;
    C.Abs.LowSlip = .085;
    C.Abs.HighSlip = .150;
    C.Abs.BaseTargetSlip = C.Abs.TargetSlip;
    C.Abs.BaseLowSlip = C.Abs.LowSlip;
    C.Abs.BaseHighSlip = C.Abs.HighSlip;
    C.Ebd.BaseFrontShare = .643;
    C.Pedal.bBrakeAssist = true;
    return C;
}

FControllerConfig FControllerConfig::Compat()
{
    FControllerConfig C = Road();
    C.Hardware = TourBrakeHardware::FPackageSpec::CompatLegacy();
    C.Abs.bEnabled = false;
    C.Ebd.bEnabled = false;
    C.Regen.bEnabled = false;
    C.Pedal.bProgressiveDigital = false;
    C.Pedal.bBrakeAssist = false;
    C.bEnableThermal = false;
    return C;
}

void ResetState(FControllerState& State, const FControllerConfig& Config, double InitialTempC)
{
    State = FControllerState{};
    State.Pedal.RawPedal = 0.;
    State.Pedal.EffectivePedal = 0.;
    State.Pedal.PreviousRaw = 0.;
    State.Pedal.AssistScale = 1.;
    State.Pedal.bInitialized = true;
    for (int32 I = 0; I < 4; ++I)
    {
        State.Abs[I] = FAbsWheelState{};
        State.Abs[I].Scale = 1.;
        State.Abs[I].TargetSlip = Config.Abs.TargetSlip;
        State.Abs[I].FeedForward = 1.;
        State.Abs[I].bInitialized = true;
        const bool bFront = I < 2;
        const TourBrakeThermal::FTuning T = TourBrakeThermal::TuningForCorner(
            bFront ? Config.Hardware.Front : Config.Hardware.Rear, Config.Thermal, bFront);
        TourBrakeThermal::ResetState(State.Thermal[I], T);
        const double Init = FMath::IsFinite(InitialTempC) && InitialTempC > 0.
            ? FMath::Clamp(InitialTempC, T.MinC, T.MaxC) : T.InitialC;
        State.Thermal[I].DiscSurfaceC = Init;
        State.Thermal[I].DiscBulkC = Init;
        State.Thermal[I].PadC = Init;
        State.Thermal[I].CaliperC = Init;
        State.Thermal[I].FluidC = Init;
        State.Thermal[I].PeakSurfaceC = Init;
        State.Thermal[I].PeakBulkC = Init;
        State.Thermal[I].PeakPadC = Init;
        State.Thermal[I].PeakFluidC = Init;
        State.WetFilm[I].Reset();
    }
    State.Ebd.FrontShare = Config.Ebd.BaseFrontShare;
    State.Ebd.FrontLeftTrim = 0.;
    State.Ebd.RearLeftTrim = 0.;
    State.Ebd.bInitialized = true;
    State.RegenBlend.Handoff = Config.Regen.bEnabled ? 0. : 1.;
    State.RegenBlend.BlendScale = Config.Regen.bEnabled ? 0. : 1.;
    State.RegenBlend.bInitialized = true;
    State.Time = 0.;
    State.bInitialized = true;
}

double MapPedal(double RawPedal, const FPedalConfig& Pedal)
{
    const double Raw = Clamp(RawPedal, 0., 1.);
    if (Raw <= 1e-5) return 0.;
    if (Raw >= 1. - 1e-5) return 1.;
    const double Dead = FMath::Clamp(FiniteOr(Pedal.AnalogDeadzone, .04), 0., .35);
    if (Raw <= Dead) return 0.;
    const double X = (Raw - Dead) / FMath::Max(.05, 1. - Dead);
    const double Exp = FMath::Clamp(FiniteOr(Pedal.AnalogExponent, 1.), .4, 3.);
    return FMath::Clamp(FMath::Pow(X, Exp), 0., 1.);
}

double TargetSlipForWheel(const FAbsConfig& Abs, double SpeedMps, double LateralUtilization,
    double SplitMuDelta)
{
    double Target = Abs.TargetSlip;
    if (SpeedMps > 40. && Abs.HighSpeedRefMps > 40.)
    {
        const double F = FMath::Clamp((SpeedMps - 40.) / (Abs.HighSpeedRefMps - 40.), 0., 1.);
        Target -= FMath::Max(0., Abs.HighSpeedSlipReduction) * F;
    }
    // P2 fix: LateralSlipPenalty is a fractional reduction (not an absolute slip
    // subtraction), preventing GT3 TargetSlip (0.071) from slamming into the 0.035
    // floor at just 14.4% lateral utilization.
    const double LatPenaltyFrac = FMath::Clamp(Abs.LateralSlipPenalty, 0., 0.60) *
        FMath::Clamp(LateralUtilization, 0., 1.);
    Target *= (1. - LatPenaltyFrac);
    Target += FMath::Clamp(SplitMuDelta, -.03, .03);
    return FMath::Clamp(Target, Constants::AbsMinTargetSlipFloor, Constants::AbsMaxTargetSlipCeiling);
}

double TargetSlipForWheelYaw(const FAbsConfig& Abs, int32 WheelIndex, double SpeedMps,
    double LateralUtilization, double SplitMuDelta, double SteeringRad, double YawRateRadS,
    double SideslipRad)
{
    double Target = TargetSlipForWheel(Abs, SpeedMps, LateralUtilization, SplitMuDelta);
    const double Steer = FiniteOr(SteeringRad, 0.);
    const double Yaw = FiniteOr(YawRateRadS, 0.);
    const double Beta = FiniteOr(SideslipRad, 0.);
    const double AbsSteer = FMath::Abs(Steer);
    const double AbsYaw = FMath::Abs(Yaw);
    const double AbsBeta = FMath::Abs(Beta);
    if (AbsSteer <= Constants::AbsYawSteerThresholdRad && AbsYaw <= 0.05 && AbsBeta <= Constants::AbsYawSideslipGuardRad)
        return Target;

    // Positive Steer/Yaw = right turn -> Left wheels (0=FL, 2=RL) are OUTSIDE; Right wheels (1=FR, 3=RR) are INSIDE.
    const double TurnSign = (AbsYaw > 0.05) ? FMath::Sign(Yaw) : FMath::Sign(Steer);
    const bool bFront = WheelIndex < 2;
    const bool bLeft = (WheelIndex % 2) == 0;
    const bool bIsOutside = (TurnSign > 0.) ? bLeft : !bLeft;
    const double CornerAuth = FMath::Clamp(
        FMath::Max(AbsYaw / Constants::AbsYawRateRefRadS,
            (AbsSteer - Constants::AbsYawSteerThresholdRad) / 0.12),
        0., 1.);
    const double OversteerFrac = FMath::Clamp(
        (AbsBeta - Constants::AbsYawSideslipGuardRad) /
        FMath::Max(0.01, Constants::AbsYawSideslipFullRad - Constants::AbsYawSideslipGuardRad),
        0., 1.);

    double YawScale = 1.0;
    if (bFront && bIsOutside)
    {
        // Protect heavily loaded outside front tire from understeer washout.
        YawScale -= Constants::AbsYawOutsideFrontTightenFrac * CornerAuth;
    }
    else if (!bIsOutside)
    {
        // Allow progressive inside-wheel slip during controlled trail-braking
        // (suppressed smoothly as sideslip approaches oversteer guard).
        const double Bonus = bFront ? Constants::AbsYawInsideFrontTrailBonusFrac
                                    : Constants::AbsYawInsideRearTrailBonusFrac;
        YawScale += Bonus * CornerAuth * (1. - OversteerFrac);
    }
    if (!bFront && OversteerFrac > 0.)
    {
        // Tighten rear-axle ABS target slip under high sideslip to prevent trail-brake spin.
        YawScale -= Constants::AbsYawOversteerRearTightenFrac * OversteerFrac;
    }
    return FMath::Clamp(Target * YawScale, Constants::AbsMinTargetSlipFloor, Constants::AbsMaxTargetSlipCeiling);
}

FControllerOutput Step(FControllerState& State, const FControllerConfig& Config,
    const FControllerInput& In)
{
    FControllerOutput Out;
    if (!FMath::IsFinite(In.Dt) || !(In.Dt > 0.)) return Out;
    if (!State.bInitialized) ResetState(State, Config);
    const double Dt = In.Dt;
    const double Speed = FMath::Max(0., FiniteOr(In.SpeedMps, 0.));
    const double Radius = FMath::Clamp(FiniteOr(In.WheelRadiusM, .35), .05, 2.);
    const double Raw = FMath::IsFinite(In.Pedal) ? FMath::Clamp(In.Pedal, 0., 1.) : 0.;
    State.Time += Dt;

    // --- Pedal mapping, progressive digital/keyboard ramp and brake assist --
    const bool bDigital = Raw <= 1e-4 || Raw >= 1. - 1e-4;
    double Target = MapPedal(Raw, Config.Pedal);
    if (bDigital && !Config.Pedal.bProgressiveDigital) Target = Raw;
    const double RiseRate = Dt > 1e-6 ? (Raw - State.Pedal.PreviousRaw) / Dt : 0.;
    if (Config.Pedal.bBrakeAssist)
    {
        if (!State.Pedal.bAssistActive)
        {
            const bool bFast = (Raw - State.Pedal.PreviousRaw) >= .15 ||
                RiseRate >= Config.Pedal.AssistPressRatePerS;
            if (Raw >= Config.Pedal.AssistPressThreshold && bFast)
                State.Pedal.bAssistActive = true;
        }
        else if (Raw < Config.Pedal.AssistReleaseThreshold)
        {
            State.Pedal.bAssistActive = false;
        }
        if (State.Pedal.bAssistActive)
            Target = FMath::Max(Target, FMath::Clamp(Config.Pedal.AssistTargetPedal, 0., 1.));
    }
    else State.Pedal.bAssistActive = false;

    const double Attack = bDigital ? Config.Pedal.KeyboardAttackPerS : Config.Pedal.AnalogAttackPerS;
    const double Release = bDigital ? Config.Pedal.KeyboardReleasePerS : Config.Pedal.AnalogReleasePerS;
    const double Delta = Target - State.Pedal.EffectivePedal;
    const double Rate = Delta >= 0. ? Attack : Release;
    const double MaxStep = FMath::Max(0., Rate) * Dt;
    State.Pedal.EffectivePedal = FMath::Clamp(State.Pedal.EffectivePedal +
        FMath::Clamp(Delta, -MaxStep, MaxStep), 0., 1.);
    if (FMath::Abs(Target - State.Pedal.EffectivePedal) < 1e-7)
        State.Pedal.EffectivePedal = Target;
    State.Pedal.RawPedal = Raw;
    State.Pedal.PreviousRaw = Raw;
    State.Pedal.bDigital = bDigital;
    const double PedalEff = State.Pedal.EffectivePedal;
    Out.RawPedal = Raw;
    Out.EffectivePedal = PedalEff;
    Out.bBrakeAssistActive = State.Pedal.bAssistActive;
    Out.bDigitalInput = bDigital;

    // --- EBD dynamic brake balance -----------------------------------------
    if (Config.Ebd.bEnabled)
    {
        double TotalLoad = 0., FrontLoad = 0., TotalCap = 0., FrontCap = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const double Load = FMath::Max(0., FiniteOr(In.TireLoadN[I], 0.));
            const double Cap = FMath::Max(0., FiniteOr(In.TireCapacityN[I], 0.));
            TotalLoad += Load;
            TotalCap += Cap;
            if (I < 2) { FrontLoad += Load; FrontCap += Cap; }
        }
        double Want = Config.Ebd.BaseFrontShare;
        if (TotalCap > 1.) Want = FrontCap / TotalCap;
        else if (TotalLoad > 1.)
        {
            const double LoadShare = FrontLoad / TotalLoad;
            Want = Config.Ebd.BaseFrontShare +
                Config.Ebd.LoadTransferGain * (LoadShare - Config.Ebd.ReferenceShare);
        }
        Want = FMath::Clamp(Want, Config.Ebd.MinFrontShare, Config.Ebd.MaxFrontShare);
        const double Cur = State.Ebd.bInitialized ? State.Ebd.FrontShare : Config.Ebd.BaseFrontShare;
        const double Step = FMath::Max(0., Config.Ebd.SlewRatePerS) * Dt;
        State.Ebd.FrontShare = FMath::Clamp(Cur + FMath::Clamp(Want - Cur, -Step, Step),
            Config.Ebd.MinFrontShare, Config.Ebd.MaxFrontShare);
        State.Ebd.bInitialized = true;
    }
    else
    {
        State.Ebd.FrontShare = FMath::Clamp(Config.Ebd.BaseFrontShare, .3, .85);
        State.Ebd.bInitialized = true;
    }
    Out.EbdFrontShare = State.Ebd.FrontShare;
    Out.AbsLevel = int32(Config.Abs.Mode);
    Out.AbsEnabled = (Config.Abs.bEnabled && Config.Abs.Mode != EAbsMode::Off) ? 1 : 0;
    Out.AbsMode = Out.AbsEnabled;
    Out.EbdEnabled = Config.Ebd.bEnabled ? 1 : 0;
    Out.EbdBaseShare = Config.Ebd.BaseFrontShare;

    // Step 3/4 per-wheel EBD: left/right trim inside each axle from relative
    // tire capacity (load * surface μ) AND thermal-hydraulic fade headroom.
    // With equal left/right capacities and temperatures the trim is zero.
    double EbdTrim[4] = {1., 1., 1., 1.};
    double CornerFade[4] = {1., 1., 1., 1.};
    for (int32 I = 0; I < 4; ++I)
    {
        const bool bFront = I < 2;
        const TourBrakeHardware::FBrakeCornerSpec& Corner = bFront ? Config.Hardware.Front : Config.Hardware.Rear;
        const TourBrakeThermal::FTuning& Tuning = TourBrakeThermal::TuningForCorner(Corner, Config.Thermal, bFront);
        const TourBrakeThermal::FOutput TPre = TourBrakeThermal::Describe(State.Thermal[I], Corner, Config.Hardware.Fluid, Tuning);
        CornerFade[I] = FMath::Clamp(TPre.CombinedFade * TPre.FluidPressureScale, .25, 1.);
    }
    if (Config.Ebd.bEnabled && Config.Ebd.bPerWheel)
    {
        const double Slew = FMath::Max(0., Config.Ebd.LeftRightSlewPerS) * Dt;
        const double MaxTrim = FMath::Clamp(Config.Ebd.MaxLeftRightTrim, 0., .45);
        for (int32 Axle = 0; Axle < 2; ++Axle)
        {
            const int32 L = Axle * 2, R = L + 1;
            const double CapL = FMath::Max(1., FiniteOr(In.TireCapacityN[L], 0.)) *
                Clamp(In.SurfaceMuScale[L], .2, 1.5) * CornerFade[L];
            const double CapR = FMath::Max(1., FiniteOr(In.TireCapacityN[R], 0.)) *
                Clamp(In.SurfaceMuScale[R], .2, 1.5) * CornerFade[R];
            const double Diff = (CapL - CapR) / FMath::Max(1., CapL + CapR);
            const double Want = FMath::Clamp(Diff * Config.Ebd.LeftRightGain, -MaxTrim, MaxTrim);
            double& Trim = Axle == 0 ? State.Ebd.FrontLeftTrim : State.Ebd.RearLeftTrim;
            Trim = FMath::Clamp(Trim + FMath::Clamp(Want - Trim, -Slew, Slew), -MaxTrim, MaxTrim);
            EbdTrim[L] = 1. + Trim;
            EbdTrim[R] = 1. - Trim;
        }
    }
    else
    {
        State.Ebd.FrontLeftTrim = 0.;
        State.Ebd.RearLeftTrim = 0.;
    }
    Out.EbdFrontLeftTrim = State.Ebd.FrontLeftTrim;
    Out.EbdRearLeftTrim = State.Ebd.RearLeftTrim;

    // --- Regen low-speed handoff -------------------------------------------
    if (Config.Regen.bEnabled)
    {
        const double Start = FMath::Max(0., Config.Regen.HandoffStartMps);
        const double End = FMath::Max(Start + .1, Config.Regen.HandoffEndMps);
        const double TargetHandoff = SmoothStep01((Speed - Start) / (End - Start));
        const double Tau = FMath::Max(0., Config.Regen.SmoothTauS);
        const double Alpha = Tau > 1e-6 ? 1. - FMath::Exp(-Dt / Tau) : 1.;
        State.RegenBlend.Handoff += (TargetHandoff - State.RegenBlend.Handoff) * Alpha;
        State.RegenBlend.Handoff = FMath::Clamp(State.RegenBlend.Handoff, 0., 1.);
        State.RegenBlend.BlendScale = State.RegenBlend.Handoff;
    }
    else
    {
        State.RegenBlend.Handoff = 1.;
        State.RegenBlend.BlendScale = 1.;
    }
    State.RegenBlend.bInitialized = true;
    Out.RegenBlendScale = Config.Regen.bEnabled ? State.RegenBlend.BlendScale : 0.;

    // --- Per-wheel brake/ABS/thermal ---------------------------------------
    const TourBrakeThermal::FTuning FrontTuning = TourBrakeThermal::TuningForCorner(
        Config.Hardware.Front, Config.Thermal, true);
    const TourBrakeThermal::FTuning RearTuning = TourBrakeThermal::TuningForCorner(
        Config.Hardware.Rear, Config.Thermal, false);
    const double Handbrake = Clamp(In.Handbrake, 0., 1.);
    double MinFade = 1.;
    for (int32 I = 0; I < 4; ++I)
    {
        const bool bFront = I < 2;
        const TourBrakeHardware::FBrakeCornerSpec& Corner = bFront ? Config.Hardware.Front : Config.Hardware.Rear;
        const TourBrakeThermal::FTuning& Tuning = bFront ? FrontTuning : RearTuning;
        TourBrakeThermal::FState& Ther = State.Thermal[I];
        FAbsWheelState& Abs = State.Abs[I];

        const TourBrakeHardware::FThermalContext Ctx{Ther.PadC, Ther.DiscSurfaceC, Ther.FluidC};
        const TourBrakeHardware::FCornerHydraulics Hyd = TourBrakeHardware::EvaluateCorner(
            Config.Hardware, bFront, PedalEff, State.Ebd.FrontShare, 1., Ctx);

        const double WheelSpeed = FMath::IsFinite(In.WheelSpeedMps[I]) && In.WheelSpeedMps[I] >= 0.
            ? In.WheelSpeedMps[I] : Speed;
        const double AbsWheelSpeed = FMath::Abs(WheelSpeed);
        const double WetBiteScale = TourBrakeHardware::StepDiscWetFilm(
            State.WetFilm[I], Corner.Disc.Material, In.WaterSprayFactor[I],
            Ther.DiscSurfaceC, Hyd.LinePressureBar * EbdTrim[I], AbsWheelSpeed, Dt);
        const double CapN = FMath::Max(0., FiniteOr(In.TireCapacityN[I], 0.));
        const double CapTorque = CapN > 0. ? CapN * Radius : 1.e9;
        // Step 4 thermal-hydraulic ESC arbitration: scale ESC brake demand by
        // corner thermal-hydraulic headroom so faded corners do not over-demand.
        const double ThermalArb = CornerFade[I];
        const double Esc = FMath::Clamp(FiniteOr(In.EscTorqueDeltaNm[I], 0.) * ThermalArb,
            -FMath::Max(0., Config.MaxEscDeltaNm), FMath::Max(0., Config.MaxEscDeltaNm));
        const double HydTorqueWithWet = (WetBiteScale < 1.0 - 1.e-9)
            ? (Hyd.TorqueAtPressureNm * WetBiteScale)
            : Hyd.TorqueAtPressureNm;
        const double RequestTotal = FMath::Max(0., HydTorqueWithWet * EbdTrim[I] + Esc);

        // Step 4 / P2 active Hall-effect 48-tooth period-capture sensor model
        // (dv = v^2 * dt_clock / ToothArcM clamped to [0.02, 0.25] m/s, plus 200 Hz ECU cadence).
        ++Abs.SensorTick;
        if (!Abs.bInitialized)
        {
            Abs.SensorQuantizedSpeedMps = AbsWheelSpeed;
            Abs.PrevSensorSpeedMps = AbsWheelSpeed;
            Abs.FilteredWheelDecelMps2 = 0.;
        }
        const double ToothArcM = (2. * UE_DOUBLE_PI * Radius) / FMath::Max(4., double(Config.Abs.SensorTeeth));
        const double PeriodCaptureStepMps = FMath::Clamp(
            (AbsWheelSpeed * AbsWheelSpeed * Constants::AbsSensorClockResolutionS) / FMath::Max(1e-4, ToothArcM),
            Constants::AbsSensorMinQuantMps, Constants::AbsSensorMaxQuantMps);
        if (Config.Abs.bEnableSensorModel && Config.Abs.SensorTeeth > 4 && Config.Abs.SensorPeriodS > 1e-4)
        {
            Abs.SensorTimerS += Dt;
            if (!Abs.bInitialized || Abs.SensorTimerS >= Config.Abs.SensorPeriodS)
            {
                const double Elapsed = FMath::Max(Dt, Abs.SensorTimerS);
                Abs.SensorTimerS = FMath::Fmod(Abs.SensorTimerS, Config.Abs.SensorPeriodS);
                double QSpeed = FMath::RoundToDouble(AbsWheelSpeed / PeriodCaptureStepMps) * PeriodCaptureStepMps;
                if (Config.Abs.SensorNoiseSigma > 1e-9)
                {
                    const uint32 H = (Abs.SensorTick * 2654435761u) ^ (uint32(I + 1) * 2246822519u);
                    const double U = (double(H & 0xFFFFu) / 32767.5) - 1.0;
                    QSpeed = FMath::Max(0., QSpeed + U * Config.Abs.SensorNoiseSigma);
                }
                const double InstDecel = FMath::Clamp((Abs.PrevSensorSpeedMps - QSpeed) / Elapsed, -60., 120.);
                const double DecelAlpha = 1. - FMath::Exp(-Elapsed / .012);
                Abs.FilteredWheelDecelMps2 += (InstDecel - Abs.FilteredWheelDecelMps2) * DecelAlpha;
                Abs.PrevSensorSpeedMps = QSpeed;
                Abs.SensorQuantizedSpeedMps = QSpeed;
            }
        }
        else
        {
            const double InstDecel = FMath::Clamp((Abs.PrevSensorSpeedMps - AbsWheelSpeed) / FMath::Max(Dt, 1e-5), -60., 120.);
            const double DecelAlpha = 1. - FMath::Exp(-Dt / .012);
            Abs.FilteredWheelDecelMps2 += (InstDecel - Abs.FilteredWheelDecelMps2) * DecelAlpha;
            Abs.PrevSensorSpeedMps = AbsWheelSpeed;
            Abs.SensorQuantizedSpeedMps = AbsWheelSpeed;
        }

        // P2 non-omniscient slip measurement: derived purely from wheel-speed
        // tone-ring sensor & measured wheel slip (zero CapTorque peeking).
        double Measured = FMath::Clamp(-FiniteOr(In.SlipRatio[I], 0.), 0., 2.);
        if (Config.Abs.bEnableSensorModel && Config.Abs.bUseWheelSlipSensor && Speed > Config.Abs.MinSpeedMps)
        {
            const double SpeedDiffSlip = FMath::Clamp((Speed - Abs.SensorQuantizedSpeedMps) / FMath::Max(Speed, 2.0), 0., 1.5);
            const double SlipQuantum = PeriodCaptureStepMps / FMath::Max(Speed, 2.0);
            const double QuantRawSlip = SlipQuantum > 1e-6
                ? FMath::RoundToDouble(Measured / SlipQuantum) * SlipQuantum
                : Measured;
            Measured = FMath::Max(SpeedDiffSlip, QuantRawSlip);
        }
        const double Lateral = FMath::Clamp(FiniteOr(In.LateralUtilization[I], 0.), 0., 1.);
        const double SplitDelta = Config.Abs.SplitMuGain *
            (FMath::Clamp(FiniteOr(In.SurfaceMuScale[I], 1.), .2, 1.5) - 1.);
        const double TargetSlip = TargetSlipForWheelYaw(Config.Abs, I, Speed, Lateral, SplitDelta,
            In.SteeringRad, In.YawRateRadS, In.SideslipRad);
        const double BaseTargetSafe = FMath::Max(.02, Config.Abs.TargetSlip);
        const double EffLowSlip = FMath::Clamp(TargetSlip * (Config.Abs.LowSlip / BaseTargetSafe), .015, TargetSlip * .96);
        const double EffHighSlip = FMath::Clamp(TargetSlip * (Config.Abs.HighSlip / BaseTargetSafe), TargetSlip * 1.08, .22);

        const bool bEscDemand = Config.Abs.bAllowEscWithoutPedal && FMath::Abs(Esc) > 1.;
        const bool bAbsAllowed = Config.Abs.bEnabled && Config.Abs.Mode != EAbsMode::Off &&
            !In.bThresholdMode && In.bAbsEnabled[I] && Speed >= Config.Abs.MinSpeedMps &&
            (PedalEff > .01 || bEscDemand) && RequestTotal > 1.;
        double Scale = 1.;
        bool bActive = false;
        bool bLocked = false;
        if (bAbsAllowed)
        {
            const double Old = Abs.bInitialized ? FMath::Clamp(Abs.Scale, Config.Abs.MinScale, 1.) : 1.;
            if (!Abs.bSlipInitialized)
            {
                Abs.FilteredSlip = Measured;
                Abs.PrevFilteredSlip = Measured;
                Abs.bSlipInitialized = true;
                Abs.LastFlipScale = Old;
            }
            else
            {
                Abs.PrevFilteredSlip = Abs.FilteredSlip;
                const double SlipAlpha = 1. - FMath::Exp(-Dt / Constants::AbsSlipFilterTauS);
                Abs.FilteredSlip += (Measured - Abs.FilteredSlip) * SlipAlpha;
            }
            const double SlipRatePerS = FMath::Clamp((Abs.FilteredSlip - Abs.PrevFilteredSlip) / FMath::Max(Dt, 1e-5), -20., 40.);
            // Phase-lead slip predictor: anticipates imminent lockup from slip rate
            // without ever reading ground-truth TireCapacityN / CapTorque.
            const double PredSlip = Abs.FilteredSlip + Constants::AbsSlipRateLeadS * FMath::Max(0., SlipRatePerS);
            const bool bExcessDecel = Abs.FilteredWheelDecelMps2 > Constants::AbsDumpWheelDecelMps2 &&
                (Abs.FilteredSlip > EffLowSlip || Measured > EffLowSlip) && SlipRatePerS > 0.05;
            // Fast low-speed emergency dump bypass on raw Measured > EffHighSlip prevents
            // sudden low-inertia lockup as vehicle speed approaches zero.
            const bool bEmergencyHighSlip = Measured > EffHighSlip && (SlipRatePerS > -0.25 || Measured > EffHighSlip * 1.25);

            // 3-state Bosch M5 solenoid pressure regulator: Dump (2) / Hold (1) / Apply (0).
            int32 DesiredValve = 1;
            double NewScale = Old;
            const bool bNeedDump = bEmergencyHighSlip ||
                (Abs.FilteredSlip > EffHighSlip && SlipRatePerS > -0.35) ||
                (PredSlip > EffHighSlip && SlipRatePerS > 0.10) ||
                (Abs.FilteredSlip > TargetSlip && SlipRatePerS > 0.15) ||
                bExcessDecel;
            const bool bNeedApply = (Abs.FilteredSlip < EffLowSlip && Measured < TargetSlip) ||
                (Abs.FilteredSlip < TargetSlip && SlipRatePerS < -0.05 && Measured < TargetSlip);
            if (bNeedDump)
            {
                DesiredValve = 2; // Dump
                const double PeakSlip = FMath::Max3(Measured, PredSlip, Abs.FilteredSlip);
                const double SlipExcess = FMath::Max(0., PeakSlip - TargetSlip);
                const double DecelBoost = bExcessDecel
                    ? FMath::Clamp((Abs.FilteredWheelDecelMps2 - Constants::AbsDumpWheelDecelMps2) / 25., 0., 0.8)
                    : 0.;
                const double UrgencyFloor = bEmergencyHighSlip ? 0.80 : 0.45;
                const double DumpMult = FMath::Clamp(UrgencyFloor + Config.Abs.FeedbackGain * SlipExcess + DecelBoost,
                    UrgencyFloor, Constants::AbsMaxDumpRateMult);
                const double RawDumpDelta = FMath::Max(0., Config.Abs.ReleaseRatePerS) * DumpMult * Dt;
                const double BoundedDumpDelta = FMath::Min(RawDumpDelta, Constants::AbsMaxSingleStepDump);
                NewScale = FMath::Clamp(Old - BoundedDumpDelta, Config.Abs.MinScale, 1.);
            }
            else if (bNeedApply)
            {
                DesiredValve = 0; // Apply / rebuild scaled by hydraulic accumulator pressure
                const double RebuildRate = FMath::Max(0., Config.Abs.ApplyRatePerS) *
                    FMath::Clamp(Abs.AccumulatorPressure, Constants::AbsAccumulatorMinPressure, 1.);
                const double BoundedApplyDelta = FMath::Min(RebuildRate * Dt, Constants::AbsMaxSingleStepDump);
                NewScale = FMath::Clamp(Old + BoundedApplyDelta, Config.Abs.MinScale, 1.);
                if (Abs.FilteredSlip < EffLowSlip * .6 && NewScale > .999)
                    NewScale = 1.;
            }
            else
            {
                DesiredValve = 1; // Hold inside hysteresis band with proportional trim around TargetSlip
                const double BandError = Abs.FilteredSlip - TargetSlip;
                if (Old < .999 || BandError > 0.)
                {
                    const double HoldTrim = -Constants::AbsHoldGainPerSlip * BandError * Dt;
                    NewScale = FMath::Clamp(Old + HoldTrim, Config.Abs.MinScale, 1.);
                }
            }

            // Hydraulic solenoid minimum dwell guard (dump always preempts for lockup safety).
            Abs.ValveDwellS += Dt;
            if (DesiredValve != Abs.ValveState)
            {
                if (Abs.ValveDwellS >= FMath::Max(0., Config.Abs.ValveMinDwellS) || DesiredValve == 2)
                {
                    Abs.ValveState = DesiredValve;
                    Abs.ValveDwellS = 0.;
                }
                else
                {
                    NewScale = Old;
                }
            }
            if (Abs.ValveState == 2)
            {
                Abs.AccumulatorPressure = FMath::Clamp(
                    Abs.AccumulatorPressure - Constants::AbsAccumulatorDrainPerS * Dt,
                    Constants::AbsAccumulatorMinPressure, 1.);
            }
            else
            {
                Abs.AccumulatorPressure = FMath::Clamp(
                    Abs.AccumulatorPressure + FMath::Max(0., Config.Abs.PumpRecoveryPerS) * .15 * Dt,
                    Constants::AbsAccumulatorMinPressure, 1.);
            }
            const double Change = NewScale - Old;
            const double Dir = Change < -1e-4 ? -1. : (Change > 1e-4 ? 1. : 0.);
            if (Dir != 0.)
            {
                if (Abs.Direction != 0. && Dir != Abs.Direction &&
                    FMath::Abs(NewScale - Abs.LastFlipScale) >= .012)
                {
                    ++Abs.Cycles;
                    Abs.LastFlipScale = NewScale;
                }
                else if (Abs.Direction == 0.) Abs.LastFlipScale = Old;
                Abs.Direction = Dir;
            }
            if (NewScale >= .999 && Measured < EffLowSlip * .5)
            {
                Abs.Direction = 0.;
                Abs.LastFlipScale = NewScale;
            }
            Scale = NewScale;
            bActive = (Scale < .995) || (Abs.ValveState == 2) || (Measured > EffHighSlip);
            // Only flag true lockup above low-speed standstill cutoff (1.5 m/s) when
            // wheel remains deeply locked despite ABS modulation (not on 1-frame dump entry).
            bLocked = (Speed > 1.5 && Measured > .38 && RequestTotal * Scale > CapTorque * 1.05 && Abs.ValveState != 2);
            const double Alpha = FMath::Clamp(Dt * Config.Abs.DutySmoothingPerS, 0., 1.);
            Abs.Duty += ((bActive ? 1. : 0.) - Abs.Duty) * Alpha;
            Abs.FeedForward = 1.;
            Abs.Scale = NewScale;
            Abs.TargetSlip = TargetSlip;
            Abs.EstimatedSlip = Measured;
            Abs.bLocked = bLocked;
            Abs.bInitialized = true;
        }
        else
        {
            Scale = 1.;
            bActive = false;
            bLocked = (Speed > 1.5 && Measured > .32 && RequestTotal > CapTorque * 1.02);
            Abs.Scale = 1.;
            Abs.Direction = 0.;
            Abs.TargetSlip = TargetSlip;
            Abs.EstimatedSlip = Measured;
            Abs.FeedForward = 1.;
            Abs.bSlipInitialized = false;
            Abs.bLocked = bLocked;
            Abs.bInitialized = true;
            Abs.ValveState = 0;
            Abs.ValveDwellS = 0.;
            const double DutyDecayAlpha = FMath::Clamp(Dt * Config.Abs.DutySmoothingPerS, 0., 1.);
            Abs.Duty += (0. - Abs.Duty) * DutyDecayAlpha;
            if (Abs.Duty < Constants::AbsDutySnapZeroThreshold)
            {
                Abs.Duty = 0.;
            }
            Abs.AccumulatorPressure = FMath::Clamp(
                Abs.AccumulatorPressure + FMath::Max(0., Config.Abs.PumpRecoveryPerS) * .25 * Dt,
                Constants::AbsAccumulatorMinPressure, 1.);
        }
        Abs.bActive = bActive;
        Abs.PressureBar = Hyd.LinePressureBar * FMath::Clamp(EbdTrim[I], 0., 1.5) * Scale;

        const double TotalAfterAbs = RequestTotal * Scale;
        double Regen = 0.;
        if (Config.Regen.bEnabled)
        {
            const double Avail = FMath::Max(0., FiniteOr(In.AvailableRegenTorqueNm[I], 0.)) *
                State.RegenBlend.Handoff;
            const double ShareCap = FMath::Clamp(Config.Regen.MaxRegenShare, 0., 1.);
            Regen = FMath::Clamp(FMath::Min3(Avail, TotalAfterAbs * ShareCap, CapTorque * ShareCap),
                0., FMath::Max(0., TotalAfterAbs));
        }
        const double FrictionService = FMath::Max(0., TotalAfterAbs - Regen);
        const double HandbrakeTorque = I >= 2 ? FMath::Max(0., Handbrake * Config.Hardware.HandbrakeTorqueNm *
            FMath::Clamp(Hyd.ThermalScale, 0., 1.)) : 0.;
        const double Total = FrictionService + Regen + HandbrakeTorque;

        // Thermal update from actual friction + handbrake power.
        const double FrictionPower = (FrictionService + HandbrakeTorque) * AbsWheelSpeed / Radius;
        TourBrakeThermal::FInput TIn;
        TIn.FrictionPowerW = FrictionPower;
        TIn.SpeedMps = AbsWheelSpeed;
        TIn.AirflowFactor = TourBrakeHardware::DuctAirflowFactor(Speed, 1.) *
            FMath::Clamp(FiniteOr(In.CoolingScale[I], 1.), .2, 1.5);
        TIn.Dt = Dt;
        TIn.WaterSprayFactor = In.WaterSprayFactor[I];
        TIn.AmbientTempC = In.AmbientTempC;
        if (Config.bEnableThermal)
            TourBrakeThermal::StepCorner(Ther, Corner, Config.Hardware.Fluid, Tuning, TIn);
        const TourBrakeThermal::FOutput TOut = TourBrakeThermal::Describe(Ther, Corner,
            Config.Hardware.Fluid, Tuning);

        FWheelBrakeOutput& W = Out.Wheel[I];
        W.FrictionTorqueNm = FrictionService;
        W.RegenTorqueNm = Regen;
        W.HandbrakeNm = HandbrakeTorque;
        W.EscTorqueNm = FMath::Clamp(Esc, -FMath::Abs(Esc), FMath::Abs(Esc));
        W.TotalTorqueNm = Total;
        W.PressureBar = Abs.PressureBar;
        W.ClampForceN = Hyd.ClampForceN;
        W.PadMu = Hyd.PadMu;
        W.ThermalScale = Hyd.ThermalScale;
        W.AbsScale = Scale;
        W.AbsTargetSlip = TargetSlip;
        W.EstimatedSlip = Measured;
        W.AbsDuty = Abs.Duty;
        W.AbsCycles = Abs.Cycles;
        W.bAbsActive = bActive;
        W.bLocked = bLocked;
        W.DiscSurfaceC = TOut.DiscSurfaceC;
        W.DiscBulkC = TOut.DiscBulkC;
        W.PadC = TOut.PadC;
        W.CaliperC = TOut.CaliperC;
        W.FluidC = TOut.FluidC;
        W.PadFade = TOut.PadFade;
        W.DiscFade = TOut.DiscFade;
        W.FluidFade = TOut.FluidPressureScale;
        W.CombinedFade = FMath::Clamp(TOut.CombinedFade * Hyd.FluidPressureScale, .01, 1.);
        W.CoolingPowerW = TOut.CoolingPowerW;
        W.EbdScale = EbdTrim[I];
        W.EbdDeltaNm = (EbdTrim[I] - 1.) * Hyd.TorqueAtPressureNm;
        W.bEscModulated = bActive && PedalEff <= .01 && FMath::Abs(Esc) > 1.;
        W.ThermalArbitrationScale = ThermalArb;
        W.AccumulatorPressure = Abs.AccumulatorPressure;
        W.ValveState = Abs.ValveState;
        W.bPadFadeWarning = TOut.bPadFadeWarning;
        W.bFluidWarning = TOut.bFluidWarning;
        W.bDiscGlow = TOut.bDiscGlow;
        W.WetFilmBiteScale = WetBiteScale;

        Out.TotalFrictionTorqueNm += FrictionService;
        Out.TotalRegenTorqueNm += Regen;
        Out.TotalBrakeTorqueNm += Total;
        Out.bAnyAbsActive = Out.bAnyAbsActive || bActive;
        if (bActive)
        {
            const double WheelIntensity = FMath::Clamp((1. - Scale) / FMath::Max(0.15, 1. - Config.Abs.MinScale), 0., 1.);
            Out.AbsIntensity = FMath::Max(Out.AbsIntensity, FMath::Max(WheelIntensity, Abs.ValveState == 2 ? 0.5 : 0.));
        }
        Out.bAnyLocked = Out.bAnyLocked || bLocked;
        Out.bWarning = Out.bWarning || W.bPadFadeWarning || W.bFluidWarning;
        MinFade = FMath::Min(MinFade, W.CombinedFade);
    }
    Out.ThermalFadeMin = MinFade;
    // Keep per-wheel EBD deltas zero-sum per axle for telemetry; the axle
    // balance target is unchanged (small per-corner thermal differences are
    // absorbed in the common baseline).
    const double FrontEbdSum=Out.Wheel[0].EbdDeltaNm+Out.Wheel[1].EbdDeltaNm;
    const double RearEbdSum=Out.Wheel[2].EbdDeltaNm+Out.Wheel[3].EbdDeltaNm;
    Out.Wheel[0].EbdDeltaNm-=.5*FrontEbdSum; Out.Wheel[1].EbdDeltaNm-=.5*FrontEbdSum;
    Out.Wheel[2].EbdDeltaNm-=.5*RearEbdSum; Out.Wheel[3].EbdDeltaNm-=.5*RearEbdSum;
    return Out;
}
}
