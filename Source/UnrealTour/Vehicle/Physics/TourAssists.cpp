#include "TourAssists.h"
#include "TourDrivetrain.h"

namespace TourAssists
{
namespace
{
inline double FiniteOr(double V,double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V,double Lo,double Hi) { return FMath::Clamp(FiniteOr(V,Lo),Lo,Hi); }

// Physics 1.2 named SI / dimensionless constants for TC, ESC, torque vectoring,
// launch control, and drive-mode / preset maps (zero behavioral change).
namespace AssistConstants
{
    inline constexpr double EpsilonSmall = 1.e-6;                     // dimensionless, [Tuned] enable/division guard
    inline constexpr double EpsilonMilli = 1.e-3;                     // m, [Tuned] radius guard

    // Per-mode ESC authority levels [Tuned]
    inline constexpr double ModeEscComfort = .80;                     // dimensionless
    inline constexpr double ModeEscSport = .45;                       // dimensionless
    inline constexpr double ModeEscRace = .20;                        // dimensionless
    inline constexpr double ModeEscWet = .95;                         // dimensionless

    // ProductionGT baseline map [Tuned / Real]
    inline constexpr double ProdGtTcLevel = .25;                      // dimensionless
    inline constexpr double ProdGtTcTargetSlip = .11;                 // dimensionless
    inline constexpr double ProdGtTcMaxCut = .60;                     // dimensionless
    inline constexpr double ProdGtTcMinSpeedMps = 2.;                 // m/s
    inline constexpr double ProdGtEscLevel = .35;                     // dimensionless
    inline constexpr double ProdGtEscYawGainNmPerRadS = 900.;         // N*m/(rad/s)
    inline constexpr double ProdGtEscSideslipGainNmPerRad = 1800.;    // N*m/rad
    inline constexpr double ProdGtEscMaxYawMomentNm = 900.;           // N*m
    inline constexpr double ProdGtEscFilteredYawTauS = .04;           // s
    inline constexpr double ProdGtEscSideslipThresholdRad = .075;     // rad (~4.3 deg)
    inline constexpr double ProdGtEscMinSpeedMps = 8.;                // m/s
    inline constexpr double ProdGtEscYawDeadbandRad = .02;            // rad/s
    inline constexpr double ProdGtEscBrakeShare = .55;                // dimensionless
    inline constexpr double ProdGtEscBrakeFrontShare = .55;           // dimensionless
    inline constexpr double ProdGtEscMaxDriveCut = .35;               // dimensionless
    inline constexpr double ProdGtUndersteerGradient = .0022;         // s^2/m
    inline constexpr double DefaultWheelbaseM = 3.0;                  // m, [Real] SU7 Ultra fallback wheelbase
    inline constexpr double DefaultTrackM = 1.70;                     // m, [Real] SU7 Ultra fallback track
    inline constexpr double ProdGtLaunchRampS = .5;                   // s
    inline constexpr double ProdGtLaunchAbortSlip = .45;              // dimensionless
    inline constexpr double ProdGtLaunchAbortS = .15;                 // s
    inline constexpr double ProdGtLaunchEndSpeedMps = 28.;            // m/s
    inline constexpr double ProdGtVectorLevel = .30;                  // dimensionless
    inline constexpr double ProdGtTcIntegralGainPerS = .5;            // s^-1
    inline constexpr double ProdGtTcIntegralMax = .15;                // dimensionless
    inline constexpr double ProdGtTcFeedForwardGain = .20;            // dimensionless
    inline constexpr double ProdGtEscMaxBrakeCapShare = .80;          // dimensionless
    inline constexpr double ProdGtEscRegenCut = .20;                  // dimensionless
    inline constexpr double ProdGtVectorBiasMax = .25;                // dimensionless
    inline constexpr double ProdGtLaunchTargetSlip = .11;             // dimensionless
    inline constexpr double ProdGtLaunchSurfaceSlipScale = .90;       // dimensionless

    // Preset extensions [Tuned]
    inline constexpr double PresetWetTcIntegralGainPerS = .9;         // s^-1
    inline constexpr double PresetComfortTcIntegralGainPerS = .8;     // s^-1
    inline constexpr double PresetDefaultTcIntegralGainPerS = .5;     // s^-1
    inline constexpr double PresetTcIntegralMax = .18;                // dimensionless
    inline constexpr double PresetRaceTcFeedForwardGain = .15;        // dimensionless
    inline constexpr double PresetDefaultTcFeedForwardGain = .30;     // dimensionless
    inline constexpr double PresetRaceEscLatGain = .22;               // N*m/(m/s^2)
    inline constexpr double PresetDefaultEscLatGain = .35;            // N*m/(m/s^2)
    inline constexpr double PresetEscYawAccelGain = .35;              // N*m/(rad/s^2)
    inline constexpr double PresetEscSteerRateGain = .08;             // N*m/(rad/s)
    inline constexpr double PresetEscRollGain = .25;                  // N*m/rad
    inline constexpr double PresetEscSpeedScheduleMps = 60.;          // m/s
    inline constexpr double PresetEscHighSpeedGainScale = 1.30;       // dimensionless
    inline constexpr double PresetEscMaxBrakeCapShare = .80;          // dimensionless
    inline constexpr double PresetEscRegenCut = .25;                  // dimensionless
    inline constexpr double PresetVectorBiasMax = .30;                // dimensionless
    inline constexpr double PresetRaceLaunchTargetSlip = .13;         // dimensionless
    inline constexpr double PresetDefaultLaunchTargetSlip = .11;      // dimensionless
    inline constexpr double PresetLaunchSurfaceSlipScale = .90;       // dimensionless

    // YawRateTarget & Step thresholds [Tuned]
    inline constexpr double MaxSteerTargetRad = .6;                   // rad
    inline constexpr double MinWheelbaseM = .5;                       // m
    inline constexpr double MaxUndersteerGradient = .05;              // s^2/m
    inline constexpr double PuddleDepthOnsetMm = 1.5;                 // mm
    inline constexpr double PuddleDepthSpanMm = 3.5;                  // mm
    inline constexpr double PuddleGrassBlendMax = 0.5;                // dimensionless
    inline constexpr double SurfaceMuScaleMax = 1.5;                  // dimensionless
    inline constexpr double MinBaseTargetSlip = .01;                  // dimensionless
    inline constexpr double LowSpeedTcWindowMps = 10.;                // m/s
    inline constexpr double TcBrakeInhibitMax = .05;                  // dimensionless
    inline constexpr double IceCutPeriodMinS = .010;                  // s
    inline constexpr double IceCutPeriodMaxS = .050;                  // s
    inline constexpr double TcFeedForwardExcessMax = 2.;              // dimensionless
    inline constexpr double TcIntegralDecayFactor = 2.;               // dimensionless
    inline constexpr double TcIntegralExcessClamp = 2.;               // dimensionless
    inline constexpr double IceTc2PropBase = 0.45;                    // dimensionless
    inline constexpr double IceTc2PropSpan = 0.55;                    // dimensionless
    inline constexpr double TcEventTriggerCut = .02;                  // dimensionless
    inline constexpr double IcePulseActiveMinCut = .005;              // dimensionless
    inline constexpr double IcePulsePeakScale = 1.45;                 // dimensionless
    inline constexpr double IcePulsePeakMargin = 0.12;                // dimensionless
    inline constexpr double TcActiveReportMinCut = .001;              // dimensionless
    inline constexpr double TcIntensityDenomFloor = .15;              // dimensionless
    inline constexpr double EscYawTauMinS = .01;                      // s
    inline constexpr double EscSideslipThresholdFloorRad = .01;       // rad
    inline constexpr double EscSideslipExcessGainMax = 3.;            // dimensionless
    inline constexpr double EscActiveMomentFloorNm = 1.;              // N*m
    inline constexpr double MinTrackM = .5;                           // m
    inline constexpr double EscRegenCutMax = .5;                      // dimensionless
    inline constexpr double TvDefaultSocFallback = .85;               // dimensionless
    inline constexpr double TvSocHeadroomFloor = .08;                 // dimensionless
    inline constexpr double TvSocHeadroomSpan = .15;                  // dimensionless
    inline constexpr double TvMinHeadroomScale = .25;                 // dimensionless
    inline constexpr double TvYawScaleFloor = .05;                    // rad/s
    inline constexpr double TvYawScaleDeadbandMult = 4.;              // dimensionless
    inline constexpr double TvYawNormClamp = 3.;                      // dimensionless
    inline constexpr double TvSteerNormRefRad = .25;                  // rad
    inline constexpr double TvYawBiasWeight = .75;                    // dimensionless
    inline constexpr double TvSteerBiasWeight = .35;                  // dimensionless
    inline constexpr double TvMaxMomentCapNm = 1800.;                 // N*m
    inline constexpr double TvMomentScaleFromEsc = 2.;                // dimensionless
    inline constexpr double TvCoastThrottleMax = .05;                 // dimensionless
    inline constexpr double TvRegenBiasScale = .6;                    // dimensionless
    inline constexpr double LaunchHoldMinThrottle = .85;              // dimensionless
    inline constexpr double LaunchHoldMinBrake = .20;                 // dimensionless
    inline constexpr double LaunchArmMinThrottle = .9;                // dimensionless
    inline constexpr double LaunchArmMaxBrake = .05;                  // dimensionless
    inline constexpr double LaunchStandstillSpeedMps = 1.;            // m/s
    inline constexpr double LaunchResetThrottleMax = .1;              // dimensionless
    inline constexpr double LaunchPreloadScaleFactor = .5;            // dimensionless
    inline constexpr double LaunchScaleFloor = .05;                   // dimensionless
    inline constexpr double LaunchSlipCutGain = .8;                   // dimensionless
    inline constexpr double LaunchMaxTimeoutMarginS = 10.;            // s
}
}

FConfig FConfig::ForMode(TourDrivetrain::EDriveMode Mode)
{
    using namespace AssistConstants;
    const TourDrivetrain::FDriveModeConfig P=TourDrivetrain::Preset(Mode);
    FConfig C;
    C.Mode=int32(Mode);
    C.TcLevel=P.TcLevel;
    C.TcTargetSlipRatio=P.TcTargetSlipRatio;
    C.VectorLevel=P.VectorLevel;
    C.LaunchLevel=P.bLaunchEnabled ? 1. : 0.;
    C.LaunchInitialScale=P.LaunchInitialScale;
    C.LaunchRampSeconds=P.LaunchRampSeconds;
    C.LaunchAbortSlipRatio=P.LaunchAbortSlipRatio;
    switch (Mode)
    {
    case TourDrivetrain::EDriveMode::Comfort: C.EscLevel=ModeEscComfort; break;
    case TourDrivetrain::EDriveMode::Sport: C.EscLevel=ModeEscSport; break;
    case TourDrivetrain::EDriveMode::Race: C.EscLevel=ModeEscRace; break;
    case TourDrivetrain::EDriveMode::Wet: C.EscLevel=ModeEscWet; break;
    case TourDrivetrain::EDriveMode::Off:
    default: C.EscLevel=0.; C.TcLevel=0.; C.VectorLevel=0.; C.LaunchLevel=0.; break;
    }
    return C;
}

const TCHAR* PresetName(EPreset Preset)
{
    switch (Preset)
    {
    case EPreset::Default: return TEXT("default");
    case EPreset::Comfort: return TEXT("comfort");
    case EPreset::Sport: return TEXT("sport");
    case EPreset::Race: return TEXT("race");
    case EPreset::Wet: return TEXT("wet");
    case EPreset::Off: return TEXT("off");
    default: return TEXT("default");
    }
}

EPreset ParsePreset(const FString& Name)
{
    const FString Key = Name.ToLower();
    if (Key == TEXT("comfort") || Key == TEXT("1")) return EPreset::Comfort;
    if (Key == TEXT("sport") || Key == TEXT("2")) return EPreset::Sport;
    if (Key == TEXT("race") || Key == TEXT("3")) return EPreset::Race;
    if (Key == TEXT("wet") || Key == TEXT("4")) return EPreset::Wet;
    if (Key == TEXT("off") || Key == TEXT("0") || Key == TEXT("5")) return EPreset::Off;
    return EPreset::Default;
}

FConfig FConfig::ProductionGT()
{
    using namespace AssistConstants;
    // Subtle modern GT behaviour: TC only trims combined-slip excursions
    // (target > the calibrated 0.10 peak so straight-line acceleration is
    // preserved), ESC intervenes above a ~4 degree sideslip / yaw deadband
    // with bounded yaw moment and brake-based vectoring, and launch control
    // arms with a neutral ramp so the calibrated 0-100/400 m envelope holds.
    FConfig C;
    C.Mode=int32(TourDrivetrain::EDriveMode::Sport);
    C.TcLevel=ProdGtTcLevel;
    C.TcTargetSlipRatio=ProdGtTcTargetSlip;
    // P4: SU7 Ultra EV eTCS uses ~60/s (~16.7 ms) direct inverter torque modulation.
    C.TcSlewUpPerS=Constants::EvEtcsSlewUpPerS;
    C.TcSlewDownPerS=Constants::EvEtcsSlewDownPerS;
    C.TcMaxCut=ProdGtTcMaxCut;
    C.TcMinSpeedMps=ProdGtTcMinSpeedMps;
    C.EscLevel=ProdGtEscLevel;
    C.EscYawGainNmPerRadS=ProdGtEscYawGainNmPerRadS;
    C.EscSideslipGainNmPerRad=ProdGtEscSideslipGainNmPerRad;
    C.EscMaxYawMomentNm=ProdGtEscMaxYawMomentNm;
    C.EscFilteredYawTau=ProdGtEscFilteredYawTauS;
    C.EscSideslipThresholdRad=ProdGtEscSideslipThresholdRad;
    C.EscMinSpeedMps=ProdGtEscMinSpeedMps;
    C.EscYawDeadbandRad=ProdGtEscYawDeadbandRad;
    C.EscBrakeShare=ProdGtEscBrakeShare;
    C.EscBrakeFrontShare=ProdGtEscBrakeFrontShare;
    C.EscMaxDriveCut=ProdGtEscMaxDriveCut;
    C.UndersteerGradient=ProdGtUndersteerGradient;
    C.WheelbaseM=DefaultWheelbaseM;
    C.TrackM=DefaultTrackM;
    C.LaunchLevel=1.;
    C.LaunchInitialScale=1.;
    C.LaunchRampSeconds=ProdGtLaunchRampS;
    C.LaunchAbortSlipRatio=ProdGtLaunchAbortSlip;
    C.LaunchAbortSeconds=ProdGtLaunchAbortS;
    C.LaunchEndSpeedMps=ProdGtLaunchEndSpeedMps;
    C.VectorLevel=ProdGtVectorLevel;
    // Step 3 / P1: production-safe extensions with physically grounded <1.0
    // low-grip surface slip target scales (wet/kerb/grass peak below dry slip).
    C.TcIntegralGainPerS=ProdGtTcIntegralGainPerS;
    C.TcIntegralMax=ProdGtTcIntegralMax;
    C.TcFeedForwardGain=ProdGtTcFeedForwardGain;
    C.TcWetTargetSlipScale=Constants::TcWetTargetSlipScale;
    C.TcKerbTargetSlipScale=Constants::TcKerbTargetSlipScale;
    C.TcGrassTargetSlipScale=Constants::TcGrassTargetSlipScale;
    C.TcLowSpeedTargetSlipScale=1.0;
    C.EscSpeedScheduleMps=0.;
    C.EscHighSpeedGainScale=1.0;
    C.EscMaxBrakeCapacityShare=ProdGtEscMaxBrakeCapShare;
    C.EscRegenCut=ProdGtEscRegenCut;
    C.VectorBiasMax=ProdGtVectorBiasMax;
    C.LaunchMode=0;
    C.LaunchTargetSlipRatio=ProdGtLaunchTargetSlip;
    C.LaunchSurfaceSlipScale=ProdGtLaunchSurfaceSlipScale;
    C.Preset=int32(EPreset::Default);
    C.bIceIgnitionCut=false;
    C.Tc2Level=-1.0;
    C.TcIgnitionCutPeriodS=Constants::IceIgnitionCutPeriodS;
    return C;
}

FConfig FConfig::ForPreset(EPreset Preset)
{
    using namespace AssistConstants;
    if (Preset == EPreset::Default) return ProductionGT();
    TourDrivetrain::EDriveMode Mode = TourDrivetrain::EDriveMode::Sport;
    switch (Preset)
    {
    case EPreset::Comfort: Mode = TourDrivetrain::EDriveMode::Comfort; break;
    case EPreset::Sport: Mode = TourDrivetrain::EDriveMode::Sport; break;
    case EPreset::Race: Mode = TourDrivetrain::EDriveMode::Race; break;
    case EPreset::Wet: Mode = TourDrivetrain::EDriveMode::Wet; break;
    case EPreset::Off: Mode = TourDrivetrain::EDriveMode::Off; break;
    default: break;
    }
    FConfig C = ForMode(Mode);
    C.Preset = int32(Preset);
    // Presets that enable a richer controller use the same Step 3 inputs;
    // Off stays exactly neutral.
    if (Preset != EPreset::Off)
    {
        C.TcSlewUpPerS = Constants::EvEtcsSlewUpPerS;
        C.TcSlewDownPerS = Constants::EvEtcsSlewDownPerS;
        C.TcIntegralGainPerS = Preset == EPreset::Wet ? PresetWetTcIntegralGainPerS
            : (Preset == EPreset::Comfort ? PresetComfortTcIntegralGainPerS : PresetDefaultTcIntegralGainPerS);
        C.TcIntegralMax = PresetTcIntegralMax;
        C.TcFeedForwardGain = Preset == EPreset::Race ? PresetRaceTcFeedForwardGain : PresetDefaultTcFeedForwardGain;
        C.TcWetTargetSlipScale = Preset == EPreset::Wet ? Constants::TcWetPresetSlipScale : Constants::TcWetTargetSlipScale;
        C.TcKerbTargetSlipScale = Constants::TcKerbTargetSlipScale;
        C.TcGrassTargetSlipScale = Constants::TcGrassTargetSlipScale;
        C.EscLateralGainNmPerMps2 = Preset == EPreset::Race ? PresetRaceEscLatGain : PresetDefaultEscLatGain;
        C.EscYawAccelGainNmPerRadS2 = PresetEscYawAccelGain;
        C.EscSteerRateGainNmPerRad = PresetEscSteerRateGain;
        C.EscRollGainNmPerRad = PresetEscRollGain;
        C.EscSpeedScheduleMps = PresetEscSpeedScheduleMps;
        C.EscHighSpeedGainScale = PresetEscHighSpeedGainScale;
        C.EscMaxBrakeCapacityShare = PresetEscMaxBrakeCapShare;
        C.EscRegenCut = PresetEscRegenCut;
        C.VectorBiasMax = PresetVectorBiasMax;
        C.LaunchMode = Preset == EPreset::Wet ? 0 : (Preset == EPreset::Race ? 2 : 1);
        C.LaunchTargetSlipRatio = Preset == EPreset::Race ? PresetRaceLaunchTargetSlip : PresetDefaultLaunchTargetSlip;
        C.LaunchSurfaceSlipScale = PresetLaunchSurfaceSlipScale;
    }
    return C;
}

TourDrivetrain::FAssistHandshake FOutput::ToHandshake() const
{
    TourDrivetrain::FAssistHandshake H;
    for (int32 I=0; I<4; ++I)
    {
        H.DriveCut[I]=DriveCut[I];
        H.BrakeDeltaNm[I]=BrakeDeltaNm[I];
    }
    H.LaunchScale=LaunchScale;
    H.YawMomentRequestNm=YawMomentRequestNm;
    H.RegenScale=RegenScale;
    return H;
}

void FState::Reset()
{
    *this=FState{};
}

double YawRateTarget(double SpeedMps,double SteerRad,const FConfig& C)
{
    using namespace AssistConstants;
    const double V=FMath::Max(0.,FiniteOr(SpeedMps,0.));
    const double S=FMath::Clamp(FiniteOr(SteerRad,0.),-MaxSteerTargetRad,MaxSteerTargetRad);
    const double Wb=FMath::Max(MinWheelbaseM,FiniteOr(C.WheelbaseM,DefaultWheelbaseM));
    const double K=FMath::Clamp(FiniteOr(C.UndersteerGradient,0.),0.,MaxUndersteerGradient);
    return V*FMath::Tan(S)/FMath::Max(MinWheelbaseM,Wb+K*V*V);
}

FOutput Step(FState& S,const FConfig& C,const FInput& In)
{
    using namespace AssistConstants;
    FOutput Out;
    const double Dt=FiniteOr(In.Dt,0.);
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Out;
    const double Speed=FMath::Max(0.,FiniteOr(In.SpeedMps,0.));
    const double Throttle=Clamp(In.Throttle,0.,1.);
    const double Brake=Clamp(In.Brake,0.,1.);
    const double Steer=FiniteOr(In.SteerRad,0.);
    const double YawRate=FiniteOr(In.YawRateRad,0.);
    const double Sideslip=FiniteOr(In.SideslipRad,0.);
    Out.YawRateTargetRad=YawRateTarget(Speed,Steer,C);
    Out.Mode=C.Mode;
    Out.Preset=C.Preset;
    Out.EscMode=C.Mode;
    Out.EscBrakeFrontShare=C.EscBrakeFrontShare;
    Out.EscBrakeRearShare=1.-C.EscBrakeFrontShare;

    // Step 3: measured wheel slip (wheel-speed/angle dynamics) is preferred
    // when available; the legacy relaxation-slip proxy remains the fallback
    // so existing tests and stateless callers keep their exact inputs.
    const auto WheelSlip=[&](int32 I)
    {
        const double Meas=FiniteOr(In.WheelSlipRatioMeasured[I],0.);
        if (In.bUseMeasuredWheelSlip) return FMath::Max(0.,Meas);
        return FMath::Max(0.,FiniteOr(In.WheelSlipRatio[I],0.));
    };
    const auto WheelTarget=[&](int32 I,double BaseTarget)
    {
        // P1 / Wave 1B: per-wheel wetness & water depth (falls back to scalar In.Wetness
        // only when WheelWetness[I] < 0); combine reductions via Min (zero double-multiplication).
        const double WheelW=(FMath::IsFinite(In.WheelWetness[I]) && In.WheelWetness[I]>=0.)
            ? Clamp(In.WheelWetness[I],0.,1.)
            : Clamp(In.Wetness,0.,1.);
        const double DepthMm=(FMath::IsFinite(In.WheelWaterDepthMm[I]) && In.WheelWaterDepthMm[I]>0.)
            ? In.WheelWaterDepthMm[I]
            : 0.;
        double SurfaceScale=1.0;
        if (WheelW>0. && C.TcWetTargetSlipScale!=1.)
            SurfaceScale=FMath::Min(SurfaceScale,FMath::Lerp(1.,C.TcWetTargetSlipScale,WheelW));
        if (DepthMm>PuddleDepthOnsetMm && C.TcWetTargetSlipScale!=1.)
        {
            // Standing-water puddle (>1.5 mm): gently tighten TC slip target further.
            const double PuddleFrac=Clamp((DepthMm-PuddleDepthOnsetMm)/PuddleDepthSpanMm,0.,1.);
            SurfaceScale=FMath::Min(SurfaceScale,FMath::Lerp(C.TcWetTargetSlipScale,C.TcGrassTargetSlipScale,PuddleFrac*PuddleGrassBlendMax));
        }
        if (In.SurfaceKind[I]==1)
            SurfaceScale=FMath::Min(SurfaceScale,C.TcWetTargetSlipScale);
        else if (In.SurfaceKind[I]==2 || In.SurfaceKind[I]==6)
            SurfaceScale=FMath::Min(SurfaceScale,C.TcKerbTargetSlipScale);
        else if (In.SurfaceKind[I]==3 || In.SurfaceKind[I]==4)
            SurfaceScale=FMath::Min(SurfaceScale,C.TcGrassTargetSlipScale);
        const double Mu=Clamp(In.SurfaceMuScale[I],Constants::TcSurfaceMuLowRef,SurfaceMuScaleMax);
        if (Mu<Constants::TcSurfaceMuHighRef && C.TcGrassTargetSlipScale!=1.)
        {
            const double MuFrac=Clamp((Mu-Constants::TcSurfaceMuLowRef)/
                (Constants::TcSurfaceMuHighRef-Constants::TcSurfaceMuLowRef),0.,1.);
            SurfaceScale=FMath::Min(SurfaceScale,FMath::Lerp(C.TcGrassTargetSlipScale,1.,MuFrac));
        }
        double T=FMath::Max(Constants::TcMinTargetSlipRatio,FMath::Max(MinBaseTargetSlip,BaseTarget)*SurfaceScale);
        if (C.TcLowSpeedTargetSlipScale!=1. && Speed<LowSpeedTcWindowMps)
            T*=FMath::Lerp(C.TcLowSpeedTargetSlipScale,1.,Clamp(Speed/LowSpeedTcWindowMps,0.,1.));
        return FMath::Max(Constants::TcMinTargetSlipRatio,T);
    };

    // --- Traction control: slip-target per-wheel torque cut -----------------
    // P4: Huracan GT3 ICE dual-stage TC1 (slip+yaw trigger) + TC2 (cut severity
    // with discrete 20 ms cylinder-bank ignition-cut modulation) vs Xiaomi SU7
    // Ultra EV ultra-fast smooth eTCS (~60/s, 15-17 ms direct inverter slew).
    const bool bTcAllowed=C.TcLevel>EpsilonSmall && Brake<TcBrakeInhibitMax && Speed>=C.TcMinSpeedMps;
    const double Tc1=Clamp(C.TcLevel,0.,1.);
    const double Tc2=(C.Tc2Level>=0.) ? Clamp(C.Tc2Level,0.,1.) : Tc1;
    const double IceBaseTarget=FMath::Lerp(Constants::IceTc1SlipTargetMax,Constants::IceTc1SlipTargetMin,Tc1);
    const double IceMaxCutAuth=FMath::Min(C.TcMaxCut,
        FMath::Lerp(Constants::IceTc2MinCutAuthority,Constants::IceTc2MaxCutAuthority,Tc2));
    const double IcePeriodS=FMath::Clamp(FiniteOr(C.TcIgnitionCutPeriodS,Constants::IceIgnitionCutPeriodS),IceCutPeriodMinS,IceCutPeriodMaxS);
    const double WheelRadius=Clamp(In.WheelRadiusM,Constants::MinWheelRadiusM,Constants::MaxWheelRadiusM);
    double BaseCuts[4]={0.,0.,0.,0.};
    double MaxBaseCut=0.;
    for (int32 I=0; I<4; ++I)
    {
        const double BaseTarget=C.bIceIgnitionCut ? IceBaseTarget : C.TcTargetSlipRatio;
        const double Target=WheelTarget(I,BaseTarget);
        Out.TcTargetSlip[I]=Target;
        double BaseCut=0.;
        if (bTcAllowed && In.bDrivenWheel[I])
        {
            double Slip=WheelSlip(I);
            if (C.bIceIgnitionCut)
            {
                // TC1 combines longitudinal wheel slip with body sideslip beyond the
                // controlled exit deadband so high TC1 catches incipient RWD oversteer early.
                const double SideslipOver=FMath::Max(0.,FMath::Abs(Sideslip)-Constants::IceTc1SideslipDeadbandRad);
                Slip+=Tc1*Constants::IceTc1SideslipGain*SideslipOver;
            }
            const double Excess=(Slip-Target)/Target;
            double FF=0.;
            if (C.TcFeedForwardGain>0. && In.WheelDriveTorqueRequestNm[I]>0. &&
                In.WheelGripN[I]>1. && WheelRadius>EpsilonMilli)
            {
                const double GripTorque=In.WheelGripN[I]*WheelRadius;
                FF=Clamp((In.WheelDriveTorqueRequestNm[I]-GripTorque)/FMath::Max(1.,GripTorque),0.,TcFeedForwardExcessMax)
                    *C.TcFeedForwardGain;
            }
            if (C.TcIntegralGainPerS>0.)
            {
                const double Rate=Excess>=0. ? C.TcIntegralGainPerS : C.TcIntegralGainPerS*TcIntegralDecayFactor;
                S.TcIntegral[I]=Clamp(S.TcIntegral[I]+Clamp(Excess,-TcIntegralExcessClamp,TcIntegralExcessClamp)*Rate*Dt,
                    0.,FMath::Max(0.,C.TcIntegralMax));
            }
            else S.TcIntegral[I]=0.;
            const double CutCeiling=C.bIceIgnitionCut ? IceMaxCutAuth : C.TcMaxCut;
            const double PropGain=C.bIceIgnitionCut ? (IceTc2PropBase+IceTc2PropSpan*Tc2) : C.TcLevel;
            const double Prop=Excess>0. ? PropGain*Excess*CutCeiling : 0.;
            const double Desired=Excess>0. ? FMath::Clamp(Prop+FF+S.TcIntegral[I],0.,CutCeiling) : 0.;
            const double Old=Clamp(S.TcCut[I],0.,CutCeiling);
            const double StepRate=Desired>Old ? C.TcSlewUpPerS*Dt : C.TcSlewDownPerS*Dt;
            BaseCut=Old+FMath::Clamp(Desired-Old,-StepRate,StepRate);
            BaseCut=Clamp(BaseCut,0.,CutCeiling);
            if (BaseCut>TcEventTriggerCut&&Old<=TcEventTriggerCut) ++S.TcEvents;
        }
        else S.TcIntegral[I]=0.;
        S.TcCut[I]=BaseCut;
        BaseCuts[I]=BaseCut;
        S.TcLastWheelSlip[I]=WheelSlip(I);
        Out.TcIntegral[I]=S.TcIntegral[I];
        MaxBaseCut=FMath::Max(MaxBaseCut,BaseCut);
    }
    if (C.bIceIgnitionCut && MaxBaseCut>IcePulseActiveMinCut)
        S.TcIgnitionPhaseS=FMath::Fmod(S.TcIgnitionPhaseS+Dt,IcePeriodS);
    else
        S.TcIgnitionPhaseS=0.;
    double MaxSlipCut=0.;
    bool bAnyIgnitionPulse=false;
    for (int32 I=0; I<4; ++I)
    {
        double AppliedCut=BaseCuts[I];
        if (C.bIceIgnitionCut && BaseCuts[I]>IcePulseActiveMinCut)
        {
            // Mean-preserving discrete 20 ms ignition-cut modulation:
            // Duty * PeakCut + (1 - Duty) * FloorCut == BaseCut.
            const double FloorCut=BaseCuts[I]*Constants::IceSparkRetardFloorFrac;
            const double PeakCut=FMath::Min(IceMaxCutAuth,FMath::Max(BaseCuts[I]*IcePulsePeakScale,BaseCuts[I]+IcePulsePeakMargin));
            const double Duty=(PeakCut>FloorCut+EpsilonSmall) ? Clamp((BaseCuts[I]-FloorCut)/(PeakCut-FloorCut),0.,1.) : 1.;
            const bool bPulseOn=S.TcIgnitionPhaseS<Duty*IcePeriodS;
            AppliedCut=bPulseOn ? PeakCut : FloorCut;
            bAnyIgnitionPulse=bAnyIgnitionPulse || bPulseOn;
        }
        Out.DriveCut[I]=AppliedCut;
        MaxSlipCut=FMath::Max(MaxSlipCut,AppliedCut);
    }
    Out.TcCut=MaxSlipCut;
    Out.bTcActive=MaxBaseCut>TcActiveReportMinCut || MaxSlipCut>TcActiveReportMinCut;
    Out.bTcIgnitionCutPulse=C.bIceIgnitionCut && bAnyIgnitionPulse;
    const double IntensityDenom=FMath::Max(TcIntensityDenomFloor,C.bIceIgnitionCut ? IceMaxCutAuth : C.TcMaxCut);
    Out.TcCutIntensity=Out.bTcActive ? Clamp(MaxSlipCut/IntensityDenom,0.,1.) : 0.;

    // --- Stability control: yaw-rate + sideslip feedback ---------------------
    const double FilterAlpha=1.-FMath::Exp(-Dt/FMath::Max(EscYawTauMinS,C.EscFilteredYawTau));
    S.EscFilteredYawRate+=(YawRate-S.EscFilteredYawRate)*FilterAlpha;
    Out.YawRateErrorRad=Out.YawRateTargetRad-S.EscFilteredYawRate;
    const bool bEscAllowed=C.EscLevel>EpsilonSmall && Speed>=C.EscMinSpeedMps;
    const double SpeedSched=C.EscSpeedScheduleMps>EpsilonSmall ?
        FMath::Lerp(1.,FMath::Max(0.,C.EscHighSpeedGainScale),
            Clamp(Speed/C.EscSpeedScheduleMps,0.,1.)) : 1.;
    // Step 3 richer ESC inputs: yaw-rate/sideslip core plus lateral-g,
    // yaw-acceleration damping, roll damping and steer-rate damping.
    const double AuxMoment=-C.EscYawAccelGainNmPerRadS2*FiniteOr(In.YawAccelRadS2,0.)
        -C.EscRollGainNmPerRad*FiniteOr(In.RollRad,0.)
        +C.EscLateralGainNmPerMps2*FiniteOr(In.LateralAccelMps2,0.)
        -C.EscSteerRateGainNmPerRad*FiniteOr(In.SteerRateRadS,0.);
    if (bEscAllowed)
    {
        const double SideslipExcess=FMath::Max(0.,FMath::Abs(Sideslip)-C.EscSideslipThresholdRad);
        const double YawExcess=FMath::Max(0.,FMath::Abs(Out.YawRateErrorRad)-C.EscYawDeadbandRad);
        if (YawExcess>0.||SideslipExcess>0.||FMath::Abs(AuxMoment)*C.EscLevel>EscActiveMomentFloorNm)
        {
            // Positive moment = right-turn yaw. Both yaw-rate error and body
            // sideslip (velocity to the right of the nose) are corrected by a
            // moment in their own sign direction (right turn target with
            // understeer -> positive moment; oversteer right turn -> negative
            // sideslip and yaw overshoot -> negative moment).
            double Moment=C.EscLevel*(C.EscYawGainNmPerRadS*(YawExcess*FMath::Sign(Out.YawRateErrorRad))
                +C.EscSideslipGainNmPerRad*Sideslip*FMath::Clamp(SideslipExcess/FMath::Max(EscSideslipThresholdFloorRad,C.EscSideslipThresholdRad),0.,EscSideslipExcessGainMax)
                +AuxMoment)*SpeedSched;
            Moment=Clamp(Moment,-FMath::Abs(C.EscMaxYawMomentNm),FMath::Abs(C.EscMaxYawMomentNm));
            Out.YawMomentRequestNm=Moment;
            Out.bEscActive=FMath::Abs(Moment)>EscActiveMomentFloorNm;
            if (Out.bEscActive && FMath::Abs(S.LastYawMoment)<=EscActiveMomentFloorNm) ++S.EscEvents;
            // Brake-based yaw moment: braking the right wheels (y = +track/2)
            // produces a positive right-turn yaw moment; braking the left
            // wheels produces a negative left-turn moment. P1 fix: scale by
            // EscBrakeShare and actual In.WheelRadiusM instead of hardcoded 0.35 m.
            const double BrakeShare=Clamp(C.EscBrakeShare,0.,1.);
            const double ForceDelta=FMath::Abs(Moment)*BrakeShare/FMath::Max(MinTrackM,C.TrackM);
            const double TorqueDelta=ForceDelta*WheelRadius;
            const double Sign=Moment>=0. ? 1. : -1.;
            const double Front=TorqueDelta*C.EscBrakeFrontShare;
            const double Rear=TorqueDelta*(1.-C.EscBrakeFrontShare);
            Out.BrakeDeltaNm[0]=Sign>0. ? 0. : -Sign*Front; // FL
            Out.BrakeDeltaNm[1]=Sign>0. ? Sign*Front : 0.; // FR
            Out.BrakeDeltaNm[2]=Sign>0. ? 0. : -Sign*Rear;  // RL
            Out.BrakeDeltaNm[3]=Sign>0. ? Sign*Rear : 0.;  // RR
            for (int32 I=0; I<4; ++I)
            {
                double Limit=C.EscMaxYawMomentNm*WheelRadius;
                if (In.WheelBrakeCapacityNm[I]>1.)
                    Limit=FMath::Min(Limit,FMath::Max(0.,C.EscMaxBrakeCapacityShare)*In.WheelBrakeCapacityNm[I]);
                Out.BrakeDeltaNm[I]=Clamp(Out.BrakeDeltaNm[I],-Limit,Limit);
            }
            // Oversteer/sideslip also trims drive torque on driven wheels.
            const double DriveCut=C.EscLevel*C.EscMaxDriveCut*
                FMath::Clamp(SideslipExcess/FMath::Max(EscSideslipThresholdFloorRad,C.EscSideslipThresholdRad),0.,1.);
            Out.EscDriveCut=DriveCut;
            if (DriveCut>0.)
                for (int32 I=0; I<4; ++I)
                    if (In.bDrivenWheel[I])
                        Out.DriveCut[I]=FMath::Max(Out.DriveCut[I],DriveCut);
            if (Out.bEscActive && C.EscRegenCut>EpsilonSmall)
            {
                const double Activity=Clamp(FMath::Abs(Moment)/FMath::Max(1.,C.EscMaxYawMomentNm),0.,1.);
                Out.RegenScale=1.-Clamp(C.EscRegenCut,0.,EscRegenCutMax)*C.EscLevel*Activity;
            }
        }
    }
    S.EscLastActivity=Out.bEscActive ? Clamp(FMath::Abs(Out.YawMomentRequestNm)/
        FMath::Max(1.,C.EscMaxYawMomentNm),0.,1.) : 0.;
    S.LastYawMoment=Out.YawMomentRequestNm;

    // --- Rear independent-motor torque vectoring -----------------------------
    // Positive right-turn yaw moment is produced by adding rear-left drive and
    // reducing rear-right drive (left y<0: forward force gives +yaw; right
    // y>0: forward force gives -yaw). Step 4 adds SOC/thermal headroom scaling
    // and coast/regen differential vectoring when off-throttle. Zero steering /
    // yaw error yields exactly zero bias, preserving straight-line calibration.
    const double TvHeadroom=Clamp((FiniteOr(In.BatterySoc,TvDefaultSocFallback)-TvSocHeadroomFloor)/TvSocHeadroomSpan,TvMinHeadroomScale,1.)*
        Clamp(FiniteOr(In.MotorThermalScale,1.),TvMinHeadroomScale,1.);
    if (C.VectorLevel>EpsilonSmall && Speed>=C.TcMinSpeedMps &&
        (In.bDrivenWheel[2]||In.bDrivenWheel[3]))
    {
        const double YawScale=FMath::Max(TvYawScaleFloor,C.EscYawDeadbandRad*TvYawScaleDeadbandMult);
        const double YawNorm=Clamp(Out.YawRateErrorRad/YawScale,-TvYawNormClamp,TvYawNormClamp);
        const double SteerNorm=Clamp(Steer/TvSteerNormRefRad,-1.,1.);
        const double RawBias=C.VectorLevel*(TvYawBiasWeight*YawNorm+TvSteerBiasWeight*SteerNorm)*TvHeadroom;
        if (Brake<TcBrakeInhibitMax)
        {
            Out.VectorBias=Clamp(RawBias,-FMath::Max(0.,C.VectorBiasMax),FMath::Max(0.,C.VectorBiasMax));
            const double RearGrip=FMath::Max(0.,In.WheelGripN[2]+In.WheelGripN[3]);
            const double VectorLimit=FMath::Min(FMath::Abs(C.EscMaxYawMomentNm)*TvMomentScaleFromEsc,TvMaxMomentCapNm);
            Out.VectorYawMomentNm=FMath::Clamp(
                .5*FMath::Max(MinTrackM,C.TrackM)*Out.VectorBias*RearGrip,-VectorLimit,VectorLimit);
        }
        // Coast / regen torque vectoring: on lift-off or trail-braking, bias
        // rear regen toward the inside rear wheel (positive right-turn moment
        // = more regen on RR, less on RL -> negative RL/positive RR regen bias).
        if (Throttle<TvCoastThrottleMax && Speed>=C.EscMinSpeedMps)
        {
            Out.RegenVectorBias=Clamp(RawBias*TvRegenBiasScale,-FMath::Max(0.,C.VectorBiasMax),FMath::Max(0.,C.VectorBiasMax));
        }
    }

    // --- Launch control: preload/hold + armed standstill ramp ----------------
    if (C.LaunchLevel>EpsilonSmall)
    {
        const bool bPreloadHold=(In.bLaunchHold || (Throttle>LaunchHoldMinThrottle && Brake>LaunchHoldMinBrake && In.bLaunchArmed)) && Speed<LaunchStandstillSpeedMps;
        if (bPreloadHold)
        {
            S.bLaunchActive=true;
            S.bLaunchArmed=true;
            S.bLaunchAborted=false;
            S.LaunchTimer=0.;
            S.LaunchAbortTime=0.;
            S.LaunchHoldTime+=Dt;
            S.LaunchStage=3; // Preload / brake-hold staging
            Out.LaunchScale=FMath::Clamp(C.LaunchInitialScale*LaunchPreloadScaleFactor,LaunchScaleFloor,1.);
            const double BaseTarget=(C.LaunchMode>0 && C.LaunchTargetSlipRatio>0.) ?
                C.LaunchTargetSlipRatio : C.TcTargetSlipRatio;
            Out.LaunchTargetSlipRatio=WheelTarget(0,BaseTarget);
        }
        else if (!S.bLaunchActive && !S.bLaunchArmed && In.bLaunchArmed && Throttle>LaunchArmMinThrottle && Brake<LaunchArmMaxBrake && Speed<LaunchStandstillSpeedMps)
        {
            S.bLaunchActive=true;
            S.bLaunchArmed=true;
            S.bLaunchAborted=false;
            S.LaunchTimer=0.;
            S.LaunchAbortTime=0.;
            S.LaunchHoldTime=0.;
            S.LaunchStage=1;
            ++S.LaunchRuns;
        }
        if (Speed<LaunchStandstillSpeedMps && !In.bLaunchArmed && !bPreloadHold && Throttle<LaunchResetThrottleMax) { S.bLaunchArmed=false; S.bLaunchAborted=false; }
        if (S.bLaunchActive && !bPreloadHold)
        {
            if (S.LaunchStage==3) { ++S.LaunchRuns; S.LaunchStage=1; }
            const double Slip=FMath::Max(FMath::Max(WheelSlip(0),WheelSlip(1)),
                FMath::Max(WheelSlip(2),WheelSlip(3)));
            S.LaunchTimer+=Dt;
            const double Ramp=C.LaunchRampSeconds>EpsilonSmall ?
                FMath::Clamp(S.LaunchTimer/C.LaunchRampSeconds,0.,1.) : 1.;
            const double Initial=FMath::Clamp(C.LaunchInitialScale,LaunchScaleFloor,1.);
            Out.LaunchScale=FMath::Lerp(Initial,1.,FMath::SmoothStep(0.,1.,Ramp));
            S.LaunchHoldTime+=Dt;
            S.LaunchStage=Ramp>=1. ? 2 : 1;
            // Launch traction limit keeps wheelspin near the TC target.
            const double BaseTarget=(C.LaunchMode>0 && C.LaunchTargetSlipRatio>0.) ?
                C.LaunchTargetSlipRatio : C.TcTargetSlipRatio;
            Out.LaunchTargetSlipRatio=WheelTarget(0,BaseTarget);
            for (int32 I=0; I<4; ++I)
            {
                if (!In.bDrivenWheel[I]) continue;
                const double WheelTargetI=WheelTarget(I,BaseTarget);
                const double Over=(WheelSlip(I)-WheelTargetI)/FMath::Max(MinBaseTargetSlip,WheelTargetI);
                if (Over>0.)
                {
                    const double Cut=FMath::Clamp(Over*LaunchSlipCutGain,.0,C.TcMaxCut);
                    Out.DriveCut[I]=FMath::Max(Out.DriveCut[I],Cut);
                }
            }
            if (Slip>C.LaunchAbortSlipRatio)
            {
                S.LaunchAbortTime+=Dt;
                if (S.LaunchAbortTime>=C.LaunchAbortSeconds)
                {
                    S.bLaunchActive=false;
                    S.bLaunchAborted=true;
                    ++S.LaunchAborts;
                    Out.bLaunchAborted=true;
                    Out.LaunchScale=1.;
                    S.LaunchStage=4;
                }
            }
            else S.LaunchAbortTime=0.;
            if (Speed>C.LaunchEndSpeedMps||S.LaunchTimer>C.LaunchRampSeconds+LaunchMaxTimeoutMarginS)
            {
                S.bLaunchActive=false;
                S.LaunchStage=0;
            }
        }
    }
    Out.bLaunchActive=S.bLaunchActive;
    if (!Out.bLaunchActive) Out.LaunchScale=1.;
    Out.LaunchStage=S.LaunchStage;
    for (int32 I=0; I<4; ++I) Out.DriveCut[I]=Clamp(Out.DriveCut[I],0.,1.);
    return Out;
}
}
