#include "TourAssists.h"
#include "TourDrivetrain.h"

namespace TourAssists
{
namespace
{
inline double FiniteOr(double V,double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V,double Lo,double Hi) { return FMath::Clamp(FiniteOr(V,Lo),Lo,Hi); }
}

FConfig FConfig::ForMode(TourDrivetrain::EDriveMode Mode)
{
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
    case TourDrivetrain::EDriveMode::Comfort: C.EscLevel=.80; break;
    case TourDrivetrain::EDriveMode::Sport: C.EscLevel=.45; break;
    case TourDrivetrain::EDriveMode::Race: C.EscLevel=.20; break;
    case TourDrivetrain::EDriveMode::Wet: C.EscLevel=.95; break;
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
    // Subtle modern GT behaviour: TC only trims combined-slip excursions
    // (target > the calibrated 0.10 peak so straight-line acceleration is
    // preserved), ESC intervenes above a ~4 degree sideslip / yaw deadband
    // with bounded yaw moment and brake-based vectoring, and launch control
    // arms with a neutral ramp so the calibrated 0-100/400 m envelope holds.
    FConfig C;
    C.Mode=int32(TourDrivetrain::EDriveMode::Sport);
    C.TcLevel=.25;
    C.TcTargetSlipRatio=.11;
    // P4: SU7 Ultra EV eTCS uses ~60/s (~16.7 ms) direct inverter torque modulation.
    C.TcSlewUpPerS=Constants::EvEtcsSlewUpPerS;
    C.TcSlewDownPerS=Constants::EvEtcsSlewDownPerS;
    C.TcMaxCut=.60;
    C.TcMinSpeedMps=2.;
    C.EscLevel=.35;
    C.EscYawGainNmPerRadS=900.;
    C.EscSideslipGainNmPerRad=1800.;
    C.EscMaxYawMomentNm=900.;
    C.EscFilteredYawTau=.04;
    C.EscSideslipThresholdRad=.075;
    C.EscMinSpeedMps=8.;
    C.EscYawDeadbandRad=.02;
    C.EscBrakeShare=.55;
    C.EscBrakeFrontShare=.55;
    C.EscMaxDriveCut=.35;
    C.UndersteerGradient=.0022;
    C.WheelbaseM=3.0;
    C.TrackM=1.70;
    C.LaunchLevel=1.;
    C.LaunchInitialScale=1.;
    C.LaunchRampSeconds=.5;
    C.LaunchAbortSlipRatio=.45;
    C.LaunchAbortSeconds=.15;
    C.LaunchEndSpeedMps=28.;
    C.VectorLevel=.30;
    // Step 3 / P1: production-safe extensions with physically grounded <1.0
    // low-grip surface slip target scales (wet/kerb/grass peak below dry slip).
    C.TcIntegralGainPerS=.5;
    C.TcIntegralMax=.15;
    C.TcFeedForwardGain=.20;
    C.TcWetTargetSlipScale=Constants::TcWetTargetSlipScale;
    C.TcKerbTargetSlipScale=Constants::TcKerbTargetSlipScale;
    C.TcGrassTargetSlipScale=Constants::TcGrassTargetSlipScale;
    C.TcLowSpeedTargetSlipScale=1.0;
    C.EscSpeedScheduleMps=0.;
    C.EscHighSpeedGainScale=1.0;
    C.EscMaxBrakeCapacityShare=.80;
    C.EscRegenCut=.20;
    C.VectorBiasMax=.25;
    C.LaunchMode=0;
    C.LaunchTargetSlipRatio=.11;
    C.LaunchSurfaceSlipScale=.90;
    C.Preset=int32(EPreset::Default);
    C.bIceIgnitionCut=false;
    C.Tc2Level=-1.0;
    C.TcIgnitionCutPeriodS=Constants::IceIgnitionCutPeriodS;
    return C;
}

FConfig FConfig::ForPreset(EPreset Preset)
{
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
        C.TcIntegralGainPerS = Preset == EPreset::Wet ? .9 : (Preset == EPreset::Comfort ? .8 : .5);
        C.TcIntegralMax = .18;
        C.TcFeedForwardGain = Preset == EPreset::Race ? .15 : .30;
        C.TcWetTargetSlipScale = Preset == EPreset::Wet ? Constants::TcWetPresetSlipScale : Constants::TcWetTargetSlipScale;
        C.TcKerbTargetSlipScale = Constants::TcKerbTargetSlipScale;
        C.TcGrassTargetSlipScale = Constants::TcGrassTargetSlipScale;
        C.EscLateralGainNmPerMps2 = Preset == EPreset::Race ? .22 : .35;
        C.EscYawAccelGainNmPerRadS2 = .35;
        C.EscSteerRateGainNmPerRad = .08;
        C.EscRollGainNmPerRad = .25;
        C.EscSpeedScheduleMps = 60.;
        C.EscHighSpeedGainScale = 1.30;
        C.EscMaxBrakeCapacityShare = .80;
        C.EscRegenCut = .25;
        C.VectorBiasMax = .30;
        C.LaunchMode = Preset == EPreset::Wet ? 0 : (Preset == EPreset::Race ? 2 : 1);
        C.LaunchTargetSlipRatio = Preset == EPreset::Race ? .13 : .11;
        C.LaunchSurfaceSlipScale = .90;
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
    const double V=FMath::Max(0.,FiniteOr(SpeedMps,0.));
    const double S=FMath::Clamp(FiniteOr(SteerRad,0.),-.6,.6);
    const double Wb=FMath::Max(.5,FiniteOr(C.WheelbaseM,3.));
    const double K=FMath::Clamp(FiniteOr(C.UndersteerGradient,0.),0.,.05);
    return V*FMath::Tan(S)/FMath::Max(.5,Wb+K*V*V);
}

FOutput Step(FState& S,const FConfig& C,const FInput& In)
{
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
        if (DepthMm>1.5 && C.TcWetTargetSlipScale!=1.)
        {
            // Standing-water puddle (>1.5 mm): gently tighten TC slip target further.
            const double PuddleFrac=Clamp((DepthMm-1.5)/3.5,0.,1.);
            SurfaceScale=FMath::Min(SurfaceScale,FMath::Lerp(C.TcWetTargetSlipScale,C.TcGrassTargetSlipScale,PuddleFrac*0.5));
        }
        if (In.SurfaceKind[I]==1)
            SurfaceScale=FMath::Min(SurfaceScale,C.TcWetTargetSlipScale);
        else if (In.SurfaceKind[I]==2 || In.SurfaceKind[I]==6)
            SurfaceScale=FMath::Min(SurfaceScale,C.TcKerbTargetSlipScale);
        else if (In.SurfaceKind[I]==3 || In.SurfaceKind[I]==4)
            SurfaceScale=FMath::Min(SurfaceScale,C.TcGrassTargetSlipScale);
        const double Mu=Clamp(In.SurfaceMuScale[I],Constants::TcSurfaceMuLowRef,1.5);
        if (Mu<Constants::TcSurfaceMuHighRef && C.TcGrassTargetSlipScale!=1.)
        {
            const double MuFrac=Clamp((Mu-Constants::TcSurfaceMuLowRef)/
                (Constants::TcSurfaceMuHighRef-Constants::TcSurfaceMuLowRef),0.,1.);
            SurfaceScale=FMath::Min(SurfaceScale,FMath::Lerp(C.TcGrassTargetSlipScale,1.,MuFrac));
        }
        double T=FMath::Max(Constants::TcMinTargetSlipRatio,FMath::Max(.01,BaseTarget)*SurfaceScale);
        if (C.TcLowSpeedTargetSlipScale!=1. && Speed<10.)
            T*=FMath::Lerp(C.TcLowSpeedTargetSlipScale,1.,Clamp(Speed/10.,0.,1.));
        return FMath::Max(Constants::TcMinTargetSlipRatio,T);
    };

    // --- Traction control: slip-target per-wheel torque cut -----------------
    // P4: Huracan GT3 ICE dual-stage TC1 (slip+yaw trigger) + TC2 (cut severity
    // with discrete 20 ms cylinder-bank ignition-cut modulation) vs Xiaomi SU7
    // Ultra EV ultra-fast smooth eTCS (~60/s, 15-17 ms direct inverter slew).
    const bool bTcAllowed=C.TcLevel>1.e-6 && Brake<.05 && Speed>=C.TcMinSpeedMps;
    const double Tc1=Clamp(C.TcLevel,0.,1.);
    const double Tc2=(C.Tc2Level>=0.) ? Clamp(C.Tc2Level,0.,1.) : Tc1;
    const double IceBaseTarget=FMath::Lerp(Constants::IceTc1SlipTargetMax,Constants::IceTc1SlipTargetMin,Tc1);
    const double IceMaxCutAuth=FMath::Min(C.TcMaxCut,
        FMath::Lerp(Constants::IceTc2MinCutAuthority,Constants::IceTc2MaxCutAuthority,Tc2));
    const double IcePeriodS=FMath::Clamp(FiniteOr(C.TcIgnitionCutPeriodS,Constants::IceIgnitionCutPeriodS),.010,.050);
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
                In.WheelGripN[I]>1. && WheelRadius>1.e-3)
            {
                const double GripTorque=In.WheelGripN[I]*WheelRadius;
                FF=Clamp((In.WheelDriveTorqueRequestNm[I]-GripTorque)/FMath::Max(1.,GripTorque),0.,2.)
                    *C.TcFeedForwardGain;
            }
            if (C.TcIntegralGainPerS>0.)
            {
                const double Rate=Excess>=0. ? C.TcIntegralGainPerS : C.TcIntegralGainPerS*2.;
                S.TcIntegral[I]=Clamp(S.TcIntegral[I]+Clamp(Excess,-2.,2.)*Rate*Dt,
                    0.,FMath::Max(0.,C.TcIntegralMax));
            }
            else S.TcIntegral[I]=0.;
            const double CutCeiling=C.bIceIgnitionCut ? IceMaxCutAuth : C.TcMaxCut;
            const double PropGain=C.bIceIgnitionCut ? (0.45+0.55*Tc2) : C.TcLevel;
            const double Prop=Excess>0. ? PropGain*Excess*CutCeiling : 0.;
            const double Desired=Excess>0. ? FMath::Clamp(Prop+FF+S.TcIntegral[I],0.,CutCeiling) : 0.;
            const double Old=Clamp(S.TcCut[I],0.,CutCeiling);
            const double StepRate=Desired>Old ? C.TcSlewUpPerS*Dt : C.TcSlewDownPerS*Dt;
            BaseCut=Old+FMath::Clamp(Desired-Old,-StepRate,StepRate);
            BaseCut=Clamp(BaseCut,0.,CutCeiling);
            if (BaseCut>.02&&Old<=.02) ++S.TcEvents;
        }
        else S.TcIntegral[I]=0.;
        S.TcCut[I]=BaseCut;
        BaseCuts[I]=BaseCut;
        S.TcLastWheelSlip[I]=WheelSlip(I);
        Out.TcIntegral[I]=S.TcIntegral[I];
        MaxBaseCut=FMath::Max(MaxBaseCut,BaseCut);
    }
    if (C.bIceIgnitionCut && MaxBaseCut>.005)
        S.TcIgnitionPhaseS=FMath::Fmod(S.TcIgnitionPhaseS+Dt,IcePeriodS);
    else
        S.TcIgnitionPhaseS=0.;
    double MaxSlipCut=0.;
    bool bAnyIgnitionPulse=false;
    for (int32 I=0; I<4; ++I)
    {
        double AppliedCut=BaseCuts[I];
        if (C.bIceIgnitionCut && BaseCuts[I]>.005)
        {
            // Mean-preserving discrete 20 ms ignition-cut modulation:
            // Duty * PeakCut + (1 - Duty) * FloorCut == BaseCut.
            const double FloorCut=BaseCuts[I]*Constants::IceSparkRetardFloorFrac;
            const double PeakCut=FMath::Min(IceMaxCutAuth,FMath::Max(BaseCuts[I]*1.45,BaseCuts[I]+0.12));
            const double Duty=(PeakCut>FloorCut+1.e-6) ? Clamp((BaseCuts[I]-FloorCut)/(PeakCut-FloorCut),0.,1.) : 1.;
            const bool bPulseOn=S.TcIgnitionPhaseS<Duty*IcePeriodS;
            AppliedCut=bPulseOn ? PeakCut : FloorCut;
            bAnyIgnitionPulse=bAnyIgnitionPulse || bPulseOn;
        }
        Out.DriveCut[I]=AppliedCut;
        MaxSlipCut=FMath::Max(MaxSlipCut,AppliedCut);
    }
    Out.TcCut=MaxSlipCut;
    Out.bTcActive=MaxBaseCut>.001 || MaxSlipCut>.001;
    Out.bTcIgnitionCutPulse=C.bIceIgnitionCut && bAnyIgnitionPulse;
    const double IntensityDenom=FMath::Max(.15,C.bIceIgnitionCut ? IceMaxCutAuth : C.TcMaxCut);
    Out.TcCutIntensity=Out.bTcActive ? Clamp(MaxSlipCut/IntensityDenom,0.,1.) : 0.;

    // --- Stability control: yaw-rate + sideslip feedback ---------------------
    const double FilterAlpha=1.-FMath::Exp(-Dt/FMath::Max(.01,C.EscFilteredYawTau));
    S.EscFilteredYawRate+=(YawRate-S.EscFilteredYawRate)*FilterAlpha;
    Out.YawRateErrorRad=Out.YawRateTargetRad-S.EscFilteredYawRate;
    const bool bEscAllowed=C.EscLevel>1.e-6 && Speed>=C.EscMinSpeedMps;
    const double SpeedSched=C.EscSpeedScheduleMps>1.e-6 ?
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
        if (YawExcess>0.||SideslipExcess>0.||FMath::Abs(AuxMoment)*C.EscLevel>1.)
        {
            // Positive moment = right-turn yaw. Both yaw-rate error and body
            // sideslip (velocity to the right of the nose) are corrected by a
            // moment in their own sign direction (right turn target with
            // understeer -> positive moment; oversteer right turn -> negative
            // sideslip and yaw overshoot -> negative moment).
            double Moment=C.EscLevel*(C.EscYawGainNmPerRadS*(YawExcess*FMath::Sign(Out.YawRateErrorRad))
                +C.EscSideslipGainNmPerRad*Sideslip*FMath::Clamp(SideslipExcess/FMath::Max(.01,C.EscSideslipThresholdRad),0.,3.)
                +AuxMoment)*SpeedSched;
            Moment=Clamp(Moment,-FMath::Abs(C.EscMaxYawMomentNm),FMath::Abs(C.EscMaxYawMomentNm));
            Out.YawMomentRequestNm=Moment;
            Out.bEscActive=FMath::Abs(Moment)>1.;
            if (Out.bEscActive && FMath::Abs(S.LastYawMoment)<=1.) ++S.EscEvents;
            // Brake-based yaw moment: braking the right wheels (y = +track/2)
            // produces a positive right-turn yaw moment; braking the left
            // wheels produces a negative left-turn moment. P1 fix: scale by
            // EscBrakeShare and actual In.WheelRadiusM instead of hardcoded 0.35 m.
            const double BrakeShare=Clamp(C.EscBrakeShare,0.,1.);
            const double ForceDelta=FMath::Abs(Moment)*BrakeShare/FMath::Max(.5,C.TrackM);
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
                FMath::Clamp(SideslipExcess/FMath::Max(.01,C.EscSideslipThresholdRad),0.,1.);
            Out.EscDriveCut=DriveCut;
            if (DriveCut>0.)
                for (int32 I=0; I<4; ++I)
                    if (In.bDrivenWheel[I])
                        Out.DriveCut[I]=FMath::Max(Out.DriveCut[I],DriveCut);
            if (Out.bEscActive && C.EscRegenCut>1.e-6)
            {
                const double Activity=Clamp(FMath::Abs(Moment)/FMath::Max(1.,C.EscMaxYawMomentNm),0.,1.);
                Out.RegenScale=1.-Clamp(C.EscRegenCut,0.,.5)*C.EscLevel*Activity;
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
    const double TvHeadroom=Clamp((FiniteOr(In.BatterySoc,.85)-.08)/.15,.25,1.)*
        Clamp(FiniteOr(In.MotorThermalScale,1.),.25,1.);
    if (C.VectorLevel>1.e-6 && Speed>=C.TcMinSpeedMps &&
        (In.bDrivenWheel[2]||In.bDrivenWheel[3]))
    {
        const double YawScale=FMath::Max(.05,C.EscYawDeadbandRad*4.);
        const double YawNorm=Clamp(Out.YawRateErrorRad/YawScale,-3.,3.);
        const double SteerNorm=Clamp(Steer/.25,-1.,1.);
        const double RawBias=C.VectorLevel*(.75*YawNorm+.35*SteerNorm)*TvHeadroom;
        if (Brake<.05)
        {
            Out.VectorBias=Clamp(RawBias,-FMath::Max(0.,C.VectorBiasMax),FMath::Max(0.,C.VectorBiasMax));
            const double RearGrip=FMath::Max(0.,In.WheelGripN[2]+In.WheelGripN[3]);
            const double VectorLimit=FMath::Min(FMath::Abs(C.EscMaxYawMomentNm)*2.,1800.);
            Out.VectorYawMomentNm=FMath::Clamp(
                .5*FMath::Max(.5,C.TrackM)*Out.VectorBias*RearGrip,-VectorLimit,VectorLimit);
        }
        // Coast / regen torque vectoring: on lift-off or trail-braking, bias
        // rear regen toward the inside rear wheel (positive right-turn moment
        // = more regen on RR, less on RL -> negative RL/positive RR regen bias).
        if (Throttle<.05 && Speed>=C.EscMinSpeedMps)
        {
            Out.RegenVectorBias=Clamp(RawBias*.6,-FMath::Max(0.,C.VectorBiasMax),FMath::Max(0.,C.VectorBiasMax));
        }
    }

    // --- Launch control: preload/hold + armed standstill ramp ----------------
    if (C.LaunchLevel>1.e-6)
    {
        const bool bPreloadHold=(In.bLaunchHold || (Throttle>.85 && Brake>.20 && In.bLaunchArmed)) && Speed<1.;
        if (bPreloadHold)
        {
            S.bLaunchActive=true;
            S.bLaunchArmed=true;
            S.bLaunchAborted=false;
            S.LaunchTimer=0.;
            S.LaunchAbortTime=0.;
            S.LaunchHoldTime+=Dt;
            S.LaunchStage=3; // Preload / brake-hold staging
            Out.LaunchScale=FMath::Clamp(C.LaunchInitialScale*.5,.05,1.);
            const double BaseTarget=(C.LaunchMode>0 && C.LaunchTargetSlipRatio>0.) ?
                C.LaunchTargetSlipRatio : C.TcTargetSlipRatio;
            Out.LaunchTargetSlipRatio=WheelTarget(0,BaseTarget);
        }
        else if (!S.bLaunchActive && !S.bLaunchArmed && In.bLaunchArmed && Throttle>.9 && Brake<.05 && Speed<1.)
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
        if (Speed<1. && !In.bLaunchArmed && !bPreloadHold && Throttle<.1) { S.bLaunchArmed=false; S.bLaunchAborted=false; }
        if (S.bLaunchActive && !bPreloadHold)
        {
            if (S.LaunchStage==3) { ++S.LaunchRuns; S.LaunchStage=1; }
            const double Slip=FMath::Max(FMath::Max(WheelSlip(0),WheelSlip(1)),
                FMath::Max(WheelSlip(2),WheelSlip(3)));
            S.LaunchTimer+=Dt;
            const double Ramp=C.LaunchRampSeconds>1.e-6 ?
                FMath::Clamp(S.LaunchTimer/C.LaunchRampSeconds,0.,1.) : 1.;
            const double Initial=FMath::Clamp(C.LaunchInitialScale,.05,1.);
            Out.LaunchScale=FMath::Lerp(Initial,1.,FMath::SmoothStep(0.,1.,Ramp));
            S.LaunchHoldTime+=Dt;
            S.LaunchStage=Ramp>=1. ? 2 : 1;
            // Launch traction limit keeps wheelspin near the TC target.
            const double BaseTarget=(C.LaunchMode>0 && C.LaunchTargetSlipRatio>0.) ?
                C.LaunchTargetSlipRatio : C.TcTargetSlipRatio;
            Out.LaunchTargetSlipRatio=WheelTarget(0,BaseTarget);
            const double Target=Out.LaunchTargetSlipRatio;
            for (int32 I=0; I<4; ++I)
            {
                if (!In.bDrivenWheel[I]) continue;
                const double WheelTargetI=WheelTarget(I,BaseTarget);
                const double Over=(WheelSlip(I)-WheelTargetI)/FMath::Max(.01,WheelTargetI);
                if (Over>0.)
                {
                    const double Cut=FMath::Clamp(Over*.8,.0,C.TcMaxCut);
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
            if (Speed>C.LaunchEndSpeedMps||S.LaunchTimer>C.LaunchRampSeconds+10.)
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
