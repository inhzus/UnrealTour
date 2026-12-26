#include "TourSteering.h"

namespace TourSteering
{
namespace
{
inline double FiniteOr(double V,double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V,double Lo,double Hi) { return FMath::Clamp(FiniteOr(V,Lo),Lo,Hi); }
}

FAnglePair Ackermann(double CenterAngleRad,const FSteerGeometry& G)
{
    FAnglePair Out;
    const double Center=Clamp(CenterAngleRad,-1.2,1.2);
    const double Wb=FMath::Max(.5,FiniteOr(G.WheelbaseM,3.));
    const double Track=FMath::Max(.5,FiniteOr(G.TrackM,1.7));
    const double Ack=Clamp(G.AckermannFactor,0.,1.);
    if (FMath::Abs(Center)<1.e-9) return Out;
    const double Sign=Center>=0. ? 1. : -1.;
    const double AbsC=FMath::Abs(Center);
    // Full Ackermann geometry from the turn centre on the rear axle line.
    const double Radius=Wb/FMath::Max(1.e-6,FMath::Tan(AbsC));
    const double InnerFull=FMath::Atan2(Wb,FMath::Max(.1,Radius-Track*.5));
    const double OuterFull=FMath::Atan2(Wb,FMath::Max(.1,Radius+Track*.5));
    const double Inner=AbsC+Ack*(InnerFull-AbsC);
    const double Outer=AbsC+Ack*(OuterFull-AbsC);
    Out.InnerRad=Sign*Inner;
    Out.OuterRad=Sign*Outer;
    return Out;
}

double PhysicalSteerLimitDeg(double SpeedMps,double WheelbaseM,double MaxLockDeg,
    double PeakSlipAngleDeg,double MaxLatAccelMps2,const FSteerEnvelopeParams& Params)
{
    const double V=FMath::Max(1.,FMath::Abs(FiniteOr(SpeedMps,0.)));
    const double L=FMath::Max(1.,FiniteOr(WheelbaseM,2.65));
    const double Ay=FMath::Max(2.,FiniteOr(MaxLatAccelMps2,20.));
    const double PeakAlpha=FMath::Max(2.,FiniteOr(PeakSlipAngleDeg,7.16));
    const double MaxLock=FMath::Clamp(FiniteOr(MaxLockDeg,26.),PeakAlpha,40.);
    const double Reserve=FMath::Clamp(FiniteOr(Params.SlipAngleReserveScale,1.15),.5,2.0);
    const double FloorScale=FMath::Clamp(FiniteOr(Params.MinSlipFloorScale,.85),.2,Reserve);
    const double KinDeg=FMath::RadiansToDegrees(FMath::Atan(L*Ay/(V*V)));
    return FMath::Clamp(KinDeg+PeakAlpha*Reserve,PeakAlpha*FloorScale,MaxLock);
}

double HighSpeedAuthorityScale(double SpeedMps,double Demand,double YawRateRadS,double SideslipRad,
    const FHighSpeedSteerParams& Params)
{
    const double V=FMath::Abs(FiniteOr(SpeedMps,0.));
    const double StartV=FMath::Max(5.,FiniteOr(Params.TaperStartSpeedMps,33.33));
    const double EndV=FMath::Max(StartV+5.,FiniteOr(Params.TaperEndSpeedMps,65.28));
    const double MinScale=Clamp(Params.HighSpeedAuthorityScale,.35,1.);
    const double Taper=FMath::SmoothStep(StartV,EndV,V);
    const double BaseScale=FMath::Lerp(1.,MinScale,Taper);
    if (BaseScale>=1.-1e-9) return 1.;
    const double Cmd=Clamp(Demand,-1.,1.);
    if (FMath::Abs(Cmd)<=1e-6) return BaseScale;
    const double Yaw=FiniteOr(YawRateRadS,0.);
    const double Slip=FiniteOr(SideslipRad,0.);
    const double YawStart=FMath::Max(1e-3,FiniteOr(Params.CountersteerYawStartRadS,.12));
    const double YawFull=FMath::Max(YawStart+1e-3,FiniteOr(Params.CountersteerYawFullRadS,.35));
    const double SlipStart=FMath::Max(1e-3,FiniteOr(Params.CountersteerSlipStartRad,.035));
    const double SlipFull=FMath::Max(SlipStart+1e-3,FiniteOr(Params.CountersteerSlipFullRad,.105));
    // UE frame (+X forward, +Y right, +Z yaw right):
    // Right oversteer has Yaw > 0 and Slip = atan2(V.Right, V.Fwd) < 0;
    // countersteering left (Cmd < 0) has Cmd*Yaw < 0 and Cmd*Slip > 0.
    const double YawCounter=(Cmd*Yaw<0.) ? FMath::SmoothStep(YawStart,YawFull,FMath::Abs(Yaw)) : 0.;
    const double SlipCounter=(Cmd*Slip>0.) ? FMath::SmoothStep(SlipStart,SlipFull,FMath::Abs(Slip)) : 0.;
    const double CounterBlend=FMath::Max(YawCounter,SlipCounter);
    return FMath::Lerp(BaseScale,1.,CounterBlend);
}

double SpeedScaledDemand(double Demand,double SpeedMps,double YawRateRadS,double SideslipRad,
    const FHighSpeedSteerParams& Params)
{
    const double Cmd=Clamp(Demand,-1.,1.);
    const double Scale=HighSpeedAuthorityScale(SpeedMps,Cmd,YawRateRadS,SideslipRad,Params);
    return Clamp(Cmd*Scale,-1.,1.);
}

double CenterAngleFromSteeringWheel(double SteeringWheelRad,const FSteerGeometry& G)
{
    const double Ratio=FMath::Max(.5,FiniteOr(G.SteeringRatio,13.5));
    const double MaxSteer=FMath::Max(.05,FiniteOr(G.MaxSteerRad,.55));
    return Clamp(SteeringWheelRad/Ratio,-MaxSteer,MaxSteer);
}

double SteeringWheelFromCenterAngle(double CenterAngleRad,const FSteerGeometry& G)
{
    const double Ratio=FMath::Max(.5,FiniteOr(G.SteeringRatio,13.5));
    const double MaxSteer=FMath::Max(.05,FiniteOr(G.MaxSteerRad,.55));
    return Clamp(CenterAngleRad,-MaxSteer,MaxSteer)*Ratio;
}

FSteerFeedback FeedbackFromTire(double LateralForceN,double TireAlignTorqueNm,double SlipAngleRad,
    const FSteerGeometry& G,double FfbPeakTorqueNm,double ServoTorqueLimitNm)
{
    FSteerFeedback Out;
    const double Wb=FMath::Max(.5,FiniteOr(G.WheelbaseM,3.));
    const double Trail=FMath::Abs(FiniteOr(G.MechanicalTrailM,.017))+
        FMath::Abs(FiniteOr(G.CasterTrailM,.02));
    const double Ratio=FMath::Max(.5,FiniteOr(G.SteeringRatio,13.5));
    Out.TireAlignTorqueNm=FiniteOr(TireAlignTorqueNm,0.);
    // Kingpin moment combines pneumatic/aligning torque with the lateral force
    // acting through mechanical + caster trail; servo clamps the assist.
    Out.KingpinMomentNm=FiniteOr(LateralForceN,0.)*Trail+Out.TireAlignTorqueNm;
    Out.SteeringWheelTorqueNm=FMath::Clamp(Out.KingpinMomentNm/Ratio,
        -FMath::Abs(ServoTorqueLimitNm),FMath::Abs(ServoTorqueLimitNm));
    const double Peak=FMath::Max(1.e-6,FiniteOr(FfbPeakTorqueNm,DefaultFfbPeakTorqueNm));
    Out.FfbNormalized=FMath::Clamp(Out.SteeringWheelTorqueNm/Peak,-1.,1.);
    (void)SlipAngleRad;
    (void)Wb;
    return Out;
}

double EvalEpsTorqueNm(double RackTorqueNm,double SpeedMps,const FEpsParams& Eps)
{
    const double Rack=FiniteOr(RackTorqueNm,0.);
    if (!Eps.bEnabled || FMath::Abs(Rack)<=1.e-12) return 0.;
    const double V=FMath::Abs(FiniteOr(SpeedMps,0.));
    const double VLo=FMath::Max(0.,FiniteOr(Eps.SpeedLowMps,DefaultEpsSpeedLowMps));
    const double VHi=FMath::Max(VLo+1.,FiniteOr(Eps.SpeedHighMps,DefaultEpsSpeedHighMps));
    const double AlphaLo=Clamp(Eps.AssistLowSpeed,0.,DefaultEpsMaxAssistFraction);
    const double AlphaHi=Clamp(Eps.AssistHighSpeed,0.,DefaultEpsMaxAssistFraction);
    const double Blend=FMath::SmoothStep(VLo,VHi,V);
    const double Alpha=FMath::Lerp(AlphaLo,AlphaHi,Blend);
    const double MaxAssist=FMath::Max(1.e-3,FiniteOr(Eps.MaxAssistTorqueNm,DefaultEpsMaxAssistTorqueNm));
    return MaxAssist*FMath::Tanh((Alpha*Rack)/MaxAssist);
}

FSteerFeedback FeedbackFromFrontAxle(const FAxleSteerForces& Axle,
    const FSteerGeometry& Geom,double SpeedMps,const FEpsParams& Eps)
{
    FSteerFeedback Out;
    const double Ratio=FMath::Max(.5,FiniteOr(Geom.SteeringRatio,DefaultSteeringRatio));
    const double TrailM=FiniteOr(Geom.MechanicalTrailM,Gt3MechanicalTrailM);
    const double ScrubM=FiniteOr(Geom.ScrubRadiusM,Gt3ScrubRadiusM);
    const double LeftFx=FiniteOr(Axle.LeftFxN,0.);
    const double LeftFy=FiniteOr(Axle.LeftFyN,0.);
    const double LeftMz=FiniteOr(Axle.LeftAlignTorqueNm,0.);
    const double RightFx=FiniteOr(Axle.RightFxN,0.);
    const double RightFy=FiniteOr(Axle.RightFyN,0.);
    const double RightMz=FiniteOr(Axle.RightAlignTorqueNm,0.);

    Out.TireAlignTorqueNm=LeftMz+RightMz;
    // UE (+X fwd, +Y right, +Z up) driver-resisting kingpin moment:
    //   M_kp = Fy_L*t_m + Mz_L + Fy_R*t_m + Mz_R - (Fx_L - Fx_R)*r_scrub
    // Pneumatic trail is already embedded in LeftMz/RightMz from TourTire.
    Out.KingpinMomentNm=(LeftFy+RightFy)*TrailM+Out.TireAlignTorqueNm-(LeftFx-RightFx)*ScrubM;

    const double RackTorqueNm=Out.KingpinMomentNm/Ratio;
    const double EpsTorqueNm=EvalEpsTorqueNm(RackTorqueNm,SpeedMps,Eps);
    const double FeltTorqueNm=RackTorqueNm-EpsTorqueNm;
    const double ServoLimit=FMath::Max(1.e-3,FMath::Abs(FiniteOr(Eps.ServoTorqueLimitNm,DefaultServoTorqueLimitNm)));
    Out.SteeringWheelTorqueNm=FMath::Clamp(FeltTorqueNm,-ServoLimit,ServoLimit);
    const double Peak=FMath::Max(1.e-6,FiniteOr(Eps.FfbPeakTorqueNm,DefaultFfbPeakTorqueNm));
    Out.FfbNormalized=FMath::Clamp(Out.SteeringWheelTorqueNm/Peak,-1.,1.);
    return Out;
}

double StepColumn(FColumnState& State,double DriverTorqueNm,double KingpinMomentNm,
    double SpeedMps,double Dt,const FSteerGeometry& Geom,
    const FColumnParams& Col,const FEpsParams& Eps)
{
    State.AngleRad=FiniteOr(State.AngleRad,0.);
    State.OmegaRadS=FiniteOr(State.OmegaRadS,0.);
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return State.AngleRad;

    const double Ratio=FMath::Max(.5,FiniteOr(Geom.SteeringRatio,DefaultSteeringRatio));
    const double Inertia=FMath::Max(1.e-4,FiniteOr(Col.InertiaKgM2,DefaultColumnInertiaKgM2));
    const double ViscDamp=FMath::Max(0.,FiniteOr(Col.DampingNmsPerRad,DefaultColumnDampingNmsPerRad));
    const double Coulomb=FMath::Max(0.,FiniteOr(Col.CoulombFrictionNm,DefaultColumnCoulombFrictionNm));
    const double FricVel=FMath::Max(1.e-3,FiniteOr(Col.FrictionVelRadS,DefaultColumnFrictionVelRadS));
    const double MaxWheel=FMath::Max(.1,FiniteOr(Col.MaxWheelRad,DefaultColumnMaxWheelRad));
    const double StopK=FMath::Max(0.,FiniteOr(Col.StopStiffnessNmPerRad,DefaultColumnStopStiffnessNmPerRad));
    const double StopC=FMath::Max(0.,FiniteOr(Col.StopDampingNmsPerRad,DefaultColumnStopDampingNmsPerRad));
    const double HardClampRad=MaxWheel+DefaultColumnHardClampMarginRad;

    const double DriverT=FiniteOr(DriverTorqueNm,0.);
    const double RackTorqueNm=FiniteOr(KingpinMomentNm,0.)/Ratio;
    const double EpsTorqueNm=EvalEpsTorqueNm(RackTorqueNm,SpeedMps,Eps);
    const double ServoLimit=FMath::Max(1.e-3,FMath::Abs(FiniteOr(Eps.ServoTorqueLimitNm,DefaultServoTorqueLimitNm)));

    // Substep to <= 1/960 s so 60/120/240/960 Hz callers stay frame-rate
    // invariant (< 1%) and unconditionally stable at mechanical end-stops.
    const int32 Substeps=FMath::Clamp(FMath::CeilToInt32(Dt/DefaultColumnMaxSubstepS),1,64);
    const double H=Dt/double(Substeps);
    const double HOverI=H/Inertia;

    for (int32 K=0; K<Substeps; ++K)
    {
        double StopSpringNm=0.;
        double StopDamp=0.;
        double ActiveStopK=0.;
        if (State.AngleRad>MaxWheel)
        {
            StopSpringNm=-StopK*(State.AngleRad-MaxWheel);
            StopDamp=StopC;
            ActiveStopK=StopK;
        }
        else if (State.AngleRad<-MaxWheel)
        {
            StopSpringNm=-StopK*(State.AngleRad+MaxWheel);
            StopDamp=StopC;
            ActiveStopK=StopK;
        }

        const double FricDamp=(FMath::Abs(State.OmegaRadS)>1.e-6)
            ? (Coulomb*FMath::Tanh(State.OmegaRadS/FricVel)/State.OmegaRadS)
            : (Coulomb/FricVel);
        const double TotalDamp=ViscDamp+FricDamp+StopDamp;
        const double NetTorque=DriverT+EpsTorqueNm-RackTorqueNm+StopSpringNm;

        // Implicit damping + implicit end-stop stiffness guarantees spectral
        // radius < 1 for all positive H.
        State.OmegaRadS=(State.OmegaRadS+HOverI*NetTorque)
            /(1.+HOverI*(TotalDamp+H*ActiveStopK));
        State.AngleRad=FMath::Clamp(State.AngleRad+State.OmegaRadS*H,-HardClampRad,HardClampRad);
    }

    State.LastRoadTorqueNm=-RackTorqueNm;
    State.LastEpsTorqueNm=EpsTorqueNm;
    State.LastFeltTorqueNm=FMath::Clamp(RackTorqueNm-EpsTorqueNm,-ServoLimit,ServoLimit);
    return State.AngleRad;
}

double ApplyCurve(double Raw,const FInputFilter& F)
{
    const double X=Clamp(Raw,-1.,1.);
    const double Dead=Clamp(F.Deadzone,0.,.95);
    const double Sign=X>=0. ? 1. : -1.;
    const double AbsX=FMath::Abs(X);
    if (AbsX<=Dead) return 0.;
    const double Normalized=(AbsX-Dead)/FMath::Max(1.e-6,1.-Dead);
    const double Exp=Clamp(F.CurveExponent,.2,4.);
    const double Curve=FMath::Pow(Normalized,Exp);
    const double Mix=Clamp(F.QuadraticMix,0.,1.);
    const double Mixed=FMath::Lerp(Curve,Curve*Curve,Mix);
    return Clamp(Sign*Mixed*FiniteOr(F.LinearScale,1.),-1.,1.);
}

double ApplyPedalCurve(double Raw,double Exponent,double Deadzone)
{
    const double X=Clamp(Raw,0.,1.);
    const double Dead=Clamp(Deadzone,0.,.9);
    if (X<=Dead) return 0.;
    const double Normalized=(X-Dead)/FMath::Max(1.e-6,1.-Dead);
    return Clamp(FMath::Pow(Normalized,Clamp(Exponent,.2,4.)),0.,1.);
}

double StepSteer(FSteerState& S,double TargetRad,double Dt,bool bDigital,const FInputFilter& F)
{
    if (!FMath::IsFinite(Dt) || !(Dt>0.) || !FMath::IsFinite(TargetRad)) return S.AngleRad;
    const double Target=FiniteOr(TargetRad,0.);
    const double Current=FiniteOr(S.AngleRad,0.);
    const double ReturnRate=FMath::Max(.1,FiniteOr(F.ReturnRatePerS,18.));
    const double ReverseRate=FMath::Max(.1,FiniteOr(F.ReverseRatePerS,22.));
    const double DigitalRate=FMath::Max(.1,FiniteOr(F.DigitalRatePerS,5.25));
    const double WheelRate=FMath::Max(.1,FiniteOr(F.WheelRatePerS,16.));
    if (Target==0.)
    {
        S.AngleRad=Current*FMath::Exp(-ReturnRate*Dt);
        return S.AngleRad;
    }
    if (Current*Target<0.)
    {
        const double ToZero=FMath::Loge(FMath::Max(1.e-6,1.-Current/Target))/ReverseRate;
        if (Dt<=ToZero)
        {
            S.AngleRad=Target+(Current-Target)*FMath::Exp(-ReverseRate*Dt);
            return S.AngleRad;
        }
        const double Remaining=Dt-ToZero;
        const double Rate=bDigital ? DigitalRate : WheelRate;
        S.AngleRad=Target*(1.-FMath::Exp(-Rate*Remaining));
        return S.AngleRad;
    }
    const bool bUnwinding=FMath::Abs(Target)<FMath::Abs(Current);
    double Rate;
    if (bDigital)
        Rate=bUnwinding ? ReturnRate : DigitalRate;
    else
        Rate=bUnwinding ? FMath::Max(WheelRate,ReturnRate) : WheelRate;
    // Exact analytical exponential integration: unconditionally stable and
    // frame-rate invariant across 30/60/120 Hz with zero zero-crossing overshoot.
    const double ExpStep=Target+(Current-Target)*FMath::Exp(-Rate*Dt);
    return S.AngleRad=ExpStep;
}

FFeelOutput EvaluateFeel(const FFeelInput& In,double MotionScale)
{
    FFeelOutput Out;
    const double Scale=Clamp(MotionScale,0.,2.);
    const double Speed=FMath::Max(0.,FiniteOr(In.SpeedMps,0.));
    const double SpeedFactor=FMath::Clamp(Speed/60.,0.,1.5);
    Out.FovOffsetDeg=Clamp(4.5*SpeedFactor*Scale,0.,6.);
    Out.HorizonRollDeg=Clamp(-FMath::RadiansToDegrees(FiniteOr(In.RollRad,0.))*.35*Scale,-6.,6.);
    Out.BoomPitchDeg=Clamp(FMath::RadiansToDegrees(FiniteOr(In.PitchRad,0.))*.4*Scale,-4.,4.);
    Out.HeaveOffsetM=Clamp(FiniteOr(In.HeaveM,0.)*.35*Scale,-.08,.08);
    const double G=FiniteOr(In.LateralG,0.)+FiniteOr(In.LongitudinalG,0.);
    Out.ShakeAmplitude=Clamp((.15*FMath::Abs(G)+.4*FMath::Abs(FiniteOr(In.KerbImpulse,0.)))*Scale,0.,1.5);
    return Out;
}

const TCHAR* CountersteerAssistName(ECountersteerAssist Mode)
{
    switch (Mode)
    {
    case ECountersteerAssist::Weak: return TEXT("weak");
    case ECountersteerAssist::Strong: return TEXT("strong");
    default: return TEXT("off");
    }
}

const TCHAR* CountersteerAssistLabel(ECountersteerAssist Mode)
{
    switch (Mode)
    {
    case ECountersteerAssist::Weak: return TEXT("WEAK");
    case ECountersteerAssist::Strong: return TEXT("STRONG");
    default: return TEXT("OFF");
    }
}

ECountersteerAssist ParseCountersteerAssist(const FString& Text)
{
    const FString Lower = Text.TrimStartAndEnd().ToLower();
    if (Lower == TEXT("weak") || Lower == TEXT("low") || Lower == TEXT("1"))
        return ECountersteerAssist::Weak;
    if (Lower == TEXT("strong") || Lower == TEXT("high") || Lower == TEXT("2"))
        return ECountersteerAssist::Strong;
    return ECountersteerAssist::Off;
}

FCountersteerAssistOutput StepCountersteerAssist(FCountersteerAssistState& State,
    const FCountersteerAssistInput& In, const FCountersteerAssistParams& Params)
{
    FCountersteerAssistOutput Out;
    const double DriverRad = FiniteOr(In.DriverSteerRad, 0.);
    if (In.Mode == ECountersteerAssist::Off)
    {
        State.Reset();
        Out.OutputSteerRad = DriverRad;
        Out.IntoSpinDampFactor = 1.;
        return Out;
    }

    const double LimitRad = FMath::Max(1.e-3, FMath::Abs(FiniteOr(In.PhysicalSteerLimitRad, 0.45)));
    const double ClampedDriverRad = Clamp(DriverRad, -LimitRad, LimitRad);
    if (!FMath::IsFinite(In.Dt) || !(In.Dt > 0.))
    {
        Out.OutputSteerRad = ClampedDriverRad;
        Out.AssistOffsetRad = FiniteOr(State.FilteredAssistRad, 0.);
        Out.IntoSpinDampFactor = 1.;
        Out.bActive = State.bActive;
        return Out;
    }

    const double V = FMath::Max(0., FiniteOr(In.SpeedMps, 0.));
    const double Beta = Clamp(FiniteOr(In.SideslipRad, 0.), -UE_DOUBLE_PI * 0.49, UE_DOUBLE_PI * 0.49);
    const double YawRate = FiniteOr(In.YawRateRadS, 0.);
    const double Wb = FMath::Max(0.5, FiniteOr(In.WheelbaseM, 2.65));
    const double RearArm = FMath::Clamp(FiniteOr(In.RearAxleArmM, Wb * 0.5), 0.25, Wb);

    // Kinematic rear-axle slip angle in UE frame (+X fwd, +Y right, +Z yaw right):
    //   V_y,rear = V_y,cg - r * L_r
    // During right oversteer (YawRate > 0, Beta < 0), both Beta and RearSlipRad are negative,
    // so corrective countersteer (steer left) has the same sign as EffSlipRad.
    const double Vx = FMath::Max(1., V * FMath::Cos(Beta));
    const double Vy = V * FMath::Sin(Beta);
    const double RearSlipRad = (V > 0.5) ? FMath::Atan2(Vy - YawRate * RearArm, Vx) : 0.;
    const double RearBlend = Clamp(Params.RearAxleSlipBlend, 0., 1.);
    const double EffSlipRad = FMath::Lerp(Beta, RearSlipRad, RearBlend);

    // Tire-limited bicycle steady-state reference yaw rate from driver's requested road-wheel angle.
    const double Kus = FMath::Clamp(FiniteOr(Params.RefUndersteerGradientS2PerM,
        CountersteerConstants::RefUndersteerGradientS2PerM), 0., 0.05);
    const double MaxRefAy = FMath::Max(1., FiniteOr(Params.RefMaxLatAccelMps2,
        CountersteerConstants::RefMaxLatAccelMps2));
    const double RawRefYaw = (V > 0.5)
        ? (V * FMath::Tan(Clamp(ClampedDriverRad, -0.7, 0.7)) / FMath::Max(0.5, Wb + Kus * V * V))
        : 0.;
    const double RefYawCap = (V > 0.5) ? (MaxRefAy / V) : 0.;
    const double RefYawRadS = Clamp(RawRefYaw, -RefYawCap, RefYawCap);

    const double MinSpeed = FMath::Max(1., FiniteOr(Params.MinSpeedMps, CountersteerConstants::MinSpeedMps));
    const double SpeedSpan = FMath::Max(0.5, FiniteOr(Params.SpeedRampSpanMps, CountersteerConstants::SpeedRampSpanMps));
    const double SpeedGate = FMath::SmoothStep(MinSpeed, MinSpeed + SpeedSpan, V);

    const double SlipDeadband = FMath::Max(1.e-4, FiniteOr(Params.SideslipDeadbandRad,
        CountersteerConstants::SideslipDeadbandRad));
    const double SlipFullDamp = FMath::Max(1.e-3, FiniteOr(Params.SideslipFullDampRad,
        CountersteerConstants::SideslipFullDampRad));
    const double YawDeadband = FMath::Max(1.e-4, FiniteOr(Params.YawRateDeadbandRadS,
        CountersteerConstants::YawRateDeadbandRadS));
    const double YawFullGate = FMath::Max(YawDeadband + 1.e-3, FiniteOr(Params.YawRateFullGateRadS,
        CountersteerConstants::YawRateFullGateRadS));

    const double CatchScale = (In.Mode == ECountersteerAssist::Strong)
        ? Clamp(Params.StrongCatchScale, 0., 1.)
        : Clamp(Params.WeakCatchScale, 0., 1.);
    const double MaxIntoSpinDamp = (In.Mode == ECountersteerAssist::Strong)
        ? Clamp(Params.StrongIntoSpinDamp, 0., 0.90)
        : Clamp(Params.WeakIntoSpinDamp, 0., 0.90);

    // Direction of corrective countersteer (+1 right, -1 left) matches EffSlipRad.
    const double CounterSign = (EffSlipRad >= 0.) ? 1. : -1.;
    // Positive SpinYawRadS confirms chassis yaw is diverging into the slide (Beta * YawRate < 0).
    const double SpinYawRadS = -CounterSign * YawRate;
    const double RefSpinYawRadS = -CounterSign * RefYawRadS;
    const double YawExcessRadS = FMath::Max(0., SpinYawRadS - FMath::Max(0., RefSpinYawRadS));
    const double YawGate = FMath::SmoothStep(YawDeadband, YawFullGate, SpinYawRadS);
    const double SlipExcessRad = FMath::Max(0., FMath::Abs(EffSlipRad) - SlipDeadband);

    double RawTargetRad = 0.;
    double OversteerActivity = 0.;
    if (SpeedGate > 0. && YawGate > 0. && SlipExcessRad > 0.)
    {
        const double SlipGain = FMath::Max(0., FiniteOr(Params.SlipCatchGain, CountersteerConstants::SlipCatchGain));
        const double YawGain = FMath::Max(0., FiniteOr(Params.YawErrorGainS, CountersteerConstants::YawErrorGainS));
        const double IdealCatchMag = SlipExcessRad * SlipGain + YawExcessRadS * YawGain;
        const double MaxAssistRad = LimitRad * Clamp(Params.MaxAssistLockFraction, 0.1, 1.0);
        const double TargetMag = FMath::Min(MaxAssistRad, IdealCatchMag * CatchScale * SpeedGate * YawGate);
        RawTargetRad = CounterSign * TargetMag;
        OversteerActivity = Clamp(SlipExcessRad / SlipFullDamp, 0., 1.) * SpeedGate * YawGate;
    }

    // First-order smoothing + hard slew-rate limit prevents sudden snaps or tank-slapper oscillation.
    const double PrevAssist = FiniteOr(State.FilteredAssistRad, 0.);
    const bool bIncreasing = FMath::Abs(RawTargetRad) > FMath::Abs(PrevAssist) &&
        (RawTargetRad * PrevAssist >= 0.);
    const double Tau = FMath::Max(1.e-3, FiniteOr(bIncreasing ? Params.AttackTauS : Params.ReleaseTauS,
        bIncreasing ? CountersteerConstants::AttackTauS : CountersteerConstants::ReleaseTauS));
    const double Alpha = 1. - FMath::Exp(-In.Dt / Tau);
    const double ExpNext = PrevAssist + (RawTargetRad - PrevAssist) * Alpha;
    const double MaxDelta = FMath::Max(0.05, FiniteOr(Params.MaxSlewRateRadS,
        CountersteerConstants::MaxSlewRateRadS)) * In.Dt;
    const double MaxAssistRad = LimitRad * Clamp(Params.MaxAssistLockFraction, 0.1, 1.0);
    const double NextAssist = Clamp(PrevAssist + Clamp(ExpNext - PrevAssist, -MaxDelta, MaxDelta),
        -MaxAssistRad, MaxAssistRad);

    State.FilteredAssistRad = NextAssist;
    State.LastRearSlipRad = RearSlipRad;
    State.LastYawErrorRadS = YawExcessRadS;

    // Gentle damping of driver input further into the spin; full driver override authority
    // preserved whenever the driver actively countersteers (never fights or double-stacks).
    const double AssistSign = (NextAssist >= 0.) ? 1. : -1.;
    const double AbsAssist = FMath::Abs(NextAssist);
    const double IntoSpinDamp = (AbsAssist > 1.e-5) ? (MaxIntoSpinDamp * OversteerActivity) : 0.;
    const double IntoSpinFactor = 1. - IntoSpinDamp;
    State.LastIntoSpinDamp = IntoSpinDamp;

    double FinalSteerRad = ClampedDriverRad;
    if (AbsAssist > 1.e-5)
    {
        if (ClampedDriverRad * AssistSign > 0.)
        {
            // Driver is already countersteering: hand off seamlessly if driver asks for more lock.
            FinalSteerRad = AssistSign * FMath::Max(FMath::Abs(ClampedDriverRad), AbsAssist);
        }
        else
        {
            // Driver is neutral or steering into the spin: gently damp into-spin excess and blend assist.
            FinalSteerRad = ClampedDriverRad * IntoSpinFactor + NextAssist;
        }
    }
    FinalSteerRad = Clamp(FinalSteerRad, -LimitRad, LimitRad);

    State.bActive = AbsAssist > 1.e-4 || IntoSpinDamp > 1.e-4;
    Out.OutputSteerRad = FinalSteerRad;
    Out.AssistOffsetRad = NextAssist;
    Out.IntoSpinDampFactor = IntoSpinFactor;
    Out.RearSlipRad = RearSlipRad;
    Out.YawRateRefRadS = RefYawRadS;
    Out.YawRateErrorRadS = YawExcessRadS;
    Out.bActive = State.bActive;
    return Out;
}
}
