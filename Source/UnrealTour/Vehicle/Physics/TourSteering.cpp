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
}
