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
    double PeakSlipAngleDeg,double MaxLatAccelMps2)
{
    // [Source] Bicycle kinematics: delta_kin = atan(L * a_y / v^2) plus slick
    // peak slip angle reserve (1.15x PeakSlipAngleDeg so driver can reach and
    // modulate past peak lateral grip at any speed without dead high-speed lock).
    constexpr double SlipAngleReserveScale=1.15;
    constexpr double MinSlipFloorScale=.85;
    const double V=FMath::Max(1.,FMath::Abs(FiniteOr(SpeedMps,0.)));
    const double L=FMath::Max(1.,FiniteOr(WheelbaseM,2.65));
    const double Ay=FMath::Max(2.,FiniteOr(MaxLatAccelMps2,20.));
    const double PeakAlpha=FMath::Max(2.,FiniteOr(PeakSlipAngleDeg,7.16));
    const double MaxLock=FMath::Clamp(FiniteOr(MaxLockDeg,26.),PeakAlpha,40.);
    const double KinDeg=FMath::RadiansToDegrees(FMath::Atan(L*Ay/(V*V)));
    return FMath::Clamp(KinDeg+PeakAlpha*SlipAngleReserveScale,PeakAlpha*MinSlipFloorScale,MaxLock);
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
    const double Peak=FMath::Max(1.e-6,FiniteOr(FfbPeakTorqueNm,.035));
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
    if (Target==0.)
    {
        const double Rate=FMath::Max(.1,FiniteOr(F.ReturnRatePerS,11.));
        S.AngleRad=Current*FMath::Exp(-Rate*Dt);
        return S.AngleRad;
    }
    if (Current*Target<0.)
    {
        const double Reverse=FMath::Max(.1,FiniteOr(F.ReverseRatePerS,13.));
        const double ToZero=FMath::Loge(FMath::Max(1.e-6,1.-Current/Target))/Reverse;
        if (Dt<=ToZero)
        {
            S.AngleRad=Target+(Current-Target)*FMath::Exp(-Reverse*Dt);
            return S.AngleRad;
        }
        const double Remaining=Dt-ToZero;
        const double Rate=bDigital ? FMath::Max(.1,F.DigitalRatePerS) : FMath::Max(.1,F.WheelRatePerS);
        S.AngleRad=Target*(1.-FMath::Exp(-Rate*Remaining));
        return S.AngleRad;
    }
    double Rate;
    if (bDigital)
        Rate=FMath::Abs(Target)>FMath::Abs(Current) ?
            FMath::Max(.1,FiniteOr(F.DigitalRatePerS,5.25)) : FMath::Max(.1,FiniteOr(F.ReturnRatePerS,11.));
    else
        Rate=FMath::Max(.1,FiniteOr(F.WheelRatePerS,18.));
    // Analog input also respects a linear rate limit for fast stick reversals.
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
