#include "TourTire.h"

namespace TourTire
{
namespace
{
inline bool Finite(double V) { return FMath::IsFinite(V); }
inline double Safe(double V) { return Finite(V) ? V : 0.; }
inline double Clamp01(double V) { return FMath::Clamp(V,0.,1.); }
}

FSurfaceParams SurfaceParams(ESurface Surface,double Wetness,const FParams& P)
{
    FSurfaceParams S;
    const double Wet=Clamp01(Finite(Wetness) ? Wetness : 0.);
    switch (Surface)
    {
    case ESurface::WetAsphalt:
        S.Mu=P.DryMu*P.WetMuFactor;
        S.Crr=P.WetCrrFactor;
        S.Relax=P.WetRelaxFactor;
        break;
    case ESurface::Kerb:
        S.Mu=P.DryMu*P.KerbMuFactor;
        S.Crr=P.KerbCrrFactor;
        S.Relax=P.KerbRelaxFactor;
        break;
    case ESurface::Grass:
        S.Mu=P.GrassMu;
        S.Crr=P.GrassCrrFactor;
        S.Relax=P.GrassRelaxFactor;
        break;
    case ESurface::Gravel:
        S.Mu=P.DryMu*P.GravelMuFactor;
        S.Crr=P.GravelCrrFactor;
        S.Relax=P.GravelRelaxFactor;
        break;
    case ESurface::DryAsphalt:
    default:
        S.Mu=P.DryMu*FMath::Lerp(1.,P.WetMuFactor,Wet);
        S.Crr=FMath::Lerp(1.,P.WetCrrFactor,Wet);
        S.Relax=FMath::Lerp(1.,P.WetRelaxFactor,Wet);
        break;
    }
    return S;
}

double SurfaceMu(ESurface Surface,double Wetness,const FParams& P)
{
    return SurfaceParams(Surface,Wetness,P).Mu;
}

double SurfaceCrrScale(ESurface Surface,double Wetness,const FParams& P)
{
    return SurfaceParams(Surface,Wetness,P).Crr;
}

double SlipCurve(double R,const FParams& P)
{
    if (!(R>0.)) return 0.;
    if (R<=1.)
    {
        const double T=1.-R;
        return 1.-T*T*T;
    }
    const double Z=(R-1.)/P.SlideWidth;
    return P.SlideGrip+(1.-P.SlideGrip)/(1.+Z*Z);
}

double GripAtLoad(double LoadN,double Mu,const FParams& P)
{
    if (!(LoadN>0.) || !Finite(LoadN) || !Finite(Mu)) return 0.;
    return LoadN*Mu*FMath::Clamp(1.-P.LoadSlope*(LoadN/P.LoadRefN-1.),P.LoadClampMin,P.LoadClampMax);
}

double ThermalGripScale(double TempC,const FParams& P)
{
    if (!Finite(TempC)) return 1.;
    if (TempC>=P.WindowLowC && TempC<=P.WindowHighC) return 1.;
    if (TempC<P.WindowLowC)
    {
        const double T=FMath::Clamp(TempC,P.ColdRefC,P.WindowLowC);
        const double U=(T-P.ColdRefC)/FMath::Max(1.e-6,P.WindowLowC-P.ColdRefC);
        return FMath::Lerp(P.ColdGrip,1.,FMath::SmoothStep(0.,1.,U));
    }
    const double T=FMath::Clamp(TempC,P.WindowHighC,P.HotRefC);
    const double U=(T-P.WindowHighC)/FMath::Max(1.e-6,P.HotRefC-P.WindowHighC);
    return FMath::Lerp(1.,P.HotGrip,FMath::SmoothStep(0.,1.,U));
}

double WearGripScale(const FTireState& State,const FParams& P)
{
    const double Wear=Finite(State.Wear) ? FMath::Clamp(State.Wear,0.,1.) : 0.;
    const double Grain=Finite(State.Grain) ? FMath::Clamp(State.Grain,0.,1.) : 0.;
    return FMath::Clamp(1.-Wear*P.WearGripLoss-Grain*P.GrainGripLoss,.40,1.);
}

void Relax(FTireState& State,const FInputs& In,const FParams& P,double Dt)
{
    if (!Finite(Dt) || !(Dt>0.)) return;
    const double RawAlpha=Safe(In.SlipAngle);
    const double RawKappa=Safe(In.SlipRatio);
    if (!State.bInitialized)
    {
        State.RelaxAlpha=RawAlpha;
        State.RelaxKappa=RawKappa;
        State.bInitialized=true;
        return;
    }
    const FSurfaceParams Surface=SurfaceParams(In.Surface,In.Wetness,P);
    const double Speed=FMath::Abs(Safe(In.ForwardSpeed));
    const double TauLat=P.RelaxLatM*Surface.Relax/FMath::Max(Speed,P.LowSpeedFloorMps);
    const double TauLong=P.RelaxLongM*Surface.Relax/FMath::Max(Speed,P.LongitudinalLowSpeedMps);
    if (P.bLateralRelaxation && TauLat>1.e-9)
    {
        const double Blend=1.-FMath::Exp(-Dt/TauLat);
        State.RelaxAlpha+=(RawAlpha-State.RelaxAlpha)*Blend;
    }
    else State.RelaxAlpha=RawAlpha;
    if (P.bLongitudinalTransient && TauLong>1.e-9)
    {
        const double Blend=1.-FMath::Exp(-Dt/TauLong);
        State.RelaxKappa+=(RawKappa-State.RelaxKappa)*Blend;
    }
    else State.RelaxKappa=RawKappa;
}

FOutputs Evaluate(const FInputs& In,const FParams& P,const FTireState* State,ECombinedMode Mode)
{
    FOutputs Out;
    Out.Surface=In.Surface;
    if (!Finite(In.LoadN) || !(In.LoadN>0.) || !Finite(In.SlipRatio) || !Finite(In.SlipAngle))
        return Out;
    const FSurfaceParams Surface=SurfaceParams(In.Surface,In.Wetness,P);
    const double Mu=Surface.Mu;
    double GripN=GripAtLoad(In.LoadN,Mu,P)*FMath::Clamp(Safe(In.GripScale),0.,1.);
    if (State)
    {
        Out.ThermalScale=ThermalGripScale(State->TreadC,P);
        Out.WearScale=WearGripScale(*State,P);
        GripN*=Out.ThermalScale*Out.WearScale;
    }
    Out.Mu=Mu;
    Out.GripN=GripN;
    if (!(GripN>0.) || !Finite(GripN))
    {
        Out.GripN=0.;
        return Out;
    }
    const double K=In.SlipRatio;
    const double A=In.SlipAngle;
    Out.SlipRatioEff=K;
    Out.SlipAngleEff=A;
    double Fx=0.,Fy=0.;
    const double Qx=K/P.PeakSlipRatio;
    const double Qy=-A/P.PeakSlipAngle;
    if (Mode==ECombinedMode::LateralPriority)
    {
        const double S=SlipCurve(FMath::Abs(Qy),P);
        Fy=GripN*S*FMath::Sign(Qy);
        const double Cap=GripN*FMath::Sqrt(FMath::Max(0.,1.-S*S));
        if (FMath::Abs(K)>1.e-12)
        {
            const double G=GripN*SlipCurve(FMath::Abs(Qx),P);
            Fx=FMath::Sign(K)*FMath::Min(G,Cap);
        }
    }
    else
    {
        const double Rho=FMath::Sqrt(Qx*Qx+Qy*Qy);
        if (Rho>1.e-12)
        {
            const double G=GripN*SlipCurve(Rho,P);
            Fx=G*(Qx/Rho);
            Fy=G*(Qy/Rho);
        }
    }
    // Camber thrust is a small load-proportional lateral force in the camber
    // direction. It is zero for the calibrated flat-running profile.
    if (FMath::Abs(In.CamberRad)>1.e-12 && Finite(In.CamberRad))
    {
        const double CamberForce=In.LoadN*Mu*P.CamberStiffnessPerRad*In.CamberRad;
        Fy+=CamberForce;
    }
    // Preserve the friction circle after adding camber thrust.
    const double Magnitude=FMath::Sqrt(Fx*Fx+Fy*Fy);
    if (Magnitude>GripN && Magnitude>1.e-12)
    {
        Fx*=GripN/Magnitude;
        Fy*=GripN/Magnitude;
    }
    Out.Fx=Fx;
    Out.Fy=Fy;
    // Self-aligning torque from lateral force and a slip-dependent pneumatic
    // trail: rises from zero, peaks at small slip, returns toward zero as the
    // tire slides. Sign is restoring (opposes the lateral force direction).
    const double TrailScale=FMath::Exp(-FMath::Square(FMath::Abs(A)/(P.AlignDecayFactor*P.PeakSlipAngle)));
    Out.AlignTorqueNm=-Fy*P.PneumaticTrailM*TrailScale;
    const double FinalMag=FMath::Sqrt(Fx*Fx+Fy*Fy);
    Out.Utilization=GripN>1.e-9 ? FinalMag/GripN : 0.;
    Out.CombinedG=Out.Utilization;
    Out.Qx=Qx;
    Out.Qy=Qy;
    return Out;
}

void StepThermal(FTireState& State,const FInputs& In,const FOutputs& Out,const FParams& P,double Dt)
{
    if (!Finite(Dt) || !(Dt>0.)) return;
    const double V=FMath::Abs(Safe(In.ForwardSpeed));
    const double Kappa=Safe(Out.SlipRatioEff);
    const double Alpha=Safe(Out.SlipAngleEff);
    // Slip velocity power: longitudinal Fx * kappa * v, lateral Fy * tan(a) * v.
    const double SlipPower=FMath::Abs(Out.Fx*Kappa*V)+
        FMath::Abs(Out.Fy*FMath::Tan(FMath::Clamp(Alpha,-1.4,1.4))*V);
    const double Hysteresis=FMath::Max(0.,In.LoadN)*P.HysteresisHeatPerNSpeed*V;
    const double HeatW=P.HeatFraction*SlipPower+Hysteresis;
    const double CoolCoeff=P.CoolBaseWPerK+P.CoolSpeedWPerKPerMps*V;
    const double Exchange=P.TreadCarcassConductanceWPerK*(State.TreadC-State.CarcassC);
    const double TreadLoss=CoolCoeff*(State.TreadC-P.AmbientC)+Exchange;
    const double CarcassLoss=P.CarcassCoolBaseWPerK*(State.CarcassC-P.AmbientC)-Exchange;
    State.TreadC=FMath::Clamp(State.TreadC+(HeatW-TreadLoss)/FMath::Max(1.,P.HeatCapacityJPerK)*Dt,
        P.AmbientC-10.,200.);
    State.CarcassC=FMath::Clamp(State.CarcassC-CarcassLoss/FMath::Max(1.,P.CarcassCapacityJPerK)*Dt,
        P.AmbientC-10.,200.);
    // Wear accumulates with frictional slip energy only.
    const double EnergyJ=SlipPower*Dt;
    State.Wear=FMath::Clamp(State.Wear+EnergyJ*1.e-6*P.WearRatePerMJ,0.,1.);
    // Graining forms on a cold, heavily slipped tread and recovers when warm
    // or running cleanly.
    const double SlipDemand=FMath::Abs(Kappa)/FMath::Max(1.e-6,P.PeakSlipRatio)+
        FMath::Abs(Alpha)/FMath::Max(1.e-6,P.PeakSlipAngle);
    if (State.TreadC<P.GrainStartTempC && SlipDemand>.8)
    {
        const double ColdRate=P.GrainColdRatePerS*(1.-Clamp01(SlipDemand/4.));
        State.Grain=FMath::Clamp(State.Grain+EnergyJ*1.e-6*P.GrainRatePerMJ+SlipDemand*ColdRate*Dt,0.,1.);
    }
    else
    {
        State.Grain=FMath::Clamp(State.Grain-P.GrainRecoveryPerS*Dt,0.,1.);
    }
    if (!State.bHot && State.TreadC>=P.HeatCycleHighC)
    {
        State.bHot=true;
        ++State.HeatCycles;
    }
    else if (State.bHot && State.TreadC<=P.HeatCycleLowC)
    {
        State.bHot=false;
    }
}

FOutputs StepWheel(FWheelDynamicsState& Wheel,double InertiaKgM2,double RadiusM,
    const FInputs& In,double DriveTorqueNm,double BrakeTorqueNm,const FParams& P,
    ECombinedMode Mode,double Dt)
{
    FOutputs Out;
    if (!Finite(Dt) || !(Dt>0.) || !(InertiaKgM2>0.) || !(RadiusM>0.) ||
        !Finite(DriveTorqueNm) || !Finite(BrakeTorqueNm))
        return Out;
    if (!Wheel.bInitialized)
    {
        Wheel.Omega=FMath::Max(0.,Safe(In.ForwardSpeed)/RadiusM);
        Wheel.Tire.Reset(P);
        Wheel.Tire.bInitialized=true;
        Wheel.bInitialized=true;
    }
    // Bound the wheel-torque integration step for stability with a light wheel.
    const int32 Substeps=FMath::Clamp(FMath::CeilToInt32(Dt/0.001),1,32);
    const double H=Dt/Substeps;
    FInputs Local=In;
    FOutputs Last;
    for (int32 J=0; J<Substeps; ++J)
    {
        double Kappa=(Wheel.Omega*RadiusM-Safe(In.ForwardSpeed))/FMath::Max(1.,FMath::Abs(Safe(In.ForwardSpeed)));
        Kappa=FMath::Clamp(Kappa,-2.,2.);
        Local.SlipRatio=Kappa;
        Relax(Wheel.Tire,Local,P,H);
        Local.SlipRatio=Wheel.Tire.RelaxKappa;
        Local.SlipAngle=Wheel.Tire.RelaxAlpha;
        Last=Evaluate(Local,P,&Wheel.Tire,Mode);
        Last.SlipRatioEff=Local.SlipRatio;
        Last.SlipAngleEff=Local.SlipAngle;
        const double NetTorque=DriveTorqueNm-Last.Fx*RadiusM;
        const double Brake=FMath::Abs(BrakeTorqueNm);
        if (Wheel.Omega<=1.e-6)
        {
            // Static regime at standstill: brake torque must be overcome
            // before the wheel can start rotating. Tire force pushing the
            // wheel forward is included in NetTorque.
            if (NetTorque>Brake)
            {
                Wheel.Omega=(NetTorque-Brake)/FMath::Max(1.e-6,InertiaKgM2)*H;
                Wheel.bLocked=false;
            }
            else
            {
                Wheel.Omega=0.;
                Wheel.bLocked=Brake>1.||NetTorque<0.;
            }
        }
        else
        {
            Wheel.Omega+=(NetTorque-Brake)/FMath::Max(1.e-6,InertiaKgM2)*H;
            if (Wheel.Omega<=0.)
            {
                Wheel.Omega=0.;
                Wheel.bLocked=true;
            }
            else Wheel.bLocked=false;
        }
        StepThermal(Wheel.Tire,Local,Last,P,H);
    }
    return Last;
}
}
