#include "TourSurface.h"
#include "TourCollisionModel.h"
#include "TourWetPhysics.h"

namespace TourSurface
{
namespace
{
inline double FiniteOr(double V,double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V,double Lo,double Hi) { return FMath::Clamp(FiniteOr(V,Lo),Lo,Hi); }
}

int32 SurfaceIndex(ESurface S)
{
    return FMath::Clamp(int32(S),0,int32(ESurface::Count)-1);
}

FSurfaceMaterial Lookup(ESurface S,double Wetness,const FEnvironment* Env)
{
    FSurfaceMaterial M;
    const double Wet=Clamp(Env ? Env->Wetness : Wetness,0.,1.);
    switch (S)
    {
    case ESurface::Kerb:
        M.Mu=1.08; M.RollingResistance=.015; M.RelaxScale=.85;
        M.KerbRumbleM=.022; M.KerbFreqHz=18.; M.WetSensitivity=Constants::KerbWetSensitivity; M.Restitution=.15; M.WallFriction=.4;
        break;
    case ESurface::Grass:
        M.Mu=.50; M.RollingResistance=.045; M.RelaxScale=1.35;
        M.WetSensitivity=.22; M.Restitution=.05; M.WallFriction=.5;
        break;
    case ESurface::Gravel:
        M.Mu=.60; M.RollingResistance=.060; M.RelaxScale=1.5;
        M.WetSensitivity=.10; M.Restitution=.05; M.WallFriction=.55;
        break;
    case ESurface::WetAsphalt:
        M.Mu=.92; M.RollingResistance=.016; M.RelaxScale=1.15;
        M.WetSensitivity=.30; M.Restitution=.15; M.WallFriction=.4;
        break;
    case ESurface::Painted:
        M.Mu=1.02; M.RollingResistance=.013; M.RelaxScale=1.0;
        M.WetSensitivity=Constants::PaintedWetSensitivity; M.Restitution=.15; M.WallFriction=.4;
        break;
    case ESurface::Wall:
        M.Mu=.80; M.RollingResistance=0.; M.RelaxScale=1.0;
        M.Restitution=.20; M.WallFriction=.35;
        break;
    case ESurface::Asphalt:
    default:
        M.Mu=1.22; M.RollingResistance=.013; M.RelaxScale=1.0;
        M.WetSensitivity=.35; M.Restitution=.15; M.WallFriction=.4;
        break;
    }
    if (Env)
    {
        // Rubbered racing line raises dry grip (+6%) and smoothly inverts to a polished-rubber
        // penalty (-13%) when wet via SSOT TourWetPhysics::RubberLineWetFactor; track temp
        // shifts grip mildly within a bounded range.
        if (S==ESurface::Asphalt||S==ESurface::WetAsphalt||S==ESurface::Kerb)
        {
            const double Rubber=Clamp(Env->RubberLevel,0.,1.);
            const double EffDepthMm=(FMath::IsFinite(Env->WaterDepthMm) && Env->WaterDepthMm>=0.)
                ? Env->WaterDepthMm
                : ((S==ESurface::WetAsphalt ? FMath::Max(Wet, .5) : Wet) * Constants::LegacyWetFilmDepthProxyMm);
            M.Mu*=TourWetPhysics::RubberLineWetFactor(Rubber, EffDepthMm);
            const double TempDelta=Clamp((Env->TrackTempC-35.)/60.,-1.,1.);
            M.Mu*=1.+TempDelta*.025;
        }
    }
    if (Wet>0.)
    {
        // Wet surface lowers dry grip toward the wet asymptote without
        // changing the calibrated zero-wetness values.
        const double WetTarget=(S==ESurface::Asphalt||S==ESurface::Painted||S==ESurface::Kerb) ?
            M.Mu*(1.-M.WetSensitivity) : M.Mu*(1.-M.WetSensitivity*.5);
        M.Mu=FMath::Lerp(M.Mu,WetTarget,Wet);
        if (S==ESurface::Asphalt||S==ESurface::Painted||S==ESurface::Kerb)
            M.RollingResistance*=FMath::Lerp(1.,1.25,Wet);
    }
    return M;
}

FSurfaceMaterial EffectiveMaterial(ESurface S,const FEnvironment& Env)
{
    return Lookup(S,Env.Wetness,&Env);
}

ESurface Classify(bool bPaved,double KerbAmount,double BeyondEdge,bool bGravel)
{
    if (!bPaved && KerbAmount>0.5 && BeyondEdge>0.) return ESurface::Kerb;
    if (!bPaved)
    {
        if (bGravel) return ESurface::Gravel;
        return ESurface::Grass;
    }
    return ESurface::Asphalt;
}

FSlopeResult EvaluateSlope(double MassKg,double SlopeRad,double Mu,double Gravity,double LateralSlopeRad)
{
    FSlopeResult Out;
    const double M=FMath::Max(0.,FiniteOr(MassKg,0.));
    const double G=FMath::Max(0.,FiniteOr(Gravity,9.81));
    const double Theta=Clamp(SlopeRad,-.8,.8);
    const double Lat=Clamp(LateralSlopeRad,-.8,.8);
    // Approximate combined slope magnitude via the small-angle vector sum.
    const double TotalSlope=FMath::Sqrt(Theta*Theta+Lat*Lat);
    const double Normal=FMath::Max(0.,M*G*FMath::Cos(FMath::Min(TotalSlope,1.4)));
    Out.NormalLoadN=Normal;
    Out.DownhillAccelMps2=G*FMath::Sin(Theta);
    Out.LateralAccelMps2=G*FMath::Sin(Lat);
    // Available friction along the road plane (capped by mu*normal).
    Out.FrictionCapacityN=FMath::Max(0.,FiniteOr(Mu,0.))*Normal;
    return Out;
}

FKerbRumble EvaluateKerb(ESurface S,double SpeedMps,double PhaseRad,double LoadN,double TimeS)
{
    FKerbRumble Out;
    if (S!=ESurface::Kerb) return Out;
    const FSurfaceMaterial M=Lookup(ESurface::Kerb);
    const double V=FMath::Max(0.,FiniteOr(SpeedMps,0.));
    const double Load=FMath::Max(0.,FiniteOr(LoadN,0.));
    if (!(V>1.e-6)||!(Load>1.e-6)) return Out;
    // Rumble frequency scales with traversal speed over the profile pitch;
    // amplitude is bounded and proportional to vertical speed demand.
    Out.FrequencyHz=M.KerbFreqHz*FMath::Clamp(V/30.,.25,3.);
    Out.AmplitudeM=Clamp(M.KerbRumbleM*FMath::Sqrt(FMath::Clamp(V/30.,0.,2.5)),0.,.06);
    const double Omega=2.*UE_DOUBLE_PI*Out.FrequencyHz;
    const double Phase=FiniteOr(PhaseRad,0.)+Omega*FiniteOr(TimeS,0.);
    Out.VerticalSpeedMps=Out.AmplitudeM*Omega*FMath::Cos(Phase);
    // Equivalent vertical force for telemetry/shake, bounded to a share of load.
    Out.VerticalForceN=Clamp(Load*.25*FMath::Sin(Phase)+Load*.08*FMath::Cos(Phase),-Load*.5,Load*.5);
    return Out;
}

FFloorResult EvaluateFloor(double NominalRideHeightM,double PitchRad,double RollRad,
    double VerticalSpeedMps,double ForwardSpeedMps,const FFloorConfig& C)
{
    FFloorResult Out;
    const double Nominal=FMath::Max(0.,FiniteOr(NominalRideHeightM,.10));
    const double Wb=FMath::Max(.5,FiniteOr(C.WheelbaseM,3.));
    const double Pitch=Clamp(PitchRad,-.25,.25);
    const double Roll=Clamp(RollRad,-.25,.25);
    const double FrontBase=Pitch*C.CgFromFrontM;
    const double RearBase=-Pitch*(Wb-C.CgFromFrontM);
    // Symmetric outside-corner roll dip: either left-turn (+Roll) or right-turn (-Roll)
    // lowers the outside splitter/undertray corner by |Roll| * TrackM / 2.
    const double HalfRollDrop=FMath::Abs(Roll)*C.TrackM*.5;
    Out.FrontRideHeightM=FMath::Max(0.,Nominal-(FrontBase+HalfRollDrop));
    Out.RearRideHeightM=FMath::Max(0.,Nominal-(RearBase+HalfRollDrop));
    const double Clearance=FMath::Max(.001,FiniteOr(C.ClearanceM,.025));
    const double Stiff=FMath::Max(0.,FiniteOr(C.StiffnessNPerM,180000.));
    const double Damp=FMath::Max(0.,FiniteOr(C.DamperNsPerM,9000.));
    const double MaxF=FMath::Max(0.,FiniteOr(C.MaxForceN,60000.));
    const double Vz=FiniteOr(VerticalSpeedMps,0.);
    auto AxleForce=[&](double RideHeight,double& Force)
    {
        const double Pen=Clearance-RideHeight;
        if (Pen<=0.) { Force=0.; return false; }
        // Wave 1B: bounded asymmetric upward rebound attenuation ONLY while Pen > 0 && Vz > 0.
        // 100% bit-identical during normal non-bottoming driving (Pen <= 0) and downward compression (Vz <= 0).
        const double Compression=(Vz>0.)
            ? FMath::Max(0.,Stiff*Pen-TourCollisionModel::FloorReboundDampRatio*Damp*Vz)
            : (FMath::Max(0.,Stiff*Pen)+Damp*FMath::Max(0.,-Vz));
        Force=FMath::Clamp(Compression,0.,MaxF);
        return true;
    };
    Out.bTouching=AxleForce(Out.FrontRideHeightM,Out.FrontForceN);
    Out.bTouching=AxleForce(Out.RearRideHeightM,Out.RearForceN)||Out.bTouching;
    Out.NormalForceN=Out.FrontForceN+Out.RearForceN;
    const double Speed=FMath::Abs(FiniteOr(ForwardSpeedMps,0.));
    Out.DragForceN=Clamp(Out.NormalForceN*Clamp(C.FrictionMu,0.,1.5)*FMath::Clamp(Speed/2.,0.,1.),0.,MaxF*1.5);
    return Out;
}

FBarrierResult ReflectBarrier(const FVector& Velocity,const FVector& Normal,
    double MassKg,double Restitution,double Friction)
{
    FBarrierResult Out;
    if (Normal.SizeSquared()>1.e-24&&FMath::IsFinite(Normal.X)&&FMath::IsFinite(Normal.Y)&&FMath::IsFinite(Normal.Z))
    {
        const FVector N=Normal.GetSafeNormal();
        const double Vn=Velocity|N; // negative when moving into the barrier
        if (Vn<0.)
        {
            const double E=Clamp(Restitution,0.,.6);
            const double Mu=Clamp(Friction,0.,1.);
            const FVector Vt=Velocity-N*Vn;
            const double TangentialSpeed=Vt.Size();
            const double NormalDelta=-(1.+E)*Vn;
            // Coulomb friction impulse limited by normal impulse.
            const double MaxSlip=Mu*NormalDelta;
            const double SlipReduce=FMath::Min(TangentialSpeed,MaxSlip);
            const FVector VtNew=TangentialSpeed>1.e-9 ? Vt*((TangentialSpeed-SlipReduce)/TangentialSpeed) : FVector::ZeroVector;
            Out.Velocity=VtNew+N*(Vn+NormalDelta);
            const double Mass=FMath::Max(1.e-3,FiniteOr(MassKg,1.));
            Out.NormalImpulseJ=Mass*NormalDelta;
            Out.TangentialImpulseJ=Mass*SlipReduce;
            const double Before=.5*Mass*Velocity.SizeSquared();
            const double After=.5*Mass*Out.Velocity.SizeSquared();
            Out.EnergyLossJ=FMath::Max(0.,Before-After);
        }
        else Out.Velocity=Velocity;
    }
    else Out.Velocity=Velocity;
    return Out;
}
}
