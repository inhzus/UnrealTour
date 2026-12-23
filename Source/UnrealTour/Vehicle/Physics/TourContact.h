#pragma once
#include "UltraDrive.h"
#include "TourVehicle.h"
#include "TourPhysicsCore.h"
#include "TourSteering.h"
#include "TourSurface.h"
#include "../TourCarBody.h"

// SI. The solver owns the rigid body. Only this short-lived predictor advances
// inside a physics step. Re-seed from the actual particle after every solve.
namespace TourContact
{
constexpr int32 Intervals=8;
// Diagnostic buffers and the Chaos callback support dynamic substeps up to
// this limit. The solver plan targets a constant 1/960 s inner step for
// 30/60/120/240 Hz outer frames (32/16/8/4 substeps).
constexpr int32 MaxSubsteps=32;
constexpr double Mass=TourUltra::FSpec::Mass, Ratio=Mass/1300.;
inline double LoadN(double Static,double Travel,double Speed)
{
    return TourVehicle::CornerLoad(Static,Travel,-Speed,Ratio).Load;
}
struct FBody
{
    FVector X,V,W;
    FQuat R;
    FVector Moment;
    double Gravity;
    void Advance(const FVector& Force,const FVector& Torque,double Dt)
    {
        V+=(Force/Mass+FVector(0,0,Gravity))*Dt;
        W+=R.RotateVector(R.UnrotateVector(Torque)/Moment)*Dt;
        W*=1.-.68*Dt;
        X+=V*Dt;
        R=(FQuat(W.X*Dt*.5,W.Y*Dt*.5,W.Z*Dt*.5,1.)*R).GetNormalized();
    }
};

struct FControls
{
    double Pedal=0.,Brake=0.,Steer=0.,Grip=1.,Wetness=0.;
};

struct FPoint
{
    FVector Ground;
    double Travel, Beyond;
    bool Supported;
};

struct FResult
{
    FVector Force=FVector::ZeroVector,Torque=FVector::ZeroVector;
    TourUltra::FOutput Power;
    TourUltra::FContact Tires[4];
    double Rotation[4]={};
};

// A single time sample uses one common pose for all four struts. Unilateral,
// velocity-damped springs, exactly the same ride height and limits as the
// renderer. No stored contact across a gap. Solver force includes aerodynamic
// load and drag, and excludes gravity (already owned by Chaos).
template<typename Surface, typename Observe>
void Solve(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle=nullptr);

// Implementation with optional surface classification callback. Real
// production callers use SolveClassified via ContactSim; Solve above supplies
// a default classifier.
template<typename Surface, typename Observe, typename Classify>
void SolveClassified(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle,
    Classify&& ClassifySurface)
{
    const double H=Dt/N;
    const double Sin=FMath::Sin(FMath::DegreesToRadians(Input.Steer));
    const double Cos=FMath::Cos(FMath::DegreesToRadians(Input.Steer));
    const bool bSteerActive=Vehicle && Vehicle->bSteeringActive;
    TourSteering::FSteerGeometry SteerGeom;
    SteerGeom.WheelbaseM=.01*SU7Layout.Base();
    SteerGeom.TrackM=.02*SU7Layout.HalfTrack;
    SteerGeom.AckermannFactor=1.0;
    const TourSteering::FAnglePair SteerPair=(bSteerActive&&FMath::Abs(Input.Steer)>1.e-9) ?
        TourSteering::Ackermann(FMath::DegreesToRadians(Input.Steer),SteerGeom) : TourSteering::FAnglePair{};
    TourSurface::FFloorConfig FloorCfg;
    FloorCfg.ClearanceM=.025;
    FloorCfg.StiffnessNPerM=60000.;
    FloorCfg.DamperNsPerM=1500.;
    FloorCfg.MaxForceN=25000.;
    for (int32 J=0; J<N; ++J)
    {
        const FVector Forward=State.R.GetForwardVector();
        const FVector Back=Forward.GetSafeNormal2D();
        const FVector Front(Back.X*Cos-Back.Y*Sin,Back.X*Sin+Back.Y*Cos,0.);
        FVector FrontL=Front,FrontR=Front;
        if (bSteerActive)
        {
            const bool bRight=Input.Steer>=0.;
            const double LeftDeg=FMath::RadiansToDegrees(FMath::Abs(Input.Steer)<1.e-9 ? 0. :
                (bRight ? SteerPair.OuterRad : SteerPair.InnerRad));
            const double RightDeg=FMath::RadiansToDegrees(FMath::Abs(Input.Steer)<1.e-9 ? 0. :
                (bRight ? SteerPair.InnerRad : SteerPair.OuterRad));
            const double SL=FMath::Sin(FMath::DegreesToRadians(LeftDeg)),CL=FMath::Cos(FMath::DegreesToRadians(LeftDeg));
            const double SR=FMath::Sin(FMath::DegreesToRadians(RightDeg)),CR=FMath::Cos(FMath::DegreesToRadians(RightDeg));
            FrontL=FVector(Back.X*CL-Back.Y*SL,Back.X*SL+Back.Y*CL,0.);
            FrontR=FVector(Back.X*CR-Back.Y*SR,Back.X*SR+Back.Y*CR,0.);
        }
        const FVector LongWheel[4]={FrontL,FrontR,Back,Back};
        FPoint Samples[4];
        int32 SurfaceKind[4]={-1,-1,-1,-1};
        FVector Arm[4];
        double TravelAll[4]={}, VcompAll[4]={}, SpringAll[4]={}, DamperAll[4]={},
            BumpAll[4]={}, LoadAll[4]={}, ArbAll[4]={};
        for (int32 I=0; I<4; ++I)
        {
            auto& P=Samples[I];
            Arm[I]=State.R.RotateVector(.01*SU7Layout.Axle(I));
            const FVector Mount=State.X+Arm[I];
            const FVector Speed=State.V+(State.W^Arm[I]);
            // Midpoint quadrature in space. No future-pose traces across a
            // render frame. A new velocity and load follow each interval.
            P.Ground=Mount+Speed*(.5*H);
            P.Ground.Z=Height(P.Ground,P.Beyond);
            SurfaceKind[I]=P.Supported ? ClassifySurface(P) : -1;
            const double Raw=.50+P.Ground.Z-Mount.Z-Speed.Z*(.5*H);
            P.Supported=Raw>=-.12 && Raw<.50;
            P.Travel=FMath::Clamp(Raw,-.12,.12);
            const double Static=Mass*9.81*(I<2?SU7Layout.Rear:SU7Layout.Front)/(2.*SU7Layout.Base());
            const double Vcomp=-Speed.Z;
            const auto Corner=TourVehicle::CornerLoad(Static,P.Travel,Vcomp,Ratio);
            const double Load=P.Supported ? Corner.Load : 0.;
            TravelAll[I]=P.Travel;
            VcompAll[I]=Vcomp;
            SpringAll[I]=P.Supported ? Corner.Spring : 0.;
            DamperAll[I]=P.Supported ? Corner.Damper : 0.;
            BumpAll[I]=P.Supported ? Corner.BumpStop : 0.;
            LoadAll[I]=Load;
        }
        TourVehicle::AntiRoll(Ratio,TravelAll,LoadAll,ArbAll);
        for (int32 I=0; I<4; ++I)
        {
            auto& P=Samples[I];
            Arm[I].Z=P.Supported ? P.Ground.Z-State.X.Z : Arm[I].Z-.62;
            const FVector At=State.V+(State.W^Arm[I]);
            const FVector Long=LongWheel[I];
            const double U=At|Long;
            const double Slip=TourVehicle::SlipAngle(Long.X*At.Y-Long.Y*At.X,U);
            Result.Tires[I]={LoadAll[I],U,Slip,P.Beyond<=0.,Input.Grip,-1.,P.Travel,VcompAll[I],
                SpringAll[I],DamperAll[I],ArbAll[I],BumpAll[I]};
            Result.Tires[I].SurfaceKind=(Vehicle&&Vehicle->bSurfaceActive) ? SurfaceKind[I] : -1;
            Result.Tires[I].Wetness=Input.Wetness;
        }
        const FVector Up=State.R.GetUpVector();
        const FVector Right=State.R.GetRightVector();
        const FVector Fwd2=Forward.GetSafeNormal2D();
        if (Vehicle)
        {
            if (Vehicle->bAeroGT)
            {
                Vehicle->AeroRideHeightFrontM=FMath::Clamp(.10-.5*(TravelAll[0]+TravelAll[1]),.015,.45);
                Vehicle->AeroRideHeightRearM=FMath::Clamp(.10-.5*(TravelAll[2]+TravelAll[3]),.015,.45);
                Vehicle->AeroPitchRad=FMath::Asin(FMath::Clamp(Forward.Z,-.35,.35));
                Vehicle->AeroRollRad=FMath::Atan2(-Right.Z,FMath::Max(.1,Up.Z));
                Vehicle->AeroYawRad=FMath::Atan2(State.V|Right,
                    FMath::Max(1.,FMath::Abs(State.V|Fwd2)));
            }
            Vehicle->AssistYawRateRad=State.W.Z;
            Vehicle->AssistSteerRad=FMath::DegreesToRadians(Input.Steer);
            Vehicle->AssistSideslipRad=FMath::Atan2(State.V|Right,
                FMath::Max(1.,FMath::Abs(State.V|Fwd2)));
        }
        auto& Power=Result.Power;
        Power=TourUltra::Step(Result.Tires,State.V.Size2D(),Input.Pedal,Input.Brake,Battery,Vehicle,H);
        FVector Force,Torque;
        if (Vehicle&&Vehicle->bAeroGT)
        {
            // Per-wheel GT downforce shares, side force and yaw moment.
            Force=Right*Power.AeroSideN-State.V.GetSafeNormal2D()*Power.DragN;
            Torque=FVector(0.,0.,Power.AeroYawMomentNm);
            for (int32 I=0; I<4; ++I)
            {
                const FVector Fdw=-Up*Power.AeroWheelDownN[I];
                Force+=Fdw;
                Torque+=Arm[I]^Fdw;
            }
        }
        else
        {
            const FVector Aero=-Up*Power.DownN;
            Force=Aero-State.V.GetSafeNormal2D()*Power.DragN;
            Torque=(Forward*(.01*(.4*SU7Layout.Base()-SU7Layout.Rear)))^Aero;
        }
        for (int32 I=0; I<4; ++I)
        {
            const auto& Wheel=Power.Wheel[I];
            const FVector Long=LongWheel[I];
            const FVector F=Long*Wheel.LongitudinalN()+(FVector::UpVector^Long)*Wheel.LateralN+
                FVector::UpVector*Result.Tires[I].LoadN;
            Force+=F;
            Torque+=Arm[I]^F;
            // Kerb rumble coupling: subtle vertical buzz on kerb surfaces.
            if (Vehicle&&Vehicle->bSurfaceActive&&Result.Tires[I].SurfaceKind==int32(TourTire::ESurface::Kerb)&&Samples[I].Supported)
            {
                const double U=State.V.Size2D();
                const auto Rumble=TourSurface::EvaluateKerb(TourSurface::ESurface::Kerb,U,
                    Samples[I].Ground.X*18.,LoadAll[I],0.);
                const FVector Fv=Up*(Rumble.VerticalForceN*.30);
                Force+=Fv;
                Torque+=Arm[I]^Fv;
            }
            Result.Rotation[I]+=Wheel.TreadMps*H/TourUltra::FSpec::Radius;
        }
        // Floor/bottoming contact coupling for extreme compression/dive.
        if (Vehicle&&Vehicle->bSurfaceActive)
        {
            // Ground-relative average ride height from suspension compression:
            // nominal 0.10 m minus mean travel (positive = compression).
            const double AvgTravel=.25*(TravelAll[0]+TravelAll[1]+TravelAll[2]+TravelAll[3]);
            const double RideProxy=FMath::Max(.01,.10-AvgTravel);
            const double Pitch=FMath::Asin(FMath::Clamp(Forward.Z,-.25,.25));
            // EvaluateFloor uses dive-positive pitch; production floor contact
            // uses the average (centreline) ride height so asymmetric roll does
            // not double-count with suspension roll stiffness.
            const auto Floor=TourSurface::EvaluateFloor(RideProxy,-Pitch,0.,State.V.Z,
                State.V.Size2D(),FloorCfg);
            if (Floor.bTouching)
            {
                // Apply bottoming as a CG vertical stop + floor friction drag
                // (avoids predictor instability on hard drop/kerb landings).
                Force+=Up*(Floor.FrontForceN+Floor.RearForceN)
                    -State.V.GetSafeNormal2D()*Floor.DragForceN;
            }
        }
        Record(J,H,State,Samples,Result);
        Result.Force+=Force/N;
        Result.Torque+=Torque/N;
        if (J+1<N) State.Advance(Force,Torque,H);
    }
}

template<typename Surface, typename Observe>
void Solve(FBody State,const FControls& Input,TourUltra::FBattery& Battery,double Dt,int32 N,
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle)
{
    SolveClassified(State,Input,Battery,Dt,N,Height,Record,Result,Vehicle,
        [](const FPoint&){ return -1; });
}
}
