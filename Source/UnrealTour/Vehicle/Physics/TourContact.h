#pragma once
#include "UltraDrive.h"
#include "TourVehicle.h"
#include "TourPhysicsCore.h"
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
    double Pedal=0.,Brake=0.,Steer=0.,Grip=1.;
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
    Surface&& Height,Observe&& Record,FResult& Result,TourUltra::FVehicleState* Vehicle=nullptr)
{
    const double H=Dt/N;
    const double Sin=FMath::Sin(FMath::DegreesToRadians(Input.Steer));
    const double Cos=FMath::Cos(FMath::DegreesToRadians(Input.Steer));
    for (int32 J=0; J<N; ++J)
    {
        const FVector Forward=State.R.GetForwardVector();
        const FVector Back=Forward.GetSafeNormal2D();
        const FVector Front(Back.X*Cos-Back.Y*Sin,Back.X*Sin+Back.Y*Cos,0.);
        FPoint Samples[4];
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
            const FVector Long=I<2 ? Front : Back;
            const double U=At|Long;
            const double Slip=TourVehicle::SlipAngle(Long.X*At.Y-Long.Y*At.X,U);
            Result.Tires[I]={LoadAll[I],U,Slip,P.Beyond<=0.,Input.Grip,-1.,P.Travel,VcompAll[I],
                SpringAll[I],DamperAll[I],ArbAll[I],BumpAll[I]};
        }
        auto& Power=Result.Power;
        Power=TourUltra::Step(Result.Tires,State.V.Size2D(),Input.Pedal,Input.Brake,Battery,Vehicle,H);
        const FVector Aero=-State.R.GetUpVector()*Power.DownN;
        FVector Force=Aero-State.V.GetSafeNormal2D()*Power.DragN;
        FVector Torque=(Forward*(.01*(.4*SU7Layout.Base()-SU7Layout.Rear)))^Aero;
        for (int32 I=0; I<4; ++I)
        {
            const auto& Wheel=Power.Wheel[I];
            const FVector Long=I<2 ? Front : Back;
            const FVector F=Long*Wheel.LongitudinalN()+(FVector::UpVector^Long)*Wheel.LateralN+
                FVector::UpVector*Result.Tires[I].LoadN;
            Force+=F;
            Torque+=Arm[I]^F;
            Result.Rotation[I]+=Wheel.TreadMps*H/TourUltra::FSpec::Radius;
        }
        Record(J,H,State,Samples,Result);
        Result.Force+=Force/N;
        Result.Torque+=Torque/N;
        if (J+1<N) State.Advance(Force,Torque,H);
    }
}
}
