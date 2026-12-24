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
    double MassKg=TourUltra::FSpec::Mass;
    void Advance(const FVector& Force,const FVector& Torque,double Dt)
    {
        V+=(Force/MassKg+FVector(0,0,Gravity))*Dt;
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
    FVector Ground=FVector::ZeroVector;
    double Travel=0.,Beyond=0.;
    bool Supported=false;
};

// Explicit SI force/torque ledger for one substep (and the averaged outer
// frame). Every applied force/torque term is accumulated exactly once in a
// named bucket; Applied/Torque are what Solve returns as Result.Force/Torque.
// Gravity is informational here because Chaos owns gravity on the production
// path (Result.Force excludes it). No UObject/allocator use: safe in callback.
struct FForceLedger
{
    FVector TireLongitudinal=FVector::ZeroVector;
    FVector TireLateral=FVector::ZeroVector;
    FVector Normal=FVector::ZeroVector;
    FVector AeroDrag=FVector::ZeroVector;
    FVector AeroDownforce=FVector::ZeroVector;
    FVector AeroSide=FVector::ZeroVector;
    FVector Kerb=FVector::ZeroVector;
    FVector Floor=FVector::ZeroVector;
    FVector Applied=FVector::ZeroVector;
    FVector Gravity=FVector::ZeroVector;
    FVector Total=FVector::ZeroVector;
    FVector TorqueTire=FVector::ZeroVector;
    FVector TorqueNormal=FVector::ZeroVector;
    FVector TorqueAero=FVector::ZeroVector;
    FVector TorqueKerb=FVector::ZeroVector;
    FVector TorqueFloor=FVector::ZeroVector;
    FVector Torque=FVector::ZeroVector;
    double WheelFx[4]={0.,0.,0.,0.};
    double WheelFy[4]={0.,0.,0.,0.};
    double WheelFz[4]={0.,0.,0.,0.};
    double NormalSumN=0.,DownforceN=0.,DragN=0.,GravityN=0.;
    double AppliedDriveN=0.,BrakeN=0.,RollingN=0.,RegenN=0.;
    // Steering-system self-aligning torque sum (N*m about body Up). This is an
    // internal tire/steering moment used for FFB, not a chassis yaw torque;
    // kept out of Torque and out of the applied force sum deliberately.
    double AlignTorqueSumNm=0.;
    void Reset() { *this=FForceLedger(); }
    void Add(const FForceLedger& O,double Weight=1.)
    {
        TireLongitudinal+=O.TireLongitudinal*Weight;
        TireLateral+=O.TireLateral*Weight;
        Normal+=O.Normal*Weight;
        AeroDrag+=O.AeroDrag*Weight;
        AeroDownforce+=O.AeroDownforce*Weight;
        AeroSide+=O.AeroSide*Weight;
        Kerb+=O.Kerb*Weight;
        Floor+=O.Floor*Weight;
        Applied+=O.Applied*Weight;
        Gravity+=O.Gravity*Weight;
        Total+=O.Total*Weight;
        TorqueTire+=O.TorqueTire*Weight;
        TorqueNormal+=O.TorqueNormal*Weight;
        TorqueAero+=O.TorqueAero*Weight;
        TorqueKerb+=O.TorqueKerb*Weight;
        TorqueFloor+=O.TorqueFloor*Weight;
        Torque+=O.Torque*Weight;
        for (int32 I=0; I<4; ++I)
        {
            WheelFx[I]+=O.WheelFx[I]*Weight;
            WheelFy[I]+=O.WheelFy[I]*Weight;
            WheelFz[I]+=O.WheelFz[I]*Weight;
        }
        NormalSumN+=O.NormalSumN*Weight;
        DownforceN+=O.DownforceN*Weight;
        DragN+=O.DragN*Weight;
        GravityN+=O.GravityN*Weight;
        AppliedDriveN+=O.AppliedDriveN*Weight;
        BrakeN+=O.BrakeN*Weight;
        RollingN+=O.RollingN*Weight;
        RegenN+=O.RegenN*Weight;
        AlignTorqueSumNm+=O.AlignTorqueSumNm*Weight;
    }
    void Scale(double S)
    {
        TireLongitudinal*=S; TireLateral*=S; Normal*=S; AeroDrag*=S;
        AeroDownforce*=S; AeroSide*=S; Kerb*=S; Floor*=S; Applied*=S;
        Gravity*=S; Total*=S; TorqueTire*=S; TorqueNormal*=S;
        TorqueAero*=S; TorqueKerb*=S; TorqueFloor*=S; Torque*=S;
        for (int32 I=0; I<4; ++I) { WheelFx[I]*=S; WheelFy[I]*=S; WheelFz[I]*=S; }
        NormalSumN*=S; DownforceN*=S; DragN*=S; GravityN*=S;
        AppliedDriveN*=S; BrakeN*=S; RollingN*=S; RegenN*=S;
        AlignTorqueSumNm*=S;
    }
    bool Validate(double RelativeTolerance=1.e-6) const
    {
        const FVector ForceSum=TireLongitudinal+TireLateral+Normal+AeroDrag+AeroDownforce+AeroSide+Kerb+Floor;
        const FVector TorqueSum=TorqueTire+TorqueNormal+TorqueAero+TorqueKerb+TorqueFloor;
        const double FTol=RelativeTolerance*FMath::Max(1.,Applied.Size());
        const double TTol=RelativeTolerance*FMath::Max(1.,Torque.Size());
        if (!Applied.Equals(ForceSum,FTol)) return false;
        if (!Torque.Equals(TorqueSum,TTol)) return false;
        if (!Total.Equals(Applied+Gravity,FTol)) return false;
        double SumFz=0.;
        for (int32 I=0; I<4; ++I)
        {
            if (!FMath::IsFinite(WheelFx[I])||!FMath::IsFinite(WheelFy[I])||!FMath::IsFinite(WheelFz[I])) return false;
            SumFz+=WheelFz[I];
        }
        if (FMath::Abs(SumFz-NormalSumN)>RelativeTolerance*FMath::Max(1.,FMath::Abs(NormalSumN))) return false;
        const double Values[]={TireLongitudinal.X,TireLongitudinal.Y,TireLongitudinal.Z,
            TireLateral.X,TireLateral.Y,TireLateral.Z,Normal.X,Normal.Y,Normal.Z,
            AeroDrag.X,AeroDrag.Y,AeroDrag.Z,AeroDownforce.X,AeroDownforce.Y,AeroDownforce.Z,
            AeroSide.X,AeroSide.Y,AeroSide.Z,Kerb.X,Kerb.Y,Kerb.Z,Floor.X,Floor.Y,Floor.Z,
            Applied.X,Applied.Y,Applied.Z,Gravity.X,Gravity.Y,Gravity.Z,
            Torque.X,Torque.Y,Torque.Z,NormalSumN,DownforceN,DragN,GravityN};
        for (double V : Values) if (!FMath::IsFinite(V)) return false;
        if (!FMath::IsFinite(AlignTorqueSumNm)) return false;
        return true;
    }
};

struct FResult
{
    FVector Force=FVector::ZeroVector,Torque=FVector::ZeroVector;
    TourUltra::FOutput Power;
    TourUltra::FContact Tires[4];
    double Rotation[4]={};
    FForceLedger Ledger;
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
    static const TourUltra::FVehicleProfile DefaultProfile;
    const TourUltra::FVehicleProfile& Prof=Vehicle ? Vehicle->Profile : DefaultProfile;
    const double BodyMass=State.MassKg>1. ? State.MassKg : Prof.MassKg;
    const bool bGT3Profile=Prof.bGT3();
    // Keep the original SU7 expressions (same operation order) so the
    // calibrated production envelope stays bit-identical.
    const double MassRatio=bGT3Profile ? BodyMass/1300. : Ratio;
    const double WheelbaseM=Prof.FrontAxleM+Prof.RearAxleM;
    TourSteering::FSteerGeometry SteerGeom;
    SteerGeom.WheelbaseM=bGT3Profile ? WheelbaseM : .01*SU7Layout.Base();
    SteerGeom.TrackM=bGT3Profile ? 2.*Prof.HalfTrackM : .02*SU7Layout.HalfTrack;
    SteerGeom.AckermannFactor=1.0;
    const TourSteering::FAnglePair SteerPair=(bSteerActive&&FMath::Abs(Input.Steer)>1.e-9) ?
        TourSteering::Ackermann(FMath::DegreesToRadians(Input.Steer),SteerGeom) : TourSteering::FAnglePair{};
    // Steering geometry is constant for the whole callback; hoist the
    // per-wheel direction trig out of the substep loop (only body yaw changes
    // the base forward vector, so the rotation sin/cos stay constant).
    double SL=0.,CL=1.,SR=0.,CR=1.;
    if (bSteerActive && FMath::Abs(Input.Steer)>1.e-9)
    {
        const bool bRight=Input.Steer>=0.;
        const double LeftDeg=FMath::RadiansToDegrees(bRight ? SteerPair.OuterRad : SteerPair.InnerRad);
        const double RightDeg=FMath::RadiansToDegrees(bRight ? SteerPair.InnerRad : SteerPair.OuterRad);
        SL=FMath::Sin(FMath::DegreesToRadians(LeftDeg));
        CL=FMath::Cos(FMath::DegreesToRadians(LeftDeg));
        SR=FMath::Sin(FMath::DegreesToRadians(RightDeg));
        CR=FMath::Cos(FMath::DegreesToRadians(RightDeg));
    }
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
        if (bSteerActive && FMath::Abs(Input.Steer)>1.e-9)
        {
            FrontL=FVector(Back.X*CL-Back.Y*SL,Back.X*SL+Back.Y*CL,0.);
            FrontR=FVector(Back.X*CR-Back.Y*SR,Back.X*SR+Back.Y*CR,0.);
        }
        const FVector LongWheel[4]={FrontL,FrontR,Back,Back};
        FPoint Samples[4]{};
        int32 SurfaceKind[4]={-1,-1,-1,-1};
        FVector Arm[4];
        double TravelAll[4]={}, VcompAll[4]={}, SpringAll[4]={}, DamperAll[4]={},
            BumpAll[4]={}, LoadAll[4]={}, ArbAll[4]={};
        for (int32 I=0; I<4; ++I)
        {
            auto& P=Samples[I];
            Arm[I]=State.R.RotateVector(bGT3Profile ? FVector(Prof.AxleX(I),Prof.AxleY(I),0.) : .01*SU7Layout.Axle(I));
            const FVector Mount=State.X+Arm[I];
            const FVector Speed=State.V+(State.W^Arm[I]);
            // Midpoint quadrature in space. No future-pose traces across a
            // render frame. A new velocity and load follow each interval.
            P.Ground=Mount+Speed*(.5*H);
            P.Ground.Z=Height(P.Ground,P.Beyond);
            const double Raw=.50+P.Ground.Z-Mount.Z-Speed.Z*(.5*H);
            P.Supported=Raw>=-.12 && Raw<.50;
            P.Travel=FMath::Clamp(Raw,-.12,.12);
            SurfaceKind[I]=P.Supported ? ClassifySurface(P) : -1;
            const double GravityAccel=State.Gravity!=0. ? -State.Gravity : 9.81;
            const double Static=bGT3Profile ?
                BodyMass*GravityAccel*(I<2?Prof.RearAxleM:Prof.FrontAxleM)/(2.*WheelbaseM) :
                Mass*GravityAccel*(I<2?SU7Layout.Rear:SU7Layout.Front)/(2.*SU7Layout.Base());
            const double Vcomp=-Speed.Z;
            const auto Corner=TourVehicle::CornerLoad(Static,P.Travel,Vcomp,MassRatio);
            const double Load=P.Supported ? Corner.Load : 0.;
            TravelAll[I]=P.Travel;
            VcompAll[I]=Vcomp;
            SpringAll[I]=P.Supported ? Corner.Spring : 0.;
            DamperAll[I]=P.Supported ? Corner.Damper : 0.;
            BumpAll[I]=P.Supported ? Corner.BumpStop : 0.;
            LoadAll[I]=Load;
        }
        TourVehicle::AntiRoll(MassRatio,TravelAll,LoadAll,ArbAll);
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
        FForceLedger Step;
        if (Vehicle&&Vehicle->bAeroGT)
        {
            // Per-wheel GT downforce shares, side force and yaw moment.
            Step.AeroSide=Right*Power.AeroSideN;
            Step.AeroDrag=-State.V.GetSafeNormal2D()*Power.DragN;
            Force=Step.AeroSide+Step.AeroDrag;
            Step.TorqueAero=FVector(0.,0.,Power.AeroYawMomentNm);
            Torque=Step.TorqueAero;
            for (int32 I=0; I<4; ++I)
            {
                const FVector Fdw=-Up*Power.AeroWheelDownN[I];
                const FVector Tdw=Arm[I]^Fdw;
                Step.AeroDownforce+=Fdw;
                Step.TorqueAero+=Tdw;
                Force+=Fdw;
                Torque+=Tdw;
            }
            Step.DownforceN=Power.DownN;
        }
        else
        {
            const FVector Aero=-Up*Power.DownN;
            Step.AeroDownforce=Aero;
            Step.AeroDrag=-State.V.GetSafeNormal2D()*Power.DragN;
            Step.TorqueAero=(Forward*(bGT3Profile ? .01*(.4*WheelbaseM-Prof.RearAxleM) :
                .01*(.4*SU7Layout.Base()-SU7Layout.Rear)))^Aero;
            Force=Aero+Step.AeroDrag;
            Torque=Step.TorqueAero;
            Step.DownforceN=Power.DownN;
        }
        Step.DragN=Power.DragN;
        for (int32 I=0; I<4; ++I)
        {
            const auto& Wheel=Power.Wheel[I];
            const FVector Long=LongWheel[I];
            const FVector Fl=Long*Wheel.LongitudinalN();
            const FVector Flat=(FVector::UpVector^Long)*Wheel.LateralN;
            const FVector Fn=FVector::UpVector*Result.Tires[I].LoadN;
            Step.TireLongitudinal+=Fl;
            Step.TireLateral+=Flat;
            Step.Normal+=Fn;
            Step.TorqueTire+=Arm[I]^(Fl+Flat);
            Step.TorqueNormal+=Arm[I]^Fn;
            Step.WheelFx[I]=Wheel.LongitudinalN();
            Step.WheelFy[I]=Wheel.LateralN;
            Step.WheelFz[I]=Result.Tires[I].LoadN;
            Step.NormalSumN+=Result.Tires[I].LoadN;
            Step.AlignTorqueSumNm+=Wheel.AlignTorqueNm;
            Force+=Fl+Flat+Fn;
            Torque+=Arm[I]^(Fl+Flat+Fn);
            // Kerb rumble coupling: subtle vertical buzz on kerb surfaces.
            if (Vehicle&&Vehicle->bSurfaceActive&&Result.Tires[I].SurfaceKind==int32(TourTire::ESurface::Kerb)&&Samples[I].Supported)
            {
                const double U=State.V.Size2D();
                const auto Rumble=TourSurface::EvaluateKerb(TourSurface::ESurface::Kerb,U,
                    Samples[I].Ground.X*18.,LoadAll[I],0.);
                const FVector Fv=Up*(Rumble.VerticalForceN*.30);
                Step.Kerb+=Fv;
                Step.TorqueKerb+=Arm[I]^Fv;
                Force+=Fv;
                Torque+=Arm[I]^Fv;
            }
            Result.Rotation[I]+=Wheel.TreadMps*H/(bGT3Profile ? Prof.WheelRadiusM : TourUltra::FSpec::Radius);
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
                const FVector Ffloor=Up*(Floor.FrontForceN+Floor.RearForceN)
                    -State.V.GetSafeNormal2D()*Floor.DragForceN;
                Step.Floor+=Ffloor;
                Force+=Ffloor;
            }
        }
        Step.Applied=Force;
        Step.Torque=Torque;
        Step.Gravity=FVector(0.,0.,(bGT3Profile ? BodyMass : Mass)*State.Gravity);
        Step.GravityN=-(bGT3Profile ? BodyMass : Mass)*State.Gravity;
        Step.Total=Step.Applied+Step.Gravity;
        Step.AppliedDriveN=Power.AppliedDriveN;
        Step.BrakeN=Power.BrakeN;
        Step.RollingN=Power.RollingN;
        Step.RegenN=Power.RegenN;
        Result.Ledger.Add(Step,1./N);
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
