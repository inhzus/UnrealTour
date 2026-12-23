#include "TourPhysicsCore.h"
#include "TourContact.h"
#include <limits>

namespace TourPhysics
{
FSubstepPlan PlanSubsteps(double Dt,const FStepPolicy& Policy)
{
    FSubstepPlan Plan;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Plan;
    const double MaxStep=FMath::Max(1.e-6,Policy.MaxSubstep);
    const int32 Min=FMath::Max(1,Policy.MinSubsteps);
    const int32 Max=FMath::Max(Min,Policy.MaxSubsteps);
    // The -1e-9 keeps exact multiples (1/30 / (1/960) = 32) from rounding up.
    int32 Count=FMath::CeilToInt32(Dt/MaxStep-1.e-9);
    Count=FMath::Clamp(Count,Min,Max);
    Plan.Substeps=Count;
    Plan.OuterDt=Dt;
    Plan.SubstepDt=Dt/Count;
    return Plan;
}

double FAccumulator::Add(double Dt)
{
    ++Frames;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) { ++Clamped; return 0.; }
    if (Dt>MaxFrameDt) { ++Clamped; Dt=MaxFrameDt; }
    Total+=Dt;
    return Dt;
}

uint64 HashDoubles(const double* Values,int32 Count,uint64 Seed)
{
    uint64 Hash=Seed;
    for (int32 I=0; I<Count; ++I)
    {
        double Value=Values[I];
        if (FMath::IsNaN(Value)) Value=std::numeric_limits<double>::quiet_NaN();
        if (Value==0.) Value=0.; // fold -0.0 into +0.0
        uint64 Bits=0;
        FMemory::Memcpy(&Bits,&Value,sizeof(Bits));
        for (int32 B=0; B<8; ++B)
        {
            Hash^=Bits&0xffull;
            Hash*=1099511628211ull;
            Bits>>=8;
        }
    }
    return Hash;
}

static double Quantize(double Value,double Step)
{
    return FMath::RoundToDouble(Value/Step)*Step;
}

uint64 HashBody(double Time,const FVector& Position,const FVector& Velocity,
                const FQuat& Rotation,double SteerDeg)
{
    // Quantise to 1e-5 SI so the digest tracks reproducible motion rather than
    // benign last-bit noise across compiler optimisations.
    const double Values[12]={
        Quantize(Time,1.e-5),
        Quantize(Position.X,1.e-5),Quantize(Position.Y,1.e-5),Quantize(Position.Z,1.e-5),
        Quantize(Velocity.X,1.e-5),Quantize(Velocity.Y,1.e-5),Quantize(Velocity.Z,1.e-5),
        Quantize(Rotation.X,1.e-6),Quantize(Rotation.Y,1.e-6),Quantize(Rotation.Z,1.e-6),
        Quantize(Rotation.W,1.e-6),Quantize(SteerDeg,1.e-4)};
    return HashDoubles(Values,UE_ARRAY_COUNT(Values));
}

uint64 HashFinalState(double Time,const FVector& Position,const FVector& Velocity,
                      const FQuat& Rotation,double Soc)
{
    const double Values[17]={
        Quantize(Time,1.e-6),
        Quantize(Position.X,1.e-5),Quantize(Position.Y,1.e-5),Quantize(Position.Z,1.e-5),
        Quantize(Velocity.X,1.e-5),Quantize(Velocity.Y,1.e-5),Quantize(Velocity.Z,1.e-5),
        Quantize(Rotation.X,1.e-6),Quantize(Rotation.Y,1.e-6),Quantize(Rotation.Z,1.e-6),
        Quantize(Rotation.W,1.e-6),Quantize(Soc,1.e-8)};
    return HashDoubles(Values,UE_ARRAY_COUNT(Values));
}

FReplayResult RunReplay(const TArray<FReplayFrame>& Frames,const FReplayOptions& Options)
{
    FReplayResult Out;
    TourContact::FBody Body;
    Body.X=Options.Position;
    Body.V=Options.Velocity;
    Body.W=FVector::ZeroVector;
    Body.R=FQuat::Identity;
    Body.Moment=Options.Inertia;
    Body.Gravity=Options.Gravity;
    TourUltra::FBattery Pack;
    double Time=0.;
    uint64 Digest=1469598103934665603ull;
    bool bFinite=true;
    for (const FReplayFrame& Frame : Frames)
    {
        const FSubstepPlan Plan=PlanSubsteps(Frame.Dt,Options.Policy);
        if (Plan.Substeps<=0) continue;
        TourContact::FControls Controls;
        Controls.Pedal=Frame.Pedal;
        Controls.Brake=Frame.Brake;
        Controls.Steer=Frame.Steer;
        Controls.Grip=Frame.Grip;
        TourContact::FResult R;
        const double PrevVx=Body.V.X;
        const double PrevX=Body.X.X;
        TourContact::Solve(Body,Controls,Pack,Frame.Dt,Plan.Substeps,
            [](FVector,double& Beyond){Beyond=-1.;return 0.;},
            [&](int32,double,const TourContact::FBody& B,const TourContact::FPoint* Points,const TourContact::FResult& Step)
            {
                for (int32 I=0; I<4; ++I)
                {
                    Out.MaxLoad=FMath::Max(Out.MaxLoad,Step.Tires[I].LoadN);
                    Out.MaxTravel=FMath::Max(Out.MaxTravel,FMath::Abs(Points[I].Travel));
                }
                const FVector Fwd=B.R.GetForwardVector();
                const double U=B.V|FVector(Fwd.X,Fwd.Y,0.);
                const FVector Right=B.R.GetRightVector();
                if (U>2.)
                    Out.MaxBodySlipDeg=FMath::Max(Out.MaxBodySlipDeg,
                        FMath::Abs(FMath::RadiansToDegrees(FMath::Atan2(B.V|Right,U))));
            },R);
        Body.Advance(R.Force,R.Torque,Frame.Dt);
        Time+=Frame.Dt;
        Out.Substeps+=Plan.Substeps;
        ++Out.Frames;
        if (!FMath::IsFinite(Body.X.X) || !FMath::IsFinite(Body.V.X) || !FMath::IsFinite(Pack.Soc)) bFinite=false;
        // Digest the outer-frame result and state transition. Include the
        // force integral and battery state so a hidden physics change is seen.
        const double FrameValues[12]={
            Plan.OuterDt,R.Force.X,R.Force.Y,R.Force.Z,R.Torque.X,R.Torque.Y,R.Torque.Z,
            Pack.Soc,PrevVx,PrevX,Body.V.X,Body.X.X};
        Digest=HashDoubles(FrameValues,UE_ARRAY_COUNT(FrameValues),Digest);
        const uint64 BodyHash=HashBody(Time,Body.X,Body.V,Body.R,Frame.Steer);
        Digest^=BodyHash+0x9e3779b97f4a7c15ull+(Digest<<6)+(Digest>>2);
        if (Options.bRecordSamples)
        {
            Out.SampleTimes.Add(Time);
            Out.SamplePositions.Add(Body.X);
            Out.SampleVelocities.Add(Body.V);
        }
    }
    Out.Time=Time;
    Out.Position=Body.X;
    Out.Velocity=Body.V;
    Out.Rotation=Body.R;
    Out.Soc=Pack.Soc;
    Out.Digest=Digest;
    if (!bFinite) Out.Digest=0;
    return Out;
}
}
