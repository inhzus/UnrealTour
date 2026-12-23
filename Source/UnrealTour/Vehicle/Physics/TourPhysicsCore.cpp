#include "TourPhysicsCore.h"
#include "TourContact.h"
#include <limits>

namespace TourPhysics
{
namespace
{
double FlatHeight(FVector,double& Beyond)
{
    Beyond=-1.;
    return 0.;
}
}

FSubstepPlan PlanSubsteps(double Dt,const FStepPolicy& Policy)
{
    FSubstepPlan Plan;
    if (!FMath::IsFinite(Dt) || !(Dt>0.)) return Plan;
    const double MaxStep=FMath::Max(1.e-6,Policy.MaxSubstep);
    const int32 Min=FMath::Max(1,Policy.MinSubsteps);
    const int32 Max=FMath::Max(Min,Policy.MaxSubsteps);
    // Engine callback deltas arrive as float-derived seconds (e.g. 1/120 s is
    // 0.0083333337679...), so an exact multiple divided by 1/960 is slightly
    // above an integer (8.0000004). A relative 1e-5 tolerance prevents an extra
    // spurious substep and keeps the inner step at the intended 1/960 s.
    const double Ratio=Dt/MaxStep;
    const int32 Requested=FMath::Max(1,FMath::CeilToInt32(Ratio-1.e-5));
    const int32 Count=FMath::Clamp(Requested,Min,Max);
    Plan.Substeps=Count;
    Plan.OuterDt=Dt;
    Plan.SubstepDt=Dt/Count;
    Plan.RequestedSubsteps=Requested;
    Plan.bClamped=Requested>Max;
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

int32 FSimClock::Advance(double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt>0.))
    {
        ++InvalidFrames;
        Alpha=Accumulator*TickHz;
        return 0;
    }
    if (Dt>MaxFrameDt)
    {
        Dt=MaxFrameDt;
        ++ClampedFrames;
    }
    const double StepDt=1./FMath::Max(1.e-6,TickHz);
    Accumulator+=Dt;
    int32 Count=0;
    const double Eps=1.e-9*StepDt;
    while (Accumulator+Eps>=StepDt)
    {
        Accumulator-=StepDt;
        ++Tick;
        ++Count;
    }
    if (Accumulator<0.) Accumulator=0.;
    Alpha=FMath::Clamp(Accumulator/StepDt,0.,1.);
    return Count;
}

void IntegrateOscillator(EIntegrator Integrator,double& X,double& V,
    double Omega,double Zeta,double Force,double Dt)
{
    const double W2=Omega*Omega;
    const double C=2.*Zeta*Omega;
    auto Accel=[&](double Px,double Pv){ return Force-W2*Px-C*Pv; };
    switch (Integrator)
    {
    case EIntegrator::ExplicitEuler:
    {
        const double A=Accel(X,V);
        X+=V*Dt;
        V+=A*Dt;
        break;
    }
    case EIntegrator::SemiImplicitEuler:
    {
        const double A=Accel(X,V);
        V+=A*Dt;
        X+=V*Dt;
        break;
    }
    case EIntegrator::VelocityVerlet:
    {
        const double A0=Accel(X,V);
        const double X1=X+V*Dt+.5*A0*Dt*Dt;
        const double VPred=V+A0*Dt;
        const double A1=Accel(X1,VPred);
        V+=.5*(A0+A1)*Dt;
        X=X1;
        break;
    }
    case EIntegrator::RK4:
    {
        const double K1x=V,K1v=Accel(X,V);
        const double K2x=V+.5*Dt*K1v,K2v=Accel(X+.5*Dt*K1x,V+.5*Dt*K1v);
        const double K3x=V+.5*Dt*K2v,K3v=Accel(X+.5*Dt*K2x,V+.5*Dt*K2v);
        const double K4x=V+Dt*K3v,K4v=Accel(X+Dt*K3x,V+Dt*K3v);
        X+=(Dt/6.)*(K1x+2.*K2x+2.*K3x+K4x);
        V+=(Dt/6.)*(K1v+2.*K2v+2.*K3v+K4v);
        break;
    }
    }
}

double OscillatorEnergy(double X,double V,double Omega)
{
    return .5*V*V+.5*Omega*Omega*X*X;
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
    auto Observe=[&](int32,double,const TourContact::FBody& B,const TourContact::FPoint* Points,const TourContact::FResult& Step)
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
    };
    for (const FReplayFrame& Frame : Frames)
    {
        const FSubstepPlan Plan=PlanSubsteps(Frame.Dt,Options.Policy);
        if (Plan.Substeps<=0) continue;
        TourContact::FControls Controls;
        Controls.Pedal=Frame.Pedal;
        Controls.Brake=Frame.Brake;
        Controls.Steer=Frame.Steer;
        Controls.Grip=Frame.Grip;
        FVector LastApplied=FVector::ZeroVector,LastTorque=FVector::ZeroVector;
        double LastNormal=0.;
        if (Options.bSubstepIntegration)
        {
            // Fixed inner tick loop: body and stateful force model advance at
            // the same h, so the result does not depend on outer frame cadence
            // when inputs align to tick boundaries. Digest per tick.
            for (int32 J=0; J<Plan.Substeps; ++J)
            {
                const double H=Plan.SubstepDt;
                const FVector PrevV=Body.V, PrevX=Body.X;
                TourContact::FResult R;
                TourContact::Solve(Body,Controls,Pack,H,1,FlatHeight,Observe,R,nullptr);
                Body.Advance(R.Force,R.Torque,H);
                Time+=H;
                ++Out.Substeps;
                if (!FMath::IsFinite(Body.X.X)||!FMath::IsFinite(Body.V.X)||!FMath::IsFinite(Pack.Soc)) bFinite=false;
                const double TickValues[24]={
                    H,R.Force.X,R.Force.Y,R.Force.Z,R.Torque.X,R.Torque.Y,R.Torque.Z,
                    R.Ledger.Applied.X,R.Ledger.Applied.Y,R.Ledger.Applied.Z,
                    R.Ledger.Gravity.Z,R.Ledger.NormalSumN,Pack.Soc,
                    PrevV.X,PrevX.X,Body.V.X,Body.X.X,Body.V.Y,Body.X.Y,Body.R.X,Body.R.Y,
                    Body.R.Z,Body.R.W,Frame.Steer};
                Digest=HashDoubles(TickValues,UE_ARRAY_COUNT(TickValues),Digest);
                const uint64 BodyHash=HashBody(Time,Body.X,Body.V,Body.R,Frame.Steer);
                Digest^=BodyHash+0x9e3779b97f4a7c15ull+(Digest<<6)+(Digest>>2);
                LastApplied=R.Ledger.Applied;
                LastTorque=R.Ledger.Torque;
                LastNormal=R.Ledger.NormalSumN;
            }
        }
        else
        {
            const double PrevVx=Body.V.X;
            const double PrevX=Body.X.X;
            TourContact::FResult R;
            TourContact::Solve(Body,Controls,Pack,Frame.Dt,Plan.Substeps,FlatHeight,Observe,R);
            Body.Advance(R.Force,R.Torque,Frame.Dt);
            Time+=Frame.Dt;
            Out.Substeps+=Plan.Substeps;
            if (!FMath::IsFinite(Body.X.X) || !FMath::IsFinite(Body.V.X) || !FMath::IsFinite(Pack.Soc)) bFinite=false;
            // Digest the outer-frame result and state transition. Include the
            // force integral and battery state so a hidden physics change is seen.
            const double FrameValues[12]={
                Plan.OuterDt,R.Force.X,R.Force.Y,R.Force.Z,R.Torque.X,R.Torque.Y,R.Torque.Z,
                Pack.Soc,PrevVx,PrevX,Body.V.X,Body.X.X};
            Digest=HashDoubles(FrameValues,UE_ARRAY_COUNT(FrameValues),Digest);
            const uint64 BodyHash=HashBody(Time,Body.X,Body.V,Body.R,Frame.Steer);
            Digest^=BodyHash+0x9e3779b97f4a7c15ull+(Digest<<6)+(Digest>>2);
            LastApplied=R.Ledger.Applied;
            LastTorque=R.Ledger.Torque;
            LastNormal=R.Ledger.NormalSumN;
        }
        ++Out.Frames;
        if (Options.bRecordSamples)
        {
            Out.SampleTimes.Add(Time);
            Out.SamplePositions.Add(Body.X);
            Out.SampleVelocities.Add(Body.V);
            Out.SampleAppliedForces.Add(LastApplied);
            Out.SampleAppliedTorques.Add(LastTorque);
            Out.SampleNormalSumN.Add(LastNormal);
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

FFixedTickResult RunFixedTickReplay(const TArray<double>& FrameDts,
    const TArray<FInputScheduleEntry>& Schedule,const FFixedTickOptions& Options)
{
    FFixedTickResult Out;
    TourContact::FBody Body;
    Body.X=Options.Position;
    Body.V=Options.Velocity;
    Body.W=FVector::ZeroVector;
    Body.R=FQuat::Identity;
    Body.Moment=Options.Inertia;
    Body.Gravity=Options.Gravity;
    TourUltra::FBattery Pack;
    FSimClock Clock;
    Clock.TickHz=1./FMath::Max(1.e-6,Options.Policy.MaxSubstep);
    const double H=Clock.Step();
    int64 Tick=0;
    uint64 Digest=1469598103934665603ull;
    uint64 ForceDigest=1469598103934665603ull;
    auto Observe=[&](int32,double,const TourContact::FBody& B,const TourContact::FPoint* Points,const TourContact::FResult& Step)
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
    };
    for (double FrameDt : FrameDts)
    {
        const int32 Ticks=Clock.Advance(FrameDt);
        ++Out.OuterFrames;
        for (int32 K=0; K<Ticks; ++K)
        {
            const double TickTime=double(Tick)*H;
            TourContact::FControls Controls;
            for (const FInputScheduleEntry& E : Schedule)
            {
                if (E.Time<=TickTime+1.e-9)
                {
                    Controls.Pedal=E.Pedal; Controls.Brake=E.Brake;
                    Controls.Steer=E.Steer; Controls.Grip=E.Grip;
                }
                else break;
            }
            TourContact::FResult R;
            const FVector PrevV=Body.V, PrevX=Body.X;
            TourContact::Solve(Body,Controls,Pack,H,1,FlatHeight,Observe,R,nullptr);
            Body.Advance(R.Force,R.Torque,H);
            ++Tick;
            Out.Ticks=Tick;
            Out.Time=double(Tick)*H;
            const double TickValues[26]={
                H,R.Force.X,R.Force.Y,R.Force.Z,R.Torque.X,R.Torque.Y,R.Torque.Z,
                R.Ledger.Applied.X,R.Ledger.Applied.Y,R.Ledger.Applied.Z,
                R.Ledger.Gravity.Z,R.Ledger.NormalSumN,Pack.Soc,
                PrevV.X,PrevV.Y,PrevV.Z,PrevX.X,PrevX.Y,PrevX.Z,
                Body.V.X,Body.V.Y,Body.V.Z,Body.X.X,Body.X.Y,Body.X.Z,Controls.Steer};
            Digest=HashDoubles(TickValues,UE_ARRAY_COUNT(TickValues),Digest);
            const uint64 BodyHash=HashBody(Out.Time,Body.X,Body.V,Body.R,Controls.Steer);
            Digest^=BodyHash+0x9e3779b97f4a7c15ull+(Digest<<6)+(Digest>>2);
            const double ForceValues[12]={
                R.Ledger.Applied.X,R.Ledger.Applied.Y,R.Ledger.Applied.Z,
                R.Ledger.Gravity.X,R.Ledger.Gravity.Y,R.Ledger.Gravity.Z,
                R.Ledger.Torque.X,R.Ledger.Torque.Y,R.Ledger.Torque.Z,
                R.Ledger.NormalSumN,R.Ledger.TireLongitudinal.X,R.Ledger.TireLateral.Y};
            ForceDigest=HashDoubles(ForceValues,UE_ARRAY_COUNT(ForceValues),ForceDigest);
            if (Options.bRecordForceRows)
            {
                Out.ForceTimes.Add(TickTime);
                Out.AppliedForces.Add(R.Ledger.Applied);
                Out.AppliedTorques.Add(R.Ledger.Torque);
                Out.ForceVelocities.Add(Body.V);
                Out.NormalSums.Add(R.Ledger.NormalSumN);
            }
        }
        if (Options.bRecordSamples)
        {
            Out.SampleTimes.Add(Out.Time);
            Out.SamplePositions.Add(Body.X);
            Out.SampleVelocities.Add(Body.V);
        }
    }
    Out.Position=Body.X;
    Out.Velocity=Body.V;
    Out.Rotation=Body.R;
    Out.Soc=Pack.Soc;
    Out.Digest=Digest;
    Out.ForceDigest=ForceDigest;
    Out.ClampedFrames=Clock.ClampedFrames;
    if (!FMath::IsFinite(Body.X.X)||!FMath::IsFinite(Body.V.X)||!FMath::IsFinite(Pack.Soc))
    {
        Out.Digest=0;
        Out.ForceDigest=0;
    }
    return Out;
}
}
