#pragma once
#include "CoreMinimal.h"

namespace TourUltra { struct FVehicleState; }

// Stage 1 solver foundation: fixed-step policy, deterministic state digests,
// replay harness and pure-physics reference benchmarks. All SI. No world or
// UObject access. The policy is shared by the Chaos contact callback, the
// pure-physics tests and the benchmark tools.
namespace TourPhysics
{
    struct FStepPolicy
    {
        // 1/960 s is 8 intervals at 120 Hz; 30/60/120/240 Hz then run
        // 32/16/8/4 substeps with the same inner integration step.
        double MaxSubstep=1./960.;
        int32 MinSubsteps=1;
        int32 MaxSubsteps=32;
    };

    struct FSubstepPlan
    {
        int32 Substeps=0;
        double OuterDt=0.;
        double SubstepDt=0.;
    };

    FSubstepPlan PlanSubsteps(double Dt,const FStepPolicy& Policy=FStepPolicy());

    // Bounded simulation-time accumulator for variable outer frames. Clamps
    // non-finite/negative frames to zero and oversized frames to MaxFrameDt;
    // callers still receive the clamped outer step to integrate.
    struct FAccumulator
    {
        double Total=0.;
        int32 Frames=0;
        int32 Clamped=0;
        double MaxFrameDt=.1;
        double Add(double Dt);
        void Reset() { Total=0.; Frames=0; Clamped=0; }
    };

    // FNV-1a over the raw IEEE-754 bytes of each value (after canonicalising
    // NaN and -0.0) so equality is exact and platform-deterministic.
    uint64 HashDoubles(const double* Values,int32 Count,uint64 Seed=1469598103934665603ull);
    uint64 HashBody(double Time,const FVector& Position,const FVector& Velocity,
                    const FQuat& Rotation,double SteerDeg=0.);
    uint64 HashFinalState(double Time,const FVector& Position,const FVector& Velocity,
                          const FQuat& Rotation,double Soc);

    struct FReplayFrame
    {
        double Dt=1./120.;
        double Pedal=0.,Brake=0.,Steer=0.,Grip=1.;
    };

    struct FReplayOptions
    {
        FStepPolicy Policy;
        FVector Position=FVector(0.,0.,.5);
        FVector Velocity=FVector::ZeroVector;
        FVector Inertia=FVector(2435.*(1.96*1.96+.66*.66)/12.,2435.*(4.88*4.88+.66*.66)/12.,
            2435.*(4.88*4.88+1.96*1.96)/12.);
        double Gravity=-9.81;
        bool bRecordSamples=false;
    };

    struct FReplayResult
    {
        double Time=0.;
        FVector Position=FVector::ZeroVector,Velocity=FVector::ZeroVector;
        FQuat Rotation=FQuat::Identity;
        double MaxLoad=0.,MaxTravel=0.,MaxBodySlipDeg=0.,Soc=.96;
        int64 Substeps=0;
        int32 Frames=0;
        uint64 Digest=1469598103934665603ull;
        TArray<double> SampleTimes;
        TArray<FVector> SamplePositions;
        TArray<FVector> SampleVelocities;
    };

    // Deterministic pure-physics replay on a flat road using the production
    // TourContact::Solve contract (predict inside Solve with PlanSubsteps, apply
    // averaged force per outer frame, advance rigid body). Same inputs produce
    // the same digest on repeated calls.
    FReplayResult RunReplay(const TArray<FReplayFrame>& Frames,const FReplayOptions& Options= FReplayOptions());

    struct FBenchmarkMetrics
    {
        double Hz=0.,Duration=0.,To100=0.,To200=0.,Time400=0.,TrapKph=0.,PeakKph=0.;
        double Brake100=0.,Brake200=0.,StopDistance=0.,StopStartKph=0.;
        double CornerAyG=0.,PeakAyG=0.,PeakRollDeg=0.,PeakPitchDeg=0.,FinalYawDps=0.,OvershootPct=0.;
        double PeakSlipDeg=0.,MaxTravel=0.,MaxLoad=0.,MinLoad=0.,MaxBodySlipDeg=0.;
        int64 Substeps=0;
        bool bValid=true;
    };

    // Reference scenarios on a flat road using the production solver. Times
    // include the standard straight schedule: 2 s idle, full pedal to 62 s,
    // coast to 72 s, full brake. Values are deterministic for a fixed build.
    FBenchmarkMetrics RunStraightBenchmark(double Hz,double DurationS=90.,const FStepPolicy& Policy=FStepPolicy(),
        TourUltra::FVehicleState* Vehicle=nullptr);
    FBenchmarkMetrics RunLaunchBenchmark(double Hz,const FStepPolicy& Policy=FStepPolicy(),
        TourUltra::FVehicleState* Vehicle=nullptr);
    FBenchmarkMetrics RunBrakeBenchmark(double StartKph,double Hz,const FStepPolicy& Policy=FStepPolicy(),
        TourUltra::FVehicleState* Vehicle=nullptr);
    FBenchmarkMetrics RunCornerBenchmark(double SpeedMps,double SteerDeg,double Hz,const FStepPolicy& Policy=FStepPolicy(),
        TourUltra::FVehicleState* Vehicle=nullptr);
    FBenchmarkMetrics RunSlalomBenchmark(double Hz,const FStepPolicy& Policy=FStepPolicy());
    FBenchmarkMetrics RunStepSteerBenchmark(double Hz,const FStepPolicy& Policy=FStepPolicy());
}
