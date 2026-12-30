#pragma once
#include "CoreMinimal.h"

namespace TourUltra { struct FVehicleState; }

// Stage 1 solver foundation: fixed-step policy, deterministic state digests,
// replay harness and pure-physics reference benchmarks. All SI. No world or
// UObject access. The policy is shared by the Chaos contact callback, the
// pure-physics tests and the benchmark tools.
namespace TourPhysics
{
    // Physics 2.1 Pillar 3 (P2): Unified track environment SSOT shared across
    // Aero ISA air density, MF6.2 3-zone tire cooling, and multi-node brake thermal
    // cooling (eliminates dry 15 C aero / 25 C tire / 35 C brake ambient divergence).
    struct FTrackEnvironment
    {
        static constexpr double DefaultDryAmbientTempC = 20.0; // C, standard circuit dry ambient [Real]
        static constexpr double DefaultDryTrackTempC = 28.0;   // C, sun-warmed dry asphalt [Real]
        static constexpr double UnsetTempSentinelC = -1000.0;  // C, sentinel meaning unset/fallback [Tuned]

        double AmbientTempC = DefaultDryAmbientTempC;          // C
        double TrackTempC = DefaultDryTrackTempC;              // C
        double AltitudeM = 0.0;                                // m
        double AirDensityKgM3 = 1.2041;                        // kg/m^3, ISA rho(0 m, 20 C) [Real]
    };

    // Body integrator used by the reference loop. Semi-implicit (symplectic)
    // Euler is the production default (chaos-compatible, stable for the
    // 51 kN/m wheel rate at 1/960 s). The alternatives are exposed for
    // validation/benchmark comparisons of numerical damping and energy drift.
    enum class EIntegrator : uint8
    {
        ExplicitEuler=0,
        SemiImplicitEuler=1,
        VelocityVerlet=2,
        RK4=3
    };

    struct FStepPolicy
    {
        // 1/960 s is 8 intervals at 120 Hz; 30/60/120/240 Hz then run
        // 32/16/8/4 substeps with the same inner integration step.
        double MaxSubstep=1./960.;
        int32 MinSubsteps=1;
        int32 MaxSubsteps=32;
        EIntegrator Integrator=EIntegrator::SemiImplicitEuler;
    };

    struct FSubstepPlan
    {
        int32 Substeps=0;
        double OuterDt=0.;
        double SubstepDt=0.;
        int32 RequestedSubsteps=0;
        bool bClamped=false;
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

    // Fixed-tick accumulator for arbitrary/variable outer frame cadence.
    // Advance() consumes an outer frame delta and returns the number of whole
    // fixed inner ticks to run; Alpha is the leftover fraction in [0, 1) for
    // render interpolation. Non-finite/negative frames are ignored; oversized
    // frames are clamped to MaxFrameDt and counted. Tick timestamps are
    // computed as Tick/TickHz (not accumulated) for cross-cadence determinism.
    struct FSimClock
    {
        double TickHz=960.;
        double MaxFrameDt=.25;
        double Accumulator=0.;
        int64 Tick=0;
        int32 ClampedFrames=0;
        int32 InvalidFrames=0;
        double Alpha=0.;
        int32 Advance(double Dt);
        void Reset() { Accumulator=0.; Tick=0; ClampedFrames=0; InvalidFrames=0; Alpha=0.; }
        double Step() const { return 1./TickHz; }
        double Time() const { return double(Tick)/TickHz; }
    };

    // Linear damped oscillator validation helper (unit mass, spring k=omega^2,
    // damper c=2*zeta*omega, optional constant forcing). Used by the physics
    // loop test to quantify integrator stability/energy drift against the
    // semi-implicit Euler production choice.
    void IntegrateOscillator(EIntegrator Integrator,double& X,double& V,
        double Omega,double Zeta,double Force,double Dt);
    double OscillatorEnergy(double X,double V,double Omega);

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
        // When true the rigid body advances on every inner tick (same h as the
        // force model) instead of once per outer frame with the averaged
        // force. This is the fixed-step reference loop: with an input
        // schedule that aligns to tick boundaries, 30/60/120/240 Hz produce
        // bit-identical state and digests. Set false to compare the legacy
        // outer-frame integration.
        bool bSubstepIntegration=true;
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
        TArray<FVector> SampleAppliedForces;
        TArray<FVector> SampleAppliedTorques;
        TArray<double> SampleNormalSumN;
    };

    // Deterministic pure-physics replay on a flat road using the production
    // TourContact::Solve contract (predict inside Solve with PlanSubsteps, apply
    // averaged force per outer frame, advance rigid body). Same inputs produce
    // the same digest on repeated calls.
    FReplayResult RunReplay(const TArray<FReplayFrame>& Frames,const FReplayOptions& Options= FReplayOptions());

    // Tick-indexed input schedule and fixed-tick replay independent of outer
    // frame cadence. Controls are sampled at each fixed inner tick start time
    // (last entry with Time <= tickTime); outer frame deltas only determine
    // how many ticks are executed per batch. Runners with different frame
    // cadences that execute the same number of ticks produce identical state,
    // force rows and digests.
    struct FInputScheduleEntry
    {
        double Time=0.;
        double Pedal=0.,Brake=0.,Steer=0.,Grip=1.;
    };
    struct FFixedTickOptions
    {
        FStepPolicy Policy;
        FVector Position=FVector(0.,0.,.5);
        FVector Velocity=FVector::ZeroVector;
        FVector Inertia=FVector(2435.*(1.96*1.96+.66*.66)/12.,2435.*(4.88*4.88+.66*.66)/12.,
            2435.*(4.88*4.88+1.96*1.96)/12.);
        double Gravity=-9.81;
        bool bRecordForceRows=true;
        bool bRecordSamples=false;
    };
    struct FFixedTickResult
    {
        double Time=0.;
        FVector Position=FVector::ZeroVector,Velocity=FVector::ZeroVector;
        FQuat Rotation=FQuat::Identity;
        double Soc=.96,MaxLoad=0.,MaxTravel=0.,MaxBodySlipDeg=0.;
        int64 Ticks=0;
        int32 OuterFrames=0,ClampedFrames=0;
        uint64 Digest=1469598103934665603ull;
        uint64 ForceDigest=1469598103934665603ull;
        TArray<double> ForceTimes;
        TArray<FVector> AppliedForces;
        TArray<FVector> AppliedTorques;
        TArray<FVector> ForceVelocities;
        TArray<double> NormalSums;
        TArray<double> SampleTimes;
        TArray<FVector> SamplePositions;
        TArray<FVector> SampleVelocities;
    };
    FFixedTickResult RunFixedTickReplay(const TArray<double>& FrameDts,
        const TArray<FInputScheduleEntry>& Schedule,const FFixedTickOptions& Options=FFixedTickOptions());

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
