#include "TourPhysicsCore.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

// Stage 1 acceptance: fixed-step policy, deterministic digests/replays and the
// pure-physics reference benchmark library. Prints machine-readable TOUR BENCH
// and TOUR CORE rows for before/after evidence.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysicsCoreTest,"UnrealTour.Drive.PhysicsCore",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourPhysicsCoreTest::RunTest(const FString&)
{
    using namespace TourPhysics;
    const double NaN=std::numeric_limits<double>::quiet_NaN();
    const auto Print=[](const TCHAR* Group,const FString& Text)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR %s %s"),Group,*Text);
    };

    // 1. Fixed-step / substep policy: 30/60/120/240 Hz all use a 1/960 s
    // inner step, so later force laws are evaluated at the same dt.
    const struct { double Hz; int32 Steps; } Rates[]={{30.,32},{60.,16},{120.,8},{240.,4}};
    for (const auto& Rate : Rates)
    {
        const FSubstepPlan Plan=PlanSubsteps(1./Rate.Hz);
        TestEqual(TEXT("Substep count follows the 1/960 s policy"),Plan.Substeps,Rate.Steps);
        TestTrue(TEXT("Inner step stays within the policy limit"),Plan.SubstepDt<=1./960.+1.e-12);
        TestTrue(TEXT("Outer time is conserved"),FMath::Abs(Plan.SubstepDt*Plan.Substeps-1./Rate.Hz)<1.e-12);
        Print(TEXT("CORE"),FString::Printf(TEXT("policy hz=%d substeps=%d inner_ms=%.6f"),
            int32(Rate.Hz),Plan.Substeps,Plan.SubstepDt*1000.));
    }
    TestEqual(TEXT("Zero frame has no substeps"),PlanSubsteps(0.).Substeps,0);
    TestEqual(TEXT("Negative frame has no substeps"),PlanSubsteps(-.1).Substeps,0);
    TestEqual(TEXT("Non-finite frame has no substeps"),PlanSubsteps(NaN).Substeps,0);
    TestEqual(TEXT("Huge frame is bounded by MaxSubsteps"),PlanSubsteps(5.).Substeps,32);
    {
        FStepPolicy Policy;
        Policy.MaxSubstep=1./240.;
        TestEqual(TEXT("Custom policy scales substeps"),PlanSubsteps(1./120.,Policy).Substeps,2);
        Policy.MinSubsteps=4;
        TestEqual(TEXT("MinSubsteps policy floor applies"),PlanSubsteps(1./960.,Policy).Substeps,4);
    }
    {
        FAccumulator Acc;
        Acc.MaxFrameDt=.05;
        TestTrue(TEXT("Normal frame passes through"),FMath::IsNearlyEqual(Acc.Add(.02),.02,1e-12));
        TestTrue(TEXT("Long frame clamps"),FMath::IsNearlyEqual(Acc.Add(.5),.05,1e-12));
        TestEqual(TEXT("Negative frame clamps to zero"),Acc.Add(-1.),0.);
        TestEqual(TEXT("NaN frame clamps to zero"),Acc.Add(NaN),0.);
        TestEqual(TEXT("Clamp counter tracks invalid frames"),Acc.Clamped,3);
        TestTrue(TEXT("Accumulator total is finite"),FMath::IsFinite(Acc.Total));
    }

    // 2. Digest determinism and sensitivity.
    {
        const double A[]={1.,2.,3.}, B[]={1.,2.,3.}, C[]={1.,2.,3.000001};
        TestEqual(TEXT("Hash is deterministic"),HashDoubles(A,3),HashDoubles(B,3));
        TestTrue(TEXT("Hash detects a small change"),HashDoubles(A,3)!=HashDoubles(C,3));
        const double Pz[]={0.}, Nz[]={-0.};
        TestEqual(TEXT("Negative zero folds into positive zero"),HashDoubles(Pz,1),HashDoubles(Nz,1));
        const double N1[]={NaN},N2[]={NaN};
        TestEqual(TEXT("NaN values hash stably"),HashDoubles(N1,1),HashDoubles(N2,1));
        TestEqual(TEXT("Empty hash is the seed"),HashDoubles(A,0),1469598103934665603ull);
    }

    // 3. Deterministic replay: repeated runs are bit-identical; one changed
    // input changes the digest; fixed-step rates agree on a short maneuver.
    TArray<FReplayFrame> Frames;
    for (int32 K=0; K<240; ++K)
    {
        FReplayFrame F;
        F.Dt=1./120.;
        const double T=K*F.Dt;
        F.Pedal=T<1.6 ? 1. : 0.;
        F.Brake=T>=1.6 ? .8 : 0.;
        F.Steer=T>=.3 && T<1.1 ? 1.5 : 0.;
        Frames.Add(F);
    }
    FReplayOptions Options;
    Options.bRecordSamples=true;
    const FReplayResult R1=RunReplay(Frames,Options);
    const FReplayResult R2=RunReplay(Frames,Options);
    TestTrue(TEXT("Replay is finite"),FMath::IsFinite(R1.Position.X)&&FMath::IsFinite(R1.Velocity.X));
    TestEqual(TEXT("Replay digest is bit-identical"),R1.Digest,R2.Digest);
    TestTrue(TEXT("Replay final position is identical"),R1.Position.Equals(R2.Position,0.));
    TestTrue(TEXT("Replay final velocity is identical"),R1.Velocity.Equals(R2.Velocity,0.));
    TestEqual(TEXT("Replay records every sample"),R1.SampleTimes.Num(),Frames.Num());
    TestTrue(TEXT("Replay max travel stays bounded"),R1.MaxTravel<=.1201);
    TestTrue(TEXT("Replay loads stay non-negative"),R1.MaxLoad>0.);
    Print(TEXT("CORE"),FString::Printf(TEXT("replay frames=%d substeps=%lld digest=%llu x=%.4f vx=%.4f"),
        R1.Frames,R1.Substeps,(unsigned long long)R1.Digest,R1.Position.X,R1.Velocity.X));
    {
        TArray<FReplayFrame> Changed=Frames;
        Changed[60].Steer=1.6;
        const FReplayResult R3=RunReplay(Changed,Options);
        TestTrue(TEXT("Replay digest detects an input change"),R3.Digest!=R1.Digest);
    }
    {
        FReplayResult Ref;
        double MinVx=1.e9,MaxVx=-1.e9,MinX=1.e9,MaxX=-1.e9,MinY=1.e9,MaxY=-1.e9;
        for (int32 Hz : {30,60,120,240})
        {
            TArray<FReplayFrame> RateFrames;
            for (int32 K=0; K<Hz*2; ++K)
            {
                FReplayFrame F;
                F.Dt=1./Hz;
                const double T=K*F.Dt;
                F.Pedal=T<1.6 ? 1. : 0.;
                F.Brake=T>=1.6 ? .8 : 0.;
                F.Steer=T>=.3 && T<1.1 ? 1.5 : 0.;
                RateFrames.Add(F);
            }
            const FReplayResult Rate=RunReplay(RateFrames);
            if (Hz==120) Ref=Rate;
            Print(TEXT("CORE"),FString::Printf(TEXT("replay_rate hz=%d x=%.4f y=%.4f vx=%.4f digest=%llu"),
                Hz,Rate.Position.X,Rate.Position.Y,Rate.Velocity.X,(unsigned long long)Rate.Digest));
            MinVx=FMath::Min(MinVx,Rate.Velocity.X); MaxVx=FMath::Max(MaxVx,Rate.Velocity.X);
            MinX=FMath::Min(MinX,Rate.Position.X); MaxX=FMath::Max(MaxX,Rate.Position.X);
            MinY=FMath::Min(MinY,Rate.Position.Y); MaxY=FMath::Max(MaxY,Rate.Position.Y);
        }
        TestTrue(TEXT("Replay final speed converges across 30-240 Hz"),
            (MaxVx-MinVx)/FMath::Max(1.,FMath::Abs(Ref.Velocity.X))<.02);
        TestTrue(TEXT("Replay final position converges across 30-240 Hz"),
            FMath::Abs(MaxX-MinX)<.02*FMath::Max(1.,FMath::Abs(Ref.Position.X))&&
            FMath::Abs(MaxY-MinY)<.05);
    }

    // 4. Reference benchmarks on the production pure-physics path.
    {
        const auto Straight=RunStraightBenchmark(120.,90.);
        Print(TEXT("BENCH"),FString::Printf(TEXT("straight hz=120 to100_s=%.4f to200_s=%.4f time400_s=%.4f trap400_kph=%.3f peak_kph=%.3f brake100_m=%.3f brake200_m=%.3f valid=%d"),
            Straight.To100,Straight.To200,Straight.Time400,Straight.TrapKph,Straight.PeakKph,
            Straight.Brake100,Straight.Brake200,int32(Straight.bValid)));
        TestTrue(TEXT("Benchmark straight is valid"),Straight.bValid);
        TestTrue(TEXT("Benchmark 0-100 in band"),Straight.To100>2.2&&Straight.To100<2.6);
        TestTrue(TEXT("Benchmark 0-200 in band"),Straight.To200>5.5&&Straight.To200<6.2);
        TestTrue(TEXT("Benchmark 400 m in band"),Straight.Time400>9.0&&Straight.Time400<9.5);
        TestTrue(TEXT("Benchmark 400 m trap in band"),Straight.TrapKph>245.&&Straight.TrapKph<260.);
        TestTrue(TEXT("Benchmark peak speed in band"),Straight.PeakKph>355.&&Straight.PeakKph<368.);
        TestTrue(TEXT("Benchmark 100-0 in band"),Straight.Brake100>31.5&&Straight.Brake100<33.);
        TestTrue(TEXT("Benchmark 200-0 in band"),Straight.Brake200>123.&&Straight.Brake200<127.);
    }
    {
        const auto Launch=RunLaunchBenchmark(120.);
        Print(TEXT("BENCH"),FString::Printf(TEXT("launch hz=120 to100_s=%.4f peak_slip_deg=%.3f max_travel_m=%.4f valid=%d"),
            Launch.To100,Launch.PeakSlipDeg,Launch.MaxTravel,int32(Launch.bValid)));
        TestTrue(TEXT("Benchmark launch reaches 100 km/h in band"),Launch.To100>2.1&&Launch.To100<2.8);
        TestTrue(TEXT("Benchmark launch stays inside travel"),Launch.MaxTravel<=.1201);
    }
    {
        double MinTo100=1.e9,MaxTo100=0.;
        for (int32 Hz : {30,60,120,240})
        {
            const auto Launch=RunLaunchBenchmark(Hz);
            Print(TEXT("BENCH"),FString::Printf(TEXT("launch_rate hz=%d to100_s=%.4f"),Hz,Launch.To100));
            MinTo100=FMath::Min(MinTo100,Launch.To100);
            MaxTo100=FMath::Max(MaxTo100,Launch.To100);
        }
        TestTrue(TEXT("Launch converges across 30-240 Hz"),(MaxTo100-MinTo100)/FMath::Max(1.e-9,MinTo100)<.03);
    }
    {
        const auto B100=RunBrakeBenchmark(100.,120.);
        const auto B200=RunBrakeBenchmark(200.,120.);
        Print(TEXT("BENCH"),FString::Printf(TEXT("brake hz=120 brake100_m=%.3f brake200_m=%.3f peak_pitch_deg=%.3f"),
            B100.StopDistance,B200.StopDistance,FMath::Max(B100.PeakPitchDeg,B200.PeakPitchDeg)));
        TestTrue(TEXT("Benchmark 100-0 braking in band"),B100.StopDistance>29.&&B100.StopDistance<37.);
        TestTrue(TEXT("Benchmark 200-0 braking in band"),B200.StopDistance>115.&&B200.StopDistance<140.);
    }
    {
        const auto Corner=RunCornerBenchmark(25.,3.,120.);
        Print(TEXT("BENCH"),FString::Printf(TEXT("corner hz=120 speed_mps=25 steer_deg=3 ay_g=%.4f peak_roll_deg=%.3f peak_slip_deg=%.3f valid=%d"),
            Corner.CornerAyG,Corner.PeakRollDeg,Corner.PeakSlipDeg,int32(Corner.bValid)));
        TestTrue(TEXT("Benchmark steady cornering has lateral acceleration"),Corner.CornerAyG>.75&&Corner.CornerAyG<1.05);
        TestTrue(TEXT("Benchmark cornering stays mirrored in roll magnitude"),Corner.PeakRollDeg>.2&&Corner.PeakRollDeg<4.);
    }
    {
        const auto Slalom=RunSlalomBenchmark(120.);
        Print(TEXT("BENCH"),FString::Printf(TEXT("slalom hz=120 peak_ay_g=%.4f peak_slip_deg=%.3f max_body_slip_deg=%.3f valid=%d"),
            Slalom.PeakAyG,Slalom.PeakSlipDeg,Slalom.MaxBodySlipDeg,int32(Slalom.bValid)));
        TestTrue(TEXT("Benchmark slalom is finite and controlled"),Slalom.bValid&&Slalom.PeakAyG>.05&&Slalom.PeakAyG<1.5);
        TestTrue(TEXT("Benchmark slalom sideslip stays bounded"),Slalom.MaxBodySlipDeg<12.);
    }
    {
        const auto Step=RunStepSteerBenchmark(120.);
        Print(TEXT("BENCH"),FString::Printf(TEXT("step_steer hz=120 final_yaw_dps=%.3f overshoot_pct=%.2f max_body_slip_deg=%.3f valid=%d"),
            Step.FinalYawDps,Step.OvershootPct,Step.MaxBodySlipDeg,int32(Step.bValid)));
        TestTrue(TEXT("Benchmark step steer builds yaw rate"),Step.FinalYawDps>5.&&Step.FinalYawDps<20.);
        TestTrue(TEXT("Benchmark step steer overshoot stays moderate"),Step.OvershootPct<10.);
        TestTrue(TEXT("Benchmark step steer sideslip stays bounded"),Step.MaxBodySlipDeg<5.);
    }
    return true;
}
#endif
