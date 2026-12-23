#include "TourPhysicsCore.h"
#include "TourContact.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

// Step 1 physics-loop acceptance: fixed-tick policy and accumulator, force /
// torque ledger completeness and Newton-Euler consistency, cross-cadence
// bit-identical replay determinism, integrator comparison and inner-rate
// convergence on the production force model. Prints TOUR LOOP rows.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysicsLoopTest,"UnrealTour.Drive.PhysicsLoop",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourPhysicsLoopTest::RunTest(const FString&)
{
    using namespace TourPhysics;
    const auto Print=[](const TCHAR* Group,const FString& Text)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR %s %s"),Group,*Text);
    };
    const double NaN=std::numeric_limits<double>::quiet_NaN();
    const double H=1./960.;
    const double Mass=TourUltra::FSpec::Mass;

    // 1. Fixed-step policy diagnostics and fixed-tick accumulator.
    {
        const struct { int32 Hz; int32 Expected; } Rates[]={{30,32},{60,16},{120,8},{240,4},{480,2},{960,1},{1920,1}};
        for (const auto& Rate : Rates)
        {
            const FSubstepPlan P=PlanSubsteps(1./Rate.Hz);
            TestEqual(TEXT("Policy substep count"),P.Substeps,Rate.Expected);
            TestTrue(TEXT("Inner step bounded by 1/960 s"),P.SubstepDt<=H+1.e-12);
            TestTrue(TEXT("Inner step is fixed at 1/960 s where requested"),P.SubstepDt<=H+1.e-12&&
                (Rate.Hz<=960 ? FMath::Abs(P.SubstepDt-H)<1.e-12 : P.SubstepDt<H));
            TestTrue(TEXT("Outer time conserved"),FMath::Abs(P.SubstepDt*P.Substeps-1./Rate.Hz)<1.e-12);
            TestTrue(TEXT("Normal policy frames are not clamped"),!P.bClamped);
            Print(TEXT("LOOP"),FString::Printf(TEXT("policy hz=%d substeps=%d inner_ms=%.6f clamped=%d"),
                Rate.Hz,P.Substeps,P.SubstepDt*1000.,int32(P.bClamped)));
        }
        {
            const FSubstepPlan Huge=PlanSubsteps(5.);
            TestEqual(TEXT("Oversized frame bounded by MaxSubsteps"),Huge.Substeps,32);
            TestTrue(TEXT("Oversized frame is flagged as clamped"),Huge.bClamped);
            TestTrue(TEXT("Requested substeps are reported"),Huge.RequestedSubsteps>32);
            const FSubstepPlan Low=PlanSubsteps(1./20.);
            TestTrue(TEXT("20 Hz frame exceeds 32-substep buffer and is flagged"),Low.bClamped&&Low.Substeps==32);
            Print(TEXT("LOOP"),FString::Printf(TEXT("clamp frame20hz substeps=%d requested=%d inner_ms=%.4f clamped=%d"),
                Low.Substeps,Low.RequestedSubsteps,Low.SubstepDt*1000.,int32(Low.bClamped)));
        }
        {
            // UE passes callback deltas as float-derived seconds (1/120 s is
            // 0.0083333337679...). This must still plan 8 substeps at 1/960 s,
            // not 9 substeps, otherwise the active Chaos callback inner rate
            // silently drifts off the 1/960 s policy.
            const FSubstepPlan F120=PlanSubsteps(double(float(1./120.)));
            const FSubstepPlan F240=PlanSubsteps(double(float(1./240.)));
            TestEqual(TEXT("Float-derived 1/120 s callback plans 8 substeps"),F120.Substeps,8);
            TestEqual(TEXT("Float-derived 1/240 s callback plans 4 substeps"),F240.Substeps,4);
            TestTrue(TEXT("Float-derived callback keeps 1/960 s inner step"),F120.SubstepDt<=H+1.e-7&&
                FMath::IsNearlyEqual(F120.SubstepDt,H,1.e-6));
            Print(TEXT("LOOP"),FString::Printf(TEXT("float_callback f120_substeps=%d inner_ms=%.6f f240_substeps=%d inner_ms=%.6f"),
                F120.Substeps,F120.SubstepDt*1000.,F240.Substeps,F240.SubstepDt*1000.));
        }
        FSimClock Clock;
        Clock.TickHz=960.;
        TestEqual(TEXT("Clock 30 Hz frame runs 32 ticks"),Clock.Advance(1./30.),32);
        TestTrue(TEXT("Clock exact frame leaves zero alpha"),FMath::Abs(Clock.Alpha)<1.e-9);
        TestEqual(TEXT("Clock 60 Hz frame runs 16 ticks"),Clock.Advance(1./60.),16);
        TestEqual(TEXT("Clock 120 Hz frame runs 8 ticks"),Clock.Advance(1./120.),8);
        TestEqual(TEXT("Clock 240 Hz frame runs 4 ticks"),Clock.Advance(1./240.),4);
        TestTrue(TEXT("Clock time is tick based"),FMath::IsNearlyEqual(Clock.Time(),60./960.,1e-12));
        Clock.Reset();
        TestEqual(TEXT("Half tick leaves zero ticks"),Clock.Advance(.5*H),0);
        TestTrue(TEXT("Half tick leaves alpha 0.5"),FMath::IsNearlyEqual(Clock.Alpha,.5,1e-9));
        TestEqual(TEXT("Second half tick completes one tick"),Clock.Advance(.5*H),1);
        TestTrue(TEXT("Completed tick resets alpha"),FMath::Abs(Clock.Alpha)<1.e-9);
        Clock.Reset();
        TestEqual(TEXT("Negative frame yields no ticks"),Clock.Advance(-1.),0);
        TestEqual(TEXT("NaN frame yields no ticks"),Clock.Advance(NaN),0);
        TestEqual(TEXT("Invalid frames counted"),Clock.InvalidFrames,2);
        TestEqual(TEXT("Oversized frame is clamped to MaxFrameDt"),Clock.Advance(1.0),240);
        TestEqual(TEXT("Oversized frame counted"),Clock.ClampedFrames,1);
        // Total ticks over two simulated seconds are identical for different
        // frame cadences (30/60/120/240 Hz and an irregular pattern).
        for (int32 Pattern=0; Pattern<5; ++Pattern)
        {
            FSimClock C;
            C.TickHz=960.;
            if (Pattern==0) { for (int32 K=0; K<60; ++K) C.Advance(32./960.); }
            else if (Pattern==1) { for (int32 K=0; K<120; ++K) C.Advance(16./960.); }
            else if (Pattern==2) { for (int32 K=0; K<240; ++K) C.Advance(8./960.); }
            else if (Pattern==3) { for (int32 K=0; K<480; ++K) C.Advance(4./960.); }
            else
            {
                const int32 Chunks[]={200,3,137,11,223,7,201,5,97,3,117,15,199,7,201,5,89,9,193,113,45};
                int32 Remaining=1920,Index=0;
                while (Remaining>0)
                {
                    int32 Chunk=FMath::Min(Remaining,Chunks[Index++%UE_ARRAY_COUNT(Chunks)]);
                    C.Advance(double(Chunk)/960.);
                    Remaining-=Chunk;
                }
            }
            TestEqual(TEXT("Clock tick count matches 2 s at 960 Hz"),int32(C.Tick),1920);
            TestTrue(TEXT("Clock invalid/clamp counters stay zero"),C.InvalidFrames==0&&C.ClampedFrames==0);
            TestTrue(TEXT("Clock time equals tick count times h"),FMath::IsNearlyEqual(C.Time(),2.,1e-12));
            Print(TEXT("LOOP"),FString::Printf(TEXT("clock pattern=%d ticks=%lld time=%.6f alpha=%.6f"),
                Pattern,(long long)C.Tick,C.Time(),C.Alpha));
        }
    }

    // 2. Force/torque ledger completeness and unit/Newton-Euler sanity.
    {
        auto SolveOnce=[&](TourUltra::FVehicleState* VS,double Speed,double Pedal,double Brake,double Steer,double Dt)
        {
            TourContact::FBody Body;
            Body.X=FVector(0.,0.,.50);
            Body.V=FVector(Speed,0.,0.);
            Body.W=FVector::ZeroVector;
            Body.R=FQuat::Identity;
            Body.Moment=FVector(Mass*(1.96*1.96+.66*.66)/12.,Mass*(4.88*4.88+.66*.66)/12.,
                Mass*(4.88*4.88+1.96*1.96)/12.);
            Body.Gravity=-9.81;
            TourUltra::FBattery Pack;
            TourContact::FControls C;
            C.Pedal=Pedal; C.Brake=Brake; C.Steer=Steer;
            TourContact::FResult R;
            TourContact::Solve(Body,C,Pack,Dt,8,
                [](FVector,double& Beyond){ Beyond=-1.; return 0.; },
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                R,VS);
            return R;
        };
        const struct { const TCHAR* Name; double Speed,Pedal,Brake,Steer; } Cases[]={
            {TEXT("accel"),15.,1.,0.,0.},
            {TEXT("brake"),30.,0.,1.,0.},
            {TEXT("corner"),25.,.25,0.,3.},
            {TEXT("coast"),40.,0.,0.,0.}};
        for (const auto& Case : Cases)
        {
            TourUltra::FVehicleState VS;
            const auto R=SolveOnce(&VS,Case.Speed,Case.Pedal,Case.Brake,Case.Steer,1./120.);
            TestTrue(TEXT("Force ledger validates"),R.Ledger.Validate(1.e-5));
            TestTrue(TEXT("Ledger Applied equals Result.Force"),R.Force.Equals(R.Ledger.Applied,1.e-4));
            TestTrue(TEXT("Ledger Torque equals Result.Torque"),R.Torque.Equals(R.Ledger.Torque,1.e-4));
            TestTrue(TEXT("Gravity is recorded informational, not applied"),R.Ledger.Gravity.Z<-Mass*9.8&&
                FMath::Abs(R.Ledger.GravityN-Mass*9.81)<1.e-3);
            TestTrue(TEXT("Total = Applied + Gravity"),R.Ledger.Total.Equals(R.Ledger.Applied+R.Ledger.Gravity,1.e-4));
            double SumFx=0.,SumFy=0.,SumFz=0.;
            for (int32 I=0; I<4; ++I) { SumFx+=R.Ledger.WheelFx[I]; SumFy+=R.Ledger.WheelFy[I]; SumFz+=R.Ledger.WheelFz[I]; }
            TestTrue(TEXT("Normal force sum matches per-wheel Fz"),FMath::Abs(SumFz-R.Ledger.NormalSumN)<1.e-4);
            TestTrue(TEXT("Applied longitudinal identity holds on averaged ledger"),
                FMath::Abs(R.Ledger.AppliedDriveN-R.Ledger.BrakeN-R.Ledger.RollingN-SumFx)<.05);
            TestTrue(TEXT("Aero drag/downforce are recorded in the ledger"),
                R.Ledger.DragN>0.&&R.Ledger.DownforceN>0.);
            TestTrue(TEXT("Aligning torque is reported as a separate steering moment"),
                FMath::IsFinite(R.Ledger.AlignTorqueSumNm)&&
                (FString(Case.Name)==TEXT("corner") ? FMath::Abs(R.Ledger.AlignTorqueSumNm)>1. : true));
            Print(TEXT("LOOP"),FString::Printf(TEXT("ledger %s force=(%.1f,%.1f,%.1f) torque=(%.1f,%.1f,%.1f) "
                "normal=%.1f down=%.1f drag=%.1f tire_fx=%.1f tire_fy=%.1f"),
                Case.Name,R.Ledger.Applied.X,R.Ledger.Applied.Y,R.Ledger.Applied.Z,
                R.Ledger.Torque.X,R.Ledger.Torque.Y,R.Ledger.Torque.Z,
                R.Ledger.NormalSumN,R.Ledger.DownforceN,R.Ledger.DragN,SumFx,SumFy));
        }
        {
            // Single-substep exactness: ledger buckets equal the power output.
            TourUltra::FVehicleState VS;
            TourContact::FBody Body;
            Body.X=FVector(0.,0.,.50); Body.V=FVector(80.,0.,0.); Body.W=FVector::ZeroVector;
            Body.R=FQuat::Identity;
            Body.Moment=FVector(Mass*(1.96*1.96+.66*.66)/12.,Mass*(4.88*4.88+.66*.66)/12.,
                Mass*(4.88*4.88+1.96*1.96)/12.);
            Body.Gravity=-9.81;
            TourUltra::FBattery Pack;
            TourContact::FControls C;
            C.Pedal=.3;
            TourContact::FResult R;
            TourContact::Solve(Body,C,Pack,H,1,
                [](FVector,double& Beyond){ Beyond=-1.; return 0.; },
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                R,&VS);
            TestTrue(TEXT("Single-substep ledger validates"),R.Ledger.Validate(1.e-5));
            TestTrue(TEXT("Single-substep aero/drive identity matches power"),
                FMath::Abs(R.Ledger.DragN-R.Power.DragN)<1.e-6&&
                FMath::Abs(R.Ledger.DownforceN-R.Power.DownN)<1.e-6&&
                FMath::Abs(R.Ledger.AppliedDriveN-R.Power.AppliedDriveN)<1.e-6&&
                FMath::Abs(R.Ledger.BrakeN-R.Power.BrakeN)<1.e-6&&
                FMath::Abs(R.Ledger.RollingN-R.Power.RollingN)<1.e-6);
            Print(TEXT("LOOP"),FString::Printf(TEXT("single_substep drag=%.3f down=%.3f applied_drive=%.3f brake=%.3f rolling=%.3f"),
                R.Ledger.DragN,R.Ledger.DownforceN,R.Ledger.AppliedDriveN,R.Ledger.BrakeN,R.Ledger.RollingN));
        }
        {
            // Surface classification happens after support is known on every
            // substep (FPoint defaults + ordering); first substep is valid.
            TourUltra::FVehicleState VS;
            TourContact::FBody Body;
            Body.X=FVector(0.,0.,.50); Body.V=FVector(20.,0.,0.); Body.W=FVector::ZeroVector;
            Body.R=FQuat::Identity;
            Body.Moment=FVector(Mass*(1.96*1.96+.66*.66)/12.,Mass*(4.88*4.88+.66*.66)/12.,
                Mass*(4.88*4.88+1.96*1.96)/12.);
            Body.Gravity=-9.81;
            TourUltra::FBattery Pack;
            TourContact::FControls C;
            TourContact::FResult R;
            TourContact::FPoint DefaultPoint;
            TestTrue(TEXT("FPoint defaults are initialized"),DefaultPoint.Supported==false&&
                DefaultPoint.Travel==0.&&DefaultPoint.Beyond==0.&&DefaultPoint.Ground.IsZero());
            TourContact::SolveClassified(Body,C,Pack,H,1,
                [](FVector,double& Beyond){ Beyond=-1.; return 0.; },
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                R,&VS,[](const TourContact::FPoint&){ return int32(TourTire::ESurface::Kerb); });
            bool bAllKerb=true;
            for (int32 I=0; I<4; ++I) bAllKerb&=R.Tires[I].SurfaceKind==int32(TourTire::ESurface::Kerb);
            TestTrue(TEXT("First-substep surface classification is deterministic and supported"),bAllKerb);
            TestTrue(TEXT("Kerb rumble force is recorded in the ledger"),FMath::Abs(R.Ledger.Kerb.Z)>1.);
            Print(TEXT("LOOP"),FString::Printf(TEXT("kerb_classify surface_kind=%d/%d/%d/%d kerb_fz=%.2f"),
                R.Tires[0].SurfaceKind,R.Tires[1].SurfaceKind,R.Tires[2].SurfaceKind,R.Tires[3].SurfaceKind,
                R.Ledger.Kerb.Z));
        }
        {
            // Static equilibrium: suspension normal load supports weight exactly,
            // so applied + gravity vertical balance is zero (Chaos owns gravity).
            TourUltra::FVehicleState VS;
            const auto R=SolveOnce(&VS,0.,0.,0.,0.,1./120.);
            TestTrue(TEXT("Static vertical balance applied + gravity is zero"),
                FMath::Abs(R.Ledger.Applied.Z+R.Ledger.Gravity.Z)<.5);
            TestTrue(TEXT("Static normal load equals weight"),FMath::Abs(R.Ledger.NormalSumN-Mass*9.81)<.5);
            Print(TEXT("LOOP"),FString::Printf(TEXT("static balance appliedZ=%.3f gravityZ=%.3f residual=%.4f"),
                R.Ledger.Applied.Z,R.Ledger.Gravity.Z,R.Ledger.Applied.Z+R.Ledger.Gravity.Z));
        }
    }

    // 3. Fixed-tick replay: bit-identical state/digests across 30/60/120/240 Hz,
    // uncapped (960 Hz) and irregular frame cadence; tick sensitivity; legacy
    // outer-frame integration remains cadence dependent.
    {
        TArray<FInputScheduleEntry> Schedule;
        Schedule.Add({0.,1.,0.,0.,1.});
        Schedule.Add({.75,.8,0.,1.5,1.});
        Schedule.Add({1.25,0.,.8,0.,1.});
        Schedule.Add({1.5,0.,.8,1.0,1.});
        TArray<TArray<double>> Patterns;
        const int32 Sequential[]={32,16,8,4,2,1};
        for (int32 Chunk : Sequential)
        {
            TArray<double> Frames;
            const int32 Count=1920/Chunk;
            for (int32 K=0; K<Count; ++K) Frames.Add(double(Chunk)/960.);
            Patterns.Add(Frames);
        }
        {
            TArray<double> Jitter;
            const int32 Chunks[]={200,3,137,11,223,7,201,5,97,3,117,15,199,7,201,5,89,9,193,113,45};
            int32 Remaining=1920,Index=0;
            while (Remaining>0)
            {
                const int32 Chunk=FMath::Min(Remaining,Chunks[Index++%UE_ARRAY_COUNT(Chunks)]);
                Jitter.Add(double(Chunk)/960.);
                Remaining-=Chunk;
            }
            Patterns.Add(Jitter);
        }
        FFixedTickOptions Options;
        FFixedTickResult Ref;
        for (int32 P=0; P<Patterns.Num(); ++P)
        {
            const auto R=RunFixedTickReplay(Patterns[P],Schedule,Options);
            TestEqual(TEXT("Fixed replay runs 1920 ticks"),int32(R.Ticks),1920);
            TestTrue(TEXT("Fixed replay time is 2 s"),FMath::IsNearlyEqual(R.Time,2.,1e-12));
            TestTrue(TEXT("Fixed replay records one force row per tick"),R.AppliedForces.Num()==1920);
            TestTrue(TEXT("Fixed replay force rows finite"),R.AppliedForces[0].X==R.AppliedForces[0].X);
            if (P==0) Ref=R;
            else
            {
                TestEqual(TEXT("Replay digest is bit-identical across cadences"),R.Digest,Ref.Digest);
                TestEqual(TEXT("Replay force digest is bit-identical across cadences"),R.ForceDigest,Ref.ForceDigest);
                TestTrue(TEXT("Final state is bit-identical across cadences"),
                    R.Position.Equals(Ref.Position,0.)&&R.Velocity.Equals(Ref.Velocity,0.));
            }
            Print(TEXT("LOOP"),FString::Printf(TEXT("replay pattern=%d frames=%d ticks=%lld digest=%llu force_digest=%llu x=%.6f vx=%.6f"),
                P,R.OuterFrames,(long long)R.Ticks,(unsigned long long)R.Digest,
                (unsigned long long)R.ForceDigest,R.Position.X,R.Velocity.X));
        }
        {
            auto Changed=Schedule;
            Changed[1].Steer=1.6;
            const auto R=RunFixedTickReplay(Patterns[0],Changed,Options);
            TestTrue(TEXT("Replay digest detects a one-entry input change"),R.Digest!=Ref.Digest);
            TestTrue(TEXT("Force digest detects a one-entry input change"),R.ForceDigest!=Ref.ForceDigest);
        }
        {
            // Legacy outer-frame integration is still deterministic on repeat
            // but depends on the outer rate (the gap the fixed-tick loop closes).
            TArray<FReplayFrame> F30,F240;
            for (int32 K=0; K<60; ++K)
            {
                FReplayFrame F; F.Dt=1./30.;
                const double T=K*F.Dt;
                F.Pedal=T<1.6?1.:0.; F.Brake=T>=1.6?.8:0.; F.Steer=(T>=.3&&T<1.1)?1.5:0.;
                F30.Add(F);
            }
            for (int32 K=0; K<480; ++K)
            {
                FReplayFrame F; F.Dt=1./240.;
                const double T=K*F.Dt;
                F.Pedal=T<1.6?1.:0.; F.Brake=T>=1.6?.8:0.; F.Steer=(T>=.3&&T<1.1)?1.5:0.;
                F240.Add(F);
            }
            FReplayOptions Legacy;
            Legacy.bSubstepIntegration=false;
            const auto L30=RunReplay(F30,Legacy);
            const auto L240=RunReplay(F240,Legacy);
            TestTrue(TEXT("Legacy replay repeat is deterministic"),
                RunReplay(F30,Legacy).Digest==L30.Digest);
            Print(TEXT("LOOP"),FString::Printf(TEXT("legacy_outer hz=30 x=%.4f vx=%.4f digest=%llu"),
                L30.Position.X,L30.Velocity.X,(unsigned long long)L30.Digest));
            Print(TEXT("LOOP"),FString::Printf(TEXT("legacy_outer hz=240 x=%.4f vx=%.4f digest=%llu"),
                L240.Position.X,L240.Velocity.X,(unsigned long long)L240.Digest));
            TestTrue(TEXT("Legacy outer-frame replays differ across rates"),
                L30.Digest!=L240.Digest);
        }
    }

    // 4. Newton-Euler consistency on the fixed-tick loop: m*(v1-v0)/h equals
    // the summed applied force + gravity row by row.
    {
        TArray<double> Frames;
        for (int32 K=0; K<30; ++K) Frames.Add(4./960.);
        TArray<FInputScheduleEntry> Schedule;
        Schedule.Add({0.,1.,0.,0.,1.});
        const auto Replay=RunFixedTickReplay(Frames,Schedule);
        TestEqual(TEXT("Newton-Euler run ticks"),int32(Replay.Ticks),120);
        double MaxErr=0.;
        for (int32 K=0; K<Replay.Ticks; ++K)
        {
            const FVector Prev=(K==0)?FVector::ZeroVector:Replay.ForceVelocities[K-1];
            const FVector Accel=(Replay.ForceVelocities[K]-Prev)/H;
            const FVector Expected=(Replay.AppliedForces[K]+FVector(0.,0.,Mass*-9.81))/Mass;
            MaxErr=FMath::Max(MaxErr,(Accel-Expected).Size());
        }
        TestTrue(TEXT("Newton-Euler linear momentum residual is zero"),MaxErr<1.e-6);
        Print(TEXT("LOOP"),FString::Printf(TEXT("newton_euler ticks=%d max_accel_residual_mps2=%.3e"),int32(Replay.Ticks),MaxErr));

        // Coasting energy sanity: drag/rolling remove energy, never add it.
        TourContact::FBody Body;
        Body.X=FVector(0.,0.,.5); Body.V=FVector(40.,0.,0.); Body.W=FVector::ZeroVector;
        Body.R=FQuat::Identity;
        Body.Moment=FVector(Mass*(1.96*1.96+.66*.66)/12.,Mass*(4.88*4.88+.66*.66)/12.,
            Mass*(4.88*4.88+1.96*1.96)/12.);
        Body.Gravity=-9.81;
        TourUltra::FBattery Pack;
        TourUltra::FVehicleState VS;
        const double E0=.5*Mass*Body.V.SizeSquared();
        for (int32 K=0; K<960; ++K)
        {
            TourContact::FControls C;
            TourContact::FResult StepResult;
            TourContact::Solve(Body,C,Pack,H,1,
                [](FVector,double& Beyond){ Beyond=-1.; return 0.; },
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                StepResult,&VS);
            Body.Advance(StepResult.Force,StepResult.Torque,H);
        }
        const double E1=.5*Mass*Body.V.SizeSquared();
        TestTrue(TEXT("Coasting energy does not increase"),E1<E0&&E1>0.5*E0);
        Print(TEXT("LOOP"),FString::Printf(TEXT("coast_energy E0=%.1fJ E1=%.1fJ ratio=%.4f v=%.3f"),
            E0,E1,E1/E0,Body.V.X));
    }

    // 5. Integrator comparison on a representative suspension mode
    // (k=51 kN/m scaled by MassScale, corner mass 608.75 kg -> omega 12.52)
    // and an unsprung wheel-hop mode (omega ~74.5 rad/s).
    {
        const double Omega=13.0,Zeta=.35;
        // Fine RK4 reference at 1/7680 s.
        double XRef=1.,VRef=0.;
        for (int32 K=0; K<2*7680; ++K) IntegrateOscillator(EIntegrator::RK4,XRef,VRef,Omega,Zeta,0.,1./7680.);
        const struct { EIntegrator I; const TCHAR* Name; } Methods[]={
            {EIntegrator::ExplicitEuler,TEXT("explicit_euler")},
            {EIntegrator::SemiImplicitEuler,TEXT("semi_implicit_euler")},
            {EIntegrator::VelocityVerlet,TEXT("velocity_verlet")},
            {EIntegrator::RK4,TEXT("rk4")}};
        for (const auto& M : Methods)
        {
            double X=1.,V=0.;
            for (int32 K=0; K<2*960; ++K) IntegrateOscillator(M.I,X,V,Omega,Zeta,0.,H);
            const double Err=FMath::Sqrt((X-XRef)*(X-XRef)+(V-VRef)*(V-VRef));
            TestTrue(TEXT("All integrators finite at 1/960 s"),FMath::IsFinite(X)&&FMath::IsFinite(V));
            TestTrue(TEXT("Integrator error at 1/960 s stays small"),Err<5.e-3);
            Print(TEXT("LOOP"),FString::Printf(TEXT("integrator %s h=960Hz x=%.8f v=%.8f ref_err=%.3e"),
                M.Name,X,V,Err));
        }
        // Undamped energy drift at 1/960 s over 2 s.
        for (const auto& M : Methods)
        {
            double X=1.,V=0.;
            for (int32 K=0; K<2*960; ++K) IntegrateOscillator(M.I,X,V,Omega,0.,0.,H);
            const double Ratio=OscillatorEnergy(X,V,Omega)/OscillatorEnergy(1.,0.,Omega);
            Print(TEXT("LOOP"),FString::Printf(TEXT("energy %s h=960Hz ratio_2s=%.9f"),M.Name,Ratio));
        }
        // Stability margin at production frequency and unsprung wheel-hop mode.
        const double UnsprungOmega=74.5;
        TestTrue(TEXT("Wheel-hop mode is well inside the explicit stability limit"),
            UnsprungOmega*H<.1&&2./UnsprungOmega>4.*H);
        double X=1.,V=0.;
        for (int32 K=0; K<960; ++K) IntegrateOscillator(EIntegrator::SemiImplicitEuler,X,V,UnsprungOmega,.15,0.,H);
        TestTrue(TEXT("Wheel-hop mode stable at 1/960 s"),FMath::IsFinite(X)&&FMath::IsFinite(V)&&X<1.01);
        Print(TEXT("LOOP"),FString::Printf(TEXT("stability suspension_omega_h=%.5f wheelhop_omega_h=%.5f wheelhop_x_after_1s=%.5f"),
            Omega*H,UnsprungOmega*H,X));
    }

    // 6. Inner-rate convergence on the real production force model.
    {
        double RefBrake=0.,RefLaunch=0.;
        for (int32 InnerHz : {240,480,960,1920})
        {
            FStepPolicy P;
            P.MaxSubstep=1./double(InnerHz);
            const double Start=FPlatformTime::Seconds();
            const auto Brake=RunBrakeBenchmark(100.,120.,P);
            const auto Launch=RunLaunchBenchmark(120.,P);
            const double Ms=(FPlatformTime::Seconds()-Start)*1000.;
            TestTrue(TEXT("Inner-rate brake benchmark valid"),Brake.bValid&&Brake.StopDistance>29.&&Brake.StopDistance<37.);
            TestTrue(TEXT("Inner-rate launch benchmark valid"),Launch.bValid&&Launch.To100>2.1&&Launch.To100<2.8);
            if (InnerHz==960) { RefBrake=Brake.StopDistance; RefLaunch=Launch.To100; }
            Print(TEXT("LOOP"),FString::Printf(TEXT("inner_rate hz=%d brake100_m=%.4f launch_to100_s=%.5f cpu_ms=%.1f"),
                InnerHz,Brake.StopDistance,Launch.To100,Ms));
            if (InnerHz==1920)
            {
                TestTrue(TEXT("1920 Hz converges to 960 Hz within 2 %"),
                    FMath::Abs(Brake.StopDistance-RefBrake)/FMath::Max(1.,RefBrake)<.02&&
                    FMath::Abs(Launch.To100-RefLaunch)/FMath::Max(1.,RefLaunch)<.02);
            }
        }
        // Full straight envelope at 480/960/1920 Hz inner rates.
        for (int32 InnerHz : {480,960,1920})
        {
            FStepPolicy P;
            P.MaxSubstep=1./double(InnerHz);
            const double Start=FPlatformTime::Seconds();
            const auto S=RunStraightBenchmark(120.,90.,P);
            const double Ms=(FPlatformTime::Seconds()-Start)*1000.;
            TestTrue(TEXT("Inner-rate straight benchmark valid"),S.bValid);
            TestTrue(TEXT("Inner-rate envelope inside bands"),S.To100>2.2&&S.To100<2.6&&
                S.Time400>9.0&&S.Time400<9.5&&S.PeakKph>355.&&S.PeakKph<368.&&
                S.Brake100>31.5&&S.Brake100<33.&&S.Brake200>123.&&S.Brake200<127.);
            Print(TEXT("LOOP"),FString::Printf(TEXT("inner_rate_straight hz=%d to100=%.5f time400=%.5f trap=%.3f peak=%.3f brake100=%.4f brake200=%.4f cpu_ms=%.1f"),
                InnerHz,S.To100,S.Time400,S.TrapKph,S.PeakKph,S.Brake100,S.Brake200,Ms));
        }
    }

    // 7. High-speed kerb/strip crossing stability at 300 and 361 km/h.
    {
        for (double SpeedMps : {300./3.6,361.8/3.6})
        {
            TourContact::FBody Body;
            Body.X=FVector(0.,0.,.50); Body.V=FVector(SpeedMps,0.,0.);
            Body.W=FVector::ZeroVector; Body.R=FQuat::Identity;
            Body.Moment=FVector(Mass*(1.96*1.96+.66*.66)/12.,Mass*(4.88*4.88+.66*.66)/12.,
                Mass*(4.88*4.88+1.96*1.96)/12.);
            Body.Gravity=-9.81;
            TourUltra::FBattery Pack;
            TourUltra::FVehicleState VS;
            double MaxTravel=0.,MaxLoad=0.,PeakVz=0.;
            bool bFinite=true;
            for (int32 K=0; K<FMath::RoundToInt32(0.6*960.); ++K)
            {
                TourContact::FControls C;
                C.Pedal=.2;
                TourContact::FResult R;
                TourContact::Solve(Body,C,Pack,H,1,
                    [](FVector P,double& Beyond)
                    {
                        Beyond=-1.;
                        const double X=P.X-10.;
                        if (X>=0.&&X<1.03)
                            return .022*(1.-FMath::Cos(2.*UE_DOUBLE_PI*(X-0.)/1.03));
                        return 0.;
                    },
                    [&](int32,double,const TourContact::FBody&,const TourContact::FPoint* Points,const TourContact::FResult& Step)
                    {
                        for (int32 I=0; I<4; ++I)
                        {
                            MaxTravel=FMath::Max(MaxTravel,FMath::Abs(Points[I].Travel));
                            MaxLoad=FMath::Max(MaxLoad,Step.Tires[I].LoadN);
                        }
                    },R,&VS);
                Body.Advance(R.Force,R.Torque,H);
                PeakVz=FMath::Max(PeakVz,FMath::Abs(Body.V.Z));
                if (!FMath::IsFinite(Body.X.X)||!FMath::IsFinite(Body.X.Z)||!FMath::IsFinite(Body.V.Z)) bFinite=false;
            }
            TestTrue(TEXT("Kerb crossing at speed stays finite"),bFinite);
            TestTrue(TEXT("Kerb crossing travel within limit"),MaxTravel<=.1201);
            TestTrue(TEXT("Kerb crossing load bounded"),MaxLoad>0.&&MaxLoad<14000.*TourContact::Ratio+1.);
            Print(TEXT("LOOP"),FString::Printf(TEXT("kerb_stability kph=%.1f max_travel_m=%.4f max_load_N=%.1f peak_vz=%.3f final_vz=%.4f finite=%d"),
                SpeedMps*3.6,MaxTravel,MaxLoad,PeakVz,Body.V.Z,int32(bFinite)));
        }
    }
    return true;
}
#endif
