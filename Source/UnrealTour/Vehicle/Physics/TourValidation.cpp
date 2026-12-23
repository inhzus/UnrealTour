#include "TourValidation.h"
#include "TourTire.h"
#include "TourBrakes.h"
#include "TourAero.h"
#include "TourContact.h"

namespace TourValidation
{
namespace
{
const FScenarioResult* Find(const TArray<FScenarioResult>& Rows,const TCHAR* Name)
{
    for (const auto& R : Rows) if (R.Name==Name) return &R;
    return nullptr;
}
}

TArray<FBand> DefaultBands()
{
    return {
        {TEXT("to100_s"),2.2,2.6,TEXT("s")},
        {TEXT("time400_s"),9.0,9.5,TEXT("s")},
        {TEXT("trap400_kph"),245.,260.,TEXT("km/h")},
        {TEXT("peak_kph"),355.,368.,TEXT("km/h")},
        {TEXT("brake100_m"),31.5,33.0,TEXT("m")},
        {TEXT("brake200_m"),123.,127.,TEXT("m")},
        {TEXT("corner_ay_g"),.75,1.05,TEXT("g")},
        {TEXT("slalom_peak_ay_g"),.05,1.5,TEXT("g")},
        {TEXT("step_steer_yaw_dps"),5.,20.,TEXT("deg/s")},
        {TEXT("step_steer_overshoot_pct"),0.,10.,TEXT("%")},
        {TEXT("max_travel_m"),0.,.1205,TEXT("m")},
        {TEXT("min_brake_load_N"),0.,1.e9,TEXT("N")},
        {TEXT("aero_drag_300_kph_N"),3062.,3063.,TEXT("N")},
        {TEXT("dry_grip_6000N_N"),7315.,7325.,TEXT("N")}
    };
}

FPerfSample MeasurePerformance(int32 Iterations)
{
    FPerfSample P;
    const int32 N=FMath::Clamp(Iterations,16,20000);
    // Tire stateful evaluation.
    {
        TourTire::FParams TP;
        TourTire::FTireState TS;
        TourTire::InitState(TS,TP);
        TourTire::FInputs In;
        In.LoadN=4000.;
        In.ForwardSpeed=30.;
        In.SlipAngle=.08;
        In.SlipRatio=.05;
        In.Surface=TourTire::ESurface::DryAsphalt;
        const double Start=FPlatformTime::Seconds();
        double Sink=0.;
        for (int32 K=0; K<N; ++K)
        {
            In.SlipAngle=.06+.001*(K%5);
            const auto O=TourTire::EvaluateStateful(TS,In,TP,TourTire::ECombinedMode::LateralPriority,1./960.);
            Sink+=O.Fx;
        }
        P.TireEvalUs=(FPlatformTime::Seconds()-Start)*1.e6/FMath::Max(1,N);
        if (!FMath::IsFinite(Sink)) P.TireEvalUs=1.e9;
    }
    // Brake stack step (four wheels).
    {
        TourBrakes::FBrakeSpec Spec;
        TourBrakes::FBrakeState State;
        TourBrakes::ResetState(State,Spec);
        TourBrakes::FBrakeInput In;
        In.Pedal=.7;
        In.SpeedMps=30.;
        for (int32 I=0; I<4; ++I)
        {
            In.WheelSlipRatio[I]=-.05;
            In.TireLongitudinalCapacityN[I]=6000.;
        }
        const double Start=FPlatformTime::Seconds();
        double Sink=0.;
        for (int32 K=0; K<N; ++K)
        {
            const auto O=TourBrakes::Step(State,Spec,In,1./960.);
            Sink+=O.TotalTorqueNm;
        }
        P.BrakeStepUs=(FPlatformTime::Seconds()-Start)*1.e6/FMath::Max(1,N);
        if (!FMath::IsFinite(Sink)) P.BrakeStepUs=1.e9;
    }
    // Production contact solve per 120 Hz outer step (8 substeps).
    {
        TourContact::FBody Body;
        Body.X=FVector(0.,0.,.5);
        Body.V=FVector(30.,0.,0.);
        Body.W=FVector::ZeroVector;
        Body.R=FQuat::Identity;
        Body.Moment=FVector(2000.,5000.,5500.);
        Body.Gravity=-9.81;
        TourUltra::FBattery Pack;
        TourContact::FControls C;
        C.Pedal=.5;
        TArray<double> Times;
        Times.Reserve(N);
        double Sink=0.;
        for (int32 K=0; K<N; ++K)
        {
            TourContact::FResult R;
            const double Start=FPlatformTime::Seconds();
            TourContact::Solve(Body,C,Pack,1./120.,8,
                [](FVector,double& Beyond){ Beyond=-1.; return 0.; },
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                R);
            Times.Add((FPlatformTime::Seconds()-Start)*1.e6);
            Sink+=R.Force.X;
            Body.Advance(R.Force,R.Torque,1./120.);
        }
        double Sum=0.;
        for (double T : Times) Sum+=T;
        P.SolverAvgUs=Sum/FMath::Max(1,Times.Num());
        Times.Sort();
        const int32 P99=FMath::Clamp(FMath::CeilToInt32(.99*Times.Num())-1,0,Times.Num()-1);
        P.SolverP99Us=Times.IsEmpty() ? 1.e9 : Times[P99];
        if (!FMath::IsFinite(Sink)) { P.SolverAvgUs=1.e9; P.SolverP99Us=1.e9; }
    }
    P.bPass=P.TireEvalUs<=P.TireBudgetUs&&P.BrakeStepUs<=P.BrakeBudgetUs&&
        P.SolverAvgUs<=P.SolverAvgBudgetUs&&P.SolverP99Us<=P.SolverP99BudgetUs;
    return P;
}

bool RunRateRobustness(double& OutLaunchSpreadPct,double& OutBrakeSpreadPct,double& OutCornerSpreadPct)
{
    const double Rates[3]={30.,120.,240.};
    double MinL=1.e9,MaxL=0.,MinB=1.e9,MaxB=0.,MinC=1.e9,MaxC=0.;
    for (double Hz : Rates)
    {
        const auto L=TourPhysics::RunLaunchBenchmark(Hz);
        const auto B=TourPhysics::RunBrakeBenchmark(100.,Hz);
        const auto C=TourPhysics::RunCornerBenchmark(25.,3.,Hz);
        if (!L.bValid||!B.bValid||!C.bValid) return false;
        MinL=FMath::Min(MinL,L.To100); MaxL=FMath::Max(MaxL,L.To100);
        MinB=FMath::Min(MinB,B.StopDistance); MaxB=FMath::Max(MaxB,B.StopDistance);
        MinC=FMath::Min(MinC,FMath::Abs(C.CornerAyG)); MaxC=FMath::Max(MaxC,FMath::Abs(C.CornerAyG));
    }
    OutLaunchSpreadPct=100.*(MaxL-MinL)/FMath::Max(1.e-9,MinL);
    OutBrakeSpreadPct=100.*(MaxB-MinB)/FMath::Max(1.e-9,MinB);
    OutCornerSpreadPct=100.*(MaxC-MinC)/FMath::Max(1.e-9,MinC);
    return OutLaunchSpreadPct<3.&&OutBrakeSpreadPct<3.&&OutCornerSpreadPct<3.;
}

FReport RunSuite(double Hz,const TourPhysics::FStepPolicy& Policy)
{
    FReport R;
    R.Hz=Hz;
    const auto Straight=TourPhysics::RunStraightBenchmark(Hz,90.,Policy);
    const auto Launch=TourPhysics::RunLaunchBenchmark(Hz,Policy);
    const auto B100=TourPhysics::RunBrakeBenchmark(100.,Hz,Policy);
    const auto B200=TourPhysics::RunBrakeBenchmark(200.,Hz,Policy);
    const auto Corner=TourPhysics::RunCornerBenchmark(25.,3.,Hz,Policy);
    const auto Slalom=TourPhysics::RunSlalomBenchmark(Hz,Policy);
    const auto Step=TourPhysics::RunStepSteerBenchmark(Hz,Policy);
    auto Add=[&](const TCHAR* Name,double Value,const TCHAR* Unit)
    {
        R.Scenarios.Add({FString(Name),Value,0.,0.,FString(Unit),false});
    };
    Add(TEXT("to100_s"),Launch.To100,TEXT("s"));
    Add(TEXT("time400_s"),Straight.Time400,TEXT("s"));
    Add(TEXT("trap400_kph"),Straight.TrapKph,TEXT("km/h"));
    Add(TEXT("peak_kph"),Straight.PeakKph,TEXT("km/h"));
    Add(TEXT("brake100_m"),B100.StopDistance,TEXT("m"));
    Add(TEXT("brake200_m"),B200.StopDistance,TEXT("m"));
    Add(TEXT("corner_ay_g"),Corner.CornerAyG,TEXT("g"));
    Add(TEXT("slalom_peak_ay_g"),Slalom.PeakAyG,TEXT("g"));
    Add(TEXT("step_steer_yaw_dps"),Step.FinalYawDps,TEXT("deg/s"));
    Add(TEXT("step_steer_overshoot_pct"),Step.OvershootPct,TEXT("%"));
    Add(TEXT("max_travel_m"),FMath::Max(Straight.MaxTravel,Launch.MaxTravel),TEXT("m"));
    Add(TEXT("min_brake_load_N"),B100.MinLoad,TEXT("N"));
    Add(TEXT("aero_drag_300_kph_N"),TourAero::DragAtSpeed(300./3.6,TourAero::FAeroMap::Production()),TEXT("N"));
    Add(TEXT("dry_grip_6000N_N"),TourTire::GripAtLoad(6000.,TourTire::ESurface::DryAsphalt,0.,TourTire::FParams{}),TEXT("N"));
    const TArray<FBand> Bands=DefaultBands();
    for (auto& Row : R.Scenarios)
    {
        for (const auto& B : Bands)
        {
            if (Row.Name==B.Name)
            {
                Row.Min=B.Min;
                Row.Max=B.Max;
                Row.bPass=FMath::IsFinite(Row.Value)&&Row.Value>=B.Min-1e-9&&Row.Value<=B.Max+1e-9;
                break;
            }
        }
        if (Row.bPass) ++R.Passed; else ++R.Failed;
    }
    R.Calibration=CheckCalibration(R.Scenarios);
    for (const auto& C : R.Calibration)
        if (!C.bPass) { ++R.Failed; }
    R.bAllPass=R.Failed==0&&R.Scenarios.Num()==Bands.Num();
    double L=0.,B=0.,C=0.;
    R.bAllPass=RunRateRobustness(L,B,C)&&R.bAllPass;
    R.RateSpreadPct={L,B,C};
    R.Perf=MeasurePerformance(600);
    R.bAllPass=R.Perf.bPass&&R.bAllPass;
    TArray<double> Values;
    Values.Reserve(R.Scenarios.Num()+6);
    for (const auto& Row : R.Scenarios) Values.Add(FMath::RoundToDouble(Row.Value*1.e6)*1.e-6);
    for (int32 I=0; I<R.RateSpreadPct.Num(); ++I) Values.Add(R.RateSpreadPct[I]);
    R.Digest=TourPhysics::HashDoubles(Values.GetData(),Values.Num());
    return R;
}

TArray<FCalibrationDelta> CheckCalibration(const TArray<FScenarioResult>& Scenarios)
{
    TArray<FCalibrationDelta> Out;
    // Calibrated baseline from Docs/PhysicsBaseline.json with plan tolerances.
    const struct { const TCHAR* Name; double Baseline; double Tolerance; } Base[]={
        {TEXT("to100_s"),2.38834,.02},
        {TEXT("time400_s"),9.245327,.01},
        {TEXT("trap400_kph"),253.046194,.5},
        {TEXT("peak_kph"),361.773072,.5},
        {TEXT("brake100_m"),32.167634,.15},
        {TEXT("brake200_m"),125.08186,.5}
    };
    for (const auto& B : Base)
    {
        FCalibrationDelta D;
        D.Metric=B.Name;
        D.Baseline=B.Baseline;
        D.Tolerance=B.Tolerance;
        if (const auto* Row=Find(Scenarios,B.Name))
        {
            D.Measured=Row->Value;
            D.Delta=Row->Value-B.Baseline;
            D.bPass=FMath::IsFinite(D.Delta)&&FMath::Abs(D.Delta)<=B.Tolerance;
        }
        Out.Add(D);
    }
    return Out;
}

FString FReport::ToJson() const
{
    FString J=TEXT("{\n");
    J+=FString::Printf(TEXT("  \"hz\": %.3f,\n  \"allPass\": %s,\n  \"passed\": %d,\n  \"failed\": %d,\n  \"digest\": \"%llu\",\n"),
        Hz,bAllPass?TEXT("true"):TEXT("false"),Passed,Failed,(unsigned long long)Digest);
    J+=TEXT("  \"scenarios\": [\n");
    for (int32 I=0; I<Scenarios.Num(); ++I)
    {
        const auto& S=Scenarios[I];
        J+=FString::Printf(TEXT("    {\"name\": \"%s\", \"value\": %.6f, \"min\": %.6f, \"max\": %.6f, \"unit\": \"%s\", \"pass\": %s}%s\n"),
            *S.Name,S.Value,S.Min,S.Max,*S.Unit,S.bPass?TEXT("true"):TEXT("false"),
            I+1<Scenarios.Num()?TEXT(","):TEXT(""));
    }
    J+=TEXT("  ],\n  \"calibration\": [\n");
    for (int32 I=0; I<Calibration.Num(); ++I)
    {
        const auto& C=Calibration[I];
        J+=FString::Printf(TEXT("    {\"metric\": \"%s\", \"measured\": %.6f, \"baseline\": %.6f, \"delta\": %.6f, \"tolerance\": %.6f, \"pass\": %s}%s\n"),
            *C.Metric,C.Measured,C.Baseline,C.Delta,C.Tolerance,C.bPass?TEXT("true"):TEXT("false"),
            I+1<Calibration.Num()?TEXT(","):TEXT(""));
    }
    J+=TEXT("  ],\n");
    J+=FString::Printf(TEXT("  \"rateSpreadPct\": [%.5f, %.5f, %.5f],\n"),
        RateSpreadPct.Num()>0?RateSpreadPct[0]:0.,RateSpreadPct.Num()>1?RateSpreadPct[1]:0.,RateSpreadPct.Num()>2?RateSpreadPct[2]:0.);
    J+=FString::Printf(TEXT("  \"performance\": {\"tireEvalUs\": %.4f, \"brakeStepUs\": %.4f, \"solverAvgUs\": %.4f, \"solverP99Us\": %.4f, \"pass\": %s}\n}\n"),
        Perf.TireEvalUs,Perf.BrakeStepUs,Perf.SolverAvgUs,Perf.SolverP99Us,Perf.bPass?TEXT("true"):TEXT("false"));
    return J;
}
}
