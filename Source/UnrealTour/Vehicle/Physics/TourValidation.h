#pragma once
#include "CoreMinimal.h"
#include "TourPhysicsCore.h"

// Stage 10 validation, calibration and performance suite. Runs the pure-physics
// reference scenarios inside declared bands, checks the calibrated envelope,
// measures frame-rate robustness across 30-240 Hz and budgets per-step CPU
// cost. Deterministic and world-independent; emits machine-readable report
// data for Tools/PhysicsBench.py and automation tests.
namespace TourValidation
{
    struct FBand
    {
        FString Name;
        double Min=0., Max=0.;
        FString Unit;
    };
    struct FScenarioResult
    {
        FString Name;
        double Value=0.;
        double Min=0., Max=0.;
        FString Unit;
        bool bPass=false;
    };
    struct FPerfSample
    {
        double TireEvalUs=0., BrakeStepUs=0., SolverAvgUs=0., SolverP99Us=0.;
        int32 TireBudgetUs=50, BrakeBudgetUs=50, SolverAvgBudgetUs=200, SolverP99BudgetUs=750;
        bool bPass=false;
    };
    struct FCalibrationDelta
    {
        FString Metric;
        double Measured=0., Baseline=0., Delta=0., Tolerance=0.;
        bool bPass=false;
    };
    struct FReport
    {
        double Hz=120.;
        TArray<FScenarioResult> Scenarios;
        TArray<FCalibrationDelta> Calibration;
        TArray<double> RateSpreadPct; // launch, brake100, corner
        FPerfSample Perf;
        uint64 Digest=0;
        int32 Passed=0, Failed=0;
        bool bAllPass=false;
        FString ToJson() const;
    };

    TArray<FBand> DefaultBands();
    FPerfSample MeasurePerformance(int32 Iterations=1500);
    bool RunRateRobustness(double& OutLaunchSpreadPct,double& OutBrakeSpreadPct,double& OutCornerSpreadPct);
    FReport RunSuite(double Hz=120.,const TourPhysics::FStepPolicy& Policy=TourPhysics::FStepPolicy());
    TArray<FCalibrationDelta> CheckCalibration(const TArray<FScenarioResult>& Scenarios);
}
