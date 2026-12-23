#include "TourValidation.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Stage 10 acceptance: scenario suite bands, calibrated-envelope preservation,
// 30-240 Hz rate robustness, CPU step-cost budgets, report JSON and
// deterministic repeatability.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourValidationTest,"UnrealTour.Drive.Validation",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourValidationTest::RunTest(const FString&)
{
    using namespace TourValidation;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR VALIDATION %s"),*Text); };
    const FReport R=RunSuite(120.);
    for (const auto& S : R.Scenarios)
    {
        Print(FString::Printf(TEXT("scenario %s=%.5f [%.5f..%.5f] pass=%d"),
            *S.Name,S.Value,S.Min,S.Max,int32(S.bPass)));
    }
    for (const auto& C : R.Calibration)
    {
        Print(FString::Printf(TEXT("calibration %s measured=%.6f baseline=%.6f delta=%+.6f tol=%.6f pass=%d"),
            *C.Metric,C.Measured,C.Baseline,C.Delta,C.Tolerance,int32(C.bPass)));
    }
    Print(FString::Printf(TEXT("rates launch=%.4f%% brake=%.4f%% corner=%.4f%%"),
        R.RateSpreadPct[0],R.RateSpreadPct[1],R.RateSpreadPct[2]));
    Print(FString::Printf(TEXT("perf tire_us=%.4f brake_us=%.4f solver_avg_us=%.4f solver_p99_us=%.4f pass=%d"),
        R.Perf.TireEvalUs,R.Perf.BrakeStepUs,R.Perf.SolverAvgUs,R.Perf.SolverP99Us,int32(R.Perf.bPass)));
    TestTrue(TEXT("Scenario suite covers every declared band"),R.Scenarios.Num()==DefaultBands().Num());
    for (const auto& S : R.Scenarios)
        TestTrue(*FString::Printf(TEXT("Scenario %s is inside its band"),*S.Name),S.bPass);
    for (const auto& C : R.Calibration)
        TestTrue(*FString::Printf(TEXT("Calibration %s stays within tolerance"),*C.Metric),C.bPass);
    TestTrue(TEXT("All validation gates pass"),R.bAllPass&&R.Failed==0&&R.Passed==R.Scenarios.Num());
    TestTrue(TEXT("Rate robustness stays under 3 percent"),
        R.RateSpreadPct[0]<3.&&R.RateSpreadPct[1]<3.&&R.RateSpreadPct[2]<3.);
    TestTrue(TEXT("CPU step budgets pass"),R.Perf.bPass);
    const FString Json=R.ToJson();
    TestTrue(TEXT("Report JSON is populated and valid"),
        Json.Contains(TEXT("\"allPass\": true"))&&Json.Contains(TEXT("\"brake100_m\""))&&
        Json.Contains(TEXT("\"performance\""))&&Json.Contains(TEXT("\"digest\"")));
    // Deterministic repeatability of the full report.
    const FReport R2=RunSuite(120.);
    TestTrue(TEXT("Validation suite is deterministic"),R.Digest==R2.Digest&&R.bAllPass==R2.bAllPass);
    TestTrue(TEXT("Digest is non-zero"),R.Digest!=0);
    return true;
}
#endif
