#include "TourPhysicsCore.h"
#include "TourAero.h"
#include "TourContact.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// ============================================================================
// UnrealTour.Drive.DrivetrainStraightCalibration
// Migrated directly onto production TourPhysics::RunStraightBenchmark,
// TourContact::Solve, TourUltra::Step, and TourAero::Evaluate (removing the
// dead offline TourDrivetrainAeroRig wrapper).
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDrivetrainCalibrationTest, "UnrealTour.Drive.DrivetrainStraightCalibration",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDrivetrainCalibrationTest::RunTest(const FString&)
{
    const auto Print = [](const TCHAR* Group, const FString& Text)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR RIG %s %s"), Group, *Text);
    };

    const double BaseTo100 = 2.38834, BaseTo200 = 5.83877;
    const double BaseTime400 = 9.245327, BaseTrap = 253.046194, BasePeak = 361.773072;
    const double BaseBrake100 = 32.167634, BaseBrake200 = 125.08186;

    // ---- 1. Production calibrated straight run across 30/60/120/240 Hz -----
    const int32 Rates[4] = { 30, 60, 120, 240 };
    TourPhysics::FBenchmarkMetrics AtRate[4];
    for (int32 R = 0; R < 4; ++R)
    {
        AtRate[R] = TourPhysics::RunStraightBenchmark(double(Rates[R]), 90., TourPhysics::FStepPolicy());
        const auto& M = AtRate[R];
        Print(TEXT("straight"), FString::Printf(
            TEXT("hz=%d to100=%.4f to200=%.4f t400=%.4f trap_kph=%.3f peak_kph=%.3f brake100=%.3f brake200=%.3f max_travel=%.4f"),
            Rates[R], M.To100, M.To200, M.Time400, M.TrapKph, M.PeakKph, M.Brake100, M.Brake200, M.MaxTravel));
        TestTrue(TEXT("Straight run is valid and finite"), M.bValid && FMath::IsFinite(M.PeakKph));
        TestTrue(TEXT("0-100 within calibrated envelope"), FMath::Abs(M.To100 - BaseTo100) < 0.03);
        TestTrue(TEXT("0-200 within calibrated envelope"), FMath::Abs(M.To200 - BaseTo200) < 0.06);
        TestTrue(TEXT("400 m time within calibrated envelope"), FMath::Abs(M.Time400 - BaseTime400) < 0.03);
        TestTrue(TEXT("400 m trap speed within calibrated envelope"), FMath::Abs(M.TrapKph - BaseTrap) < 0.5);
        TestTrue(TEXT("Peak speed within calibrated envelope"), FMath::Abs(M.PeakKph - BasePeak) < 0.5);
        TestTrue(TEXT("100-0 braking in range"), FMath::Abs(M.Brake100 - BaseBrake100) < 0.5);
        TestTrue(TEXT("200-0 braking in range"), FMath::Abs(M.Brake200 - BaseBrake200) < 1.2);
        TestTrue(TEXT("Suspension travel stays bounded"), M.MaxTravel <= 0.1205);
    }

    double MinTo100 = 1e9, MaxTo100 = 0., MinT400 = 1e9, MaxT400 = 0., MinPeak = 1e9, MaxPeak = 0., MinBrake = 1e9, MaxBrake = 0.;
    for (const auto& M : AtRate)
    {
        MinTo100 = FMath::Min(MinTo100, M.To100); MaxTo100 = FMath::Max(MaxTo100, M.To100);
        MinT400 = FMath::Min(MinT400, M.Time400); MaxT400 = FMath::Max(MaxT400, M.Time400);
        MinPeak = FMath::Min(MinPeak, M.PeakKph); MaxPeak = FMath::Max(MaxPeak, M.PeakKph);
        MinBrake = FMath::Min(MinBrake, M.Brake100); MaxBrake = FMath::Max(MaxBrake, M.Brake100);
    }
    const double Spread100 = (MaxTo100 - MinTo100) / FMath::Max(1e-9, MinTo100);
    const double Spread400 = (MaxT400 - MinT400) / FMath::Max(1e-9, MinT400);
    const double SpreadBrake = (MaxBrake - MinBrake) / FMath::Max(1e-9, MinBrake);
    Print(TEXT("rates"), FString::Printf(TEXT("spread_to100=%.4f%% spread_400m=%.4f%% peak_delta_kph=%.3f spread_brake100=%.4f%%"),
        Spread100 * 100., Spread400 * 100., MaxPeak - MinPeak, SpreadBrake * 100.));
    TestTrue(TEXT("Rate spread 0-100 under 1.5 percent"), Spread100 < 0.015);
    TestTrue(TEXT("Rate spread 400 m under 0.5 percent"), Spread400 < 0.005);
    TestTrue(TEXT("Peak speed spread under 0.5 km/h"), MaxPeak - MinPeak < 0.5);
    TestTrue(TEXT("Brake distance spread under 2.0 percent"), SpreadBrake < 0.02);

    // ---- 2. Production determinism & coast-down drag + rolling balance -----
    {
        const auto A = TourPhysics::RunStraightBenchmark(120., 90., TourPhysics::FStepPolicy());
        const auto B = TourPhysics::RunStraightBenchmark(120., 90., TourPhysics::FStepPolicy());
        TestTrue(TEXT("Repeated straight metrics bit-identical"),
            A.To100 == B.To100 && A.To200 == B.To200 && A.Time400 == B.Time400 &&
            A.TrapKph == B.TrapKph && A.PeakKph == B.PeakKph &&
            A.Brake100 == B.Brake100 && A.Brake200 == B.Brake200);

        // Coast-down force balance at 320 km/h on production TourContact::Solve.
        TourContact::FBody Body;
        Body.X = FVector(0., 0., .50);
        Body.V = FVector(320. / 3.6, 0., 0.);
        Body.W = FVector::ZeroVector;
        Body.R = FQuat::Identity;
        const double Mass = TourUltra::FSpec::Mass;
        Body.Moment = FVector(Mass * (1.96 * 1.96 + .66 * .66) / 12.,
            Mass * (4.88 * 4.88 + .66 * .66) / 12., Mass * (4.88 * 4.88 + 1.96 * 1.96) / 12.);
        Body.Gravity = -9.81;
        TourUltra::FBattery Pack;
        TourContact::FControls C;
        TourContact::FResult Res;
        TourContact::Solve(Body, C, Pack, 1. / 120., 8,
            [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            Res);
        const double ExpectedDrag = TourUltra::Drag(320. / 3.6);
        const double Decel = -Res.Force.X / Mass;
        Print(TEXT("coast"), FString::Printf(TEXT("drag320=%.2f expected=%.2f decel320=%.4f mps2"),
            Res.Power.DragN, ExpectedDrag, Decel));
        TestTrue(TEXT("Production coast drag matches TourUltra::Drag"), FMath::Abs(Res.Power.DragN - ExpectedDrag) < 2.0);
        TestTrue(TEXT("Coast deceleration at 320 km/h in range"), Decel > 1.3 && Decel < 1.95);
    }

    // ---- 3. GT aero map ground-effect ratio at 300 km/h --------------------
    {
        const TourAero::FAeroMap GtMap = TourAero::FAeroMap::GTRoadCar();
        TourAero::FAeroState Compressed = TourAero::LevelState(300. / 3.6, GtMap);
        Compressed.RideHeightFrontM = 0.075;
        Compressed.RideHeightRearM = 0.080;
        const TourAero::FAeroOutput Out = TourAero::Evaluate(Compressed, GtMap);
        const double Ratio = Out.DownforceN / FMath::Max(1., TourUltra::Downforce(300. / 3.6));
        Print(TEXT("aero"), FString::Printf(TEXT("gt_downforce_ratio_at_300=%.4f"), Ratio));
        TestTrue(TEXT("GT road map ground effect increases downforce under compression"), Ratio > 1.05 && Ratio < 1.40);
    }

    // ---- 4. Production step + aero CPU cost --------------------------------
    {
        TourUltra::FBattery Pack;
        TourUltra::FContact Contacts[4];
        for (int32 I = 0; I < 4; ++I)
        {
            Contacts[I] = { I < 2 ? 4800. : 6200., 40., 0., true, 1., -1. };
        }
        const TourAero::FAeroMap GtMap = TourAero::FAeroMap::GTRoadCar();
        const TourAero::FAeroState AeroState = TourAero::LevelState(40., GtMap);
        volatile double Sink = 0.;
        constexpr int32 Warmup = 200;
        constexpr int32 Iterations = 10000;
        for (int32 K = 0; K < Warmup; ++K)
        {
            Sink += TourUltra::Step(Contacts, 40., 1., 0., Pack, 1. / 120.).DriveN
                + TourAero::Evaluate(AeroState, GtMap).DragN;
        }
        const double P0 = FPlatformTime::Seconds();
        for (int32 K = 0; K < Iterations; ++K)
        {
            const auto P = TourUltra::Step(Contacts, 40., 1., 0., Pack, 1. / 120.);
            const auto A = TourAero::Evaluate(AeroState, GtMap);
            Sink += P.DriveN + A.DragN + A.DownforceN;
        }
        const double BaseUs = (FPlatformTime::Seconds() - P0) * 1.e6 / Iterations;
        Print(TEXT("perf"), FString::Printf(TEXT("production_step_plus_aero_us=%.3f"), BaseUs));
        TestTrue(TEXT("Production step plus aero cost is small"), BaseUs < 500.);
        TestTrue(TEXT("Performance sink is finite"), FMath::IsFinite((double)Sink));
    }
    return true;
}
#endif
