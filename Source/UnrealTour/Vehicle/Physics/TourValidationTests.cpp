#include "TourPhysicsCore.h"
#include "TourTire.h"
#include "TourBrakes.h"
#include "TourAero.h"
#include "TourContact.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
struct FValidationBand
{
    const TCHAR* Name;
    double Min;
    double Max;
};

struct FValidationRow
{
    FString Name;
    double Value = 0.;
    double Min = 0.;
    double Max = 0.;
    bool bPass = false;
};

const FValidationRow* FindRow(const TArray<FValidationRow>& Rows, const TCHAR* Name)
{
    for (const FValidationRow& R : Rows)
    {
        if (R.Name == Name) return &R;
    }
    return nullptr;
}
}

// Stage 10 acceptance migrated directly onto production TourPhysics/TourContact/
// TourTire/TourBrakes/TourAero functions (zero offline TourValidation wrapper).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourValidationTest, "UnrealTour.Drive.Validation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourValidationTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Text) { UE_LOG(LogTemp, Display, TEXT("TOUR VALIDATION %s"), *Text); };

    static const FValidationBand Bands[] = {
        { TEXT("to100_s"),                  2.2,   2.6 },
        { TEXT("time400_s"),                9.0,   9.5 },
        { TEXT("trap400_kph"),            245.0, 260.0 },
        { TEXT("peak_kph"),               355.0, 368.0 },
        { TEXT("brake100_m"),              31.5,  33.0 },
        { TEXT("brake200_m"),             123.0, 127.0 },
        { TEXT("corner_ay_g"),             0.75,  1.05 },
        { TEXT("slalom_peak_ay_g"),        0.05,  1.50 },
        { TEXT("step_steer_yaw_dps"),       5.0,  20.0 },
        { TEXT("step_steer_overshoot_pct"), 0.0,  10.0 },
        { TEXT("max_travel_m"),             0.0, 0.1205 },
        { TEXT("min_brake_load_N"),         0.0, 1.0e9 },
        { TEXT("aero_drag_300_kph_N"),   3062.0, 3063.0 },
        { TEXT("dry_grip_6000N_N"),      7315.0, 7325.0 },
    };

    auto RunProductionSuite = [&](uint64& OutDigest, TArray<FValidationRow>& OutRows) -> bool
    {
        OutRows.Reset();
        const TourPhysics::FStepPolicy Policy;
        const auto Straight = TourPhysics::RunStraightBenchmark(120., 90., Policy);
        const auto Launch = TourPhysics::RunLaunchBenchmark(120., Policy);
        const auto B100 = TourPhysics::RunBrakeBenchmark(100., 120., Policy);
        const auto B200 = TourPhysics::RunBrakeBenchmark(200., 120., Policy);
        const auto Corner = TourPhysics::RunCornerBenchmark(25., 3., 120., Policy);
        const auto Slalom = TourPhysics::RunSlalomBenchmark(120., Policy);
        const auto Step = TourPhysics::RunStepSteerBenchmark(120., Policy);

        const double Values[] = {
            Launch.To100,
            Straight.Time400,
            Straight.TrapKph,
            Straight.PeakKph,
            B100.StopDistance,
            B200.StopDistance,
            Corner.CornerAyG,
            Slalom.PeakAyG,
            Step.FinalYawDps,
            Step.OvershootPct,
            FMath::Max(Straight.MaxTravel, Launch.MaxTravel),
            B100.MinLoad,
            TourAero::DragAtSpeed(300. / 3.6, TourAero::FAeroMap::Production()),
            TourTire::GripAtLoad(6000., TourTire::ESurface::DryAsphalt, 0., TourTire::FParams{}),
        };

        bool bAllPass = true;
        TArray<double> HashInputs;
        HashInputs.Reserve(UE_ARRAY_COUNT(Bands));
        for (int32 I = 0; I < UE_ARRAY_COUNT(Bands); ++I)
        {
            FValidationRow Row;
            Row.Name = Bands[I].Name;
            Row.Value = Values[I];
            Row.Min = Bands[I].Min;
            Row.Max = Bands[I].Max;
            Row.bPass = FMath::IsFinite(Row.Value) && Row.Value >= Row.Min - 1e-9 && Row.Value <= Row.Max + 1e-9;
            bAllPass = bAllPass && Row.bPass;
            OutRows.Add(Row);
            HashInputs.Add(FMath::RoundToDouble(Row.Value * 1.e6) * 1.e-6);
        }
        OutDigest = TourPhysics::HashDoubles(HashInputs.GetData(), HashInputs.Num());
        return bAllPass;
    };

    uint64 Digest1 = 0;
    TArray<FValidationRow> Rows;
    const bool bBandsPass = RunProductionSuite(Digest1, Rows);
    for (const FValidationRow& R : Rows)
    {
        Print(FString::Printf(TEXT("scenario %s=%.5f [%.5f..%.5f] pass=%d"),
            *R.Name, R.Value, R.Min, R.Max, int32(R.bPass)));
        TestTrue(*FString::Printf(TEXT("Scenario %s is inside its band"), *R.Name), R.bPass);
    }
    TestTrue(TEXT("Scenario suite covers every declared band"), Rows.Num() == UE_ARRAY_COUNT(Bands) && bBandsPass);

    // Calibrated envelope preservation against Docs/PhysicsBaseline.json tolerances.
    const struct { const TCHAR* Name; double Baseline; double Tol; } Calib[] = {
        { TEXT("to100_s"),      2.38834,    0.02 },
        { TEXT("time400_s"),    9.245327,   0.01 },
        { TEXT("trap400_kph"),  253.046194, 0.50 },
        { TEXT("peak_kph"),     361.773072, 0.50 },
        { TEXT("brake100_m"),   32.167634,  0.15 },
        { TEXT("brake200_m"),   125.08186,  0.50 },
    };
    for (const auto& C : Calib)
    {
        const FValidationRow* Row = FindRow(Rows, C.Name);
        const double Delta = Row ? (Row->Value - C.Baseline) : 1.e9;
        const bool bOk = Row && FMath::IsFinite(Delta) && FMath::Abs(Delta) <= C.Tol;
        Print(FString::Printf(TEXT("calibration %s measured=%.6f baseline=%.6f delta=%+.6f tol=%.6f pass=%d"),
            C.Name, Row ? Row->Value : 0., C.Baseline, Delta, C.Tol, int32(bOk)));
        TestTrue(*FString::Printf(TEXT("Calibration %s stays within tolerance"), C.Name), bOk);
    }

    // 30-240 Hz rate robustness (< 3% spread across launch, brake100, corner).
    double MinL = 1.e9, MaxL = 0., MinB = 1.e9, MaxB = 0., MinC = 1.e9, MaxC = 0.;
    for (double Hz : { 30., 120., 240. })
    {
        const auto L = TourPhysics::RunLaunchBenchmark(Hz);
        const auto B = TourPhysics::RunBrakeBenchmark(100., Hz);
        const auto C = TourPhysics::RunCornerBenchmark(25., 3., Hz);
        TestTrue(TEXT("Rate benchmark runs are valid"), L.bValid && B.bValid && C.bValid);
        MinL = FMath::Min(MinL, L.To100); MaxL = FMath::Max(MaxL, L.To100);
        MinB = FMath::Min(MinB, B.StopDistance); MaxB = FMath::Max(MaxB, B.StopDistance);
        MinC = FMath::Min(MinC, FMath::Abs(C.CornerAyG)); MaxC = FMath::Max(MaxC, FMath::Abs(C.CornerAyG));
    }
    const double LaunchSpreadPct = 100. * (MaxL - MinL) / FMath::Max(1.e-9, MinL);
    const double BrakeSpreadPct = 100. * (MaxB - MinB) / FMath::Max(1.e-9, MinB);
    const double CornerSpreadPct = 100. * (MaxC - MinC) / FMath::Max(1.e-9, MinC);
    Print(FString::Printf(TEXT("rates launch=%.4f%% brake=%.4f%% corner=%.4f%%"),
        LaunchSpreadPct, BrakeSpreadPct, CornerSpreadPct));
    TestTrue(TEXT("Rate robustness stays under 3 percent"),
        LaunchSpreadPct < 3. && BrakeSpreadPct < 3. && CornerSpreadPct < 3.);

    // Production CPU step-cost budgets (tire, brake, contact solver).
    constexpr int32 PerfIters = 600;
    double TireUs = 1.e9, BrakeUs = 1.e9, SolverAvgUs = 1.e9, SolverP99Us = 1.e9;
    {
        TourTire::FParams TP;
        TourTire::FTireState TS;
        TourTire::InitState(TS, TP);
        TourTire::FInputs In;
        In.LoadN = 4000.; In.ForwardSpeed = 30.; In.SlipAngle = .08; In.SlipRatio = .05;
        In.Surface = TourTire::ESurface::DryAsphalt;
        const double T0 = FPlatformTime::Seconds();
        double Sink = 0.;
        for (int32 K = 0; K < PerfIters; ++K)
        {
            In.SlipAngle = .06 + .001 * (K % 5);
            Sink += TourTire::EvaluateStateful(TS, In, TP, TourTire::ECombinedMode::LateralPriority, 1. / 960.).Fx;
        }
        if (FMath::IsFinite(Sink)) TireUs = (FPlatformTime::Seconds() - T0) * 1.e6 / PerfIters;
    }
    {
        TourBrakes::FBrakeSpec Spec;
        TourBrakes::FBrakeState State;
        TourBrakes::ResetState(State, Spec);
        TourBrakes::FBrakeInput In;
        In.Pedal = .7; In.SpeedMps = 30.;
        for (int32 I = 0; I < 4; ++I) { In.WheelSlipRatio[I] = -.05; In.TireLongitudinalCapacityN[I] = 6000.; }
        const double T0 = FPlatformTime::Seconds();
        double Sink = 0.;
        for (int32 K = 0; K < PerfIters; ++K)
        {
            Sink += TourBrakes::Step(State, Spec, In, 1. / 960.).TotalTorqueNm;
        }
        if (FMath::IsFinite(Sink)) BrakeUs = (FPlatformTime::Seconds() - T0) * 1.e6 / PerfIters;
    }
    {
        TourContact::FBody Body;
        Body.X = FVector(0., 0., .5); Body.V = FVector(30., 0., 0.);
        Body.W = FVector::ZeroVector; Body.R = FQuat::Identity;
        Body.Moment = FVector(2000., 5000., 5500.); Body.Gravity = -9.81;
        TourUltra::FBattery Pack;
        TourContact::FControls C; C.Pedal = .5;
        TArray<double> Times; Times.Reserve(PerfIters);
        double Sink = 0.;
        for (int32 K = 0; K < PerfIters; ++K)
        {
            TourContact::FResult R;
            const double T0 = FPlatformTime::Seconds();
            TourContact::Solve(Body, C, Pack, 1. / 120., 8,
                [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
                R);
            Times.Add((FPlatformTime::Seconds() - T0) * 1.e6);
            Sink += R.Force.X;
            Body.Advance(R.Force, R.Torque, 1. / 120.);
        }
        if (FMath::IsFinite(Sink) && !Times.IsEmpty())
        {
            double Sum = 0.;
            for (double T : Times) Sum += T;
            SolverAvgUs = Sum / Times.Num();
            Times.Sort();
            SolverP99Us = Times[FMath::Clamp(FMath::CeilToInt32(.99 * Times.Num()) - 1, 0, Times.Num() - 1)];
        }
    }
    const bool bPerfPass = TireUs <= 50. && BrakeUs <= 50. && SolverAvgUs <= 200. && SolverP99Us <= 750.;
    Print(FString::Printf(TEXT("perf tire_us=%.4f brake_us=%.4f solver_avg_us=%.4f solver_p99_us=%.4f pass=%d"),
        TireUs, BrakeUs, SolverAvgUs, SolverP99Us, int32(bPerfPass)));
    TestTrue(TEXT("CPU step budgets pass"), bPerfPass);

    // Deterministic repeatability of the full production suite.
    uint64 Digest2 = 0;
    TArray<FValidationRow> Rows2;
    const bool bBandsPass2 = RunProductionSuite(Digest2, Rows2);
    TestTrue(TEXT("Validation suite is deterministic"), Digest1 == Digest2 && bBandsPass == bBandsPass2);
    TestTrue(TEXT("Digest is non-zero"), Digest1 != 0);
    return true;
}
#endif
