#include "TourContact.h"
#include "TourTire.h"
#include "TourBrakes.h"
#include "UltraDrive.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
constexpr double BenchMass = TourUltra::FSpec::Mass;
const FVector BenchInertia(
    BenchMass * (1.96 * 1.96 + .66 * .66) / 12.,
    BenchMass * (4.88 * 4.88 + .66 * .66) / 12.,
    BenchMass * (4.88 * 4.88 + 1.96 * 1.96) / 12.);

TourContact::FBody BenchRest(double Height = .50)
{
    TourContact::FBody B;
    B.X = FVector(0., 0., Height);
    B.V = FVector::ZeroVector;
    B.W = FVector::ZeroVector;
    B.R = FQuat::Identity;
    B.Moment = BenchInertia;
    B.Gravity = -9.81;
    return B;
}

void BenchLog(const FString& Row)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR TIREBRAKE %s"), *Row);
}

struct FBenchRows
{
    FString Csv;
    void Add(const TCHAR* Path, const TCHAR* Metric, double Value, const TCHAR* Unit = TEXT(""))
    {
        BenchLog(FString::Printf(TEXT("BENCH path=%s metric=%s value=%.6f unit=%s"), Path, Metric, Value, Unit));
        Csv += FString::Printf(TEXT("%s,%s,%.6f,%s\n"), Path, Metric, Value, Unit);
    }
};

double ProductionBrakeDistance(double Kph, double Hz, TourUltra::FVehicleState* VS = nullptr)
{
    TourContact::FBody Body = BenchRest();
    Body.V = FVector(Kph / 3.6, 0., 0.);
    const double X0 = Body.X.X;
    const double Dt = 1. / Hz;
    const int32 Substeps = FMath::Clamp(FMath::CeilToInt32(960. / Hz), 1, 32);
    TourUltra::FBattery Pack;
    for (int32 K = 0; K < 12 * int32(Hz) && Body.V.X > .05; ++K)
    {
        TourContact::FControls C;
        C.Brake = 1.;
        TourContact::FResult R;
        TourContact::Solve(Body, C, Pack, Dt, Substeps, [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, VS);
        Body.Advance(R.Force, R.Torque, Dt);
    }
    return Body.X.X - X0;
}

double ProductionCornerAyG(double Speed, double SteerDeg, double Seconds, double Hz, TourUltra::FVehicleState* VS = nullptr)
{
    TourContact::FBody Body = BenchRest();
    Body.V = FVector(Speed, 0., 0.);
    TourUltra::FBattery Pack;
    const double Dt = 1. / Hz;
    const int32 Substeps = FMath::Clamp(FMath::CeilToInt32(960. / Hz), 1, 32);
    const int32 Steps = FMath::RoundToInt32(Seconds * Hz);
    const int32 Window = FMath::Max(1, FMath::RoundToInt32(Hz));
    double SumAy = 0.;
    int32 Samples = 0;
    for (int32 K = 0; K < Steps; ++K)
    {
        TourContact::FControls C;
        C.Steer = SteerDeg;
        C.Pedal = float(FMath::Clamp(.05 + .25 * (Speed - Body.V.Size2D()), 0., .60));
        TourContact::FResult R;
        TourContact::Solve(Body, C, Pack, Dt, Substeps, [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {},
            R, VS);
        if (K >= Steps - Window)
        {
            SumAy += Body.W.Z * Body.V.Size2D();
            ++Samples;
        }
        Body.Advance(R.Force, R.Torque, Dt);
    }
    return SumAy / FMath::Max(1, Samples) / 9.81;
}
}

// Production tire/brake benchmark migrated directly onto TourContact::Solve,
// TourTire::EvaluateStateful, and TourBrakes::Step (zero TourTireBrakeSim).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireBrakeBenchTest, "UnrealTour.Drive.TireBrakeBench",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireBrakeBenchTest::RunTest(const FString&)
{
    FBenchRows Rows;
    Rows.Csv = TEXT("path,metric,value,unit\n");

    const double Prod100 = ProductionBrakeDistance(100., 120.);
    const double Prod200 = ProductionBrakeDistance(200., 120.);
    const double ProdCorner2 = ProductionCornerAyG(25., 2., 4., 120.);
    const double ProdCorner3 = ProductionCornerAyG(25., 3., 4., 120.);
    Rows.Add(TEXT("production"), TEXT("brake100_m"), Prod100, TEXT("m"));
    Rows.Add(TEXT("production"), TEXT("brake200_m"), Prod200, TEXT("m"));
    Rows.Add(TEXT("production"), TEXT("corner2_ay_g"), ProdCorner2, TEXT("g"));
    Rows.Add(TEXT("production"), TEXT("corner3_ay_g"), ProdCorner3, TEXT("g"));

    TourUltra::FVehicleState ActiveVS;
    const double Active100 = ProductionBrakeDistance(100., 120., &ActiveVS);
    ActiveVS.Reset();
    const double Active200 = ProductionBrakeDistance(200., 120., &ActiveVS);
    ActiveVS.Reset();
    const double ActiveCorner2 = ProductionCornerAyG(25., 2., 4., 120., &ActiveVS);
    Rows.Add(TEXT("active"), TEXT("brake100_m"), Active100, TEXT("m"));
    Rows.Add(TEXT("active"), TEXT("brake200_m"), Active200, TEXT("m"));
    Rows.Add(TEXT("active"), TEXT("corner2_ay_g"), ActiveCorner2, TEXT("g"));

    // Micro-benchmarks on production primitives.
    const TourTire::FParams Params = TourTire::ProductionCompatParams();
    TourTire::FTireState State;
    TourTire::InitState(State, Params);
    TourTire::FInputs In;
    In.LoadN = 4000.; In.ForwardSpeed = 30.; In.SlipRatio = .04; In.SlipAngle = .06;
    volatile double Sink = 0.;
    constexpr int32 Iterations = 5000;
    const double T0 = FPlatformTime::Seconds();
    for (int32 K = 0; K < Iterations; ++K)
    {
        In.SlipRatio = .02 + .08 * double(K % 17) / 16.;
        const TourTire::FOutputs O = TourTire::EvaluateStateful(State, In, Params, TourTire::ECombinedMode::FrictionEllipse, 1. / 960.);
        Sink += O.Fx + O.Fy;
    }
    const double TireUs = (FPlatformTime::Seconds() - T0) * 1.e6 / Iterations;

    TourBrakes::FBrakeSpec Spec;
    TourBrakes::FBrakeState Brakes;
    TourBrakes::ResetState(Brakes, Spec);
    TourBrakes::FBrakeInput BI;
    BI.Pedal = 1.; BI.SpeedMps = 30.;
    for (int32 I = 0; I < 4; ++I)
    {
        BI.WheelSpeedMps[I] = 30.; BI.WheelSlipRatio[I] = -.08;
        BI.TireLongitudinalCapacityN[I] = 4000.; BI.AvailableRegenTorqueNm[I] = 200.;
    }
    const double T1 = FPlatformTime::Seconds();
    for (int32 K = 0; K < Iterations; ++K)
    {
        Sink += TourBrakes::Step(Brakes, Spec, BI, 1. / 960.).TotalTorqueNm;
    }
    const double BrakeUs = (FPlatformTime::Seconds() - T1) * 1.e6 / Iterations;

    TourContact::FBody Body = BenchRest();
    Body.V = FVector(30., 0., 0.);
    TourUltra::FBattery Pack;
    TourContact::FControls PC; PC.Brake = .5; PC.Steer = 1.5;
    constexpr int32 ProdSteps = 240;
    const double T2 = FPlatformTime::Seconds();
    for (int32 K = 0; K < ProdSteps; ++K)
    {
        TourContact::FResult R;
        TourContact::Solve(Body, PC, Pack, 1. / 120., 8, [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {}, R);
        Body.Advance(R.Force, R.Torque, 1. / 120.);
        Sink += R.Force.X;
    }
    const double ProdStepMs = (FPlatformTime::Seconds() - T2) * 1.e3 / ProdSteps;
    BenchLog(FString::Printf(TEXT("PERF tire_eval_us=%.4f brake_step_us=%.4f production_step_120Hz_ms=%.4f"),
        TireUs, BrakeUs, ProdStepMs));

    const FString Dir = FPaths::ProjectSavedDir() / TEXT("TireBrake");
    IFileManager::Get().MakeDirectory(*Dir, true);
    const FString BenchPath = Dir / TEXT("benchmark.csv");
    const bool bWroteBench = FFileHelper::SaveStringToFile(Rows.Csv, *BenchPath);
    TestTrue(TEXT("Benchmark CSV written"), bWroteBench);

    TestTrue(TEXT("Production baseline brake100 in calibrated envelope"), FMath::Abs(Prod100 - 32.17) < .15);
    TestTrue(TEXT("Production baseline brake200 in calibrated envelope"), FMath::Abs(Prod200 - 125.08) < .5);
    TestTrue(TEXT("Active production brake100 in target band"), Active100 > 23. && Active100 < 30.);
    TestTrue(TEXT("Active production brake200 in target band"), Active200 > 88. && Active200 < 112.);
    TestTrue(TEXT("Benchmark metrics finite"), FMath::IsFinite(Active100) && FMath::IsFinite(ActiveCorner2)
        && FMath::IsFinite(TireUs) && FMath::IsFinite(ProdStepMs) && FMath::IsFinite((double)Sink));
    return true;
}
#endif
