#include "TourTireBrakeSim.h"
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

double BenchFlat(FVector, double& Beyond)
{
    Beyond = -1.;
    return 0.;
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

// Production TourContact::Solve straight-line braking distance, exactly as the
// existing Drive.HandlingDynamics / Drive.FrameRateStability tests measure it.
double ProductionBrakeDistance(double Kph, double Hz)
{
    TourContact::FBody Body = BenchRest();
    Body.V = FVector(Kph / 3.6, 0., 0.);
    const double X0 = Body.X.X;
    const double Dt = 1. / Hz;
    TourUltra::FBattery Pack;
    for (int32 K = 0; K < 12 * int32(Hz) && Body.V.X > .05; ++K)
    {
        TourContact::FControls C;
        C.Brake = 1.;
        TourContact::FResult R;
        TourContact::Solve(Body, C, Pack, Dt, 8, [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {}, R);
        Body.Advance(R.Force, R.Torque, Dt);
    }
    return Body.X.X - X0;
}

double ProductionCornerAyG(double Speed, double SteerDeg, double Seconds, double Hz)
{
    TourContact::FBody Body = BenchRest();
    Body.V = FVector(Speed, 0., 0.);
    TourUltra::FBattery Pack;
    const double Dt = 1. / Hz;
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
        TourContact::Solve(Body, C, Pack, Dt, 8, [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {}, R);
        if (K >= Steps - Window)
        {
            SumAy += Body.W.Z * Body.V.Size2D();
            ++Samples;
        }
        Body.Advance(R.Force, R.Torque, Dt);
    }
    return SumAy / FMath::Max(1, Samples) / 9.81;
}

struct FBenchPerf
{
    double TireUs = 0., BrakeUs = 0., SimStepMs = 0., ProductionStepMs = 0.;
};

FBenchPerf RunPerfBench()
{
    using namespace TourTireBrakeSim;
    FBenchPerf P;
    const TourTire::FParams Params = TourTire::ProductionCompatParams();
    const TourTire::ECombinedMode Mode = TourTire::ECombinedMode::FrictionEllipse;
    TourTire::FTireState State;
    TourTire::InitState(State, Params);
    TourTire::FInputs In;
    In.LoadN = 4000.;
    In.ForwardSpeed = 30.;
    In.SlipRatio = .04;
    In.SlipAngle = .06;
    const int32 TireIterations = 5000;
    const double T0 = FPlatformTime::Seconds();
    volatile double Sink = 0.;
    for (int32 K = 0; K < TireIterations; ++K)
    {
        In.SlipRatio = .02 + .08 * double(K % 17) / 16.;
        const TourTire::FOutputs O = TourTire::EvaluateStateful(State, In, Params, Mode, 1. / 960.);
        Sink += O.Fx + O.Fy;
    }
    P.TireUs = (FPlatformTime::Seconds() - T0) * 1.e6 / TireIterations;

    TourBrakes::FBrakeSpec Spec;
    TourBrakes::FBrakeState Brakes;
    TourBrakes::ResetState(Brakes, Spec);
    TourBrakes::FBrakeInput BI;
    BI.Pedal = 1.;
    BI.SpeedMps = 30.;
    for (int32 I = 0; I < 4; ++I)
    {
        BI.WheelSpeedMps[I] = 30.;
        BI.WheelSlipRatio[I] = -.08;
        BI.TireLongitudinalCapacityN[I] = 4000.;
        BI.AvailableRegenTorqueNm[I] = 200.;
    }
    const int32 BrakeIterations = 5000;
    const double T1 = FPlatformTime::Seconds();
    for (int32 K = 0; K < BrakeIterations; ++K)
    {
        const TourBrakes::FBrakeOutput O = TourBrakes::Step(Brakes, Spec, BI, 1. / 960.);
        Sink += O.TotalTorqueNm;
    }
    P.BrakeUs = (FPlatformTime::Seconds() - T1) * 1.e6 / BrakeIterations;

    // Full vehicle StepSim at 120 Hz (4 wheels, 8 intervals per step).
    FSimConfig Config = FSimConfig::TireV2();
    FSimState Sim;
    TourTireBrakeSim::InitSimState(Sim, Config, 30.);
    FSimControls C;
    C.Brake = .5;
    C.SteerDeg = 1.5;
    const int32 SimSteps = 240;
    const double T2 = FPlatformTime::Seconds();
    for (int32 K = 0; K < SimSteps; ++K)
    {
        const auto O = TourTireBrakeSim::StepSim(Sim, Config, C, 1. / 120.);
        Sink += O.Force.X;
    }
    P.SimStepMs = (FPlatformTime::Seconds() - T2) * 1.e3 / SimSteps;

    // Production Solve path for comparison.
    TourContact::FBody Body = BenchRest();
    Body.V = FVector(30., 0., 0.);
    TourUltra::FBattery Pack;
    TourContact::FControls PC;
    PC.Brake = .5;
    PC.Steer = 1.5;
    const int32 ProdSteps = 240;
    const double T3 = FPlatformTime::Seconds();
    for (int32 K = 0; K < ProdSteps; ++K)
    {
        TourContact::FResult R;
        TourContact::Solve(Body, PC, Pack, 1. / 120., 8, [](FVector, double& Beyond) { Beyond = -1.; return 0.; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint*, const TourContact::FResult&) {}, R);
        Body.Advance(R.Force, R.Torque, 1. / 120.);
        Sink += R.Force.X;
    }
    P.ProductionStepMs = (FPlatformTime::Seconds() - T3) * 1.e3 / ProdSteps;
    return P;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireBrakeBenchTest, "UnrealTour.Drive.TireBrakeBench",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourTireBrakeBenchTest::RunTest(const FString&)
{
    using namespace TourTireBrakeSim;
    FBenchRows Rows;
    Rows.Csv = TEXT("path,metric,value,unit\n");

    // Production reference path.
    const double Prod100 = ProductionBrakeDistance(100., 120.);
    const double Prod200 = ProductionBrakeDistance(200., 120.);
    const double ProdCorner2 = ProductionCornerAyG(25., 2., 4., 120.);
    const double ProdCorner3 = ProductionCornerAyG(25., 3., 4., 120.);
    Rows.Add(TEXT("production"), TEXT("brake100_m"), Prod100, TEXT("m"));
    Rows.Add(TEXT("production"), TEXT("brake200_m"), Prod200, TEXT("m"));
    Rows.Add(TEXT("production"), TEXT("corner2_ay_g"), ProdCorner2, TEXT("g"));
    Rows.Add(TEXT("production"), TEXT("corner3_ay_g"), ProdCorner3, TEXT("g"));

    // Module compatibility and TireV2 paths.
    FSimControls Brake;
    Brake.Brake = 1.;
    const FSimConfig Compat = FSimConfig::ProductionCompat();
    const double Compat100 = RunStraightBrake(100., 120., Compat, Brake).DistanceM;
    const double Compat200 = RunStraightBrake(200., 120., Compat, Brake).DistanceM;
    Rows.Add(TEXT("compat_sim"), TEXT("brake100_m"), Compat100, TEXT("m"));
    Rows.Add(TEXT("compat_sim"), TEXT("brake200_m"), Compat200, TEXT("m"));
    const FSimConfig V2 = FSimConfig::TireV2();
    const auto V2_100 = RunStraightBrake(100., 120., V2, Brake);
    const auto V2_200 = RunStraightBrake(200., 120., V2, Brake);
    Rows.Add(TEXT("tirev2"), TEXT("brake100_m"), V2_100.DistanceM, TEXT("m"));
    Rows.Add(TEXT("tirev2"), TEXT("brake200_m"), V2_200.DistanceM, TEXT("m"));
    Rows.Add(TEXT("tirev2"), TEXT("brake100_max_slip"), V2_100.MaxSlipMove, TEXT(""));
    Rows.Add(TEXT("tirev2"), TEXT("brake100_min_omega_ratio"), V2_100.MinOmegaRatioMove, TEXT(""));
    Rows.Add(TEXT("tirev2"), TEXT("brake100_disc_C"), V2_100.PeakDiscTempC, TEXT("C"));
    FSimConfig Lock = V2;
    Lock.bAbs = false;
    Rows.Add(TEXT("tirev2_lockup"), TEXT("brake100_m"), RunStraightBrake(100., 120., Lock, Brake).DistanceM, TEXT("m"));
    const auto Corner2 = RunSteadyCorner(V2, 25., 2., 4., 120.);
    const auto Corner3 = RunSteadyCorner(V2, 25., 3., 4., 120.);
    const auto CompatCorner2 = RunSteadyCorner(Compat, 25., 2., 4., 120.);
    Rows.Add(TEXT("tirev2"), TEXT("corner2_ay_g"), Corner2.AvgAyG, TEXT("g"));
    Rows.Add(TEXT("tirev2"), TEXT("corner3_ay_g"), Corner3.AvgAyG, TEXT("g"));
    Rows.Add(TEXT("tirev2"), TEXT("corner2_yaw_dps"), Corner2.AvgYawDps, TEXT("deg/s"));
    Rows.Add(TEXT("compat_sim"), TEXT("corner2_ay_g"), CompatCorner2.AvgAyG, TEXT("g"));

    // Combined braking in a corner (0.25 s study at 25 m/s, 2 deg steer, 0.8 brake).
    auto CombinedStudy = [](const FSimConfig& Cfg, bool bBrake, double& OutLat, double& OutDecel)
    {
        FSimState S;
        InitSimState(S, Cfg, 25.);
        FSimControls C;
        C.SteerDeg = 2.;
        if (bBrake) C.Brake = .8; else C.SpeedHoldMps = 25.;
        double SumLat = 0.;
        const double V0 = S.Body.V.X;
        for (int32 K = 0; K < 120; ++K)
        {
            const FSimStepOutput O = StepSim(S, Cfg, C, 1. / 480.);
            for (int32 I = 0; I < 4; ++I) SumLat += FMath::Abs(O.Wheel[I].Fy);
        }
        OutLat = SumLat / 120.;
        OutDecel = (V0 - S.Body.V.X) / .25;
    };
    double V2CoastLat, V2BrakeLat, V2Decel, CCoastLat, CBrakeLat, CDecel;
    CombinedStudy(V2, false, V2CoastLat, V2Decel);
    CombinedStudy(V2, true, V2BrakeLat, V2Decel);
    CombinedStudy(Compat, false, CCoastLat, CDecel);
    CombinedStudy(Compat, true, CBrakeLat, CDecel);
    Rows.Add(TEXT("tirev2_combined"), TEXT("coast_lat_N"), V2CoastLat, TEXT("N"));
    Rows.Add(TEXT("tirev2_combined"), TEXT("brake_lat_N"), V2BrakeLat, TEXT("N"));
    Rows.Add(TEXT("tirev2_combined"), TEXT("brake_decel_mps2"), V2Decel, TEXT("m/s^2"));
    Rows.Add(TEXT("compat_combined"), TEXT("coast_lat_N"), CCoastLat, TEXT("N"));
    Rows.Add(TEXT("compat_combined"), TEXT("brake_lat_N"), CBrakeLat, TEXT("N"));
    Rows.Add(TEXT("compat_combined"), TEXT("brake_decel_mps2"), CDecel, TEXT("m/s^2"));

    // Frame-rate sweep for TireV2.
    double MinBrake = 1.e9, MaxBrake = 0., MinAy = 1.e9, MaxAy = 0.;
    for (int32 Hz : {30, 60, 120, 240})
    {
        const auto B = RunStraightBrake(100., double(Hz), V2, Brake);
        const auto C = RunSteadyCorner(V2, 25., 2., 3., double(Hz));
        MinBrake = FMath::Min(MinBrake, B.DistanceM);
        MaxBrake = FMath::Max(MaxBrake, B.DistanceM);
        MinAy = FMath::Min(MinAy, C.AvgAyG);
        MaxAy = FMath::Max(MaxAy, C.AvgAyG);
        Rows.Add(TEXT("rate"), *FString::Printf(TEXT("brake100_%dHz_m"), Hz), B.DistanceM, TEXT("m"));
        Rows.Add(TEXT("rate"), *FString::Printf(TEXT("corner2_%dHz_ay_g"), Hz), C.AvgAyG, TEXT("g"));
    }
    Rows.Add(TEXT("rate"), TEXT("brake_spread_pct"), 100. * (MaxBrake - MinBrake) / FMath::Max(1.e-9, MinBrake), TEXT("%"));
    Rows.Add(TEXT("rate"), TEXT("corner_spread_pct"), 100. * (MaxAy - MinAy) / FMath::Max(1.e-9, MinAy), TEXT("%"));

    // Surface sweep.
    for (int32 SurfIndex = 0; SurfIndex < 5; ++SurfIndex)
    {
        FSimConfig S = V2;
        S.Surface = static_cast<TourTire::ESurface>(SurfIndex);
        const double D = RunStraightBrake(100., 120., S, Brake).DistanceM;
        static const TCHAR* Names[] = {TEXT("dry"), TEXT("wet"), TEXT("kerb"), TEXT("grass"), TEXT("gravel")};
        Rows.Add(TEXT("surface"), *FString::Printf(TEXT("%s_brake100_m"), Names[SurfIndex]), D, TEXT("m"));
    }

    // Repeated-stop fade sweep (same procedure as UnrealTour.Drive.Braking).
    {
        TourBrakes::FBrakeState Carry;
        TourBrakes::ResetState(Carry, V2.BrakeSpec);
        double First = 0., Last = 0., LastFade = 1., LastTemp = 0.;
        for (int32 StopIndex = 0; StopIndex < 10; ++StopIndex)
        {
            FSimState S;
            InitSimState(S, V2, 100. / 3.6);
            S.Brakes = Carry;
            const double X0 = S.Body.X.X;
            for (int32 K = 0; K < 120 * 8 && FMath::Abs(S.Body.V.X) > .05; ++K)
                StepSim(S, V2, Brake, 1. / 120.);
            const double D = S.Body.X.X - X0;
            if (StopIndex == 0) First = D;
            Last = D;
            Carry = S.Brakes;
            LastFade = Carry.Fade[0];
            LastTemp = Carry.DiscTempC[0];
            if (StopIndex + 1 < 10)
            {
                TourBrakes::FBrakeInput Coast;
                Coast.Pedal = 0.;
                Coast.SpeedMps = 25.;
                for (int32 I = 0; I < 4; ++I) Coast.WheelSpeedMps[I] = 25.;
                for (int32 K = 0; K < 120 * 5; ++K) TourBrakes::Step(Carry, V2.BrakeSpec, Coast, 1. / 120.);
            }
        }
        Rows.Add(TEXT("fade"), TEXT("stop1_brake100_m"), First, TEXT("m"));
        Rows.Add(TEXT("fade"), TEXT("stop10_brake100_m"), Last, TEXT("m"));
        Rows.Add(TEXT("fade"), TEXT("stop10_increase_pct"), 100. * (Last / FMath::Max(1.e-6, First) - 1.), TEXT("%"));
        Rows.Add(TEXT("fade"), TEXT("stop10_disc_C"), LastTemp, TEXT("C"));
        Rows.Add(TEXT("fade"), TEXT("stop10_fade"), LastFade, TEXT(""));
    }

    // Performance.
    const FBenchPerf Perf = RunPerfBench();
    BenchLog(FString::Printf(TEXT("PERF tire_eval_us=%.4f brake_step_us=%.4f sim_step_120Hz_ms=%.4f production_step_120Hz_ms=%.4f"),
        Perf.TireUs, Perf.BrakeUs, Perf.SimStepMs, Perf.ProductionStepMs));

    // Telemetry sample: 100-0 TireV2 stop at 120 Hz, per-wheel tire/brake state.
    {
        FString Telemetry = TEXT("time_s,speed_mps,dist_m,front_load_share,brake_Nm,regen_Nm,regen_kW,pitch_deg");
        static const TCHAR* Names[] = {TEXT("fl"), TEXT("fr"), TEXT("rl"), TEXT("rr")};
        for (const TCHAR* N : Names)
            Telemetry += FString::Printf(TEXT(",%s_load_N,%s_slip,%s_slip_meas,%s_fx_N,%s_fy_N,%s_grip_N,%s_mu,%s_util,%s_align_Nm,%s_slip_power_W,%s_temp_C,%s_wear,%s_grain,%s_pressure_kPa,%s_disc_C,%s_fade,%s_abs,%s_brake_Nm,%s_omega")
                , N, N, N, N, N, N, N, N, N, N, N, N, N, N, N, N, N, N, N);
        Telemetry += TEXT("\n");
        FSimState S;
        InitSimState(S, V2, 100. / 3.6);
        const double X0 = S.Body.X.X;
        for (int32 K = 0; K < 120 * 8 && FMath::Abs(S.Body.V.X) > .05; ++K)
        {
            const FSimStepOutput O = StepSim(S, V2, Brake, 1. / 120.);
            Telemetry += FString::Printf(TEXT("%.6f,%.5f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f"),
                S.Time - 1. / 120., S.Body.V.Size2D(), S.Body.X.X - X0, O.FrontLoadShare,
                O.TotalBrakeTorqueNm, O.TotalRegenTorqueNm, O.RegenPowerW * .001, S.Body.R.Rotator().Pitch);
            for (int32 I = 0; I < 4; ++I)
            {
                const auto& W = O.Wheel[I];
                Telemetry += FString::Printf(TEXT(",%.2f,%.5f,%.5f,%.2f,%.2f,%.2f,%.4f,%.4f,%.3f,%.1f,%.3f,%.6f,%.5f,%.2f,%.2f,%.4f,%.4f,%.3f,%.3f"),
                    W.LoadN, W.SlipRatio, W.SlipRatioMeasured, W.Fx, W.Fy, W.GripN, W.Mu, W.Utilization,
                    W.AlignTorqueNm, W.SlipPowerW, W.TempC, W.Wear, W.Grain, W.PressureKPa,
                    W.DiscTempC, W.Fade, W.AbsScale, W.BrakeTorqueNm, W.Omega);
            }
            Telemetry += TEXT("\n");
        }
        const FString Dir = FPaths::ProjectSavedDir() / TEXT("TireBrake");
        IFileManager::Get().MakeDirectory(*Dir, true);
        const FString BenchPath = Dir / TEXT("benchmark.csv");
        const FString TelemetryPath = Dir / TEXT("telemetry_sample.csv");
        const bool bWroteBench = FFileHelper::SaveStringToFile(Rows.Csv, *BenchPath);
        const bool bWroteTelemetry = FFileHelper::SaveStringToFile(Telemetry, *TelemetryPath);
        TestTrue(TEXT("Benchmark CSV written"), bWroteBench);
        TestTrue(TEXT("Telemetry sample CSV written"), bWroteTelemetry);
        BenchLog(FString::Printf(TEXT("FILES benchmark=%s telemetry=%s"), *BenchPath, *TelemetryPath));
    }

    // Sanity gates so the benchmark doubles as a regression test.
    TestTrue(TEXT("Production baseline brake100 in calibrated envelope"), FMath::Abs(Prod100 - 32.17) < .15);
    TestTrue(TEXT("Production baseline brake200 in calibrated envelope"), FMath::Abs(Prod200 - 125.08) < .5);
    TestTrue(TEXT("TireV2 brake100 within calibrated envelope"), FMath::Abs(V2_100.DistanceM - 32.17) < .5);
    TestTrue(TEXT("TireV2 brake200 within calibrated envelope"), FMath::Abs(V2_200.DistanceM - 125.08) < 1.5);
    TestTrue(TEXT("Benchmark metrics finite"), FMath::IsFinite(V2_100.DistanceM) && FMath::IsFinite(Corner2.AvgAyG)
        && FMath::IsFinite(Perf.TireUs) && FMath::IsFinite(Perf.SimStepMs));
    return true;
}
#endif
