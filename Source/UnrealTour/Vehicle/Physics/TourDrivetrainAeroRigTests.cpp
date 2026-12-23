#include "TourDrivetrainAeroRig.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace TourRigTest
{
using namespace TourDrivetrainAeroRig;

void Print(const TCHAR* Group, const FString& Text)
{
    UE_LOG(LogTemp, Display, TEXT("TOUR RIG %s %s"), Group, *Text);
}

FString MetricsLine(const FRigMetrics& M)
{
    return FString::Printf(
        TEXT("hz=%.0f to100=%.4f to200=%.4f to300=%.4f to350=%.4f t400=%.4f trap_kph=%.3f peak_kph=%.3f terminal_kph=%.3f "
             "brake100=%.3f brake200=%.3f coast10_kph=%.2f coast10_m=%.2f coast350_320=%.4f peak_dc_kW=%.1f peak_regen_kW=%.1f "
             "soc=%.6f pitch_deg=%.3f min_ride_m=%.4f max_down_N=%.1f max_drag_N=%.1f"),
        M.Hz, M.To100, M.To200, M.To300, M.To350, M.Time400, M.TrapKph, M.PeakKph, M.TerminalKph,
        M.Brake100, M.Brake200, M.Coast10Kph, M.Coast10M, M.Coast350_320S, M.PeakDcW * .001,
        M.PeakRegenW * .001, M.EndSoc, M.MaxPitchDeg, M.MinRideM, M.MaxDownN, M.MaxDragN);
}
}

// ============================================================================
// UnrealTour.Drive.DrivetrainStraightCalibration
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDrivetrainCalibrationTest, "UnrealTour.Drive.DrivetrainStraightCalibration",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDrivetrainCalibrationTest::RunTest(const FString&)
{
    using namespace TourDrivetrainAeroRig;
    using namespace TourDrivetrain;
    using namespace TourRigTest;

    const double BaseTo100 = 2.388, BaseTo200 = 5.839, BaseTo300 = 13.992, BaseTo350 = 23.214;
    const double BaseTime400 = 9.245, BaseTrap = 253.05, BasePeak = 361.773;
    const double BaseBrake100 = 32.17, BaseBrake200 = 125.08;

    // ---- 1. Calibrated straight run at 30/60/120/240 Hz --------------------
    FRigMetrics AtRate[4];
    const int32 Rates[4] = {30, 60, 120, 240};
    for (int32 R = 0; R < 4; ++R)
    {
        FRigConfig Cfg;
        Cfg.Hz = Rates[R];
        Cfg.DurationS = 92.;
        Cfg.Drivetrain = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig(TourDrivetrain::EDriveMode::Off);
        Cfg.Aero = TourAero::FAeroMap::Production();
        AtRate[R] = RunStraight(Cfg);
        Print(TEXT("straight"), MetricsLine(AtRate[R]));
        TestTrue(TEXT("Straight run is finite, valid and stops"), AtRate[R].bFinite && AtRate[R].bValid
            && AtRate[R].bStopped && FMath::IsFinite(AtRate[R].EndSoc));
        TestTrue(TEXT("0-100 within envelope"), FMath::Abs(AtRate[R].To100 - BaseTo100) < .01);
        TestTrue(TEXT("0-200 within envelope"), FMath::Abs(AtRate[R].To200 - BaseTo200) < .02);
        TestTrue(TEXT("0-300 within envelope"), FMath::Abs(AtRate[R].To300 - BaseTo300) < .05);
        TestTrue(TEXT("0-350 within envelope"), FMath::Abs(AtRate[R].To350 - BaseTo350) < .10);
        TestTrue(TEXT("400 m time within envelope"), FMath::Abs(AtRate[R].Time400 - BaseTime400) < .03);
        TestTrue(TEXT("400 m trap speed within envelope"), FMath::Abs(AtRate[R].TrapKph - BaseTrap) < .2);
        TestTrue(TEXT("Peak speed within envelope"), FMath::Abs(AtRate[R].PeakKph - BasePeak) < .1);
        TestTrue(TEXT("Terminal speed plateau near peak"), FMath::Abs(AtRate[R].PeakKph - AtRate[R].TerminalKph) < .6);
        TestTrue(TEXT("100-0 braking in range"), FMath::Abs(AtRate[R].Brake100 - BaseBrake100) < .45);
        TestTrue(TEXT("200-0 braking in range"), FMath::Abs(AtRate[R].Brake200 - BaseBrake200) < 1.0);
        TestTrue(TEXT("Regen peak below 400 kW"), AtRate[R].PeakRegenW <= 400000. + 1.);
        TestTrue(TEXT("Peak DC below limit"), AtRate[R].PeakDcW <= 1330000. + 1.);
        TestTrue(TEXT("SOC energy accounting matches"),
            FMath::Abs((Cfg.InitialSoc - AtRate[R].EndSoc) * Cfg.Drivetrain.Energy.UsableJ - AtRate[R].NetDcJ) < 1.e-6);
        TestTrue(TEXT("Pitch and travel stay bounded"), AtRate[R].MaxPitchDeg < 3. && AtRate[R].MinRideM > .05);
    }
    // Rate consistency.
    double MinTo100 = 1e9, MaxTo100 = 0., MinT400 = 1e9, MaxT400 = 0., MinPeak = 1e9, MaxPeak = 0., MinBrake = 1e9, MaxBrake = 0.;
    for (const FRigMetrics& M : AtRate)
    {
        MinTo100 = FMath::Min(MinTo100, M.To100); MaxTo100 = FMath::Max(MaxTo100, M.To100);
        MinT400 = FMath::Min(MinT400, M.Time400); MaxT400 = FMath::Max(MaxT400, M.Time400);
        MinPeak = FMath::Min(MinPeak, M.PeakKph); MaxPeak = FMath::Max(MaxPeak, M.PeakKph);
        MinBrake = FMath::Min(MinBrake, M.Brake100); MaxBrake = FMath::Max(MaxBrake, M.Brake100);
    }
    const double Spread100 = (MaxTo100 - MinTo100) / MinTo100;
    const double Spread400 = (MaxT400 - MinT400) / MinT400;
    const double SpreadBrake = (MaxBrake - MinBrake) / MinBrake;
    Print(TEXT("rates"), FString::Printf(TEXT("spread_to100=%.4f%% spread_400m=%.4f%% peak_delta_kph=%.3f spread_brake100=%.4f%%"),
        Spread100 * 100., Spread400 * 100., MaxPeak - MinPeak, SpreadBrake * 100.));
    TestTrue(TEXT("Rate spread 0-100 under 0.1 percent"), Spread100 < .001);
    TestTrue(TEXT("Rate spread 400 m under 0.3 percent"), Spread400 < .003);
    TestTrue(TEXT("Peak speed spread under 0.1 km/h"), MaxPeak - MinPeak < .1);
    TestTrue(TEXT("Brake distance spread under 1.5 percent"), SpreadBrake < .015);

    // ---- 2. Repeatability and telemetry trace ------------------------------
    {
        FRigConfig Cfg;
        Cfg.Hz = 120.;
        Cfg.DurationS = 92.;
        Cfg.bRecordTrace = true;
        Cfg.Drivetrain = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig(TourDrivetrain::EDriveMode::Off);
        TArray<FRigSample> TraceA, TraceB;
        const FRigMetrics A = RunStraight(Cfg, &TraceA);
        const FRigMetrics B = RunStraight(Cfg, &TraceB);
        TestTrue(TEXT("Repeated run digest matches"), A.Digest == B.Digest && A.Time400 == B.Time400
            && A.TrapKph == B.TrapKph && A.EndSoc == B.EndSoc);
        TestTrue(TEXT("Trace captured"), TraceA.Num() > 1000 && TraceA.Num() == TraceB.Num());
        bool bTraceSame = true;
        for (int32 I = 0; I < TraceA.Num(); ++I)
        {
            if (TraceA[I].X != TraceB[I].X || TraceA[I].Vx != TraceB[I].Vx || TraceA[I].Soc != TraceB[I].Soc
                || TraceA[I].DriveN != TraceB[I].DriveN)
            { bTraceSame = false; break; }
        }
        TestTrue(TEXT("Repeated trace is bit-identical"), bTraceSame);

        // Coast-down force balance and drag check from the trace.
        double MaxBalanceErr = 0., MaxDragErr = 0., CoastCrossTail = A.Coast350_320S;
        int32 CoastSamples = 0;
        double DecelAt320 = 0.;
        for (const FRigSample& S : TraceA)
        {
            if (S.Pedal > .5 || S.Brake > .5) continue;
            if (S.Vx < 20.) continue;
            ++CoastSamples;
            const double BodyKg = Cfg.Drivetrain.Mass;
            const double Balance = BodyKg * S.Ax - (-(S.DragN + S.RollingN));
            MaxBalanceErr = FMath::Max(MaxBalanceErr, FMath::Abs(Balance));
            MaxDragErr = FMath::Max(MaxDragErr, FMath::Abs(S.DragN - TourUltra::Drag(S.Vx)));
            if (FMath::Abs(S.Vx - 320. / 3.6) < .06 && DecelAt320 == 0.)
                DecelAt320 = -S.Ax;
        }
        Print(TEXT("coast"), FString::Printf(TEXT("samples=%d max_balance_err=%.3e max_drag_err=%.3e decel320=%.4f coast350_320=%.4f"),
            CoastSamples, MaxBalanceErr, MaxDragErr, DecelAt320, CoastCrossTail));
        TestTrue(TEXT("Coast samples exist"), CoastSamples > 100);
        TestTrue(TEXT("Coast-down equals drag plus rolling resistance"), MaxBalanceErr < 1.e-6);
        TestTrue(TEXT("Aero drag matches production drag curve"), MaxDragErr < 1.e-6);
        TestTrue(TEXT("Coast deceleration at 320 km/h in range"), DecelAt320 > 1.3 && DecelAt320 < 1.85);
        TestTrue(TEXT("Coast 350-320 time near baseline"), FMath::Abs(CoastCrossTail - 4.885) < .35);

        // Telemetry CSV formatting smoke.
        const FString Row = TraceCsvRow(TraceA[2000]);
        TestTrue(TEXT("Trace CSV row has expected fields"), Row.Contains(TEXT(",")) && Row.Len() > 80);
    }

    // ---- 3. Launch control repeatability and abort on the rig --------------
    {
        FRigConfig Launch;
        Launch.Hz = 120.;
        Launch.DurationS = 14.;
        Launch.DriveEndS = 14.;
        Launch.bBrakeEnabled = false;
        Launch.bLaunchArmed = true;
        Launch.Drivetrain = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig(TourDrivetrain::EDriveMode::Race);
        const FRigMetrics L1 = RunStraight(Launch);
        const FRigMetrics L2 = RunStraight(Launch);
        Print(TEXT("launch"), FString::Printf(
            TEXT("run1_to100=%.4f run2_to100=%.4f delta=%.5f peak_kph=%.2f tc=%.3f stage=%d active=%d"),
            L1.To100, L2.To100, FMath::Abs(L1.To100 - L2.To100), L1.PeakKph, L1.MaxTcCut, L1.FinalLaunchStage, L1.bLaunchActivated));
        TestTrue(TEXT("Launch run valid"), L1.bValid && L2.bValid);
        TestTrue(TEXT("Launch control activates"), L1.bLaunchActivated);
        TestTrue(TEXT("Launch 0-100 repeats within 0.02 s"), L1.To100 > 1.0 && L1.To100 < 5.
            && FMath::Abs(L1.To100 - L2.To100) < .02);
        TestTrue(TEXT("Launch repeats deterministically"), L1.Digest == L2.Digest);
        // Unarmed (Off) reference on the same dry surface.
        FRigConfig Off = Launch;
        Off.bLaunchArmed = false;
        Off.Drivetrain = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig(TourDrivetrain::EDriveMode::Off);
        const FRigMetrics O = RunStraight(Off);
        Print(TEXT("launch"), FString::Printf(TEXT("unassisted_to100=%.4f launch_to100=%.4f"), O.To100, L1.To100));
        TestTrue(TEXT("Launch ramp is at least as quick as unassisted minus slip tolerance"),
            L1.To100 > O.To100 - .05 && L1.To100 < O.To100 + .8);
        // Abort on low grip.
        FRigConfig Abort = Launch;
        Abort.GripScale = .45;
        Abort.Drivetrain.Launch.AbortSlipRatio = .18;
        Abort.Drivetrain.Launch.AbortSeconds = .05;
        const FRigMetrics A = RunStraight(Abort);
        Print(TEXT("launch"), FString::Printf(TEXT("low_grip aborted=%d activated=%d tc=%.3f to100=%.4f"),
            A.bLaunchAborted, A.bLaunchActivated, A.MaxTcCut, A.To100));
        TestTrue(TEXT("Launch aborts on sustained low grip"), A.bLaunchAborted && A.bValid);
        TestTrue(TEXT("Low-grip TC still intervenes"), A.MaxTcCut > 0.);
    }

    // ---- 4. Rich GT aero map with suspension attitude ----------------------
    {
        FRigConfig BaseCfg;
        BaseCfg.Hz = 120.;
        BaseCfg.DurationS = 92.;
        BaseCfg.Drivetrain = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig(TourDrivetrain::EDriveMode::Off);
        FRigConfig GT = BaseCfg;
        GT.Aero = TourAero::FAeroMap::GTRoadCar();
        GT.bUseAeroAttitude = true;
        TArray<FRigSample> TraceBase, TraceGT;
        BaseCfg.bRecordTrace = true;
        GT.bRecordTrace = true;
        const FRigMetrics MBase = RunStraight(BaseCfg, &TraceBase);
        const FRigMetrics MGT = RunStraight(GT, &TraceGT);
        Print(TEXT("aero"), FString::Printf(
            TEXT("prod t400=%.4f trap=%.3f peak=%.3f down300=%.1f | gt t400=%.4f trap=%.3f peak=%.3f down300=%.1f downmax=%.1f min_ride=%.4f"),
            MBase.Time400, MBase.TrapKph, MBase.PeakKph,
            MBase.MaxDownN, MGT.Time400, MGT.TrapKph, MGT.PeakKph, MGT.MaxDownN, MGT.MaxDownN, MGT.MinRideM));
        TestTrue(TEXT("GT aero rig run is valid and finite"), MGT.bValid && MGT.bFinite && MGT.bStopped);
        TestTrue(TEXT("GT aero keeps straight-line calibration"),
            FMath::Abs(MGT.Time400 - MBase.Time400) < .03 && FMath::Abs(MGT.PeakKph - MBase.PeakKph) < .5);
        // At 300 km/h the ground-effect map loads the car beyond the level reference.
        double DownRatio = 0.;
        for (int32 I = 0; I < TraceGT.Num(); ++I)
        {
            if (TraceGT[I].Vx > 300. / 3.6 && TraceGT[I].Vx < 302. / 3.6 && TraceGT[I].DownN > 0.)
            {
                DownRatio = TraceGT[I].DownN / FMath::Max(1., TourUltra::Downforce(TraceGT[I].Vx));
                break;
            }
        }
        Print(TEXT("aero"), FString::Printf(TEXT("gt_downforce_ratio_at_300=%.4f"), DownRatio));
        TestTrue(TEXT("GT map ground effect changes downforce at speed"), DownRatio > 1.03 && DownRatio < 1.3);
    }

    // ---- 5. Performance cost per step --------------------------------------
    {
        FDrivetrainConfig D = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig(TourDrivetrain::EDriveMode::Off);
        FDrivetrainState S;
        TourDrivetrain::Reset(S, D, .96);
        TourDrivetrain::FDrivetrainInput In;
        In.Dt = 1. / 120.;
        In.Pedal = 1.;
        In.VehicleSpeedMps = 40.;
        for (int32 I = 0; I < 4; ++I)
        {
            In.Wheel[I].SpeedMps = 40.;
            In.Wheel[I].LoadN = I < 2 ? 4800. : 6200.;
            In.Wheel[I].bAsphalt = true;
            In.Wheel[I].MeanGripN = -1.;
        }
        TourAero::FAeroState AeroState = TourAero::LevelState(40., TourAero::FAeroMap::GTRoadCar());
        volatile double Sink = 0.;
        const int32 Warmup = 200;
        const int32 Iterations = 10000;
        for (int32 K = 0; K < Warmup; ++K)
        {
            const auto O = TourDrivetrain::Step(S, D, In);
            Sink += TourAero::Evaluate(AeroState, TourAero::FAeroMap::GTRoadCar()).DragN + O.DriveForceN;
        }
        const double T0 = FPlatformTime::Seconds();
        for (int32 K = 0; K < Iterations; ++K)
        {
            const auto O = TourDrivetrain::Step(S, D, In);
            const auto A = TourAero::Evaluate(AeroState, TourAero::FAeroMap::GTRoadCar());
            Sink += O.DriveForceN + O.DcW + A.DragN + A.DownforceN;
        }
        const double Us = (FPlatformTime::Seconds() - T0) * 1.e6 / Iterations;
        TourUltra::FBattery Pack;
        TourUltra::FContact Contacts[4];
        for (int32 I = 0; I < 4; ++I)
            Contacts[I] = {I < 2 ? 4800. : 6200., 40., 0., true, 1., -1.};
        const double P0 = FPlatformTime::Seconds();
        for (int32 K = 0; K < Iterations; ++K)
        {
            const auto P = TourUltra::Step(Contacts, 40., 1., 0., Pack, 1. / 120.);
            Sink += P.DriveN;
        }
        const double BaseUs = (FPlatformTime::Seconds() - P0) * 1.e6 / Iterations;
        Print(TEXT("perf"), FString::Printf(TEXT("drivetrain_plus_aero_us_per_step=%.3f production_step_us=%.3f ratio=%.2f"),
            Us, BaseUs, Us / FMath::Max(1.e-6, BaseUs)));
        TestTrue(TEXT("Drivetrain plus aero step cost is small"), Us < 500. && BaseUs < 500.);
        TestTrue(TEXT("Performance sink is finite"), FMath::IsFinite((double)Sink));
    }
    return true;
}
#endif
