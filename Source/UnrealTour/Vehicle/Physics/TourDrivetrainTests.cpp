#include "TourDrivetrain.h"
#include "TourAssists.h"
#include "UltraDrive.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// ============================================================================
// UnrealTour.Drive.Drivetrain
// Verifies production TourUltra EV motor curves, battery burst/regen limits,
// and TourDrivetrain::Preset(EDriveMode) ordering after Physics 2.0 Wave 1
// removed the unused duplicate drivetrain simulator.
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDrivetrainTest, "UnrealTour.Drive.Drivetrain",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDrivetrainTest::RunTest(const FString&)
{
    using namespace TourDrivetrain;

    // 1. Production SU7 Ultra motor curves & combined peak power.
    {
        const double CombinedPeakW = TourUltra::FrontMotor.PeakW + 2. * TourUltra::RearMotor.PeakW;
        TestEqual(TEXT("SU7 Ultra combined peak power is 1138 kW"), CombinedPeakW, 1138000., 1e-6);
        TestTrue(TEXT("Front motor stall torque and redline cutoff"),
            TourUltra::FrontMotor.TorqueNm(0.) == TourUltra::FrontMotor.StallNm &&
            TourUltra::FrontMotor.TorqueNm(TourUltra::FrontMotor.MaxRpm) == 0.);
        TestTrue(TEXT("Rear motor stall torque and redline cutoff"),
            TourUltra::RearMotor.TorqueNm(0.) == TourUltra::RearMotor.StallNm &&
            TourUltra::RearMotor.TorqueNm(TourUltra::RearMotor.MaxRpm) == 0.);
    }

    // 2. Production TourUltra::Step power budget, SOC accounting & determinism.
    {
        TourUltra::FContact C[4];
        for (int32 I = 0; I < 4; ++I)
        {
            C[I] = { I < 2 ? 4800. : 6200., 40., 0., true, 1., -1. };
        }
        TourUltra::FBattery P1, P2;
        TourUltra::FOutput O1, O2;
        for (int32 K = 0; K < 120; ++K)
        {
            O1 = TourUltra::Step(C, 40., 1., 0., P1, 1. / 120.);
            O2 = TourUltra::Step(C, 40., 1., 0., P2, 1. / 120.);
        }
        TestTrue(TEXT("Production drive step is bit-deterministic"),
            O1.DriveN == O2.DriveN && P1.Soc == P2.Soc && O1.DCWatts == O2.DCWatts);
        TestTrue(TEXT("Production DC power stays within peak battery ceiling"),
            O1.DCWatts > 0. && O1.DCWatts <= TourUltra::FSpec::PeakW + 1.);
        TestTrue(TEXT("Battery SOC decreases monotonically under full throttle"),
            P1.Soc < 0.96 && P1.Soc > 0.90);
    }

    // 3. Drive-mode preset contract consumed by TourAssists.
    {
        const FDriveModeConfig Race = Preset(EDriveMode::Race);
        const FDriveModeConfig Sport = Preset(EDriveMode::Sport);
        const FDriveModeConfig Comfort = Preset(EDriveMode::Comfort);
        const FDriveModeConfig Wet = Preset(EDriveMode::Wet);
        const FDriveModeConfig Off = Preset(EDriveMode::Off);
        TestTrue(TEXT("TC authority increases from Off -> Race -> Sport -> Comfort -> Wet"),
            Off.TcLevel == 0. && Race.TcLevel > 0. && Race.TcLevel < Sport.TcLevel &&
            Sport.TcLevel < Comfort.TcLevel && Comfort.TcLevel < Wet.TcLevel);
        TestTrue(TEXT("Target slip tightens in Wet and opens in Race"),
            Wet.TcTargetSlipRatio < Comfort.TcTargetSlipRatio &&
            Comfort.TcTargetSlipRatio < Sport.TcTargetSlipRatio &&
            Sport.TcTargetSlipRatio < Race.TcTargetSlipRatio);
        TestTrue(TEXT("Wet mode reduces torque and regen strength"),
            Wet.TorqueScale < 1. && Wet.RegenStrength < Comfort.RegenStrength && !Wet.bLaunchEnabled);
        TestTrue(TEXT("Off mode is completely unassisted"),
            Off.TcLevel == 0. && Off.VectorLevel == 0. && !Off.bLaunchEnabled &&
            Off.RearDiffMode == FDifferentialConfig::EMode::Open);
    }
    return true;
}

// ============================================================================
// UnrealTour.Drive.GearboxDifferential
// Verifies production TourDrivetrain::Split across all 4 differential modes
// (Open, Clutch LSD linear + C^infinity tanh, Locked spool, Vectoring).
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGearboxDifferentialTest, "UnrealTour.Drive.GearboxDifferential",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGearboxDifferentialTest::RunTest(const FString&)
{
    using namespace TourDrivetrain;
    const double R = 0.34;
    const double HalfTrack = 0.80;

    // 1. Open differential: equal torque capped by weaker wheel.
    {
        FDifferentialConfig Cfg;
        Cfg.Mode = FDifferentialConfig::EMode::Open;
        FDifferentialState St;
        const auto Out = Split(Cfg, &St, 1200., 90., 80., 300., 1200., R, 0., HalfTrack);
        TestEqual(TEXT("Open diff limits both wheels to lower grip wheel"), Out.TorqueLeftNm, 300., 1e-6);
        TestEqual(TEXT("Open diff outputs equal right torque"), Out.TorqueRightNm, 300., 1e-6);
        TestTrue(TEXT("Open diff reports capped and zero yaw moment"), Out.bCapped && FMath::Abs(Out.YawMomentNm) < 1e-9);
    }

    // 2. Clutch LSD: preload + power/coast ramps + viscous + tanh smoothing + cap.
    {
        FDifferentialConfig Lsd;
        Lsd.Mode = FDifferentialConfig::EMode::Lsd;
        Lsd.PreloadNm = 80.;
        Lsd.PowerLock = 0.45;
        Lsd.CoastLock = 0.25;
        Lsd.ViscousNmPerRadPerSec = 10.;
        Lsd.LockingTorqueCapNm = 900.;
        Lsd.LockSpeedRefRadPerSec = 2.0;

        // Left wheel spinning faster -> left loses torque, right gains torque.
        FDifferentialState St;
        const auto DriveOut = Split(Lsd, &St, 1600., 86., 80., 3000., 3000., R, 0., HalfTrack);
        TestTrue(TEXT("LSD opposes wheel speed difference"),
            DriveOut.TorqueRightNm > DriveOut.TorqueLeftNm &&
            FMath::Abs(DriveOut.TorqueLeftNm + DriveOut.TorqueRightNm - 1600.) < 1e-6);
        TestTrue(TEXT("LSD updates state lock torque and speed diff"),
            St.LockTorqueNm > 0. && FMath::Abs(St.SpeedDiffRad - 6.0) < 1e-9);

        // Power ramp exceeds coast ramp at identical torque magnitude.
        const auto CoastOut = Split(Lsd, nullptr, -1600., 86., 80., 3000., 3000., R, 0., HalfTrack);
        TestTrue(TEXT("Power lock exceeds coast lock"), DriveOut.LockTorqueNm > CoastOut.LockTorqueNm);

        // Locking torque respects cap.
        const auto Capped = Split(Lsd, nullptr, 5000., 120., 80., 8000., 8000., R, 0., HalfTrack);
        TestTrue(TEXT("LSD respects LockingTorqueCapNm"), Capped.LockTorqueNm <= Lsd.LockingTorqueCapNm + 1e-6);

        // Smooth tanh engagement is odd-symmetric and smooth across zero speed diff.
        Lsd.bSmoothEngagementTanh = true;
        const auto Pos = Split(Lsd, nullptr, 1000., 81.5, 80.0, 3000., 3000., R, 0., HalfTrack);
        const auto Neg = Split(Lsd, nullptr, 1000., 80.0, 81.5, 3000., 3000., R, 0., HalfTrack);
        TestEqual(TEXT("Tanh LSD is strictly anti-symmetric"), Pos.YawMomentNm, -Neg.YawMomentNm, 1e-9);
        TestTrue(TEXT("Tanh LSD produces strictly bounded smooth lock"), Pos.LockTorqueNm > 0. && Pos.LockTorqueNm < 600.);
    }

    // 3. Locked spool: distributes torque by available capacity.
    {
        FDifferentialConfig Spool;
        Spool.Mode = FDifferentialConfig::EMode::Locked;
        const auto Out = Split(Spool, nullptr, 1000., 85., 80., 400., 1600., R, 0., HalfTrack);
        TestEqual(TEXT("Spool conserves total axle torque"), Out.TorqueLeftNm + Out.TorqueRightNm, 1000., 1e-6);
        TestTrue(TEXT("Spool sends more torque to higher-grip wheel"), Out.TorqueRightNm > Out.TorqueLeftNm * 3.5);
    }

    // 4. Torque vectoring: positive yaw request increases left wheel torque.
    {
        FDifferentialConfig Tv;
        Tv.Mode = FDifferentialConfig::EMode::Vectoring;
        const auto Out = Split(Tv, nullptr, 1000., 80., 80., 3000., 3000., R, 600., HalfTrack);
        TestEqual(TEXT("Vectoring conserves total torque"), Out.TorqueLeftNm + Out.TorqueRightNm, 1000., 1e-6);
        TestTrue(TEXT("Positive yaw request adds left torque and positive yaw moment"),
            Out.TorqueLeftNm > Out.TorqueRightNm && FMath::Abs(Out.YawMomentNm - 600.) < 1e-6);
    }

    // 5. Non-finite inputs fail safely to finite zero outputs.
    {
        const double NaN = std::numeric_limits<double>::quiet_NaN();
        FDifferentialConfig Lsd;
        Lsd.Mode = FDifferentialConfig::EMode::Lsd;
        const auto Bad = Split(Lsd, nullptr, NaN, 80., 80., 3000., 3000., R, 0., HalfTrack);
        TestTrue(TEXT("Non-finite diff input yields finite zero output"),
            Bad.TorqueLeftNm == 0. && Bad.TorqueRightNm == 0. && Bad.YawMomentNm == 0.);
    }
    return true;
}

// ============================================================================
// UnrealTour.Drive.TractionLaunch
// Verifies production TourAssists TC/launch/handshake contract directly.
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTractionLaunchTest, "UnrealTour.Drive.TractionLaunch",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTractionLaunchTest::RunTest(const FString&)
{
    TourAssists::FConfig Cfg = TourAssists::FConfig::ForMode(TourDrivetrain::EDriveMode::Race);
    TourAssists::FState St;
    St.Reset();

    TourAssists::FInput In;
    In.SpeedMps = 20.;
    In.Throttle = 1.;
    In.Brake = 0.;
    In.Dt = 1. / 120.;
    for (int32 I = 0; I < 4; ++I)
    {
        In.WheelSlipRatio[I] = 0.25;
        In.WheelGripN[I] = 5000.;
    }

    TourAssists::FOutput Out;
    for (int32 K = 0; K < 20; ++K)
    {
        Out = TourAssists::Step(St, Cfg, In);
    }
    const TourDrivetrain::FAssistHandshake H = Out.ToHandshake();
    TestTrue(TEXT("Production TC cuts torque on excessive slip"), Out.bTcActive && Out.TcCut > 0.05);
    TestEqual(TEXT("Handshake carries per-wheel drive cut cleanly"), H.DriveCut[2], Out.DriveCut[2], 1e-12);
    TestEqual(TEXT("Handshake carries launch scale cleanly"), H.LaunchScale, Out.LaunchScale, 1e-12);
    return true;
}
#endif
