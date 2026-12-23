#pragma once
#include "CoreMinimal.h"
#include "TourDrivetrain.h"
#include "TourAero.h"

// Deterministic pure-physics straight-line rig for the drivetrain and aero
// modules. Mirrors the production straight path: TourVehicle corner loads and
// anti-roll, single rigid body with heave/pitch (semi-implicit Euler, 0.68/s
// angular damping, same pitch inertia as the Chaos box) and one force
// application per outer step. Used by tests, the benchmark harness and the
// before/after calibration evidence.
namespace TourDrivetrainAeroRig
{
struct FRigConfig
{
    double Hz = 120.;
    double DurationS = 92.;
    TourAero::FAeroMap Aero = TourAero::FAeroMap::Production();
    TourDrivetrain::FDrivetrainConfig Drivetrain = TourDrivetrain::FDrivetrainConfig::MakeUltraConfig();
    double InitialSoc = .96;
    bool bLaunchArmed = false;
    double GripScale = 1.;
    // Production straight schedule: settle, full throttle [2,62), coast, brake at 72.
    double DriveStartS = 2.;
    double DriveEndS = 62.;
    double BrakeStartS = 72.;
    bool bBrakeEnabled = true;
    double FixedPedal = -1.; // >= 0 overrides schedule after DriveStartS
    double FixedBrake = -1.; // >= 0 overrides schedule after BrakeStartS
    double StartHeightM = .51;
    double AeroRefRideFrontM = .10;
    double AeroRefRideRearM = .10;
    bool bUseAeroAttitude = false; // false = production-like level-running reference heights
    bool bRecordTrace = false;
};

struct FRigSample
{
    double Time = 0.;
    double X = 0., Z = 0., Vx = 0., Vz = 0., Theta = 0., Ax = 0.;
    double Pedal = 0., Brake = 0.;
    double DriveN = 0., BrakeN = 0., RegenN = 0., RollingN = 0.;
    double DragN = 0., DownN = 0., FrontDownN = 0., RearDownN = 0.;
    double TotalLoadN = 0., FrontLoadN = 0.;
    double Soc = 0., DcW = 0., RegenW = 0., LimitW = 0.;
    double Gear = 1., ShiftCut = 1., TcCut = 0., LaunchScale = 1.;
    double MaxTravelM = 0.;
    double YawMomentNm = 0.;
};

struct FRigMetrics
{
    double Hz = 0., Duration = 0.;
    double To100 = 0., To200 = 0., To300 = 0., To350 = 0.;
    double Time400 = 0., TrapKph = 0., PeakKph = 0., TerminalKph = 0.;
    double Brake100 = 0., Brake200 = 0., StopDistance = 0.;
    double Coast10Kph = 0., Coast10M = 0., Coast350_320S = 0.;
    double PeakDcW = 0., PeakRegenW = 0., EndSoc = 0.;
    double DischargedJ = 0., RecoveredJ = 0., NetDcJ = 0.;
    double MaxPitchDeg = 0., MinRideM = 1.e9, MaxDownN = 0., MaxDragN = 0.;
    double DriveStartS = 0., StopTimeS = 0.;
    double MaxTcCut = 0., MaxLaunchScale = 1.;
    int32 GearShifts = 0, MaxGear = 1, FinalLaunchStage = 0;
    bool bLaunchActivated = false, bLaunchAborted = false;
    bool bStopped = false, bValid = true, bFinite = true;
    uint64 Digest = 1469598103934665603ull;
};

// Runs the rig. The optional trace receives one sample per outer step (only
// filled when Config.bRecordTrace is true) for telemetry CSV / coast-down checks.
FRigMetrics RunStraight(const FRigConfig& Config, TArray<FRigSample>* Trace = nullptr);

// Machine-readable telemetry text helpers (CSV header/row) for tools.
FString TraceCsvHeader();
FString TraceCsvRow(const FRigSample& Sample);
}
