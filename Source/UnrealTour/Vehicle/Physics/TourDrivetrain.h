#pragma once
#include "CoreMinimal.h"

// Slimmed production differential & drive-mode contract (Physics 2.0 Wave 1).
//
// Production powertrain stepping (GT3 ICE 6-speed sequential + elastic driveshaft
// and SU7 Ultra tri-motor EV + battery burst/regen) lives in UltraDrive.{h,cpp}.
// This module owns only the live differential torque splitter (`Split`) used by
// FIA GT3 Drexler mechanical LSDs, plus the shared `EDriveMode` / `Preset()` /
// `FAssistHandshake` contract consumed by `TourAssists`.
//
// Pure calculations, SI units unless suffixed, deterministic, zero allocations,
// zero world/UObject dependencies. Positive yaw moment turns right (UE +Yaw).
namespace TourDrivetrain
{
namespace Constants
{
    inline constexpr double EpsilonTiny = 1.e-9;                    // dimensionless, [Tuned] numerical equality guard
    inline constexpr double EpsilonSmall = 1.e-6;                   // dimensionless, [Tuned] lock-speed denominator guard
    inline constexpr double EpsilonSpoolSum = 1.e-12;               // N*m, [Tuned] locked-spool total capacity guard
    inline constexpr double MinWheelRadiusM = .05;                  // m, [Estimated] minimum physical rolling radius clamp
    inline constexpr double MinHalfTrackM = .05;                    // m, [Estimated] minimum physical half-track clamp
    inline constexpr double DefaultHalfTrackM = .85;                // m, [Real] SU7 Ultra nominal half-track (1.70 m track)

    // Drive-mode assist defaults shared with TourAssists::FConfig::ForMode
    inline constexpr double DefaultThrottleMapMin = .4;             // dimensionless, [Tuned] linear-to-progressive pedal floor
    inline constexpr double DefaultTcTargetSlipRatio = .10;         // dimensionless, [Real/Tuned] nominal peak slip ratio target
    inline constexpr double DefaultLaunchRampS = .6;                // s, [Tuned] launch torque ramp duration
    inline constexpr double DefaultLaunchInitialScale = .7;         // dimensionless, [Tuned] launch initial torque multiplier
    inline constexpr double DefaultLaunchTargetSlip = .11;          // dimensionless, [Tuned] launch target longitudinal slip
    inline constexpr double DefaultLaunchAbortSlip = .35;           // dimensionless, [Tuned] excessive wheelspin abort threshold
}

enum class EDriveMode : uint8 { Comfort = 0, Sport = 1, Race = 2, Wet = 3, Off = 4 };

// ----------------------------------------------------------------------------
// Differential: open, clutch LSD (preload + power/coast ramps + viscous +
// opt-in C^infinity tanh engagement for FIA GT3 Drexler LSD), locked/spool,
// and torque-vectoring split.
// ----------------------------------------------------------------------------
struct FDifferentialConfig
{
    enum class EMode : uint8 { Open = 0, Lsd = 1, Locked = 2, Vectoring = 3 };
    EMode Mode = EMode::Open;
    double PreloadNm = 0.;
    double PowerLock = 0.;             // ramp fraction of input torque on drive
    double CoastLock = 0.;             // ramp fraction of input torque on coast
    double LockingTorqueCapNm = 0.;    // 0 = unlimited
    double ViscousNmPerRadPerSec = 0.;
    double VectorBias = 0.;            // baseline left bias as fraction of total torque
    double LockSpeedRefRadPerSec = 1.; // speed difference at which viscous/lock saturates
    // Physics 1.2 Pillar 2A: opt-in C^infinity tanh engagement for FIA GT3 Drexler
    // multi-plate LSD (false by default -> 0 ULP parity for SU7 EV & legacy tests).
    bool bSmoothEngagementTanh = false;
};

struct FDifferentialState
{
    double LockTorqueNm = 0.;
    double SpeedDiffRad = 0.;
    double YawMomentNm = 0.;
};

struct FDifferentialOutput
{
    double TorqueLeftNm = 0., TorqueRightNm = 0.;
    double LockTorqueNm = 0.;
    double YawMomentNm = 0.;
    bool bCapped = false;
};

// Splits total wheel-side axle torque between left and right wheels. Capacities
// are per-wheel torque magnitudes (Nm). Locking torque always opposes the speed
// difference (faster wheel loses torque, slower wheel gains). Positive yaw
// moment request adds left torque / removes right torque (right turn).
FDifferentialOutput Split(const FDifferentialConfig& Config, FDifferentialState* State,
    double TotalTorqueNm, double SpeedLeftRadPerSec, double SpeedRightRadPerSec,
    double CapacityLeftNm, double CapacityRightNm, double RadiusM,
    double YawMomentRequestNm = 0., double HalfTrackM = Constants::DefaultHalfTrackM);

// ----------------------------------------------------------------------------
// Assist handshake & drive-mode presets (consumed by TourAssists).
// ----------------------------------------------------------------------------
struct FAssistHandshake
{
    double DriveCut[4] = { 0., 0., 0., 0. }; // per-wheel torque cut fraction [0,1]
    double LaunchScale = 1.;                 // additional global drive scale
    double YawMomentRequestNm = 0.;          // positive = right-turn yaw moment
    double BrakeDeltaNm[4] = { 0., 0., 0., 0. }; // brake-based ESC/vectoring
    double RegenScale = 1.;                  // scales available regen [0,1]
};

struct FDriveModeConfig
{
    EDriveMode Mode = EDriveMode::Off;
    double ThrottleMapMin = Constants::DefaultThrottleMapMin;
    double TorqueScale = 1.;
    double RegenStrength = 1.;
    bool bLaunchEnabled = false;
    double TcLevel = 0.;
    double TcTargetSlipRatio = Constants::DefaultTcTargetSlipRatio;
    double VectorLevel = 0.;
    double LaunchRampSeconds = Constants::DefaultLaunchRampS;
    double LaunchInitialScale = Constants::DefaultLaunchInitialScale;
    double LaunchTargetSlipRatio = Constants::DefaultLaunchTargetSlip;
    double LaunchAbortSlipRatio = Constants::DefaultLaunchAbortSlip;
    FDifferentialConfig::EMode FrontDiffMode = FDifferentialConfig::EMode::Open;
    FDifferentialConfig::EMode RearDiffMode = FDifferentialConfig::EMode::Open;
};

FDriveModeConfig Preset(EDriveMode Mode);
}
