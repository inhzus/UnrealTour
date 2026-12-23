#pragma once
#include "CoreMinimal.h"
#include "UltraDrive.h"

// Drivetrain, differential, gearbox, regen, battery and launch/traction module
// for the UnrealTour GT-grade physics overhaul. Pure calculations, SI unless
// suffixed, deterministic, no world/UObject access.
//
// The calibrated SU7 Ultra configuration (`FDrivetrainConfig::MakeUltraConfig()
// with EDriveMode::Off`) mirrors the production `TourUltra::Step` allocation:
// three motors (one front through an open differential, two independent rear),
// single-speed reductions 7.5 / 9.5, identical battery burst model and identical
// regen blending. The generalized features (multi-speed gearbox with shift cut
// and rev-match, LSD/locked/vectoring differentials, TC/launch, mode presets)
// are opt-in through configuration, so production behaviour stays exact.
//
// Sign conventions: wheel indices 0=FL, 1=FR, 2=RL, 3=RR. Positive drive
// torque/force accelerates forward. BrakeForceN is the driver's total braking
// request at the contact (friction + regen); RegenForceN is the subset
// recovered electrically. Positive yaw moment turns right (UE +Yaw).
namespace TourDrivetrain
{
using TourUltra::FSpec;

enum class EDriveMode : uint8 { Comfort = 0, Sport = 1, Race = 2, Wet = 3, Off = 4 };

enum class EDrivePhase : uint8 { Coast = 0, Drive = 1, Regen = 2, Brake = 3 };

// ----------------------------------------------------------------------------
// Torque curve: multi-point table with monotone cubic (PCHIP) interpolation,
// or the exact calibrated Ultra motor wrapper.
// ----------------------------------------------------------------------------
struct FTorquePoint
{
    double Rpm = 0.;
    double TorqueNm = 0.;
};

struct FTorqueCurve
{
    TArray<FTorquePoint> Points; // ascending rpm, used when !bUltraMotor
    TArray<double> Slopes;       // PCHIP slopes, rebuilt from Points
    double PeakW = 0.;
    bool bUltraMotor = false;
    TourUltra::FMotor UltraMotor{};
    double RpmLimit = 0.;        // hard limiter; 0 = curve natural end

    static FTorqueCurve FromUltraMotor(const TourUltra::FMotor& Motor);
    static FTorqueCurve FromPoints(const TArray<FTorquePoint>& InPoints, double HardRpmLimit = 0.);

    void Rebuild();
    bool IsValid() const;
    double TorqueAt(double Rpm) const; // non-negative magnitude at |Rpm|
    double PowerAt(double Rpm) const;  // W, torque * omega
    double MaxTorqueNm() const;
    double RedlineRpm() const;
    double BaseRpm() const;            // end of the constant-torque region
};

// ----------------------------------------------------------------------------
// Gearbox and shift state machine.
// ----------------------------------------------------------------------------
struct FGearboxConfig
{
    TArray<double> Ratios;          // forward gear ratios; empty -> single speed 1.0
    double FinalDrive = 1.;
    bool bAuto = true;
    double UpRpm = 1.e9;            // auto upshift threshold
    double DownRpm = 0.;            // auto downshift threshold
    double UpShiftMinThrottle = .15;
    double DownShiftMaxThrottle = 1.01;
    double MinShiftIntervalSeconds = .15;
    double ShiftCutSeconds = 0.;    // torque interrupt before engagement
    double CutTorqueScale = 0.;     // torque multiplier during cut (0 = full cut)
    double EngageSeconds = 0.;      // re-engagement ramp after cut
    double EngageStartScale = .35;
    double RevMatchSeconds = 0.;    // downshift blip window
    double RevMatchTorqueNm = 0.;   // max blip torque
    double RevMatchGainNmPerRpm = 0.;
    double RevMatchTargetRatio = .92; // fraction of post-shift rpm matched by the blip
    double ReverseRatio = 0.;       // 0 = no reverse gear

    int32 NumGears() const { return FMath::Max(1, Ratios.Num()); }
    double RatioForGear(int32 Gear) const;
};

struct FShiftState
{
    int32 Gear = 1;              // 1-based forward gear
    int32 PendingGear = 0;
    bool bShiftPending = false;
    double CutRemaining = 0.;
    double EngageRemaining = 0.;
    double BlipRemaining = 0.;
    double BlipTorqueNm = 0.;
    double TorqueScale = 1.;
    double SinceShift = 1.e9;
    double SinceShiftStart = 1.e9;
    int32 ShiftCount = 0;
    int32 LastDirection = 0;     // +1 upshift, -1 downshift
    double LastCutSeconds = 0.;  // measured duration of the last completed cut
    void Reset(int32 InitialGear = 1);
};

void RequestShift(FShiftState& State, const FGearboxConfig& Config, int32 TargetGear, double EngineRpm = 0.);
// Advances timers, auto-shift hysteresis and blip torque. Returns the gearbox
// torque scale for this step (0 during a full cut).
double StepGearbox(FShiftState& State, const FGearboxConfig& Config, double EngineRpm,
                   double Throttle, double SpeedMps, double Dt);

// ----------------------------------------------------------------------------
// Differential: open, clutch LSD (preload + power/coast ramps + viscous),
// locked/spool and torque-vectoring split.
// ----------------------------------------------------------------------------
struct FDifferentialConfig
{
    enum class EMode : uint8 { Open = 0, Lsd = 1, Locked = 2, Vectoring = 3 };
    EMode Mode = EMode::Open;
    double PreloadNm = 0.;
    double PowerLock = 0.;            // ramp fraction of input torque on drive
    double CoastLock = 0.;            // ramp fraction of input torque on coast
    double LockingTorqueCapNm = 0.;   // 0 = unlimited
    double ViscousNmPerRadPerSec = 0.;
    double VectorBias = 0.;           // baseline left bias as fraction of total torque
    double LockSpeedRefRadPerSec = 1.; // speed difference at which viscous/lock saturates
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
    double YawMomentRequestNm = 0., double HalfTrackM = .85);

// ----------------------------------------------------------------------------
// Battery / energy budget: exact production burst model by default plus
// configurable derates, thermal coupling and explicit energy accounting.
// ----------------------------------------------------------------------------
struct FEnergyConfig
{
    double UsableJ = FSpec::UsableJ;
    double RatedW = FSpec::RatedW;          // sustainable discharge power
    double PeakW = FSpec::PeakW;            // peak discharge power at high SOC
    double AuxW = FSpec::AuxW;
    double BurstJ = FSpec::BurstJ;          // (PeakW - RatedW) * 15 s excess bucket
    double BurstRecoveryW = 50000.;
    double PeakRegenW = FSpec::PeakRegenW;
    double PeakRegenG = FSpec::PeakRegenG;
    double RegenEfficiency = FSpec::RegenEfficiency;
    double LowSocPeakW = 800000.;           // peak power at <= LowSocStart
    double LowSocStart = .20;
    double LowSocFull = .90;                // linear ramp to PeakW between start/full
    double RegenSocTaper = .04;             // charge acceptance tapers to 0 as SOC->1
    double RegenBlendSpeedMps = 1.4;        // regen fades to 0 below this speed
    double DischargeDerate = 1.;            // static derate multiplier [0,1]
    double ChargeDerate = 1.;               // static charge derate multiplier [0,1]
    // Optional lumped pack thermal model (off by default; calibration unchanged).
    bool bThermalEnabled = false;
    double AmbientC = 25.;
    double PackHeatCapacityJPerK = 900000.;
    double PackCoolWPerK = 45.;
    double ThermalDriveLossFrac = .10;
    double ThermalRegenLossFrac = .20;
    double DerateStartC = 55.;
    double DerateEndC = 75.;
    double DerateMin = .55;
    double RegenDerateStartC = 45.;
    double RegenDerateEndC = 60.;
};

struct FEnergyState
{
    double Soc = .96;
    double BoostJ = FSpec::BurstJ;
    double InitialSoc = .96;
    double NetDcJ = 0.;         // signed cumulative DC energy (discharged - recovered)
    double NetDcComp = 0.;      // Kahan compensation
    double DischargedJ = 0.;
    double DischargedComp = 0.;
    double RecoveredJ = 0.;
    double RecoveredComp = 0.;
    double RegenW = 0.;
    double Derate = 1.;
    double ChargeDerate = 1.;
    double PackTempC = 25.;
};

void ResetEnergy(FEnergyState& State, const FEnergyConfig& Config, double InitialSoc = .96);
// Maximum DC discharge power available for this step length (production model).
double AvailableW(const FEnergyState& State, const FEnergyConfig& Config, double Dt);
// Electrical regen power acceptance at the pack for this step length.
double RegenAcceptanceW(const FEnergyState& State, const FEnergyConfig& Config, double Dt);
// Updates SOC, burst bucket, accounting and optional pack temperature.
void AdvanceEnergy(FEnergyState& State, const FEnergyConfig& Config, double DcWatts,
                   double RegenMechW, double Dt);

// ----------------------------------------------------------------------------
// Traction control, launch control and assist handshake.
// ----------------------------------------------------------------------------
struct FTractionConfig
{
    double Level = 0.;              // 0 = off .. 1 = full authority
    double TargetSlipRatio = .10;
    double ProportionalGain = 3.0;
    double IntegralGain = 8.0;
    double IntegralLimit = 3.0;
    double CutRiseRatePerSec = 16.;
    double CutFallRatePerSec = 6.;
    double MaxCut = .95;
    double MinSpeedMps = .5;
};

struct FTcState
{
    double Cut[4] = {0., 0., 0., 0.};
    double Integral[4] = {0., 0., 0., 0.};
    double SlipEstimate[4] = {0., 0., 0., 0.};
};

struct FLaunchConfig
{
    bool bEnabled = false;
    double RampSeconds = .6;
    double InitialTorqueScale = .7;
    double TargetSlipRatio = .11;
    double MaxSpeedMps = 12.;
    double MinPedal = .9;
    double AbortSlipRatio = .35;
    double AbortSeconds = .08;
};

enum class ELaunchStage : uint8 { Inactive = 0, Ramping = 1, Full = 2, Aborted = 3, Completed = 4 };

struct FLaunchState
{
    bool bActive = false;
    bool bAborted = false;
    double Timer = 0.;
    double AbortTimer = 0.;
    int32 Stage = 0;
    double Scale = 1.;
    void Reset();
};

// Stage 7 assist controllers (lead/helpers) can write into this struct each
// step; the drivetrain applies cuts to drive torque, routes yaw moment to
// torque vectoring and passes brake deltas through to the brake layer.
struct FAssistHandshake
{
    double DriveCut[4] = {0., 0., 0., 0.}; // per-wheel torque cut fraction [0,1]
    double LaunchScale = 1.;               // additional global drive scale
    double YawMomentRequestNm = 0.;        // positive = right-turn yaw moment
    double BrakeDeltaNm[4] = {0., 0., 0., 0.}; // brake-based ESC/vectoring, passthrough
    double RegenScale = 1.;                // scales available regen [0,1]
};

struct FDriveModeConfig
{
    EDriveMode Mode = EDriveMode::Off;
    double ThrottleMapMin = .4;
    double TorqueScale = 1.;
    double RegenStrength = 1.;
    bool bLaunchEnabled = false;
    double TcLevel = 0.;
    double TcTargetSlipRatio = .10;
    double VectorLevel = 0.;
    double LaunchRampSeconds = .6;
    double LaunchInitialScale = .7;
    double LaunchTargetSlipRatio = .11;
    double LaunchAbortSlipRatio = .35;
    FDifferentialConfig::EMode FrontDiffMode = FDifferentialConfig::EMode::Open;
    FDifferentialConfig::EMode RearDiffMode = FDifferentialConfig::EMode::Open;
};

FDriveModeConfig Preset(EDriveMode Mode);

// ----------------------------------------------------------------------------
// Motor units and vehicle drivetrain configuration.
// ----------------------------------------------------------------------------
struct FMotorConfig
{
    FTorqueCurve Curve;
    double FixedReduction = 1.; // motor-to-gearbox fixed reduction (EV: total)
};

struct FMotorUnit
{
    FMotorConfig Motor;
    int32 WheelMask = 0;        // bit i drives wheel i (FL,FR,RL,RR)
    FDifferentialConfig Diff;   // used when the unit drives two wheels
    double ShareOverride = 0.;  // > 0 overrides the nominal power-share budget split
};

struct FDrivetrainConfig
{
    double Mass = FSpec::Mass;
    double WheelRadius = FSpec::Radius;
    double HalfTrackM = .85;
    double Gravity = FSpec::Gravity;
    double GearEfficiency = FSpec::GearEfficiency;
    double InverterEfficiency = FSpec::InverterMotorEfficiency;
    double Crr = FSpec::Crr;
    double PeakSlipRatio = FSpec::PeakSlip;
    double PeakSlipAngleRad = FSpec::PeakAngle;
    double BrakeTorqueFrontNm = 4500.;
    double BrakeTorqueRearNm = 2500.;
    double ReverseSpeedMps = -.1;
    TArray<FMotorUnit> Motors;
    FGearboxConfig Gearbox;
    FEnergyConfig Energy;
    FTractionConfig Traction;
    FLaunchConfig Launch;
    FDriveModeConfig Mode;
    bool bVectorAcrossIndependentAxles = true;

    // Calibrated production SU7 Ultra configuration. EDriveMode::Off is
    // numerically equivalent to the production allocation; other modes apply
    // the assist presets.
    static FDrivetrainConfig MakeUltraConfig(EDriveMode Mode = EDriveMode::Off);
    // Example generalized powertrains for tests and future vehicles.
    static FDrivetrainConfig MakeSingleMotorEV(EDriveMode Mode = EDriveMode::Off);
    static FDrivetrainConfig MakeGT6Speed(EDriveMode Mode = EDriveMode::Off);
};

// Copies a mode preset into Config.Mode and its derived Traction/Launch/Diff
// fields. Calibration uses EDriveMode::Off (all assists neutral).
void ApplyMode(FDrivetrainConfig& Config, EDriveMode Mode);

// ----------------------------------------------------------------------------
// Per-step interface.
// ----------------------------------------------------------------------------
struct FWheelInput
{
    double SpeedMps = 0.;
    double LoadN = 0.;
    double SlipAngleRad = 0.;
    bool bAsphalt = true;
    double GripScale = 1.;
    double MeanGripN = -1.;        // >= 0 overrides the computed grip capacity
    double MeasuredSlipRatio = 0.;
    bool bUseMeasuredSlip = false;
};

struct FDrivetrainInput
{
    FWheelInput Wheel[4];
    double Pedal = 0.;
    double Brake = 0.;
    double VehicleSpeedMps = 0.;
    double Dt = 1. / 120.;
    bool bLaunchArmed = false;
    double YawRateRad = 0.;
    double SteeringRad = 0.;
    double SideslipRad = 0.;
    FAssistHandshake Assist;
};

struct FWheelOutput
{
    double DriveForceN = 0.;
    double DriveTorqueNm = 0.;
    double BrakeForceN = 0.;
    double BrakeTorqueNm = 0.;
    double RegenForceN = 0.;
    double RegenTorqueNm = 0.;
    double RollingForceN = 0.;
    double FxN = 0.;
    double LateralN = 0.;
    double GripN = 0.;
    double CapacityN = 0.;
    double Qx = 0., Qy = 0., CombinedG = 0.;
    double SlipRatio = 0.;
    double SlipDemand = 0.;
    double TreadMps = 0.;
    double OmegaRad = 0.;
    double DriveScale = 1.;
};

struct FMotorOutput
{
    double Rpm = 0.;
    double ShaftTorqueNm = 0.;
    double DriveTorqueNm = 0.;
    double RegenTorqueNm = 0.;
    double BlipTorqueNm = 0.;
    double ShaftPowerW = 0.;
    double DcPowerW = 0.;
    double DriveScale = 1.;
    int32 Gear = 1;
};

struct FDrivetrainOutput
{
    FWheelOutput Wheel[4];
    FMotorOutput Motor[4];
    int32 MotorCount = 0;
    int32 Gear = 1;
    EDrivePhase Phase = EDrivePhase::Coast;
    double ShiftCut = 1.;
    double ShiftBlipNm = 0.;
    double DriveForceN = 0., BrakeForceN = 0., RegenForceN = 0., RollingForceN = 0.;
    double DriveW = 0., RegenW = 0., AuxW = 0., DcW = 0., LimitW = 0.;
    double Soc = 0., BoostJ = 0., Derate = 1.;
    double DischargedJ = 0., RecoveredJ = 0., NetDcJ = 0.;
    double TcCut = 0.;
    double TcCutWheel[4] = {0., 0., 0., 0.};
    double LaunchScale = 1.;
    int32 LaunchStage = 0;
    bool bLaunchActive = false, bLaunchAborted = false;
    double DiffLockTorqueNm[2] = {0., 0.};
    double VectorYawMomentNm = 0.;
    double BrakeDeltaNm[4] = {0., 0., 0., 0.};
    double RegenAcceptanceW = 0.;
};

struct FDrivetrainState
{
    FEnergyState Energy;
    FShiftState Shift;
    FTcState Tc;
    FLaunchState Launch;
    double LastSlipEstimate[4] = {0., 0., 0., 0.};
    bool bInitialized = false;
    void Reset(const FDrivetrainConfig& Config, double InitialSoc = .96);
};

void Reset(FDrivetrainState& State, const FDrivetrainConfig& Config, double InitialSoc = .96);

// Manual / external shift request (applies cut timing from the gearbox config).
void RequestShift(FDrivetrainState& State, const FDrivetrainConfig& Config, int32 TargetGear);

// Deterministic drivetrain step. Consumes wheel/contact state and returns
// per-wheel drive/brake/regen forces, motor state, gear/shift, diff, TC/launch,
// battery energy and telemetry. All outputs are finite for finite inputs.
FDrivetrainOutput Step(FDrivetrainState& State, const FDrivetrainConfig& Config, const FDrivetrainInput& Input);
}
