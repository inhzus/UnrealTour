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

// Physics 1.2 named SI / dimensionless constants for drivetrain, gearbox,
// differential, energy/thermal pack, traction/launch, and drive-mode presets.
namespace Constants
{
    inline constexpr double InfiniteRpmSentinel = 1.e9;             // RPM, [Tuned] non-triggering auto-upshift sentinel
    inline constexpr double InfiniteTimeSentinelS = 1.e9;           // s, [Tuned] initial elapsed-since-shift sentinel
    inline constexpr double RpmToRadS = UE_DOUBLE_PI / 30.;         // (rad/s)/RPM, [Real] exact angular speed conversion
    inline constexpr double RadSToRpm = 30. / UE_DOUBLE_PI;         // RPM/(rad/s), [Real] exact angular speed conversion
    inline constexpr double EpsilonTiny = 1.e-9;                    // dimensionless, [Tuned] numerical division/equality guard
    inline constexpr double EpsilonSmall = 1.e-6;                   // dimensionless, [Tuned] reference speed/slip division guard
    inline constexpr double EpsilonSpoolSum = 1.e-12;               // N*m, [Tuned] locked-spool total capacity guard
    inline constexpr double MinWheelRadiusM = .05;                  // m, [Estimated] minimum physical rolling radius clamp
    inline constexpr double MinHalfTrackM = .05;                    // m, [Estimated] minimum physical half-track clamp
    inline constexpr double DefaultHalfTrackM = .85;                // m, [Real] SU7 Ultra nominal half-track (1.70 m track)
    inline constexpr double DefaultBrakeTorqueFrontNm = 4500.;      // N*m, [Estimated] default front axle brake torque capacity
    inline constexpr double DefaultBrakeTorqueRearNm = 2500.;       // N*m, [Estimated] default rear axle brake torque capacity
    inline constexpr double DefaultReverseSpeedMps = -.1;           // m/s, [Tuned] forward-drive inhibition speed threshold
    inline constexpr double DefaultStepDtS = 1. / 120.;             // s, [Tuned] nominal 120 Hz drivetrain step default

    // Gearbox defaults
    inline constexpr double DefaultUpShiftMinThrottle = .15;        // dimensionless, [Tuned] minimum throttle for auto upshift
    inline constexpr double DefaultDownShiftMaxThrottle = 1.01;     // dimensionless, [Tuned] default unrestricted auto downshift ceiling
    inline constexpr double DefaultMinShiftIntervalS = .15;         // s, [Estimated] minimum interval between consecutive shifts
    inline constexpr double DefaultEngageStartScale = .35;          // dimensionless, [Estimated] initial torque scale after shift cut
    inline constexpr double DefaultRevMatchTargetRatio = .92;       // dimensionless, [Estimated] target post-shift RPM match fraction
    inline constexpr double RevMatchSmoothSpanRpm = 200.;           // RPM, [Tuned] smoothstep ramp span for fixed-torque blip
    inline constexpr double RevMatchFallbackCapNm = 500.;           // N*m, [Estimated] fallback downshift blip torque ceiling

    // Energy / battery defaults
    inline constexpr double DefaultInitialSoc = .96;                // dimensionless, [Real] SU7 Ultra default starting SOC
    inline constexpr double DefaultBurstRecoveryW = 50000.;         // W, [Estimated] burst bucket recharge ceiling
    inline constexpr double DefaultLowSocPeakW = 800000.;           // W, [Estimated] peak discharge power at low-SOC floor
    inline constexpr double DefaultLowSocStart = .20;               // dimensionless, [Estimated] low-SOC derate onset
    inline constexpr double DefaultLowSocFull = .90;                // dimensionless, [Estimated] full peak-power SOC threshold
    inline constexpr double DefaultRegenSocTaper = .04;             // dimensionless, [Estimated] top-of-charge regen taper band
    inline constexpr double DefaultRegenBlendSpeedMps = 1.4;        // m/s, [Estimated] low-speed regen fadeout speed
    inline constexpr double DefaultPackAmbientC = 25.;              // deg C, [Real] standard ambient pack temperature
    inline constexpr double DefaultPackHeatCapacityJPerK = 900000.; // J/K, [Estimated] lumped battery pack heat capacity
    inline constexpr double DefaultPackCoolWPerK = 45.;             // W/K, [Estimated] lumped pack liquid-cooling conductance
    inline constexpr double DefaultThermalDriveLossFrac = .10;      // dimensionless, [Estimated] pack resistive loss fraction under drive
    inline constexpr double DefaultThermalRegenLossFrac = .20;      // dimensionless, [Estimated] pack resistive loss fraction under regen
    inline constexpr double DefaultThermalDerateStartC = 55.;       // deg C, [Real/Estimated] discharge thermal derate onset
    inline constexpr double DefaultThermalDerateEndC = 75.;         // deg C, [Real/Estimated] discharge thermal derate floor temp
    inline constexpr double DefaultThermalDerateMin = .55;          // dimensionless, [Estimated] minimum thermal derate multiplier
    inline constexpr double DefaultRegenDerateStartC = 45.;         // deg C, [Real/Estimated] regen thermal derate onset
    inline constexpr double DefaultRegenDerateEndC = 60.;           // deg C, [Real/Estimated] regen thermal derate floor temp

    // Traction & launch control defaults
    inline constexpr double DefaultTcTargetSlipRatio = .10;         // dimensionless, [Real/Tuned] nominal peak slip ratio target
    inline constexpr double DefaultTcProportionalGain = 3.0;        // dimensionless, [Tuned] reference TC proportional gain
    inline constexpr double DefaultTcIntegralGain = 8.0;            // s^-1, [Tuned] reference TC integral gain
    inline constexpr double DefaultTcIntegralLimit = 3.0;           // dimensionless, [Tuned] reference TC integrator clamp
    inline constexpr double DefaultTcCutRiseRatePerS = 16.;         // s^-1, [Tuned] reference TC cut attack rate
    inline constexpr double DefaultTcCutFallRatePerS = 6.;          // s^-1, [Tuned] reference TC cut release rate
    inline constexpr double DefaultTcMaxCut = .95;                  // dimensionless, [Tuned] reference TC max torque cut
    inline constexpr double DefaultTcMinSpeedMps = .5;              // m/s, [Tuned] minimum speed enabling TC
    inline constexpr double DefaultLaunchRampS = .6;                // s, [Tuned] launch torque ramp duration
    inline constexpr double DefaultLaunchInitialScale = .7;         // dimensionless, [Tuned] launch initial torque multiplier
    inline constexpr double DefaultLaunchTargetSlip = .11;          // dimensionless, [Tuned] launch target longitudinal slip
    inline constexpr double DefaultLaunchMaxSpeedMps = 12.;         // m/s, [Tuned] launch completion speed
    inline constexpr double DefaultLaunchMinPedal = .9;             // dimensionless, [Tuned] minimum throttle arming launch
    inline constexpr double DefaultLaunchAbortSlip = .35;           // dimensionless, [Tuned] excessive wheelspin abort threshold
    inline constexpr double DefaultLaunchAbortS = .08;              // s, [Tuned] sustained wheelspin duration to abort launch
    inline constexpr double DefaultThrottleMapMin = .4;             // dimensionless, [Tuned] linear-to-progressive pedal floor

    // Step solver thresholds
    inline constexpr double WheelDirectionRampSpeedMps = .6;        // m/s, [Tuned] sign regularization speed for brake/rolling
    inline constexpr double LaunchBrakeReleaseMax = .05;            // dimensionless, [Tuned] max brake allowing launch engagement
    inline constexpr double LaunchMinGasContinue = .2;              // dimensionless, [Tuned] min gas keeping active launch engaged
    inline constexpr double TcMinGasThreshold = .02;                // dimensionless, [Tuned] min throttle enabling TC
    inline constexpr double TcMaxBrakeThreshold = .01;              // dimensionless, [Tuned] max brake allowing TC
    inline constexpr double VectorMinGasThreshold = .01;            // dimensionless, [Tuned] min throttle enabling axle TV
    inline constexpr double VectorMaxBrakeThreshold = .01;          // dimensionless, [Tuned] max brake allowing axle TV
    inline constexpr double TcSlipEstimateMin = -2.;                // dimensionless, [Tuned] lower bound on slip estimate
    inline constexpr double TcSlipEstimateMax = 5.;                 // dimensionless, [Tuned] upper bound on slip estimate
    inline constexpr double AssistLaunchScaleMax = 4.;              // dimensionless, [Tuned] upper safety clamp on external launch scale
    inline constexpr double ModeTorqueScaleMax = 2.;                // dimensionless, [Tuned] upper safety clamp on mode torque scale
    inline constexpr double RegenStrengthScaleMax = 2.;             // dimensionless, [Tuned] upper safety clamp on regen scale
    inline constexpr double BisectForceTolN = 1.e-4;                // N, [Tuned] motor allocation bisection convergence tolerance
    inline constexpr int32 BisectMaxIterations = 18;                // count, [Tuned] bisection iterations for motor force allocation
    inline constexpr double BaseRpmPowerThresholdFrac = .99;        // dimensionless, [Tuned] fraction of PeakW defining base RPM
    inline constexpr int32 BaseRpmSearchSteps = 200;                // count, [Tuned] grid resolution for BaseRpm search
}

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
    double UpRpm = Constants::InfiniteRpmSentinel; // auto upshift threshold
    double DownRpm = 0.;            // auto downshift threshold
    double UpShiftMinThrottle = Constants::DefaultUpShiftMinThrottle;
    double DownShiftMaxThrottle = Constants::DefaultDownShiftMaxThrottle;
    double MinShiftIntervalSeconds = Constants::DefaultMinShiftIntervalS;
    double ShiftCutSeconds = 0.;    // torque interrupt before engagement
    double CutTorqueScale = 0.;     // torque multiplier during cut (0 = full cut)
    double EngageSeconds = 0.;      // re-engagement ramp after cut
    double EngageStartScale = Constants::DefaultEngageStartScale;
    double RevMatchSeconds = 0.;    // downshift blip window
    double RevMatchTorqueNm = 0.;   // max blip torque
    double RevMatchGainNmPerRpm = 0.;
    double RevMatchTargetRatio = Constants::DefaultRevMatchTargetRatio; // fraction of post-shift rpm matched by the blip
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
    double SinceShift = Constants::InfiniteTimeSentinelS;
    double SinceShiftStart = Constants::InfiniteTimeSentinelS;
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
    double BurstRecoveryW = Constants::DefaultBurstRecoveryW;
    double PeakRegenW = FSpec::PeakRegenW;
    double PeakRegenG = FSpec::PeakRegenG;
    double RegenEfficiency = FSpec::RegenEfficiency;
    double LowSocPeakW = Constants::DefaultLowSocPeakW;           // peak power at <= LowSocStart
    double LowSocStart = Constants::DefaultLowSocStart;
    double LowSocFull = Constants::DefaultLowSocFull;             // linear ramp to PeakW between start/full
    double RegenSocTaper = Constants::DefaultRegenSocTaper;       // charge acceptance tapers to 0 as SOC->1
    double RegenBlendSpeedMps = Constants::DefaultRegenBlendSpeedMps; // regen fades to 0 below this speed
    double DischargeDerate = 1.;            // static derate multiplier [0,1]
    double ChargeDerate = 1.;               // static charge derate multiplier [0,1]
    // Optional lumped pack thermal model (off by default; calibration unchanged).
    bool bThermalEnabled = false;
    double AmbientC = Constants::DefaultPackAmbientC;
    double PackHeatCapacityJPerK = Constants::DefaultPackHeatCapacityJPerK;
    double PackCoolWPerK = Constants::DefaultPackCoolWPerK;
    double ThermalDriveLossFrac = Constants::DefaultThermalDriveLossFrac;
    double ThermalRegenLossFrac = Constants::DefaultThermalRegenLossFrac;
    double DerateStartC = Constants::DefaultThermalDerateStartC;
    double DerateEndC = Constants::DefaultThermalDerateEndC;
    double DerateMin = Constants::DefaultThermalDerateMin;
    double RegenDerateStartC = Constants::DefaultRegenDerateStartC;
    double RegenDerateEndC = Constants::DefaultRegenDerateEndC;
};

struct FEnergyState
{
    double Soc = Constants::DefaultInitialSoc;
    double BoostJ = FSpec::BurstJ;
    double InitialSoc = Constants::DefaultInitialSoc;
    double NetDcJ = 0.;         // signed cumulative DC energy (discharged - recovered)
    double NetDcComp = 0.;      // Kahan compensation
    double DischargedJ = 0.;
    double DischargedComp = 0.;
    double RecoveredJ = 0.;
    double RecoveredComp = 0.;
    double RegenW = 0.;
    double Derate = 1.;
    double ChargeDerate = 1.;
    double PackTempC = Constants::DefaultPackAmbientC;
};

void ResetEnergy(FEnergyState& State, const FEnergyConfig& Config, double InitialSoc = Constants::DefaultInitialSoc);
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
    double TargetSlipRatio = Constants::DefaultTcTargetSlipRatio;
    double ProportionalGain = Constants::DefaultTcProportionalGain;
    double IntegralGain = Constants::DefaultTcIntegralGain;
    double IntegralLimit = Constants::DefaultTcIntegralLimit;
    double CutRiseRatePerSec = Constants::DefaultTcCutRiseRatePerS;
    double CutFallRatePerSec = Constants::DefaultTcCutFallRatePerS;
    double MaxCut = Constants::DefaultTcMaxCut;
    double MinSpeedMps = Constants::DefaultTcMinSpeedMps;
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
    double RampSeconds = Constants::DefaultLaunchRampS;
    double InitialTorqueScale = Constants::DefaultLaunchInitialScale;
    double TargetSlipRatio = Constants::DefaultLaunchTargetSlip;
    double MaxSpeedMps = Constants::DefaultLaunchMaxSpeedMps;
    double MinPedal = Constants::DefaultLaunchMinPedal;
    double AbortSlipRatio = Constants::DefaultLaunchAbortSlip;
    double AbortSeconds = Constants::DefaultLaunchAbortS;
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
    double HalfTrackM = Constants::DefaultHalfTrackM;
    double Gravity = FSpec::Gravity;
    double GearEfficiency = FSpec::GearEfficiency;
    double InverterEfficiency = FSpec::InverterMotorEfficiency;
    double Crr = FSpec::Crr;
    double PeakSlipRatio = FSpec::PeakSlip;
    double PeakSlipAngleRad = FSpec::PeakAngle;
    double BrakeTorqueFrontNm = Constants::DefaultBrakeTorqueFrontNm;
    double BrakeTorqueRearNm = Constants::DefaultBrakeTorqueRearNm;
    double ReverseSpeedMps = Constants::DefaultReverseSpeedMps;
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
    double Dt = Constants::DefaultStepDtS;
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
    void Reset(const FDrivetrainConfig& Config, double InitialSoc = Constants::DefaultInitialSoc);
};

void Reset(FDrivetrainState& State, const FDrivetrainConfig& Config, double InitialSoc = Constants::DefaultInitialSoc);

// Manual / external shift request (applies cut timing from the gearbox config).
void RequestShift(FDrivetrainState& State, const FDrivetrainConfig& Config, int32 TargetGear);

// Deterministic drivetrain step. Consumes wheel/contact state and returns
// per-wheel drive/brake/regen forces, motor state, gear/shift, diff, TC/launch,
// battery energy and telemetry. All outputs are finite for finite inputs.
FDrivetrainOutput Step(FDrivetrainState& State, const FDrivetrainConfig& Config, const FDrivetrainInput& Input);
}
