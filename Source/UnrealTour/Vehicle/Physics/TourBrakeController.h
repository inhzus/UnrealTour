#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"
#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"

// Per-wheel brake controller for the braking overhaul: progressive pedal map
// and brake assist, EBD dynamic balance, slip-target ABS with cycling, ESC
// brake-delta hooks, handbrake, regen blend and per-corner thermal stepping.
//
// Pure deterministic gameplay physics (SI). One Step call advances the pedal
// state, EBD, ABS and thermal nodes for all four wheels. It is safe to call at
// 30-240 Hz (fixed <= 1/240 s thermal substeps, rate-limited pressure changes,
// exponential/linear pedal ramps) and never allocates.
namespace TourBrakeController
{
    struct FAbsConfig;

    // Named SI / dimensionless constants with engineering provenance for P2 ABS.
    namespace Constants
    {
        // [Real/Estimated] Monotonic Bosch M5 motorsport ABS map scale multipliers
        // applied relative to each vehicle's calibrated BaseTargetSlip/LowSlip/HighSlip
        // (prevents clobbering GT3 0.071 slick targets with SU7 0.100 values):
        // Competition (most permissive dry) > Weak > Default (1.00x calibrated) > Strong (wet/safe).
        inline constexpr double AbsScaleCompetition = 1.18;        // dimensionless, permissive dry-track map
        inline constexpr double AbsScaleWeak = 1.09;               // dimensionless, low-intervention sport map
        inline constexpr double AbsScaleDefault = 1.00;            // dimensionless, calibrated baseline map
        inline constexpr double AbsScaleStrong = 0.86;             // dimensionless, conservative wet/high-stability map
        inline constexpr double AbsMinTargetSlipFloor = 0.035;     // dimensionless, absolute ABS target slip floor
        inline constexpr double AbsMaxTargetSlipCeiling = 0.160;   // dimensionless, absolute ABS target slip ceiling

        // [Real/Estimated] Non-omniscient Bosch M5 wheel-slip & solenoid dynamics
        // (zero CapTorque peeking — regulated purely from tone-ring wheel speed, slip & decel):
        inline constexpr double AbsSensorPeriodDefaultS = 0.0025;  // s (400 Hz), Bosch M5 active Hall-effect internal cadence
        inline constexpr double AbsSensorClockResolutionS = 0.0001;// s (10 kHz), Hall-effect tooth-period timer capture resolution
        inline constexpr double AbsSensorMinQuantMps = 0.02;       // m/s, minimum quantized wheel-speed step
        inline constexpr double AbsSensorMaxQuantMps = 0.25;       // m/s, maximum quantized wheel-speed step at high speed
        inline constexpr double AbsSlipFilterTauS = 0.004;         // s (4 ms), fast wheel-slip low-pass filter tau
        inline constexpr double AbsSlipRateLeadS = 0.012;          // s (12 ms), phase-lead derivative horizon (lambda + tau*dlambda/dt)
        inline constexpr double AbsDumpWheelDecelMps2 = 24.0;      // m/s^2 (~2.45 g), wheel circumferential decel dump trigger
        inline constexpr double AbsMaxDumpRateMult = 1.45;         // dimensionless, bounded solenoid dump rate multiplier (prevents deep 50% initial bite hole)
        inline constexpr double AbsMaxSingleStepDump = 0.22;       // dimensionless, coarse-Dt (30 Hz) single-step dump stability cap
        inline constexpr double AbsMinActiveSpeedMps = 1.1;        // m/s (~4.0 km/h), Bosch M5 low-speed ABS cutout below 1.5 m/s lockup detector
        inline constexpr double AbsHoldGainPerSlip = 1.15;         // dimensionless, light proportional trim inside Hold band (preserves Bosch M5 valve cycling)
        inline constexpr double AbsAccumulatorDrainPerS = 0.45;    // s^-1, hydraulic accumulator drain rate during Dump
        inline constexpr double AbsAccumulatorMinPressure = 0.65;  // dimensionless, hydraulic accumulator pressure floor

        // [Real/Estimated] Yaw-aware trail-braking ABS per-wheel target slip modulation:
        // protects the loaded outside front wheel against understeer washout while allowing
        // controlled inside-wheel rotation and tightening the rear axle under oversteer sideslip.
        inline constexpr double AbsYawSteerThresholdRad = 0.025;   // rad (~1.4 deg), turn-in steering detection deadband
        inline constexpr double AbsYawRateRefRadS = 0.65;          // rad/s, full cornering yaw-rate modulation reference
        inline constexpr double AbsYawOutsideFrontTightenFrac = 0.08;   // dimensionless, -8% outside front slip tightening
        inline constexpr double AbsYawInsideFrontTrailBonusFrac = 0.10; // dimensionless, +10% inside front trail-brake bonus
        inline constexpr double AbsYawInsideRearTrailBonusFrac = 0.06;  // dimensionless, +6% inside rear trail-brake bonus
        inline constexpr double AbsYawSideslipGuardRad = 0.060;    // rad (~3.4 deg), sideslip onset for rear oversteer guard
        inline constexpr double AbsYawSideslipFullRad = 0.180;     // rad (~10.3 deg), full rear stability tightening sideslip
        inline constexpr double AbsYawOversteerRearTightenFrac = 0.18;  // dimensionless, up to -18% rear slip tightening under oversteer
    }

    // Monotonic driver-selectable ABS maps (P2):
    // Off (0) -> Competition (1, most permissive dry race) -> Weak (2, sport)
    //         -> Default (3, calibrated baseline) -> Strong (4, wet/conservative).
    // ApplyAbsMode scales relative to each vehicle's calibrated BaseTargetSlip
    // rather than overwriting GT3 targets with SU7 values.
    enum class EAbsMode : uint8
    {
        Off = 0,
        Competition = 1,
        Weak = 2,
        Default = 3,
        Strong = 4
    };
    const TCHAR* AbsModeName(EAbsMode Mode);
    const TCHAR* AbsModeLabel(EAbsMode Mode);
    EAbsMode ParseAbsMode(const FString& Name);
    void ApplyAbsMode(FAbsConfig& Abs, EAbsMode Mode);

    struct FPedalConfig
    {
        double AnalogDeadzone = .04;
        double AnalogExponent = 1.0;
        double KeyboardAttackPerS = 9.0;     // 0 -> 1 in ~0.11 s
        double KeyboardReleasePerS = 14.0;
        double AnalogAttackPerS = 24.0;
        double AnalogReleasePerS = 18.0;
        bool bProgressiveDigital = true;
        bool bBrakeAssist = true;
        double AssistPressThreshold = .72;   // raw pedal that arms emergency assist
        double AssistReleaseThreshold = .30; // raw pedal that disarms it
        double AssistPressRatePerS = 5.0;    // raw pedal rise that counts as emergency
        double AssistTargetPedal = 1.0;
    };

    struct FPedalState
    {
        double RawPedal = 0.;
        double EffectivePedal = 0.;
        double PreviousRaw = 0.;
        double AssistScale = 1.;
        bool bAssistActive = false;
        bool bDigital = false;
        bool bInitialized = false;
    };

    struct FAbsConfig
    {
        bool bEnabled = true;
        double TargetSlip = .095;
        double LowSlip = .080;
        double HighSlip = .125;
        double ApplyRatePerS = 5.0;          // scale toward 1 when below target
        double ReleaseRatePerS = 35.0;       // fast dump when above target
        double FeedForwardGain = 1.0;
        double FeedbackGain = 14.0;
        double MinScale = .02;
        double MinSpeedMps = Constants::AbsMinActiveSpeedMps;
        double HighSpeedSlipReduction = .015; // target reduction at >= 90 m/s
        double HighSpeedRefMps = 90.;
        double LateralSlipPenalty = .25;
        double SplitMuGain = .15;
        double DutySmoothingPerS = 20.;
        bool bCycling = true;
        // Step 3: multi-level map and ESC/ABS shared-hydraulics coordination.
        EAbsMode Mode = EAbsMode::Default;
        bool bAllowEscWithoutPedal = true;
        bool bUseWheelSlipSensor = true;
        // Step 4 / P2: wheel-speed tone-ring sensor & hydraulic valve/pump model.
        int32 SensorTeeth = 48;
        double SensorPeriodS = Constants::AbsSensorPeriodDefaultS;
        double SensorNoiseSigma = 0.;
        double ValveMinDwellS = .003;      // 1920 Hz chatter guard
        double PumpRecoveryPerS = 6.0;
        bool bEnableSensorModel = true;
        // P2 per-vehicle calibrated base parameters (<= 0 auto-snapshots from
        // TargetSlip/LowSlip/HighSlip on first ApplyAbsMode call).
        double BaseTargetSlip = 0.;
        double BaseLowSlip = 0.;
        double BaseHighSlip = 0.;
        double BaseApplyRatePerS = 0.;
        double BaseReleaseRatePerS = 0.;
        double BaseFeedbackGain = 0.;
        double BaseLateralSlipPenalty = 0.;
    };

    struct FAbsWheelState
    {
        double Scale = 1.;
        double TargetSlip = .095;
        double EstimatedSlip = 0.;
        double Direction = 0.;
        int32 Cycles = 0;
        double Duty = 0.;
        double LastTorqueNm = 0.;
        double PressureBar = 0.;
        double FeedForward = 1.;
        double FilteredSlip = 0.;
        double LastFlipScale = 1.;
        bool bSlipInitialized = false;
        bool bActive = false;
        bool bLocked = false;
        bool bFault = false;
        bool bInitialized = false;
        // Step 4 / P2: sensor quantization/latency, wheel decel & hydraulic valve state.
        double SensorTimerS = 0.;
        double SensorQuantizedSpeedMps = 0.;
        double PrevSensorSpeedMps = 0.;
        double FilteredWheelDecelMps2 = 0.;
        double PrevFilteredSlip = 0.;
        double ValveDwellS = 0.;
        double AccumulatorPressure = 1.;
        int32 ValveState = 0; // 0=Apply, 1=Hold, 2=Dump
        uint32 SensorTick = 0;
    };

    struct FEbdConfig
    {
        bool bEnabled = true;
        double BaseFrontShare = .668;
        double MinFrontShare = .55;
        double MaxFrontShare = .76;
        double LoadTransferGain = .55;
        double CapacityGain = .35;
        double ReferenceShare = .60;
        double SlewRatePerS = .85;
        double RearSlipProtection = .90;
        // Step 3: per-wheel left/right EBD trim inside each axle. Symmetric
        // straight-line inputs produce exactly zero trim (bit-identical
        // baseline); split-mu/kerb/load-imbalance inputs shift brake torque
        // toward the higher-capacity wheel while preserving the axle total.
        bool bPerWheel = true;
        double LeftRightGain = .35;
        double MaxLeftRightTrim = .20;
        double LeftRightSlewPerS = 6.0;
    };

    struct FEbdState
    {
        double FrontShare = .668;
        double FrontLeftTrim = 0.;
        double RearLeftTrim = 0.;
        bool bInitialized = false;
    };

    struct FRegenBlendConfig
    {
        bool bEnabled = true;
        double HandoffStartMps = 0.;
        double HandoffEndMps = 5.;
        double MaxRegenShare = .65;
        double SmoothTauS = .04;
    };

    struct FRegenBlendState
    {
        double Handoff = 0.;
        double BlendScale = 1.;
        bool bInitialized = false;
    };

    struct FControllerConfig
    {
        TourBrakeHardware::FPackageSpec Hardware = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
        TourBrakeThermal::FTuning Thermal = TourBrakeThermal::FTuning::GT3Sprint();
        FPedalConfig Pedal;
        FAbsConfig Abs;
        FEbdConfig Ebd;
        FRegenBlendConfig Regen;
        bool bEnableThermal = true;
        bool bHardwarePackage = true;
        double MaxEscDeltaNm = 2500.;
        bool bWetMode = false;

        static FControllerConfig GT3Race();
        // Per-vehicle GT3 brake controller factory (Wave 1 physics-2 override slot for Porsche992Gt3R).
        static FControllerConfig ForGt3Vehicle(ETourVehicleId VehicleId);
        static FControllerConfig Road();
        static FControllerConfig Compat();
    };

    struct FControllerInput
    {
        double Pedal = 0.;
        double Handbrake = 0.;
        double SpeedMps = 0.;
        double WheelSpeedMps[4] = {-1., -1., -1., -1.};
        double SlipRatio[4] = {};            // negative while braking
        double TireCapacityN[4] = {};        // per-wheel longitudinal grip capacity
        double TireLoadN[4] = {};
        double LateralUtilization[4] = {};
        double SurfaceMuScale[4] = {1., 1., 1., 1.};
        double CoolingScale[4] = {1., 1., 1., 1.};
        double AvailableRegenTorqueNm[4] = {};
        double EscTorqueDeltaNm[4] = {};
        bool bAbsEnabled[4] = {true, true, true, true};
        bool bThresholdMode = false;         // ABS off / manual threshold braking
        double SteeringRad = 0.;
        double YawRateRadS = 0.;
        double SideslipRad = 0.;
        double WheelRadiusM = .350;
        double Dt = 0.;
    };

    struct FWheelBrakeOutput
    {
        double FrictionTorqueNm = 0.;
        double RegenTorqueNm = 0.;
        double HandbrakeNm = 0.;
        double EscTorqueNm = 0.;
        double TotalTorqueNm = 0.;
        double PressureBar = 0.;
        double ClampForceN = 0.;
        double PadMu = 0.;
        double ThermalScale = 1.;
        double AbsScale = 1.;
        double AbsTargetSlip = .095;
        double EstimatedSlip = 0.;
        double AbsDuty = 0.;
        int32 AbsCycles = 0;
        bool bAbsActive = false;
        bool bLocked = false;
        double DiscSurfaceC = 40.;
        double DiscBulkC = 40.;
        double PadC = 40.;
        double CaliperC = 40.;
        double FluidC = 40.;
        double PadFade = 1.;
        double DiscFade = 1.;
        double FluidFade = 1.;
        double CombinedFade = 1.;
        double CoolingPowerW = 0.;
        double EbdScale = 1.;
        double EbdDeltaNm = 0.;
        bool bEscModulated = false;
        double ThermalArbitrationScale = 1.;
        double AccumulatorPressure = 1.;
        int32 ValveState = 0;
        bool bPadFadeWarning = false;
        bool bFluidWarning = false;
        bool bDiscGlow = false;
    };

    struct FControllerOutput
    {
        double RawPedal = 0.;
        double EffectivePedal = 0.;
        bool bBrakeAssistActive = false;
        bool bDigitalInput = false;
        FWheelBrakeOutput Wheel[4];
        double EbdFrontShare = .668;
        double RegenBlendScale = 1.;
        double TotalFrictionTorqueNm = 0.;
        double TotalRegenTorqueNm = 0.;
        double TotalBrakeTorqueNm = 0.;
        bool bAnyAbsActive = false;
        bool bAnyLocked = false;
        bool bWarning = false;
        double ThermalFadeMin = 1.;
        int32 AbsMode = int32(EAbsMode::Default);
        int32 AbsLevel = int32(EAbsMode::Default);
        int32 AbsEnabled = 0;
        int32 EbdEnabled = 1;
        double EbdBaseShare = .668;
        double EbdFrontLeftTrim = 0.;
        double EbdRearLeftTrim = 0.;
        // P2 HUD/audio telemetry: normalized ABS intervention depth (0..1).
        double AbsIntensity = 0.;
    };

    struct FControllerState
    {
        FPedalState Pedal;
        FAbsWheelState Abs[4];
        FEbdState Ebd;
        FRegenBlendState RegenBlend;
        TourBrakeThermal::FState Thermal[4];
        double Time = 0.;
        bool bInitialized = false;
    };

    void ResetState(FControllerState& State, const FControllerConfig& Config, double InitialTempC = 40.);
    double MapPedal(double RawPedal, const FPedalConfig& Pedal);
    double TargetSlipForWheel(const FAbsConfig& Abs, double SpeedMps, double LateralUtilization,
        double SplitMuDelta = 0.);
    // P2 yaw-aware per-wheel ABS target slip for progressive trail-braking
    // (WheelIndex: 0=FL, 1=FR, 2=RL, 3=RR; positive steer/yaw = right turn).
    double TargetSlipForWheelYaw(const FAbsConfig& Abs, int32 WheelIndex, double SpeedMps,
        double LateralUtilization, double SplitMuDelta, double SteeringRad, double YawRateRadS,
        double SideslipRad);
    FControllerOutput Step(FControllerState& State, const FControllerConfig& Config,
        const FControllerInput& In);
}
