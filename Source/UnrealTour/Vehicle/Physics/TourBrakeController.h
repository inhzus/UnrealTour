#pragma once
#include "CoreMinimal.h"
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

    // Driver-selectable ABS maps (Step 3): Off / Weak / Default / Strong /
    // Competition. Default is the calibrated GT3Race map. The numeric
    // clamp/feedforward/feedback values are derived from the same controller
    // structure; higher intervention lowers target slip and increases release
    // authority. `bEnabled` remains the settings-page on/off switch so
    // TourSettings::ApplyPhysics stays binary-compatible.
    enum class EAbsMode : uint8
    {
        Off = 0,
        Weak = 1,
        Default = 2,
        Strong = 3,
        Competition = 4
    };
    const TCHAR* AbsModeName(EAbsMode Mode);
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
        double MinSpeedMps = 2.0;
        double HighSpeedSlipReduction = .015; // target reduction at >= 90 m/s
        double HighSpeedRefMps = 90.;
        double LateralSlipPenalty = .25;
        double SplitMuGain = .15;
        double DutySmoothingPerS = 20.;
        bool bCycling = true;
        // Step 3: multi-level map and ESC/ABS shared-hydraulics coordination.
        EAbsMode Mode = EAbsMode::Default;
        bool bAllowEscWithoutPedal = true;
        bool bUseWheelSlipSensor = false;
        // Step 4: wheel-speed tone-ring sensor & hydraulic valve/pump model.
        int32 SensorTeeth = 48;
        double SensorPeriodS = .01;
        double SensorNoiseSigma = 0.;
        double ValveMinDwellS = .003;      // 1920 Hz chatter guard
        double PumpRecoveryPerS = 6.0;
        bool bEnableSensorModel = true;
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
        // Step 4: sensor quantization/latency & hydraulic valve/accumulator state.
        double SensorTimerS = 0.;
        double SensorQuantizedSpeedMps = 0.;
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
    FControllerOutput Step(FControllerState& State, const FControllerConfig& Config,
        const FControllerInput& In);
}
