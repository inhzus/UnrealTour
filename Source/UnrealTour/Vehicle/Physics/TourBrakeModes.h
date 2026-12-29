#pragma once
#include "CoreMinimal.h"
#include "TourBrakeGrip.h"
#include "TourBrakeController.h"
#include "TourBrakeAero.h"
#include "TourBrakeDrivetrain.h"
#include "TourBrakeSurface.h"
#include "TourBrakePlanner.h"

// Vehicle setups, brake modes, HUD/audio cue hooks and optional auto-brake
// corner-entry aid for the braking overhaul.
namespace TourBrakeModes
{
    // Named SI constants for brake setup presets, HUD, audio cues & input shaping (0-ULP bit-exact).
    namespace Constants
    {
        inline constexpr double InitialBrakeTempC = 40.;             // C, cold-start brake node temp [Real]
        inline constexpr double DefaultEbdFrontShare = TourBrakeHardware::Constants::DefaultFrontShare; // dimensionless, SU7 default EBD front share [Estimated]
        inline constexpr double WetAeroBrakeDeltaClA = .35;          // m^2, wet mode airbrake extra ClA [Estimated]
        inline constexpr double WetAeroBrakeDeltaCdA = .06;          // m^2, wet mode airbrake extra CdA [Estimated]
        inline constexpr double WetAbsTargetSlip = .11;              // dimensionless, wet mode ABS target slip [Estimated]
        inline constexpr double WetAbsLowSlip = .095;                // dimensionless, wet mode ABS low slip [Estimated]
        inline constexpr double WetAbsHighSlip = .15;                // dimensionless, wet mode ABS high slip [Estimated]
        inline constexpr double WetAssistPressThreshold = .65;       // dimensionless, wet mode EBA pedal arming threshold [Tuned]
        inline constexpr double MinGripScale = .5;                   // dimensionless, mode grip scale lower clamp [Tuned]
        inline constexpr double MaxGripScale = 1.2;                  // dimensionless, mode grip scale upper clamp [Tuned]
        inline constexpr double QuarterWheelAvg = .25;               // dimensionless, 4-wheel average weight [Real]
        inline constexpr double HudStopRefKph = 100.;                // km/h, HUD stopping-distance speed threshold [Real]
        inline constexpr double KphPerMps = 3.6;                     // (km/h)/(m/s), SI speed unit conversion [Real]
        inline constexpr double SquealColdCeilingC = 120.;           // C, pad temperature above which cold squeal fades out [Real/Estimated]
        inline constexpr double SquealSpeedCeilingMps = 30.;         // m/s, speed above which low-speed brake squeal fades out [Estimated]
        inline constexpr double SquealMaxGain = .6;                  // dimensionless, peak cold brake squeal cue gain [Tuned]
        inline constexpr double GrindFadeGain = 1.8;                 // dimensionless, disc fade grind cue gain [Tuned]
        inline constexpr double GrindGlowBonus = .2;                 // dimensionless, glowing rotor grind cue increment [Tuned]
        inline constexpr double GrindSlipOnset = .30;                // dimensionless, wheel lock slip onset for grind cue [Tuned]
        inline constexpr double GrindSlipMax = .5;                   // dimensionless, cap on slip-induced grind cue [Tuned]
        inline constexpr double AudioCueActiveThreshold = .02;       // dimensionless, audio cue activation threshold [Tuned]
        inline constexpr double AbsPulseBaseHz = 4.;                 // Hz, minimum audible ABS pulse frequency [Tuned]
        inline constexpr double AbsPulseSpanHz = 8.;                 // Hz, duty-scaled ABS pulse frequency span [Tuned]
        inline constexpr double FadeBeepGain = 4.;                   // dimensionless, pad fade warning beep scaling [Tuned]
        inline constexpr double FadeBeepMin = .2;                    // dimensionless, minimum active pad fade beep level [Tuned]
        inline constexpr double FluidAlertOnsetC = 180.;             // C, fluid alert cue onset temperature [Real/Estimated]
        inline constexpr double FluidAlertSpanC = 80.;               // C, fluid alert cue ramp span [Estimated]
        inline constexpr double FluidAlertMin = .25;                 // dimensionless, minimum active fluid alert level [Tuned]
        inline constexpr double EscBeepRefMomentNm = 900.;           // N*m, ESC yaw-moment normalization for audio beep [Tuned]
        inline constexpr double EscBeepMin = .15;                    // dimensionless, minimum active ESC beep level [Tuned]
        inline constexpr double LaunchBeepLevel = .6;                // dimensionless, active launch-control cue level [Tuned]
        inline constexpr double AssistMarginFallbackM = 1.e6;        // m, non-finite corner margin fallback [Tuned]
        inline constexpr double EngageWeightEps = 1.e-6;             // dimensionless, pre-cue engagement epsilon [Tuned]
        inline constexpr double GamepadDefaultDeadzone = .05;        // dimensionless, default gamepad trigger deadzone [Tuned]
        inline constexpr double GamepadMaxDeadzone = .4;             // dimensionless, upper clamp on gamepad deadzone [Tuned]
        inline constexpr double GamepadMinActiveSpan = .05;          // dimensionless, minimum active trigger range [Tuned]
        inline constexpr double GamepadDefaultExponent = 1.35;       // dimensionless, progressive gamepad trigger curve exponent [Tuned]
        inline constexpr double GamepadMaxExponent = 3.;             // dimensionless, upper clamp on gamepad trigger exponent [Tuned]
        inline constexpr double KeyboardDefaultAttackPerS = 9.;      // s^-1, default keyboard brake press slew rate [Tuned]
        inline constexpr double KeyboardDefaultReleasePerS = 14.;    // s^-1, default keyboard brake release slew rate [Tuned]
    }

    enum class EBrakeMode : uint8
    {
        Road = 0,
        Sport = 1,
        Race = 2,
        Wet = 3,
        Endurance = 4,
        Custom = 5
    };

    enum class ESetupPreset : uint8
    {
        RoadCarbonCeramic = 0,
        GT3Sprint = 1,
        GT3Endurance = 2,
        Wet = 3
    };

    struct FSetupProfile
    {
        ESetupPreset Preset = ESetupPreset::GT3Sprint;
        TourBrakeGrip::FCompoundSpec Compound;
        TourBrakeHardware::FPackageSpec Hardware;
        TourBrakeThermal::FTuning Thermal;
        TourBrakeAero::FActiveAeroSpec Aero;
        TourBrakeDrivetrain::FRegenSpec Regen;
        TourBrakeController::FControllerConfig Controller;
        TourBrakeGrip::FLaunchEnvelopeSpec Launch;
        double InitialTempC = Constants::InitialBrakeTempC;
        double Wetness = 0.;
        int32 Surface = 0; // TourBrakeSurface::EBrakeSurface
        double GripScale = 1.;

        static FSetupProfile GT3Race();
        static FSetupProfile Wet();
        static FSetupProfile ForMode(EBrakeMode Mode, double GripScale = 1.);
        static const TCHAR* ModeName(EBrakeMode Mode);
        static EBrakeMode ParseMode(const FString& Name);
    };

    struct FHudState
    {
        double DiscSurfaceFrontC = Constants::InitialBrakeTempC;
        double DiscSurfaceRearC = Constants::InitialBrakeTempC;
        double DiscBulkFrontC = Constants::InitialBrakeTempC;
        double DiscBulkRearC = Constants::InitialBrakeTempC;
        double PadFrontC = Constants::InitialBrakeTempC;
        double PadRearC = Constants::InitialBrakeTempC;
        double FluidC = Constants::InitialBrakeTempC;
        double FadeMin = 1.;
        double PadFadeMin = 1.;
        double DiscFadeMin = 1.;
        double FluidFadeMin = 1.;
        double PressureFrontBar = 0.;
        double PressureRearBar = 0.;
        double EffectivePedal = 0.;
        double AbsDuty = 0.;
        double AbsCycles = 0.;
        double EbdFrontShare = Constants::DefaultEbdFrontShare;
        double AeroDeploy = 0.;
        double RegenBlend = 1.;
        double SpeedMps = 0.;
        double StopDistanceTo100M = 0.;
        double StopDistanceToZeroM = 0.;
        int32 WarningLevel = 0;
        bool bAbsActive = false;
        bool bPadFadeWarning = false;
        bool bFluidWarning = false;
        bool bDiscGlow = false;
        // Step 3 assist cues (trailing; default inactive).
        bool bTcActive = false, bEscActive = false, bLaunchActive = false;
        double TcCut = 0., EscYawMomentNm = 0.;
    };

    struct FAudioCueState
    {
        double SquealLevel = 0.;
        double GrindLevel = 0.;
        double AbsPulseHz = 0.;
        double AbsPulseLevel = 0.;
        double FadeBeep = 0.;
        double FluidAlert = 0.;
        double TcPulseLevel = 0., EscBeep = 0., LaunchBeep = 0.;
        bool bActive = false;
    };

    namespace AutoBrakeConstants
    {
        // [Tuned] m/s (1.8 km/h): speed excess deadband above corner target where corner brake assist releases.
        inline constexpr double ReleaseSpeedMarginMps = 0.5;
        // [Tuned] m: minimum remaining corner distance floor preventing division-by-zero singularity.
        inline constexpr double MinDistanceM = 1.0;
        // [Real] s: minimum reaction-time floor inside AutoBrakePedal braking-distance calculation.
        inline constexpr double MinReactionTimeS = 0.10;
        // [Tuned] s (100 ms): automated proportional brake-assist lookahead latency (vs 250 ms human cue).
        inline constexpr double AssistReactionTimeS = 0.10;
        // [Tuned] m: pre-cue smooth proportional engagement window ahead of the human brake point.
        inline constexpr double EngageLeadMarginM = 18.0;
        // [Tuned] dimensionless: normalized pedal threshold above which FAutoBrakeState::bActive asserts.
        inline constexpr double ActivePedalThreshold = 0.02;
        // [Tuned] s^-1: progressive brake-assist pedal build slew rate (0->80% in 100 ms, zero jarring slam).
        inline constexpr double PedalAttackRatePerS = 8.0;
        // [Tuned] s^-1: crisp brake-assist pedal release slew rate avoiding post-apex over-slowing.
        inline constexpr double PedalReleaseRatePerS = 12.0;
        // [Tuned] m/s^2: positive denominator floor for available braking deceleration.
        inline constexpr double AvailableDecelFloorMps2 = 0.5;
    }

    struct FAutoBrakeState
    {
        bool bEnabled = false;
        bool bActive = false;
        double OutputPedal = 0.;
        double TargetDecelMps2 = 0.;
        double CornerSpeedMps = 0.;
        double DistanceToCornerM = 0.;
        double Limit();

        static FAutoBrakeState Enabled(bool bOn) { FAutoBrakeState S; S.bEnabled = bOn; return S; }
    };

    void UpdateHud(FHudState& Hud, const TourBrakeController::FControllerOutput& Out,
        const TourBrakePlanner::FBrakeEnvelope& Env, double SpeedMps, double AeroDeploy,
        double RegenBlend, double Dt);
    void UpdateAudioCues(FAudioCueState& Cue, const FHudState& Hud,
        const TourBrakeController::FControllerOutput& Out, double SpeedMps, double Dt);
    double AutoBrakePedal(FAutoBrakeState& State, const TourBrakePlanner::FBrakeEnvelope& Env,
        double SpeedMps, double CornerSpeedMps, double DistanceToCornerM, double Dt);
    // Item 181 (Assists P5): Proportional corner-entry brake assist wrapper built on
    // AutoBrakePedal() with smooth pre-cue lead-in engagement and smooth target-speed release.
    double CornerBrakeAssistPedal(FAutoBrakeState& State, const TourBrakePlanner::FBrakeEnvelope& Env,
        bool bCueBrake, double SpeedMps, double CornerSpeedMps, double DistanceToCornerM,
        double MarginM, double Dt);
    double GamepadBrakeCurve(double Raw, double Deadzone = Constants::GamepadDefaultDeadzone,
        double Exponent = Constants::GamepadDefaultExponent);
    double KeyboardBrakeStep(double Current, double Target, double Dt,
        double AttackPerS = Constants::KeyboardDefaultAttackPerS,
        double ReleasePerS = Constants::KeyboardDefaultReleasePerS);
}
