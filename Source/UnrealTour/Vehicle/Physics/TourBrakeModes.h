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
        double InitialTempC = 40.;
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
        double DiscSurfaceFrontC = 40.;
        double DiscSurfaceRearC = 40.;
        double DiscBulkFrontC = 40.;
        double DiscBulkRearC = 40.;
        double PadFrontC = 40.;
        double PadRearC = 40.;
        double FluidC = 40.;
        double FadeMin = 1.;
        double PadFadeMin = 1.;
        double DiscFadeMin = 1.;
        double FluidFadeMin = 1.;
        double PressureFrontBar = 0.;
        double PressureRearBar = 0.;
        double EffectivePedal = 0.;
        double AbsDuty = 0.;
        double AbsCycles = 0.;
        double EbdFrontShare = .668;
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
    double GamepadBrakeCurve(double Raw, double Deadzone = .05, double Exponent = 1.35);
    double KeyboardBrakeStep(double Current, double Target, double Dt, double AttackPerS = 9.,
        double ReleasePerS = 14.);
}
