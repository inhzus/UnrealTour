#pragma once

#include "CoreMinimal.h"

// Pure-C++ deterministic Post-Finish Crossing choreographed sequence state machine
// (Owner-Approved Option C: GT7/F1 4.8s 4-phase live-track sequence + Manual Cooldown Lap
// mode + Qualifying PB non-blocking badge + Spectate focused-car wait + CI/Headless guards).
// Zero UObject/World dependencies so every curve, timing gate, and guard is 100% unit-testable.
namespace TourRace
{
    enum class EFinishPresentationPhase : uint8
    {
        Racing         = 0,
        GloryCrossing  = 1, // [0.00 - 1.50 s] Preserve crossing momentum, chime, English banner, skip unlock @ 0.80 s
        CooldownSweep  = 2, // [1.50 - 4.00 s] AI safe cooldown cruise, 3/4 glory camera sweep, HUD fade, audio pre-duck
        ResultsReveal  = 3, // [4.00 - 4.80 s] Live 3D track continues; scrim + bilingual Results card fade/slide + warm LPF
        ResultsLive    = 4, // [4.80 s+]       Live cooldown track behind interactive Results overlay
        ManualCooldown = 5  // [Option C]      Player keeps full manual control after finish until triggering Results
    };

    // Named SI timing & presentation constants (Owner-Approved Option C specification).
    namespace FinishConstants
    {
        // Default Race auto-cooldown choreography (~4.80 s total).
        inline constexpr double RaceGloryEndS            = 1.50; // s, Phase 1 -> Phase 2 boundary
        inline constexpr double RaceSweepEndS            = 4.00; // s, Phase 2 -> Phase 3 boundary
        inline constexpr double RaceRevealDurationS      = 0.80; // s, Phase 3 -> Phase 4 (total 4.80 s)
        inline constexpr double RaceCardAnimDurationS    = 0.55; // s, CubicOut card alpha & slide duration

        // Spectate broadcast choreography (~4.20 s total once triggered).
        inline constexpr double SpectateGloryEndS        = 1.40; // s
        inline constexpr double SpectateSweepEndS        = 3.60; // s
        inline constexpr double SpectateRevealDurationS  = 0.60; // s (total 4.20 s)
        inline constexpr double SpectateLeaderWaitMaxS   = 8.00; // s, max wait for focused car after leader finishes

        // Fast-forward skip & Manual Cooldown -> Results rapid reveal timings.
        inline constexpr double SkipUnlockS              = 0.80; // s, accidental double-tap guard
        inline constexpr double FastHudFadeS             = 0.20; // s, rapid HUD clear on skip
        inline constexpr double FastBannerFadeS          = 0.18; // s, rapid banner clear on skip
        inline constexpr double FastRevealDurationS      = 0.35; // s, rapid scrim/card reveal on skip
        inline constexpr double FastAudioDuckS           = 0.45; // s, rapid audio duck & warm LPF on skip

        // Manual Cooldown Lap timings.
        inline constexpr double ManualBannerFadeStartS   = 3.00; // s, banner clears for unobstructed manual driving
        inline constexpr double ManualBannerFadeEndS     = 3.50; // s
        inline constexpr double ManualControlHandoffS    = 0.60; // s, smooth AI cruise takeover when Results opens
        inline constexpr double ManualHapticsFadeS       = 0.40; // s, smooth FFB/haptics fade when Results opens

        // Phase 1 control handoff & haptics curves.
        inline constexpr double MomentumHoldEndS         = 0.65; // s, preserve crossing momentum (zero 16ms braking slam!)
        inline constexpr double ControlBlendEndS         = 1.35; // s, SmoothStep handoff to AI cooldown cruise
        inline constexpr double CrossingPulseDurationS   = 0.12; // s, 120 ms crisp tactile crossing pulse
        inline constexpr float  CrossingPulsePeak        = 0.38f;// normalized subtle pulse peak (no wheel yank)
        inline constexpr double HapticsFadeStartS        = 0.20; // s
        inline constexpr double HapticsFadeEndS          = 0.80; // s

        // Camera choreography curves.
        inline constexpr double CameraHoldEndS           = 1.20; // s, keep player's original driving view through gantry
        inline constexpr double CameraSweepEndS          = 3.80; // s, spring pull-back & +38 deg 3/4 orbit completion
        inline constexpr double CameraExtraArmCm         = 190.0;// cm pull-back
        inline constexpr double CameraExtraHeightCm      = 55.0; // cm lift
        inline constexpr double CameraTargetFovDeg       = 62.0; // deg telephoto broadcast compression
        inline constexpr double CameraGloryOrbitDeg      = 38.0; // deg 3/4 rear-quarter glory angle
        inline constexpr double CameraDriftDegPerSec     = 5.0;  // deg/s continuous slow orbital drift

        // HUD & banner alpha curves.
        inline constexpr double BannerFadeInS            = 0.22; // s
        inline constexpr double SkipHintFadeInS          = 0.30; // s (0.80 -> 1.10 s)
        inline constexpr double HudFadeStartS            = 1.50; // s
        inline constexpr double HudFadeEndS              = 2.30; // s (0.80 s CubicOut)
        inline constexpr double BannerFadeOutStartS      = 3.40; // s
        inline constexpr double BannerFadeOutEndS        = 3.90; // s

        // Results modal presentation (zero SBackgroundBlur).
        inline constexpr float  ResultsScrimTargetAlpha  = 0.54f;// live track remains clearly visible underneath
        inline constexpr float  ResultsSlideStartPx      = 28.0f;// design px vertical slide-up
        inline constexpr float  ResultsInteractiveAlpha  = 0.65f;// button activation threshold preventing skip double-tap

        // Audio ducking & warm 1st-order LPF curves (vehicle buses 0..6; UIAndRaceSignals stays 1.0).
        inline constexpr double AudioPreDuckStartS       = 3.20; // s
        inline constexpr double AudioPreDuckEndS         = 4.00; // s
        inline constexpr double AudioFinalDuckEndS       = 4.60; // s
        inline constexpr float  AudioPreDuckGain         = 0.55f;// linear gain at 4.00 s
        inline constexpr float  AudioLiveResultsGain     = 0.28f;// linear gain (~-11 dB) in ResultsLive
        inline constexpr float  AudioWarmLpfOpenHz       = 20000.f;
        inline constexpr float  AudioWarmLpfClosedHz     = 2000.f;

        // Safe cooldown cruise parameters.
        inline constexpr double CooldownMaxSpeedKph      = 115.0;// km/h curvature-aware cruise ceiling
        inline constexpr double AiPostFinishDelayS       = 1.00; // s delay before finished AI transitions to cooldown

        // Qualifying non-blocking PB badge duration.
        inline constexpr double QualiPbDurationS         = 2.00; // s
        inline constexpr double QualiPbFadeInS           = 0.18; // s
        inline constexpr double QualiPbFadeOutS          = 0.30; // s
    }

    // Pure input parameters for headless/CI/automation guard verification.
    struct FFinishSequenceGuardInput
    {
        bool bParticipantCar = false;
        bool bMenu = false;
        bool bStraight = false;
        double RouteLengthCm = 0.0;
        int32 ActiveLapGoal = 0;
        int32 AutoLapGoal = 0;
        bool bUsesFiniteLaps = false;
        bool bTest = false;
        bool bProbe = false;
        bool bLapTest = false;
        bool bPhoto = false;
        bool bStraightTest = false;
        bool bNullRHI = false;
        bool bAutomationTesting = false;
        bool bUnattended = false;
        bool bSkipFinishCinematicsCli = false;
    };

    // Strict zero-delay Headless CI / Automation guard (pure function for direct unit testing).
    UNREALTOUR_API bool ShouldRunInteractiveFinishSequence(const FFinishSequenceGuardInput& In);

    struct FFinishStepInput
    {
        bool bSkipPressed = false;          // Enter / Space / Gamepad A rising edge
        bool bTriggerCrossing = false;      // Rising edge when player (or focused/leader car) finishes
        bool bSpectateMode = false;         // True in Spectate mode
        bool bManualCooldownLap = false;    // Option C Settings.bManualCooldownLap (ignored in Spectate)
        bool bLeaderFinished = false;       // Spectate: race leader has finished
        bool bFocusedCarFinished = false;   // Spectate: currently focused car has finished
        int32 CrossingRank = 1;             // 1-based rank at crossing
        double CrossingRaceElapsedS = 0.0;  // Race clock at crossing
    };

    struct FFinishPresentationState
    {
        EFinishPresentationPhase Phase = EFinishPresentationPhase::Racing;
        double PhaseElapsedS = 0.0;
        double TotalElapsedS = 0.0;
        double CrossingTimeS = 0.0;
        int32 CrossingRank = 1;
        bool bSpectateMode = false;
        bool bManualCooldownMode = false;
        bool bFastForwarded = false;
        bool bResultsComputed = false;

        // Spectate leader-finished wait state (up to 8.0 s while watching a trailing battle).
        bool bLeaderFinishedBannerActive = false;
        double LeaderWaitElapsedS = 0.0;

        // Smooth normalized presentation outputs consumed by HUD, Camera, Audio, Drive & Haptics.
        float DrivingHudAlpha = 1.0f;
        float BannerAlpha = 0.0f;
        float SkipHintAlpha = 0.0f;
        float ResultsScrimAlpha = 0.0f;
        float ResultsCardAlpha = 0.0f;
        float ResultsSlideYPx = FinishConstants::ResultsSlideStartPx;
        float CameraSweepAlpha = 0.0f;
        float CameraOrbitDeg = 0.0f;
        float AudioDuckGain = 1.0f;
        float AudioLpfAlpha = 0.0f;
        float ControlBlendToAi = 0.0f;
        float HapticsGain = 1.0f;
        float CrossingPulseIntensity = 0.0f;
        float BannerProgress = 0.0f;

        // Single-step edge flags (cleared at the start of each StepFinishPresentation call).
        bool bTriggerCheckeredChime = false;
        bool bEnteredResultsReveal = false;
        bool bSkipTriggeredThisStep = false;
        bool bPhaseChangedThisStep = false;
        bool bAnimating = false;

        // Internal transition snapshots for click-free fast-forward / manual-cooldown -> results ramps.
        float SnapHudAlpha = 1.0f;
        float SnapBannerAlpha = 0.0f;
        float SnapSkipHintAlpha = 0.0f;
        float SnapAudioDuckGain = 1.0f;
        float SnapAudioLpfAlpha = 0.0f;
        float SnapCameraSweepAlpha = 0.0f;
        float SnapControlBlend = 0.0f;
        float SnapHapticsGain = 1.0f;
        double RevealElapsedS = 0.0;
        double AudioTransitionElapsedS = 0.0;
        double CameraOrbitDriftDeg = 0.0;

        void Reset()
        {
            *this = FFinishPresentationState{};
        }

        bool IsActive() const { return Phase != EFinishPresentationPhase::Racing; }
        bool IsManualCooldown() const { return Phase == EFinishPresentationPhase::ManualCooldown; }
        bool IsAutoCooldownActive() const
        {
            return Phase == EFinishPresentationPhase::GloryCrossing
                || Phase == EFinishPresentationPhase::CooldownSweep
                || Phase == EFinishPresentationPhase::ResultsReveal
                || Phase == EFinishPresentationPhase::ResultsLive;
        }
        bool IsBannerVisible() const
        {
            return (Phase == EFinishPresentationPhase::GloryCrossing
                || Phase == EFinishPresentationPhase::CooldownSweep
                || Phase == EFinishPresentationPhase::ManualCooldown
                || (Phase == EFinishPresentationPhase::ResultsReveal && BannerAlpha > 0.01f))
                && BannerAlpha > 0.01f;
        }
        bool IsCheckeredBannerActive() const
        {
            return (Phase == EFinishPresentationPhase::GloryCrossing
                || Phase == EFinishPresentationPhase::CooldownSweep
                || (Phase == EFinishPresentationPhase::ManualCooldown && BannerAlpha > 0.01f));
        }
        bool IsResultsOpen() const
        {
            return Phase == EFinishPresentationPhase::ResultsReveal
                || Phase == EFinishPresentationPhase::ResultsLive;
        }
        bool IsResultsInteractive() const
        {
            return IsResultsOpen() && ResultsCardAlpha >= FinishConstants::ResultsInteractiveAlpha;
        }
        bool CanSkip() const
        {
            return (Phase == EFinishPresentationPhase::GloryCrossing
                || Phase == EFinishPresentationPhase::CooldownSweep
                || Phase == EFinishPresentationPhase::ManualCooldown)
                && TotalElapsedS >= FinishConstants::SkipUnlockS;
        }
    };

    // Pure deterministic step function advancing FFinishPresentationState by Dt seconds.
    UNREALTOUR_API void StepFinishPresentation(
        FFinishPresentationState& State,
        double Dt,
        const FFinishStepInput& Input);

    // Non-blocking 2.0 s Qualifying Personal Best badge state (pure C++, zero UObject).
    struct FQualifyingPbBannerState
    {
        bool bActive = false;
        double ElapsedS = 0.0;
        double BestLapTimeS = 0.0;
        float Alpha = 0.0f;

        void Reset()
        {
            *this = FQualifyingPbBannerState{};
        }

        void Trigger(double NewBestLapS)
        {
            if (!FMath::IsFinite(NewBestLapS) || NewBestLapS <= 0.01) return;
            bActive = true;
            ElapsedS = 0.0;
            BestLapTimeS = NewBestLapS;
            Alpha = 0.01f;
        }

        void Step(double Dt);
    };

    // Pure English-only in-race HUD formatting helpers for the finish choreography.
    // Strictly 100% motorsport English regardless of active UI language setting (Owner Hard Rule #1).
    UNREALTOUR_API FString FormatQualifyingPbBannerText(double BestLapTimeS);
    UNREALTOUR_API const TCHAR* FormatSpectateLeaderFinishedBannerText();
    UNREALTOUR_API const TCHAR* FormatFinishSkipLabel();
    UNREALTOUR_API const TCHAR* FormatManualCooldownResultsLabel();
    UNREALTOUR_API const TCHAR* FormatManualCooldownTagLabel();
}
