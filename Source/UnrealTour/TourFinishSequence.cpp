#include "TourFinishSequence.h"

namespace TourRace
{
namespace
{
    inline float SmoothStep01(double Edge0, double Edge1, double X)
    {
        if (Edge1 <= Edge0) return (X >= Edge1) ? 1.f : 0.f;
        const double T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
        return float(T * T * (3.0 - 2.0 * T));
    }

    inline float CubicOut01(double Edge0, double Edge1, double X)
    {
        if (Edge1 <= Edge0) return (X >= Edge1) ? 1.f : 0.f;
        const double T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
        const double Inv = 1.0 - T;
        return float(1.0 - Inv * Inv * Inv);
    }

    inline float Linear01(double Edge0, double Edge1, double X)
    {
        if (Edge1 <= Edge0) return (X >= Edge1) ? 1.f : 0.f;
        return float(FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0));
    }

    void EnterResultsReveal(FFinishPresentationState& S, bool bFast)
    {
        S.Phase = EFinishPresentationPhase::ResultsReveal;
        S.PhaseElapsedS = 0.0;
        S.RevealElapsedS = 0.0;
        S.AudioTransitionElapsedS = 0.0;
        S.bFastForwarded = bFast;
        S.bEnteredResultsReveal = true;
        S.bPhaseChangedThisStep = true;
        S.bLeaderFinishedBannerActive = false;

        // Snapshot current curves so rapid skip or manual-cooldown reveal never pops or clicks.
        S.SnapHudAlpha = S.DrivingHudAlpha;
        S.SnapBannerAlpha = S.BannerAlpha;
        S.SnapSkipHintAlpha = S.SkipHintAlpha;
        S.SnapAudioDuckGain = S.AudioDuckGain;
        S.SnapAudioLpfAlpha = S.AudioLpfAlpha;
        S.SnapCameraSweepAlpha = S.CameraSweepAlpha;
        S.SnapControlBlend = S.ControlBlendToAi;
        S.SnapHapticsGain = S.HapticsGain;
    }
}

bool ShouldRunInteractiveFinishSequence(const FFinishSequenceGuardInput& In)
{
    if (In.bParticipantCar || In.bMenu || In.bStraight || In.RouteLengthCm <= 0.0)
        return false;
    if (In.ActiveLapGoal <= 0 || In.AutoLapGoal > 0)
        return false;
    if (!In.bUsesFiniteLaps)
        return false;
    if (In.bTest || In.bProbe || In.bLapTest || In.bPhoto || In.bStraightTest)
        return false;
    if (In.bNullRHI || In.bAutomationTesting || In.bUnattended)
        return false;
    if (In.bSkipFinishCinematicsCli)
        return false;
    return true;
}

void StepFinishPresentation(
    FFinishPresentationState& S,
    double Dt,
    const FFinishStepInput& Input)
{
    using namespace FinishConstants;

    const double SafeDt = (FMath::IsFinite(Dt) && Dt > 0.0) ? FMath::Min(Dt, 0.25) : 0.0;

    // Clear single-frame edge outputs.
    S.bTriggerCheckeredChime = false;
    S.bEnteredResultsReveal = false;
    S.bSkipTriggeredThisStep = false;
    S.bPhaseChangedThisStep = false;

    // -------------------------------------------------------------------------
    // 1. Racing phase (bit-for-bit inert until crossing triggers)
    // -------------------------------------------------------------------------
    if (S.Phase == EFinishPresentationPhase::Racing)
    {
        S.DrivingHudAlpha = 1.0f;
        S.BannerAlpha = 0.0f;
        S.SkipHintAlpha = 0.0f;
        S.ResultsScrimAlpha = 0.0f;
        S.ResultsCardAlpha = 0.0f;
        S.ResultsSlideYPx = ResultsSlideStartPx;
        S.CameraSweepAlpha = 0.0f;
        S.CameraOrbitDeg = 0.0f;
        S.AudioDuckGain = 1.0f;
        S.AudioLpfAlpha = 0.0f;
        S.ControlBlendToAi = 0.0f;
        S.HapticsGain = 1.0f;
        S.CrossingPulseIntensity = 0.0f;
        S.BannerProgress = 0.0f;
        S.bAnimating = false;

        // Spectate special handling: when leader finishes while focused car is still racing,
        // display non-blocking "LEADER FINISHED · CHECKERED FLAG" and wait up to 8.0 s
        // for the focused car to cross before starting the broadcast CooldownSweep.
        if (Input.bSpectateMode && Input.bLeaderFinished && !Input.bFocusedCarFinished && !Input.bTriggerCrossing)
        {
            if (!S.bLeaderFinishedBannerActive)
            {
                S.bLeaderFinishedBannerActive = true;
                S.LeaderWaitElapsedS = 0.0;
                S.bTriggerCheckeredChime = true;
            }
            S.LeaderWaitElapsedS += SafeDt;
            S.bAnimating = true;

            const bool bWaitTimedOut = (S.LeaderWaitElapsedS >= SpectateLeaderWaitMaxS);
            const bool bSpectateSkip = (S.LeaderWaitElapsedS >= SkipUnlockS) && Input.bSkipPressed;
            if (!bWaitTimedOut && !bSpectateSkip)
            {
                return;
            }
            // Timeout or explicit skip: transition into broadcast GloryCrossing/CooldownSweep.
            S.bSpectateMode = true;
            S.bManualCooldownMode = false;
            S.CrossingRank = FMath::Max(1, Input.CrossingRank);
            S.CrossingTimeS = FMath::Max(0.0, Input.CrossingRaceElapsedS);
            S.TotalElapsedS = 0.0;
            S.PhaseElapsedS = 0.0;
            S.bLeaderFinishedBannerActive = false;
            if (bSpectateSkip)
            {
                S.bSkipTriggeredThisStep = true;
                EnterResultsReveal(S, true);
            }
            else
            {
                S.Phase = EFinishPresentationPhase::GloryCrossing;
                S.bPhaseChangedThisStep = true;
            }
            S.bAnimating = true;
            return;
        }

        const bool bStartSequence = Input.bTriggerCrossing
            || (Input.bSpectateMode && Input.bLeaderFinished && Input.bFocusedCarFinished);
        if (!bStartSequence)
        {
            return;
        }

        S.bSpectateMode = Input.bSpectateMode;
        S.bManualCooldownMode = (!Input.bSpectateMode) && Input.bManualCooldownLap;
        S.CrossingRank = FMath::Max(1, Input.CrossingRank);
        S.CrossingTimeS = FMath::Max(0.0, Input.CrossingRaceElapsedS);
        S.TotalElapsedS = 0.0;
        S.PhaseElapsedS = 0.0;
        S.bLeaderFinishedBannerActive = false;
        S.bFastForwarded = false;
        S.bResultsComputed = false;
        S.CameraOrbitDriftDeg = 0.0;
        S.bTriggerCheckeredChime = true;
        S.bPhaseChangedThisStep = true;

        if (S.bManualCooldownMode)
        {
            S.Phase = EFinishPresentationPhase::ManualCooldown;
        }
        else
        {
            S.Phase = EFinishPresentationPhase::GloryCrossing;
        }
        // Seed initial crossing pulse and banner fade on entry frame.
        S.CrossingPulseIntensity = CrossingPulsePeak;
        S.BannerAlpha = 0.05f;
        S.bAnimating = true;
        return;
    }

    // Advance clocks for all active finish phases.
    S.TotalElapsedS += SafeDt;
    S.PhaseElapsedS += SafeDt;

    // -------------------------------------------------------------------------
    // 2. Option C Manual Cooldown Lap mode
    //    Player keeps full manual control, camera, audio & FFB until pressing Enter/Space/A.
    // -------------------------------------------------------------------------
    if (S.Phase == EFinishPresentationPhase::ManualCooldown)
    {
        const double T = S.TotalElapsedS;

        // Subtle 120 ms crossing pulse only; haptics/FFB stay 1.0 for full manual driving.
        if (T < CrossingPulseDurationS)
        {
            const double U = FMath::Clamp(T / CrossingPulseDurationS, 0.0, 1.0);
            S.CrossingPulseIntensity = CrossingPulsePeak * float(FMath::Sin(UE_DOUBLE_PI * U));
        }
        else
        {
            S.CrossingPulseIntensity = 0.0f;
        }

        S.DrivingHudAlpha = 1.0f;
        S.ControlBlendToAi = 0.0f;
        S.HapticsGain = 1.0f;
        S.AudioDuckGain = 1.0f;
        S.AudioLpfAlpha = 0.0f;
        S.CameraSweepAlpha = 0.0f;
        S.CameraOrbitDeg = 0.0f;
        S.ResultsScrimAlpha = 0.0f;
        S.ResultsCardAlpha = 0.0f;
        S.ResultsSlideYPx = ResultsSlideStartPx;

        // Checkered banner fades in smoothly (0..0.22 s), holds, then fades out (3.0..3.5 s)
        // so the player enjoys an unobstructed view for their manual cooldown lap.
        if (T < BannerFadeInS)
        {
            S.BannerAlpha = SmoothStep01(0.0, BannerFadeInS, T);
        }
        else if (T < ManualBannerFadeStartS)
        {
            S.BannerAlpha = 1.0f;
        }
        else
        {
            S.BannerAlpha = 1.0f - SmoothStep01(ManualBannerFadeStartS, ManualBannerFadeEndS, T);
        }
        S.BannerProgress = Linear01(0.0, ManualBannerFadeEndS, T);

        // Prompt "[ENTER] RESULTS" / "[A] RESULTS" unlocks at t >= 0.80 s and stays gently visible.
        S.SkipHintAlpha = (T >= SkipUnlockS) ? SmoothStep01(SkipUnlockS, SkipUnlockS + SkipHintFadeInS, T) : 0.0f;

        if (T >= SkipUnlockS && Input.bSkipPressed)
        {
            S.bSkipTriggeredThisStep = true;
            EnterResultsReveal(S, true);
            S.bAnimating = true;
            return;
        }

        S.bAnimating = (T <= ManualBannerFadeEndS + 0.05);
        return;
    }

    // -------------------------------------------------------------------------
    // 3. Auto-Cooldown Phase 1 (GloryCrossing) & Phase 2 (CooldownSweep)
    // -------------------------------------------------------------------------
    if (S.Phase == EFinishPresentationPhase::GloryCrossing
        || S.Phase == EFinishPresentationPhase::CooldownSweep)
    {
        const double T = S.TotalElapsedS;
        const double GloryEnd = S.bSpectateMode ? SpectateGloryEndS : RaceGloryEndS;
        const double SweepEnd = S.bSpectateMode ? SpectateSweepEndS : RaceSweepEndS;
        const double BannerOutStart = S.bSpectateMode ? 3.05 : BannerFadeOutStartS;
        const double BannerOutEnd = S.bSpectateMode ? 3.55 : BannerFadeOutEndS;
        const double HudOutStart = S.bSpectateMode ? 1.40 : HudFadeStartS;
        const double HudOutEnd = S.bSpectateMode ? 2.15 : HudFadeEndS;
        const double AudioDuckStart = S.bSpectateMode ? 2.85 : AudioPreDuckStartS;
        const double AudioDuckEnd = SweepEnd;

        // Fast-forward skip guard: ignored when T < 0.80 s, triggers rapid reveal when T >= 0.80 s.
        if (T >= SkipUnlockS && Input.bSkipPressed)
        {
            S.bSkipTriggeredThisStep = true;
            EnterResultsReveal(S, true);
            S.bAnimating = true;
            return;
        }

        // Phase 1 -> Phase 2 boundary.
        if (S.Phase == EFinishPresentationPhase::GloryCrossing && T >= GloryEnd)
        {
            S.Phase = EFinishPresentationPhase::CooldownSweep;
            S.PhaseElapsedS = T - GloryEnd;
            S.bPhaseChangedThisStep = true;
        }

        // Subtle 120 ms crossing haptic pulse.
        if (T < CrossingPulseDurationS)
        {
            const double U = FMath::Clamp(T / CrossingPulseDurationS, 0.0, 1.0);
            S.CrossingPulseIntensity = CrossingPulsePeak * float(FMath::Sin(UE_DOUBLE_PI * U));
        }
        else
        {
            S.CrossingPulseIntensity = 0.0f;
        }

        // Haptics & FFB fade smoothly 1.0 -> 0.0 over 0.20..0.80 s (zero wheel yank).
        S.HapticsGain = 1.0f - Linear01(HapticsFadeStartS, HapticsFadeEndS, T);

        // Control handoff: 0.00..0.65 s preserves crossing momentum; SmoothStep 0.65..1.35 s to AI cruise.
        S.ControlBlendToAi = S.bSpectateMode ? 1.0f : SmoothStep01(MomentumHoldEndS, ControlBlendEndS, T);

        // Driving HUD: stays 1.0 during GloryCrossing, fades 1.0 -> 0.0 CubicOut over 1.50..2.30 s.
        S.DrivingHudAlpha = 1.0f - CubicOut01(HudOutStart, HudOutEnd, T);

        // Checkered Flag banner: 0.00..0.22 s fade-in, holds 1.0, 3.40..3.90 s fade-out.
        if (T < BannerFadeInS)
        {
            S.BannerAlpha = SmoothStep01(0.0, BannerFadeInS, T);
        }
        else if (T < BannerOutStart)
        {
            S.BannerAlpha = 1.0f;
        }
        else
        {
            S.BannerAlpha = 1.0f - SmoothStep01(BannerOutStart, BannerOutEnd, T);
        }
        S.BannerProgress = Linear01(0.0, SweepEnd, T);

        // Skip hint: 0.0 before 0.80 s, fades in 0.80..1.10 s, fades out with banner.
        if (T < SkipUnlockS)
        {
            S.SkipHintAlpha = 0.0f;
        }
        else
        {
            const float InAlpha = SmoothStep01(SkipUnlockS, SkipUnlockS + SkipHintFadeInS, T);
            const float OutAlpha = 1.0f - SmoothStep01(BannerOutStart, BannerOutEnd, T);
            S.SkipHintAlpha = FMath::Min(InAlpha, OutAlpha);
        }

        // Camera sweep: hold player camera 0.00..1.20 s, SmoothStep pull-back & +38 deg 3/4 glory orbit 1.20..3.80 s.
        const double CamEnd = S.bSpectateMode ? 3.45 : CameraSweepEndS;
        S.CameraSweepAlpha = SmoothStep01(CameraHoldEndS, CamEnd, T);
        if (T > CamEnd)
        {
            S.CameraOrbitDriftDeg += CameraDriftDegPerSec * SafeDt;
        }
        S.CameraOrbitDeg = float(CameraGloryOrbitDeg * double(S.CameraSweepAlpha) + S.CameraOrbitDriftDeg);

        // Audio pre-ducking: 1.0 -> 0.55 over 3.20..4.00 s; LPF stays open (0.0) until ResultsReveal.
        const float PreDuckT = SmoothStep01(AudioDuckStart, AudioDuckEnd, T);
        S.AudioDuckGain = FMath::Lerp(1.0f, AudioPreDuckGain, PreDuckT);
        S.AudioLpfAlpha = 0.0f;

        S.ResultsScrimAlpha = 0.0f;
        S.ResultsCardAlpha = 0.0f;
        S.ResultsSlideYPx = ResultsSlideStartPx;
        S.bAnimating = true;

        // Phase 2 -> Phase 3 boundary.
        if (T >= SweepEnd)
        {
            EnterResultsReveal(S, false);
        }
        return;
    }

    // -------------------------------------------------------------------------
    // 4. Phase 3: ResultsReveal (4.00 - 4.80 s, or rapid 0.35 s when skipped/manual)
    // -------------------------------------------------------------------------
    if (S.Phase == EFinishPresentationPhase::ResultsReveal)
    {
        S.RevealElapsedS += SafeDt;
        S.AudioTransitionElapsedS += SafeDt;
        const double Rt = S.RevealElapsedS;

        const double RevealDur = S.bFastForwarded
            ? FastRevealDurationS
            : (S.bSpectateMode ? SpectateRevealDurationS : RaceRevealDurationS);
        const double CardDur = S.bFastForwarded
            ? FastRevealDurationS
            : FMath::Min(RaceCardAnimDurationS, RevealDur);
        const double AudioDur = S.bFastForwarded ? FastAudioDuckS : (AudioFinalDuckEndS - RaceSweepEndS);

        // Clear any residual HUD/banner smoothly without pop.
        if (S.bFastForwarded)
        {
            S.DrivingHudAlpha = S.SnapHudAlpha * (1.0f - CubicOut01(0.0, FastHudFadeS, Rt));
            S.BannerAlpha = S.SnapBannerAlpha * (1.0f - SmoothStep01(0.0, FastBannerFadeS, Rt));
            S.SkipHintAlpha = S.SnapSkipHintAlpha * (1.0f - SmoothStep01(0.0, FastBannerFadeS, Rt));
        }
        else
        {
            S.DrivingHudAlpha = 0.0f;
            S.BannerAlpha = 0.0f;
            S.SkipHintAlpha = 0.0f;
        }

        // Smooth control handoff & haptics fade (especially for skip or ManualCooldown -> Results).
        const double HandoffDur = S.bManualCooldownMode ? ManualControlHandoffS : 0.30;
        const double HapticsDur = S.bManualCooldownMode ? ManualHapticsFadeS : 0.20;
        S.ControlBlendToAi = FMath::Lerp(S.SnapControlBlend, 1.0f, SmoothStep01(0.0, HandoffDur, Rt));
        S.HapticsGain = FMath::Lerp(S.SnapHapticsGain, 0.0f, Linear01(0.0, HapticsDur, Rt));
        S.CrossingPulseIntensity = 0.0f;

        // Smooth camera pull-back to live track orbit behind the Results card.
        const float CamRamp = SmoothStep01(0.0, S.bFastForwarded ? 0.90 : 0.35, Rt);
        S.CameraSweepAlpha = FMath::Lerp(S.SnapCameraSweepAlpha, 1.0f, CamRamp);
        S.CameraOrbitDriftDeg += CameraDriftDegPerSec * SafeDt;
        S.CameraOrbitDeg = float(CameraGloryOrbitDeg * double(S.CameraSweepAlpha) + S.CameraOrbitDriftDeg);

        // Scrim (0 -> 0.54), Card alpha (0 -> 1.0 CubicOut), Card slide (+28px -> 0px CubicOut).
        const float ScrimT = SmoothStep01(0.0, CardDur, Rt);
        const float CardT = CubicOut01(0.0, CardDur, Rt);
        S.ResultsScrimAlpha = ResultsScrimTargetAlpha * ScrimT;
        S.ResultsCardAlpha = CardT;
        S.ResultsSlideYPx = ResultsSlideStartPx * (1.0f - CardT);

        // Audio duck -> 0.28 (~-11 dB) + gentle 1st-order warm LPF (20 kHz -> 2.0 kHz).
        const float AudioT = SmoothStep01(0.0, AudioDur, S.AudioTransitionElapsedS);
        S.AudioDuckGain = FMath::Lerp(S.SnapAudioDuckGain, AudioLiveResultsGain, AudioT);
        S.AudioLpfAlpha = FMath::Lerp(S.SnapAudioLpfAlpha, 1.0f, AudioT);

        S.bAnimating = true;

        const double SettleDur = FMath::Max(RevealDur, AudioDur);
        if (Rt >= SettleDur)
        {
            S.Phase = EFinishPresentationPhase::ResultsLive;
            S.PhaseElapsedS = 0.0;
            S.bPhaseChangedThisStep = true;
            S.DrivingHudAlpha = 0.0f;
            S.BannerAlpha = 0.0f;
            S.SkipHintAlpha = 0.0f;
            S.ResultsScrimAlpha = ResultsScrimTargetAlpha;
            S.ResultsCardAlpha = 1.0f;
            S.ResultsSlideYPx = 0.0f;
            S.AudioDuckGain = AudioLiveResultsGain;
            S.AudioLpfAlpha = 1.0f;
            S.ControlBlendToAi = 1.0f;
            S.HapticsGain = 0.0f;
            S.bAnimating = false;
        }
        return;
    }

    // -------------------------------------------------------------------------
    // 5. Phase 4: ResultsLive (4.80 s+) — live cooldown track behind interactive Results
    // -------------------------------------------------------------------------
    if (S.Phase == EFinishPresentationPhase::ResultsLive)
    {
        S.DrivingHudAlpha = 0.0f;
        S.BannerAlpha = 0.0f;
        S.SkipHintAlpha = 0.0f;
        S.ResultsScrimAlpha = ResultsScrimTargetAlpha;
        S.ResultsCardAlpha = 1.0f;
        S.ResultsSlideYPx = 0.0f;
        S.AudioDuckGain = AudioLiveResultsGain;
        S.AudioLpfAlpha = 1.0f;
        S.ControlBlendToAi = 1.0f;
        S.HapticsGain = 0.0f;
        S.CrossingPulseIntensity = 0.0f;

        // Finish any remaining camera sweep (e.g. after fast-forward) and maintain slow orbital drift.
        if (S.CameraSweepAlpha < 1.0f)
        {
            S.CameraSweepAlpha = FMath::Min(1.0f, S.CameraSweepAlpha + float(SafeDt / 0.60));
        }
        S.CameraOrbitDriftDeg += CameraDriftDegPerSec * SafeDt;
        S.CameraOrbitDeg = float(CameraGloryOrbitDeg * double(S.CameraSweepAlpha) + S.CameraOrbitDriftDeg);

        // UI animations have settled; STourRoot can use event-driven static redraws!
        S.bAnimating = false;
    }
}

void FQualifyingPbBannerState::Step(double Dt)
{
    using namespace FinishConstants;
    if (!bActive) return;
    const double SafeDt = (FMath::IsFinite(Dt) && Dt > 0.0) ? FMath::Min(Dt, 0.25) : 0.0;
    ElapsedS += SafeDt;
    if (ElapsedS >= QualiPbDurationS)
    {
        Reset();
        return;
    }
    if (ElapsedS < QualiPbFadeInS)
    {
        Alpha = SmoothStep01(0.0, QualiPbFadeInS, ElapsedS);
    }
    else if (ElapsedS > QualiPbDurationS - QualiPbFadeOutS)
    {
        Alpha = 1.0f - SmoothStep01(QualiPbDurationS - QualiPbFadeOutS, QualiPbDurationS, ElapsedS);
    }
    else
    {
        Alpha = 1.0f;
    }
}

FString FormatQualifyingPbBannerText(double BestLapTimeS)
{
    if (!FMath::IsFinite(BestLapTimeS) || BestLapTimeS <= 0.001)
    {
        return FString(TEXT("NEW BEST LAP"));
    }
    const int64 TotalMs = FMath::Max<int64>(1, FMath::RoundToInt64(BestLapTimeS * 1000.0));
    const int64 Ms = TotalMs % 1000;
    const int64 TotalSec = TotalMs / 1000;
    const int64 Sec = TotalSec % 60;
    const int64 Min = TotalSec / 60;
    return FString::Printf(TEXT("NEW BEST LAP \u00B7 %lld:%02lld.%03lld"), Min, Sec, Ms);
}

const TCHAR* FormatSpectateLeaderFinishedBannerText()
{
    return TEXT("LEADER FINISHED \u00B7 CHECKERED FLAG");
}

const TCHAR* FormatFinishSkipLabel()
{
    return TEXT("SKIP");
}

const TCHAR* FormatManualCooldownResultsLabel()
{
    return TEXT("RESULTS");
}

const TCHAR* FormatManualCooldownTagLabel()
{
    return TEXT("COOLDOWN LAP");
}
}
