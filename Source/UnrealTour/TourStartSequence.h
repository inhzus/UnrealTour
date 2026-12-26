#pragma once

#include "CoreMinimal.h"
#include "Misc/Parse.h"

// Shared pure-C++ 10.0-second FIA/GT7 five-red-lights standing start state machine.
// Zero UObject / World dependency so Mode, Physics, AI, HUD, Audio and headless
// automation tests consume one single source of truth (RFC-StandingStart-FiveRedLights).
namespace TourStart
{
    enum class ETourStartPhase : uint8
    {
        Staging    = 0, // [0.0,  5.0) s : Grid ready, 0 red lights, free revving, vehicle pinned
        RedLights  = 1, // [5.0,  9.0) s : Lights 1..4 illuminate at 1.0 s intervals, vehicle pinned
        AllRedHold = 2, // [9.0, 10.0) s : Light 5 illuminates, all 5 red lights held 1.0 s, vehicle pinned
        GoBanner   = 3, // [10.0, 11.5) s: Lights out & launch released, GO! banner fades out
        Active     = 4  // >= 11.5 s or skipped: normal race, start lights HUD hidden
    };

    enum class EStartEventKind : uint8
    {
        None        = 0,
        RedLightLit = 1, // LightIndex = 1..5
        LightsOutGo = 2  // T = 10.0 s release
    };

    struct FStartSequenceEvent
    {
        EStartEventKind Kind = EStartEventKind::None;
        int32 LightIndex = 0;
    };

    // Named SI timing constants aligned to deterministic 1 Hz FIA/GT7 standing-start cadence.
    struct FStartSequenceConfig
    {
        static constexpr int32 TotalRedLights      = 5;   // [Real] 5 FIA gantry red light pods
        static constexpr double StagingDurationS   = 5.0; // [Tuned] s, pre-lights grid staging & rev check
        static constexpr double RedLightIntervalS  = 1.0; // [Real] s, 1 Hz red-light cadence (5,6,7,8,9 s)
        static constexpr double AllRedHoldS        = 1.0; // [Tuned] s, deterministic all-5-red hold (9..10 s)
        static constexpr double TotalHoldDurationS =
            StagingDurationS + double(TotalRedLights - 1) * RedLightIntervalS + AllRedHoldS; // exact 10.0 s
        static constexpr double GoBannerHoldS      = 1.0; // [Tuned] s, full-opacity GO! flash (10..11 s)
        static constexpr double GoBannerFadeS      = 0.5; // [Tuned] s, smooth GO! fade-out (11..11.5 s)
        static constexpr double GoBannerTotalS     = GoBannerHoldS + GoBannerFadeS;

        static_assert(TotalHoldDurationS == 10.0, "Standing start hold duration must equal exactly 10.0 seconds.");
    };

    struct FTourStartSequenceState
    {
        ETourStartPhase Phase = ETourStartPhase::Active;
        bool bEnabled = false;
        double ElapsedS = 0.0;      // Sequence elapsed seconds (frozen while F1 Settings is open)
        double RaceElapsedS = 0.0;  // Race seconds elapsed since lights-out launch (0.0 while held)
        int32 LitRedLights = 0;     // [0..5]
        float GoBannerAlpha = 0.0f; // [0..1]

        bool IsHoldActive() const
        {
            return Phase == ETourStartPhase::Staging
                || Phase == ETourStartPhase::RedLights
                || Phase == ETourStartPhase::AllRedHold;
        }

        bool IsHudVisible() const { return Phase != ETourStartPhase::Active; }

        double RemainingToGoS() const
        {
            return IsHoldActive() ? FMath::Max(0.0, FStartSequenceConfig::TotalHoldDurationS - ElapsedS) : 0.0;
        }

        int32 CountdownCeilingSeconds() const
        {
            return IsHoldActive() ? FMath::Clamp(FMath::CeilToInt(RemainingToGoS() - 1.e-6), 1, 10) : 0;
        }

        void SkipImmediate()
        {
            bEnabled = false;
            Phase = ETourStartPhase::Active;
            ElapsedS = FStartSequenceConfig::TotalHoldDurationS + FStartSequenceConfig::GoBannerTotalS;
            RaceElapsedS = 0.0;
            LitRedLights = 0;
            GoBannerAlpha = 0.0f;
        }

        void Reset(bool bInEnabled)
        {
            if (!bInEnabled)
            {
                SkipImmediate();
                return;
            }
            bEnabled = true;
            Phase = ETourStartPhase::Staging;
            ElapsedS = 0.0;
            RaceElapsedS = 0.0;
            LitRedLights = 0;
            GoBannerAlpha = 0.0f;
        }

        FStartSequenceEvent Advance(double Dt, bool bPaused = false)
        {
            FStartSequenceEvent Ev;
            if (Dt <= 0.0 || bPaused) return Ev;
            if (!bEnabled)
            {
                RaceElapsedS += Dt;
                return Ev;
            }
            const double PrevElapsed = ElapsedS;
            const int32 PrevLit = LitRedLights;
            const bool bWasHolding = IsHoldActive();

            ElapsedS += Dt;
            if (ElapsedS < FStartSequenceConfig::StagingDurationS)
            {
                Phase = ETourStartPhase::Staging;
                LitRedLights = 0;
                GoBannerAlpha = 0.0f;
            }
            else if (ElapsedS < FStartSequenceConfig::TotalHoldDurationS)
            {
                const int32 NewLit = FMath::Clamp(
                    1 + int32(FMath::FloorToDouble((ElapsedS - FStartSequenceConfig::StagingDurationS + 1.e-9)
                        / FStartSequenceConfig::RedLightIntervalS)),
                    1, FStartSequenceConfig::TotalRedLights);
                LitRedLights = NewLit;
                Phase = (NewLit >= FStartSequenceConfig::TotalRedLights)
                    ? ETourStartPhase::AllRedHold : ETourStartPhase::RedLights;
                GoBannerAlpha = 0.0f;
                if (NewLit > PrevLit)
                {
                    Ev.Kind = EStartEventKind::RedLightLit;
                    Ev.LightIndex = NewLit;
                }
            }
            else
            {
                const double PostGoS = ElapsedS - FStartSequenceConfig::TotalHoldDurationS;
                RaceElapsedS = PostGoS;
                LitRedLights = 0;
                if (bWasHolding && PrevElapsed < FStartSequenceConfig::TotalHoldDurationS)
                {
                    Ev.Kind = EStartEventKind::LightsOutGo;
                    Ev.LightIndex = 0;
                }
                if (PostGoS < FStartSequenceConfig::GoBannerTotalS)
                {
                    Phase = ETourStartPhase::GoBanner;
                    GoBannerAlpha = (PostGoS <= FStartSequenceConfig::GoBannerHoldS)
                        ? 1.0f
                        : float(FMath::Clamp(1.0 - (PostGoS - FStartSequenceConfig::GoBannerHoldS)
                            / FStartSequenceConfig::GoBannerFadeS, 0.0, 1.0));
                }
                else
                {
                    Phase = ETourStartPhase::Active;
                    GoBannerAlpha = 0.0f;
                }
            }
            return Ev;
        }
    };

    // Resolves standing-start enablement with strict CI / benchmark auto-skip protection:
    //   1. -TourSkipStartCountdown  -> always skip
    //   2. -TourForceStartCountdown -> always enable (dedicated standing-start tests & HUD shots)
    //   3. Existing headless/automation/benchmark/capture/editor paths -> auto-skip
    //   4. Normal interactive gameplay (Solo, Race, Spectate, interactive AI) -> enabled (10.0 s)
    inline bool ShouldEnableFromCommandLine(
        const TCHAR* CmdLine, bool bIsEditor,
        bool bSmoke, bool bProbe, bool bLapTest, bool bPhoto,
        bool bStraight, bool bStraightTest, int32 AutoLapGoal)
    {
        if (!CmdLine) CmdLine = TEXT("");
        if (FParse::Param(CmdLine, TEXT("TourSkipStartCountdown")))
            return false;
        if (FParse::Param(CmdLine, TEXT("TourForceStartCountdown")))
            return true;
        FString HudShot;
        const bool bAutoSkip = bIsEditor || bSmoke || bProbe || bLapTest || bPhoto
            || bStraight || bStraightTest || AutoLapGoal > 0
            || FParse::Param(CmdLine, TEXT("TourManualReplay"))
            || FParse::Param(CmdLine, TEXT("TourGroundCheck"))
            || FParse::Param(CmdLine, TEXT("TourC4Replay"))
            || FParse::Param(CmdLine, TEXT("TourSettingsShot"))
            || FParse::Param(CmdLine, TEXT("TourMeasure"))
            || FParse::Param(CmdLine, TEXT("TourSequence"))
            || FParse::Param(CmdLine, TEXT("TourLookShots"))
            || (FParse::Value(CmdLine, TEXT("TourHudShot="), HudShot, false) && !HudShot.IsEmpty());
        return !bAutoSkip;
    }
}
