#pragma once

#include "CoreMinimal.h"
#include "TourHudPalette.h"
#include "TourSlateInvalidation.h"
#include "../TourDisplay.h"
#include "../TourRaceSession.h"
#include "../TourSettings.h"

namespace TourUI
{
enum class EStandingsGapMode : uint8
{
    GapToLeader = 0,
    IntervalToAhead = 1
};

enum class EGapTrend : uint8
{
    Steady  = 0,
    Closing = 1, // Gap shrinking (attacker catching car ahead)
    Opening = 2  // Gap growing (car ahead pulling away)
};

enum class EMfdPage : uint8
{
    Off = 0,
    Electronics = 1,
    TyresBrakes = 2,
    Relative = 3,
    Stint = 4,
    Count = 5
};

inline EMfdPage SanitizeMfdPage(uint8 Raw)
{
    return (Raw < uint8(EMfdPage::Count)) ? EMfdPage(Raw) : EMfdPage::Off;
}

// HUD 2.3B: Pure visibility contract for HUD Profile presets (Full / Minimal / Off).
// Minimal retains core Driving Strip, Priority Alerts, Proximity Radar, and 5-Red-Lights Start Gantry
// (plus transient D-pad BB/TC/ABS auto-popup when actively adjusted) while cleanly hiding Standings,
// Top-Right Timing Header, Minimap/Wind Footer, Delta Bar, and Pinned MFD (~55% fewer Slate draw elements).
struct FHudProfileVisibility
{
    bool bShowDrivingStrip = false;
    bool bShowPriorityAlerts = false;
    bool bShowProximityRadar = false;
    bool bShowStartLights = true;
    bool bShowStandings = false;
    bool bShowTimingHeader = false;
    bool bShowMinimap = false;
    bool bShowDeltaBar = false;
    bool bShowPinnedMfd = false;
    bool bShowTransientMfdPopup = false;
    bool bShowSpectateBroadcast = false;
};

inline FHudProfileVisibility EvaluateHudProfileVisibility(TourSettings::EHudProfile Profile)
{
    FHudProfileVisibility V;
    V.bShowStartLights = true;
    switch (Profile)
    {
        case TourSettings::EHudProfile::Full:
            V.bShowDrivingStrip = true;
            V.bShowPriorityAlerts = true;
            V.bShowProximityRadar = true;
            V.bShowStandings = true;
            V.bShowTimingHeader = true;
            V.bShowMinimap = true;
            V.bShowDeltaBar = true;
            V.bShowPinnedMfd = true;
            V.bShowTransientMfdPopup = true;
            V.bShowSpectateBroadcast = true;
            break;
        case TourSettings::EHudProfile::Minimal:
            V.bShowDrivingStrip = true;
            V.bShowPriorityAlerts = true;
            V.bShowProximityRadar = true;
            V.bShowStandings = false;
            V.bShowTimingHeader = false;
            V.bShowMinimap = false;
            V.bShowDeltaBar = false;
            V.bShowPinnedMfd = false;
            V.bShowTransientMfdPopup = true;
            V.bShowSpectateBroadcast = true;
            break;
        case TourSettings::EHudProfile::Off:
        default:
            break;
    }
    return V;
}

struct FBroadcastBattleView
{
    bool bVisible = false;
    int32 BattleForPosition = 1;
    int32 DefenderCarIndex = INDEX_NONE;
    int32 AttackerCarIndex = INDEX_NONE;
    FString HeaderText;          // e.g. "BATTLE FOR P2"
    FString DefenderPosText;     // e.g. "P2"
    FString DefenderNumText;     // e.g. "#44"
    FString DefenderCode;        // e.g. "WEB"
    FString DefenderVehicleTag;  // e.g. "M4"
    C DefenderLiveryColor = RaceHud::NeutralBar;
    bool bDefenderIsFocus = false;
    FString AttackerPosText;     // e.g. "P3"
    FString AttackerNumText;     // e.g. "#83"
    FString AttackerCode;        // e.g. "CON"
    FString AttackerVehicleTag;  // e.g. "AMG"
    C AttackerLiveryColor = RaceHud::NeutralBar;
    bool bAttackerIsFocus = false;
    FString GapText;             // e.g. "+0.382 s"
    double GapSeconds = 0.0;
    EGapTrend GapTrend = EGapTrend::Steady;
    bool bSideBySide = false;
    bool bInvolvesFocus = false;
    bool bDirectorSynced = false;
    float Opacity = 1.f;
    FTourHudRect RectDesign;
};

struct FBroadcastBattleHysteresisState
{
    bool bLatched = false;
    bool bDirectorOwned = false;
    int32 LatchedDefCarIndex = INDEX_NONE;
    int32 LatchedAtkCarIndex = INDEX_NONE;
    int32 LastFocusCarIndex = INDEX_NONE;
    uint32 LastTvCameraCutId = 0;
    bool bHasLastCutId = false;
    double HoldElapsedS = 0.0;
    float Opacity = 0.f;
    FBroadcastBattleView LastRenderedView;

    void Reset()
    {
        *this = FBroadcastBattleHysteresisState{};
    }
};

// Item 683: Session-owned 1.0 Hz (1.0 s) phase-locked Standings Tower display latch.
// Latches rank order AND GAP/INT timing together on the 1.0 s beat so side-by-side battles
// never flicker mid-second and mid-second STourSlowRailLayer repaints (F3 PerfOverlay, MFD
// Pages 2-4, Weather/Wind, Spectate Focus Car switch) never leak mid-second GAP updates.
// Immediate 0-frame refresh occurs ONLY on hard lifecycle transitions: first valid sample,
// run reset, bGridHold entry/exit, StandingsCount change, or GAP<->INT manual toggle.
struct FTourStandingsDisplayLatch
{
    TourSlateInvalidation::FTourPhaseLockedCadenceClock Clock;
    TArray<TourRace::FCarStanding> LatchedRows;
    EStandingsGapMode LastGapMode = EStandingsGapMode::GapToLeader;
    bool bLastGridHold = false;
    bool bHasLatchedSnapshot = false;

    FTourStandingsDisplayLatch()
    {
        Clock.IntervalSec = TourSlateInvalidation::StandingsGapRefreshIntervalSec;
        Clock.SafetyIntervalSec = TourSlateInvalidation::StandingsGapRefreshIntervalSec;
    }

    void Reset()
    {
        Clock.Reset();
        Clock.IntervalSec = TourSlateInvalidation::StandingsGapRefreshIntervalSec;
        Clock.SafetyIntervalSec = TourSlateInvalidation::StandingsGapRefreshIntervalSec;
        LatchedRows.Reset();
        LastGapMode = EStandingsGapMode::GapToLeader;
        bLastGridHold = false;
        bHasLatchedSnapshot = false;
    }

    bool Update(
        double NowSec,
        const TArray<TourRace::FCarStanding>& LiveRows,
        EStandingsGapMode GapMode,
        bool bGridHold)
    {
        if (LiveRows.Num() == 0)
        {
            const bool bHadData = bHasLatchedSnapshot || (LatchedRows.Num() > 0);
            Reset();
            return bHadData;
        }

        if (bHasLatchedSnapshot && Clock.bInitialized && (NowSec + 1.0e-3 < Clock.LastPaintTimeSec))
        {
            Clock.Reset();
        }

        const bool bFirstSample = !bHasLatchedSnapshot || !Clock.bInitialized;
        const bool bCountChanged = (LiveRows.Num() != LatchedRows.Num());
        const bool bGridHoldChanged = (bGridHold != bLastGridHold);
        const bool bGapModeChanged = (GapMode != LastGapMode);
        const bool bHardTransition = bFirstSample || bCountChanged || bGridHoldChanged || bGapModeChanged;

        Clock.IntervalSec = TourSlateInvalidation::StandingsGapRefreshIntervalSec;
        Clock.SafetyIntervalSec = TourSlateInvalidation::StandingsGapRefreshIntervalSec;

        const TourSlateInvalidation::FTourPhaseLockedCadenceDecision Decision = Clock.Evaluate(
            NowSec,
            bFirstSample,
            bHardTransition,
            /*bContinuousDirty=*/true,
            /*bLiveRaceHeartbeatActive=*/false,
            /*bDeterministicImmediate=*/false);

        if (Decision.bShouldRepaint)
        {
            LatchedRows = LiveRows;
            LastGapMode = GapMode;
            bLastGridHold = bGridHold;
            bHasLatchedSnapshot = true;
            return true;
        }

        return false;
    }

    const TArray<TourRace::FCarStanding>& GetDisplayedRows(const TArray<TourRace::FCarStanding>& FallbackLiveRows) const
    {
        return bHasLatchedSnapshot ? LatchedRows : FallbackLiveRows;
    }
};
} // namespace TourUI

// HUD 2.3B: Session-owned HUD runtime state (owned by ATourDriver, zero process-global mutable HUD statics).
// Per-car continuous delta snapshots live directly inside FTourTelemetry::ContinuousDelta, eliminating
// GContinuousDeltaMap, GMfdPinnedPage, GStandingsGapMode, GSpectateBroadcastHudEnabled, and GetBroadcastBattleStateMap.
struct FTourHudRuntimeState
{
    TourUI::EMfdPage MfdPinnedPage = TourUI::EMfdPage::Off;
    TourUI::EStandingsGapMode StandingsGapMode = TourUI::EStandingsGapMode::GapToLeader;
    bool bSpectateBroadcastHudEnabled = true;
    mutable TourUI::FBroadcastBattleHysteresisState BroadcastBattleState;
    mutable TourUI::FTourStandingsDisplayLatch StandingsLatch;

    // Resets transient per-run HUD state (battle hysteresis latch/opacity & standings 1 Hz display latch)
    // on restart/grid return, while keeping user-selected display toggles (MfdPinnedPage, StandingsGapMode,
    // SpectateBroadcastHud).
    void ResetRun()
    {
        BroadcastBattleState.Reset();
        StandingsLatch.Reset();
    }

    // Resets all session HUD state including user preferences back to factory defaults.
    void ResetAll()
    {
        MfdPinnedPage = TourUI::EMfdPage::Off;
        StandingsGapMode = TourUI::EStandingsGapMode::GapToLeader;
        bSpectateBroadcastHudEnabled = true;
        BroadcastBattleState.Reset();
        StandingsLatch.Reset();
    }

    void SyncFromSettings(const TourSettings::FTourSettings& Settings)
    {
        MfdPinnedPage = TourUI::SanitizeMfdPage(Settings.MfdPinnedPage);
        StandingsGapMode = (Settings.StandingsGapMode == 1)
            ? TourUI::EStandingsGapMode::IntervalToAhead
            : TourUI::EStandingsGapMode::GapToLeader;
        bSpectateBroadcastHudEnabled = Settings.bSpectateBroadcastHud;
    }

    TourUI::EMfdPage GetMfdPinnedPage() const
    {
        return MfdPinnedPage;
    }

    void SetMfdPinnedPage(TourUI::EMfdPage Page)
    {
        const int32 Raw = int32(Page);
        MfdPinnedPage = (Raw >= 0 && Raw < int32(TourUI::EMfdPage::Count))
            ? Page
            : TourUI::EMfdPage::Off;
    }

    TourUI::EMfdPage CycleMfdPage(int32 Delta = 1)
    {
        const int32 Count = int32(TourUI::EMfdPage::Count);
        const int32 Step = (Delta >= 0) ? 1 : -1;
        const int32 Next = (int32(MfdPinnedPage) + Step + Count) % Count;
        MfdPinnedPage = TourUI::EMfdPage(Next);
        return MfdPinnedPage;
    }

    TourUI::EStandingsGapMode GetStandingsGapMode() const
    {
        return StandingsGapMode;
    }

    void SetStandingsGapMode(TourUI::EStandingsGapMode Mode)
    {
        StandingsGapMode = Mode;
    }

    TourUI::EStandingsGapMode ToggleStandingsGapMode()
    {
        StandingsGapMode = (StandingsGapMode == TourUI::EStandingsGapMode::GapToLeader)
            ? TourUI::EStandingsGapMode::IntervalToAhead
            : TourUI::EStandingsGapMode::GapToLeader;
        return StandingsGapMode;
    }

    bool IsSpectateBroadcastHudEnabled() const
    {
        return bSpectateBroadcastHudEnabled;
    }

    void SetSpectateBroadcastHudEnabled(bool bEnabled)
    {
        bSpectateBroadcastHudEnabled = bEnabled;
    }

    bool ToggleSpectateBroadcastHud()
    {
        bSpectateBroadcastHudEnabled = !bSpectateBroadcastHudEnabled;
        return bSpectateBroadcastHudEnabled;
    }
};
