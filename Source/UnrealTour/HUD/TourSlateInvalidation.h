#pragma once

#include "CoreMinimal.h"
#include "Framework/Application/SlateApplication.h"
#include "Widgets/SInvalidationPanel.h"

namespace TourSlateInvalidation
{
    inline bool IsSlateRenderingOffScreen()
    {
        return FSlateApplication::IsInitialized()
            && FSlateApplication::Get().IsRenderingOffScreen();
    }

    // UE 5.9 FSlateApplication::PrepassWindowAndChildren() only runs Window->SlatePrepass()
    // when Window->IsVisible() is true, ignoring bRenderOffScreen (where MakeWindow creates a
    // dummy FGenericWindow whose IsVisible() always returns false). Meanwhile PrivateDrawWindows()
    // still paints offscreen windows, so an active SInvalidationPanel never runs CustomPrepass() ->
    // ProcessInvalidation() and PaintFastPath() replays the first frame's cached HUD indefinitely.
    inline bool ShouldAllowInvalidationCaching(bool bRenderingOffScreen)
    {
        return !bRenderingOffScreen;
    }

    // Perf 2.3 Wave 2.3B (Pillar C1): Tiered dual STourInvalidationPanel caching policy.
    // Slow-rail panels driven by deterministic FSlowHudDirtyKey opt into inline prepass when
    // offscreen so both live visible-window play AND offscreen GPU/CSV captures hit the Slate
    // fast-path cache without ever replaying stale data (+0.0 MB VRAM; zero SRetainerWidget).
    inline bool ShouldAllowTieredPanelCaching(bool bRenderingOffScreen, bool bAllowOffscreenInlinePrepass)
    {
        return !bRenderingOffScreen || bAllowOffscreenInlinePrepass;
    }

    inline constexpr double FastDynamicHudIntervalSec = 1.0 / 60.0;
    inline constexpr double SlowRailBroadcastIntervalSec = 0.25; // Option-A phase-locked 4.0 Hz broadcast cadence
    inline constexpr double StandingsGapRefreshIntervalSec = 1.0; // Phase-locked 1.0 Hz standings order & GAP/INT display latch
    inline constexpr double SlowRailSafetyRefreshIntervalSec = 1.0;
    inline constexpr int32 DualHudSlowRailLayerSpan = 24;

    // Active racing HUD repaints at 60 Hz wall-clock cadence during normal live play, and on
    // every frame during automation testing, fixed-timestep simulation, or offscreen capture.
    inline bool ShouldRepaintActiveHud(
        double ElapsedWallClockSec,
        double TargetIntervalSec,
        bool bAutomationTesting,
        bool bFixedTimeStep,
        bool bRenderingOffScreen)
    {
        return bAutomationTesting
            || bFixedTimeStep
            || bRenderingOffScreen
            || (ElapsedWallClockSec >= TargetIntervalSec);
    }

    // Wave 2.2C (C1) + Item 646: Non-conflicting tiered HUD panel invalidation cadence helpers.
    enum class ETourHudCadenceTier : uint8
    {
        Dynamic60Hz  = 0, // RPM, speed, pedals, proximity radar, live delta bar, Battle Bar
        Medium5Hz    = 1, // Legacy 5 Hz slow-rail ceiling (0.20 s)
        Slow2Hz      = 2, // Weather/Wind footer strip, session timer (0.50 s)
        StaticOnly   = 3, // Minimap circuit polyline (dirty only on track/layout change)
        Broadcast4Hz = 4, // Phase-locked 4.0 Hz (0.25 s) GTWC/ACC broadcast slow-rail cadence
    };

    inline constexpr double ResolveCadenceIntervalSec(ETourHudCadenceTier Tier)
    {
        switch (Tier)
        {
        case ETourHudCadenceTier::Broadcast4Hz: return SlowRailBroadcastIntervalSec;
        case ETourHudCadenceTier::Medium5Hz:    return 0.20;
        case ETourHudCadenceTier::Slow2Hz:      return 0.50;
        case ETourHudCadenceTier::StaticOnly:   return 1.0e9;
        case ETourHudCadenceTier::Dynamic60Hz:
        default:                                return 1.0 / 60.0;
        }
    }

    struct FTourPhaseLockedCadenceDecision
    {
        bool bShouldRepaint = false;
        bool bDiscreteTrigger = false;
        bool bContinuousTrigger = false;
        bool bSafetyHeartbeatTrigger = false;
    };

    // Option-A phase-locked slow-rail cadence clock:
    // - Advances NextContinuousTickSec on an exact remainder-carrying grid (+IntervalSec, with
    //   a >2-interval hitch snap-forward) to eliminate wait-then-reset phase drift.
    // - Keeps 0-frame discrete invalidations completely decoupled so rank/focus/MFD/weather
    //   transitions never reset or shift the continuous 4.0 Hz beat.
    // - Enforces a bounded SafetyIntervalSec (1.0 s) heartbeat during active multi-car racing
    //   while remaining at 0 Hz (100% PaintFastPath cache hit) on static/idle/paused screens.
    struct FTourPhaseLockedCadenceClock
    {
        double IntervalSec = SlowRailBroadcastIntervalSec;
        double SafetyIntervalSec = SlowRailSafetyRefreshIntervalSec;
        double NextContinuousTickSec = -1.0;
        double LastPaintTimeSec = -1.0;
        bool bInitialized = false;

        void Reset()
        {
            NextContinuousTickSec = -1.0;
            LastPaintTimeSec = -1.0;
            bInitialized = false;
        }

        FTourPhaseLockedCadenceDecision Evaluate(
            double NowSec,
            bool bForceInvalidate,
            bool bDiscreteDirty,
            bool bContinuousDirty,
            bool bLiveRaceHeartbeatActive,
            bool bDeterministicImmediate)
        {
            FTourPhaseLockedCadenceDecision Out;
            const double SafeInterval = FMath::Max(1.0e-3, IntervalSec);
            const double SafeSafety = FMath::Max(SafeInterval, SafetyIntervalSec);

            if (!bInitialized || bForceInvalidate)
            {
                bInitialized = true;
                NextContinuousTickSec = NowSec + SafeInterval;
                LastPaintTimeSec = NowSec;
                Out.bShouldRepaint = true;
                Out.bDiscreteTrigger = true;
                return Out;
            }

            bool bGridTickReached = false;
            if (NowSec >= (NextContinuousTickSec - 1.0e-6))
            {
                bGridTickReached = true;
                const double BehindSec = NowSec - NextContinuousTickSec;
                if (BehindSec > SafeInterval * 2.0)
                {
                    NextContinuousTickSec = NowSec + SafeInterval;
                }
                else
                {
                    NextContinuousTickSec += SafeInterval;
                    if (NextContinuousTickSec <= NowSec)
                    {
                        NextContinuousTickSec += SafeInterval;
                    }
                }
            }

            if (bDiscreteDirty)
            {
                // Immediate 0-frame repaint WITHOUT mutating NextContinuousTickSec.
                LastPaintTimeSec = NowSec;
                Out.bShouldRepaint = true;
                Out.bDiscreteTrigger = true;
                if (bGridTickReached && bContinuousDirty)
                {
                    Out.bContinuousTrigger = true;
                }
                return Out;
            }

            if (bDeterministicImmediate && bContinuousDirty)
            {
                LastPaintTimeSec = NowSec;
                Out.bShouldRepaint = true;
                Out.bContinuousTrigger = true;
                return Out;
            }

            if (bGridTickReached)
            {
                if (bContinuousDirty)
                {
                    LastPaintTimeSec = NowSec;
                    Out.bShouldRepaint = true;
                    Out.bContinuousTrigger = true;
                    return Out;
                }
                if (bLiveRaceHeartbeatActive
                    && (NowSec - LastPaintTimeSec) >= (SafeSafety - 1.0e-6))
                {
                    LastPaintTimeSec = NowSec;
                    Out.bShouldRepaint = true;
                    Out.bSafetyHeartbeatTrigger = true;
                    return Out;
                }
            }

            return Out;
        }
    };

    struct FTourHudPanelCadenceGate
    {
        ETourHudCadenceTier Tier = ETourHudCadenceTier::Medium5Hz;
        double LastRefreshTimeSec = -1.0;
        uint64 LastDataHash = 0;
        bool bInitialized = false;

        bool ShouldRefresh(double NowSec, uint64 DataHash, bool bForceEveryFrame = false)
        {
            if (bForceEveryFrame || !bInitialized || DataHash != LastDataHash)
            {
                bInitialized = true;
                LastRefreshTimeSec = NowSec;
                LastDataHash = DataHash;
                return true;
            }
            if ((NowSec - LastRefreshTimeSec) >= ResolveCadenceIntervalSec(Tier))
            {
                LastRefreshTimeSec = NowSec;
                return true;
            }
            return false;
        }

        void Reset()
        {
            LastRefreshTimeSec = -1.0;
            LastDataHash = 0;
            bInitialized = false;
        }
    };
}

class STourInvalidationPanel final : public SInvalidationPanel
{
public:
    SLATE_BEGIN_ARGS(STourInvalidationPanel) {}
        SLATE_DEFAULT_SLOT(FArguments, Content)
    SLATE_END_ARGS()

    void Construct(const FArguments& InArgs)
    {
        SInvalidationPanel::FArguments BaseArgs;
        BaseArgs._Content = InArgs._Content;
        SInvalidationPanel::Construct(BaseArgs);
        SyncCachingPolicy();
    }

    void SyncCachingPolicy()
    {
        SetCanCache(TourSlateInvalidation::ShouldAllowTieredPanelCaching(
            TourSlateInvalidation::IsSlateRenderingOffScreen(),
            bAllowOffscreenInlinePrepass));
    }

    void SetAllowOffscreenInlinePrepass(bool bEnable)
    {
        if (bAllowOffscreenInlinePrepass != bEnable)
        {
            bAllowOffscreenInlinePrepass = bEnable;
            SyncCachingPolicy();
        }
    }

    bool GetAllowOffscreenInlinePrepass() const { return bAllowOffscreenInlinePrepass; }

    virtual bool CustomPrepass(float LayoutScaleMultiplier) override
    {
        const uint64 CurrentFrame = GFrameCounter;
        const bool bRepeatedSameFramePrepass =
            bPrepassedSinceLastPaint && (LastPrepassFrameCounter == CurrentFrame);
        const bool bSkippedPaintFromEarlierFrame =
            bPrepassedSinceLastPaint && (LastPrepassFrameCounter != CurrentFrame);
        bPrepassedSinceLastPaint = true;
        LastPrepassFrameCounter = CurrentFrame;

        if (!GetCanCache())
        {
            return true;
        }

        if (NeedsPrepass() || bSkippedPaintFromEarlierFrame)
        {
            SetNeedsSlowPath(true);
        }
#if UE_SLATE_WITH_DYNAMIC_INVALIDATION
        else if (!NeedsSlowPath())
        {
            if (!SupportsInvalidationRecursive(EInvalidationStrategy::UseCachedValue))
            {
                SetNeedsSlowPath(true);
            }
        }
#endif

        // UE 5.9 SScaleBox(EStretch::ScaleToFit) runs TWO prepasses on its child subtree in a
        // single frame before OnPaint() (normalizing prepass + final scaled prepass). Pass 1
        // already ran ProcessInvalidation() and moved all dirty widgets (Paint, Layout, Prepass,
        // ChildOrder, Visibility) into FinalUpdateList while emptying WidgetsNeedingPostUpdate.
        // Calling ProcessInvalidation() a second time on Pass 2 while on the fast path executes
        // FinalUpdateList.Reset(0) and wipes out every queued repaint before OnPaint() runs.
        // Skip the redundant same-frame ProcessInvalidation() when already on the fast path so
        // FinalUpdateList from Pass 1 stays 100% intact; escalate to slow path if an earlier
        // frame prepassed without painting, and still prepass children on slow path.
        if (!bRepeatedSameFramePrepass || NeedsSlowPath())
        {
            ProcessInvalidation();
        }
        if (NeedsSlowPath())
        {
            FChildren* Children = SCompoundWidget::GetChildren();
            Prepass_ChildLoop(LayoutScaleMultiplier, Children);
        }
        return false;
    }

    virtual int32 OnPaint(
        const FPaintArgs& Args,
        const FGeometry& AllottedGeometry,
        const FSlateRect& MyCullingRect,
        FSlateWindowElementList& OutDrawElements,
        int32 LayerId,
        const FWidgetStyle& InWidgetStyle,
        bool bParentEnabled) const override
    {
        const bool bHadPrepass = bPrepassedSinceLastPaint;
        bPrepassedSinceLastPaint = false;

        STourInvalidationPanel* MutableThis = const_cast<STourInvalidationPanel*>(this);
        if (TourSlateInvalidation::IsSlateRenderingOffScreen() && !bAllowOffscreenInlinePrepass && GetCanCache())
        {
            MutableThis->SetCanCache(false);
        }
        else if (!bHadPrepass && GetCanCache())
        {
            if (bAllowOffscreenInlinePrepass)
            {
                // Perf 2.3 Wave 2.3B (Pillar C1): Offscreen windows skip Window->SlatePrepass().
                // Running SlatePrepass inline on this panel processes queued Paint/Layout invalidations
                // so unchanged dirty-key frames hit PaintFastPath while dirty frames repaint immediately.
                const float LayoutScale = FMath::Max(
                    0.25f, AllottedGeometry.GetAccumulatedLayoutTransform().GetScale());
                MutableThis->SlatePrepass(LayoutScale);
                bPrepassedSinceLastPaint = false;
            }
            else
            {
                // Safety net: if Slate painted this panel without a preceding CustomPrepass()
                // (e.g., hidden/offscreen window or direct paint outside visible window prepass),
                // force slow-path recache so stale CachedElementData is never replayed.
                MutableThis->InvalidateRootLayout(this);
            }
        }

        return SInvalidationPanel::OnPaint(
            Args, AllottedGeometry, MyCullingRect, OutDrawElements, LayerId, InWidgetStyle, bParentEnabled);
    }

private:
    bool bAllowOffscreenInlinePrepass = false;
    mutable bool bPrepassedSinceLastPaint = false;
    mutable uint64 LastPrepassFrameCounter = MAX_uint64;
};
