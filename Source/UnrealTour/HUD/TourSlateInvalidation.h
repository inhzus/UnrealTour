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
        SetCanCache(TourSlateInvalidation::ShouldAllowInvalidationCaching(
            TourSlateInvalidation::IsSlateRenderingOffScreen()));
    }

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
        if (TourSlateInvalidation::IsSlateRenderingOffScreen() && GetCanCache())
        {
            MutableThis->SetCanCache(false);
        }
        else if (!bHadPrepass && GetCanCache())
        {
            // Safety net: if Slate painted this panel without a preceding CustomPrepass()
            // (e.g., hidden/offscreen window or direct paint outside visible window prepass),
            // force slow-path recache so stale CachedElementData is never replayed.
            MutableThis->InvalidateRootLayout(this);
        }

        return SInvalidationPanel::OnPaint(
            Args, AllottedGeometry, MyCullingRect, OutDrawElements, LayerId, InWidgetStyle, bParentEnabled);
    }

private:
    mutable bool bPrepassedSinceLastPaint = false;
    mutable uint64 LastPrepassFrameCounter = MAX_uint64;
};
