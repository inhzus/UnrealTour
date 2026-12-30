#include "TourDisplayInternal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

namespace TourUI
{
void FPanel::DrawSlowRailHud(const ATourDriver& Car, const ATourDriver* View, bool bUseBroadcastHud) const
{
    if (!View) View = &Car;
    const FHudProfileVisibility Vis = EvaluateHudProfileVisibility(Car.Settings.HudProfile);
    // Slow-rail (2-10 Hz) panels: Standings Tower + Left Footer, PerfOverlay,
    // Static Minimap track outline + Weather/Wind Footer, and Single-Slot MFD (driving).
    if (Vis.bShowStandings)
    {
        WithHudAnchor(EHudAnchor::TopLeft).DrawRaceOrder(Car, View);
    }
    if (Vis.bShowMinimap)
    {
        WithHudAnchor(EHudAnchor::TopRight).DrawMinimapStaticTrackAndWind(Car, View);
    }
    if (!bUseBroadcastHud && (Vis.bShowPinnedMfd || Vis.bShowTransientMfdPopup))
    {
        WithHudAnchor(EHudAnchor::BottomRight).DrawMfdSlot(Car, View);
    }
    WithHudAnchor(EHudAnchor::TopLeft).DrawPerfOverlay(Car);
}

void FPanel::DrawFastDynamicHud(const ATourDriver& Car, const ATourDriver* View, bool bUseBroadcastHud) const
{
    if (!View) View = &Car;
    const FHudProfileVisibility Vis = EvaluateHudProfileVisibility(Car.Settings.HudProfile);
    // Fast-dynamic (60 Hz) panels: Timing Clock/Delta/Alerts, Live Minimap Car Dots,
    // Driving Strip + Radar OR GTWC Broadcast Lower-Third + Battle Bar + TV CAM Badge,
    // Start Lights, and PhysicsDebug.
    if (Vis.bShowTimingHeader || Vis.bShowDeltaBar || Vis.bShowPriorityAlerts)
    {
        WithHudAnchor(EHudAnchor::TopCenter).DrawLapTimerAndAlerts(Car, View);
    }
    if (Vis.bShowMinimap)
    {
        WithHudAnchor(EHudAnchor::TopRight).DrawMinimapCarMarkers(Car, View);
    }
    if (bUseBroadcastHud)
    {
        if (Vis.bShowSpectateBroadcast)
        {
            WithHudAnchor(EHudAnchor::BottomCenter).DrawSpectateBroadcast(Car, View);
        }
    }
    else
    {
        if (Vis.bShowDrivingStrip)
        {
            WithHudAnchor(EHudAnchor::BottomCenter).DrawInstrumentCluster(Car, View);
        }
        if (Vis.bShowProximityRadar)
        {
            WithHudAnchor(EHudAnchor::BottomCenter).DrawProximityRadar(Car, View);
        }
    }
    WithHudAnchor(EHudAnchor::TopCenter).DrawStartLights(Car);
    WithHudAnchor(Car.IsPhysicsDebugCompact() ? EHudAnchor::TopRight : EHudAnchor::MiddleCenter).DrawPhysicsDebug(Car);
}

void FPanel::Broadcast(const ATourDriver& Car) const
{
    if (!Car.Settings.IsHudEnabled())
    {
        WithHudAnchor(EHudAnchor::TopCenter).DrawStartLights(Car);
        WithHudAnchor(EHudAnchor::TopLeft).DrawPerfOverlay(Car);
        WithHudAnchor(Car.IsPhysicsDebugCompact() ? EHudAnchor::TopRight : EHudAnchor::MiddleCenter).DrawPhysicsDebug(Car);
        return;
    }
    const auto* View = Car.GetFocusedCar();
    if (!View) View = &Car;

    bool bBroadcastPreview = false;
#if WITH_DEV_AUTOMATION_TESTS
    {
        FString PreviewMode;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
            && (PreviewMode.Equals(TEXT("broadcast"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("broadcast_battle"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("broadcast_wet"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("broadcast_ev"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase)
                || PreviewMode.Equals(TEXT("hud22_ev"), ESearchCase::IgnoreCase)))
        {
            bBroadcastPreview = true;
        }
    }
#endif
    const bool bUseBroadcastHud = (Car.IsSpectatorSession() && Car.GetHudRuntimeState().IsSpectateBroadcastHudEnabled()) || bBroadcastPreview;

    // 9-anchor responsive layout partitioned into Slow-Rail + Fast-Dynamic entry points for Perf 2.3B.
    DrawSlowRailHud(Car, View, bUseBroadcastHud);
    DrawFastDynamicHud(Car, View, bUseBroadcastHud);
}
}
