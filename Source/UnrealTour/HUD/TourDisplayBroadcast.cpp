#include "TourDisplayInternal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

namespace TourUI
{
void FPanel::Broadcast(const ATourDriver& Car) const
{
    if (!Car.Settings.bHud)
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
                || PreviewMode.Equals(TEXT("broadcast_ev"), ESearchCase::IgnoreCase)))
        {
            bBroadcastPreview = true;
        }
    }
#endif
    const bool bUseBroadcastHud = (Car.IsSpectatorSession() && IsSpectateBroadcastHudEnabled()) || bBroadcastPreview;

    // 9-anchor responsive layout:
    //   TopLeft      : Standings Tower + Left Auto/Spectate Footer + F3 PerfOverlay
    //   TopCenter    : Start Lights + Continuous Delta Bar (driving) + Priority/FIA/Checkered Banners
    //   TopRight     : Timing Header (internal override) + Full-Width Minimap + Integrated 28 px Weather/Wind Footer
    //   BottomCenter : Driving Strip + Radar OR GTWC Spectate Broadcast Lower-Third + Battle Bar
    //   BottomRight  : Single-Slot D-Pad MFD (driving only; hidden in Spectate Broadcast mode)
    //   BottomLeft   : TV CAM Zone Badge
    WithHudAnchor(EHudAnchor::TopLeft).DrawRaceOrder(Car, View);
    WithHudAnchor(EHudAnchor::TopCenter).DrawLapTimerAndAlerts(Car, View);
    WithHudAnchor(EHudAnchor::TopRight).DrawMinimap(Car, View);
    if (bUseBroadcastHud)
    {
        WithHudAnchor(EHudAnchor::BottomCenter).DrawSpectateBroadcast(Car, View);
    }
    else
    {
        WithHudAnchor(EHudAnchor::BottomCenter).DrawInstrumentCluster(Car, View);
        WithHudAnchor(EHudAnchor::BottomCenter).DrawProximityRadar(Car, View);
        WithHudAnchor(EHudAnchor::BottomRight).DrawMfdSlot(Car, View);
    }
    WithHudAnchor(EHudAnchor::TopCenter).DrawStartLights(Car);
    WithHudAnchor(EHudAnchor::TopLeft).DrawPerfOverlay(Car);
    WithHudAnchor(Car.IsPhysicsDebugCompact() ? EHudAnchor::TopRight : EHudAnchor::MiddleCenter).DrawPhysicsDebug(Car);
}
}
