#include "TourDisplayInternal.h"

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

    // 9-anchor responsive layout:
    //   TopLeft      : Standings Tower + Left Auto/Spectate Footer + F3 PerfOverlay
    //   TopCenter    : Start Lights + Continuous Delta Bar + Priority/FIA/Checkered Banners
    //   TopRight     : Timing Header (internal override) + Circuit Minimap + Weather Strip
    //   BottomCenter : Instrument Strip + Option A Proximity Radar + Spectate Focus Badge
    //   BottomLeft   : TV CAM Zone Badge (internal override inside DrawInstrumentCluster)
    WithHudAnchor(EHudAnchor::TopLeft).DrawRaceOrder(Car, View);
    WithHudAnchor(EHudAnchor::TopCenter).DrawLapTimerAndAlerts(Car, View);
    WithHudAnchor(EHudAnchor::TopRight).DrawMinimap(Car, View);
    WithHudAnchor(EHudAnchor::TopRight).DrawWeatherStrip(Car, View);
    WithHudAnchor(EHudAnchor::BottomCenter).DrawInstrumentCluster(Car, View);
    WithHudAnchor(EHudAnchor::BottomCenter).DrawProximityRadar(Car, View);
    WithHudAnchor(EHudAnchor::TopCenter).DrawStartLights(Car);
    WithHudAnchor(EHudAnchor::TopLeft).DrawPerfOverlay(Car);
    WithHudAnchor(Car.IsPhysicsDebugCompact() ? EHudAnchor::TopRight : EHudAnchor::MiddleCenter).DrawPhysicsDebug(Car);
}
}
