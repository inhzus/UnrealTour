#include "TourDisplayInternal.h"

namespace TourUI
{
void FPanel::Broadcast(const ATourDriver& Car) const
{
    if (!Car.Settings.bHud)
    {
        DrawStartLights(Car);
        DrawPerfOverlay(Car);
        DrawPhysicsDebug(Car);
        return;
    }
    const auto* View=Car.GetFocusedCar();
    if (!View) View=&Car;

    DrawRaceOrder(Car,View);
    DrawLapTimerAndAlerts(Car,View);
    DrawMinimap(Car,View);
    DrawWeatherStrip(Car,View);
    DrawInstrumentCluster(Car,View);
    DrawProximityRadar(Car,View);
    DrawStartLights(Car);
    DrawPerfOverlay(Car);
    DrawPhysicsDebug(Car);
}
}
