#include "TourDisplayInternal.h"

namespace TourUI
{
void FPanel::Broadcast(const ATourDriver& Car) const
{
    if (!Car.Settings.bHud)
    {
        DrawStartLights(Car);
        DrawPerfOverlay(Car);
        return;
    }
    const auto* View=Car.GetFocusedCar();
    if (!View) View=&Car;

    const int32 FocusRank=DrawRaceOrder(Car,View);
    DrawLapTimerAndAlerts(View);
    DrawMinimap(Car,View);
    DrawControlBar(Car,View,FocusRank);
    DrawInstrumentCluster(Car,View);
    DrawStartLights(Car);
    DrawPerfOverlay(Car);
}
}
