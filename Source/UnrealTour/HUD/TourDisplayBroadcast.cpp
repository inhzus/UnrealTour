#include "TourDisplayInternal.h"

namespace TourUI
{
void FPanel::Broadcast(const ATourDriver& Car) const
{
    const auto* View=Car.GetFocusedCar();
    if (!View) View=&Car;

    const int32 FocusRank=DrawRaceOrder(Car,View);
    DrawLapTimerAndAlerts(View);
    DrawMinimap(Car,View);
    DrawControlBar(Car,View,FocusRank);
    DrawInstrumentCluster(Car,View);
    // Item 103 Phase 2B: call DrawPerfOverlay(Car) here (HUD/TourDisplayPerfOverlay.cpp).
}
}
