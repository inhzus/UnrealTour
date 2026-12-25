#pragma once

#include "CoreMinimal.h"

class ATourMenuStage;

namespace TourMenu
{
    struct FSurface;
    struct FMenuState;

    // Draws the GT7-style vector circuit layout diagram card and live camera
    // telemetry badge over the Circuit Select 3D hero showcase.
    void DrawCircuitDiagram(const FSurface& U, const FMenuState& State, const ATourMenuStage* Stage);
}
