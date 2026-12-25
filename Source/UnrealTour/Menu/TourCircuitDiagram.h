#pragma once
#include "CoreMinimal.h"
#include "../Track/TourTrackRegistry.h"

namespace TourMenu
{
    const TArray<FVector2D>& DiagramPoints();
    const TArray<FVector2D>& DiagramPoints(TourTrackRegistry::ETourCircuitId Id);
}
