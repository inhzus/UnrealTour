#pragma once
#include "CoreMinimal.h"
#include "../Track/TourTrackRegistry.h"

namespace TourMenu
{
    struct FDiagramLandmark
    {
        const TCHAR* Label = TEXT("");
        FVector2D NormPos = FVector2D::ZeroVector;
        FVector2D Offset = FVector2D::ZeroVector; // local 1600x900 px offset from NormPos * MapW
        bool bHighlight = false;
    };

    const TArray<FVector2D>& DiagramPoints();
    const TArray<FVector2D>& DiagramPoints(TourTrackRegistry::ETourCircuitId Id);
    const TArray<FDiagramLandmark>& DiagramLandmarks();
    const TArray<FDiagramLandmark>& DiagramLandmarks(TourTrackRegistry::ETourCircuitId Id);
}
