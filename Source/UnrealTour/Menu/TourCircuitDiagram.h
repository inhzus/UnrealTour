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

    // [Tuned] m, longitudinal margin added on each side of OverpassStartM..OverpassEndM
    // for crisp Figure-8 bridge-break casing gap on 2D minimap and 4K CIRCUIT card.
    inline constexpr double MinimapOverpassMarginM = 35.0;

    const TArray<FVector2D>& DiagramPoints();
    const TArray<FVector2D>& DiagramPoints(TourTrackRegistry::ETourCircuitId Id);
    const TArray<FDiagramLandmark>& DiagramLandmarks();
    const TArray<FDiagramLandmark>& DiagramLandmarks(TourTrackRegistry::ETourCircuitId Id);
    // Returns true and dense DiagramPoints index range [OutFirstIdx, OutLastIdx] when the circuit
    // has an active 3D Figure-8 crossover; returns false on non-crossing circuits.
    bool DiagramOverpassRange(TourTrackRegistry::ETourCircuitId Id, int32& OutFirstIdx, int32& OutLastIdx);
    // Maps a world-space XY coordinate (cm) into the same normalized diagram space as DiagramPoints(Id),
    // consistently applying FTourTrackDescriptor::DiagramRotationDeg (-90 deg on Monza -> horizontal).
    bool DiagramWorldToNorm(TourTrackRegistry::ETourCircuitId Id, const FVector2D& WorldXY, FVector2D& OutNorm);
    // Rotates a pure 2D world-space vector (+X=East, +Y=South / -Y=North) into diagram space
    // using the circuit's FTourTrackDescriptor::DiagramRotationDeg (-90 deg on Monza -> North at 3 o'clock).
    FVector2D RotateWorldVectorToDiagram(TourTrackRegistry::ETourCircuitId Id, const FVector2D& WorldVec);
}
