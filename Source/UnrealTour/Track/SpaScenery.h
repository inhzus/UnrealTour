#pragma once

#include "CoreMinimal.h"
#include "TourCircuitSurvey.h"

class ATourTrack;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UProceduralMeshComponent;

namespace TourCircuit
{
struct FSpaGroundMask;
struct FSpaTerrainEvaluator;

struct FSpaSceneryStats
{
    int32 BrakeBoards = 0;
    int32 TyreConveyorBelts = 0;
    int32 MarshalLEDPanels = 0;
    int32 PitWallStands = 0;
    int32 PitSpeedSigns = 0;
    int32 StartLightPods = 0;
    int32 ArmcoPosts = 0;
    int32 DrainageGrates = 0;
    int32 BigScreens = 0;
    int32 Landmarks = 0;
    int32 NearConifers = 0;
    int32 FarConifers = 0;
    int32 Shrubs = 0;
    int32 GrassTufts = 0;
};

// Spa P1.2 & P1.3 (+ P2 terrain seating): Populate FIA micro-furniture (knockable brake boards + Nanite ISM),
// iconic Belgian Spa architectural landmarks (Eau Rouge hillside Grandstand, Main/La Source
// Grandstands, F1 Pits, Race Control Tower, classic red-roofed Endurance Pits, Start Gantry),
// and lush Ardennes 3D conifer pine forest belts cleanly seated onto the P2 sculpted terrain.
UNREALTOUR_API void BuildSpaScenery(
    ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    const FSpaGroundMask& SpaMask,
    const FSpaTerrainEvaluator& TerrainEval,
    UProceduralMeshComponent* VisualRoot,
    UPhysicalMaterial* KnockablePhysMat,
    TArray<TObjectPtr<UPrimitiveComponent>>& OutKnockableProps,
    FSpaSceneryStats& OutStats);
}
