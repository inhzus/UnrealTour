#pragma once

#include "CoreMinimal.h"
#include "TourCircuitSurvey.h"

class ATourTrack;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UProceduralMeshComponent;

namespace TourCircuit
{
struct FSuzukaGroundMask;
struct FSuzukaTerrainEvaluator;

struct FSuzukaSceneryStats
{
    int32 BrakeBoards = 0;
    int32 TyreConveyorBelts = 0;
    int32 MarshalLEDPanels = 0;
    int32 MarshalHuts = 0;
    int32 PitWallStands = 0;
    int32 PitSpeedSigns = 0;
    int32 ArmcoPosts = 0;
    int32 DrainageGrates = 0;
    int32 BigScreens = 0;
    int32 BridgeCatchFences = 0;
    int32 FerrisWheels = 0;
    int32 Landmarks = 0;
    int32 NearTrees = 0;
    int32 FarTrees = 0;
    int32 AutumnMaples = 0;
    int32 Shrubs = 0;
    int32 GrassTufts = 0;

    int32 TotalTrees() const { return NearTrees + FarTrees; }
};

// Suzuka Wave 2: Populate iconic Japanese motorsport landmarks & scenery:
//   - Static Nanite Hero Suzuka Ferris Wheel (50 m diameter wheel on 60 m white steel A-frame tower)
//   - FIA Pit Building & Garages, Race Control Tower with LED timing pylon
//   - Main Straight, Casio Triangle, Hairpin, Spoon & T1 Grandstands
//   - Overhead S/F Gantry, Crossover Bridge Sponsor Arch & Safety Catch-Fencing
//   - Knockable FIA 150/100/50 m brake distance boards & Nanite ISM trackside furniture
//   - <= 7,500 Japanese Autumn Afternoon Nanite ISM Cedars, Pines & Maple/Ginkgo accents
// All buildings, props & trees are seated cleanly on overpass-excluded FSuzukaTerrainEvaluator.
UNREALTOUR_API void BuildSuzukaScenery(
    ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    const FSuzukaGroundMask& SuzukaMask,
    const FSuzukaTerrainEvaluator& TerrainEval,
    UProceduralMeshComponent* VisualRoot,
    UPhysicalMaterial* KnockablePhysMat,
    TArray<TObjectPtr<UPrimitiveComponent>>& OutKnockableProps,
    FSuzukaSceneryStats& OutStats);
}
