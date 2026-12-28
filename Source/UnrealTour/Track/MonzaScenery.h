#pragma once

#include "CoreMinimal.h"
#include "TourCircuitSurvey.h"

class ATourTrack;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UProceduralMeshComponent;

namespace TourCircuit
{
struct FMonzaGroundMask;
struct FMonzaTerrainEvaluator;

struct FMonzaSceneryStats
{
    int32 BrakeBoards = 0;
    int32 ChicaneBollards = 0;
    int32 TyreConveyorBelts = 0;
    int32 MarshalLEDPanels = 0;
    int32 MarshalHuts = 0;
    int32 PitWallStands = 0;
    int32 PitSpeedSigns = 0;
    int32 ArmcoPosts = 0;
    int32 DrainageGrates = 0;
    int32 BigScreens = 0;
    int32 CatchFencePanels = 0;
    int32 Landmarks = 0;
    int32 SopraelevataBridges = 0;
    int32 CanopyReflProxies = 0;
    int32 CloseShadowTrees = 0;
    int32 MidTrees = 0;
    int32 FarOpaqueTrees = 0;
    int32 Shrubs = 0;
    int32 GrassTufts = 0;

    int32 TotalTrees() const { return CloseShadowTrees + MidTrees + FarOpaqueTrees; }
};

// Monza Wave 1: Populate Autodromo Nazionale Monza landmarks, Sopraelevata viaduct,
// anti-shimmer Lombardy broadleaf parkland, reflection proxies & FIA furniture:
//   - Closed solid Nanite SM_MonzaOvalBridge over Serraglio (NoCollision, RT + DF enabled)
//   - Historic parallel Sopraelevata banking remnant east of Main Straight
//   - FIA Pit Building, Race Control Tower, Tribuna Centrale, Ascari/Parabolica/Rettifilo stands, S/F Gantry
//   - 16 knockable 200/150/100/50 m brake boards (3.8 kg, MaxDrawDistanceCm=85000) + T1 escape bollards
//   - Lombardy broadleaf Oak/Beech/Hornbeam parkland:
//       * Total ISM <= 7,200; Close (<= 60 m) shadow-casting masked <= 2,200 (MI_MonzaLeaf_*)
//       * Mid (60-115 m) non-shadow; Far (> 115 m & grandstand/pit backdrop) 100% opaque Nanite crowns
//       * >= 8-10 m open sky corridor above asphalt in Curva Grande/Roggia/Lesmo/Serraglio
//       * 4 forest-free infield crane pockets (R >= 45 m) strictly excluded
//       * <= 60 opaque SM_MonzaCanopyReflProxy strips (bVisibleInRayTracing = true)
//       * <= 50,000 zero-WPO grass tufts (NoCollision, Static VSM Cache)
UNREALTOUR_API void BuildMonzaScenery(
    ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    const FMonzaGroundMask& MonzaMask,
    const FMonzaTerrainEvaluator& TerrainEval,
    UProceduralMeshComponent* VisualRoot,
    UPhysicalMaterial* KnockablePhysMat,
    TArray<TObjectPtr<UPrimitiveComponent>>& OutKnockableProps,
    FMonzaSceneryStats& OutStats);
}
