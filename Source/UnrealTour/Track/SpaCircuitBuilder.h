#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

class ATourTrack;
class UProceduralMeshComponent;
class UStaticMeshComponent;

namespace TourCircuit
{
constexpr int32 SpaSamples = 3502;

struct FSpaBuildGeometry
{
    FBatch Road;            // Tarmac + red-yellow FIA kerbs + anti-cut/drainage apron (collision)
    FBatch Trim;            // 3D slope-conforming S/F chequered line & grid boxes (visual)
    FBatch RunoffAsphalt;   // Continuous 3D asphalt runoffs & pit lanes (collision)
    FBatch RunoffGravel;    // Continuous 3D FIA gravel traps (collision)
    FBatch Guardrails;      // Watertight 3D Armco / concrete perimeter & pit walls (collision + Nanite visual)
    FBatch TyreBarriers;    // FIA red/white/black tyre walls at key corners (collision + Nanite visual)
    FBatch Structures;      // Stage 1 architectural landmark massing (F1/Endurance pits, Eau Rouge stand, gantry)
    FBatch Terrain;         // Base 3D Ardennes valley terrain skirt (zero void holes, collision + Nanite visual)
};

struct FSpaNaniteLoadResult
{
    bool bLoadedGuardrails = false;
    bool bLoadedTyreWalls = false;
    bool bLoadedStructures = false;
    bool bLoadedTerrain = false;
    int32 GuardrailTileCount = 0;
    int32 TyreWallTileCount = 0;
    int32 StructureTileCount = 0;
    int32 TerrainTileCount = 0;
};

// Build the immutable 7.004 km / 19-corner / 102.2 m 3D Spa-Francorchamps survey & 8 m fallback grid.
UNREALTOUR_API TSharedRef<const FTourCircuitSurvey> BuildSpaSurvey();

// Evaluate exact 3D Spa road surface height (cm) including FIA corner camber & parabolic drainage crown.
UNREALTOUR_API double SpaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm);

// Evaluate 3D Spa road surface point at row I, signed lateral offset (cm), and extra height along RoadUp (cm).
UNREALTOUR_API FVector SpaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row,
                                            double LateralCm, double ExtraUpCm = 0.0);

// Build all Spa Stage 1 procedural/drivable/barrier/terrain batches from a single source of truth.
// Used identically by runtime ATourTrack::BuildSpaWorld and offline UCookSpaNaniteCommandlet.
UNREALTOUR_API void BuildSpaGeometry(const FTourCircuitSurvey& Survey, FSpaBuildGeometry& Out);

// Load offline-cooked Nanite StaticMeshes listed in Content/Spa/VenueNanite.manifest if present.
bool LoadSpaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                         UProceduralMeshComponent* TerrainRoot, FSpaNaniteLoadResult& OutResult);
}
