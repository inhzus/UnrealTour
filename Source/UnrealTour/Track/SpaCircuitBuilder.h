#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"

class ATourTrack;
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UTexture2D;

namespace TourCircuit
{
constexpr int32 SpaSamples = 3502;

struct FSpaBuildGeometry
{
    FBatch Road;             // Tarmac + white edge lines + non-kerb shoulders + woven astroturf apron (collision)
    FBatch Kerbs;            // Iconic Spa red-yellow 3D corrugated FIA kerbs (collision, M_SpaKerb)
    FBatch Trim;             // 3D slope-conforming S/F chequered line & grid boxes (visual)
    FBatch RunoffAsphalt;    // Continuous 3D asphalt runoffs & pit lanes with Spa green/red-yellow edge UV1 (collision)
    FBatch RunoffGravel;     // Continuous 3D FIA raked Ardennes gravel traps with furrow UV1 (collision)
    FBatch Guardrails;       // Watertight 3D Armco / concrete perimeter & pit walls (collision + Nanite visual)
    FBatch TyreBarriers;     // FIA red/white/black tyre walls at key corners (collision + Nanite visual)
    FBatch Structures;       // Architectural landmark massing (F1/Endurance pits, Eau Rouge stand, gantry)
    FBatch Terrain;          // 8 m Far Ardennes valley terrain (omits near-field cells when NearTerrain is built)
    FBatch NearTerrain;      // P2: High-precision 2.67 m Nanite near-field terrain within 125 m of 7.004 km ribbon
    FBatch TerrainCollision; // P2: 4 m near / 16 m far Chaos collision surface (hidden Section 5)
};

struct FSpaNaniteLoadResult
{
    bool bLoadedGuardrails = false;
    bool bLoadedTyreWalls = false;
    bool bLoadedStructures = false;
    bool bLoadedTerrain = false;
    bool bLoadedNearTerrain = false;
    int32 GuardrailTileCount = 0;
    int32 TyreWallTileCount = 0;
    int32 StructureTileCount = 0;
    int32 TerrainTileCount = 0;
    int32 NearTerrainTileCount = 0;
    int32 NearTerrainTriCount = 0;
    TArray<UStaticMeshComponent*> GuardrailComponents;
    TArray<UStaticMeshComponent*> TyreWallComponents;
    TArray<UStaticMeshComponent*> StructureComponents;
    TArray<UStaticMeshComponent*> TerrainComponents;
    TArray<UStaticMeshComponent*> NearTerrainComponents;
};

struct FSpaTyreZoneDef
{
    double StartM;
    double EndM;
    int32 Side; // -1 left, +1 right
    bool bGravel;
};

struct FSpaGroundMask;

// Single-source-of-truth P2 Spa-Francorchamps Ardennes 3D terrain evaluator.
// Drives 2.67 m NearTerrain Nanite tiles, 8 m FarTerrain tiles, Section 5 Chaos
// TerrainCollision, and 100% seating of all landmarks, BigScreens, props & 8,504 conifers.
struct UNREALTOUR_API FSpaTerrainEvaluator
{
    static constexpr double NearCorridorCm = 12500.0; // 125 m high-precision 2.67 m corridor
    static constexpr int32 NearSubdiv = 3;            // 8.0 m / 3 = 2.667 m Nanite quads

    struct FLandmarkPad
    {
        FVector2D CenterCm;
        FVector2D Fwd2D;
        FVector2D Right2D;
        double HalfLenCm;
        double HalfWidCm;
        double MarginCm;
    };

    const FTourCircuitSurvey* Survey = nullptr;
    const FSpaGroundMask* GroundMask = nullptr;
    double HashCellCm = 4500.0;
    TMap<FIntPoint, TArray<int32>> TrackHash;
    TArray<FLandmarkPad> LandmarkPads;

    void Initialize(const FTourCircuitSurvey& InSurvey, const FSpaGroundMask* InGroundMask = nullptr);
    bool IsValid() const { return Survey != nullptr && Survey->ElevationFallback.IsValid(); }

    // Evaluate smooth BuildingClearMask in [0, 1] (0 inside landmark footprints, 1 outside).
    double LandmarkClearMask(double X, double Y) const;

    // Evaluate exact P2 sculpted Belgian Ardennes terrain surface Z (cm) at world (X, Y).
    // Guarantees zero poke-through under tarmac/kerbs/runoff/gravel (-38 cm), watertight
    // Armco barrier seating (-12 cm vs -35 cm wall embed), crisp roadside drainage swales,
    // Eau Rouge/Raidillon hillside rock-cuttings, forest gorges, and tiered spectator banks.
    double EvalZCm(double X, double Y, double* OutAbsDistCm = nullptr, double* OutClearWallM = nullptr) const;
};

// 0.75 m occupancy and 3-4 Euclidean Chamfer distance-field mask over the 7.004 km Spa-Francorchamps
// circuit so 2048x2048 Height-Lerp grass/verge/mud and gravel/runoff transitions have crisp seams.
struct FSpaGroundMask
{
    static constexpr double CellCm = 75.0;
    static constexpr double DistUnitM = CellCm * 0.01 / 3.0; // 3-4 Chamfer thirds-of-a-cell (0.25 m)

    static constexpr uint8 FlagPaved = 1u << 0;     // Asphalt runoff & pit lanes
    static constexpr uint8 FlagGravel = 1u << 1;    // Raked Ardennes gravel traps
    static constexpr uint8 FlagStructure = 1u << 2; // Guardrails, tyre walls, grandstands
    static constexpr uint8 FlagRoad = 1u << 3;      // Racing tarmac, kerbs & astroturf apron

    double MinX = 0.0;
    double MinY = 0.0;
    double MaxX = 0.0;
    double MaxY = 0.0;
    int32 NX = 0;
    int32 NY = 0;
    TArray<uint8> Flags;
    TArray<uint8> DistBorder;   // 3-4 Chamfer distance to road/runoff/gravel edge
    TArray<uint8> DistBarrier;  // 3-4 Chamfer distance to guardrails/tyre walls/structures
    TArray<uint8> DistGravel;   // 3-4 Chamfer distance to gravel traps
    TArray<uint8> DistGrass;    // 3-4 Chamfer distance inward from Ardennes grass
    bool bBuilt = false;

    void Initialize(const FBox& SurveyBoundsCm);
    void MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag);
    void MarkBatch(const FBatch& Batch, uint8 Flag);
    void Finalize();

    uint8 SampleFlags(double X, double Y) const;
    float BorderDistM(double X, double Y) const;
    float BarrierDistM(double X, double Y) const;
    float GravelDistM(double X, double Y) const;

    // Pack R=DistBorder/16m, G=DistBarrier/10m, B=DistGravel/12m, A=DistGrass/32m
    // into a 2048x2048 linear BGRA8 runtime texture for Spa P0 Height-Lerp shaders.
    void BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const;
    UTexture2D* CreateDistanceTexture(UObject* Outer) const;
    FLinearColor DistanceTextureBounds() const;
};

// Shared FIA outer tyre-wall & gravel-trap zones around Spa-Francorchamps.
UNREALTOUR_API TArrayView<const FSpaTyreZoneDef> GetSpaTyreZones();

// Exact FIA 49.5 mm corrugated sawtooth kerb base height profile (cm) for decal conformity.
UNREALTOUR_API double SpaKerbBaseProfileCm(double AcrossCm);

// Build the immutable 7.004 km / 19-corner / 102.2 m 3D Spa-Francorchamps survey & 8 m fallback grid.
UNREALTOUR_API TSharedRef<const FTourCircuitSurvey> BuildSpaSurvey();

// Evaluate exact 3D Spa road surface height (cm) including FIA corner camber & parabolic drainage crown.
UNREALTOUR_API double SpaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm);

// Evaluate 3D Spa road surface point at row I, signed lateral offset (cm), and extra height along RoadUp (cm).
UNREALTOUR_API FVector SpaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row,
                                            double LateralCm, double ExtraUpCm = 0.0);

// Build 2048x2048 Spa GroundMask distance field from track, kerbs, runoffs & barriers.
UNREALTOUR_API void BuildSpaGroundMask(const FTourCircuitSurvey& Survey, const FSpaBuildGeometry& Geo,
                                       FSpaGroundMask& OutMask);

// Build all Spa procedural/drivable/kerb/barrier/terrain batches from a single source of truth.
// Used identically by runtime ATourTrack::BuildSpaWorld and offline UCookSpaNaniteCommandlet.
// Optionally exports the constructed GroundMask and P2 FSpaTerrainEvaluator for reuse.
UNREALTOUR_API void BuildSpaGeometry(const FTourCircuitSurvey& Survey, FSpaBuildGeometry& Out,
                                     FSpaGroundMask* OutMask = nullptr,
                                     FSpaTerrainEvaluator* OutTerrainEval = nullptr,
                                     bool bBuildVisualTerrain = true);

// Load offline-cooked Nanite StaticMeshes listed in Content/Spa/VenueNanite.manifest if present.
bool LoadSpaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                         UProceduralMeshComponent* TerrainRoot, FSpaNaniteLoadResult& OutResult);
}
