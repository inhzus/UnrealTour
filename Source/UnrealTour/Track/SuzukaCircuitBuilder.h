#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"
#include "SuzukaSurveyMeta.h"

class ATourTrack;
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UTexture2D;

namespace TourCircuit
{
constexpr int32 SuzukaSamples = SuzukaMeta::SampleCount;

struct FSuzukaBuildGeometry
{
    FBatch Road;             // Tarmac + white edge lines + clamped shoulders + astroturf apron (collision, Sec 4)
    FBatch Kerbs;            // Iconic Suzuka crimson-red/off-white 3D corrugated FIA kerbs (collision, Sec 10)
    FBatch Trim;             // 3D slope-conforming S/F chequered line & 20 FIA grid boxes (visual, Sec 1)
    FBatch RunoffAsphalt;    // Continuous 3D paved FIA runoff aprons & pit lane (collision, Sec 8)
    FBatch RunoffGravel;     // Continuous 3D FIA raked gravel traps >= 1.5 m from white lines (collision, Sec 9)
    FBatch Guardrails;       // Watertight perimeter Armco + continuous 1.35 m overpass concrete Jersey parapets (collision)
    FBatch TyreBarriers;     // FIA red/white/black tyre walls at high-speed & heavy-braking corners (collision)
    FBatch Structures;       // 3D 60.07 deg oblique crossover bridge box-girder, architectural fascia, abutments & retaining walls (CastShadow)
    FBatch Terrain;          // 8 m Far Japanese Mie hillside terrain (omits near-field cells when NearTerrain is built)
    FBatch NearTerrain;      // 2.67 m Near-field sculpted overpass-excluded Nanite terrain within 110 m of centerline
    FBatch TerrainCollision; // 4 m near / 16 m far Chaos off-track collision surface (hidden Sec 5)
};

struct FSuzukaNaniteLoadResult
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

struct FSuzukaGroundMask;

// Overpass-excluded 3D terrain evaluator for Suzuka Circuit.
// Strictly skips all survey indices inside [OverpassTerrainExclStartM, OverpassTerrainExclEndM]
// so terrain flows cleanly -38 cm beneath the underpass tarmac with ZERO dirt wall blocking the underpass!
struct UNREALTOUR_API FSuzukaTerrainEvaluator
{
    static constexpr double NearCorridorCm = 11000.0; // 110 m high-precision 2.67 m near-field corridor
    static constexpr int32 NearSubdiv = 3;            // 8.0 m / 3 = 2.667 m watertight Nanite near-field quads

    const FTourCircuitSurvey* Survey = nullptr;
    const FSuzukaGroundMask* GroundMask = nullptr;
    double HashCellCm = 4500.0;
    TMap<FIntPoint, TArray<int32>> TrackHash;

    void Initialize(const FTourCircuitSurvey& InSurvey, const FSuzukaGroundMask* InGroundMask = nullptr);
    bool IsValid() const { return Survey != nullptr && Survey->ElevationFallback.IsValid(); }

    // Evaluate exact sculpted Suzuka terrain Z (cm) at world (X, Y), strictly overpass-excluded.
    double EvalZCm(double X, double Y, double* OutAbsDistCm = nullptr, double* OutClearWallM = nullptr) const;
};

// 0.75 m occupancy and 3-4 Euclidean Chamfer distance-field mask over the 5.807 km Suzuka circuit.
// Strictly omits elevated overpass walls/deck from stamping FlagStructure onto the 2D ground mask
// so the underpass roadway below remains 100% clean FlagRoad.
struct FSuzukaGroundMask
{
    static constexpr double CellCm = 75.0;
    static constexpr double DistUnitM = CellCm * 0.01 / 3.0; // 0.25 m per Chamfer third

    static constexpr uint8 FlagPaved = 1u << 0;     // Paved asphalt runoff & pit lane
    static constexpr uint8 FlagGravel = 1u << 1;    // FIA raked gravel traps
    static constexpr uint8 FlagStructure = 1u << 2; // Non-overpass guardrails, tyre walls & ground structures
    static constexpr uint8 FlagRoad = 1u << 3;      // Racing tarmac, kerbs & astroturf apron

    double MinX = 0.0;
    double MinY = 0.0;
    double MaxX = 0.0;
    double MaxY = 0.0;
    int32 NX = 0;
    int32 NY = 0;
    TArray<uint8> Flags;
    TArray<uint8> DistBorder;   // 3-4 Chamfer distance to road/runoff/gravel edge
    TArray<uint8> DistBarrier;  // 3-4 Chamfer distance to non-overpass barriers/structures
    TArray<uint8> DistGravel;   // 3-4 Chamfer distance to gravel traps
    TArray<uint8> DistGrass;    // 3-4 Chamfer distance inward from grass
    bool bBuilt = false;

    void Initialize(const FBox& SurveyBoundsCm);
    void MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag);
    void MarkBatch(const FBatch& Batch, uint8 Flag, const FBox2D* SkipHighAabbCm = nullptr, double SkipMinZCm = 1e18);
    void Finalize();

    uint8 SampleFlags(double X, double Y) const;
    float BorderDistM(double X, double Y) const;
    float BarrierDistM(double X, double Y) const;
    float GravelDistM(double X, double Y) const;

    void BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const;
    UTexture2D* CreateDistanceTexture(UObject* Outer) const;
    FLinearColor DistanceTextureBounds() const;
};

// Build the immutable 5.807 km / 18-corner / 40.4 m Figure-8 Suzuka GP survey & 8 m overpass-excluded fallback grid.
UNREALTOUR_API TSharedRef<const FTourCircuitSurvey> BuildSuzukaSurvey();

// Single-source-of-truth Suzuka 3D road surface Z (cm) with continuous C2 elevation, FIA camber & fading crown.
UNREALTOUR_API double SuzukaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm);

// Evaluate 3D Suzuka road surface point at row I, signed lateral offset (cm), and extra height along RoadUp (cm).
UNREALTOUR_API FVector SuzukaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row,
                                               double LateralCm, double ExtraUpCm = 0.0);

// Exact FIA 49.5 mm corrugated sawtooth kerb base height profile (cm) for decal conformity.
UNREALTOUR_API double SuzukaKerbBaseProfileCm(double AcrossCm);

// Build 2048x2048 Suzuka GroundMask distance field (strictly excluding elevated overpass walls from FlagStructure).
UNREALTOUR_API void BuildSuzukaGroundMask(const FTourCircuitSurvey& Survey, const FSuzukaBuildGeometry& Geo,
                                          FSuzukaGroundMask& OutMask);

// Build all Suzuka procedural/drivable/kerb/bridge/barrier/terrain batches from a single source of truth.
UNREALTOUR_API void BuildSuzukaGeometry(const FTourCircuitSurvey& Survey, FSuzukaBuildGeometry& Out,
                                        FSuzukaGroundMask* OutMask = nullptr,
                                        FSuzukaTerrainEvaluator* OutTerrainEval = nullptr,
                                        bool bBuildVisualTerrain = true);

// Load offline-cooked Nanite StaticMeshes listed in Content/Suzuka/VenueNanite.manifest if present.
bool LoadSuzukaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                            UProceduralMeshComponent* TerrainRoot, FSuzukaNaniteLoadResult& OutResult);
}
