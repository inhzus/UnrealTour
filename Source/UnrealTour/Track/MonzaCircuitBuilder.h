#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"
#include "MonzaSurveyMeta.h"

class ATourTrack;
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UTexture2D;

namespace TourCircuit
{
constexpr int32 MonzaSamples = MonzaMeta::SampleCount;

struct FMonzaBuildGeometry
{
    FBatch Road;             // Tarmac + white lines + clamped shoulders + astroturf + safe <=4.85 cm sausage kerbs (Sec 4)
    FBatch Kerbs;            // Italian Tricolore (Verde/Bianco/Rosso) 3D corrugated FIA kerbs <= 4.95 cm (Sec 10)
    FBatch Trim;             // 3D slope-conforming S/F chequered line & 20 FIA grid boxes (visual, Sec 1)
    FBatch RunoffAsphalt;    // Continuous 3D paved FIA runoff aprons, T1/T4 escape roads & pit lane (Sec 8)
    FBatch RunoffGravel;     // Continuous 3D FIA raked gravel traps >= 1.5 m (Parabolica >= 2.2 m) from white line (Sec 9)
    FBatch Guardrails;       // Watertight perimeter Armco & concrete pit-wall barriers (collision)
    FBatch TyreBarriers;     // FIA red/white/black tyre walls at gravel & heavy braking zones (collision)
    FBatch Structures;       // Concrete pit-wall & viaduct pier guard collision/visuals (TagConcreteBarrier)
    FBatch Terrain;          // 16 m Far Parco di Monza parkland terrain spanning >= 6.8 km x 6.8 km (7.04 km x 7.04 km)
    FBatch NearTerrain;      // 4.0 m Near-field sculpted watertight Nanite terrain within 110 m of centerline
    FBatch TerrainCollision; // 8 m near / 32 m far Chaos off-track collision surface (hidden Sec 5)
};

struct FMonzaNaniteLoadResult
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

struct FMonzaGroundMask;

// Sculpted 3D Parco di Monza terrain evaluator covering >= 6.8 km x 6.8 km continuously.
struct UNREALTOUR_API FMonzaTerrainEvaluator
{
    static constexpr double NearCorridorCm = 11000.0; // 110 m high-precision near-field corridor
    static constexpr int32 NearSubdiv = 4;            // 16.0 m / 4 = 4.0 m watertight Nanite near-field quads

    const FTourCircuitSurvey* Survey = nullptr;
    const FMonzaGroundMask* GroundMask = nullptr;
    double HashCellCm = 4500.0;
    TMap<FIntPoint, TArray<int32>> TrackHash;

    void Initialize(const FTourCircuitSurvey& InSurvey, const FMonzaGroundMask* InGroundMask = nullptr);
    bool IsValid() const { return Survey != nullptr && Survey->ElevationFallback.IsValid(); }

    double EvalZCm(double X, double Y, double* OutAbsDistCm = nullptr, double* OutClearWallM = nullptr) const;
};

// 0.75 m occupancy and 3-4 Euclidean Chamfer distance-field mask over the 5.793 km Monza circuit.
// NEVER writes Sopraelevata overhead bridge into FlagStructure under Serraglio so road remains clean FlagRoad.
struct FMonzaGroundMask
{
    static constexpr double CellCm = 75.0;
    static constexpr double DistUnitM = CellCm * 0.01 / 3.0; // 0.25 m per Chamfer third

    static constexpr uint8 FlagPaved = 1u << 0;     // Paved asphalt runoff, T1/T4 escape roads & pit lane
    static constexpr uint8 FlagGravel = 1u << 1;    // FIA raked gravel traps
    static constexpr uint8 FlagStructure = 1u << 2; // Perimeter guardrails & tyre walls (NEVER overhead bridge!)
    static constexpr uint8 FlagRoad = 1u << 3;      // Racing tarmac, Tricolore kerbs & astroturf apron

    double MinX = 0.0;
    double MinY = 0.0;
    double MaxX = 0.0;
    double MaxY = 0.0;
    int32 NX = 0;
    int32 NY = 0;
    TArray<uint8> Flags;
    TArray<uint8> DistBorder;
    TArray<uint8> DistBarrier;
    TArray<uint8> DistGravel;
    TArray<uint8> DistGrass;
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

// Build the immutable 5.793 km / 11-turn / 12.8 m FIA Monza GP survey & >= 6.8 km fallback grid.
UNREALTOUR_API TSharedRef<const FTourCircuitSurvey> BuildMonzaSurvey();

// Single-source-of-truth Monza 3D road surface Z (cm) with C2 elevation, FIA camber & fading crown.
UNREALTOUR_API double MonzaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm);

// Evaluate 3D Monza road surface point at row I, signed lateral offset (cm), and extra height along RoadUp (cm).
UNREALTOUR_API FVector MonzaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row,
                                              double LateralCm, double ExtraUpCm = 0.0);

// Exact FIA 49.5 mm corrugated sawtooth kerb base height profile (cm) for decal conformity.
UNREALTOUR_API double MonzaKerbBaseProfileCm(double AcrossCm);

// Build 2048x2048 Monza GroundMask distance field (NEVER stamps Sopraelevata overhead bridge into FlagStructure).
UNREALTOUR_API void BuildMonzaGroundMask(const FTourCircuitSurvey& Survey, const FMonzaBuildGeometry& Geo,
                                         FMonzaGroundMask& OutMask);

// Build all Monza procedural/drivable/Tricolore-kerb/barrier/terrain batches from a single source of truth.
UNREALTOUR_API void BuildMonzaGeometry(const FTourCircuitSurvey& Survey, FMonzaBuildGeometry& Out,
                                       FMonzaGroundMask* OutMask = nullptr,
                                       FMonzaTerrainEvaluator* OutTerrainEval = nullptr,
                                       bool bBuildVisualTerrain = true);

// Load offline-cooked Nanite StaticMeshes listed in Content/Monza/VenueNanite.manifest if present.
bool LoadMonzaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                           UProceduralMeshComponent* TerrainRoot, FMonzaNaniteLoadResult& OutResult);
}
