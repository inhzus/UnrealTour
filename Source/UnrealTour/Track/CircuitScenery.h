#pragma once
#include "CircuitMesh.h"

class UMaterialInstanceDynamic;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UStaticMeshComponent;

namespace TourCircuit
{
struct FTourCircuitSurvey;
struct FVenueGroundMask;

struct FVenueNaniteResult
{
    UStaticMeshComponent* GlassComponent = nullptr;
    TArray<UMaterialInstanceDynamic*> GroundMaskMIDs;
    TArray<UStaticMeshComponent*> NearTerrainComponents;
    bool bLoadedStructures = false;
    bool bLoadedGuardrails = false;
    bool bLoadedTyreWalls = false;
    bool bLoadedNearTerrain = false;
    int32 MeshCount = 0;
    int32 TotalTris = 0;
    int32 NearTerrainMeshCount = 0;
    int32 NearTerrainTris = 0;
    int32 GravelL32Section = INDEX_NONE;
    int32 RunoffL55Section = INDEX_NONE;
};

struct FVenueCollisionSink
{
    UProceduralMeshComponent* TyreWalls = nullptr;
    UProceduralMeshComponent* Structures = nullptr;
    UPhysicalMaterial* KnockablePhysMat = nullptr;
    TArray<TObjectPtr<UPrimitiveComponent>>* KnockableProps = nullptr;
};

struct FSceneryCollisionSink
{
    UProceduralMeshComponent* TyreStacks = nullptr;
    UPhysicalMaterial* KnockablePhysMat = nullptr;
    TArray<TObjectPtr<UPrimitiveComponent>>* KnockableProps = nullptr;
};

bool LoadVenue(UProceduralMeshComponent* Scene, UProceduralMeshComponent* Walls,
               FBatch& Glass, TArray<FVector>& TreeSites, TArray<int32>* GroundSections = nullptr,
               UProceduralMeshComponent* Structures = nullptr,
               const FVenueCollisionSink* CollisionSink = nullptr,
               FVenueGroundMask* GroundMask = nullptr,
               FVenueNaniteResult* NaniteResult = nullptr,
               const FTourCircuitSurvey* Survey = nullptr);
constexpr double FieldHeight = -5.;

// Shared terrain grid coordinate mapping & near-field corridor predicate used identically
// by offline CookSilverstoneNaniteCommandlet (2.5 m Nanite tiles) and runtime Countryside
// (far-field horizon + hidden off-track collision) for 0.000 mm stitched zero-overlap seams.
constexpr int32 TerrainGridNX = 240;
constexpr int32 TerrainGridNY = 220;
constexpr double NearTerrainCorridorCm = 13500.0; // ~135 m high-precision corridor
constexpr double SilverstoneTerrainCenterXCm = 45000.0;
constexpr double SilverstoneTerrainInnerHalfXCm = 155000.0;
constexpr double SilverstoneTerrainOuterHalfXCm = 520000.0;
constexpr double SilverstoneTerrainCenterYCm = 0.0;
constexpr double SilverstoneTerrainInnerHalfYCm = 135000.0;
constexpr double SilverstoneTerrainOuterHalfYCm = 490000.0;
double TerrainStretchCoord(double U, double Center, double InnerHalf, double OuterHalf);
void MarkSilverstoneSceneryInGroundMask(const FLayout& Course, FVenueGroundMask& InOutMask);

// Builds the adaptive terrain with distant Northamptonshire rolling hills,
// procedural infield paddock paving/runways/service roads, and 100% true-3D
// Nanite trees, shrubs, props, and Silverstone infield architecture (zero 2D cards).
void Countryside(const FLayout& Course, UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& InfieldPaving,
                 const FSceneryCollisionSink* CollisionSink = nullptr,
                 FVenueGroundMask* GroundMask = nullptr,
                 bool bHasNaniteNearTerrain = false,
                 FBatch* OutTerrainCollision = nullptr);

/**
 * Track 3.2A Silverstone parity: Pure-visual NoCollision +/-4.5 km procedural outer
 * Northamptonshire farmland horizon terrain skirt stitched watertight onto Terrain()'s
 * outer perimeter (bCastShadow=false, bVisibleInRayTracing=false, zero collision/AI impact).
 */
void BuildSilverstoneHorizonTerrainSkirt(const FLayout& Course,
                                         const FVenueGroundMask* GroundMask,
                                         FBatch& OutSkirt);
}
