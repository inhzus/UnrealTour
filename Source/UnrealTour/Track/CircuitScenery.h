#pragma once
#include "CircuitMesh.h"

class UMaterialInstanceDynamic;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UStaticMeshComponent;

namespace TourCircuit
{
struct FVenueGroundMask;

struct FVenueNaniteResult
{
    UStaticMeshComponent* GlassComponent = nullptr;
    TArray<UMaterialInstanceDynamic*> GroundMaskMIDs;
    bool bLoadedStructures = false;
    bool bLoadedGuardrails = false;
    bool bLoadedTyreWalls = false;
    int32 MeshCount = 0;
    int32 TotalTris = 0;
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
               FVenueNaniteResult* NaniteResult = nullptr);
constexpr double FieldHeight = -5.;
// Builds the adaptive terrain with distant Northamptonshire rolling hills,
// procedural infield paddock paving/runways/service roads, and 100% true-3D
// Nanite trees, shrubs, props, and Silverstone infield architecture (zero 2D cards).
void Countryside(const FLayout& Course, UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& InfieldPaving,
                 const FSceneryCollisionSink* CollisionSink = nullptr,
                 FVenueGroundMask* GroundMask = nullptr);
}
