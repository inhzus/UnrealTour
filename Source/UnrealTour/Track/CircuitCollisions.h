#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"

class AActor;
class UMaterialInterface;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UProceduralMeshComponent;
class USceneComponent;
class UStaticMesh;

namespace TourTrackCollision
{
// Component tags classifying every colliding trackside surface/prop so
// ATourDriver::NotifyHit and automated tests apply material-specific responses.
inline const FName TagBarrier(TEXT("TourBarrier"));
inline const FName TagTyreBarrier(TEXT("TourTyreBarrier"));
inline const FName TagConcreteBarrier(TEXT("TourConcreteBarrier"));
inline const FName TagKnockableProp(TEXT("TourKnockableProp"));

// Venue.bin collision role per source layer ID (Silverstone 2024 GLB, 57 layers).
enum class EVenueLayerRole : uint8
{
    VisualOnly = 0,     // High-altitude roofs/logos/flags/glass above car reach
    Ground,             // Flat driveable surfaces on LandscapeMesh (32,44,52,55,56,59)
    HardWall,           // Primary Armco & concrete Jersey barriers on Guardrails (0,2,13,31)
    TyreWall,           // Venue rubber tyre barriers on TyreBarriers (1,34)
    SolidStructure,     // Trackside steel/fences/walls/huts/bridges/stands/vehicles
    KnockableBoard      // Lightweight braking distance boards (10: distanz.001)
};

// Deterministic motorsport barrier impact coupling parameters.
struct FBarrierImpactSpec
{
    double Restitution = 0.12;
    double Friction = 0.35;
    double AngularDampScale = 0.85;
};

// High-damping rubber tyre wall: absorbs >95% normal impact energy, no pinball bounce.
inline constexpr FBarrierImpactSpec TyreImpactSpec{0.04, 0.78, 0.65};
// Rigid Armco / concrete / structure wall: low bounce, clean tangential scrub.
inline constexpr FBarrierImpactSpec HardWallImpactSpec{0.12, 0.35, 0.88};

EVenueLayerRole ClassifyVenueLayer(int32 LayerId);
bool IsSolidBarrier(const UPrimitiveComponent* Component);
bool IsTyreBarrier(const UPrimitiveComponent* Component);
bool IsConcreteBarrier(const UPrimitiveComponent* Component);
bool IsKnockableProp(const UPrimitiveComponent* Component);

// Create GC-tracked physical materials owned by ATourTrack / ATourDriver.
UPhysicalMaterial* CreateCarChassisPhysMat(UObject* Outer);
UPhysicalMaterial* CreateTyreBarrierPhysMat(UObject* Outer);
UPhysicalMaterial* CreateArmcoPhysMat(UObject* Outer);
UPhysicalMaterial* CreateConcreteWallPhysMat(UObject* Outer);
UPhysicalMaterial* CreateKnockablePropPhysMat(UObject* Outer);

// Append tightly-fitted closed polygonal cylinder prisms matching SM_TyreStack
// visual bounds for every tyre stack transform (zero racing-line protrusion).
void AppendTyreStackCollision(TourCircuit::FBatch& OutBatch, const TArray<FTransform>& Transforms,
                              const FBox& LocalBounds);

// Append car-reachable triangles (Z intersecting [18, 360] cm) from a Venue
// solid-structure layer into a batched collision mesh.
int32 AppendStructureCollision(TourCircuit::FBatch& OutBatch, int32 LayerId,
                               const TourCircuit::FBatch& SourceBatch);

// Spawn dynamic lightweight knockable braking boards from a Venue mesh layer
// (clusters spatially separated boards into independent simulating rigid bodies).
int32 SpawnKnockableMeshProps(AActor* Owner, USceneComponent* Parent, const TourCircuit::FBatch& SourceBatch,
                              UMaterialInterface* Material, UPhysicalMaterial* PhysMat,
                              float MassKg, TArray<TObjectPtr<UPrimitiveComponent>>& OutProps);

// Spawn dynamic lightweight knockable props (cones, fire extinguishers, FIA brake boards) using
// a tight simulating box hull with the visual static mesh attached as a child.
int32 SpawnKnockableStaticProps(AActor* Owner, USceneComponent* Parent, UStaticMesh* Asset,
                                const TArray<FTransform>& Transforms, UPhysicalMaterial* PhysMat,
                                float MassKg, const TCHAR* NamePrefix,
                                TArray<TObjectPtr<UPrimitiveComponent>>& OutProps,
                                bool bUseTransformGroundZ = false,
                                float MaxDrawDistanceCm = 45000.0f);
}
