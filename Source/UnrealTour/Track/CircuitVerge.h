#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"

class UTexture2D;

namespace TourCircuit
{
// 1.0 m occupancy and 3-4 Euclidean Chamfer edge-distance mask over Silverstone so
// trackside micro-topography, pixel-level Height-Lerp transitions (2K GroundMask texture),
// worn-earth borders and 3D grass tufts stay strictly accurate across road/runoff/gravel/grass.
struct FVenueGroundMask
{
    static constexpr double MinX = -70000.0;
    static constexpr double MaxX = 160000.0;
    static constexpr double MinY = -90000.0;
    static constexpr double MaxY = 90000.0;
    static constexpr double CellCm = 100.0;
    static constexpr int32 NX = int32((MaxX - MinX) / CellCm) + 1;
    static constexpr int32 NY = int32((MaxY - MinY) / CellCm) + 1;
    static constexpr double DistUnitM = CellCm * 0.01 / 3.0; // 3-4 Chamfer thirds-of-a-cell

    static constexpr uint8 FlagPaved = 1u << 0;     // Venue asphalt runoff, pit lane, venue kerbs
    static constexpr uint8 FlagGravel = 1u << 1;    // Venue gravel / sand traps
    static constexpr uint8 FlagStructure = 1u << 2; // Barriers, walls, buildings, grandstands
    static constexpr uint8 FlagRoad = 1u << 3;      // Procedural circuit road + apron

    TArray<uint8> Flags;
    TArray<uint8> DistNonGrass;   // 3-4 Chamfer distance (in 1/3 cells) to any non-grass flag
    TArray<uint8> DistBorder;     // 3-4 Chamfer distance (in 1/3 cells) to road/paved/gravel edge
    TArray<uint8> DistBarrier;    // 3-4 Chamfer distance (in 1/3 cells) to structures/barriers
    TArray<uint8> DistRoadCenter; // 3-4 Chamfer distance (in 1/3 cells) to procedural road
    TArray<uint8> DistGravel;     // 3-4 Chamfer distance (in 1/3 cells) to gravel traps
    TArray<uint8> DistGrass;      // 3-4 Chamfer distance (in 1/3 cells) inward from grass edge
    bool bBuilt = false;

    void Initialize();
    void MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag);
    void MarkBatch(const FBatch& Batch, uint8 Flag);
    void MarkMeshInstances(const TArray<FTransform>& Transforms, const FBox& LocalBounds,
                           uint8 Flag, double PadCm = 60.0);
    void MarkVenueLayer(int32 LayerId, const FBatch& Batch);
    void MarkRoad(const FLayout& Course);
    void Finalize();

    // Pack R=DistBorder/16m, G=DistBarrier/10m, B=DistGravel/12m, A=DistGrass/10m
    // into a 2048x2048 linear RGBA8 runtime distance-field texture for Height-Lerp shaders.
    void BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const;
    UTexture2D* CreateDistanceTexture(UObject* Outer) const;
    static FLinearColor DistanceTextureBounds();

    bool WorldToGrid(double X, double Y, int32& OutIx, int32& OutIy) const;
    uint8 SampleFlags(double X, double Y) const;
    bool IsGrass(double X, double Y) const;
    double ClearanceM(double X, double Y) const;
    double BorderDistM(double X, double Y) const;
    double BarrierDistM(double X, double Y) const;
    double RoadDistM(double X, double Y) const;
    double GravelDistM(double X, double Y) const;
    double GrassDistM(double X, double Y) const;

    // Smooth rolling English meadow micro-topography (cm) on open grass islands & verges.
    // Strictly 0 within 26.5 m of any road, paved runoff, infield paving, gravel trap, barrier or building
    // so stretched terrain triangles never protrude through paddock/runway/service-road asphalt.
    double MicroReliefCm(double X, double Y) const;

    // Worn earth / dry thatch edge transition [0..1] stored in M_Verge UV1.y (positive half).
    double EdgeDirtFactor(double X, double Y) const;
};

// Build non-colliding beveled apron curb drop & worn-earth verge transition skirt
// along grass-bordered track edges (eliminates floating razor-flat apron seams).
void BuildVergeApronSkirt(const FLayout& Course, const FVenueGroundMask& Mask, FBatch& OutSkirt);

// Wave 1: Build feathered 42-55 cm vertex-alpha transition skirts (M_VergeSkirt)
// along Silverstone L32 gravel trap and L55 asphalt runoff outer grass edges.
void BuildVenueEdgeTransitionSkirts(const UProceduralMeshComponent* LandscapeMesh,
                                    int32 GravelL32Section, int32 RunoffL55Section,
                                    const FVenueGroundMask& Mask, FBatch& OutSkirt);

// Scatter true 3D Nanite ground-cover grass tufts, wild verge grass & clover/weeds
// along kerb borders, gravel/runoff seams, barrier bases and trackside infield meadows.
int32 ScatterTracksideGrass(const FLayout& Course, UProceduralMeshComponent* Parent,
                            const FVenueGroundMask& Mask);
}
