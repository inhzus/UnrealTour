#pragma once
#include "CoreMinimal.h"

// Step 2 high-speed contact geometry: immutable triangle spatial hash and
// oriented footprint rectangle queries. Pure SI at the API boundary (meters,
// N, radians); triangle storage matches the UE procedural mesh centimetres so
// existing track data can be copied without conversion. No UObject/allocator
// use in queries: safe for the Chaos physics callback.
namespace TourContactGeometry
{
constexpr int32 MaxFootprintSamples=96;

struct FFootprintSample
{
    FVector Ground=FVector::ZeroVector; // world m (contact patch sample point)
    double HeightM=0.;
    double AlongM=0.,LateralM=0.; // offset from footprint center in local axes (m)
    double Weight=0.;              // area / probe share (normalized at combine)
    int32 SurfaceKind=-1;
    double Beyond=0.;              // route edge distance at the sample (cm, sign gate)
    FVector Normal=FVector::UpVector;
};

// A footprint query result. Production triangle-mesh queries fill continuous
// overlap-polygon samples (area-weighted); generic height-callback queries fill
// a deterministic probe grid. Both are combined by the solver with the same
// support/travel/normal-force code.
struct FFootprint
{
    int32 Count=0;
    FFootprintSample Samples[MaxFootprintSamples];
    FVector Center=FVector::ZeroVector; // predicted mid-substep wheel center (world m)
    FVector LongAxis=FVector::ForwardVector; // unit horizontal wheel rolling axis
    FVector LatAxis=FVector::RightVector;    // unit horizontal lateral axis
    double HalfLengthM=.135, HalfWidthM=.14;
    double CenterHeightM=0.;
    double CenterBeyond=0.;
    double MinHeightM=0.,MaxHeightM=0.;
    int32 CenterSurfaceKind=-1;
    bool bOverlapHit=false;
    bool bFieldCoverage=false;
    int32 TrianglesTested=0;

    void Reset()
    {
        Count=0; Center=FVector::ZeroVector; LongAxis=FVector::ForwardVector; LatAxis=FVector::RightVector;
        HalfLengthM=.135; HalfWidthM=.14; CenterHeightM=0.; CenterBeyond=0.; MinHeightM=MaxHeightM=0.;
        CenterSurfaceKind=-1; bOverlapHit=false; bFieldCoverage=false; TrianglesTested=0;
    }
    void AddSample(const FFootprintSample& S)
    {
        if (S.Weight<=0.) return;
        if (Count<MaxFootprintSamples)
        {
            Samples[Count++]=S;
            return;
        }
        // Deterministic overflow merge: fold the new sample into the
        // smallest-weight sample (keeps count bounded, no allocations).
        int32 Lo=0;
        for (int32 I=1; I<Count; ++I)
            if (Samples[I].Weight<Samples[Lo].Weight) Lo=I;
        const double W=Samples[Lo].Weight+S.Weight;
        if (W>0.)
        {
            const double A=Samples[Lo].Weight/W,B=S.Weight/W;
            Samples[Lo].Ground=Samples[Lo].Ground*A+S.Ground*B;
            Samples[Lo].HeightM=Samples[Lo].HeightM*A+S.HeightM*B;
            Samples[Lo].AlongM=Samples[Lo].AlongM*A+S.AlongM*B;
            Samples[Lo].LateralM=Samples[Lo].LateralM*A+S.LateralM*B;
            Samples[Lo].Normal=(Samples[Lo].Normal*A+S.Normal*B).GetSafeNormal();
            Samples[Lo].Weight=W;
        }
    }
};

// Immutable triangle field copied from the track collision mesh. Triangles
// with near-horizontal projection are stored with a 2D AABB and spatial hash
// cell membership (5 m cells in centimetres) for point and rectangle queries.
class FTriangleField
{
public:
    struct FTriangle
    {
        FVector A,AB,AC; // cm
        double Inv=0.;   // 1 / signed 2D cross
        double MinZCm=0.; // min(A.Z, B.Z, C.Z) cm for O(1) Z-ceiling pre-reject on multi-deck crossovers
        FVector2D MinXY=FVector2D(0.,0.),MaxXY=FVector2D(0.,0.);
        FVector Normal=FVector::UpVector; // world unit normal (z >= 0)
        bool bSteep=false;                // > ~60 deg from vertical: not drivable ground
    };
    TArray<FTriangle> Faces;
    TMap<FIntPoint,TArray<int32>> Cells;
    static FIntPoint Key(FVector Pcm) { return {FMath::FloorToInt32(Pcm.X/500.),FMath::FloorToInt32(Pcm.Y/500.)}; }

    void Reset() { Faces.Reset(); Cells.Reset(); }
    void AddTriangleCm(const FVector& A,const FVector& B,const FVector& C);
    void BuildCells();
    int64 AllocatedBytes() const;

    // Point height query (world m input, cm triangles): max triangle Z at XY
    // <= MaxSurfaceZCm, or DefaultHeightM when no qualifying triangle covers
    // the point. Default MaxSurfaceZCm=1e18 preserves identical semantics to
    // the pre-Wave-0 upper-envelope sampler.
    double SamplePointM(const FVector& PointM,double DefaultHeightM,bool& bHit,bool bSkipSteep=false,double MaxSurfaceZCm=1.e18) const;

    // Oriented rectangle footprint query. CenterM/LongAxis/LatAxis in world
    // meters; rectangle spans +-HalfLengthM along LongAxis and +-HalfWidthM
    // along LatAxis. Triangle overlap polygons are clipped exactly against the
    // rectangle (continuous coverage, any triangle width). Samples carry local
    // offsets (m), height (m), overlap area fraction and triangle normal.
    // Uncovered rectangle area is filled with DefaultHeightM when bFieldValid.
    // When MaxSurfaceZCm < 1e17 (multi-deck crossover cells), triangles above
    // MaxSurfaceZCm are rejected both in candidate clipping and internal upper-envelope resolution.
    struct FRectResult
    {
        int32 Count=0;
        FFootprintSample Samples[MaxFootprintSamples];
        double CoveredArea=0.;
        double MinHeightM=0.,MaxHeightM=0.;
        bool bAny=false;
        bool bSweptHit=false;
        int32 TrianglesTested=0;
    };
    void QueryRectangle(const FVector& CenterM,const FVector& LongAxis,const FVector& LatAxis,
        double HalfLengthM,double HalfWidthM,double DefaultHeightM,bool bFieldValid,FRectResult& Out,
        double MaxSurfaceZCm=1.e18) const;
};
}
