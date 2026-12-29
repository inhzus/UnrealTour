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

// Named SI/cm contact-geometry constants (zero inline magic floats).
namespace Constants
{
    inline constexpr double DefaultHalfLengthM = 0.135;          // m (270 mm nominal longitudinal contact patch)
    inline constexpr double DefaultHalfWidthM = 0.14;            // m (280 mm nominal lateral contact patch)
    inline constexpr double SpatialCellSizeCm = 500.0;           // cm (5.0 m spatial hash cell width)
    inline constexpr double UnboundedSurfaceZCm = 1.0e18;        // cm, sentinel disabling upper Z ceiling
    inline constexpr double SurfaceZClampThresholdCm = 1.0e17;   // cm, threshold detecting active multi-deck Z ceiling
    inline constexpr double MToCm = 100.0;                       // cm/m, SI meters to UE centimetres
    inline constexpr double CmToM = 0.01;                        // m/cm, UE centimetres to SI meters
    inline constexpr double ClipDenomEps = 1.0e-15;              // cm, Sutherland-Hodgman edge intersection guard
    inline constexpr double TriDegenerateCrossEps = 1.0e-8;      // cm^2, degenerate 2D triangle guard
    inline constexpr double PointAabbPadCm = 0.001;              // cm, 2D triangle AABB query epsilon
    inline constexpr double BarycentricMinEps = -1.0e-8;         // dimensionless, lower barycentric tolerance
    inline constexpr double BarycentricMaxEps = 1.00000001;      // dimensionless, upper barycentric tolerance
    inline constexpr double RectAreaMultiplier = 4.0;            // dimensionless, full area = 4 * HL * HW
    inline constexpr double MinClipAreaCm2 = 1.0e-5;             // cm^2, minimum clipped overlap polygon area
    inline constexpr double ShoelaceCentroidDivisor = 3.0;       // dimensionless, polygon centroid 3 * Area2 factor
    inline constexpr double ShoelaceDenomEps = 1.0e-12;          // cm^2, polygon centroid denominator guard
    inline constexpr double InvalidSampleHeightM = -1000.0;      // m, invalid ground sample cutoff
    inline constexpr double DefaultEnvSentinelM = -10000.0;      // m, empty-envelope fallback height
    inline constexpr double UpperEnvelopeTolM = 1.0e-4;          // m (0.1 mm), upper-envelope height match tolerance
    inline constexpr double HeightBoundsInitM = 1.0e9;           // m, min/max height accumulator sentinel
    inline constexpr double ResidualCoverageEps = 1.0e-6;        // dimensionless, uncovered patch area threshold
    inline constexpr double ResidualWeightSumEps = 1.0e-9;       // dimensionless, covered-centroid weight guard
}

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
    double HalfLengthM=Constants::DefaultHalfLengthM, HalfWidthM=Constants::DefaultHalfWidthM;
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
        HalfLengthM=Constants::DefaultHalfLengthM; HalfWidthM=Constants::DefaultHalfWidthM; CenterHeightM=0.; CenterBeyond=0.; MinHeightM=MaxHeightM=0.;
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
    static FIntPoint Key(FVector Pcm) { return {FMath::FloorToInt32(Pcm.X/Constants::SpatialCellSizeCm),FMath::FloorToInt32(Pcm.Y/Constants::SpatialCellSizeCm)}; }

    void Reset() { Faces.Reset(); Cells.Reset(); }
    void AddTriangleCm(const FVector& A,const FVector& B,const FVector& C);
    void BuildCells();
    int64 AllocatedBytes() const;

    // Point height query (world m input, cm triangles): max triangle Z at XY
    // <= MaxSurfaceZCm, or DefaultHeightM when no qualifying triangle covers
    // the point. Default MaxSurfaceZCm=1e18 preserves identical semantics to
    // the pre-Wave-0 upper-envelope sampler.
    double SamplePointM(const FVector& PointM,double DefaultHeightM,bool& bHit,bool bSkipSteep=false,double MaxSurfaceZCm=Constants::UnboundedSurfaceZCm) const;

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
        double MaxSurfaceZCm=Constants::UnboundedSurfaceZCm) const;
};
}
