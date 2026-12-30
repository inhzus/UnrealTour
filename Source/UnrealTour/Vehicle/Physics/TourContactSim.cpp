#include "TourContactSim.h"
#include "TourParticle.h"
#include "TourRoadRoughness.h"
#include "../TourCarBody.h"
#include "../TourVehicleRegistry.h"
#include "../../TourMode.h"
#include "../../TourGroundCheck.h"
#include "../../Track/CircuitCollisions.h"
#include "../../Track/CircuitScenery.h"
#include "../../Track/TourTrackCache.h"
#include "../../Track/TourTrackRegistry.h"
#include "Async/Async.h"
#include "Async/ParallelFor.h"
#include "Chaos/ContactModification.h"
#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "HAL/CriticalSection.h"
#include "Misc/CommandLine.h"
#include "Misc/ScopeLock.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "Templates/Atomic.h"
#include "../../Camera/TourChaseCamera.h"

namespace TourContactSimInternal
{
namespace Constants
{
    inline constexpr double MToCm = 100.0;                        // cm/m, [Real] SI meters to Unreal centimetres
    inline constexpr double CmToM = 0.01;                         // m/cm, [Real] Unreal centimetres to SI meters
    inline constexpr double SecToMs = 1000.0;                     // ms/s, [Real] seconds to milliseconds
    inline constexpr double SecToUs = 1.0e6;                      // us/s, [Real] seconds to microseconds
    inline constexpr double UsToMs = 0.001;                       // ms/us, [Real] microseconds to milliseconds
    inline constexpr double FullCircleDeg = 360.0;                // deg, [Real] full wheel revolution wrap
    inline constexpr float  FullCircleDegF = 360.0f;              // deg, [Real] float full wheel revolution wrap
    inline constexpr double QuarterMeanWeight = 0.25;             // dimensionless, [Real] 4-wheel mean weight (1/4)
    inline constexpr double ThirdWeight = 1.0 / 3.0;              // dimensionless, [Real] triangle vertex centroid factor (1/3)
    inline constexpr double GridMinLineThicknessCm = 4.0;         // cm, [Tuned] minimum painted starting-grid line thickness
    inline constexpr double GridMinBoxWidthCm = 100.0;            // cm, [Tuned] minimum painted starting-grid box width
    inline constexpr double ActiveGateEps = 1.0e-6;               // dimensionless, [Tuned] surface/FFB gate threshold
    inline constexpr double FfbGravelSecondaryPhaseRad = 1.13;    // rad, [Tuned] incommensurate gravel secondary phase
    inline constexpr double FfbWetSecondaryPhaseRad = 0.79;       // rad, [Tuned] incommensurate wet puddle secondary phase
    inline constexpr double FfbAbsMinDutyClamp = 0.15;            // dimensionless, [Tuned] minimum ABS pulse duty clamp
    inline constexpr double CellSizeCm = TourContactGeometry::Constants::SpatialCellSizeCm; // cm (500 cm = 5 m)
    inline constexpr double CellHalfSizeCm = 0.5 * CellSizeCm;    // cm (250 cm = 2.5 m)
    inline constexpr double ProjectFastDistCm = 2000.0;           // cm (20 m), [Tuned] local route projection hint radius
    inline constexpr double LargeFaceSpanCm = 2000.0;             // cm (20 m), [Tuned] oversized terrain triangle cutoff
    inline constexpr double LocalProjSpanCm = 1000.0;             // cm (10 m), [Tuned] local projection triangle span limit
    inline constexpr double ProbeCentroidLerp = 0.15;             // dimensionless, [Tuned] inward vertex probe blend
    inline constexpr double InteriorProbeBeyondCm = -20.0;        // cm, [Tuned] interior asphalt probe clearance inside edge
    inline constexpr double LargeFaceZMarginCm = 0.1;             // cm (1 mm), [Tuned] buried large-face Z margin
    inline constexpr double LargeFaceBaryMinEps = -1.0e-5;        // dimensionless, [Tuned] large-face barycentric lower eps
    inline constexpr double LargeFaceBaryMaxEps = 1.00001;        // dimensionless, [Tuned] large-face barycentric upper eps
    inline constexpr double CorridorSegLenSqEps = 1.0e-12;        // cm^2, [Tuned] degenerate route segment guard
    inline constexpr double CorridorStampPadCm = 450.0;           // cm, [Tuned] corridor cell stamp padding
    inline constexpr double CorridorMaxBeyondCm = 400.0;          // cm, [Tuned] max cell-center offset outside road edge
    inline constexpr double FullContainmentBaryEps = 1.0e-7;      // dimensionless, [Tuned] fast-path A full-triangle containment margin
    inline constexpr double FastPathFullCoverageTol = 1.0e-5;     // dimensionless, [Tuned] fast-path B coverage completeness tolerance
    inline constexpr double PaintWeightSumEps = 1.0e-9;           // dimensionless, [Tuned] footprint paint-weight denominator guard
    inline constexpr double ContactHeightPullMinDeltaCm = 1.0e-3; // cm, [Tuned] minimum Z-pull delta to modify contact location
    inline constexpr double RealTouchMinClosingVnMps = 0.05;      // m/s, [Tuned] closing speed confirming physical contact
    inline constexpr double TyreCrushActiveVnMps = 0.05;          // m/s, [Tuned] inward speed keeping tyre crush active
    inline constexpr double PostSolveDeltaVTouchMps = 0.05;       // m/s, [Tuned] post-solve DeltaV confirming physical contact
    inline constexpr double StepTimeMismatchTolS = 1.0e-5;        // s, [Tuned] outer frame vs callback accumulated time tolerance
}

TAtomic<bool> GForceSequentialForTest(false);
TAtomic<bool> GFlatAsphaltFastPathEnabled(true);

struct FAsphaltLocalVertex
{
    double U = 0., V = 0., Z = 0.; // local cm
};

inline void ClipAsphaltPoly(const FAsphaltLocalVertex* In, int32 InCount,
    FAsphaltLocalVertex* Out, int32& OutCount, int32 Axis, double Bound, bool bKeepGreater)
{
    OutCount = 0;
    if (InCount <= 0) return;
    auto Coord = [](const FAsphaltLocalVertex& P, int32 A) { return A == 0 ? P.U : P.V; };
    for (int32 I = 0; I < InCount; ++I)
    {
        const FAsphaltLocalVertex& A = In[(I + InCount - 1) % InCount];
        const FAsphaltLocalVertex& B = In[I];
        const double Ca = Coord(A, Axis), Cb = Coord(B, Axis);
        const bool bAIn = bKeepGreater ? Ca >= Bound : Ca <= Bound;
        const bool bBIn = bKeepGreater ? Cb >= Bound : Cb <= Bound;
        if (bAIn != bBIn)
        {
            const double Denom = Cb - Ca;
            const double T = FMath::Abs(Denom) > TourContactGeometry::Constants::ClipDenomEps ? (Bound - Ca) / Denom : 0.;
            FAsphaltLocalVertex P;
            P.U = A.U + (B.U - A.U) * T;
            P.V = A.V + (B.V - A.V) * T;
            P.Z = A.Z + (B.Z - A.Z) * T;
            if (OutCount < 12) Out[OutCount++] = P;
        }
        if (bBIn && OutCount < 12) Out[OutCount++] = B;
    }
}
} // namespace TourContactSimInternal

namespace TourContactSim
{
// [Real] m, approach/exit padding for elevated overpass bridge-deck shoulders (matches SuzukaCircuitBuilder bBridgeDeck).
inline constexpr double BridgeDeckShoulderPadM = 12.0; // m

// [Real] cm, Monza chicane anti-cut sausage kerb longitudinal half-plateau & taper (matches MonzaCircuitBuilder.cpp:564).
inline constexpr double MonzaSausageHalfPlateauCm = 600.0; // cm
inline constexpr double MonzaSausageTaperCm       = 450.0; // cm

bool IsMonzaSausageKerb(const TourCircuit::FTourCircuitSurvey& Survey, double AlongCm, double AcrossCm, double BeyondCm)
{
    if (BeyondCm < MonzaSausageKerbStartCm || BeyondCm > MonzaSausageKerbEndCm)
    {
        return false;
    }
    // Monza GP signature: 3-color Italian Tricolore kerbs and 11 surveyed bends (chicanes: T1/T2, T4/T5, T8-T10).
    if (Survey.KerbStyle.StripeColorCount != 3 || Survey.Bends.Num() != 11 || Survey.LengthCm <= 1.0)
    {
        return false;
    }
    const double WrappedAlong = Survey.WrapStationCm(AlongCm);
    const int32 SideSign = (AcrossCm >= 0.0) ? 1 : -1;
    for (int32 BIdx = 0; BIdx < 11; ++BIdx)
    {
        const bool bIsChicane = (BIdx == 0 || BIdx == 1 || BIdx == 3 || BIdx == 4 || BIdx == 7 || BIdx == 8 || BIdx == 9);
        if (!bIsChicane) continue;
        const TourCircuit::FBendSpec& B = Survey.Bends[BIdx];
        if (!B.bHasInnerKerb) continue;
        const int32 InnerSign = (B.SignedAngleRad > 0.0) ? 1 : -1;
        if (SideSign != InnerSign) continue;
        const double Apex = 0.5 * (B.EntryCm + B.ExitCm);
        const double StartS = Apex - MonzaSausageHalfPlateauCm - MonzaSausageTaperCm;
        const double EndS = Apex + MonzaSausageHalfPlateauCm + MonzaSausageTaperCm;
        if (WrappedAlong >= StartS && WrappedAlong <= EndS)
        {
            return true;
        }
    }
    return false;
}

double ComputePaintedLineFraction(const TourCircuit::FTourCircuitSurvey& Survey,
    double AlongCm, double AcrossCm, double /*HalfWidthCm*/, double BeyondCm)
{
    // 1. FIA track-edge white boundary line: BeyondCm in [-16, 0] cm (strictly outside -25 cm fast-path boundary!).
    if (BeyondCm >= PaintedEdgeLineInnerCm && BeyondCm <= PaintedEdgeLineOuterCm)
    {
        return 1.0;
    }
    if (BeyondCm > PaintedEdgeLineOuterCm)
    {
        return 0.0;
    }

    // 2. Starting-grid painted white boxes (O(1) station band reject when away from S/F straight).
    const TourCircuit::FStartingGridConfig& Grid = Survey.StartingGrid;
    if (Grid.MaxBoxes <= 0 || Survey.LengthCm <= 1.0)
    {
        return 0.0;
    }
    const double Wrapped = Survey.WrapStationCm(AlongCm);
    // Express station relative to S/F line in [-Length/2, +Length/2] so negative grid stations compare directly.
    const double SignedS = (Wrapped > 0.5 * Survey.LengthCm) ? (Wrapped - Survey.LengthCm) : Wrapped;
    const double GridMinS = Grid.FirstBoxStationCm - double(Grid.MaxBoxes - 1) * Grid.LongitudinalStepCm
        - Grid.SideArmLengthCm - Grid.LineThicknessCm;
    const double GridMaxS = Grid.FirstBoxStationCm + Grid.LineThicknessCm;
    if (SignedS < GridMinS || SignedS > GridMaxS)
    {
        return 0.0;
    }

    const double HalfThick = 0.5 * FMath::Max(TourContactSimInternal::Constants::GridMinLineThicknessCm, Grid.LineThicknessCm);
    const double HalfBoxW = 0.5 * FMath::Max(TourContactSimInternal::Constants::GridMinBoxWidthCm, Grid.BoxWidthCm);
    for (int32 Slot = 0; Slot < Grid.MaxBoxes; ++Slot)
    {
        const double FrontS = Grid.FirstBoxStationCm - double(Slot) * Grid.LongitudinalStepCm;
        const double RearS = FrontS - Grid.SideArmLengthCm;
        if (SignedS < RearS - HalfThick || SignedS > FrontS + HalfThick)
        {
            continue;
        }
        const double BoxCenterLat = double((Slot % 2 == 0) ? Grid.PoleSide : -Grid.PoleSide) * Grid.LateralOffsetCm;
        const double RelLat = FMath::Abs(AcrossCm - BoxCenterLat);
        if (RelLat > HalfBoxW + HalfThick)
        {
            continue;
        }
        // Front white stop bar
        if (FMath::Abs(SignedS - FrontS) <= HalfThick && RelLat <= HalfBoxW)
        {
            return 1.0;
        }
        // Left/right side guide arms
        if (SignedS <= FrontS + HalfThick && SignedS >= RearS - HalfThick
            && FMath::Abs(RelLat - HalfBoxW) <= HalfThick)
        {
            return 1.0;
        }
    }
    return 0.0;
}

int32 ClassifyTrackSurfaceWithPaint(const TourCircuit::FTourCircuitSurvey& Survey,
    const TourCircuit::FGroundSurfaceGrid* SurfaceGrid,
    double WorldXCm, double WorldYCm,
    double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm,
    bool bIncludePaintedLine)
{
    if (BeyondCm <= TourContactSimInternal::Constants::ActiveGateEps)
    {
        if (bIncludePaintedLine && ComputePaintedLineFraction(Survey, AlongCm, AcrossCm, HalfWidthCm, BeyondCm) > 0.5)
        {
            return int32(TourTire::ESurface::PaintedLine);
        }
        return int32(TourTire::ESurface::DryAsphalt);
    }
    const double KerbW = Survey.KerbStyle.WidthCm > 0. ? Survey.KerbStyle.WidthCm : KerbPhysicalWidthCm;
    if (BeyondCm < KerbW)
    {
        const double MidProbe = (AcrossCm >= 0. ? 1. : -1.) * (HalfWidthCm + 0.5 * KerbW);
        if (Survey.KerbRumbleAt(AlongCm, MidProbe, HalfWidthCm) > KerbEnvelopeThreshold)
            return int32(TourTire::ESurface::Kerb);
    }
    // Wave 1B: Monza chicane yellow anti-cut sausage kerbs [146..194] cm are Kerb, never Grass.
    if (IsMonzaSausageKerb(Survey, AlongCm, AcrossCm, BeyondCm))
    {
        return int32(TourTire::ESurface::Kerb);
    }
    // Multi-deck elevated overpass bridge deck: concrete/asphalt shoulders span cleanly from the
    // white edge line to the Jersey parapet walls with zero grass; guard directly on 3D station
    // so upper bridge-deck wheels NEVER inherit lower-deck grass flags from the 2D SurfaceGrid.
    if (Survey.Crossover.bActive && Survey.Crossover.OverpassEndM > Survey.Crossover.OverpassStartM)
    {
        const double AlongM = Survey.WrapStationCm(AlongCm) * TourContactSimInternal::Constants::CmToM;
        if (AlongM >= (Survey.Crossover.OverpassStartM - BridgeDeckShoulderPadM) &&
            AlongM <= (Survey.Crossover.OverpassEndM + BridgeDeckShoulderPadM))
        {
            return int32(TourTire::ESurface::PavedRunoff);
        }
    }
    if (SurfaceGrid && SurfaceGrid->IsValid())
    {
        uint8 Code = TourCircuit::FGroundSurfaceGrid::CodeGrass;
        if (SurfaceGrid->SampleCodeCm(WorldXCm, WorldYCm, Code))
        {
            if (Code == TourCircuit::FGroundSurfaceGrid::CodeGravel)
                return int32(TourTire::ESurface::Gravel);
            if (Code == TourCircuit::FGroundSurfaceGrid::CodePavedRunoff)
                return int32(TourTire::ESurface::PavedRunoff);
            return int32(TourTire::ESurface::Grass);
        }
    }
    return int32(TourTire::ESurface::Grass);
}

int32 ClassifyTrackSurface(const TourCircuit::FTourCircuitSurvey& Survey,
    const TourCircuit::FGroundSurfaceGrid* SurfaceGrid,
    double WorldXCm, double WorldYCm,
    double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm)
{
    return ClassifyTrackSurfaceWithPaint(Survey, SurfaceGrid, WorldXCm, WorldYCm,
        AlongCm, AcrossCm, HalfWidthCm, BeyondCm, /*bIncludePaintedLine=*/false);
}

int32 ClassifyTrackSurface(const TourCircuit::FTourCircuitSurvey& Survey,
    double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm)
{
    return ClassifyTrackSurface(Survey, nullptr, 0., 0., AlongCm, AcrossCm, HalfWidthCm, BeyondCm);
}

int32 ClassifyTrackSurface(double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm)
{
    static const TSharedRef<const TourCircuit::FTourCircuitSurvey> DefaultSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    return ClassifyTrackSurface(*DefaultSurvey, nullptr, 0., 0., AlongCm, AcrossCm, HalfWidthCm, BeyondCm);
}

double ComputeFfbGravelChatterNm(double LeftGravelFrac, double RightGravelFrac, double SpeedMps, double TimeS)
{
    const double L = FMath::Clamp(FMath::IsFinite(LeftGravelFrac) ? LeftGravelFrac : 0.0, 0.0, 1.0);
    const double R = FMath::Clamp(FMath::IsFinite(RightGravelFrac) ? RightGravelFrac : 0.0, 0.0, 1.0);
    const double MaxG = FMath::Max(L, R);
    if (MaxG <= TourContactSimInternal::Constants::ActiveGateEps) return 0.0;
    const double V = FMath::Abs(FMath::IsFinite(SpeedMps) ? SpeedMps : 0.0);
    const double SpeedGate = FMath::SmoothStep(FfbGravelSpeedOnsetMps, FfbGravelSpeedFullMps, V);
    if (SpeedGate <= TourContactSimInternal::Constants::ActiveGateEps) return 0.0;
    const double T = FMath::IsFinite(TimeS) ? TimeS : 0.0;
    const double Wave = (FMath::Sin(T * UE_DOUBLE_TWO_PI * FfbGravelPrimaryHz)
        + FfbGravelSecondaryWeight * FMath::Sin(T * UE_DOUBLE_TWO_PI * FfbGravelSecondaryHz + TourContactSimInternal::Constants::FfbGravelSecondaryPhaseRad))
        / (1.0 + FfbGravelSecondaryWeight);
    const double ChatterNm = FfbGravelChatterMaxNm * MaxG * SpeedGate * Wave;
    // Right wheel in gravel pulls rim right (+); left wheel in gravel pulls rim left (-).
    const double AsymTugNm = FfbGravelAsymTugMaxNm * (R - L) * SpeedGate;
    return ChatterNm + AsymTugNm;
}

double ComputeFfbFrontLockupChatterNm(double LeftFrontLockup, double RightFrontLockup, bool bAbsActive, double TimeS)
{
    if (bAbsActive) return 0.0;
    const double L = FMath::Clamp(FMath::IsFinite(LeftFrontLockup) ? LeftFrontLockup : 0.0, 0.0, 1.0);
    const double R = FMath::Clamp(FMath::IsFinite(RightFrontLockup) ? RightFrontLockup : 0.0, 0.0, 1.0);
    const double MaxLock = FMath::Max(L, R);
    if (MaxLock <= FfbFrontLockupOnset) return 0.0;
    const double Norm = FMath::Clamp((MaxLock - FfbFrontLockupOnset)
        / FMath::Max(TourContactSimInternal::Constants::ActiveGateEps, 1.0 - FfbFrontLockupOnset), 0.0, 1.0);
    const double Hz = FMath::Lerp(FfbFrontLockupMinHz, FfbFrontLockupMaxHz, Norm);
    const double T = FMath::IsFinite(TimeS) ? TimeS : 0.0;
    return FMath::Clamp(FfbFrontLockupMaxNm * Norm * FMath::Sin(T * UE_DOUBLE_TWO_PI * Hz),
        -FfbFrontLockupMaxNm, FfbFrontLockupMaxNm);
}

double ComputeFfbWetChatterNm(double LeftWaterDepthMm, double RightWaterDepthMm, double SpeedMps, double TimeS)
{
    const double L = (FMath::IsFinite(LeftWaterDepthMm) && LeftWaterDepthMm > 0.0) ? LeftWaterDepthMm : 0.0;
    const double R = (FMath::IsFinite(RightWaterDepthMm) && RightWaterDepthMm > 0.0) ? RightWaterDepthMm : 0.0;
    const double MaxDepth = FMath::Max(L, R);
    if (MaxDepth <= FfbWetDepthOnsetMm) return 0.0;
    const double V = FMath::Abs(FMath::IsFinite(SpeedMps) ? SpeedMps : 0.0);
    const double SpeedGate = FMath::SmoothStep(FfbWetSpeedOnsetMps, FfbWetSpeedFullMps, V);
    if (SpeedGate <= TourContactSimInternal::Constants::ActiveGateEps) return 0.0;
    const double DepthGate = FMath::SmoothStep(FfbWetDepthOnsetMm, FfbWetDepthFullMm, MaxDepth);
    const double T = FMath::IsFinite(TimeS) ? TimeS : 0.0;
    const double Wave = (FMath::Sin(T * UE_DOUBLE_TWO_PI * FfbWetPrimaryHz)
        + FfbWetSecondaryWeight * FMath::Sin(T * UE_DOUBLE_TWO_PI * FfbWetSecondaryHz + TourContactSimInternal::Constants::FfbWetSecondaryPhaseRad))
        / (1.0 + FfbWetSecondaryWeight);
    return FMath::Clamp(FfbWetChatterMaxNm * DepthGate * SpeedGate * Wave,
        -FfbWetChatterMaxNm, FfbWetChatterMaxNm);
}

void SetForceSequentialForTest(bool bSequential)
{
    TourContactSimInternal::GForceSequentialForTest.Store(bSequential);
}

bool IsForceSequentialForTest()
{
    return TourContactSimInternal::GForceSequentialForTest.Load();
}

void SetFlatAsphaltFastPathEnabledForTest(bool bEnabled)
{
    TourContactSimInternal::GFlatAsphaltFastPathEnabled.Store(bEnabled);
}

bool IsFlatAsphaltFastPathEnabledForTest()
{
    return TourContactSimInternal::GFlatAsphaltFastPathEnabled.Load();
}
} // namespace TourContactSim

// Immutable copy of driveable triangles & immutable 3D circuit survey. Build once on GT.
// No UObject calls, allocators, guard rails or world locks in the 960 Hz physics callback.
struct FTourTiles
{
    struct FAsphaltCell
    {
        TArray<int32> FaceIndices; // Indices into Field.Faces (zero duplicate geometry)
        bool bFastSafe = false;    // True iff strictly single-sheet upper-envelope main asphalt
    };

    TourContactGeometry::FTriangleField Field;
    TourDrive::FRoute Route;
    TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey;
    TSharedPtr<const TourCircuit::FGroundSurfaceGrid> SurfaceGrid;
    TMap<FIntPoint, FAsphaltCell> AsphaltCells;
    TSet<FIntPoint> MultiDeckCells; // 5 m cells overlapping two vertically separated crossing decks (empty on planar/non-crossing tracks)
    int32 FastSafeCellCount = 0;
    int32 AsphaltCellFaceRefs = 0;

    static constexpr uint32 TilesCacheBuilderVer = 2u;

    static uint64 ComputeMeshAndRouteHash(ATourTrack* Track, UProceduralMeshComponent* Mesh,
        const TourDrive::FRoute& InRoute, const TourCircuit::FTourCircuitSurvey& InSurvey)
    {
        uint64 H = TourTrackCache::HashBytes64(&TilesCacheBuilderVer, sizeof(TilesCacheBuilderVer));
        const uint32 TrackIdVal = Track ? uint32(Track->GetTrackId()) : 0xFFFFFFFFu;
        H = TourTrackCache::HashBytes64(&TrackIdVal, sizeof(TrackIdVal), H);
        const double FastMargin = TourContactSim::FlatAsphaltFastPathMarginCm;
        const double TriFilter = TourContactSim::FlatAsphaltTriFilterBeyondCm;
        H = TourTrackCache::HashBytes64(&FastMargin, sizeof(FastMargin), H);
        H = TourTrackCache::HashBytes64(&TriFilter, sizeof(TriFilter), H);
        if (Mesh)
        {
            const int32 NumSec = Mesh->GetNumSections();
            H = TourTrackCache::HashBytes64(&NumSec, sizeof(NumSec), H);
            for (int32 I = 0; I < NumSec; ++I)
            {
                const auto* Part = Mesh->GetProcMeshSection(I);
                if (!Part || !Part->bEnableCollision) continue;
                const int32 NV = Part->ProcVertexBuffer.Num();
                const int32 NI = Part->ProcIndexBuffer.Num();
                H = TourTrackCache::HashBytes64(&I, sizeof(I), H);
                H = TourTrackCache::HashBytes64(&NV, sizeof(NV), H);
                H = TourTrackCache::HashBytes64(&NI, sizeof(NI), H);
                uint32 VertCrc = 0u;
                for (const FProcMeshVertex& V : Part->ProcVertexBuffer)
                {
                    VertCrc = FCrc::MemCrc32(&V.Position, sizeof(V.Position), VertCrc);
                }
                const uint32 IdxCrc = NI > 0
                    ? FCrc::MemCrc32(Part->ProcIndexBuffer.GetData(), NI * sizeof(uint32))
                    : 0u;
                H = TourTrackCache::HashBytes64(&VertCrc, sizeof(VertCrc), H);
                H = TourTrackCache::HashBytes64(&IdxCrc, sizeof(IdxCrc), H);
            }
        }
        const int32 NRoute = InRoute.Points.Num();
        H = TourTrackCache::HashBytes64(&NRoute, sizeof(NRoute), H);
        H = TourTrackCache::HashBytes64(&InRoute.Length, sizeof(InRoute.Length), H);
        if (!InRoute.Points.IsEmpty())
        {
            const uint32 PtsCrc = FCrc::MemCrc32(InRoute.Points.GetData(), NRoute * sizeof(FVector2D));
            H = TourTrackCache::HashBytes64(&PtsCrc, sizeof(PtsCrc), H);
        }
        if (!InSurvey.HalfWidthsCm.IsEmpty())
        {
            const uint32 WidCrc = FCrc::MemCrc32(InSurvey.HalfWidthsCm.GetData(),
                InSurvey.HalfWidthsCm.Num() * sizeof(double));
            H = TourTrackCache::HashBytes64(&WidCrc, sizeof(WidCrc), H);
        }
        return H;
    }

    bool SerializeToBytes(TArray<uint8>& OutBytes) const
    {
        OutBytes.Reset();
        OutBytes.Reserve(int32(Field.AllocatedBytes()) + AsphaltCellFaceRefs * 4 + 65536);
        FMemoryWriter Ar(OutBytes);

        int32 NumFaces = Field.Faces.Num();
        Ar << NumFaces;
        for (const auto& F : Field.Faces)
        {
            FVector A = F.A, AB = F.AB, AC = F.AC, Normal = F.Normal;
            FVector2D MinXY = F.MinXY, MaxXY = F.MaxXY;
            double Inv = F.Inv;
            double MinZCm = F.MinZCm;
            uint8 Steep = F.bSteep ? 1u : 0u;
            Ar << A << AB << AC << Inv << MinZCm << MinXY << MaxXY << Normal << Steep;
        }

        int32 NumCells = Field.Cells.Num();
        Ar << NumCells;
        for (const auto& Pair : Field.Cells)
        {
            FIntPoint Key = Pair.Key;
            int32 Count = Pair.Value.Num();
            Ar << Key << Count;
            if (Count > 0)
            {
                Ar.Serialize(const_cast<int32*>(Pair.Value.GetData()), int64(Count) * sizeof(int32));
            }
        }

        int32 NumAsphaltCells = AsphaltCells.Num();
        int32 FastCount = FastSafeCellCount;
        int32 FaceRefs = AsphaltCellFaceRefs;
        Ar << NumAsphaltCells << FastCount << FaceRefs;
        for (const auto& Pair : AsphaltCells)
        {
            FIntPoint Key = Pair.Key;
            uint8 Safe = Pair.Value.bFastSafe ? 1u : 0u;
            int32 Count = Pair.Value.FaceIndices.Num();
            Ar << Key << Safe << Count;
            if (Count > 0)
            {
                Ar.Serialize(const_cast<int32*>(Pair.Value.FaceIndices.GetData()), int64(Count) * sizeof(int32));
            }
        }

        int32 NumMultiDeck = MultiDeckCells.Num();
        Ar << NumMultiDeck;
        for (const FIntPoint& Key : MultiDeckCells)
        {
            FIntPoint K = Key;
            Ar << K;
        }
        return !Ar.IsError();
    }

    bool DeserializeFromBytes(const TArray<uint8>& InBytes)
    {
        Field.Reset();
        AsphaltCells.Reset();
        MultiDeckCells.Reset();
        FastSafeCellCount = 0;
        AsphaltCellFaceRefs = 0;
        if (InBytes.IsEmpty()) return false;

        FMemoryReader Ar(InBytes);
        int32 NumFaces = 0;
        Ar << NumFaces;
        if (Ar.IsError() || NumFaces < 0 || NumFaces > 4000000) return false;
        Field.Faces.SetNum(NumFaces);
        for (int32 I = 0; I < NumFaces; ++I)
        {
            auto& F = Field.Faces[I];
            uint8 Steep = 0u;
            Ar << F.A << F.AB << F.AC << F.Inv << F.MinZCm << F.MinXY << F.MaxXY << F.Normal << Steep;
            F.bSteep = (Steep != 0u);
            if (Ar.IsError()) return false;
        }

        int32 NumCells = 0;
        Ar << NumCells;
        if (Ar.IsError() || NumCells < 0 || NumCells > 2000000) return false;
        Field.Cells.Reserve(NumCells);
        for (int32 I = 0; I < NumCells; ++I)
        {
            FIntPoint Key;
            int32 Count = 0;
            Ar << Key << Count;
            if (Ar.IsError() || Count < 0 || Count > 100000 || Ar.TotalSize() - Ar.Tell() < int64(Count) * int64(sizeof(int32)))
            {
                return false;
            }
            TArray<int32>& Arr = Field.Cells.Add(Key);
            Arr.SetNumUninitialized(Count);
            if (Count > 0)
            {
                Ar.Serialize(Arr.GetData(), int64(Count) * sizeof(int32));
            }
            if (Ar.IsError()) return false;
        }

        int32 NumAsphaltCells = 0;
        Ar << NumAsphaltCells << FastSafeCellCount << AsphaltCellFaceRefs;
        if (Ar.IsError() || NumAsphaltCells < 0 || NumAsphaltCells > 500000) return false;
        AsphaltCells.Reserve(NumAsphaltCells);
        for (int32 I = 0; I < NumAsphaltCells; ++I)
        {
            FIntPoint Key;
            uint8 Safe = 0u;
            int32 Count = 0;
            Ar << Key << Safe << Count;
            if (Ar.IsError() || Count < 0 || Count > 4096 || Ar.TotalSize() - Ar.Tell() < int64(Count) * int64(sizeof(int32)))
            {
                return false;
            }
            FAsphaltCell& Cell = AsphaltCells.Add(Key);
            Cell.bFastSafe = (Safe != 0u);
            Cell.FaceIndices.SetNumUninitialized(Count);
            if (Count > 0)
            {
                Ar.Serialize(Cell.FaceIndices.GetData(), int64(Count) * sizeof(int32));
            }
            if (Ar.IsError()) return false;
        }

        int32 NumMultiDeck = 0;
        Ar << NumMultiDeck;
        if (Ar.IsError() || NumMultiDeck < 0 || NumMultiDeck > 500000) return false;
        MultiDeckCells.Reserve(NumMultiDeck);
        for (int32 I = 0; I < NumMultiDeck; ++I)
        {
            FIntPoint Key;
            Ar << Key;
            if (Ar.IsError()) return false;
            MultiDeckCells.Add(Key);
        }
        return !Ar.IsError();
    }

    FTourTiles(const TourDrive::FRoute& InRoute,
        const TSharedRef<const TourCircuit::FTourCircuitSurvey>& InSurvey,
        TSharedPtr<const TourCircuit::FGroundSurfaceGrid> InSurfaceGrid)
        : Route(InRoute)
        , Survey(InSurvey)
        , SurfaceGrid(MoveTemp(InSurfaceGrid))
    {
    }

    static TSharedRef<const FTourTiles> BuildOrLoadFromTrack(ATourTrack* Track, const TourDrive::FRoute& InRoute)
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> ActiveSurvey =
            Track ? Track->GetSurvey()
            : (InRoute.Survey.IsValid() ? InRoute.Survey.ToSharedRef()
                : TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP));
        const TSharedPtr<const TourCircuit::FGroundSurfaceGrid> ActiveSurfaceGrid =
            Track ? Track->GetGroundSurfaceGrid() : nullptr;

        auto* Mesh = FindObject<UProceduralMeshComponent>(Track, TEXT("Circuit"));
        const double StartS = FPlatformTime::Seconds();

        uint64 CacheHash = 0ull;
        FString CacheFile;
        if (Track && Mesh && !TourTrackCache::IsCacheDisabled())
        {
            CacheHash = ComputeMeshAndRouteHash(Track, Mesh, InRoute, *ActiveSurvey);
            CacheFile = FString::Printf(TEXT("TourTiles_%u_%016llx.tcache"), uint32(Track->GetTrackId()), CacheHash);
            TArray<uint8> CachedBytes;
            if (TourTrackCache::LoadCacheBlob(CacheFile, TourTrackCache::ECacheKind::TourTiles, CacheHash, CachedBytes))
            {
                TSharedRef<FTourTiles> Loaded = MakeShared<FTourTiles>(InRoute, ActiveSurvey, ActiveSurfaceGrid);
                if (Loaded->DeserializeFromBytes(CachedBytes))
                {
                    const double ElapsedMs = (FPlatformTime::Seconds() - StartS) * TourContactSimInternal::Constants::SecToMs;
                    UE_LOG(LogTemp, Display, TEXT("TOUR ground cache (disk hit %.1f ms) triangles=%d cells=%d asphaltFastCells=%d/%d bytes=%lld"),
                        ElapsedMs, Loaded->Field.Faces.Num(), Loaded->Field.Cells.Num(),
                        Loaded->FastSafeCellCount, Loaded->Field.Cells.Num(), Loaded->Field.AllocatedBytes());
                    return Loaded;
                }
            }
        }

        TSharedRef<FTourTiles> Built = MakeShared<FTourTiles>(InRoute, ActiveSurvey, ActiveSurfaceGrid);
        for (int32 I = 0; Mesh && I < Mesh->GetNumSections(); ++I)
        {
            const auto* Part = Mesh->GetProcMeshSection(I);
            if (!Part || !Part->bEnableCollision) continue;
            auto Vertex = [&](int32 K) { return Part->ProcVertexBuffer[Part->ProcIndexBuffer[K]].Position; };
            for (int32 K = 0; K < Part->ProcIndexBuffer.Num(); K += 3)
            {
                const FVector A = Vertex(K), B = Vertex(K + 1), C = Vertex(K + 2);
                Built->Field.AddTriangleCm(A, B, C);
            }
        }
        Built->Field.BuildCells();
        Built->BuildAsphaltFastPath();
        const double ElapsedMs = (FPlatformTime::Seconds() - StartS) * TourContactSimInternal::Constants::SecToMs;
        UE_LOG(LogTemp, Display, TEXT("TOUR ground cache (built %.1f ms) triangles=%d cells=%d asphaltFastCells=%d/%d bytes=%lld"),
            ElapsedMs, Built->Field.Faces.Num(), Built->Field.Cells.Num(),
            Built->FastSafeCellCount, Built->Field.Cells.Num(), Built->Field.AllocatedBytes());

        if (!CacheFile.IsEmpty() && Built->Field.Faces.Num() > 0 && !TourTrackCache::IsCacheDisabled())
        {
            TSharedRef<const FTourTiles> KeepAlive = Built;
            Async(EAsyncExecution::ThreadPool, [KeepAlive, CacheFile, CacheHash]()
            {
                TArray<uint8> Bytes;
                if (KeepAlive->SerializeToBytes(Bytes))
                {
                    TourTrackCache::SaveCacheBlob(CacheFile, TourTrackCache::ECacheKind::TourTiles, CacheHash, Bytes);
                }
            });
        }
        return Built;
    }

    FTourTiles(ATourTrack* Track, const TourDrive::FRoute& InRoute)
        : Route(InRoute)
        , Survey(Track ? Track->GetSurvey()
            : (InRoute.Survey.IsValid() ? InRoute.Survey.ToSharedRef()
                : TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP)))
        , SurfaceGrid(Track ? Track->GetGroundSurfaceGrid() : nullptr)
    {
        auto* Mesh = FindObject<UProceduralMeshComponent>(Track, TEXT("Circuit"));
        for (int32 I = 0; Mesh && I < Mesh->GetNumSections(); ++I)
        {
            const auto* Part = Mesh->GetProcMeshSection(I);
            if (!Part || !Part->bEnableCollision) continue;
            auto Vertex = [&](int32 K) { return Part->ProcVertexBuffer[Part->ProcIndexBuffer[K]].Position; };
            for (int32 K = 0; K < Part->ProcIndexBuffer.Num(); K += 3)
            {
                const FVector A = Vertex(K), B = Vertex(K + 1), C = Vertex(K + 2);
                Field.AddTriangleCm(A, B, C);
            }
        }
        Field.BuildCells();
        BuildAsphaltFastPath();
        UE_LOG(LogTemp, Display, TEXT("TOUR ground cache triangles=%d cells=%d asphaltFastCells=%d/%d bytes=%lld"),
            Field.Faces.Num(), Field.Cells.Num(), FastSafeCellCount, Field.Cells.Num(), Field.AllocatedBytes());
    }

    FTourTiles(const TourContactGeometry::FTriangleField& InField, const TourDrive::FRoute& InRoute,
        const TSharedRef<const TourCircuit::FTourCircuitSurvey>& InSurvey,
        TSharedPtr<const TourCircuit::FGroundSurfaceGrid> InSurfaceGrid = nullptr,
        bool bUseReferenceLinearScan = false)
        : Field(InField)
        , Route(InRoute)
        , Survey(InSurvey)
        , SurfaceGrid(MoveTemp(InSurfaceGrid))
    {
        if (Field.Cells.IsEmpty() && !Field.Faces.IsEmpty())
        {
            Field.BuildCells();
        }
        if (bUseReferenceLinearScan)
        {
            BuildAsphaltFastPathReferenceLinear();
        }
        else
        {
            BuildAsphaltFastPath();
        }
    }

    // Core per-cell evaluator shared verbatim by both road-corridor ParallelFor builder
    // and reference linear-scan builder to guarantee 100% bit-identical AsphaltCells.
    bool EvaluateAsphaltCell(const FIntPoint& CellKey, const TArray<int32>& FaceList,
        const TourDrive::FProjection& CellPatch, FAsphaltCell& OutCell) const
    {
        using namespace TourContactSimInternal::Constants;
        const int32 RouteCount = Route.Points.Num() - 1;
        auto ProjectFast = [&](const FVector2D& Pcm, int32 PreferEdge) -> TourDrive::FProjection
        {
            if (PreferEdge >= 0 && PreferEdge < RouteCount)
            {
                const double DistSq = FVector2D::DistSquared(Pcm, Route.Points[PreferEdge]);
                if (DistSq < ProjectFastDistCm * ProjectFastDistCm)
                {
                    return Route.Project(Pcm, PreferEdge);
                }
            }
            return Route.Project(Pcm);
        };

        const double MinX = double(CellKey.X) * CellSizeCm;
        const double MaxX = MinX + CellSizeCm;
        const double MinY = double(CellKey.Y) * CellSizeCm;
        const double MaxY = MinY + CellSizeCm;
        const FVector2D CellCenter(MinX + CellHalfSizeCm, MinY + CellHalfSizeCm);

        TArray<int32> AsphaltFaces;
        TArray<int32> LargeFaces;
        AsphaltFaces.Reserve(32);
        LargeFaces.Reserve(8);

        bool bCellSafe = true;
        double MinRoadZCm = TourContactGeometry::Constants::UnboundedSurfaceZCm;

        for (int32 FaceIdx : FaceList)
        {
            const TourContactGeometry::FTriangleField::FTriangle& F = Field.Faces[FaceIdx];
            if (F.bSteep) continue;

            const double SpanX = F.MaxXY.X - F.MinXY.X;
            const double SpanY = F.MaxXY.Y - F.MinXY.Y;
            if (SpanX > LargeFaceSpanCm || SpanY > LargeFaceSpanCm)
            {
                LargeFaces.Add(FaceIdx);
                continue;
            }

            const FVector V0 = F.A;
            const FVector V1 = F.A + F.AB;
            const FVector V2 = F.A + F.AC;
            const bool bUseLocalProj = (SpanX <= LocalProjSpanCm && SpanY <= LocalProjSpanCm);
            const int32 VHint = bUseLocalProj ? CellPatch.Edge : INDEX_NONE;
            const auto P0 = ProjectFast(FVector2D(V0.X, V0.Y), VHint);
            const auto P1 = ProjectFast(FVector2D(V1.X, V1.Y), VHint);
            const auto P2 = ProjectFast(FVector2D(V2.X, V2.Y), VHint);
            const double B0 = P0.Distance - Survey->Width(P0.Edge);
            const double B1 = P1.Distance - Survey->Width(P1.Edge);
            const double B2 = P2.Distance - Survey->Width(P2.Edge);

            // Exclude white lines ([-16, 0] cm), FIA kerbs ([0, 103] cm), gutters, and verges.
            if (FMath::Min3(B0, B1, B2) >= TourContactSim::FlatAsphaltTriFilterBeyondCm)
            {
                continue;
            }

            // Verify upper-envelope status strictly on probes inside the interior-asphalt
            // region (Beyond < -20 cm) so off-track verge/terrain triangles that merely tuck
            // underneath the road edge are recognized as buried under the road, not partially occluded.
            const FVector Centroid = (V0 + V1 + V2) * ThirdWeight;
            const FVector Probes[7] = {
                Centroid,
                FMath::Lerp(V0, Centroid, ProbeCentroidLerp),
                FMath::Lerp(V1, Centroid, ProbeCentroidLerp),
                FMath::Lerp(V2, Centroid, ProbeCentroidLerp),
                0.5 * (V0 + V1),
                0.5 * (V1 + V2),
                0.5 * (V2 + V0)
            };
            int32 InteriorProbeCount = 0;
            int32 OnEnvelopeCount = 0;
            int32 BuriedCount = 0;
            for (const FVector& Probe : Probes)
            {
                const auto PP = ProjectFast(FVector2D(Probe.X, Probe.Y), VHint);
                const double ProbeBeyond = PP.Distance - Survey->Width(PP.Edge);
                if (ProbeBeyond >= InteriorProbeBeyondCm) continue;
                ++InteriorProbeCount;
                bool bHit = false;
                const double EnvM = Field.SamplePointM(Probe * CmToM,
                    TourContactGeometry::Constants::DefaultEnvSentinelM, bHit, true);
                const double TriZM = Probe.Z * CmToM;
                if (!bHit || TriZM >= EnvM - TourContactGeometry::Constants::UpperEnvelopeTolM)
                {
                    ++OnEnvelopeCount;
                }
                else
                {
                    ++BuriedCount;
                }
            }
            if (InteriorProbeCount == 0 || OnEnvelopeCount == 0)
            {
                continue;
            }
            if (BuriedCount > 0)
            {
                bCellSafe = false;
                break;
            }

            AsphaltFaces.Add(FaceIdx);
            MinRoadZCm = FMath::Min(MinRoadZCm, FMath::Min3(V0.Z, V1.Z, V2.Z));
        }

        if (bCellSafe && AsphaltFaces.Num() > 0 && !LargeFaces.IsEmpty())
        {
            const FVector2D CellPts[5] = {
                FVector2D(MinX, MinY), FVector2D(MaxX, MinY),
                FVector2D(MaxX, MaxY), FVector2D(MinX, MaxY),
                CellCenter
            };
            for (int32 LargeIdx : LargeFaces)
            {
                const TourContactGeometry::FTriangleField::FTriangle& LF = Field.Faces[LargeIdx];
                const double LargeMaxZ = FMath::Max3(LF.A.Z, (LF.A + LF.AB).Z, (LF.A + LF.AC).Z);
                if (LargeMaxZ < MinRoadZCm - LargeFaceZMarginCm)
                {
                    continue;
                }
                for (const FVector2D& Pt : CellPts)
                {
                    const auto PP = ProjectFast(Pt, CellPatch.Edge);
                    if (PP.Distance - Survey->Width(PP.Edge) >= InteriorProbeBeyondCm) continue;
                    const FVector D(Pt.X - LF.A.X, Pt.Y - LF.A.Y, 0.0);
                    const double U = (D ^ LF.AC).Z * LF.Inv;
                    const double V = (LF.AB ^ D).Z * LF.Inv;
                    if (U < LargeFaceBaryMinEps || V < LargeFaceBaryMinEps || U + V > LargeFaceBaryMaxEps) continue;
                    const double PlaneZ = LF.A.Z + U * LF.AB.Z + V * LF.AC.Z;
                    if (PlaneZ >= MinRoadZCm - LargeFaceZMarginCm)
                    {
                        bCellSafe = false;
                        break;
                    }
                }
                if (!bCellSafe) break;
            }
        }

        if (bCellSafe && AsphaltFaces.Num() > 0 && AsphaltFaces.Num() <= 48)
        {
            OutCell.FaceIndices = MoveTemp(AsphaltFaces);
            OutCell.bFastSafe = true;
            return true;
        }
        return false;
    }

    // Road-corridor cell spatial indexing + ParallelFor (100% bit-identical to linear scan).
    // Stamps route segments into overlapping 5 m Field.Cells buckets in O(N_route) (<1 ms),
    // eliminating the O(N_cells * N_route) full-terrain linear scan (Spa 307,856 -> ~6,000 cells),
    // then evaluates only road-corridor cells concurrently across worker threads.
    void BuildAsphaltFastPath()
    {
        AsphaltCells.Reset();
        MultiDeckCells.Reset();
        FastSafeCellCount = 0;
        AsphaltCellFaceRefs = 0;
        if (Field.Faces.IsEmpty() || Field.Cells.IsEmpty() || Route.Points.Num() < 3)
        {
            return;
        }

        const int32 RouteCount = Route.Points.Num() - 1;
        const bool bCanDetectMultiDeck = Route.HasNonZeroElevation() && Route.ElevationsCm.Num() > RouteCount;
        struct FCorridorCandidate
        {
            FIntPoint Key;
            const TArray<int32>* FaceList = nullptr;
            double BestDistSq = TNumericLimits<double>::Max();
            int32 BestEdge = 0;
            double BestT = 0.0;
            int32 DeckEdge = INDEX_NONE;
            bool bMultiDeck = false;
        };

        TMap<FIntPoint, int32> CandidateIndexByKey;
        TArray<FCorridorCandidate> Candidates;
        Candidates.Reserve(FMath::Min(Field.Cells.Num(), RouteCount * 4));
        CandidateIndexByKey.Reserve(FMath::Min(Field.Cells.Num(), RouteCount * 4));

        // Stamp every route segment into every existing 5 m Field.Cell whose center can
        // possibly satisfy Distance <= Survey->Width(Edge) + 400.0 cm.
        using namespace TourContactSimInternal::Constants;
        for (int32 I = 0; I < RouteCount; ++I)
        {
            const FVector2D& P0 = Route.Points[I];
            const FVector2D& P1 = Route.Points[I + 1];
            const FVector2D SegD = P1 - P0;
            const double SegLenSq = SegD.SizeSquared();
            if (SegLenSq <= CorridorSegLenSqEps) continue;
            const double InvSegLenSq = 1.0 / SegLenSq;

            const double SegWidth = FMath::Max(Survey->Width(I), Survey->Width((I + 1) % RouteCount));
            const double Margin = SegWidth + CorridorStampPadCm;
            const double MinX = FMath::Min(P0.X, P1.X) - Margin;
            const double MaxX = FMath::Max(P0.X, P1.X) + Margin;
            const double MinY = FMath::Min(P0.Y, P1.Y) - Margin;
            const double MaxY = FMath::Max(P0.Y, P1.Y) + Margin;

            const int32 CxLo = FMath::FloorToInt32((MinX - CellHalfSizeCm) / CellSizeCm);
            const int32 CxHi = FMath::FloorToInt32((MaxX - CellHalfSizeCm) / CellSizeCm) + 1;
            const int32 CyLo = FMath::FloorToInt32((MinY - CellHalfSizeCm) / CellSizeCm);
            const int32 CyHi = FMath::FloorToInt32((MaxY - CellHalfSizeCm) / CellSizeCm) + 1;

            for (int32 Cy = CyLo; Cy <= CyHi; ++Cy)
            {
                const double CellCenterY = double(Cy) * CellSizeCm + CellHalfSizeCm;
                for (int32 Cx = CxLo; Cx <= CxHi; ++Cx)
                {
                    const FIntPoint Key(Cx, Cy);
                    const TArray<int32>* FaceList = Field.Cells.Find(Key);
                    if (!FaceList || FaceList->IsEmpty()) continue;

                    const FVector2D CellCenter(double(Cx) * CellSizeCm + CellHalfSizeCm, CellCenterY);
                    const double T = FMath::Clamp(((CellCenter - P0) | SegD) * InvSegLenSq, 0.0, 1.0);
                    const FVector2D Closest = P0 + SegD * T;
                    const double DistSq = (CellCenter - Closest).SizeSquared();
                    const bool bWithinDeckCorridor = (DistSq <= Margin * Margin);

                    if (int32* FoundIdx = CandidateIndexByKey.Find(Key))
                    {
                        FCorridorCandidate& Cand = Candidates[*FoundIdx];
                        if (bCanDetectMultiDeck && bWithinDeckCorridor)
                        {
                            if (Cand.DeckEdge == INDEX_NONE)
                            {
                                Cand.DeckEdge = I;
                            }
                            else if (!Cand.bMultiDeck)
                            {
                                const int32 RawGap = FMath::Abs(I - Cand.DeckEdge);
                                const int32 RingGap = FMath::Min(RawGap, RouteCount - RawGap);
                                if (RingGap > TourContactSim::MultiDeckMinRingGapEdges)
                                {
                                    const double ElevA = Route.ElevationsCm[Cand.DeckEdge];
                                    const double ElevB = Route.ElevationsCm[I];
                                    if (FMath::Abs(ElevA - ElevB) > TourContactSim::MultiDeckMinDeltaZCm)
                                    {
                                        Cand.bMultiDeck = true;
                                    }
                                }
                            }
                        }
                        if (DistSq < Cand.BestDistSq)
                        {
                            Cand.BestDistSq = DistSq;
                            Cand.BestEdge = I;
                            Cand.BestT = T;
                        }
                    }
                    else
                    {
                        const int32 NewIdx = Candidates.Num();
                        CandidateIndexByKey.Add(Key, NewIdx);
                        FCorridorCandidate& Cand = Candidates.AddDefaulted_GetRef();
                        Cand.Key = Key;
                        Cand.FaceList = FaceList;
                        Cand.BestDistSq = DistSq;
                        Cand.BestEdge = I;
                        Cand.BestT = T;
                        if (bCanDetectMultiDeck && bWithinDeckCorridor)
                        {
                            Cand.DeckEdge = I;
                        }
                    }
                }
            }
        }

        // Record any multi-deck crossover cells with a 1-cell border dilation so footprints
        // straddling the crossover boundary route cleanly to lock-free Z-windowed queries.
        for (const FCorridorCandidate& Cand : Candidates)
        {
            if (!Cand.bMultiDeck) continue;
            for (int32 Dy = -1; Dy <= 1; ++Dy)
            {
                for (int32 Dx = -1; Dx <= 1; ++Dx)
                {
                    MultiDeckCells.Add(FIntPoint(Cand.Key.X + Dx, Cand.Key.Y + Dy));
                }
            }
        }

        // Filter candidates strictly by CellCenterBeyond <= 400.0 and exclude MultiDeckCells
        // from single-layer FastPath so they always use Z-windowed FTriangleField queries.
        struct FWorkItem
        {
            FIntPoint Key;
            const TArray<int32>* FaceList = nullptr;
            TourDrive::FProjection CellPatch;
        };
        TArray<FWorkItem> WorkItems;
        WorkItems.Reserve(Candidates.Num());
        for (const FCorridorCandidate& Cand : Candidates)
        {
            if (!MultiDeckCells.IsEmpty() && MultiDeckCells.Contains(Cand.Key)) continue;
            const double Dist = FMath::Sqrt(Cand.BestDistSq);
            if (Dist - Survey->Width(Cand.BestEdge) > CorridorMaxBeyondCm) continue;
            FWorkItem& W = WorkItems.AddDefaulted_GetRef();
            W.Key = Cand.Key;
            W.FaceList = Cand.FaceList;
            const FVector2D& P0 = Route.Points[Cand.BestEdge];
            const FVector2D& P1 = Route.Points[Cand.BestEdge + 1];
            W.CellPatch.Point = P0 + (P1 - P0) * Cand.BestT;
            W.CellPatch.Along = FMath::Lerp(Route.Stations[Cand.BestEdge], Route.Stations[Cand.BestEdge + 1], Cand.BestT);
            if (W.CellPatch.Along >= Route.Length) W.CellPatch.Along = 0.0;
            W.CellPatch.Edge = Cand.BestEdge;
            W.CellPatch.Tangent = (P1 - P0).GetSafeNormal();
            W.CellPatch.Distance = Dist;
        }

        struct FWorkResult
        {
            FAsphaltCell Cell;
            bool bValid = false;
        };
        TArray<FWorkResult> Results;
        Results.SetNum(WorkItems.Num());

        ParallelFor(WorkItems.Num(), [&](int32 Idx)
        {
            const FWorkItem& W = WorkItems[Idx];
            Results[Idx].bValid = EvaluateAsphaltCell(W.Key, *W.FaceList, W.CellPatch, Results[Idx].Cell);
        });

        AsphaltCells.Reserve(WorkItems.Num());
        for (int32 Idx = 0; Idx < WorkItems.Num(); ++Idx)
        {
            if (Results[Idx].bValid)
            {
                AsphaltCellFaceRefs += Results[Idx].Cell.FaceIndices.Num();
                ++FastSafeCellCount;
                AsphaltCells.Add(WorkItems[Idx].Key, MoveTemp(Results[Idx].Cell));
            }
        }
    }

    // Original sequential reference linear scan (kept exclusively for bit-identical parity tests).
    void BuildAsphaltFastPathReferenceLinear()
    {
        AsphaltCells.Reset();
        MultiDeckCells.Reset();
        FastSafeCellCount = 0;
        AsphaltCellFaceRefs = 0;
        if (Field.Faces.IsEmpty() || Field.Cells.IsEmpty() || Route.Points.Num() < 3)
        {
            return;
        }

        using namespace TourContactSimInternal::Constants;
        for (const auto& Pair : Field.Cells)
        {
            const FIntPoint CellKey = Pair.Key;
            const TArray<int32>& FaceList = Pair.Value;
            if (FaceList.IsEmpty()) continue;

            const FVector2D CellCenter(double(CellKey.X) * CellSizeCm + CellHalfSizeCm,
                double(CellKey.Y) * CellSizeCm + CellHalfSizeCm);
            const TourDrive::FProjection CellPatch = Route.Project(CellCenter);
            const double CellCenterBeyond = CellPatch.Distance - Survey->Width(CellPatch.Edge);
            if (CellCenterBeyond > CorridorMaxBeyondCm) continue;

            FAsphaltCell Cell;
            if (EvaluateAsphaltCell(CellKey, FaceList, CellPatch, Cell))
            {
                AsphaltCellFaceRefs += Cell.FaceIndices.Num();
                ++FastSafeCellCount;
                AsphaltCells.Add(CellKey, MoveTemp(Cell));
            }
        }
    }

    double Sample(FVector P, int32 Edge, double& Beyond) const
    {
        using namespace TourContactSimInternal::Constants;
        P *= MToCm;
        const auto Patch = Route.Project3D(P, Edge);
        Beyond = Patch.Distance - Survey->Width(Patch.Edge);
        bool bField = false;
        const double FallbackM = Survey->FallbackHeightM(P.X, P.Y, bField);
        const bool bMultiDeck = !MultiDeckCells.IsEmpty()
            && MultiDeckCells.Contains(TourContactGeometry::FTriangleField::Key(P));
        const double MaxSurfaceZCm = bMultiDeck
            ? (P.Z + TourContactSim::MultiDeckCeilingMarginCm)
            : TourContactGeometry::Constants::UnboundedSurfaceZCm;
        bool bHit = false;
        return Field.SamplePointM(P * CmToM, FallbackM, bHit, false, MaxSurfaceZCm);
    }

    // Active-overhaul surface classification matching physical 3D concrete kerb envelope
    // and lock-free GroundSurfaceGrid (Silverstone & Spa):
    // 0 dry asphalt, 2 kerb, 3 grass, 4 gravel, 5 paved runoff (TourTire::ESurface indices).
    int32 Classify(FVector Point, int32 Edge, double Beyond) const
    {
        using namespace TourContactSimInternal::Constants;
        if (Beyond <= ActiveGateEps) return int32(TourTire::ESurface::DryAsphalt);
        const FVector Pcm = Point * MToCm;
        const FVector2D Cm(Pcm.X, Pcm.Y);
        const auto Patch = Route.Project3D(Pcm, Edge);
        const double Across = FVector2D::CrossProduct(Patch.Tangent, Cm - Patch.Point);
        const double Width = Survey->Width(Patch.Edge);
        return TourContactSim::ClassifyTrackSurface(*Survey, SurfaceGrid.Get(), Cm.X, Cm.Y, Patch.Along, Across, Width, Beyond);
    }

    // Fast local classification using a cached route projection at the wheel
    // center (avoids one Route::Project per footprint sample).
    int32 ClassifyLocal(const FVector& PointM, const TourDrive::FProjection& Patch, int32 /*Edge*/, double& OutBeyond,
        bool bIncludePaintedLine = false) const
    {
        using namespace TourContactSimInternal::Constants;
        const double Cx = PointM.X * MToCm, Cy = PointM.Y * MToCm;
        const double Dx = Cx - Patch.Point.X, Dy = Cy - Patch.Point.Y;
        const double Along = Patch.Along + Dx * Patch.Tangent.X + Dy * Patch.Tangent.Y;
        const double Across = FVector2D::CrossProduct(Patch.Tangent, FVector2D(Dx, Dy));
        const double Width = Survey->Width(Patch.Edge);
        OutBeyond = FMath::Abs(Across) - Width;
        return TourContactSim::ClassifyTrackSurfaceWithPaint(*Survey, SurfaceGrid.Get(),
            Cx, Cy, Along, Across, Width, OutBeyond, bIncludePaintedLine);
    }

    double LocalBeyondCm(const FVector& PointM, const TourDrive::FProjection& Patch, double EdgeHalfWidthCm) const
    {
        using namespace TourContactSimInternal::Constants;
        const double Dx = PointM.X * MToCm - Patch.Point.X;
        const double Dy = PointM.Y * MToCm - Patch.Point.Y;
        const double Across = FVector2D::CrossProduct(Patch.Tangent, FVector2D(Dx, Dy));
        return FMath::Abs(Across) - EdgeHalfWidthCm;
    }

    bool TryQueryFootprintFastAsphalt(
        const FVector& CenterM, const FVector& Ccm, const FVector& LongAxis, const FVector& LatAxis,
        double HalfLengthM, double HalfWidthM, const TourDrive::FProjection& CenterPatch, double EdgeHalfWidthCm,
        TourContactGeometry::FFootprint& Out) const
    {
        if (!(HalfLengthM > 0.) || !(HalfWidthM > 0.) || AsphaltCells.IsEmpty())
        {
            return false;
        }
        const FIntPoint CenterKey = TourContactGeometry::FTriangleField::Key(Ccm);
        const FAsphaltCell* CenterCell = AsphaltCells.Find(CenterKey);
        if (!CenterCell || !CenterCell->bFastSafe)
        {
            return false;
        }

        const FVector L3 = FVector(LongAxis.X, LongAxis.Y, 0.).GetSafeNormal2D();
        const FVector2D L(L3.X, L3.Y);
        FVector2D R(LatAxis.X, LatAxis.Y);
        R -= L * (R | L);
        R = R.GetSafeNormal();
        if (R.IsNearlyZero()) R = FVector2D(-L.Y, L.X);

        using namespace TourContactSimInternal::Constants;
        const double HL = HalfLengthM * MToCm, HW = HalfWidthM * MToCm;
        const double ExtX = FMath::Abs(L.X) * HL + FMath::Abs(R.X) * HW;
        const double ExtY = FMath::Abs(L.Y) * HL + FMath::Abs(R.Y) * HW;

        // Fast Path A: Single-triangle full containment (~75% of all on-track queries).
        // Zero hash-set dedup, zero polygon clipping, zero upper-envelope rescan, zero kerb classify.
        int32 TrisTested = 0;
        for (int32 FaceIdx : CenterCell->FaceIndices)
        {
            const TourContactGeometry::FTriangleField::FTriangle& F = Field.Faces[FaceIdx];
            ++TrisTested;
            if (F.MaxXY.X < Ccm.X + ExtX || F.MinXY.X > Ccm.X - ExtX ||
                F.MaxXY.Y < Ccm.Y + ExtY || F.MinXY.Y > Ccm.Y - ExtY)
            {
                continue;
            }
            const FVector D = Ccm - F.A;
            const double Uc = (D ^ F.AC).Z * F.Inv;
            const double Vc = (F.AB ^ D).Z * F.Inv;
            const double dUL = (L.X * F.AC.Y - L.Y * F.AC.X) * HL * F.Inv;
            const double dVL = (F.AB.X * L.Y - F.AB.Y * L.X) * HL * F.Inv;
            const double dUR = (R.X * F.AC.Y - R.Y * F.AC.X) * HW * F.Inv;
            const double dVR = (F.AB.X * R.Y - F.AB.Y * R.X) * HW * F.Inv;
            const double MaxDeltaU = FMath::Abs(dUL) + FMath::Abs(dUR);
            const double MaxDeltaV = FMath::Abs(dVL) + FMath::Abs(dVR);
            const double MaxDeltaUV = FMath::Abs(dUL + dVL) + FMath::Abs(dUR + dVR);
            if (Uc - MaxDeltaU >= FullContainmentBaryEps && Vc - MaxDeltaV >= FullContainmentBaryEps &&
                (Uc + Vc) + MaxDeltaUV <= 1.0 - FullContainmentBaryEps)
            {
                const double CenterHeightM = (F.A.Z + Uc * F.AB.Z + Vc * F.AC.Z) * CmToM;
                Out.CenterHeightM = CenterHeightM;
                Out.CenterSurfaceKind = 0;
                Out.bOverlapHit = true;
                Out.bFieldCoverage = Survey->GroundFallbackBoundsCm.bIsValid
                    ? Survey->GroundFallbackBoundsCm.IsInside(FVector2D(Ccm.X, Ccm.Y))
                    : false;
                Out.TrianglesTested = TrisTested;

                TourContactGeometry::FFootprintSample& S = Out.Samples[0];
                S.AlongM = 0.;
                S.LateralM = 0.;
                S.HeightM = CenterHeightM;
                S.Ground = FVector(CenterM.X, CenterM.Y, CenterHeightM);
                S.Weight = 1.0;
                S.Normal = F.Normal;
                S.SurfaceKind = 0;
                S.Beyond = LocalBeyondCm(CenterM, CenterPatch, EdgeHalfWidthCm);
                Out.Count = 1;
                Out.MinHeightM = CenterHeightM;
                Out.MaxHeightM = CenterHeightM;
                return true;
            }
        }

        // Fast Path B: Footprint straddles a seam between 2-3 smooth asphalt triangles.
        // Uses only verified single-layer AsphaltCells (no kerb/verge/terrain faces, no SamplePointM rescan).
        const FIntPoint Lo = TourContactGeometry::FTriangleField::Key(FVector(Ccm.X - ExtX, Ccm.Y - ExtY, 0.));
        const FIntPoint Hi = TourContactGeometry::FTriangleField::Key(FVector(Ccm.X + ExtX, Ccm.Y + ExtY, 0.));

        const int32* CandPtr = nullptr;
        int32 NumCands = 0;
        int32 LocalCands[64];

        if (Lo == Hi)
        {
            CandPtr = CenterCell->FaceIndices.GetData();
            NumCands = CenterCell->FaceIndices.Num();
        }
        else
        {
            for (int32 CX = Lo.X; CX <= Hi.X; ++CX)
            {
                for (int32 CY = Lo.Y; CY <= Hi.Y; ++CY)
                {
                    const FAsphaltCell* Cell = (CX == CenterKey.X && CY == CenterKey.Y)
                        ? CenterCell
                        : AsphaltCells.Find({CX, CY});
                    if (!Cell || !Cell->bFastSafe)
                    {
                        return false;
                    }
                    for (int32 FaceIdx : Cell->FaceIndices)
                    {
                        bool bDup = false;
                        for (int32 J = 0; J < NumCands; ++J)
                        {
                            if (LocalCands[J] == FaceIdx) { bDup = true; break; }
                        }
                        if (bDup) continue;
                        if (NumCands >= UE_ARRAY_COUNT(LocalCands))
                        {
                            return false;
                        }
                        LocalCands[NumCands++] = FaceIdx;
                    }
                }
            }
            CandPtr = LocalCands;
        }

        const double RectArea = TourContactGeometry::Constants::RectAreaMultiplier * HL * HW;
        double Covered = 0.;
        double CenterBestCm = -TourContactGeometry::Constants::UnboundedSurfaceZCm;
        bool bCenterHit = false;
        double MinH = TourContactGeometry::Constants::HeightBoundsInitM;
        double MaxH = -TourContactGeometry::Constants::HeightBoundsInitM;
        int32 SeamTrisTested = 0;
        Out.Count = 0;

        for (int32 K = 0; K < NumCands; ++K)
        {
            const TourContactGeometry::FTriangleField::FTriangle& F = Field.Faces[CandPtr[K]];
            ++SeamTrisTested;
            if (F.MaxXY.X < Ccm.X - ExtX || F.MinXY.X > Ccm.X + ExtX ||
                F.MaxXY.Y < Ccm.Y - ExtY || F.MinXY.Y > Ccm.Y + ExtY)
            {
                continue;
            }

            // Evaluate exact center height on any candidate containing Ccm.
            if (Ccm.X >= F.MinXY.X - TourContactGeometry::Constants::PointAabbPadCm &&
                Ccm.X <= F.MaxXY.X + TourContactGeometry::Constants::PointAabbPadCm &&
                Ccm.Y >= F.MinXY.Y - TourContactGeometry::Constants::PointAabbPadCm &&
                Ccm.Y <= F.MaxXY.Y + TourContactGeometry::Constants::PointAabbPadCm)
            {
                const FVector Dc = Ccm - F.A;
                const double Uc = (Dc ^ F.AC).Z * F.Inv;
                if (Uc >= TourContactGeometry::Constants::BarycentricMinEps &&
                    Uc <= TourContactGeometry::Constants::BarycentricMaxEps)
                {
                    const double Vc = (F.AB ^ Dc).Z * F.Inv;
                    if (Vc >= TourContactGeometry::Constants::BarycentricMinEps &&
                        Uc + Vc <= TourContactGeometry::Constants::BarycentricMaxEps)
                    {
                        CenterBestCm = FMath::Max(CenterBestCm, F.A.Z + Uc * F.AB.Z + Vc * F.AC.Z);
                        bCenterHit = true;
                    }
                }
            }

            TourContactSimInternal::FAsphaltLocalVertex Poly[12], Temp[12];
            int32 Count = 3;
            auto AddVert = [&](const FVector& V, int32 Slot)
            {
                const double DX = V.X - Ccm.X, DY = V.Y - Ccm.Y;
                Poly[Slot] = {DX * L.X + DY * L.Y, DX * R.X + DY * R.Y, V.Z};
            };
            AddVert(F.A, 0);
            AddVert(F.A + F.AB, 1);
            AddVert(F.A + F.AC, 2);
            int32 NextCount = 0;
            TourContactSimInternal::ClipAsphaltPoly(Poly, Count, Temp, NextCount, 0, -HL, true);
            Count = NextCount;
            if (Count < 3) continue;
            TourContactSimInternal::ClipAsphaltPoly(Temp, Count, Poly, NextCount, 0, HL, false);
            Count = NextCount;
            if (Count < 3) continue;
            TourContactSimInternal::ClipAsphaltPoly(Poly, Count, Temp, NextCount, 1, -HW, true);
            Count = NextCount;
            if (Count < 3) continue;
            TourContactSimInternal::ClipAsphaltPoly(Temp, Count, Poly, NextCount, 1, HW, false);
            Count = NextCount;
            if (Count < 3) continue;

            double Area2 = 0.;
            for (int32 I = 0; I < Count; ++I)
            {
                const auto& A = Poly[I];
                const auto& B = Poly[(I + 1) % Count];
                Area2 += A.U * B.V - B.U * A.V;
            }
            const double Area = FMath::Abs(Area2) * .5;
            if (Area < TourContactGeometry::Constants::MinClipAreaCm2) continue;
            const double Frac = FMath::Clamp(Area / RectArea, 0., 1.);
            if (Frac <= 0.) continue;

            double Cx = 0., Cy = 0.;
            const double Denom = TourContactGeometry::Constants::ShoelaceCentroidDivisor * Area2;
            if (FMath::Abs(Denom) > TourContactGeometry::Constants::ShoelaceDenomEps)
            {
                for (int32 I = 0; I < Count; ++I)
                {
                    const auto& A = Poly[I];
                    const auto& B = Poly[(I + 1) % Count];
                    const double Cross = A.U * B.V - B.U * A.V;
                    Cx += (A.U + B.U) * Cross;
                    Cy += (A.V + B.V) * Cross;
                }
                Cx /= Denom;
                Cy /= Denom;
            }
            else
            {
                for (int32 I = 0; I < Count; ++I) { Cx += Poly[I].U; Cy += Poly[I].V; }
                Cx /= Count;
                Cy /= Count;
            }

            const FVector WorldXY(Ccm.X + L.X * Cx + R.X * Cy, Ccm.Y + L.Y * Cx + R.Y * Cy, 0.);
            const FVector DC = WorldXY - F.A;
            const double BaryU = (DC ^ F.AC).Z * F.Inv;
            const double BaryV = (F.AB ^ DC).Z * F.Inv;
            const double Cz = F.A.Z + BaryU * F.AB.Z + BaryV * F.AC.Z;
            const double HeightM = Cz * CmToM;
            if (HeightM < TourContactGeometry::Constants::InvalidSampleHeightM) continue;

            TourContactGeometry::FFootprintSample S;
            S.AlongM = Cx * CmToM;
            S.LateralM = Cy * CmToM;
            S.HeightM = HeightM;
            S.Ground = FVector(CenterM.X + L.X * S.AlongM + R.X * S.LateralM,
                CenterM.Y + L.Y * S.AlongM + R.Y * S.LateralM, HeightM);
            S.Weight = Frac;
            S.Normal = F.Normal;
            S.SurfaceKind = 0;
            S.Beyond = LocalBeyondCm(S.Ground, CenterPatch, EdgeHalfWidthCm);

            if (Out.Count < TourContactGeometry::MaxFootprintSamples)
            {
                Out.Samples[Out.Count++] = S;
            }
            else
            {
                Out.AddSample(S);
            }
            MinH = FMath::Min(MinH, S.HeightM);
            MaxH = FMath::Max(MaxH, S.HeightM);
            Covered += Frac;
        }

        if (!bCenterHit || Out.Count <= 0 || Covered < 1.0 - FastPathFullCoverageTol)
        {
            Out.Count = 0;
            return false;
        }

        Out.CenterHeightM = CenterBestCm * CmToM;
        Out.CenterSurfaceKind = 0;
        Out.bOverlapHit = true;
        Out.bFieldCoverage = Survey->GroundFallbackBoundsCm.bIsValid
            ? Survey->GroundFallbackBoundsCm.IsInside(FVector2D(Ccm.X, Ccm.Y))
            : false;
        Out.TrianglesTested = SeamTrisTested;
        Out.MinHeightM = MinH;
        Out.MaxHeightM = MaxH;
        return true;
    }

    void QueryFootprintEx(const FVector& CenterM, const FVector& LongAxis, const FVector& LatAxis,
        double HalfLengthM, double HalfWidthM, int32 Edge, bool bAllowFastPath,
        TourContactGeometry::FFootprint& Out, bool* bOutUsedFastPath = nullptr,
        const TourWetness::FTourWetnessSnapshot* WetnessSnapshot = nullptr,
        TourBrakeSurface::FSubstepWetContact* OutWet = nullptr) const
    {
        using namespace TourContactSimInternal::Constants;
        if (bOutUsedFastPath) *bOutUsedFastPath = false;
        Out = TourContactGeometry::FFootprint();
        Out.Center = CenterM; Out.LongAxis = LongAxis; Out.LatAxis = LatAxis;
        Out.HalfLengthM = HalfLengthM; Out.HalfWidthM = HalfWidthM;
        const FVector Ccm = CenterM * MToCm;
        const auto CenterPatch = Route.Project3D(Ccm, Edge);
        const double EdgeHalfWidthCm = Survey->Width(CenterPatch.Edge);
        Out.CenterBeyond = CenterPatch.Distance - EdgeHalfWidthCm;
        const bool bMultiDeck = !MultiDeckCells.IsEmpty()
            && MultiDeckCells.Contains(TourContactGeometry::FTriangleField::Key(Ccm));

        // Wave 1B: Lock-free O(1) per-wheel SampleFast (~8 ns, zero extra Project3D) in BOTH fast and slow paths.
        const bool bWetSnapActive = (WetnessSnapshot != nullptr && WetnessSnapshot->IsWetActive());
        double CenterAcrossCm = 0.0;
        if (bWetSnapActive && OutWet != nullptr)
        {
            CenterAcrossCm = FVector2D::CrossProduct(
                CenterPatch.Tangent, FVector2D(Ccm.X, Ccm.Y) - CenterPatch.Point);
            const TourWetness::FTourWetnessSnapshot::FSample WS =
                WetnessSnapshot->SampleFast(CenterPatch.Along, CenterAcrossCm, EdgeHalfWidthCm);
            OutWet->SurfaceWetness   = static_cast<double>(WS.SurfaceWetness);
            OutWet->WaterDepthMm     = static_cast<double>(WS.WaterDepthMm);
            OutWet->DryLineClearance = static_cast<double>(WS.DryLineClearance);
            OutWet->RubberDensity    = static_cast<double>(WS.RubberDensity);
            OutWet->PaintFraction    = 0.0;
            OutWet->bValid           = true;
        }
        else if (OutWet != nullptr)
        {
            *OutWet = TourBrakeSurface::FSubstepWetContact{};
        }

        if (bAllowFastPath && !bMultiDeck && Out.CenterBeyond < TourContactSim::FlatAsphaltFastPathMarginCm)
        {
            const double PatchRadiusCm = FMath::Sqrt(HalfLengthM * HalfLengthM + HalfWidthM * HalfWidthM) * MToCm;
            if (Out.CenterBeyond + PatchRadiusCm < TourContactSim::FlatAsphaltMaxCornerBeyondCm)
            {
                if (TryQueryFootprintFastAsphalt(CenterM, Ccm, LongAxis, LatAxis,
                        HalfLengthM, HalfWidthM, CenterPatch, EdgeHalfWidthCm, Out))
                {
                    if (bWetSnapActive && OutWet != nullptr)
                    {
                        // Strictly clear of [-16, 0] cm edge lines; check only StartingGrid stripes in O(1).
                        const double GridPaint = TourContactSim::ComputePaintedLineFraction(
                            *Survey, CenterPatch.Along, CenterAcrossCm, EdgeHalfWidthCm, Out.CenterBeyond);
                        OutWet->PaintFraction = GridPaint;
                        if (GridPaint > 0.5)
                        {
                            Out.CenterSurfaceKind = int32(TourTire::ESurface::PaintedLine);
                            for (int32 K = 0; K < Out.Count; ++K)
                            {
                                Out.Samples[K].SurfaceKind = int32(TourTire::ESurface::PaintedLine);
                            }
                        }
                    }
                    if (bOutUsedFastPath) *bOutUsedFastPath = true;
                    return;
                }
            }
        }

        bool bField = false;
        const double DefaultM = Survey->FallbackHeightM(Ccm.X, Ccm.Y, bField);
        const double MaxSurfaceZCm = bMultiDeck
            ? (Ccm.Z + TourContactSim::MultiDeckCeilingMarginCm)
            : TourContactGeometry::Constants::UnboundedSurfaceZCm;
        bool bHit = false;
        Out.CenterHeightM = Field.SamplePointM(CenterM, DefaultM, bHit, true, MaxSurfaceZCm);
        double CenterBeyondSample = 0.;
        Out.CenterSurfaceKind = ClassifyLocal(CenterM, CenterPatch, CenterPatch.Edge, CenterBeyondSample, bWetSnapActive);
        TourContactGeometry::FTriangleField::FRectResult RR;
        Field.QueryRectangle(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, DefaultM, bField, RR, MaxSurfaceZCm);
        Out.bOverlapHit = RR.bSweptHit;
        Out.bFieldCoverage = bField;
        Out.TrianglesTested = RR.TrianglesTested;
        double MinH = TourContactGeometry::Constants::HeightBoundsInitM;
        double MaxH = -TourContactGeometry::Constants::HeightBoundsInitM;
        double PaintW = 0.0, TotalSampleW = 0.0;
        for (int32 K = 0; K < RR.Count && Out.Count < TourContactGeometry::MaxFootprintSamples; ++K)
        {
            TourContactGeometry::FFootprintSample S = RR.Samples[K];
            double Beyond = 0.;
            S.SurfaceKind = ClassifyLocal(S.Ground, CenterPatch, CenterPatch.Edge, Beyond, bWetSnapActive);
            S.Beyond = Beyond;
            if (bWetSnapActive && S.Weight > 0.0)
            {
                TotalSampleW += S.Weight;
                if (S.SurfaceKind == int32(TourTire::ESurface::PaintedLine))
                {
                    PaintW += S.Weight;
                }
            }
            Out.Samples[Out.Count++] = S;
            MinH = FMath::Min(MinH, S.HeightM);
            MaxH = FMath::Max(MaxH, S.HeightM);
        }
        if (bWetSnapActive && OutWet != nullptr)
        {
            OutWet->PaintFraction = (TotalSampleW > PaintWeightSumEps)
                ? FMath::Clamp(PaintW / TotalSampleW, 0.0, 1.0)
                : TourContactSim::ComputePaintedLineFraction(
                    *Survey, CenterPatch.Along, CenterAcrossCm, EdgeHalfWidthCm, Out.CenterBeyond);
        }
        Out.MinHeightM = Out.Count > 0 ? MinH : RR.MinHeightM;
        Out.MaxHeightM = Out.Count > 0 ? MaxH : RR.MaxHeightM;
    }

    void QueryFootprint(const FVector& CenterM, const FVector& LongAxis, const FVector& LatAxis,
        double HalfLengthM, double HalfWidthM, int32 Edge, TourContactGeometry::FFootprint& Out) const
    {
        QueryFootprintEx(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, Edge,
            TourContactSimInternal::GFlatAsphaltFastPathEnabled.Load(), Out, nullptr);
    }
};

namespace TourContact
{
struct FRegisteredBarrierProxy
{
    Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;
    TourCollisionModel::ECollisionSurface Surface = TourCollisionModel::ECollisionSurface::Unknown;
    bool bKnockable = false;
};

struct FCarInput
{
    uint64 CarId = 0;
    Chaos::FSingleParticlePhysicsProxy* Proxy = nullptr;
    Chaos::FSingleParticlePhysicsProxy* ColliderProxy = nullptr;
    TSharedPtr<const FTourTiles> Tiles;
    uint64 Serial = 0;
    int32 Edge = 0;
    FControls Controls;
    TourUltra::FBattery Battery;
    TourUltra::FVehicleState Vehicle;
    TourPhysics::FStepPolicy Policy;
    uint64 Epoch = 0;
    double Gravity = 0.;
    double CgOffsetCm = TourCollisionModel::DefaultPhysicalCgOffsetCm;
    TSharedPtr<FTourFfbChannel> FfbChannel;
    float FfbGain = TourFfbConstants::DefaultFfbGain;
    float FfbDamping = TourFfbConstants::DefaultFfbDamping;
    float FfbRoadDetailGain = TourFfbConstants::DefaultFfbRoadDetailGain;
    bool bFfbActive = false;
    bool bFfbInvert = false;
    void Reset()
    {
        CarId = 0;
        Proxy = nullptr;
        ColliderProxy = nullptr;
        Tiles.Reset();
        FfbChannel.Reset();
        bFfbActive = false;
        CgOffsetCm = TourCollisionModel::DefaultPhysicalCgOffsetCm;
    }
};

struct FBatchInput : Chaos::FSimCallbackInput
{
    TArray<FCarInput> Cars; // Sorted deterministically by ascending CarId
    TArray<FRegisteredBarrierProxy> Barriers;
    bool bBarriersSynced = false;
    void Reset()
    {
        for (FCarInput& C : Cars) C.Reset();
        Cars.Reset();     // Keeps heap capacity across frames (zero steady-state allocs)
        Barriers.Reset(); // Keeps heap capacity across frames
        bBarriersSynced = false;
    }
};

struct FCarFeedback
{
    uint64 CarId = 0;
    FResult Result;
    TourUltra::FBattery Battery;
    TourUltra::FVehicleState Vehicle;
    FTourCollisionEvent CollisionEvent;
    FPoint Samples[MaxSubsteps][4];
    double Loads[4] = {};
    double Seconds = 0.;
    double SubstepH = 0.;
    int32 Substeps = 0;
    bool bClamped = false;
    uint64 Epoch = 0;
    double Us = 0.;
    double BatchWallUs = 0.;
    int32 BatchCars = 0;
#if WITH_DEV_AUTOMATION_TESTS
    double Normal[MaxSubsteps * 4] = {};
    bool Invalid = false;
#endif
    void Reset()
    {
        CarId = 0;
        Result = {};
        CollisionEvent.Reset();
        for (double& Load : Loads) Load = 0.;
        Seconds = 0.;
        SubstepH = 0.;
        Substeps = 0;
        bClamped = false;
        Epoch = 0;
        Us = 0.;
        BatchWallUs = 0.;
        BatchCars = 0;
#if WITH_DEV_AUTOMATION_TESTS
        Invalid = false;
#endif
    }
};

struct FBatchFeedback : Chaos::FSimCallbackOutput
{
    TArray<FCarFeedback> Cars;
    double BatchWallUs = 0.;
    int32 NumCars = 0;
    void Reset()
    {
        Cars.Reset(); // Keeps heap capacity across frames (zero steady-state allocs)
        BatchWallUs = 0.;
        NumCars = 0;
    }
};
} // namespace TourContact

// Single world/solver-scoped Chaos TSimCallbackObject batching all active cars
// on the physics thread via ParallelFor (1-car solo fast path skips ParallelFor),
// plus zero-overhead Physics-Thread contact modification & post-solve stability envelope.
class FTourContactBatchCallback final
    : public Chaos::TSimCallbackObject<
        TourContact::FBatchInput,
        TourContact::FBatchFeedback,
        Chaos::ESimCallbackOptions::Presimulate
            | Chaos::ESimCallbackOptions::ContactModification
            | Chaos::ESimCallbackOptions::PostSolve>
{
    struct FCarSimState
    {
        uint64 CarId = 0;
        uint64 Serial = 0;
        uint64 Epoch = 0;
        TourUltra::FBattery Battery;
        TourUltra::FVehicleState Vehicle;
        TourCollisionModel::FTyreCrushState TyreCrush;
        TourCollisionModel::FArmcoYieldState ArmcoYield;
        TourCollisionModel::FPostImpactDampingState PostImpactDamp;
        double FfbCollisionTorqueNm = 0.0; // Wave 2A: signed 400 Hz FFB collision rim shock (N*m, tau=55 ms)
        FTourFfbSnapshot LastFfbSnap{};    // Last published 960 Hz FFB snapshot for immediate post-solve shock update
        bool bHasLastFfbSnap = false;
        uint64 LastSeenStep = 0;
    };

    static_assert(TourCollisionModel::FfbCollisionTorqueMaxNm == TourFfbConstants::CollisionTorqueMaxNm,
        "TourCollisionModel and TourFfbConstants CollisionTorqueMaxNm must stay in sync.");
    static_assert(TourCollisionModel::FfbCollisionDecayTauS == TourFfbConstants::CollisionDecayTauS,
        "TourCollisionModel and TourFfbConstants CollisionDecayTauS must stay in sync.");

    struct FCarJob
    {
        const TourContact::FCarInput* Input = nullptr;
        Chaos::FRigidBodyHandle_Internal* Body = nullptr;
        TourContact::FBody BodySnap;
        TourPhysics::FSubstepPlan Plan;
        int32 StateIdx = INDEX_NONE;
    };

    struct FStepCarHandle
    {
        const Chaos::FGeometryParticleHandle* Handle = nullptr;
        int32 JobIdx = INDEX_NONE;
        double MassKg = TourUltra::FSpec::Mass;
        double CgOffsetCm = TourCollisionModel::DefaultPhysicalCgOffsetCm;
    };

    struct FStepBarrierHandle
    {
        const Chaos::FGeometryParticleHandle* Handle = nullptr;
        TourCollisionModel::ECollisionSurface Surface = TourCollisionModel::ECollisionSurface::Unknown;
    };

    struct FStepCarContact
    {
        bool bHasContact = false;
        bool bTyreCrushAppliedThisStep = false;
        bool bArmcoYieldAppliedThisStep = false;
        FVector PreSolveVelCmS = FVector::ZeroVector;
        FQuat PreSolveRot = FQuat::Identity;
        TourCollisionModel::FStepContactAccumulator Contacts;

        void Reset()
        {
            bHasContact = false;
            bTyreCrushAppliedThisStep = false;
            bArmcoYieldAppliedThisStep = false;
            PreSolveVelCmS = FVector::ZeroVector;
            PreSolveRot = FQuat::Identity;
            Contacts.Reset();
        }
    };

    TArray<FCarSimState> CarStates;         // PT-owned persistent per-car state (keyed by monotonic CarId)
    TArray<FCarJob> WorkJobs;               // Reused per-step scratch buffer (zero steady-state allocs)
    TArray<FStepCarHandle> StepCars;        // PT particle lookup for active cars this step
    TArray<FStepBarrierHandle> StepBarriers;// PT particle lookup for track barriers this step
    TArray<const Chaos::FGeometryParticleHandle*> StepKnockables; // PT skip set for knockable props
    TArray<FStepCarContact> StepContacts;   // Per-JobIdx pre-solve contact capture for OnPostSolve_Internal
    bool bAnyStepContact = false;
    uint64 StepCounter = 0;

    const FStepCarHandle* FindStepCar(const Chaos::FGeometryParticleHandle* Handle) const
    {
        if (!Handle) return nullptr;
        for (const FStepCarHandle& Entry : StepCars)
        {
            if (Entry.Handle == Handle) return &Entry;
        }
        return nullptr;
    }

    bool IsStepKnockable(const Chaos::FGeometryParticleHandle* Handle) const
    {
        if (!Handle) return false;
        for (const Chaos::FGeometryParticleHandle* Knock : StepKnockables)
        {
            if (Knock == Handle) return true;
        }
        return false;
    }

    TourCollisionModel::ECollisionSurface FindStepBarrierSurface(const Chaos::FGeometryParticleHandle* Handle) const
    {
        if (!Handle) return TourCollisionModel::ECollisionSurface::Unknown;
        for (const FStepBarrierHandle& Entry : StepBarriers)
        {
            if (Entry.Handle == Handle) return Entry.Surface;
        }
        return TourCollisionModel::ECollisionSurface::Unknown;
    }

    virtual FName GetFNameForStatId() const override { return TEXT("TourContact"); }

    virtual void OnPreSimulate_Internal() override
    {
        using namespace TourContact;
        WorkJobs.Reset();
        StepCars.Reset();
        StepBarriers.Reset();
        StepKnockables.Reset();
        StepContacts.Reset();
        bAnyStepContact = false;

        const FBatchInput* Cmd = GetConsumerInput_Internal();
        const double Dt = GetDeltaTime_Internal();
        if (!Cmd || Cmd->Cars.IsEmpty() || Dt <= 0.) return;

        const double BatchStart = FPlatformTime::Seconds();
        ++StepCounter;

        // Phase 1 (Sequential PT Snapshot): read Chaos rigid-body handles & immutable FTourTiles
        // pointers and sync per-car state in deterministic CarId order.
        for (const FCarInput& In : Cmd->Cars)
        {
            if (!In.Proxy || !In.Tiles) continue;
            Chaos::FRigidBodyHandle_Internal* Body = In.Proxy->GetPhysicsThreadAPI();
            if (!Body) continue;
            const TourPhysics::FSubstepPlan Plan = TourPhysics::PlanSubsteps(Dt, In.Policy);
            if (Plan.Substeps <= 0) continue;

            int32 StateIdx = INDEX_NONE;
            for (int32 S = 0; S < CarStates.Num(); ++S)
            {
                if (CarStates[S].CarId == In.CarId)
                {
                    StateIdx = S;
                    break;
                }
            }
            if (StateIdx == INDEX_NONE)
            {
                StateIdx = CarStates.AddDefaulted();
                CarStates[StateIdx].CarId = In.CarId;
            }
            FCarSimState& State = CarStates[StateIdx];
            if (State.Epoch != In.Epoch)
            {
                State.Epoch = In.Epoch;
                State.TyreCrush.Reset();
                State.PostImpactDamp.Reset();
                State.FfbCollisionTorqueNm = 0.0;
                State.bHasLastFfbSnap = false;
            }
            if (State.Serial != In.Serial)
            {
                State.Serial = In.Serial;
                State.Battery = In.Battery;
                State.Vehicle = In.Vehicle;
            }
            State.LastSeenStep = StepCounter;

            const int32 JobIdx = WorkJobs.Num();
            FCarJob& Job = WorkJobs.AddDefaulted_GetRef();
            Job.Input = &In;
            Job.Body = Body;
            Job.BodySnap = Read(*Body, In.Gravity, In.Vehicle.Profile.MassKg);
            Job.Plan = Plan;
            Job.StateIdx = StateIdx;

            if (const Chaos::FGeometryParticleHandle* PrimaryHandle = In.Proxy->GetHandle_LowLevel())
            {
                FStepCarHandle& CH = StepCars.AddDefaulted_GetRef();
                CH.Handle = PrimaryHandle;
                CH.JobIdx = JobIdx;
                CH.MassKg = FMath::Max(TourCollisionModel::MinValidMassKg, In.Vehicle.Profile.MassKg);
                CH.CgOffsetCm = In.CgOffsetCm;
            }
            if (In.ColliderProxy && In.ColliderProxy != In.Proxy)
            {
                if (const Chaos::FGeometryParticleHandle* ExtraHandle = In.ColliderProxy->GetHandle_LowLevel())
                {
                    if (!FindStepCar(ExtraHandle))
                    {
                        FStepCarHandle& CH = StepCars.AddDefaulted_GetRef();
                        CH.Handle = ExtraHandle;
                        CH.JobIdx = JobIdx;
                        CH.MassKg = FMath::Max(TourCollisionModel::MinValidMassKg, In.Vehicle.Profile.MassKg);
                        CH.CgOffsetCm = In.CgOffsetCm;
                    }
                }
            }
        }

        const int32 NumJobs = WorkJobs.Num();
        if (NumJobs <= 0) return;

        // Populate PT barrier & knockable particle lookup tables (zero steady-state allocs).
        for (const FRegisteredBarrierProxy& B : Cmd->Barriers)
        {
            if (!B.Proxy) continue;
            const Chaos::FGeometryParticleHandle* Handle = B.Proxy->GetHandle_LowLevel();
            if (!Handle) continue;
            if (B.bKnockable)
            {
                StepKnockables.Add(Handle);
            }
            else if (B.Surface != TourCollisionModel::ECollisionSurface::Unknown)
            {
                FStepBarrierHandle& BH = StepBarriers.AddDefaulted_GetRef();
                BH.Handle = Handle;
                BH.Surface = B.Surface;
            }
        }

        StepContacts.SetNum(NumJobs, EAllowShrinking::No);
        for (FStepCarContact& SC : StepContacts) SC.Reset();

        FBatchFeedback& BatchOut = GetProducerOutputData_Internal();
        BatchOut.Cars.SetNum(NumJobs, EAllowShrinking::No);
        BatchOut.NumCars = NumJobs;

        // Phase 2 (Disjoint Parallel 960 Hz Solve): each job reads strictly const inputs + immutable
        // FTourTiles and writes strictly to its own disjoint CarStates[StateIdx] & BatchOut.Cars[JobIdx].
        auto RunCarJob = [&](int32 JobIdx)
        {
            const FCarJob& Job = WorkJobs[JobIdx];
            const FCarInput& In = *Job.Input;
            FCarSimState& State = CarStates[Job.StateIdx];
            FCarFeedback& Out = BatchOut.Cars[JobIdx];
            Out.Reset();
            Out.CarId = In.CarId;
            Out.Seconds = Dt;
            Out.Substeps = Job.Plan.Substeps;
            Out.SubstepH = Job.Plan.SubstepDt;
            Out.bClamped = Job.Plan.bClamped;
            Out.Epoch = In.Epoch;
            Out.BatchCars = NumJobs;

            const double CarStart = FPlatformTime::Seconds();
            const FTourTiles& TilesRef = *In.Tiles;
            const int32 CarEdge = In.Edge;
            const TourWetness::FTourWetnessSnapshot* WetSnap = In.Controls.WetnessSnapshot.Get();
            const bool bWetSnapActive = (WetSnap != nullptr && WetSnap->IsWetActive());
            int32 WheelQueryIdx = 0;
            for (int32 WIdx = 0; WIdx < 4; ++WIdx)
            {
                State.Vehicle.BrakeSurfaceState.LiveSubstepWet[WIdx].bValid = false;
                State.Vehicle.BrakeSurfaceState.LastUsedWet[WIdx].bValid = false;
            }
            State.Vehicle.BrakeSurfaceState.bLiveEnvValid = false;

            SolveClassifiedFootprint(Job.BodySnap, In.Controls, State.Battery, Dt, Job.Plan.Substeps,
                [&](FVector Point, double& Beyond) { return TilesRef.Sample(Point, CarEdge, Beyond); },
                [&](int32 J, double, const FBody& BodyStep, const FPoint* Points, const FResult& Step)
                {
                    if (bWetSnapActive)
                    {
                        const double InvN = 1.0 / double(FMath::Max(1, Job.Plan.Substeps));
                        for (int32 I = 0; I < 4; ++I)
                        {
                            const TourBrakeSurface::FSubstepWetContact& W = State.Vehicle.BrakeSurfaceState.LastUsedWet[I];
                            if (!W.bValid) continue;
                            Out.Result.Tires[I].Wetness       = W.SurfaceWetness;
                            Out.Result.Tires[I].WaterDepthMm  = W.WaterDepthMm;
                            Out.Result.Tires[I].PaintFraction = W.PaintFraction;
                            Out.Result.Tires[I].RubberDensity = W.RubberDensity;
                            Out.Result.Patch[I].WaterDepthMm  += W.WaterDepthMm * InvN;
                            Out.Result.Patch[I].PaintFraction += W.PaintFraction * InvN;
                            Out.Result.Patch[I].RubberDensity += W.RubberDensity * InvN;
                            if (W.SurfaceWetness >= TourContact::SlipWetAsphaltThreshold
                                && Out.Result.SlipTelemetry.Wheel[I].SurfaceKind == TourSlip::ESurfaceKind::DryAsphalt)
                            {
                                TourSlip::FWheelSlipVfxAudioState& WS = Out.Result.SlipTelemetry.Wheel[I];
                                const float PrevBurn = WS.BurnoutIntensity;
                                const float PrevDrift = WS.DriftIntensity;
                                const float PrevLock = WS.LockupIntensity;
                                const float PrevGravel = WS.GravelDustIntensity;
                                const float PrevSpray = WS.WetSprayIntensity;
                                WS.SurfaceKind = TourSlip::ESurfaceKind::WetAsphalt;
                                TourSlip::ComputeNormalizedIntensities(WS);
                                WS.BurnoutIntensity    = FMath::Max(PrevBurn, WS.BurnoutIntensity);
                                WS.DriftIntensity      = FMath::Max(PrevDrift, WS.DriftIntensity);
                                WS.LockupIntensity     = FMath::Max(PrevLock, WS.LockupIntensity);
                                WS.GravelDustIntensity = FMath::Max(PrevGravel, WS.GravelDustIntensity);
                                WS.WetSprayIntensity   = FMath::Max(PrevSpray, WS.WetSprayIntensity);
                            }
                        }
                    }
                    for (int32 I = 0; I < 4; ++I)
                    {
                        Out.Samples[J][I] = Points[I];
                        Out.Loads[I] += Step.Tires[I].LoadN / Job.Plan.Substeps;
#if WITH_DEV_AUTOMATION_TESTS
                        Out.Normal[J * 4 + I] = Step.Tires[I].LoadN;
                        const auto& Tire = Step.Power.Wheel[I];
                        if (!Points[I].Supported && (Step.Tires[I].LoadN || Tire.LongitudinalN() || Tire.LateralN))
                            Out.Invalid = true;
#endif
                    }
                    // Wave 2A: decay 400 Hz FFB collision rim shock cleanly at 960 Hz (0 ops when idle).
                    if (State.FfbCollisionTorqueNm != 0.0)
                    {
                        TourCollisionModel::DecayCollisionFfbTorque(State.FfbCollisionTorqueNm, Job.Plan.SubstepDt);
                    }
                    // Step 11B-2: wait-free 960 Hz lock-free FFB snapshot publish (<15 ns, zero allocs).
                    if (In.FfbChannel)
                    {
                        FTourFfbSnapshot Snap{};
                        const double NowS = FPlatformTime::Seconds();
                        Snap.TimestampS = NowS;
                        const ETourVehicleId FfbVehicleId = State.Vehicle.Profile.bGT3()
                            ? State.Vehicle.Profile.VehicleId
                            : ETourVehicleId::Su7Ultra;
                        Snap.FfbPeakTorqueNm = static_cast<float>(TourSteering::FEpsParams::ForVehicle(FfbVehicleId).FfbPeakTorqueNm);
                        Snap.Gain = In.FfbGain;
                        Snap.Damping = In.FfbDamping;
                        Snap.RoadDetailGain = In.FfbRoadDetailGain;
                        Snap.bActive = In.bFfbActive ? 1 : 0;
                        Snap.bInvert = In.bFfbInvert ? 1 : 0;
                        if (In.bFfbActive)
                        {
                            const double SpeedMps = BodyStep.V.Size2D();
                            Snap.SteeringWheelTorqueNm = static_cast<float>(Step.Power.SteeringWheelTorqueNm);
                            Snap.SpeedMps = static_cast<float>(SpeedMps);
                            Snap.CollisionTorqueNm = static_cast<float>(State.FfbCollisionTorqueNm);
                            // Physics 2.1 Pillar 4 (P3): De-duplicate synthetic KerbImpulseNm on coupled 2-DOF GT3 cars
                            // where physical kerb load spikes already propagate through SteeringWheelTorqueNm + WheelModalNm.
                            // Legacy / SU7 EV non-2-DOF paths retain synthetic height-range KerbImpulseNm (0-ULP).
                            const bool bCoupled2DofGt3 = State.Vehicle.Profile.bGT3()
                                && !State.Vehicle.bPhysicsCompat && State.Vehicle.bUnsprungDynamics;
                            const double KerbDiffM = Step.Patch[1].HeightRangeM - Step.Patch[0].HeightRangeM;
                            const double KerbNm = bCoupled2DofGt3
                                ? 0.0
                                : FMath::Clamp(KerbDiffM * TourContactSim::FfbKerbImpulseNmPerM,
                                    -TourContactSim::FfbKerbImpulseMaxNm, TourContactSim::FfbKerbImpulseMaxNm);
                            const double GravelNm = TourContactSim::ComputeFfbGravelChatterNm(
                                Step.Patch[0].GravelFraction, Step.Patch[1].GravelFraction, SpeedMps, NowS);
                            const double WetNm = TourContactSim::ComputeFfbWetChatterNm(
                                Step.Power.Wheel[0].WaterDepthMm, Step.Power.Wheel[1].WaterDepthMm, SpeedMps, NowS);
                            const double ModalNm = State.Vehicle.WheelModalState.LastModalFfbNm;
                            const double FlatspotNm = State.Vehicle.WheelModalState.LastFlatspotFfbNm;
                            // Physics 1.6 Wave 1A: 5 decoupled channels inside 64B cache line:
                            //   A: KerbImpulseNm (discrete kerb strike, tau = 12 ms)
                            //   B: SurfaceTextureNm (gravel + wet puddle texture, no 12 ms decay)
                            //   C: WheelModalNm (unsprung wheel-hop modal + flatspot 1x, no 12 ms decay)
                            //   D: AbsPulseNm (ABS / front lockup scrub, no 12 ms decay)
                            //   E: CollisionTorqueNm (collision rim shock, tau = 55 ms)
                            Snap.KerbImpulseNm = static_cast<float>(KerbNm);
                            Snap.SurfaceTextureNm = static_cast<float>(FMath::Clamp(GravelNm + WetNm,
                                -TourContactSim::FfbSurfaceTextureMaxNm, TourContactSim::FfbSurfaceTextureMaxNm));
                            Snap.WheelModalNm = static_cast<float>(FMath::Clamp(ModalNm + FlatspotNm,
                                -TourContactSim::FfbWheelModalMaxNm, TourContactSim::FfbWheelModalMaxNm));
                            if (Step.Power.bBrakeAbsActive)
                            {
                                const double Duty = FMath::Clamp(TourContactSimInternal::Constants::QuarterMeanWeight *
                                    (Step.Power.Wheel[0].BrakeAbsDuty +
                                    Step.Power.Wheel[1].BrakeAbsDuty + Step.Power.Wheel[2].BrakeAbsDuty +
                                    Step.Power.Wheel[3].BrakeAbsDuty), TourContactSimInternal::Constants::FfbAbsMinDutyClamp, 1.);
                                const double Hz = TourContactSim::FfbAbsBaseHz + TourContactSim::FfbAbsSpanHz * Duty;
                                Snap.AbsPulseNm = static_cast<float>(TourContactSim::FfbAbsPulseMaxNm * Duty * FMath::Sin(NowS * 2. * UE_DOUBLE_PI * Hz));
                            }
                            else if (Step.SlipTelemetry.bValid)
                            {
                                Snap.AbsPulseNm = static_cast<float>(TourContactSim::ComputeFfbFrontLockupChatterNm(
                                    Step.SlipTelemetry.Wheel[0].LockupIntensity,
                                    Step.SlipTelemetry.Wheel[1].LockupIntensity,
                                    false, NowS));
                            }
                        }
                        In.FfbChannel->Publish(Snap);
                        State.LastFfbSnap = Snap;
                        State.bHasLastFfbSnap = true;
                    }
                }, Out.Result, &State.Vehicle,
                [&](const FPoint& P) { return TilesRef.Classify(P.Ground, CarEdge, P.Beyond); },
                [&](const FVector& Center, const FVector& LongAxis, const FVector& LatAxis,
                    double HalfLengthM, double HalfWidthM, TourContactGeometry::FFootprint& PatchOut)
                {
                    if (bWetSnapActive)
                    {
                        const int32 Slot = WheelQueryIdx & 3;
                        ++WheelQueryIdx;
                        TourBrakeSurface::FSubstepWetContact WetSample;
                        TilesRef.QueryFootprintEx(Center, LongAxis, LatAxis, HalfLengthM, HalfWidthM, CarEdge,
                            TourContactSimInternal::GFlatAsphaltFastPathEnabled.Load(), PatchOut, nullptr, WetSnap, &WetSample);
                        State.Vehicle.BrakeSurfaceState.LiveSubstepWet[Slot] = WetSample;
                        State.Vehicle.BrakeSurfaceState.LiveWaterTempC   = static_cast<double>(WetSnap->Env.WaterTempC);
                        State.Vehicle.BrakeSurfaceState.LiveDryRoadTempC = static_cast<double>(WetSnap->Env.DryTrackTempC);
                        State.Vehicle.BrakeSurfaceState.LiveAmbientTempC = static_cast<double>(WetSnap->Env.AmbientTempC);
                        State.Vehicle.BrakeSurfaceState.bLiveEnvValid    = true;
                    }
                    else
                    {
                        TilesRef.QueryFootprint(Center, LongAxis, LatAxis, HalfLengthM, HalfWidthM, CarEdge, PatchOut);
                    }
                });

            Out.Battery = State.Battery;
            Out.Vehicle = State.Vehicle;
            Out.Us = (FPlatformTime::Seconds() - CarStart) * TourContactSimInternal::Constants::SecToUs;
        };

        // 1-car solo fast path: zero ParallelFor dispatch overhead when NumJobs == 1.
        if (NumJobs == 1 || TourContactSimInternal::GForceSequentialForTest.Load())
        {
            for (int32 JobIdx = 0; JobIdx < NumJobs; ++JobIdx)
            {
                RunCarJob(JobIdx);
            }
        }
        else
        {
            ParallelFor(NumJobs, RunCarJob, EParallelForFlags::Unbalanced);
        }

        // Phase 3 (Deterministic Commit): apply impulses back to Chaos particles in strict slot order 0..NumJobs-1.
        for (int32 JobIdx = 0; JobIdx < NumJobs; ++JobIdx)
        {
            const FCarJob& Job = WorkJobs[JobIdx];
            Commit(*Job.Body, BatchOut.Cars[JobIdx].Result, Dt);

            // Wave 1B: PT-only transient post-impact structural hysteresis damping.
            // Strictly 0 operations during clean non-collision driving (Envelope == 0.0).
            FCarSimState& State = CarStates[Job.StateIdx];
            if (State.PostImpactDamp.IsActive())
            {
                FVector DampLinearImpulseNS = FVector::ZeroVector;
                FVector DampDeltaAngVelRadS = FVector::ZeroVector;
                const FVector CurVelMps(Job.Body->GetV() * TourContactSimInternal::Constants::CmToM);
                const FVector CurAngVelRadS(Job.Body->GetW());
                const FQuat CurRot(Job.Body->GetR());
                if (TourCollisionModel::ComputePostImpactDampingStep(
                    State.PostImpactDamp, CurVelMps, CurAngVelRadS, CurRot,
                    Job.BodySnap.MassKg, Dt, DampLinearImpulseNS, DampDeltaAngVelRadS))
                {
                    if (!DampLinearImpulseNS.IsNearlyZero())
                    {
                        Job.Body->SetLinearImpulse(
                            Job.Body->LinearImpulse() + Chaos::FVec3(DampLinearImpulseNS * TourContactSimInternal::Constants::MToCm), false, false);
                    }
                    if (!DampDeltaAngVelRadS.IsNearlyZero())
                    {
                        Job.Body->SetW(Job.Body->GetW() + Chaos::FVec3(DampDeltaAngVelRadS), false);
                    }
                }
                TourCollisionModel::DecayPostImpactDamping(State.PostImpactDamp, Dt);
            }
            // Decay tyre-wall crush & Armco yield pocket states cleanly when separated from barriers.
            TourCollisionModel::StepTyreCrushInactivity(State.TyreCrush, Dt);
            TourCollisionModel::StepArmcoYieldInactivity(State.ArmcoYield, Dt);
        }

        const double BatchWallUs = (FPlatformTime::Seconds() - BatchStart) * TourContactSimInternal::Constants::SecToUs;
        BatchOut.BatchWallUs = BatchWallUs;
        for (int32 JobIdx = 0; JobIdx < NumJobs; ++JobIdx)
        {
            BatchOut.Cars[JobIdx].BatchWallUs = BatchWallUs;
        }

        // Prune departed car states safely after ParallelFor completes.
        if (CarStates.Num() > NumJobs)
        {
            for (int32 S = CarStates.Num() - 1; S >= 0; --S)
            {
                if (StepCounter - CarStates[S].LastSeenStep > 120)
                {
                    CarStates.RemoveAtSwap(S, EAllowShrinking::No);
                }
            }
        }
    }

    virtual void OnContactModification_Internal(Chaos::FCollisionContactModifier& Modifier) override
    {
        // Zero non-collision overhead: exit immediately if no active cars are simulated.
        if (WorkJobs.IsEmpty() || StepCars.IsEmpty()) return;

        using TourCollisionModel::ECollisionSurface;
        for (Chaos::FContactPairModifier& Pair : Modifier)
        {
            const Chaos::TVec2<Chaos::FGeometryParticleHandle*> Handles = Pair.GetParticlePair();
            const FStepCarHandle* Car0 = FindStepCar(Handles[0]);
            const FStepCarHandle* Car1 = FindStepCar(Handles[1]);
            if (!Car0 && !Car1) continue;

            ECollisionSurface Surface = ECollisionSurface::Unknown;
            if (Car0 && Car1)
            {
                if (Car0->JobIdx == Car1->JobIdx) continue;
                Surface = ECollisionSurface::CarChassis;
            }
            else
            {
                const Chaos::FGeometryParticleHandle* OtherHandle = Car0 ? Handles[1] : Handles[0];
                if (IsStepKnockable(OtherHandle)) continue;
                Surface = FindStepBarrierSurface(OtherHandle);
                if (Surface == ECollisionSurface::Unknown) continue;
            }

            const int32 NumPts = Pair.GetNumContacts();
            if (NumPts <= 0) continue;

            // Static barrier particles are pure FGeometryParticleHandle (not kinematic);
            // querying Pair.GetParticleVelocity on a static handle trips Chaos's ensure(KinematicHandle).
            const FVector V0 = (Handles[0] && Handles[0]->CastToKinematicParticle())
                ? FVector(Pair.GetParticleVelocity(0))
                : FVector::ZeroVector;
            const FVector V1 = (Handles[1] && Handles[1]->CastToKinematicParticle())
                ? FVector(Pair.GetParticleVelocity(1))
                : FVector::ZeroVector;
            const FVector P0(Pair.GetParticlePosition(0));
            const FVector P1(Pair.GetParticlePosition(1));
            const FQuat R0(Pair.GetParticleRotation(0));
            const FQuat R1(Pair.GetParticleRotation(1));

            if (!FMath::IsFinite(V0.X) || !FMath::IsFinite(V0.Y) || !FMath::IsFinite(V0.Z) ||
                !FMath::IsFinite(V1.X) || !FMath::IsFinite(V1.Y) || !FMath::IsFinite(V1.Z))
            {
                continue;
            }

            const double TargetCgZCm = (Car0 && Car1)
                ? 0.5 * ((P0.Z + Car0->CgOffsetCm) + (P1.Z + Car1->CgOffsetCm))
                : (Car0 ? (P0.Z + Car0->CgOffsetCm) : (P1.Z + Car1->CgOffsetCm));

            const FVector VrelMps = (V0 - V1) * TourContactSimInternal::Constants::CmToM;
            const double StepDt = GetDeltaTime_Internal();
            double BestClosingVnMps = 0.0;
            double BestTangentialVtMps = 0.0;
            double BestPointScore = -1.0;
            FVector BestWorldPointCm = Car0 ? P0 : P1;
            FVector BestEffNormal = FVector::ForwardVector;
            double DeepestPenCm = 0.0;
            double MinSeparationCm = TourContactGeometry::Constants::HeightBoundsInitM;
            bool bHasActivePoint = false;

            const bool bIsTyrePair = (Surface == ECollisionSurface::TyreBarrier) && ((Car0 != nullptr) != (Car1 != nullptr));
            const bool bIsArmcoPair = (Surface == ECollisionSurface::ArmcoBarrier) && ((Car0 != nullptr) != (Car1 != nullptr));
            const FStepCarHandle* TyreCar = (bIsTyrePair || bIsArmcoPair) ? (Car0 ? Car0 : Car1) : nullptr;
            const int32 TyreCarIdx = ((bIsTyrePair || bIsArmcoPair) && Car1) ? 1 : 0;
            FCarSimState* TyreCarState = (TyreCar && WorkJobs.IsValidIndex(TyreCar->JobIdx)
                && CarStates.IsValidIndex(WorkJobs[TyreCar->JobIdx].StateIdx))
                ? &CarStates[WorkJobs[TyreCar->JobIdx].StateIdx]
                : nullptr;

            for (int32 PtIdx = 0; PtIdx < NumPts; ++PtIdx)
            {
                if (Pair.IsContactPointDisabled(PtIdx)) continue;

                const FVector RawN(Pair.GetWorldNormal(PtIdx));
                const bool bHorizontal = FMath::Abs(RawN.Z) < TourCollisionModel::HorizontalContactMaxAbsNz;

                // 1. Horizontal normal flattening: prevents box-lip vertical wedging & parapet vaulting.
                bool bNormalClamped = false;
                const FVector ClampedN = TourCollisionModel::ClampHorizontalNormal(RawN, bNormalClamped);
                if (bNormalClamped)
                {
                    Pair.ModifyWorldNormal(Chaos::FVec3(ClampedN), PtIdx);
                }
                const FVector EffN = bNormalClamped ? ClampedN : RawN.GetSafeNormal();

                // While embedded inside a crushed tyre wall or yielding Armco guardrail, reject opposite
                // back-face normals of the double-sided trimesh ribbon ONLY if another active front-face
                // point exists on this pair (prevents ever disabling all contacts on a hollow ribbon).
                const bool bActiveYieldBackFaceCheck = TyreCarState && NumPts > 1
                    && ((bIsTyrePair && TyreCarState->TyreCrush.bActive) || (bIsArmcoPair && TyreCarState->ArmcoYield.bActive));
                if (bActiveYieldBackFaceCheck)
                {
                    const FVector& LockedOutN = bIsTyrePair
                        ? TyreCarState->TyreCrush.WallOutNormal
                        : TyreCarState->ArmcoYield.WallOutNormal;
                    const FVector CandidateWallOutN = (TyreCarIdx == 0) ? EffN : -EffN;
                    if ((CandidateWallOutN | LockedOutN) < TourCollisionModel::TyreCrushBackFaceDotReject)
                    {
                        bool bHasFrontFacePoint = false;
                        for (int32 OtherIdx = 0; OtherIdx < NumPts; ++OtherIdx)
                        {
                            if (OtherIdx == PtIdx || Pair.IsContactPointDisabled(OtherIdx)) continue;
                            const FVector OtherN = TourCollisionModel::ClampHorizontalNormal(FVector(Pair.GetWorldNormal(OtherIdx)));
                            const FVector OtherOutN = (TyreCarIdx == 0) ? OtherN : -OtherN;
                            if ((OtherOutN | LockedOutN) >= TourCollisionModel::TyreCrushBackFaceDotReject)
                            {
                                bHasFrontFacePoint = true;
                                break;
                            }
                        }
                        if (bHasFrontFacePoint)
                        {
                            Pair.SetContactPointDisabled(PtIdx);
                            continue;
                        }
                    }
                }

                bHasActivePoint = true;

                // 2. Effective contact height alignment: pulls horizontal contact Z toward physical CG
                // equally on both bodies so penetration (Loc0 - Loc1).N is strictly preserved.
                Chaos::FVec3 Loc0, Loc1;
                Pair.GetWorldContactLocations(PtIdx, Loc0, Loc1);
                if (bHorizontal)
                {
                    const double MidZ = 0.5 * (double(Loc0.Z) + double(Loc1.Z));
                    const double DeltaZ = TourCollisionModel::ComputeContactHeightPullDeltaZCm(MidZ, TargetCgZCm);
                    if (FMath::Abs(DeltaZ) > TourContactSimInternal::Constants::ContactHeightPullMinDeltaCm)
                    {
                        Loc0.Z += DeltaZ;
                        Loc1.Z += DeltaZ;
                        Pair.ModifyWorldContactLocations(Loc0, Loc1, PtIdx);
                    }
                }

                const double SepCm = double(Pair.GetSeparation(PtIdx));
                MinSeparationCm = FMath::Min(MinSeparationCm, SepCm);
                const double PenCm = FMath::Max(0.0, -SepCm);
                DeepestPenCm = FMath::Max(DeepestPenCm, PenCm);

                // WorldNormal points away from Particle 1 toward Particle 0 -> closing speed = -(V0-V1).N.
                const double Vn = FMath::Max(0.0, -(VrelMps | EffN));
                const double Vt = (VrelMps - EffN * (VrelMps | EffN)).Size();
                const double Score = Vn + TourCollisionModel::TangentialSeverityWeight * Vt;
                if (Score > BestPointScore)
                {
                    BestPointScore = Score;
                    BestClosingVnMps = Vn;
                    BestTangentialVtMps = Vt;
                    BestWorldPointCm = 0.5 * (FVector(Loc0) + FVector(Loc1));
                    BestEffNormal = EffN;
                }
            }

            if (!bHasActivePoint) continue;

            // 3. Velocity-shaped inelastic restitution & surface friction.
            TourCollisionModel::FContactMaterialParams MatParams =
                TourCollisionModel::SelectContactMaterialParams(Surface, BestClosingVnMps);
            if (bIsArmcoPair)
            {
                // Physics 2.0 Wave 2 (Seam #4): Speed-dependent corrugated Armco guardrail slide drag.
                MatParams.DynamicFriction = TourCollisionModel::EvaluateArmcoSlideFrictionMu(BestTangentialVtMps);
                MatParams.StaticFriction = FMath::Max(MatParams.StaticFriction,
                    MatParams.DynamicFriction + TourCollisionModel::ArmcoSlideStaticMuMargin);
            }
            Pair.ModifyRestitution(MatParams.Restitution);
            Pair.ModifyRestitutionThreshold(MatParams.RestitutionThresholdCmS);
            Pair.ModifyDynamicFriction(MatParams.DynamicFriction);
            Pair.ModifyStaticFriction(MatParams.StaticFriction);

            // 4. Contact-only rotational compliance (InvMassScale stays strictly 1.0 for Newtonian momentum).
            const double InvInertiaScale =
                TourCollisionModel::SelectContactInvInertiaScale(Surface, BestClosingVnMps);
            if (Car0) Pair.ModifyInvInertiaScale(InvInertiaScale, 0);
            if (Car1) Pair.ModifyInvInertiaScale(InvInertiaScale, 1);

            // 5. Record pre-solve kinematics & peak contact metadata BEFORE viscoelastic crush velocity
            // modification so FTourCollisionEvent captures the true total frame DeltaV.
            // Distinguish genuine physical contact from Chaos speculative broadphase pairs (Phi > 1 cm & separating).
            const bool bPairRealTouch = (DeepestPenCm > 0.0) || (MinSeparationCm <= 1.0 && BestClosingVnMps > TourContactSimInternal::Constants::RealTouchMinClosingVnMps);
            auto RecordCarContact = [&](const FStepCarHandle* Car, const FVector& CarPosCm,
                const FVector& CarVelCmS, const FQuat& CarRot, double OtherMassKg)
            {
                if (!Car || !StepContacts.IsValidIndex(Car->JobIdx)) return;
                FStepCarContact& SC = StepContacts[Car->JobIdx];
                if (!SC.bHasContact)
                {
                    SC.bHasContact = true;
                    SC.PreSolveVelCmS = CarVelCmS;
                    SC.PreSolveRot = CarRot;
                }
                const FVector LocalPtM = CarRot.UnrotateVector((BestWorldPointCm - CarPosCm) * TourContactSimInternal::Constants::CmToM);
                SC.Contacts.Record(LocalPtM, BestClosingVnMps, BestTangentialVtMps,
                    OtherMassKg, Surface, bPairRealTouch);
                bAnyStepContact = true;
            };

            if (Car0) RecordCarContact(Car0, P0, V0, R0, Car1 ? Car1->MassKg : 0.0);
            if (Car1) RecordCarContact(Car1, P1, V1, R1, Car0 ? Car0->MassKg : 0.0);

            // 6. Wave 1B: Physics-Thread progressive unilateral Kelvin-Voigt tyre-wall crush layer.
            // Engages on TagTyreBarrier hits with closing speed > 2.0 m/s (or active crush pocket):
            // grants controlled separation compliance backed by the rigid core wall so pass-through is
            // physically impossible, while smoothly decelerating via F_n(x, x_dot) + mu_tyre=0.72 scrub.
            if (bIsTyrePair && TyreCar && TyreCarState && StepDt > 0.0)
            {
                TourCollisionModel::FTyreCrushState& Crush = TyreCarState->TyreCrush;
                const FVector CarVelCmS = (TyreCarIdx == 0) ? V0 : V1;
                FVector WallOutN = (TyreCarIdx == 0) ? BestEffNormal : -BestEffNormal;
                WallOutN.Z = 0.0;
                WallOutN = WallOutN.GetSafeNormal();
                if (!WallOutN.IsNearlyZero())
                {
                    const double InwardVnMps = -((CarVelCmS * TourContactSimInternal::Constants::CmToM) | WallOutN);
                    if (!Crush.bActive && InwardVnMps > TourCollisionModel::TyreCrushEngageVnMps)
                    {
                        Crush.bActive = true;
                        Crush.WallOutNormal = WallOutN;
                        Crush.MaxPenM = DeepestPenCm * TourContactSimInternal::Constants::CmToM;
                        Crush.PeakClosingVnMps = InwardVnMps;
                        Crush.TimeSinceContactS = 0.0;
                    }
                    if (Crush.bActive)
                    {
                        Crush.TimeSinceContactS = 0.0;
                        // Smoothly slerp Crush.WallOutNormal toward current front-facing WallOutN
                        // along curved tyre-barrier arcs (dot > 0.35), while still rejecting opposite
                        // back-faces (< -0.30).
                        TourCollisionModel::UpdateTyreCrushWallOutNormal(Crush.WallOutNormal, WallOutN, StepDt);
                        const double PenM = DeepestPenCm * TourContactSimInternal::Constants::CmToM;
                        Crush.MaxPenM = FMath::Max(Crush.MaxPenM, PenM);
                        const double LockedInwardVnMps = -((CarVelCmS * TourContactSimInternal::Constants::CmToM) | Crush.WallOutNormal);
                        Crush.PeakClosingVnMps = FMath::Max(Crush.PeakClosingVnMps, FMath::Max(0.0, LockedInwardVnMps));

                        const double AllowedOffsetM = TourCollisionModel::ComputeTyreCrushAllowedOffsetM(Crush.PeakClosingVnMps);
                        // While compressing inward, allow smooth travel up to AllowedOffsetM backed by rigid core.
                        // Once stopped/unloading, hold the crushed tyre pocket depth so Chaos never springs back!
                        const double TargetPenM = (LockedInwardVnMps > TourContactSimInternal::Constants::TyreCrushActiveVnMps)
                            ? AllowedOffsetM
                            : FMath::Min(AllowedOffsetM, FMath::Max(PenM, Crush.MaxPenM));
                        const double TargetSepCm = -TargetPenM * TourContactSimInternal::Constants::MToCm;
                        for (int32 PtIdx = 0; PtIdx < NumPts; ++PtIdx)
                        {
                            if (!Pair.IsContactPointDisabled(PtIdx))
                            {
                                const FVector PtRawN(Pair.GetWorldNormal(PtIdx));
                                if (TourCollisionModel::ShouldApplyTyreCrushTargetSeparation(PtRawN))
                                {
                                    Pair.ModifyTargetSeparation(TargetSepCm, PtIdx);
                                }
                            }
                        }

                        // Always keep applying viscoelastic crush deceleration while moving inward (even
                        // when pressing into the core backstop) so high-energy impacts never shut off damping
                        // early and slide past a thin trimesh ribbon.
                        if (StepContacts.IsValidIndex(TyreCar->JobIdx)
                            && !StepContacts[TyreCar->JobIdx].bTyreCrushAppliedThisStep
                            && LockedInwardVnMps > TourContactSimInternal::Constants::TyreCrushActiveVnMps)
                        {
                            FVector WorldVelMps = CarVelCmS * TourContactSimInternal::Constants::CmToM;
                            if (TourCollisionModel::ApplyTyreCrushVelocityStep(
                                WorldVelMps, Crush.WallOutNormal, PenM, TyreCar->MassKg, StepDt))
                            {
                                Pair.ModifyParticleVelocity(Chaos::FVec3(WorldVelMps * TourContactSimInternal::Constants::MToCm), TyreCarIdx);
                                StepContacts[TyreCar->JobIdx].bTyreCrushAppliedThisStep = true;
                            }
                        }
                    }
                }
            }

            // 6b. Physics 2.0 Wave 2 (Seam #4): Controlled 15-25 cm Armco elastoplastic rail yield
            // + speed-dependent guardrail slide drag so ConcreteWall > ArmcoBarrier > TyreBarrier
            // peak deceleration hierarchy is physically distinct without tunneling.
            if (bIsArmcoPair && TyreCar && TyreCarState && StepDt > 0.0)
            {
                TourCollisionModel::FArmcoYieldState& Yield = TyreCarState->ArmcoYield;
                const FVector CarVelCmS = (TyreCarIdx == 0) ? V0 : V1;
                FVector WallOutN = (TyreCarIdx == 0) ? BestEffNormal : -BestEffNormal;
                WallOutN.Z = 0.0;
                WallOutN = WallOutN.GetSafeNormal();
                if (!WallOutN.IsNearlyZero())
                {
                    const double InwardVnMps = -((CarVelCmS * TourContactSimInternal::Constants::CmToM) | WallOutN);
                    if (!Yield.bActive && InwardVnMps > TourCollisionModel::ArmcoYieldEngageVnMps)
                    {
                        Yield.bActive = true;
                        Yield.WallOutNormal = WallOutN;
                        Yield.MaxPenM = DeepestPenCm * TourContactSimInternal::Constants::CmToM;
                        Yield.PeakClosingVnMps = InwardVnMps;
                        Yield.TimeSinceContactS = 0.0;
                    }
                    if (Yield.bActive)
                    {
                        Yield.TimeSinceContactS = 0.0;
                        TourCollisionModel::UpdateTyreCrushWallOutNormal(Yield.WallOutNormal, WallOutN, StepDt);
                        const double PenM = DeepestPenCm * TourContactSimInternal::Constants::CmToM;
                        Yield.MaxPenM = FMath::Max(Yield.MaxPenM, PenM);
                        const double LockedInwardVnMps = -((CarVelCmS * TourContactSimInternal::Constants::CmToM) | Yield.WallOutNormal);
                        Yield.PeakClosingVnMps = FMath::Max(Yield.PeakClosingVnMps, FMath::Max(0.0, LockedInwardVnMps));

                        const double AllowedOffsetM = TourCollisionModel::ComputeArmcoYieldAllowedOffsetM(Yield.PeakClosingVnMps);
                        const double TargetPenM = (LockedInwardVnMps > TourContactSimInternal::Constants::TyreCrushActiveVnMps)
                            ? AllowedOffsetM
                            : FMath::Min(AllowedOffsetM, FMath::Max(PenM, Yield.MaxPenM));
                        const double TargetSepCm = -TargetPenM * TourContactSimInternal::Constants::MToCm;
                        for (int32 PtIdx = 0; PtIdx < NumPts; ++PtIdx)
                        {
                            if (!Pair.IsContactPointDisabled(PtIdx))
                            {
                                const FVector PtRawN(Pair.GetWorldNormal(PtIdx));
                                if (TourCollisionModel::ShouldApplyTyreCrushTargetSeparation(PtRawN))
                                {
                                    Pair.ModifyTargetSeparation(TargetSepCm, PtIdx);
                                }
                            }
                        }

                        if (StepContacts.IsValidIndex(TyreCar->JobIdx)
                            && !StepContacts[TyreCar->JobIdx].bArmcoYieldAppliedThisStep
                            && LockedInwardVnMps > TourContactSimInternal::Constants::TyreCrushActiveVnMps)
                        {
                            FVector WorldVelMps = CarVelCmS * TourContactSimInternal::Constants::CmToM;
                            if (TourCollisionModel::ApplyArmcoYieldVelocityStep(
                                WorldVelMps, Yield.WallOutNormal, PenM, TyreCar->MassKg, StepDt))
                            {
                                Pair.ModifyParticleVelocity(Chaos::FVec3(WorldVelMps * TourContactSimInternal::Constants::MToCm), TyreCarIdx);
                                StepContacts[TyreCar->JobIdx].bArmcoYieldAppliedThisStep = true;
                            }
                        }
                    }
                }
            }
        }
    }

    virtual void OnPostSolve_Internal() override
    {
        // Zero non-collision work: untouched when no registered car collided this step.
        if (!bAnyStepContact || WorkJobs.IsEmpty()) return;

        TourContact::FBatchFeedback& BatchOut = GetProducerOutputData_Internal();
        const int32 NumJobs = FMath::Min(WorkJobs.Num(), StepContacts.Num());
        for (int32 JobIdx = 0; JobIdx < NumJobs; ++JobIdx)
        {
            FStepCarContact& SC = StepContacts[JobIdx];
            if (!SC.bHasContact) continue;

            Chaos::FRigidBodyHandle_Internal* Body = WorkJobs[JobIdx].Body;
            if (!Body)
            {
                SC.Reset();
                continue;
            }

            FVector VelCmS(Body->GetV());
            FVector AngVelRadS(Body->GetW());
            const FQuat BodyRot(Body->GetR());

            // Skip speculative non-touching Chaos pairs that produced no physical contact impulse.
            const FVector RawWorldDeltaVMps = (VelCmS - SC.PreSolveVelCmS) * TourContactSimInternal::Constants::CmToM;
            const bool bRealContact = SC.Contacts.HasAnyRealTouch() || SC.bTyreCrushAppliedThisStep || SC.bArmcoYieldAppliedThisStep ||
                (RawWorldDeltaVMps.Size() > TourContactSimInternal::Constants::PostSolveDeltaVTouchMps);
            if (!bRealContact)
            {
                SC.Reset();
                continue;
            }

            // 5. PT vertical/roll safety envelope on active contact ticks (barrier & car-car).
            // Gate Barrier elevation (0.8 -> 1.2 rad/s) strictly on real barrier impact above
            // BarrierEnvelopeMinClosingVnMps (or active tyre crush / Armco yield) so minor wall brushes in
            // Car-Car pack incidents keep the tighter 0.8 rad/s Car-Car stability cap.
            const bool bElevateBarrierEnvelope = SC.Contacts.ShouldElevateBarrierEnvelope()
                || SC.bTyreCrushAppliedThisStep || SC.bArmcoYieldAppliedThisStep;
            if (TourCollisionModel::ApplyPostSolveStabilityEnvelope(
                VelCmS, AngVelRadS, BodyRot, bElevateBarrierEnvelope))
            {
                Body->SetV(Chaos::FVec3(VelCmS), false);
                Body->SetW(Chaos::FVec3(AngVelRadS), false);
            }

            // Populate lock-free POD FTourCollisionEvent PT->GT telemetry from per-category summary.
            // Physics 2.0 Wave 2 (Seam #4): Preserve simultaneous CarCar + Barrier events so
            // secondary zone collision damage is never dropped during multi-contact pinches.
            const FVector WorldDeltaVMps = (VelCmS - SC.PreSolveVelCmS) * TourContactSimInternal::Constants::CmToM;
            const FVector LocalDeltaVMps = SC.PreSolveRot.UnrotateVector(WorldDeltaVMps);
            FTourCollisionEvent Ev;
            FTourCollisionEvent SecondaryEv;
            SC.Contacts.BuildDualCollisionEvents(LocalDeltaVMps, Ev, SecondaryEv);

            // Wave 1B: Trigger transient post-impact structural hysteresis damping strictly on impact DeltaV > 0.6 m/s.
            // Wave 2A: Consume FTourCollisionEvent read-only to inject signed CollisionTorqueNm into the 400 Hz FFB channel.
            // Physics 1.6 Wave 1A: Accumulate tiered mechanical/aero collision damage on Chaos PT (0-ops when Off).
            if (CarStates.IsValidIndex(WorkJobs[JobIdx].StateIdx))
            {
                FCarSimState& CarState = CarStates[WorkJobs[JobIdx].StateIdx];
                TourCollisionModel::TriggerPostImpactDamping(
                    CarState.PostImpactDamp, WorldDeltaVMps.Size());
                if (TourCollisionModel::InjectCollisionFfbTorque(CarState.FfbCollisionTorqueNm, Ev) &&
                    WorkJobs[JobIdx].Input && WorkJobs[JobIdx].Input->FfbChannel &&
                    WorkJobs[JobIdx].Input->bFfbActive && CarState.bHasLastFfbSnap)
                {
                    CarState.LastFfbSnap.TimestampS = FPlatformTime::Seconds();
                    CarState.LastFfbSnap.CollisionTorqueNm = static_cast<float>(CarState.FfbCollisionTorqueNm);
                    WorkJobs[JobIdx].Input->FfbChannel->Publish(CarState.LastFfbSnap);
                }
                if (CarState.Vehicle.DamageState.IsEnabled())
                {
                    TourDamage::FConfig DmgCfg;
                    const TourUltra::FVehicleProfile& DmgProf = CarState.Vehicle.Profile;
                    DmgCfg.HalfLengthM = FMath::Max(TourDamage::Constants::MinHalfLengthM,
                        0.5 * (DmgProf.FrontAxleM + DmgProf.RearAxleM) + 0.90);
                    DmgCfg.HalfWidthM = FMath::Max(TourDamage::Constants::MinHalfWidthM,
                        DmgProf.HalfTrackM + 0.15);
                    TourDamage::AccumulateCollision(
                        CarState.Vehicle.DamageState, Ev, DmgCfg, CarState.Vehicle.DamageState.SimTimeS);
                    if (SecondaryEv.bValid)
                    {
                        TourDamage::AccumulateCollision(
                            CarState.Vehicle.DamageState, SecondaryEv, DmgCfg, CarState.Vehicle.DamageState.SimTimeS);
                    }
                    if (BatchOut.Cars.IsValidIndex(JobIdx))
                    {
                        BatchOut.Cars[JobIdx].Vehicle.DamageState = CarState.Vehicle.DamageState;
                    }
                }
            }

            if (BatchOut.Cars.IsValidIndex(JobIdx))
            {
                BatchOut.Cars[JobIdx].CollisionEvent.MergeSubstep(Ev);
            }
            SC.Reset();
        }
        bAnyStepContact = false;
    }
};

// World/Solver-scoped manager owning the single Chaos FTourContactBatchCallback.
class FTourContactSimManager : public TSharedFromThis<FTourContactSimManager>
{
public:
    struct FCarSlot
    {
        uint64 CarId = 0;
        TArray<TourContact::FCarFeedback> PendingOutputs;
    };

    static TSharedPtr<FTourContactSimManager> FindOrCreate(UWorld* InWorld, Chaos::FPhysicsSolver* InSolver)
    {
        if (!InWorld || !InSolver) return nullptr;
        FScopeLock Lock(&RegistryMutex);
        if (const TWeakPtr<FTourContactSimManager>* Existing = ManagersBySolver.Find(InSolver))
        {
            if (TSharedPtr<FTourContactSimManager> Pinned = Existing->Pin())
            {
                if (Pinned->BatchCallback != nullptr && Pinned->World.Get() == InWorld)
                {
                    return Pinned;
                }
            }
        }
        TSharedRef<FTourContactSimManager> Created = MakeShared<FTourContactSimManager>(InWorld, InSolver);
        Created->InitializeCallback();
        ManagersBySolver.Add(InSolver, Created);
        return Created;
    }

    static TourContactSim::FBatchStats CollectStats()
    {
        TourContactSim::FBatchStats Stats;
        FScopeLock Lock(&RegistryMutex);
        for (auto It = ManagersBySolver.CreateIterator(); It; ++It)
        {
            if (TSharedPtr<FTourContactSimManager> Pinned = It.Value().Pin())
            {
                if (Pinned->BatchCallback != nullptr)
                {
                    ++Stats.ActiveManagers;
                    Stats.RegisteredCars += Pinned->Slots.Num();
                    Stats.LastBatchWallMs = FMath::Max(Stats.LastBatchWallMs, Pinned->LastBatchWallUs * TourContactSimInternal::Constants::UsToMs);
                    Stats.LastBatchCars = FMath::Max(Stats.LastBatchCars, Pinned->LastBatchCars);
                }
            }
            else
            {
                It.RemoveCurrent();
            }
        }
        return Stats;
    }

    FTourContactSimManager(UWorld* InWorld, Chaos::FPhysicsSolver* InSolver)
        : World(InWorld)
        , Solver(InSolver)
    {
        // Pre-warm immutable physics LUTs for every registered vehicle on GT so ParallelFor workers never race on first init.
        for (uint8 IdIdx = 0; IdIdx < static_cast<uint8>(ETourVehicleId::Count); ++IdIdx)
        {
            (void)TourContact::GetSuspensionLutForVehicle(static_cast<ETourVehicleId>(IdIdx));
        }
        (void)TourContact::GetSuspensionLut();
        (void)TourContact::GetSuspensionLutGT3();
        (void)TourRoadRoughness::EvaluateWorld(0., 0., FVector2D(1., 0.), TourRoadRoughness::ESurfaceClass::ClassA);
    }

    ~FTourContactSimManager()
    {
        ShutdownCallback();
        if (WorldTearDownHandle.IsValid())
        {
            FWorldDelegates::OnWorldBeginTearDown.Remove(WorldTearDownHandle);
            WorldTearDownHandle.Reset();
        }
        RemoveFromRegistry();
    }

    void InitializeCallback()
    {
        if (!Solver || BatchCallback) return;
        BatchCallback = Solver->CreateAndRegisterSimCallbackObject_External<FTourContactBatchCallback>();
        TWeakPtr<FTourContactSimManager> WeakSelf = AsWeak();
        WorldTearDownHandle = FWorldDelegates::OnWorldBeginTearDown.AddLambda([WeakSelf](UWorld* TearDownWorld)
        {
            if (TSharedPtr<FTourContactSimManager> Pinned = WeakSelf.Pin())
            {
                if (Pinned->World.Get() == TearDownWorld)
                {
                    Pinned->ShutdownCallback();
                }
            }
        });
    }

    uint64 RegisterCar()
    {
        const uint64 Id = ++NextCarId;
        FCarSlot& Slot = Slots.Add(Id);
        Slot.CarId = Id;
        return Id;
    }

    void UnregisterCar(uint64 InCarId)
    {
        if (InCarId == 0) return;
        Slots.Remove(InCarId);

        // If this car already submitted an input in the current GT frame, remove its proxy
        // before Chaos marshals the batch so PT never dereferences a destroyed rigid body.
        if (BatchCallback && LastSubmittedInput != nullptr && Slots.Num() > 0)
        {
            TourContact::FBatchInput* Current = BatchCallback->GetProducerInputData_External();
            if (Current == LastSubmittedInput)
            {
                for (int32 I = Current->Cars.Num() - 1; I >= 0; --I)
                {
                    if (Current->Cars[I].CarId == InCarId)
                    {
                        Current->Cars.RemoveAt(I);
                        break;
                    }
                }
            }
        }

        if (Slots.IsEmpty())
        {
            ShutdownCallback();
            RemoveFromRegistry();
        }
    }

    static TSharedPtr<FTourContactSimManager> FindExisting(UWorld* InWorld)
    {
        if (!InWorld) return nullptr;
        FPhysScene* Scene = InWorld->GetPhysicsScene();
        Chaos::FPhysicsSolver* InSolver = Scene ? Scene->GetSolver() : nullptr;
        if (!InSolver) return nullptr;
        FScopeLock Lock(&RegistryMutex);
        if (const TWeakPtr<FTourContactSimManager>* Existing = ManagersBySolver.Find(InSolver))
        {
            if (TSharedPtr<FTourContactSimManager> Pinned = Existing->Pin())
            {
                if (Pinned->BatchCallback != nullptr && Pinned->World.Get() == InWorld)
                {
                    return Pinned;
                }
            }
        }
        return nullptr;
    }

    void RegisterExtraBarrierComponent(UPrimitiveComponent* Component)
    {
        if (!Component) return;
        for (const TWeakObjectPtr<UPrimitiveComponent>& Existing : ExtraBarrierComponents)
        {
            if (Existing.Get() == Component) return;
        }
        ExtraBarrierComponents.Add(Component);
    }

    void UnregisterExtraBarrierComponent(UPrimitiveComponent* Component)
    {
        if (!Component) return;
        for (int32 I = ExtraBarrierComponents.Num() - 1; I >= 0; --I)
        {
            if (!ExtraBarrierComponents[I].IsValid() || ExtraBarrierComponents[I].Get() == Component)
            {
                ExtraBarrierComponents.RemoveAtSwap(I);
            }
        }
    }

    bool SubmitCarInput(const TourContact::FCarInput& InCar, ATourTrack* Track)
    {
        if (!BatchCallback || !Slots.Contains(InCar.CarId)) return false;
        TourContact::FBatchInput* Batch = BatchCallback->GetProducerInputData_External();
        if (!Batch) return false;
        LastSubmittedInput = Batch;

        if (!Batch->bBarriersSynced)
        {
            Batch->bBarriersSynced = true;
            PopulateBarrierProxies(Batch->Barriers, Track);
        }

        for (TourContact::FCarInput& Existing : Batch->Cars)
        {
            if (Existing.CarId == InCar.CarId)
            {
                Existing = InCar;
                return true;
            }
        }

        // Insert in strict ascending CarId order so PT slot order is always deterministic.
        int32 InsertIdx = Batch->Cars.Num();
        while (InsertIdx > 0 && Batch->Cars[InsertIdx - 1].CarId > InCar.CarId)
        {
            --InsertIdx;
        }
        Batch->Cars.Insert(InCar, InsertIdx);
        return true;
    }

    void ClearCarInputForCurrentFrame(uint64 InCarId)
    {
        if (!BatchCallback || LastSubmittedInput == nullptr) return;
        TourContact::FBatchInput* Batch = BatchCallback->GetProducerInputData_External();
        if (Batch == LastSubmittedInput)
        {
            for (int32 I = Batch->Cars.Num() - 1; I >= 0; --I)
            {
                if (Batch->Cars[I].CarId == InCarId)
                {
                    Batch->Cars.RemoveAt(I);
                    break;
                }
            }
        }
    }

    void ClearCarPendingOutputs(uint64 InCarId)
    {
        if (FCarSlot* Slot = Slots.Find(InCarId))
        {
            Slot->PendingOutputs.Reset();
        }
    }

    const TArray<TourContact::FCarFeedback>* DrainAndPeekCarOutputs(uint64 InCarId)
    {
        DrainOutputs_External();
        if (FCarSlot* Slot = Slots.Find(InCarId))
        {
            return &Slot->PendingOutputs;
        }
        return nullptr;
    }

private:
    void PopulateBarrierProxies(TArray<TourContact::FRegisteredBarrierProxy>& OutBarriers, ATourTrack* Track)
    {
        OutBarriers.Reset();
        auto AddComp = [&](UPrimitiveComponent* Comp, TourCollisionModel::ECollisionSurface Surface, bool bKnockable)
        {
            if (!IsValid(Comp)) return;
            Chaos::FSingleParticlePhysicsProxy* Proxy = Comp->BodyInstance.GetPhysicsActor();
            if (!Proxy) return;
            for (const TourContact::FRegisteredBarrierProxy& Existing : OutBarriers)
            {
                if (Existing.Proxy == Proxy) return;
            }
            TourContact::FRegisteredBarrierProxy& Entry = OutBarriers.AddDefaulted_GetRef();
            Entry.Proxy = Proxy;
            Entry.Surface = Surface;
            Entry.bKnockable = bKnockable;
        };

        if (IsValid(Track))
        {
            AddComp(Track->GetGuardrails(), TourCollisionModel::ECollisionSurface::ArmcoBarrier, false);
            AddComp(Track->GetTrackStructures(), TourCollisionModel::ECollisionSurface::ConcreteWall, false);
            AddComp(Track->GetTyreBarriers(), TourCollisionModel::ECollisionSurface::TyreBarrier, false);
            AddComp(Track->GetTyreStackCollision(), TourCollisionModel::ECollisionSurface::TyreBarrier, false);
            for (UPrimitiveComponent* Prop : Track->GetKnockableProps())
            {
                AddComp(Prop, TourCollisionModel::ECollisionSurface::Unknown, true);
            }
        }

        for (int32 I = ExtraBarrierComponents.Num() - 1; I >= 0; --I)
        {
            UPrimitiveComponent* Comp = ExtraBarrierComponents[I].Get();
            if (!IsValid(Comp))
            {
                ExtraBarrierComponents.RemoveAtSwap(I);
                continue;
            }
            if (TourTrackCollision::IsKnockableProp(Comp))
            {
                AddComp(Comp, TourCollisionModel::ECollisionSurface::Unknown, true);
            }
            else if (TourTrackCollision::IsTyreBarrier(Comp))
            {
                AddComp(Comp, TourCollisionModel::ECollisionSurface::TyreBarrier, false);
            }
            else if (TourTrackCollision::IsConcreteBarrier(Comp))
            {
                AddComp(Comp, TourCollisionModel::ECollisionSurface::ConcreteWall, false);
            }
            else if (TourTrackCollision::IsSolidBarrier(Comp))
            {
                AddComp(Comp, TourCollisionModel::ECollisionSurface::ArmcoBarrier, false);
            }
        }
    }

    void DrainOutputs_External()
    {
        if (!BatchCallback) return;
        while (auto BatchFrame = BatchCallback->PopFutureOutputData_External())
        {
            LastBatchWallUs = BatchFrame->BatchWallUs;
            LastBatchCars = BatchFrame->NumCars;
            for (TourContact::FCarFeedback& CarFrame : BatchFrame->Cars)
            {
                if (FCarSlot* Slot = Slots.Find(CarFrame.CarId))
                {
                    Slot->PendingOutputs.Add(MoveTemp(CarFrame));
                }
            }
        }
    }

    void ShutdownCallback()
    {
        if (!BatchCallback) return;
        UWorld* LiveWorld = World.Get();
        FPhysScene* Scene = LiveWorld ? LiveWorld->GetPhysicsScene() : nullptr;
        Chaos::FPhysicsSolver* LiveSolver = Scene ? Scene->GetSolver() : nullptr;
        if (LiveSolver && LiveSolver == Solver)
        {
            LiveSolver->UnregisterAndFreeSimCallbackObject_External(BatchCallback);
        }
        BatchCallback = nullptr;
        LastSubmittedInput = nullptr;
    }

    void RemoveFromRegistry()
    {
        if (!Solver) return;
        FScopeLock Lock(&RegistryMutex);
        if (const TWeakPtr<FTourContactSimManager>* Existing = ManagersBySolver.Find(Solver))
        {
            if (Existing->HasSameObject(this) || !Existing->IsValid())
            {
                ManagersBySolver.Remove(Solver);
            }
        }
        Solver = nullptr;
    }

    TWeakObjectPtr<UWorld> World;
    Chaos::FPhysicsSolver* Solver = nullptr;
    FTourContactBatchCallback* BatchCallback = nullptr;
    TourContact::FBatchInput* LastSubmittedInput = nullptr;
    TArray<TWeakObjectPtr<UPrimitiveComponent>> ExtraBarrierComponents;
    FDelegateHandle WorldTearDownHandle;
    TMap<uint64, FCarSlot> Slots;
    uint64 NextCarId = 0;
    double LastBatchWallUs = 0.0;
    int32 LastBatchCars = 0;

    static FCriticalSection RegistryMutex;
    static TMap<Chaos::FPhysicsSolver*, TWeakPtr<FTourContactSimManager>> ManagersBySolver;
};

FCriticalSection FTourContactSimManager::RegistryMutex;
TMap<Chaos::FPhysicsSolver*, TWeakPtr<FTourContactSimManager>> FTourContactSimManager::ManagersBySolver;

namespace TourContactSim
{
FBatchStats GetBatchStats()
{
    return FTourContactSimManager::CollectStats();
}

TSharedPtr<const ::FTourTiles> CreateTilesFromFieldForTest(
    const TourContactGeometry::FTriangleField& Field,
    const TourDrive::FRoute& Route,
    const TSharedRef<const TourCircuit::FTourCircuitSurvey>& Survey,
    TSharedPtr<const TourCircuit::FGroundSurfaceGrid> SurfaceGrid,
    bool bUseReferenceLinearScan)
{
    return MakeShared<::FTourTiles>(Field, Route, Survey, MoveTemp(SurfaceGrid), bUseReferenceLinearScan);
}

TSharedPtr<const ::FTourTiles> GetOrBuildTrackTiles(ATourTrack* Track, const TourDrive::FRoute& Route)
{
    if (Track)
    {
        if (TSharedPtr<const ::FTourTiles> Cached = Track->GetCachedTiles())
        {
            return Cached;
        }
        TSharedRef<const ::FTourTiles> Built = ::FTourTiles::BuildOrLoadFromTrack(Track, Route);
        Track->SetCachedTiles(Built);
        return Built;
    }
    return ::FTourTiles::BuildOrLoadFromTrack(nullptr, Route);
}

bool CompareTilesBitIdenticalForTest(const ::FTourTiles& A, const ::FTourTiles& B, FString& OutDiff)
{
    if (A.Field.Faces.Num() != B.Field.Faces.Num())
    {
        OutDiff = FString::Printf(TEXT("Face count mismatch: %d vs %d"), A.Field.Faces.Num(), B.Field.Faces.Num());
        return false;
    }
    if (A.Field.Cells.Num() != B.Field.Cells.Num())
    {
        OutDiff = FString::Printf(TEXT("Cell count mismatch: %d vs %d"), A.Field.Cells.Num(), B.Field.Cells.Num());
        return false;
    }
    if (A.FastSafeCellCount != B.FastSafeCellCount || A.AsphaltCellFaceRefs != B.AsphaltCellFaceRefs ||
        A.AsphaltCells.Num() != B.AsphaltCells.Num() || A.MultiDeckCells.Num() != B.MultiDeckCells.Num())
    {
        OutDiff = FString::Printf(TEXT("Asphalt stats mismatch: fastSafe=%d/%d refs=%d/%d map=%d/%d multiDeck=%d/%d"),
            A.FastSafeCellCount, B.FastSafeCellCount, A.AsphaltCellFaceRefs, B.AsphaltCellFaceRefs,
            A.AsphaltCells.Num(), B.AsphaltCells.Num(), A.MultiDeckCells.Num(), B.MultiDeckCells.Num());
        return false;
    }
    for (int32 I = 0; I < A.Field.Faces.Num(); ++I)
    {
        const auto& FA = A.Field.Faces[I];
        const auto& FB = B.Field.Faces[I];
        if (FA.A != FB.A || FA.AB != FB.AB || FA.AC != FB.AC || FA.Inv != FB.Inv || FA.MinZCm != FB.MinZCm ||
            FA.MinXY != FB.MinXY || FA.MaxXY != FB.MaxXY || FA.Normal != FB.Normal || FA.bSteep != FB.bSteep)
        {
            OutDiff = FString::Printf(TEXT("Face %d bit mismatch"), I);
            return false;
        }
    }
    for (const FIntPoint& Key : A.MultiDeckCells)
    {
        if (!B.MultiDeckCells.Contains(Key))
        {
            OutDiff = FString::Printf(TEXT("Missing MultiDeckCell (%d,%d)"), Key.X, Key.Y);
            return false;
        }
    }
    for (const auto& Pair : A.AsphaltCells)
    {
        const ::FTourTiles::FAsphaltCell* Other = B.AsphaltCells.Find(Pair.Key);
        if (!Other)
        {
            OutDiff = FString::Printf(TEXT("Missing AsphaltCell (%d,%d)"), Pair.Key.X, Pair.Key.Y);
            return false;
        }
        if (Pair.Value.bFastSafe != Other->bFastSafe || Pair.Value.FaceIndices != Other->FaceIndices)
        {
            OutDiff = FString::Printf(TEXT("AsphaltCell (%d,%d) mismatch: safe=%d/%d faces=%d/%d"),
                Pair.Key.X, Pair.Key.Y, int32(Pair.Value.bFastSafe), int32(Other->bFastSafe),
                Pair.Value.FaceIndices.Num(), Other->FaceIndices.Num());
            return false;
        }
    }
    return true;
}

bool SaveTilesToCacheForTest(const ::FTourTiles& Tiles, const FString& FileName, uint64 BuilderHash)
{
    TArray<uint8> Bytes;
    if (!Tiles.SerializeToBytes(Bytes)) return false;
    return TourTrackCache::SaveCacheBlob(FileName, TourTrackCache::ECacheKind::TourTiles, BuilderHash, Bytes);
}

TSharedPtr<const ::FTourTiles> LoadTilesFromCacheForTest(
    const FString& FileName, uint64 BuilderHash,
    const TourDrive::FRoute& Route,
    const TSharedRef<const TourCircuit::FTourCircuitSurvey>& Survey,
    TSharedPtr<const TourCircuit::FGroundSurfaceGrid> SurfaceGrid)
{
    TArray<uint8> Bytes;
    if (!TourTrackCache::LoadCacheBlob(FileName, TourTrackCache::ECacheKind::TourTiles, BuilderHash, Bytes))
    {
        return nullptr;
    }
    TSharedRef<::FTourTiles> Loaded = MakeShared<::FTourTiles>(Route, Survey, MoveTemp(SurfaceGrid));
    if (!Loaded->DeserializeFromBytes(Bytes))
    {
        return nullptr;
    }
    return Loaded;
}

void QueryTilesFootprintForTest(
    const ::FTourTiles& Tiles,
    const FVector& CenterM,
    const FVector& LongAxis,
    const FVector& LatAxis,
    double HalfLengthM,
    double HalfWidthM,
    int32 Edge,
    bool bAllowFastPath,
    TourContactGeometry::FFootprint& Out,
    bool* bOutUsedFastPath)
{
    Tiles.QueryFootprintEx(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, Edge,
        bAllowFastPath, Out, bOutUsedFastPath);
}

void QueryTilesFootprintWithWetnessForTest(
    const ::FTourTiles& Tiles,
    const FVector& CenterM,
    const FVector& LongAxis,
    const FVector& LatAxis,
    double HalfLengthM,
    double HalfWidthM,
    int32 Edge,
    bool bAllowFastPath,
    const TourWetness::FTourWetnessSnapshot* WetnessSnapshot,
    TourContactGeometry::FFootprint& Out,
    TourBrakeSurface::FSubstepWetContact& OutWet,
    bool* bOutUsedFastPath)
{
    Tiles.QueryFootprintEx(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, Edge,
        bAllowFastPath, Out, bOutUsedFastPath, WetnessSnapshot, &OutWet);
}

void GetTilesAsphaltStatsForTest(
    const ::FTourTiles& Tiles,
    int32& OutTotalCells,
    int32& OutFastSafeCells,
    int32& OutTotalFaces,
    int32& OutAsphaltCellFaceRefs)
{
    OutTotalCells = Tiles.Field.Cells.Num();
    OutFastSafeCells = Tiles.FastSafeCellCount;
    OutTotalFaces = Tiles.Field.Faces.Num();
    OutAsphaltCellFaceRefs = Tiles.AsphaltCellFaceRefs;
}

int32 GetTilesMultiDeckCellCountForTest(const ::FTourTiles& Tiles)
{
    return Tiles.MultiDeckCells.Num();
}
} // namespace TourContactSim

#if WITH_DEV_AUTOMATION_TESTS
ATourDriver* FTourContactSim::SpawnTestDriverForTest(UWorld* World, ATourTrack* Track,
    const TourDrive::FRoute& Route, const FTransform& SlotTx, const FVector& InitialVelCm)
{
    if (!World) return nullptr;
    const TourVehicleRegistry::FVehicleEntry& Gt3Entry =
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
    const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(Gt3Entry);

    ATourDriver* Driver = World->SpawnActorDeferred<ATourDriver>(ATourDriver::StaticClass(), SlotTx, nullptr, nullptr,
        ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (!Driver) return nullptr;
    Driver->bParticipantCar = true;
    Driver->FinishSpawning(SlotTx);
    Driver->SetActorTickEnabled(false);

    Driver->Circuit = Track;
    Driver->Route = Route;
    Driver->bUltra = true;
    Driver->bGT3 = true;
    Driver->TireState = TourUltra::FVehicleState();
    Driver->TireState.ApplyProfile(Gt3Prof);
    Driver->TireState.bContactFootprint = true;
    Driver->TireState.bRoadRoughnessActive = true;
    Driver->TireState.bUnsprungDynamics = true;
    Driver->TireState.bUseTireMF62 = true;
    Driver->TireState.bSteeringActive = true;
    Driver->TireState.bSurfaceActive = true;
    Driver->TireState.bAeroGT = true;
    Driver->Battery = TourUltra::FBattery();
    Driver->Powertrain = TourUltra::FOutput();

    ATourCarBody* Body = World->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SlotTx, Driver);
    if (Body)
    {
        Body->SetRequestedVehicle(&Gt3Entry);
        Body->FinishSpawning(SlotTx);
        Body->AttachToActor(Driver, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
        Driver->Body = Body;
    }

    Driver->Chassis->SetBoxExtent(Gt3Entry.CollisionExtentCm, false);
    Driver->Chassis->SetCollisionEnabled(ECollisionEnabled::PhysicsOnly);
    Driver->Chassis->SetCollisionResponseToAllChannels(ECR_Ignore);
    Driver->Chassis->SetMassOverrideInKg(NAME_None, Gt3Prof.MassKg);
    Driver->Chassis->SetLinearDamping(0.f);
    Driver->Chassis->SetAngularDamping(0.f);
    Driver->Chassis->BodyInstance.InertiaTensorScale =
        TourVehicle::FSuspensionSpec::ForVehicle(Gt3Entry.Model).InertiaTensorScale;
    Driver->Chassis->BodyInstance.UpdateMassProperties();

    Driver->SetActorLocationAndRotation(SlotTx.GetLocation(), SlotTx.GetRotation().Rotator(),
        false, nullptr, ETeleportType::TeleportPhysics);
    Driver->Chassis->SetPhysicsLinearVelocity(InitialVelCm);
    Driver->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    return Driver;
}

ATourDriver* FTourContactSim::SpawnCollisionTestDriverForTest(UWorld* World, ATourTrack* Track,
    const TourDrive::FRoute& Route, ETourVehicleId VehicleId, const FTransform& SlotTx, const FVector& InitialVelCm)
{
    if (!World) return nullptr;
    const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::ByKind(VehicleId);
    const TourUltra::FVehicleProfile Prof = TourVehicleRegistry::MakeProfile(Entry);

    ATourDriver* Driver = World->SpawnActorDeferred<ATourDriver>(ATourDriver::StaticClass(), SlotTx, nullptr, nullptr,
        ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (!Driver) return nullptr;
    Driver->bParticipantCar = true;
    Driver->FinishSpawning(SlotTx);
    Driver->SetActorTickEnabled(false);

    Driver->Circuit = Track;
    Driver->Route = Route;
    Driver->ActiveCar = &Entry;
    Driver->bUltra = true;
    Driver->bGT3 = Entry.bGT3();
    Driver->TireState = TourUltra::FVehicleState();
    Driver->TireState.ApplyProfile(Prof);
    Driver->TireState.bContactFootprint = true;
    Driver->TireState.bRoadRoughnessActive = true;
    Driver->TireState.bUnsprungDynamics = true;
    Driver->TireState.bUseTireMF62 = true;
    Driver->TireState.bSteeringActive = true;
    Driver->TireState.bSurfaceActive = true;
    Driver->TireState.bAeroGT = Entry.bGT3();
    Driver->Battery = TourUltra::FBattery();
    Driver->Powertrain = TourUltra::FOutput();

    ATourCarBody* Body = World->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SlotTx, Driver);
    if (Body)
    {
        Body->SetRequestedVehicle(&Entry);
        Body->FinishSpawning(SlotTx);
        Body->AttachToActor(Driver, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
        Driver->Body = Body;
    }

    Driver->ConfigureChassisCollider(Entry);
    Driver->Chassis->SetMassOverrideInKg(NAME_None, Prof.MassKg);
    Driver->Chassis->SetLinearDamping(0.f);
    Driver->Chassis->SetAngularDamping(0.f);
    Driver->Chassis->SetNotifyRigidBodyCollision(true);
    Driver->Chassis->BodyInstance.UpdateMassProperties();

    Driver->SetActorLocationAndRotation(SlotTx.GetLocation(), SlotTx.GetRotation().Rotator(),
        false, nullptr, ETeleportType::TeleportPhysics);
    Driver->Chassis->SetPhysicsLinearVelocity(InitialVelCm);
    Driver->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    return Driver;
}

void FTourContactSim::RegisterTestBarrierComponentForTest(UWorld* World, UPrimitiveComponent* Component)
{
    if (!World || !Component) return;
    FPhysScene* PhysScene = World->GetPhysicsScene();
    Chaos::FPhysicsSolver* Solver = PhysScene ? PhysScene->GetSolver() : nullptr;
    if (TSharedPtr<FTourContactSimManager> Mgr = FTourContactSimManager::FindOrCreate(World, Solver))
    {
        Mgr->RegisterExtraBarrierComponent(Component);
    }
}

void FTourContactSim::UnregisterTestBarrierComponentForTest(UWorld* World, UPrimitiveComponent* Component)
{
    if (!World || !Component) return;
    if (TSharedPtr<FTourContactSimManager> Mgr = FTourContactSimManager::FindExisting(World))
    {
        Mgr->UnregisterExtraBarrierComponent(Component);
    }
}

void FTourContactSim::TeleportTestDriverForTest(ATourDriver* Driver, const FTransform& SlotTx, const FVector& VelCm)
{
    if (!Driver || !Driver->Chassis) return;
    Driver->SetActorLocationAndRotation(SlotTx.GetLocation(), SlotTx.GetRotation().Rotator(),
        false, nullptr, ETeleportType::TeleportPhysics);
    Driver->LastRoadEdge = INDEX_NONE;
    Driver->Chassis->SetPhysicsLinearVelocity(VelCm);
    Driver->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
}

void FTourContactSim::GetTestDriverMotionForTest(const ATourDriver* Driver, FVector& OutPosCm, FVector& OutVelCm,
    FVector& OutAngVelRad, FQuat& OutRot)
{
    if (!Driver || !Driver->Chassis)
    {
        OutPosCm = OutVelCm = OutAngVelRad = FVector::ZeroVector;
        OutRot = FQuat::Identity;
        return;
    }
    OutPosCm = Driver->GetActorLocation();
    OutVelCm = Driver->Chassis->GetPhysicsLinearVelocity();
    OutAngVelRad = Driver->Chassis->GetPhysicsAngularVelocityInRadians();
    OutRot = Driver->GetActorQuat();
}

void FTourContactSim::DestroyTestDriverForTest(ATourDriver* Driver)
{
    if (!Driver || Driver->IsActorBeingDestroyed()) return;
    if (Driver->Body && !Driver->Body->IsActorBeingDestroyed())
    {
        Driver->Body->Destroy();
        Driver->Body = nullptr;
    }
    Driver->Destroy();
}
#endif

FTourContactSim::FTourContactSim(ATourDriver& Driver, TSharedPtr<const FTourTiles> SharedTiles)
    : Car(Driver), FfbChannel(MakeShared<FTourFfbChannel>())
{
    // Optional inner-rate override for loop benchmarks (default 1/960 s).
    int32 InnerHz = 960;
    if (FParse::Value(FCommandLine::Get(), TEXT("TourPhysicsInnerHz="), InnerHz))
        SolverInnerHz = FMath::Clamp(InnerHz, 120, 1920);
    Policy.MaxSubstep = 1. / double(SolverInnerHz);
    Policy.MaxSubsteps = TourContact::MaxSubsteps;
    Tiles = SharedTiles ? MoveTemp(SharedTiles) : TourContactSim::GetOrBuildTrackTiles(Car.Circuit, Car.Route);

    UWorld* World = Car.GetWorld();
    FPhysScene* PhysScene = World ? World->GetPhysicsScene() : nullptr;
    Chaos::FPhysicsSolver* Solver = PhysScene ? PhysScene->GetSolver() : nullptr;
    Manager = FTourContactSimManager::FindOrCreate(World, Solver);
    if (Manager)
    {
        CarId = Manager->RegisterCar();
    }
}

FTourContactSim::~FTourContactSim()
{
    Stop();
}

void FTourContactSim::Stop()
{
    FfbChannel->Reset();
    bActive = false;
    if (Manager && CarId != 0)
    {
        Manager->UnregisterCar(CarId);
    }
    CarId = 0;
    Manager.Reset();
}

bool FTourContactSim::Begin(bool Active, int32 Edge, const TourContact::FControls& Controls)
{
    if (!Manager || CarId == 0) return false;
    bActive = Active;
    if (!Active)
    {
        Manager->ClearCarInputForCurrentFrame(CarId);
        return false;
    }
    Car.Chassis->WakeRigidBody();
    TourContact::FCarInput Input;
    Input.CarId = CarId;
    Input.Proxy = Car.Chassis->GetBodyInstance()->GetPhysicsActor();
    if (Car.ChassisCollider && Car.ChassisCollider->GetCollisionEnabled() != ECollisionEnabled::NoCollision)
    {
        Chaos::FSingleParticlePhysicsProxy* ColProxy = Car.ChassisCollider->GetBodyInstance()->GetPhysicsActor();
        if (ColProxy && ColProxy != Input.Proxy)
        {
            Input.ColliderProxy = ColProxy;
        }
    }
    Input.Tiles = Tiles;
    Input.Edge = Edge;
    Input.Controls = Controls;
    Input.Battery = Car.Battery;
    Input.Vehicle = Car.TireState;
    Input.Policy = Policy;
    Input.Epoch = Epoch;
    Input.Gravity = Car.GetWorld()->GetGravityZ() * TourContactSimInternal::Constants::CmToM;
    Input.CgOffsetCm = TourCollisionModel::ComputePhysicalCgOffsetCm(Car.TireState.Profile.CgHeightM);
    Input.FfbChannel = FfbChannel;
    Input.FfbGain = FfbGain;
    Input.FfbDamping = FfbDamping;
    Input.FfbRoadDetailGain = FfbRoadDetailGain;
    Input.bFfbActive = bFfbActive;
    Input.bFfbInvert = bFfbInvert;
    Input.Serial = ++Serial;
    return Manager->SubmitCarInput(Input, Car.Circuit.Get());
}

void FTourContactSim::Finish(double Dt)
{
    if (!bActive || !Manager || CarId == 0) return;
    bActive = false;
    using namespace TourContact;
    const TArray<FCarFeedback>* FramesPtr = Manager->DrainAndPeekCarOutputs(CarId);
    if (!FramesPtr) return;
    const TArray<FCarFeedback>& Frames = *FramesPtr;

    int32 Count = 0, Hits[4] = {};
    double Loads[4] = {}, Radians[4] = {}, Time = 0.;
    double LedgerWeight = 0.;
    Kerb = Slip = 0.;
    bool Lost[4] = {};
    Ledger.Reset();
    LastCollisionEvent.Reset();
    Car.LastCollisionEvent.Reset();
    for (int32 I = 0; I < 4; ++I) PatchInfo[I].Reset();
    SubstepsFrame = 0;
    CallbacksLast = 0;
    CallbackDtMs = 0.;
    BatchWallMsLast = 0.;
    BatchCarsLast = 0;
    int32 SkippedStale = 0;
    bool bHaveSlipTelemetry = false;
    TourSlip::FWheelSlipVfxAudioState MergedSlip[4];
    for (const FCarFeedback& Frame : Frames)
    {
        if (Frame.Epoch != Epoch)
        {
            ++SkippedStale;
            continue;
        }
        const int32 Steps = FMath::Clamp(Frame.Substeps, 0, MaxSubsteps);
        if (Steps <= 0) continue;
        SubstepsLast = Steps;
        SubstepsFrame += Steps;
        ++CallbacksLast;
        CallbackDtMs = Frame.Seconds * TourContactSimInternal::Constants::SecToMs;
        BatchWallMsLast += Frame.BatchWallUs * TourContactSimInternal::Constants::UsToMs;
        BatchCarsLast = Frame.BatchCars;
        Count += Steps;
        Time += Frame.Seconds;
        Car.Powertrain = Frame.Result.Power;
        Car.Battery = Frame.Battery;
        Car.TireState = Frame.Vehicle;
        Car.SolverSubsteps = Steps;
        if (Frame.CollisionEvent.bValid)
        {
            LastCollisionEvent.MergeSubstep(Frame.CollisionEvent);
        }
        if (Frame.Result.SlipTelemetry.bValid)
        {
            for (int32 I = 0; I < 4; ++I)
            {
                TourSlip::MergeSubstepTelemetry(MergedSlip[I], Frame.Result.SlipTelemetry.Wheel[I], !bHaveSlipTelemetry);
            }
            bHaveSlipTelemetry = true;
        }
        InnerStepMs = Frame.SubstepH * TourContactSimInternal::Constants::SecToMs;
        bSolverClamped = Frame.bClamped;
        if (Frame.bClamped)
        {
            ++ClampedFrames;
            if (ClampedFrames <= 5 || ClampedFrames % 600 == 0)
                UE_LOG(LogTemp, Warning, TEXT("TOUR contact substep clamp frame=%.5f substeps=%d h_ms=%.4f inner_hz=%d clamped=%d"),
                    Frame.Seconds, Steps, InnerStepMs, SolverInnerHz, ClampedFrames);
        }
        if (Frame.Seconds > 0.)
        {
            Ledger.Add(Frame.Result.Ledger, Frame.Seconds);
            for (int32 I = 0; I < 4; ++I) PatchInfo[I].Add(Frame.Result.Patch[I], Frame.Seconds);
            LedgerWeight += Frame.Seconds;
        }
#if WITH_DEV_AUTOMATION_TESTS
        if (Car.GroundCheck)
            Car.GroundCheck->Outer(Frame.Seconds, Frame.Us, Frame.Invalid, Steps, Frame.Normal);
#endif
        for (int32 I = 0; I < 4; ++I)
        {
            Patches[I] = Frame.Result.Tires[I];
            Loads[I] += Frame.Loads[I] * Frame.Seconds;
            Radians[I] += Frame.Result.Rotation[I];
            for (int32 J = 0; J < Steps; ++J)
            {
                const auto& P = Frame.Samples[J][I];
                if (!P.Supported) { Lost[I] = true; continue; }
                ++Hits[I];
#if WITH_DEV_AUTOMATION_TESTS
                if (Car.GroundCheck) Car.GroundCheck->Support(I,
                    TourContactSimInternal::Constants::MToCm * P.Ground,
                    TourContactSimInternal::Constants::MToCm * P.Travel);
#endif
            }
            const auto& P = Frame.Samples[Steps - 1][I];
            Beyond[I] = P.Beyond;
            Amount[I] = 0.;
            if (P.Supported && P.Beyond > 0. && Patches[I].LoadN > 0.)
            {
                const FVector PointCm = P.Ground * TourContactSimInternal::Constants::MToCm;
                const auto Patch = Car.Route.Project3D(PointCm, Car.LastRoadEdge);
                const double Across = FVector2D::CrossProduct(Patch.Tangent, FVector2D(PointCm.X, PointCm.Y) - Patch.Point);
                const double HalfW = Tiles->Survey->Width(Patch.Edge);
                Amount[I] = Tiles->Survey->KerbRumbleAt(Patch.Along, Across, HalfW);
                Kerb = FMath::Max(Kerb, Amount[I]);
            }
        }
    }
    Manager->ClearCarPendingOutputs(CarId);
    Car.LastCollisionEvent = LastCollisionEvent;
    if (LedgerWeight > 0.)
    {
        Ledger.Scale(1. / LedgerWeight);
        for (int32 I = 0; I < 4; ++I) PatchInfo[I].Scale(1. / LedgerWeight);
    }
    if (!Count || FMath::Abs(Time - Dt) > TourContactSimInternal::Constants::StepTimeMismatchTolS)
    {
        if (!Count && SkippedStale > 0) return;
        UE_LOG(LogTemp, Warning, TEXT("TOUR contact time mismatch step=%.6f frame=%.6f samples=%d"), Time, Dt, Count);
        // Only invalidate in deterministic fixed-step benchmarks; real-time GPU/UI
        // frame hitches cap Chaos substep time < Dt and must never falsely flag LAP INVALID.
        if (Car.bRunning && (Car.bLapTest || Car.AutoLapGoal > 0))
            Car.Lap.bValid = false;
        if (!Count) return;
    }
    Contacts = 0;
    float CornerSpinSpeeds[4] = {};
    for (int32 I = 0; I < 4; ++I)
    {
        if (!Lost[I]) ++Contacts;
        Slip = FMath::Max(Slip, FMath::Abs(Patches[I].SlipAngleRad));
        Car.Spin[I] = FMath::Fmod(Car.Spin[I] + FMath::RadiansToDegrees(Radians[I]),
            TourContactSimInternal::Constants::FullCircleDeg);
        if (Car.Spin[I] < 0.f) Car.Spin[I] += TourContactSimInternal::Constants::FullCircleDegF;
        CornerSpinSpeeds[I] = float(FMath::Abs(Radians[I]) / Time);
#if WITH_DEV_AUTOMATION_TESTS
        if (Car.GroundCheck) Car.GroundCheck->StepResult(I, Count, double(Hits[I]) / Count, Loads[I] / Time);
#endif
    }
    if (bHaveSlipTelemetry)
    {
        for (int32 I = 0; I < 4; ++I)
        {
            Car.WheelSlipState[I] = MergedSlip[I];
        }
    }
    Car.Body->SetWheelSpinSpeeds(CornerSpinSpeeds);
}

void FTourContactSim::Invalidate()
{
    ++Epoch;
    FfbChannel->Reset();
    if (Manager && CarId != 0)
    {
        Manager->ClearCarPendingOutputs(CarId);
    }
    Car.TireState.bStartHoldAnchorValid = false;
    for (int32 I = 0; I < 4; ++I) Car.WheelSlipState[I] = TourSlip::FWheelSlipVfxAudioState{};
    Contacts = 4;
    Slip = Kerb = 0.;
    for (int32 I = 0; I < 4; ++I) { Beyond[I] = 0.; Amount[I] = 0.; Patches[I] = TourUltra::FContact{}; }
    SubstepsLast = 0;
    SubstepsFrame = 0;
    CallbacksLast = 0;
    CallbackDtMs = 0.;
    InnerStepMs = 0.;
    BatchWallMsLast = 0.;
    BatchCarsLast = 0;
    bSolverClamped = false;
    Ledger.Reset();
    LastCollisionEvent.Reset();
    Car.LastCollisionEvent.Reset();
    for (int32 I = 0; I < 4; ++I) PatchInfo[I].Reset();
}
