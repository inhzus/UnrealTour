#include "SpaCircuitBuilder.h"
#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "TourTrack.h"
#include "TourTrackCache.h"
#include "TourTrackSceneryCommon.h"
#include "TourTrackWetness.h"
#include "Async/ParallelFor.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "TextureResource.h"

namespace TourCircuit
{
namespace
{
static constexpr FSurveyRow3D SpaSurveyRows[] = {
#include "SpaSurvey.inl"
};
static_assert(UE_ARRAY_COUNT(SpaSurveyRows) == SpaSamples, "SpaSurvey.inl sample count mismatch");

struct FSpaCornerDef
{
    const TCHAR* Name;
    double EntryM;
    double ExitM;
    int32 Sign; // +1 right, -1 left
    double MinRadiusM;
    bool bHasInnerKerb;
    bool bHasOuterKerb;
};

static constexpr FSpaCornerDef SpaCornerDefs[] = {
    {TEXT("LaSource"),        235.0,  345.0, +1,  18.0, true, true},
    {TEXT("EauRouge"),        782.0,  848.0, -1,  95.0, true, true},
    {TEXT("Raidillon"),       852.0,  962.0, +1, 100.0, true, true},
    {TEXT("RaidillonExit"),   968.0, 1085.0, -1, 130.0, true, true},
    {TEXT("LesCombes1"),     2175.0, 2260.0, +1,  38.0, true, true},
    {TEXT("LesCombes2"),     2275.0, 2360.0, -1,  42.0, true, true},
    {TEXT("Malmedy"),        2400.0, 2520.0, +1,  65.0, true, true},
    {TEXT("Bruxelles"),      2790.0, 2970.0, +1,  36.0, true, true},
    {TEXT("SpeakersCorner"), 3125.0, 3245.0, -1,  50.0, true, true},
    {TEXT("Pouhon1"),        3605.0, 3740.0, -1,  90.0, true, true},
    {TEXT("Pouhon2"),        3750.0, 3895.0, -1,  90.0, true, true},
    {TEXT("Fagnes1"),        4290.0, 4388.0, +1,  45.0, true, true},
    {TEXT("Fagnes2"),        4402.0, 4515.0, -1,  52.0, true, true},
    {TEXT("Campus"),         4758.0, 4875.0, +1,  42.0, true, true},
    {TEXT("Stavelot2"),      4940.0, 5120.0, +1,  80.0, true, true},
    {TEXT("Blanchimont1"),   5688.0, 5862.0, -1, 200.0, true, true},
    {TEXT("Blanchimont2"),   5948.0, 6160.0, -1, 165.0, true, true},
    {TEXT("BusStop1"),       6620.0, 6686.0, +1,  22.0, true, true},
    {TEXT("BusStop2"),       6694.0, 6762.0, -1,  24.0, true, true},
};

// FIA outer tyre walls & gravel traps at every high-speed and heavy-braking Spa corner.
static constexpr FSpaTyreZoneDef SpaTyreZones[] = {
    { 225.0,  375.0, -1, true },  // T1 La Source outer (left)
    { 765.0,  860.0, +1, false},  // T2 Eau Rouge outer (right)
    { 855.0, 1020.0, -1, true },  // T3 Raidillon outer (left, 2022 runoff expansion)
    {2140.0, 2320.0, -1, true },  // T5 Les Combes heavy braking outer (left)
    {2390.0, 2550.0, -1, true },  // T7 Malmedy outer (left)
    {2750.0, 3020.0, -1, true },  // T8 Bruxelles / Rivage outer (left deep gravel)
    {3100.0, 3280.0, +1, true },  // T9 Speaker's Corner outer (right)
    {3570.0, 3950.0, +1, true },  // T10-T11 Pouhon huge outer runoff + gravel (right)
    {4260.0, 4410.0, -1, true },  // T12 Fagnes 1 outer (left)
    {4405.0, 4555.0, +1, false},  // T13 Fagnes 2 outer (right)
    {4730.0, 5170.0, -1, true },  // T14-T15 Campus & Stavelot 2 outer (left gravel)
    {5660.0, 6220.0, +1, true },  // T16-T17 Blanchimont 1 & 2 high-speed outer (right)
    {6585.0, 6710.0, -1, false},  // T18 Bus Stop braking outer (left)
    {6695.0, 6810.0, +1, false},  // T19 Bus Stop exit outer (right)
};

double EnvelopeWrap(double D, double LengthCm, double Start, double End, double Blend)
{
    double Best = 0.0;
    for (double Shift : {-LengthCm, 0.0, LengthCm})
    {
        const double S = D + Shift;
        const double E = FMath::SmoothStep(Start - Blend, Start, S) *
            (1.0 - FMath::SmoothStep(End, End + Blend, S));
        Best = FMath::Max(Best, E);
    }
    return Best;
}

// Track 1.0: Delegate FIA 49.5 mm corrugated kerb profile to unified TourTrackSceneryCommon (bit-exact physical height).
double SpaKerbBaseHeightCm(double AcrossCm) { return EvalFiaKerbBaseHeightCm(AcrossCm); }
double SpaKerbWave(double SubFrac) { return EvalFiaKerbSawtoothWave(SubFrac); }
double SpaKerbHeightCm(double AcrossCm, double KerbEnv, double SubFrac, double HeightScale = 1.0)
{
    return EvalFiaKerbHeightCm(AcrossCm, KerbEnv, SubFrac, HeightScale);
}

bool LoadTerrainFallbackBin(const FString& Path, FElevationFallbackGrid& OutGrid)
{
    TArray<uint8> Bytes;
    if (!FFileHelper::LoadFileToArray(Bytes, *Path) || Bytes.Num() < 40)
        return false;

    if (Bytes[0] != 'S' || Bytes[1] != 'T' || Bytes[2] != 'F' || Bytes[3] != 'B')
        return false;

    uint32 Version = 0;
    double MinXCm = 0.0, MinYCm = 0.0, CellCm = 800.0;
    uint32 NX = 0, NY = 0;
    FMemory::Memcpy(&Version, Bytes.GetData() + 4, 4);
    FMemory::Memcpy(&MinXCm, Bytes.GetData() + 8, 8);
    FMemory::Memcpy(&MinYCm, Bytes.GetData() + 16, 8);
    FMemory::Memcpy(&CellCm, Bytes.GetData() + 24, 8);
    FMemory::Memcpy(&NX, Bytes.GetData() + 32, 4);
    FMemory::Memcpy(&NY, Bytes.GetData() + 36, 4);

    if (Version != 1 || NX < 2 || NY < 2 || CellCm <= 1.0)
        return false;
    const int64 ExpectedPayload = int64(NX) * int64(NY) * int64(sizeof(float));
    if (Bytes.Num() != 40 + ExpectedPayload)
        return false;

    OutGrid.CellCm = CellCm;
    OutGrid.NX = int32(NX);
    OutGrid.NY = int32(NY);
    OutGrid.BoundsCm = FBox2D(
        FVector2D(MinXCm, MinYCm),
        FVector2D(MinXCm + double(NX - 1) * CellCm, MinYCm + double(NY - 1) * CellCm));
    OutGrid.HeightsCm.SetNumUninitialized(int32(NX * NY));
    FMemory::Memcpy(OutGrid.HeightsCm.GetData(), Bytes.GetData() + 40, ExpectedPayload);
    return true;
}

void SynthesizeFallbackGridFromSurvey(const FTourCircuitSurvey& Survey, FElevationFallbackGrid& OutGrid)
{
    const double PadCm = 40000.0;
    const double CellCm = 1600.0;
    const double MinX = FMath::FloorToDouble((Survey.BoundsCm.Min.X - PadCm) / CellCm) * CellCm;
    const double MaxX = FMath::CeilToDouble((Survey.BoundsCm.Max.X + PadCm) / CellCm) * CellCm;
    const double MinY = FMath::FloorToDouble((Survey.BoundsCm.Min.Y - PadCm) / CellCm) * CellCm;
    const double MaxY = FMath::CeilToDouble((Survey.BoundsCm.Max.Y + PadCm) / CellCm) * CellCm;
    OutGrid.CellCm = CellCm;
    OutGrid.NX = FMath::CeilToInt((MaxX - MinX) / CellCm) + 1;
    OutGrid.NY = FMath::CeilToInt((MaxY - MinY) / CellCm) + 1;
    OutGrid.BoundsCm = FBox2D(
        FVector2D(MinX, MinY),
        FVector2D(MinX + double(OutGrid.NX - 1) * CellCm, MinY + double(OutGrid.NY - 1) * CellCm));
    OutGrid.HeightsCm.SetNumUninitialized(OutGrid.NX * OutGrid.NY);

    const int32 N = Survey.NumSamples();
    for (int32 Iy = 0; Iy < OutGrid.NY; ++Iy)
    {
        const double Y = MinY + Iy * CellCm;
        for (int32 Ix = 0; Ix < OutGrid.NX; ++Ix)
        {
            const double X = MinX + Ix * CellCm;
            double BestD2 = TNumericLimits<double>::Max();
            double BestZ = 0.0;
            for (int32 K = 0; K < N; K += 4)
            {
                const FVector& P = Survey.Line[K];
                const double D2 = FMath::Square(X - P.X) + FMath::Square(Y - P.Y);
                if (D2 < BestD2)
                {
                    BestD2 = D2;
                    BestZ = P.Z;
                }
            }
            OutGrid.HeightsCm[Iy * OutGrid.NX + Ix] = float(BestZ - 5.0);
        }
    }
}

void AppendRotatedBox(FBatch& Batch, const FTransform& LocalFrame, const FVector& LocalCenter,
                      const FVector& Size, const FLinearColor& Color)
{
    Batch.TransformedBox(LocalFrame, LocalCenter, Size, Color);
}

void AppendWallStrip(FBatch& Batch, const TArray<FVector>& InnerBot, const TArray<FVector>& InnerTop,
                     const TArray<FVector>& OuterTop, const TArray<FVector>& OuterBot,
                     const FLinearColor& FaceColor, const FLinearColor& TopColor,
                     bool bClosedLoop, bool bAlternateRedWhite = false)
{
    const int32 N = InnerBot.Num();
    if (N < 2) return;
    const int32 SegCount = bClosedLoop ? N : (N - 1);

    auto AddQuadUV = [&](const FVector& P0, const FVector& P1, const FVector& P2, const FVector& P3,
                         const FLinearColor& Col, double U0, double U1, double V0, double V1)
    {
        Batch.Quad(P0, P1, P2, P3, Col);
        Batch.UVs.Emplace(U0, V0);
        Batch.UVs.Emplace(U1, V0);
        Batch.UVs.Emplace(U1, V1);
        Batch.UVs.Emplace(U0, V1);
    };

    for (int32 I = 0; I < SegCount; ++I)
    {
        const int32 J = (I + 1) % N;
        const FLinearColor Col = bAlternateRedWhite
            ? (((I / 2) % 2 == 0) ? TrackPalette::SpaBarrierStripeRed : TrackPalette::SpaBarrierStripeWhite)
            : FaceColor;
        const double U0 = double(I) * 0.5;
        const double U1 = double(I + 1) * 0.5;
        // Track-facing inner face (outward normal pointing toward track)
        AddQuadUV(InnerBot[I], InnerBot[J], InnerTop[J], InnerTop[I], Col, U0, U1, 0.0, 1.0);
        // Top cap
        AddQuadUV(InnerTop[I], InnerTop[J], OuterTop[J], OuterTop[I], TopColor, U0, U1, 0.0, 0.4);
        // Back face
        AddQuadUV(OuterTop[I], OuterTop[J], OuterBot[J], OuterBot[I], FaceColor * 0.72f, U0, U1, 0.0, 1.0);
        // Bottom cap (watertight solid volume)
        AddQuadUV(OuterBot[I], OuterBot[J], InnerBot[J], InnerBot[I], FaceColor * 0.5f, U0, U1, 0.0, 0.4);
    }
    if (!bClosedLoop)
    {
        // End caps for open segments (tyre barriers / pit walls)
        AddQuadUV(OuterBot[0], InnerBot[0], InnerTop[0], OuterTop[0], FaceColor * 0.8f, 0.0, 0.5, 0.0, 1.0);
        const int32 L = N - 1;
        AddQuadUV(InnerBot[L], OuterBot[L], OuterTop[L], InnerTop[L], FaceColor * 0.8f, 0.0, 0.5, 0.0, 1.0);
    }
}
} // namespace

double SpaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm)
{
    const int32 W = Survey.WrapIndex(Row);
    const double HalfW = Survey.HalfWidthsCm[W];
    const double Camber = Survey.CamberRad[W];
    const double ClampedY = FMath::Clamp(LateralCm, -(HalfW + 215.0), HalfW + 215.0);
    const double BankZ = -ClampedY * FMath::Tan(Camber);
    const double Norm = HalfW > 1e-3 ? FMath::Abs(LateralCm) / HalfW : 1.0;
    const double CrownZ = RoadCrownCm(Norm, Camber);
    return Survey.Line[W].Z + BankZ + CrownZ;
}

FVector SpaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm, double ExtraUpCm)
{
    const int32 W = Survey.WrapIndex(Row);
    const FVector Fwd2D = Survey.Along2D(W);
    const FVector FlatRight(-Fwd2D.Y, Fwd2D.X, 0.0);
    const FVector Base = Survey.Line[W] + FlatRight * LateralCm;
    const double SurfZ = SpaRoadSurfaceZCm(Survey, W, LateralCm);
    const FVector RoadN = Survey.RoadUp(W);
    return FVector(Base.X, Base.Y, SurfZ) + RoadN * ExtraUpCm;
}

TSharedRef<const FTourCircuitSurvey> BuildSpaSurvey()
{
    TSharedRef<FTourCircuitSurvey> Out = MakeShared<FTourCircuitSurvey>();
    TArray<FSurveyRow3D> Rows;
    Rows.Append(SpaSurveyRows, SpaSamples);

    // Pre-build centerline so we can measure exact curvature-based SignedAngleRad for each corner.
    Out->BuildFromRows(Rows, {});

    TArray<FBendSpec> Bends;
    Bends.Reserve(UE_ARRAY_COUNT(SpaCornerDefs));
    const double Spacing = Out->SpacingCm;
    for (const FSpaCornerDef& C : SpaCornerDefs)
    {
        const int32 I0 = Out->SampleIndex(C.EntryM * 100.0);
        const int32 I1 = Out->SampleIndex(C.ExitM * 100.0);
        double MaxCurv = 0.0;
        for (int32 I = I0; I <= I1; ++I)
        {
            const double K = (Out->Along2D(I + 4) - Out->Along2D(I - 4)).Size() / (8.0 * Spacing);
            MaxCurv = FMath::Max(MaxCurv, K);
        }
        FBendSpec Spec;
        Spec.Name = FName(C.Name);
        Spec.EntryCm = C.EntryM * 100.0;
        Spec.ExitCm = C.ExitM * 100.0;
        Spec.SignedAngleRad = double(C.Sign) * MaxCurv * (Spec.ExitCm - Spec.EntryCm);
        Spec.MinRadiusM = C.MinRadiusM;
        Spec.bHasInnerKerb = C.bHasInnerKerb;
        Spec.bHasOuterKerb = C.bHasOuterKerb;
        Bends.Add(Spec);
    }

    Out->Bends = MoveTemp(Bends);
    Out->NominalHalfWidthCm = 650.0; // 13.0 m average width
    Out->FieldHeightCm = -5.0;
    Out->bHasFlatFallbackGround = false;
    Out->OutOfWorldDropMarginCm = 600.0;

    // Classic Spa-Francorchamps Red-Yellow FIA Kerbs
    Out->KerbStyle.WidthCm = 103.0;
    Out->KerbStyle.PeakHeightCm = 4.95;
    Out->KerbStyle.RibPitchCm = 66.7;
    Out->KerbStyle.InnerLipCm = 14.0;
    Out->KerbStyle.PrimaryColor = TrackPalette::SpaKerbRed;
    Out->KerbStyle.SecondaryColor = TrackPalette::SpaKerbYellow;
    Out->KerbStyle.AntiCutColor = TrackPalette::SpaAstroturf;
    Out->KerbStyle.bUseAntiCutAstro = true;

    // Authoritative Spa-Francorchamps FIA standing-start painted grid box specification
    // (shared 1:1 by SpaCircuitBuilder painted markings and TourRaceSession / ATourDriver spawns).
    Out->StartingGrid.MaxBoxes = 20;
    Out->StartingGrid.FirstBoxStationCm = -1200.0;
    Out->StartingGrid.LongitudinalStepCm = 800.0;
    Out->StartingGrid.LateralOffsetCm = 330.0;
    Out->StartingGrid.PoleSide = -1;
    Out->StartingGrid.BoxWidthCm = 260.0;
    Out->StartingGrid.LineThicknessCm = 12.0;
    Out->StartingGrid.SideArmLengthCm = 180.0;
    Out->StartingGrid.FrontClearanceCm = 14.0;

    // Authoritative FIA Spa-Francorchamps data-driven drainage, runoff & Ardennes canopy zones:
    // Eau Rouge valley/camber inversion, Raidillon steep runoff, Kemmel flat-camber straight,
    // Stavelot valley basin, and Blanchimont high-speed inner-left (-2.5 deg) gutter.
    Out->DrainageZones = {
        {  750.0,  890.0, 0.12f, 0.88f, 0.46f, 8.2f, 0.82f }, // Eau Rouge valley & camber inversion
        {  890.0, 1080.0, 0.00f, 1.00f, 1.45f, 0.8f, 0.92f }, // Raidillon +16.79% steep downhill runoff
        { 1080.0, 2050.0, 0.15f, 0.85f, 0.80f, 3.8f, 0.78f }, // Kemmel Straight
        { 4800.0, 5150.0, 0.18f, 0.85f, 0.60f, 6.2f, 0.75f }, // Stavelot valley basin
        { 5800.0, 6250.0, 0.05f, 0.48f, 0.55f, 6.6f, 0.80f }, // Blanchimont inner-left drain
    };

    // Audio 1.3 read-only 1D AcousticZones: La Source pit wall/grandstand, Eau Rouge valley bowl & Ardennes forest corridors.
    Out->AcousticZones = {
        { 6800.0, 7004.0, EAcousticZoneKind::ConcretePitWall,   +1, 0.12f, 10.0f, 2.6f, 0.050f, 0.120f }, // Bus Stop exit / F1 pit straight south
        {    0.0,  310.0, EAcousticZoneKind::Grandstand,        -1, 0.12f,  9.5f, 0.0f, 0.055f, 0.125f }, // La Source covered grandstands & pit wall
        {  680.0,  960.0, EAcousticZoneKind::TightBarrierCanyon, 0, 0.14f,  8.5f, 0.0f, 0.050f, 0.130f }, // Eau Rouge / Raidillon valley acoustic bowl
        { 1120.0, 2060.0, EAcousticZoneKind::ForestCorridor,     0, 0.09f,  0.0f, 0.0f, 0.080f, 0.150f }, // Kemmel Straight Ardennes forest corridor
        { 4740.0, 5220.0, EAcousticZoneKind::ForestCorridor,     0, 0.09f,  0.0f, 0.0f, 0.080f, 0.150f }, // Stavelot woodland corridor
        { 5780.0, 6340.0, EAcousticZoneKind::ForestCorridor,     0, 0.09f,  0.0f, 0.0f, 0.080f, 0.150f }, // Blanchimont Ardennes forest corridor
    };

    const FString FallbackPath = FPaths::ProjectContentDir() / TEXT("Spa") / TEXT("TerrainFallback.bin");
    if (!LoadTerrainFallbackBin(FallbackPath, Out->ElevationFallback))
    {
        UE_LOG(LogTemp, Warning, TEXT("SpaCircuitBuilder: %s not found; synthesizing fallback elevation grid"), *FallbackPath);
        SynthesizeFallbackGridFromSurvey(*Out, Out->ElevationFallback);
    }
    Out->GroundFallbackBoundsCm = Out->ElevationFallback.BoundsCm;
    return Out;
}

void BuildSpaGroundMask(const FTourCircuitSurvey& Survey, const FSpaBuildGeometry& Geo, FSpaGroundMask& OutMask)
{
    OutMask.Initialize(Survey.BoundsCm);
    OutMask.MarkBatch(Geo.Road, FSpaGroundMask::FlagRoad);
    OutMask.MarkBatch(Geo.Kerbs, FSpaGroundMask::FlagRoad);
    OutMask.MarkBatch(Geo.RunoffAsphalt, FSpaGroundMask::FlagPaved);
    OutMask.MarkBatch(Geo.RunoffGravel, FSpaGroundMask::FlagGravel);
    OutMask.MarkBatch(Geo.Guardrails, FSpaGroundMask::FlagStructure);
    OutMask.MarkBatch(Geo.TyreBarriers, FSpaGroundMask::FlagStructure);
    OutMask.MarkBatch(Geo.Structures, FSpaGroundMask::FlagStructure);
    OutMask.Finalize();
}

void FSpaTerrainEvaluator::Initialize(const FTourCircuitSurvey& InSurvey, const FSpaGroundMask* InGroundMask)
{
    Survey = &InSurvey;
    GroundMask = InGroundMask;
    HashCellCm = 4500.0;
    TrackHash.Reset();
    LandmarkPads.Reset();

    const int32 N = Survey->NumSamples();
    if (N < 3) return;
    for (int32 I = 0; I < N; ++I)
    {
        const FVector& P = Survey->Line[I];
        const FIntPoint Key(FMath::FloorToInt32(P.X / HashCellCm), FMath::FloorToInt32(P.Y / HashCellCm));
        TrackHash.FindOrAdd(Key).Add(I);
    }

    // Register exact landmark architectural footprints matching SpaScenery.cpp so sculpted
    // Ardennes hillsides, embankments & drainage swales wrap cleanly around every grandstand
    // and pit complex with ZERO terrain poke-through and ZERO floating corners.
    auto AddPad = [&](double StationM, int32 Side, double BackFromWallCm, double ExtraYawDeg,
                      double HalfLenCm, double HalfWidCm, double MarginCm)
    {
        const double LenM = Survey->LengthCm * 0.01;
        double M = FMath::Fmod(StationM, LenM);
        if (M < 0.0) M += LenM;
        const int32 Row = Survey->SampleIndex(M * 100.0);
        const double Wall = Survey->Wall(Row, Side > 0 ? 1 : 0);
        const FVector Base = SpaRoadOffsetSurface(*Survey, Row, double(Side) * (Wall + BackFromWallCm), 0.0);
        const double YawRad = FMath::DegreesToRadians(Survey->Along2D(Row).Rotation().Yaw + ExtraYawDeg);
        const FVector2D Fwd(FMath::Cos(YawRad), FMath::Sin(YawRad));
        const FVector2D Right(-Fwd.Y, Fwd.X);
        LandmarkPads.Add({FVector2D(Base.X, Base.Y), Fwd, Right, HalfLenCm, HalfWidCm, MarginCm});
    };

    // Eau Rouge Hillside Grandstand (96 m x 22 m): keep footprint + front apron graded while
    // steep Ardennes hillside rock-cutting rises dramatically immediately behind its rear wall!
    AddPad( 925.0, -1, 1850.0,  -4.0, 5600.0, 1550.0, 1100.0);
    // Main Straight Covered Grandstands (x2) & La Source Hairpin Grandstand
    AddPad(6905.0, -1, 1420.0,   0.0, 4400.0, 1250.0, 1200.0);
    AddPad(6990.0, -1, 1420.0,   0.0, 4400.0, 1250.0, 1200.0);
    AddPad( 285.0, -1, 1580.0, -10.0, 4400.0, 1250.0, 1650.0);
    // Modern F1 Pit Complex (x2) & Race Control Timing Tower
    AddPad(6895.0, +1, 2250.0,   0.0, 5200.0, 1500.0, 1200.0);
    AddPad(6992.0, +1, 2250.0,   0.0, 5200.0, 1500.0, 1200.0);
    AddPad(  48.0, +1, 2050.0,   0.0, 1900.0, 1400.0, 1000.0);
    // Classic Red-Roofed Historic Endurance Pit Buildings (x2)
    AddPad( 488.0, +1, 2080.0,   0.0, 5200.0, 1500.0, 1100.0);
    AddPad( 602.0, +1, 2080.0,   0.0, 5200.0, 1500.0, 1100.0);
}

double FSpaTerrainEvaluator::LandmarkClearMask(double X, double Y) const
{
    double Clear = 1.0;
    const FVector2D P(X, Y);
    for (const FLandmarkPad& Pad : LandmarkPads)
    {
        const FVector2D Rel = P - Pad.CenterCm;
        const double Along = FMath::Abs(Rel | Pad.Fwd2D) - Pad.HalfLenCm;
        const double Across = FMath::Abs(Rel | Pad.Right2D) - Pad.HalfWidCm;
        const double OutsideDist = FVector2D(FMath::Max(Along, 0.0), FMath::Max(Across, 0.0)).Size();
        const double InsideDist = FMath::Min(FMath::Max(Along, Across), 0.0);
        const double SignedDist = OutsideDist + InsideDist;
        if (SignedDist < Pad.MarginCm)
        {
            Clear = FMath::Min(Clear, FMath::SmoothStep(0.0, Pad.MarginCm, SignedDist));
            if (Clear <= 1e-4) return 0.0;
        }
    }
    return Clear;
}

double FSpaTerrainEvaluator::EvalZCm(double X, double Y, double* OutAbsDistCm, double* OutClearWallM) const
{
    if (!Survey || !Survey->ElevationFallback.IsValid())
    {
        if (OutAbsDistCm) *OutAbsDistCm = 1e6;
        if (OutClearWallM) *OutClearWallM = 1e4;
        return 0.0;
    }

    bool bCov = false;
    const double FallbackZCm = Survey->FallbackHeightM(X, Y, bCov) * 100.0;
    const int32 N = Survey->NumSamples();
    const double LengthM = Survey->LengthCm * 0.01;

    // Query nearest track centerline segment AND optional second distinct track leg (for
    // C2-smooth hairpin island blending inside La Source & Bus Stop chicanes!).
    const FIntPoint CenterKey(FMath::FloorToInt32(X / HashCellCm), FMath::FloorToInt32(Y / HashCellCm));
    const double SearchCutoff2 = FMath::Square(15000.0); // 150 m cutoff covers 125 m NearCorridor cleanly
    int32 BestIdx = INDEX_NONE;
    double BestD2 = SearchCutoff2;
    int32 SecondIdx = INDEX_NONE;
    double SecondD2 = FMath::Square(4800.0); // 48 m cutoff for opposing hairpin legs

    for (int32 Dy = -3; Dy <= 3; ++Dy)
    {
        for (int32 Dx = -3; Dx <= 3; ++Dx)
        {
            if (const TArray<int32>* Bucket = TrackHash.Find(FIntPoint(CenterKey.X + Dx, CenterKey.Y + Dy)))
            {
                for (int32 Idx : *Bucket)
                {
                    const FVector& C = Survey->Line[Idx];
                    const double D2 = FMath::Square(X - C.X) + FMath::Square(Y - C.Y);
                    if (D2 < BestD2)
                    {
                        BestD2 = D2;
                        BestIdx = Idx;
                    }
                }
            }
        }
    }

    if (BestIdx == INDEX_NONE)
    {
        if (OutAbsDistCm) *OutAbsDistCm = 1e6;
        if (OutClearWallM) *OutClearWallM = 1e4;
        return FallbackZCm;
    }

    // Check for an opposing distinct track leg within 48 m (e.g., inside La Source or Bus Stop hairpin).
    if (BestD2 < FMath::Square(4800.0))
    {
        for (int32 Dy = -1; Dy <= 1; ++Dy)
        {
            for (int32 Dx = -1; Dx <= 1; ++Dx)
            {
                if (const TArray<int32>* Bucket = TrackHash.Find(FIntPoint(CenterKey.X + Dx, CenterKey.Y + Dy)))
                {
                    for (int32 Idx : *Bucket)
                    {
                        const int32 RawGap = FMath::Abs(Idx - BestIdx);
                        const int32 RingGap = FMath::Min(RawGap, N - RawGap);
                        if (RingGap <= 45) continue;
                        const FVector& C = Survey->Line[Idx];
                        const double D2 = FMath::Square(X - C.X) + FMath::Square(Y - C.Y);
                        if (D2 < SecondD2)
                        {
                            SecondD2 = D2;
                            SecondIdx = Idx;
                        }
                    }
                }
            }
        }
    }

    struct FSegProj
    {
        double StationM = 0.0;
        double SignedLatCm = 0.0;
        double AbsDistCm = 1e6;
        double WallDistCm = 1600.0;
        double ClearWallM = 1e4;
        double RoadZCm = 0.0;
        int32 SideSign = 1;
    };

    auto ProjectLeg = [&](int32 HintIdx) -> FSegProj
    {
        FSegProj R;
        int32 SegI = HintIdx;
        double SegT = 0.0;
        double BestSegD2 = TNumericLimits<double>::Max();
        const FVector2D P2(X, Y);
        for (int32 Cand : {(HintIdx + N - 1) % N, HintIdx})
        {
            const int32 Next = (Cand + 1) % N;
            const FVector2D A(Survey->Line[Cand].X, Survey->Line[Cand].Y);
            const FVector2D B(Survey->Line[Next].X, Survey->Line[Next].Y);
            const FVector2D AB = B - A;
            const double Len2 = AB.SizeSquared();
            const double T = Len2 > 1e-6 ? FMath::Clamp(((P2 - A) | AB) / Len2, 0.0, 1.0) : 0.0;
            const double D2 = FVector2D::DistSquared(P2, A + AB * T);
            if (D2 < BestSegD2)
            {
                BestSegD2 = D2;
                SegI = Cand;
                SegT = T;
            }
        }
        const int32 SegJ = (SegI + 1) % N;
        const FVector2D C2 = FMath::Lerp(FVector2D(Survey->Line[SegI].X, Survey->Line[SegI].Y),
                                         FVector2D(Survey->Line[SegJ].X, Survey->Line[SegJ].Y), SegT);
        const FVector FwdI = Survey->Along2D(SegI);
        const FVector FwdJ = Survey->Along2D(SegJ);
        const FVector2D Fwd2 = FMath::Lerp(FVector2D(FwdI.X, FwdI.Y), FVector2D(FwdJ.X, FwdJ.Y), SegT).GetSafeNormal();
        const FVector2D Right2(-Fwd2.Y, Fwd2.X);

        R.SignedLatCm = (P2 - C2) | Right2;
        R.AbsDistCm = FMath::Sqrt(BestSegD2);
        R.SideSign = (R.SignedLatCm >= 0.0) ? +1 : -1;
        const int32 SideIdx = (R.SideSign > 0) ? 1 : 0;
        R.WallDistCm = FMath::Lerp(Survey->Wall(SegI, SideIdx), Survey->Wall(SegJ, SideIdx), SegT);
        R.ClearWallM = (R.AbsDistCm - R.WallDistCm) * 0.01;

        const double StI = Survey->StationsCm[SegI] * 0.01;
        const double StJ = (SegJ == 0) ? LengthM : (Survey->StationsCm[SegJ] * 0.01);
        R.StationM = FMath::Fmod(FMath::Lerp(StI, StJ, SegT), LengthM);

        const double ZI = SpaRoadSurfaceZCm(*Survey, SegI, R.SignedLatCm);
        const double ZJ = SpaRoadSurfaceZCm(*Survey, SegJ, R.SignedLatCm);
        R.RoadZCm = FMath::Lerp(ZI, ZJ, SegT);
        return R;
    };

    const FSegProj Leg1 = ProjectLeg(BestIdx);
    double MinClearWallM = Leg1.ClearWallM;
    double CorridorRoadZCm = Leg1.RoadZCm;
    double TwoLegFade = 1.0;

    if (SecondIdx != INDEX_NONE)
    {
        const FSegProj Leg2 = ProjectLeg(SecondIdx);
        MinClearWallM = FMath::Min(Leg1.ClearWallM, Leg2.ClearWallM);
        // Smooth inverse-distance weight across narrow hairpin islands (La Source, Bus Stop)
        const double W1 = 1.0 / FMath::Square(FMath::Max(Leg1.ClearWallM, 0.0) + 1.25);
        const double W2 = 1.0 / FMath::Square(FMath::Max(Leg2.ClearWallM, 0.0) + 1.25);
        CorridorRoadZCm = (W1 * Leg1.RoadZCm + W2 * Leg2.RoadZCm) / (W1 + W2);
        TwoLegFade = FMath::SmoothStep(4.5, 19.0, Leg2.ClearWallM);
    }

    if (OutAbsDistCm) *OutAbsDistCm = Leg1.AbsDistCm;
    if (OutClearWallM) *OutClearWallM = MinClearWallM;

    // -----------------------------------------------------------------------
    // 1. Watertight Corridor & Armco Barrier Seating (0.00 mm gaps, ZERO poke-through!)
    //    - Inside road/kerbs/runoff/gravel (ClearWallM <= 0.35 m): strictly -38 cm below road/runoff
    //    - Across 48 cm Armco base (0.35..1.15 m): rises cleanly to RoadZ - 12 cm (23 cm above -35 cm wall embed!)
    //    - Outside barrier (1.6..15.0 m): blends smoothly into natural Ardennes valley FallbackZCm
    // -----------------------------------------------------------------------
    if (MinClearWallM <= 0.35)
    {
        return CorridorRoadZCm - 38.0;
    }

    double BaseZCm = FallbackZCm;
    if (MinClearWallM < 1.15)
    {
        const double T = FMath::SmoothStep(0.35, 1.15, MinClearWallM);
        return FMath::Lerp(CorridorRoadZCm - 38.0, CorridorRoadZCm - 12.0, T);
    }
    else if (MinClearWallM < 15.0)
    {
        const double T = FMath::SmoothStep(1.5, 15.0, MinClearWallM);
        BaseZCm = FMath::Lerp(CorridorRoadZCm - 12.0, FallbackZCm, T);
    }

    // Strictly fade all P2 sculpted relief to 0 before the 125 m NearTerrain corridor boundary
    // so both heights & normals across the 2.67 m NearTerrain <-> 8 m FarTerrain seam are invisible!
    const double NearEnv = 1.0 - FMath::SmoothStep(9800.0, 12000.0, Leg1.AbsDistCm);
    if (NearEnv <= 1e-4)
        return BaseZCm;

    // Protect all paved/gravel/structure GroundMask cells from ever receiving positive uplift.
    double MaskGrassGate = 1.0;
    float GravelDistM = 99.0f;
    float BorderDistM = 99.0f;
    if (GroundMask && GroundMask->bBuilt)
    {
        if (GroundMask->SampleFlags(X, Y) != 0u)
            return BaseZCm;
        BorderDistM = GroundMask->BorderDistM(X, Y);
        GravelDistM = GroundMask->GravelDistM(X, Y);
        MaskGrassGate = FMath::SmoothStep(0.45, 1.85, double(BorderDistM));
    }

    const double PadClear = LandmarkClearMask(X, Y);
    const double ClearM = MinClearWallM;
    const double StM = Leg1.StationM;
    const int32 Side = Leg1.SideSign;
    const FVector2D Pm(X * 0.01, Y * 0.01);

    auto StEnv = [&](double StartM, double EndM, double BlendM) -> double
    {
        return EnvelopeWrap(StM, LengthM, StartM, EndM, BlendM);
    };

    // Smooth C2 terraced hillside profile (K flat grass spectator viewing benches separated
    // by crisp sunlit grass risers — iconic Spa-Francorchamps natural amphitheater silhouette!).
    auto TieredRamp = [](double U, double Tiers) -> double
    {
        const double C = FMath::Clamp(U, 0.0, 1.0);
        const double Base = FMath::SmoothStep(0.0, 1.0, C);
        const double Ripple = FMath::Sin(2.0 * UE_DOUBLE_PI * Tiers * C) / (2.0 * UE_DOUBLE_PI * Tiers);
        return FMath::Clamp(Base - 0.62 * Ripple * FMath::Sin(UE_DOUBLE_PI * C), 0.0, 1.0);
    };

    // Steep geological Ardennes rock-cut embankment profile (38..47 deg cut faces triggering
    // M_SpaTerrain's stratified Belgian shale/slate rock Height-Lerp, with subtle rock benches!).
    auto RockCutProfile = [&](double CStartM, double CPeakM, double CFadeEndM, double HeightCm) -> double
    {
        if (ClearM <= CStartM || ClearM >= CFadeEndM) return 0.0;
        const double RiseU = FMath::Clamp((ClearM - CStartM) / FMath::Max(1.0, CPeakM - CStartM), 0.0, 1.0);
        const double SteepRise = FMath::SmoothStep(0.0, 1.0, RiseU);
        // Subtle 2-ledge stratified Belgian shale shelf modulation
        const double Ledge = -0.065 * FMath::Sin(4.0 * UE_DOUBLE_PI * RiseU) * FMath::Sin(UE_DOUBLE_PI * RiseU);
        const double CrestFade = 1.0 - FMath::SmoothStep(CPeakM + 10.0, CFadeEndM, ClearM);
        const double Organic = 0.88 + 0.24 * FMath::PerlinNoise2D(Pm / 28.0 + FVector2D(4.3, 11.7));
        return HeightCm * FMath::Clamp(SteepRise + Ledge, 0.0, 1.05) * CrestFade * Organic;
    };

    auto TieredBankProfile = [&](double CStartM, double CPeakM, double CFadeEndM, double HeightCm, double Tiers) -> double
    {
        if (ClearM <= CStartM || ClearM >= CFadeEndM) return 0.0;
        const double RiseU = FMath::Clamp((ClearM - CStartM) / FMath::Max(1.0, CPeakM - CStartM), 0.0, 1.0);
        const double StepShape = TieredRamp(RiseU, Tiers);
        const double CrestFade = 1.0 - FMath::SmoothStep(CPeakM + 12.0, CFadeEndM, ClearM);
        const double Organic = 0.92 + 0.16 * FMath::PerlinNoise2D(Pm / 34.0 + FVector2D(17.1, 6.2));
        return HeightCm * StepShape * CrestFade * Organic;
    };

    double SculptCm = 0.0;

    // -----------------------------------------------------------------------
    // 2. FIA Roadside Drainage Swales & Kerb-to-Verge Graded Shoulders (All 7.004 km!)
    //    U-shaped grass-lined Ardennes drainage swale at ClearWallM in [1.8, 7.2] m,
    //    framed by a crisp graded outer verge shoulder at [6.4, 15.0] m.
    // -----------------------------------------------------------------------
    const double SwaleGate = PadClear * MaskGrassGate * TwoLegFade;
    if (ClearM > 1.8 && ClearM < 7.2 && SwaleGate > 1e-4)
    {
        const double Phase = (ClearM - 1.8) / (7.2 - 1.8);
        const double Bell = 0.5 - 0.5 * FMath::Cos(2.0 * UE_DOUBLE_PI * Phase);
        const double RainBoost = 1.0 + 0.28 * FMath::Max3(
            StEnv(550.0, 1150.0, 80.0),
            StEnv(1200.0, 2150.0, 100.0),
            FMath::Max(StEnv(3550.0, 4000.0, 80.0), StEnv(5450.0, 6450.0, 100.0)));
        const double Mod = 0.86 + 0.26 * FMath::PerlinNoise2D(Pm / 24.0 + FVector2D(2.9, 14.3));
        SculptCm -= 60.0 * Bell * RainBoost * Mod * SwaleGate;
    }

    // Graded catchment basins behind Spa's outer gravel traps
    if (GravelDistM > 2.2f && GravelDistM < 11.5f && ClearM > 2.0 && ClearM < 11.0 && SwaleGate > 1e-4)
    {
        const double BPhase = (double(GravelDistM) - 2.2) / (11.5 - 2.2);
        const double Dish = FMath::Sin(UE_DOUBLE_PI * BPhase);
        SculptCm -= 42.0 * Dish * Dish * SwaleGate;
    }

    // Subtle universal kerb-to-verge graded embankment shoulder right behind drainage swale
    double EmbankmentCm = 0.0;
    if (ClearM > 6.2 && ClearM < 22.0)
    {
        const double LipRise = FMath::SmoothStep(6.2, 11.2, ClearM) * (1.0 - FMath::SmoothStep(15.5, 22.0, ClearM));
        const double LipMod = 0.78 + 0.34 * FMath::PerlinNoise2D(Pm / 32.0 + FVector2D(9.4, 3.8));
        EmbankmentCm = FMath::Max(EmbankmentCm, 95.0 * LipRise * LipMod);
    }

    // -----------------------------------------------------------------------
    // 3. Eau Rouge / Raidillon Valley Bowl & Steep Ardennes Hillside Rock-Cuttings
    // -----------------------------------------------------------------------
    if (Side < 0)
    {
        // Concave Eau Rouge valley floor creek basin (left side at valley bottom, st=730..865 m)
        const double ErBowl = StEnv(735.0, 860.0, 55.0);
        if (ErBowl > 1e-4 && ClearM > 2.0 && ClearM < 24.0)
        {
            const double BowlU = (ClearM - 2.0) / 22.0;
            const double Dish = FMath::Sin(UE_DOUBLE_PI * FMath::Clamp(BowlU, 0.0, 1.0));
            SculptCm -= 135.0 * Dish * Dish * ErBowl * SwaleGate;
        }

        // Steep Raidillon left-side Ardennes hillside cutting rising behind Eau Rouge Stand & crest exit!
        const double RaidLeft = StEnv(780.0, 1175.0, 75.0);
        if (RaidLeft > 1e-4)
        {
            EmbankmentCm = FMath::Max(EmbankmentCm, RaidLeft * RockCutProfile(7.5, 29.0, 88.0, 1420.0));
        }
    }
    else
    {
        // Iconic steep right-hand Ardennes rock-cutting flanking Eau Rouge & the 16.8% Raidillon climb!
        // 16 m rise over 19 m horizontal -> ~40..47 deg cut faces revealing Belgian shale/slate rock!
        const double RaidRight = StEnv(665.0, 1135.0, 75.0);
        if (RaidRight > 1e-4)
        {
            EmbankmentCm = FMath::Max(EmbankmentCm, RaidRight * RockCutProfile(6.5, 26.5, 86.0, 1600.0));
        }
    }

    // -----------------------------------------------------------------------
    // 4. Ardennes Forest Gorge & Hillside Cuttings (Kemmel, Bruxelles, Stavelot, Blanchimont)
    // -----------------------------------------------------------------------
    // Kemmel Straight towering pine-gorge cutting on BOTH sides
    {
        const double Kemmel = StEnv(1135.0, 2075.0, 85.0);
        if (Kemmel > 1e-4)
        {
            const double H = (Side < 0) ? 920.0 : 720.0;
            EmbankmentCm = FMath::Max(EmbankmentCm, Kemmel * RockCutProfile(7.5, 31.0, 86.0, H));
        }
    }

    // Bruxelles / Rivage downhill outer hillside cutting & Speaker's Corner wooded bank
    if (Side < 0)
    {
        const double Brux = StEnv(2650.0, 3055.0, 75.0);
        if (Brux > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, Brux * RockCutProfile(8.0, 30.0, 84.0, 980.0));
    }
    else
    {
        const double Spk = StEnv(3080.0, 3380.0, 65.0);
        if (Spk > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, Spk * RockCutProfile(8.0, 32.0, 80.0, 680.0));
    }

    // Fagnes, Campus & Stavelot valley embankments on both sides
    {
        const double Stav = StEnv(4250.0, 5320.0, 80.0);
        if (Stav > 1e-4)
        {
            const double H = (Side < 0) ? 780.0 : 620.0;
            EmbankmentCm = FMath::Max(EmbankmentCm, Stav * RockCutProfile(8.0, 34.0, 82.0, H));
        }
    }

    // Blanchimont 1 & 2 iconic fast Ardennes pine-gorge cutting on BOTH sides
    {
        const double Blanch = StEnv(5385.0, 6455.0, 85.0);
        if (Blanch > 1e-4)
        {
            const double H = (Side > 0) ? 1040.0 : 820.0;
            EmbankmentCm = FMath::Max(EmbankmentCm, Blanch * RockCutProfile(7.5, 29.0, 86.0, H));
        }
    }

    // -----------------------------------------------------------------------
    // 5. Natural Tiered Grassy Spectator Viewing Banks & Amphitheaters
    //    (Pouhon, La Source, Kemmel/Les Combes, and Bus Stop Chicane!)
    // -----------------------------------------------------------------------
    // (a) Pouhon Iconic Natural Amphitheater (outer right 3-tiered grassy viewing bowl!)
    if (Side > 0)
    {
        const double PouhonOut = StEnv(3515.0, 4040.0, 75.0);
        if (PouhonOut > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, PouhonOut * TieredBankProfile(6.2, 38.0, 88.0, 1450.0, 3.0));
    }
    else
    {
        const double PouhonIn = StEnv(3570.0, 3950.0, 65.0);
        if (PouhonIn > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, PouhonIn * TieredBankProfile(8.5, 32.0, 68.0, 260.0, 1.0));
    }

    // (b) La Source Hairpin Outer Tiered Grassy Spectator Bank (wraps cleanly behind La Source Stand!)
    if (Side < 0)
    {
        const double LaSrc = StEnv(185.0, 420.0, 55.0);
        if (LaSrc > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, LaSrc * TieredBankProfile(8.0, 42.0, 84.0, 880.0, 3.0));
    }

    // (c) Kemmel Braking / Les Combes Outer Tiered Spectator Embankment
    if (Side < 0)
    {
        const double Combes = StEnv(2060.0, 2485.0, 65.0);
        if (Combes > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, Combes * TieredBankProfile(7.8, 44.0, 86.0, 960.0, 3.0));
    }

    // (d) Bus Stop Chicane Stadium Grassy Spectator Viewing Banks (both sides, PadClear protects F1 Pits/Stands!)
    {
        const double BusStop = (Side < 0) ? StEnv(6480.0, 6785.0, 55.0) : StEnv(6545.0, 6805.0, 50.0);
        if (BusStop > 1e-4)
            EmbankmentCm = FMath::Max(EmbankmentCm, BusStop * TieredBankProfile(7.4, 38.0, 76.0, 800.0, 2.5));
    }

    // Apply PadClear & TwoLegFade strictly to positive embankment rises so grandstands,
    // pits & narrow hairpin islands stay 100% crisp and unclipped!
    SculptCm += EmbankmentCm * PadClear * MaskGrassGate * TwoLegFade;

    // -----------------------------------------------------------------------
    // 6. Crisp 2.67 m Ardennes Rolling Meadow & Forest Floor Micro-Relief
    // -----------------------------------------------------------------------
    const double MicroGate = FMath::SmoothStep(6.0, 14.0, ClearM) * PadClear * MaskGrassGate * TwoLegFade;
    if (MicroGate > 1e-4)
    {
        const double Swell = FMath::PerlinNoise2D(Pm / 26.0 + FVector2D(6.1, 13.7));
        const double Mound = FMath::PerlinNoise2D(Pm / 11.5 + FVector2D(21.4, 3.9));
        const double Micro = FMath::PerlinNoise2D(Pm / 5.2 + FVector2D(11.8, 29.2));
        const double RawMicro = 24.0 * Swell + 12.0 * Mound + 5.5 * Micro;
        SculptCm += MicroGate * FMath::Clamp(RawMicro, -26.0, 42.0);
    }

    return BaseZCm + SculptCm * NearEnv;
}

void BuildSpaGeometry(const FTourCircuitSurvey& Survey, FSpaBuildGeometry& Out,
                      FSpaGroundMask* OutMask, FSpaTerrainEvaluator* OutTerrainEval,
                      bool bBuildVisualTerrain)
{
    const int32 N = Survey.NumSamples();
    if (N < 3) return;
    const double LengthCm = Survey.LengthCm;
    const double SpacingCm = Survey.SpacingCm;

    // -----------------------------------------------------------------------
    // 1. Precompute per-station kerb envelopes, racing rubber & braking load
    // -----------------------------------------------------------------------
    struct FSpaSection
    {
        double Kerb[2] = {0.0, 0.0};
        double KerbHeightScale[2] = {1.0, 1.0};
        double Rubber = 0.0;
        double Load = 0.0;
    };
    TArray<FSpaSection> Profile;
    Profile.SetNum(N);

    for (int32 I = 0; I < N; ++I)
    {
        const double D = Survey.StationsCm[I];
        FSpaSection& S = Profile[I];
        for (const FBendSpec& B : Survey.Bends)
        {
            const int32 Inner = B.SignedAngleRad > 0.0 ? 1 : 0;
            const int32 Outer = 1 - Inner;
            const double Apex = 0.5 * (B.EntryCm + B.ExitCm);
            if (B.bHasInnerKerb)
                S.Kerb[Inner] = FMath::Max(S.Kerb[Inner], EnvelopeWrap(D, LengthCm, B.EntryCm + 600.0, B.ExitCm - 600.0, 650.0));
            if (B.bHasOuterKerb)
                S.Kerb[Outer] = FMath::Max(S.Kerb[Outer], EnvelopeWrap(D, LengthCm, Apex + 500.0, B.ExitCm + 1650.0, 800.0));

            const double Radius = (B.ExitCm - B.EntryCm) / FMath::Max(1e-4, FMath::Abs(B.SignedAngleRad));
            const double Severity = 1.0 - FMath::SmoothStep(4300.0, 11000.0, Radius);
            const double Lockup = EnvelopeWrap(D, LengthCm, B.EntryCm - 4500.0, B.EntryCm + 350.0, 3550.0);
            S.Load = FMath::Max(S.Load, EnvelopeWrap(D, LengthCm, B.EntryCm - 4800.0, B.ExitCm, 3500.0) + Severity * Lockup);
            S.Rubber += double(Inner * 2 - 1) * (
                460.0 * EnvelopeWrap(D, LengthCm, Apex - 950.0, Apex + 950.0, 3800.0)
                - 200.0 * EnvelopeWrap(D, LengthCm, B.EntryCm - 3400.0, B.EntryCm - 800.0, 3100.0)
                - 160.0 * EnvelopeWrap(D, LengthCm, B.ExitCm + 200.0, B.ExitCm + 1500.0, 2700.0));
        }
        // RFC Section 6.2: Eau Rouge T2 inner (left) kerb uses low-profile 30 mm safety crest
        // so 250 km/h valley compression stays 100% planted with zero contact loss.
        const double EauRougeEnv = EnvelopeWrap(D, LengthCm, 77000.0, 86000.0, 2500.0);
        S.KerbHeightScale[0] = FMath::Lerp(1.0, 0.62, EauRougeEnv);

        const double W = Survey.Width(I);
        S.Rubber = FMath::Clamp(S.Rubber, -W + 175.0, W - 175.0);
    }

    // -----------------------------------------------------------------------
    // 2. Smooth 3D Tarmac Roadway + Iconic Spa Red-Yellow Corrugated FIA Kerbs
    // -----------------------------------------------------------------------
    static constexpr double RibSub[] = {
        0.0, 0.11, 1.0 / 3.0, 1.0 / 3.0 + 0.11, 2.0 / 3.0, 2.0 / 3.0 + 0.11, 1.0
    };
    static constexpr double KerbCuts[] = {0.0, 14.0, 48.0, 84.0, 103.0};
    static constexpr double CrownCuts[] = {-Edge + 16.0, -500.0, -250.0, 0.0, 250.0, 500.0, Edge - 16.0};

    const FLinearColor SpaAsphalt(0.044f, 0.045f, 0.048f); // Dark Belgian SMA aggregate
    const FLinearColor KerbRed = Survey.KerbStyle.PrimaryColor;
    const FLinearColor KerbYellow = Survey.KerbStyle.SecondaryColor;
    const FLinearColor AntiCutGreen = Survey.KerbStyle.AntiCutColor;

    // Two seamless 3.5 km shader periods along the 7.004 km loop
    const double PeriodLength = 7000.0;
    const double HalfPeriod = 3500.0;

    for (int32 I = 0; I < N; ++I)
    {
        const int32 J = (I + 1) % N;
        const FSpaSection& A = Profile[I];
        const FSpaSection& B = Profile[J];
        const double PeriodShift = HalfPeriod * double((I + N / 4) / (N / 2));

        auto Across = [&](int32 Row, double Y)
        {
            return Y + FMath::Sign(Y) * (Survey.Width(Row) - Edge);
        };

        auto SubQuadTo = [&](FBatch& Target, double Left, double Right, double F0, double F1, FLinearColor Color,
                             bool bBevelShade = false)
        {
            const int32 First = Target.Points.Num();
            const FVector P0R = SpaRoadOffsetSurface(Survey, I, Across(I, Right));
            const FVector P1R = SpaRoadOffsetSurface(Survey, J, Across(J, Right));
            const FVector P0L = SpaRoadOffsetSurface(Survey, I, Across(I, Left));
            const FVector P1L = SpaRoadOffsetSurface(Survey, J, Across(J, Left));
            FVector V0 = FMath::Lerp(P0R, P1R, F0);
            FVector V1 = FMath::Lerp(P0R, P1R, F1);
            FVector V2 = FMath::Lerp(P0L, P1L, F1);
            FVector V3 = FMath::Lerp(P0L, P1L, F0);

            const FVector UpI = Survey.RoadUp(I);
            const FVector UpJ = Survey.RoadUp(J);

            const double Fracs[4] = {F0, F1, F1, F0};
            const double Ys[4] = {Right, Right, Left, Left};
            FVector* Verts[4] = {&V0, &V1, &V2, &V3};
            float Shade[4] = {1.f, 1.f, 1.f, 1.f};

            for (int32 K = 0; K < 4; ++K)
            {
                const double F = Fracs[K];
                const double Y = Ys[K];
                const int32 Side = Y > 0.0 ? 1 : 0;
                const double DistOut = FMath::Abs(Y) - Edge;
                const double Env = FMath::Lerp(A.Kerb[Side], B.Kerb[Side], F);
                const double HScale = FMath::Lerp(A.KerbHeightScale[Side], B.KerbHeightScale[Side], F);
                if (DistOut > 0.0 && DistOut < 103.0 && Env > 0.0)
                {
                    const FVector LocalUp = FMath::Lerp(UpI, UpJ, F).GetSafeNormal();
                    *Verts[K] += LocalUp * SpaKerbHeightCm(DistOut, Env, F, HScale);
                }
                if (bBevelShade && Env > 0.05)
                {
                    const double Wave = SpaKerbWave(F);
                    float S = 1.f;
                    if (DistOut <= 0.5) S = 0.84f;
                    else if (DistOut >= 102.5) S = 0.76f;
                    else S = float(FMath::Lerp(0.90, 1.05, Wave));
                    Shade[K] = FMath::Lerp(1.f, S, float(Env));
                }
            }

            Target.Quad(V0, V1, V2, V3, Color);
            FVector FaceN = ((V3 - V1) ^ (V2 - V0)).GetSafeNormal();
            if (FaceN.IsNearlyZero()) FaceN = FVector::UpVector;
            if (FaceN.Z < 0.0) FaceN = -FaceN;
            for (int32 K = 0; K < 4; ++K)
            {
                const double F = Fracs[K];
                const double Y = Ys[K];
                const double RowF = double(I) + F;
                const double Rubber = FMath::Lerp(A.Rubber, B.Rubber, F);
                const double Load = FMath::Lerp(A.Load, B.Load, F);
                const double WInterp = FMath::Lerp(Across(I, Y), Across(J, Y), F);
                Target.UVs.Emplace(RowF * (PeriodLength / double(N)) - PeriodShift, Y * 0.01);
                Target.UV1.Emplace((WInterp - Rubber) * 0.01, Load);
                const double StI = Survey.StationsCm[I];
                const double StNext = Survey.StationsCm[I + 1];
                const double FrenetU2 = FMath::Clamp(FMath::Lerp(StI, StNext, F) / LengthCm, 0.0, 1.0);
                const double HalfWInterp = FMath::Lerp(Survey.Width(I), Survey.Width(J), F);
                const double CorridorHalfCm = FMath::Max(100.0, HalfWInterp) + TourWetness::LateralMarginCm;
                const double FrenetV2 = FMath::Clamp(0.5 + 0.5 * (WInterp / CorridorHalfCm), 0.0, 1.0);
                Target.UV2.Emplace(FrenetU2, FrenetV2);
                const int32 SideK = Y > 0.0 ? 1 : 0;
                const double EnvK = FMath::Lerp(A.Kerb[SideK], B.Kerb[SideK], F);
                const double HScaleK = FMath::Lerp(A.KerbHeightScale[SideK], B.KerbHeightScale[SideK], F);
                const double RowLenM = (StNext - StI) * 0.01;
                Target.UV3.Add(ComputeRoadVertexArcUV3(double(I), RowLenM, F, Y, WInterp, Edge, EnvK, HScaleK));
                const FVector X = FMath::Lerp(Survey.Along(I), Survey.Along(J), F).GetSafeNormal();
                const FVector Tang = (X - FaceN * (X | FaceN)).GetSafeNormal();
                Target.Normals[First + K] = FaceN;
                Target.Tangents[First + K] = FProcMeshTangent(Tang, false);
                if (bBevelShade)
                {
                    FLinearColor Mod = Color * Shade[K];
                    const double AcrossCm = FMath::Abs(Y) - Edge;
                    if (AcrossCm < 1.0 || AcrossCm > 102.0)
                    {
                        const float Wear = 0.12f + 0.44f * float(FMath::Square(FMath::Sin(RowF * 2.73 + Y * 0.13)));
                        Mod = FMath::Lerp(Mod, TrackPalette::KerbWearConcreteSpa, Wear);
                    }
                    Mod.A = 1.f;
                    Target.Colors[First + K] = Mod.ToFColor(false);
                }
            }
        };

        auto Strip = [&](double Left, double Right, FLinearColor Color)
        {
            SubQuadTo(Out.Road, Left, Right, 0.0, 1.0, Color, false);
        };

        for (int32 C = 1; C < UE_ARRAY_COUNT(CrownCuts); ++C)
            Strip(CrownCuts[C - 1], CrownCuts[C], SpaAsphalt);

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const int32 S = Side * 2 - 1;
            auto BandTo = [&](FBatch& Target, double Start, double End, FLinearColor C)
            {
                if (S > 0) SubQuadTo(Target, Start, End, 0.0, 1.0, C, false);
                else SubQuadTo(Target, -End, -Start, 0.0, 1.0, C, false);
            };
            auto SubBandTo = [&](FBatch& Target, double Start, double End, double F0, double F1, FLinearColor C, bool bShade)
            {
                if (S > 0) SubQuadTo(Target, Start, End, F0, F1, C, bShade);
                else SubQuadTo(Target, -End, -Start, F0, F1, C, bShade);
            };

            const bool bCorner = FMath::Max(A.Kerb[Side], B.Kerb[Side]) > 0.05;
            const bool bRaised = FMath::Max(A.Kerb[Side], B.Kerb[Side]) > 0.005;
            // Classic alternating 2 m Spa bright red & Belgian yellow FIA kerb blocks
            const FLinearColor Paint = bCorner ? ((I % 2) ? KerbRed : KerbYellow) : SpaAsphalt * 0.86f;
            FBatch& KerbTarget = bCorner ? Out.Kerbs : Out.Road;
            if (bRaised)
            {
                for (int32 Sub = 0; Sub < UE_ARRAY_COUNT(RibSub) - 1; ++Sub)
                {
                    const double F0 = RibSub[Sub];
                    const double F1 = RibSub[Sub + 1];
                    SubBandTo(Out.Road, Edge - 16.0, Edge, F0, F1, Chalk * 0.95f, false);
                    for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                        SubBandTo(KerbTarget, Edge + KerbCuts[K - 1], Edge + KerbCuts[K], F0, F1, Paint, true);
                    SubBandTo(Out.Road, Edge + 103.0, Edge + 117.0, F0, F1, bCorner ? Ink : SpaAsphalt * 0.82f, false);
                }
            }
            else
            {
                BandTo(Out.Road, Edge - 16.0, Edge, Chalk * 0.95f);
                for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                    BandTo(KerbTarget, Edge + KerbCuts[K - 1], Edge + KerbCuts[K], Paint);
                BandTo(Out.Road, Edge + 103.0, Edge + 117.0, bCorner ? Ink : SpaAsphalt * 0.82f);
            }

            if (bCorner)
            {
                BandTo(Out.Road, Edge + 117.0, Edge + 191.0, AntiCutGreen);
                BandTo(Out.Road, Edge + 191.0, Edge + 196.0, AntiCutGreen);
                BandTo(Out.Road, Edge + 196.0, Edge + 207.0, Chalk * 0.84f);
            }
            else
            {
                BandTo(Out.Road, Edge + 117.0, Edge + 191.0, SpaAsphalt * 0.82f);
                BandTo(Out.Road, Edge + 191.0, Edge + 196.0, TrackPalette::ConcreteDrainApron);
                BandTo(Out.Road, Edge + 196.0, Edge + 207.0, TrackPalette::ConcreteDrainApron);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 3. 3D Slope- & Crown-Conforming F1 Start/Finish Chequered Line & 20 Grid Boxes
    //    (driven 1:1 from FTourCircuitSurvey::StartingGrid single source of truth)
    // -----------------------------------------------------------------------
    {
        const FLinearColor GridPaint(0.60f, 0.60f, 0.57f);
        const FLinearColor GridDark(0.032f, 0.035f, 0.039f);
        const FTransform StartFrame = Survey.TransformAtStationCm(0.0, 0.0, 0.0);
        for (int32 X = 0; X < 2; ++X)
        {
            for (int32 Y = -18; Y < 18; ++Y)
            {
                const double Lat = Y * 35.0 + 17.5;
                const double CrownZ = Survey.RoadCrownAtStationCm(0.0, Lat);
                AppendRotatedBox(Out.Trim, StartFrame, FVector(X * 35.0 - 17.5, Lat, CrownZ + 0.45),
                                 FVector(35.0, 35.0, 0.6), (X + Y) % 2 ? GridPaint : GridDark);
            }
        }
        const int32 NumBoxes = Survey.StartingGrid.MaxBoxes;
        for (int32 Slot = 0; Slot < NumBoxes; ++Slot)
        {
            const FStartingGridBox Box = Survey.GetStartingGridBox(Slot);
            const FTransform BoxFrame = Survey.ComputeGridBoxFrontFrame(Slot, 0.45);
            AppendRotatedBox(Out.Trim, BoxFrame, FVector::ZeroVector,
                             FVector(Box.LineThicknessCm, Box.WidthCm, 0.5), GridPaint);
            const double ArmLatOffset = 0.5 * (Box.WidthCm - Box.LineThicknessCm);
            for (int32 Sign : {-1, 1})
            {
                AppendRotatedBox(Out.Trim, BoxFrame,
                                 FVector(-0.5 * Box.SideArmLengthCm, Sign * ArmLatOffset, 0.0),
                                 FVector(Box.SideArmLengthCm, Box.LineThicknessCm, 0.5), GridPaint);
            }
        }
        TourWetness::PopulateBatchFrenetUV2(Survey, Out.Trim);
    }

    // -----------------------------------------------------------------------
    // 4. Continuous 3D Asphalt & Raked Ardennes Gravel Runoff Zones (0.00 mm Road Seam!)
    // -----------------------------------------------------------------------
    {
        const FLinearColor RunoffAsphColor(0.070f, 0.072f, 0.076f);
        const FLinearColor RunoffGravelColor(0.36f, 0.34f, 0.31f);
        const FLinearColor PitAsphColor(0.060f, 0.062f, 0.066f);

        auto HasGravelAt = [&](double StationM, int32 SideSign) -> bool
        {
            for (const FSpaTyreZoneDef& Z : SpaTyreZones)
            {
                if (Z.bGravel && Z.Side == SideSign && StationM >= Z.StartM && StationM <= Z.EndM)
                    return true;
            }
            return false;
        };

        auto PaintedRunoffWeight = [&](double StationCm, int32 SideSign) -> double
        {
            double W = 0.0;
            for (const FSpaTyreZoneDef& Z : SpaTyreZones)
            {
                if (Z.Side == SideSign)
                {
                    W = FMath::Max(W, EnvelopeWrap(StationCm, LengthCm, Z.StartM * 100.0, Z.EndM * 100.0, 2200.0));
                }
            }
            return W;
        };

        auto EmitRunoffQuadUV = [&](FBatch& Target, const FVector& P0, const FVector& P1,
                                    const FVector& P2, const FVector& P3, const FLinearColor& Col,
                                    const FVector2D& UV0_0, const FVector2D& UV0_1,
                                    const FVector2D& UV0_2, const FVector2D& UV0_3,
                                    const FVector2D& UV1_0, const FVector2D& UV1_1,
                                    const FVector2D& UV1_2, const FVector2D& UV1_3,
                                    const FVector2D& UV2_0, const FVector2D& UV2_1,
                                    const FVector2D& UV2_2, const FVector2D& UV2_3)
        {
            // Ensure upward-facing winding regardless of side and keep UV0/UV1/UV2 paired with each vertex!
            FVector N = ((P3 - P0) ^ (P1 - P0)).GetSafeNormal();
            FVector2D UV0s[4], UV1s[4], UV2s[4];
            if (N.Z < 0.0)
            {
                UV0s[0] = UV0_0; UV0s[1] = UV0_3; UV0s[2] = UV0_2; UV0s[3] = UV0_1;
                UV1s[0] = UV1_0; UV1s[1] = UV1_3; UV1s[2] = UV1_2; UV1s[3] = UV1_1;
                UV2s[0] = UV2_0; UV2s[1] = UV2_3; UV2s[2] = UV2_2; UV2s[3] = UV2_1;
                Target.Quad(P0, P3, P2, P1, Col);
            }
            else
            {
                UV0s[0] = UV0_0; UV0s[1] = UV0_1; UV0s[2] = UV0_2; UV0s[3] = UV0_3;
                UV1s[0] = UV1_0; UV1s[1] = UV1_1; UV1s[2] = UV1_2; UV1s[3] = UV1_3;
                UV2s[0] = UV2_0; UV2s[1] = UV2_1; UV2s[2] = UV2_2; UV2s[3] = UV2_3;
                Target.Quad(P0, P1, P2, P3, Col);
            }

            for (int32 K = 0; K < 4; ++K)
            {
                Target.UVs.Add(UV0s[K]);
                Target.UV1.Add(UV1s[K]);
                Target.UV2.Add(UV2s[K]);
            }
        };

        auto MakeRunoffUV2 = [&](double StationCm, double SignedLatCm, double HalfWCm) -> FVector2D
        {
            const double U2 = FMath::Clamp(StationCm / LengthCm, 0.0, 1.0);
            const double V2 = FMath::Clamp(
                0.5 + 0.5 * (SignedLatCm / (FMath::Max(100.0, HalfWCm) + TourWetness::LateralMarginCm)), 0.0, 1.0);
            return FVector2D(U2, V2);
        };

        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            const double StCmI = Survey.StationsCm[I];
            const double StCmJ = (I + 1 < N) ? Survey.StationsCm[J] : Survey.LengthCm;
            const double StMI = StCmI * 0.01;
            const double StMJ = StCmJ * 0.01;

            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const double InnerLatI = double(SideSign) * (Survey.Width(I) + 207.0);
                const double InnerLatJ = double(SideSign) * (Survey.Width(J) + 207.0);
                // Tuck 42 cm under the 48 cm Armco wall so runoff seals cleanly beneath barriers
                // without poking 2 m outside the barrier onto the Ardennes grass verge.
                const double OuterLatI = double(SideSign) * (Survey.Wall(I, SideIdx) + 42.0);
                const double OuterLatJ = double(SideSign) * (Survey.Wall(J, SideIdx) + 42.0);

                const FVector InI = SpaRoadOffsetSurface(Survey, I, InnerLatI, 0.0);
                const FVector InJ = SpaRoadOffsetSurface(Survey, J, InnerLatJ, 0.0);

                const double WallSpanI = FMath::Abs(OuterLatI - InnerLatI);
                const double WallSpanJ = FMath::Abs(OuterLatJ - InnerLatJ);
                const FVector OutI = SpaRoadOffsetSurface(Survey, I, OuterLatI, -FMath::Min(6.0, WallSpanI * 0.002));
                const FVector OutJ = SpaRoadOffsetSurface(Survey, J, OuterLatJ, -FMath::Min(6.0, WallSpanJ * 0.002));

                const bool bGravel = HasGravelAt(StMI, SideSign) && (WallSpanI > 800.0);
                const bool bF1Pit = (SideSign > 0) && (StMI > 6780.0 || StMI < 210.0);
                const bool bEndurancePit = (SideSign > 0) && (StMI > 365.0 && StMI < 735.0);
                const double PaintI = (bF1Pit || bEndurancePit) ? 0.0 : PaintedRunoffWeight(StCmI, SideSign);
                const double PaintJ = (bF1Pit || bEndurancePit) ? 0.0 : PaintedRunoffWeight(StCmJ, SideSign);

                const FVector2D StUV0_I(StMI, double(SideSign));
                const FVector2D StUV0_J(StMJ, double(SideSign));

                if (bGravel)
                {
                    // Inner 42% paved FIA asphalt apron (with Spa green/red-yellow edge markings),
                    // outer 58% deep curve-following raked Ardennes gravel trap
                    const FVector MidI = FMath::Lerp(InI, OutI, 0.42);
                    const FVector MidJ = FMath::Lerp(InJ, OutJ, 0.42);
                    const double MidLatI = FMath::Lerp(InnerLatI, OuterLatI, 0.42);
                    const double MidLatJ = FMath::Lerp(InnerLatJ, OuterLatJ, 0.42);
                    const double AsphSpanMI = WallSpanI * 0.42 * 0.01;
                    const double AsphSpanMJ = WallSpanJ * 0.42 * 0.01;
                    const double GravSpanMI = WallSpanI * 0.58 * 0.01;
                    const double GravSpanMJ = WallSpanJ * 0.58 * 0.01;
                    const FVector2D UV2InI  = MakeRunoffUV2(StCmI, InnerLatI, Survey.Width(I));
                    const FVector2D UV2InJ  = MakeRunoffUV2(StCmJ, InnerLatJ, Survey.Width(J));
                    const FVector2D UV2MidI = MakeRunoffUV2(StCmI, MidLatI, Survey.Width(I));
                    const FVector2D UV2MidJ = MakeRunoffUV2(StCmJ, MidLatJ, Survey.Width(J));
                    const FVector2D UV2OutI = MakeRunoffUV2(StCmI, OuterLatI, Survey.Width(I));
                    const FVector2D UV2OutJ = MakeRunoffUV2(StCmJ, OuterLatJ, Survey.Width(J));

                    EmitRunoffQuadUV(
                        Out.RunoffAsphalt, InI, InJ, MidJ, MidI, RunoffAsphColor,
                        StUV0_I, StUV0_J, StUV0_J, StUV0_I,
                        FVector2D(0.0, PaintI), FVector2D(0.0, PaintJ),
                        FVector2D(AsphSpanMJ, PaintJ), FVector2D(AsphSpanMI, PaintI),
                        UV2InI, UV2InJ, UV2MidJ, UV2MidI);
                    EmitRunoffQuadUV(
                        Out.RunoffGravel, MidI, MidJ, OutJ, OutI, RunoffGravelColor,
                        StUV0_I, StUV0_J, StUV0_J, StUV0_I,
                        FVector2D(0.0, 0.0), FVector2D(0.0, 0.0),
                        FVector2D(GravSpanMJ, 1.0), FVector2D(GravSpanMI, 1.0),
                        UV2MidI, UV2MidJ, UV2OutJ, UV2OutI);
                }
                else
                {
                    const FLinearColor Col = (bF1Pit || bEndurancePit) ? PitAsphColor : RunoffAsphColor;
                    const FVector2D UV2InI  = MakeRunoffUV2(StCmI, InnerLatI, Survey.Width(I));
                    const FVector2D UV2InJ  = MakeRunoffUV2(StCmJ, InnerLatJ, Survey.Width(J));
                    const FVector2D UV2OutI = MakeRunoffUV2(StCmI, OuterLatI, Survey.Width(I));
                    const FVector2D UV2OutJ = MakeRunoffUV2(StCmJ, OuterLatJ, Survey.Width(J));
                    EmitRunoffQuadUV(
                        Out.RunoffAsphalt, InI, InJ, OutJ, OutI, Col,
                        StUV0_I, StUV0_J, StUV0_J, StUV0_I,
                        FVector2D(0.0, PaintI), FVector2D(0.0, PaintJ),
                        FVector2D(WallSpanJ * 0.01, PaintJ), FVector2D(WallSpanI * 0.01, PaintI),
                        UV2InI, UV2InJ, UV2OutJ, UV2OutI);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // 5. Watertight 3D FIA Perimeter Armco / Concrete Barriers
    // -----------------------------------------------------------------------
    {
        const FLinearColor ArmcoSteel(0.46f, 0.48f, 0.50f);
        const FLinearColor ArmcoTop(0.56f, 0.58f, 0.60f);
        const double WallThickCm = 48.0;
        const double WallHeightCm = 138.0;
        const double WallEmbedCm = -35.0;

        for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
        {
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            TArray<FVector> InBot, InTop, OutTop, OutBot;
            InBot.Reserve(N); InTop.Reserve(N); OutTop.Reserve(N); OutBot.Reserve(N);

            for (int32 I = 0; I < N; ++I)
            {
                const double InnerOff = double(SideSign) * Survey.Wall(I, SideIdx);
                const double OuterOff = double(SideSign) * (Survey.Wall(I, SideIdx) + WallThickCm);
                const FVector BaseIn = SpaRoadOffsetSurface(Survey, I, InnerOff, 0.0);
                const FVector BaseOut = SpaRoadOffsetSurface(Survey, I, OuterOff, 0.0);
                // Keep vertical posts aligned with World Up for clean horizontal car impacts
                InBot.Add(BaseIn + FVector(0.0, 0.0, WallEmbedCm));
                InTop.Add(BaseIn + FVector(0.0, 0.0, WallHeightCm));
                OutTop.Add(BaseOut + FVector(0.0, 0.0, WallHeightCm));
                OutBot.Add(BaseOut + FVector(0.0, 0.0, WallEmbedCm));
            }
            // Winding for left vs right side so track-facing normal points toward centerline
            if (SideSign < 0)
                AppendWallStrip(Out.Guardrails, InBot, InTop, OutTop, OutBot, ArmcoSteel, ArmcoTop, true, false);
            else
                AppendWallStrip(Out.Guardrails, OutBot, OutTop, InTop, InBot, ArmcoSteel, ArmcoTop, true, false);
        }
    }

    // -----------------------------------------------------------------------
    // 6. FIA Red-White-Black Tyre Walls at Key Braking & High-Speed Corners
    // -----------------------------------------------------------------------
    {
        const FLinearColor TyreDark(0.045f, 0.047f, 0.052f);
        const double TyreDepthCm = 115.0;
        const double TyreHeightCm = 118.0;
        const double TyreEmbedCm = -25.0;

        for (const FSpaTyreZoneDef& Z : SpaTyreZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            const int32 I0 = FMath::Clamp(Survey.SampleIndex(Z.StartM * 100.0), 0, N - 1);
            const int32 I1 = FMath::Clamp(Survey.SampleIndex(Z.EndM * 100.0), 0, N - 1);
            if (I1 <= I0 + 2) continue;

            TArray<FVector> InBot, InTop, OutTop, OutBot;
            const int32 Count = I1 - I0 + 1;
            InBot.Reserve(Count); InTop.Reserve(Count); OutTop.Reserve(Count); OutBot.Reserve(Count);

            for (int32 I = I0; I <= I1; ++I)
            {
                const double WallDist = Survey.Wall(I, SideIdx);
                // Place snugly in front of Armco while guaranteeing >= 4.2 m clearance from white line
                const double SafeFront = FMath::Max(Survey.Width(I) + 420.0, WallDist - TyreDepthCm - 8.0);
                const double Back = SafeFront + TyreDepthCm;
                const FVector BaseFront = SpaRoadOffsetSurface(Survey, I, double(Z.Side) * SafeFront, 0.0);
                const FVector BaseBack = SpaRoadOffsetSurface(Survey, I, double(Z.Side) * Back, 0.0);
                InBot.Add(BaseFront + FVector(0.0, 0.0, TyreEmbedCm));
                InTop.Add(BaseFront + FVector(0.0, 0.0, TyreHeightCm));
                OutTop.Add(BaseBack + FVector(0.0, 0.0, TyreHeightCm));
                OutBot.Add(BaseBack + FVector(0.0, 0.0, TyreEmbedCm));
            }
            if (Z.Side < 0)
                AppendWallStrip(Out.TyreBarriers, InBot, InTop, OutTop, OutBot, TyreDark, TyreDark * 1.15f, false, true);
            else
                AppendWallStrip(Out.TyreBarriers, OutBot, OutTop, InTop, InBot, TyreDark, TyreDark * 1.15f, false, true);
        }
    }

    // -----------------------------------------------------------------------
    // 7. Venue Retaining Terraces & Pit Wall Foundations (Strictly Behind Barriers!)
    //    Detailed P1.2 multi-material Nanite Landmarks (Eau Rouge Stand, F1 Pits,
    //    Endurance Pits, Main/La Source Grandstands, Race Control Tower & Start Gantry)
    //    mount cleanly atop these concrete venue plinths via SpaScenery.cpp.
    // -----------------------------------------------------------------------
    {
        auto EmitStructureBox = [&](double StationM, double LateralFromWallCm, int32 SideSign,
                                    const FVector& SizeCm, double BaseZOffsetCm, const FLinearColor& Color)
        {
            const int32 SideIdx = (SideSign > 0) ? 1 : 0;
            const int32 Row = Survey.SampleIndex(StationM * 100.0);
            const double Lat = double(SideSign) * (Survey.Wall(Row, SideIdx) + LateralFromWallCm);
            const FVector Base = SpaRoadOffsetSurface(Survey, Row, Lat, 0.0);
            const FRotator YawOnly(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0);
            const FTransform Frame(YawOnly, FVector(Base.X, Base.Y, Base.Z + BaseZOffsetCm + SizeCm.Z * 0.5));
            const int32 Before = Out.Structures.Points.Num();
            AppendRotatedBox(Out.Structures, Frame, FVector::ZeroVector, SizeCm, Color);
            for (int32 K = Before; K < Out.Structures.Points.Num(); ++K)
            {
                const FVector& V = Out.Structures.Points[K];
                Out.Structures.UVs.Emplace((V.X + V.Y) * 0.002, V.Z * 0.002);
            }
        };

        const FLinearColor PlinthConcrete(0.42f, 0.43f, 0.44f);
        const FLinearColor PitWallConcrete(0.50f, 0.51f, 0.53f);

        // Low-profile architectural concrete paddock terraces & retaining foundations
        // seated flush below P1.2 landmarks so SM_SpaVenue_* Nanite tiles provide solid
        // hillside foundation support with zero crude Stage 1 block silhouettes.
        EmitStructureBox(6940.0, 2150.0, +1, FVector(18000.0, 2000.0, 220.0), -260.0, PlinthConcrete);
        EmitStructureBox(6950.0, 1450.0, -1, FVector(15200.0, 1750.0, 220.0), -260.0, PlinthConcrete);
        EmitStructureBox( 550.0, 2100.0, +1, FVector(16800.0, 1800.0, 260.0), -340.0, PlinthConcrete);
        // Low F1 Pit Wall concrete parapet backing the Pit Wall timing stands (strictly outside track wall)
        EmitStructureBox(6945.0,  220.0, +1, FVector(24000.0,  110.0, 118.0),  -35.0, PitWallConcrete);
    }

    // -----------------------------------------------------------------------
    // 8. P2 Single-Source-of-Truth 2048x2048 GroundMask + Sculpted Ardennes
    //    2.67 m Near-Field Nanite Terrain (within 125 m) + 8 m FarTerrain
    //    (zero overlap, watertight linear Z-stitching) + 4 m/16 m Chaos Collision
    // -----------------------------------------------------------------------
    FSpaGroundMask LocalMask;
    FSpaGroundMask& ActiveMask = OutMask ? *OutMask : LocalMask;
    BuildSpaGroundMask(Survey, Out, ActiveMask);

    FSpaTerrainEvaluator LocalEval;
    FSpaTerrainEvaluator& ActiveEval = OutTerrainEval ? *OutTerrainEval : LocalEval;
    ActiveEval.Initialize(Survey, &ActiveMask);

    {
        const FElevationFallbackGrid& Grid = Survey.ElevationFallback;
        if (Grid.IsValid())
        {
            const int32 NX = Grid.NX;
            const int32 NY = Grid.NY;
            const int32 CellX = NX - 1;
            const int32 CellY = NY - 1;
            constexpr int32 Sub = FSpaTerrainEvaluator::NearSubdiv; // 8.0 m / 3 = 2.667 m!

            // Classify which 8 m coarse cells lie inside the 125 m NearTerrain corridor
            // (Tier 2 = within 56 m for 4 m Chaos collision; Tier 1 = 56..125 m).
            TArray<uint8> NearCellTier;
            NearCellTier.SetNumZeroed(CellX * CellY);
            TArray<int32> RowMinCx, RowMaxCx;
            RowMinCx.Init(CellX, CellY);
            RowMaxCx.Init(-1, CellY);

            ParallelFor(CellY, [&](int32 Cy)
            {
                const double Y = Grid.BoundsCm.Min.Y + (double(Cy) + 0.5) * Grid.CellCm;
                int32 LocalMin = CellX, LocalMax = -1;
                uint8* RowTier = NearCellTier.GetData() + Cy * CellX;
                for (int32 Cx = 0; Cx < CellX; ++Cx)
                {
                    const double X = Grid.BoundsCm.Min.X + (double(Cx) + 0.5) * Grid.CellCm;
                    double AbsDistCm = 1e6;
                    ActiveEval.EvalZCm(X, Y, &AbsDistCm);
                    if (AbsDistCm <= FSpaTerrainEvaluator::NearCorridorCm)
                    {
                        RowTier[Cx] = (AbsDistCm <= 5600.0) ? 2u : 1u;
                        LocalMin = FMath::Min(LocalMin, Cx);
                        LocalMax = FMath::Max(LocalMax, Cx);
                    }
                }
                RowMinCx[Cy] = LocalMin;
                RowMaxCx[Cy] = LocalMax;
            });

            int32 MinCx = CellX, MaxCx = -1, MinCy = CellY, MaxCy = -1;
            for (int32 Cy = 0; Cy < CellY; ++Cy)
            {
                if (RowMaxCx[Cy] >= 0)
                {
                    MinCx = FMath::Min(MinCx, RowMinCx[Cy]);
                    MaxCx = FMath::Max(MaxCx, RowMaxCx[Cy]);
                    MinCy = FMath::Min(MinCy, Cy);
                    MaxCy = FMath::Max(MaxCy, Cy);
                }
            }

            auto MakeTerrainColor = [](double ZCm, double DistM) -> FColor
            {
                const float ElevFrac = float(FMath::Clamp(ZCm / 10220.0, 0.0, 1.0));
                const float ForestMix = float(FMath::SmoothStep(24.0, 105.0, DistM));
                FLinearColor Grass = FMath::Lerp(
                    TrackPalette::SpaTerrainMeadow,
                    TrackPalette::SpaTerrainDeepForest,
                    ForestMix);
                Grass *= FMath::Lerp(0.86f, 1.08f, ElevFrac);
                Grass.A = 1.f;
                return Grass.ToFColor(false);
            };

            // (A) Visual 8 m FarTerrain (omits active NearCells) + 2.67 m NearTerrain (watertight Z-stitched!)
            if (bBuildVisualTerrain)
            {
                TArray<double> CoarseZ;
                CoarseZ.SetNumUninitialized(NX * NY);
                TArray<FColor> CoarseCols;
                CoarseCols.SetNumUninitialized(NX * NY);
                ParallelFor(NY, [&](int32 Iy)
                {
                    const double Y = Grid.BoundsCm.Min.Y + double(Iy) * Grid.CellCm;
                    for (int32 Ix = 0; Ix < NX; ++Ix)
                    {
                        const double X = Grid.BoundsCm.Min.X + double(Ix) * Grid.CellCm;
                        double AbsDistCm = 1e6;
                        const double Z = ActiveEval.EvalZCm(X, Y, &AbsDistCm);
                        CoarseZ[Iy * NX + Ix] = Z;
                        CoarseCols[Iy * NX + Ix] = MakeTerrainColor(Z, FMath::Min(AbsDistCm * 0.01, 140.0));
                    }
                });

                // Emit 8 m FarTerrain omitting every cell owned by 2.67 m NearTerrain (ZERO overlap!)
                Out.Terrain.Points.Reserve(NX * NY);
                Out.Terrain.Normals.Reserve(NX * NY);
                Out.Terrain.Tangents.Reserve(NX * NY);
                Out.Terrain.UVs.Reserve(NX * NY);
                Out.Terrain.UV1.Reserve(NX * NY);
                Out.Terrain.Colors.Reserve(NX * NY);
                Out.Terrain.Indices.Reserve(CellX * CellY * 6);

                for (int32 Iy = 0; Iy < NY; ++Iy)
                {
                    const double Y = Grid.BoundsCm.Min.Y + double(Iy) * Grid.CellCm;
                    for (int32 Ix = 0; Ix < NX; ++Ix)
                    {
                        const double X = Grid.BoundsCm.Min.X + double(Ix) * Grid.CellCm;
                        const double Z = CoarseZ[Iy * NX + Ix];
                        const int32 IxL = FMath::Max(0, Ix - 1), IxR = FMath::Min(NX - 1, Ix + 1);
                        const int32 IyD = FMath::Max(0, Iy - 1), IyU = FMath::Min(NY - 1, Iy + 1);
                        const double DX = FMath::Max(1.0, double(IxR - IxL) * Grid.CellCm);
                        const double DY = FMath::Max(1.0, double(IyU - IyD) * Grid.CellCm);
                        const double DzDx = (CoarseZ[Iy * NX + IxR] - CoarseZ[Iy * NX + IxL]) / DX;
                        const double DzDy = (CoarseZ[IyU * NX + Ix] - CoarseZ[IyD * NX + Ix]) / DY;
                        const FVector Nrm = FVector(-DzDx, -DzDy, 1.0).GetSafeNormal();
                        const FVector Tang = (FVector::ForwardVector - Nrm * (FVector::ForwardVector | Nrm)).GetSafeNormal();

                        Out.Terrain.Points.Emplace(X, Y, Z);
                        Out.Terrain.Normals.Add(Nrm);
                        Out.Terrain.Tangents.Emplace(Tang.IsNearlyZero() ? FVector::ForwardVector : Tang, false);
                        Out.Terrain.UVs.Emplace(X * 0.001, Y * 0.001);
                        Out.Terrain.UV1.Emplace(0.0, 0.0);
                        Out.Terrain.Colors.Add(CoarseCols[Iy * NX + Ix]);
                    }
                }
                for (int32 Cy = 0; Cy < CellY; ++Cy)
                {
                    for (int32 Cx = 0; Cx < CellX; ++Cx)
                    {
                        if (NearCellTier[Cy * CellX + Cx] != 0u) continue;
                        const int32 I00 = Cy * NX + Cx;
                        const int32 I10 = I00 + 1;
                        const int32 I01 = I00 + NX;
                        const int32 I11 = I01 + 1;
                        Out.Terrain.Indices.Append({I00, I11, I10, I00, I01, I11});
                    }
                }

                // Emit 2.67 m High-Precision NearTerrain on one shared fine lattice with exact
                // finite-difference normals and watertight linear Z-stitching along FarTerrain edges!
                if (MinCx <= MaxCx && MinCy <= MaxCy)
                {
                    const int32 FineW = (MaxCx - MinCx + 1) * Sub + 1;
                    const int32 FineH = (MaxCy - MinCy + 1) * Sub + 1;
                    const double FineStep = Grid.CellCm / double(Sub);
                    const double FineMinX = Grid.BoundsCm.Min.X + double(MinCx) * Grid.CellCm;
                    const double FineMinY = Grid.BoundsCm.Min.Y + double(MinCy) * Grid.CellCm;

                    TArray<uint8> ActiveFine;
                    ActiveFine.SetNumZeroed(FineW * FineH);
                    int32 ActiveCellCount = 0;
                    for (int32 Cy = MinCy; Cy <= MaxCy; ++Cy)
                    {
                        for (int32 Cx = MinCx; Cx <= MaxCx; ++Cx)
                        {
                            if (NearCellTier[Cy * CellX + Cx] == 0u) continue;
                            ++ActiveCellCount;
                            const int32 Fx0 = (Cx - MinCx) * Sub;
                            const int32 Fy0 = (Cy - MinCy) * Sub;
                            for (int32 Dy = 0; Dy <= Sub; ++Dy)
                                for (int32 Dx = 0; Dx <= Sub; ++Dx)
                                    ActiveFine[(Fy0 + Dy) * FineW + (Fx0 + Dx)] = 1u;
                        }
                    }

                    TArray<double> FineZ;
                    FineZ.SetNumZeroed(FineW * FineH);
                    TArray<uint8> FineSmoothMask;
                    FineSmoothMask.SetNumZeroed(FineW * FineH);
                    TArray<FColor> FineCols;
                    FineCols.SetNumZeroed(FineW * FineH);
                    TArray<int32> FineVertIdx;
                    FineVertIdx.Init(INDEX_NONE, FineW * FineH);

                    ParallelFor(FineH, [&](int32 Fy)
                    {
                        const double Y = FineMinY + double(Fy) * FineStep;
                        for (int32 Fx = 0; Fx < FineW; ++Fx)
                        {
                            const int32 K = Fy * FineW + Fx;
                            if (!ActiveFine[K]) continue;
                            const double X = FineMinX + double(Fx) * FineStep;
                            double AbsDistCm = 1e6;
                            double ClearWallM = 1e4;
                            const double Z = ActiveEval.EvalZCm(X, Y, &AbsDistCm, &ClearWallM);
                            FineZ[K] = Z;
                            FineSmoothMask[K] = (ClearWallM > 2.6 && AbsDistCm < 11200.0) ? 1u : 0u;
                            FineCols[K] = MakeTerrainColor(Z, FMath::Min(AbsDistCm * 0.01, 140.0));
                        }
                    });

                    // 2 passes of gentle 3x3 binomial smoothing strictly on interior open-grass sculpted
                    // vertices (ClearWallM > 2.6 m) so 45-deg diagonal rock-cut slopes & terraced banks
                    // render buttery-smooth with zero grid stair-stepping, before watertight FarTerrain stitching!
                    TArray<double> FineZScratch = FineZ;
                    for (int32 Pass = 0; Pass < 2; ++Pass)
                    {
                        for (int32 Fy = 1; Fy < FineH - 1; ++Fy)
                        {
                            for (int32 Fx = 1; Fx < FineW - 1; ++Fx)
                            {
                                const int32 K = Fy * FineW + Fx;
                                if (!FineSmoothMask[K]) continue;
                                // Require all 8 neighbors active so boundary edges stay untouched
                                if (!ActiveFine[(Fy - 1) * FineW + (Fx - 1)] || !ActiveFine[(Fy - 1) * FineW + Fx] ||
                                    !ActiveFine[(Fy - 1) * FineW + (Fx + 1)] || !ActiveFine[Fy * FineW + (Fx - 1)] ||
                                    !ActiveFine[Fy * FineW + (Fx + 1)] || !ActiveFine[(Fy + 1) * FineW + (Fx - 1)] ||
                                    !ActiveFine[(Fy + 1) * FineW + Fx] || !ActiveFine[(Fy + 1) * FineW + (Fx + 1)])
                                {
                                    continue;
                                }
                                const double S =
                                    4.0 * FineZ[K] +
                                    2.0 * (FineZ[K - 1] + FineZ[K + 1] + FineZ[K - FineW] + FineZ[K + FineW]) +
                                    1.0 * (FineZ[K - FineW - 1] + FineZ[K - FineW + 1] + FineZ[K + FineW - 1] + FineZ[K + FineW + 1]);
                                FineZScratch[K] = S * (1.0 / 16.0);
                            }
                        }
                        Swap(FineZ, FineZScratch);
                    }

                    // Watertight linear Z-stitching along every coarse 8 m boundary edge bordering FarTerrain
                    for (int32 Cy = MinCy; Cy <= MaxCy; ++Cy)
                    {
                        for (int32 Cx = MinCx; Cx <= MaxCx; ++Cx)
                        {
                            if (NearCellTier[Cy * CellX + Cx] == 0u) continue;
                            const int32 Fx0 = (Cx - MinCx) * Sub;
                            const int32 Fy0 = (Cy - MinCy) * Sub;
                            const double Z00 = CoarseZ[Cy * NX + Cx];
                            const double Z10 = CoarseZ[Cy * NX + (Cx + 1)];
                            const double Z01 = CoarseZ[(Cy + 1) * NX + Cx];
                            const double Z11 = CoarseZ[(Cy + 1) * NX + (Cx + 1)];

                            if (Cy == 0 || NearCellTier[(Cy - 1) * CellX + Cx] == 0u)
                                for (int32 Dx = 0; Dx <= Sub; ++Dx)
                                    FineZ[Fy0 * FineW + (Fx0 + Dx)] = FMath::Lerp(Z00, Z10, double(Dx) / double(Sub));
                            if (Cy + 1 >= CellY || NearCellTier[(Cy + 1) * CellX + Cx] == 0u)
                                for (int32 Dx = 0; Dx <= Sub; ++Dx)
                                    FineZ[(Fy0 + Sub) * FineW + (Fx0 + Dx)] = FMath::Lerp(Z01, Z11, double(Dx) / double(Sub));
                            if (Cx == 0 || NearCellTier[Cy * CellX + (Cx - 1)] == 0u)
                                for (int32 Dy = 0; Dy <= Sub; ++Dy)
                                    FineZ[(Fy0 + Dy) * FineW + Fx0] = FMath::Lerp(Z00, Z01, double(Dy) / double(Sub));
                            if (Cx + 1 >= CellX || NearCellTier[Cy * CellX + (Cx + 1)] == 0u)
                                for (int32 Dy = 0; Dy <= Sub; ++Dy)
                                    FineZ[(Fy0 + Dy) * FineW + (Fx0 + Sub)] = FMath::Lerp(Z10, Z11, double(Dy) / double(Sub));
                        }
                    }

                    const int32 EstVerts = ActiveCellCount * Sub * Sub;
                    Out.NearTerrain.Points.Reserve(EstVerts);
                    Out.NearTerrain.Normals.Reserve(EstVerts);
                    Out.NearTerrain.Tangents.Reserve(EstVerts);
                    Out.NearTerrain.UVs.Reserve(EstVerts);
                    Out.NearTerrain.UV1.Reserve(EstVerts);
                    Out.NearTerrain.Colors.Reserve(EstVerts);
                    Out.NearTerrain.Indices.Reserve(ActiveCellCount * Sub * Sub * 6);

                    for (int32 Fy = 0; Fy < FineH; ++Fy)
                    {
                        const double Y = FineMinY + double(Fy) * FineStep;
                        for (int32 Fx = 0; Fx < FineW; ++Fx)
                        {
                            const int32 K = Fy * FineW + Fx;
                            if (!ActiveFine[K]) continue;
                            const double X = FineMinX + double(Fx) * FineStep;
                            const double Z = FineZ[K];

                            const int32 FxL = (Fx > 0 && ActiveFine[Fy * FineW + (Fx - 1)]) ? (Fx - 1) : Fx;
                            const int32 FxR = (Fx + 1 < FineW && ActiveFine[Fy * FineW + (Fx + 1)]) ? (Fx + 1) : Fx;
                            const int32 FyD = (Fy > 0 && ActiveFine[(Fy - 1) * FineW + Fx]) ? (Fy - 1) : Fy;
                            const int32 FyU = (Fy + 1 < FineH && ActiveFine[(Fy + 1) * FineW + Fx]) ? (Fy + 1) : Fy;
                            const double DX = FMath::Max(1.0, double(FxR - FxL) * FineStep);
                            const double DY = FMath::Max(1.0, double(FyU - FyD) * FineStep);
                            const double DzDx = (FxR > FxL) ? (FineZ[Fy * FineW + FxR] - FineZ[Fy * FineW + FxL]) / DX : 0.0;
                            const double DzDy = (FyU > FyD) ? (FineZ[FyU * FineW + Fx] - FineZ[FyD * FineW + Fx]) / DY : 0.0;
                            const FVector Nrm = FVector(-DzDx, -DzDy, 1.0).GetSafeNormal();
                            const FVector Tang = (FVector::ForwardVector - Nrm * (FVector::ForwardVector | Nrm)).GetSafeNormal();

                            const int32 VIdx = Out.NearTerrain.Points.Emplace(X, Y, Z);
                            Out.NearTerrain.Normals.Add(Nrm);
                            Out.NearTerrain.Tangents.Emplace(Tang.IsNearlyZero() ? FVector::ForwardVector : Tang, false);
                            Out.NearTerrain.UVs.Emplace(X * 0.001, Y * 0.001);
                            Out.NearTerrain.UV1.Emplace(0.0, 0.0);
                            Out.NearTerrain.Colors.Add(FineCols[K]);
                            FineVertIdx[K] = VIdx;
                        }
                    }

                    for (int32 Cy = MinCy; Cy <= MaxCy; ++Cy)
                    {
                        for (int32 Cx = MinCx; Cx <= MaxCx; ++Cx)
                        {
                            if (NearCellTier[Cy * CellX + Cx] == 0u) continue;
                            const int32 Fx0 = (Cx - MinCx) * Sub;
                            const int32 Fy0 = (Cy - MinCy) * Sub;
                            for (int32 Dy = 0; Dy < Sub; ++Dy)
                            {
                                for (int32 Dx = 0; Dx < Sub; ++Dx)
                                {
                                    const int32 I00 = FineVertIdx[(Fy0 + Dy) * FineW + (Fx0 + Dx)];
                                    const int32 I10 = FineVertIdx[(Fy0 + Dy) * FineW + (Fx0 + Dx + 1)];
                                    const int32 I01 = FineVertIdx[(Fy0 + Dy + 1) * FineW + (Fx0 + Dx)];
                                    const int32 I11 = FineVertIdx[(Fy0 + Dy + 1) * FineW + (Fx0 + Dx + 1)];
                                    if (I00 != INDEX_NONE && I10 != INDEX_NONE && I01 != INDEX_NONE && I11 != INDEX_NONE)
                                    {
                                        Out.NearTerrain.Indices.Append({I00, I11, I10, I00, I01, I11});
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // (B) Fast Off-Track Chaos TerrainCollision (hidden Section 5):
            //     4.0 m resolution within 56 m of centerline (exact swales & verge embankments),
            //     16.0 m across the remaining Ardennes valley!
            {
                const int32 Step = 2;
                const int32 GX = (NX - 1) / Step + 1;
                const int32 GY = (NY - 1) / Step + 1;
                TArray<double> FarZ;
                FarZ.SetNumUninitialized(GX * GY);
                ParallelFor(GY, [&](int32 Jy)
                {
                    const int32 Sy = FMath::Min(Jy * Step, NY - 1);
                    const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
                    for (int32 Jx = 0; Jx < GX; ++Jx)
                    {
                        const int32 Sx = FMath::Min(Jx * Step, NX - 1);
                        const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
                        FarZ[Jy * GX + Jx] = ActiveEval.EvalZCm(X, Y);
                    }
                });

                struct FHighResCell
                {
                    int32 Jx = 0;
                    int32 Jy = 0;
                    double X0 = 0.0, Y0 = 0.0, X1 = 0.0, Y1 = 0.0;
                    double SubZ[25]; // (CSub+1)*(CSub+1) = 5x5
                };
                TArray<FHighResCell> HighResCells;
                HighResCells.Reserve(2048);
                for (int32 Jy = 0; Jy < GY - 1; ++Jy)
                {
                    const int32 Cy0 = FMath::Min(Jy * Step, CellY - 1);
                    const int32 Cy1 = FMath::Min(Cy0 + 1, CellY - 1);
                    for (int32 Jx = 0; Jx < GX - 1; ++Jx)
                    {
                        const int32 Cx0 = FMath::Min(Jx * Step, CellX - 1);
                        const int32 Cx1 = FMath::Min(Cx0 + 1, CellX - 1);
                        const bool bHighRes =
                            (NearCellTier[Cy0 * CellX + Cx0] == 2u) || (NearCellTier[Cy0 * CellX + Cx1] == 2u) ||
                            (NearCellTier[Cy1 * CellX + Cx0] == 2u) || (NearCellTier[Cy1 * CellX + Cx1] == 2u);
                        if (bHighRes)
                        {
                            FHighResCell& C = HighResCells.AddDefaulted_GetRef();
                            C.Jx = Jx;
                            C.Jy = Jy;
                            C.X0 = Grid.BoundsCm.Min.X + double(Cx0) * Grid.CellCm;
                            C.Y0 = Grid.BoundsCm.Min.Y + double(Cy0) * Grid.CellCm;
                            C.X1 = Grid.BoundsCm.Min.X + double(FMath::Min(Cx0 + Step, NX - 1)) * Grid.CellCm;
                            C.Y1 = Grid.BoundsCm.Min.Y + double(FMath::Min(Cy0 + Step, NY - 1)) * Grid.CellCm;
                        }
                    }
                }
                ParallelFor(HighResCells.Num(), [&](int32 Idx)
                {
                    FHighResCell& C = HighResCells[Idx];
                    constexpr int32 CSub = 4;
                    for (int32 Sy = 0; Sy <= CSub; ++Sy)
                    {
                        const double Py = FMath::Lerp(C.Y0, C.Y1, double(Sy) / double(CSub));
                        for (int32 Sx = 0; Sx <= CSub; ++Sx)
                        {
                            const double Px = FMath::Lerp(C.X0, C.X1, double(Sx) / double(CSub));
                            C.SubZ[Sy * (CSub + 1) + Sx] = ActiveEval.EvalZCm(Px, Py);
                        }
                    }
                });

                TArray<int32> FarIdx;
                FarIdx.SetNumUninitialized(GX * GY);

                const int32 EstPts = GX * GY + HighResCells.Num() * 25;
                Out.TerrainCollision.Points.Reserve(EstPts);
                Out.TerrainCollision.Normals.Reserve(EstPts);
                Out.TerrainCollision.Tangents.Reserve(EstPts);
                Out.TerrainCollision.UVs.Reserve(EstPts);
                Out.TerrainCollision.UV1.Reserve(EstPts);
                Out.TerrainCollision.Colors.Reserve(EstPts);

                for (int32 Jy = 0; Jy < GY; ++Jy)
                {
                    const int32 Sy = FMath::Min(Jy * Step, NY - 1);
                    const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
                    for (int32 Jx = 0; Jx < GX; ++Jx)
                    {
                        const int32 Sx = FMath::Min(Jx * Step, NX - 1);
                        const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
                        const double Z = FarZ[Jy * GX + Jx];
                        const int32 VIdx = Out.TerrainCollision.Points.Emplace(X, Y, Z);
                        Out.TerrainCollision.Normals.Add(FVector::UpVector);
                        Out.TerrainCollision.Tangents.Emplace(FVector::ForwardVector, false);
                        Out.TerrainCollision.UVs.Emplace(X * 0.001, Y * 0.001);
                        Out.TerrainCollision.UV1.Emplace(0.0, 0.0);
                        Out.TerrainCollision.Colors.Add(FColor::White);
                        FarIdx[Jy * GX + Jx] = VIdx;
                    }
                }
                int32 HighResCursor = 0;
                for (int32 Jy = 0; Jy < GY - 1; ++Jy)
                {
                    for (int32 Jx = 0; Jx < GX - 1; ++Jx)
                    {
                        const bool bHighRes = (HighResCursor < HighResCells.Num())
                            && (HighResCells[HighResCursor].Jx == Jx)
                            && (HighResCells[HighResCursor].Jy == Jy);
                        if (!bHighRes)
                        {
                            const int32 I00 = FarIdx[Jy * GX + Jx];
                            const int32 I10 = FarIdx[Jy * GX + (Jx + 1)];
                            const int32 I01 = FarIdx[(Jy + 1) * GX + Jx];
                            const int32 I11 = FarIdx[(Jy + 1) * GX + (Jx + 1)];
                            Out.TerrainCollision.Indices.Append({I00, I11, I10, I00, I01, I11});
                        }
                        else
                        {
                            const FHighResCell& C = HighResCells[HighResCursor++];
                            constexpr int32 CSub = 4;
                            const int32 Base = Out.TerrainCollision.Points.Num();
                            const int32 Stride = CSub + 1;
                            for (int32 Sy = 0; Sy <= CSub; ++Sy)
                            {
                                const double Py = FMath::Lerp(C.Y0, C.Y1, double(Sy) / double(CSub));
                                for (int32 Sx = 0; Sx <= CSub; ++Sx)
                                {
                                    const double Px = FMath::Lerp(C.X0, C.X1, double(Sx) / double(CSub));
                                    const double Pz = C.SubZ[Sy * Stride + Sx];
                                    Out.TerrainCollision.Points.Emplace(Px, Py, Pz);
                                    Out.TerrainCollision.Normals.Add(FVector::UpVector);
                                    Out.TerrainCollision.Tangents.Emplace(FVector::ForwardVector, false);
                                    Out.TerrainCollision.UVs.Emplace(Px * 0.001, Py * 0.001);
                                    Out.TerrainCollision.UV1.Emplace(0.0, 0.0);
                                    Out.TerrainCollision.Colors.Add(FColor::White);
                                }
                            }
                            for (int32 Sy = 0; Sy < CSub; ++Sy)
                            {
                                for (int32 Sx = 0; Sx < CSub; ++Sx)
                                {
                                    const int32 A = Base + Sy * Stride + Sx;
                                    const int32 B = A + 1;
                                    const int32 CIdx = A + Stride + 1;
                                    const int32 D = A + Stride;
                                    Out.TerrainCollision.Indices.Append({A, CIdx, B, A, D, CIdx});
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

namespace
{
constexpr uint8 SpaMaxDistThirds = 240u; // 240 * 0.25 m = 60.0 m at 75 cm cell pitch

void ComputeSpaDistanceField(const TArray<uint8>& Flags, int32 NX, int32 NY,
                             uint8 TargetMask, bool bZeroIsTarget, TArray<uint8>& OutDist)
{
    OutDist.SetNumUninitialized(NX * NY);
    for (int32 I = 0; I < NX * NY; ++I)
    {
        const bool bHit = bZeroIsTarget ? (Flags[I] == 0u) : ((Flags[I] & TargetMask) != 0u);
        OutDist[I] = bHit ? 0u : SpaMaxDistThirds;
    }
    for (int32 Iy = 0; Iy < NY; ++Iy)
    {
        const int32 Row = Iy * NX;
        for (int32 Ix = 0; Ix < NX; ++Ix)
        {
            uint8 D = OutDist[Row + Ix];
            if (D == 0u) continue;
            if (Ix > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row + Ix - 1] + 3)));
            if (Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row - NX + Ix] + 3)));
            if (Ix > 0 && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row - NX + Ix - 1] + 4)));
            if (Ix + 1 < NX && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row - NX + Ix + 1] + 4)));
            OutDist[Row + Ix] = D;
        }
    }
    for (int32 Iy = NY - 1; Iy >= 0; --Iy)
    {
        const int32 Row = Iy * NX;
        for (int32 Ix = NX - 1; Ix >= 0; --Ix)
        {
            uint8 D = OutDist[Row + Ix];
            if (D == 0u) continue;
            if (Ix + 1 < NX) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row + Ix + 1] + 3)));
            if (Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row + NX + Ix] + 3)));
            if (Ix + 1 < NX && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row + NX + Ix + 1] + 4)));
            if (Ix > 0 && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SpaMaxDistThirds, OutDist[Row + NX + Ix - 1] + 4)));
            OutDist[Row + Ix] = D;
        }
    }
}

float SampleSpaBilinearM(const TArray<uint8>& Field, int32 NX, int32 NY, double Gx, double Gy)
{
    const double Cx = FMath::Clamp(Gx, 0.0, double(NX - 1));
    const double Cy = FMath::Clamp(Gy, 0.0, double(NY - 1));
    const int32 X0 = FMath::FloorToInt(Cx);
    const int32 Y0 = FMath::FloorToInt(Cy);
    const int32 X1 = FMath::Min(X0 + 1, NX - 1);
    const int32 Y1 = FMath::Min(Y0 + 1, NY - 1);
    const double Fx = Cx - X0;
    const double Fy = Cy - Y0;
    const double D00 = Field[Y0 * NX + X0];
    const double D10 = Field[Y0 * NX + X1];
    const double D01 = Field[Y1 * NX + X0];
    const double D11 = Field[Y1 * NX + X1];
    const double Top = D00 + (D10 - D00) * Fx;
    const double Bot = D01 + (D11 - D01) * Fx;
    return float((Top + (Bot - Top) * Fy) * FSpaGroundMask::DistUnitM);
}
} // namespace

void FSpaGroundMask::Initialize(const FBox& SurveyBoundsCm)
{
    constexpr double PadCm = 16000.0;
    MinX = FMath::FloorToDouble((SurveyBoundsCm.Min.X - PadCm) / CellCm) * CellCm;
    MaxX = FMath::CeilToDouble((SurveyBoundsCm.Max.X + PadCm) / CellCm) * CellCm;
    MinY = FMath::FloorToDouble((SurveyBoundsCm.Min.Y - PadCm) / CellCm) * CellCm;
    MaxY = FMath::CeilToDouble((SurveyBoundsCm.Max.Y + PadCm) / CellCm) * CellCm;
    NX = FMath::CeilToInt((MaxX - MinX) / CellCm) + 1;
    NY = FMath::CeilToInt((MaxY - MinY) / CellCm) + 1;
    Flags.Init(0u, NX * NY);
    bBuilt = false;
}

void FSpaGroundMask::MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag)
{
    if (Flags.IsEmpty() || Flag == 0u) return;
    const double LoX = FMath::Min3(A.X, B.X, C.X);
    const double HiX = FMath::Max3(A.X, B.X, C.X);
    const double LoY = FMath::Min3(A.Y, B.Y, C.Y);
    const double HiY = FMath::Max3(A.Y, B.Y, C.Y);
    if (HiX < MinX || LoX > MaxX || HiY < MinY || LoY > MaxY) return;

    const int32 Ix0 = FMath::Clamp(FMath::FloorToInt((LoX - MinX) / CellCm), 0, NX - 1);
    const int32 Ix1 = FMath::Clamp(FMath::FloorToInt((HiX - MinX) / CellCm), 0, NX - 1);
    const int32 Iy0 = FMath::Clamp(FMath::FloorToInt((LoY - MinY) / CellCm), 0, NY - 1);
    const int32 Iy1 = FMath::Clamp(FMath::FloorToInt((HiY - MinY) / CellCm), 0, NY - 1);

    const double ABx = B.X - A.X, ABy = B.Y - A.Y;
    const double BCx = C.X - B.X, BCy = C.Y - B.Y;
    const double CAx = A.X - C.X, CAy = A.Y - C.Y;
    const double Area2 = ABx * (C.Y - A.Y) - ABy * (C.X - A.X);
    if (FMath::Abs(Area2) < 1.0)
    {
        for (int32 Iy = Iy0; Iy <= Iy1; ++Iy)
            for (int32 Ix = Ix0; Ix <= Ix1; ++Ix)
                Flags[Iy * NX + Ix] |= Flag;
        return;
    }
    const double Sign = Area2 > 0.0 ? 1.0 : -1.0;
    const double PadFactor = (Flag == FlagStructure) ? 0.55 : 0.18;
    const double PadAB = PadFactor * CellCm * FMath::Sqrt(ABx * ABx + ABy * ABy);
    const double PadBC = PadFactor * CellCm * FMath::Sqrt(BCx * BCx + BCy * BCy);
    const double PadCA = PadFactor * CellCm * FMath::Sqrt(CAx * CAx + CAy * CAy);

    for (int32 Iy = Iy0; Iy <= Iy1; ++Iy)
    {
        const double Py = MinY + (Iy + 0.5) * CellCm;
        const int32 Row = Iy * NX;
        for (int32 Ix = Ix0; Ix <= Ix1; ++Ix)
        {
            const double Px = MinX + (Ix + 0.5) * CellCm;
            if (Sign * (ABx * (Py - A.Y) - ABy * (Px - A.X)) < -PadAB) continue;
            if (Sign * (BCx * (Py - B.Y) - BCy * (Px - B.X)) < -PadBC) continue;
            if (Sign * (CAx * (Py - C.Y) - CAy * (Px - C.X)) < -PadCA) continue;
            Flags[Row + Ix] |= Flag;
        }
    }
}

void FSpaGroundMask::MarkBatch(const FBatch& Batch, uint8 Flag)
{
    if (Flag == 0u || Flags.IsEmpty()) return;
    for (int32 I = 0; I + 2 < Batch.Indices.Num(); I += 3)
    {
        MarkTriangle(Batch.Points[Batch.Indices[I]],
                     Batch.Points[Batch.Indices[I + 1]],
                     Batch.Points[Batch.Indices[I + 2]], Flag);
    }
}

void FSpaGroundMask::Finalize()
{
    if (Flags.IsEmpty()) return;
    ParallelFor(4, [this](int32 JobIdx)
    {
        switch (JobIdx)
        {
        case 0: ComputeSpaDistanceField(Flags, NX, NY, FlagPaved | FlagGravel | FlagRoad, false, DistBorder); break;
        case 1: ComputeSpaDistanceField(Flags, NX, NY, FlagStructure, false, DistBarrier); break;
        case 2: ComputeSpaDistanceField(Flags, NX, NY, FlagGravel, false, DistGravel); break;
        case 3: ComputeSpaDistanceField(Flags, NX, NY, 0u, true, DistGrass); break;
        default: break;
        }
    });
    bBuilt = true;
}

uint8 FSpaGroundMask::SampleFlags(double X, double Y) const
{
    if (Flags.IsEmpty()) return 0u;
    const int32 Ix = FMath::FloorToInt((X - MinX) / CellCm);
    const int32 Iy = FMath::FloorToInt((Y - MinY) / CellCm);
    if (Ix < 0 || Ix >= NX || Iy < 0 || Iy >= NY) return 0u;
    return Flags[Iy * NX + Ix];
}

float FSpaGroundMask::BorderDistM(double X, double Y) const
{
    if (!bBuilt || DistBorder.IsEmpty()) return 999.0f;
    return SampleSpaBilinearM(DistBorder, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FSpaGroundMask::BarrierDistM(double X, double Y) const
{
    if (!bBuilt || DistBarrier.IsEmpty()) return 999.0f;
    return SampleSpaBilinearM(DistBarrier, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FSpaGroundMask::GravelDistM(double X, double Y) const
{
    if (!bBuilt || DistGravel.IsEmpty()) return 999.0f;
    return SampleSpaBilinearM(DistGravel, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

TArrayView<const FSpaTyreZoneDef> GetSpaTyreZones()
{
    return MakeArrayView(SpaTyreZones, UE_ARRAY_COUNT(SpaTyreZones));
}

double SpaKerbBaseProfileCm(double AcrossCm)
{
    return SpaKerbBaseHeightCm(AcrossCm);
}

FLinearColor FSpaGroundMask::DistanceTextureBounds() const
{
    return FLinearColor(
        float(MinX),
        float(MinY),
        float(1.0 / FMath::Max(1.0, MaxX - MinX)),
        float(1.0 / FMath::Max(1.0, MaxY - MinY)));
}

void FSpaGroundMask::BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const
{
    OutPixels.Reset();
    if (!bBuilt || DistBorder.IsEmpty() || DistBarrier.IsEmpty() ||
        DistGravel.IsEmpty() || DistGrass.IsEmpty())
    {
        return;
    }

    constexpr int32 Size = 2048;
    OutPixels.SetNumUninitialized(Size * Size);
    FColor* Pixels = OutPixels.GetData();
    const double ScaleX = double(NX - 1) / double(Size);
    const double ScaleY = double(NY - 1) / double(Size);
    ParallelFor(Size, [&](int32 Ty)
    {
        const double Gy = (double(Ty) + 0.5) * ScaleY;
        FColor* RowOut = Pixels + Ty * Size;
        for (int32 Tx = 0; Tx < Size; ++Tx)
        {
            const double Gx = (double(Tx) + 0.5) * ScaleX;
            const float BorderN  = FMath::Clamp(SampleSpaBilinearM(DistBorder,  NX, NY, Gx, Gy) / 16.0f, 0.0f, 1.0f);
            const float BarrierN = FMath::Clamp(SampleSpaBilinearM(DistBarrier, NX, NY, Gx, Gy) / 10.0f, 0.0f, 1.0f);
            const float GravelN  = FMath::Clamp(SampleSpaBilinearM(DistGravel,  NX, NY, Gx, Gy) / 12.0f, 0.0f, 1.0f);
            const float GrassN   = FMath::Clamp(SampleSpaBilinearM(DistGrass,   NX, NY, Gx, Gy) / 32.0f, 0.0f, 1.0f);
            RowOut[Tx] = FColor(
                uint8(FMath::RoundToInt(BorderN  * 255.0f)),
                uint8(FMath::RoundToInt(BarrierN * 255.0f)),
                uint8(FMath::RoundToInt(GravelN  * 255.0f)),
                uint8(FMath::RoundToInt(GrassN   * 255.0f)));
        }
    });
}

UTexture2D* FSpaGroundMask::CreateDistanceTexture(UObject* Outer) const
{
    TArray<FColor> Pixels;
    BuildDistanceTexturePixels(Pixels);
    if (Pixels.IsEmpty())
    {
        return nullptr;
    }
    UTexture2D* Tex = TourTrackCache::CreateGroundMaskTextureFromPixels(Outer, TEXT("T_SpaGroundMask"), 2048, Pixels);
    if (Tex)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR Spa GroundMask distance texture built %dx%d BGRA8 (grid=%dx%d)"),
               2048, 2048, NX, NY);
    }
    return Tex;
}

bool LoadSpaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                         UProceduralMeshComponent* TerrainRoot, FSpaNaniteLoadResult& OutResult)
{
    OutResult = FSpaNaniteLoadResult{};
    const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Spa") / TEXT("VenueNanite.manifest");
    FString Text;
    if (!FFileHelper::LoadFileToString(Text, *ManifestPath))
        return false;

    TArray<FString> Lines;
    Text.ParseIntoArrayLines(Lines, true);
    int32 LoadedCount = 0;
    for (const FString& RawLine : Lines)
    {
        const FString Line = RawLine.TrimStartAndEnd();
        if (Line.IsEmpty() || Line.StartsWith(TEXT("#")) || Line.StartsWith(TEXT("VERSION")))
            continue;

        TArray<FString> Parts;
        Line.ParseIntoArrayWS(Parts);
        if (Parts.Num() < 6) continue;

        const FString& Category = Parts[0];
        const FString& AssetName = Parts[1];
        const FVector Origin(FCString::Atod(*Parts[2]), FCString::Atod(*Parts[3]), FCString::Atod(*Parts[4]));
        const FString AssetPath = FString::Printf(TEXT("/Game/Track/Spa/Nanite/%s.%s"), *AssetName, *AssetName);
        UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, *AssetPath);
        if (!Mesh)
        {
            UE_LOG(LogTemp, Warning, TEXT("LoadSpaNaniteAssets: Missing cooked Nanite asset %s"), *AssetPath);
            continue;
        }

        const bool bIsNearTerrain = (Category == TEXT("NearTerrain"));
        const bool bIsTerrain = (Category == TEXT("Terrain")) || bIsNearTerrain;
        const int32 EntryTris = FCString::Atoi(*Parts[5]);
        USceneComponent* ParentComp = bIsTerrain ? static_cast<USceneComponent*>(TerrainRoot)
                                                 : static_cast<USceneComponent*>(VisualRoot);
        UStaticMeshComponent* Comp = NewObject<UStaticMeshComponent>(&Track, FName(*AssetName));
        Comp->SetMobility(EComponentMobility::Static);
        Comp->SetupAttachment(ParentComp);
        Comp->SetRelativeLocation(Origin);
        Comp->SetStaticMesh(Mesh);
        Comp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Comp->SetGenerateOverlapEvents(false);
        Comp->SetCanEverAffectNavigation(false);
        Comp->SetCastShadow(!bIsTerrain);
        Comp->bAffectDistanceFieldLighting = !bIsTerrain;
        Comp->bVisibleInRayTracing = !bIsTerrain;
        Comp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        Comp->RegisterComponent();

        if (Category == TEXT("Guardrail"))
        {
            OutResult.bLoadedGuardrails = true;
            ++OutResult.GuardrailTileCount;
            OutResult.GuardrailComponents.Add(Comp);
        }
        else if (Category == TEXT("TyreWall"))
        {
            OutResult.bLoadedTyreWalls = true;
            ++OutResult.TyreWallTileCount;
            OutResult.TyreWallComponents.Add(Comp);
        }
        else if (Category == TEXT("Structure"))
        {
            OutResult.bLoadedStructures = true;
            ++OutResult.StructureTileCount;
            OutResult.StructureComponents.Add(Comp);
        }
        else if (bIsNearTerrain)
        {
            OutResult.bLoadedNearTerrain = true;
            ++OutResult.NearTerrainTileCount;
            OutResult.NearTerrainTriCount += EntryTris;
            OutResult.NearTerrainComponents.Add(Comp);
        }
        else if (bIsTerrain)
        {
            OutResult.bLoadedTerrain = true;
            ++OutResult.TerrainTileCount;
            OutResult.TerrainComponents.Add(Comp);
        }
        ++LoadedCount;
    }

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Spa Nanite loaded=%d (guardrail=%d tyre=%d struct=%d farTerrain=%d nearTerrain=%d[%d tris])"),
           LoadedCount, OutResult.GuardrailTileCount, OutResult.TyreWallTileCount,
           OutResult.StructureTileCount, OutResult.TerrainTileCount,
           OutResult.NearTerrainTileCount, OutResult.NearTerrainTriCount);
    return LoadedCount > 0;
}
} // namespace TourCircuit
