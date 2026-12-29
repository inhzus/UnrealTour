#include "SuzukaCircuitBuilder.h"
#include "TourTrack.h"
#include "TourTrackCache.h"
#include "TourTrackSceneryCommon.h"
#include "TourTrackWetness.h"
#include "Async/ParallelFor.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"

namespace TourCircuit
{
namespace
{
static constexpr FSurveyRow3D SuzukaSurveyRows[] = {
#include "SuzukaSurvey.inl"
};
static_assert(UE_ARRAY_COUNT(SuzukaSurveyRows) == SuzukaSamples, "SuzukaSurvey.inl sample count mismatch");

// Named SI/cm architectural constants for Suzuka Wave 1B geometry.
constexpr double SuzukaKerbWidthCm              = 103.0;  // [Real] FIA corrugated kerb width (cm)
constexpr double SuzukaKerbPeakHeightCm         = 4.95;   // [Real] FIA sawtooth kerb peak height <= 5.5 cm
constexpr double SuzukaMaxShoulderOuterCm       = 207.0;  // [Real] Maximum verge shoulder width outside white line (cm)
constexpr double SuzukaMinGravelPavedMarginCm   = 150.0;  // [Real] >= 1.5 m paved apron inside gravel traps beyond shoulder
constexpr double SuzukaCrossoverGravelClearM    = 80.0;   // [Real] Zero gravel within +/-80 m of crossover center
constexpr double SuzukaParapetHeightCm          = 135.0;  // [Real] 1.35 m solid continuous concrete Jersey parapet wall
constexpr double SuzukaWallThickCm              = 48.0;   // [Real] Perimeter barrier thickness (cm)
constexpr double SuzukaDefaultWallEmbedCm       = -35.0;  // [Real] Regular Armco terrain embed (cm)
constexpr double SuzukaBridgeDeckTopDropCm      = 8.0;    // [Tuned] Clearance below road tarmac to prevent Z-fighting (cm)
constexpr double SuzukaAbutmentTerrainEmbedCm   = 150.0;  // [Real] -1.5 m bridge abutment & retaining wall terrain embed (cm)
constexpr double SuzukaUnderpassWallClearCm     = 58.0;   // [Real] Retaining wall setback strictly outside underpass barrier (cm)
constexpr double SuzukaUnderpassPierClearCm     = 1150.0; // [Real] Min 2D XY distance from underpass CL to overpass piers (cm)
constexpr double SuzukaBridgeSpanPadStartM      = 7.0;    // [Tuned] Bridge girder approach overlap before OverpassStartM (m)
constexpr double SuzukaBridgeSpanPadEndM        = 6.0;    // [Tuned] Bridge girder approach overlap after OverpassEndM (m)

double SuzukaEnvelopeWrap(double D, double LengthCm, double Start, double End, double Blend)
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
double SuzukaKerbBaseHeightCm(double AcrossCm) { return EvalFiaKerbBaseHeightCm(AcrossCm); }
double SuzukaKerbWave(double SubFrac) { return EvalFiaKerbSawtoothWave(SubFrac); }
double SuzukaKerbHeightCm(double AcrossCm, double KerbEnv, double SubFrac)
{
    return EvalFiaKerbHeightClampedCm(AcrossCm, KerbEnv, SubFrac);
}

bool LoadSuzukaTerrainFallbackBin(const FString& Path, FElevationFallbackGrid& OutGrid)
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

void SynthesizeSuzukaFallbackGrid(const FTourCircuitSurvey& Survey, FElevationFallbackGrid& OutGrid)
{
    const double PadCm = 36000.0;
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
                const double StM = Survey.StationsCm[K] * 0.01;
                if (StM >= SuzukaMeta::OverpassTerrainExclStartM && StM <= SuzukaMeta::OverpassTerrainExclEndM)
                    continue;
                const FVector& P = Survey.Line[K];
                const double D2 = FMath::Square(X - P.X) + FMath::Square(Y - P.Y);
                if (D2 < BestD2)
                {
                    BestD2 = D2;
                    BestZ = P.Z;
                }
            }
            OutGrid.HeightsCm[Iy * OutGrid.NX + Ix] = float(BestZ - 22.0);
        }
    }
}

void SuzukaAppendQuadWithUV(FBatch& Batch, const FVector& P0, const FVector& P1, const FVector& P2, const FVector& P3,
                      const FLinearColor& Col, double U0, double U1, double V0, double V1)
{
    Batch.Quad(P0, P1, P2, P3, Col);
    Batch.UVs.Emplace(U0, V0);
    Batch.UVs.Emplace(U1, V0);
    Batch.UVs.Emplace(U1, V1);
    Batch.UVs.Emplace(U0, V1);
}

void SuzukaAppendWallStrip(FBatch& Batch, const TArray<FVector>& InnerBot, const TArray<FVector>& InnerTop,
                     const TArray<FVector>& OuterTop, const TArray<FVector>& OuterBot,
                     const TArray<FLinearColor>& FaceColors, const FLinearColor& TopColor,
                     bool bClosedLoop, bool bAlternateRedWhite = false)
{
    const int32 N = InnerBot.Num();
    if (N < 2) return;
    const int32 SegCount = bClosedLoop ? N : (N - 1);

    for (int32 I = 0; I < SegCount; ++I)
    {
        const int32 J = (I + 1) % N;
        const FLinearColor BaseCol = FaceColors.IsValidIndex(I) ? FaceColors[I] : TrackPalette::BarrierDefaultGray;
        const FLinearColor Col = bAlternateRedWhite
            ? (((I / 2) % 2 == 0) ? TrackPalette::SuzukaBarrierStripeRed : TrackPalette::SuzukaBarrierStripeWhite)
            : BaseCol;
        const double U0 = double(I) * 0.5;
        const double U1 = double(I + 1) * 0.5;
        SuzukaAppendQuadWithUV(Batch, InnerBot[I], InnerBot[J], InnerTop[J], InnerTop[I], Col, U0, U1, 0.0, 1.0);
        SuzukaAppendQuadWithUV(Batch, InnerTop[I], InnerTop[J], OuterTop[J], OuterTop[I], TopColor, U0, U1, 0.0, 0.4);
        SuzukaAppendQuadWithUV(Batch, OuterTop[I], OuterTop[J], OuterBot[J], OuterBot[I], BaseCol * 0.76f, U0, U1, 0.0, 1.0);
        SuzukaAppendQuadWithUV(Batch, OuterBot[I], OuterBot[J], InnerBot[J], InnerBot[I], BaseCol * 0.55f, U0, U1, 0.0, 0.4);
    }
    if (!bClosedLoop)
    {
        const FLinearColor EndCol = FaceColors.IsEmpty() ? TrackPalette::BarrierDefaultGray : FaceColors[0];
        SuzukaAppendQuadWithUV(Batch, OuterBot[0], InnerBot[0], InnerTop[0], OuterTop[0], EndCol * 0.8f, 0.0, 0.5, 0.0, 1.0);
        const int32 L = N - 1;
        SuzukaAppendQuadWithUV(Batch, InnerBot[L], OuterBot[L], OuterTop[L], InnerTop[L], EndCol * 0.8f, 0.0, 0.5, 0.0, 1.0);
    }
}

void SuzukaAppendStructureBoxWithUV(FBatch& Batch, const FTransform& Frame, const FVector& LocalCenter,
                              const FVector& SizeCm, const FLinearColor& Color)
{
    const int32 Before = Batch.Points.Num();
    Batch.TransformedBox(Frame, LocalCenter, SizeCm, Color);
    for (int32 K = Before; K < Batch.Points.Num(); ++K)
    {
        const FVector& V = Batch.Points[K];
        Batch.UVs.Emplace((V.X + V.Y) * 0.002, V.Z * 0.002);
    }
}

double Distance2DToUnderpassCenterline(const FTourCircuitSurvey& Survey, const FVector2D& PtCm)
{
    const int32 N = Survey.NumSamples();
    const int32 I0 = FMath::Clamp(Survey.SampleIndex((SuzukaMeta::UnderpassStartM - 15.0) * 100.0), 0, N - 1);
    const int32 I1 = FMath::Clamp(Survey.SampleIndex((SuzukaMeta::UnderpassEndM + 15.0) * 100.0), 0, N - 1);
    double BestD2 = TNumericLimits<double>::Max();
    for (int32 I = I0; I <= I1; ++I)
    {
        const FVector& P = Survey.Line[I];
        const double D2 = FMath::Square(PtCm.X - P.X) + FMath::Square(PtCm.Y - P.Y);
        BestD2 = FMath::Min(BestD2, D2);
    }
    return FMath::Sqrt(BestD2);
}

bool IsOverpassStationM(double StM, double PadStartM = 0.0, double PadEndM = 0.0)
{
    return StM >= (SuzukaMeta::OverpassStartM - PadStartM) && StM <= (SuzukaMeta::OverpassEndM + PadEndM);
}
} // namespace

double SuzukaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm)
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

FVector SuzukaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm, double ExtraUpCm)
{
    const int32 W = Survey.WrapIndex(Row);
    const FVector Fwd2D = Survey.Along2D(W);
    const FVector FlatRight(-Fwd2D.Y, Fwd2D.X, 0.0);
    const FVector Base = Survey.Line[W] + FlatRight * LateralCm;
    const double SurfZ = SuzukaRoadSurfaceZCm(Survey, W, LateralCm);
    const FVector RoadN = Survey.RoadUp(W);
    return FVector(Base.X, Base.Y, SurfZ) + RoadN * ExtraUpCm;
}

TSharedRef<const FTourCircuitSurvey> BuildSuzukaSurvey()
{
    TSharedRef<FTourCircuitSurvey> Out = MakeShared<FTourCircuitSurvey>();
    TArray<FSurveyRow3D> Rows;
    Rows.Append(SuzukaSurveyRows, SuzukaSamples);

    Out->BuildFromRows(Rows, {});

    TArray<FBendSpec> Bends;
    Bends.Reserve(UE_ARRAY_COUNT(SuzukaMeta::CornerDefs));
    const double Spacing = Out->SpacingCm;
    for (const SuzukaMeta::FSuzukaCornerMeta& C : SuzukaMeta::CornerDefs)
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
        Spec.Name = FName(C.Id);
        Spec.EntryCm = C.EntryM * 100.0;
        Spec.ExitCm = C.ExitM * 100.0;
        Spec.SignedAngleRad = double(C.Sign) * MaxCurv * (Spec.ExitCm - Spec.EntryCm);
        Spec.MinRadiusM = C.MinRadiusM;
        Spec.bHasInnerKerb = C.bHasInnerKerb;
        Spec.bHasOuterKerb = C.bHasOuterKerb;
        Bends.Add(Spec);
    }

    Out->Bends = MoveTemp(Bends);
    Out->NominalHalfWidthCm = 665.0; // ~13.3 m average FIA width (12.01-15.80 m)
    Out->FieldHeightCm = -5.0;
    Out->bHasFlatFallbackGround = false;
    Out->OutOfWorldDropMarginCm = 600.0;

    // Official Suzuka Crimson Red (#A80605) & Off-White (#D6D4CC) FIA Kerbs + Emerald Astroturf
    Out->KerbStyle.WidthCm = SuzukaKerbWidthCm;
    Out->KerbStyle.PeakHeightCm = SuzukaKerbPeakHeightCm;
    Out->KerbStyle.RibPitchCm = 66.7;
    Out->KerbStyle.InnerLipCm = 14.0;
    Out->KerbStyle.PrimaryColor = TrackPalette::SuzukaKerbCrimson;
    Out->KerbStyle.SecondaryColor = TrackPalette::SuzukaKerbOffWhite;
    Out->KerbStyle.AntiCutColor = TrackPalette::SuzukaAstroturf;
    Out->KerbStyle.bUseAntiCutAstro = true;

    // Single-source-of-truth FIA Standing-Start Grid (shared 1:1 with TourRaceSession & ATourDriver)
    Out->StartingGrid.MaxBoxes = SuzukaMeta::GridMaxBoxes;
    Out->StartingGrid.FirstBoxStationCm = SuzukaMeta::GridFirstBoxStationCm;
    Out->StartingGrid.LongitudinalStepCm = SuzukaMeta::GridLongitudinalStepCm;
    Out->StartingGrid.LateralOffsetCm = SuzukaMeta::GridLateralOffsetCm;
    Out->StartingGrid.PoleSide = SuzukaMeta::GridPoleSide;
    Out->StartingGrid.BoxWidthCm = SuzukaMeta::GridBoxWidthCm;
    Out->StartingGrid.LineThicknessCm = SuzukaMeta::GridLineThicknessCm;
    Out->StartingGrid.SideArmLengthCm = SuzukaMeta::GridSideArmLengthCm;
    Out->StartingGrid.FrontClearanceCm = SuzukaMeta::GridFrontClearanceCm;

    // 3D Figure-8 Oblique Crossover Bridge Zone Contract (60.07 deg skew, >= 6.485 m net soffit clearance)
    Out->Crossover.bActive = true;
    Out->Crossover.UnderpassStartM = SuzukaMeta::UnderpassStartM;
    Out->Crossover.UnderpassEndM = SuzukaMeta::UnderpassEndM;
    Out->Crossover.OverpassStartM = SuzukaMeta::OverpassStartM;
    Out->Crossover.OverpassEndM = SuzukaMeta::OverpassEndM;
    Out->Crossover.BridgeSoffitClearanceCm = SuzukaMeta::BridgeSoffitClearanceCm;
    Out->Crossover.OverpassSoffitZCm = SuzukaMeta::OverpassSoffitZCm;
    Out->Crossover.AabbCm = FBox2D(
        FVector2D(SuzukaMeta::CrossoverAabbMinXCm, SuzukaMeta::CrossoverAabbMinYCm),
        FVector2D(SuzukaMeta::CrossoverAabbMaxXCm, SuzukaMeta::CrossoverAabbMaxYCm));

    // Authoritative FIA Suzuka GP data-driven drainage & pooling zones
    // (Underpass bridge-deck RainExposure=0 is derived automatically from Survey.Crossover 3D Z):
    Out->DrainageZones = {
        {  405.0,  705.0, 0.25f, 0.90f, 0.62f, 5.8f, 0.92f }, // First Curve low compression basin
        { 2040.0, 2250.0, 0.18f, 0.88f, 0.52f, 7.2f, 0.88f }, // Degner 1-2 downhill runoff into Underpass portal
        { 3535.0, 3865.0, 0.10f, 0.65f, 0.60f, 6.0f, 0.85f }, // Spoon Curve downhill sheet flow
        { 4645.0, 4738.0, 0.08f, 0.92f, 0.74f, 4.2f, 1.00f }, // Overpass bridge deck parapet film
        { 4745.0, 4920.0, 0.08f, 0.55f, 0.54f, 6.8f, 0.95f }, // 130R inner-left gutter
    };

    // Audio 1.3 read-only 1D AcousticZones: Main straight pit wall/grandstand, S-Curve canyon & Degner/Spoon woodland
    // (Crossover underpass bridge remains driven authoritatively by Survey->Crossover.bActive).
    Out->AcousticZones = {
        { 5580.0, 5807.0, EAcousticZoneKind::ConcretePitWall,   +1, 0.12f, 10.0f, 2.7f, 0.050f, 0.120f }, // Casio exit / main pit wall south
        {    0.0,  380.0, EAcousticZoneKind::Grandstand,        -1, 0.12f,  9.5f, 0.0f, 0.055f, 0.125f }, // Suzuka main grandstand & pit straight north
        {  880.0, 1780.0, EAcousticZoneKind::TightBarrierCanyon, 0, 0.10f,  8.0f, 0.0f, 0.060f, 0.125f }, // S-Curves & Dunlop hillside canyon
        { 1980.0, 2240.0, EAcousticZoneKind::ForestCorridor,     0, 0.08f,  0.0f, 0.0f, 0.080f, 0.145f }, // Degner wooded hillside approach
        { 3500.0, 3920.0, EAcousticZoneKind::ForestCorridor,     0, 0.09f,  0.0f, 0.0f, 0.080f, 0.145f }, // Spoon woodland corridor
    };

    const FString FallbackPath = FPaths::ProjectContentDir() / TEXT("Suzuka") / TEXT("TerrainFallback.bin");
    if (!LoadSuzukaTerrainFallbackBin(FallbackPath, Out->ElevationFallback))
    {
        UE_LOG(LogTemp, Warning, TEXT("SuzukaCircuitBuilder: %s not found; synthesizing overpass-excluded fallback grid"), *FallbackPath);
        SynthesizeSuzukaFallbackGrid(*Out, Out->ElevationFallback);
    }
    Out->GroundFallbackBoundsCm = Out->ElevationFallback.BoundsCm;
    return Out;
}

void BuildSuzukaGroundMask(const FTourCircuitSurvey& Survey, const FSuzukaBuildGeometry& Geo, FSuzukaGroundMask& OutMask)
{
    OutMask.Initialize(Survey.BoundsCm);
    OutMask.MarkBatch(Geo.Road, FSuzukaGroundMask::FlagRoad);
    OutMask.MarkBatch(Geo.Kerbs, FSuzukaGroundMask::FlagRoad);
    OutMask.MarkBatch(Geo.RunoffAsphalt, FSuzukaGroundMask::FlagPaved);
    OutMask.MarkBatch(Geo.RunoffGravel, FSuzukaGroundMask::FlagGravel);

    // Stamp non-overpass paved non-kerb asphalt shoulders ([Width, Width + ShoulderLimit]) with
    // FlagPaved so FGroundSurfaceGrid classifies solid paved shoulders as PavedRunoff instead of
    // Grass, while strictly excluding elevated overpass bridge stations so upper-deck triangles
    // never bleed FlagPaved onto the lower-deck underpass or surrounding grass below.
    constexpr double BridgeDeckPadM = 12.0;          // [Real] m, matches BuildSuzukaGeometry bBridgeDeck pad
    constexpr double MinShoulderWallMarginCm = 105.0; // [Real] cm, minimum shoulder clearance inside parapet/Armco
    constexpr double KerbShoulderExcludeThreshold = 0.05; // [Real] dimensionless, matches bCorner kerb envelope
    const int32 N = Survey.NumSamples();
    if (N >= 3)
    {
        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            const double StIM = Survey.StationsCm[I] * 0.01;
            const double StJM = Survey.StationsCm[J] * 0.01;
            if (IsOverpassStationM(StIM, BridgeDeckPadM, BridgeDeckPadM) ||
                IsOverpassStationM(StJM, BridgeDeckPadM, BridgeDeckPadM))
            {
                continue;
            }
            const double D = Survey.StationsCm[I];
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const double SignY = (SideIdx == 1) ? 1.0 : -1.0;
                const double ProbeLatI = SignY * (Survey.Width(I) + 0.5 * SuzukaKerbWidthCm);
                const double ProbeLatJ = SignY * (Survey.Width(J) + 0.5 * SuzukaKerbWidthCm);
                const double KerbEnv = FMath::Max(
                    Survey.KerbEnvelopeAt(D, ProbeLatI, Survey.Width(I)),
                    Survey.KerbEnvelopeAt(Survey.StationsCm[J], ProbeLatJ, Survey.Width(J)));
                if (KerbEnv > KerbShoulderExcludeThreshold)
                {
                    continue;
                }
                const double LimitI = FMath::Min(SuzukaMaxShoulderOuterCm,
                    FMath::Max(MinShoulderWallMarginCm, Survey.Wall(I, SideIdx) - Survey.Width(I)));
                const double LimitJ = FMath::Min(SuzukaMaxShoulderOuterCm,
                    FMath::Max(MinShoulderWallMarginCm, Survey.Wall(J, SideIdx) - Survey.Width(J)));
                const FVector InI = SuzukaRoadOffsetSurface(Survey, I, SignY * Survey.Width(I));
                const FVector OutI = SuzukaRoadOffsetSurface(Survey, I, SignY * (Survey.Width(I) + LimitI));
                const FVector InJ = SuzukaRoadOffsetSurface(Survey, J, SignY * Survey.Width(J));
                const FVector OutJ = SuzukaRoadOffsetSurface(Survey, J, SignY * (Survey.Width(J) + LimitJ));
                OutMask.MarkTriangle(InI, InJ, OutJ, FSuzukaGroundMask::FlagPaved);
                OutMask.MarkTriangle(InI, OutJ, OutI, FSuzukaGroundMask::FlagPaved);
            }
        }
    }

    // Strictly omit elevated overpass parapet walls & overhead bridge/gantry structures from
    // stamping FlagStructure onto the 2D ground mask so the underpass & S/F roadways stay 100% clean!
    const FBox2D OverpassSkipAabb = Survey.Crossover.AabbCm.ExpandBy(1500.0);
    const double OverpassSkipMinZCm = SuzukaMeta::UnderpassZCm + 400.0;
    OutMask.MarkBatch(Geo.Guardrails, FSuzukaGroundMask::FlagStructure, &OverpassSkipAabb, OverpassSkipMinZCm);
    OutMask.MarkBatch(Geo.TyreBarriers, FSuzukaGroundMask::FlagStructure, &OverpassSkipAabb, OverpassSkipMinZCm);
    OutMask.Finalize();
}

void FSuzukaTerrainEvaluator::Initialize(const FTourCircuitSurvey& InSurvey, const FSuzukaGroundMask* InGroundMask)
{
    Survey = &InSurvey;
    GroundMask = InGroundMask;
    HashCellCm = 4500.0;
    TrackHash.Reset();

    const int32 N = Survey->NumSamples();
    if (N < 3) return;
    for (int32 I = 0; I < N; ++I)
    {
        // Strictly exclude every survey sample inside the elevated overpass bridge span
        // so terrain flows cleanly underneath the bridge with ZERO dirt wall blocking the underpass!
        const double StM = Survey->StationsCm[I] * 0.01;
        if (StM >= SuzukaMeta::OverpassTerrainExclStartM && StM <= SuzukaMeta::OverpassTerrainExclEndM)
        {
            continue;
        }
        const FVector& P = Survey->Line[I];
        const FIntPoint Key(FMath::FloorToInt32(P.X / HashCellCm), FMath::FloorToInt32(P.Y / HashCellCm));
        TrackHash.FindOrAdd(Key).Add(I);
    }
}

double FSuzukaTerrainEvaluator::EvalZCm(double X, double Y, double* OutAbsDistCm, double* OutClearWallM) const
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

    const FIntPoint CenterKey(FMath::FloorToInt32(X / HashCellCm), FMath::FloorToInt32(Y / HashCellCm));
    const double SearchCutoff2 = FMath::Square(12000.0);
    int32 BestIdx = INDEX_NONE;
    double BestD2 = SearchCutoff2;
    int32 SecondIdx = INDEX_NONE;
    double SecondD2 = FMath::Square(4800.0);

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
                        if (RingGap <= 18) continue;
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
        double WallDistCm = 1500.0;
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
            const double CandStM = Survey->StationsCm[Cand] * 0.01;
            const int32 Next = (Cand + 1) % N;
            const double NextStM = Survey->StationsCm[Next] * 0.01;
            if ((CandStM >= SuzukaMeta::OverpassTerrainExclStartM && CandStM <= SuzukaMeta::OverpassTerrainExclEndM) ||
                (NextStM >= SuzukaMeta::OverpassTerrainExclStartM && NextStM <= SuzukaMeta::OverpassTerrainExclEndM))
            {
                continue;
            }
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

        const double ZI = SuzukaRoadSurfaceZCm(*Survey, SegI, R.SignedLatCm);
        const double ZJ = SuzukaRoadSurfaceZCm(*Survey, SegJ, R.SignedLatCm);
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
        if (Leg1.ClearWallM <= 0.35 && Leg2.ClearWallM <= 0.35)
        {
            // Inside BOTH corridors (e.g. tight hairpin/chicane overlap): stay strictly below BOTH!
            CorridorRoadZCm = FMath::Min(Leg1.RoadZCm, Leg2.RoadZCm);
        }
        else if (Leg1.ClearWallM <= 0.35)
        {
            // Strictly inside Leg1's road/runoff/gravel: never pull up toward a higher adjacent Leg2!
            CorridorRoadZCm = Leg1.RoadZCm;
        }
        else if (Leg2.ClearWallM <= 0.35)
        {
            CorridorRoadZCm = Leg2.RoadZCm;
        }
        else
        {
            // Open grass island between two walls: smooth C2 inverse-distance blend.
            const double W1 = 1.0 / FMath::Square(FMath::Max(Leg1.ClearWallM, 0.0) + 1.25);
            const double W2 = 1.0 / FMath::Square(FMath::Max(Leg2.ClearWallM, 0.0) + 1.25);
            CorridorRoadZCm = (W1 * Leg1.RoadZCm + W2 * Leg2.RoadZCm) / (W1 + W2);
        }
        TwoLegFade = FMath::SmoothStep(4.5, 19.0, Leg2.ClearWallM);
    }

    if (OutAbsDistCm) *OutAbsDistCm = Leg1.AbsDistCm;
    if (OutClearWallM) *OutClearWallM = MinClearWallM;

    // 1. Watertight non-overpass corridor & Armco barrier seating:
    //    - Inside road/kerbs/runoff/gravel/underpass (ClearWallM <= 0.35 m): strictly -38 cm below tarmac
    //    - Across 48 cm barrier base (0.35..1.15 m): rises cleanly to RoadZ - 12 cm
    //    - Outside barrier (1.5..15.0 m): blends cleanly into overpass-excluded TerrainFallback.bin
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

    const double NearEnv = 1.0 - FMath::SmoothStep(6800.0, 8200.0, Leg1.AbsDistCm);
    if (NearEnv <= 1e-4)
        return BaseZCm;

    // Suppress positive terrain sculpting near the crossover bridge abutments & retaining walls
    const FBox2D CrossGuard = Survey->Crossover.AabbCm.ExpandBy(1600.0);
    if (CrossGuard.IsInsideOrOn(FVector2D(X, Y)))
        return BaseZCm;

    double MaskGrassGate = 1.0;
    if (GroundMask && GroundMask->bBuilt)
    {
        if (GroundMask->SampleFlags(X, Y) != 0u)
            return BaseZCm;
        MaskGrassGate = FMath::SmoothStep(0.45, 1.85, double(GroundMask->BorderDistM(X, Y)));
    }

    const double ClearM = MinClearWallM;
    const FVector2D Pm(X * 0.01, Y * 0.01);
    const double SwaleGate = MaskGrassGate * TwoLegFade;
    double SculptCm = 0.0;

    // Clean FIA roadside drainage swale
    if (ClearM > 2.0 && ClearM < 6.8 && SwaleGate > 1e-4)
    {
        const double Phase = (ClearM - 2.0) / (6.8 - 2.0);
        const double Bell = 0.5 - 0.5 * FMath::Cos(2.0 * UE_DOUBLE_PI * Phase);
        SculptCm -= 42.0 * Bell * SwaleGate;
    }

    // Subtle Japanese Mie Prefecture rolling hillside micro-relief outside barrier
    const double MicroGate = FMath::SmoothStep(6.0, 14.0, ClearM) * SwaleGate;
    if (MicroGate > 1e-4)
    {
        const double Swell = FMath::PerlinNoise2D(Pm / 28.0 + FVector2D(4.7, 9.2));
        const double Mound = FMath::PerlinNoise2D(Pm / 12.0 + FVector2D(15.3, 6.1));
        SculptCm += MicroGate * FMath::Clamp(26.0 * Swell + 10.0 * Mound, -24.0, 38.0);
    }

    return BaseZCm + SculptCm * NearEnv;
}

void BuildSuzukaGeometry(const FTourCircuitSurvey& Survey, FSuzukaBuildGeometry& Out,
                         FSuzukaGroundMask* OutMask, FSuzukaTerrainEvaluator* OutTerrainEval,
                         bool bBuildVisualTerrain)
{
    const int32 N = Survey.NumSamples();
    if (N < 3) return;
    const double LengthCm = Survey.LengthCm;

    // -----------------------------------------------------------------------
    // 1. Precompute per-station kerb envelopes, racing rubber & braking load
    // -----------------------------------------------------------------------
    struct FSuzukaSection
    {
        double Kerb[2] = {0.0, 0.0};
        double Rubber = 0.0;
        double Load = 0.0;
        double ShoulderLimit[2] = {SuzukaMaxShoulderOuterCm, SuzukaMaxShoulderOuterCm};
    };
    TArray<FSuzukaSection> Profile;
    Profile.SetNum(N);

    for (int32 I = 0; I < N; ++I)
    {
        const double D = Survey.StationsCm[I];
        const double StM = D * 0.01;
        FSuzukaSection& S = Profile[I];

        for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
        {
            const double WallMargin = FMath::Max(105.0, Survey.Wall(I, SideIdx) - Survey.Width(I));
            S.ShoulderLimit[SideIdx] = FMath::Min(SuzukaMaxShoulderOuterCm, WallMargin);
        }

        const bool bBridgeDeck = IsOverpassStationM(StM, 12.0, 12.0);
        if (!bBridgeDeck)
        {
            for (const FBendSpec& B : Survey.Bends)
            {
                const int32 Inner = B.SignedAngleRad > 0.0 ? 1 : 0;
                const int32 Outer = 1 - Inner;
                const double Apex = 0.5 * (B.EntryCm + B.ExitCm);
                if (B.bHasInnerKerb)
                    S.Kerb[Inner] = FMath::Max(S.Kerb[Inner], SuzukaEnvelopeWrap(D, LengthCm, B.EntryCm + 600.0, B.ExitCm - 600.0, 650.0));
                if (B.bHasOuterKerb)
                    S.Kerb[Outer] = FMath::Max(S.Kerb[Outer], SuzukaEnvelopeWrap(D, LengthCm, Apex + 500.0, B.ExitCm + 1650.0, 800.0));

                const double Radius = (B.ExitCm - B.EntryCm) / FMath::Max(1e-4, FMath::Abs(B.SignedAngleRad));
                const double Severity = 1.0 - FMath::SmoothStep(4300.0, 11000.0, Radius);
                const double Lockup = SuzukaEnvelopeWrap(D, LengthCm, B.EntryCm - 4500.0, B.EntryCm + 350.0, 3550.0);
                S.Load = FMath::Max(S.Load, SuzukaEnvelopeWrap(D, LengthCm, B.EntryCm - 4800.0, B.ExitCm, 3500.0) + Severity * Lockup);
                S.Rubber += double(Inner * 2 - 1) * (
                    440.0 * SuzukaEnvelopeWrap(D, LengthCm, Apex - 950.0, Apex + 950.0, 3800.0)
                    - 190.0 * SuzukaEnvelopeWrap(D, LengthCm, B.EntryCm - 3400.0, B.EntryCm - 800.0, 3100.0)
                    - 150.0 * SuzukaEnvelopeWrap(D, LengthCm, B.ExitCm + 200.0, B.ExitCm + 1500.0, 2700.0));
            }
        }
        const double W = Survey.Width(I);
        S.Rubber = FMath::Clamp(S.Rubber, -W + 175.0, W - 175.0);
    }

    // -----------------------------------------------------------------------
    // 2. Seamless Stitched 3D Roadway (Sec 4) + Crimson/White FIA Kerbs (Sec 10)
    //    (Shoulders strictly clamp inside overpass parapet walls -> zero overhang!)
    // -----------------------------------------------------------------------
    static constexpr double RibSub[] = {
        0.0, 0.11, 1.0 / 3.0, 1.0 / 3.0 + 0.11, 2.0 / 3.0, 2.0 / 3.0 + 0.11, 1.0
    };
    static constexpr double KerbCuts[] = {0.0, 14.0, 48.0, 84.0, SuzukaKerbWidthCm};
    static constexpr double CrownCuts[] = {-Edge + 16.0, -500.0, -250.0, 0.0, 250.0, 500.0, Edge - 16.0};

    const FLinearColor SuzukaAsphalt(0.048f, 0.049f, 0.052f); // Crisp high-grip Japanese tarmac
    const FLinearColor KerbRed = Survey.KerbStyle.PrimaryColor;
    const FLinearColor KerbWhite = Survey.KerbStyle.SecondaryColor;
    const FLinearColor AntiCutGreen = Survey.KerbStyle.AntiCutColor;

    const double PeriodLength = 5800.0;
    const double HalfPeriod = 2900.0;

    for (int32 I = 0; I < N; ++I)
    {
        const int32 J = (I + 1) % N;
        const FSuzukaSection& A = Profile[I];
        const FSuzukaSection& B = Profile[J];
        const double PeriodShift = HalfPeriod * double((I + N / 4) / (N / 2));

        auto Across = [&](int32 Row, double Y)
        {
            const double AbsY = FMath::Abs(Y);
            const double SignY = (Y >= 0.0) ? 1.0 : -1.0;
            const double Base = Y + FMath::Sign(Y) * (Survey.Width(Row) - Edge);
            if (AbsY <= Edge) return Base;
            const int32 SideIdx = (SignY > 0.0) ? 1 : 0;
            const double OutFromEdge = AbsY - Edge;
            const double ClampedOut = FMath::Min(OutFromEdge, Profile[Row].ShoulderLimit[SideIdx]);
            return SignY * (Survey.Width(Row) + ClampedOut);
        };

        auto SubQuadTo = [&](FBatch& Target, double Left, double Right, double F0, double F1, FLinearColor Color,
                             bool bBevelShade = false)
        {
            const double L0 = Across(I, Left), R0 = Across(I, Right);
            const double L1 = Across(J, Left), R1 = Across(J, Right);
            if (FMath::Abs(R0 - L0) < 0.25 && FMath::Abs(R1 - L1) < 0.25)
                return;

            const int32 First = Target.Points.Num();
            const FVector P0R = SuzukaRoadOffsetSurface(Survey, I, R0);
            const FVector P1R = SuzukaRoadOffsetSurface(Survey, J, R1);
            const FVector P0L = SuzukaRoadOffsetSurface(Survey, I, L0);
            const FVector P1L = SuzukaRoadOffsetSurface(Survey, J, L1);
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
                if (DistOut > 0.0 && DistOut < SuzukaKerbWidthCm && Env > 0.0)
                {
                    const FVector LocalUp = FMath::Lerp(UpI, UpJ, F).GetSafeNormal();
                    *Verts[K] += LocalUp * SuzukaKerbHeightCm(DistOut, Env, F);
                }
                if (bBevelShade && Env > 0.05)
                {
                    const double Wave = SuzukaKerbWave(F);
                    float Sh = 1.f;
                    if (DistOut <= 0.5) Sh = 0.85f;
                    else if (DistOut >= SuzukaKerbWidthCm - 0.5) Sh = 0.78f;
                    else Sh = float(FMath::Lerp(0.91, 1.05, Wave));
                    Shade[K] = FMath::Lerp(1.f, Sh, float(Env));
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
                const double RowLenM = (StNext - StI) * 0.01;
                Target.UV3.Add(ComputeRoadVertexArcUV3(double(I), RowLenM, F, Y, WInterp, Edge, EnvK));
                const FVector X = FMath::Lerp(Survey.Along(I), Survey.Along(J), F).GetSafeNormal();
                const FVector Tang = (X - FaceN * (X | FaceN)).GetSafeNormal();
                Target.Normals[First + K] = FaceN;
                Target.Tangents[First + K] = FProcMeshTangent(Tang, false);
                if (bBevelShade)
                {
                    FLinearColor Mod = Color * Shade[K];
                    const double AcrossCm = FMath::Abs(Y) - Edge;
                    if (AcrossCm < 1.0 || AcrossCm > SuzukaKerbWidthCm - 1.0)
                    {
                        const float Wear = 0.10f + 0.36f * float(FMath::Square(FMath::Sin(RowF * 2.73 + Y * 0.13)));
                        Mod = FMath::Lerp(Mod, TrackPalette::KerbWearConcreteNeutral, Wear);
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
            Strip(CrownCuts[C - 1], CrownCuts[C], SuzukaAsphalt);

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
            const FLinearColor Paint = bCorner ? ((I % 2) ? KerbRed : KerbWhite) : SuzukaAsphalt * 0.88f;
            FBatch& KerbTarget = bCorner ? Out.Kerbs : Out.Road;

            if (bRaised)
            {
                for (int32 Sub = 0; Sub < UE_ARRAY_COUNT(RibSub) - 1; ++Sub)
                {
                    const double F0 = RibSub[Sub];
                    const double F1 = RibSub[Sub + 1];
                    SubBandTo(Out.Road, Edge - 16.0, Edge, F0, F1, Chalk * 0.96f, false);
                    for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                        SubBandTo(KerbTarget, Edge + KerbCuts[K - 1], Edge + KerbCuts[K], F0, F1, Paint, true);
                    SubBandTo(Out.Road, Edge + SuzukaKerbWidthCm, Edge + 117.0, F0, F1, bCorner ? Ink : SuzukaAsphalt * 0.84f, false);
                }
            }
            else
            {
                BandTo(Out.Road, Edge - 16.0, Edge, Chalk * 0.96f);
                for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                    BandTo(KerbTarget, Edge + KerbCuts[K - 1], Edge + KerbCuts[K], Paint);
                BandTo(Out.Road, Edge + SuzukaKerbWidthCm, Edge + 117.0, bCorner ? Ink : SuzukaAsphalt * 0.84f);
            }

            if (bCorner)
            {
                BandTo(Out.Road, Edge + 117.0, Edge + 196.0, AntiCutGreen);
                BandTo(Out.Road, Edge + 196.0, Edge + SuzukaMaxShoulderOuterCm, Chalk * 0.86f);
            }
            else
            {
                BandTo(Out.Road, Edge + 117.0, Edge + 191.0, SuzukaAsphalt * 0.84f);
                BandTo(Out.Road, Edge + 191.0, Edge + SuzukaMaxShoulderOuterCm, TrackPalette::ConcreteDrainApronLight);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 3. 3D Downhill-Conforming S/F Chequered Line & 20 Staggered FIA Grid Boxes
    //    (Single-source-of-truth Survey.StartingGrid -> 1:1 spawn alignment for P1..P8+)
    // -----------------------------------------------------------------------
    {
        const FLinearColor GridPaint(0.68f, 0.68f, 0.65f);
        const FLinearColor GridDark(0.032f, 0.035f, 0.039f);
        const FTransform StartFrame = Survey.TransformAtStationCm(0.0, 0.0, 0.0);
        for (int32 X = 0; X < 2; ++X)
        {
            for (int32 Y = -21; Y < 21; ++Y)
            {
                const double Lat = Y * 35.0 + 17.5;
                const double CrownZ = Survey.RoadCrownAtStationCm(0.0, Lat);
                Out.Trim.TransformedBox(StartFrame, FVector(X * 35.0 - 17.5, Lat, CrownZ + 0.45),
                                        FVector(35.0, 35.0, 0.6), (X + Y) % 2 ? GridPaint : GridDark);
            }
        }
        const int32 NumBoxes = Survey.StartingGrid.MaxBoxes;
        for (int32 Slot = 0; Slot < NumBoxes; ++Slot)
        {
            const FStartingGridBox Box = Survey.GetStartingGridBox(Slot);
            const FTransform BoxFrame = Survey.ComputeGridBoxFrontFrame(Slot, 0.45);
            Out.Trim.TransformedBox(BoxFrame, FVector::ZeroVector,
                                    FVector(Box.LineThicknessCm, Box.WidthCm, 0.5), GridPaint);
            const double ArmLatOffset = 0.5 * (Box.WidthCm - Box.LineThicknessCm);
            for (int32 Sign : {-1, 1})
            {
                Out.Trim.TransformedBox(BoxFrame,
                                        FVector(-0.5 * Box.SideArmLengthCm, Sign * ArmLatOffset, 0.0),
                                        FVector(Box.SideArmLengthCm, Box.LineThicknessCm, 0.5), GridPaint);
            }
        }
        TourWetness::PopulateBatchFrenetUV2(Survey, Out.Trim);
    }

    // -----------------------------------------------------------------------
    // 4. 5-Surface Paved FIA Runoffs (Sec 8) & 14 Authentic Gravel Traps (Sec 9)
    //    - Strictly >= 1.5 m paved apron margin from white lines
    //    - Strictly ZERO gravel within +/-80 m of the crossover
    //    - Strictly ZERO runoff overhanging overpass parapet walls!
    // -----------------------------------------------------------------------
    {
        const FLinearColor RunoffAsphColor(0.072f, 0.074f, 0.078f);
        const FLinearColor RunoffGravelColor(0.39f, 0.37f, 0.34f);
        const FLinearColor PitAsphColor(0.062f, 0.064f, 0.068f);

        auto FindGravelZone = [&](double StationM, int32 SideSign) -> const SuzukaMeta::FSuzukaGravelZoneMeta*
        {
            if (FMath::Abs(StationM - SuzukaMeta::UnderpassCenterM) <= SuzukaCrossoverGravelClearM ||
                FMath::Abs(StationM - SuzukaMeta::OverpassCenterM) <= SuzukaCrossoverGravelClearM)
            {
                return nullptr;
            }
            for (const SuzukaMeta::FSuzukaGravelZoneMeta& Z : SuzukaMeta::GravelZones)
            {
                if (Z.Side == SideSign && StationM >= Z.StartM && StationM <= Z.EndM)
                    return &Z;
            }
            return nullptr;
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
            FVector Nrm = ((P3 - P0) ^ (P1 - P0)).GetSafeNormal();
            FVector2D UV0s[4], UV1s[4], UV2s[4];
            if (Nrm.Z < 0.0)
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
            const double StCmJ = (I + 1 < N) ? Survey.StationsCm[J] : LengthCm;
            const double StMI = StCmI * 0.01;
            const double StMJ = StCmJ * 0.01;

            const bool bOnBridge = IsOverpassStationM(StMI, 2.0, 2.0);
            const double TuckCm = bOnBridge ? 0.0 : 42.0;

            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const double InnerOffI = Survey.Width(I) + Profile[I].ShoulderLimit[SideIdx];
                const double InnerOffJ = Survey.Width(J) + Profile[J].ShoulderLimit[SideIdx];
                const double OuterOffI = Survey.Wall(I, SideIdx) + TuckCm;
                const double OuterOffJ = Survey.Wall(J, SideIdx) + TuckCm;

                const double WallSpanI = OuterOffI - InnerOffI;
                const double WallSpanJ = OuterOffJ - InnerOffJ;
                if (WallSpanI < 8.0 && WallSpanJ < 8.0) continue;

                const double SafeOuterI = FMath::Max(InnerOffI + 1.0, OuterOffI);
                const double SafeOuterJ = FMath::Max(InnerOffJ + 1.0, OuterOffJ);
                const FVector InI = SuzukaRoadOffsetSurface(Survey, I, double(SideSign) * InnerOffI, 0.0);
                const FVector InJ = SuzukaRoadOffsetSurface(Survey, J, double(SideSign) * InnerOffJ, 0.0);
                const FVector OutI = SuzukaRoadOffsetSurface(Survey, I, double(SideSign) * SafeOuterI, -FMath::Min(6.0, FMath::Max(0.0, WallSpanI) * 0.002));
                const FVector OutJ = SuzukaRoadOffsetSurface(Survey, J, double(SideSign) * SafeOuterJ, -FMath::Min(6.0, FMath::Max(0.0, WallSpanJ) * 0.002));

                const SuzukaMeta::FSuzukaGravelZoneMeta* GravelZone = FindGravelZone(StMI, SideSign);
                const bool bUseGravel = (GravelZone != nullptr) && (WallSpanI > 650.0) && (WallSpanJ > 650.0);
                const bool bPitLane = (SideSign > 0) && (StMI > 5480.0 || StMI < 260.0);
                const FVector2D StUV0_I(StMI, double(SideSign));
                const FVector2D StUV0_J(StMJ, double(SideSign));

                if (bUseGravel)
                {
                    const double TargetFrac = GravelZone->bDeepGravel ? 0.34 : 0.44;
                    const double ApronFracI = FMath::Clamp(FMath::Max(TargetFrac, SuzukaMinGravelPavedMarginCm / WallSpanI), 0.25, 0.62);
                    const double ApronFracJ = FMath::Clamp(FMath::Max(TargetFrac, SuzukaMinGravelPavedMarginCm / WallSpanJ), 0.25, 0.62);
                    const FVector MidI = FMath::Lerp(InI, OutI, ApronFracI);
                    const FVector MidJ = FMath::Lerp(InJ, OutJ, ApronFracJ);
                    const double InnerLatI = double(SideSign) * InnerOffI;
                    const double InnerLatJ = double(SideSign) * InnerOffJ;
                    const double OuterLatI = double(SideSign) * SafeOuterI;
                    const double OuterLatJ = double(SideSign) * SafeOuterJ;
                    const double MidLatI = FMath::Lerp(InnerLatI, OuterLatI, ApronFracI);
                    const double MidLatJ = FMath::Lerp(InnerLatJ, OuterLatJ, ApronFracJ);
                    const double AsphSpanMI = WallSpanI * ApronFracI * 0.01;
                    const double AsphSpanMJ = WallSpanJ * ApronFracJ * 0.01;
                    const double GravSpanMI = WallSpanI * (1.0 - ApronFracI) * 0.01;
                    const double GravSpanMJ = WallSpanJ * (1.0 - ApronFracJ) * 0.01;
                    const FVector2D UV2InI  = MakeRunoffUV2(StCmI, InnerLatI, Survey.Width(I));
                    const FVector2D UV2InJ  = MakeRunoffUV2(StCmJ, InnerLatJ, Survey.Width(J));
                    const FVector2D UV2MidI = MakeRunoffUV2(StCmI, MidLatI, Survey.Width(I));
                    const FVector2D UV2MidJ = MakeRunoffUV2(StCmJ, MidLatJ, Survey.Width(J));
                    const FVector2D UV2OutI = MakeRunoffUV2(StCmI, OuterLatI, Survey.Width(I));
                    const FVector2D UV2OutJ = MakeRunoffUV2(StCmJ, OuterLatJ, Survey.Width(J));

                    EmitRunoffQuadUV(
                        Out.RunoffAsphalt, InI, InJ, MidJ, MidI, RunoffAsphColor,
                        StUV0_I, StUV0_J, StUV0_J, StUV0_I,
                        FVector2D(0.0, 0.0), FVector2D(0.0, 0.0),
                        FVector2D(AsphSpanMJ, 0.0), FVector2D(AsphSpanMI, 0.0),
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
                    const FLinearColor Col = bPitLane ? PitAsphColor : RunoffAsphColor;
                    const FVector2D UV2InI  = MakeRunoffUV2(StCmI, double(SideSign) * InnerOffI, Survey.Width(I));
                    const FVector2D UV2InJ  = MakeRunoffUV2(StCmJ, double(SideSign) * InnerOffJ, Survey.Width(J));
                    const FVector2D UV2OutI = MakeRunoffUV2(StCmI, double(SideSign) * SafeOuterI, Survey.Width(I));
                    const FVector2D UV2OutJ = MakeRunoffUV2(StCmJ, double(SideSign) * SafeOuterJ, Survey.Width(J));
                    EmitRunoffQuadUV(
                        Out.RunoffAsphalt, InI, InJ, OutJ, OutI, Col,
                        StUV0_I, StUV0_J, StUV0_J, StUV0_I,
                        FVector2D(0.0, 0.0), FVector2D(0.0, 0.0),
                        FVector2D(FMath::Max(0.0, WallSpanJ) * 0.01, 0.0), FVector2D(FMath::Max(0.0, WallSpanI) * 0.01, 0.0),
                        UV2InI, UV2InJ, UV2OutJ, UV2OutI);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // 5. Watertight Perimeter Barriers & Continuous 1.35 m Concrete Overpass
    //    Jersey Parapet Walls (ZERO gaps -> physically impossible to fall off bridge!)
    // -----------------------------------------------------------------------
    {
        const FLinearColor ArmcoSteel(0.46f, 0.48f, 0.50f);
        const FLinearColor ParapetConcrete(0.58f, 0.59f, 0.60f);
        const FLinearColor ArmcoTop(0.58f, 0.60f, 0.62f);

        for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
        {
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            TArray<FVector> InBot, InTop, OutTop, OutBot;
            TArray<FLinearColor> FaceCols;
            InBot.Reserve(N); InTop.Reserve(N); OutTop.Reserve(N); OutBot.Reserve(N); FaceCols.Reserve(N);

            for (int32 I = 0; I < N; ++I)
            {
                const double StM = Survey.StationsCm[I] * 0.01;
                const bool bBridge = IsOverpassStationM(StM, SuzukaBridgeSpanPadStartM, SuzukaBridgeSpanPadEndM);
                const double EmbedCm = bBridge ? -SuzukaMeta::BridgeDeckThicknessCm : SuzukaDefaultWallEmbedCm;
                const double InnerOff = double(SideSign) * Survey.Wall(I, SideIdx);
                const double OuterOff = double(SideSign) * (Survey.Wall(I, SideIdx) + SuzukaWallThickCm);
                const FVector BaseIn = SuzukaRoadOffsetSurface(Survey, I, InnerOff, 0.0);
                const FVector BaseOut = SuzukaRoadOffsetSurface(Survey, I, OuterOff, 0.0);

                InBot.Add(BaseIn + FVector(0.0, 0.0, EmbedCm));
                InTop.Add(BaseIn + FVector(0.0, 0.0, SuzukaParapetHeightCm));
                OutTop.Add(BaseOut + FVector(0.0, 0.0, SuzukaParapetHeightCm));
                OutBot.Add(BaseOut + FVector(0.0, 0.0, EmbedCm));
                FaceCols.Add(bBridge ? ParapetConcrete : ArmcoSteel);
            }
            if (SideSign < 0)
                SuzukaAppendWallStrip(Out.Guardrails, InBot, InTop, OutTop, OutBot, FaceCols, ArmcoTop, true, false);
            else
                SuzukaAppendWallStrip(Out.Guardrails, OutBot, OutTop, InTop, InBot, FaceCols, ArmcoTop, true, false);
        }
    }

    // -----------------------------------------------------------------------
    // 6. FIA Red-White Tyre Walls at Outer Gravel / Braking Zones (Zero on Bridge!)
    // -----------------------------------------------------------------------
    {
        const FLinearColor TyreDark(0.045f, 0.047f, 0.052f);
        const double TyreDepthCm = 115.0;
        const double TyreHeightCm = 118.0;
        const double TyreEmbedCm = -25.0;

        for (const SuzukaMeta::FSuzukaGravelZoneMeta& Z : SuzukaMeta::GravelZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            const int32 I0 = FMath::Clamp(Survey.SampleIndex(Z.StartM * 100.0), 0, N - 1);
            const int32 I1 = FMath::Clamp(Survey.SampleIndex(Z.EndM * 100.0), 0, N - 1);
            if (I1 <= I0 + 2) continue;

            TArray<FVector> InBot, InTop, OutTop, OutBot;
            TArray<FLinearColor> FaceCols;
            const int32 Count = I1 - I0 + 1;
            InBot.Reserve(Count); InTop.Reserve(Count); OutTop.Reserve(Count); OutBot.Reserve(Count); FaceCols.Reserve(Count);

            for (int32 I = I0; I <= I1; ++I)
            {
                const double WallDist = Survey.Wall(I, SideIdx);
                const double SafeFront = FMath::Max(Survey.Width(I) + 420.0, WallDist - TyreDepthCm - 8.0);
                const double Back = SafeFront + TyreDepthCm;
                const FVector BaseFront = SuzukaRoadOffsetSurface(Survey, I, double(Z.Side) * SafeFront, 0.0);
                const FVector BaseBack = SuzukaRoadOffsetSurface(Survey, I, double(Z.Side) * Back, 0.0);
                InBot.Add(BaseFront + FVector(0.0, 0.0, TyreEmbedCm));
                InTop.Add(BaseFront + FVector(0.0, 0.0, TyreHeightCm));
                OutTop.Add(BaseBack + FVector(0.0, 0.0, TyreHeightCm));
                OutBot.Add(BaseBack + FVector(0.0, 0.0, TyreEmbedCm));
                FaceCols.Add(TyreDark);
            }
            if (Z.Side < 0)
                SuzukaAppendWallStrip(Out.TyreBarriers, InBot, InTop, OutTop, OutBot, FaceCols, TyreDark * 1.15f, false, true);
            else
                SuzukaAppendWallStrip(Out.TyreBarriers, OutBot, OutTop, InTop, InBot, FaceCols, TyreDark * 1.15f, false, true);
        }
    }

    // -----------------------------------------------------------------------
    // 7. 3D Oblique (60.07 deg) Crossover Bridge Box-Girder, Architectural Fascia,
    //    Underpass Retaining Walls & Bridge Abutments (-1.5 m Terrain Embed)
    // -----------------------------------------------------------------------
    {
        const FLinearColor BridgeConcrete(0.54f, 0.55f, 0.56f);
        const FLinearColor BridgeSoffit(0.36f, 0.37f, 0.39f);
        const FLinearColor BridgeTrimCrimson(0.66f, 0.032f, 0.026f); // Crisp Suzuka bridge fascia stripe
        const FLinearColor RetainingConcrete(0.46f, 0.47f, 0.48f);

        // 7a. Monolithic Concrete Box-Girder Overpass Bridge Deck ([OverpassStartM-7, OverpassEndM+6])
        //     Girder thickness = 100.0 cm -> guarantees >= 6.485 m net soffit clearance above underpass tarmac!
        {
            const int32 BrgI0 = FMath::Clamp(Survey.SampleIndex((SuzukaMeta::OverpassStartM - SuzukaBridgeSpanPadStartM) * 100.0), 0, N - 1);
            const int32 BrgI1 = FMath::Clamp(Survey.SampleIndex((SuzukaMeta::OverpassEndM + SuzukaBridgeSpanPadEndM) * 100.0), 0, N - 1);
            const int32 BrgCount = BrgI1 - BrgI0 + 1;
            if (BrgCount >= 3)
            {
                TArray<FVector> LeftTop, LeftBot, RightTop, RightBot;
                TArray<FVector> LeftFasciaTop, LeftFasciaBot, RightFasciaTop, RightFasciaBot;
                LeftTop.Reserve(BrgCount); LeftBot.Reserve(BrgCount);
                RightTop.Reserve(BrgCount); RightBot.Reserve(BrgCount);
                LeftFasciaTop.Reserve(BrgCount); LeftFasciaBot.Reserve(BrgCount);
                RightFasciaTop.Reserve(BrgCount); RightFasciaBot.Reserve(BrgCount);

                for (int32 I = BrgI0; I <= BrgI1; ++I)
                {
                    const double LOff = -(Survey.Wall(I, 0) + SuzukaWallThickCm);
                    const double ROff = +(Survey.Wall(I, 1) + SuzukaWallThickCm);
                    const FVector PL = SuzukaRoadOffsetSurface(Survey, I, LOff, 0.0);
                    const FVector PR = SuzukaRoadOffsetSurface(Survey, I, ROff, 0.0);
                    const FVector PLOut = SuzukaRoadOffsetSurface(Survey, I, LOff - 22.0, 0.0);
                    const FVector PROut = SuzukaRoadOffsetSurface(Survey, I, ROff + 22.0, 0.0);
                    LeftTop.Add(PL + FVector(0.0, 0.0, -SuzukaBridgeDeckTopDropCm));
                    LeftBot.Add(PL + FVector(0.0, 0.0, -SuzukaMeta::BridgeDeckThicknessCm));
                    RightTop.Add(PR + FVector(0.0, 0.0, -SuzukaBridgeDeckTopDropCm));
                    RightBot.Add(PR + FVector(0.0, 0.0, -SuzukaMeta::BridgeDeckThicknessCm));
                    // Projecting architectural bridge fascia cornice rib (22 cm proud of girder face)
                    LeftFasciaTop.Add(PLOut + FVector(0.0, 0.0, 12.0));
                    LeftFasciaBot.Add(PLOut + FVector(0.0, 0.0, -34.0));
                    RightFasciaTop.Add(PROut + FVector(0.0, 0.0, 12.0));
                    RightFasciaBot.Add(PROut + FVector(0.0, 0.0, -34.0));
                }

                for (int32 K = 0; K < BrgCount - 1; ++K)
                {
                    const double U0 = double(K) * 0.5;
                    const double U1 = double(K + 1) * 0.5;
                    // Underside soffit (normal strictly -Z, casts authentic dark shadow band onto underpass!)
                    SuzukaAppendQuadWithUV(Out.Structures, LeftBot[K], RightBot[K], RightBot[K + 1], LeftBot[K + 1],
                                     BridgeSoffit, U0, U1, 0.0, 1.0);
                    // Left & Right structural concrete web faces
                    SuzukaAppendQuadWithUV(Out.Structures, LeftTop[K], LeftBot[K], LeftBot[K + 1], LeftTop[K + 1],
                                     BridgeConcrete, U0, U1, 0.0, 1.0);
                    SuzukaAppendQuadWithUV(Out.Structures, RightBot[K], RightTop[K], RightTop[K + 1], RightBot[K + 1],
                                     BridgeConcrete, U0, U1, 0.0, 1.0);
                    // Architectural outer cornice fascia band + crimson motorsport stripe along bridge sides
                    SuzukaAppendQuadWithUV(Out.Structures, LeftFasciaTop[K], LeftFasciaBot[K], LeftFasciaBot[K + 1], LeftFasciaTop[K + 1],
                                     BridgeTrimCrimson, U0, U1, 0.0, 0.5);
                    SuzukaAppendQuadWithUV(Out.Structures, LeftTop[K] + FVector(0, 0, 20.0), LeftFasciaTop[K], LeftFasciaTop[K + 1], LeftTop[K + 1] + FVector(0, 0, 20.0),
                                     BridgeConcrete, U0, U1, 0.0, 0.3);
                    SuzukaAppendQuadWithUV(Out.Structures, LeftFasciaBot[K], LeftBot[K] + FVector(0, 0, 64.0), LeftBot[K + 1] + FVector(0, 0, 64.0), LeftFasciaBot[K + 1],
                                     BridgeSoffit, U0, U1, 0.0, 0.3);
                    SuzukaAppendQuadWithUV(Out.Structures, RightFasciaBot[K], RightFasciaTop[K], RightFasciaTop[K + 1], RightFasciaBot[K + 1],
                                     BridgeTrimCrimson, U0, U1, 0.0, 0.5);
                    SuzukaAppendQuadWithUV(Out.Structures, RightFasciaTop[K], RightTop[K] + FVector(0, 0, 20.0), RightTop[K + 1] + FVector(0, 0, 20.0), RightFasciaTop[K + 1],
                                     BridgeConcrete, U0, U1, 0.0, 0.3);
                    SuzukaAppendQuadWithUV(Out.Structures, RightBot[K] + FVector(0, 0, 64.0), RightFasciaBot[K], RightFasciaBot[K + 1], RightBot[K + 1] + FVector(0, 0, 64.0),
                                     BridgeSoffit, U0, U1, 0.0, 0.3);
                }
                // End bulkheads
                SuzukaAppendQuadWithUV(Out.Structures, RightBot[0], LeftBot[0], LeftTop[0], RightTop[0],
                                 BridgeConcrete * 0.85f, 0.0, 1.0, 0.0, 1.0);
                const int32 Last = BrgCount - 1;
                SuzukaAppendQuadWithUV(Out.Structures, LeftBot[Last], RightBot[Last], RightTop[Last], LeftTop[Last],
                                 BridgeConcrete * 0.85f, 0.0, 1.0, 0.0, 1.0);

                // Solid concrete approach abutment plinths strictly outside the underpass corridor
                // (verified >= 11.5 m from underpass CL -> > 2.3 m clear of 9.2 m underpass walls!)
                // Embedded -1.5 m below underpass terrain so zero floating gaps exist under bridge ends.
                for (int32 I = BrgI0; I < BrgI1; I += 2)
                {
                    const int32 J = FMath::Min(I + 2, BrgI1);
                    const FVector MidRoad = 0.5 * (Survey.Line[I] + Survey.Line[J]);
                    const double DistToUnder = Distance2DToUnderpassCenterline(Survey, FVector2D(MidRoad.X, MidRoad.Y));
                    if (DistToUnder < SuzukaUnderpassPierClearCm + 900.0) continue;

                    const FVector Fwd = (Survey.Line[J] - Survey.Line[I]).GetSafeNormal2D();
                    const FRotator YawOnly(0.0, Fwd.Rotation().Yaw, 0.0);
                    const double SpanLenCm = FVector::Dist2D(Survey.Line[I], Survey.Line[J]) + 40.0;
                    const double WidthCm = Survey.Wall(I, 0) + Survey.Wall(I, 1) + 2.0 * SuzukaWallThickCm - 20.0;
                    const double TopZ = MidRoad.Z - SuzukaMeta::BridgeDeckThicknessCm + 15.0;
                    const double BotZ = SuzukaMeta::UnderpassZCm - SuzukaAbutmentTerrainEmbedCm;
                    const double HeightCm = FMath::Max(100.0, TopZ - BotZ);
                    const FTransform PierTx(YawOnly, FVector(MidRoad.X, MidRoad.Y, BotZ + 0.5 * HeightCm));
                    SuzukaAppendStructureBoxWithUV(Out.Structures, PierTx, FVector::ZeroVector,
                                             FVector(SpanLenCm, WidthCm, HeightCm), RetainingConcrete);
                }
            }
        }

        // 7b. Underpass Concrete Retaining Walls & Bridge Abutments (Strictly OUTSIDE Underpass Barriers!)
        //     Spanning s = 2280..2344 m along BOTH sides of the underpass at +/-(Wall + 58 cm),
        //     embedded -1.5 m below underpass tarmac and rising up to OverpassSoffitZCm + 12 cm.
        {
            const int32 UndI0 = FMath::Clamp(Survey.SampleIndex(228000.0), 0, N - 1);
            const int32 UndI1 = FMath::Clamp(Survey.SampleIndex(234400.0), 0, N - 1);
            const int32 UndCount = UndI1 - UndI0 + 1;
            if (UndCount >= 3)
            {
                const double RetainingThickCm = 140.0;
                const double PeakTopZCm = SuzukaMeta::OverpassSoffitZCm + 12.0;

                for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
                {
                    const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                    TArray<FVector> InBot, InTop, OutTop, OutBot;
                    TArray<FLinearColor> FaceCols;
                    InBot.Reserve(UndCount); InTop.Reserve(UndCount);
                    OutTop.Reserve(UndCount); OutBot.Reserve(UndCount);
                    FaceCols.Reserve(UndCount);

                    for (int32 I = UndI0; I <= UndI1; ++I)
                    {
                        const double StM = Survey.StationsCm[I] * 0.01;
                        // Taper retaining wing walls smoothly at portal entry/exit while reaching full bridge soffit height at crossing
                        const double PortalEnv = SuzukaEnvelopeWrap(StM, Survey.LengthCm * 0.01, 2292.0, 2332.0, 12.0);
                        const double InnerOff = double(SideSign) * (Survey.Wall(I, SideIdx) + SuzukaUnderpassWallClearCm);
                        const double OuterOff = double(SideSign) * (Survey.Wall(I, SideIdx) + SuzukaUnderpassWallClearCm + RetainingThickCm);
                        const FVector BaseIn = SuzukaRoadOffsetSurface(Survey, I, InnerOff, 0.0);
                        const FVector BaseOut = SuzukaRoadOffsetSurface(Survey, I, OuterOff, 0.0);
                        const double BotZ = BaseIn.Z - SuzukaAbutmentTerrainEmbedCm;
                        const double TopZ = FMath::Lerp(BaseIn.Z + 170.0, PeakTopZCm, PortalEnv);

                        InBot.Add(FVector(BaseIn.X, BaseIn.Y, BotZ));
                        InTop.Add(FVector(BaseIn.X, BaseIn.Y, TopZ));
                        OutTop.Add(FVector(BaseOut.X, BaseOut.Y, TopZ));
                        OutBot.Add(FVector(BaseOut.X, BaseOut.Y, BotZ));
                        FaceCols.Add(RetainingConcrete);
                    }
                    if (SideSign < 0)
                        SuzukaAppendWallStrip(Out.Structures, InBot, InTop, OutTop, OutBot, FaceCols, BridgeConcrete, false, false);
                    else
                        SuzukaAppendWallStrip(Out.Structures, OutBot, OutTop, InTop, InBot, FaceCols, BridgeConcrete, false, false);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // 8. 2048x2048 Overpass-Safe GroundMask + Sculpted Overpass-Excluded Terrain
    // -----------------------------------------------------------------------
    FSuzukaGroundMask LocalMask;
    FSuzukaGroundMask& ActiveMask = OutMask ? *OutMask : LocalMask;
    BuildSuzukaGroundMask(Survey, Out, ActiveMask);

    FSuzukaTerrainEvaluator LocalEval;
    FSuzukaTerrainEvaluator& ActiveEval = OutTerrainEval ? *OutTerrainEval : LocalEval;
    ActiveEval.Initialize(Survey, &ActiveMask);

    {
        const FElevationFallbackGrid& Grid = Survey.ElevationFallback;
        if (Grid.IsValid())
        {
            const int32 NX = Grid.NX;
            const int32 NY = Grid.NY;
            const int32 CellX = NX - 1;
            const int32 CellY = NY - 1;
            constexpr int32 Sub = FSuzukaTerrainEvaluator::NearSubdiv; // 8.0 m / 2 = 4.0 m!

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
                    if (AbsDistCm <= FSuzukaTerrainEvaluator::NearCorridorCm)
                    {
                        RowTier[Cx] = (AbsDistCm <= 5200.0) ? 2u : 1u;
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

            auto MakeAutumnTerrainColor = [](double ZCm, double DistM) -> FColor
            {
                const float ElevFrac = float(FMath::Clamp(ZCm / SuzukaMeta::ReliefCm, 0.0, 1.0));
                const float HillMix = float(FMath::SmoothStep(22.0, 95.0, DistM));
                // Crisp Japanese Autumn Afternoon turf & warm cypress hillside greens
                FLinearColor Grass = FMath::Lerp(
                    TrackPalette::SuzukaTerrainMeadow,
                    TrackPalette::SuzukaTerrainHillside,
                    HillMix);
                Grass *= FMath::Lerp(0.90f, 1.10f, ElevFrac);
                Grass.A = 1.f;
                return Grass.ToFColor(false);
            };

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
                        CoarseCols[Iy * NX + Ix] = MakeAutumnTerrainColor(Z, FMath::Min(AbsDistCm * 0.01, 120.0));
                    }
                });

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

                // Watertight 4 m NearTerrain stitched cleanly to 8 m FarTerrain edges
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
                            // Smooth interior hillside grass strictly clear of walls/roads & crossover bridge abutments
                            const double CrossDistCm = FVector2D::Distance(
                                FVector2D(X, Y), FVector2D(SuzukaMeta::CrossingXCm, SuzukaMeta::CrossingYCm));
                            FineSmoothMask[K] = (ClearWallM > 2.6 && AbsDistCm < 10000.0 && CrossDistCm > 5200.0) ? 1u : 0u;
                            FineCols[K] = MakeAutumnTerrainColor(Z, FMath::Min(AbsDistCm * 0.01, 120.0));
                        }
                    });

                    // Wave 1: Port Spa's 2-pass 3x3 binomial smoothing onto Suzuka FineZ NearTerrain grid
                    // (eliminates Esses & Spoon hillside polygon faceting while strictly preserving all
                    // road/kerb/swale/bridge clearances before watertight FarTerrain stitching!).
                    TArray<double> FineZScratch = FineZ;
                    for (int32 Pass = 0; Pass < 2; ++Pass)
                    {
                        for (int32 Fy = 1; Fy < FineH - 1; ++Fy)
                        {
                            for (int32 Fx = 1; Fx < FineW - 1; ++Fx)
                            {
                                const int32 K = Fy * FineW + Fx;
                                if (!FineSmoothMask[K]) continue;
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

                    // Watertight linear Z-stitch along FarTerrain borders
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

            // Hidden Off-Track Chaos TerrainCollision (Sec 5): 4 m near / 16 m far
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
                    int32 Jx = 0, Jy = 0;
                    double X0 = 0.0, Y0 = 0.0, X1 = 0.0, Y1 = 0.0;
                    double SubZ[25];
                };
                TArray<FHighResCell> HighResCells;
                HighResCells.Reserve(1536);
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
                            C.Jx = Jx; C.Jy = Jy;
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
                        const int32 VIdx = Out.TerrainCollision.Points.Emplace(X, Y, FarZ[Jy * GX + Jx]);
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
                                    Out.TerrainCollision.Points.Emplace(Px, Py, C.SubZ[Sy * Stride + Sx]);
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
constexpr uint8 SuzukaMaxDistThirds = 240u; // 240 * 0.25 m = 60.0 m at 75 cm cell pitch

void ComputeSuzukaDistanceField(const TArray<uint8>& Flags, int32 NX, int32 NY,
                                uint8 TargetMask, bool bZeroIsTarget, TArray<uint8>& OutDist)
{
    OutDist.SetNumUninitialized(NX * NY);
    for (int32 I = 0; I < NX * NY; ++I)
    {
        const bool bHit = bZeroIsTarget ? (Flags[I] == 0u) : ((Flags[I] & TargetMask) != 0u);
        OutDist[I] = bHit ? 0u : SuzukaMaxDistThirds;
    }
    for (int32 Iy = 0; Iy < NY; ++Iy)
    {
        const int32 Row = Iy * NX;
        for (int32 Ix = 0; Ix < NX; ++Ix)
        {
            uint8 D = OutDist[Row + Ix];
            if (D == 0u) continue;
            if (Ix > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row + Ix - 1] + 3)));
            if (Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row - NX + Ix] + 3)));
            if (Ix > 0 && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row - NX + Ix - 1] + 4)));
            if (Ix + 1 < NX && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row - NX + Ix + 1] + 4)));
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
            if (Ix + 1 < NX) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row + Ix + 1] + 3)));
            if (Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row + NX + Ix] + 3)));
            if (Ix + 1 < NX && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row + NX + Ix + 1] + 4)));
            if (Ix > 0 && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(SuzukaMaxDistThirds, OutDist[Row + NX + Ix - 1] + 4)));
            OutDist[Row + Ix] = D;
        }
    }
}

float SampleSuzukaBilinearM(const TArray<uint8>& Field, int32 NX, int32 NY, double Gx, double Gy)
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
    return float((Top + (Bot - Top) * Fy) * FSuzukaGroundMask::DistUnitM);
}
} // namespace

void FSuzukaGroundMask::Initialize(const FBox& SurveyBoundsCm)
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

void FSuzukaGroundMask::MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag)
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

void FSuzukaGroundMask::MarkBatch(const FBatch& Batch, uint8 Flag, const FBox2D* SkipHighAabbCm, double SkipMinZCm)
{
    if (Flag == 0u || Flags.IsEmpty()) return;
    for (int32 I = 0; I + 2 < Batch.Indices.Num(); I += 3)
    {
        const FVector& A = Batch.Points[Batch.Indices[I]];
        const FVector& B = Batch.Points[Batch.Indices[I + 1]];
        const FVector& C = Batch.Points[Batch.Indices[I + 2]];
        if (SkipHighAabbCm != nullptr)
        {
            const double MinTriZ = FMath::Min3(A.Z, B.Z, C.Z);
            if (MinTriZ >= SkipMinZCm)
            {
                const FVector2D Mid((A.X + B.X + C.X) / 3.0, (A.Y + B.Y + C.Y) / 3.0);
                if (SkipHighAabbCm->IsInsideOrOn(Mid))
                    continue;
            }
        }
        MarkTriangle(A, B, C, Flag);
    }
}

void FSuzukaGroundMask::Finalize()
{
    if (Flags.IsEmpty()) return;
    ParallelFor(4, [this](int32 JobIdx)
    {
        switch (JobIdx)
        {
        case 0: ComputeSuzukaDistanceField(Flags, NX, NY, FlagPaved | FlagGravel | FlagRoad, false, DistBorder); break;
        case 1: ComputeSuzukaDistanceField(Flags, NX, NY, FlagStructure, false, DistBarrier); break;
        case 2: ComputeSuzukaDistanceField(Flags, NX, NY, FlagGravel, false, DistGravel); break;
        case 3: ComputeSuzukaDistanceField(Flags, NX, NY, 0u, true, DistGrass); break;
        default: break;
        }
    });
    bBuilt = true;
}

uint8 FSuzukaGroundMask::SampleFlags(double X, double Y) const
{
    if (Flags.IsEmpty()) return 0u;
    const int32 Ix = FMath::FloorToInt((X - MinX) / CellCm);
    const int32 Iy = FMath::FloorToInt((Y - MinY) / CellCm);
    if (Ix < 0 || Ix >= NX || Iy < 0 || Iy >= NY) return 0u;
    return Flags[Iy * NX + Ix];
}

float FSuzukaGroundMask::BorderDistM(double X, double Y) const
{
    if (!bBuilt || DistBorder.IsEmpty()) return 999.0f;
    return SampleSuzukaBilinearM(DistBorder, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FSuzukaGroundMask::BarrierDistM(double X, double Y) const
{
    if (!bBuilt || DistBarrier.IsEmpty()) return 999.0f;
    return SampleSuzukaBilinearM(DistBarrier, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FSuzukaGroundMask::GravelDistM(double X, double Y) const
{
    if (!bBuilt || DistGravel.IsEmpty()) return 999.0f;
    return SampleSuzukaBilinearM(DistGravel, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

FLinearColor FSuzukaGroundMask::DistanceTextureBounds() const
{
    return FLinearColor(
        float(MinX),
        float(MinY),
        float(1.0 / FMath::Max(1.0, MaxX - MinX)),
        float(1.0 / FMath::Max(1.0, MaxY - MinY)));
}

void FSuzukaGroundMask::BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const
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
            const float BorderN  = FMath::Clamp(SampleSuzukaBilinearM(DistBorder,  NX, NY, Gx, Gy) / 16.0f, 0.0f, 1.0f);
            const float BarrierN = FMath::Clamp(SampleSuzukaBilinearM(DistBarrier, NX, NY, Gx, Gy) / 10.0f, 0.0f, 1.0f);
            const float GravelN  = FMath::Clamp(SampleSuzukaBilinearM(DistGravel,  NX, NY, Gx, Gy) / 12.0f, 0.0f, 1.0f);
            const float GrassN   = FMath::Clamp(SampleSuzukaBilinearM(DistGrass,   NX, NY, Gx, Gy) / 32.0f, 0.0f, 1.0f);
            RowOut[Tx] = FColor(
                uint8(FMath::RoundToInt(BorderN  * 255.0f)),
                uint8(FMath::RoundToInt(BarrierN * 255.0f)),
                uint8(FMath::RoundToInt(GravelN  * 255.0f)),
                uint8(FMath::RoundToInt(GrassN   * 255.0f)));
        }
    });
}

UTexture2D* FSuzukaGroundMask::CreateDistanceTexture(UObject* Outer) const
{
    TArray<FColor> Pixels;
    BuildDistanceTexturePixels(Pixels);
    if (Pixels.IsEmpty()) return nullptr;
    return TourTrackCache::CreateGroundMaskTextureFromPixels(Outer, TEXT("T_SuzukaGroundMask"), 2048, Pixels);
}

double SuzukaKerbBaseProfileCm(double AcrossCm)
{
    return SuzukaKerbBaseHeightCm(AcrossCm);
}

bool LoadSuzukaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                            UProceduralMeshComponent* TerrainRoot, FSuzukaNaniteLoadResult& OutResult)
{
    OutResult = FSuzukaNaniteLoadResult{};
    const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Suzuka") / TEXT("VenueNanite.manifest");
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
        const FString AssetPath = FString::Printf(TEXT("/Game/Track/Suzuka/Nanite/%s.%s"), *AssetName, *AssetName);
        UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, *AssetPath);
        if (!Mesh)
        {
            UE_LOG(LogTemp, Warning, TEXT("LoadSuzukaNaniteAssets: Missing cooked Nanite asset %s"), *AssetPath);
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
           TEXT("TOUR Suzuka Nanite loaded=%d (guardrail=%d tyre=%d struct=%d farTerrain=%d nearTerrain=%d[%d tris])"),
           LoadedCount, OutResult.GuardrailTileCount, OutResult.TyreWallTileCount,
           OutResult.StructureTileCount, OutResult.TerrainTileCount,
           OutResult.NearTerrainTileCount, OutResult.NearTerrainTriCount);
    return LoadedCount > 0;
}
} // namespace TourCircuit
