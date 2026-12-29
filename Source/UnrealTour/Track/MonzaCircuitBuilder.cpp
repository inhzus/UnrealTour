#include "MonzaCircuitBuilder.h"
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
static constexpr FSurveyRow3D MonzaSurveyRows[] = {
#include "MonzaSurvey.inl"
};
static_assert(UE_ARRAY_COUNT(MonzaSurveyRows) == MonzaSamples, "MonzaSurvey.inl sample count mismatch");

// Named SI/cm architectural constants for Monza Wave 1 geometry.
constexpr double MonzaKerbWidthCm            = 103.0; // [Real] FIA corrugated kerb width (cm)
constexpr double MonzaKerbPeakHeightCm       = 4.95;  // [Real] FIA sawtooth kerb peak height <= 4.95 cm
constexpr double MonzaSausageStartCm         = 146.0; // [Real] >= 140 cm outside inner white line (safe legal apex!)
constexpr double MonzaSausageEndCm           = 194.0; // [Real] outer edge of smooth anti-cut sausage hump (cm)
constexpr double MonzaSausagePeakHeightCm    = 4.80;  // [Real] strictly <= 4.95 cm & N.Z >= 0.94 (zero chassis launch!)
constexpr double MonzaMaxShoulderOuterCm     = 207.0; // [Real] Maximum verge shoulder width outside white line (cm)
constexpr double MonzaParapetHeightCm        = 135.0; // [Real] 1.35 m perimeter barrier / pit wall height (cm)
constexpr double MonzaWallThickCm            = 48.0;  // [Real] Perimeter barrier thickness (cm)
constexpr double MonzaDefaultWallEmbedCm     = -35.0; // [Real] Armco / wall terrain embed (cm)

double MonzaEnvelopeWrap(double D, double LengthCm, double Start, double End, double Blend)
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
double MonzaKerbBaseHeightCm(double AcrossCm) { return EvalFiaKerbBaseHeightCm(AcrossCm); }
double MonzaKerbWave(double SubFrac) { return EvalFiaKerbSawtoothWave(SubFrac); }
double MonzaKerbHeightCm(double AcrossCm, double KerbEnv, double SubFrac)
{
    return EvalFiaKerbHeightClampedCm(AcrossCm, KerbEnv, SubFrac);
}

// Smooth raised-cosine anti-cut sausage hump strictly >= 146 cm outside inner white line,
// peak <= 4.80 cm (max slope = 4.80 * pi / 48 = 0.314 -> N.Z = 0.954 >= 0.94!).
double MonzaSausageHeightCm(double AcrossCm, double SausageEnv)
{
    if (SausageEnv <= 0.0 || AcrossCm <= MonzaSausageStartCm || AcrossCm >= MonzaSausageEndCm) return 0.0;
    const double U = (AcrossCm - MonzaSausageStartCm) / (MonzaSausageEndCm - MonzaSausageStartCm);
    const double Dome = 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * U));
    return FMath::Min(MonzaSausagePeakHeightCm, SausageEnv * MonzaSausagePeakHeightCm * Dome);
}

bool LoadMonzaTerrainFallbackBin(const FString& Path, FElevationFallbackGrid& OutGrid)
{
    TArray<uint8> Bytes;
    if (!FFileHelper::LoadFileToArray(Bytes, *Path) || Bytes.Num() < 40)
        return false;

    if (Bytes[0] != 'S' || Bytes[1] != 'T' || Bytes[2] != 'F' || Bytes[3] != 'B')
        return false;

    uint32 Version = 0;
    double MinXCm = 0.0, MinYCm = 0.0, CellCm = 1600.0;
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

void SynthesizeMonzaFallbackGrid(const FTourCircuitSurvey& Survey, FElevationFallbackGrid& OutGrid)
{
    const double HalfExtentCm = 352000.0; // 7.04 km x 7.04 km (>= 6.8 km x 6.8 km)
    const double CellCm = 3200.0;
    OutGrid.CellCm = CellCm;
    OutGrid.NX = FMath::CeilToInt((2.0 * HalfExtentCm) / CellCm) + 1;
    OutGrid.NY = OutGrid.NX;
    OutGrid.BoundsCm = FBox2D(
        FVector2D(-HalfExtentCm, -HalfExtentCm),
        FVector2D(-HalfExtentCm + double(OutGrid.NX - 1) * CellCm, -HalfExtentCm + double(OutGrid.NY - 1) * CellCm));
    OutGrid.HeightsCm.SetNumUninitialized(OutGrid.NX * OutGrid.NY);

    const int32 N = Survey.NumSamples();
    for (int32 Iy = 0; Iy < OutGrid.NY; ++Iy)
    {
        const double Y = -HalfExtentCm + Iy * CellCm;
        for (int32 Ix = 0; Ix < OutGrid.NX; ++Ix)
        {
            const double X = -HalfExtentCm + Ix * CellCm;
            double BestD2 = TNumericLimits<double>::Max();
            double BestZ = 0.0;
            for (int32 K = 0; K < N; K += 8)
            {
                const FVector& P = Survey.Line[K];
                const double D2 = FMath::Square(X - P.X) + FMath::Square(Y - P.Y);
                if (D2 < BestD2)
                {
                    BestD2 = D2;
                    BestZ = P.Z;
                }
            }
            OutGrid.HeightsCm[Iy * OutGrid.NX + Ix] = float(BestZ - 20.0);
        }
    }
}

void MonzaAppendQuadWithUV(FBatch& Batch, const FVector& P0, const FVector& P1, const FVector& P2, const FVector& P3,
                           const FLinearColor& Col, double U0, double U1, double V0, double V1)
{
    Batch.Quad(P0, P1, P2, P3, Col);
    Batch.UVs.Emplace(U0, V0);
    Batch.UVs.Emplace(U1, V0);
    Batch.UVs.Emplace(U1, V1);
    Batch.UVs.Emplace(U0, V1);
}

void MonzaAppendWallStrip(FBatch& Batch, const TArray<FVector>& InnerBot, const TArray<FVector>& InnerTop,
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
            ? (((I / 2) % 2 == 0) ? TrackPalette::MonzaBarrierStripeRed : TrackPalette::MonzaBarrierStripeWhite)
            : BaseCol;
        const double U0 = double(I) * 0.5;
        const double U1 = double(I + 1) * 0.5;
        MonzaAppendQuadWithUV(Batch, InnerBot[I], InnerBot[J], InnerTop[J], InnerTop[I], Col, U0, U1, 0.0, 1.0);
        MonzaAppendQuadWithUV(Batch, InnerTop[I], InnerTop[J], OuterTop[J], OuterTop[I], TopColor, U0, U1, 0.0, 0.4);
        MonzaAppendQuadWithUV(Batch, OuterTop[I], OuterTop[J], OuterBot[J], OuterBot[I], BaseCol * 0.76f, U0, U1, 0.0, 1.0);
        MonzaAppendQuadWithUV(Batch, OuterBot[I], OuterBot[J], InnerBot[J], InnerBot[I], BaseCol * 0.55f, U0, U1, 0.0, 0.4);
    }
    if (!bClosedLoop)
    {
        const FLinearColor EndCol = FaceColors.IsEmpty() ? TrackPalette::BarrierDefaultGray : FaceColors[0];
        MonzaAppendQuadWithUV(Batch, OuterBot[0], InnerBot[0], InnerTop[0], OuterTop[0], EndCol * 0.8f, 0.0, 0.5, 0.0, 1.0);
        const int32 L = N - 1;
        MonzaAppendQuadWithUV(Batch, InnerBot[L], OuterBot[L], OuterTop[L], InnerTop[L], EndCol * 0.8f, 0.0, 0.5, 0.0, 1.0);
    }
}
} // namespace

double MonzaRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm)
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

FVector MonzaRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm, double ExtraUpCm)
{
    const int32 W = Survey.WrapIndex(Row);
    const FVector Fwd2D = Survey.Along2D(W);
    const FVector FlatRight(-Fwd2D.Y, Fwd2D.X, 0.0);
    const FVector Base = Survey.Line[W] + FlatRight * LateralCm;
    const double SurfZ = MonzaRoadSurfaceZCm(Survey, W, LateralCm);
    const FVector RoadN = Survey.RoadUp(W);
    return FVector(Base.X, Base.Y, SurfZ) + RoadN * ExtraUpCm;
}

TSharedRef<const FTourCircuitSurvey> BuildMonzaSurvey()
{
    TSharedRef<FTourCircuitSurvey> Out = MakeShared<FTourCircuitSurvey>();
    TArray<FSurveyRow3D> Rows;
    Rows.Append(MonzaSurveyRows, MonzaSamples);

    Out->BuildFromRows(Rows, {});

    TArray<FBendSpec> Bends;
    Bends.Reserve(UE_ARRAY_COUNT(MonzaMeta::CornerDefs));
    const double Spacing = Out->SpacingCm;
    for (const MonzaMeta::FMonzaCornerMeta& C : MonzaMeta::CornerDefs)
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
    Out->NominalHalfWidthCm = 650.0;
    Out->FieldHeightCm = -5.0;
    Out->bHasFlatFallbackGround = false;
    Out->OutOfWorldDropMarginCm = 600.0;

    // Italian Tricolore FIA Kerbs (Wave 0 3-color FKerbStyle: Verde / Bianco / Rosso)
    Out->KerbStyle.WidthCm = MonzaKerbWidthCm;
    Out->KerbStyle.PeakHeightCm = MonzaKerbPeakHeightCm;
    Out->KerbStyle.RibPitchCm = 66.7;
    Out->KerbStyle.InnerLipCm = 14.0;
    Out->KerbStyle.StripeColorCount = 3;
    Out->KerbStyle.PrimaryColor   = TrackPalette::MonzaKerbVerde;
    Out->KerbStyle.SecondaryColor = TrackPalette::MonzaKerbBianco;
    Out->KerbStyle.TertiaryColor  = TrackPalette::MonzaKerbRosso;
    Out->KerbStyle.AntiCutColor   = TrackPalette::MonzaAstroturf;
    Out->KerbStyle.bUseAntiCutAstro = true;

    // FIA Standing-Start Grid (all 20 staggered boxes on straight tarmac after Parabolica exit)
    Out->StartingGrid.MaxBoxes = MonzaMeta::GridMaxBoxes;
    Out->StartingGrid.FirstBoxStationCm = MonzaMeta::GridFirstBoxStationCm;
    Out->StartingGrid.LongitudinalStepCm = MonzaMeta::GridLongitudinalStepCm;
    Out->StartingGrid.LateralOffsetCm = MonzaMeta::GridLateralOffsetCm;
    Out->StartingGrid.PoleSide = MonzaMeta::GridPoleSide;
    Out->StartingGrid.BoxWidthCm = MonzaMeta::GridBoxWidthCm;
    Out->StartingGrid.LineThicknessCm = MonzaMeta::GridLineThicknessCm;
    Out->StartingGrid.SideArmLengthCm = MonzaMeta::GridSideArmLengthCm;
    Out->StartingGrid.FrontClearanceCm = MonzaMeta::GridFrontClearanceCm;

    // CRITICAL ISOLATION: Sopraelevata is NON-DRIVABLE -> Crossover.bActive MUST stay false!
    Out->Crossover = FCrossoverZone{};
    Out->Crossover.bActive = false;

    // Decoupled Wave 0 OverheadStructures contract for Sopraelevata viaduct over Serraglio
    FOverheadStructureZone Sopraelevata;
    Sopraelevata.StartM = MonzaMeta::SopraelevataStartM;
    Sopraelevata.EndM = MonzaMeta::SopraelevataEndM;
    Sopraelevata.SoffitZCm = MonzaMeta::SopraelevataSoffitZCm;
    Sopraelevata.DeckThicknessCm = MonzaMeta::SopraelevataDeckThickCm;
    Sopraelevata.PierClearanceCm = MonzaMeta::SopraelevataPierClearCm;
    Sopraelevata.AabbCm = FBox(
        FVector(MonzaMeta::SopraelevataAabbMinXCm, MonzaMeta::SopraelevataAabbMinYCm, MonzaMeta::SopraelevataAabbMinZCm),
        FVector(MonzaMeta::SopraelevataAabbMaxXCm, MonzaMeta::SopraelevataAabbMaxYCm, MonzaMeta::SopraelevataAabbMaxZCm));
    Out->OverheadStructures.Add(Sopraelevata);

    // Decoupled Wave 0 AcousticZones contract:
    //   1. Sopraelevata Underpass (Attack=0.040s, Release=0.090s, ForcedWall=2.2m, Reverb=+0.25)
    //   2. 1.12 km Concrete Pit Wall (WallSide=+1, MaxSlapDistM=10.0m, split across S/F wrap)
    FAcousticZone BridgeZone;
    BridgeZone.StartM = MonzaMeta::SopraelevataStartM;
    BridgeZone.EndM = MonzaMeta::SopraelevataEndM;
    BridgeZone.Kind = EAcousticZoneKind::UnderpassBridge;
    BridgeZone.WallSide = 0;
    BridgeZone.ReverbBoost = 0.25f;
    BridgeZone.MaxSlapDistM = 12.0f;
    BridgeZone.ForcedWallDistM = 2.2f;
    BridgeZone.AttackSec = 0.040f;
    BridgeZone.ReleaseSec = 0.090f;
    Out->AcousticZones.Add(BridgeZone);

    FAcousticZone PitSouth;
    PitSouth.StartM = MonzaMeta::PitWallStartM;
    PitSouth.EndM = MonzaMeta::Sector3EndM;
    PitSouth.Kind = EAcousticZoneKind::ConcretePitWall;
    PitSouth.WallSide = +1;
    PitSouth.ReverbBoost = 0.12f;
    PitSouth.MaxSlapDistM = 10.0f;
    PitSouth.ForcedWallDistM = 2.6f;
    PitSouth.AttackSec = 0.050f;
    PitSouth.ReleaseSec = 0.120f;
    Out->AcousticZones.Add(PitSouth);

    FAcousticZone PitNorth;
    PitNorth.StartM = 0.0;
    PitNorth.EndM = MonzaMeta::PitWallEndM;
    PitNorth.Kind = EAcousticZoneKind::ConcretePitWall;
    PitNorth.WallSide = +1;
    PitNorth.ReverbBoost = 0.12f;
    PitNorth.MaxSlapDistM = 10.0f;
    PitNorth.ForcedWallDistM = 2.6f;
    PitNorth.AttackSec = 0.050f;
    PitNorth.ReleaseSec = 0.120f;
    Out->AcousticZones.Add(PitNorth);

    // Audio 1.3 read-only 1D AmbientAcousticZones: Royal Park woodland corridors & covered grandstands
    // (preserves primary AcousticZones.Num() == 3 structural contract: Sopraelevata + 2 pit-wall halves).
    FAcousticZone CurvaGrandeForest;
    CurvaGrandeForest.StartM = 655.0;
    CurvaGrandeForest.EndM = 1235.0;
    CurvaGrandeForest.Kind = EAcousticZoneKind::ForestCorridor;
    CurvaGrandeForest.ReverbBoost = 0.08f;
    CurvaGrandeForest.AttackSec = 0.080f;
    CurvaGrandeForest.ReleaseSec = 0.140f;
    Out->AmbientAcousticZones.Add(CurvaGrandeForest);

    FAcousticZone LesmoForest;
    LesmoForest.StartM = 2068.0;
    LesmoForest.EndM = 2496.0;
    LesmoForest.Kind = EAcousticZoneKind::ForestCorridor;
    LesmoForest.ReverbBoost = 0.09f;
    LesmoForest.AttackSec = 0.080f;
    LesmoForest.ReleaseSec = 0.140f;
    Out->AmbientAcousticZones.Add(LesmoForest);

    FAcousticZone AscariGrandstand;
    AscariGrandstand.StartM = 3492.0;
    AscariGrandstand.EndM = 3766.0;
    AscariGrandstand.Kind = EAcousticZoneKind::Grandstand;
    AscariGrandstand.WallSide = +1;
    AscariGrandstand.ReverbBoost = 0.11f;
    AscariGrandstand.MaxSlapDistM = 9.0f;
    AscariGrandstand.AttackSec = 0.060f;
    AscariGrandstand.ReleaseSec = 0.130f;
    Out->AmbientAcousticZones.Add(AscariGrandstand);

    FAcousticZone ParabolicaGrandstand;
    ParabolicaGrandstand.StartM = 4695.0;
    ParabolicaGrandstand.EndM = 5085.0;
    ParabolicaGrandstand.Kind = EAcousticZoneKind::Grandstand;
    ParabolicaGrandstand.WallSide = -1;
    ParabolicaGrandstand.ReverbBoost = 0.11f;
    ParabolicaGrandstand.MaxSlapDistM = 9.0f;
    ParabolicaGrandstand.AttackSec = 0.060f;
    ParabolicaGrandstand.ReleaseSec = 0.130f;
    Out->AmbientAcousticZones.Add(ParabolicaGrandstand);

    // Authoritative FIA Monza GP data-driven drainage & Royal Park canopy evaporation zones
    // (Sopraelevata viaduct RainExposure=0 is derived automatically from Survey.OverheadStructures):
    Out->DrainageZones = {
        {  655.0, 1235.0, 0.10f, 0.90f, 0.82f, 3.6f, 0.48f }, // Curva Grande dense park canopy
        { 2068.0, 2496.0, 0.00f, 1.00f, 0.72f, 4.6f, 0.35f }, // Lesmo 1/2 dense Royal Park canopy shade
        { 3492.0, 3766.0, 0.15f, 0.85f, 0.52f, 7.0f, 0.78f }, // Ascari double camber inversion
        { 4695.0, 5085.0, 0.15f, 0.88f, 0.48f, 7.8f, 0.82f }, // Parabolica lowest basin (Z=0.0 m)
    };

    const FString FallbackPath = FPaths::ProjectContentDir() / TEXT("Monza") / TEXT("TerrainFallback.bin");
    if (!LoadMonzaTerrainFallbackBin(FallbackPath, Out->ElevationFallback))
    {
        UE_LOG(LogTemp, Warning, TEXT("MonzaCircuitBuilder: %s not found; synthesizing 7.04 km fallback grid"), *FallbackPath);
        SynthesizeMonzaFallbackGrid(*Out, Out->ElevationFallback);
    }
    Out->GroundFallbackBoundsCm = Out->ElevationFallback.BoundsCm;
    return Out;
}

void BuildMonzaGroundMask(const FTourCircuitSurvey& Survey, const FMonzaBuildGeometry& Geo, FMonzaGroundMask& OutMask)
{
    OutMask.Initialize(Survey.BoundsCm);
    OutMask.MarkBatch(Geo.Road, FMonzaGroundMask::FlagRoad);
    OutMask.MarkBatch(Geo.Kerbs, FMonzaGroundMask::FlagRoad);
    OutMask.MarkBatch(Geo.RunoffAsphalt, FMonzaGroundMask::FlagPaved);
    OutMask.MarkBatch(Geo.RunoffGravel, FMonzaGroundMask::FlagGravel);

    constexpr double MinShoulderWallMarginCm = 105.0;
    constexpr double KerbShoulderExcludeThreshold = 0.05;
    const int32 N = Survey.NumSamples();
    if (N >= 3)
    {
        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            const double D = Survey.StationsCm[I];
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const double SignY = (SideIdx == 1) ? 1.0 : -1.0;
                const double ProbeLatI = SignY * (Survey.Width(I) + 0.5 * MonzaKerbWidthCm);
                const double ProbeLatJ = SignY * (Survey.Width(J) + 0.5 * MonzaKerbWidthCm);
                const double KerbEnv = FMath::Max(
                    Survey.KerbEnvelopeAt(D, ProbeLatI, Survey.Width(I)),
                    Survey.KerbEnvelopeAt(Survey.StationsCm[J], ProbeLatJ, Survey.Width(J)));
                if (KerbEnv > KerbShoulderExcludeThreshold) continue;

                const double LimitI = FMath::Min(MonzaMaxShoulderOuterCm,
                    FMath::Max(MinShoulderWallMarginCm, Survey.Wall(I, SideIdx) - Survey.Width(I)));
                const double LimitJ = FMath::Min(MonzaMaxShoulderOuterCm,
                    FMath::Max(MinShoulderWallMarginCm, Survey.Wall(J, SideIdx) - Survey.Width(J)));
                const FVector InI = MonzaRoadOffsetSurface(Survey, I, SignY * Survey.Width(I));
                const FVector OutI = MonzaRoadOffsetSurface(Survey, I, SignY * (Survey.Width(I) + LimitI));
                const FVector InJ = MonzaRoadOffsetSurface(Survey, J, SignY * Survey.Width(J));
                const FVector OutJ = MonzaRoadOffsetSurface(Survey, J, SignY * (Survey.Width(J) + LimitJ));
                OutMask.MarkTriangle(InI, InJ, OutJ, FMonzaGroundMask::FlagPaved);
                OutMask.MarkTriangle(InI, OutJ, OutI, FMonzaGroundMask::FlagPaved);
            }
        }
    }

    // NEVER write Sopraelevata overhead bridge into FlagStructure! Only perimeter walls & tyre walls.
    OutMask.MarkBatch(Geo.Guardrails, FMonzaGroundMask::FlagStructure);
    OutMask.MarkBatch(Geo.TyreBarriers, FMonzaGroundMask::FlagStructure);
    OutMask.Finalize();
}

void FMonzaTerrainEvaluator::Initialize(const FTourCircuitSurvey& InSurvey, const FMonzaGroundMask* InGroundMask)
{
    Survey = &InSurvey;
    GroundMask = InGroundMask;
    HashCellCm = 4500.0;
    TrackHash.Reset();

    const int32 N = Survey->NumSamples();
    if (N < 3) return;
    for (int32 I = 0; I < N; ++I)
    {
        const FVector& P = Survey->Line[I];
        const FIntPoint Key(FMath::FloorToInt32(P.X / HashCellCm), FMath::FloorToInt32(P.Y / HashCellCm));
        TrackHash.FindOrAdd(Key).Add(I);
    }
}

double FMonzaTerrainEvaluator::EvalZCm(double X, double Y, double* OutAbsDistCm, double* OutClearWallM) const
{
    if (!Survey || !Survey->ElevationFallback.IsValid())
    {
        if (OutAbsDistCm) *OutAbsDistCm = 1e6;
        if (OutClearWallM) *OutClearWallM = 1e4;
        return 0.0;
    }

    bool bCov = false;
    const double FallbackZCm = Survey->FallbackHeightM(X, Y, bCov) * 100.0;
    const FIntPoint CenterKey(FMath::FloorToInt32(X / HashCellCm), FMath::FloorToInt32(Y / HashCellCm));
    const double SearchCutoff2 = FMath::Square(12000.0);
    int32 BestIdx = INDEX_NONE;
    double BestD2 = SearchCutoff2;

    for (int32 Dy = -3; Dy <= 3; ++Dy)
    {
        for (int32 Dx = -3; Dx <= 3; ++Dx)
        {
            const TArray<int32>* Bucket = TrackHash.Find(FIntPoint(CenterKey.X + Dx, CenterKey.Y + Dy));
            if (!Bucket) continue;
            for (int32 Idx : *Bucket)
            {
                const FVector& P = Survey->Line[Idx];
                const double D2 = FMath::Square(X - P.X) + FMath::Square(Y - P.Y);
                if (D2 < BestD2)
                {
                    BestD2 = D2;
                    BestIdx = Idx;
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

    // Refine local segment projection
    const FVector P0 = Survey->At(BestIdx);
    const FVector Fwd2 = Survey->Along2D(BestIdx);
    const FVector Right2(-Fwd2.Y, Fwd2.X, 0.0);
    const FVector2D Rel(X - P0.X, Y - P0.Y);
    const double SignedLatCm = Rel.X * Right2.X + Rel.Y * Right2.Y;
    const double AbsDistCm = FMath::Sqrt(BestD2);
    const int32 SideIdx = (SignedLatCm >= 0.0) ? 1 : 0;
    const double WallCm = Survey->Wall(BestIdx, SideIdx);
    const double ClearWallM = (FMath::Abs(SignedLatCm) - WallCm) * 0.01;

    if (OutAbsDistCm) *OutAbsDistCm = AbsDistCm;
    if (OutClearWallM) *OutClearWallM = ClearWallM;

    const double RoadZCm = MonzaRoadSurfaceZCm(*Survey, BestIdx, SignedLatCm);
    double BaseZCm = FallbackZCm;
    if (ClearWallM <= 1.5)
    {
        // Strictly depressed -24 cm underneath road, kerbs, runoff & gravel -> ZERO terrain poke-through!
        BaseZCm = RoadZCm - 24.0;
    }
    else
    {
        const double T = FMath::SmoothStep(1.5, 16.0, ClearWallM);
        BaseZCm = FMath::Lerp(RoadZCm - 20.0, FallbackZCm, T);
    }

    const double NearEnv = 1.0 - FMath::SmoothStep(6800.0, 8200.0, AbsDistCm);
    if (NearEnv <= 1e-4) return BaseZCm;

    double MaskGrassGate = 1.0;
    if (GroundMask && GroundMask->bBuilt)
    {
        if (GroundMask->SampleFlags(X, Y) != 0u) return BaseZCm;
        MaskGrassGate = FMath::SmoothStep(0.45, 1.85, double(GroundMask->BorderDistM(X, Y)));
    }

    const FVector2D Pm(X * 0.01, Y * 0.01);
    double SculptCm = 0.0;
    if (ClearWallM > 2.2 && ClearWallM < 6.8 && MaskGrassGate > 1e-4)
    {
        const double Phase = (ClearWallM - 2.2) / (6.8 - 2.2);
        const double Bell = 0.5 - 0.5 * FMath::Cos(2.0 * UE_DOUBLE_PI * Phase);
        SculptCm -= 34.0 * Bell * MaskGrassGate;
    }

    const double MicroGate = FMath::SmoothStep(6.0, 15.0, ClearWallM) * MaskGrassGate;
    if (MicroGate > 1e-4)
    {
        const double Swell = FMath::PerlinNoise2D(Pm / 30.0 + FVector2D(3.1, 7.4));
        const double Mound = FMath::PerlinNoise2D(Pm / 14.0 + FVector2D(11.9, 5.2));
        SculptCm += MicroGate * FMath::Clamp(18.0 * Swell + 8.0 * Mound, -18.0, 26.0);
    }

    return BaseZCm + SculptCm * NearEnv;
}

void BuildMonzaGeometry(const FTourCircuitSurvey& Survey, FMonzaBuildGeometry& Out,
                        FMonzaGroundMask* OutMask, FMonzaTerrainEvaluator* OutTerrainEval,
                        bool bBuildVisualTerrain)
{
    const int32 N = Survey.NumSamples();
    if (N < 3) return;
    const double LengthCm = Survey.LengthCm;

    // -----------------------------------------------------------------------
    // 1. Precompute per-station kerb envelopes, anti-cut sausage envelopes,
    //    racing rubber & braking load
    // -----------------------------------------------------------------------
    struct FMonzaSection
    {
        double Kerb[2] = {0.0, 0.0};
        double Sausage[2] = {0.0, 0.0};
        double Rubber = 0.0;
        double Load = 0.0;
        double ShoulderLimit[2] = {MonzaMaxShoulderOuterCm, MonzaMaxShoulderOuterCm};
    };
    TArray<FMonzaSection> Profile;
    Profile.SetNum(N);

    for (int32 I = 0; I < N; ++I)
    {
        const double D = Survey.StationsCm[I];
        FMonzaSection& S = Profile[I];

        for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
        {
            const double WallMargin = FMath::Max(105.0, Survey.Wall(I, SideIdx) - Survey.Width(I));
            S.ShoulderLimit[SideIdx] = FMath::Min(MonzaMaxShoulderOuterCm, WallMargin);
        }

        for (int32 BIdx = 0; BIdx < Survey.Bends.Num(); ++BIdx)
        {
            const FBendSpec& B = Survey.Bends[BIdx];
            const int32 Inner = B.SignedAngleRad > 0.0 ? 1 : 0;
            const int32 Outer = 1 - Inner;
            const double Apex = 0.5 * (B.EntryCm + B.ExitCm);
            if (B.bHasInnerKerb)
                S.Kerb[Inner] = FMath::Max(S.Kerb[Inner], MonzaEnvelopeWrap(D, LengthCm, B.EntryCm + 600.0, B.ExitCm - 600.0, 650.0));
            if (B.bHasOuterKerb)
                S.Kerb[Outer] = FMath::Max(S.Kerb[Outer], MonzaEnvelopeWrap(D, LengthCm, Apex + 500.0, B.ExitCm + 1650.0, 800.0));

            // Anti-cut smooth sausage kerbs strictly >= 1.46 m outside inner white line at chicanes
            // (T1/T2 Rettifilo [0,1], T4/T5 Roggia [3,4], T8-T10 Ascari [7,8,9])
            const bool bIsChicane = (BIdx == 0 || BIdx == 1 || BIdx == 3 || BIdx == 4 || BIdx == 7 || BIdx == 8 || BIdx == 9);
            if (bIsChicane && B.bHasInnerKerb)
            {
                S.Sausage[Inner] = FMath::Max(S.Sausage[Inner],
                    MonzaEnvelopeWrap(D, LengthCm, Apex - 600.0, Apex + 600.0, 450.0));
            }

            const double Radius = (B.ExitCm - B.EntryCm) / FMath::Max(1e-4, FMath::Abs(B.SignedAngleRad));
            const double Severity = 1.0 - FMath::SmoothStep(4300.0, 11000.0, Radius);
            const double Lockup = MonzaEnvelopeWrap(D, LengthCm, B.EntryCm - 4800.0, B.EntryCm + 350.0, 3600.0);
            S.Load = FMath::Max(S.Load, MonzaEnvelopeWrap(D, LengthCm, B.EntryCm - 5200.0, B.ExitCm, 3500.0) + Severity * Lockup);
            S.Rubber += double(Inner * 2 - 1) * (
                420.0 * MonzaEnvelopeWrap(D, LengthCm, Apex - 950.0, Apex + 950.0, 3800.0)
                - 180.0 * MonzaEnvelopeWrap(D, LengthCm, B.EntryCm - 3400.0, B.EntryCm - 800.0, 3100.0)
                - 140.0 * MonzaEnvelopeWrap(D, LengthCm, B.ExitCm + 200.0, B.ExitCm + 1500.0, 2700.0));
        }
        const double W = Survey.Width(I);
        S.Rubber = FMath::Clamp(S.Rubber, -W + 175.0, W - 175.0);
    }

    // -----------------------------------------------------------------------
    // 2. Seamless Stitched 3D Roadway (Sec 4) + Italian Tricolore FIA Kerbs (Sec 10)
    //    - PeriodLength = 5793.0 m, HalfPeriod = 2896.5 m (matches M_MonzaAsphalt!)
    //    - 3-Color Tricolore kerbs (BlockIdx % 3: Verde / Bianco / Rosso)
    //    - Safe anti-cut sausage kerbs >= 146 cm outside inner white line (Peak <= 4.80 cm!)
    // -----------------------------------------------------------------------
    static constexpr double RibSub[] = {
        0.0, 0.11, 1.0 / 3.0, 1.0 / 3.0 + 0.11, 2.0 / 3.0, 2.0 / 3.0 + 0.11, 1.0
    };
    static constexpr double KerbCuts[] = {0.0, 14.0, 48.0, 84.0, MonzaKerbWidthCm};
    static constexpr double CrownCuts[] = {-Edge + 16.0, -500.0, -250.0, 0.0, 250.0, 500.0, Edge - 16.0};

    const FLinearColor MonzaAsphalt(0.044f, 0.045f, 0.048f);
    const FLinearColor KerbVerde  = Survey.KerbStyle.PrimaryColor;
    const FLinearColor KerbBianco = Survey.KerbStyle.SecondaryColor;
    const FLinearColor KerbRosso  = Survey.KerbStyle.TertiaryColor;
    const FLinearColor AntiCutGreen = Survey.KerbStyle.AntiCutColor;
    const FLinearColor SausageYellow(0.72f, 0.44f, 0.018f);

    const double PeriodLength = 5793.0;
    const double HalfPeriod = 2896.5;

    for (int32 I = 0; I < N; ++I)
    {
        const int32 J = (I + 1) % N;
        const FMonzaSection& A = Profile[I];
        const FMonzaSection& B = Profile[J];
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
            if (FMath::Abs(R0 - L0) < 0.25 && FMath::Abs(R1 - L1) < 0.25) return;

            const int32 First = Target.Points.Num();
            const FVector P0R = MonzaRoadOffsetSurface(Survey, I, R0);
            const FVector P1R = MonzaRoadOffsetSurface(Survey, J, R1);
            const FVector P0L = MonzaRoadOffsetSurface(Survey, I, L0);
            const FVector P1L = MonzaRoadOffsetSurface(Survey, J, L1);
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
                const double SausEnv = FMath::Lerp(A.Sausage[Side], B.Sausage[Side], F);
                const FVector LocalUp = FMath::Lerp(UpI, UpJ, F).GetSafeNormal();
                if (DistOut > 0.0 && DistOut < MonzaKerbWidthCm && Env > 0.0)
                {
                    *Verts[K] += LocalUp * MonzaKerbHeightCm(DistOut, Env, F);
                }
                else if (DistOut > MonzaSausageStartCm && DistOut < MonzaSausageEndCm && SausEnv > 0.0)
                {
                    *Verts[K] += LocalUp * MonzaSausageHeightCm(DistOut, SausEnv);
                }
                if (bBevelShade && Env > 0.05)
                {
                    const double Wave = MonzaKerbWave(F);
                    float Sh = 1.f;
                    if (DistOut <= 0.5) Sh = 0.85f;
                    else if (DistOut >= MonzaKerbWidthCm - 0.5) Sh = 0.78f;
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
                    if (AcrossCm < 1.0 || AcrossCm > MonzaKerbWidthCm - 1.0)
                    {
                        const float Wear = 0.10f + 0.34f * float(FMath::Square(FMath::Sin(RowF * 2.73 + Y * 0.13)));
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
            Strip(CrownCuts[C - 1], CrownCuts[C], MonzaAsphalt);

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
            const bool bSausage = FMath::Max(A.Sausage[Side], B.Sausage[Side]) > 0.05;

            // Italian Tricolore 3-color cycling (BlockIdx % 3: Verde -> Bianco -> Rosso)
            FLinearColor Paint = MonzaAsphalt * 0.88f;
            if (bCorner)
            {
                const int32 ColorCount = FMath::Max(2, Survey.KerbStyle.StripeColorCount);
                const int32 Mod = (I % ColorCount);
                if (Mod == 0) Paint = KerbVerde;
                else if (Mod == 1) Paint = KerbBianco;
                else Paint = KerbRosso;
            }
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
                    SubBandTo(Out.Road, Edge + MonzaKerbWidthCm, Edge + 117.0, F0, F1, bCorner ? Ink : MonzaAsphalt * 0.84f, false);
                }
            }
            else
            {
                BandTo(Out.Road, Edge - 16.0, Edge, Chalk * 0.96f);
                for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                    BandTo(KerbTarget, Edge + KerbCuts[K - 1], Edge + KerbCuts[K], Paint);
                BandTo(Out.Road, Edge + MonzaKerbWidthCm, Edge + 117.0, bCorner ? Ink : MonzaAsphalt * 0.84f);
            }

            if (bCorner)
            {
                if (bSausage)
                {
                    // Flat green apron [117..146 cm], then smooth <=4.80 cm yellow sausage hump [146..194 cm]
                    BandTo(Out.Road, Edge + 117.0, Edge + MonzaSausageStartCm, AntiCutGreen);
                    BandTo(Out.Road, Edge + MonzaSausageStartCm, Edge + 162.0, SausageYellow);
                    BandTo(Out.Road, Edge + 162.0, Edge + 178.0, SausageYellow * 1.06f);
                    BandTo(Out.Road, Edge + 178.0, Edge + MonzaSausageEndCm, SausageYellow);
                    BandTo(Out.Road, Edge + MonzaSausageEndCm, Edge + MonzaMaxShoulderOuterCm, Chalk * 0.86f);
                }
                else
                {
                    BandTo(Out.Road, Edge + 117.0, Edge + 196.0, AntiCutGreen);
                    BandTo(Out.Road, Edge + 196.0, Edge + MonzaMaxShoulderOuterCm, Chalk * 0.86f);
                }
            }
            else
            {
                BandTo(Out.Road, Edge + 117.0, Edge + 191.0, MonzaAsphalt * 0.84f);
                BandTo(Out.Road, Edge + 191.0, Edge + MonzaMaxShoulderOuterCm, TrackPalette::ConcreteDrainApronLight);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 3. 3D S/F Chequered Line & 20 Staggered FIA Grid Boxes (on straight tarmac!)
    // -----------------------------------------------------------------------
    {
        const FLinearColor GridPaint(0.68f, 0.68f, 0.65f);
        const FLinearColor GridDark(0.032f, 0.035f, 0.039f);
        const FTransform StartFrame = Survey.TransformAtStationCm(0.0, 0.0, 0.0);
        for (int32 X = 0; X < 2; ++X)
        {
            for (int32 Y = -20; Y < 20; ++Y)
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
    // 4. Paved FIA Runoffs & Escape Roads (Sec 8) + 7 FIA Gravel Traps (Sec 9)
    //    - Strictly enforces Parabolica >= 2.2 m paved margin, Lesmo/Ascari >= 1.5 m!
    // -----------------------------------------------------------------------
    {
        const FLinearColor RunoffAsphColor(0.072f, 0.074f, 0.078f);
        const FLinearColor RunoffGravelColor(0.42f, 0.40f, 0.37f);
        const FLinearColor PitAsphColor(0.060f, 0.062f, 0.066f);

        auto FindGravelZone = [&](double StationM, int32 SideSign) -> const MonzaMeta::FMonzaGravelZoneMeta*
        {
            for (const MonzaMeta::FMonzaGravelZoneMeta& Z : MonzaMeta::GravelZones)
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

            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const double InnerOffI = Survey.Width(I) + Profile[I].ShoulderLimit[SideIdx];
                const double InnerOffJ = Survey.Width(J) + Profile[J].ShoulderLimit[SideIdx];
                const double OuterOffI = Survey.Wall(I, SideIdx) + 40.0;
                const double OuterOffJ = Survey.Wall(J, SideIdx) + 40.0;

                const double WallSpanI = OuterOffI - InnerOffI;
                const double WallSpanJ = OuterOffJ - InnerOffJ;
                if (WallSpanI < 8.0 && WallSpanJ < 8.0) continue;

                const double SafeOuterI = FMath::Max(InnerOffI + 1.0, OuterOffI);
                const double SafeOuterJ = FMath::Max(InnerOffJ + 1.0, OuterOffJ);
                const FVector InI = MonzaRoadOffsetSurface(Survey, I, double(SideSign) * InnerOffI, 0.0);
                const FVector InJ = MonzaRoadOffsetSurface(Survey, J, double(SideSign) * InnerOffJ, 0.0);
                const FVector OutI = MonzaRoadOffsetSurface(Survey, I, double(SideSign) * SafeOuterI, -FMath::Min(6.0, FMath::Max(0.0, WallSpanI) * 0.002));
                const FVector OutJ = MonzaRoadOffsetSurface(Survey, J, double(SideSign) * SafeOuterJ, -FMath::Min(6.0, FMath::Max(0.0, WallSpanJ) * 0.002));

                const MonzaMeta::FMonzaGravelZoneMeta* GravelZone = FindGravelZone(StMI, SideSign);
                const bool bUseGravel = (GravelZone != nullptr) && (WallSpanI > 650.0) && (WallSpanJ > 650.0);
                const bool bPitLane = (SideSign > 0) && (StMI > MonzaMeta::PitWallStartM || StMI < MonzaMeta::PitWallEndM);
                const FVector2D StUV0_I(StMI, double(SideSign));
                const FVector2D StUV0_J(StMJ, double(SideSign));

                if (bUseGravel)
                {
                    // Outer edge of shoulder is already ~2.07 m outside white line; add extra paved apron
                    // so paved margin before gravel strictly satisfies Parabolica >= 2.2 m & Lesmo/Ascari >= 1.5 m!
                    const double TargetFrac = GravelZone->bDeepGravel ? 0.32 : 0.42;
                    const double ApronFracI = FMath::Clamp(FMath::Max(TargetFrac, GravelZone->MinPavedMarginCm / WallSpanI), 0.25, 0.62);
                    const double ApronFracJ = FMath::Clamp(FMath::Max(TargetFrac, GravelZone->MinPavedMarginCm / WallSpanJ), 0.25, 0.62);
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
    // 5. Watertight Perimeter Armco Barriers + Concrete Pit Wall & Viaduct Guard Walls
    // -----------------------------------------------------------------------
    {
        const FLinearColor ArmcoSteel(0.46f, 0.48f, 0.50f);
        const FLinearColor PitWallConcrete(0.56f, 0.57f, 0.56f);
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
                const bool bPitWall = (SideIdx == 1) && (StM >= MonzaMeta::PitWallStartM || StM <= MonzaMeta::PitWallEndM);
                const bool bViaductWall = (StM >= MonzaMeta::SopraelevataStartM - 12.0 && StM <= MonzaMeta::SopraelevataEndM + 12.0);
                const double InnerOff = double(SideSign) * Survey.Wall(I, SideIdx);
                const double OuterOff = double(SideSign) * (Survey.Wall(I, SideIdx) + MonzaWallThickCm);
                const FVector BaseIn = MonzaRoadOffsetSurface(Survey, I, InnerOff, 0.0);
                const FVector BaseOut = MonzaRoadOffsetSurface(Survey, I, OuterOff, 0.0);

                InBot.Add(BaseIn + FVector(0.0, 0.0, MonzaDefaultWallEmbedCm));
                InTop.Add(BaseIn + FVector(0.0, 0.0, MonzaParapetHeightCm));
                OutTop.Add(BaseOut + FVector(0.0, 0.0, MonzaParapetHeightCm));
                OutBot.Add(BaseOut + FVector(0.0, 0.0, MonzaDefaultWallEmbedCm));
                FaceCols.Add((bPitWall || bViaductWall) ? PitWallConcrete : ArmcoSteel);
            }
            if (SideSign < 0)
                MonzaAppendWallStrip(Out.Guardrails, InBot, InTop, OutTop, OutBot, FaceCols, ArmcoTop, true, false);
            else
                MonzaAppendWallStrip(Out.Guardrails, OutBot, OutTop, InTop, InBot, FaceCols, ArmcoTop, true, false);
        }

        // Dedicated concrete pit-wall & viaduct pier concrete wall strip into Geo.Structures
        // (published onto TrackStructures with TagConcreteBarrier + ConcreteWallPhysMat!)
        auto EmitConcreteSection = [&](double StartM, double EndM, int32 SideIdx)
        {
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            const int32 I0 = FMath::Clamp(Survey.SampleIndex(StartM * 100.0), 0, N - 1);
            const int32 I1 = FMath::Clamp(Survey.SampleIndex(EndM * 100.0), 0, N - 1);
            if (I1 <= I0 + 2) return;
            const int32 Count = I1 - I0 + 1;
            TArray<FVector> InBot, InTop, OutTop, OutBot;
            TArray<FLinearColor> FaceCols;
            InBot.Reserve(Count); InTop.Reserve(Count); OutTop.Reserve(Count); OutBot.Reserve(Count); FaceCols.Reserve(Count);
            for (int32 I = I0; I <= I1; ++I)
            {
                const double InnerOff = double(SideSign) * (Survey.Wall(I, SideIdx) - 4.0);
                const double OuterOff = double(SideSign) * (Survey.Wall(I, SideIdx) + 52.0);
                const FVector BaseIn = MonzaRoadOffsetSurface(Survey, I, InnerOff, 0.0);
                const FVector BaseOut = MonzaRoadOffsetSurface(Survey, I, OuterOff, 0.0);
                InBot.Add(BaseIn + FVector(0.0, 0.0, -40.0));
                InTop.Add(BaseIn + FVector(0.0, 0.0, MonzaParapetHeightCm + 6.0));
                OutTop.Add(BaseOut + FVector(0.0, 0.0, MonzaParapetHeightCm + 6.0));
                OutBot.Add(BaseOut + FVector(0.0, 0.0, -40.0));
                FaceCols.Add(PitWallConcrete);
            }
            if (SideSign < 0)
                MonzaAppendWallStrip(Out.Structures, InBot, InTop, OutTop, OutBot, FaceCols, PitWallConcrete, false, false);
            else
                MonzaAppendWallStrip(Out.Structures, OutBot, OutTop, InTop, InBot, FaceCols, PitWallConcrete, false, false);
        };
        EmitConcreteSection(MonzaMeta::PitWallStartM, MonzaMeta::Sector3EndM - 4.0, 1);
        EmitConcreteSection(4.0, MonzaMeta::PitWallEndM, 1);
        EmitConcreteSection(MonzaMeta::SopraelevataStartM - 10.0, MonzaMeta::SopraelevataEndM + 10.0, 0);
        EmitConcreteSection(MonzaMeta::SopraelevataStartM - 10.0, MonzaMeta::SopraelevataEndM + 10.0, 1);
    }

    // -----------------------------------------------------------------------
    // 6. FIA Red-White Tyre Walls at Outer Gravel & T1/T4 Escape Zones
    // -----------------------------------------------------------------------
    {
        const FLinearColor TyreDark(0.045f, 0.047f, 0.052f);
        const double TyreDepthCm = 115.0;
        const double TyreHeightCm = 118.0;
        const double TyreEmbedCm = -25.0;

        auto EmitTyreZone = [&](double StartM, double EndM, int32 SideSign)
        {
            const int32 SideIdx = (SideSign > 0) ? 1 : 0;
            const int32 I0 = FMath::Clamp(Survey.SampleIndex(StartM * 100.0), 0, N - 1);
            const int32 I1 = FMath::Clamp(Survey.SampleIndex(EndM * 100.0), 0, N - 1);
            if (I1 <= I0 + 2) return;

            TArray<FVector> InBot, InTop, OutTop, OutBot;
            TArray<FLinearColor> FaceCols;
            const int32 Count = I1 - I0 + 1;
            InBot.Reserve(Count); InTop.Reserve(Count); OutTop.Reserve(Count); OutBot.Reserve(Count); FaceCols.Reserve(Count);

            for (int32 I = I0; I <= I1; ++I)
            {
                const double WallDist = Survey.Wall(I, SideIdx);
                const double SafeFront = FMath::Max(Survey.Width(I) + 420.0, WallDist - TyreDepthCm - 8.0);
                const double Back = SafeFront + TyreDepthCm;
                const FVector BaseFront = MonzaRoadOffsetSurface(Survey, I, double(SideSign) * SafeFront, 0.0);
                const FVector BaseBack = MonzaRoadOffsetSurface(Survey, I, double(SideSign) * Back, 0.0);
                InBot.Add(BaseFront + FVector(0.0, 0.0, TyreEmbedCm));
                InTop.Add(BaseFront + FVector(0.0, 0.0, TyreHeightCm));
                OutTop.Add(BaseBack + FVector(0.0, 0.0, TyreHeightCm));
                OutBot.Add(BaseBack + FVector(0.0, 0.0, TyreEmbedCm));
                FaceCols.Add(TyreDark);
            }
            if (SideSign < 0)
                MonzaAppendWallStrip(Out.TyreBarriers, InBot, InTop, OutTop, OutBot, FaceCols, TyreDark * 1.15f, false, true);
            else
                MonzaAppendWallStrip(Out.TyreBarriers, OutBot, OutTop, InTop, InBot, FaceCols, TyreDark * 1.15f, false, true);
        };

        // T1 Rettifilo straight-on escape tyre wall + all 7 FIA gravel traps
        EmitTyreZone(468.0, 540.0, -1);
        for (const MonzaMeta::FMonzaGravelZoneMeta& Z : MonzaMeta::GravelZones)
            EmitTyreZone(Z.StartM, Z.EndM, Z.Side);
    }

    // -----------------------------------------------------------------------
    // 7. 2048x2048 Monza GroundMask + >= 6.8 km Continuous Lombardy Parkland Terrain
    // -----------------------------------------------------------------------
    FMonzaGroundMask LocalMask;
    FMonzaGroundMask& ActiveMask = OutMask ? *OutMask : LocalMask;
    BuildMonzaGroundMask(Survey, Out, ActiveMask);

    FMonzaTerrainEvaluator LocalEval;
    FMonzaTerrainEvaluator& ActiveEval = OutTerrainEval ? *OutTerrainEval : LocalEval;
    ActiveEval.Initialize(Survey, &ActiveMask);

    {
        const FElevationFallbackGrid& Grid = Survey.ElevationFallback;
        if (Grid.IsValid())
        {
            const int32 NX = Grid.NX;
            const int32 NY = Grid.NY;
            const int32 CellX = NX - 1;
            const int32 CellY = NY - 1;
            constexpr int32 Sub = FMonzaTerrainEvaluator::NearSubdiv; // 16.0 m / 4 = 4.0 m!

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
                    if (AbsDistCm <= FMonzaTerrainEvaluator::NearCorridorCm)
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

            auto MakeLombardyTerrainColor = [](double ZCm, double DistM) -> FColor
            {
                const float ElevFrac = float(FMath::Clamp(ZCm / FMath::Max(1.0, MonzaMeta::ReliefCm), 0.0, 1.0));
                const float ParkMix = float(FMath::SmoothStep(25.0, 110.0, DistM));
                FLinearColor Grass = FMath::Lerp(
                    TrackPalette::MonzaTerrainMeadow,
                    TrackPalette::MonzaTerrainWoodland,
                    ParkMix);
                Grass *= FMath::Lerp(0.94f, 1.06f, ElevFrac);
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
                        CoarseCols[Iy * NX + Ix] = MakeLombardyTerrainColor(Z, FMath::Min(AbsDistCm * 0.01, 140.0));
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

                // Watertight 4.0 m NearTerrain stitched seamlessly to 16.0 m FarTerrain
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
                            const double Z = ActiveEval.EvalZCm(X, Y, &AbsDistCm);
                            FineZ[K] = Z;
                            FineCols[K] = MakeLombardyTerrainColor(Z, FMath::Min(AbsDistCm * 0.01, 140.0));
                        }
                    });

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

            // Hidden Off-Track Chaos TerrainCollision (Sec 5): corridor-filtered mesh
            // Perf 1.4-A3: Retain every 32 m quad touching the 110 m NearCellTier corridor plus
            // a 1-cell (16 m) outer halo (>= 126 m from centerline vs <= 42 m max Monza outer wall)
            // instead of emitting the entire 7.04 km x 7.04 km Parco di Monza woodland.
            // Strictly preserve original 32 m (Step = 2) quads everywhere within NearCellTier == 2
            // (<= 52 m, covering road, kerbs, runoffs, gravel, and barriers) so FTourTiles
            // LargeFaceSpanCm (> 20 m) filtering and AsphaltCells remain 100% bit-identical
            // (0.000 s lap drift); apply 3x3 (10.67 m) subdivision only in the outer 52..110 m
            // off-track buffer ring (strictly outside all barriers).
            {
                const int32 Step = 2;
                const int32 GX = (NX - 1) / Step + 1;
                const int32 GY = (NY - 1) / Step + 1;
                const int32 QuadX = GX - 1;
                const int32 QuadY = GY - 1;
                constexpr int32 OuterSub = 3;
                constexpr int32 OuterStride = OuterSub + 1;

                TArray<uint8> ActiveQuad;
                ActiveQuad.SetNumZeroed(QuadX * QuadY);
                TArray<uint8> ActiveVert;
                ActiveVert.SetNumZeroed(GX * GY);

                struct FOuterBufferCell
                {
                    int32 Jx = 0, Jy = 0;
                    double X0 = 0.0, Y0 = 0.0, X1 = 0.0, Y1 = 0.0;
                    double SubZ[OuterStride * OuterStride];
                };
                TArray<FOuterBufferCell> OuterBufferCells;
                OuterBufferCells.Reserve(1024);

                int32 CoarseQuadCount = 0;
                for (int32 Jy = 0; Jy < QuadY; ++Jy)
                {
                    const int32 Cy0 = FMath::Min(Jy * Step, CellY - 1);
                    const int32 Cy1 = FMath::Min(Cy0 + 1, CellY - 1);
                    const int32 CyMin = FMath::Max(0, Jy * Step - 1);
                    const int32 CyMax = FMath::Min(CellY - 1, Jy * Step + Step);
                    for (int32 Jx = 0; Jx < QuadX; ++Jx)
                    {
                        const int32 Cx0 = FMath::Min(Jx * Step, CellX - 1);
                        const int32 Cx1 = FMath::Min(Cx0 + 1, CellX - 1);
                        const uint8 T00 = NearCellTier[Cy0 * CellX + Cx0];
                        const uint8 T10 = NearCellTier[Cy0 * CellX + Cx1];
                        const uint8 T01 = NearCellTier[Cy1 * CellX + Cx0];
                        const uint8 T11 = NearCellTier[Cy1 * CellX + Cx1];
                        const bool bInnerTrackZone = (T00 == 2u) || (T10 == 2u) || (T01 == 2u) || (T11 == 2u);
                        const bool bOuterNearRing = !bInnerTrackZone && ((T00 == 1u) || (T10 == 1u) || (T01 == 1u) || (T11 == 1u));

                        if (bOuterNearRing)
                        {
                            ActiveQuad[Jy * QuadX + Jx] = 2u;
                            FOuterBufferCell& C = OuterBufferCells.AddDefaulted_GetRef();
                            C.Jx = Jx;
                            C.Jy = Jy;
                            C.X0 = Grid.BoundsCm.Min.X + double(Cx0) * Grid.CellCm;
                            C.Y0 = Grid.BoundsCm.Min.Y + double(Cy0) * Grid.CellCm;
                            C.X1 = Grid.BoundsCm.Min.X + double(FMath::Min(Cx0 + Step, NX - 1)) * Grid.CellCm;
                            C.Y1 = Grid.BoundsCm.Min.Y + double(FMath::Min(Cy0 + Step, NY - 1)) * Grid.CellCm;
                            continue;
                        }

                        bool bEmitCoarse = bInnerTrackZone;
                        if (!bEmitCoarse)
                        {
                            const int32 CxMin = FMath::Max(0, Jx * Step - 1);
                            const int32 CxMax = FMath::Min(CellX - 1, Jx * Step + Step);
                            for (int32 Cy = CyMin; Cy <= CyMax && !bEmitCoarse; ++Cy)
                            {
                                const uint8* RowTier = NearCellTier.GetData() + Cy * CellX;
                                for (int32 Cx = CxMin; Cx <= CxMax; ++Cx)
                                {
                                    if (RowTier[Cx] != 0u)
                                    {
                                        bEmitCoarse = true;
                                        break;
                                    }
                                }
                            }
                        }

                        if (bEmitCoarse)
                        {
                            ActiveQuad[Jy * QuadX + Jx] = 1u;
                            ActiveVert[Jy * GX + Jx] = 1u;
                            ActiveVert[Jy * GX + (Jx + 1)] = 1u;
                            ActiveVert[(Jy + 1) * GX + Jx] = 1u;
                            ActiveVert[(Jy + 1) * GX + (Jx + 1)] = 1u;
                            ++CoarseQuadCount;
                        }
                    }
                }

                TArray<double> FarZ;
                FarZ.SetNumZeroed(GX * GY);
                ParallelFor(GY, [&](int32 Jy)
                {
                    const int32 Sy = FMath::Min(Jy * Step, NY - 1);
                    const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
                    for (int32 Jx = 0; Jx < GX; ++Jx)
                    {
                        const int32 VKey = Jy * GX + Jx;
                        if (!ActiveVert[VKey]) continue;
                        const int32 Sx = FMath::Min(Jx * Step, NX - 1);
                        const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
                        FarZ[VKey] = ActiveEval.EvalZCm(X, Y);
                    }
                });

                ParallelFor(OuterBufferCells.Num(), [&](int32 Idx)
                {
                    FOuterBufferCell& C = OuterBufferCells[Idx];
                    for (int32 Sy = 0; Sy <= OuterSub; ++Sy)
                    {
                        const double Py = FMath::Lerp(C.Y0, C.Y1, double(Sy) / double(OuterSub));
                        for (int32 Sx = 0; Sx <= OuterSub; ++Sx)
                        {
                            const double Px = FMath::Lerp(C.X0, C.X1, double(Sx) / double(OuterSub));
                            C.SubZ[Sy * OuterStride + Sx] = ActiveEval.EvalZCm(Px, Py);
                        }
                    }
                });

                TArray<int32> FarIdx;
                FarIdx.Init(INDEX_NONE, GX * GY);
                const int32 EstVerts = FMath::Max(CoarseQuadCount + OuterBufferCells.Num() * (OuterStride * OuterStride) + 256, 4);
                const int32 EstIndices = (CoarseQuadCount + OuterBufferCells.Num() * (OuterSub * OuterSub)) * 6;
                Out.TerrainCollision.Points.Reserve(EstVerts);
                Out.TerrainCollision.Normals.Reserve(EstVerts);
                Out.TerrainCollision.Tangents.Reserve(EstVerts);
                Out.TerrainCollision.UVs.Reserve(EstVerts);
                Out.TerrainCollision.UV1.Reserve(EstVerts);
                Out.TerrainCollision.Colors.Reserve(EstVerts);
                Out.TerrainCollision.Indices.Reserve(EstIndices);

                for (int32 Jy = 0; Jy < GY; ++Jy)
                {
                    const int32 Sy = FMath::Min(Jy * Step, NY - 1);
                    const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
                    for (int32 Jx = 0; Jx < GX; ++Jx)
                    {
                        const int32 VKey = Jy * GX + Jx;
                        if (!ActiveVert[VKey]) continue;
                        const int32 Sx = FMath::Min(Jx * Step, NX - 1);
                        const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
                        const int32 VIdx = Out.TerrainCollision.Points.Emplace(X, Y, FarZ[VKey]);
                        Out.TerrainCollision.Normals.Add(FVector::UpVector);
                        Out.TerrainCollision.Tangents.Emplace(FVector::ForwardVector, false);
                        Out.TerrainCollision.UVs.Emplace(X * 0.001, Y * 0.001);
                        Out.TerrainCollision.UV1.Emplace(0.0, 0.0);
                        Out.TerrainCollision.Colors.Add(FColor::White);
                        FarIdx[VKey] = VIdx;
                    }
                }

                int32 OuterCursor = 0;
                for (int32 Jy = 0; Jy < QuadY; ++Jy)
                {
                    for (int32 Jx = 0; Jx < QuadX; ++Jx)
                    {
                        const uint8 QuadTier = ActiveQuad[Jy * QuadX + Jx];
                        if (QuadTier == 0u) continue;
                        if (QuadTier == 1u)
                        {
                            const int32 I00 = FarIdx[Jy * GX + Jx];
                            const int32 I10 = FarIdx[Jy * GX + (Jx + 1)];
                            const int32 I01 = FarIdx[(Jy + 1) * GX + Jx];
                            const int32 I11 = FarIdx[(Jy + 1) * GX + (Jx + 1)];
                            Out.TerrainCollision.Indices.Append({I00, I11, I10, I00, I01, I11});
                        }
                        else
                        {
                            const FOuterBufferCell& C = OuterBufferCells[OuterCursor++];
                            const int32 Base = Out.TerrainCollision.Points.Num();
                            for (int32 Sy = 0; Sy <= OuterSub; ++Sy)
                            {
                                const double Py = FMath::Lerp(C.Y0, C.Y1, double(Sy) / double(OuterSub));
                                for (int32 Sx = 0; Sx <= OuterSub; ++Sx)
                                {
                                    const double Px = FMath::Lerp(C.X0, C.X1, double(Sx) / double(OuterSub));
                                    Out.TerrainCollision.Points.Emplace(Px, Py, C.SubZ[Sy * OuterStride + Sx]);
                                    Out.TerrainCollision.Normals.Add(FVector::UpVector);
                                    Out.TerrainCollision.Tangents.Emplace(FVector::ForwardVector, false);
                                    Out.TerrainCollision.UVs.Emplace(Px * 0.001, Py * 0.001);
                                    Out.TerrainCollision.UV1.Emplace(0.0, 0.0);
                                    Out.TerrainCollision.Colors.Add(FColor::White);
                                }
                            }
                            for (int32 Sy = 0; Sy < OuterSub; ++Sy)
                            {
                                for (int32 Sx = 0; Sx < OuterSub; ++Sx)
                                {
                                    const int32 A = Base + Sy * OuterStride + Sx;
                                    const int32 B = A + 1;
                                    const int32 CIdx = A + OuterStride + 1;
                                    const int32 D = A + OuterStride;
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
constexpr uint8 MonzaMaxDistThirds = 240u;

void ComputeMonzaDistanceField(const TArray<uint8>& Flags, int32 NX, int32 NY,
                               uint8 TargetMask, bool bZeroIsTarget, TArray<uint8>& OutDist)
{
    OutDist.SetNumUninitialized(NX * NY);
    for (int32 I = 0; I < NX * NY; ++I)
    {
        const bool bHit = bZeroIsTarget ? (Flags[I] == 0u) : ((Flags[I] & TargetMask) != 0u);
        OutDist[I] = bHit ? 0u : MonzaMaxDistThirds;
    }
    for (int32 Iy = 0; Iy < NY; ++Iy)
    {
        const int32 Row = Iy * NX;
        for (int32 Ix = 0; Ix < NX; ++Ix)
        {
            uint8 D = OutDist[Row + Ix];
            if (D == 0u) continue;
            if (Ix > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row + Ix - 1] + 3)));
            if (Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row - NX + Ix] + 3)));
            if (Ix > 0 && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row - NX + Ix - 1] + 4)));
            if (Ix + 1 < NX && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row - NX + Ix + 1] + 4)));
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
            if (Ix + 1 < NX) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row + Ix + 1] + 3)));
            if (Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row + NX + Ix] + 3)));
            if (Ix + 1 < NX && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row + NX + Ix + 1] + 4)));
            if (Ix > 0 && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MonzaMaxDistThirds, OutDist[Row + NX + Ix - 1] + 4)));
            OutDist[Row + Ix] = D;
        }
    }
}

float SampleMonzaBilinearM(const TArray<uint8>& Field, int32 NX, int32 NY, double Gx, double Gy)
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
    return float((Top + (Bot - Top) * Fy) * FMonzaGroundMask::DistUnitM);
}
} // namespace

void FMonzaGroundMask::Initialize(const FBox& SurveyBoundsCm)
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

void FMonzaGroundMask::MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag)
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

void FMonzaGroundMask::MarkBatch(const FBatch& Batch, uint8 Flag, const FBox2D* SkipHighAabbCm, double SkipMinZCm)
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

void FMonzaGroundMask::Finalize()
{
    if (Flags.IsEmpty()) return;
    ParallelFor(4, [this](int32 JobIdx)
    {
        switch (JobIdx)
        {
        case 0: ComputeMonzaDistanceField(Flags, NX, NY, FlagPaved | FlagGravel | FlagRoad, false, DistBorder); break;
        case 1: ComputeMonzaDistanceField(Flags, NX, NY, FlagStructure, false, DistBarrier); break;
        case 2: ComputeMonzaDistanceField(Flags, NX, NY, FlagGravel, false, DistGravel); break;
        case 3: ComputeMonzaDistanceField(Flags, NX, NY, 0u, true, DistGrass); break;
        default: break;
        }
    });
    bBuilt = true;
}

uint8 FMonzaGroundMask::SampleFlags(double X, double Y) const
{
    if (Flags.IsEmpty()) return 0u;
    const int32 Ix = FMath::FloorToInt((X - MinX) / CellCm);
    const int32 Iy = FMath::FloorToInt((Y - MinY) / CellCm);
    if (Ix < 0 || Ix >= NX || Iy < 0 || Iy >= NY) return 0u;
    return Flags[Iy * NX + Ix];
}

float FMonzaGroundMask::BorderDistM(double X, double Y) const
{
    if (!bBuilt || DistBorder.IsEmpty()) return 999.0f;
    return SampleMonzaBilinearM(DistBorder, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FMonzaGroundMask::BarrierDistM(double X, double Y) const
{
    if (!bBuilt || DistBarrier.IsEmpty()) return 999.0f;
    return SampleMonzaBilinearM(DistBarrier, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FMonzaGroundMask::GravelDistM(double X, double Y) const
{
    if (!bBuilt || DistGravel.IsEmpty()) return 999.0f;
    return SampleMonzaBilinearM(DistGravel, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

FLinearColor FMonzaGroundMask::DistanceTextureBounds() const
{
    return FLinearColor(
        float(MinX),
        float(MinY),
        float(1.0 / FMath::Max(1.0, MaxX - MinX)),
        float(1.0 / FMath::Max(1.0, MaxY - MinY)));
}

void FMonzaGroundMask::BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const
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
            const float BorderN  = FMath::Clamp(SampleMonzaBilinearM(DistBorder,  NX, NY, Gx, Gy) / 16.0f, 0.0f, 1.0f);
            const float BarrierN = FMath::Clamp(SampleMonzaBilinearM(DistBarrier, NX, NY, Gx, Gy) / 10.0f, 0.0f, 1.0f);
            const float GravelN  = FMath::Clamp(SampleMonzaBilinearM(DistGravel,  NX, NY, Gx, Gy) / 12.0f, 0.0f, 1.0f);
            const float GrassN   = FMath::Clamp(SampleMonzaBilinearM(DistGrass,   NX, NY, Gx, Gy) / 32.0f, 0.0f, 1.0f);
            RowOut[Tx] = FColor(
                uint8(FMath::RoundToInt(BorderN  * 255.0f)),
                uint8(FMath::RoundToInt(BarrierN * 255.0f)),
                uint8(FMath::RoundToInt(GravelN  * 255.0f)),
                uint8(FMath::RoundToInt(GrassN   * 255.0f)));
        }
    });
}

UTexture2D* FMonzaGroundMask::CreateDistanceTexture(UObject* Outer) const
{
    TArray<FColor> Pixels;
    BuildDistanceTexturePixels(Pixels);
    if (Pixels.IsEmpty()) return nullptr;
    return TourTrackCache::CreateGroundMaskTextureFromPixels(Outer, TEXT("T_MonzaGroundMask"), 2048, Pixels);
}

double MonzaKerbBaseProfileCm(double AcrossCm)
{
    return MonzaKerbBaseHeightCm(AcrossCm);
}

bool LoadMonzaNaniteAssets(ATourTrack& Track, UProceduralMeshComponent* VisualRoot,
                           UProceduralMeshComponent* TerrainRoot, FMonzaNaniteLoadResult& OutResult)
{
    OutResult = FMonzaNaniteLoadResult{};
    const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Monza") / TEXT("VenueNanite.manifest");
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
        const FString AssetPath = FString::Printf(TEXT("/Game/Track/Monza/Nanite/%s.%s"), *AssetName, *AssetName);
        UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, *AssetPath);
        if (!Mesh)
        {
            UE_LOG(LogTemp, Warning, TEXT("LoadMonzaNaniteAssets: Missing cooked Nanite asset %s"), *AssetPath);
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
           TEXT("TOUR Monza Nanite loaded=%d (guardrail=%d tyre=%d struct=%d farTerrain=%d nearTerrain=%d[%d tris])"),
           LoadedCount, OutResult.GuardrailTileCount, OutResult.TyreWallTileCount,
           OutResult.StructureTileCount, OutResult.TerrainTileCount,
           OutResult.NearTerrainTileCount, OutResult.NearTerrainTriCount);
    return LoadedCount > 0;
}
} // namespace TourCircuit
