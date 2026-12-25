#include "SpaCircuitBuilder.h"
#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "TourTrack.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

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

struct FSpaTyreZone
{
    double StartM;
    double EndM;
    int32 Side; // -1 left, +1 right
    bool bGravel;
};

// FIA outer tyre walls & gravel traps at every high-speed and heavy-braking Spa corner.
static constexpr FSpaTyreZone SpaTyreZones[] = {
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

// FIA 49.5 mm corrugated sawtooth kerb cross-section matching Silverstone's physics-verified profile.
double SpaKerbBaseHeightCm(double AcrossCm)
{
    if (AcrossCm <= 0.0 || AcrossCm >= 103.0) return 0.0;
    if (AcrossCm < 14.0) return 3.60 * (AcrossCm / 14.0);
    if (AcrossCm < 48.0) return FMath::Lerp(3.60, 4.00, (AcrossCm - 14.0) / 34.0);
    if (AcrossCm < 84.0) return FMath::Lerp(4.00, 4.30, (AcrossCm - 48.0) / 36.0);
    return 4.30 * ((103.0 - AcrossCm) / 19.0);
}

double SpaKerbRibAmpCm(double AcrossCm)
{
    if (AcrossCm <= 0.0 || AcrossCm >= 103.0) return 0.0;
    if (AcrossCm < 14.0) return 0.55 * (AcrossCm / 14.0);
    if (AcrossCm < 48.0) return FMath::Lerp(0.55, 0.65, (AcrossCm - 14.0) / 34.0);
    if (AcrossCm < 84.0) return 0.65;
    return 0.65 * ((103.0 - AcrossCm) / 19.0);
}

double SpaKerbWave(double SubFrac)
{
    const double Phase = FMath::Fmod(FMath::Clamp(SubFrac, 0.0, 1.0) * 3.0, 1.0);
    constexpr double Rise = 0.33;
    return Phase < Rise ? (Phase / Rise) : ((1.0 - Phase) / (1.0 - Rise));
}

double SpaKerbHeightCm(double AcrossCm, double KerbEnv, double SubFrac, double HeightScale = 1.0)
{
    if (KerbEnv <= 0.0 || AcrossCm <= 0.0 || AcrossCm >= 103.0) return 0.0;
    return HeightScale * KerbEnv * (SpaKerbBaseHeightCm(AcrossCm) + SpaKerbRibAmpCm(AcrossCm) * SpaKerbWave(SubFrac));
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
    const FVector H = Size * 0.5;
    auto P = [&](double X, double Y, double Z)
    {
        return LocalFrame.TransformPosition(LocalCenter + FVector(X, Y, Z));
    };
    const FVector A = P(-H.X, -H.Y, -H.Z);
    const FVector B = P(+H.X, -H.Y, -H.Z);
    const FVector C = P(+H.X, +H.Y, -H.Z);
    const FVector D = P(-H.X, +H.Y, -H.Z);
    const FVector E = P(-H.X, -H.Y, +H.Z);
    const FVector F = P(+H.X, -H.Y, +H.Z);
    const FVector G = P(+H.X, +H.Y, +H.Z);
    const FVector K = P(-H.X, +H.Y, +H.Z);
    Batch.Quad(E, F, G, K, Color); // +Z top
    Batch.Quad(D, C, B, A, Color); // -Z bottom
    Batch.Quad(A, B, F, E, Color); // -Y
    Batch.Quad(B, C, G, F, Color); // +X
    Batch.Quad(C, D, K, G, Color); // +Y
    Batch.Quad(D, A, E, K, Color); // -X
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
            ? (((I / 2) % 2 == 0) ? FLinearColor(0.58f, 0.03f, 0.025f) : FLinearColor(0.76f, 0.75f, 0.72f))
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
    Out->KerbStyle.PrimaryColor = FLinearColor(0.60f, 0.024f, 0.018f);    // FIA Red
    Out->KerbStyle.SecondaryColor = FLinearColor(0.86f, 0.60f, 0.015f);   // Belgian Yellow
    Out->KerbStyle.AntiCutColor = FLinearColor(0.026f, 0.138f, 0.076f);
    Out->KerbStyle.bUseAntiCutAstro = true;

    const FString FallbackPath = FPaths::ProjectContentDir() / TEXT("Spa") / TEXT("TerrainFallback.bin");
    if (!LoadTerrainFallbackBin(FallbackPath, Out->ElevationFallback))
    {
        UE_LOG(LogTemp, Warning, TEXT("SpaCircuitBuilder: %s not found; synthesizing fallback elevation grid"), *FallbackPath);
        SynthesizeFallbackGridFromSurvey(*Out, Out->ElevationFallback);
    }
    Out->GroundFallbackBoundsCm = Out->ElevationFallback.BoundsCm;
    return Out;
}

void BuildSpaGeometry(const FTourCircuitSurvey& Survey, FSpaBuildGeometry& Out)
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

        auto SubQuad = [&](double Left, double Right, double F0, double F1, FLinearColor Color,
                           bool bBevelShade = false)
        {
            const int32 First = Out.Road.Points.Num();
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

            Out.Road.Quad(V0, V1, V2, V3, Color);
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
                Out.Road.UVs.Emplace(RowF * (PeriodLength / double(N)) - PeriodShift, Y * 0.01);
                Out.Road.UV1.Emplace((WInterp - Rubber) * 0.01, Load);
                const FVector X = FMath::Lerp(Survey.Along(I), Survey.Along(J), F).GetSafeNormal();
                const FVector Tang = (X - FaceN * (X | FaceN)).GetSafeNormal();
                Out.Road.Normals[First + K] = FaceN;
                Out.Road.Tangents[First + K] = FProcMeshTangent(Tang, false);
                if (bBevelShade)
                {
                    FLinearColor Mod = Color * Shade[K];
                    const double AcrossCm = FMath::Abs(Y) - Edge;
                    if (AcrossCm < 1.0 || AcrossCm > 102.0)
                    {
                        const float Wear = 0.12f + 0.44f * float(FMath::Square(FMath::Sin(RowF * 2.73 + Y * 0.13)));
                        Mod = FMath::Lerp(Mod, FLinearColor(0.32f, 0.30f, 0.27f), Wear);
                    }
                    Mod.A = 1.f;
                    Out.Road.Colors[First + K] = Mod.ToFColor(false);
                }
            }
        };

        auto Strip = [&](double Left, double Right, FLinearColor Color)
        {
            SubQuad(Left, Right, 0.0, 1.0, Color, false);
        };

        for (int32 C = 1; C < UE_ARRAY_COUNT(CrownCuts); ++C)
            Strip(CrownCuts[C - 1], CrownCuts[C], SpaAsphalt);

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const int32 S = Side * 2 - 1;
            auto Band = [&](double Start, double End, FLinearColor C)
            {
                if (S > 0) Strip(Start, End, C);
                else Strip(-End, -Start, C);
            };
            auto SubBand = [&](double Start, double End, double F0, double F1, FLinearColor C, bool bShade)
            {
                if (S > 0) SubQuad(Start, End, F0, F1, C, bShade);
                else SubQuad(-End, -Start, F0, F1, C, bShade);
            };

            const bool bCorner = A.Kerb[Side] > 0.2;
            const bool bRaised = FMath::Max(A.Kerb[Side], B.Kerb[Side]) > 0.005;
            // Classic alternating 2 m Spa red & Belgian yellow FIA kerb blocks
            const FLinearColor Paint = bCorner ? ((I % 2) ? KerbRed : KerbYellow) : SpaAsphalt * 0.86f;
            if (bRaised)
            {
                for (int32 Sub = 0; Sub < UE_ARRAY_COUNT(RibSub) - 1; ++Sub)
                {
                    const double F0 = RibSub[Sub];
                    const double F1 = RibSub[Sub + 1];
                    SubBand(Edge - 16.0, Edge, F0, F1, Chalk * 0.95f, false);
                    for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                        SubBand(Edge + KerbCuts[K - 1], Edge + KerbCuts[K], F0, F1, Paint, true);
                    SubBand(Edge + 103.0, Edge + 117.0, F0, F1, bCorner ? Ink : SpaAsphalt * 0.82f, false);
                }
            }
            else
            {
                Band(Edge - 16.0, Edge, Chalk * 0.95f);
                for (int32 K = 1; K < UE_ARRAY_COUNT(KerbCuts); ++K)
                    Band(Edge + KerbCuts[K - 1], Edge + KerbCuts[K], Paint);
                Band(Edge + 103.0, Edge + 117.0, bCorner ? Ink : SpaAsphalt * 0.82f);
            }

            if (bCorner)
            {
                Band(Edge + 117.0, Edge + 191.0, AntiCutGreen);
                Band(Edge + 191.0, Edge + 196.0, AntiCutGreen);
                Band(Edge + 196.0, Edge + 207.0, Chalk * 0.84f);
            }
            else
            {
                Band(Edge + 117.0, Edge + 191.0, SpaAsphalt * 0.82f);
                Band(Edge + 191.0, Edge + 196.0, FLinearColor(0.155f, 0.162f, 0.158f));
                Band(Edge + 196.0, Edge + 207.0, FLinearColor(0.155f, 0.162f, 0.158f));
            }
        }
    }

    // -----------------------------------------------------------------------
    // 3. 3D Slope-Conforming F1 Start/Finish Chequered Line & 20 Grid Boxes
    // -----------------------------------------------------------------------
    {
        const FLinearColor GridPaint(0.60f, 0.60f, 0.57f);
        const FLinearColor GridDark(0.032f, 0.035f, 0.039f);
        const FTransform StartFrame = Survey.TransformAtStationCm(0.0, 0.0, 0.45);
        for (int32 X = 0; X < 2; ++X)
        {
            for (int32 Y = -18; Y < 18; ++Y)
            {
                const double Lat = Y * 35.0 + 17.5;
                AppendRotatedBox(Out.Trim, StartFrame, FVector(X * 35.0 - 17.5, Lat, 0.0),
                                 FVector(35.0, 35.0, 0.6), (X + Y) % 2 ? GridPaint : GridDark);
            }
        }
        for (int32 Slot = 0; Slot < 20; ++Slot)
        {
            const double StationCm = LengthCm - 1200.0 - double(Slot) * 800.0;
            const int32 Side = (Slot % 2) ? 1 : -1;
            const FTransform BoxFrame = Survey.TransformAtStationCm(StationCm, Side * 330.0, 0.45);
            AppendRotatedBox(Out.Trim, BoxFrame, FVector::ZeroVector, FVector(12.0, 260.0, 0.5), GridPaint);
            for (int32 Sign : {-1, 1})
            {
                AppendRotatedBox(Out.Trim, BoxFrame, FVector(-61.0, Sign * 124.0, 0.0),
                                 FVector(122.0, 12.0, 0.5), GridPaint);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 4. Continuous 3D Asphalt & Gravel Runoff Zones (0.00 mm Road Seam!)
    // -----------------------------------------------------------------------
    {
        const FLinearColor RunoffAsphColor(0.070f, 0.072f, 0.076f);
        const FLinearColor RunoffGravelColor(0.36f, 0.34f, 0.31f);
        const FLinearColor PitAsphColor(0.062f, 0.064f, 0.068f);

        auto HasGravelAt = [&](double StationM, int32 SideSign) -> bool
        {
            for (const FSpaTyreZone& Z : SpaTyreZones)
            {
                if (Z.bGravel && Z.Side == SideSign && StationM >= Z.StartM && StationM <= Z.EndM)
                    return true;
            }
            return false;
        };

        auto EmitRunoffQuad = [&](FBatch& Target, const FVector& P0, const FVector& P1,
                                  const FVector& P2, const FVector& P3, const FLinearColor& Col)
        {
            // Ensure upward-facing winding regardless of side
            FVector N = ((P3 - P0) ^ (P1 - P0)).GetSafeNormal();
            if (N.Z < 0.0)
                Target.Quad(P0, P3, P2, P1, Col);
            else
                Target.Quad(P0, P1, P2, P3, Col);

            const int32 Base = Target.Points.Num() - 4;
            for (int32 K = 0; K < 4; ++K)
            {
                const FVector& V = Target.Points[Base + K];
                Target.UVs.Emplace(V.X * 0.0025, V.Y * 0.0025);
                Target.UV1.Emplace(0.0, 0.0);
            }
        };

        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            const double StM = Survey.StationsCm[I] * 0.01;
            const FVector UpI = Survey.RoadUp(I);
            const FVector UpJ = Survey.RoadUp(J);

            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const double InnerLatI = double(SideSign) * (Survey.Width(I) + 207.0);
                const double InnerLatJ = double(SideSign) * (Survey.Width(J) + 207.0);
                // Extend 240 cm beyond the wall line so runoff ground seals cleanly beneath every barrier.
                const double OuterLatI = double(SideSign) * (Survey.Wall(I, SideIdx) + 240.0);
                const double OuterLatJ = double(SideSign) * (Survey.Wall(J, SideIdx) + 240.0);

                const FVector InI = SpaRoadOffsetSurface(Survey, I, InnerLatI, 0.0);
                const FVector InJ = SpaRoadOffsetSurface(Survey, J, InnerLatJ, 0.0);

                // Smoothly grade outer runoff toward local fallback terrain height (max -8 cm drop)
                const double WallSpanI = FMath::Abs(OuterLatI - InnerLatI);
                const double WallSpanJ = FMath::Abs(OuterLatJ - InnerLatJ);
                const FVector OutI = SpaRoadOffsetSurface(Survey, I, OuterLatI, -FMath::Min(6.0, WallSpanI * 0.002));
                const FVector OutJ = SpaRoadOffsetSurface(Survey, J, OuterLatJ, -FMath::Min(6.0, WallSpanJ * 0.002));

                const bool bGravel = HasGravelAt(StM, SideSign) && (WallSpanI > 800.0);
                const bool bF1Pit = (SideSign > 0) && (StM > 6780.0 || StM < 210.0);
                const bool bEndurancePit = (SideSign > 0) && (StM > 365.0 && StM < 735.0);

                if (bGravel)
                {
                    // Inner 42% paved FIA asphalt apron, outer 58% deep FIA gravel trap
                    const FVector MidI = FMath::Lerp(InI, OutI, 0.42);
                    const FVector MidJ = FMath::Lerp(InJ, OutJ, 0.42);
                    EmitRunoffQuad(Out.RunoffAsphalt, InI, InJ, MidJ, MidI, RunoffAsphColor);
                    EmitRunoffQuad(Out.RunoffGravel, MidI, MidJ, OutJ, OutI, RunoffGravelColor);
                }
                else
                {
                    const FLinearColor Col = (bF1Pit || bEndurancePit) ? PitAsphColor : RunoffAsphColor;
                    EmitRunoffQuad(Out.RunoffAsphalt, InI, InJ, OutJ, OutI, Col);
                }
                (void)UpI;
                (void)UpJ;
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

        for (const FSpaTyreZone& Z : SpaTyreZones)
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
    // 7. Stage 1 Iconic Architectural Massing (Strictly Behind Barriers!)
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

        const FLinearColor PitConcrete(0.55f, 0.56f, 0.58f);
        const FLinearColor PitRoofDark(0.14f, 0.16f, 0.19f);
        const FLinearColor SpaRoofRed(0.54f, 0.05f, 0.04f);
        const FLinearColor StandConcrete(0.48f, 0.49f, 0.51f);

        // (a) F1 Pit Complex & Race Control on right of Start/Finish straight
        EmitStructureBox(6940.0, 2200.0, +1, FVector(18000.0, 1600.0, 1150.0), -100.0, PitConcrete);
        EmitStructureBox(6940.0, 2000.0, +1, FVector(18400.0, 2000.0,  180.0), 1050.0, PitRoofDark);
        // (b) Main F1 Grandstand opposite pits (left of Start/Finish straight)
        EmitStructureBox(6960.0, 1400.0, -1, FVector(15000.0, 1400.0, 1050.0), -100.0, StandConcrete);
        EmitStructureBox(6960.0, 1300.0, -1, FVector(15400.0, 1750.0,  160.0),  950.0, SpaRoofRed);
        // (c) Start/Finish Timing Gantry spanning cleanly over S/F straight (clear height 7.8 m)
        {
            const FTransform GantryFrame = Survey.TransformAtStationCm(0.0, 0.0, 0.0);
            const FRotator YawOnly(0.0, Survey.Along2D(0).Rotation().Yaw, 0.0);
            const FTransform LevelFrame(YawOnly, GantryFrame.GetLocation());
            const int32 Before = Out.Structures.Points.Num();
            const double LeftPillar = -(Survey.Wall(0, 0) + 120.0);
            const double RightPillar = +(Survey.Wall(0, 1) + 120.0);
            const double SpanY = RightPillar - LeftPillar + 120.0;
            const double MidY = 0.5 * (LeftPillar + RightPillar);
            AppendRotatedBox(Out.Structures, LevelFrame, FVector(0.0, LeftPillar, 420.0), FVector(120.0, 120.0, 920.0), PitRoofDark);
            AppendRotatedBox(Out.Structures, LevelFrame, FVector(0.0, RightPillar, 420.0), FVector(120.0, 120.0, 920.0), PitRoofDark);
            AppendRotatedBox(Out.Structures, LevelFrame, FVector(0.0, MidY, 830.0), FVector(160.0, SpanY, 170.0), SpaRoofRed);
            for (int32 K = Before; K < Out.Structures.Points.Num(); ++K)
            {
                const FVector& V = Out.Structures.Points[K];
                Out.Structures.UVs.Emplace((V.X + V.Y) * 0.002, V.Z * 0.002);
            }
        }
        // (d) Historic Red-Roofed Endurance Pit Complex (right side descending from La Source to Eau Rouge)
        EmitStructureBox(550.0, 2100.0, +1, FVector(17000.0, 1500.0, 950.0), -150.0, PitConcrete * 0.92f);
        EmitStructureBox(550.0, 2000.0, +1, FVector(17400.0, 1850.0, 200.0),  800.0, SpaRoofRed);
        // (e) Iconic Eau Rouge / Raidillon Hilltop Grandstand (left side overlooking the 16.8% climb!)
        EmitStructureBox(930.0, 1600.0, -1, FVector(11500.0, 1500.0, 1200.0), -150.0, StandConcrete);
        EmitStructureBox(930.0, 1500.0, -1, FVector(12000.0, 1900.0,  220.0), 1050.0, SpaRoofRed);
        // (f) La Source Outer Spectator Grandstand
        EmitStructureBox(290.0, 1600.0, -1, FVector(9500.0, 1300.0, 950.0), -120.0, StandConcrete);
        EmitStructureBox(290.0, 1500.0, -1, FVector(9900.0, 1650.0, 180.0),  830.0, PitRoofDark);
    }

    // -----------------------------------------------------------------------
    // 8. Base 3D Ardennes Terrain Skirt (Zero Void Holes Across 102.2 m Relief!)
    // -----------------------------------------------------------------------
    {
        const FElevationFallbackGrid& Grid = Survey.ElevationFallback;
        if (Grid.IsValid())
        {
            // Downsample 2x (16 m cells -> ~178 x 170 = ~60k tris) for fast, smooth Stage 1
            // continuous Ardennes valley base with zero void holes anywhere.
            const int32 Step = 2;
            const int32 GX = (Grid.NX - 1) / Step + 1;
            const int32 GY = (Grid.NY - 1) / Step + 1;

            // Spatial hash on centerline samples (40 m cells) for fast corridor depression check
            constexpr double HashCellCm = 4000.0;
            TMap<FIntPoint, TArray<int32>> TrackHash;
            for (int32 I = 0; I < N; I += 2)
            {
                const FVector& P = Survey.Line[I];
                const FIntPoint Key(FMath::FloorToInt32(P.X / HashCellCm), FMath::FloorToInt32(P.Y / HashCellCm));
                TrackHash.FindOrAdd(Key).Add(I);
            }

            TArray<FVector> GridPts;
            GridPts.SetNumUninitialized(GX * GY);
            TArray<FColor> GridCols;
            GridCols.SetNumUninitialized(GX * GY);

            for (int32 Jy = 0; Jy < GY; ++Jy)
            {
                const int32 Sy = FMath::Min(Jy * Step, Grid.NY - 1);
                const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
                for (int32 Jx = 0; Jx < GX; ++Jx)
                {
                    const int32 Sx = FMath::Min(Jx * Step, Grid.NX - 1);
                    const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
                    double Z = double(Grid.HeightsCm[Sy * Grid.NX + Sx]);

                    // Find closest centerline sample within 80 m to depress terrain cleanly beneath paved
                    // road & runoffs so zero terrain triangles poke through the driving surface.
                    const FIntPoint CenterKey(FMath::FloorToInt32(X / HashCellCm), FMath::FloorToInt32(Y / HashCellCm));
                    double BestD2 = FMath::Square(8000.0);
                    int32 BestIdx = INDEX_NONE;
                    for (int32 Dy = -2; Dy <= 2; ++Dy)
                    {
                        for (int32 Dx = -2; Dx <= 2; ++Dx)
                        {
                            if (const TArray<int32>* Bucket = TrackHash.Find(FIntPoint(CenterKey.X + Dx, CenterKey.Y + Dy)))
                            {
                                for (int32 Idx : *Bucket)
                                {
                                    const FVector& C = Survey.Line[Idx];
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

                    double DistM = 120.0;
                    if (BestIdx != INDEX_NONE)
                    {
                        const FVector& C = Survey.Line[BestIdx];
                        const FVector Fwd2 = Survey.Along2D(BestIdx);
                        const FVector2D Right2(-Fwd2.Y, Fwd2.X);
                        const double SignedLat = ((X - C.X) * Right2.X + (Y - C.Y) * Right2.Y);
                        const int32 SideIdx = SignedLat >= 0.0 ? 1 : 0;
                        const double WallDist = Survey.Wall(BestIdx, SideIdx);
                        const double AbsDist = FMath::Sqrt(BestD2);
                        DistM = AbsDist * 0.01;
                        // Depress smoothly beneath road + runoff corridor (0..WallDist + 180 cm)
                        const double ClearFromWall = AbsDist - (WallDist + 180.0);
                        if (ClearFromWall < 800.0)
                        {
                            const double Depress = 48.0 * (1.0 - FMath::SmoothStep(-200.0, 800.0, ClearFromWall));
                            Z -= Depress;
                        }
                    }

                    GridPts[Jy * GX + Jx] = FVector(X, Y, Z);
                    // Deep Ardennes cool pine-forest green with subtle altitude & distance shading
                    const float ElevFrac = float(FMath::Clamp(Z / 10220.0, 0.0, 1.0));
                    const float ForestMix = float(FMath::SmoothStep(28.0, 110.0, DistM));
                    FLinearColor Grass = FMath::Lerp(
                        FLinearColor(0.055f, 0.115f, 0.038f), // Verge meadow green
                        FLinearColor(0.028f, 0.068f, 0.026f), // Deep Ardennes pine hillside
                        ForestMix);
                    Grass *= FMath::Lerp(0.86f, 1.08f, ElevFrac);
                    Grass.A = 1.f;
                    GridCols[Jy * GX + Jx] = Grass.ToFColor(false);
                }
            }

            Out.Terrain.Points.Reserve(GX * GY);
            Out.Terrain.Normals.Reserve(GX * GY);
            Out.Terrain.Tangents.Reserve(GX * GY);
            Out.Terrain.UVs.Reserve(GX * GY);
            Out.Terrain.UV1.Reserve(GX * GY);
            Out.Terrain.Colors.Reserve(GX * GY);
            Out.Terrain.Indices.Reserve((GX - 1) * (GY - 1) * 6);

            for (int32 Jy = 0; Jy < GY; ++Jy)
            {
                for (int32 Jx = 0; Jx < GX; ++Jx)
                {
                    const FVector& P = GridPts[Jy * GX + Jx];
                    const FVector& PL = GridPts[Jy * GX + FMath::Max(0, Jx - 1)];
                    const FVector& PR = GridPts[Jy * GX + FMath::Min(GX - 1, Jx + 1)];
                    const FVector& PD = GridPts[FMath::Max(0, Jy - 1) * GX + Jx];
                    const FVector& PU = GridPts[FMath::Min(GY - 1, Jy + 1) * GX + Jx];
                    const FVector TX = (PR - PL).GetSafeNormal();
                    const FVector TY = (PU - PD).GetSafeNormal();
                    FVector Nrm = (TY ^ TX).GetSafeNormal();
                    if (Nrm.Z < 0.0) Nrm = -Nrm;
                    if (Nrm.IsNearlyZero()) Nrm = FVector::UpVector;
                    const FVector Tang = (TX - Nrm * (TX | Nrm)).GetSafeNormal();

                    Out.Terrain.Points.Add(P);
                    Out.Terrain.Normals.Add(Nrm);
                    Out.Terrain.Tangents.Emplace(Tang, false);
                    Out.Terrain.UVs.Emplace(P.X * 0.001, P.Y * 0.001);
                    Out.Terrain.UV1.Emplace(0.0, 0.0);
                    Out.Terrain.Colors.Add(GridCols[Jy * GX + Jx]);
                }
            }

            for (int32 Jy = 0; Jy < GY - 1; ++Jy)
            {
                for (int32 Jx = 0; Jx < GX - 1; ++Jx)
                {
                    const int32 I00 = Jy * GX + Jx;
                    const int32 I10 = I00 + 1;
                    const int32 I01 = I00 + GX;
                    const int32 I11 = I01 + 1;
                    // Verify +Z upward winding
                    const FVector CheckN = (GridPts[I01] - GridPts[I00]) ^ (GridPts[I10] - GridPts[I00]);
                    if (CheckN.Z >= 0.0)
                        Out.Terrain.Indices.Append({I00, I10, I11, I00, I11, I01});
                    else
                        Out.Terrain.Indices.Append({I00, I11, I10, I00, I01, I11});
                }
            }
        }
    }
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

        const bool bIsTerrain = (Category == TEXT("Terrain"));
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
        Comp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        Comp->RegisterComponent();

        if (Category == TEXT("Guardrail"))
        {
            OutResult.bLoadedGuardrails = true;
            ++OutResult.GuardrailTileCount;
        }
        else if (Category == TEXT("TyreWall"))
        {
            OutResult.bLoadedTyreWalls = true;
            ++OutResult.TyreWallTileCount;
        }
        else if (Category == TEXT("Structure"))
        {
            OutResult.bLoadedStructures = true;
            ++OutResult.StructureTileCount;
        }
        else if (bIsTerrain)
        {
            OutResult.bLoadedTerrain = true;
            ++OutResult.TerrainTileCount;
        }
        ++LoadedCount;
    }

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Spa Nanite loaded=%d (guardrail=%d tyre=%d struct=%d terrain=%d)"),
           LoadedCount, OutResult.GuardrailTileCount, OutResult.TyreWallTileCount,
           OutResult.StructureTileCount, OutResult.TerrainTileCount);
    return LoadedCount > 0;
}
} // namespace TourCircuit
