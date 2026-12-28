#include "TourTrackWetness.h"
#include "TourTrackCache.h"
#include "Algo/Sort.h"
#include "Async/Async.h"
#include "Engine/Texture2D.h"
#include "Misc/App.h"
#include "RenderingThread.h"
#include "RHI.h"
#include "TextureResource.h"

namespace TourWetness
{
namespace
{
    inline double EnvelopeWrapCm(double StationCm, double LengthCm, double StartCm, double EndCm, double BlendCm)
    {
        double Best = 0.0;
        for (const double Shift : { -LengthCm, 0.0, LengthCm })
        {
            const double S = StationCm + Shift;
            const double E = FMath::SmoothStep(StartCm - BlendCm, StartCm, S)
                * (1.0 - FMath::SmoothStep(EndCm, EndCm + BlendCm, S));
            Best = FMath::Max(Best, E);
        }
        return Best;
    }

    inline float SmoothZoneWeightM(double StationM, double LengthM, double StartM, double EndM, double FeatherM)
    {
        if (EndM <= StartM || LengthM <= 1.0)
        {
            return 0.0f;
        }
        double Best = 0.0;
        for (const double Shift : { -LengthM, 0.0, LengthM })
        {
            const double S = StationM + Shift;
            const double E = FMath::SmoothStep(StartM - FeatherM, StartM, S)
                * (1.0 - FMath::SmoothStep(EndM, EndM + FeatherM, S));
            Best = FMath::Max(Best, E);
        }
        return static_cast<float>(Best);
    }

    inline float SmoothIntervalWeight(float Val, float MinV, float MaxV, float Feather)
    {
        if (MaxV <= MinV)
        {
            return 0.0f;
        }
        if (MinV <= 0.001f && MaxV >= 0.999f)
        {
            return 1.0f;
        }
        const float Left = (MinV <= 0.001f) ? 1.0f : FMath::SmoothStep(MinV - Feather, MinV + Feather, Val);
        const float Right = (MaxV >= 0.999f) ? 1.0f : (1.0f - FMath::SmoothStep(MaxV - Feather, MaxV + Feather, Val));
        return FMath::Clamp(Left * Right, 0.0f, 1.0f);
    }

    // Deterministic smooth organic modulation in [0.88, 1.12] so FIA puddles avoid hard box edges.
    inline float OrganicPuddleMod(double StationM, double LatNorm)
    {
        const double A = FMath::Sin(StationM * 0.073 + LatNorm * 6.2831853);
        const double B = FMath::Cos(StationM * 0.161 - LatNorm * 9.4247780 + 1.17);
        return 1.0f + 0.08f * static_cast<float>(A) + 0.04f * static_cast<float>(B);
    }

    // Compute transverse road slope dZ/dy (dimensionless; + means right is higher, - means right is lower)
    // combining FIA corner banking (-tan(CamberRad)) and straight parabolic crown derivative.
    inline double ComputeTransverseSlopeDzDy(double SignedLatM, double HalfWM, double CamberRad)
    {
        const double EffHalfW = FMath::Max(1.0, HalfWM);
        const double BankSlope = -FMath::Tan(CamberRad);
        const double AcrossNorm = SignedLatM / EffHalfW;
        double CrownSlope = 0.0;
        if (FMath::Abs(AcrossNorm) < 1.0)
        {
            const double StraightBlend = 1.0 - FMath::Clamp(FMath::Abs(CamberRad) / 0.0030, 0.0, 1.0);
            // RoadCrownM(y) = 0.012 * StraightBlend * (1 - (y/W)^2) -> d/dy = -0.024 * StraightBlend * y / W^2
            CrownSlope = -0.024 * StraightBlend * SignedLatM / (EffHalfW * EffHalfW);
        }
        return BankSlope + CrownSlope;
    }

    inline void ComputeRoadFrameLocal(const FVector& Fwd3D, double CamberRad, FVector& OutRight, FVector& OutUp)
    {
        const FVector Fwd = Fwd3D.GetSafeNormal();
        const FVector FlatRight = (FVector::UpVector ^ Fwd).GetSafeNormal();
        const FVector FlatUp = (Fwd ^ FlatRight).GetSafeNormal();
        if (FMath::Abs(CamberRad) < 1.e-7)
        {
            OutRight = FlatRight;
            OutUp = FlatUp;
            return;
        }
        const double C = FMath::Cos(CamberRad);
        const double S = FMath::Sin(CamberRad);
        OutRight = (FlatRight * C - FlatUp * S).GetSafeNormal();
        OutUp = (FlatUp * C + FlatRight * S).GetSafeNormal();
    }

    inline double ComputeStaticRubberCenterCm(
        const TourCircuit::FTourCircuitSurvey& Survey,
        double StationCm,
        double HalfWCm,
        double& OutLoad)
    {
        const double LengthCm = Survey.LengthCm;
        double Rubber = 0.0;
        double Load = 0.0;
        for (const TourCircuit::FBendSpec& B : Survey.Bends)
        {
            const int32 Inner = B.SignedAngleRad > 0.0 ? 1 : 0;
            const double Apex = 0.5 * (B.EntryCm + B.ExitCm);
            const double Radius = (B.ExitCm - B.EntryCm) / FMath::Max(1.e-4, FMath::Abs(B.SignedAngleRad));
            const double Severity = 1.0 - FMath::SmoothStep(4300.0, 11000.0, Radius);
            const double Lockup = EnvelopeWrapCm(StationCm, LengthCm, B.EntryCm - 4500.0, B.EntryCm + 350.0, 3550.0);
            Load = FMath::Max(Load,
                EnvelopeWrapCm(StationCm, LengthCm, B.EntryCm - 4800.0, B.ExitCm, 3500.0) + Severity * Lockup);
            Rubber += double(Inner * 2 - 1) * (
                460.0 * EnvelopeWrapCm(StationCm, LengthCm, Apex - 950.0, Apex + 950.0, 3800.0)
                - 200.0 * EnvelopeWrapCm(StationCm, LengthCm, B.EntryCm - 3400.0, B.EntryCm - 800.0, 3100.0)
                - 160.0 * EnvelopeWrapCm(StationCm, LengthCm, B.ExitCm + 200.0, B.ExitCm + 1500.0, 2700.0));
        }
        OutLoad = Load;
        return FMath::Clamp(Rubber, -HalfWCm + 185.0, HalfWCm - 185.0);
    }
}

void BakeStaticDrainageField(
    const TourCircuit::FTourCircuitSurvey& Survey,
    FTrackDrainageStaticField& OutField)
{
    OutField = {};
    const double TrackLengthM = Survey.LengthCm * 0.01;
    if (TrackLengthM <= 1.0 || Survey.NumSamples() < 3)
    {
        return;
    }

    OutField.TrackLengthM = TrackLengthM;
    OutField.PackedRGBA8.SetNumZeroed(GridTexelCount);

    // Step 1: Sample longitudinal geometric profiles at all 2048 station bins.
    TArray<double> StationMTab;
    TArray<double> HalfWMTab;
    TArray<double> CamberTab;
    TArray<double> GradeTab;
    TArray<double> VCurvTab;
    TArray<double> RubberCenterCmTab;
    TArray<double> LoadTab;
    TArray<FVector> CenterCmTab;
    TArray<FVector> Right3DTab;
    TArray<FVector> Up3DTab;

    StationMTab.SetNumUninitialized(NumStations);
    HalfWMTab.SetNumUninitialized(NumStations);
    CamberTab.SetNumUninitialized(NumStations);
    GradeTab.SetNumUninitialized(NumStations);
    VCurvTab.SetNumUninitialized(NumStations);
    RubberCenterCmTab.SetNumUninitialized(NumStations);
    LoadTab.SetNumUninitialized(NumStations);
    CenterCmTab.SetNumUninitialized(NumStations);
    Right3DTab.SetNumUninitialized(NumStations);
    Up3DTab.SetNumUninitialized(NumStations);

    const double BinLenM = TrackLengthM / double(NumStations);
    const bool bHasOverhead = Survey.Crossover.bActive || !Survey.OverheadStructures.IsEmpty();

    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StM = (double(S) + 0.5) * BinLenM;
        const double StCm = StM * 100.0;
        StationMTab[S] = StM;

        const double HalfWCm = Survey.HalfWidthAtStationCm(StCm);
        const double Camber = Survey.CamberAtStationCm(StCm);
        const double Grade = Survey.GradeAtStationCm(StCm);
        const int32 Row = Survey.SampleIndex(StCm);

        HalfWMTab[S] = HalfWCm * 0.01;
        CamberTab[S] = Camber;
        GradeTab[S] = Grade;
        VCurvTab[S] = Survey.VerticalCurvAt(Row);
        RubberCenterCmTab[S] = ComputeStaticRubberCenterCm(Survey, StCm, HalfWCm, LoadTab[S]);

        if (bHasOverhead)
        {
            const FTransform Tr = Survey.TransformAtStationCm(StCm, 0.0, 0.0);
            CenterCmTab[S] = Tr.GetLocation();
            const FVector Fwd3D = Tr.GetUnitAxis(EAxis::X);
            ComputeRoadFrameLocal(Fwd3D, Camber, Right3DTab[S], Up3DTab[S]);
        }
        else
        {
            CenterCmTab[S] = FVector::ZeroVector;
            Right3DTab[S] = FVector::RightVector;
            Up3DTab[S] = FVector::UpVector;
        }
    }

    // Step 2: Uphill longitudinal sheet-flow integration & camber-inversion detection.
    TArray<float> SheetFlowAcc;
    TArray<float> SheetFlowNext;
    SheetFlowAcc.Init(1.0f, NumStations);
    SheetFlowNext.SetNumUninitialized(NumStations);

    constexpr int32 FlowRelaxPasses = 16;
    for (int32 Pass = 0; Pass < FlowRelaxPasses; ++Pass)
    {
        for (int32 S = 0; S < NumStations; ++S)
        {
            const int32 Prev = (S - 1) & StationMask;
            const int32 Next = (S + 1) & StationMask;
            // Water flows forward when Grade[Prev] < 0 (downhill forward into S),
            // and backward when Grade[Next] > 0 (downhill backward into S).
            const float InFromPrev = (GradeTab[Prev] < -0.004)
                ? SheetFlowAcc[Prev] * FMath::Clamp(float(-GradeTab[Prev] * 12.0), 0.0f, 0.65f) : 0.0f;
            const float InFromNext = (GradeTab[Next] > 0.004)
                ? SheetFlowAcc[Next] * FMath::Clamp(float(GradeTab[Next] * 12.0), 0.0f, 0.65f) : 0.0f;
            const float OutRate = FMath::Clamp(float(FMath::Abs(GradeTab[S]) * 10.0), 0.0f, 0.55f);
            SheetFlowNext[S] = FMath::Clamp(1.0f + (1.0f - OutRate) * (InFromPrev + InFromNext) * 0.55f, 0.5f, 4.0f);
        }
        Swap(SheetFlowAcc, SheetFlowNext);
    }

    const int32 InversionSpanBins = FMath::Clamp(FMath::RoundToInt(24.0 / FMath::Max(0.5, BinLenM)), 2, 16);
    TArray<float> CamberInvBoost;
    CamberInvBoost.SetNumZeroed(NumStations);
    for (int32 S = 0; S < NumStations; ++S)
    {
        const double CPrev = CamberTab[(S - InversionSpanBins) & StationMask];
        const double CNext = CamberTab[(S + InversionSpanBins) & StationMask];
        const double CCur = CamberTab[S];
        if ((CPrev * CNext) < 0.0 && FMath::Abs(CNext - CPrev) > 0.004)
        {
            const float NearZero = 1.0f - FMath::Clamp(float(FMath::Abs(CCur) / 0.008), 0.0f, 1.0f);
            CamberInvBoost[S] = NearZero * FMath::Clamp(float(FMath::Abs(CNext - CPrev) * 35.0), 0.0f, 1.0f);
        }
    }

    // Step 3: Populate 2048x64 static cells.
    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StM = StationMTab[S];
        const double HalfWM = HalfWMTab[S];
        const double CorridorHalfM = FMath::Max(1.0, HalfWM) + LateralMarginM;
        const double Camber = CamberTab[S];
        const double AbsGrade = FMath::Abs(GradeTab[S]);
        const double VCurv = VCurvTab[S];
        const float ValleyMm = FMath::Clamp(static_cast<float>(VCurv * 1600.0), 0.0f, 2.6f);
        const float SheetPoolFactor = FMath::Clamp((SheetFlowAcc[S] - 1.0f) * 0.45f, 0.0f, 1.2f)
            * (1.0f - FMath::Clamp(static_cast<float>(AbsGrade / 0.045), 0.0f, 0.80f));
        const float InvMm = CamberInvBoost[S] * 1.4f;
        const double RubberCenterCm = RubberCenterCmTab[S];
        const double Load = LoadTab[S];

        const int32 RowOffset = S * NumLateral;
        for (int32 L = 0; L < NumLateral; ++L)
        {
            const float LatNorm = static_cast<float>(L) / static_cast<float>(NumLateral - 1);
            const double SignedLatM = (2.0 * double(LatNorm) - 1.0) * CorridorHalfM;
            const double SignedLatCm = SignedLatM * 100.0;
            const double AcrossNorm = SignedLatM / FMath::Max(1.0, HalfWM);

            // Physical transverse slope |dZ/dy| + longitudinal grade drainage baseline.
            const double SlopeY = ComputeTransverseSlopeDzDy(SignedLatM, HalfWM, Camber);
            const float AbsSlopeY = static_cast<float>(FMath::Abs(SlopeY));
            float DrainageRate = FMath::Clamp(
                0.28f + 9.0f * AbsSlopeY + 2.8f * static_cast<float>(AbsGrade),
                0.22f, 0.92f);

            // Baseline standing-water retention depth (mm): crowned straight center sheds water;
            // banked inner gutter & valley/camber-inversion points retain deeper sheet water.
            const float CrownShed = (FMath::Abs(Camber) < 0.003 && FMath::Abs(AcrossNorm) < 0.5) ? 0.30f : 0.55f;
            float BasinMm = CrownShed + ValleyMm + SheetPoolFactor + InvMm;

            // On banked turns (|Camber| > 0.006 rad), water collects on the low inner side
            // (+Camber drops +Right, -Camber drops -Left) and drains off the high outer side.
            if (FMath::Abs(Camber) > 0.006)
            {
                const double LowSideSign = (Camber > 0.0) ? 1.0 : -1.0;
                const double SignedLowNorm = AcrossNorm * LowSideSign;
                if (SignedLowNorm > 0.25 && SignedLowNorm < 1.15)
                {
                    const float GutterEnv = static_cast<float>(
                        FMath::Sin(UE_DOUBLE_PI * FMath::Clamp((SignedLowNorm - 0.25) / 0.90, 0.0, 1.0)));
                    BasinMm += GutterEnv * FMath::Clamp(static_cast<float>(FMath::Abs(Camber) * 38.0), 0.0f, 1.8f);
                }
                else if (SignedLowNorm < -0.15)
                {
                    DrainageRate = FMath::Clamp(DrainageRate * 1.15f, 0.22f, 0.96f);
                }
            }

            // Apply data-driven FIA DrainageZones (zero circuit-ID hardcoding).
            float CanopyEvap = 1.0f;
            for (const FDrainageZoneSpec& Z : Survey.DrainageZones)
            {
                const float Wz = SmoothZoneWeightM(StM, TrackLengthM, Z.StartM, Z.EndM, 12.0);
                if (Wz <= 1.e-4f)
                {
                    continue;
                }
                const float Wl = SmoothIntervalWeight(LatNorm, Z.LatNormMin, Z.LatNormMax, 0.06f);
                const float W = Wz * Wl;
                if (W <= 1.e-4f)
                {
                    continue;
                }

                DrainageRate *= FMath::Lerp(1.0f, FMath::Clamp(Z.DrainageScale, 0.15f, 2.5f), W);
                if (Z.DrainageScale > 1.05f)
                {
                    // Fast steep runoff zone (e.g. Raidillon): actively lowers standing retention.
                    BasinMm = FMath::Lerp(BasinMm, FMath::Min(BasinMm, Z.BasinCapacityMm), W);
                }
                else if (Z.BasinCapacityMm > 0.0f)
                {
                    const float OrganicTarget = Z.BasinCapacityMm * OrganicPuddleMod(StM, LatNorm);
                    BasinMm = FMath::Max(BasinMm, W * OrganicTarget);
                }
                CanopyEvap *= FMath::Lerp(1.0f, FMath::Clamp(Z.CanopyEvapScale, 0.15f, 1.5f), W);
            }

            DrainageRate = FMath::Clamp(DrainageRate, 0.10f, 1.0f);
            BasinMm = FMath::Clamp(BasinMm, 0.0f, MaxWaterDepthMm);
            CanopyEvap = FMath::Clamp(CanopyEvap, 0.15f, 1.0f);

            // Derive 3D overhead RainExposure strictly from Survey.QueryOverheadRainOcclusion
            // (Suzuka Crossover bridge deck only & Monza Sopraelevata viaduct; zero hardcoding).
            float RainExposure = 1.0f;
            if (bHasOverhead)
            {
                const FVector WorldPos = CenterCmTab[S] + Right3DTab[S] * SignedLatCm + Up3DTab[S] * 50.0;
                const float Occl = Survey.QueryOverheadRainOcclusion(WorldPos, StM);
                RainExposure = FMath::Clamp(1.0f - Occl, 0.0f, 1.0f);
            }

            // Static racing-line rubber density (matching CircuitRoad.cpp rubber profile, tapered at white line).
            float Rubber01 = 0.0f;
            const double AbsLatCm = FMath::Abs(SignedLatCm);
            const double HalfWCm = HalfWM * 100.0;
            if (AbsLatCm < HalfWCm)
            {
                const double DistM = FMath::Abs(SignedLatCm - RubberCenterCm) * 0.01;
                const double LineGauss = FMath::Exp(-0.5 * FMath::Square(DistM / 1.25));
                const double EdgeFade = 1.0 - FMath::SmoothStep(HalfWCm - 45.0, HalfWCm, AbsLatCm);
                const double Strength = 0.35 + 0.50 * FMath::Clamp(Load, 0.0, 1.3);
                Rubber01 = static_cast<float>(FMath::Clamp(Strength * LineGauss * EdgeFade, 0.0, 1.0));
            }

            OutField.PackedRGBA8[RowOffset + L] = FColor(
                QuantizeUnitToU8(DrainageRate),
                QuantizeDepthMmToU8(BasinMm),
                QuantizeUnitToU8(RainExposure),
                PackCanopyAndRubber(CanopyEvap, Rubber01));
        }
    }
}

TSharedRef<const FTrackDrainageStaticField> GetOrBakeStaticDrainageField(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TourCircuit::FTourCircuitSurvey& Survey,
    bool* bOutCacheHit)
{
    if (bOutCacheHit)
    {
        *bOutCacheHit = false;
    }

    const uint64 BuilderHash = TourTrackCache::ComputeDrainageFieldBuilderHash(CircuitId, Survey);
    if (!TourTrackCache::IsCacheDisabled())
    {
        if (TSharedPtr<const FTrackDrainageStaticField> MemHit =
            TourTrackCache::FindInMemoryDrainageField(CircuitId, BuilderHash))
        {
            if (bOutCacheHit)
            {
                *bOutCacheHit = true;
            }
            return MemHit.ToSharedRef();
        }

        TSharedRef<FTrackDrainageStaticField> DiskField = MakeShared<FTrackDrainageStaticField>();
        if (TourTrackCache::LoadDrainageField(CircuitId, BuilderHash, *DiskField))
        {
            TourTrackCache::StoreInMemoryDrainageField(CircuitId, BuilderHash, DiskField);
            if (bOutCacheHit)
            {
                *bOutCacheHit = true;
            }
            return DiskField;
        }
    }

    TSharedRef<FTrackDrainageStaticField> Baked = MakeShared<FTrackDrainageStaticField>();
    BakeStaticDrainageField(Survey, *Baked);

    if (!TourTrackCache::IsCacheDisabled() && Baked->IsValid())
    {
        TourTrackCache::StoreInMemoryDrainageField(CircuitId, BuilderHash, Baked);
        Async(EAsyncExecution::ThreadPool, [CircuitId, BuilderHash, Baked]()
        {
            TourTrackCache::SaveDrainageField(CircuitId, BuilderHash, *Baked);
        });
    }
    return Baked;
}

void PopulateBatchFrenetUV2(
    const TourCircuit::FTourCircuitSurvey& Survey,
    TourCircuit::FBatch& Batch)
{
    const int32 NumVerts = Batch.Points.Num();
    if (NumVerts == 0 || Survey.NumSamples() < 3 || Survey.LengthCm <= 1.0)
    {
        Batch.UV2.Reset();
        return;
    }

    Batch.UV2.SetNumUninitialized(NumVerts);
    const double TrackLengthM = Survey.LengthCm * 0.01;
    const int32 N = Survey.NumSamples();
    const double WzSq = Survey.HasElevationVariation()
        ? FMath::Square(TourCircuit::FTourCircuitSurvey::ProjectGlobalZWeight) : 0.0;

    // Project each vertex with 3D Z-weighting (immune to Suzuka Figure-8 deck cross-talk).
    for (int32 VIdx = 0; VIdx < NumVerts; ++VIdx)
    {
        const FVector& P = Batch.Points[VIdx];
        const FVector2D P2D(P.X, P.Y);

        int32 Closest = 0;
        double BestScore = FVector2D::DistSquared(P2D, FVector2D(Survey.Line[0].X, Survey.Line[0].Y))
            + WzSq * FMath::Square(P.Z - Survey.Line[0].Z);
        for (int32 I = 1; I < N; ++I)
        {
            const double Score = FVector2D::DistSquared(P2D, FVector2D(Survey.Line[I].X, Survey.Line[I].Y))
                + WzSq * FMath::Square(P.Z - Survey.Line[I].Z);
            if (Score < BestScore)
            {
                Closest = I;
                BestScore = Score;
            }
        }

        double BestXY = TNumericLimits<double>::Max();
        double BestStationCm = Survey.StationsCm[Closest];
        double BestLatCm = 0.0;
        double BestHalfWCm = Survey.Width(Closest);

        for (int32 Off = -2; Off <= 1; ++Off)
        {
            const int32 I = Survey.WrapIndex(Closest + Off);
            const int32 J = (I + 1) % N;
            const FVector& A3 = Survey.Line[I];
            const FVector& B3 = Survey.Line[J];
            const FVector2D A(A3.X, A3.Y);
            const FVector2D Seg(B3.X - A3.X, B3.Y - A3.Y);
            const double SegSq = Seg.SizeSquared();
            if (SegSq <= 1.e-6)
            {
                continue;
            }
            const FVector2D Delta = P2D - A;
            const double T = FMath::Clamp((Delta | Seg) / SegSq, 0.0, 1.0);
            const FVector2D ClosestPt = A + Seg * T;
            const double Dxy = FVector2D::DistSquared(P2D, ClosestPt);
            if (Dxy < BestXY)
            {
                BestXY = Dxy;
                const double StI = Survey.StationsCm[I];
                const double StJ = (I + 1 < N) ? Survey.StationsCm[I + 1] : Survey.LengthCm;
                BestStationCm = FMath::Lerp(StI, StJ, T);
                BestHalfWCm = FMath::Lerp(Survey.Width(I), Survey.Width(J), T);

                const double SegLen = FMath::Sqrt(SegSq);
                const FVector2D Fwd2D = Seg / SegLen;
                const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
                BestLatCm = (P2D - ClosestPt) | Right2D;
            }
        }

        double U = 0.0, V = 0.5;
        ComputeFrenetUV(BestStationCm * 0.01, TrackLengthM, BestLatCm * 0.01, BestHalfWCm * 0.01, U, V);
        Batch.UV2[VIdx] = FVector2D(U, V);
    }

    // Unwrap any seam-straddling triangle across U=0/1 so S/F markings never smear backwards.
    const int32 NumTris = Batch.Indices.Num() / 3;
    for (int32 T = 0; T < NumTris; ++T)
    {
        const int32 I0 = Batch.Indices[T * 3 + 0];
        const int32 I1 = Batch.Indices[T * 3 + 1];
        const int32 I2 = Batch.Indices[T * 3 + 2];
        if (!Batch.UV2.IsValidIndex(I0) || !Batch.UV2.IsValidIndex(I1) || !Batch.UV2.IsValidIndex(I2))
        {
            continue;
        }
        const double U0 = Batch.UV2[I0].X;
        const double U1 = Batch.UV2[I1].X;
        const double U2 = Batch.UV2[I2].X;
        const double MinU = FMath::Min3(U0, U1, U2);
        const double MaxU = FMath::Max3(U0, U1, U2);
        if (MaxU - MinU > 0.5)
        {
            if (Batch.UV2[I0].X < 0.25) Batch.UV2[I0].X = FMath::Min(1.0, Batch.UV2[I0].X + 1.0);
            if (Batch.UV2[I1].X < 0.25) Batch.UV2[I1].X = FMath::Min(1.0, Batch.UV2[I1].X + 1.0);
            if (Batch.UV2[I2].X < 0.25) Batch.UV2[I2].X = FMath::Min(1.0, Batch.UV2[I2].X + 1.0);
        }
    }
}

void FTourTrackWetnessSim::Initialize(
    TourTrackRegistry::ETourCircuitId InCircuitId,
    const TourCircuit::FTourCircuitSurvey& Survey,
    UObject* TextureOuter)
{
    CircuitId = InCircuitId;
    TrackLengthM = Survey.LengthCm * 0.01;
    NominalHalfWidthM = FMath::Max(1.0, Survey.NominalHalfWidthCm * 0.01);
    StepAccumulatorS = 0.0f;
    Generation = 0;
    LastUploadedGeneration = 0;
    GpuUploadCount = 0;
    GpuUploadBytes = 0;
    MeanSurfaceWetness = 0.0f;
    MeanWaterDepthMm = 0.0f;
    PeakWaterDepthMm = 0.0f;
    CurrentEnv = FWeatherEnvState{};
    bHasAnyMoisture = false;

    StaticField = GetOrBakeStaticDrainageField(CircuitId, Survey);
    PrecomputePerCellStaticTables(Survey);

    WaterDepthMm.SetNumZeroed(GridTexelCount);
    MicroWetness.SetNumZeroed(GridTexelCount);
    DryLineClear.SetNumZeroed(GridTexelCount);
    SortedPassesScratch.Reserve(64);

    for (int32 Slot = 0; Slot < SnapshotPoolSize; ++Slot)
    {
        SnapshotPool[Slot] = MakeShared<FTourWetnessSnapshot>();
        SnapshotPool[Slot]->TrackLengthM = TrackLengthM;
        SnapshotPool[Slot]->PackedRGBA8.SetNumZeroed(GridTexelCount);
        SnapshotPool[Slot]->StaticField = StaticField;
    }
    NextPoolSlot = 0;

    if (TextureOuter)
    {
        CreateTransientWetnessTexture(TextureOuter);
    }

    bInitialized = true;
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/false);
}

void FTourTrackWetnessSim::PrecomputePerCellStaticTables(const TourCircuit::FTourCircuitSurvey& Survey)
{
    StaticDrainRate.SetNumUninitialized(GridTexelCount);
    StaticBasinMm.SetNumUninitialized(GridTexelCount);
    StaticRainExp.SetNumUninitialized(GridTexelCount);
    StaticCanopyEvap.SetNumUninitialized(GridTexelCount);
    StaticDownslopeR.SetNumUninitialized(GridTexelCount);
    StaticFlowBias.SetNumUninitialized(GridTexelCount);

    const double BinLenM = TrackLengthM / double(NumStations);
    constexpr float Inv255 = 1.0f / 255.0f;
    const FColor* StatData = (StaticField.IsValid() && StaticField->IsValid())
        ? StaticField->PackedRGBA8.GetData() : nullptr;

    for (int32 S = 0; S < NumStations; ++S)
    {
        const double StCm = (double(S) + 0.5) * BinLenM * 100.0;
        const double HalfWM = Survey.HalfWidthAtStationCm(StCm) * 0.01;
        const double CorridorHalfM = FMath::Max(1.0, HalfWM) + LateralMarginM;
        const double Camber = Survey.CamberAtStationCm(StCm);
        const double Grade = Survey.GradeAtStationCm(StCm);
        const int32 RowOffset = S * NumLateral;

        for (int32 L = 0; L < NumLateral; ++L)
        {
            const int32 Idx = RowOffset + L;
            const float LatNorm = static_cast<float>(L) / static_cast<float>(NumLateral - 1);
            const double SignedLatM = (2.0 * double(LatNorm) - 1.0) * CorridorHalfM;
            const double SlopeDzDy = ComputeTransverseSlopeDzDy(SignedLatM, HalfWM, Camber);

            if (StatData)
            {
                const FColor C = StatData[Idx];
                StaticDrainRate[Idx] = static_cast<float>(C.R) * Inv255;
                StaticBasinMm[Idx] = static_cast<float>(C.G) * (Inv255 * MaxWaterDepthMm);
                StaticRainExp[Idx] = static_cast<float>(C.B) * Inv255;
                StaticCanopyEvap[Idx] = FMath::Max(0.15f, UnpackCanopyEvap(C.A));
            }
            else
            {
                StaticDrainRate[Idx] = 0.5f;
                StaticBasinMm[Idx] = 0.5f;
                StaticRainExp[Idx] = 1.0f;
                StaticCanopyEvap[Idx] = 1.0f;
            }

            // DownslopeRight = -dZ/dy: positive means right edge is lower so water flows toward +L.
            StaticDownslopeR[Idx] = static_cast<float>(-SlopeDzDy);
            const float SlopeMag = FMath::Clamp(
                static_cast<float>(FMath::Sqrt(SlopeDzDy * SlopeDzDy + Grade * Grade) * 12.0), 0.0f, 1.0f);
            StaticFlowBias[Idx] = SlopeMag;
        }
    }
}

void FTourTrackWetnessSim::CreateTransientWetnessTexture(UObject* TextureOuter)
{
    if (!IsInGameThread() || !TextureOuter)
    {
        return;
    }

    UTexture2D* Tex = UTexture2D::CreateTransient(NumStations, NumLateral, PF_B8G8R8A8, NAME_None);
    if (!Tex)
    {
        return;
    }
    if (Tex->GetOuter() != TextureOuter)
    {
        Tex->Rename(nullptr, TextureOuter, REN_DontCreateRedirectors | REN_NonTransactional);
    }
    Tex->SRGB = false;
    Tex->CompressionSettings = TC_VectorDisplacementmap;
    Tex->Filter = TF_Bilinear;
    Tex->AddressX = TA_Wrap;
    Tex->AddressY = TA_Clamp;
    Tex->MipGenSettings = TMGS_NoMipmaps;
    Tex->NeverStream = true;
    Tex->LODGroup = TEXTUREGROUP_Pixels2D;

    if (FTexturePlatformData* PlatformData = Tex->GetPlatformData())
    {
        if (!PlatformData->Mips.IsEmpty())
        {
            FTexture2DMipMap& Mip = PlatformData->Mips[0];
            if (void* Dst = Mip.BulkData.Lock(LOCK_READ_WRITE))
            {
                FMemory::Memzero(Dst, int64(GridTexelCount) * int64(sizeof(FColor)));
                Mip.BulkData.Unlock();
            }
        }
    }
    Tex->UpdateResource();
    WetnessTexture = Tex;
}

void FTourTrackWetnessSim::ResetToDry()
{
    if (!bInitialized)
    {
        return;
    }
    FMemory::Memzero(WaterDepthMm.GetData(), int64(WaterDepthMm.Num()) * int64(sizeof(float)));
    FMemory::Memzero(MicroWetness.GetData(), int64(MicroWetness.Num()) * int64(sizeof(float)));
    FMemory::Memzero(DryLineClear.GetData(), int64(DryLineClear.Num()) * int64(sizeof(float)));
    StepAccumulatorS = 0.0f;
    MeanSurfaceWetness = 0.0f;
    MeanWaterDepthMm = 0.0f;
    PeakWaterDepthMm = 0.0f;
    CurrentEnv = FWeatherEnvState{};
    CurrentEnv.bWetActive = 0;
    const bool bWasWet = bHasAnyMoisture;
    bHasAnyMoisture = false;
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/bWasWet);
}

void FTourTrackWetnessSim::SeedUniformWetness(
    float SurfaceWetness01,
    float BaseWaterDepthMm,
    const FWeatherEnvState& Env)
{
    if (!bInitialized)
    {
        return;
    }
    const float ClampedWet = FMath::Clamp(SurfaceWetness01, 0.0f, 1.0f);
    const float ClampedDepth = FMath::Clamp(BaseWaterDepthMm, 0.0f, MaxWaterDepthMm);

    double SumWet = 0.0;
    double SumDepth = 0.0;
    float PeakDepth = 0.0f;

    for (int32 Idx = 0; Idx < GridTexelCount; ++Idx)
    {
        const float Exp = StaticRainExp[Idx];
        const float LocalWet = ClampedWet * Exp;
        const float LocalDepth = FMath::Clamp(ClampedDepth * Exp, 0.0f, MaxWaterDepthMm);
        MicroWetness[Idx] = LocalWet;
        WaterDepthMm[Idx] = LocalDepth;
        DryLineClear[Idx] = 0.0f;
        SumWet += double(LocalWet);
        SumDepth += double(LocalDepth);
        PeakDepth = FMath::Max(PeakDepth, LocalDepth);
    }

    MeanSurfaceWetness = static_cast<float>(SumWet / double(GridTexelCount));
    MeanWaterDepthMm = static_cast<float>(SumDepth / double(GridTexelCount));
    PeakWaterDepthMm = PeakDepth;
    bHasAnyMoisture = (PeakDepth > 1.e-4f || MeanSurfaceWetness > 1.e-4f);
    CurrentEnv = Env;
    if (bHasAnyMoisture)
    {
        CurrentEnv.bWetActive = 1;
    }
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/CurrentEnv.bWetActive != 0);
}

void FTourTrackWetnessSim::Tick(
    float DeltaSeconds,
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    if (!bInitialized)
    {
        return;
    }

    // Strict zero-cost dry fast-path: 0 PDE work, 0 GPU bytes uploaded while completely dry.
    if (Env.bWetActive == 0 && Env.RainRateMmPerHr <= 1.e-4f && !bHasAnyMoisture)
    {
        CurrentEnv = Env;
        CurrentEnv.bWetActive = 0;
        StepAccumulatorS = 0.0f;
        return;
    }

    const float ClampedDt = FMath::Clamp(DeltaSeconds, 0.0f, 0.5f);
    StepAccumulatorS += ClampedDt;

    constexpr float StepEps = 1.e-5f;
    int32 SubSteps = 0;
    constexpr int32 MaxSubStepsPerTick = 10;
    while (StepAccumulatorS + StepEps >= FixedStepS && SubSteps < MaxSubStepsPerTick)
    {
        StepAccumulatorS = FMath::Max(0.0f, StepAccumulatorS - FixedStepS);
        StepFixed20Hz(Env, (SubSteps == 0) ? WheelPasses : TArrayView<const FWheelTrackPass>());
        ++SubSteps;
    }
}

void FTourTrackWetnessSim::ApplySweptTirePasses(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    if (WheelPasses.IsEmpty() || TrackLengthM <= 1.0)
    {
        return;
    }

    SortedPassesScratch.Reset();
    for (const FWheelTrackPass& P : WheelPasses)
    {
        if (P.bSupported != 0 && P.SpeedMps > 0.5 && P.LoadN > 100.0)
        {
            SortedPassesScratch.Add(P);
        }
    }
    if (SortedPassesScratch.IsEmpty())
    {
        return;
    }

    // Deterministic ascending CarId order (tie-break by station/lateral) so results are bit-identical.
    Algo::Sort(SortedPassesScratch, [](const FWheelTrackPass& A, const FWheelTrackPass& B)
    {
        if (A.CarId != B.CarId) return A.CarId < B.CarId;
        if (A.CurStationM != B.CurStationM) return A.CurStationM < B.CurStationM;
        return A.CurLateralM < B.CurLateralM;
    });

    const double BinLenM = TrackLengthM / double(NumStations);
    constexpr float SprayLossRatio = 0.12f / 0.32f;    // ~12% permanent airborne spray loss
    constexpr float LateralPushRatio = 0.20f / 0.32f;  // ~20% lateral splash push to flanking bins

    for (const FWheelTrackPass& Pass : SortedPassesScratch)
    {
        // Shortest wrapped longitudinal delta on the closed circuit ring.
        double DeltaS = Pass.CurStationM - Pass.PrevStationM;
        DeltaS -= TrackLengthM * FMath::RoundToDouble(DeltaS / TrackLengthM);

        const bool bTeleport = FMath::Abs(DeltaS) > 45.0;
        const double SegLenM = bTeleport ? 1.0 : FMath::Max(0.25, FMath::Abs(DeltaS));
        const int32 NumSub = bTeleport ? 1 : FMath::Clamp(FMath::CeilToInt(SegLenM / (0.5 * BinLenM)), 1, 24);
        const float LonWeight = FMath::Clamp(static_cast<float>((SegLenM / double(NumSub)) / BinLenM), 0.05f, 1.0f);

        const double CorridorHalfM = FMath::Max(1.0, Pass.HalfWidthM) + LateralMarginM;
        const double LatBinWidthM = (2.0 * CorridorHalfM) / double(NumLateral - 1);
        const double FootprintHalfM = FMath::Max(0.28, 0.5 * Pass.TireWidthM + 0.16);
        const int32 LatRadiusBins = FMath::Clamp(FMath::CeilToInt(FootprintHalfM / FMath::Max(0.1, LatBinWidthM)), 1, 3);

        const float SpeedFactor = FMath::Clamp(static_cast<float>(Pass.SpeedMps / 50.0), 0.05f, 1.50f);
        const float LoadFactor = FMath::Clamp(static_cast<float>(Pass.LoadN / 3500.0), 0.40f, 1.40f);
        const float TreadBoost = 1.0f + 0.45f * FMath::Clamp(Pass.VoidFraction, 0.0f, 0.6f)
            * FMath::Clamp(Pass.TreadDepthMm / 6.5f, 0.0f, 1.25f);
        const float ThermalFactor = FMath::Clamp(
            static_cast<float>((Pass.TreadTempC - double(Env.WaterTempC)) / 55.0), 0.25f, 1.85f);

        for (int32 Step = 0; Step < NumSub; ++Step)
        {
            const double T = (NumSub == 1) ? 1.0 : ((double(Step) + 0.5) / double(NumSub));
            const double StM = bTeleport ? Pass.CurStationM : (Pass.PrevStationM + DeltaS * T);
            const double LatM = bTeleport ? Pass.CurLateralM : FMath::Lerp(Pass.PrevLateralM, Pass.CurLateralM, T);

            double U = 0.0, V = 0.5;
            ComputeFrenetUV(StM, TrackLengthM, LatM, Pass.HalfWidthM, U, V);
            const int32 SBin = static_cast<int32>(FMath::FloorToDouble(U * double(NumStations))) & StationMask;
            const double LatF = V * double(NumLateral - 1);
            const int32 LCenter = FMath::Clamp(FMath::RoundToInt(LatF), 0, NumLateral - 1);
            const int32 RowOffset = SBin * NumLateral;

            for (int32 DL = -LatRadiusBins; DL <= LatRadiusBins; ++DL)
            {
                const int32 L = LCenter + DL;
                if (L < 0 || L >= NumLateral)
                {
                    continue;
                }
                const double BinLatM = (2.0 * (double(L) / double(NumLateral - 1)) - 1.0) * CorridorHalfM;
                const double DistLatM = FMath::Abs(BinLatM - LatM);
                if (DistLatM > FootprintHalfM + 0.5 * LatBinWidthM)
                {
                    continue;
                }
                const float KernelW = static_cast<float>(
                    FMath::Exp(-0.5 * FMath::Square(DistLatM / FMath::Max(0.18, 0.65 * FootprintHalfM))));
                if (KernelW < 0.08f)
                {
                    continue;
                }

                const int32 Idx = RowOffset + L;
                const float CurDepth = WaterDepthMm[Idx];

                // 1. Mass-conserving water evacuation: ~12% permanent spray loss + ~20% lateral splash push.
                if (CurDepth > 1.e-4f)
                {
                    const float EvacFrac = FMath::Clamp(
                        0.32f * SpeedFactor * FMath::Sqrt(LoadFactor) * TreadBoost * KernelW * LonWeight,
                        0.0f, 0.62f);
                    const float EvacMm = CurDepth * EvacFrac;
                    WaterDepthMm[Idx] = FMath::Max(0.0f, CurDepth - EvacMm);

                    const float PushEach = 0.5f * LateralPushRatio * EvacMm;
                    const int32 PushOffset = LatRadiusBins + 1;
                    const int32 LeftBin = FMath::Max(0, L - PushOffset);
                    const int32 RightBin = FMath::Min(NumLateral - 1, L + PushOffset);
                    if (LeftBin != L)
                    {
                        WaterDepthMm[RowOffset + LeftBin] =
                            FMath::Min(MaxWaterDepthMm, WaterDepthMm[RowOffset + LeftBin] + PushEach);
                    }
                    if (RightBin != L)
                    {
                        WaterDepthMm[RowOffset + RightBin] =
                            FMath::Min(MaxWaterDepthMm, WaterDepthMm[RowOffset + RightBin] + PushEach);
                    }
                    (void)SprayLossRatio;
                }

                // 2. Warm tire capillary film drying & racing-groove dry-line carving.
                const float ThinFilmGate = 1.0f - FMath::Clamp(WaterDepthMm[Idx] / 1.4f, 0.0f, 0.85f);
                const float WetDryDelta = 0.095f * SpeedFactor * ThermalFactor * ThinFilmGate * KernelW * LonWeight;
                MicroWetness[Idx] = FMath::Max(0.0f, MicroWetness[Idx] - WetDryDelta);

                const float DryCarveDelta = 0.14f * SpeedFactor * ThinFilmGate * KernelW * LonWeight;
                DryLineClear[Idx] = FMath::Clamp(DryLineClear[Idx] + DryCarveDelta, 0.0f, 1.0f);
            }
        }
    }
}

void FTourTrackWetnessSim::StepFixed20Hz(
    const FWeatherEnvState& Env,
    TArrayView<const FWheelTrackPass> WheelPasses)
{
    if (!bInitialized)
    {
        return;
    }

    // Strict zero-cost dry guard.
    if (Env.bWetActive == 0 && Env.RainRateMmPerHr <= 1.e-4f && !bHasAnyMoisture)
    {
        CurrentEnv = Env;
        CurrentEnv.bWetActive = 0;
        return;
    }

    constexpr float Dt = FixedStepS;
    const float RainMmPerS = FMath::Max(0.0f, Env.RainRateMmPerHr) / 3600.0f;

    // Penman-Dalton evaporation model (mm/s on open unshaded asphalt).
    const float Vpd = FMath::Clamp(1.0f - Env.RelativeHumidity, 0.08f, 1.0f);
    const float TempFactor = FMath::Clamp((Env.DryTrackTempC - 5.0f) / 30.0f, 0.15f, 2.0f);
    const float WindFactor = 0.55f + 0.22f * FMath::Clamp(Env.WindSpeedMps, 0.0f, 20.0f);
    const float SolarFactor = 0.35f + 1.15f * FMath::Clamp(Env.SolarIrradiance, 0.0f, 1.0f);
    const float RainEvapSuppression = (Env.RainRateMmPerHr > 0.5f) ? 0.40f : 1.0f;
    const float BaseEvapMmPerS = 0.0022f * Vpd * TempFactor * WindFactor * SolarFactor * RainEvapSuppression;

    // 1. Apply deterministic swept-segment tire water evacuation & dry-line carving first.
    if (!WheelPasses.IsEmpty())
    {
        ApplySweptTirePasses(Env, WheelPasses);
    }

    // 2. Integrate rain accumulation, Penman-Dalton evaporation, Manning sheet drainage,
    //    and conservative lateral gravity diffusion row by row.
    float RowFlux[NumLateral - 1];
    double SumWet = 0.0;
    double SumDepth = 0.0;
    float PeakDepth = 0.0f;
    float PeakWet = 0.0f;

    for (int32 S = 0; S < NumStations; ++S)
    {
        const int32 RowOffset = S * NumLateral;

        // 2a. Per-cell source/sink terms (rain inflow, Manning drainage above BasinMm, evaporation).
        for (int32 L = 0; L < NumLateral; ++L)
        {
            const int32 Idx = RowOffset + L;
            const float DrainRate = StaticDrainRate[Idx];
            const float BasinMm = StaticBasinMm[Idx];
            const float RainExp = StaticRainExp[Idx];
            const float CanopyEvap = StaticCanopyEvap[Idx];

            float H = WaterDepthMm[Idx];
            float W = MicroWetness[Idx];
            float C = DryLineClear[Idx];

            // Hydraulic catchment convergence concentrates runoff into FIA low-lying basins.
            const float CatchmentScale = 1.0f + 1.48f * BasinMm;
            const float InflowMm = RainExp * RainMmPerS * CatchmentScale * Dt;

            // Manning sheet-flow drainage above BasinMm + gentle sub-basin micro-drainage.
            float DrainMm = 0.0042f * DrainRate * H * Dt;
            const float ExcessMm = H - BasinMm;
            if (ExcessMm > 0.0f)
            {
                const float Excess53 = ExcessMm * FMath::Pow(ExcessMm, 2.0f / 3.0f);
                DrainMm += 0.042f * DrainRate * Excess53 * Dt;
            }
            DrainMm = FMath::Min(H, DrainMm);

            // Penman-Dalton surface evaporation modulated by tree canopy shade.
            const float LocalEvapMm = BaseEvapMmPerS * CanopyEvap * Dt;

            H = FMath::Clamp(H + InflowMm - DrainMm - LocalEvapMm, 0.0f, MaxWaterDepthMm);

            // Couple capillary micro-wetness with rain, standing water, and evaporation.
            if (InflowMm > 1.e-6f)
            {
                W += (1.0f - W) * FMath::Clamp(InflowMm * 8.0f, 0.0f, 0.25f);
                C = FMath::Max(0.0f, C - InflowMm * 1.8f);
            }
            if (H > 0.04f)
            {
                const float TargetW = FMath::Clamp(0.20f + H / 0.45f, 0.0f, 1.0f);
                if (W < TargetW)
                {
                    W = FMath::Lerp(W, TargetW, FMath::Clamp(Dt * 1.8f, 0.0f, 1.0f));
                }
            }
            else
            {
                // Car-warmed dry groove (C > 0) evaporates residual capillary moisture faster.
                const float MicroEvap = BaseEvapMmPerS * CanopyEvap * (2.2f + 1.4f * C) * Dt;
                W = FMath::Max(0.0f, W - MicroEvap);
            }

            if (H > 0.5f)
            {
                C *= FMath::Clamp(1.0f - (H - 0.5f) * 0.15f * Dt, 0.0f, 1.0f);
            }

            WaterDepthMm[Idx] = H;
            MicroWetness[Idx] = FMath::Clamp(W, 0.0f, 1.0f);
            DryLineClear[Idx] = FMath::Clamp(C, 0.0f, 1.0f);
        }

        // 2b. Conservative lateral gravity & leveling diffusion (zero-flux reflective ends).
        // Surface-tension mobility H/(H+0.6) prevents thin capillary films from creeping back
        // over a carved dry line while allowing deeper puddles to flow along corner camber.
        for (int32 L = 0; L < NumLateral - 1; ++L)
        {
            const int32 I0 = RowOffset + L;
            const int32 I1 = I0 + 1;
            const float H0 = WaterDepthMm[I0];
            const float H1 = WaterDepthMm[I1];
            const float HAvg = 0.5f * (H0 + H1);
            const float Mobility = (HAvg > 1.e-4f) ? (HAvg / (HAvg + 0.6f)) : 0.0f;
            const float DownR = 0.5f * (StaticDownslopeR[I0] + StaticDownslopeR[I1]);

            float Flux = Mobility * (0.0014f * (H0 - H1) + 0.018f * DownR * HAvg);
            if (Flux > 0.0f)
            {
                Flux = FMath::Min(Flux, 0.22f * H0);
            }
            else
            {
                Flux = FMath::Max(Flux, -0.22f * H1);
            }
            RowFlux[L] = Flux;
        }
        for (int32 L = 0; L < NumLateral - 1; ++L)
        {
            const int32 I0 = RowOffset + L;
            const int32 I1 = I0 + 1;
            const float Flux = RowFlux[L];
            WaterDepthMm[I0] = FMath::Clamp(WaterDepthMm[I0] - Flux, 0.0f, MaxWaterDepthMm);
            WaterDepthMm[I1] = FMath::Clamp(WaterDepthMm[I1] + Flux, 0.0f, MaxWaterDepthMm);
        }

        for (int32 L = 0; L < NumLateral; ++L)
        {
            const int32 Idx = RowOffset + L;
            const float H = WaterDepthMm[Idx];
            const float W = MicroWetness[Idx];
            SumDepth += double(H);
            SumWet += double(W);
            PeakDepth = FMath::Max(PeakDepth, H);
            PeakWet = FMath::Max(PeakWet, W);
        }
    }

    MeanSurfaceWetness = static_cast<float>(SumWet / double(GridTexelCount));
    MeanWaterDepthMm = static_cast<float>(SumDepth / double(GridTexelCount));
    PeakWaterDepthMm = PeakDepth;
    bHasAnyMoisture = (PeakDepth > 1.e-4f || PeakWet > 1.e-4f);

    CurrentEnv = Env;
    CurrentEnv.bWetActive = (bHasAnyMoisture || Env.RainRateMmPerHr > 1.e-4f || Env.bWetActive != 0) ? 1u : 0u;
    PublishSnapshot(CurrentEnv, /*bUploadTexture=*/CurrentEnv.bWetActive != 0);
}

void FTourTrackWetnessSim::PublishSnapshot(const FWeatherEnvState& Env, bool bUploadTexture)
{
    // Pick an unshared pool buffer for zero steady-state allocations; allocate fresh if all pinned.
    TSharedPtr<FTourWetnessSnapshot> Target;
    for (int32 Try = 0; Try < SnapshotPoolSize; ++Try)
    {
        const int32 Slot = (NextPoolSlot + Try) % SnapshotPoolSize;
        if (SnapshotPool[Slot].IsValid() && SnapshotPool[Slot].IsUnique())
        {
            Target = SnapshotPool[Slot];
            NextPoolSlot = (Slot + 1) % SnapshotPoolSize;
            break;
        }
    }
    if (!Target.IsValid())
    {
        Target = MakeShared<FTourWetnessSnapshot>();
        Target->PackedRGBA8.SetNumUninitialized(GridTexelCount);
    }

    ++Generation;
    Target->Generation = Generation;
    Target->TrackLengthM = TrackLengthM;
    Target->Env = Env;
    Target->StaticField = StaticField;

    FColor* RESTRICT Dst = Target->PackedRGBA8.GetData();
    if (Env.bWetActive == 0 && !bHasAnyMoisture)
    {
        FMemory::Memzero(Dst, int64(GridTexelCount) * int64(sizeof(FColor)));
    }
    else
    {
        const float* RESTRICT WetPtr = MicroWetness.GetData();
        const float* RESTRICT DepthPtr = WaterDepthMm.GetData();
        const float* RESTRICT DryPtr = DryLineClear.GetData();
        const float* RESTRICT BasinPtr = StaticBasinMm.GetData();
        const float* RESTRICT FlowPtr = StaticFlowBias.GetData();
        constexpr float InvMaxDepth = 1.0f / MaxWaterDepthMm;

        for (int32 Idx = 0; Idx < GridTexelCount; ++Idx)
        {
            const float FlowChannel = 0.5f * (BasinPtr[Idx] * InvMaxDepth) + 0.5f * FlowPtr[Idx];
            Dst[Idx] = FColor(
                QuantizeUnitToU8(WetPtr[Idx]),
                QuantizeDepthMmToU8(DepthPtr[Idx]),
                QuantizeUnitToU8(DryPtr[Idx]),
                QuantizeUnitToU8(FlowChannel));
        }
    }

    ActiveSnapshot = Target;

    if (bUploadTexture && Env.bWetActive != 0 && Generation != LastUploadedGeneration)
    {
        UploadSnapshotToGpuTexture(*Target);
        LastUploadedGeneration = Generation;
    }
}

void FTourTrackWetnessSim::UploadSnapshotToGpuTexture(const FTourWetnessSnapshot& Snap)
{
    if (!IsInGameThread() || Snap.Env.bWetActive == 0)
    {
        return;
    }

    UTexture2D* Tex = WetnessTexture.Get();
    if (!Tex)
    {
        return;
    }

    const int64 ByteCount = int64(GridTexelCount) * int64(sizeof(FColor));
    ++GpuUploadCount;
    GpuUploadBytes += uint64(ByteCount);

    if (!FApp::CanEverRender() || Tex->GetResource() == nullptr)
    {
        return;
    }

    // Transpose CPU cache-friendly [S * NumLateral + L] into GPU 2048x64 [L * NumStations + S]
    // so HLSL sampling via UV2 = (StationNorm, LateralNorm) with AddressX=Wrap, AddressY=Clamp
    // maps 1:1 to every texel (S, L). Freed cleanly on render thread after RHI upload.
    FColor* UploadCopy = static_cast<FColor*>(FMemory::Malloc(ByteCount));
    const FColor* RESTRICT Src = Snap.PackedRGBA8.GetData();
    for (int32 S = 0; S < NumStations; ++S)
    {
        const FColor* RESTRICT SrcRow = Src + S * NumLateral;
        for (int32 L = 0; L < NumLateral; ++L)
        {
            UploadCopy[L * NumStations + S] = SrcRow[L];
        }
    }
    FUpdateTextureRegion2D* Region = new FUpdateTextureRegion2D(0, 0, 0, 0, NumStations, NumLateral);

    Tex->UpdateTextureRegions(
        0,
        1,
        Region,
        static_cast<uint32>(NumStations * sizeof(FColor)),
        static_cast<uint32>(sizeof(FColor)),
        reinterpret_cast<uint8*>(UploadCopy),
        [](uint8* SrcData, const FUpdateTextureRegion2D* Regions)
        {
            FMemory::Free(SrcData);
            delete Regions;
        });
}

double FTourTrackWetnessSim::GetTotalWaterVolumeMmCells() const
{
    double Sum = 0.0;
    for (float H : WaterDepthMm)
    {
        Sum += double(H);
    }
    return Sum;
}

FTrackWetnessFieldView FTourTrackWetnessSim::MakeAiView(double GlobalRainIntensity) const
{
    FTrackWetnessFieldView View;
    View.Snapshot = ActiveSnapshot.Get();
    View.DefaultHalfWidthM = NominalHalfWidthM;
    View.GlobalRainIntensity = GlobalRainIntensity;
    View.MeanTrackWetness = static_cast<double>(MeanSurfaceWetness);
    View.bWetActive = (ActiveSnapshot.IsValid() && ActiveSnapshot->IsWetActive());
    return View;
}
}
