#include "TourTrackFiaMarkings.h"
#include "CircuitElevation.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaSurveyMeta.h"
#include "SpaCircuitBuilder.h"
#include "SuzukaCircuitBuilder.h"
#include "TourCircuitBuilderCommon.h"

namespace TourCircuit
{
namespace
{

void ComputeTileUVBounds(EFiaTarmacMarkingTile Tile, double& OutU0, double& OutU1, double& OutV0, double& OutV1)
{
    const int32 Idx = int32(Tile);
    const int32 Col = Idx % FiaMarkingMetrics::AtlasCols;
    const int32 Row = Idx / FiaMarkingMetrics::AtlasCols;
    const double TileU = 1.0 / double(FiaMarkingMetrics::AtlasCols);
    const double TileV = 1.0 / double(FiaMarkingMetrics::AtlasRows);
    OutU0 = double(Col) * TileU + FiaMarkingMetrics::AtlasPadU;
    OutU1 = double(Col + 1) * TileU - FiaMarkingMetrics::AtlasPadU;
    OutV0 = double(Row) * TileV + FiaMarkingMetrics::AtlasPadV;
    OutV1 = double(Row + 1) * TileV - FiaMarkingMetrics::AtlasPadV;
}

void AppendAtlasQuad(
    FBatch& Batch,
    const FVector& P00, // Back-Left  (U0, V0)
    const FVector& P10, // Front-Left (U1, V0)
    const FVector& P11, // Front-Right(U1, V1)
    const FVector& P01, // Back-Right (U0, V1)
    EFiaTarmacMarkingTile Tile,
    float Alpha = 0.94f,
    bool bFlipV = false)
{
    double U0 = 0.0, U1 = 1.0, V0 = 0.0, V1 = 1.0;
    ComputeTileUVBounds(Tile, U0, U1, V0, V1);
    if (bFlipV)
    {
        Swap(V0, V1);
    }

    FVector N = ((P01 - P00) ^ (P10 - P00)).GetSafeNormal();
    if (N.IsNearlyZero()) N = FVector::UpVector;
    const FVector T = (P10 - P00).GetSafeNormal();
    FColor Col(255, 255, 255, uint8(FMath::Clamp(FMath::RoundToInt(Alpha * 255.0f), 0, 255)));

    const int32 First = Batch.Points.Num();
    // Guarantee UE left-handed front-facing upward (+Z) winding:
    // For triangle (V0, V1, V2), UE front-facing +Z requires ((V1 - V0) ^ (V2 - V0)).Z <= 0.0
    // (equivalently ((V2 - V0) ^ (V1 - V0)).Z >= 0.0, matching FBatch::Quad).
    if (N.Z < 0.0)
    {
        N = -N;
        Batch.Points.Append({P00, P01, P11, P10});
        Batch.Indices.Append({First, First + 1, First + 2, First, First + 2, First + 3});
        const FVector2D UVs[4] = {{U0, V0}, {U0, V1}, {U1, V1}, {U1, V0}};
        for (int32 K = 0; K < 4; ++K)
        {
            Batch.Normals.Add(N);
            Batch.Tangents.Emplace(T.IsNearlyZero() ? FVector::ForwardVector : T, false);
            Batch.Colors.Add(Col);
            Batch.UVs.Add(UVs[K]);
        }
    }
    else
    {
        Batch.Points.Append({P00, P10, P11, P01});
        Batch.Indices.Append({First, First + 1, First + 2, First, First + 2, First + 3});
        const FVector2D UVs[4] = {{U0, V0}, {U1, V0}, {U1, V1}, {U0, V1}};
        for (int32 K = 0; K < 4; ++K)
        {
            Batch.Normals.Add(N);
            Batch.Tangents.Emplace(T.IsNearlyZero() ? FVector::ForwardVector : T, false);
            Batch.Colors.Add(Col);
            Batch.UVs.Add(UVs[K]);
        }
    }
}

using FEvalSurfaceFn = TFunctionRef<FVector(double StationM, double LatCm, double ZLiftCm)>;
using FEvalHalfWidthFn = TFunctionRef<double(double StationM)>;

void AppendTransverseMarking(
    FBatch& Batch,
    double CenterStationM,
    double LengthCm,
    double LatLeftCm,
    double LatRightCm,
    double ZLiftCm,
    EFiaTarmacMarkingTile Tile,
    float Alpha,
    FEvalSurfaceFn EvalSurface)
{
    const double HalfLenM = (LengthCm * 0.5) * 0.01;
    const double S0 = CenterStationM - HalfLenM;
    const double S1 = CenterStationM + HalfLenM;
    const FVector P00 = EvalSurface(S0, LatLeftCm, ZLiftCm);
    const FVector P10 = EvalSurface(S1, LatLeftCm, ZLiftCm);
    const FVector P11 = EvalSurface(S1, LatRightCm, ZLiftCm);
    const FVector P01 = EvalSurface(S0, LatRightCm, ZLiftCm);
    AppendAtlasQuad(Batch, P00, P10, P11, P01, Tile, Alpha);
}

void AppendFullWidthTransverseLine(
    FBatch& Batch,
    double CenterStationM,
    double LengthCm,
    EFiaTarmacMarkingTile Tile,
    float Alpha,
    FEvalHalfWidthFn EvalHalfW,
    FEvalSurfaceFn EvalSurface)
{
    const double HalfW = FMath::Max(250.0, EvalHalfW(CenterStationM) - 35.0);
    AppendTransverseMarking(
        Batch, CenterStationM, LengthCm, -HalfW, +HalfW,
        FiaMarkingMetrics::RoadZLiftCm, Tile, Alpha, EvalSurface);
}

void AppendTiledStrip(
    FBatch& Batch,
    double StartM,
    double EndM,
    double StepM,
    double WidthCm,
    double ZLiftCm,
    EFiaTarmacMarkingTile Tile,
    float Alpha,
    bool bFlipV,
    TFunctionRef<double(double StationM)> EvalCenterLatCm,
    FEvalSurfaceFn EvalSurface)
{
    if (EndM <= StartM + 0.5 || StepM <= 0.5) return;
    const int32 Segs = FMath::Max(1, FMath::RoundToInt((EndM - StartM) / StepM));
    const double HalfW = WidthCm * 0.5;
    for (int32 I = 0; I < Segs; ++I)
    {
        const double S0 = FMath::Lerp(StartM, EndM, double(I) / double(Segs));
        const double S1 = FMath::Lerp(StartM, EndM, double(I + 1) / double(Segs));
        const double Lat0 = EvalCenterLatCm(S0);
        const double Lat1 = EvalCenterLatCm(S1);
        const FVector P00 = EvalSurface(S0, Lat0 - HalfW, ZLiftCm);
        const FVector P10 = EvalSurface(S1, Lat1 - HalfW, ZLiftCm);
        const FVector P11 = EvalSurface(S1, Lat1 + HalfW, ZLiftCm);
        const FVector P01 = EvalSurface(S0, Lat0 + HalfW, ZLiftCm);
        AppendAtlasQuad(Batch, P00, P10, P11, P01, Tile, Alpha, bFlipV);
    }
}

void AppendTrackLimitBand(
    FBatch& Batch,
    double StartM,
    double EndM,
    int32 SideSign,
    double OuterOffsetFromEdgeCm,
    FEvalHalfWidthFn EvalHalfW,
    FEvalSurfaceFn EvalSurface)
{
    AppendTiledStrip(
        Batch, StartM, EndM, FiaMarkingMetrics::TrackLimitRepeatM,
        FiaMarkingMetrics::TrackLimitBandWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::TrackLimitBand, 0.88f, SideSign < 0,
        [&](double StM) -> double
        {
            return double(SideSign) * (EvalHalfW(StM) + OuterOffsetFromEdgeCm);
        },
        EvalSurface);
}

void AppendPitBoxMarkersAlongSurvey(
    FBatch& Batch,
    double FirstBoxStationM,
    int32 NumBoxes,
    double BoxPitchM,
    double BoxCenterLatFromWallCm,
    double WorkingLaneLatFromWallCm,
    double WorkingLaneStartM,
    double WorkingLaneEndM,
    double Speed80InStationM,
    double Speed80OutStationM,
    const FTourCircuitSurvey& Survey,
    TFunctionRef<FVector(int32 Row, double LatCm, double ZOffCm)> EvalRoad)
{
    const double LenM = Survey.LengthCm * 0.01;
    auto WrapM = [LenM](double M) -> double
    {
        double R = FMath::Fmod(M, LenM);
        if (R < 0.0) R += LenM;
        return R;
    };
    auto EvalSurface = [&](double StM, double LatCm, double ZLiftCm) -> FVector
    {
        const int32 Row = Survey.SampleIndex(WrapM(StM) * 100.0);
        return EvalRoad(Row, LatCm, ZLiftCm);
    };

    // Continuous FIA Pit Fast-Lane / Working-Lane separator stripe along pit straight
    AppendTiledStrip(
        Batch, WorkingLaneStartM, WorkingLaneEndM, FiaMarkingMetrics::PitWorkingRepeatM,
        FiaMarkingMetrics::PitWorkingLaneWidthCm, FiaMarkingMetrics::PitApronZLiftCm,
        EFiaTarmacMarkingTile::PitWorkingLane, 0.92f, false,
        [&](double StM) -> double
        {
            const int32 Row = Survey.SampleIndex(WrapM(StM) * 100.0);
            return Survey.Wall(Row, 1) + WorkingLaneLatFromWallCm;
        },
        EvalSurface);

    // Individual FIA/GT3 Pit-Box "T" stop markers & wheel alignment brackets (boxes 01..20)
    for (int32 Box = 0; Box < NumBoxes; ++Box)
    {
        const double StM = FirstBoxStationM + double(Box) * BoxPitchM;
        const int32 Row = Survey.SampleIndex(WrapM(StM) * 100.0);
        const double LatCtr = Survey.Wall(Row, 1) + BoxCenterLatFromWallCm;
        AppendTransverseMarking(
            Batch, StM, FiaMarkingMetrics::PitBoxStopLenCm,
            LatCtr - FiaMarkingMetrics::PitBoxStopWidthCm * 0.5,
            LatCtr + FiaMarkingMetrics::PitBoxStopWidthCm * 0.5,
            FiaMarkingMetrics::PitApronZLiftCm,
            EFiaTarmacMarkingTile::PitBoxStop, 0.92f, EvalSurface);
    }

    // Painted "80" pit-lane speed limit tarmac stencils at pit entry & pit exit
    for (double SpeedM : {Speed80InStationM, Speed80OutStationM})
    {
        const int32 Row = Survey.SampleIndex(WrapM(SpeedM) * 100.0);
        const double LatCtr = Survey.Wall(Row, 1) + WorkingLaneLatFromWallCm - 155.0;
        AppendTransverseMarking(
            Batch, SpeedM, FiaMarkingMetrics::PitSpeed80LenCm,
            LatCtr - FiaMarkingMetrics::PitSpeed80WidthCm * 0.5,
            LatCtr + FiaMarkingMetrics::PitSpeed80WidthCm * 0.5,
            FiaMarkingMetrics::PitApronZLiftCm,
            EFiaTarmacMarkingTile::PitSpeed80, 0.92f, EvalSurface);
    }
}

} // namespace

// ============================================================================
// 1. Silverstone GP — DRS (Wellington & Hangar), Safety Car 1/2, Pit Entry/Exit
//    Blend Lines, Track-Limit Bands (Copse/Club/Stowe), Wing Pit Working Lane & Stop Boxes
// ============================================================================
void BuildSilverstoneFiaMarkings(const FLayout& Course, FBatch& OutMarkings)
{
    const double LenM = FMath::Max(1.0, double(Course.Line.Num()) * Course.Spacing * 0.01);
    auto WrapM = [LenM](double M) -> double
    {
        double R = FMath::Fmod(M, LenM);
        if (R < 0.0) R += LenM;
        return R;
    };
    auto EvalHalfW = [&](double StM) -> double
    {
        return Course.Width(Course.Sample(WrapM(StM) * 100.0));
    };
    auto EvalSurface = [&](double StM, double LatCm, double ZLiftCm) -> FVector
    {
        const int32 K = Course.Sample(WrapM(StM) * 100.0);
        return Course.OffsetSurface(K, LatCm, ZLiftCm);
    };

    // Official FIA Silverstone GP DRS detection/activation lines (Wellington & Hangar Straights)
    static constexpr double DrsStationsM[] = { 625.0, 1085.0, 3810.0, 4050.0 };
    for (double StM : DrsStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::DrsTransverseLenCm,
            EFiaTarmacMarkingTile::DrsZone, 0.92f, EvalHalfW, EvalSurface);
    }

    // FIA Safety Car Line 1 (pit entry before Club) & Safety Car Line 2 (pit exit past Hamilton Straight)
    static constexpr double SafetyCarStationsM[] = { 5635.0, 210.0 };
    for (double StM : SafetyCarStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::SafetyCarTransverseLenCm,
            EFiaTarmacMarkingTile::SafetyCar, 0.94f, EvalHalfW, EvalSurface);
    }

    // Pit Entry & Pit Exit continuous FIA blend lines along right edge of Club/Hamilton Straight
    AppendTiledStrip(
        OutMarkings, 5580.0, 5715.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 92.0; },
        EvalSurface);
    AppendTiledStrip(
        OutMarkings, 165.0, 325.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 92.0; },
        EvalSurface);

    // High-visibility FIA painted track-limit bands at Copse, Stowe & Club exits (outside kerb)
    struct FTrackLimitSpan { double StartM, EndM; int32 Side; };
    static constexpr FTrackLimitSpan LimitSpans[] = {
        { 2945.0, 3055.0, -1 }, // Copse outer exit track-limit band
        { 4945.0, 5045.0, -1 }, // Stowe outer exit track-limit band
        { 5600.0, 5705.0, -1 }, // Club outer exit track-limit band
    };
    for (const FTrackLimitSpan& Sp : LimitSpans)
    {
        AppendTrackLimitBand(OutMarkings, Sp.StartM, Sp.EndM, Sp.Side, 158.0, EvalHalfW, EvalSurface);
    }

    // The Wing Pit Working-Lane boundary stripe, 20 Pit-Box "T" stop markers & "80" tarmac stencils
    // Aligned cleanly to Silverstone L52 pit apron (Y = -8300..-7850 cm, X = -10200..+14500 cm).
    const FElevationSampler& Elev = GetSilverstoneElevation();
    auto WorldApronPt = [&Elev](double X, double Y, double ZLiftCm) -> FVector
    {
        return FVector(X, Y, Elev.GroundElevationCm(X, Y) - 1.15 + ZLiftCm);
    };
    constexpr double WingWorkingLaneY = -8120.0;
    constexpr double WingPitBoxY = -7920.0;
    constexpr double WingStartX = -10400.0;
    constexpr double WingEndX = 14800.0;
    constexpr int32 WingWorkingSegs = 42;
    for (int32 I = 0; I < WingWorkingSegs; ++I)
    {
        const double X0 = FMath::Lerp(WingStartX, WingEndX, double(I) / double(WingWorkingSegs));
        const double X1 = FMath::Lerp(WingStartX, WingEndX, double(I + 1) / double(WingWorkingSegs));
        const double HalfW = FiaMarkingMetrics::PitWorkingLaneWidthCm * 0.5;
        AppendAtlasQuad(
            OutMarkings,
            WorldApronPt(X0, WingWorkingLaneY - HalfW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(X1, WingWorkingLaneY - HalfW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(X1, WingWorkingLaneY + HalfW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(X0, WingWorkingLaneY + HalfW, FiaMarkingMetrics::PitApronZLiftCm),
            EFiaTarmacMarkingTile::PitWorkingLane, 0.92f, false);
    }
    for (int32 Box = 0; Box < 20; ++Box)
    {
        const double GX = -9300.0 + double(Box) * 1200.0;
        const double HL = FiaMarkingMetrics::PitBoxStopLenCm * 0.5;
        const double HW = FiaMarkingMetrics::PitBoxStopWidthCm * 0.5;
        AppendAtlasQuad(
            OutMarkings,
            WorldApronPt(GX - HL, WingPitBoxY - HW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(GX + HL, WingPitBoxY - HW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(GX + HL, WingPitBoxY + HW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(GX - HL, WingPitBoxY + HW, FiaMarkingMetrics::PitApronZLiftCm),
            EFiaTarmacMarkingTile::PitBoxStop, 0.92f, false);
    }
    for (double SpeedX : {-13600.0, 15400.0})
    {
        const double HL = FiaMarkingMetrics::PitSpeed80LenCm * 0.5;
        const double HW = FiaMarkingMetrics::PitSpeed80WidthCm * 0.5;
        AppendAtlasQuad(
            OutMarkings,
            WorldApronPt(SpeedX - HL, -8260.0 - HW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(SpeedX + HL, -8260.0 - HW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(SpeedX + HL, -8260.0 + HW, FiaMarkingMetrics::PitApronZLiftCm),
            WorldApronPt(SpeedX - HL, -8260.0 + HW, FiaMarkingMetrics::PitApronZLiftCm),
            EFiaTarmacMarkingTile::PitSpeed80, 0.92f, false);
    }
}

// ============================================================================
// 2. Spa-Francorchamps — DRS (Kemmel & Start/Finish), Safety Car 1/2, Pit Blend,
//    Track-Limit Bands (Raidillon/Pouhon/Blanchimont), F1 Pit Working Lane & Stop Boxes
// ============================================================================
void BuildSpaFiaMarkings(const FTourCircuitSurvey& Survey, FBatch& OutMarkings)
{
    const double LenM = Survey.LengthCm * 0.01;
    auto WrapM = [LenM](double M) -> double
    {
        double R = FMath::Fmod(M, LenM);
        if (R < 0.0) R += LenM;
        return R;
    };
    auto EvalHalfW = [&](double StM) -> double
    {
        return Survey.Width(Survey.SampleIndex(WrapM(StM) * 100.0));
    };
    auto EvalSurface = [&](double StM, double LatCm, double ZLiftCm) -> FVector
    {
        const int32 Row = Survey.SampleIndex(WrapM(StM) * 100.0);
        return SpaRoadOffsetSurface(Survey, Row, LatCm, ZLiftCm);
    };

    // Official Spa DRS detection/activation zones (Kemmel Straight & Main Straight)
    static constexpr double DrsStationsM[] = { 660.0, 1180.0, 6430.0, 6840.0 };
    for (double StM : DrsStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::DrsTransverseLenCm,
            EFiaTarmacMarkingTile::DrsZone, 0.92f, EvalHalfW, EvalSurface);
    }

    // FIA Safety Car lines (Bus Stop pit entry & Eau Rouge downhill pit exit)
    static constexpr double SafetyCarStationsM[] = { 6705.0, 490.0 };
    for (double StM : SafetyCarStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::SafetyCarTransverseLenCm,
            EFiaTarmacMarkingTile::SafetyCar, 0.94f, EvalHalfW, EvalSurface);
    }

    // Pit Entry & Pit Exit FIA blend lines
    AppendTiledStrip(
        OutMarkings, 6670.0, 6810.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 88.0; },
        EvalSurface);
    AppendTiledStrip(
        OutMarkings, 380.0, 560.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 88.0; },
        EvalSurface);

    // Painted FIA track-limit outer bands at Raidillon crest, Pouhon exit & Blanchimont
    struct FTrackLimitSpan { double StartM, EndM; int32 Side; };
    static constexpr FTrackLimitSpan LimitSpans[] = {
        {  965.0, 1065.0, -1 }, // Raidillon crest outer track-limit band
        { 3855.0, 3985.0, +1 }, // Pouhon double-left outer track-limit band
        { 6115.0, 6235.0, +1 }, // Blanchimont outer track-limit band
    };
    for (const FTrackLimitSpan& Sp : LimitSpans)
    {
        AppendTrackLimitBand(OutMarkings, Sp.StartM, Sp.EndM, Sp.Side, 158.0, EvalHalfW, EvalSurface);
    }

    // F1 Pit Lane fast/working-lane boundary, 20 Pit-Box stop markers & "80" speed stencils
    AppendPitBoxMarkersAlongSurvey(
        OutMarkings, 6835.0, 20, 14.5, 1030.0, 740.0,
        6820.0, 7140.0, 6825.0, 145.0, Survey,
        [&Survey](int32 Row, double LatCm, double ZOffCm) { return SpaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm); });
}

// ============================================================================
// 3. Suzuka GP — DRS (Main Straight), Safety Car 1/2, Pit Entry/Exit Blend Lines,
//    Track-Limit Bands (Degner/Spoon/130R), Pit Working Lane & Stop Boxes
// ============================================================================
void BuildSuzukaFiaMarkings(const FTourCircuitSurvey& Survey, FBatch& OutMarkings)
{
    const double LenM = Survey.LengthCm * 0.01;
    auto WrapM = [LenM](double M) -> double
    {
        double R = FMath::Fmod(M, LenM);
        if (R < 0.0) R += LenM;
        return R;
    };
    auto EvalHalfW = [&](double StM) -> double
    {
        return Survey.Width(Survey.SampleIndex(WrapM(StM) * 100.0));
    };
    auto EvalSurface = [&](double StM, double LatCm, double ZLiftCm) -> FVector
    {
        const int32 Row = Survey.SampleIndex(WrapM(StM) * 100.0);
        return SuzukaRoadOffsetSurface(Survey, Row, LatCm, ZLiftCm);
    };

    // Official Suzuka DRS detection (Casio entry) & activation (Main Straight)
    static constexpr double DrsStationsM[] = { 5160.0, 5660.0 };
    for (double StM : DrsStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::DrsTransverseLenCm,
            EFiaTarmacMarkingTile::DrsZone, 0.92f, EvalHalfW, EvalSurface);
    }

    // FIA Safety Car lines (Casio Triangle pit entry & T1 pit exit)
    static constexpr double SafetyCarStationsM[] = { 5480.0, 290.0 };
    for (double StM : SafetyCarStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::SafetyCarTransverseLenCm,
            EFiaTarmacMarkingTile::SafetyCar, 0.94f, EvalHalfW, EvalSurface);
    }

    // Pit Entry & Pit Exit FIA blend lines
    AppendTiledStrip(
        OutMarkings, 5420.0, 5560.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 88.0; },
        EvalSurface);
    AppendTiledStrip(
        OutMarkings, 210.0, 385.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 88.0; },
        EvalSurface);

    // Painted FIA track-limit outer bands at Degner 2, Spoon exit & 130R exit
    struct FTrackLimitSpan { double StartM, EndM; int32 Side; };
    static constexpr FTrackLimitSpan LimitSpans[] = {
        { 2165.0, 2245.0, -1 }, // Degner 2 outer track-limit band
        { 3810.0, 3920.0, +1 }, // Spoon exit onto back straight
        { 4945.0, 5055.0, +1 }, // 130R high-speed exit track-limit band
    };
    for (const FTrackLimitSpan& Sp : LimitSpans)
    {
        AppendTrackLimitBand(OutMarkings, Sp.StartM, Sp.EndM, Sp.Side, 158.0, EvalHalfW, EvalSurface);
    }

    // Suzuka Pit Lane fast/working-lane boundary, 20 Pit-Box stop markers & "80" speed stencils
    AppendPitBoxMarkersAlongSurvey(
        OutMarkings, 5605.0, 20, 18.0, 1060.0, 760.0,
        5585.0, 5985.0, 5590.0, 205.0, Survey,
        [&Survey](int32 Row, double LatCm, double ZOffCm) { return SuzukaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm); });
}

// ============================================================================
// 4. Monza GP — DRS (Main Straight & Serraglio->Ascari), Safety Car 1/2, Pit Blend,
//    Monza T1 Rettifilo Escape-Road Slalom Lane Markings, Track-Limit Bands & Pit Lane
// ============================================================================
void BuildMonzaFiaMarkings(const FTourCircuitSurvey& Survey, FBatch& OutMarkings)
{
    const double LenM = Survey.LengthCm * 0.01;
    auto WrapM = [LenM](double M) -> double
    {
        double R = FMath::Fmod(M, LenM);
        if (R < 0.0) R += LenM;
        return R;
    };
    auto EvalHalfW = [&](double StM) -> double
    {
        return Survey.Width(Survey.SampleIndex(WrapM(StM) * 100.0));
    };
    auto EvalSurface = [&](double StM, double LatCm, double ZLiftCm) -> FVector
    {
        const int32 Row = Survey.SampleIndex(WrapM(StM) * 100.0);
        return MonzaRoadOffsetSurface(Survey, Row, LatCm, ZLiftCm);
    };

    // Official Monza DRS detection & activation zones (Main Straight & Serraglio->Ascari)
    static constexpr double DrsStationsM[] = { 2350.0, 2650.0, 5120.0, 5520.0 };
    for (double StM : DrsStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::DrsTransverseLenCm,
            EFiaTarmacMarkingTile::DrsZone, 0.92f, EvalHalfW, EvalSurface);
    }

    // FIA Safety Car lines (Parabolica pit entry & Rettifilo pit exit)
    static constexpr double SafetyCarStationsM[] = { 5340.0, 275.0 };
    for (double StM : SafetyCarStationsM)
    {
        AppendFullWidthTransverseLine(
            OutMarkings, StM, FiaMarkingMetrics::SafetyCarTransverseLenCm,
            EFiaTarmacMarkingTile::SafetyCar, 0.94f, EvalHalfW, EvalSurface);
    }

    // Pit Entry & Pit Exit FIA blend lines
    AppendTiledStrip(
        OutMarkings, 5290.0, 5440.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 88.0; },
        EvalSurface);
    AppendTiledStrip(
        OutMarkings, 210.0, 395.0, FiaMarkingMetrics::PitBlendTileRepeatM,
        FiaMarkingMetrics::PitBlendWidthCm, FiaMarkingMetrics::RoadZLiftCm,
        EFiaTarmacMarkingTile::PitBlendLine, 0.92f, false,
        [&](double StM) -> double { return EvalHalfW(StM) - 88.0; },
        EvalSurface);

    // Iconic Monza T1 Rettifilo Escape-Road Slalom Lane Markings (outer left asphalt runoff, S = 485..590 m)
    AppendTiledStrip(
        OutMarkings, 485.0, 588.0, FiaMarkingMetrics::MonzaSlalomRepeatM,
        FiaMarkingMetrics::MonzaSlalomWidthCm, 1.40,
        EFiaTarmacMarkingTile::MonzaSlalom, 0.94f, false,
        [&](double StM) -> double
        {
            // Sweep smoothly into the left paved escape runoff lane beside the T1 chicane and rejoin past T2
            const double T = FMath::Clamp((StM - 485.0) / (588.0 - 485.0), 0.0, 1.0);
            const double SlalomArc = FMath::Sin(T * UE_DOUBLE_PI);
            return -(EvalHalfW(StM) + 285.0 + 360.0 * SlalomArc);
        },
        EvalSurface);

    // Painted FIA track-limit outer bands at Prima Variante, Ascari exit & Parabolica exit
    struct FTrackLimitSpan { double StartM, EndM; int32 Side; };
    static constexpr FTrackLimitSpan LimitSpans[] = {
        { 1765.0, 1855.0, +1 }, // Della Roggia exit outer track-limit band
        { 3745.0, 3865.0, -1 }, // Variante Ascari exit outer track-limit band
        { 5025.0, 5145.0, -1 }, // Curva Alboreto (Parabolica) outer track-limit band
    };
    for (const FTrackLimitSpan& Sp : LimitSpans)
    {
        AppendTrackLimitBand(OutMarkings, Sp.StartM, Sp.EndM, Sp.Side, 158.0, EvalHalfW, EvalSurface);
    }

    // Monza Pit Lane fast/working-lane boundary, 20 Pit-Box stop markers & "80" speed stencils
    AppendPitBoxMarkersAlongSurvey(
        OutMarkings, 5580.0, 20, 18.0, 1060.0, 760.0,
        5550.0, 5960.0, 5560.0, 210.0, Survey,
        [&Survey](int32 Row, double LatCm, double ZOffCm) { return MonzaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm); });
}

} // namespace TourCircuit
