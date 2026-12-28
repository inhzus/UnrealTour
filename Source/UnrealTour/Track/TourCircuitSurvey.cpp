#include "TourCircuitSurvey.h"
#include "Algo/BinarySearch.h"

namespace TourCircuit
{
namespace
{
    inline void ComputeRoadFrame(const FVector& Fwd3D, double CamberRad, FVector& OutRight, FVector& OutUp)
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
}

bool FElevationFallbackGrid::SampleHeightM(double WorldXCm, double WorldYCm, double& OutHeightM) const
{
    if (!IsValid() || !BoundsCm.IsInsideOrOn(FVector2D(WorldXCm, WorldYCm)))
        return false;

    const double Fx = FMath::Clamp((WorldXCm - BoundsCm.Min.X) / CellCm, 0.0, double(NX - 1));
    const double Fy = FMath::Clamp((WorldYCm - BoundsCm.Min.Y) / CellCm, 0.0, double(NY - 1));
    const int32 X0 = FMath::Clamp(FMath::FloorToInt(Fx), 0, NX - 2);
    const int32 Y0 = FMath::Clamp(FMath::FloorToInt(Fy), 0, NY - 2);
    const double Tx = Fx - X0;
    const double Ty = Fy - Y0;

    const float H00 = HeightsCm[Y0 * NX + X0];
    const float H10 = HeightsCm[Y0 * NX + X0 + 1];
    const float H01 = HeightsCm[(Y0 + 1) * NX + X0];
    const float H11 = HeightsCm[(Y0 + 1) * NX + X0 + 1];
    if (!FMath::IsFinite(H00) || !FMath::IsFinite(H10) || !FMath::IsFinite(H01) || !FMath::IsFinite(H11))
        return false;

    const double H0 = FMath::Lerp(double(H00), double(H10), Tx);
    const double H1 = FMath::Lerp(double(H01), double(H11), Tx);
    OutHeightM = FMath::Lerp(H0, H1, Ty) * 0.01;
    return true;
}

void FTourCircuitSurvey::BuildFromRows(const TArray<FSurveyRow3D>& Rows, const TArray<FBendSpec>& InBends)
{
    const int32 N = Rows.Num();
    Line.Reset();
    StationsCm.Reset();
    HalfWidthsCm.Reset();
    LeftWallsCm.Reset();
    RightWallsCm.Reset();
    CamberRad.Reset();
    Grade.Reset();
    VerticalCurvInvM.Reset();
    Bends = InBends;
    LengthCm = 0.0;
    BoundsCm = FBox(ForceInit);
    MinZCm = 0.0;
    MaxZCm = 0.0;
    if (N < 3) return;

    Line.Reserve(N);
    HalfWidthsCm.Reserve(N);
    LeftWallsCm.Reserve(N);
    RightWallsCm.Reserve(N);
    CamberRad.Reserve(N);
    StationsCm.Reserve(N + 1);

    MinZCm = TNumericLimits<double>::Max();
    MaxZCm = -TNumericLimits<double>::Max();
    double WidthSum = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const FSurveyRow3D& R = Rows[I];
        const FVector P(R.X, R.Y, R.Z);
        Line.Add(P);
        HalfWidthsCm.Add(R.HalfWidth);
        LeftWallsCm.Add(R.LeftWall);
        RightWallsCm.Add(R.RightWall);
        CamberRad.Add(R.CamberRad);
        BoundsCm += P;
        MinZCm = FMath::Min(MinZCm, R.Z);
        MaxZCm = FMath::Max(MaxZCm, R.Z);
        WidthSum += R.HalfWidth;
    }
    NominalHalfWidthCm = WidthSum / double(N);

    StationsCm.Add(0.0);
    for (int32 I = 0; I < N; ++I)
    {
        const FVector& A = Line[I];
        const FVector& B = Line[(I + 1) % N];
        LengthCm += FVector::Dist2D(A, B);
        StationsCm.Add(LengthCm);
    }
    SpacingCm = LengthCm / double(N);

    Grade.SetNumZeroed(N);
    for (int32 I = 0; I < N; ++I)
    {
        const int32 Prev = (I - 1 + N) % N;
        const int32 Next = (I + 1) % N;
        const double Ds2D = FVector::Dist2D(Line[Prev], Line[I]) + FVector::Dist2D(Line[I], Line[Next]);
        Grade[I] = Ds2D > 1.e-3 ? (Line[Next].Z - Line[Prev].Z) / Ds2D : 0.0;
    }

    VerticalCurvInvM.SetNumZeroed(N);
    const int32 CurvSpan = FMath::Clamp(N / 700, 1, 4);
    const double CurvDenomM = 2.0 * CurvSpan * SpacingCm * 0.01;
    if (CurvDenomM > 1.e-3)
    {
        for (int32 I = 0; I < N; ++I)
        {
            const double ThetaPrev = FMath::Atan(Grade[(I - CurvSpan + N) % N]);
            const double ThetaNext = FMath::Atan(Grade[(I + CurvSpan) % N]);
            VerticalCurvInvM[I] = (ThetaNext - ThetaPrev) / CurvDenomM;
        }
    }

    StartLineTransform = TransformAtStationCm(0.0, 0.0, 0.0);
}

FVector FTourCircuitSurvey::Along(int32 I) const
{
    if (Line.Num() < 2) return FVector(1.0, 0.0, 0.0);
    return (At(I + 1) - At(I - 1)).GetSafeNormal();
}

FVector FTourCircuitSurvey::Along2D(int32 I) const
{
    if (Line.Num() < 2) return FVector(1.0, 0.0, 0.0);
    return (At(I + 1) - At(I - 1)).GetSafeNormal2D();
}

FVector FTourCircuitSurvey::Right(int32 I) const
{
    FVector R, U;
    ComputeRoadFrame(Along(I), CamberAt(I), R, U);
    return R;
}

FVector FTourCircuitSurvey::RoadUp(int32 I) const
{
    FVector R, U;
    ComputeRoadFrame(Along(I), CamberAt(I), R, U);
    return U;
}

FVector FTourCircuitSurvey::Offset(int32 I, double LateralCm, double NormalUpCm) const
{
    FVector R, U;
    ComputeRoadFrame(Along(I), CamberAt(I), R, U);
    return At(I) + R * LateralCm + U * NormalUpCm;
}

double FTourCircuitSurvey::WrapStationCm(double DistanceCm) const
{
    if (LengthCm <= 1.e-6) return 0.0;
    const double D = FMath::Fmod(FMath::Fmod(DistanceCm, LengthCm) + LengthCm, LengthCm);
    return D >= LengthCm ? 0.0 : D;
}

int32 FTourCircuitSurvey::SampleIndex(double DistanceCm) const
{
    const int32 N = Line.Num();
    if (N == 0 || SpacingCm <= 1.e-6) return 0;
    const double Wrapped = WrapStationCm(DistanceCm);
    if (StationsCm.Num() == N + 1)
    {
        return FMath::Clamp(Algo::UpperBound(StationsCm, Wrapped) - 1, 0, N - 1);
    }
    return WrapIndex(FMath::RoundToInt(Wrapped / SpacingCm));
}

double FTourCircuitSurvey::ElevationAtStationCm(double DistanceCm) const
{
    const int32 N = Line.Num();
    if (N == 0) return 0.0;
    if (N == 1 || StationsCm.Num() != N + 1 || LengthCm <= 1.e-6) return Line[0].Z;
    const double D = WrapStationCm(DistanceCm);
    const int32 I = FMath::Clamp(Algo::UpperBound(StationsCm, D) - 1, 0, N - 1);
    const double Span = FMath::Max(1.e-6, StationsCm[I + 1] - StationsCm[I]);
    const double Alpha = FMath::Clamp((D - StationsCm[I]) / Span, 0.0, 1.0);
    return FMath::Lerp(Line[I].Z, Line[(I + 1) % N].Z, Alpha);
}

double FTourCircuitSurvey::GradeAtStationCm(double DistanceCm) const
{
    const int32 N = Grade.Num();
    if (N == 0) return 0.0;
    if (N == 1 || StationsCm.Num() != N + 1 || LengthCm <= 1.e-6) return Grade[0];
    const double D = WrapStationCm(DistanceCm);
    const int32 I = FMath::Clamp(Algo::UpperBound(StationsCm, D) - 1, 0, N - 1);
    const double Span = FMath::Max(1.e-6, StationsCm[I + 1] - StationsCm[I]);
    const double Alpha = FMath::Clamp((D - StationsCm[I]) / Span, 0.0, 1.0);
    return FMath::Lerp(Grade[I], Grade[(I + 1) % N], Alpha);
}

double FTourCircuitSurvey::CamberAtStationCm(double DistanceCm) const
{
    const int32 N = CamberRad.Num();
    if (N == 0) return 0.0;
    if (N == 1 || StationsCm.Num() != N + 1 || LengthCm <= 1.e-6) return CamberRad[0];
    const double D = WrapStationCm(DistanceCm);
    const int32 I = FMath::Clamp(Algo::UpperBound(StationsCm, D) - 1, 0, N - 1);
    const double Span = FMath::Max(1.e-6, StationsCm[I + 1] - StationsCm[I]);
    const double Alpha = FMath::Clamp((D - StationsCm[I]) / Span, 0.0, 1.0);
    return FMath::Lerp(CamberRad[I], CamberRad[(I + 1) % N], Alpha);
}

double FTourCircuitSurvey::HalfWidthAtStationCm(double DistanceCm) const
{
    const int32 N = HalfWidthsCm.Num();
    if (N == 0) return NominalHalfWidthCm;
    if (N == 1 || StationsCm.Num() != N + 1 || LengthCm <= 1.e-6) return HalfWidthsCm[0];
    const double D = WrapStationCm(DistanceCm);
    const int32 I = FMath::Clamp(Algo::UpperBound(StationsCm, D) - 1, 0, N - 1);
    const double Span = FMath::Max(1.e-6, StationsCm[I + 1] - StationsCm[I]);
    const double Alpha = FMath::Clamp((D - StationsCm[I]) / Span, 0.0, 1.0);
    return FMath::Lerp(HalfWidthsCm[I], HalfWidthsCm[(I + 1) % N], Alpha);
}

double FTourCircuitSurvey::RoadCrownAtStationCm(double DistanceCm, double LateralCm) const
{
    const double HalfW = HalfWidthAtStationCm(DistanceCm);
    const double Camber = CamberAtStationCm(DistanceCm);
    const double Norm = HalfW > 1.e-3 ? FMath::Abs(LateralCm) / HalfW : 1.0;
    return RoadCrownCm(Norm, Camber);
}

FStartingGridBox FTourCircuitSurvey::GetStartingGridBox(int32 SlotIndex) const
{
    const int32 ClampedSlot = FMath::Max(0, SlotIndex);
    const int32 SideSign = ((ClampedSlot % 2) == 0) ? StartingGrid.PoleSide : -StartingGrid.PoleSide;
    FStartingGridBox Box;
    Box.SlotIndex = ClampedSlot;
    Box.FrontLineStationCm = StartingGrid.FirstBoxStationCm - double(ClampedSlot) * StartingGrid.LongitudinalStepCm;
    Box.LateralOffsetCm = double(SideSign) * StartingGrid.LateralOffsetCm;
    Box.WidthCm = StartingGrid.BoxWidthCm;
    Box.LineThicknessCm = StartingGrid.LineThicknessCm;
    Box.SideArmLengthCm = StartingGrid.SideArmLengthCm;
    Box.FrontClearanceCm = StartingGrid.FrontClearanceCm;
    return Box;
}

double FTourCircuitSurvey::ComputeGridSlotOriginStationCm(int32 SlotIndex, double VehicleFrontNoseCm) const
{
    const FStartingGridBox Box = GetStartingGridBox(SlotIndex);
    return Box.FrontLineStationCm - FMath::Max(0.0, VehicleFrontNoseCm) - Box.FrontClearanceCm;
}

FTransform FTourCircuitSurvey::ComputeGridBoxFrontFrame(int32 SlotIndex, double ExtraUpCm) const
{
    const FStartingGridBox Box = GetStartingGridBox(SlotIndex);
    const double CrownCm = RoadCrownAtStationCm(Box.FrontLineStationCm, Box.LateralOffsetCm);
    return TransformAtStationCm(Box.FrontLineStationCm, Box.LateralOffsetCm, CrownCm + ExtraUpCm);
}

FTransform FTourCircuitSurvey::ComputeGridSlotTransform(int32 SlotIndex, double VehicleFrontNoseCm, double NormalUpCm) const
{
    const FStartingGridBox Box = GetStartingGridBox(SlotIndex);
    const double OriginStationCm = ComputeGridSlotOriginStationCm(SlotIndex, VehicleFrontNoseCm);
    const double CrownCm = RoadCrownAtStationCm(OriginStationCm, Box.LateralOffsetCm);
    return TransformAtStationCm(OriginStationCm, Box.LateralOffsetCm, CrownCm + NormalUpCm);
}

FTransform FTourCircuitSurvey::TransformAtStationCm(double DistanceCm, double LateralCm, double NormalUpCm) const
{
    const int32 N = Line.Num();
    if (N < 3 || StationsCm.Num() != N + 1 || LengthCm <= 1.e-6)
        return FTransform(FRotator::ZeroRotator, FVector(DistanceCm, LateralCm, NormalUpCm));

    auto PointAt = [&](double S) -> FVector
    {
        const double D = WrapStationCm(S);
        const int32 I = FMath::Clamp(Algo::UpperBound(StationsCm, D) - 1, 0, N - 1);
        const double Span = FMath::Max(1.e-6, StationsCm[I + 1] - StationsCm[I]);
        const double Alpha = FMath::Clamp((D - StationsCm[I]) / Span, 0.0, 1.0);
        return FMath::Lerp(Line[I], Line[(I + 1) % N], Alpha);
    };

    const FVector Center = PointAt(DistanceCm);
    const FVector Ahead = PointAt(DistanceCm + 250.0);
    const FVector Behind = PointAt(DistanceCm - 250.0);
    const FVector Fwd3D = (Ahead - Behind).GetSafeNormal();
    const double Camber = CamberAtStationCm(DistanceCm);

    FVector Right3D, Up3D;
    ComputeRoadFrame(Fwd3D, Camber, Right3D, Up3D);

    const FVector WorldPos = Center + Right3D * LateralCm + Up3D * NormalUpCm;
    const FRotator WorldRot = FRotationMatrix::MakeFromXZ(Fwd3D, Up3D).Rotator();
    return FTransform(WorldRot, WorldPos);
}

double FTourCircuitSurvey::FallbackHeightM(double WorldXCm, double WorldYCm, bool& bOutCovered) const
{
    if (bHasFlatFallbackGround)
    {
        bOutCovered = GroundFallbackBoundsCm.bIsValid &&
            GroundFallbackBoundsCm.IsInsideOrOn(FVector2D(WorldXCm, WorldYCm));
        return bOutCovered ? (FieldHeightCm * 0.01) : -10000.0;
    }

    double GridHeightM = 0.0;
    if (ElevationFallback.SampleHeightM(WorldXCm, WorldYCm, GridHeightM))
    {
        bOutCovered = true;
        return GridHeightM;
    }

    bOutCovered = false;
    return (MinZCm - OutOfWorldDropMarginCm) * 0.01 - 100.0;
}

double FTourCircuitSurvey::KerbEnvelopeAt(double StationCm, double SignedLateralCm, double HalfWidthCm) const
{
    const double KerbW = KerbStyle.WidthCm;
    const double Across = FMath::Abs(SignedLateralCm) - HalfWidthCm;
    if (Across <= 0.0 || Across >= KerbW) return 0.0;

    const bool bPeriodic = LengthCm > 1.e-6;
    const double BaseStation = bPeriodic ? WrapStationCm(StationCm) : StationCm;
    const double Shifts[3] = { bPeriodic ? -LengthCm : 0.0, 0.0, bPeriodic ? LengthCm : 0.0 };
    const int32 NumShifts = bPeriodic ? 3 : 1;

    double Best = 0.0;
    for (const FBendSpec& Bend : Bends)
    {
        const bool bInside = SignedLateralCm * Bend.SignedAngleRad > 0.0;
        if (bInside && !Bend.bHasInnerKerb) continue;
        if (!bInside && !Bend.bHasOuterKerb) continue;
        const double Start = bInside ? Bend.EntryCm + 600.0 : (Bend.EntryCm + Bend.ExitCm) * 0.5 + 500.0;
        const double End = bInside ? Bend.ExitCm - 600.0 : Bend.ExitCm + 1650.0;
        const double Blend = bInside ? 650.0 : 800.0;
        for (int32 K = 0; K < NumShifts; ++K)
        {
            const double S = BaseStation + Shifts[K];
            if (S > Start - Blend && S < End + Blend)
            {
                const double Env = FMath::SmoothStep(Start - Blend, Start, S) *
                    (1.0 - FMath::SmoothStep(End, End + Blend, S));
                Best = FMath::Max(Best, Env);
            }
        }
    }
    return Best;
}

double FTourCircuitSurvey::KerbRumbleAt(double StationCm, double SignedLateralCm, double HalfWidthCm) const
{
    const double Env = KerbEnvelopeAt(StationCm, SignedLateralCm, HalfWidthCm);
    if (Env <= 0.0) return 0.0;
    const double Across = FMath::Abs(SignedLateralCm) - HalfWidthCm;
    return Env * FMath::Sin(UE_DOUBLE_PI * Across / KerbStyle.WidthCm);
}

bool FTourCircuitSurvey::ProjectOnCircuit(const FVector& PositionCm, double& OutPhaseRad, double* OutStationCm) const
{
    const int32 N = Line.Num();
    if (N < 3)
    {
        OutPhaseRad = 0.0;
        if (OutStationCm) *OutStationCm = 0.0;
        return false;
    }

    const FVector2D Query2D(PositionCm.X, PositionCm.Y);
    const double WzSq = HasElevationVariation() ? (ProjectGlobalZWeight * ProjectGlobalZWeight) : 0.0;
    int32 Closest = 0;
    const double Dz0 = PositionCm.Z - Line[0].Z;
    double BestScore = FVector2D::DistSquared(Query2D, FVector2D(Line[0].X, Line[0].Y)) + WzSq * Dz0 * Dz0;
    for (int32 I = 1; I < N; ++I)
    {
        const double Dz = PositionCm.Z - Line[I].Z;
        const double Score = FVector2D::DistSquared(Query2D, FVector2D(Line[I].X, Line[I].Y)) + WzSq * Dz * Dz;
        if (Score < BestScore)
        {
            Closest = I;
            BestScore = Score;
        }
    }
    double BestXY = TNumericLimits<double>::Max();
    double Sample = double(Closest);
    int32 BestEdge = Closest;
    // Refine pure 2D XY closest point strictly on adjacent segments around the Z-selected deck sample.
    for (int32 Offset = -2; Offset <= 1; ++Offset)
    {
        const int32 I = Closest + Offset;
        const FVector A3 = At(I);
        const FVector B3 = At(I + 1);
        const FVector2D A(A3.X, A3.Y);
        const FVector2D Segment(B3.X - A3.X, B3.Y - A3.Y);
        const double SegSq = Segment.SizeSquared();
        if (SegSq <= 1.e-6) continue;
        const FVector2D Delta = Query2D - A;
        const double T = FMath::Clamp((Delta | Segment) / SegSq, 0.0, 1.0);
        const double Dxy = (Delta - Segment * T).SizeSquared();
        if (Dxy < BestXY)
        {
            BestXY = Dxy;
            Sample = double(I) + T;
            BestEdge = WrapIndex(I);
        }
    }
    OutPhaseRad = Sample * (2.0 * UE_DOUBLE_PI) / double(N);
    if (OutStationCm)
    {
        const double Wrapped = FMath::Fmod(FMath::Fmod(Sample, double(N)) + double(N), double(N));
        *OutStationCm = Wrapped * SpacingCm;
    }
    return BestXY < FMath::Square(Width(BestEdge));
}

float FTourCircuitSurvey::QueryOverheadRainOcclusion(const FVector& WorldPosCm, double StationM) const
{
    if (!FMath::IsFinite(WorldPosCm.X) || !FMath::IsFinite(WorldPosCm.Y) || !FMath::IsFinite(WorldPosCm.Z))
    {
        return 0.0f;
    }

    const FVector2D PosXY(WorldPosCm.X, WorldPosCm.Y);
    float MaxOcclusion = 0.0f;

    // 1. Drivable 3D Figure-8 Crossover (e.g., Suzuka overpass bridge deck ONLY — never the 95 m approach
    //    and strictly zero when on or above the upper overpass deck Z >= OverpassSoffitZCm).
    if (Crossover.bActive && WorldPosCm.Z < Crossover.OverpassSoffitZCm
        && Crossover.AabbCm.bIsValid && Crossover.AabbCm.IsInsideOrOn(PosXY))
    {
        if (Line.Num() >= 3 && LengthCm > 1.e-3 && Crossover.OverpassEndM > Crossover.OverpassStartM)
        {
            // Project 2D XY onto the solid overpass deck segments [OverpassStartM, OverpassEndM].
            const int32 N = Line.Num();
            const int32 StartIdx = SampleIndex(Crossover.OverpassStartM * 100.0);
            const int32 EndIdx = SampleIndex(Crossover.OverpassEndM * 100.0);
            const int32 SpanCount = ((EndIdx - StartIdx + N) % N) + 1;

            double BestDistSq = TNumericLimits<double>::Max();
            double BestHalfWidthCm = NominalHalfWidthCm;
            for (int32 Step = 0; Step < SpanCount; ++Step)
            {
                const int32 I = WrapIndex(StartIdx + Step);
                const FVector A3 = At(I);
                const FVector B3 = At(I + 1);
                const FVector2D A(A3.X, A3.Y);
                const FVector2D Seg(B3.X - A3.X, B3.Y - A3.Y);
                const double SegSq = Seg.SizeSquared();
                double T = 0.0;
                if (SegSq > 1.e-6)
                {
                    T = FMath::Clamp(((PosXY - A) | Seg) / SegSq, 0.0, 1.0);
                }
                const double DistSq = (PosXY - (A + Seg * T)).SizeSquared();
                if (DistSq < BestDistSq)
                {
                    BestDistSq = DistSq;
                    BestHalfWidthCm = FMath::Lerp(Width(I), Width(I + 1), T);
                }
            }

            // Physical solid bridge deck + concrete parapet overhang (~2.5 m beyond white line)
            // plus a 1.5 m rain drip-line feather at the deck edge.
            constexpr double BridgeParapetMarginCm = 250.0;
            constexpr double DripLineFeatherCm     = 150.0;
            const double DeckHalfWidthCm = BestHalfWidthCm + BridgeParapetMarginCm;
            const double DistCm = FMath::Sqrt(BestDistSq);
            if (DistCm <= DeckHalfWidthCm)
            {
                MaxOcclusion = 1.0f;
            }
            else if (DistCm < DeckHalfWidthCm + DripLineFeatherCm)
            {
                const float Alpha = static_cast<float>((DistCm - DeckHalfWidthCm) / DripLineFeatherCm);
                const float Smooth = Alpha * Alpha * (3.0f - 2.0f * Alpha);
                MaxOcclusion = FMath::Max(MaxOcclusion, 1.0f - Smooth);
            }
        }
        else
        {
            // Minimal synthetic survey fixture without Line[] samples: rely directly on 3D Aabb + SoffitZ.
            MaxOcclusion = 1.0f;
        }
    }

    // 2. Non-drivable Overhead Structures (e.g., Monza historic Sopraelevata viaduct).
    //    Strictly decoupled from AcousticZones / open ConcretePitWall.
    const double LengthM = LengthCm * 0.01;
    for (const FOverheadStructureZone& Zone : OverheadStructures)
    {
        if (WorldPosCm.Z >= Zone.SoffitZCm)
        {
            continue;
        }
        if (Zone.AabbCm.IsValid)
        {
            if (WorldPosCm.X < Zone.AabbCm.Min.X || WorldPosCm.X > Zone.AabbCm.Max.X
                || WorldPosCm.Y < Zone.AabbCm.Min.Y || WorldPosCm.Y > Zone.AabbCm.Max.Y)
            {
                continue;
            }
        }

        float ZoneOccl = 1.0f;
        if (StationM >= 0.0 && Zone.EndM > Zone.StartM)
        {
            constexpr double StationFeatherM = 2.0;
            double S = StationM;
            if (LengthM > 1.0)
            {
                S = FMath::Fmod(FMath::Fmod(S, LengthM) + LengthM, LengthM);
            }
            double DistOutsideM = 0.0;
            if (S < Zone.StartM)
            {
                DistOutsideM = Zone.StartM - S;
                if (LengthM > 1.0)
                {
                    DistOutsideM = FMath::Min(DistOutsideM, (S + LengthM) - Zone.EndM);
                }
            }
            else if (S > Zone.EndM)
            {
                DistOutsideM = S - Zone.EndM;
                if (LengthM > 1.0)
                {
                    DistOutsideM = FMath::Min(DistOutsideM, Zone.StartM - (S - LengthM));
                }
            }

            if (DistOutsideM >= StationFeatherM)
            {
                ZoneOccl = 0.0f;
            }
            else if (DistOutsideM > 0.0)
            {
                const float Alpha = static_cast<float>(DistOutsideM / StationFeatherM);
                const float Smooth = Alpha * Alpha * (3.0f - 2.0f * Alpha);
                ZoneOccl = 1.0f - Smooth;
            }
        }

        MaxOcclusion = FMath::Max(MaxOcclusion, ZoneOccl);
    }

    return FMath::Clamp(MaxOcclusion, 0.0f, 1.0f);
}
}
