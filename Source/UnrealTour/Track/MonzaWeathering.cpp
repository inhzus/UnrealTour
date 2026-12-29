#include "MonzaWeathering.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaSurveyMeta.h"

namespace TourCircuit
{
namespace
{
void AppendMonzaDecalQuad(FBatch& Batch,
                          const FVector& P00, const FVector& P10, const FVector& P11, const FVector& P01,
                          double U0, double U1, double V0, double V1,
                          double TypeId, double Param, const FLinearColor& Tint, float Alpha)
{
    const int32 First = Batch.Points.Num();
    FVector N = ((P01 - P00) ^ (P10 - P00)).GetSafeNormal();
    if (N.IsNearlyZero()) N = FVector::UpVector;
    const FVector T = (P10 - P00).GetSafeNormal();
    FColor Col = Tint.ToFColor(false);
    Col.A = uint8(FMath::Clamp(FMath::RoundToInt(Alpha * 255.0f), 0, 255));

    if (N.Z < 0.0)
    {
        N = -N;
        Batch.Points.Append({P00, P10, P11, P01});
        Batch.Indices.Append({First, First + 1, First + 2, First, First + 2, First + 3});
        const FVector2D UVs[4] = {{U0, V0}, {U1, V0}, {U1, V1}, {U0, V1}};
        for (int32 K = 0; K < 4; ++K)
        {
            Batch.Normals.Add(N);
            Batch.Tangents.Emplace(T.IsNearlyZero() ? FVector::ForwardVector : T, false);
            Batch.Colors.Add(Col);
            Batch.UVs.Add(UVs[K]);
            Batch.UV1.Emplace(TypeId, Param);
        }
    }
    else
    {
        Batch.Points.Append({P00, P01, P11, P10});
        Batch.Indices.Append({First, First + 1, First + 2, First, First + 2, First + 3});
        const FVector2D UVs[4] = {{U0, V0}, {U0, V1}, {U1, V1}, {U1, V0}};
        for (int32 K = 0; K < 4; ++K)
        {
            Batch.Normals.Add(N);
            Batch.Tangents.Emplace(T.IsNearlyZero() ? FVector::ForwardVector : T, false);
            Batch.Colors.Add(Col);
            Batch.UVs.Add(UVs[K]);
            Batch.UV1.Emplace(TypeId, Param);
        }
    }
}

void AppendMonzaSplineStrip(FBatch& Batch, const FTourCircuitSurvey& Survey,
                            double StartM, double EndM,
                            double LatLeftCm, double LatRightCm,
                            double ExtraUpCm, double TypeId, double Param,
                            const FLinearColor& Tint, float Alpha,
                            bool bOffsetFromEdge = false, int32 EdgeSide = 0,
                            bool bConformKerb = false)
{
    const int32 N = Survey.NumSamples();
    if (N < 3 || EndM <= StartM) return;

    const int32 S0 = Survey.SampleIndex(StartM * 100.0);
    const int32 Steps = FMath::Max(1, FMath::RoundToInt((EndM - StartM) / (Survey.SpacingCm * 0.01)));
    const double InvSteps = 1.0 / double(Steps);

    for (int32 K = 0; K < Steps; ++K)
    {
        const int32 I = Survey.WrapIndex(S0 + K);
        const int32 J = Survey.WrapIndex(I + 1);
        const double U0 = double(K) * InvSteps;
        const double U1 = double(K + 1) * InvSteps;

        auto EvalLat = [&](int32 Row, double Lat) -> double
        {
            if (!bOffsetFromEdge) return Lat;
            return double(EdgeSide) * (Survey.Width(Row) + Lat);
        };
        auto EvalKerbUp = [&](double Lat) -> double
        {
            if (!bConformKerb) return ExtraUpCm;
            return MonzaKerbBaseProfileCm(FMath::Abs(Lat)) + ExtraUpCm;
        };

        const FVector P00 = MonzaRoadOffsetSurface(Survey, I, EvalLat(I, LatLeftCm),  EvalKerbUp(LatLeftCm));
        const FVector P01 = MonzaRoadOffsetSurface(Survey, I, EvalLat(I, LatRightCm), EvalKerbUp(LatRightCm));
        const FVector P10 = MonzaRoadOffsetSurface(Survey, J, EvalLat(J, LatLeftCm),  EvalKerbUp(LatLeftCm));
        const FVector P11 = MonzaRoadOffsetSurface(Survey, J, EvalLat(J, LatRightCm), EvalKerbUp(LatRightCm));

        if (EdgeSide >= 0)
            AppendMonzaDecalQuad(Batch, P00, P10, P11, P01, U0, U1, 0.0, 1.0, TypeId, Param, Tint, Alpha);
        else
            AppendMonzaDecalQuad(Batch, P01, P11, P10, P00, U0, U1, 1.0, 0.0, TypeId, Param, Tint, Alpha);
    }
}
} // namespace

void BuildMonzaWeathering(const FTourCircuitSurvey& Survey, FBatch& OutWeathering)
{
    const FLinearColor RubberTint(0.02f, 0.02f, 0.022f, 1.f);
    const FLinearColor DustTint(0.20f, 0.19f, 0.17f, 1.f);
    const FLinearColor OilTint(0.02f, 0.02f, 0.024f, 1.f);
    const FLinearColor MonzaRed(0.58f, 0.020f, 0.018f, 1.f);
    const FLinearColor MonzaGreen(0.018f, 0.210f, 0.055f, 1.f);

    // 1. Heavy-Braking Lockup Skidmarks (Type 0)
    struct FMonzaBrakingSkid { double StartM, EndM, CenterLatCm, WidthCm; float Alpha; };
    static constexpr FMonzaBrakingSkid BrakingZones[] = {
        { 325.0,  482.0, -330.0, 245.0, 0.66f}, // T1 Rettifilo (heaviest 340->65 kph braking zone!)
        { 355.0,  478.0, -135.0, 215.0, 0.42f}, // T1 inside slipstream overtake lockup line
        {1555.0, 1700.0, +315.0, 235.0, 0.60f}, // T4 Roggia heavy braking
        {1580.0, 1695.0, +130.0, 210.0, 0.38f}, // T4 inside overtake line
        {1985.0, 2068.0, -310.0, 225.0, 0.50f}, // T6 Lesmo 1
        {2355.0, 2430.0, -310.0, 225.0, 0.52f}, // T7 Lesmo 2
        {3380.0, 3492.0, +320.0, 235.0, 0.56f}, // T8 Ascari entry
        {4545.0, 4695.0, -340.0, 245.0, 0.62f}, // T11 Parabolica (Alboreto) heavy braking
        {4580.0, 4690.0, -145.0, 215.0, 0.38f}, // T11 inside line
        // Track 1.1 Wave 2: wide multi-trajectory heavy-braking rubber transitions (340->65 kph stops)
        { 310.0,  488.0, -240.0, 365.0, 0.36f}, // T1 Rettifilo wide braking rubber apron
        {1540.0, 1706.0, +230.0, 355.0, 0.32f}, // T4 Roggia wide braking transition
        {3368.0, 3498.0, +235.0, 340.0, 0.30f}, // T8 Ascari wide entry braking transition
        {4530.0, 4702.0, -250.0, 360.0, 0.34f}, // T11 Parabolica wide heavy braking apron
    };
    for (const FMonzaBrakingSkid& Z : BrakingZones)
    {
        AppendMonzaSplineStrip(OutWeathering, Survey, Z.StartM, Z.EndM,
                               Z.CenterLatCm - Z.WidthCm * 0.5, Z.CenterLatCm + Z.WidthCm * 0.5,
                               0.42, 0.0, 1.0, RubberTint, Z.Alpha);
    }

    // 2. Apex Kerb Diagonal Rubber Scuff Marks (Type 1)
    for (const FBendSpec& B : Survey.Bends)
    {
        const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
        const int32 OuterSide = -InnerSide;
        const double EntryM = B.EntryCm * 0.01;
        const double ExitM = B.ExitCm * 0.01;
        const double ApexM = 0.5 * (EntryM + ExitM);
        const double LenM = ExitM - EntryM;
        if (LenM < 22.0) continue;

        if (B.bHasInnerKerb)
        {
            const double InnerStart = FMath::Max(EntryM + 5.0, ApexM - LenM * 0.36);
            const double InnerEnd = FMath::Min(ExitM - 4.0, ApexM + LenM * 0.36);
            if (InnerEnd > InnerStart + 8.0)
            {
                AppendMonzaSplineStrip(OutWeathering, Survey, InnerStart, InnerEnd,
                                       14.0, 86.0, 0.96, 1.0, FMath::Clamp(LenM * 0.14, 5.0, 15.0),
                                       RubberTint, 0.48f, true, InnerSide, true);
            }
        }
        if (B.bHasOuterKerb)
        {
            const double OuterStart = ApexM + LenM * 0.10;
            const double OuterEnd = ExitM + 14.0;
            if (OuterEnd > OuterStart + 10.0)
            {
                AppendMonzaSplineStrip(OutWeathering, Survey, OuterStart, OuterEnd,
                                       14.0, 86.0, 0.96, 1.0, FMath::Clamp((OuterEnd - OuterStart) * 0.14, 5.0, 15.0),
                                       RubberTint, 0.42f, true, OuterSide, true);
            }
        }
    }

    // 3. Gravel-Trap Exit Dust & Pebble Trails (Type 2)
    struct FMonzaGravelTrail { double StartM, EndM; int32 Side; double WidthCm; float Alpha; };
    static constexpr FMonzaGravelTrail Trails[] = {
        {1180.0, 1270.0, -1, 270.0, 0.42f}, // T3 Curva Grande exit
        {1790.0, 1865.0, +1, 265.0, 0.44f}, // T5 Roggia exit
        {2205.0, 2285.0, -1, 285.0, 0.48f}, // T6 Lesmo 1 exit
        {2495.0, 2585.0, -1, 290.0, 0.48f}, // T7 Lesmo 2 exit
        {3760.0, 3860.0, +1, 295.0, 0.48f}, // T10 Ascari exit
        {5040.0, 5145.0, -1, 310.0, 0.48f}, // T11 Parabolica exit
    };
    for (const FMonzaGravelTrail& T : Trails)
    {
        const int32 S0 = Survey.SampleIndex(T.StartM * 100.0);
        const int32 Steps = FMath::Max(1, FMath::RoundToInt((T.EndM - T.StartM) / (Survey.SpacingCm * 0.01)));
        const double InvSteps = 1.0 / double(Steps);
        for (int32 K = 0; K < Steps; ++K)
        {
            const int32 I = Survey.WrapIndex(S0 + K);
            const int32 J = Survey.WrapIndex(I + 1);
            const double U0 = double(K) * InvSteps;
            const double U1 = double(K + 1) * InvSteps;
            const double WI = Survey.Width(I);
            const double WJ = Survey.Width(J);
            const FVector EdgeI = MonzaRoadOffsetSurface(Survey, I, double(T.Side) * (WI + 14.0), 0.44);
            const FVector InI   = MonzaRoadOffsetSurface(Survey, I, double(T.Side) * (WI - T.WidthCm), 0.44);
            const FVector EdgeJ = MonzaRoadOffsetSurface(Survey, J, double(T.Side) * (WJ + 14.0), 0.44);
            const FVector InJ   = MonzaRoadOffsetSurface(Survey, J, double(T.Side) * (WJ - T.WidthCm), 0.44);
            if (T.Side > 0)
                AppendMonzaDecalQuad(OutWeathering, InI, InJ, EdgeJ, EdgeI, U0, U1, 1.0, 0.0, 2.0, 1.0, DustTint, T.Alpha);
            else
                AppendMonzaDecalQuad(OutWeathering, EdgeI, EdgeJ, InJ, InI, U0, U1, 0.0, 1.0, 2.0, 1.0, DustTint, T.Alpha);
        }
    }

    // 4. Pit-Lane Box Oil & Carbon Brake-Dust Stains (Type 3)
    {
        const double LenM = Survey.LengthCm * 0.01;
        auto EmitPitStains = [&](double StartM, double EndM, int32 BoxCount)
        {
            for (int32 Box = 0; Box < BoxCount; ++Box)
            {
                const double Frac = (double(Box) + 0.5) / double(BoxCount);
                const double CenterM = FMath::Lerp(StartM, EndM, Frac);
                const int32 Row0 = Survey.SampleIndex(FMath::Fmod((CenterM - 2.8) + LenM, LenM) * 100.0);
                const int32 Row1 = Survey.SampleIndex(FMath::Fmod((CenterM + 2.8) + LenM, LenM) * 100.0);
                const double Wall0 = Survey.Wall(Row0, 1);
                const double Wall1 = Survey.Wall(Row1, 1);
                const double Inner0 = Survey.Width(Row0) + 120.0;
                const double Inner1 = Survey.Width(Row1) + 120.0;
                if (Wall0 - Inner0 < 100.0 || Wall1 - Inner1 < 100.0) continue;
                const double Lat0 = 0.5 * (Inner0 + Wall0);
                const double Lat1 = 0.5 * (Inner1 + Wall1);
                const double HalfBox0 = FMath::Min(85.0, 0.42 * (Wall0 - Inner0));
                const double HalfBox1 = FMath::Min(85.0, 0.42 * (Wall1 - Inner1));

                const FVector P00 = MonzaRoadOffsetSurface(Survey, Row0, Lat0 - HalfBox0, 0.44);
                const FVector P01 = MonzaRoadOffsetSurface(Survey, Row0, Lat0 + HalfBox0, 0.44);
                const FVector P10 = MonzaRoadOffsetSurface(Survey, Row1, Lat1 - HalfBox1, 0.44);
                const FVector P11 = MonzaRoadOffsetSurface(Survey, Row1, Lat1 + HalfBox1, 0.44);
                AppendMonzaDecalQuad(OutWeathering, P00, P10, P11, P01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.56f);

                // Track 1.1 Wave 2: Secondary pit-box entry brake-dust & oil sump stain
                const int32 SRow0 = Survey.SampleIndex(FMath::Fmod((CenterM - 4.2) + LenM, LenM) * 100.0);
                const int32 SRow1 = Survey.SampleIndex(FMath::Fmod((CenterM - 0.5) + LenM, LenM) * 100.0);
                const double SHalf0 = HalfBox0 * 0.76;
                const double SHalf1 = HalfBox1 * 0.76;
                const FVector Q00 = MonzaRoadOffsetSurface(Survey, SRow0, Lat0 - SHalf0, 0.46);
                const FVector Q01 = MonzaRoadOffsetSurface(Survey, SRow0, Lat0 + SHalf0, 0.46);
                const FVector Q10 = MonzaRoadOffsetSurface(Survey, SRow1, Lat1 - SHalf1, 0.46);
                const FVector Q11 = MonzaRoadOffsetSurface(Survey, SRow1, Lat1 + SHalf1, 0.46);
                AppendMonzaDecalQuad(OutWeathering, Q00, Q10, Q11, Q01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.42f);
            }
        };
        EmitPitStains(5540.0, 5785.0, 12);
        EmitPitStains(  18.0,  220.0, 10);
    }

    // 5. Monza FIA Italian Runoff Chevrons (Type 4)
    struct FMonzaRunoffStripe { double StartM, EndM; int32 Side; double Repeats; bool bGreen; };
    static constexpr FMonzaRunoffStripe Stripes[] = {
        { 468.0,  545.0, -1, 14.0, true  }, // T1 Rettifilo asphalt escape road chevrons
        {1690.0, 1755.0, +1, 12.0, true  }, // T4 Roggia asphalt escape apron
        {3490.0, 3570.0, +1, 12.0, false }, // T8 Ascari entry paved apron
        {4700.0, 5040.0, -1, 22.0, false }, // T11 Parabolica wide paved outer margin
    };
    for (const FMonzaRunoffStripe& S : Stripes)
    {
        const int32 SideIdx = (S.Side > 0) ? 1 : 0;
        const int32 S0 = Survey.SampleIndex(S.StartM * 100.0);
        const int32 Steps = FMath::Max(1, FMath::RoundToInt((S.EndM - S.StartM) / (Survey.SpacingCm * 0.01)));
        const double InvSteps = 1.0 / double(Steps);

        for (int32 K = 0; K < Steps; ++K)
        {
            const int32 I = Survey.WrapIndex(S0 + K);
            const int32 J = Survey.WrapIndex(I + 1);
            const double InI = Survey.Width(I) + 250.0;
            const double OutI = FMath::Min(Survey.Wall(I, SideIdx) - 180.0, InI + 380.0);
            const double InJ = Survey.Width(J) + 250.0;
            const double OutJ = FMath::Min(Survey.Wall(J, SideIdx) - 180.0, InJ + 380.0);
            if (OutI - InI < 120.0 || OutJ - InJ < 120.0) continue;

            const double U0 = double(K) * InvSteps;
            const double U1 = double(K + 1) * InvSteps;
            const FVector P00 = MonzaRoadOffsetSurface(Survey, I, double(S.Side) * InI, 0.42);
            const FVector P01 = MonzaRoadOffsetSurface(Survey, I, double(S.Side) * OutI, 0.42);
            const FVector P10 = MonzaRoadOffsetSurface(Survey, J, double(S.Side) * InJ, 0.42);
            const FVector P11 = MonzaRoadOffsetSurface(Survey, J, double(S.Side) * OutJ, 0.42);
            const FLinearColor Tint = S.bGreen ? MonzaGreen : MonzaRed;
            if (S.Side >= 0)
                AppendMonzaDecalQuad(OutWeathering, P00, P10, P11, P01, U0, U1, 0.0, 1.0, 4.0, S.Repeats, Tint, 0.82f);
            else
                AppendMonzaDecalQuad(OutWeathering, P01, P11, P10, P00, U0, U1, 1.0, 0.0, 4.0, S.Repeats, Tint, 0.82f);
        }
    }

    // ------------------------------------------------------------------ 6. Track 1.0 Wave 3: Starting Grid Launch Burnout Dual Marks (Type 0)
    // Aligned 1:1 with Survey.GetStartingGridBox(Slot) across all 20 staggered FIA grid slots.
    {
        const double LenM = Survey.LengthCm * 0.01;
        const int32 NumBoxes = FMath::Min(20, Survey.StartingGrid.MaxBoxes);
        for (int32 Slot = 0; Slot < NumBoxes; ++Slot)
        {
            const FStartingGridBox Box = Survey.GetStartingGridBox(Slot);
            double FrontM = FMath::Fmod(Box.FrontLineStationCm * 0.01, LenM);
            if (FrontM < 0.0) FrontM += LenM;
            const double StartM = FrontM - 5.2;
            const double EndM = FrontM + 6.4;
            const float Alpha = FMath::Lerp(0.72f, 0.40f, float(Slot) / FMath::Max(1.0f, float(NumBoxes - 1)));
            AppendMonzaSplineStrip(OutWeathering, Survey, StartM, EndM,
                                   Box.LateralOffsetCm - 104.0, Box.LateralOffsetCm + 104.0,
                                   0.43, 0.0, 1.0, RubberTint, Alpha);
        }
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR Monza Wave 1 weathering decals built verts=%d tris=%d"),
           OutWeathering.Points.Num(), OutWeathering.Indices.Num() / 3);
}
} // namespace TourCircuit
