#include "SuzukaWeathering.h"
#include "SuzukaCircuitBuilder.h"
#include "SuzukaSurveyMeta.h"

namespace TourCircuit
{
namespace
{
void AppendSuzukaDecalQuad(FBatch& Batch,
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

void AppendSuzukaSplineStrip(FBatch& Batch, const FTourCircuitSurvey& Survey,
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
            return SuzukaKerbBaseProfileCm(FMath::Abs(Lat)) + ExtraUpCm;
        };

        const double L0 = EvalLat(I, LatLeftCm);
        const double R0 = EvalLat(I, LatRightCm);
        const double L1 = EvalLat(J, LatLeftCm);
        const double R1 = EvalLat(J, LatRightCm);

        const FVector P00 = SuzukaRoadOffsetSurface(Survey, I, L0, EvalKerbUp(LatLeftCm));
        const FVector P01 = SuzukaRoadOffsetSurface(Survey, I, R0, EvalKerbUp(LatRightCm));
        const FVector P10 = SuzukaRoadOffsetSurface(Survey, J, L1, EvalKerbUp(LatLeftCm));
        const FVector P11 = SuzukaRoadOffsetSurface(Survey, J, R1, EvalKerbUp(LatRightCm));

        if (EdgeSide >= 0)
            AppendSuzukaDecalQuad(Batch, P00, P10, P11, P01, U0, U1, 0.0, 1.0, TypeId, Param, Tint, Alpha);
        else
            AppendSuzukaDecalQuad(Batch, P01, P11, P10, P00, U0, U1, 1.0, 0.0, TypeId, Param, Tint, Alpha);
    }
}
} // namespace

void BuildSuzukaWeathering(const FTourCircuitSurvey& Survey, FBatch& OutWeathering)
{
    const FLinearColor RubberTint(0.02f, 0.02f, 0.022f, 1.f);
    const FLinearColor DustTint(0.19f, 0.18f, 0.16f, 1.f);
    const FLinearColor OilTint(0.02f, 0.02f, 0.024f, 1.f);
    const FLinearColor SuzukaFiaRed(0.64f, 0.028f, 0.022f, 1.f);
    const FLinearColor SuzukaFiaSlate(0.085f, 0.092f, 0.100f, 1.f);

    // ------------------------------------------------------------------ 1. Asymmetric Heavy-Braking Lockup Skidmarks (Type 0)
    struct FSuzukaBrakingSkid { double StartM, EndM, CenterLatCm, WidthCm; float Alpha; };
    static constexpr FSuzukaBrakingSkid BrakingZones[] = {
        // Primary racing braking lines
        { 305.0,  420.0, -340.0, 235.0, 0.56f}, // T1 First Curve (downhill high-speed entry)
        {1945.0, 2042.0, -315.0, 225.0, 0.48f}, // T8 Degner 1 fast commit
        {2100.0, 2188.0, -310.0, 225.0, 0.54f}, // T9 Degner 2 tight right
        {2535.0, 2642.0, +335.0, 240.0, 0.62f}, // T11 Hairpin (heavy braking into 180-deg left)
        {3425.0, 3538.0, +320.0, 230.0, 0.52f}, // T13 Spoon entry blind crest
        {5010.0, 5138.0, -330.0, 240.0, 0.64f}, // T16 Casio Triangle (heaviest braking from 130R!)
        // Secondary inside overtaking / race-start lockup trails
        { 330.0,  415.0, -145.0, 210.0, 0.36f}, // T1 First Curve inside overtake line
        {2558.0, 2638.0, +145.0, 215.0, 0.38f}, // T11 Hairpin inside overtake line
        {5035.0, 5134.0, -145.0, 215.0, 0.40f}, // T16 Casio Triangle inside overtake line
        // Track 1.1 Wave 2: wide multi-trajectory heavy-braking rubber transitions
        { 292.0,  426.0, -250.0, 345.0, 0.30f}, // T1 First Curve wide downhill braking transition
        {2522.0, 2648.0, +245.0, 355.0, 0.34f}, // T11 Hairpin wide braking rubber apron
        {3412.0, 3544.0, +235.0, 330.0, 0.28f}, // T13 Spoon entry rubber transition
        {4995.0, 5144.0, -245.0, 360.0, 0.36f}, // T16 Casio Triangle heaviest braking transition
        // Track 3.0 Wave 1: Corner-exit full-throttle traction rubber marks
        { 670.0,  760.0, -275.0, 235.0, 0.36f}, // T2 exit into Esses
        {1820.0, 1925.0, +280.0, 240.0, 0.34f}, // Dunlop crest exit toward Degner
        {2215.0, 2310.0, -265.0, 235.0, 0.38f}, // Degner 2 exit under Crossover
        {2735.0, 2855.0, +295.0, 250.0, 0.42f}, // Hairpin heavy acceleration exit
        {3810.0, 3955.0, +300.0, 255.0, 0.40f}, // Spoon exit onto Back Straight
        {5255.0, 5365.0, +285.0, 250.0, 0.42f}, // Casio Triangle exit onto Main Straight
    };
    for (const FSuzukaBrakingSkid& Z : BrakingZones)
    {
        AppendSuzukaSplineStrip(OutWeathering, Survey, Z.StartM, Z.EndM,
                                Z.CenterLatCm - Z.WidthCm * 0.5, Z.CenterLatCm + Z.WidthCm * 0.5,
                                0.42, 0.0, 1.0, RubberTint, Z.Alpha);
    }

    // ------------------------------------------------------------------ 2. Apex Kerb Diagonal Black Rubber Scuff Marks (Type 1)
    for (const FBendSpec& B : Survey.Bends)
    {
        const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
        const int32 OuterSide = -InnerSide;
        const double EntryM = B.EntryCm * 0.01;
        const double ExitM = B.ExitCm * 0.01;
        const double ApexM = 0.5 * (EntryM + ExitM);
        const double LenM = ExitM - EntryM;
        if (LenM < 28.0) continue;

        if (B.bHasInnerKerb)
        {
            const double InnerStart = FMath::Max(EntryM + 5.0, ApexM - LenM * 0.36);
            const double InnerEnd = FMath::Min(ExitM - 4.0, ApexM + LenM * 0.36);
            if (InnerEnd > InnerStart + 8.0)
            {
                AppendSuzukaSplineStrip(OutWeathering, Survey, InnerStart, InnerEnd,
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
                AppendSuzukaSplineStrip(OutWeathering, Survey, OuterStart, OuterEnd,
                                        14.0, 86.0, 0.96, 1.0, FMath::Clamp((OuterEnd - OuterStart) * 0.14, 5.0, 15.0),
                                        RubberTint, 0.42f, true, OuterSide, true);
            }
        }
    }

    // ------------------------------------------------------------------ 3. Gravel-Trap Exit Dust & Pebble Trails (Type 2)
    struct FSuzukaGravelTrail { double StartM, EndM; int32 Side; double WidthCm; float Alpha; };
    static constexpr FSuzukaGravelTrail Trails[] = {
        { 680.0,  755.0, -1, 275.0, 0.44f}, // T2 First Curve exit
        {1780.0, 1920.0, +1, 285.0, 0.44f}, // T7 Dunlop exit
        {2090.0, 2150.0, -1, 260.0, 0.46f}, // T8 Degner 1 exit
        {2745.0, 2835.0, +1, 290.0, 0.48f}, // T11 Hairpin exit
        {3820.0, 3930.0, +1, 305.0, 0.48f}, // T14 Spoon exit
        {4890.0, 4985.0, +1, 280.0, 0.44f}, // T15 130R exit
        {5245.0, 5320.0, +1, 265.0, 0.44f}, // T17 Casio exit
    };
    for (const FSuzukaGravelTrail& T : Trails)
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
            const FVector EdgeI = SuzukaRoadOffsetSurface(Survey, I, double(T.Side) * (WI + 14.0), 0.44);
            const FVector InI   = SuzukaRoadOffsetSurface(Survey, I, double(T.Side) * (WI - T.WidthCm), 0.44);
            const FVector EdgeJ = SuzukaRoadOffsetSurface(Survey, J, double(T.Side) * (WJ + 14.0), 0.44);
            const FVector InJ   = SuzukaRoadOffsetSurface(Survey, J, double(T.Side) * (WJ - T.WidthCm), 0.44);
            if (T.Side > 0)
                AppendSuzukaDecalQuad(OutWeathering, InI, InJ, EdgeJ, EdgeI, U0, U1, 1.0, 0.0, 2.0, 1.0, DustTint, T.Alpha);
            else
                AppendSuzukaDecalQuad(OutWeathering, EdgeI, EdgeJ, InJ, InI, U0, U1, 0.0, 1.0, 2.0, 1.0, DustTint, T.Alpha);
        }
    }

    // ------------------------------------------------------------------ 4. Pit-Lane Box Oil & Carbon Brake-Dust Stains (Type 3)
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
                const double Inner0 = Survey.Width(Row0) + 190.0;
                const double Inner1 = Survey.Width(Row1) + 190.0;
                if (Wall0 - Inner0 < 220.0 || Wall1 - Inner1 < 220.0) continue;
                const double Lat0 = 0.5 * (Inner0 + Wall0);
                const double Lat1 = 0.5 * (Inner1 + Wall1);
                const double HalfBox0 = FMath::Min(110.0, 0.42 * (Wall0 - Inner0));
                const double HalfBox1 = FMath::Min(110.0, 0.42 * (Wall1 - Inner1));

                const FVector P00 = SuzukaRoadOffsetSurface(Survey, Row0, Lat0 - HalfBox0, 0.44);
                const FVector P01 = SuzukaRoadOffsetSurface(Survey, Row0, Lat0 + HalfBox0, 0.44);
                const FVector P10 = SuzukaRoadOffsetSurface(Survey, Row1, Lat1 - HalfBox1, 0.44);
                const FVector P11 = SuzukaRoadOffsetSurface(Survey, Row1, Lat1 + HalfBox1, 0.44);
                AppendSuzukaDecalQuad(OutWeathering, P00, P10, P11, P01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.56f);

                // Track 1.1 Wave 2: Secondary pit-box carbon dust & rear-sump oil patch
                const int32 SRow0 = Survey.SampleIndex(FMath::Fmod((CenterM - 4.2) + LenM, LenM) * 100.0);
                const int32 SRow1 = Survey.SampleIndex(FMath::Fmod((CenterM - 0.5) + LenM, LenM) * 100.0);
                const double SHalf0 = HalfBox0 * 0.72;
                const double SHalf1 = HalfBox1 * 0.72;
                const FVector Q00 = SuzukaRoadOffsetSurface(Survey, SRow0, Lat0 - SHalf0, 0.46);
                const FVector Q01 = SuzukaRoadOffsetSurface(Survey, SRow0, Lat0 + SHalf0, 0.46);
                const FVector Q10 = SuzukaRoadOffsetSurface(Survey, SRow1, Lat1 - SHalf1, 0.46);
                const FVector Q11 = SuzukaRoadOffsetSurface(Survey, SRow1, Lat1 + SHalf1, 0.46);
                AppendSuzukaDecalQuad(OutWeathering, Q00, Q10, Q11, Q01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.42f);
            }
        };
        EmitPitStains(5580.0, 5785.0, 12);
        EmitPitStains(  18.0,  210.0, 10);
    }

    // ------------------------------------------------------------------ 5. Suzuka FIA Crimson-White Runoff Chevrons & Pit-Entry Chicane (Type 4)
    auto FindGravelAt = [&](double StationM, int32 SideSign) -> const SuzukaMeta::FSuzukaGravelZoneMeta*
    {
        for (const SuzukaMeta::FSuzukaGravelZoneMeta& Z : SuzukaMeta::GravelZones)
        {
            if (Z.Side == SideSign && StationM >= Z.StartM && StationM <= Z.EndM)
                return &Z;
        }
        return nullptr;
    };

    struct FSuzukaRunoffStripe { double StartM, EndM; int32 Side; double Repeats; bool bCrimson; };
    static constexpr FSuzukaRunoffStripe Stripes[] = {
        { 405.0,  695.0, -1, 18.0, true }, // T1-T2 First Curve outer paved apron
        { 835.0, 1025.0, +1, 14.0, false}, // Track 3.0 Wave 1: T3-T4 Esses right outer apron
        {1125.0, 1345.0, -1, 16.0, true }, // Track 3.0 Wave 1: T5 Esses left outer apron
        {1480.0, 1860.0, +1, 20.0, true }, // T7 Dunlop outer paved apron
        {1980.0, 2095.0, -1, 11.0, true }, // Track 3.0 Wave 1: T8 Degner 1 outer apron
        {2145.0, 2235.0, -1, 10.0, false}, // Track 3.0 Wave 1: T9 Degner 2 outer apron
        {2625.0, 2755.0, +1, 12.0, true }, // T11 Hairpin outer paved apron
        {3530.0, 3850.0, +1, 20.0, true }, // T13-T14 Spoon outer paved apron
        {4780.0, 4945.0, +1, 14.0, true }, // T15 130R wide outer runoff apron
        {5125.0, 5190.0, -1, 10.0, true }, // T16 Casio entry escape runoff
        {5200.0, 5260.0, +1, 10.0, false}, // T17 Casio exit & pit-entry chicane marking
        {5310.0, 5470.0, +1, 14.0, false}, // Pit-entry lane splitter chevrons approaching Main Straight
    };

    for (const FSuzukaRunoffStripe& S : Stripes)
    {
        const int32 SideIdx = (S.Side > 0) ? 1 : 0;
        const int32 S0 = Survey.SampleIndex(S.StartM * 100.0);
        const int32 Steps = FMath::Max(1, FMath::RoundToInt((S.EndM - S.StartM) / (Survey.SpacingCm * 0.01)));
        const double InvSteps = 1.0 / double(Steps);

        for (int32 K = 0; K < Steps; ++K)
        {
            const int32 I = Survey.WrapIndex(S0 + K);
            const int32 J = Survey.WrapIndex(I + 1);
            const double StMI = Survey.StationsCm[I] * 0.01;
            const double StMJ = Survey.StationsCm[J] * 0.01;

            auto EvalSpan = [&](int32 Row, double StM, double& OutIn, double& OutOut) -> bool
            {
                const double InnerEdge = Survey.Width(Row) + 207.0;
                const double WallDist = Survey.Wall(Row, SideIdx);
                const double WallSpan = WallDist - InnerEdge;
                const SuzukaMeta::FSuzukaGravelZoneMeta* GZ = FindGravelAt(StM, S.Side);
                const bool bGrav = (GZ != nullptr) && (WallSpan > 650.0);
                const double ApronFrac = bGrav ? (GZ->bDeepGravel ? 0.34 : 0.44) : 1.0;
                const double PavedLimit = bGrav ? (InnerEdge + WallSpan * ApronFrac) : (WallDist - 120.0);
                OutIn = InnerEdge + 75.0;
                OutOut = FMath::Min(PavedLimit - 55.0, OutIn + 440.0);
                return (OutOut - OutIn) >= 150.0;
            };

            double InI = 0.0, OutI = 0.0, InJ = 0.0, OutJ = 0.0;
            if (!EvalSpan(I, StMI, InI, OutI) || !EvalSpan(J, StMJ, InJ, OutJ))
                continue;

            const double U0 = double(K) * InvSteps;
            const double U1 = double(K + 1) * InvSteps;
            const FVector P00 = SuzukaRoadOffsetSurface(Survey, I, double(S.Side) * InI, 0.42);
            const FVector P01 = SuzukaRoadOffsetSurface(Survey, I, double(S.Side) * OutI, 0.42);
            const FVector P10 = SuzukaRoadOffsetSurface(Survey, J, double(S.Side) * InJ, 0.42);
            const FVector P11 = SuzukaRoadOffsetSurface(Survey, J, double(S.Side) * OutJ, 0.42);

            const FLinearColor Tint = S.bCrimson ? SuzukaFiaRed : SuzukaFiaSlate;
            if (S.Side >= 0)
                AppendSuzukaDecalQuad(OutWeathering, P00, P10, P11, P01, U0, U1, 0.0, 1.0, 4.0, S.Repeats, Tint, 0.84f);
            else
                AppendSuzukaDecalQuad(OutWeathering, P01, P11, P10, P00, U0, U1, 1.0, 0.0, 4.0, S.Repeats, Tint, 0.84f);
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
            const float Alpha = FMath::Lerp(0.70f, 0.38f, float(Slot) / FMath::Max(1.0f, float(NumBoxes - 1)));
            AppendSuzukaSplineStrip(OutWeathering, Survey, StartM, EndM,
                                    Box.LateralOffsetCm - 104.0, Box.LateralOffsetCm + 104.0,
                                    0.43, 0.0, 1.0, RubberTint, Alpha);
        }
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR Suzuka Wave 2 weathering decals built verts=%d tris=%d"),
           OutWeathering.Points.Num(), OutWeathering.Indices.Num() / 3);
}
} // namespace TourCircuit
