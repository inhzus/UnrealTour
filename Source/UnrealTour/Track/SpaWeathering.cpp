#include "SpaWeathering.h"
#include "SpaCircuitBuilder.h"
#include "TourCircuitBuilderCommon.h"

namespace TourCircuit
{
namespace
{
double WrapEnvelope(double D, double LengthCm, double Start, double End, double Blend)
{
    return CircuitEnvelopeWrap(D, LengthCm, Start, End, Blend);
}

void AppendSpaDecalQuad(FBatch& Batch,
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

    // Guarantee upward-facing winding regardless of side sign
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

void AppendSpaSplineStrip(FBatch& Batch, const FTourCircuitSurvey& Survey,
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

        auto EvalKerbUp = [&](int32 Row, double Lat) -> double
        {
            if (!bConformKerb) return ExtraUpCm;
            double HScale = 1.0;
            if (EdgeSide < 0)
            {
                const double ErEnv = WrapEnvelope(Survey.StationsCm[Row], Survey.LengthCm, 77000.0, 86000.0, 2500.0);
                HScale = FMath::Lerp(1.0, 0.62, ErEnv);
            }
            return SpaKerbBaseProfileCm(FMath::Abs(Lat)) * HScale + ExtraUpCm;
        };

        const double L0 = EvalLat(I, LatLeftCm);
        const double R0 = EvalLat(I, LatRightCm);
        const double L1 = EvalLat(J, LatLeftCm);
        const double R1 = EvalLat(J, LatRightCm);

        const FVector P00 = SpaRoadOffsetSurface(Survey, I, L0, EvalKerbUp(I, LatLeftCm));
        const FVector P01 = SpaRoadOffsetSurface(Survey, I, R0, EvalKerbUp(I, LatRightCm));
        const FVector P10 = SpaRoadOffsetSurface(Survey, J, L1, EvalKerbUp(J, LatLeftCm));
        const FVector P11 = SpaRoadOffsetSurface(Survey, J, R1, EvalKerbUp(J, LatRightCm));

        if (EdgeSide >= 0)
            AppendSpaDecalQuad(Batch, P00, P10, P11, P01, U0, U1, 0.0, 1.0, TypeId, Param, Tint, Alpha);
        else
            AppendSpaDecalQuad(Batch, P01, P11, P10, P00, U0, U1, 1.0, 0.0, TypeId, Param, Tint, Alpha);
    }
}
} // namespace

void BuildSpaWeathering(const FTourCircuitSurvey& Survey, FBatch& OutWeathering)
{
    const FLinearColor RubberTint(0.02f, 0.02f, 0.022f, 1.f);
    const FLinearColor DustTint(0.18f, 0.17f, 0.155f, 1.f);
    const FLinearColor OilTint(0.02f, 0.02f, 0.024f, 1.f);
    const FLinearColor SpaFiaRed(0.62f, 0.032f, 0.024f, 1.f);
    const FLinearColor SpaFiaSlate(0.085f, 0.090f, 0.096f, 1.f);

    // ------------------------------------------------------------------ 1. Asymmetric Heavy-Braking Lockup Skidmarks (Type 0)
    // Placed on the exact racing & overtaking braking lines into Spa's primary heavy braking zones.
    struct FSpaBrakingSkid { double StartM, EndM, CenterLatCm, WidthCm; float Alpha; };
    static constexpr FSpaBrakingSkid BrakingZones[] = {
        // Primary racing braking lines
        { 125.0,  238.0, -335.0, 235.0, 0.58f}, // T1 La Source hairpin (heavy 265->65 km/h braking)
        {2055.0, 2178.0, -345.0, 240.0, 0.62f}, // T5 Les Combes (heaviest braking at end of Kemmel Straight!)
        {2685.0, 2794.0, -335.0, 235.0, 0.56f}, // T8 Bruxelles / Rivage downhill heavy braking
        {4212.0, 4294.0, -310.0, 220.0, 0.44f}, // T12 Fagnes braking zone
        {4684.0, 4760.0, -310.0, 220.0, 0.42f}, // T14 Campus / Stavelot entry braking
        {6495.0, 6624.0, -355.0, 240.0, 0.62f}, // T18 Bus Stop Chicane (300->70 km/h heavy braking!)
        // Secondary inside overtaking / race-start lockup trails
        { 148.0,  234.0, -145.0, 210.0, 0.36f}, // La Source inside overtake line
        {2080.0, 2174.0, -150.0, 215.0, 0.38f}, // Les Combes slipstream inside line
        {2705.0, 2788.0, -145.0, 210.0, 0.32f}, // Bruxelles inside line
        {6518.0, 6620.0, -155.0, 215.0, 0.38f}, // Bus Stop inside overtake line
        // Track 1.1 Wave 2: wide multi-trajectory heavy-braking rubber transitions
        { 112.0,  242.0, -245.0, 345.0, 0.30f}, // La Source wide braking rubber build-up
        {2040.0, 2184.0, -255.0, 355.0, 0.34f}, // Les Combes Kemmel-end heavy braking transition
        {2672.0, 2798.0, -245.0, 340.0, 0.28f}, // Bruxelles downhill wide braking transition
        {6480.0, 6630.0, -260.0, 360.0, 0.34f}, // Bus Stop Chicane heaviest braking rubber apron
    };
    for (const FSpaBrakingSkid& Z : BrakingZones)
    {
        AppendSpaSplineStrip(OutWeathering, Survey, Z.StartM, Z.EndM,
                             Z.CenterLatCm - Z.WidthCm * 0.5, Z.CenterLatCm + Z.WidthCm * 0.5,
                             0.42, 0.0, 1.0, RubberTint, Z.Alpha);
    }

    // ------------------------------------------------------------------ 1b. Track 3.2A Corner-Exit Traction Rubber Bands (Type 0)
    // Authentic rear-tyre acceleration rubber laid down exiting Spa's slow/medium traction corners
    // (parity with Silverstone CircuitWeathering.cpp & SuzukaWeathering.cpp!).
    static constexpr FSpaBrakingSkid TractionExits[] = {
        { 295.0,  395.0, -235.0, 265.0, 0.44f}, // T1 La Source exit onto downhill run to Eau Rouge
        { 975.0, 1085.0, -220.0, 255.0, 0.36f}, // T3-T4 Raidillon crest acceleration onto Kemmel Straight
        {2280.0, 2375.0, -210.0, 250.0, 0.40f}, // T5-T6 Les Combes exit toward Malmedy
        {2485.0, 2575.0, -225.0, 245.0, 0.38f}, // T7 Malmedy exit toward Bruxelles
        {2925.0, 3045.0, -240.0, 260.0, 0.44f}, // T8 Bruxelles / Rivage hairpin traction exit
        {3865.0, 3995.0, +235.0, 275.0, 0.40f}, // T10-T11 Pouhon double-left high-load exit
        {4470.0, 4565.0, +210.0, 245.0, 0.38f}, // T13 Fagnes right-hander exit
        {5050.0, 5190.0, -235.0, 265.0, 0.42f}, // T15 Stavelot 2 full-throttle exit toward Blanchimont
        {6715.0, 6825.0, -230.0, 270.0, 0.48f}, // T19 Bus Stop Chicane heavy acceleration onto Start/Finish
    };
    for (const FSpaBrakingSkid& Z : TractionExits)
    {
        AppendSpaSplineStrip(OutWeathering, Survey, Z.StartM, Z.EndM,
                             Z.CenterLatCm - Z.WidthCm * 0.5, Z.CenterLatCm + Z.WidthCm * 0.5,
                             0.42, 0.0, 1.0, RubberTint, Z.Alpha);
    }

    // ------------------------------------------------------------------ 2. Apex Kerb Diagonal Black Rubber Tyre-Scuff Marks (Type 1)
    // Across ALL 19 iconic Spa corners (La Source, Eau Rouge/Raidillon, Les Combes, Bruxelles, Pouhon, Stavelot, Blanchimont, Bus Stop).
    for (const FBendSpec& B : Survey.Bends)
    {
        const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
        const int32 OuterSide = -InnerSide;
        const double EntryM = B.EntryCm * 0.01;
        const double ExitM = B.ExitCm * 0.01;
        const double ApexM = 0.5 * (EntryM + ExitM);
        const double LenM = ExitM - EntryM;
        if (LenM < 32.0) continue;

        const double InnerStart = FMath::Max(EntryM + 6.0, ApexM - LenM * 0.36);
        const double InnerEnd = FMath::Min(ExitM - 4.0, ApexM + LenM * 0.36);
        if (InnerEnd > InnerStart + 8.0)
        {
            AppendSpaSplineStrip(OutWeathering, Survey, InnerStart, InnerEnd,
                                 14.0, 86.0, 0.96, 1.0, FMath::Clamp(LenM * 0.14, 5.0, 15.0),
                                 RubberTint, 0.48f, true, InnerSide, true);
        }

        const double OuterStart = ApexM + LenM * 0.10;
        const double OuterEnd = ExitM + 16.0;
        if (OuterEnd > OuterStart + 10.0)
        {
            AppendSpaSplineStrip(OutWeathering, Survey, OuterStart, OuterEnd,
                                 14.0, 86.0, 0.96, 1.0, FMath::Clamp((OuterEnd - OuterStart) * 0.14, 5.0, 15.0),
                                 RubberTint, 0.42f, true, OuterSide, true);
        }
    }

    // ------------------------------------------------------------------ 3. Gravel-Trap Exit Dust & Pebble Drag Trails (Type 2)
    // Sandy-slate Ardennes gravel dust & pebble trails dragged back onto tarmac from Spa's outer gravel traps.
    struct FSpaGravelTrail { double StartM, EndM; int32 Side; double WidthCm; float Alpha; };
    static constexpr FSpaGravelTrail Trails[] = {
        { 335.0,  405.0, -1, 270.0, 0.46f}, // T1 La Source exit
        { 985.0, 1085.0, -1, 285.0, 0.44f}, // T3 Raidillon crest exit
        {2285.0, 2375.0, -1, 275.0, 0.46f}, // T5-T6 Les Combes exit
        {2495.0, 2585.0, -1, 270.0, 0.44f}, // T7 Malmedy exit
        {2955.0, 3060.0, -1, 290.0, 0.48f}, // T8 Bruxelles / Rivage exit
        {3225.0, 3315.0, +1, 265.0, 0.42f}, // T9 Speaker's Corner exit
        {3860.0, 4010.0, +1, 315.0, 0.50f}, // T10-T11 Pouhon exit
        {4375.0, 4455.0, -1, 265.0, 0.42f}, // T12 Fagnes 1 exit
        {5060.0, 5205.0, -1, 300.0, 0.48f}, // T15 Stavelot 2 exit
        {6125.0, 6265.0, +1, 295.0, 0.46f}, // T17 Blanchimont 2 exit
    };
    for (const FSpaGravelTrail& T : Trails)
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
            const FVector EdgeI = SpaRoadOffsetSurface(Survey, I, double(T.Side) * (WI + 14.0), 0.44);
            const FVector InI   = SpaRoadOffsetSurface(Survey, I, double(T.Side) * (WI - T.WidthCm), 0.44);
            const FVector EdgeJ = SpaRoadOffsetSurface(Survey, J, double(T.Side) * (WJ + 14.0), 0.44);
            const FVector InJ   = SpaRoadOffsetSurface(Survey, J, double(T.Side) * (WJ - T.WidthCm), 0.44);
            if (T.Side > 0)
                AppendSpaDecalQuad(OutWeathering, InI, InJ, EdgeJ, EdgeI, U0, U1, 1.0, 0.0, 2.0, 1.0, DustTint, T.Alpha);
            else
                AppendSpaDecalQuad(OutWeathering, EdgeI, EdgeJ, InJ, InI, U0, U1, 0.0, 1.0, 2.0, 1.0, DustTint, T.Alpha);
        }
    }

    // ------------------------------------------------------------------ 4. F1 & Endurance Pit-Lane Box Oil / Brake-Dust Stains (Type 3)
    // Conforms cleanly to 3D Spa slope along both right-side pit aprons.
    auto EmitPitStains = [&](double StartM, double EndM, int32 BoxCount, double LatFromEdgeCm)
    {
        for (int32 Box = 0; Box < BoxCount; ++Box)
        {
            const double Frac = (double(Box) + 0.5) / double(BoxCount);
            const double CenterM = FMath::Lerp(StartM, EndM, Frac);
            const int32 Row0 = Survey.SampleIndex(FMath::Fmod((CenterM - 2.9) + Survey.LengthCm * 0.01, Survey.LengthCm * 0.01) * 100.0);
            const int32 Row1 = Survey.SampleIndex(FMath::Fmod((CenterM + 2.9) + Survey.LengthCm * 0.01, Survey.LengthCm * 0.01) * 100.0);
            const double Wall0 = Survey.Wall(Row0, 1);
            const double Wall1 = Survey.Wall(Row1, 1);
            const double Inner0 = Survey.Width(Row0) + 230.0;
            const double Inner1 = Survey.Width(Row1) + 230.0;
            const double Lat0 = FMath::Clamp(Survey.Width(Row0) + LatFromEdgeCm, Inner0 + 180.0, Wall0 - 180.0);
            const double Lat1 = FMath::Clamp(Survey.Width(Row1) + LatFromEdgeCm, Inner1 + 180.0, Wall1 - 180.0);
            if (Wall0 - Inner0 < 420.0 || Wall1 - Inner1 < 420.0) continue;

            const FVector P00 = SpaRoadOffsetSurface(Survey, Row0, Lat0 - 178.0, 0.44);
            const FVector P01 = SpaRoadOffsetSurface(Survey, Row0, Lat0 + 178.0, 0.44);
            const FVector P10 = SpaRoadOffsetSurface(Survey, Row1, Lat1 - 178.0, 0.44);
            const FVector P11 = SpaRoadOffsetSurface(Survey, Row1, Lat1 + 178.0, 0.44);
            AppendSpaDecalQuad(OutWeathering, P00, P10, P11, P01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.58f);

            // Track 1.1 Wave 2: Secondary pit-box entry brake-dust & sump oil blotch
            const int32 SRow0 = Survey.SampleIndex(FMath::Fmod((CenterM - 4.4) + Survey.LengthCm * 0.01, Survey.LengthCm * 0.01) * 100.0);
            const int32 SRow1 = Survey.SampleIndex(FMath::Fmod((CenterM - 0.6) + Survey.LengthCm * 0.01, Survey.LengthCm * 0.01) * 100.0);
            const FVector Q00 = SpaRoadOffsetSurface(Survey, SRow0, Lat0 - 115.0, 0.46);
            const FVector Q01 = SpaRoadOffsetSurface(Survey, SRow0, Lat0 + 115.0, 0.46);
            const FVector Q10 = SpaRoadOffsetSurface(Survey, SRow1, Lat1 - 115.0, 0.46);
            const FVector Q11 = SpaRoadOffsetSurface(Survey, SRow1, Lat1 + 115.0, 0.46);
            AppendSpaDecalQuad(OutWeathering, Q00, Q10, Q11, Q01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.42f);
        }
    };
    // F1 Pit Lane boxes (stations 6815..6990 m and 15..185 m, right side)
    EmitPitStains(6815.0, 6985.0, 10, 560.0);
    EmitPitStains(  18.0,  178.0,  8, 560.0);
    // Historic Endurance Pit Lane boxes (stations 405..695 m descending toward Eau Rouge, right side)
    EmitPitStains( 405.0,  695.0, 14, 540.0);

    // ------------------------------------------------------------------ 5. Authentic FIA Spa Painted Runoff Stripes / Chevrons (Type 4)
    // Strictly placed on the paved asphalt outer runoff aprons (respecting gravel trap inner boundary = 42% span!).
    const TArrayView<const FSpaTyreZoneDef> TyreZones = GetSpaTyreZones();
    auto HasGravelAt = [&](double StationM, int32 SideSign) -> bool
    {
        for (const FSpaTyreZoneDef& Z : TyreZones)
        {
            if (Z.bGravel && Z.Side == SideSign && StationM >= Z.StartM && StationM <= Z.EndM)
                return true;
        }
        return false;
    };

    struct FSpaRunoffStripe { double StartM, EndM; int32 Side; double Repeats; bool bRedYellow; };
    static constexpr FSpaRunoffStripe Stripes[] = {
        { 235.0,  360.0, -1, 14.0, true }, // T1 La Source outer paved runoff (Belgian red-yellow)
        { 772.0,  854.0, +1, 11.0, true }, // T2 Eau Rouge outer paved runoff (Belgian red-yellow)
        { 862.0,  995.0, -1, 16.0, true }, // T3 Raidillon outer paved runoff (Belgian red-yellow)
        {2160.0, 2305.0, -1, 16.0, true }, // T5 Les Combes outer paved apron
        {2770.0, 2990.0, -1, 20.0, false}, // T8 Bruxelles / Rivage slate-white anti-slip
        {3600.0, 3920.0, +1, 26.0, true }, // T10-T11 Pouhon outer paved runoff apron
        {4275.0, 4400.0, -1, 14.0, false}, // T12 Fagnes 1 slate-white
        {4755.0, 5130.0, -1, 24.0, true }, // T14-T15 Campus & Stavelot outer apron
        {5700.0, 6190.0, +1, 30.0, true }, // T16-T17 Blanchimont outer paved apron
        {6600.0, 6704.0, -1, 13.0, true }, // T18 Bus Stop braking outer runoff
        {6702.0, 6798.0, +1, 12.0, false}, // T19 Bus Stop exit outer runoff
    };

    for (const FSpaRunoffStripe& S : Stripes)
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
                double InnerEdge = 0.0, GravelEdge = 0.0, WallSpan = 0.0;
                const double WallDist = Survey.Wall(Row, SideIdx);
                const bool bGrav = EvalSpaGravelSplitCm(Survey.Width(Row), WallDist, HasGravelAt(StM, S.Side), InnerEdge, GravelEdge, WallSpan);
                const double PavedLimit = bGrav ? (GravelEdge - 16.0) : (WallDist - 125.0);
                OutIn = InnerEdge + 95.0;
                OutOut = FMath::Min(PavedLimit - 55.0, OutIn + 460.0);
                return (OutOut - OutIn) >= 160.0;
            };

            double InI = 0.0, OutI = 0.0, InJ = 0.0, OutJ = 0.0;
            if (!EvalSpan(I, StMI, InI, OutI) || !EvalSpan(J, StMJ, InJ, OutJ))
                continue;

            const double U0 = double(K) * InvSteps;
            const double U1 = double(K + 1) * InvSteps;
            const FVector P00 = SpaRoadOffsetSurface(Survey, I, double(S.Side) * InI, 0.42);
            const FVector P01 = SpaRoadOffsetSurface(Survey, I, double(S.Side) * OutI, 0.42);
            const FVector P10 = SpaRoadOffsetSurface(Survey, J, double(S.Side) * InJ, 0.42);
            const FVector P11 = SpaRoadOffsetSurface(Survey, J, double(S.Side) * OutJ, 0.42);

            const FLinearColor Tint = S.bRedYellow ? SpaFiaRed : SpaFiaSlate;
            if (S.Side >= 0)
                AppendSpaDecalQuad(OutWeathering, P00, P10, P11, P01, U0, U1, 0.0, 1.0, 4.0, S.Repeats, Tint, 0.84f);
            else
                AppendSpaDecalQuad(OutWeathering, P01, P11, P10, P00, U0, U1, 1.0, 0.0, 4.0, S.Repeats, Tint, 0.84f);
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
            AppendSpaSplineStrip(OutWeathering, Survey, StartM, EndM,
                                 Box.LateralOffsetCm - 104.0, Box.LateralOffsetCm + 104.0,
                                 0.43, 0.0, 1.0, RubberTint, Alpha);
        }
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR Spa P1.1 weathering decals built verts=%d tris=%d"),
           OutWeathering.Points.Num(), OutWeathering.Indices.Num() / 3);
}
} // namespace TourCircuit
