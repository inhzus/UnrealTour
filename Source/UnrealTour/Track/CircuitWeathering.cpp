#include "CircuitWeathering.h"
#include "CircuitElevation.h"
#include "CircuitVerge.h"

namespace TourCircuit
{
namespace
{
// Mirrors CircuitRoad.cpp's FIA 49.5 mm kerb profile so apex rubber scuffs hug 3D kerbs
// cleanly at +0.92 cm without floating or Z-fighting.
double WeatherKerbBaseZ(double AcrossCm)
{
    if (AcrossCm <= 0.0 || AcrossCm >= 103.0) return 0.0;
    if (AcrossCm < 14.0) return 3.60 * (AcrossCm / 14.0);
    if (AcrossCm < 48.0) return FMath::Lerp(3.60, 4.00, (AcrossCm - 14.0) / 34.0);
    if (AcrossCm < 84.0) return FMath::Lerp(4.00, 4.30, (AcrossCm - 48.0) / 36.0);
    return 4.30 * ((103.0 - AcrossCm) / 19.0);
}

void AppendDecalQuad(FBatch& Batch,
                     const FVector& P00, const FVector& P10, const FVector& P11, const FVector& P01,
                     double U0, double U1, double V0, double V1,
                     double TypeId, double Param, const FLinearColor& Tint, float Alpha)
{
    const int32 First = Batch.Points.Num();
    // Upward-facing winding matching CircuitScenery AddPavedQuad
    Batch.Points.Append({P00, P01, P11, P10});
    Batch.Indices.Append({First, First + 1, First + 2, First, First + 2, First + 3});
    FVector N = ((P01 - P00) ^ (P10 - P00)).GetSafeNormal();
    if (N.IsNearlyZero()) N = FVector::UpVector;
    if (N.Z < 0.0) N = -N;
    const FVector T = (P10 - P00).GetSafeNormal();
    FColor Col = Tint.ToFColor(false);
    Col.A = uint8(FMath::Clamp(FMath::RoundToInt(Alpha * 255.0f), 0, 255));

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

void AppendSplineStrip(FBatch& Batch, const FLayout& Course,
                       double StartM, double EndM,
                       double LatLeftCm, double LatRightCm,
                       double ZCm, double TypeId, double Param,
                       const FLinearColor& Tint, float Alpha,
                       bool bOffsetFromEdge = false, int32 EdgeSide = 0,
                       bool bConformKerb = false)
{
    const int32 S0 = Course.Sample(StartM * 100.0);
    const int32 S1 = Course.Sample(EndM * 100.0);
    if (S1 <= S0) return;

    const double InvSpan = 1.0 / double(S1 - S0);
    for (int32 I = S0; I < S1; ++I)
    {
        const int32 J = I + 1;
        const double U0 = double(I - S0) * InvSpan;
        const double U1 = double(J - S0) * InvSpan;

        auto EvalLat = [&](int32 Row, double Lat) -> double
        {
            if (!bOffsetFromEdge) return Lat;
            return double(EdgeSide) * (Course.Width(Row) + Lat);
        };

        const double L0 = EvalLat(I, LatLeftCm);
        const double R0 = EvalLat(I, LatRightCm);
        const double L1 = EvalLat(J, LatLeftCm);
        const double R1 = EvalLat(J, LatRightCm);

        const double ZLeft = bConformKerb ? (WeatherKerbBaseZ(FMath::Abs(LatLeftCm)) + ZCm) : ZCm;
        const double ZRight = bConformKerb ? (WeatherKerbBaseZ(FMath::Abs(LatRightCm)) + ZCm) : ZCm;

        const FVector P00 = Course.OffsetSurface(I, L0, ZLeft);
        const FVector P01 = Course.OffsetSurface(I, R0, ZRight);
        const FVector P10 = Course.OffsetSurface(J, L1, ZLeft);
        const FVector P11 = Course.OffsetSurface(J, R1, ZRight);

        // Keep upward winding regardless of whether LatLeft < LatRight or reversed
        if (EdgeSide >= 0)
            AppendDecalQuad(Batch, P00, P10, P11, P01, U0, U1, 0.0, 1.0, TypeId, Param, Tint, Alpha);
        else
            AppendDecalQuad(Batch, P01, P11, P10, P00, U0, U1, 1.0, 0.0, TypeId, Param, Tint, Alpha);
    }
}
}

void BuildTrackWeathering(const FLayout& Course, const FVenueGroundMask& Mask, FBatch& OutWeathering)
{
    const FLinearColor RubberTint(0.02f, 0.02f, 0.022f, 1.f);
    const FLinearColor DustTint(0.20f, 0.18f, 0.145f, 1.f);
    const FLinearColor OilTint(0.02f, 0.02f, 0.024f, 1.f);
    const FLinearColor FiaRed(0.56f, 0.055f, 0.045f, 1.f);
    const FLinearColor FiaSlate(0.085f, 0.090f, 0.096f, 1.f);

    // ------------------------------------------------------------------ 1. Asymmetric Heavy-Braking Lockup Skidmarks (Type 0)
    // Placed on the exact racing approach line into Silverstone's 6 heavy braking zones.
    struct FBrakingSkid { double StartM, EndM, CenterLatCm, WidthCm; float Alpha; };
    static constexpr FBrakingSkid BrakingZones[] = {
        { 148.0,  228.0, -340.0, 225.0, 0.44f}, // Abbey T1 (left approach before fast right)
        { 625.0,  722.0, -370.0, 235.0, 0.54f}, // Village T3 (heavy braking right-hander)
        {1655.0, 1762.0, +365.0, 235.0, 0.56f}, // Brooklands T6 (heavy braking left-hander after Wellington)
        {2765.0, 2852.0, -345.0, 220.0, 0.40f}, // Copse T9 (high-speed turn-in)
        {4692.0, 4802.0, -380.0, 240.0, 0.58f}, // Stowe T15 (heaviest braking at end of Hangar Straight)
        {5262.0, 5356.0, +355.0, 235.0, 0.54f}, // Vale T16 (heavy chicane braking)
        // Secondary offset braking trails (overlapping race-start / overtaking lines)
        { 642.0,  718.0, -180.0, 210.0, 0.30f}, // Village inside overtake line
        {1675.0, 1756.0, +160.0, 210.0, 0.32f}, // Brooklands inside overtake line
        {4715.0, 4798.0, -170.0, 215.0, 0.36f}, // Stowe inside overtake line
        // Track 1.1 Wave 2: wide transitional multi-trajectory braking rubber aprons into heavy stops
        { 158.0,  226.0, -255.0, 320.0, 0.24f}, // Abbey approach rubber transition
        { 612.0,  726.0, -285.0, 340.0, 0.28f}, // Village wide braking transition
        {1642.0, 1768.0, +270.0, 345.0, 0.30f}, // Brooklands wide braking transition
        {4675.0, 4808.0, -290.0, 360.0, 0.32f}, // Stowe heaviest braking rubber apron
        {5248.0, 5362.0, +265.0, 335.0, 0.28f}, // Vale wide chicane braking transition
        // Track 3.0 Wave 1: Corner-exit full-throttle traction rubber bands (Abbey, Village, Loop, Luffield, Copse, Stowe, Club)
        { 312.0,  392.0, -295.0, 240.0, 0.32f}, // Abbey -> Farm exit traction
        { 808.0,  890.0, -275.0, 230.0, 0.36f}, // Village exit traction into Loop
        {1015.0, 1110.0, +285.0, 245.0, 0.38f}, // Loop exit onto Wellington Straight
        {2295.0, 2420.0, -265.0, 240.0, 0.36f}, // Luffield exit through Woodcote
        {2985.0, 3095.0, -305.0, 245.0, 0.34f}, // Copse high-load exit rubber
        {4965.0, 5095.0, -310.0, 250.0, 0.40f}, // Stowe exit traction toward Vale
        {5610.0, 5745.0, -295.0, 255.0, 0.42f}, // Club exit onto Hamilton Straight
    };
    for (const FBrakingSkid& Z : BrakingZones)
    {
        AppendSplineStrip(OutWeathering, Course, Z.StartM, Z.EndM,
                          Z.CenterLatCm - Z.WidthCm * 0.5, Z.CenterLatCm + Z.WidthCm * 0.5,
                          0.34, 0.0, 1.0, RubberTint, Z.Alpha);
    }

    // ------------------------------------------------------------------ 2. Apex Kerb Diagonal Black Rubber Tyre-Scuff Marks (Type 1)
    // Across all 18 Silverstone GP corners on inner apex kerbs + high-speed outer exit kerbs.
    for (const FBend& B : Course.Bends)
    {
        const int32 InnerSide = B.SignedAngle > 0.0 ? +1 : -1;
        const int32 OuterSide = -InnerSide;
        const double EntryM = B.Entry * 0.01;
        const double ExitM = B.Exit * 0.01;
        const double ApexM = 0.5 * (EntryM + ExitM);
        const double LenM = ExitM - EntryM;
        if (LenM < 35.0) continue;

        // Inner apex kerb scrub (sweeping across bevel + crest + deck at +0.92 cm above base profile = above sawtooth ribs)
        const double InnerStart = FMath::Max(EntryM + 8.0, ApexM - LenM * 0.34);
        const double InnerEnd = FMath::Min(ExitM - 6.0, ApexM + LenM * 0.34);
        if (InnerEnd > InnerStart + 8.0)
        {
            AppendSplineStrip(OutWeathering, Course, InnerStart, InnerEnd,
                              14.0, 84.0, 0.92, 1.0, FMath::Clamp(LenM * 0.14, 5.0, 14.0),
                              RubberTint, 0.44f, true, InnerSide, true);
        }

        // Outer exit kerb scrub (car running wide over exit kerb under full throttle)
        const double OuterStart = ApexM + LenM * 0.12;
        const double OuterEnd = ExitM + 16.0;
        if (OuterEnd > OuterStart + 10.0)
        {
            AppendSplineStrip(OutWeathering, Course, OuterStart, OuterEnd,
                              14.0, 84.0, 0.92, 1.0, FMath::Clamp((OuterEnd - OuterStart) * 0.14, 5.0, 14.0),
                              RubberTint, 0.38f, true, OuterSide, true);
        }
    }

    // ------------------------------------------------------------------ 3. Gravel-Trap Exit Dust & Pebble Drag Trails (Type 2)
    // Fine sandy-grey dust & pebble streaks dragged back onto tarmac from outer gravel traps.
    struct FGravelTrail { double StartM, EndM; int32 Side; double WidthCm; float Alpha; };
    static constexpr FGravelTrail Trails[] = {
        { 325.0,  395.0, -1, 260.0, 0.42f}, // Abbey exit
        {2990.0, 3110.0, -1, 290.0, 0.46f}, // Copse exit
        {3610.0, 3720.0, +1, 250.0, 0.40f}, // Maggotts-Becketts transition
        {3790.0, 3910.0, -1, 280.0, 0.44f}, // Becketts exit
        {4960.0, 5110.0, -1, 310.0, 0.48f}, // Stowe exit
        {5620.0, 5760.0, -1, 275.0, 0.44f}, // Club exit onto Hamilton Straight
    };
    for (const FGravelTrail& T : Trails)
    {
        // Map track edge -> v=0 (dense dust) and inward -> v=1 (faded)
        const int32 S0 = Course.Sample(T.StartM * 100.0);
        const int32 S1 = Course.Sample(T.EndM * 100.0);
        const double InvSpan = 1.0 / double(FMath::Max(1, S1 - S0));
        for (int32 I = S0; I < S1; ++I)
        {
            const int32 J = I + 1;
            const double U0 = double(I - S0) * InvSpan;
            const double U1 = double(J - S0) * InvSpan;
            const double WI = Course.Width(I);
            const double WJ = Course.Width(J);
            const FVector EdgeI = Course.OffsetSurface(I, T.Side * (WI + 10.0), 0.36);
            const FVector InI = Course.OffsetSurface(I, T.Side * (WI - T.WidthCm), 0.36);
            const FVector EdgeJ = Course.OffsetSurface(J, T.Side * (WJ + 10.0), 0.36);
            const FVector InJ = Course.OffsetSurface(J, T.Side * (WJ - T.WidthCm), 0.36);
            if (T.Side > 0)
                AppendDecalQuad(OutWeathering, InI, InJ, EdgeJ, EdgeI, U0, U1, 1.0, 0.0, 2.0, 1.0, DustTint, T.Alpha);
            else
                AppendDecalQuad(OutWeathering, EdgeI, EdgeJ, InJ, InI, U0, U1, 0.0, 1.0, 2.0, 1.0, DustTint, T.Alpha);
        }
    }

    // ------------------------------------------------------------------ 4. Pit-Lane Box Oil & Carbon Brake-Dust Stains (Type 3)
    // Positioned cleanly inside Silverstone Hamilton Straight pit boxes (L52 pit lane Y = -8224..-5121 cm, Z = -1.15 cm).
    const FElevationSampler& Elev = GetSilverstoneElevation();
    for (int32 Box = 0; Box < 14; ++Box)
    {
        const double X = -10500.0 + double(Box) * 1650.0;
        const double Y = -5950.0;
        const double ZOff = -0.82; // +0.33 cm above L52 pit lane (-1.15 cm)
        const double HalfLen = 315.0;
        const double HalfWid = 178.0;
        const FVector P00(X - HalfLen, Y - HalfWid, Elev.GroundElevationCm(X - HalfLen, Y - HalfWid) + ZOff);
        const FVector P10(X + HalfLen, Y - HalfWid, Elev.GroundElevationCm(X + HalfLen, Y - HalfWid) + ZOff);
        const FVector P11(X + HalfLen, Y + HalfWid, Elev.GroundElevationCm(X + HalfLen, Y + HalfWid) + ZOff);
        const FVector P01(X - HalfLen, Y + HalfWid, Elev.GroundElevationCm(X - HalfLen, Y + HalfWid) + ZOff);
        AppendDecalQuad(OutWeathering, P00, P10, P11, P01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.56f);

        // Track 1.1 Wave 2: Secondary pit-box entry brake-dust & rear-axle oil sump stain
        const double Sx = X - 140.0;
        const double Sy = Y + ((Box % 2 == 0) ? -45.0 : 45.0);
        const double SHL = 175.0;
        const double SHW = 115.0;
        const FVector Q00(Sx - SHL, Sy - SHW, Elev.GroundElevationCm(Sx - SHL, Sy - SHW) + ZOff + 0.02);
        const FVector Q10(Sx + SHL, Sy - SHW, Elev.GroundElevationCm(Sx + SHL, Sy - SHW) + ZOff + 0.02);
        const FVector Q11(Sx + SHL, Sy + SHW, Elev.GroundElevationCm(Sx + SHL, Sy + SHW) + ZOff + 0.02);
        const FVector Q01(Sx - SHL, Sy + SHW, Elev.GroundElevationCm(Sx - SHL, Sy + SHW) + ZOff + 0.02);
        AppendDecalQuad(OutWeathering, Q00, Q10, Q11, Q01, 0.0, 1.0, 0.0, 1.0, 3.0, 1.0, OilTint, 0.42f);
    }

    // ------------------------------------------------------------------ 5. Authentic FIA Silverstone Anti-Slip Painted Runoff Chevrons (Type 4)
    // Placed strictly on verified L55 paved runoffs (Z = -1.42 cm, +0.38 cm above L55 = -1.80 cm).
    // Dynamically tapers each row's outer width to stay cleanly inside continuous L55 pavement
    // with zero choppy/broken gaps where gravel traps curve inward.
    struct FChevronZone { double StartM, EndM; int32 Side; double InnerOffCm, OuterOffCm; double Repeats; bool bRed; };
    static constexpr FChevronZone Chevrons[] = {
        { 238.0,  338.0, -1, 255.0, 780.0, 14.0, true }, // Abbey outer runoff (FIA red-white anti-slip)
        { 395.0,  505.0, +1, 255.0, 700.0, 12.0, false}, // Track 3.0 Wave 1: Farm Curve outer runoff
        { 735.0,  825.0, -1, 255.0, 740.0, 12.0, false}, // Village outer runoff (charcoal-white)
        { 905.0, 1025.0, +1, 255.0, 740.0, 13.0, true }, // Track 3.0 Wave 1: The Loop outer FIA apron
        {1790.0, 1910.0, +1, 255.0, 760.0, 15.0, true }, // Brooklands outer runoff (FIA red-white)
        {2045.0, 2235.0, -1, 255.0, 760.0, 16.0, false}, // Track 3.0 Wave 1: Luffield sweeping outer apron
        {2875.0, 3030.0, -1, 255.0, 800.0, 18.0, true }, // Copse outer runoff (FIA red-white)
        {3445.0, 3600.0, +1, 255.0, 740.0, 14.0, true }, // Track 3.0 Wave 1: Maggotts entry outer FIA apron
        {3690.0, 3810.0, +1, 255.0, 720.0, 14.0, false}, // Becketts runoff apron (charcoal-white)
        {4835.0, 5010.0, -1, 255.0, 780.0, 18.0, true }, // Stowe outer runoff (FIA red-white)
        {5510.0, 5675.0, -1, 255.0, 760.0, 16.0, true }, // Club outer runoff (FIA red-white)
    };
    constexpr uint8 RejectFlags = FVenueGroundMask::FlagGravel | FVenueGroundMask::FlagStructure | FVenueGroundMask::FlagRoad;
    auto IsCleanPaved = [&Mask, RejectFlags](const FVector& P) -> bool
    {
        if (!Mask.bBuilt) return true;
        const uint8 F = Mask.SampleFlags(P.X, P.Y);
        return (F & FVenueGroundMask::FlagPaved) != 0 && (F & RejectFlags) == 0 && Mask.GravelDistM(P.X, P.Y) >= 1.1;
    };
    for (const FChevronZone& C : Chevrons)
    {
        const int32 S0 = Course.Sample(C.StartM * 100.0);
        const int32 S1 = Course.Sample(C.EndM * 100.0);
        if (S1 <= S0) continue;

        // Measure smooth paved outer limit per row (0 if paved width < 220 cm)
        const int32 Count = S1 - S0 + 1;
        TArray<double> MaxOut;
        MaxOut.Init(0.0, Count);
        for (int32 K = 0; K < Count; ++K)
        {
            const int32 Row = S0 + K;
            const double HalfW = Course.Width(Row);
            const FVector PIn = Course.Offset(Row, double(C.Side) * (HalfW + C.InnerOffCm), -1.42);
            if (!IsCleanPaved(PIn)) continue;
            double Best = C.InnerOffCm;
            for (double Off = C.InnerOffCm + 60.0; Off <= C.OuterOffCm; Off += 50.0)
            {
                const FVector P = Course.Offset(Row, double(C.Side) * (HalfW + Off), -1.42);
                if (!IsCleanPaved(P)) break;
                Best = Off;
            }
            if (Best - C.InnerOffCm >= 220.0) MaxOut[K] = Best;
        }
        // Keep only contiguous runs >= 6 rows (12 m) and smooth outer edge so chevrons taper cleanly
        TArray<double> SmoothOut = MaxOut;
        for (int32 K = 1; K + 1 < Count; ++K)
        {
            if (MaxOut[K] > 0.0 && MaxOut[K - 1] > 0.0 && MaxOut[K + 1] > 0.0)
                SmoothOut[K] = 0.25 * MaxOut[K - 1] + 0.50 * MaxOut[K] + 0.25 * MaxOut[K + 1];
        }
        const double InvSpan = 1.0 / double(S1 - S0);
        int32 RunStart = 0;
        while (RunStart < Count)
        {
            while (RunStart < Count && SmoothOut[RunStart] <= 0.0) ++RunStart;
            int32 RunEnd = RunStart;
            while (RunEnd < Count && SmoothOut[RunEnd] > 0.0) ++RunEnd;
            if (RunEnd - RunStart >= 6)
            {
                for (int32 K = RunStart; K + 1 < RunEnd; ++K)
                {
                    const int32 I = S0 + K;
                    const int32 J = I + 1;
                    const double U0 = double(K) * InvSpan;
                    const double U1 = double(K + 1) * InvSpan;
                    const double LI = double(C.Side) * (Course.Width(I) + C.InnerOffCm);
                    const double RI = double(C.Side) * (Course.Width(I) + SmoothOut[K]);
                    const double LJ = double(C.Side) * (Course.Width(J) + C.InnerOffCm);
                    const double RJ = double(C.Side) * (Course.Width(J) + SmoothOut[K + 1]);
                    auto PlaceOnL55 = [&](int32 Row, double Lat) -> FVector
                    {
                        const FVector Base = Course.Offset(Row, Lat, 0.0);
                        return FVector(Base.X, Base.Y, Elev.GroundElevationCm(Base.X, Base.Y) - 1.42);
                    };
                    const FVector P00 = PlaceOnL55(I, LI);
                    const FVector P01 = PlaceOnL55(I, RI);
                    const FVector P10 = PlaceOnL55(J, LJ);
                    const FVector P11 = PlaceOnL55(J, RJ);
                    if (C.Side >= 0)
                        AppendDecalQuad(OutWeathering, P00, P10, P11, P01, U0, U1, 0.0, 1.0, 4.0, C.Repeats, C.bRed ? FiaRed : FiaSlate, 0.86f);
                    else
                        AppendDecalQuad(OutWeathering, P01, P11, P10, P00, U0, U1, 1.0, 0.0, 4.0, C.Repeats, C.bRed ? FiaRed : FiaSlate, 0.86f);
                }
            }
            RunStart = RunEnd;
        }
    }

    // ------------------------------------------------------------------ 6. Track 1.0 Wave 3: Starting Grid Launch Burnout Dual Marks (Type 0)
    // Aligned 1:1 with Silverstone GP's 20 staggered FIA starting grid boxes (FirstBox=-12 m, Step=8 m, Lat=+/-347 cm).
    {
        const double TrackLenM = double(Samples) * Course.Spacing * 0.01;
        for (int32 Slot = 0; Slot < 20; ++Slot)
        {
            const double FrontM = TrackLenM - 12.0 - double(Slot) * 8.0;
            const double LatCenterCm = ((Slot % 2 == 0) ? -1.0 : +1.0) * 347.0;
            const double StartM = FMath::Max(1.0, FrontM - 5.2);
            const double EndM = FMath::Min(TrackLenM - 1.0, FrontM + 6.4);
            const float Alpha = FMath::Lerp(0.68f, 0.36f, float(Slot) / 19.0f);
            AppendSplineStrip(OutWeathering, Course, StartM, EndM,
                              LatCenterCm - 104.0, LatCenterCm + 104.0,
                              0.35, 0.0, 1.0, RubberTint, Alpha);
        }
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR weathering decals built verts=%d tris=%d"),
           OutWeathering.Points.Num(), OutWeathering.Indices.Num() / 3);
}
}
