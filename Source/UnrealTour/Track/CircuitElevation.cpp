#include "CircuitElevation.h"
#include "CircuitScenery.h"
#include "CircuitVerge.h"

namespace TourCircuit
{
namespace
{
struct FElevLobe
{
    double CX, CY, RX, RY, Amp;
};

// Exact mirror of Tools/Track/BuildSilverstoneElevation.py LOBES (metres).
static constexpr FElevLobe MacroLobes[] = {
    { 420.0,  845.0, 960.0, 505.0, +12.5}, // Becketts / Chapel / Hangar Straight plateau
    {-320.0,  150.0, 620.0, 420.0,  +1.0}, // Stowe -> Vale gentle descent shoulder
    {1380.0,  220.0, 720.0, 540.0,  +5.0}, // Copse -> Maggotts climb
};

double RawMacroElevM(double Xm, double Ym)
{
    double Z = 0.0;
    for (const FElevLobe& L : MacroLobes)
    {
        const double DX = (Xm - L.CX) / L.RX;
        const double DY = (Ym - L.CY) / L.RY;
        Z += L.Amp * FMath::Exp(-0.5 * (DX * DX + DY * DY));
    }
    return Z;
}

// Sculpted FIA Silverstone spectator viewing berms/mounds around all 6 key corner
// complexes (Abbey, Luffield/Brooklands, Copse, Maggotts/Becketts, Stowe, Vale/Club).
// Verified against Silverstone.inl & Venue.bin and gated by FVenueGroundMask::ClearanceM
// so zero berm vertices protrude through roads, runoffs, gravel traps, stands, or barriers.
double SpectatorEmbankmentCm(double X, double Y)
{
    struct FBerm { double CX, CY, RX, RY, H; };
    static constexpr FBerm Berms[] = {
        // 1. Abbey outer & Abbey-Farm parkland viewing berms (Abbey ~ +27800, -9000)
        {  30500., -18500.,  7800.,  5600., 460.},
        {  48500.,  -4500.,  7400.,  5800., 440.},
        // 2. Luffield / Brooklands iconic amphitheatre grass viewing bank (~ +61400, -50500)
        {  54000., -58500.,  9200.,  6400., 620.},
        {  72500., -60000.,  7800.,  5200., 480.},
        // 3. Copse outer viewing ridge & exit berm (~ +127700, -17000)
        { 139500., -16500.,  8400.,  8600., 580.},
        { 126500.,   3500.,  8200.,  6400., 500.},
        // 4. Maggotts / Becketts / Chapel sweeping grass spectator mounds (~ +77000, +35600)
        { 102000.,  32500.,  8800.,  6800., 580.},
        {  82000.,  46500.,  9600.,  7200., 660.},
        {  61500.,  56500.,  8200.,  5600., 520.},
        // 5. Stowe iconic spectator embankment overlooking Hangar braking zone (~ -27400, +56800)
        { -34500.,  67000., 11500.,  7200., 680.},
        { -20500.,  68500.,  9500.,  6800., 600.},
        { -43500.,  56000.,  8600.,  7200., 620.},
        // 6. Vale / Club spectator viewing amphitheatre berms (~ -30700, +6600)
        { -42000.,   8500.,  8800.,  8200., 640.},
        { -41000.,  -9500.,  9200.,  7600., 620.},
        { -25500.,  49500.,  5200.,  4400.,  95.}, // Stowe inner grass gentle rise
        { -23500.,   1000.,  5600.,  4800.,  90.}, // Club inner grass subtle contour
    };
    double H = 0.0;
    for (const FBerm& B : Berms)
    {
        const double NX = (X - B.CX) / B.RX;
        const double NY = (Y - B.CY) / B.RY;
        const double R2 = NX * NX + NY * NY;
        if (R2 < 1.0)
        {
            const double T = 1.0 - R2;
            // Smooth C2 raised plateau crest (broad spectator banking silhouette)
            H = FMath::Max(H, B.H * T * T * (1.0 + 0.45 * R2));
        }
    }
    return H;
}

double DeepInfieldMoundCm(double X, double Y)
{
    struct FMound { double CX, CY, RX, RY, H; };
    static constexpr FMound Mounds[] = {
        { -8500.,  34500.,  9500.,  7200., 560.},
        { 26500.,  27500.,  8800.,  7800., 620.},
        { 57500.,  -8500.,  9200.,  8200., 520.},
        { 97500., -36500.,  7800.,  6500., 480.},
    };
    double H = 0.0;
    for (const FMound& M : Mounds)
    {
        const double NX = (X - M.CX) / M.RX;
        const double NY = (Y - M.CY) / M.RY;
        const double R2 = NX * NX + NY * NY;
        if (R2 < 1.0)
        {
            const double T = 1.0 - R2;
            H = FMath::Max(H, M.H * T * T);
        }
    }
    return H;
}
}

double MacroElevationCm(double X, double Y)
{
    static const double Z0 = RawMacroElevM(0.0, -100.0);
    const double Xm = X * 0.01;
    const double Ym = Y * 0.01;
    const double Raw = RawMacroElevM(Xm, Ym) - Z0;
    const double DX = Xm / 170.0;
    const double DY = (Ym + 100.0) / 130.0;
    const double R = FMath::Sqrt(DX * DX + DY * DY);
    const double T = FMath::Clamp((R - 0.45) / 1.55, 0.0, 1.0);
    const double FlatMask = T * T * (3.0 - 2.0 * T);
    return (Raw * FlatMask) * 100.0;
}

FElevationSampler::FElevationSampler()
{
    const FLayout Course;
    Line = Course.Line;
    Right2D.SetNumUninitialized(Samples);
    HalfWidths.SetNumUninitialized(Samples);
    Cambers.SetNumUninitialized(Samples);
    for (int32 I = 0; I < Samples; ++I)
    {
        const FVector A = Course.Along(I);
        FVector2D T2D(A.X, A.Y);
        const double Len = T2D.Size();
        if (Len > 1e-9) T2D /= Len;
        else T2D = FVector2D(1.0, 0.0);
        // Right vector in UE (+Z up, Up ^ Along = (-Along.Y, Along.X))
        Right2D[I] = FVector2D(-T2D.Y, T2D.X);
        HalfWidths[I] = Course.Width(I);
        Cambers[I] = Course.Camber(I);
        Grid.FindOrAdd(CellKey(Line[I].X, Line[I].Y)).Add(I);
    }
}

double FElevationSampler::GroundElevationCm(double X, double Y) const
{
    const double MacroZ = MacroElevationCm(X, Y);
    const FIntPoint CenterCell = CellKey(X, Y);

    // Search 3x3 cells (120 m x 120 m neighborhood) — strictly covers road + apron + 20 m blend zone.
    int32 BestIdx = INDEX_NONE;
    double BestD2 = FMath::Square(3500.0); // 35 m cutoff
    for (int32 Dy = -1; Dy <= 1; ++Dy)
    {
        for (int32 Dx = -1; Dx <= 1; ++Dx)
        {
            const TArray<int32>* Bucket = Grid.Find(FIntPoint(CenterCell.X + Dx, CenterCell.Y + Dy));
            if (!Bucket) continue;
            for (int32 I : *Bucket)
            {
                const double Px = X - Line[I].X;
                const double Py = Y - Line[I].Y;
                const double D2 = Px * Px + Py * Py;
                if (D2 < BestD2)
                {
                    BestD2 = D2;
                    BestIdx = I;
                }
            }
        }
    }
    if (BestIdx == INDEX_NONE) return MacroZ;

    // Refine projection onto the two adjoining centerline segments for C1 continuity along track.
    int32 SegI = BestIdx;
    double SegT = 0.0;
    double BestSegD2 = TNumericLimits<double>::Max();
    for (int32 Cand : {(BestIdx + Samples - 1) % Samples, BestIdx})
    {
        const int32 Next = (Cand + 1) % Samples;
        const FVector2D A(Line[Cand].X, Line[Cand].Y);
        const FVector2D B(Line[Next].X, Line[Next].Y);
        const FVector2D AB = B - A;
        const double Len2 = AB.SizeSquared();
        const double T = Len2 > 1e-6 ? FMath::Clamp(((FVector2D(X, Y) - A) | AB) / Len2, 0.0, 1.0) : 0.0;
        const FVector2D Closest = A + AB * T;
        const double D2 = FVector2D::DistSquared(FVector2D(X, Y), Closest);
        if (D2 < BestSegD2)
        {
            BestSegD2 = D2;
            SegI = Cand;
            SegT = T;
        }
    }

    const int32 SegJ = (SegI + 1) % Samples;
    const FVector2D C2D = FMath::Lerp(FVector2D(Line[SegI].X, Line[SegI].Y),
                                      FVector2D(Line[SegJ].X, Line[SegJ].Y), SegT);
    const double CenterZ = FMath::Lerp(Line[SegI].Z, Line[SegJ].Z, SegT);
    const double HalfW = FMath::Lerp(HalfWidths[SegI], HalfWidths[SegJ], SegT);
    const double Camber = FMath::Lerp(Cambers[SegI], Cambers[SegJ], SegT);
    const FVector2D R2D = FMath::Lerp(Right2D[SegI], Right2D[SegJ], SegT).GetSafeNormal();

    const double SignedLat = (FVector2D(X, Y) - C2D) | R2D;
    const double AbsLat = FMath::Abs(SignedLat);
    const double ApronEdge = HalfW + 215.0;
    constexpr double BlendSpan = 2000.0; // 20 m smooth civil cut/fill transition into natural terrain
    if (AbsLat >= ApronEdge + BlendSpan) return MacroZ;

    // On the road & apron: exact cambered terrace (positive CamberRad drops +Right inner edge).
    const double ClampedLat = FMath::Clamp(SignedLat, -ApronEdge, ApronEdge);
    const double TerraceZ = CenterZ - ClampedLat * FMath::Tan(Camber);
    if (AbsLat <= ApronEdge) return TerraceZ;

    const double Blend = FMath::SmoothStep(ApronEdge, ApronEdge + BlendSpan, AbsLat);
    return FMath::Lerp(TerraceZ, MacroZ, Blend);
}

const FElevationSampler& GetSilverstoneElevation()
{
    static const FElevationSampler Instance;
    return Instance;
}

double NearFieldSculptCm(double X, double Y, const FVenueGroundMask& Mask,
                         double TrackDistCm, bool bInside)
{
    if (!Mask.bBuilt) return 0.0;
    if (!Mask.IsGrass(X, Y))
    {
        // Depress underlying terrain smoothly beneath gravel traps, paved runoffs,
        // and infield pads so large Venue.bin triangles spanning Silverstone's convex
        // 3D elevation dome (e.g. Becketts +9.1 m peak) can never be pierced from below.
        // Keep the immediate 1.5 m perimeter flush (-5 cm FieldHeight) for 0 mm seams,
        // and leave the drivable roadbed (FlagRoad) completely untouched.
        if ((Mask.SampleFlags(X, Y) & FVenueGroundMask::FlagRoad) != 0) return 0.0;
        const double InM = Mask.GrassDistM(X, Y);
        return -35.0 * FMath::SmoothStep(1.5, 4.5, InM);
    }

    const double ClearM  = Mask.ClearanceM(X, Y);
    const double RoadM   = Mask.RoadDistM(X, Y);
    const double BorderM = Mask.BorderDistM(X, Y);
    const double BarrM   = Mask.BarrierDistM(X, Y);
    const double GravelM = Mask.GravelDistM(X, Y);

    // Keep immediate track/runoff/barrier/paving borders & Row 690 recovery shoulder (RoadM=2.45 m)
    // strictly untouched (0.0 cm) so zero triangles protrude or disturb wheel recovery checks.
    if (ClearM < 2.2) return 0.0;

    double DeltaCm = 0.0;
    const FVector2D Pm(X * 0.01, Y * 0.01);

    // 1. FIA Roadside Shallow Drainage Swales (grass-lined ditches along track verges)
    // Positioned at RoadM in [6.4 m, 12.6 m] beyond the 2.15 m apron so the immediate
    // 6 m grass recovery shoulder (including Row 690 at +4.6 m from edge & oblique kerb
    // crossings) stays 100% smooth and flat at local FieldHeight!
    if (RoadM > 6.4 && RoadM < 12.6 && BorderM > 6.0 && BarrM > 2.2 && GravelM > 2.8)
    {
        const double Phase = (RoadM - 6.4) / (12.6 - 6.4); // 0..1 across swale
        const double Bell = 0.5 - 0.5 * FMath::Cos(2.0 * UE_DOUBLE_PI * Phase);
        const double SafeGate = FMath::SmoothStep(6.0, 7.4, BorderM)
                              * FMath::SmoothStep(2.2, 3.4, BarrM)
                              * FMath::SmoothStep(2.8, 4.2, GravelM);
        const double Organic = 0.85 + 0.25 * FMath::PerlinNoise2D(Pm / 22.0 + FVector2D(5.1, 9.4));
        DeltaCm -= 40.0 * Bell * SafeGate * Organic; // -32..-44 cm crisp drainage swale
    }

    // 2. Graded Runoff Catchment Basins behind gravel traps & asphalt runoff aprons
    if (GravelM > 5.8 && GravelM < 18.0 && ClearM > 5.8 && BorderM > 5.8 && BarrM > 2.8)
    {
        const double BasinPhase = (GravelM - 5.8) / (18.0 - 5.8);
        const double Dish = FMath::Sin(UE_DOUBLE_PI * BasinPhase);
        const double BasinGate = FMath::SmoothStep(5.8, 7.6, ClearM)
                               * FMath::SmoothStep(5.8, 7.6, BorderM)
                               * FMath::SmoothStep(2.8, 4.4, BarrM);
        DeltaCm -= 24.0 * Dish * Dish * BasinGate;
    }

    // 3. Kerb-to-Verge Outer Embankments & Spectator Viewing Mounds / Berms
    // Strictly gated by ClearanceM (5.8..13.5 m ramp across crisp 2.4 m Nanite mesh)
    // so berms rise naturally right behind barriers & grandstands with zero clipping!
    const double BermGate = FMath::SmoothStep(5.8, 13.5, ClearM);
    if (BermGate > 1e-4)
    {
        // Sculpted spectator viewing mounds around Abbey, Luffield, Copse, Maggotts/Becketts, Stowe, Vale/Club
        const double BermH = SpectatorEmbankmentCm(X, Y);
        // Subtle natural outer verge embankment (+75..+145 cm) immediately behind outer barriers
        double VergeBank = 0.0;
        if (!bInside && TrackDistCm > 2600.0 && TrackDistCm < 15500.0 && BarrM > 3.2 && BarrM < 30.0)
        {
            const double BankRise = FMath::SmoothStep(3.2, 11.5, BarrM) * (1.0 - FMath::SmoothStep(19.0, 30.0, BarrM));
            const double BankMod = 0.75 + 0.35 * FMath::PerlinNoise2D(Pm / 38.0 + FVector2D(13.2, 2.7));
            VergeBank = 115.0 * BankRise * BankMod;
        }
        DeltaCm += BermGate * FMath::Max(BermH, VergeBank);
    }

    // 4. Crisp 2.4 m rolling English meadow micro-undulation on open grass (ClearanceM >= 5.8 m)
    const double MicroGate = FMath::SmoothStep(5.8, 12.5, ClearM);
    if (MicroGate > 1e-4)
    {
        const double Swell = FMath::PerlinNoise2D(Pm / 30.0 + FVector2D(3.7, 8.2));
        const double Mound = FMath::PerlinNoise2D(Pm / 12.0 + FVector2D(19.1, 4.3));
        const double Undul = FMath::PerlinNoise2D(Pm / 5.5 + FVector2D(11.4, 27.6));
        const double RawMicro = 14.0 + 14.0 * Swell + 7.5 * Mound + 3.2 * Undul;
        DeltaCm += MicroGate * FMath::Clamp(RawMicro, -8.0, 38.0);
    }

    return DeltaCm;
}

double CountrysideRiseCm(double X, double Y, double TrackDistCm, bool bInside)
{
    if (bInside)
    {
        if (TrackDistCm < 9500.0) return 0.0;
        const double Clear = FMath::SmoothStep(9500.0, 14500.0, TrackDistCm);
        return Clear * DeepInfieldMoundCm(X, Y);
    }
    if (TrackDistCm < 28000.0) return 0.0;
    const double Mid = FMath::SmoothStep(28000.0, 115000.0, TrackDistCm);
    const double Far = FMath::SmoothStep(85000.0, 290000.0, TrackDistCm);
    const double Horizon = FMath::SmoothStep(220000.0, 460000.0, TrackDistCm);
    const double Broad = 0.5 + 0.5 * FMath::PerlinNoise2D(FVector2D(X / 92000.0, Y / 92000.0));
    const double Ridge = 0.5 + 0.5 * FMath::PerlinNoise2D(FVector2D(X / 48000.0 + 5.7, Y / 48000.0 - 3.2));
    const double Detail = FMath::PerlinNoise2D(FVector2D(X / 19500.0 + 3.1, Y / 19500.0 + 7.7));
    const double H = Mid * (520.0 + 1350.0 * Ridge + 420.0 * Detail)
                   + Far * (2200.0 + 4400.0 * Broad + 2400.0 * Ridge * Broad)
                   + Horizon * (1800.0 + 2600.0 * Broad);
    return FMath::Max(0.0, H);
}

double TerrainSurfaceZCm(double X, double Y, const FVenueGroundMask* Mask,
                         double TrackDistCm, bool bInside)
{
    const double BaseZ = GetSilverstoneElevation().GroundElevationCm(X, Y) + FieldHeight;
    const double FarH = CountrysideRiseCm(X, Y, TrackDistCm, bInside);
    const double SculptFade = 1.0 - FMath::SmoothStep(80.0, 320.0, FarH);
    const double Sculpt = (Mask && SculptFade > 1e-4)
        ? NearFieldSculptCm(X, Y, *Mask, TrackDistCm, bInside) * SculptFade
        : 0.0;
    return BaseZ + FarH + Sculpt;
}
}
