#pragma once

#include "CoreMinimal.h"
#include "CircuitLayout.h"

namespace TourCircuit
{
struct FVenueGroundMask;

// Smooth C-infinity 2D FIA Silverstone GP macro elevation surface (cm).
// Total circuit relief ~11.31 m (authentic FIA Silverstone 11-15 m), anchored
// level at Z = 0.0 cm on Hamilton Straight / Wing / Start Grid.
// Pure math, zero allocations, 100% thread-safe (Chaos PT / GT / Commandlet).
double MacroElevationCm(double X, double Y);

// Parabolic FIA drainage crown height (cm) across the paved carriageway.
// +1.2 cm at centerline on straights (AcrossNorm = 0), smoothly fading out inside
// banked corners so corners use authentic single-plane FIA superelevation rather
// than double-stacking crown on top of banking; strictly 0.0 cm at/beyond white lines.
inline double RoadCrownCm(double AcrossNorm, double CamberRad = 0.0)
{
    const double A = FMath::Abs(AcrossNorm);
    if (A >= 1.0) return 0.0;
    const double StraightBlend = 1.0 - FMath::Clamp(FMath::Abs(CamberRad) / 0.0030, 0.0, 1.0);
    return 1.2 * StraightBlend * (1.0 - A * A);
}

// Immutable spatial-hashed elevation sampler combining Silverstone's macro 2D relief
// with the civil-engineered roadbed terrace & FIA corner camber.
// Guarantees 0.00 mm seam alignment across Road, Venue.bin ground layers, 50 Nanite
// venue/barrier tiles, weathering decals, verge apron skirt, grass tufts, and terrain.
struct FElevationSampler
{
    TArray<FVector> Line;
    TArray<FVector2D> Right2D;
    TArray<double> HalfWidths;
    TArray<double> Cambers;

    static constexpr double CellCm = 4000.0; // 40 m hash cells for O(1) lookup
    TMap<FIntPoint, TArray<int32>> Grid;

    FElevationSampler();

    static FIntPoint CellKey(double X, double Y)
    {
        return FIntPoint(FMath::FloorToInt32(X / CellCm), FMath::FloorToInt32(Y / CellCm));
    }

    // Smooth ground base elevation (cm) at any world (X, Y), matching the cambered
    // roadbed across the track & apron and blending seamlessly into MacroElevationCm
    // over 20 m laterally. Zero UObject calls; safe on 960 Hz Chaos physics thread.
    double GroundElevationCm(double X, double Y) const;
};

// Thread-safe immutable singleton constructed once from Silverstone.inl.
const FElevationSampler& GetSilverstoneElevation();

// Fast 960 Hz Chaos fallback height (cm) for off-track grass outside cooked triangles.
inline double FallbackGroundHeightCm(double X, double Y)
{
    return GetSilverstoneElevation().GroundElevationCm(X, Y) - 5.0;
}

// P2.1 high-precision 2.5 m near-field terrain sculpting offset (cm) above FieldHeight:
//   - Roadside shallow drainage swales (-20..-32 cm) along open grass verges
//   - Graded runoff catchment basins (-10..-18 cm) behind gravel/asphalt runoffs
//   - Kerb-to-verge outer embankments (+40..+120 cm) outside barrier perimeters
//   - Sculpted FIA spectator viewing mounds/berms (+3.0..+7.2 m) around Abbey,
//     Luffield, Copse, Maggotts/Becketts, Stowe, and Vale/Club
// Strictly 0.0 cm on/under all roads, paved runoffs, gravel traps, infield paving,
// buildings, grandstands, barriers, and Row 690 recovery shoulders.
double NearFieldSculptCm(double X, double Y, const FVenueGroundMask& Mask,
                         double TrackDistCm, bool bInside);

// Outfield & deep-infield macro landscape rise (cm) shared identically by
// NearTerrain Nanite tiles, FarTerrain Section 6, trees, hedgerows & props.
double CountrysideRiseCm(double X, double Y, double TrackDistCm, bool bInside);

// Complete terrain surface Z (cm) at world (X, Y), combining macro/cambered elevation,
// FieldHeight (-5 cm), far-field hills/infield mounds, and P2.1 near-field sculpting.
double TerrainSurfaceZCm(double X, double Y, const FVenueGroundMask* Mask,
                         double TrackDistCm, bool bInside);
}
