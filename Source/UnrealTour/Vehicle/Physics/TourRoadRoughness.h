#pragma once

#include "CoreMinimal.h"

// Step 12 Part 1: Pure deterministic ISO-8608 road micro-roughness synthesizer
// (SI units, zero UObject/world dependencies, zero heap allocations per query).
// Generates C-infinity spatially continuous height and exact analytical slope
// perturbations from world (X, Y) or track (S, L) coordinates, with analytical
// 2D wheel-footprint enveloping (27 cm x 28 cm contact patch low-pass filter)
// so 960 Hz substeps stay alias-free past 260 km/h and bit-identical across
// 30/60/120/240 Hz frame cadences.
namespace TourRoadRoughness
{
    namespace Constants
    {
        // [Real] ISO 8608:2016 Section 4.2 reference spatial frequency n_0 (cycles/m; lambda_0 = 10 m).
        inline constexpr double ReferenceSpatialFreqCpm = 0.1; // cycles/m

        // [Real] ISO 8608:2016 standard road displacement PSD waviness exponent w = 2.
        inline constexpr double WavinessExponent = 2.0; // dimensionless

        // [Real] ISO 8608:2016 Table A.1 Class A geometric mean G_d(n_0) for very good /
        // smooth FIA circuit asphalt (analytical RMS = 1.775 mm across 0.30-20.0 m wavelengths).
        inline constexpr double ClassAPsdM3 = 16.0e-6; // m^3

        // [Real] ISO 8608:2016 Table A.1 Class B geometric mean G_d(n_0) for good road /
        // paved runoff apron (analytical RMS = 3.551 mm across 0.30-20.0 m wavelengths).
        inline constexpr double ClassBPsdM3 = 64.0e-6; // m^3

        // [Real] ISO 8608:2016 Table A.1 Class C geometric mean G_d(n_0) for average road /
        // grass verge and unpaved runoff (analytical RMS = 7.101 mm across 0.30-20.0 m).
        inline constexpr double ClassCPsdM3 = 256.0e-6; // m^3

        // [Real] ISO 8608:2016 Table A.1 Class D geometric mean G_d(n_0) for poor road /
        // raked FIA Grade 1 pea-gravel deceleration beds (analytical RMS = 14.202 mm across 0.30-20.0 m).
        inline constexpr double ClassDPsdM3 = 1024.0e-6; // m^3

        // [Real] Minimum resolved micro-roughness wavelength (m): 2x above the 0.150 m
        // Nyquist wavelength at 260 km/h (72.22 m/s) on 960 Hz substeps and matched to
        // the 27 cm tire contact patch enveloping cutoff.
        inline constexpr double MinWavelengthM = 0.30; // m

        // [Real] Maximum micro-roughness wavelength (m): macro undulations longer than
        // 20 m belong to the authored track elevation mesh.
        inline constexpr double MaxWavelengthM = 20.0; // m

        // [Real] Tire contact-patch longitudinal length (m): matches TourContactGeometry
        // 2 * HalfLengthM (2 * 0.135 m = 0.27 m = 27 cm) for spatial enveloping low-pass.
        inline constexpr double DefaultPatchLengthM = 0.27; // m

        // [Real] Tire contact-patch lateral width (m): matches TourContactGeometry
        // 2 * HalfWidthM (2 * 0.14 m = 0.28 m = 28 cm).
        inline constexpr double DefaultPatchWidthM = 0.28; // m

        // [Tuned] Number of log-spaced spatial frequency bands across [0.30, 20.0] m
        // (~2.64 bands/octave): smooth isotropic spectrum with ~120 ns query cost.
        inline constexpr int32 OctaveBandCount = 16; // bands

        // [Tuned] Fixed deterministic seed ("SILVERST" ASCII) for bit-identical replay.
        inline constexpr uint64 DefaultTrackSeed = 0x53494C5645525354ull; // seed

        // [Tuned] Safety upper clamp on dimensionless amplitude scale.
        inline constexpr double MaxAmplitudeScale = 2.0; // dimensionless

        // [Real] Minimum normal Z accepted by TourContactGeometry drivable ground / kerb
        // gates (N.Z >= 0.94); ISO-8608 roughness perturbations remain strictly >= 0.99.
        inline constexpr double MinSafeNormalZ = 0.94; // dimensionless

        // [Real] FIA Silverstone Grand Prix Circuit lap length (m) for full-lap sweep bounds.
        inline constexpr double SilverstoneLapLengthM = 5891.0; // m
    }

    enum class ESurfaceClass : uint8
    {
        Flat = 0,   // Exact zero perturbation (disabled, -TourStraight, kerbs, flat tests)
        ClassA = 1, // ISO 8608 Class A: smooth FIA circuit asphalt (G_d(n_0) = 16e-6 m^3)
        ClassB = 2, // ISO 8608 Class B: paved runoff / apron (G_d(n_0) = 64e-6 m^3)
        ClassC = 3, // ISO 8608 Class C: grass verge / unpaved runoff (G_d(n_0) = 256e-6 m^3)
        ClassD = 4  // ISO 8608 Class D: raked FIA Grade 1 gravel trap (G_d(n_0) = 1024e-6 m^3)
    };

    struct FRoughnessEnvironment
    {
        bool bStraightMode = false;     // -TourStraight / -TourStraightTest
        bool bFlatBenchmark = false;    // deterministic flat-road unit test or replay
        bool bPhysicsCompat = false;    // legacy compat mode preserving bit-exact baseline
    };

    struct FRoughnessConfig
    {
        bool bEnabled = true;
        double AmplitudeScale = 1.0;                                 // dimensionless [0, MaxAmplitudeScale]
        double MinWavelengthM = Constants::MinWavelengthM;           // m (0.30 m)
        double MaxWavelengthM = Constants::MaxWavelengthM;           // m (20.0 m)
        double PatchLengthM = Constants::DefaultPatchLengthM;        // m (0.27 m wheel-footprint low-pass)
        double PatchWidthM = Constants::DefaultPatchWidthM;          // m (0.28 m)
        uint64 Seed = Constants::DefaultTrackSeed;                   // deterministic spatial seed
    };

    struct FRoughnessSample
    {
        double HeightM = 0.0;                  // m, vertical road height perturbation
        double dHdX = 0.0;                     // m/m, analytical partial derivative dh/dX
        double dHdY = 0.0;                     // m/m, analytical partial derivative dh/dY
        FVector Normal = FVector::UpVector;    // unit world normal (-dHdX, -dHdY, 1) normalized
        double SlopeRad = 0.0;                 // rad, acos(Normal.Z)
    };

    // Precomputed 16-band Shinozuka-Deodatis 2D spatial spectrum. Immutable once built;
    // safe to share across the 960 Hz Chaos callback with zero allocations per query.
    struct FSpectrum
    {
        int32 BandCount = Constants::OctaveBandCount;
        double SpatialFreqCpm[Constants::OctaveBandCount] = {}; // cycles/m (band geometric center)
        double KxRadPerM[Constants::OctaveBandCount] = {};      // rad/m
        double KyRadPerM[Constants::OctaveBandCount] = {};      // rad/m
        double PhaseRad[Constants::OctaveBandCount] = {};       // rad in [0, 2*pi)
        // Unit-PSD Shinozuka amplitude sqrt(2 * n_0^2 * (1/n_lo - 1/n_hi)) [m / sqrt(m^3)]:
        // multiply by sqrt(G_d(n_0)) * AmplitudeScale to obtain meters for any ISO class.
        double UnitPsdAmp[Constants::OctaveBandCount] = {};
        double MinWavelengthM = Constants::MinWavelengthM;
        double MaxWavelengthM = Constants::MaxWavelengthM;
        uint64 Seed = Constants::DefaultTrackSeed;

        static FSpectrum Build(const FRoughnessConfig& Cfg = FRoughnessConfig{});
    };

    // Returns ISO-8608 reference displacement PSD G_d(n_0) in m^3 for the surface class.
    double ReferencePsdM3(ESurfaceClass SurfaceClass);

    // Analytical ISO-8608 unfiltered RMS height (m) integrated over [MinWavelengthM, MaxWavelengthM].
    double TheoreticalRmsHeightM(ESurfaceClass SurfaceClass,
        double MinWavelengthM = Constants::MinWavelengthM,
        double MaxWavelengthM = Constants::MaxWavelengthM);

    // Maps TourTire::ESurface index (0=asphalt, 1=wet/apron, 2=kerb, 3=grass, 4=gravel, 5=paved runoff)
    // to ISO-8608 class. Physical 3D kerbs return Flat so roughness never double-counts sawtooth kerb geometry.
    ESurfaceClass SurfaceClassFromTrackKind(int32 SurfaceKind, bool bOffTrack = false);

    // Disable gate: returns false under -TourStraight, -TourStraightTest, flat benchmarks,
    // or physics-compat mode so straight-line and flat-road baselines stay bit-identical.
    bool ShouldEnableRoadRoughness(const FRoughnessEnvironment& Env);
    bool ShouldEnableRoadRoughness(bool bFlatBenchmark = false, bool bPhysicsCompat = false);

    // Evaluates deterministic ISO-8608 height + analytical slope/normal at world (X, Y) in meters,
    // filtered over the oriented wheel contact patch (LongAxis2D, PatchLengthM x PatchWidthM).
    FRoughnessSample EvaluateWorld(double WorldXM, double WorldYM,
        const FVector2D& LongAxis2D, ESurfaceClass SurfaceClass,
        const FRoughnessConfig& Cfg, const FSpectrum& Spectrum);

    // Convenience overload using the default precomputed spectrum when Cfg uses default bands/seed.
    FRoughnessSample EvaluateWorld(double WorldXM, double WorldYM,
        const FVector2D& LongAxis2D, ESurfaceClass SurfaceClass,
        const FRoughnessConfig& Cfg = FRoughnessConfig{});

    // Evaluates deterministic ISO-8608 height + slope/normal in track (StationM, LateralM)
    // coordinates with the wheel footprint aligned along the track station axis.
    FRoughnessSample EvaluateTrack(double StationM, double LateralM,
        ESurfaceClass SurfaceClass, const FRoughnessConfig& Cfg = FRoughnessConfig{});

    // Evaluates unfiltered point roughness (zero patch width/length) for spectral / filter validation.
    FRoughnessSample EvaluatePointUnfiltered(double WorldXM, double WorldYM,
        ESurfaceClass SurfaceClass, const FRoughnessConfig& Cfg = FRoughnessConfig{});

    // Returns the cached default 16-band spectrum for Constants::DefaultTrackSeed.
    const FSpectrum& DefaultSpectrum();
}
