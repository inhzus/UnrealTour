#pragma once
#include "CoreMinimal.h"
#include "TourWetPhysics.h"

// Braking surface, gradient, wetness, kerb, off-track debris and lockup
// flat-spot model. Pure SI helper layer used by the controller/planner and
// validated independently; the production tire surface table remains in
// TourTire and is scaled through these factors when conditions are active.
namespace TourBrakeSurface
{
    enum class EBrakeSurface : uint8
    {
        DryAsphalt = 0,
        WetAsphalt = 1,
        StandingWater = 2,
        Kerb = 3,
        Painted = 4,
        Gravel = 5,
        Grass = 6,
        Debris = 7
    };
    inline constexpr int32 SurfaceCount = 8;

    // [Real/Estimated] Option B per-wheel distance/slip-scrubbed dirty-tire contamination constants:
    // Hot racing slicks lose ~22% peak grip on gravel/grass exit and scrub cleanly back to 0% over
    // ~250-350 m of asphalt rolling & cornering slip (0% stationary decay; 0% from paved runoff).
    namespace Constants
    {
        inline constexpr double DebrisMaxGripLoss = 0.22;         // dimensionless, [Real] -22% peak dirty-tire grip loss (20-25% FIA range)
        inline constexpr double DebrisMinGripScale = 0.70;        // dimensionless, [Tuned] safety lower clamp on dirty-tire grip multiplier
        inline constexpr double DebrisMaxCoolingLoss = 0.50;      // dimensionless, [Real/Estimated] -50% peak brake-duct debris cooling loss
        inline constexpr double DebrisMinCoolingScale = 0.35;     // dimensionless, [Tuned] safety lower clamp on debris cooling multiplier
        inline constexpr double DebrisPickupSpeedRefMps = 20.0;   // m/s (72 km/h), [Tuned] rolling speed reference for gravel/grass pickup rate
        inline constexpr double DebrisPickupMaxSpeedMult = 1.50;  // dimensionless, [Tuned] upper clamp on speed-scaled debris pickup rate
        inline constexpr double DebrisScrubDistanceM = 300.0;     // m, [Real] clean asphalt rolling distance to scrub 100% dirty tire to 0%
        inline constexpr double DebrisLatSlipScrubWeight = 1.50;  // dimensionless, [Estimated] lateral slip-angle weighting in scrub energy
        inline constexpr double DebrisSlipScrubGain = 2.00;       // dimensionless, [Estimated] scrub acceleration from longitudinal + lateral slip
        inline constexpr double DebrisMaxSlipScrubMag = 0.50;     // dimensionless, [Tuned] upper clamp on slip scrub magnitude (up to 2x faster)
        inline constexpr double DebrisWarningThreshold = 0.25;    // dimensionless, [Tuned] dirty-tire warning flag threshold
        // [Real/Calibrated] Wave 1B proxy water depths (mm) for legacy scalar-wetness callers omitting explicit WaterDepthMm:
        // WetAsphalt film (0.80 mm) sits below RoadSport drain threshold (1.50 mm) and above dry-slick threshold (0.40 mm);
        // LegacyFullWetDepthMm (2.40 mm, mapped quadratically Wetness^2) represents soaked asphalt at Wetness == 1.0 when
        // no spatial WaterDepthMm channel is supplied (damp 0.5 -> 0.60 mm below grooved drain; soaked 1.0 -> 2.40 mm triggers
        // NASA TN D-2056 hydroplaning at >= 55-60 m/s for road-sport tires);
        // StandingWater puddle (4.00 mm) triggers strong NASA TN D-2056 hydroplaning at highway/race speeds.
        inline constexpr double LegacyWetFilmDepthMm = 0.80;      // mm, typical wet-asphalt water film at Wetness == 1.0
        inline constexpr double LegacyFullWetDepthMm = 2.40;      // mm, soaked-asphalt scalar-wetness fallback (Wetness^2)
        inline constexpr double LegacyStandingWaterDepthMm = 4.0; // mm, standing-water puddle depth at Wetness == 1.0
        inline constexpr double HydroplaneWarnFactor = 0.08;      // dimensionless, H_p onset flagging bHydroplaning
        inline constexpr double DefaultNominalLoadN = 3500.0;     // N, fallback nominal corner load for stateless SurfaceMuFor
    }

    struct FSurfaceBrakeSpec
    {
        double MuScale = 1.;
        double Rolling = .013;
        double WetnessDerate = .85;
        double HydroplaneSpeedMps = 80.;
        double KerbRumbleAmp = 0.;
        double KerbFreqHzPerMps = .6;
        double DebrisGainPerS = 0.;
        double CoolingScale = 1.;
        double LockFrictionLoss = 0.;
        double FlatspotRatePerS = 0.;
        double RecoveryPerS = 0.;
    };

    const FSurfaceBrakeSpec& Lookup(EBrakeSurface Surface);
    const TCHAR* SurfaceName(EBrakeSurface Surface);

    struct FEnvironment
    {
        double Wetness = 0.;
        double TrackTempC = 25.;
        double GradientDeg = 0.;
        double CrossSlopeDeg = 0.;
        double Debris = 0.;
        double WheelDebris[4] = {-1., -1., -1., -1.}; // < 0 falls back to scalar Debris for legacy callers
        int32 Surface[4] = {0, 0, 0, 0};
        double Kerb[4] = {0., 0., 0., 0.};
        double Flatspot[4] = {0., 0., 0., 0.};
        // Wave 1B per-wheel wetness, water depth, rubber, paint & NASA hydroplaning tire parameters
        // (defaults preserve exact legacy scalar Wetness path when unset).
        double WheelWetness[4] = {-1., -1., -1., -1.};       // < 0 falls back to scalar Wetness
        double WheelWaterDepthMm[4] = {-1., -1., -1., -1.};  // < 0 derives proxy depth from wetness
        double WheelSpeedMps[4] = {-1., -1., -1., -1.};      // < 0 falls back to scalar SpeedMps
        double WheelPressureKPa[4] = {0., 0., 0., 0.};       // <= 0 uses DrainSpec.NominalPressureKPa
        double NominalLoadN[4] = {Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN,
            Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN};
        double WheelRubberDensity[4] = {0., 0., 0., 0.};
        double WheelPaintFraction[4] = {0., 0., 0., 0.};
        TourWetPhysics::FTireWetDrainSpec DrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
    };

    struct FEnvironmentOutput
    {
        double MuScale[4] = {1., 1., 1., 1.};
        double SurfaceMu[4] = {1., 1., 1., 1.};
        double Rolling[4] = {.013, .013, .013, .013};
        double NormalLoadScale = 1.;
        double GradeAccelMps2 = 0.;
        double LateralGradeAccelMps2 = 0.;
        double WaterFilm = 0.;
        double DebrisCoolingScale = 1.;
        double DebrisGripScale = 1.;
        double WheelDebris[4] = {0., 0., 0., 0.};
        double WheelDebrisGripScale[4] = {1., 1., 1., 1.};
        double WheelDebrisCoolingScale[4] = {1., 1., 1., 1.};
        double FlatspotGripScale[4] = {1., 1., 1., 1.};
        double KerbRumbleForceN[4] = {};
        // Wave 1B per-wheel NASA TN D-2056 hydroplaning & depth outputs (shared by UltraDrive & FFB).
        double HydroplaneFactor[4] = {0., 0., 0., 0.};
        double HydroplaneGripScale[4] = {1., 1., 1., 1.};
        double HydroplaneTrailScale[4] = {1., 1., 1., 1.};
        double WheelWaterDepthMm[4] = {0., 0., 0., 0.};
        bool bHydroplaning = false;
        bool bDebrisWarning = false;
        bool bFlatspotWarning = false;
        bool bKerb[4] = {false, false, false, false};
    };

    // Per-wheel lock-free substep wetness sample bridged from TourContactSim::QueryFootprintEx
    // into TourUltra::Step inside the car's own disjoint FVehicleState (zero globals, zero ABI change).
    struct FSubstepWetContact
    {
        double SurfaceWetness   = 0.0;
        double WaterDepthMm     = 0.0;
        double DryLineClearance = 0.0;
        double RubberDensity    = 0.0;
        double PaintFraction    = 0.0;
        bool   bValid           = false;
    };

    struct FState
    {
        double Debris = 0.; // max(WheelDebris[0..3]) summary for backward compatibility
        double WheelDebris[4] = {0., 0., 0., 0.};
        double Flatspot[4] = {0., 0., 0., 0.};
        double LockTime[4] = {0., 0., 0., 0.};
        double Spread = 0.; // left/right mu difference from split-mu/kerb
        bool bInitialized = false;
        // Wave 1B per-wheel substep wetness bridge (consumed by UltraDrive::Step; persisted in LastUsedWet for Record).
        FSubstepWetContact LiveSubstepWet[4];
        FSubstepWetContact LastUsedWet[4];
        double LiveWaterTempC   = 19.0;
        double LiveDryRoadTempC = 35.0;
        double LiveAmbientTempC = 22.0;
        bool   bLiveEnvValid    = false;
    };

    struct FStepInput
    {
        double SpeedMps = 0.;
        double Dt = 0.;
        double LoadN[4] = {};
        double SlipRatio[4] = {};
        double SlipAngleRad[4] = {}; // rad, per-wheel slip angle for lateral scrub-off
        double WheelSpeedMps[4] = {-1., -1., -1., -1.}; // m/s, < 0 falls back to SpeedMps
        int32 Surface[4] = {0, 0, 0, 0};
        double Kerb[4] = {0., 0., 0., 0.};
        double Wetness = 0.;
        double GradientDeg = 0.;
        double CrossSlopeDeg = 0.;
        double SurfaceTempC = 25.;
        // Wave 1B per-wheel wetness, water depth, rubber, paint & compound drain spec.
        double WheelWetness[4] = {-1., -1., -1., -1.};
        double WheelWaterDepthMm[4] = {-1., -1., -1., -1.};
        double WheelPressureKPa[4] = {0., 0., 0., 0.};
        double NominalLoadN[4] = {Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN,
            Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN};
        double WheelRubberDensity[4] = {0., 0., 0., 0.};
        double WheelPaintFraction[4] = {0., 0., 0., 0.};
        TourWetPhysics::FTireWetDrainSpec DrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
    };

    void ResetState(FState& State);
    double SurfaceMuFor(EBrakeSurface Surface, double Wetness, double SpeedMps, bool& bOutHydroplane);
    FEnvironmentOutput Evaluate(const FEnvironment& Env, double SpeedMps, const double LoadN[4]);
    FEnvironmentOutput Step(FState& State, const FStepInput& In);
    double GradientAccelMps2(double GradientDeg, double CrossSlopeDeg = 0.);
    double BrakingDistanceOnSurfaceM(double V0Mps, double V1Mps, double Mu, double Wetness,
        double GradientDeg, double MassKg, double Crr = .013, double DownArea = .48, double CdA = .72);
}
