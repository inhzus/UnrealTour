#pragma once
#include "CoreMinimal.h"
#include "TourBrakeAero.h"
#include "TourSurfaceTable.h"
#include "TourWetPhysics.h"

// Braking surface, gradient, wetness, kerb, off-track debris and lockup
// flat-spot model. Pure SI helper layer delegating surface friction & rolling
// resistance to the unified TourSurfaceTable SSOT so TourTire, TourSurface,
// TourBrakeSurface, UltraDrive, and AI share identical surface physics.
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
        Debris = 7,
        PavedRunoff = 8
    };
    inline constexpr int32 SurfaceCount = 9;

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
        inline constexpr double LegacyWetFilmDepthMm = 0.80;      // mm, typical wet-asphalt water film at Wetness == 1.0
        inline constexpr double LegacyFullWetDepthMm = 2.40;      // mm, soaked-asphalt scalar-wetness fallback (Wetness^2)
        inline constexpr double LegacyStandingWaterDepthMm = 4.0; // mm, standing-water puddle depth at Wetness == 1.0
        inline constexpr double HydroplaneWarnFactor = 0.08;      // dimensionless, H_p onset flagging bHydroplaning
        inline constexpr double DefaultNominalLoadN = 3500.0;     // N, fallback nominal corner load for stateless SurfaceMuFor
        // [Real] Standard gravitational acceleration & dry air density (SI).
        inline constexpr double StandardGravityMps2 = 9.81;                                          // m/s^2
        inline constexpr double AirDensityKgPerM3 = TourBrakeAero::Constants::DefaultAirDensityKgM3; // kg/m^3
        // [Tuned] Road gradient / cross-slope safety clamp (deg) & normal load / split-mu bounds.
        inline constexpr double MaxGradientDeg = 45.0;            // deg
        inline constexpr double MinNormalLoadScale = 0.30;        // dimensionless
        inline constexpr double MaxNormalLoadScale = 1.20;        // dimensionless
        inline constexpr double CrossSlopeMuGain = 0.12;          // dimensionless
        inline constexpr double MinCrossSlopeScale = 0.70;        // dimensionless
        inline constexpr double MaxCrossSlopeScale = 1.30;        // dimensionless
        // [Real/Estimated] Locked-wheel flat-spot buildup, recovery & grip-loss constants (SI).
        inline constexpr double FlatspotLockSlipThresh = 0.35;    // dimensionless, |kappa| above which tire flat-spots
        inline constexpr double FlatspotLockSpeedFloorMps = 3.0;  // m/s, minimum speed for lockup flat-spot abrasion
        inline constexpr double FlatspotDefaultRatePerS = 0.08;   // s^-1, asphalt lockup flat-spot accumulation rate
        inline constexpr double FlatspotDefaultRecoveryPerS = 0.004; // s^-1, clean-rolling flat-spot wear-down rate at reference speed
        inline constexpr double FlatspotRecoveryRefSpeedMps = 40.0;  // m/s (144 km/h), rolling speed matching reference flatspot wear-down [Real/Tuned]
        inline constexpr double FlatspotRecoveryMaxSpeedMult = 2.50; // dimensionless, upper clamp on high-speed rolling flatspot wear-down [Tuned]
        inline constexpr double FlatspotMaxGripLoss = 0.30;       // dimensionless, peak grip loss at Flatspot == 1
        inline constexpr double FlatspotMinGripScale = 0.60;      // dimensionless, lower clamp on flat-spot grip multiplier
        inline constexpr double FlatspotWarningThreshold = 0.30;  // dimensionless, warning flag threshold
        // [Estimated] Kerb contact threshold & brake-surface rumble buzz scaling (SI).
        inline constexpr double KerbActiveThreshold = 0.25;       // dimensionless
        inline constexpr double KerbRumbleSpeedRefMps = 60.0;     // m/s
        inline constexpr double KerbRumbleSpeedScaleMax = 1.60;   // dimensionless
        inline constexpr double KerbRumblePhaseTimeS = 0.013;     // s, fixed representative phase sample
        inline constexpr double KerbRumbleForceScale = 0.25;      // dimensionless
        // [Tuned] Stateless SurfaceMu & braking-distance integration bounds (SI).
        inline constexpr double MinSurfaceMuScale = 0.05;         // dimensionless
        inline constexpr double MaxSurfaceMuScale = 1.50;         // dimensionless
        inline constexpr double MinBrakeMassKg = 100.0;           // kg
        inline constexpr double DefaultBrakeMassKg = 2435.0;      // kg, SU7 Ultra reference curb mass
        inline constexpr double BrakeIntegrateDtS = 1.0 / 120.0;  // s, 120 Hz stop-distance integrator
        inline constexpr int32 BrakeIntegrateMaxSteps = 120 * 40; // 40 s upper integration cap
        inline constexpr double MinBrakeDecelMps2 = 0.10;         // m/s^2
        // [Real/Estimated] Consolidated struct & helper defaults (referenced from TourSurfaceTable SSOT where shared).
        inline constexpr double DefaultWetnessDerate = TourSurfaceTable::Constants::StandingWaterWetRetain; // dimensionless (0.85)
        inline constexpr double DefaultTrackTempC = 25.0;         // C
        inline constexpr double DefaultLiveWaterTempC = 19.0;     // C
        inline constexpr double DefaultLiveDryRoadTempC = 35.0;   // C
        inline constexpr double DefaultLiveAmbientTempC = 22.0;   // C
        inline constexpr double DefaultBrakeDownAreaM2 = 0.48;    // m^2, reference CL*A for BrakingDistanceOnSurfaceM
        inline constexpr double DefaultBrakeCdAM2 = 0.72;         // m^2, reference Cd*A for BrakingDistanceOnSurfaceM
    }

    struct FSurfaceBrakeSpec
    {
        double MuScale = 1.;
        double Rolling = TourSurfaceTable::Constants::DefaultRollingCrr;
        double WetnessDerate = Constants::DefaultWetnessDerate;
        double HydroplaneSpeedMps = TourSurfaceTable::Constants::DefaultHydroplaneSpeedMps;
        double KerbRumbleAmp = 0.;
        double KerbFreqHzPerMps = TourSurfaceTable::Constants::DefaultKerbFreqHzPerMps;
        double DebrisGainPerS = 0.;
        double CoolingScale = 1.;
        double LockFrictionLoss = 0.;
        double FlatspotRatePerS = 0.;
        double RecoveryPerS = 0.;
    };

    TourSurfaceTable::ETourSurfaceId ToSurfaceId(EBrakeSurface Surface);
    EBrakeSurface FromSurfaceId(TourSurfaceTable::ETourSurfaceId Id);
    const FSurfaceBrakeSpec& Lookup(EBrakeSurface Surface);
    const TCHAR* SurfaceName(EBrakeSurface Surface);

    struct FEnvironment
    {
        double Wetness = 0.;
        double TrackTempC = Constants::DefaultTrackTempC;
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
        // Physics 1.5: per-wheel tire wear [0..1] for wet-groove drainage degradation (default 0 => 0 ULP).
        double WheelWear[4] = {0., 0., 0., 0.};
    };

    struct FEnvironmentOutput
    {
        double MuScale[4] = {1., 1., 1., 1.};
        double SurfaceMu[4] = {1., 1., 1., 1.};
        double Rolling[4] = {
            TourSurfaceTable::Constants::DefaultRollingCrr, TourSurfaceTable::Constants::DefaultRollingCrr,
            TourSurfaceTable::Constants::DefaultRollingCrr, TourSurfaceTable::Constants::DefaultRollingCrr};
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
        double LiveWaterTempC   = Constants::DefaultLiveWaterTempC;
        double LiveDryRoadTempC = Constants::DefaultLiveDryRoadTempC;
        double LiveAmbientTempC = Constants::DefaultLiveAmbientTempC;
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
        double SurfaceTempC = Constants::DefaultTrackTempC;
        // Wave 1B per-wheel wetness, water depth, rubber, paint & compound drain spec.
        double WheelWetness[4] = {-1., -1., -1., -1.};
        double WheelWaterDepthMm[4] = {-1., -1., -1., -1.};
        double WheelPressureKPa[4] = {0., 0., 0., 0.};
        double NominalLoadN[4] = {Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN,
            Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN};
        double WheelRubberDensity[4] = {0., 0., 0., 0.};
        double WheelPaintFraction[4] = {0., 0., 0., 0.};
        TourWetPhysics::FTireWetDrainSpec DrainSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
        // Physics 1.5: per-wheel tire wear [0..1] for wet-groove drainage degradation (default 0 => 0 ULP).
        double WheelWear[4] = {0., 0., 0., 0.};
    };

    void ResetState(FState& State);
    double SurfaceMuFor(EBrakeSurface Surface, double Wetness, double SpeedMps, bool& bOutHydroplane);
    FEnvironmentOutput Evaluate(const FEnvironment& Env, double SpeedMps, const double LoadN[4]);
    FEnvironmentOutput Step(FState& State, const FStepInput& In);
    double GradientAccelMps2(double GradientDeg, double CrossSlopeDeg = 0.);
    double BrakingDistanceOnSurfaceM(double V0Mps, double V1Mps, double Mu, double Wetness,
        double GradientDeg, double MassKg,
        double Crr = TourSurfaceTable::Constants::DefaultRollingCrr,
        double DownArea = Constants::DefaultBrakeDownAreaM2,
        double CdA = Constants::DefaultBrakeCdAM2);
}
