#pragma once
#include "CoreMinimal.h"
#include "TourSurfaceTable.h"

// Stage 9 track/surface contact and environment physics: material table
// (delegating to unified TourSurfaceTable SSOT), slope/camber load transfer,
// kerb rumble, floor contact limit, barrier restitution/friction, surface
// classification and wetness response. Pure deterministic SI calculations with
// no UObject/world access.
namespace TourSurface
{
    namespace Constants
    {
        // [Real/Calibrated] Painted FIA concrete kerb wet sensitivity (delegated to TourSurfaceTable SSOT).
        inline constexpr double KerbWetSensitivity = TourSurfaceTable::Constants::KerbWetSensitivity;           // dimensionless
        // [Real/Calibrated] Acrylic track-edge white line wet sensitivity (delegated to TourSurfaceTable SSOT).
        inline constexpr double PaintedWetSensitivity = TourSurfaceTable::Constants::PaintedWetSensitivity;     // dimensionless
        // [Real/Calibrated] Fallback water-film depth proxy (mm) when FEnvironment omits explicit WaterDepthMm.
        inline constexpr double LegacyWetFilmDepthProxyMm = TourSurfaceTable::Constants::LegacyWetFilmDepthProxyMm; // mm
        // [Real/Calibrated] Minimum wet-asphalt proxy wetness floor when FEnvironment omits WaterDepthMm.
        inline constexpr double LegacyWetAsphaltMinWetFloor = 0.50; // dimensionless
        // [Real] Reference track surface temperature for mild thermal grip shift (C).
        inline constexpr double TrackTempRefC = 35.0; // C
        // [Real/Estimated] Temperature span for bounded +/-2.5% track-temp grip shift (C).
        inline constexpr double TrackTempHalfSpanC = 60.0; // C
        // [Real/Estimated] Maximum fractional grip shift from track surface temperature.
        inline constexpr double TrackTempGripShiftMax = 0.025; // dimensionless
        // [Real] Standard gravitational acceleration fallback (m/s^2).
        inline constexpr double StandardGravityMps2 = 9.81; // m/s^2
        // [Tuned] Slope angle safety clamp (rad, ~45.8 deg) & combined-slope cos clamp (rad).
        inline constexpr double MaxSlopeAngleRad = 0.80; // rad
        inline constexpr double MaxCombinedSlopeRad = 1.40; // rad
        // [Real/Estimated] Reference speed (m/s) & bounds for kerb rumble frequency/amplitude scaling.
        inline constexpr double KerbRefSpeedMps = 30.0; // m/s
        inline constexpr double KerbFreqScaleMin = 0.25; // dimensionless
        inline constexpr double KerbFreqScaleMax = 3.00; // dimensionless
        inline constexpr double KerbAmpSpeedRatioMax = 2.50; // dimensionless
        inline constexpr double KerbAmpMaxM = 0.060; // m
        // [Estimated] Kerb vertical buzz force fractions of wheel load (sin/cos phase & cap).
        inline constexpr double KerbForceSinFraction = 0.25; // dimensionless
        inline constexpr double KerbForceCosFraction = 0.08; // dimensionless
        inline constexpr double KerbForceMaxFraction = 0.50; // dimensionless
        // [Tuned] Floor contact attitude clamps, defaults & drag velocity ramp (SI).
        inline constexpr double DefaultNominalRideHeightM = 0.10; // m
        inline constexpr double MinWheelbaseM = 0.50; // m
        inline constexpr double DefaultWheelbaseM = 3.00; // m
        inline constexpr double MaxAttitudeAngleRad = 0.25; // rad
        inline constexpr double MinFloorClearanceM = 0.001; // m
        inline constexpr double DefaultFloorClearanceM = 0.025; // m
        inline constexpr double DefaultFloorStiffnessNPerM = 180000.0; // N/m
        inline constexpr double DefaultFloorDamperNsPerM = 9000.0; // N*s/m
        inline constexpr double DefaultFloorMaxForceN = 60000.0; // N
        inline constexpr double DefaultFloorFrictionMu = 0.55; // dimensionless
        inline constexpr double DefaultTrackM = 1.70; // m
        inline constexpr double DefaultCgFromFrontM = 1.55; // m
        inline constexpr double DefaultAmbientTempC = 25.0; // C
        inline constexpr double DefaultSurfaceRestitution = 0.20; // dimensionless
        inline constexpr double MaxFloorFrictionMu = 1.50; // dimensionless
        inline constexpr double FloorDragSpeedRampMps = 2.0; // m/s
        inline constexpr double FloorMaxDragMultiplier = 1.50; // dimensionless
        // [Real/Estimated] Barrier impact restitution upper bound & tangential friction cap.
        inline constexpr double MaxBarrierRestitution = 0.60; // dimensionless
        inline constexpr double MaxBarrierFriction = 1.00; // dimensionless
        inline constexpr double MinBarrierMassKg = 1.0e-3; // kg
        // [Tuned] Kerb surface classification threshold.
        inline constexpr double KerbClassifyThreshold = 0.50; // dimensionless
    }

    enum class ESurface : uint8
    {
        Asphalt=0, Kerb=1, Grass=2, Gravel=3, WetAsphalt=4, Painted=5, Wall=6, PavedRunoff=7, Count=8
    };
    struct FSurfaceMaterial
    {
        double Mu=TourSurfaceTable::Constants::ReferenceDryMu;
        double RollingResistance=TourSurfaceTable::Table[0].RollingCrr;
        double RelaxScale=1.;
        double KerbRumbleM=0.;
        double KerbFreqHz=0.;
        double WetSensitivity=0.;
        double Restitution=Constants::DefaultSurfaceRestitution;
        double WallFriction=TourSurfaceTable::Constants::DefaultWallFriction;
    };
    struct FEnvironment
    {
        double Wetness=0.;       // 0 dry .. 1 standing wet
        double AmbientC=Constants::DefaultAmbientTempC;
        double TrackTempC=Constants::TrackTempRefC;
        double RubberLevel=0.;   // 0 clean .. 1 rubbered
        double WaterDepthMm=-1.; // mm, < 0 derives proxy depth from Wetness for wet rubber-line inversion
    };
    TourSurfaceTable::ETourSurfaceId ToSurfaceId(ESurface S);
    ESurface FromSurfaceId(TourSurfaceTable::ETourSurfaceId Id);
    int32 SurfaceIndex(ESurface S);
    FSurfaceMaterial Lookup(ESurface S,double Wetness=0.,const FEnvironment* Env=nullptr);
    ESurface Classify(bool bPaved,double KerbAmount,double BeyondEdge,bool bGravel=false);
    FSurfaceMaterial EffectiveMaterial(ESurface S,const FEnvironment& Env);

    // Straight incline: returns downhill acceleration, normal load and
    // effective friction capacity for a vehicle on a slope.
    struct FSlopeResult
    {
        double DownhillAccelMps2=0., NormalLoadN=0., FrictionCapacityN=0., LateralAccelMps2=0.;
    };
    FSlopeResult EvaluateSlope(double MassKg,double SlopeRad,double Mu,double Gravity=Constants::StandardGravityMps2,
        double LateralSlopeRad=0.);

    // Kerb rumble: vertical speed/force oscillation proportional to surface
    // amplitude and vehicle speed, zero off kerbs.
    struct FKerbRumble
    {
        double FrequencyHz=0., AmplitudeM=0., VerticalSpeedMps=0., VerticalForceN=0.;
    };
    FKerbRumble EvaluateKerb(ESurface S,double SpeedMps,double PhaseRad,double LoadN,double TimeS=0.);

    // Floor/splitter contact limit. Ride heights are evaluated at each axle
    // from pitch/roll; contact engages progressively below ClearanceM and is
    // clamped so the floor cannot penetrate the nominal limit.
    struct FFloorConfig
    {
        double ClearanceM=Constants::DefaultFloorClearanceM;
        double StiffnessNPerM=Constants::DefaultFloorStiffnessNPerM;
        double DamperNsPerM=Constants::DefaultFloorDamperNsPerM;
        double MaxForceN=Constants::DefaultFloorMaxForceN;
        double FrictionMu=Constants::DefaultFloorFrictionMu;
        double WheelbaseM=Constants::DefaultWheelbaseM, TrackM=Constants::DefaultTrackM, CgFromFrontM=Constants::DefaultCgFromFrontM;
    };
    struct FFloorResult
    {
        bool bTouching=false;
        double FrontRideHeightM=0., RearRideHeightM=0.;
        double FrontForceN=0., RearForceN=0., NormalForceN=0., DragForceN=0.;
    };
    FFloorResult EvaluateFloor(double NominalRideHeightM,double PitchRad,double RollRad,
        double VerticalSpeedMps,double ForwardSpeedMps,const FFloorConfig& C=FFloorConfig());

    // Barrier/collision response. Returns post-impact velocity; restitution is
    // bounded to [0,0.6] and tangential friction slows the sliding component
    // without adding energy.
    struct FBarrierResult
    {
        FVector Velocity=FVector::ZeroVector;
        double NormalImpulseJ=0., TangentialImpulseJ=0., EnergyLossJ=0.;
    };
    FBarrierResult ReflectBarrier(const FVector& Velocity,const FVector& Normal,
        double MassKg,double Restitution,double Friction);
}
