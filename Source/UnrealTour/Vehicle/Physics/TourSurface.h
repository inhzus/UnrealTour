#pragma once
#include "CoreMinimal.h"

// Stage 9 track/surface contact and environment physics: material table,
// slope/camber load transfer, kerb rumble, floor contact limit, barrier
// restitution/friction, surface classification and wetness response. Pure
// deterministic SI calculations with no UObject/world access.
namespace TourSurface
{
    namespace Constants
    {
        // [Real/Calibrated] Painted FIA concrete kerb wet sensitivity (1.08 * (1 - 0.42) = 0.626 in [0.62, 0.68]).
        inline constexpr double KerbWetSensitivity = 0.42;           // dimensionless
        // [Real/Calibrated] Acrylic track-edge white line wet sensitivity (1.02 * (1 - 0.43) = 0.581 in [0.56, 0.62]).
        inline constexpr double PaintedWetSensitivity = 0.43;        // dimensionless
        // [Real/Calibrated] Fallback water-film depth proxy (mm) when FEnvironment omits explicit WaterDepthMm.
        inline constexpr double LegacyWetFilmDepthProxyMm = 0.50;    // mm
    }

    enum class ESurface : uint8
    {
        Asphalt=0, Kerb=1, Grass=2, Gravel=3, WetAsphalt=4, Painted=5, Wall=6, Count=7
    };
    struct FSurfaceMaterial
    {
        double Mu=1.22;
        double RollingResistance=.013;
        double RelaxScale=1.;
        double KerbRumbleM=0.;
        double KerbFreqHz=0.;
        double WetSensitivity=0.;
        double Restitution=.2;
        double WallFriction=.4;
    };
    struct FEnvironment
    {
        double Wetness=0.;       // 0 dry .. 1 standing wet
        double AmbientC=25.;
        double TrackTempC=35.;
        double RubberLevel=0.;   // 0 clean .. 1 rubbered
        double WaterDepthMm=-1.; // mm, < 0 derives proxy depth from Wetness for wet rubber-line inversion
    };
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
    FSlopeResult EvaluateSlope(double MassKg,double SlopeRad,double Mu,double Gravity=9.81,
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
        double ClearanceM=.025;
        double StiffnessNPerM=180000.;
        double DamperNsPerM=9000.;
        double MaxForceN=60000.;
        double FrictionMu=.55;
        double WheelbaseM=3.0, TrackM=1.70, CgFromFrontM=1.55;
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
