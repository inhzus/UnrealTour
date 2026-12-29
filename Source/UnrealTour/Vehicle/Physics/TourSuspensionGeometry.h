#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"

// Stage 4 suspension geometry and 3D rigid-body helpers. Pure calculations,
// SI units, deterministic, no UObject/world access. The double-wishbone solver
// runs corner-local coordinates: X forward, Y outward from the vehicle
// centreline, Z up, with the static wheel centre at the origin.
namespace TourSuspension
{
    // [Tuned] Minimum half-track safety floor (m) for front-view roll-center intersection.
    inline constexpr double MinTrackHalfM = 0.50; // m

    // Named SI default hardpoints, chassis & unsprung parameter constants (zero inline magic floats).
    namespace Constants
    {
        inline constexpr double CmToM = 0.01;                         // m/cm, [Real] Unreal cm to SI m
        inline constexpr double HalfTrackCmToTrackM = 0.02;           // m/cm, [Real] half-track cm to full track m
        inline constexpr double DefaultUpperInnerFrontX = 0.05;       // m, [Estimated/Tuned] SU7 front double-wishbone default
        inline constexpr double DefaultUpperInnerRearX = 0.25;        // m, [Estimated/Tuned]
        inline constexpr double DefaultUpperInnerY = -0.36;           // m, [Estimated/Tuned]
        inline constexpr double DefaultUpperInnerZ = 0.14;            // m, [Estimated/Tuned]
        inline constexpr double DefaultUpperOuterX = -0.02;           // m, [Estimated/Tuned]
        inline constexpr double DefaultUpperOuterY = -0.02;           // m, [Estimated/Tuned]
        inline constexpr double DefaultUpperOuterZ = 0.155;           // m, [Estimated/Tuned]
        inline constexpr double DefaultLowerInnerFrontX = -0.30;      // m, [Estimated/Tuned]
        inline constexpr double DefaultLowerInnerRearX = -0.10;       // m, [Estimated/Tuned]
        inline constexpr double DefaultLowerInnerY = -0.42;           // m, [Estimated/Tuned]
        inline constexpr double DefaultLowerInnerZ = -0.10;           // m, [Estimated/Tuned]
        inline constexpr double DefaultLowerOuterZ = -0.12;           // m, [Estimated/Tuned]
        inline constexpr double DefaultTieRodInnerX = -0.20;          // m, [Estimated/Tuned]
        inline constexpr double DefaultTieRodInnerY = -0.55;          // m, [Estimated/Tuned]
        inline constexpr double DefaultTieRodInnerZ = 0.02;           // m, [Estimated/Tuned]
        inline constexpr double DefaultTieRodOuterX = -0.18;          // m, [Estimated/Tuned]
        inline constexpr double DefaultTieRodOuterY = -0.12;          // m, [Estimated/Tuned]
        inline constexpr double DefaultTieRodOuterZ = 0.02;           // m, [Estimated/Tuned]
        inline constexpr double DefaultTireRadiusM = 0.350;           // m, [Real] SU7 21" tire rolling radius
        inline constexpr double DefaultBrakeShare = 0.62;             // dimensionless, [Real] SU7 front brake bias
        inline constexpr double DefaultDriveShare = 0.38;             // dimensionless, [Estimated] default axle drive share
        inline constexpr double DefaultWheelbaseM = 3.0;              // m, [Real] SU7 nominal wheelbase
        inline constexpr double DefaultTrackM = 1.70;                 // m, [Real] SU7 nominal track width
        inline constexpr double DefaultCgHeightM = 0.45;              // m, [Real/Estimated] SU7 CG height
        inline constexpr double DefaultStaticRideHeightM = 0.50;      // m, [Real] chassis origin above ground
        inline constexpr double DefaultTravelLimitM = 0.12;           // m, [Real] suspension bump/droop stroke limit
        inline constexpr double DefaultUnsprungMassKg = 45.0;         // kg, [Real] default corner unsprung mass
        inline constexpr double DefaultUnsprungTireRateNPerM = 220000.0; // N/m, [Real] default radial tire rate
        inline constexpr double DefaultUnsprungTireDampNsPerM = 900.0;// N*s/m, [Estimated] standalone StepUnsprung sidewall damping
        inline constexpr double DefaultUnsprungWheelRateNPerM = 51000.0; // N/m, [Estimated] default SU7 base wheel rate
        inline constexpr double DefaultUnsprungDamperRateNsPerM = 4400.0;// N*s/m, [Estimated] default SU7 base damper rate
        inline constexpr double DefaultUnsprungStaticLoadN = 6000.0;  // N, [Estimated] default static corner load
    }

    struct FHardpoints
    {
        FVector UpperInnerFront = FVector(Constants::DefaultUpperInnerFrontX, Constants::DefaultUpperInnerY, Constants::DefaultUpperInnerZ);
        FVector UpperInnerRear = FVector(Constants::DefaultUpperInnerRearX, Constants::DefaultUpperInnerY, Constants::DefaultUpperInnerZ);
        FVector UpperOuter = FVector(Constants::DefaultUpperOuterX, Constants::DefaultUpperOuterY, Constants::DefaultUpperOuterZ);
        FVector LowerInnerFront = FVector(Constants::DefaultLowerInnerFrontX, Constants::DefaultLowerInnerY, Constants::DefaultLowerInnerZ);
        FVector LowerInnerRear = FVector(Constants::DefaultLowerInnerRearX, Constants::DefaultLowerInnerY, Constants::DefaultLowerInnerZ);
        FVector LowerOuter = FVector(0., 0., Constants::DefaultLowerOuterZ);
        // Rear-mounted tie-rod geometry (X < 0 behind upright) so bump compression
        // produces true geometric bump toe-in (+ToeRad = front of wheel rotates inboard -Y).
        FVector TieRodInner = FVector(Constants::DefaultTieRodInnerX, Constants::DefaultTieRodInnerY, Constants::DefaultTieRodInnerZ);
        FVector TieRodOuter = FVector(Constants::DefaultTieRodOuterX, Constants::DefaultTieRodOuterY, Constants::DefaultTieRodOuterZ);
        FVector WheelCenter = FVector::ZeroVector;
        bool bFront = true;
        double TireRadiusM = Constants::DefaultTireRadiusM;
        double BrakeShare = Constants::DefaultBrakeShare;
        double DriveShare = Constants::DefaultDriveShare; // fraction of drive torque handled by this axle
        double WheelbaseM = Constants::DefaultWheelbaseM; // m, vehicle wheelbase for side-view anti-dive/squat
        double TrackHalfM = Constants::CmToM * SU7Layout.HalfTrack; // m, [Real] axle half-track width for front-view roll-center height
        double CgHeightM = Constants::DefaultCgHeightM;  // m, CG height above ground for anti-dive/squat
        double BumpTravelM = Constants::DefaultTravelLimitM, DroopTravelM = Constants::DefaultTravelLimitM;
    };

    struct FKinematics
    {
        double TravelM=0.;
        double CamberRad=0.;
        double ToeRad=0.; // rad, positive = geometric toe-in (front of right wheel rotates inboard -Y)
        double CasterRad=0.;
        double KingpinInclRad=0.; // rad, positive = upper ball joint inboard (-Y) of lower ball joint
        double ScrubRadiusM=0., TrailM=0.;
        double MotionRatio=1., WheelRateScale=1.;
        double TrackChangeM=0.;
        double RollCenterHeightM=0., InstantCenterY=0., InstantCenterZ=0.;
        double AntiDivePct=0., AntiSquatPct=0.;
        double WheelCenterZ=0.;
    };

    struct FCornerGeometry
    {
        FHardpoints Hardpoints;
        FKinematics AtTravel(double TravelM) const;
        FKinematics Static() const { return AtTravel(0.); }
    };

    // Named SI Porsche 911 GT3 R (992) chassis & hardpoint geometry constants
    // (front double-wishbone new for 992 + rear 5-link multi-link equivalent,
    // corner-local frame: X forward, Y outward, Z up, static wheel center at origin).
    namespace Porsche992Geom
    {
        inline constexpr double WheelbaseM=2.519;                                   // m, [Real] 992 GT3 R wheelbase (Model-Spec.md)
        inline constexpr double TrackFrontM=0.02*Porsche992GT3RLayout.HalfTrack;    // m, [Real] 1.630 m symmetric front hub track (single source of truth)
        inline constexpr double TrackRearM=0.02*Porsche992GT3RLayout.HalfTrack;     // m, [Real] 1.630 m symmetric rear hub track (single source of truth)
        inline constexpr double CgHeightM=0.410;         // m, [Real/Estimated] flat-6 boxer CG height
        inline constexpr double StaticRideHeightM=0.50;  // m, [Real] chassis origin above ground plane
        inline constexpr double TireRadiusM=0.340;       // m, [Real] normalized 680 mm tire rolling radius
        inline constexpr double FrontBrakeShare=0.575;   // dimensionless, [Real] 992 rear-engine 57.5% front brake bias
        inline constexpr double RearBrakeShare=0.425;    // dimensionless, [Real] 992 rear-engine 42.5% rear brake bias
        inline constexpr double FrontDriveShare=0.0;     // dimensionless, [Real] RWD front drive share
        inline constexpr double RearDriveShare=1.0;      // dimensionless, [Real] RWD rear drive share

        // Front double-wishbone hardpoints (m): ~-1.17 deg camber @ +40 mm bump,
        // ~6.86 deg caster, ~22.85% front anti-dive, ~0.047 m static RC, <0.01 deg bump steer.
        inline constexpr double FrontUpperInnerFrontX=-0.270;   // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerRearX=-0.070;    // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerY=-0.248;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerZ=0.1255;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterX=-0.0325;       // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterY=-0.020;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterZ=0.152;         // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerFrontX=-0.290;   // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerRearX=-0.090;    // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerY=-0.440;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerZ=-0.1275;       // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterX=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterY=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterZ=-0.118;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerX=-0.160;       // m, [Estimated/Tuned] rear-steer rack tie rod inner X
        inline constexpr double FrontTieRodInnerY=-0.350;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerZ=-0.022;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterX=-0.150;       // m, [Estimated/Tuned] rear-steer rack tie rod outer X
        inline constexpr double FrontTieRodOuterY=-0.090;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterZ=-0.008;       // m, [Estimated/Tuned]

        // Rear 5-link multi-link equivalent hardpoints (m): ~-0.75 deg camber @ +40 mm bump,
        // ~+0.184 deg progressive bump toe-in @ +40 mm, ~27.94% RWD anti-squat.
        inline constexpr double RearUpperInnerFrontX=-0.250;    // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerRearX=-0.050;     // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerY=-0.312;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerZ=0.1305;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterX=-0.015;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterY=-0.020;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterZ=0.156;          // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerFrontX=-0.270;    // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerRearX=-0.070;     // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerY=-0.450;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerZ=-0.1280;        // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterX=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterY=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterZ=-0.118;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerX=-0.180;        // m, [Estimated/Tuned] rear-mounted toe-control link inner X (bump toe-in)
        inline constexpr double RearTieRodInnerY=-0.400;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerZ=-0.0035;       // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterX=-0.170;        // m, [Estimated/Tuned] rear-mounted toe-control link outer X (bump toe-in)
        inline constexpr double RearTieRodOuterY=-0.100;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterZ=0.006;         // m, [Estimated/Tuned]
    }

    // Named SI Mercedes-AMG GT3 Evo front-mid double-wishbone F/R kinematics constants
    // (2,625 mm WB, 1,640 mm unified track, 0.440 m CG, 64.5/35.5 brake bias, stronger front anti-dive
    // for 51/49 heavy-nose braking stability).
    namespace MercedesAmgGeom
    {
        inline constexpr double WheelbaseM=2.625;                                       // m, [Real] AMG GT3 Evo wheelbase
        inline constexpr double TrackFrontM=0.02*MercedesAmgGt3EvoLayout.HalfTrack;     // m, [Real] 1.640 m unified AMG GT3 Evo front track
        inline constexpr double TrackRearM=0.02*MercedesAmgGt3EvoLayout.HalfTrack;      // m, [Real] 1.640 m unified AMG GT3 Evo rear track
        inline constexpr double CgHeightM=0.440;         // m, [Real/Estimated] front-mid 6.2L V8 CG height
        inline constexpr double StaticRideHeightM=0.50;  // m, [Real] chassis origin above ground plane
        inline constexpr double TireRadiusM=0.340;       // m, [Real] normalized tire rolling radius
        inline constexpr double FrontBrakeShare=0.645;   // dimensionless, [Real] 64.5% front brake bias for 51/49 front-mid split
        inline constexpr double RearBrakeShare=0.355;    // dimensionless, [Real] 35.5% rear brake bias
        inline constexpr double FrontDriveShare=0.0;     // dimensionless, [Real] RWD front drive share
        inline constexpr double RearDriveShare=1.0;      // dimensionless, [Real] RWD rear drive share

        inline constexpr double FrontUpperInnerFrontX=-0.275;   // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerRearX=-0.075;    // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerY=-0.265;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerZ=0.129;         // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterX=-0.031;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterY=-0.020;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterZ=0.153;         // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerFrontX=-0.295;   // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerRearX=-0.095;    // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerY=-0.450;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerZ=-0.128;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterX=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterY=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterZ=-0.118;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerX=-0.175;       // m, [Estimated/Tuned] rear-steer rack tie rod inner X
        inline constexpr double FrontTieRodInnerY=-0.470;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerZ=0.016;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterX=-0.155;       // m, [Estimated/Tuned] rear-steer rack tie rod outer X
        inline constexpr double FrontTieRodOuterY=-0.110;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterZ=0.014;        // m, [Estimated/Tuned]

        inline constexpr double RearUpperInnerFrontX=-0.245;    // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerRearX=-0.045;     // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerY=-0.345;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerZ=0.135;          // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterX=-0.014;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterY=-0.020;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterZ=0.156;          // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerFrontX=-0.265;    // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerRearX=-0.065;     // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerY=-0.455;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerZ=-0.128;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterX=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterY=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterZ=-0.118;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerX=-0.195;        // m, [Estimated/Tuned] rear-mounted toe-control link inner X (bump toe-in)
        inline constexpr double RearTieRodInnerY=-0.485;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerZ=0.024;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterX=-0.175;        // m, [Estimated/Tuned] rear-mounted toe-control link outer X (bump toe-in)
        inline constexpr double RearTieRodOuterY=-0.110;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterZ=0.019;         // m, [Estimated/Tuned]
    }

    // Named SI BMW M4 GT3 long-wheelbase (2,917 mm) front-engine 50/50 kinematics constants
    // (1,630 mm unified track, 0.450 m CG, 63.5/36.5 brake bias, high-stability caster & progressive anti-dive).
    namespace BmwM4Geom
    {
        inline constexpr double WheelbaseM=2.917;                                   // m, [Real] BMW M4 GT3 long wheelbase
        inline constexpr double TrackFrontM=0.02*BmwM4Gt3Layout.HalfTrack;          // m, [Real] 1.630 m unified BMW M4 GT3 front track
        inline constexpr double TrackRearM=0.02*BmwM4Gt3Layout.HalfTrack;           // m, [Real] 1.630 m unified BMW M4 GT3 rear track
        inline constexpr double CgHeightM=0.450;         // m, [Real/Estimated] front-engine 3.0L I6 CG height
        inline constexpr double StaticRideHeightM=0.50;  // m, [Real] chassis origin above ground plane
        inline constexpr double TireRadiusM=0.340;       // m, [Real] normalized tire rolling radius
        inline constexpr double FrontBrakeShare=0.635;   // dimensionless, [Real] 63.5% front brake bias for 50/50 long-WB split
        inline constexpr double RearBrakeShare=0.365;    // dimensionless, [Real] 36.5% rear brake bias
        inline constexpr double FrontDriveShare=0.0;     // dimensionless, [Real] RWD front drive share
        inline constexpr double RearDriveShare=1.0;      // dimensionless, [Real] RWD rear drive share

        inline constexpr double FrontUpperInnerFrontX=-0.270;   // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerRearX=-0.070;    // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerY=-0.272;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerZ=0.130;         // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterX=-0.032;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterY=-0.020;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterZ=0.153;         // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerFrontX=-0.290;   // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerRearX=-0.090;    // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerY=-0.455;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerZ=-0.128;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterX=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterY=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterZ=-0.118;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerX=-0.180;       // m, [Estimated/Tuned] rear-steer rack tie rod inner X
        inline constexpr double FrontTieRodInnerY=-0.475;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerZ=0.017;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterX=-0.160;       // m, [Estimated/Tuned] rear-steer rack tie rod outer X
        inline constexpr double FrontTieRodOuterY=-0.110;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterZ=0.015;        // m, [Estimated/Tuned]

        inline constexpr double RearUpperInnerFrontX=-0.240;    // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerRearX=-0.040;     // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerY=-0.350;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerZ=0.135;          // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterX=-0.014;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterY=-0.020;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterZ=0.156;          // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerFrontX=-0.260;    // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerRearX=-0.060;     // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerY=-0.460;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerZ=-0.128;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterX=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterY=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterZ=-0.118;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerX=-0.200;        // m, [Estimated/Tuned] rear-mounted toe-control link inner X (bump toe-in)
        inline constexpr double RearTieRodInnerY=-0.490;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerZ=0.024;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterX=-0.180;        // m, [Estimated/Tuned] rear-mounted toe-control link outer X (bump toe-in)
        inline constexpr double RearTieRodOuterY=-0.110;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterZ=0.019;         // m, [Estimated/Tuned]
    }

    // Named SI McLaren 720S GT3 carbon MonoCage II mid-engine double-wishbone kinematics constants
    // (2,670 mm WB, 1,650 mm unified track, 0.400 m low CG, 60.5/39.5 brake bias, crisp high-camber-gain front).
    namespace McLaren720SGeom
    {
        inline constexpr double WheelbaseM=2.670;                                   // m, [Real] McLaren 720S GT3 wheelbase
        inline constexpr double TrackFrontM=0.02*McLaren720SGt3Layout.HalfTrack;    // m, [Real] 1.650 m unified McLaren 720S GT3 front track
        inline constexpr double TrackRearM=0.02*McLaren720SGt3Layout.HalfTrack;     // m, [Real] 1.650 m unified McLaren 720S GT3 rear track
        inline constexpr double CgHeightM=0.400;         // m, [Real/Estimated] carbon MonoCage II low CG height
        inline constexpr double StaticRideHeightM=0.50;  // m, [Real] chassis origin above ground plane
        inline constexpr double TireRadiusM=0.340;       // m, [Real] normalized tire rolling radius
        inline constexpr double FrontBrakeShare=0.605;   // dimensionless, [Real] 60.5% front brake bias for 42/58 mid-engine split
        inline constexpr double RearBrakeShare=0.395;    // dimensionless, [Real] 39.5% rear brake bias
        inline constexpr double FrontDriveShare=0.0;     // dimensionless, [Real] RWD front drive share
        inline constexpr double RearDriveShare=1.0;      // dimensionless, [Real] RWD rear drive share

        inline constexpr double FrontUpperInnerFrontX=-0.262;   // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerRearX=-0.062;    // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerY=-0.252;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperInnerZ=0.127;         // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterX=-0.0315;       // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterY=-0.020;        // m, [Estimated/Tuned]
        inline constexpr double FrontUpperOuterZ=0.152;         // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerFrontX=-0.282;   // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerRearX=-0.082;    // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerY=-0.445;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerInnerZ=-0.128;        // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterX=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterY=0.0;           // m, [Estimated/Tuned]
        inline constexpr double FrontLowerOuterZ=-0.118;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerX=-0.175;       // m, [Estimated/Tuned] rear-steer rack tie rod inner X
        inline constexpr double FrontTieRodInnerY=-0.460;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerZ=0.017;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterX=-0.155;       // m, [Estimated/Tuned] rear-steer rack tie rod outer X
        inline constexpr double FrontTieRodOuterY=-0.105;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterZ=0.015;        // m, [Estimated/Tuned]

        inline constexpr double RearUpperInnerFrontX=-0.242;    // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerRearX=-0.042;     // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerY=-0.335;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperInnerZ=0.133;          // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterX=-0.015;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterY=-0.020;         // m, [Estimated/Tuned]
        inline constexpr double RearUpperOuterZ=0.156;          // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerFrontX=-0.262;    // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerRearX=-0.062;     // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerY=-0.450;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerInnerZ=-0.128;         // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterX=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterY=0.0;            // m, [Estimated/Tuned]
        inline constexpr double RearLowerOuterZ=-0.118;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerX=-0.195;        // m, [Estimated/Tuned] rear-mounted toe-control link inner X (bump toe-in)
        inline constexpr double RearTieRodInnerY=-0.480;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerZ=0.025;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterX=-0.175;        // m, [Estimated/Tuned] rear-mounted toe-control link outer X (bump toe-in)
        inline constexpr double RearTieRodOuterY=-0.108;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterZ=0.020;         // m, [Estimated/Tuned]
    }

    struct FVehicleGeometry
    {
        FCornerGeometry FrontLeft,FrontRight,RearLeft,RearRight;
        double WheelbaseM=Constants::DefaultWheelbaseM;
        double TrackFrontM=Constants::DefaultTrackM, TrackRearM=Constants::DefaultTrackM;
        double CgHeightM=Constants::DefaultCgHeightM, StaticRideHeightM=Constants::DefaultStaticRideHeightM;
        const FCornerGeometry& Corner(int32 Wheel) const; // 0 FL, 1 FR, 2 RL, 3 RR
        FKinematics Kinematics(int32 Wheel,double TravelM) const;
        double AxleRollCenterHeight(bool bFront,double LeftTravel,double RightTravel) const;
        static FVehicleGeometry MakeSU7();
        static FVehicleGeometry MakeGT3();
        static FVehicleGeometry MakePorsche992GT3R();
        static FVehicleGeometry MakeMercedesAmgGT3Evo();
        static FVehicleGeometry MakeBmwM4GT3();
        static FVehicleGeometry MakeMcLaren720SGT3();
        static FVehicleGeometry MakeForVehicle(ETourVehicleId Id);
    };

    // 3D rigid-body mass properties. Box inertia plus parallel-axis terms for
    // an elevated CG; returned tensor is symmetric positive definite.
    FVector ComputeBoxInertia(double MassKg,double LengthM,double WidthM,double HeightM);
    FMatrix ComputeInertiaTensor(double MassKg,const FVector& HalfExtents,const FVector& CgOffset=FVector::ZeroVector);

    // Unsprung corner dynamics (wheel hop) with tire and suspension dampers.
    struct FUnsprungParams
    {
        double MassKg=Constants::DefaultUnsprungMassKg;
        double TireRateNPerM=Constants::DefaultUnsprungTireRateNPerM;
        double TireDampNsPerM=Constants::DefaultUnsprungTireDampNsPerM;
        double WheelRateNPerM=Constants::DefaultUnsprungWheelRateNPerM;
        double DamperRateNsPerM=Constants::DefaultUnsprungDamperRateNsPerM;
        double StaticLoadN=Constants::DefaultUnsprungStaticLoadN;
        double BumpTravelM=Constants::DefaultTravelLimitM, DroopTravelM=Constants::DefaultTravelLimitM;
    };
    struct FUnsprungState
    {
        double Z=0., Vz=0., LoadN=0., TravelM=0.;
        void Reset(){Z=Vz=LoadN=TravelM=0.;}
    };
    // Named SI unsprung hard-stop defaults matching TourVehicle::Unsprung.
    inline constexpr double UnsprungStopRateMultiplier=8.0;     // [Estimated] dimensionless, hard stop stiffness multiplier
    inline constexpr double UnsprungOverTravelMarginM=0.02;     // [Estimated] m, max hub over-travel past bump/droop limit
    inline constexpr double UnsprungMinStopBaseRateNPerM=1000.; // [Tuned] N/m, min stop base stiffness floor

    // RoadZ/body Z/body Vz are in metres relative to the corner reference at
    // zero travel. Integrates semi-implicitly with substeps <= 1/960 s and
    // returns the tire contact load (never negative).
    FUnsprungState StepUnsprung(FUnsprungState& State,double RoadZ,double BodyZ,double BodyVz,
        const FUnsprungParams& Params,double Dt);

    // Production 960 Hz coupled unsprung hub step using the vehicle's exact
    // nonlinear suspension force (spring + digressive damper + bump stop +
    // ARB + heave packer) and exact tangent stiffness/damping. Coordinates
    // RoadZ, BodyZ (= Mount.Z - 0.50), and HubZ are in matching world Z so any
    // track elevation is invariant. Unconditionally stable via linearized
    // implicit Euler; returns tire-to-road contact load (>= 0).
    double StepUnsprungCoupled(double& InOutHubZ,double& InOutHubVz,
        bool bHasGround,double RoadZ,double RoadVz,double BodyZ,double BodyVz,
        double StaticLoadN,double SuspForceN,double SuspTangentK,double SuspTangentC,
        double MassKg,double TireRateNPerM,double TireDampNsPerM,
        double TravelLimitM,double StopRateMultiplier,double OverTravelMarginM,double Dt);
}
