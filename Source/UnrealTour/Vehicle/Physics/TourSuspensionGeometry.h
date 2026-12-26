#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"

// Stage 4 suspension geometry and 3D rigid-body helpers. Pure calculations,
// SI units, deterministic, no UObject/world access. The double-wishbone solver
// runs corner-local coordinates: X forward, Y outward from the vehicle
// centreline, Z up, with the static wheel centre at the origin.
namespace TourSuspension
{
    struct FHardpoints
    {
        FVector UpperInnerFront=FVector(.05,-.36,.14);
        FVector UpperInnerRear=FVector(.25,-.36,.14);
        FVector UpperOuter=FVector(-.02,-.02,.155);
        FVector LowerInnerFront=FVector(-.30,-.42,-.10);
        FVector LowerInnerRear=FVector(-.10,-.42,-.10);
        FVector LowerOuter=FVector(0.,0.,-.12);
        FVector TieRodInner=FVector(.20,-.55,.02);
        FVector TieRodOuter=FVector(.18,-.12,.02);
        FVector WheelCenter=FVector::ZeroVector;
        bool bFront=true;
        double TireRadiusM=.350;
        double BrakeShare=.62;
        double DriveShare=.38; // fraction of drive torque handled by this axle
        double WheelbaseM=3.0; // m, vehicle wheelbase for side-view anti-dive/squat
        double CgHeightM=.45;  // m, CG height above ground for anti-dive/squat
        double BumpTravelM=.12, DroopTravelM=.12;
    };

    struct FKinematics
    {
        double TravelM=0.;
        double CamberRad=0., ToeRad=0., CasterRad=0.;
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
        inline constexpr double WheelbaseM=2.519;        // m, [Real] 992 GT3 R wheelbase (Model-Spec.md)
        inline constexpr double TrackFrontM=1.630;       // m, [Real] symmetric front hub track
        inline constexpr double TrackRearM=1.630;        // m, [Real] symmetric rear hub track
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
        inline constexpr double FrontTieRodInnerX=0.160;        // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerY=-0.350;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodInnerZ=-0.022;       // m, [Estimated/Tuned]
        inline constexpr double FrontTieRodOuterX=0.150;        // m, [Estimated/Tuned]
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
        inline constexpr double RearTieRodInnerX=0.180;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerY=-0.400;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodInnerZ=-0.0035;       // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterX=0.170;         // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterY=-0.100;        // m, [Estimated/Tuned]
        inline constexpr double RearTieRodOuterZ=0.006;         // m, [Estimated/Tuned]
    }

    struct FVehicleGeometry
    {
        FCornerGeometry FrontLeft,FrontRight,RearLeft,RearRight;
        double WheelbaseM=3.0, TrackFrontM=1.70, TrackRearM=1.70;
        double CgHeightM=.45, StaticRideHeightM=.50;
        const FCornerGeometry& Corner(int32 Wheel) const; // 0 FL, 1 FR, 2 RL, 3 RR
        FKinematics Kinematics(int32 Wheel,double TravelM) const;
        double AxleRollCenterHeight(bool bFront,double LeftTravel,double RightTravel) const;
        static FVehicleGeometry MakeSU7();
        static FVehicleGeometry MakeGT3();
        static FVehicleGeometry MakePorsche992GT3R();
        static FVehicleGeometry MakeForVehicle(ETourVehicleId Id);
    };

    // 3D rigid-body mass properties. Box inertia plus parallel-axis terms for
    // an elevated CG; returned tensor is symmetric positive definite.
    FVector ComputeBoxInertia(double MassKg,double LengthM,double WidthM,double HeightM);
    FMatrix ComputeInertiaTensor(double MassKg,const FVector& HalfExtents,const FVector& CgOffset=FVector::ZeroVector);

    // Unsprung corner dynamics (wheel hop) with tire and suspension dampers.
    struct FUnsprungParams
    {
        double MassKg=45.;
        double TireRateNPerM=220000.;
        double TireDampNsPerM=900.;
        double WheelRateNPerM=51000.;
        double DamperRateNsPerM=4400.;
        double StaticLoadN=6000.;
        double BumpTravelM=.12, DroopTravelM=.12;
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
