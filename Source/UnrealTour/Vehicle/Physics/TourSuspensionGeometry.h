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
