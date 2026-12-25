#pragma once

#include "TourRoute.h"

namespace TourUltra { struct FVehicleState; }

namespace TourDrive
{
// Planning estimates only. SI units, totals across all driven/braked wheels.
// Keep in sync with the force model in ATourDriver::Tick.
struct FVehicleEnvelope
{
    double Mass=1300., DriveForce=8800., Power=350000., BrakeForce=19200.;
    double Rolling=240., Drag=.46, Damping=.008;
    double HalfWidth=1., Grip=1.34, DrivenGripFraction=.51;
    double DriveGrip=1.34; // traction envelope for forward drive (launch calibration)
    double RedlineMps=0.; // Optional drivetrain limit, independent of user cap.

    bool bUltra=false;
    bool bGT3=false;
    double AvailableDCWatts=0.;
    void UseUltra(double GripScale);
    void UseGT3(double GripScale, const TourUltra::FVehicleState& State);
    // Explicit package selection so AutoDrive plans against the same grip,
    // brake capacity and active aero that the active/compat/mode setup uses.
    void UseUltra(double GripScale, bool bPhysicsCompat, const TCHAR* BrakeModeName);
    double Resistance(double Speed) const;
    double Drive(double Speed) const;
    double Pedal(double RequiredForce,double Speed) const;
};

struct FRacingDriver
{
    FVehicleEnvelope Car;
    FRoute Line;
    TArray<double> Speed, Curvature;
    double Confidence=1.;
    void Plan(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph);
    // Re-plan the speed profile for the DC power actually expected over the
    // next second. The fitted line and curvature stay fixed.
    void SetPowerBudget(double Watts);
    // Position and axle geometry in UE cm, velocity in m/s, yaw in rad/s,
    // measured absolute tire slip in radians and steering limit in degrees.
    void Drive(double Dt, int32 RoadEdge, FVector2D Position, FVector2D Forward, FVector2D Velocity,
               double YawRate, double Slip, double Rear, double Wheelbase, double Limit,
               float& Steering, float& Throttle, float& Brake, double& TargetKph);
    double SpeedCapKph=0., PlanPowerWatts=0.;
    void UpdateSpeeds();
};
}
