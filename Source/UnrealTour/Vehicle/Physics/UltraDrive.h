#pragma once
#include "CoreMinimal.h"

// Production Ultra envelope, SI unless suffixed. Evidence and priors in Docs/UltraRuntime.md.
// Pure calculations. No dependency on route, driver, game mode or test options.
namespace TourUltra
{
    struct FSpec
    {
        static constexpr double Mass=2435., Radius=.350; // curb + driver, effective rolling radius
        static constexpr double Gravity=9.81, AirDensity=1.225, CdA=.72, DownArea=.48, Crr=.013;
        static constexpr double GearEfficiency=.97, InverterMotorEfficiency=.928, RegenEfficiency=.80;
        static constexpr double RatedW=600000., PeakW=1330000., AuxW=2000.;
        static constexpr double BurstJ=(PeakW-RatedW)*15., UsableJ=90.*3600000.;
        static constexpr double PeakRegenW=400000., PeakRegenG=.6;
        static constexpr double DryMu=1.22, GrassMu=.50;
        static constexpr double PeakSlip=.10;
        // Combined-slip lateral shape (normalized by peak angle).
        static constexpr double PeakAngle=.125; // rad, 7.16 degrees
        static constexpr double SlideGrip=.82;  // post-peak sliding fraction
        static constexpr double SlideWidth=.8;
        // Empirical high-speed output envelope, calibrated on 100-200 km/h.
        // See Docs/UltraCalibration.md for normalization, uncertainty and holdouts.
        static constexpr double PowerFalloff=.20;
    };

    struct FMotor
    {
        double Ratio, MaxRpm, StallNm, PeakW;
        double Rpm(double TreadMps) const;
        double TorqueNm(double Rpm) const;
    };
    inline constexpr FMotor FrontMotor{7.5,21000.,500.,288000.};
    inline constexpr FMotor RearMotor{9.5,27200.,635.,425000.}; // each of two rear drives

    struct FBattery
    {
        double Soc=.96, BoostJ=FSpec::BurstJ;
        double AvailableW(double Dt) const;
        void Advance(double DCWatts,double Dt);
    };

    struct FContact
    {
        double LoadN=0., SpeedMps=0., SlipAngleRad=0.;
        bool Asphalt=false;
        double GripScale=1.;
        double MeanGripN=-1.; // Time-weighted capacity across supported and unsupported samples.
        // Suspension telemetry at this contact (N and m).
        double TravelM=0., VcompMps=0., SpringN=0., DamperN=0., ArbN=0., BumpStopN=0.;
    };

    struct FWheel
    {
        double GripN=0., LateralN=0., DriveN=0., BrakeN=0., RegenN=0., RollingN=0.;
        double SlipRatio=0., TreadMps=0.;
        // Combined-slip telemetry: longitudinal force fraction, normalized
        // lateral slip demand and total friction utilization.
        double Qx=0., Qy=0., CombinedG=0.;
        double Fx=0.;
        double LongitudinalN() const { return Fx; }
    };

    struct FOutput
    {
        FWheel Wheel[4]; // FL FR RL RR, signed tire forces. Regen is included in BrakeN.
        double Rpm[3]={}, TorqueNm[3]={}; // front differential, RL, RR
        double DriveN=0., BrakeN=0., RegenN=0., RollingN=0., DragN=0., DownN=0.;
        double DCWatts=0., LimitW=0., DriveW=0., RegenW=0.;
    };

    double Grip(double LoadN,bool Asphalt);
    double Drag(double SpeedMps);
    double Downforce(double SpeedMps);
    // Normalized combined-slip shape g(r): cubic rise to the peak at r=1,
    // then a smooth fall to the sliding plateau.
    double SlipShape(double R);
    // Remaining longitudinal capacity fraction after the lateral force at
    // normalized slip angle qy (friction ellipse with lateral priority).
    double LongitudinalLimit(double Qy);
    // Resolves the driver's net longitudinal force request against the given
    // lateral slip demand qy. Lateral force follows SlipShape and the
    // friction ellipse caps qx; default ABS/TCS preserves lateral grip.
    void CombinedForces(double GripN,double Qy,double FxRequest,
        double& Qx,double& Fx,double& Fy,double& G);
    // Straight-line upper bound for speed planning. Actual grip depends on each contact.
    double FullDriveN(double SpeedMps,double AvailableDCWatts);
    FOutput Step(const FContact (&Contacts)[4],double SpeedMps,double Pedal,double Brake,
                 FBattery& Pack,double Dt);
}
