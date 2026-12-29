#pragma once
#include "CoreMinimal.h"

// Active braking aero (airbrake) layered on the calibrated GT aero map.
//
// At deploy 0 (coast/acceleration) drag and downforce are exactly the existing
// calibrated curves, preserving top speed and 0-400 m calibration. When the
// brake pedal is above the threshold and speed is above the minimum, front and
// rear active elements deploy (first-order actuator lag) to add downforce and
// drag and shift the braking downforce balance slightly forward. A speed blend
// prevents low-speed force discontinuities. Pure deterministic SI.
namespace TourBrakeAero
{
    // Named SI / dimensionless constants for active braking aero (zero inline magic floats).
    namespace Constants
    {
        // --- Default active-aero vehicle & actuator SI specification ---
        // Single compile-time source of truth for ISA sea-level air density across brake physics headers.
        inline constexpr double DefaultAirDensityKgM3 = 1.225;       // kg/m^3, ISA sea-level air density [Real]
        inline constexpr double MinAirDensityKgM3 = 0.2;             // kg/m^3, lower safety clamp on air density [Tuned]
        inline constexpr double DefaultBaseClA = 0.48;               // m^2, SU7 base downforce area [Real]
        inline constexpr double DefaultBaseCdA = 0.72;               // m^2, SU7 base drag area [Real]
        inline constexpr double DefaultBrakeDeltaClA = 0.95;         // m^2, active airbrake extra downforce area [Estimated]
        inline constexpr double DefaultBrakeDeltaCdA = 0.10;         // m^2, active airbrake extra drag area [Estimated]
        inline constexpr double DefaultBrakeFrontShare = 0.44;       // dimensionless, airbrake front aero balance [Estimated]
        inline constexpr double BaselineFrontShare = 0.40;           // dimensionless, baseline passive front aero share [Real]
        inline constexpr double MinBrakeFrontShare = 0.2;            // dimensionless, lower clamp on airbrake front share [Tuned]
        inline constexpr double MaxBrakeFrontShare = 0.8;            // dimensionless, upper clamp on airbrake front share [Tuned]
        inline constexpr double DefaultPedalThreshold = 0.06;        // dimensionless, brake pedal threshold arming airbrake [Tuned]
        inline constexpr double MaxPedalThreshold = 0.5;             // dimensionless, upper clamp on pedal arming threshold [Tuned]
        inline constexpr double MinPedalActiveSpan = 0.05;           // dimensionless, safe denominator floor for pedal ramp [Tuned]
        inline constexpr double DefaultMinSpeedMps = 6.0;            // m/s, minimum speed enabling airbrake deployment [Tuned]
        inline constexpr double DefaultSpeedBlendStartMps = 8.0;     // m/s, airbrake speed ramp start [Tuned]
        inline constexpr double DefaultSpeedBlendEndMps = 28.0;      // m/s, airbrake speed ramp full deploy [Tuned]
        inline constexpr double MinSpeedBlendSpanMps = 0.5;          // m/s, minimum speed blend width [Tuned]
        inline constexpr double DefaultAttackTauS = 0.12;            // s, hydraulic/electric wing deploy actuator tau [Estimated]
        inline constexpr double DefaultReleaseTauS = 0.18;           // s, wing retract actuator tau [Estimated]
        inline constexpr double MinActuatorTauS = 1.e-6;             // s, instant-snap actuator tau floor [Tuned]
        inline constexpr double DefaultWheelbaseM = 3.0;             // m, default SU7 wheelbase [Real]
        inline constexpr double MinWheelbaseM = 1.0;                 // m, lower safety floor on wheelbase [Tuned]
        inline constexpr double DefaultCgFromFrontAxleM = 1.55;      // m, default SU7 CG distance behind front axle [Real]
        inline constexpr double DefaultCopFromFrontM = 1.8;          // m, default SU7 CP distance behind front axle [Real]
        inline constexpr double DefaultCoolingDeployGain = 0.25;     // dimensionless, airbrake airflow boost at full deploy [Estimated]
        inline constexpr double MaxCoolingAirflowScale = 1.5;        // dimensionless, upper bound on output CoolingAirflow [Tuned]

        // --- Attitude, ride-height, coolant & numerical guard bounds ---
        inline constexpr double DefaultRideHeightM = 0.10;           // m, legacy static ride-height reference [Real]
        inline constexpr double MinRideHeightM = 0.015;              // m, lower ride-height input clamp [Tuned]
        inline constexpr double MaxRideHeightM = 0.45;               // m, upper ride-height input clamp [Tuned]
        inline constexpr double MaxAttitudePitchRollRad = 0.35;      // rad (~20 deg), pitch/roll clamp [Tuned]
        inline constexpr double MaxAttitudeYawRad = 1.2;             // rad (~69 deg), yaw clamp [Tuned]
        inline constexpr double DefaultCoolantTempC = 60.0;          // C, default warm coolant temp [Real]
        inline constexpr double LevelCoolantTempC = 25.0;            // C, ambient closed-duct reference temp [Real]
        inline constexpr double MinCoolantTempC = -40.0;             // C, lower coolant temp input clamp [Tuned]
        inline constexpr double MaxCoolantTempC = 150.0;             // C, upper coolant temp input clamp [Tuned]
        inline constexpr double MinSideShare = 0.05;                 // dimensionless, lower clamp on L/R downforce split [Tuned]
        inline constexpr double MaxSideShare = 0.95;                 // dimensionless, upper clamp on L/R downforce split [Tuned]
        inline constexpr double DownforceDenomEpsN = 1.e-6;          // N, safe downforce denominator floor [Tuned]
        inline constexpr double DynamicPressureEpsPa = 1.e-9;        // Pa, safe dynamic pressure denominator floor [Tuned]

        // --- Hermite smoothstep & brake cooling airflow model ---
        inline constexpr double SmoothStepLinearCoeff = 3.0;         // dimensionless, cubic Hermite smoothstep linear coeff [Real]
        inline constexpr double SmoothStepCubicCoeff = 2.0;          // dimensionless, cubic Hermite smoothstep cubic coeff [Real]
        inline constexpr double CoolingBaseAirflow = 0.6;            // dimensionless, standstill cooling airflow baseline [Estimated]
        inline constexpr double CoolingDuctGain = 0.3;               // dimensionless, static duct opening gain [Estimated]
        inline constexpr double CoolingDeployAirflowGain = 0.25;     // dimensionless, airbrake deploy airflow gain [Estimated]
        inline constexpr double CoolingSpeedAirflowGain = 0.25;      // dimensionless, ram-air speed airflow gain [Estimated]
        inline constexpr double CoolingRefSpeedMps = 40.0;           // m/s (144 km/h), reference ram-air speed [Estimated]
        inline constexpr double CoolingMinAirflow = 0.5;             // dimensionless, lower clamp on cooling airflow [Tuned]
        inline constexpr double CoolingMaxAirflow = 1.6;             // dimensionless, upper clamp on cooling airflow [Tuned]
    }

    struct FActiveAeroSpec
    {
        double AirDensity = Constants::DefaultAirDensityKgM3;
        double BaseClA = Constants::DefaultBaseClA;
        double BaseCdA = Constants::DefaultBaseCdA;
        double BrakeDeltaClA = Constants::DefaultBrakeDeltaClA;
        double BrakeDeltaCdA = Constants::DefaultBrakeDeltaCdA;
        double BrakeFrontShare = Constants::DefaultBrakeFrontShare;
        double PedalThreshold = Constants::DefaultPedalThreshold;
        double MinSpeedMps = Constants::DefaultMinSpeedMps;
        double SpeedBlendStartMps = Constants::DefaultSpeedBlendStartMps;
        double SpeedBlendEndMps = Constants::DefaultSpeedBlendEndMps;
        double AttackTauS = Constants::DefaultAttackTauS;
        double ReleaseTauS = Constants::DefaultReleaseTauS;
        double MaxDeploy = 1.;
        double WheelbaseM = Constants::DefaultWheelbaseM;
        double CgFromFrontAxleM = Constants::DefaultCgFromFrontAxleM;
        double CoolingDeployGain = Constants::DefaultCoolingDeployGain;
        // Active airbrake spec used exclusively by SU7 Ultra (FIA GT3 bans active aero).
        static FActiveAeroSpec Su7ActiveAero();
        // Compatibility alias kept solely for out-of-scope TourSettings.cpp caller.
        static FActiveAeroSpec GT3Race() { return Su7ActiveAero(); }
        static FActiveAeroSpec Baseline();
    };

    struct FAeroBrakeState
    {
        double Deploy = 0.;
        double Target = 0.;
        bool bInitialized = false;
    };

    struct FAeroBrakeInput
    {
        double SpeedMps = 0.;
        double BrakePedal = 0.;
        double PitchRad = 0.;
        double RollRad = 0.;
        double YawRad = 0.;
        double RideHeightFrontM = Constants::DefaultRideHeightM;
        double RideHeightRearM = Constants::DefaultRideHeightM;
        double CoolantTempC = Constants::DefaultCoolantTempC;
        double DraftFactor = 0.;
        double Dt = 0.;
    };

    struct FAeroBrakeOutput
    {
        double DragN = 0.;
        double DownforceN = 0.;
        double FrontDownN = 0.;
        double RearDownN = 0.;
        double WheelDownN[4] = {};
        double ExtraDownN = 0.;
        double ExtraDragN = 0.;
        double Deploy = 0.;
        double FrontBalance = Constants::BaselineFrontShare;
        double CopFromFrontM = Constants::DefaultCopFromFrontM;
        double PitchMomentNm = 0.;
        double SideForceN = 0.;
        double YawMomentNm = 0.;
        double CoolingAirflow = 1.;
        double CdAEffective = Constants::DefaultBaseCdA;
        double ClAEffective = Constants::DefaultBaseClA;
        double BaseDragN = 0.;
        double BaseDownforceN = 0.;
        bool bStalledFront = false;
        bool bStalledRear = false;
    };

    void ResetState(FAeroBrakeState& State);
    double DeployTarget(const FActiveAeroSpec& Spec, double SpeedMps, double BrakePedal);
    FAeroBrakeOutput Step(FAeroBrakeState& State, const FActiveAeroSpec& Spec,
        const FAeroBrakeInput& In);
    FAeroBrakeOutput StaticEvaluate(const FActiveAeroSpec& Spec, double Deploy,
        const FAeroBrakeInput& In);
    double DragAtSpeed(double SpeedMps, const FActiveAeroSpec& Spec);
    double DownforceAtSpeed(double SpeedMps, const FActiveAeroSpec& Spec);
    double CoolingAirflow(double SpeedMps, double Deploy, double DuctOpening = 1.);
}
