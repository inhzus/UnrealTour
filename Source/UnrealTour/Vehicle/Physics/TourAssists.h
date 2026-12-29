#pragma once
#include "CoreMinimal.h"

// Forward declarations avoid an include cycle: TourDrivetrain.h includes
// UltraDrive.h, which embeds TourAssists state for production activation.
namespace TourDrivetrain
{
    enum class EDriveMode : uint8;
    struct FAssistHandshake;
}

// Stage 7 driver aids: traction control, stability control (ESC), brake-based
// yaw vectoring, launch ramp and per-mode presets. Assists are expressed as
// torque cuts, yaw-moment requests and brake deltas — never as hidden grip
// multipliers — so Off mode is exactly the unassisted vehicle. Pure POD state,
// SI units, no allocators.
namespace TourAssists
{
    // Step 3 named presets. Default keeps the calibrated ProductionGT values;
    // Comfort/Sport/Race/Wet/Off map to the existing TourDrivetrain presets so
    // production drive modes and the settings-page level sliders share one
    // contract.
    enum class EPreset : uint8
    {
        Default = 0,
        Comfort = 1,
        Sport = 2,
        Race = 3,
        Wet = 4,
        Off = 5
    };
    const TCHAR* PresetName(EPreset Preset);
    EPreset ParsePreset(const FString& Name);

    // Named SI / dimensionless constants with engineering provenance for P1 & P4.
    namespace Constants
    {
        // [Real/Estimated] Low-grip surface TC target-slip multipliers (< 1.0):
        // wet and off-track tires peak at significantly lower longitudinal slip than
        // dry asphalt (wet ~65-70% of dry peak, painted kerb ~88%, grass/gravel ~55-60%).
        inline constexpr double TcWetTargetSlipScale = 0.68;      // dimensionless, wet asphalt TC target slip scale
        inline constexpr double TcKerbTargetSlipScale = 0.88;     // dimensionless, painted FIA kerb TC target slip scale
        inline constexpr double TcGrassTargetSlipScale = 0.56;    // dimensionless, grass/gravel TC target slip scale
        inline constexpr double TcWetPresetSlipScale = 0.65;      // dimensionless, dedicated Wet preset conservative slip scale
        inline constexpr double TcSurfaceMuLowRef = 0.20;         // dimensionless, low-mu continuous interpolation floor
        inline constexpr double TcSurfaceMuHighRef = 0.85;        // dimensionless, mu below which low-grip slip scaling activates
        inline constexpr double TcMinTargetSlipRatio = 0.030;     // dimensionless, minimum physical TC target slip floor

        // [Real] Wheel rolling radius bounds (m) for ESC yaw-moment to brake-torque conversion.
        inline constexpr double MinWheelRadiusM = 0.20;           // m, minimum valid rolling radius clamp
        inline constexpr double MaxWheelRadiusM = 0.60;           // m, maximum valid rolling radius clamp
        inline constexpr double DefaultWheelRadiusM = 0.350;      // m, SU7 Ultra nominal rolling radius fallback

        // [Real/Estimated] P4 Xiaomi SU7 Ultra EV eTCS direct SiC inverter modulation:
        // ~15-17 ms 0->100% torque-cut slew (60/s up, 45/s smooth recovery), zero ignition cut pulses.
        inline constexpr double EvEtcsSlewUpPerS = 60.0;          // s^-1, ~16.7 ms EV inverter eTCS attack rate
        inline constexpr double EvEtcsSlewDownPerS = 45.0;        // s^-1, ~22.2 ms EV inverter eTCS recovery rate

        // [Real/Estimated] P4 Huracan GT3 EVO2 Bosch MS6.4 dual-stage TC1/TC2 ICE ignition cut:
        // discrete 20 ms (50 Hz) cylinder-bank cut modulation avoids 80+ ms throttle-butterfly bog
        // over kerbs while separating TC1 (slip + yaw trigger threshold) from TC2 (cut severity).
        inline constexpr double IceTcSlewUpPerS = 50.0;           // s^-1, ~20 ms ICE ignition-cut onset slew
        inline constexpr double IceTcSlewDownPerS = 40.0;         // s^-1, ~25 ms crisp post-kerb torque recovery
        inline constexpr double IceIgnitionCutPeriodS = 0.020;    // s (20 ms), discrete V10 bank ignition-cut period (15-25 ms band)
        inline constexpr double IceSparkRetardFloorFrac = 0.25;   // dimensionless, inter-pulse spark-retard base trim fraction
        inline constexpr double IceTc1SlipTargetMin = 0.065;      // dimensionless, tightest TC1=1.0 longitudinal trigger slip
        inline constexpr double IceTc1SlipTargetMax = 0.165;      // dimensionless, permissive low-TC1 Sport exit slip window
        inline constexpr double IceTc1SideslipGain = 0.45;        // dimensionless, TC1 sideslip-to-slip trigger gain (per rad)
        inline constexpr double IceTc1SideslipDeadbandRad = 0.055;// rad (~3.15 deg), controlled exit slip-angle deadband
        inline constexpr double IceTc2MinCutAuthority = 0.30;     // dimensionless, TC2=0.0 mild 1-2 cylinder cut ceiling
        inline constexpr double IceTc2MaxCutAuthority = 0.88;     // dimensionless, TC2=1.0 aggressive multi-cylinder cut ceiling
        inline constexpr double Gt3DefaultTc2Level = 0.50;        // dimensionless, default GT3 TC2 ignition-cut severity

        // Named SI default FConfig / FInput / FOutput constants (zero inline magic floats).
        inline constexpr double DefaultTcTargetSlipRatio = 0.10;       // dimensionless
        inline constexpr double DefaultTcSlewUpPerS = 16.0;            // s^-1
        inline constexpr double DefaultTcSlewDownPerS = 6.0;           // s^-1
        inline constexpr double DefaultTcMaxCut = 0.95;                // dimensionless
        inline constexpr double DefaultTcMinSpeedMps = 2.0;            // m/s
        inline constexpr double DefaultEscYawGainNmPerRadS = 1200.0;   // N*m/(rad/s)
        inline constexpr double DefaultEscSideslipGainNmPerRad = 2500.0; // N*m/rad
        inline constexpr double DefaultEscMaxYawMomentNm = 1800.0;     // N*m
        inline constexpr double DefaultEscFilteredYawTauS = 0.03;      // s
        inline constexpr double DefaultEscSideslipThresholdRad = 0.06; // rad
        inline constexpr double DefaultEscMinSpeedMps = 8.0;           // m/s
        inline constexpr double DefaultEscYawDeadbandRad = 0.015;      // rad/s
        inline constexpr double DefaultEscBrakeShare = 0.6;            // dimensionless
        inline constexpr double DefaultEscBrakeFrontShare = 0.6;       // dimensionless
        inline constexpr double DefaultEscMaxDriveCut = 0.5;           // dimensionless
        inline constexpr double DefaultUndersteerGradient = 0.0022;    // s^2/m
        inline constexpr double DefaultWheelbaseM = 3.0;               // m
        inline constexpr double DefaultTrackM = 1.70;                  // m
        inline constexpr double DefaultLaunchInitialScale = 0.7;       // dimensionless
        inline constexpr double DefaultLaunchRampSeconds = 0.6;        // s
        inline constexpr double DefaultLaunchAbortSlipRatio = 0.35;    // dimensionless
        inline constexpr double DefaultLaunchAbortSeconds = 0.15;      // s
        inline constexpr double DefaultLaunchEndSpeedMps = 28.0;       // m/s
        inline constexpr double DefaultTcIntegralMax = 0.20;           // dimensionless
        inline constexpr double DefaultEscMaxBrakeCapacityShare = 0.80;// dimensionless
        inline constexpr double DefaultVectorBiasMax = 0.25;           // dimensionless
        inline constexpr double DefaultLaunchTargetSlipRatio = 0.11;   // dimensionless
        inline constexpr double DefaultLaunchSurfaceSlipScale = 0.90;  // dimensionless
        inline constexpr double DefaultBatterySoc = 0.85;              // dimensionless
        inline constexpr double DefaultOutputEscBrakeFrontShare = 0.55;// dimensionless
        inline constexpr double DefaultOutputEscBrakeRearShare = 0.45; // dimensionless
    }

    struct FConfig
    {
        double TcLevel=0., EscLevel=0., VectorLevel=0., LaunchLevel=0.;
        int32 Mode=0;
        double TcTargetSlipRatio=Constants::DefaultTcTargetSlipRatio;
        double TcSlewUpPerS=Constants::DefaultTcSlewUpPerS;
        double TcSlewDownPerS=Constants::DefaultTcSlewDownPerS;
        double TcMaxCut=Constants::DefaultTcMaxCut;
        double TcMinSpeedMps=Constants::DefaultTcMinSpeedMps;
        double EscYawGainNmPerRadS=Constants::DefaultEscYawGainNmPerRadS;
        double EscSideslipGainNmPerRad=Constants::DefaultEscSideslipGainNmPerRad;
        double EscMaxYawMomentNm=Constants::DefaultEscMaxYawMomentNm;
        double EscFilteredYawTau=Constants::DefaultEscFilteredYawTauS;
        double EscSideslipThresholdRad=Constants::DefaultEscSideslipThresholdRad;
        double EscMinSpeedMps=Constants::DefaultEscMinSpeedMps;
        double EscYawDeadbandRad=Constants::DefaultEscYawDeadbandRad;
        double EscBrakeShare=Constants::DefaultEscBrakeShare;
        double EscBrakeFrontShare=Constants::DefaultEscBrakeFrontShare;
        double EscMaxDriveCut=Constants::DefaultEscMaxDriveCut;
        double UndersteerGradient=Constants::DefaultUndersteerGradient;
        double WheelbaseM=Constants::DefaultWheelbaseM;
        double TrackM=Constants::DefaultTrackM;
        double LaunchInitialScale=Constants::DefaultLaunchInitialScale;
        double LaunchRampSeconds=Constants::DefaultLaunchRampSeconds;
        double LaunchAbortSlipRatio=Constants::DefaultLaunchAbortSlipRatio;
        double LaunchAbortSeconds=Constants::DefaultLaunchAbortSeconds;
        double LaunchEndSpeedMps=Constants::DefaultLaunchEndSpeedMps;
        static FConfig ForMode(TourDrivetrain::EDriveMode Mode);
        // Subtle GT-style default used by production active physics.
        static FConfig ProductionGT();
        static FConfig ForPreset(EPreset Preset);
        // --- Step 3 additions (trailing; defaults keep the calibrated path) ---
        double TcIntegralGainPerS=0.0;
        double TcIntegralMax=Constants::DefaultTcIntegralMax;
        double TcFeedForwardGain=0.0;
        double TcWetTargetSlipScale=1.0;
        double TcKerbTargetSlipScale=1.0;
        double TcGrassTargetSlipScale=1.0;
        double TcLowSpeedTargetSlipScale=1.0;
        // ESC input/scheduling extensions. Gains default to zero in the
        // calibrated ProductionGT map unless explicitly enabled by a preset.
        double EscLateralGainNmPerMps2=0.0;
        double EscYawAccelGainNmPerRadS2=0.0;
        double EscSteerRateGainNmPerRad=0.0;
        double EscRollGainNmPerRad=0.0;
        double EscSpeedScheduleMps=0.0;
        double EscHighSpeedGainScale=1.0;
        double EscMaxBrakeCapacityShare=Constants::DefaultEscMaxBrakeCapacityShare;
        double EscRegenCut=0.0;
        // Rear independent-motor torque vectoring.
        double VectorBiasMax=Constants::DefaultVectorBiasMax;
        // Launch maps: 0 = calibrated neutral ramp (default), 1 = staged
        // preload/hold, 2 = competitive high-slip launch.
        int32 LaunchMode=0;
        double LaunchTargetSlipRatio=Constants::DefaultLaunchTargetSlipRatio;
        double LaunchSurfaceSlipScale=Constants::DefaultLaunchSurfaceSlipScale;
        int32 Preset=0;
        bool bUseWheelSlipSensor=false;
        // --- P4 ICE dual-stage TC1/TC2 ignition-cut extensions (trailing) ---
        // When bIceIgnitionCut is true (Huracan GT3), TcLevel acts as TC1 (trigger
        // threshold) and Tc2Level acts as TC2 (cut severity, <0 tracks TcLevel) with
        // discrete TcIgnitionCutPeriodS bank-cut modulation. False = smooth EV eTCS.
        bool bIceIgnitionCut=false;
        double Tc2Level=-1.0;
        double TcIgnitionCutPeriodS=Constants::IceIgnitionCutPeriodS;
    };
    struct FState
    {
        double TcCut[4]={0.,0.,0.,0.};
        double EscYawIntegral=0., EscFilteredYawRate=0., LastYawMoment=0.;
        double TcLastCut=0., VecLastNm=0.;
        double LaunchTimer=0., LaunchAbortTime=0.;
        bool bLaunchActive=false, bLaunchArmed=false, bLaunchAborted=false;
        int32 TcEvents=0, EscEvents=0, LaunchRuns=0, LaunchAborts=0;
        // Step 3 state: per-wheel PI integrators, launch staging, adaptive
        // sensor/actuator-style filtered values for telemetry/tests.
        double TcIntegral[4]={0.,0.,0.,0.};
        int32 LaunchStage=0;
        double LaunchHoldTime=0.;
        double EscLastActivity=0.;
        double TcLastWheelSlip[4]={0.,0.,0.,0.};
        // P4 discrete ICE ignition-cut modulation phase accumulator (s).
        double TcIgnitionPhaseS=0.;
        void Reset();
    };
    struct FInput
    {
        double SpeedMps=0., SteerRad=0., YawRateRad=0., SideslipRad=0.;
        double Throttle=0., Brake=0., Dt=0.;
        double WheelSlipRatio[4]={};
        double WheelGripN[4]={};
        bool bDrivenWheel[4]={true,true,true,true};
        bool bLaunchArmed=false;
        // Step 3 inputs (trailing, optional):
        int32 SurfaceKind[4]={0,0,0,0};
        double WheelSlipRatioMeasured[4]={0.,0.,0.,0.};
        double WheelDriveTorqueRequestNm[4]={0.,0.,0.,0.};
        double WheelBrakeCapacityNm[4]={0.,0.,0.,0.};
        double WheelOmegaRad[4]={0.,0.,0.,0.};
        bool bWheelLocked[4]={false,false,false,false};
        bool bWheelSpinning[4]={false,false,false,false};
        double Wetness=0.;
        double SurfaceMuScale[4]={1.,1.,1.,1.};
        double LateralAccelMps2=0.;
        double YawAccelRadS2=0.;
        double RollRad=0.;
        double SteerRateRadS=0.;
        double DownforceN=0.;
        double WheelRadiusM=Constants::DefaultWheelRadiusM;
        bool bUseMeasuredWheelSlip=false;
        // Step 4: SOC/thermal-aware TV and explicit launch preload/hold.
        double BatterySoc=Constants::DefaultBatterySoc;
        double MotorThermalScale=1.;
        bool bLaunchHold=false;
        // Wave 1B per-wheel wetness & standing water depth (defaults preserve scalar Wetness fallback).
        double WheelWetness[4]={-1.,-1.,-1.,-1.};      // < 0 falls back to scalar Wetness
        double WheelWaterDepthMm[4]={0.,0.,0.,0.};     // mm, local standing water depth
    };
    struct FOutput
    {
        double DriveCut[4]={0.,0.,0.,0.};
        double TcCut=0., YawRateTargetRad=0., YawRateErrorRad=0., YawMomentRequestNm=0.;
        double BrakeDeltaNm[4]={0.,0.,0.,0.};
        double LaunchScale=1.;
        bool bTcActive=false, bEscActive=false, bLaunchActive=false, bLaunchAborted=false;
        int32 Mode=0;
        // Ready to feed TourDrivetrain::FDrivetrainInput::Assist.
        TourDrivetrain::FAssistHandshake ToHandshake() const;
        // Step 3 observability / actuation extensions (trailing).
        double TcTargetSlip[4]={
            Constants::DefaultTcTargetSlipRatio, Constants::DefaultTcTargetSlipRatio,
            Constants::DefaultTcTargetSlipRatio, Constants::DefaultTcTargetSlipRatio
        };
        double TcIntegral[4]={0.,0.,0.,0.};
        int32 EscMode=0;
        int32 LaunchStage=0;
        double LaunchTargetSlipRatio=0.;
        double VectorBias=0.;
        double VectorYawMomentNm=0.;
        double RegenScale=1.;
        double EscBrakeFrontShare=Constants::DefaultOutputEscBrakeFrontShare;
        double EscBrakeRearShare=Constants::DefaultOutputEscBrakeRearShare;
        double EscDriveCut=0.;
        int32 Preset=0;
        // Step 4: coast/regen rear-motor torque vectoring bias.
        double RegenVectorBias=0.;
        // P4 ICE/EV TC observability: discrete ignition-cut pulse flag (GT3 V10
        // only; always false on EV eTCS) and normalized intervention intensity.
        bool bTcIgnitionCutPulse=false;
        double TcCutIntensity=0.;
    };
    double YawRateTarget(double SpeedMps,double SteerRad,const FConfig&);
    FOutput Step(FState& State,const FConfig& Config,const FInput& In);
}
