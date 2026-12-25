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

    struct FConfig
    {
        double TcLevel=0., EscLevel=0., VectorLevel=0., LaunchLevel=0.;
        int32 Mode=0;
        double TcTargetSlipRatio=.10, TcSlewUpPerS=16., TcSlewDownPerS=6., TcMaxCut=.95, TcMinSpeedMps=2.;
        double EscYawGainNmPerRadS=1200., EscSideslipGainNmPerRad=2500., EscMaxYawMomentNm=1800.;
        double EscFilteredYawTau=.03;
        double EscSideslipThresholdRad=.06, EscMinSpeedMps=8., EscYawDeadbandRad=.015;
        double EscBrakeShare=.6, EscBrakeFrontShare=.6, EscMaxDriveCut=.5;
        double UndersteerGradient=.0022, WheelbaseM=3.0, TrackM=1.70;
        double LaunchInitialScale=.7, LaunchRampSeconds=.6, LaunchAbortSlipRatio=.35, LaunchAbortSeconds=.15;
        double LaunchEndSpeedMps=28.;
        static FConfig ForMode(TourDrivetrain::EDriveMode Mode);
        // Subtle GT-style default used by production active physics.
        static FConfig ProductionGT();
        static FConfig ForPreset(EPreset Preset);
        // --- Step 3 additions (trailing; defaults keep the calibrated path) ---
        double TcIntegralGainPerS=0.0;
        double TcIntegralMax=.20;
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
        double EscMaxBrakeCapacityShare=.80;
        double EscRegenCut=0.0;
        // Rear independent-motor torque vectoring.
        double VectorBiasMax=.25;
        // Launch maps: 0 = calibrated neutral ramp (default), 1 = staged
        // preload/hold, 2 = competitive high-slip launch.
        int32 LaunchMode=0;
        double LaunchTargetSlipRatio=.11;
        double LaunchSurfaceSlipScale=.90;
        int32 Preset=0;
        bool bUseWheelSlipSensor=false;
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
        double WheelRadiusM=.350;
        bool bUseMeasuredWheelSlip=false;
        // Step 4: SOC/thermal-aware TV and explicit launch preload/hold.
        double BatterySoc=.85;
        double MotorThermalScale=1.;
        bool bLaunchHold=false;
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
        double TcTargetSlip[4]={.10,.10,.10,.10};
        double TcIntegral[4]={0.,0.,0.,0.};
        int32 EscMode=0;
        int32 LaunchStage=0;
        double LaunchTargetSlipRatio=0.;
        double VectorBias=0.;
        double VectorYawMomentNm=0.;
        double RegenScale=1.;
        double EscBrakeFrontShare=.55;
        double EscBrakeRearShare=.45;
        double EscDriveCut=0.;
        int32 Preset=0;
        // Step 4: coast/regen rear-motor torque vectoring bias.
        double RegenVectorBias=0.;
    };
    double YawRateTarget(double SpeedMps,double SteerRad,const FConfig&);
    FOutput Step(FState& State,const FConfig& Config,const FInput& In);
}
