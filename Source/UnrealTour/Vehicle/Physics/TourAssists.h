#pragma once
#include "CoreMinimal.h"
#include "TourDrivetrain.h"

// Stage 7 driver aids: traction control, stability control (ESC), brake-based
// yaw vectoring, launch ramp and per-mode presets. Assists are expressed as
// torque cuts, yaw-moment requests and brake deltas — never as hidden grip
// multipliers — so Off mode is exactly the unassisted vehicle. Pure POD state,
// SI units, no allocators.
namespace TourAssists
{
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
    };
    struct FState
    {
        double TcCut[4]={0.,0.,0.,0.};
        double EscYawIntegral=0., EscFilteredYawRate=0., LastYawMoment=0.;
        double TcLastCut=0., VecLastNm=0.;
        double LaunchTimer=0., LaunchAbortTime=0.;
        bool bLaunchActive=false, bLaunchArmed=false, bLaunchAborted=false;
        int32 TcEvents=0, EscEvents=0, LaunchRuns=0, LaunchAborts=0;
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
        TourDrivetrain::FAssistHandshake ToHandshake() const
        {
            TourDrivetrain::FAssistHandshake H;
            for (int32 I=0; I<4; ++I)
            {
                H.DriveCut[I]=DriveCut[I];
                H.BrakeDeltaNm[I]=BrakeDeltaNm[I];
            }
            H.LaunchScale=LaunchScale;
            H.YawMomentRequestNm=YawMomentRequestNm;
            H.RegenScale=1.;
            return H;
        }
    };
    double YawRateTarget(double SpeedMps,double SteerRad,const FConfig&);
    FOutput Step(FState& State,const FConfig& Config,const FInput& In);
}
