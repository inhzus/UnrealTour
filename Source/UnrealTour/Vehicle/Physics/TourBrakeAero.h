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
    struct FActiveAeroSpec
    {
        double AirDensity = 1.225;
        double BaseClA = .48;
        double BaseCdA = .72;
        double BrakeDeltaClA = .95;
        double BrakeDeltaCdA = .10;
        double BrakeFrontShare = .44;
        double PedalThreshold = .06;
        double MinSpeedMps = 6.;
        double SpeedBlendStartMps = 8.;
        double SpeedBlendEndMps = 28.;
        double AttackTauS = .12;
        double ReleaseTauS = .18;
        double MaxDeploy = 1.;
        double WheelbaseM = 3.0;
        double CgFromFrontAxleM = 1.55;
        double CoolingDeployGain = .25;
        static FActiveAeroSpec GT3Race();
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
        double RideHeightFrontM = .10;
        double RideHeightRearM = .10;
        double CoolantTempC = 60.;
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
        double FrontBalance = .40;
        double CopFromFrontM = 1.8;
        double PitchMomentNm = 0.;
        double SideForceN = 0.;
        double YawMomentNm = 0.;
        double CoolingAirflow = 1.;
        double CdAEffective = .72;
        double ClAEffective = .48;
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
