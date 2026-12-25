#pragma once
#include "CoreMinimal.h"

// Stage 8 steering, input and driver-interface physics. Pure calculations,
// deterministic, SI units. Provides rack/steering-wheel mapping, Ackermann
// inner/outer wheel angles, self-aligning torque and FFB basis, progressive
// keyboard/gamepad/pedal curves and bounded camera/vehicle motion feel hooks.
namespace TourSteering
{
    struct FSteerGeometry
    {
        double SteeringRatio=13.5;      // steering-wheel degrees per road-wheel degree
        double MaxSteerRad=.55;         // road-wheel centre lock at low speed
        double WheelbaseM=3.0;
        double TrackM=1.70;
        double AckermannFactor=1.0;     // 0 = parallel steering, 1 = full Ackermann
        double MechanicalTrailM=.017;   // kingpin scrub/trail from Stage 4
        double CasterTrailM=.02;
        double KingpinInclinationRad=.10;
    };
    struct FAnglePair
    {
        double InnerRad=0., OuterRad=0.;
    };
    struct FSteerFeedback
    {
        double TireAlignTorqueNm=0., KingpinMomentNm=0., SteeringWheelTorqueNm=0., FfbNormalized=0.;
    };
    struct FInputFilter
    {
        double Deadzone=.11;
        double CurveExponent=1.0;
        double LinearScale=1.0;
        double QuadraticMix=0.0; // 0 = pure power curve, .48 = linear+quadratic gamepad stick feel
        double DigitalRatePerS=5.25;
        double ReturnRatePerS=11.;
        double ReverseRatePerS=13.;
        double WheelRatePerS=11.;
    };
    struct FSteerState
    {
        double AngleRad=0.;
        double SpeedMps=0.;
        void Reset(){AngleRad=0.;SpeedMps=0.;}
    };
    struct FFeelInput
    {
        double SpeedMps=0., YawRateRad=0., LateralG=0., LongitudinalG=0.;
        double HeaveM=0., RollRad=0., PitchRad=0., KerbImpulse=0.;
    };
    struct FFeelOutput
    {
        double FovOffsetDeg=0., HorizonRollDeg=0., BoomPitchDeg=0., HeaveOffsetM=0., ShakeAmplitude=0.;
    };

    struct FSteerEnvelopeParams
    {
        // [Rationale] 1.15x peak slick slip angle (7.16 deg -> 8.23 deg) added to
        // Ackermann kinematic angle atan(L*a_y/v^2) so the driver can reach and
        // modulate past peak front lateral force at all speeds (30-250+ km/h).
        double SlipAngleReserveScale=1.15; // dimensionless multiplier on PeakSlipAngleDeg
        // [Rationale] Lower clamp floor (85% of PeakSlipAngleDeg) prevents high-speed
        // road-wheel lock collapse below usable slip authority.
        double MinSlipFloorScale=.85;      // dimensionless multiplier on PeakSlipAngleDeg
    };

    FAnglePair Ackermann(double CenterAngleRad,const FSteerGeometry& G);
    // Physics-derived speed-dependent road-wheel steering envelope (degrees):
    // Ackermann kinematic angle atan(L * a_y_max / v^2) + slick peak slip angle
    // reserve, clamped to [MinSlipFloorScale * PeakSlipAngleDeg, MaxLockDeg].
    double PhysicalSteerLimitDeg(double SpeedMps,double WheelbaseM,double MaxLockDeg,
        double PeakSlipAngleDeg,double MaxLatAccelMps2,
        const FSteerEnvelopeParams& Params=FSteerEnvelopeParams{});
    double CenterAngleFromSteeringWheel(double SteeringWheelRad,const FSteerGeometry& G);
    double SteeringWheelFromCenterAngle(double CenterAngleRad,const FSteerGeometry& G);
    FSteerFeedback FeedbackFromTire(double LateralForceN,double TireAlignTorqueNm,double SlipAngleRad,
        const FSteerGeometry& G,double FfbPeakTorqueNm=.035,double ServoTorqueLimitNm=35.);
    double ApplyCurve(double Raw,const FInputFilter& F);
    double ApplyPedalCurve(double Raw,double Exponent,double Deadzone=0.);
    // Integrates the steering filter toward Target (radians). Digital keys use
    // the tap/release rates; analog supports rate-limited wheel/gamepad input.
    double StepSteer(FSteerState& S,double TargetRad,double Dt,bool bDigital,const FInputFilter& F);
    FFeelOutput EvaluateFeel(const FFeelInput& In,double MotionScale=1.);
}
