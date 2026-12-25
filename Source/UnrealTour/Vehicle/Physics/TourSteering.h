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
        // [Rationale] Digital key turn-in rate (s^-1): 100 ms tap reaches 40.8% lock
        // for fine keyboard modulation (preserves UnrealTour.Drive.Manual 0.40..0.42).
        double DigitalRatePerS=5.25;     // s^-1
        // [Rationale] Steering return-to-center rate (s^-1, tau = 55.6 ms): matches
        // GT3 caster/pneumatic-trail rack self-aligning snap-back (95%->5% in 164 ms,
        // 95%->1% in 253 ms; down from 11.0 s^-1 / 268 ms & 414 ms lazy unwind tail).
        double ReturnRatePerS=18.0;      // s^-1
        // [Rationale] Active opposite-lock reversal rate across zero (s^-1, tau = 45.5 ms):
        // full-lock zero-crossing in 31.5 ms (down from 13.0 s^-1 / 53.3 ms) for crisp
        // chicane transitions and oversteer catches without dead-lag.
        double ReverseRatePerS=22.0;     // s^-1
        // [Rationale] Analog gamepad/wheel tracking rate (s^-1, tau = 62.5 ms):
        // reaches 95% target in 187 ms (down from 11.0 s^-1 / 272 ms) while staying
        // smooth and overshoot-free across 30/60/120 Hz.
        double WheelRatePerS=16.0;       // s^-1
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

    // Opt-in speed-sensitive manual steering authority taper (keyboard/gamepad/wheel).
    // Preserves 100% of PhysicalSteerLimitDeg at low/medium speeds and smoothly tapers
    // turn-in authority above ~140 km/h toward realistic GT3 steady-state + transient
    // road-wheel lock (~4.8-5.9 deg at 200-250 km/h), while immediately releasing to
    // 100% lock whenever the driver countersteers against yaw rate or sideslip.
    struct FHighSpeedSteerParams
    {
        // [Rationale] Smoothstep taper onset speed (m/s): 33.33 m/s (120 km/h) keeps
        // hairpins and medium corners at 100% authority and begins tapering gently
        // right around 140 km/h (~96% authority at 140 km/h).
        double TaperStartSpeedMps=33.33;     // m/s (120 km/h)
        // [Rationale] Speed where high-speed authority plateau is reached (m/s):
        // 65.28 m/s (235 km/h) places 200 km/h at ~5.9 deg and 250 km/h at ~4.8 deg
        // road-wheel lock (bicycle model L*a_y/v^2 + (alpha_f-alpha_r) + transient margin).
        double TaperEndSpeedMps=65.28;       // m/s (235 km/h)
        // [Rationale] High-speed turn-in authority multiplier at >= 235 km/h
        // (0.54 * 8.86 deg = 4.78 deg road wheel ~ 64.6 deg steering wheel at 13.5:1),
        // eliminating 2x high-speed oversensitivity while keeping >1.8 g cornering grip.
        double HighSpeedAuthorityScale=.54;  // dimensionless in [0.35, 1.0]
        // [Rationale] Sideslip magnitude (rad) over which countersteering into the
        // skid (Demand * SideslipRad > 0 in UE +X fwd / +Y right frame) releases the
        // high-speed taper back to 1.0 so full PhysicalSteerLimitDeg catches slides.
        double CountersteerSlipStartRad=.035; // rad (~2.0 deg onset)
        double CountersteerSlipFullRad=.105;  // rad (~6.0 deg full unlock)
        // [Rationale] Opposing yaw-rate magnitude (rad/s) over which countersteering
        // against chassis rotation (Demand * YawRateRadS < 0) unlocks full lock early
        // during rapid rear breakaway before large sideslip develops.
        double CountersteerYawStartRadS=.12;  // rad/s (~6.9 deg/s onset)
        double CountersteerYawFullRadS=.35;   // rad/s (~20.1 deg/s full unlock)
    };

    FAnglePair Ackermann(double CenterAngleRad,const FSteerGeometry& G);
    // Physics-derived speed-dependent road-wheel steering envelope (degrees):
    // Ackermann kinematic angle atan(L * a_y_max / v^2) + slick peak slip angle
    // reserve, clamped to [MinSlipFloorScale * PeakSlipAngleDeg, MaxLockDeg].
    double PhysicalSteerLimitDeg(double SpeedMps,double WheelbaseM,double MaxLockDeg,
        double PeakSlipAngleDeg,double MaxLatAccelMps2,
        const FSteerEnvelopeParams& Params=FSteerEnvelopeParams{});
    // Returns the dimensionless high-speed manual authority multiplier in
    // [HighSpeedAuthorityScale, 1.0], releasing to 1.0 under countersteer.
    double HighSpeedAuthorityScale(double SpeedMps,double Demand,double YawRateRadS,double SideslipRad,
        const FHighSpeedSteerParams& Params=FHighSpeedSteerParams{});
    // Scales normalized manual steering demand [-1, 1] by HighSpeedAuthorityScale
    // so high-speed turn-in is planted (~4.8-5.9 deg at 200-250 km/h) while preserving
    // full PhysicalSteerLimitDeg lock for low-speed corners and high-speed countersteer.
    double SpeedScaledDemand(double Demand,double SpeedMps,double YawRateRadS,double SideslipRad,
        const FHighSpeedSteerParams& Params=FHighSpeedSteerParams{});
    // [Source/Rationale] GT3 & performance road-car steering-wheel peak torque
    // (18.0 N*m) matching TourMode.cpp FFB normalization range so mid-corner
    // front rack loads map linearly into (-1, 1) without 514x saturation clipping.
    inline constexpr double DefaultFfbPeakTorqueNm=18.0; // N*m, full-scale FFB normalization torque

    double CenterAngleFromSteeringWheel(double SteeringWheelRad,const FSteerGeometry& G);
    double SteeringWheelFromCenterAngle(double CenterAngleRad,const FSteerGeometry& G);
    FSteerFeedback FeedbackFromTire(double LateralForceN,double TireAlignTorqueNm,double SlipAngleRad,
        const FSteerGeometry& G,double FfbPeakTorqueNm=DefaultFfbPeakTorqueNm,double ServoTorqueLimitNm=35.);
    double ApplyCurve(double Raw,const FInputFilter& F);
    double ApplyPedalCurve(double Raw,double Exponent,double Deadzone=0.);
    // Integrates the steering filter toward Target (radians). Digital keys use
    // the tap/release rates; analog supports rate-limited wheel/gamepad input.
    double StepSteer(FSteerState& S,double TargetRad,double Dt,bool bDigital,const FInputFilter& F);
    FFeelOutput EvaluateFeel(const FFeelInput& In,double MotionScale=1.);
}
