#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"

// Stage 8 steering, input and driver-interface physics. Pure calculations,
// deterministic, SI units. Provides rack/steering-wheel mapping, Ackermann
// inner/outer wheel angles, self-aligning torque and FFB basis, progressive
// keyboard/gamepad/pedal curves and bounded camera/vehicle motion feel hooks.
namespace TourSteering
{
    // Step 11B-3 named SI constants with explicit provenance ([Real] / [Estimated] / [Tuned]).
    inline constexpr double Gt3MechanicalTrailM=0.02467;           // [Real] m, MakeGT3() front caster 6.340 deg, R=0.340 m
    inline constexpr double Gt3ScrubRadiusM=-0.01644;              // [Real] m, MakeGT3() front KPI 4.236 deg (negative = self-stabilizing)
    inline constexpr double Su7MechanicalTrailM=0.01673;           // [Real] m, MakeSU7() front caster 4.160 deg, R=0.350 m
    inline constexpr double Su7ScrubRadiusM=-0.01673;              // [Real] m, MakeSU7() front KPI 4.160 deg
    inline constexpr double DefaultSteeringRatio=13.5;             // [Real] rad/rad, SU7 Ultra EV / legacy fallback rack ratio (GT3 uses per-car 11.2-12.0)
    inline constexpr double DefaultServoTorqueLimitNm=35.0;        // [Estimated] N*m, absolute rim torque safety clamp
    inline constexpr double DefaultColumnInertiaKgM2=0.045;        // [Estimated] kg*m^2, GT3 rim + column + reflected rack/EPS rotor
    inline constexpr double DefaultColumnDampingNmsPerRad=0.35;    // [Estimated] N*m*s/rad, column bearing + rack viscous seal damping
    inline constexpr double DefaultColumnCoulombFrictionNm=0.65;   // [Estimated] N*m, rack pinion & tie-rod seal dry friction
    inline constexpr double DefaultColumnFrictionVelRadS=0.25;     // [Estimated] rad/s, smooth tanh friction regularization width
    inline constexpr double DefaultColumnMaxWheelRad=4.71238898038469; // [Real] rad, +/-270 deg = 540 deg GT3 lock-to-lock
    inline constexpr double DefaultColumnStopStiffnessNmPerRad=120.0;  // [Estimated] N*m/rad, progressive rack mechanical bump-stop
    inline constexpr double DefaultColumnStopDampingNmsPerRad=4.0;     // [Estimated] N*m*s/rad, rack end-stop damping
    inline constexpr double DefaultColumnHardClampMarginRad=0.15;      // [Tuned] rad, hard safety margin past MaxWheelRad
    inline constexpr double DefaultColumnMaxSubstepS=1.0/960.0;        // [Real] s, matches 960 Hz Chaos inner substep rate
    inline constexpr double DefaultEpsAssistLowSpeed=0.72;         // [Estimated] dimensionless, GT3 pit/hairpin assist <= 10 m/s
    inline constexpr double DefaultEpsAssistHighSpeed=0.54;        // [Estimated] dimensionless, GT3 high-speed assist >= 65 m/s
    inline constexpr double DefaultEpsSpeedLowMps=10.0;            // [Estimated] m/s (36 km/h), EPS speed taper onset
    inline constexpr double DefaultEpsSpeedHighMps=65.0;           // [Estimated] m/s (234 km/h), EPS speed taper plateau
    inline constexpr double DefaultEpsMaxAssistTorqueNm=26.0;      // [Estimated] N*m, soft tanh EPS motor saturation knee
    inline constexpr double DefaultEpsMaxAssistFraction=0.95;      // [Tuned] dimensionless, cap ensures |T_eps| < |T_rack|

    // Named SI default steering geometry, input filter & high-speed taper constants (zero inline magic floats).
    namespace Defaults
    {
        inline constexpr double CountersteerPhysicalLimitRad = 0.45;  // rad, default road-wheel lock limit
        inline constexpr double CountersteerWheelbaseM = 2.65;        // m, nominal GT3 wheelbase
        inline constexpr double CountersteerRearAxleArmM = 1.325;     // m, nominal CG-to-rear-axle arm
        inline constexpr double MaxSteerRad = 0.55;                   // rad, road-wheel center lock at low speed
        inline constexpr double WheelbaseM = 3.0;                     // m, default SU7 wheelbase
        inline constexpr double TrackM = 1.70;                        // m, default SU7 track width
        inline constexpr double MechanicalTrailM = 0.017;             // m, default mechanical trail
        inline constexpr double CasterTrailM = 0.02;                  // m, legacy additive trail
        inline constexpr double KingpinInclinationRad = 0.10;         // rad, default KPI
        inline constexpr double InputDeadzone = 0.11;                 // dimensionless, analog stick deadzone
        inline constexpr double DigitalRatePerS = 5.25;               // s^-1, digital key turn-in rate
        inline constexpr double ReturnRatePerS = 18.0;                // s^-1, self-aligning return-to-center rate
        inline constexpr double ReverseRatePerS = 22.0;               // s^-1, active opposite-lock reversal rate
        inline constexpr double WheelRatePerS = 16.0;                 // s^-1, analog gamepad/wheel tracking rate
        inline constexpr double SlipAngleReserveScale = 1.15;         // dimensionless, peak slick slip reserve multiplier
        inline constexpr double MinSlipFloorScale = 0.85;             // dimensionless, min usable slip floor scale
        inline constexpr double TaperStartSpeedMps = 33.33;           // m/s (120 km/h), high-speed taper onset
        inline constexpr double TaperEndSpeedMps = 65.28;             // m/s (235 km/h), high-speed taper plateau
        inline constexpr double HighSpeedAuthorityScale = 0.54;       // dimensionless, authority floor >= 235 km/h
        inline constexpr double CountersteerSlipStartRad = 0.035;     // rad (~2.0 deg), countersteer slip unlock onset
        inline constexpr double CountersteerSlipFullRad = 0.105;      // rad (~6.0 deg), countersteer slip full unlock
        inline constexpr double CountersteerYawStartRadS = 0.12;      // rad/s (~6.9 deg/s), countersteer yaw unlock onset
        inline constexpr double CountersteerYawFullRadS = 0.35;       // rad/s (~20.1 deg/s), countersteer yaw full unlock
    }

    // Item 181 (Assists P5): Optional Gamepad/Keyboard Countersteer Assistance mode
    // (GT7 / Forza Normal benchmarked). DirectInput8 steering wheels and AI drivers
    // always bypass countersteer assist; Off mode is 100% bit-identical to pre-P5.
    enum class ECountersteerAssist : uint8
    {
        Off = 0,
        Weak = 1,
        Strong = 2
    };

    namespace CountersteerConstants
    {
        // [Tuned] m/s (28.8 km/h): speed floor below which countersteer assist stays
        // inactive so pit-box, hairpin launch, and parking maneuvers stay 100% pure manual.
        inline constexpr double MinSpeedMps = 8.0;
        // [Tuned] m/s: smoothstep speed-activation ramp width above MinSpeedMps
        // (full authority above 12.0 m/s / 43.2 km/h) for zero low-speed discontinuity.
        inline constexpr double SpeedRampSpanMps = 4.0;
        // [Tuned] rad (4.0 deg): effective slip deadband below which normal cornering
        // slip angles stay 100% untouched by countersteer assist.
        inline constexpr double SideslipDeadbandRad = 0.06981317007977318;
        // [Tuned] rad (8.0 deg): excess slip above deadband at which into-spin steering
        // damping reaches full calibrated authority (total slip ~12 deg).
        inline constexpr double SideslipFullDampRad = 0.13962634015954636;
        // [Tuned] dimensionless in [0, 1]: blend weight on kinematic rear-axle slip angle
        // atan2(V_y - r*L_r, max(1, V_x)) vs CG sideslip for early rear-breakaway sensing.
        inline constexpr double RearAxleSlipBlend = 0.65;
        // [Tuned] rad/s (4.6 deg/s): minimum opposing yaw-rate magnitude confirming active
        // rear oversteer rather than steady-state cornering or counter-rotating recovery.
        inline constexpr double YawRateDeadbandRadS = 0.08;
        // [Tuned] rad/s (12.6 deg/s): opposing yaw-rate magnitude for full assist gate.
        inline constexpr double YawRateFullGateRadS = 0.22;
        // [Estimated] s^2/m: bicycle steady-state reference understeer gradient K_us.
        inline constexpr double RefUndersteerGradientS2PerM = 0.0025;
        // [Estimated] m/s^2 (~1.63 g): tire-limited bicycle reference yaw-rate cap (a_y / V)
        // preventing large turn-in steer commands from masking high-speed oversteer.
        inline constexpr double RefMaxLatAccelMps2 = 16.0;
        // [Tuned] rad/rad: proportional road-wheel countersteer angle per rad of excess slip.
        inline constexpr double SlipCatchGain = 1.25;
        // [Tuned] s (rad / (rad/s)): yaw-rate excess phase-lead countersteer gain catching
        // rapid rear breakaway before large sideslip builds.
        inline constexpr double YawErrorGainS = 0.18;
        // [Tuned] dimensionless: Weak mode catch scale (36%, GT7 Weak ~30-40% natural aid).
        inline constexpr double WeakCatchScale = 0.36;
        // [Tuned] dimensionless: Strong mode catch scale (72%, GT7 Strong / Forza Normal ~65-75%).
        inline constexpr double StrongCatchScale = 0.72;
        // [Tuned] dimensionless: max Weak damping on driver input steering further into spin.
        inline constexpr double WeakIntoSpinDamp = 0.35;
        // [Tuned] dimensionless: max Strong damping on further into-spin input (>= 30% driver override).
        inline constexpr double StrongIntoSpinDamp = 0.70;
        // [Tuned] dimensionless: cap on assist countersteer angle as fraction of PhysicalSteerLimitRad.
        inline constexpr double MaxAssistLockFraction = 0.85;
        // [Tuned] s (45 ms): first-order countersteer attack smoothing time constant.
        inline constexpr double AttackTauS = 0.045;
        // [Tuned] s (75 ms): first-order countersteer unwind time constant preventing tank-slapper whip.
        inline constexpr double ReleaseTauS = 0.075;
        // [Tuned] rad/s (~91.7 deg/s road-wheel): hard slew-rate cap preventing snaps or oscillation.
        inline constexpr double MaxSlewRateRadS = 1.60;
    }

    struct FCountersteerAssistParams
    {
        double MinSpeedMps = CountersteerConstants::MinSpeedMps;
        double SpeedRampSpanMps = CountersteerConstants::SpeedRampSpanMps;
        double SideslipDeadbandRad = CountersteerConstants::SideslipDeadbandRad;
        double SideslipFullDampRad = CountersteerConstants::SideslipFullDampRad;
        double RearAxleSlipBlend = CountersteerConstants::RearAxleSlipBlend;
        double YawRateDeadbandRadS = CountersteerConstants::YawRateDeadbandRadS;
        double YawRateFullGateRadS = CountersteerConstants::YawRateFullGateRadS;
        double RefUndersteerGradientS2PerM = CountersteerConstants::RefUndersteerGradientS2PerM;
        double RefMaxLatAccelMps2 = CountersteerConstants::RefMaxLatAccelMps2;
        double SlipCatchGain = CountersteerConstants::SlipCatchGain;
        double YawErrorGainS = CountersteerConstants::YawErrorGainS;
        double WeakCatchScale = CountersteerConstants::WeakCatchScale;
        double StrongCatchScale = CountersteerConstants::StrongCatchScale;
        double WeakIntoSpinDamp = CountersteerConstants::WeakIntoSpinDamp;
        double StrongIntoSpinDamp = CountersteerConstants::StrongIntoSpinDamp;
        double MaxAssistLockFraction = CountersteerConstants::MaxAssistLockFraction;
        double AttackTauS = CountersteerConstants::AttackTauS;
        double ReleaseTauS = CountersteerConstants::ReleaseTauS;
        double MaxSlewRateRadS = CountersteerConstants::MaxSlewRateRadS;
    };

    struct FCountersteerAssistState
    {
        double FilteredAssistRad = 0.;
        bool bActive = false;
        double LastRearSlipRad = 0.;
        double LastYawErrorRadS = 0.;
        double LastIntoSpinDamp = 0.;
        void Reset() { *this = FCountersteerAssistState{}; }
    };

    struct FCountersteerAssistInput
    {
        ECountersteerAssist Mode = ECountersteerAssist::Off;
        double DriverSteerRad = 0.;          // road-wheel angle requested by driver (rad, + = right)
        double SpeedMps = 0.;                // chassis planar speed (m/s)
        double SideslipRad = 0.;             // CG sideslip atan2(V.Right, max(1, |V.Fwd|)) (rad)
        double YawRateRadS = 0.;             // chassis yaw rate (+ = turning right, rad/s)
        double PhysicalSteerLimitRad = Defaults::CountersteerPhysicalLimitRad; // speed-dependent physical road-wheel lock limit (rad)
        double WheelbaseM = Defaults::CountersteerWheelbaseM;                  // wheelbase L (m)
        double RearAxleArmM = Defaults::CountersteerRearAxleArmM;              // CG-to-rear-axle arm L_r (m)
        double Dt = 0.;                      // step time (s)
    };

    struct FCountersteerAssistOutput
    {
        double OutputSteerRad = 0.;      // final front road-wheel steering angle (rad, bounded by PhysicalSteerLimitRad)
        double AssistOffsetRad = 0.;     // filtered countersteer target angle (rad)
        double IntoSpinDampFactor = 1.;  // multiplier applied to into-spin driver input in (0, 1]
        double RearSlipRad = 0.;         // computed rear-axle kinematic slip angle (rad)
        double YawRateRefRadS = 0.;      // bicycle steady-state reference yaw rate (rad/s)
        double YawRateErrorRadS = 0.;    // excess oversteer yaw rate magnitude (rad/s, >= 0)
        bool bActive = false;
    };

    const TCHAR* CountersteerAssistName(ECountersteerAssist Mode);
    const TCHAR* CountersteerAssistLabel(ECountersteerAssist Mode);
    ECountersteerAssist ParseCountersteerAssist(const FString& Text);
    // Physics-grounded gamepad/keyboard countersteer assist (100% real front-wheel
    // steering angle through MF6.2 tires, zero artificial yaw torque or hidden grip).
    FCountersteerAssistOutput StepCountersteerAssist(FCountersteerAssistState& State,
        const FCountersteerAssistInput& In,
        const FCountersteerAssistParams& Params = FCountersteerAssistParams{});

    struct FSteerGeometry
    {
        double SteeringRatio=DefaultSteeringRatio; // steering-wheel degrees per road-wheel degree
        double MaxSteerRad=Defaults::MaxSteerRad;  // road-wheel centre lock at low speed
        double WheelbaseM=Defaults::WheelbaseM;
        double TrackM=Defaults::TrackM;
        double AckermannFactor=1.0;     // 0 = parallel steering, 1 = full Ackermann
        double MechanicalTrailM=Defaults::MechanicalTrailM; // kingpin trail from Stage 4 (overridden from SuspLut in TourContact)
        double CasterTrailM=Defaults::CasterTrailM;         // legacy FeedbackFromTire additive trail (unused by FeedbackFromFrontAxle)
        double KingpinInclinationRad=Defaults::KingpinInclinationRad;
        double ScrubRadiusM=Gt3ScrubRadiusM; // [Real] m, negative = kingpin ground intercept outboard of patch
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
        double Deadzone=Defaults::InputDeadzone;
        double CurveExponent=1.0;
        double LinearScale=1.0;
        double QuadraticMix=0.0; // 0 = pure power curve, .48 = linear+quadratic gamepad stick feel
        // [Rationale] Digital key turn-in rate (s^-1): 100 ms tap reaches 40.8% lock
        // for fine keyboard modulation (preserves UnrealTour.Drive.Manual 0.40..0.42).
        double DigitalRatePerS=Defaults::DigitalRatePerS;     // s^-1
        // [Rationale] Steering return-to-center rate (s^-1, tau = 55.6 ms): matches
        // GT3 caster/pneumatic-trail rack self-aligning snap-back (95%->5% in 164 ms,
        // 95%->1% in 253 ms; down from 11.0 s^-1 / 268 ms & 414 ms lazy unwind tail).
        double ReturnRatePerS=Defaults::ReturnRatePerS;       // s^-1
        // [Rationale] Active opposite-lock reversal rate across zero (s^-1, tau = 45.5 ms):
        // full-lock zero-crossing in 31.5 ms (down from 13.0 s^-1 / 53.3 ms) for crisp
        // chicane transitions and oversteer catches without dead-lag.
        double ReverseRatePerS=Defaults::ReverseRatePerS;     // s^-1
        // [Rationale] Analog gamepad/wheel tracking rate (s^-1, tau = 62.5 ms):
        // reaches 95% target in 187 ms (down from 11.0 s^-1 / 272 ms) while staying
        // smooth and overshoot-free across 30/60/120 Hz.
        double WheelRatePerS=Defaults::WheelRatePerS;         // s^-1
    };
    struct FSteerState
    {
        double AngleRad=0.;
        double SpeedMps=0.;
        void Reset(){AngleRad=0.;SpeedMps=0.;}
    };

    struct FSteerEnvelopeParams
    {
        // [Rationale] 1.15x peak slick slip angle (7.16 deg -> 8.23 deg) added to
        // Ackermann kinematic angle atan(L*a_y/v^2) so the driver can reach and
        // modulate past peak front lateral force at all speeds (30-250+ km/h).
        double SlipAngleReserveScale=Defaults::SlipAngleReserveScale; // dimensionless multiplier on PeakSlipAngleDeg
        // [Rationale] Lower clamp floor (85% of PeakSlipAngleDeg) prevents high-speed
        // road-wheel lock collapse below usable slip authority.
        double MinSlipFloorScale=Defaults::MinSlipFloorScale;         // dimensionless multiplier on PeakSlipAngleDeg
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
        double TaperStartSpeedMps=Defaults::TaperStartSpeedMps;             // m/s (120 km/h)
        // [Rationale] Speed where high-speed authority plateau is reached (m/s):
        // 65.28 m/s (235 km/h) places 200 km/h at ~5.9 deg and 250 km/h at ~4.8 deg
        // road-wheel lock (bicycle model L*a_y/v^2 + (alpha_f-alpha_r) + transient margin).
        double TaperEndSpeedMps=Defaults::TaperEndSpeedMps;                 // m/s (235 km/h)
        // [Rationale] High-speed turn-in authority multiplier at >= 235 km/h
        // (0.54 * 8.86 deg = 4.78 deg road wheel ~ 64.6 deg steering wheel at 13.5:1),
        // eliminating 2x high-speed oversensitivity while keeping >1.8 g cornering grip.
        double HighSpeedAuthorityScale=Defaults::HighSpeedAuthorityScale;   // dimensionless in [0.35, 1.0]
        // [Rationale] Sideslip magnitude (rad) over which countersteering into the
        // skid (Demand * SideslipRad > 0 in UE +X fwd / +Y right frame) releases the
        // high-speed taper back to 1.0 so full PhysicalSteerLimitDeg catches slides.
        double CountersteerSlipStartRad=Defaults::CountersteerSlipStartRad; // rad (~2.0 deg onset)
        double CountersteerSlipFullRad=Defaults::CountersteerSlipFullRad;   // rad (~6.0 deg full unlock)
        // [Rationale] Opposing yaw-rate magnitude (rad/s) over which countersteering
        // against chassis rotation (Demand * YawRateRadS < 0) unlocks full lock early
        // during rapid rear breakaway before large sideslip develops.
        double CountersteerYawStartRadS=Defaults::CountersteerYawStartRadS; // rad/s (~6.9 deg/s onset)
        double CountersteerYawFullRadS=Defaults::CountersteerYawFullRadS;   // rad/s (~20.1 deg/s full unlock)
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

    // Physics 2.1 Pillar 2 (P1): Unified live-grip/downforce steering envelope &
    // smooth high-speed rate damping (replaces stacked dry PhysicalSteerLimitDeg * 0.54
    // truncation on GT3 manual drive while preserving calm gamepad/keyboard straight-line feel).
    namespace LiveEnvelopeConstants
    {
        inline constexpr double DefaultGravityMps2 = 9.81;        // m/s^2, standard gravitational acceleration [Real]
        inline constexpr double DefaultAirDensityKgM3 = 1.225;    // kg/m^3, ISA sea-level air density [Real]
        inline constexpr double DefaultDryEffectiveMu = 1.48;     // dimensionless, nominal dry FIA GT3 slick lateral mu [Real/Estimated]
        inline constexpr double MinEffectiveMu = 0.25;            // dimensionless, ice/deep-puddle lateral grip floor [Tuned]
        inline constexpr double MaxEffectiveMu = 2.10;            // dimensionless, upper grip sanity clamp [Tuned]
        inline constexpr double MinMassKg = 400.0;                // kg, lower mass guard for aero downforce term [Tuned]
        inline constexpr double MinLatAccelMps2 = 2.0;            // m/s^2, minimum cornering capability clamp [Tuned]
        inline constexpr double MaxLatAccelMps2 = 38.0;           // m/s^2, maximum aero-assisted lateral capability clamp [Tuned]
        inline constexpr double SteadyReserveScale = 1.05;        // dimensionless, steady-state peak-slip reserve [Real/Tuned]
        inline constexpr double CountersteerReserveScale = 1.25;  // dimensionless, slide-catch reserve under countersteer [Real/Tuned]
        inline constexpr double WetReserveGain = 0.15;            // dimensionless, mild wet slip-peak margin scale [Estimated]
        inline constexpr double RateDampStartSpeedMps = 33.33;    // m/s (120 km/h), smooth rate-damping onset [Tuned]
        inline constexpr double RateDampEndSpeedMps = 69.44;      // m/s (250 km/h), full rate-damping speed [Tuned]
        inline constexpr double RateDampMinTurnInScale = 0.62;    // dimensionless, calm high-speed turn-in rate scale [Tuned]
        inline constexpr double HydroplaneSteadyReserveFloor = 0.72; // dimensionless, hydroplaning steady turn-in reserve floor [Real/Tuned]
        inline constexpr double HydroplaneFloorScaleMin = 0.75;   // dimensionless, hydroplaning minimum lock floor scale [Tuned]
        inline constexpr double LiveFrontMuValidMin = 0.10;       // dimensionless, minimum valid live front MF6.2 MuY before fallback [Tuned]
        inline constexpr double LiveAlphaPeakValidMinDeg = 1.5;   // deg, minimum valid live front MF6.2 EffectiveAlphaPeakDeg before fallback [Tuned]
        inline constexpr double LiveAlphaPeakValidMaxDeg = 22.0;  // deg, upper sanity clamp on live front MF6.2 EffectiveAlphaPeakDeg [Tuned]
    }

    struct FLiveSteerEnvelopeInput
    {
        double SpeedMps = 0.0;
        double WheelbaseM = Defaults::CountersteerWheelbaseM;
        double MaxLockDeg = 26.0;
        double PeakSlipAngleDeg = 7.16;
        double EffectiveMu = LiveEnvelopeConstants::DefaultDryEffectiveMu;
        double MassKg = 1315.0;
        double AirDensityKgM3 = LiveEnvelopeConstants::DefaultAirDensityKgM3;
        double AeroClA = 1.75;
        double GravityMps2 = LiveEnvelopeConstants::DefaultGravityMps2;
        double Demand = 0.0;
        double YawRateRadS = 0.0;
        double SideslipRad = 0.0;
        double HydroplaneFactor = 0.0; // dimensionless [0..1], NASA TN D-2056 front-axle lift ratio (0 = dry 0-ULP)
    };

    // Shared pure-SI builder wiring live front MF6.2 EffectiveAlphaPeakDeg, HydroplaneFactor,
    // live effective MuY, and live circuit-trimmed / dirty-air / damage-scaled ClA identically
    // across TourModeDrive and TourModeRace (0-ULP parity with ParallelFor AI Car 0).
    FLiveSteerEnvelopeInput BuildGt3LiveSteerEnvelopeInput(
        double SpeedMps,
        double WheelbaseM,
        double MaxLockDeg,
        double FallbackPeakSlipAngleDeg,
        double LiveFrontAlphaPeakDeg,
        double LiveFrontMuY,
        double LiveFrontHydroplaneFactor,
        double FallbackGripScale,
        double FallbackFrontWetness,
        double MassKg,
        double AirDensityKgM3,
        double BaseAeroClA,
        double AeroTrimClAScale,
        double AeroDraftFactor,
        double DraftFrontDownforceLoss,
        double DamageDownforceScale,
        double Demand,
        double YawRateRadS,
        double SideslipRad);

    // Single physics-grounded road-wheel steering envelope (degrees):
    //   a_y_live(V) = mu_eff * (g + 0.5 * rho * ClA * V^2 / m)
    //   delta_lim   = clamp(atan(L * a_y_live / V^2) + alpha_peak * reserve(countersteer),
    //                       alpha_peak * MinSlipFloorScale, MaxLockDeg).
    double LiveGripSteerEnvelopeDeg(const FLiveSteerEnvelopeInput& In);

    // Smoothly damps manual turn-in slew rate above 120 km/h without truncating steady
    // steering authority or slowing countersteer / return-to-center response.
    void ApplyHighSpeedRateDamping(FInputFilter& InOutFilter, double SpeedMps,
        double Demand, double YawRateRadS, double SideslipRad);
    // [Source/Rationale] GT3 & performance road-car steering-wheel peak torque
    // (18.0 N*m) matching TourMode.cpp FFB normalization range so mid-corner
    // front rack loads map linearly into (-1, 1) without 514x saturation clipping.
    inline constexpr double DefaultFfbPeakTorqueNm=18.0; // [Real] N*m, full-scale FFB normalization torque

    struct FAxleSteerForces
    {
        double LeftFxN=0., LeftFyN=0., LeftAlignTorqueNm=0.;
        double RightFxN=0., RightFyN=0., RightAlignTorqueNm=0.;
        double MeanSlipAngleRad=0.;
    };

    // Physics 1.2 Pillar 2B: Compile-time per-car FIA GT3 electro-hydraulic power
    // steering (EHPS) calibration table (zero runtime allocation). Eliminates
    // 180-240 km/h high-downforce FFB flat-top clipping while keeping default
    // FEpsParams{} 100% unchanged for SU7 Ultra EV (0xABADB4E0010E52CC) & legacy tests.
    struct FGt3EpsProfile
    {
        ETourVehicleId VehicleId;
        double AssistLowSpeed;        // dimensionless, [Real/Tuned] EHPS boost <= 10 m/s
        double AssistHighSpeed;       // dimensionless, [Real/Tuned] EHPS boost >= 65 m/s
        double MaxAssistTorqueNm;     // N*m, [Real/Tuned] EHPS hydraulic/motor assist ceiling at steering wheel
        double FfbPeakTorqueNm;       // N*m, [Real/Tuned] full-scale 400 Hz FFB reference rim torque
    };

    inline constexpr FGt3EpsProfile Gt3EpsTable[5] = {
        // Physics 2.1 Pillar 4 (P3): Lowered EHPS saturation ceilings with matched baseline boost
        // engage the progressive tanh knee earlier for richer cornering load progression
        // while staying clip-free at 240 km/h and strictly < 30 Nm on 2-DOF serrated kerbs.
        // Lamborghini Huracan GT3 EVO2 (11.5:1 rack, 42/58 mid-V10)
        { ETourVehicleId::HuracanGt3,        0.810, 0.790,  82.0, 18.0 },
        // Porsche 911 GT3 R (992) (11.5:1 rack, 39/61 rear-Flat6, 6.86 deg caster, 16.0 Nm lighter 39%-front rim effort)
        { ETourVehicleId::Porsche992Gt3R,    0.820, 0.800, 128.0, 16.0 },
        // Mercedes-AMG GT3 Evo (11.8:1 rack, 51/49 front-mid V8)
        { ETourVehicleId::MercedesAmgGt3Evo, 0.855, 0.835,  96.0, 18.5 },
        // BMW M4 GT3 (12.0:1 rack, 50/50 long-WB front TT I6)
        { ETourVehicleId::BmwM4Gt3,          0.825, 0.805, 190.0, 18.5 },
        // McLaren 720S GT3 (11.2:1 rack, 42/58 mid-TT V8)
        { ETourVehicleId::McLaren720SGt3,    0.825, 0.805,  80.0, 18.0 },
    };

    struct FEpsParams
    {
        bool bEnabled=true;
        double AssistLowSpeed=DefaultEpsAssistLowSpeed;       // [Estimated] dimensionless boost fraction <= SpeedLowMps
        double AssistHighSpeed=DefaultEpsAssistHighSpeed;     // [Estimated] dimensionless boost fraction >= SpeedHighMps
        double SpeedLowMps=DefaultEpsSpeedLowMps;             // [Estimated] m/s (36 km/h)
        double SpeedHighMps=DefaultEpsSpeedHighMps;           // [Estimated] m/s (234 km/h)
        double MaxAssistTorqueNm=DefaultEpsMaxAssistTorqueNm; // [Estimated] N*m soft tanh assist ceiling at steering wheel
        double FfbPeakTorqueNm=DefaultFfbPeakTorqueNm;        // [Real] N*m full-scale FFB reference (FIA GT3 rim effort)
        double ServoTorqueLimitNm=DefaultServoTorqueLimitNm;  // [Estimated] N*m absolute safety clamp

        // Returns calibrated per-car EHPS parameters for all 5 FIA GT3 vehicles,
        // and default FEpsParams{} for SU7 Ultra EV (bit-exact 0 ULP preservation).
        static FEpsParams ForVehicle(ETourVehicleId VehicleId);
    };

    struct FColumnParams
    {
        double InertiaKgM2=DefaultColumnInertiaKgM2;                     // [Estimated] kg*m^2
        double DampingNmsPerRad=DefaultColumnDampingNmsPerRad;           // [Estimated] N*m*s/rad
        double CoulombFrictionNm=DefaultColumnCoulombFrictionNm;         // [Estimated] N*m
        double FrictionVelRadS=DefaultColumnFrictionVelRadS;             // [Estimated] rad/s
        double MaxWheelRad=DefaultColumnMaxWheelRad;                     // [Real] rad (+/-270 deg = 540 deg lock-to-lock)
        double StopStiffnessNmPerRad=DefaultColumnStopStiffnessNmPerRad; // [Estimated] N*m/rad
        double StopDampingNmsPerRad=DefaultColumnStopDampingNmsPerRad;   // [Estimated] N*m*s/rad
    };

    struct FColumnState
    {
        double AngleRad=0.;         // steering-wheel angle (rad, + = right)
        double OmegaRadS=0.;        // steering-wheel angular velocity (rad/s)
        double LastRoadTorqueNm=0.; // road torque acting on column shaft (-KingpinMomentNm / Ratio)
        double LastEpsTorqueNm=0.;  // EPS assist torque assisting driver against road load
        double LastFeltTorqueNm=0.; // driver-resisting felt rim torque (RackTorque - EpsTorque)
        void Reset() { *this = FColumnState{}; }
    };

    double CenterAngleFromSteeringWheel(double SteeringWheelRad,const FSteerGeometry& G);
    double SteeringWheelFromCenterAngle(double CenterAngleRad,const FSteerGeometry& G);
    FSteerFeedback FeedbackFromTire(double LateralForceN,double TireAlignTorqueNm,double SlipAngleRad,
        const FSteerGeometry& G,double FfbPeakTorqueNm=DefaultFfbPeakTorqueNm,double ServoTorqueLimitNm=DefaultServoTorqueLimitNm);
    // Physical per-wheel front-axle tie-rod & kingpin feedback (UE +X fwd / +Y right / +Z up):
    //   T_road,kp = -(Fy_L*t_m + Mz_L + Fy_R*t_m + Mz_R) + (Fx_L - Fx_R)*r_scrub
    //   M_kp      = -T_road,kp = Fy_L*t_m + Mz_L + Fy_R*t_m + Mz_R - (Fx_L - Fx_R)*r_scrub
    // Note: Mz_i from TourTire already equals t_p,i * Fy_i, so MechanicalTrailM
    // alone is multiplied by Fy_i (zero pneumatic-trail double counting).
    FSteerFeedback FeedbackFromFrontAxle(const FAxleSteerForces& Axle,
        const FSteerGeometry& Geom,double SpeedMps,
        const FEpsParams& Eps=FEpsParams{});
    // Huracan GT3 speed-sensitive EPS assist torque (N*m at steering-wheel shaft).
    double EvalEpsTorqueNm(double RackTorqueNm,double SpeedMps,const FEpsParams& Eps);
    // Unconditionally stable semi-implicit 2nd-order steering-column ODE step
    // (internally substepped <= 1/960 s for frame-rate invariance across 60-960 Hz).
    // Returns updated steering-wheel angle in radians.
    double StepColumn(FColumnState& State,double DriverTorqueNm,double KingpinMomentNm,
        double SpeedMps,double Dt,const FSteerGeometry& Geom,
        const FColumnParams& Col=FColumnParams{},const FEpsParams& Eps=FEpsParams{});
    double ApplyCurve(double Raw,const FInputFilter& F);
    // Single canonical pure analog brake/throttle pedal curve (0-ULP identity at Exponent=1.0, Deadzone=0.0).
    double ApplyPedalCurve(double Raw,double Exponent,double Deadzone=0.);
    // Integrates the steering filter toward Target (radians). Digital keys use
    // the tap/release rates; analog supports rate-limited wheel/gamepad input.
    double StepSteer(FSteerState& S,double TargetRad,double Dt,bool bDigital,const FInputFilter& F);
}
