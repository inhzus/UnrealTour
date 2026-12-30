#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"
#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"

// Per-wheel brake controller for the braking overhaul: progressive pedal map
// and brake assist, EBD dynamic balance (road/EV) or FIA GT3 mechanical
// dual-master-cylinder balance bar, slip-target Bosch M5 yaw-aware ABS with
// cycling, ESC brake-delta hooks, handbrake, regen blend and per-corner
// thermal stepping.
//
// Pure deterministic gameplay physics (SI). One Step call advances the pedal
// state, EBD, ABS and thermal nodes for all four wheels. It is safe to call at
// 30-240 Hz (fixed <= 1/240 s thermal substeps, rate-limited pressure changes,
// exponential/linear pedal ramps) and never allocates.
namespace TourBrakeController
{
    struct FAbsConfig;

    // Named SI / dimensionless constants with engineering provenance for pedal, EBD,
    // regen blend, and Bosch M5 motorsport ABS dynamics.
    namespace Constants
    {
        // --- Default controller struct & preset SI parameters ---
        inline constexpr double DefaultPedalDeadzone = 0.04;               // dimensionless, analog brake pedal deadzone [Real/Tuned]
        inline constexpr double DefaultKeyboardAttackPerS = 9.0;           // s^-1, road/EV keyboard ramp 0 -> 1 in ~0.11 s [Tuned]
        inline constexpr double DefaultKeyboardReleasePerS = 14.0;         // s^-1, road/EV keyboard release ramp [Tuned]
        inline constexpr double DefaultAnalogAttackPerS = 24.0;            // s^-1, road/EV analog pedal attack rate [Tuned]
        inline constexpr double DefaultAnalogReleasePerS = 18.0;           // s^-1, road/EV analog pedal release rate [Tuned]
        inline constexpr double DefaultAssistPressThreshold = 0.72;        // dimensionless, raw pedal threshold arming EBA [Real/Tuned]
        inline constexpr double DefaultAssistReleaseThreshold = 0.30;      // dimensionless, raw pedal threshold disarming EBA [Real/Tuned]
        inline constexpr double DefaultAssistPressRatePerS = 5.0;          // s^-1, emergency pedal rise rate arming EBA [Real/Tuned]

        inline constexpr double DefaultAbsTargetSlip = 0.095;              // dimensionless, default struct ABS target slip [Estimated]
        inline constexpr double DefaultAbsLowSlip = 0.080;                 // dimensionless, default struct ABS low hysteresis slip [Estimated]
        inline constexpr double DefaultAbsHighSlip = 0.125;                // dimensionless, default struct ABS high dump slip [Estimated]
        inline constexpr double DefaultAbsApplyRatePerS = 5.0;             // s^-1, default struct ABS rebuild rate [Estimated]
        inline constexpr double DefaultAbsReleaseRatePerS = 35.0;          // s^-1, default struct ABS dump rate [Estimated]
        inline constexpr double DefaultAbsFeedbackGain = 14.0;             // dimensionless, default struct ABS proportional gain [Estimated]
        inline constexpr double DefaultAbsMinScale = 0.02;                 // dimensionless, minimum ABS hydraulic pressure scale [Tuned]
        inline constexpr double DefaultAbsHighSpeedReduction = 0.015;      // dimensionless, high-speed target slip reduction [Estimated]
        inline constexpr double DefaultAbsHighSpeedRefMps = 90.0;          // m/s (324 km/h), full high-speed slip reduction reference [Estimated]
        inline constexpr double DefaultAbsLateralPenalty = 0.25;           // dimensionless, cornering lateral utilization slip penalty [Estimated]
        inline constexpr double DefaultAbsSplitMuGain = 0.15;              // dimensionless, split-mu surface scale target shift [Estimated]
        inline constexpr double DefaultAbsDutySmoothingPerS = 20.0;        // s^-1, ABS duty filter bandwidth [Tuned]
        inline constexpr int32 DefaultAbsSensorTeeth = 48;                 // count, Bosch M5 active Hall-effect tone-ring teeth [Real]
        inline constexpr double DefaultAbsValveMinDwellS = 0.003;          // s (3 ms), solenoid valve chatter guard at 960-1920 Hz [Real/Tuned]
        inline constexpr double DefaultAbsPumpRecoveryPerS = 6.0;          // s^-1, hydraulic ABS pump accumulator recovery rate [Estimated]

        inline constexpr double RacePresetAbsTargetSlip = 0.10;            // dimensionless, GT3Race/SU7 baseline ABS target slip [Estimated]
        inline constexpr double RacePresetAbsLowSlip = 0.090;              // dimensionless, GT3Race/SU7 baseline ABS low slip [Estimated]
        inline constexpr double RacePresetAbsHighSlip = 0.135;             // dimensionless, GT3Race/SU7 baseline ABS high slip [Estimated]
        inline constexpr double RacePresetAbsApplyRatePerS = 36.0;         // s^-1, GT3Race/SU7 ABS pressure rebuild rate [Estimated]
        inline constexpr double RacePresetAbsReleaseRatePerS = 40.0;       // s^-1, GT3Race/SU7 ABS solenoid dump rate [Estimated]
        inline constexpr double RacePresetAbsFeedbackGain = 18.0;          // dimensionless, GT3Race/SU7 ABS feedback gain [Estimated]
        inline constexpr double RacePresetAbsHighSpeedReduction = 0.008;   // dimensionless, GT3Race/SU7 high-speed slip reduction [Estimated]
        inline constexpr double RacePresetEbdSlewRatePerS = 8.0;           // s^-1, GT3Race/SU7 dynamic EBD bias slew rate [Tuned]

        inline constexpr double RoadPresetAbsTargetSlip = 0.105;           // dimensionless, road CCB ABS target slip [Estimated]
        inline constexpr double RoadPresetAbsLowSlip = 0.085;              // dimensionless, road CCB ABS low slip [Estimated]
        inline constexpr double RoadPresetAbsHighSlip = 0.150;             // dimensionless, road CCB ABS high slip [Estimated]
        inline constexpr double RoadPresetEbdBaseFrontShare = TourBrakeHardware::Constants::RoadDefaultFrontShare; // dimensionless, road CCB static front share [Real/Estimated]

        inline constexpr double DefaultEbdBaseFrontShare = TourBrakeHardware::Constants::DefaultFrontShare;      // dimensionless, default baseline front share [Estimated]
        inline constexpr double DefaultEbdMinFrontShare = TourBrakeHardware::Constants::DefaultEbdMinShare;      // dimensionless, default EBD min front share clamp [Estimated]
        inline constexpr double DefaultEbdMaxFrontShare = TourBrakeHardware::Constants::DefaultEbdMaxShare;      // dimensionless, default EBD max front share clamp [Estimated]
        inline constexpr double DefaultEbdLoadTransferGain = 0.55;         // dimensionless, EBD load-transfer fallback gain [Estimated]
        inline constexpr double DefaultEbdCapacityGain = 0.35;             // dimensionless, EBD tire capacity gain [Estimated]
        inline constexpr double DefaultEbdReferenceShare = 0.60;           // dimensionless, EBD static load reference share [Estimated]
        inline constexpr double DefaultEbdSlewRatePerS = 0.85;             // s^-1, default struct EBD front-share slew rate [Tuned]
        inline constexpr double DefaultEbdRearSlipProtection = 0.90;       // dimensionless, EBD rear slip margin [Estimated]
        inline constexpr double DefaultEbdLeftRightGain = 0.35;            // dimensionless, per-wheel L/R EBD trim gain [Estimated]
        inline constexpr double DefaultEbdMaxLeftRightTrim = 0.20;         // dimensionless, max +/-20% per-wheel EBD trim [Tuned]
        inline constexpr double DefaultEbdLeftRightSlewPerS = 6.0;         // s^-1, per-wheel EBD trim slew rate [Tuned]

        inline constexpr double DefaultRegenHandoffEndMps = 5.0;           // m/s (18 km/h), low-speed regen friction handoff speed [Real]
        inline constexpr double DefaultRegenMaxShare = 0.65;               // dimensionless, max EV regenerative braking torque share [Real/Estimated]
        inline constexpr double DefaultRegenSmoothTauS = 0.04;             // s (40 ms), regen handoff low-pass smoothing tau [Tuned]

        inline constexpr double DefaultMaxEscDeltaNm = 2500.0;             // N*m, default max per-wheel ESC brake delta [Estimated]
        inline constexpr double DefaultWheelRadiusM = 0.350;               // m, default rolling radius [Real]
        inline constexpr double DefaultInitialTempC = 40.0;                // C, default initial thermal node temperature [Real]
        inline constexpr double AmbientOverrideSentinelC = -1000.0;        // C, sentinel value selecting Tuning.AmbientC [Tuned]

        // [Real/Estimated] Monotonic Bosch M5 motorsport ABS map scale multipliers
        // applied relative to each vehicle's calibrated BaseTargetSlip/LowSlip/HighSlip
        // (prevents clobbering GT3 0.071 slick targets with SU7 0.100 values):
        // Competition (most permissive dry) > Weak > Default (1.00x calibrated) > Strong (wet/safe).
        inline constexpr double AbsScaleCompetition = 1.18;        // dimensionless, permissive dry-track map
        inline constexpr double AbsScaleWeak = 1.09;               // dimensionless, low-intervention sport map
        inline constexpr double AbsScaleDefault = 1.00;            // dimensionless, calibrated baseline map
        inline constexpr double AbsScaleStrong = 0.86;             // dimensionless, conservative wet/high-stability map
        inline constexpr double AbsMinTargetSlipFloor = 0.035;     // dimensionless, absolute ABS target slip floor
        inline constexpr double AbsMaxTargetSlipCeiling = 0.160;   // dimensionless, absolute ABS target slip ceiling

        // [Real/Estimated] Non-omniscient Bosch M5 wheel-slip & solenoid dynamics
        // (zero CapTorque peeking — regulated purely from tone-ring wheel speed, slip & decel):
        inline constexpr double AbsSensorPeriodDefaultS = 0.0025;  // s (400 Hz), Bosch M5 active Hall-effect internal cadence
        inline constexpr double AbsSensorClockResolutionS = 0.0001;// s (10 kHz), Hall-effect tooth-period timer capture resolution
        inline constexpr double AbsSensorMinQuantMps = 0.02;       // m/s, minimum quantized wheel-speed step
        inline constexpr double AbsSensorMaxQuantMps = 0.25;       // m/s, maximum quantized wheel-speed step at high speed
        inline constexpr double AbsSlipFilterTauS = 0.004;         // s (4 ms), fast wheel-slip low-pass filter tau
        inline constexpr double AbsSlipRateLeadS = 0.012;          // s (12 ms), phase-lead derivative horizon (lambda + tau*dlambda/dt)
        inline constexpr double AbsDumpWheelDecelMps2 = 24.0;      // m/s^2 (~2.45 g), wheel circumferential decel dump trigger
        inline constexpr double AbsMaxDumpRateMult = 1.45;         // dimensionless, bounded solenoid dump rate multiplier (prevents deep 50% initial bite hole)
        inline constexpr double AbsMaxSingleStepDump = 0.22;       // dimensionless, coarse-Dt (30 Hz) single-step dump stability cap
        inline constexpr double AbsMinActiveSpeedMps = 1.1;        // m/s (~4.0 km/h), Bosch M5 low-speed ABS cutout below 1.5 m/s lockup detector
        inline constexpr double AbsHoldGainPerSlip = 1.15;         // dimensionless, light proportional trim inside Hold band (preserves Bosch M5 valve cycling)
        inline constexpr double AbsAccumulatorDrainPerS = 0.45;    // s^-1, hydraulic accumulator drain rate during Dump
        inline constexpr double AbsAccumulatorMinPressure = 0.65;  // dimensionless, hydraulic accumulator pressure floor
        inline constexpr double AbsDutySnapZeroThreshold = 1.0e-4; // dimensionless, snap-to-zero floor for decaying Abs.Duty when !bAbsAllowed [Tuned]

        // [Real/Estimated] Yaw-aware trail-braking ABS per-wheel target slip modulation:
        // protects the loaded outside front wheel against understeer washout while allowing
        // controlled inside-wheel rotation and tightening the rear axle under oversteer sideslip.
        inline constexpr double AbsYawSteerThresholdRad = 0.025;   // rad (~1.4 deg), turn-in steering detection deadband
        inline constexpr double AbsYawRateRefRadS = 0.65;          // rad/s, full cornering yaw-rate modulation reference
        inline constexpr double AbsYawOutsideFrontTightenFrac = 0.08;   // dimensionless, -8% outside front slip tightening
        inline constexpr double AbsYawInsideFrontTrailBonusFrac = 0.10; // dimensionless, +10% inside front trail-brake bonus
        inline constexpr double AbsYawInsideRearTrailBonusFrac = 0.06;  // dimensionless, +6% inside rear trail-brake bonus
        inline constexpr double AbsYawSideslipGuardRad = 0.060;    // rad (~3.4 deg), sideslip onset for rear oversteer guard
        inline constexpr double AbsYawSideslipFullRad = 0.180;     // rad (~10.3 deg), full rear stability tightening sideslip
        inline constexpr double AbsYawOversteerRearTightenFrac = 0.18;  // dimensionless, up to -18% rear slip tightening under oversteer

        // [Real] P1-9 Vented FIA GT3 cast-iron brake rotor dimensions (Brembo / AP Racing / Alcon):
        // 36 mm front / 32 mm rear vented rotors with 0.62 effective solid-volume fraction
        // (internal curved cooling vanes), preventing carbon-ceramic 44 mm / 1.0 solid-disc
        // volume from inflating cast-iron rotor mass to ~30.7 kg.
        inline constexpr double Gt3CastIronFrontThicknessM = 0.036;   // m, 36 mm FIA GT3 vented front cast-iron rotor thickness [Real]
        inline constexpr double Gt3CastIronRearThicknessM = 0.032;    // m, 32 mm FIA GT3 vented rear cast-iron rotor thickness [Real]
        inline constexpr double Gt3CastIronVentilationFactor = 0.62;  // dimensionless, vented vane-core solid volume fraction [Real/Estimated]

        // [Real] Shared FIA GT3 cast-iron brake rotor, sintered race pad, pedal & Bosch M5 constants:
        // (carbon-ceramic banned by FIA GT3 regs; shared invariants factored out of per-car table).
        namespace Gt3Common
        {
            inline constexpr double CastIronDensityKgM3 = 7200.0;        // kg/m^3, grey cast iron rotor density [Real]
            inline constexpr double FrontPadMuOptimal = 0.50;            // dimensionless, Pagid RSL29 / Brembo sintered front pad [Real]
            inline constexpr double RearPadMuOptimal = 0.48;             // dimensionless, sintered rear endurance/sprint pad [Real]
            inline constexpr double PadColdFraction = 0.90;              // dimensionless, sprint race pad cold bite fraction [Real]
            inline constexpr double PadOptimalLowC = 150.0;              // C, race pad operating window lower bound [Real]
            inline constexpr double WheelRadiusM = 0.340;                // m, normalized FIA GT3 slick rolling radius [Real]
            // Physics 2.1 Pillar 1 (P0): Single physical pad-clearance deadzone (1.5%) and smooth
            // progressive load-cell hydraulic curve (Exponent = 1.10, Master.PedalDeadTravel = 0.0),
            // eliminating the cascaded 7.36% linear / 18.6% gamepad deadzone and x^0.94 bite cliff.
            inline constexpr double PedalDeadzone = 0.015;               // dimensionless, single 1.5% pad knock-back deadzone [Real]
            inline constexpr double MasterPedalDeadTravel = 0.0;         // dimensionless, zero cascaded second deadzone [Real]
            inline constexpr double PedalExponent = 1.06;                // dimensionless, progressive load-cell hydraulic master curve [Real/Tuned]
            inline constexpr double KeyboardBrakeAttackPerS = 22.0;      // s^-1, crisp 45 ms keyboard brake stamp without EBA [Tuned]
            inline constexpr double KeyboardBrakeReleasePerS = 20.0;     // s^-1, 50 ms crisp trail-brake release [Tuned]
            inline constexpr double AnalogBrakeAttackPerS = 32.0;        // s^-1, 31 ms direct pedal response [Tuned]
            inline constexpr double AbsFeedForwardGain = 0.90;           // dimensionless, Bosch M5 motorsport ABS solenoid headroom [Real/Estimated]
        }

        // [Real/Estimated] Named Bosch M5 ABS mode scaling constants (eliminates inline magic floats in ApplyAbsMode):
        inline constexpr double AbsFallbackTargetSlip = 0.10;            // dimensionless, default fallback target slip when uninitialized [Estimated]
        inline constexpr double AbsFallbackLowSlipFrac = 0.85;           // dimensionless, default fallback LowSlip / TargetSlip ratio [Estimated]
        inline constexpr double AbsFallbackHighSlipFrac = 1.35;          // dimensionless, default fallback HighSlip / TargetSlip ratio [Estimated]
        inline constexpr double AbsFallbackApplyRatePerS = 5.0;          // s^-1, default fallback ABS re-apply rate [Estimated]
        inline constexpr double AbsFallbackReleaseRatePerS = 35.0;       // s^-1, default fallback ABS solenoid dump rate [Estimated]
        inline constexpr double AbsFallbackFeedbackGain = 10.0;          // dimensionless, default fallback ABS feedback gain [Estimated]
        inline constexpr double AbsFallbackLateralPenalty = 0.25;        // dimensionless, default fallback lateral utilization slip penalty [Estimated]
        inline constexpr double AbsLowSlipFloorScale = 0.80;             // dimensionless, LowSlip clamp lower bound relative to AbsMinTargetSlipFloor [Tuned]
        inline constexpr double AbsLowSlipCeilingScale = 0.95;           // dimensionless, LowSlip clamp upper bound relative to TargetSlip [Tuned]
        inline constexpr double AbsHighSlipFloorScale = 1.10;            // dimensionless, HighSlip clamp lower bound relative to TargetSlip [Tuned]
        inline constexpr double AbsHighSlipCeilingScale = 1.35;          // dimensionless, HighSlip clamp upper bound relative to AbsMaxTargetSlipCeiling [Tuned]
        inline constexpr double AbsMinLateralPenalty = 0.05;             // dimensionless, lower clamp for scaled LateralSlipPenalty [Tuned]
        inline constexpr double AbsMaxLateralPenalty = 0.55;             // dimensionless, upper clamp for scaled LateralSlipPenalty [Tuned]
        inline constexpr double AbsBaseInitEps = 1.0e-6;                 // dimensionless, threshold to detect uninitialized Base* ABS fields [Tuned]

        // --- Pedal, EBD, Regen, Sensor & Solenoid runtime threshold constants ---
        inline constexpr double PedalZeroSnapEps = 1.0e-5;               // dimensionless, raw pedal snap-to-zero threshold [Tuned]
        inline constexpr double MaxAnalogDeadzone = 0.35;                // dimensionless, upper safety clamp on analog deadzone [Tuned]
        inline constexpr double MinPedalActiveSpan = 0.05;               // dimensionless, minimum active analog pedal range [Tuned]
        inline constexpr double MinAnalogExponent = 0.4;                 // dimensionless, lower safety clamp on analog exponent [Tuned]
        inline constexpr double MaxAnalogExponent = 3.0;                 // dimensionless, upper safety clamp on analog exponent [Tuned]
        inline constexpr double DigitalPedalEps = 1.0e-4;                // dimensionless, digital (0/1) keyboard press detection margin [Tuned]
        inline constexpr double MinRiseRateDtS = 1.0e-6;                 // s, safe dt guard for pedal rise rate [Tuned]
        inline constexpr double FastPressStepThreshold = 0.15;           // dimensionless, single-frame pedal jump arming EBA [Tuned]
        inline constexpr double PedalTargetSnapEps = 1.0e-7;             // dimensionless, effective pedal convergence snap tolerance [Tuned]

        inline constexpr double HighSpeedSlipOnsetMps = 40.0;            // m/s (144 km/h), speed above which high-speed ABS slip taper begins [Estimated]
        inline constexpr double MaxLateralPenaltyClamp = 0.60;           // dimensionless, upper clamp on fractional lateral slip penalty [Tuned]
        inline constexpr double SplitMuDeltaLimit = 0.03;                // dimensionless, max split-mu target slip shift (+/-3%) [Tuned]
        inline constexpr double YawRateActiveDeadbandRadS = 0.05;        // rad/s, minimum yaw rate engaging yaw-aware ABS modulation [Tuned]
        inline constexpr double SteerAuthSpanRad = 0.12;                 // rad (~6.9 deg), steering angle span for full cornering authority [Tuned]
        inline constexpr double MinSideslipGuardSpanRad = 0.01;          // rad, safe denominator guard for sideslip ramp [Tuned]

        inline constexpr double MinWheelRadiusM = 0.05;                  // m, lower safety bound on wheel radius [Tuned]
        inline constexpr double MaxWheelRadiusM = 2.0;                   // m, upper safety bound on wheel radius [Tuned]
        inline constexpr double MinEbdCapacityDenomN = 1.0;              // N, safe denominator guard for EBD load/capacity sum [Tuned]
        inline constexpr double DisabledEbdMinShare = 0.3;               // dimensionless, safety clamp floor when EBD disabled [Tuned]
        inline constexpr double DisabledEbdMaxShare = 0.85;              // dimensionless, safety clamp ceiling when EBD disabled [Tuned]
        inline constexpr double MinCornerFadeClamp = 0.25;               // dimensionless, lower clamp on corner thermal-hydraulic headroom [Tuned]
        inline constexpr double MaxPerWheelTrimClamp = 0.45;             // dimensionless, upper safety clamp on per-wheel L/R EBD trim [Tuned]
        inline constexpr double MinSurfaceMuScale = 0.2;                 // dimensionless, lower safety clamp on surface mu scale [Tuned]
        inline constexpr double MaxSurfaceMuScale = 1.5;                 // dimensionless, upper safety clamp on surface mu scale [Tuned]
        inline constexpr double MinRegenHandoffSpanMps = 0.1;            // m/s, minimum regen handoff speed ramp width [Tuned]
        inline constexpr double MinRegenTauS = 1.0e-6;                   // s, minimum exponential smoothing tau for regen blend [Tuned]
        inline constexpr double UncappedTireTorqueNm = 1.0e9;            // N*m, sentinel cap torque when TireCapacityN <= 0 [Tuned]
        inline constexpr double WetBiteActiveEps = 1.0e-9;               // dimensionless, wet-film active bite multiplication epsilon [Tuned]

        inline constexpr double MinSensorTeeth = 4.0;                    // count, lower safety bound on tone-ring tooth count [Tuned]
        inline constexpr double MinSensorPeriodS = 1.0e-4;               // s, lower bound enabling discrete sensor cadence [Tuned]
        inline constexpr double MinToothArcM = 1.0e-4;                   // m, safe denominator guard for tooth arc length [Tuned]
        inline constexpr double SensorNoiseEps = 1.0e-9;                 // m/s, threshold enabling synthetic tone-ring noise [Tuned]
        inline constexpr uint32 SensorNoiseHashMulA = 2654435761u;       // dimensionless, Knuth multiplicative hash constant [Real]
        inline constexpr uint32 SensorNoiseHashMulB = 2246822519u;       // dimensionless, xxHash prime mixing constant [Real]
        inline constexpr double SensorNoiseHalfRange = 32767.5;          // dimensionless, 16-bit signed-unit normalization divisor [Real]
        inline constexpr double WheelDecelMinMps2 = -60.0;               // m/s^2, lower clamp on measured wheel deceleration [Tuned]
        inline constexpr double WheelDecelMaxMps2 = 120.0;               // m/s^2, upper clamp on measured wheel deceleration [Tuned]
        inline constexpr double WheelDecelFilterTauS = 0.012;            // s (12 ms), tone-ring wheel-decel low-pass filter tau [Real/Estimated]
        inline constexpr double MinDerivDtS = 1.0e-5;                    // s, safe dt guard for numerical differentiation [Tuned]
        inline constexpr double MaxMeasuredSlip = 2.0;                   // dimensionless, upper clamp on measured braking slip [Tuned]
        inline constexpr double MinSlipSpeedDenomMps = 2.0;              // m/s, low-speed denominator floor for slip quantization [Tuned]
        inline constexpr double MaxSpeedDiffSlip = 1.5;                  // dimensionless, upper clamp on tone-ring speed-diff slip [Tuned]
        inline constexpr double MinSlipQuantum = 1.0e-6;                 // dimensionless, minimum slip quantization step [Tuned]
        inline constexpr double MinBaseTargetSlip = 0.02;                // dimensionless, safe denominator floor for target slip scaling [Tuned]
        inline constexpr double MinEffLowSlip = 0.015;                   // dimensionless, absolute lower bound on effective LowSlip [Tuned]
        inline constexpr double MaxEffLowSlipFrac = 0.96;                // dimensionless, upper ratio of EffLowSlip to TargetSlip [Tuned]
        inline constexpr double MinEffHighSlipFrac = 1.08;               // dimensionless, lower ratio of EffHighSlip to TargetSlip [Tuned]
        inline constexpr double MaxEffHighSlip = 0.22;                   // dimensionless, absolute upper bound on effective HighSlip [Tuned]
        inline constexpr double MinPedalForAbs = 0.01;                   // dimensionless, minimum effective pedal enabling ABS [Tuned]
        inline constexpr double MinTorqueForAbsNm = 1.0;                 // N*m, minimum requested torque enabling ABS [Tuned]
        inline constexpr double SlipRateMinPerS = -20.0;                 // s^-1, lower clamp on filtered slip derivative [Tuned]
        inline constexpr double SlipRateMaxPerS = 40.0;                  // s^-1, upper clamp on filtered slip derivative [Tuned]
        inline constexpr double ExcessDecelMinSlipRatePerS = 0.05;       // s^-1, min positive slip rate confirming decel dump [Tuned]
        inline constexpr double EmergencyHighSlipRatePerS = -0.25;       // s^-1, slip rate guard for emergency high-slip dump [Tuned]
        inline constexpr double EmergencyHighSlipMult = 1.25;            // dimensionless, severe slip bypass multiple of EffHighSlip [Tuned]
        inline constexpr double DumpHighSlipRatePerS = -0.35;            // s^-1, slip rate threshold for high-slip dump [Tuned]
        inline constexpr double DumpPredSlipRatePerS = 0.10;             // s^-1, slip rate threshold for phase-lead dump [Tuned]
        inline constexpr double DumpTargetSlipRatePerS = 0.15;           // s^-1, slip rate threshold for target-exceedance dump [Tuned]
        inline constexpr double ApplySlipRatePerS = -0.05;               // s^-1, recovering slip rate enabling pressure rebuild [Tuned]
        inline constexpr double DecelBoostSpanMps2 = 25.0;               // m/s^2, excess wheel-decel normalization span [Tuned]
        inline constexpr double DecelBoostMax = 0.8;                     // dimensionless, maximum excess-decel dump rate boost [Tuned]
        inline constexpr double UrgencyFloorEmergency = 0.80;            // dimensionless, minimum dump urgency on emergency high slip [Tuned]
        inline constexpr double UrgencyFloorNormal = 0.45;               // dimensionless, minimum dump urgency on normal ABS dump [Tuned]
        inline constexpr double ApplyFullSnapSlipFrac = 0.6;             // dimensionless, low-slip fraction snapping scale to 1.0 [Tuned]
        inline constexpr double ScaleFullSnapThreshold = 0.999;          // dimensionless, threshold snapping ABS scale to 1.0 [Tuned]
        inline constexpr double PumpRecoveryActiveScale = 0.15;          // dimensionless, accumulator recovery rate multiplier while ABS active [Tuned]
        inline constexpr double PumpRecoveryIdleScale = 0.25;            // dimensionless, accumulator recovery rate multiplier while ABS idle [Tuned]
        inline constexpr double CycleDirEps = 1.0e-4;                    // dimensionless, minimum scale step registering valve direction [Tuned]
        inline constexpr double CycleMinFlipDelta = 0.012;               // dimensionless, hysteresis amplitude counting one ABS cycle [Tuned]
        inline constexpr double CycleResetSlipFrac = 0.5;                // dimensionless, low-slip fraction resetting cycle direction [Tuned]
        inline constexpr double AbsActiveScaleThreshold = 0.995;         // dimensionless, scale below which ABS is flagged active [Tuned]
        inline constexpr double LockupMinSpeedMps = 1.5;                 // m/s (5.4 km/h), standstill cutoff for wheel lockup flag [Real/Tuned]
        inline constexpr double LockupSlipAbsOn = 0.38;                  // dimensionless, deep slip threshold flagging lockup with ABS on [Tuned]
        inline constexpr double LockupTorqueMarginAbsOn = 1.05;          // dimensionless, torque-to-capacity margin for ABS-on lockup flag [Tuned]
        inline constexpr double LockupSlipAbsOff = 0.32;                 // dimensionless, slip threshold flagging lockup with ABS off [Tuned]
        inline constexpr double LockupTorqueMarginAbsOff = 1.02;         // dimensionless, torque-to-capacity margin for ABS-off lockup flag [Tuned]
        inline constexpr double MaxEbdPressureTrimScale = 1.5;           // dimensionless, upper clamp on EBD pressure trim telemetry [Tuned]
        inline constexpr double MinCoolingScale = 0.2;                   // dimensionless, lower clamp on per-wheel cooling scale [Tuned]
        inline constexpr double MaxCoolingScale = 1.5;                   // dimensionless, upper clamp on per-wheel cooling scale [Tuned]
        inline constexpr double MinWheelInertiaScale = 0.5;              // dimensionless, lower clamp on per-wheel ABS decel inertia scale [Tuned]
        inline constexpr double MaxWheelInertiaScale = 3.0;              // dimensionless, upper clamp on per-wheel ABS decel inertia scale [Tuned]
        inline constexpr double MinCombinedFade = 0.01;                  // dimensionless, lower clamp on combined brake fade [Tuned]
        inline constexpr double AbsIntensityMinDenom = 0.15;             // dimensionless, safe denominator floor for ABS intensity telemetry [Tuned]
        inline constexpr double AbsDumpMinIntensity = 0.5;               // dimensionless, minimum HUD/audio ABS intensity during Dump state [Tuned]
        inline constexpr double AxleHalfFactor = 0.5;                    // dimensionless, half-axle zero-sum EBD telemetry factor [Real]
        inline constexpr double SmoothStepLinearCoeff = 3.0;             // dimensionless, Hermite smoothstep linear coeff [Real]
        inline constexpr double SmoothStepCubicCoeff = 2.0;              // dimensionless, Hermite smoothstep cubic coeff [Real]
    }

    // Physics 1.0 Pillar A: Table-driven POD brake hardware, bias & Bosch M5 ABS calibration
    // replacing the 255-line copy-paste 5-car switch in TourBrakeController::ForGt3Vehicle().
    struct FGt3BrakeProfile
    {
        ETourVehicleId VehicleId;
        double CastIronCpJPerKgK;       // J/(kg*K), high-carbon cast iron specific heat [Real]
        double FrontDiscRadiusM;        // m, front vented cast-iron rotor outer radius [Real]
        double RearDiscRadiusM;         // m, rear vented cast-iron rotor outer radius [Real]
        double FrontPadMeanRadiusM;     // m, 6-piston front caliper pad mean swept radius [Real]
        double RearPadMeanRadiusM;      // m, 4-piston rear caliper pad mean swept radius [Real]
        double FrontPistonDiameterM;    // m, 6-piston front caliper equivalent piston diameter [Real]
        double RearPistonDiameterM;     // m, 4-piston rear caliper equivalent piston diameter [Real]
        double MasterMaxPressureBar;    // bar, dual-master peak line pressure [Real]
        double BrakeAttackTauS;         // s, braided steel race-line pressure build tau [Real/Estimated]
        double BrakeReleaseTauS;        // s, braided steel race-line pressure release tau [Real/Estimated]
        double AbsApplyRatePerS;        // s^-1, Bosch M5 hydraulic re-apply rate [Real/Estimated]
        double AbsReleaseRatePerS;      // s^-1, Bosch M5 bounded solenoid dump rate [Real/Estimated]
        double AbsTargetSlip;           // dimensionless, Bosch M5 regulated longitudinal slip target [Real/Estimated]
        double AbsLowSlip;              // dimensionless, Bosch M5 release hysteresis floor [Real/Estimated]
        double AbsHighSlip;             // dimensionless, Bosch M5 high-slip dump onset [Real/Estimated]
        double AbsLateralSlipPenalty;   // dimensionless, cornering trail-braking slip tightening [Real/Estimated]
        double EbdBaseFrontShare;       // dimensionless, static mechanical balance-bar front brake bias [Real]
        double EbdMinFrontShare;        // dimensionless, minimum EBD front share clamp [Real/Tuned]
        double EbdMaxFrontShare;        // dimensionless, maximum EBD front share clamp [Real/Tuned]
        double EbdReferenceShare;       // dimensionless, static front weight reference [Real]
    };

    // Compile-time constexpr POD registry for all 5 FIA GT3 vehicles (zero runtime allocation).
    struct FGt3BrakeTable
    {
        static constexpr int32 NumVehicles = 5;
        static constexpr FGt3BrakeProfile Entries[NumVehicles] = {
            // Lamborghini Huracan GT3 EVO2: Brembo 380 mm F / 355 mm R, 61.0% front bias, 42/58 mid-V10
            { ETourVehicleId::HuracanGt3,        480.0, 0.190, 0.1775, 0.1425, 0.133, 0.0235, 0.0225, 112.0, 0.030, 0.030, 12.5, 32.0, 0.071, 0.059, 0.108, 0.25, 0.610, 0.42, 0.78, 0.42 },
            // Porsche 911 GT3 R (992): AP Racing 390 mm F / 370 mm R, 57.5% front bias, 39/61 rear-Flat6
            { ETourVehicleId::Porsche992Gt3R,    460.0, 0.195, 0.1850, 0.1550, 0.145, 0.0240, 0.0235, 112.0, 0.028, 0.028, 13.5, 34.0, 0.068, 0.056, 0.104, 0.22, 0.575, 0.40, 0.74, 0.39 },
            // Mercedes-AMG GT3 Evo: Brembo 390 mm F / 355 mm R, 64.5% front bias, 51/49 front-mid V8
            { ETourVehicleId::MercedesAmgGt3Evo, 475.0, 0.195, 0.1775, 0.1500, 0.133, 0.0242, 0.0222, 114.0, 0.029, 0.029, 12.8, 32.5, 0.072, 0.060, 0.110, 0.24, 0.645, 0.48, 0.80, 0.51 },
            // BMW M4 GT3: Alcon 390 mm F / 355 mm R, 63.5% front bias, 50/50 front-TT I6
            { ETourVehicleId::BmwM4Gt3,          475.0, 0.195, 0.1775, 0.1500, 0.134, 0.0240, 0.0224, 113.0, 0.029, 0.029, 13.0, 33.0, 0.071, 0.059, 0.108, 0.23, 0.635, 0.46, 0.79, 0.50 },
            // McLaren 720S GT3: AP Racing 390 mm F / 350 mm R, 60.5% front bias, 42/58 mid-TT V8
            { ETourVehicleId::McLaren720SGt3,    470.0, 0.195, 0.1750, 0.1480, 0.132, 0.0236, 0.0226, 112.0, 0.028, 0.028, 13.2, 33.5, 0.070, 0.058, 0.106, 0.24, 0.605, 0.42, 0.77, 0.42 },
        };

        static constexpr const FGt3BrakeProfile& Find(ETourVehicleId VehicleId)
        {
            for (int32 I = 0; I < NumVehicles; ++I)
            {
                if (Entries[I].VehicleId == VehicleId)
                    return Entries[I];
            }
            return Entries[0]; // Default fallback: Huracan GT3 EVO2
        }
    };

    // Monotonic driver-selectable ABS maps (P2):
    // Off (0) -> Competition (1, most permissive dry race) -> Weak (2, sport)
    //         -> Default (3, calibrated baseline) -> Strong (4, wet/conservative).
    // ApplyAbsMode scales relative to each vehicle's calibrated BaseTargetSlip
    // rather than overwriting GT3 targets with SU7 values.
    enum class EAbsMode : uint8
    {
        Off = 0,
        Competition = 1,
        Weak = 2,
        Default = 3,
        Strong = 4
    };
    const TCHAR* AbsModeName(EAbsMode Mode);
    const TCHAR* AbsModeLabel(EAbsMode Mode);
    EAbsMode ParseAbsMode(const FString& Name);
    void ApplyAbsMode(FAbsConfig& Abs, EAbsMode Mode);

    struct FPedalConfig
    {
        double AnalogDeadzone = Constants::DefaultPedalDeadzone;
        double AnalogExponent = 1.0;
        double KeyboardAttackPerS = Constants::DefaultKeyboardAttackPerS;     // 0 -> 1 in ~0.11 s
        double KeyboardReleasePerS = Constants::DefaultKeyboardReleasePerS;
        double AnalogAttackPerS = Constants::DefaultAnalogAttackPerS;
        double AnalogReleasePerS = Constants::DefaultAnalogReleasePerS;
        bool bProgressiveDigital = true;
        bool bBrakeAssist = true;
        double AssistPressThreshold = Constants::DefaultAssistPressThreshold;     // raw pedal that arms emergency assist
        double AssistReleaseThreshold = Constants::DefaultAssistReleaseThreshold; // raw pedal that disarms it
        double AssistPressRatePerS = Constants::DefaultAssistPressRatePerS;       // raw pedal rise that counts as emergency
        double AssistTargetPedal = 1.0;
    };

    struct FPedalState
    {
        double RawPedal = 0.0;
        double EffectivePedal = 0.0;
        double PreviousRaw = 0.0;
        double AssistScale = 1.0;
        bool bAssistActive = false;
        bool bDigital = false;
        bool bInitialized = false;
    };

    struct FAbsConfig
    {
        bool bEnabled = true;
        double TargetSlip = Constants::DefaultAbsTargetSlip;
        double LowSlip = Constants::DefaultAbsLowSlip;
        double HighSlip = Constants::DefaultAbsHighSlip;
        double ApplyRatePerS = Constants::DefaultAbsApplyRatePerS;         // scale toward 1 when below target
        double ReleaseRatePerS = Constants::DefaultAbsReleaseRatePerS;     // fast dump when above target
        double FeedForwardGain = 1.0;
        double FeedbackGain = Constants::DefaultAbsFeedbackGain;
        double MinScale = Constants::DefaultAbsMinScale;
        double MinSpeedMps = Constants::AbsMinActiveSpeedMps;
        double HighSpeedSlipReduction = Constants::DefaultAbsHighSpeedReduction; // target reduction at >= 90 m/s
        double HighSpeedRefMps = Constants::DefaultAbsHighSpeedRefMps;
        double LateralSlipPenalty = Constants::DefaultAbsLateralPenalty;
        double SplitMuGain = Constants::DefaultAbsSplitMuGain;
        double DutySmoothingPerS = Constants::DefaultAbsDutySmoothingPerS;
        bool bCycling = true;
        // Step 3: multi-level map and ESC/ABS shared-hydraulics coordination.
        EAbsMode Mode = EAbsMode::Default;
        bool bAllowEscWithoutPedal = true;
        bool bUseWheelSlipSensor = true;
        // Step 4 / P2: wheel-speed tone-ring sensor & hydraulic valve/pump model.
        int32 SensorTeeth = Constants::DefaultAbsSensorTeeth;
        double SensorPeriodS = Constants::AbsSensorPeriodDefaultS;
        double SensorNoiseSigma = 0.0;
        double ValveMinDwellS = Constants::DefaultAbsValveMinDwellS;      // 1920 Hz chatter guard
        double PumpRecoveryPerS = Constants::DefaultAbsPumpRecoveryPerS;
        bool bEnableSensorModel = true;
        // P2 per-vehicle calibrated base parameters (<= 0 auto-snapshots from
        // TargetSlip/LowSlip/HighSlip on first ApplyAbsMode call).
        double BaseTargetSlip = 0.0;
        double BaseLowSlip = 0.0;
        double BaseHighSlip = 0.0;
        double BaseApplyRatePerS = 0.0;
        double BaseReleaseRatePerS = 0.0;
        double BaseFeedbackGain = 0.0;
        double BaseLateralSlipPenalty = 0.0;
    };

    struct FAbsWheelState
    {
        double Scale = 1.0;
        double TargetSlip = Constants::DefaultAbsTargetSlip;
        double EstimatedSlip = 0.0;
        double Direction = 0.0;
        int32 Cycles = 0;
        double Duty = 0.0;
        double LastTorqueNm = 0.0;
        double PressureBar = 0.0;
        double FeedForward = 1.0;
        double FilteredSlip = 0.0;
        double LastFlipScale = 1.0;
        bool bSlipInitialized = false;
        bool bActive = false;
        bool bLocked = false;
        bool bFault = false;
        bool bInitialized = false;
        // Step 4 / P2: sensor quantization/latency, wheel decel & hydraulic valve state.
        double SensorTimerS = 0.0;
        double SensorQuantizedSpeedMps = 0.0;
        double PrevSensorSpeedMps = 0.0;
        double FilteredWheelDecelMps2 = 0.0;
        double PrevFilteredSlip = 0.0;
        double ValveDwellS = 0.0;
        double AccumulatorPressure = 1.0;
        int32 ValveState = 0; // 0=Apply, 1=Hold, 2=Dump
        uint32 SensorTick = 0;
    };

    struct FEbdConfig
    {
        bool bEnabled = true;
        double BaseFrontShare = Constants::DefaultEbdBaseFrontShare;
        double MinFrontShare = Constants::DefaultEbdMinFrontShare;
        double MaxFrontShare = Constants::DefaultEbdMaxFrontShare;
        double LoadTransferGain = Constants::DefaultEbdLoadTransferGain;
        double CapacityGain = Constants::DefaultEbdCapacityGain;
        double ReferenceShare = Constants::DefaultEbdReferenceShare;
        double SlewRatePerS = Constants::DefaultEbdSlewRatePerS;
        double RearSlipProtection = Constants::DefaultEbdRearSlipProtection;
        // Step 3: per-wheel left/right EBD trim inside each axle. Symmetric
        // straight-line inputs produce exactly zero trim (bit-identical
        // baseline); split-mu/kerb/load-imbalance inputs shift brake torque
        // toward the higher-capacity wheel while preserving the axle total.
        bool bPerWheel = true;
        double LeftRightGain = Constants::DefaultEbdLeftRightGain;
        double MaxLeftRightTrim = Constants::DefaultEbdMaxLeftRightTrim;
        double LeftRightSlewPerS = Constants::DefaultEbdLeftRightSlewPerS;
    };

    struct FEbdState
    {
        double FrontShare = Constants::DefaultEbdBaseFrontShare;
        double FrontLeftTrim = 0.0;
        double RearLeftTrim = 0.0;
        bool bInitialized = false;
    };

    struct FRegenBlendConfig
    {
        bool bEnabled = true;
        double HandoffStartMps = 0.0;
        double HandoffEndMps = Constants::DefaultRegenHandoffEndMps;
        double MaxRegenShare = Constants::DefaultRegenMaxShare;
        double SmoothTauS = Constants::DefaultRegenSmoothTauS;
    };

    struct FRegenBlendState
    {
        double Handoff = 0.0;
        double BlendScale = 1.0;
        bool bInitialized = false;
    };

    struct FControllerConfig
    {
        TourBrakeHardware::FPackageSpec Hardware = TourBrakeHardware::FPackageSpec::GT3RaceSprint();
        TourBrakeThermal::FTuning Thermal = TourBrakeThermal::FTuning::GT3Sprint();
        FPedalConfig Pedal;
        FAbsConfig Abs;
        FEbdConfig Ebd;
        FRegenBlendConfig Regen;
        bool bEnableThermal = true;
        bool bHardwarePackage = true;
        double MaxEscDeltaNm = Constants::DefaultMaxEscDeltaNm;
        bool bWetMode = false;

        static FControllerConfig GT3Race();
        // Per-vehicle FIA GT3 brake controller factory (mechanical dual-master balance bar + Bosch M5 yaw-aware ABS).
        static FControllerConfig ForGt3Vehicle(ETourVehicleId VehicleId);
        static FControllerConfig Road();
        static FControllerConfig Compat();
    };

    struct FControllerInput
    {
        double Pedal = 0.0;
        double Handbrake = 0.0;
        double SpeedMps = 0.0;
        double WheelSpeedMps[4] = {-1.0, -1.0, -1.0, -1.0};
        double SlipRatio[4] = {};            // negative while braking
        double TireCapacityN[4] = {};        // per-wheel longitudinal grip capacity
        double TireLoadN[4] = {};
        double LateralUtilization[4] = {};
        double SurfaceMuScale[4] = {1.0, 1.0, 1.0, 1.0};
        double CoolingScale[4] = {1.0, 1.0, 1.0, 1.0};
        // Physics 1.4 Pillar 1A: Effective wheel/driveline inertia ratio (I_eff / I_ref) so Bosch M5
        // excess wheel-deceleration dump triggers at consistent over-torque across staggered GT3 axles
        // (1.0 default => 0-ULP invariant on SU7 EV and standalone controller unit tests).
        double WheelInertiaScale[4] = {1.0, 1.0, 1.0, 1.0};
        double AvailableRegenTorqueNm[4] = {};
        double EscTorqueDeltaNm[4] = {};
        bool bAbsEnabled[4] = {true, true, true, true};
        bool bThresholdMode = false;         // ABS off / manual threshold braking
        double SteeringRad = 0.0;
        double YawRateRadS = 0.0;
        double SideslipRad = 0.0;
        double WheelRadiusM = Constants::DefaultWheelRadiusM;
        // Physics 2.1 Pillar 1 (P0): Optional per-corner rolling radius (m) so staggered GT3 rear tires
        // (e.g. 0.352 m R vs 0.340 m F) match CapTorque, ABS tone-ring ToothArcM, and rotor FrictionPower.
        // Zero defaults to scalar WheelRadiusM (strict 0-ULP isolation on SU7 EV & standalone tests).
        double CornerWheelRadiusM[4] = {0.0, 0.0, 0.0, 0.0};
        double Dt = 0.0;
        // Wave 1B per-wheel water-arch spray factor [0..1] for rotor wet film & +38% convective cooling.
        double WaterSprayFactor[4] = {0.0, 0.0, 0.0, 0.0};
        double AmbientTempC = Constants::AmbientOverrideSentinelC; // C, < -500 uses Tuning.AmbientC
        // Physics 2.1 Pillar 3 (P2): ISA air density (kg/m^3) for convective brake cooling (1.225 = 0-ULP default).
        double AirDensityKgM3 = TourBrakeThermal::Defaults::IsaSeaLevelAirDensityKgM3;
    };

    struct FWheelBrakeOutput
    {
        double FrictionTorqueNm = 0.0;
        double RegenTorqueNm = 0.0;
        double HandbrakeNm = 0.0;
        double EscTorqueNm = 0.0;
        double TotalTorqueNm = 0.0;
        double PressureBar = 0.0;
        double ClampForceN = 0.0;
        double PadMu = 0.0;
        double ThermalScale = 1.0;
        double AbsScale = 1.0;
        double AbsTargetSlip = Constants::DefaultAbsTargetSlip;
        double EstimatedSlip = 0.0;
        double AbsDuty = 0.0;
        int32 AbsCycles = 0;
        bool bAbsActive = false;
        bool bLocked = false;
        double DiscSurfaceC = Constants::DefaultInitialTempC;
        double DiscBulkC = Constants::DefaultInitialTempC;
        double PadC = Constants::DefaultInitialTempC;
        double CaliperC = Constants::DefaultInitialTempC;
        double FluidC = Constants::DefaultInitialTempC;
        double PadFade = 1.0;
        double DiscFade = 1.0;
        double FluidFade = 1.0;
        double CombinedFade = 1.0;
        double CoolingPowerW = 0.0;
        double EbdScale = 1.0;
        double EbdDeltaNm = 0.0;
        bool bEscModulated = false;
        double ThermalArbitrationScale = 1.0;
        double AccumulatorPressure = 1.0;
        int32 ValveState = 0;
        bool bPadFadeWarning = false;
        bool bFluidWarning = false;
        bool bDiscGlow = false;
        double WetFilmBiteScale = 1.0;
    };

    struct FControllerOutput
    {
        double RawPedal = 0.0;
        double EffectivePedal = 0.0;
        bool bBrakeAssistActive = false;
        bool bDigitalInput = false;
        FWheelBrakeOutput Wheel[4];
        double EbdFrontShare = Constants::DefaultEbdBaseFrontShare;
        double RegenBlendScale = 1.0;
        double TotalFrictionTorqueNm = 0.0;
        double TotalRegenTorqueNm = 0.0;
        double TotalBrakeTorqueNm = 0.0;
        bool bAnyAbsActive = false;
        bool bAnyLocked = false;
        bool bWarning = false;
        double ThermalFadeMin = 1.0;
        int32 AbsMode = int32(EAbsMode::Default);
        int32 AbsLevel = int32(EAbsMode::Default);
        int32 AbsEnabled = 0;
        int32 EbdEnabled = 1;
        double EbdBaseShare = Constants::DefaultEbdBaseFrontShare;
        double EbdFrontLeftTrim = 0.0;
        double EbdRearLeftTrim = 0.0;
        // P2 HUD/audio telemetry: normalized ABS intervention depth (0..1).
        double AbsIntensity = 0.0;
    };

    struct FControllerState
    {
        FPedalState Pedal;
        FAbsWheelState Abs[4];
        FEbdState Ebd;
        FRegenBlendState RegenBlend;
        TourBrakeThermal::FState Thermal[4];
        TourBrakeHardware::FDiscWetFilmState WetFilm[4];
        double Time = 0.0;
        bool bInitialized = false;
    };

    void ResetState(FControllerState& State, const FControllerConfig& Config,
        double InitialTempC = Constants::DefaultInitialTempC);
    double MapPedal(double RawPedal, const FPedalConfig& Pedal);
    double TargetSlipForWheel(const FAbsConfig& Abs, double SpeedMps, double LateralUtilization,
        double SplitMuDelta = 0.0);
    // P2 yaw-aware per-wheel ABS target slip for progressive trail-braking
    // (WheelIndex: 0=FL, 1=FR, 2=RL, 3=RR; positive steer/yaw = right turn).
    double TargetSlipForWheelYaw(const FAbsConfig& Abs, int32 WheelIndex, double SpeedMps,
        double LateralUtilization, double SplitMuDelta, double SteeringRad, double YawRateRadS,
        double SideslipRad);
    FControllerOutput Step(FControllerState& State, const FControllerConfig& Config,
        const FControllerInput& In);
}
