#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"
#include "TourBrakeHardware.h"
#include "TourBrakeThermal.h"

// Per-wheel brake controller for the braking overhaul: progressive pedal map
// and brake assist, EBD dynamic balance, slip-target ABS with cycling, ESC
// brake-delta hooks, handbrake, regen blend and per-corner thermal stepping.
//
// Pure deterministic gameplay physics (SI). One Step call advances the pedal
// state, EBD, ABS and thermal nodes for all four wheels. It is safe to call at
// 30-240 Hz (fixed <= 1/240 s thermal substeps, rate-limited pressure changes,
// exponential/linear pedal ramps) and never allocates.
namespace TourBrakeController
{
    struct FAbsConfig;

    // Named SI / dimensionless constants with engineering provenance for P2 ABS.
    namespace Constants
    {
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

        // [Real] FIA GT3 Huracan GT3 EVO2 Brembo cast-iron brake hardware, 61% front bias & Bosch M5 ABS:
        // 380 mm F / 355 mm R grey cast-iron rotors (carbon-ceramic banned by FIA GT3 regs),
        // Pagid RSL29 / Brembo sintered race pads, 6-piston F / 4-piston R calipers, 112 bar dual-master.
        namespace HuracanGt3
        {
            inline constexpr double CastIronDensityKgM3 = 7200.0;        // kg/m^3, grey cast iron rotor density [Real]
            inline constexpr double CastIronCpJPerKgK = 480.0;           // J/(kg*K), grey cast iron specific heat [Real]
            inline constexpr double FrontDiscRadiusM = 0.190;            // m, 380 mm front rotor outer radius [Real]
            inline constexpr double RearDiscRadiusM = 0.1775;            // m, 355 mm rear rotor outer radius [Real]
            inline constexpr double FrontPadMeanRadiusM = 0.1425;        // m, 0.75 * 190 mm front swept radius [Real]
            inline constexpr double RearPadMeanRadiusM = 0.133;          // m, 0.75 * 177.5 mm rear swept radius [Real]
            inline constexpr double FrontPadMuOptimal = 0.50;            // dimensionless, Pagid RSL29 on cast iron [Real]
            inline constexpr double RearPadMuOptimal = 0.48;             // dimensionless, rear endurance/sprint pad [Real]
            inline constexpr double PadColdFraction = 0.90;              // dimensionless, sprint race pad cold bite [Real]
            inline constexpr double PadOptimalLowC = 150.0;              // C, race pad operating window lower bound [Real]
            inline constexpr double FrontPistonDiameterM = 0.0235;       // m, 6-piston Brembo GT3 front (2602 mm^2) [Real]
            inline constexpr double RearPistonDiameterM = 0.0225;        // m, 4-piston Brembo GT3 rear (1590 mm^2) [Real]
            inline constexpr double WheelRadiusM = 0.340;                // m, Huracan GT3 normalized rolling radius [Real]
            inline constexpr double MasterMaxPressureBar = 112.0;        // bar, dual-master peak line pressure [Real]
            inline constexpr double BrakeAttackTauS = 0.030;             // s, braided steel race-line pressure build tau [Real/Estimated]
            inline constexpr double BrakeReleaseTauS = 0.030;            // s, braided steel race-line pressure release tau [Real/Estimated]
            inline constexpr double KeyboardBrakeAttackPerS = 22.0;      // s^-1, crisp 45 ms keyboard brake stamp without EBA [Tuned]
            inline constexpr double KeyboardBrakeReleasePerS = 20.0;     // s^-1, 50 ms crisp trail-brake release [Tuned]
            inline constexpr double AnalogBrakeAttackPerS = 32.0;        // s^-1, 31 ms direct pedal response [Tuned]
            inline constexpr double AbsApplyRatePerS = 12.5;             // s^-1, Bosch M5 GT3 ABS hydraulic re-apply rate [Real/Estimated]
            inline constexpr double AbsReleaseRatePerS = 32.0;           // s^-1, Bosch M5 GT3 ABS bounded solenoid dump rate [Real/Estimated]
            inline constexpr double AbsTargetSlip = 0.071;               // dimensionless, Bosch M5 GT3 regulated slip target [Real/Estimated]
            inline constexpr double AbsLowSlip = 0.059;                  // dimensionless, Bosch M5 GT3 release hysteresis floor [Real/Estimated]
            inline constexpr double AbsHighSlip = 0.108;                 // dimensionless, Bosch M5 GT3 high-slip dump onset [Real/Estimated]
            inline constexpr double AbsFeedForwardGain = 0.90;           // dimensionless, motorsport ABS solenoid headroom [Real/Estimated]
            inline constexpr double AbsLateralSlipPenalty = 0.25;        // dimensionless, lateral utilization slip tightening [Real/Estimated]
            inline constexpr double EbdBaseFrontShare = 0.61;            // dimensionless, 61% static front brake bias [Real]
            inline constexpr double EbdMinFrontShare = 0.42;             // dimensionless, minimum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdMaxFrontShare = 0.78;             // dimensionless, maximum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdReferenceShare = 0.42;            // dimensionless, 42/58 static weight reference [Real]
        }

        // [Real] FIA GT3 Porsche 911 GT3 R (992) AP Racing cast-iron brake hardware,
        // rear-engine 57.5% front bias & trail-braking Bosch M5 ABS:
        // 390 mm F (6-piston) / 370 mm R (4-piston) rotors harnessing 61% rear static load.
        namespace Porsche992
        {
            inline constexpr double CastIronDensityKgM3 = 7200.0;        // kg/m^3, grey cast iron rotor density [Real]
            inline constexpr double CastIronCpJPerKgK = 460.0;           // J/(kg*K), AP Racing high-carbon cast iron cp [Real]
            inline constexpr double FrontDiscRadiusM = 0.195;            // m, 390 mm AP Racing front rotor outer radius [Real]
            inline constexpr double RearDiscRadiusM = 0.185;             // m, 370 mm AP Racing rear rotor outer radius [Real]
            inline constexpr double FrontPadMeanRadiusM = 0.155;         // m, front 6-piston caliper pad mean swept radius [Real]
            inline constexpr double RearPadMeanRadiusM = 0.145;          // m, rear 4-piston caliper pad mean swept radius [Real]
            inline constexpr double FrontPadMuOptimal = 0.50;            // dimensionless, sintered race pad on cast iron [Real]
            inline constexpr double RearPadMuOptimal = 0.48;             // dimensionless, rear race pad on cast iron [Real]
            inline constexpr double PadColdFraction = 0.90;              // dimensionless, sprint race pad cold bite [Real]
            inline constexpr double PadOptimalLowC = 150.0;              // C, race pad operating window lower bound [Real]
            inline constexpr double FrontPistonDiameterM = 0.0240;       // m, 6-piston AP Racing front caliper equiv. diameter [Real]
            inline constexpr double RearPistonDiameterM = 0.0235;        // m, 4-piston AP Racing rear caliper equiv. diameter [Real]
            inline constexpr double WheelRadiusM = 0.340;                // m, 992 GT3 R normalized rolling radius [Real]
            inline constexpr double MasterMaxPressureBar = 112.0;        // bar, dual-master peak line pressure [Real]
            inline constexpr double BrakeAttackTauS = 0.028;             // s, crisp Porsche motorsport hydraulic build tau [Real/Estimated]
            inline constexpr double BrakeReleaseTauS = 0.028;            // s, crisp Porsche motorsport hydraulic release tau [Real/Estimated]
            inline constexpr double KeyboardBrakeAttackPerS = 22.0;      // s^-1, crisp keyboard brake stamp without EBA [Tuned]
            inline constexpr double KeyboardBrakeReleasePerS = 20.0;     // s^-1, crisp trail-brake release [Tuned]
            inline constexpr double AnalogBrakeAttackPerS = 32.0;        // s^-1, direct pedal response [Tuned]
            inline constexpr double AbsApplyRatePerS = 13.5;             // s^-1, Bosch M5 992 ABS fast re-apply rate [Real/Estimated]
            inline constexpr double AbsReleaseRatePerS = 34.0;           // s^-1, Bosch M5 992 ABS crisp solenoid dump rate [Real/Estimated]
            inline constexpr double AbsTargetSlip = 0.068;               // dimensionless, 992 Bosch M5 regulated slip target [Real/Estimated]
            inline constexpr double AbsLowSlip = 0.056;                  // dimensionless, 992 Bosch M5 release hysteresis floor [Real/Estimated]
            inline constexpr double AbsHighSlip = 0.104;                 // dimensionless, 992 Bosch M5 high-slip dump onset [Real/Estimated]
            inline constexpr double AbsFeedForwardGain = 0.90;           // dimensionless, motorsport ABS solenoid headroom [Real/Estimated]
            inline constexpr double AbsLateralSlipPenalty = 0.22;        // dimensionless, preserves deep trail-braking authority [Real/Estimated]
            inline constexpr double EbdBaseFrontShare = 0.575;           // dimensionless, 57.5% front / 42.5% rear bias [Real]
            inline constexpr double EbdMinFrontShare = 0.40;             // dimensionless, minimum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdMaxFrontShare = 0.74;             // dimensionless, maximum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdReferenceShare = 0.39;            // dimensionless, 39/61 rear-engine static weight reference [Real]
        }

        // [Real] FIA GT3 Mercedes-AMG GT3 Evo Brembo cast-iron brake hardware,
        // front-mid 64.5% front bias & Bosch M5 ABS: 390 mm F (6-piston) / 355 mm R (4-piston).
        namespace MercedesAmg
        {
            inline constexpr double CastIronDensityKgM3 = 7200.0;        // kg/m^3, grey cast iron rotor density [Real]
            inline constexpr double CastIronCpJPerKgK = 475.0;           // J/(kg*K), Brembo high-carbon cast iron cp [Real]
            inline constexpr double FrontDiscRadiusM = 0.195;            // m, 390 mm front rotor outer radius [Real]
            inline constexpr double RearDiscRadiusM = 0.1775;            // m, 355 mm rear rotor outer radius [Real]
            inline constexpr double FrontPadMeanRadiusM = 0.150;         // m, front 6-piston caliper pad mean swept radius [Real]
            inline constexpr double RearPadMeanRadiusM = 0.133;          // m, rear 4-piston caliper pad mean swept radius [Real]
            inline constexpr double FrontPadMuOptimal = 0.50;            // dimensionless, sintered race pad on cast iron [Real]
            inline constexpr double RearPadMuOptimal = 0.48;             // dimensionless, rear endurance/sprint pad [Real]
            inline constexpr double PadColdFraction = 0.90;              // dimensionless, race pad cold bite [Real]
            inline constexpr double PadOptimalLowC = 150.0;              // C, race pad operating window lower bound [Real]
            inline constexpr double FrontPistonDiameterM = 0.0242;       // m, 6-piston Brembo GT3 front caliper for 51% front load [Real]
            inline constexpr double RearPistonDiameterM = 0.0222;        // m, 4-piston Brembo GT3 rear caliper [Real]
            inline constexpr double WheelRadiusM = 0.340;                // m, normalized rolling radius [Real]
            inline constexpr double MasterMaxPressureBar = 114.0;        // bar, dual-master peak line pressure [Real]
            inline constexpr double BrakeAttackTauS = 0.029;             // s, braided steel race-line build tau [Real/Estimated]
            inline constexpr double BrakeReleaseTauS = 0.029;            // s, braided steel race-line release tau [Real/Estimated]
            inline constexpr double KeyboardBrakeAttackPerS = 22.0;      // s^-1, crisp keyboard brake stamp [Tuned]
            inline constexpr double KeyboardBrakeReleasePerS = 20.0;     // s^-1, crisp trail-brake release [Tuned]
            inline constexpr double AnalogBrakeAttackPerS = 32.0;        // s^-1, direct pedal response [Tuned]
            inline constexpr double AbsApplyRatePerS = 12.8;             // s^-1, Bosch M5 AMG ABS re-apply rate [Real/Estimated]
            inline constexpr double AbsReleaseRatePerS = 32.5;           // s^-1, Bosch M5 AMG ABS solenoid dump rate [Real/Estimated]
            inline constexpr double AbsTargetSlip = 0.072;               // dimensionless, Bosch M5 AMG regulated slip target [Real/Estimated]
            inline constexpr double AbsLowSlip = 0.060;                  // dimensionless, Bosch M5 AMG release floor [Real/Estimated]
            inline constexpr double AbsHighSlip = 0.110;                 // dimensionless, Bosch M5 AMG high-slip dump onset [Real/Estimated]
            inline constexpr double AbsFeedForwardGain = 0.90;           // dimensionless, motorsport ABS solenoid headroom [Real/Estimated]
            inline constexpr double AbsLateralSlipPenalty = 0.24;        // dimensionless, lateral utilization slip tightening [Real/Estimated]
            inline constexpr double EbdBaseFrontShare = 0.645;           // dimensionless, 64.5% static front brake bias [Real]
            inline constexpr double EbdMinFrontShare = 0.48;             // dimensionless, minimum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdMaxFrontShare = 0.80;             // dimensionless, maximum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdReferenceShare = 0.51;            // dimensionless, 51/49 front-mid static weight reference [Real]
        }

        // [Real] FIA GT3 BMW M4 GT3 Alcon cast-iron brake hardware,
        // front-engine 50/50 63.5% front bias & Bosch M5 ABS: 390 mm F (6-piston) / 355 mm R (4-piston).
        namespace BmwM4
        {
            inline constexpr double CastIronDensityKgM3 = 7200.0;        // kg/m^3, grey cast iron rotor density [Real]
            inline constexpr double CastIronCpJPerKgK = 475.0;           // J/(kg*K), Alcon high-carbon cast iron cp [Real]
            inline constexpr double FrontDiscRadiusM = 0.195;            // m, 390 mm Alcon front rotor outer radius [Real]
            inline constexpr double RearDiscRadiusM = 0.1775;            // m, 355 mm Alcon rear rotor outer radius [Real]
            inline constexpr double FrontPadMeanRadiusM = 0.150;         // m, front 6-piston caliper pad mean swept radius [Real]
            inline constexpr double RearPadMeanRadiusM = 0.134;          // m, rear 4-piston caliper pad mean swept radius [Real]
            inline constexpr double FrontPadMuOptimal = 0.50;            // dimensionless, sintered race pad on cast iron [Real]
            inline constexpr double RearPadMuOptimal = 0.48;             // dimensionless, rear race pad [Real]
            inline constexpr double PadColdFraction = 0.90;              // dimensionless, race pad cold bite [Real]
            inline constexpr double PadOptimalLowC = 150.0;              // C, race pad operating window lower bound [Real]
            inline constexpr double FrontPistonDiameterM = 0.0240;       // m, 6-piston Alcon front caliper [Real]
            inline constexpr double RearPistonDiameterM = 0.0224;        // m, 4-piston Alcon rear caliper [Real]
            inline constexpr double WheelRadiusM = 0.340;                // m, normalized rolling radius [Real]
            inline constexpr double MasterMaxPressureBar = 113.0;        // bar, dual-master peak line pressure [Real]
            inline constexpr double BrakeAttackTauS = 0.029;             // s, hydraulic build tau [Real/Estimated]
            inline constexpr double BrakeReleaseTauS = 0.029;            // s, hydraulic release tau [Real/Estimated]
            inline constexpr double KeyboardBrakeAttackPerS = 22.0;      // s^-1, crisp keyboard brake stamp [Tuned]
            inline constexpr double KeyboardBrakeReleasePerS = 20.0;     // s^-1, crisp trail-brake release [Tuned]
            inline constexpr double AnalogBrakeAttackPerS = 32.0;        // s^-1, direct pedal response [Tuned]
            inline constexpr double AbsApplyRatePerS = 13.0;             // s^-1, Bosch M5 M4 ABS re-apply rate [Real/Estimated]
            inline constexpr double AbsReleaseRatePerS = 33.0;           // s^-1, Bosch M5 M4 ABS solenoid dump rate [Real/Estimated]
            inline constexpr double AbsTargetSlip = 0.071;               // dimensionless, Bosch M5 M4 regulated slip target [Real/Estimated]
            inline constexpr double AbsLowSlip = 0.059;                  // dimensionless, Bosch M5 M4 release floor [Real/Estimated]
            inline constexpr double AbsHighSlip = 0.108;                 // dimensionless, Bosch M5 M4 high-slip dump onset [Real/Estimated]
            inline constexpr double AbsFeedForwardGain = 0.90;           // dimensionless, motorsport ABS solenoid headroom [Real/Estimated]
            inline constexpr double AbsLateralSlipPenalty = 0.23;        // dimensionless, lateral utilization slip tightening [Real/Estimated]
            inline constexpr double EbdBaseFrontShare = 0.635;           // dimensionless, 63.5% static front brake bias [Real]
            inline constexpr double EbdMinFrontShare = 0.46;             // dimensionless, minimum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdMaxFrontShare = 0.79;             // dimensionless, maximum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdReferenceShare = 0.50;            // dimensionless, 50/50 front-engine static weight reference [Real]
        }

        // [Real] FIA GT3 McLaren 720S GT3 AP Racing cast-iron brake hardware,
        // mid-engine 42/58 60.5% front bias & Bosch M5 ABS: 390 mm F (6-piston) / 350 mm R (4-piston).
        namespace McLaren720S
        {
            inline constexpr double CastIronDensityKgM3 = 7200.0;        // kg/m^3, grey cast iron rotor density [Real]
            inline constexpr double CastIronCpJPerKgK = 470.0;           // J/(kg*K), AP Racing high-carbon cast iron cp [Real]
            inline constexpr double FrontDiscRadiusM = 0.195;            // m, 390 mm AP Racing front rotor outer radius [Real]
            inline constexpr double RearDiscRadiusM = 0.175;             // m, 350 mm AP Racing rear rotor outer radius [Real]
            inline constexpr double FrontPadMeanRadiusM = 0.148;         // m, front 6-piston caliper pad mean swept radius [Real]
            inline constexpr double RearPadMeanRadiusM = 0.132;          // m, rear 4-piston caliper pad mean swept radius [Real]
            inline constexpr double FrontPadMuOptimal = 0.50;            // dimensionless, sintered race pad on cast iron [Real]
            inline constexpr double RearPadMuOptimal = 0.48;             // dimensionless, rear race pad [Real]
            inline constexpr double PadColdFraction = 0.90;              // dimensionless, race pad cold bite [Real]
            inline constexpr double PadOptimalLowC = 150.0;              // C, race pad operating window lower bound [Real]
            inline constexpr double FrontPistonDiameterM = 0.0236;       // m, 6-piston AP Racing front caliper [Real]
            inline constexpr double RearPistonDiameterM = 0.0226;        // m, 4-piston AP Racing rear caliper [Real]
            inline constexpr double WheelRadiusM = 0.340;                // m, normalized rolling radius [Real]
            inline constexpr double MasterMaxPressureBar = 112.0;        // bar, dual-master peak line pressure [Real]
            inline constexpr double BrakeAttackTauS = 0.028;             // s, crisp hydraulic build tau [Real/Estimated]
            inline constexpr double BrakeReleaseTauS = 0.028;            // s, crisp hydraulic release tau [Real/Estimated]
            inline constexpr double KeyboardBrakeAttackPerS = 22.0;      // s^-1, crisp keyboard brake stamp [Tuned]
            inline constexpr double KeyboardBrakeReleasePerS = 20.0;     // s^-1, crisp trail-brake release [Tuned]
            inline constexpr double AnalogBrakeAttackPerS = 32.0;        // s^-1, direct pedal response [Tuned]
            inline constexpr double AbsApplyRatePerS = 13.2;             // s^-1, Bosch M5 720S ABS re-apply rate [Real/Estimated]
            inline constexpr double AbsReleaseRatePerS = 33.5;           // s^-1, Bosch M5 720S ABS solenoid dump rate [Real/Estimated]
            inline constexpr double AbsTargetSlip = 0.070;               // dimensionless, Bosch M5 720S regulated slip target [Real/Estimated]
            inline constexpr double AbsLowSlip = 0.058;                  // dimensionless, Bosch M5 720S release floor [Real/Estimated]
            inline constexpr double AbsHighSlip = 0.106;                 // dimensionless, Bosch M5 720S high-slip dump onset [Real/Estimated]
            inline constexpr double AbsFeedForwardGain = 0.90;           // dimensionless, motorsport ABS solenoid headroom [Real/Estimated]
            inline constexpr double AbsLateralSlipPenalty = 0.24;        // dimensionless, lateral utilization slip tightening [Real/Estimated]
            inline constexpr double EbdBaseFrontShare = 0.605;           // dimensionless, 60.5% static front brake bias [Real]
            inline constexpr double EbdMinFrontShare = 0.42;             // dimensionless, minimum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdMaxFrontShare = 0.77;             // dimensionless, maximum EBD front share clamp [Real/Tuned]
            inline constexpr double EbdReferenceShare = 0.42;            // dimensionless, 42/58 mid-engine static weight reference [Real]
        }
    }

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
        double AnalogDeadzone = .04;
        double AnalogExponent = 1.0;
        double KeyboardAttackPerS = 9.0;     // 0 -> 1 in ~0.11 s
        double KeyboardReleasePerS = 14.0;
        double AnalogAttackPerS = 24.0;
        double AnalogReleasePerS = 18.0;
        bool bProgressiveDigital = true;
        bool bBrakeAssist = true;
        double AssistPressThreshold = .72;   // raw pedal that arms emergency assist
        double AssistReleaseThreshold = .30; // raw pedal that disarms it
        double AssistPressRatePerS = 5.0;    // raw pedal rise that counts as emergency
        double AssistTargetPedal = 1.0;
    };

    struct FPedalState
    {
        double RawPedal = 0.;
        double EffectivePedal = 0.;
        double PreviousRaw = 0.;
        double AssistScale = 1.;
        bool bAssistActive = false;
        bool bDigital = false;
        bool bInitialized = false;
    };

    struct FAbsConfig
    {
        bool bEnabled = true;
        double TargetSlip = .095;
        double LowSlip = .080;
        double HighSlip = .125;
        double ApplyRatePerS = 5.0;          // scale toward 1 when below target
        double ReleaseRatePerS = 35.0;       // fast dump when above target
        double FeedForwardGain = 1.0;
        double FeedbackGain = 14.0;
        double MinScale = .02;
        double MinSpeedMps = Constants::AbsMinActiveSpeedMps;
        double HighSpeedSlipReduction = .015; // target reduction at >= 90 m/s
        double HighSpeedRefMps = 90.;
        double LateralSlipPenalty = .25;
        double SplitMuGain = .15;
        double DutySmoothingPerS = 20.;
        bool bCycling = true;
        // Step 3: multi-level map and ESC/ABS shared-hydraulics coordination.
        EAbsMode Mode = EAbsMode::Default;
        bool bAllowEscWithoutPedal = true;
        bool bUseWheelSlipSensor = true;
        // Step 4 / P2: wheel-speed tone-ring sensor & hydraulic valve/pump model.
        int32 SensorTeeth = 48;
        double SensorPeriodS = Constants::AbsSensorPeriodDefaultS;
        double SensorNoiseSigma = 0.;
        double ValveMinDwellS = .003;      // 1920 Hz chatter guard
        double PumpRecoveryPerS = 6.0;
        bool bEnableSensorModel = true;
        // P2 per-vehicle calibrated base parameters (<= 0 auto-snapshots from
        // TargetSlip/LowSlip/HighSlip on first ApplyAbsMode call).
        double BaseTargetSlip = 0.;
        double BaseLowSlip = 0.;
        double BaseHighSlip = 0.;
        double BaseApplyRatePerS = 0.;
        double BaseReleaseRatePerS = 0.;
        double BaseFeedbackGain = 0.;
        double BaseLateralSlipPenalty = 0.;
    };

    struct FAbsWheelState
    {
        double Scale = 1.;
        double TargetSlip = .095;
        double EstimatedSlip = 0.;
        double Direction = 0.;
        int32 Cycles = 0;
        double Duty = 0.;
        double LastTorqueNm = 0.;
        double PressureBar = 0.;
        double FeedForward = 1.;
        double FilteredSlip = 0.;
        double LastFlipScale = 1.;
        bool bSlipInitialized = false;
        bool bActive = false;
        bool bLocked = false;
        bool bFault = false;
        bool bInitialized = false;
        // Step 4 / P2: sensor quantization/latency, wheel decel & hydraulic valve state.
        double SensorTimerS = 0.;
        double SensorQuantizedSpeedMps = 0.;
        double PrevSensorSpeedMps = 0.;
        double FilteredWheelDecelMps2 = 0.;
        double PrevFilteredSlip = 0.;
        double ValveDwellS = 0.;
        double AccumulatorPressure = 1.;
        int32 ValveState = 0; // 0=Apply, 1=Hold, 2=Dump
        uint32 SensorTick = 0;
    };

    struct FEbdConfig
    {
        bool bEnabled = true;
        double BaseFrontShare = .668;
        double MinFrontShare = .55;
        double MaxFrontShare = .76;
        double LoadTransferGain = .55;
        double CapacityGain = .35;
        double ReferenceShare = .60;
        double SlewRatePerS = .85;
        double RearSlipProtection = .90;
        // Step 3: per-wheel left/right EBD trim inside each axle. Symmetric
        // straight-line inputs produce exactly zero trim (bit-identical
        // baseline); split-mu/kerb/load-imbalance inputs shift brake torque
        // toward the higher-capacity wheel while preserving the axle total.
        bool bPerWheel = true;
        double LeftRightGain = .35;
        double MaxLeftRightTrim = .20;
        double LeftRightSlewPerS = 6.0;
    };

    struct FEbdState
    {
        double FrontShare = .668;
        double FrontLeftTrim = 0.;
        double RearLeftTrim = 0.;
        bool bInitialized = false;
    };

    struct FRegenBlendConfig
    {
        bool bEnabled = true;
        double HandoffStartMps = 0.;
        double HandoffEndMps = 5.;
        double MaxRegenShare = .65;
        double SmoothTauS = .04;
    };

    struct FRegenBlendState
    {
        double Handoff = 0.;
        double BlendScale = 1.;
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
        double MaxEscDeltaNm = 2500.;
        bool bWetMode = false;

        static FControllerConfig GT3Race();
        // Per-vehicle GT3 brake controller factory (Wave 1 physics-2 override slot for Porsche992Gt3R).
        static FControllerConfig ForGt3Vehicle(ETourVehicleId VehicleId);
        static FControllerConfig Road();
        static FControllerConfig Compat();
    };

    struct FControllerInput
    {
        double Pedal = 0.;
        double Handbrake = 0.;
        double SpeedMps = 0.;
        double WheelSpeedMps[4] = {-1., -1., -1., -1.};
        double SlipRatio[4] = {};            // negative while braking
        double TireCapacityN[4] = {};        // per-wheel longitudinal grip capacity
        double TireLoadN[4] = {};
        double LateralUtilization[4] = {};
        double SurfaceMuScale[4] = {1., 1., 1., 1.};
        double CoolingScale[4] = {1., 1., 1., 1.};
        double AvailableRegenTorqueNm[4] = {};
        double EscTorqueDeltaNm[4] = {};
        bool bAbsEnabled[4] = {true, true, true, true};
        bool bThresholdMode = false;         // ABS off / manual threshold braking
        double SteeringRad = 0.;
        double YawRateRadS = 0.;
        double SideslipRad = 0.;
        double WheelRadiusM = .350;
        double Dt = 0.;
        // Wave 1B per-wheel water-arch spray factor [0..1] for rotor wet film & +38% convective cooling.
        double WaterSprayFactor[4] = {0., 0., 0., 0.};
        double AmbientTempC = -1000.; // C, < -500 uses Tuning.AmbientC
    };

    struct FWheelBrakeOutput
    {
        double FrictionTorqueNm = 0.;
        double RegenTorqueNm = 0.;
        double HandbrakeNm = 0.;
        double EscTorqueNm = 0.;
        double TotalTorqueNm = 0.;
        double PressureBar = 0.;
        double ClampForceN = 0.;
        double PadMu = 0.;
        double ThermalScale = 1.;
        double AbsScale = 1.;
        double AbsTargetSlip = .095;
        double EstimatedSlip = 0.;
        double AbsDuty = 0.;
        int32 AbsCycles = 0;
        bool bAbsActive = false;
        bool bLocked = false;
        double DiscSurfaceC = 40.;
        double DiscBulkC = 40.;
        double PadC = 40.;
        double CaliperC = 40.;
        double FluidC = 40.;
        double PadFade = 1.;
        double DiscFade = 1.;
        double FluidFade = 1.;
        double CombinedFade = 1.;
        double CoolingPowerW = 0.;
        double EbdScale = 1.;
        double EbdDeltaNm = 0.;
        bool bEscModulated = false;
        double ThermalArbitrationScale = 1.;
        double AccumulatorPressure = 1.;
        int32 ValveState = 0;
        bool bPadFadeWarning = false;
        bool bFluidWarning = false;
        bool bDiscGlow = false;
        double WetFilmBiteScale = 1.;
    };

    struct FControllerOutput
    {
        double RawPedal = 0.;
        double EffectivePedal = 0.;
        bool bBrakeAssistActive = false;
        bool bDigitalInput = false;
        FWheelBrakeOutput Wheel[4];
        double EbdFrontShare = .668;
        double RegenBlendScale = 1.;
        double TotalFrictionTorqueNm = 0.;
        double TotalRegenTorqueNm = 0.;
        double TotalBrakeTorqueNm = 0.;
        bool bAnyAbsActive = false;
        bool bAnyLocked = false;
        bool bWarning = false;
        double ThermalFadeMin = 1.;
        int32 AbsMode = int32(EAbsMode::Default);
        int32 AbsLevel = int32(EAbsMode::Default);
        int32 AbsEnabled = 0;
        int32 EbdEnabled = 1;
        double EbdBaseShare = .668;
        double EbdFrontLeftTrim = 0.;
        double EbdRearLeftTrim = 0.;
        // P2 HUD/audio telemetry: normalized ABS intervention depth (0..1).
        double AbsIntensity = 0.;
    };

    struct FControllerState
    {
        FPedalState Pedal;
        FAbsWheelState Abs[4];
        FEbdState Ebd;
        FRegenBlendState RegenBlend;
        TourBrakeThermal::FState Thermal[4];
        TourBrakeHardware::FDiscWetFilmState WetFilm[4];
        double Time = 0.;
        bool bInitialized = false;
    };

    void ResetState(FControllerState& State, const FControllerConfig& Config, double InitialTempC = 40.);
    double MapPedal(double RawPedal, const FPedalConfig& Pedal);
    double TargetSlipForWheel(const FAbsConfig& Abs, double SpeedMps, double LateralUtilization,
        double SplitMuDelta = 0.);
    // P2 yaw-aware per-wheel ABS target slip for progressive trail-braking
    // (WheelIndex: 0=FL, 1=FR, 2=RL, 3=RR; positive steer/yaw = right turn).
    double TargetSlipForWheelYaw(const FAbsConfig& Abs, int32 WheelIndex, double SpeedMps,
        double LateralUtilization, double SplitMuDelta, double SteeringRad, double YawRateRadS,
        double SideslipRad);
    FControllerOutput Step(FControllerState& State, const FControllerConfig& Config,
        const FControllerInput& In);
}
