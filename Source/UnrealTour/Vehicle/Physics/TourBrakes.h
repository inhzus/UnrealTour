#pragma once
#include "CoreMinimal.h"

// Braking System v2 for the UnrealTour physics overhaul (parallel track B).
//
// Deterministic, pure gameplay physics (SI units). It models:
//   * pedal curve / pad bite, pressure attack and release lag;
//   * front/rear bias and per-wheel torque caps, with an exact production
//     compatibility spec (4,500 / 2,500 Nm per wheel, linear pedal);
//   * per-corner disc temperature, speed-dependent cooling, thermal fade and
//     recovery;
//   * per-wheel slip-based ABS modulation with optional feed-forward from the
//     tire longitudinal capacity and a low-speed release;
//   * rear-only handbrake, ESC brake deltas, and regen blending that fills the
//     shortfall with friction and never exceeds the transmitted brake capacity;
//   * per-wheel brake telemetry outputs.
namespace TourBrakes
{
// Named SI constants for Braking System v2 (0-ULP bit-exact with calibrated production specs).
namespace Constants
{
    inline constexpr double MaxTorqueFrontNm = 4500.;          // N*m, full-pedal front wheel torque [Real/Tuned]
    inline constexpr double MaxTorqueRearNm = 2500.;           // N*m, full-pedal rear wheel torque [Real/Tuned]
    inline constexpr double CompatTotalAxleTorqueNm = 7000.;   // N*m, front + rear compat axle reference [Real]
    inline constexpr double DefaultFrontBias = .62;            // dimensionless, v2 nominal front brake share [Estimated]
    inline constexpr double DefaultPedalExponent = .90;        // dimensionless, pad-bite pedal exponent [Tuned]
    inline constexpr double DefaultPressureReleaseTauS = .08;  // s, hydraulic brake release lag [Tuned]
    inline constexpr double AmbientC = 35.;                    // C, ambient brake cooling temperature [Real]
    inline constexpr double InitialDiscC = 40.;                // C, cold-start disc temperature [Real]
    inline constexpr double DiscHeatCapacityJPerK = 3600.;     // J/K, default v2 rotor thermal capacity [Estimated]
    inline constexpr double DiscHeatFraction = .92;            // dimensionless, friction power fraction entering disc [Real/Estimated]
    inline constexpr double CoolBaseWPerK = 32.;               // W/K, standstill convective cooling conductance [Estimated]
    inline constexpr double CoolSpeedWPerKPerMps = 1.1;        // W/(K*m/s), speed-driven cooling conductance slope [Estimated]
    inline constexpr double FadeStartC = 360.;                 // C, v2 disc fade onset temperature [Estimated]
    inline constexpr double FadeEndC = 560.;                   // C, v2 disc full-fade temperature [Estimated]
    inline constexpr double MinFade = .45;                     // dimensionless, minimum faded torque retention [Estimated]
    inline constexpr double MinDiscC = -20.;                   // C, lower disc temperature safety clamp [Tuned]
    inline constexpr double MaxDiscC = 1400.;                  // C, upper disc temperature safety clamp [Tuned]
    inline constexpr double CompatNoFadeStartC = 1.e9;         // C, compat disabled fade start sentinel [Tuned]
    inline constexpr double CompatNoFadeEndC = 2.e9;           // C, compat disabled fade end sentinel [Tuned]
    inline constexpr double AbsTargetSlip = .105;              // dimensionless, v2 ABS target slip [Estimated]
    inline constexpr double AbsSlipLow = .075;                 // dimensionless, v2 ABS low hysteresis slip [Estimated]
    inline constexpr double AbsSlipHigh = .15;                 // dimensionless, v2 ABS high dump slip [Estimated]
    inline constexpr double AbsFeedForwardFraction = .98;      // dimensionless, v2 ABS capacity feed-forward fraction [Estimated]
    inline constexpr double AbsFeedbackGain = 10.;             // dimensionless, v2 ABS slip error feedback gain [Estimated]
    inline constexpr double AbsApplyRatePerSec = 2.0;          // s^-1, fallback ABS pressure rebuild rate [Estimated]
    inline constexpr double AbsReleaseRatePerSec = 120.;       // s^-1, fallback ABS exponential dump rate [Estimated]
    inline constexpr double AbsMinScale = .02;                 // dimensionless, minimum ABS pressure scale [Tuned]
    inline constexpr double AbsMinSpeedMps = 2.5;              // m/s, low-speed ABS cutout speed [Real/Tuned]
    inline constexpr double HandbrakeTorqueRearNm = 5000.;     // N*m, rear handbrake lock torque per wheel [Estimated]
    inline constexpr double MaxEscDeltaNm = 2000.;             // N*m, per-wheel ESC brake delta clamp [Estimated]
    inline constexpr double RegenMinSpeedMps = 1.4;            // m/s, low-speed regen fade speed [Real]
    inline constexpr double DefaultRadiusM = .350;             // m, effective wheel rolling radius [Real]

    // Runtime clamps & numerical guards
    inline constexpr double MinPedalExp = .2;                  // dimensionless, pedal exponent lower clamp [Tuned]
    inline constexpr double MaxPedalExp = 3.;                  // dimensionless, pedal exponent upper clamp [Tuned]
    inline constexpr double MinFadeSpanC = 1.e-6;              // C, fade temperature span guard [Tuned]
    inline constexpr double MinRegenEndMps = .01;              // m/s, regen smoothstep span floor [Tuned]
    inline constexpr double MinRadiusM = .05;                  // m, wheel radius lower clamp [Tuned]
    inline constexpr double MaxRadiusM = 2.;                   // m, wheel radius upper clamp [Tuned]
    inline constexpr double MinFrontBias = .01;                // dimensionless, front bias lower clamp [Tuned]
    inline constexpr double MaxFrontBias = .99;                // dimensionless, front bias upper clamp [Tuned]
    inline constexpr double SmallDenomEps = 1.e-6;             // dimensionless, general division guard [Tuned]
    inline constexpr double ActiveGateEps = 1.e-4;             // dimensionless, pedal/torque/direction threshold [Tuned]
    inline constexpr double AbsFeedbackMin = .2;               // dimensionless, ABS proportional feedback floor [Tuned]
    inline constexpr double AbsFeedbackMax = 1.5;              // dimensionless, ABS proportional feedback ceiling [Tuned]
    inline constexpr double AbsActiveScaleCeil = .999;         // dimensionless, scale threshold flagging ABS active [Tuned]
    inline constexpr double MinDiscHeatCapJPerK = 100.;        // J/K, minimum rotor heat capacity guard [Tuned]
}

struct FBrakeSpec
{
    // --- Torque distribution ---
    double MaxTorqueFrontNm = Constants::MaxTorqueFrontNm; // per front wheel at full pedal
    double MaxTorqueRearNm = Constants::MaxTorqueRearNm;   // per rear wheel at full pedal
    double FrontBias = Constants::DefaultFrontBias;        // front axle share before rear cap saturates
    // Pad bite: 1 = linear production pedal, <1 gives a stronger initial bite.
    double PedalExponent = Constants::DefaultPedalExponent;
    double PressureAttackTau = 0.;                         // s, 0 = instant apply (preserves stop envelope)
    double PressureReleaseTau = Constants::DefaultPressureReleaseTauS; // s, production plan release lag

    // --- Disc thermal state / fade ---
    double AmbientC = Constants::AmbientC;
    double InitialDiscC = Constants::InitialDiscC;
    double DiscHeatCapacityJPerK = Constants::DiscHeatCapacityJPerK;
    double DiscHeatFraction = Constants::DiscHeatFraction;
    double CoolBaseWPerK = Constants::CoolBaseWPerK;
    double CoolSpeedWPerKPerMps = Constants::CoolSpeedWPerKPerMps;
    // Calibrated so a single 200-0 stop stays fade-free while ten repeated
    // 100-0 stops measurably lengthen the last stop.
    double FadeStartC = Constants::FadeStartC;
    double FadeEndC = Constants::FadeEndC;
    double MinFade = Constants::MinFade;
    double MinDiscC = Constants::MinDiscC;
    double MaxDiscC = Constants::MaxDiscC;

    // --- ABS ---
    bool bEnableAbs = true;
    double AbsTargetSlip = Constants::AbsTargetSlip;
    double AbsSlipLow = Constants::AbsSlipLow;
    double AbsSlipHigh = Constants::AbsSlipHigh;
    double AbsFeedForwardFraction = Constants::AbsFeedForwardFraction;
    double AbsFeedbackGain = Constants::AbsFeedbackGain;
    double AbsApplyRatePerSec = Constants::AbsApplyRatePerSec;      // fallback controller when no tire capacity
    double AbsReleaseRatePerSec = Constants::AbsReleaseRatePerSec;  // fallback controller (exponential)
    double AbsMinScale = Constants::AbsMinScale;
    double AbsMinSpeedMps = Constants::AbsMinSpeedMps;

    // --- Handbrake / ESC ---
    double HandbrakeTorqueRearNm = Constants::HandbrakeTorqueRearNm; // per rear wheel
    double MaxEscDeltaNm = Constants::MaxEscDeltaNm;

    // --- Regen blending (compatible with TourUltra's 0..1.4 m/s smoothstep and
    // PeakRegenW / PeakRegenG limits supplied by the caller) ---
    double RegenMinSpeedMps = Constants::RegenMinSpeedMps;
    double RadiusM = Constants::DefaultRadiusM;

    // Exact production torque caps and linear pedal, no lag/fade/ABS/ESC.
    static FBrakeSpec ProductionCompat();
};

struct FBrakeState
{
    // Normalized actuator pressure per axle [0,1] after pedal curve, bias and
    // lag. PressureFront multiplies MaxTorqueFrontNm per wheel; PressureRear
    // multiplies MaxTorqueRearNm per wheel.
    double PressureFront = 0., PressureRear = 0.;
    double DiscTempC[4] = {Constants::InitialDiscC, Constants::InitialDiscC, Constants::InitialDiscC, Constants::InitialDiscC};
    double Fade[4] = {1., 1., 1., 1.};
    double AbsScale[4] = {1., 1., 1., 1.};
    bool bAbsActive[4] = {false, false, false, false};
    double AbsDirection[4] = {0., 0., 0., 0.};
    int32 AbsCycles[4] = {0, 0, 0, 0};
    double BrakePowerW[4] = {};
    double RegenEnergyJ = 0.;
    bool bInitialized = false;
};

struct FBrakeInput
{
    double Pedal = 0.;
    double Handbrake = 0.;
    double SpeedMps = 0.;
    // Per-wheel longitudinal slip ratio kappa (negative while braking). If all
    // zeros and ABS capacity is supplied, ABS still applies feed-forward.
    double WheelSlipRatio[4] = {};
    // Per-wheel rolling speed m/s. Negative value means "use SpeedMps".
    double WheelSpeedMps[4] = {-1., -1., -1., -1.};
    bool bAbsEnabled[4] = {true, true, true, true};
    // Tire longitudinal capacity at this corner in newtons (peak grip or the
    // friction-ellipse longitudinal limit). <= 0 falls back to pure slip feedback.
    double TireLongitudinalCapacityN[4] = {};
    // Available regen torque per wheel after motor/SOC/thermal limits. Regen
    // only displaces service friction torque and never exceeds tire capacity.
    double AvailableRegenTorqueNm[4] = {};
    // ESC individual-wheel brake delta request (Nm), bounded by MaxEscDeltaNm.
    double EscTorqueDeltaNm[4] = {};
    double RadiusM = Constants::DefaultRadiusM; // <= 0 uses FBrakeSpec::RadiusM
};

struct FBrakeOutput
{
    // Per-wheel friction torque applied at the wheel:
    //   TorqueNm = FrictionTorqueNm (service + ESC) + HandbrakeNm
    // RegenTorqueNm is reported separately; total braking torque is
    // TorqueNm + RegenTorqueNm.
    double TorqueNm[4] = {};
    double FrictionTorqueNm[4] = {};
    double HandbrakeNm[4] = {};
    double RegenTorqueNm[4] = {};
    double EscTorqueNm[4] = {};
    double AbsScale[4] = {1., 1., 1., 1.};
    double DiscTempC[4] = {Constants::InitialDiscC, Constants::InitialDiscC, Constants::InitialDiscC, Constants::InitialDiscC};
    double Fade[4] = {1., 1., 1., 1.};
    double PressureFront = 0., PressureRear = 0.;
    bool bAbsActive[4] = {false, false, false, false};
    double BrakePowerW[4] = {};
    double RegenPowerW = 0.;
    double TotalTorqueNm = 0.;
    double TotalRegenNm = 0.;
    double RegenEnergyJ = 0.;
};

double PedalTorqueCurve(double Pedal, const FBrakeSpec& Spec);
double FadeFactor(double DiscTempC, const FBrakeSpec& Spec);
double CoolingWPerK(double SpeedMps, const FBrakeSpec& Spec);
double RegenSpeedFactor(double SpeedMps, const FBrakeSpec& Spec);
void ResetState(FBrakeState& State, const FBrakeSpec& Spec);

FBrakeOutput Step(FBrakeState& State, const FBrakeSpec& Spec, const FBrakeInput& In, double Dt);

// Plan-compatible convenience overload. Wheel slip ratio is negative under
// braking. Uses tire-capacity feed-forward only if WireInputs supplied it; for a
// torque-only unit test this is a pure slip-feedback ABS.
FBrakeOutput Step(FBrakeState& State, const FBrakeSpec& Spec, double Pedal, double Handbrake,
    double SpeedMps, const double WheelSlip[4], double Dt);
}
