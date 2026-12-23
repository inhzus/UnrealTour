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
struct FBrakeSpec
{
    // --- Torque distribution ---
    double MaxTorqueFrontNm = 4500.; // per front wheel at full pedal
    double MaxTorqueRearNm = 2500.;  // per rear wheel at full pedal
    double FrontBias = .62;          // front axle share before rear cap saturates
    // Pad bite: 1 = linear production pedal, <1 gives a stronger initial bite.
    double PedalExponent = .90;
    double PressureAttackTau = 0.;   // s, 0 = instant apply (preserves stop envelope)
    double PressureReleaseTau = .08; // s, production plan release lag

    // --- Disc thermal state / fade ---
    double AmbientC = 35.;
    double InitialDiscC = 40.;
    double DiscHeatCapacityJPerK = 3600.;
    double DiscHeatFraction = .92;
    double CoolBaseWPerK = 32.;
    double CoolSpeedWPerKPerMps = 1.1;
    // Calibrated so a single 200-0 stop stays fade-free while ten repeated
    // 100-0 stops measurably lengthen the last stop.
    double FadeStartC = 360.;
    double FadeEndC = 560.;
    double MinFade = .45;
    double MinDiscC = -20.;
    double MaxDiscC = 1400.;

    // --- ABS ---
    bool bEnableAbs = true;
    double AbsTargetSlip = .105;
    double AbsSlipLow = .075;
    double AbsSlipHigh = .15;
    double AbsFeedForwardFraction = .98;
    double AbsFeedbackGain = 10.;
    double AbsApplyRatePerSec = 2.0;      // fallback controller when no tire capacity
    double AbsReleaseRatePerSec = 120.;   // fallback controller (exponential)
    double AbsMinScale = .02;
    double AbsMinSpeedMps = 2.5;

    // --- Handbrake / ESC ---
    double HandbrakeTorqueRearNm = 5000.; // per rear wheel
    double MaxEscDeltaNm = 2000.;

    // --- Regen blending (compatible with TourUltra's 0..1.4 m/s smoothstep and
    // PeakRegenW / PeakRegenG limits supplied by the caller) ---
    double RegenMinSpeedMps = 1.4;
    double RadiusM = .350;

    // Exact production torque caps and linear pedal, no lag/fade/ABS/ESC.
    static FBrakeSpec ProductionCompat();
};

struct FBrakeState
{
    // Normalized actuator pressure per axle [0,1] after pedal curve, bias and
    // lag. PressureFront multiplies MaxTorqueFrontNm per wheel; PressureRear
    // multiplies MaxTorqueRearNm per wheel.
    double PressureFront = 0., PressureRear = 0.;
    double DiscTempC[4] = {40., 40., 40., 40.};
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
    double RadiusM = .350; // <= 0 uses FBrakeSpec::RadiusM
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
    double DiscTempC[4] = {40., 40., 40., 40.};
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
