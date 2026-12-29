#pragma once
#include "CoreMinimal.h"
#include "TourSurfaceTable.h"

// Tire Model v2 for the UnrealTour physics overhaul (parallel track B).
//
// The module is deterministic, pure gameplay physics (SI units, no UObjects,
// no allocator or world access). It provides:
//   * a calibrated compatibility profile that reproduces TourUltra's current
//     dry/grass grip law, slip shape and lateral-priority friction ellipse;
//   * a true slip-vector combined-slip mode (friction ellipse / Pacejka-like
//     normalized slip magnitude) with post-peak fall-off;
//   * load sensitivity, camber thrust / camber grip loss, toe and steer offsets,
//     pneumatic-trail aligning torque and surface friction scaling;
//   * exact-exponential relaxation length for longitudinal and lateral slip;
//   * a two-node tread/carcass thermal state with slip heating, speed-dependent
//     cooling, grip window, wear, cold graining, pressure and heat cycles;
//   * optional wheel-spin dynamics with lock-up handling.
//
// The namespace and primary struct/method names follow Docs/PhysicsOverhaulPlan.md
// so the lead agent can wire this into TourContact / TourUltra with minimal
// changes. Everything is reset-able and free of hidden global state.
namespace TourTire
{
enum class ESurface : uint8
{
    DryAsphalt = 0,
    WetAsphalt = 1,
    Kerb = 2,
    Grass = 3,
    Gravel = 4,
    PavedRunoff = 5,
    PaintedLine = 6
};
inline constexpr int32 SurfaceCount = TourSurfaceTable::PrimarySurfaceCount;

// Delegated to TourSurfaceTable::Constants SSOT (preserves exact existing TourTire symbol contract).
inline constexpr double PavedRunoffMuFraction = TourSurfaceTable::Constants::PavedRunoffMuFraction; // dimensionless
inline constexpr double PavedRunoffRolling = TourSurfaceTable::Constants::PavedRunoffRolling;       // dimensionless
inline constexpr double PavedRunoffRelaxScale = TourSurfaceTable::Constants::PavedRunoffRelaxScale; // dimensionless
inline constexpr double PaintedLineMuFraction = TourSurfaceTable::Constants::PaintedLineMuFraction; // dimensionless
inline constexpr double PaintedLineRolling = TourSurfaceTable::Constants::PaintedLineRolling;       // dimensionless
inline constexpr double PaintedLineRelaxScale = TourSurfaceTable::Constants::PaintedLineRelaxScale; // dimensionless
// [Real] Dry asphalt surface temperature for tire contact-patch conduction (C).
inline constexpr double DefaultDryRoadTempC = 35.0;      // C
// [Real] Wet rain-cooled asphalt surface temperature for evaporative cooling (C).
inline constexpr double DefaultWetRoadTempC = 22.0;      // C
// [Real] Kelvin offset for ideal-gas hot tire pressure calculation (K).
inline constexpr double KelvinOffsetC = 273.15;          // K
// [Estimated] Cavity gas temperature weight on GasRimC when brake-rotor rim coupling is active.
inline constexpr double CavityGasRimWeight = 0.55;       // dimensionless
// [Estimated] Legacy cavity gas temperature weight on CarcassC when rim node is inactive.
inline constexpr double CavityGasCarcassWeight = 0.70;   // dimensionless
// [Real] Maximum physical brake rotor temperature clamp for radiant rim heating (C).
inline constexpr double MaxBrakeRotorTempC = 1100.0;     // C

namespace Constants
{
    // [Tuned] Safety & numerical guard constants for TourTire pure-SI evaluation.
    inline constexpr double CamberRatioMax = 1.50;              // dimensionless, max |gamma|/CamberRefRad
    inline constexpr double CamberGripMinScale = 0.55;          // dimensionless, floor on camber grip factor
    inline constexpr double CamberEvalClampRad = 0.35;          // rad (~20 deg), physical camber clamp
    inline constexpr double MaxStateGripMultiplier = 2.0;       // dimensionless, upper clamp on thermal/wear/pressure scale
    inline constexpr double RollingSignRampMps = 0.60;          // m/s, smooth standstill rolling-resistance ramp
    inline constexpr double FrictionCircleEps = 1.0e-12;        // dimensionless, friction-circle guard epsilon
    inline constexpr double CubicLinearSlopeCoeff = 3.0;        // dimensionless, d/dr(1-(1-r)^3) at r=0
    inline constexpr double PneumaticTrailRhoGain = 4.0;        // dimensionless, trail decay gain 1/(1 + 4*rho^2)
    inline constexpr double SlipPowerTanClampRad = 1.45;        // rad (~83 deg), tan(alpha) safety guard
    inline constexpr double MinHeatCapacityJPerK = 100.0;       // J/K, thermal ODE denominator floor
    inline constexpr double ThermalSubstepMaxDtS = 0.05;        // s, max 2-node thermal Euler substep (20 Hz)
    inline constexpr int32 ThermalMaxSubsteps = 256;            // dimensionless, substep ceiling
    inline constexpr double SentinelUnsetTempC = -500.0;        // C, threshold below which optional temp is unset
    inline constexpr double DefaultUnsetTempC = -1000.0;        // C, default sentinel for optional brake/road temp inputs
    inline constexpr double JoulesPerMegajoule = 1.0e6;         // J/MJ, [Real] SI unit conversion
    inline constexpr double MinHotPressureRatio = 0.50;         // dimensionless, lower ideal-gas pressure clamp
    inline constexpr double MaxHotPressureRatio = 2.00;         // dimensionless, upper ideal-gas pressure clamp
    inline constexpr double MinPressureGripScale = 0.80;        // dimensionless, floor on quadratic pressure grip
    inline constexpr double DefaultInitBelowOptC = 5.0;         // C, default InitState offset below OptimalTempC
    inline constexpr double MinWearGripFloor = 0.05;            // dimensionless, minimum configurable wear floor
    inline constexpr double WheelMinRadiusM = 0.05;             // m, minimum physical wheel radius clamp
    inline constexpr double WheelMaxRadiusM = 2.00;             // m, maximum physical wheel radius clamp
    inline constexpr double WheelDefaultRadiusM = 0.350;        // m, [Real] default wheel radius for InitWheelState
    inline constexpr double WheelDefaultInertiaKgM2 = 1.20;     // kg*m^2, fallback wheel spin inertia
    inline constexpr double WheelMinInertiaKgM2 = 1.0e-3;       // kg*m^2, inertia denominator floor
    inline constexpr double WheelMaxSubstepDtS = 1.0 / 960.0;   // s, 960 Hz wheel spin internal substep
    inline constexpr int32 WheelMaxSubsteps = 128;              // dimensionless, wheel spin substep ceiling
    inline constexpr double WheelSlopeBandMult = 1.05;          // dimensionless, rising-slope damping slip band
    inline constexpr double WheelMinDampingFactor = 0.25;       // dimensionless, backward-Euler damping floor

    // [Tuned] Numerical denominator & tolerance floors (eliminates inline magic literals in TourTire.cpp).
    inline constexpr double MinCamberRefRad = 1.0e-6;           // rad, floor on CamberRefRad
    inline constexpr double MinSlipShapeParam = 1.0e-5;         // dimensionless, floor on PeakSlipRatio/PeakSlipAngle/SlideWidth
    inline constexpr double MinSlipClampParam = 1.0e-3;         // dimensionless, floor on MaxSlipRatio/MaxSlipAngleRad
    inline constexpr double MinSpeedDenomFloorMps = 0.1;        // m/s, floor on slip/relaxation speed floor
    inline constexpr double MinRelaxTauS = 1.0e-6;              // s, minimum relaxation time constant
    inline constexpr double MinValidRadiusM = 1.0e-3;           // m, minimum valid wheel radius in InitWheelState/StepWheel
    inline constexpr double ZeroSlipEps = 1.0e-9;               // dimensionless, zero-slip / lockup tolerance
    inline constexpr double BrakeOmegaSignEpsRadS = 1.0e-6;     // rad/s, reverse wheel-spin brake-direction threshold
    inline constexpr double MinSlopePeakRatio = 1.0e-4;         // dimensionless, floor on PeakSlipRatio in wheel slope band
    inline constexpr double OverheatMultActiveThreshold = 1.001;// dimensionless, threshold identifying active overheat multiplier

    // [Real/Calibrated] Default Road/SU7 FParams & FTireState SI constants (preserves SU7 EV 0 ULP lock).
    inline constexpr double DefaultDryMu = 1.22;                // dimensionless, [Real] RoadPS4S dry peak mu
    inline constexpr double DefaultLoadRefN = 6000.0;           // N, [Real] nominal load sensitivity reference
    inline constexpr double DefaultLoadSlope = 0.08;            // dimensionless, [Real] load sensitivity slope
    inline constexpr double DefaultLoadClampMin = 0.72;         // dimensionless, [Tuned] lower load-sensitivity clamp
    inline constexpr double DefaultLoadClampMax = 1.10;         // dimensionless, [Tuned] upper load-sensitivity clamp
    inline constexpr double DefaultPeakSlipRatio = 0.10;        // dimensionless, [Real] peak longitudinal slip ratio
    inline constexpr double DefaultPeakSlipAngleRad = 0.125;    // rad (~7.16 deg), [Real] peak lateral slip angle
    inline constexpr double DefaultSlideGrip = 0.82;            // dimensionless, [Real] post-peak sliding plateau
    inline constexpr double DefaultSlideWidth = 0.8;            // dimensionless, [Tuned] post-peak smooth fall-off width
    inline constexpr double DefaultRelaxLongM = 0.08;           // m, [Real/Estimated] longitudinal relaxation length
    inline constexpr double DefaultRelaxLatM = 0.40;            // m, [Real/Estimated] lateral relaxation length
    inline constexpr double DefaultLowSpeedFloorMps = 3.0;      // m/s, [Tuned] relaxation denominator speed floor
    inline constexpr double DefaultSlipSpeedFloorMps = 1.5;     // m/s, [Tuned] slip-ratio denominator speed floor
    inline constexpr double DefaultMaxSlipRatio = 2.0;          // dimensionless, [Tuned] max longitudinal slip clamp
    inline constexpr double DefaultMaxSlipAngleRad = 1.4;       // rad, [Tuned] max lateral slip clamp
    inline constexpr double DefaultCamberStiffness = 0.75;      // dimensionless, [Estimated] camber thrust per rad
    inline constexpr double DefaultCamberRefRad = 0.12;         // rad, [Estimated] camber grip-loss reference angle
    inline constexpr double DefaultCamberGripLoss = 0.18;       // dimensionless, [Estimated] max lateral camber grip loss
    inline constexpr double DefaultPneumaticTrailM = 0.045;     // m, [Real] zero-slip pneumatic trail
    inline constexpr double DefaultOptimalTempC = 90.0;         // C, [Real] reference optimal tread temperature
    inline constexpr double DefaultWindowLowC = 75.0;           // C, [Real] lower thermal grip window
    inline constexpr double DefaultWindowHighC = 110.0;         // C, [Real] upper thermal grip window
    inline constexpr double DefaultColdTempC = 20.0;            // C, [Real] cold reference temperature
    inline constexpr double DefaultHotTempC = 150.0;            // C, [Real] severe overheat reference temperature
    inline constexpr double DefaultColdGrip = 0.85;             // dimensionless, [Estimated] cold tire grip floor
    inline constexpr double DefaultHotGrip = 0.82;              // dimensionless, [Estimated] overheated tire grip floor
    inline constexpr double DefaultAmbientC = 25.0;             // C, [Real] ISA reference track ambient temperature
    inline constexpr double DefaultTreadHeatCapJPerK = 12000.0; // J/K, [Estimated] bulk tread thermal capacitance
    inline constexpr double DefaultCarcassHeatCapJPerK = 28000.0;// J/K, [Estimated] carcass thermal capacitance
    inline constexpr double DefaultHeatFraction = 0.30;         // dimensionless, [Estimated] slip power into tread
    inline constexpr double DefaultCarcassHeatFraction = 0.05;  // dimensionless, [Estimated] slip power into carcass
    inline constexpr double DefaultCoolBaseWPerK = 12.0;        // W/K, [Estimated] base convective tread cooling
    inline constexpr double DefaultCoolSpeedWPerKPerMps = 1.4;  // W/(K*m/s), [Estimated] speed convective tread cooling
    inline constexpr double DefaultCarcassCoolWPerK = 4.0;      // W/K, [Estimated] base convective carcass cooling
    inline constexpr double DefaultCarcassCoolSpeedWPerKPerMps = 0.25; // W/(K*m/s), [Estimated] speed carcass cooling
    inline constexpr double DefaultTreadCarcassWPerK = 90.0;    // W/K, [Estimated] tread-to-carcass thermal conductance
    inline constexpr double DefaultWetEvapCoolBaseWPerK = 12.0; // W/K, [Estimated] base wet evaporative cooling
    inline constexpr double DefaultWetEvapCoolSpeedWPerKPerMps = 1.6; // W/(K*m/s), [Estimated] speed wet spray cooling
    inline constexpr double DefaultGasRimHeatCapJPerK = 2800.0; // J/K, [Estimated] wheel rim + cavity air capacitance
    inline constexpr double DefaultRimToCarcassWPerK = 12.0;    // W/K, [Estimated] rim/gas-to-carcass conductance
    inline constexpr double DefaultRimCoolBaseWPerK = 1.5;      // W/K, [Estimated] wheel rim natural convection
    inline constexpr double DefaultRimCoolSpeedWPerKPerMps = 0.09; // W/(K*m/s), [Estimated] speed rim convection
    inline constexpr double DefaultMaxTreadC = 260.0;           // C, [Tuned] thermal node upper safety clamp
    inline constexpr double DefaultMinTreadC = -20.0;           // C, [Tuned] thermal node lower safety clamp
    inline constexpr double DefaultWearRatePerMJ = 0.002;       // 1/MJ, [Estimated] road-sport wear rate
    inline constexpr double DefaultWearGripLoss = 0.25;         // dimensionless, [Estimated] full-wear grip loss
    inline constexpr double DefaultGrainColdRatePerMJ = 0.25;   // 1/MJ, [Estimated] cold graining accumulation rate
    inline constexpr double DefaultGrainColdPowerW = 1500.0;    // W, [Estimated] cold graining slip-power threshold
    inline constexpr double DefaultGrainRecoveryPerS = 0.015;   // 1/s, [Estimated] in-window graining scrub-off rate
    inline constexpr double DefaultGrainGripLoss = 0.12;        // dimensionless, [Estimated] max graining grip loss
    inline constexpr double DefaultHeatCycleWear = 0.0005;      // dimensionless, [Estimated] wear per heat cycle
    inline constexpr double DefaultHeatCycleGripLoss = 0.001;   // dimensionless, [Estimated] grip loss per heat cycle
    inline constexpr double DefaultHotResetC = 50.0;            // C, [Estimated] cool-down temperature to re-arm heat cycle
    inline constexpr double DefaultMinWearGripScale = 0.40;     // dimensionless, [Tuned] lower floor on wear/grain scale
    inline constexpr double DefaultColdPressureKPa = 210.0;     // kPa, [Real] default road-car cold fill pressure
    inline constexpr double DefaultPressureOptimalKPa = 250.0;  // kPa, [Real] default road-car hot optimal pressure
    inline constexpr double DefaultPressureGripSensitivity = 2.0; // dimensionless, [Estimated] quadratic pressure grip loss
    inline constexpr double DefaultInitStateTempC = 85.0;       // C, [Estimated] default warm-state initial temperature

    // [Real/Calibrated] Physics 1.3 Pillar 2A: Dry Pirelli P Zero DHE 3-Phase C1 Endurance Wear Curve
    // & Overheat Wear Acceleration (opt-in via FParams::bUseThreePhaseGt3WearCurve; 0 ULP impact on SU7 EV).
    //   Phase I   [0.00, 0.08]: Fresh-tire sweet spot -> exact 1.000 grip (zero 2-lap sprint drift).
    //   Phase II  [0.08, 0.65]: Linear long-stint plateau -> 1.000 down to 0.920 (predictable 10-15 lap stint).
    //   Phase III [0.65, 1.00]: C1 Hermite soft cliff -> 0.920 smoothly down to (1 - WearGripLoss) = 0.750.
    inline constexpr double Gt3WearPhase1End = 0.08;            // dimensionless, [Real/Tuned] fresh sweet-spot ceiling
    inline constexpr double Gt3WearPhase2End = 0.65;            // dimensionless, [Real/Tuned] steady plateau cliff knee
    inline constexpr double Gt3WearPhase2EndGrip = 0.920;       // dimensionless, [Real/Tuned] grip factor at 65% wear knee
    inline constexpr double Gt3DheOverheatWearStartC = 108.0;   // C, [Real/Estimated] dry DHE overheat wear ramp onset
    inline constexpr double Gt3DheOverheatWearFullC = 130.0;    // C, [Real/Estimated] dry DHE full overheat wear saturation
    inline constexpr double Gt3DheOverheatWearMaxMult = 2.40;   // dimensionless, [Real/Estimated] 2.40x at >=130 C (2.08x at 125 C)
}

// LateralPriority reproduces the production ABS/TCS stability contract: the
// lateral force follows the slip-angle curve and longitudinal demand is capped
// by the remaining ellipse. FrictionEllipse resolves combined slip along the
// normalized slip vector, so lateral grip falls as longitudinal demand rises.
enum class ECombinedMode : uint8
{
    LateralPriority = 0,
    FrictionEllipse = 1
};

struct FParams
{
    // --- Friction and load sensitivity (calibrated to TourUltra::FSpec) ---
    double DryMu = Constants::DefaultDryMu;               // DryAsphalt peak friction coefficient
    double LoadRefN = Constants::DefaultLoadRefN;         // load at which load sensitivity is 1.0
    double LoadSlope = Constants::DefaultLoadSlope;       // fractional mu loss per LoadRef of overload
    double LoadClampMin = Constants::DefaultLoadClampMin; // clamp on the load-sensitivity factor
    double LoadClampMax = Constants::DefaultLoadClampMax;

    // --- Normalized slip shape (matches UltraDrive::SlipShape exactly) ---
    double PeakSlipRatio = Constants::DefaultPeakSlipRatio;    // peak longitudinal slip ratio
    double PeakSlipAngle = Constants::DefaultPeakSlipAngleRad; // rad, 7.16 degrees
    double SlideGrip = Constants::DefaultSlideGrip;            // post-peak sliding plateau fraction
    double SlideWidth = Constants::DefaultSlideWidth;          // width of the smooth fall-off

    // --- Surface table: Dry, Wet, Kerb, Grass, Gravel, PavedRunoff, PaintedLine ---
    // Initialized directly from unified TourSurfaceTable::Table SSOT.
    double SurfaceMu[SurfaceCount] = {
        TourSurfaceTable::Table[0].DryMu, TourSurfaceTable::Table[1].DryMu,
        TourSurfaceTable::Table[2].DryMu, TourSurfaceTable::Table[3].DryMu,
        TourSurfaceTable::Table[4].DryMu, TourSurfaceTable::Table[5].DryMu,
        TourSurfaceTable::Table[6].DryMu
    };
    double SurfaceRolling[SurfaceCount] = {
        TourSurfaceTable::Table[0].RollingCrr, TourSurfaceTable::Table[1].RollingCrr,
        TourSurfaceTable::Table[2].RollingCrr, TourSurfaceTable::Table[3].RollingCrr,
        TourSurfaceTable::Table[4].RollingCrr, TourSurfaceTable::Table[5].RollingCrr,
        TourSurfaceTable::Table[6].RollingCrr
    };
    double SurfaceRelaxScale[SurfaceCount] = {
        TourSurfaceTable::Table[0].RelaxScale, TourSurfaceTable::Table[1].RelaxScale,
        TourSurfaceTable::Table[2].RelaxScale, TourSurfaceTable::Table[3].RelaxScale,
        TourSurfaceTable::Table[4].RelaxScale, TourSurfaceTable::Table[5].RelaxScale,
        TourSurfaceTable::Table[6].RelaxScale
    };

    // --- Low-speed and numerical guards ---
    double RelaxLongM = Constants::DefaultRelaxLongM;             // m, longitudinal relaxation length
    double RelaxLatM = Constants::DefaultRelaxLatM;               // m, lateral relaxation length
    double LowSpeedFloorMps = Constants::DefaultLowSpeedFloorMps; // m/s, floor in sigma / max(|v|, floor)
    double SlipSpeedFloorMps = Constants::DefaultSlipSpeedFloorMps; // m/s, slip-ratio denominator floor
    double MaxSlipRatio = Constants::DefaultMaxSlipRatio;
    double MaxSlipAngleRad = Constants::DefaultMaxSlipAngleRad;

    // --- Camber, toe and aligning torque ---
    double CamberStiffness = Constants::DefaultCamberStiffness; // camber thrust per rad, fraction of grip
    double CamberRefRad = Constants::DefaultCamberRefRad;       // rad, reference camber for grip loss
    double CamberGripLoss = Constants::DefaultCamberGripLoss;   // maximum fractional lateral grip loss
    double PneumaticTrailM = Constants::DefaultPneumaticTrailM; // m, zero-slip pneumatic trail

    // --- Thermal state ---
    double OptimalTempC = Constants::DefaultOptimalTempC;
    double WindowLowC = Constants::DefaultWindowLowC;
    double WindowHighC = Constants::DefaultWindowHighC;
    double ColdTempC = Constants::DefaultColdTempC;
    double HotTempC = Constants::DefaultHotTempC;
    double ColdGrip = Constants::DefaultColdGrip;
    double HotGrip = Constants::DefaultHotGrip;
    double AmbientC = Constants::DefaultAmbientC;
    double TreadHeatCapacityJPerK = Constants::DefaultTreadHeatCapJPerK;
    double CarcassHeatCapacityJPerK = Constants::DefaultCarcassHeatCapJPerK;
    double HeatFraction = Constants::DefaultHeatFraction;               // share of tire slip power into tread
    double CarcassHeatFraction = Constants::DefaultCarcassHeatFraction; // share of slip power into carcass
    double CoolBaseWPerK = Constants::DefaultCoolBaseWPerK;
    double CoolSpeedWPerKPerMps = Constants::DefaultCoolSpeedWPerKPerMps;
    double CarcassCoolWPerK = Constants::DefaultCarcassCoolWPerK;
    double CarcassCoolSpeedWPerKPerMps = Constants::DefaultCarcassCoolSpeedWPerKPerMps;
    double TreadCarcassWPerK = Constants::DefaultTreadCarcassWPerK;
    double RollingHysteresisTreadFraction = 0.;   // dimensionless, cyclic tread flex share of Crr*Fz*|V|
    double RollingHysteresisCarcassFraction = 0.; // dimensionless, cyclic carcass flex share of Crr*Fz*|V|
    double RoadConductionWPerK = 0.;              // W/K, contact-patch thermal conduction to road surface
    double WetEvapCoolBaseWPerK = Constants::DefaultWetEvapCoolBaseWPerK; // W/K, base wet-track evaporative cooling at Wetness == 1
    double WetEvapCoolSpeedWPerKPerMps = Constants::DefaultWetEvapCoolSpeedWPerKPerMps; // W/(K*m/s), speed-dependent spray cooling at Wetness == 1
    double GasRimHeatCapacityJPerK = Constants::DefaultGasRimHeatCapJPerK; // J/K, wheel rim + cavity air thermal capacitance
    double BrakeToRimWPerK = 0.;                  // W/K, brake rotor radiant/convective coupling into rim/gas (0 disables rim node)
    double RimToCarcassWPerK = Constants::DefaultRimToCarcassWPerK;       // W/K, rim/gas thermal coupling into carcass inner liner
    double RimCoolBaseWPerK = Constants::DefaultRimCoolBaseWPerK;         // W/K, wheel rim natural convective cooling to ambient
    double RimCoolSpeedWPerKPerMps = Constants::DefaultRimCoolSpeedWPerKPerMps; // W/(K*m/s), wheel rim speed-dependent convective cooling
    double MaxTreadC = Constants::DefaultMaxTreadC;
    double MinTreadC = Constants::DefaultMinTreadC;

    // --- Wear, graining, heat cycles and pressure ---
    double WearRatePerMJ = Constants::DefaultWearRatePerMJ;           // wear fraction per MJ of slip energy
    double WearGripLoss = Constants::DefaultWearGripLoss;             // fractional grip loss at Wear == 1
    double GrainColdRatePerMJ = Constants::DefaultGrainColdRatePerMJ; // graining fraction per MJ below window
    double GrainColdPowerW = Constants::DefaultGrainColdPowerW;       // minimum slip power for cold graining
    double GrainRecoveryPerS = Constants::DefaultGrainRecoveryPerS;   // graining recovery per second in window
    double GrainGripLoss = Constants::DefaultGrainGripLoss;           // fractional grip loss at Grain == 1
    double HeatCycleWear = Constants::DefaultHeatCycleWear;           // wear added per cold -> hot crossing
    double HeatCycleGripLoss = Constants::DefaultHeatCycleGripLoss;   // fractional grip loss per heat cycle
    double HotResetC = Constants::DefaultHotResetC;                   // must cool below this to re-arm cycle
    double MinWearGripScale = Constants::DefaultMinWearGripScale;
    double ColdPressureKPa = Constants::DefaultColdPressureKPa;
    double PressureOptimalKPa = Constants::DefaultPressureOptimalKPa;
    double PressureGripSensitivity = Constants::DefaultPressureGripSensitivity;
    // Physics 1.3 Pillar 2A: opt-in dry Pirelli DHE 3-phase C1 endurance wear curve & >108 C overheat wear ramp
    // (enabled strictly by TourBrakeGrip::PirelliDheGT3; false preserves SU7 EV & legacy tests bit-exact).
    bool bUseThreePhaseGt3WearCurve = false;
};

struct FTireState
{
    // Relaxation state. RelaxKappa / RelaxAlpha are the filtered slips.
    double RelaxKappa = 0., RelaxAlpha = 0.;
    // Two-node tread/carcass + optional rim/gas thermal state, Celsius.
    double TreadC = Constants::DefaultInitStateTempC;
    double CarcassC = Constants::DefaultInitStateTempC;
    double GasRimC = Constants::DefaultInitStateTempC;
    // Simplified deterministic condition state.
    double Wear = 0., Grain = 0.;
    int32 HeatCycles = 0;
    bool bInitialized = false;
    bool bWasHot = false;
    // Cold-fill pressure and hot running pressure.
    double ColdPressureKPa = Constants::DefaultColdPressureKPa;
    double PressureKPa = Constants::DefaultColdPressureKPa;
    // Telemetry accumulators.
    double AccumulatedSlipEnergyJ = 0.;
    double AgeSeconds = 0.;
    double LastThermalScale = 1.;
    double LastWearScale = 1.;
};

struct FInputs
{
    double LoadN = 0.;
    double ForwardSpeed = 0.; // m/s, used for relaxation, rolling and slip power
    double LateralSpeed = 0.; // optional telemetry only
    double SlipRatio = 0.;    // (omega*R - v) / max(|v|, floor)
    double SlipAngle = 0.;    // rad, contact-patch slip angle (+ = sliding right)
    double CamberRad = 0.;    // rad, + = wheel top leaning right
    double ToeRad = 0.;       // rad, + = wheel pointing right (subtracts slip)
    double SteerRad = 0.;     // rad, + = wheel pointing right (subtracts slip)
    double Wetness = 0.;      // 0..1 blends dry toward wet
    ESurface Surface = ESurface::DryAsphalt;
    double GripScale = 1.;
    double BrakeRotorTempC = Constants::DefaultUnsetTempC; // C, optional brake rotor temp for radiant rim heat (< -500 disables)
    double RoadTempC = Constants::DefaultUnsetTempC;       // C, optional road surface temp for conduction (< -500 uses AmbientC)
    double RollingPowerW = -1.;                            // W, optional explicit rolling power (< 0 derives Crr*LoadN*|V|)
};

struct FOutputs
{
    // Forces in the wheel frame. Fx is the pure tire slip force; rolling
    // resistance is reported separately so compatibility with UltraDrive's
    // rolling term is exact.
    double Fx = 0., Fy = 0.;
    double AlignTorqueNm = 0.;
    double GripN = 0., Mu = 0., Utilization = 0.;
    double ThermalScale = 1., WearScale = 1., PressureScale = 1.;
    double SurfaceMu = Constants::DefaultDryMu, LoadSensitivity = 1., CamberGripScale = 1.;
    double GripScaleApplied = 1.;
    double SlipRatioEff = 0., SlipAngleEff = 0.;
    double SlipRatioRelaxed = 0., SlipAngleRelaxed = 0.;
    double NormalizedLongSlip = 0., NormalizedLatSlip = 0., CombinedRho = 0.;
    double SlipPowerW = 0.;
    double RollingResistanceN = 0.; // signed force opposing forward motion
    double CamberThrustN = 0.;
    double PneumaticTrailM = 0.;
    double LongitudinalStiffnessNPerKappa = 0.;
    bool bSliding = false;
    // Wheel dynamics telemetry (zero unless filled by StepWheel).
    double SlipRatioMeasured = 0.;
    double WheelOmegaRad = 0.;
    double WheelAngularAccel = 0.;
    double BrakeTorqueNm = 0.;
    bool bWheelLocked = false;
};

struct FWheelDynamicsState
{
    double Omega = 0.; // rad/s, positive forward rotation
    FTireState Tire;
    bool bLocked = false;
    double WheelAngleRad = 0.;
};

// --- Parameter sets and scalar helpers ---------------------------------------
FParams ProductionCompatParams();
double SurfaceMu(ESurface Surface, double Wetness, const FParams& Params);
double SurfaceRollingResistance(ESurface Surface, double Wetness, const FParams& Params);
double LoadSensitivity(double LoadN, const FParams& Params);
double GripAtLoad(double LoadN, ESurface Surface, double Wetness, const FParams& Params);
double GripAtLoadMu(double LoadN, double MuSurface, const FParams& Params);
// Normalized combined-slip shape g(r): cubic rise to the peak at r=1, then a
// smooth fall to the sliding plateau.
double SlipShape(double R, const FParams& Params);
// Remaining longitudinal capacity fraction after the lateral force at
// normalized slip angle qy (friction ellipse with lateral priority).
double LongitudinalLimit(double Qy, const FParams& Params);
double ThermalGripScale(double TempC, const FParams& Params);
double EvaluateThreePhaseGt3WearFactor(double Wear, double WearGripLoss);
double EvaluateGt3DheOverheatWearMult(double TreadC, double MaxMult = Constants::Gt3DheOverheatWearMaxMult);
double WearGripScale(const FTireState& State, const FParams& Params);
double PressureGripScale(double PressureKPa, const FParams& Params);

// --- State lifecycle ---------------------------------------------------------
void InitState(FTireState& State, const FParams& Params, double TreadC = -1.);
void ResetState(FTireState& State, const FParams& Params);
void InitWheelState(FWheelDynamicsState& State, const FParams& Params, double SpeedMps = 0., double RadiusM = Constants::WheelDefaultRadiusM);

// --- Stateless steady-state evaluation --------------------------------------
FOutputs Evaluate(const FInputs& In, const FParams& Params,
    ECombinedMode Mode = ECombinedMode::LateralPriority);

// Evaluate using the current thermal/wear/pressure state and relaxed slips,
// without modifying the state. If State has not been initialized the raw input
// slips are evaluated so single-shot calibration stays exact.
FOutputs EvaluateSteadyWithState(const FTireState& State, const FInputs& In,
    const FParams& Params, ECombinedMode Mode = ECombinedMode::LateralPriority);

// Stateful evaluation: advances relaxation, then evaluates forces with the
// current thermal/wear/pressure grip scales, then advances the thermal, wear,
// graining, pressure and heat-cycle state using the slip energy of this step.
// First call initializes the relaxed slips to the input slips (steady state);
// later calls follow the exact exponential relaxation law.
FOutputs EvaluateStateful(FTireState& State, const FInputs& In, const FParams& Params,
    ECombinedMode Mode = ECombinedMode::LateralPriority, double Dt = 0.);

// Low-level post-evaluate state update matching the plan interface: relaxes
// slips toward Inputs and advances thermal/wear using Outputs. EvaluateStateful
// does the same work in the correct order without double-updating.
void StepState(FTireState& State, const FInputs& In, const FOutputs& Out,
    const FParams& Params, double Dt);

// Physics 1.1 Pillar B: Pure SI condition-only update (Wear, Grain, HeatCycles,
// AccumulatedSlipEnergyJ, AgeSeconds, LastWearScale) driven by an externally
// owned effective tread temperature (e.g., GT3 3-Zone MF6.2 thermal SSOT).
// Skips the redundant 2-node thermal ODE and ideal-gas pressure integration
// while preserving identical wear, cold graining, heat-cycle counting, and
// optional overheat wear acceleration (e.g., WHB >85 C 2.5x dry-line wear).
void StepConditionOnly(FTireState& State, double SlipPowerW, double EffectiveTreadC,
    const FParams& Params, double Dt, double WearRateMultiplier = 1.0);

// Force-request combined-slip helper for compatibility with TourUltra::Step's
// ideal ABS/TCS path. Lateral force is independent of the longitudinal request;
// longitudinal force is capped by the remaining friction ellipse.
void CombinedForcesRequest(double GripN, double Qy, double FxRequest,
    double& Qx, double& Fx, double& Fy, double& G, const FParams& Params);

// Integrates wheel spin from drive/brake torque and tire longitudinal force.
// Uses bounded substeps and backward-Euler tire-slope damping so wheel dynamics
// stay stable from 30 Hz to 240 Hz. Brake torque opposes wheel rotation and can
// lock the wheel (Omega clamped to zero); lateral output follows Mode so a
// locked wheel loses lateral capacity in FrictionEllipse mode.
FOutputs StepWheel(FWheelDynamicsState& State, double InertiaKgM2, double RadiusM,
    const FInputs& In, double DriveTorqueNm, double BrakeTorqueNm,
    const FParams& Params, ECombinedMode Mode, double Dt);
}
