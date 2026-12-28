#pragma once
#include "CoreMinimal.h"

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
inline constexpr int32 SurfaceCount = 7;

// [Real/Estimated] Clean non-rubbered FIA paved asphalt runoff apron friction fraction
// relative to rubbered-in racing tarmac (0.95 -> ~95% dry grip, zero grass/debris penalty).
inline constexpr double PavedRunoffMuFraction = 0.95;    // dimensionless
// [Real] Paved runoff apron rolling resistance coefficient (slightly rougher ISO Class B).
inline constexpr double PavedRunoffRolling = 0.014;      // dimensionless
// [Estimated] Paved runoff lateral relaxation scale (matches asphalt carcass compliance).
inline constexpr double PavedRunoffRelaxScale = 1.02;    // dimensionless
// [Real/Estimated] Painted track-edge white lines & starting grid markings friction fraction
// relative to dry asphalt (~84% dry grip; wet acrylic drop handled in Wave 1B physics).
inline constexpr double PaintedLineMuFraction = 0.84;    // dimensionless
// [Real] Painted line rolling resistance coefficient (matches smooth asphalt).
inline constexpr double PaintedLineRolling = 0.013;      // dimensionless
// [Estimated] Painted line lateral relaxation scale.
inline constexpr double PaintedLineRelaxScale = 1.00;    // dimensionless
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
    double DryMu = 1.22;          // DryAsphalt peak friction coefficient
    double LoadRefN = 6000.;      // load at which load sensitivity is 1.0
    double LoadSlope = .08;       // fractional mu loss per LoadRef of overload
    double LoadClampMin = .72;    // clamp on the load-sensitivity factor
    double LoadClampMax = 1.10;

    // --- Normalized slip shape (matches UltraDrive::SlipShape exactly) ---
    double PeakSlipRatio = .10;   // peak longitudinal slip ratio
    double PeakSlipAngle = .125;  // rad, 7.16 degrees
    double SlideGrip = .82;       // post-peak sliding plateau fraction
    double SlideWidth = .8;       // width of the smooth fall-off

    // --- Surface table: Dry, Wet, Kerb, Grass, Gravel, PavedRunoff, PaintedLine ---
    // Ordering: dry > paved_runoff > kerb > painted_line > wet > gravel > grass. Grass keeps the
    // production 0.50 mu and DryAsphalt keeps 1.22.
    double SurfaceMu[SurfaceCount] = {1.22, .92, 1.08, .50, .60, 1.22 * PavedRunoffMuFraction, 1.22 * PaintedLineMuFraction};
    double SurfaceRolling[SurfaceCount] = {.013, .016, .015, .045, .060, PavedRunoffRolling, PaintedLineRolling};
    double SurfaceRelaxScale[SurfaceCount] = {1.0, 1.15, .85, 1.35, 1.5, PavedRunoffRelaxScale, PaintedLineRelaxScale};

    // --- Low-speed and numerical guards ---
    double RelaxLongM = .08;      // m, longitudinal relaxation length
    double RelaxLatM = .40;       // m, lateral relaxation length
    double LowSpeedFloorMps = 3.; // m/s, floor in sigma / max(|v|, floor)
    double SlipSpeedFloorMps = 1.5; // m/s, slip-ratio denominator floor
    double MaxSlipRatio = 2.0;
    double MaxSlipAngleRad = 1.4;

    // --- Camber, toe and aligning torque ---
    double CamberStiffness = .75;   // camber thrust per rad, fraction of grip
    double CamberRefRad = .12;      // rad, reference camber for grip loss
    double CamberGripLoss = .18;    // maximum fractional lateral grip loss
    double PneumaticTrailM = .045;  // m, zero-slip pneumatic trail

    // --- Thermal state ---
    double OptimalTempC = 90.;
    double WindowLowC = 75.;
    double WindowHighC = 110.;
    double ColdTempC = 20.;
    double HotTempC = 150.;
    double ColdGrip = .85;
    double HotGrip = .82;
    double AmbientC = 25.;
    double TreadHeatCapacityJPerK = 12000.;
    double CarcassHeatCapacityJPerK = 28000.;
    double HeatFraction = .30;        // share of tire slip power into tread
    double CarcassHeatFraction = .05; // share of slip power into carcass
    double CoolBaseWPerK = 12.;
    double CoolSpeedWPerKPerMps = 1.4;
    double CarcassCoolWPerK = 4.;
    double CarcassCoolSpeedWPerKPerMps = .25;
    double TreadCarcassWPerK = 90.;
    double RollingHysteresisTreadFraction = 0.;   // dimensionless, cyclic tread flex share of Crr*Fz*|V|
    double RollingHysteresisCarcassFraction = 0.; // dimensionless, cyclic carcass flex share of Crr*Fz*|V|
    double RoadConductionWPerK = 0.;              // W/K, contact-patch thermal conduction to road surface
    double WetEvapCoolBaseWPerK = 12.;            // W/K, base wet-track evaporative cooling at Wetness == 1
    double WetEvapCoolSpeedWPerKPerMps = 1.6;     // W/(K*m/s), speed-dependent spray cooling at Wetness == 1
    double GasRimHeatCapacityJPerK = 2800.;       // J/K, wheel rim + cavity air thermal capacitance
    double BrakeToRimWPerK = 0.;                  // W/K, brake rotor radiant/convective coupling into rim/gas (0 disables rim node)
    double RimToCarcassWPerK = 12.;               // W/K, rim/gas thermal coupling into carcass inner liner
    double RimCoolBaseWPerK = 1.5;                // W/K, wheel rim natural convective cooling to ambient
    double RimCoolSpeedWPerKPerMps = .09;         // W/(K*m/s), wheel rim speed-dependent convective cooling
    double MaxTreadC = 260.;
    double MinTreadC = -20.;

    // --- Wear, graining, heat cycles and pressure ---
    double WearRatePerMJ = .002;       // wear fraction per MJ of slip energy
    double WearGripLoss = .25;         // fractional grip loss at Wear == 1
    double GrainColdRatePerMJ = .25;   // graining fraction per MJ below window
    double GrainColdPowerW = 1500.;    // minimum slip power for cold graining
    double GrainRecoveryPerS = .015;   // graining recovery per second in window
    double GrainGripLoss = .12;        // fractional grip loss at Grain == 1
    double HeatCycleWear = .0005;      // wear added per cold -> hot crossing
    double HeatCycleGripLoss = .001;   // fractional grip loss per heat cycle
    double HotResetC = 50.;            // must cool below this to re-arm cycle
    double MinWearGripScale = .40;
    double ColdPressureKPa = 210.;
    double PressureOptimalKPa = 250.;
    double PressureGripSensitivity = 2.0;
};

struct FTireState
{
    // Relaxation state. RelaxKappa / RelaxAlpha are the filtered slips.
    double RelaxKappa = 0., RelaxAlpha = 0.;
    // Two-node tread/carcass + optional rim/gas thermal state, Celsius.
    double TreadC = 85., CarcassC = 85., GasRimC = 85.;
    // Simplified deterministic condition state.
    double Wear = 0., Grain = 0.;
    int32 HeatCycles = 0;
    bool bInitialized = false;
    bool bWasHot = false;
    // Cold-fill pressure and hot running pressure.
    double ColdPressureKPa = 210., PressureKPa = 210.;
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
    double BrakeRotorTempC = -1000.; // C, optional brake rotor temp for radiant rim heat (< -500 disables)
    double RoadTempC = -1000.;       // C, optional road surface temp for conduction (< -500 uses AmbientC)
    double RollingPowerW = -1.;      // W, optional explicit rolling power (< 0 derives Crr*LoadN*|V|)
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
    double SurfaceMu = 1.22, LoadSensitivity = 1., CamberGripScale = 1.;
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
double WearGripScale(const FTireState& State, const FParams& Params);
double PressureGripScale(double PressureKPa, const FParams& Params);

// --- State lifecycle ---------------------------------------------------------
void InitState(FTireState& State, const FParams& Params, double TreadC = -1.);
void ResetState(FTireState& State, const FParams& Params);
void InitWheelState(FWheelDynamicsState& State, const FParams& Params, double SpeedMps = 0., double RadiusM = .350);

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
