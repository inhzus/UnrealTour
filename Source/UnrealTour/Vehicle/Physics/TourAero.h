#pragma once
#include "CoreMinimal.h"
#include "UltraDrive.h"

// Aerodynamics module for the UnrealTour GT-grade physics overhaul.
// Pure calculations, SI units, deterministic, no world/UObject access.
//
// Body frame: +X forward, +Y right, +Z up.
//   PitchRad > 0 : nose up (braking dive is negative).
//   RollRad  > 0 : right side down (body leans toward +Y).
//   YawRad   > 0 : the car's velocity has a +Y (rightward) component relative
//                  to its body, i.e. sideslip to the right. Aero side force and
//                  yaw moment oppose it (weathervane stability for CP behind CG).
// Downforce is reported positive in N acting along -Z.
// Drag is reported positive in N acting along -X.
// Center of pressure: `CopFromFrontM` is the downforce-weighted point measured
// behind the front axle. With a 40 % front axle load share that is 60 % of the
// wheelbase (1.8 m), which on the SU7 (CG 1.55 m behind the front axle) lies
// 0.25 m behind the CG, exactly where the production model applies downforce.
namespace TourAero
{
using TourUltra::FSpec;

// [Estimated] GT3 downforce-coupled aerodynamic yaw-rate damping derivative
// referenced to WheelbaseM^2 and Gt3YawDampRefSpeedMps (50 m/s = 180 km/h):
// Mz_damp = -Q * SideArea * C_nr * WheelbaseM^2 * (r / V_ref). Scales with
// dynamic pressure Q = 0.5*rho*V^2 (rear wing endplates + diffuser strakes),
// vanishes at V=0, preserves low-speed agility, and logs directly into
// Out.YawMomentNm for exact ForceGraphReport 10/10 closure.
inline constexpr double Gt3YawRateDampingCoeff = 3.60; // [Estimated] dimensionless
inline constexpr double Gt3YawDampRefSpeedMps = 50.0;  // [Estimated] m/s (180 km/h aero-dominant reference speed)
inline constexpr double MaxAeroYawRateRadS = 8.0;      // [Tuned] rad/s, safety clamp on yaw-rate aero damping input

// [Source/Rationale] FIA GT3 (GT World Challenge / Huracan GT3 EVO2) longitudinal
// slipstream wake envelope (Item 327 / AI 4.1 Wave 2 calibration): peak 40% CdA
// reduction at close bumper-to-bumper gap, 38 m characteristic decay length,
// C^1 raised-cosine taper over [78 m, 95 m], and hard physical zero cutoff at
// 95.0 m (~1.30 s at 265 km/h) so net straight-line slipstream tow exceeds
// preceding corner dirty-air loss cleanly on Lap 2+ without arcade rubber-banding.
inline constexpr double Gt3DraftingStrength = 0.40;          // dimensionless peak CdA reduction at DraftFactor=1
inline constexpr double Gt3DraftingDecayM = 38.0;            // m, characteristic longitudinal wake decay length
inline constexpr double Gt3DraftingTaperStartM = 78.0;       // m, bumper-to-bumper gap where C^1 cosine cutoff starts
inline constexpr double Gt3DraftingMaxRangeM = 95.0;         // m, hard physical zero-wake cutoff (strictly 0 for gap >= 95 m)

// [Source/Rationale] High-speed GT road car (SU7 Ultra) longitudinal slipstream
// wake envelope (Item 351 AI 4.2 Wave 2): aligns physical SU7 slipstream decay,
// C^1 raised-cosine taper, and 95 m zero-wake cutoff with AI spatial-field wake
// predictions while keeping free-air (DraftFactor=0) forces 100% bit-identical.
inline constexpr double Su7DraftingStrength = 0.38;          // dimensionless peak CdA reduction at DraftFactor=1
inline constexpr double Su7DraftingDecayM = 36.0;            // m, characteristic longitudinal wake decay length
inline constexpr double Su7DraftingTaperStartM = 74.0;       // m, bumper-to-bumper gap where C^1 cosine cutoff starts
inline constexpr double Su7DraftingMaxRangeM = 95.0;         // m, hard physical zero-wake cutoff (strictly 0 for gap >= 95 m)

// [Source/Rationale] FIA GT3 asymmetric dirty-air downforce washout: low-mounted
// front splitter & diveplanes lose >2x more downforce in turbulent wake (-14% front)
// than the elevated rear wing (-6% rear) at DraftFactor=1.0 (~-9.12% net at 39/61
// balance), preserving authentic front-biased high-speed understeer while stopping
// catastrophic corner-exit gap blowouts.
inline constexpr double Gt3DraftingFrontDownforceLoss = 0.14; // dimensionless front-axle downforce loss at DraftFactor=1
inline constexpr double Gt3DraftingRearDownforceLoss = 0.06;  // dimensionless rear-axle downforce loss at DraftFactor=1

// [Source/Rationale] FIA GT3 turbulent wake lateral half-width expansion geometry:
// W_wake(d) = min(3.2, 0.5 * W_lead + 0.25 + 0.028 * d) [m], matching ~1.6 deg
// shear-layer half-angle expansion behind a ~2.05 m GT3 chassis.
inline constexpr double Gt3WakeBaseMarginM = 0.25;           // m, shear-layer margin outside lead half-width at d=0
inline constexpr double Gt3WakeSpreadRate = 0.028;           // m/m, lateral wake half-width expansion rate per meter gap
inline constexpr double Gt3WakeMaxHalfWidthM = 3.20;         // m, coherent slipstream half-width upper cap

// [Source/Rationale] Speed-dependent longitudinal wake elongation and safety clamps
// shared across DraftStrengthAtGap() and Evaluate() (preserves bit-identical legacy
// road-car wake scaling when DraftingMaxRangeM <= 0).
inline constexpr double DraftDecayMinM = 0.1;                // m, minimum valid characteristic decay length
inline constexpr double DraftDecaySpeedOffset = 0.4;         // dimensionless, low-speed decay scale offset
inline constexpr double DraftDecaySpeedRefMps = 50.0;        // m/s (180 km/h), reference speed for wake elongation
inline constexpr double DraftDecaySpeedScaleMin = 0.5;       // dimensionless, minimum speed multiplier on decay length
inline constexpr double DraftDecaySpeedScaleMax = 2.5;       // dimensionless, maximum speed multiplier on decay length
inline constexpr double DraftDownforceMinFactor = 0.2;       // dimensionless, minimum dirty-air downforce multiplier floor

// [Real/Estimated] Porsche 911 GT3 R (992) swan-neck rear wing, pitch-sensitive front
// splitter & 39/61 rear-engine FIA GT3 aerodynamic map:
// CopFromFrontM = 2.519 * (1 - 0.368) = 1.5920 m -> CpBehindCgM = +0.0554 m behind
// the 39/61 CG (1.5366 m from front axle) for positive weathervane stability at 200-260 km/h.
namespace Porsche992Aero
{
    inline constexpr double CdA = 0.956;                     // m^2, 992 swan-neck drag calibrated for FIA GT3 Silverstone/Spa BoP [Real/Tuned]
    inline constexpr double DownArea = 2.45;                 // m^2, ClA of 992 swan-neck wing & rear diffuser (L/D = 2.563) [Real/Tuned]
    inline constexpr double FrontBalance = 0.368;            // dimensionless, 36.8/63.2 front/rear aero share (2.2% rearward of 39/61 CG) [Real/Tuned]
    inline constexpr double RideHeightRefFrontM = 0.095;     // m, front splitter reference ride height [Estimated]
    inline constexpr double RideHeightRefRearM = 0.100;      // m, rear diffuser reference ride height [Estimated]
    inline constexpr double RideHeightSensitivity = 0.62;    // dimensionless, tighter 992 front-splitter ride-height sensitivity [Real/Estimated]
    inline constexpr double PitchSensitivity = 0.42;         // dimensionless, braking nose-down shifts aero balance forward cleanly [Real/Estimated]
    inline constexpr double StallRideHeightM = 0.017;        // m, 58.00 mm baked splitter remains stall-free down to 17 mm [Estimated]
    inline constexpr double SideArea = 2.12;                 // m^2, taller 911 roofline & wide rear haunches [Real/Estimated]
}

// [Real/Estimated] Mercedes-AMG GT3 Evo front-mid 51/49 FIA GT3 aerodynamic map:
// CopFromFrontM = 2.625 * (1 - 0.482) = 1.3598 m vs CgFromFrontAxleM = 1.2863 m ->
// CpBehindCgM = +0.0735 m behind CG for planted high-speed stability without corner-entry understeer.
namespace MercedesAmgAero
{
    inline constexpr double CdA = 0.962;                     // m^2, long-hood AMG GT3 Evo drag calibrated for 3-circuit FIA BoP [Real/Tuned]
    inline constexpr double DownArea = 2.55;                 // m^2, ClA of AMG front diveplanes, splitter & wing (L/D = 2.651) [Real/Tuned]
    inline constexpr double FrontBalance = 0.482;            // dimensionless, 48.2/51.8 front/rear aero share (2.8% rearward of 51/49 CG) [Real/Tuned]
    inline constexpr double RideHeightRefFrontM = 0.098;     // m, front splitter reference ride height [Estimated]
    inline constexpr double RideHeightRefRearM = 0.102;      // m, rear diffuser reference ride height [Estimated]
    inline constexpr double RideHeightSensitivity = 0.56;    // dimensionless, stable front-mid splitter ride-height sensitivity [Real/Estimated]
    inline constexpr double PitchSensitivity = 0.36;         // dimensionless, progressive pitch aero shift [Real/Estimated]
    inline constexpr double StallRideHeightM = 0.018;        // m, splitter ground-effect stall floor [Estimated]
    inline constexpr double SideArea = 2.18;                 // m^2, long-hood front-mid coupe side profile [Real/Estimated]
}

// [Real/Estimated] BMW M4 GT3 long-wheelbase (2,917 mm) 50/50 FIA GT3 aerodynamic map:
// CopFromFrontM = 2.917 * (1 - 0.460) = 1.5752 m vs CgFromFrontAxleM = 1.4585 m ->
// CpBehindCgM = +0.1167 m behind CG for supreme high-speed sweeper composure.
namespace BmwM4Aero
{
    inline constexpr double CdA = 0.958;                     // m^2, BMW M4 GT3 drag calibrated for 3-circuit FIA BoP [Real/Tuned]
    inline constexpr double DownArea = 2.46;                 // m^2, ClA of M4 GT3 swan-neck wing & rear diffuser (L/D = 2.568) [Real/Tuned]
    inline constexpr double FrontBalance = 0.460;            // dimensionless, 46.0/54.0 front/rear aero share (4.0% rearward of 50/50 CG) [Real/Tuned]
    inline constexpr double RideHeightRefFrontM = 0.100;     // m, front splitter reference ride height [Estimated]
    inline constexpr double RideHeightRefRearM = 0.102;      // m, rear diffuser reference ride height [Estimated]
    inline constexpr double RideHeightSensitivity = 0.54;    // dimensionless, benign long-WB ride-height sensitivity [Real/Estimated]
    inline constexpr double PitchSensitivity = 0.34;         // dimensionless, stable long-WB pitch aero balance [Real/Estimated]
    inline constexpr double StallRideHeightM = 0.018;        // m, splitter ground-effect stall floor [Estimated]
    inline constexpr double SideArea = 2.26;                 // m^2, 5.02 m long-WB coupe side profile [Real/Estimated]
}

// [Real/Estimated] McLaren 720S GT3 mid-engine 42/58 high-efficiency FIA GT3 aerodynamic map:
// CopFromFrontM = 2.670 * (1 - 0.395) = 1.6154 m vs CgFromFrontAxleM = 1.5486 m ->
// CpBehindCgM = +0.0668 m behind CG with highest L/D (2.655) in the 5-car FIA GT3 grid.
namespace McLaren720SAero
{
    inline constexpr double CdA = 0.930;                     // m^2, sleek teardrop cabin & dihedral aero ducting (lowest GT3 drag) [Real/Tuned]
    inline constexpr double DownArea = 2.45;                 // m^2, high-efficiency underfloor & wing ClA (L/D = 2.634) [Real/Tuned]
    inline constexpr double FrontBalance = 0.395;            // dimensionless, 39.5/60.5 front/rear aero share (2.5% rearward of 42/58 CG) [Real/Tuned]
    inline constexpr double RideHeightRefFrontM = 0.096;     // m, low ground-effect front splitter reference height [Estimated]
    inline constexpr double RideHeightRefRearM = 0.098;      // m, rear diffuser reference height [Estimated]
    inline constexpr double RideHeightSensitivity = 0.60;    // dimensionless, stronger underfloor ground-effect sensitivity [Real/Estimated]
    inline constexpr double PitchSensitivity = 0.38;         // dimensionless, crisp mid-engine pitch sensitivity [Real/Estimated]
    inline constexpr double StallRideHeightM = 0.017;        // m, low splitter stall floor [Estimated]
    inline constexpr double SideArea = 1.98;                 // m^2, low compact carbon MonoCage II side profile [Real/Estimated]
}

struct FAeroMapPoint
{
    double HeightM = 0.;
    double Factor = 1.;
};

struct FAeroMap
{
    // Calibrated baseline: at level reference ride height, zero yaw, no draft
    // and closed cooling ducts Evaluate() reproduces the production curves
    // .5*rho*CdA*v^2 and .5*rho*DownArea*v^2 with 40/60 front/rear split.
    double AirDensity = FSpec::AirDensity;   // kg/m^3
    double CdA = FSpec::CdA;                 // m^2
    double DownArea = FSpec::DownArea;       // m^2 (ClA)
    double FrontBalance = .40;               // front share of downforce at reference
    double WheelbaseM = 3.0;                 // SU7Layout.Base() * .01
    double CgFromFrontAxleM = 1.55;          // SU7Layout.Front * .01
    double TrackM = 1.70;                    // 2 * SU7Layout.HalfTrack * .01

    // Ride-height / ground-effect map. RideHeightSensitivity is the fractional
    // downforce change per fractional height reduction from reference
    // (0.9 -> 10 % lower ride height gives +9 % downforce before stall).
    double RideHeightRefFrontM = .10;
    double RideHeightRefRearM = .10;
    double RideHeightSensitivity = 0.;
    double StallRideHeightM = .03;           // below this the floor stalls and collapses
    double MinRideHeightM = .015;
    double MaxRideHeightM = .45;
    double StallDownforceFactor = .35;
    double MinGroundEffectFactor = .35;
    double MaxGroundEffectFactor = 2.5;
    bool bUseRideHeightTable = false;
    TArray<FAeroMapPoint> FrontRideHeightCurve; // optional lookup table, overrides analytic
    TArray<FAeroMapPoint> RearRideHeightCurve;

    // Attitude sensitivity. Pitch: nose-up unloads the front and loads the rear
    // with factor 1 - k*pitch / 1 + k*pitch. Roll: right side down shifts
    // downforce onto the right side with RollSensitivity*roll of total.
    double PitchSensitivity = 0.;
    double PitchTotalSensitivity = 0.;
    double RollSensitivity = 0.;
    double RollTotalLoss = 0.;
    double YawDrag = 0.;
    double YawDownforceLoss = 0.;
    double SideArea = 0.;
    double SideForceCoeff = 0.;
    double SideForceMaxCoeff = 1.2;
    double YawRateDampingCoeff = 0.; // dimensionless C_nr, Mz_damp = -Q*SideArea*C_nr*L^2*(r/V_ref)

    // Cooling drag: extra drag proportional to dynamic pressure and duct opening.
    double CoolingDragCdA = 0.;
    double CoolingOpenTempC = 70.;
    double CoolingFullTempC = 120.;

    // Drafting wake: a multi-car caller feeds DraftFactor from
    // DraftStrengthAtGap(), or directly as a normalized 0..1 tow strength.
    // Optional per-axle dirty-air downforce loss fields default to <= 0
    // (sentinel: fall back to scalar DraftingDownforceLoss for bit-identical
    // isotropic behavior on non-GT3 maps). Optional DraftingMaxRangeM > 0
    // enforces a C^1 cosine cutoff over [DraftingTaperStartM, DraftingMaxRangeM]
    // to exact 0.0 at >= DraftingMaxRangeM.
    double DraftingStrength = 0.;
    double DraftingDownforceLoss = 0.;
    double DraftingFrontDownforceLoss = -1.; // dimensionless, <= 0 sentinel falls back to DraftingDownforceLoss
    double DraftingRearDownforceLoss = -1.;  // dimensionless, <= 0 sentinel falls back to DraftingDownforceLoss
    double DraftingDecayM = 25.;             // m, characteristic longitudinal wake decay length
    double DraftingTaperStartM = 0.;         // m, C^1 cosine taper start (used when DraftingMaxRangeM > 0)
    double DraftingMaxRangeM = 0.;           // m, hard zero-wake cutoff (<= 0 disables cutoff)
    double DraftingMinFactor = .35;

    // Production-compatible calibrated map: exactly the scalar drag and
    // downforce curves, 40/60 split, no attitude/cooling/draft sensitivity.
    static FAeroMap Production();
    // Rich GT road-car map: modest ground-effect, pitch/roll balance, yaw drag,
    // cooling and drafting. Its level reference point is still exactly the
    // production drag/downforce curve.
    static FAeroMap GTRoadCar();
    // Fixed-wing GT3 race car map (Lamborghini Huracan GT3): high downforce
    // (ClA 2.40) and drag (CdA 0.95), 39 % front aero balance, 2.65 m
    // wheelbase and 42/58 static weight distribution.
    static FAeroMap GT3Race();
    // Per-vehicle aero map dispatch (Wave 1 physics-2 override slot for Porsche992Gt3R).
    static FAeroMap ForVehicle(const TourUltra::FVehicleProfile& Profile);
};

struct FAeroState
{
    double SpeedMps = 0.;
    double RideHeightFrontM = .10;
    double RideHeightRearM = .10;
    double PitchRad = 0.;    // nose-up positive
    double RollRad = 0.;     // right-side-down positive
    double YawRad = 0.;      // sideslip to the right positive
    double YawRateRadS = 0.; // chassis yaw rate (+ = turning right, rad/s)
    double DraftFactor = 0.; // 0 free air .. 1 full tow
    double CoolantTempC = 90.;
};

struct FAeroOutput
{
    double DragN = 0.;          // total drag incl. yaw, cooling and draft
    double BaseDragN = 0.;      // free-air straight drag
    double YawDragN = 0.;       // yaw-induced increment
    double CoolingDragN = 0.;   // duct opening drag
    double DownforceN = 0.;     // total downforce
    double FrontDownN = 0.;     // front axle share (40 % at level reference)
    double RearDownN = 0.;      // rear axle share (60 % at level reference)
    double LeftDownN = 0.;      // left side share
    double RightDownN = 0.;     // right side share
    double FrontLeftDownN = 0., FrontRightDownN = 0.;
    double RearLeftDownN = 0., RearRightDownN = 0.;
    double CopFromFrontM = 1.8; // center of pressure behind the front axle
    double CpBehindCgM = .25;   // positive = CP behind CG
    double FrontBalanceEff = .40;
    double SideForceN = 0.;     // body +Y side force (opposes sideslip)
    double YawMomentNm = 0.;    // positive = right-turn yaw moment
    double PitchMomentNm = 0.;  // positive = nose-up moment from downforce
    double RollMomentNm = 0.;   // positive = right-side-down moment
    double RideHeightFactorFront = 1., RideHeightFactorRear = 1.;
    double PitchFactorFront = 1., PitchFactorRear = 1.;
    double YawDownforceFactor = 1.;
    double DraftDragFactor = 1.;
    double DraftFrontDownforceFactor = 1.;
    double DraftRearDownforceFactor = 1.;
    double CoolingOpen = 0.;
    double CdAEffective = 0.;
    bool bStalledFront = false, bStalledRear = false;
};

// Deterministic evaluation. Non-finite inputs are treated as zero speed or
// reference attitude; output is always finite. Speed 0 yields zero forces.
FAeroOutput Evaluate(const FAeroState& State, const FAeroMap& Map);

// Ground-effect downforce factor for one end of the car. Uses the lookup
// table when enabled and populated (linear clamped interpolation), otherwise
// the analytic sensitivity with a bounded stall collapse below StallRideHeightM.
double RideHeightFactor(double HeightM, double RefM, const FAeroMap& Map, bool bFront,
                        bool* bStalled = nullptr);

// Normalized wake strength in [0,1] at a following distance GapM. 0 at gap 0
// would be fully inside the wake (strength 1); decays with gap and extends
// with speed. When Map.DraftingMaxRangeM > 0, applies a C^1 cosine taper over
// [DraftingTaperStartM, DraftingMaxRangeM] and returns strictly 0.0 for
// GapM >= DraftingMaxRangeM. Returns 0 when drafting is disabled.
double DraftStrengthAtGap(double GapM, double SpeedMps, const FAeroMap& Map);

// Lateral slipstream wake half-width (m) at bumper-to-bumper gap GapM (m) behind
// a lead car of full width LeadWidthM (m):
//   W_wake(d) = min(Gt3WakeMaxHalfWidthM, 0.5 * LeadWidthM + Gt3WakeBaseMarginM + Gt3WakeSpreadRate * max(0, d))
// Returns 0 for non-finite inputs.
double WakeHalfWidthM(double GapM, double LeadWidthM);

// Scalar shortcuts that mirror the production compatibility path exactly.
double DragAtSpeed(double SpeedMps, const FAeroMap& Map = FAeroMap::Production());
double DownforceAtSpeed(double SpeedMps, const FAeroMap& Map = FAeroMap::Production());

// Reference state at a speed for the given map (level, zero attitude, free air).
FAeroState LevelState(double SpeedMps, const FAeroMap& Map);
}
