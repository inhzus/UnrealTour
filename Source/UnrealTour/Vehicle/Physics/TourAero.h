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
    double AeroCpBehindCgM = .25;
    double YawRateDampingCoeff = 0.; // dimensionless C_nr, Mz_damp = -Q*SideArea*C_nr*L^2*(r/V_ref)

    // Cooling drag: extra drag proportional to dynamic pressure and duct opening.
    double CoolingDragCdA = 0.;
    double CoolingOpenTempC = 70.;
    double CoolingFullTempC = 120.;

    // Drafting wake: a multi-car caller feeds DraftFactor from
    // DraftStrengthAtGap(), or directly as a normalized 0..1 tow strength.
    double DraftingStrength = 0.;
    double DraftingDownforceLoss = 0.;
    double DraftingDecayM = 25.;
    double DraftingMinFactor = .35;

    // Production-compatible calibrated map: exactly the scalar drag and
    // downforce curves, 40/60 split, no attitude/cooling/draft sensitivity.
    static FAeroMap Production();
    // Rich GT road-car map: modest ground-effect, pitch/roll balance, yaw drag,
    // cooling and drafting. Its level reference point is still exactly the
    // production drag/downforce curve.
    static FAeroMap GTRoadCar();
    // Fixed-wing GT3 race car map (Lamborghini Huracan GT3): high downforce
    // (ClA 2.40) and drag (CdA 0.95), 44 % front aero balance, 2.65 m
    // wheelbase and 42/58 static weight distribution.
    static FAeroMap GT3Race();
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
// with speed. Returns 0 when drafting is disabled.
double DraftStrengthAtGap(double GapM, double SpeedMps, const FAeroMap& Map);

// Scalar shortcuts that mirror the production compatibility path exactly.
double DragAtSpeed(double SpeedMps, const FAeroMap& Map = FAeroMap::Production());
double DownforceAtSpeed(double SpeedMps, const FAeroMap& Map = FAeroMap::Production());

// Reference state at a speed for the given map (level, zero attitude, free air).
FAeroState LevelState(double SpeedMps, const FAeroMap& Map);
}
