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

// [Tuned] Physics 1.0 Pillar B: GT3 true linear-V aerodynamic yaw-rate damping
// derivative (Milliken & Milliken N_r = -Q * SideArea * C_nr * L^2 * (r / max(V_min, V))):
// because dynamic pressure Q ~ V^2 while endplate induced sideslip dBeta = r*L/V ~ 1/V,
// physical aero yaw damping scales linearly with airspeed V (vanishing cleanly at V=0),
// removing excessive 220-250 km/h high-speed over-damping (3.60 -> 2.70) while preserving
// authentic mid-speed yaw stability & <= 18% 220 km/h lane-change overshoot guardrail.
inline constexpr double Gt3YawRateDampingCoeff = 2.70; // dimensionless, [Tuned]
inline constexpr double Gt3YawDampRefSpeedMps = 50.0;  // m/s (180 km/h), [Estimated] nominal aero-dominant reference speed
inline constexpr double Gt3YawDampMinSpeedMps = 10.0;  // m/s (36 km/h), [Tuned] low-speed denominator floor for r / V
inline constexpr double MaxAeroYawRateRadS = 8.0;      // rad/s, [Tuned] safety clamp on yaw-rate aero damping input

// [Real/Estimated] Physics 1.0 Pillar B FIA GT3 58 mm front splitter + 72-76 mm
// rear diffuser rake aero platform constants (zero magic numbers; disabled on SU7
// Production/GTRoadCar maps for 100% bit-identical EV compatibility).
inline constexpr double FiaGroundEffectRefSpanM = 0.274;  // m, [Real/Tuned] shared F/R ground-effect normalization span (+2.2..3.0%/deg pure coupled rake pitch shift, zero double-counting & zero symmetric-heave CoP creep)
inline constexpr double FiaStallTransitionLowM = 0.014;   // m (14.0 mm), [Real/Estimated] lower floor of C^1 gentle splitter stall transition
inline constexpr double FiaStallTransitionHighM = 0.022;  // m (22.0 mm), [Real/Estimated] upper onset of C^1 gentle splitter stall transition
inline constexpr double FiaStallDownforceFactor = 0.65;   // dimensionless, [Real/Estimated] stalled-floor axle retention factor (upper body/wing stays attached)
inline constexpr double FiaSplitterStallDiffuserWashout = 0.10; // dimensionless (10.0% in 8-12% band), [Real/Estimated] Physics 2.0 Wave 2 rear diffuser washout under front splitter stall (< 22 mm)
inline constexpr double MaxSplitterStallDiffuserWashout = 0.50; // dimensionless, [Tuned] upper safety clamp on front-stall rear diffuser washout
inline constexpr double FiaMinAeroRideHeightM = 0.010;    // m (10.0 mm), [Real/Estimated] physical minimum GT3 aero ride-height clamp
inline constexpr double FiaMaxAeroRideHeightM = 0.450;    // m (450 mm), [Tuned] maximum GT3 aero ride-height clamp
inline constexpr double FiaRakeDragCoeffPerRad = 1.25;    // dimensionless, [Real/Estimated] +1 deg dynamic rake adds +2.18% diffuser/wing induced drag
inline constexpr double FiaHeaveDragCoeffPerM = 0.45;     // 1/m, [Real/Estimated] +10 mm lower mean ride height adds +0.45% ground-effect induced drag
inline constexpr double MaxRakeDragAngleRad = 0.12;       // rad (~6.9 deg), [Tuned] symmetric dynamic rake angle clamp for drag term
inline constexpr double MaxHeaveDragM = 0.08;             // m (80 mm), [Tuned] symmetric mean heave clamp for drag term
inline constexpr double MinRakeDragFrac = 0.0;            // dimensionless, [Tuned] non-negative floor (base FIA BoP CdA is minimum straight drag)
inline constexpr double MaxRakeDragFrac = 0.25;           // dimensionless, [Tuned] upper bound on rake/heave fractional drag delta

// [Source/Rationale] FIA GT3 (GT World Challenge / Huracan GT3 EVO2) longitudinal
// slipstream wake envelope (Item 327 / AI 4.1 Wave 2 calibration).
inline constexpr double Gt3DraftingStrength = 0.40;          // dimensionless, [Real/Tuned] peak CdA reduction at DraftFactor=1
inline constexpr double Gt3DraftingDecayM = 38.0;            // m, [Real/Tuned] characteristic longitudinal wake decay length
inline constexpr double Gt3DraftingTaperStartM = 78.0;       // m, [Tuned] bumper-to-bumper gap where C^1 cosine cutoff starts
inline constexpr double Gt3DraftingMaxRangeM = 95.0;         // m, [Real/Tuned] hard physical zero-wake cutoff (strictly 0 for gap >= 95 m)

// [Source/Rationale] High-speed GT road car (SU7 Ultra) longitudinal slipstream wake envelope.
inline constexpr double Su7DraftingStrength = 0.38;          // dimensionless, [Real/Tuned] peak CdA reduction at DraftFactor=1
inline constexpr double Su7DraftingDecayM = 36.0;            // m, [Real/Tuned] characteristic longitudinal wake decay length
inline constexpr double Su7DraftingTaperStartM = 74.0;       // m, [Tuned] bumper-to-bumper gap where C^1 cosine cutoff starts
inline constexpr double Su7DraftingMaxRangeM = 95.0;         // m, [Real/Tuned] hard physical zero-wake cutoff (strictly 0 for gap >= 95 m)

// [Source/Rationale] FIA GT3 asymmetric dirty-air downforce washout.
inline constexpr double Gt3DraftingFrontDownforceLoss = 0.14; // dimensionless, [Real/Estimated] front-axle downforce loss at DraftFactor=1
inline constexpr double Gt3DraftingRearDownforceLoss = 0.06;  // dimensionless, [Real/Estimated] rear-axle downforce loss at DraftFactor=1

// [Source/Rationale] FIA GT3 turbulent wake lateral half-width expansion geometry.
inline constexpr double Gt3WakeBaseMarginM = 0.25;           // m, [Estimated] shear-layer margin outside lead half-width at d=0
inline constexpr double Gt3WakeSpreadRate = 0.028;           // m/m, [Estimated] lateral wake half-width expansion rate per meter gap
inline constexpr double Gt3WakeMaxHalfWidthM = 3.20;         // m, [Tuned] coherent slipstream half-width upper cap

// [Source/Rationale] Speed-dependent longitudinal wake elongation and safety clamps.
inline constexpr double DraftDecayMinM = 0.1;                // m, [Tuned] minimum valid characteristic decay length
inline constexpr double DraftDecaySpeedOffset = 0.4;         // dimensionless, [Estimated] low-speed decay scale offset
inline constexpr double DraftDecaySpeedRefMps = 50.0;        // m/s (180 km/h), [Estimated] reference speed for wake elongation
inline constexpr double DraftDecaySpeedScaleMin = 0.5;       // dimensionless, [Tuned] minimum speed multiplier on decay length
inline constexpr double DraftDecaySpeedScaleMax = 2.5;       // dimensionless, [Tuned] maximum speed multiplier on decay length
inline constexpr double DraftDownforceMinFactor = 0.2;       // dimensionless, [Tuned] minimum dirty-air downforce multiplier floor

// [Real/Estimated] Lamborghini Huracan GT3 EVO2 58/74 mm FIA rake aerodynamic map:
// CopFromFrontM = 2.650 * (1 - 0.390) = 1.6165 m vs CgFromFrontAxleM = 1.5370 m -> CpBehindCgM = +0.0795 m.
namespace HuracanAero
{
    inline constexpr double CdA = 0.95;                      // m^2, [Real/Tuned] Huracan GT3 EVO2 base drag area
    inline constexpr double DownArea = 2.40;                 // m^2, [Real/Tuned] Huracan GT3 EVO2 base ClA
    inline constexpr double FrontBalance = 0.39;             // dimensionless, [Real/Tuned] 39/61 front/rear aero share
    inline constexpr double RideHeightRefFrontM = 0.058;     // m (58.0 mm), [Real] FIA homologated static front splitter height
    inline constexpr double RideHeightRefRearM = 0.074;      // m (74.0 mm), [Real/Estimated] static rear diffuser height (+16 mm FIA rake)
    inline constexpr double RideHeightSensitivity = 0.55;    // dimensionless, [Real/Estimated] ground-effect sensitivity
    inline constexpr double PitchSensitivity = 0.35;         // dimensionless, [Real/Estimated] pitch attitude sensitivity
    inline constexpr double StallRideHeightM = 0.018;        // m (18.0 mm), [Real/Estimated] nominal splitter stall center within [14, 22] mm
    inline constexpr double SideArea = 2.05;                 // m^2, [Real/Estimated] mid-engine V10 coupe side profile
    inline constexpr double YawDrag = 0.85;                  // dimensionless, [Real/Estimated] mid-engine coupe yaw drag sensitivity
    inline constexpr double YawDownforceLoss = 0.18;         // dimensionless, [Real/Estimated] yaw downforce washout coeff
    inline constexpr double SideForceCoeff = 1.55;           // dimensionless, [Real/Estimated] lateral aero side-force slope
    inline constexpr double YawFrontBalanceShiftPerRad = -0.035; // 1/rad, [Real/Tuned] -0.61% @ 10 deg stabilizing rearward CoP migration
}

// [Real/Estimated] Porsche 911 GT3 R (992) swan-neck rear wing, 58/72 mm FIA rake aero map:
// CopFromFrontM = 2.519 * (1 - 0.368) = 1.5920 m -> CpBehindCgM = +0.0554 m behind 39/61 CG.
namespace Porsche992Aero
{
    inline constexpr double CdA = 0.956;                     // m^2, [Real/Tuned] 992 swan-neck drag calibrated for FIA GT3 BoP
    inline constexpr double DownArea = 2.45;                 // m^2, [Real/Tuned] ClA of 992 swan-neck wing & rear diffuser (L/D = 2.563)
    inline constexpr double FrontBalance = 0.368;            // dimensionless, [Real/Tuned] 36.8/63.2 front/rear aero share
    inline constexpr double RideHeightRefFrontM = 0.058;     // m (58.0 mm), [Real] baked SM_Porsche992GT3R_Shell FIA splitter height
    inline constexpr double RideHeightRefRearM = 0.072;      // m (72.0 mm), [Real/Estimated] static rear diffuser height (+14 mm FIA rake)
    inline constexpr double RideHeightSensitivity = 0.62;    // dimensionless, [Real/Estimated] tighter 992 front-splitter ground-effect sensitivity
    inline constexpr double PitchSensitivity = 0.42;         // dimensionless, [Real/Estimated] pitch attitude sensitivity
    inline constexpr double StallRideHeightM = 0.017;        // m (17.0 mm), [Real/Estimated] nominal splitter stall center within [14, 22] mm
    inline constexpr double SideArea = 2.12;                 // m^2, [Real/Estimated] taller 911 roofline & wide rear haunches
    inline constexpr double YawDrag = 0.88;                  // dimensionless, [Real/Estimated] swan-neck wing endplate & haunch yaw drag
    inline constexpr double YawDownforceLoss = 0.17;         // dimensionless, [Real/Estimated] swan-neck clean underside yaw retention
    inline constexpr double SideForceCoeff = 1.62;           // dimensionless, [Real/Estimated] wide haunch & endplate side-force slope
    inline constexpr double YawFrontBalanceShiftPerRad = -0.045; // 1/rad, [Real/Tuned] -0.79% @ 10 deg strong swan-neck stabilizing CoP shift
}

// [Real/Estimated] Mercedes-AMG GT3 Evo front-mid 51/49 58/74 mm FIA rake aerodynamic map:
// CopFromFrontM = 2.625 * (1 - 0.482) = 1.3598 m vs CgFromFrontAxleM = 1.2863 m -> CpBehindCgM = +0.0735 m.
namespace MercedesAmgAero
{
    inline constexpr double CdA = 0.962;                     // m^2, [Real/Tuned] long-hood AMG GT3 Evo drag calibrated for FIA BoP
    inline constexpr double DownArea = 2.55;                 // m^2, [Real/Tuned] ClA of AMG front diveplanes, splitter & wing (L/D = 2.651)
    inline constexpr double FrontBalance = 0.482;            // dimensionless, [Real/Tuned] 48.2/51.8 front/rear aero share
    inline constexpr double RideHeightRefFrontM = 0.058;     // m (58.0 mm), [Real] FIA homologated static front splitter height
    inline constexpr double RideHeightRefRearM = 0.074;      // m (74.0 mm), [Real/Estimated] static rear diffuser height (+16 mm FIA rake)
    inline constexpr double RideHeightSensitivity = 0.54;    // dimensionless, [Real/Estimated] front-mid splitter ground-effect sensitivity (calibrated for coupled pitch/ride-height Seam #2)
    inline constexpr double PitchSensitivity = 0.36;         // dimensionless, [Real/Estimated] progressive pitch aero shift
    inline constexpr double StallRideHeightM = 0.018;        // m (18.0 mm), [Real/Estimated] nominal splitter stall center within [14, 22] mm
    inline constexpr double SideArea = 2.18;                 // m^2, [Real/Estimated] long-hood front-mid coupe side profile
    inline constexpr double YawDrag = 0.90;                  // dimensionless, [Real/Estimated] bluff nose & front diveplane yaw drag
    inline constexpr double YawDownforceLoss = 0.19;         // dimensionless, [Real/Estimated] front diveplane yaw washout
    inline constexpr double SideForceCoeff = 1.60;           // dimensionless, [Real/Estimated] long-hood coupe side-force slope
    inline constexpr double YawFrontBalanceShiftPerRad = -0.030; // 1/rad, [Real/Tuned] -0.52% @ 10 deg front-mid stabilizing CoP shift
}

// [Real/Estimated] BMW M4 GT3 long-wheelbase (2,917 mm) 50/50 58/76 mm FIA rake aerodynamic map:
// CopFromFrontM = 2.917 * (1 - 0.460) = 1.5752 m vs CgFromFrontAxleM = 1.4585 m -> CpBehindCgM = +0.1167 m.
namespace BmwM4Aero
{
    inline constexpr double CdA = 0.958;                     // m^2, [Real/Tuned] BMW M4 GT3 drag calibrated for FIA BoP
    inline constexpr double DownArea = 2.46;                 // m^2, [Real/Tuned] ClA of M4 GT3 swan-neck wing & rear diffuser (L/D = 2.568)
    inline constexpr double FrontBalance = 0.460;            // dimensionless, [Real/Tuned] 46.0/54.0 front/rear aero share
    inline constexpr double RideHeightRefFrontM = 0.058;     // m (58.0 mm), [Real] FIA homologated static front splitter height
    inline constexpr double RideHeightRefRearM = 0.076;      // m (76.0 mm), [Real/Estimated] static rear diffuser height (+18 mm FIA rake on 2.917 m WB)
    inline constexpr double RideHeightSensitivity = 0.48;    // dimensionless, [Real/Estimated] benign long-WB ground-effect sensitivity (calibrated for coupled pitch/ride-height Seam #2)
    inline constexpr double PitchSensitivity = 0.34;         // dimensionless, [Real/Estimated] stable long-WB pitch aero balance
    inline constexpr double StallRideHeightM = 0.018;        // m (18.0 mm), [Real/Estimated] nominal splitter stall center within [14, 22] mm
    inline constexpr double SideArea = 2.26;                 // m^2, [Real/Estimated] 5.02 m long-WB coupe side profile
    inline constexpr double YawDrag = 0.87;                  // dimensionless, [Real/Estimated] long-WB swan-neck yaw drag
    inline constexpr double YawDownforceLoss = 0.17;         // dimensionless, [Real/Estimated] long-WB stable yaw retention
    inline constexpr double SideForceCoeff = 1.64;           // dimensionless, [Real/Estimated] 5.04 m coupe greenhouse side-force slope
    inline constexpr double YawFrontBalanceShiftPerRad = -0.032; // 1/rad, [Real/Tuned] -0.56% @ 10 deg long-WB stabilizing CoP shift
}

// [Real/Estimated] McLaren 720S GT3 mid-engine 42/58 58/74 mm FIA rake aerodynamic map:
// CopFromFrontM = 2.670 * (1 - 0.395) = 1.6154 m vs CgFromFrontAxleM = 1.5486 m -> CpBehindCgM = +0.0668 m.
namespace McLaren720SAero
{
    inline constexpr double CdA = 0.930;                     // m^2, [Real/Tuned] sleek teardrop cabin & dihedral aero ducting (lowest GT3 drag)
    inline constexpr double DownArea = 2.45;                 // m^2, [Real/Tuned] high-efficiency underfloor & wing ClA (L/D = 2.634)
    inline constexpr double FrontBalance = 0.395;            // dimensionless, [Real/Tuned] 39.5/60.5 front/rear aero share
    inline constexpr double RideHeightRefFrontM = 0.058;     // m (58.0 mm), [Real] FIA homologated static front splitter height
    inline constexpr double RideHeightRefRearM = 0.074;      // m (74.0 mm), [Real/Estimated] static rear diffuser height (+16 mm FIA rake)
    inline constexpr double RideHeightSensitivity = 0.60;    // dimensionless, [Real/Estimated] stronger underfloor ground-effect sensitivity
    inline constexpr double PitchSensitivity = 0.38;         // dimensionless, [Real/Estimated] crisp mid-engine pitch sensitivity
    inline constexpr double StallRideHeightM = 0.017;        // m (17.0 mm), [Real/Estimated] nominal splitter stall center within [14, 22] mm
    inline constexpr double SideArea = 1.98;                 // m^2, [Real/Estimated] low compact carbon MonoCage II side profile
    inline constexpr double YawDrag = 0.80;                  // dimensionless, [Real/Estimated] sleek teardrop canopy lowest yaw drag
    inline constexpr double YawDownforceLoss = 0.16;         // dimensionless, [Real/Estimated] compact underfloor best yaw retention
    inline constexpr double SideForceCoeff = 1.48;           // dimensionless, [Real/Estimated] low-profile carbon tub side-force slope
    inline constexpr double YawFrontBalanceShiftPerRad = -0.038; // 1/rad, [Real/Tuned] -0.66% @ 10 deg mid-engine stabilizing CoP shift
}

// [Real/Estimated] Physics 1.3 Pillar 1: Circuit-specific FIA GT3 aero trim & coupled brake duct constants.
// SilverstoneBaseline (0) uses 1.000x CdA / 1.000x ClA / +0.0% FrontBal / 0.70 ref duct for 0-ULP parity.
// BrakeDuctCoolingDragSlopeCdA = 0.020 m^2 models the 0% -> 100% cooling duct drag delta relative to the
// 0.70 Silverstone reference opening (Monza 1.00 adds +0.006 m^2; Suzuka 0.55 saves -0.003 m^2).
inline constexpr double BrakeDuctReferenceOpening = 0.70;       // dimensionless, Silverstone reference brake duct aperture [Real/Estimated]
inline constexpr double BrakeDuctCoolingDragSlopeCdA = 0.020;   // m^2, aerodynamic cooling drag slope across [0, 1] duct opening [Real/Estimated]
inline constexpr double BrakeDuctDefaultOpeningSentinel = -1.0; // dimensionless, < 0 selects trim package default duct opening [Tuned]
inline constexpr double MinGt3FrontAeroBalance = 0.25;          // dimensionless, safety floor on trimmed front aero share [Tuned]
inline constexpr double MaxGt3FrontAeroBalance = 0.65;          // dimensionless, safety ceiling on trimmed front aero share [Tuned]
inline constexpr double MinTrimmedCdA = 0.20;                   // m^2, safety floor on trimmed drag area [Tuned]

// [Real] Physics 1.4 Pillar 1B: International Standard Atmosphere (ISA) barometric air-density
// constants & ambient wind-vector safety bounds (defaults remain 1.225 kg/m^3, wind = 0 for 0-ULP parity).
namespace AtmosphereConstants
{
    inline constexpr double SeaLevelPressurePa = 101325.0;       // Pa, ISA standard sea-level atmospheric pressure [Real]
    inline constexpr double SeaLevelTempK = 288.15;              // K (15.0 C), ISA standard sea-level temperature [Real]
    inline constexpr double SeaLevelTempC = 15.0;                // C, ISA standard sea-level temperature [Real]
    inline constexpr double KelvinOffsetC = 273.15;              // K, Celsius-to-Kelvin offset [Real]
    inline constexpr double TroposphereLapseKPerM = 0.0065;      // K/m, ISA tropospheric temperature lapse rate [Real]
    inline constexpr double BarometricExponent = 5.25588;        // dimensionless, g0 * M / (R* * L) ISA barometric exponent [Real]
    inline constexpr double DryAirGasConstantJPerKgK = 287.058;  // J/(kg*K), specific gas constant for dry air [Real]
    inline constexpr double MinAltitudeM = -500.0;               // m, minimum clamped circuit elevation [Tuned]
    inline constexpr double MaxAltitudeM = 5000.0;               // m, maximum clamped circuit elevation [Tuned]
    inline constexpr double MinAmbientTempC = -40.0;             // C, lower ambient temperature clamp [Tuned]
    inline constexpr double MaxAmbientTempC = 65.0;              // C, upper ambient temperature clamp [Tuned]
    inline constexpr double MinAirDensityKgM3 = 0.60;            // kg/m^3, lower physical air density safety clamp [Tuned]
    inline constexpr double MaxAirDensityKgM3 = 1.60;            // kg/m^3, upper physical air density safety clamp [Tuned]
    inline constexpr double MaxWindSpeedMps = 45.0;              // m/s (162 km/h), maximum ambient wind vector clamp [Tuned]
    inline constexpr double YawBalanceShiftMax = 0.08;           // dimensionless, safety cap on yaw-induced CoP front-balance shift [Tuned]
    inline constexpr double RelativeAirflowMinLongMps = 1.0;     // m/s, denominator floor for aerodynamic sideslip atan2 [Tuned]
}

// Named SI default constants for FAeroMap, FAeroState, and FAeroOutput (zero inline magic floats).
namespace Defaults
{
    inline constexpr double FrontBalance = 0.40;                // dimensionless, SU7 40/60 reference aero split [Real]
    inline constexpr double WheelbaseM = 3.0;                   // m, SU7Layout.Base() * 0.01 [Real]
    inline constexpr double CgFromFrontAxleM = 1.55;            // m, SU7Layout.Front * 0.01 [Real]
    inline constexpr double TrackM = 1.70;                      // m, 2 * SU7Layout.HalfTrack * 0.01 [Real]
    inline constexpr double RideHeightRefM = 0.10;              // m, legacy SU7 static aero ride height [Real]
    inline constexpr double StallRideHeightM = 0.03;            // m, legacy SU7 floor stall threshold [Estimated]
    inline constexpr double MinRideHeightM = 0.015;             // m, legacy SU7 minimum aero ride height [Estimated]
    inline constexpr double MaxRideHeightM = 0.45;              // m, maximum aero ride height clamp [Tuned]
    inline constexpr double StallDownforceFactor = 0.35;        // dimensionless, legacy stalled-floor retention [Estimated]
    inline constexpr double MinGroundEffectFactor = 0.35;       // dimensionless, minimum ground-effect multiplier [Tuned]
    inline constexpr double MaxGroundEffectFactor = 2.5;        // dimensionless, maximum ground-effect multiplier [Tuned]
    inline constexpr double SideForceMaxCoeff = 1.2;            // dimensionless, side-force coefficient ceiling [Estimated]
    inline constexpr double CoolingOpenTempC = 70.0;            // C, road-car thermostat duct opening temp [Real]
    inline constexpr double CoolingFullTempC = 120.0;           // C, road-car thermostat full-open temp [Real]
    inline constexpr double DraftingUnsetSentinel = -1.0;       // dimensionless, <= 0 falls back to symmetric loss [Tuned]
    inline constexpr double DraftingDecayM = 25.0;              // m, default wake decay length [Estimated]
    inline constexpr double DraftingMinFactor = 0.35;           // dimensionless, minimum wake drag multiplier [Tuned]
    inline constexpr double StateCoolantTempC = 90.0;           // C, default warm state coolant temp [Real]
    inline constexpr double OutputCopFromFrontM = 1.8;          // m, default SU7 center of pressure behind front axle [Real]
    inline constexpr double OutputCpBehindCgM = 0.25;           // m, default SU7 CP behind CG [Real]
}

// Compile-time POD truth table for circuit-specific FIA GT3 aero trim packages & brake cooling ducts.
struct FGt3AeroTrimRow
{
    ETourAeroTrimPackage Package;
    double CdAScale;                // dimensionless, drag area multiplier relative to Silverstone baseline
    double ClAScale;                // dimensionless, downforce area multiplier relative to Silverstone baseline
    double DeltaFrontBalance;       // dimensionless, front aero balance shift (+ = more forward)
    double DefaultBrakeDuctOpening; // dimensionless [0..1], circuit-recommended brake duct opening
    const TCHAR* Name;
};

inline constexpr FGt3AeroTrimRow FGt3AeroTrimTable[4] = {
    // [0] SilverstoneBaseline: exact 1.000 / 1.000 / 0.0 / 0.70 -> 0-ULP reference lock
    { ETourAeroTrimPackage::SilverstoneBaseline, 1.000, 1.000,  0.000, 0.70, TEXT("SilverstoneBaseline") },
    // [1] SpaMediumLow: Kemmel Straight top speed + Eau Rouge 3.1 G stability
    { ETourAeroTrimPackage::SpaMediumLow,        0.955, 0.910,  0.004, 0.65, TEXT("SpaMediumLow") },
    // [2] SuzukaHighDownforce: S-Curves / Degner / Spoon / 130R high-downforce rear stability
    { ETourAeroTrimPackage::SuzukaHighDownforce, 1.045, 1.075, -0.004, 0.55, TEXT("SuzukaHighDownforce") },
    // [3] MonzaLowDrag: 0-2 deg wing Temple of Speed package + 100% heavy-braking brake ducts
    { ETourAeroTrimPackage::MonzaLowDrag,        0.880, 0.760,  0.008, 1.00, TEXT("MonzaLowDrag") },
};

constexpr const FGt3AeroTrimRow& GetGt3AeroTrim(ETourAeroTrimPackage Trim)
{
    const int32 Idx = static_cast<int32>(Trim);
    return (Idx >= 0 && Idx < UE_ARRAY_COUNT(FGt3AeroTrimTable))
        ? FGt3AeroTrimTable[Idx]
        : FGt3AeroTrimTable[0];
}

struct FAeroMap
{
    // Calibrated baseline: at level reference ride height, zero yaw, no draft
    // and closed cooling ducts Evaluate() reproduces the production curves
    // .5*rho*CdA*v^2 and .5*rho*DownArea*v^2 with 40/60 front/rear split.
    double AirDensity = FSpec::AirDensity;   // kg/m^3
    double CdA = FSpec::CdA;                 // m^2
    double DownArea = FSpec::DownArea;       // m^2 (ClA)
    double FrontBalance = Defaults::FrontBalance; // front share of downforce at reference
    double WheelbaseM = Defaults::WheelbaseM;     // SU7Layout.Base() * .01
    double CgFromFrontAxleM = Defaults::CgFromFrontAxleM; // SU7Layout.Front * .01
    double TrackM = Defaults::TrackM;             // 2 * SU7Layout.HalfTrack * .01

    // Ride-height / ground-effect map. RideHeightSensitivity is the fractional
    // downforce change per fractional height reduction from reference.
    // When GroundEffectRefSpanM > 0 (FIA GT3 rake aero), both axles normalize
    // (Ref - Height) / GroundEffectRefSpanM so symmetric heave preserves CoP
    // while dynamic rake drives authentic FIA pitch aero balance migration.
    // When StallTransitionHighM > StallTransitionLowM, a C^1 gentle stall
    // transition spans [StallTransitionLowM, StallTransitionHighM] (14-22 mm).
    double RideHeightRefFrontM = Defaults::RideHeightRefM;
    double RideHeightRefRearM = Defaults::RideHeightRefM;
    double RideHeightSensitivity = 0.;
    double GroundEffectRefSpanM = 0.;        // m, <= 0 sentinel uses RefM (bit-identical legacy SU7)
    double StallRideHeightM = Defaults::StallRideHeightM; // below this the floor stalls and collapses
    double StallTransitionLowM = 0.;         // m, <= 0 sentinel uses legacy [MinRideHeightM, StallRideHeightM]
    double StallTransitionHighM = 0.;        // m, > StallTransitionLowM enables gentle FIA C^1 stall zone
    double MinRideHeightM = Defaults::MinRideHeightM;
    double MaxRideHeightM = Defaults::MaxRideHeightM;
    double StallDownforceFactor = Defaults::StallDownforceFactor;
    double MinGroundEffectFactor = Defaults::MinGroundEffectFactor;
    double MaxGroundEffectFactor = Defaults::MaxGroundEffectFactor;
    double RakeDragCoeffPerRad = 0.;         // dimensionless, 0 = disabled (bit-identical legacy SU7)
    double HeaveDragCoeffPerM = 0.;          // 1/m, 0 = disabled (bit-identical legacy SU7)
    // Physics 2.0 Wave 2 (Seam #2): Coupled pitch-ride-height formula eliminating dive double-counting
    // and smooth rear diffuser washout when front splitter stalls (< 22 mm). Both disabled on SU7/Production (0 ULP).
    bool bCoupledPitchRideHeight = false;
    double SplitterStallDiffuserWashout = 0.; // dimensionless, 0 = disabled (0.10 on FIA GT3 maps)

    // Attitude sensitivity. Pitch: nose-up unloads the front and loads the rear
    // with factor 1 - k*pitch / 1 + k*pitch. Roll: right side down shifts
    // downforce onto the right side with RollSensitivity*roll of total.
    double PitchSensitivity = 0.;
    double PitchTotalSensitivity = 0.;
    double RollSensitivity = 0.;
    double RollTotalLoss = 0.;
    double YawDrag = 0.;
    double YawDownforceLoss = 0.;
    // Physics 1.4 Pillar 1B: Per-car yaw-induced front aero balance migration (1/rad,
    // applied as YawFrontBalanceShiftPerRad * |YawRad|; negative shifts CoP rearward for
    // natural high-speed yaw stability; 0.0 on SU7 EV / Production / GTRoadCar -> 0-ULP).
    double YawFrontBalanceShiftPerRad = 0.;
    double SideArea = 0.;
    double SideForceCoeff = 0.;
    double SideForceMaxCoeff = Defaults::SideForceMaxCoeff;
    double YawRateDampingCoeff = 0.; // dimensionless C_nr, Mz_damp = -Q*SideArea*C_nr*L^2*(r/V_ref)

    // Cooling drag: extra drag proportional to dynamic pressure and duct opening.
    double CoolingDragCdA = 0.;
    double CoolingOpenTempC = Defaults::CoolingOpenTempC;
    double CoolingFullTempC = Defaults::CoolingFullTempC;
    // Physics 1.3 Pillar 1: FIA GT3 circuit trim & fixed mechanical brake cooling duct metadata.
    ETourAeroTrimPackage AeroTrimPackage = ETourAeroTrimPackage::SilverstoneBaseline;
    double BrakeDuctOpening = BrakeDuctReferenceOpening;
    bool bFixedCoolingDuct = false;

    // Drafting wake parameters.
    double DraftingStrength = 0.;
    double DraftingDownforceLoss = 0.;
    double DraftingFrontDownforceLoss = Defaults::DraftingUnsetSentinel; // <= 0 sentinel falls back to DraftingDownforceLoss
    double DraftingRearDownforceLoss = Defaults::DraftingUnsetSentinel;  // <= 0 sentinel falls back to DraftingDownforceLoss
    double DraftingDecayM = Defaults::DraftingDecayM; // m, characteristic longitudinal wake decay length
    double DraftingTaperStartM = 0.;         // m, C^1 cosine taper start (used when DraftingMaxRangeM > 0)
    double DraftingMaxRangeM = 0.;           // m, hard zero-wake cutoff (<= 0 disables cutoff)
    double DraftingMinFactor = Defaults::DraftingMinFactor;

    // Straight-line total CdA including fixed brake cooling duct drag when active.
    double EffectiveStraightCdA() const
    {
        return bFixedCoolingDuct ? (CdA + FMath::Max(0., CoolingDragCdA)) : CdA;
    }

    // Production-compatible calibrated map: exactly the scalar drag and
    // downforce curves, 40/60 split, no attitude/cooling/draft sensitivity.
    static FAeroMap Production();
    // Rich GT road-car map (SU7 Ultra): untouched 100% bit-identical baseline.
    static FAeroMap GTRoadCar();
    // Fixed-wing FIA GT3 race car map (Lamborghini Huracan GT3 EVO2, 58/74 mm rake).
    static FAeroMap GT3Race();
    // Per-vehicle aero map dispatch via table-driven constexpr POD registry,
    // optionally applying a circuit-specific FIA GT3 aero trim package and coupled
    // brake cooling duct opening (< 0 uses the trim package's default duct opening).
    static FAeroMap ForVehicle(const TourUltra::FVehicleProfile& Profile,
                               ETourAeroTrimPackage Trim = ETourAeroTrimPackage::SilverstoneBaseline,
                               double BrakeDuctOpening = BrakeDuctDefaultOpeningSentinel);
};

// Single source of truth for static FIA GT3 (or legacy SU7) front/rear aero reference ride heights.
void GetStaticRideHeightsM(ETourVehicleId Id, double& OutFrontM, double& OutRearM);

struct FAeroState
{
    double SpeedMps = 0.;
    double RideHeightFrontM = Defaults::RideHeightRefM;
    double RideHeightRearM = Defaults::RideHeightRefM;
    double PitchRad = 0.;    // nose-up positive
    double RollRad = 0.;     // right-side-down positive
    double YawRad = 0.;      // sideslip to the right positive
    double YawRateRadS = 0.; // chassis yaw rate (+ = turning right, rad/s)
    double DraftFactor = 0.; // 0 free air .. 1 full tow
    double CoolantTempC = Defaults::StateCoolantTempC;
    // Physics 1.4 Pillar 1B: Optional air-density override (kg/m^3); <= 0 uses Map.AirDensity (0-ULP).
    double AirDensityOverrideKgM3 = 0.;
    // Physics 1.6 Wave 1A: Optional collision-damage aero multipliers (default 1.0 -> exact 0-ULP bypass).
    double DamageFrontDownforceScale = 1.;
    double DamageRearDownforceScale = 1.;
    double DamageDragScale = 1.;
};

// Physics 1.4 Pillar 1B: Atmospheric air-density & ambient world-frame wind vector environment.
// Sea-level ISA standard (AirDensityKgM3 = 1.225, WindWorldMps = 0) yields 0-ULP default parity.
struct FAeroEnvironment
{
    double AirDensityKgM3 = FSpec::AirDensity;  // kg/m^3, ambient air density (1.225 at ISA sea level 15 C)
    FVector WindWorldMps = FVector::ZeroVector; // m/s, world-frame ambient wind velocity (air blowing toward +WindWorldMps)
    double AltitudeM = 0.;                      // m, circuit elevation metadata
    double AmbientTempC = AtmosphereConstants::SeaLevelTempC; // C, ambient air temperature metadata

    bool IsStandardStillAir() const
    {
        return AirDensityKgM3 == FSpec::AirDensity
            && WindWorldMps.X == 0. && WindWorldMps.Y == 0. && WindWorldMps.Z == 0.;
    }

    static FAeroEnvironment SeaLevelStandard() { return FAeroEnvironment{}; }
    static FAeroEnvironment FromAltitudeAndTemp(double InAltitudeM, double InAmbientTempC,
        const FVector& InWindWorldMps = FVector::ZeroVector);
};

// Result of synthesizing vehicle world velocity against an ambient world wind vector.
struct FRelativeAirflow
{
    double AirSpeedMps = 0.;             // m/s, |BodyVel - WindWorld|
    double YawRad = 0.;                  // rad, aerodynamic sideslip angle (+Y rightward)
    double LongitudinalAirSpeedMps = 0.; // m/s, body +X component of relative air velocity
    double LateralAirSpeedMps = 0.;      // m/s, body +Y component of relative air velocity
};

// Exact ISA barometric dry-air density rho(AltitudeM, AmbientTempC) in kg/m^3.
// Sea-level 0 m / 15 C returns 1.2250 kg/m^3; Spa 430 m / 16 C ~ 1.1598 kg/m^3; Monza 180 m / 26 C ~ 1.1550 kg/m^3.
double ComputeIsaAirDensityKgM3(double AltitudeM, double AmbientTempC);

// Shared pure-SI SSOT resolving FTrackEnvironment (AltitudeM, AmbientTempC, AirDensityKgM3)
// identically for Car 0 (TourModeDrive) and AI participant cars (TourModeRace).
inline TourPhysics::FTrackEnvironment ResolveTrackEnvironment(
    double AltitudeM,
    double WeatherAmbientTempC,
    bool bHasWeatherAmbient,
    bool bUseGt3IsaDensity)
{
    TourPhysics::FTrackEnvironment Env;
    Env.AltitudeM = FMath::IsFinite(AltitudeM)
        ? FMath::Clamp(AltitudeM, AtmosphereConstants::MinAltitudeM, AtmosphereConstants::MaxAltitudeM)
        : 0.0;
    Env.AmbientTempC = TourPhysics::FTrackEnvironment::DefaultDryAmbientTempC;
    if (bHasWeatherAmbient && FMath::IsFinite(WeatherAmbientTempC)
        && WeatherAmbientTempC > AtmosphereConstants::MinAmbientTempC
        && WeatherAmbientTempC < AtmosphereConstants::MaxAmbientTempC)
    {
        Env.AmbientTempC = WeatherAmbientTempC;
    }
    Env.AirDensityKgM3 = bUseGt3IsaDensity
        ? ComputeIsaAirDensityKgM3(Env.AltitudeM, Env.AmbientTempC)
        : FSpec::AirDensity;
    return Env;
}

// Computes vehicle airspeed and aerodynamic sideslip angle relative to an ambient wind vector.
// When WindWorldMps is zero, recovers body-frame speed and sideslip identically.
FRelativeAirflow ComputeRelativeAirflow(const FVector& BodyVelWorldMps,
    const FVector& ForwardAxis, const FVector& RightAxis,
    const FVector& WindWorldMps);

struct FAeroOutput
{
    double DragN = 0.;          // total drag incl. rake, yaw, cooling and draft
    double BaseDragN = 0.;      // free-air straight drag at static reference ride height
    double RakeDragN = 0.;      // dynamic rake & ride-height induced drag increment
    double YawDragN = 0.;       // yaw-induced increment
    double CoolingDragN = 0.;   // duct opening drag
    double DownforceN = 0.;     // total downforce
    double FrontDownN = 0.;     // front axle share
    double RearDownN = 0.;      // rear axle share
    double LeftDownN = 0.;      // left side share
    double RightDownN = 0.;     // right side share
    double FrontLeftDownN = 0., FrontRightDownN = 0.;
    double RearLeftDownN = 0., RearRightDownN = 0.;
    double CopFromFrontM = Defaults::OutputCopFromFrontM; // center of pressure behind the front axle
    double CpBehindCgM = Defaults::OutputCpBehindCgM;     // positive = CP behind CG
    double FrontBalanceEff = Defaults::FrontBalance;
    double SideForceN = 0.;     // body +Y side force (opposes sideslip)
    double YawMomentNm = 0.;    // positive = right-turn yaw moment
    double PitchMomentNm = 0.;  // positive = nose-up moment from downforce
    double RollMomentNm = 0.;   // positive = right-side-down moment
    double RideHeightFactorFront = 1., RideHeightFactorRear = 1.;
    double PitchFactorFront = 1., PitchFactorRear = 1.;
    double DiffuserWashoutFactor = 1.;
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

// Deterministic evaluation with explicit atmospheric environment (air density + optional
// world-frame wind relative to vehicle heading). Standard still air is 0-ULP identical.
FAeroOutput EvaluateWithEnvironment(const FAeroState& State, const FAeroMap& Map,
    const FAeroEnvironment& Env,
    const FVector& BodyVelWorldMps = FVector::ZeroVector,
    const FVector& ForwardAxis = FVector::ForwardVector,
    const FVector& RightAxis = FVector::RightVector,
    bool bApplyWindFromBodyVel = false);

// Ground-effect downforce factor for one end of the car using the analytic
// sensitivity with a bounded gentle stall transition.
double RideHeightFactor(double HeightM, double RefM, const FAeroMap& Map, bool bFront,
                        bool* bStalled = nullptr);

// Normalized wake strength in [0,1] at a following distance GapM.
double DraftStrengthAtGap(double GapM, double SpeedMps, const FAeroMap& Map);

// Lateral slipstream wake half-width (m) at bumper-to-bumper gap GapM (m).
double WakeHalfWidthM(double GapM, double LeadWidthM);

// Scalar shortcuts that mirror the production compatibility path exactly.
double DragAtSpeed(double SpeedMps, const FAeroMap& Map = FAeroMap::Production());
double DownforceAtSpeed(double SpeedMps, const FAeroMap& Map = FAeroMap::Production());

// Reference state at a speed for the given map (level, zero attitude, free air).
FAeroState LevelState(double SpeedMps, const FAeroMap& Map);
}
