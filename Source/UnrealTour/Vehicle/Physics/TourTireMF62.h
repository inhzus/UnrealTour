#pragma once

#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"

// Step 13 Part 1: Pure SI Pacejka Magic Formula 6.2 (MF6.2) core tire force,
// load-dependent alpha_peak(F_z), negative-camber outer-wheel grip gain,
// true MF6.2 pneumatic trail sign reversal (steering lightening past limit),
// combined-slip cosine weighting, and 3-zone + flash-surface + brake-radiant
// rim-heat thermal model calibrated to Huracan GT3 EVO2 Pirelli P Zero DHE slicks.
//
// Zero UObject/world dependencies; zero heap allocations; deterministic across
// 30/60/120/240/960 Hz.
//
// Coordinate & Sign Convention (matches TourTire.cpp & TourSteering.cpp):
//   - SlipRatio (Kappa): + = wheel spin faster than road -> Fx > 0; - = braking -> Fx < 0.
//   - SlipAngle (Alpha, rad): + = contact patch sliding toward +Y (right) -> Fy < 0;
//                             turning RIGHT has Alpha < 0 -> Fy > 0.
//   - CamberRad (Gamma, rad): + = wheel top leaning toward +Y (right).
//     On a RIGHT turn (Alpha < 0, Fy > 0), the outer (left) wheel with negative
//     camber leans INWARD toward +Y (Gamma > 0), so (-sign(Alpha) * Gamma) > 0
//     gives outer-wheel camber grip gain and +Fy camber thrust symmetrically on
//     both left and right turns.
//   - AlignTorqueNm (Mz): Mz = PneumaticTrailM * Fy + ResidualTorqueNm.
//     Below peak slip, PneumaticTrailM > 0 (self-aligning moment matches TourTire.cpp).
//     Past ~1.1-1.2x alpha_peak, PneumaticTrailM crosses 0 and turns NEGATIVE,
//     causing Mz to peak before Fy and lighten the steering wheel at understeer.
namespace TourTireMF62
{
    namespace Constants
    {
        // --- Huracan GT3 EVO2 / Pirelli P Zero DHE Reference Geometry & Loads ---
        // [Real] Pirelli P Zero DHE 305/645-18 front slick design nominal load ref (matches UltraDrive::Gt3FrontLoadRefN).
        inline constexpr double Gt3FrontNominalLoadN = 2915.0; // N, [Real]
        // [Real] Pirelli P Zero DHE 325/705-18 rear slick design nominal load ref (matches UltraDrive::Gt3RearLoadRefN).
        inline constexpr double Gt3RearNominalLoadN = 3725.0; // N, [Real]
        // [Real] Pirelli P Zero DHE 305/645-18 front slick unloaded rolling radius.
        inline constexpr double Gt3FrontRadiusM = 0.340; // m, [Real]
        // [Real] Pirelli P Zero DHE 325/705-18 rear slick unloaded rolling radius.
        inline constexpr double Gt3RearRadiusM = 0.352; // m, [Real]
        // [Real] Pirelli P Zero DHE 305/645-18 front sidewall height (645/2 - 18*25.4/2 = 93.9 mm).
        inline constexpr double Gt3FrontSidewallHeightM = 0.0939; // m, [Real]
        // [Real] Pirelli P Zero DHE 325/705-18 rear sidewall height (705/2 - 18*25.4/2 = 123.9 mm, +32% taller than front).
        inline constexpr double Gt3RearSidewallHeightM = 0.1239; // m, [Real]
        // [Real] Pirelli P Zero DHE FIA GT3 target hot running inflation pressure (1.86 bar / 27.0 psi, matches UltraDrive::Gt3PressureOptimalKPa).
        inline constexpr double Gt3NominalPressureKPa = 186.0; // kPa, [Real]
        // [Real] Pirelli P Zero DHE typical cold fill pressure at 25 C ambient (1.55 bar).
        inline constexpr double Gt3ColdPressureKPa = 155.0; // kPa, [Real]

        // --- Physics 1.1 Pillar A: High-Load MF6.2 Lateral Curvature Ey Smooth Cap ---
        // [Real/Tuned] C1 hyperbolic-tangent upper ceiling on lateral curvature E_y (prevents Pacejka E_y -> +1.0 peak-slip singularity at 6-8 kN aero/braking loads).
        inline constexpr double MaxHighLoadCurvatureEy = 0.25; // dimensionless, [Real/Tuned]

        // --- Physics 1.1 Pillar A: Pacejka Ch. 7 Load/Pressure/Sidewall Relaxation Length Constants ---
        inline constexpr double RelaxLatFrontBaseM = 0.220;             // m, [Real/Estimated] DHE front (93.9 mm sidewall) nominal lateral relaxation length
        inline constexpr double RelaxLatRearBaseM = 0.280;              // m, [Real/Estimated] DHE rear (123.9 mm sidewall) nominal lateral relaxation length
        inline constexpr double WhbRelaxLatTreadBlockOffsetM = 0.090;   // m, [Real/Estimated] WHB 6.5 mm full-wet tread block shear compliance lateral offset (0.310 m F / 0.370 m R)
        inline constexpr double RelaxLatLoadExponent = 0.45;            // dimensionless, [Real/Estimated] Pacejka Ch. 7 lateral relaxation load exponent p_sigmaF
        inline constexpr double RelaxLatPressureSlope = -0.65;          // dimensionless, [Real/Estimated] Pacejka Ch. 7 lateral relaxation pressure slope p_sigmaP
        inline constexpr double RelaxLoadRatioMin = 0.20;               // dimensionless, [Tuned] lower clamp on normalized vertical load F_z / F_z0
        inline constexpr double RelaxLoadRatioMax = 2.80;               // dimensionless, [Tuned] upper clamp on normalized vertical load F_z / F_z0
        inline constexpr double RelaxMaxAbsDpi = 0.35;                  // dimensionless, [Tuned] symmetric clamp on normalized inflation pressure deviation dp_i
        inline constexpr double RelaxMinSidewallHeightM = 0.060;        // m, [Tuned] lower physical clamp on sidewall section height
        inline constexpr double RelaxMaxSidewallHeightM = 0.180;        // m, [Tuned] upper physical clamp on sidewall section height
        inline constexpr double RelaxLatMinM = 0.100;                   // m, [Tuned] lower lateral relaxation clamp (guarantees dt_960/tau < 1 at 306 km/h)
        inline constexpr double RelaxLatMaxM = 0.650;                   // m, [Tuned] upper lateral relaxation clamp under extreme high-load wet conditions
        inline constexpr double RelaxLongDheBaseM = 0.030;              // m, [Real/Estimated] DHE dry slick nominal longitudinal relaxation length
        inline constexpr double RelaxLongWhbBaseM = 0.045;              // m, [Real/Estimated] WHB full-wet nominal longitudinal relaxation length
        inline constexpr double RelaxLongLoadExponent = 0.30;           // dimensionless, [Real/Estimated] longitudinal relaxation load power-law exponent
        inline constexpr double RelaxLongPressureSlope = -0.40;         // dimensionless, [Real/Estimated] longitudinal relaxation inflation pressure slope
        inline constexpr double RelaxLongMinM = 0.018;                  // m, [Tuned] lower clamp on longitudinal relaxation length
        inline constexpr double RelaxLongMaxM = 0.090;                  // m, [Tuned] upper clamp on longitudinal relaxation length

        // --- MF6.2 Pure Longitudinal Coefficients (Pirelli DHE GT3 Slick) ---
        // [Real] Nominal longitudinal peak mu_x at F_z0 (aligned with Step 10 Pirelli DHE 1.58 lateral envelope).
        inline constexpr double PDx1 = 1.56; // dimensionless
        // [Real] Longitudinal load sensitivity d(mu_x)/d(df_z): higher vertical load reduces mu_x.
        inline constexpr double PDx2 = -0.15; // dimensionless
        // [Real/Estimated] Longitudinal grip reduction from camber inclination squared (rad^-2; steel-belted FIA GT3 radial slick at -2.8..-3.4 deg static camber, keeping 200->0 km/h braking cleanly inside FIA 95-108 m band with dynamic longitudinal relaxation).
        inline constexpr double PDx3 = 1.25; // rad^-2, [Real/Estimated]
        // [Real] Pacejka MF6.2 racing slick longitudinal shape factor C_x (~83-85% slide plateau).
        inline constexpr double PCx1 = 1.62; // dimensionless
        // [Real/Estimated] Normalized longitudinal slip stiffness K_xkappa / F_z at F_z0
        // (FIA GT3 slick ~35; peaks near kappa ~0.10 matching Bosch M5 ABS 7.1% target with <=50 ms crisp rise).
        inline constexpr double PKx1 = 35.0; // dimensionless
        // [Estimated] Linear variation of longitudinal slip stiffness with df_z.
        inline constexpr double PKx2 = -2.0; // dimensionless
        // [Estimated] Exponential load saturation exponent on K_xkappa.
        inline constexpr double PKx3 = -0.10; // dimensionless
        // [Estimated] Longitudinal curvature factor E_x at F_z0.
        inline constexpr double PEx1 = -0.25; // dimensionless
        // [Estimated] Linear load dependence of longitudinal curvature E_x.
        inline constexpr double PEx2 = -0.08; // dimensionless
        // [Estimated] Pressure sensitivity of longitudinal slip stiffness (dimensionless).
        inline constexpr double PPx1 = 0.18; // dimensionless
        // [Real/Estimated] Quadratic pressure sensitivity of longitudinal peak mu_x around 186 kPa optimum:
        // +0.30 bar over-inflation (dp_i = +0.1613) loses ~3.4% peak longitudinal grip (FIA Pirelli DHE band).
        inline constexpr double PPx4 = -1.30; // dimensionless

        // --- MF6.2 Pure Lateral Coefficients (Pirelli DHE GT3 Slick) ---
        // [Real] Step 10 Pirelli P Zero DHE nominal lateral peak friction coefficient at F_z0, gamma=0.
        inline constexpr double PDy1 = 1.58; // dimensionless
        // [Real] Lateral load sensitivity d(mu_y)/d(df_z): aligned to TourBrakeGrip::PirelliDheLoadSlope (0.104); monotonically lowers mu_y as F_z rises.
        inline constexpr double PDy2 = -0.104; // dimensionless, [Real]
        // [Real/Estimated] Outer-wheel inward negative-camber peak-grip gain slope (rad^-1); +3.2% peak mu gain at 3 deg inward.
        inline constexpr double PDy3GainPerRad = 0.72; // rad^-1, [Real/Estimated]
        // [Real/Estimated] Quadratic camber rollover grip loss beyond optimal negative camber (rad^-2; calibrated for unified -2.8..-3.4 deg SSOT camber).
        inline constexpr double PDy3LossPerRad2 = 2.0; // rad^-2, [Real/Estimated]
        // [Tuned] Smooth transition slip angle width (rad, ~1.72 deg) for C-infinity camber gain sign.
        inline constexpr double CamberGainSmoothAlphaRad = 0.030; // rad
        // [Real] Pacejka MF6.2 FIA GT3 racing slick lateral shape factor C_y (crisp post-peak breakaway past ~7.0 deg matching Pirelli DHE).
        inline constexpr double PCy1 = 1.58; // dimensionless
        // [Real/Estimated] Front 305/645-18 low-profile (93.9 mm sidewall) cornering stiffness scale P_Ky1
        // matched to PKy2 = 3.30 via PKy1_new = PKy1_old * sin(2*atan(1/6.65)) / sin(2*atan(1/3.30))
        // for zero nominal-load alpha_peak(F_z0) drift (6.93 deg dry / 5.53 deg wet-film) with C1 Ey <= 0.25.
        inline constexpr double PKy1 = 55.63; // rad^-1, [Real/Estimated]
        // [Real/Estimated] Front 305/645-18 carcass cornering stiffness saturation load ratio (transfers high-load alpha_peak migration from Ey singularity to physical belt saturation while preserving linear turn-in).
        inline constexpr double PKy2 = 3.30; // dimensionless, [Real/Estimated]
        // [Real/Estimated] Rear 325/705-18 taller-sidewall (123.9 mm) cornering stiffness scale matched to Gt3RearPKy2 = 4.10.
        inline constexpr double Gt3RearPKy1 = 70.70; // rad^-1, [Real/Estimated]
        // [Real/Estimated] Rear 325/705-18 taller-sidewall cornering stiffness saturation load ratio.
        inline constexpr double Gt3RearPKy2 = 4.10; // dimensionless, [Real/Estimated]
        // [Estimated] Rear 325/705-18 load dependence of lateral curvature E_y.
        inline constexpr double Gt3RearPEy2 = 0.44; // dimensionless, [Estimated]
        // [Estimated] Mild cornering stiffness reduction with camber magnitude (rad^-1).
        inline constexpr double PKy3 = 0.45; // rad^-1, [Estimated]
        // [Real] Pacejka MF6.2 standard sin(2 * atan(...)) cornering stiffness shape exponent.
        inline constexpr double PKy4 = 2.0; // dimensionless, [Real]
        // [Estimated] Camber-squared influence on cornering stiffness saturation load.
        inline constexpr double PKy5 = 1.2; // rad^-2, [Estimated]
        // [Real] Radial steel-belted slick camber thrust stiffness K_ygamma / F_z at F_z0 (rad^-1, ~0.54*F_z*gamma for unified -2.8..-3.4 deg FIA GT3 camber).
        inline constexpr double PKy6 = 0.54; // rad^-1, [Real]
        // [Estimated] Load dependence of camber thrust stiffness.
        inline constexpr double PKy7 = -0.06; // rad^-1
        // [Real] Lateral curvature factor E_y at F_z0 (crisp GT3 slick mid-slip build & controlled post-peak breakaway).
        inline constexpr double PEy1 = -0.08; // dimensionless
        // [Real] Front 305/645-18 load dependence of lateral curvature factor E_y (drives realistic alpha_peak(F_z) migration under aero load).
        inline constexpr double PEy2 = 0.60; // dimensionless
        // [Estimated] Pressure sensitivity of cornering stiffness K_yalpha.
        inline constexpr double PPy1 = 0.22; // dimensionless
        // [Real/Estimated] Quadratic pressure sensitivity of peak lateral mu_y around 186 kPa optimum:
        // +0.30 bar over-inflation (dp_i = +0.1613) loses ~3.8% peak lateral grip (matches FIA Pirelli DHE 3-5% sensitivity).
        inline constexpr double PPy4 = -1.45; // dimensionless

        // --- MF6.2 Combined-Slip Cosine Weighting Coefficients ---
        // [Estimated] Longitudinal reduction slope under lateral slip (rad^-1).
        inline constexpr double RBx1 = 11.5; // rad^-1
        // [Estimated] Kappa modulation of longitudinal combined-slip slope.
        inline constexpr double RBx2 = 8.5; // dimensionless
        // [Real] MF6.2 longitudinal cosine weighting shape factor.
        inline constexpr double RCx1 = 1.02; // dimensionless
        // [Estimated] Lateral reduction slope under longitudinal slip (dimensionless; retains friction-ellipse grip on light throttle, collapses under lockup).
        inline constexpr double RBy1 = 6.0; // dimensionless
        // [Estimated] Alpha modulation of lateral combined-slip slope (rad^-1).
        inline constexpr double RBy2 = 5.5; // rad^-1
        // [Real] MF6.2 lateral cosine weighting shape factor.
        inline constexpr double RCy1 = 1.06; // dimensionless

        // --- MF6.2 Pneumatic Trail & Residual Aligning Torque Coefficients ---
        // [Real] Zero-slip pneumatic trail fraction of tire radius (0.1324 * 0.340 m = 45.0 mm at F_z0).
        inline constexpr double QDz1 = 0.132352941; // dimensionless
        // [Real] Load taper on normalized trail (contact patch grows sublinearly with F_z).
        inline constexpr double QDz2 = -0.025; // dimensionless
        // [Estimated] Camber magnitude reduction of zero-slip pneumatic trail (rad^-1).
        inline constexpr double QDz3 = 0.35; // rad^-1
        // [Estimated] Camber residual aligning torque coefficient (dimensionless).
        inline constexpr double QDz8 = 0.12; // rad^-1
        // [Estimated] Load variation of camber residual aligning torque.
        inline constexpr double QDz9 = -0.02; // rad^-1
        // [Estimated] Pressure influence on pneumatic trail (higher pressure shortens patch slightly).
        inline constexpr double QPz1 = -0.18; // dimensionless
        // [Real] Pneumatic trail stiffness factor B_t at F_z0 (rad^-1): causes M_z to peak before F_y
        // and t_p to cross zero at ~1.09x alpha_peak, turning negative past 1.2x alpha_peak.
        inline constexpr double QBz1 = 15.5; // rad^-1
        // [Real] Linear load dependence of B_t so trail zero-crossing tracks load-shifted alpha_peak(F_z).
        inline constexpr double QBz2 = -3.5; // rad^-1
        // [Estimated] Quadratic load stabilization of B_t at high aero loads.
        inline constexpr double QBz3 = 0.35; // rad^-1
        // [Real] Pacejka MF6.2 trail shape factor C_t > 1.0 enabling physical sign reversal past peak slip.
        inline constexpr double QCz1 = 1.30; // dimensionless
        // [Estimated] Trail curvature factor E_t.
        inline constexpr double QEz1 = -0.50; // dimensionless
        // [Estimated] Residual torque decay slope B_r base (rad^-1).
        inline constexpr double QBz9 = 12.0; // rad^-1
        // [Estimated] Residual torque coupling to B_y * C_y.
        inline constexpr double QBz10 = 0.35; // dimensionless

        // --- Numerical Guards & Safety Bounds ---
        // [Tuned] Lower bound on normalized load increment df_z = (F_z - F_z0)/F_z0.
        inline constexpr double MinDfz = -0.95; // dimensionless
        // [Tuned] Upper bound on df_z (~4.5x nominal load under extreme aero + FIA kerb strikes).
        inline constexpr double MaxDfz = 3.50; // dimensionless
        // [Tuned] Symmetric clamp on normalized inflation pressure deviation dp_i = (p - p_0)/p_0.
        inline constexpr double MaxAbsDpi = 0.50; // dimensionless
        // [Tuned] Maximum evaluated surface/thermal friction multiplier lambda_mu.
        inline constexpr double MaxSurfaceMuScale = 2.0; // dimensionless
        // [Real/Estimated] Low-mu off-asphalt/wet surface shear compliance exponent on K_yalpha, K_xkappa, and K_ygamma
        // (exact 1.0 on dry optimal asphalt; scales slip & camber stiffness with min(1, surface_mu)^exp on grass/wet/kerb
        // so loose surfaces do not exhibit dry-slick belt stiffness or phantom unscaled camber thrust).
        inline constexpr double LowMuSurfaceStiffExponent = 1.0; // dimensionless
        // [Real/Calibrated] Water-film lubrication stiffness exponent (Wave 1B):
        // when water film lubricates the contact patch (WetFilmBlend -> 1), D_y drops faster than K_yalpha
        // (min(1, surface_mu)^0.68), narrowing dry-slick peak slip angle from 6.9 deg -> 4.5-5.5 deg
        // for crisp wet breakaway feel. Strictly inactive (0 ops) when WetFilmBlend == 0 (dry bit-identical).
        inline constexpr double WetFilmStiffExponent = 0.68; // dimensionless
        // [Real] Water/rain temperature depression below ambient air temperature (C): T_water = T_air - 3 C.
        inline constexpr double DefaultWaterTempOffsetC = 3.0; // C

        // --- Pirelli P Zero WHB FIA GT3 Full-Wet MF6.2 & 3-Zone Thermal Constants (Wave 1B) ---
        // [Real] Pirelli GTWC WHB dry peak lateral friction (~20% below DHE 1.58 due to 32% void tread blocks).
        inline constexpr double WhbPDy1 = 1.26; // dimensionless
        // [Real] Pirelli GTWC WHB dry peak longitudinal friction (aligned with WhbPDy1).
        inline constexpr double WhbPDx1 = 1.24; // dimensionless
        // [Real] Pirelli GTWC WHB wet-film friction on 0.5 mm wet asphalt (1.12-1.18 real band).
        inline constexpr double WhbWetFilmMu = 1.14; // dimensionless
        // [Real] Pacejka Ch.4: 6.5 mm full-wet tread block shear compliance lowers K_yalpha to 0.72x dry slick (alpha_peak ~9.2 deg).
        inline constexpr double WhbCorneringStiffScale = 0.72; // dimensionless
        // [Real/Estimated] Full-wet tread block shear compliance lowers K_xkappa to 0.78x dry slick.
        inline constexpr double WhbLongStiffScale = 0.78; // dimensionless
        // [Real/Estimated] Full-wet lateral/longitudinal shape factors for progressive wet-block breakaway.
        inline constexpr double WhbPCy1 = 1.48; // dimensionless, [Real/Estimated]
        inline constexpr double WhbPCx1 = 1.50; // dimensionless, [Real/Estimated]
        // [Real] Pirelli GTWC bulletin: WHB runs +0.10 bar hotter/higher target pressure (196 kPa / 28.4 psi) to hold grooves open.
        inline constexpr double WhbNominalPressureKPa = 196.0; // kPa, [Real]
        // [Real] Pirelli WHB cold fill pressure at 25 C ambient (166 kPa -> ~196 kPa at 60 C window).
        inline constexpr double WhbColdPressureKPa = 166.0; // kPa, [Real]
        // [Real] Pirelli WHB official working tread window [45, 75] C (peak 60 C; >85 C overheat, >100 C blistering).
        inline constexpr double WhbOptimalLowC = 45.0; // C, [Real]
        inline constexpr double WhbOptimalHighC = 75.0; // C, [Real]
        inline constexpr double WhbPeakTempC = 60.0; // C, [Real]
        inline constexpr double WhbColdTempC = 10.0; // C, [Real]
        inline constexpr double WhbHotTempC = 115.0; // C, [Real]
        // [Real/Estimated] High-silica soft WHB cold retention (0.86) and severe dry-line overheat loss (0.68 at 115 C).
        inline constexpr double WhbColdGrip = 0.86; // dimensionless, [Real/Estimated]
        inline constexpr double WhbHotGrip = 0.68; // dimensionless, [Real/Estimated]
        // [Real/Estimated] WHB flash skin blistering onset on dry line (92 -> 122 C).
        inline constexpr double WhbFlashOverheatOnsetC = 92.0; // C, [Real/Estimated]
        inline constexpr double WhbFlashOverheatSpanC = 30.0; // C, [Real/Estimated]
        inline constexpr double WhbFlashOverheatMaxLoss = 0.28; // dimensionless, [Real/Estimated]
        // [Real/Estimated] WHB wet formation-lap grid start temperatures (C).
        inline constexpr double WhbWarmGridTempC = 55.0; // C, [Real/Estimated]
        inline constexpr double WhbWarmGridGasRimTempC = 52.0; // C, [Real/Estimated]
        // [Real] WHB dry-line overheating wear acceleration (>85 C -> WearRatePerMJ x 2.5).
        inline constexpr double WhbOverheatWearTempC = 85.0; // C, [Real]
        inline constexpr double WhbOverheatWearMult = 2.5; // dimensionless, [Real]
        // [Real] WHB rolling resistance coefficient (+31% hysteresis vs 0.013 slick).
        inline constexpr double WhbRollingCrr = 0.017; // dimensionless, [Real]
        // [Real/Estimated] WHB taller 6.5 mm block hysteresis heating, 32% void-ratio reduced tread mass,
        // & water-channel evaporative cooling: stabilizes WHB at 50-75 C in 1.0 mm wet, climbs >92 C within
        // 120 s on a <0.08 mm dry line, and delivers >2.5x faster cooling when moving off-line onto 0.8 mm water.
        // Energy conservation strictly respected: FlashSlip + CarcassSlip <= 1.0, RollTread + RollCarcass <= 1.0.
        inline constexpr double WhbZoneTreadHeatCapacityJPerK = 800.0; // J/K per zone, [Real/Estimated] (~27% less tread mass from 32% void grooves)
        inline constexpr double WhbCarcassHeatCapacityJPerK = 3200.0; // J/K, [Real/Estimated] wet carcass thermal mass
        inline constexpr double WhbFlashSlipHeatFraction = 0.72; // dimensionless, [Real/Estimated] soft 6.5 mm block shear heating
        inline constexpr double WhbCarcassSlipHeatFraction = 0.18; // dimensionless, [Real/Estimated] deep-tread carcass shear share
        inline constexpr double WhbRollingHysteresisTreadFraction = 0.60; // dimensionless, [Real/Estimated] high-hysteresis wet tread
        inline constexpr double WhbRollingHysteresisCarcassFraction = 0.35; // dimensionless, [Real/Estimated] wet carcass hysteresis
        inline constexpr double WhbCoolBaseZoneWPerK = 1.8; // W/K per zone, [Real/Estimated] deep grooves trap boundary air on dry line
        inline constexpr double WhbCoolSpeedZoneWPerKPerMps = 0.08; // W/(K*m/s) per zone, [Real/Estimated]
        inline constexpr double WhbRoadConductionZoneWPerK = 4.0; // W/K per zone, [Real/Estimated] 32% void ratio reduces dry contact area
        inline constexpr double WhbCarcassCoolBaseWPerK = 5.0; // W/K, [Real/Estimated] thick 6.5 mm tread insulates carcass
        inline constexpr double WhbCarcassCoolSpeedWPerKPerMps = 0.16; // W/(K*m/s), [Real/Estimated]
        inline constexpr double WhbWetEvapCoolBaseZoneWPerK = 7.0; // W/K per zone, [Real/Estimated] groove water-channel cooling
        inline constexpr double WhbWetEvapCoolSpeedZoneWPerKPerMps = 1.40; // W/(K*m/s) per zone, [Real/Estimated]
        // [Real/Estimated] Physically signed viscoelastic rubber thermal modulus curve on K_yalpha & K_xkappa
        // (decoupled from surface compliance): cold slick rubber is stiffer (+9.5% at 40 C -> narrower, snappier
        // breakaway alpha_peak), neutral 1.0 inside the 82-100 C working window, and softer/mushier when overheated
        // (-14.8% at 135 C, -22.0% at 145 C).
        inline constexpr double ThermalModulusOptLowC = 82.0;        // C, [Real/Estimated] lower bound of neutral 1.0 modulus window
        inline constexpr double ThermalModulusOptHighC = 100.0;      // C, [Real/Estimated] upper bound of neutral 1.0 modulus window (matches Gt3OptimalHighC)
        inline constexpr double ThermalModulusColdRefC = 20.0;       // C, [Real/Estimated] cold rubber modulus peak reference temperature
        inline constexpr double ThermalModulusHotRefC = 145.0;       // C, [Real/Estimated] severe overheat modulus softening floor temperature
        inline constexpr double ThermalModulusColdMaxScale = 1.14;   // dimensionless, [Real/Estimated] +14% modulus stiffness at 20 C (+9.5% at 40 C)
        inline constexpr double ThermalModulusHotMinScale = 0.78;    // dimensionless, [Real/Estimated] -22% modulus softening at 145 C (-14.8% at 135 C)
        inline constexpr double ThermalModulusHotQuadWeight = 0.60;  // dimensionless, [Real/Estimated] progressive quadratic softening above 100 C
        inline constexpr double RubberModulusFlashWeight = 0.25;     // dimensionless, [Real/Estimated] flash-skin weight in effective rubber modulus temp
        // [Real/Estimated] Option B FIA Grade 1 loose pea-gravel MF6.2 curve-shaping modifiers:
        // rolling stones widen peak lateral slip angle from ~6.9 deg (dry slick) to 17.3-18.3 deg
        // (16-20 deg FIA gravel band) and longitudinal peak slip from ~10% to ~25% with a broad plateau.
        // Strictly inactive (0 ops) when LooseSurfaceBlend == 0 (bit-identical on dry asphalt & kerbs).
        inline constexpr double LooseSurfaceCyTarget = 1.28;        // dimensionless, [Real/Estimated] broad loose-stone lateral shape factor C_y
        inline constexpr double LooseSurfaceEyTarget = -0.35;       // dimensionless, [Real/Estimated] progressive loose-stone lateral curvature E_y
        inline constexpr double LooseSurfaceLatStiffScale = 0.50;   // dimensionless, [Real/Estimated] rolling-stone lateral cornering stiffness multiplier
        inline constexpr double LooseSurfaceCxTarget = 1.25;        // dimensionless, [Real/Estimated] broad loose-stone longitudinal shape factor C_x
        inline constexpr double LooseSurfaceExTarget = -0.35;       // dimensionless, [Real/Estimated] progressive loose-stone longitudinal curvature E_x
        inline constexpr double LooseSurfaceLongStiffScale = 0.55;  // dimensionless, [Real/Estimated] loose-stone longitudinal slip stiffness multiplier
        // [Tuned] Symmetric clamp on longitudinal slip ratio kappa for numerical safety.
        inline constexpr double MaxSlipRatio = 2.5; // dimensionless
        // [Tuned] Lower bound on |cos(alpha)| in bounded tangent slip sin(alpha)/max(floor, |cos(alpha)|).
        inline constexpr double MinCosAlphaTanFloor = 0.08; // dimensionless
        // [Tuned] Minimum combined-slip cosine weight floor preventing sign flip on extreme slip (normal/braking/lockup).
        inline constexpr double MinCombinedWeight = 0.05; // dimensionless
        // [Tuned] Minimum combined-slip lateral weight floor during deep positive wheelspin (kappa > LegacyWheelSpinEvalKappa):
        // preserves 100% bit-identical forces for normal racing & braking (kappa <= 0.36) while keeping
        // deep burnouts & drifts (kappa = 0.80..1.50) progressive and catchable with countersteer.
        inline constexpr double MinCombinedWeightSpin = 0.14; // dimensionless
        // [Tuned] Maximum evaluated camber angle clamp (rad, ~20 deg physical suspension stop).
        inline constexpr double MaxCamberRad = 0.35; // rad
        // [Tuned] Upper boundary of the bit-identical normal-racing MF6.2 slip region (dimensionless).
        inline constexpr double LegacyWheelSpinEvalKappa = 0.36; // dimensionless
        // [Tuned] C1 smoothstep blend band [0.32, 0.44] for positive wheelspin GyMinWeight floor
        // (eliminates C0 lateral-force step at kappa = 0.36 while preserving 0-ULP normal/braking behavior <= 0.32).
        inline constexpr double SpinWeightBlendStartKappa = 0.32; // dimensionless
        inline constexpr double SpinWeightBlendEndKappa = 0.44;   // dimensionless
        // [Tuned] High-slip MF6.2 wheelspin evaluation ceiling (RFC Item 198 Section 2.3):
        // raises evaluation above LegacyWheelSpinEvalKappa (0.36) up to 1.50 for authentic kinetic
        // burnout/drift plateau with zero effect on dry-asphalt racing where |kappa| <= 0.18.
        inline constexpr double MaxWheelSpinEvalKappa = 1.50; // dimensionless
        // [Tuned] Minimum wheel speed floor for slip power dissipation at standstill (m/s).
        inline constexpr double SlipPowerSpeedFloorMps = 1.5; // m/s
        // [Real] Kelvin offset for ideal-gas hot tire pressure calculation (K).
        inline constexpr double KelvinOffsetC = 273.15; // K
        // [Tuned] Safety clamps on MF6.2 intermediate friction, stiffness, curvature, and trail factors.
        inline constexpr double MinPressureMuScale = 0.70; // dimensionless, [Tuned]
        inline constexpr double MaxPressureMuScale = 1.05; // dimensionless, [Tuned]
        inline constexpr double MinCamberMuScale = 0.65; // dimensionless, [Tuned]
        inline constexpr double MaxCamberMuYScale = 1.12; // dimensionless, [Tuned]
        inline constexpr double MinBaseMuFraction = 0.25; // dimensionless, [Tuned]
        inline constexpr double MinShapeFactorC = 0.50; // dimensionless, [Tuned]
        inline constexpr double MinLongStiffnessNorm = 2.0; // dimensionless, [Tuned]
        inline constexpr double MinStiffPressScale = 0.70; // dimensionless, [Tuned]
        inline constexpr double MaxStiffPressScale = 1.30; // dimensionless, [Tuned]
        inline constexpr double MinCurvatureE = -2.0; // dimensionless, [Tuned]
        inline constexpr double MaxCurvatureE = 0.99; // dimensionless, [Tuned]
        inline constexpr double MinCorneringStiffNPerRad = 10.0; // N/rad, [Tuned]
        inline constexpr double MinCamberStiffScale = 0.60; // dimensionless, [Tuned]
        inline constexpr double MinNormTrailQDz = 0.02; // dimensionless, [Tuned]
        inline constexpr double MinTrailCamberScale = 0.60; // dimensionless, [Tuned]
        inline constexpr double MinTrailPressScale = 0.75; // dimensionless, [Tuned]
        inline constexpr double MaxTrailPressScale = 1.25; // dimensionless, [Tuned]
        inline constexpr double MinPneumaticTrailM = 0.008; // m, [Tuned]
        inline constexpr double MaxPneumaticTrailM = 0.110; // m, [Tuned]
        inline constexpr double MinTrailStiffnessBt = 4.0; // rad^-1, [Tuned]
        inline constexpr double MaxTrailStiffnessBt = 30.0; // rad^-1, [Tuned]
        inline constexpr double MinTrailShapeCt = 1.05; // dimensionless, [Tuned]
        inline constexpr double MinResidualDecayBr = 1.0; // rad^-1, [Tuned]
        // [Tuned] Physical clamp bounds on exact analytical peak slip angle alpha_peak (rad).
        inline constexpr double MinAlphaPeakEstRad = 0.04; // rad (~2.3 deg), [Tuned]
        inline constexpr double MaxAlphaPeakEstRad = 0.45; // rad (~25.8 deg), [Tuned]
        // [Tuned] Parameter validation floors & solver iteration / sweep bounds (eliminates inline literals in TourTireMF62.cpp).
        inline constexpr double MinNominalLoadN = 100.0;               // N, [Tuned] nominal load F_z0 floor preventing divide-by-zero
        inline constexpr double MinUnloadedRadiusM = 0.15;             // m, [Tuned] unloaded tire radius R_0 safety floor
        inline constexpr double MinNominalPressureKPa = 50.0;          // kPa, [Tuned] nominal cavity inflation pressure floor
        inline constexpr double InverseForceMaxAsinArg = 0.999999;     // dimensionless, [Tuned] arcsin domain guard in SolveSlipRatioForForce
        inline constexpr double InverseForceAngleMarginRad = 1.0e-3;   // rad, [Tuned] tangent pole margin pi/2 - margin in SolveSlipRatioForForce
        inline constexpr int32 InverseForceNewtonIters = 5;            // dimensionless, [Tuned] Newton iterations for pure-longitudinal inversion
        inline constexpr int32 AlphaPeakNewtonIters = 4;               // dimensionless, [Tuned] Newton iterations for analytical alpha_peak solve
        inline constexpr double PeakSweepInitDeg = 7.0;                // deg, [Estimated] initial coarse peak guess for FindPeakLateralSlipAngleRad
        inline constexpr double PeakSweepCoarseStepDeg = 0.1;          // deg, [Tuned] coarse sweep increment for FindPeakLateralSlipAngleRad
        inline constexpr int32 PeakSweepCoarseSteps = 250;             // dimensionless, [Tuned] coarse sweep steps covering [0.1, 25.0] deg
        inline constexpr double PeakSweepRefineHalfSpanDeg = 0.25;     // deg, [Tuned] fine refinement half-window around coarse peak
        inline constexpr double PeakSweepFineStepDeg = 0.005;          // deg, [Tuned] fine sweep increment for FindPeakLateralSlipAngleRad
        inline constexpr double PeakSweepMinDeg = 0.1;                 // deg, [Tuned] lower bound of peak slip-angle refinement window
        inline constexpr double PeakSweepMaxDeg = 26.0;                // deg, [Tuned] upper bound of peak slip-angle refinement window
        inline constexpr double PeakSweepRefSpeedMps = 40.0;           // m/s, [Tuned] nominal forward speed for pure-lateral peak sweep
        inline constexpr double DefaultInitTreadC = 85.0;              // C, [Estimated] default warm-blanket initial tread temperature
        inline constexpr double DefaultInitGasRimOffsetC = 10.0;       // C, [Estimated] default rim/gas temperature offset below initial tread
        inline constexpr double MinFlashHeatCapacityJPerK = 50.0;      // J/K, [Tuned] flash rubber thermal mass safety floor
        inline constexpr double MinTreadHeatCapacityJPerK = 100.0;     // J/K, [Tuned] bulk tread zone thermal mass safety floor
        inline constexpr double MinCarcassHeatCapacityJPerK = 500.0;   // J/K, [Tuned] carcass thermal mass safety floor
        inline constexpr double MinGasRimHeatCapacityJPerK = 100.0;    // J/K, [Tuned] cavity gas/rim thermal mass safety floor
        inline constexpr int32 MaxThermalSubsteps = 512;               // dimensionless, [Tuned] maximum explicit substeps per thermal update
        inline constexpr double WaterTempSentinelC = -500.0;           // C, [Tuned] sentinel below which water temp derives from AmbientC - offset
        inline constexpr double MaxWindowEdgeGripDrop = 0.05;          // dimensionless, [Tuned] safety ceiling on thermal dome edge drop
        inline constexpr double MaxThermalCurveShape = 0.95;           // dimensionless, [Tuned] safety ceiling on cold/hot thermal curve shape factor

        // --- 3-Zone + Flash-Surface + Brake-Radiant Rim-Heat Thermal Constants ---
        // [Real] Reference ambient track air temperature (C).
        inline constexpr double DefaultAmbientC = 25.0; // C
        // [Real] Standard garage cold-fill reference temperature for ideal-gas tire pressure (C).
        // Fixed moles of cavity fill gas nR/V depend on cold-fill temperature (25 C), never live track ambient air.
        inline constexpr double ColdFillRefTempC = 25.0; // C
        // [Real] Dry FIA European summer asphalt track surface temperature (C, matches TourBrakeSurface 35 C).
        inline constexpr double DefaultRoadTempC = 35.0; // C
        // [Real] Wet rain-cooled asphalt surface temperature (C).
        inline constexpr double DefaultWetRoadTempC = 22.0; // C
        // [Real] Top ~0.35 mm flash rubber skin heat capacity per lateral rib zone (0.087 kg * 1900 J/(kg*K) ~ 165 J/K).
        inline constexpr double FlashHeatCapacityJPerK = 165.0; // J/K
        // [Estimated] Bulk tread zone heat capacity per zone (3 x 4000 = 12,000 J/K total, matching TourTire).
        inline constexpr double ZoneTreadHeatCapacityJPerK = 4000.0; // J/K
        // [Estimated] Tire carcass bulk heat capacity (J/K, matching TourTire.h).
        inline constexpr double CarcassHeatCapacityJPerK = 28000.0; // J/K
        // [Estimated] Cavity gas + rim thermal capacitance for hot pressure dynamics (J/K).
        inline constexpr double GasRimHeatCapacityJPerK = 2400.0; // J/K
        // [Real] Flash-to-bulk tread thermal conductance per zone (W/K; rubber conduction + cyclic contact-patch flex pumping, tau=1.5 s; ~15 C skin delta under normal cornering, >+45 C on lockup bursts).
        inline constexpr double FlashToTreadWPerK = 110.0; // W/K
        // [Real] Lateral steel-belt + tread conductance between 10 cm Inner-Mid and Mid-Outer ribs (W/K).
        inline constexpr double LateralZoneConductanceWPerK = 3.0; // W/K
        // [Estimated] Per-zone tread-to-carcass conductance (3 x 30 = 90 W/K total, matching TourTire).
        inline constexpr double ZoneToCarcassWPerK = 30.0; // W/K
        // [Estimated] Radiant/convective coupling from cast-iron brake rotor to forged rim/gas (W/K).
        inline constexpr double BrakeToRimConductanceWPerK = 1.8; // W/K
        // [Estimated] Thermal coupling from rim/gas cavity into tire carcass inner liner (W/K).
        inline constexpr double RimToCarcassConductanceWPerK = 14.0; // W/K
        // [Estimated] Base convective cooling of forged 18" wheel rim to ambient air (W/K).
        inline constexpr double RimCoolBaseWPerK = 1.5; // W/K
        // [Estimated] Speed-dependent forced convective cooling of wheel rim/spokes (W/(K*m/s);
        // stabilizes GasRimC & hot pressure around ~1.86-1.92 bar over multi-lap GT3 stints).
        inline constexpr double RimCoolSpeedWPerKPerMps = 0.085; // W/(K*m/s)
        // [Estimated] Base convective cooling per lateral tread zone (3 x 4.0 = 12.0 W/K, matching TourTire).
        inline constexpr double CoolBaseZoneWPerK = 4.0; // W/K per zone
        // [Estimated] Speed-dependent convective cooling per lateral tread zone (3 x 0.30 = 0.90 W/(K*m/s);
        // FIA GT3 shrouded wheel arches & brake ducts reduce convective loss ~35% vs open-wheel, placing
        // Silverstone 2-lap Pirelli DHE equilibrium squarely inside the 82-100 C optimal operating window).
        inline constexpr double CoolSpeedZoneWPerKPerMps = 0.30; // W/(K*m/s) per zone
        // [Real/Estimated] Per-zone contact-patch thermal conduction to asphalt road surface (3 x 1.6 = 4.8 W/K).
        inline constexpr double RoadConductionZoneWPerK = 1.6; // W/K per zone
        // [Real/Estimated] Base wet-track water-film evaporative cooling per zone at Wetness == 1 (exact 0 when dry).
        inline constexpr double WetEvapCoolBaseZoneWPerK = 5.0; // W/K per zone
        // [Real/Estimated] Speed-dependent water-spray evaporative cooling per zone at Wetness == 1 (exact 0 when dry).
        inline constexpr double WetEvapCoolSpeedZoneWPerKPerMps = 0.60; // W/(K*m/s) per zone
        // [Estimated] Carcass base convective cooling (W/K, matching TourTire).
        inline constexpr double CarcassCoolBaseWPerK = 4.0; // W/K
        // [Estimated] Carcass speed-dependent convective cooling inside shrouded GT3 wheel arch (W/(K*m/s)).
        inline constexpr double CarcassCoolSpeedWPerKPerMps = 0.16; // W/(K*m/s)
        // [Real] Slip-power fraction absorbed into top flash rubber surface (~40% rubber / 60% asphalt effusivity split).
        inline constexpr double FlashSlipHeatFraction = 0.40; // dimensionless
        // [Estimated] Direct hysteresis slip-power fraction entering carcass (dimensionless).
        inline constexpr double CarcassSlipHeatFraction = 0.05; // dimensionless
        // [Real/Estimated] Cyclic carcass/sidewall rolling-deflection viscoelastic hysteresis share of Crr*Fz*|V|
        // (warms GT3 tires naturally into their 82-95 C Pirelli DHE working sweet spot over 2 Silverstone laps).
        inline constexpr double RollingHysteresisCarcassFraction = 0.50; // dimensionless
        // [Real/Estimated] Cyclic tread compression/squirm rolling hysteresis share of Crr*Fz*|V| distributed by zone load share
        // (total rolling viscoelastic hysteresis = 0.82 of Crr*Fz*|V|, matching real rubber-hysteresis dominated rolling loss).
        inline constexpr double RollingHysteresisTreadFraction = 0.32; // dimensionless
        // [Real] Camber sensitivity shifting slip heat between Inner and Outer zones (rad^-1; ~3 deg -> 52/33/15% split).
        inline constexpr double CamberZoneShiftPerRad = 3.5; // rad^-1
        // [Estimated] Cornering lateral load shift sensitivity biasing heat toward Outer shoulder (dimensionless).
        inline constexpr double LateralLoadZoneShiftGain = 0.20; // dimensionless
        // [Real/Estimated] Physics 2.0 Wave 2 (Seam #3): Inflation pressure crown load-distribution coupling.
        // Overpressure (dp_i > 0) crowns the tread center (heats Mid rib); underpressure (dp_i < 0)
        // collapses the center onto both shoulders (heats Inner & Outer ribs symmetrically).
        inline constexpr double PressureCrownShiftGain = 0.72; // dimensionless, [Real/Estimated]
        inline constexpr double MaxPressureCrownShift = 0.17;  // dimensionless, [Tuned]
        inline constexpr double PressureCrownDeltaClamp = 0.40;// dimensionless, [Tuned]
        // [Real/Calibrated] Three-phase FIA GT3 per-zone wear curve parameters matching TourTire::Constants.
        inline constexpr double Gt3ZoneWearPhase1End = 0.08;      // dimensionless, [Real] Phase I fresh plateau end (matches TourTire::Constants::Gt3WearPhase1End)
        inline constexpr double Gt3ZoneWearPhase2End = 0.65;      // dimensionless, [Real] Phase II steady degradation end
        inline constexpr double Gt3ZoneWearPhase2EndGrip = 0.92;  // dimensionless, [Real] Phase II end grip retention
        inline constexpr double MinZoneWearGripFloor = 0.05;      // dimensionless, [Tuned] lower wear grip floor
        inline constexpr double DefaultZoneWearGripLoss = 0.25;   // dimensionless, [Real/Estimated] fallback full-wear grip loss
        // [Tuned] Maximum magnitude of Inner/Outer zone heat bias around uniform 1/3 share.
        inline constexpr double MaxZoneHeatBias = 0.22; // dimensionless
        // [Tuned] Minimum and maximum single-zone slip heat share bounds.
        inline constexpr double MinZoneHeatShare = 0.12; // dimensionless
        inline constexpr double MaxZoneHeatShare = 0.56; // dimensionless
        // [Real] Pirelli DHE GT3 optimal operating tread temperature window lower bound (C).
        inline constexpr double Gt3OptimalLowC = 76.0; // C
        // [Real] Pirelli DHE GT3 optimal operating tread temperature window upper bound (C).
        inline constexpr double Gt3OptimalHighC = 100.0; // C
        // [Real] Pirelli DHE GT3 peak grip center temperature (C).
        inline constexpr double Gt3PeakTempC = 88.0; // C
        // [Real/Estimated] Gentle C1 quadratic dome drop from 88 C peak (1.000) to 76/100 C window edges (0.9975),
        // keeping 75-78 C warm-blanket standing launches & threshold braking crisp while giving genuine peak feel across 85-95 C.
        inline constexpr double WindowEdgeGripDrop = 0.0025; // dimensionless
        // [Real/Estimated] Cold-side C1 curve concavity matching dome slope at 76 C while staying strictly monotonic.
        inline constexpr double ColdCurveConcavity = 0.88; // dimensionless
        // [Real/Estimated] Hot-side C1 curve convexity matching dome slope at 100 C while accelerating overheat falloff.
        inline constexpr double HotCurveConvexity = 0.88; // dimensionless
        // [Real] Cold tread reference temperature where grip reaches ColdGrip floor (C).
        inline constexpr double ColdTempC = 20.0; // C
        // [Tuned] Physics 2.1 Pillar 3 (P2): Low-speed camber-thrust vanish gate (0 at standstill, 1.0 >= 0.5 m/s).
        inline constexpr double CamberThrustSpeedMinMps = 0.10;  // m/s
        inline constexpr double CamberThrustSpeedFullMps = 0.50; // m/s
        // [Real] Severe bulk tread overheat reference temperature where grip reaches HotGrip floor (C).
        inline constexpr double HotTempC = 145.0; // C
        // [Real/Estimated] Pirelli DHE cold-slick grip multiplier floor at 20 C (-24% cold loss; 0.87 at 40 C, 0.988 at 78 C warm blanket).
        inline constexpr double ColdGrip = 0.76; // dimensionless
        // [Real/Estimated] Pirelli DHE severe bulk tread overheat grip multiplier floor at 145 C (-22% bulk loss before flash penalty).
        inline constexpr double HotGrip = 0.78; // dimensionless
        // [Real] Flash rubber overheating onset temperature causing transient grip drop (C).
        inline constexpr double FlashOverheatOnsetC = 125.0; // C
        // [Real] Flash rubber severe overheating span above onset (125->170 C slick blistering/glazing window).
        inline constexpr double FlashOverheatSpanC = 45.0; // C
        // [Tuned] Maximum transient grip penalty from flash-surface overheating (dimensionless).
        inline constexpr double FlashOverheatMaxLoss = 0.22; // dimensionless
        // [Tuned] Minimum and maximum physical temperature clamp bounds for thermal nodes (C).
        inline constexpr double MinTempC = -20.0; // C, [Tuned]
        inline constexpr double MaxTempC = 280.0; // C, [Tuned]
        // [Real] Maximum FIA cast-iron brake rotor temperature clamp for radiant rim heating (C).
        inline constexpr double MaxBrakeRotorTempC = 1100.0; // C, [Real]
        // [Tuned] Maximum explicit thermal substep (s) ensuring stability for tau_flash = 140/40 = 3.5 s.
        inline constexpr double ThermalMaxSubstepS = 0.02; // s, [Tuned]
        // [Estimated] Weight of GasRimC vs CarcassC in ideal-gas cavity temperature (65% rim/gas, 35% carcass).
        inline constexpr double CavityGasRimWeight = 0.65; // dimensionless, [Estimated]
        // [Tuned] Output clamp bounds on combined 3-zone + flash thermal grip multiplier.
        inline constexpr double MinThermalGripScale = 0.50; // dimensionless, [Tuned]
        inline constexpr double MaxThermalGripScale = 1.05; // dimensionless, [Tuned]

        // --- Numerical Guards & Default Thermal State Constants (zero inline magic floats) ---
        inline constexpr double BlendActiveEps = 1.0e-12;           // dimensionless, [Tuned] zero-branch threshold for wet/loose blend
        inline constexpr double MinPositiveTol = 1.0e-6;            // dimensionless, [Tuned] denominator & positive-weight guard
        inline constexpr double MinMagicDenomN = 1.0e-3;            // N, [Tuned] C*D stiffness denominator floor
        inline constexpr double MinHydroBlendEps = 1.0e-9;          // dimensionless, [Tuned] hydroplane trail-loss gate
        inline constexpr double MinPeakCyMargin = 1.0e-3;           // dimensionless, [Tuned] Cy > 1 + margin guard for analytical peak
        inline constexpr double SweepLoopEpsDeg = 1.0e-9;           // deg, [Tuned] inclusive upper-bound loop epsilon
        inline constexpr double DefaultInitGasRimC = 70.0;          // C, [Estimated] default warm-state initial gas/rim temperature
        inline constexpr double DefaultUnsetWaterTempC = -1000.0;   // C, [Tuned] unset optional water-temp input sentinel
        inline constexpr double JoulesPerMegajoule = 1.0e6;         // J/MJ, [Real] SI unit conversion

        // --- Physics 1.3 Pillar 2A: Dry Pirelli DHE Overheat Wear, Thermal Blistering,
        //     3-Zone Tread-Thinning Capacitance & Track-Aware Cold Pressure Constants ---
        inline constexpr double DheOverheatWearTempC = 108.0;       // C, [Real/Estimated] dry DHE overheat wear ramp onset
        inline constexpr double DheOverheatWearFullTempC = 130.0;   // C, [Real/Estimated] dry DHE full overheat wear saturation
        inline constexpr double DheOverheatWearMult = 2.40;         // dimensionless, [Real/Estimated] 2.40x at >=130 C (2.08x at 125 C)
        inline constexpr double DheZoneWearRatePerMJ = 0.0045;      // 1/MJ, [Real/Estimated] 3-zone wear rate matching Gt3WearRatePerMJ
        inline constexpr double TreadThinningMaxCapLoss = 0.30;     // dimensionless, [Real/Estimated] -30% max tread heat capacity at 100% wear
        inline constexpr double MinTreadThinningCapScale = 0.70;    // dimensionless, [Tuned] >= 70% retained bulk tread heat capacity floor
        inline constexpr double DheBlisterOnsetTempC = 118.0;       // C, [Real/Estimated] sustained bulk tread blistering threshold
        inline constexpr double DheBlisterFullTempC = 138.0;        // C, [Real/Estimated] full thermal blistering severity temperature
        inline constexpr double DheBlisterMinSlipPowerW = 2500.0;   // W, [Real/Estimated] minimum frictional slip power to grow blisters
        inline constexpr double DheBlisterRatePerMJ = 0.18;         // 1/MJ, [Tuned] sustained 2+ lap overheat abuse accumulation rate
        inline constexpr double DheMaxBlisterGripLoss = 0.08;       // dimensionless, [Tuned] bounded playable blistering ceiling (<= 8%)
        inline constexpr double MaxBlisterGripLossCeiling = 0.08;   // dimensionless, [Tuned] hard safety cap on blistering grip loss
        // [Real/Estimated] Track-aware Pirelli DHE cold fill pressure deltas around 155.0 kPa Silverstone baseline.
        inline constexpr double SpaFrontColdPressureKPa = 156.0;    // kPa, [Real/Estimated] +1.0 kPa front for Kemmel straight cooling
        inline constexpr double SpaRearColdPressureKPa = 155.0;     // kPa, [Real/Estimated] nominal rear cold pressure at Spa
        inline constexpr double SuzukaLeftColdPressureKPa = 152.5;  // kPa, [Real/Estimated] -2.5 kPa high-load left shoulder trim at Suzuka
        inline constexpr double SuzukaRightColdPressureKPa = 155.5; // kPa, [Real/Estimated] +0.5 kPa right-side cold trim at Suzuka
        inline constexpr double MonzaFrontColdPressureKPa = 158.0;  // kPa, [Real/Estimated] +3.0 kPa long-straight cooling compensation
        inline constexpr double MonzaRearColdPressureKPa = 157.0;   // kPa, [Real/Estimated] +2.0 kPa rear straight cooling compensation

        // --- Per-Car FIA GT3 MF6.2 Axle Constants (zero inline magic literals in Gt3MF62Table) ---
        inline constexpr double Porsche992FrontNominalLoadN = 2720.0;  // N, [Real] 39/61 rear-engine front axle nominal load
        inline constexpr double Porsche992FrontPKy1 = 56.16;           // rad^-1, [Real/Estimated]
        inline constexpr double Porsche992FrontPKy2 = 3.25;            // dimensionless, [Real/Estimated]
        inline constexpr double Porsche992RearNominalLoadN = 4020.0;   // N, [Real] 39/61 rear-engine rear axle nominal load
        inline constexpr double Porsche992RearRadiusM = 0.355;         // m, [Real] 31/71-18 rear slick unloaded radius
        inline constexpr double Porsche992RearPKx1 = 37.5;             // dimensionless, [Real/Estimated]
        inline constexpr double Porsche992RearPDx2 = -0.135;           // dimensionless, [Real/Estimated]
        inline constexpr double Porsche992RearPKy1 = 71.39;            // rad^-1, [Real/Estimated]
        inline constexpr double Porsche992RearPKy2 = 4.15;             // dimensionless, [Real/Estimated]
        inline constexpr double Porsche992RearPEy2 = 0.42;             // dimensionless, [Estimated]

        inline constexpr double MercedesAmgFrontNominalLoadN = 3520.0; // N, [Real] 51/49 front-mid V8 front nominal load
        inline constexpr double MercedesAmgFrontPKy1 = 56.59;          // rad^-1, [Real/Estimated]
        inline constexpr double MercedesAmgFrontPKy2 = 3.35;           // dimensionless, [Real/Estimated]
        inline constexpr double MercedesAmgRearNominalLoadN = 3550.0;  // N, [Real] 51/49 front-mid V8 rear nominal load
        inline constexpr double MercedesAmgRearPKx1 = 36.0;            // dimensionless, [Real/Estimated]
        inline constexpr double MercedesAmgRearPDx2 = -0.145;          // dimensionless, [Real/Estimated]
        inline constexpr double MercedesAmgRearPKy1 = 69.43;           // rad^-1, [Real/Estimated]
        inline constexpr double MercedesAmgRearPKy2 = 4.05;            // dimensionless, [Real/Estimated]
        inline constexpr double MercedesAmgRearPEy2 = 0.43;            // dimensionless, [Estimated]

        inline constexpr double BmwM4FrontNominalLoadN = 3450.0;       // N, [Real] 50/50 long-WB front nominal load
        inline constexpr double BmwM4FrontPKy1 = 56.04;                // rad^-1, [Real/Estimated]
        inline constexpr double BmwM4FrontPKy2 = 3.32;                 // dimensionless, [Real/Estimated]
        inline constexpr double BmwM4RearNominalLoadN = 3480.0;        // N, [Real] 50/50 long-WB rear nominal load
        inline constexpr double BmwM4RearPKx1 = 36.5;                  // dimensionless, [Real/Estimated]
        inline constexpr double BmwM4RearPDx2 = -0.145;                // dimensionless, [Real/Estimated]
        inline constexpr double BmwM4RearPKy1 = 69.90;                 // rad^-1, [Real/Estimated]
        inline constexpr double BmwM4RearPKy2 = 4.05;                  // dimensionless, [Real/Estimated]
        inline constexpr double BmwM4RearPEy2 = 0.42;                  // dimensionless, [Estimated]

        inline constexpr double McLaren720SFrontNominalLoadN = 2880.0; // N, [Real] 42/58 mid-engine front nominal load
        inline constexpr double McLaren720SFrontPKy1 = 55.76;          // rad^-1, [Real/Estimated]
        inline constexpr double McLaren720SFrontPKy2 = 3.30;           // dimensionless, [Real/Estimated]
        inline constexpr double McLaren720SRearNominalLoadN = 3760.0;  // N, [Real] 42/58 mid-engine rear nominal load
        inline constexpr double McLaren720SRearPKx1 = 36.0;            // dimensionless, [Real/Estimated]
        inline constexpr double McLaren720SRearPDx2 = -0.142;          // dimensionless, [Real/Estimated]
        inline constexpr double McLaren720SRearPKy1 = 69.90;           // rad^-1, [Real/Estimated]
        inline constexpr double McLaren720SRearPKy2 = 4.05;            // dimensionless, [Real/Estimated]
        inline constexpr double McLaren720SRearPEy2 = 0.43;            // dimensionless, [Estimated]
    }

    // Compile-time POD row for one FIA GT3 axle Pirelli P Zero DHE MF6.2 parameter set (Physics 1.1 Pillar A).
    // All 5 FIA GT3 vehicles share the same FIA-homologated Pirelli DHE compound (PDy1 = 1.58, PDx1 = 1.56)
    // and differentiate strictly by weight distribution (F_z0), staggered carcass geometry (R_0, H_sw),
    // longitudinal stiffness/load-sensitivity, and matched cornering stiffness saturation (PKy1, PKy2, PEy2).
    struct FGt3MF62AxleRow
    {
        double NominalLoadN;    // N, [Real] design nominal vertical load F_z0
        double UnloadedRadiusM; // m, [Real] unloaded carcass radius R_0
        double SidewallHeightM; // m, [Real] sidewall section height H_sw (18-inch FIA GT3 rim)
        double PKx1;            // dimensionless, [Real/Estimated] normalized longitudinal slip stiffness at F_z0
        double PDx2;            // dimensionless, [Real/Estimated] longitudinal load sensitivity d(mu_x)/d(df_z)
        double PKy1;            // rad^-1, [Real/Estimated] lateral cornering stiffness scale locked to F_z0 with PKy2
        double PKy2;            // dimensionless, [Real/Estimated] lateral cornering stiffness saturation load ratio
        double PEy2;            // dimensionless, [Estimated] lateral curvature load dependence d(E_y)/d(df_z)
    };

    // Compile-time POD row pairing Front & Rear axle MF6.2 Pirelli DHE rows for one FIA GT3 car.
    struct FGt3MF62CarRow
    {
        ETourVehicleId VehicleId;
        FGt3MF62AxleRow Front;
        FGt3MF62AxleRow Rear;
    };

    // Table-driven constexpr POD registry for all 5 FIA GT3 vehicles (indexed by Huracan..McLaren720S).
    // Every PKy1/PKy2 pair is locked analytically at nominal load F_z0 via
    // PKy1_new = PKy1_old * sin(2*atan(1/PKy2_old)) / sin(2*atan(1/PKy2_new)) so nominal alpha_peak
    // and Rain Wave 1B wet-film narrowing (5.53 deg) experience zero drift under C1 Ey <= 0.25.
    inline constexpr FGt3MF62CarRow Gt3MF62Table[5] = {
        { // [0] Lamborghini Huracan GT3 EVO2 (42/58 mid-engine, 305/645-18 F / 325/705-18 R)
            ETourVehicleId::HuracanGt3,
            { Constants::Gt3FrontNominalLoadN, Constants::Gt3FrontRadiusM, Constants::Gt3FrontSidewallHeightM,
              Constants::PKx1, Constants::PDx2, Constants::PKy1, Constants::PKy2, Constants::PEy2 },
            { Constants::Gt3RearNominalLoadN, Constants::Gt3RearRadiusM, Constants::Gt3RearSidewallHeightM,
              Constants::PKx1, Constants::PDx2, Constants::Gt3RearPKy1, Constants::Gt3RearPKy2, Constants::Gt3RearPEy2 }
        },
        { // [1] Porsche 911 GT3 R 992 (39/61 rear-engine, 30/68-18 F / 31/71-18 R)
            ETourVehicleId::Porsche992Gt3R,
            { Constants::Porsche992FrontNominalLoadN, Constants::Gt3FrontRadiusM, Constants::Gt3FrontSidewallHeightM,
              Constants::PKx1, Constants::PDx2, Constants::Porsche992FrontPKy1, Constants::Porsche992FrontPKy2, Constants::PEy2 },
            { Constants::Porsche992RearNominalLoadN, Constants::Porsche992RearRadiusM, Constants::Gt3RearSidewallHeightM,
              Constants::Porsche992RearPKx1, Constants::Porsche992RearPDx2, Constants::Porsche992RearPKy1, Constants::Porsche992RearPKy2, Constants::Porsche992RearPEy2 }
        },
        { // [2] Mercedes-AMG GT3 Evo (51/49 front-mid V8, 315/680-18 F / 335/705-18 R)
            ETourVehicleId::MercedesAmgGt3Evo,
            { Constants::MercedesAmgFrontNominalLoadN, Constants::Gt3FrontRadiusM, Constants::Gt3FrontSidewallHeightM,
              Constants::PKx1, Constants::PDx2, Constants::MercedesAmgFrontPKy1, Constants::MercedesAmgFrontPKy2, Constants::PEy2 },
            { Constants::MercedesAmgRearNominalLoadN, Constants::Gt3RearRadiusM, Constants::Gt3RearSidewallHeightM,
              Constants::MercedesAmgRearPKx1, Constants::MercedesAmgRearPDx2, Constants::MercedesAmgRearPKy1, Constants::MercedesAmgRearPKy2, Constants::MercedesAmgRearPEy2 }
        },
        { // [3] BMW M4 GT3 (50/50 long-WB TT I6, 315/680-18 F / 335/705-18 R)
            ETourVehicleId::BmwM4Gt3,
            { Constants::BmwM4FrontNominalLoadN, Constants::Gt3FrontRadiusM, Constants::Gt3FrontSidewallHeightM,
              Constants::PKx1, Constants::PDx2, Constants::BmwM4FrontPKy1, Constants::BmwM4FrontPKy2, Constants::PEy2 },
            { Constants::BmwM4RearNominalLoadN, Constants::Gt3RearRadiusM, Constants::Gt3RearSidewallHeightM,
              Constants::BmwM4RearPKx1, Constants::BmwM4RearPDx2, Constants::BmwM4RearPKy1, Constants::BmwM4RearPKy2, Constants::BmwM4RearPEy2 }
        },
        { // [4] McLaren 720S GT3 (42/58 mid-engine TT V8, 305/680-18 F / 335/705-18 R)
            ETourVehicleId::McLaren720SGt3,
            { Constants::McLaren720SFrontNominalLoadN, Constants::Gt3FrontRadiusM, Constants::Gt3FrontSidewallHeightM,
              Constants::PKx1, Constants::PDx2, Constants::McLaren720SFrontPKy1, Constants::McLaren720SFrontPKy2, Constants::PEy2 },
            { Constants::McLaren720SRearNominalLoadN, Constants::Gt3RearRadiusM, Constants::Gt3RearSidewallHeightM,
              Constants::McLaren720SRearPKx1, Constants::McLaren720SRearPDx2, Constants::McLaren720SRearPKy1, Constants::McLaren720SRearPKy2, Constants::McLaren720SRearPEy2 }
        },
    };

    // Physics 1.3 Pillar 2A: Track-aware Pirelli DHE cold fill pressure POD table
    // indexed by ETourCircuitId order [0]=Silverstone, [1]=Spa, [2]=Suzuka, [3]=Monza.
    // Silverstone strictly preserves 155.0 kPa (0 ULP drift); Monza/Suzuka stay within +-3 kPa
    // so multi-lap stints settle squarely in the Pirelli DHE 184-190 kPa hot window.
    struct FGt3TrackColdPressureRow
    {
        double FrontLeftKPa;
        double FrontRightKPa;
        double RearLeftKPa;
        double RearRightKPa;
    };

    inline constexpr FGt3TrackColdPressureRow Gt3TrackColdPressureTable[4] = {
        { Constants::Gt3ColdPressureKPa,        Constants::Gt3ColdPressureKPa,         Constants::Gt3ColdPressureKPa,        Constants::Gt3ColdPressureKPa },         // [0] Silverstone GP (0 ULP baseline)
        { Constants::SpaFrontColdPressureKPa,   Constants::SpaFrontColdPressureKPa,    Constants::SpaRearColdPressureKPa,    Constants::SpaRearColdPressureKPa },     // [1] Spa-Francorchamps
        { Constants::SuzukaLeftColdPressureKPa, Constants::SuzukaRightColdPressureKPa, Constants::SuzukaLeftColdPressureKPa, Constants::SuzukaRightColdPressureKPa }, // [2] Suzuka GP
        { Constants::MonzaFrontColdPressureKPa, Constants::MonzaFrontColdPressureKPa,  Constants::MonzaRearColdPressureKPa,  Constants::MonzaRearColdPressureKPa },   // [3] Monza GP
    };

    inline constexpr double ResolveGt3TrackColdPressureKPa(int32 CircuitIndex, int32 CornerIndex)
    {
        const int32 RowIdx = (CircuitIndex >= 0 && CircuitIndex < UE_ARRAY_COUNT(Gt3TrackColdPressureTable))
            ? CircuitIndex
            : 0;
        const FGt3TrackColdPressureRow& Row = Gt3TrackColdPressureTable[RowIdx];
        switch (CornerIndex)
        {
        case 0: return Row.FrontLeftKPa;
        case 1: return Row.FrontRightKPa;
        case 2: return Row.RearLeftKPa;
        default: return Row.RearRightKPa;
        }
    }

    // Looks up the compile-time POD row for any FIA GT3 vehicle (defaults to HuracanGt3 for unknown/non-GT3 IDs).
    inline constexpr const FGt3MF62CarRow& GetGt3CarRow(ETourVehicleId VehicleId)
    {
        const int32 RawIdx = static_cast<int32>(VehicleId) - 1;
        const int32 RowIdx = (RawIdx >= 0 && RawIdx < UE_ARRAY_COUNT(Gt3MF62Table)) ? RawIdx : 0;
        return Gt3MF62Table[RowIdx];
    }

    struct FMF62Params
    {
        double NominalLoadN = Constants::Gt3FrontNominalLoadN;        // N (2915 front / 3725 rear)
        double UnloadedRadiusM = Constants::Gt3FrontRadiusM;          // m (0.340 front / 0.352 rear)
        double SidewallHeightM = Constants::Gt3FrontSidewallHeightM;  // m (0.0939 front / 0.1239 rear)
        double NominalPressureKPa = Constants::Gt3NominalPressureKPa; // kPa (186 kPa / 27.0 psi FIA GT3 hot optimum)

        // Pure longitudinal
        double PDx1 = Constants::PDx1;
        double PDx2 = Constants::PDx2;
        double PDx3 = Constants::PDx3;
        double PCx1 = Constants::PCx1;
        double PKx1 = Constants::PKx1;
        double PKx2 = Constants::PKx2;
        double PKx3 = Constants::PKx3;
        double PEx1 = Constants::PEx1;
        double PEx2 = Constants::PEx2;
        double PPx1 = Constants::PPx1;
        double PPx4 = Constants::PPx4;

        // Pure lateral
        double PDy1 = Constants::PDy1;
        double PDy2 = Constants::PDy2;
        double PDy3GainPerRad = Constants::PDy3GainPerRad;
        double PDy3LossPerRad2 = Constants::PDy3LossPerRad2;
        double PCy1 = Constants::PCy1;
        double PKy1 = Constants::PKy1;
        double PKy2 = Constants::PKy2;
        double PKy3 = Constants::PKy3;
        double PKy4 = Constants::PKy4;
        double PKy5 = Constants::PKy5;
        double PKy6 = Constants::PKy6;
        double PKy7 = Constants::PKy7;
        double PEy1 = Constants::PEy1;
        double PEy2 = Constants::PEy2;
        double PPy1 = Constants::PPy1;
        double PPy4 = Constants::PPy4;

        // Combined slip
        double RBx1 = Constants::RBx1;
        double RBx2 = Constants::RBx2;
        double RCx1 = Constants::RCx1;
        double RBy1 = Constants::RBy1;
        double RBy2 = Constants::RBy2;
        double RCy1 = Constants::RCy1;

        // Pneumatic trail & residual aligning torque
        double QDz1 = Constants::QDz1;
        double QDz2 = Constants::QDz2;
        double QDz3 = Constants::QDz3;
        double QDz8 = Constants::QDz8;
        double QDz9 = Constants::QDz9;
        double QPz1 = Constants::QPz1;
        double QBz1 = Constants::QBz1;
        double QBz2 = Constants::QBz2;
        double QBz3 = Constants::QBz3;
        double QCz1 = Constants::QCz1;
        double QEz1 = Constants::QEz1;
        double QBz9 = Constants::QBz9;
        double QBz10 = Constants::QBz10;
        // Compound flag: true for Pirelli P Zero WHB full-wet (selects [45, 75] C viscoelastic modulus window).
        bool bFullWetCompound = false;

        static FMF62Params FromAxleRow(const FGt3MF62AxleRow& Row);
        static FMF62Params PirelliDheGT3Front();
        static FMF62Params PirelliDheGT3Rear();
        static FMF62Params PirelliDhePorsche992Front();
        static FMF62Params PirelliDhePorsche992Rear();
        static FMF62Params PirelliDheMercedesAmgFront();
        static FMF62Params PirelliDheMercedesAmgRear();
        static FMF62Params PirelliDheBmwM4Front();
        static FMF62Params PirelliDheBmwM4Rear();
        static FMF62Params PirelliDheMcLaren720SFront();
        static FMF62Params PirelliDheMcLaren720SRear();
        // Wave 1B: Explicit Pirelli P Zero WHB Full-Wet MF6.2 factories (eliminates 1.436 wet-mu bug).
        static FMF62Params PirelliWhbGT3Front();
        static FMF62Params PirelliWhbGT3Rear();
        // Per-vehicle GT3 MF6.2 axle factory (dry DHE slick vs full-wet WHB), driven by Gt3MF62Table[5].
        static FMF62Params ForGt3Axle(ETourVehicleId VehicleId, bool bFront);
        static FMF62Params ForGt3AxleWet(ETourVehicleId VehicleId, bool bFront);
    };

    struct FMF62Input
    {
        double LoadN = 0.0;                                       // N, vertical normal load F_z (>= 0)
        double SlipRatio = 0.0;                                   // dimensionless, kappa (+ accel, - brake)
        double SlipAngleRad = 0.0;                                // rad, alpha (+ sliding right -> Fy < 0)
        double CamberRad = 0.0;                                   // rad, gamma (+ top leaning right)
        double ForwardSpeedMps = 0.0;                             // m/s, wheel center longitudinal speed
        double PressureKPa = Constants::Gt3NominalPressureKPa;    // kPa, live hot cavity pressure
        double SurfaceMuScale = 1.0;                              // dimensionless surface shear friction multiplier (asphalt/wet/grass/gravel)
        double LooseSurfaceBlend = 0.0;                           // dimensionless [0..1]: 0=asphalt/kerb, 1=100% gravel
        double ThermalMuScale = 1.0;                              // dimensionless rubber thermal + wear grip multiplier (decoupled from surface compliance)
        double RubberTempC = Constants::Gt3PeakTempC;             // C, effective rubber temperature driving physically signed viscoelastic modulus curve
        // Wave 1B trailing wet-track fields (default 0.0 -> 100% dry bit-identical).
        double HydroplaneFactor = 0.0;                            // dimensionless [0..1], NASA TN D-2056 lift collapsing pneumatic trail up to 85%
        double WetFilmBlend = 0.0;                                // dimensionless [0..1], blends surface stiffness exponent 1.0 -> 0.68 on wet film
    };

    struct FMF62Output
    {
        double FxN = 0.0;                    // N, combined longitudinal force
        double FyN = 0.0;                    // N, combined lateral force
        double FxPureN = 0.0;                // N, pure longitudinal force F_x0
        double FyPureN = 0.0;                // N, pure lateral force F_y0
        double GxAlpha = 1.0;                // dimensionless, combined-slip longitudinal cosine weight
        double GyKappa = 1.0;                // dimensionless, combined-slip lateral cosine weight
        double MuX = 0.0;                    // dimensionless, effective longitudinal peak mu_x
        double MuY = 0.0;                    // dimensionless, effective lateral peak mu_y
        double PeakForceXN = 0.0;            // N, longitudinal friction limit D_x
        double PeakForceYN = 0.0;            // N, lateral friction limit D_y
        double CorneringStiffnessNPerRad = 0.0; // N/rad, K_yalpha(F_z, gamma)
        double LongSlipStiffnessN = 0.0;     // N, K_xkappa(F_z)
        double PneumaticTrailM = 0.0;        // m, signed MF6.2 pneumatic trail (goes negative past peak slip!)
        double ResidualTorqueNm = 0.0;       // N*m, M_zr
        double AlignTorqueNm = 0.0;          // N*m, total M_z = PneumaticTrailM * FyN + ResidualTorqueNm
        double SlipPowerW = 0.0;             // W, frictional dissipation for thermal coupling
        double EffectiveAlphaPeakRad = 0.0;  // rad, instantaneous load-dependent alpha_peak estimate
        double NormalizedLoadDfz = 0.0;      // dimensionless, df_z = (F_z - F_z0)/F_z0
    };

    // --- 3-Zone (Inner/Middle/Outer) + Fast Flash-Surface + Brake-Radiant Rim-Heat Thermal Helper ---
    struct FThermal3ZoneParams
    {
        double AmbientC = Constants::DefaultAmbientC;                          // C, live track air ambient for convective cooling
        double ColdFillRefTempC = Constants::ColdFillRefTempC;                 // C, fixed ideal-gas cold-fill reference temp (25 C)
        double ColdPressureKPa = Constants::Gt3ColdPressureKPa;                // kPa
        double NominalHotPressureKPa = Constants::Gt3NominalPressureKPa;       // kPa, [Real] hot crown-neutral optimum pressure
        double PressureCrownShiftGain = Constants::PressureCrownShiftGain;     // dimensionless, [Real/Estimated] dp_i -> Mid/Shoulder share shift
        double FlashHeatCapacityJPerK = Constants::FlashHeatCapacityJPerK;     // J/K per zone
        double ZoneTreadHeatCapacityJPerK = Constants::ZoneTreadHeatCapacityJPerK; // J/K per zone
        double CarcassHeatCapacityJPerK = Constants::CarcassHeatCapacityJPerK; // J/K
        double GasRimHeatCapacityJPerK = Constants::GasRimHeatCapacityJPerK;   // J/K
        double FlashToTreadWPerK = Constants::FlashToTreadWPerK;               // W/K per zone
        double LateralZoneConductanceWPerK = Constants::LateralZoneConductanceWPerK; // W/K
        double ZoneToCarcassWPerK = Constants::ZoneToCarcassWPerK;             // W/K per zone
        double BrakeToRimConductanceWPerK = Constants::BrakeToRimConductanceWPerK; // W/K
        double RimToCarcassConductanceWPerK = Constants::RimToCarcassConductanceWPerK; // W/K
        double RimCoolBaseWPerK = Constants::RimCoolBaseWPerK;                 // W/K
        double RimCoolSpeedWPerKPerMps = Constants::RimCoolSpeedWPerKPerMps;   // W/(K*m/s)
        double CoolBaseZoneWPerK = Constants::CoolBaseZoneWPerK;               // W/K per zone (3x4 = 12 W/K)
        double CoolSpeedZoneWPerKPerMps = Constants::CoolSpeedZoneWPerKPerMps; // W/(K*m/s) per zone
        double RoadConductionZoneWPerK = Constants::RoadConductionZoneWPerK;   // W/K per zone
        double WetEvapCoolBaseZoneWPerK = Constants::WetEvapCoolBaseZoneWPerK; // W/K per zone
        double WetEvapCoolSpeedZoneWPerKPerMps = Constants::WetEvapCoolSpeedZoneWPerKPerMps; // W/(K*m/s) per zone
        double CarcassCoolBaseWPerK = Constants::CarcassCoolBaseWPerK;         // W/K
        double CarcassCoolSpeedWPerKPerMps = Constants::CarcassCoolSpeedWPerKPerMps; // W/(K*m/s)
        double FlashSlipHeatFraction = Constants::FlashSlipHeatFraction;       // dimensionless
        double CarcassSlipHeatFraction = Constants::CarcassSlipHeatFraction;   // dimensionless
        double RollingHysteresisCarcassFraction = Constants::RollingHysteresisCarcassFraction; // dimensionless
        double RollingHysteresisTreadFraction = Constants::RollingHysteresisTreadFraction;     // dimensionless
        double CamberZoneShiftPerRad = Constants::CamberZoneShiftPerRad;       // rad^-1
        double LateralLoadZoneShiftGain = Constants::LateralLoadZoneShiftGain; // dimensionless
        double OptimalLowC = Constants::Gt3OptimalLowC;                        // C
        double OptimalHighC = Constants::Gt3OptimalHighC;                      // C
        double WindowEdgeGripDrop = Constants::WindowEdgeGripDrop;             // dimensionless
        double ColdCurveConcavity = Constants::ColdCurveConcavity;             // dimensionless
        double HotCurveConvexity = Constants::HotCurveConvexity;               // dimensionless
        double ColdTempC = Constants::ColdTempC;                               // C
        double HotTempC = Constants::HotTempC;                                 // C
        double ColdGrip = Constants::ColdGrip;                                 // dimensionless
        double HotGrip = Constants::HotGrip;                                   // dimensionless
        double FlashOverheatOnsetC = Constants::FlashOverheatOnsetC;           // C
        double FlashOverheatSpanC = Constants::FlashOverheatSpanC;             // C
        double FlashOverheatMaxLoss = Constants::FlashOverheatMaxLoss;         // dimensionless
        double MinTempC = Constants::MinTempC;                                 // C
        double MaxTempC = Constants::MaxTempC;                                 // C
        // Wave 1B / Physics 1.3 Pillar 2A: Overheat wear acceleration, thermal blistering & 3-zone tread thinning.
        // Dry Pirelli DHE ramps wear 1.0x -> 2.4x across [108, 130] C (2.08x @ 125 C); WHB uses 2.5x above 85 C.
        double OverheatWearTempC = Constants::DheOverheatWearTempC;            // C
        double OverheatWearMult = Constants::DheOverheatWearMult;              // dimensionless
        double OverheatWearFullTempC = Constants::DheOverheatWearFullTempC;    // C
        double ZoneWearRatePerMJ = Constants::DheZoneWearRatePerMJ;            // 1/MJ, 3-zone asymmetric wear rate
        double TreadThinningCapacityLoss = Constants::TreadThinningMaxCapLoss; // dimensionless, max -30% tread heat capacity at wear == 1
        double BlisterOnsetTempC = Constants::DheBlisterOnsetTempC;            // C, bulk tread blistering onset (118 C)
        double BlisterFullTempC = Constants::DheBlisterFullTempC;              // C, full blistering severity temp (138 C)
        double BlisterMinSlipPowerW = Constants::DheBlisterMinSlipPowerW;      // W, slip-power threshold to grow blisters (2500 W)
        double BlisterRatePerMJ = Constants::DheBlisterRatePerMJ;              // 1/MJ, sustained overheat blister accumulation rate
        double MaxBlisterGripLoss = Constants::DheMaxBlisterGripLoss;          // dimensionless, bounded playable cap (<= 8%)

        // Wave 1B: Pirelli P Zero WHB Full-Wet 3-zone thermal factory (45-75 C window, 166 kPa cold, dry-line overheat).
        static FThermal3ZoneParams PirelliWhbGT3();
    };

    struct FThermal3ZoneState
    {
        // Zone indices: [0] = Inner, [1] = Middle, [2] = Outer.
        double FlashC[3] = { Constants::DefaultInitTreadC, Constants::DefaultInitTreadC, Constants::DefaultInitTreadC }; // C, fast surface skin
        double TreadC[3] = { Constants::DefaultInitTreadC, Constants::DefaultInitTreadC, Constants::DefaultInitTreadC }; // C, bulk tread across 3 lateral ribs
        double ZoneLoadShare[3] = { 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0 }; // dimensionless normalized contact-patch load share
        double CarcassC = Constants::DefaultInitTreadC;                // C, structural carcass
        double GasRimC = Constants::DefaultInitGasRimC;                // C, cavity air + rim node (heated by brakes)
        double PressureKPa = Constants::Gt3NominalPressureKPa;         // kPa, live ideal-gas hot pressure
        double EffectiveGripScale = 1.0;                               // dimensionless combined load-weighted 3-zone + flash + blister grip scale
        // Physics 1.3 Pillar 2A: per-zone asymmetric wear [0..1] (Inner/Mid/Outer) & irreversible thermal blister [0..1].
        double ZoneWear[3] = { 0.0, 0.0, 0.0 };                        // dimensionless [0..1]
        double Blister = 0.0;                                          // dimensionless [0..1]

        void Init(double InitialTreadC, double InitialGasRimC, const FThermal3ZoneParams& P);
        double MeanTreadC() const { return (TreadC[0] + TreadC[1] + TreadC[2]) / 3.0; }
        double MeanFlashC() const { return (FlashC[0] + FlashC[1] + FlashC[2]) / 3.0; }
        double MeanZoneWear() const { return (ZoneWear[0] + ZoneWear[1] + ZoneWear[2]) / 3.0; }
        double ZoneHeatCapacityScale(int32 Zone, const FThermal3ZoneParams& P) const
        {
            const int32 ClampedZ = FMath::Clamp(Zone, 0, 2);
            const double ThinLoss = FMath::Clamp(P.TreadThinningCapacityLoss, 0.0, Constants::TreadThinningMaxCapLoss);
            const double W = FMath::Clamp(ZoneWear[ClampedZ], 0.0, 1.0);
            return FMath::Clamp(1.0 - ThinLoss * W, Constants::MinTreadThinningCapScale, 1.0);
        }
        double WeightedTreadC() const
        {
            const double SumW = ZoneLoadShare[0] + ZoneLoadShare[1] + ZoneLoadShare[2];
            if (!(SumW > Constants::MinPositiveTol)) return MeanTreadC();
            return (ZoneLoadShare[0] * TreadC[0] + ZoneLoadShare[1] * TreadC[1] + ZoneLoadShare[2] * TreadC[2]) / SumW;
        }
        double WeightedFlashC() const
        {
            const double SumW = ZoneLoadShare[0] + ZoneLoadShare[1] + ZoneLoadShare[2];
            if (!(SumW > Constants::MinPositiveTol)) return MeanFlashC();
            return (ZoneLoadShare[0] * FlashC[0] + ZoneLoadShare[1] * FlashC[1] + ZoneLoadShare[2] * FlashC[2]) / SumW;
        }
        double EffectiveModulusTempC() const
        {
            return (1.0 - Constants::RubberModulusFlashWeight) * WeightedTreadC()
                + Constants::RubberModulusFlashWeight * WeightedFlashC();
        }
    };

    struct FThermal3ZoneInput
    {
        double SlipPowerW = 0.0;      // W, frictional slip power from FMF62Output::SlipPowerW
        double ForwardSpeedMps = 0.0; // m/s, convective airflow cooling speed
        double InwardCamberRad = 0.0; // rad, + = negative camber leaning top inward (heats Inner zone)
        double BrakeRotorTempC = Constants::DefaultAmbientC; // C, Step 4 TourBrakeController rotor temperature for radiant rim heat
        double LateralLoadShift = 0.0;// dimensionless [-1, +1]: + shifts cornering energy toward Outer zone
        double RollingPowerW = 0.0;   // W, Crr * LoadN * |ForwardSpeedMps| cyclic rolling-deflection power
        double RoadTempC = Constants::DefaultRoadTempC; // C, asphalt surface temperature for contact-patch conduction
        double Wetness = 0.0;         // dimensionless [0..1], legacy wet-track evaporative water-film cooling
        // Wave 1B per-wheel local water depth & temperature (WaterDepthMm < 0 falls back to legacy scalar Wetness).
        double WaterDepthMm = -1.0;   // mm, >= 0 uses TourWetPhysics::EvaluateWetCoolingFactor(WaterDepthMm)
        double WaterTempC = Constants::DefaultUnsetWaterTempC; // C, < -500 derives AmbientC - DefaultWaterTempOffsetC (3 C)
        // Physics 1.5: groove-wear evaporative cooling multiplier in [0.80, 1.00] (1.0 = unworn / slick, 0 ULP).
        double WetCoolingGrooveScale = 1.0;
    };

    // Evaluates full MF6.2 pure + combined tire forces, signed pneumatic trail, and aligning torque.
    FMF62Output Evaluate(const FMF62Input& In, const FMF62Params& P);

    // Physics 1.1 Pillar A: C1-smooth high-load lateral curvature E_y(df_z) <= MaxHighLoadCurvatureEy (0.25).
    // Preserves exact linear E_y = PEy1 + PEy2*df_z at df_z <= 0 and matches value & slope at df_z = 0.
    double EvaluateLateralCurvatureEy(double Dfz, const FMF62Params& P);

    // Physics 1.1 Pillar A: Pure-SI load-, pressure-, and sidewall-dependent lateral relaxation length sigma_alpha (m).
    // Pacejka Ch. 7 carcass compliance law: sigma_alpha0(SidewallHeightM) * (Fz/Fz0)^0.45 * (1 - 0.65*dp_i).
    // Guaranteed finite, positive, and unconditionally 960 Hz A-stable (dt_960 / tau_min < 1.0 up to 306 km/h).
    double EvaluateRelaxationLengthM(double LoadN, double NominalLoadN, double PressureKPa,
        double NominalPressureKPa, double SidewallHeightM);

    // Physics 1.1 Pillar A: Lateral relaxation length with optional WHB full-wet tread-block shear offset (+0.090 m).
    double EvaluateRelaxationLengthLatM(double LoadN, double NominalLoadN, double PressureKPa,
        double NominalPressureKPa, double SidewallHeightM, bool bWetCompound = false);

    // Physics 1.1 Pillar A: Load- and pressure-dependent longitudinal relaxation length sigma_kappa (m) in [0.018, 0.090] m.
    double EvaluateRelaxationLengthLongM(double LoadN, double NominalLoadN, double PressureKPa,
        double NominalPressureKPa, bool bWetCompound = false);

    // Evaluates physically signed viscoelastic rubber thermal modulus multiplier on K_yalpha & K_xkappa.
    // bFullWetCompound selects Pirelli WHB [45, 75] C neutral window vs DHE dry slick [82, 100] C.
    double EvaluateThermalModulusScale(double RubberTempC, bool bFullWetCompound = false);

    // Evaluates MF6.2 quadratic inflation-pressure peak lateral grip multiplier PressMuY(P).
    double EvaluatePressureGripScaleY(double PressureKPa, const FMF62Params& P);

    // Exact pure-longitudinal MF6.2 inverse: returns slip ratio kappa whose pure longitudinal
    // force F_x0(kappa) matches TargetFxN (clamped to [-D_x, +D_x]), plus optional peak D_x.
    double SolveSlipRatioForForce(double TargetFxN, double LoadN, double CamberRad,
        double PressureKPa, double SurfaceMuScale, const FMF62Params& P,
        double* OutPeakForceXN = nullptr, double LooseSurfaceBlend = 0.0,
        double ThermalMuScale = 1.0, double RubberTempC = Constants::Gt3PeakTempC,
        double WetFilmBlend = 0.0);

    // Numerically locates exact pure-lateral peak slip angle (rad) and peak lateral mu at (LoadN, CamberRad).
    double FindPeakLateralSlipAngleRad(double LoadN, double CamberRad,
        const FMF62Params& P, double* OutPeakMuY = nullptr,
        double SurfaceMuScale = 1.0, double LooseSurfaceBlend = 0.0);

    // Advances the 3-zone tread + fast flash-surface + carcass + brake-radiant rim/gas thermal state.
    void StepThermal3Zone(FThermal3ZoneState& State, const FThermal3ZoneInput& In,
        const FThermal3ZoneParams& P, double Dt);

    // Evaluates effective thermal grip multiplier from current 3-zone tread, flash-surface, and blister state.
    double EvaluateThermal3ZoneGripScale(const FThermal3ZoneState& State, const FThermal3ZoneParams& P);

    // Physics 2.0 Wave 2 (Seam #3): Evaluates load-weighted 3-zone tread wear grip scale directly
    // from ZoneWear[0..2] weighted by live contact-patch ZoneLoadShare[0..2].
    double EvaluateThermal3ZoneWearGripScale(const FThermal3ZoneState& State, double WearGripLoss,
        double MinWearGripScale, bool bUseThreePhaseGt3WearCurve = true);

    // Physics 1.3 Pillar 2A: Evaluates compound overheat wear-rate multiplier at TreadC (smooth [108, 130] C ramp for dry DHE; step for WHB).
    double EvaluateOverheatWearMultiplier(double TreadC, const FThermal3ZoneParams& P);
}
