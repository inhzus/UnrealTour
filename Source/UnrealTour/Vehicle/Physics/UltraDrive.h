#pragma once
#include "CoreMinimal.h"
#include "../TourVehicleTypes.h"
#include "TourPhysicsCore.h"
#include "TourTire.h"
#include "TourTireMF62.h"
#include "TourBrakes.h"
#include "TourAssists.h"
#include "TourBrakeController.h"
#include "TourBrakeAero.h"
#include "TourBrakeDrivetrain.h"
#include "TourBrakeGrip.h"
#include "TourBrakeSurface.h"
#include "TourWheelModal.h"
#include "TourDamage.h"

// Production Ultra envelope, SI unless suffixed. Evidence and priors in Docs/UltraRuntime.md.
// Pure calculations. No dependency on route, driver, game mode or test options.
namespace TourUltra
{
    enum class EVehicleKind : uint8
    {
        UltraEV = 0,  // Xiaomi SU7 Ultra dual-motor EV (default calibrations)
        GT3RWD = 1,   // Lamborghini Huracan GT3: mid-engine NA V10, 6-speed sequential, RWD
    };

    struct FSpec
    {
        static constexpr double Mass=2435., Radius=.350; // curb + driver, effective rolling radius
        static constexpr double Gravity=9.81, AirDensity=1.225, CdA=.72, DownArea=.48, Crr=.013;
        static constexpr double GearEfficiency=.97, InverterMotorEfficiency=.928, RegenEfficiency=.80;
        static constexpr double RatedW=600000., PeakW=1330000., AuxW=2000.;
        static constexpr double BurstJ=(PeakW-RatedW)*15., UsableJ=90.*3600000.;
        static constexpr double PeakRegenW=400000., PeakRegenG=.6;
        static constexpr double DryMu=1.22, GrassMu=.50;
        static constexpr double PeakSlip=.10;
        // Combined-slip lateral shape (normalized by peak angle).
        static constexpr double PeakAngle=.125; // rad, 7.16 degrees
        static constexpr double SlideGrip=.82;  // post-peak sliding fraction
        static constexpr double SlideWidth=.8;
        // Empirical high-speed output envelope, calibrated on 100-200 km/h.
        // See Docs/UltraCalibration.md for normalization, uncertainty and holdouts.
        static constexpr double PowerFalloff=.20;
        // Rotational inertia of one wheel + tire + brake rotor assembly [Estimated: 1.2 kg*m^2].
        static constexpr double WheelInertiaKgM2=1.2;
    };

    // [Real/Tuned] Continuous brake-priority throttle attenuation ramp (RFC-AI-2.0 Phase 2A):
    // BrakePriorityStart (0.04) matches TourBrakeController::FControllerConfig::GT3Race().Pedal.AnalogDeadzone
    // so tiny trail-brake release noise never triggers binary throttle cutoffs;
    // BrakePriorityFull (0.12) enforces strict zero positive drive torque under real braking.
    inline constexpr double BrakePriorityStart=.04;        // dimensionless brake pedal fraction
    inline constexpr double BrakePriorityFull=.12;         // dimensionless brake pedal fraction
    // [Estimated] GT3 downshift dog-ring engagement negative clutch torque ceiling:
    // caps flywheel inertia back-drag torque relative to steady engine braking FrictionTorqueNm
    // (symmetric to the positive upshift cap) with a 40 N*m low-RPM floor.
    inline constexpr double DownshiftClutchCapFactor=1.15; // dimensionless multiplier on FrictionTorqueNm
    inline constexpr double DownshiftClutchMinNm=40.;      // N*m, minimum negative clutch damping floor
    // [Real/Estimated] Half-shaft/mount torsional unloading time constant when the clutch opens
    // at downshift auto-blip initiation (symmetric to upshift ShiftCutDrivelineTauS = 0.020 s).
    inline constexpr double ShiftBlipUnloadTauS=.020;      // s, downshift clutch-open unload tau
    // [Estimated] Post-downshift negative back-torque limiter persistence window:
    // covers the 62 ms dog-ring engagement ramp plus a residual crank-sync tail so
    // ShiftEngageTimer expiry never drops the cap abruptly while EngineRpm < ShaftRpm
    // (eliminates the High Loop 3->2 7.6 g/s post-engagement torque cliff).
    inline constexpr double DownshiftSyncDurationS=.180;   // s, post-downshift negative back-torque sync window
    // [Real/Estimated] Bosch MS6.4-style post-downshift driveline anti-shunt ramp:
    // caps positive drive-torque re-application and power-on blip unload rate to
    // <= 36.0 m/s^3 (~3.67 g/s, margin below the 5.0 g/s RFC G3 gate) across a 280 ms
    // post-downshift window (enough for full 2nd-gear torque ~0.88 g at 3.67 g/s).
    inline constexpr double DownshiftTorqueRampDurationS=.280; // s, post-downshift positive torque slew window
    inline constexpr double DownshiftMaxAccelRateMps3=36.0;    // m/s^3 (~3.67 g/s), max post-downshift driveline jerk
    // [Tuned] Corner-braking vs corner-exit auto-downshift guards (RFC-AI-2.0 G3):
    // - AutoDownLatGBrakeBypass (0.16 = BrakePriorityFull + AnalogDeadzone margin) permits
    //   active corner-entry / trail braking (> 16% pedal, strictly zero throttle authority)
    //   to downshift cleanly without stranding the car in 5th-6th gear, while high-lat-G
    //   coasting and final brake-release tails (<= 0.16) stay inhibited unless lugging
    //   (< 3500 rpm); 250 rpm hysteresis prevents threshold hunting under pedal modulation.
    // - AutoDownFirstGearRpm (3500 rpm, ~52 km/h in 2nd) reserves the short 2.85 1st gear
    //   for launch and slow hairpins rather than mid-corner 65 km/h sweepers (e.g. Loop).
    // - AutoDownThrottleInhibit (0.35) blocks abrupt full-throttle corner-exit kickdowns
    //   unless genuinely lugging below AutoDownPowerLugRpm (2800 rpm, below the V10 3000 rpm knee).
    inline constexpr double AutoDownLatGBrakeBypass=.16;   // dimensionless active corner-braking bypass threshold
    inline constexpr double AutoDownHysteresisRpm=250.;    // rpm, high-lat-G downshift threshold hysteresis
    inline constexpr double AutoDownFirstGearRpm=3500.;    // rpm, Huracan GT3 default 2->1 downshift ceiling reserving 1st for launch/hairpins
    inline constexpr double AutoDownThrottleInhibit=.35;   // dimensionless throttle fraction inhibiting exit kickdown
    inline constexpr double AutoDownPowerLugRpm=2800.;     // rpm, power-on severe lugging recovery downshift floor
    // [Real/Tuned] P0-3 GT3 Reverse gear engagement & overrun engine-braking taper constants:
    inline constexpr double ReverseEngageMaxSpeedMps=2.5;         // m/s (9.0 km/h), max vehicle speed allowing shift into Reverse (-1)
    inline constexpr double ForwardFromReverseMaxSpeedMps=2.5;    // m/s (9.0 km/h), max reverse speed allowing shift back into 1st (+1)
    inline constexpr double EngineBrakeStandstillFadeStartMps=.6; // m/s, speed below which overrun engine braking fades to zero
    inline constexpr double EngineBrakeStandstillFadeEndMps=2.5;  // m/s, speed above which full overrun engine braking applies
    inline constexpr double AutoFirstFromNeutralGasThreshold=.05; // dimensionless throttle engaging 1st from Neutral (never Reverse)
    // [Tuned] P2-11 backward-roll speed threshold (m/s) triggering standstill hill-hold brake priority
    // in forward gears / EV (torque scales per vehicle via TourBrakeHardware::FullPedalTorqueNm / BrakeSpec).
    inline constexpr double ReverseRollHoldSpeedThresholdMps=-0.1; // m/s
    // [Real/Estimated] P1-7 Xiaomi SU7 Ultra physical CG height & reference aero balance + P1-2 recovery idle floor:
    inline constexpr double Su7CgHeightM=0.45;                    // m, SU7 Ultra floor-battery static chassis CG height
    inline constexpr double Su7FrontAeroBalance=0.40;             // dimensionless, SU7 Ultra 40/60 reference downforce split (CopFromFrontM=1.8m)
    inline constexpr double RecoveryMinGt3IdleRpm=1100.;          // rpm, minimum safe GT3 idle RPM on track recovery

    // [Real/Estimated] Option A (P1-1) Xiaomi SU7 Ultra high-performance road-track semi-slick
    // (Michelin Pilot Sport Cup 2 / Pirelli P Zero Trofeo RS 265/35ZR21 F & 305/30ZR21 R XL)
    // thermal, brake-to-rim cavity gas, inflation pressure, and wear calibration:
    inline constexpr double Su7TreadHeatCapacityJPerK=14000.;        // J/K, 6 mm road-track semi-slick outer tread thermal mass
    inline constexpr double Su7CarcassHeatCapacityJPerK=30000.;      // J/K, heavy XL-load 21" EV carcass thermal mass (2,435 kg curb)
    inline constexpr double Su7GasRimHeatCapacityJPerK=2800.;        // J/K, 21" forged rim + cavity gas thermal capacitance
    inline constexpr double Su7HeatFraction=0.25;                    // dimensionless, tread frictional slip-power absorption share
    inline constexpr double Su7CarcassHeatFraction=0.05;             // dimensionless, direct slip hysteresis share entering carcass
    inline constexpr double Su7RollingHysteresisTreadFraction=0.22;  // dimensionless, cyclic tread compression/squirm rolling hysteresis share of Crr*Fz*|V|
    inline constexpr double Su7RollingHysteresisCarcassFraction=0.18;// dimensionless, cyclic sidewall/belt rolling hysteresis share of Crr*Fz*|V|
    inline constexpr double Su7CoolBaseWPerK=6.0;                    // W/K, base natural convective tread cooling
    inline constexpr double Su7CoolSpeedWPerKPerMps=0.44;            // W/(K*m/s), speed-dependent shrouded wheel-arch tread convective cooling
    inline constexpr double Su7RoadConductionWPerK=4.0;              // W/K, contact-patch thermal conduction to 35 C dry asphalt
    inline constexpr double Su7CarcassCoolBaseWPerK=3.0;             // W/K, carcass natural convective cooling
    inline constexpr double Su7CarcassCoolSpeedWPerKPerMps=0.12;     // W/(K*m/s), carcass speed-dependent wheel-well convective cooling
    inline constexpr double Su7TreadCarcassWPerK=90.0;               // W/K, internal tread-to-carcass rubber conduction
    inline constexpr double Su7BrakeToRimWPerK=1.6;                  // W/K, carbon-ceramic rotor radiant/convective coupling into 21" rim/gas
    inline constexpr double Su7RimToCarcassWPerK=12.0;               // W/K, rim/gas cavity thermal coupling into carcass inner liner
    inline constexpr double Su7RimCoolBaseWPerK=1.5;                 // W/K, 21" forged rim natural convective cooling to ambient
    inline constexpr double Su7RimCoolSpeedWPerKPerMps=0.09;         // W/(K*m/s), 21" forged rim forced convective cooling
    inline constexpr double Su7OptimalTempC=88.0;                    // C, road-track semi-slick optimal operating center
    inline constexpr double Su7WindowLowC=72.0;                      // C, road-track semi-slick optimal window lower bound
    inline constexpr double Su7WindowHighC=105.0;                    // C, road-track semi-slick optimal window upper bound
    inline constexpr double Su7ColdGrip=0.80;                        // dimensionless, cold semi-slick grip floor at 20 C
    inline constexpr double Su7HotGrip=0.79;                         // dimensionless, overheated semi-slick grip floor at 150 C
    inline constexpr double Su7MaxTreadC=220.0;                      // C, physical tread temperature safety ceiling
    inline constexpr double Su7WarmGridTempC=78.0;                   // C, warm-track grid start tread/carcass temp (heats into 82-96 C on Silverstone)
    inline constexpr double Su7WarmGridGasRimTempC=74.0;             // C, warm-track rim/gas start temp (~2.52 bar grid -> ~2.60-2.68 bar hot)
    inline constexpr double Su7ColdPressureKPa=215.0;                // kPa (2.15 bar / 31.2 psi cold fill at 25 C -> 2.55-2.70 bar hot running)
    inline constexpr double Su7PressureOptimalKPa=260.0;             // kPa (2.60 bar / 37.7 psi hot track optimum for 2,435 kg XL semi-slick)
    inline constexpr double Su7PressureGripSensitivity=1.4;          // dimensionless, quadratic hot-pressure grip sensitivity around 260 kPa optimum
    inline constexpr double Su7WearRatePerMJ=0.002;                  // MJ^-1, road-track semi-slick stint wear rate
    inline constexpr double Su7GrainColdRatePerMJ=0.05;              // MJ^-1, cold-graining accumulation rate below 72 C
    inline constexpr double Su7GrainColdPowerW=1500.0;               // W, minimum slip power for cold graining
    inline constexpr double Su7GrainRecoveryPerS=0.015;              // s^-1, graining scrub-off recovery rate in working window
    // [Tuned] Standstill speed below which coasting resets RelaxKappa directly to steady KappaTarget.
    inline constexpr double CoastRelaxResetSpeedMps=1.0;   // m/s, standstill coast relaxation reset ceiling
    // [Tuned] Progressive throttle pedal curve coefficients: Demand(p) = p * (Linear + Quadratic * p).
    inline constexpr double PedalProgressLinear=.4;        // dimensionless, linear term of progressive throttle curve
    inline constexpr double PedalProgressQuadratic=.6;     // dimensionless, quadratic term of progressive throttle curve
    // [Estimated] Bosch MS6.4 GT3 idle-air control valve (IACV) friction feedforward taper band above IdleRpm
    // during standing-start hold: cancels proportional-only idle droop (~57 rpm) so 0% throttle holds exact IdleRpm (1450 rpm)
    // without interfering with high-RPM blip overrun deceleration.
    inline constexpr double StartHoldIdleFeedForwardBandRpm=250.; // rpm, IACV feedforward taper width above IdleRpm
    // [Tuned] Xiaomi SU7 Ultra standing-start stationary pre-charge virtual motor RPM & display curve
    // (RFC-StandingStart-FiveRedLights): zero wheel torque & zero traction power while bStartHold==true,
    // driving audible 800V inverter/rotor whine (0..12000 rpm) and instrument cluster rev bar (950..6800 rpm).
    inline constexpr double EvStartHoldMaxVirtualRpm=12000.;   // rpm, stationary pre-charge virtual motor RPM ceiling
    inline constexpr double EvStartHoldSpoolTauS=.140;         // s, first-order virtual pre-charge spool time constant
    inline constexpr double EvStartHoldDisplayIdleRpm=950.;    // rpm, EV instrument cluster idle RPM baseline during hold
    inline constexpr double EvStartHoldDisplayPeakRpm=6800.;   // rpm, EV full-throttle stationary pre-charge display RPM (< 8200 redline)

    // [Real/Estimated] Unified Tire Slip Wave 1A wheel-coupled rev-flare, drivetrain-bounded
    // burnout MaxOmega, slip-aware auto-upshift hold & true standstill thermal constants (RFC Item 198 Sec. 2):
    inline constexpr double ClutchSyncTauS = 0.018;                 // s, [Estimated] sintered clutch + half-shaft torsional sync tau for A-stable 2-DOF coupling
    inline constexpr double RevFlareSlipOnset = 0.14;               // dimensionless, [Tuned] driven-wheel positive slip onset coupling crank to physical WheelOmega (> dry TC/AutoDrive <= 0.12)
    inline constexpr double RevFlareSlipFull = 0.25;                // dimensionless, [Tuned] driven-wheel positive slip full 2-DOF rev-flare engagement
    inline constexpr double StandstillSpinDetachRadS = 1.5;         // rad/s, [Tuned] minimum excess omega above road speed to detach kinetic wheelspin from elastic KSlip
    inline constexpr double StandstillRedlineWheelMarginRpm = 250.0;// rpm, [Tuned] redline headroom for physical drivetrain-bounded MaxOmega ceiling
    inline constexpr double StandstillMaxOmegaSafetyScale = 1.15;   // dimensionless, [Tuned] safety multiplier on RedlineWheelOmega ceiling
    inline constexpr double AutoUpWheelspinHoldKappa = 0.45;        // dimensionless, [Tuned] rear wheelspin slip ratio holding 1st gear in auto mode during burnouts
    inline constexpr double AutoUpWheelspinHoldMaxSpeedMps = 14.0;  // m/s (50.4 km/h), [Tuned] road-speed ceiling for 1st-gear burnout upshift hold
    inline constexpr double BurnoutClutchFullLockRpm = 4200.0;      // rpm, [Estimated] standing WOT engine RPM reaching full 1.0 launch clutch lock when TC==0
    inline constexpr double BurnoutClutchFullLockGas = 0.75;        // dimensionless, [Tuned] throttle threshold for full standing burnout clutch lock when TC==0
    inline constexpr double MaxThermalSlipVelMps = 35.0;            // m/s (126 km/h), [Estimated] upper safety bound on physical |VSlipLon| fed into thermal SlipPowerW

    // [Real] P1 Motorsport authenticity defaults for Huracan GT3 EVO2:
    // FIA GT3 race cars have no road-car Emergency Brake Assist (EBA), no road-car
    // stability control (ESC default 0.0; user override still supported via Settings/CLI),
    // and mechanical RWD Drexler LSD only (no electric torque vectoring).
    inline constexpr bool Gt3BrakeAssistEnabled = false;          // bool, EBA disabled on Huracan GT3
    inline constexpr double Gt3DefaultEscLevel = 0.0;             // dimensionless, authentic FIA GT3 default ESC level
    inline constexpr double Gt3DefaultVectorLevel = 0.0;          // dimensionless, RWD GT3 has no EV torque vectoring

    // [Real/Estimated] Porsche 911 GT3 R (992) 4.2L NA Flat-6 FIA GT3 BoP powertrain constants:
    // leaner low/mid-range torque (499 N*m @ 6,750 RPM vs 5.2L V10 554 N*m) with sharper high-RPM
    // pull peaking +600 RPM higher (426.6 kW / 580.0 PS @ 8,400 RPM) and 9,250 RPM redline,
    // BoP-matched within 0.5% of Huracan GT3 EVO2 (424.7 kW) for +/-0.5 s Silverstone & Spa parity.
    inline constexpr double Porsche992BoPPeakTorqueNm = 499.0;        // N*m, peak flat-6 full-load torque @ 6,750 RPM [Real/Tuned]
    inline constexpr double Porsche992BoPPeakTorqueRpm = 6750.0;      // RPM, flat-6 peak torque engine speed [Real]
    inline constexpr double Porsche992BoPPeakPowerTorqueNm = 485.0;   // N*m, torque @ 8,400 RPM -> 426.63 kW / 580.0 PS [Real/Tuned]
    inline constexpr double Porsche992BoPPeakPowerRpm = 8400.0;       // RPM, flat-6 peak power engine speed [Real]
    inline constexpr double Porsche992RedlineRpm = 9250.0;            // RPM, flat-6 FIA GT3 hard rev-limiter ceiling [Real]

    // [Real/Estimated] Porsche 911 GT3 R (992) 6-speed pneumatic sequential gearbox & ECU shift calibration:
    inline constexpr double Porsche992ShiftCutDurationS = 0.032;      // s, crisp Porsche motorsport pneumatic upshift ignition cut [Real/Estimated]
    inline constexpr double Porsche992ShiftEngageDurationS = 0.056;   // s, fast dog-ring torque restoration [Estimated]
    inline constexpr double Porsche992ShiftBlipDurationS = 0.070;     // s, faster downshift auto-blip matching lighter 0.18 kg*m^2 flat-6 [Real/Estimated]
    inline constexpr double Porsche992AutoUpMinRpm = 6200.0;          // RPM, light-throttle cruise upshift matching 9,250 RPM rev range [Tuned]
    inline constexpr double Porsche992AutoDownBaseRpm = 5250.0;       // RPM, coasting auto-downshift threshold keeping 9,250 RPM flat-6 in 6,000+ RPM corner-exit band [Real/Tuned]
    inline constexpr double Porsche992AutoDownLugRpm = 4350.0;        // RPM, mid-corner lugging floor preventing 3rd-gear trapping in 70-85 km/h hairpins (La Source/Bus Stop) [Real/Tuned]
    inline constexpr double Porsche992AutoDownBrakeRpm = 6250.0;      // RPM, full-braking downshift threshold into 7,000-8,000 RPM flat-6 sweet spot [Real/Tuned]
    inline constexpr double Porsche992AutoDownFirstGearRpm = 4100.0;  // RPM, 2->1 hairpin downshift ceiling (~54.4 km/h in 2nd, above 3600 power-lug floor) [Real/Tuned]
    inline constexpr double Porsche992AutoDownPowerLugRpm = 3600.0;   // RPM, power-on severe lugging recovery downshift floor for 4.2L flat-6 [Real/Tuned]
    inline constexpr double Porsche992LaunchPreloadRpm = 5300.0;      // RPM, standstill launch hold for 4.2L flat-6 [Estimated]
    inline constexpr double Porsche992LaunchClutchEngageRpm = 4800.0; // RPM, multi-plate carbon launch clutch engagement ceiling matching 6,750 RPM flat-6 torque band [Real/Tuned]
    inline constexpr double Porsche992LaunchClutchFullSpeedMps = 10.5;// m/s (37.8 km/h), 1st-gear speed where flat-6 shaft reaches ~4,100 RPM for full clutch lockup [Real/Tuned]
    inline constexpr double Porsche992LsdLockCapNm = 680.0;           // N*m, legacy shift-tuning LSD cap constant (live Drexler LSD consumes FGt3DiffTable::LockCapNm) [Estimated]

    // [Real/Tuned] Porsche 911 GT3 R (992) dual-stage Bosch MS6.4 TC1/TC2 calibration:
    // higher exit slip target matching planted 61% rear-engine slick traction, smoother
    // 6-cylinder cut severity, and faster 18 ms discrete flat-6 ignition-cut period.
    inline constexpr double Porsche992TcTargetSlipRatio = 0.125;      // dimensionless, rear-engine slick exit slip target [Real/Tuned]
    inline constexpr double Porsche992DefaultTc2Level = 0.45;         // dimensionless, smoother 6-cylinder TC2 cut severity [Real/Tuned]
    inline constexpr double Porsche992TcIgnitionCutPeriodS = 0.018;   // s, 18 ms discrete flat-6 ignition-cut period [Real/Estimated]

    // [Real/Tuned] Mercedes-AMG GT3 Evo 6.2L NA Cross-Plane V8 (M159) FIA GT3 BoP powertrain,
    // 6-speed transaxle sequential shift & Bosch MS6.4 TC1/TC2 constants:
    inline constexpr double MercedesAmgBoPPeakTorqueNm = 635.0;        // N*m, massive 6.2L NA V8 peak torque @ 4,800 RPM [Real/Tuned]
    inline constexpr double MercedesAmgBoPPeakTorqueRpm = 4800.0;      // RPM, 6.2L NA V8 peak torque speed [Real]
    inline constexpr double MercedesAmgBoPPeakPowerTorqueNm = 610.0;   // N*m, torque @ 6,750 RPM -> 431.18 kW FIA BoP restrictor [Real/Tuned]
    inline constexpr double MercedesAmgBoPPeakPowerRpm = 6750.0;       // RPM, 6.2L NA V8 peak power speed [Real]
    inline constexpr double MercedesAmgRedlineRpm = 7200.0;            // RPM, 6.2L NA V8 hard rev-limiter ceiling [Real]
    inline constexpr double MercedesAmgShiftCutDurationS = 0.038;      // s, Hewland/AMG transaxle upshift ignition cut [Real/Estimated]
    inline constexpr double MercedesAmgShiftEngageDurationS = 0.064;   // s, dog-ring torque restoration [Estimated]
    inline constexpr double MercedesAmgShiftBlipDurationS = 0.088;     // s, downshift auto-blip matching heavy 0.28 kg*m^2 V8 crank [Real/Estimated]
    inline constexpr double MercedesAmgAutoUpMinRpm = 4800.0;          // RPM, light-throttle cruise upshift for 7,200 RPM V8 [Tuned]
    inline constexpr double MercedesAmgAutoDownBaseRpm = 3900.0;       // RPM, coasting auto-downshift threshold [Real/Tuned]
    inline constexpr double MercedesAmgAutoDownLugRpm = 3200.0;        // RPM, mid-corner lugging downshift floor [Real/Tuned]
    inline constexpr double MercedesAmgAutoDownBrakeRpm = 4800.0;      // RPM, full-braking downshift threshold into 4,800-6,750 RPM V8 sweet spot [Real/Tuned]
    inline constexpr double MercedesAmgAutoDownFirstGearRpm = 3050.0;// RPM, 2->1 hairpin downshift ceiling (~54.8 km/h in 2nd, prevents premature 62.8 km/h kickdown) [Real/Tuned]
    inline constexpr double MercedesAmgAutoDownPowerLugRpm = 2650.0;   // RPM, power-on severe lugging recovery downshift floor [Real/Tuned]
    inline constexpr double MercedesAmgLaunchPreloadRpm = 3800.0;      // RPM, standstill launch hold for 6.2L V8 [Estimated]
    inline constexpr double MercedesAmgLaunchClutchEngageRpm = 2900.0; // RPM, crisp launch clutch bite harnessing Bosch MS6.4 1st-gear torque map [Real/Tuned]
    inline constexpr double MercedesAmgLaunchClutchFullSpeedMps = 7.0; // m/s, 1st-gear full launch clutch lockup speed [Real/Tuned]
    inline constexpr double MercedesAmgFirstGearTorqueLimitNm = 565.0; // N*m, Bosch MS6.4 1st-gear torque-by-gear ceiling (475 Nm net clutch + 82 Nm crank inertia -> 13.2 kN peak slick grip) [Real/Tuned]
    inline constexpr double MercedesAmgLsdLockCapNm = 700.0;           // N*m, legacy shift-tuning LSD cap constant (live Drexler LSD consumes FGt3DiffTable::LockCapNm) [Estimated]
    inline constexpr double MercedesAmgTcTargetSlipRatio = 0.121;      // dimensionless, crisp rear slip target for 635 Nm V8 exit drive [Real/Tuned]
    inline constexpr double MercedesAmgDefaultTc2Level = 0.45;         // dimensionless, low-tier TC2 severity [Real/Tuned]
    inline constexpr double MercedesAmgMedTc2Level = 0.62;             // dimensionless, medium-tier TC2 severity [Real/Tuned]
    inline constexpr double MercedesAmgHighTc2Level = 0.80;            // dimensionless, high-tier TC2 severity [Real/Tuned]
    inline constexpr double MercedesAmgTcIgnitionCutPeriodS = 0.022;   // s, 22 ms deep cross-plane V8 ignition-cut period [Real/Estimated]

    // [Real/Tuned] BMW M4 GT3 3.0L Twin-Turbo Inline-6 (P58) FIA GT3 BoP powertrain,
    // first-order twin-turbo boost dynamics, 6-speed Xtrac sequential & TC1/TC2 constants:
    inline constexpr double BmwM4BoPPeakTorqueNm = 650.0;              // N*m, twin-turbo P58 I6 peak torque @ 4,500 RPM [Real/Tuned]
    inline constexpr double BmwM4BoPPeakTorqueRpm = 4500.0;            // RPM, P58 twin-turbo peak torque speed [Real]
    inline constexpr double BmwM4BoPPeakPowerTorqueNm = 615.0;         // N*m, torque @ 6,600 RPM -> 425.06 kW FIA BoP [Real/Tuned]
    inline constexpr double BmwM4BoPPeakPowerRpm = 6600.0;             // RPM, P58 twin-turbo peak power speed [Real]
    inline constexpr double BmwM4RedlineRpm = 7300.0;                  // RPM, P58 I6 hard rev-limiter ceiling [Real]
    inline constexpr double BmwM4TurboMaxBoostBar = 1.55;              // bar (gauge), FIA BoP twin-turbo boost limit [Real/Tuned]
    inline constexpr double BmwM4TurboSpoolStartRpm = 1600.0;          // RPM, exhaust energy onset for low-inertia twin-scroll spool [Real/Estimated]
    inline constexpr double BmwM4TurboSpoolFullRpm = 2700.0;           // RPM, engine speed reaching 100% target boost availability [Real/Estimated]
    inline constexpr double BmwM4TurboSpoolTauS = 0.14;                // s, twin-turbo boost build time constant [Real/Estimated]
    inline constexpr double BmwM4TurboDumpTauS = 0.04;                 // s, fast blow-off/wastegate dump on throttle lift [Real/Estimated]
    inline constexpr double BmwM4TurboOffBoostTorqueFrac = 0.80;       // dimensionless, off-boost torque fraction vs full boost [Real/Estimated]
    inline constexpr double BmwM4ShiftCutDurationS = 0.034;            // s, Xtrac sequential upshift cut [Real/Estimated]
    inline constexpr double BmwM4ShiftEngageDurationS = 0.058;         // s, dog-ring torque restoration [Estimated]
    inline constexpr double BmwM4ShiftBlipDurationS = 0.076;           // s, downshift auto-blip for 0.21 kg*m^2 inline-6 [Real/Estimated]
    inline constexpr double BmwM4AutoUpMinRpm = 4900.0;                // RPM, light-throttle cruise upshift [Tuned]
    inline constexpr double BmwM4AutoDownBaseRpm = 3850.0;             // RPM, coasting auto-downshift threshold [Real/Tuned]
    inline constexpr double BmwM4AutoDownLugRpm = 3150.0;              // RPM, mid-corner lugging downshift floor [Real/Tuned]
    inline constexpr double BmwM4AutoDownBrakeRpm = 4700.0;            // RPM, full-braking downshift threshold [Real/Tuned]
    inline constexpr double BmwM4AutoDownFirstGearRpm = 3050.0;        // RPM, 2->1 hairpin downshift ceiling (~53.3 km/h in 2nd) [Real/Tuned]
    inline constexpr double BmwM4AutoDownPowerLugRpm = 2600.0;         // RPM, power-on severe lugging recovery downshift floor [Real/Tuned]
    inline constexpr double BmwM4LaunchPreloadRpm = 4200.0;            // RPM, standstill launch hold keeping twin-turbos pre-spooled [Estimated]
    inline constexpr double BmwM4LaunchClutchEngageRpm = 3200.0;       // RPM, crisp launch clutch bite keeping twin-turbos spooled [Real/Tuned]
    inline constexpr double BmwM4LaunchClutchFullSpeedMps = 7.5;       // m/s, 1st-gear full launch clutch lockup speed [Real/Tuned]
    inline constexpr double BmwM4FirstGearTorqueLimitNm = 535.0;       // N*m, P58 Bosch MS6.4 1st-gear boost-by-gear torque ceiling (466 Nm net clutch + 63 Nm crank inertia -> 13.4 kN peak slick grip) [Real/Tuned]
    inline constexpr double BmwM4LsdLockCapNm = 690.0;                 // N*m, legacy shift-tuning LSD cap constant (live Drexler LSD consumes FGt3DiffTable::LockCapNm) [Estimated]
    inline constexpr double BmwM4TcTargetSlipRatio = 0.118;            // dimensionless, progressive long-WB exit slip target [Real/Tuned]
    inline constexpr double BmwM4DefaultTc2Level = 0.48;               // dimensionless, low-tier TC2 severity [Real/Tuned]
    inline constexpr double BmwM4MedTc2Level = 0.62;                   // dimensionless, medium-tier TC2 severity [Real/Tuned]
    inline constexpr double BmwM4HighTc2Level = 0.78;                  // dimensionless, high-tier TC2 severity [Real/Tuned]
    inline constexpr double BmwM4TcIgnitionCutPeriodS = 0.019;         // s, 19 ms smooth 6-cylinder twin-turbo cut period [Real/Estimated]

    // [Real/Tuned] McLaren 720S GT3 4.0L Flat-Plane Twin-Turbo V8 (M840T) FIA GT3 BoP powertrain,
    // twin-scroll turbo boost dynamics, 6-speed Xtrac sequential & TC1/TC2 constants:
    inline constexpr double McLaren720SBoPPeakTorqueNm = 584.0;        // N*m, FIA BoP boost-capped M840T peak torque @ 5,000 RPM [Real/Tuned]
    inline constexpr double McLaren720SBoPPeakTorqueRpm = 5000.0;      // RPM, M840T peak torque speed [Real]
    inline constexpr double McLaren720SBoPPeakPowerTorqueNm = 523.5;   // N*m, torque @ 7,200 RPM -> 394.71 kW FIA BoP boost limit [Real/Tuned]
    inline constexpr double McLaren720SBoPPeakPowerRpm = 7200.0;       // RPM, M840T peak power speed [Real]
    inline constexpr double McLaren720SRedlineRpm = 8000.0;            // RPM, flat-plane TT V8 hard rev-limiter ceiling [Real]
    inline constexpr double McLaren720STurboMaxBoostBar = 1.34;        // bar (gauge), FIA BoP twin-scroll boost limit [Real/Tuned]
    inline constexpr double McLaren720STurboSpoolStartRpm = 2000.0;    // RPM, twin-scroll exhaust energy spool onset [Real/Estimated]
    inline constexpr double McLaren720STurboSpoolFullRpm = 3600.0;     // RPM, full target boost availability speed [Real/Estimated]
    inline constexpr double McLaren720STurboSpoolTauS = 0.12;          // s, rapid low-inertia twin-scroll spool tau [Real/Estimated]
    inline constexpr double McLaren720STurboDumpTauS = 0.038;          // s, crisp wastegate pressure dump on lift [Real/Estimated]
    inline constexpr double McLaren720STurboOffBoostTorqueFrac = 0.80; // dimensionless, high-compression flat-plane off-boost frac [Real/Estimated]
    inline constexpr double McLaren720SShiftCutDurationS = 0.033;      // s, rapid Xtrac pneumatic upshift cut [Real/Estimated]
    inline constexpr double McLaren720SShiftEngageDurationS = 0.056;   // s, dog-ring torque restoration [Estimated]
    inline constexpr double McLaren720SShiftBlipDurationS = 0.072;     // s, crisp auto-blip for light 0.19 kg*m^2 flat-plane crank [Real/Estimated]
    inline constexpr double McLaren720SAutoUpMinRpm = 5400.0;          // RPM, light-throttle cruise upshift for 8,000 RPM V8 [Tuned]
    inline constexpr double McLaren720SAutoDownBaseRpm = 4200.0;       // RPM, coasting auto-downshift threshold [Real/Tuned]
    inline constexpr double McLaren720SAutoDownLugRpm = 3400.0;        // RPM, mid-corner lugging downshift floor [Real/Tuned]
    inline constexpr double McLaren720SAutoDownBrakeRpm = 5100.0;      // RPM, full-braking downshift threshold [Real/Tuned]
    inline constexpr double McLaren720SAutoDownFirstGearRpm = 3300.0;// RPM, 2->1 hairpin downshift ceiling (~51.8 km/h in 2nd) [Real/Tuned]
    inline constexpr double McLaren720SAutoDownPowerLugRpm = 2800.0;   // RPM, power-on severe lugging recovery downshift floor [Real/Tuned]
    inline constexpr double McLaren720SLaunchPreloadRpm = 4800.0;      // RPM, standstill launch hold for flat-plane TT V8 [Estimated]
    inline constexpr double McLaren720SLaunchClutchEngageRpm = 5200.0; // RPM, launch clutch engagement ceiling keeping twin-scrolls spooled [Real/Tuned]
    inline constexpr double McLaren720SLaunchClutchFullSpeedMps = 12.0;// m/s, 1st-gear full launch clutch lockup speed [Real/Tuned]
    inline constexpr double McLaren720SLsdLockCapNm = 660.0;           // N*m, legacy shift-tuning LSD cap constant (live Drexler LSD consumes FGt3DiffTable::LockCapNm) [Estimated]
    inline constexpr double McLaren720STcTargetSlipRatio = 0.122;      // dimensionless, agile 58% rear-weight exit slip target [Real/Tuned]
    inline constexpr double McLaren720SDefaultTc2Level = 0.46;         // dimensionless, low-tier TC2 severity [Real/Tuned]
    inline constexpr double McLaren720SMedTc2Level = 0.61;             // dimensionless, medium-tier TC2 severity [Real/Tuned]
    inline constexpr double McLaren720SHighTc2Level = 0.76;            // dimensionless, high-tier TC2 severity [Real/Tuned]
    inline constexpr double McLaren720STcIgnitionCutPeriodS = 0.018;    // s, 18 ms crisp flat-plane V8 ignition-cut period [Real/Estimated]

    // [Real/Estimated] Shared deterministic twin-turbo boost ODE guards (active strictly when bTurbocharged == true):
    inline constexpr double TurboMinSpoolFlowScale = 0.45;             // dimensionless, lower bound on low-RPM exhaust spool rate scaling
    inline constexpr double TurboShiftCutDumpTauScale = 4.0;           // dimensionless, flat-shift anti-lag holds turbine speed across 33-38 ms upshift cuts

    // [Real/Estimated] Option B FIA Grade 1 pea-gravel external plowing / bulldozing drag constants
    // (FIA Appendix O 200-300 mm washed river pea-gravel deceleration beds):
    // Applied OUTSIDE tire adhesion circle (remains additive under full braking!), speed-ramped
    // from playable straight-wheel escape (0.14 + Crr 0.060 = 0.20 g < GT3 dirty rear traction)
    // to high-speed bow-wave plowing (0.34 -> ~0.56-0.63 g GT3 off-brake decel at 150 km/h,
    // shedding ~21-24 km/h over 40 m), with yaw bulldozing (+85% sin^2(alpha)) & spin digging (+35%).
    inline constexpr double GravelPlowLowSpeedCoeff = 0.14;           // dimensionless, low-speed straight-wheel escape plowing coeff
    inline constexpr double GravelPlowHighSpeedCoeff = 0.34;          // dimensionless, high-speed granular bow-wave plowing coeff
    inline constexpr double GravelPlowRampStartMps = 2.0;             // m/s (7.2 km/h), low-to-high speed plowing ramp onset
    inline constexpr double GravelPlowRampFullMps = 18.0;             // m/s (64.8 km/h), full high-speed plowing ramp speed
    inline constexpr double GravelPlowYawFactor = 0.85;               // dimensionless, lateral bulldozing multiplier on sin^2(alpha)
    inline constexpr double GravelPlowSpinDigOnset = 0.25;            // dimensionless, wheelspin slip ratio excavation onset
    inline constexpr double GravelPlowSpinDigFull = 0.80;             // dimensionless, wheelspin slip ratio excavation saturation
    inline constexpr double GravelPlowSpinDigGain = 0.35;             // dimensionless, max extra drag from paddlewheel excavation
    inline constexpr double GravelPlowDirSmoothMps = 0.60;            // m/s, zero-crossing sign ramp matching RollingN
    inline constexpr double GrassLooseSurfaceBlend = 0.45;            // dimensionless, partial loose-surface MF6.2 blend on grass
    inline constexpr double GravelSu7PeakSlipAngleRad = 0.31415926535897932; // rad (18.0 deg), SU7 loose-gravel peak slip angle

    // Pure external granular plowing drag (N, signed in wheel rolling direction; 0 when GravelFrac == 0).
    double ComputeGravelPlowDragN(double GravelFrac, double LoadN, double WheelSpeedMps,
        double SlipAngleRad, double WheelSlipRatio);

    // [Real/Tuned] Physics 1.0 Bosch MS6.4 soft-retard + rhythmic 32 Hz FIA GT3 rev limiter constants
    // (revives FVehicleState::LimiterPhase and replaces legacy 130 RPM binary bang-bang cut):
    inline constexpr double Gt3LimiterSoftBandRpm = 90.0;          // RPM, pre-redline progressive ignition-retard zone [Redline-90, Redline-24], strictly above every GT3 UpshiftRpm [Real]
    inline constexpr double Gt3LimiterSoftMinScale = 0.86;         // dimensionless, torque retention at top of soft retard zone before hard cylinder cut [Real/Estimated]
    inline constexpr double Gt3LimiterHardEngageMarginRpm = 24.0;  // RPM, hard rhythmic cut latch engagement margin below redline (keeps crank <= Redline even at 60 Hz) [Real/Estimated]
    inline constexpr double Gt3LimiterHardReleaseBandRpm = 72.0;   // RPM, compact motorsport hard-cut release band (48 RPM hysteresis yielding 45-60 RPM ripple across all 5 GT3s) [Real/Tuned]
    inline constexpr double Gt3LimiterFreqHz = 32.0;               // Hz, Bosch MS6.4 rhythmic cylinder-cut oscillator frequency (31.25 ms period, inside 30-33 Hz) [Real]
    inline constexpr double Gt3LimiterCutDutyCycle = 0.78;         // dimensionless, full-cut fraction of each 32 Hz limiter cycle [Real/Estimated]
    inline constexpr double Gt3LimiterPulseFireScale = 0.10;       // dimensionless, partial-cylinder firing burst fraction during 22% rhythmic fire window (avg 2.2% < mechanical drag) [Real/Estimated]
    inline constexpr double Gt3LimiterOverSpeedCutRpm = 15.0;      // RPM, all-cylinder hard cut ceiling above redline bounding free-rev overspeed [Real/Estimated]

    // [Real/Estimated] Physics 1.0 per-car FIA GT3 progressive DBW throttle maps (retiring uniform
    // EV pedal curve on GT3) & physically calibrated coast engine braking (mechanical friction +
    // closed-throttle manifold pumping vacuum loss, differentiating NA V10/Flat-6/6.2 V8 vs TT I6/TT V8).
    namespace Gt3PowertrainConstants
    {
        inline constexpr double PumpingReliefThrottle = 0.85;      // dimensionless, throttle opening where intake manifold vacuum pumping loss vanishes [Real/Estimated]
        inline constexpr double MinThrottleTauS = 0.005;           // s, numerical stability floor for electronic throttle-body lag [Estimated]
        inline constexpr double KrpmScale = 0.001;                 // kRPM/RPM, unit conversion factor for linear-RPM engine drag slopes [Real]

        // Lamborghini Huracan GT3 EVO2 (5.2L NA V10, dual plenum):
        inline constexpr double HuracanDbwLinear = 0.66;           // dimensionless, direct NA V10 linear pedal gain (0.415 @ 50%) [Real/Tuned]
        inline constexpr double HuracanThrottleTauS = 0.017;       // s, 17 ms dual-plenum NA V10 DBW lag [Real/Estimated]
        inline constexpr double HuracanMechFrictionBaseNm = 9.5;   // N*m, 10-cylinder bearing/ring/dry-sump base friction [Real/Estimated]
        inline constexpr double HuracanMechFrictionPerKrpm = 1.10; // N*m/kRPM, 5.2L V10 viscous mechanical friction slope [Real/Estimated]
        inline constexpr double HuracanPumpingBaseNm = 14.0;       // N*m, 5.2L V10 closed-throttle base pumping drag [Real/Estimated]
        inline constexpr double HuracanPumpingPerKrpm = 6.20;      // N*m/kRPM, 5.2L V10 high-RPM overrun vacuum drag slope [Real/Estimated]

        // Porsche 911 GT3 R 992 (4.2L NA Flat-6, 6x individual throttle bodies):
        inline constexpr double Porsche992DbwLinear = 0.72;        // dimensionless, sharpest motorsport ITB linear pedal gain (0.430 @ 50%) [Real/Tuned]
        inline constexpr double Porsche992ThrottleTauS = 0.016;    // s, 16 ms rapid 4.2L ITB actuation lag [Real/Estimated]
        inline constexpr double Porsche992MechFrictionBaseNm = 7.5;// N*m, 6-cylinder boxer low-friction base drag [Real/Estimated]
        inline constexpr double Porsche992MechFrictionPerKrpm = 0.85; // N*m/kRPM, 4.2L flat-6 viscous friction slope [Real/Estimated]
        inline constexpr double Porsche992PumpingBaseNm = 10.5;    // N*m, 4.2L flat-6 closed-throttle base pumping drag [Real/Estimated]
        inline constexpr double Porsche992PumpingPerKrpm = 5.20;   // N*m/kRPM, 4.2L ITB high-RPM overrun vacuum drag slope [Real/Estimated]

        // Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane V8 M159):
        inline constexpr double MercedesAmgDbwLinear = 0.58;       // dimensionless, 635 Nm NA V8 progressive-linear pedal gain (0.395 @ 50%) [Real/Tuned]
        inline constexpr double MercedesAmgThrottleTauS = 0.019;   // s, 19 ms large-bore 6.2L NA V8 DBW lag [Real/Estimated]
        inline constexpr double MercedesAmgMechFrictionBaseNm = 11.0; // N*m, heavy 6.2L V8 reciprocating/accessory base friction [Real/Estimated]
        inline constexpr double MercedesAmgMechFrictionPerKrpm = 1.40;// N*m/kRPM, 6.2L V8 mechanical friction slope [Real/Estimated]
        inline constexpr double MercedesAmgPumpingBaseNm = 18.0;   // N*m, largest-displacement 6.2L V8 base pumping drag [Real/Estimated]
        inline constexpr double MercedesAmgPumpingPerKrpm = 8.80;  // N*m/kRPM, 6.2L V8 strong overrun engine braking slope [Real/Estimated]

        // BMW M4 GT3 (3.0L Twin-Turbo Inline-6 P58, 650 Nm):
        inline constexpr double BmwM4DbwLinear = 0.44;             // dimensionless, progressive TT torque-demand DBW for 650 Nm exit control (0.360 @ 50%) [Real/Tuned]
        inline constexpr double BmwM4ThrottleTauS = 0.024;         // s, 24 ms P58 TT boost-coordinated DBW lag [Real/Estimated]
        inline constexpr double BmwM4MechFrictionBaseNm = 7.0;     // N*m, compact 3.0L I6 base mechanical friction [Real/Estimated]
        inline constexpr double BmwM4MechFrictionPerKrpm = 0.80;   // N*m/kRPM, 3.0L I6 viscous friction slope [Real/Estimated]
        inline constexpr double BmwM4PumpingBaseNm = 8.5;          // N*m, low-CR 3.0L turbo base overrun pumping drag [Real/Estimated]
        inline constexpr double BmwM4PumpingPerKrpm = 4.60;        // N*m/kRPM, lightest 3.0L TT I6 overrun drag slope [Real/Estimated]

        // McLaren 720S GT3 (4.0L Flat-Plane Twin-Turbo V8 M840T):
        inline constexpr double McLaren720SDbwLinear = 0.48;       // dimensionless, progressive TT V8 torque-demand DBW (0.370 @ 50%) [Real/Tuned]
        inline constexpr double McLaren720SThrottleTauS = 0.022;   // s, 22 ms twin-scroll TT V8 DBW lag [Real/Estimated]
        inline constexpr double McLaren720SMechFrictionBaseNm = 8.0;  // N*m, 4.0L flat-plane V8 base mechanical friction [Real/Estimated]
        inline constexpr double McLaren720SMechFrictionPerKrpm = 0.85;// N*m/kRPM, 4.0L flat-plane V8 friction slope [Real/Estimated]
        inline constexpr double McLaren720SPumpingBaseNm = 9.5;    // N*m, low-CR 4.0L TT V8 base overrun pumping drag [Real/Estimated]
        inline constexpr double McLaren720SPumpingPerKrpm = 5.00;  // N*m/kRPM, 4.0L TT V8 overrun pumping drag slope [Real/Estimated]
    }

    // Per-vehicle GT3 DBW throttle map & physical coast engine-braking calibration POD.
    struct FPowertrainCalibration
    {
        double DbwLinear = Gt3PowertrainConstants::HuracanDbwLinear;
        double ThrottleBodyTauS = Gt3PowertrainConstants::HuracanThrottleTauS;
        double MechFrictionBaseNm = Gt3PowertrainConstants::HuracanMechFrictionBaseNm;
        double MechFrictionPerKrpm = Gt3PowertrainConstants::HuracanMechFrictionPerKrpm;
        double PumpingBaseNm = Gt3PowertrainConstants::HuracanPumpingBaseNm;
        double PumpingPerKrpm = Gt3PowertrainConstants::HuracanPumpingPerKrpm;
        double PumpingReliefThrottle = Gt3PowertrainConstants::PumpingReliefThrottle;
        bool bConfigured = false;

        // Progressive DBW torque-demand map: Demand(0) == 0, Demand(1) == 1, strictly monotone C^inf.
        double EvaluateThrottleMap(double PedalNorm) const
        {
            const double P = FMath::Clamp(FMath::IsFinite(PedalNorm) ? PedalNorm : 0., 0., 1.);
            const double Lin = FMath::Clamp(DbwLinear, 0., 1.);
            const double Quad = 1. - Lin;
            return P * (Lin + Quad * P);
        }

        // Physical engine drag: mechanical friction (constant + linear RPM) +
        // intake manifold pumping vacuum loss (smoothly tapering to 0 at WOT).
        double EvaluateCoastDragNm(double Rpm, double ThrottleActual) const
        {
            static constexpr double MinPumpingReliefThrottle = 0.1; // dimensionless, smoothstep span floor [Tuned]
            const double Krpm = FMath::Max(0., FMath::IsFinite(Rpm) ? Rpm : 0.) * Gt3PowertrainConstants::KrpmScale;
            const double MechNm = MechFrictionBaseNm + MechFrictionPerKrpm * Krpm;
            const double PumpFullNm = PumpingBaseNm + PumpingPerKrpm * Krpm;
            const double Thr = FMath::Clamp(FMath::IsFinite(ThrottleActual) ? ThrottleActual : 0., 0., 1.);
            const double PumpClosedFrac = 1. - FMath::SmoothStep(0., FMath::Max(MinPumpingReliefThrottle, PumpingReliefThrottle), Thr);
            return FMath::Max(0., MechNm + PumpFullNm * PumpClosedFrac);
        }

        static FPowertrainCalibration HuracanGt3()
        {
            using namespace Gt3PowertrainConstants;
            return { HuracanDbwLinear, HuracanThrottleTauS, HuracanMechFrictionBaseNm,
                HuracanMechFrictionPerKrpm, HuracanPumpingBaseNm, HuracanPumpingPerKrpm,
                Gt3PowertrainConstants::PumpingReliefThrottle, true };
        }

        static FPowertrainCalibration Porsche992Gt3R()
        {
            using namespace Gt3PowertrainConstants;
            return { Porsche992DbwLinear, Porsche992ThrottleTauS, Porsche992MechFrictionBaseNm,
                Porsche992MechFrictionPerKrpm, Porsche992PumpingBaseNm, Porsche992PumpingPerKrpm,
                Gt3PowertrainConstants::PumpingReliefThrottle, true };
        }

        static FPowertrainCalibration MercedesAmgGt3Evo()
        {
            using namespace Gt3PowertrainConstants;
            return { MercedesAmgDbwLinear, MercedesAmgThrottleTauS, MercedesAmgMechFrictionBaseNm,
                MercedesAmgMechFrictionPerKrpm, MercedesAmgPumpingBaseNm, MercedesAmgPumpingPerKrpm,
                Gt3PowertrainConstants::PumpingReliefThrottle, true };
        }

        static FPowertrainCalibration BmwM4Gt3()
        {
            using namespace Gt3PowertrainConstants;
            return { BmwM4DbwLinear, BmwM4ThrottleTauS, BmwM4MechFrictionBaseNm,
                BmwM4MechFrictionPerKrpm, BmwM4PumpingBaseNm, BmwM4PumpingPerKrpm,
                Gt3PowertrainConstants::PumpingReliefThrottle, true };
        }

        static FPowertrainCalibration McLaren720SGt3()
        {
            using namespace Gt3PowertrainConstants;
            return { McLaren720SDbwLinear, McLaren720SThrottleTauS, McLaren720SMechFrictionBaseNm,
                McLaren720SMechFrictionPerKrpm, McLaren720SPumpingBaseNm, McLaren720SPumpingPerKrpm,
                Gt3PowertrainConstants::PumpingReliefThrottle, true };
        }

        static FPowertrainCalibration ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::Porsche992Gt3R:
                return Porsche992Gt3R();
            case ETourVehicleId::MercedesAmgGt3Evo:
                return MercedesAmgGt3Evo();
            case ETourVehicleId::BmwM4Gt3:
                return BmwM4Gt3();
            case ETourVehicleId::McLaren720SGt3:
                return McLaren720SGt3();
            case ETourVehicleId::HuracanGt3:
            default:
                return HuracanGt3();
            }
        }
    };

    // Inline POD engine full-load torque curve (zero heap allocation inside 960 Hz Chaos callback).
    struct FRpmTorquePoint
    {
        double Rpm = 0.;
        double TorqueNm = 0.;
    };

    // Physics 1.0 zero-allocation C^1 Fritsch-Carlson monotone cubic (PCHIP) torque curve.
    struct FEngineTorqueCurve
    {
        static constexpr int32 MaxPoints = 16;
        static constexpr double MinKnotSpacingRpm = 1.e-9; // RPM, knot spacing division guard [Estimated]
        static constexpr double PchipSlopeClampFactor = 3.; // dimensionless, Fritsch-Carlson overshoot guard [Real]
        static constexpr double HermiteQuadCoeff = 3.;      // dimensionless, cubic Hermite basis t^2 coeff [Real]
        static constexpr double HermiteDerivQuadCoeff = 6.; // dimensionless, cubic Hermite derivative coeff [Real]
        static constexpr double HermiteDerivLinCoeff = 4.;  // dimensionless, cubic Hermite derivative coeff [Real]
        FRpmTorquePoint Points[MaxPoints] = {};
        double Slopes[MaxPoints] = {};
        int32 Count = 0;
        bool bSlopesValid = false;

        // Precomputes shape-preserving Fritsch-Carlson PCHIP tangent slopes (N <= 16, zero heap alloc).
        void BuildSlopes()
        {
            for (int32 I = 0; I < MaxPoints; ++I) Slopes[I] = 0.;
            const int32 N = FMath::Clamp(Count, 0, MaxPoints);
            Count = N;
            bSlopesValid = false;
            if (N < 2) return;

            double H[MaxPoints] = {};
            double D[MaxPoints] = {};
            for (int32 I = 0; I < N - 1; ++I)
            {
                H[I] = Points[I + 1].Rpm - Points[I].Rpm;
                D[I] = (H[I] > MinKnotSpacingRpm)
                    ? ((Points[I + 1].TorqueNm - Points[I].TorqueNm) / H[I])
                    : 0.;
            }

            if (N == 2)
            {
                Slopes[0] = Slopes[1] = D[0];
                bSlopesValid = true;
                return;
            }

            auto EndSlope = [](double H0, double H1, double D0, double D1) -> double
            {
                if (!(H0 > MinKnotSpacingRpm) || !(H1 > MinKnotSpacingRpm)) return 0.;
                double M = ((2. * H0 + H1) * D0 - H0 * D1) / (H0 + H1);
                if (M * D0 <= 0.) M = 0.;
                else if (D0 * D1 <= 0. && FMath::Abs(M) > PchipSlopeClampFactor * FMath::Abs(D0))
                    M = PchipSlopeClampFactor * D0;
                return M;
            };

            Slopes[0] = EndSlope(H[0], H[1], D[0], D[1]);
            Slopes[N - 1] = EndSlope(H[N - 2], H[N - 3], D[N - 2], D[N - 3]);
            for (int32 I = 1; I < N - 1; ++I)
            {
                if (D[I - 1] * D[I] <= 0.)
                {
                    Slopes[I] = 0.;
                }
                else
                {
                    const double W1 = 2. * H[I] + H[I - 1];
                    const double W2 = H[I] + 2. * H[I - 1];
                    Slopes[I] = (W1 + W2) / (W1 / D[I - 1] + W2 / D[I]);
                }
            }
            bSlopesValid = true;
        }

        double Evaluate(double Rpm) const
        {
            if (Count <= 0 || !FMath::IsFinite(Rpm)) return 0.;
            if (Count == 1 || Rpm <= Points[0].Rpm) return Points[0].TorqueNm;
            if (Rpm >= Points[Count - 1].Rpm) return Points[Count - 1].TorqueNm;
            for (int32 K = 0; K < Count - 1; ++K)
            {
                if (Rpm <= Points[K + 1].Rpm)
                {
                    const double H = Points[K + 1].Rpm - Points[K].Rpm;
                    if (!(H > MinKnotSpacingRpm)) return Points[K].TorqueNm;
                    const double T = (Rpm - Points[K].Rpm) / H;
                    if (!bSlopesValid)
                    {
                        return FMath::Lerp(Points[K].TorqueNm, Points[K + 1].TorqueNm, T);
                    }
                    const double T2 = T * T;
                    const double T3 = T2 * T;
                    const double H00 = 2. * T3 - HermiteQuadCoeff * T2 + 1.;
                    const double H10 = T3 - 2. * T2 + T;
                    const double H01 = -2. * T3 + HermiteQuadCoeff * T2;
                    const double H11 = T3 - T2;
                    const double Val = H00 * Points[K].TorqueNm + H10 * H * Slopes[K]
                        + H01 * Points[K + 1].TorqueNm + H11 * H * Slopes[K + 1];
                    return FMath::Max(0., Val);
                }
            }
            return Points[Count - 1].TorqueNm;
        }

        // Exact analytical C^1 derivative d(TorqueNm)/d(Rpm) for PCHIP verification tests.
        double EvaluateDerivative(double Rpm) const
        {
            if (Count < 2 || !FMath::IsFinite(Rpm)) return 0.;
            if (Rpm <= Points[0].Rpm || Rpm >= Points[Count - 1].Rpm) return 0.;
            for (int32 K = 0; K < Count - 1; ++K)
            {
                if (Rpm <= Points[K + 1].Rpm)
                {
                    const double H = Points[K + 1].Rpm - Points[K].Rpm;
                    if (!(H > MinKnotSpacingRpm)) return 0.;
                    if (!bSlopesValid)
                    {
                        return (Points[K + 1].TorqueNm - Points[K].TorqueNm) / H;
                    }
                    const double T = (Rpm - Points[K].Rpm) / H;
                    const double T2 = T * T;
                    const double Dh00 = HermiteDerivQuadCoeff * T2 - HermiteDerivQuadCoeff * T;
                    const double Dh10 = HermiteQuadCoeff * T2 - HermiteDerivLinCoeff * T + 1.;
                    const double Dh01 = -HermiteDerivQuadCoeff * T2 + HermiteDerivQuadCoeff * T;
                    const double Dh11 = HermiteQuadCoeff * T2 - 2. * T;
                    return (Dh00 * Points[K].TorqueNm + Dh01 * Points[K + 1].TorqueNm) / H
                        + Dh10 * Slopes[K] + Dh11 * Slopes[K + 1];
                }
            }
            return 0.;
        }

        static FEngineTorqueCurve HuracanGt3V10()
        {
            FEngineTorqueCurve C;
            static constexpr FRpmTorquePoint V10[13] = {
                {1000., 330.}, {2000., 385.}, {3000., 445.}, {4000., 502.},
                {5000., 542.}, {5750., 554.}, {6500., 544.}, {7000., 539.},
                {7500., 535.5}, {7800., 520.}, {8000., 504.}, {8250., 480.},
                {8700., 418.}
            };
            C.Count = 13;
            for (int32 I = 0; I < C.Count; ++I) C.Points[I] = V10[I];
            C.BuildSlopes();
            return C;
        }

        static FEngineTorqueCurve Porsche992Flat6()
        {
            FEngineTorqueCurve C;
            static constexpr FRpmTorquePoint Flat6[14] = {
                {1000., 249.}, {2000., 300.}, {3000., 361.}, {4000., 420.},
                {5000., 462.}, {6000., 487.}, {Porsche992BoPPeakTorqueRpm, Porsche992BoPPeakTorqueNm},
                {7500., 498.}, {8000., 497.}, {Porsche992BoPPeakPowerRpm, Porsche992BoPPeakPowerTorqueNm},
                {8750., 451.}, {9000., 435.}, {Porsche992RedlineRpm, 414.}, {9400., 380.}
            };
            C.Count = 14;
            for (int32 I = 0; I < C.Count; ++I) C.Points[I] = Flat6[I];
            C.BuildSlopes();
            return C;
        }

        static FEngineTorqueCurve MercedesAmgV8()
        {
            FEngineTorqueCurve C;
            static constexpr FRpmTorquePoint AmgV8[12] = {
                {1000., 455.}, {2000., 530.}, {3000., 590.}, {4000., 625.},
                {MercedesAmgBoPPeakTorqueRpm, MercedesAmgBoPPeakTorqueNm},
                {5500., 632.0}, {6000., 628.0}, {6500., 625.0},
                {MercedesAmgBoPPeakPowerRpm, MercedesAmgBoPPeakPowerTorqueNm},
                {7000., 579.}, {MercedesAmgRedlineRpm, 552.}, {7400., 504.}
            };
            C.Count = 12;
            for (int32 I = 0; I < C.Count; ++I) C.Points[I] = AmgV8[I];
            C.BuildSlopes();
            return C;
        }

        static FEngineTorqueCurve BmwM4TurboI6()
        {
            FEngineTorqueCurve C;
            static constexpr FRpmTorquePoint M4I6[13] = {
                {1000., 390.}, {2000., 495.}, {3000., 590.}, {3800., 640.},
                {BmwM4BoPPeakTorqueRpm, BmwM4BoPPeakTorqueNm},
                {5200., 646.}, {5800., 639.}, {6300., 634.},
                {BmwM4BoPPeakPowerRpm, BmwM4BoPPeakPowerTorqueNm},
                {6900., 577.}, {7050., 558.}, {BmwM4RedlineRpm, 524.}, {7500., 478.}
            };
            C.Count = 13;
            for (int32 I = 0; I < C.Count; ++I) C.Points[I] = M4I6[I];
            C.BuildSlopes();
            return C;
        }

        static FEngineTorqueCurve McLaren720STurboV8()
        {
            FEngineTorqueCurve C;
            static constexpr FRpmTorquePoint MacV8[13] = {
                {1000., 298.}, {2000., 388.}, {3000., 484.}, {4000., 559.},
                {McLaren720SBoPPeakTorqueRpm, McLaren720SBoPPeakTorqueNm},
                {5600., 579.}, {6200., 566.}, {6700., 551.},
                {McLaren720SBoPPeakPowerRpm, McLaren720SBoPPeakPowerTorqueNm},
                {7500., 495.}, {7750., 478.}, {McLaren720SRedlineRpm, 456.}, {8200., 416.}
            };
            C.Count = 13;
            for (int32 I = 0; I < C.Count; ++I) C.Points[I] = MacV8[I];
            C.BuildSlopes();
            return C;
        }

        static FEngineTorqueCurve ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::Porsche992Gt3R:
                return Porsche992Flat6();
            case ETourVehicleId::MercedesAmgGt3Evo:
                return MercedesAmgV8();
            case ETourVehicleId::BmwM4Gt3:
                return BmwM4TurboI6();
            case ETourVehicleId::McLaren720SGt3:
                return McLaren720STurboV8();
            case ETourVehicleId::HuracanGt3:
            default:
                return HuracanGt3V10();
            }
        }
    };

    // Physics 1.2 Pillar 2A: Single-source compile-time Drexler multi-plate mechanical LSD table
    // for all 5 FIA GT3 vehicles (zero runtime allocation). Preserves validated PreloadNm /
    // PowerLock / CoastLock ramp values while fixing oil-bath clutch-pack viscous shear
    // (6.0 N*m/(rad/s)), C^infinity tanh engagement reference speed (1.8-2.3 rad/s), and
    // 2nd-gear exit locking torque ceilings (1020-1120 N*m).
    inline constexpr double Gt3DrexlerViscousNmPerRadS = 6.0;         // N*m/(rad/s), [Real/Estimated] Drexler oil-bath carbon/sintered multi-plate viscous shear

    struct FGt3DiffProfile
    {
        ETourVehicleId VehicleId;
        double PreloadNm;         // N*m, [Real/Tuned] static clutch-pack preload
        double PowerLock;         // dimensionless, [Real/Tuned] drive-side ramp lock fraction
        double CoastLock;         // dimensionless, [Real/Tuned] overrun/trail-braking ramp lock fraction
        double ViscousNmPerRadS;  // N*m/(rad/s), [Real/Estimated] oil-bath multi-plate viscous shear
        double LockSpeedRefRadS;  // rad/s, [Real/Tuned] C^infinity tanh engagement reference wheel-speed diff
        double LockCapNm;         // N*m, [Real/Estimated] clutch-pack peak locking torque ceiling
    };

    struct FGt3DiffTable
    {
        static constexpr int32 NumVehicles = 5;
        static constexpr FGt3DiffProfile Entries[NumVehicles] = {
            // Lamborghini Huracan GT3 EVO2 (42/58 mid-V10)
            { ETourVehicleId::HuracanGt3,         90.0, 0.45, 0.60, Gt3DrexlerViscousNmPerRadS, 2.0, 1050.0 },
            // Porsche 911 GT3 R (992) (39/61 rear-Flat6)
            { ETourVehicleId::Porsche992Gt3R,    100.0, 0.50, 0.55, Gt3DrexlerViscousNmPerRadS, 1.8, 1120.0 },
            // Mercedes-AMG GT3 Evo (51/49 front-mid V8)
            { ETourVehicleId::MercedesAmgGt3Evo,  85.0, 0.42, 0.52, Gt3DrexlerViscousNmPerRadS, 2.2, 1020.0 },
            // BMW M4 GT3 (50/50 front-TT I6)
            { ETourVehicleId::BmwM4Gt3,           88.0, 0.44, 0.54, Gt3DrexlerViscousNmPerRadS, 2.3, 1040.0 },
            // McLaren 720S GT3 (42/58 mid-TT V8)
            { ETourVehicleId::McLaren720SGt3,     92.0, 0.46, 0.58, Gt3DrexlerViscousNmPerRadS, 1.9, 1060.0 },
        };

        static constexpr const FGt3DiffProfile& Find(ETourVehicleId VehicleId)
        {
            for (int32 I = 0; I < NumVehicles; ++I)
            {
                if (Entries[I].VehicleId == VehicleId)
                    return Entries[I];
            }
            return Entries[0]; // Default fallback: Huracan GT3 EVO2
        }
    };

    // Physics 1.4 Pillar 1A: Compile-time FIA GT3 driveline inertia & half-shaft/mount torsional
    // compliance truth table (zero runtime allocation; SU7 EV remains locked at FSpec::WheelInertiaKgM2 = 1.2).
    inline constexpr double Gt3DrivelineMinDampingRatio = 0.72;        // dimensionless, overdamped floor ensuring step overshoot <= 2.5% [Real/Tuned]
    inline constexpr double Gt3DrivelineNominalDampingRatio = 0.78;    // dimensionless, target damping ratio (analytic overshoot <= 2.0%) [Real/Tuned]
    inline constexpr double Gt3DrivelineDirectElasticShare = 0.45;     // dimensionless, Standard Linear Solid (Zener) direct steel half-shaft elastic torque path (pure step overshoot <= 0.9%) [Real/Estimated]
    inline constexpr double Gt3DrivelineAbsIsoFreqHz = 53.0;           // Hz, Bosch M5 solenoid valve bandwidth 1/(2*pi*3 ms) for elastic half-shaft high-frequency isolation [Real/Estimated]
    inline constexpr double Gt3DrivelineMinStiffnessNmPerRad = 5000.0; // N*m/rad, positive stiffness guard [Tuned]
    inline constexpr double Gt3DrivelineMinReducedInertiaKgM2 = 0.25;  // kg*m^2, reduced axle inertia stability floor [Tuned]
    inline constexpr double Gt3DrivelineMaxTwistRad = 0.60;            // rad (~34 deg), physical half-shaft twist clamp [Tuned]

    struct FGt3DrivelineProfile
    {
        ETourVehicleId VehicleId;
        double FrontWheelInertiaKgM2;      // kg*m^2, 305 slick + 380 mm cast-iron rotor + hub [Real/Estimated]
        double RearWheelInertiaKgM2;       // kg*m^2, 325/335 slick + 355 mm rotor + half-shaft/CV [Real/Estimated]
        double TorsionalStiffnessNmPerRad; // N*m/rad, half-shaft + transaxle mount stiffness (14.8-15.9 Hz in 2nd) [Real/Estimated]
        double TorsionalDampingRatio;      // dimensionless, zeta_t = 0.78 (overshoot <= 2.0%, zero gear shunt) [Real/Tuned]
    };

    struct FGt3DrivelineTable
    {
        static constexpr int32 NumVehicles = 5;
        static constexpr FGt3DrivelineProfile Entries[NumVehicles] = {
            // Lamborghini Huracan GT3 EVO2: 1.18 / 1.46 kg*m^2, K_t = 21.0 kN*m/rad (14.8 Hz in 2nd)
            { ETourVehicleId::HuracanGt3,         1.18, 1.46, 21000.0, Gt3DrivelineNominalDampingRatio },
            // Porsche 911 GT3 R (992): 1.15 / 1.50 kg*m^2, K_t = 22.5 kN*m/rad (15.1 Hz in 2nd)
            { ETourVehicleId::Porsche992Gt3R,     1.15, 1.50, 22500.0, Gt3DrivelineNominalDampingRatio },
            // Mercedes-AMG GT3 Evo: 1.22 / 1.52 kg*m^2, K_t = 24.0 kN*m/rad (15.7 Hz in 2nd)
            { ETourVehicleId::MercedesAmgGt3Evo,  1.22, 1.52, 24000.0, Gt3DrivelineNominalDampingRatio },
            // BMW M4 GT3: 1.22 / 1.52 kg*m^2, K_t = 22.0 kN*m/rad (15.4 Hz in 2nd)
            { ETourVehicleId::BmwM4Gt3,           1.22, 1.52, 22000.0, Gt3DrivelineNominalDampingRatio },
            // McLaren 720S GT3: 1.15 / 1.44 kg*m^2, K_t = 23.0 kN*m/rad (15.9 Hz in 2nd)
            { ETourVehicleId::McLaren720SGt3,     1.15, 1.44, 23000.0, Gt3DrivelineNominalDampingRatio },
        };

        static constexpr const FGt3DrivelineProfile& Find(ETourVehicleId VehicleId)
        {
            for (int32 I = 0; I < NumVehicles; ++I)
            {
                if (Entries[I].VehicleId == VehicleId)
                    return Entries[I];
            }
            return Entries[0];
        }
    };

    // Physics 1.4 Pillar 1A: 2-scalar zero-allocation 1-DOF elastic half-shaft & transaxle mount state.
    struct FDrivelineTorsionState
    {
        double TwistRad = 0.;     // rad, instantaneous elastic half-shaft/mount twist angle
        double TwistVelRadS = 0.; // rad/s, elastic twist angular velocity

        void Reset()
        {
            TwistRad = 0.;
            TwistVelRadS = 0.;
        }
    };

    // Physics 1.4 Pillar 1B: FIA GT3 dirty-air slipstream wake brake cooling attenuation.
    // At DraftFactor = 0.80, reduces convective brake duct airflow by 28.8% (matching -32% wake dynamic pressure
    // and raising Monza 3-stop disc temps ~+16..+22 C); strictly 0-ULP when AeroDraft == 0 or SU7 EV.
    inline constexpr double Gt3WakeBrakeCoolingLoss = 0.36; // dimensionless, fractional cooling airflow loss at DraftFactor = 1.0 [Real/Estimated]

    // Physics 1.4 Pillar 1C: Compile-time FIA GT3 fuel cell geometry & BSFC endurance truth table.
    // Strictly opt-in via FVehicleState::FuelStint.bEnabled (default false => 0-ULP inactive).
    inline constexpr double FuelBsfcGPerKwhToKgPerJ = 1.0 / 3.6e9; // (kg/J)/(g/kWh), exact SI conversion [Real]
    inline constexpr double FuelMinEffectiveMassKg = 100.0;        // kg, positive denominator guard for CG blend [Tuned]
    inline constexpr double FuelMaxTankCapacityKg = 150.0;         // kg, safety ceiling for fuel mass clamp [Tuned]

    struct FGt3FuelTankProfile
    {
        ETourVehicleId VehicleId;
        double TankXFromFrontM;    // m, fuel cell longitudinal CG behind front axle [Real/Estimated]
        double TankZM;             // m, fuel cell vertical CG height above road [Real/Estimated]
        double TankCapacityKg;     // kg, FIA GT3 homologated cell capacity (~115-120 L * 0.74 kg/L) [Real]
        double BsfcGPerKwh;        // g/kWh, full-load brake specific fuel consumption [Real/Estimated]
        double IdleFuelRateKgPerS; // kg/s, idle/overrun minimum fuel mass flow rate [Real/Estimated]
    };

    struct FGt3FuelTankTable
    {
        static constexpr int32 NumVehicles = 5;
        static constexpr FGt3FuelTankProfile Entries[NumVehicles] = {
            // Huracan GT3 EVO2: mid-firewall cell (1.42 m, 0.35 m), +60 kg -> dCgX = -5.2 mm
            { ETourVehicleId::HuracanGt3,         1.42, 0.35, 88.8, 265.0, 0.00055 },
            // Porsche 911 GT3 R (992): front-trunk cell (0.58 m, 0.34 m), +60 kg -> dCgX = -42.0 mm
            { ETourVehicleId::Porsche992Gt3R,     0.58, 0.34, 87.3, 260.0, 0.00050 },
            // Mercedes-AMG GT3 Evo: rear-mid cell (1.95 m, 0.37 m), +60 kg -> dCgX = +28.7 mm
            { ETourVehicleId::MercedesAmgGt3Evo,  1.95, 0.37, 88.8, 270.0, 0.00060 },
            // BMW M4 GT3: rear-mid cell (2.12 m, 0.38 m), +60 kg -> dCgX = +28.7 mm
            { ETourVehicleId::BmwM4Gt3,           2.12, 0.38, 88.8, 250.0, 0.00048 },
            // McLaren 720S GT3: mid carbon-tub cell (1.48 m, 0.33 m), +60 kg -> dCgX = -3.0 mm
            { ETourVehicleId::McLaren720SGt3,     1.48, 0.33, 85.1, 255.0, 0.00050 },
        };

        static constexpr const FGt3FuelTankProfile& Find(ETourVehicleId VehicleId)
        {
            for (int32 I = 0; I < NumVehicles; ++I)
            {
                if (Entries[I].VehicleId == VehicleId)
                    return Entries[I];
            }
            return Entries[0];
        }
    };

    // Named SI defaults for FShiftTuning, FVehicleProfile, FBattery, FWheel, FOutput, FVehicleState,
    // and compat rollback (eliminates inline magic floats while keeping SU7 EV 0-ULP bit-exact).
    namespace Constants
    {
        // --- Default Huracan GT3 shift tuning ---
        inline constexpr double HuracanShiftCutDurationS = 0.036;       // s, sequential upshift ignition cut [Real/Estimated]
        inline constexpr double HuracanShiftEngageDurationS = 0.062;    // s, dog-ring engagement ramp [Estimated]
        inline constexpr double HuracanShiftBlipDurationS = 0.080;      // s, downshift auto-blip duration [Real/Estimated]
        inline constexpr double HuracanAutoUpMinRpm = 5600.0;           // RPM, light-throttle upshift floor [Tuned]
        inline constexpr double HuracanAutoDownBaseRpm = 4300.0;        // RPM, coasting auto-downshift threshold [Real/Tuned]
        inline constexpr double HuracanAutoDownLugRpm = 3500.0;         // RPM, mid-corner lugging floor [Real/Tuned]
        inline constexpr double HuracanAutoDownBrakeRpm = 5250.0;       // RPM, heavy-braking downshift threshold [Real/Tuned]
        inline constexpr double HuracanLaunchPreloadRpm = 4800.0;       // RPM, launch hold RPM [Estimated]
        inline constexpr double HuracanLaunchClutchEngageRpm = 3400.0;  // RPM, launch clutch bite RPM [Real/Tuned]
        inline constexpr double HuracanLaunchClutchFullSpeedMps = 7.5;  // m/s, launch clutch full lock speed [Real/Tuned]
        inline constexpr double HuracanLegacyLsdLockCapNm = 650.0;      // N*m, legacy shift-tuning LSD cap [Estimated]

        // --- Default FVehicleProfile geometry & Huracan V10 fallback ---
        inline constexpr double DefaultWheelbaseM = 3.0;                // m, SU7 Ultra reference wheelbase [Real]
        inline constexpr double DefaultCgFromFrontM = 1.55;             // m, SU7 Ultra CG behind front axle [Real]
        inline constexpr double DefaultTrackM = 1.70;                   // m, SU7 Ultra track width [Real]
        inline constexpr double DefaultRearAxleM = 1.45;                // m, SU7 Ultra rear axle distance behind CG [Real]
        inline constexpr double DefaultHalfTrackM = 0.85;               // m, SU7 Ultra half track [Real]
        inline constexpr double DefaultStaticFrontShare = 0.48333333333333334; // dimensionless, RearAxle / Wheelbase [Real]
        inline constexpr double DefaultGt3IdleRpm = 1450.0;             // RPM, Huracan V10 idle speed [Real]
        inline constexpr double DefaultGt3RedlineRpm = 8600.0;          // RPM, Huracan V10 redline [Real]
        inline constexpr double DefaultGt3UpshiftRpm = 8400.0;          // RPM, Huracan V10 upshift target [Real/Tuned]
        inline constexpr double DefaultGt3DownshiftRpm = 4500.0;        // RPM, Huracan V10 nominal downshift [Tuned]
        inline constexpr double DefaultGt3PeakTorqueNm = 554.0;         // N*m, Huracan V10 BoP peak torque [Real/Tuned]
        inline constexpr double DefaultGt3TorquePeakRpm = 5750.0;       // RPM, Huracan V10 peak torque speed [Real]
        inline constexpr double DefaultGt3PeakPowerW = 424743.0;        // W, Huracan V10 BoP peak power [Real/Tuned]
        inline constexpr double DefaultGt3PowerPeakRpm = 7800.0;        // RPM, Huracan V10 peak power speed [Real]
        inline constexpr double DefaultGt3GearRatio1 = 2.85;            // dimensionless, 1st gear ratio [Real/Tuned]
        inline constexpr double DefaultGt3GearRatio2 = 1.95;            // dimensionless, 2nd gear ratio [Real/Tuned]
        inline constexpr double DefaultGt3GearRatio3 = 1.48;            // dimensionless, 3rd gear ratio [Real/Tuned]
        inline constexpr double DefaultGt3GearRatio4 = 1.20;            // dimensionless, 4th gear ratio [Real/Tuned]
        inline constexpr double DefaultGt3GearRatio5 = 1.00;            // dimensionless, 5th gear ratio [Real/Tuned]
        inline constexpr double DefaultGt3GearRatio6 = 0.86;            // dimensionless, 6th gear ratio [Real/Tuned]
        inline constexpr double DefaultGt3FinalDrive = 4.37;            // dimensionless, Huracan final drive [Real/Tuned]
        inline constexpr double DefaultGt3DrivetrainEff = 0.92;         // dimensionless, sequential transaxle efficiency [Estimated]
        inline constexpr double DefaultGt3EngineBrakeNm = 62.0;         // N*m, Huracan V10 nominal engine brake [Estimated]
        inline constexpr double DefaultGt3BaseCdA = 0.95;               // m^2, Huracan GT3 EVO2 base CdA [Real/Tuned]
        inline constexpr double DefaultGt3BaseClA = 2.40;               // m^2, Huracan GT3 EVO2 base ClA [Real/Tuned]
        inline constexpr double DefaultGt3FrontAeroBalance = 0.39;      // dimensionless, Huracan 39/61 aero split [Real/Tuned]
        inline constexpr double DefaultGt3EngineInertiaKgM2 = 0.22;     // kg*m^2, V10 crank + flywheel inertia [Real/Estimated]
        inline constexpr double DefaultGt3ClutchMaxTorqueNm = 950.0;    // N*m, sintered multi-plate clutch cap [Real/Estimated]
        inline constexpr double DefaultGt3ReverseRatio = 2.90;          // dimensionless, reverse gear ratio [Estimated]
        inline constexpr double DefaultTurboSpoolStartRpm = 2200.0;     // RPM, default turbo spool onset [Estimated]
        inline constexpr double DefaultTurboSpoolFullRpm = 3800.0;      // RPM, default turbo full spool [Estimated]
        inline constexpr double DefaultTurboSpoolTauS = 0.14;           // s, default turbo spool lag [Estimated]
        inline constexpr double DefaultTurboDumpTauS = 0.04;            // s, default turbo dump lag [Estimated]
        inline constexpr double MinRearWheelRadiusOverrideM = 0.01;     // m, valid rear wheel radius threshold [Tuned]

        // --- Default battery, telemetry & state values ---
        inline constexpr double DefaultBatterySoc = 0.96;               // dimensionless, initial EV state of charge [Real]
        inline constexpr double DefaultTireWarmTempC = 85.0;            // C, default warm tire telemetry temp [Real]
        inline constexpr double DefaultTireGasRimTempC = 70.0;          // C, default rim/gas cavity telemetry temp [Real]
        inline constexpr double DefaultEffectiveAlphaPeakDeg = 7.16;    // deg, SU7 reference peak slip angle [Real]
        inline constexpr double DefaultColdBrakeTempC = 40.0;           // C, initial brake node temperature [Real]
        inline constexpr double DefaultAbsTargetSlip = 0.10;            // dimensionless, baseline ABS target slip [Estimated]
        inline constexpr double DefaultAeroCopFromFrontM = 1.8;         // m, SU7 reference CoP behind front axle [Real]
        inline constexpr double DefaultEbdFrontShare = 0.668;           // dimensionless, SU7 default EBD front share [Estimated]
        inline constexpr double DefaultAeroRideHeightM = 0.10;          // m, SU7 reference aero ride height [Real]
        inline constexpr double DefaultAeroCoolantTempC = 60.0;         // C, initial aero coolant duct temp [Real]
        inline constexpr double DefaultCombinedLateralYield = 0.15;     // dimensionless, SU7 FrictionEllipse lateral yield [Tuned]
        inline constexpr double DefaultActiveLateralGripScale = 1.016;  // dimensionless, SU7 FrictionEllipse lateral norm offset [Tuned]
        inline constexpr double DefaultLastSyncedTreadC = 78.0;         // C, initial synced tread temp [Real]
        inline constexpr double DefaultRelaxLongM = 0.03;               // m, active longitudinal relaxation length [Tuned]
        inline constexpr double DefaultRelaxLatM = 0.26;                // m, active lateral relaxation length [Tuned]
        inline constexpr double BrakeV2DiscHeatCapJPerK = 15000.0;      // J/K, active v2 disc thermal capacity [Estimated]
        inline constexpr double BrakeV2FadeStartC = 680.0;              // C, active v2 fade onset [Estimated]
        inline constexpr double BrakeV2FadeEndC = 1000.0;               // C, active v2 full fade [Estimated]
        inline constexpr double BrakeV2ReleaseTauS = 0.03;              // s, active v2 brake pressure release tau [Tuned]
        inline constexpr double Gt3DefaultTcTargetSlip = 0.12;          // dimensionless, Huracan GT3 TC slip target [Real/Tuned]
        inline constexpr double Gt3DefaultEscSideslipRad = 0.09;        // rad, GT3 optional ESC sideslip threshold [Tuned]
        inline constexpr double Gt3DefaultEscMaxYawNm = 900.0;          // N*m, GT3 optional ESC max yaw authority [Tuned]

        // --- Compat rollback flat thermal/wear constants (bit-exact pre-overhaul SU7) ---
        inline constexpr double CompatHeatFraction = 0.05;              // dimensionless, pre-overhaul tread heat frac [Estimated]
        inline constexpr double CompatCarcassHeatFraction = 0.03;       // dimensionless, pre-overhaul carcass heat frac [Estimated]
        inline constexpr double CompatTreadHeatCapJPerK = 30000.0;      // J/K, pre-overhaul tread heat capacity [Estimated]
        inline constexpr double CompatCarcassHeatCapJPerK = 60000.0;    // J/K, pre-overhaul carcass heat capacity [Estimated]
        inline constexpr double CompatCoolSpeedWPerKPerMps = 0.28;      // W/(K*m/s), pre-overhaul tread convective coeff [Estimated]
        inline constexpr double CompatCarcassCoolSpeedWPerKPerMps = 0.05;// W/(K*m/s), pre-overhaul carcass convective coeff [Estimated]
        inline constexpr double CompatTreadCarcassWPerK = 25.0;         // W/K, pre-overhaul tread-to-carcass conductance [Estimated]
        inline constexpr double CompatMaxTreadC = 200.0;                // C, pre-overhaul tread temperature ceiling [Tuned]
        inline constexpr double CompatPressureKPa = 250.0;              // kPa, pre-overhaul fixed nominal pressure [Real]
        inline constexpr double CompatWearRatePerMJ = 2.e-5;            // MJ^-1, pre-overhaul wear rate [Estimated]
        inline constexpr double CompatGrainColdRatePerMJ = 4.e-4;       // MJ^-1, pre-overhaul cold graining rate [Estimated]
        inline constexpr double CompatGrainColdPowerW = 100.0;          // W, pre-overhaul cold graining power floor [Estimated]
        inline constexpr double CompatGrainRecoveryPerS = 2.e-3;        // s^-1, pre-overhaul graining recovery rate [Estimated]
    }

    // Per-vehicle sequential gearbox & ECU shift calibration.
    struct FShiftTuning
    {
        double ShiftCutDurationS = Constants::HuracanShiftCutDurationS;
        double ShiftEngageDurationS = Constants::HuracanShiftEngageDurationS;
        double ShiftBlipDurationS = Constants::HuracanShiftBlipDurationS;
        double AutoUpMinRpm = Constants::HuracanAutoUpMinRpm;
        double AutoDownBaseRpm = Constants::HuracanAutoDownBaseRpm;
        double AutoDownLugRpm = Constants::HuracanAutoDownLugRpm;
        double AutoDownBrakeRpm = Constants::HuracanAutoDownBrakeRpm;
        double AutoDownFirstGearRpm = TourUltra::AutoDownFirstGearRpm;
        double AutoDownPowerLugRpm = TourUltra::AutoDownPowerLugRpm;
        double LaunchPreloadRpm = Constants::HuracanLaunchPreloadRpm;
        double LaunchClutchEngageRpm = Constants::HuracanLaunchClutchEngageRpm;
        double LaunchClutchFullSpeedMps = Constants::HuracanLaunchClutchFullSpeedMps;
        double FirstGearTorqueLimitNm = 0.; // <= 0 disables ECU 1st-gear torque-by-gear cap (Huracan/992/720S untouched)
        double LsdLockCapNm = Constants::HuracanLegacyLsdLockCapNm;

        static FShiftTuning HuracanGt3() { return FShiftTuning{}; }

        static FShiftTuning Porsche992Gt3R()
        {
            FShiftTuning T;
            T.ShiftCutDurationS = Porsche992ShiftCutDurationS;
            T.ShiftEngageDurationS = Porsche992ShiftEngageDurationS;
            T.ShiftBlipDurationS = Porsche992ShiftBlipDurationS;
            T.AutoUpMinRpm = Porsche992AutoUpMinRpm;
            T.AutoDownBaseRpm = Porsche992AutoDownBaseRpm;
            T.AutoDownLugRpm = Porsche992AutoDownLugRpm;
            T.AutoDownBrakeRpm = Porsche992AutoDownBrakeRpm;
            T.AutoDownFirstGearRpm = Porsche992AutoDownFirstGearRpm;
            T.AutoDownPowerLugRpm = Porsche992AutoDownPowerLugRpm;
            T.LaunchPreloadRpm = Porsche992LaunchPreloadRpm;
            T.LaunchClutchEngageRpm = Porsche992LaunchClutchEngageRpm;
            T.LaunchClutchFullSpeedMps = Porsche992LaunchClutchFullSpeedMps;
            T.LsdLockCapNm = Porsche992LsdLockCapNm;
            return T;
        }

        static FShiftTuning MercedesAmgGt3Evo()
        {
            FShiftTuning T;
            T.ShiftCutDurationS = MercedesAmgShiftCutDurationS;
            T.ShiftEngageDurationS = MercedesAmgShiftEngageDurationS;
            T.ShiftBlipDurationS = MercedesAmgShiftBlipDurationS;
            T.AutoUpMinRpm = MercedesAmgAutoUpMinRpm;
            T.AutoDownBaseRpm = MercedesAmgAutoDownBaseRpm;
            T.AutoDownLugRpm = MercedesAmgAutoDownLugRpm;
            T.AutoDownBrakeRpm = MercedesAmgAutoDownBrakeRpm;
            T.AutoDownFirstGearRpm = MercedesAmgAutoDownFirstGearRpm;
            T.AutoDownPowerLugRpm = MercedesAmgAutoDownPowerLugRpm;
            T.LaunchPreloadRpm = MercedesAmgLaunchPreloadRpm;
            T.LaunchClutchEngageRpm = MercedesAmgLaunchClutchEngageRpm;
            T.LaunchClutchFullSpeedMps = MercedesAmgLaunchClutchFullSpeedMps;
            T.FirstGearTorqueLimitNm = MercedesAmgFirstGearTorqueLimitNm;
            T.LsdLockCapNm = MercedesAmgLsdLockCapNm;
            return T;
        }

        static FShiftTuning BmwM4Gt3()
        {
            FShiftTuning T;
            T.ShiftCutDurationS = BmwM4ShiftCutDurationS;
            T.ShiftEngageDurationS = BmwM4ShiftEngageDurationS;
            T.ShiftBlipDurationS = BmwM4ShiftBlipDurationS;
            T.AutoUpMinRpm = BmwM4AutoUpMinRpm;
            T.AutoDownBaseRpm = BmwM4AutoDownBaseRpm;
            T.AutoDownLugRpm = BmwM4AutoDownLugRpm;
            T.AutoDownBrakeRpm = BmwM4AutoDownBrakeRpm;
            T.AutoDownFirstGearRpm = BmwM4AutoDownFirstGearRpm;
            T.AutoDownPowerLugRpm = BmwM4AutoDownPowerLugRpm;
            T.LaunchPreloadRpm = BmwM4LaunchPreloadRpm;
            T.LaunchClutchEngageRpm = BmwM4LaunchClutchEngageRpm;
            T.LaunchClutchFullSpeedMps = BmwM4LaunchClutchFullSpeedMps;
            T.FirstGearTorqueLimitNm = BmwM4FirstGearTorqueLimitNm;
            T.LsdLockCapNm = BmwM4LsdLockCapNm;
            return T;
        }

        static FShiftTuning McLaren720SGt3()
        {
            FShiftTuning T;
            T.ShiftCutDurationS = McLaren720SShiftCutDurationS;
            T.ShiftEngageDurationS = McLaren720SShiftEngageDurationS;
            T.ShiftBlipDurationS = McLaren720SShiftBlipDurationS;
            T.AutoUpMinRpm = McLaren720SAutoUpMinRpm;
            T.AutoDownBaseRpm = McLaren720SAutoDownBaseRpm;
            T.AutoDownLugRpm = McLaren720SAutoDownLugRpm;
            T.AutoDownBrakeRpm = McLaren720SAutoDownBrakeRpm;
            T.AutoDownFirstGearRpm = McLaren720SAutoDownFirstGearRpm;
            T.AutoDownPowerLugRpm = McLaren720SAutoDownPowerLugRpm;
            T.LaunchPreloadRpm = McLaren720SLaunchPreloadRpm;
            T.LaunchClutchEngageRpm = McLaren720SLaunchClutchEngageRpm;
            T.LaunchClutchFullSpeedMps = McLaren720SLaunchClutchFullSpeedMps;
            T.LsdLockCapNm = McLaren720SLsdLockCapNm;
            return T;
        }

        static FShiftTuning ForVehicle(ETourVehicleId Id)
        {
            switch (Id)
            {
            case ETourVehicleId::Porsche992Gt3R:
                return Porsche992Gt3R();
            case ETourVehicleId::MercedesAmgGt3Evo:
                return MercedesAmgGt3Evo();
            case ETourVehicleId::BmwM4Gt3:
                return BmwM4Gt3();
            case ETourVehicleId::McLaren720SGt3:
                return McLaren720SGt3();
            case ETourVehicleId::HuracanGt3:
            default:
                return HuracanGt3();
            }
        }
    };

    // Per-vehicle chassis, engine, gearbox and aero parameters. Defaults are
    // the calibrated SU7 Ultra production values, so existing SU7 callers stay
    // bit-identical; ApplyProfile() switches the state to a GT3 profile.
    struct FVehicleProfile
    {
        EVehicleKind Kind = EVehicleKind::UltraEV;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        ETourVehicleClass VehicleClass = ETourVehicleClass::EvTrack;
        ETourDrivetrainLayout DrivetrainLayout = ETourDrivetrainLayout::AwdEv;
        double MassKg = FSpec::Mass;
        double WheelRadiusM = FSpec::Radius;
        double RearWheelRadiusM = 0.; // <= 0 uses WheelRadiusM (supports staggered F/R tire radii)
        double WheelbaseM = Constants::DefaultWheelbaseM;
        double CgFromFrontAxleM = Constants::DefaultCgFromFrontM;
        double CgHeightM = Su7CgHeightM; // m, static chassis CG height above road (overridden per GT3 in registry)
        double TrackM = Constants::DefaultTrackM;
        double FrontAxleM = Constants::DefaultCgFromFrontM, RearAxleM = Constants::DefaultRearAxleM; // CG-relative axle offsets
        double HalfTrackM = Constants::DefaultHalfTrackM;
        double StaticFrontShare = Constants::DefaultStaticFrontShare; // RearAxle / Wheelbase
        int32 NumForwardGears = 6;
        // GT3 engine / sequential gearbox (ignored by the UltraEV path).
        // Estimated Silverstone restricted V10 tune. Intake flow limits high-rpm
        // torque, giving peak power at 7800 rpm. See Step10 for provenance.
        double IdleRpm = Constants::DefaultGt3IdleRpm, RedlineRpm = Constants::DefaultGt3RedlineRpm,
               UpshiftRpm = Constants::DefaultGt3UpshiftRpm, DownshiftRpm = Constants::DefaultGt3DownshiftRpm;
        double PeakTorqueNm = Constants::DefaultGt3PeakTorqueNm, TorquePeakRpm = Constants::DefaultGt3TorquePeakRpm;
        double PeakPowerW = Constants::DefaultGt3PeakPowerW, PowerPeakRpm = Constants::DefaultGt3PowerPeakRpm;
        double GearRatios[6] = {
            Constants::DefaultGt3GearRatio1, Constants::DefaultGt3GearRatio2, Constants::DefaultGt3GearRatio3,
            Constants::DefaultGt3GearRatio4, Constants::DefaultGt3GearRatio5, Constants::DefaultGt3GearRatio6
        };
        double FinalDrive = Constants::DefaultGt3FinalDrive;
        double DrivetrainEfficiency = Constants::DefaultGt3DrivetrainEff;
        double ShiftTimeS = Constants::HuracanShiftCutDurationS; // s, synced with FShiftTuning::ShiftCutDurationS SSOT [Real/Estimated]
        double EngineBrakeNm = Constants::DefaultGt3EngineBrakeNm;
        double BaseCdA = Constants::DefaultGt3BaseCdA, BaseClA = Constants::DefaultGt3BaseClA,
               FrontAeroBalance = Constants::DefaultGt3FrontAeroBalance;
        // Step 4/7 GT3 realistic engine/clutch/Drexler mechanical LSD parameters.
        // [Source] Lamborghini Huracan GT3 EVO2 Drexler 1.5-way clutch-pack LSD:
        // 90 Nm static preload, 45% power ramp for RWD exit traction, 60% coast
        // ramp for mid-engine trail-braking / lift-off stability.
        double EngineInertiaKgM2 = Constants::DefaultGt3EngineInertiaKgM2;
        double ClutchMaxTorqueNm = Constants::DefaultGt3ClutchMaxTorqueNm;
        double ReverseRatio = Constants::DefaultGt3ReverseRatio;
        double LsdPreloadNm = FGt3DiffTable::Entries[0].PreloadNm;
        double LsdPowerLock = FGt3DiffTable::Entries[0].PowerLock;
        double LsdCoastLock = FGt3DiffTable::Entries[0].CoastLock;
        // Wave 1B deterministic first-order twin-turbocharger boost parameters
        // (bTurbocharged == false on all NA/EV cars -> strictly skipped with zero overhead).
        bool bTurbocharged = false;
        double TurboMaxBoostBar = 0.;
        double TurboSpoolStartRpm = Constants::DefaultTurboSpoolStartRpm;
        double TurboSpoolFullRpm = Constants::DefaultTurboSpoolFullRpm;
        double TurboSpoolTauS = Constants::DefaultTurboSpoolTauS;
        double TurboDumpTauS = Constants::DefaultTurboDumpTauS;
        double TurboOffBoostTorqueFrac = 1.0;
        FEngineTorqueCurve EngineTorqueCurve;
        FShiftTuning ShiftTuning;
        FPowertrainCalibration Powertrain;

        // Orthogonal class & capability predicates (preferred over hardcoded identity checks).
        bool IsGt3Class() const { return VehicleClass == ETourVehicleClass::Gt3 || Kind == EVehicleKind::GT3RWD; }
        bool bGT3() const { return IsGt3Class(); }
        bool HasSequentialGearbox() const { return IsGt3Class(); }
        bool HasTorqueVectoring() const { return DrivetrainLayout == ETourDrivetrainLayout::AwdEv && !IsGt3Class(); }
        bool HasRegenBraking() const { return DrivetrainLayout == ETourDrivetrainLayout::AwdEv && !IsGt3Class(); }
        bool IsRwd() const { return IsGt3Class() || DrivetrainLayout != ETourDrivetrainLayout::AwdEv; }
        bool IsDrivenWheel(int32 Corner) const { return ::IsDrivenWheel(DrivetrainLayout, Corner); }
        double TireWidthMForCorner(int32 Corner) const
        {
            switch (VehicleId)
            {
            case ETourVehicleId::Porsche992Gt3R:
                return Porsche992GT3RLayout.TireWidthForCorner(Corner);
            case ETourVehicleId::MercedesAmgGt3Evo:
                return MercedesAmgGt3EvoLayout.TireWidthForCorner(Corner);
            case ETourVehicleId::BmwM4Gt3:
                return BmwM4Gt3Layout.TireWidthForCorner(Corner);
            case ETourVehicleId::McLaren720SGt3:
                return McLaren720SGt3Layout.TireWidthForCorner(Corner);
            case ETourVehicleId::HuracanGt3:
                return GT3Layout.TireWidthForCorner(Corner);
            case ETourVehicleId::Su7Ultra:
            default:
                return SU7Layout.TireWidthForCorner(Corner);
            }
        }
        double WheelRadiusForCorner(int32 Wheel) const { return (Wheel >= 2 && RearWheelRadiusM > Constants::MinRearWheelRadiusOverrideM) ? RearWheelRadiusM : WheelRadiusM; }
        double AxleX(int32 Wheel) const { return Wheel < 2 ? FrontAxleM : -RearAxleM; }
        double AxleY(int32 Wheel) const { return (Wheel % 2) ? HalfTrackM : -HalfTrackM; }
    };

    // Physics 1.4 Pillar 1C: Opt-in dynamic endurance fuel mass, BSFC burn & CG/inertia framework.
    // Default bEnabled == false keeps all existing 2-lap BoP, tests & SU7 EV 0-ULP unchanged.
    // Ready for Item 481's 4-line TourContact.h bridge (reads EffectiveMassKg / EffectiveCgFromFrontM /
    // EffectiveCgHeightM / InertiaScaleRatio whenever bEnabled is true).
    struct FFuelStintState
    {
        bool bEnabled = false;
        bool bConsumeFuel = true;
        double FuelKg = 0.;
        double InitialFuelKg = 0.;
        double FuelBurnedKg = 0.;
        double LastBurnRateKgPerS = 0.;
        double EffectiveMassKg = FSpec::Mass;
        double EffectiveCgFromFrontM = Constants::DefaultCgFromFrontM;
        double EffectiveCgHeightM = Su7CgHeightM;
        double InertiaScaleRatio = 1.;

        void Reset(const FVehicleProfile& Profile)
        {
            bEnabled = false;
            bConsumeFuel = true;
            FuelKg = 0.;
            InitialFuelKg = 0.;
            FuelBurnedKg = 0.;
            LastBurnRateKgPerS = 0.;
            EffectiveMassKg = Profile.MassKg;
            EffectiveCgFromFrontM = Profile.CgFromFrontAxleM;
            EffectiveCgHeightM = Profile.CgHeightM;
            InertiaScaleRatio = 1.;
        }

        void RecomputeMassAndCg(const FVehicleProfile& Profile);
        void Configure(const FVehicleProfile& Profile, double InFuelKg, bool bInConsumeFuel = true);
        void StepBurn(const FVehicleProfile& Profile, double CombustionTorqueNm, double EngineRpm, double Dt);
    };

    struct FMotor
    {
        double Ratio, MaxRpm, StallNm, PeakW;
        double Rpm(double TreadMps) const;
        double TorqueNm(double Rpm) const;
    };
    inline constexpr FMotor FrontMotor{7.5,21000.,500.,288000.};
    inline constexpr FMotor RearMotor{9.5,27200.,635.,425000.}; // each of two rear drives

    struct FBattery
    {
        double Soc=Constants::DefaultBatterySoc, BoostJ=FSpec::BurstJ;
        double AvailableW(double Dt) const;
        void Advance(double DCWatts,double Dt);
    };

    struct FContact
    {
        double LoadN=0., SpeedMps=0., SlipAngleRad=0.;
        bool Asphalt=false;
        double GripScale=1.;
        double MeanGripN=-1.; // Time-weighted capacity across supported and unsupported samples.
        // Suspension telemetry at this contact (N and m).
        double TravelM=0., VcompMps=0., SpringN=0., DamperN=0., ArbN=0., BumpStopN=0.;
        // Stage 2 surface/camber overrides. SurfaceKind<0 derives Dry/ Grass
        // from Asphalt so existing call sites keep the calibrated behaviour.
        int32 SurfaceKind=-1;
        double Wetness=0.;
        double CamberRad=0.;
        // Step 2/3 mixed-surface fractions (trailing; defaults preserve the
        // single-surface and compat paths).
        double KerbFraction=0., GrassFraction=0., GravelFraction=0., OffTrackFraction=0.;
        // Read-only dynamic toe angle (rad) copied from TourContact.h for Physics Debug HUD.
        double ToeRad=0.;
        // Wave 0 dynamic rain / standing-water / painted-line / rubber-line per-wheel inputs.
        double WaterDepthMm=0., PaintFraction=0., RubberDensity=0.;
    };

    struct FWheel
    {
        double GripN=0., LateralN=0., DriveN=0., BrakeN=0., RegenN=0., RollingN=0., PlowDragN=0.;
        double SlipRatio=0., TreadMps=0., TireDebris=0.;
        // Combined-slip telemetry: longitudinal force fraction, normalized
        // lateral slip demand and total friction utilization.
        double Qx=0., Qy=0., CombinedG=0.;
        double Fx=0.;
        // Stage 2 tire state telemetry.
        double TempC=Constants::DefaultTireWarmTempC, CarcassC=Constants::DefaultTireWarmTempC, Wear=0., Grain=0.;
        double MuScale=1., RelaxAlphaRad=0., RelaxKappa=0., SlipAngleEffRad=0., AlignTorqueNm=0.;
        // Step 13 Pacejka MF6.2 pneumatic trail, load-dependent alpha_peak & 3-zone thermal telemetry.
        double TireTempInnerC=Constants::DefaultTireWarmTempC, TireTempMidC=Constants::DefaultTireWarmTempC, TireTempOuterC=Constants::DefaultTireWarmTempC;
        double TireFlashTempC=Constants::DefaultTireWarmTempC, TireGasRimC=Constants::DefaultTireGasRimTempC, TirePressureKPa=TourTireMF62::Constants::Gt3NominalPressureKPa;
        double PneumaticTrailM=0., EffectiveAlphaPeakDeg=Constants::DefaultEffectiveAlphaPeakDeg;
        // Read-only live friction & stiffness telemetry for Physics Debug overlay.
        double MuX=0., MuY=0., ThermalMuScale=1., CorneringStiffnessNPerRad=0.;
        // Stage 5 brake telemetry.
        double DiscTempC=Constants::DefaultColdBrakeTempC, BrakeFade=1., AbsScale=1., HandbrakeNm=0.;
        bool bAbsActive=false;
        // Braking overhaul telemetry.
        double BrakePressureBar=0., BrakeFrictionTorqueNm=0., BrakeRegenTorqueNm=0., BrakeTotalTorqueNm=0.;
        double BrakeDiscSurfaceC=Constants::DefaultColdBrakeTempC, BrakePadC=Constants::DefaultColdBrakeTempC, BrakeCaliperC=Constants::DefaultColdBrakeTempC, BrakeFluidC=Constants::DefaultColdBrakeTempC;
        double BrakePadFade=1., BrakeAbsDuty=0., BrakePadMu=0.;
        int32 BrakeAbsCycles=0;
        bool bBrakeLocked=false;
        // Step 3 wheel-rotational dynamics and per-wheel intervention telemetry.
        double WheelOmegaRad=0., WheelSlipMeasured=0., TireSlideScale=1.;
        double WheelDriveTorqueRequestNm=0., TcCutPerWheel=0., EbdScale=1.;
        double EscBrakeDeltaNm=0., DriveCutPerWheel=0., TvBrakeDeltaNm=0.;
        double AbsTargetSlip=Constants::DefaultAbsTargetSlip, AbsSlip=0., EbdDeltaNm=0., SurfaceMuScale=1.;
        bool bWheelLocked=false, bWheelSpinning=false;
        // Wave 0 dynamic rain per-wheel hydrodynamic drag, hydroplaning lift & water depth telemetry.
        double WaterDragN=0., HydroplaneFactor=0., WaterDepthMm=0.;
        // Physics 1.5: read-only effective worn tread groove depth (mm) for wet drainage & spray telemetry.
        double EffectiveTreadDepthMm=0.;
        double LongitudinalN() const { return Fx; }
    };

    struct FOutput
    {
        FWheel Wheel[4]; // FL FR RL RR, signed tire forces. Regen is included in BrakeN.
        double Rpm[3]={}, TorqueNm[3]={}; // front differential, RL, RR
        double DriveN=0., BrakeN=0., RegenN=0., RollingN=0., PlowDragN=0., DragN=0., DownN=0.;
        double MaxTireDebris=0., WheelDebris[4]={0.,0.,0.,0.};
        // Active-mode transmitted longitudinal drive force satisfying
        // AppliedDriveN - BrakeN - RollingN == sum(Fx). Compat keeps DriveN.
        double AppliedDriveN=0.;
        double DCWatts=0., LimitW=0., DriveW=0., RegenW=0.;
        // Stage 3 drivetrain/assist state telemetry.
        int32 Gear=1, DiffMode=0;
        double ShiftCut=1., LaunchScale=1.;
        double BrakePressureFront=0., BrakePressureRear=0., BrakeRegenEnergyJ=0.;
        // Stage 6-9 active-overhaul telemetry.
        double AeroWheelDownN[4]={0.,0.,0.,0.};
        double AeroSideN=0., AeroYawMomentNm=0., AeroCopFromFrontM=Constants::DefaultAeroCopFromFrontM;
        double AssistTcCut=0., AssistDriveCut=0., AssistEscYawMomentNm=0.;
        double AssistLaunchScale=1.;
        double BrakeInput=0.;
        bool bAssistEscActive=false, bAssistTcActive=false, bAssistLaunchActive=false;
        double SteeringWheelTorqueNm=0., FfbNormalized=0.;
        // Braking overhaul aggregate telemetry.
        double BrakeEffectivePedal=0., BrakeEbdFrontShare=Constants::DefaultEbdFrontShare, RegenBlendScale=1.;
        double BrakePadFadeMin=1., BrakeDiscFadeMin=1., BrakeFluidFadeMin=1., BrakeFluidMaxC=Constants::DefaultColdBrakeTempC;
        double AeroBrakeDeploy=0., AeroBrakeExtraDownN=0., AeroBrakeExtraDragN=0.;
        bool bBrakeAssistActive=false, bDigitalBrake=false, bBrakeWarning=false;
        bool bBrakeAbsActive=false, bBrakeLocked=false, bBrakePadFadeWarning=false, bBrakeFluidWarning=false;
        // Step 3 per-wheel assist/observability telemetry.
        double AssistTcCutWheel[4]={0.,0.,0.,0.};
        double AssistTargetSlip[4]={Constants::DefaultAbsTargetSlip,Constants::DefaultAbsTargetSlip,Constants::DefaultAbsTargetSlip,Constants::DefaultAbsTargetSlip};
        double AssistEscBrakeNm[4]={0.,0.,0.,0.};
        double AssistRegenScale=1.;
        double AssistVectorBias=0., AssistVectorYawMomentNm=0.;
        int32 AssistPreset=0, AssistMode=0, AssistLaunchStage=0, AbsMode=1;
        double EbdFrontLeftTrim=0., EbdRearLeftTrim=0.;
        double WheelLockedCount=0., WheelSpinningCount=0.;
        // Step 3 aggregate config/observability fields for the 91-column contract.
        double AssistTcLevel=0., AssistEscLevel=0., AssistVectorLevel=0., AssistLaunchLevel=0.;
        double AssistYawTargetRad=0., AssistYawErrorRad=0., AssistSideslipRad=0.;
        double EbdBaseShare=Constants::DefaultEbdFrontShare;
        int32 AssistTcEvents=0, AssistEscEvents=0, AssistLaunchRuns=0, AssistLaunchAborts=0;
        int32 AbsLevel=int32(TourBrakeController::EAbsMode::Default);
        bool bAssistLaunchAborted=false, bEbdEnabled=true;
        // Step 4 GT3 realistic engine/clutch/gearbox/LSD observability.
        double EngineRpm=0., ClutchEngagement=1., ShiftBlip=0., LsdLockTorqueNm=0.;
        double EngineRequestedTorqueNm=0.;
        bool bLimiterActive=false, bOverRevProtected=false;
        // Wave 1B twin-turbo boost observability (0.0 on all NA/EV cars).
        double TurboBoostNorm=0., TurboBoostBar=0.;
        // P1/P2/P4 read-only HUD & audio telemetry contract fields.
        double AssistTc1Level=0., AssistTc2Level=0., AssistEtcsLevel=0.;
        bool bAssistTcIgnitionCutPulse=false;
        double AssistTcIntensity=0., BrakeAbsIntensity=0.;
        bool bTorqueVectoringSupported=false;
        // Wave 0 GT3 powertrain audio redesign read-only telemetry fields
        // (zero physics changes; strictly default-zero on SU7 Ultra EV).
        double SignedDrivelineTorqueNm=0.; // ClutchTorqueNm (+drive / 0 open / -engine braking)
        double EngineThrottleActual=0.;    // VS.EngineThrottle (after throttle-body tau, brake priority & blip)
        double ShaftRpm=0.;                // Gearbox input shaft synchronous RPM reflected to crankshaft
        double RpmRatePerSec=0.;           // Instantaneous physical d(RPM)/dt for audio subframe extrapolation
        uint8 ShiftPhase=0;                // TourUltra::EShiftAudioPhase (0=None,1=UpshiftCut,2=UpshiftEngage,3=DownshiftBlip,4=DownshiftSync)
        float ShiftPhaseProgress=0.f;      // Normalized [0..1] progress within active ShiftPhase
        uint32 ShiftEventCounter=0;        // Monotonic uint32(VS.ShiftEvents) dog-ring engagement counter
        // Physics 1.5: read-only effective worn tread groove depth per corner (mm) exposed for TourWeatherSubsystem.
        double EffectiveTreadDepthMm[4]={0.,0.,0.,0.};
    };

    // Wave 0 read-only sequential shift phase contract shared with TourSound::EShiftPhase.
    enum class EShiftAudioPhase : uint8
    {
        None          = 0,
        UpshiftCut    = 1,
        UpshiftEngage = 2,
        DownshiftBlip = 3,
        DownshiftSync = 4
    };

    // Persistent per-vehicle tire state (relaxation, thermal, wear, mode).
    struct FVehicleState
    {
        TourTire::FTireState Tire[4];
        TourTire::FParams Params;
        TourTire::ECombinedMode Combined=TourTire::ECombinedMode::LateralPriority;
        bool bTransient=true;
        bool bThermal=true;
        bool bLongitudinalTransient=false;
        bool bBrakeV2=false;
        bool bAeroGT=false;
        bool bAssists=false;
        bool bSurfaceActive=false;
        bool bSteeringActive=false;
        bool bPhysicsCompat=true;
        double AeroRideHeightFrontM=Constants::DefaultAeroRideHeightM, AeroRideHeightRearM=Constants::DefaultAeroRideHeightM;
        double AeroPitchRad=0., AeroRollRad=0., AeroYawRad=0.;
        double AeroCoolantTempC=Constants::DefaultAeroCoolantTempC, AeroDraft=0.;
        // Physics 1.3 Pillar 1: Circuit-specific FIA GT3 aero trim package & coupled brake cooling duct opening.
        // Defaults (SilverstoneBaseline, -1.0 sentinel) preserve 0-ULP parity with pre-upgrade baselines and SU7 EV.
        ETourAeroTrimPackage AeroTrimPackage=ETourAeroTrimPackage::SilverstoneBaseline;
        double BrakeDuctOpening=-1.;
        // Physics 1.4 Pillar 1B: Optional ambient air density & world wind vector (defaults = ISA sea-level still air -> 0-ULP).
        double AeroAirDensityKgM3=FSpec::AirDensity;
        FVector AeroWindWorldMps=FVector::ZeroVector;
        // Physics 2.1 Pillar 3 (P2): Unified track environment ambient temperature (C) and live 3D road
        // slope/cross-slope angles (deg) fed to MF6.2 3-zone thermal, TourBrakeThermal, and TourBrakeSurface.
        double TrackAmbientTempC=TourPhysics::FTrackEnvironment::DefaultDryAmbientTempC;
        double LiveRoadGradientDeg=0.;
        double LiveRoadCrossSlopeDeg=0.;
        // Physics 1.6 Wave 1A: Relative airspeed override (m/s) fed ONLY to TourAero::Evaluate
        // so ground-speed consumers (ABS, TC/ESC, BrakeSurface, Gearbox) never see wind-shifted speed.
        // Negative sentinel (< 0) preserves exact 0-ULP SpeedMps pass-through.
        double AeroAirSpeedOverrideMps=-1.;
        // Step 7: previous-substep axle longitudinal force for wishbone anti-dive/anti-squat.
        double LastAxleFxFrontN=0., LastAxleFxRearN=0.;
        TourAssists::FConfig AssistConfig;
        TourAssists::FState AssistState;
        double AssistYawRateRad=0., AssistSteerRad=0., AssistSideslipRad=0.;
        double AssistBrakeDeltaNm[4]={0.,0.,0.,0.};
        double CombinedLateralYield=Constants::DefaultCombinedLateralYield; // active FrictionEllipse lateral yield strength
        double ActiveLateralGripScale=Constants::DefaultActiveLateralGripScale; // GT tuning: offsets FrictionEllipse tan-normalisation loss
        // Optional staggered per-axle tire load reference (N); 0 = use Params.LoadRefN (SU7 default).
        double FrontLoadRefN=0., RearLoadRefN=0.;
        // Braking overhaul package (active default; disabled by ResetCompat).
        bool bBrakePackage=true;
        TourBrakeGrip::FCompoundSpec Compound;
        TourBrakeGrip::FLaunchEnvelopeSpec LaunchEnvelope;
        TourBrakeAero::FActiveAeroSpec AeroBrakeSpec;
        TourBrakeAero::FAeroBrakeState AeroBrakeState;
        TourBrakeController::FControllerConfig BrakeControllerConfig;
        TourBrakeController::FControllerState BrakeControllerState;
        TourBrakeDrivetrain::FRegenSpec RegenSpec;
        TourBrakeDrivetrain::FRegenState RegenState;
        TourBrakeSurface::FState BrakeSurfaceState;
        bool bBrakeSurfaceActive=true;
        FVehicleProfile Profile;
        // GT3 drivetrain state (ignored by the UltraEV path).
        int32 Gear=1;
        int32 PendingGear=1;
        int32 PendingShiftRequest=0; // -1 down, 0 none, +1 up (manual paddles; sets ManualShiftHoldTimer)
        int32 AdvisoryShiftRequest=0; // -1 down, 0 none, +1 up (AI/ECU advisory; does NOT set ManualShiftHoldTimer)
        double EngineRpm=Constants::DefaultGt3IdleRpm;
        double EngineThrottle=0.;
        double ClutchEngagement=0.;
        double ShiftTimer=0.;
        double ShiftCutTimer=0.;
        double ShiftBlipTimer=0.;
        double ShiftEngageTimer=0.;
        double DownshiftSyncTimer=0.;
        double DownshiftTorqueRampTimer=0.;
        double ShiftCooldown=0.;
        double ManualShiftHoldTimer=0.;
        double BlipThrottle=0.;
        double LimiterPhase=0.;
        double EngineTorqueNm=0.;
        double TurboBoostNorm=0.;
        double LsdLockTorqueNm=0.;
        double LastAxleTorqueNm=0.;
        // Physics 1.4 Pillar 1A: Opt-in overdamped elastic driveline & gear-reflected wheel inertia (active on GT3, off on SU7 EV).
        bool bElasticDriveline=false;
        bool bGearReflectedInertia=false;
        FDrivelineTorsionState DrivelineTorsion;
        // Physics 1.4 Pillar 1C: Opt-in endurance fuel stint mass/CG state (default bEnabled == false => 0-ULP).
        FFuelStintState FuelStint;
        int32 ShiftEvents=0;
        bool bLimiterActive=false;
        bool bOverRevProtected=false;
        bool bManualShiftMode=false;
        // Step 2: active footprint/swept contact geometry (compat rollback uses
        // the original single midpoint ray).
        bool bContactFootprint=false;
        // Step 3: production wheel rotational state and richer assist inputs.
        // Active defaults enable it; ResetCompat disables it (exact rollback).
        bool bWheelDynamics=false;
        double WheelOmega[4]={0.,0.,0.,0.};
        double WheelSlipMeasured[4]={0.,0.,0.,0.};
        double WheelSlideScale[4]={1.,1.,1.,1.};
        bool WheelDynInitialized[4]={false,false,false,false};
        double WheelDriveTorqueRequestNm[4]={0.,0.,0.,0.};
        double WheelLockTime[4]={0.,0.,0.,0.};
        double WheelSpinTime[4]={0.,0.,0.,0.};
        bool WheelLocked[4]={false,false,false,false};
        bool WheelSpinning[4]={false,false,false,false};
        double AssistLateralAccelMps2=0., AssistYawAccelRadS2=0., AssistRollRad=0.;
        double AssistSteerRateRadS=0., AssistDownforceN=0.;
        double AssistLastYawRateRad=0., AssistLastSteerRad=0.;
        bool bAssistInputsInitialized=false;
        double AssistRegenScale=1.;
        // Step 12: 4-wheel unsprung corner mass (45 kg) + vertical tire spring
        // (220 kN/m) state persisted across 960 Hz substeps, plus ISO-8608 road
        // micro-roughness gate (disabled under -TourStraight / flat benchmarks).
        bool bUnsprungDynamics=false;
        bool bRoadRoughnessActive=false;
        double UnsprungZ[4]={0.,0.,0.,0.};
        double UnsprungVz[4]={0.,0.,0.,0.};
        double UnsprungTireLoadN[4]={0.,0.,0.,0.};
        double GravelSinkageM[4]={0.,0.,0.,0.};
        bool UnsprungInitialized[4]={false,false,false,false};
        // Physics 1.5: 4-wheel rotation phase [0, 2*pi), unsprung modal/flatspot FFB state,
        // bounded flatspot vertical load perturbation switch (skipped when Flatspot <= 0.05),
        // and read-only effective worn tread groove depth (mm) exposed for TourWeatherSubsystem.
        double WheelPhaseRad[4]={0.,0.,0.,0.};
        double EffectiveTreadDepthMm[4]={0.,0.,0.,0.};
        bool bFlatspotLoadPerturbation=true;
        TourWheelModal::FState WheelModalState;
        // Physics 1.6 Wave 1A: Lightweight tiered mechanical/aero collision damage state
        // (default Mode == Off for exact 0-ULP parity on all existing pure unit tests & SU7 hash).
        TourDamage::FState DamageState;
        // Read-only accessor returning current effective worn tread depth (mm) for Corner in [0..3].
        // Physics 2.0 Wave 1: GT3 uses Thermal3Zone.ZoneWear[0..2] as sole wear SSOT
        // (honoring external test overrides to Tire[Idx].Wear before the next substep).
        double GetEffectiveTreadDepthMm(int32 Corner) const
        {
            const int32 Idx=FMath::Clamp(Corner,0,3);
            double Wear01=Tire[Idx].Wear;
            if (Profile.bGT3() && bUseTireMF62 && !bPhysicsCompat)
            {
                const bool bExternalOverride=FMath::Abs(Tire[Idx].Wear-LastSyncedWear[Idx])>1.e-6;
                Wear01=bExternalOverride ? Tire[Idx].Wear : Thermal3Zone[Idx].MeanZoneWear();
            }
            return TourWetPhysics::ResolveWornDrainSpec(Compound.WetDrainSpec,Wear01).TreadDepthMm;
        }
        // Step 13: Huracan GT3 EVO2 Pirelli P Zero DHE Pacejka MF6.2 core tire,
        // over-peak pneumatic trail reversal, and 3-zone + flash + brake-to-rim thermal state.
        bool bUseTireMF62=false;
        TourTireMF62::FMF62Params TireMF62Front;
        TourTireMF62::FMF62Params TireMF62Rear;
        TourTireMF62::FThermal3ZoneParams Thermal3ZoneParams;
        TourTireMF62::FThermal3ZoneState Thermal3Zone[4];
        double LastSyncedTreadC[4]={
            Constants::DefaultLastSyncedTreadC, Constants::DefaultLastSyncedTreadC,
            Constants::DefaultLastSyncedTreadC, Constants::DefaultLastSyncedTreadC
        };
        double LastSyncedWear[4]={0.,0.,0.,0.};
        // Physics 2.0 Wave 1 Cold Compat Isolation Audit:
        // Legacy Stage 5 TourBrakes fields are NEVER read on the active production path
        // (bBrakePackage == true for SU7 Ultra and all 5 GT3s). Grouped at the cold tail
        // of FVehicleState to improve 960 Hz hot-path cache locality while keeping 100%
        // ABI/API compatibility with out-of-scope TourSettings.cpp / TourModeDrive.cpp
        // and bPhysicsCompat rollback tests.
        TourBrakes::FBrakeSpec BrakeSpec;
        TourBrakes::FBrakeState BrakeState;
        static constexpr size_t LegacyCompatBrakesBytes()
        {
            return sizeof(TourBrakes::FBrakeSpec) + sizeof(TourBrakes::FBrakeState);
        }
        // Standing-start 10 s grid hold state (RFC-StandingStart-FiveRedLights):
        // synchronized per substep from TourContact::FControls::bStartHold.
        bool bStartHold=false;
        double StartHoldVirtualRpm=0.;
        bool bStartHoldAnchorValid=false;
        FVector StartHoldAnchorM=FVector::ZeroVector;
        void Reset()
        {
            Params=TourTire::FParams();
            // Option A (P1-1): Physically authentic road-track Michelin Pilot Sport Cup 2 /
            // Pirelli P Zero Trofeo RS thermal, pressure, brake-to-rim & wear profile for SU7 Ultra.
            Params.HeatFraction=Su7HeatFraction;
            Params.CarcassHeatFraction=Su7CarcassHeatFraction;
            Params.RollingHysteresisTreadFraction=Su7RollingHysteresisTreadFraction;
            Params.RollingHysteresisCarcassFraction=Su7RollingHysteresisCarcassFraction;
            Params.TreadHeatCapacityJPerK=Su7TreadHeatCapacityJPerK;
            Params.CarcassHeatCapacityJPerK=Su7CarcassHeatCapacityJPerK;
            Params.GasRimHeatCapacityJPerK=Su7GasRimHeatCapacityJPerK;
            Params.CoolBaseWPerK=Su7CoolBaseWPerK;
            Params.CoolSpeedWPerKPerMps=Su7CoolSpeedWPerKPerMps;
            Params.RoadConductionWPerK=Su7RoadConductionWPerK;
            Params.CarcassCoolWPerK=Su7CarcassCoolBaseWPerK;
            Params.CarcassCoolSpeedWPerKPerMps=Su7CarcassCoolSpeedWPerKPerMps;
            Params.TreadCarcassWPerK=Su7TreadCarcassWPerK;
            Params.BrakeToRimWPerK=Su7BrakeToRimWPerK;
            Params.RimToCarcassWPerK=Su7RimToCarcassWPerK;
            Params.RimCoolBaseWPerK=Su7RimCoolBaseWPerK;
            Params.RimCoolSpeedWPerKPerMps=Su7RimCoolSpeedWPerKPerMps;
            Params.OptimalTempC=Su7OptimalTempC;
            Params.WindowLowC=Su7WindowLowC;
            Params.WindowHighC=Su7WindowHighC;
            Params.ColdGrip=Su7ColdGrip;
            Params.HotGrip=Su7HotGrip;
            Params.MaxTreadC=Su7MaxTreadC;
            Params.PressureGripSensitivity=Su7PressureGripSensitivity;
            Params.ColdPressureKPa=Su7ColdPressureKPa;
            Params.PressureOptimalKPa=Su7PressureOptimalKPa;
            Params.WearRatePerMJ=Su7WearRatePerMJ;
            Params.GrainColdRatePerMJ=Su7GrainColdRatePerMJ;
            Params.GrainColdPowerW=Su7GrainColdPowerW;
            Params.GrainRecoveryPerS=Su7GrainRecoveryPerS;
            Params.HeatCycleWear=0.;
            Params.HeatCycleGripLoss=0.;
            // Slightly shorter longitudinal relaxation keeps the calibrated
            // 0-100/400 m envelope while preserving throttle/brake lag feel.
            Params.RelaxLongM=Constants::DefaultRelaxLongM;
            Params.RelaxLatM=Constants::DefaultRelaxLatM;
            // Active overhaul defaults: friction-ellipse combined slip with
            // longitudinal relaxation, BrakeV2 ABS/fade, GT aero map, subtle
            // assists, surface classification/kerb/floor and steering physics.
            Combined=TourTire::ECombinedMode::FrictionEllipse;
            bTransient=true;
            bThermal=true;
            bLongitudinalTransient=true;
            bBrakeV2=true;
            bAeroGT=true;
            bAssists=true;
            bSurfaceActive=true;
            bSteeringActive=true;
            bPhysicsCompat=false;
            bContactFootprint=true;
            bWheelDynamics=true;
            bUnsprungDynamics=true;
            bRoadRoughnessActive=false;
            bUseTireMF62=false;
            TireMF62Front=TourTireMF62::FMF62Params::PirelliDheGT3Front();
            TireMF62Rear=TourTireMF62::FMF62Params::PirelliDheGT3Rear();
            Thermal3ZoneParams=TourTireMF62::FThermal3ZoneParams{};
            for (int32 I=0; I<4; ++I)
            {
                Thermal3Zone[I].Init(Constants::DefaultTireWarmTempC,Constants::DefaultTireGasRimTempC,Thermal3ZoneParams);
                LastSyncedTreadC[I]=Constants::DefaultTireWarmTempC;
            }
            for (int32 I=0; I<4; ++I)
            {
                UnsprungZ[I]=0.; UnsprungVz[I]=0.; UnsprungTireLoadN[I]=0.;
                GravelSinkageM[I]=0.;
                UnsprungInitialized[I]=false;
                WheelPhaseRad[I]=0.;
                EffectiveTreadDepthMm[I]=0.;
            }
            bFlatspotLoadPerturbation=true;
            WheelModalState.Reset();
            DamageState.Reset(TourDamage::EDamageMode::Off);
            for (int32 I=0; I<4; ++I)
            {
                WheelOmega[I]=0.; WheelSlipMeasured[I]=0.; WheelSlideScale[I]=1.;
                WheelDynInitialized[I]=false; WheelDriveTorqueRequestNm[I]=0.;
                WheelLockTime[I]=0.; WheelSpinTime[I]=0.;
                WheelLocked[I]=false; WheelSpinning[I]=false;
            }
            AssistLateralAccelMps2=AssistYawAccelRadS2=AssistRollRad=0.;
            AssistSteerRateRadS=AssistDownforceN=0.;
            AssistLastYawRateRad=AssistLastSteerRad=0.;
            bAssistInputsInitialized=false;
            AssistRegenScale=1.;
            AeroRideHeightFrontM=AeroRideHeightRearM=Constants::DefaultAeroRideHeightM;
            AeroPitchRad=AeroRollRad=AeroYawRad=0.;
            AeroCoolantTempC=Constants::DefaultAeroCoolantTempC;
            AeroDraft=0.;
            AeroTrimPackage=ETourAeroTrimPackage::SilverstoneBaseline;
            BrakeDuctOpening=-1.;
            AeroAirDensityKgM3=FSpec::AirDensity;
            AeroWindWorldMps=FVector::ZeroVector;
            AeroAirSpeedOverrideMps=-1.;
            TrackAmbientTempC=TourPhysics::FTrackEnvironment::DefaultDryAmbientTempC;
            LiveRoadGradientDeg=0.;
            LiveRoadCrossSlopeDeg=0.;
            LastAxleFxFrontN=LastAxleFxRearN=0.;
            AssistConfig=TourAssists::FConfig::ProductionGT();
            AssistConfig.bUseWheelSlipSensor=true;
            AssistState.Reset();
            AssistYawRateRad=AssistSteerRad=AssistSideslipRad=0.;
            for (double& Delta : AssistBrakeDeltaNm) Delta=0.;
            CombinedLateralYield=Constants::DefaultCombinedLateralYield;
            ActiveLateralGripScale=Constants::DefaultActiveLateralGripScale;
            FrontLoadRefN=0.;
            RearLoadRefN=0.;
            for (auto& T : Tire)
            {
                TourTire::InitState(T,Params,Su7WarmGridTempC);
                T.GasRimC=Su7WarmGridGasRimTempC;
                const double InitGasC=TourTire::CavityGasRimWeight*T.GasRimC
                    +(1.-TourTire::CavityGasRimWeight)*T.CarcassC;
                T.PressureKPa=T.ColdPressureKPa*(InitGasC+TourTire::KelvinOffsetC)
                    /FMath::Max(1.,Params.AmbientC+TourTire::KelvinOffsetC);
            }
            BrakeSpec=bBrakeV2 ? TourBrakes::FBrakeSpec() : TourBrakes::FBrakeSpec::ProductionCompat();
            if (bBrakeV2)
            {
                // Production-calibrated v2 brake thermal profile: a single
                // 300-0 calibration stop stays fade-free, while repeated
                // stops/stints still fade and recover.
                BrakeSpec.DiscHeatCapacityJPerK=Constants::BrakeV2DiscHeatCapJPerK;
                BrakeSpec.FadeStartC=Constants::BrakeV2FadeStartC;
                BrakeSpec.FadeEndC=Constants::BrakeV2FadeEndC;
                BrakeSpec.MinFade=.5;
                BrakeSpec.PressureReleaseTau=Constants::BrakeV2ReleaseTauS;
            }
            TourBrakes::ResetState(BrakeState,BrakeSpec);
            // Braking overhaul active defaults: GT3 race compound, hardware,
            // thermal nodes, active braking aero, controller, regen and launch
            // traction envelope. Compat rollback restores RoadPS4S below.
            Compound=TourBrakeGrip::FCompoundSpec::RaceSlickGT3();
            TourBrakeGrip::ApplyCompound(Compound,Params);
            for (int32 I=0; I<4; ++I) EffectiveTreadDepthMm[I]=Compound.WetDrainSpec.TreadDepthMm;
            LaunchEnvelope=TourBrakeGrip::FLaunchEnvelopeSpec::Default();
            bBrakePackage=true;
            AeroBrakeSpec=TourBrakeAero::FActiveAeroSpec::Su7ActiveAero();
            TourBrakeAero::ResetState(AeroBrakeState);
            for (int32 I=0; I<4; ++I) LastSyncedWear[I]=0.;
            BrakeControllerConfig=TourBrakeController::FControllerConfig::GT3Race();
            TourBrakeController::ResetState(BrakeControllerState,BrakeControllerConfig);
            RegenSpec=TourBrakeDrivetrain::FRegenSpec::Production();
            TourBrakeDrivetrain::ResetState(RegenState,RegenSpec);
            TourBrakeSurface::ResetState(BrakeSurfaceState);
            bBrakeSurfaceActive=true;
            Gear=1;
            PendingGear=1;
            PendingShiftRequest=0;
            AdvisoryShiftRequest=0;
            EngineRpm=Profile.IdleRpm;
            EngineThrottle=0.;
            ClutchEngagement=0.;
            ShiftTimer=0.;
            ShiftCutTimer=0.;
            ShiftBlipTimer=0.;
            ShiftEngageTimer=0.;
            DownshiftSyncTimer=0.;
            DownshiftTorqueRampTimer=0.;
            ShiftCooldown=0.;
            ManualShiftHoldTimer=0.;
            BlipThrottle=0.;
            LimiterPhase=0.;
            EngineTorqueNm=0.;
            TurboBoostNorm=0.;
            LsdLockTorqueNm=0.;
            LastAxleTorqueNm=0.;
            bElasticDriveline=Profile.bGT3();
            bGearReflectedInertia=Profile.bGT3();
            DrivelineTorsion.Reset();
            FuelStint.Reset(Profile);
            ShiftEvents=0;
            bLimiterActive=false;
            bOverRevProtected=false;
            bManualShiftMode=false;
            bStartHold=false;
            StartHoldVirtualRpm=0.;
            bStartHoldAnchorValid=false;
            StartHoldAnchorM=FVector::ZeroVector;
            if (!Profile.bGT3())
            {
                // P1-7: Ensure SU7 Ultra carries its true floor-battery CG height
                // (0.45 m -> -5 cm collision offset) and 40/60 reference aero balance.
                Profile.CgHeightM = Su7CgHeightM;
                Profile.FrontAeroBalance = Su7FrontAeroBalance;
            }
            if (Profile.bGT3())
            {
                // [Real/Estimated] Pirelli P Zero DHE GT3 slick wear, graining & breakaway constants:
                // Physics 1.1 Pillar B: MF6.2 Thermal3Zone is the sole live GT3 thermal & hot-pressure
                // SSOT (960 Hz path calls TourTire::StepConditionOnly, eliminating 3,840/s redundant
                // 2-node thermal ODE steps). The 5 Gt3Standalone* fields below are NEVER read on the
                // live 960 Hz GT3 path; they populate TourTire::FParams solely for standalone
                // TourTire::EvaluateStateful stint unit tests (TourGT3ChassisSlickTests).
                static constexpr double Gt3StandaloneTreadHeatCapJPerK=3800.;    // J/K, standalone TourTire stint compat
                static constexpr double Gt3StandaloneCarcassHeatCapJPerK=14500.; // J/K, standalone TourTire stint compat
                static constexpr double Gt3StandaloneHeatFraction=.060;          // dimensionless, standalone TourTire stint compat
                static constexpr double Gt3StandaloneCoolSpeedWPerKPerMps=.16;   // W/(K*(m/s)), standalone TourTire stint compat
                static constexpr double Gt3StandalonePressGripSens=1.6;          // dimensionless, standalone TourTire stint compat
                static constexpr double Gt3WearRatePerMJ=.0045;          // wear fraction per MJ slip energy (~30-45 min sprint stint)
                static constexpr double Gt3GrainColdRatePerMJ=4.e-4;     // wear/grain fraction per MJ below Gt3OptimalLowC
                static constexpr double Gt3GrainColdPowerW=100.;         // W, minimum slip power for GT3 cold graining
                static constexpr double Gt3GrainRecoveryPerS=2.e-3;      // s^-1, GT3 graining scrub-off inside working window
                static constexpr double Gt3WarmGridTempC=78.;            // C, race-start tire-warmer grid temp
                static constexpr double Gt3WarmGridGasRimTempC=72.;      // [Estimated] C, formation-lap rim/cavity temperature at 78 C tire-warmer start (~181 kPa cold->hot)
                static constexpr double Gt3WarmGridBrakeTempC=110.;      // C (formation-lap warm cast-iron race brakes on grid)
                // [Source/Rationale] GT3 race slicks exhibit sharper post-peak grip dropoff
                // (~24% drop past 7.16 deg peak vs 18% road/track tire) and stronger combined
                // longitudinal-lateral friction-ellipse coupling for trail-braking and RWD exit.
                static constexpr double Gt3SlickSlideGrip=.76;           // dimensionless sliding plateau fraction
                static constexpr double Gt3SlickSlideWidth=.65;          // dimensionless post-peak falloff width
                static constexpr double Gt3CombinedLateralYield=.55;     // dimensionless FrictionEllipse lateral yield

                Compound=TourBrakeGrip::FCompoundSpec::PirelliDheGT3();
                TourBrakeGrip::ApplyCompound(Compound,Params);
                for (int32 I=0; I<4; ++I) EffectiveTreadDepthMm[I]=Compound.WetDrainSpec.TreadDepthMm;
                Params.SlideGrip=Gt3SlickSlideGrip;
                Params.SlideWidth=Gt3SlickSlideWidth;
                Params.TreadHeatCapacityJPerK=Gt3StandaloneTreadHeatCapJPerK;
                Params.CarcassHeatCapacityJPerK=Gt3StandaloneCarcassHeatCapJPerK;
                Params.HeatFraction=Gt3StandaloneHeatFraction;
                Params.CoolSpeedWPerKPerMps=Gt3StandaloneCoolSpeedWPerKPerMps;
                // P2-2: Unify GT3 TourTire graining/window/pressure fields directly with MF6.2 Thermal3Zone constants.
                Params.OptimalTempC=TourTireMF62::Constants::Gt3PeakTempC;
                Params.WindowLowC=TourTireMF62::Constants::Gt3OptimalLowC;
                Params.WindowHighC=TourTireMF62::Constants::Gt3OptimalHighC;
                Params.ColdTempC=TourTireMF62::Constants::ColdTempC;
                Params.HotTempC=TourTireMF62::Constants::HotTempC;
                Params.ColdGrip=TourTireMF62::Constants::ColdGrip;
                Params.HotGrip=TourTireMF62::Constants::HotGrip;
                Params.ColdPressureKPa=TourTireMF62::Constants::Gt3ColdPressureKPa;
                Params.PressureOptimalKPa=TourTireMF62::Constants::Gt3NominalPressureKPa;
                Params.PressureGripSensitivity=Gt3StandalonePressGripSens;
                Params.BrakeToRimWPerK=0.;         // MF6.2 Thermal3Zone owns GT3 brake-to-rim heat
                Params.RollingHysteresisTreadFraction=0.;
                Params.RollingHysteresisCarcassFraction=0.;
                Params.RoadConductionWPerK=0.;
                Params.WearRatePerMJ=Gt3WearRatePerMJ;
                Params.GrainColdRatePerMJ=Gt3GrainColdRatePerMJ;
                Params.GrainColdPowerW=Gt3GrainColdPowerW;
                Params.GrainRecoveryPerS=Gt3GrainRecoveryPerS;
                for (auto& T : Tire) TourTire::InitState(T,Params,Gt3WarmGridTempC);
                // Step 13: Enable Pacejka MF6.2 + over-peak pneumatic trail reversal + 3-zone thermal for GT3.
                bUseTireMF62=true;
                TireMF62Front=TourTireMF62::FMF62Params::ForGt3Axle(Profile.VehicleId, true);
                TireMF62Rear=TourTireMF62::FMF62Params::ForGt3Axle(Profile.VehicleId, false);
                FrontLoadRefN=TireMF62Front.NominalLoadN;
                RearLoadRefN=TireMF62Rear.NominalLoadN;
                Thermal3ZoneParams=TourTireMF62::FThermal3ZoneParams{};
                for (int32 I=0; I<4; ++I)
                {
                    Thermal3Zone[I].Init(Gt3WarmGridTempC,Gt3WarmGridGasRimTempC,Thermal3ZoneParams);
                    Tire[I].TreadC=Thermal3Zone[I].MeanTreadC();
                    Tire[I].CarcassC=Thermal3Zone[I].CarcassC;
                    Tire[I].PressureKPa=Thermal3Zone[I].PressureKPa;
                    Tire[I].LastThermalScale=Thermal3Zone[I].EffectiveGripScale;
                    LastSyncedTreadC[I]=Tire[I].TreadC;
                    LastSyncedWear[I]=0.;
                }
                CombinedLateralYield=Gt3CombinedLateralYield;
                // GT3 uses pure unscaled Pirelli P Zero DHE DryMu without the
                // SU7 Ultra FrictionEllipse 1.016 lateral-only offset.
                ActiveLateralGripScale=1.;

                // Sequential GT3 drivetrain has no EV launch envelope or regeneration.
                // Per-vehicle FIA GT3 cast-iron brake hardware, bias & Bosch M5 ABS
                // come directly from FControllerConfig::ForGt3Vehicle(Profile.VehicleId).
                LaunchEnvelope.bEnabled=false;
                BrakeControllerConfig=TourBrakeController::FControllerConfig::ForGt3Vehicle(Profile.VehicleId);
                BrakeControllerConfig.Hardware.Front.WheelRadiusM=Profile.WheelRadiusM;
                BrakeControllerConfig.Hardware.Rear.WheelRadiusM=Profile.WheelRadiusForCorner(2);
                BrakeControllerConfig.Ebd.ReferenceShare=Profile.StaticFrontShare;
                BrakeControllerConfig.Regen.bEnabled=false;
                TourBrakeController::ResetState(BrakeControllerState,BrakeControllerConfig,Gt3WarmGridBrakeTempC);
                RegenSpec.PeakRegenW=0.;
                RegenSpec.PeakRegenG=0.;
                RegenSpec.FrontMotorPeakW=0.;
                RegenSpec.RearMotorPeakW=0.;
                RegenSpec.FrontMotorStallNm=0.;
                RegenSpec.RearMotorStallNm=0.;
                RegenSpec.MassKg=Profile.MassKg;
                RegenSpec.RadiusM=Profile.WheelRadiusM;
                TourBrakeDrivetrain::ResetState(RegenState,RegenSpec);
                AssistConfig=TourAssists::FConfig::ProductionGT();
                AssistConfig.WheelbaseM=Profile.WheelbaseM;
                AssistConfig.TrackM=Profile.TrackM;
                AssistConfig.TcTargetSlipRatio=Constants::Gt3DefaultTcTargetSlip;
                AssistConfig.TcMaxCut=TourAssists::Constants::IceTc2MaxCutAuthority;
                AssistConfig.bIceIgnitionCut=true;
                AssistConfig.Tc2Level=TourAssists::Constants::Gt3DefaultTc2Level;
                AssistConfig.TcIgnitionCutPeriodS=TourAssists::Constants::IceIgnitionCutPeriodS;
                AssistConfig.TcSlewUpPerS=TourAssists::Constants::IceTcSlewUpPerS;
                AssistConfig.TcSlewDownPerS=TourAssists::Constants::IceTcSlewDownPerS;
                AssistConfig.EscLevel=Gt3DefaultEscLevel;
                AssistConfig.VectorLevel=Gt3DefaultVectorLevel;
                AssistConfig.EscSideslipThresholdRad=Constants::Gt3DefaultEscSideslipRad;
                AssistConfig.EscMaxYawMomentNm=Constants::Gt3DefaultEscMaxYawNm;
                AssistConfig.bUseWheelSlipSensor=true;
                switch (Profile.VehicleId)
                {
                case ETourVehicleId::Porsche992Gt3R:
                    AssistConfig.TcTargetSlipRatio=Porsche992TcTargetSlipRatio;
                    AssistConfig.Tc2Level=Porsche992DefaultTc2Level;
                    AssistConfig.TcIgnitionCutPeriodS=Porsche992TcIgnitionCutPeriodS;
                    break;
                case ETourVehicleId::MercedesAmgGt3Evo:
                    AssistConfig.TcTargetSlipRatio=MercedesAmgTcTargetSlipRatio;
                    AssistConfig.Tc2Level=MercedesAmgDefaultTc2Level;
                    AssistConfig.TcIgnitionCutPeriodS=MercedesAmgTcIgnitionCutPeriodS;
                    break;
                case ETourVehicleId::BmwM4Gt3:
                    AssistConfig.TcTargetSlipRatio=BmwM4TcTargetSlipRatio;
                    AssistConfig.Tc2Level=BmwM4DefaultTc2Level;
                    AssistConfig.TcIgnitionCutPeriodS=BmwM4TcIgnitionCutPeriodS;
                    break;
                case ETourVehicleId::McLaren720SGt3:
                    AssistConfig.TcTargetSlipRatio=McLaren720STcTargetSlipRatio;
                    AssistConfig.Tc2Level=McLaren720SDefaultTc2Level;
                    AssistConfig.TcIgnitionCutPeriodS=McLaren720STcIgnitionCutPeriodS;
                    break;
                case ETourVehicleId::HuracanGt3:
                default:
                    break;
                }
                AssistState.Reset();
            }
        }
        // P1-2: Atomic track-recovery reset. Clears all transient kinematics,
        // twin-turbo boost, rev-limiter phase, standing-start hold, active airbrake,
        // brake pedal/ABS/EBD valve state, and loose-surface gravel debris/lockup timers
        // while preserving long-horizon race state (tire bulk/carcass temps, wear,
        // graining, hot pressures, brake rotor/pad/caliper/fluid temperatures, and config).
        void ResetForTrackRecovery()
        {
            Gear=1;
            PendingGear=1;
            PendingShiftRequest=0;
            AdvisoryShiftRequest=0;
            EngineRpm=Profile.bGT3()
                ? FMath::Max(RecoveryMinGt3IdleRpm,Profile.IdleRpm)
                : EvStartHoldDisplayIdleRpm;
            EngineThrottle=0.;
            ClutchEngagement=0.;
            ShiftTimer=0.;
            ShiftCutTimer=0.;
            ShiftBlipTimer=0.;
            ShiftEngageTimer=0.;
            DownshiftSyncTimer=0.;
            DownshiftTorqueRampTimer=0.;
            ShiftCooldown=0.;
            ManualShiftHoldTimer=0.;
            BlipThrottle=0.;
            LimiterPhase=0.;
            EngineTorqueNm=0.;
            TurboBoostNorm=0.;
            LsdLockTorqueNm=0.;
            LastAxleTorqueNm=0.;
            DrivelineTorsion.Reset();
            bLimiterActive=false;
            bOverRevProtected=false;
            bStartHold=false;
            StartHoldVirtualRpm=0.;
            bStartHoldAnchorValid=false;
            StartHoldAnchorM=FVector::ZeroVector;

            AeroPitchRad=0.;
            AeroRollRad=0.;
            AeroYawRad=0.;
            AeroDraft=0.;
            AeroAirSpeedOverrideMps=-1.;
            LastAxleFxFrontN=0.;
            LastAxleFxRearN=0.;
            AssistState.Reset();
            AssistYawRateRad=0.;
            AssistSteerRad=0.;
            AssistSideslipRad=0.;
            AssistLateralAccelMps2=0.;
            AssistYawAccelRadS2=0.;
            AssistRollRad=0.;
            AssistSteerRateRadS=0.;
            AssistDownforceN=0.;
            AssistLastYawRateRad=0.;
            AssistLastSteerRad=0.;
            bAssistInputsInitialized=false;
            AssistRegenScale=1.;

            TourBrakeAero::ResetState(AeroBrakeState);

            // Reset brake pedal, ABS valves/slip filters, EBD trims & regen blend
            // while preserving BrakeControllerState.Thermal[0..3] rotor/pad/fluid temps.
            BrakeControllerState.Pedal=TourBrakeController::FPedalState{};
            BrakeControllerState.Pedal.AssistScale=1.;
            BrakeControllerState.Pedal.bInitialized=true;
            for (int32 I=0; I<4; ++I)
            {
                BrakeControllerState.Abs[I]=TourBrakeController::FAbsWheelState{};
                BrakeControllerState.Abs[I].Scale=1.;
                BrakeControllerState.Abs[I].TargetSlip=BrakeControllerConfig.Abs.TargetSlip;
                BrakeControllerState.Abs[I].FeedForward=1.;
                BrakeControllerState.Abs[I].bInitialized=true;
            }
            BrakeControllerState.Ebd.FrontShare=BrakeControllerConfig.Ebd.BaseFrontShare;
            BrakeControllerState.Ebd.FrontLeftTrim=0.;
            BrakeControllerState.Ebd.RearLeftTrim=0.;
            BrakeControllerState.Ebd.bInitialized=true;
            BrakeControllerState.RegenBlend.Handoff=BrakeControllerConfig.Regen.bEnabled ? 0. : 1.;
            BrakeControllerState.RegenBlend.BlendScale=BrakeControllerConfig.Regen.bEnabled ? 0. : 1.;
            BrakeControllerState.RegenBlend.bInitialized=true;
            BrakeState.PressureFront=0.;
            BrakeState.PressureRear=0.;
            for (int32 I=0; I<4; ++I) BrakeState.AbsScale[I]=1.;

            // Clear gravel/grass debris and transient lock timers (preserve Flatspot wear).
            BrakeSurfaceState.Debris=0.;
            BrakeSurfaceState.Spread=0.;
            for (int32 I=0; I<4; ++I)
            {
                BrakeSurfaceState.WheelDebris[I]=0.;
                BrakeSurfaceState.LockTime[I]=0.;
            }

            // Clear transient wheel, unsprung, and relaxation slips (preserve tire thermal/wear).
            for (int32 I=0; I<4; ++I)
            {
                Tire[I].RelaxKappa=0.;
                Tire[I].RelaxAlpha=0.;
                WheelOmega[I]=0.;
                WheelSlipMeasured[I]=0.;
                WheelSlideScale[I]=1.;
                WheelDynInitialized[I]=false;
                WheelDriveTorqueRequestNm[I]=0.;
                WheelLockTime[I]=0.;
                WheelSpinTime[I]=0.;
                WheelLocked[I]=false;
                WheelSpinning[I]=false;
                UnsprungZ[I]=0.;
                UnsprungVz[I]=0.;
                UnsprungTireLoadN[I]=0.;
                GravelSinkageM[I]=0.;
                UnsprungInitialized[I]=false;
                WheelPhaseRad[I]=0.;
                AssistBrakeDeltaNm[I]=0.;
            }
            WheelModalState.Reset();
            // Physics 1.6 Wave 1A: Intentionally preserve DamageState across track recovery
            // so RecoverPlayerToTrack never auto-repairs Realistic damage.
        }
        // Physics 1.3 Pillar 1: Apply circuit-specific FIA GT3 aero trim package and coupled
        // brake cooling duct opening (strictly no-op on SU7 Ultra EV for 0-ULP isolation).
        void ApplyCircuitAeroAndBrakeDuct(ETourAeroTrimPackage InTrim, double InDuctOpening)
        {
            if (!Profile.bGT3())
            {
                AeroTrimPackage=ETourAeroTrimPackage::SilverstoneBaseline;
                BrakeDuctOpening=-1.;
                return;
            }
            AeroTrimPackage=InTrim;
            const double ClampedDuct=FMath::IsFinite(InDuctOpening)
                ? FMath::Clamp(InDuctOpening,0.,1.)
                : -1.;
            BrakeDuctOpening=ClampedDuct;
            if (ClampedDuct>=0.)
            {
                BrakeControllerConfig.Hardware.Front.DuctOpening=ClampedDuct;
                BrakeControllerConfig.Hardware.Rear.DuctOpening=ClampedDuct;
            }
        }
        // Physics 1.4 Pillar 1C: Opt-in endurance fuel stint setup (strictly no-op on SU7 EV).
        void ConfigureFuelStint(double InFuelKg, bool bInConsumeFuel = true)
        {
            FuelStint.Configure(Profile, InFuelKg, bInConsumeFuel);
        }
        // Switch to a vehicle profile and rebuild all profile-dependent state.
        void ApplyProfile(const FVehicleProfile& In)
        {
            Profile=In;
            Reset();
        }
        // Rollback profile: calibrated pre-overhaul compatibility path (also
        // used by the stateless 6-argument Step overload and -TourPhysicsCompat).
        void ResetCompat()
        {
            Profile=FVehicleProfile();
            bBrakeV2=false;
            Reset();
            Combined=TourTire::ECombinedMode::LateralPriority;
            bLongitudinalTransient=false;
            bBrakeV2=false;
            bAeroGT=false;
            bAssists=false;
            bSurfaceActive=false;
            bSteeringActive=false;
            bPhysicsCompat=true;
            bContactFootprint=false;
            bWheelDynamics=false;
            bUnsprungDynamics=false;
            bRoadRoughnessActive=false;
            bUseTireMF62=false;
            for (int32 I=0; I<4; ++I)
            {
                UnsprungZ[I]=0.; UnsprungVz[I]=0.; UnsprungTireLoadN[I]=0.;
                GravelSinkageM[I]=0.;
                UnsprungInitialized[I]=false;
                WheelPhaseRad[I]=0.;
            }
            bFlatspotLoadPerturbation=false;
            WheelModalState.Reset();
            DamageState.Reset(TourDamage::EDamageMode::Off);
            for (int32 I=0; I<4; ++I)
            {
                WheelOmega[I]=0.; WheelSlipMeasured[I]=0.; WheelSlideScale[I]=1.;
                WheelDynInitialized[I]=false; WheelDriveTorqueRequestNm[I]=0.;
                WheelLockTime[I]=0.; WheelSpinTime[I]=0.;
                WheelLocked[I]=false; WheelSpinning[I]=false;
            }
            AssistLateralAccelMps2=AssistYawAccelRadS2=AssistRollRad=0.;
            AssistSteerRateRadS=AssistDownforceN=0.;
            AssistLastYawRateRad=AssistLastSteerRad=0.;
            bAssistInputsInitialized=false;
            AssistRegenScale=1.;
            AeroRideHeightFrontM=AeroRideHeightRearM=Constants::DefaultAeroRideHeightM;
            AeroPitchRad=AeroRollRad=AeroYawRad=0.;
            AeroCoolantTempC=Constants::DefaultAeroCoolantTempC;
            AeroDraft=0.;
            AeroTrimPackage=ETourAeroTrimPackage::SilverstoneBaseline;
            BrakeDuctOpening=-1.;
            AeroAirDensityKgM3=FSpec::AirDensity;
            AeroWindWorldMps=FVector::ZeroVector;
            AeroAirSpeedOverrideMps=-1.;
            TrackAmbientTempC=TourPhysics::FTrackEnvironment::DefaultDryAmbientTempC;
            LiveRoadGradientDeg=0.;
            LiveRoadCrossSlopeDeg=0.;
            bElasticDriveline=false;
            bGearReflectedInertia=false;
            DrivelineTorsion.Reset();
            FuelStint.Reset(Profile);
            LastAxleFxFrontN=LastAxleFxRearN=0.;
            AssistConfig=TourAssists::FConfig();
            AssistState.Reset();
            AssistYawRateRad=AssistSteerRad=AssistSideslipRad=0.;
            for (double& Delta : AssistBrakeDeltaNm) Delta=0.;
            CombinedLateralYield=0.;
            ActiveLateralGripScale=1.;
            BrakeSpec=TourBrakes::FBrakeSpec::ProductionCompat();
            TourBrakes::ResetState(BrakeState,BrakeSpec);
            // Restore the calibrated road compound and pre-overhaul flat thermal/pressure
            // rollback parameters so compat reproduces the pre-overhaul envelope bit-exactly.
            Params=TourTire::FParams();
            Params.HeatFraction=Constants::CompatHeatFraction;
            Params.CarcassHeatFraction=Constants::CompatCarcassHeatFraction;
            Params.TreadHeatCapacityJPerK=Constants::CompatTreadHeatCapJPerK;
            Params.CarcassHeatCapacityJPerK=Constants::CompatCarcassHeatCapJPerK;
            Params.CoolBaseWPerK=2.;
            Params.CoolSpeedWPerKPerMps=Constants::CompatCoolSpeedWPerKPerMps;
            Params.CarcassCoolWPerK=1.;
            Params.CarcassCoolSpeedWPerKPerMps=Constants::CompatCarcassCoolSpeedWPerKPerMps;
            Params.TreadCarcassWPerK=Constants::CompatTreadCarcassWPerK;
            Params.MaxTreadC=Constants::CompatMaxTreadC;
            Params.PressureGripSensitivity=0.;
            Params.ColdPressureKPa=Constants::CompatPressureKPa;
            Params.PressureOptimalKPa=Constants::CompatPressureKPa;
            Params.WearRatePerMJ=Constants::CompatWearRatePerMJ;
            Params.GrainColdRatePerMJ=Constants::CompatGrainColdRatePerMJ;
            Params.GrainColdPowerW=Constants::CompatGrainColdPowerW;
            Params.GrainRecoveryPerS=Constants::CompatGrainRecoveryPerS;
            Params.HeatCycleWear=0.;
            Params.HeatCycleGripLoss=0.;
            Compound=TourBrakeGrip::FCompoundSpec::RoadPS4S();
            TourBrakeGrip::ApplyCompound(Compound,Params);
            for (int32 I=0; I<4; ++I) EffectiveTreadDepthMm[I]=Compound.WetDrainSpec.TreadDepthMm;
            Params.RelaxLatM=Constants::DefaultRelaxLatM;
            Params.RelaxLongM=Constants::DefaultRelaxLongM;
            for (auto& T : Tire) TourTire::InitState(T,Params,Constants::DefaultTireWarmTempC);
            LaunchEnvelope=TourBrakeGrip::FLaunchEnvelopeSpec::Default();
            LaunchEnvelope.bEnabled=false;
            bBrakePackage=false;
            AeroBrakeSpec=TourBrakeAero::FActiveAeroSpec::Baseline();
            TourBrakeAero::ResetState(AeroBrakeState);
            BrakeControllerConfig=TourBrakeController::FControllerConfig::Compat();
            TourBrakeController::ResetState(BrakeControllerState,BrakeControllerConfig);
            RegenSpec=TourBrakeDrivetrain::FRegenSpec::Production();
            TourBrakeDrivetrain::ResetState(RegenState,RegenSpec);
            TourBrakeSurface::ResetState(BrakeSurfaceState);
            bBrakeSurfaceActive=false;
            bStartHold=false;
            StartHoldVirtualRpm=0.;
            bStartHoldAnchorValid=false;
            StartHoldAnchorM=FVector::ZeroVector;
            for (int32 I=0; I<4; ++I) LastSyncedWear[I]=0.;
        }
        FVehicleState() { Reset(); }
    };

    // Physics 1.4 Pillar 1A: Unconditionally A-stable backward-Euler 1-DOF overdamped torsional
    // driveline ODE (I_eq * d^2(theta)/dt^2 + C_t * d(theta)/dt + K_t * theta = InputAxleTorqueNm,
    // T_out = K_t * theta, zeta_t >= 0.72 -> step overshoot <= 2.0%).
    double StepTorsionalDriveline(FDrivelineTorsionState& State, double InputAxleTorqueNm,
        double StiffnessNmPerRad, double DampingRatio, double ReducedAxleInertiaKgM2, double Dt);

    // Physics 1.4 Pillar 1A: Zero-double-counting per-wheel effective rotational inertia (kg*m^2).
    // SU7 EV / compat stays locked at FSpec::WheelInertiaKgM2 (1.2); GT3 uses FGt3DrivelineTable
    // bare wheel inertias plus gear-reflected engine inertia weighted by c_clutch * (1 - SpinCoupleBlend),
    // with physical 2-mass elastic half-shaft vibration isolation during high-frequency ABS solenoid cycling
    // (AbsIsolationBlend in [0..1]; 0 = full sustained reflected inertia, 1 = active Bosch M5 ABS cycling).
    double ComputeEffectiveWheelInertiaKgM2(const FVehicleProfile& Profile, int32 Corner,
        int32 Gear, double ClutchEngagement, bool bClutchOpenShift,
        double SpinCoupleBlend, bool bReflectedInertiaEnabled,
        double AbsIsolationBlend = 0.);

    double Grip(double LoadN,bool Asphalt);
    double Drag(double SpeedMps);
    double Downforce(double SpeedMps);
    // Normalized combined-slip shape g(r): cubic rise to the peak at r=1,
    // then a smooth fall to the sliding plateau.
    double SlipShape(double R);
    // Remaining longitudinal capacity fraction after the lateral force at
    // normalized slip angle qy (friction ellipse with lateral priority).
    double LongitudinalLimit(double Qy);
    // Resolves the driver's net longitudinal force request against the given
    // lateral slip demand qy. Lateral force follows SlipShape and the
    // friction ellipse caps qx; default ABS/TCS preserves lateral grip.
    void CombinedForces(double GripN,double Qy,double FxRequest,
        double& Qx,double& Fx,double& Fy,double& G);
    // Straight-line upper bound for speed planning. Actual grip depends on each contact.
    double FullDriveN(double SpeedMps,double AvailableDCWatts);
    FOutput Step(const FContact (&Contacts)[4],double SpeedMps,double Pedal,double Brake,
                 FBattery& Pack,double Dt);
    FOutput Step(const FContact (&Contacts)[4],double SpeedMps,double Pedal,double Brake,
                 FBattery& Pack,FVehicleState* Vehicle,double Dt);
}
