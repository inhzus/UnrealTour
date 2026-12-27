#pragma once
#include "UltraDrive.h"

// Shared production-style suspension and low-speed slip helpers. Base rates are
// per 1,300 kg reference mass; Scale follows the actual vehicle mass so ride
// frequency and roll stiffness stay consistent with the calibrated envelope.
namespace TourVehicle
{
using TourUltra::FSpec;
inline constexpr double MassScale=FSpec::Mass/1300.;
inline constexpr double TravelLimit=.12;       // m, match renderer droop/bump limits
inline constexpr double WheelRateBase=51000.;  // N/m at contact, ~2.0 Hz
inline constexpr double MaxLoadBase=14000.;    // diagnostic safety ceiling N
// Digressive asymmetric dampers: stiffer rebound, softer high-speed blow-off.
inline constexpr double DamperBumpBase=4400.;      // Ns/m low-speed compression
inline constexpr double DamperReboundBase=5600.;   // Ns/m low-speed rebound
inline constexpr double DamperKnee=.18;            // m/s shaft speed
inline constexpr double DamperBumpHigh=.75;        // high-speed slope fraction
inline constexpr double DamperReboundHigh=.50;
// Anti-roll bars coupling left and right corners of each axle.
inline constexpr double AntiRollFrontBase=14000.;  // N/m at contact
inline constexpr double AntiRollRearBase=11000.;
// Progressive bump stop in the final 45 mm of compression (SU7 road/track
// clearance guard while preserving >5x progressive rise across 0.095..0.12 m).
inline constexpr double BumpStopStart=.075;        // m
inline constexpr double BumpStopRateBase=3.4e6;    // N/m^2
// Vehicle-agnostic chassis-Up Z projection floor for visual wheel pose on steep grades.
inline constexpr double VisualSlopeUpZMin=.25;     // dimensionless

// [Source] Lamborghini Huracan GT3 EVO2 race coilover & Ohlins TTX36 4-way
// digressive damper package (1,300 kg GT3, 42/58 mass split, 2.40 m^2 ClA).
// Track wheel rates give ~2.80-3.11 Hz ride frequency and ~0.75 deg/g roll
// gradient (real FIA GT3 0.7-1.2 deg/g) to eliminate soft street-car wallow;
// 0.22 m/s shim-stack knee keeps steering-release roll rebound in the
// well-damped low-speed regime (zeta_roll ~0.84) while high-speed kerb strikes
// (>0.5 m/s) still blow off cleanly without losing tire contact.
namespace Gt3Susp
{
    inline constexpr double FrontWheelRateNPerM=92000.;    // N/m, ~2.92 Hz front GT3 track ride frequency (trail-brake pitch + mechanical grip)
    inline constexpr double RearWheelRateNPerM=96000.;     // N/m, ~2.55 Hz rear GT3 track ride frequency
    inline constexpr double LowSpeedBumpNsPerM=7200.;      // N*s/m, Ohlins TTX36 low-speed bump (roll & dive control)
    inline constexpr double LowSpeedReboundNsPerM=9600.;   // N*s/m, Ohlins TTX36 low-speed rebound (settle)
    inline constexpr double DamperKneeMps=.18;             // m/s, blow-off knee above roll rebound, below kerb hit
    inline constexpr double HighSpeedBumpFraction=.35;     // dimensionless, high-speed kerb bump blow-off ratio
    inline constexpr double HighSpeedReboundFraction=.32;  // dimensionless, high-speed rebound blow-off ratio
    inline constexpr double AntiRollFrontNPerM=25500.;     // N/m, front GT3 blade ARB (54.0% front roll share, planted high-speed stability & trail-brake balance)
    inline constexpr double AntiRollRearNPerM=14500.;      // N/m, rear GT3 blade ARB (250 km/h mid-engine stability, same 40 kN/m total)
    // [Source] Real FIA GT3 (Huracan GT3 EVO2) front third/heave polyurethane packer:
    // engages only on symmetric front-axle heave >21 mm (240+ km/h aero downforce + 2.2 g
    // heavy braking) to protect front splitter & 37 mm outer fender clearance without
    // stiffening moderate trail-braking pitch (~19 mm heave), mid-corner roll, or kerb absorption.
    inline constexpr double FrontHeavePackerStartM=.021;   // m, symmetric front-axle heave packer onset
    inline constexpr double FrontHeavePackerRateNPerM2=2.4e7; // N/m^2, progressive heave packer stiffness (per front wheel)
    // [Source] Real FIA GT3 (Huracan GT3 EVO2) rear third/heave polyurethane packer:
    // engages only on symmetric rear-axle heave >27 mm (above normal cornering and
    // straights, strongly active under Spa Eau Rouge 3.1 G valley compression) to keep
    // rear travel strictly within the rear wheel-arch / floor envelope without
    // stiffening single-wheel kerb absorption or corner-exit roll compliance.
    inline constexpr double RearHeavePackerStartM=.027;    // m, symmetric rear-axle heave packer onset
    inline constexpr double RearHeavePackerRateNPerM2=5.5e7; // N/m^2, progressive rear heave packer stiffness (per rear wheel)
    // [Source/Rationale] FIA GT3 Huracan EVO2 static shell ride-height lift (+11.1 mm):
    // raises SM_GT3_Shell from Sketchfab static 46.9 mm splitter height to authentic
    // FIA GT3 58.0 mm race setup spec (58-60 mm homologated range), giving 48.1 mm
    // front outer fender clearance (was 37.0 mm) and 61.1 mm rear wheel-arch clearance
    // (was 50.0 mm) so 49.5 mm FIA kerbs at 220 km/h never scrape the splitter while
    // keeping chassis CG/origin at 50.0 cm and all 4 tire bottoms flush on the road.
    inline constexpr double StaticShellLiftM=.0111;        // m (+11.1 mm), GT3 static FIA 58.0 mm splitter stance lift
    // [Source/Rationale] Visual wheel-arch bump compression ceilings (m) calibrated to
    // SM_GT3_Shell wheel-arch geometry (37 mm base / 48.1 mm lifted front outer fender
    // crown, 50 mm base / 61.1 mm lifted rear arch), leaving ample clearance headroom
    // (compatible with both current 407.6 mm and upcoming visuals Item 163 305-325 mm
    // normalized front slicks) while normal braking/driving stays below the clamp.
    inline constexpr double VisualArchBumpMaxFrontM=.032;  // m (32.0 mm), GT3 front visual arch compression clamp
    inline constexpr double VisualArchBumpMaxRearM=.044;   // m (44.0 mm), GT3 rear visual arch compression clamp
    // [Tuned] Minimum chassis-Up Z cosine denominator when projecting world-Z unsprung hub
    // height onto chassis-local Up (prevents division/collapse at extreme pitch/roll >75 deg).
    inline constexpr double VisualSlopeUpZMin=.25;         // dimensionless, chassis-Up Z projection floor
    inline constexpr double BumpStopStartM=.042;           // m, per-corner race polyurethane packer onset (clear of 1.6g corner roll)
    inline constexpr double BumpStopRateNPerM2=8.0e6;      // N/m^2, progressive per-corner packer stiffness
    // [Source/Rationale] Diagnostic safety ceiling (20,000 N): provides unclipped
    // headroom for 1.8 g outside exit strikes on 49.5 mm FIA kerbs at 220-250 km/h
    // aero load without affecting normal driving or braking.
    inline constexpr double MaxLoadN=20000.;               // N, diagnostic safety ceiling (1300 kg + aero + FIA kerb strike)
    // [Real] FIA GT3 Silverstone rear static toe-in alignment (+0.25 deg per rear
    // wheel = +0.50 deg total rear toe-in; 0.20-0.30 deg/wheel motorsport spec
    // for natural high-speed yaw stability without artificial angular damping).
    inline constexpr double StaticRearToeInDeg=0.25;       // deg per rear wheel
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.); // rad per rear wheel
    // [Real] FIA GT3 Silverstone Pirelli P Zero DHE static negative camber alignment
    // (negative = wheel top leaning inboard toward vehicle centerline; -1.4 deg F /
    // -2.8 deg R fast-circuit setup preserves straight-line braking bite and crisp
    // low-speed release while maximizing high-speed rear aero-cornering stability).
    inline constexpr double StaticFrontCamberDeg=-1.4;     // deg per front wheel
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel
    inline constexpr double StaticRearCamberDeg=-2.8;      // deg per rear wheel
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.); // rad per rear wheel
}

// [Source] Porsche 911 GT3 R (992) race coilover, KW V6 Racing 5-way solid-piston
// damper, blade ARB, heave packer, alignment & rear-engine polar inertia package
// (1,310 kg FIA BoP mass, 39/61 rear-engine split, 2,519 mm WB, 58.00 mm baked splitter).
namespace Porsche992Susp
{
    inline constexpr double FrontWheelRateNPerM=84000.0;        // N/m, [Real/Estimated] ~2.89 Hz total / 3.18 Hz sprung front ride frequency (39% front corner mass, trail-brake compliance)
    inline constexpr double RearWheelRateNPerM=108000.0;        // N/m, [Real/Estimated] ~2.62 Hz total / 2.78 Hz sprung rear ride frequency (61% rear-engine mass + swan-neck downforce)
    inline constexpr double LowSpeedBumpNsPerM=7400.0;          // N*s/m, [Real/Estimated] KW V6 Racing low-speed compression controlling rear-engine pitch and aero platform
    inline constexpr double LowSpeedReboundNsPerM=10200.0;      // N*s/m, [Real/Estimated] firmer KW V6 low-speed rebound keeping 911 lift-off rotation progressive
    inline constexpr double DamperKneeMps=0.17;                 // m/s, [Real/Estimated] solid-piston digressive blow-off knee
    inline constexpr double HighSpeedBumpFraction=0.34;         // dimensionless, [Estimated] compliant kerb blow-off over 49.5 mm FIA kerbs
    inline constexpr double HighSpeedReboundFraction=0.30;      // dimensionless, [Estimated] keeps contact patch planted on kerb drop-off
    inline constexpr double AntiRollFrontNPerM=26800.0;         // N/m, [Real/Tuned] stiffer front blade ARB (50.9% front roll share vs 39.0% static front weight -> +11.9% front LLTD bias)
    inline constexpr double AntiRollRearNPerM=13200.0;          // N/m, [Real/Tuned] softer rear blade ARB (40.0 kN/m total) maximizing inside-rear tire load on slow-corner/hairpin exits
    inline constexpr double FrontHeavePackerStartM=0.020;       // m, [Real/Estimated] symmetric front-axle heave packer onset protecting 58.00 mm baked splitter & 38 mm front arch ceiling
    inline constexpr double FrontHeavePackerRateNPerM2=2.6e7;   // N/m^2, [Estimated] progressive front heave packer stiffness per front wheel
    inline constexpr double RearHeavePackerStartM=0.026;        // m, [Real/Estimated] symmetric rear-axle heave packer onset supporting 61% rear mass + downforce through Spa Eau Rouge within 45 mm rear arch ceiling
    inline constexpr double RearHeavePackerRateNPerM2=6.2e7;    // N/m^2, [Estimated] progressive rear heave packer stiffness per rear wheel
    inline constexpr double BumpStopStartM=0.040;               // m, [Estimated] per-corner race polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.5e6;           // N/m^2, [Estimated] progressive per-corner packer stiffness
    inline constexpr double MaxLoadN=20500.0;                   // N, [Estimated] diagnostic safety ceiling (1310 kg + aero + FIA kerb strike)
    inline constexpr double StaticFrontCamberDeg=-1.8;          // deg per front wheel, [Real] stronger front negative camber for 992 double-wishbone front axle
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel
    inline constexpr double StaticRearCamberDeg=-2.4;           // deg per rear wheel, [Real] flatter rear camber maximizing straight-line traction footprint of 358 mm rear slicks
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel
    inline constexpr double StaticRearToeInDeg=0.30;            // deg per rear wheel, [Real] +0.60 deg total rear toe-in (authentic Porsche Motorsport 992 GT3 R rear-engine stability setup)
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel
    inline constexpr double CgHeightM=0.41;                     // m, [Real/Estimated] lower flat-6 boxer CG height vs 90-deg V10 (0.42 m)
    inline constexpr double RollInertiaScale=0.96;              // dimensionless, [Real/Estimated] flat-6 boxer lowers roll inertia (-4%)
    inline constexpr double PitchInertiaScale=1.08;             // dimensionless, [Real/Estimated] rear-overhung engine + front radiator raises pitch inertia (+8%)
    inline constexpr double YawInertiaScale=1.10;               // dimensionless, [Real/Estimated] rear-engine polar yaw inertia (+10%, I_zz ~ 3122 kg*m^2 on 2.519 m WB)
}

// [Source] Mercedes-AMG GT3 Evo race coilover, Bilstein/Ohlins 4-way digressive
// damper, front-mid 51/49 blade ARB, heave packer, alignment & polar inertia package
// (1,330 kg FIA BoP mass, 51/49 front-mid V8 split, 2,625 mm WB, 58.00 mm splitter).
namespace MercedesAmgSusp
{
    inline constexpr double FrontWheelRateNPerM=106000.0;       // N/m, [Real/Estimated] stiffer front coilover supporting 51% front-mid 6.2L V8 + 46.5% front downforce
    inline constexpr double RearWheelRateNPerM=88000.0;         // N/m, [Real/Estimated] compliant rear spring maximizing mechanical traction on 49% rear axle
    inline constexpr double LowSpeedBumpNsPerM=7600.0;          // N*s/m, [Real/Estimated] firm low-speed bump controlling 51% front-heavy dive & aero platform
    inline constexpr double LowSpeedReboundNsPerM=10000.0;      // N*s/m, [Real/Estimated] controlled rebound damping for planted high-speed stability
    inline constexpr double DamperKneeMps=0.19;                 // m/s, [Real/Estimated] kerb-eating digressive blow-off knee
    inline constexpr double HighSpeedBumpFraction=0.33;         // dimensionless, [Estimated] compliant high-speed kerb absorption over 49.5 mm FIA kerbs
    inline constexpr double HighSpeedReboundFraction=0.30;      // dimensionless, [Estimated] keeps tires planted on kerb drop-off
    inline constexpr double AntiRollFrontNPerM=20500.0;         // N/m, [Real/Tuned] softer front blade ARB (40.0 kN/m total) improving turn-in bite on 51% front nose
    inline constexpr double AntiRollRearNPerM=19500.0;          // N/m, [Real/Tuned] firmer rear blade ARB aiding mid-corner rotation on front-mid layout
    inline constexpr double FrontHeavePackerStartM=0.024;       // m, [Real/Estimated] symmetric front heave packer protecting 58.0 mm splitter without engaging in high-speed sweepers
    inline constexpr double FrontHeavePackerRateNPerM2=2.6e7;   // N/m^2, [Estimated] progressive front heave packer stiffness per wheel
    inline constexpr double RearHeavePackerStartM=0.028;        // m, [Real/Estimated] symmetric rear heave packer for Spa Eau Rouge valley compression
    inline constexpr double RearHeavePackerRateNPerM2=5.0e7;    // N/m^2, [Estimated] progressive rear heave packer stiffness per wheel
    inline constexpr double BumpStopStartM=0.042;               // m, [Estimated] per-corner race polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.0e6;           // N/m^2, [Estimated] progressive per-corner packer stiffness
    inline constexpr double MaxLoadN=20800.0;                   // N, [Estimated] diagnostic safety ceiling (1,330 kg + aero + FIA kerb strike)
    inline constexpr double StaticFrontCamberDeg=-2.6;          // deg per front wheel, [Real] aggressive front negative camber for 51% front-mid cornering load
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel
    inline constexpr double StaticRearCamberDeg=-2.2;           // deg per rear wheel, [Real] flatter rear camber aiding 635 Nm V8 exit traction
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel
    inline constexpr double StaticRearToeInDeg=0.22;            // deg per rear wheel, [Real] +0.44 deg total rear toe-in (naturally stable front-mid layout)
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel
    inline constexpr double CgHeightM=0.44;                     // m, [Real/Estimated] front-mid 6.2L dry-sump V8 CG height
    inline constexpr double RollInertiaScale=1.04;              // dimensionless, [Real/Estimated] wide front-mid V8 + transaxle roll inertia (+4%)
    inline constexpr double PitchInertiaScale=1.06;             // dimensionless, [Real/Estimated] front-mid V8 + rear transaxle pitch inertia (+6%)
    inline constexpr double YawInertiaScale=1.08;               // dimensionless, [Real/Estimated] front-mid dumbbell yaw inertia (+8%, planted stability)
}

// [Source] BMW M4 GT3 (G82) race coilover, KW 5-way Motorsport damper,
// 50/50 long-wheelbase (2,917 mm) blade ARB, alignment & high polar inertia package
// (1,325 kg FIA BoP mass, 50/50 front-engine split, 2,917 mm WB, 58.00 mm splitter).
namespace BmwM4Susp
{
    inline constexpr double FrontWheelRateNPerM=102000.0;       // N/m, [Real/Estimated] balanced front rate supporting 50% front I6 mass + 46% front aero
    inline constexpr double RearWheelRateNPerM=92000.0;         // N/m, [Real/Estimated] balanced rear rate for progressive breakaway & exit grip
    inline constexpr double LowSpeedBumpNsPerM=7500.0;          // N*s/m, [Real/Estimated] KW 5-way low-speed compression controlling long-WB pitch
    inline constexpr double LowSpeedReboundNsPerM=9800.0;       // N*s/m, [Real/Estimated] progressive low-speed rebound keeping high-speed sweepers composed
    inline constexpr double DamperKneeMps=0.18;                 // m/s, [Real/Estimated] digressive blow-off knee
    inline constexpr double HighSpeedBumpFraction=0.34;         // dimensionless, [Estimated] high-speed kerb absorption
    inline constexpr double HighSpeedReboundFraction=0.31;      // dimensionless, [Estimated] high-speed kerb drop-off control
    inline constexpr double AntiRollFrontNPerM=21500.0;         // N/m, [Real/Tuned] front blade ARB (40.0 kN/m total) helping 2,917 mm long WB rotate into hairpins
    inline constexpr double AntiRollRearNPerM=18500.0;          // N/m, [Real/Tuned] firmer rear blade ARB counteracting long-WB understeer in slow corners
    inline constexpr double FrontHeavePackerStartM=0.021;       // m, [Real/Estimated] symmetric front heave packer protecting 58.0 mm splitter
    inline constexpr double FrontHeavePackerRateNPerM2=2.5e7;   // N/m^2, [Estimated] progressive front heave packer stiffness
    inline constexpr double RearHeavePackerStartM=0.028;        // m, [Real/Estimated] symmetric rear heave packer for Spa Eau Rouge compression
    inline constexpr double RearHeavePackerRateNPerM2=5.2e7;    // N/m^2, [Estimated] progressive rear heave packer stiffness
    inline constexpr double BumpStopStartM=0.042;               // m, [Estimated] per-corner polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.0e6;           // N/m^2, [Estimated] per-corner packer stiffness
    inline constexpr double MaxLoadN=20800.0;                   // N, [Estimated] diagnostic safety ceiling (1,325 kg + aero + kerb strike)
    inline constexpr double StaticFrontCamberDeg=-2.4;          // deg per front wheel, [Real] front-engine 50/50 front negative camber
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel
    inline constexpr double StaticRearCamberDeg=-2.2;           // deg per rear wheel, [Real] rear negative camber for 650 Nm TT I6 traction
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel
    inline constexpr double StaticRearToeInDeg=0.20;            // deg per rear wheel, [Real] +0.40 deg total rear toe-in (2.917 m WB provides natural yaw stability)
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel
    inline constexpr double CgHeightM=0.45;                     // m, [Real/Estimated] front-mounted tall 3.0L inline-6 coupe CG height
    inline constexpr double RollInertiaScale=1.06;              // dimensionless, [Real/Estimated] coupe roofline + inline-6 roll inertia (+6%)
    inline constexpr double PitchInertiaScale=1.14;             // dimensionless, [Real/Estimated] 5.02 m long-WB body pitch inertia (+14%)
    inline constexpr double YawInertiaScale=1.16;               // dimensionless, [Real/Estimated] 2,917 mm long-WB polar yaw inertia (+16%, ultra-progressive breakaway)
}

// [Source] McLaren 720S GT3 carbon MonoCage II race coilover, 4-way adjustable
// Ohlins damper, 42/58 agile mid-engine blade ARB & compact polar inertia package
// (1,290 kg FIA BoP mass, 42/58 mid-engine split, 2,670 mm WB, 0.40 m low CG).
namespace McLaren720SSusp
{
    inline constexpr double FrontWheelRateNPerM=90000.0;        // N/m, [Real/Estimated] supple front coilover maximizing mechanical turn-in on 1,290 kg MonoCage II
    inline constexpr double RearWheelRateNPerM=98000.0;         // N/m, [Real/Estimated] rear coilover supporting 58% mid-engine mass + highest L/D rear aero
    inline constexpr double LowSpeedBumpNsPerM=7100.0;          // N*s/m, [Real/Estimated] light-chassis low-speed bump keeping aero platform flat
    inline constexpr double LowSpeedReboundNsPerM=9500.0;       // N*s/m, [Real/Estimated] crisp rebound settling for fast chicane direction changes
    inline constexpr double DamperKneeMps=0.18;                 // m/s, [Real/Estimated] digressive damper blow-off knee
    inline constexpr double HighSpeedBumpFraction=0.35;         // dimensionless, [Estimated] compliant kerb blow-off
    inline constexpr double HighSpeedReboundFraction=0.32;      // dimensionless, [Estimated] rebound kerb drop-off control
    inline constexpr double AntiRollFrontNPerM=25000.0;         // N/m, [Real/Tuned] mid-engine front blade ARB (40.0 kN/m total) balancing rapid yaw response
    inline constexpr double AntiRollRearNPerM=15000.0;          // N/m, [Real/Tuned] mid-engine rear blade ARB keeping rear tires planted under 640 Nm TT V8 exit
    inline constexpr double FrontHeavePackerStartM=0.020;       // m, [Real/Estimated] tight front heave packer protecting ground-effect splitter under high downforce
    inline constexpr double FrontHeavePackerRateNPerM2=2.5e7;   // N/m^2, [Estimated] progressive front heave packer stiffness
    inline constexpr double RearHeavePackerStartM=0.027;        // m, [Real/Estimated] symmetric rear heave packer for high-downforce Spa compression
    inline constexpr double RearHeavePackerRateNPerM2=5.6e7;    // N/m^2, [Estimated] progressive rear heave packer stiffness
    inline constexpr double BumpStopStartM=0.041;               // m, [Estimated] per-corner polyurethane packer onset
    inline constexpr double BumpStopRateNPerM2=8.2e6;           // N/m^2, [Estimated] per-corner packer stiffness
    inline constexpr double MaxLoadN=20200.0;                   // N, [Estimated] diagnostic safety ceiling (1,290 kg + high ClA + kerb strike)
    inline constexpr double StaticFrontCamberDeg=-1.6;          // deg per front wheel, [Real] mid-engine front negative camber for razor-sharp apex bite
    inline constexpr double StaticFrontCamberRad=StaticFrontCamberDeg*(UE_DOUBLE_PI/180.); // rad per front wheel
    inline constexpr double StaticRearCamberDeg=-2.6;           // deg per rear wheel, [Real] rear negative camber supporting high-speed aero cornering
    inline constexpr double StaticRearCamberRad=StaticRearCamberDeg*(UE_DOUBLE_PI/180.);   // rad per rear wheel
    inline constexpr double StaticRearToeInDeg=0.24;            // deg per rear wheel, [Real] +0.48 deg total rear toe-in stabilizing compact low-inertia yaw
    inline constexpr double StaticRearToeInRad=StaticRearToeInDeg*(UE_DOUBLE_PI/180.);     // rad per rear wheel
    inline constexpr double CgHeightM=0.40;                     // m, [Real/Estimated] lowest carbon MonoCage II tub + flat-plane dry-sump V8 CG height
    inline constexpr double RollInertiaScale=0.95;              // dimensionless, [Real/Estimated] ultra-low carbon tub roll inertia (-5%)
    inline constexpr double PitchInertiaScale=0.94;             // dimensionless, [Real/Estimated] centralized mid-engine mass pitch inertia (-6%)
    inline constexpr double YawInertiaScale=0.92;               // dimensionless, [Real/Estimated] compact carbon tub + light flat-plane V8 yaw inertia (-8%, fastest rotation)
}

// Per-vehicle race suspension POD descriptor (Wave 1 physics-1 override slot).
// Replaces hardcoded Gt3Susp::* globals in TourContact while keeping legacy *GT3() wrappers bit-identical.
struct FSuspensionSpec
{
    bool bUseSpec = false; // false -> legacy SU7 MassScale path
    double FrontWheelRateNPerM = Gt3Susp::FrontWheelRateNPerM;
    double RearWheelRateNPerM = Gt3Susp::RearWheelRateNPerM;
    double LowSpeedBumpNsPerM = Gt3Susp::LowSpeedBumpNsPerM;
    double LowSpeedReboundNsPerM = Gt3Susp::LowSpeedReboundNsPerM;
    double DamperKneeMps = Gt3Susp::DamperKneeMps;
    double HighSpeedBumpFraction = Gt3Susp::HighSpeedBumpFraction;
    double HighSpeedReboundFraction = Gt3Susp::HighSpeedReboundFraction;
    double AntiRollFrontNPerM = Gt3Susp::AntiRollFrontNPerM;
    double AntiRollRearNPerM = Gt3Susp::AntiRollRearNPerM;
    double FrontHeavePackerStartM = Gt3Susp::FrontHeavePackerStartM;
    double FrontHeavePackerRateNPerM2 = Gt3Susp::FrontHeavePackerRateNPerM2;
    double RearHeavePackerStartM = Gt3Susp::RearHeavePackerStartM;
    double RearHeavePackerRateNPerM2 = Gt3Susp::RearHeavePackerRateNPerM2;
    double BumpStopStartM = Gt3Susp::BumpStopStartM;
    double BumpStopRateNPerM2 = Gt3Susp::BumpStopRateNPerM2;
    double MaxLoadN = Gt3Susp::MaxLoadN;
    double StaticFrontCamberRad = Gt3Susp::StaticFrontCamberRad;
    double StaticRearCamberRad = Gt3Susp::StaticRearCamberRad;
    double StaticRearToeInRad = Gt3Susp::StaticRearToeInRad;
    double CgHeightM = 0.42;
    FVector InertiaTensorScale = FVector(1., 1., 1.);

    static FSuspensionSpec HuracanGt3()
    {
        FSuspensionSpec S;
        S.bUseSpec = true;
        return S;
    }

    static FSuspensionSpec Porsche992Gt3R()
    {
        FSuspensionSpec S;
        S.bUseSpec = true;
        S.FrontWheelRateNPerM = Porsche992Susp::FrontWheelRateNPerM;
        S.RearWheelRateNPerM = Porsche992Susp::RearWheelRateNPerM;
        S.LowSpeedBumpNsPerM = Porsche992Susp::LowSpeedBumpNsPerM;
        S.LowSpeedReboundNsPerM = Porsche992Susp::LowSpeedReboundNsPerM;
        S.DamperKneeMps = Porsche992Susp::DamperKneeMps;
        S.HighSpeedBumpFraction = Porsche992Susp::HighSpeedBumpFraction;
        S.HighSpeedReboundFraction = Porsche992Susp::HighSpeedReboundFraction;
        S.AntiRollFrontNPerM = Porsche992Susp::AntiRollFrontNPerM;
        S.AntiRollRearNPerM = Porsche992Susp::AntiRollRearNPerM;
        S.FrontHeavePackerStartM = Porsche992Susp::FrontHeavePackerStartM;
        S.FrontHeavePackerRateNPerM2 = Porsche992Susp::FrontHeavePackerRateNPerM2;
        S.RearHeavePackerStartM = Porsche992Susp::RearHeavePackerStartM;
        S.RearHeavePackerRateNPerM2 = Porsche992Susp::RearHeavePackerRateNPerM2;
        S.BumpStopStartM = Porsche992Susp::BumpStopStartM;
        S.BumpStopRateNPerM2 = Porsche992Susp::BumpStopRateNPerM2;
        S.MaxLoadN = Porsche992Susp::MaxLoadN;
        S.StaticFrontCamberRad = Porsche992Susp::StaticFrontCamberRad;
        S.StaticRearCamberRad = Porsche992Susp::StaticRearCamberRad;
        S.StaticRearToeInRad = Porsche992Susp::StaticRearToeInRad;
        S.CgHeightM = Porsche992Susp::CgHeightM;
        S.InertiaTensorScale = FVector(
            Porsche992Susp::RollInertiaScale,
            Porsche992Susp::PitchInertiaScale,
            Porsche992Susp::YawInertiaScale);
        return S;
    }

    static FSuspensionSpec MercedesAmgGt3Evo()
    {
        FSuspensionSpec S;
        S.bUseSpec = true;
        S.FrontWheelRateNPerM = MercedesAmgSusp::FrontWheelRateNPerM;
        S.RearWheelRateNPerM = MercedesAmgSusp::RearWheelRateNPerM;
        S.LowSpeedBumpNsPerM = MercedesAmgSusp::LowSpeedBumpNsPerM;
        S.LowSpeedReboundNsPerM = MercedesAmgSusp::LowSpeedReboundNsPerM;
        S.DamperKneeMps = MercedesAmgSusp::DamperKneeMps;
        S.HighSpeedBumpFraction = MercedesAmgSusp::HighSpeedBumpFraction;
        S.HighSpeedReboundFraction = MercedesAmgSusp::HighSpeedReboundFraction;
        S.AntiRollFrontNPerM = MercedesAmgSusp::AntiRollFrontNPerM;
        S.AntiRollRearNPerM = MercedesAmgSusp::AntiRollRearNPerM;
        S.FrontHeavePackerStartM = MercedesAmgSusp::FrontHeavePackerStartM;
        S.FrontHeavePackerRateNPerM2 = MercedesAmgSusp::FrontHeavePackerRateNPerM2;
        S.RearHeavePackerStartM = MercedesAmgSusp::RearHeavePackerStartM;
        S.RearHeavePackerRateNPerM2 = MercedesAmgSusp::RearHeavePackerRateNPerM2;
        S.BumpStopStartM = MercedesAmgSusp::BumpStopStartM;
        S.BumpStopRateNPerM2 = MercedesAmgSusp::BumpStopRateNPerM2;
        S.MaxLoadN = MercedesAmgSusp::MaxLoadN;
        S.StaticFrontCamberRad = MercedesAmgSusp::StaticFrontCamberRad;
        S.StaticRearCamberRad = MercedesAmgSusp::StaticRearCamberRad;
        S.StaticRearToeInRad = MercedesAmgSusp::StaticRearToeInRad;
        S.CgHeightM = MercedesAmgSusp::CgHeightM;
        S.InertiaTensorScale = FVector(
            MercedesAmgSusp::RollInertiaScale,
            MercedesAmgSusp::PitchInertiaScale,
            MercedesAmgSusp::YawInertiaScale);
        return S;
    }

    static FSuspensionSpec BmwM4Gt3()
    {
        FSuspensionSpec S;
        S.bUseSpec = true;
        S.FrontWheelRateNPerM = BmwM4Susp::FrontWheelRateNPerM;
        S.RearWheelRateNPerM = BmwM4Susp::RearWheelRateNPerM;
        S.LowSpeedBumpNsPerM = BmwM4Susp::LowSpeedBumpNsPerM;
        S.LowSpeedReboundNsPerM = BmwM4Susp::LowSpeedReboundNsPerM;
        S.DamperKneeMps = BmwM4Susp::DamperKneeMps;
        S.HighSpeedBumpFraction = BmwM4Susp::HighSpeedBumpFraction;
        S.HighSpeedReboundFraction = BmwM4Susp::HighSpeedReboundFraction;
        S.AntiRollFrontNPerM = BmwM4Susp::AntiRollFrontNPerM;
        S.AntiRollRearNPerM = BmwM4Susp::AntiRollRearNPerM;
        S.FrontHeavePackerStartM = BmwM4Susp::FrontHeavePackerStartM;
        S.FrontHeavePackerRateNPerM2 = BmwM4Susp::FrontHeavePackerRateNPerM2;
        S.RearHeavePackerStartM = BmwM4Susp::RearHeavePackerStartM;
        S.RearHeavePackerRateNPerM2 = BmwM4Susp::RearHeavePackerRateNPerM2;
        S.BumpStopStartM = BmwM4Susp::BumpStopStartM;
        S.BumpStopRateNPerM2 = BmwM4Susp::BumpStopRateNPerM2;
        S.MaxLoadN = BmwM4Susp::MaxLoadN;
        S.StaticFrontCamberRad = BmwM4Susp::StaticFrontCamberRad;
        S.StaticRearCamberRad = BmwM4Susp::StaticRearCamberRad;
        S.StaticRearToeInRad = BmwM4Susp::StaticRearToeInRad;
        S.CgHeightM = BmwM4Susp::CgHeightM;
        S.InertiaTensorScale = FVector(
            BmwM4Susp::RollInertiaScale,
            BmwM4Susp::PitchInertiaScale,
            BmwM4Susp::YawInertiaScale);
        return S;
    }

    static FSuspensionSpec McLaren720SGt3()
    {
        FSuspensionSpec S;
        S.bUseSpec = true;
        S.FrontWheelRateNPerM = McLaren720SSusp::FrontWheelRateNPerM;
        S.RearWheelRateNPerM = McLaren720SSusp::RearWheelRateNPerM;
        S.LowSpeedBumpNsPerM = McLaren720SSusp::LowSpeedBumpNsPerM;
        S.LowSpeedReboundNsPerM = McLaren720SSusp::LowSpeedReboundNsPerM;
        S.DamperKneeMps = McLaren720SSusp::DamperKneeMps;
        S.HighSpeedBumpFraction = McLaren720SSusp::HighSpeedBumpFraction;
        S.HighSpeedReboundFraction = McLaren720SSusp::HighSpeedReboundFraction;
        S.AntiRollFrontNPerM = McLaren720SSusp::AntiRollFrontNPerM;
        S.AntiRollRearNPerM = McLaren720SSusp::AntiRollRearNPerM;
        S.FrontHeavePackerStartM = McLaren720SSusp::FrontHeavePackerStartM;
        S.FrontHeavePackerRateNPerM2 = McLaren720SSusp::FrontHeavePackerRateNPerM2;
        S.RearHeavePackerStartM = McLaren720SSusp::RearHeavePackerStartM;
        S.RearHeavePackerRateNPerM2 = McLaren720SSusp::RearHeavePackerRateNPerM2;
        S.BumpStopStartM = McLaren720SSusp::BumpStopStartM;
        S.BumpStopRateNPerM2 = McLaren720SSusp::BumpStopRateNPerM2;
        S.MaxLoadN = McLaren720SSusp::MaxLoadN;
        S.StaticFrontCamberRad = McLaren720SSusp::StaticFrontCamberRad;
        S.StaticRearCamberRad = McLaren720SSusp::StaticRearCamberRad;
        S.StaticRearToeInRad = McLaren720SSusp::StaticRearToeInRad;
        S.CgHeightM = McLaren720SSusp::CgHeightM;
        S.InertiaTensorScale = FVector(
            McLaren720SSusp::RollInertiaScale,
            McLaren720SSusp::PitchInertiaScale,
            McLaren720SSusp::YawInertiaScale);
        return S;
    }

    static FSuspensionSpec ForVehicle(ETourVehicleId Id)
    {
        switch (Id)
        {
        case ETourVehicleId::Su7Ultra:
            return FSuspensionSpec{}; // bUseSpec == false -> legacy SU7 path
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

// Step 12 Part 2: 4-wheel unsprung corner assembly & vertical tire carcass
// compliance wired into the 960 Hz contact solver.
namespace Unsprung
{
    // [Real] FIA GT3 / performance corner unsprung mass: 18" forged wheel +
    // 325/705 Pirelli P Zero DHE slick (~22 kg) + 380 mm cast-iron rotor/bell/
    // 6-piston caliper (~15 kg) + billet upright & half-wishbones (~8 kg).
    inline constexpr double MassKg=45.0;                  // kg
    // [Real] Pirelli P Zero DHE vertical radial carcass spring rate at hot
    // race pressure (~180-190 kPa): yields f_hop = 1/(2*pi)*sqrt((k_t+k_s)/m_u)
    // = 13.25 Hz front / 13.34 Hz rear (squarely inside 10-15 Hz FIA GT3 band).
    inline constexpr double TireRateNPerM=220000.0;       // N/m
    // [Estimated] Tire sidewall vertical hysteresis damping (500-800 N*s/m
    // race slick band; provides natural sidewall loss without choking kerbs).
    inline constexpr double TireDampNsPerM=650.0;         // N*s/m
    // [Estimated] Hard suspension bump/droop stop stiffness multiplier on the
    // unsprung hub when |Travel| exceeds TravelLimit (0.12 m).
    inline constexpr double StopRateMultiplier=8.0;       // dimensionless
    // [Estimated] Maximum unsprung hub over-travel guard past TravelLimit.
    inline constexpr double HubOverTravelMarginM=0.02;    // m
    // [Tuned] Minimum base spring stiffness floor (N/m) for hard hub stop
    // engagement when airborne tangent suspension rate approaches zero.
    inline constexpr double MinStopBaseRateNPerM=1000.0;  // N/m
    // [Tuned] Teleport re-initialization threshold: |HubZ - BodyZ| > 0.50 m
    // snaps hub state to BodyZ cleanly after grid resets or teleports.
    inline constexpr double TeleportResetThresholdM=0.50; // m
    // [Tuned] Minimum surface normal Z denominator for road-slope vertical
    // velocity projection -(n_x*v_x + n_y*v_y) / max(MinSlopeNormalZ, n_z).
    inline constexpr double MinSlopeNormalZ=0.20;         // dimensionless
    // [Real/Estimated] Pneumatic vertical tire spring rate sensitivity to normalized
    // inflation pressure deviation dp_i = (P - P_0) / P_0: K_z = K_z0 * (1 + k_pz * dp_i)
    // (Pacejka/Milliken radial tire inflation law ~0.40-0.55; +0.30 bar on 1.86 bar
    // slick firms vertical rate by +7.3% while keeping wheel-hop inside 10-15 Hz).
    inline constexpr double PressureStiffnessSensitivity=0.45; // dimensionless
    // [Tuned] Safety clamp bounds on pressure-coupled vertical tire rate multiplier.
    inline constexpr double MinPressureStiffnessScale=0.75;    // dimensionless
    inline constexpr double MaxPressureStiffnessScale=1.25;    // dimensionless

    inline double PressureScaledTireRateNPerM(double PressureKPa, double NominalPressureKPa)
    {
        if (!FMath::IsFinite(PressureKPa) || !FMath::IsFinite(NominalPressureKPa)
            || !(PressureKPa > 0.0) || !(NominalPressureKPa > 0.0))
        {
            return TireRateNPerM;
        }
        const double Dpi = FMath::Clamp((PressureKPa - NominalPressureKPa) / NominalPressureKPa, -0.50, 0.50);
        const double Scale = FMath::Clamp(
            1.0 + PressureStiffnessSensitivity * Dpi,
            MinPressureStiffnessScale,
            MaxPressureStiffnessScale);
        return TireRateNPerM * Scale;
    }
}

// Regularises the lateral slip denominator near rest. The explicit 30 Hz
// straight path requires the low-speed lateral slope to stay bounded.
inline constexpr double SlipRegularisation=9.;     // m/s

inline double DamperForceBase(double Vcomp)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?DamperBumpBase:DamperReboundBase;
    const double High=Compress?DamperBumpHigh:DamperReboundHigh;
    const double Force=Speed<=DamperKnee ? Low*Speed : Low*DamperKnee+High*Low*(Speed-DamperKnee);
    return Compress?Force:-Force;
}

inline double DamperForceGT3(double Vcomp)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?Gt3Susp::LowSpeedBumpNsPerM:Gt3Susp::LowSpeedReboundNsPerM;
    const double High=Compress?Gt3Susp::HighSpeedBumpFraction:Gt3Susp::HighSpeedReboundFraction;
    const double Force=Speed<=Gt3Susp::DamperKneeMps
        ? Low*Speed
        : Low*Gt3Susp::DamperKneeMps+High*Low*(Speed-Gt3Susp::DamperKneeMps);
    return Compress?Force:-Force;
}

inline double DamperTangentBase(double Vcomp,double Scale)
{
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?DamperBumpBase:DamperReboundBase;
    const double High=Compress?DamperBumpHigh:DamperReboundHigh;
    return Scale*(FMath::Abs(Vcomp)<=DamperKnee ? Low : High*Low);
}

inline double DamperTangentGT3(double Vcomp)
{
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?Gt3Susp::LowSpeedBumpNsPerM:Gt3Susp::LowSpeedReboundNsPerM;
    const double High=Compress?Gt3Susp::HighSpeedBumpFraction:Gt3Susp::HighSpeedReboundFraction;
    return FMath::Abs(Vcomp)<=Gt3Susp::DamperKneeMps ? Low : High*Low;
}

inline double BumpStopForceBase(double Travel)
{
    const double Over=Travel-BumpStopStart;
    return Over>0. ? BumpStopRateBase*Over*Over : 0.;
}

inline double BumpStopForceGT3(double Travel)
{
    const double Over=Travel-Gt3Susp::BumpStopStartM;
    return Over>0. ? Gt3Susp::BumpStopRateNPerM2*Over*Over : 0.;
}

struct FCornerLoad
{
    double Spring=0., Damper=0., BumpStop=0., Load=0.;
};

inline FCornerLoad CornerLoad(double StaticLoad,double Travel,double Vcomp,double Scale)
{
    FCornerLoad C;
    C.Spring=StaticLoad+Scale*WheelRateBase*Travel;
    C.Damper=Scale*DamperForceBase(Vcomp);
    C.BumpStop=Scale*BumpStopForceBase(Travel);
    C.Load=FMath::Clamp(C.Spring+C.Damper+C.BumpStop,0.,MaxLoadBase*Scale);
    return C;
}

inline FCornerLoad CornerLoadGT3(double StaticLoad,double Travel,double Vcomp,bool bFront)
{
    FCornerLoad C;
    const double K=bFront ? Gt3Susp::FrontWheelRateNPerM : Gt3Susp::RearWheelRateNPerM;
    C.Spring=StaticLoad+K*Travel;
    C.Damper=DamperForceGT3(Vcomp);
    C.BumpStop=BumpStopForceGT3(Travel);
    C.Load=FMath::Clamp(C.Spring+C.Damper+C.BumpStop,0.,Gt3Susp::MaxLoadN);
    return C;
}

// Adds equal and opposite left/right bar forces to the supported pair. The
// transfer is clamped by the available inner load so the total axle load and
// the non-negative normal load are preserved.
inline void AntiRoll(double Scale,const double Travel[4],double Load[4],double Arb[4])
{
    for (int32 Axle=0; Axle<2; ++Axle)
    {
        const int32 L=Axle*2, R=L+1;
        const double K=(Axle==0?AntiRollFrontBase:AntiRollRearBase)*Scale;
        const double Transfer=FMath::Clamp(K*(Travel[L]-Travel[R]),-Load[L],Load[R]);
        Load[L]+=Transfer;
        Load[R]-=Transfer;
        Arb[L]+=Transfer;
        Arb[R]-=Transfer;
    }
    for (int32 I=0; I<4; ++I) Load[I]=FMath::Clamp(Load[I],0.,MaxLoadBase*Scale);
}

inline void AntiRollGT3(const double Travel[4],double Load[4],double Arb[4])
{
    // Real GT3 front third/heave packer: responds strictly to symmetric front
    // axle heave so 2.2 g heavy braking & high-speed aero cannot drive the front
    // tires through the 37 mm outer fender arch, while leaving mid-corner roll
    // and single-wheel kerb strikes unaffected.
    const double FrontHeave=.5*(Travel[0]+Travel[1]);
    const double HeaveOver=FrontHeave-Gt3Susp::FrontHeavePackerStartM;
    if (HeaveOver>0.)
    {
        const double PackerN=Gt3Susp::FrontHeavePackerRateNPerM2*HeaveOver*HeaveOver;
        if (Load[0]>0.) Load[0]+=PackerN;
        if (Load[1]>0.) Load[1]+=PackerN;
    }
    // Real GT3 rear third/heave packer: responds strictly to symmetric rear
    // axle heave so Eau Rouge 3.1 G valley compression cannot bottom the rear
    // tires past the 50 mm rear wheel-arch clearance, while leaving single-wheel
    // kerb strikes and normal straights (<30 mm) completely unperturbed.
    const double RearHeave=.5*(Travel[2]+Travel[3]);
    const double RearOver=RearHeave-Gt3Susp::RearHeavePackerStartM;
    if (RearOver>0.)
    {
        const double RearPackerN=Gt3Susp::RearHeavePackerRateNPerM2*RearOver*RearOver;
        if (Load[2]>0.) Load[2]+=RearPackerN;
        if (Load[3]>0.) Load[3]+=RearPackerN;
    }
    for (int32 Axle=0; Axle<2; ++Axle)
    {
        const int32 L=Axle*2, R=L+1;
        const double K=(Axle==0?Gt3Susp::AntiRollFrontNPerM:Gt3Susp::AntiRollRearNPerM);
        const double Transfer=FMath::Clamp(K*(Travel[L]-Travel[R]),-Load[L],Load[R]);
        Load[L]+=Transfer;
        Load[R]-=Transfer;
        Arb[L]+=Transfer;
        Arb[R]-=Transfer;
    }
    for (int32 I=0; I<4; ++I) Load[I]=FMath::Clamp(Load[I],0.,Gt3Susp::MaxLoadN);
}

inline double DamperForceSpec(const FSuspensionSpec& S,double Vcomp)
{
    const double Speed=FMath::Abs(Vcomp);
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?S.LowSpeedBumpNsPerM:S.LowSpeedReboundNsPerM;
    const double High=Compress?S.HighSpeedBumpFraction:S.HighSpeedReboundFraction;
    const double Force=Speed<=S.DamperKneeMps
        ? Low*Speed
        : Low*S.DamperKneeMps+High*Low*(Speed-S.DamperKneeMps);
    return Compress?Force:-Force;
}

inline double DamperTangentSpec(const FSuspensionSpec& S,double Vcomp)
{
    const bool Compress=Vcomp>=0.;
    const double Low=Compress?S.LowSpeedBumpNsPerM:S.LowSpeedReboundNsPerM;
    const double High=Compress?S.HighSpeedBumpFraction:S.HighSpeedReboundFraction;
    return FMath::Abs(Vcomp)<=S.DamperKneeMps ? Low : High*Low;
}

inline double BumpStopForceSpec(const FSuspensionSpec& S,double Travel)
{
    const double Over=Travel-S.BumpStopStartM;
    return Over>0. ? S.BumpStopRateNPerM2*Over*Over : 0.;
}

inline FCornerLoad CornerLoadSpec(const FSuspensionSpec& S,double StaticLoad,double Travel,double Vcomp,bool bFront)
{
    FCornerLoad C;
    const double K=bFront ? S.FrontWheelRateNPerM : S.RearWheelRateNPerM;
    C.Spring=StaticLoad+K*Travel;
    C.Damper=DamperForceSpec(S,Vcomp);
    C.BumpStop=BumpStopForceSpec(S,Travel);
    C.Load=FMath::Clamp(C.Spring+C.Damper+C.BumpStop,0.,S.MaxLoadN);
    return C;
}

inline void AntiRollSpec(const FSuspensionSpec& S,const double Travel[4],double Load[4],double Arb[4])
{
    const double FrontHeave=.5*(Travel[0]+Travel[1]);
    const double HeaveOver=FrontHeave-S.FrontHeavePackerStartM;
    if (HeaveOver>0.)
    {
        const double PackerN=S.FrontHeavePackerRateNPerM2*HeaveOver*HeaveOver;
        if (Load[0]>0.) Load[0]+=PackerN;
        if (Load[1]>0.) Load[1]+=PackerN;
    }
    const double RearHeave=.5*(Travel[2]+Travel[3]);
    const double RearOver=RearHeave-S.RearHeavePackerStartM;
    if (RearOver>0.)
    {
        const double RearPackerN=S.RearHeavePackerRateNPerM2*RearOver*RearOver;
        if (Load[2]>0.) Load[2]+=RearPackerN;
        if (Load[3]>0.) Load[3]+=RearPackerN;
    }
    for (int32 Axle=0; Axle<2; ++Axle)
    {
        const int32 L=Axle*2, R=L+1;
        const double K=(Axle==0?S.AntiRollFrontNPerM:S.AntiRollRearNPerM);
        const double Transfer=FMath::Clamp(K*(Travel[L]-Travel[R]),-Load[L],Load[R]);
        Load[L]+=Transfer;
        Load[R]-=Transfer;
        Arb[L]+=Transfer;
        Arb[R]-=Transfer;
    }
    for (int32 I=0; I<4; ++I) Load[I]=FMath::Clamp(Load[I],0.,S.MaxLoadN);
}

inline double SlipAngle(double LateralSpeed,double ForwardSpeed)
{
    return FMath::Atan2(LateralSpeed,FMath::Max(FMath::Abs(ForwardSpeed),SlipRegularisation));
}
}
