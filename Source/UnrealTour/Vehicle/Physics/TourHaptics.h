#pragma once
#include "CoreMinimal.h"
#include "TourCollisionModel.h"

// Step 11B-1: Pure deterministic gamepad haptics synthesizer (SI units, zero
// UObject/world dependencies). Maps 960 Hz / 60 Hz vehicle telemetry into
// UE's four FForceFeedbackValues channels in [0, 1]:
//   - LeftLarge / RightLarge : heavy low-frequency chassis/kerb/TC/floor/hit layer
//   - LeftSmall / RightSmall : light high-frequency tire-slip/ABS/aero layer
namespace TourHaptics
{
    // Named SI tuning & physical parameters with explicit provenance:
    // [Real] = published hardware/track measurement, [Estimated] = engineering
    // range, [Tuned] = tactile gamepad motor shaping threshold.
    namespace Defaults
    {
        // Master gain safety ceiling.
        inline constexpr double MaxMasterGain = 1.5;              // [Tuned] dimensionless, upper gain clamp (0..150%)
        inline constexpr double MinActiveGain = 1e-4;             // [Tuned] dimensionless, silence floor below 0.01%

        // Left/Right Heavy Motor — Kerb Impact & Step Rumble (16-28 Hz).
        inline constexpr double KerbHeightOnsetM = 0.008;         // [Tuned] m, footprint relief onset (Silverstone kerbs 25-50 mm)
        inline constexpr double KerbHeightFullM = 0.045;          // [Tuned] m, footprint relief full-scale saturation
        inline constexpr double KerbForceOnsetN = 300.0;          // [Tuned] N, Ledger.Kerb.Z vertical force onset
        inline constexpr double KerbForceFullN = 3500.0;          // [Tuned] N, Ledger.Kerb.Z vertical force saturation
        inline constexpr double KerbSpeedOnsetMps = 4.0;          // [Tuned] m/s (14.4 km/h), speed gate onset for kerb excitation
        inline constexpr double KerbSpeedFullMps = 18.0;          // [Tuned] m/s (64.8 km/h), speed gate full weight
        inline constexpr double KerbBlockPitchM = 0.60;           // [Real] m, Silverstone FIA painted kerb block spacing
        inline constexpr double KerbCarrierMinHz = 16.0;          // [Tuned] Hz, lower kerb carrier frequency clamp (16-28 Hz band)
        inline constexpr double KerbCarrierMaxHz = 28.0;          // [Tuned] Hz, upper kerb carrier frequency clamp (16-28 Hz band)
        inline constexpr double KerbCarrierBase = 0.78;           // [Tuned] dimensionless, carrier DC floor for continuous kerb weight
        inline constexpr double KerbCarrierMod = 0.22;            // [Tuned] dimensionless, carrier rhythmic modulation depth
        inline constexpr double KerbForceWeight = 0.70;           // [Tuned] dimensionless, Ledger.Kerb.Z contribution vs footprint relief
        inline constexpr double KerbReliefGain = 0.85;            // [Tuned] dimensionless, relief-to-heavy-motor mapping scale
        inline constexpr double KerbLoadRateWeight = 0.35;        // [Tuned] dimensionless, vertical load-rate spike overlay weight
        inline constexpr double LoadRateOnsetNPerS = 105000.0;    // [Tuned] N/s, vertical wheel load-rate impulse onset (above smooth Class A 2-DOF carcass micro-ripple, below step/kerb impacts)
        inline constexpr double LoadRateFullNPerS = 180000.0;     // [Tuned] N/s, vertical wheel load-rate impulse full scale
        inline constexpr double KerbMaxAmp = 0.85;                // [Tuned] dimensionless, reserves 15% headroom for barrier hits

        // Left/Right Heavy Motor — TC / Rear Wheelspin Rumble (18 Hz).
        inline constexpr double TcCutOnset = 0.02;                // [Tuned] dimensionless, AssistDriveCut onset
        inline constexpr double TcCutFull = 0.45;                 // [Tuned] dimensionless, AssistDriveCut full scale
        inline constexpr double SpinSlipOnset = 0.12;             // [Tuned] dimensionless, rear wheelspin slip ratio onset
        inline constexpr double SpinSlipFull = 0.38;              // [Tuned] dimensionless, rear wheelspin slip ratio saturation
        inline constexpr double TcMinSpeedMps = 2.0;              // [Tuned] m/s (7.2 km/h), standstill gate for TC/spin rumble
        inline constexpr double TcRumbleHz = 18.0;                // [Tuned] Hz, TC / rear wheelspin rhythmic carrier
        inline constexpr double TcCarrierBase = 0.65;             // [Tuned] dimensionless, TC carrier DC floor
        inline constexpr double TcCarrierMod = 0.35;              // [Tuned] dimensionless, TC carrier AC modulation depth
        inline constexpr double TcMaxAmp = 0.45;                  // [Tuned] dimensionless, symmetric heavy-motor TC cap

        // Left/Right Heavy Motor — Standstill-Aware Burnout Rumble (18-26 Hz, RFC Item 198 Sec. 4.2).
        inline constexpr double BurnoutMinEffSpeedMps = 1.5;      // [Tuned] m/s, effective spin speed gate enabling standstill burnout rumble
        inline constexpr double BurnoutCarrierMinHz = 18.0;       // [Tuned] Hz, lower burnout heavy-motor carrier frequency
        inline constexpr double BurnoutCarrierMaxHz = 26.0;       // [Tuned] Hz, upper burnout heavy-motor carrier frequency at redline spin
        inline constexpr double BurnoutOmegaFullRadS = 75.0;      // [Real/Tuned] rad/s, wheel angular speed reaching BurnoutCarrierMaxHz
        inline constexpr double BurnoutCarrierBase = 0.72;        // [Tuned] dimensionless, burnout carrier DC floor
        inline constexpr double BurnoutCarrierMod = 0.28;         // [Tuned] dimensionless, burnout carrier AC modulation depth
        inline constexpr double BurnoutMaxAmp = 0.55;             // [Tuned] dimensionless, heavy-motor burnout rumble cap (preserves kerb/hit headroom)
        inline constexpr double BurnoutSameSideWeight = 0.65;     // [Tuned] dimensionless, same-side driven wheel weight (RL->LL, RR->RL)
        inline constexpr double BurnoutCrossSideWeight = 0.35;    // [Tuned] dimensionless, opposite-side burnout cross-bleed weight
        inline constexpr double BurnoutFrontAwdWeight = 0.50;     // [Tuned] dimensionless, front-wheel contribution scale on AWD EV burnouts

        // Left/Right Heavy Motor — Asymmetric Rear-Oversteer Drift Rumble (22 Hz, RFC Item 198 Sec. 4.2).
        inline constexpr double RearDriftCarrierHz = 22.0;        // [Tuned] Hz, rear-oversteer lateral slide texture frequency
        inline constexpr double RearDriftCarrierBase = 0.80;      // [Tuned] dimensionless, rear drift carrier DC floor
        inline constexpr double RearDriftCarrierMod = 0.20;       // [Tuned] dimensionless, rear drift carrier AC modulation depth
        inline constexpr double RearDriftMaxAmp = 0.42;           // [Tuned] dimensionless, heavy-motor rear drift rumble cap
        inline constexpr double RearDriftSameSideWeight = 0.70;   // [Tuned] dimensionless, load-weighted same-side rear drift share (RL->LL, RR->RL)
        inline constexpr double RearDriftCrossSideWeight = 0.30;  // [Tuned] dimensionless, opposite-side rear drift cross-bleed share

        // Left/Right Motors — Per-Side ABS-Off Lockup Vibration & Heavy Shudder (RFC Item 198 Sec. 4.2).
        inline constexpr double LockupSameSideWeight = 0.85;      // [Tuned] dimensionless, per-side lockup light-motor share (FL/RL->LS, FR/RR->RS)
        inline constexpr double LockupCrossSideWeight = 0.15;     // [Tuned] dimensionless, opposite-side lockup light-motor cross-bleed
        inline constexpr double LockupHeavyShudderAmp = 0.22;     // [Tuned] dimensionless, heavy-motor flat-spot shudder floor during ABS-off lockup
        inline constexpr double LockupHeavySameSideWeight = 0.70; // [Tuned] dimensionless, per-side heavy lockup shudder share
        inline constexpr double LockupHeavyCrossSideWeight = 0.30;// [Tuned] dimensionless, opposite-side heavy lockup shudder cross-bleed

        // Left/Right Heavy Motor — Floor Bottoming & Barrier Impacts.
        inline constexpr double FloorOnsetN = 500.0;              // [Tuned] N, Ledger.Floor.Z chassis bottoming onset
        inline constexpr double FloorFullN = 12000.0;             // [Tuned] N, Ledger.Floor.Z chassis bottoming saturation
        inline constexpr double FloorMaxAmp = 0.75;               // [Tuned] dimensionless, bottoming heavy-motor cap
        inline constexpr double HitDeltaVOnsetMps = 1.5;          // [Tuned] m/s (5.4 km/h), barrier collision DeltaV onset
        inline constexpr double HitDeltaVFullMps = 14.0;          // [Tuned] m/s (50.4 km/h), barrier collision DeltaV saturation
        inline constexpr double HitDecayTauS = 0.14;              // [Tuned] s, exponential barrier impact decay time constant
        inline constexpr double HeavyKerbTcOverlapMix = 0.20;     // [Tuned] dimensionless, additive reinforcement on simultaneous kerb+TC

        // Left/Right Light Motor — Front Tire Slip Saturation Warning (0.78..1.50).
        inline constexpr double DefaultPeakSlipAngleRad = 0.125;  // [Real] rad (7.16 deg), Pirelli P Zero DHE GT3 front slick peak
        inline constexpr double MinPeakSlipAngleRad = 0.05;       // [Tuned] rad, safe denominator guard on PeakSlipAngleRad
        inline constexpr double SlipOnsetRatio = 0.78;            // [Tuned] dimensionless, |alpha|/PeakSlip onset (approaching limit)
        inline constexpr double SlipPeakRatio = 1.00;             // [Tuned] dimensionless, peak lateral grip ratio
        inline constexpr double SlipScrubRatio = 1.50;            // [Tuned] dimensionless, past-peak understeer scrub saturation
        inline constexpr double SlipPeakAmp = 0.32;               // [Tuned] dimensionless, light-motor warning level at u = 1.00
        inline constexpr double SlipScrubAmp = 0.72;              // [Tuned] dimensionless, light-motor scrub level at u = 1.50
        inline constexpr double SlipScrubModHz = 28.0;            // [Tuned] Hz, past-peak understeer scrub texture frequency
        inline constexpr double SlipScrubCarrierBase = 0.85;      // [Tuned] dimensionless, scrub texture DC floor (keeps monotonic rise)
        inline constexpr double SlipScrubCarrierMod = 0.15;       // [Tuned] dimensionless, scrub texture AC modulation depth
        inline constexpr double SlipSameSideWeight = 0.75;        // [Tuned] dimensionless, FL->LeftSmall / FR->RightSmall primary weight
        inline constexpr double SlipCrossSideWeight = 0.25;       // [Tuned] dimensionless, opposite front wheel cross-bleed weight
        inline constexpr double SlipSpeedOnsetMps = 5.0;          // [Tuned] m/s (18 km/h), speed gate onset for front tire slip cue
        inline constexpr double SlipSpeedFullMps = 15.0;          // [Tuned] m/s (54 km/h), speed gate full weight
        inline constexpr double SlipLoadOnsetN = 400.0;           // [Tuned] N, front tire normal load gate onset
        inline constexpr double SlipLoadFullN = 1800.0;           // [Tuned] N, front tire normal load gate full weight

        // Left/Right Light Motor — Bosch M5 ABS Valve Pulse (8-16 Hz) & Lockup Scrub.
        inline constexpr double AbsBaseHz = 8.0;                  // [Real] Hz, Bosch M5 GT3 motorsport ABS base solenoid frequency
        inline constexpr double AbsSpanHz = 8.0;                  // [Real] Hz, frequency span up to 16 Hz at full duty
        inline constexpr double AbsDutyMin = 0.15;                // [Tuned] dimensionless, minimum duty clamp for pulse cadence
        inline constexpr double AbsAmpBase = 0.28;                // [Tuned] dimensionless, minimum ABS pulse amplitude when active
        inline constexpr double AbsAmpDutyScale = 0.42;           // [Tuned] dimensionless, ABS duty-to-amplitude slope
        inline constexpr double AbsWaveBase = 0.55;               // [Tuned] dimensionless, soft-square solenoid pulse DC bias
        inline constexpr double AbsWaveMod = 0.45;                // [Tuned] dimensionless, soft-square solenoid pulse AC swing
        inline constexpr double AbsSoftSquareGain = 2.5;          // [Tuned] dimensionless, tanh waveshaper steepness for crisp pulse
        inline constexpr double AbsDumpBoost = 0.18;              // [Tuned] dimensionless, transient boost on ValveState==2 (Dump) or cycle edge
        inline constexpr double AbsMaxAmp = 0.85;                 // [Tuned] dimensionless, light-motor ABS cap
        inline constexpr double AbsMinSpeedOnsetMps = 0.5;        // [Real] m/s, low-speed ABS/lockup standstill mute onset
        inline constexpr double AbsMinSpeedFullMps = 2.0;         // [Real] m/s (7.2 km/h), Bosch M5 minimum active speed
        inline constexpr double LockScrubAmp = 0.55;              // [Tuned] dimensionless, ABS-off front wheel lockup buzz
        inline constexpr double RearLockScrubScale = 0.50;        // [Tuned] dimensionless, relative light-motor scale for rear-only lockup

        // Left/Right Light Motor — High-Speed Aero Micro-Buzz (>40 m/s).
        inline constexpr double AeroBuzzStartMps = 40.0;          // [Tuned] m/s (144 km/h), high-speed aero micro-texture onset
        inline constexpr double AeroBuzzSpanMps = 40.0;           // [Tuned] m/s, full aero buzz span (144 -> 288 km/h)
        inline constexpr double AeroBuzzMaxAmp = 0.07;            // [Tuned] dimensionless, subtle floor that never masks ABS/slip

        // Option B: FIA Pea-Gravel Trap & Grass Verge Surface Rumble (L/R spatially split).
        inline constexpr double GravelSpeedOnsetMps = 2.0;        // [Tuned] m/s (7.2 km/h), low-speed gravel rumble onset
        inline constexpr double GravelSpeedFullMps = 22.0;        // [Tuned] m/s (79.2 km/h), full gravel rumble amplitude speed
        inline constexpr double GravelHeavyFreqHz = 21.0;         // [Real/Estimated] Hz, deep raked gravel bed churning carrier (Left/RightLarge)
        inline constexpr double GravelHeavyBase = 0.72;           // [Tuned] dimensionless, heavy gravel DC floor
        inline constexpr double GravelHeavyMod = 0.28;            // [Tuned] dimensionless, heavy gravel rhythmic modulation depth
        inline constexpr double GravelHeavyMaxAmp = 0.62;         // [Tuned] dimensionless, heavy gravel rumble cap (reserves headroom for barrier hits)
        inline constexpr double GravelLightFreqHz = 37.0;         // [Real/Estimated] Hz, loose stone pebble chatter carrier (Left/RightSmall)
        inline constexpr double GravelLightBase = 0.65;           // [Tuned] dimensionless, light gravel DC floor
        inline constexpr double GravelLightMod = 0.35;            // [Tuned] dimensionless, light gravel modulation depth
        inline constexpr double GravelLightMaxAmp = 0.48;         // [Tuned] dimensionless, light gravel stone chatter cap
        inline constexpr double GrassHeavyMaxAmp = 0.22;          // [Tuned] dimensionless, subtle grass verge low-freq texture
        inline constexpr double GrassLightMaxAmp = 0.14;          // [Tuned] dimensionless, subtle grass verge high-freq texture

        // Asymmetric Envelope Shaping.
        inline constexpr double AttackTauS = 0.015;               // [Tuned] s (15 ms), fast attack for crisp kerb & ABS edges
        inline constexpr double ReleaseTauS = 0.065;              // [Tuned] s (65 ms), smooth release to prevent 60 Hz motor stutter

        // Wave 2A: Directional L/R Two-Stage Impact Thud & Continuous Surface Scrape (FTourCollisionEvent).
        inline constexpr double CollisionSidePrimaryShare = 0.75;       // [Tuned] dimensionless, 75% hit-side motor bias
        inline constexpr double CollisionSideOppositeShare = 0.25;      // [Tuned] dimensionless, 25% opposite-side cross-bleed
        inline constexpr double CollisionCenterDeadbandYM = 0.12;       // [Tuned] m, +/-12 cm centerline band -> symmetric 50%/50%
        inline constexpr double CollisionFullSideYM = 0.35;             // [Tuned] m, lateral offset reaching full 75%/25% L/R bias
        inline constexpr double CollisionOnsetVnMps = 0.45;             // [Tuned] m/s, normal impact speed onset floor (Wave 2A RFC)
        inline constexpr double CollisionFullVnMps = 14.0;              // [Tuned] m/s, full-scale impact saturation speed
        inline constexpr double CollisionMinOnsetAmp = 0.08;            // [Tuned] dimensionless, tactile onset floor at 0.45 m/s
        inline constexpr double CollisionSpeedExponent = 0.55;          // [Tuned] dimensionless, concave psychophysical impact curve
        inline constexpr double ReferenceVehicleMassKg = 1300.0;        // [Real] kg, FIA GT3 BoP reference chassis mass (Huracan/992)
        inline constexpr double MinVehicleMassWeight = 0.85;            // [Tuned] dimensionless, lower vehicle mass weight clamp
        inline constexpr double MaxVehicleMassWeight = 1.35;            // [Tuned] dimensionless, upper vehicle mass weight clamp (SU7 2435 kg)
        inline constexpr double CollisionPunchMassScaleBlend = 0.25;    // [Tuned] dimensionless, initial punch boost from vehicle mass
        inline constexpr double CollisionTailTauMassScaleBlend = 0.50;  // [Tuned] dimensionless, longer chassis ring-down for heavier cars
        inline constexpr double CollisionPunchTauS = 0.080;             // [Tuned] s (80 ms), Stage 1 sharp initial heavy motor punch decay
        inline constexpr double CollisionTailTauS = 0.240;              // [Tuned] s (240 ms), Stage 2 short chassis settle decay tail (at 1300 kg)
        inline constexpr double CollisionPunchMixShare = 0.65;          // [Tuned] dimensionless, Stage 1 punch blend weight
        inline constexpr double CollisionTailMixShare = 0.35;           // [Tuned] dimensionless, Stage 2 chassis settle blend weight
        inline constexpr double CollisionEnvCutoff = 1e-4;              // [Tuned] dimensionless, exact-zero denormal cutoff
        inline constexpr double CollisionScrapeOnsetVtMps = 1.0;        // [Tuned] m/s, continuous scrape tangential onset (matches Wave 2C Audio)
        inline constexpr double CollisionScrapeFullVtMps = 25.0;        // [Tuned] m/s (90 km/h), full-scale tangential scrape saturation
        inline constexpr double CollisionScrapeMinOnsetAmp = 0.12;      // [Tuned] dimensionless, scrape onset floor at 1.0 m/s
        inline constexpr double CollisionScrapeSpeedExponent = 0.65;    // [Tuned] dimensionless, concave tangential slide speed ramp
        inline constexpr double CollisionScrapeAttackTauS = 0.025;      // [Tuned] s (25 ms), smooth scrape onset attack
        inline constexpr double CollisionScrapeDecayTauS = 0.090;       // [Tuned] s (90 ms), clean exponential decay to 0 when contact ends
        inline constexpr double CollisionScrapeCarrierBase = 0.78;      // [Tuned] dimensionless, continuous scrape DC floor
        inline constexpr double CollisionScrapeCarrierMod = 0.22;       // [Tuned] dimensionless, continuous scrape rhythmic AC texture
        // Per-material continuous scrape gains & carrier frequencies (Concrete / Armco / Tyre / CarChassis).
        inline constexpr double ScrapeConcreteHeavyMaxAmp = 0.58;       // [Tuned] dimensionless, coarse brushed concrete heavy grind (mu=0.42)
        inline constexpr double ScrapeConcreteLightMaxAmp = 0.62;       // [Tuned] dimensionless, concrete high-freq grit rasp
        inline constexpr double ScrapeConcreteFreqHz = 26.0;            // [Tuned] Hz, gritty concrete contact chatter carrier
        inline constexpr double ScrapeArmcoHeavyMaxAmp = 0.48;          // [Tuned] dimensionless, corrugated steel Armco heavy rumble (mu=0.24)
        inline constexpr double ScrapeArmcoLightMaxAmp = 0.50;          // [Tuned] dimensionless, Armco metallic rib buzz
        inline constexpr double ScrapeArmcoFreqHz = 32.0;               // [Tuned] Hz, corrugated steel guardrail rib cadence
        inline constexpr double ScrapeCarChassisHeavyMaxAmp = 0.36;     // [Tuned] dimensionless, painted carbon/metal door rub heavy layer (mu=0.18)
        inline constexpr double ScrapeCarChassisLightMaxAmp = 0.42;     // [Tuned] dimensionless, bodywork panel-on-panel rub light layer
        inline constexpr double ScrapeCarChassisFreqHz = 22.0;          // [Tuned] Hz, carbon/composite bodywork rub texture
        inline constexpr double ScrapeTyreHeavyMaxAmp = 0.52;           // [Tuned] dimensionless, FIA rubber tyre barrier heavy drag (mu=0.72)
        inline constexpr double ScrapeTyreLightMaxAmp = 0.18;           // [Tuned] dimensionless, muffled rubber high-freq rasp
        inline constexpr double ScrapeTyreFreqHz = 14.0;                // [Tuned] Hz, low-frequency rubber belt drag carrier

        // Physics 1.5 Direction 1: Standing-water puddle impulse, hydroplane floating attenuation,
        // lockup flatspot 1x wheel-rotation thump, and unsprung modal micro-roughness texture.
        inline constexpr double PuddleDepthOnsetMm = 1.0;               // [Tuned] mm, standing puddle onset for water-drag rumble
        inline constexpr double PuddleDepthFullMm = 5.0;                // [Tuned] mm, deep puddle full-scale saturation
        inline constexpr double PuddleSpeedOnsetMps = 8.0;              // [Tuned] m/s (28.8 km/h), puddle rumble speed onset
        inline constexpr double PuddleSpeedFullMps = 45.0;              // [Tuned] m/s (162 km/h), puddle rumble full amplitude speed
        inline constexpr double PuddleHeavyMaxAmp = 0.52;               // [Tuned] dimensionless, bounded heavy-motor water-drag impulse
        inline constexpr double PuddleLightMaxAmp = 0.24;               // [Tuned] dimensionless, light-motor spray chatter cap
        inline constexpr double PuddleCarrierHz = 24.0;                 // [Tuned] Hz, puddle displacement surge carrier
        inline constexpr double PuddleCarrierBase = 0.78;               // [Tuned] dimensionless, puddle carrier DC floor
        inline constexpr double PuddleCarrierMod = 0.22;                // [Tuned] dimensionless, puddle carrier AC modulation depth
        inline constexpr double HydroFloatOnset = 0.25;                 // [Real/Tuned] dimensionless, HydroplaneFactor onset attenuating front slip cue
        inline constexpr double HydroFloatFull = 0.90;                  // [Real/Tuned] dimensionless, full hydroplane floating attenuation
        inline constexpr double HydroFloatMinSlipScale = 0.15;          // [Real/Tuned] dimensionless, viscous water-shear floor at full float
        inline constexpr double FlatspotOnset = 0.05;                   // [Real/Tuned] dimensionless, matches 960 Hz flatspot threshold
        inline constexpr double FlatspotSpeedOnsetMps = 4.0;            // [Tuned] m/s (14.4 km/h), flatspot pulse speed onset
        inline constexpr double FlatspotSpeedFullMps = 35.0;            // [Tuned] m/s (126 km/h), flatspot pulse full amplitude speed
        inline constexpr double FlatspotLoadOnsetN = 500.0;             // [Tuned] N, flatspot contact load gate onset
        inline constexpr double FlatspotLoadFullN = 3500.0;             // [Tuned] N, flatspot contact load gate full weight
        inline constexpr double FlatspotHeavyMaxAmp = 0.42;             // [Tuned] dimensionless, heavy-motor 1x flatspot thump cap
        inline constexpr double FlatspotLightMaxAmp = 0.30;             // [Tuned] dimensionless, light-motor 1x flatspot vibration cap
        inline constexpr double FlatspotSameSideWeight = 0.80;          // [Tuned] dimensionless, same-side flatspot spatial weight
        inline constexpr double FlatspotCrossSideWeight = 0.20;         // [Tuned] dimensionless, opposite-side flatspot cross-bleed weight
        inline constexpr double FlatspotRearScale = 0.60;               // [Tuned] dimensionless, rear flatspot weight relative to front
        inline constexpr double FlatspotPulseBase = 0.25;               // [Tuned] dimensionless, minimum continuous flatspot rumble floor
        inline constexpr double FlatspotPulseMod = 0.75;                // [Tuned] dimensionless, 1x wheel-rotation thump peak swing
        inline constexpr double FlatspotFallbackRadiusM = 0.34;         // [Real] m, GT3 fallback rolling radius when WheelOmegaRad is unset
        inline constexpr double ModalRmsOnset = 0.04;                   // [Tuned] dimensionless, sub-threshold road-hop silence floor
        inline constexpr double ModalRearScale = 0.65;                  // [Tuned] dimensionless, rear modal RMS weight relative to front
        inline constexpr double ModalHeavyMaxAmp = 0.28;                // [Tuned] dimensionless, heavy-motor unsprung wheel-hop cap
        inline constexpr double ModalLightMaxAmp = 0.22;                // [Tuned] dimensionless, light-motor micro-roughness texture cap
    }

    struct FHapticsConfig
    {
        bool bEnabled = true;
        double MasterGain = 1.0;                                          // dimensionless [0, 1.5]
        // Heavy motor (low-freq): kerbs, TC/spin, bottoming, barrier hits.
        double KerbHeightOnsetM = Defaults::KerbHeightOnsetM;             // m
        double KerbHeightFullM = Defaults::KerbHeightFullM;               // m
        double KerbForceOnsetN = Defaults::KerbForceOnsetN;               // N
        double KerbForceFullN = Defaults::KerbForceFullN;                 // N
        double KerbSpeedOnsetMps = Defaults::KerbSpeedOnsetMps;           // m/s
        double KerbSpeedFullMps = Defaults::KerbSpeedFullMps;             // m/s
        double KerbBlockPitchM = Defaults::KerbBlockPitchM;               // m
        double KerbCarrierMinHz = Defaults::KerbCarrierMinHz;             // Hz
        double KerbCarrierMaxHz = Defaults::KerbCarrierMaxHz;             // Hz
        double LoadRateOnsetNPerS = Defaults::LoadRateOnsetNPerS;         // N/s
        double LoadRateFullNPerS = Defaults::LoadRateFullNPerS;           // N/s
        double KerbMaxAmp = Defaults::KerbMaxAmp;                         // dimensionless
        double TcCutOnset = Defaults::TcCutOnset;                         // dimensionless
        double TcCutFull = Defaults::TcCutFull;                           // dimensionless
        double SpinSlipOnset = Defaults::SpinSlipOnset;                   // dimensionless
        double SpinSlipFull = Defaults::SpinSlipFull;                     // dimensionless
        double TcRumbleHz = Defaults::TcRumbleHz;                         // Hz
        double TcMaxAmp = Defaults::TcMaxAmp;                             // dimensionless
        double FloorOnsetN = Defaults::FloorOnsetN;                       // N
        double FloorFullN = Defaults::FloorFullN;                         // N
        double FloorMaxAmp = Defaults::FloorMaxAmp;                       // dimensionless
        double HitDeltaVOnsetMps = Defaults::HitDeltaVOnsetMps;           // m/s
        double HitDeltaVFullMps = Defaults::HitDeltaVFullMps;             // m/s
        double HitDecayTauS = Defaults::HitDecayTauS;                     // s
        // Light motor (high-freq): front slip saturation, ABS pulse, aero buzz.
        double SlipOnsetRatio = Defaults::SlipOnsetRatio;                 // |alpha| / PeakSlipAngleRad
        double SlipPeakRatio = Defaults::SlipPeakRatio;                   // dimensionless
        double SlipScrubRatio = Defaults::SlipScrubRatio;                 // dimensionless
        double SlipPeakAmp = Defaults::SlipPeakAmp;                       // dimensionless
        double SlipScrubAmp = Defaults::SlipScrubAmp;                     // dimensionless
        double SlipScrubModHz = Defaults::SlipScrubModHz;                 // Hz
        double SlipSpeedOnsetMps = Defaults::SlipSpeedOnsetMps;           // m/s
        double SlipSpeedFullMps = Defaults::SlipSpeedFullMps;             // m/s
        double SlipLoadOnsetN = Defaults::SlipLoadOnsetN;                 // N
        double SlipLoadFullN = Defaults::SlipLoadFullN;                   // N
        double AbsBaseHz = Defaults::AbsBaseHz;                           // Hz
        double AbsSpanHz = Defaults::AbsSpanHz;                           // Hz
        double AbsDumpBoost = Defaults::AbsDumpBoost;                     // dimensionless
        double AbsMaxAmp = Defaults::AbsMaxAmp;                           // dimensionless
        double LockScrubAmp = Defaults::LockScrubAmp;                     // dimensionless
        double AeroBuzzStartMps = Defaults::AeroBuzzStartMps;             // m/s
        double AeroBuzzSpanMps = Defaults::AeroBuzzSpanMps;               // m/s
        double AeroBuzzMaxAmp = Defaults::AeroBuzzMaxAmp;                 // dimensionless
        // Gravel & grass surface rumble.
        double GravelSpeedOnsetMps = Defaults::GravelSpeedOnsetMps;       // m/s
        double GravelSpeedFullMps = Defaults::GravelSpeedFullMps;         // m/s
        double GravelHeavyFreqHz = Defaults::GravelHeavyFreqHz;           // Hz
        double GravelHeavyMaxAmp = Defaults::GravelHeavyMaxAmp;           // dimensionless
        double GravelLightFreqHz = Defaults::GravelLightFreqHz;           // Hz
        double GravelLightMaxAmp = Defaults::GravelLightMaxAmp;           // dimensionless
        double GrassHeavyMaxAmp = Defaults::GrassHeavyMaxAmp;             // dimensionless
        double GrassLightMaxAmp = Defaults::GrassLightMaxAmp;             // dimensionless
        // Envelope shaping.
        double AttackTauS = Defaults::AttackTauS;                         // s
        double ReleaseTauS = Defaults::ReleaseTauS;                       // s
        // Wave 2A: directional two-stage collision thud & continuous surface scrape.
        double CollisionOnsetVnMps = Defaults::CollisionOnsetVnMps;             // m/s
        double CollisionFullVnMps = Defaults::CollisionFullVnMps;               // m/s
        double CollisionPunchTauS = Defaults::CollisionPunchTauS;               // s
        double CollisionTailTauS = Defaults::CollisionTailTauS;                 // s
        double CollisionScrapeOnsetVtMps = Defaults::CollisionScrapeOnsetVtMps; // m/s
        double CollisionScrapeFullVtMps = Defaults::CollisionScrapeFullVtMps;   // m/s
        double CollisionScrapeAttackTauS = Defaults::CollisionScrapeAttackTauS; // s
        double CollisionScrapeDecayTauS = Defaults::CollisionScrapeDecayTauS;   // s
    };

    struct FHapticsInput
    {
        double SpeedMps = 0.0;
        int32 Contacts = 4;
        double PeakSlipAngleRad = Defaults::DefaultPeakSlipAngleRad;      // rad
        double WheelLoadN[4] = {};                                        // FL=0, FR=1, RL=2, RR=3
        double WheelSlipAngleRad[4] = {};
        double WheelSlipMeasured[4] = {};
        double WheelHeightRangeM[4] = {};                                 // FContactPatchInfo::HeightRangeM
        double WheelKerbFraction[4] = {};                                 // FContactPatchInfo::KerbFraction
        double WheelAbsDuty[4] = {};                                      // FWheel::BrakeAbsDuty
        int32 WheelAbsCycles[4] = {};                                     // FWheel::BrakeAbsCycles
        int32 WheelAbsValveState[4] = {};                                 // 0=Apply, 1=Hold, 2=Dump
        bool bWheelLocked[4] = {};
        double KerbVerticalForceN = 0.0;                                  // Ledger.Kerb.Z
        double FloorVerticalForceN = 0.0;                                 // Ledger.Floor.Z
        double AssistDriveCut = 0.0;                                      // Powertrain.AssistDriveCut
        bool bAbsActive = false;
        bool bTcActive = false;
        double ImpactDeltaVMps = 0.0;                                     // one-shot collision DeltaV
        bool bSuppressOutput = false;                                     // headless / menu / paused / AI / unfocused
        double WheelGravelFraction[4] = {};                               // FContactPatchInfo::GravelFraction (0..1)
        double WheelGrassFraction[4] = {};                                // FContactPatchInfo::GrassFraction (0..1)
        // Unified Tire Slip Wave 1A per-wheel telemetry (from ATourDriver::WheelSlipState[4]).
        double WheelBurnout[4] = {};                                      // [0..1] BurnoutIntensity
        double WheelDrift[4] = {};                                        // [0..1] DriftIntensity
        double WheelLockup[4] = {};                                       // [0..1] LockupIntensity
        double WheelGravelDust[4] = {};                                   // [0..1] GravelDustIntensity
        double WheelVSlipLonMps[4] = {};                                  // m/s, signed VSlipLonMps
        double WheelOmegaRad[4] = {};                                     // rad/s, physical WheelOmegaRad
        // Wave 2A: authoritative Physics-Thread collision telemetry & vehicle mass for directional thud + scrape.
        FTourCollisionEvent CollisionEvent;                               // read-only PT->GT collision snapshot
        double VehicleMassKg = Defaults::ReferenceVehicleMassKg;          // kg, vehicle chassis mass for thud tail weight
        // Physics 1.5 Direction 1: trailing default-zero per-wheel wet puddle, hydroplaning,
        // lockup flatspot, and unsprung modal RMS telemetry (preserves 0-change legacy callers).
        double WheelWaterDepthMm[4] = {};                                 // mm, standing water film depth (FL, FR, RL, RR)
        double WheelHydroplane[4] = {};                                   // [0..1], NASA TN D-2056 hydroplaning factor
        double WheelFlatspot[4] = {};                                     // [0..1], lockup flatspot severity
        double WheelModalRms[4] = {};                                     // [0..1], unsprung wheel-hop modal RMS intensity
    };

    struct FHapticsOutput
    {
        float LeftLarge = 0.f;
        float LeftSmall = 0.f;
        float RightLarge = 0.f;
        float RightSmall = 0.f;

        bool IsZero(float Eps = 1e-4f) const
        {
            return LeftLarge <= Eps && LeftSmall <= Eps && RightLarge <= Eps && RightSmall <= Eps;
        }
    };

    struct FHapticsState
    {
        double ClockS = 0.0;
        double KerbPhaseRad = 0.0;
        double AbsPhaseRad = 0.0;
        double GravelHeavyPhaseRad = 0.0;
        double GravelLightPhaseRad = 0.0;
        double BurnoutPhaseRad = 0.0;
        double PrevLoadN[4] = {};
        int32 PrevAbsCycles[4] = {};
        double HitEnvelope = 0.0;
        // Wave 2A: directional L/R two-stage collision thud & continuous scrape envelopes (0=Left, 1=Right).
        double CollisionPunchEnv[2] = {};
        double CollisionTailEnv[2] = {};
        double CollisionTailTauS = Defaults::CollisionTailTauS;
        double ScrapeHeavyEnv[2] = {};
        double ScrapeLightEnv[2] = {};
        double ScrapePhaseRad = 0.0;
        double ScrapeCarrierHz = Defaults::ScrapeArmcoFreqHz;
        // Physics 1.5 Direction 1: puddle & per-wheel 1x flatspot oscillator phases.
        double PuddlePhaseRad = 0.0;
        double FlatspotPhaseRad[4] = {};
        double SmoothLL = 0.0, SmoothLS = 0.0, SmoothRL = 0.0, SmoothRS = 0.0;
        bool bInitialized = false;

        void Reset() { *this = FHapticsState{}; }
    };

    // Computes peak-normalized directional L/R weights from chassis-local impact Y (m; Y < 0 left, Y > 0 right):
    //   - Left hit  (Y <= -0.35 m): OutLeft = 1.000, OutRight = 0.333 -> exact 75% / 25% L/R share
    //   - Center    (|Y| <= 0.12 m): OutLeft = 0.667, OutRight = 0.667 -> exact 50% / 50% symmetry
    //   - Right hit (Y >= +0.35 m): OutLeft = 0.333, OutRight = 1.000 -> exact 25% / 75% L/R share
    void ComputeCollisionSideWeights(double LocalPointYM, double& OutLeftWeight, double& OutRightWeight);

    // Synthesizes one deterministic haptics step in [0, 1] per channel.
    // Any non-finite input is sanitized to 0; disabled/suppressed gates zero
    // both output and internal smoothing envelopes immediately.
    FHapticsOutput Step(const FHapticsInput& In, double Dt,
        const FHapticsConfig& Cfg, FHapticsState& State);

    // Resolves the active front-axle peak slip angle (rad) for tactile slip-warning
    // normalization. When MF6.2 is active, uses the load-weighted front-axle dynamic
    // EffectiveAlphaPeakDeg converted to radians (clamped >= Defaults::MinPeakSlipAngleRad);
    // falls back cleanly to StaticPeakSlipAngleRad otherwise.
    inline double ResolveFrontPeakSlipAngleRad(
        bool bUseTireMF62,
        double FlAlphaPeakDeg, double FrAlphaPeakDeg,
        double FlLoadN, double FrLoadN,
        double StaticPeakSlipAngleRad)
    {
        const double FallbackRad = (FMath::IsFinite(StaticPeakSlipAngleRad)
            && StaticPeakSlipAngleRad >= Defaults::MinPeakSlipAngleRad)
            ? StaticPeakSlipAngleRad
            : Defaults::DefaultPeakSlipAngleRad;
        if (!bUseTireMF62)
        {
            return FallbackRad;
        }
        const bool bFlValid = FMath::IsFinite(FlAlphaPeakDeg) && FlAlphaPeakDeg > 1.0;
        const bool bFrValid = FMath::IsFinite(FrAlphaPeakDeg) && FrAlphaPeakDeg > 1.0;
        if (!bFlValid && !bFrValid)
        {
            return FallbackRad;
        }
        const double Wl = (bFlValid && FMath::IsFinite(FlLoadN) && FlLoadN > 0.0) ? FlLoadN : 0.0;
        const double Wr = (bFrValid && FMath::IsFinite(FrLoadN) && FrLoadN > 0.0) ? FrLoadN : 0.0;
        double MeanDeg = 0.0;
        if (Wl + Wr > 1.0)
        {
            MeanDeg = (Wl * (bFlValid ? FlAlphaPeakDeg : 0.0) + Wr * (bFrValid ? FrAlphaPeakDeg : 0.0)) / (Wl + Wr);
        }
        else if (bFlValid && bFrValid)
        {
            MeanDeg = 0.5 * (FlAlphaPeakDeg + FrAlphaPeakDeg);
        }
        else
        {
            MeanDeg = bFlValid ? FlAlphaPeakDeg : FrAlphaPeakDeg;
        }
        return FMath::Max(Defaults::MinPeakSlipAngleRad, FMath::DegreesToRadians(MeanDeg));
    }
}
