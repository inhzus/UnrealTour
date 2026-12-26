#pragma once
#include "CoreMinimal.h"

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
        inline constexpr double LoadRateOnsetNPerS = 35000.0;     // [Tuned] N/s, vertical wheel load-rate impulse onset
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
        double PrevLoadN[4] = {};
        int32 PrevAbsCycles[4] = {};
        double HitEnvelope = 0.0;
        double SmoothLL = 0.0, SmoothLS = 0.0, SmoothRL = 0.0, SmoothRS = 0.0;
        bool bInitialized = false;

        void Reset() { *this = FHapticsState{}; }
    };

    // Synthesizes one deterministic haptics step in [0, 1] per channel.
    // Any non-finite input is sanitized to 0; disabled/suppressed gates zero
    // both output and internal smoothing envelopes immediately.
    FHapticsOutput Step(const FHapticsInput& In, double Dt,
        const FHapticsConfig& Cfg, FHapticsState& State);
}
