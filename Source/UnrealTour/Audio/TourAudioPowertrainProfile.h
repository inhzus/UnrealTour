#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
// =============================================================================
// Audio 1.3 Pillar 1, 2 & 4: GT3 Powertrain Mechanics, Physics 1.4 Zener Elastic
// Driveline Coupling, 6-Gear Tooth Mesh, Throttle-Snap Induction, ExhaustHeat
// Overrun Crackle, Channel M Transients, Hero Close-Range Layer & Tier-2 Core.
// Pure constexpr POD header (0 heap alloc, SI units with [Real/Acoustic] tags).
// =============================================================================
namespace PowertrainAcoustics
{
// [Real/Acoustic] Reference SI & DSP constants.
inline constexpr float ReferenceSampleRateHz      = 48000.0f; // Hz
inline constexpr float SpeedOfSoundMps            = 343.0f;   // [Real/Acoustic] m/s, dry air @ 20 C
inline constexpr float SecondsPerMinute           = 60.0f;    // [Real/Acoustic] RPM -> Hz
inline constexpr float FourStrokeRpmToHalfOrderHz = 120.0f;   // [Real/Acoustic] 720-deg cycle: f_0.5 = RPM / 120
inline constexpr float ControlRateSubDiv          = 4.0f;     // 48 kHz / 4 = 12 kHz control rate
inline constexpr float NyquistFadeLoRatio         = 0.41f;
inline constexpr float NyquistFadeSpanRatio       = 0.04f;
inline constexpr float CoreNormTargetRms          = 0.38f;
inline constexpr float CoreNormMinFloor           = 1.0e-6f;
inline constexpr float ActiveOrderEpsilon         = 0.002f;

// Wave 1 / Audio 1.3 powertrain control-loop smoothing time constants (seconds).
inline constexpr float FastThrottleTauSec         = 0.006f;   // s, 6 ms electronic throttle body response
inline constexpr float LoadAttackTauSec           = 0.009f;   // s
inline constexpr float LoadReleaseTauSec          = 0.020f;   // s
inline constexpr float SignedDrvAttackTauSec      = 0.010f;   // s
inline constexpr float SignedDrvReleaseTauSec     = 0.024f;   // s
inline constexpr float RpmRateSmoothTauSec        = 0.015f;   // s
inline constexpr float OverrunReleaseTauSec       = 0.014f;   // s
inline constexpr float TorqueBiteDecayTauSec      = 0.045f;   // s
inline constexpr float ReboundFallbackDecayTauSec = 0.045f;   // s
inline constexpr float TcCutAttackTauSec          = 0.0018f;  // s
inline constexpr float TcCutReleaseTauSec         = 0.0060f;  // s
inline constexpr float TcPopDecayTauSec           = 0.0080f;  // s
inline constexpr float ShiftCutAttackTauSec       = 0.0020f;  // s
inline constexpr float ShiftCutReleaseTauSec      = 0.0050f;  // s
inline constexpr float ShiftBlipAttackTauSec      = 0.0035f;  // s
inline constexpr float ShiftBlipReleaseTauSec     = 0.0070f;  // s
inline constexpr float RpmShiftFastTauSec         = 0.0038f;  // s
inline constexpr float RpmNormalTrackTauSec       = 0.0085f;  // s
inline constexpr float RpmExtrapMaxSec            = 0.025f;   // s
inline constexpr float RpmRateClampPerSec         = 18000.0f; // RPM/s
inline constexpr float SubFastRateHz              = 140.0f;   // 1/s
inline constexpr float SubSlowRateHz              = 26.0f;    // 1/s

// [Real/Acoustic] Physics 1.4 Pillar 1A Zener elastic half-shaft & transaxle mount coupling.
// Replaces hardcoded pseudo-sine Rebound when live |DrivelineTwistVelRadS| > Threshold.
inline constexpr float TwistVelActiveThresholdRadS = 0.05f;   // rad/s, live Physics 1.4 ODE activity threshold
inline constexpr float TwistVelFullScaleRadS       = 4.20f;   // rad/s, shift engage / kerb landing full rebound
inline constexpr float TwistAngleRefRad            = 0.08f;   // rad, static full-load half-shaft twist reference
inline constexpr float TwistVelSmoothTauSec        = 0.0045f; // s, clean sub-block smoothing without phase lag
inline constexpr float ReboundMaxGainMod           = 0.032f;  // <= +/-3.2% torsional gain modulation
inline constexpr float ReboundMaxPitchMod          = 0.0028f; // <= +/-0.28% torsional pitch modulation
inline constexpr float TorqueBiteMaxBoost          = 0.20f;   // +1.6 dB post-shift torque bite
inline constexpr float TwistMonoPulseGain          = 0.34f;   // carbon-monocoque excitation from elastic twist velocity

// [Real/Acoustic] Physics 1.4 Pillar 2B chassis torsional stiffness -> monocoque modal frequency (Hz).
// Reference 35,000 N*m/deg (norm = 1.0): AMG 31k (~68 Hz), Huracan 30k (~72 Hz), M4 34k (~75 Hz),
// Porsche 992 36k (~79 Hz), McLaren 720S MonoCage II 45k (~88 Hz).
inline constexpr float ChassisStiffnessRefNmPerDeg = 35000.0f; // [Real/Acoustic] N*m/deg
inline constexpr float MonocoqueFreqMinHz          = 62.0f;    // Hz
inline constexpr float MonocoqueFreqMaxHz          = 94.0f;    // Hz
inline constexpr float MonocoqueStereoDetuneRatio  = 1.075f;   // R/L stereo decorrelation ratio
inline constexpr float MonocoqueRetuneDeltaHz      = 1.5f;     // Hz

inline constexpr float GetChassisMonocoqueBaseHz(TourSound::EVehicleProfile Profile, float StiffnessNorm)
{
    float DefaultHz = 72.0f;
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_V8_AMG:              DefaultHz = 68.0f; break;
    case TourSound::EVehicleProfile::GT3_V10:                 DefaultHz = 72.0f; break;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       DefaultHz = 75.0f; break;
    case TourSound::EVehicleProfile::GT3_Flat6:               DefaultHz = 79.0f; break;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: DefaultHz = 88.0f; break;
    default:                                                  DefaultHz = 72.0f; break;
    }
    if (StiffnessNorm > 0.25f)
    {
        // Physical f_n proportional to sqrt(K_chassis / K_ref), anchored to 76 Hz at 35,000 N*m/deg.
        const float ClampedNorm = FMath::Clamp(StiffnessNorm, 0.55f, 1.85f);
        const float PhysHz = 76.0f * FMath::Sqrt(ClampedNorm);
        return FMath::Clamp(0.55f * PhysHz + 0.45f * DefaultHz, MonocoqueFreqMinHz, MonocoqueFreqMaxHz);
    }
    return DefaultHz;
}

// 6-Gear Straight-Cut Sequential Mesh Model (per-gear tooth-pair sub-offset, coast-flank shift & churn damping).
inline constexpr float GearMeshPitchBias[6]       = { 0.94f, 0.97f, 1.00f, 1.03f, 1.06f, 1.09f };
inline constexpr float GearCoastFlankShiftHz[6]   = { 1.12f, 1.10f, 1.08f, 1.06f, 1.05f, 1.04f };
inline constexpr float GearOilChurnDamp[6]        = { 0.14f, 0.12f, 0.10f, 0.08f, 0.06f, 0.05f };
inline constexpr float GearboxRefSpeedKph         = 320.0f;   // km/h
inline constexpr float GearboxMinSpeedKph         = 4.0f;     // km/h
inline constexpr float GearboxPitchMin            = 0.35f;
inline constexpr float GearboxPitchMax            = 2.35f;
inline constexpr float GearboxTwistLoadModMax     = 0.24f;    // |DrivelineTwistVelRadS| tooth-load shimmer
inline constexpr float GearboxCoastBrightScale    = 2.40f;

// Throttle-Snap Induction Burst (triggered by FastThrottleRate = max(0, d(FastThrottle)/dt) > 4.5 /s).
// Arrives 5-10 ms ahead of exhaust pressure wave, differentiated by engine/airbox placement.
inline constexpr float ThrottleSnapRateThresh     = 4.5f;     // 1/s
inline constexpr float ThrottleSnapRateFull       = 14.0f;    // 1/s
inline constexpr float ThrottleSnapCooldownSec    = 0.095f;   // s
inline constexpr float ThrottleSnapAttackSec      = 0.0022f;  // s, arrives immediately ahead of exhaust
inline constexpr float ThrottleSnapDecaySec       = 0.028f;   // s (15-40 ms burst window)
inline constexpr float ThrottleSnapMaxGain        = 0.44f;

struct FThrottleSnapSpec
{
    float BandLoHz   = 600.0f;  // Hz
    float BandHiHz   = 2400.0f; // Hz
    float GainScale  = 1.0f;
    float HoodBias   = 1.35f;   // cabin proximity boost
    float DecaySec   = 0.028f;  // s
};

inline constexpr FThrottleSnapSpec GetThrottleSnapSpec(TourSound::EVehicleProfile Profile)
{
    // AMG: Front-engine 6.2L large-bore airbox (deep chesty 180-680 Hz gulp)
    constexpr FThrottleSnapSpec AmgFront      = { 180.0f,  680.0f, 1.15f, 1.30f, 0.034f };
    // Huracan V10: Mid-engine behind-firewall carbon plenum (950-3200 Hz bark)
    constexpr FThrottleSnapSpec HuracanMid    = { 950.0f, 3200.0f, 1.05f, 1.45f, 0.026f };
    // Porsche 992 Flat-6: Rear 6-ITB behind-ear intake (1250-3750 Hz sharp tear)
    constexpr FThrottleSnapSpec PorscheRear   = {1250.0f, 3750.0f, 1.10f, 1.50f, 0.022f };
    // BMW M4 TT I6: Front airbox + compressor-inlet edge hiss (550-2900 Hz)
    constexpr FThrottleSnapSpec BmwM4Turbo    = { 550.0f, 2900.0f, 0.95f, 1.28f, 0.030f };
    // McLaren 720S TT V8: Behind-ear MonoCage intake + surge margin (820-3400 Hz)
    constexpr FThrottleSnapSpec McLarenTurbo  = { 820.0f, 3400.0f, 1.02f, 1.42f, 0.027f };

    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return AmgFront;
    case TourSound::EVehicleProfile::GT3_Flat6:               return PorscheRear;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return BmwM4Turbo;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return McLarenTurbo;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return HuracanMid;
    }
}

// ExhaustHeat-Coupled Dual-Layer Thermal Overrun Crackle (cold vacuum < 0.35 vs hot multi-pulse > 0.65).
// Strictly additive internal pipe micro-crackle; preserves 1:1 external Option A BackfireEventId without duplication.
inline constexpr float ExhaustHeatColdUpper       = 0.35f;
inline constexpr float ExhaustHeatHotLower        = 0.55f;
inline constexpr float ExhaustHeatHotFull         = 0.92f;
inline constexpr float ExhaustHeatSmoothTauSec    = 0.180f;   // s
inline constexpr float OverrunCrackleMinOverrun   = 0.22f;
inline constexpr float OverrunCrackleMaxThrottle  = 0.18f;
inline constexpr float OverrunCracklePulseDecayS  = 0.011f;   // s, sharp pipe micro-detonation
inline constexpr float OverrunCrackleBaseRateHz   = 11.0f;    // pulses/s at hot threshold
inline constexpr float OverrunCracklePeakRateHz   = 34.0f;    // pulses/s at full heat
inline constexpr float OverrunColdVacuumGain      = 0.16f;    // clean hollow suction in cold pipe

struct FThermalCrackleSpec
{
    float CenterHz    = 1450.0f; // Hz, pipe cavity crackle resonance
    float Q           = 1.25f;
    float SubPulseHz  = 95.0f;   // Hz, chest thump component
    float RateScale   = 1.0f;    // car-specific crackle cadence multiplier
    float GainScale   = 0.42f;
};

inline constexpr FThermalCrackleSpec GetThermalCrackleSpec(TourSound::EVehicleProfile Profile)
{
    // AMG 6.2L V8: deep rolling low-mid cannon crackle
    constexpr FThermalCrackleSpec AmgCrackle     = {  420.0f, 1.15f,  78.0f, 0.95f, 0.52f };
    // Huracan V10: high-frequency titanium metallic crackle chain
    constexpr FThermalCrackleSpec V10Crackle     = { 1950.0f, 1.35f,  98.0f, 1.22f, 0.46f };
    // Porsche 992 Flat-6: sharp short whip snaps
    constexpr FThermalCrackleSpec Flat6Crackle   = { 2750.0f, 1.40f, 108.0f, 1.30f, 0.44f };
    // BMW M4 TT I6: turbine-damped anti-lag thud-burble
    constexpr FThermalCrackleSpec M4Crackle      = {  760.0f, 1.20f,  86.0f, 0.85f, 0.40f };
    // McLaren 720S TT V8: top-exit flat-plane anti-lag pop chain
    constexpr FThermalCrackleSpec MacCrackle     = { 1420.0f, 1.30f,  94.0f, 1.05f, 0.43f };

    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return AmgCrackle;
    case TourSound::EVehicleProfile::GT3_Flat6:               return Flat6Crackle;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return M4Crackle;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return MacCrackle;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return V10Crackle;
    }
}

// Channel M Pitchless Mechanical Transients (0=PneumaticActuator, 1=DogRingLock, 2=DrivelineLash).
struct FMechTransientSpec
{
    float DurationSec = 0.010f;
    float LowDecay    = 185.0f;
    float HighDecay   = 265.0f;
    float LowWeight   = 0.80f;
    float HighWeight  = 0.65f;
    float LowHz       = 150.0f;
    float LowQ        = 1.2f;
    float HighHz      = 2400.0f;
    float HighQ       = 1.5f;
};

inline constexpr FMechTransientSpec GetMechTransientSpec(uint8 Kind)
{
    constexpr FMechTransientSpec Actuator = { 0.007f, 340.0f, 400.0f, 0.25f, 0.88f, 180.0f, 1.1f, 3100.0f, 1.4f };
    constexpr FMechTransientSpec DogLock  = { 0.013f, 185.0f, 265.0f, 0.92f, 0.68f, 130.0f, 1.2f, 2400.0f, 1.5f };
    constexpr FMechTransientSpec Lash     = { 0.015f, 160.0f, 240.0f, 0.84f, 0.45f, 175.0f, 1.3f,  920.0f, 1.6f };
    return (Kind == 0u) ? Actuator : ((Kind == 1u) ? DogLock : Lash);
}

inline constexpr float MechAttackSec              = 0.0008f;  // s
inline constexpr float MechAttackInv              = 1250.0f;  // 1/s
inline constexpr float MechTailFadeSec            = 0.0020f;  // s
inline constexpr float MechLowOutGain             = 2.20f;
inline constexpr float MechHighOutGain            = 1.90f;
inline constexpr float MechRightPanScale          = 0.96f;
inline constexpr float MechChaseGain              = 0.85f;
inline constexpr float MechHoodGain               = 1.58f;
inline constexpr float MechFarAtten               = 0.55f;

// Hero Rival Close-Range (< 18 m) Straight-Cut Gearbox Whine & Lift-Off Overrun Micro-Crackle
// Strictly zero-cost bypassed when DistanceM >= 18.0 m!
inline constexpr float RivalCloseLayerMaxDistM    = 18.0f;    // m, zero-cost bypass >= 18.0 m
inline constexpr float RivalCloseLayerFadeStartM  = 11.0f;    // m
inline constexpr float RivalCloseGearboxGain      = 0.09f;    // Tamed from 0.26 to eliminate rival mosquito whine
inline constexpr float RivalCloseOverrunGain      = 0.30f;
inline constexpr float RivalCloseCrackleDecayS    = 0.012f;   // s
inline constexpr float RivalCloseCrackleRateHz    = 12.0f;    // pulses/s

// Tier-2 Mid-Field (Slots 3-6) Lightweight Waveguide + Gentle Fingerprint Trim (<= +/-2.5 dB)
inline constexpr float Tier2CoreMixWeight         = 0.34f;
inline constexpr float Tier2SampleMixWeight       = 0.74f;

struct FTier2SignatureSpec
{
    float FormantHz     = 340.0f; // Hz
    float FormantQ      = 1.10f;
    float FormantGainDb = 2.0f;   // dB (strictly <= +/-2.5 dB, zero mosquito boost)
};

inline constexpr FTier2SignatureSpec GetTier2SignatureSpec(TourSound::EVehicleProfile Profile)
{
    constexpr FTier2SignatureSpec AmgSig     = {  145.0f, 0.95f,  2.4f };
    constexpr FTier2SignatureSpec Flat6Sig   = { 2100.0f, 0.95f,  2.2f };
    constexpr FTier2SignatureSpec BmwM4Sig   = {  240.0f, 1.05f,  2.0f };
    constexpr FTier2SignatureSpec Mac720Sig  = { 1180.0f, 1.05f,  2.2f };
    constexpr FTier2SignatureSpec V10Sig     = {  380.0f, 1.05f,  2.2f };
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return AmgSig;
    case TourSound::EVehicleProfile::GT3_Flat6:               return Flat6Sig;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return BmwM4Sig;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return Mac720Sig;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return V10Sig;
    }
}

// Wall slapback early reflection & FIR perspective constants (TourAudioPowertrain.cpp).
inline constexpr float WallSlapProxGain           = 0.26f;
inline constexpr float WallSlapHoodScale          = 0.55f;
inline constexpr float WallSlapSmoothRateHz       = 24.0f;    // 1/s
inline constexpr float WallSlapPanSpread          = 0.72f;
inline constexpr float WallSlapExtendedExp        = 1.35f;
inline constexpr float WallSlapJumpSamples        = 144.0f;
inline constexpr float WallSlapMinSamples         = 16.0f;
inline constexpr float FirHoodRetuneThresh        = 0.015f;
inline constexpr float ExhaustLpRetuneDeltaHz     = 35.0f;
inline constexpr float ThroatLpRetuneDeltaHz      = 30.0f;
inline constexpr float ThroatLpBypassHz           = 11500.0f;
inline constexpr float CabinResRetuneDeltaDb      = 0.12f;
inline constexpr float OverrunHollowMixScale      = 0.42f;
inline constexpr float OverrunBurbleLpHz          = 190.0f;
inline constexpr float TcPopOutGain               = 0.24f;
inline constexpr float TcCutMaxDepth              = 0.72f;
inline constexpr float TcCutMaxClamp              = 0.74f;
inline constexpr float TcDutyCycle                = 0.42f;

// Audio 2.0 Wave 2.0-A: BackfireTriggerKind 4-State Acoustic Differentiation
// (0=None/Legacy, 1=UpshiftCut, 2=DownshiftBlip, 3=LiftOffOverrun, 4=LimiterCutPop).
struct FBackfireKindSpec
{
    float PitchMul       = 1.00f; // Pitch multiplier on ExhaustPop WAV
    float GainMul        = 1.00f; // Amplitude multiplier
    float Priority       = 0.78f; // One-shot pool priority
    float CrackleAddGain = 0.00f; // Extra thermal/tube crackle envelope boost
    float SubThumpMul    = 1.00f; // Low-end exhaust tube pulse emphasis (0.35 on LimiterCutPop suppresses mud)
};

inline constexpr FBackfireKindSpec GetBackfireKindSpec(uint8 TriggerKind)
{
    // 0 = Legacy/None (100% backward-compatible default)
    constexpr FBackfireKindSpec LegacySpec      = { 1.00f, 1.00f, 0.78f, 0.00f, 1.00f };
    // 1 = UpshiftCut: crisp high-pressure ignition-relight crack (+1.5 dB, +6% pitch)
    constexpr FBackfireKindSpec UpshiftCutSpec  = { 1.06f, 1.19f, 0.84f, 0.25f, 1.10f };
    // 2 = DownshiftBlip: tight compact mid-high bark (slightly trimmed so intake blip stays legible)
    constexpr FBackfireKindSpec DownshiftSpec   = { 1.03f, 0.86f, 0.76f, 0.15f, 0.72f };
    // 3 = LiftOffOverrun: warm deep hot-pipe rumble & low-mid overrun burble tail (warmer pitch, strong sub thump)
    constexpr FBackfireKindSpec LiftOffSpec     = { 0.88f, 0.72f, 0.79f, 0.05f, 1.80f };
    // 4 = LimiterCutPop: sharp crisp hard-cut pop suppressing sub-bass buildup on rapid limiter hits
    constexpr FBackfireKindSpec LimiterPopSpec  = { 1.18f, 1.25f, 0.80f, 2.20f, 0.05f };

    switch (TriggerKind)
    {
    case 1u: return UpshiftCutSpec;
    case 2u: return DownshiftSpec;
    case 3u: return LiftOffSpec;
    case 4u: return LimiterPopSpec;
    default: return LegacySpec;
    }
}
}

// Audio 2.0 Wave 2.0-A: Named Powertrain Synthesis Tuning Constants (eliminates >220 inline magic floats in TourAudioPowertrain.cpp).
namespace PowertrainSynthTuning
{
inline constexpr float ButterworthQ                 = 0.7071f;
inline constexpr float Sqrt2                        = 1.41421356f;
inline constexpr float HalfPi                       = 0.5f * UE_PI;
inline constexpr float QuarterPi                    = 0.25f * UE_PI;
inline constexpr float WallSlapMinDistM             = 0.25f;
inline constexpr float WallSlapFarFallbackM         = 100.f;
inline constexpr float WallSlapMaxDistClampM        = 12.0f;
inline constexpr float WallSlapReflScaleMin         = 0.25f;
inline constexpr float WallSlapReflScaleMax         = 2.0f;
inline constexpr float WallSlapGainEps              = 1.e-4f;
inline constexpr float OverrunHollowLoMul           = 0.65f;
inline constexpr float OverrunHollowHiMul           = 1.65f;
inline constexpr float CrackleRightDetune           = 1.045f;
inline constexpr float LegacyBlipThrottleScale      = 0.78f;
inline constexpr float LegacyThrottleLoadBase       = 0.88f;
inline constexpr float LegacyForwardGLoadScale      = 0.20f;
inline constexpr float SnapBaseAmp                  = 0.35f;
inline constexpr float SnapSpanAmp                  = 0.65f;
inline constexpr float SnapRevBase                  = 0.45f;
inline constexpr float SnapRevSpan                  = 0.55f;
inline constexpr float SnapMinDecaySec              = 0.010f;
inline constexpr float SnapActiveEps                = 0.001f;
inline constexpr float LegacyOverrunRevBase         = 0.12f;
inline constexpr float LegacyOverrunRevSlope        = 1.9f;
inline constexpr float LegacyOverrunThrSlope        = 3.8f;
inline constexpr float LegacyOverrunDrvScale        = 0.85f;
inline constexpr float LegacyCutGate                = 0.35f;
inline constexpr float LegacyBlipGate               = 0.25f;
inline constexpr float LegacyBlipClutch             = 0.12f;
inline constexpr float DriveZoneOffset              = 0.05f;
inline constexpr float DriveZoneSpan                = 0.20f;
inline constexpr float DriveClutchOffset            = 0.20f;
inline constexpr float DriveClutchSpan              = 0.30f;
inline constexpr float OverrunZoneOffset            = 0.05f;
inline constexpr float OverrunZoneSpan              = 0.55f;
inline constexpr float OverrunClutchOffset          = 0.40f;
inline constexpr float OverrunClutchSpan            = 0.30f;
inline constexpr float OverrunRpmSpan               = 1400.f;
inline constexpr float OverrunMinTauSec             = 0.006f;
inline constexpr float LashClutchGate               = 0.55f;
inline constexpr float LashPeakDecaySec             = 0.35f;
inline constexpr float LashStepMax                  = 1.35f;
inline constexpr float LashSmoothLo                 = 0.18f;
inline constexpr float LashSmoothHi                 = 1.15f;
inline constexpr float LashPosCross                 = 0.12f;
inline constexpr float LashNegCross                 = -0.08f;
inline constexpr float LashMonoPosScale             = 0.90f;
inline constexpr float LashMonoNegScale             = 0.95f;
inline constexpr float ClutchChatterInHi            = 0.22f;
inline constexpr float ClutchChatterOutLo           = 0.62f;
inline constexpr float ClutchRpmLo                  = 1400.f;
inline constexpr float ClutchRpmHi                  = 4500.f;
inline constexpr float ClutchLoadBase               = 0.35f;
inline constexpr float ClutchLoadSpan               = 0.65f;
inline constexpr float ClutchAtkRateHz              = 38.f;
inline constexpr float ClutchRelRateHz              = 24.f;
inline constexpr float LimiterRedlineMarginRpm      = 120.f;
inline constexpr float LimiterThrGate               = 0.55f;
inline constexpr float LimiterHoldMaxSec            = 10.f;
inline constexpr float LimiterSustStartSec          = 0.40f;
inline constexpr float LimiterSustSpanSec           = 0.80f;
inline constexpr float LimiterPopGainLo             = 0.56f;
inline constexpr float LimiterPopGainHi             = 0.42f;
inline constexpr float LimiterCooldownMaxMul        = 2.25f;
inline constexpr float LimiterVoiceCapSec           = 0.35f;
inline constexpr float LimiterPopPitchBase          = 1.04f;
inline constexpr float LimiterPopPitchJitter        = 0.12f;
inline constexpr float LimiterPopPriority           = 0.62f;
inline constexpr float LimiterHoldDecayMul          = 3.f;
inline constexpr float ShiftEdgeCutOn               = 0.48f;
inline constexpr float ShiftEdgeCutOff              = 0.22f;
inline constexpr float ShiftEdgeBlipOn              = 0.35f;
inline constexpr float ShiftEdgeBlipOff             = 0.12f;
inline constexpr float ActuatorClickUpGain          = 0.34f;
inline constexpr float ActuatorClickDnGain          = 0.32f;
inline constexpr float DogLockUpGain                = 0.48f;
inline constexpr float DogLockDnGain                = 0.44f;
inline constexpr float UpshiftBarkPitchBase         = 0.96f;
inline constexpr float UpshiftBarkPitchRev          = 0.12f;
inline constexpr float UpshiftBarkGain              = 0.68f;
inline constexpr float UpshiftBarkPriority          = 0.82f;
inline constexpr float LegacyUpPopPitchBase         = 0.98f;
inline constexpr float LegacyUpPopPitchJitter       = 0.10f;
inline constexpr float LegacyUpPopGain              = 0.54f;
inline constexpr float LegacyUpPopPriority          = 0.55f;
inline constexpr float DownBlipPitchBase            = 0.94f;
inline constexpr float DownBlipPitchRev             = 0.12f;
inline constexpr float DownBlipGain                 = 0.46f;
inline constexpr float DownBlipPriority             = 0.80f;
inline constexpr float ReboundFallbackGapRpm        = 900.f;
inline constexpr float ReboundGapRefRpm             = 1400.f;
inline constexpr float ReboundMinAmp                = 0.40f;
inline constexpr float TurboShiftBoostGate          = 0.42f;
inline constexpr float TurboShiftPitchBase          = 0.96f;
inline constexpr float TurboShiftPitchSpan          = 0.14f;
inline constexpr float TurboShiftPriority           = 0.62f;
inline constexpr float TurboShiftCooldownSec        = 0.26f;
inline constexpr float TcPulseHoldMul               = 1.15f;
inline constexpr float TcMinPeriodSec               = 0.012f;
inline constexpr float TcMinDriveCut                = 0.68f;
inline constexpr float TcTargetLo                   = 0.35f;
inline constexpr float LegacyPopOverrunGate         = 0.28f;
inline constexpr float LegacyPopThrGate             = 0.16f;
inline constexpr float LegacyPopCutGate             = 0.25f;
inline constexpr float LegacyPopBaseProb            = 0.45f;
inline constexpr float LegacyPopOverrunProb         = 1.4f;
inline constexpr float LegacyPopPitchBase           = 0.86f;
inline constexpr float LegacyPopPitchRev            = 0.28f;
inline constexpr float LegacyPopPitchJitter         = 0.08f;
inline constexpr float LegacyPopGainBase            = 0.36f;
inline constexpr float LegacyPopGainSpan            = 0.22f;
inline constexpr float LegacyPopCooldownBase        = 0.14f;
inline constexpr float LegacyPopCooldownSpan        = 0.16f;
inline constexpr float LiftDecayRate                = 2.8f;
inline constexpr float CrackleMaxProb               = 0.72f;
inline constexpr float CrackleSubDecayMul           = 1.45f;
inline constexpr float CrackleSubEnvScale           = 0.85f;
inline constexpr float CrackleActiveEps             = 0.0008f;
inline constexpr float FiringMinHz                  = 20.f;
inline constexpr float FiringMaxHz                  = 520.f;
inline constexpr float ImepBaseHz                   = 14.f;
inline constexpr float ImepRevHz                    = 16.f;
inline constexpr float ClutchBloomMin               = 0.54f;
inline constexpr float AccelBloomRefRpmS            = 6500.f;
inline constexpr float AccelBloomScale              = 0.12f;
inline constexpr float BloomOverrunCut              = 0.58f;
inline constexpr float SamplePitchMin               = 0.45f;
inline constexpr float SamplePitchMax               = 2.25f;
inline constexpr float IntakePitchMax               = 2.35f;
inline constexpr float PartOffExp                   = 1.35f;
inline constexpr float PartOffScale                 = 0.62f;
inline constexpr float PartOffRpmBase               = 1450.f;
inline constexpr float PartOffRpmSpan               = 1500.f;
inline constexpr float OverrunOffMixScale           = 0.94f;
inline constexpr float IdleSmoothHiRpm              = 1800.f;
inline constexpr float SustainedLimReliefLo         = 0.86f;
inline constexpr float IntakeLimCutScale            = 0.65f;
inline constexpr float AboveIdleCoastHiRpm          = 3200.f;
inline constexpr float CoastQuietDepth              = 0.38f;
inline constexpr float SatAsymBase                  = 0.40f;
inline constexpr float SatAsymRev                   = 0.60f;
inline constexpr float SatNormSlope                 = 0.36f;
inline constexpr float MechJitterScale              = 0.65f;
inline constexpr float GbToothRefRatio              = 1.48f;
inline constexpr float GbToothExp                   = 0.42f;
inline constexpr float GbInputRpmRef                = 8000.f;
inline constexpr float GbInputMinPitch              = 0.40f;
inline constexpr float GbShiftUnloadDepth           = 0.94f;
inline constexpr float GbClutchFloor                = 0.18f;
inline constexpr float GbLoadFloor                  = 0.12f;
inline constexpr float GbLoadSpan                   = 0.88f;
inline constexpr float GbSpeedRefKph                = 24.f;
inline constexpr float GbGainBase                   = 0.16f;
inline constexpr float GbGainSpan                   = 0.28f;
inline constexpr float GbInpShareBase               = 0.56f;
inline constexpr float GbInpShareOverrun            = 0.10f;
inline constexpr float TurboThrBase                 = 0.12f;
inline constexpr float TurboThrSpan                 = 0.88f;
inline constexpr float TurboBlipScale               = 0.55f;
inline constexpr float TurboCutScale                = 0.52f;
inline constexpr float TurboDumpIntTauSec           = 0.035f;
inline constexpr float TurboDumpThrGate             = 0.26f;
inline constexpr float TurboDumpBoostGate           = 0.22f;
inline constexpr float TurboDumpRateThresh          = 1.2f;
inline constexpr float TurboDumpIntThresh           = 0.14f;
inline constexpr float TurboDumpRateWeight          = 0.045f;
inline constexpr float TurboFlutterPitchBase        = 0.88f;
inline constexpr float TurboFlutterPitchSpan        = 0.24f;
inline constexpr float TurboFlutterCooldownSec      = 0.34f;
inline constexpr float TurboSpoolPitchMin           = 0.55f;
inline constexpr float TurboSpoolPitchMax           = 1.95f;
inline constexpr float ExhaustLpMinHz               = 1150.f;
inline constexpr float ThroatClutchFloor            = 0.82f;
inline constexpr float ThroatOpenExp                = 0.78f;
inline constexpr float ThroatOverrunCut             = 0.30f;
inline constexpr float ThroatLpQ                    = 0.82f;
inline constexpr float IntakeMixBase                = 0.28f;
inline constexpr float IntakeMixLoad                = 0.55f;
inline constexpr float RoughDepthBase               = 1.25f;
inline constexpr float RoughDepthLoadCut            = 0.35f;
inline constexpr float FarRollAtten                 = 0.18f;
inline constexpr float IntakeStemRevBase            = 0.36f;
inline constexpr float IntakeStemRevSpan            = 0.64f;
inline constexpr float IntakeStemRevExp             = 0.65f;
inline constexpr float IntakeHelmThrExp             = 1.1f;
inline constexpr float IntakeHelmChase              = 0.35f;
inline constexpr float IntakeHelmHood               = 1.35f;
inline constexpr float PreExhMakeupMin              = 0.65f;
inline constexpr float PreExhMakeupMax              = 1.15f;
inline constexpr float EgoZoneGrandstandRev         = 0.18f;
inline constexpr float EgoZoneForestRev             = 0.12f;
inline constexpr float EgoZoneWallRev               = 0.16f;
inline constexpr float EgoZoneOpenWallRev           = 0.14f;
inline constexpr float EgoZoneHoodAtten             = 0.45f;
inline constexpr float EgoZoneRevMax                = 0.85f;
inline constexpr float BfZoneUnderpass              = 0.92f;
inline constexpr float BfZoneGrandstand             = 0.72f;
inline constexpr float BfZoneForest                 = 0.54f;
inline constexpr float BfZoneWallScale              = 0.78f;
inline constexpr float BfZoneUnderpassMul           = 2.4f;
inline constexpr float BfZoneHoodScale              = 0.72f;
inline constexpr float BfZoneMaxSend                = 0.95f;
inline constexpr float BreathRoughWeight            = 0.60f;
inline constexpr float BreathImepWeight             = 0.40f;
inline constexpr float MechBreathImep               = 0.045f;
inline constexpr float MechBreathRough              = 0.025f;
inline constexpr float OddEvenTiltScale             = 0.07f;
inline constexpr float FiringPulseBase              = 0.90f;
inline constexpr float FiringPulseSpan              = 0.10f;
inline constexpr float CrackleDriveScale            = 2.1f;
inline constexpr float SnapDriveScale               = 1.65f;
inline constexpr float MonoDriveScale               = 1.4f;
inline constexpr float MonoOutScale                 = 0.28f;
inline constexpr float EvMaxSpeedKph                = 380.f;
inline constexpr float EvSpeedGateKph               = 18.f;
inline constexpr float EvRegenGScale                = 0.85f;
inline constexpr float EvRegenSpeedKph              = 20.f;
inline constexpr float EvLowStepBase                = 0.42f;
inline constexpr float EvLowStepSpan                = 1.85f;
inline constexpr float EvLowStepExp                 = 0.75f;
inline constexpr float EvLowStepMin                 = 0.40f;
inline constexpr float EvLowStepMax                 = 2.35f;
inline constexpr float EvHiStepBase                 = 0.40f;
inline constexpr float EvHiStepSpan                 = 1.95f;
inline constexpr float EvHiStepExp                  = 0.85f;
inline constexpr float EvHiStepMin                  = 0.38f;
inline constexpr float EvHiStepMax                  = 2.40f;
inline constexpr float EvTqStepBase                 = 0.50f;
inline constexpr float EvTqStepSpan                 = 1.55f;
inline constexpr float EvTqStepMin                  = 0.48f;
inline constexpr float EvTqStepMax                  = 2.10f;
inline constexpr float EvRgStepBase                 = 0.52f;
inline constexpr float EvRgStepSpan                 = 1.65f;
inline constexpr float EvRgStepMin                  = 0.45f;
inline constexpr float EvRgStepMax                  = 2.20f;
inline constexpr float EvMovingSpeedKph             = 8.f;
inline constexpr float EvBeatStartNorm              = 0.55f;
inline constexpr float EvBeatFullNorm               = 0.90f;
inline constexpr float EvMotorBreathDepth           = 0.045f;
inline constexpr float EvStatorHarm2Gain            = 0.45f;
inline constexpr float EvStatorHarm2Phase           = 0.35f;
inline constexpr float EvSicRightPhase              = 0.28f;
}
}
