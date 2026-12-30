#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
// =============================================================================
// Audio 1.2 Pillar 1 & Pillar 4: Multi-Car Wall-of-Sound, Adaptive Mud-Carve &
// Far Track Valley Echo Physical Acoustics (Pure constexpr POD, 0 heap alloc).
// Real physical/acoustic SI constants are explicitly tagged [Real/Acoustic].
// =============================================================================
namespace PackAcoustics
{
// [Real/Acoustic] Standard dry-air speed of sound at 20 C (m/s).
inline constexpr float SpeedOfSoundMps          = 343.0f;
// [Real/Acoustic] Nominal device sample rate (Hz) & safety floor (Hz).
inline constexpr float NominalSampleRateHz      = 48000.0f;
inline constexpr float MinSampleRateHz          = 8000.0f;

// Acoustic Power Normalization Law: G_pack = (1 + k * (N_eff - 1))^(-gamma)
// Strictly 1.0 when N_eff <= 1.0 (single rival / solo parity 100% preserved).
// Prevents RivalLimiter -> MasterLimiter double-stage breathing/pumping on 8-car grid starts.
inline constexpr float PackNormRefDistM         = 9.0f;   // m, near-field full-weight radius
inline constexpr float PackNormMinWeight        = 0.14f;  // dimensionless, distant car weight floor
inline constexpr float PackNormSlopeK           = 0.48f;  // dimensionless, density coupling factor (preserves 2-car incoherent sum >= 1.22x)
inline constexpr float PackNormExponentGamma    = 0.48f;  // dimensionless, acoustic power root (~1/sqrt(N_eff))
inline constexpr float PackNormMinGain          = 0.46f;  // dimensionless, floor preventing over-attenuation
inline constexpr float PackNormSmoothRateHz     = 28.0f;  // 1/s, smooth pack gain tracking (tau ~35 ms)
// Hero rival one-shots (upshift barks, downshift blips, Option A backfires) partially bypass
// pack attenuation so sharp exhaust transients pierce cleanly through an 8-car continuous wall.
inline constexpr float TransientPackBypassBlend = 0.22f;  // 0 = full bypass, 1 = full pack attenuation

// Spatial Tracking Rates (1/s): align pan/distance/directivity (36/s) with Doppler (40/s)
// so 300+ km/h pass-by stereo zero-crossing stays within < 8 ms of Doppler inflection.
inline constexpr float SpatialTrackRateHz       = 36.0f;  // 1/s (tau = 27.8 ms)
inline constexpr float DopplerTrackRateHz       = 40.0f;  // 1/s (tau = 25.0 ms)
inline constexpr float PowertrainSlowRateHz     = 22.0f;  // 1/s
inline constexpr float TireFastRateHz           = 95.0f;  // 1/s
inline constexpr float SlotAttackRateHz         = 42.0f;  // 1/s (~24 ms fade-in)
inline constexpr float SlotReleaseRateHz        = 32.0f;  // 1/s (~31 ms fade-out)
inline constexpr float SlotSilenceEpsilon       = 0.0015f;

// Hero Rival Directional Pass-By, Wall Reflection & Aero Bypass Whoosh Parameters
inline constexpr float RivalFormantBaseScale    = 0.15f;
inline constexpr float RivalFormantRearScale    = 0.55f;
inline constexpr float RivalNoseLpOpenHz        = 6800.0f; // Hz
inline constexpr float RivalNoseLpClosedHz      = 1350.0f; // Hz (turbocharged rivals)
inline constexpr float RivalNoseLpClosedNaHz    = 1150.0f; // Hz (Audio 2.1 Pillar C: NA rivals stay vivid on approach)
inline constexpr float CloseHeroHdrMaxDistM     = 10.0f;   // m (Audio 2.1 Pillar C: Close-Hero Fg vs Far-Pack Bed split)
inline constexpr float RivalNoseAttenMax        = 0.36f;
inline constexpr float RivalMidFieldNoseLpHz    = 1850.0f; // Hz, Tier-2 directional front-lobe darkening
inline constexpr float RivalMidFieldRearBoost   = 0.16f;   // dimensionless, Tier-2 rear tailpipe emphasis
inline constexpr float RivalZoneWallMaxDistM    = 36.0f;   // m, rival-to-listener range for pit-wall/bridge echo
inline constexpr float RivalZoneWallSendScale   = 0.38f;   // dimensionless, continuous wall reflection send
inline constexpr float RivalZoneTransWallMult   = 2.35f;   // dimensionless, extra wall slapback for shift/backfire cracks

// Aero Bypass Whoosh (close high-speed pass-by air displacement -> AeroWind bus)
inline constexpr float WhooshMaxDistM           = 14.0f;   // m
inline constexpr float WhooshFadeStartM         = 9.5f;    // m
inline constexpr float WhooshRefDistM           = 3.6f;    // m
inline constexpr float WhooshMinPassMps         = 10.0f;   // m/s
inline constexpr float WhooshFullPassMps        = 36.0f;   // m/s
inline constexpr float WhooshBaseHz             = 250.0f;  // Hz
inline constexpr float WhooshSpeedHzSpan        = 170.0f;  // Hz
inline constexpr float WhooshMinHz              = 120.0f;  // Hz
inline constexpr float WhooshMaxHz              = 780.0f;  // Hz
inline constexpr float WhooshQ                  = 0.92f;
inline constexpr float WhooshBowLpHz            = 165.0f;  // Hz
inline constexpr float WhooshAttackSec          = 0.018f;  // s
inline constexpr float WhooshReleaseSec         = 0.110f;  // s
inline constexpr float WhooshMasterGain         = 1.18f;

// Rival Wet Wake Spray & Puddle Burst Constants
inline constexpr float SprayMaxDistM            = 85.0f;   // m
inline constexpr float SprayFadeStartM          = 72.0f;   // m
inline constexpr float SprayHpHz                = 550.0f;  // Hz
inline constexpr float SprayBaseHz              = 2400.0f; // Hz
inline constexpr float SpraySpeedHzSpan         = 950.0f;  // Hz
inline constexpr float SprayQ                   = 0.78f;
inline constexpr float PuddleBurstDecaySec      = 0.055f;  // s
inline constexpr float PuddleDebounceSec        = 0.090f;  // s

// [Real/Acoustic] AmbienceReverbBus Multi-Zone & Far Track Valley Echo Constants (16384-sample ring = 341.3 ms @ 48 kHz)
inline constexpr float OpenAirCutoffHz          = 4200.0f; // Hz
inline constexpr float ArmcoCutoffHz            = 5400.0f; // Hz
inline constexpr float ConcreteCutoffHz         = 3100.0f; // Hz
inline constexpr float GrandstandCutoffHz       = 2600.0f; // Hz
inline constexpr float UnderpassCutoffHz        = 2100.0f; // Hz
inline constexpr float ForestCanopyCutoffHz     = 1550.0f; // Hz, >2.8 kHz foliage HF absorption in woodland corridors
inline constexpr float ValleyAirDampHz          = 1450.0f; // Hz, air absorption over 27-68 m valley round-trip
inline constexpr float FeedbackLpHz             = 1950.0f; // Hz
inline constexpr float DcBlockerHz              = 22.0f;   // Hz

inline constexpr float OpenTapMsL[4]            = { 13.1f,  21.7f,  33.4f,  47.2f};
inline constexpr float OpenTapMsR[4]            = { 15.9f,  25.3f,  36.8f,  51.1f};
inline constexpr float GrandstandTapMsL[4]      = { 22.4f,  34.8f,  49.6f,  67.3f};
inline constexpr float GrandstandTapMsR[4]      = { 25.1f,  38.2f,  53.4f,  71.8f};
inline constexpr float UnderpassTapMsL[4]       = {  7.8f,  14.3f,  24.9f,  39.2f};
inline constexpr float UnderpassTapMsR[4]       = {  9.1f,  16.5f,  27.6f,  42.8f};
// Audio 1.3 ForestCorridor diffuse canopy scatter taps (46-109 ms -> ~8-19 m tree-line round-trip, warm foliage absorption)
inline constexpr float ForestTapMsL[4]          = { 46.2f,  65.8f,  86.4f, 106.7f};
inline constexpr float ForestTapMsR[4]          = { 51.3f,  71.5f,  92.9f, 109.8f};
inline constexpr float ForestTapWeightsL[4]     = { 0.24f,  0.19f,  0.15f,  0.11f};
inline constexpr float ForestTapWeightsR[4]     = { 0.23f,  0.19f,  0.14f,  0.11f};
inline constexpr float ForestFeedback           = 0.11f;
inline constexpr float UnderpassFeedback        = 0.28f;
inline constexpr float GrandstandFeedback       = 0.14f;
inline constexpr float ConcreteFeedback         = 0.08f;
inline constexpr float ZoneSmoothRateHz         = 22.0f;
inline constexpr float ZoneAmbientFloorGain     = 0.0028f; // ~ -57 dBFS subtle non-periodic zone micro-contour (strictly Ambience-fader gated)
// Audio 1.2 Far Track Valley / Hillside Echo taps (78.4 - 194.8 ms -> ~13.4 - 33.4 m hillside/bowl reflections)
// Alternating stereo-decorrelated signs eliminate low-frequency comb cancellation at periodic engine orders!
inline constexpr float ValleyTapMsL[4]          = { 78.4f, 114.2f, 152.6f, 194.8f};
inline constexpr float ValleyTapMsR[4]          = { 84.1f, 121.7f, 161.3f, 199.6f};
inline constexpr float ValleyTapWeightsL[4]     = { 0.18f, -0.14f,  0.11f, -0.08f};
inline constexpr float ValleyTapWeightsR[4]     = {-0.18f,  0.14f, -0.11f,  0.08f};

// Bus Limiter & Mud-Carve Baseline Parameters (Item 555 Clean Fusion: wider dynamic headroom, True Peak < 0.885)
inline constexpr float RivalLimiterAttackMs     = 3.0f;
inline constexpr float RivalLimiterReleaseMs    = 140.0f;
inline constexpr float RivalLimiterThreshold    = 0.90f;
inline constexpr float RivalLimiterHeadroom     = 0.14f;
inline constexpr float MasterLimiterAttackMs    = 3.0f;
inline constexpr float MasterLimiterReleaseMs   = 160.0f;
inline constexpr float MasterLimiterThreshold   = 0.71f;
inline constexpr float MasterLimiterHeadroom    = 0.295f;
inline constexpr float MasterVehicleBusGain     = 0.68f;
inline constexpr float MudCarveEnvFloor         = 0.012f;
inline constexpr float MudCarveEnvSpan          = 0.130f;

// Per-Vehicle Adaptive Mud-Carve Anchor (replaces hardcoded 220 Hz across all 6 profiles).
struct FMudCarveProfile
{
    float CenterHz = 275.0f; // Hz, Ego primary acoustic lane center frequency
    float SenseQ   = 0.85f;  // Q for Ego low-mid envelope detector
    float CarveQ   = 1.00f;  // Q for RivalPowertrain dynamic dip filter
    float MaxCutDb = 4.5f;   // dB, peak dynamic dip magnitude
    float MaxCutK  = -0.4043f; // 10^(-MaxCutDb/20) - 1
};

inline constexpr FMudCarveProfile GetMudCarveProfile(TourSound::EVehicleProfile Profile)
{
    // Mercedes-AMG 6.2L Cross-Plane V8: deep 95-240 Hz chest lane
    constexpr FMudCarveProfile AmgV8       = {185.0f, 0.85f, 0.95f, 4.5f, -0.4043f};
    // Lamborghini Huracan 5.2L NA V10: warm 220-340 Hz collector lane
    constexpr FMudCarveProfile HuracanV10  = {275.0f, 0.85f, 1.00f, 4.5f, -0.4043f};
    // Porsche 911 GT3 R (992) 4.2L Flat-6: crisp 340-480 Hz upper-mid lane (preserves AMG rival bass!)
    constexpr FMudCarveProfile PorscheF6   = {380.0f, 0.90f, 1.05f, 4.5f, -0.4043f};
    // BMW M4 GT3 3.0L TT Inline-6: industrial 260-360 Hz post-turbo lane
    constexpr FMudCarveProfile BmwM4I6     = {295.0f, 0.88f, 1.02f, 4.5f, -0.4043f};
    // McLaren 720S GT3 4.0L TT Flat-Plane V8: tight 300-420 Hz carbon-tub lane
    constexpr FMudCarveProfile McLaren720S = {340.0f, 0.90f, 1.05f, 4.5f, -0.4043f};
    // Xiaomi SU7 Ultra Tri-Motor EV: light 360 Hz trim avoids carving GT3 rivals' ICE low-end!
    constexpr FMudCarveProfile Su7Ev       = {360.0f, 0.92f, 1.08f, 1.8f, -0.1872f};

    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return AmgV8;
    case TourSound::EVehicleProfile::GT3_Flat6:               return PorscheF6;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return BmwM4I6;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return McLaren720S;
    case TourSound::EVehicleProfile::EV_SU7Ultra:             return Su7Ev;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return HuracanV10;
    }
}

// Evaluate acoustic power normalization gain G_pack = (1 + k * (N_eff - 1))^(-gamma).
// Strictly 1.0 when EffectiveCount <= 1.0 (exact single-rival parity).
FORCEINLINE float ComputePackPowerNormGain(float EffectiveCount)
{
    if (EffectiveCount <= 1.0f)
        return 1.0f;
    const float Denom = 1.0f + PackNormSlopeK * (EffectiveCount - 1.0f);
    return FMath::Max(FMath::Pow(Denom, -PackNormExponentGamma), PackNormMinGain);
}
}

// =============================================================================
// Audio 2.0 Wave 2.0-A Pillar III: Door-to-Door (< 6.0 m) Close Hero Rival
// Near-Field Low-End Pressure Coupling (60-180 Hz) & > 1.2 kHz ILD Head Shadow
// Strictly 0-cost bypassed when DistanceM >= 6.0 m!
// =============================================================================
namespace DoorToDoorAcoustics
{
inline constexpr float MaxDistM                = 6.0f;     // m, exact 0.0 bypass >= 6.0 m
inline constexpr float FullDistM               = 2.0f;     // m, full side-by-side proximity pressure
inline constexpr float SideBySideFrontDotMax   = 0.55f;    // |FrontDot| <= 0.55 full side-by-side
inline constexpr float SideBySideFrontDotFade  = 0.82f;    // smooth fade out for straight ahead/behind
inline constexpr float NearLowBandHz           = 92.0f;    // Hz, 60-160 Hz door-panel pressure resonance
inline constexpr float NearLowBandQ            = 1.15f;
inline constexpr float NearLowBoostMinDb       = 3.5f;     // dB (+3.5 dB at ~4.5 m side-by-side)
inline constexpr float NearLowBoostMaxDb       = 6.2f;     // dB (+6.2 dB at <= 2.0 m door-to-door)
inline constexpr float IldHeadShadowHz         = 1200.0f;  // Hz, > 1.2 kHz far-ear head-shadow attenuation
inline constexpr float IldMaxFarEarAtten       = 0.36f;    // up to ~3.9 dB HF attenuation on far ear at |Pan| = 1
inline constexpr float IldMinPanAbs            = 0.12f;    // center-panned cars have 0 ILD asymmetry
}

// =============================================================================
// Audio 2.0 Wave 2.0-A Pillar IV: Psychoacoustic 3-Band HDR Priority Sidechain
// Sub (< 180 Hz) / Mid (180-1200 Hz) / Presence (1.2-5.5 kHz) surgical ducking
// (1.5-3.0 dB, 60-160 ms) keeping Peak < 0.885 with zero wideband pumping.
// =============================================================================
namespace HdrPriorityAcoustics
{
inline constexpr float SubSplitHz              = 180.0f;   // Hz, Sub (< 180 Hz) / Mid crossover
inline constexpr float MidSplitHz              = 1200.0f;  // Hz, Mid (180-1200 Hz) / Presence crossover
inline constexpr float PresSplitHz             = 5500.0f;  // Hz, Presence (1.2-5.5 kHz) upper ceiling
inline constexpr float SubAttackSec            = 0.008f;   // s
inline constexpr float SubReleaseSec           = 0.148f;   // s (148 ms)
inline constexpr float MidAttackSec            = 0.006f;   // s
inline constexpr float MidReleaseSec           = 0.118f;   // s (118 ms)
inline constexpr float PresAttackSec           = 0.005f;   // s
inline constexpr float PresReleaseSec          = 0.076f;   // s (76 ms)

// Target max surgical bed ducking (1.5 - 3.0 dB) per band
inline constexpr float SubMaxDuckDb            = 2.8f;     // dB -> linear min ~0.724
inline constexpr float MidMaxDuckDb            = 2.4f;     // dB -> linear min ~0.759
inline constexpr float PresMaxDuckDb           = 2.6f;     // dB -> linear min ~0.741
inline constexpr float SubMaxCutFrac           = 0.276f;   // 1 - 10^(-2.8/20)
inline constexpr float MidMaxCutFrac           = 0.241f;   // 1 - 10^(-2.4/20)
inline constexpr float PresMaxCutFrac          = 0.259f;   // 1 - 10^(-2.6/20)

// Priority transient detection floors & spans (RMS-level)
inline constexpr float SubThreshFloor          = 0.018f;
inline constexpr float SubThreshSpan           = 0.145f;
inline constexpr float MidThreshFloor          = 0.018f;
inline constexpr float MidThreshSpan           = 0.140f;
inline constexpr float PresThreshFloor         = 0.016f;
inline constexpr float PresThreshSpan          = 0.135f;
inline constexpr float ActiveDuckEps           = 0.002f;

// Spatializer SI Constants (clears inline magic numbers in TourAudioSpatial.cpp)
namespace SpatialTuning
{
inline constexpr float MinSafeDistM            = 0.5f;
inline constexpr float PanMinDenomM            = 1.5f;
inline constexpr float MaxClosingMps           = 95.0f;
inline constexpr float RivalGt3Directivity     = 0.25f;
inline constexpr float RivalEvDirectivity      = 0.10f;
inline constexpr float FarPerspAtten           = 0.24f;
inline constexpr float HoodPerspAtten          = 0.25f;
inline constexpr float RivalPanSpread          = 0.90f;
inline constexpr float EventPanSpread          = 0.88f;
inline constexpr float Gt3AirFcBaseHz          = 14000.0f;
inline constexpr float Gt3AirFcMinHz           = 1600.0f;
inline constexpr float Gt3AirSlope             = 0.065f;
inline constexpr float Gt3AirRefDistM          = 4.0f;
inline constexpr float EvAirFcBaseHz           = 15000.0f;
inline constexpr float EvAirFcMinHz            = 2200.0f;
inline constexpr float EvAirNearSlope          = 0.024f;
inline constexpr float EvAirNearSpanM          = 41.0f;
inline constexpr float EvAirFarSlope           = 0.058f;
inline constexpr float EvAirFarRefM            = 45.0f;
inline constexpr float EventAirFcBaseHz        = 13000.0f;
inline constexpr float EventAirFcMinHz         = 1400.0f;
inline constexpr float HoodCapFcOpenHz         = 16000.0f;
inline constexpr float HoodCapFcClosedHz       = 6500.0f;
inline constexpr float AirFcMinClampHz         = 900.0f;
inline constexpr float MaxItdSec               = 0.00042f;
inline constexpr float RivalRevBase            = 0.18f;
inline constexpr float RivalRevSpan            = 0.42f;
inline constexpr float RivalRevMin             = 0.14f;
inline constexpr float RivalRevMax             = 0.60f;
inline constexpr float EventRevBase            = 0.12f;
inline constexpr float EventRevSpan            = 0.36f;
inline constexpr float EventRevMin             = 0.10f;
inline constexpr float EventRevMax             = 0.48f;
}
}

// Audio 2.0 Wave 2.0-A: Named Rival Synthesis Tuning Constants (clears >240 inline magic floats in TourAudioRivals.cpp).
namespace RivalSynthTuning
{
inline constexpr float DetuneTable[8]          = { 1.000f, 1.018f, 0.984f, 1.029f, 0.973f, 1.011f, 0.991f, 1.023f };
inline constexpr float TimbreTiltTable[8]      = { 0.00f,  0.09f, -0.08f,  0.12f, -0.11f,  0.06f, -0.05f,  0.08f };
inline constexpr float DefaultRpm              = 950.f;
inline constexpr float MinRpm                  = 900.f;
inline constexpr float DefaultMaxRpm           = 9200.f;
inline constexpr float MaxSpeedKph             = 380.f;
inline constexpr float RefSpeedKph             = 350.f;
inline constexpr float MovingKphScale          = 0.11f;
inline constexpr float DefaultDistM            = 100.f;
inline constexpr float FallbackDistM           = 120.f;
inline constexpr float MinDistM                = 0.5f;
inline constexpr float MaxClosingMps           = 95.f;
inline constexpr float EvMaxMotorRpm           = 32000.f;
inline constexpr float EvRefMotorRpm           = 27200.f;
inline constexpr float MaxPuddleMm             = 15.f;
inline constexpr float PuddleOnsetMm           = 1.5f;
inline constexpr float PuddleHystMm            = 1.1f;
inline constexpr float PuddleRiseDeltaMm       = 1.2f;
inline constexpr float PuddleDepthSpanMm       = 5.5f;
inline constexpr float PuddleMinSpeedKph       = 25.f;
inline constexpr float PuddleRefSpeedKph       = 180.f;
inline constexpr float StealFadeSec            = 0.003f;
inline constexpr float OneShotAttackSec        = 0.0015f;
inline constexpr float OneShotPitchMin         = 0.55f;
inline constexpr float OneShotPitchMax         = 1.90f;
inline constexpr float OneShotGainMin          = 0.002f;
inline constexpr float WetBase                 = 0.12f;
inline constexpr float WetFarSpan              = 0.28f;
inline constexpr float WetHoodAtten            = 0.50f;
inline constexpr float WetParityScale          = 0.90f;
inline constexpr float ZoneUnderpassBase       = 0.55f;
inline constexpr float ZoneConcreteBase        = 0.45f;
inline constexpr float ZoneGrandstandBase      = 0.36f;
inline constexpr float ZoneForestBase          = 0.24f;
inline constexpr float ZoneDefaultBase         = 0.30f;
inline constexpr float ZoneHoodScale           = 0.65f;
inline constexpr float ZoneDistFadeStartM      = 14.f;
inline constexpr float UnderpassSendScale      = 1.25f;
inline constexpr float TwoPoleAaThreshold      = 1.55f;
inline constexpr float FastLoopThreshold       = 1.35f;
inline constexpr float RivalScrubLo            = 0.06f;
inline constexpr float RivalScrubHi            = 0.65f;
inline constexpr float RivalSquealLo           = 0.26f;
inline constexpr float RivalSquealHi           = 0.95f;
inline constexpr float RivalScrubGain          = 0.35f;
inline constexpr float RivalSquealGain         = 0.72f;
inline constexpr float RivalTireStepBase       = 0.88f;
inline constexpr float RivalTireStepSpd        = 0.26f;
inline constexpr float RivalTireStepScrub      = 0.20f;
inline constexpr float RivalTireStepMin        = 0.75f;
inline constexpr float RivalTireStepMax        = 1.55f;
inline constexpr float RivalKerbBase           = 0.65f;
inline constexpr float RivalKerbSpd            = 0.40f;
inline constexpr float RivalKerbGain           = 0.85f;
inline constexpr float RivalKerbDivKph         = 54.f;
inline constexpr float RivalKerbStepMin        = 0.35f;
inline constexpr float RivalKerbStepMax        = 3.20f;
inline constexpr float SprayMinActive          = 0.02f;
inline constexpr float SprayWakeBase           = 0.55f;
inline constexpr float SprayWakeRear           = 0.65f;
inline constexpr float SpraySpeedCurveDenom    = 0.45f;
inline constexpr float SprayGainBase           = 0.28f;
inline constexpr float SprayGainSpan           = 0.95f;
inline constexpr float SprayMasterGain         = 0.62f;
inline constexpr float PuddleMasterGain        = 0.42f;
inline constexpr float SprayRetuneDeltaHz      = 35.f;
inline constexpr float RivalOffOverrunW        = 0.88f;
inline constexpr float RivalOffLoadW           = 0.28f;
inline constexpr float RivalOffRpmBase         = 1800.f;
inline constexpr float RivalOffRpmSpan         = 2000.f;
inline constexpr float RivalMechLpHz           = 220.f;
inline constexpr float RivalMechDurLockSec     = 0.010f;
inline constexpr float RivalMechDurClickSec    = 0.006f;
inline constexpr float RivalMechAtkSec         = 0.0006f;
inline constexpr float RivalMechAtkInv         = 1666.7f;
inline constexpr float RivalMechTailSec        = 0.0015f;
inline constexpr float RivalMechLoDecay        = 195.f;
inline constexpr float RivalMechHiDecay        = 340.f;
inline constexpr float RivalMechGainScale      = 0.42f;
inline constexpr float RivalPopRearBase        = 0.62f;
inline constexpr float RivalPopRearSpan        = 0.48f;
inline constexpr float RivalPopDistMaxM        = 65.f;
inline constexpr float RivalPopOverrunDistM    = 55.f;
inline constexpr float RivalFlutterBoostGate   = 0.42f;
inline constexpr float RivalFlutterCooldownSec = 0.42f;
inline constexpr float RivalUpBarkGain         = 0.38f;
inline constexpr float RivalDnBlipGain         = 0.56f;
inline constexpr float RivalFlat6IntakeScale   = 0.30f;
inline constexpr float RivalAmgIntakeScale     = 0.18f;
inline constexpr float RivalIntakeNoseBase     = 0.06f;
inline constexpr float RivalIntakeNoseSpan     = 0.54f;
inline constexpr float RivalTurboNoseBoost     = 1.55f;
inline constexpr float RivalTurboRearCut       = 0.25f;
inline constexpr float RivalTurboGainScale     = 0.95f;
inline constexpr float RivalGbMinKph           = 15.f;
inline constexpr float RivalGbRefKph           = 320.f;
inline constexpr float RivalMidCutScale        = 0.85f;
inline constexpr float RivalMidOverrunCut      = 0.24f;
inline constexpr float RivalMidNoseAtten       = 0.22f;
inline constexpr float RivalMidNoseWetScale    = 0.72f;
inline constexpr float RivalMidPitchMin        = 0.50f;
inline constexpr float RivalMidPitchMax        = 1.55f;
inline constexpr float RivalMidCoreNorm        = 0.36f;
inline constexpr float RivalEvLowStepBase      = 0.42f;
inline constexpr float RivalEvLowStepSpan      = 1.85f;
inline constexpr float RivalEvLowStepExp       = 0.75f;
inline constexpr float RivalEvLowStepMin       = 0.38f;
inline constexpr float RivalEvLowStepMax       = 2.45f;
inline constexpr float RivalEvHiStepBase       = 0.40f;
inline constexpr float RivalEvHiStepSpan       = 1.95f;
inline constexpr float RivalEvHiStepExp        = 0.85f;
inline constexpr float RivalEvHiStepMin        = 0.36f;
inline constexpr float RivalEvHiStepMax        = 2.50f;
inline constexpr float RivalEvRgStepBase       = 0.52f;
inline constexpr float RivalEvRgStepSpan       = 1.65f;
inline constexpr float RivalEvRgStepMin        = 0.42f;
inline constexpr float RivalEvRgStepMax        = 2.30f;
inline constexpr float RivalEvSpreadDepth      = 0.025f;
inline constexpr float RivalEvSpreadHz         = 43.f;
inline constexpr float WhooshSpeedRefMps       = 40.f;
inline constexpr float WhooshPanSpread         = 0.88f;
inline constexpr float WhooshBowShare          = 0.72f;
inline constexpr float WhooshBowFrontCut       = 0.55f;
inline constexpr float WhooshWakeScale         = 1.25f;
inline constexpr float WhooshBowBoost          = 2.8f;
inline constexpr float WhooshDriveScale        = 1.20f;
}

// =============================================================================
// Audio 3.0 Wave 3.0B Pillars 4-5: Lightweight Binaural Pinna Localization,
// Zero-Ray Geometric Occlusion, 12+ Car Distant Pack Field Bed & Rival Surface Cues
// (Pure constexpr POD, 0 heap alloc).
// =============================================================================
namespace BinauralPinnaAcoustics
{
inline constexpr float ActiveMaxDistM          = 48.0f;   // m, bypass pinna EQ in far field
inline constexpr float FadeStartDistM          = 34.0f;   // m
inline constexpr float RetuneDotThresh         = 0.045f;  // minimum |dFront| or |dElev| before retuning biquads
inline constexpr float FrontConchaHz           = 3450.0f; // Hz, front pinna/concha presence peak
inline constexpr float RearShadowShelfHz       = 3050.0f; // Hz, rear pinna shadow mid-presence dip
inline constexpr float FrontConchaGainDb       = 0.75f;   // dB subtle front presence (energy-neutral SNR for MultiCarPhase1!)
inline constexpr float RearShadowDipDb         = -4.4f;   // dB dip straight behind (-1)
inline constexpr float PinnaShelfQ             = 0.85f;
inline constexpr float HorizNotchHz            = 6500.0f; // Hz, primary pinna notch at horizontal rear
inline constexpr float RearNotchDipDb          = -7.8f;   // dB rear pinna notch depth (front vs back >= 4.0 dB RMSE!)
inline constexpr float FrontNotchLiftDb        = 0.45f;   // dB subtle front upper-pinna clarity
inline constexpr float ElevOverheadPeakHz      = 7600.0f; // Hz, overhead pinna peak (Suzuka overpass)
inline constexpr float ElevOverheadGainDb      = 6.0f;    // dB lift when ElevationDot -> +1
inline constexpr float ElevBelowNotchHz        = 5100.0f; // Hz, below-horizon pinna notch shift
inline constexpr float ElevBelowDipDb          = -4.5f;   // dB dip when ElevationDot -> -1
inline constexpr float PinnaNotchQ             = 1.15f;
inline constexpr float IldExtendedMaxDistM     = 18.0f;   // m, gentle far-ear head shadow out to 18 m on Hero rivals
inline constexpr float IldExtendedAtten        = 0.22f;   // gentle mid-range ILD scaling (door-to-door < 6 m stays stronger)
}

namespace GeometricOcclusionAcoustics
{
inline constexpr float ActiveEps               = 0.01f;
inline constexpr float DirectAttenMax          = 0.38f;   // direct path attenuation at Occlusion = 1.0
inline constexpr float ReverbAttenMax          = 0.14f;   // diffracted reverb tail stays mostly preserved
inline constexpr float AirFcOccludedMinScale   = 0.095f;  // pulls diffraction LPF down toward 680-1050 Hz (>= 8 dB >1.5 kHz)
inline constexpr float TwoPoleThresh           = 0.15f;   // engage -12 dB/oct 2-pole diffraction LPF cleanly
inline constexpr float MinDiffractionFcHz      = 680.0f;  // Hz, floor preventing unnatural total mute
}

namespace DistantPackBedAcoustics
{
inline constexpr float MaxDistM                = 250.0f;  // m, distant pack aggregation horizon
inline constexpr float FadeStartDistM          = 150.0f;  // m
inline constexpr float RefDistM                = 14.0f;   // m
inline constexpr float DistExponent            = 0.72f;
inline constexpr float EnvSmoothRateHz         = 18.0f;   // 1/s
inline constexpr float ActiveEps               = 0.0015f;
inline constexpr float MasterGain              = 0.56f;   // balanced distant pack weight (>= +1.5 dB on 12-car launch, zero Hero mud)
inline constexpr float RevSendScale            = 0.36f;   // distant pack feeds valley/venue ambience cleanly
inline constexpr float WetSprayGain            = 0.22f;
inline constexpr float AirLpMinHz              = 1050.0f;
inline constexpr float AirLpMaxHz              = 2600.0f;
inline constexpr float BodyBpHz                = 340.0f;
inline constexpr float BodyBpQ                 = 0.85f;
inline constexpr float SnarlBpHz               = 1380.0f;
inline constexpr float SnarlBpQ                = 0.90f;
inline constexpr float SprayBpHz               = 2250.0f;
inline constexpr float SprayBpQ                = 0.80f;
}

namespace RivalSurfaceAcoustics
{
inline constexpr float MaxDistM                = 45.0f;   // m, strict 0-cost bypass >= 45 m
inline constexpr float FadeStartDistM          = 26.0f;   // m
inline constexpr float ActiveEps               = 0.015f;
inline constexpr float BrakeSquealBaseHz       = 3650.0f; // Hz, cast-iron GT3 rival brake squeal
inline constexpr float BrakeSquealSpanHz       = 1450.0f; // Hz
inline constexpr float BrakeSquealQ            = 5.2f;
inline constexpr float BrakeSquealGain         = 0.24f;
inline constexpr float LockupHowlBaseHz        = 820.0f;  // Hz, rival braking lockup howl
inline constexpr float LockupHowlSpanHz        = 460.0f;  // Hz
inline constexpr float LockupHowlQ             = 2.6f;
inline constexpr float LockupHowlGain          = 0.34f;
inline constexpr float OffTrackSprayHz         = 2650.0f; // Hz, rival gravel/grass debris spray
inline constexpr float OffTrackSprayQ          = 0.72f;
inline constexpr float OffTrackSprayGain       = 0.40f;
}
}
