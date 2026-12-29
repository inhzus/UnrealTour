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
inline constexpr float PackNormSlopeK           = 0.42f;  // dimensionless, density coupling factor (preserves 2-car incoherent sum >= 1.22x)
inline constexpr float PackNormExponentGamma    = 0.48f;  // dimensionless, acoustic power root (~1/sqrt(N_eff))
inline constexpr float PackNormMinGain          = 0.52f;  // dimensionless, floor preventing over-attenuation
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
inline constexpr float RivalNoseLpClosedHz      = 1350.0f; // Hz
inline constexpr float RivalNoseAttenMax        = 0.34f;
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
inline constexpr float WhooshMasterGain         = 0.95f;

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

// Bus Limiter & Mud-Carve Baseline Parameters
inline constexpr float RivalLimiterAttackMs     = 3.0f;
inline constexpr float RivalLimiterReleaseMs    = 140.0f;
inline constexpr float RivalLimiterThreshold    = 0.62f;
inline constexpr float RivalLimiterHeadroom     = 0.38f;
inline constexpr float MasterLimiterAttackMs    = 3.0f;
inline constexpr float MasterLimiterReleaseMs   = 160.0f;
inline constexpr float MasterLimiterThreshold   = 0.62f;
inline constexpr float MasterLimiterHeadroom    = 0.38f;
inline constexpr float MasterVehicleBusGain     = 0.66f;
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
}
