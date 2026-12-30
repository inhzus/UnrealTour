#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
// =============================================================================
// Audio 1.3 Pillar 3 & Pillar 4: Rain v2.1 Cabin Acoustics, Windshield Impact
// Physics, Wheel-Arch Carbon Water Drum & Distant Thunder Spatial Routing.
// Pure constexpr POD header (0 heap alloc, SI units with [Real/Acoustic] tags).
// =============================================================================
namespace RainAcoustics
{
// [Real/Acoustic] Standard reference sample rate & numerical guards.
inline constexpr float RainBypassEpsilon         = 1.0e-4f;
inline constexpr float SlotActiveEpsilon         = 1.0e-5f;
inline constexpr float CabinActiveEpsilon        = 0.01f;
inline constexpr float FilterActiveEpsilon       = 1.0e-4f;
inline constexpr float MaxSpeedKph               = 380.0f;  // km/h
inline constexpr float RefSpeedKph               = 350.0f;  // km/h
inline constexpr float MaxWindSpeedMps           = 30.0f;   // m/s
inline constexpr float WindNormRefMps            = 24.0f;   // m/s
inline constexpr float KphToMps                  = 1.0f / 3.6f; // [Real/Acoustic] SI conversion

// Smoothing time constants (seconds).
inline constexpr float RainSmoothTauSec          = 0.060f;  // s
inline constexpr float ListenerOcclTauSec        = 0.022f;  // s (>98% settled within 100 ms under bridge)
inline constexpr float EgoOcclTauSec             = 0.010f;  // s (mutes cabin drops within 35 ms)
inline constexpr float WindSmoothTauSec          = 0.120f;  // s
inline constexpr float DraftSprayTauSec          = 0.055f;  // s
inline constexpr float WindGustTauSec            = 0.080f;  // s

// [Real/Acoustic] Rain bed intensity curve, high-speed fatigue shelf & bridge occlusion.
inline constexpr float RainIntensityExponent     = 0.85f;
inline constexpr float HighSpeedDuckStartKph     = 180.0f;  // km/h
inline constexpr float HighSpeedDuckFullKph      = 320.0f;  // km/h
inline constexpr float HighSpeedDuckMinGain      = 0.595f;  // -4.5 dB at 320 km/h
inline constexpr float FatigueShelfCutoffHz      = 6500.0f; // Hz, >6.5 kHz broadband fatigue control
inline constexpr float FatigueShelfMaxDepth      = 0.58f;
inline constexpr float ListenerOcclLogScale      = -0.80f;  // 10^(-16/20) = 0.1585 (-16 dB sheltered)

// [Real/Acoustic] Paul Kellet 3-state pink-noise filter coefficients (48 kHz reference).
inline constexpr float PinkPole0                 = 0.99765f;
inline constexpr float PinkGain0                 = 0.0990460f;
inline constexpr float PinkPole1                 = 0.96300f;
inline constexpr float PinkGain1                 = 0.2965164f;
inline constexpr float PinkPole2                 = 0.57000f;
inline constexpr float PinkGain2                 = 1.0526913f;
inline constexpr float PinkWhiteDirectGain       = 0.1848f;
inline constexpr float PinkOutputScale           = 0.14f;

// Rain bed perspective filter frequencies (Hz) & mix weights.
inline constexpr float BedHpLightHz              = 420.0f;  // Hz
inline constexpr float BedHpHeavyHz              = 175.0f;  // Hz
inline constexpr float MistHpLightHz             = 2350.0f; // Hz
inline constexpr float MistHpHeavyHz             = 1700.0f; // Hz
inline constexpr float OpenLpLightHz             = 8600.0f; // Hz
inline constexpr float OpenLpHeavyHz             = 9600.0f; // Hz
inline constexpr float CabinLpGt3Hz              = 2750.0f; // Hz
inline constexpr float CabinLpEvHz               = 2350.0f; // Hz
inline constexpr float BridgeOcclLpHz            = 1100.0f; // Hz
inline constexpr float MistWhiteScale            = 0.26f;
inline constexpr float BodyMixOpen               = 0.40f;
inline constexpr float BodyMixCabin              = 0.88f;
inline constexpr float MistMixOpen               = 1.18f;
inline constexpr float MistMixCabin              = 0.16f;
inline constexpr float MistOcclAtten             = 0.78f;
inline constexpr float BedFarScale               = 1.12f;
inline constexpr float BedCabinScale             = 0.78f;
inline constexpr float BedMasterGain             = 0.44f;

// Organic wind-sway modulation (coupled to RainWindSpeedMps + Rain v2.1 WindGustAlpha).
inline constexpr float GustBaseHz                = 0.45f;   // Hz
inline constexpr float GustWindHzSpan            = 0.35f;   // Hz
inline constexpr float GustSwayBaseL             = 0.35f;
inline constexpr float GustSwayWindL             = 0.90f;
inline constexpr float GustSwayClampL            = 0.14f;
inline constexpr float GustSwayBaseR             = 0.28f;
inline constexpr float GustSwayWindR             = 0.72f;
inline constexpr float GustSwayClampR            = 0.12f;
inline constexpr float WindGustBedBoost          = 0.22f;   // Rain v2.1 WindGustAlpha dynamic bed swell

// [Real/Acoustic] Windshield normal-velocity impact law (theta_ws = 30 deg, v_fall = 10.5 m/s):
//   v_n(v_car) = v_fall * cos(30 deg) + v_car * sin(30 deg)
//   At 0 km/h: v_n = 9.09 m/s; at 250 km/h (69.4 m/s): v_n = 43.8 m/s (~4.82x).
inline constexpr float RainTerminalFallMps       = 10.5f;   // [Real/Acoustic] m/s, heavy raindrop terminal velocity
inline constexpr float WindshieldCosTheta        = 0.8660254f; // [Real/Acoustic] cos(30 deg)
inline constexpr float WindshieldSinTheta        = 0.5000000f; // [Real/Acoustic] sin(30 deg)
inline constexpr float NormalVelRefMps           = 9.093267f;  // [Real/Acoustic] v_n(0) = 10.5 * cos(30 deg)
inline constexpr float NormalVelHighMps          = 44.0f;      // m/s (~250 km/h)
inline constexpr float DropPitchSpeedMaxBoost    = 0.52f;      // +52% smooth modal pitch rise from 0 -> 250 km/h
inline constexpr float DropRoofBiasLowSpeed      = 1.15f;      // stronger carbon roof thump at standstill/grid
inline constexpr float DropRoofBiasHighSpeed     = 0.42f;      // shifts forward onto windshield glass at high speed

// Hood/Cockpit 4-slot per-side Poisson raindrop oscillator parameters.
inline constexpr float DropGt3BaseHz             = 1500.0f; // Hz
inline constexpr float DropGt3SpanHz             = 1650.0f; // Hz
inline constexpr float DropEvBaseHz              = 1400.0f; // Hz
inline constexpr float DropEvSpanHz              = 850.0f;  // Hz
inline constexpr float DropMaxModalHz            = 4850.0f; // Hz, upper cap preserving non-fatiguing timbre
inline constexpr float DropGt3TauMinSec          = 0.0018f; // s
inline constexpr float DropGt3TauSpanSec         = 0.0024f; // s
inline constexpr float DropEvTauMinSec           = 0.0014f; // s
inline constexpr float DropEvTauSpanSec          = 0.0016f; // s
inline constexpr float DropAmpBase               = 0.048f;
inline constexpr float DropAmpSpan               = 0.082f;
inline constexpr float DropAmpRainBase           = 0.62f;
inline constexpr float DropAmpRainSpan           = 0.38f;
inline constexpr float DropClickGt3Scale         = 0.85f;
inline constexpr float DropClickEvScale          = 0.55f;
inline constexpr float DropClickDecayTauSec      = 0.00045f;// s
inline constexpr float DropHeavyChanceGt3        = 0.48f;
inline constexpr float DropHeavyChanceEv         = 0.25f;
inline constexpr float DropBodyGt3BaseHz         = 235.0f;  // Hz, GT3 carbon roof panel resonance
inline constexpr float DropBodyGt3SpanHz         = 55.0f;   // Hz
inline constexpr float DropBodyEvBaseHz          = 190.0f;  // Hz, insulated EV roof
inline constexpr float DropBodyEvSpanHz          = 45.0f;   // Hz
inline constexpr float DropBodyGt3TauSec         = 0.0075f; // s
inline constexpr float DropBodyEvTauSec          = 0.0045f; // s
inline constexpr float DropBodyGt3Gain           = 0.62f;
inline constexpr float DropBodyEvGain            = 0.26f;
inline constexpr float DropRateBasePerSec        = 8.0f;    // drops/s
inline constexpr float DropRateRainSpanPerSec    = 77.0f;   // drops/s
inline constexpr float DropRateSpeedCoeff        = 0.55f;   // swept-volume speed density growth
inline constexpr float DropRateWindCoeff         = 0.018f;  // 1/(m/s)
inline constexpr float DropRateDraftBoost        = 1.15f;   // Rain v2.1 DraftSprayExposure windshield surge
inline constexpr float DropSideProbMax           = 0.62f;
inline constexpr float DropHighSpeedAtten        = 0.76f;
inline constexpr float DropStereoDirect          = 0.88f;
inline constexpr float DropStereoCross           = 0.24f;

// A-pillar / side-window high-speed rainflow slip layer (Hood only, bypassed < 60 km/h).
inline constexpr float APillarFlowMinKph         = 60.0f;   // km/h
inline constexpr float APillarFlowFullKph        = 240.0f;  // km/h
inline constexpr float APillarHpHz               = 2400.0f; // Hz
inline constexpr float APillarLpHz               = 5800.0f; // Hz (strictly below 6.5 kHz fatigue knee)
inline constexpr float APillarBaseGain           = 0.055f;
inline constexpr float APillarDraftBoost         = 0.115f;  // Rain v2.1 DraftSprayExposure windshield mist surge

// Underpass portal edge rain-curtain bleed (850 Hz LPF) & 120 ms bridge-exit initial burst.
inline constexpr float PortalBleedLpHz           = 850.0f;  // Hz
inline constexpr float PortalBleedGain           = 0.095f;
inline constexpr float BridgeExitOcclThreshold   = 0.45f;   // triggers exit burst when EgoOccl drops from sheltered -> exposed
inline constexpr float BridgeExitBurstDurSec     = 0.120f;  // s, 120 ms initial burst upon exiting bridge soffit
inline constexpr float BridgeExitRateBoost       = 2.60f;   // temporary drop-rate multiplier during 120 ms burst
inline constexpr float BridgeExitGainBoost       = 1.28f;

// Hood/Cockpit Underbody Carbon-Floor (160-320 Hz) & Wheel-Arch Water Drum (280-950 Hz).
// Strictly bypassed in Chase/TV and on dry track (0.000 ms overhead).
inline constexpr float ArchDrumMinKph            = 18.0f;   // km/h
inline constexpr float ArchDrumRefKph            = 220.0f;  // km/h
inline constexpr float ArchDrumWaterRefMm        = 5.0f;    // mm standing water full-scale reference
inline constexpr float ArchDrumWetFloorWeight    = 0.18f;   // damp-track wheel spray contribution even at 0 mm depth
inline constexpr float ArchDrumSmoothHz          = 28.0f;   // 1/s
inline constexpr float ArchDrumBpHzL             = 490.0f;  // Hz, left wheel-arch cavity impact (280-950 Hz)
inline constexpr float ArchDrumBpHzR             = 545.0f;  // Hz, right wheel-arch cavity impact (detuned for width)
inline constexpr float ArchDrumBpQ               = 1.05f;
inline constexpr float FloorDrumBpHzL            = 225.0f;  // Hz, carbon floor pan water slap (160-320 Hz)
inline constexpr float FloorDrumBpHzR            = 248.0f;  // Hz
inline constexpr float FloorDrumBpQ              = 1.25f;
inline constexpr float ArchDrumGrainLpHz         = 44.0f;   // Hz, stochastic water-globule impact modulation
inline constexpr float ArchDrumGt3Gain           = 0.56f;   // stripped GT3 carbon tub/wheel-arch conduction
inline constexpr float ArchDrumEvGain            = 0.24f;   // insulated SU7 wheelwell liners

// Distant rolling thunder (with 180-520 Hz initial cloud crackle & AmbienceReverbBus delay-ring send).
inline constexpr float ThunderMinIntensity       = 0.02f;
inline constexpr float ThunderMinRain            = 0.10f;
inline constexpr float ThunderDurBaseSec         = 3.2f;    // s
inline constexpr float ThunderDurSpanSec         = 1.6f;    // s
inline constexpr float ThunderSubLpHz            = 82.0f;   // Hz
inline constexpr float ThunderMidLpHz            = 260.0f;  // Hz
inline constexpr float ThunderCrackLoHz          = 180.0f;  // Hz
inline constexpr float ThunderCrackHiHz          = 520.0f;  // Hz
inline constexpr float ThunderCrackDecaySec      = 0.55f;   // s
inline constexpr float ThunderCrackGain          = 0.65f;
inline constexpr float ThunderModLpHz            = 2.8f;    // Hz
inline constexpr float ThunderOcclAtten          = 0.58f;
inline constexpr float ThunderCabinAtten         = 0.78f;
inline constexpr float ThunderMasterGain         = 0.24f;
inline constexpr float ThunderAttackFrac         = 0.09f;
inline constexpr float ThunderDecayExp           = 1.75f;
inline constexpr float ThunderRollBase           = 0.45f;
inline constexpr float ThunderRollSpan           = 1.15f;
inline constexpr float ThunderSubWeight          = 3.80f;
inline constexpr float ThunderMidWeight          = 0.75f;
inline constexpr float ThunderPanBase            = 0.45f;
inline constexpr float ThunderPanSpan            = 0.55f;
inline constexpr float ThunderReverbSendBase     = 0.52f;   // sent into 16384-sample AmbienceReverbBus ring
inline constexpr float ThunderReverbUnderpassAdd = 0.28f;
inline constexpr float ThunderReverbForestAdd    = 0.14f;
}

// =============================================================================
// Audio 4.0 Wave 4.0C: Compact 4-Circuit Stereo Venue Ambience Stem Modulation.
// Pure constexpr POD constants (0 heap alloc, zero-cost bypass on Generic).
// =============================================================================
namespace CircuitAmbienceAcoustics
{
inline constexpr float NominalSampleRateHz       = 48000.0f; // Hz
inline constexpr float BypassEpsilon             = 1.0e-5f;
inline constexpr float GainSmoothRateHz          = 12.0f;    // 1/s smooth envelope tracking

// Speed & perspective staging (clear on grid hold / TV / Far chase; recedes cleanly at high Close speed)
inline constexpr float GridFadeStartKph          = 12.0f;    // km/h
inline constexpr float GridFadeEndKph            = 55.0f;    // km/h
inline constexpr float GridHoldBaseGain          = 0.30f;    // ~ -28.5 dBFS on open exterior/TV grid hold
inline constexpr float DriveAirFloorGain         = 0.008f;   // subtle exterior floor at speed (preserves FDN late-tail tests)
inline constexpr float TvBroadcastGain           = 0.27f;    // clear trackside venue air on TV broadcast mics
inline constexpr float FarChaseGain              = 0.19f;    // open valley/venue ambience on Far exterior chase

// Grandstand crowd, pack proximity & weather/rain dynamic modulation
inline constexpr float GrandstandCrowdGain       = 0.22f;    // natural venue grandstand crowd lift (-31 dBFS @ 0.85 excite)
inline constexpr float PackProximityGain         = 0.11f;    // nearby pack airflow & crowd presence
inline constexpr float PackNearRefDistM          = 48.0f;    // m, rival pack proximity full-scale distance
inline constexpr float RainWeatherGain           = 0.14f;    // weather/rain foliage & wind swell
inline constexpr float WindWeatherGain           = 0.11f;    // ambient storm wind swell (ref 15 m/s)
inline constexpr float WindWeatherRefMps         = 15.0f;    // m/s
inline constexpr float GustModDepth              = 0.35f;    // Rain v2.1 WindGustAlpha swell coupling
inline constexpr float BridgeShelterAtten        = 0.55f;    // underpass shelter attenuation on outdoor venue stem

// Cabin enclosure muffling (PerspectiveWeights.Enclosure: 0.0 = open TV/Close/Far/Roof/Bumper, 1.0 = Onboard cabin)
inline constexpr float CabinEnclosureAttenScale  = 0.28f;    // -11.1 dB inside Onboard cabin vs open air
inline constexpr float OpenAirLpHz               = 9200.0f;  // Hz, transparent open-air passband
inline constexpr float CabinEnclosureLpHz        = 780.0f;   // Hz, muffled carbon/windscreen cabin isolation
inline constexpr float RainToneDarkenLpHz        = 3400.0f;  // Hz, gentle HF darkening under heavy rain
inline constexpr float MaxStemGain               = 0.56f;    // strict ceiling preventing bus crowding
}
}
