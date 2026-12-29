#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
// =============================================================================
// Audio 1.3 Pillar 4: Impact One-Shots, Prop Collisions, 4-Channel Continuous
// Scrape Pool & FIA Race Signal Cues (Pure constexpr POD, 0 heap alloc).
// Consolidates inline material literals from TourAudioVoices.cpp.
// =============================================================================
namespace ImpactAcoustics
{
// [Real/Acoustic] Common pool safety floors & envelope constants.
inline constexpr float MinSampleRateHz          = 8000.0f;  // Hz
inline constexpr float OneShotAttackSec         = 0.0015f;  // s, 1.5 ms C1 raised-cosine onset
inline constexpr float HybridWavAttackSec       = 0.0010f;  // s, 1.0 ms C1 onset
inline constexpr float ImpactTailFadeSec        = 0.018f;   // s
inline constexpr float ImpactSoftCeilKnee       = 0.78f;
inline constexpr float EgoHoodOneShotAtten      = 0.18f;
inline constexpr float ImpactMinIntensity       = 0.01f;
inline constexpr float ImpactBaseGainFloor      = 0.22f;
inline constexpr float ImpactBaseGainSpan       = 0.78f;
inline constexpr float ImpactSeverityExp        = 0.85f;
inline constexpr float ImpactPriorityBase       = 0.70f;
inline constexpr float ImpactPrioritySpan       = 0.55f;
inline constexpr float ImpactRevScale           = 1.45f;
inline constexpr float ImpactRevMin             = 0.14f;
inline constexpr float ImpactRevMax             = 0.72f;
inline constexpr float ImpactWavPitchBase       = 0.94f;
inline constexpr float ImpactWavPitchIntSpan    = 0.12f;
inline constexpr float ImpactWavPitchJitter     = 0.04f;
inline constexpr float ImpactWavPitchMin        = 0.88f;
inline constexpr float ImpactWavPitchMax        = 1.15f;
inline constexpr float ImpactWavMassPitchHi     = 0.92f;
inline constexpr float ImpactSubVelBase         = 0.44f;
inline constexpr float ImpactSubVelSpan         = 0.56f;
inline constexpr float ImpactProcSupportWav     = 0.48f;
inline constexpr float ImpactFreqSweepRate      = 28.0f;    // 1/s
inline constexpr float ImpactBounceDecayRate    = 18.0f;    // 1/s
inline constexpr float ImpactBounceAttackSec    = 0.004f;   // s
inline constexpr float ImpactBouncePhaseScale   = 0.85f;
inline constexpr float ImpactCrunchGain         = 1.80f;
inline constexpr float ImpactScrapeGain         = 1.40f;
inline constexpr float ImpactScrapeAttackSec    = 0.008f;   // s
inline constexpr float ImpactRing1Weight        = 0.62f;
inline constexpr float ImpactRing2Weight        = 0.38f;

// Per-material impact synthesis descriptor (TyreBarrier, ConcreteWall, HardBarrier, CarToCar).
struct FImpactMaterialSpec
{
    float DurLightSec      = 0.35f;
    float DurHeavySec      = 0.39f;
    float SubFreq0RefHz    = 100.0f;
    float SubFreq0MinHz    = 62.0f;
    float SubFreq0MaxHz    = 128.0f;
    float SubFreq1RefHz    = 36.0f;
    float SubFreq1HeavyMul = 0.85f;
    float SubFreq1MinHz    = 26.0f;
    float SubFreq1MaxHz    = 46.0f;
    float SubDecayRef      = 12.5f;
    float SubDecayMin      = 8.8f;
    float SubDecayMax      = 17.0f;
    float SubMixWav        = 0.50f;
    float SubMixProc       = 0.72f;
    float NoiseMix         = 0.58f;
    float NoiseDecay       = 24.0f;
    float RingFreq1Hz      = 0.0f;
    float RingFreq2Hz      = 0.0f;
    float RingDecay        = 12.0f;
    float RingMixWav       = 0.0f;
    float RingMixProc      = 0.0f;
    float RingIntBase      = 0.55f;
    float ScrapeMix        = 0.24f;
    float ScrapeDecay      = 9.5f;
    float BounceDelaySec   = 0.0f;
    float BounceMix        = 0.0f;
    float CrunchHz         = 880.0f;
    float CrunchQ          = 1.4f;
    float ScrapeHz         = 1850.0f;
    float ScrapeQ          = 1.6f;
};

inline constexpr FImpactMaterialSpec GetImpactMaterialSpec(TourSound::EImpactMaterial Mat)
{
    constexpr FImpactMaterialSpec TyreSpec = {
        0.35f, 0.39f,  84.0f, 62.0f,  92.0f, 32.0f, 0.86f, 26.0f, 36.0f,
        11.0f,  8.8f, 13.0f, 0.56f, 0.72f, 0.28f, 19.0f,
         0.0f,  0.0f, 10.0f, 0.00f, 0.00f, 0.50f,
        0.06f, 10.0f, 0.062f, 0.28f, 180.0f, 1.1f,  320.0f, 1.2f
    };
    constexpr FImpactMaterialSpec ConcreteSpec = {
        0.33f, 0.38f,  98.0f, 74.0f, 108.0f, 36.0f, 0.85f, 30.0f, 40.0f,
        15.0f, 11.5f, 17.0f, 0.50f, 0.70f, 0.58f, 25.0f,
         0.0f,  0.0f, 10.0f, 0.00f, 0.00f, 0.50f,
        0.24f,  9.5f, 0.000f, 0.00f, 620.0f, 1.2f, 1150.0f, 1.4f
    };
    constexpr FImpactMaterialSpec ArmcoSpec = {
        0.36f, 0.40f, 118.0f, 88.0f, 128.0f, 42.0f, 0.84f, 34.0f, 46.0f,
        14.0f, 10.8f, 16.0f, 0.34f, 0.62f, 0.64f, 22.0f,
        510.0f, 1580.0f, 9.5f, 0.24f, 0.38f, 0.55f,
        0.42f,  7.0f, 0.000f, 0.00f, 1480.0f, 1.5f, 2650.0f, 1.7f
    };
    constexpr FImpactMaterialSpec CarSpec = {
        0.34f, 0.39f, 115.0f, 80.0f, 125.0f, 40.0f, 0.85f, 30.0f, 44.0f,
        12.5f,  9.5f, 15.0f, 0.50f, 0.72f, 0.62f, 24.0f,
        680.0f, 1520.0f, 22.0f, 0.09f, 0.20f, 0.50f,
        0.38f,  8.5f, 0.000f, 0.00f, 880.0f, 1.4f, 1850.0f, 1.6f
    };
    switch (Mat)
    {
    case TourSound::EImpactMaterial::TyreBarrier:  return TyreSpec;
    case TourSound::EImpactMaterial::ConcreteWall: return ConcreteSpec;
    case TourSound::EImpactMaterial::HardBarrier:  return ArmcoSpec;
    case TourSound::EImpactMaterial::CarToCar:
    default:                                       return CarSpec;
    }
}

// Prop impact constants (Cone & MarkerBoard).
inline constexpr float PropGainBase             = 0.18f;
inline constexpr float PropGainSpan             = 0.46f;
inline constexpr float PropGainExp              = 0.75f;
inline constexpr float PropPriorityBase         = 0.35f;
inline constexpr float PropPrioritySpan         = 0.30f;
inline constexpr float PropRevScale             = 1.15f;
inline constexpr float PropRevMin               = 0.10f;
inline constexpr float PropRevMax               = 0.55f;
inline constexpr float PropWavGain              = 1.15f;
inline constexpr float PropProcSupportWav       = 0.32f;
inline constexpr float PropBoardDurSec          = 0.18f;
inline constexpr float PropBoardSub0Hz          = 290.0f;
inline constexpr float PropBoardSub1Hz          = 155.0f;
inline constexpr float PropBoardSubDecay        = 32.0f;
inline constexpr float PropBoardSubMix          = 0.22f;
inline constexpr float PropBoardNoiseMix        = 0.85f;
inline constexpr float PropBoardNoiseDecay      = 34.0f;
inline constexpr float PropBoardCrunchHz        = 1350.0f;
inline constexpr float PropBoardCrunchQ         = 1.2f;
inline constexpr float PropConeDurSec           = 0.22f;
inline constexpr float PropConeSub0Hz           = 215.0f;
inline constexpr float PropConeSub1Hz           = 120.0f;
inline constexpr float PropConeSubDecay         = 24.0f;
inline constexpr float PropConeSubMix           = 0.30f;
inline constexpr float PropConeNoiseMix         = 0.55f;
inline constexpr float PropConeNoiseDecay       = 26.0f;
inline constexpr float PropConeBounceDelaySec   = 0.058f;
inline constexpr float PropConeBounceMix        = 0.22f;
inline constexpr float PropConeCrunchHz         = 620.0f;
inline constexpr float PropConeCrunchQ          = 1.4f;

// 4-Channel Continuous Scrape Pool constants.
inline constexpr float ScrapeAttackTauSec       = 0.014f;   // s
inline constexpr float ScrapeReleaseTauSec      = 0.048f;   // s
inline constexpr float FloorSkidAttackTauSec    = 0.020f;   // s
inline constexpr float FloorSkidReleaseTauSec   = 0.055f;   // s
inline constexpr float ScrapeMaxSpeedMps        = 110.0f;   // m/s
inline constexpr float ScrapeSilenceEnvFloor    = 0.0008f;
inline constexpr float ScrapeSpeedBoostBase     = 0.38f;
inline constexpr float ScrapeSpeedBoostSpan     = 0.62f;
inline constexpr float ScrapeSpeedRefMps        = 45.0f;    // m/s
inline constexpr float FloorSkidBaseScale       = 0.52f;
inline constexpr float WallScrapeBaseScale      = 0.50f;
inline constexpr float FloorSkidRevScale        = 0.22f;
inline constexpr float WallScrapeRevScale       = 0.30f;
inline constexpr float FloorPitchBase           = 0.82f;
inline constexpr float FloorPitchSpan           = 0.58f;
inline constexpr float FloorPitchSpeedRefMps    = 65.0f;
inline constexpr float FloorPitchMin            = 0.78f;
inline constexpr float FloorPitchMax            = 1.42f;
inline constexpr float WallPitchBase            = 0.76f;
inline constexpr float WallPitchSpan            = 0.52f;
inline constexpr float WallPitchSpeedRefMps     = 55.0f;
inline constexpr float WallPitchMin             = 0.72f;
inline constexpr float WallPitchMax             = 1.35f;
inline constexpr float ScrapeGrainBaseHz        = 12.0f;    // Hz
inline constexpr float ScrapeGrainSpeedSlope    = 0.22f;    // Hz/(m/s)
inline constexpr float ScrapeProcBlendWithWav   = 0.22f;
inline constexpr float ScrapePrimaryGain        = 1.25f;
inline constexpr float ScrapeGritGain           = 0.75f;
inline constexpr float ScrapeWavGain            = 1.65f;
inline constexpr float ScrapeRightWallDetune    = 1.035f;
inline constexpr float ScrapeInitPrimaryHz[4]   = { 1950.0f, 2020.0f, 1320.0f, 2650.0f };
inline constexpr float ScrapeInitGritHz[4]      = { 3600.0f, 3750.0f, 2450.0f, 4850.0f };
inline constexpr double ScrapeInitLoopPos[4]    = { 0.0, 14713.0, 27917.0, 7331.0 };

struct FScrapeMaterialFilterSpec
{
    float PrimaryHz = 2050.0f;
    float PrimaryQ  = 2.4f;
    float GritHz    = 3900.0f;
    float GritQ     = 2.0f;
    float BrightMul = 1.0f;
};

inline constexpr FScrapeMaterialFilterSpec GetScrapeMaterialFilter(bool bFloorSkid, TourSound::EImpactMaterial Mat)
{
    if (bFloorSkid)
    {
        return (Mat == TourSound::EImpactMaterial::ConcreteWall)
            ? FScrapeMaterialFilterSpec{ 1100.0f, 1.8f, 2100.0f, 1.6f, 0.42f }
            : FScrapeMaterialFilterSpec{ 2650.0f, 2.2f, 4850.0f, 1.8f, 1.00f };
    }
    switch (Mat)
    {
    case TourSound::EImpactMaterial::TyreBarrier:  return {  260.0f, 1.3f,  680.0f, 1.8f, 0.12f };
    case TourSound::EImpactMaterial::ConcreteWall: return {  920.0f, 1.5f, 1850.0f, 1.6f, 0.42f };
    case TourSound::EImpactMaterial::CarToCar:     return { 1320.0f, 2.0f, 2550.0f, 1.8f, 1.00f };
    case TourSound::EImpactMaterial::HardBarrier:
    default:                                       return { 2050.0f, 2.4f, 3900.0f, 2.0f, 1.00f };
    }
}

// [Real/Acoustic] FIA standing-start red-light / lights-out & broadcast chime note constants (Hz / s).
inline constexpr float RedLightAttackSec        = 0.003f;
inline constexpr float RedLightHoldSec          = 0.110f;
inline constexpr float RedLightReleaseSec       = 0.035f;
inline constexpr float RedLightBaseHz           = 660.0f;   // [Real/Acoustic] E5 FIA tone
inline constexpr float RedLightHarmHz           = 1320.0f;  // [Real/Acoustic] E6 2nd harmonic
inline constexpr float RedLightBaseW            = 0.82f;
inline constexpr float RedLightHarmW            = 0.18f;
inline constexpr float RedLightAmp              = 0.36f;

inline constexpr float LightsOutAttackSec       = 0.003f;
inline constexpr float LightsOutHoldSec         = 0.320f;
inline constexpr float LightsOutReleaseSec      = 0.110f;
inline constexpr float LightsOutBaseHz          = 1320.0f;  // [Real/Acoustic] E6 FIA go tone
inline constexpr float LightsOutHarmHz          = 1980.0f;  // [Real/Acoustic] B6 fifth harmonic
inline constexpr float LightsOutBaseW           = 0.76f;
inline constexpr float LightsOutHarmW           = 0.24f;
inline constexpr float LightsOutAmp             = 0.40f;

inline constexpr float NoteE5Hz                 = 659.25f;  // [Real/Acoustic] equal-temperament E5
inline constexpr float NoteA5Hz                 = 880.00f;  // [Real/Acoustic] A5
inline constexpr float NoteB5Hz                 = 987.77f;  // [Real/Acoustic] B5
inline constexpr float NoteE6Hz                 = 1318.51f; // [Real/Acoustic] E6
inline constexpr float ChordNoteAttackSec       = 0.005f;
inline constexpr float ChordNoteReleaseFrac     = 0.58f;
inline constexpr float ChordFundWeight          = 0.80f;
inline constexpr float ChordHarmWeight          = 0.20f;
}
}
