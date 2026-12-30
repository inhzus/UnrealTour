#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioDsp.h"
#include "TourAudioPackProfile.h"

namespace TourAudio
{
// =============================================================================
// Audio 2.0 Wave 2.0-A + Audio 3.0 Wave 3.0A Pillar 2:
// Zero-Heap-Allocation 8x8 SIMD Hadamard FDN Track Spatial Engine + 4-Circuit
// Venue Acoustic Geometry + Continuous Multi-Zone Weights + Suzuka Overhead
// Bridge Rumble + Subtle Living Trackside Ambience (~236 KB static POD, 0 alloc).
// =============================================================================
namespace FdnReverbAcoustics
{
// 8 mutually coprime base delay lengths spanning 11.4 - 184.0 ms @ 48 kHz
// Buffer sizes accommodate up to 1.35x Spa Ardennes valley scaling (max 11,922 < 16,384).
inline constexpr int32 NumChannels = 8;
inline constexpr int32 PrimeDelay48k[NumChannels] = { 547, 1039, 1693, 2477, 3581, 4973, 6689, 8831 };
inline constexpr int32 ChanBufSize[NumChannels]   = { 1024, 2048, 2048, 4096, 8192, 8192, 16384, 16384 };
inline constexpr int32 ChanBufOffset[NumChannels] = { 0, 1024, 3072, 5120, 9216, 17408, 25600, 41984 };
inline constexpr int32 TotalDelayFloats           = 58368; // ~228 KB contiguous static ring
inline constexpr int32 WallRingSize               = 4096;  // 85.3 ms @ 48 kHz for asymmetric L/R early walls

// Unitary 8x8 Hadamard normalization factor (1 / sqrt(8))
inline constexpr float InvSqrt8                   = 0.35355339f;

// Per-zone physical feedback & absorption tuning (Open, Armco, Concrete, Grandstand, Underpass, Forest)
inline constexpr float OpenFeedbackClose          = 0.04f;
inline constexpr float OpenFeedbackFar            = 0.28f;
inline constexpr float ArmcoFeedback              = 0.22f;
inline constexpr float ConcreteFeedback           = 0.30f;
inline constexpr float GrandstandFeedback         = 0.36f;
inline constexpr float UnderpassFeedback          = 0.52f;
inline constexpr float ForestFeedback             = 0.32f;

// Wet-road specular early-reflection enhancement (TrackWetnessGlobal -> 4.2 -> 5.4 kHz & +18% gain)
inline constexpr float WetSpecularDryCutoffHz     = 4200.0f;
inline constexpr float WetSpecularWetCutoffHz     = 5400.0f;
inline constexpr float WetSpecularGainBoost       = 0.18f;
inline constexpr float WetGroundTapMsL            = 6.4f;
inline constexpr float WetGroundTapMsR            = 8.1f;
inline constexpr float WetGroundTapGain           = 0.16f;
inline constexpr float WetMinThreshold            = 0.04f;

// Asymmetric L/R wall early-reflection crossfeed & panning
inline constexpr float WallMainEarWeight          = 0.94f;
inline constexpr float WallCrossEarWeight         = 0.20f;
inline constexpr float WallBaseGain               = 0.86f;
inline constexpr float WallHoodAtten              = 0.68f;
inline constexpr float WallSecondTapRatio         = 1.21f;
inline constexpr float WallSecondTapWeight        = 0.28f;

// FDN stereo output weighting
inline constexpr float FdnBaseOpenGain            = 0.24f;
inline constexpr float FdnWallZoneGain            = 0.16f;
inline constexpr float FdnGrandstandGain          = 0.44f;
inline constexpr float FdnUnderpassGain           = 0.58f;
inline constexpr float FdnForestGain              = 0.46f;
inline constexpr float FdnValleyGain              = 0.48f;
inline constexpr float FdnValleyShortBoost        = 0.36f;
inline constexpr float FdnSilenceEps              = 1e-6f;

// Audio 3.0 Wave 3.0A Pillar 2: Suzuka 3D Crossover Overhead Bridge Rumble (40-180 Hz) & Living Trackside Bed
inline constexpr float OverheadSlabHzL            = 64.0f;   // Hz, concrete bridge deck fundamental
inline constexpr float OverheadSlabHzR            = 69.0f;   // Hz
inline constexpr float OverheadGirderHzL          = 128.0f;  // Hz, reinforced box-girder 2nd mode
inline constexpr float OverheadGirderHzR          = 137.0f;  // Hz
inline constexpr float OverheadModalQ             = 1.85f;
inline constexpr float OverheadMasterGain         = 0.34f;   // visceral bridge rumble (>= +4 dB in 40-180 Hz)
inline constexpr float OverheadSmoothRateHz       = 18.0f;   // 1/s

// Subtle grounded grandstand crowd murmur (-34 to -26 dBFS under engines; never pink-noise surf)
inline constexpr float CrowdFormantLoHzL          = 435.0f;  // Hz, chesty terrace crowd murmur
inline constexpr float CrowdFormantLoHzR          = 470.0f;  // Hz
inline constexpr float CrowdFormantHiHzL          = 1180.0f; // Hz, vocal crowd presence
inline constexpr float CrowdFormantHiHzR          = 1290.0f; // Hz
inline constexpr float CrowdFormantQ              = 1.65f;
inline constexpr float CrowdSwellLpHz             = 1.35f;   // Hz, organic slow crowd swell
inline constexpr float CrowdMasterGain            = 0.85f;   // strictly capped ~ -34..-26 dBFS post-bandpass
inline constexpr float CrowdSmoothRateHz          = 4.5f;    // 1/s

// Data-driven 4-Circuit Venue Acoustic Profile (pure constexpr POD, 0 heap alloc)
struct FCircuitAcousticProfile
{
    float DelayScaleShort = 1.00f;   // Channels 0..3 early-mid delay scaling
    float DelayScaleLong  = 1.00f;   // Channels 4..7 late valley/bowl delay scaling
    float OpenFbBase      = 0.04f;   // Close-camera open-track FDN feedback
    float OpenFbFar       = 0.28f;   // Far/valley open-track FDN feedback
    float OpenCutoffHz    = 4200.0f; // Open-track natural air/terrain damping cutoff (Hz)
    float ValleyGainMul   = 1.00f;   // Late valley/bowl tap energy scale
    float IdleAirGain     = 0.000f;  // Grid-idle outdoor venue air contour (0 on Generic for legacy parity)
    float AirWindCharHz   = 520.0f;  // Venue outdoor wind/foliage bandpass center (Hz)
};

inline constexpr FCircuitAcousticProfile GetCircuitAcousticProfile(TourSound::ECircuitAcousticId Id)
{
    constexpr FCircuitAcousticProfile GenericProf     = { 1.00f, 1.00f, 0.04f, 0.28f, 4200.0f, 1.00f, 0.0000f,  520.0f };
    // Silverstone: flat WWII airfield -> compact 0.78x early scatter, fast dry decay, breezy airfield air
    constexpr FCircuitAcousticProfile SilverstoneProf = { 0.78f, 0.78f, 0.03f, 0.15f, 4650.0f, 0.50f, 0.0065f,  360.0f };
    // Spa-Francorchamps: Ardennes forested valley bowl -> 1.35x late hillside tail, warm pine damping
    constexpr FCircuitAcousticProfile SpaProf         = { 1.06f, 1.35f, 0.16f, 0.44f, 2950.0f, 1.65f, 0.0058f, 1120.0f };
    // Suzuka: coastal hillside amphitheater S-curves + 3D figure-8 crossover
    constexpr FCircuitAcousticProfile SuzukaProf      = { 0.96f, 1.18f, 0.11f, 0.35f, 3800.0f, 1.28f, 0.0055f,  680.0f };
    // Monza GP: historic Royal Park masonry straight (1.05x) + Sopraelevata viaduct + park canopy
    constexpr FCircuitAcousticProfile MonzaProf       = { 1.05f, 1.05f, 0.09f, 0.31f, 3550.0f, 0.98f, 0.0052f,  860.0f };

    switch (Id)
    {
    case TourSound::ECircuitAcousticId::SilverstoneAirfield: return SilverstoneProf;
    case TourSound::ECircuitAcousticId::SpaArdennesValley:   return SpaProf;
    case TourSound::ECircuitAcousticId::SuzukaCoastalBowl:   return SuzukaProf;
    case TourSound::ECircuitAcousticId::MonzaRoyalPark:      return MonzaProf;
    case TourSound::ECircuitAcousticId::Generic:
    default:                                                 return GenericProf;
    }
}
}

struct FFdnReverbParams
{
    TourSound::ESpatialZoneKind Zone = TourSound::ESpatialZoneKind::Open;
    TourSound::ECircuitAcousticId CircuitId = TourSound::ECircuitAcousticId::Generic;
    uint8 bHasMultiZoneWeights = 0u;
    float ZoneWallWeight       = 0.f;
    float ZoneGrandstandWeight = 0.f;
    float ZoneForestWeight     = 0.f;
    float ZoneUnderpassWeight  = 0.f;
    float ZoneValleyWeight     = 0.f;
    float OverheadTrafficRumble = 0.f;
    float GrandstandCrowdExcite = 0.f;
    float LeftWallDistM    = -1.f;  // < 0 falls back to legacy WallDistM + WallPan
    float RightWallDistM   = -1.f;
    float WallDistM        = 100.f;
    float WallPan          = 0.f;
    float WallMaxDistM     = TourSound::WallSlapbackMaxDistM;
    float WallReflScale    = 1.f;
    float UnderpassBoost   = 0.f;
    float HoodAmt          = 0.f;
    float FarAmt           = 0.f;
    float TrackWetness     = 0.f;
    float SpeedKph         = 0.f;   // Audio 2.1 Pillar D: Bridge/underpass portal pressure slap gate (> 120 kph)
    bool  bHasRivals       = false;
};

class FHadamardFdnReverb8
{
public:
    void Init(float SampleRate)
    {
        namespace FA = FdnReverbAcoustics;
        Rate = FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz);
        ActiveCircuit = TourSound::ECircuitAcousticId::Generic;
        ApplyCircuitDelays(ActiveCircuit);
        WetTapSmpL = FMath::Clamp(FMath::RoundToInt(FA::WetGroundTapMsL * 0.001f * Rate), 8, FA::WallRingSize - 4);
        WetTapSmpR = FMath::Clamp(FMath::RoundToInt(FA::WetGroundTapMsR * 0.001f * Rate), 8, FA::WallRingSize - 4);
        OpenAirCoef = ComputeOnePoleLpCoef(Rate, PackAcoustics::OpenAirCutoffHz);
        ForestAirCoef = ComputeOnePoleLpCoef(Rate, PackAcoustics::ForestCanopyCutoffHz);
        ValleyAirCoef = ComputeOnePoleLpCoef(Rate, PackAcoustics::ValleyAirDampHz);
        PortalSlapBpL.Tune(Rate, 210.f, 1.35f);
        PortalSlapBpR.Tune(Rate, 232.f, 1.35f);
        OverheadSlabBpL.Tune(Rate, FA::OverheadSlabHzL, FA::OverheadModalQ);
        OverheadSlabBpR.Tune(Rate, FA::OverheadSlabHzR, FA::OverheadModalQ);
        OverheadGirderBpL.Tune(Rate, FA::OverheadGirderHzL, FA::OverheadModalQ);
        OverheadGirderBpR.Tune(Rate, FA::OverheadGirderHzR, FA::OverheadModalQ);
        CrowdLoBpL.Tune(Rate, FA::CrowdFormantLoHzL, FA::CrowdFormantQ);
        CrowdLoBpR.Tune(Rate, FA::CrowdFormantLoHzR, FA::CrowdFormantQ);
        CrowdHiBpL.Tune(Rate, FA::CrowdFormantHiHzL, FA::CrowdFormantQ);
        CrowdHiBpR.Tune(Rate, FA::CrowdFormantHiHzR, FA::CrowdFormantQ);
        Reset();
    }

    void ApplyCircuitDelays(TourSound::ECircuitAcousticId Id)
    {
        namespace FA = FdnReverbAcoustics;
        const FA::FCircuitAcousticProfile CProf = FA::GetCircuitAcousticProfile(Id);
        const float RateScale = Rate / PackAcoustics::NominalSampleRateHz;
        for (int32 C = 0; C < FA::NumChannels; ++C)
        {
            const float CircuitScale = (C < 4) ? CProf.DelayScaleShort : CProf.DelayScaleLong;
            DelayLen[C] = FMath::Clamp(
                FMath::RoundToInt(float(FA::PrimeDelay48k[C]) * RateScale * CircuitScale),
                16, FA::ChanBufSize[C] - 4);
        }
        ActiveCircuit = Id;
    }

    void Reset()
    {
        namespace FA = FdnReverbAcoustics;
        FMemory::Memzero(DelayMem, sizeof(DelayMem));
        FMemory::Memzero(WallRingL, sizeof(WallRingL));
        FMemory::Memzero(WallRingR, sizeof(WallRingR));
        for (int32 C = 0; C < FA::NumChannels; ++C)
        {
            WriteIdx[C] = 0;
            DampLp[C] = 0.f;
        }
        WallCursor = 0;
        LeftWallGainSmooth = 0.f;
        RightWallGainSmooth = 0.f;
        LeftWallDelaySmooth = 288.f;
        RightWallDelaySmooth = 288.f;
        WallZoneBlend = 0.f;
        GrandstandBlend = 0.f;
        UnderpassBlend = 0.f;
        ForestBlend = 0.f;
        ValleyBlend = 0.f;
        FeedbackSmooth = FA::OpenFeedbackClose;
        EarlyLpL = EarlyLpR = 0.f;
        OutLpL = OutLpR = 0.f;
        WetSpecularSmooth = 0.f;
        ContourRng.Reset(0x3b81d4a7u);
        ContourLpL = ContourLpR = 0.f;
        bWasInUnderpass = false;
        PortalSlapEnv = 0.f;
        PortalSlapTime = 0.f;
        PortalSlapBpL.Reset();
        PortalSlapBpR.Reset();
        OverheadRumbleSmooth = 0.f;
        OverheadSlabBpL.Reset();
        OverheadSlabBpR.Reset();
        OverheadGirderBpL.Reset();
        OverheadGirderBpR.Reset();
        CrowdEnvSmooth = 0.f;
        CrowdSwellLp1 = CrowdSwellLp2 = 0.f;
        CrowdLoBpL.Reset(); CrowdLoBpR.Reset();
        CrowdHiBpL.Reset(); CrowdHiBpR.Reset();
        IdleAirLpL = IdleAirLpR = 0.f;
        bDirty = false;
    }

    bool IsDirty() const { return bDirty; }
    float GetActiveEarlyCutoffHz() const { return LastEarlyCutoffHz; }
    float GetPortalSlapEnv() const { return PortalSlapEnv; }
    float GetOverheadRumbleEnv() const { return OverheadRumbleSmooth; }
    float GetGrandstandCrowdEnv() const { return CrowdEnvSmooth; }
    TourSound::ECircuitAcousticId GetActiveCircuitId() const { return ActiveCircuit; }
    int32 GetActiveDelayLen(int32 Ch) const { return (Ch >= 0 && Ch < FdnReverbAcoustics::NumChannels) ? DelayLen[Ch] : 0; }

    // Audio 2.1 Pillar D: 2x VectorRegister4Float SIMD 8x8 Hadamard FDN + stereo early wall reflections +
    // wet road specular + bridge/underpass portal pressure slap. Exact 0.0 & zero-CPU bypass when silent.
    void ProcessSubBlock(int32 Count, const float* RESTRICT SendL, const float* RESTRICT SendR, const FFdnReverbParams& P,
        float* RESTRICT OutL, float* RESTRICT OutR)
    {
        namespace FA = FdnReverbAcoustics;
        namespace PA = PackAcoustics;
        using TourSound::ESpatialZoneKind;

        if (ActiveCircuit != P.CircuitId)
        {
            ApplyCircuitDelays(P.CircuitId);
        }
        const FA::FCircuitAcousticProfile CProf = FA::GetCircuitAcousticProfile(P.CircuitId);
        const float SubDt = float(Count) / Rate;

        // Smooth Suzuka 3D overhead bridge rumble & grandstand crowd bed before early-out check
        const float TargetOverhead = Unit(FMath::IsFinite(P.OverheadTrafficRumble) ? P.OverheadTrafficRumble : 0.f);
        OverheadRumbleSmooth += ComputeRateEnvCoef(SubDt, FA::OverheadSmoothRateHz) * (TargetOverhead - OverheadRumbleSmooth);
        if (OverheadRumbleSmooth < 1e-4f && TargetOverhead <= 0.f) OverheadRumbleSmooth = 0.f;

        const float TargetCrowd = Unit(FMath::IsFinite(P.GrandstandCrowdExcite) ? P.GrandstandCrowdExcite : 0.f);
        CrowdEnvSmooth += ComputeRateEnvCoef(SubDt, FA::CrowdSmoothRateHz) * (TargetCrowd - CrowdEnvSmooth);
        if (CrowdEnvSmooth < 1e-4f && TargetCrowd <= 0.f) CrowdEnvSmooth = 0.f;

        const bool bUseStemVenueBed = (P.CircuitId != TourSound::ECircuitAcousticId::Generic);
        const float IdleAirFade = (!bUseStemVenueBed && CProf.IdleAirGain > 1e-5f)
            ? (1.f - FMath::SmoothStep(12.f, 45.f, P.SpeedKph)) : 0.f;
        const bool bRunLivingBed = (OverheadRumbleSmooth > 1e-4f || CrowdEnvSmooth > 1e-4f || IdleAirFade > 0.01f);

        const bool bIsUnderpassNow = (P.Zone == ESpatialZoneKind::UnderpassBridge)
            || (P.UnderpassBoost >= 0.10f)
            || (P.bHasMultiZoneWeights != 0u && P.ZoneUnderpassWeight >= 0.45f);
        if (bIsUnderpassNow && !bWasInUnderpass && P.SpeedKph > 120.f)
        {
            PortalSlapEnv = FMath::Clamp((P.SpeedKph - 100.f) / 160.f, 0.25f, 1.0f);
            PortalSlapTime = 0.f;
        }
        if (bIsUnderpassNow)
        {
            bWasInUnderpass = true;
        }
        else if (P.UnderpassBoost < 0.04f && P.Zone != ESpatialZoneKind::UnderpassBridge
            && (P.bHasMultiZoneWeights == 0u || P.ZoneUnderpassWeight < 0.10f))
        {
            bWasInUnderpass = false;
        }

        bool bHasInput = (PortalSlapEnv > 1e-4f) || bRunLivingBed;
        if (!bHasInput)
        {
            for (int32 I = 0; I < Count; ++I)
            {
                if (FMath::Abs(SendL[I]) > 1e-7f || FMath::Abs(SendR[I]) > 1e-7f) { bHasInput = true; break; }
            }
        }
        if (bHasInput) bDirty = true;
        if (!bDirty) return;

        const float Smooth = ComputeRateEnvCoef(SubDt, PA::ZoneSmoothRateHz);

        const bool bMultiZone      = (P.bHasMultiZoneWeights != 0u);
        const bool bIsUnderpass    = bMultiZone
            ? (P.ZoneUnderpassWeight >= 0.50f || P.UnderpassBoost >= 0.14f)
            : ((P.Zone == ESpatialZoneKind::UnderpassBridge) || (P.UnderpassBoost >= 0.14f));
        const bool bIsGrandstand   = bMultiZone ? (P.ZoneGrandstandWeight > 0.05f) : (!bIsUnderpass && P.Zone == ESpatialZoneKind::Grandstand);
        const bool bIsForest       = bMultiZone ? (P.ZoneForestWeight > 0.05f)     : (!bIsUnderpass && P.Zone == ESpatialZoneKind::ForestCorridor);
        const bool bIsConcreteWall = bMultiZone ? (P.ZoneWallWeight > 0.05f && P.Zone == ESpatialZoneKind::ConcreteWall) : (!bIsUnderpass && P.Zone == ESpatialZoneKind::ConcreteWall);
        const bool bIsArmcoWall    = bMultiZone ? (P.ZoneWallWeight > 0.05f && P.Zone != ESpatialZoneKind::ConcreteWall) : (!bIsUnderpass && P.Zone == ESpatialZoneKind::ArmcoBarrier);

        // Resolve independent Left / Right wall clearances (supports both new dual-side telemetry & legacy WallDistanceM/WallPan).
        const float MaxDist = FMath::Max(P.WallMaxDistM, 1.0f);
        float EffLeftM = P.LeftWallDistM;
        float EffRightM = P.RightWallDistM;
        if (EffLeftM < 0.f && EffRightM < 0.f)
        {
            if (P.WallDistM < MaxDist)
            {
                const float Bias = FMath::Clamp(P.WallPan, -1.f, 1.f);
                // Legacy single-wall fallback: closer side takes WallDistM, opposite side recedes proportionally to |WallPan|.
                const float FarSideM = FMath::Lerp(P.WallDistM, MaxDist + 4.f, FMath::Abs(Bias));
                EffLeftM  = (Bias <= 0.f) ? P.WallDistM : FarSideM;
                EffRightM = (Bias >= 0.f) ? P.WallDistM : FarSideM;
            }
            else
            {
                EffLeftM = 100.f;
                EffRightM = 100.f;
            }
        }
        else
        {
            if (EffLeftM < 0.f) EffLeftM = 100.f;
            if (EffRightM < 0.f) EffRightM = 100.f;
        }

        const float WetAmt = Unit(P.TrackWetness);
        WetSpecularSmooth += Smooth * (WetAmt - WetSpecularSmooth);
        const float WetBoost = 1.f + FA::WetSpecularGainBoost * WetSpecularSmooth;

        auto ComputeWallTarget = [&](float ClearM, float& OutGain, float& OutDelaySmp)
        {
            if (ClearM < MaxDist)
            {
                const float Prox = Unit(1.f - ClearM / MaxDist);
                const float Curve = (MaxDist > TourSound::WallSlapbackMaxDistM + 0.01f)
                    ? FMath::Pow(Prox, 1.25f) : (Prox * Prox);
                OutGain = Curve * FA::WallBaseGain * P.WallReflScale * WetBoost * FMath::Lerp(1.f, FA::WallHoodAtten, P.HoodAmt);
                const float DelayMs = FMath::Clamp((2.f * ClearM / PA::SpeedOfSoundMps) * 1000.f,
                    TourSound::WallSlapbackMinDelayMs, TourSound::WallSlapbackExtendedMaxDelayMs);
                OutDelaySmp = FMath::Clamp(DelayMs * 0.001f * Rate, 48.f, float(FA::WallRingSize - 16));
            }
            else
            {
                OutGain = 0.f;
                OutDelaySmp = 288.f;
            }
        };

        float TargetWallGainL = 0.f, TargetWallDelayL = LeftWallDelaySmooth;
        float TargetWallGainR = 0.f, TargetWallDelayR = RightWallDelaySmooth;
        ComputeWallTarget(EffLeftM, TargetWallGainL, TargetWallDelayL);
        ComputeWallTarget(EffRightM, TargetWallGainR, TargetWallDelayR);

        const float PrevDelayL = LeftWallDelaySmooth;
        const float PrevDelayR = RightWallDelaySmooth;
        LeftWallGainSmooth   += Smooth * (TargetWallGainL  - LeftWallGainSmooth);
        RightWallGainSmooth  += Smooth * (TargetWallGainR  - RightWallGainSmooth);
        if (TargetWallGainL > 1e-4f) LeftWallDelaySmooth  += Smooth * (TargetWallDelayL - LeftWallDelaySmooth);
        if (TargetWallGainR > 1e-4f) RightWallDelaySmooth += Smooth * (TargetWallDelayR - RightWallDelaySmooth);

        const float TargetWallZ = bMultiZone ? Unit(P.ZoneWallWeight) : ((bIsConcreteWall || bIsArmcoWall) ? 1.f : 0.f);
        const float TargetGs = bMultiZone ? Unit(P.ZoneGrandstandWeight) : (bIsGrandstand ? 1.f : 0.f);
        const float TargetUp = bMultiZone
            ? FMath::Max(Unit(P.ZoneUnderpassWeight), FMath::Clamp(P.UnderpassBoost / FMath::Max(TourSound::UnderpassReverbBoostMax, 0.05f), 0.f, 1.f))
            : (bIsUnderpass ? 1.f : FMath::Clamp(P.UnderpassBoost / FMath::Max(TourSound::UnderpassReverbBoostMax, 0.05f), 0.f, 1.f));
        const float TargetFor = bMultiZone ? Unit(P.ZoneForestWeight) : (bIsForest ? 1.f : 0.f);
        const float FarValley = (!bIsUnderpass && P.FarAmt > 0.05f)
            ? FMath::Clamp(P.FarAmt * (0.85f + (P.bHasRivals ? 0.15f : 0.f)) * (1.f - 0.95f * P.HoodAmt), 0.f, 1.f)
            : 0.f;
        const float TargetVal = bMultiZone
            ? FMath::Clamp(FMath::Max(FarValley, Unit(P.ZoneValleyWeight) * (1.f - 0.55f * P.HoodAmt)), 0.f, 1.f)
            : FarValley;

        WallZoneBlend   += Smooth * (TargetWallZ - WallZoneBlend);
        GrandstandBlend += Smooth * (TargetGs    - GrandstandBlend);
        UnderpassBlend  += Smooth * (TargetUp    - UnderpassBlend);
        ForestBlend     += Smooth * (TargetFor   - ForestBlend);
        ValleyBlend     += Smooth * (TargetVal   - ValleyBlend);

        // Feedback density per circuit + continuous multi-zone blend (zero overwrite between PitWall & Grandstand!).
        const float CircuitOpenFb = FMath::Lerp(CProf.OpenFbBase, CProf.OpenFbFar, ValleyBlend);
        float TargetFb = CircuitOpenFb;
        if (bMultiZone)
        {
            TargetFb = FMath::Max(TargetFb, WallZoneBlend   * (bIsConcreteWall ? FA::ConcreteFeedback : FA::ArmcoFeedback));
            TargetFb = FMath::Max(TargetFb, GrandstandBlend * FA::GrandstandFeedback);
            TargetFb = FMath::Max(TargetFb, ForestBlend     * FA::ForestFeedback);
            TargetFb = FMath::Max(TargetFb, UnderpassBlend  * FA::UnderpassFeedback);
        }
        else
        {
            TargetFb = bIsUnderpass ? FA::UnderpassFeedback
                : (bIsGrandstand ? FA::GrandstandFeedback
                : (bIsForest ? FA::ForestFeedback
                : (bIsConcreteWall ? FA::ConcreteFeedback
                : (bIsArmcoWall ? FA::ArmcoFeedback : CircuitOpenFb))));
        }
        FeedbackSmooth += Smooth * (TargetFb - FeedbackSmooth);

        // Circuit + multi-zone physical absorption cutoff + wet-road specular HF lift (4.2 -> 5.4 kHz).
        float BaseZoneCutoffHz = CProf.OpenCutoffHz;
        if (bMultiZone)
        {
            const float TotalZoneW = UnderpassBlend + ForestBlend + GrandstandBlend + WallZoneBlend;
            if (TotalZoneW > 0.01f)
            {
                const float ZoneWeightedFc =
                    (UnderpassBlend  * PA::UnderpassCutoffHz +
                     ForestBlend     * PA::ForestCanopyCutoffHz +
                     GrandstandBlend * PA::GrandstandCutoffHz +
                     WallZoneBlend   * (bIsConcreteWall ? PA::ConcreteCutoffHz : PA::ArmcoCutoffHz)) / TotalZoneW;
                BaseZoneCutoffHz = FMath::Lerp(CProf.OpenCutoffHz, ZoneWeightedFc, FMath::Min(TotalZoneW, 1.f));
            }
        }
        else
        {
            BaseZoneCutoffHz = bIsUnderpass ? PA::UnderpassCutoffHz
                : (bIsForest ? PA::ForestCanopyCutoffHz
                : (bIsGrandstand ? PA::GrandstandCutoffHz
                : (bIsConcreteWall ? PA::ConcreteCutoffHz
                : (bIsArmcoWall ? PA::ArmcoCutoffHz : CProf.OpenCutoffHz))));
        }
        if (ForestBlend < 0.65f && WetSpecularSmooth > FA::WetMinThreshold)
        {
            const float SpecLiftHz = (FA::WetSpecularWetCutoffHz - FA::WetSpecularDryCutoffHz) * WetSpecularSmooth;
            BaseZoneCutoffHz = FMath::Min(BaseZoneCutoffHz + SpecLiftHz, 6800.f);
        }
        LastEarlyCutoffHz = BaseZoneCutoffHz;
        const float EarlyLpCoef = ComputeOnePoleLpCoef(Rate, BaseZoneCutoffHz);
        const float FdnDampShort = ComputeOnePoleLpCoef(Rate, BaseZoneCutoffHz);
        const float FdnDampLong  = (ForestBlend > 0.5f) ? ForestAirCoef : (bIsUnderpass ? ComputeOnePoleLpCoef(Rate, 1850.f) : ValleyAirCoef);

        // Per-channel output weights (8 coprime lines: 0..3 short/mid early cluster, 4..7 circuit valley/forest late cluster).
        const float WallZoneAdd = WallZoneBlend * FA::FdnWallZoneGain;
        const float ValleyEff = ValleyBlend * CProf.ValleyGainMul;
        const float ShortW = FA::FdnBaseOpenGain + WallZoneAdd + FA::FdnValleyShortBoost * ValleyEff
            + FA::FdnUnderpassGain * UnderpassBlend + FA::FdnGrandstandGain * 0.65f * GrandstandBlend;
        const float MidW   = FA::FdnBaseOpenGain * 0.72f + WallZoneAdd * 0.75f + FA::FdnValleyShortBoost * 0.72f * ValleyEff
            + FA::FdnUnderpassGain * 0.55f * UnderpassBlend
            + FA::FdnGrandstandGain * GrandstandBlend + FA::FdnForestGain * ForestBlend;
        const float LongW  = FA::FdnValleyGain * ValleyEff + FA::FdnForestGain * 0.75f * ForestBlend
            + FA::FdnUnderpassGain * 0.22f * UnderpassBlend
            + (CProf.ValleyGainMul > 1.05f ? (0.14f * (CProf.ValleyGainMul - 1.f) * (1.f - 0.55f * P.HoodAmt)) : 0.f);
        const float W0 = ShortW * 1.05f, W1 = ShortW * 1.00f;
        const float W2 = MidW   * 0.92f, W3 = MidW   * 0.88f;
        const float W4 = (MidW * 0.45f + LongW * 0.85f), W5 = (MidW * 0.40f + LongW * 0.80f);
        const float W6 = LongW  * 0.90f, W7 = LongW  * 0.78f;

        // Audio 4.0 Wave 4.0A: Pre-clamped fractional linear interpolation on L/R wall taps (zero Clamp inside loop;
        // steady-delay fast path hoists int/frac outside the 32-sample loop for minimum CPU).
        const float InvCount = 1.f / float(FMath::Max(Count, 1));
        const float StartDelayL1 = FMath::Clamp(PrevDelayL, 48.f, float(FA::WallRingSize - 8));
        const float EndDelayL1   = FMath::Clamp(LeftWallDelaySmooth, 48.f, float(FA::WallRingSize - 8));
        const float StartDelayR1 = FMath::Clamp(PrevDelayR, 48.f, float(FA::WallRingSize - 8));
        const float EndDelayR1   = FMath::Clamp(RightWallDelaySmooth, 48.f, float(FA::WallRingSize - 8));
        const float StartDelayL2 = FMath::Clamp(StartDelayL1 * FA::WallSecondTapRatio, 56.f, float(FA::WallRingSize - 4));
        const float EndDelayL2   = FMath::Clamp(EndDelayL1   * FA::WallSecondTapRatio, 56.f, float(FA::WallRingSize - 4));
        const float StartDelayR2 = FMath::Clamp(StartDelayR1 * FA::WallSecondTapRatio, 56.f, float(FA::WallRingSize - 4));
        const float EndDelayR2   = FMath::Clamp(EndDelayR1   * FA::WallSecondTapRatio, 56.f, float(FA::WallRingSize - 4));
        const float WallStepL1 = (EndDelayL1 - StartDelayL1) * InvCount;
        const float WallStepL2 = (EndDelayL2 - StartDelayL2) * InvCount;
        const float WallStepR1 = (EndDelayR1 - StartDelayR1) * InvCount;
        const float WallStepR2 = (EndDelayR2 - StartDelayR2) * InvCount;
        float CurWallL1 = StartDelayL1, CurWallL2 = StartDelayL2;
        float CurWallR1 = StartDelayR1, CurWallR2 = StartDelayR2;
        const bool bUseLeftWall  = (LeftWallGainSmooth > 1e-4f);
        const bool bUseRightWall = (RightWallGainSmooth > 1e-4f);
        const bool bUseWetGround = (WetSpecularSmooth > FA::WetMinThreshold);
        const float WetGroundGain = bUseWetGround
            ? (FA::WetGroundTapGain * WetSpecularSmooth * FMath::Lerp(1.f, 0.55f, P.HoodAmt)) : 0.f;

        const float ContourBlend = bHasInput
            ? FMath::Max3(ForestBlend * 0.85f, GrandstandBlend * 0.65f, UnderpassBlend * 0.75f) * (1.f - 0.55f * P.HoodAmt)
            : 0.f;
        const float ContourLpCoef = (ContourBlend > 0.05f)
            ? ComputeOnePoleLpCoef(Rate, bIsUnderpass ? 180.f : (bIsForest ? 1650.f : 620.f)) : 0.f;
        const float ContourGain = PA::ZoneAmbientFloorGain * ContourBlend;

        // Hoist per-channel ring pointers, masks, delays & 2x VectorRegister4Float SIMD states for hot-loop speed.
        float* RESTRICT B0 = DelayMem + FA::ChanBufOffset[0];
        float* RESTRICT B1 = DelayMem + FA::ChanBufOffset[1];
        float* RESTRICT B2 = DelayMem + FA::ChanBufOffset[2];
        float* RESTRICT B3 = DelayMem + FA::ChanBufOffset[3];
        float* RESTRICT B4 = DelayMem + FA::ChanBufOffset[4];
        float* RESTRICT B5 = DelayMem + FA::ChanBufOffset[5];
        float* RESTRICT B6 = DelayMem + FA::ChanBufOffset[6];
        float* RESTRICT B7 = DelayMem + FA::ChanBufOffset[7];
        constexpr int32 M0 = FA::ChanBufSize[0] - 1, M1 = FA::ChanBufSize[1] - 1;
        constexpr int32 M2 = FA::ChanBufSize[2] - 1, M3 = FA::ChanBufSize[3] - 1;
        constexpr int32 M4 = FA::ChanBufSize[4] - 1, M5 = FA::ChanBufSize[5] - 1;
        constexpr int32 M6 = FA::ChanBufSize[6] - 1, M7 = FA::ChanBufSize[7] - 1;
        int32 I0 = WriteIdx[0], I1 = WriteIdx[1], I2 = WriteIdx[2], I3 = WriteIdx[3];
        int32 I4 = WriteIdx[4], I5 = WriteIdx[5], I6 = WriteIdx[6], I7 = WriteIdx[7];
        const int32 D0 = DelayLen[0], D1 = DelayLen[1], D2 = DelayLen[2], D3 = DelayLen[3];
        const int32 D4 = DelayLen[4], D5 = DelayLen[5], D6 = DelayLen[6], D7 = DelayLen[7];
        VectorRegister4Float VLo = VectorLoadAligned(DampLp);
        VectorRegister4Float VHi = VectorLoadAligned(DampLp + 4);
        const VectorRegister4Float VDampShort = VectorSetFloat1(FdnDampShort);
        const VectorRegister4Float VDampLong  = VectorSetFloat1(FdnDampLong);
        const VectorRegister4Float VFbScale   = VectorSetFloat1(FeedbackSmooth * FA::InvSqrt8);
        const VectorRegister4Float VSign1     = MakeVectorRegister(1.f, -1.f, 1.f, -1.f);
        const VectorRegister4Float VSign2     = MakeVectorRegister(1.f, 1.f, -1.f, -1.f);
        const VectorRegister4Float VNegClamp  = VectorSetFloat1(-1.5f);
        const VectorRegister4Float VPosClamp  = VectorSetFloat1(1.5f);

        float ELpL = EarlyLpL, ELpR = EarlyLpR;
        int32 WCur = WallCursor;
        constexpr int32 WallMask = FA::WallRingSize - 1;
        float BlockEnergy = 0.f;
        const bool bRunPortalSlap = (PortalSlapEnv > 1e-4f);
        const float PortalDt = 1.f / Rate;
        const float PortalDecay = bRunPortalSlap ? FMath::Exp(-PortalDt / 0.022f) : 1.f;
        const float PortalPerspGain = 0.24f * (1.f - 0.35f * P.HoodAmt);

        alignas(16) float RawLo[4];
        alignas(16) float RawHi[4];
        alignas(16) float TapLo[4];
        alignas(16) float TapHi[4];
        alignas(16) float OutLo[4];
        alignas(16) float OutHi[4];

        const bool bAnyEarly = bUseLeftWall || bUseRightWall || bUseWetGround;

        const bool bRunOverhead = (OverheadRumbleSmooth > 1e-4f);
        const float OverheadGain = bRunOverhead
            ? (OverheadRumbleSmooth * FA::OverheadMasterGain * FMath::Lerp(1.f, 0.78f, P.HoodAmt)) : 0.f;
        const bool bRunCrowd = (CrowdEnvSmooth > 1e-4f);
        // When a real 4-circuit venue ambience WAV stem is active, scale the procedural crowd bed to a gentle
        // dynamic swell augmentation (0.38x) so the venue WAV stem leads without double-noise hiss.
        const float CrowdProceduralScale = bUseStemVenueBed ? 0.38f : 1.0f;
        const float CrowdGain = bRunCrowd
            ? (CrowdEnvSmooth * FA::CrowdMasterGain * CrowdProceduralScale * FMath::Lerp(1.f, 0.45f, P.HoodAmt)) : 0.f;
        const float CrowdSwellCoef = bRunCrowd ? ComputeOnePoleLpCoef(Rate * 0.25f, FA::CrowdSwellLpHz) : 0.f;
        const bool bRunIdleAir = (IdleAirFade > 0.01f && CProf.IdleAirGain > 1e-5f);
        const float IdleAirGain = bRunIdleAir ? (IdleAirFade * CProf.IdleAirGain * FMath::Lerp(1.f, 0.55f, P.HoodAmt)) : 0.f;
        const float IdleAirLpCoef = bRunIdleAir ? ComputeOnePoleLpCoef(Rate, CProf.AirWindCharHz) : 0.f;
        float CrowdMod = 0.75f;

        const bool bSweepWall = (FMath::Abs(WallStepL1) > 1e-5f || FMath::Abs(WallStepR1) > 1e-5f);
        const int32 StaticL1 = int32(StartDelayL1); const float StaticFL1 = StartDelayL1 - float(StaticL1);
        const int32 StaticL2 = int32(StartDelayL2); const float StaticFL2 = StartDelayL2 - float(StaticL2);
        const int32 StaticR1 = int32(StartDelayR1); const float StaticFR1 = StartDelayR1 - float(StaticR1);
        const int32 StaticR2 = int32(StartDelayR2); const float StaticFR2 = StartDelayR2 - float(StaticR2);

        for (int32 I = 0; I < Count; ++I)
        {
            const float InL = SendL[I];
            const float InR = SendR[I];
            WallRingL[WCur] = InL;
            WallRingR[WCur] = InR;

            // 1) Stereo-preserving asymmetric Left & Right wall early reflections + wet road specular ground bounce.
            if (bAnyEarly)
            {
                float EarlyL = 0.f, EarlyR = 0.f;
                if (bSweepWall)
                {
                    CurWallL1 += WallStepL1; CurWallL2 += WallStepL2;
                    CurWallR1 += WallStepR1; CurWallR2 += WallStepR2;
                    if (bUseLeftWall)
                    {
                        const int32 DL1 = int32(CurWallL1); const float FL1 = CurWallL1 - float(DL1);
                        const int32 DL2 = int32(CurWallL2); const float FL2 = CurWallL2 - float(DL2);
                        const float T1 = WallRingL[(WCur - DL1) & WallMask] + FL1 * (WallRingL[(WCur - DL1 - 1) & WallMask] - WallRingL[(WCur - DL1) & WallMask]);
                        const float T2 = WallRingL[(WCur - DL2) & WallMask] + FL2 * (WallRingL[(WCur - DL2 - 1) & WallMask] - WallRingL[(WCur - DL2) & WallMask]);
                        const float WL = (T1 + FA::WallSecondTapWeight * T2) * LeftWallGainSmooth;
                        EarlyL += WL * FA::WallMainEarWeight;
                        EarlyR += WL * FA::WallCrossEarWeight;
                    }
                    if (bUseRightWall)
                    {
                        const int32 DR1 = int32(CurWallR1); const float FR1 = CurWallR1 - float(DR1);
                        const int32 DR2 = int32(CurWallR2); const float FR2 = CurWallR2 - float(DR2);
                        const float T1 = WallRingR[(WCur - DR1) & WallMask] + FR1 * (WallRingR[(WCur - DR1 - 1) & WallMask] - WallRingR[(WCur - DR1) & WallMask]);
                        const float T2 = WallRingR[(WCur - DR2) & WallMask] + FR2 * (WallRingR[(WCur - DR2 - 1) & WallMask] - WallRingR[(WCur - DR2) & WallMask]);
                        const float WR = (T1 + FA::WallSecondTapWeight * T2) * RightWallGainSmooth;
                        EarlyR += WR * FA::WallMainEarWeight;
                        EarlyL += WR * FA::WallCrossEarWeight;
                    }
                }
                else
                {
                    if (bUseLeftWall)
                    {
                        const float S10 = WallRingL[(WCur - StaticL1) & WallMask];
                        const float T1 = S10 + StaticFL1 * (WallRingL[(WCur - StaticL1 - 1) & WallMask] - S10);
                        const float S20 = WallRingL[(WCur - StaticL2) & WallMask];
                        const float T2 = S20 + StaticFL2 * (WallRingL[(WCur - StaticL2 - 1) & WallMask] - S20);
                        const float WL = (T1 + FA::WallSecondTapWeight * T2) * LeftWallGainSmooth;
                        EarlyL += WL * FA::WallMainEarWeight;
                        EarlyR += WL * FA::WallCrossEarWeight;
                    }
                    if (bUseRightWall)
                    {
                        const float S10 = WallRingR[(WCur - StaticR1) & WallMask];
                        const float T1 = S10 + StaticFR1 * (WallRingR[(WCur - StaticR1 - 1) & WallMask] - S10);
                        const float S20 = WallRingR[(WCur - StaticR2) & WallMask];
                        const float T2 = S20 + StaticFR2 * (WallRingR[(WCur - StaticR2 - 1) & WallMask] - S20);
                        const float WR = (T1 + FA::WallSecondTapWeight * T2) * RightWallGainSmooth;
                        EarlyR += WR * FA::WallMainEarWeight;
                        EarlyL += WR * FA::WallCrossEarWeight;
                    }
                }
                if (bUseWetGround)
                {
                    EarlyL += WallRingL[(WCur - WetTapSmpL) & WallMask] * WetGroundGain;
                    EarlyR += WallRingR[(WCur - WetTapSmpR) & WallMask] * WetGroundGain;
                }
                ELpL += EarlyLpCoef * (EarlyL - ELpL);
                ELpR += EarlyLpCoef * (EarlyR - ELpR);
            }
            else if (ELpL != 0.f || ELpR != 0.f)
            {
                ELpL *= (1.f - EarlyLpCoef);
                ELpR *= (1.f - EarlyLpCoef);
            }
            WCur = (WCur + 1) & WallMask;

            // 2) SIMD 2x4 read + 1-pole physical damping across all 8 coprime delay lines.
            RawLo[0] = B0[(I0 - D0) & M0];
            RawLo[1] = B1[(I1 - D1) & M1];
            RawLo[2] = B2[(I2 - D2) & M2];
            RawLo[3] = B3[(I3 - D3) & M3];
            RawHi[0] = B4[(I4 - D4) & M4];
            RawHi[1] = B5[(I5 - D5) & M5];
            RawHi[2] = B6[(I6 - D6) & M6];
            RawHi[3] = B7[(I7 - D7) & M7];

            VLo = VectorMultiplyAdd(VDampShort, VectorSubtract(VectorLoadAligned(RawLo), VLo), VLo);
            VHi = VectorMultiplyAdd(VDampLong,  VectorSubtract(VectorLoadAligned(RawHi), VHi), VHi);

            // 3) Fast aligned store + stereo tap extraction (avoids 4x SSE2 VectorDot4 shuffle chains).
            VectorStoreAligned(VLo, TapLo);
            VectorStoreAligned(VHi, TapHi);
            const float FdnL =  TapLo[0] * W0 - TapLo[2] * W2 + TapHi[0] * W4 - TapHi[2] * W6 + 0.22f * (-TapLo[1] * W1 + TapHi[1] * W5);
            const float FdnR = -TapLo[1] * W1 + TapLo[3] * W3 - TapHi[1] * W5 + TapHi[3] * W7 + 0.22f * ( TapLo[0] * W0 - TapHi[0] * W4);

            // 4) SIMD Unitary 8x8 Fast Walsh-Hadamard Butterfly (H8 / sqrt(8)).
            const VectorRegister4Float ALo = VectorMultiplyAdd(VLo, VSign1, VectorSwizzle(VLo, 1, 0, 3, 2));
            const VectorRegister4Float AHi = VectorMultiplyAdd(VHi, VSign1, VectorSwizzle(VHi, 1, 0, 3, 2));
            const VectorRegister4Float XLo = VectorMultiplyAdd(ALo, VSign2, VectorSwizzle(ALo, 2, 3, 0, 1));
            const VectorRegister4Float XHi = VectorMultiplyAdd(AHi, VSign2, VectorSwizzle(AHi, 2, 3, 0, 1));

            const float InHalfL = InL * 0.50f;
            const float InHalfR = -InR * 0.50f;
            const VectorRegister4Float VIn = MakeVectorRegister(InHalfL, InHalfR, InHalfL, InHalfR);
            const VectorRegister4Float VWriteLo = VectorMin(VectorMax(VectorMultiplyAdd(VectorAdd(XLo, XHi), VFbScale, VIn), VNegClamp), VPosClamp);
            const VectorRegister4Float VWriteHi = VectorMin(VectorMax(VectorMultiplyAdd(VectorSubtract(XLo, XHi), VFbScale, VIn), VNegClamp), VPosClamp);
            VectorStoreAligned(VWriteLo, OutLo);
            VectorStoreAligned(VWriteHi, OutHi);

            B0[I0] = OutLo[0]; I0 = (I0 + 1) & M0;
            B1[I1] = OutLo[1]; I1 = (I1 + 1) & M1;
            B2[I2] = OutLo[2]; I2 = (I2 + 1) & M2;
            B3[I3] = OutLo[3]; I3 = (I3 + 1) & M3;
            B4[I4] = OutHi[0]; I4 = (I4 + 1) & M4;
            B5[I5] = OutHi[1]; I5 = (I5 + 1) & M5;
            B6[I6] = OutHi[2]; I6 = (I6 + 1) & M6;
            B7[I7] = OutHi[3]; I7 = (I7 + 1) & M7;

            float SumL = ELpL + FdnL * WetBoost;
            float SumR = ELpR + FdnR * WetBoost;

            if (bRunPortalSlap && PortalSlapEnv > 1e-4f)
            {
                PortalSlapTime += PortalDt;
                const float Atk = FMath::Min(PortalSlapTime / 0.004f, 1.f);
                const float NzL = ContourRng.NextSigned();
                const float NzR = ContourRng.NextSigned();
                const float Env = PortalSlapEnv * Atk * PortalPerspGain;
                SumL += PortalSlapBpL.Tick(NzL * 1.4f + InL * 0.65f) * Env;
                SumR += PortalSlapBpR.Tick(NzR * 1.4f + InR * 0.65f) * Env;
                PortalSlapEnv *= PortalDecay;
                if (PortalSlapEnv < 1e-4f) PortalSlapEnv = 0.f;
            }

            if (ContourBlend > 0.05f)
            {
                ContourLpL += ContourLpCoef * (ContourRng.NextSigned() - ContourLpL);
                ContourLpR += ContourLpCoef * (ContourRng.NextSigned() - ContourLpR);
                SumL += ContourLpL * ContourGain;
                SumR += ContourLpR * ContourGain;
            }

            // Audio 3.0 Wave 3.0A Pillar 2: Suzuka 3D Crossover Overhead Bridge Deck Rumble (40-180 Hz).
            if (bRunOverhead)
            {
                const float NL = ContourRng.NextSigned();
                const float NR = 0.65f * NL + 0.35f * ContourRng.NextSigned();
                const float OvL = OverheadSlabBpL.Tick(NL * 2.2f) * 1.15f + OverheadGirderBpL.Tick(NL * 1.6f) * 0.58f;
                const float OvR = OverheadSlabBpR.Tick(NR * 2.2f) * 1.15f + OverheadGirderBpR.Tick(NR * 1.6f) * 0.58f;
                SumL += FastTanh(OvL * 1.25f) * OverheadGain;
                SumR += FastTanh(OvR * 1.25f) * OverheadGain;
            }

            // Subtle band-shaped grandstand crowd murmur (-34..-26 dBFS under engines; never pink-noise surf).
            if (bRunCrowd)
            {
                const float NL = ContourRng.NextSigned();
                const float NR = ContourRng.NextSigned();
                if ((I & 3) == 0)
                {
                    CrowdSwellLp1 += CrowdSwellCoef * (ContourRng.NextUnit() - CrowdSwellLp1);
                    CrowdSwellLp2 += CrowdSwellCoef * (CrowdSwellLp1 - CrowdSwellLp2);
                    CrowdMod = 0.58f + 0.84f * FMath::Clamp(CrowdSwellLp2, 0.f, 1.f);
                }
                const float CrL = (CrowdLoBpL.Tick(NL) * 0.78f + CrowdHiBpL.Tick(NL) * 0.42f) * CrowdMod * CrowdGain;
                const float CrR = (CrowdLoBpR.Tick(NR) * 0.78f + CrowdHiBpR.Tick(NR) * 0.42f) * CrowdMod * CrowdGain;
                SumL += CrL;
                SumR += CrR;
            }

            // Circuit-specific outdoor wind/foliage air contour at grid idle (auto-yields by 45 km/h).
            if (bRunIdleAir)
            {
                IdleAirLpL += IdleAirLpCoef * (ContourRng.NextSigned() - IdleAirLpL);
                IdleAirLpR += IdleAirLpCoef * (ContourRng.NextSigned() - IdleAirLpR);
                SumL += IdleAirLpL * IdleAirGain;
                SumR += IdleAirLpR * IdleAirGain;
            }

            OutL[I] += SumL;
            OutR[I] += SumR;
            BlockEnergy += FMath::Abs(SumL) + FMath::Abs(SumR);
        }

        WriteIdx[0] = I0; WriteIdx[1] = I1; WriteIdx[2] = I2; WriteIdx[3] = I3;
        WriteIdx[4] = I4; WriteIdx[5] = I5; WriteIdx[6] = I6; WriteIdx[7] = I7;
        VectorStoreAligned(VLo, DampLp);
        VectorStoreAligned(VHi, DampLp + 4);
        EarlyLpL = ELpL; EarlyLpR = ELpR;
        WallCursor = WCur;

        if (!bHasInput && BlockEnergy < FA::FdnSilenceEps)
        {
            float TailAbs = FMath::Abs(EarlyLpL) + FMath::Abs(EarlyLpR) + PortalSlapEnv;
            for (int32 C = 0; C < FA::NumChannels; ++C) TailAbs += FMath::Abs(DampLp[C]);
            if (TailAbs < FA::FdnSilenceEps)
            {
                bDirty = false;
                EarlyLpL = EarlyLpR = OutLpL = OutLpR = 0.f;
                ContourLpL = ContourLpR = 0.f;
                PortalSlapEnv = 0.f;
                for (int32 C = 0; C < FA::NumChannels; ++C) DampLp[C] = 0.f;
            }
        }
    }

private:
    float Rate = PackAcoustics::NominalSampleRateHz;
    float DelayMem[FdnReverbAcoustics::TotalDelayFloats] = {};
    float WallRingL[FdnReverbAcoustics::WallRingSize] = {};
    float WallRingR[FdnReverbAcoustics::WallRingSize] = {};
    int32 DelayLen[FdnReverbAcoustics::NumChannels] = { 547, 1039, 1693, 2477, 3581, 4973, 6689, 8831 };
    int32 WriteIdx[FdnReverbAcoustics::NumChannels] = {};
    alignas(16) float DampLp[FdnReverbAcoustics::NumChannels] = {};
    int32 WallCursor = 0;
    int32 WetTapSmpL = 307;
    int32 WetTapSmpR = 389;

    float OpenAirCoef = 0.42f;
    float ForestAirCoef = 0.18f;
    float ValleyAirCoef = 0.17f;
    float LeftWallGainSmooth = 0.f;
    float RightWallGainSmooth = 0.f;
    float LeftWallDelaySmooth = 288.f;
    float RightWallDelaySmooth = 288.f;
    float WallZoneBlend = 0.f;
    float GrandstandBlend = 0.f;
    float UnderpassBlend = 0.f;
    float ForestBlend = 0.f;
    float ValleyBlend = 0.f;
    TourSound::ECircuitAcousticId ActiveCircuit = TourSound::ECircuitAcousticId::Generic;
    float FeedbackSmooth = FdnReverbAcoustics::OpenFeedbackClose;
    float WetSpecularSmooth = 0.f;
    float LastEarlyCutoffHz = PackAcoustics::OpenAirCutoffHz;
    float EarlyLpL = 0.f, EarlyLpR = 0.f;
    float OutLpL = 0.f, OutLpR = 0.f;
    FRng ContourRng = { 0x3b81d4a7u };
    float ContourLpL = 0.f, ContourLpR = 0.f;
    bool bWasInUnderpass = false;
    float PortalSlapEnv = 0.f;
    float PortalSlapTime = 0.f;
    TourSound::FBand PortalSlapBpL;
    TourSound::FBand PortalSlapBpR;
    // Audio 3.0 Wave 3.0A Pillar 2: Suzuka overhead bridge deck rumble, crowd murmur & idle air contour
    float OverheadRumbleSmooth = 0.f;
    TourSound::FBand OverheadSlabBpL;
    TourSound::FBand OverheadSlabBpR;
    TourSound::FBand OverheadGirderBpL;
    TourSound::FBand OverheadGirderBpR;
    float CrowdEnvSmooth = 0.f;
    float CrowdSwellLp1 = 0.f, CrowdSwellLp2 = 0.f;
    TourSound::FBand CrowdLoBpL;
    TourSound::FBand CrowdLoBpR;
    TourSound::FBand CrowdHiBpL;
    TourSound::FBand CrowdHiBpR;
    float IdleAirLpL = 0.f, IdleAirLpR = 0.f;
    bool bDirty = false;
};
}
