#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioDsp.h"
#include "TourAudioPackProfile.h"

namespace TourAudio
{
// =============================================================================
// Audio 2.0 Wave 2.0-A Pillar III: Zero-Heap-Allocation 8x8 Hadamard FDN Track
// Spatial Engine + Asymmetric Left/Right Wall Early Reflections + Wet Road
// Specular Reflection Processor (~196 KB static buffer, 0 heap alloc, 0 locks).
// =============================================================================
namespace FdnReverbAcoustics
{
// 8 mutually coprime delay line lengths spanning 11.4 - 184.0 ms @ 48 kHz
inline constexpr int32 NumChannels = 8;
inline constexpr int32 PrimeDelay48k[NumChannels] = { 547, 1039, 1693, 2477, 3581, 4973, 6689, 8831 };
inline constexpr int32 ChanBufSize[NumChannels]   = { 1024, 2048, 2048, 4096, 4096, 8192, 8192, 16384 };
inline constexpr int32 ChanBufOffset[NumChannels] = { 0, 1024, 3072, 5120, 9216, 13312, 21504, 29696 };
inline constexpr int32 TotalDelayFloats           = 46080; // ~180 KB contiguous static ring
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
}

struct FFdnReverbParams
{
    TourSound::ESpatialZoneKind Zone = TourSound::ESpatialZoneKind::Open;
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
    bool  bHasRivals       = false;
};

class FHadamardFdnReverb8
{
public:
    void Init(float SampleRate)
    {
        namespace FA = FdnReverbAcoustics;
        Rate = FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz);
        const float Scale = Rate / PackAcoustics::NominalSampleRateHz;
        for (int32 C = 0; C < FA::NumChannels; ++C)
        {
            DelayLen[C] = FMath::Clamp(FMath::RoundToInt(float(FA::PrimeDelay48k[C]) * Scale), 16, FA::ChanBufSize[C] - 4);
        }
        WetTapSmpL = FMath::Clamp(FMath::RoundToInt(FA::WetGroundTapMsL * 0.001f * Rate), 8, FA::WallRingSize - 4);
        WetTapSmpR = FMath::Clamp(FMath::RoundToInt(FA::WetGroundTapMsR * 0.001f * Rate), 8, FA::WallRingSize - 4);
        OpenAirCoef = ComputeOnePoleLpCoef(Rate, PackAcoustics::OpenAirCutoffHz);
        ForestAirCoef = ComputeOnePoleLpCoef(Rate, PackAcoustics::ForestCanopyCutoffHz);
        ValleyAirCoef = ComputeOnePoleLpCoef(Rate, PackAcoustics::ValleyAirDampHz);
        Reset();
    }

    void Reset()
    {
        namespace FA = FdnReverbAcoustics;
        FMemory::Memzero(DelayMem, sizeof(DelayMem));
        FMemory::Memzero(WallRing, sizeof(WallRing));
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
        bDirty = false;
    }

    bool IsDirty() const { return bDirty; }
    float GetActiveEarlyCutoffHz() const { return LastEarlyCutoffHz; }

    // Process one sub-block (<= 32 samples): adds stereo early wall reflections + wet road specular +
    // 8x8 Hadamard FDN diffuse tail into OutL / OutR. Exact 0.0 & zero-CPU bypass when silent.
    void ProcessSubBlock(int32 Count, const float* RESTRICT SendMono, const FFdnReverbParams& P,
        float* RESTRICT OutL, float* RESTRICT OutR)
    {
        namespace FA = FdnReverbAcoustics;
        namespace PA = PackAcoustics;
        using TourSound::ESpatialZoneKind;

        bool bHasInput = false;
        for (int32 I = 0; I < Count; ++I)
        {
            if (FMath::Abs(SendMono[I]) > 1e-7f) { bHasInput = true; break; }
        }
        if (bHasInput) bDirty = true;
        if (!bDirty) return;

        const float SubDt = float(Count) / Rate;
        const float Smooth = ComputeRateEnvCoef(SubDt, PA::ZoneSmoothRateHz);

        const bool bIsUnderpass    = (P.Zone == ESpatialZoneKind::UnderpassBridge) || (P.UnderpassBoost >= 0.14f);
        const bool bIsGrandstand   = (!bIsUnderpass && P.Zone == ESpatialZoneKind::Grandstand);
        const bool bIsForest       = (!bIsUnderpass && P.Zone == ESpatialZoneKind::ForestCorridor);
        const bool bIsConcreteWall = (!bIsUnderpass && P.Zone == ESpatialZoneKind::ConcreteWall);
        const bool bIsArmcoWall    = (!bIsUnderpass && P.Zone == ESpatialZoneKind::ArmcoBarrier);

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

        LeftWallGainSmooth   += Smooth * (TargetWallGainL  - LeftWallGainSmooth);
        RightWallGainSmooth  += Smooth * (TargetWallGainR  - RightWallGainSmooth);
        if (TargetWallGainL > 1e-4f) LeftWallDelaySmooth  += Smooth * (TargetWallDelayL - LeftWallDelaySmooth);
        if (TargetWallGainR > 1e-4f) RightWallDelaySmooth += Smooth * (TargetWallDelayR - RightWallDelaySmooth);

        const float TargetGs = bIsGrandstand ? 1.f : 0.f;
        const float TargetUp = bIsUnderpass ? 1.f
            : FMath::Clamp(P.UnderpassBoost / FMath::Max(TourSound::UnderpassReverbBoostMax, 0.05f), 0.f, 1.f);
        const float TargetFor = bIsForest ? 1.f : 0.f;
        const float TargetVal = (!bIsUnderpass && P.FarAmt > 0.05f)
            ? FMath::Clamp(P.FarAmt * (0.85f + (P.bHasRivals ? 0.15f : 0.f)) * (1.f - 0.95f * P.HoodAmt), 0.f, 1.f)
            : 0.f;

        GrandstandBlend += Smooth * (TargetGs  - GrandstandBlend);
        UnderpassBlend  += Smooth * (TargetUp  - UnderpassBlend);
        ForestBlend     += Smooth * (TargetFor - ForestBlend);
        ValleyBlend     += Smooth * (TargetVal - ValleyBlend);

        // Feedback density per zone (strictly controlled in Open/Close, rich in Underpass/Grandstand/Forest/Valley).
        const float TargetFb = bIsUnderpass ? FA::UnderpassFeedback
            : (bIsGrandstand ? FA::GrandstandFeedback
            : (bIsForest ? FA::ForestFeedback
            : (bIsConcreteWall ? FA::ConcreteFeedback
            : (bIsArmcoWall ? FA::ArmcoFeedback
            : FMath::Lerp(FA::OpenFeedbackClose, FA::OpenFeedbackFar, ValleyBlend)))));
        FeedbackSmooth += Smooth * (TargetFb - FeedbackSmooth);

        // Zone physical absorption cutoff + wet-road specular HF lift (4.2 -> 5.4 kHz on open/wall surfaces).
        float BaseZoneCutoffHz = bIsUnderpass ? PA::UnderpassCutoffHz
            : (bIsForest ? PA::ForestCanopyCutoffHz
            : (bIsGrandstand ? PA::GrandstandCutoffHz
            : (bIsConcreteWall ? PA::ConcreteCutoffHz
            : (bIsArmcoWall ? PA::ArmcoCutoffHz : PA::OpenAirCutoffHz))));
        if (!bIsForest && WetSpecularSmooth > FA::WetMinThreshold)
        {
            const float SpecLiftHz = (FA::WetSpecularWetCutoffHz - FA::WetSpecularDryCutoffHz) * WetSpecularSmooth;
            BaseZoneCutoffHz = FMath::Min(BaseZoneCutoffHz + SpecLiftHz, 6800.f);
        }
        LastEarlyCutoffHz = BaseZoneCutoffHz;
        const float EarlyLpCoef = ComputeOnePoleLpCoef(Rate, BaseZoneCutoffHz);
        const float FdnDampShort = ComputeOnePoleLpCoef(Rate, BaseZoneCutoffHz);
        const float FdnDampLong  = bIsForest ? ForestAirCoef : (bIsUnderpass ? ComputeOnePoleLpCoef(Rate, 1850.f) : ValleyAirCoef);

        // Per-channel output weights (8 coprime lines: 0..3 short/mid early cluster, 4..7 forest/valley late cluster).
        const float WallZoneAdd = (bIsConcreteWall || bIsArmcoWall) ? FA::FdnWallZoneGain : 0.f;
        const float ShortW = FA::FdnBaseOpenGain + WallZoneAdd + FA::FdnValleyShortBoost * ValleyBlend
            + FA::FdnUnderpassGain * UnderpassBlend + FA::FdnGrandstandGain * 0.65f * GrandstandBlend;
        const float MidW   = FA::FdnBaseOpenGain * 0.72f + WallZoneAdd * 0.75f + FA::FdnValleyShortBoost * 0.72f * ValleyBlend
            + FA::FdnUnderpassGain * 0.55f * UnderpassBlend
            + FA::FdnGrandstandGain * GrandstandBlend + FA::FdnForestGain * ForestBlend;
        const float LongW  = FA::FdnValleyGain * ValleyBlend + FA::FdnForestGain * 0.75f * ForestBlend
            + FA::FdnUnderpassGain * 0.22f * UnderpassBlend;
        const float W0 = ShortW * 1.05f, W1 = ShortW * 1.00f;
        const float W2 = MidW   * 0.92f, W3 = MidW   * 0.88f;
        const float W4 = (MidW * 0.45f + LongW * 0.85f), W5 = (MidW * 0.40f + LongW * 0.80f);
        const float W6 = LongW  * 0.90f, W7 = LongW  * 0.78f;

        const int32 WallTapL1 = FMath::Clamp(FMath::RoundToInt(LeftWallDelaySmooth), 48, FA::WallRingSize - 8);
        const int32 WallTapR1 = FMath::Clamp(FMath::RoundToInt(RightWallDelaySmooth), 48, FA::WallRingSize - 8);
        const int32 WallTapL2 = FMath::Clamp(FMath::RoundToInt(LeftWallDelaySmooth * FA::WallSecondTapRatio), 56, FA::WallRingSize - 4);
        const int32 WallTapR2 = FMath::Clamp(FMath::RoundToInt(RightWallDelaySmooth * FA::WallSecondTapRatio), 56, FA::WallRingSize - 4);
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

        // Hoist per-channel ring pointers, masks, delays & 1-pole states into scalar registers for hot-loop speed.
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
        float Lp0 = DampLp[0], Lp1 = DampLp[1], Lp2 = DampLp[2], Lp3 = DampLp[3];
        float Lp4 = DampLp[4], Lp5 = DampLp[5], Lp6 = DampLp[6], Lp7 = DampLp[7];
        float ELpL = EarlyLpL, ELpR = EarlyLpR;
        int32 WCur = WallCursor;
        constexpr int32 WallMask = FA::WallRingSize - 1;
        float BlockEnergy = 0.f;
        const float FbScale = FeedbackSmooth * FA::InvSqrt8;

        for (int32 I = 0; I < Count; ++I)
        {
            const float InSmp = SendMono[I];
            WallRing[WCur] = InSmp;

            // 1) Asymmetric Left & Right wall early reflections + wet road specular ground bounce.
            float EarlyL = 0.f, EarlyR = 0.f;
            if (bUseLeftWall)
            {
                const float WL = (WallRing[(WCur - WallTapL1) & WallMask]
                    + FA::WallSecondTapWeight * WallRing[(WCur - WallTapL2) & WallMask]) * LeftWallGainSmooth;
                EarlyL += WL * FA::WallMainEarWeight;
                EarlyR += WL * FA::WallCrossEarWeight;
            }
            if (bUseRightWall)
            {
                const float WR = (WallRing[(WCur - WallTapR1) & WallMask]
                    + FA::WallSecondTapWeight * WallRing[(WCur - WallTapR2) & WallMask]) * RightWallGainSmooth;
                EarlyR += WR * FA::WallMainEarWeight;
                EarlyL += WR * FA::WallCrossEarWeight;
            }
            if (bUseWetGround)
            {
                EarlyL += WallRing[(WCur - WetTapSmpL) & WallMask] * WetGroundGain;
                EarlyR += WallRing[(WCur - WetTapSmpR) & WallMask] * WetGroundGain;
            }
            WCur = (WCur + 1) & WallMask;
            ELpL += EarlyLpCoef * (EarlyL - ELpL);
            ELpR += EarlyLpCoef * (EarlyR - ELpR);

            // 2) Read 8 mutually coprime delay lines & apply per-channel physical 1-pole damping (unrolled XMM registers).
            Lp0 += FdnDampShort * (B0[(I0 - D0) & M0] - Lp0);
            Lp1 += FdnDampShort * (B1[(I1 - D1) & M1] - Lp1);
            Lp2 += FdnDampShort * (B2[(I2 - D2) & M2] - Lp2);
            Lp3 += FdnDampShort * (B3[(I3 - D3) & M3] - Lp3);
            Lp4 += FdnDampLong  * (B4[(I4 - D4) & M4] - Lp4);
            Lp5 += FdnDampLong  * (B5[(I5 - D5) & M5] - Lp5);
            Lp6 += FdnDampLong  * (B6[(I6 - D6) & M6] - Lp6);
            Lp7 += FdnDampLong  * (B7[(I7 - D7) & M7] - Lp7);

            // 3) Decorrelated stereo tap output from the 8 channels (polarity-matched shortest taps B0/+ and B1/-).
            const float FdnL =  Lp0 * W0 - Lp2 * W2 + Lp4 * W4 - Lp6 * W6 + 0.22f * (-Lp1 * W1 + Lp5 * W5);
            const float FdnR = -Lp1 * W1 + Lp3 * W3 - Lp5 * W5 + Lp7 * W7 + 0.22f * ( Lp0 * W0 - Lp4 * W4);

            // 4) Unitary 8x8 Fast Walsh-Hadamard Butterfly (H8 / sqrt(8): 24 adds/subs + 8 muls, 0 divides).
            const float A0 = Lp0 + Lp1, A1 = Lp0 - Lp1;
            const float A2 = Lp2 + Lp3, A3 = Lp2 - Lp3;
            const float A4 = Lp4 + Lp5, A5 = Lp4 - Lp5;
            const float A6 = Lp6 + Lp7, A7 = Lp6 - Lp7;

            const float X0 = A0 + A2, X1 = A1 + A3, X2 = A0 - A2, X3 = A1 - A3;
            const float X4 = A4 + A6, X5 = A5 + A7, X6 = A4 - A6, X7 = A5 - A7;

            const float InScaled = InSmp * 0.50f;
            B0[I0] = FMath::Clamp( InScaled + (X0 + X4) * FbScale, -1.5f, 1.5f); I0 = (I0 + 1) & M0;
            B1[I1] = FMath::Clamp(-InScaled + (X1 + X5) * FbScale, -1.5f, 1.5f); I1 = (I1 + 1) & M1;
            B2[I2] = FMath::Clamp( InScaled + (X2 + X6) * FbScale, -1.5f, 1.5f); I2 = (I2 + 1) & M2;
            B3[I3] = FMath::Clamp(-InScaled + (X3 + X7) * FbScale, -1.5f, 1.5f); I3 = (I3 + 1) & M3;
            B4[I4] = FMath::Clamp( InScaled + (X0 - X4) * FbScale, -1.5f, 1.5f); I4 = (I4 + 1) & M4;
            B5[I5] = FMath::Clamp(-InScaled + (X1 - X5) * FbScale, -1.5f, 1.5f); I5 = (I5 + 1) & M5;
            B6[I6] = FMath::Clamp( InScaled + (X2 - X6) * FbScale, -1.5f, 1.5f); I6 = (I6 + 1) & M6;
            B7[I7] = FMath::Clamp(-InScaled + (X3 - X7) * FbScale, -1.5f, 1.5f); I7 = (I7 + 1) & M7;

            float SumL = ELpL + FdnL * WetBoost;
            float SumR = ELpR + FdnR * WetBoost;

            if (ContourBlend > 0.05f)
            {
                ContourLpL += ContourLpCoef * (ContourRng.NextSigned() - ContourLpL);
                ContourLpR += ContourLpCoef * (ContourRng.NextSigned() - ContourLpR);
                SumL += ContourLpL * ContourGain;
                SumR += ContourLpR * ContourGain;
            }

            OutL[I] += SumL;
            OutR[I] += SumR;
            BlockEnergy += FMath::Abs(SumL) + FMath::Abs(SumR);
        }

        WriteIdx[0] = I0; WriteIdx[1] = I1; WriteIdx[2] = I2; WriteIdx[3] = I3;
        WriteIdx[4] = I4; WriteIdx[5] = I5; WriteIdx[6] = I6; WriteIdx[7] = I7;
        DampLp[0] = Lp0; DampLp[1] = Lp1; DampLp[2] = Lp2; DampLp[3] = Lp3;
        DampLp[4] = Lp4; DampLp[5] = Lp5; DampLp[6] = Lp6; DampLp[7] = Lp7;
        EarlyLpL = ELpL; EarlyLpR = ELpR;
        WallCursor = WCur;

        if (!bHasInput && BlockEnergy < FA::FdnSilenceEps)
        {
            float TailAbs = FMath::Abs(EarlyLpL) + FMath::Abs(EarlyLpR);
            for (int32 C = 0; C < FA::NumChannels; ++C) TailAbs += FMath::Abs(DampLp[C]);
            if (TailAbs < FA::FdnSilenceEps)
            {
                bDirty = false;
                EarlyLpL = EarlyLpR = OutLpL = OutLpR = 0.f;
                ContourLpL = ContourLpR = 0.f;
                for (int32 C = 0; C < FA::NumChannels; ++C) DampLp[C] = 0.f;
            }
        }
    }

private:
    float Rate = PackAcoustics::NominalSampleRateHz;
    float DelayMem[FdnReverbAcoustics::TotalDelayFloats] = {};
    float WallRing[FdnReverbAcoustics::WallRingSize] = {};
    int32 DelayLen[FdnReverbAcoustics::NumChannels] = { 547, 1039, 1693, 2477, 3581, 4973, 6689, 8831 };
    int32 WriteIdx[FdnReverbAcoustics::NumChannels] = {};
    float DampLp[FdnReverbAcoustics::NumChannels] = {};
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
    float GrandstandBlend = 0.f;
    float UnderpassBlend = 0.f;
    float ForestBlend = 0.f;
    float ValleyBlend = 0.f;
    float FeedbackSmooth = FdnReverbAcoustics::OpenFeedbackClose;
    float WetSpecularSmooth = 0.f;
    float LastEarlyCutoffHz = PackAcoustics::OpenAirCutoffHz;
    float EarlyLpL = 0.f, EarlyLpR = 0.f;
    float OutLpL = 0.f, OutLpR = 0.f;
    FRng ContourRng = { 0x3b81d4a7u };
    float ContourLpL = 0.f, ContourLpR = 0.f;
    bool bDirty = false;
};
}
