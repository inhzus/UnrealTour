#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

namespace TourAudio
{
enum class ESpatialCategory : uint8
{
    RivalGT3 = 0,
    RivalEV = 1,
    Impact = 2,
    Scrape = 3,
    Prop = 4
};

// Listener-relative Dual-Anchor geometry computed on the game thread and shared by
// Rivals, Impacts, Scrapes, and Props.
struct FDualAnchorGeometry
{
    float DistanceM = 1000.f;
    float Pan = 0.f;
    float FrontDot = 0.f;
    float ElevationDot = 0.f;
    float ExhaustDot = 0.f;
    float RadialVelMps = 0.f;
};

struct FSpatialSourceParams
{
    float DistanceM = 100.f;
    float Pan = 0.f;
    float FrontDot = 0.f;
    float ElevationDot = 0.f;
    float ExhaustDot = 0.f;
    float RadialVelMps = 0.f;
    float Occlusion = 0.f; // [0..1] Audio 3.0B zero-ray geometric occlusion (0 = unobstructed)
    float HoodTrim = 0.f;
    float FarTrim = 0.f;
    float TimbreTilt = 0.f;
    float MaxResampleStep = 1.f; // > 1.35 caps AirLp cutoff to min(Fc, 0.42 * Rate / Step)
    ESpatialCategory Category = ESpatialCategory::RivalGT3;
};

struct FSpatialResult
{
    float SpatialGain = 0.f;
    float GainL = 0.f;
    float GainR = 0.f;
    float AirLpCoef = 0.5f;
    float AirCutoffHz = 14000.f;
    float DopplerRatio = 1.f;
    float ItdDelaySamples = 0.f;
    float ReverbSend = 0.f;
    bool bDelayLeft = false;
};

// Fixed-size 32-sample fractional micro-ITD delay line (up to ~0.42 ms on farther ear).
// Tracks signed interaural delay continuously through 0.0 so pan polarity flips across center
// never produce a multi-sample phase discontinuity click.
struct FMicroItdDelay
{
    static constexpr int32 BufSize = 32;
    float Buf[BufSize] = {};
    int32 Cursor = 0;
    float CurSignedDelay = 0.f;
    bool bInitialized = false;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        Cursor = 0;
        CurSignedDelay = 0.f;
        bInitialized = false;
    }

    FORCEINLINE void Process(float Input, float DelaySamples, bool bDelayLeft, float& OutL, float& OutR)
    {
        const float TargetSigned = FMath::Clamp(DelaySamples, 0.f, float(BufSize - 4)) * (bDelayLeft ? 1.f : -1.f);
        if (!bInitialized)
        {
            CurSignedDelay = TargetSigned;
            bInitialized = true;
        }
        else
        {
            // Slew-limited signed delay (~1.4 samples/ms @ 48 kHz) guarantees zero-crossing continuity.
            constexpr float MaxStepPerSample = 0.03f;
            CurSignedDelay += FMath::Clamp(TargetSigned - CurSignedDelay, -MaxStepPerSample, MaxStepPerSample);
        }
        const float AbsDelay = FMath::Abs(CurSignedDelay);
        const int32 IntDelay = int32(AbsDelay);
        const float Frac = AbsDelay - float(IntDelay);
        Buf[Cursor] = Input;
        const int32 D0 = (Cursor - IntDelay) & (BufSize - 1);
        const int32 D1 = (D0 - 1) & (BufSize - 1);
        const float Delayed = Buf[D0] + Frac * (Buf[D1] - Buf[D0]);
        Cursor = (Cursor + 1) & (BufSize - 1);
        const bool bLeft = (CurSignedDelay >= 0.f);
        OutL = bLeft ? Delayed : Input;
        OutR = bLeft ? Input : Delayed;
    }
};

// Unified Dual-Anchor 3D Spatializer shared across Rivals, Impacts, Scrapes, and Props.
struct FSpatializer
{
    static constexpr float PanBlendNearM = 15.f;
    static constexpr float PanBlendFarM = 30.f;
    static constexpr float PlateauDistM = 7.0f;
    static constexpr float MidFieldExponent = 0.70f;
    static constexpr float RivalCullStartM = 120.f;
    static constexpr float RivalCullEndM = 200.f;
    static constexpr float EventCullStartM = 100.f;
    static constexpr float EventCullEndM = 145.f;
    static constexpr float MonoPanRmsComp = 1.41421356f; // +3.01 dB mono-pan-vs-stereo-ego RMS parity
    static constexpr float BaseCloseCalib = 0.77f;       // Calibrated -3.5 dB Close Chase rival-vs-ego SNR @ 5 m

    // Dual-Anchor geometry: distance/directivity anchored at FocusPos (0% chase boom),
    // pan origin smoothly blended from FocusPos (d < 15 m) to CamPos (d > 30 m),
    // Doppler line-of-sight anchored at CamPos.
    static FDualAnchorGeometry ComputeDualAnchorGeometry(
        const FVector& SourcePosCm,
        const FVector& SourceVelMps,
        const FVector& SourceForward,
        const FVector& FocusPosCm,
        const FVector& CamPosCm,
        const FRotator& CamRot,
        const FVector& ListenerVelMps);

    // Single-source-of-truth Doppler pitch ratio for all spatialized voices (approaching > 1, receding < 1).
    static FORCEINLINE float ComputeDopplerRatio(float RadialVelMps)
    {
        const float Closing = FMath::Clamp(FMath::IsFinite(RadialVelMps) ? RadialVelMps : 0.f, -95.f, 95.f);
        return FMath::Clamp(343.f / (343.f - Closing), 0.72f, 1.38f);
    }

    // Evaluate 3-region hybrid rolloff, directivity, perspective trims, constant-power stereo pan,
    // distance/rear/windscreen air-absorption LPF, Doppler pitch ratio, micro-ITD, and reverb send.
    static FSpatialResult Evaluate(const FSpatialSourceParams& Params, float SampleRate);
};

// Audio 3.0 Wave 3.0B Pillar 4: Phase-safe stereo rotation for Tires, Brakes, and Aero Crosswind
// when CameraYawRelRad rotates (Look-Back cleanly swaps L/R; side-orbit smoothly narrows without phase inversion).
// Strictly 0-cost bypassed when |CameraYawRelRad| <= 0.04 rad!
FORCEINLINE void RotateStereoByCameraYaw(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count, float CameraYawRelRad)
{
    if (FMath::Abs(CameraYawRelRad) <= 0.04f || Count <= 0) return;
    const float CosYaw = FMath::Cos(CameraYawRelRad);
    const float WSameRaw = 0.5f * (1.f + CosYaw);
    const float WSwapRaw = 0.5f * (1.f - CosYaw);
    // Gentle constant-power blend so decorrelated stereo doesn't dip at +/-90 deg while mono stays unity.
    const float EnergyNorm = 1.f / FMath::Sqrt(FMath::Max(WSameRaw * WSameRaw + WSwapRaw * WSwapRaw, 0.25f));
    const float Scale = 0.5f + 0.5f * EnergyNorm;
    const float WSame = WSameRaw * Scale;
    const float WSwap = WSwapRaw * Scale;
    for (int32 I = 0; I < Count; ++I)
    {
        const float L = BufL[I];
        const float R = BufR[I];
        BufL[I] = WSame * L + WSwap * R;
        BufR[I] = WSame * R + WSwap * L;
    }
}
}
