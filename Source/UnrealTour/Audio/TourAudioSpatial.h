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
    float ExhaustDot = 0.f;
    float RadialVelMps = 0.f;
};

struct FSpatialSourceParams
{
    float DistanceM = 100.f;
    float Pan = 0.f;
    float FrontDot = 0.f;
    float ExhaustDot = 0.f;
    float RadialVelMps = 0.f;
    float HoodTrim = 0.f;
    float FarTrim = 0.f;
    float TimbreTilt = 0.f;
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
struct FMicroItdDelay
{
    static constexpr int32 BufSize = 32;
    float Buf[BufSize] = {};
    int32 Cursor = 0;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        Cursor = 0;
    }

    FORCEINLINE void Process(float Input, float DelaySamples, bool bDelayLeft, float& OutL, float& OutR)
    {
        const float Clamped = FMath::Clamp(DelaySamples, 0.f, float(BufSize - 4));
        const int32 IntDelay = int32(Clamped);
        const float Frac = Clamped - float(IntDelay);
        Buf[Cursor] = Input;
        const int32 D0 = (Cursor - IntDelay) & (BufSize - 1);
        const int32 D1 = (D0 - 1) & (BufSize - 1);
        const float Delayed = Buf[D0] + Frac * (Buf[D1] - Buf[D0]);
        Cursor = (Cursor + 1) & (BufSize - 1);
        OutL = bDelayLeft ? Delayed : Input;
        OutR = bDelayLeft ? Input : Delayed;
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

    // Evaluate 3-region hybrid rolloff, directivity, perspective trims, constant-power stereo pan,
    // distance/rear/windscreen air-absorption LPF, Doppler pitch ratio, micro-ITD, and reverb send.
    static FSpatialResult Evaluate(const FSpatialSourceParams& Params, float SampleRate);
};
}
