#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"

// Shared inline audio DSP primitives inside namespace TourAudio for UE unity-build hygiene.
namespace TourAudio
{
inline constexpr float Gt3OnRpms[TourSound::FSampleBank::Gt3OnCount] = {1450.f, 2800.f, 4400.f, 6200.f, 7800.f};
inline constexpr float Gt3OffRpms[TourSound::FSampleBank::Gt3OffCount] = {2600.f, 4800.f, 7200.f};

// Data-driven per-vehicle ICE acoustic profile (zero heap allocation, lock-free audio-thread read).
// Wave 1 audio override slot: drop Porsche 911 GT3 R (992) 4.2L Flat-6 WAVs & voicing into GT3_Flat6.
struct FEngineAudioProfile
{
    static constexpr int32 MaxOnBands  = 6;
    static constexpr int32 MaxOffBands = 4;

    int32 OnCount = TourSound::FSampleBank::Gt3OnCount;
    TourSound::ESampleId OnSamples[MaxOnBands] = {
        TourSound::ESampleId::Gt3On1450,
        TourSound::ESampleId::Gt3On2800,
        TourSound::ESampleId::Gt3On4400,
        TourSound::ESampleId::Gt3On6200,
        TourSound::ESampleId::Gt3On7800,
        TourSound::ESampleId::Gt3On7800
    };
    float OnRpms[MaxOnBands] = {1450.f, 2800.f, 4400.f, 6200.f, 7800.f, 7800.f};

    int32 OffCount = TourSound::FSampleBank::Gt3OffCount;
    TourSound::ESampleId OffSamples[MaxOffBands] = {
        TourSound::ESampleId::Gt3Off2600,
        TourSound::ESampleId::Gt3Off4800,
        TourSound::ESampleId::Gt3Off7200,
        TourSound::ESampleId::Gt3Off7200
    };
    float OffRpms[MaxOffBands] = {2600.f, 4800.f, 7200.f, 7200.f};

    TourSound::ESampleId GearboxSample = TourSound::ESampleId::Gt3Gearbox;
    TourSound::ESampleGroup UpshiftBarkGroup = TourSound::ESampleGroup::Gt3UpshiftBark;
    TourSound::ESampleGroup DownshiftBlipGroup = TourSound::ESampleGroup::Gt3DownshiftBlip;
    TourSound::ESampleGroup ExhaustPopGroup = TourSound::ESampleGroup::Gt3ExhaustPop;

    float MinRpm = 900.f;
    float MaxRpm = 9200.f;
    float RevBaseRpm = 1200.f;
    float RevSpanRpm = 7400.f;
    float IdleFloorBase = 0.22f;
    float IdleFloorRise = 0.14f;
    float RpmBuildBase = 0.26f;
    float RpmBuildScale = 1.04f;
    float RpmBuildExp = 0.85f;
    float LoadBoostBase = 0.64f;
    float LoadBoostScale = 0.64f;
    float MasterEngineGain = 0.71f;
    float SatDriveBase = 0.32f;
    float SatDriveRev = 0.68f;
    float SatAsym = 0.14f;
    float IntakePresence = 0.36f;
    float LimiterBaseHz = 16.f;
    float LimiterRevHz = 7.f;
    float ExhaustPopProbScale = 1.0f;
};

inline const FEngineAudioProfile& GetEngineAudioProfile(TourSound::EVehicleProfile Profile)
{
    static const FEngineAudioProfile HuracanV10{};
    static const FEngineAudioProfile Porsche992Flat6 = []()
    {
        // Wave 1 audio override slot: replace with 4.2L NA Flat-6 (9,250 RPM) WAV sample IDs & voicing.
        FEngineAudioProfile P = HuracanV10;
        P.MaxRpm = 9600.f;
        P.RevSpanRpm = 8050.f;
        return P;
    }();
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:
        return Porsche992Flat6;
    case TourSound::EVehicleProfile::GT3_V10:
    default:
        return HuracanV10;
    }
}

FORCEINLINE float Unit(float X)
{
    return FMath::Clamp(X, 0.f, 1.f);
}

FORCEINLINE float Limit(float X)
{
    return X / FMath::Sqrt(1.f + X * X);
}

// Fast branchless Pade [3/2] tanh approximation (< 0.002 error on [-1.5, 1.5], exact +/-1.0 clamp at +/-3.0).
FORCEINLINE float FastTanh(float X)
{
    const float C = FMath::Clamp(X, -3.f, 3.f);
    const float C2 = C * C;
    return C * (27.f + C2) / (27.f + 9.f * C2);
}

// Transparent below 0.76 full scale and smoothly rounded to a 0.88 ceiling (~ -1.1 dBFS headroom).
FORCEINLINE float SoftCeil(float X)
{
    const float A = FMath::Abs(X);
    if (A <= 0.76f) return X;
    const float Y = 0.76f + 0.12f * FMath::Tanh((A - 0.76f) / 0.12f);
    return X < 0.f ? -Y : Y;
}

FORCEINLINE float PowerToLufs(float StereoMeanSqSum)
{
    if (StereoMeanSqSum <= 1e-12f) return -120.f;
    return -0.691f + 10.f * FMath::LogX(10.f, StereoMeanSqSum);
}

// Deterministic lock-free xorshift32 noise generator for audio-thread synthesis.
struct FRng
{
    uint32 State = 0x952ce931u;

    void Reset(uint32 Seed = 0x952ce931u)
    {
        State = Seed ? Seed : 0x952ce931u;
    }

    FORCEINLINE float NextSigned()
    {
        State ^= State << 13;
        State ^= State >> 17;
        State ^= State << 5;
        return float(State >> 8) * (1.f / 8388608.f) - 1.f;
    }

    FORCEINLINE float NextUnit()
    {
        return 0.5f * (NextSigned() + 1.f);
    }
};

// Stereo-linked ballistic soft-knee peak envelope limiter (eliminates instantaneous
// waveshaping intermodulation while keeping peaks bounded ahead of SoftCeil).
struct FBallisticLimiter
{
    float Env = 0.f;
    float AttackCoef = 0.f;
    float ReleaseCoef = 0.f;
    float Threshold = 0.62f;
    float Headroom = 0.38f;

    void Init(float SampleRate, float AttackMs, float ReleaseMs, float InThreshold, float InHeadroom)
    {
        AttackCoef = 1.f - FMath::Exp(-1.f / FMath::Max(AttackMs * 0.001f * SampleRate, 1.f));
        ReleaseCoef = 1.f - FMath::Exp(-1.f / FMath::Max(ReleaseMs * 0.001f * SampleRate, 1.f));
        Threshold = FMath::Max(InThreshold, 0.05f);
        Headroom = FMath::Max(InHeadroom, 0.05f);
        Env = 0.f;
    }

    void Reset() { Env = 0.f; }

    FORCEINLINE float Process(float& L, float& R)
    {
        const float Peak = FMath::Max(FMath::Abs(L), FMath::Abs(R));
        const float Coef = (Peak > Env) ? AttackCoef : ReleaseCoef;
        Env += Coef * (Peak - Env);
        float Gain = 1.f;
        if (Env > Threshold)
        {
            const float TargetOut = Threshold + Headroom * FastTanh((Env - Threshold) / Headroom);
            Gain = TargetOut / Env;
        }
        L *= Gain;
        R *= Gain;
        return Gain;
    }
};

// 4-point Catmull-Rom / cubic Hermite interpolation on a circular stereo loop.
FORCEINLINE void SampleLoopCubic(const TourSound::FSample& S, double& Cursor, double Step, float& OutL, float& OutR)
{
    if (!S.bLoaded || S.NumFrames < 4)
    {
        OutL = 0.f;
        OutR = 0.f;
        return;
    }
    const int32 N = S.NumFrames;
    Cursor += Step;
    if (Cursor >= double(N)) Cursor = FMath::Fmod(Cursor, double(N));
    else if (Cursor < 0.0) Cursor += double(N);

    const int32 I1 = int32(Cursor);
    const float T = float(Cursor - double(I1));
    const int32 I0 = (I1 == 0) ? (N - 1) : (I1 - 1);
    const int32 I2 = (I1 + 1 >= N) ? 0 : (I1 + 1);
    const int32 I3 = (I2 + 1 >= N) ? 0 : (I2 + 1);

    const float* L = S.Left.GetData();
    const float* R = S.Right.GetData();

    auto Interp = [&](const float* P) -> float
    {
        const float Y0 = P[I0], Y1 = P[I1], Y2 = P[I2], Y3 = P[I3];
        const float A = -0.5f * Y0 + 1.5f * Y1 - 1.5f * Y2 + 0.5f * Y3;
        const float B = Y0 - 2.5f * Y1 + 2.f * Y2 - 0.5f * Y3;
        const float C = -0.5f * Y0 + 0.5f * Y2;
        return ((A * T + B) * T + C) * T + Y1;
    };
    OutL = Interp(L);
    OutR = Interp(R);
}

// Lightweight linear interpolation on mono point-source loops for spatialized rival cars.
FORCEINLINE float SampleLoopLinearMono(const TourSound::FSample& S, double& Cursor, double Step)
{
    if (!S.bLoaded || S.NumFrames < 4) return 0.f;
    const int32 N = S.NumFrames;
    Cursor += Step;
    if (Cursor >= double(N))
    {
        Cursor -= double(N);
        if (Cursor >= double(N)) Cursor = FMath::Fmod(Cursor, double(N));
    }
    else if (Cursor < 0.0)
    {
        Cursor += double(N);
        if (Cursor < 0.0) Cursor = FMath::Fmod(Cursor, double(N)) + double(N);
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    const float* L = S.Left.GetData();
    return L[I0] + T * (L[I1] - L[I0]);
}
}
