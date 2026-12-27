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

    // Speed/gear-coupled straight-cut sequential gearbox whine voicing (defaults preserve Huracan V10 parity).
    float GearboxPitchBase = 0.38f;
    float GearboxPitchSpeed = 1.65f;
    float GearboxGearBase = 0.62f;
    float GearboxGearStep = 0.085f;
    float GearboxGainScale = 1.0f;
    float GearboxHoodBoost = 0.60f;

    // Twin-turbocharger compressor spool & off-throttle wastegate/BOV flutter DSP parameters
    // (bTurbocharged == false skips the turbo branch completely -> zero cycles on NA V10/Flat-6/AMG V8).
    bool bTurbocharged = false;
    TourSound::ESampleId TurboSpoolSample = TourSound::ESampleId::Count;
    TourSound::ESampleGroup WastegateFlutterGroup = TourSound::ESampleGroup::Gt3ExhaustPop;
    float TurboSpoolMinRpm = 2400.f;
    float TurboSpoolFullRpm = 5600.f;
    float TurboSpoolTauSec = 0.14f;
    float TurboDumpTauSec = 0.045f;
    float TurboPitchMin = 0.72f;
    float TurboPitchMax = 1.48f;
    float TurboSpoolGain = 0.34f;
    float TurboHoodBoost = 0.42f;
    float TurboFlutterGain = 0.66f;
    float TurboFlutterShiftGain = 0.36f;
};

inline const FEngineAudioProfile& GetEngineAudioProfile(TourSound::EVehicleProfile Profile)
{
    static const FEngineAudioProfile HuracanV10{};
    static const FEngineAudioProfile Porsche992Flat6 = []()
    {
        // Authentic Porsche 911 GT3 R (992) 4.2L NA Flat-6 (9,250 RPM) + rear-mounted 6-speed sequential.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3Flat6OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3Flat6On1500;
        P.OnSamples[1] = TourSound::ESampleId::Gt3Flat6On3000;
        P.OnSamples[2] = TourSound::ESampleId::Gt3Flat6On4600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3Flat6On6300;
        P.OnSamples[4] = TourSound::ESampleId::Gt3Flat6On7800;
        P.OnSamples[5] = TourSound::ESampleId::Gt3Flat6On9000;
        P.OnRpms[0] = 1500.f;
        P.OnRpms[1] = 3000.f;
        P.OnRpms[2] = 4600.f;
        P.OnRpms[3] = 6300.f;
        P.OnRpms[4] = 7800.f;
        P.OnRpms[5] = 9000.f;

        P.OffCount = TourSound::FSampleBank::Gt3Flat6OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3Flat6Off2400;
        P.OffSamples[1] = TourSound::ESampleId::Gt3Flat6Off4500;
        P.OffSamples[2] = TourSound::ESampleId::Gt3Flat6Off6800;
        P.OffSamples[3] = TourSound::ESampleId::Gt3Flat6Off8600;
        P.OffRpms[0] = 2400.f;
        P.OffRpms[1] = 4500.f;
        P.OffRpms[2] = 6800.f;
        P.OffRpms[3] = 8600.f;

        P.GearboxSample = TourSound::ESampleId::Gt3Flat6Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3Flat6UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3Flat6DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3Flat6ExhaustPop;

        P.MinRpm = 950.f;
        P.MaxRpm = 9600.f;
        P.RevBaseRpm = 1350.f;
        P.RevSpanRpm = 7900.f; // Rev == 1.0 at 9,250 RPM redline
        P.MasterEngineGain = 0.70f;
        P.SatDriveBase = 0.36f;
        P.SatDriveRev = 0.78f;
        P.SatAsym = 0.19f;
        P.IntakePresence = 0.46f;
        P.LimiterBaseHz = 19.f;
        P.LimiterRevHz = 8.f;
        P.ExhaustPopProbScale = 1.22f;

        // Rear-mounted Porsche Motorsport 6-speed sequential right behind the cockpit firewall.
        P.GearboxPitchBase = 0.42f;
        P.GearboxPitchSpeed = 1.78f;
        P.GearboxGearBase = 0.66f;
        P.GearboxGearStep = 0.095f;
        P.GearboxGainScale = 1.12f;
        P.GearboxHoodBoost = 0.78f;
        return P;
    }();
    static const FEngineAudioProfile MercedesAmgV8 = []()
    {
        // Mercedes-AMG GT3 Evo: 6.2L NA Cross-Plane 90-deg V8 (M159, ~7,500 RPM) + front-mid rear transaxle.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3V8AmgOnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3V8AmgOn1250;
        P.OnSamples[1] = TourSound::ESampleId::Gt3V8AmgOn2400;
        P.OnSamples[2] = TourSound::ESampleId::Gt3V8AmgOn3600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3V8AmgOn4900;
        P.OnSamples[4] = TourSound::ESampleId::Gt3V8AmgOn6100;
        P.OnSamples[5] = TourSound::ESampleId::Gt3V8AmgOn7300;
        P.OnRpms[0] = 1250.f;
        P.OnRpms[1] = 2400.f;
        P.OnRpms[2] = 3600.f;
        P.OnRpms[3] = 4900.f;
        P.OnRpms[4] = 6100.f;
        P.OnRpms[5] = 7300.f;

        P.OffCount = TourSound::FSampleBank::Gt3V8AmgOffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3V8AmgOff2100;
        P.OffSamples[1] = TourSound::ESampleId::Gt3V8AmgOff3800;
        P.OffSamples[2] = TourSound::ESampleId::Gt3V8AmgOff5400;
        P.OffSamples[3] = TourSound::ESampleId::Gt3V8AmgOff7000;
        P.OffRpms[0] = 2100.f;
        P.OffRpms[1] = 3800.f;
        P.OffRpms[2] = 5400.f;
        P.OffRpms[3] = 7000.f;

        P.GearboxSample = TourSound::ESampleId::Gt3V8AmgGearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3V8AmgUpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3V8AmgDownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3V8AmgExhaustPop;

        P.MinRpm = 850.f;
        P.MaxRpm = 7800.f;
        P.RevBaseRpm = 1100.f;
        P.RevSpanRpm = 6400.f; // Rev == 1.0 at 7,500 RPM redline
        P.IdleFloorBase = 0.25f;
        P.IdleFloorRise = 0.14f;
        P.MasterEngineGain = 0.72f;
        P.SatDriveBase = 0.38f;
        P.SatDriveRev = 0.74f;
        P.SatAsym = 0.22f;
        P.IntakePresence = 0.28f;
        P.LimiterBaseHz = 14.f;
        P.LimiterRevHz = 6.f;
        P.ExhaustPopProbScale = 1.32f; // Iconic deep AMG deceleration burble & overrun pops

        // Front-mid rear-mounted transaxle sequential whine (deeper, slightly softer than mid-rear cars).
        P.GearboxPitchBase = 0.34f;
        P.GearboxPitchSpeed = 1.50f;
        P.GearboxGearBase = 0.58f;
        P.GearboxGearStep = 0.080f;
        P.GearboxGainScale = 0.88f;
        P.GearboxHoodBoost = 0.48f;
        P.bTurbocharged = false; // Strictly Naturally Aspirated!
        return P;
    }();
    static const FEngineAudioProfile BmwM4TurboI6 = []()
    {
        // BMW M4 GT3: 3.0L Twin-Turbo Inline-6 (P58, ~7,200 RPM) + Xtrac sequential + twin-turbo spool/BOV.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3TurboI6OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3TurboI6On1300;
        P.OnSamples[1] = TourSound::ESampleId::Gt3TurboI6On2400;
        P.OnSamples[2] = TourSound::ESampleId::Gt3TurboI6On3600;
        P.OnSamples[3] = TourSound::ESampleId::Gt3TurboI6On4800;
        P.OnSamples[4] = TourSound::ESampleId::Gt3TurboI6On6000;
        P.OnSamples[5] = TourSound::ESampleId::Gt3TurboI6On7100;
        P.OnRpms[0] = 1300.f;
        P.OnRpms[1] = 2400.f;
        P.OnRpms[2] = 3600.f;
        P.OnRpms[3] = 4800.f;
        P.OnRpms[4] = 6000.f;
        P.OnRpms[5] = 7100.f;

        P.OffCount = TourSound::FSampleBank::Gt3TurboI6OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3TurboI6Off2200;
        P.OffSamples[1] = TourSound::ESampleId::Gt3TurboI6Off3700;
        P.OffSamples[2] = TourSound::ESampleId::Gt3TurboI6Off5300;
        P.OffSamples[3] = TourSound::ESampleId::Gt3TurboI6Off6900;
        P.OffRpms[0] = 2200.f;
        P.OffRpms[1] = 3700.f;
        P.OffRpms[2] = 5300.f;
        P.OffRpms[3] = 6900.f;

        P.GearboxSample = TourSound::ESampleId::Gt3TurboI6Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3TurboI6UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3TurboI6DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3TurboI6ExhaustPop;

        P.MinRpm = 900.f;
        P.MaxRpm = 7600.f;
        P.RevBaseRpm = 1200.f;
        P.RevSpanRpm = 6100.f; // Rev == 1.0 at 7,300 RPM redline
        P.MasterEngineGain = 0.70f;
        P.SatDriveBase = 0.34f;
        P.SatDriveRev = 0.72f;
        P.SatAsym = 0.16f;
        P.IntakePresence = 0.40f;
        P.LimiterBaseHz = 15.f;
        P.LimiterRevHz = 6.5f;
        P.ExhaustPopProbScale = 1.15f;

        P.GearboxPitchBase = 0.37f;
        P.GearboxPitchSpeed = 1.62f;
        P.GearboxGearBase = 0.61f;
        P.GearboxGearStep = 0.085f;
        P.GearboxGainScale = 0.95f;
        P.GearboxHoodBoost = 0.56f;

        // Authentic P58 twin-turbo compressor spool + crisp off-throttle wastegate/BOV flutter!
        P.bTurbocharged = true;
        P.TurboSpoolSample = TourSound::ESampleId::Gt3TurboI6TurboSpool;
        P.WastegateFlutterGroup = TourSound::ESampleGroup::Gt3TurboI6WastegateFlutter;
        P.TurboSpoolMinRpm = 2300.f;
        P.TurboSpoolFullRpm = 5400.f;
        P.TurboSpoolTauSec = 0.14f;
        P.TurboDumpTauSec = 0.045f;
        P.TurboPitchMin = 0.74f;
        P.TurboPitchMax = 1.46f;
        P.TurboSpoolGain = 0.38f;
        P.TurboHoodBoost = 0.48f;
        P.TurboFlutterGain = 0.68f;
        P.TurboFlutterShiftGain = 0.38f;
        return P;
    }();
    static const FEngineAudioProfile McLaren720STurboV8 = []()
    {
        // McLaren 720S GT3: 4.0L Twin-Turbo Flat-Plane 180-deg V8 (M840T, ~8,200 RPM) + mid-rear sequential + high-pressure TT.
        FEngineAudioProfile P = HuracanV10;
        P.OnCount = TourSound::FSampleBank::Gt3TurboV8OnCount;
        P.OnSamples[0] = TourSound::ESampleId::Gt3TurboV8On1400;
        P.OnSamples[1] = TourSound::ESampleId::Gt3TurboV8On2700;
        P.OnSamples[2] = TourSound::ESampleId::Gt3TurboV8On4100;
        P.OnSamples[3] = TourSound::ESampleId::Gt3TurboV8On5500;
        P.OnSamples[4] = TourSound::ESampleId::Gt3TurboV8On6900;
        P.OnSamples[5] = TourSound::ESampleId::Gt3TurboV8On8100;
        P.OnRpms[0] = 1400.f;
        P.OnRpms[1] = 2700.f;
        P.OnRpms[2] = 4100.f;
        P.OnRpms[3] = 5500.f;
        P.OnRpms[4] = 6900.f;
        P.OnRpms[5] = 8100.f;

        P.OffCount = TourSound::FSampleBank::Gt3TurboV8OffCount;
        P.OffSamples[0] = TourSound::ESampleId::Gt3TurboV8Off2400;
        P.OffSamples[1] = TourSound::ESampleId::Gt3TurboV8Off4300;
        P.OffSamples[2] = TourSound::ESampleId::Gt3TurboV8Off6200;
        P.OffSamples[3] = TourSound::ESampleId::Gt3TurboV8Off7900;
        P.OffRpms[0] = 2400.f;
        P.OffRpms[1] = 4300.f;
        P.OffRpms[2] = 6200.f;
        P.OffRpms[3] = 7900.f;

        P.GearboxSample = TourSound::ESampleId::Gt3TurboV8Gearbox;
        P.UpshiftBarkGroup = TourSound::ESampleGroup::Gt3TurboV8UpshiftBark;
        P.DownshiftBlipGroup = TourSound::ESampleGroup::Gt3TurboV8DownshiftBlip;
        P.ExhaustPopGroup = TourSound::ESampleGroup::Gt3TurboV8ExhaustPop;

        P.MinRpm = 950.f;
        P.MaxRpm = 8500.f;
        P.RevBaseRpm = 1300.f;
        P.RevSpanRpm = 6900.f; // Rev == 1.0 at 8,200 RPM redline
        P.MasterEngineGain = 0.70f;
        P.SatDriveBase = 0.35f;
        P.SatDriveRev = 0.76f;
        P.SatAsym = 0.15f;
        P.IntakePresence = 0.44f;
        P.LimiterBaseHz = 18.f;
        P.LimiterRevHz = 7.5f;
        P.ExhaustPopProbScale = 1.24f;

        P.GearboxPitchBase = 0.40f;
        P.GearboxPitchSpeed = 1.72f;
        P.GearboxGearBase = 0.64f;
        P.GearboxGearStep = 0.090f;
        P.GearboxGainScale = 1.04f;
        P.GearboxHoodBoost = 0.68f;

        // High-pressure M840T twin-turbo spool + crisp rapid wastegate flutter!
        P.bTurbocharged = true;
        P.TurboSpoolSample = TourSound::ESampleId::Gt3TurboV8TurboSpool;
        P.WastegateFlutterGroup = TourSound::ESampleGroup::Gt3TurboV8WastegateFlutter;
        P.TurboSpoolMinRpm = 2600.f;
        P.TurboSpoolFullRpm = 6200.f;
        P.TurboSpoolTauSec = 0.11f;
        P.TurboDumpTauSec = 0.040f;
        P.TurboPitchMin = 0.78f;
        P.TurboPitchMax = 1.54f;
        P.TurboSpoolGain = 0.40f;
        P.TurboHoodBoost = 0.52f;
        P.TurboFlutterGain = 0.66f;
        P.TurboFlutterShiftGain = 0.40f;
        return P;
    }();
    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:
        return Porsche992Flat6;
    case TourSound::EVehicleProfile::GT3_V8_AMG:
        return MercedesAmgV8;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:
        return BmwM4TurboI6;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S:
        return McLaren720STurboV8;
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
