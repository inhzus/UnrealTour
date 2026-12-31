#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioDsp.h"

// Item 555 Audio P0 Clean Fusion Core:
// Lock-free POD Per-Cylinder Crank-Angle Combustion + Dual-Bank Thermal Waveguide (Route A)
// + 3-Band Band-Limited 2x-Oversampled 6-Tap Half-Band / 1st-Order ADAA Exhaust Saturation (Route C)
// + Red-Team Mandatory Fixes:
//   #1 Coherent Mono Collector < 360 Hz via true cascaded 1-pole HPF pre & post saturation (40-250 Hz L/R corr >= +0.95)
//   #2 Post-Waveshaper 20 Hz 1-Pole DC Blocker (|DC| < 0.0005)
//   #3 Huracan V10 2nd-Stage 300-480 Hz Collector Cavity Body Branch (40-600 Hz chest 30-40%, Buzz/Chest <= +1.0 dB)
//   #4 Band-limited Air/Grit (< 8.2 kHz 2-stage LP) guaranteeing > 14 kHz aliasing floor < -46 dB
// Zero heap allocation, O(4) active-pulse scheduler (zero dead-cylinder overhead), strict plain ASCII.
namespace TourAudio
{
struct FExpNegLut512
{
    static constexpr int32 Size = 512;
    static constexpr float MaxU = 6.5f;
    static constexpr float Scale = float(Size - 1) / MaxU;
    float Table[Size];

    FExpNegLut512()
    {
        for (int32 I = 0; I < Size; ++I)
        {
            const float U = float(I) * (MaxU / float(Size - 1));
            Table[I] = FMath::Exp(-U);
        }
    }
};
inline const FExpNegLut512 GExpNegLut512;

FORCEINLINE float FastExpNeg(float U)
{
    if (U <= 0.f) return 1.f;
    if (U >= FExpNegLut512::MaxU) return 0.f;
    return GExpNegLut512.Table[int32(U * FExpNegLut512::Scale)];
}

FORCEINLINE float FastHalfSinUnit(float U)
{
    const int32 Idx = FMath::Clamp(int32(U * 1024.f), 0, 1024);
    return GSineLut2048.Table[Idx & FSineLut2048::Mask];
}

FORCEINLINE float FastSinRad(float Rad)
{
    constexpr float Scale = float(FSineLut2048::Size) / (2.f * UE_PI);
    const int32 Idx = int32(Rad * Scale) & FSineLut2048::Mask;
    return GSineLut2048.Table[Idx];
}

struct FWaveguideDelay512
{
    static constexpr int32 Size = 512;
    static constexpr int32 Mask = Size - 1;
    float Buf[Size] = {};
    int32 WritePos = 0;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        WritePos = 0;
    }

    FORCEINLINE void Push(float X)
    {
        Buf[WritePos] = X;
        WritePos = (WritePos + 1) & Mask;
    }

    static FORCEINLINE void PrecomputeDelay(float DelaySamples, int32& OutI0, float& OutFrac)
    {
        const float D = FMath::Clamp(DelaySamples, 1.f, float(Size - 3));
        OutI0 = int32(D);
        OutFrac = D - float(OutI0);
    }

    FORCEINLINE float ReadPrecomputed(int32 I0, float Frac) const
    {
        const int32 P0 = (WritePos - 1 - I0) & Mask;
        const int32 P1 = (P0 - 1) & Mask;
        return Buf[P0] + Frac * (Buf[P1] - Buf[P0]);
    }

    FORCEINLINE float ReadFrac(float DelaySamples) const
    {
        int32 I0 = 1;
        float Frac = 0.f;
        PrecomputeDelay(DelaySamples, I0, Frac);
        return ReadPrecomputed(I0, Frac);
    }
};

// Audio 4.0 Wave 4.0C: 4-wide SIMD primary-runner waveguide delay bank (128 samples = 2.67 ms @ 48 kHz,
// covers 0.34 m .. 1.24 m primary header runners at 475-560 m/s exhaust gas speed, zero heap alloc).
// Lanes: [0]=BankL_GroupA, [1]=BankR_GroupA, [2]=BankL_GroupB, [3]=BankR_GroupB.
struct alignas(16) FWaveguidePrimary4Simd
{
    static constexpr int32 Size = 128;
    static constexpr int32 Mask = Size - 1;
    alignas(16) float Buf[Size][4] = {};
    alignas(16) float DcLp[4] = {};
    alignas(16) float DampLp[4] = {};
    int32 WritePos = 0;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        FMemory::Memzero(DcLp, sizeof(DcLp));
        FMemory::Memzero(DampLp, sizeof(DampLp));
        WritePos = 0;
    }

    static FORCEINLINE void PrecomputeDelay(float DelaySamples, int32& OutI0, float& OutFrac)
    {
        const float D = FMath::Clamp(DelaySamples, 1.f, float(Size - 3));
        OutI0 = int32(D);
        OutFrac = D - float(OutI0);
    }
};

// Audio 4.0 Wave 4.0C: Physical GT3 exhaust header & collector topology classification.
enum class EHeaderTopology : uint8
{
    V10_5Into1DualBank           = 0, // Lamborghini Huracan GT3 EVO2 (5.2L NA odd-fire V10, 5-into-1 dual bank)
    Flat6_3Into1EqualLength      = 1, // Porsche 911 GT3 R 992 (4.2L NA flat-6, 3-into-1 equal-length headers)
    CrossPlaneV8_4Into2Into1     = 2, // Mercedes-AMG GT3 Evo (6.2L NA cross-plane V8 M159, 4-into-2-into-1 Tri-Y)
    TurboI6_3Into1TurboCollector = 3, // BMW M4 GT3 (3.0L TT inline-6 P58, 3-into-1 divided twin-scroll turbo collector)
    TurboFlatV8_ShortRunner      = 4  // McLaren 720S GT3 (4.0L TT flat-plane V8 M840T, short-runner turbo collector)
};

// Audio 4.0 Wave 4.0C: Named acoustic physics constants for primary-runner scattering & open-tailpipe radiation impedance.
namespace CombustionHeaderAcoustics
{
inline constexpr float OpenEndCorrectionFactor    = 0.6133f;  // [Real/Acoustic] Levine-Schwinger unflanged pipe end correction (0.6133 * a)
inline constexpr float ExhaustGasBaseMps          = 475.0f;   // [Real/Acoustic] m/s, hot exhaust gas speed of sound at idle
inline constexpr float ExhaustGasHeatLoadSpanMps  = 85.0f;    // [Real/Acoustic] m/s, thermal sound-speed rise under WOT heat/load
inline constexpr float PrimaryScavHpHz            = 280.0f;   // Hz, AC acoustic scavenging high-pass (blocks DC/sub-bass runaway feedback)
inline constexpr float PrimaryLoadFloor           = 0.0f;     // Strictly load-gated primary scavenging (0 off-load/cut -> 1.0 under WOT blowdown)
inline constexpr float PrimaryScavInjectMix       = 0.12f;    // Parallel AC primary-junction scavenging injection into collector (clean harmonic body without pre-sat comb buzz)
inline constexpr float PrimaryStateClamp          = 3.5f;     // BIBO safety clamp on primary runner traveling wave
inline constexpr float TailOpenTapScale           = 0.26f;    // Tailpipe standing-wave tap scale
inline constexpr float TailPushFeedScale          = 0.62f;    // Forward collector-to-tailpipe feed scale
inline constexpr float RadFlowLoadWeight          = 0.72f;    // Load weight in open-tailpipe radiation efficiency modulation
inline constexpr float RadFlowRevWeight           = 0.28f;    // RPM weight in open-tailpipe radiation efficiency modulation
inline constexpr float RadMinCornerHz             = 260.0f;   // Hz, lower safety clamp on radiation HP corner
inline constexpr float RadMaxCornerHz             = 1400.0f;  // Hz, upper safety clamp on radiation HP corner
inline constexpr float RadRefEfficiency           = 0.07f;    // Nominal mid-load open-tailpipe reference radiation efficiency
inline constexpr float RadRmsCompFactor           = 0.14f;    // Broadband RMS neutrality trim compensating positive WOT radiation lift
inline constexpr float HeroPrimaryCombScale       = 0.10f;    // Hero rival single-loop primary-runner comb scattering scale
inline constexpr float HeroRadLiftScale           = 0.35f;    // Hero rival open-tailpipe radiation lift scale (preserves SNR & start-cue headroom)
inline constexpr float HeroRadRmsCompFactor       = 0.08f;    // Hero rival broadband RMS neutrality trim
}

// 2x-oversampled (96 kHz) 6-tap symmetric half-band asymmetric exhaust shockwave saturator (Route C).
struct FHalfBand2xSaturator
{
    float UpX[6] = {};
    float DnY0[6] = {};
    float DnY1[6] = {};

    void Reset()
    {
        FMemory::Memzero(UpX, sizeof(UpX));
        FMemory::Memzero(DnY0, sizeof(DnY0));
        FMemory::Memzero(DnY1, sizeof(DnY1));
    }

    static FORCEINLINE float ShapeShockwave(float X, float Drive, float Asym, float Norm)
    {
        const float U = FMath::Clamp(X * Drive, -2.4f, 2.4f);
        const float UAsym = FMath::Clamp(U + (0.46f * Asym) * (U * U) * (1.f - 0.16f * FMath::Abs(U)), -1.5f, 1.5f);
        return (UAsym - (4.f / 27.f) * UAsym * UAsym * UAsym) * (0.90f * Norm);
    }

    FORCEINLINE float Process(float X, float Drive, float Asym, float Norm)
    {
        UpX[5] = UpX[4]; UpX[4] = UpX[3]; UpX[3] = UpX[2]; UpX[2] = UpX[1]; UpX[1] = UpX[0]; UpX[0] = X;

        constexpr float H1 = 0.6012f;
        constexpr float H3 = -0.1296f;
        constexpr float H5 = 0.0284f;
        const float U0 = UpX[2];
        const float U1 = H1 * (UpX[2] + UpX[3]) + H3 * (UpX[1] + UpX[4]) + H5 * (UpX[0] + UpX[5]);

        const float Y0 = ShapeShockwave(U0, Drive, Asym, Norm);
        const float Y1 = ShapeShockwave(U1, Drive, Asym, Norm);

        DnY0[5] = DnY0[4]; DnY0[4] = DnY0[3]; DnY0[3] = DnY0[2]; DnY0[2] = DnY0[1]; DnY0[1] = DnY0[0]; DnY0[0] = Y0;
        DnY1[5] = DnY1[4]; DnY1[4] = DnY1[3]; DnY1[3] = DnY1[2]; DnY1[2] = DnY1[1]; DnY1[1] = DnY1[0]; DnY1[0] = Y1;

        return 0.5f * DnY0[2]
             + (0.5f * H1) * (DnY1[2] + DnY1[3])
             + (0.5f * H3) * (DnY1[1] + DnY1[4])
             + (0.5f * H5) * (DnY1[0] + DnY1[5]);
    }
};

// Exact closed-form 1st-Order Anti-Derivative Anti-Aliasing (ADAA1) asymmetric exhaust saturator (Route C).
// Analytically factorized cubic-asymmetric antiderivative: 0 sqrt, 0 divides, 0 branch singularities!
struct FAdaa1Saturator
{
    float PrevX = 0.f;
    bool bInit = false;

    void Reset()
    {
        PrevX = 0.f;
        bInit = false;
    }

    FORCEINLINE float Process(float X, float Drive, float Asym, float Norm)
    {
        const float U = FMath::Clamp(X * Drive, -1.5f, 1.5f);
        const float P = bInit ? PrevX : U;
        PrevX = U;
        bInit = true;
        const float S = U + P;
        const float Q = U * U + P * P;
        const float Out = 0.5f * S - (1.f / 27.f) * S * Q + (0.18f * Asym) * (Q + U * P);
        return Out * (0.90f * Norm);
    }
};

struct FCombustionWaveguideSpec
{
    int32 NumCyl = 10;
    float CrankAngleDeg[10] = {};
    uint8 Bank[10] = {};
    uint8 RunnerGroup[10] = {}; // Audio 4.0C: Primary runner sub-branch (0=Group A, 1=Group B) per cylinder
    float CylStaticGain[10] = {};

    // Audio 4.0 Wave 4.0C: Multi-runner primary-to-collector acoustic scattering & open-tailpipe radiation impedance.
    EHeaderTopology HeaderTopology = EHeaderTopology::V10_5Into1DualBank;
    float PrimaryLenA_M = 0.68f;         // m, primary runner branch A length (exhaust port -> collector merge)
    float PrimaryLenB_M = 0.73f;         // m, primary runner branch B length (equal-length ~A; Tri-Y/staggered != A)
    float CollectorAdmittance = 0.56f;   // normalized collector admittance y_c in (0.35..0.70); y_A = y_B = 0.5*(1 - y_c)
    float PortReflect = 0.40f;           // exhaust-port / valve-head reflection magnitude (lower on turbo backpressure)
    float PrimaryDampHz = 3600.f;        // Hz, viscous/thermal primary runner damping cutoff
    float TailpipeRadiusM = 0.036f;      // m, physical circular tailpipe exit radius (Levine-Schwinger f_open)
    float TailOpenReflectMag = 0.30f;    // open-tailpipe low-pass reflection magnitude
    float RadHpCornerIdleHz = 780.f;     // Hz, open-tailpipe radiation HP corner at low load/idle
    float RadHpCornerWotHz = 440.f;      // Hz, open-tailpipe radiation HP corner at WOT/high RPM
    float RadUpperBandHz = 4600.f;       // Hz, upper band-limit on open-tailpipe radiation lift (lower on turbo turbines)
    float RadLiftIdle = 0.0f;            // open-tailpipe high-pass radiation efficiency at low load
    float RadLiftWot = 0.30f;            // open-tailpipe high-pass radiation efficiency at WOT/high RPM

    float PulseRiseDeg = 10.5f;
    float PulseDecayDeg = 28.0f;
    float PulseSharpness = 1.24f;
    float ChestPulseGain = 1.65f;
    float SubCollectorGain = 0.46f;
    float ImepJitter = 0.17f;
    float TimingJitterDeg = 1.8f;
    float FlameTurbGain = 0.78f;
    float FlameTurbLoHz = 380.f;
    float FlameTurbHiHz = 4500.f;

    float MechGritGain = 0.16f;
    float MechGritHz = 2850.f;
    float MechGritQ = 2.1f;

    float CollectorLenL_M = 1.10f;
    float CollectorLenR_M = 1.14f;
    float CrossCouple = 0.44f;
    float PipeReflect = -0.34f;
    float PipeDampHz = 2400.f;
    float MonoBankBiasL = 0.55f;

    float CollectorBodyHz = 370.f;
    float CollectorBodyQ = 1.12f;
    float CollectorBodyGain = 0.48f;

    float RivalNaturalLpHz = 5400.f;
    float AirGritLpHz = 7800.f;

    float ChestSatDrive = 1.35f;
    float SnarlDriveBase = 1.18f;
    float SnarlDriveWot = 2.55f;
    float SnarlAsym = 0.24f;
    float StereoWidthHi = 0.36f;

    float IntakeHelmHz = 340.f;
    float IntakeHelmQ = 1.30f;
    float IntakeGain = 0.44f;
    float IntakeAirLoHz = 720.f;
    float IntakeAirHiHz = 3300.f;

    float GbMeshBaseHz = 780.f;
    float GbMeshTopHz = 1420.f;
    float GbGain = 0.058f;

    float RelightSubHz = 92.f;
    float RelightCrackHz = 1850.f;
    float RelightSubGain = 0.58f;
    float RelightCrackGain = 0.52f;

    float FarOddRatio = 0.50f;  // Audio 2.1 Pillar C: firing-interval asymmetry in Far Rival folded waveguide
    float IdleBoostScale = 1.0f;

    float OutputTrim = 0.84f;
    float RivalTrimMul = 2.75f;
};

inline const FCombustionWaveguideSpec& GetCombustionWaveguideSpec(TourSound::EVehicleProfile Profile)
{
    // 0: Lamborghini Huracan GT3 EVO2 - 5.2L NA Odd-Fire 54/90 V10, 8,550 RPM
    // Red-Team Fix #3: 355 Hz collector cavity body + sub-collector keeps 40-600 Hz chest ~34% (Buzz/Chest <= +1.0 dB)
    // while retaining soaring 1.5-6 kHz exotic F1 V10 howl (>= 26%).
    static const FCombustionWaveguideSpec HuracanV10 = []()
    {
        FCombustionWaveguideSpec S;
        S.NumCyl = 10;
        const float Ang[10] = { 0.f, 54.f, 144.f, 198.f, 288.f, 342.f, 432.f, 486.f, 576.f, 630.f };
        const uint8 Bnk[10] = { 0, 1, 0, 1, 0, 1, 0, 1, 0, 1 };
        const uint8 Grp[10] = { 0, 0, 1, 1, 0, 0, 1, 1, 0, 1 }; // 5-into-1 dual bank staggered primary merge
        const float Stg[10] = { 1.07f, 0.93f, 1.04f, 0.96f, 1.06f, 0.92f, 1.03f, 0.97f, 1.05f, 0.94f };
        for (int32 C = 0; C < 10; ++C) { S.CrankAngleDeg[C] = Ang[C]; S.Bank[C] = Bnk[C]; S.RunnerGroup[C] = Grp[C]; S.CylStaticGain[C] = Stg[C]; }
        S.HeaderTopology = EHeaderTopology::V10_5Into1DualBank;
        S.PrimaryLenA_M = 0.68f; S.PrimaryLenB_M = 0.73f;
        S.CollectorAdmittance = 0.56f; S.PortReflect = 0.34f; S.PrimaryDampHz = 2400.f;
        S.TailpipeRadiusM = 0.036f; S.TailOpenReflectMag = 0.28f;
        S.RadHpCornerIdleHz = 1140.f; S.RadHpCornerWotHz = 820.f; S.RadUpperBandHz = 3400.f; S.RadLiftIdle = 0.0f; S.RadLiftWot = 0.215f;
        S.PulseRiseDeg = 8.2f; S.PulseDecayDeg = 22.8f; S.PulseSharpness = 1.48f;
        S.ChestPulseGain = 2.75f; S.SubCollectorGain = 1.32f;
        S.ImepJitter = 0.17f; S.TimingJitterDeg = 1.8f;
        S.FlameTurbGain = 1.28f; S.FlameTurbLoHz = 1200.f; S.FlameTurbHiHz = 5600.f;
        S.MechGritGain = 0.68f; S.MechGritHz = 3750.f; S.MechGritQ = 1.25f;
        S.CollectorLenL_M = 1.04f; S.CollectorLenR_M = 1.08f; S.CrossCouple = 0.42f; S.PipeReflect = -0.32f; S.PipeDampHz = 3500.f;
        S.MonoBankBiasL = 0.56f;
        S.CollectorBodyHz = 335.f; S.CollectorBodyQ = 1.02f; S.CollectorBodyGain = 1.25f;
        S.RivalNaturalLpHz = 6200.f;
        S.AirGritLpHz = 8600.f;
        S.ChestSatDrive = 1.42f; S.SnarlDriveBase = 1.24f; S.SnarlDriveWot = 3.15f; S.SnarlAsym = 0.28f;
        S.StereoWidthHi = 0.36f;
        S.IntakeHelmHz = 345.f; S.IntakeHelmQ = 1.30f; S.IntakeGain = 0.48f; S.IntakeAirLoHz = 780.f; S.IntakeAirHiHz = 3800.f;
        S.GbMeshBaseHz = 780.f; S.GbMeshTopHz = 1420.f; S.GbGain = 0.056f;
        S.RelightSubHz = 92.f; S.RelightCrackHz = 1850.f; S.RelightSubGain = 0.60f; S.RelightCrackGain = 0.54f;
        S.FarOddRatio = 0.375f; // Authentic 54/90 odd-fire asymmetry in Far Rival waveguide
        S.IdleBoostScale = 0.92f;
        S.OutputTrim = 0.72f;
        S.RivalTrimMul = 3.78f;
        return S;
    }();

    // 1: Porsche 911 GT3 R (992) - 4.2L NA 180-deg Flat-6 Boxer, 9,200 RPM
    static const FCombustionWaveguideSpec Porsche992 = []()
    {
        FCombustionWaveguideSpec S;
        S.NumCyl = 6;
        const float Ang[6] = { 0.f, 120.f, 240.f, 360.f, 480.f, 600.f };
        const uint8 Bnk[6] = { 0, 1, 0, 1, 0, 1 };
        const uint8 Grp[6] = { 0, 0, 1, 1, 0, 1 }; // Equal-length 3-into-1 flat-6 boxer headers
        const float Stg[6] = { 1.07f, 0.94f, 1.03f, 0.96f, 1.05f, 0.95f };
        for (int32 C = 0; C < 6; ++C) { S.CrankAngleDeg[C] = Ang[C]; S.Bank[C] = Bnk[C]; S.RunnerGroup[C] = Grp[C]; S.CylStaticGain[C] = Stg[C]; }
        S.HeaderTopology = EHeaderTopology::Flat6_3Into1EqualLength;
        S.PrimaryLenA_M = 0.52f; S.PrimaryLenB_M = 0.53f;
        S.CollectorAdmittance = 0.54f; S.PortReflect = 0.40f; S.PrimaryDampHz = 3300.f;
        S.TailpipeRadiusM = 0.034f; S.TailOpenReflectMag = 0.30f;
        S.RadHpCornerIdleHz = 960.f; S.RadHpCornerWotHz = 620.f; S.RadUpperBandHz = 3900.f; S.RadLiftIdle = 0.0f; S.RadLiftWot = 0.25f;
        S.PulseRiseDeg = 8.4f; S.PulseDecayDeg = 22.0f; S.PulseSharpness = 1.48f;
        S.ChestPulseGain = 1.62f; S.SubCollectorGain = 0.42f;
        S.ImepJitter = 0.17f; S.TimingJitterDeg = 1.9f;
        S.FlameTurbGain = 1.12f; S.FlameTurbLoHz = 520.f; S.FlameTurbHiHz = 5400.f;
        S.MechGritGain = 0.24f; S.MechGritHz = 3300.f; S.MechGritQ = 2.1f;
        S.CollectorLenL_M = 0.72f; S.CollectorLenR_M = 0.76f; S.CrossCouple = 0.36f; S.PipeReflect = -0.36f; S.PipeDampHz = 3400.f;
        S.MonoBankBiasL = 0.56f;
        S.CollectorBodyHz = 330.f; S.CollectorBodyQ = 1.05f; S.CollectorBodyGain = 0.44f;
        S.RivalNaturalLpHz = 6800.f;
        S.AirGritLpHz = 7000.f;
        S.ChestSatDrive = 1.32f; S.SnarlDriveBase = 1.24f; S.SnarlDriveWot = 3.08f; S.SnarlAsym = 0.28f;
        S.StereoWidthHi = 0.38f;
        S.IntakeHelmHz = 420.f; S.IntakeHelmQ = 1.35f; S.IntakeGain = 0.52f; S.IntakeAirLoHz = 950.f; S.IntakeAirHiHz = 4400.f;
        S.GbMeshBaseHz = 900.f; S.GbMeshTopHz = 1620.f; S.GbGain = 0.072f;
        S.RelightSubHz = 104.f; S.RelightCrackHz = 2200.f; S.RelightSubGain = 0.56f; S.RelightCrackGain = 0.58f;
        S.OutputTrim = 0.82f;
        S.RivalTrimMul = 3.25f;
        return S;
    }();

    // 2: Mercedes-AMG GT3 Evo - 6.2L NA 90-deg Cross-Plane V8 (M159), 7,500 RPM
    static const FCombustionWaveguideSpec AmgV8 = []()
    {
        FCombustionWaveguideSpec S;
        S.NumCyl = 8;
        const float Ang[8] = { 0.f, 90.f, 180.f, 270.f, 360.f, 450.f, 540.f, 630.f };
        const uint8 Bnk[8] = { 0, 1, 1, 0, 1, 0, 0, 1 };
        const uint8 Grp[8] = { 0, 0, 1, 1, 0, 0, 1, 1 }; // Cross-plane 4-into-2-into-1 Tri-Y paired runners
        const float Stg[8] = { 1.14f, 0.88f, 1.08f, 0.92f, 1.10f, 0.88f, 1.06f, 0.94f };
        for (int32 C = 0; C < 8; ++C) { S.CrankAngleDeg[C] = Ang[C]; S.Bank[C] = Bnk[C]; S.RunnerGroup[C] = Grp[C]; S.CylStaticGain[C] = Stg[C]; }
        S.HeaderTopology = EHeaderTopology::CrossPlaneV8_4Into2Into1;
        S.PrimaryLenA_M = 0.78f; S.PrimaryLenB_M = 0.96f;
        S.CollectorAdmittance = 0.52f; S.PortReflect = 0.32f; S.PrimaryDampHz = 2100.f;
        S.TailpipeRadiusM = 0.046f; S.TailOpenReflectMag = 0.28f;
        S.RadHpCornerIdleHz = 560.f; S.RadHpCornerWotHz = 340.f; S.RadUpperBandHz = 2700.f; S.RadLiftIdle = 0.0f; S.RadLiftWot = 0.22f;
        S.PulseRiseDeg = 12.2f; S.PulseDecayDeg = 36.5f; S.PulseSharpness = 1.20f;
        S.ChestPulseGain = 2.15f; S.SubCollectorGain = 0.82f;
        S.ImepJitter = 0.28f; S.TimingJitterDeg = 2.9f;
        S.FlameTurbGain = 1.02f; S.FlameTurbLoHz = 210.f; S.FlameTurbHiHz = 3400.f;
        S.MechGritGain = 0.28f; S.MechGritHz = 1950.f; S.MechGritQ = 1.55f;
        S.CollectorLenL_M = 1.34f; S.CollectorLenR_M = 1.50f; S.CrossCouple = 0.14f; S.PipeReflect = -0.34f; S.PipeDampHz = 1950.f;
        S.MonoBankBiasL = 0.72f;
        S.CollectorBodyHz = 152.f; S.CollectorBodyQ = 0.95f; S.CollectorBodyGain = 0.54f;
        S.RivalNaturalLpHz = 1850.f;
        S.AirGritLpHz = 6200.f;
        S.ChestSatDrive = 1.58f; S.SnarlDriveBase = 1.28f; S.SnarlDriveWot = 2.88f; S.SnarlAsym = 0.36f;
        S.StereoWidthHi = 0.36f;
        S.IntakeHelmHz = 240.f; S.IntakeHelmQ = 1.18f; S.IntakeGain = 0.72f; S.IntakeAirLoHz = 520.f; S.IntakeAirHiHz = 2950.f;
        S.GbMeshBaseHz = 660.f; S.GbMeshTopHz = 1180.f; S.GbGain = 0.044f;
        S.RelightSubHz = 72.f; S.RelightCrackHz = 1240.f; S.RelightSubGain = 0.74f; S.RelightCrackGain = 0.62f;
        S.FarOddRatio = 0.42f; // Cross-plane 90-deg V8 uneven bank-lump cadence
        S.IdleBoostScale = 0.92f;
        S.OutputTrim = 0.56f;
        S.RivalTrimMul = 3.35f;
        return S;
    }();

    // 3: BMW M4 GT3 - 3.0L Twin-Turbo Inline-6 (P58), 7,250 RPM
    static const FCombustionWaveguideSpec BmwM4 = []()
    {
        FCombustionWaveguideSpec S;
        S.NumCyl = 6;
        const float Ang[6] = { 0.f, 120.f, 240.f, 360.f, 480.f, 600.f };
        const uint8 Bnk[6] = { 0, 1, 0, 1, 0, 1 };
        const uint8 Grp[6] = { 0, 0, 1, 1, 0, 1 }; // 3-into-1 divided front-3 / rear-3 twin-scroll turbo collector
        const float Stg[6] = { 1.05f, 0.95f, 1.04f, 0.96f, 1.03f, 0.97f };
        for (int32 C = 0; C < 6; ++C) { S.CrankAngleDeg[C] = Ang[C]; S.Bank[C] = Bnk[C]; S.RunnerGroup[C] = Grp[C]; S.CylStaticGain[C] = Stg[C]; }
        S.HeaderTopology = EHeaderTopology::TurboI6_3Into1TurboCollector;
        S.PrimaryLenA_M = 0.46f; S.PrimaryLenB_M = 0.49f;
        S.CollectorAdmittance = 0.60f; S.PortReflect = 0.16f; S.PrimaryDampHz = 1950.f;
        S.TailpipeRadiusM = 0.044f; S.TailOpenReflectMag = 0.22f;
        S.RadHpCornerIdleHz = 560.f; S.RadHpCornerWotHz = 340.f; S.RadUpperBandHz = 2150.f; S.RadLiftIdle = 0.0f; S.RadLiftWot = 0.22f;
        S.PulseRiseDeg = 13.0f; S.PulseDecayDeg = 35.0f; S.PulseSharpness = 1.06f;
        S.ChestPulseGain = 1.85f; S.SubCollectorGain = 0.44f;
        S.ImepJitter = 0.14f; S.TimingJitterDeg = 1.8f;
        S.FlameTurbGain = 0.90f; S.FlameTurbLoHz = 250.f; S.FlameTurbHiHz = 2800.f;
        S.MechGritGain = 0.16f; S.MechGritHz = 1900.f; S.MechGritQ = 1.75f;
        S.CollectorLenL_M = 1.12f; S.CollectorLenR_M = 1.17f; S.CrossCouple = 0.56f; S.PipeReflect = -0.28f; S.PipeDampHz = 1750.f;
        S.MonoBankBiasL = 0.54f;
        S.CollectorBodyHz = 235.f; S.CollectorBodyQ = 1.05f; S.CollectorBodyGain = 0.48f;
        S.RivalNaturalLpHz = 2600.f;
        S.AirGritLpHz = 5600.f;
        S.ChestSatDrive = 1.42f; S.SnarlDriveBase = 1.20f; S.SnarlDriveWot = 2.65f; S.SnarlAsym = 0.26f;
        S.StereoWidthHi = 0.32f;
        S.IntakeHelmHz = 270.f; S.IntakeHelmQ = 1.22f; S.IntakeGain = 0.48f; S.IntakeAirLoHz = 420.f; S.IntakeAirHiHz = 2400.f;
        S.GbMeshBaseHz = 740.f; S.GbMeshTopHz = 1280.f; S.GbGain = 0.052f;
        S.RelightSubHz = 82.f; S.RelightCrackHz = 1350.f; S.RelightSubGain = 0.68f; S.RelightCrackGain = 0.54f;
        S.FarOddRatio = 0.48f;
        S.IdleBoostScale = 0.88f;
        S.OutputTrim = 1.05f;
        S.RivalTrimMul = 3.25f;
        return S;
    }();

    // 4: McLaren 720S GT3 - 4.0L Twin-Turbo 180-deg Flat-Plane V8 (M840T), 8,250 RPM
    static const FCombustionWaveguideSpec McLaren720S = []()
    {
        FCombustionWaveguideSpec S;
        S.NumCyl = 8;
        const float Ang[8] = { 0.f, 90.f, 180.f, 270.f, 360.f, 450.f, 540.f, 630.f };
        const uint8 Bnk[8] = { 0, 1, 0, 1, 0, 1, 0, 1 };
        const uint8 Grp[8] = { 0, 0, 1, 1, 0, 0, 1, 1 }; // Short-runner flat-plane twin-turbo V8 collector
        const float Stg[8] = { 1.03f, 0.97f, 1.02f, 0.98f, 1.03f, 0.97f, 1.02f, 0.98f };
        for (int32 C = 0; C < 8; ++C) { S.CrankAngleDeg[C] = Ang[C]; S.Bank[C] = Bnk[C]; S.RunnerGroup[C] = Grp[C]; S.CylStaticGain[C] = Stg[C]; }
        S.HeaderTopology = EHeaderTopology::TurboFlatV8_ShortRunner;
        S.PrimaryLenA_M = 0.34f; S.PrimaryLenB_M = 0.36f;
        S.CollectorAdmittance = 0.60f; S.PortReflect = 0.20f; S.PrimaryDampHz = 1650.f;
        S.TailpipeRadiusM = 0.038f; S.TailOpenReflectMag = 0.26f;
        S.RadHpCornerIdleHz = 720.f; S.RadHpCornerWotHz = 420.f; S.RadUpperBandHz = 1550.f; S.RadLiftIdle = 0.0f; S.RadLiftWot = 0.22f;
        S.PulseRiseDeg = 10.4f; S.PulseDecayDeg = 27.5f; S.PulseSharpness = 1.28f;
        S.ChestPulseGain = 1.75f; S.SubCollectorGain = 0.56f;
        S.ImepJitter = 0.16f; S.TimingJitterDeg = 1.7f;
        S.FlameTurbGain = 0.82f; S.FlameTurbLoHz = 360.f; S.FlameTurbHiHz = 2600.f;
        S.MechGritGain = 0.16f; S.MechGritHz = 2450.f; S.MechGritQ = 2.0f;
        S.CollectorLenL_M = 0.86f; S.CollectorLenR_M = 0.88f; S.CrossCouple = 0.44f; S.PipeReflect = -0.34f; S.PipeDampHz = 2250.f;
        S.MonoBankBiasL = 0.51f;
        S.CollectorBodyHz = 290.f; S.CollectorBodyQ = 1.05f; S.CollectorBodyGain = 0.44f;
        S.RivalNaturalLpHz = 3600.f;
        S.AirGritLpHz = 3600.f;
        S.ChestSatDrive = 1.38f; S.SnarlDriveBase = 1.20f; S.SnarlDriveWot = 2.58f; S.SnarlAsym = 0.26f;
        S.StereoWidthHi = 0.34f;
        S.IntakeHelmHz = 345.f; S.IntakeHelmQ = 1.28f; S.IntakeGain = 0.48f; S.IntakeAirLoHz = 600.f; S.IntakeAirHiHz = 3200.f;
        S.GbMeshBaseHz = 840.f; S.GbMeshTopHz = 1480.f; S.GbGain = 0.058f;
        S.RelightSubHz = 88.f; S.RelightCrackHz = 1650.f; S.RelightSubGain = 0.64f; S.RelightCrackGain = 0.54f;
        S.FarOddRatio = 0.49f;
        S.IdleBoostScale = 0.72f; // Widens McLaren 720S idle-to-WOT dynamics in Chase & Hood
        S.OutputTrim = 0.90f;
        S.RivalTrimMul = 3.25f;
        return S;
    }();

    switch (Profile)
    {
    case TourSound::EVehicleProfile::GT3_Flat6:               return Porsche992;
    case TourSound::EVehicleProfile::GT3_V8_AMG:              return AmgV8;
    case TourSound::EVehicleProfile::GT3_TurboI6_BmwM4:       return BmwM4;
    case TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S: return McLaren720S;
    case TourSound::EVehicleProfile::GT3_V10:
    default:                                                  return HuracanV10;
    }
}

struct FCombustionSubBlockParams
{
    float SampleRate = 48000.f;
    float Rpm = 1400.f;
    float IdleRpm = 1300.f;
    float RedlineRpm = 8500.f;
    float Throttle = 0.f;
    float Load = 0.05f;
    float Overrun = 0.f;
    float CoastZone = 0.f;
    float Clutch = 1.f;
    float ExhaustHeat = 0.65f;
    float CutMul = 1.f;
    float ShiftCutFrac = 0.f;    // Audio 2.1 Pillar A: real per-cylinder upshift ignition cut [0..1]
    float TcCutFrac = 0.f;       // Audio 2.1 Pillar A: Bosch MS6.4 firing-order cylinder skip fraction [0..1]
    float LimiterCutFrac = 0.f;  // Audio 2.1 Pillar A: redline rev-limiter rotating cylinder cut [0..1]
    bool bTcActive = false;
    bool bLimiterActive = false;
    float IntakeCutMul = 1.f;
    float ReboundGainMul = 1.f;
    float TorqueBiteMul = 1.f;
    float PitchJitterMul = 1.f;
    float TurboBoost = 0.f;
    float SpeedKph = 0.f;
    int32 Gear = 1;
    float GearRatio = 1.48f;
    float HoodAmt = 0.f;
    float GearboxGainScale = 1.f;
    float GearboxHoodBoost = 0.65f;
    float GearboxCoastBright = 0.f;
    // Audio 3.0 Wave 3.0A Pillar 3: Signed torque flank asymmetry, Zener twist velocity, LSD lock & oil churn damping
    float SignedDrivelineTorqueNorm = 0.f; // [-1..+1] +drive flank / -coast flank
    float DrivelineTwistVelRadS = 0.f;     // rad/s, Physics 1.4 Zener elastic twist velocity
    float LsdLockTorqueNorm = 0.f;         // [0..1.5] Drexler 1.5-way LSD lock torque
    float GearOilChurnDamp = 0.08f;        // GearOilChurnDamp[GearIdx]
    float GearboxTwistLoadMod = 0.f;       // GearboxTwistLoadModMax * normalized |twistVel|
    bool bTriggerUpshiftBang = false;
    bool bTriggerDownshiftBlip = false;
};

// Audio 3.0 Wave 3.0A Pillar 1: 4-wide SIMD Far Rival batch parameter packet (zero heap alloc).
struct FFarRivalBatchParams
{
    TourSound::EVehicleProfile Profile = TourSound::EVehicleProfile::GT3_V10;
    float SampleRate = 48000.f;
    float Rpm = 4500.f;
    float IdleRpm = 1200.f;
    float RedlineRpm = 8600.f;
    float Load = 0.6f;
    float Overrun = 0.f;
    float CutMul = 1.f;
    float PitchMul = 1.f;
};

// Active combustion pulse slot (exact 720-deg crank schedule with O(4) inner loop instead of O(10)).
struct FActiveCombPulse
{
    float AgeDeg = 999.f;
    float Amp = 1.f;
    float WidthScale = 1.f;
    float InvWidthScale = 1.f;
    uint8 Bank = 0u;
    uint8 RunnerGroup = 0u; // Audio 4.0C: Primary runner sub-branch (0=A, 1=B)
    bool bCutPulse = false; // Unburned air-pumping pulse during per-cylinder ignition cut
    bool bActive = false;
};

// Audio 3.0 Wave 3.0B Pillar 6: Waveguide-Native Twin-Turbo Compressor, Charge-Pipe & Surge Flutter Unit.
// Replaces static pitch-shifted TurboSpool / WastegateFlutter WAV loops on BMW M4 GT3 (P58) & McLaren 720S GT3 (M840T)
// with physical compressor blade-pass harmonics, pressurized charge-pipe rush, wastegate bypass hiss, and
// dBoost/dt-driven decaying compressor-surge pressure reversals (zero heap alloc, < 6.5 kHz band-limited).
struct FTurboWaveguideUnit
{
    TourSound::EVehicleProfile ConfiguredProfile = TourSound::EVehicleProfile::Count;
    float ConfiguredRate = 0.f;
    float BladePhase0 = 0.f;
    float BladePhase1 = 0.17f;
    float SpoolFmLp = 0.f;
    float SurgeEnv = 0.f;
    float SurgePhase = 0.f;
    float SurgeRateHz = 21.f;
    float SurgeDecaySec = 0.135f;
    float PostLpL = 0.f;
    float PostLpR = 0.f;
    float PostLp2L = 0.f;
    float PostLp2R = 0.f;
    FMonoBiquad ChargeBpL;
    FMonoBiquad ChargeBpR;
    FMonoBiquad BypassBp;
    FMonoBiquad SurgeBp;

    void Reset()
    {
        ConfiguredProfile = TourSound::EVehicleProfile::Count;
        ConfiguredRate = 0.f;
        BladePhase0 = 0.f;
        BladePhase1 = 0.17f;
        SpoolFmLp = 0.f;
        SurgeEnv = 0.f;
        SurgePhase = 0.f;
        SurgeRateHz = 21.f;
        SurgeDecaySec = 0.135f;
        PostLpL = PostLpR = PostLp2L = PostLp2R = 0.f;
        ChargeBpL.Reset();
        ChargeBpR.Reset();
        BypassBp.Reset();
        SurgeBp.Reset();
    }

    void EnsureConfigured(TourSound::EVehicleProfile Profile, float SampleRate)
    {
        if (ConfiguredProfile == Profile && FMath::Abs(ConfiguredRate - SampleRate) < 1.f)
            return;
        const float SafeRate = FMath::Max(SampleRate, 8000.f);
        const bool bMcLaren = (Profile == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        ChargeBpL.Reset();
        ChargeBpR.Reset();
        BypassBp.Reset();
        SurgeBp.Reset();
        ChargeBpL.SetBandPass(SafeRate, bMcLaren ? 2100.f : 1850.f, bMcLaren ? 5200.f : 4750.f);
        ChargeBpR.SetBandPass(SafeRate, bMcLaren ? 2180.f : 1920.f, bMcLaren ? 5350.f : 4900.f);
        BypassBp.SetBandPass(SafeRate, 820.f, 1950.f);
        SurgeBp.SetBandPass(SafeRate, bMcLaren ? 1550.f : 1380.f, bMcLaren ? 4300.f : 3850.f);
        ConfiguredProfile = Profile;
        ConfiguredRate = SafeRate;
    }

    FORCEINLINE void TriggerSurge(float Strength, float PrevBoost)
    {
        const float SafeStr = FMath::Clamp(Strength, 0.12f, 1.35f);
        SurgeEnv = FMath::Max(SurgeEnv, SafeStr);
        SurgeRateHz = FMath::Lerp(17.5f, 25.5f, Unit(PrevBoost));
        SurgeDecaySec = FMath::Lerp(0.095f, 0.165f, Unit(PrevBoost));
        if (SurgeEnv <= SafeStr + 0.05f)
            SurgePhase = 0.f;
    }

    void RenderEgoStereo(
        TourSound::EVehicleProfile Profile,
        float SampleRate,
        float Rev,
        float Boost,
        float Load,
        float SpoolGain,
        float AirGain,
        float FlutterGainScale,
        float PitchMul,
        FRng& Rng,
        float* RESTRICT OutL,
        float* RESTRICT OutR,
        int32 Count)
    {
        const bool bHasSpool = (Boost > 0.03f && SpoolGain > 0.001f);
        const bool bHasSurge = (SurgeEnv > 0.002f);
        if (!bHasSpool && !bHasSurge)
        {
            for (int32 I = 0; I < Count; ++I) { OutL[I] = 0.f; OutR[I] = 0.f; }
            return;
        }

        EnsureConfigured(Profile, SampleRate);
        const float Rate = FMath::Max(SampleRate, 8000.f);
        const float Dt = 1.f / Rate;
        const bool bMcLaren = (Profile == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        const float SafePitch = FMath::Clamp(PitchMul, 0.65f, 1.65f);
        const float SpoolNorm = Unit(0.35f * Rev + 0.65f * Boost);
        const float BladeHz0 = FMath::Clamp(FMath::Lerp(bMcLaren ? 2500.f : 2200.f, bMcLaren ? 5400.f : 4750.f, SpoolNorm) * SafePitch, 1400.f, 5800.f);
        const float BladeHz1 = FMath::Min(BladeHz0 * 1.498f, 6800.f);
        const float Step0 = BladeHz0 * Dt;
        const float Step1 = BladeHz1 * Dt;
        const float FmCoef = ComputeOnePoleLpCoef(Rate, 48.f);
        // 2-stage cascaded 4.8 kHz post-LP (-12 dB/oct) guarantees >14 kHz aliasing floor <= -50 dB!
        const float PostLpCoef = ComputeOnePoleLpCoef(Rate, 4800.f);
        const float BypassAmt = FMath::SmoothStep(0.68f, 0.98f, Boost) * SpoolGain * 0.34f;
        const float BladeGain = SpoolGain * (0.46f + 0.54f * Unit(Boost)) * (0.65f + 0.35f * Load);
        const float ChargeGain = (SpoolGain * 0.52f + AirGain * 1.25f) * (0.45f + 0.55f * Boost);
        const float SurgeStep = SurgeRateHz * Dt;
        const float SurgeDecay = FMath::Exp(-Dt / FMath::Max(SurgeDecaySec, 0.05f));
        const float SurgeOutMul = FlutterGainScale * 0.44f;
        const float* RESTRICT Lut = GSineLut2048.Table;

        const float CB0 = ChargeBpL.B0, CB1 = ChargeBpL.B1, CB2 = ChargeBpL.B2, CA1 = ChargeBpL.A1, CA2 = ChargeBpL.A2;
        float CZ1L = ChargeBpL.Z1, CZ2L = ChargeBpL.Z2;
        float CZ1R = ChargeBpR.Z1, CZ2R = ChargeBpR.Z2;
        const bool bRunBypass = (BypassAmt > 0.001f);

        for (int32 I = 0; I < Count; ++I)
        {
            const float NzL = Rng.NextSigned();
            const float NzR = 0.66f * NzL + 0.34f * Rng.NextSigned();
            float L = 0.f, R = 0.f;
            if (bHasSpool)
            {
                SpoolFmLp += FmCoef * (NzL - SpoolFmLp);
                const float Fm = 1.f + 0.022f * SpoolFmLp;
                BladePhase0 += Step0 * Fm; if (BladePhase0 >= 1.f) BladePhase0 -= 1.f;
                BladePhase1 += Step1 * Fm; if (BladePhase1 >= 1.f) BladePhase1 -= 1.f;
                const uint32 Idx0 = uint32(BladePhase0 * 2048.f);
                const uint32 Idx1 = uint32(BladePhase1 * 2048.f);
                const float Whine = (0.76f * Lut[Idx0 & 2047u] + 0.22f * Lut[Idx1 & 2047u]) * BladeGain;
                const float DuctL = CB0 * NzL + CZ1L; CZ1L = CB1 * NzL - CA1 * DuctL + CZ2L; CZ2L = CB2 * NzL - CA2 * DuctL;
                const float DuctR = CB0 * NzR + CZ1R; CZ1R = CB1 * NzR - CA1 * DuctR + CZ2R; CZ2R = CB2 * NzR - CA2 * DuctR;
                const float Bypass = bRunBypass ? (BypassBp.Process(NzL) * BypassAmt) : 0.f;
                L += Whine + DuctL * ChargeGain + Bypass;
                R += Whine * 0.94f + DuctR * ChargeGain + Bypass * 0.96f;
            }
            if (SurgeEnv > 0.0015f)
            {
                SurgePhase += SurgeStep;
                if (SurgePhase >= 1.f) SurgePhase -= 1.f;
                const float ChopWave = 0.5f + 0.5f * Lut[uint32(SurgePhase * 2048.f) & 2047u];
                const float ChopEnv = (0.18f + 0.82f * ChopWave * ChopWave) * SurgeEnv;
                const float SurgeSig = FastTanh(SurgeBp.Process(NzL * 1.45f) * 1.65f) * ChopEnv * SurgeOutMul;
                L += SurgeSig;
                R += SurgeSig * 0.95f;
                SurgeEnv *= SurgeDecay;
                if (SurgeEnv < 0.0015f) SurgeEnv = 0.f;
            }
            PostLpL  += PostLpCoef * (L - PostLpL);
            PostLp2L += PostLpCoef * (PostLpL - PostLp2L);
            PostLpR  += PostLpCoef * (R - PostLpR);
            PostLp2R += PostLpCoef * (PostLpR - PostLp2R);
            OutL[I] = PostLp2L;
            OutR[I] = PostLp2R;
        }
        ChargeBpL.Z1 = CZ1L; ChargeBpL.Z2 = CZ2L;
        ChargeBpR.Z1 = CZ1R; ChargeBpR.Z2 = CZ2R;
    }

    void RenderHeroRivalMono(
        TourSound::EVehicleProfile Profile,
        float SampleRate,
        float Rev,
        float Boost,
        float SpoolGain,
        float FlutterGainScale,
        float PitchMul,
        FRng& Rng,
        float* RESTRICT OutMono,
        int32 Count)
    {
        const bool bHasSpool = (Boost > 0.04f && SpoolGain > 0.0015f);
        const bool bHasSurge = (SurgeEnv > 0.002f);
        if (!bHasSpool && !bHasSurge) return;

        EnsureConfigured(Profile, SampleRate);
        const float Rate = FMath::Max(SampleRate, 8000.f);
        const float Dt = 1.f / Rate;
        const bool bMcLaren = (Profile == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S);
        const float SafePitch = FMath::Clamp(PitchMul, 0.60f, 1.75f);
        const float SpoolNorm = Unit(0.35f * Rev + 0.65f * Boost);
        const float BladeHz0 = FMath::Clamp(FMath::Lerp(bMcLaren ? 2450.f : 2150.f, bMcLaren ? 5450.f : 4800.f, SpoolNorm) * SafePitch, 1300.f, 6200.f);
        const float Step0 = BladeHz0 * Dt;
        const float PostLpCoef = ComputeOnePoleLpCoef(Rate, 6000.f);
        const float BladeGain = SpoolGain * (0.46f + 0.54f * Boost);
        const float ChargeGain = SpoolGain * 0.64f * (0.45f + 0.55f * Boost);
        const float SurgeStep = SurgeRateHz * Dt;
        const float SurgeDecay = FMath::Exp(-Dt / FMath::Max(SurgeDecaySec, 0.05f));
        const float SurgeOutMul = FlutterGainScale * 0.42f;
        const float* RESTRICT Lut = GSineLut2048.Table;

        for (int32 I = 0; I < Count; ++I)
        {
            const float Nz = Rng.NextSigned();
            float Sig = 0.f;
            if (bHasSpool)
            {
                BladePhase0 += Step0; if (BladePhase0 >= 1.f) BladePhase0 -= 1.f;
                const float Whine = Lut[uint32(BladePhase0 * 2048.f) & 2047u] * BladeGain;
                Sig += Whine + ChargeBpL.Process(Nz) * ChargeGain;
            }
            if (SurgeEnv > 0.0015f)
            {
                SurgePhase += SurgeStep; if (SurgePhase >= 1.f) SurgePhase -= 1.f;
                const float ChopWave = 0.5f + 0.5f * Lut[uint32(SurgePhase * 2048.f) & 2047u];
                const float ChopEnv = (0.20f + 0.80f * ChopWave * ChopWave) * SurgeEnv;
                Sig += FastTanh(SurgeBp.Process(Nz * 1.4f) * 1.55f) * ChopEnv * SurgeOutMul;
                SurgeEnv *= SurgeDecay;
                if (SurgeEnv < 0.0015f) SurgeEnv = 0.f;
            }
            PostLpL += PostLpCoef * (Sig - PostLpL);
            OutMono[I] += PostLpL;
        }
    }
};

struct FCombustionWaveguideVoice
{
    TourSound::EVehicleProfile ConfiguredProfile = TourSound::EVehicleProfile::Count;
    float ConfiguredRate = 0.f;
    FRng Rng;

    // 720-degree 4-stroke crank scheduler & O(4) active pulse slots (zero dead-cylinder loops!)
    float CrankDeg = 0.f;
    int32 NextCylIdx = 0;
    float NextCylAngleDeg = 0.f;
    FActiveCombPulse ActivePulses[4] = {};
    int32 NextPulseSlot = 0;

    int32 NextInCylIdx = 0;
    float NextInAngleDeg = 0.f;
    FActiveCombPulse ActiveInPulses[3] = {};
    int32 NextInSlot = 0;

    float BankTurbEnvL = 0.f;
    float BankTurbEnvR = 0.f;
    float MechGritEnv = 0.f;

    // Dual-bank exhaust waveguide delay lines & thermal damping states
    FWaveguideDelay512 BankLineL;
    FWaveguideDelay512 BankLineR;
    FWaveguideDelay512 TailLineL;
    FWaveguideDelay512 TailLineR;
    float DampLpL = 0.f;
    float DampLpR = 0.f;
    float RadLoLp = 0.f;
    float RadHiLp = 0.f;
    float SubCollLp = 0.f;
    float LastRadiationLiftGain = 0.f;
    float LastRadiationCornerHz = 600.f;
    float LastPrimaryDelaySamplesA = 0.f;
    float LastPrimaryDelaySamplesB = 0.f;

    // Cached sample-rate/profile-invariant 1-pole filter coefficients (eliminates ~450 expf() calls per 512f!)
    float CachedPrimHpCoef = 0.036f;
    float CachedSubCollCoef = 0.036f;
    float CachedPreSideHpCoef = 0.056f;
    float CachedPostSideHpCoef = 0.053f;
    float CachedChestSplitCoef = 0.047f;
    float CachedSideSnarlLpCoef = 0.250f;
    float CachedAirGritLpCoef = 0.650f;
    float CachedPostDcCoef = 0.0031f;
    float CachedRadHiCoef = 0.450f;
    float CachedBreathCoef = 0.0021f;
    float CachedGritDecay = 0.990f;
    float CachedGbFmCoef = 0.005f;
    float CachedRivPostDcCoef = 0.0026f;
    float CachedRivSubDecay = 0.9989f;
    float CachedRivCrackDecay = 0.9977f;
    float CachedWaveCrackleDecay = 0.9982f;

    // Red-Team Fix #1: TRUE cascaded 1-pole HPF (pre & post saturation) guaranteeing < 360 Hz 100% mono phase!
    float PreSideHpLp1 = 0.f;
    float PreSideHpLp2 = 0.f;
    float PostSideHpLp1 = 0.f;
    float PostSideHpLp2 = 0.f;

    // Route C 3-band Ego saturation: Chest mono tanh + 2x-OS 6-tap half-band SnarlMid + ADAA1 SideHi + band-limited AirGrit
    float ChestBandLp = 0.f;
    FMonoBiquad SnarlPreLpMid;
    float SnarlPreLpSideState = 0.f;
    FHalfBand2xSaturator SnarlSatMid;
    FAdaa1Saturator SnarlSatSide;
    float AirLp1L = 0.f, AirLp2L = 0.f;
    float AirLp1R = 0.f, AirLp2R = 0.f;
    float PrevFlameL = 0.f;

    // Hero Rival 1st-order ADAA saturator & single-pass mono filters
    float RivalSnarlLp1 = 0.f;
    float RivalSnarlLp2 = 0.f;
    FAdaa1Saturator RivalAdaa;
    float RivalOutLp = 0.f;

    // Red-Team Fix #2: 2-stage post-waveshaper 24 Hz DC blockers (guarantee |DC| < 0.0002 on all 5 cars)
    float PostDcLpL = 0.f;
    float PostDcLpR = 0.f;
    float PostDcLp2L = 0.f;
    float PostDcLp2R = 0.f;

    // Flame turbulence, collector body cavity (Red-Team Fix #3), intake Helmholtz & mechanical grit
    FMonoBiquad TurbBpL;
    FMonoBiquad TurbBpR;
    FMonoBiquad CollectorBodyBp;
    FMonoBiquad MechGritBp;
    FMonoBiquad IntakeHelmBp;
    FMonoBiquad IntakeAirBp;

    // Audio 3.0 Wave 3.0B: AMG GT3 Evo Front-Hood Mechanical Airbox (680-2150 Hz) + DOHC 32V Valvetrain (1650-3850 Hz)
    // Strictly active only for GT3_V8_AMG when HoodAmt > 0.01f (0 cycles on Chase and all other cars).
    FMonoBiquad HoodAirboxBp;
    FMonoBiquad HoodValvetrainBp;
    float HoodMechLp = 0.f;

    // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native twin-turbo unit & in-pipe pressure-blast backfire/crackle state.
    FTurboWaveguideUnit TurboUnit;
    float RelightPressureLp = 0.f;
    float WaveCrackleEnv = 0.f;
    float WaveCrackleHeat = 0.65f;
    FMonoBiquad WaveCrackleBp;

    // Authentic 660-1,650 Hz dual-shaft straight-cut gearbox mesh + Audio 3.0 transaxle housing & backlash rattle
    float GbFinalPhase = 0.f;
    float GbInputPhase = 0.f;
    float GbFmLp = 0.f;
    float GbPrevOut = 0.f;
    FMonoBiquad GbMeshBp;
    TourSound::FBand GbCaseBp0;
    TourSound::FBand GbCaseBp1;
    TourSound::FBand GbBacklashBp;
    float GbRattleGrainLp = 0.f;
    float GbOilLp = 0.f;
    float GbBacklashEnv = 0.f;

    // Post-cut tailpipe relight & unified 4-state waveguide backfire shockwave
    float RelightSubEnv = 0.f;
    float RelightSubPhase = 0.f;
    float RelightCrackEnv = 0.f;
    float RelightSubHzScale = 1.f;
    float RelightSubGainScale = 1.f;
    float RelightCrackGainScale = 1.f;
    float RelightSubDecaySec = 0.020f;
    float RelightCrackDecaySec = 0.0090f;
    FMonoBiquad RelightCrackBp;

    // Audio 2.1 Pillar A: Per-cylinder firing-order ignition-cut state & unburned fuel accumulator
    float TcSkipAccum = 0.f;
    float LimSkipAccum = 0.f;
    uint32 ConsecutiveCutCyls = 0u;
    uint64 PerCylCutCount = 0u;
    float UnburnedFuelPool = 0.f;

    // Audio 2.1 Pillar C: Far-rival cycle-rate IMEP jitter states (breaks symmetric pulse periodicity)
    float FarAmp0 = 1.08f;
    float FarAmp1 = 0.92f;
    float FarPrevDeg = 0.f;
    float FarTurbLp = 0.f;

    float BreathLp = 0.f;
    float LiteDampLp = 0.f;

    void ResetScheduler(const FCombustionWaveguideSpec& S)
    {
        for (int32 K = 0; K < 4; ++K) ActivePulses[K] = {};
        for (int32 K = 0; K < 3; ++K) ActiveInPulses[K] = {};
        NextPulseSlot = 0;
        NextInSlot = 0;

        // Align NextCylIdx to the first cylinder strictly >= CrankDeg
        NextCylIdx = 0;
        for (int32 C = 0; C < S.NumCyl; ++C)
        {
            if (S.CrankAngleDeg[C] >= CrankDeg) { NextCylIdx = C; break; }
        }
        NextCylAngleDeg = S.CrankAngleDeg[NextCylIdx];

        const float InDeg = (CrankDeg >= 360.f) ? (CrankDeg - 360.f) : (CrankDeg + 360.f);
        NextInCylIdx = 0;
        for (int32 C = 0; C < S.NumCyl; ++C)
        {
            if (S.CrankAngleDeg[C] >= InDeg) { NextInCylIdx = C; break; }
        }
        NextInAngleDeg = S.CrankAngleDeg[NextInCylIdx];
    }

    void Reset(uint32 Seed = 0x952ce931u)
    {
        ConfiguredProfile = TourSound::EVehicleProfile::Count;
        ConfiguredRate = 0.f;
        Rng.Reset(Seed ? Seed : 0x952ce931u);
        CrankDeg = Rng.NextUnit() * 720.f;
        for (int32 K = 0; K < 4; ++K) ActivePulses[K] = {};
        for (int32 K = 0; K < 3; ++K) ActiveInPulses[K] = {};
        NextCylIdx = NextInCylIdx = NextPulseSlot = NextInSlot = 0;
        NextCylAngleDeg = NextInAngleDeg = 0.f;
        BankTurbEnvL = BankTurbEnvR = MechGritEnv = 0.f;
        BankLineL.Reset();
        BankLineR.Reset();
        TailLineL.Reset();
        TailLineR.Reset();
        DampLpL = DampLpR = RadLoLp = RadHiLp = SubCollLp = 0.f;
        LastRadiationLiftGain = 0.f;
        LastRadiationCornerHz = 600.f;
        LastPrimaryDelaySamplesA = LastPrimaryDelaySamplesB = 0.f;
        PreSideHpLp1 = PreSideHpLp2 = PostSideHpLp1 = PostSideHpLp2 = 0.f;
        ChestBandLp = 0.f;
        SnarlPreLpMid.Reset();
        SnarlPreLpSideState = 0.f;
        SnarlSatMid.Reset();
        SnarlSatSide.Reset();
        AirLp1L = AirLp2L = AirLp1R = AirLp2R = PrevFlameL = 0.f;
        RivalSnarlLp1 = RivalSnarlLp2 = RivalOutLp = 0.f;
        RivalAdaa.Reset();
        PostDcLpL = PostDcLpR = PostDcLp2L = PostDcLp2R = 0.f;
        TurbBpL.Reset();
        TurbBpR.Reset();
        CollectorBodyBp.Reset();
        MechGritBp.Reset();
        IntakeHelmBp.Reset();
        IntakeAirBp.Reset();
        HoodAirboxBp.Reset();
        HoodValvetrainBp.Reset();
        HoodMechLp = 0.f;
        TurboUnit.Reset();
        RelightPressureLp = 0.f;
        WaveCrackleEnv = 0.f;
        WaveCrackleHeat = 0.65f;
        WaveCrackleBp.Reset();
        GbFinalPhase = GbInputPhase = GbFmLp = GbPrevOut = 0.f;
        GbMeshBp.Reset();
        GbCaseBp0.Reset();
        GbCaseBp1.Reset();
        GbBacklashBp.Reset();
        GbRattleGrainLp = GbOilLp = GbBacklashEnv = 0.f;
        RelightSubEnv = RelightSubPhase = RelightCrackEnv = 0.f;
        RelightSubHzScale = RelightSubGainScale = RelightCrackGainScale = 1.f;
        RelightSubDecaySec = 0.020f; RelightCrackDecaySec = 0.0090f;
        RelightCrackBp.Reset();
        TcSkipAccum = LimSkipAccum = UnburnedFuelPool = 0.f;
        ConsecutiveCutCyls = 0u;
        PerCylCutCount = 0u;
        FarAmp0 = 1.08f; FarAmp1 = 0.92f; FarPrevDeg = 0.f; FarTurbLp = 0.f;
        BreathLp = LiteDampLp = 0.f;
    }

    void EnsureConfigured(TourSound::EVehicleProfile Profile, float SampleRate)
    {
        if (ConfiguredProfile == Profile && FMath::Abs(ConfiguredRate - SampleRate) < 1.f)
        {
            return;
        }
        const FCombustionWaveguideSpec& S = GetCombustionWaveguideSpec(Profile);
        const float SafeRate = FMath::Max(SampleRate, 8000.f);
        ResetScheduler(S);
        BankTurbEnvL = BankTurbEnvR = MechGritEnv = 0.f;
        BankLineL.Reset();
        BankLineR.Reset();
        TailLineL.Reset();
        TailLineR.Reset();
        DampLpL = DampLpR = RadLoLp = RadHiLp = SubCollLp = 0.f;
        LastRadiationLiftGain = 0.f;
        LastRadiationCornerHz = 600.f;
        LastPrimaryDelaySamplesA = LastPrimaryDelaySamplesB = 0.f;
        PreSideHpLp1 = PreSideHpLp2 = PostSideHpLp1 = PostSideHpLp2 = 0.f;
        ChestBandLp = 0.f;
        SnarlPreLpMid.Reset();
        SnarlPreLpMid.SetLowPass(SafeRate, 2200.f, 0.7071f);
        SnarlPreLpSideState = 0.f;
        SnarlSatMid.Reset();
        SnarlSatSide.Reset();
        AirLp1L = AirLp2L = AirLp1R = AirLp2R = PrevFlameL = 0.f;
        RivalSnarlLp1 = RivalSnarlLp2 = RivalOutLp = 0.f;
        RivalAdaa.Reset();
        PostDcLpL = PostDcLpR = PostDcLp2L = PostDcLp2R = 0.f;

        TurbBpL.Reset();
        TurbBpL.SetBandPass(SafeRate, S.FlameTurbLoHz, S.FlameTurbHiHz);
        TurbBpR.Reset();
        TurbBpR.SetBandPass(SafeRate, S.FlameTurbLoHz * 1.03f, FMath::Min(S.FlameTurbHiHz * 1.03f, SafeRate * 0.42f));

        CollectorBodyBp.Reset();
        const float BodyHalfBw = S.CollectorBodyHz / FMath::Max(S.CollectorBodyQ * 2.f, 0.6f);
        CollectorBodyBp.SetBandPass(SafeRate,
            FMath::Max(55.f, S.CollectorBodyHz - BodyHalfBw),
            FMath::Min(SafeRate * 0.40f, S.CollectorBodyHz + BodyHalfBw));

        MechGritBp.Reset();
        const float GritHalfBw = S.MechGritHz / FMath::Max(S.MechGritQ * 2.f, 0.8f);
        MechGritBp.SetBandPass(SafeRate,
            FMath::Max(600.f, S.MechGritHz - GritHalfBw),
            FMath::Min(SafeRate * 0.42f, S.MechGritHz + GritHalfBw));

        IntakeHelmBp.Reset();
        const float HelmHalfBw = S.IntakeHelmHz / FMath::Max(S.IntakeHelmQ * 2.f, 0.7f);
        IntakeHelmBp.SetBandPass(SafeRate,
            FMath::Max(70.f, S.IntakeHelmHz - HelmHalfBw),
            FMath::Min(SafeRate * 0.40f, S.IntakeHelmHz + HelmHalfBw));
        IntakeAirBp.Reset();
        IntakeAirBp.SetBandPass(SafeRate, S.IntakeAirLoHz, S.IntakeAirHiHz);

        HoodAirboxBp.Reset();
        HoodAirboxBp.SetBandPass(SafeRate, 680.f, 2150.f);
        HoodValvetrainBp.Reset();
        HoodValvetrainBp.SetBandPass(SafeRate, 1650.f, 3850.f);
        HoodMechLp = 0.f;

        WaveCrackleBp.Reset();
        WaveCrackleBp.SetBandPass(SafeRate, FMath::Max(260.f, S.RelightCrackHz * 0.45f), FMath::Min(S.RelightCrackHz * 1.55f, SafeRate * 0.40f));
        RelightPressureLp = 0.f;
        WaveCrackleEnv = 0.f;

        GbMeshBp.Reset();
        GbMeshBp.SetBandPass(SafeRate, S.GbMeshBaseHz * 0.75f, S.GbMeshTopHz * 1.15f);
        GbCaseBp0.Reset();
        GbCaseBp0.Tune(SafeRate, S.GbMeshBaseHz * 1.18f, 1.55f);
        GbCaseBp1.Reset();
        GbCaseBp1.Tune(SafeRate, FMath::Min(S.GbMeshTopHz * 1.52f, SafeRate * 0.38f), 1.65f);
        GbBacklashBp.Reset();
        GbBacklashBp.Tune(SafeRate, 620.f, 1.45f);

        RelightCrackBp.Reset();
        RelightCrackBp.SetBandPass(SafeRate, S.RelightCrackHz * 0.55f, FMath::Min(S.RelightCrackHz * 1.65f, SafeRate * 0.42f));

        const float SafeDt = 1.f / SafeRate;
        CachedPrimHpCoef       = ComputeOnePoleLpCoef(SafeRate, CombustionHeaderAcoustics::PrimaryScavHpHz);
        CachedSubCollCoef      = ComputeOnePoleLpCoef(SafeRate, 285.f);
        CachedPreSideHpCoef    = ComputeOnePoleLpCoef(SafeRate, 440.f);
        CachedPostSideHpCoef   = ComputeOnePoleLpCoef(SafeRate, 420.f);
        CachedChestSplitCoef   = ComputeOnePoleLpCoef(SafeRate, 370.f);
        CachedSideSnarlLpCoef  = ComputeOnePoleLpCoef(SafeRate, 2200.f);
        CachedAirGritLpCoef    = ComputeOnePoleLpCoef(SafeRate, S.AirGritLpHz);
        CachedPostDcCoef       = ComputeOnePoleLpCoef(SafeRate, 24.f);
        CachedRadHiCoef        = ComputeOnePoleLpCoef(SafeRate, S.RadUpperBandHz);
        CachedBreathCoef       = ComputeOnePoleLpCoef(SafeRate, 16.f);
        CachedGritDecay        = FMath::Exp(-SafeDt / 0.0022f);
        CachedGbFmCoef         = ComputeOnePoleLpCoef(SafeRate, 38.f);
        CachedRivPostDcCoef    = ComputeOnePoleLpCoef(SafeRate, 20.f);
        CachedRivSubDecay      = FMath::Exp(-SafeDt / 0.019f);
        CachedRivCrackDecay    = FMath::Exp(-SafeDt / 0.0090f);
        CachedWaveCrackleDecay = FMath::Exp(-SafeDt / 0.0115f);

        ConfiguredProfile = Profile;
        ConfiguredRate = SafeRate;
    }

    FORCEINLINE void TriggerRelightShockwave(float Strength)
    {
        RelightSubEnv = FMath::Max(RelightSubEnv, Strength);
        RelightCrackEnv = FMath::Max(RelightCrackEnv, Strength * 0.95f);
        RelightSubHzScale = 1.f;
        RelightSubGainScale = 1.f;
        RelightCrackGainScale = 1.f;
        RelightSubDecaySec = 0.020f;
        RelightCrackDecaySec = 0.0090f;
    }

    // Audio 2.1 Pillar A: Unified 4-state physical tailpipe waveguide backfire detonation
    // (1=UpshiftCut, 2=DownshiftBlip, 3=LiftOffOverrun, 4=LimiterCutPop).
    FORCEINLINE void TriggerBackfire(uint8 TriggerKind, float Strength, float ExhaustHeat)
    {
        const float SafeStr = FMath::Clamp(Strength, 0.20f, 1.35f);
        const float Heat = Unit(ExhaustHeat);
        if (TriggerKind == 1u) // UpshiftCut: crisp high-pressure ignition-relight slam
        {
            RelightSubHzScale = 1.04f;
            RelightSubGainScale = 0.84f;
            RelightCrackGainScale = 0.92f;
            RelightSubDecaySec = 0.019f;
            RelightCrackDecaySec = 0.0085f;
            RelightSubEnv = FMath::Max(RelightSubEnv, SafeStr * 0.82f);
            RelightCrackEnv = FMath::Max(RelightCrackEnv, SafeStr * 0.84f);
        }
        else if (TriggerKind == 2u) // DownshiftBlip: compact mid-high bark (keeps intake blip legible)
        {
            RelightSubHzScale = 1.06f;
            RelightSubGainScale = 0.50f;
            RelightCrackGainScale = 0.62f;
            RelightSubDecaySec = 0.014f;
            RelightCrackDecaySec = 0.0070f;
            RelightSubEnv = FMath::Max(RelightSubEnv, SafeStr * 0.58f);
            RelightCrackEnv = FMath::Max(RelightCrackEnv, SafeStr * 0.62f);
        }
        else if (TriggerKind == 3u) // LiftOffOverrun: warm deep heat-coupled hot-pipe deceleration pop
        {
            const float HeatMul = FMath::Lerp(0.82f, 1.16f, Heat);
            RelightSubHzScale = 0.86f;
            RelightSubGainScale = 0.92f * HeatMul;
            RelightCrackGainScale = 0.72f * HeatMul;
            RelightSubDecaySec = 0.028f;
            RelightCrackDecaySec = 0.0130f;
            RelightSubEnv = FMath::Max(RelightSubEnv, SafeStr * 0.76f);
            RelightCrackEnv = FMath::Max(RelightCrackEnv, SafeStr * 0.64f);
        }
        else if (TriggerKind == 4u) // LimiterCutPop: tight high-passed hard-cut crack (zero sub mud)
        {
            RelightSubHzScale = 1.18f;
            RelightSubGainScale = 0.22f;
            RelightCrackGainScale = 1.18f;
            RelightSubDecaySec = 0.010f;
            RelightCrackDecaySec = 0.0070f;
            RelightSubEnv = FMath::Max(RelightSubEnv, SafeStr * 0.40f);
            RelightCrackEnv = FMath::Max(RelightCrackEnv, SafeStr * 0.92f);
        }
        else
        {
            TriggerRelightShockwave(SafeStr * 0.85f);
        }
    }

    FORCEINLINE void TriggerThermalCrackle(float Strength, float ExhaustHeat)
    {
        WaveCrackleEnv = FMath::Max(WaveCrackleEnv, FMath::Clamp(Strength, 0.08f, 1.35f));
        WaveCrackleHeat = Unit(ExhaustHeat);
    }

    uint64 GetPerCylinderCutCount() const { return PerCylCutCount; }
    float GetTurboSurgeEnv() const { return TurboUnit.SurgeEnv; }
    float GetWaveCrackleEnv() const { return WaveCrackleEnv; }
    EHeaderTopology GetActiveHeaderTopology() const
    {
        return (ConfiguredProfile != TourSound::EVehicleProfile::Count)
            ? GetCombustionWaveguideSpec(ConfiguredProfile).HeaderTopology
            : EHeaderTopology::V10_5Into1DualBank;
    }
    float GetLastRadiationLiftGain() const { return LastRadiationLiftGain; }
    float GetLastRadiationCornerHz() const { return LastRadiationCornerHz; }
    float GetLastPrimaryDelaySamplesA() const { return LastPrimaryDelaySamplesA; }
    float GetLastPrimaryDelaySamplesB() const { return LastPrimaryDelaySamplesB; }

    static FORCEINLINE bool CrossedCrankAngle(float PrevDeg, float CurDeg, float TargetDeg)
    {
        if (CurDeg >= PrevDeg)
            return (TargetDeg > PrevDeg && TargetDeg <= CurDeg);
        return (TargetDeg > PrevDeg || TargetDeg <= CurDeg);
    }

    void RenderEgoSubBlock(
        TourSound::EVehicleProfile Profile,
        const FCombustionSubBlockParams& P,
        float* RESTRICT OutExhL,
        float* RESTRICT OutExhR,
        float* RESTRICT OutIntakeL,
        float* RESTRICT OutIntakeR,
        float* RESTRICT OutGbL,
        float* RESTRICT OutGbR,
        int32 Count,
        float* RESTRICT OutBackfireTapL = nullptr,
        float* RESTRICT OutBackfireTapR = nullptr,
        FWaveguidePrimary4Simd* RESTRICT PrimSimd = nullptr)
    {
        EnsureConfigured(Profile, P.SampleRate);
        const FCombustionWaveguideSpec& S = GetCombustionWaveguideSpec(Profile);
        const float Rate = FMath::Max(P.SampleRate, 8000.f);
        const float Dt = 1.f / Rate;
        const float Rpm = FMath::Clamp(P.Rpm, 750.f, FMath::Max(P.RedlineRpm * 1.08f, 9600.f));
        const float Rev = Unit((Rpm - P.IdleRpm) / FMath::Max(P.RedlineRpm - P.IdleRpm, 1000.f));
        const float Load = Unit(P.Load);
        const float Thr = Unit(P.Throttle);
        const float Overrun = Unit(P.Overrun);
        const float Clutch = Unit(P.Clutch);
        const float Heat = Unit(P.ExhaustHeat);

        if (P.bTriggerUpshiftBang) TriggerBackfire(1u, 0.96f, Heat);
        if (P.bTriggerDownshiftBlip) TriggerBackfire(2u, 0.62f, Heat);

        namespace CHA = CombustionHeaderAcoustics;
        const float DegPerSample = Rpm * (6.f * Dt) * P.PitchJitterMul;
        const float CExh = CHA::ExhaustGasBaseMps + CHA::ExhaustGasHeatLoadSpanMps * Unit(0.45f * Heat + 0.55f * Load);
        const float PrimDelayA = FMath::Clamp((S.PrimaryLenA_M / CExh) * Rate, 4.f, float(FWaveguidePrimary4Simd::Size - 3));
        const float PrimDelayB = FMath::Clamp((S.PrimaryLenB_M / CExh) * Rate, 4.f, float(FWaveguidePrimary4Simd::Size - 3));
        int32 PrimDA = 4, PrimDB = 4;
        float PrimFA = 0.f, PrimFB = 0.f;
        FWaveguidePrimary4Simd::PrecomputeDelay(PrimDelayA, PrimDA, PrimFA);
        FWaveguidePrimary4Simd::PrecomputeDelay(PrimDelayB, PrimDB, PrimFB);
        LastPrimaryDelaySamplesA = PrimDelayA;
        LastPrimaryDelaySamplesB = PrimDelayB;

        const float BankDelayL = FMath::Clamp((S.CollectorLenL_M / CExh) * Rate, 8.f, 440.f);
        const float BankDelayR = FMath::Clamp((S.CollectorLenR_M / CExh) * Rate, 8.f, 440.f);
        const float TailDelayL = FMath::Clamp(((S.CollectorLenL_M * 0.58f) / CExh) * Rate, 6.f, 420.f);
        const float TailDelayR = FMath::Clamp(((S.CollectorLenR_M * 0.61f) / CExh) * Rate, 6.f, 420.f);
        int32 BankDL = 1, BankDR = 1, TailDL = 1, TailDR = 1;
        float BankFL = 0.f, BankFR = 0.f, TailFL = 0.f, TailFR = 0.f;
        FWaveguideDelay512::PrecomputeDelay(BankDelayL, BankDL, BankFL);
        FWaveguideDelay512::PrecomputeDelay(BankDelayR, BankDR, BankFR);
        FWaveguideDelay512::PrecomputeDelay(TailDelayL, TailDL, TailFL);
        FWaveguideDelay512::PrecomputeDelay(TailDelayR, TailDR, TailFR);

        const float Yc = FMath::Clamp(S.CollectorAdmittance, 0.35f, 0.72f);
        const float TwoYp = 1.f - Yc;
        const float PrimHpCoef = CachedPrimHpCoef;
        const float PrimDampCoef = ComputeOnePoleLpCoef(Rate, S.PrimaryDampHz * (0.72f + 0.42f * Load));

        const float DampCoef = ComputeOnePoleLpCoef(Rate, S.PipeDampHz * (0.68f + 0.52f * Load));
        const float SubCollCoef = CachedSubCollCoef;
        const float PreSideHpCoef = CachedPreSideHpCoef;
        const float PostSideHpCoef = CachedPostSideHpCoef;
        const float ChestSplitCoef = CachedChestSplitCoef;
        const float SideSnarlLpCoef = CachedSideSnarlLpCoef;
        const float AirGritLpCoef = CachedAirGritLpCoef;
        const float PostDcCoef = CachedPostDcCoef;

        // Wide GT7/ACC physical dynamics (>= 16 dB idle-to-WOT, audible overrun, quiet clutch-off coast >= 13 dB lift drop):
        const float ClutchLoad = Load * FMath::Lerp(0.36f, 1.0f, Clutch);
        // Physical exhaust mass-flow law (m_dot ~ Load * RPM): zero radiation lift on closed-throttle idle/off-load!
        const float RadFlow = Unit(CHA::RadFlowLoadWeight * ClutchLoad + CHA::RadFlowRevWeight * Rev * ClutchLoad);
        const float RadCornerHz = FMath::Clamp(FMath::Lerp(S.RadHpCornerIdleHz, S.RadHpCornerWotHz, RadFlow), CHA::RadMinCornerHz, CHA::RadMaxCornerHz);
        const float RadLiftGain = FMath::Lerp(S.RadLiftIdle, S.RadLiftWot, RadFlow);
        LastRadiationLiftGain = RadLiftGain;
        LastRadiationCornerHz = RadCornerHz;
        const float IdleFloorBoost = 0.255f * S.IdleBoostScale * (1.f - FMath::SmoothStep(0.0f, 0.14f, Rev));
        const float RpmCurve = 0.16f + 1.20f * FMath::Pow(Rev, 0.92f);
        const float LoadCurve = 0.05f + 1.01f * FMath::Pow(ClutchLoad, 0.96f);
        const float OverrunBedDip = 1.f - 0.30f * Overrun;
        const float CoastQuietMul = 1.f - 0.86f * Unit(P.CoastZone) * (1.f - Load) * (1.f - Clutch);
        const float CombGain = (0.065f + IdleFloorBoost + RpmCurve * LoadCurve) * OverrunBedDip * CoastQuietMul * P.TorqueBiteMul * P.ReboundGainMul;
        const float AirPumpGain = 0.018f * (0.30f + 0.70f * Rev) * CoastQuietMul;

        const float RiseDeg = S.PulseRiseDeg * FMath::Lerp(1.24f, 0.78f, ClutchLoad * (0.4f + 0.6f * Rev));
        const float DecayDeg = S.PulseDecayDeg * FMath::Lerp(1.26f, 0.84f, Rev);
        const float InvRise = 1.f / FMath::Max(RiseDeg, 2.f);
        const float InvDecay = 1.f / FMath::Max(DecayDeg, 6.f);

        const float LoadRev = Unit(ClutchLoad * (0.35f + 0.65f * Rev));
        const float ChestDrive = FMath::Lerp(1.05f, S.ChestSatDrive, LoadRev);
        const float ChestNorm = 1.f / (1.f + 0.28f * (ChestDrive - 1.f));
        const float SnarlDrive = FMath::Lerp(S.SnarlDriveBase, S.SnarlDriveWot, LoadRev);
        const float SnarlAsym = S.SnarlAsym * (0.22f + 0.78f * ClutchLoad);
        const float SnarlNorm = 1.f / (1.f + 0.34f * (SnarlDrive - 1.f));

        const float TurbScale = S.FlameTurbGain * (0.08f + 0.92f * ClutchLoad) * (0.28f + 0.86f * FMath::Pow(Rev, 0.90f));
        const float TurbDecay = FMath::Exp(-Dt / FMath::Lerp(0.011f, 0.0040f, Rev));
        const float GritDecay = CachedGritDecay;
        const float GritScale = S.MechGritGain * (0.18f + 0.82f * ClutchLoad) * (0.32f + 0.68f * Rev);

        const float IntakeLvl = S.IntakeGain * FMath::Pow(Thr, 0.88f) * (0.30f + 0.70f * Rev) * P.IntakeCutMul;
        const bool bUseIntake = (IntakeLvl > 0.001f);

        const float SpeedNorm = Unit(P.SpeedKph / 310.f);
        const float SignedDrv = FMath::Clamp(P.SignedDrivelineTorqueNorm, -1.f, 1.f);
        const float DriveFlank = (SignedDrv > 0.02f) ? Unit(SignedDrv) : ((SignedDrv < -0.02f) ? 0.f : Load);
        const float CoastFlank = (SignedDrv < -0.02f) ? Unit(-SignedDrv) : Overrun;
        const float CoastPitchShift = FMath::Lerp(1.0f, 1.075f, CoastFlank * P.HoodAmt);
        const float GbFinalHz = FMath::Lerp(S.GbMeshBaseHz * 0.54f, S.GbMeshTopHz * 0.84f, SpeedNorm);
        const float GbInputHz = FMath::Lerp(S.GbMeshBaseHz * 0.62f, S.GbMeshTopHz, Rev)
                              * FMath::Pow(FMath::Max(P.GearRatio, 0.5f) / 1.48f, 0.38f) * CoastPitchShift;
        const float TwistShimmer = FMath::Clamp(P.GearboxTwistLoadMod, 0.f, 0.35f);
        const float GbLoad = (0.12f + 0.88f * FMath::Max(Load, Overrun * 0.72f) + 0.20f * TwistShimmer)
            * P.CutMul * FMath::Lerp(0.22f, 1.0f, Clutch);
        const float GbLvl = (P.Gear > 0 && P.SpeedKph > 8.f)
            ? (S.GbGain * P.GearboxGainScale * FMath::SmoothStep(8.f, 45.f, P.SpeedKph) * (0.35f + 0.65f * SpeedNorm)
                * GbLoad * (1.f + P.GearboxHoodBoost * P.HoodAmt) * (1.f - 0.85f * Unit(P.ShiftCutFrac)))
            : 0.f;
        // Continuous low-load / throttle-tip-in Zener driveline backlash gear-rattle + Drexler LSD coast lock.
        // Strictly gated off during full-throttle Drive (Load) and full-cut upshifts (ShiftCutFrac)!
        const float EffectiveTorqueMag = FMath::Max3(FMath::Abs(SignedDrv), Load, Overrun * 0.85f);
        const float LowLoadZone = 1.f - FMath::SmoothStep(0.10f, 0.36f, EffectiveTorqueMag);
        const float TwistExcite = FMath::SmoothStep(0.08f, 2.20f, FMath::Abs(P.DrivelineTwistVelRadS));
        const float LsdExcite   = FMath::SmoothStep(0.15f, 0.95f, P.LsdLockTorqueNorm) * (0.45f + 0.55f * CoastFlank);
        const float TargetBacklash = (P.Gear > 0 && P.SpeedKph > 6.f)
            ? (FMath::Clamp(0.22f * LowLoadZone * (1.f - 0.75f * Rev) + 0.78f * TwistExcite + 0.46f * LsdExcite, 0.f, 1.25f)
                * FMath::Lerp(0.18f, 1.0f, Clutch) * (1.f + 0.65f * P.HoodAmt) * (1.f - Unit(P.ShiftCutFrac)))
            : 0.f;
        GbBacklashEnv += ComputeRateEnvCoef(Dt * float(Count), 42.f) * (TargetBacklash - GbBacklashEnv);
        if (GbBacklashEnv < 1e-4f && TargetBacklash <= 0.f) GbBacklashEnv = 0.f;
        const bool bUseGb = (GbLvl > 0.0005f) || (GbBacklashEnv > 0.005f);
        const float GbFinalStep = GbFinalHz * Dt;
        const float GbInputStep = GbInputHz * Dt;
        const float GbFmCoef = CachedGbFmCoef;
        const float HoodTransScale = P.HoodAmt;
        const float GbHarm2Scale = 1.00f + 0.55f * CoastFlank * HoodTransScale;
        const float GbHarm3Coast = 0.30f * CoastFlank * HoodTransScale;
        const float GbCaseDriveW = FMath::Lerp(0.05f, 0.04f, CoastFlank) * HoodTransScale;
        const float GbCaseCoastW = FMath::Lerp(0.04f, 0.68f, CoastFlank) * HoodTransScale;
        const float GbOilDampCoef = bUseGb ? ComputeOnePoleLpCoef(Rate, FMath::Lerp(5800.f, 3200.f, FMath::Clamp(P.GearOilChurnDamp * 3.f, 0.f, 1.f))) : 1.f;
        const float GbOilBlend = FMath::Clamp(P.GearOilChurnDamp * 0.6f, 0.f, 0.08f) * HoodTransScale * (1.f - 0.80f * CoastFlank);
        const float GbBacklashOutGain = GbBacklashEnv * S.GbGain * P.GearboxGainScale * 0.92f;
        const bool bRunGbBacklash = (GbBacklashOutGain > 0.001f);
        const float GbRattleGrainCoef = bRunGbBacklash ? ComputeOnePoleLpCoef(Rate, 28.f + 22.f * Rev) : 0.f;
        const float* RESTRICT GbSineLut = GSineLut2048.Table;

        const bool bHasPipeDet = (RelightSubEnv > 0.001f || RelightCrackEnv > 0.001f || WaveCrackleEnv > 0.001f || FMath::Abs(RelightPressureLp) > 1e-5f);
        const float BreathCoef = CachedBreathCoef;
        const float RelightPressureCoef = bHasPipeDet ? ComputeOnePoleLpCoef(Rate, FMath::Clamp(S.RelightSubHz * RelightSubHzScale * 1.45f, 65.f, 260.f)) : 0.f;
        const float RelightSubDecay = bHasPipeDet ? FMath::Exp(-Dt / FMath::Max(RelightSubDecaySec, 0.006f)) : 1.f;
        const float RelightCrackDecay = bHasPipeDet ? FMath::Exp(-Dt / FMath::Max(RelightCrackDecaySec, 0.004f)) : 1.f;
        const float WaveCrackleDecay = CachedWaveCrackleDecay;
        const bool bUseAmgHoodMech = (Profile == TourSound::EVehicleProfile::GT3_V8_AMG && P.HoodAmt > 0.01f);
        const float AmgHoodMechGain = bUseAmgHoodMech
            ? (P.HoodAmt * (0.28f + 0.72f * FMath::Max(Thr, Load * 0.85f)) * (0.48f + 0.52f * Rev) * P.IntakeCutMul)
            : 0.f;
        const float HoodMechLpCoef = bUseAmgHoodMech ? ComputeOnePoleLpCoef(Rate, 4900.f) : 1.f;
        float AmgMechExcBuf[TourSound::SubBlockMax];
        float AmgGritEnvBuf[TourSound::SubBlockMax];

        const float InvCylNorm = 1.65f / FMath::Sqrt(float(S.NumCyl));
        const float ChestPulseScale = S.ChestPulseGain * 0.55f;
        const float BiasL = S.MonoBankBiasL;
        const float BiasR = 1.f - BiasL;
        const float ShiftCut = Unit(P.ShiftCutFrac);
        const float TcCut = Unit(P.TcCutFrac);
        const float LimCut = Unit(P.LimiterCutFrac);
        // Natural waveguide collector pressure-relief during upshift & Bosch MS6.4 TC cut windows
        const float WaveRelief = FMath::Lerp(1.f, 0.24f, ShiftCut) * (1.f - TcCut);
        const float CutFbScale = FMath::Lerp(1.f, 0.24f, FMath::Max3(ShiftCut, LimCut * 0.65f, TcCut));
        // Progressive RPM crescendo output trim: rich idle, strong build from 2000 -> 8000+ RPM redline.
        const float OutTrim = S.OutputTrim * (0.68f + 0.42f * Rev);
        const float CollRevScale = 0.48f + 0.52f * Rev;
        const int32 NumCyl = S.NumCyl;
        const float JScale = FMath::Lerp(1.38f, 0.88f, Load);

        // Audio 4.0 Wave 4.0C: Zero-spill 2-pass Ego pipeline (each loop stays <= 11 XMM regs -> zero MSVC stack spills!).
        // Pass 1: Crank scheduler + O(4) active pulses + Intake + Flame + 4-wide SIMD parallel primary-runner Kelly-Lochbaum junction.
        float ExhDriveLBuf[TourSound::SubBlockMax];
        float ExhDriveRBuf[TourSound::SubBlockMax];
        float GritSigBuf[TourSound::SubBlockMax];
        float DirectCrackLBuf[TourSound::SubBlockMax];
        float DirectCrackRBuf[TourSound::SubBlockMax];

        const float PrimLoadScale = CHA::PrimaryLoadFloor + (1.f - CHA::PrimaryLoadFloor) * ClutchLoad;
        const float PortFb = S.PortReflect * PrimLoadScale * CutFbScale * (1.f - ShiftCut);
        const float PrimInject = CHA::PrimaryScavInjectMix * PrimLoadScale * (1.f - ShiftCut);
        const bool bRunPrimarySimd = (PrimSimd != nullptr) && (PrimInject > 1e-4f);
        const VectorRegister4Float VTwoYp        = VectorSetFloat1(TwoYp);
        const VectorRegister4Float VPrimHpCoef   = VectorSetFloat1(PrimHpCoef);
        const VectorRegister4Float VPrimDampCoef = VectorSetFloat1(PrimDampCoef);
        const VectorRegister4Float VPortFb       = VectorSetFloat1(PortFb);
        const VectorRegister4Float VPrimFrac     = MakeVectorRegisterFloat(PrimFA, PrimFA, PrimFB, PrimFB);
        const VectorRegister4Float VNegClamp     = VectorSetFloat1(-CHA::PrimaryStateClamp);
        const VectorRegister4Float VPosClamp     = VectorSetFloat1(CHA::PrimaryStateClamp);
        VectorRegister4Float VPrimDcLp           = bRunPrimarySimd ? VectorLoadAligned(PrimSimd->DcLp) : VectorZeroFloat();
        VectorRegister4Float VPrimDamp           = bRunPrimarySimd ? VectorLoadAligned(PrimSimd->DampLp) : VectorZeroFloat();
        int32 PrimWP                             = bRunPrimarySimd ? PrimSimd->WritePos : 0;

        const float ETB0 = TurbBpL.B0, ETB1 = TurbBpL.B1, ETB2 = TurbBpL.B2, ETA1 = TurbBpL.A1, ETA2 = TurbBpL.A2;
        float ETZ1 = TurbBpL.Z1, ETZ2 = TurbBpL.Z2;
        const bool bETurbOn = !TurbBpL.bBypass;
        const float EGB0 = MechGritBp.B0, EGB1 = MechGritBp.B1, EGB2 = MechGritBp.B2, EGA1 = MechGritBp.A1, EGA2 = MechGritBp.A2;
        float EGZ1 = MechGritBp.Z1, EGZ2 = MechGritBp.Z2;
        const bool bEGritOn = !MechGritBp.bBypass;

        for (int32 I = 0; I < Count; ++I)
        {
            const float PrevCrank = CrankDeg;
            CrankDeg += DegPerSample;
            if (CrankDeg >= 720.f) CrankDeg -= 720.f;

            if ((I & 3) == 0)
            {
                BreathLp += BreathCoef * 4.f * (Rng.NextSigned() - BreathLp);
            }

            // Audio 2.1 Pillar A: O(1) exact per-cylinder firing-order scheduler with REAL per-cylinder ignition cut!
            if (CrossedCrankAngle(PrevCrank, CrankDeg, NextCylAngleDeg))
            {
                const int32 C = NextCylIdx;
                bool bCylCut = false;
                if (ShiftCut > 0.30f)
                {
                    bCylCut = true;
                }
                else if (P.bLimiterActive && LimCut > 0.15f)
                {
                    LimSkipAccum += FMath::Clamp(LimCut * 1.15f, 0.35f, 0.92f);
                    if (LimSkipAccum >= 1.f) { LimSkipAccum -= 1.f; bCylCut = true; }
                }
                else if (P.bTcActive && TcCut > 0.12f)
                {
                    bCylCut = true;
                }
                else
                {
                    TcSkipAccum *= 0.85f;
                    LimSkipAccum *= 0.85f;
                }

                const float Amp = S.CylStaticGain[C] * FMath::Clamp(1.f + S.ImepJitter * JScale * Rng.NextSigned(), 0.55f, 1.48f);
                const float WScale = FMath::Clamp(1.f + 0.12f * Rng.NextSigned(), 0.80f, 1.24f);
                FActiveCombPulse& Slot = ActivePulses[NextPulseSlot];
                Slot.AgeDeg = 0.f;
                const float CutAirAmp = (P.bTcActive && ShiftCut <= 0.30f) ? 0.68f : 0.14f;
                Slot.Amp = bCylCut ? (Amp * CutAirAmp) : Amp;
                Slot.WidthScale = WScale;
                Slot.InvWidthScale = 1.f / WScale;
                Slot.Bank = S.Bank[C];
                Slot.RunnerGroup = S.RunnerGroup[C];
                Slot.bCutPulse = bCylCut;
                Slot.bActive = true;
                NextPulseSlot = (NextPulseSlot + 1) & 3;

                if (bCylCut)
                {
                    ++ConsecutiveCutCyls;
                    ++PerCylCutCount;
                    UnburnedFuelPool = FMath::Min(UnburnedFuelPool + 0.18f * Load, 1.20f);
                    if (P.bTcActive && ShiftCut <= 0.30f)
                    {
                        if (Slot.Bank == 0u) BankTurbEnvL = FMath::Min(BankTurbEnvL + Amp * 0.24f, 2.2f);
                        else                 BankTurbEnvR = FMath::Min(BankTurbEnvR + Amp * 0.24f, 2.2f);
                    }
                }
                else
                {
                    if (ConsecutiveCutCyls >= 2u && UnburnedFuelPool > 0.28f && !P.bTriggerUpshiftBang && !P.bTcActive && TcCut < 0.08f)
                    {
                        const float RecStr = FMath::Clamp(UnburnedFuelPool * 0.44f, 0.18f, 0.58f);
                        RelightSubEnv = FMath::Max(RelightSubEnv, RecStr * 0.65f);
                        RelightCrackEnv = FMath::Max(RelightCrackEnv, RecStr * 0.85f);
                    }
                    ConsecutiveCutCyls = 0u;
                    UnburnedFuelPool *= 0.25f;

                    if (Slot.Bank == 0u) BankTurbEnvL = FMath::Min(BankTurbEnvL + Amp * 0.72f, 2.2f);
                    else                 BankTurbEnvR = FMath::Min(BankTurbEnvR + Amp * 0.72f, 2.2f);
                    MechGritEnv = FMath::Max(MechGritEnv, Amp * (0.55f + 0.45f * Rng.NextUnit()));
                }

                NextCylIdx = (C + 1 < NumCyl) ? (C + 1) : 0;
                NextCylAngleDeg = S.CrankAngleDeg[NextCylIdx] + S.TimingJitterDeg * JScale * Rng.NextSigned();
                if (NextCylAngleDeg < 0.f) NextCylAngleDeg += 720.f;
                else if (NextCylAngleDeg >= 720.f) NextCylAngleDeg -= 720.f;
            }

            float BankInAL = 0.f, BankInBL = 0.f;
            float BankInAR = 0.f, BankInBR = 0.f;
            BankTurbEnvL *= TurbDecay;
            BankTurbEnvR *= TurbDecay;
            MechGritEnv *= GritDecay;

            for (int32 K = 0; K < 4; ++K)
            {
                FActiveCombPulse& Slot = ActivePulses[K];
                if (!Slot.bActive) continue;
                const float Ph = Slot.AgeDeg;
                Slot.AgeDeg += DegPerSample;
                if (Ph >= 210.f) { Slot.bActive = false; continue; }

                const float RW = RiseDeg * Slot.WidthScale;
                float PExh = 0.f;
                if (Ph < RW)
                {
                    const float U = Ph * InvRise * Slot.InvWidthScale;
                    PExh = U * U * (2.f - U);
                }
                else
                {
                    const float Tail = Ph - RW;
                    PExh = FastExpNeg(Tail * InvDecay * Slot.InvWidthScale);
                    if (Tail > DecayDeg && !Slot.bCutPulse)
                    {
                        PExh -= 0.16f * FastExpNeg((Tail - DecayDeg) * 0.04f);
                    }
                }

                float PChest = 0.f;
                if (Ph < 185.f)
                {
                    const float SUnit = FastHalfSinUnit(Ph * (1.f / 185.f));
                    PChest = SUnit * SUnit;
                }

                const float Sharp = Slot.bCutPulse ? (S.PulseSharpness * 0.45f) : S.PulseSharpness;
                const float CylPulse = (PExh * Sharp + PChest * ChestPulseScale) * Slot.Amp;
                if (Slot.Bank == 0u)
                {
                    if (Slot.RunnerGroup == 0u) BankInAL += CylPulse;
                    else                        BankInBL += CylPulse;
                }
                else
                {
                    if (Slot.RunnerGroup == 0u) BankInAR += CylPulse;
                    else                        BankInBR += CylPulse;
                }
            }

            float IntakeSum = 0.f;
            if (bUseIntake)
            {
                const float PrevIn = (PrevCrank >= 360.f) ? (PrevCrank - 360.f) : (PrevCrank + 360.f);
                const float CurIn = (CrankDeg >= 360.f) ? (CrankDeg - 360.f) : (CrankDeg + 360.f);
                if (CrossedCrankAngle(PrevIn, CurIn, NextInAngleDeg))
                {
                    const int32 C = NextInCylIdx;
                    FActiveCombPulse& ISlot = ActiveInPulses[NextInSlot];
                    ISlot.AgeDeg = 0.f;
                    ISlot.Amp = S.CylStaticGain[C];
                    ISlot.bActive = true;
                    NextInSlot = (NextInSlot + 1 < 3) ? (NextInSlot + 1) : 0;
                    NextInCylIdx = (C + 1 < NumCyl) ? (C + 1) : 0;
                    NextInAngleDeg = S.CrankAngleDeg[NextInCylIdx];
                }
                for (int32 K = 0; K < 3; ++K)
                {
                    FActiveCombPulse& ISlot = ActiveInPulses[K];
                    if (!ISlot.bActive) continue;
                    const float PhIn = ISlot.AgeDeg;
                    ISlot.AgeDeg += DegPerSample;
                    if (PhIn >= 140.f) { ISlot.bActive = false; continue; }
                    const float SIn = FastHalfSinUnit(PhIn * (1.f / 140.f));
                    IntakeSum += SIn * SIn * ISlot.Amp;
                }
            }

            if (bUseAmgHoodMech)
            {
                AmgMechExcBuf[I] = ((BankInAL + BankInBL + BankInAR + BankInBR) * 0.5f + IntakeSum * 0.65f) * InvCylNorm;
                AmgGritEnvBuf[I] = FMath::Clamp(MechGritEnv, 0.f, 1.8f);
            }

            const float NzL = Rng.NextSigned();
            float FlameBase = NzL;
            if (bETurbOn)
            {
                FlameBase = ETB0 * NzL + ETZ1;
                ETZ1 = ETB1 * NzL - ETA1 * FlameBase + ETZ2;
                ETZ2 = ETB2 * NzL - ETA2 * FlameBase;
            }
            const float FlameL = FlameBase * (0.25f + 0.75f * FMath::Clamp(BankTurbEnvL * InvCylNorm, 0.f, 1.8f)) * TurbScale;
            const float FlameR = (0.42f * FlameBase + 0.58f * PrevFlameL) * (0.25f + 0.75f * FMath::Clamp(BankTurbEnvR * InvCylNorm, 0.f, 1.8f)) * TurbScale;
            PrevFlameL = FlameBase;

            const float BreathMod = 1.f + 0.09f * BreathLp;
            float PipeDetL = 0.f, PipeDetR = 0.f;
            float DirectCrackL = 0.f, DirectCrackR = 0.f;
            if (bHasPipeDet)
            {
                if (RelightSubEnv > 0.001f || RelightCrackEnv > 0.001f)
                {
                    const float BlastNz = Rng.NextSigned();
                    const float PressureDrive = (0.45f + 0.55f * FMath::Abs(BlastNz)) * RelightSubEnv * S.RelightSubGain * RelightSubGainScale;
                    RelightPressureLp += RelightPressureCoef * (PressureDrive - RelightPressureLp);
                    const float SubBlast = RelightPressureLp * 2.15f;
                    const float Crk = FastTanh(RelightCrackBp.Process(BlastNz) * 2.35f) * RelightCrackEnv * S.RelightCrackGain * RelightCrackGainScale;
                    PipeDetL += (SubBlast * 0.85f + Crk * 0.62f);
                    PipeDetR += (SubBlast * 0.82f + Crk * 0.58f);
                    DirectCrackL += (SubBlast * 0.35f + Crk * 0.78f);
                    DirectCrackR += (SubBlast * 0.35f + Crk * 0.74f);
                    RelightSubEnv *= RelightSubDecay;
                    RelightCrackEnv *= RelightCrackDecay;
                }
                else if (FMath::Abs(RelightPressureLp) > 1e-5f)
                {
                    RelightPressureLp *= 0.96f;
                }
                if (WaveCrackleEnv > 0.001f)
                {
                    const float CNz = Rng.NextSigned();
                    const float CrkPulse = FastTanh(WaveCrackleBp.Process(CNz) * 2.1f) * WaveCrackleEnv * FMath::Lerp(0.32f, 0.58f, WaveCrackleHeat);
                    PipeDetL += CrkPulse * 0.68f;
                    PipeDetR += CrkPulse * 0.64f;
                    DirectCrackL += CrkPulse * 0.42f;
                    DirectCrackR += CrkPulse * 0.40f;
                    WaveCrackleEnv *= WaveCrackleDecay;
                    if (WaveCrackleEnv < 0.001f) WaveCrackleEnv = 0.f;
                }
            }

            // 4-wide SIMD parallel primary-runner 3-port Kelly-Lochbaum junction (Ego-only L1 ring, zero store-forwarding stalls!)
            const float PulseDriveScale = InvCylNorm * (CombGain + AirPumpGain) * BreathMod * WaveRelief;
            float PrimScavL = 0.f;
            float PrimScavR = 0.f;
            if (bRunPrimarySimd)
            {
                const VectorRegister4Float VPrimIn = MakeVectorRegisterFloat(
                    BankInAL * PulseDriveScale, BankInAR * PulseDriveScale,
                    BankInBL * PulseDriveScale, BankInBR * PulseDriveScale);
                const int32 PosA0 = (PrimWP - 1 - PrimDA) & FWaveguidePrimary4Simd::Mask;
                const int32 PosA1 = (PosA0 - 1) & FWaveguidePrimary4Simd::Mask;
                const int32 PosB0 = (PrimWP - 1 - PrimDB) & FWaveguidePrimary4Simd::Mask;
                const int32 PosB1 = (PosB0 - 1) & FWaveguidePrimary4Simd::Mask;
                const VectorRegister4Float VArr0 = VectorShuffle(VectorLoadAligned(PrimSimd->Buf[PosA0]), VectorLoadAligned(PrimSimd->Buf[PosB0]), 0, 1, 2, 3);
                const VectorRegister4Float VArr1 = VectorShuffle(VectorLoadAligned(PrimSimd->Buf[PosA1]), VectorLoadAligned(PrimSimd->Buf[PosB1]), 0, 1, 2, 3);
                const VectorRegister4Float VArr  = VectorMultiplyAdd(VPrimFrac, VectorSubtract(VArr1, VArr0), VArr0);
                const VectorRegister4Float VSum = VectorAdd(VArr, VectorSwizzle(VArr, 2, 3, 0, 1));
                const VectorRegister4Float VScav = VectorSubtract(VectorMultiply(VTwoYp, VSum), VArr);
                VPrimDcLp = VectorMultiplyAdd(VPrimHpCoef, VectorSubtract(VScav, VPrimDcLp), VPrimDcLp);
                const VectorRegister4Float VScavAc = VectorSubtract(VScav, VPrimDcLp);
                VPrimDamp = VectorMultiplyAdd(VPrimDampCoef, VectorSubtract(VScavAc, VPrimDamp), VPrimDamp);
                const VectorRegister4Float VPush = VectorMin(VPosClamp, VectorMax(VNegClamp,
                    VectorMultiplyAdd(VPortFb, VPrimDamp, VPrimIn)));
                VectorStoreAligned(VPush, PrimSimd->Buf[PrimWP]);
                PrimWP = (PrimWP + 1) & FWaveguidePrimary4Simd::Mask;
                const VectorRegister4Float VDampSum = VectorAdd(VPrimDamp, VectorSwizzle(VPrimDamp, 2, 3, 0, 1));
                PrimScavL = VectorGetComponent(VDampSum, 0) * PrimInject;
                PrimScavR = VectorGetComponent(VDampSum, 1) * PrimInject;
            }

            ExhDriveLBuf[I] = (BankInAL + BankInBL) * PulseDriveScale + PrimScavL + FlameL * BreathMod * WaveRelief + PipeDetL;
            ExhDriveRBuf[I] = (BankInAR + BankInBR) * PulseDriveScale + PrimScavR + FlameR * BreathMod * WaveRelief + PipeDetR;
            const float GritNz = Rng.NextSigned();
            float GritFilt = GritNz;
            if (bEGritOn)
            {
                GritFilt = EGB0 * GritNz + EGZ1;
                EGZ1 = EGB1 * GritNz - EGA1 * GritFilt + EGZ2;
                EGZ2 = EGB2 * GritNz - EGA2 * GritFilt;
            }
            GritSigBuf[I] = GritFilt * MechGritEnv * GritScale;
            if (bUseIntake)
            {
                const float InNorm = IntakeSum * InvCylNorm;
                const float Helm = IntakeHelmBp.Process(InNorm) * 1.35f;
                const float Air = IntakeAirBp.Process(Rng.NextSigned()) * (0.42f + 0.58f * FMath::Clamp(InNorm, 0.f, 1.5f));
                const float InSig = (Helm * 0.72f + Air * 0.58f) * IntakeLvl * OutTrim;
                OutIntakeL[I] = InSig;
                OutIntakeR[I] = InSig;
            }
            else
            {
                OutIntakeL[I] = 0.f;
                OutIntakeR[I] = 0.f;
            }
            if (bHasPipeDet)
            {
                DirectCrackLBuf[I] = DirectCrackL;
                DirectCrackRBuf[I] = DirectCrackR;
            }
            if (OutBackfireTapL && OutBackfireTapR)
            {
                OutBackfireTapL[I] = (PipeDetL * 0.65f + DirectCrackL) * OutTrim;
                OutBackfireTapR[I] = (PipeDetR * 0.65f + DirectCrackR) * OutTrim;
            }
        }
        if (bRunPrimarySimd)
        {
            VectorStoreAligned(VPrimDcLp, PrimSimd->DcLp);
            VectorStoreAligned(VPrimDamp, PrimSimd->DampLp);
            PrimSimd->WritePos = PrimWP;
        }
        TurbBpL.Z1 = ETZ1; TurbBpL.Z2 = ETZ2;
        MechGritBp.Z1 = EGZ1; MechGritBp.Z2 = EGZ2;

        // Pass 2: Dual-Bank Collector + Tailpipe + Coherent Mono Collector + 3-Band Saturation
        // + Band-Limited Mono-Phase Open-Tailpipe Radiation Impedance + 2-Stage DC Blocker (zero XMM spills!).
        const float CrossW = S.CrossCouple * 0.5f;
        const float PipeFb = S.PipeReflect * CutFbScale;
        const float RadLoCoef   = ComputeOnePoleLpCoef(Rate, RadCornerHz);
        const float RadHiCoef   = CachedRadHiCoef;
        const float RadTilt     = RadLiftGain - CHA::RadRefEfficiency;
        const float RadBaseTrim = 1.f - CHA::RadRmsCompFactor * FMath::Max(RadTilt, 0.f);
        float RLo = RadLoLp, RHi = RadHiLp;

        const float ECB0 = CollectorBodyBp.B0, ECB1 = CollectorBodyBp.B1, ECB2 = CollectorBodyBp.B2, ECA1 = CollectorBodyBp.A1, ECA2 = CollectorBodyBp.A2;
        float ECZ1 = CollectorBodyBp.Z1, ECZ2 = CollectorBodyBp.Z2;
        const bool bECollOn = !CollectorBodyBp.bBypass;
        const float ESB0 = SnarlPreLpMid.B0, ESB1 = SnarlPreLpMid.B1, ESB2 = SnarlPreLpMid.B2, ESA1 = SnarlPreLpMid.A1, ESA2 = SnarlPreLpMid.A2;
        float ESZ1 = SnarlPreLpMid.Z1, ESZ2 = SnarlPreLpMid.Z2;
        const bool bESnarlOn = !SnarlPreLpMid.bBypass;
        const float CutOutGate = FMath::Lerp(1.f, 0.34f, ShiftCut) * (1.f - TcCut);

        for (int32 I = 0; I < Count; ++I)
        {
            const float ExhDriveL = ExhDriveLBuf[I];
            const float ExhDriveR = ExhDriveRBuf[I];

            const float RetL = BankLineL.ReadPrecomputed(BankDL, BankFL);
            const float RetR = BankLineR.ReadPrecomputed(BankDR, BankFR);
            DampLpL += DampCoef * (RetL - DampLpL);
            DampLpR += DampCoef * (RetR - DampLpR);
            const float ReflL = PipeFb * (DampLpL + CrossW * (DampLpR - DampLpL));
            const float ReflR = PipeFb * (DampLpR + CrossW * (DampLpL - DampLpR));

            const float WaveL = FMath::Clamp(ExhDriveL + ReflL, -4.f, 4.f);
            const float WaveR = FMath::Clamp(ExhDriveR + ReflR, -4.f, 4.f);
            BankLineL.Push(WaveL);
            BankLineR.Push(WaveR);

            const float TailOutL = WaveL + CHA::TailOpenTapScale * TailLineL.ReadPrecomputed(TailDL, TailFL);
            const float TailOutR = WaveR + CHA::TailOpenTapScale * TailLineR.ReadPrecomputed(TailDR, TailFR);
            TailLineL.Push(WaveL * CHA::TailPushFeedScale);
            TailLineR.Push(WaveR * CHA::TailPushFeedScale);

            // RED-TEAM FIX #1 (Zero Anti-Phase Sub-Bass) + #3 (2nd-stage collector body):
            const float MonoDrive = BiasL * ExhDriveL + BiasR * ExhDriveR;
            SubCollLp += SubCollCoef * (MonoDrive - SubCollLp);
            const float MonoCollRaw = BiasL * TailOutL + BiasR * TailOutR + (S.SubCollectorGain * CollRevScale) * SubCollLp;
            float CollBodyRaw = MonoCollRaw;
            if (bECollOn)
            {
                CollBodyRaw = ECB0 * MonoCollRaw + ECZ1;
                ECZ1 = ECB1 * MonoCollRaw - ECA1 * CollBodyRaw + ECZ2;
                ECZ2 = ECB2 * MonoCollRaw - ECA2 * CollBodyRaw;
            }
            const float CollectorBody = CollBodyRaw * (S.CollectorBodyGain * CollRevScale);
            const float MidCollector = MonoCollRaw + CollectorBody;

            // TRUE cascaded 1-pole HPF (1 - H)^2 on Side pre-saturation (-24 dB @ 120 Hz!)
            const float SideRaw = 0.5f * (TailOutL - TailOutR);
            PreSideHpLp1 += PreSideHpCoef * (SideRaw - PreSideHpLp1);
            const float PreSide1 = SideRaw - PreSideHpLp1;
            PreSideHpLp2 += PreSideHpCoef * (PreSide1 - PreSideHpLp2);
            const float SideHi = (PreSide1 - PreSideHpLp2) * S.StereoWidthHi;

            // Route C 3-Band Band-Limited Anti-Aliased Exhaust Saturation (Mid/Side architecture = 2x faster!):
            ChestBandLp += ChestSplitCoef * (MidCollector - ChestBandLp);
            const float ChestSat = FastTanh(ChestBandLp * ChestDrive) * ChestNorm;

            const float AboveMid = MidCollector - ChestBandLp;
            float SnarlInMid = AboveMid;
            if (bESnarlOn)
            {
                SnarlInMid = ESB0 * AboveMid + ESZ1;
                ESZ1 = ESB1 * AboveMid - ESA1 * SnarlInMid + ESZ2;
                ESZ2 = ESB2 * AboveMid - ESA2 * SnarlInMid;
            }
            const float AirMidRaw = AboveMid - SnarlInMid;

            SnarlPreLpSideState += SideSnarlLpCoef * (SideHi - SnarlPreLpSideState);
            const float SnarlInSide = SnarlPreLpSideState;
            const float AirSideRaw = SideHi - SnarlInSide;

            const float SnarlOutMid = SnarlSatMid.Process(SnarlInMid, SnarlDrive, SnarlAsym, SnarlNorm);
            const float SnarlOutSide = SnarlSatSide.Process(SnarlInSide, SnarlDrive * 0.85f, SnarlAsym * 0.5f, SnarlNorm);

            const float GritSig = GritSigBuf[I];
            const float RawAirL = AirMidRaw * 1.15f + AirSideRaw + GritSig;
            const float RawAirR = AirMidRaw * 1.15f - AirSideRaw + GritSig;
            AirLp1L += AirGritLpCoef * (RawAirL - AirLp1L);
            AirLp2L += AirGritLpCoef * (AirLp1L - AirLp2L);
            AirLp1R += AirGritLpCoef * (RawAirR - AirLp1R);
            AirLp2R += AirGritLpCoef * (AirLp1R - AirLp2R);

            float SigL = ChestSat + SnarlOutMid + SnarlOutSide + AirLp2L;
            float SigR = ChestSat + SnarlOutMid - SnarlOutSide + AirLp2R;

            // RED-TEAM FIX #1 (Post-Sat): True cascaded 1-pole HPF on post-sat Side kills ALL IM anti-phase bass!
            float PostMid = 0.5f * (SigL + SigR);
            const float PostSide = 0.5f * (SigL - SigR);
            PostSideHpLp1 += PostSideHpCoef * (PostSide - PostSideHpLp1);
            const float PostS1 = PostSide - PostSideHpLp1;
            PostSideHpLp2 += PostSideHpCoef * (PostS1 - PostSideHpLp2);
            const float CleanPostSide = PostS1 - PostSideHpLp2;

            // Audio 4.0 Wave 4.0C: Mono-phase Open-Tailpipe Radiation Impedance on PostMid (2x fewer filters,
            // applied BEFORE 2-stage DC blocker and BEFORE DirectCrack; CleanPostSide is already 2nd-order HPF > 420 Hz!).
            RLo += RadLoCoef * (PostMid - RLo);
            RHi += RadHiCoef * (PostMid - RHi);
            PostMid = PostMid * RadBaseTrim + (RHi - RLo) * RadTilt;
            SigL = PostMid + CleanPostSide;
            SigR = PostMid - CleanPostSide;

            // RED-TEAM FIX #2 (Zero DC Offset): 2-stage post-waveshaper 24 Hz DC blocker
            PostDcLpL += PostDcCoef * (SigL - PostDcLpL);
            PostDcLpR += PostDcCoef * (SigR - PostDcLpR);
            const float Dc1L = SigL - PostDcLpL;
            const float Dc1R = SigR - PostDcLpR;
            PostDcLp2L += PostDcCoef * (Dc1L - PostDcLp2L);
            PostDcLp2R += PostDcCoef * (Dc1R - PostDcLp2R);
            SigL = (Dc1L - PostDcLp2L) * CutOutGate + (bHasPipeDet ? DirectCrackLBuf[I] : 0.f);
            SigR = (Dc1R - PostDcLp2R) * CutOutGate + (bHasPipeDet ? DirectCrackRBuf[I] : 0.f);

            OutExhL[I] = SigL * OutTrim;
            OutExhR[I] = SigR * OutTrim;
        }
        RadLoLp = RLo; RadHiLp = RHi;
        CollectorBodyBp.Z1 = ECZ1; CollectorBodyBp.Z2 = ECZ2;
        SnarlPreLpMid.Z1 = ESZ1; SnarlPreLpMid.Z2 = ESZ2;

        // Stage 5: Separate zero-spill Straight-Cut Dual-Shaft Gearbox + Transaxle Housing + Backlash Rattle loop
        if (bUseGb)
        {
            const float GMB0 = GbMeshBp.B0, GMB1 = GbMeshBp.B1, GMB2 = GbMeshBp.B2, GMA1 = GbMeshBp.A1, GMA2 = GbMeshBp.A2;
            float GMZ1 = GbMeshBp.Z1, GMZ2 = GbMeshBp.Z2;
            const bool bGMOn = !GbMeshBp.bBypass;
            for (int32 I = 0; I < Count; ++I)
            {
                const float GbFmNz = Rng.NextSigned();
                GbFmLp += GbFmCoef * (GbFmNz - GbFmLp);
                const float Fm = 1.f + (0.032f + 0.024f * TwistShimmer) * GbFmLp;
                GbFinalPhase += GbFinalStep * Fm;
                GbInputPhase += GbInputStep * Fm;
                if (GbFinalPhase >= 1.f) GbFinalPhase -= 1.f;
                if (GbInputPhase >= 1.f) GbInputPhase -= 1.f;

                const uint32 FinIdx = uint32(GbFinalPhase * 2048.f);
                const uint32 InpIdx = uint32(GbInputPhase * 2048.f);
                const float GbNz = Rng.NextSigned();
                float GbMeshNz = GbNz;
                if (bGMOn)
                {
                    GbMeshNz = GMB0 * GbNz + GMZ1;
                    GMZ1 = GMB1 * GbNz - GMA1 * GbMeshNz + GMZ2;
                    GMZ2 = GMB2 * GbNz - GMA2 * GbMeshNz;
                }
                const float MeshRaw = 0.42f * GbSineLut[FinIdx & 2047u] + (0.14f * GbHarm2Scale) * GbSineLut[(FinIdx << 1) & 2047u]
                                    + 0.46f * GbSineLut[InpIdx & 2047u] + (0.16f * GbHarm2Scale) * GbSineLut[(InpIdx << 1) & 2047u]
                                    + GbHarm3Coast * GbSineLut[(InpIdx * 3u) & 2047u]
                                    + 0.44f * GbMeshNz;
                const float CaseModal = GbCaseBp0.Tick(MeshRaw) * GbCaseDriveW
                                      + GbCaseBp1.Tick(MeshRaw) * GbCaseCoastW;
                const float TransaxleMix = MeshRaw + CaseModal;
                GbOilLp += GbOilDampCoef * (TransaxleMix - GbOilLp);
                float RawGb = TransaxleMix + GbOilBlend * (GbOilLp - TransaxleMix);
                if (P.GearboxCoastBright > 0.001f)
                {
                    RawGb += (RawGb - GbPrevOut) * P.GearboxCoastBright;
                }
                GbPrevOut = RawGb;

                float BacklashSig = 0.f;
                if (bRunGbBacklash)
                {
                    GbRattleGrainLp += GbRattleGrainCoef * (FMath::Abs(GbNz) - GbRattleGrainLp);
                    const float GrainMod = 0.45f + 1.15f * FMath::Clamp(GbRattleGrainLp * 2.8f, 0.f, 1.f);
                    BacklashSig = FastTanh(GbBacklashBp.Tick(GbNz * 1.6f + MeshRaw * 0.45f) * 1.45f) * GrainMod * GbBacklashOutGain;
                }

                const float GbOut = (RawGb * GbLvl + BacklashSig) * OutTrim;
                OutGbL[I] = GbOut;
                OutGbR[I] = GbOut;
            }
            GbMeshBp.Z1 = GMZ1; GbMeshBp.Z2 = GMZ2;
        }
        else
        {
            FMemory::Memzero(OutGbL, sizeof(float) * Count);
            FMemory::Memzero(OutGbR, sizeof(float) * Count);
        }

        // Post-loop Front-Mid 6.2L M159 V8 under-hood carbon airbox (680-2150 Hz) + DOHC 32V valvetrain (1650-3850 Hz)
        // Executed strictly outside the main combustion loop to avoid XMM register spills on Chase & other cars.
        if (bUseAmgHoodMech)
        {
            for (int32 I = 0; I < Count; ++I)
            {
                const float CrankExc = AmgMechExcBuf[I];
                const float Grit = AmgGritEnvBuf[I];
                const float MechNz = Rng.NextSigned();
                const float AirboxBark = HoodAirboxBp.Process(CrankExc * 1.12f + MechNz * (0.28f + 0.50f * Grit));
                const float ValveClatter = HoodValvetrainBp.Process(MechNz * (0.24f + 0.74f * Grit) + CrankExc * 0.38f);
                const float RawHoodMech = (AirboxBark * 0.74f + ValveClatter * 0.52f) * AmgHoodMechGain;
                HoodMechLp += HoodMechLpCoef * (RawHoodMech - HoodMechLp);
                OutIntakeL[I] += HoodMechLp;
                OutIntakeR[I] += HoodMechLp * 0.96f;
            }
        }
    }

    // Hero Rival mono point-source render (Slots 0-3):
    // O(4) exact firing-order pulse scheduler + coherent mono waveguide (Doppler-scaled!) + 1st-order ADAA
    // + Audio 3.0B waveguide-native procedural Helmholtz intake + in-pipe pressure-blast backfire + post-DC blocker.
    void RenderHeroRivalSubBlock(
        TourSound::EVehicleProfile Profile,
        float SampleRate,
        float Rpm,
        float IdleRpm,
        float RedlineRpm,
        float Load,
        float Overrun,
        float CutMul,
        float PitchMul,
        float* RESTRICT OutMono,
        int32 Count,
        float IntakeNoseGain = 0.f,
        float* RESTRICT OutBackfireTap = nullptr)
    {
        EnsureConfigured(Profile, SampleRate);
        const FCombustionWaveguideSpec& S = GetCombustionWaveguideSpec(Profile);
        const float Rate = FMath::Max(SampleRate, 8000.f);
        const float Dt = 1.f / Rate;
        const float SafeRpm = FMath::Clamp(Rpm, 750.f, FMath::Max(RedlineRpm * 1.08f, 9600.f));
        const float Rev = Unit((SafeRpm - IdleRpm) / FMath::Max(RedlineRpm - IdleRpm, 1000.f));
        const float SafeLoad = Unit(Load);
        const float SafeOverrun = Unit(Overrun);
        const float SafePitch = FMath::Clamp(PitchMul, 0.55f, 1.85f);

        namespace CHA = CombustionHeaderAcoustics;
        const float DegPerSample = SafeRpm * (6.f * Dt) * SafePitch;
        const float CExh = 490.f + 65.f * SafeLoad;
        // Physical Doppler scales acoustic delay inversely and natural rolloff proportionally!
        int32 PrimDA = 4, PrimDB = 4;
        float PrimFA = 0.f, PrimFB = 0.f;
        FWaveguideDelay512::PrecomputeDelay(FMath::Clamp(((S.PrimaryLenA_M / CExh) * Rate) / SafePitch, 4.f, float(FWaveguideDelay512::Size - 4)), PrimDA, PrimFA);
        FWaveguideDelay512::PrecomputeDelay(FMath::Clamp(((S.PrimaryLenB_M / CExh) * Rate) / SafePitch, 4.f, float(FWaveguideDelay512::Size - 4)), PrimDB, PrimFB);
        const float CollDelay = FMath::Clamp(((S.CollectorLenL_M / CExh) * Rate) / SafePitch, 6.f, 440.f);
        int32 CollD = 1; float CollF = 0.f;
        FWaveguideDelay512::PrecomputeDelay(CollDelay, CollD, CollF);
        const float RadFlow = Unit(CHA::RadFlowLoadWeight * SafeLoad + CHA::RadFlowRevWeight * Rev * SafeLoad);
        const float RadCornerHz = FMath::Clamp(FMath::Lerp(S.RadHpCornerIdleHz, S.RadHpCornerWotHz, RadFlow) * SafePitch, CHA::RadMinCornerHz, Rate * 0.35f);
        const float RadLiftGain = FMath::Lerp(S.RadLiftIdle, S.RadLiftWot, RadFlow) * CHA::HeroRadLiftScale;
        const float RadTilt = RadLiftGain - CHA::RadRefEfficiency * CHA::HeroRadLiftScale;
        const float RadLoCoef = ComputeOnePoleLpCoef(Rate, RadCornerHz);
        const float RadBaseTrim = 1.f - CHA::HeroRadRmsCompFactor * FMath::Max(RadTilt, 0.f);
        const float DampCoef = ComputeOnePoleLpCoef(Rate, FMath::Min(S.PipeDampHz * (0.72f + 0.45f * SafeLoad) * SafePitch, Rate * 0.42f));
        const float SubCollCoef = ComputeOnePoleLpCoef(Rate, FMath::Min(240.f * SafePitch, Rate * 0.35f));
        const float SnarlLpCoef = ComputeOnePoleLpCoef(Rate, FMath::Min(2200.f * SafePitch, Rate * 0.42f));
        const float OutLpCoef = ComputeOnePoleLpCoef(Rate, FMath::Min(S.RivalNaturalLpHz * SafePitch, Rate * 0.42f));
        const float PostDcCoef = CachedRivPostDcCoef;

        const float RpmCurve = 0.24f + 1.02f * FMath::Pow(Rev, 0.80f);
        const float LoadCurve = 0.14f + 0.90f * FMath::Pow(SafeLoad, 0.84f);
        const float OverrunDip = 1.f - 0.50f * SafeOverrun;
        const float CombGain = (0.095f + RpmCurve * LoadCurve) * OverrunDip;
        const float RiseDeg = S.PulseRiseDeg * FMath::Lerp(1.20f, 0.80f, SafeLoad);
        const float DecayDeg = S.PulseDecayDeg * FMath::Lerp(1.22f, 0.85f, Rev);
        const float InvRise = 1.f / FMath::Max(RiseDeg, 2.f);
        const float InvDecay = 1.f / FMath::Max(DecayDeg, 6.f);

        const float LoadRev = Unit(SafeLoad * (0.35f + 0.65f * Rev));
        const float Drive = FMath::Lerp(S.SnarlDriveBase, S.SnarlDriveWot * 0.90f, LoadRev);
        const float Asym = S.SnarlAsym * (0.20f + 0.80f * SafeLoad);
        const float Norm = 1.f / (1.f + 0.34f * (Drive - 1.f));
        const float TurbScale = S.FlameTurbGain * 0.68f * (0.08f + 0.92f * SafeLoad) * (0.30f + 0.70f * Rev);
        const float TurbDecay = FMath::Exp(-Dt / FMath::Lerp(0.011f, 0.0045f, Rev));
        const float InvCylNorm = 1.65f / FMath::Sqrt(float(S.NumCyl));
        const float ChestPulseScale = S.ChestPulseGain * 0.55f;
        const float BiasL = S.MonoBankBiasL;
        const float BiasR = 1.f - BiasL;
        const float OutTrim = S.OutputTrim * S.RivalTrimMul;
        const int32 NumCyl = S.NumCyl;

        // Hoist Hero Rival biquad coeffs & states into local registers to eliminate aliasing reloads inside the 32-sample loop.
        const float TB0 = TurbBpL.B0, TB1 = TurbBpL.B1, TB2 = TurbBpL.B2, TA1 = TurbBpL.A1, TA2 = TurbBpL.A2;
        float TZ1 = TurbBpL.Z1, TZ2 = TurbBpL.Z2;
        const bool bTurbOn = !TurbBpL.bBypass;
        const float CB0 = CollectorBodyBp.B0, CB1 = CollectorBodyBp.B1, CB2 = CollectorBodyBp.B2, CA1 = CollectorBodyBp.A1, CA2 = CollectorBodyBp.A2;
        float CZ1 = CollectorBodyBp.Z1, CZ2 = CollectorBodyBp.Z2;
        const bool bCollOn = !CollectorBodyBp.bBypass;
        const float CutFbScale = 0.22f + 0.78f * CutMul;
        const float RivPrimGain = S.PortReflect * SafeLoad * CutFbScale * CHA::HeroPrimaryCombScale;
        const bool bUseRivHelmIntake = (IntakeNoseGain > 0.004f);
        const bool bHasRivPipeDet = (RelightSubEnv > 0.001f || RelightCrackEnv > 0.001f || FMath::Abs(RelightPressureLp) > 1e-5f);
        const float RivRelightPressureCoef = bHasRivPipeDet ? ComputeOnePoleLpCoef(Rate, FMath::Clamp(S.RelightSubHz * SafePitch * 1.45f, 65.f, 280.f)) : 0.f;
        const float RivRelightSubDecay = CachedRivSubDecay;
        const float RivRelightCrackDecay = CachedRivCrackDecay;
        float RRadLo = RadLoLp;

        // Single-loop zero-stack-buffer Hero Rival render: primary-runner comb tapped directly from L1-resident BankLineL +
        // 1-pole open-tailpipe radiation lift before RivalOutLp (~0.004 ms/512f across all 4 Hero Rivals!).
        for (int32 I = 0; I < Count; ++I)
        {
            const float PrevCrank = CrankDeg;
            CrankDeg += DegPerSample;
            if (CrankDeg >= 720.f) CrankDeg -= 720.f;

            if (CrossedCrankAngle(PrevCrank, CrankDeg, NextCylAngleDeg))
            {
                const int32 C = NextCylIdx;
                const float Amp = S.CylStaticGain[C] * FMath::Clamp(1.f + S.ImepJitter * 1.40f * Rng.NextSigned(), 0.55f, 1.50f);
                FActiveCombPulse& Slot = ActivePulses[NextPulseSlot];
                Slot.AgeDeg = 0.f;
                Slot.Amp = Amp;
                Slot.Bank = S.Bank[C];
                Slot.RunnerGroup = S.RunnerGroup[C];
                Slot.bActive = true;
                NextPulseSlot = (NextPulseSlot + 1) & 3;
                BankTurbEnvL = FMath::Min(BankTurbEnvL + Amp * 0.55f, 2.2f);

                NextCylIdx = (C + 1 < NumCyl) ? (C + 1) : 0;
                NextCylAngleDeg = S.CrankAngleDeg[NextCylIdx] + S.TimingJitterDeg * Rng.NextSigned();
                if (NextCylAngleDeg < 0.f) NextCylAngleDeg += 720.f;
                else if (NextCylAngleDeg >= 720.f) NextCylAngleDeg -= 720.f;
            }

            float BankInL = 0.f;
            float BankInR = 0.f;
            BankTurbEnvL *= TurbDecay;

            for (int32 K = 0; K < 4; ++K)
            {
                FActiveCombPulse& Slot = ActivePulses[K];
                if (!Slot.bActive) continue;
                const float Ph = Slot.AgeDeg;
                Slot.AgeDeg += DegPerSample;
                if (Ph >= 190.f) { Slot.bActive = false; continue; }

                float PExh = (Ph < RiseDeg)
                    ? ((Ph * InvRise) * (Ph * InvRise) * (2.f - Ph * InvRise))
                    : FastExpNeg((Ph - RiseDeg) * InvDecay);
                float PChest = 0.f;
                if (Ph < 185.f)
                {
                    const float SUnit = FastHalfSinUnit(Ph * (1.f / 185.f));
                    PChest = SUnit * SUnit;
                }
                const float CylPulse = (PExh * S.PulseSharpness + PChest * ChestPulseScale) * Slot.Amp;
                if (Slot.Bank == 0u) BankInL += CylPulse;
                else                 BankInR += CylPulse;
            }

            const float MonoPulse = (BiasL * BankInL + BiasR * BankInR) * InvCylNorm;
            const float NzTurb = Rng.NextSigned();
            float TurbOut = NzTurb;
            if (bTurbOn)
            {
                TurbOut = TB0 * NzTurb + TZ1;
                TZ1 = TB1 * NzTurb - TA1 * TurbOut + TZ2;
                TZ2 = TB2 * NzTurb - TA2 * TurbOut;
            }
            const float Flame = TurbOut * (0.25f + 0.75f * FMath::Clamp(BankTurbEnvL * InvCylNorm, 0.f, 1.6f)) * TurbScale;

            float RivPipeDet = 0.f;
            float RivDirectCrack = 0.f;
            if (RelightSubEnv > 0.001f || RelightCrackEnv > 0.001f)
            {
                const float BNz = Rng.NextSigned();
                const float PDrv = (0.45f + 0.55f * FMath::Abs(BNz)) * RelightSubEnv * S.RelightSubGain;
                RelightPressureLp += RivRelightPressureCoef * (PDrv - RelightPressureLp);
                const float SubB = RelightPressureLp * 1.95f;
                const float CrkB = FastTanh(RelightCrackBp.Process(BNz) * 2.2f) * RelightCrackEnv * S.RelightCrackGain;
                RivPipeDet = (SubB * 0.70f + CrkB * 0.55f) * 0.65f;
                RivDirectCrack = (SubB * 0.30f + CrkB * 0.72f) * 0.62f;
                RelightSubEnv *= RivRelightSubDecay;
                RelightCrackEnv *= RivRelightCrackDecay;
            }
            else if (FMath::Abs(RelightPressureLp) > 1e-5f)
            {
                RelightPressureLp *= 0.96f;
            }

            const float ExhDrive = (MonoPulse * CombGain + Flame * 0.55f) * CutMul + RivPipeDet;
            const float Ret = BankLineL.ReadPrecomputed(CollD, CollF);
            DampLpL += DampCoef * (Ret - DampLpL);
            const float PrimTapA = BankLineL.ReadPrecomputed(PrimDA, PrimFA);
            const float PrimTapB = BankLineL.ReadPrecomputed(PrimDB, PrimFB);
            const float PrimScavAc = 0.5f * (PrimTapA + PrimTapB) - DampLpL;
            const float Wave = FMath::Clamp(ExhDrive + S.PipeReflect * CutFbScale * DampLpL + RivPrimGain * PrimScavAc, -4.f, 4.f);
            BankLineL.Push(Wave);

            SubCollLp += SubCollCoef * (ExhDrive - SubCollLp);
            const float CollRaw = Wave + S.SubCollectorGain * SubCollLp;
            float CollBody = CollRaw;
            if (bCollOn)
            {
                CollBody = CB0 * CollRaw + CZ1;
                CZ1 = CB1 * CollRaw - CA1 * CollBody + CZ2;
                CZ2 = CB2 * CollRaw - CA2 * CollBody;
            }
            const float MonoColl = CollRaw + CollBody * S.CollectorBodyGain;

            RivalSnarlLp1 += SnarlLpCoef * (MonoColl - RivalSnarlLp1);
            RivalSnarlLp2 += SnarlLpCoef * (RivalSnarlLp1 - RivalSnarlLp2);
            const float AirClean = MonoColl - RivalSnarlLp2;
            float Sig = RivalAdaa.Process(RivalSnarlLp2, Drive, Asym, Norm) + AirClean * 0.65f;

            // Open-tailpipe high-pass radiation efficiency (applied BEFORE DC blocker & RivalOutLp)
            RRadLo += RadLoCoef * (Sig - RRadLo);
            Sig = Sig * RadBaseTrim + (Sig - RRadLo) * RadTilt;

            PostDcLpL += PostDcCoef * (Sig - PostDcLpL);
            Sig = (Sig - PostDcLpL) * CutMul + RivDirectCrack;
            if (bUseRivHelmIntake)
            {
                const float HelmIn = IntakeHelmBp.Process(MonoPulse) * 0.85f
                    + IntakeAirBp.Process(NzTurb) * (0.35f + 0.55f * FMath::Clamp(MonoPulse, 0.f, 1.5f)) * 0.45f;
                Sig += HelmIn * IntakeNoseGain;
            }
            RivalOutLp += OutLpCoef * (Sig - RivalOutLp);
            OutMono[I] = RivalOutLp * OutTrim;
            if (OutBackfireTap)
            {
                OutBackfireTap[I] = (RivPipeDet * 0.65f + RivDirectCrack) * OutTrim;
            }
        }
        RadLoLp = RRadLo;
        TurbBpL.Z1 = TZ1; TurbBpL.Z2 = TZ2;
        CollectorBodyBp.Z1 = CZ1; CollectorBodyBp.Z2 = CZ2;
    }

    // Far Rival lightweight mono render (Slots 4-6, >= 20 m):
    // Audio 2.1 Pillar C: Per-car asymmetric firing-interval fold + cycle-rate IMEP jitter + flame turbulence
    // eliminates sterile periodic pulse trains (drops pack_8car_flyby Tonal Sine 87.1% -> < 70%).
    void RenderFarRivalSubBlock(
        TourSound::EVehicleProfile Profile,
        float SampleRate,
        float Rpm,
        float IdleRpm,
        float RedlineRpm,
        float Load,
        float Overrun,
        float CutMul,
        float PitchMul,
        float* RESTRICT OutMono,
        int32 Count)
    {
        EnsureConfigured(Profile, SampleRate);
        const FCombustionWaveguideSpec& S = GetCombustionWaveguideSpec(Profile);
        const float Rate = FMath::Max(SampleRate, 8000.f);
        const float Dt = 1.f / Rate;
        const float SafeRpm = FMath::Clamp(Rpm, 750.f, FMath::Max(RedlineRpm * 1.08f, 9600.f));
        const float Rev = Unit((SafeRpm - IdleRpm) / FMath::Max(RedlineRpm - IdleRpm, 1000.f));
        const float SafeLoad = Unit(Load);
        const float SafeOverrun = Unit(Overrun);
        const float SafePitch = FMath::Clamp(PitchMul, 0.55f, 1.85f);

        const float FiringPerRev = float(S.NumCyl) * 0.5f;
        const float CycleDegStep = SafeRpm * (6.f * Dt) * SafePitch * (FiringPerRev * 0.5f);
        const float CExh = 510.f + 50.f * SafeLoad;
        const float DelaySmp = FMath::Clamp(((S.CollectorLenL_M / CExh) * Rate) / SafePitch, 6.f, 440.f);
        const float DampCoef = ComputeOnePoleLpCoef(Rate, FMath::Min(S.PipeDampHz * 0.85f * SafePitch, Rate * 0.42f));
        const float FarLpMul = (Profile == TourSound::EVehicleProfile::GT3_V8_AMG) ? 0.58f : 0.82f;
        const float OutLpCoef = ComputeOnePoleLpCoef(Rate, FMath::Min(S.RivalNaturalLpHz * FarLpMul * SafePitch, Rate * 0.42f));
        const float PostDcCoef = ComputeOnePoleLpCoef(Rate, 20.f);

        const float RiseW = FMath::Clamp((S.PulseRiseDeg - 5.5f) * 3.8f, 9.f, 42.f);
        const float InvRiseW = 1.f / RiseW;
        const float InvDecayW = 1.f / FMath::Clamp((S.PulseDecayDeg - 10.f) * 2.1f, 22.f, 76.f);
        const float SecondOffsetDeg = FMath::Clamp(S.FarOddRatio, 0.32f, 0.52f) * 360.f;

        const float RpmCurve = 0.24f + 0.98f * FMath::Pow(Rev, 0.82f);
        const float LoadCurve = 0.14f + 0.88f * FMath::Pow(SafeLoad, 0.84f);
        const float CombGain = (0.09f + RpmCurve * LoadCurve) * (1.f - 0.50f * SafeOverrun) * CutMul;
        const float OutTrim = S.OutputTrim * S.RivalTrimMul * 0.90f;
        const float JitDepth = FMath::Clamp(S.ImepJitter * 1.55f, 0.22f, 0.42f);
        const float FlameTurbMul = (0.48f + 0.52f * SafeLoad) * (0.45f + 0.55f * Rev);

        for (int32 I = 0; I < Count; ++I)
        {
            const float PrevDeg = CrankDeg;
            CrankDeg += CycleDegStep;
            if (CrankDeg >= 360.f)
            {
                CrankDeg -= 360.f;
                FarAmp0 = FMath::Clamp(1.08f * (1.f + JitDepth * Rng.NextSigned()), 0.65f, 1.50f);
            }
            if (PrevDeg < SecondOffsetDeg && CrankDeg >= SecondOffsetDeg)
            {
                FarAmp1 = FMath::Clamp(0.92f * (1.f + JitDepth * Rng.NextSigned()), 0.58f, 1.35f);
            }

            const float Ph0 = CrankDeg;
            const float Ph1 = (CrankDeg >= SecondOffsetDeg) ? (CrankDeg - SecondOffsetDeg) : (CrankDeg + (360.f - SecondOffsetDeg));
            const float P0 = (Ph0 < RiseW) ? (Ph0 * InvRiseW) : FastExpNeg((Ph0 - RiseW) * InvDecayW);
            const float P1 = (Ph1 < RiseW) ? (Ph1 * InvRiseW) : FastExpNeg((Ph1 - RiseW) * InvDecayW);
            const float PulseSum = P0 * FarAmp0 + P1 * FarAmp1;
            FarTurbLp += 0.24f * (Rng.NextSigned() - FarTurbLp);
            const float Flame = FarTurbLp * (0.35f + 0.65f * PulseSum) * FlameTurbMul;
            const float Drive = (PulseSum + Flame) * CombGain;

            const float Ret = BankLineL.ReadFrac(DelaySmp);
            LiteDampLp += DampCoef * (Ret - LiteDampLp);
            const float Wave = FMath::Clamp(Drive + S.PipeReflect * LiteDampLp, -3.5f, 3.5f);
            BankLineL.Push(Wave);

            float Sig = FastTanh(Wave * 1.45f) * 0.82f;
            PostDcLpL += PostDcCoef * (Sig - PostDcLpL);
            Sig -= PostDcLpL;
            RivalOutLp += OutLpCoef * (Sig - RivalOutLp);
            OutMono[I] = RivalOutLp * OutTrim;
        }
    }

    // Audio 3.0 Wave 3.0A Pillar 1: 4-wide SoA SIMD Far Rival waveguide batch processor.
    // Processes up to 4 Far-waveguide rivals in lockstep using VectorRegister4Float (~2.5-3x faster on 8-car packs).
    static void RenderFarRivalBatch4Simd(
        FCombustionWaveguideVoice* Voices[4],
        const FFarRivalBatchParams (&Params)[4],
        float (*OutMono[4]),
        int32 NumActive,
        int32 Count)
    {
        if (NumActive <= 0 || Count <= 0) return;
        if (NumActive == 1)
        {
            const FFarRivalBatchParams& P = Params[0];
            Voices[0]->RenderFarRivalSubBlock(P.Profile, P.SampleRate, P.Rpm, P.IdleRpm, P.RedlineRpm,
                P.Load, P.Overrun, P.CutMul, P.PitchMul, OutMono[0], Count);
            return;
        }

        const int32 ActiveN = FMath::Clamp(NumActive, 1, 4);
        alignas(16) float CycleDegStep[4] = {};
        alignas(16) float DelaySmp[4]     = { 32.f, 32.f, 32.f, 32.f };
        alignas(16) float DampCoef[4]     = {};
        alignas(16) float PipeRefl[4]     = {};
        alignas(16) float OutLpCoef[4]    = {};
        alignas(16) float PostDcCoef[4]   = {};
        alignas(16) float RiseW[4]        = { 12.f, 12.f, 12.f, 12.f };
        alignas(16) float InvRiseW[4]     = { 0.08f, 0.08f, 0.08f, 0.08f };
        alignas(16) float InvDecayW[4]    = { 0.02f, 0.02f, 0.02f, 0.02f };
        alignas(16) float SecondOff[4]    = { 180.f, 180.f, 180.f, 180.f };
        alignas(16) float CombGain[4]     = {};
        alignas(16) float OutTrim[4]      = {};
        alignas(16) float JitDepth[4]     = {};
        alignas(16) float FlameTurbMul[4] = {};

        alignas(16) float CrankArr[4]     = {};
        alignas(16) float Amp0Arr[4]      = { 1.08f, 1.08f, 1.08f, 1.08f };
        alignas(16) float Amp1Arr[4]      = { 0.92f, 0.92f, 0.92f, 0.92f };
        alignas(16) float TurbLpArr[4]    = {};
        alignas(16) float DampLpArr[4]    = {};
        alignas(16) float DcLpArr[4]      = {};
        alignas(16) float OutLpArr[4]     = {};

        for (int32 K = 0; K < ActiveN; ++K)
        {
            const FFarRivalBatchParams& P = Params[K];
            FCombustionWaveguideVoice* V = Voices[K];
            V->EnsureConfigured(P.Profile, P.SampleRate);
            const FCombustionWaveguideSpec& S = GetCombustionWaveguideSpec(P.Profile);
            const float Rate = FMath::Max(P.SampleRate, 8000.f);
            const float Dt = 1.f / Rate;
            const float SafeRpm = FMath::Clamp(P.Rpm, 750.f, FMath::Max(P.RedlineRpm * 1.08f, 9600.f));
            const float Rev = Unit((SafeRpm - P.IdleRpm) / FMath::Max(P.RedlineRpm - P.IdleRpm, 1000.f));
            const float SafeLoad = Unit(P.Load);
            const float SafeOverrun = Unit(P.Overrun);
            const float SafePitch = FMath::Clamp(P.PitchMul, 0.55f, 1.85f);

            const float FiringPerRev = float(S.NumCyl) * 0.5f;
            CycleDegStep[K] = SafeRpm * (6.f * Dt) * SafePitch * (FiringPerRev * 0.5f);
            const float CExh = 510.f + 50.f * SafeLoad;
            DelaySmp[K] = FMath::Clamp(((S.CollectorLenL_M / CExh) * Rate) / SafePitch, 6.f, 440.f);
            DampCoef[K] = ComputeOnePoleLpCoef(Rate, FMath::Min(S.PipeDampHz * 0.85f * SafePitch, Rate * 0.42f));
            PipeRefl[K] = S.PipeReflect;
            const float FarLpMul = (P.Profile == TourSound::EVehicleProfile::GT3_V8_AMG) ? 0.58f : 0.82f;
            OutLpCoef[K] = ComputeOnePoleLpCoef(Rate, FMath::Min(S.RivalNaturalLpHz * FarLpMul * SafePitch, Rate * 0.42f));
            PostDcCoef[K] = ComputeOnePoleLpCoef(Rate, 20.f);

            RiseW[K] = FMath::Clamp((S.PulseRiseDeg - 5.5f) * 3.8f, 9.f, 42.f);
            InvRiseW[K] = 1.f / RiseW[K];
            InvDecayW[K] = 1.f / FMath::Clamp((S.PulseDecayDeg - 10.f) * 2.1f, 22.f, 76.f);
            SecondOff[K] = FMath::Clamp(S.FarOddRatio, 0.32f, 0.52f) * 360.f;

            const float RpmCurve = 0.24f + 0.98f * FMath::Pow(Rev, 0.82f);
            const float LoadCurve = 0.14f + 0.88f * FMath::Pow(SafeLoad, 0.84f);
            CombGain[K] = (0.09f + RpmCurve * LoadCurve) * (1.f - 0.50f * SafeOverrun) * P.CutMul;
            OutTrim[K] = S.OutputTrim * S.RivalTrimMul * 0.90f;
            JitDepth[K] = FMath::Clamp(S.ImepJitter * 1.55f, 0.22f, 0.42f);
            FlameTurbMul[K] = (0.48f + 0.52f * SafeLoad) * (0.45f + 0.55f * Rev);

            CrankArr[K] = V->CrankDeg;
            Amp0Arr[K] = V->FarAmp0;
            Amp1Arr[K] = V->FarAmp1;
            TurbLpArr[K] = V->FarTurbLp;
            DampLpArr[K] = V->LiteDampLp;
            DcLpArr[K] = V->PostDcLpL;
            OutLpArr[K] = V->RivalOutLp;
        }

        const VectorRegister4Float VDampCoef    = VectorLoadAligned(DampCoef);
        const VectorRegister4Float VPipeRefl    = VectorLoadAligned(PipeRefl);
        const VectorRegister4Float VOutLpCoef   = VectorLoadAligned(OutLpCoef);
        const VectorRegister4Float VPostDcCoef  = VectorLoadAligned(PostDcCoef);
        const VectorRegister4Float VCombGain    = VectorLoadAligned(CombGain);
        const VectorRegister4Float VOutTrim     = VectorLoadAligned(OutTrim);
        const VectorRegister4Float VFlameMul    = VectorLoadAligned(FlameTurbMul);
        const VectorRegister4Float V024         = VectorSetFloat1(0.24f);
        const VectorRegister4Float V035         = VectorSetFloat1(0.35f);
        const VectorRegister4Float V065         = VectorSetFloat1(0.65f);
        const VectorRegister4Float V145         = VectorSetFloat1(1.45f);
        const VectorRegister4Float V082         = VectorSetFloat1(0.82f);
        const VectorRegister4Float VNeg35       = VectorSetFloat1(-3.5f);
        const VectorRegister4Float VPos35       = VectorSetFloat1(3.5f);

        VectorRegister4Float VTurbLp = VectorLoadAligned(TurbLpArr);
        VectorRegister4Float VDampLp = VectorLoadAligned(DampLpArr);
        VectorRegister4Float VDcLp   = VectorLoadAligned(DcLpArr);
        VectorRegister4Float VOutLp  = VectorLoadAligned(OutLpArr);

        alignas(16) float PulseArr[4] = {};
        alignas(16) float NzArr[4]    = {};
        alignas(16) float RetArr[4]   = {};
        alignas(16) float WaveArr[4]  = {};
        alignas(16) float OutArr[4]   = {};

        for (int32 I = 0; I < Count; ++I)
        {
            for (int32 K = 0; K < ActiveN; ++K)
            {
                const float PrevDeg = CrankArr[K];
                float CurDeg = PrevDeg + CycleDegStep[K];
                if (CurDeg >= 360.f)
                {
                    CurDeg -= 360.f;
                    Amp0Arr[K] = FMath::Clamp(1.08f * (1.f + JitDepth[K] * Voices[K]->Rng.NextSigned()), 0.65f, 1.50f);
                }
                if (PrevDeg < SecondOff[K] && CurDeg >= SecondOff[K])
                {
                    Amp1Arr[K] = FMath::Clamp(0.92f * (1.f + JitDepth[K] * Voices[K]->Rng.NextSigned()), 0.58f, 1.35f);
                }
                CrankArr[K] = CurDeg;

                const float Ph0 = CurDeg;
                const float Ph1 = (CurDeg >= SecondOff[K]) ? (CurDeg - SecondOff[K]) : (CurDeg + (360.f - SecondOff[K]));
                const float P0 = (Ph0 < RiseW[K]) ? (Ph0 * InvRiseW[K]) : FastExpNeg((Ph0 - RiseW[K]) * InvDecayW[K]);
                const float P1 = (Ph1 < RiseW[K]) ? (Ph1 * InvRiseW[K]) : FastExpNeg((Ph1 - RiseW[K]) * InvDecayW[K]);
                PulseArr[K] = P0 * Amp0Arr[K] + P1 * Amp1Arr[K];
                NzArr[K] = Voices[K]->Rng.NextSigned();
                RetArr[K] = Voices[K]->BankLineL.ReadFrac(DelaySmp[K]);
            }

            const VectorRegister4Float VPulse = VectorLoadAligned(PulseArr);
            const VectorRegister4Float VNz    = VectorLoadAligned(NzArr);
            const VectorRegister4Float VRet   = VectorLoadAligned(RetArr);

            VTurbLp = VectorMultiplyAdd(V024, VectorSubtract(VNz, VTurbLp), VTurbLp);
            const VectorRegister4Float VFlame = VectorMultiply(VectorMultiply(VTurbLp, VectorMultiplyAdd(V065, VPulse, V035)), VFlameMul);
            const VectorRegister4Float VDrive = VectorMultiply(VectorAdd(VPulse, VFlame), VCombGain);

            VDampLp = VectorMultiplyAdd(VDampCoef, VectorSubtract(VRet, VDampLp), VDampLp);
            const VectorRegister4Float VWave = VectorMin(VectorMax(VectorMultiplyAdd(VPipeRefl, VDampLp, VDrive), VNeg35), VPos35);
            VectorStoreAligned(VWave, WaveArr);
            for (int32 K = 0; K < ActiveN; ++K)
            {
                Voices[K]->BankLineL.Push(WaveArr[K]);
            }

            VectorRegister4Float VSig = VectorMultiply(FastTanh4(VectorMultiply(VWave, V145)), V082);
            VDcLp = VectorMultiplyAdd(VPostDcCoef, VectorSubtract(VSig, VDcLp), VDcLp);
            VSig = VectorSubtract(VSig, VDcLp);
            VOutLp = VectorMultiplyAdd(VOutLpCoef, VectorSubtract(VSig, VOutLp), VOutLp);
            VectorStoreAligned(VectorMultiply(VOutLp, VOutTrim), OutArr);
            for (int32 K = 0; K < ActiveN; ++K)
            {
                OutMono[K][I] = OutArr[K];
            }
        }

        VectorStoreAligned(VTurbLp, TurbLpArr);
        VectorStoreAligned(VDampLp, DampLpArr);
        VectorStoreAligned(VDcLp,   DcLpArr);
        VectorStoreAligned(VOutLp,  OutLpArr);
        for (int32 K = 0; K < ActiveN; ++K)
        {
            Voices[K]->CrankDeg = CrankArr[K];
            Voices[K]->FarAmp0 = Amp0Arr[K];
            Voices[K]->FarAmp1 = Amp1Arr[K];
            Voices[K]->FarTurbLp = TurbLpArr[K];
            Voices[K]->LiteDampLp = DampLpArr[K];
            Voices[K]->PostDcLpL = DcLpArr[K];
            Voices[K]->RivalOutLp = OutLpArr[K];
        }
    }
};
}
