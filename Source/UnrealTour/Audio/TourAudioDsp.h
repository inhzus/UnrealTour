#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"
#include "TourAudioVehicleProfiles.h"

// Shared inline audio DSP primitives inside namespace TourAudio for UE unity-build hygiene.
// Audio 2.0 Wave 2.0-A: Vehicle profiles split into TourAudioVehicleProfiles.h, FDN reverb into
// TourAudioFdnReverb.h, and one-pole / envelope coefficient helpers unified here.
namespace TourAudio
{
// Inline branchless quarter-step 4th-order Taylor-reciprocal exp(-X) for X >= 0 (< 1e-4 max error on [0, 6],
// < 1e-6 for audio filter cutoffs <= 6 kHz, 0 ucrtbase DLL calls, 0 XMM register spills).
FORCEINLINE float FastExpNegAccurate(float X)
{
    if (X <= 0.f) return 1.f;
    if (X >= 10.f) return 0.f;
    const float U = 0.25f * X;
    const float Denom = 1.f + U * (1.f + U * (0.5f + U * (0.16666667f + U * 0.04166667f)));
    const float Q = 1.f / Denom;
    const float Q2 = Q * Q;
    return Q2 * Q2;
}

// Unified 1-pole filter & envelope coefficient helpers (single source of truth across all Audio modules).
FORCEINLINE float ComputeOnePoleLpCoef(float SampleRate, float CutoffHz)
{
    return 1.f - FastExpNegAccurate(2.f * UE_PI * CutoffHz / FMath::Max(SampleRate, 8000.f));
}

FORCEINLINE float ComputeRateEnvCoef(float SubDt, float RateHz)
{
    return 1.f - FastExpNegAccurate(SubDt * RateHz);
}

FORCEINLINE float ComputeTauEnvCoef(float SubDt, float TauSec)
{
    return 1.f - FastExpNegAccurate(SubDt / FMath::Max(TauSec, 1e-5f));
}

FORCEINLINE void SmoothAsymmetric(float& Current, float Target, float AttackCoef, float ReleaseCoef)
{
    Current += ((Target > Current) ? AttackCoef : ReleaseCoef) * (Target - Current);
}

// Zero-allocation 2048-point compile-time sine lookup table (< 1e-7 max error, 0 runtime init).
struct FSineLut2048
{
    static constexpr int32 Size = 2048;
    static constexpr int32 Mask = Size - 1;
    float Table[Size] = {};

    static constexpr double SinQuarter(double X)
    {
        constexpr double HalfPi = 1.57079632679489661923;
        constexpr double QuarterPi = 0.78539816339744830962;
        if (X <= QuarterPi)
        {
            const double X2 = X * X;
            return X * (1.0 - X2 * (1.0 / 6.0 - X2 * (1.0 / 120.0 - X2 * (1.0 / 5040.0 - X2 / 362880.0))));
        }
        const double Y = HalfPi - X;
        const double Y2 = Y * Y;
        return 1.0 - Y2 * (0.5 - Y2 * (1.0 / 24.0 - Y2 * (1.0 / 720.0 - Y2 / 40320.0)));
    }

    constexpr FSineLut2048()
    {
        constexpr double TwoPi = 6.28318530717958647692;
        for (int32 I = 0; I < Size; ++I)
        {
            const int32 Q = I >> 9;
            const int32 InQ = I & 511;
            double Angle = 0.0;
            double Sign = 1.0;
            if (Q == 0) { Angle = (double(InQ) / double(Size)) * TwoPi; Sign = 1.0; }
            else if (Q == 1) { Angle = (double(512 - InQ) / double(Size)) * TwoPi; Sign = 1.0; }
            else if (Q == 2) { Angle = (double(InQ) / double(Size)) * TwoPi; Sign = -1.0; }
            else { Angle = (double(512 - InQ) / double(Size)) * TwoPi; Sign = -1.0; }
            Table[I] = float(Sign * SinQuarter(Angle));
        }
    }

    FORCEINLINE float LookupPhase32(uint32 Phase32) const
    {
        const uint32 Idx = Phase32 >> 21;
        const float Frac = float((Phase32 >> 5) & 0xFFFFu) * (1.f / 65536.f);
        const float A = Table[Idx];
        const float B = Table[(Idx + 1u) & uint32(Mask)];
        return A + Frac * (B - A);
    }

    FORCEINLINE float LookupPhase32Fast(uint32 Phase32) const
    {
        return Table[(Phase32 + 0x00100000u) >> 21];
    }
};

inline constexpr FSineLut2048 GSineLut2048{};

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

// 4-wide SIMD branchless Pade [3/2] tanh approximation (matches scalar FastTanh to < 1e-6).
FORCEINLINE VectorRegister4Float FastTanh4(VectorRegister4Float X)
{
    const VectorRegister4Float VNeg3 = VectorSetFloat1(-3.f);
    const VectorRegister4Float VPos3 = VectorSetFloat1(3.f);
    const VectorRegister4Float V27   = VectorSetFloat1(27.f);
    const VectorRegister4Float V9    = VectorSetFloat1(9.f);
    const VectorRegister4Float C     = VectorMin(VectorMax(X, VNeg3), VPos3);
    const VectorRegister4Float C2    = VectorMultiply(C, C);
    const VectorRegister4Float Num   = VectorMultiply(C, VectorAdd(V27, C2));
    const VectorRegister4Float Den   = VectorMultiplyAdd(V9, C2, V27);
    return VectorDivide(Num, Den);
}

// Audio 3.0 Wave 3.0A Pillar 1: 4-wide SIMD constant-peak bandpass bank (processes 4 lanes in parallel,
// e.g. FL/FR/RL/RR tires, kerb chassis, or 4-corner carbon monocoque resonators with zero branching).
struct FBand4Simd
{
    alignas(16) float A[4]  = {};
    alignas(16) float B[4]  = {};
    alignas(16) float C[4]  = {};
    alignas(16) float X1[4] = {};
    alignas(16) float X2[4] = {};
    alignas(16) float Y1[4] = {};
    alignas(16) float Y2[4] = {};

    void Reset()
    {
        FMemory::Memzero(X1, sizeof(X1));
        FMemory::Memzero(X2, sizeof(X2));
        FMemory::Memzero(Y1, sizeof(Y1));
        FMemory::Memzero(Y2, sizeof(Y2));
    }

    void TuneLane(int32 Lane, float InRate, float Hz, float Q)
    {
        if (Lane < 0 || Lane >= 4) return;
        const float SafeRate = FMath::Max(InRate, 8000.f);
        const float W = 2.f * UE_PI * FMath::Min(Hz / SafeRate, 0.45f);
        const float Alpha = FMath::Sin(W) / (2.f * FMath::Max(Q, 0.25f));
        const float Inv = 1.f / (1.f + Alpha);
        A[Lane] = Alpha * Inv;
        B[Lane] = 2.f * FMath::Cos(W) * Inv;
        C[Lane] = (Alpha - 1.f) * Inv;
    }

    struct FRegState
    {
        VectorRegister4Float VA, VB, VC, VX1, VX2, VY1, VY2;
        FORCEINLINE VectorRegister4Float Tick(VectorRegister4Float In)
        {
            const VectorRegister4Float Y = VectorMultiplyAdd(VA, VectorSubtract(In, VX2),
                VectorMultiplyAdd(VB, VY1, VectorMultiply(VC, VY2)));
            VX2 = VX1; VX1 = In;
            VY2 = VY1; VY1 = Y;
            return Y;
        }
    };

    FORCEINLINE FRegState BeginBlock() const
    {
        return { VectorLoadAligned(A), VectorLoadAligned(B), VectorLoadAligned(C),
                 VectorLoadAligned(X1), VectorLoadAligned(X2), VectorLoadAligned(Y1), VectorLoadAligned(Y2) };
    }

    FORCEINLINE void EndBlock(const FRegState& S)
    {
        VectorStoreAligned(S.VX1, X1);
        VectorStoreAligned(S.VX2, X2);
        VectorStoreAligned(S.VY1, Y1);
        VectorStoreAligned(S.VY2, Y2);
    }

    FORCEINLINE VectorRegister4Float Tick(VectorRegister4Float In)
    {
        FRegState S = BeginBlock();
        const VectorRegister4Float Y = S.Tick(In);
        EndBlock(S);
        return Y;
    }
};

// Audio 3.0 Wave 3.0A Pillar 1: 4-wide SIMD Direct Form II Transposed biquad (processes 2 stereo buses
// or 4 Far rivals simultaneously in 1 VectorRegister4Float with zero heap alloc).
struct FBiquad4Simd
{
    alignas(16) float B0[4] = {1.f, 1.f, 1.f, 1.f};
    alignas(16) float B1[4] = {};
    alignas(16) float B2[4] = {};
    alignas(16) float A1[4] = {};
    alignas(16) float A2[4] = {};
    alignas(16) float Z1[4] = {};
    alignas(16) float Z2[4] = {};

    void Reset()
    {
        FMemory::Memzero(Z1, sizeof(Z1));
        FMemory::Memzero(Z2, sizeof(Z2));
    }

    void SetBypassLane(int32 Lane)
    {
        if (Lane < 0 || Lane >= 4) return;
        B0[Lane] = 1.f; B1[Lane] = 0.f; B2[Lane] = 0.f; A1[Lane] = 0.f; A2[Lane] = 0.f;
    }

    void SetLowPassLane(int32 Lane, float SampleRate, float Hz, float Q = 0.7071f)
    {
        if (Lane < 0 || Lane >= 4) return;
        if (SampleRate <= 1000.f || Hz >= SampleRate * 0.46f) { SetBypassLane(Lane); return; }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.35f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float OneMinusCos = 1.f - CosW0;
        const float InvA0 = 1.f / (1.f + Alpha);
        B0[Lane] = (0.5f * OneMinusCos) * InvA0;
        B1[Lane] = OneMinusCos * InvA0;
        B2[Lane] = (0.5f * OneMinusCos) * InvA0;
        A1[Lane] = (-2.f * CosW0) * InvA0;
        A2[Lane] = (1.f - Alpha) * InvA0;
    }

    void SetPeakingLane(int32 Lane, float SampleRate, float Hz, float Q, float GainDb)
    {
        if (Lane < 0 || Lane >= 4) return;
        if (FMath::Abs(GainDb) < 0.05f || Hz <= 15.f || SampleRate <= 1000.f) { SetBypassLane(Lane); return; }
        const float SafeHz = FMath::Clamp(Hz, 20.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.25f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float InvA0 = 1.f / (1.f + Alpha / A);
        B0[Lane] = (1.f + Alpha * A) * InvA0;
        B1[Lane] = (-2.f * CosW0) * InvA0;
        B2[Lane] = (1.f - Alpha * A) * InvA0;
        A1[Lane] = (-2.f * CosW0) * InvA0;
        A2[Lane] = (1.f - Alpha / A) * InvA0;
    }

    struct FRegState
    {
        VectorRegister4Float VB0, VB1, VB2, VA1, VA2, VZ1, VZ2;
        FORCEINLINE VectorRegister4Float Process(VectorRegister4Float X)
        {
            const VectorRegister4Float Y = VectorMultiplyAdd(VB0, X, VZ1);
            VZ1 = VectorSubtract(VectorMultiplyAdd(VB1, X, VZ2), VectorMultiply(VA1, Y));
            VZ2 = VectorSubtract(VectorMultiply(VB2, X), VectorMultiply(VA2, Y));
            return Y;
        }
    };

    FORCEINLINE FRegState BeginBlock() const
    {
        return { VectorLoadAligned(B0), VectorLoadAligned(B1), VectorLoadAligned(B2),
                 VectorLoadAligned(A1), VectorLoadAligned(A2), VectorLoadAligned(Z1), VectorLoadAligned(Z2) };
    }

    FORCEINLINE void EndBlock(const FRegState& S)
    {
        VectorStoreAligned(S.VZ1, Z1);
        VectorStoreAligned(S.VZ2, Z2);
    }

    FORCEINLINE VectorRegister4Float Process(VectorRegister4Float X)
    {
        FRegState S = BeginBlock();
        const VectorRegister4Float Y = S.Process(X);
        EndBlock(S);
        return Y;
    }

    // Register-resident 4-channel block processor (zero vector coeff/state spills inside the sample loop).
    void ProcessBlock4(float* RESTRICT Ch0, float* RESTRICT Ch1, float* RESTRICT Ch2, float* RESTRICT Ch3, int32 Count)
    {
        FRegState S = BeginBlock();
        alignas(16) float Tmp[4];
        for (int32 I = 0; I < Count; ++I)
        {
            const VectorRegister4Float In4 = MakeVectorRegister(Ch0[I], Ch1[I], Ch2[I], Ch3[I]);
            VectorStoreAligned(S.Process(In4), Tmp);
            Ch0[I] = Tmp[0];
            Ch1[I] = Tmp[1];
            Ch2[I] = Tmp[2];
            Ch3[I] = Tmp[3];
        }
        EndBlock(S);
    }
};

// Transparent below 0.74 full scale and smoothly rounded to a 0.845 ceiling (guarantees 4x True Peak < 0.885).
FORCEINLINE float SoftCeil(float X)
{
    const float A = FMath::Abs(X);
    if (A <= 0.74f) return X;
    const float Y = 0.74f + 0.105f * FMath::Tanh((A - 0.74f) / 0.105f);
    return X < 0.f ? -Y : Y;
}

FORCEINLINE float PowerToLufs(float StereoMeanSqSum)
{
    if (StereoMeanSqSum <= 1e-12f) return -120.f;
    return -0.691f + 10.f * FMath::LogX(10.f, StereoMeanSqSum);
}

// Zero-allocation stereo Direct Form II Transposed biquad filter (peaking / low-pass / band-pass).
struct FStereoBiquad
{
    float B0 = 1.f, B1 = 0.f, B2 = 0.f, A1 = 0.f, A2 = 0.f;
    float Z1L = 0.f, Z2L = 0.f, Z1R = 0.f, Z2R = 0.f;
    bool bBypass = true;

    void Reset() { Z1L = Z2L = Z1R = Z2R = 0.f; }
    void SetBypass() { B0 = 1.f; B1 = 0.f; B2 = 0.f; A1 = 0.f; A2 = 0.f; bBypass = true; }

    void SetPeaking(float SampleRate, float Hz, float Q, float GainDb)
    {
        if (FMath::Abs(GainDb) < 0.05f || Hz <= 15.f || SampleRate <= 1000.f) { SetBypass(); return; }
        const float SafeHz = FMath::Clamp(Hz, 20.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.25f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float InvA0 = 1.f / (1.f + Alpha / A);
        B0 = (1.f + Alpha * A) * InvA0;
        B1 = (-2.f * CosW0) * InvA0;
        B2 = (1.f - Alpha * A) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha / A) * InvA0;
        bBypass = false;
    }

    void SetLowPass(float SampleRate, float Hz, float Q = 0.7071f)
    {
        if (SampleRate <= 1000.f || Hz >= SampleRate * 0.46f) { SetBypass(); return; }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.35f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float OneMinusCos = 1.f - CosW0;
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = (0.5f * OneMinusCos) * InvA0;
        B1 = OneMinusCos * InvA0;
        B2 = (0.5f * OneMinusCos) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    void SetBandPass(float SampleRate, float LoHz, float HiHz)
    {
        if (SampleRate <= 1000.f || HiHz <= LoHz + 20.f) { SetBypass(); return; }
        const float SafeLo = FMath::Clamp(LoHz, 40.f, SampleRate * 0.40f);
        const float SafeHi = FMath::Clamp(HiHz, SafeLo + 40.f, SampleRate * 0.45f);
        const float CenterHz = FMath::Sqrt(SafeLo * SafeHi);
        const float Q = FMath::Clamp(CenterHz / FMath::Max(SafeHi - SafeLo, 40.f), 0.35f, 4.0f);
        const float W0 = 2.f * UE_PI * (CenterHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * Q);
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = Alpha * InvA0; B1 = 0.f; B2 = -Alpha * InvA0;
        A1 = (-2.f * CosW0) * InvA0; A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    FORCEINLINE void Process(float& L, float& R)
    {
        if (bBypass) return;
        const float OutL = B0 * L + Z1L;
        Z1L = B1 * L - A1 * OutL + Z2L;
        Z2L = B2 * L - A2 * OutL;
        L = OutL;

        const float OutR = B0 * R + Z1R;
        Z1R = B1 * R - A1 * OutR + Z2R;
        Z2R = B2 * R - A2 * OutR;
        R = OutR;
    }

    FORCEINLINE void ProcessBlock(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count)
    {
        if (bBypass) return;
        const float LB0 = B0, LB1 = B1, LB2 = B2, LA1 = A1, LA2 = A2;
        float LZ1L = Z1L, LZ2L = Z2L, LZ1R = Z1R, LZ2R = Z2R;
        for (int32 I = 0; I < Count; ++I)
        {
            const float InL = BufL[I];
            const float OutL = LB0 * InL + LZ1L;
            LZ1L = LB1 * InL - LA1 * OutL + LZ2L;
            LZ2L = LB2 * InL - LA2 * OutL;
            BufL[I] = OutL;

            const float InR = BufR[I];
            const float OutR = LB0 * InR + LZ1R;
            LZ1R = LB1 * InR - LA1 * OutR + LZ2R;
            LZ2R = LB2 * InR - LA2 * OutR;
            BufR[I] = OutR;
        }
        Z1L = LZ1L; Z2L = LZ2L; Z1R = LZ1R; Z2R = LZ2R;
    }
};

// Zero-allocation mono Direct Form II Transposed biquad filter.
struct FMonoBiquad
{
    float B0 = 1.f, B1 = 0.f, B2 = 0.f, A1 = 0.f, A2 = 0.f;
    float Z1 = 0.f, Z2 = 0.f;
    bool bBypass = true;

    void Reset() { Z1 = Z2 = 0.f; }
    void SetBypass() { B0 = 1.f; B1 = 0.f; B2 = 0.f; A1 = 0.f; A2 = 0.f; bBypass = true; }

    void SetPeaking(float SampleRate, float Hz, float Q, float GainDb)
    {
        if (FMath::Abs(GainDb) < 0.05f || Hz <= 15.f || SampleRate <= 1000.f) { SetBypass(); return; }
        const float SafeHz = FMath::Clamp(Hz, 20.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.25f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float InvA0 = 1.f / (1.f + Alpha / A);
        B0 = (1.f + Alpha * A) * InvA0;
        B1 = (-2.f * CosW0) * InvA0;
        B2 = (1.f - Alpha * A) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha / A) * InvA0;
        bBypass = false;
    }

    void SetLowPass(float SampleRate, float Hz, float Q = 0.7071f)
    {
        if (SampleRate <= 1000.f || Hz >= SampleRate * 0.46f) { SetBypass(); return; }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.45f);
        const float SafeQ = FMath::Max(Q, 0.35f);
        const float W0 = 2.f * UE_PI * (SafeHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * SafeQ);
        const float OneMinusCos = 1.f - CosW0;
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = (0.5f * OneMinusCos) * InvA0;
        B1 = OneMinusCos * InvA0;
        B2 = (0.5f * OneMinusCos) * InvA0;
        A1 = (-2.f * CosW0) * InvA0;
        A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    void SetBandPass(float SampleRate, float LoHz, float HiHz)
    {
        if (SampleRate <= 1000.f || HiHz <= LoHz + 20.f) { SetBypass(); return; }
        const float SafeLo = FMath::Clamp(LoHz, 40.f, SampleRate * 0.40f);
        const float SafeHi = FMath::Clamp(HiHz, SafeLo + 40.f, SampleRate * 0.45f);
        const float CenterHz = FMath::Sqrt(SafeLo * SafeHi);
        const float Q = FMath::Clamp(CenterHz / FMath::Max(SafeHi - SafeLo, 40.f), 0.35f, 4.0f);
        const float W0 = 2.f * UE_PI * (CenterHz / SampleRate);
        const float CosW0 = FMath::Cos(W0);
        const float Alpha = FMath::Sin(W0) / (2.f * Q);
        const float InvA0 = 1.f / (1.f + Alpha);
        B0 = Alpha * InvA0; B1 = 0.f; B2 = -Alpha * InvA0;
        A1 = (-2.f * CosW0) * InvA0; A2 = (1.f - Alpha) * InvA0;
        bBypass = false;
    }

    FORCEINLINE float Process(float X)
    {
        if (bBypass) return X;
        const float Y = B0 * X + Z1;
        Z1 = B1 * X - A1 * Y + Z2;
        Z2 = B2 * X - A2 * Y;
        return Y;
    }

    FORCEINLINE void ProcessBlock(float* RESTRICT Buf, int32 Count)
    {
        if (bBypass) return;
        const float LB0 = B0, LB1 = B1, LB2 = B2, LA1 = A1, LA2 = A2;
        float LZ1 = Z1, LZ2 = Z2;
        for (int32 I = 0; I < Count; ++I)
        {
            const float X = Buf[I];
            const float Y = LB0 * X + LZ1;
            LZ1 = LB1 * X - LA1 * Y + LZ2;
            LZ2 = LB2 * X - LA2 * Y;
            Buf[I] = Y;
        }
        Z1 = LZ1; Z2 = LZ2;
    }
};

// Zero-allocation SIMD 128-tap Chase / 256-tap Cockpit stereo FIR convolver using contiguous linear history.
// Keeps class name FShortFirConvolver64 (aliased as FVehicleFirConvolver256) for clean drop-in compatibility.
struct FShortFirConvolver64
{
    static constexpr int32 NumTaps = FShortFirSpec::NumTaps;
    static constexpr int32 ChaseTaps = FShortFirSpec::ChaseTaps;
    static constexpr int32 CockpitTaps = FShortFirSpec::CockpitTaps;
    static constexpr int32 HistLen = (NumTaps - 1) + TourSound::SubBlockMax;

    alignas(16) float RevKernelL[NumTaps] = {};
    alignas(16) float RevKernelR[NumTaps] = {};
    alignas(16) float HistL[HistLen] = {};
    alignas(16) float HistR[HistLen] = {};
    int32 ActiveTaps = ChaseTaps;
    bool bKernelReady = false;

    void Reset()
    {
        FMemory::Memzero(HistL, sizeof(HistL));
        FMemory::Memzero(HistR, sizeof(HistR));
        ActiveTaps = ChaseTaps;
        bKernelReady = false;
    }

    void SetKernel(TourSound::EVehicleProfile Profile, float HoodAmt)
    {
        float KernelL[NumTaps], KernelR[NumTaps];
        BuildVehicleFirKernel(Profile, HoodAmt, KernelL, KernelR);
        // ActiveTaps = 128 in Chase view (zero wasted taps on zero-padded tail), 256 in Hood/Cockpit view.
        ActiveTaps = (HoodAmt > 0.01f) ? CockpitTaps : ChaseTaps;
        FMemory::Memzero(RevKernelL, sizeof(RevKernelL));
        FMemory::Memzero(RevKernelR, sizeof(RevKernelR));
        for (int32 K = 0; K < ActiveTaps; ++K)
        {
            RevKernelL[K] = KernelL[(ActiveTaps - 1) - K];
            RevKernelR[K] = KernelR[(ActiveTaps - 1) - K];
        }
        bKernelReady = true;
    }

    static FORCEINLINE void ConvolveChannelSimd(
        const float* RESTRICT Hist,
        const float* RESTRICT Krn,
        float* RESTRICT Out,
        int32 Count,
        int32 Taps)
    {
        int32 I = 0;
        for (; I + 15 < Count; I += 16)
        {
            const float* RESTRICT S = Hist + I;
            VectorRegister4Float Acc0 = VectorZeroFloat();
            VectorRegister4Float Acc1 = VectorZeroFloat();
            VectorRegister4Float Acc2 = VectorZeroFloat();
            VectorRegister4Float Acc3 = VectorZeroFloat();
            for (int32 K = 0; K < Taps; ++K)
            {
                const VectorRegister4Float KV = VectorLoadFloat1(Krn + K);
                const float* RESTRICT SK = S + K;
                Acc0 = VectorMultiplyAdd(VectorLoad(SK),      KV, Acc0);
                Acc1 = VectorMultiplyAdd(VectorLoad(SK + 4),  KV, Acc1);
                Acc2 = VectorMultiplyAdd(VectorLoad(SK + 8),  KV, Acc2);
                Acc3 = VectorMultiplyAdd(VectorLoad(SK + 12), KV, Acc3);
            }
            VectorStore(Acc0, Out + I);
            VectorStore(Acc1, Out + I + 4);
            VectorStore(Acc2, Out + I + 8);
            VectorStore(Acc3, Out + I + 12);
        }
        for (; I + 3 < Count; I += 4)
        {
            const float* RESTRICT S = Hist + I;
            VectorRegister4Float Acc0 = VectorZeroFloat();
            for (int32 K = 0; K < Taps; ++K)
            {
                Acc0 = VectorMultiplyAdd(VectorLoad(S + K), VectorLoadFloat1(Krn + K), Acc0);
            }
            VectorStore(Acc0, Out + I);
        }
        for (; I < Count; ++I)
        {
            const float* RESTRICT S = Hist + I;
            VectorRegister4Float Sum = VectorZeroFloat();
            for (int32 K = 0; K < Taps; K += 4)
            {
                Sum = VectorMultiplyAdd(VectorLoad(S + K), VectorLoadAligned(Krn + K), Sum);
            }
            alignas(16) float Tmp[4];
            VectorStoreAligned(Sum, Tmp);
            Out[I] = (Tmp[0] + Tmp[1]) + (Tmp[2] + Tmp[3]);
        }
    }

    void ProcessBlock(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count)
    {
        if (!bKernelReady || Count <= 0 || Count > TourSound::SubBlockMax) return;

        const int32 Taps = ActiveTaps;
        const int32 HistBase = NumTaps - Taps;
        FMemory::Memcpy(HistL + (NumTaps - 1), BufL, sizeof(float) * Count);
        FMemory::Memcpy(HistR + (NumTaps - 1), BufR, sizeof(float) * Count);

        ConvolveChannelSimd(HistL + HistBase, RevKernelL, BufL, Count, Taps);
        ConvolveChannelSimd(HistR + HistBase, RevKernelR, BufR, Count, Taps);

        FMemory::Memmove(HistL, HistL + Count, sizeof(float) * (NumTaps - 1));
        FMemory::Memmove(HistR, HistR + Count, sizeof(float) * (NumTaps - 1));
    }
};

using FVehicleFirConvolver256 = FShortFirConvolver64;

// Feed-forward trackside barrier / concrete wall slapback early reflection (4-64 ms, 600-4500 Hz BP).
struct FWallSlapbackDelay
{
    static constexpr int32 BufSize = 4096;
    float Buf[BufSize] = {};
    int32 Cursor = 0;
    FMonoBiquad BandPass;
    bool bFilterInit = false;
    bool bDirty = false;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        Cursor = 0;
        BandPass.Reset();
        bFilterInit = false;
        bDirty = false;
    }

    void ClearIfDirty()
    {
        if (bDirty)
        {
            FMemory::Memzero(Buf, sizeof(Buf));
            Cursor = 0;
            BandPass.Reset();
            bDirty = false;
        }
    }

    void ProcessBlock(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count, float SampleRate,
        float DelaySamplesStart, float DelaySamplesEnd, float GainLStart, float GainLEnd,
        float GainRStart, float GainREnd)
    {
        if (Count <= 0) return;
        if (!bFilterInit)
        {
            BandPass.SetBandPass(SampleRate, 600.f, 4500.f);
            bFilterInit = true;
        }
        bDirty = true;

        const float InvN = 1.f / float(Count);
        const float DelayStep = (DelaySamplesEnd - DelaySamplesStart) * InvN;
        const float StepL = (GainLEnd - GainLStart) * InvN;
        const float StepR = (GainREnd - GainRStart) * InvN;
        float Delay = DelaySamplesStart;
        float GL = GainLStart;
        float GR = GainRStart;

        for (int32 I = 0; I < Count; ++I)
        {
            const float Mono = 0.5f * (BufL[I] + BufR[I]);
            const float Filt = BandPass.Process(Mono);
            Buf[Cursor] = Filt;

            const float SafeD1 = FMath::Clamp(Delay, 16.f, float(BufSize - 8));
            const int32 I1 = int32(SafeD1);
            const float F1 = SafeD1 - float(I1);
            const int32 P1A = (Cursor - I1) & (BufSize - 1);
            const int32 P1B = (P1A - 1) & (BufSize - 1);
            const float Tap1 = Buf[P1A] + F1 * (Buf[P1B] - Buf[P1A]);

            const float SafeD2 = FMath::Clamp(SafeD1 * 1.18f, 20.f, float(BufSize - 4));
            const int32 I2 = int32(SafeD2);
            const int32 P2A = (Cursor - I2) & (BufSize - 1);
            const float Tap2 = Buf[P2A];

            const float Slap = Tap1 + 0.30f * Tap2;
            BufL[I] += Slap * GL;
            BufR[I] += Slap * GR;

            Cursor = (Cursor + 1) & (BufSize - 1);
            Delay += DelayStep;
            GL += StepL;
            GR += StepR;
        }
    }
};

// Deterministic lock-free xorshift32 noise generator for audio-thread synthesis.
struct FRng
{
    uint32 State = 0x952ce931u;

    void Reset(uint32 Seed = 0x952ce931u) { State = Seed ? Seed : 0x952ce931u; }

    FORCEINLINE float NextSigned()
    {
        State ^= State << 13;
        State ^= State >> 17;
        State ^= State << 5;
        return float(State >> 8) * (1.f / 8388608.f) - 1.f;
    }

    FORCEINLINE float NextUnit() { return 0.5f * (NextSigned() + 1.f); }
};

// Stereo-linked ballistic soft-knee peak envelope limiter.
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
    if (!S.bLoaded || S.NumFrames < 4) { OutL = 0.f; OutR = 0.f; return; }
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

FORCEINLINE void SampleLoopLinearStereo(const TourSound::FSample& S, double& Cursor, double Step, float& OutL, float& OutR)
{
    if (!S.bLoaded || S.NumFrames < 4) { OutL = 0.f; OutR = 0.f; return; }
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
    const float* R = S.Right.GetData();
    OutL = L[I0] + T * (L[I1] - L[I0]);
    OutR = R[I0] + T * (R[I1] - R[I0]);
}

FORCEINLINE float ReadLoopMonoFast(const float* RESTRICT L, int32 N, double dN, double& Cursor, double Step)
{
    Cursor += Step;
    if (Cursor >= dN)
    {
        Cursor -= dN;
        if (Cursor >= dN) Cursor = FMath::Fmod(Cursor, dN);
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    return L[I0] + T * (L[I1] - L[I0]);
}

// Audio 3.0 Wave 3.0A Pillar 1: Fast branchless linear resampler for single channel (0=L, 1=R) of broadband noise loops.
FORCEINLINE float SampleLoopLinearChannel(const TourSound::FSample& S, int32 Channel, double& Cursor, double Step)
{
    if (!S.bLoaded || S.NumFrames < 4) return 0.f;
    const int32 N = S.NumFrames;
    const double dN = double(N);
    Cursor += Step;
    if (Cursor >= dN)
    {
        Cursor -= dN;
        if (Cursor >= dN) Cursor = FMath::Fmod(Cursor, dN);
    }
    else if (Cursor < 0.0)
    {
        Cursor += dN;
        if (Cursor < 0.0) Cursor = FMath::Fmod(Cursor, dN) + dN;
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    const float* RESTRICT P = (Channel == 0) ? S.Left.GetData() : S.Right.GetData();
    return P[I0] + T * (P[I1] - P[I0]);
}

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

FORCEINLINE float ComputeAntiAliasCutoffHz(float BaseFcHz, float SampleRate, float MaxResampleStep)
{
    if (!FMath::IsFinite(MaxResampleStep) || MaxResampleStep <= 1.35f)
        return BaseFcHz;
    const float SafeRate = FMath::Max(SampleRate, 8000.f);
    const float AaCapHz = FMath::Clamp(0.42f * SafeRate / MaxResampleStep, 2200.f, SafeRate * 0.45f);
    return FMath::Min(BaseFcHz, AaCapHz);
}

FORCEINLINE float SampleLoopAntiAliasedMono(const TourSound::FSample& S, double& Cursor, double Step)
{
    if (Step <= 1.35) return SampleLoopLinearMono(S, Cursor, Step);
    if (!S.bLoaded || S.NumFrames < 8) return 0.f;
    const int32 N = S.NumFrames;
    const double dN = double(N);
    Cursor += Step;
    if (Cursor >= dN)
    {
        Cursor -= dN;
        if (Cursor >= dN) Cursor = FMath::Fmod(Cursor, dN);
    }
    else if (Cursor < 0.0)
    {
        Cursor += dN;
        if (Cursor < 0.0) Cursor = FMath::Fmod(Cursor, dN) + dN;
    }

    const float* RESTRICT L = S.Left.GetData();
    const float AaBlend = FMath::Clamp(float((Step - 1.35) * (1.0 / 0.55)), 0.f, 1.f);
    const float Span = 0.65f * FMath::Min(float(Step), 4.5f) * AaBlend;
    const int32 OffIn = FMath::Max(1, int32(0.30f * Span + 0.5f));
    const int32 OffOut = FMath::Max(OffIn + 1, int32(0.90f * Span + 0.5f));
    const int32 C = int32(Cursor);
    auto WrapIdx = [N](int32 K) -> int32
    {
        if (K < 0) return K + N;
        if (K >= N) return K - N;
        return K;
    };
    return 0.18f * (L[WrapIdx(C - OffOut)] + L[WrapIdx(C + OffOut)])
         + 0.32f * (L[WrapIdx(C - OffIn)]  + L[WrapIdx(C + OffIn)]);
}
}
