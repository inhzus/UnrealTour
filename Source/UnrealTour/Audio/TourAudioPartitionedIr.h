#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioModalIrData.h"

// =============================================================================
// Audio 4.0 Wave 4.0B: Lock-Free Zero-Allocation Hybrid Uniformly Partitioned
// Real-IR Convolver (2048 taps @ 48 kHz = 42.67 ms, exact 0-sample latency).
//
// Architecture (Gardner 1995 / Wefers 2-tier UPOLS, pure POD, 0 audio-thread heap allocs):
//   - Stage 0 (Direct 16-Wide SIMD Head) : taps [0..255]    (256 taps, exact 0-sample latency)
//   - Stage 1 (Uniform Overlap-Save FFT) : taps [256..2047] (7 partitions x B=256, N=512 RFFT,
//                                          amortized at 256-frame boundary = only 2 FFT pairs / 512f)
//
// Static read-only spectra bank (FPartitionedIrBank::Get()) precomputes all 5 GT3
// Exterior & Interior spectra once off the audio thread (~260 KB static ROM/cache).
// PerspectiveWeights crossfading blends pre-FFT'd spectra in registers with C1 cosine
// crossfade across active blocks -> zero IR re-FFTs, zero clicks, zero steady-state overhead.
// =============================================================================
namespace TourAudio
{
namespace PartitionedIrTuning
{
inline constexpr int32 TotalIrTaps          = ModalIrData::IrLengthTaps; // 2048 taps = 42.67 ms @ 48 kHz
inline constexpr int32 HeadTaps             = 256;                       // Stage 0 direct 16-wide SIMD head
inline constexpr int32 Stage2BlockSize      = 256;                       // B = 256 -> N = 512 RFFT
inline constexpr int32 Stage2FftSize        = Stage2BlockSize * 2;       // 512
inline constexpr int32 Stage2HalfFft        = Stage2FftSize / 2;         // 256 complex packed bins
inline constexpr int32 Stage2NumParts       = 7;                         // taps [256..2047]
inline constexpr float CrossfadeSnapEps     = 0.001f;                    // Blend delta threshold for C1 ramp
static_assert(HeadTaps + Stage2NumParts * Stage2BlockSize == TotalIrTaps,
    "Partitioned IR stages must cover TotalIrTaps contiguously");
}

// Zero-allocation split-complex Radix-2 Real FFT (N = 128 or 512) using half-size complex FFT.
// Packed frequency layout: Re[0] = DC (real), Im[0] = Nyquist (real), (Re[k], Im[k]) = X[k] for k=1..N/2-1.
template <int32 FftSize>
struct TRealFftSplit
{
    static constexpr int32 HalfN = FftSize / 2;
    static constexpr int32 QuarterN = FftSize / 4;
    static_assert((FftSize & (FftSize - 1)) == 0 && FftSize >= 16, "FftSize must be power of two >= 16");

    int32 BitRev[HalfN] = {};
    // Pre-packed contiguous per-stage twiddles (offset = Half, length = Half) for 4-wide aligned SIMD butterflies.
    alignas(16) float StageTwCos[HalfN] = {};
    alignas(16) float StageTwSin[HalfN] = {};
    float UnpackCos[QuarterN + 1] = {};
    float UnpackSin[QuarterN + 1] = {};

    void Init()
    {
        int32 Log2M = 0;
        for (int32 M = HalfN; M > 1; M >>= 1) ++Log2M;

        for (int32 I = 0; I < HalfN; ++I)
        {
            int32 R = 0;
            int32 V = I;
            for (int32 B = 0; B < Log2M; ++B)
            {
                R = (R << 1) | (V & 1);
                V >>= 1;
            }
            BitRev[I] = R;
        }

        for (int32 Half = 1; Half < HalfN; Half <<= 1)
        {
            const int32 Len = Half << 1;
            for (int32 K = 0; K < Half; ++K)
            {
                const double Ang = (2.0 * UE_DOUBLE_PI * double(K)) / double(Len);
                StageTwCos[Half + K] = float(FMath::Cos(Ang));
                StageTwSin[Half + K] = float(FMath::Sin(Ang));
            }
        }

        for (int32 K = 0; K <= QuarterN; ++K)
        {
            const double Ang = (2.0 * UE_DOUBLE_PI * double(K)) / double(FftSize);
            UnpackCos[K] = float(FMath::Cos(Ang));
            UnpackSin[K] = float(FMath::Sin(Ang));
        }
    }

    FORCEINLINE void ComplexFftForwardInPlace(float* RESTRICT Re, float* RESTRICT Im) const
    {
        for (int32 I = 0; I < HalfN; ++I)
        {
            const int32 J = BitRev[I];
            if (I < J)
            {
                const float Tr = Re[I]; Re[I] = Re[J]; Re[J] = Tr;
                const float Ti = Im[I]; Im[I] = Im[J]; Im[J] = Ti;
            }
        }

        // Stage Len = 2 (W = 1, zero multiplies)
        for (int32 I = 0; I < HalfN; I += 2)
        {
            const float Ur = Re[I],     Ui = Im[I];
            const float Vr = Re[I + 1], Vi = Im[I + 1];
            Re[I]     = Ur + Vr; Im[I]     = Ui + Vi;
            Re[I + 1] = Ur - Vr; Im[I + 1] = Ui - Vi;
        }

        // Stage Len = 4 (W0 = 1, W1 = -j, zero multiplies)
        if (HalfN >= 4)
        {
            for (int32 I = 0; I < HalfN; I += 4)
            {
                const float U0r = Re[I],     U0i = Im[I];
                const float V0r = Re[I + 2], V0i = Im[I + 2];
                Re[I]     = U0r + V0r; Im[I]     = U0i + V0i;
                Re[I + 2] = U0r - V0r; Im[I + 2] = U0i - V0i;

                const float U1r = Re[I + 1], U1i = Im[I + 1];
                const float V1r = Re[I + 3], V1i = Im[I + 3];
                // V1 * (-j) = (V1i) + j*(-V1r)
                Re[I + 1] = U1r + V1i; Im[I + 1] = U1i - V1r;
                Re[I + 3] = U1r - V1i; Im[I + 3] = U1i + V1r;
            }
        }

        // Stages Len >= 8 (Half >= 4): 4-wide aligned SIMD butterflies with contiguous pre-packed twiddles!
        for (int32 Len = 8; Len <= HalfN; Len <<= 1)
        {
            const int32 Half = Len >> 1;
            const float* RESTRICT TwC = StageTwCos + Half;
            const float* RESTRICT TwS = StageTwSin + Half;
            for (int32 I = 0; I < HalfN; I += Len)
            {
                float* RESTRICT URe = Re + I;
                float* RESTRICT UIm = Im + I;
                float* RESTRICT VRe = URe + Half;
                float* RESTRICT VIm = UIm + Half;
                for (int32 K = 0; K < Half; K += 4)
                {
                    const VectorRegister4Float VC = VectorLoadAligned(TwC + K);
                    const VectorRegister4Float VS = VectorLoadAligned(TwS + K);
                    const VectorRegister4Float VVr = VectorLoadAligned(VRe + K);
                    const VectorRegister4Float VVi = VectorLoadAligned(VIm + K);
                    const VectorRegister4Float VUr = VectorLoadAligned(URe + K);
                    const VectorRegister4Float VUi = VectorLoadAligned(UIm + K);
                    // W = C - j*S -> V * W = (Vr*C + Vi*S) + j*(Vi*C - Vr*S)
                    const VectorRegister4Float VTr = VectorMultiplyAdd(VVr, VC, VectorMultiply(VVi, VS));
                    const VectorRegister4Float VTi = VectorSubtract(VectorMultiply(VVi, VC), VectorMultiply(VVr, VS));
                    VectorStoreAligned(VectorAdd(VUr, VTr), URe + K);
                    VectorStoreAligned(VectorAdd(VUi, VTi), UIm + K);
                    VectorStoreAligned(VectorSubtract(VUr, VTr), VRe + K);
                    VectorStoreAligned(VectorSubtract(VUi, VTi), VIm + K);
                }
            }
        }
    }

    FORCEINLINE void Forward(const float* RESTRICT InTime, float* RESTRICT OutRe, float* RESTRICT OutIm) const
    {
        for (int32 K = 0; K < HalfN; ++K)
        {
            OutRe[K] = InTime[K * 2];
            OutIm[K] = InTime[K * 2 + 1];
        }
        ComplexFftForwardInPlace(OutRe, OutIm);

        const float Z0r = OutRe[0];
        const float Z0i = OutIm[0];
        OutRe[0] = Z0r + Z0i; // DC
        OutIm[0] = Z0r - Z0i; // Nyquist

        for (int32 K = 1; K < QuarterN; ++K)
        {
            const int32 MK = HalfN - K;
            const float ZrK = OutRe[K],  ZiK = OutIm[K];
            const float ZrM = OutRe[MK], ZiM = OutIm[MK];
            const float Ar = 0.5f * (ZrK + ZrM);
            const float Ai = 0.5f * (ZiK - ZiM);
            const float Br = 0.5f * (ZiK + ZiM);
            const float Bi = 0.5f * (ZrM - ZrK);
            const float C = UnpackCos[K];
            const float S = UnpackSin[K];
            const float Tr = C * Br + S * Bi;
            const float Ti = C * Bi - S * Br;
            OutRe[K]  = Ar + Tr;
            OutIm[K]  = Ai + Ti;
            OutRe[MK] = Ar - Tr;
            OutIm[MK] = Ti - Ai;
        }
        OutIm[QuarterN] = -OutIm[QuarterN];
    }

    FORCEINLINE void Inverse(const float* RESTRICT InRe, const float* RESTRICT InIm,
        float* RESTRICT ScratchRe, float* RESTRICT ScratchIm, float* RESTRICT OutTime) const
    {
        const float Dc  = InRe[0];
        const float Nyq = InIm[0];
        ScratchRe[0] = 0.5f * (Dc + Nyq);
        ScratchIm[0] = 0.5f * (Dc - Nyq);

        for (int32 K = 1; K < QuarterN; ++K)
        {
            const int32 MK = HalfN - K;
            const float XrK = InRe[K],  XiK = InIm[K];
            const float XrM = InRe[MK], XiM = InIm[MK];
            const float Ar = 0.5f * (XrK + XrM);
            const float Ai = 0.5f * (XiK - XiM);
            const float Dr = 0.5f * (XrK - XrM);
            const float Di = 0.5f * (XiK + XiM);
            const float C = UnpackCos[K];
            const float S = UnpackSin[K];
            // O[k] = D[k] * conj(W) = D * (C + j*S)
            const float Br = C * Dr - S * Di;
            const float Bi = C * Di + S * Dr;
            ScratchRe[K]  = Ar - Bi;
            ScratchIm[K]  = Ai + Br;
            ScratchRe[MK] = Ar + Bi;
            ScratchIm[MK] = Br - Ai;
        }
        ScratchRe[QuarterN] = InRe[QuarterN];
        ScratchIm[QuarterN] = -InIm[QuarterN];

        // IFFT(Z) = conj(FFT(conj(Z))) / HalfN
        for (int32 K = 0; K < HalfN; ++K)
        {
            ScratchIm[K] = -ScratchIm[K];
        }
        ComplexFftForwardInPlace(ScratchRe, ScratchIm);

        const float InvM = 1.f / float(HalfN);
        for (int32 K = 0; K < HalfN; ++K)
        {
            OutTime[K * 2]     = ScratchRe[K] * InvM;
            OutTime[K * 2 + 1] = -ScratchIm[K] * InvM;
        }
    }
};

// Precomputed partitioned frequency-domain representation of one stereo 2048-tap IR.
struct FPartitionedStereoIrSet
{
    alignas(16) float HeadRevL[PartitionedIrTuning::HeadTaps] = {};
    alignas(16) float HeadRevR[PartitionedIrTuning::HeadTaps] = {};

    alignas(16) float Stage2ReL[PartitionedIrTuning::Stage2NumParts][PartitionedIrTuning::Stage2HalfFft] = {};
    alignas(16) float Stage2ImL[PartitionedIrTuning::Stage2NumParts][PartitionedIrTuning::Stage2HalfFft] = {};
    alignas(16) float Stage2ReR[PartitionedIrTuning::Stage2NumParts][PartitionedIrTuning::Stage2HalfFft] = {};
    alignas(16) float Stage2ImR[PartitionedIrTuning::Stage2NumParts][PartitionedIrTuning::Stage2HalfFft] = {};

    void BuildFromTimeIr(
        const float IrL[PartitionedIrTuning::TotalIrTaps],
        const float IrR[PartitionedIrTuning::TotalIrTaps],
        const TRealFftSplit<PartitionedIrTuning::Stage2FftSize>& Fft2)
    {
        namespace PartIr = PartitionedIrTuning;
        // Stage 0: time-reversed 256-tap head for direct 16-wide SIMD convolution
        for (int32 K = 0; K < PartIr::HeadTaps; ++K)
        {
            HeadRevL[K] = IrL[(PartIr::HeadTaps - 1) - K];
            HeadRevR[K] = IrR[(PartIr::HeadTaps - 1) - K];
        }

        // Stage 1 (UPOLS): 7 partitions x 256 taps zero-padded to 512 -> RFFT-512
        alignas(16) float Pad2[PartIr::Stage2FftSize];
        for (int32 P = 0; P < PartIr::Stage2NumParts; ++P)
        {
            const int32 Base = PartIr::HeadTaps + P * PartIr::Stage2BlockSize;
            FMemory::Memcpy(Pad2, IrL + Base, sizeof(float) * PartIr::Stage2BlockSize);
            FMemory::Memzero(Pad2 + PartIr::Stage2BlockSize, sizeof(float) * PartIr::Stage2BlockSize);
            Fft2.Forward(Pad2, Stage2ReL[P], Stage2ImL[P]);

            FMemory::Memcpy(Pad2, IrR + Base, sizeof(float) * PartIr::Stage2BlockSize);
            FMemory::Memzero(Pad2 + PartIr::Stage2BlockSize, sizeof(float) * PartIr::Stage2BlockSize);
            Fft2.Forward(Pad2, Stage2ReR[P], Stage2ImR[P]);
        }
    }
};

// Shared read-only static bank of all 5 GT3 Exterior & Interior partitioned IR spectra + FFT twiddles.
// Initialized once via C++11 thread-safe function-local static (zero audio-thread allocs/locks).
struct FPartitionedIrBank
{
    TRealFftSplit<PartitionedIrTuning::Stage2FftSize> Fft2;
    FPartitionedStereoIrSet Exterior[ModalIrData::NumGt3Profiles];
    FPartitionedStereoIrSet Interior[ModalIrData::NumGt3Profiles];

    // Precomputed linear-blend energy normalization lookup per profile (17 steps from 0.0 to 1.0)
    // so crossfading Exterior <-> Interior stays strictly unity-energy (0 dB loudness dip).
    float BlendNormL[ModalIrData::NumGt3Profiles][17] = {};
    float BlendNormR[ModalIrData::NumGt3Profiles][17] = {};

    FPartitionedIrBank()
    {
        Fft2.Init();

        float ExtL[PartitionedIrTuning::TotalIrTaps];
        float ExtR[PartitionedIrTuning::TotalIrTaps];
        float IntL[PartitionedIrTuning::TotalIrTaps];
        float IntR[PartitionedIrTuning::TotalIrTaps];

        for (int32 P = 0; P < ModalIrData::NumGt3Profiles; ++P)
        {
            ModalIrData::UnpackStereoIr(ModalIrData::GExteriorIrs[P], ExtL, ExtR);
            ModalIrData::UnpackStereoIr(ModalIrData::GInteriorIrs[P], IntL, IntR);
            Exterior[P].BuildFromTimeIr(ExtL, ExtR, Fft2);
            Interior[P].BuildFromTimeIr(IntL, IntR, Fft2);

            for (int32 S = 0; S <= 16; ++S)
            {
                const float A = float(S) * (1.f / 16.f);
                const float OneMinusA = 1.f - A;
                double EL = 0.0, ER = 0.0;
                for (int32 K = 0; K < PartitionedIrTuning::TotalIrTaps; ++K)
                {
                    const double VL = double(OneMinusA * ExtL[K] + A * IntL[K]);
                    const double VR = double(OneMinusA * ExtR[K] + A * IntR[K]);
                    EL += VL * VL;
                    ER += VR * VR;
                }
                BlendNormL[P][S] = (EL > 1e-12) ? float(1.0 / FMath::Sqrt(EL)) : 1.f;
                BlendNormR[P][S] = (ER > 1e-12) ? float(1.0 / FMath::Sqrt(ER)) : 1.f;
            }
        }
    }

    FORCEINLINE float EvalBlendNorm(int32 ProfIdx, float Alpha, bool bRight) const
    {
        const float Clamped = FMath::Clamp(Alpha, 0.f, 1.f) * 16.f;
        const int32 I0 = FMath::Clamp(int32(Clamped), 0, 15);
        const float Frac = Clamped - float(I0);
        const float* Tbl = bRight ? BlendNormR[ProfIdx] : BlendNormL[ProfIdx];
        return Tbl[I0] + Frac * (Tbl[I0 + 1] - Tbl[I0]);
    }

    static const FPartitionedIrBank& Get()
    {
        static const FPartitionedIrBank Instance;
        return Instance;
    }
};

// Per-voice lock-free, zero-allocation 2048-tap stereo partitioned IR convolver (~36 KB POD).
struct FPartitionedIrConvolver
{
    static constexpr int32 TotalTaps = PartitionedIrTuning::TotalIrTaps;
    static constexpr int32 HeadTaps  = PartitionedIrTuning::HeadTaps;
    static constexpr int32 B2        = PartitionedIrTuning::Stage2BlockSize;
    static constexpr int32 N2        = PartitionedIrTuning::Stage2FftSize;
    static constexpr int32 HalfN2    = PartitionedIrTuning::Stage2HalfFft;
    static constexpr int32 P2        = PartitionedIrTuning::Stage2NumParts;
    static constexpr int32 HeadSlideBlock = 256;
    static constexpr int32 HeadHistLen = (HeadTaps - 1) + HeadSlideBlock;

    // Stage 0 linear history (256-tap zero-latency 32-wide SIMD head; lazy-slides only once per 256f)
    alignas(16) float HeadHistL[HeadHistLen] = {};
    alignas(16) float HeadHistR[HeadHistLen] = {};
    int32 HeadWritePos = 0;

    // Stage 1 (UPOLS B=256, N=512, P=7) overlap-save input, FDL, and precomputed output
    alignas(16) float Stage2InL[N2] = {};
    alignas(16) float Stage2InR[N2] = {};
    alignas(16) float Stage2FdlReL[P2][HalfN2] = {};
    alignas(16) float Stage2FdlImL[P2][HalfN2] = {};
    alignas(16) float Stage2FdlReR[P2][HalfN2] = {};
    alignas(16) float Stage2FdlImR[P2][HalfN2] = {};
    alignas(16) float Stage2OutL[B2] = {};
    alignas(16) float Stage2OutR[B2] = {};
    int32 Stage2Pos = 0;
    int32 Stage2FdlHead = 0;

    int32 ActiveProfileIdx = 0;
    float ActiveBlend = 0.f;
    float Stage2ActiveBlend = 0.f;
    bool bInitialized = false;

    void Reset()
    {
        FMemory::Memzero(HeadHistL, sizeof(HeadHistL));
        FMemory::Memzero(HeadHistR, sizeof(HeadHistR));
        HeadWritePos = 0;
        FMemory::Memzero(Stage2InL, sizeof(Stage2InL));
        FMemory::Memzero(Stage2InR, sizeof(Stage2InR));
        FMemory::Memzero(Stage2FdlReL, sizeof(Stage2FdlReL));
        FMemory::Memzero(Stage2FdlImL, sizeof(Stage2FdlImL));
        FMemory::Memzero(Stage2FdlReR, sizeof(Stage2FdlReR));
        FMemory::Memzero(Stage2FdlImR, sizeof(Stage2FdlImR));
        FMemory::Memzero(Stage2OutL, sizeof(Stage2OutL));
        FMemory::Memzero(Stage2OutR, sizeof(Stage2OutR));
        Stage2Pos = 0;
        Stage2FdlHead = 0;
        bInitialized = false;
    }

    void SetProfileAndBlend(TourSound::EVehicleProfile Profile, float InteriorBlend)
    {
        const int32 NewIdx = ModalIrData::ProfileToGt3IrIndex(Profile);
        const float ClampedBlend = FMath::Clamp(FMath::IsFinite(InteriorBlend) ? InteriorBlend : 0.f, 0.f, 1.f);
        if (!bInitialized || NewIdx != ActiveProfileIdx)
        {
            Reset();
            ActiveProfileIdx = NewIdx;
            ActiveBlend = ClampedBlend;
            Stage2ActiveBlend = ClampedBlend;
            bInitialized = true;
            // Ensure static read-only bank is prewarmed off the hot path
            (void)FPartitionedIrBank::Get();
        }
        else
        {
            ActiveBlend = ClampedBlend;
        }
    }

    // Direct 32-wide unrolled SIMD head convolution (256 taps, exact 0-sample latency).
    static FORCEINLINE void ConvolveHeadSimd(
        const float* RESTRICT Hist,
        const float* RESTRICT Krn,
        float* RESTRICT Out,
        int32 Count)
    {
        int32 I = 0;
        for (; I + 31 < Count; I += 32)
        {
            const float* RESTRICT S = Hist + I;
            VectorRegister4Float Acc0 = VectorZeroFloat();
            VectorRegister4Float Acc1 = VectorZeroFloat();
            VectorRegister4Float Acc2 = VectorZeroFloat();
            VectorRegister4Float Acc3 = VectorZeroFloat();
            VectorRegister4Float Acc4 = VectorZeroFloat();
            VectorRegister4Float Acc5 = VectorZeroFloat();
            VectorRegister4Float Acc6 = VectorZeroFloat();
            VectorRegister4Float Acc7 = VectorZeroFloat();
            for (int32 K = 0; K < HeadTaps; ++K)
            {
                const VectorRegister4Float KV = VectorLoadFloat1(Krn + K);
                const float* RESTRICT SK = S + K;
                Acc0 = VectorMultiplyAdd(VectorLoad(SK),      KV, Acc0);
                Acc1 = VectorMultiplyAdd(VectorLoad(SK + 4),  KV, Acc1);
                Acc2 = VectorMultiplyAdd(VectorLoad(SK + 8),  KV, Acc2);
                Acc3 = VectorMultiplyAdd(VectorLoad(SK + 12), KV, Acc3);
                Acc4 = VectorMultiplyAdd(VectorLoad(SK + 16), KV, Acc4);
                Acc5 = VectorMultiplyAdd(VectorLoad(SK + 20), KV, Acc5);
                Acc6 = VectorMultiplyAdd(VectorLoad(SK + 24), KV, Acc6);
                Acc7 = VectorMultiplyAdd(VectorLoad(SK + 28), KV, Acc7);
            }
            VectorStore(Acc0, Out + I);
            VectorStore(Acc1, Out + I + 4);
            VectorStore(Acc2, Out + I + 8);
            VectorStore(Acc3, Out + I + 12);
            VectorStore(Acc4, Out + I + 16);
            VectorStore(Acc5, Out + I + 20);
            VectorStore(Acc6, Out + I + 24);
            VectorStore(Acc7, Out + I + 28);
        }
        for (; I + 15 < Count; I += 16)
        {
            const float* RESTRICT S = Hist + I;
            VectorRegister4Float Acc0 = VectorZeroFloat();
            VectorRegister4Float Acc1 = VectorZeroFloat();
            VectorRegister4Float Acc2 = VectorZeroFloat();
            VectorRegister4Float Acc3 = VectorZeroFloat();
            for (int32 K = 0; K < HeadTaps; ++K)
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
            for (int32 K = 0; K < HeadTaps; ++K)
            {
                Acc0 = VectorMultiplyAdd(VectorLoad(S + K), VectorLoadFloat1(Krn + K), Acc0);
            }
            VectorStore(Acc0, Out + I);
        }
        for (; I < Count; ++I)
        {
            const float* RESTRICT S = Hist + I;
            VectorRegister4Float Sum = VectorZeroFloat();
            for (int32 K = 0; K < HeadTaps; K += 4)
            {
                Sum = VectorMultiplyAdd(VectorLoad(S + K), VectorLoadAligned(Krn + K), Sum);
            }
            alignas(16) float Tmp[4];
            VectorStoreAligned(Sum, Tmp);
            Out[I] = (Tmp[0] + Tmp[1]) + (Tmp[2] + Tmp[3]);
        }
    }

    // 4-wide SIMD split-complex frequency-domain MAC across NumParts partitions (zero heap allocs).
    template <int32 NumParts, int32 HalfN>
    static FORCEINLINE void ComplexMacPacked(
        const float (&FdlRe)[NumParts][HalfN],
        const float (&FdlIm)[NumParts][HalfN],
        int32 FdlHead,
        const float (&ExtRe)[NumParts][HalfN],
        const float (&ExtIm)[NumParts][HalfN],
        const float (&IntRe)[NumParts][HalfN],
        const float (&IntIm)[NumParts][HalfN],
        float BlendAlpha,
        float NormScale,
        float* RESTRICT AccRe,
        float* RESTRICT AccIm)
    {
        FMemory::Memzero(AccRe, sizeof(float) * HalfN);
        FMemory::Memzero(AccIm, sizeof(float) * HalfN);

        const bool bPureExt = (BlendAlpha <= 0.0005f);
        const bool bPureInt = (BlendAlpha >= 0.9995f);

        float SumDc = 0.f;
        float SumNyq = 0.f;

        if (bPureExt || bPureInt)
        {
            const auto& HRe = bPureInt ? IntRe : ExtRe;
            const auto& HIm = bPureInt ? IntIm : ExtIm;
            for (int32 P = 0; P < NumParts; ++P)
            {
                int32 Slot = FdlHead - P;
                if (Slot < 0) Slot += NumParts;
                const float* RESTRICT XR = FdlRe[Slot];
                const float* RESTRICT XI = FdlIm[Slot];
                const float* RESTRICT HR = HRe[P];
                const float* RESTRICT HI = HIm[P];
                SumDc  += XR[0] * HR[0];
                SumNyq += XI[0] * HI[0];
                for (int32 K = 0; K < HalfN; K += 4)
                {
                    const VectorRegister4Float VXR = VectorLoadAligned(XR + K);
                    const VectorRegister4Float VXI = VectorLoadAligned(XI + K);
                    const VectorRegister4Float VHR = VectorLoadAligned(HR + K);
                    const VectorRegister4Float VHI = VectorLoadAligned(HI + K);
                    const VectorRegister4Float VAR = VectorLoadAligned(AccRe + K);
                    const VectorRegister4Float VAI = VectorLoadAligned(AccIm + K);
                    const VectorRegister4Float OutR = VectorAdd(VAR, VectorSubtract(VectorMultiply(VXR, VHR), VectorMultiply(VXI, VHI)));
                    const VectorRegister4Float OutI = VectorAdd(VAI, VectorMultiplyAdd(VXR, VHI, VectorMultiply(VXI, VHR)));
                    VectorStoreAligned(OutR, AccRe + K);
                    VectorStoreAligned(OutI, AccIm + K);
                }
            }
            AccRe[0] = SumDc;
            AccIm[0] = SumNyq;
        }
        else
        {
            const float WExt = (1.f - BlendAlpha) * NormScale;
            const float WInt = BlendAlpha * NormScale;
            const VectorRegister4Float VWExt = VectorSetFloat1(WExt);
            const VectorRegister4Float VWInt = VectorSetFloat1(WInt);
            for (int32 P = 0; P < NumParts; ++P)
            {
                int32 Slot = FdlHead - P;
                if (Slot < 0) Slot += NumParts;
                const float* RESTRICT XR  = FdlRe[Slot];
                const float* RESTRICT XI  = FdlIm[Slot];
                const float* RESTRICT ER  = ExtRe[P];
                const float* RESTRICT EI  = ExtIm[P];
                const float* RESTRICT IR  = IntRe[P];
                const float* RESTRICT II  = IntIm[P];
                SumDc  += XR[0] * (WExt * ER[0] + WInt * IR[0]);
                SumNyq += XI[0] * (WExt * EI[0] + WInt * II[0]);
                for (int32 K = 0; K < HalfN; K += 4)
                {
                    const VectorRegister4Float VXR = VectorLoadAligned(XR + K);
                    const VectorRegister4Float VXI = VectorLoadAligned(XI + K);
                    const VectorRegister4Float VHR = VectorMultiplyAdd(VWInt, VectorLoadAligned(IR + K), VectorMultiply(VWExt, VectorLoadAligned(ER + K)));
                    const VectorRegister4Float VHI = VectorMultiplyAdd(VWInt, VectorLoadAligned(II + K), VectorMultiply(VWExt, VectorLoadAligned(EI + K)));
                    const VectorRegister4Float VAR = VectorLoadAligned(AccRe + K);
                    const VectorRegister4Float VAI = VectorLoadAligned(AccIm + K);
                    const VectorRegister4Float OutR = VectorAdd(VAR, VectorSubtract(VectorMultiply(VXR, VHR), VectorMultiply(VXI, VHI)));
                    const VectorRegister4Float OutI = VectorAdd(VAI, VectorMultiplyAdd(VXR, VHI, VectorMultiply(VXI, VHR)));
                    VectorStoreAligned(OutR, AccRe + K);
                    VectorStoreAligned(OutI, AccIm + K);
                }
            }
            AccRe[0] = SumDc;
            AccIm[0] = SumNyq;
        }
    }

    FORCEINLINE void ComputeStage2Block(const FPartitionedIrBank& Bank)
    {
        const FPartitionedStereoIrSet& Ext = Bank.Exterior[ActiveProfileIdx];
        const FPartitionedStereoIrSet& Int = Bank.Interior[ActiveProfileIdx];

        Bank.Fft2.Forward(Stage2InL, Stage2FdlReL[Stage2FdlHead], Stage2FdlImL[Stage2FdlHead]);
        Bank.Fft2.Forward(Stage2InR, Stage2FdlReR[Stage2FdlHead], Stage2FdlImR[Stage2FdlHead]);

        alignas(16) float AccRe[HalfN2], AccIm[HalfN2];
        alignas(16) float ScrRe[HalfN2], ScrIm[HalfN2];
        alignas(16) float OutTime[N2];

        const float TargetBlend = ActiveBlend;
        const bool bCrossfade = (FMath::Abs(TargetBlend - Stage2ActiveBlend) > PartitionedIrTuning::CrossfadeSnapEps);

        if (!bCrossfade)
        {
            const float NormL = Bank.EvalBlendNorm(ActiveProfileIdx, TargetBlend, false);
            const float NormR = Bank.EvalBlendNorm(ActiveProfileIdx, TargetBlend, true);
            ComplexMacPacked<P2, HalfN2>(Stage2FdlReL, Stage2FdlImL, Stage2FdlHead,
                Ext.Stage2ReL, Ext.Stage2ImL, Int.Stage2ReL, Int.Stage2ImL, TargetBlend, NormL, AccRe, AccIm);
            Bank.Fft2.Inverse(AccRe, AccIm, ScrRe, ScrIm, OutTime);
            FMemory::Memcpy(Stage2OutL, OutTime + B2, sizeof(float) * B2);

            ComplexMacPacked<P2, HalfN2>(Stage2FdlReR, Stage2FdlImR, Stage2FdlHead,
                Ext.Stage2ReR, Ext.Stage2ImR, Int.Stage2ReR, Int.Stage2ImR, TargetBlend, NormR, AccRe, AccIm);
            Bank.Fft2.Inverse(AccRe, AccIm, ScrRe, ScrIm, OutTime);
            FMemory::Memcpy(Stage2OutR, OutTime + B2, sizeof(float) * B2);
        }
        else
        {
            alignas(16) float PrevTime[N2];
            const float OldNormL = Bank.EvalBlendNorm(ActiveProfileIdx, Stage2ActiveBlend, false);
            const float NewNormL = Bank.EvalBlendNorm(ActiveProfileIdx, TargetBlend, false);
            ComplexMacPacked<P2, HalfN2>(Stage2FdlReL, Stage2FdlImL, Stage2FdlHead,
                Ext.Stage2ReL, Ext.Stage2ImL, Int.Stage2ReL, Int.Stage2ImL, Stage2ActiveBlend, OldNormL, AccRe, AccIm);
            Bank.Fft2.Inverse(AccRe, AccIm, ScrRe, ScrIm, PrevTime);
            ComplexMacPacked<P2, HalfN2>(Stage2FdlReL, Stage2FdlImL, Stage2FdlHead,
                Ext.Stage2ReL, Ext.Stage2ImL, Int.Stage2ReL, Int.Stage2ImL, TargetBlend, NewNormL, AccRe, AccIm);
            Bank.Fft2.Inverse(AccRe, AccIm, ScrRe, ScrIm, OutTime);
            for (int32 I = 0; I < B2; ++I)
            {
                const float W = 0.5f * (1.f - FMath::Cos(UE_PI * float(I) / float(B2)));
                Stage2OutL[I] = PrevTime[B2 + I] + W * (OutTime[B2 + I] - PrevTime[B2 + I]);
            }

            const float OldNormR = Bank.EvalBlendNorm(ActiveProfileIdx, Stage2ActiveBlend, true);
            const float NewNormR = Bank.EvalBlendNorm(ActiveProfileIdx, TargetBlend, true);
            ComplexMacPacked<P2, HalfN2>(Stage2FdlReR, Stage2FdlImR, Stage2FdlHead,
                Ext.Stage2ReR, Ext.Stage2ImR, Int.Stage2ReR, Int.Stage2ImR, Stage2ActiveBlend, OldNormR, AccRe, AccIm);
            Bank.Fft2.Inverse(AccRe, AccIm, ScrRe, ScrIm, PrevTime);
            ComplexMacPacked<P2, HalfN2>(Stage2FdlReR, Stage2FdlImR, Stage2FdlHead,
                Ext.Stage2ReR, Ext.Stage2ImR, Int.Stage2ReR, Int.Stage2ImR, TargetBlend, NewNormR, AccRe, AccIm);
            Bank.Fft2.Inverse(AccRe, AccIm, ScrRe, ScrIm, OutTime);
            for (int32 I = 0; I < B2; ++I)
            {
                const float W = 0.5f * (1.f - FMath::Cos(UE_PI * float(I) / float(B2)));
                Stage2OutR[I] = PrevTime[B2 + I] + W * (OutTime[B2 + I] - PrevTime[B2 + I]);
            }
            Stage2ActiveBlend = TargetBlend;
        }

        FMemory::Memcpy(Stage2InL, Stage2InL + B2, sizeof(float) * B2);
        FMemory::Memcpy(Stage2InR, Stage2InR + B2, sizeof(float) * B2);
        Stage2FdlHead = (Stage2FdlHead + 1) % P2;
        Stage2Pos = 0;
    }

    // Process up to TourSound::SubBlockMax samples in-place with exact 0-sample latency.
    void ProcessBlock(float* RESTRICT BufL, float* RESTRICT BufR, int32 Count)
    {
        if (!bInitialized || Count <= 0 || Count > TourSound::SubBlockMax) return;

        const FPartitionedIrBank& Bank = FPartitionedIrBank::Get();
        const FPartitionedStereoIrSet& Ext = Bank.Exterior[ActiveProfileIdx];
        const FPartitionedStereoIrSet& Int = Bank.Interior[ActiveProfileIdx];

        // Preserve dry input for Stage 1 & Stage 2 overlap-save input collection before in-place overwrite.
        alignas(16) float DryL[TourSound::SubBlockMax];
        alignas(16) float DryR[TourSound::SubBlockMax];
        FMemory::Memcpy(DryL, BufL, sizeof(float) * Count);
        FMemory::Memcpy(DryR, BufR, sizeof(float) * Count);

        // 1) Stage 0: Direct 256-tap zero-latency 32-wide SIMD head convolution (lazy-slides every 256f)
        if (HeadWritePos + Count > HeadSlideBlock)
        {
            FMemory::Memmove(HeadHistL, HeadHistL + HeadWritePos, sizeof(float) * (HeadTaps - 1));
            FMemory::Memmove(HeadHistR, HeadHistR + HeadWritePos, sizeof(float) * (HeadTaps - 1));
            HeadWritePos = 0;
        }
        FMemory::Memcpy(HeadHistL + (HeadTaps - 1) + HeadWritePos, DryL, sizeof(float) * Count);
        FMemory::Memcpy(HeadHistR + (HeadTaps - 1) + HeadWritePos, DryR, sizeof(float) * Count);

        const float* RESTRICT HistPtrL = HeadHistL + HeadWritePos;
        const float* RESTRICT HistPtrR = HeadHistR + HeadWritePos;

        if (ActiveBlend <= 0.0005f)
        {
            ConvolveHeadSimd(HistPtrL, Ext.HeadRevL, BufL, Count);
            ConvolveHeadSimd(HistPtrR, Ext.HeadRevR, BufR, Count);
        }
        else if (ActiveBlend >= 0.9995f)
        {
            ConvolveHeadSimd(HistPtrL, Int.HeadRevL, BufL, Count);
            ConvolveHeadSimd(HistPtrR, Int.HeadRevR, BufR, Count);
        }
        else
        {
            alignas(16) float BlendHeadL[HeadTaps];
            alignas(16) float BlendHeadR[HeadTaps];
            const float NormL = Bank.EvalBlendNorm(ActiveProfileIdx, ActiveBlend, false);
            const float NormR = Bank.EvalBlendNorm(ActiveProfileIdx, ActiveBlend, true);
            const float WExtL = (1.f - ActiveBlend) * NormL;
            const float WIntL = ActiveBlend * NormL;
            const float WExtR = (1.f - ActiveBlend) * NormR;
            const float WIntR = ActiveBlend * NormR;
            for (int32 K = 0; K < HeadTaps; ++K)
            {
                BlendHeadL[K] = WExtL * Ext.HeadRevL[K] + WIntL * Int.HeadRevL[K];
                BlendHeadR[K] = WExtR * Ext.HeadRevR[K] + WIntR * Int.HeadRevR[K];
            }
            ConvolveHeadSimd(HistPtrL, BlendHeadL, BufL, Count);
            ConvolveHeadSimd(HistPtrR, BlendHeadR, BufR, Count);
        }

        HeadWritePos += Count;

        // 2) Stage 1 (UPOLS B=256, N=512, P=7): sum precomputed tail blocks & advance overlap-save
        int32 Done = 0;
        while (Done < Count)
        {
            const int32 Rem = Count - Done;
            const int32 Space2 = B2 - Stage2Pos;
            const int32 Chunk = FMath::Min(Rem, Space2);

            const float* RESTRICT S2L = Stage2OutL + Stage2Pos;
            const float* RESTRICT S2R = Stage2OutR + Stage2Pos;
            for (int32 I = 0; I < Chunk; ++I)
            {
                BufL[Done + I] += S2L[I];
                BufR[Done + I] += S2R[I];
            }

            FMemory::Memcpy(Stage2InL + B2 + Stage2Pos, DryL + Done, sizeof(float) * Chunk);
            FMemory::Memcpy(Stage2InR + B2 + Stage2Pos, DryR + Done, sizeof(float) * Chunk);

            Stage2Pos += Chunk;
            Done += Chunk;

            if (Stage2Pos >= B2)
            {
                ComputeStage2Block(Bank);
            }
        }
    }
};
} // namespace TourAudio
