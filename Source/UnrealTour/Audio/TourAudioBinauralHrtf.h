#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"

// =============================================================================
// Audio 4.0 Wave 4.0B: Ear-Independent Compact Binaural HRTF (Headphones Mode)
//
// Physically modeled, license-clean ear-asymmetric minimum-phase HRTF for Hero
// rival slots 0-3 (zero external proprietary files, zero audio-thread heap allocs):
//   - Frequency-dependent Woodworth-Kuhn spherical head ITD:
//       * Geometric HF delay: ITD_HF(psi) = (a/c) * (|psi| + sin|psi|)
//       * Kuhn LF Rayleigh diffraction excess delay: 1st-order unity-magnitude
//         all-pass dispersion filter on contralateral ear (< ~900 Hz)
//       * Slew-limited signed delay crossing 0.0 smoothly (zero clicks on Pan flip)
//   - Ear-independent 4-stage minimum-phase Cytomic TPT SVF bank per ear:
//       * Stage 0: Spherical head-shadow diffraction shelf (Brown-Duda + Brungart-Rabinowitz near-field ILD)
//       * Stage 1: Concha & torso mid-presence bell (ear-asymmetric front/back & elevation)
//       * Stage 2: Primary pinna anti-resonance notch N1 / Blauert overhead band (5.0-8.2 kHz, +11% contralateral shift)
//       * Stage 3: Upper pinna cymba / rear-flange high-shelf (8.2-9.6 kHz, contralateral HF shadow)
//   - Cytomic Linear Trapezoidal SVF is unconditionally stable and click-free under
//     rapid 360-deg azimuth & elevation sweeps!
//   - Strictly Headphones mode only: auto-bypassed 100% in Speakers/TV mode!
// =============================================================================
namespace TourAudio
{
namespace BinauralHrtfAcoustics
{
// [Real/Acoustic] Standard KEMAR / anthropometric head radius & speed of sound
inline constexpr float HeadRadiusM             = 0.0875f;  // m
inline constexpr float SpeedOfSoundMps         = 343.0f;   // m/s
inline constexpr float HeadRadiusOverC         = HeadRadiusM / SpeedOfSoundMps; // ~0.2551 ms
inline constexpr float KuhnLfFactor            = 3.0f;     // Kuhn 1977 LF diffraction = 3*(a/c)*sin(|psi|)
inline constexpr float ItdMaxSlewPerSample     = 0.045f;   // samples/sample (~2.16 samples/ms @ 48 kHz)
inline constexpr float AllpassMaxG             = 0.78f;    // max magnitude of 1st-order Kuhn LF excess-delay allpass
inline constexpr float AllpassMaxSlewPerSample = 0.0035f;

// Distance envelope for pinna/HRTF localization (smoothly relaxes in far field)
inline constexpr float ActiveMaxDistM          = 48.0f;
inline constexpr float FadeStartDistM          = 34.0f;
inline constexpr float NearFieldMaxDistM       = 6.0f;
inline constexpr float NearFieldFullDistM      = 2.0f;
inline constexpr float ParamRetuneThresh       = 0.014f;

// Stage 0: Spherical Head-Shadow Diffraction High-Shelf (Brown & Duda 1998 + Near-Field ILD)
inline constexpr float HeadShadowIpsiHz        = 1750.0f;
inline constexpr float HeadShadowContraFarHz   = 1550.0f;
inline constexpr float HeadShadowContraSideHz  = 1120.0f;
inline constexpr float HeadShadowShelfQ        = 0.70710678f;
inline constexpr float HeadShadowIpsiLiftDb    = 1.65f;    // acoustic head-baffle lift on near ear
inline constexpr float HeadShadowContraBaseDb  = -5.80f;   // far-field contralateral head shadow @ +-90 deg
inline constexpr float HeadShadowNearExtraDb   = -3.40f;   // Brungart-Rabinowitz near-field (< 6 m) ILD extra shadow

// Stage 1: Concha & Torso Mid-Presence Bell (2.8 - 3.6 kHz)
inline constexpr float ConchaFrontIpsiHz       = 3520.0f;
inline constexpr float ConchaRearIpsiHz        = 2950.0f;
inline constexpr float ConchaFrontContraHz     = 3300.0f;
inline constexpr float ConchaRearContraHz      = 3150.0f;
inline constexpr float ConchaQ                 = 0.88f;
inline constexpr float ConchaFrontIpsiDb       = 1.05f;
inline constexpr float ConchaRearIpsiDb        = -4.60f;
inline constexpr float ConchaFrontContraDb     = 0.55f;
inline constexpr float ConchaRearContraDb      = -2.75f;
inline constexpr float ConchaOverheadDipDb     = -1.80f;

// Stage 2: Primary Pinna Notch N1 / Blauert Overhead Band (5.0 - 8.2 kHz)
inline constexpr float PinnaN1FrontIpsiHz      = 7200.0f;
inline constexpr float PinnaN1RearIpsiHz       = 6350.0f;
inline constexpr float PinnaN1OverheadIpsiHz   = 7950.0f;
inline constexpr float PinnaN1BelowIpsiHz      = 5100.0f;
inline constexpr float PinnaN1ContraFreqMul    = 1.11f;    // KEMAR contralateral pinna notch shift (+11%)
inline constexpr float PinnaN1ContraDepthScale = 0.58f;    // softer notch on head-shadowed ear
inline constexpr float PinnaN1Q                = 1.20f;
inline constexpr float PinnaN1FrontLiftDb      = 0.50f;
inline constexpr float PinnaN1RearNotchDb      = -8.20f;
inline constexpr float PinnaN1OverheadBoostDb  = 6.10f;
inline constexpr float PinnaN1BelowNotchDb     = -4.80f;

// Stage 3: Upper Pinna Cymba / Rear Flange High-Shelf (8.2 - 9.6 kHz)
inline constexpr float CymbaIpsiHz             = 8350.0f;
inline constexpr float CymbaContraHz           = 9300.0f;
inline constexpr float CymbaQ                  = 0.70710678f;
inline constexpr float CymbaFrontIpsiDb        = 0.65f;
inline constexpr float CymbaRearIpsiDb         = -4.20f;
inline constexpr float CymbaOverheadIpsiDb     = 3.20f;
inline constexpr float CymbaRearContraDb       = -2.40f;
inline constexpr float CymbaContraShadowDb     = -1.90f;
}

// Frequency-dependent Woodworth-Kuhn spherical head ITD delay line (64-sample ring + LF all-pass dispersion).
struct FWoodworthKuhnItd
{
    static constexpr int32 BufSize = 64;
    static constexpr int32 BufMask = BufSize - 1;

    float Buf[BufSize] = {};
    int32 Cursor = 0;
    float CurSignedDelay = 0.f;
    float CurSignedApG = 0.f;
    float ApStateL = 0.f;
    float ApStateR = 0.f;
    float PrevInL = 0.f;
    float PrevInR = 0.f;
    bool bInitialized = false;

    void Reset()
    {
        FMemory::Memzero(Buf, sizeof(Buf));
        Cursor = 0;
        CurSignedDelay = 0.f;
        CurSignedApG = 0.f;
        ApStateL = ApStateR = 0.f;
        PrevInL = PrevInR = 0.f;
        bInitialized = false;
    }

    // Compute physical Woodworth HF delay (samples) and Kuhn LF all-pass dispersion coefficient g in [0, AllpassMaxG].
    static FORCEINLINE void ComputeTargets(float Pan, float SampleRate, float& OutSignedDelaySmp, float& OutSignedApG)
    {
        namespace BH = BinauralHrtfAcoustics;
        const float SafePan = FMath::Clamp(FMath::IsFinite(Pan) ? Pan : 0.f, -1.f, 1.f);
        const float AbsPan = FMath::Abs(SafePan);
        const float Psi = FMath::Asin(AbsPan); // lateral angle from median plane [0, pi/2]
        const float ItdHfSec = BH::HeadRadiusOverC * (Psi + AbsPan);
        const float ItdLfSec = BH::KuhnLfFactor * BH::HeadRadiusOverC * AbsPan;
        const float ExcessLfSmp = FMath::Max(0.f, (ItdLfSec - ItdHfSec) * SampleRate);

        // Exact closed-form 1st-order allpass H(z) = (c + z^-1)/(1 + c*z^-1) with c = -ApG:
        //   tau(DC) = (1+ApG)/(1-ApG) -> excess over ipsilateral 1.0 smp = 2*ApG/(1-ApG) = ExcessLfSmp
        //   => ApG = ExcessLfSmp / (ExcessLfSmp + 2.0) (corner ~1.2 kHz matches Kuhn 1977 head diffraction!).
        // Subtract allpass residual delay at 4 kHz (cos(2*pi*4000/48000) = 0.8660254) so HF ITD == exact Woodworth
        // while LF ITD (250 Hz) == exact Kuhn (Woodworth + ~4.5-5.2 smp @ +-90 deg)!
        const float ApG = FMath::Clamp(ExcessLfSmp / (ExcessLfSmp + 2.0f), 0.f, BH::AllpassMaxG);
        const float ApG2 = ApG * ApG;
        const float Tau4k = (1.f - ApG2) / FMath::Max(1.f + ApG2 - 2.f * ApG * 0.8660254f, 0.05f);
        const float DelaySmp = FMath::Clamp(ItdHfSec * SampleRate - (Tau4k - 1.f), 0.f, float(BufSize - 6));

        // Positive Pan (source on right) -> delay Left ear (+sign); Negative Pan -> delay Right ear (-sign).
        const float Sign = (SafePan >= 0.f) ? 1.f : -1.f;
        OutSignedDelaySmp = DelaySmp * Sign;
        OutSignedApG = ApG * Sign;
    }

    // Process mono input -> stereo ITD-delayed L/R with frequency-dependent Kuhn LF dispersion.
    FORCEINLINE void ProcessBlock(const float* RESTRICT InMono, float* RESTRICT OutL, float* RESTRICT OutR,
        int32 Count, float Pan, float SampleRate)
    {
        namespace BH = BinauralHrtfAcoustics;
        float TargetSignedDelay = 0.f;
        float TargetSignedApG = 0.f;
        ComputeTargets(Pan, SampleRate, TargetSignedDelay, TargetSignedApG);

        if (!bInitialized)
        {
            CurSignedDelay = TargetSignedDelay;
            CurSignedApG = TargetSignedApG;
            bInitialized = true;
        }

        float SignedDelay = CurSignedDelay;
        float SignedApG = CurSignedApG;
        int32 Cur = Cursor;
        float ZL = ApStateL, ZR = ApStateR;
        float XL1 = PrevInL, XR1 = PrevInR;

        for (int32 I = 0; I < Count; ++I)
        {
            SignedDelay += FMath::Clamp(TargetSignedDelay - SignedDelay, -BH::ItdMaxSlewPerSample, BH::ItdMaxSlewPerSample);
            SignedApG   += FMath::Clamp(TargetSignedApG   - SignedApG,   -BH::AllpassMaxSlewPerSample, BH::AllpassMaxSlewPerSample);

            const float X = InMono[I];
            Buf[Cur] = X;

            const float AbsDelay = FMath::Abs(SignedDelay);
            const int32 IntDelay = int32(AbsDelay);
            const float Frac = AbsDelay - float(IntDelay);
            const int32 D0 = (Cur - IntDelay) & BufMask;
            const int32 D1 = (D0 - 1) & BufMask;
            const float Delayed = Buf[D0] + Frac * (Buf[D1] - Buf[D0]);
            Cur = (Cur + 1) & BufMask;

            const bool bDelayLeft = (SignedDelay >= 0.f);
            const float RawL = bDelayLeft ? Delayed : X;
            const float RawR = bDelayLeft ? X : Delayed;

            // Apply 1st-order unity-magnitude allpass dispersion to contralateral ear (matched 1-sample base
            // offset when ApG == 0 so Pan == 0 has exact 0.0 dB mono folddown cancellation!).
            // H(z) = (c + z^-1) / (1 + c*z^-1): y[n] = c*x[n] + x[n-1] - c*y[n-1]
            // For negative c in [-AllpassMaxG, 0], DC group delay increases smoothly over HF group delay.
            const float GL = (SignedApG > 0.f) ? -SignedApG : 0.f;
            const float GR = (SignedApG < 0.f) ?  SignedApG : 0.f;
            const float YL = GL * RawL + XL1 - GL * ZL;
            const float YR = GR * RawR + XR1 - GR * ZR;
            XL1 = RawL; ZL = YL;
            XR1 = RawR; ZR = YR;

            OutL[I] = YL;
            OutR[I] = YR;
        }

        CurSignedDelay = SignedDelay;
        CurSignedApG = SignedApG;
        Cursor = Cur;
        ApStateL = ZL; ApStateR = ZR;
        PrevInL = XL1; PrevInR = XR1;
    }
};

// Ear-independent 4-stage Cytomic TPT SVF minimum-phase filter stage (processes Left & Right ears
// with completely independent frequency/Q/gain coefficients, zero clicks under rapid sweeps).
struct FHrtfDualEarTptStage
{
    // Left ear coefficients & state
    float A1L = 0.f, A2L = 0.f, A3L = 0.f, M0L = 1.f, M1L = 0.f, M2L = 0.f;
    float Ic1L = 0.f, Ic2L = 0.f;
    // Right ear coefficients & state
    float A1R = 0.f, A2R = 0.f, A3R = 0.f, M0R = 1.f, M1R = 0.f, M2R = 0.f;
    float Ic1R = 0.f, Ic2R = 0.f;

    void Reset()
    {
        Ic1L = Ic2L = Ic1R = Ic2R = 0.f;
    }

    static FORCEINLINE void CalcBell(float SampleRate, float Hz, float Q, float GainDb,
        float& A1, float& A2, float& A3, float& M0, float& M1, float& M2)
    {
        if (SampleRate <= 1000.f || FMath::Abs(GainDb) < 0.03f)
        {
            A1 = A2 = A3 = 0.f; M0 = 1.f; M1 = 0.f; M2 = 0.f;
            return;
        }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.44f);
        const float SafeQ  = FMath::Max(Q, 0.30f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f); // 10^(dB/40)
        const float G = FMath::Tan(UE_PI * (SafeHz / SampleRate));
        const float K = 1.f / (SafeQ * A);
        A1 = 1.f / (1.f + G * (G + K));
        A2 = G * A1;
        A3 = G * A2;
        M0 = 1.f;
        M1 = K * (A * A - 1.f);
        M2 = 0.f;
    }

    static FORCEINLINE void CalcHighShelf(float SampleRate, float Hz, float Q, float GainDb,
        float& A1, float& A2, float& A3, float& M0, float& M1, float& M2)
    {
        if (SampleRate <= 1000.f || FMath::Abs(GainDb) < 0.03f)
        {
            A1 = A2 = A3 = 0.f; M0 = 1.f; M1 = 0.f; M2 = 0.f;
            return;
        }
        const float SafeHz = FMath::Clamp(Hz, 40.f, SampleRate * 0.44f);
        const float SafeQ  = FMath::Max(Q, 0.35f);
        const float A = FMath::Pow(10.f, GainDb * 0.025f); // 10^(dB/40)
        const float G = FMath::Tan(UE_PI * (SafeHz / SampleRate)) / FMath::Sqrt(A);
        const float K = 1.f / SafeQ;
        A1 = 1.f / (1.f + G * (G + K));
        A2 = G * A1;
        A3 = G * A2;
        const float A2Sq = A * A;
        M0 = A2Sq;
        M1 = K * (1.f - A) * A;
        M2 = 1.f - A2Sq;
    }

    void SetBypass()
    {
        A1L = A2L = A3L = 0.f; M0L = 1.f; M1L = 0.f; M2L = 0.f;
        A1R = A2R = A3R = 0.f; M0R = 1.f; M1R = 0.f; M2R = 0.f;
    }

    void SetBellDual(float SampleRate,
        float HzL, float QL, float GainDbL,
        float HzR, float QR, float GainDbR)
    {
        CalcBell(SampleRate, HzL, QL, GainDbL, A1L, A2L, A3L, M0L, M1L, M2L);
        CalcBell(SampleRate, HzR, QR, GainDbR, A1R, A2R, A3R, M0R, M1R, M2R);
    }

    void SetHighShelfDual(float SampleRate,
        float HzL, float QL, float GainDbL,
        float HzR, float QR, float GainDbR)
    {
        CalcHighShelf(SampleRate, HzL, QL, GainDbL, A1L, A2L, A3L, M0L, M1L, M2L);
        CalcHighShelf(SampleRate, HzR, QR, GainDbR, A1R, A2R, A3R, M0R, M1R, M2R);
    }

    FORCEINLINE bool IsBypassed() const
    {
        return (M1L == 0.f && M2L == 0.f && M0L == 1.f && M1R == 0.f && M2R == 0.f && M0R == 1.f);
    }
};

// Complete ear-independent 4-biquad-per-ear compact binaural HRTF processor for one Hero rival.
struct FCompactBinauralHrtf
{
    static constexpr int32 NumStages = 4;

    FWoodworthKuhnItd Itd;
    FHrtfDualEarTptStage Stages[NumStages];

    float LastPan = -10.f;
    float LastFront = -10.f;
    float LastElev = -10.f;
    float LastDistW = -1.f;
    float LastNearProx = -1.f;
    bool bBypassFilters = true;

    void Reset()
    {
        Itd.Reset();
        for (int32 S = 0; S < NumStages; ++S)
        {
            Stages[S].Reset();
            Stages[S].SetBypass();
        }
        LastPan = -10.f;
        LastFront = -10.f;
        LastElev = -10.f;
        LastDistW = -1.f;
        LastNearProx = -1.f;
        bBypassFilters = true;
    }

    // Update ear-independent 4-stage TPT SVF coefficients for ipsilateral vs contralateral ears.
    void UpdateEarFilters(float SampleRate, float Pan, float FrontDot, float ElevDot, float DistanceM)
    {
        namespace BH = BinauralHrtfAcoustics;
        const float SafePan   = FMath::Clamp(FMath::IsFinite(Pan) ? Pan : 0.f, -1.f, 1.f);
        const float SafeFront = FMath::Clamp(FMath::IsFinite(FrontDot) ? FrontDot : 0.f, -1.f, 1.f);
        const float SafeElev  = FMath::Clamp(FMath::IsFinite(ElevDot) ? ElevDot : 0.f, -1.f, 1.f);
        const float SafeDist  = FMath::Max(FMath::IsFinite(DistanceM) ? DistanceM : 100.f, 0.5f);

        const float DistW = (SafeDist < BH::ActiveMaxDistM)
            ? (1.f - FMath::SmoothStep(BH::FadeStartDistM, BH::ActiveMaxDistM, SafeDist))
            : 0.f;
        const float NearProx = (SafeDist < BH::NearFieldMaxDistM)
            ? (1.f - FMath::SmoothStep(BH::NearFieldFullDistM, BH::NearFieldMaxDistM, SafeDist))
            : 0.f;

        if (DistW <= 0.01f)
        {
            if (!bBypassFilters)
            {
                for (int32 S = 0; S < NumStages; ++S) Stages[S].SetBypass();
                bBypassFilters = true;
                LastDistW = 0.f;
            }
            return;
        }

        if (!bBypassFilters
            && FMath::Abs(SafePan - LastPan) <= BH::ParamRetuneThresh
            && FMath::Abs(SafeFront - LastFront) <= BH::ParamRetuneThresh
            && FMath::Abs(SafeElev - LastElev) <= BH::ParamRetuneThresh
            && FMath::Abs(DistW - LastDistW) <= 0.03f
            && FMath::Abs(NearProx - LastNearProx) <= 0.03f)
        {
            return;
        }

        // Ear lateral incidence: gamma = +1 (ipsilateral facing source), 0 (median plane), -1 (contralateral shadowed)
        const float GammaL = -SafePan;
        const float GammaR = +SafePan;
        const float FrontW = FMath::Clamp(SafeFront, 0.f, 1.f);
        const float RearW  = FMath::Clamp(-SafeFront, 0.f, 1.f);
        const float UpW    = FMath::Clamp(SafeElev, 0.f, 1.f);
        const float DownW  = FMath::Clamp(-SafeElev, 0.f, 1.f);
        const float Front01 = 0.5f * (SafeFront + 1.f);

        // Helper to compute all 4 stage parameters for one ear given its lateral incidence Gamma in [-1, +1]
        auto ComputeEar = [&](float Gamma,
            float& S0Hz, float& S0Db,
            float& S1Hz, float& S1Db,
            float& S2Hz, float& S2Db,
            float& S3Hz, float& S3Db)
        {
            const float IpsiW   = FMath::Clamp(Gamma, 0.f, 1.f);
            const float ContraW = FMath::Clamp(-Gamma, 0.f, 1.f);

            // Stage 0: Spherical Head-Shadow Diffraction High-Shelf (Brown-Duda + near-field ILD boost)
            S0Hz = (ContraW > 0.f)
                ? FMath::Lerp(BH::HeadShadowContraFarHz, BH::HeadShadowContraSideHz, ContraW)
                : BH::HeadShadowIpsiHz;
            const float ContraShadowDb = (BH::HeadShadowContraBaseDb + BH::HeadShadowNearExtraDb * NearProx) * ContraW;
            const float IpsiBaffleDb   = BH::HeadShadowIpsiLiftDb * IpsiW;
            S0Db = (ContraShadowDb + IpsiBaffleDb) * DistW;

            // Stage 1: Concha & Torso Mid-Presence Bell (2.9-3.5 kHz, contralateral diffracted/softened)
            const float IpsiS1Hz   = FMath::Lerp(BH::ConchaRearIpsiHz,   BH::ConchaFrontIpsiHz,   Front01);
            const float ContraS1Hz = FMath::Lerp(BH::ConchaRearContraHz, BH::ConchaFrontContraHz, Front01);
            S1Hz = FMath::Lerp(IpsiS1Hz, ContraS1Hz, ContraW);
            const float IpsiS1Db   = FrontW * BH::ConchaFrontIpsiDb   + RearW * BH::ConchaRearIpsiDb;
            const float ContraS1Db = FrontW * BH::ConchaFrontContraDb + RearW * BH::ConchaRearContraDb;
            S1Db = (FMath::Lerp(IpsiS1Db, ContraS1Db, ContraW) + UpW * BH::ConchaOverheadDipDb) * DistW;

            // Stage 2: Primary Pinna Notch N1 / Blauert Overhead Band (5.1-8.0 kHz, contralateral shifted +11% & 0.58x)
            float BaseN1Hz = FMath::Lerp(BH::PinnaN1RearIpsiHz, BH::PinnaN1FrontIpsiHz, Front01);
            float BaseN1Db = FrontW * BH::PinnaN1FrontLiftDb + RearW * BH::PinnaN1RearNotchDb;
            if (UpW > 0.08f)
            {
                const float UpMix = FMath::SmoothStep(0.08f, 0.85f, UpW);
                BaseN1Hz = FMath::Lerp(BaseN1Hz, BH::PinnaN1OverheadIpsiHz, UpMix);
                BaseN1Db = FMath::Lerp(BaseN1Db, BH::PinnaN1OverheadBoostDb, UpMix);
            }
            else if (DownW > 0.08f)
            {
                const float DnMix = FMath::SmoothStep(0.08f, 0.85f, DownW);
                BaseN1Hz = FMath::Lerp(BaseN1Hz, BH::PinnaN1BelowIpsiHz, DnMix);
                BaseN1Db += BH::PinnaN1BelowNotchDb * DnMix;
            }
            S2Hz = BaseN1Hz * FMath::Lerp(1.0f, BH::PinnaN1ContraFreqMul, ContraW);
            S2Db = BaseN1Db * FMath::Lerp(1.0f, BH::PinnaN1ContraDepthScale, ContraW) * DistW;

            // Stage 3: Upper Pinna Cymba / Rear Flange High-Shelf (8.3-9.3 kHz)
            S3Hz = FMath::Lerp(BH::CymbaIpsiHz, BH::CymbaContraHz, ContraW);
            const float RearFlangeDb = FMath::Lerp(BH::CymbaRearIpsiDb, BH::CymbaRearContraDb, ContraW);
            const float BaseS3Db = FrontW * BH::CymbaFrontIpsiDb * (1.f - 0.5f * ContraW)
                + RearW * RearFlangeDb
                + UpW * BH::CymbaOverheadIpsiDb * (1.f - 0.35f * ContraW)
                + ContraW * BH::CymbaContraShadowDb;
            S3Db = BaseS3Db * DistW;
        };

        float S0HzL, S0DbL, S1HzL, S1DbL, S2HzL, S2DbL, S3HzL, S3DbL;
        float S0HzR, S0DbR, S1HzR, S1DbR, S2HzR, S2DbR, S3HzR, S3DbR;
        ComputeEar(GammaL, S0HzL, S0DbL, S1HzL, S1DbL, S2HzL, S2DbL, S3HzL, S3DbL);
        ComputeEar(GammaR, S0HzR, S0DbR, S1HzR, S1DbR, S2HzR, S2DbR, S3HzR, S3DbR);

        Stages[0].SetHighShelfDual(SampleRate, S0HzL, BH::HeadShadowShelfQ, S0DbL, S0HzR, BH::HeadShadowShelfQ, S0DbR);
        Stages[1].SetBellDual     (SampleRate, S1HzL, BH::ConchaQ,          S1DbL, S1HzR, BH::ConchaQ,          S1DbR);
        Stages[2].SetBellDual     (SampleRate, S2HzL, BH::PinnaN1Q,         S2DbL, S2HzR, BH::PinnaN1Q,         S2DbR);
        Stages[3].SetHighShelfDual(SampleRate, S3HzL, BH::CymbaQ,           S3DbL, S3HzR, BH::CymbaQ,           S3DbR);

        LastPan = SafePan;
        LastFront = SafeFront;
        LastElev = SafeElev;
        LastDistW = DistW;
        LastNearProx = NearProx;
        bBypassFilters = false;
    }

    // Process mono spatialized source block -> true ear-independent binaural stereo L/R (Headphones mode).
    // Fuses all 4 TPT SVF stages per ear into a register-resident loop with zero intermediate buffer traffic.
    FORCEINLINE void ProcessBlockHeadphones(
        const float* RESTRICT InMono,
        float* RESTRICT OutL,
        float* RESTRICT OutR,
        int32 Count,
        float SampleRate,
        float Pan,
        float FrontDot,
        float ElevDot,
        float DistanceM)
    {
        if (Count <= 0) return;

        // 1) Frequency-dependent Woodworth-Kuhn ITD (delay + LF Rayleigh diffraction all-pass)
        Itd.ProcessBlock(InMono, OutL, OutR, Count, Pan, SampleRate);

        // 2) Update & apply ear-independent 4-stage minimum-phase Cytomic TPT SVF bank
        UpdateEarFilters(SampleRate, Pan, FrontDot, ElevDot, DistanceM);
        if (bBypassFilters) return;

        // Load all 4 stages into registers (2 channels fused -> minimal memory traffic)
        const FHrtfDualEarTptStage& S0 = Stages[0];
        const FHrtfDualEarTptStage& S1 = Stages[1];
        const FHrtfDualEarTptStage& S2 = Stages[2];
        const FHrtfDualEarTptStage& S3 = Stages[3];

        float Ic1L0 = S0.Ic1L, Ic2L0 = S0.Ic2L, Ic1R0 = S0.Ic1R, Ic2R0 = S0.Ic2R;
        float Ic1L1 = S1.Ic1L, Ic2L1 = S1.Ic2L, Ic1R1 = S1.Ic1R, Ic2R1 = S1.Ic2R;
        float Ic1L2 = S2.Ic1L, Ic2L2 = S2.Ic2L, Ic1R2 = S2.Ic1R, Ic2R2 = S2.Ic2R;
        float Ic1L3 = S3.Ic1L, Ic2L3 = S3.Ic2L, Ic1R3 = S3.Ic1R, Ic2R3 = S3.Ic2R;

        const bool bRun0 = !S0.IsBypassed();
        const bool bRun1 = !S1.IsBypassed();
        const bool bRun2 = !S2.IsBypassed();
        const bool bRun3 = !S3.IsBypassed();

        for (int32 I = 0; I < Count; ++I)
        {
            float L = OutL[I];
            float R = OutR[I];

            if (bRun0)
            {
                const float V3L = L - Ic2L0;
                const float V1L = S0.A1L * Ic1L0 + S0.A2L * V3L;
                const float V2L = Ic2L0 + S0.A2L * Ic1L0 + S0.A3L * V3L;
                Ic1L0 = 2.f * V1L - Ic1L0;
                Ic2L0 = 2.f * V2L - Ic2L0;
                L = S0.M0L * L + S0.M1L * V1L + S0.M2L * V2L;

                const float V3R = R - Ic2R0;
                const float V1R = S0.A1R * Ic1R0 + S0.A2R * V3R;
                const float V2R = Ic2R0 + S0.A2R * Ic1R0 + S0.A3R * V3R;
                Ic1R0 = 2.f * V1R - Ic1R0;
                Ic2R0 = 2.f * V2R - Ic2R0;
                R = S0.M0R * R + S0.M1R * V1R + S0.M2R * V2R;
            }
            if (bRun1)
            {
                const float V3L = L - Ic2L1;
                const float V1L = S1.A1L * Ic1L1 + S1.A2L * V3L;
                const float V2L = Ic2L1 + S1.A2L * Ic1L1 + S1.A3L * V3L;
                Ic1L1 = 2.f * V1L - Ic1L1;
                Ic2L1 = 2.f * V2L - Ic2L1;
                L = L + S1.M1L * V1L;

                const float V3R = R - Ic2R1;
                const float V1R = S1.A1R * Ic1R1 + S1.A2R * V3R;
                const float V2R = Ic2R1 + S1.A2R * Ic1R1 + S1.A3R * V3R;
                Ic1R1 = 2.f * V1R - Ic1R1;
                Ic2R1 = 2.f * V2R - Ic2R1;
                R = R + S1.M1R * V1R;
            }
            if (bRun2)
            {
                const float V3L = L - Ic2L2;
                const float V1L = S2.A1L * Ic1L2 + S2.A2L * V3L;
                const float V2L = Ic2L2 + S2.A2L * Ic1L2 + S2.A3L * V3L;
                Ic1L2 = 2.f * V1L - Ic1L2;
                Ic2L2 = 2.f * V2L - Ic2L2;
                L = L + S2.M1L * V1L;

                const float V3R = R - Ic2R2;
                const float V1R = S2.A1R * Ic1R2 + S2.A2R * V3R;
                const float V2R = Ic2R2 + S2.A2R * Ic1R2 + S2.A3R * V3R;
                Ic1R2 = 2.f * V1R - Ic1R2;
                Ic2R2 = 2.f * V2R - Ic2R2;
                R = R + S2.M1R * V1R;
            }
            if (bRun3)
            {
                const float V3L = L - Ic2L3;
                const float V1L = S3.A1L * Ic1L3 + S3.A2L * V3L;
                const float V2L = Ic2L3 + S3.A2L * Ic1L3 + S3.A3L * V3L;
                Ic1L3 = 2.f * V1L - Ic1L3;
                Ic2L3 = 2.f * V2L - Ic2L3;
                L = S3.M0L * L + S3.M1L * V1L + S3.M2L * V2L;

                const float V3R = R - Ic2R3;
                const float V1R = S3.A1R * Ic1R3 + S3.A2R * V3R;
                const float V2R = Ic2R3 + S3.A2R * Ic1R3 + S3.A3R * V3R;
                Ic1R3 = 2.f * V1R - Ic1R3;
                Ic2R3 = 2.f * V2R - Ic2R3;
                R = S3.M0R * R + S3.M1R * V1R + S3.M2R * V2R;
            }

            OutL[I] = L;
            OutR[I] = R;
        }

        Stages[0].Ic1L = Ic1L0; Stages[0].Ic2L = Ic2L0; Stages[0].Ic1R = Ic1R0; Stages[0].Ic2R = Ic2R0;
        Stages[1].Ic1L = Ic1L1; Stages[1].Ic2L = Ic2L1; Stages[1].Ic1R = Ic1R1; Stages[1].Ic2R = Ic2R1;
        Stages[2].Ic1L = Ic1L2; Stages[2].Ic2L = Ic2L2; Stages[2].Ic1R = Ic1R2; Stages[2].Ic2R = Ic2R2;
        Stages[3].Ic1L = Ic1L3; Stages[3].Ic2L = Ic2L3; Stages[3].Ic1R = Ic1R3; Stages[3].Ic2R = Ic2R3;
    }
};
} // namespace TourAudio
