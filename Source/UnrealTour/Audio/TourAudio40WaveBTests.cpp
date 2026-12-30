#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioBank.h"
#include "TourAudioBinauralHrtf.h"
#include "TourAudioPartitionedIr.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include <type_traits>

namespace TourAudio40WaveBTestDetail
{
static void WriteStereoWav48k(const FString& Path, const TArray<int16>& InterleavedPcm, int32 SampleRate)
{
    const uint32 DataBytes = uint32(InterleavedPcm.Num() * sizeof(int16));
    const uint32 RiffSize = 36u + DataBytes;
    const uint16 NumChannels = 2u;
    const uint16 BitsPerSample = 16u;
    const uint32 ByteRate = uint32(SampleRate) * NumChannels * (BitsPerSample / 8u);
    const uint16 BlockAlign = NumChannels * (BitsPerSample / 8u);

    TUniquePtr<FArchive> Ar(IFileManager::Get().CreateFileWriter(*Path));
    if (!Ar) return;
    auto WriteU32 = [&](uint32 V) { Ar->Serialize(&V, 4); };
    auto WriteU16 = [&](uint16 V) { Ar->Serialize(&V, 2); };
    Ar->Serialize(const_cast<char*>("RIFF"), 4); WriteU32(RiffSize);
    Ar->Serialize(const_cast<char*>("WAVE"), 4);
    Ar->Serialize(const_cast<char*>("fmt "), 4); WriteU32(16u); WriteU16(1u); WriteU16(NumChannels);
    WriteU32(uint32(SampleRate)); WriteU32(ByteRate); WriteU16(BlockAlign); WriteU16(BitsPerSample);
    Ar->Serialize(const_cast<char*>("data"), 4); WriteU32(DataBytes);
    if (DataBytes > 0u)
    {
        Ar->Serialize(const_cast<int16*>(InterleavedPcm.GetData()), int64(DataBytes));
    }
}

static constexpr uint32 BusBit(TourSound::EAudioBus B)
{
    return 1u << static_cast<uint32>(B);
}

static TourSound::FFrame MakeGt3Frame(float SpeedKph, TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
{
    TourSound::FFrame F;
    F.Profile = Prof;
    F.Master = 1.f;
    F.Engine = 1.f;
    F.Wind = 1.f;
    F.Tires = 1.f;
    F.Brakes = 1.f;
    F.Ambience = 1.f;
    F.Rivals = 1.f;
    F.Impacts = 0.90f;
    F.StartLights = 0.85f;
    F.SpeedKph = SpeedKph;
    F.Rpm = 7100.f;
    F.RedlineRpm = 8600.f;
    F.Gear = 4;
    F.Throttle = 0.92f;
    F.EngineTorqueNorm = 0.88f;
    F.EngineThrottleActual = 0.92f;
    F.SignedDrivelineTorqueNorm = 0.85f;
    F.ClutchEngagement = 1.f;
    F.bPhysicsGearbox = TourSound::IsGt3IceProfile(Prof);
    F.bPhysicsLimiter = TourSound::IsGt3IceProfile(Prof);
    F.Wheel.bValid = true;
    F.Wheel.CompoundKind = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.BrakeDiscMaterial = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.KerbRibPitchM = 0.50f;
    F.Wheel.MaxBrakeTorqueNm[0] = 3800.f;
    F.Wheel.MaxBrakeTorqueNm[1] = 2100.f;
    for (int32 I = 0; I < 4; ++I)
    {
        F.Wheel.NominalLoadN[I] = (I < 2) ? 3500.f : 4000.f;
        F.Wheel.LoadN[I] = F.Wheel.NominalLoadN[I];
        F.Wheel.EffectiveAlphaPeakDeg[I] = 7.5f;
        F.Wheel.WheelRadiusM[I] = 0.34f;
        F.Wheel.RoadSpeedMps[I] = SpeedKph / 3.6f;
        F.Wheel.WheelOmegaRad[I] = (SpeedKph / 3.6f) / 0.34f;
        F.Wheel.SurfaceKind[I] = 0;
        F.Wheel.TireTempInnerC[I] = 90.f;
        F.Wheel.TireTempMidC[I] = 90.f;
        F.Wheel.TireTempOuterC[I] = 90.f;
        F.Wheel.TireFlashTempC[I] = 92.f;
        F.Wheel.TireCarcassTempC[I] = 88.f;
        F.Wheel.TireWear[I] = 0.15f;
    }
    return F;
}

// Measure per-ear 6-band spectral signature (2.0, 2.8, 3.8, 5.2, 6.8, 8.4 kHz), mono folddown, correlation, and max step.
struct FWaveBMetrics
{
    double Rms = 0.0;
    double RmsL = 0.0;
    double RmsR = 0.0;
    double Peak = 0.0;
    double Dc = 0.0;
    double MaxStep = 0.0;
    double CorrLR = 1.0;
    double MonoDeltaDb = 0.0;
    double BandDbL[6] = {};
    double BandDbR[6] = {};
    double BandDbMono[6] = {};
    bool bAllFinite = true;
};

static FWaveBMetrics MeasureVoice(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 B = 0; B < WarmBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
    }

    FWaveBMetrics M;
    static constexpr float ProbeHz[6] = { 2000.f, 2800.f, 3800.f, 5200.f, 6800.f, 8400.f };
    TourSound::FBand ProbesL[6], ProbesR[6], ProbesM[6];
    for (int32 P = 0; P < 6; ++P)
    {
        ProbesL[P].Tune(Rate, ProbeHz[P], 2.4f);
        ProbesR[P].Tune(Rate, ProbeHz[P], 2.4f);
        ProbesM[P].Tune(Rate, ProbeHz[P], 2.4f);
    }

    double SumL2 = 0.0, SumR2 = 0.0, SumLR = 0.0, SumMono2 = 0.0, SumDc = 0.0;
    double SqL[6] = {}, SqR[6] = {}, SqM[6] = {};
    float PrevL = 0.f, PrevR = 0.f;
    bool bHavePrev = false;

    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
        for (int32 I = 0; I < BlockSize; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { M.bAllFinite = false; continue; }
            if (bHavePrev)
            {
                M.MaxStep = FMath::Max(M.MaxStep, double(FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR))));
            }
            PrevL = L; PrevR = R; bHavePrev = true;

            const float Mono = 0.5f * (L + R);
            SumL2 += double(L) * double(L);
            SumR2 += double(R) * double(R);
            SumLR += double(L) * double(R);
            SumMono2 += double(Mono) * double(Mono);
            SumDc += double(Mono);
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));

            for (int32 P = 0; P < 6; ++P)
            {
                const float VL = ProbesL[P].Tick(L);
                const float VR = ProbesR[P].Tick(R);
                const float VM = ProbesM[P].Tick(Mono);
                SqL[P] += double(VL) * double(VL);
                SqR[P] += double(VR) * double(VR);
                SqM[P] += double(VM) * double(VM);
            }
        }
    }

    const double N = double(FMath::Max(MeasBlocks * BlockSize, 1));
    const double MeanL = SumL2 / N;
    const double MeanR = SumR2 / N;
    const double MeanStereo = 0.5 * (MeanL + MeanR);
    const double MeanMono = SumMono2 / N;
    M.RmsL = FMath::Sqrt(MeanL);
    M.RmsR = FMath::Sqrt(MeanR);
    M.Rms  = FMath::Sqrt(MeanStereo);
    M.Dc   = FMath::Abs(SumDc / N);
    M.CorrLR = SumLR / FMath::Sqrt(FMath::Max(SumL2 * SumR2, 1e-24));
    M.MonoDeltaDb = 10.0 * FMath::LogX(10.0, FMath::Max(MeanStereo, 1e-12) / FMath::Max(MeanMono, 1e-12));
    for (int32 P = 0; P < 6; ++P)
    {
        M.BandDbL[P]    = 20.0 * FMath::LogX(10.0, FMath::Max(FMath::Sqrt(SqL[P] / N), 1e-9));
        M.BandDbR[P]    = 20.0 * FMath::LogX(10.0, FMath::Max(FMath::Sqrt(SqR[P] / N), 1e-9));
        M.BandDbMono[P] = 20.0 * FMath::LogX(10.0, FMath::Max(FMath::Sqrt(SqM[P] / N), 1e-9));
    }
    return M;
}

// Compute lag (samples, positive = L delayed relative to R) maximizing cross-correlation between L and R.
static double EstimateInterauralLagSamples(const TArray<float>& L, const TArray<float>& R, int32 MaxLag = 48)
{
    const int32 N = FMath::Min(L.Num(), R.Num());
    int32 BestLag = 0;
    double BestCorr = -1e30;
    auto CorrAt = [&](int32 Lag) -> double
    {
        double Sum = 0.0;
        const int32 Start = FMath::Max(0, Lag);
        const int32 End = FMath::Min(N, N + Lag);
        for (int32 I = Start; I < End; ++I)
        {
            Sum += double(L[I]) * double(R[I - Lag]);
        }
        return Sum;
    };
    for (int32 Lag = -MaxLag; Lag <= MaxLag; ++Lag)
    {
        const double C = CorrAt(Lag);
        if (C > BestCorr) { BestCorr = C; BestLag = Lag; }
    }
    // Parabolic sub-sample peak interpolation
    if (BestLag > -MaxLag && BestLag < MaxLag)
    {
        const double Cm = CorrAt(BestLag - 1);
        const double C0 = BestCorr;
        const double Cp = CorrAt(BestLag + 1);
        const double Den = (Cm - 2.0 * C0 + Cp);
        if (FMath::Abs(Den) > 1e-12)
        {
            return double(BestLag) + 0.5 * (Cm - Cp) / Den;
        }
    }
    return double(BestLag);
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40WaveBTest, "UnrealTour.Audio.Audio40WaveB",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40WaveBTest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveBTestDetail;

    constexpr float Rate = 48000.f;

    // -------------------------------------------------------------------------
    // T0: Zero-Heap POD Invariants, 86 Active WAVs, SU7 EV Strict Isolation
    // -------------------------------------------------------------------------
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FDistantPackBedFrame>, "FDistantPackBedFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FPartitionedIrConvolver>, "FPartitionedIrConvolver must be lock-free zero-alloc POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FCompactBinauralHrtf>, "FCompactBinauralHrtf must be lock-free zero-alloc POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FWoodworthKuhnItd>, "FWoodworthKuhnItd must be lock-free zero-alloc POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FHrtfDualEarTptStage>, "FHrtfDualEarTptStage must be lock-free zero-alloc POD");

    TestEqual(TEXT("T0: Active WAV sample bank count is 90 (post Audio 4.0C)"), NumSampleIds, 90);
    {
        FVoice VEv(Rate);
        TourSound::FFrame FEv = MakeGt3Frame(180.f, EVehicleProfile::EV_SU7Ultra);
        FEv.MotorRpm = 14000.f; FEv.MotorLoad = 0.8f;
        const FWaveBMetrics EvM = MeasureVoice(VEv, FEv, 12, 16);
        TestTrue(TEXT("T0: SU7 Ultra EV untouched on legacy <= 256-tap FIR & renders finite"),
            EvM.bAllFinite && EvM.Rms > 0.01 && VEv.GetActiveIrTaps() <= 256);

        FVoice VGt3(Rate);
        TourSound::FFrame FGt3 = MakeGt3Frame(180.f, EVehicleProfile::GT3_V10);
        const FWaveBMetrics Gt3M = MeasureVoice(VGt3, FGt3, 12, 16);
        TestTrue(TEXT("T0: GT3 ICE runs 2048-tap partitioned modal IR convolver"),
            Gt3M.bAllFinite && VGt3.GetActiveIrTaps() == 2048);
    }

    // -------------------------------------------------------------------------
    // T1: Ear-Independent Per-Ear L/R HRTF Asymmetry & Frequency-Dependent Woodworth-Kuhn ITD
    // -------------------------------------------------------------------------
    {
        // 1a) Direct unit verification of FCompactBinauralHrtf per-ear spectral asymmetry on broadband noise @ Pan = +0.85
        FCompactBinauralHrtf Hrtf;
        Hrtf.Reset();
        FRng Rng(0x23456789u);
        constexpr int32 TotalSmp = 16384;
        float InBuf[SubBlockMax], OutL[SubBlockMax], OutR[SubBlockMax];
        static constexpr float ProbeHz[6] = { 1600.f, 2800.f, 3600.f, 5400.f, 6800.f, 9000.f };
        TourSound::FBand PL[6], PR[6];
        for (int32 P = 0; P < 6; ++P) { PL[P].Tune(Rate, ProbeHz[P], 2.2f); PR[P].Tune(Rate, ProbeHz[P], 2.2f); }
        double SqL[6] = {}, SqR[6] = {};
        double TotL = 0., TotR = 0.;
        for (int32 Off = 0; Off < TotalSmp; Off += SubBlockMax)
        {
            for (int32 I = 0; I < SubBlockMax; ++I) InBuf[I] = Rng.NextSigned() * 0.5f;
            Hrtf.ProcessBlockHeadphones(InBuf, OutL, OutR, SubBlockMax, Rate, +0.85f, -0.50f, 0.0f, 8.0f);
            if (Off >= 1024)
            {
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    TotL += double(OutL[I]) * double(OutL[I]);
                    TotR += double(OutR[I]) * double(OutR[I]);
                    for (int32 P = 0; P < 6; ++P)
                    {
                        const float VL = PL[P].Tick(OutL[I]);
                        const float VR = PR[P].Tick(OutR[I]);
                        SqL[P] += double(VL) * double(VL);
                        SqR[P] += double(VR) * double(VR);
                    }
                }
            }
        }
        // Check BOTH broadband ILD (ipsilateral Right > contralateral Left) AND normalized spectral shape asymmetry!
        double MeanDiffDb = 0.0;
        double BandDiffDb[6] = {};
        for (int32 P = 0; P < 6; ++P)
        {
            const double DbL = 10.0 * FMath::LogX(10.0, FMath::Max(SqL[P], 1e-18));
            const double DbR = 10.0 * FMath::LogX(10.0, FMath::Max(SqR[P], 1e-18));
            BandDiffDb[P] = DbR - DbL;
            MeanDiffDb += BandDiffDb[P];
        }
        MeanDiffDb /= 6.0;
        double ShapeAsymSq = 0.0;
        for (int32 P = 0; P < 6; ++P)
        {
            const double Dev = BandDiffDb[P] - MeanDiffDb;
            ShapeAsymSq += Dev * Dev;
        }
        const double ShapeAsymRmseDb = FMath::Sqrt(ShapeAsymSq / 6.0);
        const double TotalIldDb = 10.0 * FMath::LogX(10.0, FMath::Max(TotR, 1e-18) / FMath::Max(TotL, 1e-18));
        AddInfo(FString::Printf(TEXT("T1a Per-Ear HRTF Asymmetry @ Pan=+0.85 Rear: ILD=+%.2f dB | SpectralShapeAsym RMSE=%.2f dB"),
            TotalIldDb, ShapeAsymRmseDb));
        TestTrue(TEXT("T1a: Ipsilateral ear is brighter/louder than contralateral shadowed ear (ILD >= 3.5 dB)"),
            TotalIldDb >= 3.5);
        TestTrue(TEXT("T1a: Ear-independent L vs R spectral shape differs beyond scalar gain (RMSE >= 0.75 dB)"),
            ShapeAsymRmseDb >= 0.75);

        // 1b) Frequency-dependent Woodworth-Kuhn ITD (Rayleigh duplex physics):
        //     LF (250 Hz) carrier ITD > HF (4000 Hz) envelope/group ITD @ Pan = +1.0.
        //     Above 1.5 kHz, human binaural localization uses envelope (group) ITD rather than ambiguous carrier phase.
        auto MeasureLfCarrierItd = [&](float ToneHz) -> double
        {
            FWoodworthKuhnItd Itd;
            Itd.Reset();
            constexpr int32 N = 4096;
            TArray<float> CapL, CapR;
            CapL.SetNumZeroed(N);
            CapR.SetNumZeroed(N);
            float InB[SubBlockMax];
            for (int32 Off = 0; Off < N; Off += SubBlockMax)
            {
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    const int32 S = Off + I;
                    const float Env = FMath::Sin(UE_PI * float(S) / float(N));
                    InB[I] = Env * Env * FMath::Sin(2.f * UE_PI * ToneHz * float(S) / Rate);
                }
                Itd.ProcessBlock(InB, CapL.GetData() + Off, CapR.GetData() + Off, SubBlockMax, +1.0f, Rate);
            }
            return EstimateInterauralLagSamples(CapL, CapR, 48);
        };
        auto MeasureHfEnvelopeItd = [&](float CarrierHz) -> double
        {
            FWoodworthKuhnItd Itd;
            Itd.Reset();
            constexpr int32 N = 4096;
            TArray<float> CapL, CapR, EnvL, EnvR;
            CapL.SetNumZeroed(N);
            CapR.SetNumZeroed(N);
            EnvL.SetNumZeroed(N);
            EnvR.SetNumZeroed(N);
            float InB[SubBlockMax];
            // Raised-cosine 180 Hz AM pulse train modulating a 4 kHz carrier (measures exact HF group delay)
            for (int32 Off = 0; Off < N; Off += SubBlockMax)
            {
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    const int32 S = Off + I;
                    const float Win = FMath::Sin(UE_PI * float(S) / float(N));
                    const float Mod = 0.5f * (1.f - FMath::Cos(2.f * UE_PI * 180.f * float(S) / Rate));
                    InB[I] = Win * Win * Mod * FMath::Sin(2.f * UE_PI * CarrierHz * float(S) / Rate);
                }
                Itd.ProcessBlock(InB, CapL.GetData() + Off, CapR.GetData() + Off, SubBlockMax, +1.0f, Rate);
            }
            // Extract squared-envelope using a 12-sample boxcar (exact null at 4 kHz & 8 kHz carrier-squared
            // harmonics @ 48 kHz!) and remove mean so cross-correlation measures exact HF group ITD.
            double MeanL = 0.0, MeanR = 0.0;
            constexpr int32 BoxN = 12;
            for (int32 I = BoxN; I < N; ++I)
            {
                float SL = 0.f, SR = 0.f;
                for (int32 K = 0; K < BoxN; ++K)
                {
                    SL += CapL[I - K] * CapL[I - K];
                    SR += CapR[I - K] * CapR[I - K];
                }
                EnvL[I] = SL * (1.f / float(BoxN));
                EnvR[I] = SR * (1.f / float(BoxN));
                MeanL += EnvL[I];
                MeanR += EnvR[I];
            }
            MeanL /= double(N);
            MeanR /= double(N);
            for (int32 I = 0; I < N; ++I) { EnvL[I] -= float(MeanL); EnvR[I] -= float(MeanR); }
            return EstimateInterauralLagSamples(EnvL, EnvR, 48);
        };
        const double LagLf = MeasureLfCarrierItd(250.f);
        const double LagHf = MeasureHfEnvelopeItd(4000.f);
        AddInfo(FString::Printf(TEXT("T1b Woodworth-Kuhn ITD @ Pan=+1.0: LF(250Hz)=%.2f smp (%.3f ms) > HF_env(4kHz)=%.2f smp (%.3f ms)"),
            LagLf, (LagLf / Rate) * 1000.0, LagHf, (LagHf / Rate) * 1000.0));
        TestTrue(TEXT("T1b: Woodworth HF envelope ITD matches spherical head physics (~29-34 smp @ 48k)"),
            LagHf >= 28.0 && LagHf <= 34.5);
        TestTrue(TEXT("T1b: Kuhn LF diffraction ITD exceeds HF envelope ITD by >= 3.0 samples"),
            LagLf >= LagHf + 3.0);
    }

    // -------------------------------------------------------------------------
    // T2: Front/Back & Elevation Separation, Speaker Bypass, Mono Safety & Rapid Sweep Click-Freedom
    // -------------------------------------------------------------------------
    {
        auto RenderHero = [&](EAudioOutputMode Mode, float Pan, float FrontDot, float ElevDot) -> FWaveBMetrics
        {
            FVoice V(Rate);
            TourSound::FFrame F = MakeGt3Frame(205.f, EVehicleProfile::GT3_V10);
            F.AudioOutputMode = static_cast<uint8>(Mode);
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            F.BusSoloMask = uint16(BusBit(EAudioBus::RivalPowertrain));
            F.NumRivals = 1;
            FRivalFrame& RF = F.RivalSlots[0];
            RF = {};
            RF.CarIndex = 12;
            RF.Profile = EVehicleProfile::GT3_Flat6;
            RF.DistanceM = 8.0f;
            RF.Pan = Pan;
            RF.FrontDot = FrontDot;
            RF.ElevationDot = ElevDot;
            RF.ExhaustDot = 0.5f;
            RF.SpeedKph = 205.f;
            RF.Rpm = 7600.f;
            RF.RedlineRpm = 9250.f;
            RF.Throttle = 0.95f;
            RF.EngineTorqueNorm = 0.90f;
            RF.Gear = 4;
            RF.bPhysicsGearbox = true;
            return MeasureVoice(V, F, 14, 28);
        };

        const FWaveBMetrics MFront = RenderHero(EAudioOutputMode::Headphones, 0.f, +1.0f, 0.0f);
        const FWaveBMetrics MRear  = RenderHero(EAudioOutputMode::Headphones, 0.f, -1.0f, 0.0f);
        const FWaveBMetrics MOver  = RenderHero(EAudioOutputMode::Headphones, 0.f, 0.0f, +0.90f);
        const FWaveBMetrics MHoriz = RenderHero(EAudioOutputMode::Headphones, 0.f, 0.0f, 0.0f);
        const FWaveBMetrics MBelow = RenderHero(EAudioOutputMode::Headphones, 0.f, 0.0f, -0.85f);

        double FbSq = 0.0;
        for (int32 P = 0; P < 6; ++P)
        {
            const double D = MFront.BandDbMono[P] - MRear.BandDbMono[P];
            FbSq += D * D;
        }
        const double FrontBackRmseDb = FMath::Sqrt(FbSq / 6.0);
        const double OverheadLiftDb  = MOver.BandDbMono[5] - MHoriz.BandDbMono[5]; // 8.4 kHz Blauert band
        const double BelowDipDb      = MHoriz.BandDbMono[3] - MBelow.BandDbMono[3]; // 5.2 kHz below notch

        // Speaker mode strict bypass check at lateral rear angle (Pan = +0.85, FrontDot = -0.85)
        const FWaveBMetrics MHpSide = RenderHero(EAudioOutputMode::Headphones, +0.85f, -0.85f, 0.0f);
        const FWaveBMetrics MSpSide = RenderHero(EAudioOutputMode::Speakers,   +0.85f, -0.85f, 0.0f);

        AddInfo(FString::Printf(TEXT("T2 HRTF Separation: FrontVsRear=%.2f dB | Over8.4k=+%.2f dB | Below5.2k=-%.2f dB | MonoDelta(F/R)=%.2f/%.2f dB | Corr(Sp=%.4f vs Hp=%.4f)"),
            FrontBackRmseDb, OverheadLiftDb, BelowDipDb, MFront.MonoDeltaDb, MRear.MonoDeltaDb, MSpSide.CorrLR, MHpSide.CorrLR));

        TestTrue(TEXT("T2: Front vs Back 2-8.4 kHz separation >= 3.5 dB RMSE"), FrontBackRmseDb >= 3.5);
        TestTrue(TEXT("T2: Overhead elevation lift >= 2.0 dB at 8.4 kHz"), OverheadLiftDb >= 2.0);
        TestTrue(TEXT("T2: Below-horizon notch dip >= 1.5 dB at 5.2 kHz"), BelowDipDb >= 1.5);
        TestTrue(TEXT("T2: Median-plane mono downmix cancellation <= 0.5 dB"), MFront.MonoDeltaDb <= 0.5 && MRear.MonoDeltaDb <= 0.5);
        TestTrue(TEXT("T2: Speakers mode 100% bypasses HRTF/ITD (CorrLR >= 0.995, zero comb-filtering)"),
            MSpSide.CorrLR >= 0.995 && MSpSide.CorrLR > MHpSide.CorrLR + 0.10);

        // 2a) Pure 440 Hz smooth sine rapid 360-deg azimuth + elevation sweep directly through FCompactBinauralHrtf
        //     (strict click/zipper detector: any coefficient/delay discontinuity spikes immediately above 0.06!)
        {
            FCompactBinauralHrtf SweepHrtf;
            SweepHrtf.Reset();
            float InB[SubBlockMax], OutL[SubBlockMax], OutR[SubBlockMax];
            float PrevL = 0.f, PrevR = 0.f, MaxToneStep = 0.f;
            bool bToneFin = true;
            double Phase = 0.0;
            constexpr int32 SweepBlocks = 256; // ~170 ms rapid sweep
            for (int32 B = 0; B < SweepBlocks; ++B)
            {
                const float T = float(B * SubBlockMax) / Rate;
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    InB[I] = 0.45f * FMath::Sin(float(Phase));
                    Phase += 2.0 * UE_DOUBLE_PI * 440.0 / double(Rate);
                }
                const float Az = T * 2.f * UE_PI * 3.0f; // 3 full 360-deg orbits/sec
                const float Pan = FMath::Sin(Az);
                const float Front = FMath::Cos(Az);
                const float Elev = 0.80f * FMath::Sin(T * 2.f * UE_PI * 2.0f);
                SweepHrtf.ProcessBlockHeadphones(InB, OutL, OutR, SubBlockMax, Rate, Pan, Front, Elev, 5.0f);
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    if (!FMath::IsFinite(OutL[I]) || !FMath::IsFinite(OutR[I])) { bToneFin = false; continue; }
                    if (B >= 4)
                    {
                        MaxToneStep = FMath::Max(MaxToneStep, FMath::Max(FMath::Abs(OutL[I] - PrevL), FMath::Abs(OutR[I] - PrevR)));
                    }
                    PrevL = OutL[I]; PrevR = OutR[I];
                }
            }
            AddInfo(FString::Printf(TEXT("T2a Pure-Tone Rapid 360-deg HRTF Sweep: MaxStep=%.4f (<0.08) Finite=%d"), MaxToneStep, bToneFin ? 1 : 0));
            TestTrue(TEXT("T2a: Rapid 360-deg azimuth + elevation HRTF sweep is strictly click-free & zipper-free"),
                bToneFin && MaxToneStep < 0.08f);
        }

        // 2b) Live full-scale GT3 Hero rival rapid 360-deg azimuth + elevation sweep vs static baseline
        auto RunLiveSweep = [&](bool bMove) -> FWaveBMetrics
        {
            FVoice VSweep(Rate);
            TArray<float> Buf;
            Buf.SetNumZeroed(512 * 2);
            FWaveBMetrics Out;
            float PrevL = 0.f, PrevR = 0.f;
            for (int32 B = 0; B < 64; ++B)
            {
                const float T = float(B * 512) / Rate;
                TourSound::FFrame F = MakeGt3Frame(210.f, EVehicleProfile::GT3_V10);
                F.AudioOutputMode = static_cast<uint8>(EAudioOutputMode::Headphones);
                F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
                F.BusSoloMask = uint16(BusBit(EAudioBus::RivalPowertrain));
                F.NumRivals = 1;
                FRivalFrame& RF = F.RivalSlots[0];
                RF = {};
                RF.CarIndex = 19;
                RF.Profile = EVehicleProfile::GT3_Flat6;
                RF.DistanceM = bMove ? (4.5f + 3.0f * FMath::Sin(T * 5.0f)) : 5.5f;
                const float Az = bMove ? (T * 2.f * UE_PI * 2.5f) : 0.6f;
                RF.Pan = FMath::Sin(Az);
                RF.FrontDot = FMath::Cos(Az);
                RF.ElevationDot = bMove ? (0.75f * FMath::Sin(T * 2.f * UE_PI * 1.7f)) : 0.f;
                RF.ExhaustDot = 0.5f;
                RF.SpeedKph = 220.f;
                RF.Rpm = 7800.f;
                RF.Throttle = 0.95f;
                RF.EngineTorqueNorm = 0.90f;
                RF.Gear = 4;
                RF.bPhysicsGearbox = true;

                VSweep.Render(F, Buf.GetData(), 512);
                for (int32 I = 0; I < 512; ++I)
                {
                    const float L = Buf[I * 2], R = Buf[I * 2 + 1];
                    if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { Out.bAllFinite = false; continue; }
                    Out.Peak = FMath::Max(Out.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));
                    if (B >= 8)
                    {
                        Out.MaxStep = FMath::Max(Out.MaxStep, double(FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR))));
                    }
                    PrevL = L; PrevR = R;
                }
            }
            return Out;
        };
        const FWaveBMetrics StaticSweepM = RunLiveSweep(false);
        const FWaveBMetrics RapidSweepM  = RunLiveSweep(true);
        AddInfo(FString::Printf(TEXT("T2b Live GT3 Rapid Sweep: MaxStep=%.4f (static=%.4f) Peak=%.3f Finite=%d"),
            RapidSweepM.MaxStep, StaticSweepM.MaxStep, RapidSweepM.Peak, RapidSweepM.bAllFinite ? 1 : 0));
        TestTrue(TEXT("T2b: Live GT3 rapid 360-deg azimuth + elevation sweep stays click-free vs static baseline"),
            RapidSweepM.bAllFinite && RapidSweepM.Peak < 0.885 && RapidSweepM.MaxStep <= StaticSweepM.MaxStep * 1.30 + 0.04);
    }

    // -------------------------------------------------------------------------
    // T3: 2048-Tap Partitioned Real-IR Accuracy, Zero-Latency Alignment & Click-Free Crossfading
    // -------------------------------------------------------------------------
    {
        constexpr int32 N = ModalIrData::IrLengthTaps;
        TestEqual(TEXT("T3: Modal IR length is 2048 taps (42.67 ms @ 48 kHz)"), N, 2048);

        // 3a) Verify all 5 GT3 Exterior & Interior IRs: L2 == 1.0, zero-DC tail, h[0] peak >= 0.85
        float IrL[N], IrR[N];
        const EVehicleProfile AllGt3[5] = {
            EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        for (int32 P = 0; P < 5; ++P)
        {
            for (int32 Mode = 0; Mode < 2; ++Mode)
            {
                const ModalIrData::FCompactStereoModalIr& Src = (Mode == 0)
                    ? ModalIrData::GExteriorIrs[P] : ModalIrData::GInteriorIrs[P];
                ModalIrData::UnpackStereoIr(Src, IrL, IrR);
                double EL = 0.0, ER = 0.0, DcL = 0.0, DcR = 0.0;
                int32 PeakIdxL = 0, PeakIdxR = 0;
                for (int32 K = 0; K < N; ++K)
                {
                    EL += double(IrL[K]) * double(IrL[K]);
                    ER += double(IrR[K]) * double(IrR[K]);
                    if (K > 0) { DcL += double(IrL[K]); DcR += double(IrR[K]); }
                    if (FMath::Abs(IrL[K]) > FMath::Abs(IrL[PeakIdxL])) PeakIdxL = K;
                    if (FMath::Abs(IrR[K]) > FMath::Abs(IrR[PeakIdxR])) PeakIdxR = K;
                }
                TestTrue(FString::Printf(TEXT("T3a: Profile %d Mode %d unit L2 (%.5f/%.5f), zero-DC tail, zero-latency peak@0 (h0=%.3f)"),
                    P, Mode, EL, ER, IrL[0]),
                    FMath::Abs(EL - 1.0) < 2e-3 && FMath::Abs(ER - 1.0) < 2e-3 &&
                    FMath::Abs(DcL) < 2e-3 && FMath::Abs(DcR) < 2e-3 &&
                    PeakIdxL == 0 && PeakIdxR == 0 && IrL[0] >= 0.85f && IrR[0] >= 0.85f);
            }
        }

        // 3b) Exact impulse reproduction across all 2048 taps for Exterior (0.0), Interior (1.0), and Hood blend (0.65),
        //     including non-power-of-two chunk sizes (19 samples) to prove exact zero-latency overlap-save alignment!
        auto VerifyImpulse = [&](EVehicleProfile Prof, float Blend, int32 ChunkSize) -> float
        {
            FPartitionedIrConvolver Conv;
            Conv.Reset();
            Conv.SetProfileAndBlend(Prof, Blend);

            const int32 Idx = ModalIrData::ProfileToGt3IrIndex(Prof);
            float ExtL[N], ExtR[N], IntL[N], IntR[N], RefL[N], RefR[N];
            ModalIrData::UnpackStereoIr(ModalIrData::GExteriorIrs[Idx], ExtL, ExtR);
            ModalIrData::UnpackStereoIr(ModalIrData::GInteriorIrs[Idx], IntL, IntR);
            const FPartitionedIrBank& Bank = FPartitionedIrBank::Get();
            const float NormL = (Blend <= 0.0005f || Blend >= 0.9995f) ? 1.f : Bank.EvalBlendNorm(Idx, Blend, false);
            const float NormR = (Blend <= 0.0005f || Blend >= 0.9995f) ? 1.f : Bank.EvalBlendNorm(Idx, Blend, true);
            for (int32 K = 0; K < N; ++K)
            {
                RefL[K] = ((1.f - Blend) * ExtL[K] + Blend * IntL[K]) * NormL;
                RefR[K] = ((1.f - Blend) * ExtR[K] + Blend * IntR[K]) * NormR;
            }

            float BufL[SubBlockMax], BufR[SubBlockMax];
            float MaxErr = 0.f;
            int32 Offset = 0;
            while (Offset < N)
            {
                const int32 Step = FMath::Min(ChunkSize, N - Offset);
                FMemory::Memzero(BufL, sizeof(float) * Step);
                FMemory::Memzero(BufR, sizeof(float) * Step);
                if (Offset == 0) { BufL[0] = 1.f; BufR[0] = 1.f; }
                Conv.ProcessBlock(BufL, BufR, Step);
                for (int32 I = 0; I < Step; ++I)
                {
                    MaxErr = FMath::Max(MaxErr, FMath::Abs(BufL[I] - RefL[Offset + I]));
                    MaxErr = FMath::Max(MaxErr, FMath::Abs(BufR[I] - RefR[Offset + I]));
                }
                Offset += Step;
            }
            return MaxErr;
        };

        const float ErrExt32  = VerifyImpulse(EVehicleProfile::GT3_V10,                 0.00f, 32);
        const float ErrInt32  = VerifyImpulse(EVehicleProfile::GT3_TurboV8_McLaren720S, 1.00f, 32);
        const float ErrHood19 = VerifyImpulse(EVehicleProfile::GT3_Flat6,               0.65f, 19);

        // Continuous 4096-sample multi-block direct-vs-partitioned convolution parity check (600 Hz + broadband noise)
        auto VerifyContinuous = [&](EVehicleProfile Prof, float Blend) -> float
        {
            FPartitionedIrConvolver Conv;
            Conv.Reset();
            Conv.SetProfileAndBlend(Prof, Blend);
            const int32 Idx = ModalIrData::ProfileToGt3IrIndex(Prof);
            float ExtL[N], ExtR[N], IntL[N], IntR[N], RefL[N], RefR[N];
            ModalIrData::UnpackStereoIr(ModalIrData::GExteriorIrs[Idx], ExtL, ExtR);
            ModalIrData::UnpackStereoIr(ModalIrData::GInteriorIrs[Idx], IntL, IntR);
            const FPartitionedIrBank& Bank = FPartitionedIrBank::Get();
            const float NormL = (Blend <= 0.0005f || Blend >= 0.9995f) ? 1.f : Bank.EvalBlendNorm(Idx, Blend, false);
            const float NormR = (Blend <= 0.0005f || Blend >= 0.9995f) ? 1.f : Bank.EvalBlendNorm(Idx, Blend, true);
            for (int32 K = 0; K < N; ++K)
            {
                RefL[K] = ((1.f - Blend) * ExtL[K] + Blend * IntL[K]) * NormL;
                RefR[K] = ((1.f - Blend) * ExtR[K] + Blend * IntR[K]) * NormR;
            }
            constexpr int32 TotalLen = 4096;
            TArray<float> InL, InR, OutL, OutR;
            InL.SetNumZeroed(TotalLen); InR.SetNumZeroed(TotalLen);
            OutL.SetNumZeroed(TotalLen); OutR.SetNumZeroed(TotalLen);
            FRng Rng(0x13579BDFu);
            for (int32 I = 0; I < TotalLen; ++I)
            {
                const float S = 0.5f * FMath::Sin(2.f * UE_PI * 600.f * float(I) / Rate) + 0.25f * Rng.NextSigned();
                InL[I] = S;
                InR[I] = S * 0.85f + 0.15f * Rng.NextSigned();
            }
            for (int32 Off = 0; Off < TotalLen; Off += SubBlockMax)
            {
                FMemory::Memcpy(OutL.GetData() + Off, InL.GetData() + Off, sizeof(float) * SubBlockMax);
                FMemory::Memcpy(OutR.GetData() + Off, InR.GetData() + Off, sizeof(float) * SubBlockMax);
                Conv.ProcessBlock(OutL.GetData() + Off, OutR.GetData() + Off, SubBlockMax);
            }
            float MaxContErr = 0.f;
            for (int32 I = 0; I < TotalLen; ++I)
            {
                double AccL = 0.0, AccR = 0.0;
                const int32 MaxK = FMath::Min(I + 1, N);
                for (int32 K = 0; K < MaxK; ++K)
                {
                    AccL += double(RefL[K]) * double(InL[I - K]);
                    AccR += double(RefR[K]) * double(InR[I - K]);
                }
                MaxContErr = FMath::Max(MaxContErr, FMath::Abs(OutL[I] - float(AccL)));
                MaxContErr = FMath::Max(MaxContErr, FMath::Abs(OutR[I] - float(AccR)));
            }
            return MaxContErr;
        };
        const float ContErrExt = VerifyContinuous(EVehicleProfile::GT3_V10, 0.00f);
        const float ContErrInt = VerifyContinuous(EVehicleProfile::GT3_V10, 1.00f);

        AddInfo(FString::Printf(TEXT("T3b Partitioned 2048-tap Impulse Accuracy: Ext32=%.2e Int32=%.2e Hood19=%.2e | Continuous4096: Ext=%.2e Int=%.2e (< 1e-4)"),
            ErrExt32, ErrInt32, ErrHood19, ContErrExt, ContErrInt));
        TestTrue(TEXT("T3b: 2048-tap zero-latency partitioned convolver reproduces exact IR (< 1e-5) & continuous signal (< 1e-4)"),
            ErrExt32 < 1e-5f && ErrInt32 < 1e-5f && ErrHood19 < 1e-5f && ContErrExt < 1e-4f && ContErrInt < 1e-4f);

        // 3c) Pure-tone rapid Exterior <-> Interior IR crossfade click-freedom + live 6-camera PerspectiveWeights crossfade
        {
            FPartitionedIrConvolver XfConv;
            XfConv.Reset();
            XfConv.SetProfileAndBlend(EVehicleProfile::GT3_V10, 0.f);
            float BL[SubBlockMax], BR[SubBlockMax];
            float PrevL = 0.f, PrevR = 0.f, MaxToneXfStep = 0.f;
            bool bToneXfFin = true;
            double Phase = 0.0;
            for (int32 B = 0; B < 256; ++B)
            {
                const float Blend = 0.5f - 0.5f * FMath::Cos(2.f * UE_PI * float(B) / 128.f);
                XfConv.SetProfileAndBlend(EVehicleProfile::GT3_V10, Blend);
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    const float S = 0.45f * FMath::Sin(float(Phase));
                    Phase += 2.0 * UE_DOUBLE_PI * 440.0 / double(Rate);
                    BL[I] = S; BR[I] = S;
                }
                XfConv.ProcessBlock(BL, BR, SubBlockMax);
                for (int32 I = 0; I < SubBlockMax; ++I)
                {
                    if (!FMath::IsFinite(BL[I]) || !FMath::IsFinite(BR[I])) { bToneXfFin = false; continue; }
                    if (B >= 16)
                    {
                        MaxToneXfStep = FMath::Max(MaxToneXfStep, FMath::Max(FMath::Abs(BL[I] - PrevL), FMath::Abs(BR[I] - PrevR)));
                    }
                    PrevL = BL[I]; PrevR = BR[I];
                }
            }
            AddInfo(FString::Printf(TEXT("T3c Pure-Tone IR Crossfade (0<->1): MaxStep=%.4f (<0.08)"), MaxToneXfStep));
            TestTrue(TEXT("T3c: Partitioned 2048-tap IR crossfade is strictly click-free on smooth tone"),
                bToneXfFin && MaxToneXfStep < 0.08f);
        }

        // Live 6-camera PerspectiveWeights crossfade (Close -> Hood -> Onboard -> Roof -> Bumper -> Far) vs static baseline
        auto RunCameraSeq = [&](bool bSwitch) -> FWaveBMetrics
        {
            FVoice VXfade(Rate);
            TArray<float> Buf;
            Buf.SetNumZeroed(512 * 2);
            const EAudioCameraMode CamSeq[6] = {
                EAudioCameraMode::Close, EAudioCameraMode::Hood, EAudioCameraMode::Onboard,
                EAudioCameraMode::Roof,  EAudioCameraMode::Bumper, EAudioCameraMode::Far
            };
            FWaveBMetrics Out;
            float PrevL = 0.f, PrevR = 0.f;
            for (int32 C = 0; C < 6; ++C)
            {
                TourSound::FFrame F = MakeGt3Frame(200.f, EVehicleProfile::GT3_V10);
                F.CameraMode = bSwitch ? CamSeq[C] : EAudioCameraMode::Close;
                F.BusSoloMask = uint16(BusBit(EAudioBus::EgoPowertrain));
                for (int32 B = 0; B < 24; ++B)
                {
                    VXfade.Render(F, Buf.GetData(), 512);
                    for (int32 I = 0; I < 512; ++I)
                    {
                        const float L = Buf[I * 2], R = Buf[I * 2 + 1];
                        if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { Out.bAllFinite = false; continue; }
                        Out.Peak = FMath::Max(Out.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));
                        if (C > 0 || B >= 8)
                        {
                            Out.MaxStep = FMath::Max(Out.MaxStep, double(FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR))));
                        }
                        PrevL = L; PrevR = R;
                    }
                }
            }
            return Out;
        };
        const FWaveBMetrics StaticCamM = RunCameraSeq(false);
        const FWaveBMetrics XfadeCamM  = RunCameraSeq(true);
        AddInfo(FString::Printf(TEXT("T3c Live 6-Camera IR Crossfade: MaxStep=%.4f (static=%.4f) Peak=%.3f"),
            XfadeCamM.MaxStep, StaticCamM.MaxStep, XfadeCamM.Peak));
        TestTrue(TEXT("T3c: 6-camera PerspectiveWeights IR crossfading stays click-free vs static baseline"),
            XfadeCamM.bAllFinite && XfadeCamM.Peak < 0.885 && XfadeCamM.MaxStep <= StaticCamM.MaxStep * 1.25 + 0.04);
    }

    // -------------------------------------------------------------------------
    // T4: Worst-Case 12-Car Wet Spa CPU Benchmark (Hard Ceiling <= 0.450 ms/512f)
    // -------------------------------------------------------------------------
    {
        FVoice V(Rate);
        TourSound::FFrame F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Onboard;
        F.AudioOutputMode = static_cast<uint8>(EAudioOutputMode::Headphones);
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.RainIntensity = 0.90f;
        F.TrackWetnessGlobal = 0.85f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.7f;
        F.ZoneWallWeight = 0.4f;
        F.LeftWallDistanceM = 2.8f;
        F.RightWallDistanceM = 5.2f;
        F.WallDistanceM = 2.8f;
        F.WallPan = -0.6f;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 0.85f;
            F.Wheel.WheelWaterDepthMm[W] = 2.8f;
            F.Wheel.SlipAngleRad[W] = 0.08f;
            F.Wheel.DriftIntensity[W] = 0.35f;
        }
        F.NumRivals = MaxRivals; // 4 Hero (full 4-stage Binaural HRTF + Woodworth-Kuhn ITD + wall slap) + 3 Mid-Field
        const EVehicleProfile RivalProfs[MaxRivals] = {
            EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S,
            EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG
        };
        for (int32 R = 0; R < MaxRivals; ++R)
        {
            FRivalFrame& RF = F.RivalSlots[R];
            RF.CarIndex = R + 1;
            RF.Profile = RivalProfs[R];
            RF.DistanceM = 5.5f + 10.f * float(R);
            RF.Pan = (R & 1) ? 0.65f : -0.65f;
            RF.FrontDot = (R < 2) ? 0.60f : -0.50f;
            RF.ElevationDot = (R == 0) ? 0.25f : 0.f;
            RF.ExhaustDot = (R < 2) ? 0.80f : -0.50f;
            RF.SpeedKph = 210.f;
            RF.Rpm = 7000.f + 200.f * float(R % 3);
            RF.Throttle = 0.90f;
            RF.EngineTorqueNorm = 0.86f;
            RF.WetSpray = 0.80f;
            RF.WallDistM = (R < MaxHeroRivals) ? (2.4f + 1.2f * float(R)) : 100.f;
            RF.WallPan = RF.Pan;
        }
        F.DistantPackBed.CarCount = 5u;
        F.DistantPackBed.Energy = 1.4f;
        F.DistantPackBed.EnergyL = 0.75f;
        F.DistantPackBed.EnergyR = 0.65f;
        F.DistantPackBed.MeanRpm = 6700.f;
        F.DistantPackBed.MeanLoad = 0.85f;
        F.DistantPackBed.MeanDistM = 72.f;
        F.DistantPackBed.MeanWetSpray = 0.75f;

        TArray<float> Buf;
        Buf.SetNumZeroed(512 * 2);
        for (int32 W = 0; W < 32; ++W) V.Render(F, Buf.GetData(), 512);

        const int32 BenchBlocks = 256;
        const double T0 = FPlatformTime::Seconds();
        double Peak = 0.0;
        bool bFinite = true;
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            V.Render(F, Buf.GetData(), 512);
            for (int32 I = 0; I < 1024; ++I)
            {
                if (!FMath::IsFinite(Buf[I])) bFinite = false;
                Peak = FMath::Max(Peak, double(FMath::Abs(Buf[I])));
            }
        }
        const double ElapsedMsPer512 = ((FPlatformTime::Seconds() - T0) * 1000.0) / double(BenchBlocks);
        AddInfo(FString::Printf(TEXT("Audio 4.0B Worst-Case 12-Car Wet Spa CPU: %.4f ms/512f (hard ceiling <= 0.450 ms, target <= 0.410 ms, peak=%.3f, sizeof(FVoice)=%llu B)"),
            ElapsedMsPer512, Peak, uint64(sizeof(FVoice))));
        TestTrue(FString::Printf(TEXT("T4: Worst-case 12-car Wet Spa CPU <= 0.450 ms/512f (actual %.4f ms, peak=%.3f)"), ElapsedMsPer512, Peak),
            bFinite && Peak <= 0.995 && ElapsedMsPer512 <= 0.450);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40WaveBAfterCaptureTest, "UnrealTour.Audio.Audio40WaveBAfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40WaveBAfterCaptureTest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveBTestDetail;

    FString OutDir;
    if (!FParse::Value(FCommandLine::Get(), TEXT("TourAudio40BCaptureDir="), OutDir) || OutDir.IsEmpty())
    {
        AddInfo(TEXT("Audio40WaveBAfterCapture skipped (pass -TourAudio40BCaptureDir=<dir> to write 48 kHz audition WAVs)."));
        return true;
    }
    IFileManager::Get().MakeDirectory(*OutDir, true);

    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    auto FinalizeAndWrite = [&](const TCHAR* Name, const TArray<float>& InterleavedFloat)
    {
        const int32 TotalFrames = InterleavedFloat.Num() / 2;
        TArray<int16> Pcm;
        Pcm.Reserve(TotalFrames * 2);
        double SumL2 = 0.0, SumR2 = 0.0, SumLR = 0.0, SumDc = 0.0, PeakAbs = 0.0;
        bool bAllFinite = true;
        for (int32 I = 0; I < TotalFrames; ++I)
        {
            const float L = InterleavedFloat[I * 2];
            const float R = InterleavedFloat[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { bAllFinite = false; }
            const float CL = FMath::IsFinite(L) ? FMath::Clamp(L, -1.f, 1.f) : 0.f;
            const float CR = FMath::IsFinite(R) ? FMath::Clamp(R, -1.f, 1.f) : 0.f;
            SumL2 += double(CL) * double(CL);
            SumR2 += double(CR) * double(CR);
            SumLR += double(CL) * double(CR);
            SumDc += 0.5 * (double(CL) + double(CR));
            PeakAbs = FMath::Max(PeakAbs, double(FMath::Max(FMath::Abs(CL), FMath::Abs(CR))));
            Pcm.Add(int16(FMath::Clamp(FMath::RoundToInt(CL * 32767.f), -32768, 32767)));
            Pcm.Add(int16(FMath::Clamp(FMath::RoundToInt(CR * 32767.f), -32768, 32767)));
        }
        const FString FilePath = FPaths::Combine(OutDir, FString::Printf(TEXT("%s.wav"), Name));
        WriteStereoWav48k(FilePath, Pcm, Rate);
        const double Rms = FMath::Sqrt(0.5 * (SumL2 + SumR2) / double(FMath::Max(TotalFrames, 1)));
        const double RmsDb = 20.0 * FMath::LogX(10.0, FMath::Max(Rms, 1e-9));
        const double PeakDb = 20.0 * FMath::LogX(10.0, FMath::Max(PeakAbs, 1e-9));
        const double DcAbs = FMath::Abs(SumDc / double(FMath::Max(TotalFrames, 1)));
        const double Corr = SumLR / FMath::Sqrt(FMath::Max(SumL2 * SumR2, 1e-24));
        AddInfo(FString::Printf(TEXT("WAV %s.wav | rms=%.1f dBFS | pk=%.1f dBFS (%.3f) | dc=%.5f | corrLR=%.3f"),
            Name, RmsDb, PeakDb, PeakAbs, DcAbs, Corr));
        TestTrue(FString::Printf(TEXT("Audition WAV %s clean & finite"), Name), bAllFinite && PeakAbs <= 0.995 && DcAbs < 0.003);
    };

    auto RenderClip = [&](const TCHAR* Name, double DurationSec, TFunctionRef<void(TourSound::FFrame&, double)> UpdateFn)
    {
        FVoice V{float(Rate)};
        const int32 TotalFrames = int32(DurationSec * double(Rate));
        TArray<float> AllFloat;
        AllFloat.SetNumZeroed(TotalFrames * 2);
        int32 Rendered = 0;
        while (Rendered < TotalFrames)
        {
            const int32 N = FMath::Min(Blk, TotalFrames - Rendered);
            const double T = double(Rendered) / double(Rate);
            TourSound::FFrame F = MakeGt3Frame(195.f, EVehicleProfile::GT3_V10);
            UpdateFn(F, T);
            V.Render(F, AllFloat.GetData() + Rendered * 2, N);
            Rendered += N;
        }
        FinalizeAndWrite(Name, AllFloat);
    };

    // 01 & 02: Headphones Ear-Independent HRTF vs Speakers Pure-ILD on 360-deg Hero Orbit + Close Overtake
    auto SetupOrbitAndOvertake = [](TourSound::FFrame& F, double T, EAudioOutputMode OutMode)
    {
        F = MakeGt3Frame(195.f, EVehicleProfile::GT3_V10);
        F.Engine = 0.25f; F.Tires = 0.15f; F.Wind = 0.15f; F.Ambience = 0.35f; F.Rivals = 1.0f;
        F.CameraMode = EAudioCameraMode::Close;
        F.AudioOutputMode = static_cast<uint8>(OutMode);
        F.NumRivals = 1;
        FRivalFrame& RF = F.RivalSlots[0];
        RF = {};
        RF.CarIndex = 7;
        RF.Profile = EVehicleProfile::GT3_Flat6;
        if (T < 3.5)
        {
            // 360-deg horizontal orbit @ 6.5 m (front -> right -> rear -> left -> front)
            const float Az = float((T / 3.5) * 2.0 * UE_DOUBLE_PI);
            RF.DistanceM = 6.5f;
            RF.Pan = FMath::Sin(Az);
            RF.FrontDot = FMath::Cos(Az);
            RF.ElevationDot = 0.0f;
            RF.ExhaustDot = 0.45f;
            RF.RadialVelMps = 0.0f;
        }
        else
        {
            // Door-to-door high-speed right-side overtake (-30 m rear -> +30 m front in 2.5 s)
            const float U = float((T - 3.5) / 2.5);
            const float RelX = FMath::Lerp(-28.f, +28.f, U);
            const float RelY = 3.2f;
            const float Dist = FMath::Sqrt(RelX * RelX + RelY * RelY);
            RF.DistanceM = Dist;
            RF.Pan = FMath::Clamp(RelY / FMath::Max(Dist, 1.5f), -1.f, 1.f);
            RF.FrontDot = FMath::Clamp(RelX / FMath::Max(Dist, 1.5f), -1.f, 1.f);
            RF.ExhaustDot = (RelX > 0.f) ? 0.85f : -0.65f;
            RF.RadialVelMps = -22.f * RF.FrontDot;
        }
        RF.SpeedKph = 215.f;
        RF.Rpm = 7800.f;
        RF.RedlineRpm = 9250.f;
        RF.Throttle = 0.95f;
        RF.EngineTorqueNorm = 0.92f;
        RF.Gear = 4;
        RF.bPhysicsGearbox = true;
    };
    RenderClip(TEXT("01_Hrtf_Headphones_360Orbit_and_Overtake"), 6.0, [&](TourSound::FFrame& F, double T){ SetupOrbitAndOvertake(F, T, EAudioOutputMode::Headphones); });
    RenderClip(TEXT("02_Hrtf_Speakers_360Orbit_and_Overtake"),   6.0, [&](TourSound::FFrame& F, double T){ SetupOrbitAndOvertake(F, T, EAudioOutputMode::Speakers); });

    // 03: Elevation sweep (Below -> Horizon -> Overhead Suzuka Overpass) in Headphones mode
    RenderClip(TEXT("03_Hrtf_Elevation_Overpass_Headphones"), 5.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeGt3Frame(185.f, EVehicleProfile::GT3_V10);
        F.Engine = 0.20f; F.Tires = 0.15f; F.Wind = 0.15f; F.Ambience = 0.30f; F.Rivals = 1.0f;
        F.AudioOutputMode = static_cast<uint8>(EAudioOutputMode::Headphones);
        F.NumRivals = 1;
        FRivalFrame& RF = F.RivalSlots[0];
        RF = {};
        RF.CarIndex = 8;
        RF.Profile = EVehicleProfile::GT3_V10;
        const float Elev = FMath::Lerp(-0.75f, +0.92f, float(FMath::Clamp(T / 5.0, 0.0, 1.0)));
        RF.DistanceM = 8.5f;
        RF.Pan = 0.15f;
        RF.FrontDot = FMath::Sqrt(FMath::Max(1.f - Elev * Elev, 0.04f)) * 0.6f;
        RF.ElevationDot = Elev;
        RF.ExhaustDot = 0.55f;
        RF.SpeedKph = 210.f;
        RF.Rpm = 7900.f;
        RF.Throttle = 0.94f;
        RF.EngineTorqueNorm = 0.90f;
        RF.Gear = 4;
        RF.bPhysicsGearbox = true;
    });

    // 04 & 05: Onboard 2048-tap Modal IR vs Legacy 256-tap Synthetic FIR (Before/After direct A/B)
    // 06 & 07: Close Chase 2048-tap Modal IR vs Legacy 128-tap Synthetic FIR (Before/After direct A/B)
    {
        auto RenderIrAfter = [&](const TCHAR* Name, EAudioCameraMode Mode)
        {
            uint32 BfSeq = 0u;
            RenderClip(Name, 5.0, [&](TourSound::FFrame& F, double T)
            {
                const float U = float(FMath::Clamp(T / 5.0, 0.0, 1.0));
                F = MakeGt3Frame(155.f + 95.f * U, EVehicleProfile::GT3_V10);
                F.CameraMode = Mode;
                F.Rpm = (T < 2.2) ? FMath::Lerp(4800.f, 8350.f, float(T / 2.2))
                    : ((T < 3.8) ? FMath::Lerp(6100.f, 8450.f, float((T - 2.2) / 1.6))
                    : FMath::Lerp(8200.f, 5200.f, float((T - 3.8) / 1.2)));
                F.Gear = (T < 2.2) ? 3 : ((T < 3.8) ? 4 : 3);
                F.Throttle = (T < 3.8) ? 0.96f : 0.0f;
                F.EngineThrottleActual = F.Throttle;
                F.EngineTorqueNorm = (T < 3.8) ? 0.92f : 0.04f;
                F.SignedDrivelineTorqueNorm = (T < 3.8) ? 0.88f : -0.58f;
                F.ExhaustHeat = 0.88f;
                const uint32 WantBf = (T >= 4.0) ? 2u : ((T >= 2.25) ? 1u : 0u);
                if (WantBf > BfSeq)
                {
                    BfSeq = WantBf;
                    F.BackfireEventId = BfSeq;
                    F.BackfireTriggerKind = (BfSeq == 1u) ? 1u : 3u;
                    F.BackfireIntensity = 1.0f;
                }
            });
        };
        RenderIrAfter(TEXT("04_PartitionedIR_2048tap_Onboard_Gt3V10"),    EAudioCameraMode::Onboard);
        RenderIrAfter(TEXT("06_PartitionedIR_2048tap_CloseChase_Gt3V10"), EAudioCameraMode::Close);

        // Direct isolated A/B impulse-convolved powertrain reference:
        // Compare identical dry GT3 V10 combustion waveguide passed through Legacy 128/256-tap FIR vs 2048-tap Modal IR!
        auto RenderDirectConvolverAB = [&](const TCHAR* Name, bool bInterior, bool bUseLegacy256)
        {
            FCombustionWaveguideVoice Wg;
            Wg.Reset(0x952ce931u);
            Wg.EnsureConfigured(EVehicleProfile::GT3_V10, float(Rate));
            FShortFirConvolver64 LegacyFir;
            LegacyFir.Reset();
            LegacyFir.SetKernel(EVehicleProfile::GT3_V10, bInterior ? 1.f : 0.f);
            FPartitionedIrConvolver PartIr;
            PartIr.Reset();
            PartIr.SetProfileAndBlend(EVehicleProfile::GT3_V10, bInterior ? 1.f : 0.f);

            constexpr double Dur = 4.0;
            const int32 TotalFrames = int32(Dur * double(Rate));
            TArray<float> AllFloat;
            AllFloat.SetNumZeroed(TotalFrames * 2);
            float ExhL[SubBlockMax], ExhR[SubBlockMax], InL[SubBlockMax], InR[SubBlockMax], GbL[SubBlockMax], GbR[SubBlockMax];
            int32 Done = 0;
            while (Done < TotalFrames)
            {
                const int32 N = FMath::Min(SubBlockMax, TotalFrames - Done);
                const float T = float(Done) / float(Rate);
                FCombustionSubBlockParams P;
                P.SampleRate = float(Rate);
                P.Rpm = (T < 2.0f) ? FMath::Lerp(4600.f, 8350.f, T * 0.5f) : FMath::Lerp(8200.f, 5000.f, (T - 2.0f) * 0.5f);
                P.IdleRpm = 1050.f; P.RedlineRpm = 8600.f;
                P.Throttle = (T < 2.0f) ? 0.95f : 0.0f;
                P.Load = (T < 2.0f) ? 0.92f : 0.04f;
                P.Overrun = (T < 2.0f) ? 0.0f : 0.85f;
                P.ExhaustHeat = 0.88f;
                P.HoodAmt = bInterior ? 1.f : 0.f;
                P.bTriggerUpshiftBang = (Done == int32(1.95f * Rate));
                Wg.RenderEgoSubBlock(EVehicleProfile::GT3_V10, P, ExhL, ExhR, InL, InR, GbL, GbR, N);
                if (bUseLegacy256) LegacyFir.ProcessBlock(ExhL, ExhR, N);
                else               PartIr.ProcessBlock(ExhL, ExhR, N);
                for (int32 I = 0; I < N; ++I)
                {
                    AllFloat[(Done + I) * 2]     = FMath::Clamp(ExhL[I] * 0.45f, -0.95f, 0.95f);
                    AllFloat[(Done + I) * 2 + 1] = FMath::Clamp(ExhR[I] * 0.45f, -0.95f, 0.95f);
                }
                Done += N;
            }
            FinalizeAndWrite(Name, AllFloat);
        };
        RenderDirectConvolverAB(TEXT("05_AB_LegacyFIR_256tap_Onboard_Direct"),        true,  true);
        RenderDirectConvolverAB(TEXT("05_AB_PartitionedIR_2048tap_Onboard_Direct"),   true,  false);
        RenderDirectConvolverAB(TEXT("07_AB_LegacyFIR_128tap_CloseChase_Direct"),     false, true);
        RenderDirectConvolverAB(TEXT("07_AB_PartitionedIR_2048tap_CloseChase_Direct"),false, false);
    }

    // 08: Smooth click-free 6-camera PerspectiveWeights IR crossfade
    RenderClip(TEXT("08_PartitionedIR_CameraCrossfade_All6Cams"), 6.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeGt3Frame(205.f, EVehicleProfile::GT3_V10);
        F.Rpm = 7200.f;
        const EAudioCameraMode Modes[6] = {
            EAudioCameraMode::Close, EAudioCameraMode::Hood, EAudioCameraMode::Onboard,
            EAudioCameraMode::Roof,  EAudioCameraMode::Bumper, EAudioCameraMode::Far
        };
        F.CameraMode = Modes[FMath::Clamp(int32(T), 0, 5)];
    });

    // 09: All 5 GT3 Cars Onboard 2048-tap Interior Carbon Cabin Showcase
    RenderClip(TEXT("09_PartitionedIR_5GT3_InteriorShowcase"), 7.5, [](TourSound::FFrame& F, double T)
    {
        const EVehicleProfile Profs[5] = {
            EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        const int32 Idx = FMath::Clamp(int32(T / 1.5), 0, 4);
        const float LocalU = float(FMath::Fmod(T, 1.5) / 1.5);
        F = MakeGt3Frame(175.f + 55.f * LocalU, Profs[Idx]);
        F.CameraMode = EAudioCameraMode::Onboard;
        F.Rpm = FMath::Lerp(5200.f, (Profs[Idx] == EVehicleProfile::GT3_V8_AMG || Profs[Idx] == EVehicleProfile::GT3_TurboI6_BmwM4) ? 7000.f : 8300.f, LocalU);
        F.TurboBoost = (Profs[Idx] == EVehicleProfile::GT3_TurboI6_BmwM4 || Profs[Idx] == EVehicleProfile::GT3_TurboV8_McLaren720S) ? 0.85f : 0.f;
    });

    // 10 & 11: Full 12-Car Wet Spa Pack (Headphones vs Speakers) with Audio 4.0B HRTF + 2048-tap IR
    auto SetupWetSpa12Car = [](TourSound::FFrame& F, double T, EAudioOutputMode OutMode)
    {
        F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Onboard;
        F.AudioOutputMode = static_cast<uint8>(OutMode);
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.RainIntensity = 0.85f;
        F.TrackWetnessGlobal = 0.85f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.65f;
        F.ZoneWallWeight = 0.45f;
        F.LeftWallDistanceM = 2.6f;
        F.RightWallDistanceM = 5.4f;
        F.WallDistanceM = 2.6f;
        F.WallPan = -0.6f;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 0.85f;
            F.Wheel.WheelWaterDepthMm[W] = 2.2f;
        }
        F.NumRivals = MaxRivals;
        const EVehicleProfile Prots[MaxRivals] = {
            EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S,
            EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG
        };
        const float SweepAz = float(T * 1.1);
        for (int32 R = 0; R < MaxRivals; ++R)
        {
            FRivalFrame& RF = F.RivalSlots[R];
            RF.CarIndex = R + 1;
            RF.Profile = Prots[R];
            RF.DistanceM = 6.5f + 9.5f * float(R);
            RF.Pan = (R == 0) ? FMath::Sin(SweepAz) : ((R & 1) ? 0.65f : -0.65f);
            RF.FrontDot = (R == 0) ? FMath::Cos(SweepAz) : ((R < 2) ? 0.55f : -0.50f);
            RF.ExhaustDot = (R < 2) ? 0.75f : -0.50f;
            RF.SpeedKph = 212.f;
            RF.Rpm = 7100.f + 250.f * float(R % 3);
            RF.Throttle = 0.90f;
            RF.EngineTorqueNorm = 0.86f;
            RF.WetSpray = 0.80f;
            RF.WallDistM = (R < MaxHeroRivals) ? (2.5f + 1.2f * float(R)) : 100.f;
            RF.WallPan = RF.Pan;
        }
        F.DistantPackBed.CarCount = 5u;
        F.DistantPackBed.Energy = 1.4f;
        F.DistantPackBed.EnergyL = 0.75f;
        F.DistantPackBed.EnergyR = 0.65f;
        F.DistantPackBed.MeanRpm = 6800.f;
        F.DistantPackBed.MeanLoad = 0.85f;
        F.DistantPackBed.MeanDistM = 70.f;
        F.DistantPackBed.MeanWetSpray = 0.75f;
    };
    RenderClip(TEXT("10_FullPack_12Car_WetSpa_Headphones_Audio40B"), 5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpa12Car(F, T, EAudioOutputMode::Headphones); });
    RenderClip(TEXT("11_FullPack_12Car_WetSpa_Speakers_Audio40B"),   5.0, [&](TourSound::FFrame& F, double T){ SetupWetSpa12Car(F, T, EAudioOutputMode::Speakers); });

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
