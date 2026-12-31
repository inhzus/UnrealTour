#include "TourSound.h"
#include "TourAudioBus.h"
#include "TourAudioBank.h"
#include "TourAudioCombustionWaveguide.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include <type_traits>

namespace TourAudio40WaveCTestDetail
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
    F.Rpm = (Prof == TourSound::EVehicleProfile::GT3_V8_AMG || Prof == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 6200.f : 7200.f;
    F.RedlineRpm = (Prof == TourSound::EVehicleProfile::GT3_V8_AMG) ? 7500.f
        : ((Prof == TourSound::EVehicleProfile::GT3_TurboI6_BmwM4) ? 7250.f
        : ((Prof == TourSound::EVehicleProfile::GT3_Flat6) ? 9200.f
        : ((Prof == TourSound::EVehicleProfile::GT3_TurboV8_McLaren720S) ? 8250.f : 8600.f)));
    F.Gear = 4;
    F.Throttle = 0.92f;
    F.EngineTorqueNorm = 0.88f;
    F.EngineThrottleActual = 0.92f;
    F.SignedDrivelineTorqueNorm = 0.85f;
    F.ClutchEngagement = 1.f;
    F.ExhaustHeat = 0.78f;
    F.bPhysicsGearbox = TourSound::IsGt3IceProfile(Prof);
    F.bPhysicsLimiter = false;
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

struct FWaveCMetrics
{
    double Rms = 0.0;
    double Peak = 0.0;
    double Dc = 0.0;
    double Sub250Corr = 1.0;
    double Chest600Frac = 0.0;
    double High14kDb = -100.0;
    double Lo400Share = 0.0;
    double Mid400To1500Share = 0.0;
    double Hi1500Share = 0.0;
    double Lo250Rms = 0.0;
    double RadMidHiRms = 0.0;
    double Hi1500Rms = 0.0;
    double BandDb[6] = {};
    bool bAllFinite = true;
};

static FWaveCMetrics MeasureVoice(TourSound::FVoice& Voice, const TourSound::FFrame& Frame,
    int32 WarmBlocks, int32 MeasBlocks, int32 BlockSize = 512, float Rate = 48000.f)
{
    TArray<float> Buf;
    Buf.SetNumZeroed(BlockSize * 2);
    for (int32 B = 0; B < WarmBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
    }

    FWaveCMetrics M;
    // 6-band log-spaced spectral fingerprint probes: 160, 380, 760, 1450, 2750, 4900 Hz
    static constexpr float ProbeHz[6] = { 160.f, 380.f, 760.f, 1450.f, 2750.f, 4900.f };
    TourSound::FBand Probes[6];
    for (int32 P = 0; P < 6; ++P) Probes[P].Tune(Rate, ProbeHz[P], 1.8f);

    TourAudio::FStereoBiquad Sub250Lp;
    Sub250Lp.SetLowPass(Rate, 250.f, 0.7071f);
    TourAudio::FMonoBiquad ChestLp, Lo400Lp, Lo1500Lp, RadMidHiBp;
    ChestLp.SetLowPass(Rate, 600.f, 0.7071f);
    Lo400Lp.SetLowPass(Rate, 400.f, 0.7071f);
    Lo1500Lp.SetLowPass(Rate, 1500.f, 0.7071f);
    RadMidHiBp.SetBandPass(Rate, 600.f, 5500.f);

    double SumSq = 0.0, SumMonoSq = 0.0, SumDc = 0.0;
    double SubL2 = 0.0, SubR2 = 0.0, SubLR = 0.0;
    double ChestSq = 0.0, Lo400Sq = 0.0, Lo1500Sq = 0.0, Hi1500Sq = 0.0, RadMidHiSq = 0.0, Lo250Sq = 0.0;
    double ProbeSq[6] = {};
    TArray<float> MonoCap;
    MonoCap.Reserve(MeasBlocks * BlockSize);

    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf.GetData(), BlockSize);
        for (int32 I = 0; I < BlockSize; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            if (!FMath::IsFinite(L) || !FMath::IsFinite(R)) { M.bAllFinite = false; continue; }

            const float Mono = 0.5f * (L + R);
            MonoCap.Add(Mono);
            SumSq += 0.5 * (double(L) * L + double(R) * R);
            SumMonoSq += double(Mono) * Mono;
            SumDc += double(Mono);
            M.Peak = FMath::Max(M.Peak, double(FMath::Max(FMath::Abs(L), FMath::Abs(R))));

            float SL = L, SR = R;
            Sub250Lp.Process(SL, SR);
            SubL2 += double(SL) * SL;
            SubR2 += double(SR) * SR;
            SubLR += double(SL) * SR;
            const float SubM = 0.5f * (SL + SR);
            Lo250Sq += double(SubM) * SubM;

            const float Ch = ChestLp.Process(Mono);
            ChestSq += double(Ch) * Ch;

            const float L4 = Lo400Lp.Process(Mono);
            const float L15 = Lo1500Lp.Process(Mono);
            const float M4_15 = L15 - L4;
            const float H15 = Mono - L15;
            Lo400Sq += double(L4) * L4;
            Lo1500Sq += double(M4_15) * M4_15;
            Hi1500Sq += double(H15) * H15;

            const float RMH = RadMidHiBp.Process(Mono);
            RadMidHiSq += double(RMH) * RMH;

            for (int32 P = 0; P < 6; ++P)
            {
                const float VP = Probes[P].Tick(Mono);
                ProbeSq[P] += double(VP) * VP;
            }
        }
    }

    const double N = double(FMath::Max(MeasBlocks * BlockSize, 1));
    M.Rms = FMath::Sqrt(SumSq / N);
    M.Dc = FMath::Abs(SumDc / N);
    M.Sub250Corr = SubLR / FMath::Sqrt(FMath::Max(SubL2 * SubR2, 1e-24));
    M.Chest600Frac = ChestSq / FMath::Max(SumMonoSq, 1e-18);

    // Exact 4096-pt Hann-windowed radix-2 FFT for true >14 kHz ultrasonic aliasing floor (zero filter-skirt leakage)
    M.High14kDb = -100.0;
    constexpr int32 FftN = 4096;
    if (MonoCap.Num() >= FftN)
    {
        TArray<double> Re, Im;
        Re.SetNumZeroed(FftN);
        Im.SetNumZeroed(FftN);
        const int32 Start = (MonoCap.Num() - FftN) / 2;
        for (int32 I = 0; I < FftN; ++I)
        {
            const double Win = 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(FftN - 1)));
            Re[I] = double(MonoCap[Start + I]) * Win;
        }
        for (int32 I = 1, J = 0; I < FftN; ++I)
        {
            int32 Bit = FftN >> 1;
            for (; J & Bit; Bit >>= 1) J ^= Bit;
            J ^= Bit;
            if (I < J) { Swap(Re[I], Re[J]); Swap(Im[I], Im[J]); }
        }
        for (int32 Len = 2; Len <= FftN; Len <<= 1)
        {
            const double Ang = -2.0 * UE_DOUBLE_PI / double(Len);
            const double WLR = FMath::Cos(Ang), WLI = FMath::Sin(Ang);
            for (int32 I = 0; I < FftN; I += Len)
            {
                double WR = 1.0, WI = 0.0;
                for (int32 J = 0; J < Len / 2; ++J)
                {
                    const double UR = Re[I + J], UI = Im[I + J];
                    const double VR = Re[I + J + Len / 2] * WR - Im[I + J + Len / 2] * WI;
                    const double VI = Re[I + J + Len / 2] * WI + Im[I + J + Len / 2] * WR;
                    Re[I + J] = UR + VR; Im[I + J] = UI + VI;
                    Re[I + J + Len / 2] = UR - VR; Im[I + J + Len / 2] = UI - VI;
                    const double NWR = WR * WLR - WI * WLI;
                    WI = WR * WLI + WI * WLR;
                    WR = NWR;
                }
            }
        }
        double TotPwr = 0.0, Hi14kPwr = 0.0;
        const double BinHz = double(Rate) / double(FftN);
        for (int32 K = 1; K < FftN / 2; ++K)
        {
            const double Pwr = Re[K] * Re[K] + Im[K] * Im[K];
            const double Hz = double(K) * BinHz;
            if (Hz >= 30.0) TotPwr += Pwr;
            if (Hz >= 14000.0) Hi14kPwr += Pwr;
        }
        M.High14kDb = 10.0 * FMath::LogX(10.0, FMath::Max(Hi14kPwr, 1e-24) / FMath::Max(TotPwr, 1e-24));
    }
    const double TotSplit = FMath::Max(Lo400Sq + Lo1500Sq + Hi1500Sq, 1e-18);
    M.Lo400Share = Lo400Sq / TotSplit;
    M.Mid400To1500Share = Lo1500Sq / TotSplit;
    M.Hi1500Share = Hi1500Sq / TotSplit;
    M.Lo250Rms = FMath::Sqrt(Lo250Sq / N);
    M.RadMidHiRms = FMath::Sqrt(RadMidHiSq / N);
    M.Hi1500Rms = FMath::Sqrt(Hi1500Sq / N);

    // Normalized spectral shape in dB relative to total mono RMS
    const double RefRms = FMath::Max(FMath::Sqrt(SumMonoSq / N), 1e-9);
    for (int32 P = 0; P < 6; ++P)
    {
        M.BandDb[P] = 20.0 * FMath::LogX(10.0, FMath::Max(FMath::Sqrt(ProbeSq[P] / N), 1e-9) / RefRms);
    }
    return M;
}

static double SpectralShapeRmseDb(const FWaveCMetrics& A, const FWaveCMetrics& B)
{
    double SumSq = 0.0;
    for (int32 P = 0; P < 6; ++P)
    {
        const double D = A.BandDb[P] - B.BandDb[P];
        SumSq += D * D;
    }
    return FMath::Sqrt(SumSq / 6.0);
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40WaveCTest, "UnrealTour.Audio.Audio40WaveC",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40WaveCTest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveCTestDetail;

    constexpr float Rate = 48000.f;

    // -------------------------------------------------------------------------
    // T0: Zero-Heap POD Invariants, NumSampleIds == 90, <= 4 MB Ambience Budget, SU7 EV Untouched
    // -------------------------------------------------------------------------
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FDistantPackBedFrame>, "FDistantPackBedFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FWaveguidePrimary4Simd>, "FWaveguidePrimary4Simd must be lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FCombustionWaveguideVoice>, "FCombustionWaveguideVoice must be lock-free POD");
    static_assert(TourSound::NumSampleIds == 90, "NumSampleIds must be 90 after Audio 4.0C");

    const TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Bank = FSampleBank::Get();
    TestEqual(TEXT("T0: NumSampleIds == 90"), NumSampleIds, 90);
    TestTrue(TEXT("T0: Complete 90-sample bank loaded cleanly off audio thread"),
        Bank->IsComplete() && Bank->LoadedCount == 90);

    // Verify disk budget strictly <= 4 MB across all 4 circuit ambience WAV stems
    {
        const FString SampleDir = FPaths::Combine(FPaths::ProjectContentDir(), TEXT("Audio"), TEXT("Samples"));
        const TCHAR* StemFiles[4] = {
            TEXT("amb_silverstone_airfield.wav"),
            TEXT("amb_spa_ardennes.wav"),
            TEXT("amb_suzuka_coastal.wav"),
            TEXT("amb_monza_parkland.wav")
        };
        int64 TotalStemBytes = 0;
        for (int32 K = 0; K < 4; ++K)
        {
            const int64 Sz = IFileManager::Get().FileSize(*FPaths::Combine(SampleDir, StemFiles[K]));
            TestTrue(FString::Printf(TEXT("T0: Stem %s present on disk (%lld B)"), StemFiles[K], Sz), Sz > 100000);
            if (Sz > 0) TotalStemBytes += Sz;
        }
        AddInfo(FString::Printf(TEXT("T0 Circuit Ambience Disk Footprint: %lld bytes (%.3f MiB / %.3f MB <= 4.0 MB budget)"),
            TotalStemBytes, double(TotalStemBytes) / (1024.0 * 1024.0), double(TotalStemBytes) / 1000000.0));
        TestTrue(TEXT("T0: Combined 4-circuit ambience stems disk budget <= 4 MB"),
            TotalStemBytes > 0 && TotalStemBytes <= 4000000);
    }

    // Verify Xiaomi SU7 Ultra EV 100% untouched
    {
        FVoice VEv(Rate);
        TourSound::FFrame FEv = MakeGt3Frame(190.f, EVehicleProfile::EV_SU7Ultra);
        FEv.MotorRpm = 15500.f; FEv.MotorLoad = 0.85f;
        const FWaveCMetrics EvM = MeasureVoice(VEv, FEv, 14, 24);
        TestTrue(TEXT("T0: SU7 Ultra EV untouched on legacy <= 256-tap FIR with 0 combustion cuts"),
            EvM.bAllFinite && EvM.Rms > 0.01 && EvM.Peak < 0.885 &&
            VEv.GetActiveIrTaps() <= 256 && VEv.GetPerCylinderCutCount() == 0u);
    }

    // -------------------------------------------------------------------------
    // T1: Multi-Runner Primary-Junction Topology Differentiation (All 5 Combustion GT3 Cars)
    // -------------------------------------------------------------------------
    {
        const EVehicleProfile Gt3Profs[5] = {
            EVehicleProfile::GT3_V10,
            EVehicleProfile::GT3_Flat6,
            EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4,
            EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        const EHeaderTopology ExpectedTopo[5] = {
            EHeaderTopology::V10_5Into1DualBank,
            EHeaderTopology::Flat6_3Into1EqualLength,
            EHeaderTopology::CrossPlaneV8_4Into2Into1,
            EHeaderTopology::TurboI6_3Into1TurboCollector,
            EHeaderTopology::TurboFlatV8_ShortRunner
        };
        const TCHAR* CarNames[5] = { TEXT("HuracanV10"), TEXT("Porsche992"), TEXT("AmgV8"), TEXT("BmwM4"), TEXT("McLaren720S") };

        FWaveCMetrics CarM[5];
        float DelayA[5] = {};
        float DelayB[5] = {};

        for (int32 C = 0; C < 5; ++C)
        {
            FVoice V(Rate);
            TourSound::FFrame F = MakeGt3Frame(210.f, Gt3Profs[C]);
            F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 0.f;
            if (Gt3Profs[C] == EVehicleProfile::GT3_TurboI6_BmwM4 || Gt3Profs[C] == EVehicleProfile::GT3_TurboV8_McLaren720S)
                F.TurboBoost = 0.85f;
            CarM[C] = MeasureVoice(V, F, 32, 64);
            DelayA[C] = V.GetWaveguidePrimaryDelaySamplesA();
            DelayB[C] = V.GetWaveguidePrimaryDelaySamplesB();

            TestEqual(FString::Printf(TEXT("T1: %s uses expected physical header topology"), CarNames[C]),
                static_cast<int32>(V.GetActiveHeaderTopology()), static_cast<int32>(ExpectedTopo[C]));
            AddInfo(FString::Printf(TEXT("T1 %s: PrimDelay A/B=%.1f/%.1f smp | Rms=%.4f Peak=%.4f |DC|=%.5f Sub250=%+.3f Chest=%.1f%% >14k=%.1f dB"),
                CarNames[C], DelayA[C], DelayB[C], CarM[C].Rms, CarM[C].Peak, CarM[C].Dc, CarM[C].Sub250Corr, CarM[C].Chest600Frac * 100.0, CarM[C].High14kDb));

            TestTrue(FString::Printf(TEXT("T1: %s finite, headroom, DC, phase & aliasing clean"), CarNames[C]),
                CarM[C].bAllFinite && CarM[C].Rms > 0.04 && CarM[C].Peak < 0.885 &&
                CarM[C].Dc < 0.0005 && CarM[C].Sub250Corr >= 0.88 && CarM[C].High14kDb <= -44.0);
        }

        // Physical runner length topology checks:
        // Equal-length Porsche 992 (< 2.0 smp delta) vs AMG 4-into-2-into-1 Tri-Y (> 10.0 smp delta)
        // Ordering: McLaren short-runner < BMW M4 < Porsche 992 < Huracan 5-into-1 < AMG long Tri-Y
        TestTrue(TEXT("T1: Porsche 992 3-into-1 headers are equal-length (|DelayB-DelayA| < 2.0 smp)"),
            FMath::Abs(DelayB[1] - DelayA[1]) < 2.0f);
        TestTrue(TEXT("T1: AMG GT3 Evo 4-into-2-into-1 Tri-Y headers have pronounced asymmetry (|DelayB-DelayA| > 10.0 smp)"),
            FMath::Abs(DelayB[2] - DelayA[2]) > 10.0f);
        TestTrue(TEXT("T1: Primary runner lengths follow physical engine packaging (720S < M4 < 992 < Huracan < AMG)"),
            DelayA[4] < DelayA[3] && DelayA[3] < DelayA[1] && DelayA[1] < DelayA[0] && DelayA[0] < DelayA[2]);

        // Verify all 10 car pairs remain spectrally distinct (>= 1.2 dB normalized 6-band RMSE)
        double MinPairRmse = 999.0;
        for (int32 I = 0; I < 5; ++I)
        {
            for (int32 J = I + 1; J < 5; ++J)
            {
                const double Rmse = SpectralShapeRmseDb(CarM[I], CarM[J]);
                MinPairRmse = FMath::Min(MinPairRmse, Rmse);
            }
        }
        AddInfo(FString::Printf(TEXT("T1 Pairwise 5-GT3 Spectral Differentiation Min RMSE: %.2f dB (>= 1.20 dB)"), MinPairRmse));
        TestTrue(TEXT("T1: All 5 GT3 combustion topologies are pairwise spectrally distinct (>= 1.2 dB)"), MinPairRmse >= 1.2);

        // Regression Guard: Stale bPhysicsLimiter=true far below redline must NEVER chop cylinders;
        // real redline bPhysicsLimiter=true must still engage per-cylinder limiter cuts cleanly.
        {
            FVoice VLimGuard(Rate);
            TourSound::FFrame FMid = MakeGt3Frame(165.f, EVehicleProfile::GT3_V10);
            FMid.Rpm = 5600.f;
            FMid.bPhysicsLimiter = true; // Simulated stale flag below redline
            FMid.Tires = 0.f; FMid.Wind = 0.f; FMid.Brakes = 0.f; FMid.Ambience = 0.f;
            MeasureVoice(VLimGuard, FMid, 8, 16);
            const uint64 CutsMid = VLimGuard.GetPerCylinderCutCount();
            const float LimMid = VLimGuard.GetLimiterCut();

            TourSound::FFrame FRed = FMid;
            FRed.Rpm = 8580.f;
            MeasureVoice(VLimGuard, FRed, 4, 16);
            const uint64 CutsRed = VLimGuard.GetPerCylinderCutCount();
            TestTrue(FString::Printf(TEXT("T1: Defensive rev-limiter guard blocks stale mid-RPM cuts (midCuts=%llu lim=%.3f) and engages at redline (redCuts=%llu)"),
                CutsMid, LimMid, CutsRed),
                CutsMid == 0u && LimMid == 0.f && CutsRed > 0u);
        }

        // AMG GT3 Evo Hood clarity invariant preservation (Chest in [45%, 85%], clean phase/aliasing/DC/peak)
        {
            FVoice VAmgHood(Rate);
            TourSound::FFrame FAmg = MakeGt3Frame(215.f, EVehicleProfile::GT3_V8_AMG);
            FAmg.Hood = 1.f;
            FAmg.Tires = 0.f; FAmg.Wind = 0.f; FAmg.Brakes = 0.f; FAmg.Ambience = 0.f;
            const FWaveCMetrics MHood = MeasureVoice(VAmgHood, FAmg, 48, 96);
            AddInfo(FString::Printf(TEXT("T1 AMG Hood Clarity: Chest600=%.1f%% (45-85%%) | Peak=%.4f |DC|=%.5f Sub250=%+.3f >14k=%.1f dB"),
                MHood.Chest600Frac * 100.0, MHood.Peak, MHood.Dc, MHood.Sub250Corr, MHood.High14kDb));
            TestTrue(TEXT("T1: AMG Hood clarity & safety invariants strictly preserved"),
                MHood.bAllFinite && MHood.Chest600Frac >= 0.45 && MHood.Chest600Frac < 0.85 &&
                MHood.Peak < 0.885 && MHood.Dc < 0.0015 && MHood.Sub250Corr >= 0.85 && MHood.High14kDb <= -44.0);
        }
    }

    // -------------------------------------------------------------------------
    // T2: Frequency-Dependent Open-Tailpipe Radiation Impedance Load/RPM Response
    // -------------------------------------------------------------------------
    {
        const EVehicleProfile Gt3Profs[5] = {
            EVehicleProfile::GT3_V10,
            EVehicleProfile::GT3_Flat6,
            EVehicleProfile::GT3_V8_AMG,
            EVehicleProfile::GT3_TurboI6_BmwM4,
            EVehicleProfile::GT3_TurboV8_McLaren720S
        };
        for (int32 C = 0; C < 5; ++C)
        {
            FVoice VLo(Rate), VHi(Rate);
            TourSound::FFrame FLo = MakeGt3Frame(180.f, Gt3Profs[C]);
            FLo.Tires = 0.f; FLo.Wind = 0.f; FLo.Brakes = 0.f; FLo.Ambience = 0.f;
            FLo.Rpm = 6200.f;
            FLo.Throttle = 0.12f; FLo.EngineThrottleActual = 0.12f; FLo.EngineTorqueNorm = 0.08f; FLo.SignedDrivelineTorqueNorm = 0.08f;

            TourSound::FFrame FHi = FLo;
            FHi.Throttle = 0.96f; FHi.EngineThrottleActual = 0.96f; FHi.EngineTorqueNorm = 0.94f; FHi.SignedDrivelineTorqueNorm = 0.92f;

            const FWaveCMetrics MLo = MeasureVoice(VLo, FLo, 24, 48);
            const FWaveCMetrics MHi = MeasureVoice(VHi, FHi, 24, 48);

            const float LiftLo = VLo.GetWaveguideRadiationLiftGain();
            const float LiftHi = VHi.GetWaveguideRadiationLiftGain();
            const float CornerLo = VLo.GetWaveguideRadiationCornerHz();
            const float CornerHi = VHi.GetWaveguideRadiationCornerHz();
            const double RadRatioLo = MLo.RadMidHiRms / FMath::Max(MLo.Lo250Rms, 1e-6);
            const double RadRatioHi = MHi.RadMidHiRms / FMath::Max(MHi.Lo250Rms, 1e-6);
            const double RadTiltDb = 20.0 * FMath::LogX(10.0, FMath::Max(RadRatioHi, 1e-6) / FMath::Max(RadRatioLo, 1e-6));

            AddInfo(FString::Printf(TEXT("T2 Radiation Impedance Car[%d]: Lift %.3f->%.3f | Corner %.0f->%.0f Hz | MidHi/Sub tilt=%+.2f dB | >14k=%.1f dB"),
                C, LiftLo, LiftHi, CornerLo, CornerHi, RadTiltDb, MHi.High14kDb));
            TestTrue(FString::Printf(TEXT("T2: Car[%d] radiation lift increases & corner opens with load"), C),
                LiftHi > LiftLo + 0.16f && CornerHi < CornerLo - 100.f);
            TestTrue(FString::Printf(TEXT("T2: Car[%d] WOT radiation impedance lifts radiated 600-5500 Hz vs sub-250 Hz (>= +1.5 dB)"), C),
                MHi.bAllFinite && RadTiltDb >= 1.5 && MHi.Dc < 0.0015 && MHi.High14kDb <= -44.0);
        }
    }

    // -------------------------------------------------------------------------
    // T3: Compact 4-Circuit Ambience Stems (Seamless, Distinct, Modulated, Enclosure-Attenuated)
    // -------------------------------------------------------------------------
    {
        const FSample* Stems[4] = {
            &Bank->AmbienceSilverstone, &Bank->AmbienceSpa, &Bank->AmbienceSuzuka, &Bank->AmbienceMonza
        };
        const TCHAR* StemNames[4] = { TEXT("Silverstone"), TEXT("Spa"), TEXT("Suzuka"), TEXT("Monza") };

        // 3a) Direct WAV sample integrity & seamless circular wrap check
        for (int32 K = 0; K < 4; ++K)
        {
            const FSample& S = *Stems[K];
            TestTrue(FString::Printf(TEXT("T3a: %s ambience stem loaded 48k >= 4.0s"), StemNames[K]),
                S.bLoaded && S.SampleRate == 48000 && S.NumFrames >= 192000);
            if (!S.bLoaded || S.NumFrames < 16) continue;
            const int32 N = S.NumFrames;
            const float SeamL = FMath::Abs(S.Left[0] - (2.f * S.Left[N - 1] - S.Left[N - 2]));
            const float SeamR = FMath::Abs(S.Right[0] - (2.f * S.Right[N - 1] - S.Right[N - 2]));
            const float Seam = FMath::Max(SeamL, SeamR);
            double SumDc = 0.0; float Peak = 0.f;
            for (int32 I = 0; I < N; ++I)
            {
                SumDc += 0.5 * (double(S.Left[I]) + double(S.Right[I]));
                Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(S.Left[I]), FMath::Abs(S.Right[I])));
            }
            const double Dc = FMath::Abs(SumDc / double(N));
            AddInfo(FString::Printf(TEXT("T3a Stem %s: Frames=%d (%.2fs) Peak=%.3f DC=%.6f Seam=%.5f"),
                StemNames[K], N, double(N) / 48000.0, Peak, Dc, Seam));
            TestTrue(FString::Printf(TEXT("T3a: %s loop-seamless (Seam < 0.01), clean peak & DC"), StemNames[K]),
                Seam < 0.01f && Dc < 0.0005 && Peak > 0.15f && Peak < 0.85f);
        }

        // 3b) Generic circuit bypass == 0.0 & 4-circuit spectral distinctiveness on Grid Hold
        {
            FVoice VGen(Rate);
            TourSound::FFrame FGen = MakeGt3Frame(0.f, EVehicleProfile::GT3_V10);
            FGen.ResetId = 1u;
            FGen.CircuitAcousticId = ECircuitAcousticId::Generic;
            FGen.Engine = 0.f; FGen.Tires = 0.f; FGen.Wind = 0.f; FGen.Brakes = 0.f;
            FGen.BusSoloMask = uint16(BusBit(EAudioBus::AmbienceReverbBus));
            const FWaveCMetrics GenM = MeasureVoice(VGen, FGen, 10, 20);
            TestTrue(TEXT("T3b: Generic circuit bypasses ambience stem cleanly (gain == 0)"),
                VGen.GetCircuitAmbienceStemGain() == 0.f && GenM.Rms < 1e-5);

            const ECircuitAcousticId Ids[4] = {
                ECircuitAcousticId::SilverstoneAirfield,
                ECircuitAcousticId::SpaArdennesValley,
                ECircuitAcousticId::SuzukaCoastalBowl,
                ECircuitAcousticId::MonzaRoyalPark
            };
            FWaveCMetrics GridM[4];
            for (int32 K = 0; K < 4; ++K)
            {
                FVoice V(Rate);
                TourSound::FFrame F = MakeGt3Frame(0.f, EVehicleProfile::GT3_V10);
                F.CameraMode = EAudioCameraMode::Close;
                F.CircuitAcousticId = Ids[K];
                F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f;
                F.BusSoloMask = uint16(BusBit(EAudioBus::AmbienceReverbBus));
                GridM[K] = MeasureVoice(V, F, 24, 64);
                TestEqual(TEXT("T3b: Active circuit stem tracks CircuitAcousticId"),
                    static_cast<int32>(V.GetCircuitAmbienceActiveCircuit()), static_cast<int32>(Ids[K]));
                AddInfo(FString::Printf(TEXT("T3b GridHold %s: Rms=%.4f (%.1f dBFS) | L/M/H=%.1f%%/%.1f%%/%.1f%% | >14k=%.1f dB"),
                    StemNames[K], GridM[K].Rms, 20.0 * FMath::LogX(10.0, FMath::Max(GridM[K].Rms, 1e-9)),
                    GridM[K].Lo400Share * 100.0, GridM[K].Mid400To1500Share * 100.0, GridM[K].Hi1500Share * 100.0, GridM[K].High14kDb));
                TestTrue(FString::Printf(TEXT("T3b: %s grid-hold ambience audible, finite, clean"), StemNames[K]),
                    GridM[K].bAllFinite && GridM[K].Rms > 0.015 && GridM[K].Rms < 0.12 && GridM[K].High14kDb <= -46.0);
            }

            // Physical venue spectral contrasts:
            // Spa foliage (>1.5 kHz) > Silverstone & Monza; Silverstone airfield (<400 Hz) > Spa & Suzuka; Monza grandstand (400-1500 Hz) > Spa & Suzuka
            TestTrue(TEXT("T3b: Spa woodland foliage (>1.5 kHz) clearly brighter than Silverstone airfield & Monza parkland"),
                GridM[1].Hi1500Share > GridM[0].Hi1500Share + 0.15 && GridM[1].Hi1500Share > GridM[3].Hi1500Share + 0.15);
            TestTrue(TEXT("T3b: Silverstone open airfield (<400 Hz wind) stronger than Spa & Suzuka"),
                GridM[0].Lo400Share > GridM[1].Lo400Share + 0.06 && GridM[0].Lo400Share > GridM[2].Lo400Share + 0.08);
            TestTrue(TEXT("T3b: Monza grandstand terrace (400-1500 Hz) warmer than Spa & Suzuka"),
                GridM[3].Mid400To1500Share > GridM[1].Mid400To1500Share + 0.15 && GridM[3].Mid400To1500Share > GridM[2].Mid400To1500Share + 0.08);

            double MinCircuitPairRmse = 999.0;
            for (int32 I = 0; I < 4; ++I)
                for (int32 J = I + 1; J < 4; ++J)
                    MinCircuitPairRmse = FMath::Min(MinCircuitPairRmse, SpectralShapeRmseDb(GridM[I], GridM[J]));
            AddInfo(FString::Printf(TEXT("T3b Pairwise 4-Circuit Ambience Differentiation Min RMSE: %.2f dB (>= 1.50 dB)"), MinCircuitPairRmse));
            TestTrue(TEXT("T3b: All 4 circuits are pairwise spectrally distinct (>= 1.5 dB)"), MinCircuitPairRmse >= 1.5);
        }

        // 3c) PerspectiveWeights.Enclosure muffling (Onboard vs Close/TV) + Speed/TV/Far/Pack/Weather dynamic modulation
        {
            auto MeasureAmb = [&](TFunctionRef<void(TourSound::FFrame&)> Setup, float* OutGain = nullptr, float* OutLpHz = nullptr) -> FWaveCMetrics
            {
                FVoice V(Rate);
                TourSound::FFrame F = MakeGt3Frame(0.f, EVehicleProfile::GT3_V10);
                F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
                F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f;
                F.BusSoloMask = uint16(BusBit(EAudioBus::AmbienceReverbBus));
                Setup(F);
                const FWaveCMetrics M = MeasureVoice(V, F, 28, 64);
                if (OutGain) *OutGain = V.GetCircuitAmbienceStemGain();
                if (OutLpHz) *OutLpHz = V.GetCircuitAmbienceEnclosureLpHz();
                return M;
            };

            float CloseGain = 0.f, CloseLp = 0.f, OnbGain = 0.f, OnbLp = 0.f, FastCloseGain = 0.f, TvGain = 0.f, FarGain = 0.f, WetGain = 0.f, CrowdGain = 0.f;
            const FWaveCMetrics MGridClose = MeasureAmb([](TourSound::FFrame& F){ F.CameraMode = EAudioCameraMode::Close; F.SpeedKph = 0.f; }, &CloseGain, &CloseLp);
            const FWaveCMetrics MGridOnb   = MeasureAmb([](TourSound::FFrame& F){ F.CameraMode = EAudioCameraMode::Onboard; F.SpeedKph = 0.f; }, &OnbGain, &OnbLp);
            const FWaveCMetrics MFastClose = MeasureAmb([](TourSound::FFrame& F){ F.CameraMode = EAudioCameraMode::Close; F.SpeedKph = 210.f; }, &FastCloseGain);
            const FWaveCMetrics MFastTv    = MeasureAmb([](TourSound::FFrame& F){ F.bTvBroadcast = 1u; F.CameraMode = EAudioCameraMode::Far; F.SpeedKph = 210.f; }, &TvGain);
            const FWaveCMetrics MFastFar   = MeasureAmb([](TourSound::FFrame& F){ F.CameraMode = EAudioCameraMode::Far; F.SpeedKph = 210.f; }, &FarGain);
            const FWaveCMetrics MFastCrowd = MeasureAmb([](TourSound::FFrame& F){ F.CameraMode = EAudioCameraMode::Close; F.SpeedKph = 210.f; F.GrandstandCrowdExcite = 0.85f; F.NumRivals = 2; F.RivalSlots[0].DistanceM = 8.f; F.RivalSlots[1].DistanceM = 14.f; }, &CrowdGain);
            const FWaveCMetrics MFastWet   = MeasureAmb([](TourSound::FFrame& F){ F.CameraMode = EAudioCameraMode::Close; F.SpeedKph = 210.f; F.RainIntensity = 0.80f; F.RainWindSpeedMps = 14.f; F.WindGustAlpha = 0.75f; }, &WetGain);

            const double EncBroadDropDb = 20.0 * FMath::LogX(10.0, FMath::Max(MGridClose.Rms, 1e-9) / FMath::Max(MGridOnb.Rms, 1e-9));
            const double EncHiDropDb    = 20.0 * FMath::LogX(10.0, FMath::Max(MGridClose.Hi1500Rms, 1e-9) / FMath::Max(MGridOnb.Hi1500Rms, 1e-9));
            AddInfo(FString::Printf(TEXT("T3c Ambience Mod: Enclosure Drop Broad=%.2f dB (>1.5k=%.2f dB, Lp %.0f->%.0f Hz) | Gains Grid=%.3f FastClose=%.3f TV=%.3f Far=%.3f PackCrowd=%.3f Wet=%.3f"),
                EncBroadDropDb, EncHiDropDb, CloseLp, OnbLp, CloseGain, FastCloseGain, TvGain, FarGain, CrowdGain, WetGain));

            TestTrue(TEXT("T3c: Onboard Enclosure muffles circuit ambience (>= 8 dB broadband & >= 13 dB >1.5 kHz)"),
                EncBroadDropDb >= 8.0 && EncHiDropDb >= 13.0 && OnbLp < 1000.f && CloseLp > 8000.f);
            TestTrue(TEXT("T3c: Grid hold, TV broadcast & Far chase clearly elevate venue stem over fast solo Close"),
                CloseGain > FastCloseGain * 4.0f && TvGain > FastCloseGain * 4.0f && FarGain > FastCloseGain * 4.0f &&
                MFastTv.Rms > MFastClose.Rms * 3.0 && MFastFar.Rms > MFastClose.Rms * 3.0);
            TestTrue(TEXT("T3c: Pack/Grandstand proximity & Wet storm weather dynamically modulate venue stem"),
                CrowdGain > FastCloseGain * 4.0f && WetGain > FastCloseGain * 4.0f &&
                MFastCrowd.Rms > MFastClose.Rms * 3.0 && MFastWet.Rms > MFastClose.Rms * 3.0);
        }
    }

    // -------------------------------------------------------------------------
    // T4: Worst-Case 12-Car Wet Spa CPU Benchmark (Hard Ceiling <= 0.450 ms/512f, Target <= 0.390 ms/512f)
    // -------------------------------------------------------------------------
    {
        FVoice V(Rate);
        TourSound::FFrame F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
        F.CameraMode = EAudioCameraMode::Onboard;
        F.AudioOutputMode = static_cast<uint8>(EAudioOutputMode::Headphones);
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.RainIntensity = 0.90f;
        F.TrackWetnessGlobal = 0.85f;
        F.RainWindSpeedMps = 12.f;
        F.WindGustAlpha = 0.65f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.7f;
        F.ZoneWallWeight = 0.4f;
        F.ZoneGrandstandWeight = 0.5f;
        F.GrandstandCrowdExcite = 0.65f;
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
        F.NumRivals = MaxRivals;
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
        AddInfo(FString::Printf(TEXT("Audio 4.0C Worst-Case 12-Car Wet Spa CPU: %.4f ms/512f (hard ceiling <= 0.450 ms, target <= 0.390 ms, peak=%.3f, sizeof(FVoice)=%llu B)"),
            ElapsedMsPer512, Peak, uint64(sizeof(FVoice))));
        TestTrue(FString::Printf(TEXT("T4: Worst-case 12-car Wet Spa CPU <= 0.450 ms/512f (actual %.4f ms, peak=%.3f)"), ElapsedMsPer512, Peak),
            bFinite && Peak <= 0.995 && ElapsedMsPer512 <= 0.450);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40WaveCAfterCaptureTest, "UnrealTour.Audio.Audio40WaveCAfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40WaveCAfterCaptureTest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveCTestDetail;

    FString OutDir;
    if (!FParse::Value(FCommandLine::Get(), TEXT("TourAudio40CCaptureDir="), OutDir) || OutDir.IsEmpty())
    {
        AddInfo(TEXT("Audio40WaveCAfterCapture skipped (pass -TourAudio40CCaptureDir=<dir> to write 48 kHz audition WAVs)."));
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
            TourSound::FFrame F = MakeGt3Frame(180.f, EVehicleProfile::GT3_V10);
            UpdateFn(F, T);
            V.Render(F, AllFloat.GetData() + Rendered * 2, N);
            Rendered += N;
        }
        FinalizeAndWrite(Name, AllFloat);
    };

    // 01-05: All 5 Combustion GT3 Cars Multi-Runner Primary-Junction & Radiation-Impedance Rev/Load Sweeps
    auto RenderGt3MultiRunnerSweep = [&](const TCHAR* Name, EVehicleProfile Prof, float IdleRpm, float PeakRpm, bool bIncludeHoodHalf)
    {
        uint32 BfSeq = 0u;
        RenderClip(Name, 6.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeGt3Frame(160.f, Prof);
            F.CircuitAcousticId = ECircuitAcousticId::MonzaRoyalPark;
            F.Tires = 0.25f; F.Wind = 0.25f; F.Brakes = 0.f; F.Ambience = 0.45f;
            F.CameraMode = (bIncludeHoodHalf && T >= 3.0) ? EAudioCameraMode::Hood : EAudioCameraMode::Close;
            if (T < 1.2)
            {
                // Low-load partial throttle build (demonstrates soft radiation impedance -> opening smoothly)
                const float U = float(T / 1.2);
                const float ThrRamp = FMath::Lerp(0.28f, 0.98f, FMath::SmoothStep(0.85f, 1.20f, float(T)));
                F.Rpm = FMath::Lerp(IdleRpm + 800.f, IdleRpm + 2600.f, U);
                F.Throttle = ThrRamp; F.EngineThrottleActual = ThrRamp; F.EngineTorqueNorm = ThrRamp * 0.94f; F.SignedDrivelineTorqueNorm = ThrRamp * 0.92f;
                F.SpeedKph = FMath::Lerp(60.f, 115.f, U);
            }
            else if (T < 3.36)
            {
                // Full WOT pull to shift point (opens multi-runner scavenging harmonics + radiation impedance HPF)
                const float U = float((T - 1.2) / 2.16);
                F.Rpm = FMath::Lerp(IdleRpm + 2600.f, PeakRpm, U);
                F.Throttle = 0.98f; F.EngineThrottleActual = 0.98f; F.EngineTorqueNorm = 0.95f; F.SignedDrivelineTorqueNorm = 0.92f;
                F.SpeedKph = FMath::Lerp(115.f, 245.f, U);
            }
            else if (T < 3.42)
            {
                // Authentic 60 ms pneumatic upshift ignition-cut transition
                const float U = float((T - 3.36) / 0.06);
                F.Gear = 4;
                F.Rpm = FMath::Lerp(PeakRpm, PeakRpm * 0.72f, U);
                F.Throttle = 0.98f; F.EngineThrottleActual = 0.98f; F.EngineTorqueNorm = 0.08f; F.SignedDrivelineTorqueNorm = 0.05f;
                F.ShiftPhase = uint8(EShiftPhase::UpshiftCut);
                F.PhysicsShiftCut = 1.f;
                F.SpeedKph = 245.f;
            }
            else if (T < 4.8)
            {
                // Upshift next-gear WOT pull
                const float U = float((T - 3.42) / 1.38);
                F.Gear = 5;
                F.ShiftEventCounter = 1u;
                F.Rpm = FMath::Lerp(PeakRpm * 0.72f, PeakRpm * 0.96f, U);
                F.Throttle = 0.98f; F.EngineThrottleActual = 0.98f; F.EngineTorqueNorm = 0.94f; F.SignedDrivelineTorqueNorm = 0.90f;
                F.SpeedKph = FMath::Lerp(245.f, 275.f, U);
            }
            else
            {
                // Lift-off hot overrun deceleration with thermal crackle
                const float U = float((T - 4.8) / 1.2);
                F.Rpm = FMath::Lerp(PeakRpm * 0.94f, IdleRpm + 2200.f, U);
                F.Throttle = 0.0f; F.EngineThrottleActual = 0.0f; F.EngineTorqueNorm = 0.04f; F.SignedDrivelineTorqueNorm = -0.62f;
                F.SpeedKph = FMath::Lerp(275.f, 165.f, U);
            }
            F.ExhaustHeat = 0.88f;
            if (Prof == EVehicleProfile::GT3_TurboI6_BmwM4 || Prof == EVehicleProfile::GT3_TurboV8_McLaren720S)
                F.TurboBoost = (F.Throttle > 0.5f) ? 0.90f : 0.15f;
            const uint32 WantBf = (T >= 4.95) ? 2u : ((T >= 3.42) ? 1u : 0u);
            if (WantBf > BfSeq)
            {
                BfSeq = WantBf;
                F.BackfireEventId = BfSeq;
                F.BackfireTriggerKind = (BfSeq == 1u) ? 1u : 3u;
                F.BackfireIntensity = 0.95f;
            }
        });
    };

    RenderGt3MultiRunnerSweep(TEXT("01_MultiRunner_HuracanV10_5into1_RevLoadSweep"),             EVehicleProfile::GT3_V10,                 1200.f, 8450.f, false);
    RenderGt3MultiRunnerSweep(TEXT("02_MultiRunner_Porsche992_Flat6_3into1_RevLoadSweep"),       EVehicleProfile::GT3_Flat6,               1300.f, 9050.f, false);
    RenderGt3MultiRunnerSweep(TEXT("03_MultiRunner_AmgGt3_CrossPlaneV8_421TriY_ChaseAndHood"),   EVehicleProfile::GT3_V8_AMG,              1150.f, 7350.f, true);
    RenderGt3MultiRunnerSweep(TEXT("04_MultiRunner_BmwM4_TurboI6_3into1_RevLoadSweep"),          EVehicleProfile::GT3_TurboI6_BmwM4,       1150.f, 7100.f, false);
    RenderGt3MultiRunnerSweep(TEXT("05_MultiRunner_McLaren720S_TurboFlatV8_ShortRunner_Sweep"),  EVehicleProfile::GT3_TurboV8_McLaren720S, 1250.f, 8100.f, false);

    // 06-09: 4-Circuit Grid-Hold & TV Ambience Stem Showcase
    auto RenderCircuitAmbShowcase = [&](const TCHAR* Name, ECircuitAcousticId Cid, bool bWetSecondHalf, bool bGrandstandSecondHalf)
    {
        RenderClip(Name, 6.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeGt3Frame(0.f, EVehicleProfile::GT3_V10);
            F.CircuitAcousticId = Cid;
            F.Engine = 0.f; F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 1.0f;
            F.CameraMode = (T < 3.0) ? EAudioCameraMode::Close : EAudioCameraMode::Far;
            F.bTvBroadcast = (T >= 3.0) ? 1u : 0u;
            F.SpeedKph = (T < 3.0) ? 0.f : 140.f;
            if (bWetSecondHalf && T >= 3.0)
            {
                F.RainIntensity = 0.65f;
                F.RainWindSpeedMps = 13.f;
                F.WindGustAlpha = 0.70f;
            }
            if (bGrandstandSecondHalf && T >= 3.0)
            {
                F.ZoneGrandstandWeight = 1.0f;
                F.GrandstandCrowdExcite = 0.85f;
            }
        });
    };
    RenderCircuitAmbShowcase(TEXT("06_AmbienceStem_Silverstone_GridHold_and_TV"),        ECircuitAcousticId::SilverstoneAirfield, false, false);
    RenderCircuitAmbShowcase(TEXT("07_AmbienceStem_Spa_Ardennes_GridHold_and_Wet"),      ECircuitAcousticId::SpaArdennesValley,   true,  false);
    RenderCircuitAmbShowcase(TEXT("08_AmbienceStem_Suzuka_Coastal_GridHold_and_TV"),     ECircuitAcousticId::SuzukaCoastalBowl,   false, false);
    RenderCircuitAmbShowcase(TEXT("09_AmbienceStem_Monza_Parkland_GridHold_and_Crowd"),  ECircuitAcousticId::MonzaRoyalPark,      false, true);

    // 10: Enclosure A/B on Grid Hold (0-2s TV Open -> 2-4s Close Chase -> 4-6s Onboard Muffled Cabin)
    RenderClip(TEXT("10_AmbienceStem_Enclosure_TV_vs_Close_vs_Onboard_AB"), 6.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeGt3Frame(0.f, EVehicleProfile::GT3_V10);
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.Engine = 0.14f; F.Rpm = 1250.f; F.Throttle = 0.f; F.EngineTorqueNorm = 0.05f;
        F.Tires = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Ambience = 1.0f;
        if (T < 2.0) { F.bTvBroadcast = 1u; F.CameraMode = EAudioCameraMode::Far; }
        else if (T < 4.0) { F.bTvBroadcast = 0u; F.CameraMode = EAudioCameraMode::Close; }
        else { F.bTvBroadcast = 0u; F.CameraMode = EAudioCameraMode::Onboard; }
    });

    // 11 & 12: Full 12-Car Wet Spa Audio 4.0 Complete Showcase (Headphones vs Speakers)
    auto SetupWetSpaComplete = [](TourSound::FFrame& F, double T, EAudioOutputMode OutMode)
    {
        F = MakeGt3Frame(215.f, EVehicleProfile::GT3_V10);
        F.CameraMode = (T < 3.0) ? EAudioCameraMode::Onboard : EAudioCameraMode::Close;
        F.AudioOutputMode = static_cast<uint8>(OutMode);
        F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
        F.RainIntensity = 0.85f;
        F.TrackWetnessGlobal = 0.85f;
        F.RainWindSpeedMps = 12.f;
        F.WindGustAlpha = 0.65f;
        F.bHasMultiZoneWeights = 1u;
        F.ZoneForestWeight = 0.65f;
        F.ZoneWallWeight = 0.45f;
        F.ZoneGrandstandWeight = 0.50f;
        F.GrandstandCrowdExcite = 0.65f;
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
    RenderClip(TEXT("11_FullPack_12Car_WetSpa_Audio40Complete_Headphones"), 6.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaComplete(F, T, EAudioOutputMode::Headphones); });
    RenderClip(TEXT("12_FullPack_12Car_WetSpa_Audio40Complete_Speakers"),   6.0, [&](TourSound::FFrame& F, double T){ SetupWetSpaComplete(F, T, EAudioOutputMode::Speakers); });

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio40FixABCaptureTest, "UnrealTour.Audio.Audio40FixABCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio40FixABCaptureTest::RunTest(const FString&)
{
    using namespace TourSound;
    using namespace TourAudio;
    using namespace TourAudio40WaveCTestDetail;

    FString OutDir;
    if (!FParse::Value(FCommandLine::Get(), TEXT("TourAudio40FixABDir="), OutDir) || OutDir.IsEmpty())
    {
        AddInfo(TEXT("Audio40FixABCapture skipped (pass -TourAudio40FixABDir=<dir> to write apples-to-apples WOT A/B WAVs)."));
        return true;
    }
    FString Prefix = TEXT("AFTER_Fixed");
    FParse::Value(FCommandLine::Get(), TEXT("TourAudio40FixABPrefix="), Prefix);
    IFileManager::Get().MakeDirectory(*OutDir, true);

    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    auto FinalizeAndWrite = [&](const FString& Name, const TArray<float>& InterleavedFloat)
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
        const FString FilePath = FPaths::Combine(OutDir, FString::Printf(TEXT("%s.wav"), *Name));
        WriteStereoWav48k(FilePath, Pcm, Rate);
        const double Rms = FMath::Sqrt(0.5 * (SumL2 + SumR2) / double(FMath::Max(TotalFrames, 1)));
        const double RmsDb = 20.0 * FMath::LogX(10.0, FMath::Max(Rms, 1e-9));
        const double PeakDb = 20.0 * FMath::LogX(10.0, FMath::Max(PeakAbs, 1e-9));
        const double DcAbs = FMath::Abs(SumDc / double(FMath::Max(TotalFrames, 1)));
        const double Corr = SumLR / FMath::Sqrt(FMath::Max(SumL2 * SumR2, 1e-24));
        AddInfo(FString::Printf(TEXT("AB_WAV %s.wav | rms=%.1f dBFS | pk=%.1f dBFS (%.3f) | dc=%.5f | corrLR=%.3f"),
            *Name, RmsDb, PeakDb, PeakAbs, DcAbs, Corr));
        TestTrue(FString::Printf(TEXT("AB Audition WAV %s clean & finite"), *Name), bAllFinite && PeakAbs <= 0.995 && DcAbs < 0.003);
    };

    auto RenderClip = [&](const FString& Name, double DurationSec, TFunctionRef<void(TourSound::FFrame&, double)> UpdateFn)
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
            TourSound::FFrame F = MakeGt3Frame(180.f, EVehicleProfile::GT3_V10);
            F.bPhysicsLimiter = false;
            UpdateFn(F, T);
            V.Render(F, AllFloat.GetData() + Rendered * 2, N);
            Rendered += N;
        }
        FinalizeAndWrite(Name, AllFloat);
    };

    // Realistic continuous straightaway WOT pull: 2nd -> 3rd -> 4th -> 5th -> 6th gear (10.0 s)
    // Authentic 55 ms pneumatic upshift ignition-cut & relight bark, smooth RPM climb, zero fake rev-limiter bouncing.
    auto RenderWotPull2To6 = [&](const TCHAR* SlotPrefix, const TCHAR* CarTag, EVehicleProfile Prof, float RedlineRpm)
    {
        struct FGearSeg { int32 Gear; double T0; double T1; float RpmLoFrac; float RpmHiFrac; float KphLo; float KphHi; };
        const FGearSeg Segs[5] = {
            { 2, 0.00, 1.35, 0.54f, 0.972f,  74.f, 126.f },
            { 3, 1.41, 3.20, 0.72f, 0.974f, 126.f, 174.f },
            { 4, 3.26, 5.35, 0.77f, 0.974f, 174.f, 218.f },
            { 5, 5.41, 7.65, 0.81f, 0.974f, 218.f, 256.f },
            { 6, 7.71, 9.05, 0.84f, 0.955f, 256.f, 284.f }
        };
        uint32 ShiftSeq = 0u;
        uint32 BfSeq = 0u;
        int32 PrevGear = 2;
        const FString ClipName = FString::Printf(TEXT("%s_%s_%s_WotPull_2to6"), SlotPrefix, *Prefix, CarTag);
        RenderClip(ClipName, 10.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeGt3Frame(160.f, Prof);
            F.bPhysicsLimiter = false; // Real driver shifts cleanly before redline!
            F.RedlineRpm = RedlineRpm;
            F.CameraMode = EAudioCameraMode::Close;
            F.CircuitAcousticId = ECircuitAcousticId::MonzaRoyalPark;
            F.Tires = 0.24f; F.Wind = 0.24f; F.Brakes = 0.f; F.Ambience = 0.35f;
            F.ExhaustHeat = FMath::Lerp(0.72f, 0.92f, float(FMath::Clamp(T / 9.0, 0.0, 1.0)));

            bool bInShiftCut = false;
            int32 ActiveGear = 6;
            float CurRpm = RedlineRpm * 0.95f;
            float CurKph = 284.f;
            float Thr = 0.98f;
            float Load = 0.95f;
            float SignedDrv = 0.92f;

            if (T >= 9.05)
            {
                const float U = float(FMath::Clamp((T - 9.05) / 0.95, 0.0, 1.0));
                ActiveGear = 6;
                CurRpm = FMath::Lerp(RedlineRpm * 0.955f, RedlineRpm * 0.66f, U);
                CurKph = FMath::Lerp(284.f, 210.f, U);
                Thr = 0.f; Load = 0.04f; SignedDrv = -0.60f;
            }
            else
            {
                bool bMatched = false;
                for (int32 S = 0; S < 5; ++S)
                {
                    if (T >= Segs[S].T0 && T < Segs[S].T1)
                    {
                        const float U = float((T - Segs[S].T0) / FMath::Max(Segs[S].T1 - Segs[S].T0, 1e-4));
                        const float CurveU = FMath::Pow(U, 0.88f);
                        ActiveGear = Segs[S].Gear;
                        CurRpm = RedlineRpm * FMath::Lerp(Segs[S].RpmLoFrac, Segs[S].RpmHiFrac, CurveU);
                        CurKph = FMath::Lerp(Segs[S].KphLo, Segs[S].KphHi, CurveU);
                        bMatched = true;
                        break;
                    }
                    else if (S < 4 && T >= Segs[S].T1 && T < Segs[S + 1].T0)
                    {
                        const float U = float((T - Segs[S].T1) / FMath::Max(Segs[S + 1].T0 - Segs[S].T1, 1e-4));
                        ActiveGear = Segs[S].Gear;
                        CurRpm = RedlineRpm * FMath::Lerp(Segs[S].RpmHiFrac, Segs[S + 1].RpmLoFrac, U);
                        CurKph = Segs[S].KphHi;
                        bInShiftCut = true;
                        bMatched = true;
                        break;
                    }
                }
                if (!bMatched) { ActiveGear = 6; }
            }

            if (ActiveGear > PrevGear)
            {
                ++ShiftSeq;
                PrevGear = ActiveGear;
                ++BfSeq;
                F.BackfireEventId = BfSeq;
                F.BackfireTriggerKind = 1u; // UpshiftCut relight bark
                F.BackfireIntensity = 0.88f;
            }
            else if (T >= 9.20 && BfSeq < 5u)
            {
                BfSeq = 5u;
                F.BackfireEventId = BfSeq;
                F.BackfireTriggerKind = 3u; // LiftOffOverrun pop
                F.BackfireIntensity = 0.80f;
            }

            F.Gear = ActiveGear;
            F.Rpm = CurRpm;
            F.SpeedKph = CurKph;
            F.Throttle = Thr;
            F.EngineThrottleActual = Thr;
            F.EngineTorqueNorm = bInShiftCut ? 0.08f : Load;
            F.SignedDrivelineTorqueNorm = bInShiftCut ? 0.05f : SignedDrv;
            F.ShiftPhase = bInShiftCut ? uint8(EShiftPhase::UpshiftCut) : uint8(EShiftPhase::None);
            F.PhysicsShiftCut = bInShiftCut ? 1.f : 0.f;
            F.ShiftEventCounter = ShiftSeq;
            for (int32 W = 0; W < 4; ++W)
            {
                F.Wheel.RoadSpeedMps[W] = CurKph / 3.6f;
                F.Wheel.WheelOmegaRad[W] = (CurKph / 3.6f) / 0.34f;
            }
            if (Prof == EVehicleProfile::GT3_TurboI6_BmwM4 || Prof == EVehicleProfile::GT3_TurboV8_McLaren720S)
            {
                F.TurboBoost = (Thr > 0.5f) ? (bInShiftCut ? 0.62f : 0.92f) : 0.12f;
            }
        });
    };

    RenderWotPull2To6(TEXT("01"), TEXT("HuracanV10"),      EVehicleProfile::GT3_V10,                 8600.f);
    RenderWotPull2To6(TEXT("02"), TEXT("Porsche992Flat6"), EVehicleProfile::GT3_Flat6,               9200.f);
    RenderWotPull2To6(TEXT("03"), TEXT("AmgGt3V8"),        EVehicleProfile::GT3_V8_AMG,              7500.f);
    RenderWotPull2To6(TEXT("04"), TEXT("BmwM4TurboI6"),    EVehicleProfile::GT3_TurboI6_BmwM4,       7250.f);
    RenderWotPull2To6(TEXT("05"), TEXT("McLaren720S"),     EVehicleProfile::GT3_TurboV8_McLaren720S, 8250.f);

    // 06: 12-Car Wet Spa Onboard Headphones WOT pull (3rd -> 4th -> 5th gear, smooth pack pass, zero fake limiter)
    {
        const FString PackName = FString::Printf(TEXT("06_%s_FullPack_12Car_WetSpa_WotPull"), *Prefix);
        uint32 ShiftSeq = 0u;
        uint32 BfSeq = 0u;
        int32 PrevGear = 3;
        RenderClip(PackName, 8.0, [&](TourSound::FFrame& F, double T)
        {
            F = MakeGt3Frame(185.f, EVehicleProfile::GT3_V10);
            F.bPhysicsLimiter = false;
            F.CameraMode = EAudioCameraMode::Onboard;
            F.AudioOutputMode = static_cast<uint8>(EAudioOutputMode::Headphones);
            F.CircuitAcousticId = ECircuitAcousticId::SpaArdennesValley;
            F.RainIntensity = 0.85f;
            F.TrackWetnessGlobal = 0.85f;
            F.RainWindSpeedMps = 12.f;
            F.WindGustAlpha = 0.60f;
            F.bHasMultiZoneWeights = 1u;
            F.ZoneForestWeight = 0.65f;
            F.ZoneWallWeight = 0.45f;
            F.ZoneGrandstandWeight = 0.45f;
            F.GrandstandCrowdExcite = 0.55f;
            F.LeftWallDistanceM = 2.8f;
            F.RightWallDistanceM = 5.6f;
            F.WallDistanceM = 2.8f;
            F.WallPan = -0.6f;

            bool bCut = false;
            int32 G = 3;
            float Rpm = 6200.f;
            float Kph = 155.f;
            if (T < 2.35)
            {
                const float U = float(T / 2.35);
                G = 3; Rpm = FMath::Lerp(5600.f, 8360.f, U); Kph = FMath::Lerp(145.f, 192.f, U);
            }
            else if (T < 2.41)
            {
                bCut = true; G = 3; Rpm = FMath::Lerp(8360.f, 6550.f, float((T - 2.35) / 0.06)); Kph = 192.f;
            }
            else if (T < 5.20)
            {
                const float U = float((T - 2.41) / 2.79);
                G = 4; Rpm = FMath::Lerp(6550.f, 8380.f, U); Kph = FMath::Lerp(192.f, 232.f, U);
            }
            else if (T < 5.26)
            {
                bCut = true; G = 4; Rpm = FMath::Lerp(8380.f, 6900.f, float((T - 5.20) / 0.06)); Kph = 232.f;
            }
            else
            {
                const float U = float((T - 5.26) / 2.74);
                G = 5; Rpm = FMath::Lerp(6900.f, 8250.f, U); Kph = FMath::Lerp(232.f, 265.f, U);
            }
            if (G > PrevGear)
            {
                ++ShiftSeq; ++BfSeq; PrevGear = G;
                F.BackfireEventId = BfSeq; F.BackfireTriggerKind = 1u; F.BackfireIntensity = 0.85f;
            }
            F.Gear = G; F.Rpm = Rpm; F.SpeedKph = Kph;
            F.Throttle = 0.96f; F.EngineThrottleActual = 0.96f;
            F.EngineTorqueNorm = bCut ? 0.08f : 0.92f;
            F.SignedDrivelineTorqueNorm = bCut ? 0.05f : 0.90f;
            F.ShiftPhase = bCut ? uint8(EShiftPhase::UpshiftCut) : uint8(EShiftPhase::None);
            F.PhysicsShiftCut = bCut ? 1.f : 0.f;
            F.ShiftEventCounter = ShiftSeq;
            for (int32 W = 0; W < 4; ++W)
            {
                F.Wheel.WheelWetness[W] = 0.85f;
                F.Wheel.WheelWaterDepthMm[W] = 2.0f;
                F.Wheel.RoadSpeedMps[W] = Kph / 3.6f;
                F.Wheel.WheelOmegaRad[W] = (Kph / 3.6f) / 0.34f;
            }
            F.NumRivals = MaxRivals;
            const EVehicleProfile Prots[MaxRivals] = {
                EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG,
                EVehicleProfile::GT3_TurboI6_BmwM4, EVehicleProfile::GT3_TurboV8_McLaren720S,
                EVehicleProfile::GT3_V10, EVehicleProfile::GT3_Flat6, EVehicleProfile::GT3_V8_AMG
            };
            const float SweepAz = float(T * 0.75);
            for (int32 R = 0; R < MaxRivals; ++R)
            {
                FRivalFrame& RF = F.RivalSlots[R];
                RF.CarIndex = R + 1;
                RF.Profile = Prots[R];
                RF.DistanceM = 7.0f + 9.5f * float(R);
                RF.Pan = (R == 0) ? FMath::Sin(SweepAz) : ((R & 1) ? 0.65f : -0.65f);
                RF.FrontDot = (R == 0) ? FMath::Cos(SweepAz) : ((R < 2) ? 0.55f : -0.50f);
                RF.ExhaustDot = (R < 2) ? 0.75f : -0.50f;
                RF.SpeedKph = Kph + 4.f;
                RF.Rpm = FMath::Min(Rpm * 0.94f + 180.f * float(R % 3), 8200.f);
                RF.Throttle = 0.92f;
                RF.EngineTorqueNorm = 0.88f;
                RF.WetSpray = 0.80f;
                RF.WallDistM = (R < MaxHeroRivals) ? (2.6f + 1.2f * float(R)) : 100.f;
                RF.WallPan = RF.Pan;
                RF.RadialVelMps = (R == 0) ? (-14.f * FMath::Cos(SweepAz)) : 0.f;
            }
            F.DistantPackBed.CarCount = 5u;
            F.DistantPackBed.Energy = 1.4f;
            F.DistantPackBed.EnergyL = 0.75f;
            F.DistantPackBed.EnergyR = 0.65f;
            F.DistantPackBed.MeanRpm = 6800.f;
            F.DistantPackBed.MeanLoad = 0.85f;
            F.DistantPackBed.MeanDistM = 70.f;
            F.DistantPackBed.MeanWetSpray = 0.75f;
        });
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
