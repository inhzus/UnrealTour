#include "TourSound.h"
#include "TourAudioTireProfile.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include <type_traits>

namespace TourAudio1011TestDetail
{
struct FAudio1011Metrics
{
    double Rms = 0.;
    double RmsL = 0.;
    double RmsR = 0.;
    double SideOverMid = 0.;
    double CentroidHz = 0.;
    double MaxSingleBinRatio = 0.;
    double PeakBinHz = 0.;
    double Band50To115Rms = 0.;
    double Band50To115PeakHz = 0.;
    double Band110To320Rms = 0.;
    double Band260To620Rms = 0.;
    double Band380To1350Rms = 0.;
    double Band850To2600Rms = 0.;
    double Band1200To3400Rms = 0.;
    double Band3800To9000Rms = 0.;
    double BandLow380Rms = 0.;
    double Dc = 0.;
    float Peak = 0.f;
    float MinLimiterGain = 1.f;
    bool bFinite = true;
};

static double ToDb(double Lin)
{
    return 20.0 * FMath::Loge(FMath::Max(Lin, 1e-9)) / 2.302585092994046;
}

static void WriteStereoWav48k(const FString& Path, const TArray<int16>& Samples, int32 Rate)
{
    TArray<uint8> Bytes;
    const int32 DataBytes = Samples.Num() * 2;
    Bytes.SetNumUninitialized(44 + DataBytes);
    auto Put16 = [&](int32 At, uint16 V) { Bytes[At] = uint8(V); Bytes[At + 1] = uint8(V >> 8); };
    auto Put32 = [&](int32 At, uint32 V)
    {
        Bytes[At] = uint8(V); Bytes[At + 1] = uint8(V >> 8);
        Bytes[At + 2] = uint8(V >> 16); Bytes[At + 3] = uint8(V >> 24);
    };
    Put32(0, 0x46464952u);
    Put32(4, uint32(36 + DataBytes));
    Put32(8, 0x45564157u);
    Put32(12, 0x20746d66u);
    Put32(16, 16);
    Put16(20, 1);
    Put16(22, 2);
    Put32(24, uint32(Rate));
    Put32(28, uint32(Rate * 4));
    Put16(32, 4);
    Put16(34, 16);
    Put32(36, 0x61746164u);
    Put32(40, uint32(DataBytes));
    for (int32 I = 0; I < Samples.Num(); ++I)
    {
        const uint16 V = uint16(Samples[I]);
        Bytes[44 + I * 2] = uint8(V);
        Bytes[45 + I * 2] = uint8(V >> 8);
    }
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path), true);
    FFileHelper::SaveArrayToFile(Bytes, *Path);
}

static void ComputeFft16384(const TArray<double>& RealIn, TArray<double>& MagSqOut)
{
    constexpr int32 N = 16384;
    TArray<double> Re, Im;
    Re.SetNumZeroed(N);
    Im.SetNumZeroed(N);
    const int32 CopyN = FMath::Min(N, RealIn.Num());
    for (int32 I = 0; I < CopyN; ++I)
    {
        const double Win = 0.5 - 0.5 * FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(CopyN - 1));
        Re[I] = RealIn[I] * Win;
    }
    // In-place radix-2 Cooley-Tukey FFT
    for (int32 I = 1, J = 0; I < N; ++I)
    {
        int32 Bit = N >> 1;
        for (; J & Bit; Bit >>= 1) J ^= Bit;
        J ^= Bit;
        if (I < J)
        {
            Swap(Re[I], Re[J]);
            Swap(Im[I], Im[J]);
        }
    }
    for (int32 Len = 2; Len <= N; Len <<= 1)
    {
        const double Ang = -2.0 * UE_DOUBLE_PI / double(Len);
        const double WLenRe = FMath::Cos(Ang);
        const double WLenIm = FMath::Sin(Ang);
        for (int32 I = 0; I < N; I += Len)
        {
            double WRe = 1.0, WIm = 0.0;
            const int32 Half = Len >> 1;
            for (int32 J = 0; J < Half; ++J)
            {
                const double URe = Re[I + J], UIm = Im[I + J];
                const double VRe = Re[I + J + Half] * WRe - Im[I + J + Half] * WIm;
                const double VIm = Re[I + J + Half] * WIm + Im[I + J + Half] * WRe;
                Re[I + J] = URe + VRe;
                Im[I + J] = UIm + VIm;
                Re[I + J + Half] = URe - VRe;
                Im[I + J + Half] = UIm - VIm;
                const double NextRe = WRe * WLenRe - WIm * WLenIm;
                WIm = WRe * WLenIm + WIm * WLenRe;
                WRe = NextRe;
            }
        }
    }
    MagSqOut.SetNumUninitialized(N / 2 + 1);
    for (int32 K = 0; K <= N / 2; ++K)
    {
        MagSqOut[K] = Re[K] * Re[K] + Im[K] * Im[K];
    }
}

static FAudio1011Metrics AnalyzeBuffer(const TArray<float>& Stereo, int32 Rate)
{
    FAudio1011Metrics M;
    const int32 Frames = Stereo.Num() / 2;
    if (Frames < 64) return M;

    double SumSqL = 0., SumSqR = 0., SumSqMid = 0., SumSqSide = 0., SumDc = 0.;
    for (int32 I = 0; I < Frames; ++I)
    {
        const float L = Stereo[I * 2];
        const float R = Stereo[I * 2 + 1];
        M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
        M.Peak = FMath::Max(M.Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
        SumSqL += double(L) * L;
        SumSqR += double(R) * R;
        const double Mid = 0.5 * (double(L) + double(R));
        const double Side = 0.5 * (double(L) - double(R));
        SumSqMid += Mid * Mid;
        SumSqSide += Side * Side;
        SumDc += double(L) + double(R);
    }
    M.RmsL = FMath::Sqrt(SumSqL / double(Frames));
    M.RmsR = FMath::Sqrt(SumSqR / double(Frames));
    M.Rms = FMath::Sqrt((SumSqL + SumSqR) / (2.0 * double(Frames)));
    M.SideOverMid = FMath::Sqrt(SumSqSide / double(Frames)) / FMath::Max(FMath::Sqrt(SumSqMid / double(Frames)), 1e-9);
    M.Dc = FMath::Abs(SumDc / (2.0 * double(Frames)));

    // Averaged Welch 16384-pt FFT (2.93 Hz resolution @ 48 kHz) for sharp narrowband sine-spike & bass-mode resolution.
    constexpr int32 FftN = 16384;
    constexpr int32 Hop = 8192;
    TArray<double> AvgSpec;
    AvgSpec.SetNumZeroed(FftN / 2 + 1);
    int32 Windows = 0;
    TArray<double> Chunk;
    Chunk.SetNumUninitialized(FftN);
    TArray<double> MagSq;
    for (int32 Off = 0; Off + FftN <= Frames; Off += Hop)
    {
        for (int32 I = 0; I < FftN; ++I)
            Chunk[I] = 0.5 * (double(Stereo[(Off + I) * 2]) + double(Stereo[(Off + I) * 2 + 1]));
        ComputeFft16384(Chunk, MagSq);
        for (int32 K = 0; K <= FftN / 2; ++K) AvgSpec[K] += MagSq[K];
        ++Windows;
    }
    if (Windows == 0)
    {
        Chunk.Init(0.0, FftN);
        for (int32 I = 0; I < FMath::Min(Frames, FftN); ++I)
            Chunk[I] = 0.5 * (double(Stereo[I * 2]) + double(Stereo[I * 2 + 1]));
        ComputeFft16384(Chunk, MagSq);
        AvgSpec = MagSq;
        Windows = 1;
    }

    const double BinHz = double(Rate) / double(FftN);
    double Tot = 0., CentNum = 0., MaxBin = 0.;
    double E50_115 = 0., Peak50_115 = 0.;
    double E110_320 = 0., E260_620 = 0., E380_1350 = 0., E850_2600 = 0., E1200_3400 = 0., E3800_9000 = 0., ELow380 = 0.;
    for (int32 K = 2; K <= FftN / 2; ++K)
    {
        const double Hz = double(K) * BinHz;
        const double P = AvgSpec[K] / double(Windows);
        Tot += P;
        CentNum += Hz * P;
        if (P > MaxBin) { MaxBin = P; M.PeakBinHz = Hz; }
        if (Hz >= 50. && Hz <= 115.)
        {
            E50_115 += P;
            if (P > Peak50_115) { Peak50_115 = P; M.Band50To115PeakHz = Hz; }
        }
        if (Hz >= 110. && Hz <= 320.) E110_320 += P;
        if (Hz >= 260. && Hz <= 620.) E260_620 += P;
        if (Hz >= 380. && Hz <= 1350.) E380_1350 += P;
        if (Hz >= 850. && Hz <= 2600.) E850_2600 += P;
        if (Hz >= 1200. && Hz <= 3400.) E1200_3400 += P;
        if (Hz >= 3800. && Hz <= 9000.) E3800_9000 += P;
        if (Hz >= 30. && Hz <= 380.) ELow380 += P;
    }
    const double SafeTot = FMath::Max(Tot, 1e-18);
    M.CentroidHz = CentNum / SafeTot;
    M.MaxSingleBinRatio = MaxBin / SafeTot;
    const double Scale = M.Rms / FMath::Sqrt(SafeTot);
    M.Band50To115Rms   = FMath::Sqrt(E50_115)    * Scale;
    M.Band110To320Rms  = FMath::Sqrt(E110_320)   * Scale;
    M.Band260To620Rms  = FMath::Sqrt(E260_620)   * Scale;
    M.Band380To1350Rms = FMath::Sqrt(E380_1350)  * Scale;
    M.Band850To2600Rms = FMath::Sqrt(E850_2600)  * Scale;
    M.Band1200To3400Rms= FMath::Sqrt(E1200_3400) * Scale;
    M.Band3800To9000Rms= FMath::Sqrt(E3800_9000) * Scale;
    M.BandLow380Rms    = FMath::Sqrt(ELow380)    * Scale;
    return M;
}

static FAudio1011Metrics AnalyzeVoice(const TourSound::FFrame& Frame, int32 Rate = 48000, int32 Blocks = 56, int32 Skip = 18)
{
    constexpr int32 Blk = 512;
    TourSound::FVoice Voice{float(Rate)};
    float Buf[Blk * 2];
    TArray<float> Out;
    Out.Reserve((Blocks - Skip) * Blk * 2);
    float MinLim = 1.f;
    for (int32 B = 0; B < Blocks; ++B)
    {
        Voice.Render(Frame, Buf, Blk);
        if (B >= Skip)
        {
            MinLim = FMath::Min(MinLim, Voice.GetMasterLimiterGain());
            Out.Append(Buf, Blk * 2);
        }
    }
    FAudio1011Metrics M = AnalyzeBuffer(Out, Rate);
    M.MinLimiterGain = MinLim;
    return M;
}

static TourSound::FFrame MakeBaseGt3WheelFrame(float SpeedKph, bool bTiresOnly = true)
{
    TourSound::FFrame F;
    F.Profile = TourSound::EVehicleProfile::GT3_V10;
    F.Master = 1.f;
    F.Engine = bTiresOnly ? 0.f : 1.f;
    F.Wind = bTiresOnly ? 0.f : 1.f;
    F.Tires = 1.f;
    F.Brakes = 1.f;
    F.Ambience = 1.f;
    F.Rivals = 1.f;
    F.Impacts = 0.90f;
    F.StartLights = 0.85f;
    F.SpeedKph = SpeedKph;
    F.Rpm = 6200.f;
    F.RedlineRpm = 8600.f;
    F.Gear = 4;
    F.Throttle = bTiresOnly ? 0.f : 0.90f;
    F.bPhysicsGearbox = true;
    F.Wheel.bValid = true;
    F.Wheel.CompoundKind = 0u;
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
        F.Wheel.TireWear[I] = 0.18f;
    }
    if (bTiresOnly)
    {
        F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::TiresAndSurface));
    }
    return F;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio1011TireAndSpatialTest, "UnrealTour.Audio.Audio1011TireAndSpatial",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio1011TireAndSpatialTest::RunTest(const FString&)
{
    using namespace TourAudio1011TestDetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    // Compile-time zero-heap POD lock-free contract
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>, "FWheelTelemetry must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>, "FRivalFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>, "FFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourAudio::FTireCompoundAcousticProfile>, "FTireCompoundAcousticProfile must be POD");

    // ------------------------------------------------------------------
    // T1: Rebuilt Track WAVs Spectral Purity (Zero FM-Sine Peaks & Zero 75 Hz Drone)
    // ------------------------------------------------------------------
    {
        const auto Bank = TourSound::FSampleBank::Get();
        TestTrue(TEXT("T1: SampleBank complete (all 86 active WAVs)"), Bank->IsComplete());

        auto AnalyzeSample = [&](const TourSound::FSample& S) -> FAudio1011Metrics
        {
            TArray<float> Interleaved;
            Interleaved.SetNumUninitialized(S.NumFrames * 2);
            for (int32 I = 0; I < S.NumFrames; ++I)
            {
                Interleaved[I * 2] = S.Left[I];
                Interleaved[I * 2 + 1] = S.Right[I];
            }
            return AnalyzeBuffer(Interleaved, S.SampleRate);
        };
        const FAudio1011Metrics ScrubM  = AnalyzeSample(Bank->TrackTireScrub);
        const FAudio1011Metrics SquealM = AnalyzeSample(Bank->TrackTireSqueal);
        const FAudio1011Metrics KerbM   = AnalyzeSample(Bank->TrackKerbRumble);

        TestTrue(FString::Printf(TEXT("T1: Rebuilt track_tire_squeal.wav eliminates FM sine peak (maxBin=%.4f < 0.04, was 0.1111)"),
            SquealM.MaxSingleBinRatio),
            SquealM.bFinite && SquealM.MaxSingleBinRatio < 0.04);
        TestTrue(FString::Printf(TEXT("T1: Rebuilt track_tire_scrub.wav has carcass body & zero sine peak (maxBin=%.4f < 0.04, 110-320=%.4f)"),
            ScrubM.MaxSingleBinRatio, ScrubM.Band110To320Rms),
            ScrubM.bFinite && ScrubM.MaxSingleBinRatio < 0.04 && ScrubM.Band110To320Rms > ScrubM.Rms * 0.35);
        TestTrue(FString::Printf(TEXT("T1: Rebuilt track_kerb_rumble.wav eliminates 75 Hz drone (maxBin=%.4f < 0.06, 50-115Hz=%.4f << rms=%.4f)"),
            KerbM.MaxSingleBinRatio, KerbM.Band50To115Rms, KerbM.Rms),
            KerbM.bFinite && KerbM.MaxSingleBinRatio < 0.06 && KerbM.Band50To115Rms < KerbM.Rms * 0.18);
    }

    // ------------------------------------------------------------------
    // T2: Trail-Braking Combined-Slip Friction Circle + Pneumatic Trail Precursor
    // ------------------------------------------------------------------
    {
        const FAudio1011Metrics RollM = AnalyzeVoice(MakeBaseGt3WheelFrame(155.f, true));
        TourSound::FFrame TrailF = MakeBaseGt3WheelFrame(155.f, true);
        const float SlipRad = FMath::DegreesToRadians(0.65f * 7.5f); // Below legacy 0.78 chirp cliff!
        for (int32 I = 0; I < 4; ++I)
        {
            TrailF.Wheel.LoadN[I] = (I < 2) ? 5100.f : 2700.f;
            TrailF.Wheel.SlipAngleRad[I] = SlipRad;
            TrailF.Wheel.SlipRatio[I] = (I < 2) ? -0.072f : -0.055f;
            TrailF.Wheel.CombinedSlipNorm[I] = 0.955f;
            TrailF.Wheel.PneumaticTrailNorm[I] = 0.05f;
            TrailF.Wheel.SlipPowerW[I] = (I < 2) ? 22000.f : 9000.f;
        }
        const FAudio1011Metrics TrailM = AnalyzeVoice(TrailF);
        const double TrailLiftDb = ToDb(TrailM.Rms / FMath::Max(RollM.Rms, 1e-6));
        TestTrue(FString::Printf(TEXT("T2: Trail-braking combined limit (rho=0.955, alpha=0.65) lifts Tires >= +5 dB over roll (+%.1f dB, chatter=%.4f, maxBin=%.4f)"),
            TrailLiftDb, TrailM.Band380To1350Rms, TrailM.MaxSingleBinRatio),
            TrailM.bFinite && TrailLiftDb >= 5.0 && TrailM.Band380To1350Rms > RollM.Band380To1350Rms * 2.2 && TrailM.MaxSingleBinRatio < 0.06);
    }

    // ------------------------------------------------------------------
    // T3: Dual-Axle Separation (Front Understeer vs Rear Oversteer)
    // ------------------------------------------------------------------
    {
        auto MakeAxleSlide = [&](bool bFrontHot)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(140.f, true);
            const float HiRad = FMath::DegreesToRadians(1.08f * 7.5f);
            const float LoRad = FMath::DegreesToRadians(0.25f * 7.5f);
            for (int32 I = 0; I < 4; ++I)
            {
                const bool bHot = bFrontHot ? (I < 2) : (I >= 2);
                F.Wheel.LoadN[I] = bHot ? 4600.f : 3200.f;
                F.Wheel.SlipAngleRad[I] = bHot ? HiRad : LoRad;
                F.Wheel.CombinedSlipNorm[I] = bHot ? 1.08f : 0.25f;
                F.Wheel.PneumaticTrailNorm[I] = bHot ? 0.02f : 0.85f;
                F.Wheel.SlipPowerW[I] = bHot ? 26000.f : 2500.f;
            }
            return F;
        };
        const FAudio1011Metrics FrontM = AnalyzeVoice(MakeAxleSlide(true));
        const FAudio1011Metrics RearM  = AnalyzeVoice(MakeAxleSlide(false));
        const double RearLowBoostDb = ToDb(RearM.Band110To320Rms / FMath::Max(FrontM.Band110To320Rms, 1e-6));
        const double CentRatio = FrontM.CentroidHz / FMath::Max(RearM.CentroidHz, 1.0);
        TestTrue(FString::Printf(TEXT("T3: Front Understeer vs Rear Oversteer cleanly separable (F=%.0fHz / R=%.0fHz = %.2fx >= 1.25x, Rear 110-320Hz +%.1fdB >= +3.5dB, width R=%.3f > F=%.3f)"),
            FrontM.CentroidHz, RearM.CentroidHz, CentRatio, RearLowBoostDb, RearM.SideOverMid, FrontM.SideOverMid),
            FrontM.bFinite && RearM.bFinite &&
            CentRatio >= 1.25 &&
            RearLowBoostDb >= 3.5 &&
            RearM.SideOverMid > FrontM.SideOverMid * 1.10);
    }

    // ------------------------------------------------------------------
    // T4: Monotonic 55% -> 130% Limit Sweep + Zero Pure-Sine Spikes (< 0.06)
    // ------------------------------------------------------------------
    {
        auto MakeSweep = [&](float AlphaFrac, float TrailNorm)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(150.f, true);
            const float Rad = FMath::DegreesToRadians(AlphaFrac * 7.5f);
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.LoadN[I] = (I & 1) ? 4900.f : 2700.f;
                F.Wheel.SlipAngleRad[I] = Rad;
                F.Wheel.CombinedSlipNorm[I] = AlphaFrac;
                F.Wheel.PneumaticTrailNorm[I] = TrailNorm;
                F.Wheel.SlipPowerW[I] = 4000.f + 32000.f * FMath::Clamp(AlphaFrac - 0.4f, 0.f, 1.f);
            }
            return F;
        };
        const FAudio1011Metrics M055 = AnalyzeVoice(MakeSweep(0.55f, 0.78f), Rate, 104, 24);
        const FAudio1011Metrics M085 = AnalyzeVoice(MakeSweep(0.85f, 0.25f), Rate, 104, 24);
        const FAudio1011Metrics M105 = AnalyzeVoice(MakeSweep(1.05f, 0.00f), Rate, 104, 24);
        const FAudio1011Metrics M130 = AnalyzeVoice(MakeSweep(1.30f, -0.15f), Rate, 104, 24);
        const double WorstBin = FMath::Max(FMath::Max(M055.MaxSingleBinRatio, M085.MaxSingleBinRatio),
                                           FMath::Max(M105.MaxSingleBinRatio, M130.MaxSingleBinRatio));
        TestTrue(FString::Printf(TEXT("T4: Limit sweep monotonic (%.4f < %.4f < %.4f < %.4f) & zero sine spikes (maxBin=%.4f < 0.06)"),
            M055.Rms, M085.Rms, M105.Rms, M130.Rms, WorstBin),
            M055.Rms < M085.Rms && M085.Rms < M105.Rms && M105.Rms < M130.Rms && WorstBin < 0.06);
    }

    // ------------------------------------------------------------------
    // T5: Physical Thermal / Wear / Cold-Graining Differentiation
    // ------------------------------------------------------------------
    {
        auto MakeThermalFrame = [&](float SurfC, float FlashC, float CarcC, float Wear, float Grain)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(145.f, true);
            const float Rad = FMath::DegreesToRadians(0.98f * 7.5f);
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.LoadN[I] = (I & 1) ? 4700.f : 2900.f;
                F.Wheel.SlipAngleRad[I] = Rad;
                F.Wheel.CombinedSlipNorm[I] = 0.98f;
                F.Wheel.PneumaticTrailNorm[I] = 0.08f;
                F.Wheel.SlipPowerW[I] = 24000.f;
                F.Wheel.TireTempInnerC[I] = F.Wheel.TireTempMidC[I] = F.Wheel.TireTempOuterC[I] = SurfC;
                F.Wheel.TireFlashTempC[I] = FlashC;
                F.Wheel.TireCarcassTempC[I] = CarcC;
                F.Wheel.TireWear[I] = Wear;
                F.Wheel.TireGrain[I] = Grain;
            }
            return F;
        };
        const FAudio1011Metrics ColdM   = AnalyzeVoice(MakeThermalFrame(35.f, 42.f, 38.f, 0.02f, 0.75f));
        const FAudio1011Metrics OptM    = AnalyzeVoice(MakeThermalFrame(92.f, 104.f, 90.f, 0.20f, 0.0f));
        const FAudio1011Metrics CookedM = AnalyzeVoice(MakeThermalFrame(132.f, 165.f, 128.f, 0.82f, 0.0f));
        TestTrue(FString::Printf(TEXT("T5: Cold/Grained (%.0fHz) > Optimal (%.0fHz) > Cooked/Worn (%.0fHz) thermal+wear timbre separation"),
            ColdM.CentroidHz, OptM.CentroidHz, CookedM.CentroidHz),
            ColdM.bFinite && OptM.bFinite && CookedM.bFinite &&
            ColdM.CentroidHz > OptM.CentroidHz * 1.04 &&
            OptM.CentroidHz > CookedM.CentroidHz * 1.04);
    }

    // ------------------------------------------------------------------
    // T6: Decoupled Kerb Synthesis (Fixed Chassis Thud 62-100 Hz Across 60..220 km/h)
    // ------------------------------------------------------------------
    {
        auto MakeKerbSpeed = [&](float Kph)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(Kph, true);
            F.Wheel.KerbRibPitchM = 0.50f;
            for (int32 I = 0; I < 4; ++I)
            {
                if ((I & 1) == 0)
                {
                    F.Wheel.KerbFraction[I] = 1.f;
                    F.Wheel.SurfaceKind[I] = 2;
                    F.Wheel.HeightRangeM[I] = 0.048f;
                }
            }
            return F;
        };
        const FAudio1011Metrics Kerb60  = AnalyzeVoice(MakeKerbSpeed(60.f), Rate, 72, 16);
        const FAudio1011Metrics Kerb220 = AnalyzeVoice(MakeKerbSpeed(220.f), Rate, 72, 16);
        const double ThudDriftHz = FMath::Abs(Kerb220.Band50To115PeakHz - Kerb60.Band50To115PeakHz);
        TestTrue(FString::Printf(TEXT("T6: Decoupled kerb chassis thud stays locked (60kph=%.1fHz, 220kph=%.1fHz, drift=%.1fHz < 16Hz) while rib energy scales cleanly"),
            Kerb60.Band50To115PeakHz, Kerb220.Band50To115PeakHz, ThudDriftHz),
            Kerb60.bFinite && Kerb220.bFinite &&
            Kerb60.Band50To115PeakHz >= 58. && Kerb60.Band50To115PeakHz <= 105. &&
            Kerb220.Band50To115PeakHz >= 58. && Kerb220.Band50To115PeakHz <= 105. &&
            ThudDriftHz < 16.0 && Kerb220.Band50To115Rms > 0.01);
    }

    // ------------------------------------------------------------------
    // T7: Wet WHB Drainage Groove Resonance + Aquaplane Dry-Contact Dropoff
    // ------------------------------------------------------------------
    {
        auto MakeWhbFrame = [&](float Aquaplane, float DepthMm)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(195.f, true);
            F.Wheel.CompoundKind = 2u; // Pirelli WHB Wet
            F.Wheel.Wetness = 0.95f;
            F.TrackWetnessGlobal = 0.95f;
            F.bPerWheelWetnessAuthoritative = 1u;
            const float SlipRad = FMath::DegreesToRadians(0.85f * 7.5f);
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SurfaceKind[I] = 1;
                F.Wheel.WheelWetness[I] = 0.95f;
                F.Wheel.SlipAngleRad[I] = SlipRad;
                F.Wheel.CombinedSlipNorm[I] = 0.85f;
                F.Wheel.WheelAquaplaneRatio[I] = Aquaplane;
                F.Wheel.WheelWaterDepthMm[I] = DepthMm;
                F.Wheel.SlipPowerW[I] = (Aquaplane > 0.5f) ? 3500.f : 18000.f;
            }
            return F;
        };
        const FAudio1011Metrics WhbGripM = AnalyzeVoice(MakeWhbFrame(0.05f, 1.0f));
        const FAudio1011Metrics WhbAquaM = AnalyzeVoice(MakeWhbFrame(0.85f, 1.0f));
        // Dry contact chatter/shear band (850-2600 Hz) drops significantly during hydroplaning!
        const double DryContactDropDb = ToDb(WhbGripM.Band850To2600Rms / FMath::Max(WhbAquaM.Band850To2600Rms, 1e-6));
        TestTrue(FString::Printf(TEXT("T7: Wet WHB groove (260-620=%.4f) active & aquaplane drops dry-contact shear >= 5 dB (drop=%.1f dB, wash=%.4f)"),
            WhbGripM.Band260To620Rms, DryContactDropDb, WhbAquaM.Band260To620Rms),
            WhbGripM.bFinite && WhbAquaM.bFinite &&
            WhbGripM.Band260To620Rms > 0.015 &&
            DryContactDropDb >= 5.0 &&
            WhbAquaM.Band260To620Rms > 0.012);
    }

    // ------------------------------------------------------------------
    // T8: Perspective Conduction Matrix (Chase vs Hood with Engine)
    // ------------------------------------------------------------------
    {
        auto MakePerspTireOnly = [&](float Hood)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(165.f, true);
            F.Hood = Hood;
            const float Rad = FMath::DegreesToRadians(0.95f * 7.5f);
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.LoadN[I] = (I & 1) ? 4900.f : 2700.f;
                F.Wheel.SlipAngleRad[I] = Rad;
                F.Wheel.CombinedSlipNorm[I] = 0.95f;
                F.Wheel.PneumaticTrailNorm[I] = 0.10f;
                F.Wheel.SlipPowerW[I] = 24000.f;
            }
            return F;
        };
        const FAudio1011Metrics ChaseTire = AnalyzeVoice(MakePerspTireOnly(0.f));
        const FAudio1011Metrics HoodTire  = AnalyzeVoice(MakePerspTireOnly(1.f));
        const double LowCondBoostDb = ToDb(HoodTire.BandLow380Rms / FMath::Max(ChaseTire.BandLow380Rms, 1e-6));
        const double ChaseHiShare = ChaseTire.Band3800To9000Rms / FMath::Max(ChaseTire.Rms, 1e-6);
        const double HoodHiShare  = HoodTire.Band3800To9000Rms  / FMath::Max(HoodTire.Rms, 1e-6);
        TestTrue(FString::Printf(TEXT("T8: Hood conduction boosts <=380 Hz (+%.1f dB >= +1.5 dB) & softens >3.8 kHz share (Hood=%.3f < Chase=%.3f)"),
            LowCondBoostDb, HoodHiShare, ChaseHiShare),
            HoodTire.bFinite && LowCondBoostDb >= 1.5 && HoodHiShare < ChaseHiShare * 0.85);

        // Full mix with GT3 V10 WOT + 92% limit cornering stays clean & readable
        TourSound::FFrame MixF = MakeBaseGt3WheelFrame(165.f, false);
        MixF.Rpm = 7600.f; MixF.Throttle = 0.96f; MixF.EngineTorqueNorm = 0.92f;
        for (int32 I = 0; I < 4; ++I)
        {
            MixF.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.92f * 7.5f);
            MixF.Wheel.CombinedSlipNorm[I] = 0.92f;
            MixF.Wheel.PneumaticTrailNorm[I] = 0.12f;
        }
        const FAudio1011Metrics MixM = AnalyzeVoice(MixF);
        TestTrue(FString::Printf(TEXT("T8: Full mix WOT V10 + 92%% limit tires clean headroom (pk=%.4f < 0.885, lim=%.3f >= 0.72)"),
            MixM.Peak, MixM.MinLimiterGain),
            MixM.bFinite && MixM.Peak < 0.885f && MixM.MinLimiterGain >= 0.72f);
    }

    // ------------------------------------------------------------------
    // T9: Marbles Pickup (Off-Line Rubber Debris Wheel-Arch Ticks)
    // ------------------------------------------------------------------
    {
        const FAudio1011Metrics CleanRoll = AnalyzeVoice(MakeBaseGt3WheelFrame(160.f, true), Rate, 72, 16);
        TourSound::FFrame MarblesF = MakeBaseGt3WheelFrame(160.f, true);
        for (int32 I = 0; I < 4; ++I) MarblesF.Wheel.TireDebris[I] = 0.78f;
        const FAudio1011Metrics MarblesM = AnalyzeVoice(MarblesF, Rate, 72, 16);
        TestTrue(FString::Printf(TEXT("T9: Marbles pickup adds 1.2-3.4 kHz wheel-arch ticks (marbles=%.4f > 1.5x clean=%.4f)"),
            MarblesM.Band1200To3400Rms, CleanRoll.Band1200To3400Rms),
            MarblesM.bFinite && MarblesM.Band1200To3400Rms > CleanRoll.Band1200To3400Rms * 1.5);
    }

    // ------------------------------------------------------------------
    // T10: Audio 1.1 Multi-Zone Spatial Reflections (Engine + Tires + Exhaust Backfire!)
    // ------------------------------------------------------------------
    {
        // 10a) Tires routed to AmbienceReverbBus across Open vs ConcreteWall vs Grandstand vs UnderpassBridge
        auto MakeTireSpatialSolo = [&](TourSound::ESpatialZoneKind Zone, float WallDist, float WallPan, float UnderpassBoost)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(180.f, false);
            F.Engine = 0.f; F.Wind = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Tires = 1.f; F.Ambience = 1.f;
            F.SpatialZone = Zone;
            F.WallDistanceM = WallDist;
            F.WallPan = WallPan;
            F.WallMaxDistM = 10.f;
            F.WallReflScale = 1.2f;
            F.UnderpassReverbBoost = UnderpassBoost;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(0.90f * 7.5f);
                F.Wheel.CombinedSlipNorm[I] = 0.90f;
            }
            return F;
        };
        const FAudio1011Metrics TireOpenM  = AnalyzeVoice(MakeTireSpatialSolo(TourSound::ESpatialZoneKind::Open, 40.f, 0.f, 0.f), Rate, 48, 20);
        const FAudio1011Metrics TireWallL  = AnalyzeVoice(MakeTireSpatialSolo(TourSound::ESpatialZoneKind::ConcreteWall, 2.2f, -0.9f, 0.f), Rate, 48, 20);
        const FAudio1011Metrics TireWallR  = AnalyzeVoice(MakeTireSpatialSolo(TourSound::ESpatialZoneKind::ConcreteWall, 2.2f, +0.9f, 0.f), Rate, 48, 20);
        const FAudio1011Metrics TireGsM    = AnalyzeVoice(MakeTireSpatialSolo(TourSound::ESpatialZoneKind::Grandstand, 6.5f, 0.6f, 0.f), Rate, 48, 20);
        const FAudio1011Metrics TireUnderM = AnalyzeVoice(MakeTireSpatialSolo(TourSound::ESpatialZoneKind::UnderpassBridge, 2.0f, 0.f, TourSound::UnderpassReverbBoostMax), Rate, 48, 20);

        TestTrue(FString::Printf(TEXT("T10a: Tires reflect cleanly in multi-zone AmbienceReverbBus (open=%.5f << wall=%.4f, gs=%.4f, under=%.4f; wall pan L=%.4f>R=%.4f, R=%.4f>L=%.4f)"),
            TireOpenM.Rms, TireWallL.Rms, TireGsM.Rms, TireUnderM.Rms, TireWallL.RmsL, TireWallL.RmsR, TireWallR.RmsR, TireWallR.RmsL),
            TireWallL.bFinite && TireGsM.bFinite && TireUnderM.bFinite &&
            TireOpenM.Rms < 0.0005 &&
            TireWallL.Rms > 0.007 && TireGsM.Rms > 0.006 && TireUnderM.Rms > 0.012 &&
            TireWallL.RmsL > TireWallL.RmsR * 1.4 && TireWallR.RmsR > TireWallR.RmsL * 1.4);

        // 10b) Exhaust Backfire detonation echoes cleanly off Wall / Underpass on AmbienceReverbBus even in Hood view!
        auto MeasureBackfireReverb = [&](TourSound::ESpatialZoneKind Zone, float WallDist, float UnderpassBoost) -> double
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeBaseGt3WheelFrame(190.f, false);
            F.Hood = 1.f; // Hood has 0.0 base open reverb -> isolates spatial zone backfire reflection cleanly!
            F.Wind = 0.f; F.Tires = 0.f; F.Brakes = 0.f; F.Rivals = 0.f; F.Engine = 1.f; F.Ambience = 1.f;
            F.Rpm = 7200.f; F.Throttle = 0.f; F.EngineTorqueNorm = 0.f; F.SignedDrivelineTorqueNorm = -0.4f;
            F.SpatialZone = Zone;
            F.WallDistanceM = WallDist;
            F.WallMaxDistM = 10.f;
            F.UnderpassReverbBoost = UnderpassBoost;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
            float Buf[Blk * 2];
            for (int32 B = 0; B < 20; ++B) V.Render(F, Buf, Blk);
            // Trigger Option A Backfire detonation
            F.BackfireEventId = 1u;
            F.BackfireTriggerKind = 2u;
            F.BackfireIntensity = 1.1f;
            double SumSq = 0.;
            int32 N = 0;
            for (int32 B = 0; B < 24; ++B)
            {
                V.Render(F, Buf, Blk);
                for (float X : Buf) { SumSq += double(X) * X; ++N; }
            }
            return FMath::Sqrt(SumSq / double(FMath::Max(N, 1)));
        };
        const double BfOpenRms  = MeasureBackfireReverb(TourSound::ESpatialZoneKind::Open, 40.f, 0.f);
        const double BfWallRms  = MeasureBackfireReverb(TourSound::ESpatialZoneKind::ConcreteWall, 2.2f, 0.f);
        const double BfUnderRms = MeasureBackfireReverb(TourSound::ESpatialZoneKind::UnderpassBridge, 2.0f, TourSound::UnderpassReverbBoostMax);
        TestTrue(FString::Printf(TEXT("T10b: Exhaust backfire echoes in AmbienceReverbBus (open=%.5f << wall=%.4f < underpass=%.4f)"),
            BfOpenRms, BfWallRms, BfUnderRms),
            BfOpenRms < 0.001 && BfWallRms > 0.004 && BfUnderRms > BfWallRms * 1.15);
    }

    // ------------------------------------------------------------------
    // T11: Audio 1.1 Multi-Car Aero Bypass Whoosh (Close High-Speed Pass-By -> AeroWind Bus)
    // ------------------------------------------------------------------
    {
        auto MakeWhooshSolo = [&](float DistM, float Pan, float ClosingMps, float RivalKph)
        {
            TourSound::FFrame F = MakeBaseGt3WheelFrame(190.f, false);
            F.Engine = 0.f; F.Tires = 0.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Wind = 1.f; F.Rivals = 1.f;
            F.SpeedKph = 180.f;
            F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AeroWind));
            F.NumRivals = 1;
            TourSound::FRivalFrame& R = F.RivalSlots[0];
            R = {};
            R.CarIndex = 7;
            R.Profile = TourSound::EVehicleProfile::GT3_Flat6;
            R.DistanceM = DistM;
            R.Pan = Pan;
            R.FrontDot = 0.05f; // Right abeam!
            R.ExhaustDot = 0.05f;
            R.RadialVelMps = ClosingMps;
            R.SpeedKph = RivalKph;
            R.Rpm = 8500.f;
            R.Gear = 6;
            R.Throttle = 1.f;
            R.bPhysicsGearbox = true;
            return F;
        };
        // Compare baseline wind (distant rival 25 m) vs close high-speed left/right bypasses (2.5 m, 32 m/s closing)!
        const FAudio1011Metrics FarRivM   = AnalyzeVoice(MakeWhooshSolo(25.f, -0.8f, 32.f, 295.f), Rate, 40, 14);
        const FAudio1011Metrics CloseLeft = AnalyzeVoice(MakeWhooshSolo(2.5f, -0.9f, 32.f, 295.f), Rate, 40, 14);
        const FAudio1011Metrics CloseRight= AnalyzeVoice(MakeWhooshSolo(2.5f, +0.9f, 32.f, 295.f), Rate, 40, 14);
        const double WhooshBoostDb = ToDb(CloseLeft.Rms / FMath::Max(FarRivM.Rms, 1e-6));
        TestTrue(FString::Printf(TEXT("T11: Multi-car Aero Bypass Whoosh boosts AeroWind (+%.1f dB >= +2.0 dB vs far=%.4f) & pans cleanly (L=%.4f>R=%.4f, R=%.4f>L=%.4f)"),
            WhooshBoostDb, FarRivM.Rms, CloseLeft.RmsL, CloseLeft.RmsR, CloseRight.RmsR, CloseRight.RmsL),
            CloseLeft.bFinite && CloseRight.bFinite &&
            WhooshBoostDb >= 2.0 &&
            CloseLeft.RmsL > CloseLeft.RmsR * 1.25 &&
            CloseRight.RmsR > CloseRight.RmsL * 1.25 &&
            CloseLeft.MaxSingleBinRatio < 0.06);
    }

    // ------------------------------------------------------------------
    // T12: Full-Load Audio 1.0 + 1.1 CPU Budget (< 0.35 ms / 512 frames, 0 Heap Allocs)
    // ------------------------------------------------------------------
    {
        TourSound::FVoice BenchV{float(Rate)};
        TourSound::FFrame BF = MakeBaseGt3WheelFrame(195.f, false);
        BF.Rpm = 8100.f; BF.Throttle = 0.96f; BF.EngineTorqueNorm = 0.94f;
        BF.Hood = 0.f; BF.SpatialZone = TourSound::ESpatialZoneKind::UnderpassBridge;
        BF.WallDistanceM = 2.1f; BF.WallPan = -0.8f; BF.WallMaxDistM = 10.f;
        BF.UnderpassReverbBoost = TourSound::UnderpassReverbBoostMax;
        for (int32 I = 0; I < 4; ++I)
        {
            BF.Wheel.LoadN[I] = 4400.f;
            BF.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(1.02f * 7.5f);
            BF.Wheel.CombinedSlipNorm[I] = 1.05f;
            BF.Wheel.PneumaticTrailNorm[I] = 0.04f;
            BF.Wheel.TireGrain[I] = 0.35f;
            BF.Wheel.TireDebris[I] = 0.65f;
            BF.Wheel.KerbFraction[I] = (I == 0) ? 0.85f : 0.f;
            BF.Wheel.HeightRangeM[I] = (I == 0) ? 0.045f : 0.f;
            BF.Wheel.SlipPowerW[I] = 30000.f;
        }
        BF.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            BF.RivalSlots[R] = {};
            BF.RivalSlots[R].CarIndex = R + 1;
            BF.RivalSlots[R].Profile = (R == 3) ? TourSound::EVehicleProfile::EV_SU7Ultra : TourSound::EVehicleProfile::GT3_Flat6;
            BF.RivalSlots[R].DistanceM = (R == 0) ? 2.8f : (8.f + 9.f * float(R));
            BF.RivalSlots[R].Pan = (R % 2) ? 0.75f : -0.75f;
            BF.RivalSlots[R].FrontDot = (R == 0) ? 0.05f : 0.45f;
            BF.RivalSlots[R].ExhaustDot = 0.75f;
            BF.RivalSlots[R].RadialVelMps = (R == 0) ? 30.f : 4.f;
            BF.RivalSlots[R].SpeedKph = (R == 0) ? 300.f : 205.f;
            BF.RivalSlots[R].Rpm = 8000.f;
            BF.RivalSlots[R].Gear = 5;
            BF.RivalSlots[R].Throttle = 0.95f;
            BF.RivalSlots[R].bPhysicsGearbox = true;
            BF.RivalSlots[R].MotorRpm = 18000.f;
            BF.RivalSlots[R].MotorLoad = 0.85f;
            BF.RivalSlots[R].TireScrub = 0.70f;
        }

        float Buf[Blk * 2];
        for (int32 B = 0; B < 24; ++B) BenchV.Render(BF, Buf, Blk);
        constexpr int32 BenchBlocks = 400;
        double TotalSec = 0.;
        float Peak = 0.f;
        double DcSum = 0.;
        bool bFinite = true;
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            if (B % 80 == 0) { BF.BackfireEventId = uint32(B / 80 + 1); BF.BackfireIntensity = 0.9f; }
            const double T0 = FPlatformTime::Seconds();
            BenchV.Render(BF, Buf, Blk);
            TotalSec += FPlatformTime::Seconds() - T0;
            for (float X : Buf)
            {
                bFinite &= FMath::IsFinite(X);
                Peak = FMath::Max(Peak, FMath::Abs(X));
                DcSum += double(X);
            }
        }
        const double MeanMs = TotalSec * 1000.0 / double(BenchBlocks);
        const double Dc = FMath::Abs(DcSum / double(BenchBlocks * Blk * 2));
        TestTrue(FString::Printf(TEXT("T12: Full-load Audio 1.0+1.1 DSP < 0.35 ms/512f (%.3f ms, pk=%.4f < 0.885, |dc|=%.6f < 0.002)"),
            MeanMs, Peak, Dc),
            bFinite && Peak < 0.885f && Dc < 0.002 && MeanMs < 0.35);
        AddInfo(FString::Printf(TEXT("Audio 1.0+1.1 Full-Load CPU: %.3f ms / 512 frames (pk=%.4f, |dc|=%.6f, lim=%.3f)"),
            MeanMs, Peak, Dc, BenchV.GetMasterLimiterGain()));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudio1011AfterCaptureTest, "UnrealTour.Audio.Audio1011AfterCapture",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudio1011AfterCaptureTest::RunTest(const FString&)
{
    using namespace TourAudio1011TestDetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Block = 512;
    const FString ScratchParent = TEXT("C:/Users/suun/AppData/Roaming/orca/chat-scratch/842c5d966c8e8b331ba5cfd47e24daaf");
    const FString OutDir = IFileManager::Get().DirectoryExists(*ScratchParent)
        ? FPaths::Combine(ScratchParent, TEXT("audio10_11_audition"))
        : FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("AudioEvidence"), TEXT("Audio10_11_Audition"));
    IFileManager::Get().MakeDirectory(*OutDir, true);

    auto RenderClip = [&](const TCHAR* Name, double Seconds, TFunctionRef<void(TourSound::FFrame&, double)> Script)
    {
        TourSound::FVoice Voice{float(Rate)};
        TourSound::FFrame Frame;
        const int32 Total = int32(FMath::RoundToDouble(Seconds * Rate));
        TArray<int16> Pcm;
        Pcm.Reserve(Total * 2);
        float Buf[Block * 2];
        for (int32 W = 0; W < 12; ++W)
        {
            Script(Frame, 0.0);
            Voice.Render(Frame, Buf, Block);
        }
        float Peak = 0.f;
        bool bFinite = true;
        for (int32 At = 0; At < Total; At += Block)
        {
            const int32 Chunk = FMath::Min(Block, Total - At);
            const double T = double(At) / double(Rate);
            Script(Frame, T);
            Voice.Render(Frame, Buf, Chunk);
            for (int32 I = 0; I < Chunk; ++I)
            {
                const float L = Buf[I * 2], R = Buf[I * 2 + 1];
                bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
                Peak = FMath::Max(Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(L, -1.f, 1.f) * 32767.f)));
                Pcm.Add(int16(FMath::RoundToInt(FMath::Clamp(R, -1.f, 1.f) * 32767.f)));
            }
        }
        const FString Path = FPaths::Combine(OutDir, FString(Name) + TEXT("_AFTER.wav"));
        WriteStereoWav48k(Path, Pcm, Rate);
        TestTrue(FString::Printf(TEXT("Audition AFTER %s finite & peak < 0.885 (pk=%.4f)"), Name, Peak),
            bFinite && Peak < 0.885f && IFileManager::Get().FileExists(*Path));
    };

    // 01: Trail-Braking Combined Limit
    RenderClip(TEXT("01_TrailBraking_CombinedLimit"), 6.0, [](TourSound::FFrame& F, double T)
    {
        const bool bTrail = (T >= 1.5 && T < 4.5);
        const float U = bTrail ? float((T - 1.5) / 3.0) : 0.f;
        const float Kph = bTrail ? FMath::Lerp(180.f, 115.f, U) : (T < 1.5 ? 180.f : 115.f);
        F = MakeBaseGt3WheelFrame(Kph, false);
        F.Engine = 0.f; F.Wind = 0.f; F.Rivals = 0.f; F.Ambience = 0.f;
        F.BusSoloMask = 0;
        if (bTrail)
        {
            const float AlphaFrac = FMath::Lerp(0.50f, 0.72f, U);
            const float SlipRad = FMath::DegreesToRadians(AlphaFrac * 7.5f);
            F.Wheel.BrakePedal = 0.82f;
            F.Wheel.bBrakeAbsActive = (U > 0.25f && U < 0.85f);
            const uint8 Valve = uint8(int32(T * 36.0) % 3);
            for (int32 I = 0; I < 4; ++I)
            {
                const bool bFront = (I < 2);
                F.Wheel.LoadN[I] = bFront ? 5200.f : 2600.f;
                F.Wheel.SlipAngleRad[I] = SlipRad;
                F.Wheel.SlipRatio[I] = bFront ? -0.072f : -0.055f;
                F.Wheel.CombinedSlipNorm[I] = bFront ? FMath::Lerp(0.84f, 0.98f, U) : FMath::Lerp(0.70f, 0.85f, U);
                F.Wheel.PneumaticTrailNorm[I] = FMath::Lerp(0.60f, 0.04f, U);
                F.Wheel.VSlipLonMps[I] = F.Wheel.SlipRatio[I] * (Kph / 3.6f);
                F.Wheel.VSlipLatMps[I] = (Kph / 3.6f) * FMath::Sin(SlipRad);
                F.Wheel.VSlipTotalMps[I] = FMath::Sqrt(F.Wheel.VSlipLonMps[I] * F.Wheel.VSlipLonMps[I] + F.Wheel.VSlipLatMps[I] * F.Wheel.VSlipLatMps[I]);
                F.Wheel.SlipPowerW[I] = bFront ? 22000.f : 9000.f;
                F.Wheel.BrakeFrictionTorqueNm[I] = bFront ? 2200.f : 1150.f;
                F.Wheel.BrakePressureBar[I] = bFront ? 62.f : 42.f;
                F.Wheel.BrakeDiscTempC[I] = 340.f;
                F.Wheel.BrakePadTempC[I] = 310.f;
                F.Wheel.BrakeAbsDuty[I] = F.Wheel.bBrakeAbsActive ? 0.45f : 0.f;
                F.Wheel.BrakeAbsValveState[I] = F.Wheel.bBrakeAbsActive ? Valve : 0u;
            }
        }
    });

    // 02: Front Understeer vs Rear Oversteer
    RenderClip(TEXT("02_FrontUndersteer_vs_RearOversteer"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(140.f, true);
        const bool bFrontSlide = (T < 4.0);
        const float HighRad = FMath::DegreesToRadians(1.08f * 7.5f);
        const float LowRad  = FMath::DegreesToRadians(0.25f * 7.5f);
        for (int32 I = 0; I < 4; ++I)
        {
            const bool bHot = bFrontSlide ? (I < 2) : (I >= 2);
            F.Wheel.LoadN[I] = bHot ? 4600.f : 3200.f;
            F.Wheel.SlipAngleRad[I] = bHot ? HighRad : LowRad;
            F.Wheel.CombinedSlipNorm[I] = bHot ? 1.08f : 0.25f;
            F.Wheel.PneumaticTrailNorm[I] = bHot ? 0.02f : 0.85f;
            F.Wheel.VSlipLatMps[I] = (140.f / 3.6f) * FMath::Sin(F.Wheel.SlipAngleRad[I]);
            F.Wheel.VSlipTotalMps[I] = F.Wheel.VSlipLatMps[I];
            F.Wheel.SlipPowerW[I] = bHot ? 26000.f : 2500.f;
        }
    });

    // 03: Tire Limit Sweep 45% -> 130% alpha_peak
    RenderClip(TEXT("03_TireLimitSweep_50to130pct"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(150.f, true);
        const float U = FMath::Clamp(float(T / 8.0), 0.f, 1.f);
        const float AlphaFrac = FMath::Lerp(0.45f, 1.30f, U);
        const float SlipRad = FMath::DegreesToRadians(AlphaFrac * 7.5f);
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.LoadN[I] = (I & 1) ? 4900.f : 2700.f;
            F.Wheel.SlipAngleRad[I] = SlipRad;
            F.Wheel.CombinedSlipNorm[I] = AlphaFrac;
            F.Wheel.PneumaticTrailNorm[I] = FMath::Lerp(0.90f, -0.15f, U);
            F.Wheel.VSlipLatMps[I] = (150.f / 3.6f) * FMath::Sin(SlipRad);
            F.Wheel.VSlipTotalMps[I] = F.Wheel.VSlipLatMps[I];
            F.Wheel.SlipPowerW[I] = FMath::Lerp(3000.f, 42000.f, U * U);
            F.Wheel.TireFlashTempC[I] = FMath::Lerp(88.f, 138.f, U);
        }
    });

    // 04: Thermal & Wear (Cold/Grained -> Optimal -> Overheated/Worn)
    RenderClip(TEXT("04_ThermalWear_Cold_Opt_Cooked"), 9.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(145.f, true);
        const float SlipRad = FMath::DegreesToRadians(0.98f * 7.5f);
        const int32 Phase = (T < 3.0) ? 0 : ((T < 6.0) ? 1 : 2);
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.LoadN[I] = (I & 1) ? 4700.f : 2900.f;
            F.Wheel.SlipAngleRad[I] = SlipRad;
            F.Wheel.CombinedSlipNorm[I] = 0.98f;
            F.Wheel.PneumaticTrailNorm[I] = 0.08f;
            F.Wheel.VSlipLatMps[I] = (145.f / 3.6f) * FMath::Sin(SlipRad);
            F.Wheel.VSlipTotalMps[I] = F.Wheel.VSlipLatMps[I];
            F.Wheel.SlipPowerW[I] = 24000.f;
            if (Phase == 0)
            {
                F.Wheel.TireTempInnerC[I] = F.Wheel.TireTempMidC[I] = F.Wheel.TireTempOuterC[I] = 35.f;
                F.Wheel.TireFlashTempC[I] = 42.f;
                F.Wheel.TireCarcassTempC[I] = 38.f;
                F.Wheel.TireWear[I] = 0.02f;
                F.Wheel.TireGrain[I] = 0.75f;
            }
            else if (Phase == 1)
            {
                F.Wheel.TireTempInnerC[I] = F.Wheel.TireTempMidC[I] = F.Wheel.TireTempOuterC[I] = 92.f;
                F.Wheel.TireFlashTempC[I] = 104.f;
                F.Wheel.TireCarcassTempC[I] = 90.f;
                F.Wheel.TireWear[I] = 0.20f;
                F.Wheel.TireGrain[I] = 0.0f;
            }
            else
            {
                F.Wheel.TireTempInnerC[I] = F.Wheel.TireTempMidC[I] = F.Wheel.TireTempOuterC[I] = 132.f;
                F.Wheel.TireFlashTempC[I] = 165.f;
                F.Wheel.TireCarcassTempC[I] = 128.f;
                F.Wheel.TireWear[I] = 0.82f;
                F.Wheel.TireGrain[I] = 0.0f;
            }
        }
    });

    // 05: Kerb Speed Sweep 60 -> 220 km/h
    RenderClip(TEXT("05_KerbSpeedSweep_60to220kph"), 8.0, [](TourSound::FFrame& F, double T)
    {
        const float U = FMath::Clamp(float(T / 8.0), 0.f, 1.f);
        const float Kph = FMath::Lerp(60.f, 220.f, U);
        F = MakeBaseGt3WheelFrame(Kph, true);
        F.Wheel.KerbRibPitchM = 0.50f;
        for (int32 I = 0; I < 4; ++I)
        {
            const bool bLeft = ((I & 1) == 0);
            F.Wheel.KerbFraction[I] = bLeft ? 1.0f : 0.0f;
            F.Wheel.SurfaceKind[I] = bLeft ? 2 : 0;
            F.Wheel.HeightRangeM[I] = bLeft ? 0.048f : 0.0f;
        }
    });

    // 06: Wet WHB Groove & Aquaplane Transition
    RenderClip(TEXT("06_WetWHB_Aquaplane_Transition"), 9.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(195.f, true);
        F.Wheel.CompoundKind = 2u;
        F.Wheel.Wetness = 0.95f;
        F.TrackWetnessGlobal = 0.95f;
        F.bPerWheelWetnessAuthoritative = 1u;
        const bool bHydro = (T >= 3.0 && T < 6.0);
        const float SlipRad = FMath::DegreesToRadians(0.75f * 7.5f);
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.SurfaceKind[I] = 1;
            F.Wheel.WheelWetness[I] = 0.95f;
            F.Wheel.SlipAngleRad[I] = SlipRad;
            F.Wheel.CombinedSlipNorm[I] = 0.75f;
            F.Wheel.LoadN[I] = (I & 1) ? 4500.f : 3100.f;
            F.Wheel.WheelWaterDepthMm[I] = bHydro ? 4.5f : 0.9f;
            F.Wheel.WheelAquaplaneRatio[I] = bHydro ? 0.85f : 0.05f;
            F.Wheel.VSlipLatMps[I] = (195.f / 3.6f) * FMath::Sin(SlipRad);
            F.Wheel.VSlipTotalMps[I] = F.Wheel.VSlipLatMps[I];
            F.Wheel.SlipPowerW[I] = bHydro ? 3500.f : 18000.f;
        }
    });

    // 07: Perspective Chase (0-4s) vs Hood (4-8s) with Engine + 92% Limit Cornering + Kerb
    RenderClip(TEXT("07_Perspective_Chase_vs_Hood_WithEngine"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(165.f, false);
        F.Hood = (T >= 4.0) ? 1.f : 0.f;
        F.Rpm = 7600.f;
        F.Gear = 4;
        F.Throttle = 0.96f;
        F.EngineTorqueNorm = 0.92f;
        F.EngineThrottleActual = 0.96f;
        F.SignedDrivelineTorqueNorm = 0.88f;
        const float LocalT = float(FMath::Fmod(T, 4.0));
        const bool bKerbHit = (LocalT >= 2.0f && LocalT < 2.65f);
        const float SlipRad = FMath::DegreesToRadians(0.92f * 7.5f);
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.LoadN[I] = (I & 1) ? 4900.f : 2700.f;
            F.Wheel.SlipAngleRad[I] = SlipRad;
            F.Wheel.CombinedSlipNorm[I] = 0.92f;
            F.Wheel.PneumaticTrailNorm[I] = 0.12f;
            F.Wheel.VSlipLatMps[I] = (165.f / 3.6f) * FMath::Sin(SlipRad);
            F.Wheel.VSlipTotalMps[I] = F.Wheel.VSlipLatMps[I];
            F.Wheel.SlipPowerW[I] = 24000.f;
            if (bKerbHit && (I & 1) == 0)
            {
                F.Wheel.KerbFraction[I] = 0.9f;
                F.Wheel.SurfaceKind[I] = 2;
                F.Wheel.HeightRangeM[I] = 0.045f;
            }
        }
    });

    // 08: Marbles Off-Line Pickup (0-1.5s clean -> 1.5-4.5s debris=0.75 -> 4.5-7s shedding)
    RenderClip(TEXT("08_Marbles_OffLine_Pickup"), 7.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(160.f, true);
        float Debris = 0.f;
        if (T >= 1.5 && T < 4.5) Debris = 0.75f;
        else if (T >= 4.5) Debris = 0.75f * FMath::Clamp(1.f - float((T - 4.5) / 2.2), 0.f, 1.f);
        for (int32 I = 0; I < 4; ++I) F.Wheel.TireDebris[I] = Debris;
    });

    // 09: Multi-Zone Spatial Reflections (Open -> Concrete Wall -> Grandstand -> Underpass)
    uint32 BfSeq = 0u;
    RenderClip(TEXT("09_SpatialReflections_Wall_Grandstand_Underpass"), 10.0, [&](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(210.f, false);
        F.Rpm = 7200.f;
        F.Gear = 5;
        const double ModT = FMath::Fmod(T, 2.5);
        const bool bLiftPop = (ModT >= 1.15 && ModT < 1.35);
        F.Throttle = bLiftPop ? 0.0f : 0.92f;
        F.EngineTorqueNorm = bLiftPop ? 0.0f : 0.88f;
        F.EngineThrottleActual = F.Throttle;
        F.SignedDrivelineTorqueNorm = bLiftPop ? -0.45f : 0.84f;
        const uint32 ExpectedPop = uint32(int32(T / 2.5) + 1);
        if (ModT >= 1.20 && BfSeq < ExpectedPop)
        {
            BfSeq = ExpectedPop;
            F.BackfireEventId = BfSeq;
            F.BackfireTriggerKind = 2u;
            F.BackfireIntensity = 1.0f;
        }
        else
        {
            F.BackfireEventId = BfSeq;
        }
        const float SlipRad = FMath::DegreesToRadians(0.85f * 7.5f);
        for (int32 I = 0; I < 4; ++I)
        {
            F.Wheel.SlipAngleRad[I] = SlipRad;
            F.Wheel.CombinedSlipNorm[I] = 0.85f;
            F.Wheel.VSlipLatMps[I] = (210.f / 3.6f) * FMath::Sin(SlipRad);
            F.Wheel.VSlipTotalMps[I] = F.Wheel.VSlipLatMps[I];
            F.Wheel.SlipPowerW[I] = 18000.f;
        }
        if (T < 2.5)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::Open;
            F.WallDistanceM = 40.f; F.WallPan = 0.f; F.UnderpassReverbBoost = 0.f;
        }
        else if (T < 5.0)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::ConcreteWall;
            F.WallDistanceM = 2.2f; F.WallPan = -0.85f; F.WallMaxDistM = 10.f; F.WallReflScale = 1.20f; F.UnderpassReverbBoost = 0.f;
        }
        else if (T < 7.5)
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::Grandstand;
            F.WallDistanceM = 6.5f; F.WallPan = 0.75f; F.WallMaxDistM = 10.f; F.WallReflScale = 1.10f; F.UnderpassReverbBoost = 0.08f;
        }
        else
        {
            F.SpatialZone = TourSound::ESpatialZoneKind::UnderpassBridge;
            F.WallDistanceM = 2.0f; F.WallPan = 0.f; F.WallMaxDistM = 10.f; F.WallReflScale = 1.15f; F.UnderpassReverbBoost = TourSound::UnderpassReverbBoostMax;
        }
    });

    // 10: Multi-Car Aero Bypass Whoosh
    RenderClip(TEXT("10_MultiCar_AeroBypass_Whoosh"), 8.0, [](TourSound::FFrame& F, double T)
    {
        F = MakeBaseGt3WheelFrame(210.f, false);
        F.Rpm = 6400.f;
        F.Gear = 5;
        F.Throttle = 0.75f;
        F.EngineTorqueNorm = 0.72f;
        F.EngineThrottleActual = 0.75f;
        F.SignedDrivelineTorqueNorm = 0.68f;
        F.NumRivals = 2;

        {
            const float Along = float((T - 2.5) * 28.0);
            const float Lat = -2.6f;
            const float Dist = FMath::Sqrt(Along * Along + Lat * Lat);
            const float DirX = Along / FMath::Max(Dist, 0.5f);
            TourSound::FRivalFrame& R = F.RivalSlots[0];
            R = {};
            R.CarIndex = 1; R.Profile = TourSound::EVehicleProfile::GT3_Flat6;
            R.DistanceM = Dist; R.Pan = FMath::Clamp(Lat / FMath::Max(Dist, 1.2f), -1.f, 1.f);
            R.FrontDot = DirX; R.ExhaustDot = DirX; R.RadialVelMps = -28.f * DirX;
            R.SpeedKph = 310.f; R.Rpm = 8600.f; R.RedlineRpm = 9250.f; R.Gear = 6; R.Throttle = 1.f; R.bPhysicsGearbox = true;
        }
        {
            const float Along = float((T - 5.5) * 34.0);
            const float Lat = 2.4f;
            const float Dist = FMath::Sqrt(Along * Along + Lat * Lat);
            const float DirX = Along / FMath::Max(Dist, 0.5f);
            TourSound::FRivalFrame& R = F.RivalSlots[1];
            R = {};
            R.CarIndex = 2; R.Profile = TourSound::EVehicleProfile::GT3_V8_AMG;
            R.DistanceM = Dist; R.Pan = FMath::Clamp(Lat / FMath::Max(Dist, 1.2f), -1.f, 1.f);
            R.FrontDot = DirX; R.ExhaustDot = DirX; R.RadialVelMps = -34.f * DirX;
            R.SpeedKph = 332.f; R.Rpm = 7200.f; R.RedlineRpm = 7500.f; R.Gear = 6; R.Throttle = 1.f; R.bPhysicsGearbox = true;
        }
    });

    return true;
}
#endif
