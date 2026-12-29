#include "TourSound.h"
#include "../Track/TourCircuitSurvey.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"

namespace TourAudioRainTestDetail
{
struct FRainSpectralMetrics
{
    double Rms = 0.0;
    double RmsL = 0.0;
    double RmsR = 0.0;
    double CentroidHz = 0.0;
    double Band180To650Rms = 0.0;
    double Band1200To5500Rms = 0.0;
    double Band2000To7200Rms = 0.0;
    double Band6500To16000Rms = 0.0;
    double MaxSingleBinRatio = 0.0;
    double ImpulseCrestRatio = 0.0; // Max 4ms short-window RMS / median 4ms RMS (detects cabin raindrop transients)
    float Peak = 0.f;
    bool bFinite = true;
};

static double ToDb(double Linear)
{
    return 20.0 * FMath::LogX(10.0, FMath::Max(Linear, 1e-12));
}

static FRainSpectralMetrics AnalyzeSamples(const TArray<float>& StereoInterleaved, int32 Rate = 48000)
{
    FRainSpectralMetrics M;
    const int32 Frames = StereoInterleaved.Num() / 2;
    if (Frames <= 0) return M;

    TArray<float> Mono;
    Mono.SetNumUninitialized(Frames);
    double SumL = 0.0, SumR = 0.0;
    for (int32 I = 0; I < Frames; ++I)
    {
        const float L = StereoInterleaved[I * 2];
        const float R = StereoInterleaved[I * 2 + 1];
        M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
        M.Peak = FMath::Max(M.Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
        SumL += double(L) * L;
        SumR += double(R) * R;
        Mono[I] = 0.5f * (L + R);
    }
    M.RmsL = FMath::Sqrt(SumL / double(Frames));
    M.RmsR = FMath::Sqrt(SumR / double(Frames));
    M.Rms  = FMath::Sqrt((SumL + SumR) / (2.0 * double(Frames)));

    // 4 ms short-window crest ratio to detect discrete Hood/Cockpit raindrop transients vs steady rain bed.
    const int32 Win4Ms = FMath::Max(32, Rate / 250);
    const int32 NumShort = Frames / Win4Ms;
    if (NumShort >= 4)
    {
        TArray<double> ShortRms;
        ShortRms.Reserve(NumShort);
        double MaxShort = 0.0;
        for (int32 W = 0; W < NumShort; ++W)
        {
            double E = 0.0;
            const int32 Base = W * Win4Ms;
            for (int32 K = 0; K < Win4Ms; ++K)
            {
                const double X = double(Mono[Base + K]);
                E += X * X;
            }
            const double R = FMath::Sqrt(E / double(Win4Ms));
            ShortRms.Add(R);
            MaxShort = FMath::Max(MaxShort, R);
        }
        ShortRms.Sort();
        const double MedianShort = FMath::Max(ShortRms[ShortRms.Num() / 2], 1e-12);
        M.ImpulseCrestRatio = MaxShort / MedianShort;
    }

    // Welch averaged 4096-pt Hann FFT (or smaller power-of-2 if buffer is shorter, e.g. 512 for 15 ms puddle check).
    int32 N = 4096;
    while (N > Frames && N > 256) N >>= 1;
    const int32 NumWin = FMath::Max(1, Frames / N);

    TArray<double> AvgPwr;
    AvgPwr.SetNumZeroed(N / 2 + 1);
    TArray<double> Re, Im;
    Re.SetNumZeroed(N);
    Im.SetNumZeroed(N);

    double WinSqSum = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const double W = 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(N - 1)));
        WinSqSum += W * W;
    }
    const double NormScale = 2.0 / (double(N) * FMath::Max(WinSqSum, 1.0));

    for (int32 WIdx = 0; WIdx < NumWin; ++WIdx)
    {
        const int32 Base = WIdx * N;
        for (int32 I = 0; I < N; ++I)
        {
            const double W = 0.5 * (1.0 - FMath::Cos(2.0 * UE_DOUBLE_PI * double(I) / double(N - 1)));
            const float S = (Base + I < Frames) ? Mono[Base + I] : 0.f;
            Re[I] = double(S) * W;
            Im[I] = 0.0;
        }
        for (int32 I = 1, J = 0; I < N; ++I)
        {
            int32 Bit = N >> 1;
            for (; J & Bit; Bit >>= 1) J ^= Bit;
            J ^= Bit;
            if (I < J) { Swap(Re[I], Re[J]); Swap(Im[I], Im[J]); }
        }
        for (int32 Step = 2; Step <= N; Step <<= 1)
        {
            const double Ang = -2.0 * UE_DOUBLE_PI / double(Step);
            const double WLenR = FMath::Cos(Ang), WLenI = FMath::Sin(Ang);
            for (int32 I = 0; I < N; I += Step)
            {
                double WR = 1.0, WI = 0.0;
                const int32 Half = Step >> 1;
                for (int32 J = 0; J < Half; ++J)
                {
                    const int32 U = I + J;
                    const int32 V = U + Half;
                    const double TR = Re[V] * WR - Im[V] * WI;
                    const double TI = Re[V] * WI + Im[V] * WR;
                    Re[V] = Re[U] - TR;
                    Im[V] = Im[U] - TI;
                    Re[U] += TR;
                    Im[U] += TI;
                    const double NextR = WR * WLenR - WI * WLenI;
                    WI = WR * WLenI + WI * WLenR;
                    WR = NextR;
                }
            }
        }
        for (int32 K = 1; K < N / 2; ++K)
        {
            AvgPwr[K] += (Re[K] * Re[K] + Im[K] * Im[K]) * NormScale;
        }
    }

    double TotalPwr = 0.0, FreqNum = 0.0, MaxBinPwr = 0.0;
    double P180_650 = 0.0, P1200_5500 = 0.0, P2000_7200 = 0.0, P6500_16000 = 0.0;
    const double BinHz = double(Rate) / double(N);
    for (int32 K = 1; K < N / 2; ++K)
    {
        const double P = AvgPwr[K] / double(NumWin);
        const double Hz = double(K) * BinHz;
        TotalPwr += P;
        FreqNum += P * Hz;
        MaxBinPwr = FMath::Max(MaxBinPwr, P);
        if (Hz >= 180.0 && Hz <= 650.0)     P180_650    += P;
        if (Hz >= 1200.0 && Hz <= 5500.0)   P1200_5500  += P;
        if (Hz >= 2000.0 && Hz <= 7200.0)   P2000_7200  += P;
        if (Hz >= 6500.0 && Hz <= 16000.0)  P6500_16000 += P;
    }

    M.CentroidHz        = (TotalPwr > 1e-18) ? (FreqNum / TotalPwr) : 0.0;
    M.MaxSingleBinRatio = (TotalPwr > 1e-18) ? (MaxBinPwr / TotalPwr) : 0.0;
    M.Band180To650Rms   = FMath::Sqrt(P180_650);
    M.Band1200To5500Rms = FMath::Sqrt(P1200_5500);
    M.Band2000To7200Rms = FMath::Sqrt(P2000_7200);
    M.Band6500To16000Rms = FMath::Sqrt(P6500_16000);
    return M;
}

static FRainSpectralMetrics AnalyzeVoiceFrame(const TourSound::FFrame& Frame, int32 Rate = 48000,
    int32 MeasBlocks = 48, int32 WarmupBlocks = 24)
{
    constexpr int32 Blk = 512;
    TArray<float> WarmBuf;
    WarmBuf.SetNumZeroed(Blk * 2);
    TourSound::FVoice Voice{float(Rate)};
    for (int32 B = 0; B < WarmupBlocks; ++B)
    {
        Voice.Render(Frame, WarmBuf.GetData(), Blk);
    }
    TArray<float> MeasBuf;
    MeasBuf.SetNumZeroed(MeasBlocks * Blk * 2);
    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, MeasBuf.GetData() + B * Blk * 2, Blk);
    }
    return AnalyzeSamples(MeasBuf, Rate);
}

static TourSound::FFrame MakeDryBaselineFrame(float SpeedKph = 180.f,
    TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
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
    F.Impacts = 0.9f;
    F.SpeedKph = SpeedKph;
    F.Rpm = 6200.f;
    F.RedlineRpm = 8600.f;
    F.Gear = 4;
    F.Throttle = 0.85f;
    F.bPhysicsGearbox = TourSound::IsGt3IceProfile(Prof);
    F.Wheel.bValid = true;
    F.Wheel.CompoundKind = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    const float NomN = TourSound::IsGt3IceProfile(Prof) ? 3500.f : 6000.f;
    for (int32 I = 0; I < 4; ++I)
    {
        F.Wheel.NominalLoadN[I] = NomN;
        F.Wheel.LoadN[I] = NomN;
        F.Wheel.SurfaceKind[I] = 0;
        F.Wheel.RoadSpeedMps[I] = SpeedKph / 3.6f;
    }
    return F;
}

static TourSound::FFrame MakeTireSoloFrame(float SpeedKph = 180.f,
    TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
{
    TourSound::FFrame F = MakeDryBaselineFrame(SpeedKph, Prof);
    F.Engine = 0.f;
    F.Wind = 0.f;
    F.Brakes = 0.f;
    F.Ambience = 0.f;
    F.Rivals = 0.f;
    F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::TiresAndSurface));
    return F;
}

static TourSound::FFrame MakeRainSoloFrame(float RainIntensity, float Hood = 0.f,
    uint8 bTv = 0u, TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
{
    TourSound::FFrame F;
    F.Profile = Prof;
    F.Master = 1.f;
    F.Engine = 0.f;
    F.Wind = 0.f;
    F.Tires = 0.f;
    F.Brakes = 0.f;
    F.Rivals = 0.f;
    F.Ambience = 1.f;
    F.Hood = Hood;
    F.Far = (Hood < 0.5f) ? 0.f : 0.f;
    F.bTvBroadcast = bTv;
    F.SpeedKph = 100.f;
    F.RainIntensity = RainIntensity;
    F.RainWindSpeedMps = 6.f;
    F.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
    return F;
}
} // namespace TourAudioRainTestDetail

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudioDynamicRainTest,
    "UnrealTour.Audio.DynamicRain",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudioDynamicRainTest::RunTest(const FString&)
{
    using namespace TourAudioRainTestDetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    // Compile-time zero-heap-allocation POD invariant checks (W8).
    static_assert(std::is_trivially_copyable_v<TourSound::FWheelTelemetry>,
        "TourSound::FWheelTelemetry must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FRivalFrame>,
        "TourSound::FRivalFrame must remain lock-free POD");
    static_assert(std::is_trivially_copyable_v<TourSound::FFrame>,
        "TourSound::FFrame must remain lock-free POD");

    // =========================================================================
    // W1: Dry Zero-Regression (< 1e-6 diff, exact bypass, legacy wet compat)
    // =========================================================================
    {
        const TourSound::FFrame DryA = MakeDryBaselineFrame(180.f);
        TourSound::FFrame DryB = DryA;
        DryB.bPerWheelWetnessAuthoritative = 1u;
        DryB.RainIntensity = 0.f;
        DryB.TrackWetnessGlobal = 0.f;

        TourSound::FVoice VA{float(Rate)};
        TourSound::FVoice VB{float(Rate)};
        float BufA[Blk * 2], BufB[Blk * 2];
        double MaxDiff = 0.0;
        for (int32 B = 0; B < 40; ++B)
        {
            VA.Render(DryA, BufA, Blk);
            VB.Render(DryB, BufB, Blk);
            for (int32 I = 0; I < Blk * 2; ++I)
            {
                MaxDiff = FMath::Max(MaxDiff, double(FMath::Abs(BufA[I] - BufB[I])));
            }
        }
        TestTrue(FString::Printf(TEXT("W1: Dry zero-regression diff < 1e-6 (actual=%.8f)"), MaxDiff),
            MaxDiff < 1e-6);

        // Exact 0.0 output on AmbienceReverbBus when RainIntensity == 0 & UnderpassReverbBoost == 0.
        TourSound::FFrame DryRainSolo = MakeRainSoloFrame(0.f, 1.f, 0u);
        DryRainSolo.ResetId = 1u; // Snap initial State.Engine=0 so zero initial idle reverb enters Reflect ring
        const FRainSpectralMetrics DryRainM = AnalyzeVoiceFrame(DryRainSolo, Rate, 16, 8);
        TestTrue(FString::Printf(TEXT("W1: RainIntensity==0 exact bypass silence (peak=%.8f)"), DryRainM.Peak),
            DryRainM.bFinite && DryRainM.Peak <= 1e-6f);

        // Legacy wet-asphalt compatibility (TourSoundTests.cpp:2621-2628): bPerWheelWetnessAuthoritative == 0.
        const FRainSpectralMetrics DryTire180 = AnalyzeVoiceFrame(MakeTireSoloFrame(180.f), Rate, 32, 16);
        TourSound::FFrame LegacyWet180 = MakeTireSoloFrame(180.f);
        LegacyWet180.Wheel.Wetness = 1.f;
        for (int32 I = 0; I < 4; ++I) { LegacyWet180.Wheel.WheelWetness[I] = 1.f; LegacyWet180.Wheel.SurfaceKind[I] = 1; }
        const FRainSpectralMetrics LegacyWetM = AnalyzeVoiceFrame(LegacyWet180, Rate, 32, 16);
        TestTrue(FString::Printf(TEXT("W1: Legacy 180 km/h wet 2-7.2 kHz > 2.5x dry (wet=%.4f, dry=%.4f, ratio=%.2fx)"),
            LegacyWetM.Band2000To7200Rms, DryTire180.Band2000To7200Rms,
            LegacyWetM.Band2000To7200Rms / FMath::Max(DryTire180.Band2000To7200Rms, 1e-9)),
            LegacyWetM.Band2000To7200Rms > DryTire180.Band2000To7200Rms * 2.5);
    }

    // =========================================================================
    // W2: Rain Intensity Monotonicity, Perspective Separation & Zero Sine Spikes
    // =========================================================================
    {
        const FRainSpectralMetrics DrizzleM  = AnalyzeVoiceFrame(MakeRainSoloFrame(0.25f, 0.f, 0u), Rate, 48, 24);
        const FRainSpectralMetrics SteadyM   = AnalyzeVoiceFrame(MakeRainSoloFrame(0.60f, 0.f, 0u), Rate, 48, 24);
        const FRainSpectralMetrics DownpourM = AnalyzeVoiceFrame(MakeRainSoloFrame(1.00f, 0.f, 0u), Rate, 48, 24);

        TestTrue(FString::Printf(TEXT("W2: Monotonic rain RMS Drizzle(%.4f) < Steady(%.4f) < Downpour(%.4f)"),
            DrizzleM.Rms, SteadyM.Rms, DownpourM.Rms),
            DrizzleM.bFinite && SteadyM.bFinite && DownpourM.bFinite &&
            DrizzleM.Rms > 0.005 && DrizzleM.Rms < SteadyM.Rms * 0.80 && SteadyM.Rms < DownpourM.Rms * 0.85);

        const FRainSpectralMetrics HoodGt3M = AnalyzeVoiceFrame(
            MakeRainSoloFrame(0.80f, 1.f, 0u, TourSound::EVehicleProfile::GT3_V10), Rate, 64, 24);
        const FRainSpectralMetrics HoodSu7M = AnalyzeVoiceFrame(
            MakeRainSoloFrame(0.80f, 1.f, 0u, TourSound::EVehicleProfile::EV_SU7Ultra), Rate, 64, 24);
        const FRainSpectralMetrics ChaseM = AnalyzeVoiceFrame(
            MakeRainSoloFrame(0.80f, 0.f, 0u, TourSound::EVehicleProfile::GT3_V10), Rate, 64, 24);
        const FRainSpectralMetrics TvM = AnalyzeVoiceFrame(
            MakeRainSoloFrame(0.80f, 1.f, 1u, TourSound::EVehicleProfile::GT3_V10), Rate, 64, 24); // bTvBroadcast=1 overrides Hood!

        TestTrue(FString::Printf(TEXT("W2: Hood centroid < 2.8 kHz (GT3=%.0fHz, SU7=%.0fHz) vs Chase(%.0fHz)/TV(%.0fHz) > 3.5 kHz"),
            HoodGt3M.CentroidHz, HoodSu7M.CentroidHz, ChaseM.CentroidHz, TvM.CentroidHz),
            HoodGt3M.CentroidHz < 2800.0 && HoodSu7M.CentroidHz < 2800.0 &&
            ChaseM.CentroidHz > 3500.0 && TvM.CentroidHz > 3500.0);

        // Cabin raindrop impulses present in Hood (higher 4 ms crest ratio), zero in Chase & TV.
        TestTrue(FString::Printf(TEXT("W2: Hood detects cabin raindrop impulses (crest GT3=%.2f, SU7=%.2f) > Chase(%.2f)/TV(%.2f)"),
            HoodGt3M.ImpulseCrestRatio, HoodSu7M.ImpulseCrestRatio, ChaseM.ImpulseCrestRatio, TvM.ImpulseCrestRatio),
            HoodGt3M.ImpulseCrestRatio > ChaseM.ImpulseCrestRatio * 1.25 &&
            HoodSu7M.ImpulseCrestRatio > TvM.ImpulseCrestRatio * 1.15);

        // Zero mechanical pure tones across all rain modes.
        const double WorstBinRatio = FMath::Max(
            FMath::Max(DrizzleM.MaxSingleBinRatio, DownpourM.MaxSingleBinRatio),
            FMath::Max(HoodGt3M.MaxSingleBinRatio, ChaseM.MaxSingleBinRatio));
        TestTrue(FString::Printf(TEXT("W2: Zero pure-sine spikes MaxSingleBinRatio < 0.10 (worst=%.4f)"), WorstBinRatio),
            WorstBinRatio < 0.10);
    }

    // =========================================================================
    // W3: Dynamic Dry-Line Per-Wheel Asymmetry & Speed^2 Curve
    // =========================================================================
    {
        TourSound::FFrame AllWet = MakeTireSoloFrame(180.f);
        AllWet.bPerWheelWetnessAuthoritative = 1u;
        AllWet.Wheel.Wetness = 0.90f;
        for (int32 I = 0; I < 4; ++I) { AllWet.Wheel.WheelWetness[I] = 0.90f; AllWet.Wheel.SurfaceKind[I] = 1; }

        TourSound::FFrame DryLine = AllWet;
        for (int32 I = 0; I < 4; ++I) { DryLine.Wheel.WheelWetness[I] = 0.08f; DryLine.Wheel.SurfaceKind[I] = 1; }

        const FRainSpectralMetrics AllWetM  = AnalyzeVoiceFrame(AllWet, Rate, 40, 18);
        const FRainSpectralMetrics DryLineM = AnalyzeVoiceFrame(DryLine, Rate, 40, 18);
        const double DryLineDropDb = ToDb(AllWetM.Band2000To7200Rms) - ToDb(DryLineM.Band2000To7200Rms);
        TestTrue(FString::Printf(TEXT("W3: Authoritative Dry Line (0.08) >= 10 dB quieter than Wet (0.90) in 2-7.2 kHz (drop=%.1f dB)"),
            DryLineDropDb),
            DryLineDropDb >= 10.0);

        // Asymmetric Left dry (0.08) / Right wet (0.90) -> RmsR > RmsL * 1.8.
        TourSound::FFrame AsymWet = AllWet;
        AsymWet.Wheel.WheelWetness[0] = 0.08f; // FL dry
        AsymWet.Wheel.WheelWetness[2] = 0.08f; // RL dry
        AsymWet.Wheel.WheelWetness[1] = 0.90f; // FR wet
        AsymWet.Wheel.WheelWetness[3] = 0.90f; // RR wet
        const FRainSpectralMetrics AsymM = AnalyzeVoiceFrame(AsymWet, Rate, 40, 18);
        TestTrue(FString::Printf(TEXT("W3: Left-dry/Right-wet stereo asymmetry RmsR(%.4f) > 1.8 * RmsL(%.4f) (ratio=%.2fx)"),
            AsymM.RmsR, AsymM.RmsL, AsymM.RmsR / FMath::Max(AsymM.RmsL, 1e-9)),
            AsymM.RmsR > AsymM.RmsL * 1.8);

        // Speed^2 growth curve across 90 / 180 / 270 km/h.
        TourSound::FFrame Wet90  = AllWet; Wet90.SpeedKph  = 90.f;  for (int32 I = 0; I < 4; ++I) Wet90.Wheel.RoadSpeedMps[I]  = 90.f / 3.6f;
        TourSound::FFrame Wet180 = AllWet; Wet180.SpeedKph = 180.f; for (int32 I = 0; I < 4; ++I) Wet180.Wheel.RoadSpeedMps[I] = 180.f / 3.6f;
        TourSound::FFrame Wet270 = AllWet; Wet270.SpeedKph = 270.f; for (int32 I = 0; I < 4; ++I) Wet270.Wheel.RoadSpeedMps[I] = 270.f / 3.6f;
        const FRainSpectralMetrics M90  = AnalyzeVoiceFrame(Wet90, Rate, 32, 16);
        const FRainSpectralMetrics M180 = AnalyzeVoiceFrame(Wet180, Rate, 32, 16);
        const FRainSpectralMetrics M270 = AnalyzeVoiceFrame(Wet270, Rate, 32, 16);
        TestTrue(FString::Printf(TEXT("W3: Speed^2 wet hiss growth 90(%.4f) < 180(%.4f) < 270(%.4f) km/h"),
            M90.Band2000To7200Rms, M180.Band2000To7200Rms, M270.Band2000To7200Rms),
            M180.Band2000To7200Rms > M90.Band2000To7200Rms * 2.2 &&
            M270.Band2000To7200Rms > M180.Band2000To7200Rms * 1.35);

        // Hood 4.2 kHz wheel-arch LPF lowers wet tire centroid compared to Chase.
        TourSound::FFrame HoodWet = AllWet; HoodWet.Hood = 1.f;
        const FRainSpectralMetrics HoodWetM = AnalyzeVoiceFrame(HoodWet, Rate, 32, 16);
        TestTrue(FString::Printf(TEXT("W3: Hood 4.2 kHz wheel-arch LPF softens wet tire centroid (Hood=%.0fHz < Chase=%.0fHz)"),
            HoodWetM.CentroidHz, AllWetM.CentroidHz),
            HoodWetM.CentroidHz < AllWetM.CentroidHz * 0.90);
    }

    // =========================================================================
    // W4: Puddle Splash (< 15 ms +6 dB, Left Pan) & ZERO One-Shot Pool Contention
    // =========================================================================
    {
        TourSound::FFrame BaseWet = MakeTireSoloFrame(200.f);
        BaseWet.bPerWheelWetnessAuthoritative = 1u;
        for (int32 I = 0; I < 4; ++I)
        {
            BaseWet.Wheel.WheelWetness[I] = 0.85f;
            BaseWet.Wheel.WheelWaterDepthMm[I] = 0.f;
            BaseWet.Wheel.SurfaceKind[I] = 1;
        }

        TourSound::FVoice PuddleV{float(Rate)};
        TArray<float> PreBuf, PostBuf;
        // 15 ms @ 48 kHz = 720 samples.
        constexpr int32 Window15Ms = 720;
        PreBuf.SetNumZeroed(Window15Ms * 2);
        PostBuf.SetNumZeroed(Window15Ms * 2);

        // Warm up steady wet roll (250 ms) then capture 15 ms pre-puddle baseline.
        float WarmTmp[Blk * 2];
        for (int32 B = 0; B < 24; ++B) PuddleV.Render(BaseWet, WarmTmp, Blk);
        PuddleV.Render(BaseWet, PreBuf.GetData(), Window15Ms);

        // Sudden 6.0 mm puddle on Left wheels (FL & RL) at 200 km/h!
        TourSound::FFrame LeftPuddle = BaseWet;
        LeftPuddle.Wheel.WheelWaterDepthMm[0] = 6.0f;
        LeftPuddle.Wheel.WheelWaterDepthMm[2] = 6.0f;
        LeftPuddle.Wheel.WheelAquaplaneRatio[0] = 0.45f;
        LeftPuddle.Wheel.WheelAquaplaneRatio[2] = 0.45f;
        PuddleV.Render(LeftPuddle, PostBuf.GetData(), Window15Ms);

        const FRainSpectralMetrics PreM  = AnalyzeSamples(PreBuf, Rate);
        const FRainSpectralMetrics PostM = AnalyzeSamples(PostBuf, Rate);
        const double Jump180_650Db = ToDb(PostM.Band180To650Rms) - ToDb(PreM.Band180To650Rms);

        TestTrue(FString::Printf(TEXT("W4: 6 mm left puddle triggers >= +6 dB in 180-650 Hz within <15 ms (jump=+%.1f dB) & strong left pan (L=%.4f > R=%.4f)"),
            Jump180_650Db, PostM.RmsL, PostM.RmsR),
            PostM.bFinite && Jump180_650Db >= 6.0 && PostM.RmsL > PostM.RmsR * 1.6);

        // Concurrent 6->1 downshift cascade + 4 impacts + 4 prop impacts WITH vs WITHOUT puddles:
        // assert ZERO additional FHybridOneShotPool steals!
        auto RunCascadeSteals = [&](bool bWithPuddles) -> uint64
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame F = MakeDryBaselineFrame(240.f);
            F.bPerWheelWetnessAuthoritative = 1u;
            F.Gear = 6;
            F.Rpm = 7800.f;
            float Tmp[Blk * 2];
            for (int32 B = 0; B < 12; ++B) V.Render(F, Tmp, Blk);

            uint32 ImpId = 1u, PropId = 1u;
            for (int32 S = 0; S < 60; ++S)
            {
                F.NumImpacts = 0;
                F.NumPropImpacts = 0;
                if (S == 5 || S == 15 || S == 25)
                {
                    F.Gear = FMath::Max(1, F.Gear - 1);
                    F.PhysicsBlip = 0.88f;
                    F.NumImpacts = 4;
                    F.NumPropImpacts = 4;
                    for (int32 K = 0; K < 4; ++K)
                    {
                        F.ImpactEvents[K] = { ImpId++, TourSound::EImpactMaterial::CarToCar, 0.72f, (K % 2) ? 0.5f : -0.5f, 5.f + float(K), 0.3f, 1300.f };
                        F.PropImpactEvents[K] = { PropId++, TourSound::EPropMaterial::Cone, 0.65f, (K % 2) ? -0.4f : 0.4f, 4.f + float(K) };
                    }
                }
                else
                {
                    F.PhysicsBlip = 0.f;
                }
                if (bWithPuddles)
                {
                    const bool bHit = ((S % 10) == 2 || (S % 10) == 3);
                    for (int32 W = 0; W < 4; ++W)
                    {
                        F.Wheel.WheelWetness[W] = 0.9f;
                        F.Wheel.WheelWaterDepthMm[W] = bHit ? 6.0f : 0.f;
                    }
                }
                V.Render(F, Tmp, Blk);
            }
            return V.GetOneShotPool().GetStealCount();
        };
        const uint64 StealsNoPuddle = RunCascadeSteals(false);
        const uint64 StealsWithPuddle = RunCascadeSteals(true);
        TestTrue(FString::Printf(TEXT("W4: Puddle splashes cause ZERO additional FHybridOneShotPool steals (dry=%llu, puddle=%llu)"),
            StealsNoPuddle, StealsWithPuddle),
            StealsWithPuddle == StealsNoPuddle);
    }

    // =========================================================================
    // W5: 3-Way Overhead Occlusion Decoupling & Wet Underpass Reverb
    // =========================================================================
    {
        // Survey 3D occlusion check (Monza Sopraelevata vs ConcretePitWall; Suzuka Underpass vs Overpass deck).
        TourCircuit::FTourCircuitSurvey Survey;
        Survey.LengthCm = 580000.0;
        TourCircuit::FOverheadStructureZone Sopraelevata;
        Sopraelevata.StartM = 2000.0;
        Sopraelevata.EndM = 2030.0;
        Sopraelevata.SoffitZCm = 620.0;
        Sopraelevata.AabbCm = FBox(FVector(-2000.0, -2000.0, -500.0), FVector(2000.0, 2000.0, 1200.0));
        Survey.OverheadStructures.Add(Sopraelevata);

        Survey.Crossover.bActive = true;
        Survey.Crossover.OverpassSoffitZCm = 3000.0;
        Survey.Crossover.AabbCm = FBox2D(FVector2D(10000.0, 10000.0), FVector2D(14000.0, 14000.0));

        const float MonzaUnder = Survey.QueryOverheadRainOcclusion(FVector(0.0, 0.0, 100.0), 2015.0);
        const float MonzaPitWall = Survey.QueryOverheadRainOcclusion(FVector(50000.0, 0.0, 100.0), 500.0);
        const float SuzukaUnder = Survey.QueryOverheadRainOcclusion(FVector(12000.0, 12000.0, 2528.0), 2300.0);
        const float SuzukaOver = Survey.QueryOverheadRainOcclusion(FVector(12000.0, 12000.0, 3298.0), 4680.0);
        TestTrue(FString::Printf(TEXT("W5: 3D QueryOverheadRainOcclusion (MonzaUnder=%.2f, PitWall=%.2f, SuzukaUnder=%.2f, SuzukaOver=%.2f)"),
            MonzaUnder, MonzaPitWall, SuzukaUnder, SuzukaOver),
            MonzaUnder > 0.95f && MonzaPitWall < 0.01f && SuzukaUnder > 0.95f && SuzukaOver < 0.01f);

        // DSP: Monza Sopraelevata (EgoOccl=1, ListenerOccl=1) drops Hood rain+drops >= 12 dB within 100 ms.
        TourSound::FFrame OpenHoodRain = MakeRainSoloFrame(1.0f, 1.f, 0u);
        OpenHoodRain.EgoRainOcclusion = 0.f;
        OpenHoodRain.ListenerRainOcclusion = 0.f;

        TourSound::FVoice OcclV{float(Rate)};
        TArray<float> OpenBuf, UnderBuf;
        constexpr int32 Window100Ms = 4800;
        OpenBuf.SetNumZeroed(Window100Ms * 2);
        UnderBuf.SetNumZeroed(Window100Ms * 2);
        float WarmTmp[Blk * 2];
        for (int32 B = 0; B < 32; ++B) OcclV.Render(OpenHoodRain, WarmTmp, Blk);
        OcclV.Render(OpenHoodRain, OpenBuf.GetData(), Window100Ms);

        // Enter Sopraelevata for 100 ms, then measure settled output.
        TourSound::FFrame UnderRain = OpenHoodRain;
        UnderRain.EgoRainOcclusion = 1.f;
        UnderRain.ListenerRainOcclusion = 1.f;
        UnderRain.UnderpassReverbBoost = TourSound::UnderpassReverbBoostMax;
        OcclV.Render(UnderRain, UnderBuf.GetData(), Window100Ms); // 100 ms transition
        TArray<float> SettledUnderBuf;
        SettledUnderBuf.SetNumZeroed(Window100Ms * 2);
        OcclV.Render(UnderRain, SettledUnderBuf.GetData(), Window100Ms);

        const FRainSpectralMetrics OpenM  = AnalyzeSamples(OpenBuf, Rate);
        const FRainSpectralMetrics UnderM = AnalyzeSamples(SettledUnderBuf, Rate);
        const double OcclDropDb = ToDb(OpenM.Rms) - ToDb(UnderM.Rms);
        TestTrue(FString::Printf(TEXT("W5: Sopraelevata occlusion drops rain+drops >= 12 dB within 100 ms (drop=%.1f dB)"), OcclDropDb),
            OcclDropDb >= 12.0);

        // ConcretePitWall (Occl=0, UnderpassBoost=0.12) & Suzuka Overpass (Occl=0): 0 dB rain occlusion!
        TourSound::FFrame PitWallRain = OpenHoodRain;
        PitWallRain.UnderpassReverbBoost = 0.12f;
        const FRainSpectralMetrics PitM = AnalyzeVoiceFrame(PitWallRain, Rate, 48, 24);
        const FRainSpectralMetrics OpenRefM = AnalyzeVoiceFrame(OpenHoodRain, Rate, 48, 24);
        const double PitDeltaDb = FMath::Abs(ToDb(PitM.Rms) - ToDb(OpenRefM.Rms));
        TestTrue(FString::Printf(TEXT("W5: Open ConcretePitWall (Occl=0, Boost=0.12) applies 0 dB rain occlusion (|delta|=%.2f dB)"), PitDeltaDb),
            PitDeltaDb < 0.25);

        // Wet tire reflection on AmbienceReverbBus rises >= 1.5x under Sopraelevata (UnderpassBoost=0.25 vs 0.0).
        TourSound::FFrame WetReverbOpen = MakeDryBaselineFrame(200.f);
        WetReverbOpen.Engine = 0.f;
        WetReverbOpen.Wind = 0.f;
        WetReverbOpen.Brakes = 0.f;
        WetReverbOpen.Rivals = 0.f;
        WetReverbOpen.Tires = 1.f;
        WetReverbOpen.Ambience = 1.f;
        WetReverbOpen.RainIntensity = 0.f;
        WetReverbOpen.TrackWetnessGlobal = 1.f;
        WetReverbOpen.bPerWheelWetnessAuthoritative = 1u;
        for (int32 I = 0; I < 4; ++I) { WetReverbOpen.Wheel.WheelWetness[I] = 1.f; WetReverbOpen.Wheel.SurfaceKind[I] = 1; }
        WetReverbOpen.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::AmbienceReverbBus));
        WetReverbOpen.UnderpassReverbBoost = 0.05f; // baseline mild reflection

        TourSound::FFrame WetReverbUnder = WetReverbOpen;
        WetReverbUnder.UnderpassReverbBoost = TourSound::UnderpassReverbBoostMax; // 0.25 underpass!

        const FRainSpectralMetrics RevOpenM  = AnalyzeVoiceFrame(WetReverbOpen, Rate, 32, 24);
        const FRainSpectralMetrics RevUnderM = AnalyzeVoiceFrame(WetReverbUnder, Rate, 32, 24);
        TestTrue(FString::Printf(TEXT("W5: Sopraelevata boosts wet-tire AmbienceReverbBus reflection >= 1.5x (under=%.4f vs open=%.4f, ratio=%.2fx)"),
            RevUnderM.Rms, RevOpenM.Rms, RevUnderM.Rms / FMath::Max(RevOpenM.Rms, 1e-9)),
            RevUnderM.Rms > RevOpenM.Rms * 1.5);
    }

    // =========================================================================
    // W6: 4-Hero Rival Spray Directivity & 30/60/120 FPS TV 12 ms Hard Cut
    // =========================================================================
    {
        auto MakeRivalSprayFrame = [&](float ExhaustDot, float WetSpray, float DistM, int32 SlotIdx = 0)
        {
            TourSound::FFrame F;
            F.Profile = TourSound::EVehicleProfile::EV_SU7Ultra;
            F.Master = 1.f;
            F.Engine = 0.f;
            F.Wind = 0.f;
            F.Tires = 0.f;
            F.Brakes = 0.f;
            F.Ambience = 0.f;
            F.Rivals = 1.f;
            F.NumRivals = uint8(SlotIdx + 1);
            for (int32 S = 0; S < SlotIdx; ++S)
            {
                F.RivalSlots[S].CarIndex = 50 + S;
                F.RivalSlots[S].DistanceM = 190.f;
                F.RivalSlots[S].SpeedKph = 0.f;
                F.RivalSlots[S].Rpm = 950.f;
            }
            TourSound::FRivalFrame& RF = F.RivalSlots[SlotIdx];
            RF.CarIndex = 10 + SlotIdx;
            RF.Profile = TourSound::EVehicleProfile::EV_SU7Ultra; // quiet low-RPM EV isolates spray cleanly
            RF.DistanceM = DistM;
            RF.Pan = 0.f;
            RF.FrontDot = 0.5f;
            RF.ExhaustDot = ExhaustDot;
            RF.SpeedKph = 220.f;
            RF.MotorRpm = 2000.f;
            RF.MotorLoad = 0.05f;
            RF.WetSpray = WetSpray;
            return F;
        };

        const FRainSpectralMetrics DryRivM  = AnalyzeVoiceFrame(MakeRivalSprayFrame(+1.f, 0.f, 14.f), Rate, 36, 16);
        const FRainSpectralMetrics TailRivM = AnalyzeVoiceFrame(MakeRivalSprayFrame(+1.f, 1.f, 14.f), Rate, 36, 16);
        const FRainSpectralMetrics NoseRivM = AnalyzeVoiceFrame(MakeRivalSprayFrame(-1.f, 1.f, 14.f), Rate, 36, 16);
        const FRainSpectralMetrics FarRivM  = AnalyzeVoiceFrame(MakeRivalSprayFrame(+1.f, 1.f, 95.f), Rate, 36, 16);
        const FRainSpectralMetrics FarDryM  = AnalyzeVoiceFrame(MakeRivalSprayFrame(+1.f, 0.f, 95.f), Rate, 36, 16);

        TestTrue(FString::Printf(TEXT("W6: Hero rival rear wake spray (+1=%.4f) > nose-on (-1=%.4f) > dry (%.4f) in 1.2-5.5 kHz"),
            TailRivM.Band1200To5500Rms, NoseRivM.Band1200To5500Rms, DryRivM.Band1200To5500Rms),
            TailRivM.Band1200To5500Rms > NoseRivM.Band1200To5500Rms * 1.35 &&
            NoseRivM.Band1200To5500Rms > DryRivM.Band1200To5500Rms * 1.25);

        // > 85 m cull check.
        const double FarDelta = FMath::Abs(FarRivM.Band1200To5500Rms - FarDryM.Band1200To5500Rms);
        TestTrue(FString::Printf(TEXT("W6: Hero rival spray strictly culled beyond 85 m (delta@95m=%.6f)"), FarDelta),
            FarDelta < 1e-4);

        // TV 12 ms hard cut across 30, 60, and 120 FPS (sheltered <-> exposed camera + rival pan flip).
        const int32 FpsList[3] = { 30, 60, 120 };
        for (int32 FIdx = 0; FIdx < 3; ++FIdx)
        {
            const int32 Fps = FpsList[FIdx];
            const int32 StepN = Rate / Fps;
            TArray<float> StepBuf;
            StepBuf.SetNumZeroed(StepN * 2);

            TourSound::FVoice TvV{float(Rate)};
            TourSound::FFrame TvF;
            TvF.Profile = TourSound::EVehicleProfile::GT3_V10;
            TvF.Master = 1.f;
            TvF.Engine = 0.f;
            TvF.Wind = 0.f;
            TvF.Tires = 0.f;
            TvF.Brakes = 0.f;
            TvF.Rivals = 1.f;
            TvF.Ambience = 1.f;
            TvF.Far = 1.f; // TV broadcast camera always runs Far=1.f (TourModeAudio.cpp)
            TvF.bTvBroadcast = 1u;
            TvF.RainIntensity = 1.f;
            TvF.ListenerRainOcclusion = 1.f; // sheltered camera initially
            TvF.TvCameraCutId = 1u;
            TvF.NumRivals = 1;
            TvF.RivalSlots[0].CarIndex = 0;
            TvF.RivalSlots[0].Profile = TourSound::EVehicleProfile::GT3_V10;
            TvF.RivalSlots[0].DistanceM = 16.f;
            TvF.RivalSlots[0].Pan = -0.85f;
            TvF.RivalSlots[0].ExhaustDot = +0.8f;
            TvF.RivalSlots[0].SpeedKph = 240.f;
            TvF.RivalSlots[0].Rpm = 7200.f;
            TvF.RivalSlots[0].Throttle = 0.95f;
            TvF.RivalSlots[0].WetSpray = 1.f;
            TvF.RivalSlots[0].PuddleDepthMm = 5.0f;

            for (int32 S = 0; S < Fps / 4; ++S) TvV.Render(TvF, StepBuf.GetData(), StepN);
            float PrevL = StepBuf[(StepN - 1) * 2];
            float PrevR = StepBuf[(StepN - 1) * 2 + 1];
            float MaxStep = 0.f;
            bool bFin = true;

            // Cut 1: Sheltered -> Exposed + rival flip left -> right.
            TvF.TvCameraCutId = 2u;
            TvF.ListenerRainOcclusion = 0.f;
            TvF.RivalSlots[0].Pan = +0.85f;
            TvF.RivalSlots[0].DistanceM = 18.f;
            TvF.RivalSlots[0].ExhaustDot = -0.8f;
            for (int32 S = 0; S < Fps / 4; ++S)
            {
                TvV.Render(TvF, StepBuf.GetData(), StepN);
                for (int32 I = 0; I < StepN; ++I)
                {
                    const float L = StepBuf[I * 2], R = StepBuf[I * 2 + 1];
                    bFin &= FMath::IsFinite(L) && FMath::IsFinite(R);
                    MaxStep = FMath::Max(MaxStep, FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR)));
                    PrevL = L; PrevR = R;
                }
            }
            const float OcclAfterOpenCut = TvV.GetRainListenerOcclusion();

            // Cut 2: Exposed -> Sheltered + rival flip right -> left.
            TvF.TvCameraCutId = 3u;
            TvF.ListenerRainOcclusion = 1.f;
            TvF.RivalSlots[0].Pan = -0.85f;
            for (int32 S = 0; S < Fps / 4; ++S)
            {
                TvV.Render(TvF, StepBuf.GetData(), StepN);
                for (int32 I = 0; I < StepN; ++I)
                {
                    const float L = StepBuf[I * 2], R = StepBuf[I * 2 + 1];
                    bFin &= FMath::IsFinite(L) && FMath::IsFinite(R);
                    MaxStep = FMath::Max(MaxStep, FMath::Max(FMath::Abs(L - PrevL), FMath::Abs(R - PrevR)));
                    PrevL = L; PrevR = R;
                }
            }
            const float OcclAfterShelteredCut = TvV.GetRainListenerOcclusion();

            TestTrue(FString::Printf(TEXT("W6 (%d FPS): TV 12 ms hard cut click-free MaxStep=%.4f < 0.15 (occl open=%.2f, sheltered=%.2f)"),
                Fps, MaxStep, OcclAfterOpenCut, OcclAfterShelteredCut),
                bFin && MaxStep < 0.15f && OcclAfterOpenCut < 0.05f && OcclAfterShelteredCut > 0.95f);
        }
    }

    // =========================================================================
    // W7: 16 s Downpour Endurance @ 315 km/h & High-Speed Fatigue Control
    // =========================================================================
    {
        TourSound::FVoice EndureV{float(Rate)};
        TourSound::FFrame F = MakeDryBaselineFrame(315.f, TourSound::EVehicleProfile::GT3_V10);
        F.Rpm = 8100.f;
        F.Gear = 6;
        F.Throttle = 1.f;
        F.RainIntensity = 1.f;
        F.TrackWetnessGlobal = 1.f;
        F.RainWindSpeedMps = 14.f;
        F.bPerWheelWetnessAuthoritative = 1u;
        for (int32 W = 0; W < 4; ++W)
        {
            F.Wheel.WheelWetness[W] = 1.f;
            F.Wheel.SurfaceKind[W] = 1;
        }
        F.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            TourSound::FRivalFrame& RF = F.RivalSlots[R];
            RF = {};
            RF.CarIndex = R + 1;
            RF.Profile = TourSound::EVehicleProfile(R % int32(TourSound::EVehicleProfile::Count));
            RF.DistanceM = 12.f + 9.f * float(R);
            RF.Pan = (R % 2) ? 0.65f : -0.65f;
            RF.ExhaustDot = 0.8f;
            RF.SpeedKph = 310.f;
            RF.Rpm = 7600.f;
            RF.RedlineRpm = 8600.f;
            RF.Throttle = 0.96f;
            RF.Gear = 6;
            RF.WetSpray = 1.f;
            RF.PuddleDepthMm = (R == 0) ? 3.5f : 0.f;
        }

        float Buf[Blk * 2];
        double DcSum = 0.0;
        int64 DcCount = 0;
        float Peak = 0.f;
        float MinLimGain = 1.f;
        bool bFin = true;
        // 16 seconds = 1500 blocks of 512 frames @ 48 kHz.
        for (int32 B = 0; B < 1500; ++B)
        {
            // Periodic puddle crossings during the 16 s straight.
            const bool bPuddleNow = ((B % 180) >= 60 && (B % 180) < 66);
            for (int32 W = 0; W < 4; ++W)
            {
                F.Wheel.WheelWaterDepthMm[W] = bPuddleNow ? 4.5f : 0.f;
            }
            EndureV.Render(F, Buf, Blk);
            for (int32 I = 0; I < Blk * 2; ++I)
            {
                const float X = Buf[I];
                bFin &= FMath::IsFinite(X);
                Peak = FMath::Max(Peak, FMath::Abs(X));
                DcSum += double(X);
                ++DcCount;
            }
            if (B >= 96)
            {
                MinLimGain = FMath::Min(MinLimGain, EndureV.GetMasterLimiterGain());
            }
        }
        const double DcAbs = FMath::Abs(DcSum / double(FMath::Max<int64>(DcCount, 1)));
        TestTrue(FString::Printf(TEXT("W7: 16s 315 km/h 8-car downpour Peak<0.885 (%.4f), |DC|<0.002 (%.6f), LimGain>=0.65 (%.3f)"),
            Peak, DcAbs, MinLimGain),
            bFin && Peak < 0.885f && DcAbs < 0.002 && MinLimGain >= 0.65f);

        // Verify high-speed rain ducking (-2.5..-4.5 dB) & > 6.5 kHz fatigue shelf at 315 km/h vs 100 km/h.
        TourSound::FFrame RainSlow = MakeRainSoloFrame(1.0f, 0.f, 0u); RainSlow.SpeedKph = 100.f;
        TourSound::FFrame RainFast = MakeRainSoloFrame(1.0f, 0.f, 0u); RainFast.SpeedKph = 315.f;
        const FRainSpectralMetrics SlowM = AnalyzeVoiceFrame(RainSlow, Rate, 48, 24);
        const FRainSpectralMetrics FastM = AnalyzeVoiceFrame(RainFast, Rate, 48, 24);
        const double DuckDb = ToDb(SlowM.Rms) - ToDb(FastM.Rms);
        const double SlowHfShare = SlowM.Band6500To16000Rms / FMath::Max(SlowM.Rms, 1e-9);
        const double FastHfShare = FastM.Band6500To16000Rms / FMath::Max(FastM.Rms, 1e-9);
        TestTrue(FString::Printf(TEXT("W7: High-speed rain auto-duck >= 2.5 dB (%.1f dB) & >6.5 kHz shelf softens HF share (%.3f < %.3f)"),
            DuckDb, FastHfShare, SlowHfShare),
            DuckDb >= 2.5 && FastHfShare < SlowHfShare * 0.88);
    }

    // =========================================================================
    // W8: CPU Budget (<= 0.15 ms delta, < 0.35 ms total) & FOfflineWavCapturer 1:1 Parity
    // =========================================================================
    {
        auto BenchScenario = [&](bool bFullWet, double& OutMeanMs, float& OutPeak, bool& bOutFin)
        {
            TourSound::FVoice V{float(Rate)};
            TourSound::FFrame PF = MakeDryBaselineFrame(285.f, TourSound::EVehicleProfile::GT3_V10);
            PF.Hood = 1.f;
            PF.Rpm = 7800.f;
            PF.Gear = 5;
            PF.Throttle = 0.95f;
            PF.bPerWheelWetnessAuthoritative = 1u;
            if (bFullWet)
            {
                PF.RainIntensity = 1.f;
                PF.TrackWetnessGlobal = 1.f;
                PF.RainWindSpeedMps = 12.f;
                PF.UnderpassReverbBoost = 0.25f;
                for (int32 W = 0; W < 4; ++W)
                {
                    PF.Wheel.WheelWetness[W] = 1.f;
                    PF.Wheel.WheelWaterDepthMm[W] = 4.5f;
                    PF.Wheel.WheelAquaplaneRatio[W] = 0.35f;
                    PF.Wheel.SurfaceKind[W] = 1;
                }
            }
            PF.NumRivals = TourSound::MaxRivals;
            for (int32 R = 0; R < TourSound::MaxRivals; ++R)
            {
                TourSound::FRivalFrame& RF = PF.RivalSlots[R];
                RF = {};
                RF.CarIndex = R + 1;
                RF.Profile = TourSound::EVehicleProfile(R % int32(TourSound::EVehicleProfile::Count));
                RF.DistanceM = 10.f + 8.f * float(R);
                RF.Pan = (R % 2) ? 0.6f : -0.6f;
                RF.ExhaustDot = 0.7f;
                RF.SpeedKph = 280.f;
                RF.Rpm = 7500.f;
                RF.RedlineRpm = 8600.f;
                RF.Gear = 5;
                RF.Throttle = 0.95f;
                RF.WetSpray = bFullWet ? 1.f : 0.f;
                RF.PuddleDepthMm = (bFullWet && R < 4) ? 3.5f : 0.f;
            }

            float Buf[Blk * 2];
            for (int32 B = 0; B < 24; ++B) V.Render(PF, Buf, Blk);

            constexpr int32 BenchBlocks = 300;
            double TotalSec = 0.0;
            OutPeak = 0.f;
            bOutFin = true;
            for (int32 B = 0; B < BenchBlocks; ++B)
            {
                const double T0 = FPlatformTime::Seconds();
                V.Render(PF, Buf, Blk);
                TotalSec += FPlatformTime::Seconds() - T0;
                for (float X : Buf)
                {
                    bOutFin &= FMath::IsFinite(X);
                    OutPeak = FMath::Max(OutPeak, FMath::Abs(X));
                }
            }
            OutMeanMs = (TotalSec * 1000.0) / double(BenchBlocks);
        };

        double DryMs = 0.0, WetMs = 0.0;
        float DryPeak = 0.f, WetPeak = 0.f;
        bool bDryFin = true, bWetFin = true;
        BenchScenario(false, DryMs, DryPeak, bDryFin);
        BenchScenario(true, WetMs, WetPeak, bWetFin);
        const double DeltaMs = FMath::Max(0.0, WetMs - DryMs);

        TestTrue(FString::Printf(TEXT("W8: Full wet CPU delta <= 0.15 ms (%.3f ms) & total < 0.35 ms (%.3f ms vs dry %.3f ms), peak=%.4f"),
            DeltaMs, WetMs, DryMs, WetPeak),
            bDryFin && bWetFin && WetPeak < 0.885f && DeltaMs <= 0.15 && WetMs < 0.35);
        AddInfo(FString::Printf(TEXT("W8 DynamicRain CPU: wet=%.3f ms/512f, dry=%.3f ms/512f, delta=+%.3f ms/512f"),
            WetMs, DryMs, DeltaMs));

        // 1:1 FOfflineWavCapturer parity + tour.Audio.Rain CVar verification.
        const FString TempWavPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("Temp/TourAudioRainParityTest.wav"));
        TourSound::FFrame TvRainFrame = MakeRainSoloFrame(0.85f, 0.f, 1u);
        TvRainFrame.BusSoloMask = 0u;
        TvRainFrame.Rivals = 1.f;
        TvRainFrame.NumRivals = 1;
        TvRainFrame.RivalSlots[0].CarIndex = 0;
        TvRainFrame.RivalSlots[0].Profile = TourSound::EVehicleProfile::GT3_V10;
        TvRainFrame.RivalSlots[0].DistanceM = 18.f;
        TvRainFrame.RivalSlots[0].Pan = 0.25f;
        TvRainFrame.RivalSlots[0].ExhaustDot = 0.8f;
        TvRainFrame.RivalSlots[0].SpeedKph = 210.f;
        TvRainFrame.RivalSlots[0].Rpm = 6800.f;
        TvRainFrame.RivalSlots[0].Throttle = 0.9f;
        TvRainFrame.RivalSlots[0].WetSpray = 0.9f;

        TourSound::FOfflineWavCapturer Capturer;
        const bool bOpened = Capturer.Open(TempWavPath, Rate);
        TestTrue(TEXT("W8: FOfflineWavCapturer opens temp WAV"), bOpened);
        if (bOpened)
        {
            TourSound::FVoice RefVoice{float(Rate)};
            constexpr int32 Fps = 60;
            constexpr double DtSec = 1.0 / double(Fps);
            constexpr int32 FramesPerTick = Rate / Fps; // 800 exact samples
            TArray<float> RefBuf;
            RefBuf.SetNumZeroed(FramesPerTick * 2);
            double RefSumSq = 0.0;
            int64 RefSamples = 0;

            for (int32 FIdx = 0; FIdx < Fps; ++FIdx)
            {
                // Simulate TV focus switch mid-clip WITHOUT ResetDrive() -> zero rain dropout!
                if (FIdx == Fps / 2)
                {
                    TvRainFrame.RivalSlots[0].Pan = -0.25f;
                }
                Capturer.StageFrame(TvRainFrame, double(FIdx) * DtSec, false);
                Capturer.CaptureVideoFrame(DtSec);
                RefVoice.Render(TvRainFrame, RefBuf.GetData(), FramesPerTick);
                for (float X : RefBuf)
                {
                    const float C = FMath::Clamp(X, -1.f, 1.f);
                    RefSumSq += double(C) * C;
                    ++RefSamples;
                }
            }
            const double CapRms = Capturer.GetRmsLinear();
            const double RefRms = FMath::Sqrt(RefSumSq / double(FMath::Max<int64>(RefSamples, 1)));
            const bool bClosed = Capturer.Close();
            IFileManager::Get().Delete(*TempWavPath, false, true, true);

            const double RelErr = FMath::Abs(CapRms - RefRms) / FMath::Max(RefRms, 1e-6);
            TestTrue(FString::Printf(TEXT("W8: FOfflineWavCapturer 1:1 parity with FVoice::Render (cap=%.5f, ref=%.5f, relErr=%.5f)"),
                CapRms, RefRms, RelErr),
                bClosed && CapRms > 0.01 && RelErr < 0.01);
        }

        // Verify tour.Audio.Rain CVar exists (default 1.0) and is honored by FOfflineWavCapturer::StageFrame.
        IConsoleVariable* RainCvar = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Rain"));
        TestNotNull(TEXT("W8: Diagnostic CVar tour.Audio.Rain is registered"), RainCvar);
        if (RainCvar)
        {
            const float SavedRainCvar = RainCvar->GetFloat();
            TestTrue(FString::Printf(TEXT("W8: tour.Audio.Rain default == 1.0 (actual=%.2f)"), SavedRainCvar),
                FMath::IsNearlyEqual(SavedRainCvar, 1.f, 1e-4f));
            RainCvar->Set(0.f, ECVF_SetByCode);

            const FString ZeroWavPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("Temp/TourAudioRainCvarZeroTest.wav"));
            TourSound::FOfflineWavCapturer ZeroCap;
            if (ZeroCap.Open(ZeroWavPath, Rate))
            {
                TourSound::FFrame RainOnly = MakeRainSoloFrame(1.f, 0.f, 0u);
                RainOnly.ResetId = 1u;
                RainOnly.BusTrim[static_cast<int32>(TourSound::EAudioBus::EgoPowertrain)] = 0.f;
                for (int32 FIdx = 0; FIdx < 20; ++FIdx)
                {
                    ZeroCap.StageFrame(RainOnly, double(FIdx) / 60.0, true);
                    ZeroCap.CaptureVideoFrame(1.0 / 60.0);
                }
                const float ZeroPeak = ZeroCap.GetPeakAbs();
                ZeroCap.Close();
                IFileManager::Get().Delete(*ZeroWavPath, false, true, true);
                TestTrue(FString::Printf(TEXT("W8: tour.Audio.Rain=0 silences rain in FOfflineWavCapturer (peak=%.6f)"), ZeroPeak),
                    ZeroPeak <= 1e-4f);
            }
            RainCvar->Set(SavedRainCvar, ECVF_SetByCode);
        }
    }

    // =========================================================================
    // Item 458 M8: Procedural Distant Thunder Roll (zero-alloc DSP, dry-bypassed)
    // =========================================================================
    {
        TourSound::FFrame ThunderDry = MakeRainSoloFrame(0.f, 0.f, 0u);
        ThunderDry.ThunderEventId = 1u;
        ThunderDry.ThunderIntensity = 0.85f;
        ThunderDry.ThunderPan = -0.35f;
        TourSound::FVoice DryV{float(Rate)};
        TArray<float> DryBuf;
        DryBuf.SetNumZeroed(Blk * 2);
        DryV.Render(ThunderDry, DryBuf.GetData(), Blk);
        TestFalse(TEXT("M8: Distant thunder strictly bypassed when dry (RainIntensity == 0)"), DryV.IsDistantThunderActive());

        TourSound::FFrame ThunderRain = MakeRainSoloFrame(1.f, 0.f, 0u);
        ThunderRain.ThunderEventId = 1u;
        ThunderRain.ThunderIntensity = 0.85f;
        ThunderRain.ThunderPan = 0.35f;
        TourSound::FVoice WetV{float(Rate)};
        TArray<float> WetBuf;
        WetBuf.SetNumZeroed(Blk * 2);
        bool bWasActive = false;
        bool bAllFinite = true;
        float PeakAbs = 0.f;
        for (int32 B = 0; B < 40; ++B)
        {
            WetV.Render(ThunderRain, WetBuf.GetData(), Blk);
            if (WetV.IsDistantThunderActive()) bWasActive = true;
            for (float S : WetBuf)
            {
                if (!FMath::IsFinite(S)) bAllFinite = false;
                PeakAbs = FMath::Max(PeakAbs, FMath::Abs(S));
            }
        }
        TestTrue(TEXT("M8: Distant thunder activates on RainIntensity=1 with monotonic ThunderEventId"),
            bWasActive && WetV.GetLastConsumedThunderEventId() == 1u);
        TestTrue(TEXT("M8: Distant thunder output is finite and tasteful (non-clipping)"),
            bAllFinite && PeakAbs > 0.01f && PeakAbs < 0.98f);
    }

    return true;
}
#endif
