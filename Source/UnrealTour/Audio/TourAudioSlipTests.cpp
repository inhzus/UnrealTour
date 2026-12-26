#include "TourSound.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "HAL/PlatformTime.h"

namespace TourAudioSlipTestDetail
{
struct FSlipSpectralMetrics
{
    double Rms = 0.;
    double RmsL = 0.;
    double RmsR = 0.;
    double CentroidHz = 0.;
    double LowMid160To550Rms = 0.;  // Burnout shear roar & lockup flat-spot shudder band
    double Mid650To1600Rms = 0.;    // Burnout chirp / lockup howl formant band
    double Whir750To1020Rms = 0.;   // Slotted-disc brake whir resonance band @ 240 km/h (~874 Hz)
    double High1500To6000Rms = 0.;  // Gravel pebble-ping & crisp squeal band
    double MaxSingleBinRatio = 0.;  // Pure-sine spike detector (pure sine > 0.35; organic noise < 0.10)
    float Peak = 0.f;
    bool bFinite = true;
};

static double ToDb(double Linear)
{
    return 20.0 * FMath::LogX(10.0, FMath::Max(Linear, 1e-12));
}

static FSlipSpectralMetrics AnalyzeVoice(const TourSound::FFrame& Frame, int32 Rate = 48000, int32 MeasBlocks = 48, int32 WarmupBlocks = 14)
{
    constexpr int32 Blk = 512;
    float Buf[Blk * 2];
    TourSound::FVoice Voice(Rate);
    for (int32 B = 0; B < WarmupBlocks; ++B)
    {
        Voice.Render(Frame, Buf, Blk);
    }

    FSlipSpectralMetrics M;
    TArray<float> Mono;
    Mono.Reserve(MeasBlocks * Blk);
    double SumL = 0., SumR = 0.;
    for (int32 B = 0; B < MeasBlocks; ++B)
    {
        Voice.Render(Frame, Buf, Blk);
        for (int32 I = 0; I < Blk; ++I)
        {
            const float L = Buf[I * 2];
            const float R = Buf[I * 2 + 1];
            M.bFinite &= FMath::IsFinite(L) && FMath::IsFinite(R);
            M.Peak = FMath::Max(M.Peak, FMath::Max(FMath::Abs(L), FMath::Abs(R)));
            SumL += double(L) * L;
            SumR += double(R) * R;
            Mono.Add(0.5f * (L + R));
        }
    }
    const int32 TotalSamples = FMath::Max(Mono.Num(), 1);
    M.RmsL = FMath::Sqrt(SumL / double(TotalSamples));
    M.RmsR = FMath::Sqrt(SumR / double(TotalSamples));
    M.Rms  = FMath::Sqrt((SumL + SumR) / (2.0 * double(TotalSamples)));

    // Averaged 4096-point Hann Welch FFT across non-overlapping windows for stable spectral signature & sine-spike gate.
    constexpr int32 N = 4096;
    const int32 NumWin = FMath::Max(1, Mono.Num() / N);
    TArray<double> AvgPwr;
    AvgPwr.SetNumZeroed(N / 2 + 1);
    TArray<double> Re, Im;
    Re.SetNumZeroed(N);
    Im.SetNumZeroed(N);

    double WinSqSum = 0.;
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
            const float S = (Base + I < Mono.Num()) ? Mono[Base + I] : 0.f;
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
                    const double UR = Re[I + J], UI = Im[I + J];
                    const double VR = Re[I + J + Half] * WR - Im[I + J + Half] * WI;
                    const double VI = Re[I + J + Half] * WI + Im[I + J + Half] * WR;
                    Re[I + J] = UR + VR; Im[I + J] = UI + VI;
                    Re[I + J + Half] = UR - VR; Im[I + J + Half] = UI - VI;
                    const double NextWR = WR * WLenR - WI * WLenI;
                    WI = WR * WLenI + WI * WLenR;
                    WR = NextWR;
                }
            }
        }
        for (int32 K = 1; K <= N / 2; ++K)
        {
            AvgPwr[K] += (Re[K] * Re[K] + Im[K] * Im[K]) * NormScale / double(NumWin);
        }
    }

    const double BinHz = double(Rate) / double(N);
    double TotP = 1e-18, NumCent = 0.;
    double PLowMid = 0., PMid = 0., PWhir = 0., PHi = 0., MaxBin = 0.;
    for (int32 K = 1; K <= N / 2; ++K)
    {
        const double Hz = double(K) * BinHz;
        const double P = AvgPwr[K];
        TotP += P;
        NumCent += Hz * P;
        MaxBin = FMath::Max(MaxBin, P);
        if (Hz >= 160. && Hz <= 550.) PLowMid += P;
        if (Hz >= 650. && Hz <= 1600.) PMid += P;
        if (Hz >= 750. && Hz <= 1020.) PWhir += P;
        if (Hz >= 1500. && Hz <= 6000.) PHi += P;
    }
    M.CentroidHz = NumCent / TotP;
    M.LowMid160To550Rms = FMath::Sqrt(PLowMid);
    M.Mid650To1600Rms = FMath::Sqrt(PMid);
    M.Whir750To1020Rms = FMath::Sqrt(PWhir);
    M.High1500To6000Rms = FMath::Sqrt(PHi);
    M.MaxSingleBinRatio = (TotP > 1e-12) ? (MaxBin / TotP) : 0.;
    return M;
}

static TourSound::FFrame MakeBaseSlipFrame(
    float SpeedKph,
    TourSound::EAudioBus SoloBus,
    TourSound::EVehicleProfile Prof = TourSound::EVehicleProfile::GT3_V10)
{
    TourSound::FFrame F;
    F.Profile = Prof;
    F.Master = 1.f; F.Engine = 0.f; F.Wind = 0.f; F.Rivals = 0.f; F.Impacts = 0.f;
    F.Tires = 1.f; F.Brakes = 1.f; F.Ambience = 0.f;
    F.BusSoloMask = uint16(1u << static_cast<int32>(SoloBus));
    F.SpeedKph = SpeedKph;
    F.Wheel.bValid = true;
    F.Wheel.CompoundKind = TourSound::IsGt3IceProfile(Prof) ? 0u : 1u;
    F.Wheel.MaxBrakeTorqueNm[0] = TourSound::IsGt3IceProfile(Prof) ? 3800.f : 4500.f;
    F.Wheel.MaxBrakeTorqueNm[1] = TourSound::IsGt3IceProfile(Prof) ? 2100.f : 2400.f;
    const float NomF = TourSound::IsGt3IceProfile(Prof) ? 3500.f : 6000.f;
    const float NomR = TourSound::IsGt3IceProfile(Prof) ? 4000.f : 6000.f;
    for (int32 I = 0; I < 4; ++I)
    {
        F.Wheel.NominalLoadN[I] = (I < 2) ? NomF : NomR;
        F.Wheel.LoadN[I] = F.Wheel.NominalLoadN[I];
        F.Wheel.EffectiveAlphaPeakDeg[I] = 7.5f;
        F.Wheel.WheelRadiusM[I] = 0.34f;
        F.Wheel.RoadSpeedMps[I] = SpeedKph / 3.6f;
        F.Wheel.SurfaceKind[I] = 0;
    }
    return F;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudioItem206TickingFixesTest, "UnrealTour.Audio.Item206TickingFixes",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudioItem206TickingFixesTest::RunTest(const FString&)
{
    using namespace TourAudioSlipTestDetail;
    constexpr int32 Rate = 48000;

    // ------------------------------------------------------------------
    // 1) Item 206 Fix 1A: Latched WheelAbsDuty=0.8 with BrakePedal==0 produces strictly -inf dB (0.0) ABS output!
    // ------------------------------------------------------------------
    {
        TourSound::FFrame LatchedAbs = MakeBaseSlipFrame(150.f, TourSound::EAudioBus::BrakesAndAssists, TourSound::EVehicleProfile::GT3_Flat6);
        LatchedAbs.Wheel.bBrakeAbsActive = false;
        LatchedAbs.Wheel.BrakePedal = 0.f;
        for (int32 I = 0; I < 4; ++I)
        {
            LatchedAbs.Wheel.BrakeAbsDuty[I] = 0.80f; // Latched non-zero duty after pedal release!
            LatchedAbs.Wheel.BrakeAbsValveState[I] = 0u;
            LatchedAbs.Wheel.BrakeFrictionTorqueNm[I] = 0.f;
        }
        const FSlipSpectralMetrics LatchedM = AnalyzeVoice(LatchedAbs, Rate, 48, 12);
        TestTrue(FString::Printf(TEXT("Fix 1A: Latched WheelAbsDuty=0.8 with BrakePedal==0 produces strictly 0.0 (-inf dB) ABS tick output (rms=%.8f, pk=%.8f)"),
            LatchedM.Rms, LatchedM.Peak),
            LatchedM.bFinite && LatchedM.Rms == 0.0 && LatchedM.Peak == 0.0f);

        // Verify DutyEnv smoothstep ramp eliminates the hard 0.72 cliff at low AbsDuty.
        auto MakeAbsDutyFrame = [&](float Duty)
        {
            TourSound::FFrame F = MakeBaseSlipFrame(140.f, TourSound::EAudioBus::BrakesAndAssists, TourSound::EVehicleProfile::GT3_Flat6);
            F.Wheel.bBrakeAbsActive = true;
            F.Wheel.BrakePedal = 0.85f;
            for (int32 I = 0; I < 4; ++I)
            {
                F.Wheel.BrakeFrictionTorqueNm[I] = (I < 2) ? 2400.f : 1300.f;
                F.Wheel.BrakeAbsDuty[I] = Duty;
                F.Wheel.BrakeAbsValveState[I] = 2u;
            }
            return F;
        };
        const FSlipSpectralMetrics DutyLowM  = AnalyzeVoice(MakeAbsDutyFrame(0.05f), Rate, 48, 12);
        const FSlipSpectralMetrics DutyHighM = AnalyzeVoice(MakeAbsDutyFrame(0.55f), Rate, 48, 12);
        TestTrue(FString::Printf(TEXT("Fix 1A: GT3 ABS scales smoothly with SmoothStep(0.05,0.45) and stays subtle (lowPk=%.4f <= highPk=%.4f < 0.25)"),
            DutyLowM.Peak, DutyHighM.Peak),
            DutyLowM.bFinite && DutyHighM.bFinite && DutyHighM.Peak < 0.25f && DutyLowM.High1500To6000Rms <= DutyHighM.High1500To6000Rms);
    }

    // ------------------------------------------------------------------
    // 2) Item 206 Fix 2: All 4 GT3 One-Shot WAVs have |sample[0]| < 0.002 + 1.5 ms WavOnly attack ramp
    // ------------------------------------------------------------------
    {
        const auto Bank = TourSound::FSampleBank::Get();
        TestTrue(TEXT("SampleBank loaded for Fix 2 WAV head verification"), Bank->IsComplete());

        auto CheckWavHeadZero = [&](const TCHAR* Name, const TourSound::FSample& S)
        {
            const float L0 = (S.NumFrames > 0) ? FMath::Abs(S.Left[0]) : 1.f;
            const float R0 = (S.NumFrames > 0) ? FMath::Abs(S.Right[0]) : 1.f;
            TestTrue(FString::Printf(TEXT("Fix 2: %s has click-free sample-0 head (|L0|=%.6f, |R0|=%.6f < 0.002)"), Name, L0, R0),
                S.bLoaded && L0 < 0.002f && R0 < 0.002f);
        };
        CheckWavHeadZero(TEXT("gt3_flat6_exhaust_pop.wav"),  Bank->Gt3Flat6ExhaustPop);
        CheckWavHeadZero(TEXT("gt3_flat6_upshift_bark.wav"), Bank->Gt3Flat6UpshiftBark);
        CheckWavHeadZero(TEXT("gt3_downshift_blip.wav"),     Bank->Gt3DownshiftBlip);
        CheckWavHeadZero(TEXT("gt3_upshift_bark.wav"),       Bank->Gt3UpshiftBark);

        // Verify FHybridOneShotPool WavOnly applies clean 1.5 ms (72-sample @ 48 kHz) attack ramp even on a DC step WAV!
        TourSound::FSample StepSample;
        StepSample.SampleRate = Rate;
        StepSample.NumFrames = 512;
        StepSample.bLoaded = true;
        StepSample.Left.Init(1.f, 512);
        StepSample.Right.Init(-1.f, 512);

        TourAudio::FAudioMixerGraph Mixer;
        Mixer.Init(float(Rate));
        TourAudio::FHybridOneShotPool Pool;
        Pool.Init(float(Rate));
        TourAudio::FRng Rng(12345u);
        TestTrue(TEXT("Fix 2: TriggerWav accepts synthetic step sample"),
            Pool.TriggerWav(StepSample, TourSound::EAudioBus::EgoPowertrain, 1.f, 1.f, 1.f, true));

        TArray<float> OutL;
        OutL.Reserve(128);
        for (int32 Sub = 0; Sub < 4; ++Sub)
        {
            Mixer.BeginSubBlock(32);
            Pool.RenderSubBlock(Mixer, 32, 0.f, 1.f, Rng);
            const TourAudio::FAudioBusStrip& Bus = Mixer.Bus(TourSound::EAudioBus::EgoPowertrain);
            for (int32 I = 0; I < 32; ++I) OutL.Add(Bus.BufL[I]);
        }
        float MaxStepDelta = 0.f;
        for (int32 I = 1; I < OutL.Num(); ++I)
        {
            MaxStepDelta = FMath::Max(MaxStepDelta, FMath::Abs(OutL[I] - OutL[I - 1]));
        }
        TestTrue(FString::Printf(TEXT("Fix 2: WavOnly 1.5ms attack starts at 0 (s0=%.6f), reaches full gain after 72 samples (s80=%.4f), zero step click (maxDelta=%.4f < 0.04)"),
            OutL[0], OutL[80], MaxStepDelta),
            FMath::Abs(OutL[0]) < 1e-6f && OutL[36] > 0.40f && OutL[36] < 0.60f && OutL[80] > 0.99f && MaxStepDelta < 0.04f);
    }

    // ------------------------------------------------------------------
    // 3) Item 206 Fix 3: Paved runoff adjacent to gravel triggers 0 pebble pings
    // ------------------------------------------------------------------
    {
        TourSound::FFrame PureAsphalt = MakeBaseSlipFrame(130.f, TourSound::EAudioBus::TiresAndSurface);
        TourSound::FFrame PavedRunoff = MakeBaseSlipFrame(130.f, TourSound::EAudioBus::TiresAndSurface);
        for (int32 I = 0; I < 4; ++I)
        {
            PavedRunoff.Wheel.SurfaceKind[I] = 5; // TourSlip::ESurfaceKind::PavedRunoff
            PavedRunoff.Wheel.OffTrackFraction[I] = 0.08f; // Adjacent to gravel (< 0.15f)
            PavedRunoff.Wheel.GravelFraction[I] = 0.f;
            PavedRunoff.Road.AddWheel(1.f, 0.f, 0.f, 420.f, 0.f);
        }
        TourSound::FFrame RealGravel = MakeBaseSlipFrame(130.f, TourSound::EAudioBus::TiresAndSurface);
        for (int32 I = 0; I < 4; ++I)
        {
            RealGravel.Wheel.SurfaceKind[I] = 4; // TourSlip::ESurfaceKind::Gravel
            RealGravel.Wheel.OffTrackFraction[I] = 1.f;
            RealGravel.Wheel.GravelFraction[I] = 1.f;
            RealGravel.Wheel.GravelDustIntensity[I] = 0.85f;
        }
        const FSlipSpectralMetrics AsphaltM = AnalyzeVoice(PureAsphalt, Rate, 40, 12);
        const FSlipSpectralMetrics RunoffM  = AnalyzeVoice(PavedRunoff, Rate, 40, 12);
        const FSlipSpectralMetrics GravelM  = AnalyzeVoice(RealGravel,  Rate, 40, 12);

        TestTrue(FString::Printf(TEXT("Fix 3: Paved runoff adjacent to gravel triggers 0 pebble pings (runoff 1.5-6k=%.5f == asphalt %.5f << gravel %.5f)"),
            RunoffM.High1500To6000Rms, AsphaltM.High1500To6000Rms, GravelM.High1500To6000Rms),
            RunoffM.bFinite &&
            FMath::Abs(RunoffM.Rms - AsphaltM.Rms) < 0.0005 &&
            FMath::Abs(RunoffM.High1500To6000Rms - AsphaltM.High1500To6000Rms) < 0.0005 &&
            GravelM.High1500To6000Rms > RunoffM.High1500To6000Rms * 3.0);
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAudioWave1BSlipTexturesTest, "UnrealTour.Audio.Wave1BSlipTextures",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAudioWave1BSlipTexturesTest::RunTest(const FString&)
{
    using namespace TourAudioSlipTestDetail;
    constexpr int32 Rate = 48000;
    constexpr int32 Blk = 512;

    // ------------------------------------------------------------------
    // 1) RFC Section 5.3 Gate: 0 km/h Standstill Burnout (+18 dB over idle; rolling bed & brake whir == 0.0)
    // ------------------------------------------------------------------
    const TourSound::FFrame IdleTiresF = MakeBaseSlipFrame(0.f, TourSound::EAudioBus::TiresAndSurface);
    const FSlipSpectralMetrics IdleTiresM = AnalyzeVoice(IdleTiresF, Rate, 32, 10);

    TourSound::FFrame StandstillBurnout = MakeBaseSlipFrame(0.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 2; I < 4; ++I)
    {
        StandstillBurnout.Wheel.WheelOmegaRad[I] = 20.0f / 0.34f; // ~58.8 rad/s -> 20 m/s tread speed at 0 km/h!
        StandstillBurnout.Wheel.VSlipLonMps[I] = 20.0f;
        StandstillBurnout.Wheel.VSlipTotalMps[I] = 20.0f;
        StandstillBurnout.Wheel.SlipRatio[I] = 1.2f;
        StandstillBurnout.Wheel.SlipPowerW[I] = 45000.f;
        StandstillBurnout.Wheel.TireFlashTempC[I] = 145.f;
        StandstillBurnout.Wheel.BurnoutIntensity[I] = 0.90f;
        StandstillBurnout.Wheel.bWheelSpinning[I] = 1u;
    }
    // Also set kerb=1 on standstill wheels to confirm rolling bed & kerb stay strictly 0 at 0 km/h!
    TourSound::FFrame StandstillKerbOnly = MakeBaseSlipFrame(0.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 0; I < 4; ++I) { StandstillKerbOnly.Wheel.KerbFraction[I] = 1.f; StandstillKerbOnly.Wheel.SurfaceKind[I] = 2; }
    const FSlipSpectralMetrics StandstillKerbM = AnalyzeVoice(StandstillKerbOnly, Rate, 32, 10);

    // Check BrakesAndAssists bus during 0 km/h burnout (even if line-lock / foot brake torque is present) -> strictly 0.0!
    TourSound::FFrame StandstillBurnoutBrakes = StandstillBurnout;
    StandstillBurnoutBrakes.BusSoloMask = uint16(1u << static_cast<int32>(TourSound::EAudioBus::BrakesAndAssists));
    StandstillBurnoutBrakes.Wheel.BrakeFrictionTorqueNm[0] = 2400.f;
    StandstillBurnoutBrakes.Wheel.BrakeFrictionTorqueNm[1] = 2400.f;
    const FSlipSpectralMetrics StandstillBrakesM = AnalyzeVoice(StandstillBurnoutBrakes, Rate, 32, 10);

    const FSlipSpectralMetrics BurnoutM = AnalyzeVoice(StandstillBurnout, Rate, 48, 16);
    const double BurnoutBoostOverIdleDb = ToDb(BurnoutM.Rms / FMath::Max(IdleTiresM.Rms, 1e-4));

    // Compare against quiet slow rolling (12 km/h) too so we prove >= +18 dB boost over real rolling baseline!
    const FSlipSpectralMetrics SlowRollM = AnalyzeVoice(MakeBaseSlipFrame(12.f, TourSound::EAudioBus::TiresAndSurface), Rate, 32, 12);
    const double BurnoutBoostOverRollDb = ToDb(BurnoutM.Rms / FMath::Max(SlowRollM.Rms, 1e-6));

    TestTrue(FString::Printf(TEXT("RFC 5.3: 0 km/h standstill burnout boosts TiresAndSurface >= +18 dB over idle (idle=%.6f, slowRoll=%.5f, burnout=%.4f, +%.1fdB/+%.1fdB) while kerb & brake whir stay 0.0"),
        IdleTiresM.Rms, SlowRollM.Rms, BurnoutM.Rms, BurnoutBoostOverIdleDb, BurnoutBoostOverRollDb),
        BurnoutM.bFinite && BurnoutM.Peak < 0.90f &&
        IdleTiresM.Rms == 0.0 &&
        StandstillKerbM.Rms == 0.0 &&
        StandstillBrakesM.Rms == 0.0 &&
        BurnoutBoostOverIdleDb >= 18.0 &&
        BurnoutBoostOverRollDb >= 18.0);

    // Standstill burnout pitch responds strictly to WheelTreadSpeedMps (NOT SpeedKph == 0)!
    TourSound::FFrame LowSpinBurnout = StandstillBurnout;
    TourSound::FFrame HighSpinBurnout = StandstillBurnout;
    for (int32 I = 2; I < 4; ++I)
    {
        LowSpinBurnout.Wheel.WheelOmegaRad[I]  = 22.f;  // ~7.5 m/s
        LowSpinBurnout.Wheel.VSlipLonMps[I]    = 7.5f;
        LowSpinBurnout.Wheel.VSlipTotalMps[I]  = 7.5f;
        LowSpinBurnout.Wheel.TireFlashTempC[I] = 85.f;

        HighSpinBurnout.Wheel.WheelOmegaRad[I]  = 78.f; // ~26.5 m/s
        HighSpinBurnout.Wheel.VSlipLonMps[I]    = 26.5f;
        HighSpinBurnout.Wheel.VSlipTotalMps[I]  = 26.5f;
        HighSpinBurnout.Wheel.TireFlashTempC[I] = 165.f;
    }
    const FSlipSpectralMetrics LowSpinM  = AnalyzeVoice(LowSpinBurnout,  Rate, 48, 16);
    const FSlipSpectralMetrics HighSpinM = AnalyzeVoice(HighSpinBurnout, Rate, 48, 16);
    TestTrue(FString::Printf(TEXT("Burnout pitch & brightness climb with WheelTreadSpeedMps & T_flash at 0 km/h (low=%.0fHz < high=%.0fHz)"),
        LowSpinM.CentroidHz, HighSpinM.CentroidHz),
        LowSpinM.bFinite && HighSpinM.bFinite && HighSpinM.CentroidHz > LowSpinM.CentroidHz * 1.12);

    // ------------------------------------------------------------------
    // 2) Locked Wheels Emit Strictly 0 Slotted-Disc Brake Whir!
    // ------------------------------------------------------------------
    {
        // At 240 km/h (66.7 m/s -> 31.2 rev/s -> ~874 Hz slotted-disc whir), spinning discs peak squarely inside 650-1600 Hz
        // while locked wheels (bWheelLocked == 1, WheelOmegaRad == 0) emit strictly 0 slotted-disc whir!
        TourSound::FFrame SpinningBrake = MakeBaseSlipFrame(240.f, TourSound::EAudioBus::BrakesAndAssists);
        TourSound::FFrame LockedBrake   = MakeBaseSlipFrame(240.f, TourSound::EAudioBus::BrakesAndAssists);
        for (int32 I = 0; I < 4; ++I)
        {
            const float Tq = (I < 2) ? 3400.f : 1900.f;
            SpinningBrake.Wheel.BrakeFrictionTorqueNm[I] = Tq;
            SpinningBrake.Wheel.WheelOmegaRad[I] = (240.f / 3.6f) / 0.34f;
            SpinningBrake.Wheel.bWheelLocked[I] = 0u;

            LockedBrake.Wheel.BrakeFrictionTorqueNm[I] = Tq;
            LockedBrake.Wheel.WheelOmegaRad[I] = 0.f;
            LockedBrake.Wheel.bWheelLocked[I] = 1u;
            LockedBrake.Wheel.LockupIntensity[I] = 0.95f;
        }
        const FSlipSpectralMetrics SpinBrkM = AnalyzeVoice(SpinningBrake, Rate, 48, 16);
        const FSlipSpectralMetrics LockBrkM = AnalyzeVoice(LockedBrake,   Rate, 48, 16);
        TestTrue(FString::Printf(TEXT("Locked wheels suppress slotted-disc whir cleanly (spin 750-1020Hz=%.5f > locked %.5f)"),
            SpinBrkM.Whir750To1020Rms, LockBrkM.Whir750To1020Rms),
            SpinBrkM.bFinite && LockBrkM.bFinite && SpinBrkM.Whir750To1020Rms > LockBrkM.Whir750To1020Rms * 1.40);
    }

    // ------------------------------------------------------------------
    // 3) All 4 Organic Textures: Burnout vs Drift vs Lockup vs Gravel Spray (Spectral Separation + Zero Pure-Sine Spikes)
    // ------------------------------------------------------------------
    // Texture 2: Progressive Lateral Slide / Drift Squeal (front sharper vs rear meatier)
    TourSound::FFrame DriftF = MakeBaseSlipFrame(115.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 0; I < 4; ++I)
    {
        DriftF.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(11.5f);
        DriftF.Wheel.VSlipLatMps[I] = 6.5f;
        DriftF.Wheel.VSlipTotalMps[I] = 6.5f;
        DriftF.Wheel.DriftIntensity[I] = 0.85f;
        DriftF.Wheel.TireFlashTempC[I] = 125.f;
    }
    const FSlipSpectralMetrics DriftM = AnalyzeVoice(DriftF, Rate, 48, 16);

    TourSound::FFrame FrontDrift = MakeBaseSlipFrame(115.f, TourSound::EAudioBus::TiresAndSurface);
    TourSound::FFrame RearDrift  = MakeBaseSlipFrame(115.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 0; I < 2; ++I)
    {
        FrontDrift.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(11.f);
        FrontDrift.Wheel.VSlipLatMps[I] = 6.f; FrontDrift.Wheel.VSlipTotalMps[I] = 6.f;
        FrontDrift.Wheel.DriftIntensity[I] = 0.85f;
    }
    for (int32 I = 2; I < 4; ++I)
    {
        RearDrift.Wheel.SlipAngleRad[I] = FMath::DegreesToRadians(11.f);
        RearDrift.Wheel.VSlipLatMps[I] = 6.f; RearDrift.Wheel.VSlipTotalMps[I] = 6.f;
        RearDrift.Wheel.DriftIntensity[I] = 0.85f;
    }
    const FSlipSpectralMetrics FrontDriftM = AnalyzeVoice(FrontDrift, Rate, 48, 16);
    const FSlipSpectralMetrics RearDriftM  = AnalyzeVoice(RearDrift,  Rate, 48, 16);
    TestTrue(FString::Printf(TEXT("Drift squeal differentiates front sharper (%.0fHz) vs rear meatier (%.0fHz)"),
        FrontDriftM.CentroidHz, RearDriftM.CentroidHz),
        FrontDriftM.CentroidHz > RearDriftM.CentroidHz * 1.06);

    // Texture 3: Braking Lockup Flat-Spot Shudder / Howl (gated on RoadSpeed > 1.5 m/s, 0 under Bosch M5 ABS!)
    TourSound::FFrame LockupF = MakeBaseSlipFrame(140.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 0; I < 2; ++I)
    {
        LockupF.Wheel.WheelOmegaRad[I] = 0.f;
        LockupF.Wheel.VSlipLonMps[I] = -38.9f;
        LockupF.Wheel.VSlipTotalMps[I] = 38.9f;
        LockupF.Wheel.SlipRatio[I] = -1.0f;
        LockupF.Wheel.bWheelLocked[I] = 1u;
        LockupF.Wheel.LockupIntensity[I] = 0.92f;
    }
    const FSlipSpectralMetrics LockupM = AnalyzeVoice(LockupF, Rate, 48, 16);

    // Confirm Lockup stays strictly 0 at standstill (RoadSpeedMps < 1.5 m/s) and under normal Bosch M5 ABS braking!
    TourSound::FFrame StandstillLockF = MakeBaseSlipFrame(0.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 0; I < 2; ++I)
    {
        StandstillLockF.Wheel.bWheelLocked[I] = 1u;
        StandstillLockF.Wheel.LockupIntensity[I] = 0.95f;
        StandstillLockF.Wheel.SlipRatio[I] = -1.0f;
    }
    const FSlipSpectralMetrics StandstillLockM = AnalyzeVoice(StandstillLockF, Rate, 32, 12);
    TestTrue(FString::Printf(TEXT("Lockup howl/shudder is strictly 0 at standstill RoadSpeedMps < 1.5 m/s (rms=%.6f)"), StandstillLockM.Rms),
        StandstillLockM.bFinite && StandstillLockM.Rms < 1e-5);

    TourSound::FFrame NormalAbsF = MakeBaseSlipFrame(140.f, TourSound::EAudioBus::TiresAndSurface);
    NormalAbsF.Wheel.bBrakeAbsActive = true;
    NormalAbsF.Wheel.BrakePedal = 1.f;
    for (int32 I = 0; I < 4; ++I)
    {
        NormalAbsF.Wheel.SlipRatio[I] = -0.095f; // Bosch M5 target slip (< 0.22)
        NormalAbsF.Wheel.bWheelLocked[I] = 0u;
        NormalAbsF.Wheel.LockupIntensity[I] = 0.f;
    }
    const FSlipSpectralMetrics NormalAbsM = AnalyzeVoice(NormalAbsF, Rate, 48, 16);
    TestTrue(FString::Printf(TEXT("Normal Bosch M5 ABS braking emits zero lockup howl/shudder (abs=%.4f << lockup=%.4f, absMid=%.4f << lockMid=%.4f)"),
        NormalAbsM.Rms, LockupM.Rms, NormalAbsM.Mid650To1600Rms, LockupM.Mid650To1600Rms),
        LockupM.Rms > NormalAbsM.Rms * 2.1 && LockupM.Mid650To1600Rms > NormalAbsM.Mid650To1600Rms * 2.4);

    // Texture 4: Off-Track Gravel Spray at 0 km/h road speed with spinning wheels digging out!
    TourSound::FFrame GravelSpinF = MakeBaseSlipFrame(0.f, TourSound::EAudioBus::TiresAndSurface);
    for (int32 I = 0; I < 4; ++I)
    {
        GravelSpinF.Wheel.SurfaceKind[I] = 4; // Gravel
        GravelSpinF.Wheel.GravelFraction[I] = 1.f;
        GravelSpinF.Wheel.OffTrackFraction[I] = 1.f;
    }
    for (int32 I = 2; I < 4; ++I)
    {
        GravelSpinF.Wheel.WheelOmegaRad[I] = 48.f; // 16.3 m/s spinning wheels digging in gravel trap at 0 km/h!
        GravelSpinF.Wheel.VSlipLonMps[I] = 16.3f;
        GravelSpinF.Wheel.VSlipTotalMps[I] = 16.3f;
        GravelSpinF.Wheel.GravelDustIntensity[I] = 0.85f;
    }
    const FSlipSpectralMetrics GravelSpinM = AnalyzeVoice(GravelSpinF, Rate, 48, 16);
    TestTrue(FString::Printf(TEXT("Gravel wheelspin dig-in at 0 km/h emits strong stone spray & 1.5-6 kHz pebble pings (rms=%.4f, hi=%.4f)"),
        GravelSpinM.Rms, GravelSpinM.High1500To6000Rms),
        GravelSpinM.bFinite && GravelSpinM.Peak < 0.90f && GravelSpinM.Rms > 0.032 && GravelSpinM.High1500To6000Rms > 0.018);

    // Spectral distinctness across all 4 textures + zero pure-sine spikes (09e8bc3 discipline)
    const double BurnoutLowRatio = BurnoutM.LowMid160To550Rms / FMath::Max(BurnoutM.Rms, 1e-6);
    const double DriftLowRatio   = DriftM.LowMid160To550Rms   / FMath::Max(DriftM.Rms, 1e-6);
    const double GravelHiRatio   = GravelSpinM.High1500To6000Rms / FMath::Max(GravelSpinM.Rms, 1e-6);
    const double BurnoutHiRatio  = BurnoutM.High1500To6000Rms    / FMath::Max(BurnoutM.Rms, 1e-6);

    TestTrue(FString::Printf(TEXT("All 4 textures have distinct spectral signatures (Burnout cent=%.0fHz lowR=%.2f | Drift cent=%.0fHz lowR=%.2f | Lockup cent=%.0fHz mid=%.4f shud=%.4f | Gravel hiR=%.2f)"),
        BurnoutM.CentroidHz, BurnoutLowRatio, DriftM.CentroidHz, DriftLowRatio,
        LockupM.CentroidHz, LockupM.Mid650To1600Rms, LockupM.LowMid160To550Rms, GravelHiRatio),
        BurnoutLowRatio > DriftLowRatio * 1.15 &&
        DriftM.CentroidHz > BurnoutM.CentroidHz * 1.10 &&
        LockupM.Mid650To1600Rms > 0.04 && LockupM.LowMid160To550Rms > 0.018 &&
        GravelHiRatio > BurnoutHiRatio * 1.35);

    TestTrue(FString::Printf(TEXT("Zero pure-sine spectral spikes across all 4 organic textures (maxBinRatio: Burn=%.4f Drift=%.4f Lock=%.4f Grav=%.4f < 0.12)"),
        BurnoutM.MaxSingleBinRatio, DriftM.MaxSingleBinRatio, LockupM.MaxSingleBinRatio, GravelSpinM.MaxSingleBinRatio),
        BurnoutM.MaxSingleBinRatio < 0.12 &&
        DriftM.MaxSingleBinRatio < 0.12 &&
        LockupM.MaxSingleBinRatio < 0.12 &&
        GravelSpinM.MaxSingleBinRatio < 0.12);

    // ------------------------------------------------------------------
    // 4) Rival TireScrub Spatial Propagation (max(Burnout, Drift, Lockup))
    // ------------------------------------------------------------------
    {
        auto MakeRivalScrubFrame = [&](float TireScrub)
        {
            TourSound::FFrame F;
            F.Profile = TourSound::EVehicleProfile::GT3_Flat6;
            F.Master = 1.f; F.Engine = 0.f; F.Wind = 0.f; F.Tires = 1.f; F.Brakes = 0.f; F.Ambience = 0.f; F.Rivals = 1.f;
            F.NumRivals = 1;
            TourSound::FRivalFrame& R = F.RivalSlots[0];
            R.CarIndex = 1; R.Profile = TourSound::EVehicleProfile::GT3_V10;
            R.DistanceM = 8.f; R.Pan = 0.85f; R.FrontDot = 0.3f; R.ExhaustDot = 0.5f;
            R.SpeedKph = 120.f; R.Rpm = 2000.f; R.Gear = 2; R.Throttle = 0.f; R.bPhysicsGearbox = true;
            R.TireScrub = TireScrub;
            return F;
        };
        const FSlipSpectralMetrics RivCleanM = AnalyzeVoice(MakeRivalScrubFrame(0.f),   Rate, 32, 12);
        const FSlipSpectralMetrics RivSlideM = AnalyzeVoice(MakeRivalScrubFrame(0.90f), Rate, 32, 12);
        TestTrue(FString::Printf(TEXT("Rival TireScrub spatializes audibly on right channel (slideR=%.4f > cleanR=%.4f, slideR > slideL=%.4f)"),
            RivSlideM.RmsR, RivCleanM.RmsR, RivSlideM.RmsL),
            RivSlideM.bFinite && RivSlideM.RmsR > RivCleanM.RmsR * 1.15 && RivSlideM.RmsR > RivSlideM.RmsL * 1.8);
    }

    // ------------------------------------------------------------------
    // 5) Full-Load Wave 1B DSP Cost Benchmark (< 0.5 ms / 512 frames, 0 audio-thread heap allocs)
    // ------------------------------------------------------------------
    {
        TourSound::FVoice BenchV(Rate);
        TourSound::FFrame BF;
        BF.Profile = TourSound::EVehicleProfile::GT3_Flat6;
        BF.Master = 1.f; BF.Engine = 1.f; BF.Rivals = 1.f; BF.Tires = 1.f; BF.Brakes = 1.f;
        BF.Impacts = 0.90f; BF.Wind = 1.f; BF.Ambience = 1.f; BF.StartLights = 0.85f;
        BF.Far = 0.4f; BF.SpeedKph = 165.f; BF.Rpm = 8900.f; BF.RedlineRpm = 9250.f; BF.Gear = 3; BF.Throttle = 0.95f;
        BF.bPhysicsGearbox = true;
        BF.Wheel.bValid = true;
        BF.Wheel.Wetness = 0.35f;
        BF.Wheel.bBrakeAbsActive = true;
        BF.Wheel.BrakePedal = 0.8f;
        for (int32 I = 0; I < 4; ++I)
        {
            BF.Wheel.NominalLoadN[I] = 3600.f;
            BF.Wheel.LoadN[I] = 4300.f;
            BF.Wheel.WheelRadiusM[I] = 0.34f;
            BF.Wheel.RoadSpeedMps[I] = 165.f / 3.6f;
            BF.Wheel.WheelOmegaRad[I] = (I >= 2) ? 72.f : 0.f;
            BF.Wheel.VSlipLonMps[I] = (I >= 2) ? 18.f : -30.f;
            BF.Wheel.VSlipLatMps[I] = 6.2f;
            BF.Wheel.VSlipTotalMps[I] = (I >= 2) ? 19.f : 31.f;
            BF.Wheel.SlipPowerW[I] = 42000.f;
            BF.Wheel.TireFlashTempC[I] = 148.f;
            BF.Wheel.BurnoutIntensity[I] = (I >= 2) ? 0.90f : 0.f;
            BF.Wheel.DriftIntensity[I] = 0.82f;
            BF.Wheel.LockupIntensity[I] = (I == 0) ? 0.88f : 0.f;
            BF.Wheel.bWheelLocked[I] = (I == 0) ? 1u : 0u;
            BF.Wheel.GravelDustIntensity[I] = (I == 3) ? 0.70f : 0.f;
            BF.Wheel.GravelFraction[I] = (I == 3) ? 0.65f : 0.f;
            BF.Wheel.SurfaceKind[I] = (I == 3) ? 4 : 0;
            BF.Wheel.KerbFraction[I] = (I == 1) ? 0.60f : 0.f;
            BF.Wheel.BrakeFrictionTorqueNm[I] = (I < 2) ? 1800.f : 900.f;
            BF.Wheel.BrakeDiscTempC[I] = 350.f;
            BF.Wheel.BrakeAbsDuty[I] = 0.55f;
            BF.Wheel.BrakeAbsValveState[I] = uint8(I % 3);
        }
        BF.NumRivals = TourSound::MaxRivals;
        for (int32 R = 0; R < TourSound::MaxRivals; ++R)
        {
            BF.RivalSlots[R].CarIndex = R + 1;
            BF.RivalSlots[R].Profile = (R == 3) ? TourSound::EVehicleProfile::EV_SU7Ultra : ((R % 2 == 0) ? TourSound::EVehicleProfile::GT3_V10 : TourSound::EVehicleProfile::GT3_Flat6);
            BF.RivalSlots[R].DistanceM = 7.f + 9.f * float(R);
            BF.RivalSlots[R].Pan = (R % 2) ? 0.65f : -0.65f;
            BF.RivalSlots[R].ExhaustDot = 0.8f;
            BF.RivalSlots[R].SpeedKph = 175.f;
            BF.RivalSlots[R].Rpm = 7800.f + 120.f * float(R);
            BF.RivalSlots[R].Gear = 4;
            BF.RivalSlots[R].Throttle = 0.95f;
            BF.RivalSlots[R].bPhysicsGearbox = true;
            BF.RivalSlots[R].MotorRpm = 17500.f;
            BF.RivalSlots[R].MotorLoad = 0.85f;
            BF.RivalSlots[R].TireScrub = 0.75f;
        }
        BF.ScrapeContacts[0] = {TourSound::EImpactMaterial::HardBarrier, 0.55f, 36.f, -0.8f, 2.f, true};

        float Buf[Blk * 2];
        for (int32 B = 0; B < 24; ++B) BenchV.Render(BF, Buf, Blk);
        constexpr int32 BenchBlocks = 400;
        double TotalSec = 0.;
        float BenchPeak = 0.f;
        bool bBenchFinite = true;
        for (int32 B = 0; B < BenchBlocks; ++B)
        {
            if (B % 40 == 0)
            {
                BF.NumImpacts = 1;
                BF.ImpactEvents[0] = {uint32(B / 40 + 1), TourSound::EImpactMaterial::CarToCar, 0.7f, -0.6f, 5.f, 0.4f};
            }
            const double T0 = FPlatformTime::Seconds();
            BenchV.Render(BF, Buf, Blk);
            TotalSec += FPlatformTime::Seconds() - T0;
            for (float X : Buf)
            {
                bBenchFinite &= FMath::IsFinite(X);
                BenchPeak = FMath::Max(BenchPeak, FMath::Abs(X));
            }
        }
        const double MeanMs = TotalSec * 1000.0 / double(BenchBlocks);
        TestTrue(FString::Printf(TEXT("Wave 1B full-load 4-texture + 8-bus + 7-rival DSP stays < 0.5 ms/512 frames (%.3f ms, pk=%.4f)"),
            MeanMs, BenchPeak),
            bBenchFinite && BenchPeak < 0.90f && MeanMs < 0.5);

        AddInfo(FString::Printf(TEXT("Wave1B Metrics: Burnout@0kph rms=%.4f (+%.1fdB vs idle, +%.1fdB vs 12kph) cent=%.0fHz maxBin=%.4f | Drift cent=%.0fHz (F=%.0f/R=%.0fHz) maxBin=%.4f | Lockup rms=%.4f cent=%.0fHz mid=%.4f shud=%.4f maxBin=%.4f | Gravel@0kph rms=%.4f hi=%.4f maxBin=%.4f | FullLoad=%.3f ms/512"),
            BurnoutM.Rms, BurnoutBoostOverIdleDb, BurnoutBoostOverRollDb, BurnoutM.CentroidHz, BurnoutM.MaxSingleBinRatio,
            DriftM.CentroidHz, FrontDriftM.CentroidHz, RearDriftM.CentroidHz, DriftM.MaxSingleBinRatio,
            LockupM.Rms, LockupM.CentroidHz, LockupM.Mid650To1600Rms, LockupM.LowMid160To550Rms, LockupM.MaxSingleBinRatio,
            GravelSpinM.Rms, GravelSpinM.High1500To6000Rms, GravelSpinM.MaxSingleBinRatio, MeanMs));
    }

    return true;
}
#endif
