#include "TourAudioBus.h"

namespace TourAudio
{
void FAudioBusStrip::Init(float SampleRate)
{
    Reset();
    const float SafeRate = FMath::Max(SampleRate, 8000.f);
    EqBandL.Tune(SafeRate, 220.f, 1.0f);
    EqBandR.Tune(SafeRate, 220.f, 1.0f);
    Limiter.Init(SafeRate, 3.f, 140.f, 0.62f, 0.38f);
}

void FAudioBusStrip::Reset()
{
    FMemory::Memzero(BufL, sizeof(BufL));
    FMemory::Memzero(BufR, sizeof(BufR));
    Fader = 1.f;
    PrevFader = 1.f;
    StereoWidth = 1.f;
    ReverbSend = 0.f;
    bMuted = false;
    bSolo = false;
    EqBandL.Reset();
    EqBandR.Reset();
    EqGainK = 0.f;
    Limiter.Reset();
    LastLimiterGain = 1.f;
    MeterRmsL = MeterRmsR = 0.f;
    MeterPeakL = MeterPeakR = 0.f;
    LufsPower = 0.f;
}

void FAudioBusStrip::ClearSubBlock(int32 Count)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N > 0)
    {
        FMemory::Memzero(BufL, sizeof(float) * N);
        FMemory::Memzero(BufR, sizeof(float) * N);
    }
}

void FAudioBusStrip::ConfigureLimiter(float SampleRate, float AttackMs, float ReleaseMs, float Threshold, float Headroom)
{
    bEnableLimiter = true;
    Limiter.Init(FMath::Max(SampleRate, 8000.f), AttackMs, ReleaseMs, Threshold, Headroom);
}

void FAudioBusStrip::ConfigureEq(float SampleRate, float CenterHz, float Q)
{
    bEnableEq = true;
    const float SafeRate = FMath::Max(SampleRate, 8000.f);
    EqBandL.Tune(SafeRate, CenterHz, Q);
    EqBandR.Tune(SafeRate, CenterHz, Q);
}

void FAudioBusStrip::ProcessSubBlock(int32 Count, float SampleRate, float* ReverbSendAccum)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0) return;

    const float SafeRate = FMath::Max(SampleRate, 8000.f);
    const float SubDt = float(N) / SafeRate;
    const float InvN = 1.f / float(N);
    const float LufsCoef = 1.f - FMath::Exp(-SubDt / 0.400f); // 400 ms momentary window
    const float PeakDecay = FMath::Exp(-SubDt / 0.300f);

    const float TargetGain = bMuted ? 0.f : FMath::Max(Fader, 0.f);
    const float StartGain = PrevFader;
    const float StepGain = (TargetGain - StartGain) * InvN;
    PrevFader = TargetGain;

    if (TargetGain <= 1e-6f && StartGain <= 1e-6f)
    {
        FMemory::Memzero(BufL, sizeof(float) * N);
        FMemory::Memzero(BufR, sizeof(float) * N);
        MeterRmsL = 0.f;
        MeterRmsR = 0.f;
        MeterPeakL *= PeakDecay;
        MeterPeakR *= PeakDecay;
        LufsPower *= (1.f - LufsCoef);
        LastLimiterGain = 1.f;
        return;
    }

    const bool bWidthAdjust = FMath::Abs(StereoWidth - 1.f) > 1e-4f;
    const bool bSendReverb = (ReverbSendAccum != nullptr && ReverbSend > 1e-5f && !bMuted);
    float Gain = StartGain;
    float SumSqL = 0.f, SumSqR = 0.f;
    float BlockPeakL = 0.f, BlockPeakR = 0.f;
    float LimGain = 1.f;

    for (int32 I = 0; I < N; ++I)
    {
        Gain += StepGain;
        float L = BufL[I] * Gain;
        float R = BufR[I] * Gain;

        if (bWidthAdjust)
        {
            const float Mid = 0.5f * (L + R);
            const float Side = 0.5f * (L - R) * StereoWidth;
            L = Mid + Side;
            R = Mid - Side;
        }

        if (bEnableEq && (EqGainK != 0.f || EqBandL.Y1 != 0.f || EqBandR.Y1 != 0.f))
        {
            L += EqGainK * EqBandL.Tick(L);
            R += EqGainK * EqBandR.Tick(R);
        }

        if (bEnableLimiter)
        {
            LimGain = Limiter.Process(L, R);
        }

        if (bSendReverb)
        {
            ReverbSendAccum[I] += 0.5f * (L + R) * ReverbSend;
        }

        BufL[I] = L;
        BufR[I] = R;

        SumSqL += L * L;
        SumSqR += R * R;
        BlockPeakL = FMath::Max(BlockPeakL, FMath::Abs(L));
        BlockPeakR = FMath::Max(BlockPeakR, FMath::Abs(R));
    }

    const float MeanSqL = SumSqL * InvN;
    const float MeanSqR = SumSqR * InvN;
    MeterRmsL = FMath::Sqrt(MeanSqL);
    MeterRmsR = FMath::Sqrt(MeanSqR);
    MeterPeakL = FMath::Max(BlockPeakL, MeterPeakL * PeakDecay);
    MeterPeakR = FMath::Max(BlockPeakR, MeterPeakR * PeakDecay);
    LufsPower += LufsCoef * ((MeanSqL + MeanSqR) - LufsPower);
    LastLimiterGain = LimGain;
}

TourSound::FBusMeterSnapshot FAudioBusStrip::ReadMeter() const
{
    TourSound::FBusMeterSnapshot M;
    M.RmsL = MeterRmsL;
    M.RmsR = MeterRmsR;
    M.PeakL = MeterPeakL;
    M.PeakR = MeterPeakR;
    M.MomentaryLufs = PowerToLufs(LufsPower);
    M.LimiterGain = LastLimiterGain;
    M.bMuted = bMuted;
    M.bSolo = bSolo;
    return M;
}

void FAudioMixerGraph::Init(float SampleRate)
{
    Rate = FMath::Max(SampleRate, 8000.f);
    const float Dt = 1.f / Rate;
    FastCoef = 1.f - FMath::Exp(-Dt * 140.f);
    SlowCoef = 1.f - FMath::Exp(-Dt * 26.f);
    DcCoef = 1.f - FMath::Exp(-2.f * UE_PI * 22.f * Dt);
    RefCoef = 1.f - FMath::Exp(-2.f * UE_PI * 4200.f * Dt);

    static constexpr float TapMsL[4] = {13.1f, 21.7f, 33.4f, 47.2f};
    static constexpr float TapMsR[4] = {15.9f, 25.3f, 36.8f, 51.1f};
    for (int32 K = 0; K < 4; ++K)
    {
        TapL[K] = FMath::Clamp(FMath::RoundToInt(TapMsL[K] * 0.001f * Rate), 1, ReflectSize - 2);
        TapR[K] = FMath::Clamp(FMath::RoundToInt(TapMsR[K] * 0.001f * Rate), 1, ReflectSize - 2);
    }

    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        Strips[B].Init(Rate);
    }
    // RivalPowertrain uses stereo-linked ballistic pack limiter (matches Multi-Car Phase 1).
    Strips[static_cast<int32>(TourSound::EAudioBus::RivalPowertrain)].ConfigureLimiter(Rate, 3.f, 140.f, 0.62f, 0.38f);

    EgoLowMidBand.Tune(Rate, 220.f, 0.85f);
    RivalMudBandL.Tune(Rate, 220.f, 1.0f);
    RivalMudBandR.Tune(Rate, 220.f, 1.0f);
    MasterLimiter.Init(Rate, 3.f, 160.f, 0.62f, 0.38f);
    Reset();
}

void FAudioMixerGraph::Reset()
{
    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        const bool bLim = Strips[B].bEnableLimiter;
        const bool bEq = Strips[B].bEnableEq;
        Strips[B].Reset();
        Strips[B].bEnableLimiter = bLim;
        Strips[B].bEnableEq = bEq;
    }
    FMemory::Memzero(ReverbSendBuf, sizeof(ReverbSendBuf));
    FMemory::Memzero(Reflect, sizeof(Reflect));
    ReflectCursor = 0;
    RefLpL = RefLpR = 0.f;
    EgoLowMidBand.Reset();
    RivalMudBandL.Reset();
    RivalMudBandR.Reset();
    EgoLowMidEnv = 0.f;
    LastMudCarveDb = 0.f;
    MasterLimiter.Reset();
    LastMasterLimGain = 1.f;
    DcLpL = DcLpR = DcOutL = DcOutR = 0.f;
    WarmLpL = WarmLpR = 0.f;
    ActiveSoloMask = 0;
    MasterRmsL = MasterRmsR = 0.f;
    MasterPeakL = MasterPeakR = 0.f;
    MasterLufsPower = 0.f;
}

void FAudioMixerGraph::BeginSubBlock(int32 Count)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        Strips[B].ClearSubBlock(N);
        Strips[B].ReverbSend = 0.f;
    }
    if (N > 0)
    {
        FMemory::Memzero(ReverbSendBuf, sizeof(float) * N);
    }
}

void FAudioMixerGraph::ConfigureFromState(const TourSound::FFrame& SmoothedState,
    uint16 MuteMask, uint16 SoloMask, const float (&Trim)[TourSound::NumAudioBuses])
{
    using TourSound::EAudioBus;
    auto SafeTrim = [&](EAudioBus B) -> float
    {
        const float T = Trim[static_cast<int32>(B)];
        return FMath::IsFinite(T) ? FMath::Clamp(T, 0.f, 4.f) : 1.f;
    };

    Bus(EAudioBus::EgoPowertrain).Fader     = Unit(SmoothedState.Engine) * SafeTrim(EAudioBus::EgoPowertrain);
    Bus(EAudioBus::RivalPowertrain).Fader   = Unit(SmoothedState.Rivals) * SafeTrim(EAudioBus::RivalPowertrain);
    Bus(EAudioBus::TiresAndSurface).Fader   = Unit(SmoothedState.Tires) * SafeTrim(EAudioBus::TiresAndSurface);
    Bus(EAudioBus::BrakesAndAssists).Fader  = Unit(SmoothedState.Brakes) * SafeTrim(EAudioBus::BrakesAndAssists);
    Bus(EAudioBus::ImpactsAndScrapes).Fader = Unit(SmoothedState.Impacts) * SafeTrim(EAudioBus::ImpactsAndScrapes);
    Bus(EAudioBus::AeroWind).Fader          = Unit(SmoothedState.Wind) * SafeTrim(EAudioBus::AeroWind);
    Bus(EAudioBus::AmbienceReverbBus).Fader = Unit(SmoothedState.Ambience) * SafeTrim(EAudioBus::AmbienceReverbBus);
    Bus(EAudioBus::UIAndRaceSignals).Fader  = Unit(SmoothedState.StartLights) * SafeTrim(EAudioBus::UIAndRaceSignals);

    ActiveSoloMask = SoloMask;
    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        const uint16 Bit = uint16(1u << B);
        Strips[B].bMuted = (MuteMask & Bit) != 0;
        Strips[B].bSolo = (SoloMask & Bit) != 0;
    }
}

void FAudioMixerGraph::MixSubBlock(int32 Count, float MasterStart, float MasterEnd, float* OutStereo, float VehicleLpfAlpha)
{
    using TourSound::EAudioBus;
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0 || !OutStereo) return;

    // 1) Process EgoPowertrain strip (applies Engine fader, mute, meters, and Ego wet reverb send).
    FAudioBusStrip& EgoStrip = Bus(EAudioBus::EgoPowertrain);
    EgoStrip.ProcessSubBlock(N, Rate, ReverbSendBuf);

    // 2) Process RivalPowertrain strip (applies Rivals fader, mute, RivalLimiter) then apply
    //    exact per-sample ego-low-mid-driven 220 Hz mud-carve Dynamic EQ (-4.5 dB peak dip).
    FAudioBusStrip& RivalStrip = Bus(EAudioBus::RivalPowertrain);
    RivalStrip.ProcessSubBlock(N, Rate, nullptr);
    {
        float CarveSumSqL = 0.f, CarveSumSqR = 0.f;
        float CarvePeakL = 0.f, CarvePeakR = 0.f;
        for (int32 I = 0; I < N; ++I)
        {
            const float EgoMid = 0.5f * (EgoStrip.BufL[I] + EgoStrip.BufR[I]);
            const float EgoLowMid = EgoLowMidBand.Tick(EgoMid);
            const float EgoLowMidAbs = FMath::Abs(EgoLowMid);
            const float CarveCoef = (EgoLowMidAbs > EgoLowMidEnv) ? FastCoef : SlowCoef;
            EgoLowMidEnv += CarveCoef * (EgoLowMidAbs - EgoLowMidEnv);
            const float CarveDepth = Unit((EgoLowMidEnv - 0.012f) / 0.13f);
            const float CarveK = -0.4043f * CarveDepth; // 10^(-4.5/20) - 1 = -0.4043 (-4.5 dB peak dip at 220 Hz)
            LastMudCarveDb = -4.5f * CarveDepth;

            float RL = RivalStrip.BufL[I];
            float RR = RivalStrip.BufR[I];
            if (RL != 0.f || RR != 0.f || RivalMudBandL.Y1 != 0.f || RivalMudBandR.Y1 != 0.f)
            {
                RL += CarveK * RivalMudBandL.Tick(RL);
                RR += CarveK * RivalMudBandR.Tick(RR);
                RivalStrip.BufL[I] = RL;
                RivalStrip.BufR[I] = RR;
            }
            CarveSumSqL += RL * RL;
            CarveSumSqR += RR * RR;
            CarvePeakL = FMath::Max(CarvePeakL, FMath::Abs(RL));
            CarvePeakR = FMath::Max(CarvePeakR, FMath::Abs(RR));
        }
        const float InvN = 1.f / float(N);
        RivalStrip.MeterRmsL = FMath::Sqrt(CarveSumSqL * InvN);
        RivalStrip.MeterRmsR = FMath::Sqrt(CarveSumSqR * InvN);
        RivalStrip.MeterPeakL = FMath::Max(RivalStrip.MeterPeakL, CarvePeakL);
        RivalStrip.MeterPeakR = FMath::Max(RivalStrip.MeterPeakR, CarvePeakR);
    }

    // 3) Process TiresAndSurface, BrakesAndAssists, ImpactsAndScrapes, and AeroWind strips.
    Bus(EAudioBus::TiresAndSurface).ProcessSubBlock(N, Rate, ReverbSendBuf);
    Bus(EAudioBus::BrakesAndAssists).ProcessSubBlock(N, Rate, ReverbSendBuf);
    Bus(EAudioBus::ImpactsAndScrapes).ProcessSubBlock(N, Rate, ReverbSendBuf);
    Bus(EAudioBus::AeroWind).ProcessSubBlock(N, Rate, ReverbSendBuf);

    // 4) Consolidated shared early-reflection AmbienceReverbBus: single 4096-sample ring buffer
    //    replacing the 3 copy-pasted GT3/EV/Rival reflection delay lines.
    FAudioBusStrip& AmbStrip = Bus(EAudioBus::AmbienceReverbBus);
    constexpr int32 Mask = ReflectSize - 1;
    for (int32 I = 0; I < N; ++I)
    {
        Reflect[ReflectCursor] = ReverbSendBuf[I];
        const float WetL = 0.13f * Reflect[(ReflectCursor - TapL[0]) & Mask]
                         + 0.10f * Reflect[(ReflectCursor - TapL[1]) & Mask]
                         + 0.07f * Reflect[(ReflectCursor - TapL[2]) & Mask]
                         + 0.05f * Reflect[(ReflectCursor - TapL[3]) & Mask];
        const float WetR = 0.12f * Reflect[(ReflectCursor - TapR[0]) & Mask]
                         + 0.10f * Reflect[(ReflectCursor - TapR[1]) & Mask]
                         + 0.07f * Reflect[(ReflectCursor - TapR[2]) & Mask]
                         + 0.05f * Reflect[(ReflectCursor - TapR[3]) & Mask];
        ReflectCursor = (ReflectCursor + 1) & Mask;
        RefLpL += RefCoef * (WetL - RefLpL);
        RefLpR += RefCoef * (WetR - RefLpR);
        AmbStrip.BufL[I] += RefLpL;
        AmbStrip.BufR[I] += RefLpR;
    }
    AmbStrip.ProcessSubBlock(N, Rate, nullptr);

    // 5) Process UIAndRaceSignals strip (summed POST-vehicle-limiter below).
    FAudioBusStrip& UiStrip = Bus(EAudioBus::UIAndRaceSignals);
    UiStrip.ProcessSubBlock(N, Rate, nullptr);

    // 6) Sum active vehicle buses (0..6) respecting Mute/Solo, run Master DC blocker & ballistic
    //    HDR limiter, apply Master gain, sum post-limiter UIAndRaceSignals, and SoftCeil.
    const bool bAnySolo = (ActiveSoloMask != 0);
    bool bBusToMaster[TourSound::NumAudioBuses];
    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        bBusToMaster[B] = !Strips[B].bMuted && (!bAnySolo || Strips[B].bSolo);
    }

    const float InvN = 1.f / float(N);
    const float StepMaster = (MasterEnd - MasterStart) * InvN;
    float CurMaster = MasterStart;

    // Optional post-finish warm 1st-order LPF on summed vehicle buses 0..6 (20 kHz -> 2.0 kHz).
    const float ClampedLpf = FMath::IsFinite(VehicleLpfAlpha) ? FMath::Clamp(VehicleLpfAlpha, 0.f, 1.f) : 0.f;
    const bool bApplyWarmLpf = (ClampedLpf > 1.e-4f);
    const float WarmCutoffHz = 20000.f * FMath::Pow(0.10f, ClampedLpf);
    const float WarmCoef = bApplyWarmLpf ? (1.f - FMath::Exp(-2.f * UE_PI * WarmCutoffHz / Rate)) : 1.f;

    float MasterSumSqL = 0.f, MasterSumSqR = 0.f;
    float BlockPeakL = 0.f, BlockPeakR = 0.f;

    for (int32 I = 0; I < N; ++I)
    {
        CurMaster += StepMaster;
        float L = 0.f, R = 0.f;
        for (int32 B = 0; B < static_cast<int32>(EAudioBus::UIAndRaceSignals); ++B)
        {
            if (bBusToMaster[B])
            {
                L += Strips[B].BufL[I];
                R += Strips[B].BufR[I];
            }
        }

        // Remove DC and sub-sonic rumble before the ballistic vehicle bus limiter.
        DcLpL += DcCoef * (L - DcLpL);
        DcLpR += DcCoef * (R - DcLpR);
        L -= DcLpL;
        R -= DcLpR;

        // Gentle 1st-order warm LPF during post-race results (tracks dry signal when bypassed for zero clicks).
        if (bApplyWarmLpf)
        {
            WarmLpL += WarmCoef * (L - WarmLpL);
            WarmLpR += WarmCoef * (R - WarmLpR);
            L = WarmLpL;
            R = WarmLpR;
        }
        else
        {
            WarmLpL = L;
            WarmLpR = R;
        }

        // Stereo-linked ballistic HDR vehicle limiter (attack ~3 ms, release ~160 ms, soft knee > 0.62).
        LastMasterLimGain = MasterLimiter.Process(L, R);
        const float VehicleBusGain = 0.66f * CurMaster;
        L *= VehicleBusGain;
        R *= VehicleBusGain;

        // Sum UIAndRaceSignals post-vehicle-bus-limiter (pre-SoftCeil) so FIA start-light cues
        // cut cleanly above an 8-car revving grid without engine intermodulation or clipping.
        if (bBusToMaster[static_cast<int32>(EAudioBus::UIAndRaceSignals)])
        {
            L += UiStrip.BufL[I] * CurMaster;
            R += UiStrip.BufR[I] * CurMaster;
        }

        DcOutL += DcCoef * (L - DcOutL);
        DcOutR += DcCoef * (R - DcOutR);
        const float FinalL = SoftCeil(L - DcOutL);
        const float FinalR = SoftCeil(R - DcOutR);
        OutStereo[I * 2] = FinalL;
        OutStereo[I * 2 + 1] = FinalR;

        MasterSumSqL += FinalL * FinalL;
        MasterSumSqR += FinalR * FinalR;
        BlockPeakL = FMath::Max(BlockPeakL, FMath::Abs(FinalL));
        BlockPeakR = FMath::Max(BlockPeakR, FMath::Abs(FinalR));
    }

    const float SubDt = float(N) / Rate;
    const float LufsCoef = 1.f - FMath::Exp(-SubDt / 0.400f);
    const float PeakDecay = FMath::Exp(-SubDt / 0.300f);
    const float MeanSqL = MasterSumSqL * InvN;
    const float MeanSqR = MasterSumSqR * InvN;
    MasterRmsL = FMath::Sqrt(MeanSqL);
    MasterRmsR = FMath::Sqrt(MeanSqR);
    MasterPeakL = FMath::Max(BlockPeakL, MasterPeakL * PeakDecay);
    MasterPeakR = FMath::Max(BlockPeakR, MasterPeakR * PeakDecay);
    MasterLufsPower += LufsCoef * ((MeanSqL + MeanSqR) - MasterLufsPower);
}

void FAudioMixerGraph::PopulateMeters(TourSound::FAudioMetersSnapshot& Out) const
{
    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        Out.Bus[B] = Strips[B].ReadMeter();
    }
    Out.Master.RmsL = MasterRmsL;
    Out.Master.RmsR = MasterRmsR;
    Out.Master.PeakL = MasterPeakL;
    Out.Master.PeakR = MasterPeakR;
    Out.Master.MomentaryLufs = PowerToLufs(MasterLufsPower);
    Out.Master.LimiterGain = LastMasterLimGain;
    Out.Master.bMuted = false;
    Out.Master.bSolo = false;
    Out.LastMudCarveDb = LastMudCarveDb;
    Out.MasterLimiterGain = LastMasterLimGain;
}
}
