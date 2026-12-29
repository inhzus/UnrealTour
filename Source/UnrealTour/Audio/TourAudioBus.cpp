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
    namespace PA = PackAcoustics;
    Rate = FMath::Max(SampleRate, PA::MinSampleRateHz);
    const float Dt = 1.f / Rate;
    FastCoef = 1.f - FMath::Exp(-Dt * 140.f);
    SlowCoef = 1.f - FMath::Exp(-Dt * 26.f);
    DcCoef = 1.f - FMath::Exp(-2.f * UE_PI * PA::DcBlockerHz * Dt);
    RefCoef = 1.f - FMath::Exp(-2.f * UE_PI * PA::OpenAirCutoffHz * Dt);
    ForestAirCoef = 1.f - FMath::Exp(-2.f * UE_PI * PA::ForestCanopyCutoffHz * Dt);
    ValleyAirCoef = 1.f - FMath::Exp(-2.f * UE_PI * PA::ValleyAirDampHz * Dt);
    RefFbLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * PA::FeedbackLpHz * Dt);

    for (int32 K = 0; K < 4; ++K)
    {
        TapL[K]           = FMath::Clamp(FMath::RoundToInt(PA::OpenTapMsL[K]       * 0.001f * Rate), 1, ReflectSize - 2);
        TapR[K]           = FMath::Clamp(FMath::RoundToInt(PA::OpenTapMsR[K]       * 0.001f * Rate), 1, ReflectSize - 2);
        GrandstandTapL[K] = FMath::Clamp(FMath::RoundToInt(PA::GrandstandTapMsL[K] * 0.001f * Rate), 1, ReflectSize - 2);
        GrandstandTapR[K] = FMath::Clamp(FMath::RoundToInt(PA::GrandstandTapMsR[K] * 0.001f * Rate), 1, ReflectSize - 2);
        UnderpassTapL[K]  = FMath::Clamp(FMath::RoundToInt(PA::UnderpassTapMsL[K]  * 0.001f * Rate), 1, ReflectSize - 2);
        UnderpassTapR[K]  = FMath::Clamp(FMath::RoundToInt(PA::UnderpassTapMsR[K]  * 0.001f * Rate), 1, ReflectSize - 2);
        ForestTapL[K]     = FMath::Clamp(FMath::RoundToInt(PA::ForestTapMsL[K]     * 0.001f * Rate), 1, ReflectSize - 2);
        ForestTapR[K]     = FMath::Clamp(FMath::RoundToInt(PA::ForestTapMsR[K]     * 0.001f * Rate), 1, ReflectSize - 2);
        ValleyTapL[K]     = FMath::Clamp(FMath::RoundToInt(PA::ValleyTapMsL[K]     * 0.001f * Rate), 1, ReflectSize - 2);
        ValleyTapR[K]     = FMath::Clamp(FMath::RoundToInt(PA::ValleyTapMsR[K]     * 0.001f * Rate), 1, ReflectSize - 2);
    }

    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        Strips[B].Init(Rate);
    }
    // RivalPowertrain uses stereo-linked ballistic pack limiter (matches Multi-Car Phase 1).
    Strips[static_cast<int32>(TourSound::EAudioBus::RivalPowertrain)].ConfigureLimiter(
        Rate, PA::RivalLimiterAttackMs, PA::RivalLimiterReleaseMs, PA::RivalLimiterThreshold, PA::RivalLimiterHeadroom);

    const PA::FMudCarveProfile DefMud = PA::GetMudCarveProfile(TourSound::EVehicleProfile::GT3_V10);
    EgoLowMidBand.Tune(Rate, DefMud.CenterHz, DefMud.SenseQ);
    RivalMudBandL.Tune(Rate, DefMud.CenterHz, DefMud.CarveQ);
    RivalMudBandR.Tune(Rate, DefMud.CenterHz, DefMud.CarveQ);
    ActiveMudProfile = TourSound::EVehicleProfile::GT3_V10;
    ActiveMudCarveHz = DefMud.CenterHz;
    ActiveMudMaxCutDb = DefMud.MaxCutDb;
    ActiveMudMaxCutK = DefMud.MaxCutK;
    MasterLimiter.Init(Rate, PA::MasterLimiterAttackMs, PA::MasterLimiterReleaseMs, PA::MasterLimiterThreshold, PA::MasterLimiterHeadroom);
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
    ForestLpL = ForestLpR = 0.f;
    ValleyLpL = ValleyLpR = 0.f;
    RefFbLp = 0.f;
    ZoneContourRng.Reset(0x3b81d4a7u);
    ZoneContourLpL = ZoneContourLpR = 0.f;
    ActiveSpatialZone = TourSound::ESpatialZoneKind::Open;
    SpatialWallDistM = 100.f;
    SpatialWallPan = 0.f;
    SpatialWallMaxDistM = TourSound::WallSlapbackMaxDistM;
    SpatialWallReflScale = 1.f;
    SpatialUnderpassBoost = 0.f;
    SpatialHoodAmt = 0.f;
    SpatialFarAmt = 0.f;
    bSpatialHasRivals = false;
    WallSlapSmoothL = WallSlapSmoothR = 0.f;
    WallDelaySamplesSmooth = 288.f;
    GrandstandBlendSmooth = 0.f;
    UnderpassBlendSmooth = 0.f;
    ForestBlendSmooth = 0.f;
    ValleyBlendSmooth = 0.f;
    ZoneFeedbackSmooth = 0.f;
    bReflectDirty = false;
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

    // Audio 1.2: Vehicle-adaptive Mud-Carve anchor (re-tuned ONLY on Ego profile change -> 0 steady-state overhead).
    if (ActiveMudProfile != SmoothedState.Profile)
    {
        const PackAcoustics::FMudCarveProfile MudProf = PackAcoustics::GetMudCarveProfile(SmoothedState.Profile);
        EgoLowMidBand.Reset();
        RivalMudBandL.Reset();
        RivalMudBandR.Reset();
        EgoLowMidBand.Tune(Rate, MudProf.CenterHz, MudProf.SenseQ);
        RivalMudBandL.Tune(Rate, MudProf.CenterHz, MudProf.CarveQ);
        RivalMudBandR.Tune(Rate, MudProf.CenterHz, MudProf.CarveQ);
        ActiveMudProfile = SmoothedState.Profile;
        ActiveMudCarveHz = MudProf.CenterHz;
        ActiveMudMaxCutDb = MudProf.MaxCutDb;
        ActiveMudMaxCutK = MudProf.MaxCutK;
        EgoLowMidEnv = 0.f;
    }

    // Audio 1.1 + 1.2: Capture read-only spatial zone & far-view parameters for AmbienceReverbBus.
    ActiveSpatialZone = SmoothedState.SpatialZone;
    SpatialWallDistM = FMath::IsFinite(SmoothedState.WallDistanceM) ? FMath::Clamp(SmoothedState.WallDistanceM, 0.25f, 100.f) : 100.f;
    SpatialWallPan = FMath::IsFinite(SmoothedState.WallPan) ? FMath::Clamp(SmoothedState.WallPan, -1.f, 1.f) : 0.f;
    SpatialWallMaxDistM = FMath::IsFinite(SmoothedState.WallMaxDistM)
        ? FMath::Clamp(SmoothedState.WallMaxDistM, TourSound::WallSlapbackMaxDistM, 12.0f) : TourSound::WallSlapbackMaxDistM;
    SpatialWallReflScale = FMath::IsFinite(SmoothedState.WallReflScale) ? FMath::Clamp(SmoothedState.WallReflScale, 0.25f, 2.0f) : 1.f;
    SpatialUnderpassBoost = FMath::Clamp(
        FMath::IsFinite(SmoothedState.UnderpassReverbBoost) ? SmoothedState.UnderpassReverbBoost : 0.f,
        0.f, TourSound::UnderpassReverbBoostMax);
    SpatialHoodAmt = Unit(SmoothedState.Hood);
    SpatialFarAmt = Unit(SmoothedState.Far);
    bSpatialHasRivals = (SmoothedState.NumRivals > 0);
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
    //    per-sample ego-driven vehicle-adaptive mud-carve Dynamic EQ (V8=185 Hz, V10=275 Hz, Flat-6=380 Hz, EV=360 Hz).
    FAudioBusStrip& RivalStrip = Bus(EAudioBus::RivalPowertrain);
    RivalStrip.ProcessSubBlock(N, Rate, nullptr);
    {
        namespace PA = PackAcoustics;
        float CarveSumSqL = 0.f, CarveSumSqR = 0.f;
        float CarvePeakL = 0.f, CarvePeakR = 0.f;
        for (int32 I = 0; I < N; ++I)
        {
            const float EgoMid = 0.5f * (EgoStrip.BufL[I] + EgoStrip.BufR[I]);
            const float EgoLowMid = EgoLowMidBand.Tick(EgoMid);
            const float EgoLowMidAbs = FMath::Abs(EgoLowMid);
            const float CarveCoef = (EgoLowMidAbs > EgoLowMidEnv) ? FastCoef : SlowCoef;
            EgoLowMidEnv += CarveCoef * (EgoLowMidAbs - EgoLowMidEnv);
            const float CarveDepth = Unit((EgoLowMidEnv - PA::MudCarveEnvFloor) / PA::MudCarveEnvSpan);
            const float CarveK = ActiveMudMaxCutK * CarveDepth;
            LastMudCarveDb = -ActiveMudMaxCutDb * CarveDepth;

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

    // 4) Audio 1.1 Consolidated Multi-Zone Spatial Track Reflections (AmbienceReverbBus):
    //    Single 4096-sample zero-alloc ring supporting Open track, Armco/Concrete wall directional
    //    slapback, Grandstand covered terrace taps (22-72 ms), and Underpass/Bridge bilateral concrete
    //    tunnel resonance. Exact legacy 4-tap Open parity & exact 0.0 bypass when ReverbSendBuf is silent!
    FAudioBusStrip& AmbStrip = Bus(EAudioBus::AmbienceReverbBus);
    {
        bool bHasReverbInput = false;
        for (int32 I = 0; I < N; ++I)
        {
            if (FMath::Abs(ReverbSendBuf[I]) > 1e-7f) { bHasReverbInput = true; break; }
        }
        if (bHasReverbInput) bReflectDirty = true;

        if (bReflectDirty)
        {
            using TourSound::ESpatialZoneKind;
            namespace PA = PackAcoustics;
            const float SubDt = float(N) / Rate;
            const float ZoneSmooth = 1.f - FMath::Exp(-SubDt * PA::ZoneSmoothRateHz);

            const bool bIsUnderpass = (ActiveSpatialZone == ESpatialZoneKind::UnderpassBridge)
                || (SpatialUnderpassBoost >= 0.14f);
            const bool bIsGrandstand = (!bIsUnderpass && ActiveSpatialZone == ESpatialZoneKind::Grandstand);
            const bool bIsForest     = (!bIsUnderpass && ActiveSpatialZone == ESpatialZoneKind::ForestCorridor);
            const bool bIsConcreteWall = (!bIsUnderpass && ActiveSpatialZone == ESpatialZoneKind::ConcreteWall);
            const bool bIsArmcoWall = (!bIsUnderpass && ActiveSpatialZone == ESpatialZoneKind::ArmcoBarrier);
            const bool bNearWall = (SpatialWallDistM < SpatialWallMaxDistM);

            float TargetWallL = 0.f, TargetWallR = 0.f;
            if (bNearWall || bIsConcreteWall || bIsArmcoWall)
            {
                const float Prox = Unit(1.f - SpatialWallDistM / FMath::Max(SpatialWallMaxDistM, 1.f));
                const float ProxCurve = (SpatialWallMaxDistM > TourSound::WallSlapbackMaxDistM + 0.01f)
                    ? FMath::Pow(Prox, 1.25f) : (Prox * Prox);
                const float BaseWallGain = ProxCurve * 0.52f * SpatialWallReflScale * FMath::Lerp(1.0f, 0.68f, SpatialHoodAmt);
                const float Theta = (SpatialWallPan * 0.78f + 1.f) * 0.25f * UE_PI;
                TargetWallL = BaseWallGain * FMath::Cos(Theta) * 1.41421356f;
                TargetWallR = BaseWallGain * FMath::Sin(Theta) * 1.41421356f;

                const float TargetDelayMs = FMath::Clamp((2.f * SpatialWallDistM / PA::SpeedOfSoundMps) * 1000.f,
                    TourSound::WallSlapbackMinDelayMs, TourSound::WallSlapbackExtendedMaxDelayMs);
                const float TargetDelaySmp = FMath::Clamp(TargetDelayMs * 0.001f * Rate, 48.f, float(ReflectSize - 8));
                WallDelaySamplesSmooth += ZoneSmooth * (TargetDelaySmp - WallDelaySamplesSmooth);
            }

            const float TargetGrandstand = bIsGrandstand ? 1.f : 0.f;
            const float TargetUnderpass  = bIsUnderpass ? 1.f : FMath::Clamp(SpatialUnderpassBoost / FMath::Max(TourSound::UnderpassReverbBoostMax, 0.05f), 0.f, 1.f);
            const float TargetForest     = bIsForest ? 1.f : 0.f;
            // Audio 1.2 Far Track Valley Echo (78-195 ms hillside/bowl air-damped reflection):
            // Engages in Far/TV views (0.0 in Hood & Close Chase -> 0 extra cycles & exact legacy Close/Hood parity!).
            const float TargetValley = (!bIsUnderpass && SpatialFarAmt > 0.05f)
                ? FMath::Clamp(SpatialFarAmt * (0.85f + (bSpatialHasRivals ? 0.15f : 0.f)) * (1.f - 0.95f * SpatialHoodAmt), 0.f, 1.f)
                : 0.f;
            // Strictly 0.0 feedback in Open mode (preserves Close/Hood/Far dry-tail parity!), gentle damped feedback in enclosed/wooded zones.
            const float TargetFeedback = bIsUnderpass ? PA::UnderpassFeedback
                : (bIsGrandstand ? PA::GrandstandFeedback
                : (bIsForest ? PA::ForestFeedback
                : (bIsConcreteWall ? PA::ConcreteFeedback : 0.f)));

            WallSlapSmoothL       += ZoneSmooth * (TargetWallL - WallSlapSmoothL);
            WallSlapSmoothR       += ZoneSmooth * (TargetWallR - WallSlapSmoothR);
            GrandstandBlendSmooth += ZoneSmooth * (TargetGrandstand - GrandstandBlendSmooth);
            UnderpassBlendSmooth  += ZoneSmooth * (TargetUnderpass  - UnderpassBlendSmooth);
            ForestBlendSmooth     += ZoneSmooth * (TargetForest     - ForestBlendSmooth);
            ValleyBlendSmooth     += ZoneSmooth * (TargetValley     - ValleyBlendSmooth);
            ZoneFeedbackSmooth    += ZoneSmooth * (TargetFeedback   - ZoneFeedbackSmooth);

            // Zone-specific air/surface absorption cutoff from PackAcoustics SI constants.
            const float ZoneCutoffHz = bIsUnderpass ? PA::UnderpassCutoffHz
                : (bIsForest ? PA::ForestCanopyCutoffHz
                : (bIsGrandstand ? PA::GrandstandCutoffHz
                : (bIsConcreteWall ? PA::ConcreteCutoffHz
                : (bIsArmcoWall ? PA::ArmcoCutoffHz : PA::OpenAirCutoffHz))));
            const float ActiveRefCoef = (ActiveSpatialZone == ESpatialZoneKind::Open && !bIsUnderpass && !bNearWall)
                ? RefCoef
                : (1.f - FMath::Exp(-2.f * UE_PI * ZoneCutoffHz / Rate));

            const bool bUseWallSlap   = (WallSlapSmoothL > 1e-4f || WallSlapSmoothR > 1e-4f);
            const bool bUseGrandstand = (GrandstandBlendSmooth > 1e-3f);
            const bool bUseUnderpass  = (UnderpassBlendSmooth > 1e-3f);
            const bool bUseForest     = (ForestBlendSmooth > 1e-3f);
            const bool bUseValley     = (ValleyBlendSmooth > 1e-3f);
            const bool bUseFeedback   = (ZoneFeedbackSmooth > 1e-4f);
            const int32 WallTap = FMath::Clamp(FMath::RoundToInt(WallDelaySamplesSmooth), 48, ReflectSize - 2);
            const float GsPanBiasL = 1.f - 0.28f * SpatialWallPan;
            const float GsPanBiasR = 1.f + 0.28f * SpatialWallPan;
            // Subtle non-periodic zone micro-contour (only active when reflective non-Open zone has live audio input).
            const float ContourBlend = bHasReverbInput
                ? FMath::Max3(ForestBlendSmooth * 0.85f, GrandstandBlendSmooth * 0.65f, UnderpassBlendSmooth * 0.75f) * (1.f - 0.55f * SpatialHoodAmt)
                : 0.f;
            const float ContourCutoffHz = bUseUnderpass ? 180.f : (bUseForest ? 1650.f : 620.f);
            const float ContourLpCoef = (ContourBlend > 0.05f) ? (1.f - FMath::Exp(-2.f * UE_PI * ContourCutoffHz / Rate)) : 0.f;

            constexpr int32 Mask = ReflectSize - 1;
            float BlockEnergy = 0.f;
            for (int32 I = 0; I < N; ++I)
            {
                float InSample = ReverbSendBuf[I];
                if (bUseFeedback)
                {
                    const float FbTap = 0.5f * (Reflect[(ReflectCursor - UnderpassTapL[3]) & Mask]
                                              + Reflect[(ReflectCursor - UnderpassTapR[3]) & Mask]);
                    RefFbLp += RefFbLpCoef * (FbTap - RefFbLp);
                    InSample = FastTanh(InSample + RefFbLp * ZoneFeedbackSmooth);
                }
                Reflect[ReflectCursor] = InSample;

                // Base open-track 4-tap early reflections (exact legacy weights for Open mode).
                float WetL = 0.13f * Reflect[(ReflectCursor - TapL[0]) & Mask]
                           + 0.10f * Reflect[(ReflectCursor - TapL[1]) & Mask]
                           + 0.07f * Reflect[(ReflectCursor - TapL[2]) & Mask]
                           + 0.05f * Reflect[(ReflectCursor - TapL[3]) & Mask];
                float WetR = 0.12f * Reflect[(ReflectCursor - TapR[0]) & Mask]
                           + 0.10f * Reflect[(ReflectCursor - TapR[1]) & Mask]
                           + 0.07f * Reflect[(ReflectCursor - TapR[2]) & Mask]
                           + 0.05f * Reflect[(ReflectCursor - TapR[3]) & Mask];

                // Directional Armco / Concrete barrier slapback tap.
                if (bUseWallSlap)
                {
                    const float Slap = Reflect[(ReflectCursor - WallTap) & Mask];
                    WetL += Slap * WallSlapSmoothL;
                    WetR += Slap * WallSlapSmoothR;
                }

                // Broad Grandstand canopy & spectator terrace multi-tap reflection (22-72 ms).
                if (bUseGrandstand)
                {
                    const float GsL = (0.20f * Reflect[(ReflectCursor - GrandstandTapL[0]) & Mask]
                                     + 0.16f * Reflect[(ReflectCursor - GrandstandTapL[1]) & Mask]
                                     + 0.12f * Reflect[(ReflectCursor - GrandstandTapL[2]) & Mask]
                                     + 0.09f * Reflect[(ReflectCursor - GrandstandTapL[3]) & Mask]) * GsPanBiasL;
                    const float GsR = (0.20f * Reflect[(ReflectCursor - GrandstandTapR[0]) & Mask]
                                     + 0.16f * Reflect[(ReflectCursor - GrandstandTapR[1]) & Mask]
                                     + 0.12f * Reflect[(ReflectCursor - GrandstandTapR[2]) & Mask]
                                     + 0.09f * Reflect[(ReflectCursor - GrandstandTapR[3]) & Mask]) * GsPanBiasR;
                    WetL += GsL * GrandstandBlendSmooth;
                    WetR += GsR * GrandstandBlendSmooth;
                }

                // Bilateral Concrete Underpass / Bridge dense early reflections (7.8-42.8 ms).
                if (bUseUnderpass)
                {
                    const float UpL = 0.28f * Reflect[(ReflectCursor - UnderpassTapL[0]) & Mask]
                                    + 0.22f * Reflect[(ReflectCursor - UnderpassTapL[1]) & Mask]
                                    + 0.16f * Reflect[(ReflectCursor - UnderpassTapL[2]) & Mask]
                                    + 0.13f * Reflect[(ReflectCursor - UnderpassTapL[3]) & Mask];
                    const float UpR = 0.28f * Reflect[(ReflectCursor - UnderpassTapR[0]) & Mask]
                                    + 0.22f * Reflect[(ReflectCursor - UnderpassTapR[1]) & Mask]
                                    + 0.16f * Reflect[(ReflectCursor - UnderpassTapR[2]) & Mask]
                                    + 0.13f * Reflect[(ReflectCursor - UnderpassTapR[3]) & Mask];
                    WetL += UpL * UnderpassBlendSmooth;
                    WetR += UpR * UnderpassBlendSmooth;
                }

                // Audio 1.3 ForestCorridor diffuse foliage scatter (46-110 ms, >2.8 kHz canopy HF absorption).
                float OutL = 0.f, OutR = 0.f;
                if (bUseForest)
                {
                    const float ForRawL = PA::ForestTapWeightsL[0] * Reflect[(ReflectCursor - ForestTapL[0]) & Mask]
                                        + PA::ForestTapWeightsL[1] * Reflect[(ReflectCursor - ForestTapL[1]) & Mask]
                                        + PA::ForestTapWeightsL[2] * Reflect[(ReflectCursor - ForestTapL[2]) & Mask]
                                        + PA::ForestTapWeightsL[3] * Reflect[(ReflectCursor - ForestTapL[3]) & Mask];
                    const float ForRawR = PA::ForestTapWeightsR[0] * Reflect[(ReflectCursor - ForestTapR[0]) & Mask]
                                        + PA::ForestTapWeightsR[1] * Reflect[(ReflectCursor - ForestTapR[1]) & Mask]
                                        + PA::ForestTapWeightsR[2] * Reflect[(ReflectCursor - ForestTapR[2]) & Mask]
                                        + PA::ForestTapWeightsR[3] * Reflect[(ReflectCursor - ForestTapR[3]) & Mask];
                    ForestLpL += ForestAirCoef * (ForRawL - ForestLpL);
                    ForestLpR += ForestAirCoef * (ForRawR - ForestLpR);
                    OutL += ForestLpL * ForestBlendSmooth;
                    OutR += ForestLpR * ForestBlendSmooth;
                }

                // Audio 1.2 Far Track Valley / Hillside Echo (78-195 ms, 1450 Hz air-damped long tail, stereo-decorrelated).
                if (bUseValley)
                {
                    const float ValRawL = PA::ValleyTapWeightsL[0] * Reflect[(ReflectCursor - ValleyTapL[0]) & Mask]
                                        + PA::ValleyTapWeightsL[1] * Reflect[(ReflectCursor - ValleyTapL[1]) & Mask]
                                        + PA::ValleyTapWeightsL[2] * Reflect[(ReflectCursor - ValleyTapL[2]) & Mask]
                                        + PA::ValleyTapWeightsL[3] * Reflect[(ReflectCursor - ValleyTapL[3]) & Mask];
                    const float ValRawR = PA::ValleyTapWeightsR[0] * Reflect[(ReflectCursor - ValleyTapR[0]) & Mask]
                                        + PA::ValleyTapWeightsR[1] * Reflect[(ReflectCursor - ValleyTapR[1]) & Mask]
                                        + PA::ValleyTapWeightsR[2] * Reflect[(ReflectCursor - ValleyTapR[2]) & Mask]
                                        + PA::ValleyTapWeightsR[3] * Reflect[(ReflectCursor - ValleyTapR[3]) & Mask];
                    ValleyLpL += ValleyAirCoef * (ValRawL - ValleyLpL);
                    ValleyLpR += ValleyAirCoef * (ValRawR - ValleyLpR);
                    OutL += ValleyLpL * ValleyBlendSmooth;
                    OutR += ValleyLpR * ValleyBlendSmooth;
                }

                if (ContourBlend > 0.05f)
                {
                    ZoneContourLpL += ContourLpCoef * (ZoneContourRng.NextSigned() - ZoneContourLpL);
                    ZoneContourLpR += ContourLpCoef * (ZoneContourRng.NextSigned() - ZoneContourLpR);
                    const float CG = PA::ZoneAmbientFloorGain * ContourBlend;
                    OutL += ZoneContourLpL * CG;
                    OutR += ZoneContourLpR * CG;
                }

                ReflectCursor = (ReflectCursor + 1) & Mask;
                RefLpL += ActiveRefCoef * (WetL - RefLpL);
                RefLpR += ActiveRefCoef * (WetR - RefLpR);
                OutL += RefLpL;
                OutR += RefLpR;
                AmbStrip.BufL[I] += OutL;
                AmbStrip.BufR[I] += OutR;
                BlockEnergy += FMath::Abs(OutL) + FMath::Abs(OutR);
            }

            if (!bHasReverbInput && BlockEnergy < 1e-6f && FMath::Abs(RefFbLp) < 1e-6f
                && FMath::Abs(ForestLpL) < 1e-6f && FMath::Abs(ForestLpR) < 1e-6f
                && FMath::Abs(ValleyLpL) < 1e-6f && FMath::Abs(ValleyLpR) < 1e-6f)
            {
                bReflectDirty = false;
                RefLpL = RefLpR = ForestLpL = ForestLpR = ValleyLpL = ValleyLpR = RefFbLp = 0.f;
                ZoneContourLpL = ZoneContourLpR = 0.f;
            }
        }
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
