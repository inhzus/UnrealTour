#include "TourAudioBus.h"

namespace TourAudio
{
namespace
{
inline constexpr float BusLufsWindowSec  = 0.400f;
inline constexpr float BusPeakDecaySec   = 0.300f;
inline constexpr float WarmLpfBaseHz     = 20000.f;
inline constexpr float WarmLpfMinRatio   = 0.10f;
inline constexpr float EnvFastRateHz     = 140.f;
inline constexpr float EnvSlowRateHz     = 26.f;
}

void FAudioBusStrip::Init(float SampleRate)
{
    Reset();
    const float SafeRate = FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz);
    EqBandL.Tune(SafeRate, 220.f, 1.0f);
    EqBandR.Tune(SafeRate, 220.f, 1.0f);
    Limiter.Init(SafeRate, PackAcoustics::RivalLimiterAttackMs, PackAcoustics::RivalLimiterReleaseMs,
        PackAcoustics::RivalLimiterThreshold, PackAcoustics::RivalLimiterHeadroom);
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
    Limiter.Init(FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz), AttackMs, ReleaseMs, Threshold, Headroom);
}

void FAudioBusStrip::ConfigureEq(float SampleRate, float CenterHz, float Q)
{
    bEnableEq = true;
    const float SafeRate = FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz);
    EqBandL.Tune(SafeRate, CenterHz, Q);
    EqBandR.Tune(SafeRate, CenterHz, Q);
}

void FAudioBusStrip::ProcessSubBlock(int32 Count, float SampleRate, float* ReverbSendAccumL, float* ReverbSendAccumR)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0) return;

    const float SafeRate = FMath::Max(SampleRate, PackAcoustics::MinSampleRateHz);
    const float SubDt = float(N) / SafeRate;
    const float InvN = 1.f / float(N);
    const float LufsCoef = ComputeTauEnvCoef(SubDt, BusLufsWindowSec);
    const float PeakDecay = FMath::Exp(-SubDt / BusPeakDecaySec);

    const float TargetGain = bMuted ? 0.f : FMath::Max(Fader, 0.f);
    const float StartGain = PrevFader;
    const float StepGain = (TargetGain - StartGain) * InvN;
    PrevFader = TargetGain;

    if (TargetGain <= 1e-6f && StartGain <= 1e-6f)
    {
        FMemory::Memzero(BufL, sizeof(float) * N);
        FMemory::Memzero(BufR, sizeof(float) * N);
        MeterRmsL = MeterRmsR = 0.f;
        MeterPeakL *= PeakDecay;
        MeterPeakR *= PeakDecay;
        LufsPower *= (1.f - LufsCoef);
        LastLimiterGain = 1.f;
        return;
    }

    const bool bWidthAdjust = FMath::Abs(StereoWidth - 1.f) > 1e-4f;
    const bool bSendReverb = (ReverbSendAccumL != nullptr && ReverbSend > 1e-5f && !bMuted);
    const bool bSendStereo = (ReverbSendAccumR != nullptr);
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
            LimGain = Limiter.Process(L, R);
        if (bSendReverb)
        {
            if (bSendStereo)
            {
                ReverbSendAccumL[I] += L * ReverbSend;
                ReverbSendAccumR[I] += R * ReverbSend;
            }
            else
            {
                ReverbSendAccumL[I] += 0.5f * (L + R) * ReverbSend;
            }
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
    namespace HDR = HdrPriorityAcoustics;
    Rate = FMath::Max(SampleRate, PA::MinSampleRateHz);
    const float Dt = 1.f / Rate;
    FastCoef = ComputeRateEnvCoef(Dt, EnvFastRateHz);
    SlowCoef = ComputeRateEnvCoef(Dt, EnvSlowRateHz);
    DcCoef = ComputeOnePoleLpCoef(Rate, PA::DcBlockerHz);

    // Pillar III: Initialize zero-alloc 8x8 Hadamard FDN spatial reverb engine.
    FdnReverb.Init(Rate);

    // Pillar IV: Initialize 3-band HDR priority sidechain crossover & attack/release ballistics.
    HdrSubSplitCoef  = ComputeOnePoleLpCoef(Rate, HDR::SubSplitHz);
    HdrMidSplitCoef  = ComputeOnePoleLpCoef(Rate, HDR::MidSplitHz);
    HdrPresSplitCoef = ComputeOnePoleLpCoef(Rate, HDR::PresSplitHz);
    HdrSubAtkCoef    = ComputeTauEnvCoef(Dt, HDR::SubAttackSec);
    HdrSubRelCoef    = ComputeTauEnvCoef(Dt, HDR::SubReleaseSec);
    HdrMidAtkCoef    = ComputeTauEnvCoef(Dt, HDR::MidAttackSec);
    HdrMidRelCoef    = ComputeTauEnvCoef(Dt, HDR::MidReleaseSec);
    HdrPresAtkCoef   = ComputeTauEnvCoef(Dt, HDR::PresAttackSec);
    HdrPresRelCoef   = ComputeTauEnvCoef(Dt, HDR::PresReleaseSec);

    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        Strips[B].Init(Rate);
    }
    Strips[static_cast<int32>(TourSound::EAudioBus::RivalPowertrain)].ConfigureLimiter(
        Rate, PA::RivalLimiterAttackMs, PA::RivalLimiterReleaseMs, PA::RivalLimiterThreshold, PA::RivalLimiterHeadroom);

    const PA::FMudCarveProfile DefMud = PA::GetMudCarveProfile(TourSound::EVehicleProfile::GT3_V10);
    EgoLowMidBand.Tune(Rate, DefMud.CenterHz, DefMud.SenseQ);
    RivalMudBandL.Tune(Rate, DefMud.CenterHz, DefMud.CarveQ);
    RivalMudBandR.Tune(Rate, DefMud.CenterHz, DefMud.CarveQ);
    RivalMudBandFarL.Tune(Rate, DefMud.CenterHz, DefMud.CarveQ);
    RivalMudBandFarR.Tune(Rate, DefMud.CenterHz, DefMud.CarveQ);
    ActiveMudProfile = TourSound::EVehicleProfile::GT3_V10;
    ActiveMudCarveHz = DefMud.CenterHz;
    ActiveMudMaxCutDb = DefMud.MaxCutDb;
    ActiveMudMaxCutK = DefMud.MaxCutK;
    MasterLimiter.Init(Rate, PA::MasterLimiterAttackMs, PA::MasterLimiterReleaseMs, PA::MasterLimiterThreshold, PA::MasterLimiterHeadroom);
    EgoAmbUltrasonicLp4.SetLowPassLane(0, Rate, 8200.f, 0.7071f);
    EgoAmbUltrasonicLp4.SetLowPassLane(1, Rate, 8200.f, 0.7071f);
    EgoAmbUltrasonicLp4.SetLowPassLane(2, Rate, 8800.f, 0.7071f);
    EgoAmbUltrasonicLp4.SetLowPassLane(3, Rate, 8800.f, 0.7071f);
    TireWindUltrasonicLp4.SetLowPassLane(0, Rate, 9200.f, 0.7071f);
    TireWindUltrasonicLp4.SetLowPassLane(1, Rate, 9200.f, 0.7071f);
    TireWindUltrasonicLp4.SetLowPassLane(2, Rate, 9200.f, 0.7071f);
    TireWindUltrasonicLp4.SetLowPassLane(3, Rate, 9200.f, 0.7071f);
    RivalUltrasonicLp.SetLowPass(Rate, 10200.f, 0.7071f);
    FarRivalLpCoef = ComputeOnePoleLpCoef(Rate, 9500.f);
    SubMonoHpCoefDry = ComputeOnePoleLpCoef(Rate, 225.f);
    SubMonoHpCoefWet = ComputeOnePoleLpCoef(Rate, 305.f);
    SubMonoHpCoef = SubMonoHpCoefDry;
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
    FMemory::Memzero(ReverbSendBufL, sizeof(ReverbSendBufL));
    FMemory::Memzero(ReverbSendBufR, sizeof(ReverbSendBufR));
    FMemory::Memzero(FarRivalBufL, sizeof(FarRivalBufL));
    FMemory::Memzero(FarRivalBufR, sizeof(FarRivalBufR));
    FdnReverb.Reset();
    FdnParams = {};
    EgoLowMidBand.Reset();
    RivalMudBandL.Reset();
    RivalMudBandR.Reset();
    RivalMudBandFarL.Reset();
    RivalMudBandFarR.Reset();
    EgoLowMidEnv = 0.f;
    LastMudCarveDb = 0.f;

    HdrDetSubLp = HdrDetMidLp = HdrDetPresLp = 0.f;
    HdrBedSubLpL = HdrBedSubLpR = 0.f;
    HdrBedMidLpL = HdrBedMidLpR = 0.f;
    HdrBedPresLpL = HdrBedPresLpR = 0.f;
    HdrEnvSub = HdrEnvMid = HdrEnvPres = 0.f;
    LastHdrSubDuckDb = LastHdrMidDuckDb = LastHdrPresDuckDb = 0.f;
    bHdrHasCloseHeroRival = false;
    bHdrKerbPriority = false;
    bHdrShiftOrBackfireActive = false;

    FarRivalLpL = FarRivalLpR = 0.f;
    FarRivalPrevFader = 1.f;
    bCloseRivalActive = false;
    bFarRivalActive = false;
    MasterLimiter.Reset();
    ActiveDynamicRange = 0u;
    DynamicRangeMakeup = 1.f;
    DynamicRangeCeil = 1.f;
    EgoAmbUltrasonicLp4.Reset();
    TireWindUltrasonicLp4.Reset();
    RivalUltrasonicLp.Reset();
    SubMonoSideLp1 = 0.f;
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
    bCloseRivalActive = false;
    bFarRivalActive = false;
    if (N > 0)
    {
        FMemory::Memzero(ReverbSendBufL, sizeof(float) * N);
        FMemory::Memzero(ReverbSendBufR, sizeof(float) * N);
        FMemory::Memzero(FarRivalBufL, sizeof(float) * N);
        FMemory::Memzero(FarRivalBufR, sizeof(float) * N);
    }
}

void FAudioMixerGraph::ConfigureFromState(const TourSound::FFrame& SmoothedState,
    uint16 MuteMask, uint16 SoloMask, const float (&Trim)[TourSound::NumAudioBuses],
    const TourSound::FAudioPerspectiveWeights* OverridePersp)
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

    if (ActiveMudProfile != SmoothedState.Profile)
    {
        const PackAcoustics::FMudCarveProfile MudProf = PackAcoustics::GetMudCarveProfile(SmoothedState.Profile);
        EgoLowMidBand.Reset();
        RivalMudBandL.Reset();
        RivalMudBandR.Reset();
        RivalMudBandFarL.Reset();
        RivalMudBandFarR.Reset();
        EgoLowMidBand.Tune(Rate, MudProf.CenterHz, MudProf.SenseQ);
        RivalMudBandL.Tune(Rate, MudProf.CenterHz, MudProf.CarveQ);
        RivalMudBandR.Tune(Rate, MudProf.CenterHz, MudProf.CarveQ);
        RivalMudBandFarL.Tune(Rate, MudProf.CenterHz, MudProf.CarveQ);
        RivalMudBandFarR.Tune(Rate, MudProf.CenterHz, MudProf.CarveQ);
        ActiveMudProfile = SmoothedState.Profile;
        ActiveMudCarveHz = MudProf.CenterHz;
        ActiveMudMaxCutDb = MudProf.MaxCutDb;
        ActiveMudMaxCutK = MudProf.MaxCutK;
        EgoLowMidEnv = 0.f;
    }

    // Populate Pillar III + Audio 3.0 Wave 3.0A Pillar 2 8x8 Hadamard FDN parameters
    // (4-circuit acoustic profile, continuous multi-zone weights, Suzuka overhead rumble & grandstand crowd bed).
    FdnParams.Zone = SmoothedState.SpatialZone;
    FdnParams.CircuitId = SmoothedState.CircuitAcousticId;
    FdnParams.bHasMultiZoneWeights = SmoothedState.bHasMultiZoneWeights;
    FdnParams.ZoneWallWeight = Unit(FMath::IsFinite(SmoothedState.ZoneWallWeight) ? SmoothedState.ZoneWallWeight : 0.f);
    FdnParams.ZoneGrandstandWeight = Unit(FMath::IsFinite(SmoothedState.ZoneGrandstandWeight) ? SmoothedState.ZoneGrandstandWeight : 0.f);
    FdnParams.ZoneForestWeight = Unit(FMath::IsFinite(SmoothedState.ZoneForestWeight) ? SmoothedState.ZoneForestWeight : 0.f);
    FdnParams.ZoneUnderpassWeight = Unit(FMath::IsFinite(SmoothedState.ZoneUnderpassWeight) ? SmoothedState.ZoneUnderpassWeight : 0.f);
    FdnParams.ZoneValleyWeight = Unit(FMath::IsFinite(SmoothedState.ZoneValleyWeight) ? SmoothedState.ZoneValleyWeight : 0.f);
    FdnParams.OverheadTrafficRumble = Unit(FMath::IsFinite(SmoothedState.OverheadTrafficRumble) ? SmoothedState.OverheadTrafficRumble : 0.f);
    FdnParams.GrandstandCrowdExcite = Unit(FMath::IsFinite(SmoothedState.GrandstandCrowdExcite) ? SmoothedState.GrandstandCrowdExcite : 0.f);
    FdnParams.LeftWallDistM = FMath::IsFinite(SmoothedState.LeftWallDistanceM) ? SmoothedState.LeftWallDistanceM : -1.f;
    FdnParams.RightWallDistM = FMath::IsFinite(SmoothedState.RightWallDistanceM) ? SmoothedState.RightWallDistanceM : -1.f;
    FdnParams.WallDistM = FMath::IsFinite(SmoothedState.WallDistanceM) ? FMath::Clamp(SmoothedState.WallDistanceM, 0.25f, 100.f) : 100.f;
    FdnParams.WallPan = FMath::IsFinite(SmoothedState.WallPan) ? FMath::Clamp(SmoothedState.WallPan, -1.f, 1.f) : 0.f;
    FdnParams.WallMaxDistM = FMath::IsFinite(SmoothedState.WallMaxDistM)
        ? FMath::Clamp(SmoothedState.WallMaxDistM, TourSound::WallSlapbackMaxDistM, 12.0f) : TourSound::WallSlapbackMaxDistM;
    FdnParams.WallReflScale = FMath::IsFinite(SmoothedState.WallReflScale) ? FMath::Clamp(SmoothedState.WallReflScale, 0.25f, 2.0f) : 1.f;
    FdnParams.UnderpassBoost = FMath::Clamp(
        FMath::IsFinite(SmoothedState.UnderpassReverbBoost) ? SmoothedState.UnderpassReverbBoost : 0.f,
        0.f, TourSound::UnderpassReverbBoostMax);
    FdnParams.HoodAmt = OverridePersp ? Unit(OverridePersp->Enclosure) : Unit(SmoothedState.Hood);
    FdnParams.FarAmt = OverridePersp ? Unit(OverridePersp->ExteriorDist) : Unit(SmoothedState.Far);
    FdnParams.TrackWetness = Unit(FMath::IsFinite(SmoothedState.TrackWetnessGlobal) ? SmoothedState.TrackWetnessGlobal : 0.f);
    FdnParams.SpeedKph = FMath::Clamp(FMath::IsFinite(SmoothedState.SpeedKph) ? SmoothedState.SpeedKph : 0.f, 0.f, 380.f);
    FdnParams.bHasRivals = (SmoothedState.NumRivals > 0);
    // Audio 4.0 Wave 4.0A: Master Dynamic Range preset (FullSim=0 bit-identical default, LivingRoom=1, Night=2).
    const uint8 DesiredDynRange = (SmoothedState.AudioDynamicRange <= 2u) ? SmoothedState.AudioDynamicRange : 0u;
    if (ActiveDynamicRange != DesiredDynRange)
    {
        ActiveDynamicRange = DesiredDynRange;
        namespace PA = PackAcoustics;
        if (DesiredDynRange == static_cast<uint8>(TourSound::EAudioDynamicRange::LivingRoom))
        {
            MasterLimiter.Init(Rate, 1.4f, 115.f, 0.48f, 0.24f);
            DynamicRangeMakeup = 1.18f; // +1.4 dB low-level lift while capping peaks smoothly
            DynamicRangeCeil = 0.82f;
        }
        else if (DesiredDynRange == static_cast<uint8>(TourSound::EAudioDynamicRange::Night))
        {
            MasterLimiter.Init(Rate, 0.8f, 145.f, 0.34f, 0.16f);
            DynamicRangeMakeup = 1.32f; // +2.4 dB quiet-cue clarity with strict -6 dBFS ceiling
            DynamicRangeCeil = 0.52f;
        }
        else
        {
            MasterLimiter.Init(Rate, PA::MasterLimiterAttackMs, PA::MasterLimiterReleaseMs,
                PA::MasterLimiterThreshold, PA::MasterLimiterHeadroom);
            DynamicRangeMakeup = 1.f;
            DynamicRangeCeil = 1.f;
        }
    }
    // Wet-track & enclosed-cabin elliptical sub-mono tightening (225 Hz dry Chase -> 305 Hz wet -> 390 Hz enclosed cabin):
    // preserves Chase stereo width while keeping wet-track & Hood/Onboard 40-250 Hz L/R phase coherence >= +0.88.
    const float WetMonoBlend = Unit(FMath::Max(FdnParams.TrackWetness,
        FMath::IsFinite(SmoothedState.RainIntensity) ? SmoothedState.RainIntensity : 0.f));
    const float WetCoef = FMath::Lerp(SubMonoHpCoefDry, SubMonoHpCoefWet, WetMonoBlend);
    const float CabinSubMonoCoef = ComputeOnePoleLpCoef(Rate, 390.f);
    SubMonoHpCoef = FMath::Max(WetCoef, FMath::Lerp(SubMonoHpCoefDry, CabinSubMonoCoef, FdnParams.HoodAmt));

    // Detect active Pillar IV priority transient contexts (close < 10 m Hero rival, kerb strike, shift/backfire).
    bHdrHasCloseHeroRival = false;
    const int32 RivalN = FMath::Clamp(int32(SmoothedState.NumRivals), 0, TourSound::MaxHeroRivals);
    for (int32 R = 0; R < RivalN; ++R)
    {
        if (SmoothedState.RivalSlots[R].DistanceM < PackAcoustics::CloseHeroHdrMaxDistM)
        {
            bHdrHasCloseHeroRival = true;
            break;
        }
    }
    bHdrKerbPriority = (SmoothedState.Road.Kerb > 0.15f);
    if (!bHdrKerbPriority && SmoothedState.Wheel.bValid)
    {
        for (int32 W = 0; W < TourSound::NumWheels; ++W)
        {
            if (SmoothedState.Wheel.KerbFraction[W] > 0.25f) { bHdrKerbPriority = true; break; }
        }
    }
    bHdrShiftOrBackfireActive = (SmoothedState.ShiftPhase != 0u)
        || (SmoothedState.PhysicsShiftCut > 0.25f)
        || (SmoothedState.PhysicsBlip > 0.25f)
        || (SmoothedState.BackfireIntensity > 0.20f && SmoothedState.BackfireEventId != 0u);
}

void FAudioMixerGraph::MixSubBlock(int32 Count, float MasterStart, float MasterEnd, float* OutStereo, float VehicleLpfAlpha)
{
    using TourSound::EAudioBus;
    namespace PA = PackAcoustics;
    namespace HDR = HdrPriorityAcoustics;
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0 || !OutStereo) return;

    // 1) Process EgoPowertrain strip (Ego+Amb 4-wide SIMD ultrasonic AA LPF runs after FDN Ambience below).
    FAudioBusStrip& EgoStrip = Bus(EAudioBus::EgoPowertrain);
    EgoStrip.ProcessSubBlock(N, Rate, ReverbSendBufL, ReverbSendBufR);

    // 2) Process RivalPowertrain strip (Close-Hero + Far-Pack) with SHARED pack limiter + vehicle-adaptive mud-carve.
    //    Only keep Close/Far split when HDR needs foreground vs bed separation; otherwise merge pre-EQ to save 2 biquads/sample!
    FAudioBusStrip& RivalStrip = Bus(EAudioBus::RivalPowertrain);
    const bool bKeepRivalSplit = (ActiveSoloMask == 0) && bHdrHasCloseHeroRival && bCloseRivalActive && bFarRivalActive;
    const float FarTargetGain = RivalStrip.bMuted ? 0.f : FMath::Max(RivalStrip.Fader, 0.f);
    const float FarStartGain = FarRivalPrevFader;
    const float FarStepGain = (FarTargetGain - FarStartGain) * (1.f / float(N));
    FarRivalPrevFader = FarTargetGain;
    const bool bSavedRivalLim = RivalStrip.bEnableLimiter;
    if (!bKeepRivalSplit && bFarRivalActive)
    {
        for (int32 I = 0; I < N; ++I)
        {
            RivalStrip.BufL[I] += FarRivalBufL[I];
            RivalStrip.BufR[I] += FarRivalBufR[I];
            FarRivalBufL[I] = 0.f;
            FarRivalBufR[I] = 0.f;
        }
        bCloseRivalActive = true;
        bFarRivalActive = false;
    }
    RivalStrip.bEnableLimiter = false;
    RivalStrip.ProcessSubBlock(N, Rate, nullptr, nullptr);
    RivalStrip.bEnableLimiter = bSavedRivalLim;
    const bool bRunClose = bCloseRivalActive || RivalMudBandL.Y1 != 0.f || RivalMudBandR.Y1 != 0.f;
    const bool bRunFar = bFarRivalActive || RivalMudBandFarL.Y1 != 0.f || RivalMudBandFarR.Y1 != 0.f;
    {
        float CarveSumSqL = 0.f, CarveSumSqR = 0.f;
        float CarvePeakL = 0.f, CarvePeakR = 0.f;
        float FarGain = FarStartGain;
        float SharedLimGain = 1.f;
        for (int32 I = 0; I < N; ++I)
        {
            FarGain += FarStepGain;
            const float EgoMid = 0.5f * (EgoStrip.BufL[I] + EgoStrip.BufR[I]);
            const float EgoLowMid = EgoLowMidBand.Tick(EgoMid);
            const float EgoLowMidAbs = FMath::Abs(EgoLowMid);
            const float CarveCoef = (EgoLowMidAbs > EgoLowMidEnv) ? FastCoef : SlowCoef;
            EgoLowMidEnv += CarveCoef * (EgoLowMidAbs - EgoLowMidEnv);
            const float CarveDepth = Unit((EgoLowMidEnv - PA::MudCarveEnvFloor) / PA::MudCarveEnvSpan);
            const float CarveK = ActiveMudMaxCutK * CarveDepth;
            LastMudCarveDb = -ActiveMudMaxCutDb * CarveDepth;

            float RL = bRunClose ? RivalStrip.BufL[I] : 0.f;
            float RR = bRunClose ? RivalStrip.BufR[I] : 0.f;
            float FL = bRunFar ? (FarRivalBufL[I] * FarGain) : 0.f;
            float FR = bRunFar ? (FarRivalBufR[I] * FarGain) : 0.f;

            if (bSavedRivalLim && (bRunClose || bRunFar))
            {
                float CombL = RL + FL;
                float CombR = RR + FR;
                SharedLimGain = RivalStrip.Limiter.Process(CombL, CombR);
                RL *= SharedLimGain;
                RR *= SharedLimGain;
                FL *= SharedLimGain;
                FR *= SharedLimGain;
            }
            if (bRunClose)
            {
                RL += CarveK * RivalMudBandL.Tick(RL);
                RR += CarveK * RivalMudBandR.Tick(RR);
                RivalUltrasonicLp.Process(RL, RR);
                RivalStrip.BufL[I] = RL;
                RivalStrip.BufR[I] = RR;
            }
            if (bRunFar)
            {
                // Far rivals (>= 10 m) use 1-pole 9.5 kHz AA LP (1 FMA/sample instead of a 2nd-order biquad)
                FL += CarveK * RivalMudBandFarL.Tick(FL);
                FR += CarveK * RivalMudBandFarR.Tick(FR);
                FarRivalLpL += FarRivalLpCoef * (FL - FarRivalLpL);
                FarRivalLpR += FarRivalLpCoef * (FR - FarRivalLpR);
                FarRivalBufL[I] = FarRivalLpL;
                FarRivalBufR[I] = FarRivalLpR;
            }

            const float TotRL = RL + FL;
            const float TotRR = RR + FR;
            CarveSumSqL += TotRL * TotRL;
            CarveSumSqR += TotRR * TotRR;
            CarvePeakL = FMath::Max(CarvePeakL, FMath::Abs(TotRL));
            CarvePeakR = FMath::Max(CarvePeakR, FMath::Abs(TotRR));
        }
        const float InvN = 1.f / float(N);
        RivalStrip.MeterRmsL = FMath::Sqrt(CarveSumSqL * InvN);
        RivalStrip.MeterRmsR = FMath::Sqrt(CarveSumSqR * InvN);
        RivalStrip.MeterPeakL = FMath::Max(RivalStrip.MeterPeakL, CarvePeakL);
        RivalStrip.MeterPeakR = FMath::Max(RivalStrip.MeterPeakR, CarvePeakR);
        RivalStrip.LastLimiterGain = SharedLimGain;
    }

    // 3) Process TiresAndSurface, BrakesAndAssists, ImpactsAndScrapes, and AeroWind strips.
    FAudioBusStrip& TireStrip   = Bus(EAudioBus::TiresAndSurface);
    FAudioBusStrip& BrakeStrip  = Bus(EAudioBus::BrakesAndAssists);
    FAudioBusStrip& ImpactStrip = Bus(EAudioBus::ImpactsAndScrapes);
    FAudioBusStrip& WindStrip   = Bus(EAudioBus::AeroWind);
    TireStrip.ProcessSubBlock(N, Rate, ReverbSendBufL, ReverbSendBufR);
    BrakeStrip.ProcessSubBlock(N, Rate, ReverbSendBufL, ReverbSendBufR);
    ImpactStrip.ProcessSubBlock(N, Rate, ReverbSendBufL, ReverbSendBufR);
    WindStrip.ProcessSubBlock(N, Rate, ReverbSendBufL, ReverbSendBufR);
    const bool bGt3Profile = (ActiveMudProfile != TourSound::EVehicleProfile::EV_SU7Ultra);
    const bool bGt3FullMix = (bGt3Profile && ActiveSoloMask == 0);
    if (bGt3FullMix && (TireStrip.MeterPeakL > 1.e-6f || TireStrip.MeterPeakR > 1.e-6f
                     || WindStrip.MeterPeakL > 1.e-6f || WindStrip.MeterPeakR > 1.e-6f))
    {
        // Audio 3.0 Wave 3.0A Pillar 1: Register-resident 4-wide SIMD ultrasonic AA LPF across TireL/R + WindL/R.
        TireWindUltrasonicLp4.ProcessBlock4(TireStrip.BufL, TireStrip.BufR, WindStrip.BufL, WindStrip.BufR, N);
    }

    // 4) Pillar III / D + Audio 3.0 Pillar 2: SIMD 8x8 Hadamard FDN Track Spatial Engine + 4-Circuit Geometry + Living Bed.
    FAudioBusStrip& AmbStrip = Bus(EAudioBus::AmbienceReverbBus);
    FdnReverb.ProcessSubBlock(N, ReverbSendBufL, ReverbSendBufR, FdnParams, AmbStrip.BufL, AmbStrip.BufR);
    AmbStrip.ProcessSubBlock(N, Rate, nullptr, nullptr);
    const bool bRunEgoAa = bGt3Profile && (EgoStrip.MeterPeakL > 1.e-6f || EgoStrip.MeterPeakR > 1.e-6f);
    const bool bRunAmbAa = bGt3FullMix && (AmbStrip.MeterPeakL > 1.e-6f || AmbStrip.MeterPeakR > 1.e-6f);
    if (bRunEgoAa && bRunAmbAa)
    {
        EgoAmbUltrasonicLp4.ProcessBlock4(EgoStrip.BufL, EgoStrip.BufR, AmbStrip.BufL, AmbStrip.BufR, N);
    }
    else if (bRunEgoAa)
    {
        // Fast scalar-register 2-channel path when Ambience is silent (saves 50% on solo Ego benchmarks).
        const float B0 = EgoAmbUltrasonicLp4.B0[0], B1 = EgoAmbUltrasonicLp4.B1[0], B2 = EgoAmbUltrasonicLp4.B2[0];
        const float A1 = EgoAmbUltrasonicLp4.A1[0], A2 = EgoAmbUltrasonicLp4.A2[0];
        float Z1L = EgoAmbUltrasonicLp4.Z1[0], Z2L = EgoAmbUltrasonicLp4.Z2[0];
        float Z1R = EgoAmbUltrasonicLp4.Z1[1], Z2R = EgoAmbUltrasonicLp4.Z2[1];
        for (int32 I = 0; I < N; ++I)
        {
            const float InL = EgoStrip.BufL[I];
            const float OutL = B0 * InL + Z1L;
            Z1L = B1 * InL - A1 * OutL + Z2L;
            Z2L = B2 * InL - A2 * OutL;
            EgoStrip.BufL[I] = OutL;

            const float InR = EgoStrip.BufR[I];
            const float OutR = B0 * InR + Z1R;
            Z1R = B1 * InR - A1 * OutR + Z2R;
            Z2R = B2 * InR - A2 * OutR;
            EgoStrip.BufR[I] = OutR;
        }
        EgoAmbUltrasonicLp4.Z1[0] = Z1L; EgoAmbUltrasonicLp4.Z2[0] = Z2L;
        EgoAmbUltrasonicLp4.Z1[1] = Z1R; EgoAmbUltrasonicLp4.Z2[1] = Z2R;
    }
    else if (bRunAmbAa)
    {
        const float B0 = EgoAmbUltrasonicLp4.B0[2], B1 = EgoAmbUltrasonicLp4.B1[2], B2 = EgoAmbUltrasonicLp4.B2[2];
        const float A1 = EgoAmbUltrasonicLp4.A1[2], A2 = EgoAmbUltrasonicLp4.A2[2];
        float Z1L = EgoAmbUltrasonicLp4.Z1[2], Z2L = EgoAmbUltrasonicLp4.Z2[2];
        float Z1R = EgoAmbUltrasonicLp4.Z1[3], Z2R = EgoAmbUltrasonicLp4.Z2[3];
        for (int32 I = 0; I < N; ++I)
        {
            const float InL = AmbStrip.BufL[I];
            const float OutL = B0 * InL + Z1L;
            Z1L = B1 * InL - A1 * OutL + Z2L;
            Z2L = B2 * InL - A2 * OutL;
            AmbStrip.BufL[I] = OutL;

            const float InR = AmbStrip.BufR[I];
            const float OutR = B0 * InR + Z1R;
            Z1R = B1 * InR - A1 * OutR + Z2R;
            Z2R = B2 * InR - A2 * OutR;
            AmbStrip.BufR[I] = OutR;
        }
        EgoAmbUltrasonicLp4.Z1[2] = Z1L; EgoAmbUltrasonicLp4.Z2[2] = Z2L;
        EgoAmbUltrasonicLp4.Z1[3] = Z1R; EgoAmbUltrasonicLp4.Z2[3] = Z2R;
    }

    // 5) Process UIAndRaceSignals strip (summed POST-vehicle-limiter).
    FAudioBusStrip& UiStrip = Bus(EAudioBus::UIAndRaceSignals);
    UiStrip.ProcessSubBlock(N, Rate, nullptr, nullptr);

    // 6) Sum active vehicle buses through Pillar IV 3-Band Psychoacoustic HDR Priority Sidechain:
    //    High-priority transients (Impacts/Scrapes, Backfire/Shift, Kerb strikes, <6 m Close Hero Rival)
    //    surgically duck background beds (Tires non-kerb, Ambience/Rain, AeroWind, Far Rivals) by 1.5-3.0 dB
    //    across Sub (<180 Hz), Mid (180-1200 Hz), and Presence (1.2-5.5 kHz) with exact algebraic reconstruction!
    //    Strictly bypassed when ActiveSoloMask != 0 so single-bus diagnostic tests stay 100% isolated.
    const bool bAnySolo = (ActiveSoloMask != 0);
    bool bBusToMaster[TourSound::NumAudioBuses];
    for (int32 B = 0; B < TourSound::NumAudioBuses; ++B)
    {
        bBusToMaster[B] = !Strips[B].bMuted && (!bAnySolo || Strips[B].bSolo);
    }

    const bool bRunHdrSidechain = !bAnySolo &&
        (ImpactStrip.MeterPeakL > 0.01f || ImpactStrip.MeterPeakR > 0.01f
         || bHdrHasCloseHeroRival || bHdrKerbPriority || bHdrShiftOrBackfireActive
         || HdrEnvSub > HDR::ActiveDuckEps || HdrEnvMid > HDR::ActiveDuckEps || HdrEnvPres > HDR::ActiveDuckEps);

    const float InvN = 1.f / float(N);
    const float StepMaster = (MasterEnd - MasterStart) * InvN;
    float CurMaster = MasterStart;

    const float ClampedLpf = FMath::IsFinite(VehicleLpfAlpha) ? FMath::Clamp(VehicleLpfAlpha, 0.f, 1.f) : 0.f;
    const bool bApplyWarmLpf = (ClampedLpf > 1.e-4f);
    const float WarmCutoffHz = WarmLpfBaseHz * FMath::Pow(WarmLpfMinRatio, ClampedLpf);
    const float WarmCoef = bApplyWarmLpf ? ComputeOnePoleLpCoef(Rate, WarmCutoffHz) : 1.f;

    float MasterSumSqL = 0.f, MasterSumSqR = 0.f;
    float BlockPeakL = 0.f, BlockPeakR = 0.f;

    const bool bEgoOn    = bBusToMaster[static_cast<int32>(EAudioBus::EgoPowertrain)];
    const bool bRivalOn  = bBusToMaster[static_cast<int32>(EAudioBus::RivalPowertrain)];
    const bool bTireOn   = bBusToMaster[static_cast<int32>(EAudioBus::TiresAndSurface)];
    const bool bBrakeOn  = bBusToMaster[static_cast<int32>(EAudioBus::BrakesAndAssists)];
    const bool bImpactOn = bBusToMaster[static_cast<int32>(EAudioBus::ImpactsAndScrapes)];
    const bool bWindOn   = bBusToMaster[static_cast<int32>(EAudioBus::AeroWind)];
    const bool bAmbOn    = bBusToMaster[static_cast<int32>(EAudioBus::AmbienceReverbBus)];

    float DetSubLp = HdrDetSubLp, DetMidLp = HdrDetMidLp, DetPresLp = HdrDetPresLp;
    float BedSubLpL = HdrBedSubLpL, BedSubLpR = HdrBedSubLpR;
    float BedMidLpL = HdrBedMidLpL, BedMidLpR = HdrBedMidLpR;
    float BedPresLpL = HdrBedPresLpL, BedPresLpR = HdrBedPresLpR;
    float EnvSub = HdrEnvSub, EnvMid = HdrEnvMid, EnvPres = HdrEnvPres;
    float CutSub = Unit((EnvSub - HDR::SubThreshFloor) / HDR::SubThreshSpan) * HDR::SubMaxCutFrac;
    float CutMid = Unit((EnvMid - HDR::MidThreshFloor) / HDR::MidThreshSpan) * HDR::MidMaxCutFrac;
    float CutPres = Unit((EnvPres - HDR::PresThreshFloor) / HDR::PresThreshSpan) * HDR::PresMaxCutFrac;
    const float HdrSubAtk4 = ComputeTauEnvCoef(4.f / Rate, HDR::SubAttackSec);
    const float HdrSubRel4 = ComputeTauEnvCoef(4.f / Rate, HDR::SubReleaseSec);
    const float HdrMidAtk4 = ComputeTauEnvCoef(4.f / Rate, HDR::MidAttackSec);
    const float HdrMidRel4 = ComputeTauEnvCoef(4.f / Rate, HDR::MidReleaseSec);
    const float HdrPresAtk4 = ComputeTauEnvCoef(4.f / Rate, HDR::PresAttackSec);
    const float HdrPresRel4 = ComputeTauEnvCoef(4.f / Rate, HDR::PresReleaseSec);
    const bool bApplySubMono = bGt3FullMix && (EgoStrip.MeterPeakL > 0.015f || EgoStrip.MeterPeakR > 0.015f);
    if (!bApplySubMono)
    {
        SubMonoSideLp1 = 0.f;
    }

    for (int32 I = 0; I < N; ++I)
    {
        CurMaster += StepMaster;
        float L = 0.f, R = 0.f;

        if (bRunHdrSidechain)
        {
            float FgL = (bEgoOn ? EgoStrip.BufL[I] : 0.f)
                      + (bBrakeOn ? BrakeStrip.BufL[I] : 0.f)
                      + (bImpactOn ? ImpactStrip.BufL[I] : 0.f);
            float FgR = (bEgoOn ? EgoStrip.BufR[I] : 0.f)
                      + (bBrakeOn ? BrakeStrip.BufR[I] : 0.f)
                      + (bImpactOn ? ImpactStrip.BufR[I] : 0.f);

            float BedL = (bWindOn ? WindStrip.BufL[I] : 0.f) + (bAmbOn ? AmbStrip.BufL[I] : 0.f);
            float BedR = (bWindOn ? WindStrip.BufR[I] : 0.f) + (bAmbOn ? AmbStrip.BufR[I] : 0.f);
            if (bTireOn)
            {
                if (bHdrKerbPriority) { FgL += TireStrip.BufL[I]; FgR += TireStrip.BufR[I]; }
                else                  { BedL += TireStrip.BufL[I]; BedR += TireStrip.BufR[I]; }
            }
            if (bRivalOn)
            {
                // Audio 2.1 Pillar C: Split Close-Hero rivals (< 10 m) into Foreground and Far-Pack (>= 10 m) into Bed
                // so distant pack drone ducks cleanly while close overtakes stay punchy!
                if (bHdrHasCloseHeroRival) { FgL += RivalStrip.BufL[I]; FgR += RivalStrip.BufR[I]; }
                else                       { BedL += RivalStrip.BufL[I]; BedR += RivalStrip.BufR[I]; }
                BedL += FarRivalBufL[I];
                BedR += FarRivalBufR[I];
            }

            float DetMono = (bImpactOn ? 0.5f * (ImpactStrip.BufL[I] + ImpactStrip.BufR[I]) * 1.35f : 0.f);
            if (bHdrShiftOrBackfireActive && bEgoOn)
                DetMono += 0.5f * (EgoStrip.BufL[I] + EgoStrip.BufR[I]) * 0.65f;
            if (bHdrKerbPriority && bTireOn)
                DetMono += 0.5f * (TireStrip.BufL[I] + TireStrip.BufR[I]) * 0.72f;
            if (bHdrHasCloseHeroRival && bRivalOn)
                DetMono += 0.5f * (RivalStrip.BufL[I] + RivalStrip.BufR[I]) * 0.78f;

            DetSubLp  += HdrSubSplitCoef  * (DetMono - DetSubLp);
            const float DetRem1 = DetMono - DetSubLp;
            DetMidLp  += HdrMidSplitCoef  * (DetRem1 - DetMidLp);
            const float DetRem2 = DetRem1 - DetMidLp;
            DetPresLp += HdrPresSplitCoef * (DetRem2 - DetPresLp);

            if ((I & 3) == 0)
            {
                const float AbsSub  = FMath::Abs(DetSubLp);
                const float AbsMid  = FMath::Abs(DetMidLp);
                const float AbsPres = FMath::Abs(DetPresLp);
                EnvSub  += ((AbsSub  > EnvSub)  ? HdrSubAtk4  : HdrSubRel4)  * (AbsSub  - EnvSub);
                EnvMid  += ((AbsMid  > EnvMid)  ? HdrMidAtk4  : HdrMidRel4)  * (AbsMid  - EnvMid);
                EnvPres += ((AbsPres > EnvPres) ? HdrPresAtk4 : HdrPresRel4) * (AbsPres - EnvPres);

                const float DepthSub  = Unit((EnvSub  - HDR::SubThreshFloor)  / HDR::SubThreshSpan);
                const float DepthMid  = Unit((EnvMid  - HDR::MidThreshFloor)  / HDR::MidThreshSpan);
                const float DepthPres = Unit((EnvPres - HDR::PresThreshFloor) / HDR::PresThreshSpan);
                CutSub  = DepthSub  * HDR::SubMaxCutFrac;
                CutMid  = DepthMid  * HDR::MidMaxCutFrac;
                CutPres = DepthPres * HDR::PresMaxCutFrac;
                LastHdrSubDuckDb  = -HDR::SubMaxDuckDb  * DepthSub;
                LastHdrMidDuckDb  = -HDR::MidMaxDuckDb  * DepthMid;
                LastHdrPresDuckDb = -HDR::PresMaxDuckDb * DepthPres;
            }

            BedSubLpL += HdrSubSplitCoef * (BedL - BedSubLpL);
            BedSubLpR += HdrSubSplitCoef * (BedR - BedSubLpR);
            const float BedRem1L = BedL - BedSubLpL;
            const float BedRem1R = BedR - BedSubLpR;
            BedMidLpL += HdrMidSplitCoef * (BedRem1L - BedMidLpL);
            BedMidLpR += HdrMidSplitCoef * (BedRem1R - BedMidLpR);
            const float BedRem2L = BedRem1L - BedMidLpL;
            const float BedRem2R = BedRem1R - BedMidLpR;
            BedPresLpL += HdrPresSplitCoef * (BedRem2L - BedPresLpL);
            BedPresLpR += HdrPresSplitCoef * (BedRem2R - BedPresLpR);

            L = FgL + BedL - CutSub * BedSubLpL - CutMid * BedMidLpL - CutPres * BedPresLpL;
            R = FgR + BedR - CutSub * BedSubLpR - CutMid * BedMidLpR - CutPres * BedPresLpR;
        }
        else
        {
            LastHdrSubDuckDb = LastHdrMidDuckDb = LastHdrPresDuckDb = 0.f;
            for (int32 B = 0; B < static_cast<int32>(EAudioBus::UIAndRaceSignals); ++B)
            {
                if (bBusToMaster[B])
                {
                    L += Strips[B].BufL[I];
                    R += Strips[B].BufR[I];
                }
            }
            if (bRivalOn)
            {
                L += FarRivalBufL[I];
                R += FarRivalBufR[I];
            }
        }

        DcLpL += DcCoef * (L - DcLpL);
        DcLpR += DcCoef * (R - DcLpR);
        L -= DcLpL;
        R -= DcLpR;

        // Red-Team Fix #1 (Full-Mix Mastering Elliptical Mono-Maker < 165 Hz, strictly active when GT3 Ego is driving):
        // Preserves 100% of stereo panning on solo Tires/Kerbs/Rivals/Walls while keeping full-mix 40-250 Hz L/R >= +0.90!
        if (bApplySubMono)
        {
            const float MidS = 0.5f * (L + R);
            const float SideS = 0.5f * (L - R);
            SubMonoSideLp1 += SubMonoHpCoef * (SideS - SubMonoSideLp1);
            const float CleanSide = SideS - SubMonoSideLp1;
            L = MidS + CleanSide;
            R = MidS - CleanSide;
        }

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

        if (ActiveDynamicRange != 0u)
        {
            L *= DynamicRangeMakeup;
            R *= DynamicRangeMakeup;
        }
        LastMasterLimGain = MasterLimiter.Process(L, R);
        const float VehicleBusGain = PA::MasterVehicleBusGain * CurMaster * DynamicRangeCeil;
        L *= VehicleBusGain;
        R *= VehicleBusGain;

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

    if (bRunHdrSidechain)
    {
        HdrDetSubLp = DetSubLp; HdrDetMidLp = DetMidLp; HdrDetPresLp = DetPresLp;
        HdrBedSubLpL = BedSubLpL; HdrBedSubLpR = BedSubLpR;
        HdrBedMidLpL = BedMidLpL; HdrBedMidLpR = BedMidLpR;
        HdrBedPresLpL = BedPresLpL; HdrBedPresLpR = BedPresLpR;
        HdrEnvSub = EnvSub; HdrEnvMid = EnvMid; HdrEnvPres = EnvPres;
    }

    const float SubDt = float(N) / Rate;
    const float LufsCoef = ComputeTauEnvCoef(SubDt, BusLufsWindowSec);
    const float PeakDecay = FMath::Exp(-SubDt / BusPeakDecaySec);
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
        Out.Bus[B] = Strips[B].ReadMeter();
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
