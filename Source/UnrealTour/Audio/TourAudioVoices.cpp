#include "TourAudioVoices.h"

namespace TourAudio
{
float FHybridOneShotPool::FVoiceSlot::EffectivePriority() const
{
    if (!bActive) return 0.f;
    float Remaining = 1.f;
    if (bHasProcedural && Duration > 1e-4f)
    {
        Remaining = FMath::Clamp(1.f - Time / Duration, 0.05f, 1.f);
    }
    else if (Sample && Sample->NumFrames > 1)
    {
        Remaining = FMath::Clamp(1.f - float(Cursor / double(Sample->NumFrames)), 0.05f, 1.f);
    }
    const float Loudness = FMath::Max(Gain * FMath::Max(FMath::Abs(PanL), FMath::Abs(PanR)), 0.05f);
    return BasePriority * Loudness * Remaining;
}

void FHybridOneShotPool::Init(float SampleRate)
{
    Rate = FMath::Max(SampleRate, 8000.f);
    Dt = 1.f / Rate;
    Reset();
}

void FHybridOneShotPool::Reset()
{
    for (int32 I = 0; I < MaxVoices; ++I) Slots[I] = {};
    TriggerCount = 0;
    StealCount = 0;
    DropCount = 0;
}

int32 FHybridOneShotPool::AcquireSlot(float IncomingScore)
{
    for (int32 I = 0; I < MaxVoices; ++I)
    {
        if (!Slots[I].bActive) return I;
    }

    int32 VictimIdx = INDEX_NONE;
    float LowestScore = 1e30f;
    for (int32 I = 0; I < MaxVoices; ++I)
    {
        const float Score = Slots[I].EffectivePriority();
        if (Score < LowestScore)
        {
            LowestScore = Score;
            VictimIdx = I;
        }
    }

    if (VictimIdx != INDEX_NONE && (IncomingScore >= LowestScore || LowestScore < 0.02f))
    {
        ++StealCount;
        return VictimIdx;
    }

    ++DropCount;
    return INDEX_NONE;
}

bool FHybridOneShotPool::TriggerWav(
    const TourSound::FSample& Sample,
    TourSound::EAudioBus TargetBus,
    float Pitch,
    float Gain,
    float BasePriority,
    bool bStereo,
    float PanL,
    float PanR,
    float ReverbSend)
{
    if (!Sample.bLoaded || Sample.NumFrames < 16 || !FMath::IsFinite(Gain) || Gain <= 0.001f)
        return false;

    const float SafeGain = FMath::Clamp(Gain, 0.f, 2.f);
    const float SafePrio = FMath::Max(BasePriority, 0.01f);
    const float IncomingScore = SafePrio * SafeGain * FMath::Max(FMath::Abs(PanL), FMath::Abs(PanR));
    const int32 SlotIdx = AcquireSlot(IncomingScore);
    if (SlotIdx == INDEX_NONE) return false;

    FVoiceSlot& S = Slots[SlotIdx];
    S = {};
    S.bActive = true;
    S.Kind = EOneShotKind::WavOnly;
    S.TargetBus = TargetBus;
    S.BasePriority = SafePrio;
    S.Gain = SafeGain;
    S.PanL = PanL;
    S.PanR = PanR;
    S.ReverbSend = FMath::Max(ReverbSend, 0.f);
    S.bStereoWav = bStereo;
    S.Sample = &Sample;
    S.Cursor = 0.0;
    S.Pitch = FMath::Clamp(FMath::IsFinite(Pitch) ? Pitch : 1.f, 0.5f, 2.0f);
    S.WavGain = 1.f;
    S.bHasProcedural = false;
    ++TriggerCount;
    return true;
}

bool FHybridOneShotPool::TriggerImpact(
    const TourSound::FImpactEvent& Event,
    float HoodTrim,
    float FarTrim,
    FRng& Rng,
    const TourSound::FSample* OptionalWavLayer,
    float WavLayerGain)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) ||
        !FMath::IsFinite(Event.DistanceM) || !FMath::IsFinite(Event.Scrape))
        return false;
    const float Intensity = Unit(Event.Intensity);
    if (Intensity <= 0.01f) return false;
    const float Dist = FMath::Max(Event.DistanceM, 0.f);
    if (Dist > FSpatializer::EventCullEndM) return false;

    // Evaluate through the Unified Dual-Anchor Spatializer (3-region hybrid rolloff,
    // constant-power pan, air-absorption LPF, Hood windscreen cap, reverb send).
    FSpatialSourceParams SpParams;
    SpParams.DistanceM = Dist;
    SpParams.Pan = Event.Pan;
    SpParams.FrontDot = 0.f;
    SpParams.ExhaustDot = 0.f;
    SpParams.HoodTrim = HoodTrim;
    SpParams.FarTrim = FarTrim;
    SpParams.Category = ESpatialCategory::Impact;
    const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);
    if (Sp.SpatialGain <= 1e-4f) return false;

    const float SeverityGain = 0.28f + 0.68f * FMath::Pow(Intensity, 0.78f);
    const float BaseGain = SeverityGain * Sp.SpatialGain;
    const float BasePriority = 0.70f + 0.55f * Intensity;
    const float PanScale = (Sp.SpatialGain > 1e-5f) ? (1.f / Sp.SpatialGain) : 0.70710678f;
    const float NormPanL = Sp.GainL * PanScale;
    const float NormPanR = Sp.GainR * PanScale;

    const float IncomingScore = BasePriority * BaseGain * FMath::Max(NormPanL, NormPanR);
    const int32 SlotIdx = AcquireSlot(IncomingScore);
    if (SlotIdx == INDEX_NONE) return false;

    FVoiceSlot& IV = Slots[SlotIdx];
    IV = {};
    IV.bActive = true;
    IV.TargetBus = TourSound::EAudioBus::ImpactsAndScrapes;
    IV.BasePriority = BasePriority;
    IV.Gain = BaseGain;
    IV.PanL = NormPanL;
    IV.PanR = NormPanR;
    IV.ReverbSend = Sp.ReverbSend * SeverityGain * 0.35f;
    IV.AirCoef = Sp.AirLpCoef;
    IV.bHasProcedural = true;
    IV.Material = Event.Material;
    IV.Time = 0.f;

    if (OptionalWavLayer && OptionalWavLayer->bLoaded && OptionalWavLayer->NumFrames >= 16)
    {
        IV.Kind = EOneShotKind::HybridWavAndSub;
        IV.Sample = OptionalWavLayer;
        IV.Cursor = 0.0;
        IV.Pitch = FMath::Clamp(0.92f + 0.14f * Intensity + 0.05f * Rng.NextSigned(), 0.75f, 1.25f);
        IV.WavGain = FMath::Clamp(WavLayerGain, 0.f, 1.5f);
        IV.bStereoWav = false;
    }
    else
    {
        IV.Kind = EOneShotKind::ProceduralImpact;
    }

    const float Scrape = Unit(Event.Scrape);
    const float Jitter = 1.f + 0.06f * Rng.NextSigned();

    if (Event.Material == TourSound::EImpactMaterial::TyreBarrier)
    {
        IV.Duration = 0.34f;
        IV.SubFreq0 = 88.f * Jitter;
        IV.SubFreq1 = 34.f;
        IV.SubDecay = 11.5f;
        IV.NoiseMix = 0.36f;
        IV.NoiseDecay = 18.f;
        IV.RingMix = 0.f;
        IV.ScrapeMix = 0.08f * Scrape;
        IV.ScrapeDecay = 9.f;
        IV.BounceDelay = 0.062f;
        IV.BounceMix = 0.32f;
        IV.CrunchBp.Tune(Rate, 210.f, 1.1f);
        IV.ScrapeBp.Tune(Rate, 420.f, 1.2f);
    }
    else if (Event.Material == TourSound::EImpactMaterial::HardBarrier)
    {
        IV.Duration = 0.38f;
        IV.SubFreq0 = 118.f * Jitter;
        IV.SubFreq1 = 40.f;
        IV.SubDecay = 14.f;
        IV.NoiseMix = 0.72f;
        IV.NoiseDecay = 22.f;
        IV.RingFreq1 = 445.f * Jitter;
        IV.RingFreq2 = 1280.f * (1.f - 0.04f * Rng.NextSigned());
        IV.RingDecay = 9.5f;
        IV.RingMix = 0.36f * (0.55f + 0.45f * Intensity);
        IV.ScrapeMix = 0.48f * FMath::Max(Scrape, 0.22f * Intensity);
        IV.ScrapeDecay = 6.5f;
        IV.CrunchBp.Tune(Rate, 1150.f, 1.5f);
        IV.ScrapeBp.Tune(Rate, 2250.f, 1.7f);
    }
    else
    {
        IV.Duration = 0.30f;
        IV.SubFreq0 = 136.f * Jitter;
        IV.SubFreq1 = 46.f;
        IV.SubDecay = 17.f;
        IV.NoiseMix = 0.65f;
        IV.NoiseDecay = 24.f;
        IV.RingFreq1 = 640.f * Jitter;
        IV.RingFreq2 = 1720.f * (1.f + 0.04f * Rng.NextSigned());
        IV.RingDecay = 13.f;
        IV.RingMix = 0.24f * (0.50f + 0.50f * Intensity);
        IV.ScrapeMix = 0.42f * Scrape;
        IV.ScrapeDecay = 8.f;
        IV.CrunchBp.Tune(Rate, 780.f, 1.4f);
        IV.ScrapeBp.Tune(Rate, 1850.f, 1.6f);
    }

    ++TriggerCount;
    return true;
}

bool FHybridOneShotPool::TriggerPropImpact(
    const TourSound::FPropImpactEvent& Event,
    float HoodTrim,
    float FarTrim,
    FRng& Rng,
    const TourSound::FSample* OptionalWavLayer)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) || !FMath::IsFinite(Event.DistanceM))
        return false;
    const float Intensity = Unit(Event.Intensity);
    if (Intensity <= 0.01f) return false;
    const float Dist = FMath::Max(Event.DistanceM, 0.f);
    if (Dist > FSpatializer::EventCullEndM) return false;

    FSpatialSourceParams SpParams;
    SpParams.DistanceM = Dist;
    SpParams.Pan = Event.Pan;
    SpParams.HoodTrim = HoodTrim;
    SpParams.FarTrim = FarTrim;
    SpParams.Category = ESpatialCategory::Prop;
    const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);
    if (Sp.SpatialGain <= 1e-4f) return false;

    const float SeverityGain = (0.18f + 0.46f * FMath::Pow(Intensity, 0.75f));
    const float BaseGain = SeverityGain * Sp.SpatialGain;
    const float BasePriority = 0.35f + 0.30f * Intensity; // Lower priority than heavy car/wall collisions
    const float PanScale = (Sp.SpatialGain > 1e-5f) ? (1.f / Sp.SpatialGain) : 0.70710678f;
    const float NormPanL = Sp.GainL * PanScale;
    const float NormPanR = Sp.GainR * PanScale;

    const int32 SlotIdx = AcquireSlot(BasePriority * BaseGain * FMath::Max(NormPanL, NormPanR));
    if (SlotIdx == INDEX_NONE) return false;

    FVoiceSlot& PV = Slots[SlotIdx];
    PV = {};
    PV.bActive = true;
    PV.Kind = (OptionalWavLayer && OptionalWavLayer->bLoaded) ? EOneShotKind::HybridWavAndSub : EOneShotKind::PropImpact;
    PV.TargetBus = TourSound::EAudioBus::ImpactsAndScrapes;
    PV.BasePriority = BasePriority;
    PV.Gain = BaseGain;
    PV.PanL = NormPanL;
    PV.PanR = NormPanR;
    PV.ReverbSend = Sp.ReverbSend * SeverityGain * 0.25f;
    PV.AirCoef = Sp.AirLpCoef;
    PV.bHasProcedural = true;
    PV.Sample = (OptionalWavLayer && OptionalWavLayer->bLoaded) ? OptionalWavLayer : nullptr;
    PV.Pitch = FMath::Clamp(0.95f + 0.12f * Rng.NextSigned(), 0.80f, 1.20f);
    PV.WavGain = 0.75f;
    PV.bStereoWav = false;

    const float Jitter = 1.f + 0.08f * Rng.NextSigned();
    if (Event.Material == TourSound::EPropMaterial::MarkerBoard)
    {
        // Hollow foam/coroplast braking marker slap.
        PV.Duration = 0.16f;
        PV.SubFreq0 = 240.f * Jitter;
        PV.SubFreq1 = 95.f;
        PV.SubDecay = 26.f;
        PV.NoiseMix = 0.85f;
        PV.NoiseDecay = 32.f;
        PV.CrunchBp.Tune(Rate, 920.f, 1.2f);
    }
    else
    {
        // Hollow rubber/PVC cone or plastic barrier knock.
        PV.Duration = 0.20f;
        PV.SubFreq0 = 175.f * Jitter;
        PV.SubFreq1 = 72.f;
        PV.SubDecay = 22.f;
        PV.NoiseMix = 0.55f;
        PV.NoiseDecay = 26.f;
        PV.BounceDelay = 0.055f;
        PV.BounceMix = 0.22f;
        PV.CrunchBp.Tune(Rate, 560.f, 1.4f);
    }

    ++TriggerCount;
    return true;
}

void FHybridOneShotPool::RenderSubBlock(FAudioMixerGraph& Mixer, int32 Count, float EgoHoodTrim, float ImpactBusGain, FRng& Rng)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0) return;

    float* RevBuf = Mixer.GetReverbSendBuffer();
    const float EgoOneShotScale = 1.f - 0.18f * Unit(EgoHoodTrim);

    for (int32 V = 0; V < MaxVoices; ++V)
    {
        FVoiceSlot& S = Slots[V];
        if (!S.bActive) continue;

        FAudioBusStrip& DestBus = Mixer.Bus(S.TargetBus);
        const bool bIsEgo = (S.TargetBus == TourSound::EAudioBus::EgoPowertrain);
        const float BusLocalScale = bIsEgo ? EgoOneShotScale : 1.f;
        const bool bSendRev = (!bIsEgo && S.ReverbSend > 1e-5f && !DestBus.bMuted && ImpactBusGain > 1e-4f);

        if (S.Kind == EOneShotKind::WavOnly)
        {
            if (!S.Sample || !S.Sample->bLoaded)
            {
                S.bActive = false;
                continue;
            }
            const TourSound::FSample& W = *S.Sample;
            const double Step = double(S.Pitch) * (double(W.SampleRate) / double(Rate));
            const float G = S.Gain * BusLocalScale;
            for (int32 I = 0; I < N; ++I)
            {
                const int32 Idx = int32(S.Cursor);
                if (Idx >= W.NumFrames - 1)
                {
                    S.bActive = false;
                    break;
                }
                const float Frac = float(S.Cursor - double(Idx));
                const float L = W.Left[Idx] + Frac * (W.Left[Idx + 1] - W.Left[Idx]);
                const float R = W.Right[Idx] + Frac * (W.Right[Idx + 1] - W.Right[Idx]);
                if (S.bStereoWav)
                {
                    DestBus.BufL[I] += L * G;
                    DestBus.BufR[I] += R * G;
                }
                else
                {
                    const float Mono = 0.5f * (L + R) * G;
                    DestBus.BufL[I] += Mono * S.PanL;
                    DestBus.BufR[I] += Mono * S.PanR;
                    if (bSendRev) RevBuf[I] += Mono * S.ReverbSend * ImpactBusGain;
                }
                S.Cursor += Step;
            }
            continue;
        }

        // ProceduralImpact, HybridWavAndSub, or PropImpact.
        const bool bHasWav = (S.Sample != nullptr && S.Sample->bLoaded && S.Sample->NumFrames >= 16);
        const double WavStep = bHasWav ? (double(S.Pitch) * (double(S.Sample->SampleRate) / double(Rate))) : 0.0;

        for (int32 I = 0; I < N; ++I)
        {
            const float T = S.Time;
            const bool bProcAlive = S.bHasProcedural && (T < S.Duration);
            const bool bWavAlive = bHasWav && (int32(S.Cursor) < S.Sample->NumFrames - 1);
            if (!bProcAlive && !bWavAlive)
            {
                S.bActive = false;
                break;
            }
            S.Time += Dt;

            float Mono = 0.f;
            if (bProcAlive)
            {
                // Smooth 1.5 ms attack ramp prevents any single-sample step click while keeping onset punchy.
                const float Attack = FMath::Min(T / 0.0015f, 1.f);
                const float SubEnv = FMath::Exp(-S.SubDecay * T);
                const float SubHz = S.SubFreq1 + (S.SubFreq0 - S.SubFreq1) * FMath::Exp(-28.f * T);
                S.SubPhase += SubHz * Dt;
                if (S.SubPhase >= 1.f) S.SubPhase -= 1.f;
                float Proc = FMath::Sin(2.f * UE_PI * S.SubPhase) * SubEnv * 0.68f;

                if (S.BounceMix > 0.f && T > S.BounceDelay)
                {
                    const float BT = T - S.BounceDelay;
                    const float BEnv = FMath::Exp(-18.f * BT) * FMath::Min(BT / 0.004f, 1.f);
                    Proc += FMath::Sin(2.f * UE_PI * (S.SubPhase * 0.85f)) * BEnv * S.BounceMix;
                }

                const float Nz = Rng.NextSigned();
                const float NoiseEnv = FMath::Exp(-S.NoiseDecay * T);
                Proc += S.CrunchBp.Tick(Nz) * NoiseEnv * S.NoiseMix * 1.8f;
                if (S.ScrapeMix > 0.005f)
                {
                    const float ScrapeEnv = FMath::Exp(-S.ScrapeDecay * T) * FMath::Min(T / 0.008f, 1.f);
                    Proc += S.ScrapeBp.Tick(Nz) * ScrapeEnv * S.ScrapeMix * 1.4f;
                }

                if (S.RingMix > 0.005f)
                {
                    const float REnv = FMath::Exp(-S.RingDecay * T);
                    S.RingPhase1 += S.RingFreq1 * Dt;
                    if (S.RingPhase1 >= 1.f) S.RingPhase1 -= 1.f;
                    S.RingPhase2 += S.RingFreq2 * Dt;
                    if (S.RingPhase2 >= 1.f) S.RingPhase2 -= 1.f;
                    const float Ring = 0.62f * FMath::Sin(2.f * UE_PI * S.RingPhase1)
                                     + 0.38f * FMath::Sin(2.f * UE_PI * S.RingPhase2);
                    Proc += Ring * REnv * S.RingMix;
                }

                const float Tail = Unit((S.Duration - T) / 0.018f);
                Mono += Proc * Attack * Tail;
            }

            if (bWavAlive)
            {
                const int32 Idx = int32(S.Cursor);
                const float Frac = float(S.Cursor - double(Idx));
                const float WL = S.Sample->Left[Idx] + Frac * (S.Sample->Left[Idx + 1] - S.Sample->Left[Idx]);
                const float WR = S.Sample->Right[Idx] + Frac * (S.Sample->Right[Idx + 1] - S.Sample->Right[Idx]);
                Mono += 0.5f * (WL + WR) * S.WavGain;
                S.Cursor += WavStep;
            }

            Mono = 0.78f * Limit(Mono * S.Gain / 0.78f);
            S.AirLp += S.AirCoef * (Mono - S.AirLp);

            DestBus.BufL[I] += S.AirLp * S.PanL;
            DestBus.BufR[I] += S.AirLp * S.PanR;
            if (bSendRev)
            {
                RevBuf[I] += S.AirLp * S.ReverbSend * ImpactBusGain;
            }
        }
    }
}

int32 FHybridOneShotPool::GetActiveCount() const
{
    int32 Count = 0;
    for (int32 I = 0; I < MaxVoices; ++I) if (Slots[I].bActive) ++Count;
    return Count;
}

int32 FHybridOneShotPool::GetActiveCountForBus(TourSound::EAudioBus Bus) const
{
    int32 Count = 0;
    for (int32 I = 0; I < MaxVoices; ++I)
    {
        if (Slots[I].bActive && Slots[I].TargetBus == Bus) ++Count;
    }
    return Count;
}

void FContinuousScrapePool::FScrapeChannelState::Reset()
{
    bActive = false;
    Material = TourSound::EImpactMaterial::HardBarrier;
    Env = 0.f;
    SpeedMps = 0.f;
    PrevGainL = PrevGainR = PrevRevSend = 0.f;
    AirLp = 0.f;
    ModPhase = 0.f;
    PrimaryBp.Reset();
    GritBp.Reset();
}

void FContinuousScrapePool::Init(float SampleRate)
{
    Rate = FMath::Max(SampleRate, 8000.f);
    Dt = 1.f / Rate;
    Reset();
}

void FContinuousScrapePool::Reset()
{
    static constexpr float PrimaryHz[NumChannels] = {1850.f, 1920.f, 1380.f, 2450.f};
    static constexpr float GritHz[NumChannels]    = {3400.f, 3550.f, 2600.f, 4600.f};
    for (int32 C = 0; C < NumChannels; ++C)
    {
        Channels[C].Reset();
        Channels[C].PrimaryBp.Tune(Rate, PrimaryHz[C], 2.2f);
        Channels[C].GritBp.Tune(Rate, GritHz[C], 1.8f);
    }
}

void FContinuousScrapePool::RenderSubBlock(
    const TourSound::FScrapeContactState (&Contacts)[NumChannels],
    float HoodTrim,
    float FarTrim,
    float ImpactBusGain,
    FAudioMixerGraph& Mixer,
    int32 Count,
    FRng& Rng)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0) return;

    const float SubDt = Dt * float(N);
    const float InvN = 1.f / float(N);
    const float AttackStep = 1.f - FMath::Exp(-SubDt / 0.012f);  // ~12 ms smooth onset
    const float ReleaseStep = 1.f - FMath::Exp(-SubDt / 0.045f); // ~45 ms smooth release
    FAudioBusStrip& ImpBus = Mixer.Bus(TourSound::EAudioBus::ImpactsAndScrapes);
    float* RevBuf = Mixer.GetReverbSendBuffer();

    for (int32 C = 0; C < NumChannels; ++C)
    {
        const TourSound::FScrapeContactState& In = Contacts[C];
        FScrapeChannelState& Ch = Channels[C];

        const float RawIntensity = (In.bActive && FMath::IsFinite(In.Intensity)) ? Unit(In.Intensity) : 0.f;
        const float RawSpeed = FMath::IsFinite(In.SpeedMps) ? FMath::Clamp(In.SpeedMps, 0.f, 110.f) : 0.f;
        const float SpeedGate = FMath::SmoothStep(0.5f, 8.0f, RawSpeed);
        const float TargetEnv = RawIntensity * SpeedGate;

        const float StepCoef = (TargetEnv > Ch.Env) ? AttackStep : ReleaseStep;
        Ch.Env += StepCoef * (TargetEnv - Ch.Env);
        if (Ch.Env < 0.0008f && TargetEnv <= 0.f)
        {
            if (Ch.bActive)
            {
                Ch.bActive = false;
                Ch.Env = 0.f;
                Ch.PrevGainL = Ch.PrevGainR = Ch.PrevRevSend = 0.f;
                Ch.AirLp = 0.f;
            }
            continue;
        }
        Ch.bActive = true;
        Ch.Material = In.Material;
        Ch.SpeedMps += AttackStep * (RawSpeed - Ch.SpeedMps);

        // Evaluate via Unified Dual-Anchor Spatializer.
        FSpatialSourceParams SpParams;
        SpParams.DistanceM = FMath::IsFinite(In.DistanceM) ? FMath::Max(In.DistanceM, 0.5f) : 2.f;
        SpParams.Pan = FMath::IsFinite(In.Pan) ? FMath::Clamp(In.Pan, -1.f, 1.f) : 0.f;
        SpParams.HoodTrim = HoodTrim;
        SpParams.FarTrim = FarTrim;
        SpParams.Category = ESpatialCategory::Scrape;
        const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);

        const float SpeedBoost = 0.42f + 0.58f * Unit(Ch.SpeedMps / 45.f);
        const float Level = Ch.Env * SpeedBoost * 0.48f;
        const float TargetGainL = Level * Sp.GainL;
        const float TargetGainR = Level * Sp.GainR;
        const float TargetRev = Level * Sp.ReverbSend * 0.25f * ImpactBusGain;

        const float StepL = (TargetGainL - Ch.PrevGainL) * InvN;
        const float StepR = (TargetGainR - Ch.PrevGainR) * InvN;
        const float StepRev = (TargetRev - Ch.PrevRevSend) * InvN;
        float GL = Ch.PrevGainL;
        float GR = Ch.PrevGainR;
        float GRev = Ch.PrevRevSend;
        Ch.PrevGainL = TargetGainL;
        Ch.PrevGainR = TargetGainR;
        Ch.PrevRevSend = TargetRev;

        const float ChatterHz = 18.f + 0.95f * Ch.SpeedMps;
        const float MatBright = (Ch.Material == TourSound::EImpactMaterial::TyreBarrier) ? 0.35f : 1.0f;
        const bool bSendRev = (!ImpBus.bMuted && ImpactBusGain > 1e-4f);

        for (int32 I = 0; I < N; ++I)
        {
            GL += StepL;
            GR += StepR;
            GRev += StepRev;

            Ch.ModPhase += ChatterHz * Dt;
            if (Ch.ModPhase >= 1.f) Ch.ModPhase -= 1.f;
            const float Mod = 0.72f + 0.28f * FMath::Sin(2.f * UE_PI * Ch.ModPhase);
            const float Nz = Rng.NextSigned();
            const float Primary = Ch.PrimaryBp.Tick(Nz) * 1.45f;
            const float Grit = Ch.GritBp.Tick(Nz) * 0.85f * MatBright;
            const float Raw = Limit((Primary + Grit) * Mod);
            Ch.AirLp += Sp.AirLpCoef * (Raw - Ch.AirLp);

            ImpBus.BufL[I] += Ch.AirLp * GL;
            ImpBus.BufR[I] += Ch.AirLp * GR;
            if (bSendRev)
            {
                RevBuf[I] += Ch.AirLp * GRev;
            }
        }
    }
}

int32 FContinuousScrapePool::GetActiveCount() const
{
    int32 Count = 0;
    for (int32 C = 0; C < NumChannels; ++C) if (Channels[C].bActive) ++Count;
    return Count;
}

void FStartToneVoice::Init(float SampleRate)
{
    Rate = FMath::Max(SampleRate, 8000.f);
    Dt = 1.f / Rate;
    Reset();
}

void FStartToneVoice::Reset()
{
    bActive = false;
    Kind = TourSound::EStartToneKind::None;
    Time = 0.f;
    Phase1 = 0.0;
    Phase2 = 0.0;
}

void FStartToneVoice::Trigger(const TourSound::FStartToneEvent& Event)
{
    if (Event.Kind == TourSound::EStartToneKind::None || !FMath::IsFinite(Event.Gain))
        return;
    const float ClampedGain = Unit(Event.Gain);
    if (ClampedGain <= 0.001f)
        return;

    Reset();
    bActive = true;
    Kind = Event.Kind;
    Gain = ClampedGain;
    if (Event.Kind == TourSound::EStartToneKind::RedLightBeep)
    {
        // FIA/GT7 660 Hz electronic red-light cue: 3 ms attack + 110 ms hold + 35 ms release (148 ms).
        AttackS = 0.003f;
        HoldS = 0.110f;
        ReleaseS = 0.035f;
        DurationS = AttackS + HoldS + ReleaseS;
        BaseFreqHz = 660.f;
        HarmFreqHz = 1320.f;
        BaseWeight = 0.82f;
        HarmWeight = 0.18f;
        Amplitude = 0.36f;
    }
    else
    {
        // FIA/GT7 1320 Hz lights-out launch chime: 3 ms attack + 320 ms hold + 110 ms release (433 ms).
        AttackS = 0.003f;
        HoldS = 0.320f;
        ReleaseS = 0.110f;
        DurationS = AttackS + HoldS + ReleaseS;
        BaseFreqHz = 1320.f;
        HarmFreqHz = 1980.f;
        BaseWeight = 0.76f;
        HarmWeight = 0.24f;
        Amplitude = 0.40f;
    }
}

void FStartToneVoice::RenderSubBlock(FAudioMixerGraph& Mixer, int32 Count)
{
    if (!bActive) return;
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    FAudioBusStrip& UiBus = Mixer.Bus(TourSound::EAudioBus::UIAndRaceSignals);

    for (int32 I = 0; I < N; ++I)
    {
        const float T = Time;
        if (T >= DurationS)
        {
            bActive = false;
            break;
        }
        Time += Dt;

        // Click-free C1 raised-cosine attack and release around a flat sustain plateau.
        float Env = 1.f;
        if (T < AttackS)
        {
            const float U = T / FMath::Max(AttackS, 1e-6f);
            Env = 0.5f * (1.f - FMath::Cos(UE_PI * U));
        }
        else if (T > AttackS + HoldS)
        {
            const float U = FMath::Clamp((T - (AttackS + HoldS)) / FMath::Max(ReleaseS, 1e-6f), 0.f, 1.f);
            Env = 0.5f * (1.f + FMath::Cos(UE_PI * U));
        }

        const float Sig = BaseWeight * FMath::Sin(float(2.0 * UE_DOUBLE_PI * Phase1))
                        + HarmWeight * FMath::Sin(float(2.0 * UE_DOUBLE_PI * Phase2));
        Phase1 += double(BaseFreqHz) * double(Dt);
        if (Phase1 >= 1.0) Phase1 -= 1.0;
        Phase2 += double(HarmFreqHz) * double(Dt);
        if (Phase2 >= 1.0) Phase2 -= 1.0;

        const float Sample = Sig * Env * Amplitude * Gain;
        UiBus.BufL[I] += Sample;
        UiBus.BufR[I] += Sample;
    }
}
}
