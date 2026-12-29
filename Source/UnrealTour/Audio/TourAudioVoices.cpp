#include "TourAudioVoices.h"
#include "TourAudioCollision.h"
#include "TourAudioChassisProfile.h"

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
    for (int32 I = 0; I < MaxStealFades; ++I) StealFades[I] = {};
    TriggerCount = 0;
    StealCount = 0;
    DropCount = 0;
}

void FHybridOneShotPool::EnqueueStealFade(const FVoiceSlot& Victim)
{
    if (!Victim.bActive) return;
    const bool bCanContinueWav = (Victim.Kind == EOneShotKind::WavOnly
        && Victim.Sample != nullptr
        && Victim.Sample->bLoaded
        && int32(Victim.Cursor) < Victim.Sample->NumFrames - 1);
    if (!bCanContinueWav && FMath::Abs(Victim.LastOutL) < 1e-5f && FMath::Abs(Victim.LastOutR) < 1e-5f)
        return;

    int32 FadeIdx = 0;
    float MaxElapsed = -1.f;
    for (int32 I = 0; I < MaxStealFades; ++I)
    {
        if (!StealFades[I].bActive) { FadeIdx = I; break; }
        if (StealFades[I].Time > MaxElapsed) { MaxElapsed = StealFades[I].Time; FadeIdx = I; }
    }

    FStealFade& SF = StealFades[FadeIdx];
    SF = {};
    SF.bActive = true;
    SF.bUseWav = bCanContinueWav;
    SF.bStereoWav = Victim.bStereoWav;
    SF.bPreFilterEgoExhaust = Victim.bPreFilterEgoExhaust;
    SF.TargetBus = Victim.TargetBus;
    SF.Sample = Victim.Sample;
    SF.Cursor = Victim.Cursor;
    SF.Pitch = Victim.Pitch;
    SF.Gain = Victim.Gain;
    SF.PanL = Victim.PanL;
    SF.PanR = Victim.PanR;
    SF.FallbackL = Victim.LastOutL;
    SF.FallbackR = Victim.LastOutR;
    SF.Time = 0.f;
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
        EnqueueStealFade(Slots[VictimIdx]);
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
    float ReverbSend,
    bool bPreFilterEgoExhaust)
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
    S.bPreFilterEgoExhaust = bPreFilterEgoExhaust && (TargetBus == TourSound::EAudioBus::EgoPowertrain);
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

    const float SeverityGain = 0.22f + 0.78f * FMath::Pow(Intensity, 0.85f);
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
    const float NormRevRatio = (Sp.SpatialGain > 1e-5f) ? (Sp.ReverbSend / Sp.SpatialGain) : 0.15f;
    IV.ReverbSend = FMath::Clamp(NormRevRatio * 1.45f, 0.14f, 0.72f);
    IV.AirCoef = Sp.AirLpCoef;
    IV.bHasProcedural = true;
    IV.Material = Event.Material;
    IV.Time = 0.f;

    const FMonocoqueSubThumpParams Sub = ComputeMonocoqueSubThump(Event.VehicleMassKg);

    const bool bHasWav = (OptionalWavLayer && OptionalWavLayer->bLoaded && OptionalWavLayer->NumFrames >= 16);
    if (bHasWav)
    {
        IV.Kind = EOneShotKind::HybridWavAndSub;
        IV.Sample = OptionalWavLayer;
        IV.Cursor = 0.0;
        // Subtle mass-weighted pitch bias on the WAV transient while keeping pitch >= 0.88
        // so 0.35 s WAV one-shots always complete cleanly well under 0.45 s.
        const float WavMassPitch = FMath::Lerp(1.0f, 0.92f, FMath::Max(Sub.MassT, 0.f));
        IV.Pitch = FMath::Clamp((0.94f + 0.12f * Intensity + 0.04f * Rng.NextSigned()) * WavMassPitch, 0.88f, 1.15f);
        IV.WavGain = FMath::Clamp(WavLayerGain, 0.f, 1.8f);
        IV.bStereoWav = false;
    }
    else
    {
        IV.Kind = EOneShotKind::ProceduralImpact;
    }

    const float Scrape = Unit(Event.Scrape);
    const float Jitter = 1.f + 0.05f * Rng.NextSigned();
    // Scale physical low-frequency sub-thump dynamically with collision severity & vehicle mass.
    const float SubVelScale = 0.44f + 0.56f * Intensity;
    const float ProcSupport = bHasWav ? 0.48f : 1.0f;

    if (Event.Material == TourSound::EImpactMaterial::TyreBarrier)
    {
        // Deep rubber tyre-stack muffled thump + elastic rebound, ZERO metallic ring & reduced clatter.
        IV.Duration = FMath::Lerp(0.35f, 0.39f, FMath::Max(Sub.MassT, 0.f));
        IV.SubFreq0 = FMath::Clamp(84.f * Sub.FreqRatio, 62.f, 92.f) * Jitter;
        IV.SubFreq1 = FMath::Clamp(32.f * FMath::Lerp(1.0f, 0.86f, FMath::Max(Sub.MassT, 0.f)), 26.f, 36.f);
        IV.SubDecay = FMath::Clamp(11.0f * Sub.DecayRatio, 8.8f, 13.0f);
        IV.SubMix = (bHasWav ? 0.56f : 0.72f) * SubVelScale * Sub.SubGainScale;
        IV.NoiseMix = 0.28f * ProcSupport;
        IV.NoiseDecay = 19.f;
        IV.RingMix = 0.f;
        IV.ScrapeMix = 0.06f * Scrape * ProcSupport;
        IV.ScrapeDecay = 10.f;
        IV.BounceDelay = 0.062f;
        IV.BounceMix = 0.28f * SubVelScale;
        IV.CrunchBp.Tune(Rate, 180.f, 1.1f);
        IV.ScrapeBp.Tune(Rate, 320.f, 1.2f);
    }
    else if (Event.Material == TourSound::EImpactMaterial::ConcreteWall)
    {
        // Heavy dry concrete / pit wall masonry thud + coarse aggregate grit + mass-scaled sub-thump, ZERO metallic ring.
        IV.Duration = FMath::Lerp(0.33f, 0.38f, FMath::Max(Sub.MassT, 0.f));
        IV.SubFreq0 = FMath::Clamp(98.f * Sub.FreqRatio, 74.f, 108.f) * Jitter;
        IV.SubFreq1 = FMath::Clamp(36.f * FMath::Lerp(1.0f, 0.85f, FMath::Max(Sub.MassT, 0.f)), 30.f, 40.f);
        IV.SubDecay = FMath::Clamp(15.0f * Sub.DecayRatio, 11.5f, 17.0f);
        IV.SubMix = (bHasWav ? 0.50f : 0.70f) * SubVelScale * Sub.SubGainScale;
        IV.NoiseMix = 0.58f * ProcSupport;
        IV.NoiseDecay = 25.f;
        IV.RingMix = 0.f;
        IV.ScrapeMix = 0.24f * Scrape * ProcSupport;
        IV.ScrapeDecay = 9.5f;
        IV.CrunchBp.Tune(Rate, 620.f, 1.2f);
        IV.ScrapeBp.Tune(Rate, 1150.f, 1.4f);
    }
    else if (Event.Material == TourSound::EImpactMaterial::HardBarrier)
    {
        // Armco corrugated steel guardrail: crisp metallic clang + steel plate ring + mass-scaled structural sub-thump.
        IV.Duration = FMath::Lerp(0.36f, 0.40f, FMath::Max(Sub.MassT, 0.f));
        IV.SubFreq0 = FMath::Clamp(118.f * Sub.FreqRatio, 88.f, 128.f) * Jitter;
        IV.SubFreq1 = FMath::Clamp(42.f * FMath::Lerp(1.0f, 0.84f, FMath::Max(Sub.MassT, 0.f)), 34.f, 46.f);
        IV.SubDecay = FMath::Clamp(14.0f * Sub.DecayRatio, 10.8f, 16.0f);
        IV.SubMix = (bHasWav ? 0.34f : 0.62f) * SubVelScale * Sub.SubGainScale;
        IV.NoiseMix = 0.64f * ProcSupport;
        IV.NoiseDecay = 22.f;
        IV.RingFreq1 = 510.f * Jitter;
        IV.RingFreq2 = 1580.f * (1.f - 0.04f * Rng.NextSigned());
        IV.RingDecay = 9.5f;
        IV.RingMix = (bHasWav ? 0.24f : 0.38f) * (0.55f + 0.45f * Intensity);
        IV.ScrapeMix = 0.42f * FMath::Max(Scrape, 0.20f * Intensity) * ProcSupport;
        IV.ScrapeDecay = 7.0f;
        IV.CrunchBp.Tune(Rate, 1480.f, 1.5f);
        IV.ScrapeBp.Tune(Rate, 2650.f, 1.7f);
    }
    else
    {
        // Car-to-car carbon-fiber/composite bodywork crunch + mass-scaled 35-75 Hz monocoque sub-thump:
        //   - 1,300-1,305 kg GT3: 115 -> 40 Hz, SubDecay = 12.5 (crisp resonant carbon-tub punch)
        //   - 2,435 kg SU7 Ultra:  88 -> 34 Hz, SubDecay = 10.5 (deep 2.4-tonne sedan structural thump)
        IV.Duration = FMath::Lerp(0.34f, 0.39f, FMath::Max(Sub.MassT, 0.f));
        IV.SubFreq0 = Sub.SubFreq0Hz * Jitter;
        IV.SubFreq1 = Sub.SubFreq1Hz;
        IV.SubDecay = Sub.SubDecay;
        IV.SubMix = (bHasWav ? 0.50f : 0.72f) * SubVelScale * Sub.SubGainScale;
        IV.NoiseMix = 0.62f * ProcSupport;
        IV.NoiseDecay = 24.f;
        IV.RingFreq1 = 680.f * Jitter;
        IV.RingFreq2 = 1520.f * (1.f + 0.04f * Rng.NextSigned());
        IV.RingDecay = 22.f; // Short damped composite shell resonance (distinct from Armco steel ring)
        IV.RingMix = (bHasWav ? 0.09f : 0.20f) * (0.50f + 0.50f * Intensity);
        IV.ScrapeMix = 0.38f * Scrape * ProcSupport;
        IV.ScrapeDecay = 8.5f;
        IV.CrunchBp.Tune(Rate, 880.f, 1.4f);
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
    const bool bHasWav = (OptionalWavLayer && OptionalWavLayer->bLoaded && OptionalWavLayer->NumFrames >= 16);
    PV.Kind = bHasWav ? EOneShotKind::HybridWavAndSub : EOneShotKind::PropImpact;
    PV.TargetBus = TourSound::EAudioBus::ImpactsAndScrapes;
    PV.BasePriority = BasePriority;
    PV.Gain = BaseGain;
    PV.PanL = NormPanL;
    PV.PanR = NormPanR;
    const float NormRevRatio = (Sp.SpatialGain > 1e-5f) ? (Sp.ReverbSend / Sp.SpatialGain) : 0.12f;
    PV.ReverbSend = FMath::Clamp(NormRevRatio * 1.15f, 0.10f, 0.55f);
    PV.AirCoef = Sp.AirLpCoef;
    PV.bHasProcedural = true;
    PV.Sample = bHasWav ? OptionalWavLayer : nullptr;
    PV.Pitch = FMath::Clamp(0.95f + 0.10f * Intensity + 0.06f * Rng.NextSigned(), 0.86f, 1.18f);
    PV.WavGain = 1.15f;
    PV.bStereoWav = false;

    const float Jitter = 1.f + 0.08f * Rng.NextSigned();
    const float ProcSupport = bHasWav ? 0.32f : 1.0f;
    if (Event.Material == TourSound::EPropMaterial::MarkerBoard)
    {
        // Hollow foam/polystyrene/coroplast FIA braking marker board smack + flutter.
        PV.Duration = 0.18f;
        PV.SubFreq0 = 290.f * Jitter;
        PV.SubFreq1 = 155.f;
        PV.SubDecay = 32.f;
        PV.SubMix = 0.22f * ProcSupport;
        PV.NoiseMix = 0.85f * ProcSupport;
        PV.NoiseDecay = 34.f;
        PV.CrunchBp.Tune(Rate, 1350.f, 1.2f);
    }
    else
    {
        // Hollow rubber/PVC traffic cone or lightweight plastic prop knock + tumble.
        PV.Duration = 0.22f;
        PV.SubFreq0 = 215.f * Jitter;
        PV.SubFreq1 = 120.f;
        PV.SubDecay = 24.f;
        PV.SubMix = 0.30f * ProcSupport;
        PV.NoiseMix = 0.55f * ProcSupport;
        PV.NoiseDecay = 26.f;
        PV.BounceDelay = 0.058f;
        PV.BounceMix = 0.22f * ProcSupport;
        PV.CrunchBp.Tune(Rate, 620.f, 1.4f);
    }

    ++TriggerCount;
    return true;
}

bool FHybridOneShotPool::HasActivePreFilterEgo() const
{
    for (int32 V = 0; V < MaxVoices; ++V)
    {
        if (Slots[V].bActive && Slots[V].bPreFilterEgoExhaust) return true;
    }
    for (int32 K = 0; K < MaxStealFades; ++K)
    {
        if (StealFades[K].bActive && StealFades[K].bPreFilterEgoExhaust) return true;
    }
    return false;
}

void FHybridOneShotPool::RenderEgoExhaustPreFilterSubBlock(float* RESTRICT OutL, float* RESTRICT OutR, int32 Count)
{
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0 || !OutL || !OutR) return;

    constexpr float AttackDurS = 0.0015f;
    for (int32 V = 0; V < MaxVoices; ++V)
    {
        FVoiceSlot& S = Slots[V];
        if (!S.bActive || !S.bPreFilterEgoExhaust) continue;
        if (!S.Sample || !S.Sample->bLoaded)
        {
            S.bActive = false;
            continue;
        }
        const TourSound::FSample& W = *S.Sample;
        const double Step = double(S.Pitch) * (double(W.SampleRate) / double(Rate));
        const float G = S.Gain;
        for (int32 I = 0; I < N; ++I)
        {
            const int32 Idx = int32(S.Cursor);
            if (Idx >= W.NumFrames - 1)
            {
                S.bActive = false;
                break;
            }
            const float U = FMath::Clamp(S.Time / AttackDurS, 0.f, 1.f);
            const float Attack = (U < 1.f) ? (0.5f * (1.f - FMath::Cos(UE_PI * U))) : 1.f;
            const float GainNow = G * Attack;
            const float Frac = float(S.Cursor - double(Idx));
            const float L = W.Left[Idx] + Frac * (W.Left[Idx + 1] - W.Left[Idx]);
            const float R = W.Right[Idx] + Frac * (W.Right[Idx + 1] - W.Right[Idx]);
            const float SigL = L * GainNow;
            const float SigR = R * GainNow;
            OutL[I] += SigL;
            OutR[I] += SigR;
            S.LastOutL = SigL;
            S.LastOutR = SigR;
            S.Cursor += Step;
            S.Time += Dt;
        }
    }

    for (int32 K = 0; K < MaxStealFades; ++K)
    {
        FStealFade& SF = StealFades[K];
        if (!SF.bActive || !SF.bPreFilterEgoExhaust) continue;
        const double WavStep = (SF.bUseWav && SF.Sample && SF.Sample->bLoaded)
            ? (double(SF.Pitch) * (double(SF.Sample->SampleRate) / double(Rate))) : 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            if (SF.Time >= FStealFade::FadeDurS)
            {
                SF.bActive = false;
                break;
            }
            const float U = FMath::Clamp(SF.Time / FStealFade::FadeDurS, 0.f, 1.f);
            const float Fade = 0.5f * (1.f + FMath::Cos(UE_PI * U));
            SF.Time += Dt;
            if (SF.bUseWav && SF.Sample && SF.Sample->bLoaded)
            {
                const int32 Idx = int32(SF.Cursor);
                if (Idx >= SF.Sample->NumFrames - 1)
                {
                    SF.bActive = false;
                    break;
                }
                const float Frac = float(SF.Cursor - double(Idx));
                const float L = SF.Sample->Left[Idx] + Frac * (SF.Sample->Left[Idx + 1] - SF.Sample->Left[Idx]);
                const float R = SF.Sample->Right[Idx] + Frac * (SF.Sample->Right[Idx + 1] - SF.Sample->Right[Idx]);
                const float GainNow = SF.Gain * Fade;
                OutL[I] += L * GainNow;
                OutR[I] += R * GainNow;
                SF.Cursor += WavStep;
            }
            else
            {
                OutL[I] += SF.FallbackL * Fade;
                OutR[I] += SF.FallbackR * Fade;
            }
        }
    }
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
        if (!S.bActive || S.bPreFilterEgoExhaust) continue;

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
            // Item 206 Fix 2: clean 1.5 ms (72-sample @ 48 kHz) C1 raised-cosine attack fade-in
            // eliminates any sample-0 step click on one-shot WAV playback.
            constexpr float AttackDurS = 0.0015f;
            for (int32 I = 0; I < N; ++I)
            {
                const int32 Idx = int32(S.Cursor);
                if (Idx >= W.NumFrames - 1)
                {
                    S.bActive = false;
                    break;
                }
                const float U = FMath::Clamp(S.Time / AttackDurS, 0.f, 1.f);
                const float Attack = (U < 1.f) ? (0.5f * (1.f - FMath::Cos(UE_PI * U))) : 1.f;
                const float GainNow = G * Attack;
                const float Frac = float(S.Cursor - double(Idx));
                const float L = W.Left[Idx] + Frac * (W.Left[Idx + 1] - W.Left[Idx]);
                const float R = W.Right[Idx] + Frac * (W.Right[Idx + 1] - W.Right[Idx]);
                if (S.bStereoWav)
                {
                    const float OutL = L * GainNow;
                    const float OutR = R * GainNow;
                    DestBus.BufL[I] += OutL;
                    DestBus.BufR[I] += OutR;
                    S.LastOutL = OutL;
                    S.LastOutR = OutR;
                }
                else
                {
                    const float Mono = 0.5f * (L + R) * GainNow;
                    const float OutL = Mono * S.PanL;
                    const float OutR = Mono * S.PanR;
                    DestBus.BufL[I] += OutL;
                    DestBus.BufR[I] += OutR;
                    S.LastOutL = OutL;
                    S.LastOutR = OutR;
                    if (bSendRev) RevBuf[I] += Mono * S.ReverbSend * ImpactBusGain;
                }
                S.Cursor += Step;
                S.Time += Dt;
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
                float Proc = FMath::Sin(2.f * UE_PI * S.SubPhase) * SubEnv * S.SubMix;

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
                constexpr float WavAttackDurS = 0.0010f; // 1.0 ms C1 raised-cosine attack prevents sample-0 clicks
                const float Wu = FMath::Clamp(T / WavAttackDurS, 0.f, 1.f);
                const float WavAttack = (Wu < 1.f) ? (0.5f * (1.f - FMath::Cos(UE_PI * Wu))) : 1.f;
                const int32 Idx = int32(S.Cursor);
                const float Frac = float(S.Cursor - double(Idx));
                const float WL = S.Sample->Left[Idx] + Frac * (S.Sample->Left[Idx + 1] - S.Sample->Left[Idx]);
                const float WR = S.Sample->Right[Idx] + Frac * (S.Sample->Right[Idx + 1] - S.Sample->Right[Idx]);
                Mono += 0.5f * (WL + WR) * S.WavGain * WavAttack;
                S.Cursor += WavStep;
            }

            Mono = 0.78f * Limit(Mono * S.Gain / 0.78f);
            S.AirLp += S.AirCoef * (Mono - S.AirLp);

            const float OutL = S.AirLp * S.PanL;
            const float OutR = S.AirLp * S.PanR;
            DestBus.BufL[I] += OutL;
            DestBus.BufR[I] += OutR;
            S.LastOutL = OutL;
            S.LastOutR = OutR;
            if (bSendRev)
            {
                RevBuf[I] += S.AirLp * S.ReverbSend * ImpactBusGain;
            }
        }
    }

    // Render any active 3 ms voice-steal soft fade-out tails (C1 raised cosine -> zero hard-steal clicks).
    for (int32 K = 0; K < MaxStealFades; ++K)
    {
        FStealFade& SF = StealFades[K];
        if (!SF.bActive || SF.bPreFilterEgoExhaust) continue;

        FAudioBusStrip& DestBus = Mixer.Bus(SF.TargetBus);
        const bool bIsEgo = (SF.TargetBus == TourSound::EAudioBus::EgoPowertrain);
        const float BusLocalScale = bIsEgo ? EgoOneShotScale : 1.f;
        const double WavStep = (SF.bUseWav && SF.Sample && SF.Sample->bLoaded)
            ? (double(SF.Pitch) * (double(SF.Sample->SampleRate) / double(Rate))) : 0.0;

        for (int32 I = 0; I < N; ++I)
        {
            if (SF.Time >= FStealFade::FadeDurS)
            {
                SF.bActive = false;
                break;
            }
            const float U = FMath::Clamp(SF.Time / FStealFade::FadeDurS, 0.f, 1.f);
            const float Fade = 0.5f * (1.f + FMath::Cos(UE_PI * U));
            SF.Time += Dt;

            if (SF.bUseWav && SF.Sample && SF.Sample->bLoaded)
            {
                const int32 Idx = int32(SF.Cursor);
                if (Idx >= SF.Sample->NumFrames - 1)
                {
                    SF.bActive = false;
                    break;
                }
                const float Frac = float(SF.Cursor - double(Idx));
                const float L = SF.Sample->Left[Idx] + Frac * (SF.Sample->Left[Idx + 1] - SF.Sample->Left[Idx]);
                const float R = SF.Sample->Right[Idx] + Frac * (SF.Sample->Right[Idx + 1] - SF.Sample->Right[Idx]);
                const float GainNow = SF.Gain * BusLocalScale * Fade;
                if (SF.bStereoWav)
                {
                    DestBus.BufL[I] += L * GainNow;
                    DestBus.BufR[I] += R * GainNow;
                }
                else
                {
                    const float Mono = 0.5f * (L + R) * GainNow;
                    DestBus.BufL[I] += Mono * SF.PanL;
                    DestBus.BufR[I] += Mono * SF.PanR;
                }
                SF.Cursor += WavStep;
            }
            else
            {
                DestBus.BufL[I] += SF.FallbackL * Fade;
                DestBus.BufR[I] += SF.FallbackR * Fade;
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

void FContinuousScrapePool::FScrapeChannelState::Reset(double InitialLoopPos)
{
    bActive = false;
    bFilterTuned = false;
    Material = TourSound::EImpactMaterial::HardBarrier;
    TunedMaterial = TourSound::EImpactMaterial::HardBarrier;
    Env = 0.f;
    SpeedMps = 0.f;
    PrevGainL = PrevGainR = PrevRevSend = 0.f;
    AirLpL = AirLpR = 0.f;
    GrainNoiseLp = 0.f;
    LoopPos = InitialLoopPos;
    PrimaryBp.Reset();
    GritBp.Reset();
    bWasContactActive = false;
    InitialSlapEnv = 0.f;
    InitialSlapTime = 0.f;
    InitialSlapPeak = 0.f;
    SlapMetalBp.Reset();
    SlapPlankBp.Reset();
}

void FContinuousScrapePool::Init(float SampleRate, const TourSound::FSampleBank* InBank)
{
    Rate = FMath::Max(SampleRate, 8000.f);
    Dt = 1.f / Rate;
    Bank = InBank;
    Reset();
}

void FContinuousScrapePool::Reset()
{
    static constexpr float PrimaryHz[NumChannels] = {1950.f, 2020.f, 1320.f, 2650.f};
    static constexpr float GritHz[NumChannels]    = {3600.f, 3750.f, 2450.f, 4850.f};
    static constexpr double InitPos[NumChannels]  = {0.0, 14713.0, 27917.0, 7331.0};
    for (int32 C = 0; C < NumChannels; ++C)
    {
        Channels[C].Reset(InitPos[C]);
        Channels[C].PrimaryBp.Tune(Rate, PrimaryHz[C], 2.2f);
        Channels[C].GritBp.Tune(Rate, GritHz[C], 1.8f);
        Channels[C].SlapMetalBp.Tune(Rate, FloorSkidAcoustics::SlapMetalHz, FloorSkidAcoustics::SlapMetalQ);
        Channels[C].SlapPlankBp.Tune(Rate, FloorSkidAcoustics::SlapPlankHz, FloorSkidAcoustics::SlapPlankQ);
    }
}

const TourSound::FSample* FContinuousScrapePool::SelectScrapeLoop(int32 ChannelIdx, TourSound::EImpactMaterial Material) const
{
    if (!Bank) return nullptr;
    if (ChannelIdx == static_cast<int32>(TourSound::EScrapeChannel::UnderbodyFloorSkid))
    {
        if (Material == TourSound::EImpactMaterial::ConcreteWall)
            return Bank->ScrapeConcreteLoop.bLoaded ? &Bank->ScrapeConcreteLoop : nullptr;
        return Bank->ScrapeSkidblockLoop.bLoaded ? &Bank->ScrapeSkidblockLoop : nullptr;
    }
    if (ChannelIdx == static_cast<int32>(TourSound::EScrapeChannel::DoorRub) ||
        Material == TourSound::EImpactMaterial::CarToCar)
    {
        return Bank->ScrapeDoorLoop.bLoaded ? &Bank->ScrapeDoorLoop : nullptr;
    }
    if (Material == TourSound::EImpactMaterial::TyreBarrier)
    {
        return Bank->ScrapeTyreLoop.bLoaded ? &Bank->ScrapeTyreLoop : nullptr;
    }
    if (Material == TourSound::EImpactMaterial::ConcreteWall)
    {
        return Bank->ScrapeConcreteLoop.bLoaded ? &Bank->ScrapeConcreteLoop : nullptr;
    }
    return Bank->ScrapeArmcoLoop.bLoaded ? &Bank->ScrapeArmcoLoop : nullptr;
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
    const float AttackStep = 1.f - FMath::Exp(-SubDt / 0.014f);  // ~14 ms smooth onset (zero click)
    const float ReleaseStep = 1.f - FMath::Exp(-SubDt / 0.048f); // ~48 ms smooth release (zero stutter)
    FAudioBusStrip& ImpBus = Mixer.Bus(TourSound::EAudioBus::ImpactsAndScrapes);
    float* RevBuf = Mixer.GetReverbSendBuffer();

    for (int32 C = 0; C < NumChannels; ++C)
    {
        const TourSound::FScrapeContactState& In = Contacts[C];
        FScrapeChannelState& Ch = Channels[C];

        const float RawIntensity = (In.bActive && FMath::IsFinite(In.Intensity)) ? Unit(In.Intensity) : 0.f;
        const float RawSpeed = FMath::IsFinite(In.SpeedMps) ? FMath::Clamp(In.SpeedMps, 0.f, 110.f) : 0.f;
        // Wave 2C lowered scrape onset (>= 1.0 m/s audible, strictly 0.0 below 0.70 m/s silence floor).
        float SpeedGate = 0.f;
        if (RawSpeed > ScrapeGateSilenceFloorMps)
        {
            const float OnsetMps = float(ContinuousScrapeVtOnsetMps);
            const float OnsetRamp = FMath::SmoothStep(ScrapeGateSilenceFloorMps, OnsetMps, RawSpeed);
            const float SpeedClimb = ScrapeGateOnsetLevel +
                (1.f - ScrapeGateOnsetLevel) * FMath::SmoothStep(OnsetMps, ScrapeGateRampFullMps, RawSpeed);
            SpeedGate = OnsetRamp * SpeedClimb;
        }
        const float TargetEnv = RawIntensity * SpeedGate;

        const bool bIsFloorSkid = (C == static_cast<int32>(TourSound::EScrapeChannel::UnderbodyFloorSkid));
        // Audio 1.2 Pillar 2: Titanium splitter / skid-block 1-12 ms crisp initial asphalt slap transient!
        // Fires exclusively on rising edge of FloorSkid contact (!bWasContactActive -> TargetEnv > 0.015),
        // giving a sharp +5..7 dB titanium-carbon slap ahead of the 20 ms steady scrape swell (0 overhead when idle).
        if (bIsFloorSkid)
        {
            const bool bContactNow = (TargetEnv > 0.015f);
            if (bContactNow && !Ch.bWasContactActive)
            {
                Ch.InitialSlapEnv = FMath::Clamp(TargetEnv * 1.15f, 0.25f, 1.20f);
                Ch.InitialSlapTime = 0.f;
                Ch.InitialSlapPeak = FMath::Clamp(RawSpeed / 45.f, 0.45f, 1.35f);
            }
            Ch.bWasContactActive = bContactNow;
        }

        const float ChanAtk = bIsFloorSkid ? (1.f - FMath::Exp(-SubDt / 0.020f)) : AttackStep;
        const float ChanRel = bIsFloorSkid ? (1.f - FMath::Exp(-SubDt / 0.055f)) : ReleaseStep;
        const float StepCoef = (TargetEnv > Ch.Env) ? ChanAtk : ChanRel;
        Ch.Env += StepCoef * (TargetEnv - Ch.Env);
        if (Ch.Env < 0.0008f && TargetEnv <= 0.f && Ch.InitialSlapEnv <= 1e-4f)
        {
            if (Ch.bActive)
            {
                Ch.bActive = false;
                Ch.Env = 0.f;
                Ch.InitialSlapEnv = 0.f;
                Ch.bWasContactActive = false;
                Ch.PrevGainL = Ch.PrevGainR = Ch.PrevRevSend = 0.f;
                Ch.AirLpL = Ch.AirLpR = 0.f;
                Ch.GrainNoiseLp = 0.f;
            }
            continue;
        }
        Ch.bActive = true;
        if (In.bActive)
        {
            Ch.Material = In.Material;
        }
        Ch.SpeedMps += ChanAtk * (RawSpeed - Ch.SpeedMps);

        // Material-specific scrape timbre tuning (zero alloc, smooth coefficient update):
        //   - HardBarrier  : corrugated steel Armco metallic rasp (2050 / 3900 Hz)
        //   - ConcreteWall : coarse dry masonry grit (920 / 1850 Hz)
        //   - TyreBarrier  : muffled rubber squeal/scrub thrum (260 / 680 Hz)
        //   - CarToCar     : carbon-fiber/metal door rub scrape (1320 / 2550 Hz)
        //   - FloorSkid    : GT3 titanium skid block (2650 / 4850 Hz) or SU7 composite undertray (1100 / 2100 Hz)
        if (!Ch.bFilterTuned || Ch.TunedMaterial != Ch.Material)
        {
            Ch.TunedMaterial = Ch.Material;
            Ch.bFilterTuned = true;
            if (bIsFloorSkid)
            {
                if (Ch.Material == TourSound::EImpactMaterial::ConcreteWall)
                {
                    Ch.PrimaryBp.Tune(Rate, 1100.f, 1.8f);
                    Ch.GritBp.Tune(Rate, 2100.f, 1.6f);
                }
                else
                {
                    Ch.PrimaryBp.Tune(Rate, 2650.f, 2.2f);
                    Ch.GritBp.Tune(Rate, 4850.f, 1.8f);
                }
            }
            else if (Ch.Material == TourSound::EImpactMaterial::TyreBarrier)
            {
                Ch.PrimaryBp.Tune(Rate, 260.f, 1.3f);
                Ch.GritBp.Tune(Rate, 680.f, 1.8f);
            }
            else if (Ch.Material == TourSound::EImpactMaterial::ConcreteWall)
            {
                Ch.PrimaryBp.Tune(Rate, 920.f, 1.5f);
                Ch.GritBp.Tune(Rate, 1850.f, 1.6f);
            }
            else if (Ch.Material == TourSound::EImpactMaterial::CarToCar)
            {
                Ch.PrimaryBp.Tune(Rate, 1320.f, 2.0f);
                Ch.GritBp.Tune(Rate, 2550.f, 1.8f);
            }
            else
            {
                const float SideDetune = (C == static_cast<int32>(TourSound::EScrapeChannel::RightWall)) ? 1.035f : 1.0f;
                Ch.PrimaryBp.Tune(Rate, 2050.f * SideDetune, 2.4f);
                Ch.GritBp.Tune(Rate, 3900.f * SideDetune, 2.0f);
            }
        }

        // Evaluate via Unified Dual-Anchor Spatializer.
        FSpatialSourceParams SpParams;
        SpParams.DistanceM = FMath::IsFinite(In.DistanceM) ? FMath::Max(In.DistanceM, 0.5f) : 2.f;
        SpParams.Pan = FMath::IsFinite(In.Pan) ? FMath::Clamp(In.Pan, -1.f, 1.f) : 0.f;
        SpParams.HoodTrim = HoodTrim;
        SpParams.FarTrim = FarTrim;
        SpParams.Category = ESpatialCategory::Scrape;
        const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);

        const float SpeedBoost = 0.38f + 0.62f * Unit(Ch.SpeedMps / 45.f);
        const float BaseScale = bIsFloorSkid ? 0.52f : 0.50f;
        const float Level = Ch.Env * SpeedBoost * BaseScale;
        const float TargetGainL = Level * Sp.GainL;
        const float TargetGainR = Level * Sp.GainR;
        const float TargetRev = Level * Sp.ReverbSend * (bIsFloorSkid ? 0.22f : 0.30f) * ImpactBusGain;

        const float StepL = (TargetGainL - Ch.PrevGainL) * InvN;
        const float StepR = (TargetGainR - Ch.PrevGainR) * InvN;
        const float StepRev = (TargetRev - Ch.PrevRevSend) * InvN;
        float GL = Ch.PrevGainL;
        float GR = Ch.PrevGainR;
        float GRev = Ch.PrevRevSend;
        Ch.PrevGainL = TargetGainL;
        Ch.PrevGainR = TargetGainR;
        Ch.PrevRevSend = TargetRev;

        const TourSound::FSample* LoopWav = SelectScrapeLoop(C, Ch.Material);
        const bool bHasLoop = (LoopWav && LoopWav->bLoaded && LoopWav->NumFrames >= 64);
        const float Pitch = bIsFloorSkid
            ? FMath::Clamp(0.82f + 0.58f * Unit(Ch.SpeedMps / 65.f), 0.78f, 1.42f)
            : FMath::Clamp(0.76f + 0.52f * Unit(Ch.SpeedMps / 55.f), 0.72f, 1.35f);
        const double LoopStep = bHasLoop ? (double(Pitch) * (double(LoopWav->SampleRate) / double(Rate))) : 0.0;

        // Organic road-grain texture modulation (filtered noise ~12-24 Hz, zero periodic sine LFO!).
        const float GrainLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * (12.f + 0.22f * Ch.SpeedMps) * Dt);
        const float MatBright = (Ch.Material == TourSound::EImpactMaterial::TyreBarrier) ? 0.12f
            : ((Ch.Material == TourSound::EImpactMaterial::ConcreteWall) ? 0.42f : 1.0f);
        const float ProcBlend = bHasLoop ? 0.22f : 1.0f;
        const bool bSendRev = (!ImpBus.bMuted && ImpactBusGain > 1e-4f);
        const bool bRunSlap = bIsFloorSkid && (Ch.InitialSlapEnv > 1e-4f);
        const float SlapMatGain = (Ch.Material == TourSound::EImpactMaterial::ConcreteWall)
            ? FloorSkidAcoustics::SlapCompositeGain : FloorSkidAcoustics::SlapGt3Gain;
        const float SlapPerspGain = FMath::Lerp(1.f, 1.25f, HoodTrim) * Sp.SpatialGain;

        for (int32 I = 0; I < N; ++I)
        {
            GL += StepL;
            GR += StepR;
            GRev += StepRev;

            const float Nz = Rng.NextSigned();
            Ch.GrainNoiseLp += GrainLpCoef * (Nz - Ch.GrainNoiseLp);
            const float GrainMod = FMath::Clamp(Ch.GrainNoiseLp * 3.2f, -1.f, 1.f);
            const float Mod = 0.84f + 0.16f * GrainMod;

            // Subtle procedural grit/chatter layer prevents any static repetition on long slides.
            const float Primary = Ch.PrimaryBp.Tick(Nz) * 1.25f;
            const float Grit = Ch.GritBp.Tick(Nz) * 0.75f * MatBright;
            const float Proc = (Primary + Grit) * Mod * ProcBlend;

            float SigL = Proc;
            float SigR = Proc;
            if (bHasLoop)
            {
                const int32 LoopLen = LoopWav->NumFrames;
                while (Ch.LoopPos >= double(LoopLen)) Ch.LoopPos -= double(LoopLen);
                if (Ch.LoopPos < 0.0) Ch.LoopPos = 0.0;
                const int32 Idx0 = int32(Ch.LoopPos);
                const int32 Idx1 = (Idx0 + 1 < LoopLen) ? (Idx0 + 1) : 0;
                const float Frac = float(Ch.LoopPos - double(Idx0));
                const float WL = LoopWav->Left[Idx0] + Frac * (LoopWav->Left[Idx1] - LoopWav->Left[Idx0]);
                const float WR = LoopWav->Right[Idx0] + Frac * (LoopWav->Right[Idx1] - LoopWav->Right[Idx0]);
                Ch.LoopPos += LoopStep;

                if (bIsFloorSkid)
                {
                    // Centered underbody skid-block keeps subtle stereo width underneath the floor.
                    const float WMod = 1.65f * (0.90f + 0.10f * GrainMod);
                    SigL += (0.85f * WL + 0.15f * WR) * WMod;
                    SigR += (0.85f * WR + 0.15f * WL) * WMod;
                }
                else
                {
                    // Point-source wall/door scrape sums WAV cleanly to mono before L/R constant-power pan.
                    const float WMono = 0.5f * (WL + WR) * 1.65f * (0.91f + 0.09f * GrainMod);
                    SigL += WMono;
                    SigR += WMono;
                }
            }

            const float LimL = Limit(SigL);
            const float LimR = bIsFloorSkid ? Limit(SigR) : LimL;
            Ch.AirLpL += Sp.AirLpCoef * (LimL - Ch.AirLpL);
            Ch.AirLpR = bIsFloorSkid ? (Ch.AirLpR + Sp.AirLpCoef * (LimR - Ch.AirLpR)) : Ch.AirLpL;

            float OutSlap = 0.f;
            if (bRunSlap && Ch.InitialSlapEnv > 1e-4f)
            {
                const float T = Ch.InitialSlapTime;
                if (T >= FloorSkidAcoustics::InitialSlapDurationSec)
                {
                    Ch.InitialSlapEnv = 0.f;
                }
                else
                {
                    Ch.InitialSlapTime += Dt;
                    const float Atk = (T < FloorSkidAcoustics::InitialSlapAttackSec)
                        ? (T / FloorSkidAcoustics::InitialSlapAttackSec) : 1.f;
                    const float Tail = Unit((FloorSkidAcoustics::InitialSlapDurationSec - T) / 0.0025f);
                    const float MetalCrack = Ch.SlapMetalBp.Tick(Nz) * FMath::Exp(-FloorSkidAcoustics::SlapMetalDecayRate * T) * 1.65f;
                    const float PlankThud = Ch.SlapPlankBp.Tick(Nz) * FMath::Exp(-FloorSkidAcoustics::SlapPlankDecayRate * T) * 1.15f;
                    OutSlap = FastTanh((MetalCrack + PlankThud) * 1.25f) * Atk * Tail
                        * Ch.InitialSlapEnv * Ch.InitialSlapPeak * SlapMatGain * SlapPerspGain;
                }
            }

            ImpBus.BufL[I] += Ch.AirLpL * GL + OutSlap * 0.72f;
            ImpBus.BufR[I] += Ch.AirLpR * GR + OutSlap * 0.69f;
            if (bSendRev)
            {
                RevBuf[I] += (0.5f * (Ch.AirLpL + Ch.AirLpR) * GRev) + OutSlap * 0.14f * ImpactBusGain;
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
    ChordNoteCount = 0;
    for (int32 K = 0; K < MaxChordNotes; ++K)
    {
        NoteStartS[K] = 0.f;
        NoteDurS[K] = 0.f;
        NoteFreqHz[K] = 0.f;
        NoteGain[K] = 0.f;
        NotePhase[K] = 0.0;
        NoteHarmPhase[K] = 0.0;
    }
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
    else if (Event.Kind == TourSound::EStartToneKind::CheckeredFlag)
    {
        // Crisp 3-note motorsport broadcast finish arpeggio/chord: E5 -> B5 -> E6 (~520 ms).
        ChordNoteCount = 3;
        NoteStartS[0] = 0.000f; NoteDurS[0] = 0.320f; NoteFreqHz[0] = 659.25f;  NoteGain[0] = 0.30f;
        NoteStartS[1] = 0.095f; NoteDurS[1] = 0.320f; NoteFreqHz[1] = 987.77f;  NoteGain[1] = 0.32f;
        NoteStartS[2] = 0.190f; NoteDurS[2] = 0.330f; NoteFreqHz[2] = 1318.51f; NoteGain[2] = 0.36f;
        DurationS = 0.530f;
        Amplitude = 0.44f;
    }
    else if (Event.Kind == TourSound::EStartToneKind::NewBestLap)
    {
        // Subtle 2-note Qualifying personal-best lap cue: A5 -> E6 (~270 ms).
        ChordNoteCount = 2;
        NoteStartS[0] = 0.000f; NoteDurS[0] = 0.160f; NoteFreqHz[0] = 880.00f;  NoteGain[0] = 0.24f;
        NoteStartS[1] = 0.085f; NoteDurS[1] = 0.185f; NoteFreqHz[1] = 1318.51f; NoteGain[1] = 0.28f;
        DurationS = 0.275f;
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

        if (ChordNoteCount > 0)
        {
            float Sum = 0.f;
            for (int32 K = 0; K < ChordNoteCount; ++K)
            {
                const float LocalT = T - NoteStartS[K];
                if (LocalT < 0.f || LocalT >= NoteDurS[K]) continue;
                constexpr float NoteAttackS = 0.005f;
                const float NoteReleaseS = NoteDurS[K] * 0.58f;
                const float NoteHoldEnd = FMath::Max(NoteAttackS, NoteDurS[K] - NoteReleaseS);
                float Env = 1.f;
                if (LocalT < NoteAttackS)
                {
                    Env = 0.5f * (1.f - FMath::Cos(UE_PI * (LocalT / NoteAttackS)));
                }
                else if (LocalT > NoteHoldEnd)
                {
                    const float U = FMath::Clamp((LocalT - NoteHoldEnd) / FMath::Max(NoteReleaseS, 1e-5f), 0.f, 1.f);
                    Env = 0.5f * (1.f + FMath::Cos(UE_PI * U));
                }
                const float Tone = 0.80f * FMath::Sin(float(2.0 * UE_DOUBLE_PI * NotePhase[K]))
                                 + 0.20f * FMath::Sin(float(2.0 * UE_DOUBLE_PI * NoteHarmPhase[K]));
                NotePhase[K] += double(NoteFreqHz[K]) * double(Dt);
                if (NotePhase[K] >= 1.0) NotePhase[K] -= 1.0;
                NoteHarmPhase[K] += double(NoteFreqHz[K] * 2.f) * double(Dt);
                if (NoteHarmPhase[K] >= 1.0) NoteHarmPhase[K] -= 1.0;
                Sum += Tone * Env * NoteGain[K];
            }
            const float Sample = Sum * Amplitude * Gain;
            UiBus.BufL[I] += Sample;
            UiBus.BufR[I] += Sample;
            continue;
        }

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
