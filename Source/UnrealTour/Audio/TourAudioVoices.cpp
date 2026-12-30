#include "TourAudioVoices.h"
#include "TourAudioCollision.h"
#include "TourAudioChassisProfile.h"
#include "TourAudioImpactProfile.h"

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
    namespace IA = ImpactAcoustics;
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) ||
        !FMath::IsFinite(Event.DistanceM) || !FMath::IsFinite(Event.Scrape))
        return false;
    const float Intensity = Unit(Event.Intensity);
    if (Intensity <= IA::ImpactMinIntensity) return false;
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

    const float SeverityGain = IA::ImpactBaseGainFloor + IA::ImpactBaseGainSpan * FMath::Pow(Intensity, IA::ImpactSeverityExp);
    const float BaseGain = SeverityGain * Sp.SpatialGain;
    const float BasePriority = IA::ImpactPriorityBase + IA::ImpactPrioritySpan * Intensity;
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
    IV.ReverbSend = FMath::Clamp(NormRevRatio * IA::ImpactRevScale, IA::ImpactRevMin, IA::ImpactRevMax);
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
        const float WavMassPitch = FMath::Lerp(1.0f, IA::ImpactWavMassPitchHi, FMath::Max(Sub.MassT, 0.f));
        IV.Pitch = FMath::Clamp((IA::ImpactWavPitchBase + IA::ImpactWavPitchIntSpan * Intensity + IA::ImpactWavPitchJitter * Rng.NextSigned()) * WavMassPitch,
            IA::ImpactWavPitchMin, IA::ImpactWavPitchMax);
        IV.WavGain = FMath::Clamp(WavLayerGain, 0.f, 1.8f);
        IV.bStereoWav = false;
    }
    else
    {
        IV.Kind = EOneShotKind::ProceduralImpact;
    }

    const float Scrape = Unit(Event.Scrape);
    const float Jitter = 1.f + 0.05f * Rng.NextSigned();
    const float SubVelScale = IA::ImpactSubVelBase + IA::ImpactSubVelSpan * Intensity;
    const float ProcSupport = bHasWav ? IA::ImpactProcSupportWav : 1.0f;
    const IA::FImpactMaterialSpec MatSpec = IA::GetImpactMaterialSpec(Event.Material);
    const float PosMassT = FMath::Max(Sub.MassT, 0.f);

    IV.Duration = FMath::Lerp(MatSpec.DurLightSec, MatSpec.DurHeavySec, PosMassT);
    if (Event.Material == TourSound::EImpactMaterial::CarToCar)
    {
        IV.SubFreq0 = Sub.SubFreq0Hz * Jitter;
        IV.SubFreq1 = Sub.SubFreq1Hz;
        IV.SubDecay = Sub.SubDecay;
    }
    else
    {
        IV.SubFreq0 = FMath::Clamp(MatSpec.SubFreq0RefHz * Sub.FreqRatio, MatSpec.SubFreq0MinHz, MatSpec.SubFreq0MaxHz) * Jitter;
        IV.SubFreq1 = FMath::Clamp(MatSpec.SubFreq1RefHz * FMath::Lerp(1.0f, MatSpec.SubFreq1HeavyMul, PosMassT), MatSpec.SubFreq1MinHz, MatSpec.SubFreq1MaxHz);
        IV.SubDecay = FMath::Clamp(MatSpec.SubDecayRef * Sub.DecayRatio, MatSpec.SubDecayMin, MatSpec.SubDecayMax);
    }
    IV.SubMix = (bHasWav ? MatSpec.SubMixWav : MatSpec.SubMixProc) * SubVelScale * Sub.SubGainScale;
    IV.NoiseMix = MatSpec.NoiseMix * ProcSupport;
    IV.NoiseDecay = MatSpec.NoiseDecay;
    IV.RingFreq1 = MatSpec.RingFreq1Hz * Jitter;
    IV.RingFreq2 = MatSpec.RingFreq2Hz * (1.f + 0.04f * Rng.NextSigned());
    IV.RingDecay = MatSpec.RingDecay;
    IV.RingMix = (MatSpec.RingMixProc > 0.f)
        ? ((bHasWav ? MatSpec.RingMixWav : MatSpec.RingMixProc) * (MatSpec.RingIntBase + (1.f - MatSpec.RingIntBase) * Intensity))
        : 0.f;
    const float EffScrape = (Event.Material == TourSound::EImpactMaterial::HardBarrier)
        ? FMath::Max(Scrape, 0.20f * Intensity) : Scrape;
    IV.ScrapeMix = MatSpec.ScrapeMix * EffScrape * ProcSupport;
    IV.ScrapeDecay = MatSpec.ScrapeDecay;
    IV.BounceDelay = MatSpec.BounceDelaySec;
    IV.BounceMix = MatSpec.BounceMix * SubVelScale;
    IV.CrunchBp.Tune(Rate, MatSpec.CrunchHz, MatSpec.CrunchQ);
    IV.ScrapeBp.Tune(Rate, MatSpec.ScrapeHz, MatSpec.ScrapeQ);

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
    namespace IA = ImpactAcoustics;
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) || !FMath::IsFinite(Event.DistanceM))
        return false;
    const float Intensity = Unit(Event.Intensity);
    if (Intensity <= IA::ImpactMinIntensity) return false;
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

    const float SeverityGain = (IA::PropGainBase + IA::PropGainSpan * FMath::Pow(Intensity, IA::PropGainExp));
    const float BaseGain = SeverityGain * Sp.SpatialGain;
    const float BasePriority = IA::PropPriorityBase + IA::PropPrioritySpan * Intensity;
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
    PV.ReverbSend = FMath::Clamp(NormRevRatio * IA::PropRevScale, IA::PropRevMin, IA::PropRevMax);
    PV.AirCoef = Sp.AirLpCoef;
    PV.bHasProcedural = true;
    PV.Sample = bHasWav ? OptionalWavLayer : nullptr;
    PV.Pitch = FMath::Clamp(0.95f + 0.10f * Intensity + 0.06f * Rng.NextSigned(), 0.86f, 1.18f);
    PV.WavGain = IA::PropWavGain;
    PV.bStereoWav = false;

    const float Jitter = 1.f + 0.08f * Rng.NextSigned();
    const float ProcSupport = bHasWav ? IA::PropProcSupportWav : 1.0f;
    if (Event.Material == TourSound::EPropMaterial::MarkerBoard)
    {
        PV.Duration = IA::PropBoardDurSec;
        PV.SubFreq0 = IA::PropBoardSub0Hz * Jitter;
        PV.SubFreq1 = IA::PropBoardSub1Hz;
        PV.SubDecay = IA::PropBoardSubDecay;
        PV.SubMix = IA::PropBoardSubMix * ProcSupport;
        PV.NoiseMix = IA::PropBoardNoiseMix * ProcSupport;
        PV.NoiseDecay = IA::PropBoardNoiseDecay;
        PV.CrunchBp.Tune(Rate, IA::PropBoardCrunchHz, IA::PropBoardCrunchQ);
    }
    else
    {
        PV.Duration = IA::PropConeDurSec;
        PV.SubFreq0 = IA::PropConeSub0Hz * Jitter;
        PV.SubFreq1 = IA::PropConeSub1Hz;
        PV.SubDecay = IA::PropConeSubDecay;
        PV.SubMix = IA::PropConeSubMix * ProcSupport;
        PV.NoiseMix = IA::PropConeNoiseMix * ProcSupport;
        PV.NoiseDecay = IA::PropConeNoiseDecay;
        PV.BounceDelay = IA::PropConeBounceDelaySec;
        PV.BounceMix = IA::PropConeBounceMix * ProcSupport;
        PV.CrunchBp.Tune(Rate, IA::PropConeCrunchHz, IA::PropConeCrunchQ);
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

    float* RevBufL = Mixer.GetReverbSendBufferL();
    float* RevBufR = Mixer.GetReverbSendBufferR();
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
                    if (bSendRev)
                    {
                        const float RevScale = S.ReverbSend * ImpactBusGain * 1.41421356f;
                        RevBufL[I] += OutL * RevScale;
                        RevBufR[I] += OutR * RevScale;
                    }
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
                const float RevScale = S.ReverbSend * ImpactBusGain * 1.41421356f;
                RevBufL[I] += OutL * RevScale;
                RevBufR[I] += OutR * RevScale;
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
    namespace IA = ImpactAcoustics;
    for (int32 C = 0; C < NumChannels; ++C)
    {
        Channels[C].Reset(IA::ScrapeInitLoopPos[C]);
        Channels[C].PrimaryBp.Tune(Rate, IA::ScrapeInitPrimaryHz[C], 2.2f);
        Channels[C].GritBp.Tune(Rate, IA::ScrapeInitGritHz[C], 1.8f);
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
    namespace IA = ImpactAcoustics;
    const int32 N = FMath::Clamp(Count, 0, TourSound::SubBlockMax);
    if (N <= 0) return;

    const float SubDt = Dt * float(N);
    const float InvN = 1.f / float(N);
    const float AttackStep = ComputeTauEnvCoef(SubDt, IA::ScrapeAttackTauSec);
    const float ReleaseStep = ComputeTauEnvCoef(SubDt, IA::ScrapeReleaseTauSec);
    FAudioBusStrip& ImpBus = Mixer.Bus(TourSound::EAudioBus::ImpactsAndScrapes);
    float* RevBufL = Mixer.GetReverbSendBufferL();
    float* RevBufR = Mixer.GetReverbSendBufferR();

    for (int32 C = 0; C < NumChannels; ++C)
    {
        const TourSound::FScrapeContactState& In = Contacts[C];
        FScrapeChannelState& Ch = Channels[C];

        const float RawIntensity = (In.bActive && FMath::IsFinite(In.Intensity)) ? Unit(In.Intensity) : 0.f;
        const float RawSpeed = FMath::IsFinite(In.SpeedMps) ? FMath::Clamp(In.SpeedMps, 0.f, IA::ScrapeMaxSpeedMps) : 0.f;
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
        if (bIsFloorSkid)
        {
            const bool bContactNow = (TargetEnv > 0.015f);
            if (bContactNow && !Ch.bWasContactActive)
            {
                Ch.InitialSlapEnv = FMath::Clamp(TargetEnv * 1.15f, 0.25f, 1.20f);
                Ch.InitialSlapTime = 0.f;
                Ch.InitialSlapPeak = FMath::Clamp(RawSpeed / IA::ScrapeSpeedRefMps, 0.45f, 1.35f);
            }
            Ch.bWasContactActive = bContactNow;
        }

        const float ChanAtk = bIsFloorSkid ? ComputeTauEnvCoef(SubDt, IA::FloorSkidAttackTauSec) : AttackStep;
        const float ChanRel = bIsFloorSkid ? ComputeTauEnvCoef(SubDt, IA::FloorSkidReleaseTauSec) : ReleaseStep;
        const float StepCoef = (TargetEnv > Ch.Env) ? ChanAtk : ChanRel;
        Ch.Env += StepCoef * (TargetEnv - Ch.Env);
        if (Ch.Env < IA::ScrapeSilenceEnvFloor && TargetEnv <= 0.f && Ch.InitialSlapEnv <= 1e-4f)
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

        const IA::FScrapeMaterialFilterSpec FilterSpec = IA::GetScrapeMaterialFilter(bIsFloorSkid, Ch.Material);
        if (!Ch.bFilterTuned || Ch.TunedMaterial != Ch.Material)
        {
            Ch.TunedMaterial = Ch.Material;
            Ch.bFilterTuned = true;
            const float SideDetune = (!bIsFloorSkid && Ch.Material == TourSound::EImpactMaterial::HardBarrier
                && C == static_cast<int32>(TourSound::EScrapeChannel::RightWall))
                ? IA::ScrapeRightWallDetune : 1.0f;
            Ch.PrimaryBp.Tune(Rate, FilterSpec.PrimaryHz * SideDetune, FilterSpec.PrimaryQ);
            Ch.GritBp.Tune(Rate, FilterSpec.GritHz * SideDetune, FilterSpec.GritQ);
        }

        // Evaluate via Unified Dual-Anchor Spatializer.
        FSpatialSourceParams SpParams;
        SpParams.DistanceM = FMath::IsFinite(In.DistanceM) ? FMath::Max(In.DistanceM, 0.5f) : 2.f;
        SpParams.Pan = FMath::IsFinite(In.Pan) ? FMath::Clamp(In.Pan, -1.f, 1.f) : 0.f;
        SpParams.HoodTrim = HoodTrim;
        SpParams.FarTrim = FarTrim;
        SpParams.Category = ESpatialCategory::Scrape;
        const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);

        const float SpeedBoost = IA::ScrapeSpeedBoostBase + IA::ScrapeSpeedBoostSpan * Unit(Ch.SpeedMps / IA::ScrapeSpeedRefMps);
        const float BaseScale = bIsFloorSkid ? IA::FloorSkidBaseScale : IA::WallScrapeBaseScale;
        const float Level = Ch.Env * SpeedBoost * BaseScale;
        const float TargetGainL = Level * Sp.GainL;
        const float TargetGainR = Level * Sp.GainR;
        const float TargetRev = Level * Sp.ReverbSend * (bIsFloorSkid ? IA::FloorSkidRevScale : IA::WallScrapeRevScale) * ImpactBusGain;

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
            ? FMath::Clamp(IA::FloorPitchBase + IA::FloorPitchSpan * Unit(Ch.SpeedMps / IA::FloorPitchSpeedRefMps), IA::FloorPitchMin, IA::FloorPitchMax)
            : FMath::Clamp(IA::WallPitchBase + IA::WallPitchSpan * Unit(Ch.SpeedMps / IA::WallPitchSpeedRefMps), IA::WallPitchMin, IA::WallPitchMax);
        const double LoopStep = bHasLoop ? (double(Pitch) * (double(LoopWav->SampleRate) / double(Rate))) : 0.0;

        const float GrainLpCoef = ComputeOnePoleLpCoef(Rate, IA::ScrapeGrainBaseHz + IA::ScrapeGrainSpeedSlope * Ch.SpeedMps);
        const float MatBright = FilterSpec.BrightMul;
        const float ProcBlend = bHasLoop ? IA::ScrapeProcBlendWithWav : 1.0f;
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
                const float RevSlap = OutSlap * 0.14f * ImpactBusGain;
                RevBufL[I] += Ch.AirLpL * GRev * (Sp.SpatialGain > 1e-5f ? (Sp.GainL / Sp.SpatialGain) : 0.707f) + RevSlap;
                RevBufR[I] += Ch.AirLpR * GRev * (Sp.SpatialGain > 1e-5f ? (Sp.GainR / Sp.SpatialGain) : 0.707f) + RevSlap;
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
    namespace IA = ImpactAcoustics;
    if (Event.Kind == TourSound::EStartToneKind::RedLightBeep)
    {
        AttackS = IA::RedLightAttackSec;
        HoldS = IA::RedLightHoldSec;
        ReleaseS = IA::RedLightReleaseSec;
        DurationS = AttackS + HoldS + ReleaseS;
        BaseFreqHz = IA::RedLightBaseHz;
        HarmFreqHz = IA::RedLightHarmHz;
        BaseWeight = IA::RedLightBaseW;
        HarmWeight = IA::RedLightHarmW;
        Amplitude = IA::RedLightAmp;
    }
    else if (Event.Kind == TourSound::EStartToneKind::CheckeredFlag)
    {
        ChordNoteCount = 3;
        NoteStartS[0] = 0.000f; NoteDurS[0] = 0.320f; NoteFreqHz[0] = IA::NoteE5Hz; NoteGain[0] = 0.30f;
        NoteStartS[1] = 0.095f; NoteDurS[1] = 0.320f; NoteFreqHz[1] = IA::NoteB5Hz; NoteGain[1] = 0.32f;
        NoteStartS[2] = 0.190f; NoteDurS[2] = 0.330f; NoteFreqHz[2] = IA::NoteE6Hz; NoteGain[2] = 0.36f;
        DurationS = 0.530f;
        Amplitude = 0.44f;
    }
    else if (Event.Kind == TourSound::EStartToneKind::NewBestLap)
    {
        ChordNoteCount = 2;
        NoteStartS[0] = 0.000f; NoteDurS[0] = 0.160f; NoteFreqHz[0] = IA::NoteA5Hz; NoteGain[0] = 0.24f;
        NoteStartS[1] = 0.085f; NoteDurS[1] = 0.185f; NoteFreqHz[1] = IA::NoteE6Hz; NoteGain[1] = 0.28f;
        DurationS = 0.275f;
        Amplitude = 0.36f;
    }
    else
    {
        AttackS = IA::LightsOutAttackSec;
        HoldS = IA::LightsOutHoldSec;
        ReleaseS = IA::LightsOutReleaseSec;
        DurationS = AttackS + HoldS + ReleaseS;
        BaseFreqHz = IA::LightsOutBaseHz;
        HarmFreqHz = IA::LightsOutHarmHz;
        BaseWeight = IA::LightsOutBaseW;
        HarmWeight = IA::LightsOutHarmW;
        Amplitude = IA::LightsOutAmp;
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
