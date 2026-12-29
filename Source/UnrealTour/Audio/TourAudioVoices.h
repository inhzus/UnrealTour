#pragma once

#include "CoreMinimal.h"
#include "TourAudioTypes.h"
#include "TourAudioBank.h"
#include "TourAudioDsp.h"
#include "TourAudioSpatial.h"
#include "TourAudioBus.h"

namespace TourAudio
{
enum class EOneShotKind : uint8
{
    WavOnly = 0,
    ProceduralImpact = 1,
    HybridWavAndSub = 2,
    PropImpact = 3
};

// 12-Voice Hybrid WAV + Procedural Priority-Stealing One-Shot Pool (zero runtime heap alloc).
// Replaces oldest-cursor stealing with priority/loudness stealing and supports layered
// WAV + procedural sub-thump impacts for Stage 3.
class FHybridOneShotPool
{
public:
    static constexpr int32 MaxVoices = 12;

    void Init(float SampleRate);
    void Reset();

    // Trigger a stereo or mono WAV one-shot routed to TargetBus with priority-stealing.
    // Wave 1 Channel E: when bPreFilterEgoExhaust is true, the voice renders into RenderEgoExhaustPreFilterSubBlock
    // BEFORE Formants -> ExhaustLp -> CabinLp/RearExhaustHoodAtten -> FirConvolver -> WallSlapback!
    bool TriggerWav(
        const TourSound::FSample& Sample,
        TourSound::EAudioBus TargetBus,
        float Pitch,
        float Gain,
        float BasePriority,
        bool bStereo = true,
        float PanL = 0.70710678f,
        float PanR = 0.70710678f,
        float ReverbSend = 0.f,
        bool bPreFilterEgoExhaust = false);

    // Trigger a material-aware collision impact (pure procedural or hybrid WAV + procedural sub-thump).
    bool TriggerImpact(
        const TourSound::FImpactEvent& Event,
        float HoodTrim,
        float FarTrim,
        FRng& Rng,
        const TourSound::FSample* OptionalWavLayer = nullptr,
        float WavLayerGain = 1.05f);

    // Trigger a knockable-prop impact (Cone / MarkerBoard / PlasticBarrier / Debris).
    bool TriggerPropImpact(
        const TourSound::FPropImpactEvent& Event,
        float HoodTrim,
        float FarTrim,
        FRng& Rng,
        const TourSound::FSample* OptionalWavLayer = nullptr);

    // Wave 1 Channel E: Render active pre-filter Ego exhaust one-shots into OutL/OutR (zero heap alloc).
    bool HasActivePreFilterEgo() const;
    void RenderEgoExhaustPreFilterSubBlock(float* RESTRICT OutL, float* RESTRICT OutR, int32 Count);

    void RenderSubBlock(FAudioMixerGraph& Mixer, int32 Count, float EgoHoodTrim, float ImpactBusGain, FRng& Rng);

    int32 GetActiveCount() const;
    int32 GetActiveCountForBus(TourSound::EAudioBus Bus) const;
    uint64 GetTriggerCount() const { return TriggerCount; }
    uint64 GetStealCount() const { return StealCount; }
    uint64 GetDropCount() const { return DropCount; }

private:
    struct FVoiceSlot
    {
        bool bActive = false;
        EOneShotKind Kind = EOneShotKind::WavOnly;
        TourSound::EAudioBus TargetBus = TourSound::EAudioBus::EgoPowertrain;
        float BasePriority = 0.5f;
        float Gain = 0.f;
        float PanL = 0.70710678f;
        float PanR = 0.70710678f;
        float ReverbSend = 0.f;
        bool bStereoWav = true;
        bool bPreFilterEgoExhaust = false;

        // Optional WAV layer (WavOnly or HybridWavAndSub).
        const TourSound::FSample* Sample = nullptr;
        double Cursor = 0.0;
        float Pitch = 1.f;
        float WavGain = 1.f;

        // Optional procedural impact/sub-thump layer.
        bool bHasProcedural = false;
        TourSound::EImpactMaterial Material = TourSound::EImpactMaterial::CarToCar;
        float Time = 0.f;
        float Duration = 0.f;
        float AirCoef = 0.5f;
        float AirLp = 0.f;
        float SubPhase = 0.f, RingPhase1 = 0.f, RingPhase2 = 0.f;
        float SubFreq0 = 120.f, SubFreq1 = 42.f, SubDecay = 18.f, SubMix = 0.68f;
        float RingFreq1 = 430.f, RingFreq2 = 1180.f, RingDecay = 8.f, RingMix = 0.f;
        float NoiseDecay = 22.f, NoiseMix = 0.f, ScrapeMix = 0.f, ScrapeDecay = 7.f;
        float BounceDelay = 0.f, BounceMix = 0.f;
        TourSound::FBand CrunchBp;
        TourSound::FBand ScrapeBp;
        // Last rendered stereo contribution used for click-free 3 ms voice-steal fade-out.
        float LastOutL = 0.f;
        float LastOutR = 0.f;

        float EffectivePriority() const;
    };

    // Fixed-size 3 ms soft fade-out tail for stolen voices (zero runtime heap alloc, zero hard-steal clicks).
    static constexpr int32 MaxStealFades = 6;
    struct FStealFade
    {
        bool bActive = false;
        bool bUseWav = false;
        bool bStereoWav = true;
        bool bPreFilterEgoExhaust = false;
        TourSound::EAudioBus TargetBus = TourSound::EAudioBus::EgoPowertrain;
        const TourSound::FSample* Sample = nullptr;
        double Cursor = 0.0;
        float Pitch = 1.f;
        float Gain = 0.f;
        float PanL = 0.70710678f;
        float PanR = 0.70710678f;
        float FallbackL = 0.f;
        float FallbackR = 0.f;
        float Time = 0.f;
        static constexpr float FadeDurS = 0.003f; // 3 ms C1 raised-cosine fade-out
    };

    void EnqueueStealFade(const FVoiceSlot& Victim);
    int32 AcquireSlot(float IncomingScore);

    FVoiceSlot Slots[MaxVoices];
    FStealFade StealFades[MaxStealFades];
    float Rate = 48000.f;
    float Dt = 1.f / 48000.f;
    uint64 TriggerCount = 0;
    uint64 StealCount = 0;
    uint64 DropCount = 0;
};

// 4-Channel Continuous Contact Scrape Pool (LeftWall, RightWall, DoorRub, UnderbodyFloorSkid).
// Zero-allocation lock-free persistent channels blending seamless periodic scrape WAV loops
// with velocity- & material-modulated DSP chatter/filtration.
class FContinuousScrapePool
{
public:
    static constexpr int32 NumChannels = TourSound::MaxScrapeChannels;

    void Init(float SampleRate, const TourSound::FSampleBank* InBank = nullptr);
    void Reset();

    void RenderSubBlock(
        const TourSound::FScrapeContactState (&Contacts)[NumChannels],
        float HoodTrim,
        float FarTrim,
        float ImpactBusGain,
        FAudioMixerGraph& Mixer,
        int32 Count,
        FRng& Rng);

    int32 GetActiveCount() const;

private:
    struct FScrapeChannelState
    {
        bool bActive = false;
        bool bFilterTuned = false;
        TourSound::EImpactMaterial Material = TourSound::EImpactMaterial::HardBarrier;
        TourSound::EImpactMaterial TunedMaterial = TourSound::EImpactMaterial::HardBarrier;
        float Env = 0.f;
        float SpeedMps = 0.f;
        float PrevGainL = 0.f;
        float PrevGainR = 0.f;
        float PrevRevSend = 0.f;
        float AirLpL = 0.f;
        float AirLpR = 0.f;
        float GrainNoiseLp = 0.f;
        double LoopPos = 0.0;
        TourSound::FBand PrimaryBp;
        TourSound::FBand GritBp;

        // Audio 1.2 Pillar 2: Titanium splitter / skid-block 1-12 ms crisp initial slap transient.
        bool bWasContactActive = false;
        float InitialSlapEnv = 0.f;
        float InitialSlapTime = 0.f;
        float InitialSlapPeak = 0.f;
        TourSound::FBand SlapMetalBp;
        TourSound::FBand SlapPlankBp;

        void Reset(double InitialLoopPos);
    };

    const TourSound::FSample* SelectScrapeLoop(int32 ChannelIdx, TourSound::EImpactMaterial Material) const;

    const TourSound::FSampleBank* Bank = nullptr;
    FScrapeChannelState Channels[NumChannels];
    float Rate = 48000.f;
    float Dt = 1.f / 48000.f;
};

// Procedural FIA standing-start cue voice (660 Hz red-light beep / 1320 Hz lights-out GO chime)
// routed to UIAndRaceSignals (post-vehicle-limiter).
class FStartToneVoice
{
public:
    void Init(float SampleRate);
    void Reset();
    void Trigger(const TourSound::FStartToneEvent& Event);
    void RenderSubBlock(FAudioMixerGraph& Mixer, int32 Count);
    bool IsActive() const { return bActive; }

private:
    float Rate = 48000.f;
    float Dt = 1.f / 48000.f;
    bool bActive = false;
    TourSound::EStartToneKind Kind = TourSound::EStartToneKind::None;
    float Time = 0.f;
    float AttackS = 0.003f;
    float HoldS = 0.110f;
    float ReleaseS = 0.035f;
    float DurationS = 0.148f;
    float BaseFreqHz = 660.f;
    float HarmFreqHz = 1320.f;
    float BaseWeight = 0.82f;
    float HarmWeight = 0.18f;
    float Amplitude = 0.36f;
    float Gain = 0.85f;
    double Phase1 = 0.0;
    double Phase2 = 0.0;
    // Multi-note broadcast chord state (CheckeredFlag / NewBestLap; zero heap alloc).
    static constexpr int32 MaxChordNotes = 3;
    int32 ChordNoteCount = 0;
    float NoteStartS[MaxChordNotes] = {0.f, 0.f, 0.f};
    float NoteDurS[MaxChordNotes] = {0.f, 0.f, 0.f};
    float NoteFreqHz[MaxChordNotes] = {0.f, 0.f, 0.f};
    float NoteGain[MaxChordNotes] = {0.f, 0.f, 0.f};
    double NotePhase[MaxChordNotes] = {0.0, 0.0, 0.0};
    double NoteHarmPhase[MaxChordNotes] = {0.0, 0.0, 0.0};
};
}
