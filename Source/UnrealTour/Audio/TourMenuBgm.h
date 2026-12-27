#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "Containers/TripleBuffer.h"
#include "TourMenuBgm.generated.h"

namespace TourSound
{
// Immutable stereo PCM track loaded once from Content/Audio/Music/menu_bgm_showroom.wav.
struct UNREALTOUR_API FMenuBgmTrack
{
    TArray<float> Left;
    TArray<float> Right;
    int32 SampleRate = 48000;
    int32 NumFrames = 0;
    bool bLoaded = false;

    double DurationSeconds() const
    {
        return (bLoaded && SampleRate > 0) ? (double(NumFrames) / double(SampleRate)) : 0.0;
    }

    static FString DefaultTrackPath();
    static void StartAsyncPrewarm();
    static bool IsPrewarmReady();
    static TSharedPtr<const FMenuBgmTrack, ESPMode::ThreadSafe> TryGetLoaded();
    static TSharedRef<const FMenuBgmTrack, ESPMode::ThreadSafe> Get();
};

// GameThread -> AudioThread control snapshot (triple-buffered, lock-free).
struct FMenuBgmFrame
{
    bool bMenuActive = false;
    float MasterGain = 1.0f;
    float MusicGain = 1.0f;
    uint32 ResetId = 0;
};

// AudioThread -> GameThread telemetry snapshot (triple-buffered, lock-free).
struct FMenuBgmStatus
{
    float FadeEnvelope = 0.0f;
    float EffectiveGain = 0.0f;
    double PlaybackCursorSec = 0.0;
    bool bTrackLoaded = false;
    bool bSilent = true;
};

// Pure deterministic stereo seamless-loop menu BGM voice.
// Zero UObject / World / AudioDevice dependency so lifecycle, fade curves, loop
// continuity, and silence guarantees are directly unit-testable headlessly.
class UNREALTOUR_API FMenuBgmVoice
{
public:
    static constexpr float FadeInSeconds = 1.05f;
    static constexpr float FadeOutSeconds = 0.65f;
    static constexpr float GainSmoothSeconds = 0.030f;
    static constexpr float SilenceThreshold = 1.0e-5f;

    explicit FMenuBgmVoice(float InSampleRate);
    FMenuBgmVoice(float InSampleRate, TSharedPtr<const FMenuBgmTrack, ESPMode::ThreadSafe> InTrack);

    void Render(const FMenuBgmFrame& Target, float* OutStereo, int32 NumFrames);

    FMenuBgmStatus GetStatus() const { return Status; }
    float GetFadeEnvelope() const { return Status.FadeEnvelope; }
    float GetEffectiveGain() const { return Status.EffectiveGain; }
    double GetPlaybackCursorSec() const { return Status.PlaybackCursorSec; }
    bool IsSilent() const { return Status.bSilent; }
    bool HasTrack() const { return Track.IsValid() && Track->bLoaded && Track->NumFrames >= 16; }

    // Set cursor explicitly (in frames) for deterministic wrap-boundary verification in tests.
    void SetCursorFrameForTest(double FrameIndex);

private:
    static FORCEINLINE float SmoothStep01(float T)
    {
        const float X = FMath::Clamp(T, 0.0f, 1.0f);
        return X * X * (3.0f - 2.0f * X);
    }

    TSharedPtr<const FMenuBgmTrack, ESPMode::ThreadSafe> Track;
    float SampleRate = 48000.0f;
    float Dt = 1.0f / 48000.0f;
    double Cursor = 0.0;
    float FadeProgress = 0.0f;
    float SmoothedGain = 1.0f;
    bool bGainInitialized = false;
    uint32 LastResetId = 0;
    FMenuBgmStatus Status;
};
} // namespace TourSound

// Non-spatial 2D Main Menu showroom background music synth component.
// Strictly inactive / destroyed during on-track racing, countdown, finish, spectate, and pause.
UCLASS()
class UNREALTOUR_API UTourMenuBgmComponent : public USynthComponent
{
    GENERATED_BODY()

public:
    UTourMenuBgmComponent(const FObjectInitializer& Init);

    void Publish(bool bMenuActive, float MasterGain, float MusicGain);
    void PublishFromCvars(bool bMenuActive, bool bUseOverrideGains = false,
        float OverrideMasterGain = 1.0f, float OverrideMusicGain = 1.0f);
    void ResetPlayback();
    TourSound::FMenuBgmStatus GetStatus() const;
    bool IsFullySilent() const;

private:
    virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& Params) override;

    TSharedRef<TTripleBuffer<TourSound::FMenuBgmFrame>, ESPMode::ThreadSafe> Frames;
    TSharedRef<TTripleBuffer<TourSound::FMenuBgmStatus>, ESPMode::ThreadSafe> StatusBuffer;
    uint32 ResetId = 0;
};
