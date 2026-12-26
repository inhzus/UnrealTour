#include "TourAudioComponent.h"
#include "AudioMixerBlueprintLibrary.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"

namespace TourSound
{
static TAutoConsoleVariable<float> MasterGain(TEXT("tour.Audio.Master"), 1.f, TEXT("Driving mix gain [0,1]"));
static TAutoConsoleVariable<float> EngineGain(TEXT("tour.Audio.Engine"), 1.f, TEXT("Virtual engine gain [0,1]"));
static TAutoConsoleVariable<float> WindGain(TEXT("tour.Audio.Wind"), 1.f, TEXT("Air rush gain [0,1]"));
static TAutoConsoleVariable<float> TireGain(TEXT("tour.Audio.Tires"), 1.f, TEXT("Tire and surface gain [0,1]"));
static TAutoConsoleVariable<float> BrakeGain(TEXT("tour.Audio.Brakes"), 1.f, TEXT("Brakes and assists bus gain [0,1]"));
static TAutoConsoleVariable<float> AmbienceGain(TEXT("tour.Audio.Ambience"), 1.f, TEXT("Track ambience/reverb bus gain [0,1]"));
static TAutoConsoleVariable<float> RivalGain(TEXT("tour.Audio.Rivals"), 1.0f, TEXT("Multi-car spatial rival gain [0,1]"));
static TAutoConsoleVariable<float> ImpactGain(TEXT("tour.Audio.Impacts"), 0.90f, TEXT("Collision impact & scrape SFX gain [0,1]"));
static TAutoConsoleVariable<float> StartLightsGain(TEXT("tour.Audio.StartLights"), 0.85f, TEXT("Standing start lights cue gain [0,1]"));
static TAutoConsoleVariable<int32> DebugMetersCvar(TEXT("tour.Audio.DebugMeters"), 0,
    TEXT("Log 8-bus RMS/peak/momentary LUFS, voice steals, and block CPU us (0=off, 1=1Hz summary)"));

class FGenerator final : public ISoundGenerator
{
public:
    FGenerator(float Rate,
        TSharedRef<TTripleBuffer<FFrame>, ESPMode::ThreadSafe> InFrames,
        TSharedRef<TTripleBuffer<FAudioMetersSnapshot>, ESPMode::ThreadSafe> InMeters)
        : Voice(Rate), Frames(InFrames), Meters(InMeters) {}

    virtual int32 OnGenerateAudio(float* Output, int32 Samples) override
    {
        Voice.Render(Frames->SwapAndRead(), Output, Samples / 2);
        if (Samples % 2) Output[Samples - 1] = 0.f;
        Meters->WriteAndSwap(Voice.GetBusMetersSnapshot());
        return Samples;
    }

    virtual int32 GetNumChannels() const override { return 2; }

private:
    FVoice Voice;
    TSharedRef<TTripleBuffer<FFrame>, ESPMode::ThreadSafe> Frames;
    TSharedRef<TTripleBuffer<FAudioMetersSnapshot>, ESPMode::ThreadSafe> Meters;
};
}

UTourAudioComponent::UTourAudioComponent(const FObjectInitializer& Init)
    : Super(Init),
      Frames(MakeShared<TTripleBuffer<TourSound::FFrame>, ESPMode::ThreadSafe>()),
      Meters(MakeShared<TTripleBuffer<TourSound::FAudioMetersSnapshot>, ESPMode::ThreadSafe>())
{
    NumChannels = 2;
    bAllowSpatialization = false;
    bIsUISound = false;
    bAutoActivate = false;
}

ISoundGeneratorPtr UTourAudioComponent::CreateSoundGenerator(const FSoundGeneratorInitParams& Params)
{
    return MakeShared<TourSound::FGenerator, ESPMode::ThreadSafe>(Params.SampleRate, Frames, Meters);
}

TourSound::FAudioMetersSnapshot UTourAudioComponent::GetBusMetersSnapshot() const
{
    return Meters->SwapAndRead();
}

void UTourAudioComponent::TriggerImpact(TourSound::FImpactEvent Event)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) ||
        !FMath::IsFinite(Event.DistanceM) || !FMath::IsFinite(Event.Scrape))
        return;
    Event.Intensity = FMath::Clamp(Event.Intensity, 0.f, 1.f);
    Event.Pan = FMath::Clamp(Event.Pan, -1.f, 1.f);
    Event.DistanceM = FMath::Max(Event.DistanceM, 0.f);
    Event.Scrape = FMath::Clamp(Event.Scrape, 0.f, 1.f);
    if (Event.Intensity <= 0.01f) return;
    Event.EventId = ++NextImpactEventId;
    RecentImpacts[NextImpactSlot] = Event;
    NextImpactSlot = (NextImpactSlot + 1) % TourSound::MaxImpactEvents;
    RecentImpactCount = FMath::Min(RecentImpactCount + 1, TourSound::MaxImpactEvents);
}

void UTourAudioComponent::TriggerPropImpact(TourSound::FPropImpactEvent Event)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) || !FMath::IsFinite(Event.DistanceM))
        return;
    Event.Intensity = FMath::Clamp(Event.Intensity, 0.f, 1.f);
    Event.Pan = FMath::Clamp(Event.Pan, -1.f, 1.f);
    Event.DistanceM = FMath::Max(Event.DistanceM, 0.f);
    if (Event.Intensity <= 0.01f) return;
    Event.EventId = ++NextPropImpactEventId;
    RecentPropImpacts[NextPropImpactSlot] = Event;
    NextPropImpactSlot = (NextPropImpactSlot + 1) % TourSound::MaxPropImpactEvents;
    RecentPropImpactCount = FMath::Min(RecentPropImpactCount + 1, TourSound::MaxPropImpactEvents);
}

void UTourAudioComponent::TriggerStartTone(TourSound::EStartToneKind Kind, uint8 LightIndex, float Gain)
{
    if (Kind == TourSound::EStartToneKind::None || !FMath::IsFinite(Gain))
        return;
    const float ClampedGain = FMath::Clamp(Gain, 0.f, 1.f);
    if (ClampedGain <= 0.001f)
        return;
    LastStartToneEvent.EventId = ++NextStartToneEventId;
    LastStartToneEvent.Kind = Kind;
    LastStartToneEvent.LightIndex = LightIndex;
    LastStartToneEvent.Gain = ClampedGain;
}

void UTourAudioComponent::Publish(TourSound::FFrame Frame)
{
    Frame.ResetId = ResetId;
    Frame.Master = FMath::Clamp(TourSound::MasterGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Engine = FMath::Clamp(TourSound::EngineGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Wind = FMath::Clamp(TourSound::WindGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Tires = FMath::Clamp(TourSound::TireGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Brakes = FMath::Clamp(TourSound::BrakeGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Ambience = FMath::Clamp(TourSound::AmbienceGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Rivals = FMath::Clamp(TourSound::RivalGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.Impacts = FMath::Clamp(TourSound::ImpactGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.StartLights = FMath::Clamp(TourSound::StartLightsGain.GetValueOnGameThread(), 0.f, 1.f);
    Frame.NumImpacts = uint8(RecentImpactCount);
    for (int32 I = 0; I < RecentImpactCount; ++I)
    {
        const int32 Idx = (NextImpactSlot - RecentImpactCount + I + TourSound::MaxImpactEvents) % TourSound::MaxImpactEvents;
        Frame.ImpactEvents[I] = RecentImpacts[Idx];
    }
    Frame.NumPropImpacts = uint8(RecentPropImpactCount);
    for (int32 I = 0; I < RecentPropImpactCount; ++I)
    {
        const int32 Idx = (NextPropImpactSlot - RecentPropImpactCount + I + TourSound::MaxPropImpactEvents) % TourSound::MaxPropImpactEvents;
        Frame.PropImpactEvents[I] = RecentPropImpacts[Idx];
    }
    Frame.StartToneEvent = LastStartToneEvent;
    Frames->WriteAndSwap(Frame);

    if (TourSound::DebugMetersCvar.GetValueOnGameThread() > 0)
    {
        const double Now = GetWorld() ? GetWorld()->GetTimeSeconds() : FPlatformTime::Seconds();
        if (Now - LastDebugMetersLogTime >= 1.0)
        {
            LastDebugMetersLogTime = Now;
            const TourSound::FAudioMetersSnapshot Snap = GetBusMetersSnapshot();
            UE_LOG(LogTemp, Display,
                TEXT("AUDIO METERS Master=%.1f LUFS (pk %.3f/%.3f lim=%.2f) | Ego=%.1f Riv=%.1f Tire=%.1f Brk=%.1f Imp=%.1f Wind=%.1f Amb=%.1f UI=%.1f LUFS | CPU=%.1f us (avg %.1f pk %.1f) | Rivals=%d(%dH) OneShots=%d Steals=%llu Scrapes=%d MudCarve=%.1fdB"),
                Snap.Master.MomentaryLufs, Snap.Master.PeakL, Snap.Master.PeakR, Snap.MasterLimiterGain,
                Snap.Bus[0].MomentaryLufs, Snap.Bus[1].MomentaryLufs, Snap.Bus[2].MomentaryLufs,
                Snap.Bus[3].MomentaryLufs, Snap.Bus[4].MomentaryLufs, Snap.Bus[5].MomentaryLufs,
                Snap.Bus[6].MomentaryLufs, Snap.Bus[7].MomentaryLufs,
                Snap.LastBlockCpuUs, Snap.AvgBlockCpuUs, Snap.PeakBlockCpuUs,
                Snap.ActiveRivals, Snap.ActiveHeroRivals, Snap.ActiveOneShots,
                static_cast<unsigned long long>(Snap.OneShotSteals), Snap.ActiveScrapes, Snap.LastMudCarveDb);
        }
    }

#if !UE_BUILD_SHIPPING
    // Explicit opt-in only. The unattended probe exits after nine seconds.
    if (RecordSeconds == 0.f)
    {
        const TCHAR* Args = FCommandLine::Get();
        if (FParse::Param(Args, TEXT("TourAudioPreview")) && FParse::Param(Args, TEXT("TourProbe"))
            && FParse::Param(Args, TEXT("DeterministicAudio")))
            UAudioMixerBlueprintLibrary::StartRecordingOutput(this, 9.f);
        else RecordSeconds = -1.f;
    }
    if (RecordSeconds >= 0.f)
    {
        RecordSeconds += GetWorld()->GetDeltaSeconds();
        if (RecordSeconds >= 8.8f)
        {
            UAudioMixerBlueprintLibrary::StopRecordingOutput(this, EAudioRecordingExportType::WavFile,
                TEXT("SU7-Probe"), TEXT(""));
            RecordSeconds = -1.f;
        }
    }
#endif
}
