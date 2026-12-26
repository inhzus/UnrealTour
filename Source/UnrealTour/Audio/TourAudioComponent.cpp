#include "TourAudioComponent.h"
#include "AudioMixerBlueprintLibrary.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"

namespace TourSound
{
static TAutoConsoleVariable<float> MasterGain(TEXT("tour.Audio.Master"),1.f,TEXT("Driving mix gain [0,1]"));
static TAutoConsoleVariable<float> EngineGain(TEXT("tour.Audio.Engine"),1.f,TEXT("Virtual engine gain [0,1]"));
static TAutoConsoleVariable<float> WindGain(TEXT("tour.Audio.Wind"),1.f,TEXT("Air rush gain [0,1]"));
static TAutoConsoleVariable<float> TireGain(TEXT("tour.Audio.Tires"),1.f,TEXT("Tire and surface gain [0,1]"));
static TAutoConsoleVariable<float> RivalGain(TEXT("tour.Audio.Rivals"),0.78f,TEXT("Multi-car spatial rival gain [0,1]"));
static TAutoConsoleVariable<float> ImpactGain(TEXT("tour.Audio.Impacts"),0.90f,TEXT("Collision impact SFX gain [0,1]"));
static TAutoConsoleVariable<float> StartLightsGain(TEXT("tour.Audio.StartLights"),0.85f,TEXT("Standing start lights cue gain [0,1]"));

class FGenerator final : public ISoundGenerator
{
public:
    FGenerator(float Rate, TSharedRef<TTripleBuffer<FFrame>,ESPMode::ThreadSafe> InFrames)
        : Voice(Rate), Frames(InFrames) {}

    virtual int32 OnGenerateAudio(float* Output, int32 Samples) override
    {
        Voice.Render(Frames->SwapAndRead(),Output,Samples/2);
        if (Samples%2) Output[Samples-1]=0.f;
        return Samples;
    }

    virtual int32 GetNumChannels() const override { return 2; }

private:
    FVoice Voice;
    TSharedRef<TTripleBuffer<FFrame>,ESPMode::ThreadSafe> Frames;
};
}

UTourAudioComponent::UTourAudioComponent(const FObjectInitializer& Init)
    : Super(Init), Frames(MakeShared<TTripleBuffer<TourSound::FFrame>,ESPMode::ThreadSafe>())
{
    NumChannels=2;
    bAllowSpatialization=false;
    bIsUISound=false;
    bAutoActivate=false;
}

ISoundGeneratorPtr UTourAudioComponent::CreateSoundGenerator(const FSoundGeneratorInitParams& Params)
{
    return MakeShared<TourSound::FGenerator,ESPMode::ThreadSafe>(Params.SampleRate,Frames);
}

void UTourAudioComponent::TriggerImpact(TourSound::FImpactEvent Event)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) ||
        !FMath::IsFinite(Event.DistanceM) || !FMath::IsFinite(Event.Scrape))
        return;
    Event.Intensity=FMath::Clamp(Event.Intensity,0.f,1.f);
    Event.Pan=FMath::Clamp(Event.Pan,-1.f,1.f);
    Event.DistanceM=FMath::Max(Event.DistanceM,0.f);
    Event.Scrape=FMath::Clamp(Event.Scrape,0.f,1.f);
    if (Event.Intensity<=0.01f) return;
    Event.EventId=++NextImpactEventId;
    RecentImpacts[NextImpactSlot]=Event;
    NextImpactSlot=(NextImpactSlot+1)%TourSound::MaxImpactEvents;
    RecentImpactCount=FMath::Min(RecentImpactCount+1,TourSound::MaxImpactEvents);
}

void UTourAudioComponent::TriggerStartTone(TourSound::EStartToneKind Kind, uint8 LightIndex, float Gain)
{
    if (Kind==TourSound::EStartToneKind::None || !FMath::IsFinite(Gain))
        return;
    const float ClampedGain=FMath::Clamp(Gain,0.f,1.f);
    if (ClampedGain<=.001f)
        return;
    LastStartToneEvent.EventId=++NextStartToneEventId;
    LastStartToneEvent.Kind=Kind;
    LastStartToneEvent.LightIndex=LightIndex;
    LastStartToneEvent.Gain=ClampedGain;
}

void UTourAudioComponent::Publish(TourSound::FFrame Frame)
{
    Frame.ResetId=ResetId;
    Frame.Master=FMath::Clamp(TourSound::MasterGain.GetValueOnGameThread(),0.f,1.f);
    Frame.Engine=FMath::Clamp(TourSound::EngineGain.GetValueOnGameThread(),0.f,1.f);
    Frame.Wind=FMath::Clamp(TourSound::WindGain.GetValueOnGameThread(),0.f,1.f);
    Frame.Tires=FMath::Clamp(TourSound::TireGain.GetValueOnGameThread(),0.f,1.f);
    Frame.Rivals=FMath::Clamp(TourSound::RivalGain.GetValueOnGameThread(),0.f,1.f);
    Frame.Impacts=FMath::Clamp(TourSound::ImpactGain.GetValueOnGameThread(),0.f,1.f);
    Frame.StartLights=FMath::Clamp(TourSound::StartLightsGain.GetValueOnGameThread(),0.f,1.f);
    Frame.NumImpacts=uint8(RecentImpactCount);
    for (int32 I=0; I<RecentImpactCount; ++I)
    {
        const int32 Idx=(NextImpactSlot-RecentImpactCount+I+TourSound::MaxImpactEvents)%TourSound::MaxImpactEvents;
        Frame.ImpactEvents[I]=RecentImpacts[Idx];
    }
    Frame.StartToneEvent=LastStartToneEvent;
    Frames->WriteAndSwap(Frame);

#if !UE_BUILD_SHIPPING
    // Explicit opt-in only. The unattended probe exits after nine seconds.
    if (RecordSeconds==0.f)
    {
        const TCHAR* Args=FCommandLine::Get();
        if (FParse::Param(Args,TEXT("TourAudioPreview")) && FParse::Param(Args,TEXT("TourProbe"))
            && FParse::Param(Args,TEXT("DeterministicAudio")))
            UAudioMixerBlueprintLibrary::StartRecordingOutput(this,9.f);
        else RecordSeconds=-1.f;
    }
    if (RecordSeconds>=0.f)
    {
        RecordSeconds+=GetWorld()->GetDeltaSeconds();
        if (RecordSeconds>=8.8f)
        {
            UAudioMixerBlueprintLibrary::StopRecordingOutput(this,EAudioRecordingExportType::WavFile,
                TEXT("SU7-Probe"),TEXT(""));
            RecordSeconds=-1.f;
        }
    }
#endif
}
