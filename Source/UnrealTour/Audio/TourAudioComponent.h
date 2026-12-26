#pragma once

#include "Components/SynthComponent.h"
#include "Containers/TripleBuffer.h"
#include "TourSound.h"
#include "TourAudioComponent.generated.h"

UCLASS()
class UTourAudioComponent : public USynthComponent
{
    GENERATED_BODY()
public:
    UTourAudioComponent(const FObjectInitializer& Init);
    void Publish(TourSound::FFrame Frame);
    void ResetDrive()
    {
        ++ResetId;
        LastStartToneEvent = {};
    }
    void TriggerImpact(TourSound::FImpactEvent Event);
    void TriggerPropImpact(TourSound::FPropImpactEvent Event);
    void TriggerStartTone(TourSound::EStartToneKind Kind, uint8 LightIndex = 0, float Gain = 0.85f);
    TourSound::FAudioMetersSnapshot GetBusMetersSnapshot() const;

private:
    virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& Params) override;
    TSharedRef<TTripleBuffer<TourSound::FFrame>, ESPMode::ThreadSafe> Frames;
    TSharedRef<TTripleBuffer<TourSound::FAudioMetersSnapshot>, ESPMode::ThreadSafe> Meters;
    uint32 ResetId = 0;
    TourSound::FImpactEvent RecentImpacts[TourSound::MaxImpactEvents];
    int32 NextImpactSlot = 0;
    int32 RecentImpactCount = 0;
    uint32 NextImpactEventId = 0;
    TourSound::FPropImpactEvent RecentPropImpacts[TourSound::MaxPropImpactEvents];
    int32 NextPropImpactSlot = 0;
    int32 RecentPropImpactCount = 0;
    uint32 NextPropImpactEventId = 0;
    TourSound::FStartToneEvent LastStartToneEvent;
    uint32 NextStartToneEventId = 0;
    double LastDebugMetersLogTime = -10.0;
#if !UE_BUILD_SHIPPING
    float RecordSeconds = 0.f;
#endif
};
