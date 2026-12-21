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
    void ResetDrive() { ++ResetId; }

private:
    virtual ISoundGeneratorPtr CreateSoundGenerator(const FSoundGeneratorInitParams& Params) override;
    TSharedRef<TTripleBuffer<TourSound::FFrame>,ESPMode::ThreadSafe> Frames;
    uint32 ResetId=0;
#if !UE_BUILD_SHIPPING
    float RecordSeconds=0;
#endif
};
