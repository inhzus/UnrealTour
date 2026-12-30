#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
// Table-driven immutable WAV sample registry (90 active production WAVs: Stages 1-3 + 5 FIA GT3 3-variant transients + SU7 EV + 4 Audio 4.0C circuit ambience stems).
enum class ESampleId : uint16
{
    Gt3UpshiftBark = 0,
    Gt3UpshiftBark02,
    Gt3UpshiftBark03,
    Gt3DownshiftBlip,
    Gt3DownshiftBlip02,
    Gt3DownshiftBlip03,
    Gt3ExhaustPop,
    Gt3ExhaustPop02,
    Gt3ExhaustPop03,
    // Porsche 911 GT3 R (992) 3-variant transients.
    Gt3Flat6UpshiftBark,
    Gt3Flat6UpshiftBark02,
    Gt3Flat6UpshiftBark03,
    Gt3Flat6DownshiftBlip,
    Gt3Flat6DownshiftBlip02,
    Gt3Flat6DownshiftBlip03,
    Gt3Flat6ExhaustPop,
    Gt3Flat6ExhaustPop02,
    Gt3Flat6ExhaustPop03,
    // Mercedes-AMG GT3 Evo 3-variant transients.
    Gt3V8AmgUpshiftBark,
    Gt3V8AmgUpshiftBark02,
    Gt3V8AmgUpshiftBark03,
    Gt3V8AmgDownshiftBlip,
    Gt3V8AmgDownshiftBlip02,
    Gt3V8AmgDownshiftBlip03,
    Gt3V8AmgExhaustPop,
    Gt3V8AmgExhaustPop02,
    Gt3V8AmgExhaustPop03,
    // BMW M4 GT3 3-variant transients.
    Gt3TurboI6WastegateFlutter,
    Gt3TurboI6WastegateFlutter02,
    Gt3TurboI6WastegateFlutter03,
    Gt3TurboI6UpshiftBark,
    Gt3TurboI6UpshiftBark02,
    Gt3TurboI6UpshiftBark03,
    Gt3TurboI6DownshiftBlip,
    Gt3TurboI6DownshiftBlip02,
    Gt3TurboI6DownshiftBlip03,
    Gt3TurboI6ExhaustPop,
    Gt3TurboI6ExhaustPop02,
    Gt3TurboI6ExhaustPop03,
    // McLaren 720S GT3 3-variant transients.
    Gt3TurboV8WastegateFlutter,
    Gt3TurboV8WastegateFlutter02,
    Gt3TurboV8WastegateFlutter03,
    Gt3TurboV8UpshiftBark,
    Gt3TurboV8UpshiftBark02,
    Gt3TurboV8UpshiftBark03,
    Gt3TurboV8DownshiftBlip,
    Gt3TurboV8DownshiftBlip02,
    Gt3TurboV8DownshiftBlip03,
    Gt3TurboV8ExhaustPop,
    Gt3TurboV8ExhaustPop02,
    Gt3TurboV8ExhaustPop03,
    EvInverterLow,
    EvMotorHigh,
    EvRegenWhine,
    EvTorqueSurge,
    TrackTireRoll,
    TrackTireScrub,
    TrackTireSqueal,
    TrackKerbRumble,
    TrackGrassTurf,
    TrackGravelLoose,
    TrackAeroWind,
    TrackBrakeBite,
    // Stage 3: Multi-variation collision & FIA knockable prop transient WAVs.
    ImpactArmco01,
    ImpactArmco02,
    ImpactArmco03,
    ImpactConcrete01,
    ImpactConcrete02,
    ImpactConcrete03,
    ImpactTyre01,
    ImpactTyre02,
    ImpactTyre03,
    ImpactCar01,
    ImpactCar02,
    ImpactCar03,
    PropBoard01,
    PropBoard02,
    PropBoard03,
    PropCone01,
    PropCone02,
    PropCone03,
    // Stage 3: Seamless periodic continuous contact scrape loops.
    ScrapeArmcoLoop,
    ScrapeConcreteLoop,
    ScrapeTyreLoop,
    ScrapeDoorLoop,
    ScrapeSkidblockLoop,
    // Audio 4.0 Wave 4.0C: Compact multi-channel 4-circuit venue ambience stems (48 kHz stereo seamless loops).
    AmbienceSilverstone,
    AmbienceSpa,
    AmbienceSuzuka,
    AmbienceMonza,
    Count
};
static constexpr int32 NumSampleIds = static_cast<int32>(ESampleId::Count);

// Multi-variation round-robin sample groups (eliminates machine-gunning on repeated hits).
enum class ESampleGroup : uint16
{
    Gt3UpshiftBark = 0,
    Gt3DownshiftBlip,
    Gt3ExhaustPop,
    Gt3Flat6UpshiftBark,
    Gt3Flat6DownshiftBlip,
    Gt3Flat6ExhaustPop,
    Gt3V8AmgUpshiftBark,
    Gt3V8AmgDownshiftBlip,
    Gt3V8AmgExhaustPop,
    Gt3TurboI6UpshiftBark,
    Gt3TurboI6DownshiftBlip,
    Gt3TurboI6ExhaustPop,
    Gt3TurboI6WastegateFlutter,
    Gt3TurboV8UpshiftBark,
    Gt3TurboV8DownshiftBlip,
    Gt3TurboV8ExhaustPop,
    Gt3TurboV8WastegateFlutter,
    ImpactCarToCar,
    ImpactHardBarrier,
    ImpactConcreteWall,
    ImpactTyreBarrier,
    PropCone,
    PropMarkerBoard,
    Count
};
static constexpr int32 NumSampleGroups = static_cast<int32>(ESampleGroup::Count);

struct FSampleVariationGroup
{
    static constexpr int32 MaxVariations = 4;
    ESampleId Variations[MaxVariations] = {};
    int32 Count = 0;

    // Lock-free round-robin picker advancing CallerCursor; returns ESampleId::Count if empty.
    FORCEINLINE ESampleId PickRoundRobin(uint32& CallerCursor) const
    {
        if (Count <= 0) return ESampleId::Count;
        const int32 Idx = int32(CallerCursor % uint32(Count));
        ++CallerCursor;
        return Variations[Idx];
    }
};

// Immutable stereo PCM sample loaded once from Content/Audio/Samples/*.wav.
struct FSample
{
    TArray<float> Left;
    TArray<float> Right;
    int32 SampleRate = 48000;
    int32 NumFrames = 0;
    bool bLoaded = false;
};

// Shared immutable sample bank (thread-safe read on audio thread, zero runtime allocation).
struct FSampleBank
{
    static constexpr int32 Gt3OneShotVariations = 3;

    FSample Gt3UpshiftBark;
    FSample Gt3UpshiftBarkVar[2];
    FSample Gt3DownshiftBlip;
    FSample Gt3DownshiftBlipVar[2];
    FSample Gt3ExhaustPop;
    FSample Gt3ExhaustPopVar[2];

    FSample Gt3Flat6UpshiftBark;
    FSample Gt3Flat6UpshiftBarkVar[2];
    FSample Gt3Flat6DownshiftBlip;
    FSample Gt3Flat6DownshiftBlipVar[2];
    FSample Gt3Flat6ExhaustPop;
    FSample Gt3Flat6ExhaustPopVar[2];

    FSample Gt3V8AmgUpshiftBark;
    FSample Gt3V8AmgUpshiftBarkVar[2];
    FSample Gt3V8AmgDownshiftBlip;
    FSample Gt3V8AmgDownshiftBlipVar[2];
    FSample Gt3V8AmgExhaustPop;
    FSample Gt3V8AmgExhaustPopVar[2];

    FSample Gt3TurboI6WastegateFlutter;
    FSample Gt3TurboI6WastegateFlutterVar[2];
    FSample Gt3TurboI6UpshiftBark;
    FSample Gt3TurboI6UpshiftBarkVar[2];
    FSample Gt3TurboI6DownshiftBlip;
    FSample Gt3TurboI6DownshiftBlipVar[2];
    FSample Gt3TurboI6ExhaustPop;
    FSample Gt3TurboI6ExhaustPopVar[2];

    FSample Gt3TurboV8WastegateFlutter;
    FSample Gt3TurboV8WastegateFlutterVar[2];
    FSample Gt3TurboV8UpshiftBark;
    FSample Gt3TurboV8UpshiftBarkVar[2];
    FSample Gt3TurboV8DownshiftBlip;
    FSample Gt3TurboV8DownshiftBlipVar[2];
    FSample Gt3TurboV8ExhaustPop;
    FSample Gt3TurboV8ExhaustPopVar[2];

    FSample EvInverterLow;
    FSample EvMotorHigh;
    FSample EvRegenWhine;
    FSample EvTorqueSurge;

    FSample TrackTireRoll;
    FSample TrackTireScrub;
    FSample TrackTireSqueal;
    FSample TrackKerbRumble;
    FSample TrackGrassTurf;
    FSample TrackGravelLoose;
    FSample TrackAeroWind;
    FSample TrackBrakeBite;

    static constexpr int32 ImpactVariations = 3;
    FSample ImpactArmco[ImpactVariations];
    FSample ImpactConcrete[ImpactVariations];
    FSample ImpactTyre[ImpactVariations];
    FSample ImpactCar[ImpactVariations];
    FSample PropBoard[ImpactVariations];
    FSample PropCone[ImpactVariations];

    FSample ScrapeArmcoLoop;
    FSample ScrapeConcreteLoop;
    FSample ScrapeTyreLoop;
    FSample ScrapeDoorLoop;
    FSample ScrapeSkidblockLoop;

    // Audio 4.0 Wave 4.0C: Compact 4-circuit stereo venue ambience stems (prewarmed off audio thread).
    FSample AmbienceSilverstone;
    FSample AmbienceSpa;
    FSample AmbienceSuzuka;
    FSample AmbienceMonza;

    // Table-driven lookup pointers into the immutable samples above (zero duplicate PCM memory).
    const FSample* ById[NumSampleIds] = {};
    FSampleVariationGroup Groups[NumSampleGroups] = {};

    int32 LoadedCount = 0;
    int32 ExpectedCount = NumSampleIds;

    static TSharedRef<const FSampleBank, ESPMode::ThreadSafe> Get();
    static void StartAsyncPrewarm();
    static bool IsPrewarmReady();
    bool IsComplete() const { return LoadedCount == ExpectedCount; }

    FORCEINLINE const FSample* GetSample(ESampleId Id) const
    {
        const int32 Idx = static_cast<int32>(Id);
        if (Idx < 0 || Idx >= NumSampleIds) return nullptr;
        const FSample* S = ById[Idx];
        return (S && S->bLoaded) ? S : nullptr;
    }

    FORCEINLINE const FSampleVariationGroup& GetGroup(ESampleGroup Group) const
    {
        const int32 Idx = FMath::Clamp(static_cast<int32>(Group), 0, NumSampleGroups - 1);
        return Groups[Idx];
    }

    FORCEINLINE const FSample* PickGroupSample(ESampleGroup Group, uint32& CallerCursor) const
    {
        const ESampleId Id = GetGroup(Group).PickRoundRobin(CallerCursor);
        return GetSample(Id);
    }
};
}
