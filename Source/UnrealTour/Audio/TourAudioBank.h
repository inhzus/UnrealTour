#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
// Table-driven immutable WAV sample registry (all 61 production WAVs across Stages 1-3 + Porsche 992 Flat-6).
enum class ESampleId : uint16
{
    Gt3On1450 = 0,
    Gt3On2800,
    Gt3On4400,
    Gt3On6200,
    Gt3On7800,
    Gt3Off2600,
    Gt3Off4800,
    Gt3Off7200,
    Gt3Gearbox,
    Gt3UpshiftBark,
    Gt3DownshiftBlip,
    Gt3ExhaustPop,
    // Porsche 911 GT3 R (992) 4.2L NA Flat-6 (9,250 RPM) + rear-mounted 6-speed sequential bank.
    Gt3Flat6On1500,
    Gt3Flat6On3000,
    Gt3Flat6On4600,
    Gt3Flat6On6300,
    Gt3Flat6On7800,
    Gt3Flat6On9000,
    Gt3Flat6Off2400,
    Gt3Flat6Off4500,
    Gt3Flat6Off6800,
    Gt3Flat6Off8600,
    Gt3Flat6Gearbox,
    Gt3Flat6UpshiftBark,
    Gt3Flat6DownshiftBlip,
    Gt3Flat6ExhaustPop,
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
    static constexpr int32 Gt3OnCount = 5;
    static constexpr int32 Gt3OffCount = 3;
    static constexpr int32 Gt3Flat6OnCount = 6;
    static constexpr int32 Gt3Flat6OffCount = 4;

    FSample Gt3On[Gt3OnCount];     // 1450, 2800, 4400, 6200, 7800 RPM (Huracan GT3 EVO2 5.2L V10)
    FSample Gt3Off[Gt3OffCount];   // 2600, 4800, 7200 RPM
    FSample Gt3Gearbox;
    FSample Gt3UpshiftBark;
    FSample Gt3DownshiftBlip;
    FSample Gt3ExhaustPop;

    FSample Gt3Flat6On[Gt3Flat6OnCount];   // 1500, 3000, 4600, 6300, 7800, 9000 RPM (Porsche 911 GT3 R 992 4.2L Flat-6)
    FSample Gt3Flat6Off[Gt3Flat6OffCount]; // 2400, 4500, 6800, 8600 RPM
    FSample Gt3Flat6Gearbox;
    FSample Gt3Flat6UpshiftBark;
    FSample Gt3Flat6DownshiftBlip;
    FSample Gt3Flat6ExhaustPop;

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
