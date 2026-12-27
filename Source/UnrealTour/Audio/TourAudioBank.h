#pragma once

#include "CoreMinimal.h"

namespace TourSound
{
// Table-driven immutable WAV sample registry (all 156 production WAVs across Stages 1-3 + 5 FIA GT3 engines with Wave 2 real recordings, dedicated intake stems, 3-variant transients + SU7 EV).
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
    Gt3Intake2400,
    Gt3Intake5000,
    Gt3Intake7600,
    Gt3Gearbox,
    Gt3UpshiftBark,
    Gt3UpshiftBark02,
    Gt3UpshiftBark03,
    Gt3DownshiftBlip,
    Gt3DownshiftBlip02,
    Gt3DownshiftBlip03,
    Gt3ExhaustPop,
    Gt3ExhaustPop02,
    Gt3ExhaustPop03,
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
    Gt3Flat6Intake2600,
    Gt3Flat6Intake5600,
    Gt3Flat6Intake8600,
    Gt3Flat6Gearbox,
    Gt3Flat6UpshiftBark,
    Gt3Flat6UpshiftBark02,
    Gt3Flat6UpshiftBark03,
    Gt3Flat6DownshiftBlip,
    Gt3Flat6DownshiftBlip02,
    Gt3Flat6DownshiftBlip03,
    Gt3Flat6ExhaustPop,
    Gt3Flat6ExhaustPop02,
    Gt3Flat6ExhaustPop03,
    // Mercedes-AMG GT3 Evo 6.2L NA Cross-Plane 90-deg V8 (M159, ~7,500 RPM) bank.
    Gt3V8AmgOn1250,
    Gt3V8AmgOn2400,
    Gt3V8AmgOn3600,
    Gt3V8AmgOn4900,
    Gt3V8AmgOn6100,
    Gt3V8AmgOn7300,
    Gt3V8AmgOff2100,
    Gt3V8AmgOff3800,
    Gt3V8AmgOff5400,
    Gt3V8AmgOff7000,
    Gt3V8AmgIntake2000,
    Gt3V8AmgIntake4400,
    Gt3V8AmgIntake6800,
    Gt3V8AmgGearbox,
    Gt3V8AmgUpshiftBark,
    Gt3V8AmgUpshiftBark02,
    Gt3V8AmgUpshiftBark03,
    Gt3V8AmgDownshiftBlip,
    Gt3V8AmgDownshiftBlip02,
    Gt3V8AmgDownshiftBlip03,
    Gt3V8AmgExhaustPop,
    Gt3V8AmgExhaustPop02,
    Gt3V8AmgExhaustPop03,
    // BMW M4 GT3 3.0L Twin-Turbo Inline-6 (P58, ~7,200 RPM) + turbo spool & wastegate flutter bank.
    Gt3TurboI6On1300,
    Gt3TurboI6On2400,
    Gt3TurboI6On3600,
    Gt3TurboI6On4800,
    Gt3TurboI6On6000,
    Gt3TurboI6On7100,
    Gt3TurboI6Off2200,
    Gt3TurboI6Off3700,
    Gt3TurboI6Off5300,
    Gt3TurboI6Off6900,
    Gt3TurboI6Intake2000,
    Gt3TurboI6Intake4300,
    Gt3TurboI6Intake6600,
    Gt3TurboI6Gearbox,
    Gt3TurboI6TurboSpool,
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
    // McLaren 720S GT3 4.0L Twin-Turbo Flat-Plane 180-deg V8 (M840T, ~8,200 RPM) + turbo spool & wastegate flutter bank.
    Gt3TurboV8On1400,
    Gt3TurboV8On2700,
    Gt3TurboV8On4100,
    Gt3TurboV8On5500,
    Gt3TurboV8On6900,
    Gt3TurboV8On8100,
    Gt3TurboV8Off2400,
    Gt3TurboV8Off4300,
    Gt3TurboV8Off6200,
    Gt3TurboV8Off7900,
    Gt3TurboV8Intake2200,
    Gt3TurboV8Intake4800,
    Gt3TurboV8Intake7600,
    Gt3TurboV8Gearbox,
    Gt3TurboV8TurboSpool,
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
    static constexpr int32 Gt3OnCount = 5;
    static constexpr int32 Gt3OffCount = 3;
    static constexpr int32 Gt3Flat6OnCount = 6;
    static constexpr int32 Gt3Flat6OffCount = 4;
    static constexpr int32 Gt3V8AmgOnCount = 6;
    static constexpr int32 Gt3V8AmgOffCount = 4;
    static constexpr int32 Gt3TurboI6OnCount = 6;
    static constexpr int32 Gt3TurboI6OffCount = 4;
    static constexpr int32 Gt3TurboV8OnCount = 6;
    static constexpr int32 Gt3TurboV8OffCount = 4;
    static constexpr int32 Gt3IntakeCount = 3;

    static constexpr int32 Gt3OneShotVariations = 3;

    FSample Gt3On[Gt3OnCount];     // 1450, 2800, 4400, 6200, 7800 RPM (Huracan GT3 EVO2 5.2L V10)
    FSample Gt3Off[Gt3OffCount];   // 2600, 4800, 7200 RPM
    FSample Gt3Intake[Gt3IntakeCount]; // 2400, 5000, 7600 RPM behind-firewall carbon plenum intake
    FSample Gt3Gearbox;
    FSample Gt3UpshiftBark;
    FSample Gt3UpshiftBarkVar[2];
    FSample Gt3DownshiftBlip;
    FSample Gt3DownshiftBlipVar[2];
    FSample Gt3ExhaustPop;
    FSample Gt3ExhaustPopVar[2];

    FSample Gt3Flat6On[Gt3Flat6OnCount];   // 1500, 3000, 4600, 6300, 7800, 9000 RPM (Porsche 911 GT3 R 992 4.2L Flat-6)
    FSample Gt3Flat6Off[Gt3Flat6OffCount]; // 2400, 4500, 6800, 8600 RPM
    FSample Gt3Flat6Intake[Gt3IntakeCount]; // 2600, 5600, 8600 RPM behind-firewall 6-ITB intake
    FSample Gt3Flat6Gearbox;
    FSample Gt3Flat6UpshiftBark;
    FSample Gt3Flat6UpshiftBarkVar[2];
    FSample Gt3Flat6DownshiftBlip;
    FSample Gt3Flat6DownshiftBlipVar[2];
    FSample Gt3Flat6ExhaustPop;
    FSample Gt3Flat6ExhaustPopVar[2];

    FSample Gt3V8AmgOn[Gt3V8AmgOnCount];     // 1250, 2400, 3600, 4900, 6100, 7300 RPM (Mercedes-AMG GT3 Evo 6.2L NA Cross-Plane V8)
    FSample Gt3V8AmgOff[Gt3V8AmgOffCount];   // 2100, 3800, 5400, 7000 RPM
    FSample Gt3V8AmgIntake[Gt3IntakeCount];  // 2000, 4400, 6800 RPM front carbon airbox intake
    FSample Gt3V8AmgGearbox;
    FSample Gt3V8AmgUpshiftBark;
    FSample Gt3V8AmgUpshiftBarkVar[2];
    FSample Gt3V8AmgDownshiftBlip;
    FSample Gt3V8AmgDownshiftBlipVar[2];
    FSample Gt3V8AmgExhaustPop;
    FSample Gt3V8AmgExhaustPopVar[2];

    FSample Gt3TurboI6On[Gt3TurboI6OnCount];   // 1300, 2400, 3600, 4800, 6000, 7100 RPM (BMW M4 GT3 3.0L TT Inline-6)
    FSample Gt3TurboI6Off[Gt3TurboI6OffCount]; // 2200, 3700, 5300, 6900 RPM
    FSample Gt3TurboI6Intake[Gt3IntakeCount];  // 2000, 4300, 6600 RPM front carbon airbox + twin-turbo suction intake
    FSample Gt3TurboI6Gearbox;
    FSample Gt3TurboI6TurboSpool;
    FSample Gt3TurboI6WastegateFlutter;
    FSample Gt3TurboI6WastegateFlutterVar[2];
    FSample Gt3TurboI6UpshiftBark;
    FSample Gt3TurboI6UpshiftBarkVar[2];
    FSample Gt3TurboI6DownshiftBlip;
    FSample Gt3TurboI6DownshiftBlipVar[2];
    FSample Gt3TurboI6ExhaustPop;
    FSample Gt3TurboI6ExhaustPopVar[2];

    FSample Gt3TurboV8On[Gt3TurboV8OnCount];   // 1400, 2700, 4100, 5500, 6900, 8100 RPM (McLaren 720S GT3 4.0L Flat-Plane TT V8)
    FSample Gt3TurboV8Off[Gt3TurboV8OffCount]; // 2400, 4300, 6200, 7900 RPM
    FSample Gt3TurboV8Intake[Gt3IntakeCount];  // 2200, 4800, 7600 RPM behind-ear carbon-tub + twin-turbo intake
    FSample Gt3TurboV8Gearbox;
    FSample Gt3TurboV8TurboSpool;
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
