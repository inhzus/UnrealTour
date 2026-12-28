#pragma once

#include "CoreMinimal.h"
#include "../TourAtmosphereTypes.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/TourVehicleTypes.h"

// Pure main-menu data, selection state and config persistence.
// No UObject or world dependency so the registry, navigation and config
// precedence can be unit-tested deterministically.
namespace TourMenu
{
    enum class EPage : uint8 { Home, Vehicle, Track };

    enum class EMapView : uint8
    {
        Orbit = 0,
        TopDown = 1,
        Cinematic = 2,
        Count = 3
    };

    // Decoupled race session mode contract shared with Menu UI, Race Rules, and CLI/INI (Item 227/230).
    enum class ERaceMode : uint8
    {
        Race = 0,       // DEFAULT: 1 human + 1..7 AI (default 7 = 8 cars), finite laps, FIA Option A1 steward
        Qualifying = 1, // OPT-IN: 1 human + 0..1 AI (Solo or 1 AI), unlimited hotlaps, strict LAP INVALID rules
        Spectate = 2,   // AI-only broadcast: 2..8 AI (default 8), finite laps, FIA Option A1 steward
        Count = 3
    };

    inline constexpr int32 CurrentConfigVersion = 2;             // Schema v2: Race default (7 AI, 3 Laps), Qualifying opt-in (0..1 AI)
    inline constexpr int32 MaxGridCars = 8;                      // [Real/Design] 8 painted FIA starting grid boxes
    inline constexpr int32 DefaultRaceAICount = 7;               // [Design] Player + 7 AI = 8-car full grid default
    inline constexpr int32 DefaultQualifyingAICount = 0;         // [Design] Solo clean-air qualifying default
    inline constexpr int32 DefaultSpectateAICount = 8;           // [Design] 8 AI full broadcast grid default
    inline constexpr int32 DefaultLapCount = 3;                  // [Design] ~6-7 min sprint race default
    inline constexpr int32 MinCustomLapCount = 1;                // [Design] Minimum finite lap count
    inline constexpr int32 MaxCustomLapCount = 99;               // [Design] Maximum finite lap count
    inline constexpr int32 LapCountPresets[] = { 1, 3, 5, 10, 15 };
    inline constexpr int32 LapCountPresetCount = UE_ARRAY_COUNT(LapCountPresets);
    inline constexpr double QualifyingAutoUpgradeToastSeconds = 2.5; // [Design] s, status toast duration on Qualifying -> Race auto-upgrade

    enum class EFocus : uint8
    {
        Vehicle = 0,
        Paint,
        Track,
        Variation,
        MapView,
        RaceMode,
        LapCount,
        AICount,
        AILineup,
        Difficulty,
        TimeOfDay,
        Weather,
        TireCompound,
        Start,
        Settings,
        Quit,
        Count
    };

    enum class EMenuCommand : uint8
    {
        None = 0,
        Changed,
        Start,
        Settings,
        Quit
    };

    struct FPaintVariant
    {
        FString Id;
        FString Name;
        FString NameZh;
        ELiveryKind Kind = ELiveryKind::FactoryPaint;
        FLinearColor Color = FLinearColor::White;
        FLinearColor AccentColor = FLinearColor(0.02f, 0.02f, 0.025f, 1.f);
        float Metallic = 0.f;
        float Roughness = 0.20f;
        float Coat = 0.85f;
        float CoatRoughness = 0.035f;
        float FlakeStrength = 0.35f;
        bool bShowStripe = false;
        bool bUniqueOnGrid = false;
        uint8 HueBucket = 0;
        FString BodyBaseColorPath;
        FString GlassBaseColorPath;
        FLinearColor CaliperColor = FLinearColor(-1.f, -1.f, -1.f, 0.f);
    };

    struct FVehicleEntry
    {
        FString Id;
        FString RegistryId;
        FString Brand;
        FString BannerTag;
        FString HeroTitle;
        FString Name;
        FString Category;
        FString Drivetrain;
        FString PhysicsModel;
        FString Finish;
        FString CreditLine;
        ETourVehicleClass VehicleClass = ETourVehicleClass::EvTrack;
        bool bCombustion = false;
        int32 MotorCount = 0;
        double PeakPowerKw = 0.;
        double RatedPowerKw = 0.;
        double MotorPowerKw = 0.;
        double TorqueNm = 0.;
        double MassKg = 0.;
        double LengthM = 0.;
        double WidthM = 0.;
        double HeightM = 0.;
        double WheelbaseM = 0.;
        double ZeroTo100S = 0.;
        double TopSpeedKph = 0.;
        double BatteryKwh = 0.;
        double InitialSoc = 0.;
        TArray<FPaintVariant> Paints;
        const FPaintVariant& Paint(int32 Index) const;
    };

    struct FTrackVariant
    {
        FString Id;
        FString Name;
        FString Description;
    };

    struct FCornerHighlight
    {
        FString Code;
        FString Name;
        FString Note;
    };

    struct FTrackEntry
    {
        TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        FString Id;
        FString Name;
        FString CountryTag;
        FString Region;
        FString Direction;
        FString LayoutName;
        FString LayoutTag;
        FString Description;
        FString CharacterSummary;
        FString LayoutSource;
        double LengthM = 0.;
        double FiaLengthM = 0.;
        double ElevationGainM = 0.;
        int32 CornerCount = 0;
        int32 SectorCount = 3;
        int32 SampleCount = 0;
        double MinWidthM = 0.;
        double MaxWidthM = 0.;
        TArray<FString> CornerNames;
        TArray<FString> BendLabels;
        TArray<FCornerHighlight> Highlights;
        TArray<FTrackVariant> Variations;
        const FTrackVariant& Variation(int32 Index) const;
    };

    struct FMenuState
    {
        int32 Vehicle = 0;
        int32 Paint = 0;
        TMap<FString, FString> PaintByVehicle;
        int32 Track = 0;
        int32 Variation = 0;
        EMapView MapView = EMapView::Orbit;
        ERaceMode RaceMode = ERaceMode::Race;
        int32 AICount = DefaultRaceAICount;
        int32 LapCount = DefaultLapCount;
        int32 LastRaceAICount = DefaultRaceAICount;
        int32 LastQualifyingAICount = DefaultQualifyingAICount;
        bool bUseCustomAILineup = false;
        uint32 AIVehiclePoolMask = 0;
        TArray<ETourVehicleId> AIVehicleSlots;
        uint32 AILineupSeed = 1;
        ETourTimeOfDaySetting TimeOfDaySetting = ETourTimeOfDaySetting::Auto;
        ETourWeather Weather = ETourWeather::Clear;
        ETourResolvedTimeOfDay ResolvedAutoTimeOfDay = ETourResolvedTimeOfDay::Noon;
        ETourTireCompoundSetting TireCompound = ETourTireCompoundSetting::Auto;
        ETourWeatherRate WeatherRate = ETourWeatherRate::Auto;
        uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed;
        int32 Focus = int32(EFocus::Start);
        double Clock = 0.;
        FString Status;
        double StatusUntil = -1.;
    };

    // Pure discrete gamepad analog edge detector for menu/settings navigation.
    // Stick triggers once at |axis| >= 0.55 and re-arms below 0.25 (never hold-repeats).
    // Triggers deduplicate digital + analog press on the same pull and re-arm below 0.25.
    struct FGamepadNavEdge
    {
        int32 StickX = 0; // -1 = Left, +1 = Right
        int32 StickY = 0; // -1 = Down, +1 = Up
        bool bLeftTrigger = false;
        bool bRightTrigger = false;
    };

    struct FGamepadDiscreteNav
    {
        static constexpr float StickTriggerThreshold = 0.55f;
        static constexpr float StickRearmThreshold   = 0.25f;
        static constexpr float TriggerPressThreshold = 0.55f;
        static constexpr float TriggerRearmThreshold = 0.25f;

        int32 StickXState = 0;
        int32 StickYState = 0;
        bool bLeftTriggerLatched = false;
        bool bRightTriggerLatched = false;

        void Reset()
        {
            StickXState = 0;
            StickYState = 0;
            bLeftTriggerLatched = false;
            bRightTriggerLatched = false;
        }

        static bool StepTrigger(bool bDigitalJustPressed, bool bDigitalDown, float AnalogValue, bool& bInOutLatched)
        {
            if (bInOutLatched)
            {
                if (!bDigitalDown && AnalogValue < TriggerRearmThreshold)
                    bInOutLatched = false;
                return false;
            }
            if (bDigitalJustPressed || AnalogValue >= TriggerPressThreshold)
            {
                bInOutLatched = bDigitalDown || AnalogValue >= TriggerRearmThreshold;
                return true;
            }
            return false;
        }

        FGamepadNavEdge Step(float RawStickX, float RawStickY,
            bool bLtJustPressed, bool bLtDown, float RawLtAxis,
            bool bRtJustPressed, bool bRtDown, float RawRtAxis)
        {
            FGamepadNavEdge Edge;
            // Re-arm each stick axis independently when it returns inside the deadzone.
            if (StickXState > 0 && RawStickX < StickRearmThreshold) StickXState = 0;
            else if (StickXState < 0 && RawStickX > -StickRearmThreshold) StickXState = 0;
            if (StickYState > 0 && RawStickY < StickRearmThreshold) StickYState = 0;
            else if (StickYState < 0 && RawStickY > -StickRearmThreshold) StickYState = 0;

            // Dominant-axis arbitration prevents accidental diagonal double-actions.
            const float AbsX = FMath::Abs(RawStickX);
            const float AbsY = FMath::Abs(RawStickY);
            if (AbsY >= StickTriggerThreshold && AbsY >= AbsX)
            {
                const int32 DirY = RawStickY > 0.f ? 1 : -1;
                if (StickYState != DirY)
                {
                    StickYState = DirY;
                    Edge.StickY = DirY;
                }
            }
            else if (AbsX >= StickTriggerThreshold && AbsX > AbsY)
            {
                const int32 DirX = RawStickX > 0.f ? 1 : -1;
                if (StickXState != DirX)
                {
                    StickXState = DirX;
                    Edge.StickX = DirX;
                }
            }

            Edge.bLeftTrigger = StepTrigger(bLtJustPressed, bLtDown, RawLtAxis, bLeftTriggerLatched);
            Edge.bRightTrigger = StepTrigger(bRtJustPressed, bRtDown, RawRtAxis, bRightTriggerLatched);
            return Edge;
        }
    };

    // Registries. New vehicles/tracks are new entries here.
    const TArray<FVehicleEntry>& Vehicles();
    const TArray<FTrackEntry>& Tracks();
    const TArray<FString>& MapViewNames();

    FString MapViewId(EMapView View);
    FString MapViewLabel(EMapView View);
    FString MapViewShortLabel(EMapView View);
    FString MapViewLocationCaption(EMapView View, const FTrackEntry* Track = nullptr);
    FString MapViewDescription(EMapView View, const FTrackEntry* Track = nullptr);
    bool ParseMapView(const FString& Text, EMapView& Out);
    FString RaceModeId(ERaceMode Mode);
    FString RaceModeLabel(ERaceMode Mode);
    FString RaceModeDescription(ERaceMode Mode);
    FString QualifyingAutoUpgradeToast();
    bool ParseRaceMode(const FString& Text, ERaceMode& Out);
    FString TimeOfDayRowLabel();
    FString WeatherRowLabel();
    FString TireCompoundRowLabel();
    FString TimeOfDayCompactPrefix();
    FString WeatherCompactPrefix();
    FString ResolvedTimeOfDayLabel(ETourResolvedTimeOfDay Tod);
    FString TimeOfDayStaticLabel(ETourTimeOfDaySetting Setting);
    FString TimeOfDayDisplayLabel(ETourTimeOfDaySetting Setting, ETourResolvedTimeOfDay ResolvedAuto);
    FString TimeOfDayDisplayLabel(const FMenuState& State);
    FString WeatherLabel(ETourWeather Weather);
    ETourResolvedWeatherState EffectiveResolvedWeatherState(const FMenuState& State);
    ETourTireCompound EffectiveStartingTireCompound(const FMenuState& State);
    FString TireCompoundDisplayLabel(ETourTireCompoundSetting Setting, ETourWeather Weather,
        uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed);
    FString TireCompoundDisplayLabel(const FMenuState& State);
    bool IsTireCompoundMismatch(ETourTireCompoundSetting Setting, ETourWeather Weather,
        uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed);
    bool IsTireCompoundMismatch(const FMenuState& State);
    FString TireCompoundMismatchHint(ETourTireCompoundSetting Setting, ETourWeather Weather,
        uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed);
    FString TireCompoundMismatchHint(const FMenuState& State);
    ETourResolvedTimeOfDay EffectiveResolvedTimeOfDay(const FMenuState& State);
    FString AtmosphereSummaryTag(const FMenuState& State);
    FString FocusLabel(EFocus Focus);

    // Localized display helpers (keep English IDs/terms intact when English is active
    // and avoid over-translating authentic motorsport names/badges in Simplified Chinese).
    FString LocalizedVehicleBannerTag(const FVehicleEntry& Vehicle);
    FString LocalizedVehicleDrivetrain(const FVehicleEntry& Vehicle);
    FString LocalizedPaintName(const FPaintVariant& Paint);
    bool IsMatteOrSatinPaint(const FPaintVariant& Paint);
    FString LocalizedPaintCategoryTag(const FPaintVariant& Paint);
    FString LocalizedTrackName(const FTrackEntry& Track);
    FString LocalizedTrackTabName(const FTrackEntry& Track);
    FString LocalizedTrackCountry(const FTrackEntry& Track);
    FString LocalizedTrackLayoutTag(const FTrackEntry& Track);
    FString LocalizedTrackVariationName(const FTrackVariant& Var);
    FString LocalizedTrackDirection(const FTrackEntry& Track);
    FString LocalizedTrackSummary(const FTrackEntry& Track);
    FString LocalizedCornerNote(const FTrackEntry& Track, int32 HighlightIndex);

    const FVehicleEntry& GetVehicle(const FMenuState& State);
    const FTrackEntry& GetTrack(const FMenuState& State);
    const FPaintVariant& GetPaint(const FMenuState& State);
    const FTrackVariant& GetVariation(const FMenuState& State);

    int32 WrapIndex(int32 Value, int32 Count);
    void MoveVehicle(FMenuState& State, int32 Delta);
    void MovePaint(FMenuState& State, int32 Delta);
    void SetPaint(FMenuState& State, int32 Index);
    void MoveTrack(FMenuState& State, int32 Delta);
    void MoveVariation(FMenuState& State, int32 Delta);
    void MoveMapView(FMenuState& State, int32 Delta);
    void SetMapView(FMenuState& State, EMapView View);
    int32 MinAICount(ERaceMode Mode);
    int32 MaxAICount(ERaceMode Mode);
    bool UsesFiniteLaps(ERaceMode Mode);
    void SetRaceMode(FMenuState& State, ERaceMode Mode);
    void MoveRaceMode(FMenuState& State, int32 Delta);
    void SetAICount(FMenuState& State, int32 Count);
    void MoveAICount(FMenuState& State, int32 Delta);
    void SetLapCount(FMenuState& State, int32 Laps);
    void StepLapCount(FMenuState& State, int32 Delta);
    int32 EffectiveAICount(const FMenuState& State);
    int32 EffectiveLapCount(const FMenuState& State);
    int32 TotalGridCars(const FMenuState& State);
    void RefreshResolvedAutoTimeOfDay(FMenuState& State, const TCHAR* CmdLine = nullptr);
    void SetTimeOfDay(FMenuState& State, ETourTimeOfDaySetting Setting, const TCHAR* CmdLine = nullptr);
    void MoveTimeOfDay(FMenuState& State, int32 Delta, const TCHAR* CmdLine = nullptr);
    void SetWeather(FMenuState& State, ETourWeather Weather);
    void MoveWeather(FMenuState& State, int32 Delta);
    void SetTireCompound(FMenuState& State, ETourTireCompoundSetting Setting);
    void MoveTireCompound(FMenuState& State, int32 Delta);
    void SetWeatherRate(FMenuState& State, ETourWeatherRate Rate);
    void SetWeatherSeed(FMenuState& State, uint32 Seed);

    // Data-driven AI opponent vehicle lineup customization & pool-based auto-fill (Item 241).
    // 100% driven by TourVehicleRegistry::All() (zero hardcoded 3-car assumptions).
    int32 VehicleRegistryIndex(ETourVehicleId Id);
    uint32 AllAIVehiclePoolMask();
    uint32 SanitizeAIVehiclePoolMask(uint32 Mask);
    uint32 DefaultAIVehiclePoolMask(const FMenuState& State);
    uint32 EffectiveAIVehiclePoolMask(const FMenuState& State);
    int32 CountAIVehiclePoolModels(uint32 Mask);
    ETourVehicleId DefaultAIVehicleForSlot(const FMenuState& State, int32 SlotIndex);
    ETourVehicleId ResolveAIVehicleSlot(const FMenuState& State, int32 SlotIndex);
    void EnsureAIVehicleSlotsInitialized(FMenuState& State);
    bool ToggleAIVehiclePool(FMenuState& State, ETourVehicleId Id);
    void SetAIVehiclePoolMask(FMenuState& State, uint32 Mask, bool bAutoFill = true);
    void AutoFillAIVehiclesFromPool(FMenuState& State, bool bAdvanceSeed = true);
    void StepAIVehicleSlot(FMenuState& State, int32 SlotIndex, int32 Delta);
    void SetAIVehicleSlot(FMenuState& State, int32 SlotIndex, ETourVehicleId Id);
    void ResetAILineupToDefault(FMenuState& State);
    FString FormatAILineupSummary(const FMenuState& State);
    FString SerializeAIVehiclePool(uint32 Mask);
    uint32 ParseAIVehiclePool(const FString& Text);
    FString SerializeAIVehicleSlots(const TArray<ETourVehicleId>& Slots);
    TArray<ETourVehicleId> ParseAIVehicleSlots(const FString& Text);

    void MoveFocus(FMenuState& State, int32 Delta);
    void SetFocus(FMenuState& State, EFocus Focus);
    // Left/right on the focused row. Returns true when a selection changed.
    bool AdjustFocus(FMenuState& State, int32 Delta);
    EMenuCommand ActivateFocus(FMenuState& State);
    bool HasStatus(const FMenuState& State);

    struct FConfigValues
    {
        FString ConfigVersion;
        FString Vehicle;
        FString Paint;
        TMap<FString, FString> PaintByVehicle;
        FString Track;
        FString Variation;
        FString MapView;
        FString RaceMode;
        FString AICount;
        FString LapCount;
        FString CustomAILineup;
        FString AIVehiclePool;
        FString AIVehicleSlots;
        FString TimeOfDay;
        FString Weather;
        FString TireCompound;
        FString WeatherRate;
        FString WeatherSeed;
        FString SettingsCommand;

        bool AnySelection() const;
    };

    // Migrates a legacy v1 user MainMenu.ini (ConfigVersion < 2) in-place, preserving
    // Vehicle/Paint/Track/Variation/MapView while upgrading legacy RaceMode=solo defaults
    // to Race / 7 AI / 3 Laps. Returns true if migration was performed.
    bool MigrateLegacyUserConfig(FConfigValues& InOutUser);

    FConfigValues ReadConfigFile(const FString& Path);
    bool WriteUserConfig(const FString& Path, const FMenuState& State, const FString& SettingsCommand);
    // Layers are applied in argument order; unknown values leave the current
    // valid selection untouched.
    void ApplyConfig(FMenuState& State, const FConfigValues& Layer);
    void ResolveConfig(FMenuState& State, const FConfigValues& Defaults, const FConfigValues& User,
                       const FConfigValues& Cli, FString* OutSettingsCommand = nullptr,
                       const TCHAR* CmdLineOverride = nullptr);
    FConfigValues CliConfigFrom(const TCHAR* CmdLine);
    FConfigValues CliConfig();
    FString DefaultMenuConfigPath();
    FString UserMenuConfigPath();
    void LoadMenuState(FMenuState& State, FString* OutSettingsCommand = nullptr);
    bool SaveMenuState(const FMenuState& State, const FString& SettingsCommand);
}
