#pragma once
#include "CoreMinimal.h"
#include "AI/TourAIDriverProfile.h"
#include "Menu/TourInputBindingsData.h"
#include "Menu/TourLocalization.h"
#include "TourAtmosphereTypes.h"
#include "Vehicle/TourVehicleTypes.h"
#include "Vehicle/Physics/TourSteering.h"

namespace TourUltra { struct FVehicleState; }

// Persistent user settings, command-line precedence, menu state machine and
// runtime command generation for the in-game Settings screen.
// Defaults reproduce the existing gameplay/visual/audio behaviour exactly.
namespace TourSettings
{
    enum class EUpscaler : uint8 { Native, TsrQuality, TsrBalanced, DlssQuality, DlssBalanced, DlssPerformance };
    struct FUpscaling
    {
        EUpscaler Mode = EUpscaler::Native;
        bool bRayReconstruction = false;
        bool bReflex = false;
        int32 FrameGeneration = 0; // 0 = Off, 2 = 2x, 3 = 3x, 4 = 4x
        bool bDynamicResolution = false; // Native TSR dynamic resolution (r.DynamicRes.*)
        int32 DynamicResTargetFps = 90;  // Target FPS budget for native TSR dynamic resolution [30..240]
        float DynamicResMinScreenPercentage = 75.f;  // Lower scale bound [50..95]
        float DynamicResMaxScreenPercentage = 100.f; // Upper scale bound [Min..100]

        bool operator==(const FUpscaling& Other) const
        {
            return Mode == Other.Mode && bRayReconstruction == Other.bRayReconstruction &&
                bReflex == Other.bReflex && FrameGeneration == Other.FrameGeneration &&
                bDynamicResolution == Other.bDynamicResolution &&
                DynamicResTargetFps == Other.DynamicResTargetFps &&
                FMath::IsNearlyEqual(DynamicResMinScreenPercentage, Other.DynamicResMinScreenPercentage, 1.e-3f) &&
                FMath::IsNearlyEqual(DynamicResMaxScreenPercentage, Other.DynamicResMaxScreenPercentage, 1.e-3f);
        }
        bool operator!=(const FUpscaling& Other) const { return !(*this == Other); }
    };

    struct FUpscalingCapabilities
    {
        bool bNvidiaPluginsCompiled = false;
        bool bDlssAvailable = false;
        bool bDlssQualitySupported = false;
        bool bDlssBalancedSupported = false;
        bool bDlssPerformanceSupported = false;
        bool bRayReconstructionAvailable = false;
        bool bReflexAvailable = false;
        bool bFrameGenerationAvailable = false;
        bool bFg2xSupported = false;
        bool bFg3xSupported = false;
        bool bFg4xSupported = false;
        bool bRealTimePresent = false;
        FString DlssUnavailableReason;
        FString RayReconstructionUnavailableReason;
        FString ReflexUnavailableReason;
        FString FrameGenerationUnavailableReason;
    };

    struct FUpscalingApplyResult
    {
        EUpscaler AppliedMode = EUpscaler::Native;
        float AppliedScreenPercentage = 100.f;
        bool bDlssActive = false;
        bool bDynamicResolutionActive = false;
        float DynamicResMinScreenPercentage = 100.f;
        float DynamicResMaxScreenPercentage = 100.f;
        float DynamicResTargetFps = 0.f;
        bool bRayReconstructionActive = false;
        bool bReflexActive = false;
        int32 AppliedFrameGeneration = 0;
        bool bRequiresRestart = false;
        FString StatusMessage;
    };

    bool IsDlssUpscaler(EUpscaler Mode);
    FUpscaling ReadDefaultGameUpscaling();
    FUpscaling ResolveUpscaling(const TCHAR* Args, const FUpscaling& Defaults = {});
    FUpscaling ReadUpscaling();

    FUpscalingCapabilities QueryUpscalingCapabilities();
    bool IsDLSSAvailable(FString* OutReason = nullptr);
    bool IsRRAvailable(FString* OutReason = nullptr);
    bool IsFGAvailable(FString* OutReason = nullptr);
    bool IsReflexAvailable(FString* OutReason = nullptr);
    bool IsUpscalerModeAvailable(EUpscaler Mode, FString* OutReason = nullptr);
    bool IsFGMultiplierAvailable(int32 Multiplier, FString* OutReason = nullptr);

    enum class EPhysicsMode : uint8 { Overhaul = 0, Compat = 1 };
    enum class EAIDifficulty : uint8 { Low = 0, Medium = 1, High = 2 };
    enum class ECameraView : uint8 { Close = 0, Far = 1, Hood = 2, Roof = 3, Onboard = 4, Bumper = 5 };
    enum class ETourWindowMode : uint8 { Default = 0, Fullscreen = 1, Windowed = 2 };
    enum class EQualityPreset : uint8 { EngineDefault = 0, Low = 1, Medium = 2, High = 3, Epic = 4, Cinematic = 5 };
    enum class EPerfOverlayMode : uint8 { Off = 0, Compact = 1, Detailed = 2 };
    enum class EHudProfile : uint8 { Full = 0, Minimal = 1, Off = 2 };
    enum class ETcLevel : uint8 { Off = 0, Low = 1, Medium = 2, High = 3 };
    enum class EEspLevel : uint8 { Off = 0, Weak = 1, Strong = 2 };
    enum class EBrakingAid : uint8 { Off = 0, HudCue = 1, AutoBrake = 2 };
    enum class ETourDamageMode : uint8 { Off = 0, Light = 1, Realistic = 2 };
    enum class EAudioOutputMode : uint8 { Headphones = 0, Speakers = 1 };
    enum class EAudioDynamicRange : uint8 { FullSim = 0, LivingRoom = 1, Night = 2 };
    using ECountersteerAssist = TourSteering::ECountersteerAssist;

    // Per-slot pre-race AI personality override state (Bot Item 315).
    // Default resolves bit-for-bit to TourAI::FDriverDNA::DefaultGridArchetype(SlotIndex).
    enum class EAiPersonalityOverrideMode : uint8
    {
        Default = 0,
        Preset = 1,
        Custom = 2
    };

    struct FAiSlotPersonalityOverride
    {
        EAiPersonalityOverrideMode Mode = EAiPersonalityOverrideMode::Default;
        TourAI::EDriverArchetype Archetype = TourAI::EDriverArchetype::Balanced;
        TourAI::FDriverDNA CustomDNA = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced);

        bool Equals(const FAiSlotPersonalityOverride& Other) const;
    };

    TourAI::FDriverDNA ClampDriverDNA(const TourAI::FDriverDNA& InDNA);

    struct FSettingsContext
    {
        bool bHasSequentialGearbox = true;    // false on single-speed EV (SU7 Ultra)
        bool bIsGT3 = false;                  // true on FIA GT3 (Huracan GT3, Porsche 992)
        bool bHardwareWheelConnected = false; // true when DirectInput8 steering wheel is connected
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;

        bool operator==(const FSettingsContext& Other) const
        {
            return bHasSequentialGearbox == Other.bHasSequentialGearbox &&
                bIsGT3 == Other.bIsGT3 &&
                bHardwareWheelConnected == Other.bHardwareWheelConnected &&
                VehicleId == Other.VehicleId;
        }
        bool operator!=(const FSettingsContext& Other) const { return !(*this == Other); }
    };

    ETcLevel QuantizeTcLevel(double TcLevel);
    double TcLevelToScalar(ETcLevel Level);
    double Tc2LevelForVehicle(ETcLevel Level, ETourVehicleId VehicleId);
    EEspLevel QuantizeEspLevel(double EscLevel);
    double EspLevelToScalar(EEspLevel Level);

    enum class ECategory : uint8
    {
        PhysicsBrakes = 0,
        Driving = 1,
        CameraDisplay = 2,
        Audio = 3,
        Controls = 4,
        Bindings = 5,
        Credits = 6,
        Count = 7
    };

    inline constexpr bool IsReadOnlyCategory(ECategory Category)
    {
        return Category == ECategory::Bindings || Category == ECategory::Credits;
    }

    enum class ESettingId : uint8
    {
        Language = 0,
        ManualShiftMode,
        AbsMode,
        TcLevel,
        EscLevel,
        CountersteerAssist,
        BrakingAid,
        DamageMode,
        AiDifficulty,
        AiSpeedCap,
        CameraView,
        FovOffset,
        HeightOffset,
        Hud,
        ProximityRadar,
        HudSafeZoneMarginPct,
        StandingsGapMode,
        SpectateBroadcastHud,
        ManualCooldownLap,
        PerfOverlay,
        WindowMode,
        Resolution,
        VSync,
        FpsCap,
        Quality,
        Reflections,
        Clouds,
        Upscaler,
        Reflex,
        RayReconstruction,
        FrameGeneration,
        AudioMaster,
        AudioEngine,
        AudioRivals,
        AudioTires,
        AudioWind,
        AudioMenuMusic,
        AudioOutputMode,
        AudioDynamicRange,
        SteeringSensitivity,
        SteeringCurve,
        SteeringDeadzone,
        BrakeGamma,
        GamepadHaptics,
        FfbGain,
        FfbDamping,
        FfbRoadDetail,
        FfbInvert,
        WheelRotationDeg,
        Count
    };

    enum class EOptionKind : uint8 { Toggle, Choice, Slider, Action };
    enum class EMenuAction : uint8 { None, ApplyAndSave, ResetDefaults, Close };
    enum class ESettingsFocusZone : uint8 { CategoryBar = 0, Options = 1, Actions = 2 };
    enum class ESettingsActionButton : uint8 { ResetDefaults = 0, ApplyAndSave = 1, Back = 2, Count = 3 };

    struct FTourSettings
    {
        // Interface / Localization (persisted in Saved/UserSettings.ini [Interface])
        ETourLanguage Language = ETourLanguage::English;
        // Physics & brakes
        EPhysicsMode PhysicsMode = EPhysicsMode::Overhaul;
        FString BrakeMode = TEXT("race");
        bool bBrakeAssist = false;
        double GripScale = 1.0;
        bool bAbs = true;
        FString AbsMode = TEXT("default"); // Monotonic: off / competition / weak / default / strong
        bool bEbd = true;                  // Road/EV default true; FIA GT3 uses mechanical dual-master balance bar (false) unless bEbdOverridden
        bool bEbdOverridden = false;       // Tracks explicit user/CLI/test EBD override for FIA GT3 authenticity
        ETourDamageMode DamageMode = ETourDamageMode::Light; // Mechanical/aero collision damage mode (Off / Light Auto-Repair / Realistic)
        // Assists
        double TcLevel = 0.25;             // Discrete TC tier scalar (Off 0.00 / Low 0.25 / Medium 0.55 / High 0.85)
        double Tc2Level = 0.50;            // GT3 TC2 ignition-cut severity (auto-coupled to TC tier unless CLI/test overridden)
        bool bTc2Overridden = false;       // Tracks explicit CLI/test TC2 override
        double EscLevel = 0.35;            // Discrete ESP scalar (Off 0.00 / Weak 0.35 / Strong 0.80); GT3 uses 0.0 unless bEscOverridden
        bool bEscOverridden = false;       // Tracks explicit user/CLI ESP override for GT3 authenticity
        ECountersteerAssist CountersteerAssist = ECountersteerAssist::Off; // Gamepad/keyboard oversteer assist (wheel always bypassed)
        double VectorLevel = 0.30;         // SU7 Ultra dual-rear-motor EV only (calibrated 30% factory default, 0% on GT3)
        bool bLaunchControl = true;
        bool bManualShiftMode = false;     // Manual (true) vs Auto (false) sequential gearbox mode (auto-hidden on EV)
        // Driving / AI
        bool bCornerAdvice = true;
        bool bManualCooldownLap = false; // Option C: false = GT7/F1 auto cooldown choreography; true = manual cooldown lap
        EAIDifficulty AiDifficulty = EAIDifficulty::Medium;
        int32 AiSpeedCapKph = 0; // 0 = script default (uncapped interactive AI, 173 benchmark)
        // Camera & display
        ECameraView CameraView = ECameraView::Close;
        double FovOffsetDeg = 0.0;
        double HeightOffsetCm = 0.0;
        EHudProfile HudProfile = EHudProfile::Full; // HUD 2.3B: Full / Minimal / Off preset (persisted in [Display] Hud=)
        bool bHud = true;                  // Compatibility mirror synchronized with (HudProfile != EHudProfile::Off)
        bool bShowProximityRadar = true;
        double HudSafeZoneMarginPct = 0.0; // Ultrawide (>16:9) horizontal HUD rail inset [0.0..0.20]; 16:9/16:10 stay 0%
        bool bSpectateBroadcastHud = true; // HUD 2.1/2.3B: GTWC Spectate Broadcast Lower-Third toggle in [Display]
        uint8 StandingsGapMode = 0;        // HUD 2.1/2.3B: Standings GAP (0) / INT (1) mode in [Display]
        uint8 MfdPinnedPage = 0;           // HUD 2.3B: Persist pinned MFD page (0=Off, 1=Elec, 2=Tyres, 3=Rel, 4=Stint) in [Display]
        EPerfOverlayMode PerfOverlay = EPerfOverlayMode::Compact;
        ETourWindowMode WindowMode = ETourWindowMode::Default;
        FString Resolution = TEXT("default");
        bool bVSync = false;
        int32 FpsCap = 120;
        EQualityPreset Quality = EQualityPreset::EngineDefault;
        bool bReflections = true;
        bool bClouds = true;
        bool bStormLightning = true; // Item 458 M8: subtle distant in-cloud lightning + distant thunder in HeavyRain (default ON)
        // Upscaling & NVIDIA DLSS 4.5 (persisted in Saved/UserSettings.ini [Upscaling])
        EUpscaler Upscaler = EUpscaler::Native;
        bool bReflex = false;
        bool bRayReconstruction = false;
        int32 FrameGeneration = 0; // 0 = Off, 2 = 2x, 3 = 3x, 4 = 4x
        bool bDynamicResolution = false;
        int32 DynamicResTargetFps = 90;
        float DynamicResMinScreenPercentage = 75.f;
        float DynamicResMaxScreenPercentage = 100.f;
        // Session preferences (persisted in Saved/UserSettings.ini [Session], overridden by -TourTrack= / -TourLaps=)
        FString SelectedTrack = TEXT("silverstone-2024-gp");
        int32 SessionLapCount = 3; // [Design] Default 3-lap sprint race (0 = unlimited via CLI -TourLaps=0)
        // Per-slot AI personality overrides (persisted in Saved/UserSettings.ini [AiLineup]; absent keys = DefaultGridArchetype bit-for-bit)
        static constexpr int32 AiPersonalitySlotCount = 8;
        TStaticArray<FAiSlotPersonalityOverride, AiPersonalitySlotCount> AiSlotPersonalities;

        TourAI::EDriverArchetype GetEffectiveAiArchetype(int32 SlotIndex) const;
        TourAI::FDriverDNA GetEffectiveAiDriverDNA(int32 SlotIndex) const;
        bool IsAiSlotCustomPersonality(int32 SlotIndex) const;
        bool IsAiSlotDefaultPersonality(int32 SlotIndex) const;
        void SetAiSlotArchetype(int32 SlotIndex, TourAI::EDriverArchetype Archetype);
        void SetAiSlotCustomDNA(int32 SlotIndex, const TourAI::FDriverDNA& DNA);
        void ResetAiSlotPersonality(int32 SlotIndex);
        void ResetAllAiPersonalities();
        bool HasCustomAiPersonalities() const;
        // Audio
        double MasterVolume = 1.0;
        double EngineVolume = 1.0;
        double RivalVolume = 1.0;
        double TireVolume = 1.0;
        double WindVolume = 1.0;
        double MenuMusicVolume = 1.0;
        EAudioOutputMode AudioOutputMode = EAudioOutputMode::Headphones;
        EAudioDynamicRange AudioDynamicRange = EAudioDynamicRange::FullSim;
        // Controls
        double SteeringSensitivity = 1.0;
        double SteeringCurve = 1.0;
        double SteeringDeadzone = 0.11;
        double BrakeGamma = 1.0; // Analog brake pedal trail-braking gamma [0.80..2.20], default 1.00 (0-ULP linear)
        bool bGamepadHaptics = true;
        double FfbGain = 1.0;
        double FfbDamping = 0.15;
        double FfbRoadDetail = 1.0;
        bool bFfbInvert = false;
        int32 WheelRotationDeg = 540; // 360, 540 (GT3 default), 720, 900

        EBrakingAid GetBrakingAid() const
        {
            if (bBrakeAssist) return EBrakingAid::AutoBrake;
            return bCornerAdvice ? EBrakingAid::HudCue : EBrakingAid::Off;
        }
        void SetBrakingAid(EBrakingAid Mode)
        {
            switch (Mode)
            {
            case EBrakingAid::Off:
                bCornerAdvice = false;
                bBrakeAssist = false;
                break;
            case EBrakingAid::HudCue:
                bCornerAdvice = true;
                bBrakeAssist = false;
                break;
            case EBrakingAid::AutoBrake:
                bCornerAdvice = true;
                bBrakeAssist = true;
                break;
            }
        }
        ETcLevel GetTcTier() const { return QuantizeTcLevel(TcLevel); }
        EEspLevel GetEspTier() const { return QuantizeEspLevel(EscLevel); }

        void SetHudProfile(EHudProfile Profile)
        {
            HudProfile = Profile;
            bHud = (Profile != EHudProfile::Off);
        }
        bool IsHudEnabled() const { return HudProfile != EHudProfile::Off && bHud; }
        bool IsMinimalHud() const { return HudProfile == EHudProfile::Minimal && bHud; }
        bool IsFullHud() const { return HudProfile == EHudProfile::Full && bHud; }

        FUpscaling GetUpscaling() const
        {
            return {Upscaler, bRayReconstruction, bReflex, FrameGeneration,
                bDynamicResolution, DynamicResTargetFps, DynamicResMinScreenPercentage, DynamicResMaxScreenPercentage};
        }
        void SetUpscaling(const FUpscaling& U)
        {
            Upscaler = U.Mode;
            bRayReconstruction = U.bRayReconstruction;
            bReflex = U.bReflex;
            FrameGeneration = U.FrameGeneration;
            bDynamicResolution = U.bDynamicResolution;
            DynamicResTargetFps = U.DynamicResTargetFps;
            DynamicResMinScreenPercentage = U.DynamicResMinScreenPercentage;
            DynamicResMaxScreenPercentage = U.DynamicResMaxScreenPercentage;
        }
        bool Equals(const FTourSettings& Other) const;
        bool PhysicsEquals(const FTourSettings& Other) const;
        bool UpscalingEquals(const FTourSettings& Other) const;
    };

    struct FOptionDef
    {
        ESettingId Id;
        ECategory Category;
        EOptionKind Kind;
        const TCHAR* Label;
        const TCHAR* Section;
        const TCHAR* Key;
        const TCHAR* Description;
        double Min = 0.0;
        double Max = 1.0;
        double Step = 0.05;
        bool bPercent = false;
        const TCHAR* Unit = TEXT("");
    };

    const TArray<FOptionDef>& Options();
    const FOptionDef* FindOption(ESettingId Id);
    const TCHAR* OptionLabel(ESettingId Id);
    const TCHAR* OptionDescription(ESettingId Id);
    const TCHAR* CategoryName(ECategory Category);
    TArray<ESettingId> CategoryOptions(ECategory Category);
    TArray<ESettingId> CategoryOptions(ECategory Category, const FSettingsContext& Context);
    bool IsSettingVisible(ESettingId Id, const FSettingsContext& Context);
    TArray<FString> ChoiceKeys(ESettingId Id);
    TArray<FString> ChoiceLabels(ESettingId Id);
    FString ValueText(const FTourSettings& Settings, ESettingId Id);
    double NumericValue(const FTourSettings& Settings, ESettingId Id);
    bool IsAdjustable(ESettingId Id);
    bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, const FUpscalingCapabilities& Caps,
        bool bIsGT3, FString* OutReason = nullptr);
    bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, const FUpscalingCapabilities& Caps,
        FString* OutReason = nullptr);
    bool IsSettingAvailable(ESettingId Id, const FTourSettings& Draft, FString* OutReason = nullptr);
    bool AdjustValue(FTourSettings& Settings, ESettingId Id, int32 Direction);
    bool ActivateValue(FTourSettings& Settings, ESettingId Id);
    void ResetToDefaults(FTourSettings& Settings);
    void Validate(FTourSettings& Settings);
    FString NormalizeBrakeMode(const FString& Mode, bool bFromCommandLine = false);

    // Persistent INI file (Saved/UserSettings.ini by default).
    FString DefaultConfigPath();
    FString ResolveConfigPath(const TCHAR* CommandLine);
    FString FriendlyPath(const FString& AbsolutePath);
    bool LoadFromFile(FTourSettings& InOut, const FString& Path, FString* OutError = nullptr);
    bool SaveToFile(const FTourSettings& Settings, const FString& Path, FString* OutError = nullptr);

    struct FCliOverrides
    {
        bool bIgnoreUserSettings = false;
        bool bResetSettings = false;
        bool bUseUserSettings = false;
        TOptional<EPhysicsMode> PhysicsMode;
        TOptional<FString> BrakeMode;
        TOptional<bool> BrakeAssist;
        TOptional<double> GripScale;
        TOptional<double> BrakeGamma;
        TOptional<EHudProfile> HudProfile;
        TOptional<double> HudSafeZoneMarginPct;
        TOptional<ETourDamageMode> DamageMode;
        TOptional<FString> AssistPreset;
        TOptional<bool> Abs;
        TOptional<FString> AbsMode;
        TOptional<bool> Ebd;
        TOptional<bool> EbdPerWheel;
        TOptional<double> TcLevel;
        TOptional<double> Tc2Level;
        TOptional<double> EscLevel;
        TOptional<ECountersteerAssist> CountersteerAssist;
        TOptional<double> VectorLevel;
        TOptional<bool> LaunchControl;
        TOptional<bool> ManualShiftMode;
        TOptional<int32> LaunchMode;
        TOptional<double> Wetness;
        TOptional<bool> WheelDynamics;
        TOptional<bool> WheelSensor;
        TOptional<EAIDifficulty> AiDifficulty;
        TOptional<int32> AiSpeedCap;
        TOptional<bool> CornerAdvice;
        TOptional<bool> ManualCooldownLap;
        TOptional<ECameraView> CameraView;
        TOptional<EPerfOverlayMode> PerfOverlay;
        TOptional<EUpscaler> Upscaler;
        TOptional<bool> RayReconstruction;
        TOptional<bool> Reflex;
        TOptional<int32> FrameGeneration;
        TOptional<bool> DynamicResolution;
        TOptional<int32> DynamicResTargetFps;
        TOptional<float> DynamicResMinPct;
        TOptional<float> DynamicResMaxPct;
        TOptional<FString> Track;
        TOptional<int32> LapCount;
        TOptional<ETourLanguage> Language;
        TOptional<bool> StormLightning;
        bool bDisplayCliOverride = false;
        bool bQualityCliOverride = false;
        bool bFpsCliOverride = false;
        bool bVsyncCliOverride = false;
        bool bAudioCliOverride = false;
        TArray<FString> ActiveOverrides;
    };
    FCliOverrides ParseCommandLine(const TCHAR* Args);
    FTourSettings Resolve(const FTourSettings& Defaults, const FTourSettings& Saved, const FCliOverrides& Cli);

    // [Real/Estimated] Bosch M5 GT3 Motorsport ABS wet-track overlay parameters:
    // preserves FIA GT3 cast-iron Brembo hardware, dual-master hydraulics, and
    // disabled EV regen while adjusting wet ABS slip regulation for grooved wet tires.
    inline constexpr double Gt3WetAbsTargetSlip = 0.095;    // dimensionless, GT3 wet ABS regulated slip target
    inline constexpr double Gt3WetAbsLowSlip = 0.080;       // dimensionless, GT3 wet ABS release hysteresis floor
    inline constexpr double Gt3WetAbsHighSlip = 0.135;      // dimensionless, GT3 wet ABS high-slip dump onset
    inline constexpr double Gt3WetInitialBrakeTempC = 60.0; // C, wet formation-lap cast-iron rotor temperature

    // AI 4.3 Wave 1 (P0-01): Build isolated AI participant settings from session settings.
    // Propagates track/session rules (GripScale, BrakeMode, AiDifficulty, AiSpeedCapKph, PhysicsMode)
    // while strictly isolating player personal driving controls (auto sequential shift, active ABS/EBD,
    // competition TC/TC2/ESC, active launch control, no player brake/countersteer aids).
    FTourSettings MakeAiParticipantSettings(const FTourSettings& SessionSettings);

    // Session-init physics setup: resets dynamic vehicle state and applies all
    // profile-dependent physics/brake/assist settings (session init / ReturnToGrid).
    // Active defaults leave FVehicleState identical to FVehicleState::Reset().
    void InitializePhysics(const FTourSettings& Settings, TourUltra::FVehicleState& State);
    // Mid-session live settings update: updates ONLY configuration fields
    // (AssistConfig, BrakeControllerConfig ABS/EBD/wet config, bManualShiftMode,
    // bThermal, bSurfaceActive, etc.) WITHOUT calling State.Reset(), preserving
    // live Gear, EngineRpm, TurboBoostNorm, WheelOmega, UnsprungZ/Vz, Thermal3Zone,
    // BrakeControllerState.Thermal, and BrakeSurfaceState.
    void UpdateLivePhysicsSettings(const FTourSettings& Settings, TourUltra::FVehicleState& State);
    // Compatibility wrapper delegating to InitializePhysics() for existing callers/tests.
    void ApplyPhysics(const FTourSettings& Settings, TourUltra::FVehicleState& State);
    // Wave 1B: Mount session tire compound (Slick = PirelliDheGT3 vs Wet = PirelliWhbGT3 on GT3;
    // RoadSport on SU7) independently of binary BrakeControllerConfig.bWetMode.
    void ApplyTireCompound(ETourTireCompound Compound, TourUltra::FVehicleState& State,
        bool bResetDynamicState = true);
    // Apply Step 3 CLI assist extras (preset internals, ABS mode, EBD per-wheel,
    // launch mode, wetness, wheel dynamics/sensor) while respecting resolved
    // Settings, preserving per-vehicle geometry/hardware, and leaving Compat untouched.
    void ApplyCliAssistOverrides(const FCliOverrides& Cli, const FTourSettings& Settings,
        TourUltra::FVehicleState& State);

    TArray<FString> BuildAudioCommands(const FTourSettings& Settings);
    TArray<FString> BuildDisplayCommands(const FTourSettings& Settings, int32 DefaultQualityLevel,
        int32 CurrentWidth, int32 CurrentHeight, bool bApplyWindow);
    FString SettingsSummary(const FTourSettings& Settings, const FString& Path, bool bLoadedFile,
        bool bIgnoredSaved, const FCliOverrides& Cli);

    struct FTourSettingsMenu
    {
        bool bOpen = false;
        bool bDirty = false;
        int32 Category = 0;
        int32 Selection = 0;
        ESettingsFocusZone FocusZone = ESettingsFocusZone::Options;
        ESettingsActionButton ActionButton = ESettingsActionButton::Back;
        TourBindings::EBindingViewTab BindingsTab = TourBindings::EBindingViewTab::Gamepad;
        TourBindings::EBindingPadContext BindingsContext = TourBindings::EBindingPadContext::Driving;
        FSettingsContext Context;
        FTourSettings Draft;

        bool IsReadOnly() const { return IsReadOnlyCategory(static_cast<ECategory>(Category)); }
        bool IsBindingsCategory() const { return Category == static_cast<int32>(ECategory::Bindings); }
        bool IsCreditsCategory() const { return Category == static_cast<int32>(ECategory::Credits); }
        void SetBindingsTab(TourBindings::EBindingViewTab InTab) { BindingsTab = InTab; }
        void ToggleBindingsTab()
        {
            BindingsTab = (BindingsTab == TourBindings::EBindingViewTab::Gamepad)
                ? TourBindings::EBindingViewTab::Keyboard
                : TourBindings::EBindingViewTab::Gamepad;
        }
        void SetBindingsContext(TourBindings::EBindingPadContext InContext) { BindingsContext = InContext; }
        void ToggleBindingsContext()
        {
            BindingsContext = (BindingsContext == TourBindings::EBindingPadContext::Driving)
                ? TourBindings::EBindingPadContext::Spectate
                : TourBindings::EBindingPadContext::Driving;
        }

        void Open(const FTourSettings& Active);
        void Open(const FTourSettings& Active, const FSettingsContext& InContext);
        void SetContext(const FSettingsContext& InContext);
        void Close();
        void MoveCategory(int32 Delta);
        void MoveSelection(int32 Delta);
        void NavigateVertical(int32 Delta);
        void MoveActionButton(int32 Delta);
        bool IsActionEnabled(ESettingsActionButton Button) const;
        void EnsureValidFocusZone();
        int32 RowCount() const;
        ESettingId RowId(int32 Index) const;
        ESettingId SelectedId() const;
        bool AdjustSelected(int32 Direction);
        EMenuAction ActivateSelected();
        void ResetDefaults();
    };
}

using ETourDamageMode = TourSettings::ETourDamageMode;
