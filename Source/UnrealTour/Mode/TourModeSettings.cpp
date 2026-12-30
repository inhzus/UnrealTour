#include "../TourMode.h"
#include "TourModeInternal.h"
#include "../HUD/TourHudViewContracts.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Rendering/TourLookDev.h"
#include "../Rendering/TourVramBudget.h"
#include "../Vehicle/Physics/TourAssists.h"
#include "../Vehicle/Physics/TourBrakeController.h"
#include "../Vehicle/Physics/TourRoadRoughness.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

void ATourDriver::ExecuteSettingsCommands(const TArray<FString>& Commands)
{
    if (!GEngine || !GetWorld()) return;
    for (const FString& Command : Commands)
    {
        GEngine->Exec(GetWorld(), *Command);
    }
}

void ATourDriver::LoadResolvedSettings()
{
    const TCHAR* Args = FCommandLine::Get();
    SettingsPath = TourSettings::ResolveConfigPath(Args);
    SettingsCli = TourSettings::ParseCommandLine(Args);
    TourSettings::FTourSettings Defaults;
    TourSettings::ResetToDefaults(Defaults);
    Defaults.SetUpscaling(TourSettings::ReadDefaultGameUpscaling());
    TourSettings::Validate(Defaults);
    if (SettingsCli.bResetSettings)
    {
        TourSettings::SaveToFile(Defaults, SettingsPath);
        UE_LOG(LogTemp, Display, TEXT("TOUR settings reset to defaults file=%s"),
            *TourSettings::FriendlyPath(SettingsPath));
    }
    TourSettings::FTourSettings Saved = Defaults;
    bSettingsLoadedFile = false;
    if (!SettingsCli.bIgnoreUserSettings)
        bSettingsLoadedFile = TourSettings::LoadFromFile(Saved, SettingsPath);
    Settings = TourSettings::Resolve(Defaults, Saved, SettingsCli);
    int32 CliClouds = -1;
    if (FParse::Param(Args, TEXT("TourNoClouds")))
    {
        Settings.bClouds = false;
    }
    else if (FParse::Value(Args, TEXT("TourClouds="), CliClouds))
    {
        Settings.bClouds = (CliClouds != 0);
    }
    TourLoc::SetLanguage(Settings.Language);
    HudRuntimeState.SyncFromSettings(Settings);
    SettingsMenu.Close();
    if (const IConsoleVariable* Quality = IConsoleManager::Get().FindConsoleVariable(TEXT("sg.ViewDistanceQuality")))
        DefaultScalabilityLevel = FMath::Clamp(Quality->GetInt(), 0, 4);
    UE_LOG(LogTemp, Display, TEXT("TOUR settings %s"),
        *TourSettings::SettingsSummary(Settings, SettingsPath, bSettingsLoadedFile, SettingsCli.bIgnoreUserSettings, SettingsCli));
}

void ATourDriver::ApplyPhysicsSettings(bool bLog)
{
    const bool bUseAiSettings = bParticipantCar || IsSpectatorSession();
    const TourSettings::FTourSettings BaseSettings = bUseAiSettings
        ? TourSettings::MakeAiParticipantSettings(Settings)
        : Settings;
    bPhysicsCompat = (BaseSettings.PhysicsMode == TourSettings::EPhysicsMode::Compat) && !bGT3;
    TourSettings::FTourSettings EffectiveSettings = BaseSettings;
    if (bGT3)
    {
        EffectiveSettings.PhysicsMode = TourSettings::EPhysicsMode::Overhaul;
    }
    // P1-7: Always populate TireState.Profile unconditionally for ALL 6 vehicles
    // (Xiaomi SU7 Ultra + all 5 GT3s) before InitializePhysics().
    TireState.Profile = TourVehicleRegistry::MakeProfile(Vehicle());
    // Single source of truth for SU7 Ultra and all 5 GT3s (session init / ReturnToGrid).
    TourSettings::InitializePhysics(EffectiveSettings, TireState);
    // Wave 2B: Mount resolved session tire compound (Pirelli WHB Full-Wet vs Pirelli DHE Dry Slick)
    // decoupled from legacy -TourBrakeMode=wet. Dry Clear + Auto resolves to Slick (exact 0 dry diff).
    if (EffectiveSettings.BrakeMode != TEXT("wet"))
    {
        const ETourResolvedWeatherState InitWxState =
            TourAtmosphere::ResolveInitialWeatherState(Menu.Weather, SessionWeatherSeed);
        ActiveTireCompound = TourAtmosphere::ResolveStartingTireCompound(
            SessionTireCompoundSetting, Menu.Weather, InitWxState);
        if (ActiveTireCompound == ETourTireCompound::Wet)
        {
            TourSettings::ApplyTireCompound(ETourTireCompound::Wet, TireState, true);
        }
    }
    if (FParse::Param(FCommandLine::Get(), TEXT("TourContactLegacy"))) TireState.bContactFootprint = false;
    TireState.bRoadRoughnessActive = !bStraight && !bStraightTest &&
        TourRoadRoughness::ShouldEnableRoadRoughness(false, bPhysicsCompat);
    if (!bUseAiSettings)
    {
        TourSettings::ApplyCliAssistOverrides(SettingsCli, EffectiveSettings, TireState);
    }
    bBrakeAssistAid = EffectiveSettings.bBrakeAssist;
    GripScale = EffectiveSettings.GripScale;
    const bool bAbsEnabledInit = !bPhysicsCompat && TireState.BrakeControllerConfig.Abs.bEnabled &&
        TireState.BrakeControllerConfig.Abs.Mode != TourBrakeController::EAbsMode::Off;
    Powertrain.AbsMode = bAbsEnabledInit ? 1 : 0;
    Powertrain.AbsLevel = bAbsEnabledInit ? int32(TireState.BrakeControllerConfig.Abs.Mode) : 0;
    Powertrain.bEbdEnabled = !bPhysicsCompat && TireState.BrakeControllerConfig.Ebd.bEnabled;
    if (bLog)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR physics mode=%s"), bPhysicsCompat ? TEXT("compat") : TEXT("active"));
        if (bPhysicsCompat)
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR assists compat rollback (CLI overrides ignored)"));
        }
        else
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR brake mode=%s"), *Settings.BrakeMode);
            UE_LOG(LogTemp, Display,
                TEXT("TOUR assists preset=%s abs=%d abs_mode=%s ebd=%d tc=%.2f esc=%.2f vector=%.2f launch=%.2f launch_mode=%d wheel_dyn=%d wheel_sensor=%d wet=%d"),
                TourAssists::PresetName(TourAssists::EPreset(TireState.AssistConfig.Preset)),
                int32(TireState.BrakeControllerConfig.Abs.bEnabled),
                TourBrakeController::AbsModeName(TireState.BrakeControllerConfig.Abs.Mode),
                int32(TireState.BrakeControllerConfig.Ebd.bEnabled), TireState.AssistConfig.TcLevel,
                TireState.AssistConfig.EscLevel, TireState.AssistConfig.VectorLevel, TireState.AssistConfig.LaunchLevel,
                TireState.AssistConfig.LaunchMode, int32(TireState.bWheelDynamics),
                int32(TireState.AssistConfig.bUseWheelSlipSensor), int32(TireState.BrakeControllerConfig.bWetMode));
        }
    }
}

void ATourDriver::ApplyWindowResCommand()
{
    if (Settings.WindowMode == TourSettings::ETourWindowMode::Default && Settings.Resolution == TEXT("default")) return;
    int32 Width = 1920, Height = 1080;
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        PC->GetViewportSize(Width, Height);
    const TArray<FString> Commands = TourSettings::BuildDisplayCommands(Settings, DefaultScalabilityLevel, Width, Height, true);
    for (const FString& Command : Commands)
    {
        if (!Command.StartsWith(TEXT("r.SetRes "))) continue;
        ExecuteSettingsCommands(TArray<FString>{Command});
        UE_LOG(LogTemp, Display, TEXT("TOUR settings window %s"), *Command);
    }
}

void ATourDriver::RebuildSharedBrakePlan()
{
    SharedHighBrakePlan = {};
    if (bStraight || Route.Points.Num() < 4) return;
    TourDrive::FVehicleEnvelope Env;
    if (bGT3) Env.UseGT3(GripScale, TireState);
    else if (bUltra) Env.UseUltra(GripScale, bPhysicsCompat, *Settings.BrakeMode);
    else Env.Mass = TourModeInternal::LegacyCarMassKg;
    if (Chassis)
        Env.HalfWidth = FMath::Max(Env.HalfWidth, .01 * Chassis->GetScaledBoxExtent().Y);
    SharedHighBrakePlan = TourDrive::FRacingDriver::BuildSharedHighPlan(Route, Env, 0.);
}

void ATourDriver::ApplyRuntimeSettings(bool bStartup, const TourSettings::FTourSettings* Previous)
{
    using namespace TourSettings;
    if (bStartup || !Previous || Previous->Language != Settings.Language)
        TourLoc::SetLanguage(Settings.Language);
    if (bStartup || !Previous ||
        Previous->MfdPinnedPage != Settings.MfdPinnedPage ||
        Previous->StandingsGapMode != Settings.StandingsGapMode ||
        Previous->bSpectateBroadcastHud != Settings.bSpectateBroadcastHud)
    {
        HudRuntimeState.SyncFromSettings(Settings);
    }
    const bool bPhysicsChanged = bStartup || !Previous || !Previous->PhysicsEquals(Settings);
    if (bPhysicsChanged)
    {
        auto ApplyLivePhysics = [](ATourDriver& Driver)
        {
            // P0-2: Mid-session settings changes update ONLY config fields, preserving
            // live Gear, EngineRpm, TurboBoostNorm, WheelOmega, UnsprungZ/Vz, Thermal3Zone,
            // BrakeControllerState.Thermal, and BrakeSurfaceState.
            Driver.bPhysicsCompat = (Driver.Settings.PhysicsMode == TourSettings::EPhysicsMode::Compat) && !Driver.bGT3;
            const bool bUseAiLive = Driver.bParticipantCar || Driver.IsSpectatorSession();
            TourSettings::FTourSettings EffectiveSettings = bUseAiLive
                ? TourSettings::MakeAiParticipantSettings(Driver.Settings)
                : Driver.Settings;
            if (Driver.bGT3)
            {
                EffectiveSettings.PhysicsMode = TourSettings::EPhysicsMode::Overhaul;
            }
            TourSettings::UpdateLivePhysicsSettings(EffectiveSettings, Driver.TireState);
            if (EffectiveSettings.BrakeMode != TEXT("wet") && Driver.ActiveTireCompound == ETourTireCompound::Wet)
            {
                TourSettings::ApplyTireCompound(ETourTireCompound::Wet, Driver.TireState, false);
            }
            if (FParse::Param(FCommandLine::Get(), TEXT("TourContactLegacy"))) Driver.TireState.bContactFootprint = false;
            Driver.TireState.bRoadRoughnessActive = !Driver.bStraight && !Driver.bStraightTest &&
                TourRoadRoughness::ShouldEnableRoadRoughness(false, Driver.bPhysicsCompat);
            if (!bUseAiLive)
            {
                TourSettings::ApplyCliAssistOverrides(Driver.SettingsCli, EffectiveSettings, Driver.TireState);
            }
            Driver.bBrakeAssistAid = EffectiveSettings.bBrakeAssist;
            Driver.GripScale = EffectiveSettings.GripScale;
            const bool bAbsEnabledLive = !Driver.bPhysicsCompat && Driver.TireState.BrakeControllerConfig.Abs.bEnabled &&
                Driver.TireState.BrakeControllerConfig.Abs.Mode != TourBrakeController::EAbsMode::Off;
            Driver.Powertrain.AbsMode = bAbsEnabledLive ? 1 : 0;
            Driver.Powertrain.AbsLevel = bAbsEnabledLive ? int32(Driver.TireState.BrakeControllerConfig.Abs.Mode) : 0;
            Driver.Powertrain.bEbdEnabled = !Driver.bPhysicsCompat && Driver.TireState.BrakeControllerConfig.Ebd.bEnabled;
        };

        if (bStartup)
        {
            ApplyPhysicsSettings(!bSettingsRuntimeApplied);
        }
        else
        {
            ApplyLivePhysics(*this);
        }
        if (!bStartup && !bMenu)
        {
            RebuildSharedBrakePlan();
            const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
            const int32 LiveCap = Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0;
            // AI 4.3 Wave 2 (P1-08): Include Spectate Car 0 (this) in live physics replans AND preserve
            // live runtime filter/controller state (zero steer/throttle/TotalDistanceM jump!).
            if (bAutoDrive && Racer && AutoLapGoal == 0)
            {
                TourDrive::FVehicleEnvelope SelfEnv;
                if (bGT3) SelfEnv.UseGT3(GripScale, TireState);
                else if (bUltra) SelfEnv.UseUltra(GripScale, bPhysicsCompat, *Settings.BrakeMode);
                else SelfEnv.Mass = TourModeInternal::LegacyCarMassKg;
                if (Chassis)
                    SelfEnv.HalfWidth = FMath::Max(SelfEnv.HalfWidth, .01 * Chassis->GetScaledBoxExtent().Y);
                SpeedCap = LiveCap;
                Racer->ReplanPreservingRuntimeState(Route, SelfEnv, LiveCap, Diff, DriverIdentity.Personality, &DriverIdentity.DriverDNA);
            }
            for (ATourDriver* Car : RaceCars)
            {
                if (!IsValid(Car) || Car == this) continue;
                Car->Settings = TourSettings::MakeAiParticipantSettings(Settings);
                ApplyLivePhysics(*Car);
                if (Car->Racer && AutoLapGoal == 0)
                {
                    TourDrive::FVehicleEnvelope Env;
                    if (Car->bGT3) Env.UseGT3(Car->GripScale, Car->TireState);
                    else if (Car->bUltra) Env.UseUltra(Car->GripScale, Car->bPhysicsCompat, *Car->Settings.BrakeMode);
                    else Env.Mass = TourModeInternal::LegacyCarMassKg;
                    if (Car->Chassis)
                        Env.HalfWidth = FMath::Max(Env.HalfWidth, .01 * Car->Chassis->GetScaledBoxExtent().Y);
                    Car->SpeedCap = LiveCap;
                    Car->Racer->ReplanPreservingRuntimeState(Route, Env, LiveCap, Diff, Car->DriverIdentity.Personality, &Car->DriverIdentity.DriverDNA);
                }
            }
        }
    }

    if (bStartup || !Previous || Previous->CameraView != Settings.CameraView)
        Chase.View = static_cast<FTourChaseCamera::EView>(static_cast<uint8>(Settings.CameraView));
    if (bStartup || !Previous || Previous->bCornerAdvice != Settings.bCornerAdvice ||
        Previous->bBrakeAssist != Settings.bBrakeAssist)
        bShowCue = Settings.bCornerAdvice;
    SyncWheelDeviceConfig();
    if (!Settings.bGamepadHaptics || Settings.FfbGain <= TourHaptics::Defaults::MinActiveGain)
        StopGamepadHaptics();
    const bool bAiChanged = bStartup || !Previous ||
        Previous->AiSpeedCapKph != Settings.AiSpeedCapKph ||
        Previous->AiDifficulty != Settings.AiDifficulty;
    if (bAiChanged && AutoLapGoal == 0 && ((bAutoDrive && Racer) || RaceCars.Num() > 1))
    {
        SpeedCap = Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0;
        const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
        if (bAutoDrive && Racer)
            Racer->ReplanPreservingRuntimeState(Route, Racer->Car, SpeedCap, Diff, DriverIdentity.Personality, &DriverIdentity.DriverDNA);
        for (ATourDriver* Car : RaceCars)
        {
            if (IsValid(Car) && Car != this && Car->Racer)
            {
                Car->Settings = TourSettings::MakeAiParticipantSettings(Settings);
                Car->SpeedCap = SpeedCap;
                Car->Racer->ReplanPreservingRuntimeState(Route, Car->Racer->Car, SpeedCap, Diff, Car->DriverIdentity.Personality, &Car->DriverIdentity.DriverDNA);
            }
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR settings AI difficulty=%s cap=%d"),
            TourDrive::DifficultyName(Diff), SpeedCap);
    }

    // When InitDrive() runs after BeginPlay() already applied identical runtime settings
    // (e.g. starting drive from Main Menu), compare against LastAppliedRuntimeSettings so we
    // skip redundant DLSS/Streamline re-initialization and display console commands.
    const TourSettings::FTourSettings* EffectivePrev =
        Previous ? Previous : (bSettingsRuntimeApplied ? &LastAppliedRuntimeSettings : nullptr);

    const bool bAudioChanged = !EffectivePrev ||
        !FMath::IsNearlyEqual(EffectivePrev->MasterVolume, Settings.MasterVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(EffectivePrev->EngineVolume, Settings.EngineVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(EffectivePrev->RivalVolume, Settings.RivalVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(EffectivePrev->TireVolume, Settings.TireVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(EffectivePrev->WindVolume, Settings.WindVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(EffectivePrev->MenuMusicVolume, Settings.MenuMusicVolume, 1.e-6) ||
        EffectivePrev->AudioOutputMode != Settings.AudioOutputMode ||
        EffectivePrev->AudioDynamicRange != Settings.AudioDynamicRange;
    if (bAudioChanged && !(bStartup && SettingsCli.bAudioCliOverride))
        ExecuteSettingsCommands(BuildAudioCommands(Settings));

    const bool bDisplayChanged = !EffectivePrev ||
        EffectivePrev->WindowMode != Settings.WindowMode || EffectivePrev->Resolution != Settings.Resolution ||
        EffectivePrev->bVSync != Settings.bVSync || EffectivePrev->FpsCap != Settings.FpsCap ||
        EffectivePrev->Quality != Settings.Quality || EffectivePrev->bReflections != Settings.bReflections ||
        EffectivePrev->bClouds != Settings.bClouds;
    if (bDisplayChanged)
    {
        if (!bStartup && Previous && Previous->Quality != Settings.Quality &&
            Settings.Quality == EQualityPreset::EngineDefault)
        {
            ExecuteSettingsCommands(TArray<FString>{FString::Printf(TEXT("Scalability %d"), DefaultScalabilityLevel)});
        }
        TArray<FString> Display = BuildDisplayCommands(Settings, DefaultScalabilityLevel, 0, 0, false);
        if (bStartup)
        {
            TArray<FString> Filtered;
            for (const FString& Command : Display)
            {
                if (SettingsCli.bQualityCliOverride &&
                    (Command.StartsWith(TEXT("Scalability ")) || Command.StartsWith(TEXT("r.Lumen.Reflections.Allow ")))) continue;
                if (SettingsCli.bFpsCliOverride && Command.StartsWith(TEXT("t.MaxFPS "))) continue;
                if (SettingsCli.bVsyncCliOverride && Command.StartsWith(TEXT("r.VSync "))) continue;
                Filtered.Add(Command);
            }
            ExecuteSettingsCommands(Filtered);
        }
        else
        {
            ExecuteSettingsCommands(Display);
            ApplyWindowResCommand();
        }
        const bool bCloudsToggled = !EffectivePrev || EffectivePrev->bClouds != Settings.bClouds;
        if (!(bStartup && SettingsCli.bQualityCliOverride))
        {
            if (bCloudsToggled && !bStartup)
            {
                // Immediately recompute SkyAtmosphere fallback + cloud visibility + SkyLight recapture.
                ApplyActiveAtmosphere();
            }
            else
            {
                FTourLookDev::SetCloudsVisible(GetWorld(), Settings.bClouds);
            }
        }
    }
    const bool bUpscalingChanged = !EffectivePrev || !EffectivePrev->UpscalingEquals(Settings);
    if (bUpscalingChanged)
    {
        LastUpscalingApply = FTourLookDev::ApplyUpscaling(Settings.GetUpscaling(), !bStartup);
    }
    if (bStartup || bDisplayChanged || bUpscalingChanged)
    {
        TourVramBudget::RefreshAndApplyActiveBudget(
            FTourLookDev::IsShowroomHeroRenderingActive(),
            LastUpscalingApply.bDlssActive,
            bStartup && !bSettingsRuntimeApplied);
    }
    if (PerfOverlay)
    {
        PerfOverlay->SetEnabled(Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off && !bMenu);
    }
    if (bStartup && !bSettingsRuntimeApplied)
    {
        bPendingWindowApply = !SettingsCli.bDisplayCliOverride &&
            (Settings.WindowMode != ETourWindowMode::Default || Settings.Resolution != TEXT("default"));
    }
    LastAppliedRuntimeSettings = Settings;
    bSettingsRuntimeApplied = true;
}

void ATourDriver::SanitizePlayerDebugBindings(APlayerController* PC)
{
    if (!PC || !PC->PlayerInput) return;
    TArray<FKeyBind>& Bindings = PC->PlayerInput->DebugExecBindings;
    const int32 Removed = Bindings.RemoveAll([](const FKeyBind& Bind)
    {
        const FString Cmd = Bind.Command.TrimStartAndEnd();
        if (Cmd.StartsWith(TEXT("viewmode"), ESearchCase::IgnoreCase) ||
            Cmd.Equals(TEXT("ToggleDebugCamera"), ESearchCase::IgnoreCase))
            return true;
        return Bind.Key == EKeys::F1 || Bind.Key == EKeys::F2 ||
            Bind.Key == EKeys::F3 || Bind.Key == EKeys::F4 || Bind.Key == EKeys::F5 ||
            Bind.Key == EKeys::F6 || Bind.Key == EKeys::F7 ||
            Bind.Key == EKeys::PageUp || Bind.Key == EKeys::PageDown ||
            Bind.Key == EKeys::LeftShift || Bind.Key == EKeys::RightShift ||
            Bind.Key == EKeys::Semicolon;
    });
    if (Removed > 0)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR input sanitized %d conflicting UE DebugExecBindings"), Removed);
    }
}

TourSettings::FSettingsContext ATourDriver::GetSettingsContext() const
{
    const TourVehicleRegistry::FVehicleEntry* Entry = ActiveCar;
    if (bMenu)
    {
        const TourMenu::FVehicleEntry& MenuVeh = TourMenu::GetVehicle(Menu);
        if (const TourVehicleRegistry::FVehicleEntry* Found = TourVehicleRegistry::Find(MenuVeh.RegistryId))
        {
            Entry = Found;
        }
    }
    TourSettings::FSettingsContext Ctx;
    Ctx.VehicleId = Entry ? Entry->Model : ETourVehicleId::Su7Ultra;
    Ctx.bIsGT3 = Entry ? Entry->bGT3() : bGT3;
    Ctx.bHasSequentialGearbox = Entry ? Entry->HasSequentialGearbox() : bGT3;
    Ctx.bHardwareWheelConnected = IsHardwareWheelConnected();
    return Ctx;
}

void ATourDriver::OpenSettings()
{
    if (SettingsMenu.bOpen) return;
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        SanitizePlayerDebugBindings(PC);
    SettingsMenu.Open(Settings, GetSettingsContext());
    if (!bUpscalingCapsCached)
    {
        CachedUpscalingCaps = TourSettings::QueryUpscalingCapabilities();
        bUpscalingCapsCached = true;
        ++UpscalingCapsQueryCount;
    }
    SettingsOpenedFrame = GFrameCounter;
    SettingsInputClock = 0.;
    SettingsVertRepeatAt = 0.;
    SettingsVertRepeatDir = 0;
    SettingsSliderRepeatAt = 0.;
    SettingsSliderRepeatDir = 0;
    bMenuOverlay = bMenu;
    MenuRepeatKey = FKey();
    APlayerController* PC = Cast<APlayerController>(GetController());
    bSettingsOwnCursor = PC && !PC->bShowMouseCursor && !GIsAutomationTesting &&
        !FParse::Param(FCommandLine::Get(), TEXT("TourSettingsShot"));
    if (bSettingsOwnCursor)
    {
        PC->bShowMouseCursor = true;
        FocusGameViewportForMenu(PC, true);
    }
    else if (PC)
    {
        FocusGameViewportForMenu(PC, false);
    }
    SetMenuSlateNavigationSuppressed(true);
    SettingsStatus.Reset();
    SettingsStatusUntil = 0.f;
    UE_LOG(LogTemp, Display, TEXT("TOUR settings menu open"));
}

void ATourDriver::CloseSettings()
{
    if (!SettingsMenu.bOpen) return;
    const bool bReturnToPauseMenu = !bMenu && PauseMenu.bOpen && PauseMenu.bOpenedSettingsFromPause;
    if (bSettingsOwnCursor && !bReturnToPauseMenu)
    {
        if (APlayerController* PC = Cast<APlayerController>(GetController()))
        {
            PC->bShowMouseCursor = false;
            PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
        }
        bSettingsOwnCursor = false;
    }
    else if (bReturnToPauseMenu)
    {
        bSettingsOwnCursor = false;
    }
    SettingsMenu.Close();
    TourLoc::SetLanguage(Settings.Language);
    SettingsVertRepeatDir = 0;
    SettingsSliderRepeatDir = 0;
    bMenuOverlay = false;
    SetMenuSlateNavigationSuppressed(bMenu || bReturnToPauseMenu);
    if (bReturnToPauseMenu)
    {
        PauseMenu.bOpenedSettingsFromPause = false;
        PauseMenu.OpenedFrame = GFrameCounter;
        PauseGamepadNav.Reset();
        if (APlayerController* PC = Cast<APlayerController>(GetController()))
            FocusGameViewportForMenu(PC, false);
        UE_LOG(LogTemp, Display, TEXT("TOUR settings menu close (return to pause menu)"));
        return;
    }
    if (bMenu)
    {
        if (APlayerController* PC = Cast<APlayerController>(GetController()))
            FocusGameViewportForMenu(PC, false);
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR settings menu close"));
}

void ATourDriver::SaveAndApplySettings()
{
    const TourSettings::FTourSettings Previous = Settings;
    Settings = SettingsMenu.Draft;
    DifficultyBeforeEdit = Settings.AiDifficulty;
    TourSettings::Validate(Settings);
    SettingsMenu.Draft = Settings;
    FString Error;
    const bool bSaved = TourSettings::SaveToFile(Settings, SettingsPath, &Error);
    const bool bUpscalingChanged = !Previous.UpscalingEquals(Settings);
    ApplyRuntimeSettings(false, &Previous);
    SettingsMenu.bDirty = !bSaved;
    SettingsMenu.EnsureValidFocusZone();
    if (!bSaved)
    {
        SettingsStatus = TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u4FDD\u5B58\u5931\u8D25\uFF1A%s"), *Error)
            : FString::Printf(TEXT("Save failed: %s"), *Error);
    }
    else if (bUpscalingChanged && !LastUpscalingApply.StatusMessage.IsEmpty())
    {
        SettingsStatus = TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u5DF2\u4FDD\u5B58\uFF08%s\uFF09"), *LastUpscalingApply.StatusMessage)
            : FString::Printf(TEXT("Saved (%s)"), *LastUpscalingApply.StatusMessage);
    }
    else
    {
        SettingsStatus = TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u5DF2\u4FDD\u5B58\u81F3 %s"), *TourSettings::FriendlyPath(SettingsPath))
            : FString::Printf(TEXT("Saved to %s"), *TourSettings::FriendlyPath(SettingsPath));
    }
    SettingsStatusUntil = float(SettingsInputClock) + 4.f;
    UE_LOG(LogTemp, Display, TEXT("TOUR settings apply saved=%d path=%s physics=%s brake_mode=%s"),
        bSaved ? 1 : 0, *TourSettings::FriendlyPath(SettingsPath),
        Settings.PhysicsMode == TourSettings::EPhysicsMode::Compat ? TEXT("compat") : TEXT("active"), *Settings.BrakeMode);
}

bool ATourDriver::AdjustSettingsDraft(TourSettings::ESettingId Id, int32 Direction, bool bToggleOnly)
{
    using namespace TourSettings;
    if (!SettingsMenu.bOpen || Id == ESettingId::Count) return false;
    auto& Draft = SettingsMenu.Draft;
    const FTourSettings Before = Draft;
    FString Reason;

    if (Id == ESettingId::Upscaler)
    {
        static const EUpscaler Order[] = {
            EUpscaler::Native, EUpscaler::TsrQuality, EUpscaler::TsrBalanced,
            EUpscaler::DlssQuality, EUpscaler::DlssBalanced, EUpscaler::DlssPerformance
        };
        auto ModeOk = [this](EUpscaler M) -> bool
        {
            if (!IsDlssUpscaler(M)) return true;
            if (!CachedUpscalingCaps.bDlssAvailable) return false;
            return (M == EUpscaler::DlssQuality && CachedUpscalingCaps.bDlssQualitySupported) ||
                (M == EUpscaler::DlssBalanced && CachedUpscalingCaps.bDlssBalancedSupported) ||
                (M == EUpscaler::DlssPerformance && CachedUpscalingCaps.bDlssPerformanceSupported);
        };
        constexpr int32 N = UE_ARRAY_COUNT(Order);
        int32 Cur = 0;
        for (int32 I = 0; I < N; ++I) if (Order[I] == Draft.Upscaler) { Cur = I; break; }
        const int32 Step = Direction >= 0 ? 1 : -1;
        for (int32 Attempt = 1; Attempt <= N; ++Attempt)
        {
            const EUpscaler Cand = Order[(Cur + Step * Attempt + N * 4) % N];
            if (ModeOk(Cand))
            {
                Draft.Upscaler = Cand;
                if (!IsDlssUpscaler(Cand)) Draft.bRayReconstruction = false;
                break;
            }
        }
        Validate(Draft);
        const bool bChanged = !Draft.Equals(Before);
        if (bChanged) SettingsMenu.bDirty = true;
        if (!CachedUpscalingCaps.bDlssAvailable && !CachedUpscalingCaps.DlssUnavailableReason.IsEmpty())
        {
            SettingsStatus = CachedUpscalingCaps.DlssUnavailableReason;
            SettingsStatusUntil = float(SettingsInputClock) + 4.f;
        }
        return bChanged;
    }

    if (Id == ESettingId::Reflex || Id == ESettingId::RayReconstruction || Id == ESettingId::FrameGeneration)
    {
        if (!IsSettingAvailable(Id, Draft, CachedUpscalingCaps, &Reason))
        {
            SettingsStatus = Reason.IsEmpty()
                ? FString(TourLoc::Pick(TEXT("Option unavailable on this configuration"), TEXT("\u5F53\u524D\u914D\u7F6E\u4E0D\u652F\u6301\u6B64\u9009\u9879")))
                : Reason;
            SettingsStatusUntil = float(SettingsInputClock) + 4.f;
            return false;
        }
        if (Id == ESettingId::Reflex)
        {
            const bool bNext = bToggleOnly ? !Draft.bReflex : (Direction >= 0);
            Draft.bReflex = bNext;
            if (!bNext) Draft.FrameGeneration = 0;
        }
        else if (Id == ESettingId::RayReconstruction)
        {
            Draft.bRayReconstruction = bToggleOnly ? !Draft.bRayReconstruction : (Direction >= 0);
        }
        else if (Id == ESettingId::FrameGeneration)
        {
            static const int32 Mults[] = {0, 2, 3, 4};
            auto MultOk = [this](int32 M) -> bool
            {
                if (M == 0) return true;
                if (!CachedUpscalingCaps.bFrameGenerationAvailable) return false;
                return (M == 2 && CachedUpscalingCaps.bFg2xSupported) ||
                    (M == 3 && CachedUpscalingCaps.bFg3xSupported) ||
                    (M == 4 && CachedUpscalingCaps.bFg4xSupported);
            };
            constexpr int32 N = UE_ARRAY_COUNT(Mults);
            int32 Cur = 0;
            for (int32 I = 0; I < N; ++I) if (Mults[I] == Draft.FrameGeneration) { Cur = I; break; }
            const int32 Step = Direction >= 0 ? 1 : -1;
            for (int32 Attempt = 1; Attempt <= N; ++Attempt)
            {
                const int32 Cand = Mults[(Cur + Step * Attempt + N * 4) % N];
                if (MultOk(Cand))
                {
                    Draft.FrameGeneration = Cand;
                    break;
                }
            }
        }
        Validate(Draft);
        const bool bChanged = !Draft.Equals(Before);
        if (bChanged) SettingsMenu.bDirty = true;
        return bChanged;
    }

    const bool bIsGT3Context = GetSettingsContext().bIsGT3;
    if (Id == ESettingId::EscLevel && bIsGT3Context && !Draft.bEscOverridden)
    {
        Draft.EscLevel = TourUltra::Gt3DefaultEscLevel;
        Draft.bEscOverridden = true;
    }

    const bool bChanged = bToggleOnly ? ActivateValue(Draft, Id) : AdjustValue(Draft, Id, Direction);
    if (bChanged)
    {
        SettingsMenu.bDirty = true;
        if (Id == ESettingId::Language)
        {
            // Live hot-swap immediately so user previews English / Simplified Chinese in real time.
            TourLoc::SetLanguage(Draft.Language);
        }
    }
    return bChanged;
}

bool ATourDriver::ApplyUpscalingQuickControl(TourSettings::ESettingId Id, int32 Direction)
{
    using namespace TourSettings;
    if (!SettingsMenu.bOpen) return false;
    const int32 CamCat = int32(ECategory::CameraDisplay);
    if (SettingsMenu.Category != CamCat) SettingsMenu.MoveCategory(CamCat - SettingsMenu.Category);
    for (int32 I = 0; I < SettingsMenu.RowCount(); ++I)
    {
        if (SettingsMenu.RowId(I) == Id)
        {
            SettingsMenu.MoveSelection(I - SettingsMenu.Selection);
            break;
        }
    }
    const bool bToggle = (Id == ESettingId::Reflex || Id == ESettingId::RayReconstruction);
    if (!AdjustSettingsDraft(Id, Direction, bToggle)) return false;
    SaveAndApplySettings();
    return true;
}

void ATourDriver::StageResetSettingsDefaults()
{
    if (!SettingsMenu.bOpen) return;
    SettingsMenu.ResetDefaults();
    TourLoc::SetLanguage(SettingsMenu.Draft.Language);
    SettingsMenu.EnsureValidFocusZone();
    SettingsStatus = TourInput::SettingsResetStagedStatus(TourInput::GetActiveDevice());
    SettingsStatusUntil = float(SettingsInputClock) + 4.f;
}

void ATourDriver::HandleSettingsInput(APlayerController* PC, float Dt)
{
    if (!PC || !SettingsMenu.bOpen || SettingsOpenedFrame == GFrameCounter) return;
    TourInput::SamplePlayerController(PC);
    using namespace TourSettings;
    SettingsMenu.SetContext(GetSettingsContext());
    const double StepDt = (Dt > 0.f && FMath::IsFinite(Dt)) ? double(Dt) : (1.0 / 60.0);
    SettingsInputClock += StepDt;
    if (SettingsStatusUntil > 0.f && SettingsInputClock > double(SettingsStatusUntil))
    {
        SettingsStatus.Reset();
        SettingsStatusUntil = 0.f;
    }

    auto Pressed = [PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    auto Down = [PC](const FKey& Key) { return PC->IsInputKeyDown(Key); };
    auto RawAxis = [PC](const FKey& Key) -> float
    {
        return PC->PlayerInput ? PC->PlayerInput->GetRawKeyValue(Key) : PC->GetInputAnalogKeyState(Key);
    };
    const TourMenu::FGamepadNavEdge PadNav = SampleMenuGamepadNav(PC);

    // In Main Menu, Q/E and L1/R1 globally cycle all 5 top-level rail tabs (AI GRID <- SETTINGS -> HOME).
    if (bMenu)
    {
        if (Pressed(EKeys::Q) || Pressed(EKeys::Gamepad_LeftShoulder)) { CycleMenuHeaderTab(-1); return; }
        if (Pressed(EKeys::E) || Pressed(EKeys::Gamepad_RightShoulder)) { CycleMenuHeaderTab(1); return; }
    }
    if (Pressed(EKeys::Escape) || Pressed(EKeys::Gamepad_FaceButton_Right))
    {
        CloseSettings();
        return;
    }

    // Fast category cycling shortcuts (LT/RT + [/] + PageUp/Down; Q/E + LB/RB also cycle when in-session).
    if (Pressed(EKeys::LeftBracket) || Pressed(EKeys::PageUp) || PadNav.bLeftTrigger ||
        (!bMenu && (Pressed(EKeys::Q) || Pressed(EKeys::Gamepad_LeftShoulder))))
    {
        const bool bWasCreditsOnly = (SettingsMenu.RowCount() <= 0 && !SettingsMenu.IsBindingsCategory());
        SettingsMenu.MoveCategory(-1);
        if (bWasCreditsOnly && (SettingsMenu.RowCount() > 0 || SettingsMenu.IsBindingsCategory()) &&
            SettingsMenu.FocusZone == ESettingsFocusZone::CategoryBar)
            SettingsMenu.FocusZone = ESettingsFocusZone::Options;
        SettingsVertRepeatDir = 0;
        SettingsSliderRepeatDir = 0;
    }
    if (Pressed(EKeys::RightBracket) || Pressed(EKeys::PageDown) || PadNav.bRightTrigger ||
        (!bMenu && (Pressed(EKeys::E) || Pressed(EKeys::Gamepad_RightShoulder))))
    {
        const bool bWasCreditsOnly = (SettingsMenu.RowCount() <= 0 && !SettingsMenu.IsBindingsCategory());
        SettingsMenu.MoveCategory(1);
        if (bWasCreditsOnly && (SettingsMenu.RowCount() > 0 || SettingsMenu.IsBindingsCategory()) &&
            SettingsMenu.FocusZone == ESettingsFocusZone::CategoryBar)
            SettingsMenu.FocusZone = ESettingsFocusZone::Options;
        SettingsVertRepeatDir = 0;
        SettingsSliderRepeatDir = 0;
    }

    // Mouse wheel scrolls setting rows smoothly within Options.
    if (Pressed(EKeys::MouseScrollUp) && SettingsMenu.RowCount() > 0)
    {
        SettingsMenu.FocusZone = ESettingsFocusZone::Options;
        SettingsMenu.MoveSelection(-1);
    }
    if (Pressed(EKeys::MouseScrollDown) && SettingsMenu.RowCount() > 0)
    {
        SettingsMenu.FocusZone = ESettingsFocusZone::Options;
        SettingsMenu.MoveSelection(1);
    }

    // Vertical navigation across CategoryBar <-> Options (auto-scrolled) <-> Actions.
    const bool bUpPressed = Pressed(EKeys::Up) || Pressed(EKeys::W) || Pressed(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0;
    const bool bDownPressed = Pressed(EKeys::Down) || Pressed(EKeys::S) || Pressed(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0;
    const bool bUpHeld = Down(EKeys::Up) || Down(EKeys::W) || Down(EKeys::Gamepad_DPad_Up) ||
        RawAxis(EKeys::Gamepad_LeftY) >= TourMenu::FGamepadDiscreteNav::StickTriggerThreshold;
    const bool bDownHeld = Down(EKeys::Down) || Down(EKeys::S) || Down(EKeys::Gamepad_DPad_Down) ||
        RawAxis(EKeys::Gamepad_LeftY) <= -TourMenu::FGamepadDiscreteNav::StickTriggerThreshold;

    if (bUpPressed)
    {
        SettingsMenu.NavigateVertical(-1);
        SettingsVertRepeatDir = -1;
        SettingsVertRepeatAt = SettingsInputClock + 0.38;
        SettingsSliderRepeatDir = 0;
    }
    else if (bDownPressed)
    {
        SettingsMenu.NavigateVertical(1);
        SettingsVertRepeatDir = 1;
        SettingsVertRepeatAt = SettingsInputClock + 0.38;
        SettingsSliderRepeatDir = 0;
    }
    else if (SettingsVertRepeatDir != 0 && SettingsMenu.FocusZone == ESettingsFocusZone::Options)
    {
        const bool bStillHeld = (SettingsVertRepeatDir < 0) ? bUpHeld : bDownHeld;
        if (!bStillHeld)
        {
            SettingsVertRepeatDir = 0;
        }
        else if (SettingsInputClock >= SettingsVertRepeatAt)
        {
            // Hold-repeat scrolls cleanly inside Options without overshooting into CategoryBar/Actions.
            SettingsMenu.MoveSelection(SettingsVertRepeatDir);
            SettingsVertRepeatAt = SettingsInputClock + 0.11;
        }
    }
    else if (!bUpHeld && !bDownHeld)
    {
        SettingsVertRepeatDir = 0;
    }

    // Horizontal navigation / adjustment (zone-aware; controlled hold-repeat for sliders ONLY).
    const bool bLeftPressed = Pressed(EKeys::Left) || Pressed(EKeys::A) || Pressed(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0;
    const bool bRightPressed = Pressed(EKeys::Right) || Pressed(EKeys::D) || Pressed(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0;
    const bool bLeftHeld = Down(EKeys::Left) || Down(EKeys::A) || Down(EKeys::Gamepad_DPad_Left) ||
        RawAxis(EKeys::Gamepad_LeftX) <= -TourMenu::FGamepadDiscreteNav::StickTriggerThreshold;
    const bool bRightHeld = Down(EKeys::Right) || Down(EKeys::D) || Down(EKeys::Gamepad_DPad_Right) ||
        RawAxis(EKeys::Gamepad_LeftX) >= TourMenu::FGamepadDiscreteNav::StickTriggerThreshold;

    if (SettingsMenu.FocusZone == ESettingsFocusZone::CategoryBar)
    {
        SettingsSliderRepeatDir = 0;
        if (bLeftPressed) SettingsMenu.MoveCategory(-1);
        else if (bRightPressed) SettingsMenu.MoveCategory(1);
    }
    else if (SettingsMenu.FocusZone == ESettingsFocusZone::Actions)
    {
        SettingsSliderRepeatDir = 0;
        if (bLeftPressed) SettingsMenu.MoveActionButton(-1);
        else if (bRightPressed) SettingsMenu.MoveActionButton(1);
    }
    else if (SettingsMenu.IsBindingsCategory())
    {
        SettingsSliderRepeatDir = 0;
        if (bLeftPressed || bRightPressed)
        {
            SettingsMenu.ToggleBindingsTab();
        }
    }
    else
    {
        const ESettingId SelId = SettingsMenu.SelectedId();
        const FOptionDef* Def = FindOption(SelId);
        const bool bIsSlider = Def && Def->Kind == EOptionKind::Slider;
        if (bLeftPressed)
        {
            AdjustSettingsDraft(SelId, -1);
            SettingsSliderRepeatDir = bIsSlider ? -1 : 0;
            SettingsSliderRepeatAt = SettingsInputClock + 0.38;
        }
        else if (bRightPressed)
        {
            AdjustSettingsDraft(SelId, 1);
            SettingsSliderRepeatDir = bIsSlider ? 1 : 0;
            SettingsSliderRepeatAt = SettingsInputClock + 0.38;
        }
        else if (SettingsSliderRepeatDir != 0 && bIsSlider)
        {
            const bool bStillHeld = (SettingsSliderRepeatDir < 0) ? bLeftHeld : bRightHeld;
            if (!bStillHeld)
            {
                SettingsSliderRepeatDir = 0;
            }
            else if (SettingsInputClock >= SettingsSliderRepeatAt)
            {
                AdjustSettingsDraft(SelId, SettingsSliderRepeatDir);
                SettingsSliderRepeatAt = SettingsInputClock + 0.085;
            }
        }
        else if (!bLeftHeld && !bRightHeld)
        {
            SettingsSliderRepeatDir = 0;
        }
    }

    // Inside 06 Bindings (Gamepad schematic): X / Tab toggles Driving | Spectate context.
    if (SettingsMenu.IsBindingsCategory() &&
        SettingsMenu.BindingsTab == TourBindings::EBindingViewTab::Gamepad &&
        (Pressed(EKeys::Tab) || Pressed(EKeys::Gamepad_FaceButton_Left)))
    {
        SettingsMenu.ToggleBindingsContext();
        return;
    }

    // Fast action shortcuts (editable tabs only; disabled on read-only Bindings & Credits).
    if ((Pressed(EKeys::R) || Pressed(EKeys::Gamepad_FaceButton_Left)) &&
        !SettingsMenu.IsReadOnly())
    {
        StageResetSettingsDefaults();
        return;
    }
    if ((Pressed(EKeys::F) || Pressed(EKeys::Gamepad_FaceButton_Top)) &&
        !SettingsMenu.IsReadOnly() && SettingsMenu.bDirty)
    {
        SaveAndApplySettings();
        return;
    }

    const bool bMouseClicked = Pressed(EKeys::LeftMouseButton);
    const bool ClickActivate = bMouseClicked && ATourDisplay::HandleSettingsClick(*this, PC);
    if (bMouseClicked && SettingsMenu.bOpen)
    {
        FocusGameViewportForMenu(PC, false);
    }
    if (!SettingsMenu.bOpen) return;

    if (ClickActivate)
    {
        const ESettingId SelId = SettingsMenu.SelectedId();
        if (SelId != ESettingId::Count) AdjustSettingsDraft(SelId, 1, true);
        return;
    }

    if (Pressed(EKeys::Enter) || Pressed(EKeys::SpaceBar) || Pressed(EKeys::Gamepad_FaceButton_Bottom))
    {
        if (SettingsMenu.FocusZone == ESettingsFocusZone::CategoryBar)
        {
            SettingsMenu.NavigateVertical(1);
        }
        else if (SettingsMenu.FocusZone == ESettingsFocusZone::Actions)
        {
            switch (SettingsMenu.ActionButton)
            {
                case ESettingsActionButton::ResetDefaults:
                    if (!SettingsMenu.IsReadOnly())
                        StageResetSettingsDefaults();
                    break;
                case ESettingsActionButton::ApplyAndSave:
                    if (!SettingsMenu.IsReadOnly() && SettingsMenu.bDirty)
                        SaveAndApplySettings();
                    break;
                case ESettingsActionButton::Back:
                default:
                    CloseSettings();
                    break;
            }
        }
        else if (SettingsMenu.IsBindingsCategory())
        {
            SettingsMenu.ToggleBindingsTab();
        }
        else
        {
            const ESettingId SelId = SettingsMenu.SelectedId();
            if (SelId != ESettingId::Count)
            {
                AdjustSettingsDraft(SelId, 1, true);
            }
        }
    }
}
