#include "../TourMode.h"
#include "TourModeInternal.h"
#include "../Rendering/TourLookDev.h"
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
    SettingsMenu.Close();
    if (const IConsoleVariable* Quality = IConsoleManager::Get().FindConsoleVariable(TEXT("sg.ViewDistanceQuality")))
        DefaultScalabilityLevel = FMath::Clamp(Quality->GetInt(), 0, 4);
    UE_LOG(LogTemp, Display, TEXT("TOUR settings %s"),
        *TourSettings::SettingsSummary(Settings, SettingsPath, bSettingsLoadedFile, SettingsCli.bIgnoreUserSettings, SettingsCli));
}

void ATourDriver::ApplyPhysicsSettings(bool bLog)
{
    bPhysicsCompat = (Settings.PhysicsMode == TourSettings::EPhysicsMode::Compat) && !bGT3;
    TourSettings::FTourSettings EffectiveSettings = Settings;
    if (bGT3)
    {
        EffectiveSettings.PhysicsMode = TourSettings::EPhysicsMode::Overhaul;
        TireState.Profile = TourVehicleRegistry::MakeProfile(Vehicle());
    }
    // Single source of truth for both SU7 Ultra and Huracan GT3 (syncs live GT3
    // wet WetIntermediate compound + Gt3WetAbsTargetSlip, monotonic ABS scaling,
    // TC1/TC2, authentic GT3 ESC default, and manual/auto gearbox mode).
    TourSettings::ApplyPhysics(EffectiveSettings, TireState);
    if (FParse::Param(FCommandLine::Get(), TEXT("TourContactLegacy"))) TireState.bContactFootprint = false;
    TireState.bRoadRoughnessActive = !bStraight && !bStraightTest &&
        TourRoadRoughness::ShouldEnableRoadRoughness(false, bPhysicsCompat);
    TourSettings::ApplyCliAssistOverrides(SettingsCli, Settings, TireState);
    bBrakeAssistAid = Settings.bBrakeAssist;
    GripScale = Settings.GripScale;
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
    const bool bPhysicsChanged = bStartup || !Previous || !Previous->PhysicsEquals(Settings);
    if (bPhysicsChanged)
    {
        ApplyPhysicsSettings(!bSettingsRuntimeApplied);
        if (!bStartup && !bMenu)
        {
            RebuildSharedBrakePlan();
            const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
            const int32 LiveCap = Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0;
            for (ATourDriver* Car : RaceCars)
            {
                if (!IsValid(Car) || Car == this) continue;
                Car->Settings = Settings;
                Car->ApplyPhysicsSettings(false);
                if (Car->Racer && AutoLapGoal == 0)
                {
                    TourDrive::FVehicleEnvelope Env;
                    if (Car->bGT3) Env.UseGT3(Car->GripScale, Car->TireState);
                    else if (Car->bUltra) Env.UseUltra(Car->GripScale, Car->bPhysicsCompat, *Car->Settings.BrakeMode);
                    else Env.Mass = TourModeInternal::LegacyCarMassKg;
                    if (Car->Chassis)
                        Env.HalfWidth = FMath::Max(Env.HalfWidth, .01 * Car->Chassis->GetScaledBoxExtent().Y);
                    Car->SpeedCap = LiveCap;
                    Car->Racer->Plan(Route, Env, LiveCap, Diff, Car->DriverIdentity.Personality);
                }
            }
        }
    }

    if (bStartup || !Previous || Previous->CameraView != Settings.CameraView)
        Chase.View = static_cast<FTourChaseCamera::EView>(static_cast<uint8>(Settings.CameraView));
    if (bStartup || !Previous || Previous->bCornerAdvice != Settings.bCornerAdvice)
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
            Racer->Plan(Route, Racer->Car, SpeedCap, Diff, DriverIdentity.Personality);
        for (ATourDriver* Car : RaceCars)
        {
            if (IsValid(Car) && Car != this && Car->Racer)
            {
                Car->Settings = Settings;
                Car->SpeedCap = SpeedCap;
                Car->Racer->Plan(Route, Car->Racer->Car, SpeedCap, Diff, Car->DriverIdentity.Personality);
            }
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR settings AI difficulty=%s cap=%d"),
            TourDrive::DifficultyName(Diff), SpeedCap);
    }

    const bool bAudioChanged = bStartup || !Previous ||
        !FMath::IsNearlyEqual(Previous->MasterVolume, Settings.MasterVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->EngineVolume, Settings.EngineVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->RivalVolume, Settings.RivalVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->TireVolume, Settings.TireVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->WindVolume, Settings.WindVolume, 1.e-6);
    if (bAudioChanged && !(bStartup && SettingsCli.bAudioCliOverride))
        ExecuteSettingsCommands(BuildAudioCommands(Settings));

    const bool bDisplayChanged = bStartup || !Previous ||
        Previous->WindowMode != Settings.WindowMode || Previous->Resolution != Settings.Resolution ||
        Previous->bVSync != Settings.bVSync || Previous->FpsCap != Settings.FpsCap ||
        Previous->Quality != Settings.Quality || Previous->bReflections != Settings.bReflections ||
        Previous->bClouds != Settings.bClouds;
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
        if (!(bStartup && SettingsCli.bQualityCliOverride))
            FTourLookDev::SetCloudsVisible(GetWorld(), Settings.bClouds);
    }
    const bool bUpscalingChanged = bStartup || !Previous || !Previous->UpscalingEquals(Settings);
    if (bUpscalingChanged)
    {
        LastUpscalingApply = FTourLookDev::ApplyUpscaling(Settings.GetUpscaling(), !bStartup);
    }
    if (PerfOverlay)
    {
        PerfOverlay->SetEnabled(Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off && !bMenu);
    }
    if (bStartup)
    {
        bPendingWindowApply = !SettingsCli.bDisplayCliOverride &&
            (Settings.WindowMode != ETourWindowMode::Default || Settings.Resolution != TEXT("default"));
    }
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
            Bind.Key == EKeys::PageUp || Bind.Key == EKeys::PageDown ||
            Bind.Key == EKeys::LeftShift || Bind.Key == EKeys::RightShift ||
            Bind.Key == EKeys::Semicolon;
    });
    if (Removed > 0)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR input sanitized %d conflicting UE DebugExecBindings"), Removed);
    }
}

void ATourDriver::OpenSettings()
{
    if (SettingsMenu.bOpen) return;
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        SanitizePlayerDebugBindings(PC);
    SettingsMenu.Open(Settings);
    if (!bUpscalingCapsCached)
    {
        CachedUpscalingCaps = TourSettings::QueryUpscalingCapabilities();
        bUpscalingCapsCached = true;
        ++UpscalingCapsQueryCount;
    }
    SettingsOpenedFrame = GFrameCounter;
    bMenuOverlay = bMenu;
    MenuRepeatKey = FKey();
    APlayerController* PC = Cast<APlayerController>(GetController());
    bSettingsOwnCursor = PC && !PC->bShowMouseCursor && !GIsAutomationTesting &&
        !FParse::Param(FCommandLine::Get(), TEXT("TourSettingsShot"));
    if (bSettingsOwnCursor)
    {
        PC->bShowMouseCursor = true;
        PC->SetInputMode(FInputModeGameAndUI().SetHideCursorDuringCapture(false));
    }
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
    bMenuOverlay = false;
    if (bReturnToPauseMenu)
    {
        PauseMenu.bOpenedSettingsFromPause = false;
        PauseMenu.OpenedFrame = GFrameCounter;
        PauseGamepadNav.Reset();
        UE_LOG(LogTemp, Display, TEXT("TOUR settings menu close (return to pause menu)"));
        return;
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
    if (!bSaved)
    {
        SettingsStatus = FString::Printf(TEXT("Save failed: %s"), *Error);
    }
    else if (bUpscalingChanged && !LastUpscalingApply.StatusMessage.IsEmpty())
    {
        SettingsStatus = FString::Printf(TEXT("Saved (%s)"), *LastUpscalingApply.StatusMessage);
    }
    else
    {
        SettingsStatus = FString::Printf(TEXT("Saved to %s"), *TourSettings::FriendlyPath(SettingsPath));
    }
    SettingsStatusUntil = float(Time) + 4.f;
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
            SettingsStatusUntil = float(Time) + 4.f;
        }
        return bChanged;
    }

    if (Id == ESettingId::Reflex || Id == ESettingId::RayReconstruction || Id == ESettingId::FrameGeneration)
    {
        if (!IsSettingAvailable(Id, Draft, CachedUpscalingCaps, &Reason))
        {
            SettingsStatus = Reason.IsEmpty() ? TEXT("Option unavailable on this configuration") : Reason;
            SettingsStatusUntil = float(Time) + 4.f;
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

    if (Id == ESettingId::VectorLevel || Id == ESettingId::TcCutLevel)
    {
        if (!IsSettingAvailable(Id, Draft, CachedUpscalingCaps, bGT3, &Reason))
        {
            SettingsStatus = Reason.IsEmpty() ? TEXT("Option not applicable to current vehicle") : Reason;
            SettingsStatusUntil = float(Time) + 4.f;
            return false;
        }
    }

    if (Id == ESettingId::EscLevel && bGT3 && !Draft.bEscOverridden)
    {
        Draft.EscLevel = TourUltra::Gt3DefaultEscLevel;
        Draft.bEscOverridden = true;
    }

    const bool bChanged = bToggleOnly ? ActivateValue(Draft, Id) : AdjustValue(Draft, Id, Direction);
    if (bChanged) SettingsMenu.bDirty = true;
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
    SettingsStatus = TEXT("Defaults staged — press Apply & Save (F) to persist");
    SettingsStatusUntil = float(Time) + 4.f;
}

void ATourDriver::HandleSettingsInput(APlayerController* PC)
{
    if (!PC || !SettingsMenu.bOpen || SettingsOpenedFrame == GFrameCounter) return;
    auto Pressed = [PC](FKey Key) { return PC->WasInputKeyJustPressed(Key); };
    const TourMenu::FGamepadNavEdge PadNav = SampleMenuGamepadNav(PC);
    // In Main Menu, L1/R1 globally cycle the 4 top-level header tabs (CIRCUIT <- SETTINGS -> HOME).
    if (bMenu)
    {
        if (Pressed(EKeys::Gamepad_LeftShoulder)) { CycleMenuHeaderTab(-1); return; }
        if (Pressed(EKeys::Gamepad_RightShoulder)) { CycleMenuHeaderTab(1); return; }
    }
    if (Pressed(EKeys::Escape) || Pressed(EKeys::Gamepad_FaceButton_Right))
    {
        CloseSettings();
        return;
    }
    if (Pressed(EKeys::Q) || Pressed(EKeys::LeftBracket) || Pressed(EKeys::PageUp) ||
        PadNav.bLeftTrigger || (!bMenu && Pressed(EKeys::Gamepad_LeftShoulder)))
        SettingsMenu.MoveCategory(-1);
    if (Pressed(EKeys::E) || Pressed(EKeys::RightBracket) || Pressed(EKeys::PageDown) ||
        PadNav.bRightTrigger || (!bMenu && Pressed(EKeys::Gamepad_RightShoulder)))
        SettingsMenu.MoveCategory(1);
    if (Pressed(EKeys::MouseScrollUp) || Pressed(EKeys::Up) || Pressed(EKeys::W) ||
        Pressed(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0)
        SettingsMenu.MoveSelection(-1);
    if (Pressed(EKeys::MouseScrollDown) || Pressed(EKeys::Down) || Pressed(EKeys::S) ||
        Pressed(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0)
        SettingsMenu.MoveSelection(1);
    if (Pressed(EKeys::Left) || Pressed(EKeys::A) || Pressed(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0)
        AdjustSettingsDraft(SettingsMenu.SelectedId(), -1);
    if (Pressed(EKeys::Right) || Pressed(EKeys::D) || Pressed(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0)
        AdjustSettingsDraft(SettingsMenu.SelectedId(), 1);
    if ((Pressed(EKeys::R) || Pressed(EKeys::Gamepad_FaceButton_Left)) &&
        SettingsMenu.Category != int32(TourSettings::ECategory::Credits))
    {
        StageResetSettingsDefaults();
        return;
    }
    if ((Pressed(EKeys::F) || Pressed(EKeys::Gamepad_FaceButton_Top)) && SettingsMenu.bDirty)
    {
        SaveAndApplySettings();
        return;
    }
    const bool ClickActivate = Pressed(EKeys::LeftMouseButton) && ATourDisplay::HandleSettingsClick(*this, PC);
    if (!SettingsMenu.bOpen) return;
    if (ClickActivate || Pressed(EKeys::Enter) || Pressed(EKeys::SpaceBar) || Pressed(EKeys::Gamepad_FaceButton_Bottom))
    {
        const TourSettings::ESettingId SelId = SettingsMenu.SelectedId();
        if (SelId != TourSettings::ESettingId::Count)
        {
            AdjustSettingsDraft(SelId, 1, true);
        }
    }
}
