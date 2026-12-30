#include "../TourMode.h"
#include "TourModeInternal.h"
#include "../Audio/TourAudioComponent.h"
#include "../Menu/TourMenuStage.h"
#include "../Menu/TourMenuUI.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Rendering/TourLookDev.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "Framework/Application/NavigationConfig.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "UnrealClient.h"
#include "Widgets/SViewport.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "../TourGroundCheck.h"
#include "../TourC4Replay.h"
#endif

void ATourDriver::MenuSetRaceMode(TourMenu::ERaceMode Mode)
{
    TourMenu::SetRaceMode(Menu, Mode);
    EnsureValidPageFocus();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}

void ATourDriver::MenuMoveRaceMode(int32 Delta)
{
    TourMenu::MoveRaceMode(Menu, Delta);
    EnsureValidPageFocus();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}

void ATourDriver::MenuStepLapCount(int32 Delta)
{
    if (!TourMenu::UsesFiniteLaps(Menu.RaceMode)) return;
    TourMenu::StepLapCount(Menu, Delta);
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}

void ATourDriver::MenuSetLapCount(int32 Laps)
{
    TourMenu::SetLapCount(Menu, Laps);
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}

void ATourDriver::CycleMenuDifficulty(int32 Delta)
{
    if (TourMenu::EffectiveAICount(Menu) > 0)
    {
        if (TourSettings::AdjustValue(Settings, TourSettings::ESettingId::AiDifficulty, Delta >= 0 ? 1 : -1) &&
            MenuPage == TourMenu::EPage::Home && !bMenuNoSave)
        {
            bMenuSaveDirty = true;
            bMenuSettingsSaveDirty = true;
            MenuSaveDueAt = Menu.Clock + 0.40;
        }
    }
}

void ATourDriver::MenuSetAICount(int32 Count)
{
    TourMenu::SetAICount(Menu, Count);
    EnsureValidPageFocus();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}

void ATourDriver::MenuMoveAICount(int32 Delta)
{
    TourMenu::MoveAICount(Menu, Delta);
    EnsureValidPageFocus();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}

namespace
{
    constexpr double MenuHeavySwitchCooldownS = 0.25;
    constexpr double MenuSaveDebounceS = 0.40;

    // Suppress UE5's built-in Slate widget focus navigation while UnrealTour's custom
    // menu/settings/pause overlays are active. Because menu inputs are polled directly on
    // APlayerController (returning FReply::Unhandled() from FSceneViewport), UE5's default
    // FNavigationConfig would otherwise steal Slate focus away from SViewport on D-Pad,
    // Left Stick, A/B, or Tab presses.
    class FTourMenuNavigationConfig final : public FNavigationConfig
    {
    public:
        FTourMenuNavigationConfig()
        {
            bTabNavigation = false;
            bKeyNavigation = false;
            bAnalogNavigation = false;
            KeyEventRules.Empty();
            KeyActionRules.Empty();
        }
        virtual EUINavigation GetNavigationDirectionFromKey(const FKeyEvent&) const override { return EUINavigation::Invalid; }
        virtual EUINavigation GetNavigationDirectionFromAnalog(const FAnalogInputEvent&) override { return EUINavigation::Invalid; }
        virtual EUINavigationAction GetNavigationActionForKey(const FKey&) const override { return EUINavigationAction::Invalid; }
    };

    TSharedPtr<FNavigationConfig> SavedSlateNavConfig;
    int32 SlateNavSuppressCount = 0;

    bool CanAutoRepeatFocus(TourMenu::EFocus Focus)
    {
        return Focus != TourMenu::EFocus::Vehicle &&
            Focus != TourMenu::EFocus::Track &&
            Focus != TourMenu::EFocus::MapView &&
            Focus != TourMenu::EFocus::RaceMode &&
            Focus != TourMenu::EFocus::LapCount &&
            Focus != TourMenu::EFocus::AILineup &&
            Focus != TourMenu::EFocus::Difficulty &&
            Focus != TourMenu::EFocus::TimeOfDay &&
            Focus != TourMenu::EFocus::Weather &&
            Focus != TourMenu::EFocus::TireCompound;
    }

    TArray<TourMenu::EFocus> ValidFocusOrderForPage(TourMenu::EPage Page, const TourMenu::FMenuState& MenuState)
    {
        using TourMenu::EFocus;
        TArray<EFocus> Order;
        const bool bFiniteLaps = TourMenu::UsesFiniteLaps(MenuState.RaceMode);
        const bool bHasAi = TourMenu::EffectiveAICount(MenuState) > 0;
        if (Page == TourMenu::EPage::Home)
        {
            Order.Add(EFocus::Vehicle);
            Order.Add(EFocus::Paint);
            Order.Add(EFocus::Track);
            if (TourMenu::GetTrack(MenuState).Variations.Num() > 1)
                Order.Add(EFocus::Variation);
            Order.Add(EFocus::RaceMode);
            if (bFiniteLaps)
                Order.Add(EFocus::LapCount);
            Order.Add(EFocus::AICount);
            if (bHasAi)
            {
                Order.Add(EFocus::AILineup);
                Order.Add(EFocus::Difficulty);
            }
            Order.Add(EFocus::TimeOfDay);
            Order.Add(EFocus::Weather);
            Order.Add(EFocus::TireCompound);
            Order.Add(EFocus::Start);
            Order.Add(EFocus::Settings);
            Order.Add(EFocus::Quit);
        }
        else if (Page == TourMenu::EPage::Vehicle)
        {
            Order.Add(EFocus::Vehicle);
            Order.Add(EFocus::Paint);
            Order.Add(EFocus::Start);
        }
        else
        {
            // Scheme A2 Circuit Showcase: unobstructed live 3-view showcase + compact bottom dock atmosphere steppers
            Order.Add(EFocus::Track);
            Order.Add(EFocus::MapView);
            Order.Add(EFocus::TimeOfDay);
            Order.Add(EFocus::Weather);
            Order.Add(EFocus::Start);
        }
        return Order;
    }
}

void ATourDriver::SetMenuSlateNavigationSuppressed(bool bSuppress)
{
    if (bSuppress == bSlateNavSuppressed) return;
    bSlateNavSuppressed = bSuppress;
    if (GIsEditor || !FSlateApplication::IsInitialized()) return;

    if (bSuppress)
    {
        if (SlateNavSuppressCount++ == 0)
        {
            SavedSlateNavConfig = FSlateApplication::Get().GetNavigationConfig();
            FSlateApplication::Get().SetNavigationConfig(MakeShared<FTourMenuNavigationConfig>());
        }
    }
    else
    {
        if (SlateNavSuppressCount > 0 && --SlateNavSuppressCount == 0)
        {
            if (SavedSlateNavConfig.IsValid())
            {
                FSlateApplication::Get().SetNavigationConfig(SavedSlateNavConfig.ToSharedRef());
                SavedSlateNavConfig.Reset();
            }
        }
    }
}

void ATourDriver::FocusGameViewportForMenu(APlayerController* PC, bool bApplyInputMode)
{
    UGameViewportClient* GVC = GetWorld() ? GetWorld()->GetGameViewport() : nullptr;
    TSharedPtr<SViewport> ViewportWidget = GVC ? GVC->GetGameViewportWidget() : nullptr;
    if (bApplyInputMode && PC)
    {
        FInputModeGameAndUI Mode;
        Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
        Mode.SetHideCursorDuringCapture(false);
        if (ViewportWidget.IsValid())
        {
            Mode.SetWidgetToFocus(ViewportWidget);
        }
        PC->SetInputMode(Mode);
    }
    if (!GIsEditor && FSlateApplication::IsInitialized() && GVC)
    {
        FSlateApplication::Get().SetAllUserFocusToGameViewport(EFocusCause::SetDirectly);
    }
}

bool ATourDriver::IsMenuHeavySwitchCoolingDown() const
{
    return FPlatformTime::Seconds() < MenuHeavySwitchCooldownUntil ||
        (MenuHeavySwitchFrame > 0 && GFrameCounter <= MenuHeavySwitchFrame + 1);
}

void ATourDriver::TriggerMenuHeavySwitchCooldown()
{
    MenuHeavySwitchCooldownUntil = FPlatformTime::Seconds() + MenuHeavySwitchCooldownS;
    MenuHeavySwitchFrame = GFrameCounter;
    MenuRepeatKey = FKey();
}

void ATourDriver::FlushPendingMenuSave()
{
    if (!bMenuSaveDirty || bMenuNoSave) return;
    bMenuSaveDirty = false;
    TourMenu::SaveMenuState(Menu, MenuSettingsCommand);
    if (bMenuSettingsSaveDirty)
    {
        bMenuSettingsSaveDirty = false;
        if (!SettingsCli.bIgnoreUserSettings && !SettingsPath.IsEmpty())
            TourSettings::SaveToFile(Settings, SettingsPath);
    }
}

void ATourDriver::SyncMenuStage(bool bSave)
{
    MenuPreviewAt = Menu.Clock;
    SessionTireCompoundSetting = Menu.TireCompound;
    SessionWeatherRate = Menu.WeatherRate;
    SessionWeatherSeed = Menu.WeatherSeed;
    UpdateInstrumentsWeatherSnapshot();
    if (TourMenu::GetVehicle(Menu).Paints.IsEmpty() || TourMenu::GetTrack(Menu).Variations.IsEmpty()) return;
    const TourMenu::FTrackEntry& TrackEntry = TourMenu::GetTrack(Menu);
    const TourMenu::FVehicleEntry& VehicleEntry = TourMenu::GetVehicle(Menu);
    const bool bNeedTrackSwap = (MenuPage == TourMenu::EPage::Track) &&
        (!IsValid(Circuit) || ActiveTrackId() != TrackEntry.CircuitId);
    const bool bNeedVehicleSwap = MenuStage && MenuStage->HasPreviewCar() &&
        MenuStage->GetPreviewVehicleId() != VehicleEntry.Id;
    if (MenuPage == TourMenu::EPage::Track)
        EnsureActiveTrack(TrackEntry.CircuitId);
    if (MenuStage) MenuStage->ApplyState(Menu);
    if (bNeedTrackSwap || bNeedVehicleSwap)
        TriggerMenuHeavySwitchCooldown();
    if (bSave && MenuPage == TourMenu::EPage::Home && !bMenuNoSave)
    {
        const bool bTrackChanged = !Settings.SelectedTrack.Equals(TrackEntry.Id, ESearchCase::IgnoreCase);
        const bool bLapsChanged = Settings.SessionLapCount != Menu.LapCount;
        Settings.SelectedTrack = TrackEntry.Id;
        Settings.SessionLapCount = Menu.LapCount;
        bMenuSaveDirty = true;
        bMenuSettingsSaveDirty = bMenuSettingsSaveDirty || bTrackChanged || bLapsChanged;
        MenuSaveDueAt = Menu.Clock + MenuSaveDebounceS;
    }
}

void ATourDriver::HandleMenuCommand(TourMenu::EMenuCommand Command)
{
    switch (Command)
    {
        case TourMenu::EMenuCommand::Changed: SyncMenuStage(true); break;
        case TourMenu::EMenuCommand::Start: StartDriveFromMenu(); break;
        case TourMenu::EMenuCommand::Settings: MenuOpenSettings(); break;
        case TourMenu::EMenuCommand::Quit: MenuQuit(); break;
        default: break;
    }
}

void ATourDriver::OpenMenuPage(TourMenu::EPage Page)
{
    if (Page == TourMenu::EPage::Home || MenuPage != TourMenu::EPage::Home) return;
    ResetMenuQuitConfirm();
    CloseAILineupOverlay();
    MenuRepeatKey = FKey();
    MenuBeforeEdit = Menu;
    DifficultyBeforeEdit = Settings.AiDifficulty;
    AiPersonalitiesBeforeEdit = Settings.AiSlotPersonalities;
    MenuPage = Page;
    bMenuDetails = false;
    MenuPreviewAt = Menu.Clock;
    MenuSetFocus(Page == TourMenu::EPage::Vehicle ? TourMenu::EFocus::Vehicle : TourMenu::EFocus::Track);
    if (Page == TourMenu::EPage::Track)
    {
        SyncMenuStage(false);
        ApplyActiveAtmosphere();
    }
}

void ATourDriver::FinishMenuPage(bool bConfirm)
{
    if (MenuPage == TourMenu::EPage::Home) return;
    ResetMenuQuitConfirm();
    CloseAILineupOverlay();
    const double Clock = Menu.Clock;
    if (!bConfirm)
    {
        Menu = MenuBeforeEdit;
        Settings.AiDifficulty = DifficultyBeforeEdit;
        Settings.AiSlotPersonalities = AiPersonalitiesBeforeEdit;
    }
    Menu.Clock = Clock;
    Menu.Focus = MenuBeforeEdit.Focus;
    bMenuDetails = false;
    MenuRepeatKey = FKey();
    MenuPage = TourMenu::EPage::Home;
    EnsureValidHomeFocus();
    SyncMenuStage(bConfirm);
    ApplyActiveAtmosphere();
}

void ATourDriver::OpenMenuQuitConfirm(bool bDefaultSelectQuit)
{
    TourMenu::SetFocus(Menu, TourMenu::EFocus::Quit);
    bMenuQuitConfirm = true;
    bMenuQuitConfirmSelectQuit = bDefaultSelectQuit;
    MenuRepeatKey = FKey();
    MenuShowStatus(TourLoc::Pick(
        TEXT("Select Cancel or Quit \u2014 A / Enter confirm, B / Esc cancel"),
        TEXT("\u9009\u62E9\u53D6\u6D88\u6216\u9000\u51FA \u2014 A / Enter \u786E\u8BA4\uFF0CB / Esc \u53D6\u6D88")), 5.0);
}

void ATourDriver::ResetMenuQuitConfirm()
{
    if (!bMenuQuitConfirm) return;
    bMenuQuitConfirm = false;
    bMenuQuitConfirmSelectQuit = false;
    AILineupOverlay.Close();
    if (Menu.Status.StartsWith(TEXT("Press A / Enter to quit")) ||
        Menu.Status.StartsWith(TEXT("Select Cancel or Quit")) ||
        Menu.Status.StartsWith(TEXT("\u9009\u62E9\u53D6\u6D88\u6216\u9000\u51FA")))
    {
        Menu.Status.Reset();
        Menu.StatusUntil = -1.;
    }
}

void ATourDriver::HandleQuitConfirmChoice(bool bConfirmQuit)
{
    if (bConfirmQuit)
    {
        ResetMenuQuitConfirm();
        MenuQuit();
        return;
    }
    ResetMenuQuitConfirm();
    TourMenu::SetFocus(Menu, TourMenu::EFocus::Start);
}

void ATourDriver::OpenAILineupOverlay()
{
    if (!bMenu) return;
    if (IsSettingsOpen()) CloseSettings();
    if (MenuPage != TourMenu::EPage::Home) FinishMenuPage(true);
    ResetMenuQuitConfirm();
    MenuRepeatKey = FKey();
    // Top-level AI Lineup tab shows all 8 driver slots (Active vs Reserve) even when ActiveAi == 0.
    AILineupOverlay.Open(TourVehicleRegistry::All().Num(), TourMenu::MaxGridCars);
}

void ATourDriver::CloseAILineupOverlay()
{
    if (!AILineupOverlay.bOpen) return;
    AILineupOverlay.Close();
    MenuRepeatKey = FKey();
    if (MenuPage == TourMenu::EPage::Home && !bMenuNoSave)
    {
        bMenuSaveDirty = true;
        MenuSaveDueAt = Menu.Clock + 0.15;
    }
}

void ATourDriver::NotifyAILineupChanged(bool bSettingsChanged)
{
    if (MenuPage == TourMenu::EPage::Home && !bMenuNoSave)
    {
        bMenuSaveDirty = true;
        if (bSettingsChanged) bMenuSettingsSaveDirty = true;
        MenuSaveDueAt = Menu.Clock + MenuSaveDebounceS;
    }
}

void ATourDriver::HandleAILineupInput(APlayerController* PC, const TourMenu::FGamepadNavEdge& PadNav)
{
    if (!PC || !AILineupOverlay.bOpen) return;
    const auto Press = [PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    const int32 VehCount = TourVehicleRegistry::All().Num();
    constexpr int32 TotalSlots = TourMenu::MaxGridCars;

    // Top-level 5-tab rail switching via Q/E and LB/RB works cleanly from AI Lineup too!
    if (Press(EKeys::Q) || Press(EKeys::Gamepad_LeftShoulder))
    {
        CycleMenuHeaderTab(-1);
        return;
    }
    if (Press(EKeys::E) || Press(EKeys::Gamepad_RightShoulder))
    {
        CycleMenuHeaderTab(1);
        return;
    }

    if (Press(EKeys::Escape) || Press(EKeys::Gamepad_FaceButton_Right))
    {
        CloseAILineupOverlay();
        return;
    }

    if (Press(EKeys::Tab) || Press(EKeys::Gamepad_FaceButton_Left))
    {
        AILineupOverlay.TogglePane(VehCount, TotalSlots);
        return;
    }

    if (PadNav.bLeftTrigger || Press(EKeys::LeftBracket))
    {
        if (AILineupOverlay.StepFocusedSlotArchetype(Settings, -1))
            NotifyAILineupChanged(true);
        return;
    }
    if (PadNav.bRightTrigger || Press(EKeys::RightBracket))
    {
        if (AILineupOverlay.StepFocusedSlotArchetype(Settings, 1))
            NotifyAILineupChanged(true);
        return;
    }

    if (Press(EKeys::BackSpace))
    {
        if (AILineupOverlay.ResetFocusedSlotPersonality(Settings))
            NotifyAILineupChanged(true);
        return;
    }

    if (Press(EKeys::R) || Press(EKeys::Gamepad_FaceButton_Top))
    {
        TourMenu::AutoFillAIVehiclesFromPool(Menu, true);
        NotifyAILineupChanged();
        return;
    }

    if (Press(EKeys::Up) || Press(EKeys::W) || Press(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0)
    {
        AILineupOverlay.MoveVertical(-1, VehCount, TotalSlots);
        return;
    }
    if (Press(EKeys::Down) || Press(EKeys::S) || Press(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0)
    {
        AILineupOverlay.MoveVertical(1, VehCount, TotalSlots);
        return;
    }
    if (Press(EKeys::Left) || Press(EKeys::A) || Press(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0)
    {
        bool bSettingsChanged = false;
        const bool bMenuChanged = AILineupOverlay.MoveHorizontalWithSettings(-1, Menu, Settings, VehCount, TotalSlots, bSettingsChanged);
        if (bMenuChanged || bSettingsChanged)
            NotifyAILineupChanged(bSettingsChanged);
        return;
    }
    if (Press(EKeys::Right) || Press(EKeys::D) || Press(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0)
    {
        bool bSettingsChanged = false;
        const bool bMenuChanged = AILineupOverlay.MoveHorizontalWithSettings(1, Menu, Settings, VehCount, TotalSlots, bSettingsChanged);
        if (bMenuChanged || bSettingsChanged)
            NotifyAILineupChanged(bSettingsChanged);
        return;
    }
    if (Press(EKeys::Enter) || Press(EKeys::SpaceBar) || Press(EKeys::Gamepad_FaceButton_Bottom))
    {
        bool bMenuChanged = false, bSettingsChanged = false, bClose = false;
        AILineupOverlay.ActivateWithSettings(Menu, Settings, VehCount, TotalSlots, bMenuChanged, bSettingsChanged, bClose);
        if (bMenuChanged || bSettingsChanged) NotifyAILineupChanged(bSettingsChanged);
        if (bClose) CloseAILineupOverlay();
        return;
    }
}

void ATourDriver::EnsureValidHomeFocus()
{
    const auto F = TourMenu::EFocus(Menu.Focus);
    const TArray<TourMenu::EFocus> Valid = ValidFocusOrderForPage(TourMenu::EPage::Home, Menu);
    if (!Valid.Contains(F))
    {
        if (F == TourMenu::EFocus::LapCount || F == TourMenu::EFocus::AICount || F == TourMenu::EFocus::AILineup || F == TourMenu::EFocus::Difficulty)
            Menu.Focus = int32(TourMenu::EFocus::RaceMode);
        else
            Menu.Focus = int32(TourMenu::EFocus::Start);
    }
}

void ATourDriver::EnsureValidPageFocus()
{
    if (MenuPage == TourMenu::EPage::Home)
    {
        EnsureValidHomeFocus();
        return;
    }
    const auto F = TourMenu::EFocus(Menu.Focus);
    const TArray<TourMenu::EFocus> Valid = ValidFocusOrderForPage(MenuPage, Menu);
    if (!Valid.Contains(F))
    {
        if (F == TourMenu::EFocus::LapCount || F == TourMenu::EFocus::AICount || F == TourMenu::EFocus::AILineup || F == TourMenu::EFocus::Difficulty)
            Menu.Focus = int32(TourMenu::EFocus::RaceMode);
        else
            Menu.Focus = int32(Valid.Num() > 0 ? Valid[0] : TourMenu::EFocus::Start);
    }
}

int32 ATourDriver::GetMenuHeaderTabIndex() const
{
    if (IsSettingsOpen()) return 4;
    if (IsAILineupOpen()) return 3;
    return FMath::Clamp(int32(MenuPage), 0, 2);
}

void ATourDriver::SwitchMenuHeaderTab(int32 TabIndex)
{
    if (!bMenu) return;
    const int32 Target = TourMenu::WrapIndex(TabIndex, 5);
    if (Target == GetMenuHeaderTabIndex()) return;
    ResetMenuQuitConfirm();
    MenuRepeatKey = FKey();

    if (Target == 4)
    {
        CloseAILineupOverlay();
        if (MenuPage != TourMenu::EPage::Home)
            FinishMenuPage(true);
        MenuOpenSettings();
        return;
    }

    if (IsSettingsOpen())
        CloseSettings();

    if (Target == 3)
    {
        if (MenuPage != TourMenu::EPage::Home)
            FinishMenuPage(true);
        OpenAILineupOverlay();
        return;
    }

    CloseAILineupOverlay();

    if (Target == 0)
    {
        if (MenuPage != TourMenu::EPage::Home)
            FinishMenuPage(true);
        EnsureValidHomeFocus();
        return;
    }

    const TourMenu::EPage DesiredPage = (Target == 1) ? TourMenu::EPage::Vehicle : TourMenu::EPage::Track;
    if (MenuPage != DesiredPage)
    {
        if (MenuPage != TourMenu::EPage::Home)
            FinishMenuPage(true);
        OpenMenuPage(DesiredPage);
    }
}

void ATourDriver::CycleMenuHeaderTab(int32 Delta)
{
    if (!bMenu || Delta == 0) return;
    SwitchMenuHeaderTab(GetMenuHeaderTabIndex() + (Delta > 0 ? 1 : -1));
}

TourMenu::FGamepadNavEdge ATourDriver::SampleMenuGamepadNav(APlayerController* PC)
{
    if (!PC) return {};
    auto RawAxis = [PC](const FKey& Key) -> float
    {
        return PC->PlayerInput ? PC->PlayerInput->GetRawKeyValue(Key) : PC->GetInputAnalogKeyState(Key);
    };
    return MenuGamepadNav.Step(
        RawAxis(EKeys::Gamepad_LeftX),
        RawAxis(EKeys::Gamepad_LeftY),
        PC->WasInputKeyJustPressed(EKeys::Gamepad_LeftTrigger),
        PC->IsInputKeyDown(EKeys::Gamepad_LeftTrigger),
        RawAxis(EKeys::Gamepad_LeftTriggerAxis),
        PC->WasInputKeyJustPressed(EKeys::Gamepad_RightTrigger),
        PC->IsInputKeyDown(EKeys::Gamepad_RightTrigger),
        RawAxis(EKeys::Gamepad_RightTriggerAxis));
}

void ATourDriver::MenuMoveFocus(int32 Delta)
{
    if (Delta == 0) return;
    ResetMenuQuitConfirm();
    const TArray<TourMenu::EFocus> Order = ValidFocusOrderForPage(MenuPage, Menu);
    if (Order.IsEmpty()) return;
    const int32 Step = Delta >= 0 ? 1 : -1;
    const int32 CurIdx = Order.IndexOfByKey(TourMenu::EFocus(Menu.Focus));
    const int32 NextIdx = (CurIdx == INDEX_NONE)
        ? 0
        : TourMenu::WrapIndex(CurIdx + Step, Order.Num());
    Menu.Focus = int32(Order[NextIdx]);
}

void ATourDriver::MenuAdjust(int32 Delta)
{
    if (Delta == 0) return;
    ResetMenuQuitConfirm();
    const auto Focus = TourMenu::EFocus(Menu.Focus);
    if (Focus == TourMenu::EFocus::Difficulty)
    {
        CycleMenuDifficulty(Delta);
        return;
    }
    if (Focus == TourMenu::EFocus::TimeOfDay)
    {
        MenuMoveTimeOfDay(Delta);
        return;
    }
    if (Focus == TourMenu::EFocus::Weather)
    {
        MenuMoveWeather(Delta);
        return;
    }
    if (Focus == TourMenu::EFocus::TireCompound)
    {
        TourMenu::MoveTireCompound(Menu, Delta);
        SyncMenuStage(MenuPage == TourMenu::EPage::Home);
        return;
    }
    const bool bHeavyAction = (Focus == TourMenu::EFocus::Vehicle) ||
        (Focus == TourMenu::EFocus::Track && MenuPage == TourMenu::EPage::Track);
    if (bHeavyAction && IsMenuHeavySwitchCoolingDown()) return;
    if (TourMenu::AdjustFocus(Menu, Delta))
    {
        EnsureValidPageFocus();
        SyncMenuStage(MenuPage == TourMenu::EPage::Home);
    }
}

void ATourDriver::MenuActivate()
{
    if (Menu.Focus == int32(TourMenu::EFocus::AILineup))
    {
        OpenAILineupOverlay();
        return;
    }
    if (Menu.Focus == int32(TourMenu::EFocus::TimeOfDay))
    {
        MenuMoveTimeOfDay(1);
        return;
    }
    if (Menu.Focus == int32(TourMenu::EFocus::Weather))
    {
        MenuMoveWeather(1);
        return;
    }
    if (Menu.Focus == int32(TourMenu::EFocus::TireCompound))
    {
        TourMenu::MoveTireCompound(Menu, 1);
        SyncMenuStage(MenuPage == TourMenu::EPage::Home);
        return;
    }
    if (MenuPage != TourMenu::EPage::Home)
    {
        if (Menu.Focus == int32(TourMenu::EFocus::Start))
        {
            FinishMenuPage(true);
            StartDriveFromMenu();
        }
        else
        {
            FinishMenuPage(true);
        }
        return;
    }
    if (Menu.Focus == int32(TourMenu::EFocus::Vehicle)) OpenMenuPage(TourMenu::EPage::Vehicle);
    else if (Menu.Focus == int32(TourMenu::EFocus::Track)) OpenMenuPage(TourMenu::EPage::Track);
    else if (Menu.Focus == int32(TourMenu::EFocus::Difficulty)) CycleMenuDifficulty(1);
    else if (Menu.Focus == int32(TourMenu::EFocus::Quit)) OpenMenuQuitConfirm(true);
    else
    {
        HandleMenuCommand(TourMenu::ActivateFocus(Menu));
        EnsureValidHomeFocus();
    }
}

void ATourDriver::MenuSelectPaint(int32 Index) { ResetMenuQuitConfirm(); TourMenu::SetPaint(Menu, Index); SyncMenuStage(true); }
void ATourDriver::MenuSetMapView(TourMenu::EMapView View) { ResetMenuQuitConfirm(); TourMenu::SetMapView(Menu, View); SyncMenuStage(true); }
void ATourDriver::MenuMoveTimeOfDay(int32 Delta)
{
    if (Delta == 0) return;
    ResetMenuQuitConfirm();
    TourMenu::MoveTimeOfDay(Menu, Delta);
    ApplyActiveAtmosphere();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}
void ATourDriver::MenuSetTimeOfDay(TourAtmosphere::ETourTimeOfDaySetting Setting)
{
    ResetMenuQuitConfirm();
    TourMenu::SetTimeOfDay(Menu, Setting);
    ApplyActiveAtmosphere();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}
void ATourDriver::MenuMoveWeather(int32 Delta)
{
    if (Delta == 0) return;
    ResetMenuQuitConfirm();
    TourMenu::MoveWeather(Menu, Delta);
    ApplyActiveAtmosphere();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}
void ATourDriver::MenuSetWeather(TourAtmosphere::ETourWeather Weather)
{
    ResetMenuQuitConfirm();
    TourMenu::SetWeather(Menu, Weather);
    ApplyActiveAtmosphere();
    SyncMenuStage(MenuPage == TourMenu::EPage::Home);
}
void ATourDriver::MenuSetFocus(TourMenu::EFocus Focus)
{
    if (Focus != TourMenu::EFocus::Quit) ResetMenuQuitConfirm();
    TourMenu::SetFocus(Menu, Focus);
}
void ATourDriver::MenuOpenSettings()
{
    ResetMenuQuitConfirm();
    CloseAILineupOverlay();
    FlushPendingMenuSave();
    TourMenu::OpenSettings(*this);
}

void ATourDriver::MenuShowStatus(const FString& Text, double Seconds)
{
    Menu.Status = Text;
    Menu.StatusUntil = Menu.Clock + Seconds;
}

void ATourDriver::MenuQuit()
{
    FlushPendingMenuSave();
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        PC->ConsoleCommand(TEXT("quit"));
    else
        FPlatformMisc::RequestExit(false);
}

void ATourDriver::EnterMenu()
{
    if (bMenu) return;
    // Tear down any active pause state, multi-car grid and drive session before showing the menu.
    PauseMenu.Close();
    PauseGamepadNav.Reset();
    bPauseTransitionFrame = false;
    SetDrivePauseWorldState(false);
    StopGamepadHaptics();
    if (WheelDevice) { WheelDevice->Shutdown(); WheelDevice.Reset(); }
    if (PerfOverlay) PerfOverlay->SetEnabled(false);
    DestroyGridParticipants();
    if (ContactSim) { ContactSim->Stop(); ContactSim.Reset(); }
#if WITH_DEV_AUTOMATION_TESTS
    if (Replay) { Replay->Stop(); Replay.Reset(); }
    GroundCheck.Reset();
    ManualReplay.Reset();
#endif
    if (DriveSound) { DriveSound->Stop(); DriveSound->DestroyComponent(); DriveSound = nullptr; }
    if (Body) { Body->Destroy(); Body = nullptr; }
    Racer.Reset();
    PowerLog.Reset();
    Telemetry.Reset();
    ManualLog.File.Reset();
    bMenu = true;
    if (IsValid(Circuit)) Circuit->ResetStartLights();
    bMenuStartTransitionPending = false;
    MenuStartTransitionFrame = 0;
    if (!MenuPrewarmer) MenuPrewarmer = MakeUnique<FTourMenuPrewarmer>();
    MenuRepeatKey = FKey();
    MenuGamepadNav.Reset();
    bMenuQuitConfirm = false;
    bMenuQuitConfirmSelectQuit = false;
    AILineupOverlay.Close();
    SetMenuSlateNavigationSuppressed(true);
    bMenuSaveDirty = false;
    bMenuSettingsSaveDirty = false;
    MenuSaveDueAt = 0.;
    MenuHeavySwitchCooldownUntil = 0.;
    MenuHeavySwitchFrame = 0;
    MenuPage = TourMenu::EPage::Home;
    bMenuDetails = false;
    bMenuOverlay = false;
    bInputReady = false;
    bAutoDrive = bRunning = bInspect = bPhoto = false;
    ResetTrackRecoveryPrompt();
    bTest = bProbe = bLapTest = bStraightTest = false;
    ThrottleInput = BrakeInput = SteeringInput = 0.f;
    Speed = 0.;
    Lap.ResetRun(); TrackLimits.Reset(); Cue = {}; Instruments.ResetRun(); HudRuntimeState.ResetRun(); Chase.Reset();
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Chassis->SetSimulatePhysics(false);
    Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SetActorLocationAndRotation(FVector(0, 0, -100000), FRotator::ZeroRotator, false, nullptr, ETeleportType::TeleportPhysics);
    Camera->SetAbsolute(true, true, true);
    Camera->SetProjectionMode(ECameraProjectionMode::Orthographic);
    Camera->SetAutoCalculateOrthoPlanes(false);
    Camera->SetUpdateOrthoPlanes(false);
    // Keep VolumetricClouds visible for the sunlit glass-atrium showroom skylight;
    // ApplyMenuCamera() dynamically gates track rendering & camera post-process
    // between Home/Vehicle (off-screen circuit hidden) and live Circuit Select.
    MenuTrackShowcaseState.Reset();
    MenuTrackOverviewAtmosphereState.Reset();
    FTourLookDev::SetCloudsVisible(GetWorld(), Settings.bClouds);
    if (!MenuStage && GetWorld())
    {
        FActorSpawnParameters Params;
        Params.Owner = this;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        MenuStage = GetWorld()->SpawnActor<ATourMenuStage>(FVector(ATourMenuStage::MapOriginX, 0., 0.), FRotator::ZeroRotator, Params);
    }
    Menu.Clock = 0.;
    Menu.Status.Reset();
    Menu.StatusUntil = -1.;
    const TCHAR* Cmd = FCommandLine::Get();
    bMenuCapture = FParse::Param(Cmd, TEXT("TourMenuCapture"));
    bMenuBench = FParse::Value(Cmd, TEXT("TourMenuBench="), MenuBenchSeconds) && MenuBenchSeconds > 0.;
    FString MenuShotCheck;
    const bool bHasMenuShotFlag = FParse::Param(Cmd, TEXT("TourMenuShot"))
        || (FParse::Value(Cmd, TEXT("TourMenuShot="), MenuShotCheck, false) && !MenuShotCheck.IsEmpty());
    bMenuNoSave = bMenuNoSave || bMenuCapture || bMenuBench || FParse::Param(Cmd, TEXT("TourNoMenuSave")) || bHasMenuShotFlag;
    MenuShotDir = FPaths::ProjectSavedDir() / TEXT("MainMenu");
    FParse::Value(Cmd, TEXT("TourMenuShotDir="), MenuShotDir);
    MenuCaptureStep = 0;
    MenuBenchStart = 0.; MenuBenchFirst = 0.; MenuBenchFrames = 0; MenuBenchTimes.Reset();
    MenuBenchWarmFrames = 0;
    // Sample local wall-clock time ONCE on menu entry (never polled in Tick).
    TourMenu::RefreshResolvedAutoTimeOfDay(Menu);
    SessionTireCompoundSetting = Menu.TireCompound;
    SessionWeatherRate = Menu.WeatherRate;
    SessionWeatherSeed = Menu.WeatherSeed;
    SyncMenuStage(false);
    // Apply Showroom hero + RT pool reclamation caps before Frame 0 renders so Showroom
    // never over-allocates a 4096-page VSM pool or 150% TSR history buffer on startup.
    FTourLookDev::SetShowroomHeroRendering(true);
    ApplyActiveAtmosphere();
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        PC->bShowMouseCursor = true;
        PC->bEnableClickEvents = true;
        FocusGameViewportForMenu(PC, true);
    }
    StartMenuBgm();
    UE_LOG(LogTemp, Display, TEXT("TOUR MENU open vehicle=%s paint=%s track=%s view=%s stage=%d"),
        *TourMenu::GetVehicle(Menu).Id, *TourMenu::GetPaint(Menu).Id, *TourMenu::GetTrack(Menu).Id,
        *TourMenu::MapViewId(Menu.MapView), MenuStage ? 1 : 0);
}

bool ATourDriver::IsMenuPrewarmReady() const
{
    return MenuPrewarmer && MenuPrewarmer->IsReadyForSelection(Menu, Settings);
}

void ATourDriver::StartDriveFromMenu()
{
    if (!bMenu) return;
    if (bMenuStartTransitionPending) return;
    FadeOutMenuBgm();

    const TourTrackRegistry::ETourCircuitId TargetId = TourMenu::GetTrack(Menu).CircuitId;
    const bool bWarmTrackAndTiles = IsValid(Circuit)
        && Circuit->GetTrackId() == TargetId
        && Circuit->IsGeometryBuilt()
        && Circuit->GetCachedTiles().IsValid();

    // If background pre-warming or track/tile construction is not yet complete, paint
    // 1 frame of our dark-glass PREPARING GRID... banner (zero SBackgroundBlur) so the
    // UI gives instant non-frozen feedback before executing the load on the next tick.
    if (!bWarmTrackAndTiles && !IsMenuPrewarmReady())
    {
        ResetMenuQuitConfirm();
        bMenuStartTransitionPending = true;
        MenuStartTransitionFrame = GFrameCounter;
        return;
    }

    ExecuteStartDriveFromMenu();
}

void ATourDriver::ExecuteStartDriveFromMenu()
{
    if (!bMenu) return;
    FadeOutMenuBgm();
    const double StartClickS = FPlatformTime::Seconds();
    const bool bWasPrewarmed = IsMenuPrewarmReady();
    bMenuStartTransitionPending = false;
    MenuStartTransitionFrame = 0;
    ResetMenuQuitConfirm();
    CloseAILineupOverlay();
    MenuGamepadNav.Reset();
    FlushPendingMenuSave();
    bMenu = false;
    SetMenuSlateNavigationSuppressed(IsSettingsOpen() || IsPauseMenuOpen());
    if (MenuStage) { MenuStage->Destroy(); MenuStage = nullptr; }
    Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
    Camera->SetFieldOfView(80.f);
    Camera->SetOrthoWidth(0.f);
    Camera->SetOrthoNearClipPlane(0.f);
    Camera->SetOrthoFarClipPlane(0.f);
    Camera->SetAutoCalculateOrthoPlanes(true);
    Camera->SetUpdateOrthoPlanes(true);
    Camera->SetAbsolute(false, true, false);
    MenuTrackShowcaseState.Reset();
    MenuTrackOverviewAtmosphereState.Reset();
    FTourLookDev::ConfigureCameraPostProcess(Camera->PostProcessSettings);
    FTourLookDev::SetShowroomHeroRendering(false);
    FTourLookDev::SetCircuitShowcaseAtmosphere(GetWorld(), false, false);
    EnsureActiveTrack(TourMenu::GetTrack(Menu).CircuitId);
    if (Circuit) Circuit->SetTrackRenderingVisible(true);
    FTourLookDev::SetCloudsVisible(GetWorld(), Settings.bClouds);
    bInputReady = false;
    const FTransform StartTx = IsValid(Circuit)
        ? Circuit->GetStartGridTransform(51.0)
        : FTransform(TourModeInternal::GridOrigin);
    SetActorLocationAndRotation(StartTx.GetLocation(), StartTx.GetRotation().Rotator(), false, nullptr, ETeleportType::TeleportPhysics);
    Chassis->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Chassis->SetSimulatePhysics(true);
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        PC->bShowMouseCursor = false;
        PC->bEnableClickEvents = false;
        PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
    }
    SessionTireCompoundSetting = Menu.TireCompound;
    SessionWeatherRate = Menu.WeatherRate;
    SessionWeatherSeed = Menu.WeatherSeed;
    UpdateInstrumentsWeatherSnapshot();
    UE_LOG(LogTemp, Display, TEXT("TOUR MENU start drive vehicle=%s paint=%s track=%s view=%s weather=%s tire=%s prewarmed=%d"),
        *TourMenu::GetVehicle(Menu).Id, *TourMenu::GetPaint(Menu).Id, *TourMenu::GetTrack(Menu).Id,
        *TourMenu::MapViewId(Menu.MapView),
        TourAtmosphere::WeatherId(Menu.Weather),
        TourAtmosphere::TireCompoundSettingId(Menu.TireCompound),
        bWasPrewarmed ? 1 : 0);
    bStartedFromMenu = true;
    InitDrive();
    if (MenuPrewarmer) MenuPrewarmer->Reset();
    UE_LOG(LogTemp, Display, TEXT("TOUR MENU start-to-ready totalMs=%.1f track=%s cars=%d prewarmed=%d"),
        (FPlatformTime::Seconds() - StartClickS) * 1000.0,
        *TourMenu::GetTrack(Menu).Id, RaceCars.Num(), bWasPrewarmed ? 1 : 0);
}

void ATourDriver::RequestMenuShot(const FString& Name)
{
    if (MenuShotDir.IsEmpty()) return;
    IFileManager::Get().MakeDirectory(*MenuShotDir, true);
    const FString Path = FPaths::Combine(MenuShotDir, Name + TEXT(".png"));
    FScreenshotRequest::RequestScreenshot(Path, true, false);
    UE_LOG(LogTemp, Display, TEXT("TOUR MENU shot %s paint=%s focus=%d view=%s stageClock=%.2f"),
        *Path, *TourMenu::GetPaint(Menu).Id, Menu.Focus, *TourMenu::MapViewId(Menu.MapView), MenuStage ? MenuStage->GetStageClock() : 0.);
}

void ATourDriver::TickMenu(float Dt)
{
    Menu.Clock += Dt;
    UpdateMenuBgm(Dt);
    if (bMenuStartTransitionPending)
    {
        if (GFrameCounter != MenuStartTransitionFrame)
        {
            ExecuteStartDriveFromMenu();
        }
        return;
    }
    // P2: Strictly frame-budgeted (<= 1.6 ms GT) background pre-warming while browsing menu.
    if (MenuPrewarmer && Menu.Clock >= FTourMenuPrewarmer::PrewarmStartDelaySec && !bMenuCapture)
    {
        MenuPrewarmer->Tick(Menu, Settings, Dt, FTourMenuPrewarmer::PrewarmDefaultBudgetMs);
    }
    APlayerController* PC = Cast<APlayerController>(GetController());
    if (!PC) return;

#if WITH_DEV_AUTOMATION_TESTS
    FString BindingsShotDir;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourBindingsShot="), BindingsShotDir, false) && !BindingsShotDir.IsEmpty())
    {
        // Deterministic single-boot 3-shot 1080p visual proof for Bot Item 364 (Settings -> 06 Bindings):
        //   01_bindings_gamepad_driving_zh.png  (zh-CN, Gamepad schematic, Driving context, Gamepad prompts)
        //   02_bindings_gamepad_spectate_en.png (EN, Gamepad schematic, Spectate context, Gamepad prompts)
        //   03_bindings_keyboard_matrix_zh.png  (zh-CN, 3-col Keyboard matrix, KBM prompts)
        static int32 BindingsStage = 0;
        static double BindingsStageAt = 0.0;
        static bool bBindingsApplied = false;
        const FString OutDir = FPaths::IsRelative(BindingsShotDir)
            ? (FPaths::ProjectDir() / BindingsShotDir) : BindingsShotDir;

        if (BindingsStage < 3)
        {
            if (!bBindingsApplied && Menu.Clock >= (BindingsStage == 0 ? 1.85 : BindingsStageAt + 0.15))
            {
                bBindingsApplied = true;
                if (!IsSettingsOpen()) MenuOpenSettings();
                SettingsMenu.MoveCategory(int32(TourSettings::ECategory::Bindings) - SettingsMenu.Category);
                SettingsMenu.FocusZone = TourSettings::ESettingsFocusZone::Options;
                if (BindingsStage == 0)
                {
                    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
                    TourInput::SetActiveDevice(ETourInputDevice::Gamepad);
                    SettingsMenu.SetBindingsTab(TourBindings::EBindingViewTab::Gamepad);
                    SettingsMenu.SetBindingsContext(TourBindings::EBindingPadContext::Driving);
                }
                else if (BindingsStage == 1)
                {
                    TourLoc::SetLanguage(ETourLanguage::English);
                    TourInput::SetActiveDevice(ETourInputDevice::Gamepad);
                    SettingsMenu.SetBindingsTab(TourBindings::EBindingViewTab::Gamepad);
                    SettingsMenu.SetBindingsContext(TourBindings::EBindingPadContext::Spectate);
                }
                else
                {
                    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
                    TourInput::SetActiveDevice(ETourInputDevice::KeyboardMouse);
                    SettingsMenu.SetBindingsTab(TourBindings::EBindingViewTab::Keyboard);
                    SettingsMenu.SetBindingsContext(TourBindings::EBindingPadContext::Driving);
                }
                BindingsStageAt = Menu.Clock;
            }
            else if (bBindingsApplied && Menu.Clock >= BindingsStageAt + 0.75)
            {
                static const TCHAR* Names[3] = {
                    TEXT("01_bindings_gamepad_driving_zh.png"),
                    TEXT("02_bindings_gamepad_spectate_en.png"),
                    TEXT("03_bindings_keyboard_matrix_zh.png")
                };
                IFileManager::Get().MakeDirectory(*OutDir, true);
                const FString ShotPath = OutDir / Names[BindingsStage];
                FScreenshotRequest::RequestScreenshot(ShotPath, true, false);
                UE_LOG(LogTemp, Display, TEXT("TOUR BINDINGS SHOT %s stage=%d lang=%s tab=%d ctx=%d"),
                    *ShotPath, BindingsStage, TourLoc::LanguageKey(TourLoc::GetLanguage()),
                    int32(SettingsMenu.BindingsTab), int32(SettingsMenu.BindingsContext));
                ++BindingsStage;
                bBindingsApplied = false;
                BindingsStageAt = Menu.Clock;
            }
        }
        else if (Menu.Clock >= BindingsStageAt + 0.7)
        {
            FPlatformMisc::RequestExit(false);
            return;
        }
        return;
    }

    FString SingleMenuShotPath;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourMenuShot="), SingleMenuShotPath, false) && !SingleMenuShotPath.IsEmpty())
    {
        // Isolate automated -TourMenuShot captures from live keyboard/XInput controller polling
        // so background controller activity from other sessions can never drift circuit/view/glyphs.
        static bool bMenuShotPageApplied = false;
        static bool bMenuShotRequested = false;
        double ShotAt = 1.6;
        FParse::Value(FCommandLine::Get(), TEXT("TourMenuShotAt="), ShotAt);
        if (!bMenuShotPageApplied && Menu.Clock >= 0.25)
        {
            bMenuShotPageApplied = true;
            FString PageArg;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourMenuPage="), PageArg))
            {
                if (PageArg.Equals(TEXT("vehicle"), ESearchCase::IgnoreCase) || PageArg.Equals(TEXT("garage"), ESearchCase::IgnoreCase))
                    OpenMenuPage(TourMenu::EPage::Vehicle);
                else if (PageArg.Equals(TEXT("track"), ESearchCase::IgnoreCase) || PageArg.Equals(TEXT("circuit"), ESearchCase::IgnoreCase))
                    OpenMenuPage(TourMenu::EPage::Track);
                else if (PageArg.Equals(TEXT("ai"), ESearchCase::IgnoreCase) || PageArg.Equals(TEXT("aigrid"), ESearchCase::IgnoreCase))
                    SwitchMenuHeaderTab(3);
                else if (PageArg.Equals(TEXT("settings"), ESearchCase::IgnoreCase))
                    SwitchMenuHeaderTab(4);
            }
            if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuDetails")))
                bMenuDetails = true;
            if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuQuitConfirm")))
                OpenMenuQuitConfirm(false);
            if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuAILineup")))
            {
                OpenAILineupOverlay();
                int32 FocusZoneArg = -1;
                if (FParse::Value(FCommandLine::Get(), TEXT("TourMenuAILineupZone="), FocusZoneArg) && FocusZoneArg >= 0 && FocusZoneArg <= 4)
                {
                    AILineupOverlay.Zone = TourAIGrid::EZone(FocusZoneArg);
                }
                int32 FocusSlotArg = -1;
                if (FParse::Value(FCommandLine::Get(), TEXT("TourMenuAILineupSlot="), FocusSlotArg) && FocusSlotArg >= 0)
                {
                    AILineupOverlay.Zone = TourAIGrid::EZone::Slots;
                    AILineupOverlay.SlotIndex = FocusSlotArg;
                    AILineupOverlay.Clamp(TourVehicleRegistry::All().Num(), TourMenu::EffectiveAICount(Menu));
                }
                if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuAILineupCustomPreview")))
                {
                    Settings.SetAiSlotArchetype(0, TourAI::EDriverArchetype::DefensiveWall);
                    TourAI::FDriverDNA CustomDna = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::ApexHunter);
                    CustomDna.LineStyleVU = 0.90;
                    CustomDna.BrakeAggression = 0.98;
                    CustomDna.RacecraftBoldness = 0.95;
                    CustomDna.DefenseCommitment = 0.85;
                    CustomDna.PressureComposure = 0.80;
                    CustomDna.TireManagement = 0.55;
                    Settings.SetAiSlotCustomDNA(1, CustomDna);
                    AILineupOverlay.SlotIndex = 1;
                    AILineupOverlay.Zone = TourAIGrid::EZone::InspectorAxes;
                    AILineupOverlay.AxisIndex = 1;
                }
            }
            if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuToastPreview")))
            {
                TourMenu::SetRaceMode(Menu, TourMenu::ERaceMode::Qualifying);
                TourMenu::SetAICount(Menu, 1);
                TourMenu::MoveAICount(Menu, 1); // Triggers Qualifying -> Race auto-upgrade toast (2.5 s)
                Menu.StatusUntil = Menu.Clock + 30.0;
            }
            int32 SettingsCatArg = -1;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourMenuSettingsCat="), SettingsCatArg) && SettingsCatArg >= 0)
            {
                MenuOpenSettings();
                SettingsMenu.MoveCategory(SettingsCatArg - SettingsMenu.Category);
                if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuSettingsDirty")))
                    SettingsMenu.bDirty = true;
            }
            SyncMenuStage(false);
            ApplyActiveAtmosphere();
            if (FParse::Param(FCommandLine::Get(), TEXT("TourMenuRear")) && MenuStage)
            {
                // Orbit Showroom preview car to rear-3/4 view for taillight verification.
                MenuStage->AddShowroomYawOrbit(1.0f, 1.55f);
            }
        }
        if (!bMenuShotRequested && Menu.Clock >= ShotAt)
        {
            bMenuShotRequested = true;
            const FString FullPath = FPaths::IsRelative(SingleMenuShotPath) ? (FPaths::ProjectDir() / SingleMenuShotPath) : SingleMenuShotPath;
            const FString Dir = FPaths::GetPath(FullPath);
            if (!Dir.IsEmpty()) IFileManager::Get().MakeDirectory(*Dir, true);
            FScreenshotRequest::RequestScreenshot(FullPath, true, false);
            UE_LOG(LogTemp, Display, TEXT("TOUR MENU SHOT %s vehicle=%s paint=%s track=%s view=%s page=%d tod=%s resolved=%s weather=%s tire=%s clock=%.2f"),
                *FullPath, *TourMenu::GetVehicle(Menu).Id, *TourMenu::GetPaint(Menu).Id,
                *TourMenu::GetTrack(Menu).Id, *TourMenu::MapViewId(Menu.MapView), int32(MenuPage),
                TourAtmosphere::TimeOfDaySettingId(Menu.TimeOfDaySetting),
                TourAtmosphere::ResolvedTimeOfDayId(TourMenu::EffectiveResolvedTimeOfDay(Menu)),
                TourAtmosphere::WeatherId(Menu.Weather),
                TourAtmosphere::TireCompoundSettingId(Menu.TireCompound), Menu.Clock);
        }
        if (bMenuShotRequested && Menu.Clock >= ShotAt + 0.7)
        {
            FPlatformMisc::RequestExit(false);
            return;
        }
        return;
    }
#endif

    TourInput::SamplePlayerController(PC);

    // Scripted capture for documentation screenshots; never saves config.
    if (bMenuCapture)
    {
        using namespace TourMenu;
        struct FStep
        {
            EPage Page;
            int32 Paint;
            ERaceMode RaceMode;
            int32 AiCount;
            bool Details;
            int32 SettingsCat; // -1 = closed, 0..5 = Settings category
            TourSettings::ESettingId FocusSetting;
            const TCHAR* Name;
        };
        static const FStep Steps[] = {
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false, -1, TourSettings::ESettingId::Count,    TEXT("home")},
            {EPage::Home,    0, ERaceMode::Race,       7, false, -1, TourSettings::ESettingId::Count,    TEXT("home-race")},
            {EPage::Vehicle, 1, ERaceMode::Qualifying, 0, false, -1, TourSettings::ESettingId::Count,    TEXT("vehicle")},
            {EPage::Vehicle, 3, ERaceMode::Qualifying, 0, true,  -1, TourSettings::ESettingId::Count,    TEXT("vehicle-details")},
            {EPage::Track,   0, ERaceMode::Race,       7, false, -1, TourSettings::ESettingId::Count,    TEXT("track")},
            {EPage::Track,   0, ERaceMode::Race,       7, true,  -1, TourSettings::ESettingId::Count,    TEXT("track-details")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false,  0, TourSettings::ESettingId::Count,    TEXT("settings-physics")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false,  1, TourSettings::ESettingId::Count,    TEXT("settings-driving")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false,  2, TourSettings::ESettingId::Upscaler, TEXT("settings-display")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false,  4, TourSettings::ESettingId::Count,    TEXT("settings-controls")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false,  int32(TourSettings::ECategory::Bindings), TourSettings::ESettingId::Count, TEXT("settings-bindings")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false,  int32(TourSettings::ECategory::Credits),  TourSettings::ESettingId::Count, TEXT("credits")},
            {EPage::Home,    0, ERaceMode::Qualifying, 0, false, -1, TourSettings::ESettingId::Count,    TEXT("return")},
        };
        constexpr int32 StepCount = UE_ARRAY_COUNT(Steps);
        const double T0 = .65, Period = 1.10, Settle = .60;
        if (MenuCaptureStep < StepCount * 2)
        {
            const int32 I = MenuCaptureStep / 2;
            const bool bApply = (MenuCaptureStep % 2) == 0;
            const double Due = T0 + I * Period + (bApply ? 0. : Settle);
            if (Menu.Clock >= Due)
            {
                if (bApply)
                {
                    const FStep& St = Steps[I];
                    if (IsSettingsOpen()) CloseSettings();
                    FinishMenuPage(false);
                    MenuSetFocus(St.SettingsCat >= 0 ? EFocus::Settings : EFocus::Start);
                    TourMenu::SetMapView(Menu, EMapView::Orbit);
                    TourMenu::SetRaceMode(Menu, St.RaceMode);
                    if (St.AiCount > 0) TourMenu::SetAICount(Menu, St.AiCount);
                    OpenMenuPage(St.Page);
                    bMenuDetails = St.Details;
                    TourMenu::SetPaint(Menu, St.Paint);
                    if (St.SettingsCat >= 0)
                    {
                        MenuOpenSettings();
                        SettingsMenu.MoveCategory(St.SettingsCat - SettingsMenu.Category);
                        if (St.FocusSetting != TourSettings::ESettingId::Count)
                        {
                            for (int32 RowIdx = 0; RowIdx < SettingsMenu.RowCount(); ++RowIdx)
                            {
                                if (SettingsMenu.RowId(RowIdx) == St.FocusSetting)
                                {
                                    SettingsMenu.MoveSelection(RowIdx - SettingsMenu.Selection);
                                    break;
                                }
                            }
                        }
                    }
                    SyncMenuStage(false);
                }
                else RequestMenuShot(Steps[I].Name);
                ++MenuCaptureStep;
            }
        }
        else if (Menu.Clock >= T0 + (StepCount - 1) * Period + Settle + 0.7)
        {
            FPlatformMisc::RequestExit(false);
            return;
        }
    }

    // Real-time frame-time benchmark for the live menu.
    if (bMenuBench)
    {
        const double Now = FPlatformTime::Seconds();
        if (MenuBenchStart <= 0.) MenuBenchStart = Now;
        if (++MenuBenchWarmFrames > 45)
        {
            if (MenuBenchFirst <= 0.)
            {
                MenuBenchFirst = Now;
                MenuBenchTimes.Reset();
                MenuBenchFrames = 0;
            }
            else
            {
                MenuBenchTimes.Add((Now - MenuBenchStart) * 1000.);
            }
            ++MenuBenchFrames;
            if (Now - MenuBenchFirst >= MenuBenchSeconds && (MenuBenchFrames >= 30 || Now - MenuBenchFirst >= 12.0))
            {
                TArray<double> Sorted = MenuBenchTimes;
                Sorted.Sort();
                double Sum = 0.;
                for (double V : MenuBenchTimes) Sum += V;
                const double Avg = MenuBenchTimes.Num() ? Sum / MenuBenchTimes.Num() : 0.;
                const double P99 = Sorted.Num() ? Sorted[FMath::Clamp(FMath::FloorToInt(Sorted.Num() * 0.99), 0, Sorted.Num() - 1)] : 0.;
                FIntPoint Size(0, 0);
                if (GEngine && GEngine->GameViewport && GEngine->GameViewport->Viewport) Size = GEngine->GameViewport->Viewport->GetSizeXY();
                UE_LOG(LogTemp, Display, TEXT("TOUR MENU BENCH seconds=%.2f frames=%d avgMs=%.3f p99Ms=%.3f fps=%.2f viewport=%dx%d"),
                    Now - MenuBenchFirst, MenuBenchFrames, Avg, P99, Avg > 0. ? 1000. / Avg : 0., Size.X, Size.Y);
                FPlatformMisc::RequestExit(false);
                return;
            }
        }
        MenuBenchStart = Now;
        if (IsEngineExitRequested()) return;
        return;
    }
    if (IsEngineExitRequested()) return;
    if (bMenuSaveDirty && Menu.Clock >= MenuSaveDueAt) FlushPendingMenuSave();
    if (bPendingWindowApply) { ApplyWindowResCommand(); bPendingWindowApply = false; }
    if (IsSettingsOpen())
    {
        Time += Dt;
        if (PC->WasInputKeyJustPressed(EKeys::F1) || PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Right))
            CloseSettings();
        else HandleSettingsInput(PC, Dt);
        return;
    }
    if (bMenuOverlay) return;

    const auto Press = [PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    if (bMenuCapture) return;
    // Sample analog Left Stick & LT/RT trigger edges once per frame so re-arm tracking
    // stays synchronized across all pages and never double-fires.
    const TourMenu::FGamepadNavEdge PadNav = SampleMenuGamepadNav(PC);

    // Modal Quit Confirmation dialog on HOME: consumes all inputs exclusively until confirmed or cancelled.
    if (bMenuQuitConfirm)
    {
        if (Press(EKeys::Escape) || Press(EKeys::Gamepad_FaceButton_Right))
        {
            HandleQuitConfirmChoice(false);
            return;
        }
        if (Press(EKeys::Left) || Press(EKeys::A) || Press(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0 ||
            Press(EKeys::Right) || Press(EKeys::D) || Press(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0)
        {
            bMenuQuitConfirmSelectQuit = !bMenuQuitConfirmSelectQuit;
            return;
        }
        if (Press(EKeys::Enter) || Press(EKeys::SpaceBar) || Press(EKeys::Gamepad_FaceButton_Bottom))
        {
            HandleQuitConfirmChoice(bMenuQuitConfirmSelectQuit);
            return;
        }
        return;
    }

    // Modal AI Opponent Lineup customizer overlay: consumes all inputs exclusively until closed.
    if (AILineupOverlay.bOpen)
    {
        HandleAILineupInput(PC, PadNav);
        return;
    }

    // Right Stick horizontal showroom car orbit on HOME & GARAGE.
    if (MenuPage != TourMenu::EPage::Track && MenuStage)
    {
        const float RawRightX = PC->PlayerInput
            ? PC->PlayerInput->GetRawKeyValue(EKeys::Gamepad_RightX)
            : PC->GetInputAnalogKeyState(EKeys::Gamepad_RightX);
        if (FMath::Abs(RawRightX) > 0.15f)
        {
            MenuStage->AddShowroomYawOrbit(RawRightX, Dt);
        }
    }

    // Global 5-tab top-level rail switching (HOME <-> GARAGE <-> CIRCUIT <-> AI GRID <-> SETTINGS) via Q/E and LB/RB!
    if (Press(EKeys::Q) || Press(EKeys::Gamepad_LeftShoulder)) { CycleMenuHeaderTab(-1); return; }
    if (Press(EKeys::E) || Press(EKeys::Gamepad_RightShoulder)) { CycleMenuHeaderTab(1); return; }

    if (Press(EKeys::Escape) || Press(EKeys::Gamepad_FaceButton_Right))
    {
        if (MenuPage == TourMenu::EPage::Home)
        {
            // Accidental Quit Guard: B / Esc on HOME opens the selectable Quit Confirm dialog
            // defaulting safely to Cancel; Left/Right selects Cancel vs Quit, A confirms, B cancels.
            OpenMenuQuitConfirm(false);
        }
        else FinishMenuPage(false);
        return;
    }
    if (TourMenu::GetVehicle(Menu).Paints.IsEmpty() || TourMenu::GetTrack(Menu).Variations.IsEmpty()) return;
    // Repeat only the last navigation key on lightweight rows; never repeat
    // confirmation, back, Track, or Vehicle switches.
    auto Nav = [&](const FKey& Key)
    {
        if (Press(Key))
        {
            MenuRepeatKey = Key;
            MenuRepeatAt = Menu.Clock + .42;
            return true;
        }
        if (Key != MenuRepeatKey || Menu.Clock < MenuRepeatAt || !PC->IsInputKeyDown(Key)) return false;
        MenuRepeatAt = Menu.Clock + .135;
        return true;
    };
    auto AdjustNav = [&](const FKey& Key)
    {
        return CanAutoRepeatFocus(TourMenu::EFocus(Menu.Focus)) ? Nav(Key) : Press(Key);
    };
    if (MenuPage == TourMenu::EPage::Home)
    {
        if (Press(EKeys::R) || Press(EKeys::Gamepad_FaceButton_Top)) { ResetMenuQuitConfirm(); MenuMoveRaceMode(1); return; }
        if (Press(EKeys::L)) { ResetMenuQuitConfirm(); MenuStepLapCount(1); return; }
        if (Press(EKeys::N) || PadNav.bRightTrigger) { ResetMenuQuitConfirm(); MenuMoveAICount(1); return; }
        if (PadNav.bLeftTrigger) { ResetMenuQuitConfirm(); MenuMoveAICount(-1); return; }
        if (Press(EKeys::H) || Press(EKeys::Gamepad_RightThumbstick)) { ResetMenuQuitConfirm(); CycleMenuDifficulty(); return; }
        if (Press(EKeys::T)) { ResetMenuQuitConfirm(); MenuSetFocus(TourMenu::EFocus::TimeOfDay); MenuMoveTimeOfDay(1); return; }
        if (Press(EKeys::Y)) { ResetMenuQuitConfirm(); MenuSetFocus(TourMenu::EFocus::Weather); MenuMoveWeather(1); return; }
        if (Press(EKeys::K))
        {
            ResetMenuQuitConfirm();
            MenuSetFocus(TourMenu::EFocus::TireCompound);
            TourMenu::MoveTireCompound(Menu, 1);
            SyncMenuStage(true);
            return;
        }
        if (Press(EKeys::G) || Press(EKeys::Gamepad_FaceButton_Left))
        {
            SwitchMenuHeaderTab(3);
            return;
        }
    }
    else if (MenuPage == TourMenu::EPage::Track)
    {
        if (Press(EKeys::V) || Press(EKeys::Gamepad_FaceButton_Top))
        {
            MenuSetMapView(TourMenu::EMapView(TourMenu::WrapIndex(int32(Menu.MapView) + 1, int32(TourMenu::EMapView::Count))));
            return;
        }
        if (Press(EKeys::One) || Press(EKeys::NumPadOne)) { MenuSetMapView(TourMenu::EMapView::Orbit); return; }
        if (Press(EKeys::Two) || Press(EKeys::NumPadTwo)) { MenuSetMapView(TourMenu::EMapView::TopDown); return; }
        if (Press(EKeys::Three) || Press(EKeys::NumPadThree)) { MenuSetMapView(TourMenu::EMapView::Cinematic); return; }
        if (Press(EKeys::R)) { MenuMoveRaceMode(1); return; }
        if (Press(EKeys::L)) { MenuStepLapCount(1); return; }
        if (Press(EKeys::N)) { MenuMoveAICount(1); return; }
        if (Press(EKeys::H)) { CycleMenuDifficulty(); return; }
        if (Press(EKeys::T)) { MenuSetFocus(TourMenu::EFocus::TimeOfDay); MenuMoveTimeOfDay(1); return; }
        if (Press(EKeys::Y)) { MenuSetFocus(TourMenu::EFocus::Weather); MenuMoveWeather(1); return; }
        if (Press(EKeys::G))
        {
            SwitchMenuHeaderTab(3);
            return;
        }
    }
    if (MenuPage != TourMenu::EPage::Home)
    {
        if (Press(EKeys::Tab) || Press(EKeys::Gamepad_FaceButton_Left))
        {
            bMenuDetails = !bMenuDetails;
            return;
        }
        if (bEnableSettingsKey && Press(EKeys::F1)) { MenuOpenSettings(); return; }
        if (Press(EKeys::Gamepad_Special_Right))
        {
            FinishMenuPage(true);
            StartDriveFromMenu();
            return;
        }
        if (Press(EKeys::Enter) || Press(EKeys::SpaceBar) || Press(EKeys::Gamepad_FaceButton_Bottom))
        {
            MenuActivate();
            return;
        }
        if (MenuPage == TourMenu::EPage::Vehicle)
        {
            if (PadNav.bLeftTrigger || PadNav.bRightTrigger ||
                Press(EKeys::LeftBracket) || Press(EKeys::RightBracket))
            {
                if (!IsMenuHeavySwitchCoolingDown())
                {
                    const int32 Delta = (PadNav.bLeftTrigger || Press(EKeys::LeftBracket)) ? -1 : 1;
                    TourMenu::MoveVehicle(Menu, Delta);
                    SyncMenuStage(false);
                }
                return;
            }
            if (Press(EKeys::Up) || Press(EKeys::W) || Press(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0)
                MenuMoveFocus(-1);
            else if (Press(EKeys::Down) || Press(EKeys::S) || Press(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0)
                MenuMoveFocus(1);
            if (AdjustNav(EKeys::Left) || AdjustNav(EKeys::A) || AdjustNav(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0)
                MenuAdjust(-1);
            else if (AdjustNav(EKeys::Right) || AdjustNav(EKeys::D) || AdjustNav(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0)
                MenuAdjust(1);
        }
        else
        {
            // Circuit page: LT/RT & [/] cycle Circuit directly; Up/Down moves across Track -> Camera View -> Confirm.
            if (PadNav.bLeftTrigger || PadNav.bRightTrigger ||
                Press(EKeys::LeftBracket) || Press(EKeys::RightBracket))
            {
                const int32 Delta = (PadNav.bLeftTrigger || Press(EKeys::LeftBracket)) ? -1 : 1;
                if (TourMenu::Tracks().Num() > 1)
                {
                    if (!IsMenuHeavySwitchCoolingDown())
                    {
                        TourMenu::MoveTrack(Menu, Delta);
                        SyncMenuStage(false);
                    }
                }
                else MenuMoveRaceMode(Delta);
                return;
            }
            if (Press(EKeys::Up) || Press(EKeys::W) || Press(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0)
                MenuMoveFocus(-1);
            else if (Press(EKeys::Down) || Press(EKeys::S) || Press(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0)
                MenuMoveFocus(1);
            if (AdjustNav(EKeys::Left) || AdjustNav(EKeys::A) || AdjustNav(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0)
                MenuAdjust(-1);
            else if (AdjustNav(EKeys::Right) || AdjustNav(EKeys::D) || AdjustNav(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0)
                MenuAdjust(1);
        }
        return;
    }
    if (Nav(EKeys::Up) || Nav(EKeys::W) || Nav(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0) MenuMoveFocus(-1);
    else if (Nav(EKeys::Down) || Nav(EKeys::S) || Nav(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0) MenuMoveFocus(1);
    if (AdjustNav(EKeys::Left) || AdjustNav(EKeys::A) || AdjustNav(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0) MenuAdjust(-1);
    else if (AdjustNav(EKeys::Right) || AdjustNav(EKeys::D) || AdjustNav(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0) MenuAdjust(1);
    if (Press(EKeys::Tab))
    {
        ResetMenuQuitConfirm();
        const bool bLeft = Menu.Focus == int32(TourMenu::EFocus::Vehicle) || Menu.Focus == int32(TourMenu::EFocus::Paint);
        TourMenu::SetFocus(Menu, bLeft ? TourMenu::EFocus::Track : TourMenu::EFocus::Vehicle);
    }
    if (Press(EKeys::Enter) || Press(EKeys::SpaceBar) || Press(EKeys::Gamepad_FaceButton_Bottom))
    {
        MenuActivate();
        if (!bMenu) return;
    }
    else if (Press(EKeys::G) || (bEnableSettingsKey && Press(EKeys::F1))) MenuOpenSettings();
    else if (Press(EKeys::Gamepad_Special_Right))
    {
        ResetMenuQuitConfirm();
        TourMenu::SetFocus(Menu, TourMenu::EFocus::Start);
        MenuActivate();
        if (!bMenu) return;
    }
}
