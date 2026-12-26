#include "TourSlatePauseMenu.h"
#include "TourDisplayInternal.h"
#include "../TourMode.h"
#include "../Audio/TourAudioComponent.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/AudioComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"

namespace
{
    TourPauseMenu::FExitHook& ExitHookStorage()
    {
        static TourPauseMenu::FExitHook Hook;
        return Hook;
    }
}

namespace TourPauseMenu
{
    const TCHAR* OptionLabel(EOption Option)
    {
        switch (Option)
        {
            case EOption::Resume:       return TEXT("RESUME");
            case EOption::Restart:      return TEXT("RESTART RACE");
            case EOption::Settings:     return TEXT("SETTINGS");
            case EOption::ReturnToMenu: return TEXT("RETURN TO MENU");
            case EOption::ExitGame:     return TEXT("EXIT GAME");
            default:                    return TEXT("");
        }
    }

    FName OptionHitBoxName(EOption Option)
    {
        static const FName Names[OptionCount] = {
            FName(TEXT("PauseResume")),
            FName(TEXT("PauseRestart")),
            FName(TEXT("PauseSettings")),
            FName(TEXT("PauseReturnToMenu")),
            FName(TEXT("PauseExitGame")),
        };
        const int32 Idx = FMath::Clamp(int32(Option), 0, OptionCount - 1);
        return Names[Idx];
    }

    bool ParseOptionHitBoxName(FName BoxName, EOption& OutOption)
    {
        for (int32 I = 0; I < OptionCount; ++I)
        {
            if (BoxName == OptionHitBoxName(EOption(I)))
            {
                OutOption = EOption(I);
                return true;
            }
        }
        return false;
    }

    FTourHudRect ComputeCardRectDesign()
    {
        return FTourHudRect{CardDesignX, CardDesignY, CardDesignW, CardDesignH, true};
    }

    FTourHudRect ComputeCardRectSlate()
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        return FTourHudRect{CardDesignX * K, CardDesignY * K, CardDesignW * K, CardDesignH * K, true};
    }

    FTourHudRect ComputeRowRectDesign(int32 Index)
    {
        if (Index < 0 || Index >= OptionCount) return {};
        return FTourHudRect{
            CardDesignX + RowInsetX,
            CardDesignY + RowStartOffsetY + float(Index) * RowStepDesignY,
            RowDesignW,
            RowDesignH,
            true
        };
    }

    FTourHudRect ComputeRowRectSlate(int32 Index)
    {
        const FTourHudRect D = ComputeRowRectDesign(Index);
        if (!D.bVisible) return {};
        constexpr float K = TourHudLayout::DesignToSlate;
        return FTourHudRect{D.X * K, D.Y * K, D.W * K, D.H * K, true};
    }

    int32 HitTestOptionSlate(float SlateX, float SlateY)
    {
        for (int32 I = 0; I < OptionCount; ++I)
        {
            const FTourHudRect R = ComputeRowRectSlate(I);
            if (R.bVisible && SlateX >= R.X && SlateX < R.X + R.W && SlateY >= R.Y && SlateY < R.Y + R.H)
            {
                return I;
            }
        }
        return INDEX_NONE;
    }

    void SetExitHook(FExitHook Hook)
    {
        ExitHookStorage() = MoveTemp(Hook);
    }

    bool TryInterceptExit(ATourDriver& Driver)
    {
        if (FExitHook& Hook = ExitHookStorage())
        {
            return Hook(Driver);
        }
        return false;
    }
}

namespace TourUI
{
    void FPanel::PauseMenu(const ATourDriver& Car) const
    {
        using namespace TourPauseMenu;
        if (!Car.IsPauseMenuOpen() || Car.IsSettingsOpen()) return;

        constexpr int32 BaseDepth = 12;
        constexpr float K = TourHudLayout::DesignToSlate;

        // 1. Subtle full-screen dark scrim (rgba(6, 9, 13, 0.56)) — zero 4K SBackgroundBlur cost.
        const C ScrimColor = RGB(0x06090d, 0.56f);
        HudBox(0.f, 0.f, TourHudLayout::DesignRefW, TourHudLayout::DesignRefH, ScrimColor, BaseDepth);

        // 2. Centered compact dark-glass card with crisp 1 px hairline border.
        const float CX = CardDesignX;
        const float CY = CardDesignY;
        const float CW = CardDesignW;
        const float CH = CardDesignH;

        const C CardFill = RGB(0x080e16, 0.94f);
        const C CardBorder = RGB(0xffffff, 0.12f);
        const C CardTopEdge = RGB(0xffffff, 0.22f);
        const C DividerCol = RGB(0xffffff, 0.10f);

        FScopedClip Clip(*this, CX, CY, CW, CH);
        HudBox(CX, CY, CW, CH, CardFill, BaseDepth + 1);
        HudRuleH(CX, CY, CW, CardTopEdge, BaseDepth + 2);
        HudRuleH(CX, CY + CH - 1.f, CW, CardBorder, BaseDepth + 2);
        HudRuleV(CX, CY, CH, CardBorder, BaseDepth + 2);
        HudRuleV(CX + CW - 1.f, CY, CH, CardBorder, BaseDepth + 2);

        // 3. Header: PAUSED + session mode badge + circuit / car telemetry subtitle.
        HudBox(CX + 20.f, CY + 22.f, 28.f, 2.f, HudFocus, BaseDepth + 2);
        HudText(CX + 20.f, CY + 54.f, TEXT("PAUSED"), 26.f, HudPaper, -1, "BoldItalic", false, BaseDepth + 3, 210.f, 18.f);

        const TCHAR* ModeBadge = TEXT("SOLO");
        if (Car.GetActiveRaceMode() == TourMenu::ERaceMode::Race) ModeBadge = TEXT("RACE");
        else if (Car.GetActiveRaceMode() == TourMenu::ERaceMode::Spectate) ModeBadge = TEXT("SPECTATE");

        const float BadgeW = 78.f;
        const float BadgeH = 22.f;
        const float BadgeX = CX + CW - 20.f - BadgeW;
        const float BadgeY = CY + 31.f;
        HudBox(BadgeX, BadgeY, BadgeW, BadgeH, RGB(0xffffff, 0.06f), BaseDepth + 2);
        HudRuleH(BadgeX, BadgeY, BadgeW, RGB(0xffffff, 0.14f), BaseDepth + 3);
        HudRuleH(BadgeX, BadgeY + BadgeH - 1.f, BadgeW, RGB(0xffffff, 0.10f), BaseDepth + 3);
        HudText(BadgeX + BadgeW * 0.5f, BadgeY + 15.5f, ModeBadge, 11.f, HudFocus, 0, "Bold", false, BaseDepth + 3, BadgeW - 8.f, 9.f);

        // Circuit + active car subtitle in muted telemetry mono.
        const TourTrackRegistry::FTourTrackDescriptor& TrackDesc = TourTrackRegistry::ById(Car.ActiveTrackId());
        const FString CircuitName = FString(TrackDesc.DisplayName ? TrackDesc.DisplayName : TEXT("CIRCUIT")).ToUpper();
        const FString VehicleName = Car.IsGT3() ? FString(TEXT("HURAC\u00C1N GT3")) : FString(TEXT("SU7 ULTRA"));
        const FString Subtitle = FString::Printf(TEXT("%s  \u00B7  %s"), *CircuitName, *VehicleName);
        HudText(CX + 20.f, CY + 77.f, Subtitle, 11.5f, HudSecondary, -1, "Regular", false, BaseDepth + 3, CW - 40.f, 9.5f);

        HudRuleH(CX + 18.f, CY + HeaderDesignH, CW - 36.f, DividerCol, BaseDepth + 2);

        // 4. Five vertical action rows: RESUME, RESTART RACE, SETTINGS, RETURN TO MENU, EXIT GAME.
        const int32 ActiveIdx = Car.GetPauseMenuState().SelectedIndex;
        const C ExitAccent = RGB(0xe84c52, 1.f);
        const C ExitTextFocused = RGB(0xffb4b7, 1.f);

        for (int32 I = 0; I < OptionCount; ++I)
        {
            const EOption Opt = EOption(I);
            const FTourHudRect Row = ComputeRowRectDesign(I);
            const bool bSelected = (I == ActiveIdx);
            const bool bExitRow = (Opt == EOption::ExitGame);

            const C RowFill = bSelected
                ? (bExitRow ? ScaleAlpha(ExitAccent, 0.14f) : ScaleAlpha(HudFocus, 0.11f))
                : RGB(0xffffff, 0.025f);
            const C RowBorder = bSelected
                ? (bExitRow ? ScaleAlpha(ExitAccent, 0.36f) : ScaleAlpha(HudFocus, 0.34f))
                : RGB(0xffffff, 0.07f);

            HudBox(Row.X, Row.Y, Row.W, Row.H, RowFill, BaseDepth + 2);
            HudRuleH(Row.X, Row.Y, Row.W, RowBorder, BaseDepth + 3);
            HudRuleH(Row.X, Row.Y + Row.H - 1.f, Row.W, RowBorder, BaseDepth + 3);
            HudRuleV(Row.X + Row.W - 1.f, Row.Y, Row.H, RowBorder, BaseDepth + 3);

            if (bSelected)
            {
                const C BarCol = bExitRow ? ExitAccent : HudFocus;
                HudBox(Row.X, Row.Y, 3.f, Row.H, BarCol, BaseDepth + 4);
            }
            else
            {
                HudRuleV(Row.X, Row.Y, Row.H, RowBorder, BaseDepth + 3);
            }

            const C LabelCol = bSelected
                ? (bExitRow ? ExitTextFocused : HudPaper)
                : (bExitRow ? ScaleAlpha(HudSecondary, 0.90f) : ScaleAlpha(HudPaper, 0.84f));

            HudText(Row.X + 20.f, Row.Y + 32.f, OptionLabel(Opt), 15.f, LabelCol, -1, "Bold", false, BaseDepth + 4, Row.W - 60.f, 12.f);

            if (bSelected)
            {
                // Crisp vector right chevron matching unified motorsport UI language.
                const float ChevX = (Row.X + Row.W - 22.f) * K;
                const float ChevY = (Row.Y + Row.H * 0.5f) * K;
                const float Dx = 3.5f * K;
                const float Dy = 5.0f * K;
                const C ChevCol = bExitRow ? ExitAccent : HudFocus;
                Path({V(ChevX - Dx, ChevY - Dy), V(ChevX + Dx, ChevY), V(ChevX - Dx, ChevY + Dy)}, ChevCol, 2.f * K, BaseDepth + 4);
            }
        }

        // 5. Footer keycap legend bar.
        const float FootY = CY + FooterDividerOffsetY;
        HudRuleH(CX, FootY, CW, DividerCol, BaseDepth + 2);
        HudBox(CX, FootY + 1.f, CW, FooterDesignH - 1.f, RGB(0x000000, 0.24f), BaseDepth + 2);
        HudText(CX + CW * 0.5f, FootY + 27.f, TEXT("ESC / B  RESUME   \u00B7   ENTER / A  SELECT"),
            11.f, HudSecondary, 0, "Bold", false, BaseDepth + 3, CW - 28.f, 9.5f);
    }
}

bool ATourDisplay::HandlePauseMenuHitBox(FName BoxName)
{
    ATourDriver* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Car->IsPauseMenuOpen() || Car->IsSettingsOpen()) return false;
    TourPauseMenu::EOption Opt = TourPauseMenu::EOption::Resume;
    if (!TourPauseMenu::ParseOptionHitBoxName(BoxName, Opt)) return false;
    return Car->HandlePauseMenuOptionClick(Opt);
}

bool ATourDisplay::HandlePauseMenuClick(ATourDriver& Car, APlayerController* PC)
{
    if (!PC || !Car.IsPauseMenuOpen() || Car.IsSettingsOpen()) return false;
    float X = 0.f, Y = 0.f;
    int32 W = 0, H = 0;
    PC->GetViewportSize(W, H);
    if (!PC->GetMousePosition(X, Y) || W <= 0 || H <= 0) return false;
    const float S = FMath::Min(float(W) / TourHudLayout::SafeFrameW, float(H) / TourHudLayout::SafeFrameH);
    if (S <= 0.f) return false;
    const float SlateX = (X - float(W) * 0.5f) / S + TourHudLayout::SafeFrameW * 0.5f;
    const float SlateY = (Y - float(H) * 0.5f) / S + TourHudLayout::SafeFrameH * 0.5f;
    const int32 HitIdx = TourPauseMenu::HitTestOptionSlate(SlateX, SlateY);
    if (HitIdx == INDEX_NONE) return false;
    return Car.HandlePauseMenuOptionClick(TourPauseMenu::EOption(HitIdx));
}

void ATourDriver::SetDrivePauseWorldState(bool bPaused)
{
    bPauseWorldActive = bPaused;
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (PC->IsPaused() != bPaused)
        {
            PC->SetPause(bPaused);
        }
    }
    if (DriveSound)
    {
        if (UAudioComponent* AudioComp = DriveSound->GetAudioComponent())
        {
            AudioComp->SetPaused(bPaused);
        }
    }
}

void ATourDriver::OpenPauseMenu()
{
    if (bParticipantCar || bMenu || PauseMenu.bOpen || SettingsMenu.bOpen) return;
    PauseMenu.Open(GFrameCounter);
    PauseGamepadNav.Reset();
    StopGamepadHaptics();
    if (ContactSim)
    {
        ContactSim->SetFfbConfig(false, float(Settings.FfbGain), float(Settings.FfbDamping), Settings.bFfbInvert);
        ContactSim->GetFfbChannel()->Reset();
    }
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        bPauseSavedCursor = PC->bShowMouseCursor;
        bPauseSavedClickEvents = PC->bEnableClickEvents;
        PC->bShowMouseCursor = true;
        PC->bEnableClickEvents = true;
        FocusGameViewportForMenu(PC, true);
    }
    SetMenuSlateNavigationSuppressed(true);
    SetDrivePauseWorldState(true);
    UE_LOG(LogTemp, Display, TEXT("TOUR pause menu open"));
}

void ATourDriver::ClosePauseMenu()
{
    if (!PauseMenu.bOpen) return;
    if (SettingsMenu.bOpen && PauseMenu.bOpenedSettingsFromPause)
    {
        SettingsMenu.Close();
        bMenuOverlay = false;
        bSettingsOwnCursor = false;
    }
    PauseMenu.Close();
    PauseGamepadNav.Reset();
    SetMenuSlateNavigationSuppressed(bMenu || SettingsMenu.bOpen);
    SetDrivePauseWorldState(false);
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (bAutoDrive)
        {
            PC->bShowMouseCursor = true;
            PC->bEnableClickEvents = true;
            PC->SetInputMode(FInputModeGameAndUI().SetLockMouseToViewportBehavior(EMouseLockMode::LockOnCapture)
                .SetHideCursorDuringCapture(true));
        }
        else
        {
            PC->bShowMouseCursor = false;
            PC->bEnableClickEvents = false;
            PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
        }
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR pause menu close (resume)"));
}

void ATourDriver::PauseMenuRestartRace()
{
    if (!PauseMenu.bOpen) return;
    ClosePauseMenu();
    ReturnToGrid();
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (PC->PlayerCameraManager)
        {
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        }
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR pause menu restart race"));
}

void ATourDriver::PauseMenuOpenSettings()
{
    if (!PauseMenu.bOpen || SettingsMenu.bOpen) return;
    PauseMenu.bOpenedSettingsFromPause = true;
    OpenSettings();
}

void ATourDriver::PauseMenuReturnToMenu()
{
    PauseMenu.Close();
    PauseGamepadNav.Reset();
    bPauseTransitionFrame = false;
    SetDrivePauseWorldState(false);
    EnterMenu();
}

void ATourDriver::PauseMenuExitGame()
{
    StopGamepadHaptics();
    FlushPendingMenuSave();
    if (TourPauseMenu::TryInterceptExit(*this))
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR pause menu exit intercepted"));
        return;
    }
    PauseMenu.Close();
    PauseGamepadNav.Reset();
    bPauseTransitionFrame = false;
    SetDrivePauseWorldState(false);
    if (DriveSound)
    {
        DriveSound->Stop();
    }
    MenuQuit();
}

void ATourDriver::ActivatePauseMenuOption(TourPauseMenu::EOption Option)
{
    using TourPauseMenu::EOption;
    switch (Option)
    {
        case EOption::Resume:       ClosePauseMenu(); break;
        case EOption::Restart:      PauseMenuRestartRace(); break;
        case EOption::Settings:     PauseMenuOpenSettings(); break;
        case EOption::ReturnToMenu: PauseMenuReturnToMenu(); break;
        case EOption::ExitGame:     PauseMenuExitGame(); break;
        default: break;
    }
}

bool ATourDriver::HandlePauseMenuOptionClick(TourPauseMenu::EOption Option)
{
    if (!PauseMenu.bOpen || SettingsMenu.bOpen) return false;
    if (PauseMenu.LastClickFrame > 0 && GFrameCounter <= PauseMenu.LastClickFrame + 1) return true;
    PauseMenu.LastClickFrame = GFrameCounter;
    PauseMenu.SetSelection(int32(Option));
    ActivatePauseMenuOption(Option);
    return true;
}

void ATourDriver::UpdatePauseMenuPointerHover(float SlateX, float SlateY)
{
    if (!PauseMenu.bOpen || SettingsMenu.bOpen) return;
    const FVector2D Pos(SlateX, SlateY);
    const bool bMoved = !PauseMenu.bHasPointerSample || FVector2D::DistSquared(Pos, PauseMenu.LastPointerSlate) > 1.0;
    PauseMenu.LastPointerSlate = Pos;
    PauseMenu.bHasPointerSample = true;
    const int32 HitIdx = TourPauseMenu::HitTestOptionSlate(SlateX, SlateY);
    PauseMenu.HoveredIndex = HitIdx;
    if (bMoved && HitIdx != INDEX_NONE)
    {
        PauseMenu.SetSelection(HitIdx);
    }
}

void ATourDriver::HandlePauseMenuInput(APlayerController* PC)
{
    if (!PC || !PauseMenu.bOpen || SettingsMenu.bOpen || PauseMenu.OpenedFrame == GFrameCounter) return;
    auto Pressed = [PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    auto RawAxis = [PC](const FKey& Key) -> float
    {
        return PC->PlayerInput ? PC->PlayerInput->GetRawKeyValue(Key) : PC->GetInputAnalogKeyState(Key);
    };
    const TourMenu::FGamepadNavEdge PadNav = PauseGamepadNav.Step(
        RawAxis(EKeys::Gamepad_LeftX),
        RawAxis(EKeys::Gamepad_LeftY),
        Pressed(EKeys::Gamepad_LeftTrigger),
        PC->IsInputKeyDown(EKeys::Gamepad_LeftTrigger),
        RawAxis(EKeys::Gamepad_LeftTriggerAxis),
        Pressed(EKeys::Gamepad_RightTrigger),
        PC->IsInputKeyDown(EKeys::Gamepad_RightTrigger),
        RawAxis(EKeys::Gamepad_RightTriggerAxis));

    if (Pressed(EKeys::Escape) || Pressed(EKeys::Gamepad_FaceButton_Right) || Pressed(EKeys::Gamepad_Special_Right))
    {
        ClosePauseMenu();
        return;
    }
    if (bEnableSettingsKey && Pressed(EKeys::F1))
    {
        PauseMenuOpenSettings();
        return;
    }
    if (Pressed(EKeys::Up) || Pressed(EKeys::W) || Pressed(EKeys::Gamepad_DPad_Up) || PadNav.StickY > 0)
    {
        PauseMenu.MoveSelection(-1);
    }
    else if (Pressed(EKeys::Down) || Pressed(EKeys::S) || Pressed(EKeys::Gamepad_DPad_Down) || PadNav.StickY < 0)
    {
        PauseMenu.MoveSelection(1);
    }
    if (Pressed(EKeys::LeftMouseButton))
    {
        ATourDisplay::HandlePauseMenuClick(*this, PC);
        return;
    }
    if (Pressed(EKeys::Enter) || Pressed(EKeys::SpaceBar) || Pressed(EKeys::Gamepad_FaceButton_Bottom))
    {
        ActivatePauseMenuOption(PauseMenu.SelectedOption());
    }
}
