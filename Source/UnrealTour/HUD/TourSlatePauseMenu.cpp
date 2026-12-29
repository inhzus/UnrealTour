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
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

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
    const TCHAR* HeaderLabel()
    {
        return TourLoc::Pick(TEXT("PAUSED"), TEXT("\u5DF2\u6682\u505C"));
    }

    const TCHAR* ModeBadgeLabel(TourMenu::ERaceMode Mode)
    {
        switch (Mode)
        {
            case TourMenu::ERaceMode::Race:       return TourLoc::Pick(TEXT("RACE"), TEXT("\u6B63\u8D5B"));
            case TourMenu::ERaceMode::Spectate:   return TourLoc::Pick(TEXT("SPECTATE"), TEXT("\u89C2\u6218"));
            case TourMenu::ERaceMode::Qualifying:
            default:                              return TourLoc::Pick(TEXT("QUALI"), TEXT("\u6392\u4F4D\u8D5B"));
        }
    }

    const TCHAR* OptionLabel(EOption Option)
    {
        switch (Option)
        {
            case EOption::Resume:       return TourLoc::Pick(TEXT("RESUME"), TEXT("\u7EE7\u7EED\u6E38\u620F"));
            case EOption::Restart:      return TourLoc::Pick(TEXT("RESTART RACE"), TEXT("\u91CD\u65B0\u5F00\u59CB"));
            case EOption::Settings:     return TourLoc::Pick(TEXT("SETTINGS"), TEXT("\u8BBE\u7F6E"));
            case EOption::ReturnToMenu: return TourLoc::Pick(TEXT("RETURN TO MENU"), TEXT("\u8FD4\u56DE\u83DC\u5355"));
            case EOption::ExitGame:     return TourLoc::Pick(TEXT("EXIT GAME"), TEXT("\u9000\u51FA\u6E38\u620F"));
            default:                    return TEXT("");
        }
    }

    const TCHAR* RestartConfirmLabel()
    {
        return TourLoc::Pick(TEXT("CONFIRM RESTART?"), TEXT("\u786E\u8BA4\u91CD\u65B0\u5F00\u59CB\uFF1F"));
    }

    const TCHAR* RestartConfirmActionHint()
    {
        if (TourInput::IsGamepad())
        {
            return TourLoc::Pick(TEXT("A CONFIRM"), TEXT("A \u786E\u8BA4"));
        }
        return TourLoc::Pick(TEXT("CONFIRM"), TEXT("\u518D\u6B21\u786E\u8BA4"));
    }

    const TCHAR* FooterHintLabel()
    {
        if (TourInput::IsGamepad())
        {
            return TourLoc::Pick(
                TEXT("B  RESUME   \u00B7   A  SELECT"),
                TEXT("B  \u7EE7\u7EED   \u00B7   A  \u786E\u8BA4"));
        }
        return TourLoc::Pick(
            TEXT("ESC  RESUME   \u00B7   ENTER  SELECT"),
            TEXT("ESC  \u7EE7\u7EED   \u00B7   ENTER  \u786E\u8BA4"));
    }

    FString FormatSubtitle(TourTrackRegistry::ETourCircuitId CircuitId, const TourVehicleRegistry::FVehicleEntry& Vehicle)
    {
        const TourTrackRegistry::FTourTrackDescriptor& TrackDesc = TourTrackRegistry::ById(CircuitId);
        FString VehicleName;
        if (Vehicle.DisplayName && *Vehicle.DisplayName)
        {
            VehicleName = Vehicle.DisplayName;
            VehicleName.ReplaceInline(TEXT("Huracan"), TEXT("Hurac\u00E1n"));
        }
        else if (Vehicle.HeroTitle && *Vehicle.HeroTitle)
        {
            VehicleName = Vehicle.HeroTitle;
        }
        else
        {
            VehicleName = TEXT("SU7 Ultra");
        }

        if (TourLoc::IsChinese())
        {
            const TCHAR* CircuitZh = (TrackDesc.ShortNameZh && *TrackDesc.ShortNameZh)
                ? TrackDesc.ShortNameZh
                : ((TrackDesc.ShortName && *TrackDesc.ShortName) ? TrackDesc.ShortName : TEXT("\u8D5B\u9053"));
            return FString::Printf(TEXT("%s  \u00B7  %s"), *VehicleName, CircuitZh);
        }

        const TCHAR* RawCircuit = (TrackDesc.ShortName && *TrackDesc.ShortName)
            ? TrackDesc.ShortName
            : ((TrackDesc.DisplayName && *TrackDesc.DisplayName) ? TrackDesc.DisplayName : TEXT("CIRCUIT"));
        return FString::Printf(TEXT("%s  \u00B7  %s"), *FString(RawCircuit).ToUpper(), *VehicleName.ToUpper());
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
    FString FormatPauseSubtitleWithWeather(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourVehicleRegistry::FVehicleEntry& Vehicle,
        ETourWeather Weather)
    {
        const FString Base = TourPauseMenu::FormatSubtitle(CircuitId, Vehicle);
        const TCHAR* WeatherLabel = FormatLocalizedWeatherSubtitleLabel(Weather);
        return FString::Printf(TEXT("%s  \u00B7  %s"), *Base, WeatherLabel);
    }

    void FPanel::PauseMenu(const ATourDriver& Car) const
    {
        using namespace TourPauseMenu;
        bool bPreviewForceOpen = false;
        bool bPreviewForceConfirm = false;
#if WITH_DEV_AUTOMATION_TESTS
        {
            FString PreviewMode;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false))
            {
                if (PreviewMode.Equals(TEXT("pause"), ESearchCase::IgnoreCase))
                {
                    bPreviewForceOpen = true;
                }
                else if (PreviewMode.Equals(TEXT("pause_confirm"), ESearchCase::IgnoreCase))
                {
                    bPreviewForceOpen = true;
                    bPreviewForceConfirm = true;
                }
            }
        }
#endif
        if ((!Car.IsPauseMenuOpen() && !bPreviewForceOpen) || Car.IsSettingsOpen()
            || Car.IsCheckeredBannerActive() || Car.IsRaceResultsOpen()) return;

        constexpr int32 BaseDepth = 12;
        constexpr float K = TourHudLayout::DesignToSlate;

        // 1. Full-viewport dark scrim covering the entire 9-anchor viewport (zero SBackgroundBlur).
        const FPanel ScrimP = WithHudAnchor(EHudAnchor::TopLeft);
        const float FullW = FMath::Max(TourHudLayout::DesignRefW, HudLayout.DesignW);
        const float FullH = FMath::Max(TourHudLayout::DesignRefH, HudLayout.DesignH);
        ScrimP.HudBox(0.f, 0.f, FullW, FullH, RGB(0x06080c, 0.62f), BaseDepth);

        // 2. Centered machined charcoal Pause Card aligned to RaceHud V4 (0-2 px architectural aesthetic).
        const FPanel CardP = WithHudAnchor(EHudAnchor::MiddleCenter);
        const float CX = CardDesignX;
        const float CY = CardDesignY;
        const float CW = CardDesignW;
        const float CH = CardDesignH;

        const C CardFill    = RaceHud::Surface;          // #151517 opaque charcoal
        const C HeaderFill  = RaceHud::Header;           // #232326 machined header band
        const C CardBorder  = RaceHud::Rule;             // #414144 1 px structural border
        const C DividerCol  = RaceHud::Rule;

        FScopedClip Clip(CardP, CX, CY, CW, CH);
        CardP.HudBox(CX, CY, CW, CH, CardFill, BaseDepth + 1);
        CardP.HudBox(CX, CY, CW, HeaderDesignH, HeaderFill, BaseDepth + 1);
        CardP.HudBox(CX, CY, CW, 2.f, RaceHud::FocusAmber, BaseDepth + 2);
        CardP.HudRuleH(CX, CY + CH - 1.f, CW, CardBorder, BaseDepth + 2);
        CardP.HudRuleV(CX, CY, CH, CardBorder, BaseDepth + 2);
        CardP.HudRuleV(CX + CW - 1.f, CY, CH, CardBorder, BaseDepth + 2);

        // 3. Header: PAUSED (crisp Bold, zero BoldItalic) + session mode badge + circuit / car / weather subtitle.
        CardP.HudText(CX + 20.f, CY + 48.f, HeaderLabel(), 26.f, RaceHud::Primary, -1, "Bold", false, BaseDepth + 3, 224.f, 18.f);

        const TourMenu::ERaceMode ActiveMode = Car.GetActiveRaceMode();
        const TCHAR* ModeBadge = ModeBadgeLabel(ActiveMode);
        const C ModeBadgeCol = (ActiveMode == TourMenu::ERaceMode::Race) ? RaceHud::FocusAmber : MenuA2::Brass;

        const float BadgeW = 84.f;
        const float BadgeH = 22.f;
        const float BadgeX = CX + CW - 20.f - BadgeW;
        const float BadgeY = CY + 27.f;
        CardP.HudBox(BadgeX, BadgeY, BadgeW, BadgeH, ScaleAlpha(ModeBadgeCol, 0.14f), BaseDepth + 2);
        CardP.HudBox(BadgeX, BadgeY, 2.f, BadgeH, ModeBadgeCol, BaseDepth + 3);
        CardP.HudRuleH(BadgeX, BadgeY, BadgeW, ScaleAlpha(ModeBadgeCol, 0.36f), BaseDepth + 3);
        CardP.HudRuleH(BadgeX, BadgeY + BadgeH - 1.f, BadgeW, ScaleAlpha(ModeBadgeCol, 0.24f), BaseDepth + 3);
        CardP.HudText(BadgeX + BadgeW * 0.5f + 1.f, BadgeY + 15.5f, ModeBadge, 11.f, ModeBadgeCol, 0, "Bold", false, BaseDepth + 3, BadgeW - 10.f, 9.f);

        const ETourWeather ActiveWeather = Car.GetWeatherTelemetry().bValid
            ? Car.GetWeatherTelemetry().SelectedPreset
            : Car.Menu.Weather;
        const FString Subtitle = FormatPauseSubtitleWithWeather(Car.ActiveTrackId(), Car.Vehicle(), ActiveWeather);
        CardP.HudText(CX + 20.f, CY + 71.f, Subtitle, 11.5f, RaceHud::Secondary, -1, "Regular", false, BaseDepth + 3, CW - 40.f, 9.5f);

        // 3b. One-line live race telemetry summary strip (Lap | Position | Best Lap | Damage).
        const ATourDriver* View = Car.GetFocusedCar();
        if (!View) View = &Car;
        FPauseRaceSummaryInput SumIn;
        SumIn.CurrentLap = View->Lap.Count + 1;
        SumIn.TotalLaps = Car.GetActiveLapGoal();
        SumIn.bMultiCar = Car.IsMultiCarSession();
        SumIn.TotalCars = FMath::Max(1, Car.GetStandings().Num());
        SumIn.Rank = SumIn.bMultiCar ? FMath::Max(1, Car.GetCarRank(Car.GetFocusCarIndex())) : 1;
        SumIn.BestLapS = View->Lap.Best;
        const FDamageHudView DmgV = EvaluateDamageHudView(View->Instruments);
        SumIn.bHasDamage = DmgV.bVisible;
        SumIn.bDamageRecovering = DmgV.bRecovering;
        SumIn.bDamageCritical = DmgV.bCritical;
#if WITH_DEV_AUTOMATION_TESTS
        if (bPreviewForceOpen && SumIn.BestLapS <= 0.01)
        {
            SumIn.CurrentLap = 2;
            SumIn.TotalLaps = 3;
            SumIn.bMultiCar = true;
            SumIn.Rank = 2;
            SumIn.TotalCars = 8;
            SumIn.BestLapS = 118.412;
        }
#endif
        const FPauseRaceSummaryView Sum = EvaluatePauseRaceSummary(SumIn);
        const float SumX = CX + 18.f;
        const float SumY = CY + SummaryStripOffsetY;
        const float SumW = CW - 36.f;
        const float SumH = SummaryStripDesignH;
        CardP.HudBox(SumX, SumY, SumW, SumH, RaceHud::Surface, BaseDepth + 2);
        CardP.HudRuleH(SumX, SumY, SumW, RaceHud::Rule, BaseDepth + 3);
        CardP.HudRuleH(SumX, SumY + SumH - 1.f, SumW, RaceHud::Rule, BaseDepth + 3);
        CardP.HudRuleV(SumX, SumY, SumH, RaceHud::Rule, BaseDepth + 3);
        CardP.HudRuleV(SumX + SumW - 1.f, SumY, SumH, RaceHud::Rule, BaseDepth + 3);

        // 4 balanced summary cells inside SumW (360 px): Lap (82) | Rank (64) | Best (136) | Damage (78)
        constexpr float ColW0 = 82.f;
        constexpr float ColW1 = 64.f;
        constexpr float ColW2 = 136.f;
        constexpr float ColW3 = 78.f;
        const float X0 = SumX;
        const float X1 = X0 + ColW0;
        const float X2 = X1 + ColW1;
        const float X3 = X2 + ColW2;
        const float SumBaseY = SumY + 19.5f;

        CardP.HudRuleV(X1, SumY + 5.f, SumH - 10.f, RaceHud::Rule, BaseDepth + 3);
        CardP.HudRuleV(X2, SumY + 5.f, SumH - 10.f, RaceHud::Rule, BaseDepth + 3);
        CardP.HudRuleV(X3, SumY + 5.f, SumH - 10.f, RaceHud::Rule, BaseDepth + 3);

        CardP.HudText(X0 + ColW0 * 0.5f, SumBaseY, Sum.LapText, 11.5f, RaceHud::Primary, 0, "Bold", true, BaseDepth + 4, ColW0 - 8.f, 9.f);
        CardP.HudText(X1 + ColW1 * 0.5f, SumBaseY, Sum.RankText, 11.5f, RaceHud::FocusAmber, 0, "Bold", true, BaseDepth + 4, ColW1 - 8.f, 9.f);
        CardP.HudText(X2 + ColW2 * 0.5f, SumBaseY, Sum.BestLapText, 11.5f, RaceHud::Secondary, 0, "Bold", true, BaseDepth + 4, ColW2 - 8.f, 9.f);
        CardP.HudText(X3 + ColW3 * 0.5f, SumBaseY, Sum.DamageText, 11.5f, Sum.DamageColor, 0, "Bold", false, BaseDepth + 4, ColW3 - 8.f, 9.f);

        CardP.HudRuleH(CX, CY + HeaderDesignH, CW, DividerCol, BaseDepth + 2);

        // 4. Five vertical action rows: RESUME, RESTART RACE (with inline confirm), SETTINGS, RETURN TO MENU, EXIT GAME.
        const FState& PauseState = Car.GetPauseMenuState();
        const int32 ActiveIdx = bPreviewForceConfirm ? int32(EOption::Restart) : PauseState.SelectedIndex;
        const bool bRestartConfirm = bPreviewForceConfirm || PauseState.bRestartConfirmPending;
        const ETourInputDevice InputDev = TourInput::GetActiveDevice();
        const bool bPad = (InputDev == ETourInputDevice::Gamepad);

        for (int32 I = 0; I < OptionCount; ++I)
        {
            const EOption Opt = EOption(I);
            const FTourHudRect Row = ComputeRowRectDesign(I);
            const bool bSelected = (I == ActiveIdx);
            const bool bExitRow = (Opt == EOption::ExitGame);
            const bool bRestartConfirmRow = (Opt == EOption::Restart) && bRestartConfirm;

            C RowFill = RGB(0xffffff, 0.024f);
            C RowBorder = ScaleAlpha(RaceHud::Rule, 0.65f);
            C LeftBarCol = RaceHud::FocusAmber;
            if (bRestartConfirmRow)
            {
                RowFill = ScaleAlpha(MenuA2::Crimson, 0.22f);
                RowBorder = ScaleAlpha(MenuA2::CrimsonHi, 0.72f);
                LeftBarCol = MenuA2::CrimsonHi;
            }
            else if (bSelected)
            {
                RowFill = bExitRow ? ScaleAlpha(MenuA2::Crimson, 0.16f) : ScaleAlpha(RaceHud::FocusAmber, 0.13f);
                RowBorder = bExitRow ? ScaleAlpha(MenuA2::CrimsonHi, 0.52f) : ScaleAlpha(RaceHud::FocusAmber, 0.48f);
                LeftBarCol = bExitRow ? MenuA2::CrimsonHi : RaceHud::FocusAmber;
            }

            CardP.HudBox(Row.X, Row.Y, Row.W, Row.H, RowFill, BaseDepth + 2);
            CardP.HudRuleH(Row.X, Row.Y, Row.W, RowBorder, BaseDepth + 3);
            CardP.HudRuleH(Row.X, Row.Y + Row.H - 1.f, Row.W, RowBorder, BaseDepth + 3);
            CardP.HudRuleV(Row.X + Row.W - 1.f, Row.Y, Row.H, RowBorder, BaseDepth + 3);

            if (bSelected || bRestartConfirmRow)
            {
                CardP.HudBox(Row.X, Row.Y, 3.f, Row.H, LeftBarCol, BaseDepth + 4);
            }
            else
            {
                CardP.HudRuleV(Row.X, Row.Y, Row.H, RowBorder, BaseDepth + 3);
            }

            const C LabelCol = bRestartConfirmRow
                ? RaceHud::Primary
                : bSelected
                    ? (bExitRow ? MenuA2::QuitHover : RaceHud::Primary)
                    : (bExitRow ? ScaleAlpha(RaceHud::Secondary, 0.88f) : ScaleAlpha(RaceHud::Primary, 0.84f));

            const TCHAR* RowText = bRestartConfirmRow ? RestartConfirmLabel() : OptionLabel(Opt);
            const float LabelMaxW = bRestartConfirmRow
                ? (Row.W - 134.f)
                : (Row.W - (bPad ? 68.f : 94.f));
            CardP.HudText(Row.X + 20.f, Row.Y + 32.f, RowText, 15.f, LabelCol, -1, "Bold", false, BaseDepth + 4, LabelMaxW, 11.5f);

            if (bRestartConfirmRow)
            {
                // Inline confirmation pill on the right side of the Restart row.
                const float PillW = 94.f;
                const float PillH = 26.f;
                const float PillX = Row.X + Row.W - 14.f - PillW;
                const float PillY = Row.Y + (Row.H - PillH) * 0.5f;
                CardP.HudBox(PillX, PillY, PillW, PillH, MenuA2::Crimson, BaseDepth + 4);
                CardP.HudText(PillX + PillW * 0.5f, PillY + 17.5f, RestartConfirmActionHint(),
                    11.f, RaceHud::Primary, 0, "Bold", false, BaseDepth + 5, PillW - 8.f, 9.f);
            }
            else if (bSelected)
            {
                const float GlyphX = (Row.X + Row.W - (bPad ? 26.f : 36.f)) * K;
                const float GlyphY = (Row.Y + Row.H * 0.5f) * K;
                TourInput::DrawGlyphSlate(
                    CardP,
                    bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter,
                    GlyphX,
                    GlyphY,
                    bPad ? 0.88f : 0.82f,
                    false,
                    !bPad && !bExitRow,
                    BaseDepth + 4);
            }
        }

        // 5. Footer graphic glyph legend bar (zero mixed ESC / B strings).
        const float FootY = CY + FooterDividerOffsetY;
        CardP.HudRuleH(CX, FootY, CW, DividerCol, BaseDepth + 2);
        CardP.HudBox(CX, FootY + 1.f, CW, FooterDesignH - 1.f, RaceHud::Header, BaseDepth + 2);
        const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildPauseFooterItems(InputDev);
        TourInput::DrawPromptStripSlate(
            CardP,
            FooterItems,
            (CX + 14.f) * K,
            (FootY + FooterDesignH * 0.5f) * K,
            (CW - 28.f) * K,
            RaceHud::Secondary,
            9.5f,
            0.78f,
            18.f,
            true,
            false,
            BaseDepth + 3);
    }
}

bool ATourDisplay::HandlePauseMenuHitBox(FName BoxName)
{
    ATourDriver* Car = Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Car->IsPauseMenuOpen() || Car->IsSettingsOpen()
        || Car->IsCheckeredBannerActive() || Car->IsRaceResultsOpen()) return false;
    TourPauseMenu::EOption Opt = TourPauseMenu::EOption::Resume;
    if (!TourPauseMenu::ParseOptionHitBoxName(BoxName, Opt)) return false;
    return Car->HandlePauseMenuOptionClick(Opt);
}

bool ATourDisplay::HandlePauseMenuClick(ATourDriver& Car, APlayerController* PC)
{
    if (!PC || !Car.IsPauseMenuOpen() || Car.IsSettingsOpen()
        || Car.IsCheckeredBannerActive() || Car.IsRaceResultsOpen()) return false;
    float X = 0.f, Y = 0.f;
    int32 W = 0, H = 0;
    PC->GetViewportSize(W, H);
    if (!PC->GetMousePosition(X, Y) || W <= 0 || H <= 0) return false;
    const TourUI::FHudViewportLayout HudLayout = TourUI::ResolveHudViewportLayout(float(W), float(H));
    if (HudLayout.SlateToPixelScale <= 0.f) return false;
    const float SlateX = X / HudLayout.SlateToPixelScale - HudLayout.ExtraSlateW * 0.5f;
    const float SlateY = Y / HudLayout.SlateToPixelScale - HudLayout.ExtraSlateH * 0.5f;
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
    if (bParticipantCar || bMenu || PauseMenu.bOpen || SettingsMenu.bOpen
        || IsCheckeredBannerActive() || IsRaceResultsOpen()) return;
    PauseMenu.Open(GFrameCounter);
    PauseGamepadNav.Reset();
    ResetTrackRecoveryPrompt();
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
    PauseMenu.CancelRestartConfirm();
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
    if (Option != EOption::Restart)
    {
        PauseMenu.CancelRestartConfirm();
    }
    switch (Option)
    {
        case EOption::Resume:       ClosePauseMenu(); break;
        case EOption::Restart:
            if (!PauseMenu.bRestartConfirmPending)
            {
                PauseMenu.SetSelection(int32(EOption::Restart));
                PauseMenu.bRestartConfirmPending = true;
                UE_LOG(LogTemp, Display, TEXT("TOUR pause menu restart confirm armed"));
            }
            else
            {
                PauseMenu.CancelRestartConfirm();
                PauseMenuRestartRace();
            }
            break;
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
    TourInput::SamplePlayerController(PC);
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
        if (PauseMenu.bRestartConfirmPending)
        {
            PauseMenu.CancelRestartConfirm();
            return;
        }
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
