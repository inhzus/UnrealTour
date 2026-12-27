#include "TourSlateAIGrid.h"
#include "../Menu/TourMenuSafeFrame.h"
#include "TourDisplayInternal.h"
#include "../TourMode.h"
#include "../TourRaceSession.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Vehicle/TourVehicleRegistry.h"

namespace TourAIGrid
{
namespace
{
    uint64 GLastClickFrame = 0;
    FVector2D GLastPointerSlate = FVector2D::ZeroVector;
    bool GHasPointerSample = false;

    bool RectContains(const FTourHudRect& R, float X, float Y)
    {
        return R.bVisible && X >= R.X && X < R.X + R.W && Y >= R.Y && Y < R.Y + R.H;
    }

    FTourHudRect ToSlate(const FTourHudRect& D)
    {
        if (!D.bVisible) return {};
        constexpr float K = TourHudLayout::DesignToSlate;
        return FTourHudRect{D.X * K, D.Y * K, D.W * K, D.H * K, true};
    }

    FString VehicleSlotLabel(const TourVehicleRegistry::FVehicleEntry& Spec)
    {
        if (Spec.DisplayName && *Spec.DisplayName)
        {
            FString Name(Spec.DisplayName);
            // Keep authentic Huracan diacritic matching Showroom HeroTitle.
            Name.ReplaceInline(TEXT("Huracan"), TEXT("Hurac\u00E1n"));
            return Name;
        }
        if (Spec.HeroTitle && *Spec.HeroTitle) return FString(Spec.HeroTitle);
        return FString(Spec.Id);
    }

    FString VehicleChipLabel(const TourVehicleRegistry::FVehicleEntry& Spec)
    {
        if (Spec.HeroTitle && *Spec.HeroTitle)
            return FString(Spec.HeroTitle);
        if (Spec.HudModelLabel && *Spec.HudModelLabel)
            return FString(Spec.HudModelLabel);
        if (Spec.DisplayName && *Spec.DisplayName)
            return FString(Spec.DisplayName);
        return FString(Spec.Id);
    }

    bool ExecuteHitDeduped(ATourDriver& Car, const FAIGridHit& Hit)
    {
        if (!Car.IsAILineupOpen()) return false;
        if (GLastClickFrame > 0 && GFrameCounter <= GLastClickFrame + 1) return true;
        GLastClickFrame = GFrameCounter;

        const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
        const int32 ActiveAi = TourMenu::EffectiveAICount(Car.Menu);

        switch (Hit.Kind)
        {
            case EHitKind::OutsideScrim:
                Car.CloseAILineupOverlay();
                return true;

            case EHitKind::PoolChip:
                if (AllVeh.IsValidIndex(Hit.Index))
                {
                    Car.AILineupOverlay.Zone = EZone::PoolChips;
                    Car.AILineupOverlay.PoolIndex = Hit.Index;
                    if (TourMenu::ToggleAIVehiclePool(Car.Menu, AllVeh[Hit.Index].Model))
                    {
                        Car.NotifyAILineupChanged();
                    }
                    return true;
                }
                return false;

            case EHitKind::ActionButton:
                if (Hit.Index >= 0 && Hit.Index < ActionCount)
                {
                    Car.AILineupOverlay.Zone = EZone::Actions;
                    Car.AILineupOverlay.ActionIndex = Hit.Index;
                    const EAction Act = EAction(Hit.Index);
                    if (Act == EAction::RandomFill)
                    {
                        TourMenu::AutoFillAIVehiclesFromPool(Car.Menu, true);
                        Car.NotifyAILineupChanged();
                    }
                    else if (Act == EAction::ResetDefault)
                    {
                        TourMenu::ResetAILineupToDefault(Car.Menu);
                        Car.NotifyAILineupChanged();
                    }
                    else if (Act == EAction::Done)
                    {
                        Car.CloseAILineupOverlay();
                    }
                    return true;
                }
                return false;

            case EHitKind::SlotPrev:
                if (Hit.Index >= 0 && Hit.Index < ActiveAi)
                {
                    Car.AILineupOverlay.Zone = EZone::Slots;
                    Car.AILineupOverlay.SlotIndex = Hit.Index;
                    TourMenu::StepAIVehicleSlot(Car.Menu, Hit.Index, -1);
                    Car.NotifyAILineupChanged();
                    return true;
                }
                return false;

            case EHitKind::SlotCenter:
            case EHitKind::SlotNext:
                if (Hit.Index >= 0 && Hit.Index < ActiveAi)
                {
                    Car.AILineupOverlay.Zone = EZone::Slots;
                    Car.AILineupOverlay.SlotIndex = Hit.Index;
                    TourMenu::StepAIVehicleSlot(Car.Menu, Hit.Index, 1);
                    Car.NotifyAILineupChanged();
                    return true;
                }
                return false;

            default:
                return false;
        }
    }
}

void FOverlayState::Open(int32 VehicleCount, int32 ActiveAICount)
{
    bOpen = true;
    Zone = EZone::PoolChips;
    PoolIndex = 0;
    ActionIndex = 0;
    SlotIndex = 0;
    Clamp(VehicleCount, ActiveAICount);
}

void FOverlayState::Close()
{
    bOpen = false;
}

void FOverlayState::Clamp(int32 VehicleCount, int32 ActiveAICount)
{
    const int32 SafeVeh = FMath::Max(1, VehicleCount);
    const int32 SafeAi = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
    PoolIndex = TourMenu::WrapIndex(PoolIndex, SafeVeh);
    ActionIndex = TourMenu::WrapIndex(ActionIndex, ActionCount);
    SlotIndex = FMath::Clamp(SlotIndex, 0, SafeAi - 1);
}

void FOverlayState::MoveVertical(int32 Delta, int32 VehicleCount, int32 ActiveAICount)
{
    if (Delta == 0) return;
    const int32 SafeAi = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
    Clamp(VehicleCount, SafeAi);

    if (Delta > 0)
    {
        if (Zone == EZone::PoolChips)
        {
            Zone = EZone::Actions;
        }
        else if (Zone == EZone::Actions)
        {
            Zone = EZone::Slots;
            SlotIndex = 0;
        }
        else
        {
            if (SlotIndex + 1 < SafeAi)
                ++SlotIndex;
            else
                Zone = EZone::PoolChips;
        }
    }
    else
    {
        if (Zone == EZone::PoolChips)
        {
            Zone = EZone::Slots;
            SlotIndex = SafeAi - 1;
        }
        else if (Zone == EZone::Actions)
        {
            Zone = EZone::PoolChips;
        }
        else
        {
            if (SlotIndex > 0)
                --SlotIndex;
            else
                Zone = EZone::Actions;
        }
    }
}

bool FOverlayState::MoveHorizontal(int32 Delta, TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount)
{
    if (Delta == 0) return false;
    const int32 SafeVeh = FMath::Max(1, VehicleCount);
    const int32 SafeAi = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
    Clamp(SafeVeh, SafeAi);

    if (Zone == EZone::PoolChips)
    {
        PoolIndex = TourMenu::WrapIndex(PoolIndex + (Delta > 0 ? 1 : -1), SafeVeh);
        return false;
    }
    if (Zone == EZone::Actions)
    {
        ActionIndex = TourMenu::WrapIndex(ActionIndex + (Delta > 0 ? 1 : -1), ActionCount);
        return false;
    }
    TourMenu::StepAIVehicleSlot(Menu, SlotIndex, Delta > 0 ? 1 : -1);
    return true;
}

void FOverlayState::Activate(TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount, bool& bOutChanged, bool& bOutClose)
{
    bOutChanged = false;
    bOutClose = false;
    const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
    const int32 SafeVeh = FMath::Max(1, VehicleCount);
    const int32 SafeAi = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
    Clamp(SafeVeh, SafeAi);

    if (Zone == EZone::PoolChips)
    {
        if (AllVeh.IsValidIndex(PoolIndex))
        {
            bOutChanged = TourMenu::ToggleAIVehiclePool(Menu, AllVeh[PoolIndex].Model);
        }
        return;
    }
    if (Zone == EZone::Actions)
    {
        const EAction Act = EAction(ActionIndex);
        if (Act == EAction::RandomFill)
        {
            TourMenu::AutoFillAIVehiclesFromPool(Menu, true);
            bOutChanged = true;
        }
        else if (Act == EAction::ResetDefault)
        {
            TourMenu::ResetAILineupToDefault(Menu);
            bOutChanged = true;
        }
        else if (Act == EAction::Done)
        {
            bOutClose = true;
        }
        return;
    }
    TourMenu::StepAIVehicleSlot(Menu, SlotIndex, 1);
    bOutChanged = true;
}

FTourHudRect ComputeCardRectDesign()
{
    return FTourHudRect{CardDesignX, CardDesignY, CardDesignW, CardDesignH, true};
}

FTourHudRect ComputeCardRectSlate()
{
    return ToSlate(ComputeCardRectDesign());
}

FTourHudRect ComputePoolChipRectDesign(int32 Index, int32 VehicleCount)
{
    if (VehicleCount <= 0 || Index < 0 || Index >= VehicleCount) return {};
    constexpr float GapX = 12.f;
    if (VehicleCount <= 3)
    {
        const float ChipW = FMath::FloorToFloat((ContentDesignW - GapX * float(VehicleCount - 1)) / float(VehicleCount));
        const float X = ContentDesignX + float(Index) * (ChipW + GapX);
        return FTourHudRect{X, PoolChipsDesignY, ChipW, PoolChipsDesignH, true};
    }

    const int32 Cols = FMath::DivideAndRoundUp(VehicleCount, 2);
    const int32 Row = Index / Cols;
    const int32 Col = Index % Cols;
    const float ChipW = FMath::FloorToFloat((ContentDesignW - GapX * float(Cols - 1)) / float(Cols));
    const float X = ContentDesignX + float(Col) * (ChipW + GapX);
    const float Y = PoolChipsDesignY + float(Row) * (PoolChipsMultiRowH + PoolChipsRowGapY);
    return FTourHudRect{X, Y, ChipW, PoolChipsMultiRowH, true};
}

FTourHudRect ComputePoolChipRectSlate(int32 Index, int32 VehicleCount)
{
    return ToSlate(ComputePoolChipRectDesign(Index, VehicleCount));
}

FTourHudRect ComputeActionButtonRectDesign(EAction Action)
{
    switch (Action)
    {
        case EAction::RandomFill:
            return FTourHudRect{ContentDesignX, ActionsDesignY, 310.f, ActionsDesignH, true};
        case EAction::ResetDefault:
            return FTourHudRect{ContentDesignX + 326.f, ActionsDesignY, 232.f, ActionsDesignH, true};
        case EAction::Done:
            return FTourHudRect{ContentDesignX + ContentDesignW - 166.f, ActionsDesignY, 166.f, ActionsDesignH, true};
        default:
            return {};
    }
}

FTourHudRect ComputeActionButtonRectSlate(EAction Action)
{
    return ToSlate(ComputeActionButtonRectDesign(Action));
}

FTourHudRect ComputeSlotRowRectDesign(int32 SlotIndex)
{
    if (SlotIndex < 0 || SlotIndex >= TourMenu::MaxGridCars) return {};
    return FTourHudRect{
        ContentDesignX,
        SlotsListDesignY + float(SlotIndex) * SlotRowPitch,
        ContentDesignW,
        SlotRowDesignH,
        true
    };
}

FTourHudRect ComputeSlotPrevRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperPrevDesignX, Row.Y + 7.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotCenterRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperCenterDesignX, Row.Y + 7.f, StepperCenterDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotNextRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperNextDesignX, Row.Y + 7.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPrevRectSlate(int32 SlotIndex)
{
    return ToSlate(ComputeSlotPrevRectDesign(SlotIndex));
}

FTourHudRect ComputeSlotCenterRectSlate(int32 SlotIndex)
{
    return ToSlate(ComputeSlotCenterRectDesign(SlotIndex));
}

FTourHudRect ComputeSlotNextRectSlate(int32 SlotIndex)
{
    return ToSlate(ComputeSlotNextRectDesign(SlotIndex));
}

FTourHudRect ComputeTriggerChipRectSlate(TourMenu::EPage Page)
{
    if (Page == TourMenu::EPage::Home)
    {
        return FTourHudRect{816.f, 691.f, 224.f, 32.f, true};
    }
    if (Page == TourMenu::EPage::Track)
    {
        return FTourHudRect{
            TourMenuSafeFrame::AiTriggerChip.X,
            TourMenuSafeFrame::AiTriggerChip.Y,
            TourMenuSafeFrame::AiTriggerChip.W,
            TourMenuSafeFrame::AiTriggerChip.H,
            true};
    }
    return {};
}

FAIGridHit HitTestSlate(float SlateX, float SlateY, int32 VehicleCount, int32 ActiveAICount)
{
    FAIGridHit Out;
    const FTourHudRect Card = ComputeCardRectSlate();
    if (!RectContains(Card, SlateX, SlateY))
    {
        Out.Kind = EHitKind::OutsideScrim;
        return Out;
    }

    for (int32 I = 0; I < VehicleCount; ++I)
    {
        if (RectContains(ComputePoolChipRectSlate(I, VehicleCount), SlateX, SlateY))
        {
            Out.Kind = EHitKind::PoolChip;
            Out.Index = I;
            return Out;
        }
    }

    for (int32 I = 0; I < ActionCount; ++I)
    {
        if (RectContains(ComputeActionButtonRectSlate(EAction(I)), SlateX, SlateY))
        {
            Out.Kind = EHitKind::ActionButton;
            Out.Index = I;
            return Out;
        }
    }

    const int32 ClampedAi = FMath::Clamp(ActiveAICount, 0, TourMenu::MaxGridCars);
    for (int32 I = 0; I < ClampedAi; ++I)
    {
        if (RectContains(ComputeSlotPrevRectSlate(I), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotPrev;
            Out.Index = I;
            return Out;
        }
        if (RectContains(ComputeSlotNextRectSlate(I), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotNext;
            Out.Index = I;
            return Out;
        }
        if (RectContains(ComputeSlotCenterRectSlate(I), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotCenter;
            Out.Index = I;
            return Out;
        }
    }

    return Out;
}

FName TriggerHitBoxName()
{
    static const FName Name(TEXT("OpenAILineup"));
    return Name;
}

FName PoolChipHitBoxName(int32 Index)
{
    return FName(*FString::Printf(TEXT("AILineupPool%d"), Index));
}

FName ActionHitBoxName(EAction Action)
{
    static const FName Names[ActionCount] = {
        FName(TEXT("AILineupRandomFill")),
        FName(TEXT("AILineupResetDefault")),
        FName(TEXT("AILineupDone"))
    };
    return Names[FMath::Clamp(int32(Action), 0, ActionCount - 1)];
}

FName SlotPrevHitBoxName(int32 SlotIndex)
{
    return FName(*FString::Printf(TEXT("AILineupSlotPrev%d"), SlotIndex));
}

FName SlotCenterHitBoxName(int32 SlotIndex)
{
    return FName(*FString::Printf(TEXT("AILineupSlotCenter%d"), SlotIndex));
}

FName SlotNextHitBoxName(int32 SlotIndex)
{
    return FName(*FString::Printf(TEXT("AILineupSlotNext%d"), SlotIndex));
}

bool ParseHitBoxName(FName BoxName, FAIGridHit& OutHit)
{
    OutHit = {};
    for (int32 I = 0; I < ActionCount; ++I)
    {
        if (BoxName == ActionHitBoxName(EAction(I)))
        {
            OutHit.Kind = EHitKind::ActionButton;
            OutHit.Index = I;
            return true;
        }
    }
    const FString Str = BoxName.ToString();
    if (Str.StartsWith(TEXT("AILineupPool")))
    {
        const FString Suffix = Str.Mid(12);
        if (!Suffix.IsEmpty() && Suffix.IsNumeric())
        {
            OutHit.Kind = EHitKind::PoolChip;
            OutHit.Index = FCString::Atoi(*Suffix);
            return true;
        }
    }
    else if (Str.StartsWith(TEXT("AILineupSlotPrev")))
    {
        const FString Suffix = Str.Mid(16);
        if (!Suffix.IsEmpty() && Suffix.IsNumeric())
        {
            OutHit.Kind = EHitKind::SlotPrev;
            OutHit.Index = FCString::Atoi(*Suffix);
            return true;
        }
    }
    else if (Str.StartsWith(TEXT("AILineupSlotCenter")))
    {
        const FString Suffix = Str.Mid(18);
        if (!Suffix.IsEmpty() && Suffix.IsNumeric())
        {
            OutHit.Kind = EHitKind::SlotCenter;
            OutHit.Index = FCString::Atoi(*Suffix);
            return true;
        }
    }
    else if (Str.StartsWith(TEXT("AILineupSlotNext")))
    {
        const FString Suffix = Str.Mid(16);
        if (!Suffix.IsEmpty() && Suffix.IsNumeric())
        {
            OutHit.Kind = EHitKind::SlotNext;
            OutHit.Index = FCString::Atoi(*Suffix);
            return true;
        }
    }
    return false;
}

const TCHAR* TriggerActionLabel()
{
    return TourLoc::Pick(TEXT("AI CARS"), TEXT("AI \u9635\u5BB9"));
}

const TCHAR* ModalTitleLabel()
{
    return TourLoc::Pick(TEXT("AI OPPONENT LINEUP"), TEXT("\u81EA\u5B9A\u4E49 AI \u9635\u5BB9"));
}

const TCHAR* ModalSubtitleLabel()
{
    return TourLoc::Pick(
        TEXT("Select vehicle models for one-click balanced auto-fill, or customize each AI slot"),
        TEXT("\u52FE\u9009\u8F66\u578B\u6C60\u4E00\u952E\u5747\u8861\u968F\u673A\u586B\u5145\uFF0C\u6216\u9010\u8F66\u81EA\u5B9A\u4E49 AI \u5BF9\u624B\u8F66\u8F86"));
}

const TCHAR* PoolSectionHeaderLabel()
{
    return TourLoc::Pick(
        TEXT("QUICK FILL  \u00B7  SELECT MODELS"),
        TEXT("\u5FEB\u901F\u968F\u673A\u586B\u5145  \u00B7  \u52FE\u9009\u8F66\u578B\u6C60"));
}

const TCHAR* PoolSectionHintLabel()
{
    return TourLoc::Pick(
        TEXT("Toggle any model to auto-fill instantly"),
        TEXT("\u5207\u6362\u4EFB\u610F\u8F66\u578B\u5373\u523B\u5747\u8861\u968F\u673A\u586B\u5145"));
}

const TCHAR* SlotsSectionHeaderLabel()
{
    return TourLoc::Pick(TEXT("PER-SLOT LINEUP"), TEXT("\u9010\u8F66\u81EA\u5B9A\u4E49"));
}

const TCHAR* SlotsSectionHintLabel()
{
    return TourLoc::Pick(
        TEXT("Step < / > to override any individual AI car"),
        TEXT("\u4F7F\u7528 < / > \u5355\u72EC\u8C03\u6574\u6BCF\u4F4D AI \u8F66\u624B\u7684\u8F66\u578B"));
}

const TCHAR* ActionButtonLabel(EAction Action)
{
    switch (Action)
    {
        case EAction::RandomFill:   return TourLoc::Pick(TEXT("RANDOM FILL"), TEXT("\u968F\u673A\u91CD\u586B"));
        case EAction::ResetDefault: return TourLoc::Pick(TEXT("DEFAULT"), TEXT("\u6062\u590D\u9ED8\u8BA4"));
        case EAction::Done:         return TourLoc::Pick(TEXT("DONE"), TEXT("\u5B8C\u6210"));
        default:                    return TEXT("");
    }
}

FString FormatActiveAICountPill(int32 ActiveAICount)
{
    const int32 N = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
    return FString::Printf(TEXT("%d AI"), N);
}

FString FormatPoolCountCaption(int32 CheckedCount, int32 TotalCount, bool bCustom)
{
    const int32 SafeChecked = FMath::Max(1, CheckedCount);
    const int32 SafeTotal = FMath::Max(1, TotalCount);
    if (!bCustom)
    {
        return TourLoc::Pick(TEXT("SMART DEFAULT GRID"), TEXT("\u667A\u80FD\u9ED8\u8BA4\u9635\u5BB9"));
    }
    return TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u5DF2\u9009 %d / %d \u8F66\u578B"), SafeChecked, SafeTotal)
        : FString::Printf(TEXT("POOL: %d / %d MODELS"), SafeChecked, SafeTotal);
}

void DrawTriggerChip(const TourUI::FPanel& Panel, const ATourDriver& Car)
{
    using namespace TourUI;
    const int32 ActiveAi = TourMenu::EffectiveAICount(Car.Menu);
    if (ActiveAi <= 0) return;

    const FTourHudRect R = ComputeTriggerChipRectSlate(Car.MenuPage);
    if (!R.bVisible) return;

    const bool bFocused = (Car.Menu.Focus == int32(TourMenu::EFocus::AILineup));
    const bool bCustom = Car.Menu.bUseCustomAILineup;
    const bool bPad = TourInput::IsGamepad();
    const FString Summary = TourMenu::FormatAILineupSummary(Car.Menu);

    const C Fill = bFocused
        ? RGB(0x162412, 0.94f)
        : (bCustom ? RGB(0x0b1720, 0.92f) : RGB(0x080f19, 0.88f));
    const C Border = bFocused
        ? Lime
        : (bCustom ? ScaleAlpha(Lime, 0.52f) : Edge);

    Panel.GlassBox(R.X, R.Y, R.W, R.H, Fill, 10, Border, 2);

    const float MidY = R.Y + R.H * 0.5f;
    const ETourGlyph Glyph = bPad ? ETourGlyph::PadX : ETourGlyph::KeyG;
    TourInput::DrawGlyphSlate(Panel, Glyph, R.X + 18.f, MidY, 0.80f, false, bFocused, 3);

    const FPanel ChipTextPanel{Panel.Geo, Panel.List, Panel.Z + 2};
    ChipTextPanel.Text(R.X + 36.f, MidY, TriggerActionLabel(), 10, bFocused ? Lime : Paper, 72.f, false, "Bold");

    // Compact right-aligned summary badge pill inside chip (AUTO / HUR · 992 / ALL 3 / CUSTOM).
    const float BadgeW = 94.f;
    const float BadgeH = 22.f;
    const float BadgeX = R.X + R.W - BadgeW - 6.f;
    const float BadgeY = R.Y + (R.H - BadgeH) * 0.5f;
    const C BadgeFill = bCustom ? ScaleAlpha(Lime, 0.16f) : RGB(0xffffff, 0.07f);
    const C BadgeBorder = bCustom ? ScaleAlpha(Lime, 0.55f) : RGB(0xffffff, 0.14f);
    Panel.StrokeBoxF(BadgeX, BadgeY, BadgeW, BadgeH, BadgeFill, 6.f, BadgeBorder, 1.f, 3);
    const FPanel BadgePanel{Panel.Geo, Panel.List, Panel.Z + 3};
    BadgePanel.Text(BadgeX + BadgeW * 0.5f, MidY, Summary, 10, bCustom ? Lime : Mist, BadgeW - 8.f, true, "Bold");
}

void DrawOverlay(const TourUI::FPanel& P, const ATourDriver& Car)
{
    if (!Car.IsAILineupOpen() || Car.IsSettingsOpen()) return;
    using namespace TourUI;

    constexpr int32 BaseDepth = 12;
    constexpr float K = TourHudLayout::DesignToSlate;
    const bool bZh = TourLoc::IsChinese();
    const ETourInputDevice InputDev = TourInput::GetActiveDevice();
    const bool bPad = (InputDev == ETourInputDevice::Gamepad);

    const TourMenu::FMenuState& M = Car.Menu;
    const FOverlayState& St = Car.AILineupOverlay;
    const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
    const int32 VehCount = AllVeh.Num();
    const int32 ActiveAi = FMath::Clamp(TourMenu::EffectiveAICount(M), 1, TourMenu::MaxGridCars);
    const uint32 EffectiveMask = TourMenu::EffectiveAIVehiclePoolMask(M);
    const int32 CheckedCount = TourMenu::CountAIVehiclePoolModels(EffectiveMask);

    // 1. Full-screen dark scrim (rgba(6, 9, 13, 0.64)) — ZERO SBackgroundBlur!
    P.HudBox(0.f, 0.f, TourHudLayout::DesignRefW, TourHudLayout::DesignRefH, RGB(0x06090d, 0.64f), BaseDepth);

    // 2. Centered dark-glass modal card (rgba(8, 14, 22, 0.95)) + 1 px hairline frame.
    const float CX = CardDesignX;
    const float CY = CardDesignY;
    const float CW = CardDesignW;
    const float CH = CardDesignH;

    const C CardFill    = RGB(0x080e16, 0.95f);
    const C CardTopEdge = RGB(0xffffff, 0.24f);
    const C CardBorder  = RGB(0xffffff, 0.13f);
    const C DividerCol  = RGB(0xffffff, 0.11f);
    const C RowDivCol   = RGB(0xffffff, 0.06f);

    FPanel::FScopedClip Clip(P, CX, CY, CW, CH);
    P.HudBox(CX, CY, CW, CH, CardFill, BaseDepth + 1);
    P.HudRuleH(CX, CY, CW, CardTopEdge, BaseDepth + 2);
    P.HudRuleH(CX, CY + CH - 1.f, CW, CardBorder, BaseDepth + 2);
    P.HudRuleV(CX, CY, CH, CardBorder, BaseDepth + 2);
    P.HudRuleV(CX + CW - 1.f, CY, CH, CardBorder, BaseDepth + 2);

    // 3. Header Band (Y = 124..216, H = 92 px).
    P.HudBox(ContentDesignX, CY + 20.f, 40.f, 3.f, HudFocus, BaseDepth + 2);
    P.HudText(ContentDesignX, CY + 58.f, ModalTitleLabel(), 28.f, HudPaper, -1,
        bZh ? "Bold" : "BoldItalic", false, BaseDepth + 3, 620.f, 20.f);
    P.HudText(ContentDesignX, CY + 81.f, ModalSubtitleLabel(), 12.5f, HudSecondary, -1,
        "Regular", false, BaseDepth + 3, 700.f, 10.f);

    // Right-aligned active count pill ("7 AI" / "8 AI") + summary badge ("AUTO" / "HUR · 992" / "CUSTOM").
    const float RightEdgeX = ContentDesignX + ContentDesignW; // 1472
    const float CountPillW = 92.f;
    const float PillH = 32.f;
    const float PillY = CY + 28.f;
    const float CountPillX = RightEdgeX - CountPillW; // 1380
    P.HudBox(CountPillX, PillY, CountPillW, PillH, ScaleAlpha(HudFocus, 0.16f), BaseDepth + 2);
    P.HudRuleH(CountPillX, PillY, CountPillW, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudRuleH(CountPillX, PillY + PillH - 1.f, CountPillW, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudRuleV(CountPillX, PillY, PillH, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudRuleV(CountPillX + CountPillW - 1.f, PillY, PillH, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudText(CountPillX + CountPillW * 0.5f, PillY + 21.f, FormatActiveAICountPill(ActiveAi), 14.f, HudFocus,
        0, "Bold", true, BaseDepth + 4, CountPillW - 10.f, 10.f);

    const float SumPillW = 148.f;
    const float SumPillX = CountPillX - 10.f - SumPillW; // 1222
    const C SumFill = M.bUseCustomAILineup ? RGB(0xffffff, 0.08f) : RGB(0xffffff, 0.04f);
    const C SumBorder = M.bUseCustomAILineup ? RGB(0xffffff, 0.24f) : RGB(0xffffff, 0.12f);
    P.HudBox(SumPillX, PillY, SumPillW, PillH, SumFill, BaseDepth + 2);
    P.HudRuleH(SumPillX, PillY, SumPillW, SumBorder, BaseDepth + 3);
    P.HudRuleH(SumPillX, PillY + PillH - 1.f, SumPillW, SumBorder, BaseDepth + 3);
    P.HudRuleV(SumPillX, PillY, PillH, SumBorder, BaseDepth + 3);
    P.HudRuleV(SumPillX + SumPillW - 1.f, PillY, PillH, SumBorder, BaseDepth + 3);
    P.HudText(SumPillX + SumPillW * 0.5f, PillY + 21.f, TourMenu::FormatAILineupSummary(M), 12.5f,
        M.bUseCustomAILineup ? HudPaper : HudSecondary, 0, "Bold", false, BaseDepth + 4, SumPillW - 12.f, 9.5f);

    P.HudRuleH(CX, PoolSecDesignY, CW, DividerCol, BaseDepth + 2);

    // 4. Section 1 — Quick Pool Auto-Fill (Y = 216..374).
    P.HudText(ContentDesignX, PoolSecDesignY + 23.f, PoolSectionHeaderLabel(), 12.f, HudFocus, -1,
        "Bold", false, BaseDepth + 3, 520.f, 10.f);
    P.HudText(RightEdgeX, PoolSecDesignY + 23.f, PoolSectionHintLabel(), 11.5f, HudSecondary, +1,
        "Regular", false, BaseDepth + 3, 460.f, 9.5f);

    // Dynamic vehicle pool chips generated 100% from TourVehicleRegistry::All().
    for (int32 I = 0; I < VehCount; ++I)
    {
        const TourVehicleRegistry::FVehicleEntry& Spec = AllVeh[I];
        const FTourHudRect CR = ComputePoolChipRectDesign(I, VehCount);
        if (!CR.bVisible) continue;

        const bool bChecked = ((EffectiveMask & (1u << I)) != 0u);
        const bool bFocused = (St.Zone == EZone::PoolChips && St.PoolIndex == I);
        const C BrandCol = Spec.HudAccentColor;

        const C ChipFill = bFocused
            ? ScaleAlpha(HudFocus, 0.14f)
            : (bChecked ? RGB(0xffffff, 0.075f) : RGB(0xffffff, 0.025f));
        const C ChipBorder = bFocused
            ? HudFocus
            : (bChecked ? ScaleAlpha(HudFocus, 0.50f) : RGB(0xffffff, 0.12f));

        P.BoxF(CR.X * K, CR.Y * K, CR.W * K, CR.H * K, ChipFill, 8.f, BaseDepth + 2);
        P.StrokeBoxF(CR.X * K, CR.Y * K, CR.W * K, CR.H * K, ChipFill, 8.f, ChipBorder, bFocused ? 1.8f : 1.f, BaseDepth + 2);

        // Left 4 px brand accent bar.
        P.HudBox(CR.X + 8.f, CR.Y + 10.f, 4.f, CR.H - 20.f, bChecked ? BrandCol : ScaleAlpha(BrandCol, 0.40f), BaseDepth + 3);

        // Active checkbox square + crisp vector checkmark.
        const float CbSize = 20.f;
        const float CbX = CR.X + 22.f;
        const float CbY = CR.Y + (CR.H - CbSize) * 0.5f;
        if (bChecked)
        {
            P.BoxF(CbX * K, CbY * K, CbSize * K, CbSize * K, HudFocus, 4.f, BaseDepth + 3);
            P.Path({
                V((CbX + 4.5f) * K, (CbY + 10.5f) * K),
                V((CbX + 8.5f) * K, (CbY + 14.5f) * K),
                V((CbX + 15.5f) * K, (CbY + 6.0f) * K)
            }, HudInk, 2.2f, BaseDepth + 4);
        }
        else
        {
            P.StrokeBoxF(CbX * K, CbY * K, CbSize * K, CbSize * K, RGB(0x000000, 0.35f), 4.f, RGB(0xffffff, 0.32f), 1.2f, BaseDepth + 3);
        }

        // Short vehicle tag pill ([SU7] / [HUR] / [992] / [AMG] / [M4] / [720]).
        const float TagX = CbX + CbSize + 12.f;
        const float TagY = CR.Y + (CR.H - 24.f) * 0.5f;
        const float TagW = 50.f;
        const float TagH = 24.f;
        const FString ShortTag = (Spec.HudShortTag && *Spec.HudShortTag) ? FString(Spec.HudShortTag) : FString(Spec.Id);
        P.HudBox(TagX, TagY, TagW, TagH, ScaleAlpha(BrandCol, bChecked ? 0.22f : 0.10f), BaseDepth + 3);
        P.HudRuleH(TagX, TagY, TagW, ScaleAlpha(BrandCol, bChecked ? 0.55f : 0.25f), BaseDepth + 4);
        P.HudRuleH(TagX, TagY + TagH - 1.f, TagW, ScaleAlpha(BrandCol, bChecked ? 0.55f : 0.25f), BaseDepth + 4);
        P.HudText(TagX + TagW * 0.5f, TagY + 17.f, ShortTag, 12.f,
            bChecked ? TintPaperWithAccent(BrandCol, 0.22f) : ScaleAlpha(HudSecondary, 0.72f),
            0, "Bold", true, BaseDepth + 4, TagW - 6.f, 9.5f);

        // Authentic vehicle title (never over-translated).
        const float TitleX = TagX + TagW + 12.f;
        const float TitleMaxW = FMath::Max(60.f, (CR.X + CR.W - 12.f) - TitleX);
        P.HudText(TitleX, CR.Y + CR.H * 0.5f + 5.5f, VehicleChipLabel(Spec), 14.5f,
            bChecked ? (bFocused ? HudFocus : HudPaper) : ScaleAlpha(HudSecondary, 0.65f),
            -1, "Bold", false, BaseDepth + 4, TitleMaxW, 11.f);
    }

    // Quick Action Buttons Row (Y = 320..364): RANDOM FILL, DEFAULT, pool status readout, DONE.
    for (int32 A = 0; A < ActionCount; ++A)
    {
        const EAction Act = EAction(A);
        const FTourHudRect BR = ComputeActionButtonRectDesign(Act);
        const bool bFocused = (St.Zone == EZone::Actions && St.ActionIndex == A);
        const bool bPrimary = (Act == EAction::RandomFill);

        const C BtnFill = bFocused
            ? HudFocus
            : (bPrimary ? ScaleAlpha(HudFocus, 0.14f) : RGB(0xffffff, 0.06f));
        const C BtnBorder = bFocused
            ? HudFocus
            : (bPrimary ? ScaleAlpha(HudFocus, 0.55f) : RGB(0xffffff, 0.18f));
        const C TextCol = bFocused ? HudInk : (bPrimary ? HudFocus : HudPaper);

        P.BoxF(BR.X * K, BR.Y * K, BR.W * K, BR.H * K, BtnFill, 8.f, BaseDepth + 2);
        if (!bFocused)
        {
            P.StrokeBoxF(BR.X * K, BR.Y * K, BR.W * K, BR.H * K, BtnFill, 8.f, BtnBorder, 1.1f, BaseDepth + 2);
        }

        if (Act == EAction::RandomFill || Act == EAction::Done)
        {
            const ETourGlyph Glyph = (Act == EAction::RandomFill)
                ? (bPad ? ETourGlyph::PadY : ETourGlyph::KeyR)
                : (bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc);
            const TourInput::FPromptItem Item{Glyph, ETourGlyph::Count, ActionButtonLabel(Act), false};
            TourInput::DrawPromptStripSlate(
                P,
                MakeArrayView(&Item, 1),
                (BR.X + 12.f) * K,
                (BR.Y + BR.H * 0.5f) * K,
                (BR.W - 24.f) * K,
                TextCol,
                12.5f,
                bPad ? 0.88f : 0.82f,
                0.f,
                true,
                bFocused,
                BaseDepth + 4);
        }
        else
        {
            P.HudText(BR.X + BR.W * 0.5f, BR.Y + 28.f, ActionButtonLabel(Act), 14.5f, TextCol,
                0, "Bold", false, BaseDepth + 4, BR.W - 20.f, 11.f);
        }
    }

    // Pool status caption nestled cleanly between DEFAULT (right=1006) and DONE (left=1306).
    P.HudText(1156.f, ActionsDesignY + 27.f, FormatPoolCountCaption(CheckedCount, VehCount, M.bUseCustomAILineup),
        12.f, HudSecondary, 0, "Bold", false, BaseDepth + 3, 270.f, 9.5f);

    P.HudRuleH(CX, SlotsSecDesignY, CW, DividerCol, BaseDepth + 2);

    // 5. Section 2 — Per-AI Individual Slot Customizer (Y = 374..910).
    P.HudText(ContentDesignX, SlotsSecDesignY + 23.f, SlotsSectionHeaderLabel(), 12.f, HudFocus, -1,
        "Bold", false, BaseDepth + 3, 420.f, 10.f);
    P.HudText(RightEdgeX, SlotsSecDesignY + 23.f, SlotsSectionHintLabel(), 11.5f, HudSecondary, +1,
        "Regular", false, BaseDepth + 3, 520.f, 9.5f);

    for (int32 I = 0; I < ActiveAi; ++I)
    {
        const FTourHudRect RR = ComputeSlotRowRectDesign(I);
        const FTourHudRect PrevR = ComputeSlotPrevRectDesign(I);
        const FTourHudRect CenterR = ComputeSlotCenterRectDesign(I);
        const FTourHudRect NextR = ComputeSlotNextRectDesign(I);

        const bool bFocused = (St.Zone == EZone::Slots && St.SlotIndex == I);
        const ETourVehicleId SlotVehId = TourMenu::ResolveAIVehicleSlot(M, I);
        const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::ByKind(SlotVehId);
        const C BrandCol = Spec.HudAccentColor;
        const float RowBaseY = RR.Y + 33.f;

        if (bFocused)
        {
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, ScaleAlpha(HudFocus, 0.11f), BaseDepth + 2);
            P.HudBox(RR.X, RR.Y, 3.f, RR.H, HudFocus, BaseDepth + 4);
            P.HudRuleH(RR.X, RR.Y, RR.W, ScaleAlpha(HudFocus, 0.36f), BaseDepth + 3);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, ScaleAlpha(HudFocus, 0.36f), BaseDepth + 3);
        }
        else
        {
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, (I % 2 == 1) ? RGB(0xffffff, 0.032f) : RGB(0xffffff, 0.018f), BaseDepth + 2);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, RowDivCol, BaseDepth + 2);
        }

        // Slot number pill: "AI 01" .. "AI 08"
        const FString SlotCode = FString::Printf(TEXT("AI %02d"), I + 1);
        P.HudText(RR.X + 18.f, RowBaseY, SlotCode, 14.5f, bFocused ? HudFocus : HudSecondary,
            -1, "Bold", true, BaseDepth + 3, 66.f, 11.f);

        // Authentic driver archetype name from TourRaceSession.
        const FString DriverName(TourRace::AiSlotDisplayName(I));
        P.HudText(RR.X + 94.f, RowBaseY, DriverName, 15.f, bFocused ? HudPaper : Mist,
            -1, bFocused ? "Bold" : "Regular", false, BaseDepth + 3, 316.f, 11.f);

        // Left stepper button "<"
        const C StepBtnFill = bFocused ? RGB(0xffffff, 0.11f) : RGB(0xffffff, 0.055f);
        const C StepBtnBorder = bFocused ? ScaleAlpha(HudFocus, 0.65f) : RGB(0xffffff, 0.16f);
        const C StepArrowCol = bFocused ? HudFocus : HudPaper;
        const FPanel StepArrowPanel{P.Geo, P.List, P.Z + BaseDepth + 4};
        P.StrokeBoxF(PrevR.X * K, PrevR.Y * K, PrevR.W * K, PrevR.H * K, StepBtnFill, 6.f, StepBtnBorder, 1.f, BaseDepth + 3);
        StepArrowPanel.Arrow((PrevR.X + PrevR.W * 0.5f) * K, (PrevR.Y + PrevR.H * 0.5f) * K, -1, StepArrowCol);

        // Center vehicle display pill inside stepper
        const C CenterFill = RGB(0x0b131e, 0.90f);
        const C CenterBorder = bFocused ? ScaleAlpha(HudFocus, 0.45f) : RGB(0xffffff, 0.12f);
        P.StrokeBoxF(CenterR.X * K, CenterR.Y * K, CenterR.W * K, CenterR.H * K, CenterFill, 6.f, CenterBorder, 1.f, BaseDepth + 3);

        // 4 px brand accent bar
        P.HudBox(CenterR.X + 10.f, CenterR.Y + 8.f, 4.f, CenterR.H - 16.f, BrandCol, BaseDepth + 4);

        // Monospace short tag pill ([SU7] / [HUR] / [992])
        const float TagX = CenterR.X + 24.f;
        const float TagY = CenterR.Y + 8.f;
        const float TagW = 52.f;
        const float TagH = 24.f;
        const FString ShortTag = (Spec.HudShortTag && *Spec.HudShortTag) ? FString(Spec.HudShortTag) : FString(Spec.Id);
        P.HudBox(TagX, TagY, TagW, TagH, ScaleAlpha(BrandCol, 0.20f), BaseDepth + 4);
        P.HudRuleH(TagX, TagY, TagW, ScaleAlpha(BrandCol, 0.50f), BaseDepth + 5);
        P.HudRuleH(TagX, TagY + TagH - 1.f, TagW, ScaleAlpha(BrandCol, 0.50f), BaseDepth + 5);
        P.HudText(TagX + TagW * 0.5f, CenterR.Y + 25.f, ShortTag, 12.f, TintPaperWithAccent(BrandCol, 0.22f),
            0, "Bold", true, BaseDepth + 5, TagW - 6.f, 9.5f);

        // Full authentic vehicle display name
        const FString FullName = VehicleSlotLabel(Spec);
        P.HudText(TagX + TagW + 14.f, CenterR.Y + 26.f, FullName, 15.f, bFocused ? HudFocus : HudPaper,
            -1, "Bold", false, BaseDepth + 4, CenterR.W - 156.f, 11.f);

        // Class tag on right (GT3 / EV)
        const TCHAR* ClassTag = Spec.IsGt3Class() ? TEXT("GT3") : TEXT("EV");
        P.HudText(CenterR.X + CenterR.W - 14.f, CenterR.Y + 25.f, ClassTag, 11.f, ScaleAlpha(HudSecondary, 0.85f),
            +1, "Bold", false, BaseDepth + 4, 48.f, 9.f);

        // Right stepper button ">"
        P.StrokeBoxF(NextR.X * K, NextR.Y * K, NextR.W * K, NextR.H * K, StepBtnFill, 6.f, StepBtnBorder, 1.f, BaseDepth + 3);
        StepArrowPanel.Arrow((NextR.X + NextR.W * 0.5f) * K, (NextR.Y + NextR.H * 0.5f) * K, 1, StepArrowCol);
    }

    // 6. Footer Single-Device Graphic Glyph Bar (Y = 910..956, H = 46 px).
    P.HudRuleH(CX, FooterDesignY, CW, DividerCol, BaseDepth + 2);
    P.HudBox(CX, FooterDesignY + 1.f, CW, FooterDesignH - 1.f, RGB(0x000000, 0.24f), BaseDepth + 2);
    const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildAILineupFooterItems(InputDev);
    TourInput::DrawPromptStripSlate(
        P,
        FooterItems,
        (CX + 24.f) * K,
        (FooterDesignY + FooterDesignH * 0.5f) * K,
        (CW - 48.f) * K,
        HudSecondary,
        10.5f,
        0.84f,
        24.f,
        true,
        false,
        BaseDepth + 3);
}

bool HandleHitBox(ATourDriver& Car, FName BoxName)
{
    if (!Car.IsAILineupOpen() || Car.IsSettingsOpen()) return false;
    FAIGridHit Hit;
    if (!ParseHitBoxName(BoxName, Hit)) return false;
    return ExecuteHitDeduped(Car, Hit);
}

bool HandlePointerClick(ATourDriver& Car, float SlateX, float SlateY)
{
    if (!Car.IsAILineupOpen() || Car.IsSettingsOpen()) return false;
    const FAIGridHit Hit = HitTestSlate(SlateX, SlateY, TourVehicleRegistry::All().Num(), TourMenu::EffectiveAICount(Car.Menu));
    if (Hit.Kind == EHitKind::None) return false;
    return ExecuteHitDeduped(Car, Hit);
}

void UpdatePointerHover(ATourDriver& Car, float SlateX, float SlateY)
{
    if (!Car.IsAILineupOpen() || Car.IsSettingsOpen()) return;
    const FVector2D Pos(SlateX, SlateY);
    const bool bMoved = !GHasPointerSample || FVector2D::DistSquared(Pos, GLastPointerSlate) > 1.0;
    GLastPointerSlate = Pos;
    GHasPointerSample = true;
    if (!bMoved) return;

    const FAIGridHit Hit = HitTestSlate(SlateX, SlateY, TourVehicleRegistry::All().Num(), TourMenu::EffectiveAICount(Car.Menu));
    if (Hit.Kind == EHitKind::PoolChip && Hit.Index >= 0)
    {
        Car.AILineupOverlay.Zone = EZone::PoolChips;
        Car.AILineupOverlay.PoolIndex = Hit.Index;
    }
    else if (Hit.Kind == EHitKind::ActionButton && Hit.Index >= 0)
    {
        Car.AILineupOverlay.Zone = EZone::Actions;
        Car.AILineupOverlay.ActionIndex = Hit.Index;
    }
    else if ((Hit.Kind == EHitKind::SlotPrev || Hit.Kind == EHitKind::SlotCenter || Hit.Kind == EHitKind::SlotNext) && Hit.Index >= 0)
    {
        Car.AILineupOverlay.Zone = EZone::Slots;
        Car.AILineupOverlay.SlotIndex = Hit.Index;
    }
}
}
