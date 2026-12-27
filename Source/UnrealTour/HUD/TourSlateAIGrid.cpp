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
        if (Spec.HeroTitle && *Spec.HeroTitle) return FString(Spec.HeroTitle);
        if (Spec.DisplayName && *Spec.DisplayName)
        {
            FString Name(Spec.DisplayName);
            Name.ReplaceInline(TEXT("Huracan"), TEXT("Hurac\u00E1n"));
            return Name;
        }
        return FString(Spec.Id);
    }

    FString VehicleChipLabel(const TourVehicleRegistry::FVehicleEntry& Spec)
    {
        if (Spec.HeroTitle && *Spec.HeroTitle) return FString(Spec.HeroTitle);
        if (Spec.HudModelLabel && *Spec.HudModelLabel) return FString(Spec.HudModelLabel);
        if (Spec.DisplayName && *Spec.DisplayName) return FString(Spec.DisplayName);
        return FString(Spec.Id);
    }

    FString SlotLocalizedDriverName(int32 SlotIdx)
    {
        return TourRace::AiSlotLocalizedDisplayName(SlotIdx);
    }

    FString SlotInspectorHeaderName(int32 SlotIdx)
    {
        if (TourLoc::IsChinese())
        {
            return TourRace::AiSlotLocalizedDisplayName(SlotIdx);
        }
        return FString::Printf(TEXT("%s  \u00B7  %s"),
            TourRace::AiSlotDisplayName(SlotIdx), TourRace::AiSlotShortCode(SlotIdx));
    }

    bool ExecuteHitDeduped(ATourDriver& Car, const FAIGridHit& Hit)
    {
        if (!Car.IsAILineupOpen()) return false;
        if (GLastClickFrame > 0 && GFrameCounter <= GLastClickFrame + 1) return true;
        GLastClickFrame = GFrameCounter;

        const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
        constexpr int32 TotalSlots = TourMenu::MaxGridCars;

        switch (Hit.Kind)
        {
        case EHitKind::OutsideScrim:
            // Top-level page: clicking left rail tabs is handled by HUD hitboxes; ignore stray clicks.
            return false;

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
                    Car.Settings.ResetAllAiPersonalities();
                    Car.NotifyAILineupChanged(true);
                }
                else if (Act == EAction::Done)
                {
                    Car.CloseAILineupOverlay();
                }
                return true;
            }
            return false;

        case EHitKind::SlotRowSelect:
            if (Hit.Index >= 0 && Hit.Index < TotalSlots)
            {
                Car.AILineupOverlay.Zone = EZone::Slots;
                Car.AILineupOverlay.SlotIndex = Hit.Index;
                return true;
            }
            return false;

        case EHitKind::SlotPrev:
            if (Hit.Index >= 0 && Hit.Index < TotalSlots)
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
            if (Hit.Index >= 0 && Hit.Index < TotalSlots)
            {
                Car.AILineupOverlay.Zone = EZone::Slots;
                Car.AILineupOverlay.SlotIndex = Hit.Index;
                TourMenu::StepAIVehicleSlot(Car.Menu, Hit.Index, 1);
                Car.NotifyAILineupChanged();
                return true;
            }
            return false;

        case EHitKind::SlotPersPrev:
            if (Hit.Index >= 0 && Hit.Index < TotalSlots)
            {
                Car.AILineupOverlay.Zone = EZone::Slots;
                Car.AILineupOverlay.SlotIndex = Hit.Index;
                if (Car.AILineupOverlay.StepFocusedSlotArchetype(Car.Settings, -1))
                {
                    Car.NotifyAILineupChanged(true);
                }
                return true;
            }
            return false;

        case EHitKind::SlotPersCenter:
        case EHitKind::SlotPersNext:
            if (Hit.Index >= 0 && Hit.Index < TotalSlots)
            {
                Car.AILineupOverlay.Zone = EZone::Slots;
                Car.AILineupOverlay.SlotIndex = Hit.Index;
                if (Car.AILineupOverlay.StepFocusedSlotArchetype(Car.Settings, 1))
                {
                    Car.NotifyAILineupChanged(true);
                }
                return true;
            }
            return false;

        case EHitKind::InspectorPresetPrev:
            Car.AILineupOverlay.Zone = EZone::InspectorPreset;
            if (Car.AILineupOverlay.StepFocusedSlotArchetype(Car.Settings, -1))
            {
                Car.NotifyAILineupChanged(true);
            }
            return true;

        case EHitKind::InspectorPresetNext:
            Car.AILineupOverlay.Zone = EZone::InspectorPreset;
            if (Car.AILineupOverlay.StepFocusedSlotArchetype(Car.Settings, 1))
            {
                Car.NotifyAILineupChanged(true);
            }
            return true;

        case EHitKind::InspectorReset:
            Car.AILineupOverlay.Zone = EZone::InspectorPreset;
            if (Car.AILineupOverlay.ResetFocusedSlotPersonality(Car.Settings))
            {
                Car.NotifyAILineupChanged(true);
            }
            return true;

        case EHitKind::InspectorAxisMinus:
            if (Hit.Index >= 0 && Hit.Index < TourAiRadar::AxisCount)
            {
                Car.AILineupOverlay.Zone = EZone::InspectorAxes;
                Car.AILineupOverlay.AxisIndex = Hit.Index;
                if (Car.AILineupOverlay.NudgeFocusedSlotAxis(Car.Settings, Hit.Index, -1))
                {
                    Car.NotifyAILineupChanged(true);
                }
                return true;
            }
            return false;

        case EHitKind::InspectorAxisPlus:
            if (Hit.Index >= 0 && Hit.Index < TourAiRadar::AxisCount)
            {
                Car.AILineupOverlay.Zone = EZone::InspectorAxes;
                Car.AILineupOverlay.AxisIndex = Hit.Index;
                if (Car.AILineupOverlay.NudgeFocusedSlotAxis(Car.Settings, Hit.Index, 1))
                {
                    Car.NotifyAILineupChanged(true);
                }
                return true;
            }
            return false;

        case EHitKind::InspectorAxisBar:
            if (Hit.Index >= 0 && Hit.Index < TourAiRadar::AxisCount)
            {
                Car.AILineupOverlay.Zone = EZone::InspectorAxes;
                Car.AILineupOverlay.AxisIndex = Hit.Index;
                if (Car.AILineupOverlay.SetFocusedSlotAxisNormalized(Car.Settings, Hit.Index, Hit.BarFraction))
                {
                    Car.NotifyAILineupChanged(true);
                }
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
    AxisIndex = 0;
    Clamp(VehicleCount, ActiveAICount);
}

void FOverlayState::Close()
{
    bOpen = false;
}

void FOverlayState::Clamp(int32 VehicleCount, int32 ActiveAICount)
{
    const int32 SafeVeh = FMath::Max(1, VehicleCount);
    const int32 SafeAi = FMath::Clamp(ActiveAICount > 0 ? ActiveAICount : TourMenu::MaxGridCars, 1, TourMenu::MaxGridCars);
    PoolIndex = TourMenu::WrapIndex(PoolIndex, SafeVeh);
    ActionIndex = TourMenu::WrapIndex(ActionIndex, ActionCount);
    SlotIndex = FMath::Clamp(SlotIndex, 0, SafeAi - 1);
    AxisIndex = FMath::Clamp(AxisIndex, 0, TourAiRadar::AxisCount - 1);
}

void FOverlayState::TogglePane(int32 VehicleCount, int32 ActiveAICount)
{
    Clamp(VehicleCount, ActiveAICount);
    if (Zone == EZone::InspectorPreset || Zone == EZone::InspectorAxes)
    {
        Zone = EZone::Slots;
    }
    else
    {
        Zone = EZone::InspectorPreset;
    }
}

void FOverlayState::MoveVertical(int32 Delta, int32 VehicleCount, int32 ActiveAICount)
{
    if (Delta == 0) return;
    const int32 SafeAi = FMath::Clamp(ActiveAICount > 0 ? ActiveAICount : TourMenu::MaxGridCars, 1, TourMenu::MaxGridCars);
    Clamp(VehicleCount, SafeAi);

    if (Zone == EZone::InspectorPreset || Zone == EZone::InspectorAxes)
    {
        if (Delta > 0)
        {
            if (Zone == EZone::InspectorPreset)
            {
                Zone = EZone::InspectorAxes;
                AxisIndex = 0;
            }
            else if (AxisIndex + 1 < TourAiRadar::AxisCount)
            {
                ++AxisIndex;
            }
            else
            {
                Zone = EZone::InspectorPreset;
            }
        }
        else
        {
            if (Zone == EZone::InspectorPreset)
            {
                Zone = EZone::InspectorAxes;
                AxisIndex = TourAiRadar::AxisCount - 1;
            }
            else if (AxisIndex > 0)
            {
                --AxisIndex;
            }
            else
            {
                Zone = EZone::InspectorPreset;
            }
        }
        return;
    }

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
    const int32 SafeAi = FMath::Clamp(ActiveAICount > 0 ? ActiveAICount : TourMenu::MaxGridCars, 1, TourMenu::MaxGridCars);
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
    if (Zone == EZone::Slots)
    {
        TourMenu::StepAIVehicleSlot(Menu, SlotIndex, Delta > 0 ? 1 : -1);
        return true;
    }
    return false;
}

bool FOverlayState::MoveHorizontalWithSettings(int32 Delta, TourMenu::FMenuState& Menu, TourSettings::FTourSettings& Settings,
    int32 VehicleCount, int32 ActiveAICount, bool& bOutSettingsChanged)
{
    bOutSettingsChanged = false;
    if (Delta == 0) return false;
    Clamp(VehicleCount, ActiveAICount);
    if (Zone == EZone::InspectorPreset)
    {
        bOutSettingsChanged = StepFocusedSlotArchetype(Settings, Delta > 0 ? 1 : -1);
        return false;
    }
    if (Zone == EZone::InspectorAxes)
    {
        bOutSettingsChanged = NudgeFocusedSlotAxis(Settings, AxisIndex, Delta > 0 ? 1 : -1);
        return false;
    }
    return MoveHorizontal(Delta, Menu, VehicleCount, ActiveAICount);
}

void FOverlayState::Activate(TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount, bool& bOutChanged, bool& bOutClose)
{
    bOutChanged = false;
    bOutClose = false;
    const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
    const int32 SafeVeh = FMath::Max(1, VehicleCount);
    const int32 SafeAi = FMath::Clamp(ActiveAICount > 0 ? ActiveAICount : TourMenu::MaxGridCars, 1, TourMenu::MaxGridCars);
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
    if (Zone == EZone::Slots)
    {
        TourMenu::StepAIVehicleSlot(Menu, SlotIndex, 1);
        bOutChanged = true;
    }
}

void FOverlayState::ActivateWithSettings(TourMenu::FMenuState& Menu, TourSettings::FTourSettings& Settings,
    int32 VehicleCount, int32 ActiveAICount, bool& bOutMenuChanged, bool& bOutSettingsChanged, bool& bOutClose)
{
    bOutMenuChanged = false;
    bOutSettingsChanged = false;
    bOutClose = false;
    Clamp(VehicleCount, ActiveAICount);

    if (Zone == EZone::Actions && EAction(ActionIndex) == EAction::ResetDefault)
    {
        TourMenu::ResetAILineupToDefault(Menu);
        Settings.ResetAllAiPersonalities();
        bOutMenuChanged = true;
        bOutSettingsChanged = true;
        return;
    }
    if (Zone == EZone::InspectorPreset)
    {
        bOutSettingsChanged = StepFocusedSlotArchetype(Settings, 1);
        return;
    }
    if (Zone == EZone::InspectorAxes)
    {
        bOutSettingsChanged = NudgeFocusedSlotAxis(Settings, AxisIndex, 1);
        return;
    }
    Activate(Menu, VehicleCount, ActiveAICount, bOutMenuChanged, bOutClose);
}

bool FOverlayState::StepFocusedSlotArchetype(TourSettings::FTourSettings& Settings, int32 Delta) const
{
    if (Delta == 0 || SlotIndex < 0 || SlotIndex >= TourSettings::FTourSettings::AiPersonalitySlotCount) return false;
    const TourAI::EDriverArchetype Current = Settings.GetEffectiveAiArchetype(SlotIndex);
    const TourAI::EDriverArchetype Next = TourAiRadar::StepArchetype(Current, Delta);
    Settings.SetAiSlotArchetype(SlotIndex, Next);
    return true;
}

bool FOverlayState::NudgeFocusedSlotAxis(TourSettings::FTourSettings& Settings, int32 InAxisIndex, int32 Delta) const
{
    if (Delta == 0 || SlotIndex < 0 || SlotIndex >= TourSettings::FTourSettings::AiPersonalitySlotCount) return false;
    if (InAxisIndex < 0 || InAxisIndex >= TourAiRadar::AxisCount) return false;
    TourAI::FDriverDNA DNA = Settings.GetEffectiveAiDriverDNA(SlotIndex);
    const double Cur = TourAiRadar::GetAxisRawValue(DNA, InAxisIndex);
    const double Step = TourAiRadar::AxisStepSize(InAxisIndex);
    const double MinVal = (InAxisIndex == 0) ? -1.0 : 0.0;
    const double MaxVal = 1.0;
    double Target = Cur + double(Delta > 0 ? 1 : -1) * Step;
    Target = MinVal + FMath::RoundToDouble((Target - MinVal) / Step) * Step;
    Target = FMath::Clamp(Target, MinVal, MaxVal);
    if (FMath::IsNearlyEqual(Target, Cur, 1.0e-6)) return false;
    TourAiRadar::SetAxisRawValue(DNA, InAxisIndex, Target);
    Settings.SetAiSlotCustomDNA(SlotIndex, DNA);
    return true;
}

bool FOverlayState::SetFocusedSlotAxisNormalized(TourSettings::FTourSettings& Settings, int32 InAxisIndex, float Norm01) const
{
    if (SlotIndex < 0 || SlotIndex >= TourSettings::FTourSettings::AiPersonalitySlotCount) return false;
    if (InAxisIndex < 0 || InAxisIndex >= TourAiRadar::AxisCount) return false;
    TourAI::FDriverDNA DNA = Settings.GetEffectiveAiDriverDNA(SlotIndex);
    const double Step = TourAiRadar::AxisStepSize(InAxisIndex);
    const double MinVal = (InAxisIndex == 0) ? -1.0 : 0.0;
    const double MaxVal = 1.0;
    const double Raw = FMath::Lerp(MinVal, MaxVal, double(FMath::Clamp(Norm01, 0.f, 1.f)));
    const double Snapped = FMath::Clamp(MinVal + FMath::RoundToDouble((Raw - MinVal) / Step) * Step, MinVal, MaxVal);
    TourAiRadar::SetAxisRawValue(DNA, InAxisIndex, Snapped);
    Settings.SetAiSlotCustomDNA(SlotIndex, DNA);
    return true;
}

bool FOverlayState::ResetFocusedSlotPersonality(TourSettings::FTourSettings& Settings) const
{
    if (SlotIndex < 0 || SlotIndex >= TourSettings::FTourSettings::AiPersonalitySlotCount) return false;
    if (Settings.IsAiSlotDefaultPersonality(SlotIndex)) return false;
    Settings.ResetAiSlotPersonality(SlotIndex);
    return true;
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
    constexpr float LabelReserveW = 112.f; // Left "车型池 / POOL" caption
    constexpr float GapX = 10.f;
    const float AvailW = CardDesignW - LabelReserveW;
    const float ChipW = FMath::FloorToFloat((AvailW - GapX * float(VehicleCount - 1)) / float(VehicleCount));
    const float X = CardDesignX + LabelReserveW + float(Index) * (ChipW + GapX);
    return FTourHudRect{X, PoolChipsDesignY, ChipW, PoolChipsDesignH, true};
}

FTourHudRect ComputePoolChipRectSlate(int32 Index, int32 VehicleCount)
{
    return ToSlate(ComputePoolChipRectDesign(Index, VehicleCount));
}

FTourHudRect ComputeActionButtonRectDesign(EAction Action)
{
    // Header right-aligned action buttons (Random Fill | Reset All | Done)
    const float RightEdge = CardDesignX + CardDesignW;
    switch (Action)
    {
    case EAction::Done:
        return FTourHudRect{RightEdge - 154.f, ActionsDesignY, 154.f, ActionsDesignH, true};
    case EAction::ResetDefault:
        return FTourHudRect{RightEdge - 154.f - 10.f - 188.f, ActionsDesignY, 188.f, ActionsDesignH, true};
    case EAction::RandomFill:
        return FTourHudRect{RightEdge - 154.f - 10.f - 188.f - 10.f - 224.f, ActionsDesignY, 224.f, ActionsDesignH, true};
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
    return FTourHudRect{StepperPrevDesignX, Row.Y + 16.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotCenterRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperCenterDesignX, Row.Y + 16.f, StepperCenterDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotNextRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperNextDesignX, Row.Y + 16.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPrevRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPrevRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotCenterRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotCenterRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotNextRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotNextRectDesign(SlotIndex)); }

FTourHudRect ComputeSlotPersPrevRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{PersPrevDesignX, Row.Y + 16.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPersCenterRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{PersCenterDesignX, Row.Y + 16.f, PersCenterDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPersNextRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{PersNextDesignX, Row.Y + 16.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPersPrevRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPersPrevRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotPersCenterRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPersCenterRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotPersNextRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPersNextRectDesign(SlotIndex)); }

FTourHudRect ComputeInspectorRadarRectDesign()
{
    return FTourHudRect{RightPaneDesignX + 16.f, InspectorRadarY, RightPaneDesignW - 32.f, InspectorRadarH, true};
}

FTourHudRect ComputeInspectorResetRectDesign()
{
    return FTourHudRect{RightPaneDesignX + RightPaneDesignW - 144.f, InspectorHeaderY + 2.f, 124.f, 34.f, true};
}

FTourHudRect ComputeInspectorResetRectSlate() { return ToSlate(ComputeInspectorResetRectDesign()); }

FTourHudRect ComputeInspectorPresetPrevRectDesign()
{
    return FTourHudRect{RightPaneDesignX + 132.f, InspectorPresetY + 1.f, 38.f, 38.f, true};
}

FTourHudRect ComputeInspectorPresetCenterRectDesign()
{
    return FTourHudRect{RightPaneDesignX + 174.f, InspectorPresetY + 1.f, RightPaneDesignW - 236.f, 38.f, true};
}

FTourHudRect ComputeInspectorPresetNextRectDesign()
{
    return FTourHudRect{RightPaneDesignX + RightPaneDesignW - 58.f, InspectorPresetY + 1.f, 38.f, 38.f, true};
}

FTourHudRect ComputeInspectorPresetPrevRectSlate() { return ToSlate(ComputeInspectorPresetPrevRectDesign()); }
FTourHudRect ComputeInspectorPresetNextRectSlate() { return ToSlate(ComputeInspectorPresetNextRectDesign()); }

FTourHudRect ComputeInspectorAxisRowRectDesign(int32 AxisIndex)
{
    if (AxisIndex < 0 || AxisIndex >= TourAiRadar::AxisCount) return {};
    return FTourHudRect{
        RightPaneDesignX + 18.f,
        InspectorAxesY + float(AxisIndex) * InspectorAxisPitch,
        RightPaneDesignW - 36.f,
        InspectorAxisRowH,
        true
    };
}

FTourHudRect ComputeInspectorAxisMinusRectDesign(int32 AxisIndex)
{
    const FTourHudRect R = ComputeInspectorAxisRowRectDesign(AxisIndex);
    if (!R.bVisible) return {};
    return FTourHudRect{R.X + 148.f, R.Y + 4.f, 32.f, 30.f, true};
}

FTourHudRect ComputeInspectorAxisBarRectDesign(int32 AxisIndex)
{
    const FTourHudRect R = ComputeInspectorAxisRowRectDesign(AxisIndex);
    if (!R.bVisible) return {};
    return FTourHudRect{R.X + 186.f, R.Y + 4.f, 316.f, 30.f, true};
}

FTourHudRect ComputeInspectorAxisPlusRectDesign(int32 AxisIndex)
{
    const FTourHudRect R = ComputeInspectorAxisRowRectDesign(AxisIndex);
    if (!R.bVisible) return {};
    return FTourHudRect{R.X + 508.f, R.Y + 4.f, 32.f, 30.f, true};
}

FTourHudRect ComputeInspectorAxisMinusRectSlate(int32 AxisIndex) { return ToSlate(ComputeInspectorAxisMinusRectDesign(AxisIndex)); }
FTourHudRect ComputeInspectorAxisBarRectSlate(int32 AxisIndex) { return ToSlate(ComputeInspectorAxisBarRectDesign(AxisIndex)); }
FTourHudRect ComputeInspectorAxisPlusRectSlate(int32 AxisIndex) { return ToSlate(ComputeInspectorAxisPlusRectDesign(AxisIndex)); }

FTourHudRect ComputeTriggerChipRectSlate(TourMenu::EPage Page)
{
    // Scheme A2: integrated into Home right session column (no protruding ear tab on Circuit or Garage!).
    if (Page == TourMenu::EPage::Home)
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

FAIGridHit HitTestSlate(float SlateX, float SlateY, int32 VehicleCount, int32 /*ActiveAICount*/)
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

    for (int32 I = 0; I < TourMenu::MaxGridCars; ++I)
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
        if (RectContains(ComputeSlotPersPrevRectSlate(I), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotPersPrev;
            Out.Index = I;
            return Out;
        }
        if (RectContains(ComputeSlotPersNextRectSlate(I), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotPersNext;
            Out.Index = I;
            return Out;
        }
        if (RectContains(ComputeSlotPersCenterRectSlate(I), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotPersCenter;
            Out.Index = I;
            return Out;
        }
        if (RectContains(ToSlate(ComputeSlotRowRectDesign(I)), SlateX, SlateY))
        {
            Out.Kind = EHitKind::SlotRowSelect;
            Out.Index = I;
            return Out;
        }
    }

    if (RectContains(ComputeInspectorResetRectSlate(), SlateX, SlateY))
    {
        Out.Kind = EHitKind::InspectorReset;
        return Out;
    }
    if (RectContains(ComputeInspectorPresetPrevRectSlate(), SlateX, SlateY))
    {
        Out.Kind = EHitKind::InspectorPresetPrev;
        return Out;
    }
    if (RectContains(ComputeInspectorPresetNextRectSlate(), SlateX, SlateY) ||
        RectContains(ToSlate(ComputeInspectorPresetCenterRectDesign()), SlateX, SlateY))
    {
        Out.Kind = EHitKind::InspectorPresetNext;
        return Out;
    }

    for (int32 A = 0; A < TourAiRadar::AxisCount; ++A)
    {
        if (RectContains(ComputeInspectorAxisMinusRectSlate(A), SlateX, SlateY))
        {
            Out.Kind = EHitKind::InspectorAxisMinus;
            Out.Index = A;
            return Out;
        }
        if (RectContains(ComputeInspectorAxisPlusRectSlate(A), SlateX, SlateY))
        {
            Out.Kind = EHitKind::InspectorAxisPlus;
            Out.Index = A;
            return Out;
        }
        const FTourHudRect BarS = ComputeInspectorAxisBarRectSlate(A);
        if (RectContains(BarS, SlateX, SlateY))
        {
            Out.Kind = EHitKind::InspectorAxisBar;
            Out.Index = A;
            Out.BarFraction = (BarS.W > 1.f) ? FMath::Clamp((SlateX - BarS.X) / BarS.W, 0.f, 1.f) : 0.5f;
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

FName PoolChipHitBoxName(int32 Index) { return FName(*FString::Printf(TEXT("AILineupPool%d"), Index)); }

FName ActionHitBoxName(EAction Action)
{
    static const FName Names[ActionCount] = {
        FName(TEXT("AILineupRandomFill")),
        FName(TEXT("AILineupResetDefault")),
        FName(TEXT("AILineupDone"))
    };
    return Names[FMath::Clamp(int32(Action), 0, ActionCount - 1)];
}

FName SlotPrevHitBoxName(int32 SlotIndex) { return FName(*FString::Printf(TEXT("AILineupSlotPrev%d"), SlotIndex)); }
FName SlotCenterHitBoxName(int32 SlotIndex) { return FName(*FString::Printf(TEXT("AILineupSlotCenter%d"), SlotIndex)); }
FName SlotNextHitBoxName(int32 SlotIndex) { return FName(*FString::Printf(TEXT("AILineupSlotNext%d"), SlotIndex)); }
FName SlotPersPrevHitBoxName(int32 SlotIndex) { return FName(*FString::Printf(TEXT("AILineupPersPrev%d"), SlotIndex)); }
FName SlotPersCenterHitBoxName(int32 SlotIndex) { return FName(*FString::Printf(TEXT("AILineupPersCenter%d"), SlotIndex)); }
FName SlotPersNextHitBoxName(int32 SlotIndex) { return FName(*FString::Printf(TEXT("AILineupPersNext%d"), SlotIndex)); }
FName InspectorPresetPrevHitBoxName() { static const FName Name(TEXT("AILineupInspPresetPrev")); return Name; }
FName InspectorPresetNextHitBoxName() { static const FName Name(TEXT("AILineupInspPresetNext")); return Name; }
FName InspectorResetHitBoxName() { static const FName Name(TEXT("AILineupInspReset")); return Name; }
FName InspectorAxisMinusHitBoxName(int32 AxisIndex) { return FName(*FString::Printf(TEXT("AILineupAxisMinus%d"), AxisIndex)); }
FName InspectorAxisPlusHitBoxName(int32 AxisIndex) { return FName(*FString::Printf(TEXT("AILineupAxisPlus%d"), AxisIndex)); }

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
    if (BoxName == InspectorPresetPrevHitBoxName()) { OutHit.Kind = EHitKind::InspectorPresetPrev; return true; }
    if (BoxName == InspectorPresetNextHitBoxName()) { OutHit.Kind = EHitKind::InspectorPresetNext; return true; }
    if (BoxName == InspectorResetHitBoxName()) { OutHit.Kind = EHitKind::InspectorReset; return true; }

    const FString Str = BoxName.ToString();
    auto TryParsePrefix = [&](const TCHAR* Prefix, EHitKind Kind) -> bool
    {
        if (!Str.StartsWith(Prefix)) return false;
        const FString Suffix = Str.Mid(FCString::Strlen(Prefix));
        if (!Suffix.IsEmpty() && Suffix.IsNumeric())
        {
            OutHit.Kind = Kind;
            OutHit.Index = FCString::Atoi(*Suffix);
            return true;
        }
        return false;
    };

    if (TryParsePrefix(TEXT("AILineupPool"), EHitKind::PoolChip)) return true;
    if (TryParsePrefix(TEXT("AILineupSlotPrev"), EHitKind::SlotPrev)) return true;
    if (TryParsePrefix(TEXT("AILineupSlotCenter"), EHitKind::SlotCenter)) return true;
    if (TryParsePrefix(TEXT("AILineupSlotNext"), EHitKind::SlotNext)) return true;
    if (TryParsePrefix(TEXT("AILineupPersPrev"), EHitKind::SlotPersPrev)) return true;
    if (TryParsePrefix(TEXT("AILineupPersCenter"), EHitKind::SlotPersCenter)) return true;
    if (TryParsePrefix(TEXT("AILineupPersNext"), EHitKind::SlotPersNext)) return true;
    if (TryParsePrefix(TEXT("AILineupAxisMinus"), EHitKind::InspectorAxisMinus)) return true;
    if (TryParsePrefix(TEXT("AILineupAxisPlus"), EHitKind::InspectorAxisPlus)) return true;
    return false;
}

const TCHAR* TriggerActionLabel() { return TourLoc::Pick(TEXT("AI CARS"), TEXT("AI \u9635\u5BB9")); }
const TCHAR* ModalTitleLabel() { return TourLoc::Pick(TEXT("AI OPPONENT LINEUP"), TEXT("\u81EA\u5B9A\u4E49 AI \u9635\u5BB9")); }
const TCHAR* ModalSubtitleLabel()
{
    return TourLoc::Pick(
        TEXT("Configure each AI opponent's car, driving archetype, and live 6-axis personality DNA"),
        TEXT("\u81EA\u5B9A\u4E49\u6BCF\u4F4D AI \u5BF9\u624B\u7684\u8F66\u578B\u3001\u9A7E\u9A76\u6027\u683C\u9884\u8BBE\u4E0E\u5B9E\u65F6\u516D\u7EF4\u96F7\u8FBE\u53C2\u6570"));
}
const TCHAR* PoolSectionHeaderLabel() { return TourLoc::Pick(TEXT("VEHICLE POOL"), TEXT("\u8F66\u578B\u6C60")); }
const TCHAR* PoolSectionHintLabel() { return TourLoc::Pick(TEXT("Toggle models to auto-fill"), TEXT("\u52FE\u9009\u8F66\u578B\u5373\u523B\u586B\u5145")); }
const TCHAR* SlotsSectionHeaderLabel() { return TourLoc::Pick(TEXT("DRIVER LINEUP"), TEXT("\u8F66\u624B\u9635\u5BB9")); }
const TCHAR* SlotsSectionHintLabel() { return TourLoc::Pick(TEXT("Select any row to tune radar"), TEXT("\u9009\u4E2D\u8F66\u624B\u5FAE\u8C03\u516D\u7EF4\u96F7\u8FBE")); }
const TCHAR* InspectorPresetLabel() { return TourLoc::Pick(TEXT("ARCHETYPE"), TEXT("\u6027\u683C\u9884\u8BBE")); }
const TCHAR* InspectorResetLabel() { return TourLoc::Pick(TEXT("RESET DRIVER"), TEXT("\u91CD\u7F6E\u8F66\u624B")); }

const TCHAR* ActionButtonLabel(EAction Action)
{
    switch (Action)
    {
    case EAction::RandomFill:   return TourLoc::Pick(TEXT("RANDOM FILL"), TEXT("\u968F\u673A\u91CD\u586B"));
    case EAction::ResetDefault: return TourLoc::Pick(TEXT("RESET ALL"), TEXT("\u5168\u90E8\u91CD\u7F6E"));
    case EAction::Done:         return TourLoc::Pick(TEXT("BACK TO HOME"), TEXT("\u8FD4\u56DE\u4E3B\u9875"));
    default:                    return TEXT("");
    }
}

FString FormatActiveAICountPill(int32 ActiveAICount)
{
    const int32 N = FMath::Clamp(ActiveAICount, 0, TourMenu::MaxGridCars);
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

void DrawTriggerChip(const TourUI::FPanel&, const ATourDriver&)
{
    // Scheme A2: Retired the old floating ear chip; AI Lineup is now a top-level rail tab & integrated Home session row.
}

void DrawOverlay(const TourUI::FPanel& P, const ATourDriver& Car)
{
    if (!Car.IsAILineupOpen() || Car.IsSettingsOpen()) return;
    using namespace TourUI;

    constexpr int32 BaseDepth = 4;
    constexpr float K = TourHudLayout::DesignToSlate;
    const bool bZh = TourLoc::IsChinese();
    const ETourInputDevice InputDev = TourInput::GetActiveDevice();
    const bool bPad = (InputDev == ETourInputDevice::Gamepad);

    const TourMenu::FMenuState& M = Car.Menu;
    const TourSettings::FTourSettings& S = Car.Settings;
    const FOverlayState& St = Car.AILineupOverlay;
    const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
    const int32 VehCount = AllVeh.Num();
    const int32 ActiveAi = FMath::Clamp(TourMenu::EffectiveAICount(M), 0, TourMenu::MaxGridCars);
    const int32 InspectedSlot = FMath::Clamp(St.SlotIndex, 0, TourMenu::MaxGridCars - 1);
    const uint32 EffectiveMask = TourMenu::EffectiveAIVehiclePoolMask(M);

    // 1. Opaque Matte Obsidian Workspace Backdrop (ZERO SBackgroundBlur!) + Left Slim Rail (Tab 3) + Top Brand Strip.
    P.BoxF(0.f, 0.f, 1600.f, 900.f, MenuA2::Obsidian, 0.f, 0);
    P.GradientBox(MenuA2::RailW, 0.f, 1600.f - MenuA2::RailW, 900.f, {
        FSlateGradientStop(FVector2D(0.0, 0.0), RGB(0x141b27, 0.72f)),
        FSlateGradientStop(FVector2D(0.0, 1.0), RGB(0x0a0d13, 1.0f))
    }, Orient_Horizontal, 0.f, 1);
    P.LeftNavRail(3, false);
    P.TopBrandStrip(true);

    // 2. Workspace Header Row (Title + Grid Active Rule Badge + Random Fill / Reset All / Back).
    P.HudText(CardDesignX, CardDesignY + 42.f, ModalTitleLabel(), 28.f, MenuA2::InkPrimary, -1,
        "Bold", false, BaseDepth + 2, 440.f, 18.f);

    const FString GridRuleStr = (M.RaceMode == TourMenu::ERaceMode::Spectate)
        ? (bZh ? FString::Printf(TEXT("\u89C2\u6218  \u00B7  \u524D %d \u5E2D\u51FA\u8D5B"), ActiveAi)
               : FString::Printf(TEXT("SPECTATE  \u00B7  %d ACTIVE"), ActiveAi))
        : (M.RaceMode == TourMenu::ERaceMode::Race)
            ? (bZh ? FString::Printf(TEXT("\u6B63\u8D5B  \u00B7  \u524D %d \u5E2D\u51FA\u8D5B / \u5176\u4F59\u5019\u8865"), ActiveAi)
                   : FString::Printf(TEXT("RACE  \u00B7  %d ACTIVE / %d RESERVE"), ActiveAi, TourMenu::MaxGridCars - ActiveAi))
            : (bZh ? FString::Printf(TEXT("\u6392\u4F4D\u8D5B  \u00B7  %d \u5E2D\u51FA\u8D5B"), ActiveAi)
                   : FString::Printf(TEXT("QUALIFYING  \u00B7  %d ACTIVE"), ActiveAi));

    const float RuleX = CardDesignX + 320.f;
    const float RuleY = CardDesignY + 18.f;
    const float RuleW = 310.f;
    const float RuleH = 30.f;
    P.StrokeBoxF(RuleX * K, RuleY * K, RuleW * K, RuleH * K,
        ScaleAlpha(MenuA2::Brass, 0.11f), 2.f, ScaleAlpha(MenuA2::Brass, 0.34f), 1.f, BaseDepth + 2);
    P.HudText(RuleX + RuleW * 0.5f, RuleY + 21.f, GridRuleStr, 14.5f, MenuA2::Brass,
        0, "Bold", true, BaseDepth + 3, RuleW - 14.f, 11.f);

    // Header right action buttons (Random Fill | Reset All | Back to Home)
    for (int32 A = 0; A < ActionCount; ++A)
    {
        const EAction Act = EAction(A);
        const FTourHudRect BR = ComputeActionButtonRectDesign(Act);
        const bool bFocused = (St.Zone == EZone::Actions && St.ActionIndex == A);
        const bool bPrimary = (Act == EAction::Done);
        const C Fill = bFocused
            ? (bPrimary ? MenuA2::CrimsonHi : MenuA2::SurfaceActive)
            : (bPrimary ? MenuA2::Crimson : MenuA2::Surface);
        const C Border = bFocused ? MenuA2::InkPrimary : (bPrimary ? ScaleAlpha(MenuA2::InkPrimary, 0.20f) : MenuA2::Hairline2);
        const C TxtCol = bPrimary ? RGB(0xffffff, 1.f) : (bFocused ? MenuA2::InkPrimary : MenuA2::InkSub);

        P.StrokeBoxF(BR.X * K, BR.Y * K, BR.W * K, BR.H * K, Fill, 2.f, Border, bFocused ? 1.4f : 1.f, BaseDepth + 2);
        if (Act == EAction::RandomFill)
        {
            const TourInput::FPromptItem It{bPad ? ETourGlyph::PadY : ETourGlyph::KeyR, ETourGlyph::Count, ActionButtonLabel(Act), false};
            TourInput::DrawPromptStripSlate(P, MakeArrayView(&It, 1),
                (BR.X + 10.f) * K, (BR.Y + BR.H * 0.5f) * K, (BR.W - 20.f) * K,
                TxtCol, 12.f, 0.80f, 0.f, true, false, BaseDepth + 3);
        }
        else
        {
            P.HudText(BR.X + BR.W * 0.5f, BR.Y + 27.f, ActionButtonLabel(Act), 14.5f, TxtCol,
                0, "Bold", false, BaseDepth + 3, BR.W - 16.f, 11.f);
        }
    }

    P.HudRuleH(CardDesignX, PoolSecDesignY, CardDesignW, MenuA2::Hairline, BaseDepth + 2);

    // 3. 6-Car Quick-Fill Pool Strip (Single horizontal row with explicit Crimson [✓] checkboxes!)
    P.HudText(CardDesignX, PoolChipsDesignY + 30.f, PoolSectionHeaderLabel(), 15.f, MenuA2::InkSub, -1,
        "Bold", false, BaseDepth + 3, 104.f, 11.f);

    for (int32 I = 0; I < VehCount; ++I)
    {
        const TourVehicleRegistry::FVehicleEntry& Spec = AllVeh[I];
        const FTourHudRect CR = ComputePoolChipRectDesign(I, VehCount);
        if (!CR.bVisible) continue;

        const bool bChecked = ((EffectiveMask & (1u << I)) != 0u);
        const bool bFocused = (St.Zone == EZone::PoolChips && St.PoolIndex == I);
        const C Fill = bFocused ? MenuA2::SurfaceActive : (bChecked ? RGB(0x1b2331, 0.96f) : MenuA2::Surface);
        const C Border = bFocused ? MenuA2::CrimsonHi : (bChecked ? RGB(0xffffff, 0.28f) : MenuA2::Hairline);
        P.StrokeBoxF(CR.X * K, CR.Y * K, CR.W * K, CR.H * K, Fill, 2.f, Border, bFocused ? 1.5f : 1.f, BaseDepth + 2);

        // Explicit machined square checkbox: Crimson fill + crisp white checkmark when checked!
        const float CbSize = 20.f;
        const float CbX = CR.X + 12.f;
        const float CbY = CR.Y + (CR.H - CbSize) * 0.5f;
        if (bChecked)
        {
            P.BoxF(CbX * K, CbY * K, CbSize * K, CbSize * K, MenuA2::Crimson, 2.f, BaseDepth + 3);
            P.Path({
                V((CbX + 4.0f) * K, (CbY + 10.5f) * K),
                V((CbX + 8.5f) * K, (CbY + 14.5f) * K),
                V((CbX + 15.8f) * K, (CbY + 5.8f) * K)
            }, RGB(0xffffff, 1.f), 2.0f, BaseDepth + 4);
        }
        else
        {
            P.StrokeBoxF(CbX * K, CbY * K, CbSize * K, CbSize * K, MenuA2::Obsidian, 2.f, RGB(0xffffff, 0.30f), 1.f, BaseDepth + 3);
        }

        const float TitleX = CbX + CbSize + 10.f;
        const float TitleMaxW = FMath::Max(60.f, (CR.X + CR.W - 10.f) - TitleX);
        P.HudText(TitleX, CR.Y + 30.f, VehicleChipLabel(Spec), 15.f,
            bChecked ? MenuA2::InkPrimary : MenuA2::InkMute, -1, "Bold", false, BaseDepth + 3, TitleMaxW, 11.f);
    }

    // 4. LEFT PANE: 8 Driver Slots (Driver | Vehicle < > | Personality < > | Active / Reserve)
    P.HudRuleH(ContentDesignX, SlotsSecDesignY + 32.f, ContentDesignW, MenuA2::Hairline, BaseDepth + 2);
    P.HudText(ContentDesignX + 12.f, SlotsSecDesignY + 20.f, TourLoc::Pick(TEXT("DRIVER"), TEXT("\u8F66\u624B")), 13.f, MenuA2::InkMute, -1, "Bold", false, BaseDepth + 3, 180.f, 10.f);
    P.HudText(StepperCenterDesignX + StepperCenterDesignW * 0.5f, SlotsSecDesignY + 20.f, TourLoc::Pick(TEXT("VEHICLE"), TEXT("\u8D5B\u8F66")), 13.f, MenuA2::InkMute, 0, "Bold", false, BaseDepth + 3, 180.f, 10.f);
    P.HudText(PersCenterDesignX + PersCenterDesignW * 0.5f, SlotsSecDesignY + 20.f, TourLoc::Pick(TEXT("PERSONALITY"), TEXT("\u9A7E\u9A76\u98CE\u683C")), 13.f, MenuA2::InkMute, 0, "Bold", false, BaseDepth + 3, 180.f, 10.f);
    P.HudText(ContentDesignX + ContentDesignW - 12.f, SlotsSecDesignY + 20.f, TourLoc::Pick(TEXT("GRID"), TEXT("\u72B6\u6001")), 13.f, MenuA2::InkMute, +1, "Bold", false, BaseDepth + 3, 100.f, 10.f);

    const FPanel ArrowP{P.Geo, P.List, P.Z + BaseDepth + 4};
    for (int32 I = 0; I < TourMenu::MaxGridCars; ++I)
    {
        const FTourHudRect RR = ComputeSlotRowRectDesign(I);
        const FTourHudRect PrevR = ComputeSlotPrevRectDesign(I);
        const FTourHudRect CentR = ComputeSlotCenterRectDesign(I);
        const FTourHudRect NextR = ComputeSlotNextRectDesign(I);
        const FTourHudRect PPrevR = ComputeSlotPersPrevRectDesign(I);
        const FTourHudRect PCentR = ComputeSlotPersCenterRectDesign(I);
        const FTourHudRect PNextR = ComputeSlotPersNextRectDesign(I);

        const bool bInspected = (I == InspectedSlot);
        const bool bRowFocused = (St.Zone == EZone::Slots && bInspected);
        const bool bActiveSlot = (I < ActiveAi);
        const ETourVehicleId SlotVehId = TourMenu::ResolveAIVehicleSlot(M, I);
        const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::ByKind(SlotVehId);
        const TourAI::EDriverArchetype SlotArch = S.GetEffectiveAiArchetype(I);
        const bool bSlotCustomDna = S.IsAiSlotCustomPersonality(I);

        if (bInspected)
        {
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, RGB(0x1a2230, 0.96f), BaseDepth + 2);
            P.HudBox(RR.X, RR.Y, 4.f, RR.H, MenuA2::Crimson, BaseDepth + 4);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, MenuA2::Hairline2, BaseDepth + 3);
        }
        else
        {
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, (I % 2 == 1) ? RGB(0xffffff, 0.025f) : RGB(0xffffff, 0.012f), BaseDepth + 2);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, RGB(0xffffff, 0.07f), BaseDepth + 2);
        }

        // Driver # and localized name
        const float RowTextY = RR.Y + 45.f;
        P.HudText(RR.X + 16.f, RowTextY, FString::Printf(TEXT("AI %02d"), I + 1), 14.f,
            bActiveSlot ? MenuA2::Brass : MenuA2::InkMute, -1, "Bold", true, BaseDepth + 3, 56.f, 11.f);
        P.HudText(RR.X + 78.f, RowTextY, SlotLocalizedDriverName(I), 16.f,
            bActiveSlot ? MenuA2::InkPrimary : MenuA2::InkMute, -1, bInspected ? "Bold" : "Regular", false, BaseDepth + 3, 152.f, 11.5f);

        // Vehicle stepper (< Vehicle >)
        const C BoxFill = MenuA2::Surface;
        const C BoxBorder = bRowFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2;
        P.StrokeBoxF(PrevR.X * K, PrevR.Y * K, (NextR.X + NextR.W - PrevR.X) * K, PrevR.H * K, BoxFill, 2.f, BoxBorder, 1.f, BaseDepth + 3);
        ArrowP.Arrow((PrevR.X + PrevR.W * 0.5f) * K, (PrevR.Y + PrevR.H * 0.5f) * K, -1, bRowFocused ? MenuA2::InkPrimary : MenuA2::InkSub);
        P.HudText(CentR.X + CentR.W * 0.5f, CentR.Y + 28.f, VehicleSlotLabel(Spec), 15.f,
            bActiveSlot ? MenuA2::InkPrimary : MenuA2::InkSub, 0, "Bold", false, BaseDepth + 4, CentR.W - 8.f, 11.f);
        ArrowP.Arrow((NextR.X + NextR.W * 0.5f) * K, (NextR.Y + NextR.H * 0.5f) * K, 1, bRowFocused ? MenuA2::InkPrimary : MenuA2::InkSub);

        // Personality stepper (< Archetype >)
        P.StrokeBoxF(PPrevR.X * K, PPrevR.Y * K, (PNextR.X + PNextR.W - PPrevR.X) * K, PPrevR.H * K, BoxFill, 2.f, MenuA2::Hairline2, 1.f, BaseDepth + 3);
        ArrowP.Arrow((PPrevR.X + PPrevR.W * 0.5f) * K, (PPrevR.Y + PPrevR.H * 0.5f) * K, -1, MenuA2::InkSub);
        const FString PersLbl = bSlotCustomDna ? FString(TourLoc::AiCustomTag()) : FString(TourLoc::AiArchetypeName(SlotArch));
        P.HudText(PCentR.X + PCentR.W * 0.5f, PCentR.Y + 28.f, PersLbl, 14.5f,
            bSlotCustomDna ? MenuA2::SteelBlueHi : (bActiveSlot ? MenuA2::InkPrimary : MenuA2::InkSub),
            0, "Bold", false, BaseDepth + 4, PCentR.W - 8.f, 10.5f);
        ArrowP.Arrow((PNextR.X + PNextR.W * 0.5f) * K, (PNextR.Y + PNextR.H * 0.5f) * K, 1, MenuA2::InkSub);

        // Active (出赛) vs Reserve (候补) Status Badge
        const float BadgeW = 86.f;
        const float BadgeH = 28.f;
        const float BadgeX = RR.X + RR.W - BadgeW - 10.f;
        const float BadgeY = RR.Y + (RR.H - BadgeH) * 0.5f;
        const C StFill = bActiveSlot ? ScaleAlpha(MenuA2::OnlineEmerald, 0.14f) : RGB(0xffffff, 0.05f);
        const C StBorder = bActiveSlot ? ScaleAlpha(MenuA2::OnlineEmerald, 0.36f) : MenuA2::Hairline;
        const C StInk = bActiveSlot ? MenuA2::EmeraldText : MenuA2::InkMute;
        P.StrokeBoxF(BadgeX * K, BadgeY * K, BadgeW * K, BadgeH * K, StFill, 2.f, StBorder, 1.f, BaseDepth + 3);
        P.HudText(BadgeX + BadgeW * 0.5f, BadgeY + 19.5f,
            bActiveSlot ? TourLoc::Pick(TEXT("ACTIVE"), TEXT("\u51FA\u8D5B")) : TourLoc::Pick(TEXT("RESERVE"), TEXT("\u5019\u8865")),
            13.f, StInk, 0, "Bold", false, BaseDepth + 4, BadgeW - 8.f, 10.f);
    }

    // =========================================================================
    // 5. RIGHT PANE: DRIVER DNA INSPECTOR + TRANSLUCENT STEEL-BLUE 6-AXIS RADAR
    // =========================================================================
    {
        const float PX = RightPaneDesignX;
        const float PY = SlotsSecDesignY;
        const float PW = RightPaneDesignW;
        const float PH = 730.f;
        P.StrokeBoxF(PX * K, PY * K, PW * K, PH * K, MenuA2::CardBg, 2.f, MenuA2::Hairline, 1.f, BaseDepth + 2);

        const TourAI::EDriverArchetype Arch = S.GetEffectiveAiArchetype(InspectedSlot);
        const bool bIsCustom = S.IsAiSlotCustomPersonality(InspectedSlot);
        const bool bIsDefault = S.IsAiSlotDefaultPersonality(InspectedSlot);
        const TourAI::FDriverDNA DNA = S.GetEffectiveAiDriverDNA(InspectedSlot);

        // Driver Header
        P.HudText(PX + 20.f, InspectorHeaderY + 24.f,
            FString::Printf(TEXT("AI %02d  \u00B7  %s"), InspectedSlot + 1, *SlotInspectorHeaderName(InspectedSlot)),
            20.f, MenuA2::InkPrimary, -1, "Bold", false, BaseDepth + 4, 490.f, 14.f);

        const FTourHudRect ResetR = ComputeInspectorResetRectDesign();
        P.StrokeBoxF(ResetR.X * K, ResetR.Y * K, ResetR.W * K, ResetR.H * K,
            MenuA2::Surface, 2.f, bIsDefault ? MenuA2::Hairline : MenuA2::Hairline2, 1.f, BaseDepth + 3);
        P.HudText(ResetR.X + ResetR.W * 0.5f, ResetR.Y + 23.f, InspectorResetLabel(), 13.f,
            bIsDefault ? MenuA2::InkMute : MenuA2::InkSub, 0, "Bold", false, BaseDepth + 4, ResetR.W - 12.f, 10.f);

        // Archetype Tag + Tactical Bio (left 2px Brass bar)
        const float BioY = InspectorHeaderY + 40.f;
        P.HudBox(PX + 20.f, BioY, PW - 40.f, 54.f, RGB(0xffffff, 0.035f), BaseDepth + 3);
        P.HudBox(PX + 20.f, BioY, 3.f, 54.f, MenuA2::Brass, BaseDepth + 4);
        const FString ArchHead = bIsCustom
            ? FString::Printf(TEXT("%s  \u00B7  %s"), TourLoc::AiCustomTag(), TourLoc::AiArchetypeName(Arch))
            : FString::Printf(TEXT("%s  \u00B7  %s"), TourLoc::AiArchetypeName(Arch), TourLoc::AiArchetypeShortTag(Arch));
        P.HudText(PX + 34.f, BioY + 20.f, ArchHead, 13.5f, MenuA2::Brass, -1, "Bold", false, BaseDepth + 4, PW - 64.f, 10.5f);
        const TCHAR* SummaryStr = bIsCustom ? TourLoc::AiCustomSummary() : TourLoc::AiArchetypeSummary(Arch);
        P.HudText(PX + 34.f, BioY + 42.f, SummaryStr, 13.f, MenuA2::InkSub, -1, "Regular", false, BaseDepth + 4, PW - 64.f, 10.f);

        // Translucent Steel-Blue 6-Axis Radar Chart (never solid orange eating grid!)
        const FTourHudRect RadarR = ComputeInspectorRadarRectDesign();
        const int32 HighlightAxis = (St.Zone == EZone::InspectorAxes) ? St.AxisIndex : INDEX_NONE;
        TourAiRadar::PaintRadarOnPanel(P, RadarR.X, RadarR.Y, RadarR.W, RadarR.H, DNA, MenuA2::SteelBlue, HighlightAxis, BaseDepth + 3);

        // Archetype Preset Stepper
        const bool bPresetFocused = (St.Zone == EZone::InspectorPreset);
        const FTourHudRect PrPrevR = ComputeInspectorPresetPrevRectDesign();
        const FTourHudRect PrCentR = ComputeInspectorPresetCenterRectDesign();
        const FTourHudRect PrNextR = ComputeInspectorPresetNextRectDesign();
        P.HudText(PX + 20.f, InspectorPresetY + 26.f, InspectorPresetLabel(), 14.f,
            bPresetFocused ? MenuA2::InkPrimary : MenuA2::InkSub, -1, "Bold", false, BaseDepth + 4, 106.f, 10.5f);
        const C PrBorder = bPresetFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2;
        P.StrokeBoxF(PrPrevR.X * K, PrPrevR.Y * K, (PrNextR.X + PrNextR.W - PrPrevR.X) * K, PrPrevR.H * K,
            MenuA2::Surface, 2.f, PrBorder, bPresetFocused ? 1.4f : 1.f, BaseDepth + 3);
        ArrowP.Arrow((PrPrevR.X + PrPrevR.W * 0.5f) * K, (PrPrevR.Y + PrPrevR.H * 0.5f) * K, -1, bPresetFocused ? MenuA2::InkPrimary : MenuA2::InkSub);
        P.HudText(PrCentR.X + PrCentR.W * 0.5f, PrCentR.Y + 25.f, ArchHead, 14.5f, MenuA2::InkPrimary, 0, "Bold", false, BaseDepth + 4, PrCentR.W - 14.f, 10.5f);
        ArrowP.Arrow((PrNextR.X + PrNextR.W * 0.5f) * K, (PrNextR.Y + PrNextR.H * 0.5f) * K, 1, bPresetFocused ? MenuA2::InkPrimary : MenuA2::InkSub);

        // 6 DNA Axis Fine-Tune Bars (Axis 0 = TRUE BIPOLAR U/V centered at 0.00; Axes 1..5 = [0..100%])
        for (int32 A = 0; A < TourAiRadar::AxisCount; ++A)
        {
            const FTourHudRect RowR = ComputeInspectorAxisRowRectDesign(A);
            const FTourHudRect MinR = ComputeInspectorAxisMinusRectDesign(A);
            const FTourHudRect BarR = ComputeInspectorAxisBarRectDesign(A);
            const FTourHudRect PlsR = ComputeInspectorAxisPlusRectDesign(A);
            const bool bAxisFocused = (St.Zone == EZone::InspectorAxes && St.AxisIndex == A);
            const float Norm = TourAiRadar::NormalizeAxisValue(DNA, A);

            if (bAxisFocused)
            {
                P.HudBox(RowR.X - 6.f, RowR.Y, RowR.W + 12.f, RowR.H, RGB(0xffffff, 0.045f), BaseDepth + 2);
                P.HudBox(RowR.X - 6.f, RowR.Y, 3.f, RowR.H, MenuA2::Crimson, BaseDepth + 4);
            }

            P.HudText(RowR.X + 2.f, RowR.Y + 24.f, TourLoc::AiDnaAxisLabel(A), 14.f,
                bAxisFocused ? MenuA2::InkPrimary : MenuA2::InkSub, -1, "Bold", false, BaseDepth + 4, 142.f, 10.5f);

            // [-] Stepper button
            P.StrokeBoxF(MinR.X * K, MinR.Y * K, MinR.W * K, MinR.H * K, MenuA2::Surface, 2.f,
                bAxisFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, 1.f, BaseDepth + 3);
            P.HudText(MinR.X + MinR.W * 0.5f, MinR.Y + 20.5f, TEXT("\u2212"), 16.f, MenuA2::InkPrimary, 0, "Bold", false, BaseDepth + 4, 24.f, 12.f);

            // Track area
            const float TrackInset = (A == 0) ? 22.f : 6.f;
            const float TrackX = BarR.X + TrackInset;
            const float TrackW = BarR.W - TrackInset * 2.f;
            const float TrackY = BarR.Y + 11.f;
            const float TrackH = 8.f;

            P.HudBox(TrackX, TrackY, TrackW, TrackH, RGB(0xffffff, 0.14f), BaseDepth + 3);
            if (A == 0)
            {
                // Explicit U (left, Steel Blue) and V (right, Warm Coral) end caps + true bipolar fill from 0.00!
                P.HudText(BarR.X + 9.f, BarR.Y + 20.f, TEXT("U"), 13.f, MenuA2::SteelBlue, 0, "Bold", false, BaseDepth + 4, 18.f, 10.f);
                P.HudText(BarR.X + BarR.W - 9.f, BarR.Y + 20.f, TEXT("V"), 13.f, MenuA2::WarmCoral, 0, "Bold", false, BaseDepth + 4, 18.f, 10.f);

                const float MidX = TrackX + TrackW * 0.5f;
                const float Vu = float(FMath::Clamp(DNA.LineStyleVU, -1.0, 1.0));
                if (Vu > 0.005f)
                {
                    P.HudBox(MidX, TrackY, (TrackW * 0.5f) * Vu, TrackH, MenuA2::WarmCoral, BaseDepth + 4);
                }
                else if (Vu < -0.005f)
                {
                    const float FillW = (TrackW * 0.5f) * (-Vu);
                    P.HudBox(MidX - FillW, TrackY, FillW, TrackH, MenuA2::SteelBlue, BaseDepth + 4);
                }
                // Crisp center 0.00 reference line
                P.HudBox(MidX - 1.f, TrackY - 5.f, 2.f, TrackH + 10.f, RGB(0xffffff, 0.62f), BaseDepth + 5);
                // Ceramic thumb
                const float ThumbX = TrackX + TrackW * Norm;
                P.HudBox(ThumbX - 3.5f, TrackY - 5.f, 7.f, TrackH + 10.f, MenuA2::InkPrimary, BaseDepth + 6);
            }
            else
            {
                const float FillW = TrackW * Norm;
                if (FillW > 0.5f)
                {
                    P.HudBox(TrackX, TrackY, FillW, TrackH, bAxisFocused ? MenuA2::CrimsonHi : MenuA2::SteelBlue, BaseDepth + 4);
                }
                const float ThumbX = TrackX + FillW;
                P.HudBox(ThumbX - 3.5f, TrackY - 5.f, 7.f, TrackH + 10.f, MenuA2::InkPrimary, BaseDepth + 6);
            }

            // [+] Stepper button
            P.StrokeBoxF(PlsR.X * K, PlsR.Y * K, PlsR.W * K, PlsR.H * K, MenuA2::Surface, 2.f,
                bAxisFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, 1.f, BaseDepth + 3);
            P.HudText(PlsR.X + PlsR.W * 0.5f, PlsR.Y + 20.5f, TEXT("+"), 16.f, MenuA2::InkPrimary, 0, "Bold", false, BaseDepth + 4, 24.f, 12.f);

            // Right-aligned tabular numeric readout
            C ValCol = MenuA2::InkPrimary;
            if (A == 0)
            {
                if (DNA.LineStyleVU > 0.05) ValCol = MenuA2::WarmCoral;
                else if (DNA.LineStyleVU < -0.05) ValCol = MenuA2::SteelBlueHi;
            }
            P.HudText(RowR.X + RowR.W, RowR.Y + 24.f, TourAiRadar::FormatAxisValue(DNA, A), 14.f, ValCol, +1, "Bold", true, BaseDepth + 4, 100.f, 10.5f);
        }
    }

    // 6. Bottom Single-Device Input Footer (matching Home/Garage/Circuit)
    const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildAILineupFooterItems(InputDev);
    TourInput::DrawPromptStripSlate(P, FooterItems, MenuA2::ContentLeftX, 868.f, 1260.f, MenuA2::InkSub, 11.5f, 0.84f, 22.f, false, false, 10);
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
    if (Hit.Kind == EHitKind::None || Hit.Kind == EHitKind::OutsideScrim) return false;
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
    else if ((Hit.Kind == EHitKind::SlotPrev || Hit.Kind == EHitKind::SlotCenter || Hit.Kind == EHitKind::SlotNext ||
              Hit.Kind == EHitKind::SlotRowSelect || Hit.Kind == EHitKind::SlotPersPrev ||
              Hit.Kind == EHitKind::SlotPersCenter || Hit.Kind == EHitKind::SlotPersNext) && Hit.Index >= 0)
    {
        Car.AILineupOverlay.Zone = EZone::Slots;
        Car.AILineupOverlay.SlotIndex = Hit.Index;
    }
    else if (Hit.Kind == EHitKind::InspectorPresetPrev || Hit.Kind == EHitKind::InspectorPresetNext ||
             Hit.Kind == EHitKind::InspectorReset)
    {
        Car.AILineupOverlay.Zone = EZone::InspectorPreset;
    }
    else if ((Hit.Kind == EHitKind::InspectorAxisMinus || Hit.Kind == EHitKind::InspectorAxisBar ||
              Hit.Kind == EHitKind::InspectorAxisPlus) && Hit.Index >= 0)
    {
        Car.AILineupOverlay.Zone = EZone::InspectorAxes;
        Car.AILineupOverlay.AxisIndex = Hit.Index;
    }
}
}

namespace TourAiRadar
{
namespace
{
    static constexpr TourAI::EDriverArchetype PresetOrder[TourAI::DriverArchetypeCount] = {
        TourAI::EDriverArchetype::PrecisionPace,
        TourAI::EDriverArchetype::ApexHunter,
        TourAI::EDriverArchetype::DefensiveWall,
        TourAI::EDriverArchetype::QualifyingCharger,
        TourAI::EDriverArchetype::TireWhisperer,
        TourAI::EDriverArchetype::SwitchbackArtist,
        TourAI::EDriverArchetype::Balanced,
        TourAI::EDriverArchetype::Opportunist
    };

    inline double SafeFinite(double V, double Fallback)
    {
        return FMath::IsFinite(V) ? V : Fallback;
    }

    void PaintRadarLocal(
        const FGeometry& Geo,
        FSlateWindowElementList& List,
        int32 BaseLayer,
        const FVector2D& CenterSlate,
        float OuterRadiusSlate,
        float ContainerLeftSlate,
        float ContainerTopSlate,
        float ContainerWSlate,
        float ContainerHSlate,
        const TourAI::FDriverDNA& DNA,
        FLinearColor /*AccentColor*/,
        int32 HighlightAxisIndex)
    {
        using namespace TourUI;
        const FPanel P{Geo, List, BaseLayer};
        constexpr float K = TourHudLayout::DesignToSlate;
        const float InvK = 1.f / K;

        // Scheme A2: crisp translucent Steel-Blue radar (#5AA9E6) — never solid orange eating grid!
        const C RadarFillCol = MenuA2::SteelBlue;
        const C RadarStrokeCol = MenuA2::SteelBlueHi;

        static constexpr float RingFracs[RingCount] = {0.25f, 0.50f, 0.75f, 1.00f};
        static constexpr float RingAlphas[RingCount] = {0.09f, 0.14f, 0.13f, 0.24f};
        for (int32 R = 0; R < RingCount; ++R)
        {
            TArray<FVector2D> RingPts;
            ComputeRingVertices(CenterSlate, OuterRadiusSlate, RingFracs[R], RingPts);
            P.Path(MoveTemp(RingPts), RGB(0xffffff, RingAlphas[R]), (R == RingCount - 1) ? 1.2f : 1.0f, 1);
        }

        for (int32 I = 0; I < AxisCount; ++I)
        {
            const FVector2D OuterPt = ComputeVertex(CenterSlate, OuterRadiusSlate, I, 1.0f);
            const bool bHotAxis = (I == HighlightAxisIndex);
            P.Path({CenterSlate, OuterPt},
                bHotAxis ? ScaleAlpha(MenuA2::CrimsonHi, 0.70f) : RGB(0xffffff, 0.13f),
                bHotAxis ? 1.5f : 1.0f, 1);
        }

        // Subtle Balanced reference ring
        {
            const TourAI::FDriverDNA Baseline = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced);
            TArray<FVector2D> BaseVerts;
            ComputeDataPolygon(Baseline, CenterSlate, OuterRadiusSlate, BaseVerts);
            if (BaseVerts.Num() == AxisCount)
            {
                const FVector2D FirstBase = BaseVerts[0];
                BaseVerts.Add(FirstBase);
                P.Path(MoveTemp(BaseVerts), RGB(0xffffff, 0.16f), 1.0f, 2);
            }
        }

        // Translucent Steel-Blue polygon fill + crisp perimeter + highlighted vertex nodes
        TArray<FVector2D> DataVerts;
        ComputeDataPolygon(DNA, CenterSlate, OuterRadiusSlate, DataVerts);
        if (DataVerts.Num() == AxisCount)
        {
            if (FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer())
            {
                const FSlateBrush* WhiteBrush = FCoreStyle::Get().GetBrush("WhiteBrush");
                const FSlateResourceHandle ResourceHandle = WhiteBrush
                    ? FSlateApplication::Get().GetRenderer()->GetResourceHandle(*WhiteBrush)
                    : FSlateResourceHandle();
                const FSlateRenderTransform& RenderTx = Geo.GetAccumulatedRenderTransform();
                TArray<FSlateVertex> Verts;
                Verts.Reserve(AxisCount + 1);
                TArray<SlateIndex> Indices;
                Indices.Reserve(AxisCount * 3);

                const FColor CenterCol = ScaleAlpha(RadarFillCol, 0.14f).ToFColor(true);
                const FColor EdgeCol = ScaleAlpha(RadarFillCol, 0.30f).ToFColor(true);

                Verts.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(
                    RenderTx, FVector2f(float(CenterSlate.X), float(CenterSlate.Y)),
                    FVector2f(0.5f, 0.5f), CenterCol));
                for (int32 I = 0; I < AxisCount; ++I)
                {
                    Verts.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(
                        RenderTx, FVector2f(float(DataVerts[I].X), float(DataVerts[I].Y)),
                        FVector2f(0.5f, 0.5f), EdgeCol));
                }
                for (int32 I = 0; I < AxisCount; ++I)
                {
                    const SlateIndex A = SlateIndex(1 + I);
                    const SlateIndex B = SlateIndex(1 + ((I + 1) % AxisCount));
                    Indices.Add(0);
                    Indices.Add(A);
                    Indices.Add(B);
                }
                FSlateDrawElement::MakeCustomVerts(
                    List, BaseLayer + 3, ResourceHandle, Verts, Indices, nullptr, 0, 0);
            }

            TArray<FVector2D> Perimeter = DataVerts;
            Perimeter.Add(DataVerts[0]);
            P.Path(MoveTemp(Perimeter), RadarStrokeCol, 1.9f, 4);

            for (int32 I = 0; I < AxisCount; ++I)
            {
                const bool bHotAxis = (I == HighlightAxisIndex);
                const C NodeCol = bHotAxis ? MenuA2::CrimsonHi : ((I == 0) ? MenuA2::Brass : RadarStrokeCol);
                P.CircleFill(float(DataVerts[I].X), float(DataVerts[I].Y), bHotAxis ? 5.2f : 4.2f, MenuA2::Obsidian, 5);
                P.CircleFill(float(DataVerts[I].X), float(DataVerts[I].Y), bHotAxis ? 3.4f : 2.8f, NodeCol, 6);
            }
        }

        // Vertex labels + live numeric values next to every axis vertex
        const float CxD = float(CenterSlate.X) * InvK;
        const float CyD = float(CenterSlate.Y) * InvK;
        const float OuterRD = OuterRadiusSlate * InvK;
        const float LeftBoundD = (ContainerLeftSlate + 6.f) * InvK;
        const float RightBoundD = (ContainerLeftSlate + ContainerWSlate - 6.f) * InvK;

        for (int32 I = 0; I < AxisCount; ++I)
        {
            const bool bHotAxis = (I == HighlightAxisIndex);
            const FVector2D OuterD = ComputeVertex(FVector2D(CxD, CyD), OuterRD, I, 1.0f);
            const FString LabelStr(TourLoc::AiDnaAxisLabel(I));
            const FString ValueStr = FormatAxisValue(DNA, I);

            C ValCol = bHotAxis ? MenuA2::CrimsonHi : MenuA2::InkPrimary;
            if (I == 0)
            {
                const double Vu = SafeFinite(DNA.LineStyleVU, 0.0);
                if (Vu > 0.05) ValCol = MenuA2::WarmCoral;
                else if (Vu < -0.05) ValCol = MenuA2::SteelBlueHi;
                else ValCol = MenuA2::Brass;
            }
            const C LabelCol = bHotAxis ? MenuA2::InkPrimary : MenuA2::InkSub;

            float TextX = float(OuterD.X);
            float LabelBaseY = float(OuterD.Y);
            float ValueBaseY = float(OuterD.Y);
            int Align = 0;
            float MaxW = 190.f;

            switch (I)
            {
            case 0:
                TextX = CxD;
                LabelBaseY = float(OuterD.Y) - 24.f;
                ValueBaseY = float(OuterD.Y) - 7.f;
                Align = 0;
                break;
            case 1:
                TextX = float(OuterD.X) + 14.f;
                LabelBaseY = float(OuterD.Y) - 2.f;
                ValueBaseY = float(OuterD.Y) + 16.f;
                Align = -1;
                MaxW = FMath::Max(80.f, RightBoundD - TextX);
                break;
            case 2:
                TextX = float(OuterD.X) + 14.f;
                LabelBaseY = float(OuterD.Y) - 2.f;
                ValueBaseY = float(OuterD.Y) + 16.f;
                Align = -1;
                MaxW = FMath::Max(80.f, RightBoundD - TextX);
                break;
            case 3:
                TextX = CxD;
                LabelBaseY = float(OuterD.Y) + 19.f;
                ValueBaseY = float(OuterD.Y) + 37.f;
                Align = 0;
                break;
            case 4:
                TextX = float(OuterD.X) - 14.f;
                LabelBaseY = float(OuterD.Y) - 2.f;
                ValueBaseY = float(OuterD.Y) + 16.f;
                Align = +1;
                MaxW = FMath::Max(80.f, TextX - LeftBoundD);
                break;
            case 5:
            default:
                TextX = float(OuterD.X) - 14.f;
                LabelBaseY = float(OuterD.Y) - 2.f;
                ValueBaseY = float(OuterD.Y) + 16.f;
                Align = +1;
                MaxW = FMath::Max(80.f, TextX - LeftBoundD);
                break;
            }

            P.HudText(TextX, LabelBaseY, LabelStr, 13.f, LabelCol, Align, "Bold", false, 6, MaxW, 10.f);
            P.HudText(TextX, ValueBaseY, ValueStr, 13.f, ValCol, Align, "Bold", true, 6, MaxW, 10.f);
        }
    }
}

TourAI::EDriverArchetype ArchetypeByOrderIndex(int32 OrderIndex)
{
    const int32 Mod = ((OrderIndex % TourAI::DriverArchetypeCount) + TourAI::DriverArchetypeCount) % TourAI::DriverArchetypeCount;
    return PresetOrder[Mod];
}

int32 ArchetypeOrderIndex(TourAI::EDriverArchetype Archetype)
{
    for (int32 I = 0; I < TourAI::DriverArchetypeCount; ++I)
    {
        if (PresetOrder[I] == Archetype) return I;
    }
    return 0;
}

TourAI::EDriverArchetype StepArchetype(TourAI::EDriverArchetype Current, int32 Delta)
{
    return ArchetypeByOrderIndex(ArchetypeOrderIndex(Current) + Delta);
}

float AxisAngleRad(int32 AxisIndex)
{
    const int32 SafeIdx = ((AxisIndex % AxisCount) + AxisCount) % AxisCount;
    const float Deg = -90.f + float(SafeIdx) * 60.f;
    return FMath::DegreesToRadians(Deg);
}

FVector2D AxisUnitVector(int32 AxisIndex)
{
    const float Rad = AxisAngleRad(AxisIndex);
    return FVector2D(FMath::Cos(Rad), FMath::Sin(Rad));
}

double GetAxisRawValue(const TourAI::FDriverDNA& DNA, int32 AxisIndex)
{
    switch (AxisIndex)
    {
    case 0:  return FMath::Clamp(SafeFinite(DNA.LineStyleVU, 0.0), -1.0, 1.0);
    case 1:  return FMath::Clamp(SafeFinite(DNA.BrakeAggression, 0.68), 0.0, 1.0);
    case 2:  return FMath::Clamp(SafeFinite(DNA.RacecraftBoldness, 0.70), 0.0, 1.0);
    case 3:  return FMath::Clamp(SafeFinite(DNA.DefenseCommitment, 0.65), 0.0, 1.0);
    case 4:  return FMath::Clamp(SafeFinite(DNA.PressureComposure, 0.85), 0.0, 1.0);
    case 5:  return FMath::Clamp(SafeFinite(DNA.TireManagement, 0.75), 0.0, 1.0);
    default: return 0.0;
    }
}

void SetAxisRawValue(TourAI::FDriverDNA& DNA, int32 AxisIndex, double RawValue)
{
    switch (AxisIndex)
    {
    case 0:  DNA.LineStyleVU = FMath::Clamp(SafeFinite(RawValue, 0.0), -1.0, 1.0); break;
    case 1:  DNA.BrakeAggression = FMath::Clamp(SafeFinite(RawValue, 0.68), 0.0, 1.0); break;
    case 2:  DNA.RacecraftBoldness = FMath::Clamp(SafeFinite(RawValue, 0.70), 0.0, 1.0); break;
    case 3:  DNA.DefenseCommitment = FMath::Clamp(SafeFinite(RawValue, 0.65), 0.0, 1.0); break;
    case 4:  DNA.PressureComposure = FMath::Clamp(SafeFinite(RawValue, 0.85), 0.0, 1.0); break;
    case 5:  DNA.TireManagement = FMath::Clamp(SafeFinite(RawValue, 0.75), 0.0, 1.0); break;
    default: break;
    }
}

double AxisStepSize(int32 AxisIndex)
{
    return (AxisIndex == 0) ? 0.10 : 0.05;
}

float NormalizeAxisValue(const TourAI::FDriverDNA& DNA, int32 AxisIndex)
{
    const double Raw = GetAxisRawValue(DNA, AxisIndex);
    if (AxisIndex == 0)
    {
        return FMath::Clamp(float(0.5 + 0.5 * Raw), 0.f, 1.f);
    }
    return FMath::Clamp(float(Raw), 0.f, 1.f);
}

FVector2D ComputeVertex(const FVector2D& Center, float OuterRadius, int32 AxisIndex, float NormalizedRadius)
{
    const float SafeR = FMath::Max(0.f, OuterRadius) * FMath::Clamp(NormalizedRadius, 0.f, 1.f);
    const FVector2D Unit = AxisUnitVector(AxisIndex);
    return Center + Unit * double(SafeR);
}

void ComputeRingVertices(const FVector2D& Center, float OuterRadius, float RingFraction, TArray<FVector2D>& OutClosedLoop)
{
    OutClosedLoop.Reset();
    OutClosedLoop.Reserve(AxisCount + 1);
    const float Frac = FMath::Clamp(RingFraction, 0.f, 1.f);
    for (int32 I = 0; I < AxisCount; ++I)
    {
        OutClosedLoop.Add(ComputeVertex(Center, OuterRadius, I, Frac));
    }
    if (!OutClosedLoop.IsEmpty())
    {
        const FVector2D FirstPt = OutClosedLoop[0];
        OutClosedLoop.Add(FirstPt);
    }
}

void ComputeDataPolygon(const TourAI::FDriverDNA& DNA, const FVector2D& Center, float OuterRadius, TArray<FVector2D>& OutVertices)
{
    OutVertices.Reset();
    OutVertices.Reserve(AxisCount);
    for (int32 I = 0; I < AxisCount; ++I)
    {
        OutVertices.Add(ComputeVertex(Center, OuterRadius, I, NormalizeAxisValue(DNA, I)));
    }
}

FString FormatLineStyleValue(double LineStyleVU)
{
    const double Clamped = FMath::Clamp(SafeFinite(LineStyleVU, 0.0), -1.0, 1.0);
    if (Clamped >= 0.05)
    {
        return FString::Printf(TEXT("V +%.2f"), Clamped);
    }
    if (Clamped <= -0.05)
    {
        return FString::Printf(TEXT("U %.2f"), Clamped);
    }
    return FString(TEXT("STD 0.00"));
}

FString FormatAxisValue(const TourAI::FDriverDNA& DNA, int32 AxisIndex)
{
    if (AxisIndex == 0)
    {
        return FormatLineStyleValue(DNA.LineStyleVU);
    }
    const int32 Pct = FMath::Clamp(FMath::RoundToInt(NormalizeAxisValue(DNA, AxisIndex) * 100.f), 0, 100);
    return FString::Printf(TEXT("%d%%"), Pct);
}

FLinearColor ArchetypeAccentColor(TourAI::EDriverArchetype Archetype, bool bIsCustom)
{
    using namespace TourUI;
    if (bIsCustom)
    {
        return MenuA2::SteelBlueHi;
    }
    switch (Archetype)
    {
    case TourAI::EDriverArchetype::ApexHunter:        return MenuA2::WarmCoral;
    case TourAI::EDriverArchetype::PrecisionPace:     return MenuA2::SteelBlue;
    case TourAI::EDriverArchetype::DefensiveWall:     return MenuA2::CrimsonHi;
    case TourAI::EDriverArchetype::QualifyingCharger: return MenuA2::Brass;
    case TourAI::EDriverArchetype::TireWhisperer:     return MenuA2::OnlineEmerald;
    case TourAI::EDriverArchetype::SwitchbackArtist:  return MenuA2::WarnAmber;
    case TourAI::EDriverArchetype::Opportunist:       return MenuA2::SteelBlueHi;
    case TourAI::EDriverArchetype::Balanced:
    default:                                          return MenuA2::SteelBlue;
    }
}

void PaintRadarOnPanel(
    const TourUI::FPanel& Panel,
    float DesignX,
    float DesignY,
    float DesignW,
    float DesignH,
    const TourAI::FDriverDNA& DNA,
    FLinearColor AccentColor,
    int32 HighlightAxisIndex,
    int32 BaseDepth)
{
    constexpr float K = TourHudLayout::DesignToSlate;
    const float LeftS = DesignX * K;
    const float TopS = DesignY * K;
    const float WS = DesignW * K;
    const float HS = DesignH * K;
    const FVector2D CenterS(LeftS + WS * 0.5f, TopS + HS * 0.5f - 4.f * K);
    const float MaxRadiusH = FMath::Max(20.f, (DesignH * 0.5f - 46.f)) * K;
    const float MaxRadiusW = FMath::Max(20.f, (DesignW * 0.5f - 180.f) / 0.8660254f) * K;
    const float OuterRadiusS = FMath::Min(MaxRadiusH, MaxRadiusW);

    PaintRadarLocal(
        Panel.Geo, Panel.List, Panel.Z + BaseDepth,
        CenterS, OuterRadiusS, LeftS, TopS, WS, HS,
        DNA, AccentColor, HighlightAxisIndex);
}
}

void STourAiRadarChart::Construct(const FArguments& InArgs)
{
    DriverDNAAttr = InArgs._DriverDNA;
    AccentColorAttr = InArgs._AccentColor;
    HighlightAxisAttr = InArgs._HighlightAxisIndex;
    WidgetDesiredSize = InArgs._DesiredSize;
}

void STourAiRadarChart::SetDriverDNA(const TourAI::FDriverDNA& InDNA) { DriverDNAAttr = InDNA; }
void STourAiRadarChart::SetAccentColor(const FLinearColor& InColor) { AccentColorAttr = InColor; }
void STourAiRadarChart::SetHighlightAxisIndex(int32 InAxisIndex) { HighlightAxisAttr = InAxisIndex; }
FVector2D STourAiRadarChart::ComputeDesiredSize(float /*LayoutScaleMultiplier*/) const { return WidgetDesiredSize; }

int32 STourAiRadarChart::OnPaint(
    const FPaintArgs& /*Args*/,
    const FGeometry& AllottedGeometry,
    const FSlateRect& /*MyCullingRect*/,
    FSlateWindowElementList& OutDrawElements,
    int32 LayerId,
    const FWidgetStyle& /*InWidgetStyle*/,
    bool /*bParentEnabled*/) const
{
    const FVector2D LocalSize = AllottedGeometry.GetLocalSize();
    const float W = float(LocalSize.X);
    const float H = float(LocalSize.Y);
    if (W <= 4.f || H <= 4.f) return LayerId;

    constexpr float K = TourHudLayout::DesignToSlate;
    const TourUI::FPanel Panel{AllottedGeometry, OutDrawElements, LayerId};
    TourAiRadar::PaintRadarOnPanel(
        Panel, 0.f, 0.f, W / K, H / K,
        DriverDNAAttr.Get(), AccentColorAttr.Get(), HighlightAxisAttr.Get(), 0);
    return LayerId + 8;
}
