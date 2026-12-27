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

    FString SlotLocalizedDriverName(int32 SlotIdx, const TourSettings::FTourSettings& Settings)
    {
        const int32 Num = TourRace::AiSlotRacingNumber(SlotIdx);
        const TourAI::EDriverArchetype Arch = Settings.GetEffectiveAiArchetype(SlotIdx);
        if (TourLoc::IsChinese())
        {
            return FString::Printf(TEXT("#%02d %s"), Num, TourLoc::AiArchetypeName(Arch));
        }
        return TourRace::FormatAiSlotDisplayName(SlotIdx, Arch, Settings.IsAiSlotDefaultPersonality(SlotIdx));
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
            if (Hit.Index >= 0 && Hit.Index < ActiveAi)
            {
                Car.AILineupOverlay.Zone = EZone::Slots;
                Car.AILineupOverlay.SlotIndex = Hit.Index;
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

        case EHitKind::SlotPersPrev:
            if (Hit.Index >= 0 && Hit.Index < ActiveAi)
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
            if (Hit.Index >= 0 && Hit.Index < ActiveAi)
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
    const int32 SafeAi = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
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
    const int32 SafeAi = FMath::Clamp(ActiveAICount, 1, TourMenu::MaxGridCars);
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
        return FTourHudRect{ContentDesignX, ActionsDesignY, 248.f, ActionsDesignH, true};
    case EAction::ResetDefault:
        return FTourHudRect{ContentDesignX + 260.f, ActionsDesignY, 204.f, ActionsDesignH, true};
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
    return FTourHudRect{StepperPrevDesignX, Row.Y + 8.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotCenterRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperCenterDesignX, Row.Y + 8.f, StepperCenterDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotNextRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{StepperNextDesignX, Row.Y + 8.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPrevRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPrevRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotCenterRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotCenterRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotNextRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotNextRectDesign(SlotIndex)); }

FTourHudRect ComputeSlotPersPrevRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{PersPrevDesignX, Row.Y + 8.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPersCenterRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{PersCenterDesignX, Row.Y + 8.f, PersCenterDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPersNextRectDesign(int32 SlotIndex)
{
    const FTourHudRect Row = ComputeSlotRowRectDesign(SlotIndex);
    if (!Row.bVisible) return {};
    return FTourHudRect{PersNextDesignX, Row.Y + 8.f, StepperBtnDesignW, StepperBtnDesignH, true};
}

FTourHudRect ComputeSlotPersPrevRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPersPrevRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotPersCenterRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPersCenterRectDesign(SlotIndex)); }
FTourHudRect ComputeSlotPersNextRectSlate(int32 SlotIndex) { return ToSlate(ComputeSlotPersNextRectDesign(SlotIndex)); }

FTourHudRect ComputeInspectorRadarRectDesign()
{
    return FTourHudRect{RightPaneDesignX, InspectorRadarY, RightPaneDesignW, InspectorRadarH, true};
}

FTourHudRect ComputeInspectorResetRectDesign()
{
    return FTourHudRect{RightPaneDesignX + RightPaneDesignW - 94.f, InspectorHeaderY + 6.f, 94.f, 30.f, true};
}

FTourHudRect ComputeInspectorResetRectSlate() { return ToSlate(ComputeInspectorResetRectDesign()); }

FTourHudRect ComputeInspectorPresetPrevRectDesign()
{
    return FTourHudRect{RightPaneDesignX + 104.f, InspectorPresetY + 1.f, 38.f, 38.f, true};
}

FTourHudRect ComputeInspectorPresetCenterRectDesign()
{
    return FTourHudRect{RightPaneDesignX + 148.f, InspectorPresetY + 1.f, 374.f, 38.f, true};
}

FTourHudRect ComputeInspectorPresetNextRectDesign()
{
    return FTourHudRect{RightPaneDesignX + 528.f, InspectorPresetY + 1.f, 38.f, 38.f, true};
}

FTourHudRect ComputeInspectorPresetPrevRectSlate() { return ToSlate(ComputeInspectorPresetPrevRectDesign()); }
FTourHudRect ComputeInspectorPresetNextRectSlate() { return ToSlate(ComputeInspectorPresetNextRectDesign()); }

FTourHudRect ComputeInspectorAxisRowRectDesign(int32 AxisIndex)
{
    if (AxisIndex < 0 || AxisIndex >= TourAiRadar::AxisCount) return {};
    return FTourHudRect{
        RightPaneDesignX,
        InspectorAxesY + float(AxisIndex) * InspectorAxisPitch,
        RightPaneDesignW,
        InspectorAxisRowH,
        true
    };
}

FTourHudRect ComputeInspectorAxisMinusRectDesign(int32 AxisIndex)
{
    const FTourHudRect R = ComputeInspectorAxisRowRectDesign(AxisIndex);
    if (!R.bVisible) return {};
    return FTourHudRect{RightPaneDesignX + 160.f, R.Y + 3.f, 34.f, 30.f, true};
}

FTourHudRect ComputeInspectorAxisBarRectDesign(int32 AxisIndex)
{
    const FTourHudRect R = ComputeInspectorAxisRowRectDesign(AxisIndex);
    if (!R.bVisible) return {};
    return FTourHudRect{RightPaneDesignX + 200.f, R.Y + 3.f, 240.f, 30.f, true};
}

FTourHudRect ComputeInspectorAxisPlusRectDesign(int32 AxisIndex)
{
    const FTourHudRect R = ComputeInspectorAxisRowRectDesign(AxisIndex);
    if (!R.bVisible) return {};
    return FTourHudRect{RightPaneDesignX + 446.f, R.Y + 3.f, 34.f, 30.f, true};
}

FTourHudRect ComputeInspectorAxisMinusRectSlate(int32 AxisIndex) { return ToSlate(ComputeInspectorAxisMinusRectDesign(AxisIndex)); }
FTourHudRect ComputeInspectorAxisBarRectSlate(int32 AxisIndex) { return ToSlate(ComputeInspectorAxisBarRectDesign(AxisIndex)); }
FTourHudRect ComputeInspectorAxisPlusRectSlate(int32 AxisIndex) { return ToSlate(ComputeInspectorAxisPlusRectDesign(AxisIndex)); }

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
        TEXT("Configure each AI opponent's car, driving archetype, and live 6-axis personality DNA"),
        TEXT("\u81EA\u5B9A\u4E49\u6BCF\u4F4D AI \u5BF9\u624B\u7684\u8F66\u578B\u3001\u9A7E\u9A76\u6027\u683C\u9884\u8BBE\u4E0E\u5B9E\u65F6\u516D\u7EF4\u96F7\u8FBE\u53C2\u6570"));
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
    return TourLoc::Pick(TEXT("PER-SLOT LINEUP & PERSONALITY"), TEXT("\u9010\u8F66\u8F66\u578B\u4E0E\u6027\u683C\u8BBE\u5B9A"));
}

const TCHAR* SlotsSectionHintLabel()
{
    return TourLoc::Pick(
        TEXT("Select any AI row to inspect & tune its 6-axis radar"),
        TEXT("\u70B9\u9009\u4EFB\u610F AI \u8F66\u624B\u5373\u53EF\u5728\u53F3\u4FA7\u67E5\u770B\u5E76\u5FAE\u8C03\u516D\u7EF4\u96F7\u8FBE\u56FE"));
}

const TCHAR* InspectorPresetLabel()
{
    return TourLoc::Pick(TEXT("PRESET"), TEXT("\u6027\u683C\u9884\u8BBE"));
}

const TCHAR* InspectorResetLabel()
{
    return TourLoc::Pick(TEXT("RESET"), TEXT("\u91CD\u7F6E"));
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
    const bool bCustomCars = Car.Menu.bUseCustomAILineup;
    const bool bCustomDna = Car.Settings.HasCustomAiPersonalities();
    const bool bCustomAny = bCustomCars || bCustomDna;
    const bool bPad = TourInput::IsGamepad();
    const FString Summary = bCustomCars
        ? TourMenu::FormatAILineupSummary(Car.Menu)
        : (bCustomDna ? FString(TourLoc::Pick(TEXT("DNA"), TEXT("\u6027\u683C"))) : TourMenu::FormatAILineupSummary(Car.Menu));

    const C Fill = bFocused
        ? RGB(0x162412, 0.94f)
        : (bCustomAny ? RGB(0x0b1720, 0.92f) : RGB(0x080f19, 0.88f));
    const C Border = bFocused
        ? Lime
        : (bCustomAny ? ScaleAlpha(Lime, 0.52f) : Edge);

    Panel.GlassBox(R.X, R.Y, R.W, R.H, Fill, 10, Border, 2);

    const float MidY = R.Y + R.H * 0.5f;
    const ETourGlyph Glyph = bPad ? ETourGlyph::PadX : ETourGlyph::KeyG;
    TourInput::DrawGlyphSlate(Panel, Glyph, R.X + 18.f, MidY, 0.80f, false, bFocused, 3);

    const FPanel ChipTextPanel{Panel.Geo, Panel.List, Panel.Z + 2};
    ChipTextPanel.Text(R.X + 36.f, MidY, TriggerActionLabel(), 10, bFocused ? Lime : Paper, 72.f, false, "Bold");

    const float BadgeW = 94.f;
    const float BadgeH = 22.f;
    const float BadgeX = R.X + R.W - BadgeW - 6.f;
    const float BadgeY = R.Y + (R.H - BadgeH) * 0.5f;
    const C BadgeFill = bCustomAny ? ScaleAlpha(Lime, 0.16f) : RGB(0xffffff, 0.07f);
    const C BadgeBorder = bCustomAny ? ScaleAlpha(Lime, 0.55f) : RGB(0xffffff, 0.14f);
    Panel.StrokeBoxF(BadgeX, BadgeY, BadgeW, BadgeH, BadgeFill, 6.f, BadgeBorder, 1.f, 3);
    const FPanel BadgePanel{Panel.Geo, Panel.List, Panel.Z + 3};
    BadgePanel.Text(BadgeX + BadgeW * 0.5f, MidY, Summary, 10, bCustomAny ? Lime : Mist, BadgeW - 8.f, true, "Bold");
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
    const TourSettings::FTourSettings& S = Car.Settings;
    const FOverlayState& St = Car.AILineupOverlay;
    const TArray<TourVehicleRegistry::FVehicleEntry>& AllVeh = TourVehicleRegistry::All();
    const int32 VehCount = AllVeh.Num();
    const int32 ActiveAi = FMath::Clamp(TourMenu::EffectiveAICount(M), 1, TourMenu::MaxGridCars);
    const int32 InspectedSlot = FMath::Clamp(St.SlotIndex, 0, ActiveAi - 1);
    const uint32 EffectiveMask = TourMenu::EffectiveAIVehiclePoolMask(M);
    const int32 CheckedCount = TourMenu::CountAIVehiclePoolModels(EffectiveMask);

    // 1. Full-screen dark scrim (rgba(6, 9, 13, 0.68)) — ZERO SBackgroundBlur!
    P.HudBox(0.f, 0.f, TourHudLayout::DesignRefW, TourHudLayout::DesignRefH, RGB(0x06090d, 0.68f), BaseDepth);

    // 2. Centered two-pane dark-glass modal card (1660 x 896) + 1 px hairline frame.
    const float CX = CardDesignX;
    const float CY = CardDesignY;
    const float CW = CardDesignW;
    const float CH = CardDesignH;
    const float LeftRightEdgeX = ContentDesignX + ContentDesignW; // 1158
    const float CardRightEdgeX = RightPaneDesignX + RightPaneDesignW; // 1762

    const C CardFill    = RGB(0x080e16, 0.96f);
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

    // 3. Full-Width Header Band (Y = 92..176, H = 84 px).
    P.HudBox(ContentDesignX, CY + 16.f, 40.f, 3.f, HudFocus, BaseDepth + 2);
    P.HudText(ContentDesignX, CY + 50.f, ModalTitleLabel(), 26.f, HudPaper, -1,
        bZh ? "Bold" : "BoldItalic", false, BaseDepth + 3, 620.f, 18.f);
    P.HudText(ContentDesignX, CY + 72.f, ModalSubtitleLabel(), 12.f, HudSecondary, -1,
        "Regular", false, BaseDepth + 3, 980.f, 10.f);

    // Right-aligned header pills: Active Count ("7 AI"), Vehicle Summary, and Personality Status.
    const float CountPillW = 86.f;
    const float PillH = 30.f;
    const float PillY = CY + 26.f;
    const float CountPillX = CardRightEdgeX - CountPillW;
    P.HudBox(CountPillX, PillY, CountPillW, PillH, ScaleAlpha(HudFocus, 0.16f), BaseDepth + 2);
    P.HudRuleH(CountPillX, PillY, CountPillW, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudRuleH(CountPillX, PillY + PillH - 1.f, CountPillW, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudRuleV(CountPillX, PillY, PillH, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudRuleV(CountPillX + CountPillW - 1.f, PillY, PillH, ScaleAlpha(HudFocus, 0.60f), BaseDepth + 3);
    P.HudText(CountPillX + CountPillW * 0.5f, PillY + 20.f, FormatActiveAICountPill(ActiveAi), 13.5f, HudFocus,
        0, "Bold", true, BaseDepth + 4, CountPillW - 10.f, 10.f);

    const float SumPillW = 144.f;
    const float SumPillX = CountPillX - 10.f - SumPillW;
    const C SumFill = M.bUseCustomAILineup ? RGB(0xffffff, 0.08f) : RGB(0xffffff, 0.04f);
    const C SumBorder = M.bUseCustomAILineup ? RGB(0xffffff, 0.24f) : RGB(0xffffff, 0.12f);
    P.HudBox(SumPillX, PillY, SumPillW, PillH, SumFill, BaseDepth + 2);
    P.HudRuleH(SumPillX, PillY, SumPillW, SumBorder, BaseDepth + 3);
    P.HudRuleH(SumPillX, PillY + PillH - 1.f, SumPillW, SumBorder, BaseDepth + 3);
    P.HudRuleV(SumPillX, PillY, PillH, SumBorder, BaseDepth + 3);
    P.HudRuleV(SumPillX + SumPillW - 1.f, PillY, PillH, SumBorder, BaseDepth + 3);
    P.HudText(SumPillX + SumPillW * 0.5f, PillY + 20.f, TourMenu::FormatAILineupSummary(M), 12.f,
        M.bUseCustomAILineup ? HudPaper : HudSecondary, 0, "Bold", false, BaseDepth + 4, SumPillW - 12.f, 9.5f);

    if (S.HasCustomAiPersonalities())
    {
        const float DnaPillW = 132.f;
        const float DnaPillX = SumPillX - 10.f - DnaPillW;
        P.HudBox(DnaPillX, PillY, DnaPillW, PillH, ScaleAlpha(HudIce, 0.14f), BaseDepth + 2);
        P.HudRuleH(DnaPillX, PillY, DnaPillW, ScaleAlpha(HudIce, 0.55f), BaseDepth + 3);
        P.HudRuleH(DnaPillX, PillY + PillH - 1.f, DnaPillW, ScaleAlpha(HudIce, 0.55f), BaseDepth + 3);
        P.HudRuleV(DnaPillX, PillY, PillH, ScaleAlpha(HudIce, 0.55f), BaseDepth + 3);
        P.HudRuleV(DnaPillX + DnaPillW - 1.f, PillY, PillH, ScaleAlpha(HudIce, 0.55f), BaseDepth + 3);
        P.HudText(DnaPillX + DnaPillW * 0.5f, PillY + 20.f,
            TourLoc::Pick(TEXT("DNA TUNED"), TEXT("\u6027\u683C\u5DF2\u8C03\u6574")),
            12.f, HudIce, 0, "Bold", false, BaseDepth + 4, DnaPillW - 12.f, 9.5f);
    }

    P.HudRuleH(CX, PoolSecDesignY, CW, DividerCol, BaseDepth + 2);
    // Vertical pane separator between Left Pane (slots) and Right Pane (live 6-axis radar).
    P.HudRuleV(DividerDesignX, PoolSecDesignY, FooterDesignY - PoolSecDesignY, DividerCol, BaseDepth + 2);

    // =========================================================================
    // LEFT PANE: Quick Fill Vehicle Pool + Actions + 8 AI Slot Rows
    // =========================================================================
    P.HudText(ContentDesignX, PoolSecDesignY + 22.f, PoolSectionHeaderLabel(), 12.f, HudFocus, -1,
        "Bold", false, BaseDepth + 3, 480.f, 10.f);
    P.HudText(LeftRightEdgeX, PoolSecDesignY + 22.f, PoolSectionHintLabel(), 11.5f, HudSecondary, +1,
        "Regular", false, BaseDepth + 3, 460.f, 9.5f);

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

        P.HudBox(CR.X + 8.f, CR.Y + 9.f, 4.f, CR.H - 18.f, bChecked ? BrandCol : ScaleAlpha(BrandCol, 0.40f), BaseDepth + 3);

        const float CbSize = 19.f;
        const float CbX = CR.X + 20.f;
        const float CbY = CR.Y + (CR.H - CbSize) * 0.5f;
        if (bChecked)
        {
            P.BoxF(CbX * K, CbY * K, CbSize * K, CbSize * K, HudFocus, 4.f, BaseDepth + 3);
            P.Path({
                V((CbX + 4.0f) * K, (CbY + 10.0f) * K),
                V((CbX + 8.0f) * K, (CbY + 13.8f) * K),
                V((CbX + 14.8f) * K, (CbY + 5.6f) * K)
            }, HudInk, 2.2f, BaseDepth + 4);
        }
        else
        {
            P.StrokeBoxF(CbX * K, CbY * K, CbSize * K, CbSize * K, RGB(0x000000, 0.35f), 4.f, RGB(0xffffff, 0.32f), 1.2f, BaseDepth + 3);
        }

        const float TagX = CbX + CbSize + 10.f;
        const float TagY = CR.Y + (CR.H - 22.f) * 0.5f;
        const float TagW = 46.f;
        const float TagH = 22.f;
        const FString ShortTag = (Spec.HudShortTag && *Spec.HudShortTag) ? FString(Spec.HudShortTag) : FString(Spec.Id);
        P.HudBox(TagX, TagY, TagW, TagH, ScaleAlpha(BrandCol, bChecked ? 0.22f : 0.10f), BaseDepth + 3);
        P.HudRuleH(TagX, TagY, TagW, ScaleAlpha(BrandCol, bChecked ? 0.55f : 0.25f), BaseDepth + 4);
        P.HudRuleH(TagX, TagY + TagH - 1.f, TagW, ScaleAlpha(BrandCol, bChecked ? 0.55f : 0.25f), BaseDepth + 4);
        P.HudText(TagX + TagW * 0.5f, TagY + 15.5f, ShortTag, 11.5f,
            bChecked ? TintPaperWithAccent(BrandCol, 0.22f) : ScaleAlpha(HudSecondary, 0.72f),
            0, "Bold", true, BaseDepth + 4, TagW - 6.f, 9.f);

        const float TitleX = TagX + TagW + 10.f;
        const float TitleMaxW = FMath::Max(60.f, (CR.X + CR.W - 10.f) - TitleX);
        P.HudText(TitleX, CR.Y + CR.H * 0.5f + 5.f, VehicleChipLabel(Spec), 14.f,
            bChecked ? (bFocused ? HudFocus : HudPaper) : ScaleAlpha(HudSecondary, 0.65f),
            -1, "Bold", false, BaseDepth + 4, TitleMaxW, 10.5f);
    }

    // Quick Action Buttons Row (Y = 322..364).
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
                P, MakeArrayView(&Item, 1),
                (BR.X + 10.f) * K, (BR.Y + BR.H * 0.5f) * K, (BR.W - 20.f) * K,
                TextCol, 12.f, bPad ? 0.86f : 0.80f, 0.f, true, bFocused, BaseDepth + 4);
        }
        else
        {
            P.HudText(BR.X + BR.W * 0.5f, BR.Y + 26.5f, ActionButtonLabel(Act), 14.f, TextCol,
                0, "Bold", false, BaseDepth + 4, BR.W - 18.f, 10.5f);
        }
    }

    // Pool status caption centered between DEFAULT (right=622) and DONE (left=992).
    P.HudText(807.f, ActionsDesignY + 26.f, FormatPoolCountCaption(CheckedCount, VehCount, M.bUseCustomAILineup),
        12.f, HudSecondary, 0, "Bold", false, BaseDepth + 3, 340.f, 9.5f);

    P.HudRuleH(CX, SlotsSecDesignY, DividerDesignX - CX, DividerCol, BaseDepth + 2);

    // Slots Section Header + Column Captions.
    P.HudText(ContentDesignX, SlotsSecDesignY + 23.f, SlotsSectionHeaderLabel(), 12.f, HudFocus, -1,
        "Bold", false, BaseDepth + 3, 380.f, 10.f);
    P.HudText(StepperCenterDesignX + StepperCenterDesignW * 0.5f, SlotsSecDesignY + 23.f,
        TourLoc::Pick(TEXT("VEHICLE"), TEXT("\u8F66\u578B")), 11.f, HudSecondary, 0,
        "Bold", false, BaseDepth + 3, 140.f, 9.5f);
    P.HudText(PersCenterDesignX + PersCenterDesignW * 0.5f, SlotsSecDesignY + 23.f,
        TourLoc::Pick(TEXT("PERSONALITY"), TEXT("\u9A7E\u9A76\u6027\u683C")), 11.f, HudSecondary, 0,
        "Bold", false, BaseDepth + 3, 180.f, 9.5f);

    // 8 AI Slot Rows (each row has Driver Identity + Vehicle Stepper + Personality Quick-Switcher).
    const FPanel StepArrowPanel{P.Geo, P.List, P.Z + BaseDepth + 4};
    for (int32 I = 0; I < ActiveAi; ++I)
    {
        const FTourHudRect RR = ComputeSlotRowRectDesign(I);
        const FTourHudRect PrevR = ComputeSlotPrevRectDesign(I);
        const FTourHudRect CenterR = ComputeSlotCenterRectDesign(I);
        const FTourHudRect NextR = ComputeSlotNextRectDesign(I);
        const FTourHudRect PPrevR = ComputeSlotPersPrevRectDesign(I);
        const FTourHudRect PCentR = ComputeSlotPersCenterRectDesign(I);
        const FTourHudRect PNextR = ComputeSlotPersNextRectDesign(I);

        const bool bInspected = (I == InspectedSlot);
        const bool bRowFocused = (St.Zone == EZone::Slots && bInspected);
        const ETourVehicleId SlotVehId = TourMenu::ResolveAIVehicleSlot(M, I);
        const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::ByKind(SlotVehId);
        const C BrandCol = Spec.HudAccentColor;

        const TourAI::EDriverArchetype SlotArch = S.GetEffectiveAiArchetype(I);
        const bool bSlotCustomDna = S.IsAiSlotCustomPersonality(I);
        const TourAI::FDriverDNA SlotDNA = S.GetEffectiveAiDriverDNA(I);
        const C ArchCol = TourAiRadar::ArchetypeAccentColor(SlotArch, bSlotCustomDna);
        const float RowBaseY = RR.Y + 34.f;

        if (bRowFocused)
        {
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, ScaleAlpha(HudFocus, 0.12f), BaseDepth + 2);
            P.HudBox(RR.X, RR.Y, 3.f, RR.H, HudFocus, BaseDepth + 4);
            P.HudRuleH(RR.X, RR.Y, RR.W, ScaleAlpha(HudFocus, 0.42f), BaseDepth + 3);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, ScaleAlpha(HudFocus, 0.42f), BaseDepth + 3);
        }
        else if (bInspected)
        {
            // Keep selected AI row clearly highlighted while user tunes DNA in the Right Pane.
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, ScaleAlpha(ArchCol, 0.10f), BaseDepth + 2);
            P.HudBox(RR.X, RR.Y, 3.f, RR.H, ArchCol, BaseDepth + 4);
            P.HudRuleH(RR.X, RR.Y, RR.W, ScaleAlpha(ArchCol, 0.34f), BaseDepth + 3);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, ScaleAlpha(ArchCol, 0.34f), BaseDepth + 3);
        }
        else
        {
            P.HudBox(RR.X, RR.Y, RR.W, RR.H, (I % 2 == 1) ? RGB(0xffffff, 0.032f) : RGB(0xffffff, 0.018f), BaseDepth + 2);
            P.HudRuleH(RR.X, RR.Y + RR.H - 1.f, RR.W, RowDivCol, BaseDepth + 2);
        }

        // Slot badge ("AI 01" .. "AI 08") + Driver Name ("#27 Precision Pace" / "#27 精准节奏").
        const FString SlotCode = FString::Printf(TEXT("AI %02d"), I + 1);
        P.HudText(RR.X + 14.f, RowBaseY, SlotCode, 13.5f, bRowFocused ? HudFocus : (bInspected ? ArchCol : HudSecondary),
            -1, "Bold", true, BaseDepth + 3, 52.f, 10.5f);
        P.HudText(RR.X + 72.f, RowBaseY, SlotLocalizedDriverName(I, S), 14.f, bInspected ? HudPaper : Mist,
            -1, bInspected ? "Bold" : "Regular", false, BaseDepth + 3, 174.f, 10.5f);

        // Vehicle stepper (< [TAG] Vehicle Name >)
        const C StepBtnFill = bRowFocused ? RGB(0xffffff, 0.11f) : RGB(0xffffff, 0.055f);
        const C StepBtnBorder = bRowFocused ? ScaleAlpha(HudFocus, 0.65f) : RGB(0xffffff, 0.16f);
        const C StepArrowCol = bRowFocused ? HudFocus : HudPaper;
        P.StrokeBoxF(PrevR.X * K, PrevR.Y * K, PrevR.W * K, PrevR.H * K, StepBtnFill, 6.f, StepBtnBorder, 1.f, BaseDepth + 3);
        StepArrowPanel.Arrow((PrevR.X + PrevR.W * 0.5f) * K, (PrevR.Y + PrevR.H * 0.5f) * K, -1, StepArrowCol);

        const C CenterFill = RGB(0x0b131e, 0.90f);
        const C CenterBorder = bRowFocused ? ScaleAlpha(HudFocus, 0.45f) : RGB(0xffffff, 0.12f);
        P.StrokeBoxF(CenterR.X * K, CenterR.Y * K, CenterR.W * K, CenterR.H * K, CenterFill, 6.f, CenterBorder, 1.f, BaseDepth + 3);
        P.HudBox(CenterR.X + 8.f, CenterR.Y + 8.f, 4.f, CenterR.H - 16.f, BrandCol, BaseDepth + 4);

        const float TagX = CenterR.X + 18.f;
        const float TagY = CenterR.Y + 8.f;
        const float TagW = 46.f;
        const float TagH = 24.f;
        const FString ShortTag = (Spec.HudShortTag && *Spec.HudShortTag) ? FString(Spec.HudShortTag) : FString(Spec.Id);
        P.HudBox(TagX, TagY, TagW, TagH, ScaleAlpha(BrandCol, 0.20f), BaseDepth + 4);
        P.HudRuleH(TagX, TagY, TagW, ScaleAlpha(BrandCol, 0.50f), BaseDepth + 5);
        P.HudRuleH(TagX, TagY + TagH - 1.f, TagW, ScaleAlpha(BrandCol, 0.50f), BaseDepth + 5);
        P.HudText(TagX + TagW * 0.5f, CenterR.Y + 25.f, ShortTag, 11.5f, TintPaperWithAccent(BrandCol, 0.22f),
            0, "Bold", true, BaseDepth + 5, TagW - 6.f, 9.f);

        P.HudText(TagX + TagW + 10.f, CenterR.Y + 26.f, VehicleSlotLabel(Spec), 13.5f, bRowFocused ? HudFocus : HudPaper,
            -1, "Bold", false, BaseDepth + 4, CenterR.W - 82.f, 10.f);

        P.StrokeBoxF(NextR.X * K, NextR.Y * K, NextR.W * K, NextR.H * K, StepBtnFill, 6.f, StepBtnBorder, 1.f, BaseDepth + 3);
        StepArrowPanel.Arrow((NextR.X + NextR.W * 0.5f) * K, (NextR.Y + NextR.H * 0.5f) * K, 1, StepArrowCol);

        // Personality quick-switcher (< [Archetype Pill + V/U] >) right alongside Vehicle stepper!
        const C PBtnFill = bInspected ? ScaleAlpha(ArchCol, 0.14f) : RGB(0xffffff, 0.055f);
        const C PBtnBorder = bInspected ? ScaleAlpha(ArchCol, 0.55f) : RGB(0xffffff, 0.16f);
        const C PArrowCol = bInspected ? ArchCol : HudPaper;
        P.StrokeBoxF(PPrevR.X * K, PPrevR.Y * K, PPrevR.W * K, PPrevR.H * K, PBtnFill, 6.f, PBtnBorder, 1.f, BaseDepth + 3);
        StepArrowPanel.Arrow((PPrevR.X + PPrevR.W * 0.5f) * K, (PPrevR.Y + PPrevR.H * 0.5f) * K, -1, PArrowCol);

        const C PCentFill = bSlotCustomDna ? ScaleAlpha(HudFocus, 0.11f) : RGB(0x0b131e, 0.90f);
        const C PCentBorder = bInspected ? ScaleAlpha(ArchCol, 0.65f) : ScaleAlpha(ArchCol, 0.28f);
        P.StrokeBoxF(PCentR.X * K, PCentR.Y * K, PCentR.W * K, PCentR.H * K, PCentFill, 6.f, PCentBorder, 1.f, BaseDepth + 3);
        P.HudBox(PCentR.X + 8.f, PCentR.Y + 8.f, 4.f, PCentR.H - 16.f, ArchCol, BaseDepth + 4);

        const FString PersPillLabel = bSlotCustomDna
            ? FString(TourLoc::AiCustomTag())
            : FString(TourLoc::AiArchetypeShortTag(SlotArch));
        P.HudText(PCentR.X + 20.f, PCentR.Y + 25.5f, PersPillLabel, 13.f, bSlotCustomDna ? HudFocus : ArchCol,
            -1, "Bold", false, BaseDepth + 4, 152.f, 10.f);

        // Compact V/U indicator on right side of personality pill.
        const FString VuMini = TourAiRadar::FormatLineStyleValue(SlotDNA.LineStyleVU);
        const C VuMiniCol = (SlotDNA.LineStyleVU > 0.15) ? HudCaution : ((SlotDNA.LineStyleVU < -0.15) ? HudIce : HudSecondary);
        P.HudText(PCentR.X + PCentR.W - 10.f, PCentR.Y + 25.f, VuMini, 11.5f, VuMiniCol,
            +1, "Bold", true, BaseDepth + 4, 78.f, 9.f);

        P.StrokeBoxF(PNextR.X * K, PNextR.Y * K, PNextR.W * K, PNextR.H * K, PBtnFill, 6.f, PBtnBorder, 1.f, BaseDepth + 3);
        StepArrowPanel.Arrow((PNextR.X + PNextR.W * 0.5f) * K, (PNextR.Y + PNextR.H * 0.5f) * K, 1, PArrowCol);
    }

    // =========================================================================
    // RIGHT PANE: Live Personality Radar Inspector for InspectedSlot
    // =========================================================================
    {
        const TourAI::EDriverArchetype Arch = S.GetEffectiveAiArchetype(InspectedSlot);
        const bool bIsCustom = S.IsAiSlotCustomPersonality(InspectedSlot);
        const bool bIsDefault = S.IsAiSlotDefaultPersonality(InspectedSlot);
        const TourAI::FDriverDNA DNA = S.GetEffectiveAiDriverDNA(InspectedSlot);
        const C ArchCol = TourAiRadar::ArchetypeAccentColor(Arch, bIsCustom);

        // 1. Driver Inspector Header (Y = 188..288).
        const float SlotPillW = 62.f;
        const float SlotPillH = 26.f;
        P.HudBox(RightPaneDesignX, InspectorHeaderY + 8.f, SlotPillW, SlotPillH, ScaleAlpha(ArchCol, 0.20f), BaseDepth + 2);
        P.HudRuleH(RightPaneDesignX, InspectorHeaderY + 8.f, SlotPillW, ScaleAlpha(ArchCol, 0.65f), BaseDepth + 3);
        P.HudRuleH(RightPaneDesignX, InspectorHeaderY + 8.f + SlotPillH - 1.f, SlotPillW, ScaleAlpha(ArchCol, 0.65f), BaseDepth + 3);
        P.HudText(RightPaneDesignX + SlotPillW * 0.5f, InspectorHeaderY + 26.f,
            FString::Printf(TEXT("AI %02d"), InspectedSlot + 1), 12.5f, ArchCol, 0, "Bold", true, BaseDepth + 4, 54.f, 10.f);

        P.HudText(RightPaneDesignX + 74.f, InspectorHeaderY + 28.f, SlotLocalizedDriverName(InspectedSlot, S),
            19.f, HudPaper, -1, "Bold", false, BaseDepth + 4, 386.f, 13.f);

        // Per-slot Reset button (highlighted when slot has been customized).
        const FTourHudRect ResetR = ComputeInspectorResetRectDesign();
        const C ResetFill = bIsDefault ? RGB(0xffffff, 0.03f) : ScaleAlpha(HudCaution, 0.14f);
        const C ResetBorder = bIsDefault ? RGB(0xffffff, 0.12f) : ScaleAlpha(HudCaution, 0.60f);
        const C ResetTextCol = bIsDefault ? ScaleAlpha(HudSecondary, 0.60f) : HudCaution;
        P.StrokeBoxF(ResetR.X * K, ResetR.Y * K, ResetR.W * K, ResetR.H * K, ResetFill, 6.f, ResetBorder, 1.f, BaseDepth + 3);
        P.HudText(ResetR.X + ResetR.W * 0.5f, ResetR.Y + 20.f, InspectorResetLabel(),
            12.f, ResetTextCol, 0, "Bold", false, BaseDepth + 4, ResetR.W - 10.f, 9.5f);

        // Archetype badge pill + V/U line badge.
        const float BadgeRowY = InspectorHeaderY + 42.f;
        const FString MainTag = bIsCustom
            ? FString(TourLoc::AiCustomTag())
            : FString(TourLoc::AiArchetypeShortTag(Arch));
        const float TagPillW = 132.f;
        const float TagPillH = 24.f;
        P.StrokeBoxF(RightPaneDesignX * K, BadgeRowY * K, TagPillW * K, TagPillH * K,
            ScaleAlpha(ArchCol, 0.18f), 5.f, ScaleAlpha(ArchCol, 0.65f), 1.f, BaseDepth + 3);
        P.HudText(RightPaneDesignX + TagPillW * 0.5f, BadgeRowY + 17.f, MainTag,
            12.f, ArchCol, 0, "Bold", false, BaseDepth + 4, TagPillW - 12.f, 9.5f);

        const FString VuBadgeStr = TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u8D70\u7EBF %s"), *TourAiRadar::FormatLineStyleValue(DNA.LineStyleVU))
            : FString::Printf(TEXT("LINE %s"), *TourAiRadar::FormatLineStyleValue(DNA.LineStyleVU));
        const C VuCol = (DNA.LineStyleVU > 0.15) ? HudCaution : ((DNA.LineStyleVU < -0.15) ? HudIce : HudPaper);
        const float VuPillX = RightPaneDesignX + TagPillW + 10.f;
        const float VuPillW = 136.f;
        P.StrokeBoxF(VuPillX * K, BadgeRowY * K, VuPillW * K, TagPillH * K,
            ScaleAlpha(VuCol, 0.12f), 5.f, ScaleAlpha(VuCol, 0.45f), 1.f, BaseDepth + 3);
        P.HudText(VuPillX + VuPillW * 0.5f, BadgeRowY + 17.f, VuBadgeStr,
            11.5f, VuCol, 0, "Bold", true, BaseDepth + 4, VuPillW - 12.f, 9.f);

        if (bIsCustom)
        {
            const FString BaseHint = TourLoc::IsChinese()
                ? FString::Printf(TEXT("\u57FA\u4E8E %s"), TourLoc::AiArchetypeName(Arch))
                : FString::Printf(TEXT("BASE: %s"), TourLoc::AiArchetypeName(Arch));
            P.HudText(VuPillX + VuPillW + 12.f, BadgeRowY + 17.f, BaseHint,
                11.5f, HudSecondary, -1, "Regular", false, BaseDepth + 4, 270.f, 9.5f);
        }

        // 1-line behavioral summary.
        const TCHAR* SummaryStr = bIsCustom ? TourLoc::AiCustomSummary() : TourLoc::AiArchetypeSummary(Arch);
        P.HudText(RightPaneDesignX, InspectorHeaderY + 86.f, SummaryStr, 12.f, HudSecondary,
            -1, "Regular", false, BaseDepth + 4, RightPaneDesignW, 9.5f);

        // 2. Live 6-Axis Radar Chart (Y = 294..608, H = 314).
        const FTourHudRect RadarR = ComputeInspectorRadarRectDesign();
        const int32 HighlightAxis = (St.Zone == EZone::InspectorAxes) ? St.AxisIndex : INDEX_NONE;
        TourAiRadar::PaintRadarOnPanel(
            P, RadarR.X, RadarR.Y, RadarR.W, RadarR.H, DNA, ArchCol, HighlightAxis, BaseDepth + 2);

        // 3. Preset Archetype Stepper (Y = 616..656).
        const bool bPresetFocused = (St.Zone == EZone::InspectorPreset);
        const FTourHudRect PrPrevR = ComputeInspectorPresetPrevRectDesign();
        const FTourHudRect PrCentR = ComputeInspectorPresetCenterRectDesign();
        const FTourHudRect PrNextR = ComputeInspectorPresetNextRectDesign();

        P.HudText(RightPaneDesignX + 2.f, InspectorPresetY + 25.f, InspectorPresetLabel(),
            12.f, bPresetFocused ? HudFocus : HudSecondary, -1, "Bold", false, BaseDepth + 4, 96.f, 9.5f);

        const C PrBtnFill = bPresetFocused ? ScaleAlpha(HudFocus, 0.16f) : RGB(0xffffff, 0.06f);
        const C PrBtnBorder = bPresetFocused ? HudFocus : RGB(0xffffff, 0.18f);
        const C PrArrowCol = bPresetFocused ? HudFocus : HudPaper;
        P.StrokeBoxF(PrPrevR.X * K, PrPrevR.Y * K, PrPrevR.W * K, PrPrevR.H * K, PrBtnFill, 6.f, PrBtnBorder, 1.1f, BaseDepth + 3);
        StepArrowPanel.Arrow((PrPrevR.X + PrPrevR.W * 0.5f) * K, (PrPrevR.Y + PrPrevR.H * 0.5f) * K, -1, PrArrowCol);

        const C PrCentFill = bPresetFocused ? ScaleAlpha(HudFocus, 0.12f) : RGB(0x0b131e, 0.92f);
        const C PrCentBorder = bPresetFocused ? HudFocus : ScaleAlpha(ArchCol, 0.45f);
        P.StrokeBoxF(PrCentR.X * K, PrCentR.Y * K, PrCentR.W * K, PrCentR.H * K, PrCentFill, 6.f, PrCentBorder, bPresetFocused ? 1.5f : 1.f, BaseDepth + 3);
        const FString PresetDisplay = bIsCustom
            ? FString::Printf(TEXT("%s  \u00B7  %s"), TourLoc::AiCustomTag(), TourLoc::AiArchetypeName(Arch))
            : FString::Printf(TEXT("%s  \u00B7  %s"), TourLoc::AiArchetypeName(Arch), TourLoc::AiArchetypeShortTag(Arch));
        P.HudText(PrCentR.X + PrCentR.W * 0.5f, PrCentR.Y + 24.5f, PresetDisplay,
            13.5f, bPresetFocused ? HudFocus : HudPaper, 0, "Bold", false, BaseDepth + 4, PrCentR.W - 18.f, 10.f);

        P.StrokeBoxF(PrNextR.X * K, PrNextR.Y * K, PrNextR.W * K, PrNextR.H * K, PrBtnFill, 6.f, PrBtnBorder, 1.1f, BaseDepth + 3);
        StepArrowPanel.Arrow((PrNextR.X + PrNextR.W * 0.5f) * K, (PrNextR.Y + PrNextR.H * 0.5f) * K, 1, PrArrowCol);

        // 4. Six Compact DNA Axis Fine-Tune Sliders (Y = 668..914).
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
                P.HudBox(RowR.X - 4.f, RowR.Y, RowR.W + 8.f, RowR.H, ScaleAlpha(HudFocus, 0.10f), BaseDepth + 2);
                P.HudBox(RowR.X - 4.f, RowR.Y, 3.f, RowR.H, HudFocus, BaseDepth + 4);
            }

            // Axis Label.
            P.HudText(RowR.X + 4.f, RowR.Y + 23.f, TourLoc::AiDnaAxisLabel(A),
                12.5f, bAxisFocused ? HudFocus : HudPaper, -1, "Bold", false, BaseDepth + 4, 150.f, 10.f);

            // "-" button.
            const C PmFill = bAxisFocused ? ScaleAlpha(HudFocus, 0.16f) : RGB(0xffffff, 0.055f);
            const C PmBorder = bAxisFocused ? ScaleAlpha(HudFocus, 0.70f) : RGB(0xffffff, 0.16f);
            const C PmText = bAxisFocused ? HudFocus : HudPaper;
            P.StrokeBoxF(MinR.X * K, MinR.Y * K, MinR.W * K, MinR.H * K, PmFill, 5.f, PmBorder, 1.f, BaseDepth + 3);
            P.HudText(MinR.X + MinR.W * 0.5f, MinR.Y + 20.f, TEXT("\u2212"), 15.f, PmText, 0, "Bold", false, BaseDepth + 4, 24.f, 11.f);

            // Clickable Bar Track.
            const C BarBg = RGB(0x0b131e, 0.92f);
            const C BarBorder = bAxisFocused ? ScaleAlpha(HudFocus, 0.55f) : RGB(0xffffff, 0.14f);
            P.StrokeBoxF(BarR.X * K, BarR.Y * K, BarR.W * K, BarR.H * K, BarBg, 5.f, BarBorder, 1.f, BaseDepth + 3);

            const float TrackX = BarR.X + 6.f;
            const float TrackW = BarR.W - 12.f;
            const float TrackY = BarR.Y + 10.f;
            const float TrackH = 10.f;
            P.HudBox(TrackX, TrackY, TrackW, TrackH, RGB(0xffffff, 0.09f), BaseDepth + 4);

            if (A == 0)
            {
                // Bipolar U-Line (left, cyan) <-> Center (0.0) <-> V-Line (right, amber).
                const float MidX = TrackX + TrackW * 0.5f;
                const float Vu = float(FMath::Clamp(DNA.LineStyleVU, -1.0, 1.0));
                if (Vu > 0.01f)
                {
                    P.HudBox(MidX, TrackY, (TrackW * 0.5f) * Vu, TrackH, HudCaution, BaseDepth + 5);
                }
                else if (Vu < -0.01f)
                {
                    const float FillW = (TrackW * 0.5f) * (-Vu);
                    P.HudBox(MidX - FillW, TrackY, FillW, TrackH, HudIce, BaseDepth + 5);
                }
                // Center 0.0 reference tick + live thumb marker.
                P.HudBox(MidX - 1.f, TrackY - 3.f, 2.f, TrackH + 6.f, RGB(0xffffff, 0.45f), BaseDepth + 6);
                const float ThumbX = TrackX + TrackW * Norm;
                P.HudBox(ThumbX - 2.f, TrackY - 4.f, 4.f, TrackH + 8.f, bAxisFocused ? HudFocus : HudPaper, BaseDepth + 7);
            }
            else
            {
                const float FillW = TrackW * Norm;
                if (FillW > 0.5f)
                {
                    P.HudBox(TrackX, TrackY, FillW, TrackH, bAxisFocused ? HudFocus : ArchCol, BaseDepth + 5);
                }
                // Subtle 25 / 50 / 75% graduation ticks.
                for (int32 T = 1; T <= 3; ++T)
                {
                    P.HudBox(TrackX + TrackW * (0.25f * float(T)), TrackY, 1.f, TrackH, RGB(0x000000, 0.35f), BaseDepth + 6);
                }
                const float ThumbX = TrackX + FillW;
                P.HudBox(ThumbX - 2.f, TrackY - 4.f, 4.f, TrackH + 8.f, bAxisFocused ? HudPaper : ArchCol, BaseDepth + 7);
            }

            // "+" button.
            P.StrokeBoxF(PlsR.X * K, PlsR.Y * K, PlsR.W * K, PlsR.H * K, PmFill, 5.f, PmBorder, 1.f, BaseDepth + 3);
            P.HudText(PlsR.X + PlsR.W * 0.5f, PlsR.Y + 20.f, TEXT("+"), 15.f, PmText, 0, "Bold", false, BaseDepth + 4, 24.f, 11.f);

            // Right-aligned tabular value readout.
            C ValCol = bAxisFocused ? HudFocus : HudPaper;
            if (A == 0)
            {
                if (DNA.LineStyleVU > 0.15) ValCol = HudCaution;
                else if (DNA.LineStyleVU < -0.15) ValCol = HudIce;
            }
            P.HudText(RightPaneDesignX + RightPaneDesignW - 2.f, RowR.Y + 23.f,
                TourAiRadar::FormatAxisValue(DNA, A), 12.5f, ValCol, +1, "Bold", true, BaseDepth + 4, 80.f, 9.5f);
        }
    }

    // 6. Full-Width Footer Single-Device Graphic Glyph Bar (Y = 942..988, H = 46 px).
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
        FLinearColor AccentColor,
        int32 HighlightAxisIndex)
    {
        using namespace TourUI;
        const FPanel P{Geo, List, BaseLayer};
        constexpr float K = TourHudLayout::DesignToSlate;
        const float InvK = 1.f / K;

        const float Pad = 4.f;
        P.StrokeBoxF(
            ContainerLeftSlate + Pad, ContainerTopSlate + Pad,
            FMath::Max(10.f, ContainerWSlate - Pad * 2.f),
            FMath::Max(10.f, ContainerHSlate - Pad * 2.f),
            RGB(0x050a11, 0.78f), 10.f, RGB(0xffffff, 0.08f), 1.f, 0);

        static constexpr float RingFracs[RingCount] = {0.25f, 0.50f, 0.75f, 1.00f};
        static constexpr float RingAlphas[RingCount] = {0.09f, 0.14f, 0.13f, 0.26f};
        for (int32 R = 0; R < RingCount; ++R)
        {
            TArray<FVector2D> RingPts;
            ComputeRingVertices(CenterSlate, OuterRadiusSlate, RingFracs[R], RingPts);
            P.Path(MoveTemp(RingPts), RGB(0xffffff, RingAlphas[R]), (R == RingCount - 1) ? 1.25f : 1.0f, 1);
        }

        for (int32 I = 0; I < AxisCount; ++I)
        {
            const FVector2D OuterPt = ComputeVertex(CenterSlate, OuterRadiusSlate, I, 1.0f);
            const bool bHotAxis = (I == HighlightAxisIndex);
            P.Path({CenterSlate, OuterPt},
                bHotAxis ? ScaleAlpha(AccentColor, 0.55f) : RGB(0xffffff, 0.14f),
                bHotAxis ? 1.4f : 1.0f, 1);
        }

        {
            const TourAI::FDriverDNA Baseline = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced);
            TArray<FVector2D> BaseVerts;
            ComputeDataPolygon(Baseline, CenterSlate, OuterRadiusSlate, BaseVerts);
            if (BaseVerts.Num() == AxisCount)
            {
                const FVector2D FirstBase = BaseVerts[0];
                BaseVerts.Add(FirstBase);
                P.Path(MoveTemp(BaseVerts), RGB(0xcbd5e1, 0.24f), 1.15f, 2);
            }
        }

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

                const FColor CenterCol = ScaleAlpha(AccentColor, 0.16f).ToFColor(true);
                const FColor EdgeCol = ScaleAlpha(AccentColor, 0.34f).ToFColor(true);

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
            P.Path(MoveTemp(Perimeter), AccentColor, 2.0f, 4);

            for (int32 I = 0; I < AxisCount; ++I)
            {
                const bool bHotAxis = (I == HighlightAxisIndex);
                const float OuterDotR = bHotAxis ? 5.2f : 3.8f;
                const float InnerDotR = bHotAxis ? 2.6f : 2.0f;
                P.CircleFill(float(DataVerts[I].X), float(DataVerts[I].Y), OuterDotR,
                    ScaleAlpha(AccentColor, bHotAxis ? 0.45f : 0.30f), 5);
                P.CircleFill(float(DataVerts[I].X), float(DataVerts[I].Y), InnerDotR,
                    bHotAxis ? HudPaper : AccentColor, 6);
            }
        }

        const float CxD = float(CenterSlate.X) * InvK;
        const float CyD = float(CenterSlate.Y) * InvK;
        const float OuterRD = OuterRadiusSlate * InvK;
        const float LeftBoundD = (ContainerLeftSlate + 10.f) * InvK;
        const float RightBoundD = (ContainerLeftSlate + ContainerWSlate - 10.f) * InvK;

        for (int32 I = 0; I < AxisCount; ++I)
        {
            const bool bHotAxis = (I == HighlightAxisIndex);
            const FVector2D OuterD = ComputeVertex(FVector2D(CxD, CyD), OuterRD, I, 1.0f);
            const FString LabelStr(TourLoc::AiDnaAxisLabel(I));
            const FString ValueStr = FormatAxisValue(DNA, I);

            C ValCol = bHotAxis ? HudFocus : AccentColor;
            if (I == 0)
            {
                const double Vu = SafeFinite(DNA.LineStyleVU, 0.0);
                if (Vu > 0.15) ValCol = HudCaution;
                else if (Vu < -0.15) ValCol = HudIce;
                else ValCol = HudPaper;
            }
            const C LabelCol = bHotAxis ? HudFocus : HudPaper;

            float TextX = float(OuterD.X);
            float LabelBaseY = float(OuterD.Y);
            float ValueBaseY = float(OuterD.Y);
            int Align = 0;
            float MaxW = 160.f;

            switch (I)
            {
            case 0:
                TextX = CxD;
                LabelBaseY = float(OuterD.Y) - 29.f;
                ValueBaseY = float(OuterD.Y) - 12.f;
                Align = 0;
                MaxW = 190.f;
                break;
            case 1:
                TextX = float(OuterD.X) + 14.f;
                LabelBaseY = float(OuterD.Y) - 3.f;
                ValueBaseY = float(OuterD.Y) + 15.f;
                Align = -1;
                MaxW = FMath::Max(72.f, RightBoundD - TextX);
                break;
            case 2:
                TextX = float(OuterD.X) + 14.f;
                LabelBaseY = float(OuterD.Y) - 1.f;
                ValueBaseY = float(OuterD.Y) + 17.f;
                Align = -1;
                MaxW = FMath::Max(72.f, RightBoundD - TextX);
                break;
            case 3:
                TextX = CxD;
                LabelBaseY = float(OuterD.Y) + 21.f;
                ValueBaseY = float(OuterD.Y) + 39.f;
                Align = 0;
                MaxW = 190.f;
                break;
            case 4:
                TextX = float(OuterD.X) - 14.f;
                LabelBaseY = float(OuterD.Y) - 1.f;
                ValueBaseY = float(OuterD.Y) + 17.f;
                Align = +1;
                MaxW = FMath::Max(72.f, TextX - LeftBoundD);
                break;
            case 5:
            default:
                TextX = float(OuterD.X) - 14.f;
                LabelBaseY = float(OuterD.Y) - 3.f;
                ValueBaseY = float(OuterD.Y) + 15.f;
                Align = +1;
                MaxW = FMath::Max(72.f, TextX - LeftBoundD);
                break;
            }

            P.HudText(TextX, LabelBaseY, LabelStr, 12.f, LabelCol, Align, "Bold", false, 6, MaxW, 9.5f);
            P.HudText(TextX, ValueBaseY, ValueStr, 12.f, ValCol, Align, "Bold", true, 6, MaxW, 9.5f);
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
        return RGB(0xb6ff33, 1.f);
    }
    switch (Archetype)
    {
    case TourAI::EDriverArchetype::ApexHunter:        return RGB(0xff9d3b, 1.f);
    case TourAI::EDriverArchetype::PrecisionPace:     return RGB(0x5cd7ff, 1.f);
    case TourAI::EDriverArchetype::DefensiveWall:     return RGB(0xff6b5b, 1.f);
    case TourAI::EDriverArchetype::QualifyingCharger: return RGB(0xfacc15, 1.f);
    case TourAI::EDriverArchetype::TireWhisperer:     return RGB(0x52e4ae, 1.f);
    case TourAI::EDriverArchetype::SwitchbackArtist:  return RGB(0xff844b, 1.f);
    case TourAI::EDriverArchetype::Opportunist:       return RGB(0x60a5fa, 1.f);
    case TourAI::EDriverArchetype::Balanced:
    default:                                          return RGB(0xb6ff33, 1.f);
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
    const FVector2D CenterS(LeftS + WS * 0.5f, TopS + HS * 0.5f);
    const float MaxRadiusH = FMath::Max(20.f, (DesignH * 0.5f - 54.f)) * K;
    const float MaxRadiusW = FMath::Max(20.f, (DesignW * 0.5f - 178.f) / 0.8660254f) * K;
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

void STourAiRadarChart::SetDriverDNA(const TourAI::FDriverDNA& InDNA)
{
    DriverDNAAttr = InDNA;
}

void STourAiRadarChart::SetAccentColor(const FLinearColor& InColor)
{
    AccentColorAttr = InColor;
}

void STourAiRadarChart::SetHighlightAxisIndex(int32 InAxisIndex)
{
    HighlightAxisAttr = InAxisIndex;
}

FVector2D STourAiRadarChart::ComputeDesiredSize(float /*LayoutScaleMultiplier*/) const
{
    return WidgetDesiredSize;
}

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
    const float DesignW = W / K;
    const float DesignH = H / K;
    const TourUI::FPanel Panel{AllottedGeometry, OutDrawElements, LayerId};
    TourAiRadar::PaintRadarOnPanel(
        Panel, 0.f, 0.f, DesignW, DesignH,
        DriverDNAAttr.Get(), AccentColorAttr.Get(), HighlightAxisAttr.Get(), 0);
    return LayerId + 8;
}
