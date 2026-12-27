#pragma once

#include "CoreMinimal.h"
#include "../TourDisplay.h"
#include "../TourSettings.h"
#include "../Menu/TourMenuModel.h"
#include "TourSlateAiRadarChart.h"

class ATourDriver;
namespace TourUI { struct FPanel; }

// Scheme A2 Top-Level AI Lineup & 6-Axis Personality Radar Workspace (Tab 3: AI GRID).
// Pure 1920x1080 design-space two-pane workspace mapped via TourHudLayout::DesignToSlate (5/6)
// onto the 1600x900 SScaleBox safe frame with ZERO SBackgroundBlur passes.
// Positioned right of the 6.8u (109 px Slate / 131 px Design) Left Slim Vertical Rail.
namespace TourAIGrid
{
    enum class EZone : uint8
    {
        PoolChips       = 0, // Toggleable 6-car quick-fill pool chips (0 .. VehicleCount - 1)
        Actions         = 1, // Quick action buttons (Random Fill, Reset All, Done)
        Slots           = 2, // Per-AI driver slot rows (0 .. 7, showing Active vs Reserve)
        InspectorPreset = 3, // Right-pane preset archetype stepper & reset
        InspectorAxes   = 4  // Right-pane 6-axis DNA fine-tune controls (0 .. 5)
    };

    enum class EAction : uint8
    {
        RandomFill   = 0,
        ResetDefault = 1,
        Done         = 2,
        Count        = 3
    };

    inline constexpr int32 ActionCount = int32(EAction::Count);

    enum class EHitKind : uint8
    {
        None = 0,
        OutsideScrim,
        PoolChip,
        ActionButton,
        SlotPrev,
        SlotCenter,
        SlotNext,
        SlotRowSelect,
        SlotPersPrev,
        SlotPersCenter,
        SlotPersNext,
        InspectorPresetPrev,
        InspectorPresetNext,
        InspectorReset,
        InspectorAxisMinus,
        InspectorAxisBar,
        InspectorAxisPlus
    };

    struct FAIGridHit
    {
        EHitKind Kind = EHitKind::None;
        int32 Index = INDEX_NONE;
        float BarFraction = 0.f; // [0..1] click position along InspectorAxisBar
    };

    // Pure-C++ focus/navigation state for the AI Lineup + Personality workspace (zero UObject dependency).
    struct UNREALTOUR_API FOverlayState
    {
        bool bOpen = false;
        EZone Zone = EZone::PoolChips;
        int32 PoolIndex = 0;
        int32 ActionIndex = 0;
        int32 SlotIndex = 0;
        int32 AxisIndex = 0;

        void Open(int32 VehicleCount, int32 ActiveAICount);
        void Close();
        void Clamp(int32 VehicleCount, int32 ActiveAICount);
        void MoveVertical(int32 Delta, int32 VehicleCount, int32 ActiveAICount);
        void TogglePane(int32 VehicleCount, int32 ActiveAICount);
        bool MoveHorizontal(int32 Delta, TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount);
        bool MoveHorizontalWithSettings(int32 Delta, TourMenu::FMenuState& Menu, TourSettings::FTourSettings& Settings,
            int32 VehicleCount, int32 ActiveAICount, bool& bOutSettingsChanged);
        void Activate(TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount, bool& bOutChanged, bool& bOutClose);
        void ActivateWithSettings(TourMenu::FMenuState& Menu, TourSettings::FTourSettings& Settings,
            int32 VehicleCount, int32 ActiveAICount, bool& bOutMenuChanged, bool& bOutSettingsChanged, bool& bOutClose);

        bool StepFocusedSlotArchetype(TourSettings::FTourSettings& Settings, int32 Delta) const;
        bool NudgeFocusedSlotAxis(TourSettings::FTourSettings& Settings, int32 InAxisIndex, int32 Delta) const;
        bool SetFocusedSlotAxisNormalized(TourSettings::FTourSettings& Settings, int32 InAxisIndex, float Norm01) const;
        bool ResetFocusedSlotPersonality(TourSettings::FTourSettings& Settings) const;
    };

    // Scheme A2 1920x1080 design-space workspace geometry right of Left Slim Rail (X = 176..1866, Y = 104..1000).
    // Left pane (X = 176..1148, W = 972): 8 driver rows (Driver | Vehicle < > | Personality < > | Active/Reserve).
    // Right pane (X = 1178..1866, W = 688): Driver header, bio, translucent Steel-Blue 6-axis radar, bipolar U/V + 5 DNA bars.
    inline constexpr float CardDesignX         = 176.f;
    inline constexpr float CardDesignY         = 104.f;
    inline constexpr float CardDesignW         = 1690.f; // 176..1866 (maps to 147..1555 in 1600x900 Slate)
    inline constexpr float CardDesignH         = 896.f;  // 104..1000 (maps to 86.7..833.3 in 1600x900 Slate)

    inline constexpr float ContentPadX         = 0.f;
    inline constexpr float ContentDesignX      = CardDesignX;                            // 176
    inline constexpr float ContentDesignW      = 972.f;                                  // 176..1148
    inline constexpr float DividerDesignX      = 1162.f;
    inline constexpr float RightPaneDesignX    = 1178.f;
    inline constexpr float RightPaneDesignW    = 688.f;                                  // 1178..1866

    inline constexpr float HeaderDesignH       = 64.f;
    inline constexpr float PoolSecDesignY      = CardDesignY + HeaderDesignH;            // 168
    inline constexpr float PoolChipsDesignY    = 180.f;
    inline constexpr float PoolChipsDesignH    = 48.f;
    inline constexpr float PoolChipsMultiRowH  = 48.f;
    inline constexpr float PoolChipsRowGapY    = 8.f;
    inline constexpr float ActionsDesignY      = 114.f;                                  // Aligned in header right
    inline constexpr float ActionsDesignH      = 42.f;
    inline constexpr float SlotsSecDesignY     = 244.f;
    inline constexpr float SlotsListDesignY    = 282.f;
    inline constexpr float SlotRowDesignH      = 76.f;
    inline constexpr float SlotRowPitch        = 84.f;                                   // 8 rows: 282 + 7*84 + 76 = 946 (< 992)
    inline constexpr float FooterDesignY       = 992.f;
    inline constexpr float FooterDesignH       = 46.f;

    // Vehicle stepper sub-regions inside each Left Pane slot row (X = 176..1148).
    inline constexpr float StepperPrevDesignX   = 412.f;
    inline constexpr float StepperBtnDesignW    = 36.f;
    inline constexpr float StepperBtnDesignH    = 44.f;
    inline constexpr float StepperCenterDesignX = 452.f;
    inline constexpr float StepperCenterDesignW = 246.f;
    inline constexpr float StepperNextDesignX   = 702.f;

    // Per-slot Personality quick-switcher sub-regions right alongside vehicle stepper.
    inline constexpr float PersPrevDesignX      = 754.f;
    inline constexpr float PersCenterDesignX    = 794.f;
    inline constexpr float PersCenterDesignW    = 200.f;
    inline constexpr float PersNextDesignX      = 998.f;

    // Right Pane Inspector vertical bands (Y = 244..974).
    inline constexpr float InspectorHeaderY     = 258.f;
    inline constexpr float InspectorRadarY      = 366.f;
    inline constexpr float InspectorRadarH      = 274.f;
    inline constexpr float InspectorPresetY     = 648.f;
    inline constexpr float InspectorPresetH     = 40.f;
    inline constexpr float InspectorAxesY       = 700.f;
    inline constexpr float InspectorAxisRowH    = 38.f;
    inline constexpr float InspectorAxisPitch   = 44.f; // 6 rows: 700 + 5*44 + 38 = 958 (< 974)

    // Pure geometry & hit-testing (shared 1:1 between Slate draw, hitboxes, and unit tests).
    UNREALTOUR_API FTourHudRect ComputeCardRectDesign();
    UNREALTOUR_API FTourHudRect ComputeCardRectSlate();
    UNREALTOUR_API FTourHudRect ComputePoolChipRectDesign(int32 Index, int32 VehicleCount);
    UNREALTOUR_API FTourHudRect ComputePoolChipRectSlate(int32 Index, int32 VehicleCount);
    UNREALTOUR_API FTourHudRect ComputeActionButtonRectDesign(EAction Action);
    UNREALTOUR_API FTourHudRect ComputeActionButtonRectSlate(EAction Action);
    UNREALTOUR_API FTourHudRect ComputeSlotRowRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPrevRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotCenterRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotNextRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPrevRectSlate(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotCenterRectSlate(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotNextRectSlate(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPersPrevRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPersCenterRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPersNextRectDesign(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPersPrevRectSlate(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPersCenterRectSlate(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeSlotPersNextRectSlate(int32 SlotIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorRadarRectDesign();
    UNREALTOUR_API FTourHudRect ComputeInspectorResetRectDesign();
    UNREALTOUR_API FTourHudRect ComputeInspectorResetRectSlate();
    UNREALTOUR_API FTourHudRect ComputeInspectorPresetPrevRectDesign();
    UNREALTOUR_API FTourHudRect ComputeInspectorPresetCenterRectDesign();
    UNREALTOUR_API FTourHudRect ComputeInspectorPresetNextRectDesign();
    UNREALTOUR_API FTourHudRect ComputeInspectorPresetPrevRectSlate();
    UNREALTOUR_API FTourHudRect ComputeInspectorPresetNextRectSlate();
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisRowRectDesign(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisMinusRectDesign(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisBarRectDesign(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisPlusRectDesign(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisMinusRectSlate(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisBarRectSlate(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeInspectorAxisPlusRectSlate(int32 AxisIndex);
    UNREALTOUR_API FTourHudRect ComputeTriggerChipRectSlate(TourMenu::EPage Page);

    UNREALTOUR_API FAIGridHit HitTestSlate(float SlateX, float SlateY, int32 VehicleCount, int32 ActiveAICount);

    // HitBox names for HUD click routing.
    UNREALTOUR_API FName TriggerHitBoxName();
    UNREALTOUR_API FName PoolChipHitBoxName(int32 Index);
    UNREALTOUR_API FName ActionHitBoxName(EAction Action);
    UNREALTOUR_API FName SlotPrevHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotCenterHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotNextHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotPersPrevHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotPersCenterHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotPersNextHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName InspectorPresetPrevHitBoxName();
    UNREALTOUR_API FName InspectorPresetNextHitBoxName();
    UNREALTOUR_API FName InspectorResetHitBoxName();
    UNREALTOUR_API FName InspectorAxisMinusHitBoxName(int32 AxisIndex);
    UNREALTOUR_API FName InspectorAxisPlusHitBoxName(int32 AxisIndex);
    UNREALTOUR_API bool ParseHitBoxName(FName BoxName, FAIGridHit& OutHit);

    // Localized EN + zh-CN UI strings (explicit \uXXXX escapes, never over-translates car names/tags).
    UNREALTOUR_API const TCHAR* TriggerActionLabel();
    UNREALTOUR_API const TCHAR* ModalTitleLabel();
    UNREALTOUR_API const TCHAR* ModalSubtitleLabel();
    UNREALTOUR_API const TCHAR* PoolSectionHeaderLabel();
    UNREALTOUR_API const TCHAR* PoolSectionHintLabel();
    UNREALTOUR_API const TCHAR* SlotsSectionHeaderLabel();
    UNREALTOUR_API const TCHAR* SlotsSectionHintLabel();
    UNREALTOUR_API const TCHAR* InspectorPresetLabel();
    UNREALTOUR_API const TCHAR* InspectorResetLabel();
    UNREALTOUR_API const TCHAR* ActionButtonLabel(EAction Action);
    UNREALTOUR_API FString FormatActiveAICountPill(int32 ActiveAICount);
    UNREALTOUR_API FString FormatPoolCountCaption(int32 CheckedCount, int32 TotalCount, bool bCustom);

    // Slate drawing & runtime interaction free functions.
    void DrawTriggerChip(const TourUI::FPanel& Panel, const ATourDriver& Car);
    void DrawOverlay(const TourUI::FPanel& Panel, const ATourDriver& Car);
    bool HandleHitBox(ATourDriver& Car, FName BoxName);
    bool HandlePointerClick(ATourDriver& Car, float SlateX, float SlateY);
    void UpdatePointerHover(ATourDriver& Car, float SlateX, float SlateY);
}
