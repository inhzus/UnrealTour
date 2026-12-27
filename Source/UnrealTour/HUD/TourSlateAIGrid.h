#pragma once

#include "CoreMinimal.h"
#include "../TourDisplay.h"
#include "../Menu/TourMenuModel.h"

class ATourDriver;
namespace TourUI { struct FPanel; }

// Unified dark-glass AI Opponent Lineup Customizer Overlay (Bot Item 241).
// Pure 1920x1080 design-space layout mapped via TourHudLayout::DesignToSlate (5/6)
// onto the 1600x900 SScaleBox safe frame with ZERO SBackgroundBlur passes.
// 100% data-driven from TourVehicleRegistry::All() (zero hardcoded 3-car assumptions).
namespace TourAIGrid
{
    enum class EZone : uint8
    {
        PoolChips = 0, // Toggleable vehicle pool chips (0 .. VehicleCount - 1)
        Actions   = 1, // Quick action buttons (Random Fill, Default, Done)
        Slots     = 2  // Per-AI slot steppers (0 .. ActiveAICount - 1)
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
        SlotNext
    };

    struct FAIGridHit
    {
        EHitKind Kind = EHitKind::None;
        int32 Index = INDEX_NONE;
    };

    // Pure-C++ focus/navigation state for the AI Lineup modal overlay (zero UObject dependency).
    struct UNREALTOUR_API FOverlayState
    {
        bool bOpen = false;
        EZone Zone = EZone::PoolChips;
        int32 PoolIndex = 0;
        int32 ActionIndex = 0;
        int32 SlotIndex = 0;

        void Open(int32 VehicleCount, int32 ActiveAICount);
        void Close();
        void Clamp(int32 VehicleCount, int32 ActiveAICount);
        void MoveVertical(int32 Delta, int32 VehicleCount, int32 ActiveAICount);
        // Returns true if Left/Right stepped an AI vehicle slot in MenuState.
        bool MoveHorizontal(int32 Delta, TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount);
        // Activates focused control. Sets bOutChanged if Menu changed, bOutClose if Done was activated.
        void Activate(TourMenu::FMenuState& Menu, int32 VehicleCount, int32 ActiveAICount, bool& bOutChanged, bool& bOutClose);
    };

    // 1920x1080 design-space card geometry (1080 x 872 centered on 1920x1080).
    // Supports responsive 1-row (<=3 vehicles) or 2-row (4..6+ vehicles) pool chip grids with zero overflow.
    inline constexpr float CardDesignX         = 420.f;
    inline constexpr float CardDesignY         = 104.f;
    inline constexpr float CardDesignW         = 1080.f;
    inline constexpr float CardDesignH         = 872.f;

    inline constexpr float ContentPadX         = 28.f;
    inline constexpr float ContentDesignX      = CardDesignX + ContentPadX;              // 448
    inline constexpr float ContentDesignW      = CardDesignW - ContentPadX * 2.f;        // 1024

    inline constexpr float HeaderDesignH       = 88.f;
    inline constexpr float PoolSecDesignY      = CardDesignY + HeaderDesignH;            // 192
    inline constexpr float PoolChipsDesignY    = 226.f;
    inline constexpr float PoolChipsDesignH    = 54.f;  // Single-row chip height (<=3 vehicles)
    inline constexpr float PoolChipsMultiRowH  = 48.f;  // 2-row grid chip height (4..6+ vehicles)
    inline constexpr float PoolChipsRowGapY    = 8.f;   // Vertical gap between pool chip rows (226 + 48 + 8 + 48 = 330 < 342)
    inline constexpr float ActionsDesignY      = 342.f;
    inline constexpr float ActionsDesignH      = 44.f;
    inline constexpr float SlotsSecDesignY     = 396.f;
    inline constexpr float SlotsListDesignY    = 432.f;
    inline constexpr float SlotRowDesignH      = 54.f;
    inline constexpr float SlotRowPitch        = 58.f;  // 8 rows: 432 + 7*58 + 54 = 892 (< 930)
    inline constexpr float FooterDesignY       = CardDesignY + CardDesignH - 46.f;       // 930
    inline constexpr float FooterDesignH       = 46.f;

    // Stepper sub-regions inside each slot row (X = 448..1472).
    inline constexpr float StepperPrevDesignX   = 876.f;
    inline constexpr float StepperBtnDesignW    = 44.f;
    inline constexpr float StepperBtnDesignH    = 40.f;
    inline constexpr float StepperCenterDesignX = 928.f;
    inline constexpr float StepperCenterDesignW = 478.f;
    inline constexpr float StepperNextDesignX   = 1414.f;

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
    UNREALTOUR_API FTourHudRect ComputeTriggerChipRectSlate(TourMenu::EPage Page);

    UNREALTOUR_API FAIGridHit HitTestSlate(float SlateX, float SlateY, int32 VehicleCount, int32 ActiveAICount);

    // HitBox names for HUD click routing.
    UNREALTOUR_API FName TriggerHitBoxName();
    UNREALTOUR_API FName PoolChipHitBoxName(int32 Index);
    UNREALTOUR_API FName ActionHitBoxName(EAction Action);
    UNREALTOUR_API FName SlotPrevHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotCenterHitBoxName(int32 SlotIndex);
    UNREALTOUR_API FName SlotNextHitBoxName(int32 SlotIndex);
    UNREALTOUR_API bool ParseHitBoxName(FName BoxName, FAIGridHit& OutHit);

    // Localized EN + zh-CN UI strings (explicit \uXXXX escapes, never over-translates car names/tags).
    UNREALTOUR_API const TCHAR* TriggerActionLabel();
    UNREALTOUR_API const TCHAR* ModalTitleLabel();
    UNREALTOUR_API const TCHAR* ModalSubtitleLabel();
    UNREALTOUR_API const TCHAR* PoolSectionHeaderLabel();
    UNREALTOUR_API const TCHAR* PoolSectionHintLabel();
    UNREALTOUR_API const TCHAR* SlotsSectionHeaderLabel();
    UNREALTOUR_API const TCHAR* SlotsSectionHintLabel();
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
