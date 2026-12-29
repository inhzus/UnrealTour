#pragma once

#include "CoreMinimal.h"
#include "../TourDisplay.h"
#include "../Menu/TourMenuModel.h"

class ATourDriver;
namespace TourVehicleRegistry { struct FVehicleEntry; }

// Pure state model, deterministic layout geometry, and test hook for the
// In-Game ESC Pause Menu (HUD & UI 2.0: RaceHud charcoal/amber palette,
// 1-line race summary strip, and inline RESTART RACE confirmation).
namespace TourPauseMenu
{
    enum class EOption : uint8
    {
        Resume = 0,
        Restart = 1,
        Settings = 2,
        ReturnToMenu = 3,
        ExitGame = 4,
        Count = 5
    };

    inline constexpr int32 OptionCount = int32(EOption::Count);

    // 1920x1080 design-space layout contract (scales cleanly across 1080p, 1440p, 4K, 16:10, and 21:9).
    inline constexpr float CardDesignW = 396.f;
    inline constexpr float CardDesignH = 480.f;
    inline constexpr float CardDesignX = (TourHudLayout::DesignRefW - CardDesignW) * 0.5f; // 762.f
    inline constexpr float CardDesignY = (TourHudLayout::DesignRefH - CardDesignH) * 0.5f; // 300.f

    inline constexpr float HeaderDesignH = 122.f;     // Title + Subtitle + 32 px 1-line Race Summary strip
    inline constexpr float SummaryStripOffsetY = 86.f;
    inline constexpr float SummaryStripDesignH = 30.f;
    inline constexpr float RowInsetX = 18.f;
    inline constexpr float RowStartOffsetY = 136.f;   // 122 header + 14 pad
    inline constexpr float RowDesignW = CardDesignW - RowInsetX * 2.f; // 360.f
    inline constexpr float RowDesignH = 52.f;
    inline constexpr float RowGapDesignY = 6.f;
    inline constexpr float RowStepDesignY = RowDesignH + RowGapDesignY; // 58.f
    inline constexpr float FooterDividerOffsetY = 436.f;
    inline constexpr float FooterDesignH = CardDesignH - FooterDividerOffsetY; // 44.f

    struct FState
    {
        bool bOpen = false;
        bool bOpenedSettingsFromPause = false;
        bool bRestartConfirmPending = false;
        int32 SelectedIndex = int32(EOption::Resume);
        int32 HoveredIndex = INDEX_NONE;
        uint64 OpenedFrame = 0;
        uint64 LastClickFrame = 0;
        FVector2D LastPointerSlate = FVector2D(-1., -1.);
        bool bHasPointerSample = false;

        void Open(uint64 Frame)
        {
            bOpen = true;
            bOpenedSettingsFromPause = false;
            bRestartConfirmPending = false;
            SelectedIndex = int32(EOption::Resume);
            HoveredIndex = INDEX_NONE;
            OpenedFrame = Frame;
            LastClickFrame = 0;
            bHasPointerSample = false;
        }

        void Close()
        {
            bOpen = false;
            bOpenedSettingsFromPause = false;
            bRestartConfirmPending = false;
            SelectedIndex = int32(EOption::Resume);
            HoveredIndex = INDEX_NONE;
            bHasPointerSample = false;
        }

        void CancelRestartConfirm()
        {
            bRestartConfirmPending = false;
        }

        void MoveSelection(int32 Delta)
        {
            if (Delta == 0) return;
            const int32 Step = Delta > 0 ? 1 : -1;
            SelectedIndex = ((SelectedIndex + Step) % OptionCount + OptionCount) % OptionCount;
            if (SelectedIndex != int32(EOption::Restart))
            {
                bRestartConfirmPending = false;
            }
        }

        void SetSelection(int32 Index)
        {
            if (Index >= 0 && Index < OptionCount)
            {
                SelectedIndex = Index;
                if (SelectedIndex != int32(EOption::Restart))
                {
                    bRestartConfirmPending = false;
                }
            }
        }

        EOption SelectedOption() const
        {
            return EOption(FMath::Clamp(SelectedIndex, 0, OptionCount - 1));
        }
    };

    UNREALTOUR_API const TCHAR* HeaderLabel();
    UNREALTOUR_API const TCHAR* ModeBadgeLabel(TourMenu::ERaceMode Mode);
    UNREALTOUR_API const TCHAR* OptionLabel(EOption Option);
    UNREALTOUR_API const TCHAR* RestartConfirmLabel();
    UNREALTOUR_API const TCHAR* RestartConfirmActionHint();
    UNREALTOUR_API const TCHAR* FooterHintLabel();
    UNREALTOUR_API FString FormatSubtitle(TourTrackRegistry::ETourCircuitId CircuitId, const TourVehicleRegistry::FVehicleEntry& Vehicle);
    UNREALTOUR_API FName OptionHitBoxName(EOption Option);
    UNREALTOUR_API bool ParseOptionHitBoxName(FName BoxName, EOption& OutOption);

    UNREALTOUR_API FTourHudRect ComputeCardRectDesign();
    UNREALTOUR_API FTourHudRect ComputeCardRectSlate();
    UNREALTOUR_API FTourHudRect ComputeRowRectDesign(int32 Index);
    UNREALTOUR_API FTourHudRect ComputeRowRectSlate(int32 Index);
    UNREALTOUR_API int32 HitTestOptionSlate(float SlateX, float SlateY);

    using FExitHook = TFunction<bool(ATourDriver&)>;
    UNREALTOUR_API void SetExitHook(FExitHook Hook);
    UNREALTOUR_API bool TryInterceptExit(ATourDriver& Driver);
}
