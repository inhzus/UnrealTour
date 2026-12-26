#pragma once

#include "CoreMinimal.h"
#include "../TourDisplay.h"
#include "../TourRaceSession.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/TourVehicleRegistry.h"

class ATourDriver;
namespace TourUI { struct FPanel; }

// Unified dark-glass Post-Race Finish Leaderboard Overlay (RFC Item 227 / Wave 1A Item 231).
// Pure 1920x1080 design-space layout mapped via TourHudLayout::DesignToSlate (5/6) onto the
// 1600x900 SScaleBox safe frame with ZERO SBackgroundBlur passes.
// Declared as free functions to keep a strict zero-conflict boundary from TourDisplay.h.
namespace TourRaceResults
{
    enum class EButton : uint8
    {
        RaceAgain    = 0,
        ReturnToMenu = 1,
        Count        = 2
    };

    inline constexpr int32 ButtonCount    = int32(EButton::Count);
    inline constexpr int32 MaxVisibleRows = 8;

    // 1920x1080 design-space card geometry (RFC Section 4.2).
    inline constexpr float CardDesignX      = 440.f;
    inline constexpr float CardDesignY      = 196.f;
    inline constexpr float CardDesignW      = 1040.f;
    inline constexpr float CardDesignH      = 688.f;

    inline constexpr float HeaderDesignH    = 116.f;
    inline constexpr float ColHeaderDesignH = 36.f;
    inline constexpr float RowDesignH       = 48.f;
    inline constexpr float TableDesignH     = RowDesignH * float(MaxVisibleRows); // 384 px
    inline constexpr float ActionsDesignH   = 108.f;
    inline constexpr float FooterDesignH    = 44.f;

    inline constexpr float ColHeaderDesignY = CardDesignY + HeaderDesignH;               // 312
    inline constexpr float TableDesignY     = ColHeaderDesignY + ColHeaderDesignH;       // 348
    inline constexpr float ActionsDesignY   = TableDesignY + TableDesignH;               // 732
    inline constexpr float FooterDesignY    = ActionsDesignY + ActionsDesignH;           // 840

    // Non-overlapping table column bands inside X = [440, 1480].
    inline constexpr float ColPosX      = 456.f;  inline constexpr float ColPosW      = 68.f;  // 456..524
    inline constexpr float ColDriverX   = 536.f;  inline constexpr float ColDriverW   = 460.f; // 536..996
    inline constexpr float ColTimeX     = 1004.f; inline constexpr float ColTimeW     = 184.f; // 1004..1188
    inline constexpr float ColPenaltyX  = 1196.f; inline constexpr float ColPenaltyW  = 120.f; // 1196..1316
    inline constexpr float ColBestLapX  = 1324.f; inline constexpr float ColBestLapW  = 140.f; // 1324..1464

    // Symmetric primary action buttons centered inside Actions band (Y = 732..840).
    inline constexpr float ButtonDesignW   = 340.f;
    inline constexpr float ButtonDesignH   = 56.f;
    inline constexpr float ButtonGapDesign = 36.f;
    inline constexpr float ButtonDesignY   = 758.f;
    inline constexpr float Button0DesignX  = CardDesignX + (CardDesignW - (ButtonDesignW * 2.f + ButtonGapDesign)) * 0.5f; // 602
    inline constexpr float Button1DesignX  = Button0DesignX + ButtonDesignW + ButtonGapDesign;                                // 978

    // Pure formatting & localization helpers (EN + zh-CN, zero UObject dependencies).
    UNREALTOUR_API FString FormatHeadline(bool bSpectate, int32 PlayerRank);
    UNREALTOUR_API FString FormatSubtitle(
        TourTrackRegistry::ETourCircuitId CircuitId,
        int32 LapCount,
        const TourVehicleRegistry::FVehicleEntry& Vehicle,
        bool bSpectate);
    UNREALTOUR_API FString FormatTotalTime(double Seconds);
    UNREALTOUR_API FString FormatGapToWinner(const TourRace::FCarRaceResult& Row);
    UNREALTOUR_API FString FormatPenalty(double PenaltySeconds);
    UNREALTOUR_API FString FormatBestLap(double BestLapSeconds);
    UNREALTOUR_API FString FormatDriverDisplayName(const TourRace::FCarRaceResult& Row);

    UNREALTOUR_API const TCHAR* ButtonLabel(EButton Button);
    UNREALTOUR_API const TCHAR* CleanRaceBadgeLabel();
    UNREALTOUR_API const TCHAR* TotalTimeLabel();
    UNREALTOUR_API const TCHAR* ColumnHeaderPos();
    UNREALTOUR_API const TCHAR* ColumnHeaderDriver();
    UNREALTOUR_API const TCHAR* ColumnHeaderTime();
    UNREALTOUR_API const TCHAR* ColumnHeaderPenalty();
    UNREALTOUR_API const TCHAR* ColumnHeaderBestLap();

    // Pure geometry & hit-testing (shared 1:1 between Slate draw, hitboxes, and unit tests).
    UNREALTOUR_API FTourHudRect ComputeCardRectDesign();
    UNREALTOUR_API FTourHudRect ComputeCardRectSlate();
    UNREALTOUR_API FTourHudRect ComputeRowRectDesign(int32 RowIndex);
    UNREALTOUR_API FTourHudRect ComputeButtonRectDesign(EButton Button);
    UNREALTOUR_API FTourHudRect ComputeButtonRectSlate(EButton Button);
    UNREALTOUR_API int32 HitTestButtonSlate(float SlateX, float SlateY);
    UNREALTOUR_API FName ButtonHitBoxName(EButton Button);
    UNREALTOUR_API bool ParseButtonHitBoxName(FName BoxName, EButton& OutButton);

    // Slate drawing & runtime interaction free functions (called from TourSlate.cpp & TourDisplay.cpp).
    void Draw(const TourUI::FPanel& Panel, const ATourDriver& Car);
    bool HandleHitBox(ATourDriver& Car, FName BoxName);
    bool HandlePointerClick(ATourDriver& Car, float SlateX, float SlateY);
    void UpdatePointerHover(ATourDriver& Car, float SlateX, float SlateY);

#if WITH_DEV_AUTOMATION_TESTS
    // Deterministic 8-car Silverstone GP preview fixture for automated tests & offscreen captures.
    UNREALTOUR_API TArray<TourRace::FCarRaceResult> BuildPreviewFixtureResults();
    bool IsPreviewOverlayRequested();
    void DrawPreviewFixture(
        const TourUI::FPanel& Panel,
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourVehicleRegistry::FVehicleEntry& Vehicle,
        int32 FocusedButtonIndex = 0);
#endif
}
