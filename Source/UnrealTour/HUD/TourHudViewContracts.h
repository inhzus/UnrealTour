#pragma once

#include "TourHudPalette.h"
#include "../TourMode.h"
#include "../TourDisplay.h"
#include "../Menu/TourLocalization.h"

namespace TourUI
{
// =========================================================================
// HUD & UI 2.0 Wave 1: 9-Anchor Responsive In-Race HUD Layout Engine
//   - Height-normalized design reference (RefH = 1080) on >= 16:9 screens
//     (16:9 = 1920x1080 exact 1:1 parity; 21:9 = 2560x1080 / 2580x1080 hugs
//     left/right edges to free 25%+ central viewport width).
//   - Width-preserving expansion on taller-than-16:9 screens (16:10 1920x1200
//     expands DesignH to 1200 so bottom strip stays anchored 24 px above bottom).
//   - Main Menu / Garage / Circuit / AI Grid / Settings stay strictly on their
//     1600x900 16:9 safe frame without modification.
// =========================================================================
enum class EHudAnchor : uint8
{
    TopLeft = 0,
    TopCenter = 1,
    TopRight = 2,
    MiddleLeft = 3,
    MiddleCenter = 4,
    MiddleRight = 5,
    BottomLeft = 6,
    BottomCenter = 7,
    BottomRight = 8
};

struct FHudViewportLayout
{
    float ViewportW = TourHudLayout::DesignRefW;
    float ViewportH = TourHudLayout::DesignRefH;
    float DesignW = TourHudLayout::DesignRefW;
    float DesignH = TourHudLayout::DesignRefH;
    float ExtraDesignW = 0.f;
    float ExtraDesignH = 0.f;
    float SlateW = TourHudLayout::SafeFrameW;
    float SlateH = TourHudLayout::SafeFrameH;
    float ExtraSlateW = 0.f;
    float ExtraSlateH = 0.f;
    float SafeMarginDesignX = 0.f;
    float SlateToPixelScale = TourHudLayout::DesignRefH / TourHudLayout::SafeFrameH; // 1.2f at 1080p
    float DesignToPixelScale = 1.f;
};

inline FHudViewportLayout ResolveHudViewportLayout(float ViewportW, float ViewportH, float SafeMarginPct = 0.f)
{
    FHudViewportLayout Out;
    if (!FMath::IsFinite(ViewportW) || !FMath::IsFinite(ViewportH) || ViewportW <= 1.f || ViewportH <= 1.f)
    {
        return Out;
    }

    constexpr float RefW = TourHudLayout::DesignRefW; // 1920.f
    constexpr float RefH = TourHudLayout::DesignRefH; // 1080.f
    constexpr float RefAspect = RefW / RefH;          // 16:9
    constexpr float K = TourHudLayout::DesignToSlate; // 5/6

    Out.ViewportW = ViewportW;
    Out.ViewportH = ViewportH;
    const float Aspect = FMath::Clamp(ViewportW / ViewportH, 1.25f, 3.60f);

    if (Aspect >= RefAspect - 1.e-4f)
    {
        // 16:9, 21:9, 32:9: height-normalized to RefH = 1080, horizontal canvas expands to full width.
        Out.DesignH = RefH;
        Out.DesignW = FMath::Max(RefW, RefH * Aspect);
        Out.DesignToPixelScale = ViewportH / RefH;
    }
    else
    {
        // 16:10 (e.g. 1920x1200) and narrower: width-normalized to RefW = 1920, vertical canvas expands downward.
        Out.DesignW = RefW;
        Out.DesignH = FMath::Max(RefH, RefW / Aspect);
        Out.DesignToPixelScale = ViewportW / RefW;
    }

    Out.ExtraDesignW = FMath::Max(0.f, Out.DesignW - RefW);
    Out.ExtraDesignH = FMath::Max(0.f, Out.DesignH - RefH);
    Out.SlateW = Out.DesignW * K;
    Out.SlateH = Out.DesignH * K;
    Out.ExtraSlateW = Out.ExtraDesignW * K;
    Out.ExtraSlateH = Out.ExtraDesignH * K;
    Out.SlateToPixelScale = Out.DesignToPixelScale / K;
    const float SafePct = FMath::IsFinite(SafeMarginPct) ? FMath::Clamp(SafeMarginPct, 0.f, 0.20f) : 0.f;
    Out.SafeMarginDesignX = SafePct * Out.ExtraDesignW * 0.5f;
    return Out;
}

inline V ComputeAnchorOffsetDesign(const FHudViewportLayout& Layout, EHudAnchor Anchor)
{
    float OffX = 0.f;
    float OffY = 0.f;
    switch (Anchor)
    {
        case EHudAnchor::TopLeft:
        case EHudAnchor::MiddleLeft:
        case EHudAnchor::BottomLeft:
            OffX = Layout.SafeMarginDesignX;
            break;
        case EHudAnchor::TopCenter:
        case EHudAnchor::MiddleCenter:
        case EHudAnchor::BottomCenter:
            OffX = Layout.ExtraDesignW * 0.5f;
            break;
        case EHudAnchor::TopRight:
        case EHudAnchor::MiddleRight:
        case EHudAnchor::BottomRight:
            OffX = Layout.ExtraDesignW - Layout.SafeMarginDesignX;
            break;
    }
    switch (Anchor)
    {
        case EHudAnchor::TopLeft:
        case EHudAnchor::TopCenter:
        case EHudAnchor::TopRight:
            OffY = 0.f;
            break;
        case EHudAnchor::MiddleLeft:
        case EHudAnchor::MiddleCenter:
        case EHudAnchor::MiddleRight:
            OffY = Layout.ExtraDesignH * 0.5f;
            break;
        case EHudAnchor::BottomLeft:
        case EHudAnchor::BottomCenter:
        case EHudAnchor::BottomRight:
            OffY = Layout.ExtraDesignH;
            break;
    }
    return V(OffX, OffY);
}

inline FTourHudRect ResolveAnchoredRectDesign(const FHudViewportLayout& Layout, EHudAnchor Anchor, const FTourHudRect& RefDesignRect)
{
    if (!RefDesignRect.bVisible) return {};
    const V Off = ComputeAnchorOffsetDesign(Layout, Anchor);
    return FTourHudRect{
        RefDesignRect.X + float(Off.X),
        RefDesignRect.Y + float(Off.Y),
        RefDesignRect.W,
        RefDesignRect.H,
        true
    };
}

inline FTourHudRect ResolveAnchoredRectPixels(const FHudViewportLayout& Layout, EHudAnchor Anchor, const FTourHudRect& RefDesignRect)
{
    const FTourHudRect D = ResolveAnchoredRectDesign(Layout, Anchor, RefDesignRect);
    if (!D.bVisible) return {};
    const float S = Layout.DesignToPixelScale;
    return FTourHudRect{D.X * S, D.Y * S, D.W * S, D.H * S, true};
}

// HUD 2.1 (G4): Edge-to-edge full-viewport modal scrim in design space (zero SafeMarginDesignX offset).
inline FTourHudRect ComputeModalScrimRectDesign(const FHudViewportLayout& Layout)
{
    return FTourHudRect{
        0.f,
        0.f,
        FMath::Max(TourHudLayout::DesignRefW, Layout.DesignW),
        FMath::Max(TourHudLayout::DesignRefH, Layout.DesignH),
        true
    };
}

// Scheme A2 6-car horizontal plaque rail across the bottom of the open Garage stage
// (X = 147..1555, Y = 738..824), shared 1:1 between TourSlateMenu.cpp and TourSlate.cpp hitboxes.
struct FGarageCardRect
{
    float X = 147.f;
    float Y = 738.f;
    float W = 226.f;
    float H = 86.f;
    bool bVisible = false;
};

inline FGarageCardRect ComputeGarageCardLayout(int32 NumVehicles, int32 /*SelectedVehicle*/, int32 Index)
{
    FGarageCardRect Out;
    if (NumVehicles <= 0 || Index < 0 || Index >= NumVehicles)
    {
        return Out;
    }
    constexpr float InnerX = MenuA2::ContentLeftX; // 147.f
    constexpr float InnerW = MenuA2::ContentW;     // 1408.f
    constexpr float Gap = 10.f;
    const int32 VisibleCount = FMath::Max(1, NumVehicles);
    const float CardW = FMath::FloorToFloat((InnerW - Gap * float(VisibleCount - 1)) / float(VisibleCount));
    Out.X = InnerX + float(Index) * (CardW + Gap);
    Out.Y = 738.f;
    Out.W = CardW;
    Out.H = 86.f;
    Out.bVisible = true;
    return Out;
}

// Scheme A2 flat machined paint plaque layout (56x32 px rectangular plaques, 64 px pitch):
// Home bottom-left (Y=796), Garage upper dock tier (Y=698). Locked 1:1 between paint & hitboxes.
inline constexpr float PaintPlaqueW = 56.f;
inline constexpr float PaintPlaqueH = 32.f;
inline constexpr float PaintPlaquePitch = 64.f;

inline FVector2D ComputePaintSwatchCenter(bool bGarage, int32 Index)
{
    const float CenterX = MenuA2::ContentLeftX + PaintPlaqueW * 0.5f + float(Index) * PaintPlaquePitch;
    return FVector2D(CenterX, bGarage ? 698.f : 796.f);
}

// =========================================================================
// Item 170: Upgraded P1+P2+P4 Electronics & Assists HUD Derivation Contract
// Pure read-only view & 1920x1080 design-space layout inside the unified
// 920x152 bottom-center strip (x=500..1420, y=904..1056).
// =========================================================================
struct FAssistHudRect
{
    float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
    bool bVisible = false;

    bool Intersects(const FAssistHudRect& Other) const
    {
        return bVisible && Other.bVisible &&
            X < Other.X + Other.W && X + W > Other.X &&
            Y < Other.Y + Other.H && Y + H > Other.Y;
    }

    bool Inside(float BoxX, float BoxY, float BoxW, float BoxH) const
    {
        return !bVisible || (X >= BoxX && Y >= BoxY && X + W <= BoxX + BoxW && Y + H <= BoxY + BoxH);
    }
};

struct FAssistTelemetryView
{
    FString GearModeText;
    bool bManualMode = false;
    bool bManualHold = false;
    bool bShowGearMode = false;

    int32 AbsModeIndex = 0;
    FString AbsValueText;
    bool bAbsOff = true;
    bool bAbsActive = false;
    float AbsIntensity = 0.f;

    FString TcLabel;
    FString TcValueText;
    int32 Tc1Step = 0;
    int32 Tc2Step = 0;
    int32 EtcsStep = 0;
    bool bTcOff = true;
    bool bTcActive = false;
    bool bTcIgnitionCutPulse = false;
    float TcIntensity = 0.f;

    FString TvText;
    int32 TvStep = 0;
    bool bShowTv = false;
    bool bTvActive = false;

    FString EspText;
    bool bShowEsp = false;
    bool bEspActive = false;

    FString LcText;
    bool bShowLc = false;

    FAssistHudRect AbsRect;
    FAssistHudRect TcRect;
    FAssistHudRect TvRect;
    FAssistHudRect EspRect;
    FAssistHudRect LcRect;
    FAssistHudRect GearRect;
    FAssistHudRect GearModeRect;
    FAssistHudRect SpeedRect;
    FAssistHudRect SpeedUnitRect;
};

inline int32 AssistLevelToStep10(double Level)
{
    if (!FMath::IsFinite(Level) || Level <= 0.005) return 0;
    return FMath::Clamp(FMath::RoundToInt(Level * 10.0), 1, 10);
}

inline FString FormatAbsShortValue(int32 AbsModeIndex, const FString& AbsLabel)
{
    const int32 Idx = FMath::Clamp(AbsModeIndex, 0, 4);
    if (Idx == 0) return TEXT("OFF");
    FString Upper = AbsLabel.TrimStartAndEnd().ToUpper();
    if (Upper == TEXT("DEFAULT")) Upper = TEXT("DEF");
    else if (Upper == TEXT("STRONG")) Upper = TEXT("STR");
    else if (Upper == TEXT("COMPETITION")) Upper = TEXT("COMP");
    else if (Upper.IsEmpty() || Upper == TEXT("OFF"))
    {
        static const TCHAR* Defaults[5] = {TEXT("OFF"), TEXT("COMP"), TEXT("WEAK"), TEXT("DEF"), TEXT("STR")};
        Upper = Defaults[Idx];
    }
    return FString::Printf(TEXT("%d %s"), Idx, *Upper);
}

inline FAssistTelemetryView EvaluateAssistTelemetryView(const FTourTelemetry& Data, bool bIsGT3)
{
    FAssistTelemetryView Out;
    const bool bStale = Data.IsStale();
    constexpr float OX = TourHudLayout::StripDesignX; // 500.f
    constexpr float OY = TourHudLayout::StripDesignY; // 904.f

    Out.AbsRect       = {OX + 248.f, OY +  80.f,  94.f, 26.f, !bStale};
    Out.TcRect        = {OX + 248.f, OY + 112.f,  94.f, 26.f, !bStale};
    Out.GearRect      = {OX + 348.f, OY +  76.f,  48.f, 48.f, true};
    Out.GearModeRect  = {OX + 348.f, OY + 126.f,  48.f, 18.f, true};
    Out.SpeedRect     = {OX + 403.f, OY +  72.f, 114.f, 54.f, true};
    Out.SpeedUnitRect = {OX + 403.f, OY + 127.f, 114.f, 17.f, true};

    Out.bShowGearMode = true;
    Out.bManualMode = !bStale && Data.bManualShiftMode;
    Out.bManualHold = !bStale && !Data.bManualShiftMode && Data.bManualShiftHold;
    Out.GearModeText = bStale ? TEXT("\u2014") : (Data.bManualShiftMode ? TEXT("MAN") : TEXT("AUTO"));

    if (bStale)
    {
        return Out;
    }

    Out.AbsModeIndex = FMath::Clamp(Data.AbsModeIndex, 0, 4);
    Out.bAbsOff = (Out.AbsModeIndex == 0);
    Out.AbsValueText = FormatAbsShortValue(Out.AbsModeIndex, Data.AbsLabel);
    const bool bAbsRawOrHeld = Data.bAbsActive || (Data.AbsState == ETourAidState::Active);
    Out.bAbsActive = !Out.bAbsOff && bAbsRawOrHeld;
    if (Out.bAbsActive)
    {
        const double RawInt = FMath::IsFinite(Data.AbsIntensity) ? FMath::Clamp(Data.AbsIntensity, 0., 1.) : 0.;
        Out.AbsIntensity = float(FMath::Max(RawInt, Data.bAbsActive ? 0.30 : 0.22));
    }

    const bool bTcRawOrHeld = Data.bTcActive || (Data.TcState == ETourAidState::Active);
    if (bIsGT3)
    {
        Out.TcLabel = TEXT("TC");
        Out.Tc1Step = AssistLevelToStep10(Data.Tc1Level);
        Out.Tc2Step = AssistLevelToStep10(Data.Tc2Level);
        Out.bTcOff = (Out.Tc1Step == 0);
        Out.TcValueText = Out.bTcOff
            ? FString(TEXT("OFF"))
            : FString::Printf(TEXT("%d/%d"), Out.Tc1Step, Out.Tc2Step);
        Out.bTcActive = !Out.bTcOff && bTcRawOrHeld;
        Out.bTcIgnitionCutPulse = Out.bTcActive && Data.bTcIgnitionCutPulse;
    }
    else
    {
        Out.TcLabel = TEXT("eTCS");
        Out.EtcsStep = AssistLevelToStep10(Data.EtcsLevel);
        Out.bTcOff = (Out.EtcsStep == 0);
        Out.TcValueText = Out.bTcOff
            ? FString(TEXT("OFF"))
            : FString::FromInt(Out.EtcsStep);
        Out.bTcActive = !Out.bTcOff && bTcRawOrHeld;
        Out.bTcIgnitionCutPulse = false;
    }
    if (Out.bTcActive)
    {
        const double RawInt = FMath::IsFinite(Data.TcIntensity) ? FMath::Clamp(Data.TcIntensity, 0., 1.) : 0.;
        Out.TcIntensity = float(FMath::Max(RawInt, Data.bTcActive ? 0.30 : 0.22));
    }

    const bool bTvSupported = !bIsGT3 && Data.bTorqueVectoringSupported;
    const double TvLevel = FMath::IsFinite(Data.TorqueVectoringLevel) ? Data.TorqueVectoringLevel : 0.;
    if (bTvSupported && TvLevel > 0.01)
    {
        Out.TvStep = AssistLevelToStep10(TvLevel);
        Out.TvText = FString::Printf(TEXT("TV %d"), Out.TvStep);
        Out.bShowTv = true;
        Out.bTvActive = FMath::IsFinite(Data.AssistVectorBias) && (FMath::Abs(Data.AssistVectorBias) > 0.02);
    }

    const double EscLevel = FMath::IsFinite(Data.EscLevel) ? Data.EscLevel : 0.;
    if (EscLevel > 0.01 || Data.bEscActive)
    {
        Out.EspText = TEXT("ESP");
        Out.bShowEsp = true;
        Out.bEspActive = Data.bEscActive;
    }

    if (Data.bLaunchControlActive)
    {
        Out.LcText = TEXT("LC");
        Out.bShowLc = true;
    }

    if (!bIsGT3)
    {
        if (Out.bShowLc)
        {
            if (Out.bShowTv)  Out.TvRect  = {OX + 524.f, OY + 114.f, 52.f, 24.f, true};
            if (Out.bShowEsp) Out.EspRect = {OX + 580.f, OY + 114.f, 52.f, 24.f, true};
            Out.LcRect = {OX + 636.f, OY + 114.f, 36.f, 24.f, true};
        }
        else
        {
            if (Out.bShowTv)  Out.TvRect  = {OX + 524.f, OY + 114.f, 70.f, 24.f, true};
            if (Out.bShowEsp) Out.EspRect = {OX + 598.f, OY + 114.f, 74.f, 24.f, true};
        }
    }
    else
    {
        if (Out.bShowLc)
        {
            Out.LcRect = {OX + 636.f, OY + 114.f, 36.f, 24.f, true};
            if (Out.bShowEsp) Out.EspRect = {OX + 562.f, OY + 114.f, 70.f, 24.f, true};
        }
        else if (Out.bShowEsp)
        {
            Out.EspRect = {OX + 602.f, OY + 114.f, 70.f, 24.f, true};
        }
    }

    return Out;
}

// =========================================================================
// Standings Tower Row View + HUD & UI 2.0 GAP / INT Mode Contract (100% EN)
// =========================================================================
enum class EStandingsGapMode : uint8
{
    GapToLeader = 0,
    IntervalToAhead = 1
};

UNREALTOUR_API EStandingsGapMode GetStandingsGapMode();
UNREALTOUR_API void SetStandingsGapMode(EStandingsGapMode Mode);
UNREALTOUR_API EStandingsGapMode ToggleStandingsGapMode();
UNREALTOUR_API const TCHAR* StandingsModeHeaderLabel(EStandingsGapMode Mode);
UNREALTOUR_API FString FormatStandingsRowGapOrInt(
    const TArray<TourRace::FCarStanding>& Rows,
    int32 RowIndex,
    EStandingsGapMode Mode,
    bool bGridHold);

inline FTourHudRect StandingsGapModeToggleRectDesign()
{
    // Right portion of the Standings header (PanelX=32, PanelW=268, HeaderH=45).
    return FTourHudRect{
        TourHudLayout::LeftRailDesignX + TourHudLayout::LeftRailDesignW - 84.f,
        TourHudLayout::LeftRailDesignTopY,
        84.f,
        TourHudLayout::OrderHeaderDesignH,
        true
    };
}

enum class EGapTrend : uint8
{
    Steady  = 0,
    Closing = 1, // Gap shrinking (attacker catching car ahead)
    Opening = 2  // Gap growing (car ahead pulling away)
};

inline EGapTrend EvaluateGapTrend(double GapTrendSecPerSec, bool bHasTrend)
{
    if (!bHasTrend || !FMath::IsFinite(GapTrendSecPerSec))
    {
        return EGapTrend::Steady;
    }
    if (GapTrendSecPerSec <= -TourRace::FLiveRaceAwarenessTracker::GapTrendDisplayMinSps)
    {
        return EGapTrend::Closing;
    }
    if (GapTrendSecPerSec >= TourRace::FLiveRaceAwarenessTracker::GapTrendDisplayMinSps)
    {
        return EGapTrend::Opening;
    }
    return EGapTrend::Steady;
}

struct FStandingsRowView
{
    ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
    FString ShortTag;
    C AccentColor = RaceHud::NeutralBar;
    C TagFillColor = FLinearColor(0.f, 0.f, 0.f, 0.f);
    C TagTextColor = RaceHud::Secondary;
    bool bFocused = false;
    bool bHasFastestLap = false;
    bool bRecovering = false;
    EGapTrend GapTrend = EGapTrend::Steady;

    FAssistHudRect RowRect;
    FAssistHudRect FastestLapBarRect;
    FAssistHudRect RankRect;
    FAssistHudRect VehicleAccentRect;
    FAssistHudRect VehicleTagRect;
    FAssistHudRect DriverCodeRect;
    FAssistHudRect GapRect;
};

inline FStandingsRowView EvaluateStandingsRowView(
    const TourRace::FCarStanding& Row, int32 DisplayRowIndex, bool bFocused)
{
    const auto& Spec = TourVehicleRegistry::GetVehicleSpec(Row.VehicleId);
    const float PanelX = TourHudLayout::LeftRailDesignX; // 32.f
    const float PanelW = TourHudLayout::LeftRailDesignW; // 268.f
    const float RowH = TourHudLayout::OrderRowDesignH;   // 38.f
    const float RowY = TourHudLayout::LeftRailDesignTopY + TourHudLayout::OrderHeaderDesignH + float(DisplayRowIndex) * RowH;

    FStandingsRowView Out;
    Out.VehicleId = Spec.Model;
    Out.ShortTag = Spec.HudShortTag;
    Out.AccentColor = bFocused ? RaceHud::Surface : RaceHud::NeutralBar;
    Out.TagFillColor = FLinearColor(0.f, 0.f, 0.f, 0.f);
    Out.TagTextColor = bFocused ? RaceHud::Surface : RaceHud::Secondary;
    Out.bFocused = bFocused;
    Out.bHasFastestLap = Row.bHasFastestLap;
    Out.bRecovering = Row.bRecovering;
    Out.GapTrend = EvaluateGapTrend(Row.GapTrendSecPerSec, Row.bHasGapTrend);

    Out.RowRect           = {PanelX, RowY, PanelW, RowH, true};
    Out.FastestLapBarRect = {PanelX, RowY + 3.f, 4.f, RowH - 6.f, Row.bHasFastestLap};
    Out.RankRect          = {40.f,   RowY,        24.f, RowH, true};
    Out.VehicleAccentRect = {68.f,   RowY + 11.f,  3.f, 16.f, true};
    Out.VehicleTagRect    = {73.f,   RowY + 10.f, 38.f, 18.f, true};
    Out.DriverCodeRect    = {116.f,  RowY,        54.f, RowH, true};
    Out.GapRect           = {176.f,  RowY,       110.f, RowH, true};
    return Out;
}

// =========================================================================
// HUD 2.2B: Shared EV Power Rail, Driving Left-Wing Cues & 1080p Micro-Font Contracts
// =========================================================================
struct FEvPowerRailView
{
    bool bValid = false;
    bool bRegen = false;
    int32 RoundedKw = 0;
    float SignedFrac = 0.f; // [-1..0] regen, [0..+1] drive
};

UNREALTOUR_API FEvPowerRailView EvaluateEvPowerRailView(double DcKw, bool bStale);

namespace DrivingWingHud
{
    inline constexpr float CellOriginLocalX = 18.f;
    inline constexpr float CellOriginLocalY = 20.f;
    inline constexpr float CellPitchX       = 102.f;
    inline constexpr float CellPitchY       = 62.f;
    inline constexpr float RibHeightDesign  = 28.f;
    inline constexpr float RibBedAlpha      = 0.30f;

    // Per-wheel Water Lift micro-cue (9 x 17 at CellX - 16, CellY + 20)
    inline constexpr float WaterLiftOffsetX = -16.f;
    inline constexpr float WaterLiftOffsetY = 20.f;
    inline constexpr float WaterLiftW       = 9.f;
    inline constexpr float WaterLiftH       = 17.f;

    // Front & Rear Axle Brake Heat 14 x 14 disc+caliper symbols at (220, 36) and (220, 98)
    inline constexpr float BrakeFrontLocalX = 220.f;
    inline constexpr float BrakeFrontLocalY = 36.f;
    inline constexpr float BrakeRearLocalX  = 220.f;
    inline constexpr float BrakeRearLocalY  = 98.f;
    inline constexpr float BrakeBedRadius   = 7.f;
    inline constexpr float BrakeRingRadius  = 5.f;
    inline constexpr float BrakeRingStroke  = 1.6f;
    inline constexpr float BrakeHubRadius   = 1.4f;
    inline constexpr float BrakeCaliperOffX = 2.f;
    inline constexpr float BrakeCaliperOffY = -4.f;
    inline constexpr float BrakeCaliperW    = 4.f;
    inline constexpr float BrakeCaliperH    = 8.f;
}

struct FDrivingLeftWingCuesView
{
    bool bUsageValid[4] = {};
    int32 RibFillHeightPx[4] = {};
    bool bWaterLiftVisible[4] = {};
    FAssistHudRect WaterLiftBedRectsDesign[4];

    ETourBrakeHeatCueState FrontBrakeState = ETourBrakeHeatCueState::Cool;
    ETourBrakeHeatCueState RearBrakeState = ETourBrakeHeatCueState::Cool;
    bool bFrontBrakeVisible = false;
    bool bRearBrakeVisible = false;
    C FrontBrakeColor = RaceHud::FocusAmber;
    C RearBrakeColor = RaceHud::FocusAmber;
    FAssistHudRect FrontBrakeBoundsDesign;
    FAssistHudRect RearBrakeBoundsDesign;
};

UNREALTOUR_API bool ShouldShowWheelWaterLiftCue(double HydroplaneFactor, bool bHydroplaneValid, bool bStale);
UNREALTOUR_API FDrivingLeftWingCuesView EvaluateDrivingLeftWingCuesView(const FTourTelemetry& Data);

namespace MicroFontHud
{
    // Exact 7 Bold HudText bumps (HUD 2.2B Section 5): nominal -> 11 px, min -> 9.5/10 px, unchanged width caps.
    inline constexpr float DeltaLabelEm          = 11.f;
    inline constexpr float DeltaLabelMinEm       = 9.5f;
    inline constexpr float DeltaLabelMaxW        = 48.f;

    inline constexpr float PredLabelEm           = 11.f;
    inline constexpr float PredLabelMinEm        = 9.5f;
    inline constexpr float PredLabelMaxW         = 106.f;

    inline constexpr float SectorDeltaLabelEm    = 11.f;
    inline constexpr float SectorDeltaLabelMinEm = 10.f;
    inline constexpr float SectorDeltaLabelMaxW  = 104.f;

    inline constexpr float MfdTabEm              = 11.f;
    inline constexpr float MfdTabMinEm           = 9.5f;
    inline constexpr float MfdTabMaxW            = 29.f;

    inline constexpr float MfdFooterEm           = 11.f;
    inline constexpr float MfdFooterMinEm        = 9.5f;
    inline constexpr float MfdFooterMaxW         = 288.f;

    inline constexpr float RadarProxEm           = 11.f;
    inline constexpr float RadarProxMinEm        = 10.f;
    inline constexpr float RadarProxMaxW         = 52.f;

    inline constexpr float RadarRangeEm          = 11.f;
    inline constexpr float RadarRangeMinEm       = 10.f;
    inline constexpr float RadarRangeMaxW        = 44.f;
}

// =========================================================================
// Item 281: Full Overhaul Bottom Instrument Strip Contract (920 x 152 @ 500, 904)
// =========================================================================
struct FBottomHudV4View
{
    ETourBrakeCuePhase CuePhase = ETourBrakeCuePhase::Idle;
    bool bCueAllowed = false;
    bool bCueBraking = false;
    bool bShowCueBed = true;
    bool bShowPrepareInset = false;
    bool bShowBrakeCell = false;
    bool bPulseUrgentBorder = false;
    float PrepareProgress = 0.f;
    C BackgroundColor = FLinearColor::Black;

    float SpeedAnchorDesignX = TourHudLayout::StripSpeedCenterDesignX;

    bool bShowIdleModel = false;
    bool bShowIdleProtect = false;
    FString IdleCenterText;
    FString TurnLabel = TEXT("TURN");
    FString TurnNumberText;
    FString TargetLabel = TEXT("TARGET");
    FString TargetNumberText;
    FString CenterActionText;

    FString GearText;
    FString GearModeText;
    FString SpeedText;
    FString SpeedUnitText = TEXT("KM/H");
    FString RightTopText;
    FString RightTopKwText;
    FString RightBottomText;
    bool bRightBottomIsProtect = false;
    bool bEvCombinedTopRow = false;
    bool bEvPowerValid = false;
    bool bEvRegen = false;
    float EvBarSignedFrac = 0.f;
    int32 SuggestedGear = 0;

    float GCenterDesignX = TourHudLayout::StripDesignX + 755.f;
    float GCenterDesignY = TourHudLayout::StripDesignY + 65.f;
    float GInnerRadiusDesign = 24.f;
    float GOuterRadiusDesign = 48.f;
    float GDotDesignX = TourHudLayout::StripDesignX + 755.f;
    float GDotDesignY = TourHudLayout::StripDesignY + 65.f;
    bool bShowGDot = false;
    FString GScalarText;

    FAssistHudRect RpmRailRect;
    FAssistHudRect CueBedRect;
    FAssistHudRect CueTurnSlotRect;
    FAssistHudRect CueCenterCellRect;
    FAssistHudRect CueTargetSlotRect;
    FAssistHudRect RightTopRect;
    FAssistHudRect RightBottomRect;
};

inline FBottomHudV4View EvaluateBottomHudV4View(
    const FTourTelemetry& Data,
    ETourVehicleId VehicleId,
    bool bIsGT3,
    bool bShowCue,
    bool bWrongWay,
    bool bManualDrive,
    bool bViewingOwnCar,
    const TourDrive::FBrakeCue& Cue,
    double SpeedKph,
    float BrakeInput,
    double WheelRadiusM,
    double FinalDrive,
    const double (&GearRatios)[6],
    double RedlineRpm,
    const FAssistTelemetryView& Assists,
    bool bFinishSequenceActive = false)
{
    FBottomHudV4View Out;
    constexpr float OX = TourHudLayout::StripDesignX; // 500.f
    constexpr float OY = TourHudLayout::StripDesignY; // 904.f
    const bool bStale = Data.IsStale();

    Out.SpeedAnchorDesignX = TourHudLayout::StripDesignX + 0.5f * TourHudLayout::StripDesignW; // 960.f
    Out.RpmRailRect       = {OX + 251.f, OY +  12.f, 417.f,  7.f, true};
    Out.CueBedRect        = {OX + 248.f, OY +  26.f, 424.f, 40.f, true};
    Out.CueTurnSlotRect   = {OX + 248.f, OY +  26.f, 110.f, 40.f, true};
    Out.CueCenterCellRect = {OX + 358.f, OY +  26.f, 204.f, 40.f, true};
    Out.CueTargetSlotRect = {OX + 562.f, OY +  26.f, 110.f, 40.f, true};
    Out.RightTopRect      = {OX + 524.f, OY +  78.f, 148.f, 28.f, true};
    Out.RightBottomRect   = {OX + 524.f, OY + 114.f, 148.f, 26.f, false};

    const bool bAbsActive = !bStale && (Data.AbsModeIndex > 0) && (Data.bAbsActive || Data.AbsState == ETourAidState::Active);
    Out.bCueAllowed = bShowCue && !bWrongWay && bManualDrive && bViewingOwnCar && !bStale && !bFinishSequenceActive;
    Out.CuePhase = TourHudLayout::EvaluateBrakeCuePhase(Out.bCueAllowed, Cue, SpeedKph, BrakeInput, bAbsActive);
    Out.bCueBraking = (Out.CuePhase == ETourBrakeCuePhase::BrakeOptimal
        || Out.CuePhase == ETourBrakeCuePhase::BrakeUrgent
        || Out.CuePhase == ETourBrakeCuePhase::BrakeResponding);
    if (Out.CuePhase == ETourBrakeCuePhase::Prepare)
    {
        Out.PrepareProgress = TourHudLayout::ComputeBrakePrepareProgress(Cue, SpeedKph);
    }
    else if (Out.bCueBraking)
    {
        Out.PrepareProgress = 1.f;
    }
    Out.BackgroundColor = TourHudLayout::SelectHudV4BackgroundColor(Out.CuePhase, Out.PrepareProgress);
    Out.TurnLabel = TourHudLayout::BrakeTurnLabel();
    Out.TargetLabel = TourHudLayout::BrakeTargetLabel();

    Out.bShowCueBed = true;
    if (Out.CuePhase == ETourBrakeCuePhase::Idle)
    {
        Out.TurnNumberText = TEXT("\u2014");
        Out.TargetNumberText = TEXT("\u2014");
        if (!bStale && bIsGT3 && Data.bOverRevProtected)
        {
            Out.bShowIdleProtect = true;
            Out.IdleCenterText = TourHudLayout::OverRevProtectLabel();
        }
        else
        {
            const auto& Spec = TourVehicleRegistry::GetVehicleSpec(VehicleId);
            Out.bShowIdleModel = !FString(Spec.HudModelLabel).IsEmpty();
            Out.IdleCenterText = Spec.HudModelLabel;
        }
    }
    else
    {
        Out.TurnNumberText = TourHudLayout::FormatV4TurnNumber(Cue.Turn);
        Out.TargetNumberText = TourHudLayout::FormatV4TargetKph(Cue.TargetKph);

        if (Out.CuePhase == ETourBrakeCuePhase::Prepare)
        {
            Out.bShowPrepareInset = true;
            Out.CenterActionText = TourHudLayout::FormatV4PrepareAction(Cue.MarginM);
        }
        else if (Out.bCueBraking)
        {
            Out.bShowBrakeCell = true;
            Out.CenterActionText = TourHudLayout::BrakeCueLabel();
            Out.bPulseUrgentBorder = (Out.CuePhase == ETourBrakeCuePhase::BrakeUrgent);
        }
    }

    if (bStale)
    {
        Out.GearText = TEXT("\u2014");
        Out.GearModeText = TEXT("\u2014");
    }
    else
    {
        Out.GearText = bIsGT3
            ? ((Data.Gear < 0) ? FString(TEXT("R")) : (Data.Gear == 0) ? FString(TEXT("N")) : FString::FromInt(Data.Gear))
            : ((Data.SignedSpeedKph < -0.8) ? FString(TEXT("R")) : FString(TEXT("D")));
        Out.GearModeText = Data.bManualShiftMode ? TEXT("MAN") : TEXT("AUTO");
    }

    Out.SpeedText = (bStale || !FMath::IsFinite(Data.SignedSpeedKph))
        ? FString(TEXT("\u2014"))
        : FString::FromInt(FMath::RoundToInt32(FMath::Abs(Data.SignedSpeedKph)));
    Out.SpeedUnitText = TEXT("KM/H");

    const FEvPowerRailView EvPower = EvaluateEvPowerRailView(Data.DCKW, bStale);
    Out.bEvPowerValid = !bIsGT3 && EvPower.bValid;
    Out.bEvRegen = !bIsGT3 && EvPower.bRegen;
    Out.EvBarSignedFrac = !bIsGT3 ? EvPower.SignedFrac : 0.f;
    if (bIsGT3)
    {
        if (bStale)
        {
            Out.RightTopText = TEXT("\u2014");
        }
        else
        {
            Out.RightTopText = FMath::IsFinite(Data.Rpm)
                ? FString::FromInt(FMath::Max(0, FMath::RoundToInt32(Data.Rpm)))
                : FString(TEXT("\u2014"));

            if (Out.CuePhase != ETourBrakeCuePhase::Idle && Data.bOverRevProtected)
            {
                Out.bRightBottomIsProtect = true;
                Out.RightBottomText = TourHudLayout::OverRevProtectLabel();
                Out.RightBottomRect.bVisible = true;
            }
            else if (!Assists.bShowLc && (Out.CuePhase == ETourBrakeCuePhase::Prepare || Out.bCueBraking))
            {
                Out.SuggestedGear = TourHudLayout::ComputeSuggestedTargetGear(
                    true, Cue.TargetKph, Data.Gear, WheelRadiusM, FinalDrive, GearRatios, RedlineRpm);
                if (Out.SuggestedGear > 0)
                {
                    Out.RightBottomText = TourHudLayout::FormatV4NextGear(Out.SuggestedGear);
                    Out.RightBottomRect.bVisible = true;
                }
            }
        }
    }
    else
    {
        const FString SocStr = (bStale || !FMath::IsFinite(Data.BatterySocPct))
            ? FString(TEXT("\u2014% SOC"))
            : FString::Printf(TEXT("%d%% SOC"), FMath::RoundToInt32(Data.BatterySocPct));
        FString KwStr = TEXT("\u2014 kW");
        if (EvPower.bValid)
        {
            KwStr = (EvPower.RoundedKw < 0)
                ? FString::Printf(TEXT("\u2212%d kW"), -EvPower.RoundedKw)
                : FString::Printf(TEXT("%d kW"), EvPower.RoundedKw);
        }

        const bool bHasEvLowerBadges = !bStale && (Assists.bShowTv || Assists.bShowEsp || Assists.bShowLc);
        if (bHasEvLowerBadges)
        {
            Out.bEvCombinedTopRow = true;
            Out.RightTopText = SocStr;
            Out.RightTopKwText = KwStr;
        }
        else
        {
            Out.bEvCombinedTopRow = false;
            Out.RightTopText = KwStr;
            Out.RightBottomText = SocStr;
            Out.RightBottomRect = {OX + 524.f, OY + 122.f, 148.f, 20.f, true};
        }
    }

    const double DispLatG = Data.bHudAccelInit ? Data.HudLatG : Data.LateralG;
    const double DispLongG = Data.bHudAccelInit ? Data.HudLongG : Data.LongitudinalG;
    const bool bFiniteG = FMath::IsFinite(DispLatG) && FMath::IsFinite(DispLongG);
    if (!bStale && bFiniteG)
    {
        double Lx = DispLatG;
        double Ly = DispLongG;
        const double Mag = FMath::Sqrt(Lx * Lx + Ly * Ly);
        if (Mag > 2.0)
        {
            const double S = 2.0 / Mag;
            Lx *= S;
            Ly *= S;
        }
        Out.GDotDesignX = Out.GCenterDesignX + Out.GInnerRadiusDesign * float(Lx);
        Out.GDotDesignY = Out.GCenterDesignY - Out.GInnerRadiusDesign * float(Ly);
        Out.bShowGDot = true;
        Out.GScalarText = FString::Printf(TEXT("%.2f G"), Mag);
    }
    else
    {
        Out.bShowGDot = false;
        Out.GScalarText = TEXT("\u2014 G");
    }

    return Out;
}

// =========================================================================
// HUD & UI 2.0 Wave 1: Continuous Full-Lap Delta Bar Contract (100% EN)
//   - Exact 280 x 22 bidirectional bar at (820, 44, 280, 22) + 280 x 16
//     numeric readout cap at (820, 28, 280, 16) -> total Y = 28..66.
//   - Strictly 4 px clear above Alert Banner (Y = 70..126), 82 px clear
//     above PhysicsDebug Full (Y = 148), 838 px clear above Strip (Y = 904).
//   - Left = Red (+slower), Right = Green (-faster), clamped [-1.0s, +1.0s].
// =========================================================================
namespace DeltaBarHud
{
    inline constexpr float HeaderDesignX      = 820.f;
    inline constexpr float HeaderDesignY      = 28.f;
    inline constexpr float HeaderDesignW      = 280.f;
    inline constexpr float HeaderDesignH      = 16.f;

    inline constexpr float BarDesignX         = 820.f;
    inline constexpr float BarDesignY         = 44.f;
    inline constexpr float BarDesignW         = 280.f;
    inline constexpr float BarDesignH         = 22.f;

    inline constexpr float TotalDesignX       = 820.f;
    inline constexpr float TotalDesignY       = 28.f;
    inline constexpr float TotalDesignW       = 280.f;
    inline constexpr float TotalDesignH       = 38.f; // 28..66 (4 px above Alert Y=70)

    inline constexpr double FullScaleSeconds  = 1.0;  // [-1.0s .. +1.0s] saturation span
    inline constexpr double NeutralDeadbandS  = 0.005;
}

struct FContinuousDeltaSnapshot
{
    bool bHasReference = false;
    bool bDeltaValid = false;
    double FullLapDeltaS = 0.0;      // < 0 faster, > 0 slower (continuous across S1->S2->S3)
    double ReferenceLapS = 0.0;
    double PredictedLapS = 0.0;
    double LastLapS = 0.0;
    double BestSectorS[3] = {0.0, 0.0, 0.0};
    double RefSectorS[3] = {0.0, 0.0, 0.0};
    double CurrentSectorS[3] = {0.0, 0.0, 0.0};
    int32 LastCompletedSector = 0;   // 1..3 when a sector boundary was recently crossed
    double LastSectorDeltaS = 0.0;
    bool bHasLastSectorDelta = false;
};

struct FDeltaBarView
{
    bool bVisible = false;
    bool bFaster = false;
    bool bSlower = false;
    double DeltaS = 0.0;
    double PredictedLapS = 0.0;
    // Normalized signed fill in [-1.0, +1.0]: negative = left (red/slower), positive = right (green/faster).
    float SignedBarNorm = 0.f;
    FString LabelText = TEXT("DELTA");
    FString DeltaText;
    FString PredText;
    C BarColor = RaceHud::Primary;
    C DeltaTextColor = RaceHud::Primary;
    FAssistHudRect HeaderRectDesign;
    FAssistHudRect BarRectDesign;
    FAssistHudRect TotalRectDesign;
};

UNREALTOUR_API FContinuousDeltaSnapshot GetContinuousDeltaSnapshot(const FTourTelemetry& Telemetry);
UNREALTOUR_API void ResetContinuousDeltaSnapshot(const FTourTelemetry& Telemetry);
UNREALTOUR_API FDeltaBarView EvaluateDeltaBarView(
    const FContinuousDeltaSnapshot& Snap,
    bool bHudVisible,
    bool bLapValid,
    bool bGridHold,
    bool bStartLightsVisible,
    bool bRecoveryPromptVisible,
    bool bInMenu,
    bool bSettingsOpen,
    bool bInspect,
    bool bResultsOpen = false);

// =========================================================================
// HUD & UI 2.0 Wave 2: Single-Slot 100% English D-Pad MFD Contract
//   - Docked at BottomRight: (1584, 852, 304 x 204) in 1920x1080 design space.
//   - 24 px clear right of Option A Micro-Radar Dock (1448..1560), right edge
//     aligned with Timing/Minimap (1888), bottom aligned with Strip (1056).
//   - 4 pages: ELECTRONICS (Physics 1.7 FTourMfdTelemetry), TYRES & BRAKES,
//     RELATIVE (loop-wrapped live track relative gap), STINT (pace + damage).
//   - STRICTLY 100% English-only, ZERO CJK under every UI locale.
// =========================================================================
namespace MfdHud
{
    inline constexpr float PanelDesignX   = 1584.f;
    inline constexpr float PanelDesignY   = 852.f;
    inline constexpr float PanelDesignW   = 304.f; // 1584..1888 (aligned with right rail 1528+360)
    inline constexpr float PanelDesignH   = 204.f; // 852..1056 (aligned with strip bottom 904+152)
    inline constexpr float HeaderDesignH  = 28.f;
    inline constexpr float BodyDesignH    = 152.f;
    inline constexpr float FooterDesignH  = 24.f;
    inline constexpr double KPaToPsi      = 0.1450377377;
}

enum class EMfdPage : uint8
{
    Off = 0,
    Electronics = 1,
    TyresBrakes = 2,
    Relative = 3,
    Stint = 4,
    Count = 5
};

UNREALTOUR_API EMfdPage GetMfdPinnedPage();
UNREALTOUR_API void SetMfdPinnedPage(EMfdPage Page);
UNREALTOUR_API EMfdPage CycleMfdPage(int32 Delta = 1);
UNREALTOUR_API const TCHAR* MfdPageTitle(EMfdPage Page);
UNREALTOUR_API const TCHAR* MfdPageShortTab(EMfdPage Page);

struct FMfdEffectivePageView
{
    bool bVisible = false;
    bool bAutoPopupActive = false;
    EMfdPage EffectivePage = EMfdPage::Off;
    float Opacity = 0.f;
    float InteractiveFocusAlpha = 0.f; // Driven by Physics 1.7 Instruments.Mfd.ActiveAlpha
    FTourHudRect PanelRectDesign;
};

struct FMfdElectronicsRowView
{
    ETourMfdRow RowId = ETourMfdRow::BrakeBias;
    FString Label;
    FString ValueText;
    FString SubText;
    float BarFill01 = 0.f;
    bool bSelected = false;
    bool bEditable = true;
    C ValueColor = RaceHud::Primary;
};

struct FMfdElectronicsView
{
    bool bIsGT3 = false;
    bool bBrakeBiasEditable = false;
    ETourMfdRow SelectedRow = ETourMfdRow::BrakeBias;
    float FocusAlpha = 0.f;
    FMfdElectronicsRowView Rows[3];
    FString FooterHint;
};

struct FMfdTyreCornerView
{
    const TCHAR* CornerTag = TEXT("FL");
    FString TempText;
    FString PressureText;
    FString LifeText;
    float TempC = 0.f;
    float LifeFrac01 = 1.f;
    float HydroplaneFactor = 0.f;
    bool bThermalValid = false;
    bool bDamaged = false;
    bool bAquaplaning = false;
    C TempColor = RaceHud::Secondary;
};

struct FMfdTyresBrakesView
{
    FMfdTyreCornerView Corners[4];
    FString DiscTempText;
    FString RearDiscTempText;
    FString PadTempText;
    FString FluidTempText;
    FString BrakeStatusText;
    bool bAnyAquaplaning = false;
    bool bRearDiscValid = false;
    FString AquaStatusText;
    C BrakeStatusColor = RaceHud::Positive;
    C DiscColor = RaceHud::Primary;
    C RearDiscColor = RaceHud::Secondary;
    FString FooterHint;
};

enum class EMfdRelativeLapClass : uint8
{
    SameLap = 0,
    AheadLap = 1,   // Rival is >= 1 lap ahead (blue-flag caution)
    BehindLap = 2   // Rival is >= 1 lap behind (lapped traffic)
};

struct FMfdRelativeRowView
{
    int32 CarIndex = -1;
    int32 Rank = 1;
    FString PosText;
    FString VehicleTag;
    FString DriverCode;
    FString GapText;
    double RelativeGapS = 0.0;
    bool bIsFocus = false;
    EMfdRelativeLapClass LapClass = EMfdRelativeLapClass::SameLap;
    C TextColor = RaceHud::Primary;
};

struct FMfdRelativeView
{
    static constexpr int32 MaxRows = 5;
    int32 RowCount = 0;
    bool bSoloSession = false;
    FMfdRelativeRowView Rows[MaxRows];
    FString SoloMessage = TEXT("SOLO SESSION - NO RIVALS");
    FString FooterHint;
};

struct FMfdStintView
{
    FString LapText;
    FString BestLapText;
    FString LastLapText;
    FString PredLapText;
    FString SectorTexts[3];
    FString DamageLabel = TEXT("DAMAGE");
    FString DamageValue;
    C DamageColor = RaceHud::Positive;
    FString ConditionRightText;
    FString StewardText;
    C StewardColor = RaceHud::Positive;
    FString FooterHint;
};

UNREALTOUR_API FMfdEffectivePageView EvaluateMfdEffectivePage(
    EMfdPage PinnedPage,
    const FTourMfdTelemetry& Mfd,
    bool bHudVisible,
    bool bSpectateMode,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bInspect);

UNREALTOUR_API FMfdElectronicsView EvaluateMfdElectronicsView(
    const FTourMfdTelemetry& Mfd,
    const FTourTelemetry& Data,
    bool bIsGT3);

UNREALTOUR_API FMfdTyresBrakesView EvaluateMfdTyresBrakesView(const FTourTelemetry& Data);

UNREALTOUR_API FMfdRelativeView EvaluateMfdRelativeView(
    const TArray<TourRace::FCarStanding>& Rows,
    int32 FocusCarIndex,
    double TrackLengthM);

UNREALTOUR_API FMfdStintView EvaluateMfdStintView(
    const FTourTelemetry& Data,
    const FContinuousDeltaSnapshot& DeltaSnap,
    int32 CurrentLap,
    int32 TotalLaps,
    double LapElapsedS,
    double BestLapS,
    double LastLapS,
    bool bIsGT3,
    int32 TrackLimitWarnings = 0,
    double TotalPenaltyS = 0.0);

// =========================================================================
// HUD 2.1 Track B1: GTWC-Style Spectate / Broadcast Mode Contract (Variant B)
//   - Centered Speed Lower-Third (564, 964, 792 x 92, BottomCenter anchor)
//     replacing the driving-only 920x152 strip, brake cue, radar & MFD:
//       * Left flank  (276 px): 3 px livery stripe, position, #NN pill + stripped EN name,
//         model, SLICK/WET (#5AA9E6), quiet DMG (0 filler, 0 duplicate camera badge).
//       * Center      (240 px): 216 x 10 segmented rev/EV bar @ Y=974; 72 px gear |
//         96 px dead-center speed (X=960 @ 1920, X=1280 @ 2560, 0 px center error) |
//         72 px numeric RPM (GT3) or signed DCKW + SOC% (SU7 Ultra EV).
//       * Right flank (276 px): 80 px modulated B/T pedal bars (ABS/TC hatch + blue BLIP),
//         64 px 2G friction circle + single |G| scalar, 4 text-free 14x26 dynamic tyre
//         utilization blocks (live load-grip usage height, thermal color, bDamaged outline).
//   - Director-synced BATTLE FOR Px bar (608, 908, 704 x 44, BottomCenter)
//     12 px above Lower-Third with stateful gap hysteresis & 0.20 s smooth fade.
//   - Sole Bottom-Left Spectate Camera Badge (32, 1020, <=388 x 36, BottomLeft).
//   - STRICTLY 100% English-only, ZERO CJK under every UI locale.
// =========================================================================
namespace BroadcastHud
{
    // Variant B — 792 x 92 Centered Speed Lower-Third (276 | 240 | 276)
    inline constexpr float LowerThirdDesignW      = 792.f;
    inline constexpr float LowerThirdDesignH      = 92.f;
    inline constexpr float LowerThirdDesignX      = 564.f;  // 564..1356 @ 1920; 884..1676 @ 2560
    inline constexpr float LowerThirdDesignY      = 964.f;  // 964..1056 (24 px bottom clearance)
    inline constexpr float LowerThirdWingW        = 276.f;
    inline constexpr float LowerThirdCenterW      = 240.f;
    inline constexpr float LowerThirdCenterX      = LowerThirdDesignX + LowerThirdWingW;            // 840.f
    inline constexpr float LowerThirdSpeedCenterX = LowerThirdDesignX + LowerThirdDesignW * 0.5f;   // 960.f
    inline constexpr float LowerThirdGearSlotW    = 72.f;
    inline constexpr float LowerThirdSpeedSlotW   = 96.f;
    inline constexpr float LowerThirdRpmSlotW     = 72.f;
    // Item 591 / HUD 2.2A: Explicit split SOC label + value spacing constants inside the 72 px EV right slot.
    inline constexpr float EvSocLabelEm           = 11.0f;
    inline constexpr float EvSocValueEm           = 12.5f;
    inline constexpr float EvSocGapDesign         = 5.0f;   // px clear gap between "SOC" and "95%"/"100%"
    inline constexpr float EvSocSlotPadDesign     = 4.0f;   // px horizontal margin inside 72 px slot (usable 64 px)
    inline constexpr float RevBarDesignX          = LowerThirdSpeedCenterX - 108.f;                 // 852.f
    inline constexpr float RevBarDesignY          = LowerThirdDesignY + 10.f;                       // 974.f
    inline constexpr float RevBarDesignW          = 216.f;
    inline constexpr float RevBarDesignH          = 10.f;
    inline constexpr float PedalTrackDesignW      = 80.f;
    inline constexpr float GMeterDiameterDesign   = 64.f;
    inline constexpr float TyreBlockDesignW       = 14.f;
    inline constexpr float TyreBlockDesignH       = 26.f;
    inline constexpr float TyreBlockLocalX[4]     = {740.f, 768.f, 740.f, 768.f}; // FL, FR, RL, RR
    inline constexpr float TyreBlockLocalY[4]     = { 14.f,  14.f,  52.f,  52.f};

    // Battle Bar — 704 x 44 centered 12 px above Lower-Third (908..952)
    inline constexpr float BattleBarDesignW       = 704.f;
    inline constexpr float BattleBarDesignH       = 44.f;
    inline constexpr float BattleBarDesignX       = 608.f;  // 608..1312 @ 1920; 928..1632 @ 2560
    inline constexpr float BattleBarDesignY       = 908.f;  // 908..952 (12 px above Lower-Third)
    inline constexpr float BattleHeaderColW       = 172.f;
    inline constexpr float BattleRacerColW        = 210.f;
    inline constexpr float BattleSplitColW        = 112.f;

    // Bottom-Left Spectate Camera Badge (sole owner of TV AUTO / TV HOLD / CLOSE / FAR / HOOD)
    inline constexpr float CameraBadgeDesignX     = 32.f;
    inline constexpr float CameraBadgeDesignY     = 1020.f; // 1020..1056 (bottom aligned with Lower-Third)
    inline constexpr float CameraBadgeMaxW        = 388.f;
    inline constexpr float CameraBadgeDesignH     = 36.f;

    // Battle Bar stateful gap hysteresis & smooth fade constants
    inline constexpr double FocusBattleGapMaxS    = 1.25;   // Enter <= 1.25 s
    inline constexpr double BattleExitGapMinS     = 1.55;   // Exit  >= 1.55 s
    inline constexpr double BattleMinHoldS        = 2.00;   // Min hold >= 2.0 s
    inline constexpr double BattleFadeDurationS   = 0.20;   // Smooth 0.20 s fade-in/out
    inline constexpr double GlobalBattleGapMaxS   = 0.85;
}

UNREALTOUR_API bool IsSpectateBroadcastHudEnabled();
UNREALTOUR_API void SetSpectateBroadcastHudEnabled(bool bEnabled);
UNREALTOUR_API bool ToggleSpectateBroadcastHud();

struct FBroadcastTyreUsageInput
{
    double Usage01 = 0.0;       // Live dynamic load-grip utilization [0..1] (NOT static wear/life)
    bool bUsageValid = false;
    double TempC = 0.0;
    double OptLowC = 75.0;
    double OptHighC = 105.0;
    bool bThermalValid = false;
    bool bDamaged = false;
};

struct FBroadcastTyreBlockView
{
    float UsageFrac01 = 0.f;    // Dynamic live utilization height [0..1]
    bool bUsageValid = false;   // False -> neutral horizontal dash (never false full tyre)
    bool bThermalValid = false;
    bool bDamaged = false;
    C ThermalColor = RaceHud::Secondary;
    FTourHudRect RectDesign;
};

struct FBroadcastLowerThirdInput
{
    int32 Rank = 1;
    int32 TotalCars = 1;
    int32 RacingNumber = 1;
    FString DriverNameEn;
    TourAI::EDriverArchetype Archetype = TourAI::EDriverArchetype::Balanced;
    bool bCustomDriverDNA = false;
    bool bIsAiDriver = true;
    ETourVehicleId VehicleId = ETourVehicleId::HuracanGt3;
    ETourTireCompound TireCompound = ETourTireCompound::Slick;
    bool bIsGT3 = true;
    int32 Gear = 1;
    double SpeedKph = 0.0;
    double Rpm = 0.0;
    double RedlineRpm = 8600.0;
    float BrakeInput = 0.f;
    float ThrottleInput = 0.f;
    int32 CurrentLap = 1;
    int32 TotalLaps = 0;
    double BestLapS = 0.0;
    double GapToLeaderS = 0.0;
    double IntervalToAheadS = 0.0;
    int32 LapsBehind = 0;
    bool bGridHold = false;
    bool bStale = false;
    bool bTvCameraActive = false;
    bool bTvAutoBattle = false;
    bool bTvManualHold = false;
    FString CameraTag = TEXT("CHASE");

    // HUD 2.1 Track B1 (Variant B) live telemetry & identity inputs
    FLinearColor LiveryColor = RaceHud::FocusAmber;
    bool bHasLiveryColor = false;
    bool bLimiterActive = false;
    double UpshiftRpm = 0.0;
    double EvPowerKw = 0.0;      // Signed DCKW (negative = regen, positive = drive)
    double EvSocPct = 0.0;       // Battery state-of-charge %
    double LatG = 0.0;           // Existing filtered HudLatG
    double LongG = 0.0;          // Existing filtered HudLongG
    bool bAccelValid = false;
    bool bUseExplicitPedalModulation = false;
    TourHudLayout::FTourPedalModulationInput PedalModulation;
    bool bHasDamage = false;
    bool bDamageRecovering = false;
    bool bDamageCritical = false;
    FBroadcastTyreUsageInput Tyres[4];
};

struct FBroadcastLowerThirdView
{
    bool bVisible = false;
    FString PositionText;
    FString NumberText;
    FString DriverNameText;
    FString ArchetypeTag;
    FString VehicleModelText;
    FString CompoundText;
    bool bIsWetCompound = false;
    FString GearText;
    FString SpeedText;
    FString RpmText;
    float RpmFrac01 = 0.f;
    bool bShiftAlert = false;
    bool bRedline = false;
    float BrakeFrac01 = 0.f;
    float ThrottleFrac01 = 0.f;
    FString LapText;
    FString BestLapText;
    FString GapText;
    FString CameraBadgeText; // Kept for pure contract parity; NOT rendered inside Lower-Third
    bool bHasCameraBadgeInLowerThird = false;
    C PositionBgColor = RaceHud::Header;
    C PositionInkColor = RaceHud::FocusAmber;
    C LiveryStripeColor = RaceHud::FocusAmber;

    // Quiet DMG indicator (left flank row 3)
    FString DamageText = TEXT("DMG OK");
    bool bDamageIssue = false;
    C DamageColor = RaceHud::Secondary;

    // SU7 Ultra EV branch (center telemetry)
    bool bIsEv = false;
    bool bEvRegen = false;
    FString EvFlowText;
    C EvFlowColor = RaceHud::Positive;
    FString EvKwText;
    FString EvSocText;
    float EvBarSignedFrac = 0.f; // [-1..0] regen, [0..+1] drive

    // Dead-center speed anchor (X=960 @ 1920, X=1280 @ 2560 via BottomCenter anchor)
    float SpeedCenterDesignX = BroadcastHud::LowerThirdSpeedCenterX;

    // Modulated B/T pedals (right flank left)
    TourHudLayout::FTourPedalModulationView PedalView;
    FString BrakeTagText;
    FString ThrottleTagText;

    // 64 px combined 2G friction circle + single |G| scalar (zero separate LAT/LONG/STEER rows)
    float GCenterDesignX = BroadcastHud::LowerThirdDesignX + 701.f; // 1265.f
    float GCenterDesignY = BroadcastHud::LowerThirdDesignY + 36.f;  // 1000.f
    float GInnerRadiusDesign = 13.7f;                               // 1G ring
    float GOuterRadiusDesign = 27.4f;                               // 2G outer ring
    float GDotDesignX = BroadcastHud::LowerThirdDesignX + 701.f;
    float GDotDesignY = BroadcastHud::LowerThirdDesignY + 36.f;
    bool bShowGDot = false;
    FString GScalarText = TEXT("\u2014 G");

    // 4 minimal text-free dynamic tyre utilization blocks (FL, FR, RL, RR)
    FBroadcastTyreBlockView Tyres[4];

    FTourHudRect RectDesign;
};

struct FSpectateCameraBadgeView
{
    bool bVisible = false;
    FString ModeText;      // "TV AUTO", "TV HOLD", "TV CAM", "CLOSE", "FAR", "HOOD"
    FString ZoneText;      // Trackside zone label (empty for CLOSE / FAR / HOOD)
    C ModeColor = RaceHud::FocusAmber;
    C AccentBarColor = RaceHud::FocusAmber;
    FTourHudRect MaxRectDesign;
};

struct FBroadcastBattleView
{
    bool bVisible = false;
    int32 BattleForPosition = 1;
    int32 DefenderCarIndex = INDEX_NONE;
    int32 AttackerCarIndex = INDEX_NONE;
    FString HeaderText;          // e.g. "BATTLE FOR P2"
    FString DefenderPosText;     // e.g. "P2"
    FString DefenderNumText;     // e.g. "#44"
    FString DefenderCode;        // e.g. "WEB"
    FString DefenderVehicleTag;  // e.g. "M4"
    C DefenderLiveryColor = RaceHud::NeutralBar;
    bool bDefenderIsFocus = false;
    FString AttackerPosText;     // e.g. "P3"
    FString AttackerNumText;     // e.g. "#83"
    FString AttackerCode;        // e.g. "CON"
    FString AttackerVehicleTag;  // e.g. "AMG"
    C AttackerLiveryColor = RaceHud::NeutralBar;
    bool bAttackerIsFocus = false;
    FString GapText;             // e.g. "+0.382 s"
    double GapSeconds = 0.0;
    EGapTrend GapTrend = EGapTrend::Steady;
    bool bSideBySide = false;
    bool bInvolvesFocus = false;
    bool bDirectorSynced = false;
    float Opacity = 1.f;
    FTourHudRect RectDesign;
};

struct FBroadcastBattleSyncInput
{
    int32 FocusCarIndex = INDEX_NONE;
    bool bGridHold = false;
    bool bTvCameraActive = false;
    bool bTvAutoBattle = false;
    bool bDirectorTwoCarBattleActive = false;
    int32 DirectorBattleRivalCarIndex = INDEX_NONE;
    uint32 TvCameraCutId = 0;
    double Dt = 0.0;
};

struct FBroadcastBattleHysteresisState
{
    bool bLatched = false;
    bool bDirectorOwned = false;
    int32 LatchedDefCarIndex = INDEX_NONE;
    int32 LatchedAtkCarIndex = INDEX_NONE;
    int32 LastFocusCarIndex = INDEX_NONE;
    uint32 LastTvCameraCutId = 0;
    bool bHasLastCutId = false;
    double HoldElapsedS = 0.0;
    float Opacity = 0.f;
    FBroadcastBattleView LastRenderedView;

    void Reset()
    {
        *this = FBroadcastBattleHysteresisState{};
    }
};

UNREALTOUR_API FString StripLeadingRacingNumber(const FString& RawName);
UNREALTOUR_API int32 ResolveHudCarRacingNumber(const TourRace::FDriverIdentity& Id, int32 CarIndex);
UNREALTOUR_API const TCHAR* FormatSpectateChaseCameraTag(FTourChaseCamera::EView View);
UNREALTOUR_API FString FormatTimingSectorDeltaLabel(int32 Sector1Based);
UNREALTOUR_API FLinearColor ResolveBroadcastLiveryColor(const FLinearColor& RawColor, bool bHasColor = true);
UNREALTOUR_API FString FormatBroadcastRpmText(double Rpm, bool bStale);
UNREALTOUR_API void PopulateBroadcastTelemetryInput(
    FBroadcastLowerThirdInput& InOut,
    const FTourTelemetry& Data,
    float RawBrakeInput,
    float RawThrottleInput,
    bool bIsGT3);

struct FMinimapSectorVisuals
{
    bool bSectorYellow[TourCircuitSignals::SectorCount] = {false, false, false};
    bool bSectorDoubleYellow[TourCircuitSignals::SectorCount] = {false, false, false};
    float YellowPulseAlpha = 1.f;
};

UNREALTOUR_API FMinimapSectorVisuals EvaluateMinimapSectorVisuals(
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals);

UNREALTOUR_API FSpectateCameraBadgeView EvaluateSpectateCameraBadgeView(
    bool bHudVisible,
    bool bSpectatorSession,
    bool bTvCameraActive,
    bool bTvAutoBattle,
    bool bTvManualHold,
    const FString& TvZoneLabel,
    FTourChaseCamera::EView ChaseView,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bInspect);

UNREALTOUR_API FBroadcastLowerThirdView EvaluateBroadcastLowerThirdView(
    const FBroadcastLowerThirdInput& In,
    bool bHudVisible,
    bool bSpectateBroadcastActive,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bInspect);

UNREALTOUR_API FBroadcastBattleView EvaluateBroadcastBattleView(
    const TArray<TourRace::FCarStanding>& Rows,
    int32 FocusCarIndex,
    bool bGridHold,
    bool bAllowGlobalFallback);

UNREALTOUR_API FBroadcastBattleView StepBroadcastBattleView(
    FBroadcastBattleHysteresisState& State,
    const TArray<TourRace::FCarStanding>& Rows,
    const FBroadcastBattleSyncInput& In);

// =========================================================================
// Bot Item 412 (Wave 2D): In-Race Zero-CJK WeatherStrip & Embedded Left-Wing
// TireCompound Badge Contracts (1920x1080 design coords -> 1600x900 Slate).
// =========================================================================
namespace WeatherHud
{
    inline constexpr float StripDesignX      = TourHudLayout::TimingDesignX;                                    // 1528.f
    inline constexpr float StripDesignY      = TourHudLayout::MinimapDesignY + TourHudLayout::MinimapDesignH;   // 368.f
    inline constexpr float StripDesignW      = TourHudLayout::TimingDesignW;                                    // 360.f
    inline constexpr float StripDesignH      = 28.f;

    inline constexpr float StripX            = StripDesignX * TourHudLayout::DesignToSlate;
    inline constexpr float StripY            = StripDesignY * TourHudLayout::DesignToSlate;
    inline constexpr float StripW            = StripDesignW * TourHudLayout::DesignToSlate;
    inline constexpr float StripH            = StripDesignH * TourHudLayout::DesignToSlate;

    inline constexpr float LeftSegDesignX    = 1544.f;
    inline constexpr float LeftSegDesignW    = 118.f; // 1544..1662
    inline constexpr float CenterSegDesignX  = 1668.f;
    inline constexpr float CenterSegDesignW  = 114.f; // 1668..1782
    inline constexpr float RightSegDesignX   = 1786.f;
    inline constexpr float RightSegDesignW   = 86.f;  // 1786..1872

    inline constexpr float TireBadgeDesignX  = TourHudLayout::StripDesignX + 18.f;  // 518.f
    inline constexpr float TireBadgeDesignY  = TourHudLayout::StripDesignY + 130.f; // 1034.f
    inline constexpr float TireBadgeDesignW  = 190.f;                               // 518..708
    inline constexpr float TireBadgeDesignH  = 18.f;                                // 1034..1052
    inline constexpr float TireBadgeBaseY    = TourHudLayout::StripDesignY + 144.f; // 1048.f
}

struct FWeatherStripView
{
    bool bVisible = false;
    bool bIsRainState = false;
    bool bShowingForecast = false;
    ETourResolvedWeatherState CurrentState = ETourResolvedWeatherState::Clear;
    ETourTrackWetnessTier WetnessTier = ETourTrackWetnessTier::Dry;
    float WetnessProgress01 = 0.f;

    FString StateText;
    FString WetnessText;
    FString RightText;

    C StateColor = FLinearColor::White;
    C WetnessColor = FLinearColor::White;
    C RightColor = FLinearColor::White;
    C AccentBarColor = FLinearColor::White;

    FAssistHudRect StripRectDesign;
    FAssistHudRect LeftSegRectDesign;
    FAssistHudRect CenterSegRectDesign;
    FAssistHudRect RightSegRectDesign;
};

struct FTireCompoundBadgeView
{
    bool bVisible = false;
    bool bIsWetCompound = false;
    bool bShowMismatch = false;

    FString CompoundText;
    FString MismatchText;

    C CompoundTextColor = FLinearColor::White;
    C CompoundFillColor = FLinearColor::Black;
    C CompoundEdgeColor = FLinearColor::White;
    C MismatchColor = FLinearColor::White;

    FAssistHudRect BadgeRectDesign;
};

UNREALTOUR_API bool ShouldShowWeatherStrip(const FTourWeatherRuntimeTelemetry& Weather);
UNREALTOUR_API FTourHudRect ComputeWeatherStripRect(
    bool bHudVisible,
    const FTourWeatherRuntimeTelemetry& Weather,
    bool bInMenu, bool bSettingsOpen, bool bInspect, bool bResultsOpen = false);
UNREALTOUR_API FWeatherStripView EvaluateWeatherStripView(const FTourWeatherRuntimeTelemetry& Weather);
UNREALTOUR_API FTireCompoundBadgeView EvaluateTireCompoundBadgeView(
    const FTourWeatherRuntimeTelemetry& Weather, bool bStale);

// =========================================================================
// Item 549 (Option A): Full-Width Centered Minimap + Integrated 28 px
// Weather/Wind Footer Strip (symmetric with left-rail compact FPS footer).
// =========================================================================
namespace MinimapWindHud
{
    inline constexpr float FooterDesignX          = TourHudLayout::MinimapDesignX;                                  // 1528.f
    inline constexpr float FooterDesignY          = TourHudLayout::MinimapDesignY + TourHudLayout::MinimapDesignH;  // 368.f
    inline constexpr float FooterDesignW          = TourHudLayout::MinimapDesignW;                                  // 360.f
    inline constexpr float FooterDesignH          = 28.f;                                                           // 368..396

    inline constexpr float WindSegDesignX         = FooterDesignX + 10.f;                                           // 1538.f
    inline constexpr float WindSegDesignW         = 186.f;                                                          // 1538..1724
    inline constexpr float DividerDesignX         = 1728.f;
    inline constexpr float WeatherSegDesignX      = 1734.f;
    inline constexpr float WeatherSegDesignW      = 144.f;                                                          // 1734..1878

    inline constexpr float DialCenterDesignX      = FooterDesignX + 22.f;                                           // 1550.f
    inline constexpr float DialCenterDesignY      = FooterDesignY + FooterDesignH * 0.5f;                           // 382.f
    inline constexpr float DialRadiusDesign       = 8.5f;
    inline constexpr float ArrowTailRadiusDesign  = 4.8f;
    inline constexpr float ArrowTipRadiusDesign   = 5.8f;

    // 100% centered full-width track fit inside 360x200 minimap (recovers ~19% width over 252 px).
    inline constexpr float TrackFitDesignX        = TourHudLayout::MinimapDesignX + 24.f;                           // 1552.f
    inline constexpr float TrackFitDesignY        = TourHudLayout::MinimapDesignY + 16.f;                           // 184.f
    inline constexpr float TrackFitDesignW        = TourHudLayout::MinimapDesignW - 48.f;                           // 312.f (1552..1864)
    inline constexpr float TrackFitDesignH        = TourHudLayout::MinimapDesignH - 32.f;                           // 168.f (184..352)
    inline constexpr float TrackCenterDesignX     = TrackFitDesignX + TrackFitDesignW * 0.5f;                       // 1708.f
    inline constexpr float TrackCenterDesignY     = TrackFitDesignY + TrackFitDesignH * 0.5f;                       // 268.f

    inline constexpr float CalmSpeedThresholdMps  = 0.25f;
    inline constexpr float GustAlphaThreshold     = 0.55f;
    inline constexpr float GustSpeedThresholdMps  = 6.0f;
}

struct FMinimapWindView
{
    bool bVisible = true;
    bool bCalm = true;
    bool bGust = false;
    bool bShowArrow = false;
    bool bIsRainState = false;
    bool bShowingForecast = false;
    int32 SpeedKph = 0;

    ETourResolvedWeatherState WeatherState = ETourResolvedWeatherState::Clear;
    ETourTrackWetnessTier WetnessTier = ETourTrackWetnessTier::Dry;
    float WetnessProgress01 = 0.f;

    FVector2D DiagramNorthDir = FVector2D(0.0, -1.0);
    FVector2D DiagramWindDir = FVector2D::ZeroVector;

    FString NorthLabel = TEXT("N");
    FString TitleText;
    FString CardinalText;
    FString SpeedText;
    FString WindReadoutText;
    FString WeatherText;
    FString SurfaceText;

    C TitleColor = FLinearColor::White;
    C ArrowColor = FLinearColor::White;
    C SpeedColor = FLinearColor::White;
    C WeatherColor = FLinearColor::White;
    C SurfaceColor = FLinearColor::White;
    C TopBorderColor = FLinearColor::White;

    FAssistHudRect FooterRectDesign;
    FAssistHudRect CompassRectDesign;
    FAssistHudRect WindSegRectDesign;
    FAssistHudRect WeatherSegRectDesign;
    FAssistHudRect TrackFitRectDesign;
};

namespace DamageHud
{
    inline constexpr float ChipDesignX            = TourHudLayout::StripDesignX + 18.f;  // 518.f
    inline constexpr float ChipDesignY            = TourHudLayout::StripDesignY + 1.f;   // 905.f
    inline constexpr float ChipDesignW            = 190.f;                               // 518..708
    inline constexpr float ChipDesignH            = 16.f;                                // 905..921
    inline constexpr float ChipBaseY              = TourHudLayout::StripDesignY + 13.f;  // 917.f
    inline constexpr float TagPillDesignW         = 54.f;                                // 518..572
    inline constexpr float CornerNotchOffsetX     = -6.f;
    inline constexpr float CornerNotchWidth       = 3.f;
    inline constexpr float CornerNotchOffsetY     = 2.f;
    inline constexpr float CornerNotchHeight      = 28.f;
    inline constexpr float DamageActiveEpsilon    = 0.01f;
    inline constexpr float SevereDamageThreshold  = 0.45f;
}

struct FDamageHudView
{
    bool bVisible = false;
    bool bRecovering = false;
    bool bCritical = false;
    bool bCornerDamaged[4] = {};
    float CornerSeverity[4] = {};
    float MaxSeverity = 0.f;

    FString TagText;
    FString DetailText;

    C TagTextColor = FLinearColor::White;
    C TagFillColor = FLinearColor::Black;
    C AccentColor = FLinearColor::White;
    C DetailColor = FLinearColor::White;
    C CornerColors[4] = {};

    FAssistHudRect ChipRectDesign;
    FAssistHudRect CornerNotchRectsDesign[4];
};

UNREALTOUR_API const TCHAR* WindVectorToCardinal16(const FVector2D& WorldWindMps);

UNREALTOUR_API FMinimapWindView EvaluateMinimapWindView(
    TourTrackRegistry::ETourCircuitId TrackId,
    const FTourWeatherRuntimeTelemetry& Weather);

UNREALTOUR_API FDamageHudView EvaluateDamageHudView(const FTourTelemetry& Data);

// =========================================================================
// Item 511 (Wave 1B): Live Circuit Signals In-Race HUD View Contracts
// =========================================================================
namespace LiveSignalHud
{
    inline constexpr float SectorBarBaseDesignX  = 1710.f;
    inline constexpr float SectorBarPitchDesignX = 42.f;
    inline constexpr float SectorBarDesignY      = TourHudLayout::TimingDesignY + 21.f; // 53.f
    inline constexpr float SectorBarDesignW      = 36.f;
    inline constexpr float SectorBarDesignH      = 4.f;

    inline constexpr float FlagIconOffsetDesignX = 20.f;
    inline constexpr float FlagIconOffsetDesignY = 15.f;
    inline constexpr float FlagIconDesignW       = 32.f;
    inline constexpr float FlagIconDesignH       = 26.f;

    inline constexpr float YellowPulseMinAlpha   = 0.35f;
    inline constexpr float YellowPulseMaxAlpha   = 1.0f;
}

enum class ESectorPaceState : uint8
{
    Pending       = 0,
    Active        = 1,
    CompletedSlow = 2, // Slower than personal best sector
    PersonalBest  = 3, // Personal best sector (#91CE73 green)
    SessionBest   = 4  // Overall session best sector (#C084FC purple)
};

struct FTourSectorBarView
{
    C Color = FLinearColor::White;
    ESectorPaceState PaceState = ESectorPaceState::Pending;
    bool bYellowActive = false;
    bool bDoubleYellow = false;
    float PulseAlpha = 1.f;
    FAssistHudRect RectDesign;
};

struct FTourSectorBarsView
{
    FTourSectorBarView Bars[TourCircuitSignals::SectorCount];
};

UNREALTOUR_API void EvaluateFocusSectorPaceStates(
    int32 ActiveSector1Based,
    const FContinuousDeltaSnapshot& DeltaSnap,
    const double (&SessionBestSectorS)[TourCircuitSignals::SectorCount],
    ESectorPaceState (&OutPace)[TourCircuitSignals::SectorCount]);

UNREALTOUR_API FTourSectorBarsView EvaluateSectorBarsView(
    int32 ActiveSector1Based,
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals,
    const ESectorPaceState* SectorPace = nullptr);

// =========================================================================
// HUD 2.2A -> Perf 2.3B Coordination: Pure Slow-Rail HUD Dirty Key
//   Deterministic fingerprint covering all slow-rail (2-10 Hz) panels:
//   Standings Tower, Left Auto/Spectate Footer, PerfOverlay, Static Minimap
//   track + FIA yellow sectors, Weather/Wind Footer, and Single-Slot MFD.
//   Hash() feeds TourSlateInvalidation::FTourHudPanelCadenceGate directly.
// =========================================================================
struct FSlowHudDirtyKey
{
    uint32 TrackId = 0;
    uint8 StandingsCount = 0;
    uint8 GapMode = 0;
    uint8 FocusCarIndex = 0;
    uint8 FastestLapCarIndex = 0xFF;
    uint8 MfdPinnedPage = 0;
    uint8 MfdSelectedRow = 0;
    uint8 MfdAlphaStep = 0;
    int16 MfdBrakeBiasDeciPct = 0;
    uint8 MfdTcTier = 0;
    uint8 MfdAbsMode = 0;
    uint8 PerfOverlayMode = 0;
    int16 PerfFpsInt = 0;
    int16 PerfMsTenths = 0;
    uint8 WeatherState = 0;
    uint8 WeatherWetnessTier = 0;
    uint8 WeatherWetnessPct = 0;
    uint8 WeatherForecastState = 0;
    int16 WeatherWaterDepthTenthsMm = 0;
    int16 WeatherTrackTempC = 0;
    int16 WindSpeedKph = 0;
    int16 WindHeadingDeg = 0;
    uint8 SectorYellowMask = 0; // 2 bits per sector: 0=none, 1=yellow, 2=double-yellow
    uint8 SafeZonePctInt = 0;
    uint8 FlagsMask = 0;        // bit0=bHud, bit1=bBroadcast, bit2=bSpectate, bit3=bAutoDrive, bit4=bGust, bit5=bForecast
    uint8 VisibilityFlagsMask = 0; // bit0=bGridHold, bit1=bInMenu, bit2=bSettings, bit3=bPause, bit4=bResults, bit5=bInspect, bit6=bGamepad
    uint64 StandingsSignature = 0;
    uint64 MfdContentSignature = 0;
    uint64 PerfDetailedSignature = 0;

    uint64 ComputeHash() const;
    bool operator==(const FSlowHudDirtyKey& Other) const;
    bool operator!=(const FSlowHudDirtyKey& Other) const { return !(*this == Other); }
};

UNREALTOUR_API FSlowHudDirtyKey CaptureSlowHudDirtyKey(
    const ATourDriver& Car,
    const ATourDriver* View,
    bool bUseBroadcastHud);

// =========================================================================
// Pause & Race Results Telemetry / Steward Summary Helpers (Bilingual EN/ZH)
// =========================================================================
struct FPauseRaceSummaryInput
{
    int32 CurrentLap = 1;
    int32 TotalLaps = 0;
    int32 Rank = 1;
    int32 TotalCars = 1;
    bool bMultiCar = false;
    double BestLapS = 0.0;
    bool bHasDamage = false;
    bool bDamageRecovering = false;
    bool bDamageCritical = false;
};

struct FPauseRaceSummaryView
{
    FString LapText;
    FString RankText;
    FString BestLapText;
    FString DamageText;
    C DamageColor = RaceHud::Positive;
};

UNREALTOUR_API FPauseRaceSummaryView EvaluatePauseRaceSummary(const FPauseRaceSummaryInput& In);

struct FRaceResultsStewardSummary
{
    bool bClean = true;
    bool bHasPenalty = false;
    FString SummaryText;
    C AccentColor = MenuA2::EmeraldText;
};

UNREALTOUR_API FRaceResultsStewardSummary EvaluateRaceResultsStewardSummary(
    const TourRaceRules::FCarPenaltyLedger* Ledger,
    const TourRace::FCarRaceResult* RefRow);

UNREALTOUR_API FString FormatRaceResultsBestSectorsLine(const double (&BestSectorsS)[3]);

// Bilingual Pause & Race Results weather labels (TourLoc::Pick; NEVER used on in-race HUD).
inline const TCHAR* FormatLocalizedWeatherSubtitleLabel(ETourWeather Weather)
{
    switch (Weather)
    {
        case ETourWeather::Cloudy:    return TourLoc::Pick(TEXT("CLOUDY"),           TEXT("\u591A\u4E91"));
        case ETourWeather::Overcast:  return TourLoc::Pick(TEXT("OVERCAST"),         TEXT("\u9634\u5929"));
        case ETourWeather::LightRain: return TourLoc::Pick(TEXT("LIGHT RAIN"),       TEXT("\u5C0F\u96E8"));
        case ETourWeather::HeavyRain: return TourLoc::Pick(TEXT("HEAVY RAIN"),       TEXT("\u66B4\u96E8"));
        case ETourWeather::DryToRain: return TourLoc::Pick(TEXT("DRY \u2192 RAIN"),  TEXT("\u6674\u8F6C\u96E8"));
        case ETourWeather::RainToDry: return TourLoc::Pick(TEXT("RAIN \u2192 DRY"),  TEXT("\u96E8\u8F6C\u6674"));
        case ETourWeather::Dynamic:   return TourLoc::Pick(TEXT("DYNAMIC"),          TEXT("\u52A8\u6001\u5929\u6C14"));
        case ETourWeather::Clear:
        default:                      return TourLoc::Pick(TEXT("CLEAR"),            TEXT("\u6674\u5929"));
    }
}

UNREALTOUR_API FString FormatPauseSubtitleWithWeather(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TourVehicleRegistry::FVehicleEntry& Vehicle,
    ETourWeather Weather);

UNREALTOUR_API FString FormatRaceResultsSubtitleWithWeather(
    TourTrackRegistry::ETourCircuitId CircuitId,
    int32 LapCount,
    const TourVehicleRegistry::FVehicleEntry& Vehicle,
    bool bSpectate,
    ETourWeather Weather);

// =========================================================================
// Menu / Settings Shared Hit-Test Geometry Contracts (1600x900 Safe Frame)
// =========================================================================
struct FArea
{
    float X, Y, W, H;
    bool Contains(V P) const { return P.X >= X && P.X < X + W && P.Y >= Y && P.Y < Y + H; }
};

inline constexpr TourSettings::ESettingId UpscaleIds[4] = {
    TourSettings::ESettingId::Upscaler,
    TourSettings::ESettingId::Reflex,
    TourSettings::ESettingId::RayReconstruction,
    TourSettings::ESettingId::FrameGeneration
};
inline constexpr int CategoryCount = 7;
inline constexpr int SettingsVisibleRows = 10;

// Shared Settings slider control geometry constants (1:1 between TourSlateSettings.cpp & TourSlate.cpp).
inline constexpr float SettingsSliderTotalW = 286.f;
inline constexpr float SettingsSliderMinusBtnW = 26.f;
inline constexpr float SettingsSliderBarOffsetX = 34.f;
inline constexpr float SettingsSliderBarW = 148.f;
inline constexpr float SettingsSliderPlusOffsetX = 190.f;
inline constexpr float SettingsSliderPlusBtnW = 26.f;

// Pure click-to-value mapper for Settings sliders (returns target value in [MinVal, MaxVal] along track).
inline double ComputeSliderTargetValueFromClick(float ClickX, float BarX, float BarW, double MinVal, double MaxVal)
{
    if (BarW <= 1.e-3f || MaxVal <= MinVal) return MinVal;
    const double Frac = FMath::Clamp(double(ClickX - BarX) / double(BarW), 0.0, 1.0);
    return MinVal + Frac * (MaxVal - MinVal);
}

inline FArea LeftRailTabArea(int32 TabIdx)
{
    return FArea{0.f, MenuA2::RailItemTopY + float(TabIdx) * (MenuA2::RailItemH + MenuA2::RailItemGap), MenuA2::RailW, MenuA2::RailItemH};
}
inline FArea LeftRailQuitArea()
{
    return FArea{0.f, 814.f, MenuA2::RailW, 70.f};
}
inline FArea SettingsWorkspaceArea(bool bInMenu)
{
    return bInMenu ? FArea{147.f, 88.f, 1408.f, 750.f} : FArea{60.f, 88.f, 1480.f, 750.f};
}
inline FArea SettingsResetBtnArea(bool bInMenu)
{
    const FArea W = SettingsWorkspaceArea(bInMenu);
    return FArea{W.X, 788.f, 224.f, 42.f};
}
inline FArea SettingsApplyBtnArea(bool bInMenu)
{
    const FArea W = SettingsWorkspaceArea(bInMenu);
    return FArea{W.X + W.W - 236.f, 788.f, 236.f, 42.f};
}
inline FArea SettingsCategoryTabArea(int32 CatIdx, bool bInMenu)
{
    const FArea W = SettingsWorkspaceArea(bInMenu);
    const float InnerX = W.X + 46.f;
    const float InnerW = W.W - 92.f;
    const float Gap = 5.f;
    const float TabW = (InnerW - Gap * float(CategoryCount - 1)) / float(CategoryCount);
    return FArea{InnerX + float(CatIdx) * (TabW + Gap), 102.f, TabW, 42.f};
}
inline FArea SettingsBindingsSubBarArea(bool bInMenu)
{
    const FArea W = SettingsWorkspaceArea(bInMenu);
    return FArea{W.X, 158.f, W.W, 54.f};
}
inline FArea SettingsBindingsViewSegArea(int32 SegIdx, bool bInMenu)
{
    const FArea Sub = SettingsBindingsSubBarArea(bInMenu);
    constexpr float TotalW = 284.f;
    constexpr float SegH = 34.f;
    const float BoxX = Sub.X + Sub.W - 14.f - TotalW;
    const float BoxY = Sub.Y + (Sub.H - SegH) * 0.5f;
    const float HalfW = (TotalW - 6.f) * 0.5f;
    return FArea{BoxX + 2.f + float(FMath::Clamp(SegIdx, 0, 1)) * (HalfW + 2.f), BoxY + 2.f, HalfW, SegH - 4.f};
}
inline FArea SettingsBindingsContextSegArea(int32 CtxIdx, bool bInMenu)
{
    const FArea Sub = SettingsBindingsSubBarArea(bInMenu);
    constexpr float ViewTotalW = 284.f;
    constexpr float CtxTotalW = 248.f;
    constexpr float SegH = 34.f;
    const float BoxX = Sub.X + Sub.W - 14.f - ViewTotalW - 14.f - CtxTotalW;
    const float BoxY = Sub.Y + (Sub.H - SegH) * 0.5f;
    const float HalfW = (CtxTotalW - 6.f) * 0.5f;
    return FArea{BoxX + 2.f + float(FMath::Clamp(CtxIdx, 0, 1)) * (HalfW + 2.f), BoxY + 2.f, HalfW, SegH - 4.f};
}
inline int FirstRow(const TourSettings::FTourSettingsMenu& M)
{
    return FMath::Clamp(M.Selection - 4, 0, FMath::Max(0, M.RowCount() - SettingsVisibleRows));
}
}
