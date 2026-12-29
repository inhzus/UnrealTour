#pragma once

#include "../TourMode.h"
#include "../TourDisplay.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourInputGlyphs.h"
#include "Framework/Application/SlateApplication.h"
#include "Fonts/FontCache.h"
#include "Fonts/FontMeasure.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Styling/CoreStyle.h"

namespace TourUI
{
using C=FLinearColor;
using V=FVector2D;
inline C RGB(uint32 Hex,float A=1.f)
{
    C Out=C::FromSRGBColor(FColor(Hex>>16,Hex>>8,Hex));
    Out.A=A;
    return Out;
}
inline C ScaleAlpha(C Color,float Alpha)
{
    Color.A*=FMath::Clamp(Alpha,0.f,1.f);
    return Color;
}
inline const C Paper=RGB(0xffffff), Lime=RGB(0xdcff39), Ink=RGB(0x10161d), Mist=RGB(0xd1d9e2);
inline const C Glass=RGB(0x0b121c,.84f), Rule=RGB(0xffffff,.22f), Edge=RGB(0xffffff,.16f), Amber=RGB(0xff9846);
inline const C Ice=RGB(0x63d2ff), Crimson=RGB(0xff4d4f), Muted=RGB(0x64748b);
inline const C Green=RGB(0x50e5ae);

// Scheme A2 Menu, Garage, Circuit, AI Lineup & Settings Design Tokens (1600x900 Safe Frame).
// Strictly isolated from in-race RaceHud tokens; zero SBackgroundBlur, 0-2px architectural corners.
namespace MenuA2
{
    inline const C Obsidian       = RGB(0x0a0d13, 1.f);
    inline const C RailBg         = RGB(0x0a0d13, 0.94f);
    inline const C Surface        = RGB(0x121720, 1.f);
    inline const C SurfaceAlpha   = RGB(0x121720, 0.92f);
    inline const C Surface2       = RGB(0x181f2b, 1.f);
    inline const C SurfaceActive  = RGB(0x212938, 1.f);
    inline const C DrawerBg       = RGB(0x0c1017, 0.96f);
    inline const C CardBg         = RGB(0x0f141d, 0.90f);
    inline const C ModalBg        = RGB(0x121721, 0.98f);
    inline const C Hairline       = RGB(0xffffff, 0.11f);
    inline const C Hairline2      = RGB(0xffffff, 0.19f);
    inline const C InkPrimary     = RGB(0xf4f3ef, 1.f);
    inline const C InkSub         = RGB(0xa9b1be, 1.f);
    inline const C InkMute        = RGB(0x788292, 1.f);
    inline const C Crimson        = RGB(0xc42834, 1.f);
    inline const C CrimsonHi      = RGB(0xd93642, 1.f);
    inline const C QuitHover      = RGB(0xe6656f, 1.f);
    inline const C Brass          = RGB(0xc9a96e, 1.f);
    inline const C OnlineEmerald  = RGB(0x4ea87a, 1.f);
    inline const C EmeraldText    = RGB(0x78c89c, 1.f);
    inline const C Sector1        = RGB(0xe05a3a, 1.f);
    inline const C Sector2        = RGB(0xeceae4, 1.f);
    inline const C Sector3        = RGB(0x5aa9e6, 1.f);
    inline const C SteelBlue      = RGB(0x5aa9e6, 1.f);
    inline const C SteelBlueHi    = RGB(0x84caff, 1.f);
    inline const C WarmCoral      = RGB(0xe06848, 1.f);
    inline const C WarnAmber      = RGB(0xe09b52, 1.f);

    inline constexpr float RailW        = 109.f;  // 6.8u slim vertical nav rail
    inline constexpr float ContentLeftX = 147.f;  // 9.2u content left margin
    inline constexpr float ContentRightX= 1555.f; // 97.2u content right margin
    inline constexpr float ContentW     = ContentRightX - ContentLeftX; // 1408 px
    inline constexpr float RailItemTopY = 88.f;
    inline constexpr float RailItemH    = 78.f;
    inline constexpr float RailItemGap  = 4.f;
    inline constexpr int32 TopTabCount  = 5;      // 0=Home, 1=Garage, 2=Circuit, 3=AILineup, 4=Settings

    inline bool ShouldShowCircuitDiagram(TourMenu::EMapView View, bool bGuideOpen)
    {
        return View != TourMenu::EMapView::TopDown && !bGuideOpen;
    }
}

struct FMenuMapCameraFrustum
{
    FVector2D EyeWorldXY = FVector2D::ZeroVector;
    FVector2D TargetWorldXY = FVector2D::ZeroVector;
    float FovDeg = 48.f;
    bool bValid = false;
};

// Unified In-Race HUD Visual Language (HUD-FullOverhaul-Spec.md / Item 166-167).
inline const C HudInk=RGB(0x080e16,1.f);
inline const C HudSmoke=RGB(0x080e16,.86f);
inline const C HudEdge=RGB(0xffffff,.25f);
inline const C HudRule=RGB(0xffffff,.16f);
inline const C HudPaper=RGB(0xf5f8fb);
inline const C HudSecondary=RGB(0xb1bdc9);
inline const C HudFocus=RGB(0xcaff45);
inline const C HudIce=RGB(0x5cd7ff);
inline const C HudPositive=RGB(0x52e4ae);
inline const C HudCaution=RGB(0xffb44b);
inline const C HudCritical=RGB(0xff494e);
inline const C HudBrakeBg=RGB(0xa8202e);
inline const C HudSignalRed=RGB(0xff242f);
inline const C HudColdBlue=RGB(0x629eff);
inline const C HudSocketDark=RGB(0x230d12);
inline const C HudGRing=RGB(0xffffff,.32f);

// Scoped In-Race HUD Visual Overhaul Color Contract (Item 281).
// Strictly isolated from menu/modal Hud* tokens above; zero cyan/teal/neon, square opaque surfaces.
namespace RaceHud
{
    inline const C Surface      = RGB(0x151517, 1.f);
    inline const C Header       = RGB(0x232326, 1.f);
    inline const C Rule         = RGB(0x414144, 1.f);
    inline const C RowHairline  = RGB(0xffffff, 22.f / 255.f);
    inline const C Socket       = RGB(0x090909, 1.f);
    inline const C Primary      = RGB(0xfaf9f5, 1.f);
    inline const C Secondary    = RGB(0xc1bfb9, 1.f);
    inline const C NeutralBar   = RGB(0x878787, 1.f);
    inline const C Pending      = RGB(0x656568, 1.f);
    inline const C FocusAmber   = RGB(0xffbd43, 1.f);
    inline const C Positive     = RGB(0x91ce73, 1.f);
    inline const C Caution      = RGB(0xffbc87, 1.f);
    inline const C Critical     = RGB(0xff6858, 1.f);
    inline const C PrepareStartBg = RGB(0x30171c, 1.f);
    inline const C PrepareMidBg   = RGB(0x49141c, 1.f);
    inline const C PrepareBg      = RGB(0x49141c, 1.f);
    inline const C BrakeBg        = RGB(0x620f1b, 1.f);
    inline const C BrakeUrgentBg  = RGB(0x6c101d, 1.f);
    inline const C BrakeCell    = RGB(0xd42230, 1.f);
    inline const C MapRibbon    = RGB(0xdeddd7, 1.f);
    inline const C StartRedLens = RGB(0xe5252a, 1.f);
    inline const C RainBlue     = RGB(0x5aa9e6, 1.f);
    inline const C DampBlue     = RGB(0x93c5fd, 1.f);
    // Wave 1B: FIA Live Circuit Flag Tokens (Item 505 / Item 281 charcoal contrast).
    inline const C FiaYellow    = RGB(0xf5c400, 1.f); // #F5C400 FIA Yellow flag & sector bar
    inline const C FiaBlue      = RGB(0x3b82f6, 1.f); // #3B82F6 FIA Blue flag
    inline const C FiaGreen     = RGB(0x91ce73, 1.f); // #91CE73 FIA Green flag (matches Positive)
    inline const C FiaRed       = RGB(0xe5252a, 1.f); // #E5252A FIA Red stripe on Slippery Surface flag
}

// Continuous per-sRGB-channel tyre thermal ramp (replaces cyan/mint/lime completely):
// 55 C #8495C9 -> OptLow #A7B5E5 -> Mid #EDEAE2 -> OptHigh #EDEAE2 -> 120 C #E2A05A -> 140 C #E96950.
inline C HudThermalColor(double TempC, double OptLowC = 75., double OptHighC = 105.)
{
    const bool bOptValid = FMath::IsFinite(OptLowC) && FMath::IsFinite(OptHighC) && (OptHighC > OptLowC + 2.0);
    const double Low = bOptValid ? FMath::Clamp(OptLowC, 57.0, 110.0) : 75.0;
    const double High = bOptValid ? FMath::Clamp(OptHighC, Low + 2.0, 130.0) : 105.0;
    const double Mid = 0.5 * (Low + High);
    const double T4 = FMath::Max(High + 5.0, 120.0);
    const double T5 = FMath::Max(T4 + 5.0, 140.0);

    const double StopsT[6] = {55.0, Low, Mid, High, T4, T5};
    constexpr uint8 StopsRGB[6][3] = {
        {0x84, 0x95, 0xc9}, // 55 C    #8495C9 (cold blue-slate)
        {0xa7, 0xb5, 0xe5}, // OptLow  #A7B5E5 (cool lavender-blue)
        {0xed, 0xea, 0xe2}, // Mid     #EDEAE2 (warm neutral white)
        {0xed, 0xea, 0xe2}, // OptHigh #EDEAE2 (warm neutral white)
        {0xe2, 0xa0, 0x5a}, // 120 C   #E2A05A (warm ochre-amber)
        {0xe9, 0x69, 0x50}, // 140 C   #E96950 (overheat coral-red)
    };

    const double Clamped = FMath::IsFinite(TempC) ? FMath::Clamp(TempC, StopsT[0], StopsT[5]) : StopsT[0];
    int32 Idx = 1;
    while (Idx < 5 && Clamped > StopsT[Idx]) ++Idx;
    const double A = StopsT[Idx - 1];
    const double B = StopsT[Idx];
    const double T = (B > A) ? FMath::Clamp((Clamped - A) / (B - A), 0.0, 1.0) : 0.0;
    const uint8 R = uint8(FMath::RoundToInt(FMath::Lerp(double(StopsRGB[Idx - 1][0]), double(StopsRGB[Idx][0]), T)));
    const uint8 G = uint8(FMath::RoundToInt(FMath::Lerp(double(StopsRGB[Idx - 1][1]), double(StopsRGB[Idx][1]), T)));
    const uint8 Bl = uint8(FMath::RoundToInt(FMath::Lerp(double(StopsRGB[Idx - 1][2]), double(StopsRGB[Idx][2]), T)));
    return C::FromSRGBColor(FColor(R, G, Bl, 255));
}

inline FString CleanValue(FString Text)
{
    return Text.Replace(TEXT(" (Default)"),TEXT("")).Replace(TEXT(" (\u9ED8\u8BA4)"),TEXT(""));
}

inline const TCHAR* PersonalityTag(TourDrive::EAIPersonality P)
{
    return P==TourDrive::EAIPersonality::ApexHunter?TEXT("APEX")
        :P==TourDrive::EAIPersonality::PrecisionPace?TEXT("PRECISION"):TEXT("BALANCED");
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
// 768x126 bottom-center cluster (x=776..1144, y=927..1053). Shared by
// TourDisplayInstruments.cpp and TourDisplayV3Tests.cpp.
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
    // Gearbox mode badge (MAN / AUTO under dominant gear digit).
    FString GearModeText;
    bool bManualMode = false;
    bool bManualHold = false;
    bool bShowGearMode = false;

    // ABS chip (ABS + OFF / 1 COMP / 2 WEAK / 3 DEF / 4 STR).
    int32 AbsModeIndex = 0;
    FString AbsValueText;
    bool bAbsOff = true;
    bool bAbsActive = false;
    float AbsIntensity = 0.f;

    // Vehicle-specific traction control chip:
    //   GT3:     TC  <tc1>/<tc2> (or OFF), with 20 ms bTcIgnitionCutPulse peak highlight
    //   SU7 EV:  eTCS <level>    (or OFF), TC2 omitted
    FString TcLabel;
    FString TcValueText;
    int32 Tc1Step = 0;
    int32 Tc2Step = 0;
    int32 EtcsStep = 0;
    bool bTcOff = true;
    bool bTcActive = false;
    bool bTcIgnitionCutPulse = false;
    float TcIntensity = 0.f;

    // Micro-chips row (Row 3): TV (SU7 only), ESP (never ESC!), LC (active only).
    FString TvText;
    int32 TvStep = 0;
    bool bShowTv = false;
    bool bTvActive = false;

    FString EspText;
    bool bShowEsp = false;
    bool bEspActive = false;

    FString LcText;
    bool bShowLc = false;

    // Exact 1920x1080 design-space rectangles inside Center Instruments (776..1144, 927..1053).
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

    // Full Overhaul (Item 281) exact 1920x1080 design-space rectangles inside Center Cluster (732..1188, 904..1056).
    // Speed is mathematically centered at local x=460 (global x=500+460=960); Gear sits left at local x=372.
    Out.AbsRect       = {OX + 248.f, OY +  80.f,  94.f, 26.f, !bStale};
    Out.TcRect        = {OX + 248.f, OY + 112.f,  94.f, 26.f, !bStale};
    Out.GearRect      = {OX + 348.f, OY +  76.f,  48.f, 48.f, true};
    Out.GearModeRect  = {OX + 348.f, OY + 126.f,  48.f, 18.f, true};
    Out.SpeedRect     = {OX + 403.f, OY +  72.f, 114.f, 54.f, true};
    Out.SpeedUnitRect = {OX + 403.f, OY + 127.f, 114.f, 17.f, true};

    // Gearbox mode badge: MAN / AUTO synced to bManualShiftMode (dash when stale).
    Out.bShowGearMode = true;
    Out.bManualMode = !bStale && Data.bManualShiftMode;
    Out.bManualHold = !bStale && !Data.bManualShiftMode && Data.bManualShiftHold;
    Out.GearModeText = bStale ? TEXT("\u2014") : (Data.bManualShiftMode ? TEXT("MAN") : TEXT("AUTO"));

    if (bStale)
    {
        return Out;
    }

    // 1. ABS chip (monotonic 0..4 + Bosch M5 active modulation intensity).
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

    // 2. Vehicle-specific traction control chip (GT3 TC1/TC2 vs SU7 eTCS).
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

    // 3. Secondary assist badges on the lower-right row (local x=524..672, y=114, h=24, baseline=131).
    //    EV without LC: TV (524,114,70,24), ESP (598,114,74,24).
    //    EV with LC:    TV (524,114,52,24), ESP (580,114,52,24), LC (636,114,36,24).
    //    GT3:           LC in suggestion slot (636,114,36,24) while launching; ESP (602,114,70,24) or (562,114,70,24) if enabled.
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
// Item 226: Data-Driven Vehicle Model HUD Derivation & Layout Contracts
// Shared 1:1 between TourDisplayRaceOrder.cpp, TourDisplayInstruments.cpp,
// and TourDisplayV3Tests.cpp (1920x1080 design coordinates).
// =========================================================================
inline C TintPaperWithAccent(C Accent, float Weight = 0.20f)
{
    C Out = FMath::Lerp(HudPaper, Accent, FMath::Clamp(Weight, 0.f, 1.f));
    Out.A = 1.f;
    return Out;
}

struct FStandingsRowView
{
    ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
    FString ShortTag;
    C AccentColor = HudPaper;
    C TagFillColor = HudRule;
    C TagTextColor = HudPaper;
    bool bFocused = false;

    // Exact 1920x1080 design-space column slots inside Standings Tower (x=36..294).
    FAssistHudRect RowRect;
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
    // Neutral vehicle tag styling in Race HUD (Item 281): charcoal on amber selected row, neutral grey on dark rows.
    Out.AccentColor = bFocused ? RaceHud::Surface : RaceHud::NeutralBar;
    Out.TagFillColor = FLinearColor(0.f, 0.f, 0.f, 0.f);
    Out.TagTextColor = bFocused ? RaceHud::Surface : RaceHud::Secondary;
    Out.bFocused = bFocused;

    Out.RowRect           = {PanelX, RowY, PanelW, RowH, true};
    Out.RankRect          = {40.f,   RowY,        24.f, RowH, true};
    Out.VehicleAccentRect = {68.f,   RowY + 11.f,  3.f, 16.f, true};
    Out.VehicleTagRect    = {73.f,   RowY + 10.f, 38.f, 18.f, true};
    Out.DriverCodeRect    = {116.f,  RowY,        54.f, RowH, true};
    Out.GapRect           = {176.f,  RowY,       110.f, RowH, true};
    return Out;
}

struct FActiveVehicleBadgeView
{
    ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
    FString ShortTag;
    FString ModelLabel;
    C AccentColor = HudPaper;
    C FillColor = HudRule;
    C TextColor = HudPaper;
    bool bIsGT3 = false;
    bool bVisible = false;

    // Exact 1920x1080 design-space slots inside Center Instruments (732..1188, 904..1056).
    FAssistHudRect AccentRect;
    FAssistHudRect BadgeRect;
    FAssistHudRect SocRect;
    FAssistHudRect RpmKwRect;
};

inline FActiveVehicleBadgeView EvaluateActiveVehicleBadge(
    ETourVehicleId VehicleId, bool bIsGT3, bool bCueVisible, bool bOverRevProtected)
{
    const auto& Spec = TourVehicleRegistry::GetVehicleSpec(VehicleId);
    constexpr float OX = TourHudLayout::StripDesignX; // 500.f
    constexpr float OY = TourHudLayout::StripDesignY; // 904.f

    FActiveVehicleBadgeView Out;
    Out.VehicleId = Spec.Model;
    Out.ShortTag = Spec.HudShortTag;
    Out.ModelLabel = Spec.HudModelLabel;
    Out.AccentColor = Spec.HudAccentColor;
    Out.FillColor = ScaleAlpha(Spec.HudAccentColor, 0.13f);
    Out.TextColor = RaceHud::Primary;
    Out.bIsGT3 = bIsGT3;
    Out.bVisible = !bCueVisible && (!bIsGT3 || !bOverRevProtected) && !Out.ModelLabel.IsEmpty();

    // Full Overhaul (Item 281): idle model text occupies middle instruction slot (358..562, 26..66).
    Out.BadgeRect  = {OX + 358.f, OY +  26.f, 204.f, 40.f, Out.bVisible};
    Out.AccentRect = {0.f, 0.f, 0.f, 0.f, false};
    Out.SocRect    = {OX + 524.f, OY + 122.f, 148.f, 20.f, !bIsGT3};
    Out.RpmKwRect  = {OX + 524.f, OY +  78.f, 148.f, 28.f, true};

    return Out;
}

// =========================================================================
// Item 281: Full Overhaul Bottom Instrument Strip Contract (920 x 152 @ 500, 904)
// Shared 1:1 between TourDisplayInstruments.cpp and TourDisplayV3Tests.cpp.
// =========================================================================
struct FBottomHudV4View
{
    ETourBrakeCuePhase CuePhase = ETourBrakeCuePhase::Idle;
    bool bCueAllowed = false;
    bool bCueBraking = false;
    bool bShowCueBed = true; // Stable TURN / instruction / TARGET cue bed (110 / 204 / 110)
    bool bShowPrepareInset = false;
    bool bShowBrakeCell = false;
    bool bPulseUrgentBorder = false;
    float PrepareProgress = 0.f;
    C BackgroundColor = FLinearColor::Black;

    // Exact dead-center Speed anchor (global x = 500 + 460 = 960).
    float SpeedAnchorDesignX = TourHudLayout::StripSpeedCenterDesignX;

    // Cue bed / idle model row (248, 26, 424, 40) split into 110 / 204 / 110 slots.
    bool bShowIdleModel = false;
    bool bShowIdleProtect = false;
    FString IdleCenterText;
    FString TurnLabel = TEXT("TURN");
    FString TurnNumberText;
    FString TargetLabel = TEXT("TARGET");
    FString TargetNumberText;
    FString CenterActionText;

    // Lower band strings (invariant pure English across all UI locales).
    FString GearText;
    FString GearModeText;
    FString SpeedText;
    FString SpeedUnitText = TEXT("KM/H");
    FString RightTopText;       // GT3: "<n>" (with RPM caption), EV without lower badges: "<+/-n> kW", EV combined: "<soc>% SOC"
    FString RightTopKwText;     // EV combined mode right half: "<+/-n> kW"
    FString RightBottomText;    // GT3: "PROTECT" or "NEXT GEAR  <n>", EV without lower badges: "<soc>% SOC"
    bool bRightBottomIsProtect = false;
    bool bEvCombinedTopRow = false;
    bool bEvRegen = false;
    int32 SuggestedGear = 0;

    // Full-size 2D G-meter geometry (local center 755, 65 -> abs 1255, 969; r24/48; dot r6).
    float GCenterDesignX = TourHudLayout::StripDesignX + 755.f;
    float GCenterDesignY = TourHudLayout::StripDesignY + 65.f;
    float GInnerRadiusDesign = 24.f;
    float GOuterRadiusDesign = 48.f;
    float GDotDesignX = TourHudLayout::StripDesignX + 755.f;
    float GDotDesignY = TourHudLayout::StripDesignY + 65.f;
    bool bShowGDot = false;
    FString GScalarText;

    // Design-space non-overlap bounding rects inside 920 x 152 strip (500..1420, 904..1056).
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

    // Stable 110 / 204 / 110 cue bed row: inactive TURN & TARGET stay stable with em-dash;
    // model label or PROTECT occupies the idle center instruction slot.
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

    // Gear & gearbox mode.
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

    // Current speed (absolute rounded SignedSpeedKph, mathematically centered at global x=960).
    Out.SpeedText = (bStale || !FMath::IsFinite(Data.SignedSpeedKph))
        ? FString(TEXT("\u2014"))
        : FString::FromInt(FMath::RoundToInt32(FMath::Abs(Data.SignedSpeedKph)));
    Out.SpeedUnitText = TEXT("KM/H");

    // Lower-right telemetry & suggestion / EV SOC+kW.
    Out.bEvRegen = !bIsGT3 && !bStale && (Data.DCKW < -0.5);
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
        if (!bStale && FMath::IsFinite(Data.DCKW))
        {
            const int32 DcRounded = FMath::RoundToInt32(Data.DCKW);
            KwStr = (DcRounded < 0)
                ? FString::Printf(TEXT("\u2212%d kW"), -DcRounded)
                : FString::Printf(TEXT("%d kW"), DcRounded);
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

    // 2D G-plot (center 755, 65 -> abs 1255, 969; r24/48; radial 2G clamp on dot only; unclipped scalar).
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
// Bot Item 412 (Wave 2D): In-Race Zero-CJK WeatherStrip & Embedded Left-Wing
// TireCompound Badge Contracts (1920x1080 design coords -> 1600x900 Slate).
// Strictly English-only regardless of UI language; Pause & Race Results use
// bilingual TourLoc::Pick() weather subtitles.
// =========================================================================
namespace WeatherHud
{
    inline constexpr float StripDesignX      = TourHudLayout::TimingDesignX;                                    // 1528.f
    inline constexpr float StripDesignY      = TourHudLayout::MinimapDesignY + TourHudLayout::MinimapDesignH;   // 368.f
    inline constexpr float StripDesignW      = TourHudLayout::TimingDesignW;                                    // 360.f
    inline constexpr float StripDesignH      = 32.f;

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

    // Embedded left-wing TireCompound badge inside the empty bottom band of InstrumentCluster
    // (baseline Y=1048, zero new outer box, 18 px clear of Option A Radar LeftRail at X=500).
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
// Item 503 (Physics 1.6 Wave 1B): Always-Visible English-Only Minimap Wind
// Compass & Left-Wing Mechanical/Aero Damage Indicator Contracts.
// Strictly zero CJK under any UI locale, strictly inside existing HUD boxes.
// =========================================================================
namespace MinimapWindHud
{
    // Top-left Wind Compass housing inside existing 360 x 200 Minimap (1528..1888, 168..368).
    inline constexpr float CompassDesignX         = TourHudLayout::MinimapDesignX + 8.f; // 1536.f
    inline constexpr float CompassDesignY         = TourHudLayout::MinimapDesignY + 8.f; // 176.f
    inline constexpr float CompassDesignW         = 72.f;                                // 1536..1608
    inline constexpr float CompassDesignH         = 80.f;                                // 176..256
    inline constexpr float DialCenterDesignX      = CompassDesignX + CompassDesignW * 0.5f; // 1572.f
    inline constexpr float DialCenterDesignY      = CompassDesignY + 29.f;               // 205.f
    inline constexpr float DialRadiusDesign       = 13.5f;
    inline constexpr float NorthLabelRadiusDesign = 20.5f;
    inline constexpr float ArrowTailRadiusDesign  = 9.0f;
    inline constexpr float ArrowTipRadiusDesign   = 10.5f;

    // Shifted track ribbon fit box strictly disjoint from Compass (14 px horizontal clearance > 11 px focus dot radius)
    // and strictly inside [1528..1888, 168..368] with >= 14 px outer padding on all 4 sides.
    inline constexpr float TrackFitDesignX        = 1622.f;
    inline constexpr float TrackFitDesignY        = 184.f;
    inline constexpr float TrackFitDesignW        = 252.f;                               // 1622..1874
    inline constexpr float TrackFitDesignH        = 168.f;                               // 184..352
    inline constexpr float TrackCenterDesignX     = TrackFitDesignX + TrackFitDesignW * 0.5f; // 1748.f
    inline constexpr float TrackCenterDesignY     = TrackFitDesignY + TrackFitDesignH * 0.5f; // 268.f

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
    int32 SpeedKph = 0;

    // Unit direction vectors in Slate diagram coordinates (+X right, +Y down).
    // DiagramNorthDir points to geographic North after circuit DiagramRotationDeg (-90 deg Monza -> +X / 3 o'clock).
    // DiagramWindDir points in the blowing (downwind) direction (+WindWorldMps) after the same rotation.
    FVector2D DiagramNorthDir = FVector2D(0.0, -1.0);
    FVector2D DiagramWindDir = FVector2D::ZeroVector;

    FString NorthLabel = TEXT("N");
    FString TitleText;
    FString SpeedText;

    C TitleColor = FLinearColor::White;
    C ArrowColor = FLinearColor::White;
    C SpeedColor = FLinearColor::White;

    FAssistHudRect CompassRectDesign;
    FAssistHudRect TrackFitRectDesign;
};

namespace DamageHud
{
    // Compact top-band Damage / Auto-Repair status chip inside Left Wing [500..732, 904..1056]
    // (Y=905..921 leaves 3 px clear gap above FL/FR cells at Y=924, 18 px clear of Option A Radar LeftRail at X=500).
    inline constexpr float ChipDesignX            = TourHudLayout::StripDesignX + 18.f;  // 518.f
    inline constexpr float ChipDesignY            = TourHudLayout::StripDesignY + 1.f;   // 905.f
    inline constexpr float ChipDesignW            = 190.f;                               // 518..708
    inline constexpr float ChipDesignH            = 16.f;                                // 905..921
    inline constexpr float ChipBaseY              = TourHudLayout::StripDesignY + 13.f;  // 917.f
    inline constexpr float TagPillDesignW         = 54.f;                                // 518..572
    inline constexpr float CornerNotchOffsetX     = -6.f;                                // 512..515 (left) / 614..617 (right)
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

    FString TagText;      // "DMG" or "REPAIR" (100% English-only)
    FString DetailText;   // e.g. "FL FR", "AERO", "FL · AERO", "AUTO" (100% English-only)

    C TagTextColor = FLinearColor::White;
    C TagFillColor = FLinearColor::Black;
    C AccentColor = FLinearColor::White;
    C DetailColor = FLinearColor::White;
    C CornerColors[4] = {};

    FAssistHudRect ChipRectDesign;
    FAssistHudRect CornerNotchRectsDesign[4];
};

UNREALTOUR_API FMinimapWindView EvaluateMinimapWindView(
    TourTrackRegistry::ETourCircuitId TrackId,
    const FTourWeatherRuntimeTelemetry& Weather);

UNREALTOUR_API FDamageHudView EvaluateDamageHudView(const FTourTelemetry& Data);

// =========================================================================
// Item 511 (Wave 1B): Live Circuit Signals In-Race HUD View Contracts
// Zero new floating boxes, zero CJK under any UI locale:
//   - Top-center existing single-slot banner (770, 70, 380..500 x 56) with
//     existing 32x26 vector FIA flag slot (+20, +15).
//   - Top-right existing S1/S2/S3 sector bars (1710 + i*42, 53, 36 x 4).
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

    // Clamp low blink phase so pulsing yellow flags & sector bars stay legible against #151517/#232326.
    inline constexpr float YellowPulseMinAlpha   = 0.35f;
    inline constexpr float YellowPulseMaxAlpha   = 1.0f;
}

struct FTourSectorBarView
{
    C Color = FLinearColor::White;
    bool bYellowActive = false;
    bool bDoubleYellow = false;
    float PulseAlpha = 1.f;
    FAssistHudRect RectDesign;
};

struct FTourSectorBarsView
{
    FTourSectorBarView Bars[TourCircuitSignals::SectorCount];
};

UNREALTOUR_API FTourSectorBarsView EvaluateSectorBarsView(
    int32 ActiveSector1Based,
    const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals);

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

struct FArea
{
    float X,Y,W,H;
    bool Contains(V P) const { return P.X>=X && P.X<X+W && P.Y>=Y && P.Y<Y+H; }
};
inline constexpr FArea Dock{147,732,1408,92}, Header{147,22,1408,54}, Drawer{147,88,1408,748};
inline constexpr FArea ResetBtn{147,786,216,42}, ApplyBtn{1325,786,230,42}, SettingsBackBtn{1420,850,135,34};
inline constexpr TourSettings::ESettingId UpscaleIds[4]={
    TourSettings::ESettingId::Upscaler,
    TourSettings::ESettingId::Reflex,
    TourSettings::ESettingId::RayReconstruction,
    TourSettings::ESettingId::FrameGeneration
};
inline constexpr int CategoryCount=7;
inline constexpr int SettingsVisibleRows=10;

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

// Hit regions and paint use the same 1600 x 900 safe frame. The viewport
// retains ownership of pointer capture, keyboard repeat and controller input.

// P1.1-D: Zero-allocation HUD font metrics cache constants (zero magic numbers).
namespace TourHudFontConstants
{
    inline constexpr float MinPtSize = 5.5f;                       // pt, lower clamp matching legacy HudText
    inline constexpr float Em1080ToSlatePtScale = 0.625f;          // 5/6 (1600/1920) * 72/96 pt/px
    inline constexpr float MinSpaceWidthPx = 1.0f;                 // px, lower clamp on measured space advance
    inline constexpr float MaxWidthShrinkEpsilonPx = 1.0f;         // px, minimum width before shrink ratio
    inline constexpr float MinEmShrinkStepPx = 1.0f;               // px, iterative shrink decrement
    inline constexpr float MinEmShrinkSlackPx = 0.5f;              // px, stop margin above MinEmPx1080
    inline constexpr int32 DigitCount = 10;                        // '0'..'9'
    inline constexpr TCHAR FirstAsciiChar = 32;                    // printable ASCII start (' ')
    inline constexpr int32 PrintableAsciiCount = 95;               // printable ASCII 32..126
    inline constexpr int32 StringCacheSlotCount = 64;              // power-of-two direct-mapped string extent cache
    inline constexpr int32 StringCacheSlotMask = StringCacheSlotCount - 1;
    inline constexpr int32 MaxCachedStringLen = 48;                // cap cached string length to short HUD tokens
    inline constexpr int32 InlineRunCapacity = 16;                 // stack non-digit run buffer (0 heap allocs)
    inline constexpr int32 MaxCacheEntries = 256;                  // bounded cache capacity

    // P1.2-C: Single-element FShapedGlyphSequence Slate HUD batching constants (zero magic numbers).
    inline constexpr int32 ShapedSeqCacheSlotCount = 128;          // power-of-two direct-mapped shaped text cache
    inline constexpr int32 ShapedSeqCacheSlotMask = ShapedSeqCacheSlotCount - 1;
    inline constexpr int32 ShapedRunCacheSlotCount = 64;           // power-of-two cache for multi-char non-digit runs
    inline constexpr int32 ShapedRunCacheSlotMask = ShapedRunCacheSlotCount - 1;
    inline constexpr int32 MaxCachedShapedTextLen = 64;            // chars, cap cached full-string length
    inline constexpr int32 ShapedGlyphReserveCount = 32;           // glyphs, pre-reserve per tabular string assembly
    inline constexpr float MinValidFontScale = 0.01f;              // dimensionless, guard against degenerate zero scale
    inline constexpr float FontScaleQuantizeFactor = 256.0f;       // 1/256 scale quantization step for map key
    inline constexpr int32 MaxScaleCachesPerFont = 8;              // bounded DPI scale caches per font entry
    inline constexpr uint8 GlyphTemplateUncached = 0u;
    inline constexpr uint8 GlyphTemplateValid = 1u;
    inline constexpr uint8 GlyphTemplateFallback = 2u;
    inline constexpr TCHAR CommonPrewarmAsciiChars[] = TEXT(" .:+-/%PSLMHKsmC"); // frequent HUD ASCII tokens
}

struct FHudCachedStringExtent
{
    FString Text;
    FVector2D Extent = FVector2D::ZeroVector;
    bool bValid = false;
};

struct FHudCachedShapedSeq
{
    FString Text;
    FShapedGlyphSequencePtr Sequence;
    bool bTabular = false;
};

// P1.2-C: Per-(FontEntry, ViewportFontScale) shaped glyph template table & 128-slot full-string cache.
struct FHudShapedScaleCache
{
    float FontScale = 1.0f;
    int16 TextBaseline = 0;
    uint16 MaxTextHeight = 0;
    const UObject* FontMaterial = nullptr;
    bool bMaterialIsStencil = false;
    FFontOutlineSettings OutlineSettings;
    bool bInitialized = false;
    bool bDigitsValid = false;
    FShapedGlyphSequencePtr ValidationSeq;
    FShapedGlyphEntry DigitGlyphs[TourHudFontConstants::DigitCount];
    FShapedGlyphEntry AsciiGlyphs[TourHudFontConstants::PrintableAsciiCount];
    uint8 AsciiGlyphState[TourHudFontConstants::PrintableAsciiCount] = {};
    FHudCachedShapedSeq FullSeqSlots[TourHudFontConstants::ShapedSeqCacheSlotCount];
    FHudCachedShapedSeq RunSeqSlots[TourHudFontConstants::ShapedRunCacheSlotCount];

    void Reset()
    {
        bInitialized = false;
        bDigitsValid = false;
        MaxTextHeight = 0;
        TextBaseline = 0;
        FontMaterial = nullptr;
        bMaterialIsStencil = false;
        ValidationSeq.Reset();
        FMemory::Memzero(AsciiGlyphState, sizeof(AsciiGlyphState));
        for (FHudCachedShapedSeq& Slot : FullSeqSlots)
        {
            Slot.Text.Reset();
            Slot.Sequence.Reset();
            Slot.bTabular = false;
        }
        for (FHudCachedShapedSeq& Slot : RunSeqSlots)
        {
            Slot.Text.Reset();
            Slot.Sequence.Reset();
            Slot.bTabular = false;
        }
    }
};

struct FHudFontMetricsEntry
{
    FSlateFontInfo Font;
    float SpaceW = TourHudFontConstants::MinSpaceWidthPx;
    float MaxDigitW = 0.f;
    float BaselineOff = 0.f;
    FVector2D DigitExtents[TourHudFontConstants::DigitCount] = {};
    float DigitPadX[TourHudFontConstants::DigitCount] = {};
    // Lazily cached 1-char printable ASCII extents (e.g. '.', ':', '+', '-', '/', '%', 'P') -> 0 FreeType calls in hot loop.
    FVector2D AsciiExtents[TourHudFontConstants::PrintableAsciiCount] = {};
    uint8 AsciiValid[TourHudFontConstants::PrintableAsciiCount] = {};
    // Direct-mapped zero-alloc FStringView extent cache for repeated short HUD labels ("HUR", "ABS", "BEST", "CLEAR", etc.).
    FHudCachedStringExtent StringSlots[TourHudFontConstants::StringCacheSlotCount];
    // P1.2-C: Scale-keyed FShapedGlyphEntry templates & shaped sequence cache (typically 1 entry per viewport DPI).
    TMap<uint32, FHudShapedScaleCache> ShapedByScale;
    uint32 LastScaleKey = 0;
    FHudShapedScaleCache* LastScaleCache = nullptr;
};

struct FHudNonDigitRun
{
    int32 CoreStart = 0;
    int32 CoreLen = 0;
    int32 LeadSpaces = 0;
    float RunWidth = 0.f;
    FVector2D CoreExtent = FVector2D::ZeroVector;
};

// O(1) process-wide HUD font metrics cache keyed by (Language, Face, ExactPtSizeBits).
// Eliminates ~720 FreeType Measure() calls and ~600 FString heap allocations per HUD repaint
// with 0.000 px bit-exact parity against legacy HudText().
class FHudFontMetricsCache
{
public:
    struct FKey
    {
        uint8 Language = 0;
        FName EffectiveFace;
        uint32 PtSizeBits = 0;

        bool operator==(const FKey& Other) const
        {
            return Language == Other.Language
                && EffectiveFace == Other.EffectiveFace
                && PtSizeBits == Other.PtSizeBits;
        }

        friend uint32 GetTypeHash(const FKey& K)
        {
            const uint32 H = HashCombineFast(::GetTypeHash(K.Language), GetTypeHash(K.EffectiveFace));
            return HashCombineFast(H, ::GetTypeHash(K.PtSizeBits));
        }
    };

    static FHudFontMetricsCache& Get()
    {
        static FHudFontMetricsCache Instance;
        return Instance;
    }

    static const FString& DigitString(int32 DigitIndex)
    {
        static const FString Digits[TourHudFontConstants::DigitCount] = {
            TEXT("0"), TEXT("1"), TEXT("2"), TEXT("3"), TEXT("4"),
            TEXT("5"), TEXT("6"), TEXT("7"), TEXT("8"), TEXT("9")
        };
        return Digits[FMath::Clamp(DigitIndex, 0, TourHudFontConstants::DigitCount - 1)];
    }

    FHudFontMetricsEntry& FindOrBuild(const FSlateFontMeasure& MeasureService, float EmPx1080, FName Face)
    {
        if (CachedMeasureService != &MeasureService)
        {
            Entries.Reset();
            CachedMeasureService = &MeasureService;
        }
        if (Entries.Num() >= TourHudFontConstants::MaxCacheEntries)
        {
            Entries.Reset();
        }

        const float PtSize = FMath::Max(
            TourHudFontConstants::MinPtSize,
            EmPx1080 * TourHudFontConstants::Em1080ToSlatePtScale);
        const FName EffectiveFace = Face.IsNone() ? FName(TEXT("Regular")) : Face;

        FKey Key;
        Key.Language = static_cast<uint8>(TourLoc::GetLanguage());
        Key.EffectiveFace = EffectiveFace;
        Key.PtSizeBits = BitCast<uint32>(PtSize);

        if (FHudFontMetricsEntry* Found = Entries.Find(Key))
        {
            ++CacheHits;
            return *Found;
        }

        ++CacheMisses;
        FHudFontMetricsEntry& Entry = Entries.Add(Key);
        Entry.Font = TourLoc::MakeSlateFont(PtSize, EffectiveFace);
        Entry.SpaceW = FMath::Max(
            TourHudFontConstants::MinSpaceWidthPx,
            float(MeasureService.Measure(FStringView(TEXT("A A")), Entry.Font).X
                - MeasureService.Measure(FStringView(TEXT("AA")), Entry.Font).X));
        Entry.MaxDigitW = 0.f;
        for (int32 D = 0; D < TourHudFontConstants::DigitCount; ++D)
        {
            const FVector2D Ext = MeasureService.Measure(DigitString(D), Entry.Font);
            Entry.DigitExtents[D] = Ext;
            Entry.MaxDigitW = FMath::Max(Entry.MaxDigitW, float(Ext.X));
        }
        for (int32 D = 0; D < TourHudFontConstants::DigitCount; ++D)
        {
            Entry.DigitPadX[D] = FMath::Max(0.f, (Entry.MaxDigitW - float(Entry.DigitExtents[D].X)) * 0.5f);
        }
        const float MaxCharH = float(MeasureService.GetMaxCharacterHeight(Entry.Font, 1.f));
        Entry.BaselineOff = MaxCharH + float(MeasureService.GetBaseline(Entry.Font, 1.f));
        return Entry;
    }

    static FVector2D MeasureCoreView(const FSlateFontMeasure& MeasureService, FHudFontMetricsEntry& Entry, FStringView CoreView)
    {
        const int32 Len = CoreView.Len();
        if (Len == 1)
        {
            const TCHAR Ch = CoreView[0];
            if (Ch >= TourHudFontConstants::FirstAsciiChar
                && Ch < TourHudFontConstants::FirstAsciiChar + TourHudFontConstants::PrintableAsciiCount)
            {
                const int32 Idx = int32(Ch - TourHudFontConstants::FirstAsciiChar);
                if (!Entry.AsciiValid[Idx])
                {
                    Entry.AsciiExtents[Idx] = MeasureService.Measure(CoreView, Entry.Font);
                    Entry.AsciiValid[Idx] = 1u;
                }
                return Entry.AsciiExtents[Idx];
            }
        }
        if (Len > 1 && Len <= TourHudFontConstants::MaxCachedStringLen)
        {
            const uint32 Hash = GetTypeHash(CoreView);
            FHudCachedStringExtent& Slot = Entry.StringSlots[Hash & TourHudFontConstants::StringCacheSlotMask];
            if (Slot.bValid
                && Slot.Text.Len() == Len
                && FCString::Strncmp(*Slot.Text, CoreView.GetData(), Len) == 0)
            {
                return Slot.Extent;
            }
            const FVector2D Measured = MeasureService.Measure(CoreView, Entry.Font);
            Slot.Text.Reset();
            Slot.Text.AppendChars(CoreView.GetData(), Len);
            Slot.Extent = Measured;
            Slot.bValid = true;
            return Measured;
        }
        return MeasureService.Measure(CoreView, Entry.Font);
    }

    // Pure layout evaluator shared by HudText() and TourPerf11GuardrailTests (0 heap allocs for <= 16 runs).
    static void EvaluateHudTextLayout(
        const FSlateFontMeasure& MeasureService,
        const FString& Value,
        float EmPx1080,
        FName Face,
        bool bTabular,
        float MaxWidthDesign,
        float MinEmPx1080,
        FHudFontMetricsEntry*& OutEntry,
        bool& OutHasDigit,
        float& OutTotalW,
        FVector2D& OutWholeExtent,
        TArray<FHudNonDigitRun, TInlineAllocator<TourHudFontConstants::InlineRunCapacity>>& OutRuns)
    {
        OutHasDigit = false;
        if (bTabular)
        {
            for (TCHAR Ch : Value)
            {
                if (Ch >= TEXT('0') && Ch <= TEXT('9'))
                {
                    OutHasDigit = true;
                    break;
                }
            }
        }

        FHudFontMetricsCache& Cache = Get();
        const FStringView ValueView(Value);

        auto MeasureLayout = [&](float TestEm)
        {
            OutRuns.Reset();
            OutEntry = &Cache.FindOrBuild(MeasureService, TestEm, Face);
            if (!OutHasDigit)
            {
                OutWholeExtent = MeasureCoreView(MeasureService, *OutEntry, ValueView);
                OutTotalW = float(OutWholeExtent.X);
                return;
            }
            OutTotalW = 0.f;
            int32 RunStart = -1;
            const int32 Len = Value.Len();
            for (int32 I = 0; I <= Len; ++I)
            {
                const bool bIsDigit = (I < Len) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
                if (I == Len || bIsDigit)
                {
                    if (RunStart >= 0)
                    {
                        const int32 RunLen = I - RunStart;
                        int32 Lead = 0;
                        while (Lead < RunLen && Value[RunStart + Lead] == TEXT(' '))
                        {
                            ++Lead;
                        }
                        int32 Trail = 0;
                        while (Lead + Trail < RunLen && Value[RunStart + RunLen - 1 - Trail] == TEXT(' '))
                        {
                            ++Trail;
                        }
                        const int32 CoreLen = RunLen - Lead - Trail;
                        const int32 CoreStart = RunStart + Lead;
                        FVector2D CoreExt = FVector2D::ZeroVector;
                        if (CoreLen > 0)
                        {
                            CoreExt = MeasureCoreView(MeasureService, *OutEntry, ValueView.Mid(CoreStart, CoreLen));
                        }
                        const float RunW = float(Lead + Trail) * OutEntry->SpaceW + float(CoreExt.X);
                        OutTotalW += RunW;
                        OutRuns.Add(FHudNonDigitRun{CoreStart, CoreLen, Lead, RunW, CoreExt});
                        RunStart = -1;
                    }
                    if (bIsDigit)
                    {
                        OutTotalW += OutEntry->MaxDigitW;
                    }
                }
                else if (RunStart < 0)
                {
                    RunStart = I;
                }
            }
        };

        float ChosenEm = EmPx1080;
        MeasureLayout(ChosenEm);

        if (MaxWidthDesign > 0.f)
        {
            const float MaxSlateW = MaxWidthDesign * TourHudLayout::DesignToSlate;
            if (OutTotalW > MaxSlateW && OutTotalW > TourHudFontConstants::MaxWidthShrinkEpsilonPx)
            {
                ChosenEm = FMath::Clamp(ChosenEm * (MaxSlateW / OutTotalW), MinEmPx1080, EmPx1080);
                MeasureLayout(ChosenEm);
                while (OutTotalW > MaxSlateW && ChosenEm > MinEmPx1080 + TourHudFontConstants::MinEmShrinkSlackPx)
                {
                    ChosenEm = FMath::Max(MinEmPx1080, ChosenEm - TourHudFontConstants::MinEmShrinkStepPx);
                    MeasureLayout(ChosenEm);
                }
            }
        }
    }

    // P1.2-C: Ensure per-(Entry, FontScale) 0..9 digit & common ASCII FShapedGlyphEntry templates are built.
    static FHudShapedScaleCache& FindOrBuildShapedScaleCache(
        FSlateFontCache& FontCache,
        FHudFontMetricsEntry& Entry,
        float FontScale)
    {
        const float SafeScale = FMath::Max(TourHudFontConstants::MinValidFontScale, FontScale);
        const uint32 ScaleKey = static_cast<uint32>(FMath::RoundToInt(SafeScale * TourHudFontConstants::FontScaleQuantizeFactor));
        if (Entry.LastScaleCache != nullptr && Entry.LastScaleKey == ScaleKey)
        {
            FHudShapedScaleCache& CachedSC = *Entry.LastScaleCache;
            if (CachedSC.bInitialized && CachedSC.ValidationSeq.IsValid() && !CachedSC.ValidationSeq->IsDirty())
            {
                return CachedSC;
            }
        }
        if (Entry.ShapedByScale.Num() >= TourHudFontConstants::MaxScaleCachesPerFont && !Entry.ShapedByScale.Contains(ScaleKey))
        {
            Entry.ShapedByScale.Reset();
            Entry.LastScaleCache = nullptr;
            Entry.LastScaleKey = 0;
        }

        FHudShapedScaleCache& SC = Entry.ShapedByScale.FindOrAdd(ScaleKey);
        Entry.LastScaleKey = ScaleKey;
        Entry.LastScaleCache = &SC;
        if (SC.bInitialized && SC.ValidationSeq.IsValid() && !SC.ValidationSeq->IsDirty())
        {
            return SC;
        }

        SC.Reset();
        SC.FontScale = SafeScale;
        SC.bInitialized = true;
        SC.bDigitsValid = true;

        for (int32 D = 0; D < TourHudFontConstants::DigitCount; ++D)
        {
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeUnidirectionalText(
                DigitString(D), Entry.Font, SafeScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            if (D == 0)
            {
                SC.ValidationSeq = Seq;
                SC.TextBaseline = Seq->GetTextBaseline();
                SC.MaxTextHeight = Seq->GetMaxTextHeight();
                SC.FontMaterial = Seq->GetFontMaterial();
                SC.bMaterialIsStencil = Seq->IsMaterialStencil();
                SC.OutlineSettings = Seq->GetFontOutlineSettings();
            }
            const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();
            if (Glyphs.Num() == 1 && Glyphs[0].FontFaceData.IsValid())
            {
                SC.DigitGlyphs[D] = Glyphs[0];
            }
            else
            {
                SC.bDigitsValid = false;
            }
        }

        // Pre-warm common HUD ASCII glyph templates once per (font, scale).
        for (const TCHAR* P = TourHudFontConstants::CommonPrewarmAsciiChars; *P != TEXT('\0'); ++P)
        {
            const TCHAR Ch = *P;
            if (Ch >= TourHudFontConstants::FirstAsciiChar
                && Ch < TourHudFontConstants::FirstAsciiChar + TourHudFontConstants::PrintableAsciiCount)
            {
                const int32 Idx = int32(Ch - TourHudFontConstants::FirstAsciiChar);
                if (SC.AsciiGlyphState[Idx] == TourHudFontConstants::GlyphTemplateUncached)
                {
                    const FShapedGlyphSequenceRef Seq = FontCache.ShapeUnidirectionalText(
                        &Ch, 0, 1, Entry.Font, SafeScale,
                        TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
                    const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();
                    if (Glyphs.Num() == 1 && Glyphs[0].FontFaceData.IsValid())
                    {
                        SC.AsciiGlyphs[Idx] = Glyphs[0];
                        SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateValid;
                    }
                    else
                    {
                        SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateFallback;
                    }
                }
            }
        }
        return SC;
    }

    static bool TryGetAsciiGlyphTemplate(
        FSlateFontCache& FontCache,
        const FSlateFontInfo& Font,
        FHudShapedScaleCache& SC,
        TCHAR Ch,
        FShapedGlyphEntry& OutGlyph)
    {
        if (Ch < TourHudFontConstants::FirstAsciiChar
            || Ch >= TourHudFontConstants::FirstAsciiChar + TourHudFontConstants::PrintableAsciiCount)
        {
            return false;
        }
        const int32 Idx = int32(Ch - TourHudFontConstants::FirstAsciiChar);
        if (SC.AsciiGlyphState[Idx] == TourHudFontConstants::GlyphTemplateUncached)
        {
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeUnidirectionalText(
                &Ch, 0, 1, Font, SC.FontScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();
            if (Glyphs.Num() == 1 && Glyphs[0].FontFaceData.IsValid())
            {
                SC.AsciiGlyphs[Idx] = Glyphs[0];
                SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateValid;
            }
            else
            {
                SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateFallback;
            }
        }
        if (SC.AsciiGlyphState[Idx] == TourHudFontConstants::GlyphTemplateValid)
        {
            OutGlyph = SC.AsciiGlyphs[Idx];
            return true;
        }
        return false;
    }

    static FShapedGlyphSequencePtr GetOrShapeRunSequence(
        FSlateFontCache& FontCache,
        const FSlateFontInfo& Font,
        FHudShapedScaleCache& SC,
        FStringView RunView)
    {
        const int32 Len = RunView.Len();
        if (Len <= 0)
        {
            return nullptr;
        }
        if (Len <= TourHudFontConstants::MaxCachedShapedTextLen)
        {
            const uint32 Hash = GetTypeHash(RunView);
            FHudCachedShapedSeq& Slot = SC.RunSeqSlots[Hash & TourHudFontConstants::ShapedRunCacheSlotMask];
            if (Slot.Sequence.IsValid()
                && !Slot.Sequence->IsDirty()
                && Slot.Text.Len() == Len
                && FCString::Strncmp(*Slot.Text, RunView.GetData(), Len) == 0)
            {
                return Slot.Sequence;
            }
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeBidirectionalText(
                RunView.GetData(), 0, Len, Font, SC.FontScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            Slot.Text.Reset();
            Slot.Text.AppendChars(RunView.GetData(), Len);
            Slot.Sequence = Seq;
            Slot.bTabular = false;
            return Seq;
        }
        return FontCache.ShapeBidirectionalText(
            RunView.GetData(), 0, Len, Font, SC.FontScale,
            TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
    }

    // Pure helper counting how many separate FSlateDrawElement::MakeText calls legacy HudText() emitted.
    static int32 ComputeLegacyHudTextElementCount(
        bool bHasDigit,
        const FString& Value,
        TArrayView<const FHudNonDigitRun> Runs)
    {
        if (Value.IsEmpty())
        {
            return 0;
        }
        if (!bHasDigit)
        {
            return 1;
        }
        int32 Count = 0;
        for (const FHudNonDigitRun& R : Runs)
        {
            if (R.CoreLen > 0)
            {
                ++Count;
            }
        }
        for (TCHAR Ch : Value)
        {
            if (Ch >= TEXT('0') && Ch <= TEXT('9'))
            {
                ++Count;
            }
        }
        return Count;
    }

    // P1.2-C: Assemble or retrieve a single FShapedGlyphSequence for HudText() / TextBaseline()
    // with 0.000 px tabular coordinate parity against legacy per-digit MakeText().
    // Returns nullptr only if the string has no visible/renderable glyphs or font cache is invalid.
    static FShapedGlyphSequencePtr GetOrBuildHudShapedSequence(
        FSlateFontCache& FontCache,
        FHudFontMetricsEntry& Entry,
        float FontScale,
        const FString& Value,
        bool bHasDigit,
        TArrayView<const FHudNonDigitRun> Runs,
        bool* bOutCacheHit = nullptr)
    {
        if (bOutCacheHit)
        {
            *bOutCacheHit = false;
        }
        if (Value.IsEmpty())
        {
            return nullptr;
        }

        FHudShapedScaleCache& SC = FindOrBuildShapedScaleCache(FontCache, Entry, FontScale);
        if (SC.MaxTextHeight == 0)
        {
            return nullptr;
        }

        const int32 Len = Value.Len();
        const bool bCacheable = (Len <= TourHudFontConstants::MaxCachedShapedTextLen);
        FHudCachedShapedSeq* FullSlot = nullptr;
        if (bCacheable)
        {
            const uint32 Hash = HashCombineFast(GetTypeHash(FStringView(Value)), bHasDigit ? 1u : 0u);
            FullSlot = &SC.FullSeqSlots[Hash & TourHudFontConstants::ShapedSeqCacheSlotMask];
            if (FullSlot->Sequence.IsValid()
                && !FullSlot->Sequence->IsDirty()
                && FullSlot->bTabular == bHasDigit
                && FullSlot->Text.Len() == Len
                && FCString::Strncmp(*FullSlot->Text, *Value, Len) == 0)
            {
                if (bOutCacheHit)
                {
                    *bOutCacheHit = true;
                }
                return FullSlot->Sequence;
            }
        }

        FShapedGlyphSequencePtr BuiltSeq;
        if (!bHasDigit)
        {
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeBidirectionalText(
                Value, Entry.Font, SC.FontScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            if (Seq->GetGlyphsToRender().Num() > 0 && Seq->GetMaxTextHeight() > 0)
            {
                BuiltSeq = Seq;
            }
        }
        else if (SC.bDigitsValid)
        {
            TArray<FShapedGlyphEntry> Glyphs;
            Glyphs.Reserve(FMath::Max(Len, TourHudFontConstants::ShapedGlyphReserveCount));

            const float Scale = SC.FontScale;
            const FStringView ValueView(Value);
            float RelX = 0.0f;
            int32 PenPx = 0;
            int32 RunIdx = 0;
            int32 RunStart = -1;

            for (int32 I = 0; I <= Len; ++I)
            {
                const bool bIsDigit = (I < Len) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
                if (I == Len || bIsDigit)
                {
                    if (RunStart >= 0)
                    {
                        const FHudNonDigitRun& R = Runs[RunIdx++];
                        const float LeadW = float(R.LeadSpaces) * Entry.SpaceW;
                        RelX += LeadW;
                        if (R.CoreLen > 0)
                        {
                            const int32 RunStartPx = FMath::RoundToInt(RelX * Scale);
                            FShapedGlyphEntry SingleGlyph;
                            if (R.CoreLen == 1 && TryGetAsciiGlyphTemplate(FontCache, Entry.Font, SC, Value[R.CoreStart], SingleGlyph))
                            {
                                SingleGlyph.SourceIndex = R.CoreStart;
                                const int32 DeltaPx = RunStartPx - PenPx;
                                SingleGlyph.XOffset = static_cast<int16>(FMath::Clamp<int32>(int32(SingleGlyph.XOffset) + DeltaPx, MIN_int16, MAX_int16));
                                const int32 AdvPx = FMath::Clamp<int32>(int32(SingleGlyph.XAdvance) + DeltaPx, MIN_int16, MAX_int16);
                                SingleGlyph.XAdvance = static_cast<int16>(AdvPx);
                                PenPx += AdvPx;
                                Glyphs.Add(SingleGlyph);
                            }
                            else
                            {
                                const FShapedGlyphSequencePtr RunSeq = GetOrShapeRunSequence(
                                    FontCache, Entry.Font, SC, ValueView.Mid(R.CoreStart, R.CoreLen));
                                if (RunSeq.IsValid())
                                {
                                    const TArray<FShapedGlyphEntry>& RunGlyphs = RunSeq->GetGlyphsToRender();
                                    for (int32 GIdx = 0; GIdx < RunGlyphs.Num(); ++GIdx)
                                    {
                                        FShapedGlyphEntry G = RunGlyphs[GIdx];
                                        G.SourceIndex = R.CoreStart + G.SourceIndex;
                                        if (GIdx == 0)
                                        {
                                            const int32 DeltaPx = RunStartPx - PenPx;
                                            G.XOffset = static_cast<int16>(FMath::Clamp<int32>(int32(G.XOffset) + DeltaPx, MIN_int16, MAX_int16));
                                            G.XAdvance = static_cast<int16>(FMath::Clamp<int32>(int32(G.XAdvance) + DeltaPx, MIN_int16, MAX_int16));
                                        }
                                        PenPx += int32(G.XAdvance);
                                        Glyphs.Add(G);
                                    }
                                }
                            }
                        }
                        RelX += (R.RunWidth - LeadW);
                        RunStart = -1;
                    }

                    if (bIsDigit)
                    {
                        const int32 DigitIdx = int32(Value[I] - TEXT('0'));
                        FShapedGlyphEntry G = SC.DigitGlyphs[DigitIdx];
                        G.SourceIndex = I;
                        const int32 DigitTargetPx = FMath::RoundToInt((RelX + Entry.DigitPadX[DigitIdx]) * Scale);
                        const int32 NextSlotPx = FMath::RoundToInt((RelX + Entry.MaxDigitW) * Scale);
                        const int32 OffsetDeltaPx = DigitTargetPx - PenPx;
                        const int32 AdvancePx = NextSlotPx - PenPx;
                        G.XOffset = static_cast<int16>(FMath::Clamp<int32>(int32(G.XOffset) + OffsetDeltaPx, MIN_int16, MAX_int16));
                        G.XAdvance = static_cast<int16>(FMath::Clamp<int32>(AdvancePx, MIN_int16, MAX_int16));
                        PenPx += int32(G.XAdvance);
                        RelX += Entry.MaxDigitW;
                        Glyphs.Add(G);
                    }
                }
                else if (RunStart < 0)
                {
                    RunStart = I;
                }
            }

            if (Glyphs.Num() > 0)
            {
                BuiltSeq = MakeShared<FShapedGlyphSequence>(
                    MoveTemp(Glyphs),
                    SC.TextBaseline,
                    SC.MaxTextHeight,
                    SC.FontMaterial,
                    SC.bMaterialIsStencil,
                    SC.OutlineSettings,
                    FShapedGlyphSequence::FSourceTextRange(0, Len));
            }
        }

        if (bCacheable && FullSlot && BuiltSeq.IsValid())
        {
            FullSlot->Text = Value;
            FullSlot->Sequence = BuiltSeq;
            FullSlot->bTabular = bHasDigit;
        }
        return BuiltSeq;
    }

    void Reset()
    {
        Entries.Reset();
        CachedMeasureService = nullptr;
        CacheHits = 0;
        CacheMisses = 0;
    }

    uint64 GetCacheHits() const { return CacheHits; }
    uint64 GetCacheMisses() const { return CacheMisses; }
    int32 GetEntryCount() const { return Entries.Num(); }

private:
    const FSlateFontMeasure* CachedMeasureService = nullptr;
    TMap<FKey, FHudFontMetricsEntry> Entries;
    uint64 CacheHits = 0;
    uint64 CacheMisses = 0;
};

struct FPanel
{
    const FGeometry& Geo;
    FSlateWindowElementList& List;
    int32 Z;
    float Opacity = 1.f;
    float OffsetYDesign = 0.f;
    const TSharedRef<FSlateFontMeasure> Measure=FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
    const TSharedRef<FSlateFontCache> FontCache=FSlateApplication::Get().GetRenderer()->GetFontCache();

    FPanel WithOpacityOffset(float NewOpacity, float NewOffsetYDesign = 0.f) const
    {
        return FPanel{Geo, List, Z, Opacity * FMath::Clamp(NewOpacity, 0.f, 1.f), OffsetYDesign + NewOffsetYDesign, Measure, FontCache};
    }

    C ModColor(C Color) const
    {
        Color.A *= FMath::Clamp(Opacity, 0.f, 1.f);
        return Color;
    }

    float OffsetYSlate() const
    {
        return OffsetYDesign * TourHudLayout::DesignToSlate;
    }

    FPaintGeometry At(float X,float Y,float W,float H) const
    {
        return Geo.ToPaintGeometry(FVector2f(W,H),FSlateLayoutTransform(FVector2f(X,Y + OffsetYSlate())));
    }
    void Box(float X,float Y,float W,float H,C Color,int Radius=0,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        static TMap<int,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Radius);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Radius));
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,ModColor(Color));
    }
    // Crisp circular lower-right 70/30 diagonal split wedge for 2-tone MinimalistStripe & RaceLivery swatch chips.
    // Built from exact circular chord spans via Slate anti-aliased MakeLines so it renders identically
    // across DX12, offscreen captures, and NullRHI with zero external brush-resource dependencies.
    void DrawCircleDiagonalSplit(float CenterX, float CenterY, float Radius, C SplitColor, int Depth = 3) const
    {
        if (Opacity <= 0.002f) return;
        const float ShiftY = OffsetYSlate();
        const C FinalCol = ModColor(SplitColor);
        constexpr float InvSqrt2 = 0.70710678f;
        const float R = FMath::Max(2.f, Radius - 0.6f);
        const float StartD = R * 0.22f; // 70/30 visual split along lower-right diagonal
        const float EndD = R - 0.8f;
        constexpr int32 Steps = 8;
        const float StepD = (EndD - StartD) / float(Steps);
        const float Thickness = StepD * 1.45f;
        const FPaintGeometry PaintGeo = Geo.ToPaintGeometry();
        for (int32 I = 0; I <= Steps; ++I)
        {
            const float D = StartD + float(I) * StepD;
            const float HalfChord = FMath::Sqrt(FMath::Max(0.f, R * R - D * D));
            const float TrimH = FMath::Max(0.25f, HalfChord - 0.5f);
            const float MidX = CenterX + D * InvSqrt2;
            const float MidY = CenterY + ShiftY + D * InvSqrt2;
            const float Dx = TrimH * InvSqrt2;
            const float Dy = -TrimH * InvSqrt2;
            TArray<FVector2D> Seg = {
                FVector2D(MidX - Dx, MidY - Dy),
                FVector2D(MidX + Dx, MidY + Dy),
            };
            FSlateDrawElement::MakeLines(List, Z + Depth, PaintGeo, Seg, ESlateDrawEffect::None, FinalCol, true, Thickness);
        }
    }
    void BoxF(float X,float Y,float W,float H,C Color,float Radius=0.f,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        const int32 Key=FMath::Max(0,FMath::RoundToInt(Radius*4.f));
        static TMap<int32,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Key)*0.25f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,ModColor(Color));
    }
    void StrokeBoxF(float X,float Y,float W,float H,C Fill,float Radius,C Border,float BorderWidth=1.f,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        const C ModBorder = ModColor(Border);
        const uint64 RKey=uint64(FMath::Max(0,FMath::RoundToInt(Radius*4.f)));
        const uint64 WKey=uint64(FMath::Max(1,FMath::RoundToInt(BorderWidth*4.f)));
        const uint64 CKey=uint64(ModBorder.ToFColor(true).DWColor());
        const uint64 Key=(RKey<<44)^(WKey<<32)^CKey;
        static TMap<uint64,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(RKey)*0.25f,ModBorder,float(WKey)*0.25f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,ModColor(Fill));
    }
    void RoundedBox4(float X,float Y,float W,float H,C Fill,const FVector4& Radii,C Border,float BorderWidth=1.f,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        const C ModBorder = ModColor(Border);
        const uint64 R0=uint64(FMath::Clamp(FMath::RoundToInt(Radii.X*2.f),0,255));
        const uint64 R1=uint64(FMath::Clamp(FMath::RoundToInt(Radii.Y*2.f),0,255));
        const uint64 R2=uint64(FMath::Clamp(FMath::RoundToInt(Radii.Z*2.f),0,255));
        const uint64 R3=uint64(FMath::Clamp(FMath::RoundToInt(Radii.W*2.f),0,255));
        const uint64 WKey=uint64(FMath::Clamp(FMath::RoundToInt(BorderWidth*4.f),0,63));
        const uint64 CKey=uint64(ModBorder.ToFColor(true).DWColor());
        const uint64 Key=((R0<<56)^(R1<<48)^(R2<<40)^(R3<<32)) ^ ((WKey<<26)^CKey);
        static TMap<uint64,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush)
        {
            const FVector4 Q(float(R0)*0.5f,float(R1)*0.5f,float(R2)*0.5f,float(R3)*0.5f);
            Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,Q,ModBorder,float(WKey)*0.25f);
        }
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,ModColor(Fill));
    }
    void GradientBox(float X,float Y,float W,float H,TArray<FSlateGradientStop> Stops,EOrientation Orientation,float Radius=0.f,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        if (Opacity < 0.999f)
        {
            for (FSlateGradientStop& Stop : Stops) Stop.Color = ModColor(Stop.Color);
        }
        FSlateDrawElement::MakeGradient(List,Z+Depth,At(X,Y,W,H),MoveTemp(Stops),Orientation,ESlateDrawEffect::None,FVector4f(Radius,Radius,Radius,Radius));
    }
    struct FScopedClip
    {
        FSlateWindowElementList& List;
        FScopedClip(const FPanel& P, float DesignX, float DesignY, float DesignW, float DesignH)
            : List(P.List)
        {
            constexpr float K = TourHudLayout::DesignToSlate;
            List.PushClip(FSlateClippingZone(P.At(DesignX * K, DesignY * K, DesignW * K, DesignH * K)));
        }
        ~FScopedClip() { List.PopClip(); }
    };

    float SnapRuleSlate(float DesignPx = 1.f) const
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const float Scale = FMath::Max(0.25f, Geo.GetAccumulatedLayoutTransform().GetScale());
        return FMath::Max(DesignPx * K, 1.f / Scale);
    }

    void HudBox(float DesignX, float DesignY, float DesignW, float DesignH, C Color, int Depth = 0) const
    {
        if (Opacity <= 0.002f || DesignW <= 0.f || DesignH <= 0.f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        FSlateDrawElement::MakeBox(List, Z + Depth,
            At(DesignX * K, DesignY * K, DesignW * K, DesignH * K),
            FCoreStyle::Get().GetBrush("WhiteBrush"), ESlateDrawEffect::None, ModColor(Color));
    }

    void HudRuleH(float DesignX, float DesignY, float DesignW, C Color, int Depth = 1) const
    {
        if (Opacity <= 0.002f || DesignW <= 0.f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        FSlateDrawElement::MakeBox(List, Z + Depth,
            At(DesignX * K, DesignY * K, DesignW * K, SnapRuleSlate(1.f)),
            FCoreStyle::Get().GetBrush("WhiteBrush"), ESlateDrawEffect::None, ModColor(Color));
    }

    void HudRuleV(float DesignX, float DesignY, float DesignH, C Color, int Depth = 1) const
    {
        if (Opacity <= 0.002f || DesignH <= 0.f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        FSlateDrawElement::MakeBox(List, Z + Depth,
            At(DesignX * K, DesignY * K, SnapRuleSlate(1.f), DesignH * K),
            FCoreStyle::Get().GetBrush("WhiteBrush"), ESlateDrawEffect::None, ModColor(Color));
    }

    void HudGlass(float DesignX, float DesignY, float DesignW, float DesignH, float Alpha = 1.f, int Depth = 0) const
    {
        HudBox(DesignX, DesignY, DesignW, DesignH, ScaleAlpha(HudSmoke, Alpha), Depth);
        HudRuleH(DesignX, DesignY, DesignW, ScaleAlpha(HudEdge, Alpha), Depth + 1);
    }

    // Unified HUD baseline-anchored text in 1920x1080 design coordinates with true tabular digit advances.
    // Align: -1 = left (start), 0 = center (middle), +1 = right (end).
    // P1.2-C: Emits a single FSlateDrawElement::MakeShapedText using pre-cached 0..9 and ASCII
    // FShapedGlyphEntry templates with 0.000 px coordinate parity (<= 1/4 Slate elements vs legacy).
    void HudText(float DesignX, float DesignBaselineY, const FString& Value, float EmPx1080, C Color,
        int Align = -1, FName Face = "Bold", bool bTabular = true, int Depth = 2,
        float MaxWidthDesign = 0.f, float MinEmPx1080 = 9.f) const
    {
        if (Opacity <= 0.002f || Value.IsEmpty()) return;
        Color = ModColor(Color);
        constexpr float K = TourHudLayout::DesignToSlate;

        FHudFontMetricsEntry* Entry = nullptr;
        bool bHasDigit = false;
        float TotalW = 0.f;
        FVector2D WholeExtent = FVector2D::ZeroVector;
        TArray<FHudNonDigitRun, TInlineAllocator<TourHudFontConstants::InlineRunCapacity>> Runs;
        FHudFontMetricsCache::EvaluateHudTextLayout(
            *Measure, Value, EmPx1080, Face, bTabular, MaxWidthDesign, MinEmPx1080,
            Entry, bHasDigit, TotalW, WholeExtent, Runs);

        const float DrawY = DesignBaselineY * K - Entry->BaselineOff;
        const float AnchorX = DesignX * K;
        float CursorX = (Align < 0) ? AnchorX : (Align > 0) ? (AnchorX - TotalW) : (AnchorX - TotalW * 0.5f);

        const float FontScale = FMath::Max(
            TourHudFontConstants::MinValidFontScale,
            Geo.GetAccumulatedLayoutTransform().GetScale());
        const FShapedGlyphSequencePtr ShapedSeq = FHudFontMetricsCache::GetOrBuildHudShapedSequence(
            *FontCache, *Entry, FontScale, Value, bHasDigit, MakeArrayView(Runs));
        if (ShapedSeq.IsValid() && ShapedSeq->GetGlyphsToRender().Num() > 0 && ShapedSeq->GetMaxTextHeight() > 0)
        {
            const float BoxH = bHasDigit
                ? FMath::Max(float(Entry->DigitExtents[0].Y), Entry->BaselineOff)
                : float(WholeExtent.Y);
            FSlateDrawElement::MakeShapedText(
                List, Z + Depth, At(CursorX, DrawY, TotalW, BoxH),
                ShapedSeq.ToSharedRef(), ESlateDrawEffect::None, Color, Color);
            return;
        }

        // Safe fallback if font cache cannot shape (e.g., stripped test font).
        if (!bHasDigit)
        {
            FSlateDrawElement::MakeText(List, Z + Depth, At(CursorX, DrawY, WholeExtent.X, WholeExtent.Y),
                Value, Entry->Font, ESlateDrawEffect::None, Color);
            return;
        }

        int32 RunIdx = 0;
        int32 RunStart = -1;
        const int32 Len = Value.Len();
        for (int32 I = 0; I <= Len; ++I)
        {
            const bool bIsDigit = (I < Len) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
            if (I == Len || bIsDigit)
            {
                if (RunStart >= 0)
                {
                    const FHudNonDigitRun& R = Runs[RunIdx++];
                    if (R.CoreLen > 0)
                    {
                        FSlateDrawElement::MakeText(
                            List, Z + Depth,
                            At(CursorX + float(R.LeadSpaces) * Entry->SpaceW, DrawY, R.CoreExtent.X, R.CoreExtent.Y),
                            Value, R.CoreStart, R.CoreStart + R.CoreLen, Entry->Font, ESlateDrawEffect::None, Color);
                    }
                    CursorX += R.RunWidth;
                    RunStart = -1;
                }
                if (bIsDigit)
                {
                    const int32 DigitIdx = int32(Value[I] - TEXT('0'));
                    const FVector2D& Ext = Entry->DigitExtents[DigitIdx];
                    FSlateDrawElement::MakeText(
                        List, Z + Depth,
                        At(CursorX + Entry->DigitPadX[DigitIdx], DrawY, Ext.X, Ext.Y),
                        FHudFontMetricsCache::DigitString(DigitIdx), Entry->Font, ESlateDrawEffect::None, Color);
                    CursorX += Entry->MaxDigitW;
                }
            }
            else if (RunStart < 0)
            {
                RunStart = I;
            }
        }
    }

    // Baseline-anchored typography for V3 motorsport instruments.
    // EmPx1080 is the 1920x1080 design em height; converted to 1600x900 Slate points (5/6 * 72/96 = 0.625).
    // Align: -1 = left (start), 0 = center (middle), +1 = right (end).
    void TextBaseline(float X,float BaselineY,const FString& Value,float EmPx1080,C Color,int Align=0,
        FName Face="Bold",float TrackPx1080=0.f,bool bTabular=false,int Depth=2) const
    {
        if (Opacity <= 0.002f || Value.IsEmpty()) return;
        Color = ModColor(Color);
        if (FMath::Abs(TrackPx1080) <= 0.01f && !bTabular)
        {
            FHudFontMetricsEntry& Entry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, EmPx1080, Face);
            const FVector2D Extent = FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(Value));
            const float DrawX = (Align < 0) ? X : (Align > 0) ? (X - float(Extent.X)) : (X - float(Extent.X) * 0.5f);
            const float DrawY = BaselineY - Entry.BaselineOff;
            const float FontScale = FMath::Max(
                TourHudFontConstants::MinValidFontScale,
                Geo.GetAccumulatedLayoutTransform().GetScale());
            const FShapedGlyphSequencePtr ShapedSeq = FHudFontMetricsCache::GetOrBuildHudShapedSequence(
                *FontCache, Entry, FontScale, Value, /*bHasDigit=*/false, TArrayView<const FHudNonDigitRun>());
            if (ShapedSeq.IsValid() && ShapedSeq->GetGlyphsToRender().Num() > 0 && ShapedSeq->GetMaxTextHeight() > 0)
            {
                FSlateDrawElement::MakeShapedText(
                    List, Z + Depth, At(DrawX, DrawY, Extent.X, Extent.Y),
                    ShapedSeq.ToSharedRef(), ESlateDrawEffect::None, Color, Color);
                return;
            }
            FSlateDrawElement::MakeText(List, Z + Depth, At(DrawX, DrawY, Extent.X, Extent.Y), Value, Entry.Font, ESlateDrawEffect::None, Color);
            return;
        }
        const float PtSize = FMath::Max(TourHudFontConstants::MinPtSize, EmPx1080 * TourHudFontConstants::Em1080ToSlatePtScale);
        FSlateFontInfo Font = TourLoc::MakeSlateFont(PtSize, Face);
        if (FMath::Abs(TrackPx1080) > 0.01f)
            Font.LetterSpacing = FMath::RoundToInt((TrackPx1080 / FMath::Max(1.f, EmPx1080)) * 1000.f);
        if (bTabular)
        {
            Font.bForceMonospaced = true;
            Font.MonospacedWidth = 0.58f;
        }
        const FVector2D Extent = Measure->Measure(FStringView(Value), Font);
        const float MaxCharH = float(Measure->GetMaxCharacterHeight(Font, 1.f));
        const float BaselineOff = MaxCharH + float(Measure->GetBaseline(Font, 1.f));
        const float DrawX = (Align < 0) ? X : (Align > 0) ? (X - float(Extent.X)) : (X - float(Extent.X) * 0.5f);
        const float DrawY = BaselineY - BaselineOff;
        FSlateDrawElement::MakeText(List, Z + Depth, At(DrawX, DrawY, Extent.X, Extent.Y), Value, Font, ESlateDrawEffect::None, Color);
    }
    void CircleStroke(float Cx,float Cy,float R,C Color,float Width,int Segments=36,int Depth=1) const
    {
        static TMap<int, TArray<FVector2f>> UnitCircleCache;
        TArray<FVector2f>& UnitPts = UnitCircleCache.FindOrAdd(Segments);
        if (UnitPts.Num() != Segments + 1)
        {
            UnitPts.SetNumUninitialized(Segments + 1);
            for (int I = 0; I <= Segments; ++I)
            {
                const float A = (float(I) / float(Segments)) * 2.f * UE_PI;
                UnitPts[I] = FVector2f(FMath::Cos(A), FMath::Sin(A));
            }
        }
        TArray<V> Pts;
        Pts.SetNumUninitialized(Segments + 1);
        for (int I = 0; I <= Segments; ++I)
        {
            Pts[I] = V(Cx + R * UnitPts[I].X, Cy + R * UnitPts[I].Y);
        }
        Path(MoveTemp(Pts), Color, Width, Depth);
    }
    void CircleFill(float Cx,float Cy,float R,C Color,int Depth=1) const
    {
        BoxF(Cx-R,Cy-R,R*2.f,R*2.f,Color,R,Depth);
    }
    void GlassBox(float X,float Y,float W,float H,C Fill,int Radius,C Border=Edge,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        const C ModBorder = ModColor(Border);
        const uint64 Key=(uint64(Radius)<<32)^uint64(ModBorder.ToFColor(true).DWColor());
        static TMap<uint64,TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush=Brushes.FindOrAdd(Key);
        if (!Brush) Brush=MakeUnique<FSlateRoundedBoxBrush>(C::White,float(Radius),ModBorder,1.f);
        FSlateDrawElement::MakeBox(List,Z+Depth,At(X,Y,W,H),Brush.Get(),ESlateDrawEffect::None,ModColor(Fill));
    }
    void Text(float X,float Y,const FString& Value,int Size,C Color,float MaxW,bool Center=false,FName Face="Bold",bool bMonospaced=false) const
    {
        if (Opacity <= 0.002f || Value.IsEmpty()) return;
        Color = ModColor(Color);
        if (!bMonospaced && float(Size) >= TourHudFontConstants::MinPtSize)
        {
            const float EquivEm = float(Size) / TourHudFontConstants::Em1080ToSlatePtScale;
            FHudFontMetricsEntry& Entry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, EquivEm, Face);
            const FVector2D Extent = FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(Value));
            if (Extent.X <= MaxW)
            {
                const float DrawX = X - (Center ? float(Extent.X) * 0.5f : 0.f);
                const float DrawY = Y - float(Extent.Y) * 0.5f;
                const float FontScale = FMath::Max(
                    TourHudFontConstants::MinValidFontScale,
                    Geo.GetAccumulatedLayoutTransform().GetScale());
                const FShapedGlyphSequencePtr ShapedSeq = FHudFontMetricsCache::GetOrBuildHudShapedSequence(
                    *FontCache, Entry, FontScale, Value, /*bHasDigit=*/false, TArrayView<const FHudNonDigitRun>());
                if (ShapedSeq.IsValid() && ShapedSeq->GetGlyphsToRender().Num() > 0 && ShapedSeq->GetMaxTextHeight() > 0)
                {
                    FSlateDrawElement::MakeShapedText(
                        List, Z + 1, At(DrawX, DrawY, Extent.X, Extent.Y),
                        ShapedSeq.ToSharedRef(), ESlateDrawEffect::None, Color, Color);
                    return;
                }
                FSlateDrawElement::MakeText(List, Z + 1, At(DrawX, DrawY, Extent.X, Extent.Y),
                    Value, Entry.Font, ESlateDrawEffect::None, Color);
                return;
            }
        }
        FSlateFontInfo Font=TourLoc::MakeSlateFont(float(Size),Face);
        if (bMonospaced) Font.bForceMonospaced=true;
        FString Shown=Value;
        auto Extent=Measure->Measure(FStringView(Shown),Font);
        if (Extent.X>MaxW)
        {
            Font.Size=FMath::Max(7.f,FMath::FloorToFloat(Size*MaxW/Extent.X));
            Extent=Measure->Measure(FStringView(Shown),Font);
            while (Extent.X>MaxW && Font.Size>7.f)
            {
                Font.Size=FMath::Max(7.f,Font.Size-1.f);
                Extent=Measure->Measure(FStringView(Shown),Font);
            }
            if (Extent.X>MaxW)
            {
                while (Shown.Len()>4 && Measure->Measure(Shown+TEXT("…"),Font).X>MaxW)
                    Shown.LeftChopInline(1,EAllowShrinking::No);
                Shown+=TEXT("…");
                Extent=Measure->Measure(FStringView(Shown),Font);
            }
        }
        FSlateDrawElement::MakeText(List,Z+1,At(X-(Center?Extent.X*.5f:0.f),Y-Extent.Y*.5f,Extent.X,Extent.Y),
            Shown,Font,ESlateDrawEffect::None,Color);
    }
    void Path(TArray<V> Points,C Color,float Width,int Depth=0) const
    {
        if (Opacity <= 0.002f) return;
        const float ShiftY = OffsetYSlate();
        if (FMath::Abs(ShiftY) > 1.e-4f)
        {
            for (V& Pt : Points) Pt.Y += double(ShiftY);
        }
        // FSlateDrawElement::MakeLines interprets Thickness in physical screen pixels
        // rather than SScaleBox layout units; scale by accumulated layout transform so
        // map strokes and vector icons stay crisp and proportional on 4K displays.
        const float Scale=FMath::Max(1.f,Geo.GetAccumulatedLayoutTransform().GetScale());
        FSlateDrawElement::MakeLines(List,Z+Depth,Geo.ToPaintGeometry(),MoveTemp(Points),ESlateDrawEffect::None,ModColor(Color),true,Width*Scale);
    }
    void Arrow(float X,float Y,int Dir,C Color=Paper) const
    {
        Path({{X-4*Dir,Y-7},{X+3*Dir,Y},{X-4*Dir,Y+7}},Color,2);
    }
    void Map(float X,float Y,float W,double Progress=0.,const TArray<double>* Others=nullptr,
             TourTrackRegistry::ETourCircuitId TrackId=TourTrackRegistry::ETourCircuitId::SilverstoneGP,
             double Sector1Frac=double(FTourTelemetry::SplitOne)/FTourTelemetry::Bins,
             const FMenuMapCameraFrustum* CameraFrustum=nullptr) const;
    void HeaderBar(int Selected,bool bInMenu=true) const;
    void LeftNavRail(int SelectedTab,bool bQuitFocused=false) const;
    void TopBrandStrip(bool bInMenu=true) const;
    void Menu(const ATourDriver& Car) const;
    void Settings(const ATourDriver& Car) const;
    void Broadcast(const ATourDriver& Car) const;
    void DrawFinishOverlays(const ATourDriver& Car) const;
    void PauseMenu(const ATourDriver& Car) const;
private:
    void DrawRaceOrder(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawLapTimerAndAlerts(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawMinimap(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawWeatherStrip(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawProximityRadar(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawInstrumentCluster(const ATourDriver& Car,const ATourDriver* View) const;
    void DrawPerfOverlay(const ATourDriver& Car) const;
    void DrawPhysicsDebug(const ATourDriver& Car) const;
    void DrawStartLights(const ATourDriver& Car) const;
};
}
