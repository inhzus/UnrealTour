#pragma once

#include "CoreMinimal.h"
#include "Math/Color.h"
#include "Math/Vector2D.h"
#include "../Menu/TourMenuModel.h"

// Guard against Windows <wingdi.h> RGB(r,g,b) macro pollution in unity builds.
#ifdef RGB
#undef RGB
#endif

namespace TourUI
{
using C = FLinearColor;
using V = FVector2D;

inline C RGB(uint32 Hex, float A = 1.f)
{
    C Out = C::FromSRGBColor(FColor(Hex >> 16, Hex >> 8, Hex));
    Out.A = A;
    return Out;
}

inline C ScaleAlpha(C Color, float Alpha)
{
    Color.A *= FMath::Clamp(Alpha, 0.f, 1.f);
    return Color;
}

// Shared utility tokens used by Menu / Minimap / InputGlyph helpers.
inline const C Paper   = RGB(0xffffff);
inline const C Lime    = RGB(0xdcff39);
inline const C Ink     = RGB(0x10161d);
inline const C Mist    = RGB(0xd1d9e2);
inline const C Glass   = RGB(0x0b121c, .84f);
inline const C Rule    = RGB(0xffffff, .22f);
inline const C Edge    = RGB(0xffffff, .16f);
inline const C Amber   = RGB(0xff9846);
inline const C Ice     = RGB(0x63d2ff);
inline const C Crimson = RGB(0xff4d4f);
inline const C Muted   = RGB(0x64748b);
inline const C Green   = RGB(0x50e5ae);

// Scheme A2 Menu, Garage, Circuit, AI Lineup, Settings & Race Results Design Tokens (1600x900 Safe Frame).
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

// Scoped In-Race HUD & Pause Visual Language (Item 281 / HUD & UI 2.0).
// Strictly zero cyan/teal/neon lime; opaque charcoal surfaces, 0-2 px corners, amber focus.
namespace RaceHud
{
    inline const C Surface        = RGB(0x151517, 1.f);
    inline const C Header         = RGB(0x232326, 1.f);
    inline const C Rule           = RGB(0x414144, 1.f);
    inline const C RowHairline    = RGB(0xffffff, 22.f / 255.f);
    inline const C Socket         = RGB(0x090909, 1.f);
    inline const C Primary        = RGB(0xfaf9f5, 1.f);
    inline const C Secondary      = RGB(0xc1bfb9, 1.f);
    inline const C NeutralBar     = RGB(0x878787, 1.f);
    inline const C Pending        = RGB(0x656568, 1.f);
    inline const C FocusAmber     = RGB(0xffbd43, 1.f);
    inline const C Positive       = RGB(0x91ce73, 1.f);
    inline const C Caution        = RGB(0xffbc87, 1.f);
    inline const C Critical       = RGB(0xff6858, 1.f);
    inline const C PrepareStartBg = RGB(0x30171c, 1.f);
    inline const C PrepareMidBg   = RGB(0x49141c, 1.f);
    inline const C PrepareBg      = RGB(0x49141c, 1.f);
    inline const C BrakeBg        = RGB(0x620f1b, 1.f);
    inline const C BrakeUrgentBg  = RGB(0x6c101d, 1.f);
    inline const C BrakeCell      = RGB(0xd42230, 1.f);
    inline const C MapRibbon      = RGB(0xdeddd7, 1.f);
    inline const C StartRedLens   = RGB(0xe5252a, 1.f);
    inline const C RainBlue       = RGB(0x5aa9e6, 1.f);
    inline const C DampBlue       = RGB(0x93c5fd, 1.f);
    // Wave 1B: FIA Live Circuit Flag Tokens (Item 505 / Item 281 charcoal contrast).
    inline const C FiaYellow      = RGB(0xf5c400, 1.f); // #F5C400 FIA Yellow flag & sector bar
    inline const C FiaBlue        = RGB(0x3b82f6, 1.f); // #3B82F6 FIA Blue flag
    inline const C FiaGreen       = RGB(0x91ce73, 1.f); // #91CE73 FIA Green flag (matches Positive)
    inline const C FiaRed         = RGB(0xe5252a, 1.f); // #E5252A FIA Red stripe on Slippery Surface flag
    // HUD 2.2 Wave 2.2A/2.2B: FIA Fastest Lap purple, unified ShiftBlip, Driving/B1 cohesion & Option A Radar tokens.
    inline const C FastestPurple      = RGB(0xc084fc, 1.f);   // #C084FC FIA overall fastest lap / best sector
    inline const C ShiftBlip          = RGB(0xb8ecff, 1.f);   // #B8ECFF GT3 sequential downshift auto-blip
    inline const C RailTrackBg        = RGB(0x3b3b40, 1.f);   // #3B3B40 EV bidirectional bar & rev track bed
    inline const C GMeterBed          = RGB(0x101012, 1.f);   // #101012 Opaque bed for G-meter, tyre ribs, water-lift & brake disc cues
    inline const C GMeterGrid         = RGB(0x57585f, 1.f);   // #57585F G-meter inner ring & full crosshair
    inline const C GMeterOuter        = RGB(0x797a80, 1.f);   // #797A80 G-meter 2G outer ring
    inline const C GMeterTick         = RGB(0xb9babe, 1.f);   // #B9BABE G-meter 4 cardinal ticks
    inline const C PedalCutBed        = RGB(0x493720, 1.f);   // #493720 ABS/TC hatched cut interval bed
    inline const C PedalCutStripe     = RGB(0xfdba48, 1.f);   // #FDBA48 60-deg diagonal ABS/TC hatch stripe
    inline const C RadarRearApproach  = RGB(0x38bdf8, 1.f);   // #38BDF8 Rear approaching (10..26 m)
    inline const C RadarFlankApproach = RGB(0x7dd3fc, 0.45f); // #7DD3FC @ 45% Flank approaching (10..26 m)
    inline const C RadarRearClosing   = RGB(0xffad2e, 1.f);   // #FFAD2E Rear closing (<=10 m / rapid)
    inline const C RadarFlankClosing  = RGB(0xff9f1c, 1.f);   // #FF9F1C Flank closing blind-spot
    inline const C RadarDanger        = RGB(0xff2430, 1.f);   // #FF2430 Side-by-side / imminent bumper
    inline const C RadarDangerHalo    = RGB(0x280406, 1.f);   // #280406 Dark silhouette halo (danger)
    inline const C RadarClosingHalo   = RGB(0x241404, 1.f);   // #241404 Dark silhouette halo (closing)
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
    return Text.Replace(TEXT(" (Default)"), TEXT("")).Replace(TEXT(" (\u9ED8\u8BA4)"), TEXT(""));
}

inline C TintPaperWithAccent(C Accent, float Weight = 0.20f)
{
    C Out = FMath::Lerp(RaceHud::Primary, Accent, FMath::Clamp(Weight, 0.f, 1.f));
    Out.A = 1.f;
    return Out;
}
}
