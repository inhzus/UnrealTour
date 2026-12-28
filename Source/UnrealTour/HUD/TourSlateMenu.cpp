#include "TourDisplayInternal.h"
#include "TourSlateAIGrid.h"
#include "../Menu/TourBrandAssets.h"
#include "../Menu/TourMenuSafeFrame.h"
#include "../Menu/TourMenuStage.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"

namespace TourUI
{
using namespace TourMenu;

namespace
{
    bool IsCjkWrapChar(TCHAR Ch)
    {
        const uint32 Cp = static_cast<uint32>(Ch);
        return (Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF) ||
               (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF);
    }

    TArray<FString> WrapMenuLines(const FString& Text, const TSharedRef<FSlateFontMeasure>& Measure,
        const FSlateFontInfo& Font, float MaxWidth, int32 MaxLines)
    {
        TArray<FString> Lines;
        if (Text.IsEmpty() || MaxLines <= 0) return Lines;

        TArray<FString> Tokens;
        const int32 Len = Text.Len();
        int32 I = 0;
        while (I < Len)
        {
            const TCHAR Ch = Text[I];
            if (FChar::IsWhitespace(Ch))
            {
                while (I < Len && FChar::IsWhitespace(Text[I])) ++I;
                Tokens.Add(TEXT(" "));
            }
            else if (IsCjkWrapChar(Ch))
            {
                Tokens.Add(Text.Mid(I, 1));
                ++I;
            }
            else
            {
                const int32 Start = I;
                while (I < Len && !FChar::IsWhitespace(Text[I]) && !IsCjkWrapChar(Text[I])) ++I;
                Tokens.Add(Text.Mid(Start, I - Start));
            }
        }

        FString Cur;
        for (const FString& Tok : Tokens)
        {
            if (Cur.IsEmpty() && Tok == TEXT(" ")) continue;
            const FString Cand = Cur + Tok;
            if (!Cur.IsEmpty() && float(Measure->Measure(Cand, Font).X) > MaxWidth)
            {
                Lines.Add(Cur.TrimEnd());
                if (Lines.Num() >= MaxLines) return Lines;
                Cur = (Tok == TEXT(" ")) ? FString() : Tok;
            }
            else
            {
                Cur = Cand;
            }
        }
        const FString Tail = Cur.TrimEnd();
        if (!Tail.IsEmpty() && Lines.Num() < MaxLines)
        {
            Lines.Add(Tail);
        }
        return Lines;
    }

    void DrawRailIcon(const FPanel& P, int32 IconIdx, float Cx, float Cy, C Col, int32 Depth)
    {
        if (IconIdx == 0) // HOME: clean architectural house silhouette
        {
            P.Path({V(Cx - 11.f, Cy + 1.f), V(Cx, Cy - 10.f), V(Cx + 11.f, Cy + 1.f)}, Col, 1.8f, Depth);
            P.Path({V(Cx - 8.f, Cy - 1.f), V(Cx - 8.f, Cy + 10.f), V(Cx + 8.f, Cy + 10.f), V(Cx + 8.f, Cy - 1.f)}, Col, 1.7f, Depth);
        }
        else if (IconIdx == 1) // GARAGE: precision coupe profile + wheels
        {
            P.Path({V(Cx - 12.f, Cy + 4.f), V(Cx - 10.f, Cy - 1.f), V(Cx - 5.f, Cy - 6.f), V(Cx + 4.f, Cy - 6.f), V(Cx + 10.f, Cy - 1.f), V(Cx + 12.f, Cy + 4.f), V(Cx - 12.f, Cy + 4.f)}, Col, 1.7f, Depth);
            P.CircleStroke(Cx - 6.5f, Cy + 6.f, 2.6f, Col, 1.6f, 14, Depth);
            P.CircleStroke(Cx + 6.5f, Cy + 6.f, 2.6f, Col, 1.6f, 14, Depth);
        }
        else if (IconIdx == 2) // CIRCUIT: closed motorsport loop + apex pip
        {
            P.Path({V(Cx - 9.f, Cy + 7.f), V(Cx - 10.f, Cy - 2.f), V(Cx - 4.f, Cy - 8.f), V(Cx + 8.f, Cy - 7.f), V(Cx + 10.f, Cy + 1.f), V(Cx + 2.f, Cy + 3.f), V(Cx + 2.f, Cy + 8.f), V(Cx - 9.f, Cy + 7.f)}, Col, 1.8f, Depth);
        }
        else if (IconIdx == 3) // AI GRID: 3x2 starting grid rows + helmet node
        {
            P.BoxF(Cx - 10.f, Cy - 8.f, 8.f, 3.5f, Col, 1.f, Depth);
            P.BoxF(Cx + 2.f,  Cy - 4.f, 8.f, 3.5f, Col, 1.f, Depth);
            P.BoxF(Cx - 10.f, Cy + 0.f, 8.f, 3.5f, Col, 1.f, Depth);
            P.BoxF(Cx + 2.f,  Cy + 4.f, 8.f, 3.5f, Col, 1.f, Depth);
            P.BoxF(Cx - 10.f, Cy + 8.f, 8.f, 3.5f, Col, 1.f, Depth);
        }
        else if (IconIdx == 4) // SETTINGS: 3 horizontal precision sliders
        {
            for (int32 R = 0; R < 3; ++R)
            {
                const float Ry = Cy - 7.f + float(R) * 7.f;
                P.Path({V(Cx - 10.f, Ry), V(Cx + 10.f, Ry)}, Col, 1.6f, Depth);
                const float Kx = (R == 0) ? (Cx - 4.f) : (R == 1) ? (Cx + 4.f) : (Cx - 1.f);
                P.BoxF(Kx - 2.2f, Ry - 2.8f, 4.4f, 5.6f, Col, 1.f, Depth + 1);
            }
        }
        else // QUIT: door + exit arrow
        {
            P.Path({V(Cx + 2.f, Cy - 9.f), V(Cx - 8.f, Cy - 9.f), V(Cx - 8.f, Cy + 9.f), V(Cx + 2.f, Cy + 9.f)}, Col, 1.7f, Depth);
            P.Path({V(Cx - 2.f, Cy), V(Cx + 10.f, Cy)}, Col, 1.7f, Depth);
            P.Path({V(Cx + 6.f, Cy - 4.f), V(Cx + 10.f, Cy), V(Cx + 6.f, Cy + 4.f)}, Col, 1.7f, Depth);
        }
    }

    void DrawMachinedPaintPlaque(const FPanel& P, float CenterX, float CenterY, const FPaintVariant& Swatch,
        bool bSelected, bool bFocusPaint, int32 BaseDepth)
    {
        const float W = PaintPlaqueW;
        const float H = PaintPlaqueH;
        const float X = CenterX - W * 0.5f;
        const float Y = CenterY - H * 0.5f;

        if (bSelected)
        {
            // Double-layer anti-white-paint selection frame: outer ceramic white + inner obsidian bevel
            P.StrokeBoxF(X - 3.f, Y - 3.f, W + 6.f, H + 6.f, FLinearColor::Transparent, 2.f,
                bFocusPaint ? MenuA2::InkPrimary : ScaleAlpha(MenuA2::InkPrimary, 0.88f), 1.6f, BaseDepth);
            P.BoxF(X - 1.5f, Y - 1.5f, W + 3.f, H + 3.f, MenuA2::Obsidian, 2.f, BaseDepth);
            // Signature top Crimson indicator bar
            P.BoxF(CenterX - 9.f, Y - 8.f, 18.f, 3.f, MenuA2::CrimsonHi, 1.f, BaseDepth + 1);
        }

        // Outer plaque shell (2px corner, obsidian surround)
        const C FrameCol = bSelected ? MenuA2::InkPrimary : RGB(0xffffff, 0.24f);
        P.StrokeBoxF(X, Y, W, H, MenuA2::Obsidian, 2.f, FrameCol, 1.f, BaseDepth + 1);

        // Inner painted plaque surface
        const float IX = X + 2.f, IY = Y + 2.f, IW = W - 4.f, IH = H - 4.f;
        P.BoxF(IX, IY, IW, IH, Swatch.Color, 1.f, BaseDepth + 2);

        if (Swatch.Kind == ELiveryKind::MinimalistStripe)
        {
            // Crisp dual racing center stripes
            const float MidX = IX + IW * 0.5f;
            P.BoxF(MidX - 5.5f, IY, 4.f, IH, Swatch.AccentColor, 0.f, BaseDepth + 3);
            P.BoxF(MidX + 1.5f, IY, 4.f, IH, Swatch.AccentColor, 0.f, BaseDepth + 3);
        }
        else if (Swatch.Kind == ELiveryKind::RaceLivery)
        {
            // Works livery: bold diagonal accent wedge + championship bottom accent rail
            const int32 Steps = 10;
            for (int32 S = 0; S < Steps; ++S)
            {
                const float T = float(S) / float(Steps);
                const float RowH = (IH - 4.f) / float(Steps);
                const float CutX = IX + IW * (0.42f + 0.34f * (1.f - T));
                const float SegW = FMath::Max(0.f, (IX + IW) - CutX);
                if (SegW > 0.5f)
                {
                    P.BoxF(CutX, IY + T * (IH - 4.f), SegW, RowH + 0.5f, Swatch.AccentColor, 0.f, BaseDepth + 3);
                }
            }
            // Championship bottom rail
            P.BoxF(IX, IY + IH - 4.f, IW, 4.f, MenuA2::Crimson, 0.f, BaseDepth + 4);
            P.BoxF(IX, IY + IH - 5.f, IW, 1.f, RGB(0xffffff, 0.25f), 0.f, BaseDepth + 4);
        }
        else if (IsMatteOrSatinPaint(Swatch))
        {
            // Matte / Satin fine diagonal micro-grain sheen cues
            for (float Offset = -IH; Offset < IW; Offset += 7.f)
            {
                const float X0 = FMath::Clamp(IX + Offset, IX, IX + IW);
                const float Y0 = IY + FMath::Max(0.f, -Offset);
                const float X1 = FMath::Clamp(IX + Offset + IH, IX, IX + IW);
                const float Y1 = IY + FMath::Min(IH, IW - Offset);
                if (X1 > X0 + 1.f && Y1 > Y0 + 1.f)
                {
                    P.Path({V(X0, Y0), V(X1, Y1)}, RGB(0xffffff, 0.08f), 1.f, BaseDepth + 3);
                }
            }
            P.StrokeBoxF(IX, IY, IW, IH, FLinearColor::Transparent, 1.f, RGB(0xffffff, 0.14f), 1.f, BaseDepth + 3);
        }
        else
        {
            // Factory gloss clearcoat specular top highlight
            P.GradientBox(IX, IY, IW, IH * 0.42f, {
                FSlateGradientStop(FVector2D(0.0, 0.0), RGB(0xffffff, 0.26f)),
                FSlateGradientStop(FVector2D(0.0, 1.0), RGB(0xffffff, 0.0f))
            }, Orient_Horizontal, 0.f, BaseDepth + 3);
        }
    }

    void DrawMachinedStepper(const FPanel& P, float X, float Y, float W, float H,
        const FString& ValueText, bool bFocused, bool bEnabled, int32 Depth, bool bMonospaced = false)
    {
        const C Bg = bFocused ? MenuA2::Surface2 : MenuA2::Surface;
        const C Border = bFocused ? MenuA2::CrimsonHi : (bEnabled ? MenuA2::Hairline2 : MenuA2::Hairline);
        P.StrokeBoxF(X, Y, W, H, Bg, 2.f, Border, bFocused ? 1.4f : 1.f, Depth);
        const float MidY = Y + H * 0.5f;
        const FPanel Sub{P.Geo, P.List, P.Z + Depth + 1};
        if (bEnabled)
        {
            const C ArrowCol = bFocused ? MenuA2::InkPrimary : MenuA2::InkSub;
            Sub.Arrow(X + 16.f, MidY, -1, ArrowCol);
            Sub.Arrow(X + W - 16.f, MidY, 1, ArrowCol);
        }
        Sub.Text(X + W * 0.5f, MidY, ValueText, 13, bEnabled ? MenuA2::InkPrimary : MenuA2::InkMute, W - 52.f, true, "Bold", bMonospaced);
    }

    void DrawCompactDockStepper(const FPanel& P, const TourMenuSafeFrame::FRect& R,
        const FString& PrefixText, const FString& ValueText, bool bFocused, int32 Depth)
    {
        const C Bg = bFocused ? MenuA2::Surface2 : RGB(0x0d1118, 0.92f);
        const C Border = bFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2;
        P.StrokeBoxF(R.X, R.Y, R.W, R.H, Bg, 2.f, Border, bFocused ? 1.4f : 1.f, Depth);
        if (bFocused)
        {
            P.BoxF(R.X, R.Y, 3.f, R.H, MenuA2::Crimson, 0.f, Depth + 1);
        }
        constexpr float PrefixW = 50.f;
        const float MidY = R.Y + R.H * 0.5f;
        P.BoxF(R.X + PrefixW, R.Y + 6.f, 1.f, R.H - 12.f, MenuA2::Hairline, 0.f, Depth + 1);
        const FPanel Sub{P.Geo, P.List, P.Z + Depth + 1};
        Sub.Text(R.X + PrefixW * 0.5f, MidY, PrefixText, 10, MenuA2::Brass, PrefixW - 8.f, true, "Bold");
        const float ValX = R.X + PrefixW;
        const float ValW = R.W - PrefixW;
        const C ArrowCol = bFocused ? MenuA2::InkPrimary : MenuA2::InkSub;
        Sub.Arrow(ValX + 14.f, MidY, -1, ArrowCol);
        Sub.Arrow(R.Right() - 14.f, MidY, 1, ArrowCol);
        Sub.Text(ValX + ValW * 0.5f, MidY, ValueText, 12, MenuA2::InkPrimary, ValW - 44.f, true, "Bold", false);
    }

    void DrawCrimsonCta(const FPanel& P, float X, float Y, float W, float H,
        ETourGlyph Glyph, const TCHAR* Label, bool bFocused, int32 Depth)
    {
        if (bFocused)
        {
            P.StrokeBoxF(X - 2.f, Y - 2.f, W + 4.f, H + 4.f, FLinearColor::Transparent, 2.f, MenuA2::InkPrimary, 1.5f, Depth);
        }
        P.GradientBox(X, Y, W, H, {
            FSlateGradientStop(FVector2D(0.0, 0.0), bFocused ? RGB(0xe23c48, 1.f) : MenuA2::CrimsonHi),
            FSlateGradientStop(FVector2D(0.0, 1.0), MenuA2::Crimson)
        }, Orient_Horizontal, 2.f, Depth + 1);
        P.StrokeBoxF(X, Y, W, H, FLinearColor::Transparent, 2.f, RGB(0xffffff, 0.16f), 1.f, Depth + 2);
        // 1px crisp top metallic highlight
        P.BoxF(X + 1.f, Y + 1.f, W - 2.f, 1.f, RGB(0xffffff, 0.30f), 0.f, Depth + 2);

        const TourInput::FPromptItem Item{Glyph, ETourGlyph::Count, Label, false};
        TourInput::DrawPromptStripSlate(
            P, MakeArrayView(&Item, 1),
            X + 14.f, Y + H * 0.5f, W - 28.f,
            RGB(0xffffff, 1.f), H >= 64.f ? 17.f : 14.5f, H >= 64.f ? 0.96f : 0.86f,
            0.f, true, true, Depth + 3);
    }

    int32 CountTotalLiveries()
    {
        int32 Total = 0;
        for (const FVehicleEntry& V : Vehicles()) Total += V.Paints.Num();
        return Total;
    }
}

FString GridRoleTag(ERaceMode Mode,int32 AiCount)
{
    if (Mode==ERaceMode::Spectate)
    {
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7EAF AI  \u00B7  %d \u8F86\u8F66"),AiCount)
            : FString::Printf(TEXT("AI ONLY  \u00B7  %d CARS"),AiCount);
    }
    if (Mode==ERaceMode::Race || AiCount>0)
    {
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u73A9\u5BB6 + %d \u8F86 AI"),AiCount)
            : FString::Printf(TEXT("YOU + %d AI"),AiCount);
    }
    return TourLoc::Pick(TEXT("SOLO  \u00B7  1 CAR"),TEXT("\u5355\u4EBA  \u00B7  1 \u8F86\u8F66"));
}

void FPanel::LeftNavRail(int SelectedTab, bool bQuitFocused) const
{
    // Slim 6.8u (109 px) matte obsidian vertical navigation rail with 5 top-level entries + separated bottom Quit.
    BoxF(0.f, 0.f, MenuA2::RailW, 900.f, MenuA2::RailBg, 0.f, 12);
    BoxF(MenuA2::RailW - 1.f, 0.f, 1.f, 900.f, MenuA2::Hairline, 0.f, 13);

    const TCHAR* Labels[MenuA2::TopTabCount] = {
        TourLoc::Pick(TEXT("HOME"),     TEXT("\u4E3B\u9875")),
        TourLoc::Pick(TEXT("GARAGE"),   TEXT("\u8F66\u5E93")),
        TourLoc::Pick(TEXT("CIRCUIT"),  TEXT("\u8D5B\u9053")),
        TourLoc::Pick(TEXT("AI GRID"),  TEXT("\u9635\u5BB9")),
        TourLoc::Pick(TEXT("SETTINGS"), TEXT("\u8BBE\u7F6E"))
    };

    const FPanel RailText{Geo, List, Z + 14};
    for (int32 I = 0; I < MenuA2::TopTabCount; ++I)
    {
        const FArea R = LeftRailTabArea(I);
        const bool bActive = (I == SelectedTab);
        if (bActive)
        {
            BoxF(R.X, R.Y, R.W - 1.f, R.H, RGB(0xffffff, 0.068f), 0.f, 13);
            BoxF(R.X, R.Y, 4.f, R.H, MenuA2::Crimson, 0.f, 14);
        }
        const C Col = bActive ? MenuA2::InkPrimary : MenuA2::InkSub;
        DrawRailIcon(*this, I, R.X + R.W * 0.5f, R.Y + 28.f, Col, 14);
        RailText.Text(R.X + R.W * 0.5f, R.Y + 57.f, Labels[I], 12, Col, R.W - 10.f, true, bActive ? "Bold" : "Regular");
    }

    // Bottom separated System section (Quit trigger)
    BoxF(14.f, 804.f, MenuA2::RailW - 28.f, 1.f, MenuA2::Hairline, 0.f, 13);
    const FArea QR = LeftRailQuitArea();
    if (bQuitFocused)
    {
        BoxF(QR.X, QR.Y, QR.W - 1.f, QR.H, ScaleAlpha(MenuA2::Crimson, 0.16f), 0.f, 13);
        BoxF(QR.X, QR.Y, 4.f, QR.H, MenuA2::Crimson, 0.f, 14);
    }
    const C QCol = bQuitFocused ? MenuA2::QuitHover : MenuA2::InkMute;
    DrawRailIcon(*this, 5, QR.X + QR.W * 0.5f, QR.Y + 24.f, QCol, 14);
    RailText.Text(QR.X + QR.W * 0.5f, QR.Y + 51.f, TourLoc::Pick(TEXT("QUIT"), TEXT("\u9000\u51FA")), 11, QCol, QR.W - 10.f, true, "Bold");
}

void FPanel::TopBrandStrip(bool bInMenu) const
{
    const float BrandX = bInMenu ? TourBrand::HeaderLockupX : 60.f;
    const float BrandY = TourBrand::HeaderLockupY;
    const float BrandW = TourBrand::HeaderLockupW;
    const float BrandH = TourBrand::HeaderLockupH;

    if (const FSlateBrush* LockupBrush = TourBrand::GetLockupDarkBrush())
    {
        FSlateDrawElement::MakeBox(
            List, Z + 14,
            At(BrandX, BrandY, BrandW, BrandH),
            LockupBrush, ESlateDrawEffect::None, FLinearColor::White);
    }
    else
    {
        const FPanel BrandFallback{Geo, List, Z + 14};
        for (int I = 0; I < 3; ++I) Path({{BrandX + 4. + I * 11., BrandY + 32.}, {BrandX + 14. + I * 11., BrandY + 10.}}, MenuA2::Crimson, 6.f, 14);
        BrandFallback.Text(BrandX + 48.f, BrandY + 21.f, TEXT("UNREALTOUR"), 16, MenuA2::InkPrimary, 160.f, false, "Bold");
    }

    if (!bInMenu)
    {
        const FPanel MidHdr{Geo, List, Z + 14};
        MidHdr.Text(800.f, 44.f,
            TourLoc::Pick(TEXT("IN-SESSION  \u00B7  SETTINGS"), TEXT("\u8D5B\u4E8B\u4E2D  \u00B7  \u8BBE\u7F6E")),
            14, MenuA2::InkPrimary, 360.f, true, "Bold");
        BoxF(726.f, 62.f, 148.f, 2.f, MenuA2::Crimson, 0.f, 14);
    }

    // Top-right local driver badge (muted emerald #4EA87A pip, 2px corner, matte translucent backing)
    const float PillW = 198.f;
    const float PillH = 32.f;
    const float PillX = (bInMenu ? MenuA2::ContentRightX : 1540.f) - PillW;
    const float PillY = 28.f;
    StrokeBoxF(PillX, PillY, PillW, PillH, RGB(0x0a0d13, 0.80f), 2.f, MenuA2::Hairline, 1.f, 13);
    CircleFill(PillX + 16.f, PillY + PillH * 0.5f, 4.f, MenuA2::OnlineEmerald, 14);
    const FPanel PillTxt{Geo, List, Z + 14};
    PillTxt.Text(PillX + 29.f, PillY + PillH * 0.5f,
        TourLoc::Pick(TEXT("LOCAL DRIVER  /  01"), TEXT("\u672C\u5730\u8F66\u624B  /  01")),
        11, MenuA2::InkSub, PillW - 38.f, false, "Bold");
}

void FPanel::HeaderBar(int Selected, bool bInMenu) const
{
    if (bInMenu)
    {
        LeftNavRail(Selected, false);
    }
    TopBrandStrip(bInMenu);
}

void FPanel::Menu(const ATourDriver& Car) const
{
    const auto& M = Car.Menu;
    const auto& Vehicle = GetVehicle(M);
    const auto& TrackEntry = GetTrack(M);
    const bool Home = Car.MenuPage == EPage::Home;
    const bool Garage = Car.MenuPage == EPage::Vehicle;
    const bool Track = Car.MenuPage == EPage::Track;
    const auto Focus = EFocus(M.Focus);
    const bool bZh = TourLoc::IsChinese();
    const ETourInputDevice InputDev = TourInput::GetActiveDevice();
    const bool bPad = (InputDev == ETourInputDevice::Gamepad);

    // Top-level Tab 3: AI Lineup & 6-Axis Personality Radar workspace.
    if (Car.IsAILineupOpen())
    {
        TourAIGrid::DrawOverlay(*this, Car);
        if (Car.IsMenuStartTransitionPending())
        {
            BoxF(0.f, 0.f, 1600.f, 900.f, RGB(0x05070b, 0.84f), 0.f, 38);
            StrokeBoxF(530.f, 378.f, 540.f, 144.f, MenuA2::ModalBg, 2.f, MenuA2::Hairline2, 1.f, 39);
            BoxF(530.f, 378.f, 540.f, 3.f, MenuA2::Crimson, 0.f, 40);
            const FPanel Banner{Geo, List, Z + 40};
            Banner.Text(800.f, 434.f, TourLoc::Pick(TEXT("PREPARING GRID..."), TEXT("\u6B63\u5728\u51C6\u5907\u53D1\u8F66\u683C...")), 26, MenuA2::InkPrimary, 480.f, true, "Bold");
            Banner.Text(800.f, 478.f, FString::Printf(TEXT("%s  \u00B7  %s"), *LocalizedTrackName(TrackEntry).ToUpper(), *GridRoleTag(M.RaceMode, EffectiveAICount(M))), 13, MenuA2::InkSub, 480.f, true, "Regular");
        }
        return;
    }

    // 1. Smooth Multi-Stop Directional Gradient Edge Scrims (ZERO SBackgroundBlur! Local-pixel stops!).
    auto SoftScrimX = [&](float X, float Y, float W, float H, float A0, float A1, float A2, float A3)
    {
        GradientBox(X, Y, W, H, {
            FSlateGradientStop(FVector2D(0.0,       0.0), RGB(0x080b10, A0)),
            FSlateGradientStop(FVector2D(W * 0.35,  0.0), RGB(0x080b10, A1)),
            FSlateGradientStop(FVector2D(W * 0.70,  0.0), RGB(0x080b10, A2)),
            FSlateGradientStop(FVector2D(W,         0.0), RGB(0x080b10, A3))
        }, Orient_Vertical, 0.f, 0);
    };
    auto SoftScrimY = [&](float X, float Y, float W, float H, float A0, float A1, float A2, float A3)
    {
        GradientBox(X, Y, W, H, {
            FSlateGradientStop(FVector2D(0.0, 0.0),       RGB(0x080b10, A0)),
            FSlateGradientStop(FVector2D(0.0, H * 0.35),  RGB(0x080b10, A1)),
            FSlateGradientStop(FVector2D(0.0, H * 0.70),  RGB(0x080b10, A2)),
            FSlateGradientStop(FVector2D(0.0, H),         RGB(0x080b10, A3))
        }, Orient_Horizontal, 0.f, 0);
    };

    if (Home)
    {
        // Soft left scrim under unboxed title & paint bar
        SoftScrimX(MenuA2::RailW, 0.f, 440.f, 900.f, 0.60f, 0.28f, 0.08f, 0.0f);
        // Smooth right scrim behind clean session column (feathers gently from X=960 -> 1160 -> 1600)
        SoftScrimX(960.f, 0.f, 640.f, 900.f, 0.0f, 0.56f, 0.90f, 0.96f);
        // Smooth top scrim so champagne brass eyebrow & brand lockup pop over bright showroom glass
        SoftScrimY(MenuA2::RailW, 0.f, 1491.f, 250.f, 0.78f, 0.52f, 0.18f, 0.0f);
        // Smooth bottom scrim under paint plaque bar & footer
        SoftScrimY(MenuA2::RailW, 660.f, 1491.f, 240.f, 0.0f, 0.34f, 0.78f, 0.94f);
    }
    else if (Garage)
    {
        // Open Garage stage: NO right dark wall! Only gentle top & bottom dock scrims.
        SoftScrimY(MenuA2::RailW, 0.f, 1491.f, 250.f, 0.78f, 0.52f, 0.18f, 0.0f);
        SoftScrimY(MenuA2::RailW, 590.f, 1491.f, 310.f, 0.0f, 0.30f, 0.78f, 0.95f);
    }
    else
    {
        // Circuit live showcase: smooth top & bottom scrims ONLY; center & right stay completely open!
        SoftScrimY(MenuA2::RailW, 0.f, 1491.f, 235.f, 0.80f, 0.50f, 0.16f, 0.0f);
        SoftScrimY(MenuA2::RailW, 660.f, 1491.f, 240.f, 0.0f, 0.34f, 0.78f, 0.92f);
    }

    // 2. Left Slim Vertical Rail (5 top-level tabs) + Top Unboxed Brand/Driver Strip.
    const int32 ActiveRailTab = Home ? 0 : (Garage ? 1 : 2);
    LeftNavRail(ActiveRailTab, Home && Focus == EFocus::Quit);
    TopBrandStrip(true);

    const double TrackSec1Frac = TourTrackRegistry::ById(TrackEntry.CircuitId).SectorFractions[0];
    const FString TrackNameText = LocalizedTrackName(TrackEntry);
    const FString TrackCountryText = LocalizedTrackCountry(TrackEntry);
    const FString TrackDirText = LocalizedTrackDirection(TrackEntry);
    const FString TrackSummaryText = LocalizedTrackSummary(TrackEntry);
    const bool bNoAi = EffectiveAICount(M) == 0;
    const bool bFiniteLaps = UsesFiniteLaps(M.RaceMode);

    // =========================================================================
    // 3. HOME & GARAGE SHARED UNBOXED VEHICLE HERO + MACHINED PAINT PLAQUE BAR
    // =========================================================================
    if (Home || Garage)
    {
        const FPanel HeroP{Geo, List, Z + 5};
        const int32 VehIdx = WrapIndex(M.Vehicle, Vehicles().Num());
        const FString Eyebrow = FString::Printf(TEXT("%02d / %02d  \u00B7  %s  \u00B7  %s"),
            VehIdx + 1, Vehicles().Num(), *Vehicle.Brand, *LocalizedVehicleBannerTag(Vehicle));
        HeroP.Text(MenuA2::ContentLeftX + 1.f, 115.f, Eyebrow, 12, RGB(0x04060a, 0.85f), 520.f, false, "Bold", true);
        HeroP.Text(MenuA2::ContentLeftX, 114.f, Eyebrow, 12, MenuA2::Brass, 520.f, false, "Bold", true);

        // Upright geometric display title (NO BoldItalic!)
        const FSlateFontInfo TitleFont = TourLoc::MakeSlateFont(42.f, FName(TEXT("Bold")));
        const float TitleW = FMath::Min(560.f, float(Measure->Measure(Vehicle.HeroTitle, TitleFont).X));
        HeroP.Text(MenuA2::ContentLeftX, 156.f, Vehicle.HeroTitle, 42, MenuA2::InkPrimary, 560.f, false, "Bold");
        if (Focus == EFocus::Vehicle)
        {
            BoxF(MenuA2::ContentLeftX, 184.f, TitleW, 2.5f, MenuA2::Crimson, 0.f, 5);
        }

        // Sleek < > vehicle switch buttons immediately right of hero title
        if (Vehicles().Num() > 1)
        {
            const float SwX = MenuA2::ContentLeftX + FMath::Clamp(TitleW + 20.f, 220.f, 520.f);
            const C SwBorder = (Focus == EFocus::Vehicle) ? MenuA2::CrimsonHi : MenuA2::Hairline2;
            const C SwInk = (Focus == EFocus::Vehicle) ? MenuA2::InkPrimary : MenuA2::InkSub;
            StrokeBoxF(SwX, 140.f, 34.f, 34.f, MenuA2::SurfaceAlpha, 2.f, SwBorder, 1.f, 5);
            StrokeBoxF(SwX + 40.f, 140.f, 34.f, 34.f, MenuA2::SurfaceAlpha, 2.f, SwBorder, 1.f, 5);
            HeroP.Arrow(SwX + 17.f, 157.f, -1, SwInk);
            HeroP.Arrow(SwX + 57.f, 157.f, 1, SwInk);
        }

        // Tabular KPI strip (kW / PS | N·m | km/h | 0–100)
        const int32 PeakPs = FMath::RoundToInt(Vehicle.PeakPowerKw * 1.35962);
        const FString KpiStr = FString::Printf(TEXT("%.0f kW  (%d PS)   |   %.0f N\u00B7m   |   %.0f km/h   |   %.2f s  0\u2013100"),
            Vehicle.PeakPowerKw, PeakPs, Vehicle.TorqueNm, Vehicle.TopSpeedKph, Vehicle.ZeroTo100S);
        HeroP.Text(MenuA2::ContentLeftX, 204.f, KpiStr, 14, MenuA2::InkSub, 680.f, false, "Bold", true);

        // Active Paint Readout + Flat Machined Paint Plaques (Home bottom-left OR Garage upper dock tier)
        const int32 NumPaints = Vehicle.Paints.Num();
        const FPaintVariant& ActivePaint = GetPaint(M);
        const FString ActivePaintZh = LocalizedPaintName(ActivePaint);
        const FString ActiveCategoryTag = LocalizedPaintCategoryTag(ActivePaint);
        const float PlaqueCenterY = Garage ? 698.f : 796.f;
        const float LabelRowY = PlaqueCenterY - 36.f;

        // Paint category tag badge (2px corner)
        const bool bWorks = (ActivePaint.Kind == ELiveryKind::RaceLivery);
        const C TagFill = bWorks ? ScaleAlpha(MenuA2::Crimson, 0.30f) : ScaleAlpha(MenuA2::Brass, 0.14f);
        const C TagBorder = bWorks ? ScaleAlpha(MenuA2::Crimson, 0.62f) : ScaleAlpha(MenuA2::Brass, 0.38f);
        const C TagInk = bWorks ? MenuA2::InkPrimary : MenuA2::Brass;
        const float TagW = bZh ? 84.f : 78.f;
        StrokeBoxF(MenuA2::ContentLeftX, LabelRowY - 11.f, TagW, 22.f, TagFill, 2.f, TagBorder, 1.f, 6);
        const FPanel PaintTxt{Geo, List, Z + 7};
        PaintTxt.Text(MenuA2::ContentLeftX + TagW * 0.5f, LabelRowY, ActiveCategoryTag, 10, TagInk, TagW - 8.f, true, "Bold");

        // Paint name + original English name (if zh-CN) + index + 34-look library count on Garage
        FString PaintLine = ActivePaintZh;
        if (bZh && !ActivePaint.Name.IsEmpty() && !ActivePaintZh.Equals(ActivePaint.Name, ESearchCase::IgnoreCase))
        {
            PaintLine += FString::Printf(TEXT("  %s"), *ActivePaint.Name);
        }
        PaintLine += FString::Printf(TEXT("   |   %d / %d"), WrapIndex(M.Paint, NumPaints) + 1, NumPaints);
        if (Garage)
        {
            PaintLine += bZh
                ? FString::Printf(TEXT("   \u00B7   \u5168\u5E93 %d \u6B3E\u6D82\u88C5"), CountTotalLiveries())
                : FString::Printf(TEXT("   \u00B7   %d LOOKS TOTAL"), CountTotalLiveries());
        }
        PaintTxt.Text(MenuA2::ContentLeftX + TagW + 12.f, LabelRowY, PaintLine, 14,
            Focus == EFocus::Paint ? MenuA2::InkPrimary : MenuA2::InkPrimary, Garage ? 960.f : 760.f, false, "Bold", true);

        for (int32 I = 0; I < NumPaints; ++I)
        {
            const FVector2D Ctr = ComputePaintSwatchCenter(Garage, I);
            DrawMachinedPaintPlaque(*this, float(Ctr.X), float(Ctr.Y), Vehicle.Paints[I], I == M.Paint, Focus == EFocus::Paint, 6);
        }
    }

    // =========================================================================
    // 4. HOME RIGHT SESSION COLUMN (X = 1158..1555)
    // =========================================================================
    if (Home)
    {
        constexpr float ColX = TourMenuSafeFrame::HomeColX;
        constexpr float ColW = TourMenuSafeFrame::HomeColW;
        const FPanel ColP{Geo, List, Z + 6};

        // 4A. Compact Active Circuit Preview Block (Y = 102..294)
        const bool bTrackFocus = (Focus == EFocus::Track || Focus == EFocus::Variation);
        if (bTrackFocus)
        {
            StrokeBoxF(ColX - 8.f, 98.f, ColW + 16.f, 200.f, RGB(0xffffff, 0.035f), 2.f, ScaleAlpha(MenuA2::Crimson, 0.72f), 1.2f, 4);
        }
        ColP.Text(ColX, 110.f, TourLoc::Pick(TEXT("ACTIVE CIRCUIT"), TEXT("\u5F53\u524D\u8D5B\u9053")), 11, MenuA2::Brass, 220.f, false, "Bold");
        ColP.Text(ColX + ColW - 110.f, 110.f, TourLoc::Pick(TEXT("Change  \u203A"), TEXT("\u66F4\u6362\u8D5B\u9053  \u203A")), 11, MenuA2::InkSub, 110.f, false, "Bold");

        ColP.Text(ColX, 140.f, TrackNameText, 22, MenuA2::InkPrimary, Tracks().Num() > 1 ? 305.f : 390.f, false, "Bold");
        if (Tracks().Num() > 1)
        {
            const C TrArrCol = (Focus == EFocus::Track) ? MenuA2::InkPrimary : MenuA2::InkSub;
            StrokeBoxF(ColX + ColW - 74.f, 124.f, 34.f, 32.f, MenuA2::Surface, 2.f, Focus == EFocus::Track ? MenuA2::CrimsonHi : MenuA2::Hairline2, 1.f, 5);
            StrokeBoxF(ColX + ColW - 34.f, 124.f, 34.f, 32.f, MenuA2::Surface, 2.f, Focus == EFocus::Track ? MenuA2::CrimsonHi : MenuA2::Hairline2, 1.f, 5);
            ColP.Arrow(ColX + ColW - 57.f, 140.f, -1, TrArrCol);
            ColP.Arrow(ColX + ColW - 17.f, 140.f, 1, TrArrCol);
        }

        const FString CircSpec = bZh
            ? FString::Printf(TEXT("%s  \u00B7  %.3f km  \u00B7  %d \u5F2F  \u00B7  %.1f m \u843D\u5DEE"),
                *TrackCountryText, TrackEntry.FiaLengthM * 0.001, TrackEntry.CornerCount, TrackEntry.ElevationGainM)
            : FString::Printf(TEXT("%s  \u00B7  %.3f km  \u00B7  %d Turns  \u00B7  %.1f m Elev"),
                *TrackCountryText, TrackEntry.FiaLengthM * 0.001, TrackEntry.CornerCount, TrackEntry.ElevationGainM);
        ColP.Text(ColX, 168.f, CircSpec, 12, MenuA2::InkSub, ColW, false, "Regular", true);

        // 2D Circuit Silhouette (centered Y = 238, sized 150 px, clipped cleanly inside Y = 176..293) + S1/S2/S3 Legend
        {
            constexpr float InvK = 1.f / TourHudLayout::DesignToSlate;
            const float ClipY = 176.f;
            const float ClipH = TourMenuSafeFrame::HomeCircuitPreview.Bottom() - 1.f - ClipY;
            FScopedClip HomeMapClip(ColP, ColX * InvK, ClipY * InvK, (ColW - 64.f) * InvK, ClipH * InvK);
            ColP.Map(ColX + 132.f, 238.f, 150.f, 0., nullptr, TrackEntry.CircuitId, TrackSec1Frac);
        }
        struct FLeg { float Y; const TCHAR* T; C Col; };
        const FLeg Legs[3] = {
            {218.f, TEXT("S1"), MenuA2::Sector1},
            {238.f, TEXT("S2"), MenuA2::Sector2},
            {258.f, TEXT("S3"), MenuA2::Sector3}
        };
        for (const FLeg& L : Legs)
        {
            BoxF(ColX + ColW - 58.f, L.Y - 2.f, 16.f, 4.f, L.Col, 1.f, 6);
            ColP.Text(ColX + ColW - 34.f, L.Y, L.T, 10, MenuA2::InkSub, 34.f, false, "Bold");
        }
        BoxF(ColX, TourMenuSafeFrame::HomeCircuitPreview.Bottom(), ColW, 1.f, MenuA2::Hairline, 0.f, 5);

        // 4B. Session Mode 3-Segment Switch (Y = 308..352)
        const auto& ModeBar = TourMenuSafeFrame::HomeRaceModeBar;
        StrokeBoxF(ModeBar.X, ModeBar.Y, ModeBar.W, ModeBar.H, MenuA2::Surface, 2.f,
            Focus == EFocus::RaceMode ? MenuA2::CrimsonHi : MenuA2::Hairline, Focus == EFocus::RaceMode ? 1.4f : 1.f, 5);
        const TCHAR* ModeLabels[3] = {
            TourLoc::Pick(TEXT("Race"),       TEXT("\u6B63\u8D5B")),
            TourLoc::Pick(TEXT("Qualifying"), TEXT("\u6392\u4F4D\u8D5B")),
            TourLoc::Pick(TEXT("Spectate"),   TEXT("\u89C2\u6218"))
        };
        const float SegW = (ModeBar.W - 12.f) / 3.f;
        for (int32 I = 0; I < 3; ++I)
        {
            const float SX = ModeBar.X + 4.f + float(I) * (SegW + 2.f);
            const bool bOn = (I == int32(M.RaceMode));
            if (bOn)
            {
                BoxF(SX, ModeBar.Y + 4.f, SegW, ModeBar.H - 8.f, MenuA2::SurfaceActive, 1.f, 6);
                BoxF(SX, ModeBar.Bottom() - 7.f, SegW, 3.f, MenuA2::Crimson, 0.f, 7);
            }
            ColP.Text(SX + SegW * 0.5f, ModeBar.Y + ModeBar.H * 0.5f, ModeLabels[I], 13, bOn ? MenuA2::InkPrimary : MenuA2::InkSub, SegW - 8.f, true, "Bold");
        }

        // 4C. Compact 7-Row Session Parameter Stack (RowH = 44, StepW = 204, StepH = 32)
        constexpr float RowH = TourMenuSafeFrame::HomeRowH;
        constexpr float StepW = TourMenuSafeFrame::HomeStepperW;
        constexpr float StepH = TourMenuSafeFrame::HomeStepperH;
        constexpr float StepX = TourMenuSafeFrame::HomeStepperX;
        constexpr float StepOffY = TourMenuSafeFrame::HomeStepperOffsetY;

        // Row 1: Race Laps (Y = 364..408)
        {
            const float RY = TourMenuSafeFrame::HomeRowLaps.Y;
            if (Focus == EFocus::LapCount && bFiniteLaps)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f, TourLoc::Pick(TEXT("Race Laps"), TEXT("\u6BD4\u8D5B\u5708\u6570")),
                13, bFiniteLaps ? MenuA2::InkSub : MenuA2::InkMute, 180.f, false, "Regular");
            if (bFiniteLaps)
            {
                const FString LapsVal = bZh
                    ? FString::Printf(TEXT("%d \u5708"), EffectiveLapCount(M))
                    : FString::Printf(TEXT("%d Laps"), EffectiveLapCount(M));
                DrawMachinedStepper(*this, StepX, RY + StepOffY, StepW, StepH, LapsVal, Focus == EFocus::LapCount, true, 5, true);
            }
            else
            {
                StrokeBoxF(StepX, RY + StepOffY, StepW, StepH, RGB(0xffffff, 0.04f), 2.f, MenuA2::Hairline, 1.f, 5);
                ColP.Text(StepX + StepW * 0.5f, RY + RowH * 0.5f,
                    TourLoc::Pick(TEXT("Unlimited \u00B7 Hotlap"), TEXT("\u65E0\u9650\u5708 \u00B7 \u81EA\u7531\u5237\u5708")),
                    12, MenuA2::InkMute, StepW - 12.f, true, "Regular");
            }
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Row 2: AI Opponents (Y = 408..452)
        {
            const float RY = TourMenuSafeFrame::HomeRowAICount.Y;
            if (Focus == EFocus::AICount)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f,
                M.RaceMode == ERaceMode::Spectate
                    ? TourLoc::Pick(TEXT("AI Cars"), TEXT("AI \u8F66\u8F86\u6570"))
                    : TourLoc::Pick(TEXT("AI Opponents"), TEXT("AI \u8F66\u624B\u6570")),
                13, MenuA2::InkSub, 180.f, false, "Regular");
            const FString AiVal = bZh
                ? FString::Printf(TEXT("%d \u540D"), EffectiveAICount(M))
                : FString::Printf(TEXT("%d AI"), EffectiveAICount(M));
            DrawMachinedStepper(*this, StepX, RY + StepOffY, StepW, StepH, AiVal, Focus == EFocus::AICount, true, 5, true);
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Row 3: AI Difficulty (Y = 452..496)
        {
            const float RY = TourMenuSafeFrame::HomeRowDifficulty.Y;
            if (Focus == EFocus::Difficulty && !bNoAi)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f, TourLoc::Pick(TEXT("AI Difficulty"), TEXT("AI \u7ADE\u6280\u5F3A\u5EA6")),
                13, bNoAi ? MenuA2::InkMute : MenuA2::InkSub, 180.f, false, "Regular");
            const FString DiffVal = bNoAi ? FString(TEXT("\u2014"))
                : CleanValue(TourSettings::ValueText(Car.Settings, TourSettings::ESettingId::AiDifficulty));
            DrawMachinedStepper(*this, StepX, RY + StepOffY, StepW, StepH, DiffVal, Focus == EFocus::Difficulty && !bNoAi, !bNoAi, 5, false);
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Row 4: Integrated AI Lineup & Driver DNA Link Row (Y = 496..540 — matches TourMenuSafeFrame::AiTriggerChip)
        {
            const float RY = TourMenuSafeFrame::HomeRowAILineup.Y;
            if (Focus == EFocus::AILineup)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f,
                TourLoc::Pick(TEXT("AI Lineup & DNA"), TEXT("AI \u9635\u5BB9\u4E0E\u9A7E\u9A76\u6027\u683C")),
                13, bNoAi ? MenuA2::InkMute : MenuA2::InkSub, 224.f, false, "Regular");
            const FString LineupSum = Car.Menu.bUseCustomAILineup
                ? FormatAILineupSummary(M)
                : (Car.Settings.HasCustomAiPersonalities()
                    ? FString(TourLoc::Pick(TEXT("DNA TUNED"), TEXT("\u6027\u683C\u5DF2\u8C03\u6574")))
                    : FormatAILineupSummary(M));
            ColP.Text(ColX + ColW - 154.f, RY + RowH * 0.5f, FString::Printf(TEXT("%s  \u203A"), *LineupSum),
                13, bNoAi ? MenuA2::InkMute : MenuA2::Brass, 154.f, false, "Bold");
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Row 5: Time of Day (Y = 540..584)
        {
            const float RY = TourMenuSafeFrame::HomeRowTimeOfDay.Y;
            if (Focus == EFocus::TimeOfDay)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f, TimeOfDayRowLabel(), 13, MenuA2::InkSub, 180.f, false, "Regular");
            DrawMachinedStepper(*this, StepX, RY + StepOffY, StepW, StepH, TimeOfDayDisplayLabel(M), Focus == EFocus::TimeOfDay, true, 5, false);
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Row 6: Weather (Y = 584..628)
        {
            const float RY = TourMenuSafeFrame::HomeRowWeather.Y;
            if (Focus == EFocus::Weather)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f, WeatherRowLabel(), 13, MenuA2::InkSub, 180.f, false, "Regular");
            DrawMachinedStepper(*this, StepX, RY + StepOffY, StepW, StepH, WeatherLabel(M.Weather), Focus == EFocus::Weather, true, 5, false);
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Row 7: Tire Compound (Y = 628..672)
        {
            const float RY = TourMenuSafeFrame::HomeRowTireCompound.Y;
            if (Focus == EFocus::TireCompound)
            {
                BoxF(ColX - 6.f, RY, ColW + 12.f, RowH, RGB(0xffffff, 0.045f), 2.f, 4);
                BoxF(ColX - 6.f, RY, 3.f, RowH, MenuA2::Crimson, 0.f, 5);
            }
            ColP.Text(ColX, RY + RowH * 0.5f, TireCompoundRowLabel(), 13, MenuA2::InkSub, 180.f, false, "Regular");
            DrawMachinedStepper(*this, StepX, RY + StepOffY, StepW, StepH, TireCompoundDisplayLabel(M), Focus == EFocus::TireCompound, true, 5, false);
            BoxF(ColX, RY + RowH - 1.f, ColW, 1.f, MenuA2::Hairline, 0.f, 5);
        }

        // Compact Grid Composition + Atmosphere summary line (Y = 688..710)
        // with non-blocking warm amber tire/weather mismatch hint when applicable.
        const FString GridCaption = bZh
            ? FString::Printf(TEXT("\u53D1\u8F66\u683C\uFF1A%s\uFF08\u5171 %d \u8F66\uFF09 \u00B7 %s"),
                *GridRoleTag(M.RaceMode, EffectiveAICount(M)), TotalGridCars(M), *AtmosphereSummaryTag(M))
            : FString::Printf(TEXT("GRID: %s (%d CARS) \u00B7 %s"),
                *GridRoleTag(M.RaceMode, EffectiveAICount(M)), TotalGridCars(M), *AtmosphereSummaryTag(M));
        const float SummaryY = TourMenuSafeFrame::HomeSummaryLine.Y + TourMenuSafeFrame::HomeSummaryLine.H * 0.5f;
        const FString MismatchHint = TireCompoundMismatchHint(M);
        if (MismatchHint.IsEmpty())
        {
            ColP.Text(ColX, SummaryY, GridCaption, 11, MenuA2::InkMute, ColW, false, "Regular", false);
        }
        else
        {
            const FString HintSuffix = FString::Printf(TEXT(" \u00B7 %s"), *MismatchHint);
            const FSlateFontInfo BaseFont = TourLoc::MakeSlateFont(11.f, FName(TEXT("Regular")));
            const FSlateFontInfo HintFont = TourLoc::MakeSlateFont(11.f, FName(TEXT("Bold")));
            const float HintW = FMath::Min(136.f, float(Measure->Measure(HintSuffix, HintFont).X) + 4.f);
            const float BaseMaxW = FMath::Max(160.f, ColW - HintW - 2.f);
            const float BaseActualW = FMath::Min(BaseMaxW, float(Measure->Measure(GridCaption, BaseFont).X));
            ColP.Text(ColX, SummaryY, GridCaption, 11, MenuA2::InkMute, BaseMaxW, false, "Regular", false);
            ColP.Text(ColX + BaseActualW + 2.f, SummaryY, HintSuffix, 11, MenuA2::WarnAmber,
                FMath::Max(40.f, ColW - BaseActualW - 2.f), false, "Bold", false);
        }

        // 4D. Anodized Motorsport Crimson Launch CTA (Y = 746..820)
        const TCHAR* LaunchLbl = M.RaceMode == ERaceMode::Spectate
            ? TourLoc::Pick(TEXT("SPECTATE RACE"), TEXT("\u8FDB\u5165\u89C2\u6218"))
            : M.RaceMode == ERaceMode::Race
                ? TourLoc::Pick(TEXT("START RACE"), TEXT("\u5F00\u59CB\u6BD4\u8D5B"))
                : TourLoc::Pick(TEXT("START QUALIFYING"), TEXT("\u5F00\u59CB\u6392\u4F4D\u8D5B"));
        DrawCrimsonCta(*this, TourMenuSafeFrame::HomeStartCta.X, TourMenuSafeFrame::HomeStartCta.Y,
            TourMenuSafeFrame::HomeStartCta.W, TourMenuSafeFrame::HomeStartCta.H,
            bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter, LaunchLbl, Focus == EFocus::Start, 6);
    }

    // =========================================================================
    // 5. GARAGE TWO-TIER DOCK + NON-BLOCKING [TAB] TECHNICAL DATA DRAWER
    // =========================================================================
    if (Garage)
    {
        // Top-right orbit cue + [TAB] Technical Data toggle (hidden while Tech Data drawer is open)
        if (!Car.bMenuDetails)
        {
            StrokeBoxF(1148.f, 110.f, 184.f, 38.f, RGB(0x0c1017, 0.84f), 2.f, MenuA2::Hairline, 1.f, 6);
            const TourInput::FPromptItem OrbitItem{
                bPad ? ETourGlyph::PadRS : ETourGlyph::MouseDrag,
                ETourGlyph::Count,
                bPad ? TourLoc::Pick(TEXT("Orbit"), TEXT("\u65CB\u8F6C\u89C6\u89D2")) : TourLoc::Pick(TEXT("Drag Orbit"), TEXT("\u62D6\u52A8\u65CB\u8F6C")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&OrbitItem, 1), 1154.f, 129.f, 172.f, MenuA2::InkSub, 11.5f, 0.80f, 0.f, true, false, 7);

            StrokeBoxF(1344.f, 110.f, 211.f, 38.f, MenuA2::SurfaceAlpha, 2.f, MenuA2::Hairline2, 1.f, 6);
            const TourInput::FPromptItem TechItem{
                bPad ? ETourGlyph::PadX : ETourGlyph::KeyTab,
                ETourGlyph::Count,
                TourLoc::Pick(TEXT("Technical Data"), TEXT("\u6280\u672F\u6570\u636E")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&TechItem, 1), 1350.f, 129.f, 199.f, MenuA2::InkPrimary, 11.5f, 0.82f, 0.f, true, false, 7);
        }

        // Upper dock right: Anodized Crimson Confirm Vehicle CTA (aligned with paint plaques)
        DrawCrimsonCta(*this, 1315.f, 660.f, 240.f, 54.f,
            bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter,
            TourLoc::Pick(TEXT("CONFIRM CAR"), TEXT("\u786E\u8BA4\u9009\u8F66")),
            Focus == EFocus::Start, 6);

        // Lower dock: 6-Car Horizontal Plaque Rail (X = 147..1555, Y = 738..824)
        const int32 NumVeh = Vehicles().Num();
        const FPanel RailTxt{Geo, List, Z + 7};
        for (int32 I = 0; I < NumVeh; ++I)
        {
            const FGarageCardRect Card = ComputeGarageCardLayout(NumVeh, M.Vehicle, I);
            if (!Card.bVisible) continue;
            const bool bOn = (I == M.Vehicle);
            const FVehicleEntry& CV = Vehicles()[I];
            const C Fill = bOn ? RGB(0x1c2330, 0.96f) : RGB(0x0f131b, 0.90f);
            const C Border = bOn ? (Focus == EFocus::Vehicle ? MenuA2::CrimsonHi : RGB(0xffffff, 0.28f)) : MenuA2::Hairline;
            StrokeBoxF(Card.X, Card.Y, Card.W, Card.H, Fill, 2.f, Border, bOn ? 1.3f : 1.f, 6);
            if (bOn)
            {
                BoxF(Card.X, Card.Y + Card.H - 3.5f, Card.W, 3.5f, MenuA2::Crimson, 0.f, 7);
            }
            const float PadX = 13.f;
            const float InnerW = Card.W - PadX * 2.f;
            RailTxt.Text(Card.X + PadX, Card.Y + 20.f,
                FString::Printf(TEXT("%02d  %s"), I + 1, *CV.Brand), 10, MenuA2::Brass, InnerW - 44.f, false, "Bold", true);
            RailTxt.Text(Card.X + Card.W - PadX - 40.f, Card.Y + 20.f,
                CV.bCombustion ? TEXT("GT3") : TEXT("EV"), 10, MenuA2::InkMute, 40.f, false, "Bold");
            RailTxt.Text(Card.X + PadX, Card.Y + 46.f, CV.HeroTitle, 15, bOn ? MenuA2::InkPrimary : MenuA2::InkSub, InnerW, false, "Bold");
            RailTxt.Text(Card.X + PadX, Card.Y + 69.f,
                FString::Printf(TEXT("%.0f kW  \u00B7  %.0f kg"), CV.PeakPowerKw, CV.MassKg),
                11, MenuA2::InkMute, InnerW, false, "Regular", true);
        }

        // Non-blocking right-hand [TAB] Technical Data drawer (X = 1060..1555, Y = 106..642)
        if (Car.bMenuDetails)
        {
            constexpr float DX = 1060.f, DY = 106.f, DW = 495.f, DH = 536.f;
            StrokeBoxF(DX, DY, DW, DH, MenuA2::DrawerBg, 2.f, MenuA2::Hairline2, 1.f, 15);
            BoxF(DX, DY, 3.f, DH, MenuA2::Crimson, 0.f, 16);
            const FPanel DP{Geo, List, Z + 16};
            DP.Text(DX + 24.f, DY + 28.f, TourLoc::Pick(TEXT("TECHNICAL SPECIFICATION"), TEXT("\u8F66\u8F86\u6280\u672F\u6863\u6848")), 11, MenuA2::Brass, DW - 48.f, false, "Bold");
            DP.Text(DX + 24.f, DY + 58.f, Vehicle.HeroTitle, 24, MenuA2::InkPrimary, DW - 48.f, false, "Bold");
            DP.Text(DX + 24.f, DY + 84.f, FString::Printf(TEXT("%s  \u00B7  %s"), *Vehicle.Brand, *LocalizedVehicleDrivetrain(Vehicle)), 12, MenuA2::InkSub, DW - 48.f, false, "Regular");
            BoxF(DX + 24.f, DY + 104.f, DW - 48.f, 1.f, MenuA2::Hairline, 0.f, 16);

            const int32 PeakPs = FMath::RoundToInt(Vehicle.PeakPowerKw * 1.35962);
            struct FSpecCell { const TCHAR* Key; FString Val; };
            const FSpecCell Cells[10] = {
                {TourLoc::Pick(TEXT("Peak Power"), TEXT("\u5CF0\u503C\u529F\u7387")), FString::Printf(TEXT("%.0f kW / %d PS"), Vehicle.PeakPowerKw, PeakPs)},
                {TourLoc::Pick(TEXT("Peak Torque"), TEXT("\u5CF0\u503C\u626D\u77E9")), FString::Printf(TEXT("%.0f N\u00B7m"), Vehicle.TorqueNm)},
                {TourLoc::Pick(TEXT("Weight / BoP"), TEXT("\u6574\u5907 / BoP \u8F66\u91CD")), FString::Printf(TEXT("%.0f kg"), Vehicle.MassKg)},
                {TourLoc::Pick(TEXT("0\u2013100 km/h"), TEXT("0\u2013100 km/h")), FString::Printf(TEXT("%.2f s"), Vehicle.ZeroTo100S)},
                {TourLoc::Pick(TEXT("Top Speed"), TEXT("\u6781\u901F")), FString::Printf(TEXT("%.0f km/h"), Vehicle.TopSpeedKph)},
                {TourLoc::Pick(TEXT("Wheelbase"), TEXT("\u8F74\u8DDD")), FString::Printf(TEXT("%.3f m"), Vehicle.WheelbaseM)},
                {TourLoc::Pick(TEXT("Dimensions"), TEXT("\u957F \u00D7 \u5BBD \u00D7 \u9AD8")), FString::Printf(TEXT("%.2f \u00D7 %.2f \u00D7 %.2f m"), Vehicle.LengthM, Vehicle.WidthM, Vehicle.HeightM)},
                {TourLoc::Pick(TEXT("Powertrain"), TEXT("\u52A8\u529B\u5F62\u5F0F")), Vehicle.bCombustion ? FString(TEXT("FIA GT3 ICE")) : FString::Printf(TEXT("Tri-Motor %.0f kWh"), Vehicle.BatteryKwh)},
                {TourLoc::Pick(TEXT("Class"), TEXT("\u7EC4\u522B")), Vehicle.Category},
                {TourLoc::Pick(TEXT("Physics Model"), TEXT("\u7269\u7406\u6A21\u578B")), Vehicle.PhysicsModel}
            };

            const float ColW2 = (DW - 68.f) * 0.5f;
            for (int32 CIdx = 0; CIdx < 10; ++CIdx)
            {
                const int32 Row = CIdx / 2;
                const int32 Col = CIdx % 2;
                const float CX = DX + 24.f + float(Col) * (ColW2 + 20.f);
                const float CY = DY + 124.f + float(Row) * 58.f;
                DP.Text(CX, CY, Cells[CIdx].Key, 10, MenuA2::InkMute, ColW2, false, "Regular");
                DP.Text(CX, CY + 20.f, Cells[CIdx].Val, 13, MenuA2::InkPrimary, ColW2, false, "Bold", true);
            }

            // Credit / Attribution footer inside drawer
            BoxF(DX + 24.f, DY + 422.f, DW - 48.f, 1.f, MenuA2::Hairline, 0.f, 16);
            DP.Text(DX + 24.f, DY + 440.f, TourLoc::Pick(TEXT("MODEL & FINISH NOTES"), TEXT("\u6A21\u578B\u4E0E\u5DE5\u827A\u8BF4\u660E")), 10, MenuA2::Brass, DW - 48.f, false, "Bold");
            const FSlateFontInfo NoteFont = TourLoc::MakeSlateFont(11.f, FName(TEXT("Regular")));
            const TArray<FString> NoteLines = WrapMenuLines(Vehicle.CreditLine, Measure, NoteFont, DW - 48.f, 2);
            for (int32 L = 0; L < NoteLines.Num(); ++L)
            {
                DP.Text(DX + 24.f, DY + 462.f + float(L) * 18.f, NoteLines[L], 11, MenuA2::InkSub, DW - 48.f, false, "Regular");
            }

            // Drawer Close button
            StrokeBoxF(DX + DW - 154.f, DY + DH - 44.f, 130.f, 32.f, MenuA2::Surface2, 2.f, MenuA2::Hairline2, 1.f, 16);
            const TourInput::FPromptItem CloseItem{
                bPad ? ETourGlyph::PadX : ETourGlyph::KeyTab,
                ETourGlyph::Count,
                TourLoc::Pick(TEXT("Close"), TEXT("\u6536\u8D77")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&CloseItem, 1), DX + DW - 148.f, DY + DH - 28.f, 118.f, MenuA2::InkPrimary, 11.f, 0.78f, 0.f, true, false, 17);
        }
    }

    // =========================================================================
    // 6. CIRCUIT UNOBSTRUCTED MULTI-ANGLE LIVE SHOWCASE
    // =========================================================================
    if (Track)
    {
        const FPanel TrackP{Geo, List, Z + 6};
        const int32 TrackIdx = WrapIndex(M.Track, Tracks().Num());
        const FString CircEyebrow = FString::Printf(TEXT("%s  \u00B7  %02d / %02d"),
            TourLoc::Pick(TEXT("LIVE CIRCUIT SHOWCASE"), TEXT("\u5B9E\u666F\u8D5B\u9053\u5DE1\u89C8")),
            TrackIdx + 1, Tracks().Num());
        TrackP.Text(MenuA2::ContentLeftX + 1.f, 113.f, CircEyebrow, 11, RGB(0x04060a, 0.85f), 480.f, false, "Bold", true);
        TrackP.Text(MenuA2::ContentLeftX, 112.f, CircEyebrow, 11, MenuA2::Brass, 480.f, false, "Bold", true);

        // Scalable N-Track Tab Bar strictly bounded inside HeroTitleCard (X = 147..720, Y = 124..162).
        // Renders concise LocalizedTrackTabName() (ShortName / ShortNameZh) so zero 7pt shrinking or "..." occurs.
        const int32 NumTracks = Tracks().Num();
        TourMenuSafeFrame::FRect PrevArrowRect, NextArrowRect;
        if (TourMenuSafeFrame::ComputeCircuitTabArrowRects(NumTracks, PrevArrowRect, NextArrowRect))
        {
            const C ArrowBorder = (Focus == EFocus::Track) ? MenuA2::CrimsonHi : MenuA2::Hairline2;
            const C ArrowInk = (Focus == EFocus::Track) ? MenuA2::InkPrimary : MenuA2::InkSub;
            StrokeBoxF(PrevArrowRect.X, PrevArrowRect.Y, PrevArrowRect.W, PrevArrowRect.H, RGB(0x0e121a, 0.90f), 2.f, ArrowBorder, 1.f, 6);
            StrokeBoxF(NextArrowRect.X, NextArrowRect.Y, NextArrowRect.W, NextArrowRect.H, RGB(0x0e121a, 0.90f), 2.f, ArrowBorder, 1.f, 6);
            TrackP.Arrow(PrevArrowRect.X + PrevArrowRect.W * 0.5f, PrevArrowRect.Y + PrevArrowRect.H * 0.5f, -1, ArrowInk);
            TrackP.Arrow(NextArrowRect.X + NextArrowRect.W * 0.5f, NextArrowRect.Y + NextArrowRect.H * 0.5f, +1, ArrowInk);
        }
        for (int32 I = 0; I < NumTracks; ++I)
        {
            const TourMenuSafeFrame::FCircuitTabRect TabR = TourMenuSafeFrame::ComputeCircuitTabRect(NumTracks, TrackIdx, I);
            if (!TabR.bVisible) continue;
            const FTrackEntry& TE = Tracks()[I];
            const FString TName = LocalizedTrackTabName(TE);
            const bool bActive = (I == TrackIdx);
            const C Fill = bActive ? RGB(0x202837, 0.96f) : RGB(0x0e121a, 0.90f);
            const C Border = bActive ? (Focus == EFocus::Track ? MenuA2::CrimsonHi : RGB(0xffffff, 0.30f)) : MenuA2::Hairline2;
            StrokeBoxF(TabR.X, TabR.Y, TabR.W, TabR.H, Fill, 2.f, Border, bActive ? 1.3f : 1.f, 6);
            if (bActive)
            {
                BoxF(TabR.X, TabR.Bottom() - 3.f, TabR.W, 3.f, MenuA2::Crimson, 0.f, 7);
            }
            TrackP.Text(TabR.CenterX(), TabR.CenterY(), TName, 12, bActive ? MenuA2::InkPrimary : MenuA2::InkSub, TabR.W - 12.f, true, "Bold");
        }

        // Single-line unboxed circuit telemetry metadata
        const FString CircMeta = bZh
            ? FString::Printf(TEXT("%s  \u00B7  %.3f km  \u00B7  %d \u5F2F  \u00B7  %.1f m \u843D\u5DEE  \u00B7  %s"),
                *TrackCountryText, TrackEntry.FiaLengthM * 0.001, TrackEntry.CornerCount, TrackEntry.ElevationGainM, *TrackDirText)
            : FString::Printf(TEXT("%s  \u00B7  %.3f km  \u00B7  %d Turns  \u00B7  %.1f m Elev  \u00B7  %s"),
                *TrackCountryText, TrackEntry.FiaLengthM * 0.001, TrackEntry.CornerCount, TrackEntry.ElevationGainM, *TrackEntry.Direction);
        TrackP.Text(MenuA2::ContentLeftX + 1.f, 179.f, CircMeta, 12, RGB(0x04060a, 0.85f), 573.f, false, "Bold", true);
        TrackP.Text(MenuA2::ContentLeftX, 178.f, CircMeta, 12, MenuA2::InkPrimary, 573.f, false, "Bold", true);

        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(TrackEntry.CircuitId);

        // Live camera pose query using live viewport aspect ratio (used for both altitude caption and 2D frustum wedge!)
        float LiveAspect = 16.f / 9.f;
        if (const UWorld* World = Car.GetWorld())
        {
            if (const UGameViewportClient* VP = World->GetGameViewport())
            {
                FVector2D VPSize = FVector2D::ZeroVector;
                VP->GetViewportSize(VPSize);
                if (VPSize.X > 1.0 && VPSize.Y > 1.0)
                {
                    LiveAspect = FMath::Clamp(float(VPSize.X / VPSize.Y), 0.5f, 4.0f);
                }
            }
        }
        FVector CamLoc = FVector::ZeroVector;
        FRotator CamRot = FRotator::ZeroRotator;
        float CamFov = 48.f;
        bool bHasLiveCam = false;
        if (Car.MenuStage)
        {
            Car.MenuStage->GetCircuitCameraView(LiveAspect, CamLoc, CamRot, CamFov);
            bHasLiveCam = true;
        }

        // Top-right 2D Circuit Diagram Card — AUTOMATICALLY COLLAPSED on TopDown (Overview) view & when Guide is open!
        if (MenuA2::ShouldShowCircuitDiagram(M.MapView, Car.bMenuDetails))
        {
            const float MX = TourMenuSafeFrame::RightDiagramCard.X;
            const float MY = TourMenuSafeFrame::RightDiagramCard.Y;
            const float MW = TourMenuSafeFrame::RightDiagramCard.W;
            const float MH = TourMenuSafeFrame::RightDiagramCard.H;
            StrokeBoxF(MX, MY, MW, MH, RGB(0x0c1017, 0.88f), 2.f, MenuA2::Hairline2, 1.f, 6);
            const FPanel MapP{Geo, List, Z + 7};
            MapP.Text(MX + 14.f, MY + 18.f, TourLoc::Pick(TEXT("CIRCUIT MAP"), TEXT("\u8D5B\u9053\u4FEF\u89C6\u56FE")), 11, MenuA2::InkPrimary, 140.f, false, "Bold");
            MapP.Text(MX + MW - 104.f, MY + 18.f, TrackDirText, 10, MenuA2::Brass, 90.f, false, "Bold");

            FMenuMapCameraFrustum Frustum;
            if (bHasLiveCam)
            {
                const FVector LookDir = CamRot.Vector();
                const double GroundZCm = 0.5 * (Survey->MinZCm + Survey->MaxZCm);
                const double TGround = (LookDir.Z < -0.05) ? FMath::Clamp((GroundZCm - CamLoc.Z) / LookDir.Z, 15000.0, 120000.0) : 45000.0;
                const FVector TargetWorld = CamLoc + LookDir * TGround;
                Frustum.EyeWorldXY = FVector2D(CamLoc.X, CamLoc.Y);
                Frustum.TargetWorldXY = FVector2D(TargetWorld.X, TargetWorld.Y);
                Frustum.FovDeg = CamFov;
                Frustum.bValid = true;
            }
            {
                constexpr float InvK = 1.f / TourHudLayout::DesignToSlate;
                FScopedClip CardClip(MapP, (MX + 2.f) * InvK, (MY + 28.f) * InvK, (MW - 4.f) * InvK, (MH - 60.f) * InvK);
                MapP.Map(MX + MW * 0.5f, MY + 110.f, 206.f, 0., nullptr, TrackEntry.CircuitId, TrackSec1Frac, Frustum.bValid ? &Frustum : nullptr);
            }

            // Compact bottom legend inside 2D map card
            BoxF(MX + 12.f, MY + MH - 32.f, MW - 24.f, 1.f, MenuA2::Hairline, 0.f, 7);
            const float LY = MY + MH - 16.f;
            BoxF(MX + 14.f, LY - 2.f, 10.f, 4.f, MenuA2::Sector1, 1.f, 7); MapP.Text(MX + 28.f, LY, TEXT("S1"), 9, MenuA2::InkSub, 22.f, false, "Bold");
            BoxF(MX + 58.f, LY - 2.f, 10.f, 4.f, MenuA2::Sector2, 1.f, 7); MapP.Text(MX + 72.f, LY, TEXT("S2"), 9, MenuA2::InkSub, 22.f, false, "Bold");
            BoxF(MX + 102.f, LY - 2.f, 10.f, 4.f, MenuA2::Sector3, 1.f, 7); MapP.Text(MX + 116.f, LY, TEXT("S3"), 9, MenuA2::InkSub, 22.f, false, "Bold");
            CircleFill(MX + 162.f, LY, 3.5f, MenuA2::CrimsonHi, 7);
            MapP.Text(MX + 171.f, LY, TourLoc::Pick(TEXT("CAM POV"), TEXT("\u5B9E\u65F6\u673A\u4F4D")), 9, MenuA2::InkPrimary, 92.f, false, "Bold");
        }

        // Bottom-left Live Camera Landmark + Altitude Caption (Y = 748) & 3-View Switcher Bar (Y = 774..820)
        {
            const int32 AltM = bHasLiveCam ? FMath::Max(10, FMath::RoundToInt((CamLoc.Z - Survey->MinZCm) * 0.01)) : 80;
            const FString CamCapText = bZh
                ? FString::Printf(TEXT("%s   \u00B7   %s   \u00B7   \u6D77\u62D4 %d m"),
                    *MapViewShortLabel(M.MapView), *MapViewLocationCaption(M.MapView, &TrackEntry), AltM)
                : FString::Printf(TEXT("%s   \u00B7   %s   \u00B7   ALT %d m"),
                    *MapViewShortLabel(M.MapView), *MapViewLocationCaption(M.MapView, &TrackEntry), AltM);
            CircleFill(MenuA2::ContentLeftX + 5.f, 748.f, 4.f, MenuA2::CrimsonHi, 7);
            TrackP.Text(MenuA2::ContentLeftX + 18.f, 748.f, CamCapText, 13, MenuA2::InkPrimary, 740.f, false, "Bold", true);

            // [V / Y] keycap chip + 3 view tabs
            const bool bViewFocused = (Focus == EFocus::MapView);
            StrokeBoxF(MenuA2::ContentLeftX, 774.f, 46.f, 46.f, RGB(0x0d1118, 0.92f), 2.f,
                bViewFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, 1.f, 6);
            TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadY : ETourGlyph::KeyV,
                MenuA2::ContentLeftX + 23.f, 797.f, 0.88f, false, bViewFocused, 7);

            const TCHAR* SubTags[3] = { TEXT("Orbit"), TEXT("Top-Down"), TEXT("Trackside") };
            for (int32 I = 0; I < int32(EMapView::Count); ++I)
            {
                const float VX = MenuA2::ContentLeftX + 54.f + float(I) * 164.f;
                const bool bActive = (I == int32(M.MapView));
                const C Fill = bActive ? RGB(0x212938, 0.96f) : RGB(0x0d1118, 0.92f);
                const C Border = bActive ? (bViewFocused ? MenuA2::CrimsonHi : RGB(0xffffff, 0.32f)) : MenuA2::Hairline2;
                StrokeBoxF(VX, 774.f, 158.f, 46.f, Fill, 2.f, Border, bActive ? 1.3f : 1.f, 6);
                if (bActive)
                {
                    BoxF(VX, 816.5f, 158.f, 3.5f, MenuA2::Crimson, 0.f, 7);
                }
                const FString ViewLabel = bZh
                    ? FString::Printf(TEXT("%s  %s"), *MapViewShortLabel(EMapView(I)), SubTags[I])
                    : MapViewShortLabel(EMapView(I));
                TrackP.Text(VX + 79.f, 797.f, ViewLabel, 13, bActive ? MenuA2::InkPrimary : MenuA2::InkSub, 144.f, true, "Bold");
            }
        }

        // Bottom-right Compact Atmosphere Steppers (Y = 732..766, 100% inside BottomSessionDock!)
        DrawCompactDockStepper(*this, TourMenuSafeFrame::CircuitTimeOfDayStepper,
            TimeOfDayCompactPrefix(), TimeOfDayDisplayLabel(M), Focus == EFocus::TimeOfDay, 6);
        DrawCompactDockStepper(*this, TourMenuSafeFrame::CircuitWeatherStepper,
            WeatherCompactPrefix(), WeatherLabel(M.Weather), Focus == EFocus::Weather, 6);

        // Bottom-right Compact Session Summary + [TAB] Circuit Guide Toggle + Confirm CTA (Y = 774..820)
        {
            const float CtaW = 200.f;
            const float CtaX = MenuA2::ContentRightX - CtaW;
            const float GuideW = 166.f;
            const float GuideX = CtaX - GuideW - 10.f;
            const float SumW = 228.f;
            const float SumX = GuideX - SumW - 10.f;

            // Compact read-only session summary pill
            StrokeBoxF(SumX, 774.f, SumW, 46.f, RGB(0x0d1118, 0.92f), 2.f, MenuA2::Hairline2, 1.f, 6);
            const FString SessSummary = bFiniteLaps
                ? (bZh ? FString::Printf(TEXT("%s \u00B7 %d \u5708 \u00B7 %d AI"), *RaceModeLabel(M.RaceMode), EffectiveLapCount(M), EffectiveAICount(M))
                       : FString::Printf(TEXT("%s \u00B7 %d Laps \u00B7 %d AI"), *RaceModeLabel(M.RaceMode), EffectiveLapCount(M), EffectiveAICount(M)))
                : (bZh ? FString::Printf(TEXT("%s \u00B7 \u65E0\u9650\u5708 \u00B7 %d AI"), *RaceModeLabel(M.RaceMode), EffectiveAICount(M))
                       : FString::Printf(TEXT("%s \u00B7 Free \u00B7 %d AI"), *RaceModeLabel(M.RaceMode), EffectiveAICount(M)));
            TrackP.Text(SumX + SumW * 0.5f, 797.f, SessSummary, 12, MenuA2::InkSub, SumW - 16.f, true, "Bold", true);

            // [TAB] Circuit Guide button
            StrokeBoxF(GuideX, 774.f, GuideW, 46.f, Car.bMenuDetails ? MenuA2::SurfaceActive : RGB(0x0d1118, 0.92f), 2.f,
                Car.bMenuDetails ? MenuA2::CrimsonHi : MenuA2::Hairline2, Car.bMenuDetails ? 1.4f : 1.f, 6);
            const TourInput::FPromptItem GuideItem{
                bPad ? ETourGlyph::PadX : ETourGlyph::KeyTab,
                ETourGlyph::Count,
                TourLoc::Pick(TEXT("Guide"), TEXT("\u8D5B\u9053\u6307\u5357")),
                Car.bMenuDetails
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&GuideItem, 1), GuideX + 10.f, 797.f, GuideW - 20.f,
                MenuA2::InkPrimary, 12.f, 0.82f, 0.f, true, false, 7);

            // Anodized Crimson Confirm Circuit CTA
            DrawCrimsonCta(*this, CtaX, 774.f, CtaW, 46.f,
                bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter,
                TourLoc::Pick(TEXT("CONFIRM"), TEXT("\u786E\u8BA4\u8D5B\u9053")),
                Focus == EFocus::Start, 6);
        }

        // Non-blocking right-hand [TAB] 6-Corner Circuit Guide Drawer (Y = 104..722, 10 px gap above dock steppers!)
        if (Car.bMenuDetails)
        {
            constexpr float GX = TourMenuSafeFrame::CircuitGuideDrawer.X;
            constexpr float GY = TourMenuSafeFrame::CircuitGuideDrawer.Y;
            constexpr float GW = TourMenuSafeFrame::CircuitGuideDrawer.W;
            constexpr float GH = TourMenuSafeFrame::CircuitGuideDrawer.H;
            StrokeBoxF(GX, GY, GW, GH, MenuA2::DrawerBg, 2.f, MenuA2::Hairline2, 1.f, 15);
            BoxF(GX, GY, 3.f, GH, MenuA2::Crimson, 0.f, 16);
            const FPanel GP{Geo, List, Z + 16};
            GP.Text(GX + 24.f, GY + 24.f, TourLoc::Pick(TEXT("CIRCUIT GUIDE  \u00B7  KEY CORNERS"), TEXT("\u8D5B\u9053\u6307\u5357  \u00B7  \u5173\u952E\u5F2F\u89D2\u653B\u7565")), 11, MenuA2::Brass, GW - 48.f, false, "Bold");
            GP.Text(GX + 24.f, GY + 52.f, TrackNameText, 22, MenuA2::InkPrimary, GW - 48.f, false, "Bold");
            const FString GuideStats = bZh
                ? FString::Printf(TEXT("%.3f km  \u00B7  %d \u5F2F  \u00B7  %.1f m \u843D\u5DEE  \u00B7  %.1f\u2013%.1f m \u5BBD  \u00B7  %s"),
                    TrackEntry.FiaLengthM * 0.001, TrackEntry.CornerCount, TrackEntry.ElevationGainM, TrackEntry.MinWidthM, TrackEntry.MaxWidthM, *TrackDirText)
                : FString::Printf(TEXT("%.3f km  \u00B7  %d turns  \u00B7  %.1f m elev  \u00B7  %.1f\u2013%.1f m wide  \u00B7  %s"),
                    TrackEntry.FiaLengthM * 0.001, TrackEntry.CornerCount, TrackEntry.ElevationGainM, TrackEntry.MinWidthM, TrackEntry.MaxWidthM, *TrackEntry.Direction);
            GP.Text(GX + 24.f, GY + 78.f, GuideStats, 11, MenuA2::Brass, GW - 48.f, false, "Bold", true);

            // Multi-line wrapped track character summary
            const FSlateFontInfo SumFont = TourLoc::MakeSlateFont(11.5f, FName(TEXT("Regular")));
            const TArray<FString> SumLines = WrapMenuLines(TrackSummaryText, Measure, SumFont, GW - 48.f, 2);
            float CurY = GY + 98.f;
            for (const FString& Line : SumLines)
            {
                GP.Text(GX + 24.f, CurY, Line, 11, MenuA2::InkSub, GW - 48.f, false, "Regular");
                CurY += 17.f;
            }
            BoxF(GX + 24.f, CurY + 4.f, GW - 48.f, 1.f, MenuA2::Hairline, 0.f, 16);
            CurY += 14.f;

            // All 6 corner highlights with multi-line wrapped notes (zero ellipsis clipping!)
            const FSlateFontInfo CornerNoteFont = TourLoc::MakeSlateFont(11.f, FName(TEXT("Regular")));
            const int32 MaxRows = FMath::Min(TrackEntry.Highlights.Num(), 6);
            const float RowAvail = (GY + GH - 46.f - CurY) / float(FMath::Max(1, MaxRows));
            for (int32 I = 0; I < MaxRows; ++I)
            {
                const float RY = CurY + float(I) * RowAvail;
                const FCornerHighlight& Hl = TrackEntry.Highlights[I];
                GP.Text(GX + 24.f, RY + 11.f, Hl.Code, 11, MenuA2::Brass, 68.f, false, "Bold", true);
                GP.Text(GX + 98.f, RY + 11.f, Hl.Name, 12, MenuA2::InkPrimary, GW - 122.f, false, "Bold");
                const TArray<FString> NoteLines = WrapMenuLines(LocalizedCornerNote(TrackEntry, I), Measure, CornerNoteFont, GW - 122.f, 2);
                for (int32 L = 0; L < NoteLines.Num(); ++L)
                {
                    GP.Text(GX + 98.f, RY + 29.f + float(L) * 15.f, NoteLines[L], 11, MenuA2::InkSub, GW - 122.f, false, "Regular");
                }
                if (I + 1 < MaxRows)
                {
                    BoxF(GX + 24.f, RY + RowAvail - 4.f, GW - 48.f, 1.f, RGB(0xffffff, 0.06f), 0.f, 16);
                }
            }

            // Drawer Close button
            StrokeBoxF(GX + GW - 154.f, GY + GH - 42.f, 130.f, 30.f, MenuA2::Surface2, 2.f, MenuA2::Hairline2, 1.f, 16);
            const TourInput::FPromptItem CloseGuide{
                bPad ? ETourGlyph::PadX : ETourGlyph::KeyTab,
                ETourGlyph::Count,
                TourLoc::Pick(TEXT("Close"), TEXT("\u6536\u8D77")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&CloseGuide, 1), GX + GW - 148.f, GY + GH - 27.f, 118.f, MenuA2::InkPrimary, 11.f, 0.78f, 0.f, true, false, 17);
        }
    }

    // =========================================================================
    // 7. BOTTOM SINGLE-DEVICE INPUT FOOTER (X = 147..1555, Y = 866)
    // =========================================================================
    {
        const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildMenuFooterItems(ActiveRailTab, Tracks().Num() > 1, InputDev);
        TourInput::DrawPromptStripSlate(*this, FooterItems, MenuA2::ContentLeftX, 868.f, 1160.f, MenuA2::InkSub, 11.5f, 0.84f, 22.f, false, false, 10);

        const TourInput::FPromptItem ExitItem{
            bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc,
            ETourGlyph::Count,
            Home ? TourLoc::Pick(TEXT("Quit"), TEXT("\u9000\u51FA")) : TourLoc::Pick(TEXT("Back"), TEXT("\u8FD4\u56DE")),
            Home && Focus == EFocus::Quit
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(&ExitItem, 1), 1405.f, 868.f, 150.f,
            (Home && Focus == EFocus::Quit) ? MenuA2::QuitHover : MenuA2::InkSub, 11.5f, 0.84f, 0.f, true, false, 10);
    }

    // =========================================================================
    // 8. TRANSIENT STATUS TOAST (e.g. Qualifying -> Race auto-upgrade toast)
    // =========================================================================
    if (HasStatus(M) && !Car.bMenuQuitConfirm)
    {
        const float ToastY = 690.f;
        StrokeBoxF(540.f, ToastY, 520.f, 34.f, MenuA2::DrawerBg, 2.f, MenuA2::Brass, 1.f, 18);
        BoxF(540.f, ToastY, 3.f, 34.f, MenuA2::Brass, 0.f, 19);
        const FPanel ToastP{Geo, List, Z + 19};
        ToastP.Text(800.f, ToastY + 17.f, M.Status, 12, MenuA2::InkPrimary, 486.f, true, "Bold");
    }

    // =========================================================================
    // 9. QUIT CONFIRMATION MODAL (Default focus: Cancel; zero blur)
    // =========================================================================
    if (Home && Car.bMenuQuitConfirm)
    {
        BoxF(0.f, 0.f, 1600.f, 900.f, RGB(0x05070b, 0.84f), 0.f, 30);
        StrokeBoxF(510.f, 316.f, 580.f, 268.f, MenuA2::ModalBg, 2.f, MenuA2::Hairline2, 1.f, 31);
        BoxF(510.f, 316.f, 580.f, 3.f, MenuA2::Crimson, 0.f, 32);
        const FPanel Modal{Geo, List, Z + 32};
        Modal.Text(546.f, 348.f, TourLoc::Pick(TEXT("SYSTEM"), TEXT("\u7CFB\u7EDF")), 11, MenuA2::Brass, 220.f, false, "Bold");
        Modal.Text(546.f, 382.f, TourLoc::Pick(TEXT("QUIT UNREALTOUR?"), TEXT("\u9000\u51FA UNREALTOUR\uFF1F")), 24, MenuA2::InkPrimary, 508.f, false, "Bold");
        Modal.Text(546.f, 420.f, TourLoc::Pick(
            TEXT("Exit to desktop? Your menu selections are saved automatically."),
            TEXT("\u786E\u5B9A\u9000\u51FA\u5230\u684C\u9762\uFF1F\u4F60\u7684\u83DC\u5355\u9009\u62E9\u5DF2\u81EA\u52A8\u4FDD\u5B58\u3002")), 13, MenuA2::InkSub, 508.f, false, "Regular");
        BoxF(546.f, 450.f, 508.f, 1.f, MenuA2::Hairline, 0.f, 32);

        const bool bQuitSel = Car.bMenuQuitConfirmSelectQuit;
        const TCHAR* CancelLbl = TourLoc::Pick(TEXT("CANCEL"), TEXT("\u53D6\u6D88"));
        const TCHAR* QuitLbl = TourLoc::Pick(TEXT("QUIT GAME"), TEXT("\u9000\u51FA\u6E38\u620F"));

        // Cancel button (default focus)
        StrokeBoxF(546.f, 474.f, 240.f, 52.f, !bQuitSel ? MenuA2::SurfaceActive : MenuA2::Surface, 2.f,
            !bQuitSel ? MenuA2::InkPrimary : MenuA2::Hairline2, !bQuitSel ? 1.5f : 1.f, 32);
        const TourInput::FPromptItem CancelBtnItem{bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc, ETourGlyph::Count, CancelLbl, false};
        TourInput::DrawPromptStripSlate(Modal, MakeArrayView(&CancelBtnItem, 1), 556.f, 500.f, 220.f,
            !bQuitSel ? MenuA2::InkPrimary : MenuA2::InkSub, 14.f, 0.88f, 0.f, true, false, 1);

        // Quit button
        if (bQuitSel)
        {
            DrawCrimsonCta(Modal, 814.f, 474.f, 240.f, 52.f, bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter, QuitLbl, true, 0);
        }
        else
        {
            StrokeBoxF(814.f, 474.f, 240.f, 52.f, MenuA2::Surface, 2.f, MenuA2::Hairline2, 1.f, 32);
            const TourInput::FPromptItem QuitBtnItem{bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter, ETourGlyph::Count, QuitLbl, false};
            TourInput::DrawPromptStripSlate(Modal, MakeArrayView(&QuitBtnItem, 1), 824.f, 500.f, 220.f,
                MenuA2::InkSub, 14.f, 0.88f, 0.f, true, false, 1);
        }

        const TArray<TourInput::FPromptItem> ModalFooterItems = TourInput::BuildQuitConfirmFooterItems(InputDev);
        TourInput::DrawPromptStripSlate(Modal, ModalFooterItems, 546.f, 558.f, 508.f, MenuA2::InkMute, 10.5f, 0.78f, 18.f, true, false, 1);
    }

    // =========================================================================
    // 10. PREPARING GRID TRANSITION BANNER (1-frame opaque architectural card)
    // =========================================================================
    if (Car.IsMenuStartTransitionPending())
    {
        BoxF(0.f, 0.f, 1600.f, 900.f, RGB(0x05070b, 0.84f), 0.f, 38);
        StrokeBoxF(530.f, 378.f, 540.f, 144.f, MenuA2::ModalBg, 2.f, MenuA2::Hairline2, 1.f, 39);
        BoxF(530.f, 378.f, 540.f, 3.f, MenuA2::Crimson, 0.f, 40);
        const FPanel Banner{Geo, List, Z + 40};
        Banner.Text(800.f, 434.f, TourLoc::Pick(TEXT("PREPARING GRID..."), TEXT("\u6B63\u5728\u51C6\u5907\u53D1\u8F66\u683C...")), 26, MenuA2::InkPrimary, 480.f, true, "Bold");
        const FString GridSub = FString::Printf(TEXT("%s  \u00B7  %s"),
            *TrackNameText.ToUpper(),
            *GridRoleTag(M.RaceMode, EffectiveAICount(M)));
        Banner.Text(800.f, 478.f, GridSub, 13, MenuA2::InkSub, 480.f, true, "Regular");
    }
}
}
