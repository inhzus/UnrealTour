#include "TourDisplayInternal.h"
#include "../Menu/TourBrandAssets.h"
#include "../Menu/TourInputBindingsData.h"
#include "../Menu/TourMenuStage.h"

namespace TourUI
{
using namespace TourMenu;
namespace
{
    bool IsCjkChar(TCHAR Ch)
    {
        const uint32 Cp = static_cast<uint32>(Ch);
        return (Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF) ||
               (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF);
    }

    bool ContainsCjkText(const FString& Text)
    {
        for (TCHAR Ch : Text)
        {
            if (IsCjkChar(Ch)) return true;
        }
        return false;
    }

    TArray<FString> WrapDescriptionLines(const FString& Text, const TSharedRef<FSlateFontMeasure>& Measure,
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
            else if (IsCjkChar(Ch))
            {
                Tokens.Add(Text.Mid(I, 1));
                ++I;
            }
            else
            {
                const int32 Start = I;
                while (I < Len && !FChar::IsWhitespace(Text[I]) && !IsCjkChar(Text[I])) ++I;
                Tokens.Add(Text.Mid(Start, I - Start));
            }
        }

        FString Cur;
        for (const FString& Tok : Tokens)
        {
            if (Cur.IsEmpty() && Tok == TEXT(" ")) continue;
            const FString Candidate = Cur + Tok;
            if (!Cur.IsEmpty() && float(Measure->Measure(Candidate, Font).X) > MaxWidth)
            {
                Lines.Add(Cur.TrimEnd());
                if (Lines.Num() >= MaxLines) return Lines;
                Cur = (Tok == TEXT(" ")) ? FString() : Tok;
            }
            else
            {
                Cur = Candidate;
            }
        }
        const FString Tail = Cur.TrimEnd();
        if (!Tail.IsEmpty() && Lines.Num() < MaxLines)
        {
            Lines.Add(Tail);
        }
        return Lines;
    }

    const TCHAR* LocalizedCreditTag(const TCHAR* RawTag)
    {
        if (!TourLoc::IsChinese() || !RawTag) return RawTag ? RawTag : TEXT("");
        const FString Tag(RawTag);
        if (Tag == TEXT("CIRCUIT")) return TEXT("\u8D5B\u9053");
        if (Tag.Contains(TEXT("GT3"))) return TEXT("\u8F66\u8F86  \u00B7  GT3");
        if (Tag.Contains(TEXT("EV"))) return TEXT("\u8F66\u8F86  \u00B7  EV");
        if (Tag == TEXT("ENVIRONMENT")) return TEXT("\u573A\u666F\u73AF\u5883");
        if (Tag.Contains(TEXT("AUDIO"))) return TEXT("\u97F3\u9891  \u00B7  V10");
        return RawTag;
    }

    const TCHAR* SettingApplyBehaviorLabel(TourSettings::ESettingId Id)
    {
        if (Id == TourSettings::ESettingId::Language)
        {
            return TourLoc::Pick(TEXT("Live Hot-Swap"), TEXT("\u5B9E\u65F6\u70ED\u5207\u6362"));
        }
        if (Id == TourSettings::ESettingId::WindowMode || Id == TourSettings::ESettingId::Resolution ||
            Id == TourSettings::ESettingId::Upscaler || Id == TourSettings::ESettingId::Reflex ||
            Id == TourSettings::ESettingId::RayReconstruction || Id == TourSettings::ESettingId::FrameGeneration)
        {
            return TourLoc::Pick(TEXT("On Apply & Save (GPU)"), TEXT("\u5E94\u7528\u5E76\u4FDD\u5B58\u540E\u751F\u6548"));
        }
        return TourLoc::Pick(TEXT("Immediate on Apply"), TEXT("\u5E94\u7528\u540E\u5373\u65F6\u751F\u6548"));
    }

    bool IsToggleOn(const TourSettings::FTourSettings& Draft, TourSettings::ESettingId Id)
    {
        using TourSettings::ESettingId;
        switch (Id)
        {
        case ESettingId::ProximityRadar:        return Draft.bShowProximityRadar;
        case ESettingId::SpectateBroadcastHud:  return Draft.bSpectateBroadcastHud;
        case ESettingId::ManualCooldownLap:     return Draft.bManualCooldownLap;
        case ESettingId::VSync:             return Draft.bVSync;
        case ESettingId::Reflections:       return Draft.bReflections;
        case ESettingId::Clouds:            return Draft.bClouds;
        case ESettingId::Reflex:            return Draft.bReflex;
        case ESettingId::RayReconstruction: return Draft.bRayReconstruction;
        case ESettingId::GamepadHaptics:    return Draft.bGamepadHaptics;
        case ESettingId::FfbInvert:         return Draft.bFfbInvert;
        default:                            return false;
        }
    }

    void DrawDashedPolyline(const FPanel& P, const TArray<V>& Points, C Color, float Width,
        float DashLen = 5.f, float GapLen = 4.f, int Depth = 6)
    {
        if (Points.Num() < 2) return;
        for (int32 I = 0; I < Points.Num() - 1; ++I)
        {
            const V A = Points[I];
            const V B = Points[I + 1];
            const V Delta = B - A;
            const double Dist = Delta.Size();
            if (Dist < 0.5) continue;
            const V Dir = Delta / Dist;
            double Cursor = 0.0;
            while (Cursor < Dist)
            {
                const double SegEnd = FMath::Min(Dist, Cursor + double(DashLen));
                P.Path({A + Dir * Cursor, A + Dir * SegEnd}, Color, Width, Depth);
                Cursor = SegEnd + double(GapLen);
            }
        }
    }

    float MeasureMonochromeKeycapW(const FPanel& P, const TCHAR* Token, float FontPt = 9.5f)
    {
        if (!Token || !*Token) return 0.f;
        const FSlateFontInfo Font = TourLoc::MakeSlateFont(FontPt, FName(TEXT("Bold")));
        const float TextW = float(P.Measure->Measure(Token, Font).X);
        return FMath::Max(24.f, TextW + 14.f);
    }

    void DrawMonochromeKeycap(const FPanel& P, float X, float Y, float W, float H, const TCHAR* Token,
        bool bCrimsonRim = false, bool bMuted = false, bool bCircle = false, bool bTriggerLip = false, int Depth = 6)
    {
        const float Radius = bCircle ? (H * 0.5f) : 2.f;
        const C WallCol = RGB(0x090c12, 0.96f);
        const C FillCol = bMuted ? RGB(0x141a24, 0.96f) : MenuA2::Surface2;
        const C RimCol = bCrimsonRim
            ? ScaleAlpha(MenuA2::CrimsonHi, 0.72f)
            : (bMuted ? RGB(0xffffff, 0.20f) : RGB(0xffffff, 0.28f));
        const C InkCol = bMuted ? MenuA2::InkSub : MenuA2::InkPrimary;

        if (!bCircle)
        {
            P.BoxF(X, Y + 1.8f, W, H, WallCol, Radius, Depth);
        }
        P.StrokeBoxF(X, Y, W, H, FillCol, Radius, RimCol, 1.1f, Depth + 1);
        if (bTriggerLip && !bCircle)
        {
            P.BoxF(X + 4.f, Y + 2.f, FMath::Max(6.f, W - 8.f), 2.f,
                bMuted ? MenuA2::InkMute : MenuA2::Brass, 0.f, Depth + 2);
        }

        const FPanel Txt{P.Geo, P.List, P.Z + Depth + 2};
        const int32 Len = Token ? FCString::Strlen(Token) : 0;
        const int32 FontSize = (Len >= 6) ? 9 : (Len >= 4 ? 10 : 11);
        Txt.Text(X + W * 0.5f, Y + H * 0.5f + (bTriggerLip ? 1.f : 0.f),
            Token ? FString(Token) : FString(), FontSize, InkCol, W - 6.f, true, "Bold");
    }

    void DrawBindingsTab(const FPanel& P, const ATourDriver& Car, const FArea& W, bool bInMenu, bool bZoneOpt)
    {
        using namespace TourBindings;
        const auto& M = Car.SettingsMenu;
        const bool bZh = TourLoc::IsChinese();
        const bool bPadView = (M.BindingsTab == EBindingViewTab::Gamepad);
        const bool bSpectate = (M.BindingsContext == EBindingPadContext::Spectate);
        const FPanel SP{P.Geo, P.List, P.Z + 6};

        // 1. Sub-Header Control Bar (Y = 158..212, H = 54)
        const FArea Sub = SettingsBindingsSubBarArea(bInMenu);
        P.StrokeBoxF(Sub.X, Sub.Y, Sub.W, Sub.H, MenuA2::CardBg, 2.f,
            bZoneOpt ? MenuA2::Hairline2 : MenuA2::Hairline, 1.f, 4);
        P.BoxF(Sub.X, Sub.Y, Sub.W, 2.f, MenuA2::Brass, 0.f, 5);

        SP.Text(Sub.X + 18.f, Sub.Y + 17.f,
            TourLoc::Pick(TEXT("06 / BINDINGS  \u00B7  READ-ONLY CONTROL ARCHITECTURE"),
                          TEXT("06 / \u952E\u4F4D  \u00B7  \u53EA\u8BFB\u952E\u4F4D\u67B6\u6784\u56FE")),
            10, MenuA2::Brass, 520.f, false, "Bold");

        const FString SubTitle = TourLoc::Pick(
            TEXT("Gamepad Schematic & Keyboard Matrix"),
            TEXT("\u624B\u67C4\u56FE\u793A\u4E0E\u952E\u76D8\u952E\u4F4D\u4E00\u89C8"));
        const FSlateFontInfo SubTitleFont = TourLoc::MakeSlateFont(14.f, FName(TEXT("Bold")));
        const float TitleW = FMath::Min(420.f, float(P.Measure->Measure(SubTitle, SubTitleFont).X));
        SP.Text(Sub.X + 18.f, Sub.Y + 37.f, SubTitle, 14, MenuA2::InkPrimary, 420.f, false, "Bold");

        // Read-only pill cleanly offset after title
        const FString RoLabel = TourLoc::Pick(TEXT("READ-ONLY"), TEXT("\u53EA\u8BFB\u5C55\u793A \u00B7 \u6682\u4E0D\u6539\u952E"));
        const FSlateFontInfo RoFont = TourLoc::MakeSlateFont(10.f, FName(TEXT("Bold")));
        const float RoW = FMath::Clamp(float(P.Measure->Measure(RoLabel, RoFont).X) + 18.f, 84.f, 176.f);
        const float RoX = Sub.X + 18.f + TitleW + 14.f;
        P.StrokeBoxF(RoX, Sub.Y + 26.f, RoW, 22.f, RGB(0xffffff, 0.04f), 2.f, MenuA2::Hairline2, 1.f, 5);
        SP.Text(RoX + RoW * 0.5f, Sub.Y + 37.f, RoLabel, 10, MenuA2::InkSub, RoW - 10.f, true, "Bold");

        // Context Switcher (Driving | Spectate) — visible on Gamepad view
        if (bPadView)
        {
            const FArea C0 = SettingsBindingsContextSegArea(0, bInMenu);
            const FArea C1 = SettingsBindingsContextSegArea(1, bInMenu);
            const float CBoxX = C0.X - 2.f;
            const float CBoxY = C0.Y - 2.f;
            const float CBoxW = (C1.X + C1.W + 2.f) - CBoxX;
            const float CBoxH = C0.H + 4.f;
            P.StrokeBoxF(CBoxX, CBoxY, CBoxW, CBoxH, MenuA2::Obsidian, 2.f, MenuA2::Hairline2, 1.f, 5);

            const FArea ActiveC = bSpectate ? C1 : C0;
            P.BoxF(ActiveC.X, ActiveC.Y, ActiveC.W, ActiveC.H, MenuA2::InkPrimary, 1.f, 6);
            SP.Text(C0.X + C0.W * 0.5f, C0.Y + C0.H * 0.5f,
                TourLoc::Pick(TEXT("DRIVING"), TEXT("\u9A7E\u9A76\u8BED\u5883")),
                11, !bSpectate ? MenuA2::Obsidian : MenuA2::InkSub, C0.W - 8.f, true, "Bold");
            SP.Text(C1.X + C1.W * 0.5f, C1.Y + C1.H * 0.5f,
                TourLoc::Pick(TEXT("SPECTATE"), TEXT("\u89C2\u6218\u8BED\u5883")),
                11, bSpectate ? MenuA2::Obsidian : MenuA2::InkSub, C1.W - 8.f, true, "Bold");
        }

        // Primary View Switcher (Gamepad | Keyboard)
        {
            const FArea V0 = SettingsBindingsViewSegArea(0, bInMenu);
            const FArea V1 = SettingsBindingsViewSegArea(1, bInMenu);
            const float VBoxX = V0.X - 2.f;
            const float VBoxY = V0.Y - 2.f;
            const float VBoxW = (V1.X + V1.W + 2.f) - VBoxX;
            const float VBoxH = V0.H + 4.f;
            P.StrokeBoxF(VBoxX, VBoxY, VBoxW, VBoxH, MenuA2::Obsidian, 2.f,
                bZoneOpt ? MenuA2::CrimsonHi : MenuA2::Hairline2, bZoneOpt ? 1.2f : 1.f, 5);

            const FArea ActiveV = bPadView ? V0 : V1;
            P.BoxF(ActiveV.X, ActiveV.Y, ActiveV.W, ActiveV.H, MenuA2::SurfaceActive, 1.f, 6);
            P.BoxF(ActiveV.X, ActiveV.Y + ActiveV.H - 2.5f, ActiveV.W, 2.5f, MenuA2::Crimson, 0.f, 7);

            SP.Text(V0.X + V0.W * 0.5f, V0.Y + V0.H * 0.5f,
                TourLoc::Pick(TEXT("GAMEPAD"), TEXT("\u624B\u67C4\u56FE\u793A")),
                12, bPadView ? MenuA2::InkPrimary : MenuA2::InkSub, V0.W - 10.f, true, "Bold");
            SP.Text(V1.X + V1.W * 0.5f, V1.Y + V1.H * 0.5f,
                TourLoc::Pick(TEXT("KEYBOARD"), TEXT("\u952E\u76D8\u952E\u4F4D")),
                12, !bPadView ? MenuA2::InkPrimary : MenuA2::InkSub, V1.W - 10.f, true, "Bold");
        }

        // =====================================================================
        // 2A. GAMEPAD TECHNICAL SCHEMATIC VIEW (Y = 222..836, H = 614)
        // =====================================================================
        if (bPadView)
        {
            const float StageY = 222.f;
            const float StageH = 614.f;
            P.StrokeBoxF(W.X, StageY, W.W, StageH, MenuA2::CardBg, 2.f, MenuA2::Hairline, 1.f, 4);

            const FCalloutRect PadR = ComputePadDiagramRect(W.X, W.W);
            const float CX = W.X + W.W * 0.5f;

            // Subtle architectural blueprint registration grid + brass corner ticks
            const C GridCol = RGB(0xffffff, 0.038f);
            P.Path({V(PadR.X - 18.f, PadR.Y + 6.f), V(PadR.X + PadR.W + 18.f, PadR.Y + 6.f)}, GridCol, 1.f, 4);
            P.Path({V(PadR.X - 18.f, PadR.Y + PadR.H * 0.5f), V(PadR.X + PadR.W + 18.f, PadR.Y + PadR.H * 0.5f)}, GridCol, 1.f, 4);
            P.Path({V(PadR.X - 18.f, PadR.Y + PadR.H - 6.f), V(PadR.X + PadR.W + 18.f, PadR.Y + PadR.H - 6.f)}, GridCol, 1.f, 4);
            P.Path({V(CX, PadR.Y - 12.f), V(CX, PadR.Y + PadR.H + 12.f)}, GridCol, 1.f, 4);

            const C TickCol = ScaleAlpha(MenuA2::Brass, 0.32f);
            const float BX0 = PadR.X - 10.f, BX1 = PadR.X + PadR.W + 10.f;
            const float BY0 = PadR.Y - 6.f, BY1 = PadR.Y + PadR.H + 6.f;
            P.Path({V(BX0, BY0 + 12.f), V(BX0, BY0), V(BX0 + 12.f, BY0)}, TickCol, 1.f, 5);
            P.Path({V(BX1 - 12.f, BY0), V(BX1, BY0), V(BX1, BY0 + 12.f)}, TickCol, 1.f, 5);
            P.Path({V(BX0, BY1 - 12.f), V(BX0, BY1), V(BX0 + 12.f, BY1)}, TickCol, 1.f, 5);
            P.Path({V(BX1 - 12.f, BY1), V(BX1, BY1), V(BX1, BY1 - 12.f)}, TickCol, 1.f, 5);

            // Layer 1: High-DPI Textless Monochrome Gamepad Line-Art Texture (1024x640 RGBA)
            if (const FSlateBrush* PadBrush = TourBrand::GetGamepadDiagramBrush())
            {
                FSlateDrawElement::MakeBox(
                    P.List, P.Z + 5,
                    P.At(PadR.X, PadR.Y, PadR.W, PadR.H),
                    PadBrush, ESlateDrawEffect::None, FLinearColor::White);
            }
            else
            {
                // Clean procedural Slate fallback (NullRHI / missing asset guard)
                P.StrokeBoxF(PadR.X + 64.f, PadR.Y + 62.f, PadR.W - 128.f, PadR.H - 124.f,
                    RGB(0x11161f, 1.f), 42.f, RGB(0x4b5870, 1.f), 1.8f, 5);
                P.CircleStroke(PadR.X + PadAnchors::CenterLS.X * PadR.W, PadR.Y + PadAnchors::CenterLS.Y * PadR.H, 24.f, RGB(0x64748b, 1.f), 1.4f, 32, 5);
                P.CircleStroke(PadR.X + PadAnchors::CenterRS.X * PadR.W, PadR.Y + PadAnchors::CenterRS.Y * PadR.H, 24.f, RGB(0x64748b, 1.f), 1.4f, 32, 5);
            }

            // Dynamic Razor-Sharp Vector Button Markings on the Textless Controller Silhouette
            {
                struct FPadLabelMark
                {
                    FVector2f CenterNorm;
                    const TCHAR* Text;
                    int32 FontSize;
                    bool bMutedAlways;
                    bool bDimInSpectate;
                };
                static const FPadLabelMark Marks[] = {
                    {PadAnchors::CenterLT, TEXT("LT"), 11, false, true},
                    {PadAnchors::CenterRT, TEXT("RT"), 11, false, true},
                    {PadAnchors::CenterLB, TEXT("LB"), 10, false, false},
                    {PadAnchors::CenterRB, TEXT("RB"), 10, false, false},
                    {PadAnchors::CenterLS, TEXT("LS"), 11, false, true},
                    {PadAnchors::CenterRS, TEXT("RS"), 11, false, false},
                    {PadAnchors::CenterY,  TEXT("Y"),  11, false, true},
                    {PadAnchors::CenterB,  TEXT("B"),  11, false, false},
                    {PadAnchors::CenterA,  TEXT("A"),  11, false, false},
                    {PadAnchors::CenterX,  TEXT("X"),  11, true,  false},
                };
                const FPanel MarkTxt{P.Geo, P.List, P.Z + 6};
                for (const FPadLabelMark& Mk : Marks)
                {
                    const bool bDim = Mk.bMutedAlways || (bSpectate && Mk.bDimInSpectate);
                    const C Col = bDim ? RGB(0x8893a6, 0.72f) : MenuA2::InkPrimary;
                    MarkTxt.Text(
                        PadR.X + Mk.CenterNorm.X * PadR.W,
                        PadR.Y + Mk.CenterNorm.Y * PadR.H,
                        Mk.Text, Mk.FontSize, Col, 36.f, true, "Bold");
                }
            }

            // Layer 2 & 3: Procedural 1px Orthogonal Leader Lines + 3px Anchor Dots + Localized Callout Cards
            for (const FGamepadCalloutSpec& Spec : GetGamepadCallouts())
            {
                const ECalloutAccent Accent = bSpectate ? Spec.SpecAccent : Spec.DriveAccent;
                const bool bDimmed = (bSpectate && Spec.bDimInSpectate) || (Accent == ECalloutAccent::Muted);
                const TCHAR* ActionStr = bSpectate
                    ? (bZh ? Spec.SpecActionZh : Spec.SpecActionEn)
                    : (bZh ? Spec.DriveActionZh : Spec.DriveActionEn);
                const TCHAR* NoteStr = bSpectate
                    ? (bZh ? Spec.SpecNoteZh : Spec.SpecNoteEn)
                    : (bZh ? Spec.DriveNoteZh : Spec.DriveNoteEn);

                const C AccentBarCol = (Accent == ECalloutAccent::Crimson)
                    ? MenuA2::CrimsonHi
                    : (Accent == ECalloutAccent::Brass ? MenuA2::Brass : RGB(0x4b5568, 1.f));
                const C LineCol = (Accent == ECalloutAccent::Crimson)
                    ? ScaleAlpha(MenuA2::CrimsonHi, 0.80f)
                    : (Accent == ECalloutAccent::Brass
                        ? ScaleAlpha(MenuA2::Brass, 0.72f)
                        : ScaleAlpha(MenuA2::InkMute, bSpectate && Spec.bDimInSpectate ? 0.34f : 0.56f));
                const C DotCol = (Accent == ECalloutAccent::Crimson)
                    ? MenuA2::CrimsonHi
                    : (Accent == ECalloutAccent::Brass
                        ? MenuA2::Brass
                        : ScaleAlpha(MenuA2::InkMute, bSpectate && Spec.bDimInSpectate ? 0.45f : 0.85f));

                // Orthogonal leader line + 3px anchor dot
                TArray<V> LeaderPts = ComputeCalloutLeaderPoints(Spec, W.X, W.W);
                if (LeaderPts.Num() >= 2)
                {
                    const V AnchorPt = LeaderPts.Last();
                    const bool bUseDashed = Spec.bDashedLeader && (Accent == ECalloutAccent::Muted);
                    if (bUseDashed)
                    {
                        DrawDashedPolyline(P, LeaderPts, LineCol, 1.1f, 5.f, 4.f, 6);
                    }
                    else
                    {
                        P.Path(MoveTemp(LeaderPts), LineCol, (Accent == ECalloutAccent::Crimson) ? 1.3f : 1.15f, 6);
                    }
                    P.CircleFill(float(AnchorPt.X), float(AnchorPt.Y), (Accent == ECalloutAccent::Crimson) ? 3.3f : 3.0f, DotCol, 8);
                }

                // Callout Card
                const FCalloutRect CR = ComputeCalloutCardRect(Spec, W.X, W.W);
                const C CardFill = bDimmed ? RGB(0x0d121a, 0.90f) : MenuA2::Surface;
                const C CardRim = (Accent == ECalloutAccent::Crimson && bSpectate)
                    ? ScaleAlpha(MenuA2::CrimsonHi, 0.46f)
                    : (bDimmed ? RGB(0xffffff, 0.09f) : RGB(0xffffff, 0.16f));
                P.StrokeBoxF(CR.X, CR.Y, CR.W, CR.H, CardFill, 2.f, CardRim, 1.f, 6);

                const bool bBarOnRight = (Spec.Zone == ECalloutZone::LeftCol);
                P.BoxF(bBarOnRight ? (CR.X + CR.W - 3.f) : CR.X, CR.Y, 3.f, CR.H,
                    (bSpectate && Spec.bDimInSpectate) ? RGB(0x3a4354, 0.72f) : AccentBarCol, 0.f, 7);

                // Monochrome Etched Button Badge(s) inside Card
                const float BadgeLeftX = CR.X + (bBarOnRight ? 12.f : 15.f);
                const float BadgeMidY = CR.Y + CR.H * 0.5f;
                const float TokH = Spec.bCircleToken ? 26.f : 24.f;
                const float TokW = Spec.bCircleToken ? 26.f : FMath::Max(36.f, MeasureMonochromeKeycapW(P, Spec.Token, 10.f));
                DrawMonochromeKeycap(P, BadgeLeftX, BadgeMidY - TokH * 0.5f, TokW, TokH, Spec.Token,
                    Accent == ECalloutAccent::Crimson, bDimmed, Spec.bCircleToken, Spec.bTriggerLip, 7);

                float TextLeftX = BadgeLeftX + TokW + 12.f;
                if (Spec.SecondaryToken && *Spec.SecondaryToken)
                {
                    const float SecW = FMath::Max(30.f, MeasureMonochromeKeycapW(P, Spec.SecondaryToken, 9.5f));
                    DrawMonochromeKeycap(P, BadgeLeftX + TokW + 7.f, BadgeMidY - 12.f, SecW, 24.f, Spec.SecondaryToken,
                        false, bDimmed, false, false, 7);
                    TextLeftX = BadgeLeftX + TokW + 7.f + SecW + 12.f;
                }

                const float TextMaxW = (CR.X + CR.W - (bBarOnRight ? 12.f : 10.f)) - TextLeftX;
                const C TitleCol = bDimmed ? ScaleAlpha(MenuA2::InkSub, bSpectate && Spec.bDimInSpectate ? 0.65f : 0.92f) : MenuA2::InkPrimary;
                const C NoteCol = (bSpectate && Accent == ECalloutAccent::Crimson)
                    ? MenuA2::Brass
                    : (bDimmed ? MenuA2::InkMute : MenuA2::InkSub);

                const FPanel CardTxt{P.Geo, P.List, P.Z + 8};
                CardTxt.Text(TextLeftX, CR.Y + CR.H * 0.36f, ActionStr, 13, TitleCol, TextMaxW, false, "Bold");
                CardTxt.Text(TextLeftX, CR.Y + CR.H * 0.69f, NoteStr, 10, NoteCol, TextMaxW, false, "Regular");
            }

            // Bottom Legend Strip inside Stage (Y = 800..836)
            const float LegY = 800.f;
            const float LegMidY = 818.f;
            P.BoxF(W.X + 16.f, LegY, W.W - 32.f, 1.f, MenuA2::Hairline, 0.f, 5);

            float LX = W.X + 18.f;
            auto DrawLegendChip = [&](C SwatchCol, bool bDashed, const TCHAR* LabelEn, const TCHAR* LabelZh)
            {
                if (bDashed)
                {
                    P.BoxF(LX, LegMidY - 1.5f, 5.f, 3.f, SwatchCol, 0.f, 6);
                    P.BoxF(LX + 7.f, LegMidY - 1.5f, 5.f, 3.f, SwatchCol, 0.f, 6);
                }
                else
                {
                    P.BoxF(LX, LegMidY - 1.5f, 12.f, 3.f, SwatchCol, 0.f, 6);
                }
                const FString Lbl = TourLoc::Pick(LabelEn, LabelZh);
                const FSlateFontInfo LegFont = TourLoc::MakeSlateFont(10.5f, FName(TEXT("Regular")));
                const float LblW = float(P.Measure->Measure(Lbl, LegFont).X);
                SP.Text(LX + 18.f, LegMidY, Lbl, 10, MenuA2::InkSub, LblW + 12.f, false, "Regular");
                LX += 18.f + LblW + 22.f;
            };
            DrawLegendChip(MenuA2::CrimsonHi, false,
                TEXT("Core Driving / Active Context"), TEXT("\u6838\u5FC3\u9A7E\u9A76 / \u5F53\u524D\u8BED\u5883\u9AD8\u4EAE"));
            DrawLegendChip(MenuA2::Brass, false,
                TEXT("Camera, Assist & Session"), TEXT("\u89C6\u89D2\u3001\u8F85\u52A9\u4E0E\u8D5B\u7A0B\u63A7\u5236"));
            DrawLegendChip(MenuA2::InkMute, true,
                TEXT("Dashed: Menu / Settings Only"), TEXT("\u865A\u7EBF\uFF1A\u4EC5\u83DC\u5355/\u8BBE\u7F6E\u751F\u6548\uFF08\u8D5B\u4E2D\u672A\u7ED1\u5B9A\uFF09"));

            const FString FootRight = TourLoc::Pick(
                TEXT("1:1 Live Engine Bindings  \u00B7  No Handbrake / Boost"),
                TEXT("\u6240\u6709\u952E\u4F4D\u4E0E\u5B9E\u88C5\u6E90\u7801 1:1 \u5BF9\u5E94  \u00B7  \u65E0\u72EC\u7ACB\u624B\u5239/\u6C2E\u6C14\u7ED1\u5B9A"));
            const FSlateFontInfo LegFont = TourLoc::MakeSlateFont(10.5f, FName(TEXT("Regular")));
            const float RightW = FMath::Min(440.f, float(P.Measure->Measure(FootRight, LegFont).X));
            SP.Text(W.X + W.W - 18.f - RightW, LegMidY, FootRight, 10, MenuA2::InkMute, RightW + 8.f, false, "Regular");
        }
        // =====================================================================
        // 2B. CATEGORIZED 3-COLUMN MONOCHROME KEYBOARD MATRIX (Y = 222..836)
        // =====================================================================
        else
        {
            constexpr float ColGap = 16.f;
            const float GridY = 222.f;
            const float GridH = 556.f;
            const float ColW = (W.W - ColGap * 2.f) / 3.f;
            const TArrayView<const FKeyboardMatrixRow> AllRows = GetKeyboardMatrixRows();

            struct FSecMeta
            {
                int32 ColIdx;
                int32 SecIdx;
                float TopY;
                float RowPitch;
                const TCHAR* TitleEn;
                const TCHAR* TitleZh;
                const TCHAR* TagEn;
            };
            static constexpr FSecMeta Sections[] = {
                {0, 0, 234.f, 56.f, TEXT("01 / DRIVING & MFD"),       TEXT("01 / \u9A7E\u9A76\u4E0E MFD \u8C03\u53C2"), TEXT("DRIVING")},
                {1, 1, 234.f, 56.f, TEXT("02 / CAMERA & INSPECT"),    TEXT("02 / \u89C6\u89D2\u4E0E\u68C0\u89C6"), TEXT("CAMERA")},
                {1, 2, 496.f, 58.f, TEXT("03 / SPECTATE & FINISH"),   TEXT("03 / \u89C2\u6218\u4E0E\u8D5B\u540E\u7ED3\u7B97"), TEXT("SPECTATE")},
                {2, 3, 234.f, 50.f, TEXT("04 / SYSTEM & MENU"),       TEXT("04 / \u7CFB\u7EDF\u4E0E\u83DC\u5355"), TEXT("SYSTEM")},
                {2, 4, 520.f, 52.f, TEXT("05 / TELEMETRY & DEBUG"),   TEXT("05 / \u6027\u80FD\u4E0E\u8C03\u8BD5"), TEXT("TELEMETRY")},
            };

            // 3 Column Cards
            for (int32 Col = 0; Col < 3; ++Col)
            {
                const float CX = W.X + float(Col) * (ColW + ColGap);
                P.StrokeBoxF(CX, GridY, ColW, GridH, MenuA2::CardBg, 2.f, MenuA2::Hairline, 1.f, 4);
            }

            // Render each section & its rows
            for (const FSecMeta& Sec : Sections)
            {
                const float CX = W.X + float(Sec.ColIdx) * (ColW + ColGap);
                const float InnerX = CX + 16.f;
                const float InnerW = ColW - 32.f;

                // Section Header + Hairline
                SP.Text(InnerX, Sec.TopY + 10.f, bZh ? Sec.TitleZh : Sec.TitleEn, 11, MenuA2::Brass, InnerW - 76.f, false, "Bold");
                const FSlateFontInfo TagFont = TourLoc::MakeSlateFont(9.5f, FName(TEXT("Bold")));
                const float TagW = float(P.Measure->Measure(Sec.TagEn, TagFont).X);
                SP.Text(InnerX + InnerW - TagW, Sec.TopY + 10.f, Sec.TagEn, 9, MenuA2::InkMute, TagW + 6.f, false, "Bold");
                P.BoxF(InnerX, Sec.TopY + 24.f, InnerW, 1.f, MenuA2::Hairline, 0.f, 5);

                // Collect rows belonging to this section
                TArray<const FKeyboardMatrixRow*> SecRows;
                for (const FKeyboardMatrixRow& Row : AllRows)
                {
                    if (Row.SectionIndex == Sec.SecIdx) SecRows.Add(&Row);
                }

                for (int32 RIdx = 0; RIdx < SecRows.Num(); ++RIdx)
                {
                    const FKeyboardMatrixRow& Row = *SecRows[RIdx];
                    const float RY = Sec.TopY + 30.f + float(RIdx) * Sec.RowPitch;
                    const float RowMidY = RY + Sec.RowPitch * 0.46f;

                    // Measure keycap tokens right-to-left so label never collides
                    float KeysTotalW = 0.f;
                    const TCHAR* Toks[4] = {};
                    float TokWidths[4] = {};
                    bool TokIsSep[4] = {};
                    int32 TokCount = 0;
                    for (int32 K = 0; K < 4; ++K)
                    {
                        const TCHAR* RawTok = (bZh && Row.KeysZh[K] && *Row.KeysZh[K]) ? Row.KeysZh[K] : Row.KeysEn[K];
                        if (!RawTok || !*RawTok) continue;
                        Toks[TokCount] = RawTok;
                        const bool bSep = (FCString::Strcmp(RawTok, TEXT("/")) == 0 || FCString::Strcmp(RawTok, TEXT("\u2013")) == 0);
                        TokIsSep[TokCount] = bSep;
                        TokWidths[TokCount] = bSep ? 10.f : MeasureMonochromeKeycapW(P, RawTok, 9.5f);
                        if (TokCount > 0) KeysTotalW += 4.f;
                        KeysTotalW += TokWidths[TokCount];
                        ++TokCount;
                    }

                    // Draw right-aligned keycaps
                    float KeyX = InnerX + InnerW - KeysTotalW;
                    for (int32 K = 0; K < TokCount; ++K)
                    {
                        if (TokIsSep[K])
                        {
                            SP.Text(KeyX + TokWidths[K] * 0.5f, RowMidY, Toks[K], 10, MenuA2::InkMute, 12.f, true, "Regular");
                        }
                        else
                        {
                            DrawMonochromeKeycap(P, KeyX, RowMidY - 11.f, TokWidths[K], 22.f, Toks[K],
                                Row.bPrimaryAccent, false, false, false, 6);
                        }
                        KeyX += TokWidths[K] + 4.f;
                    }

                    // Action title & sub-note left-aligned
                    const float LabelMaxW = FMath::Max(120.f, InnerW - KeysTotalW - 14.f);
                    SP.Text(InnerX, RowMidY - 8.f, bZh ? Row.ActionZh : Row.ActionEn, 12, MenuA2::InkPrimary, LabelMaxW, false, "Bold");
                    SP.Text(InnerX, RowMidY + 10.f, bZh ? Row.NoteZh : Row.NoteEn, 10, MenuA2::InkMute, LabelMaxW, false, "Regular");

                    if (RIdx + 1 < SecRows.Num())
                    {
                        P.BoxF(InnerX, RY + Sec.RowPitch - 2.f, InnerW, 1.f, RGB(0xffffff, 0.055f), 0.f, 5);
                    }
                }
            }

            // Bottom Footnote Bar (Y = 790..836, H = 46)
            const float FootY = 790.f;
            const float FootH = 46.f;
            P.StrokeBoxF(W.X, FootY, W.W, FootH, RGB(0x121720, 0.85f), 2.f, MenuA2::Hairline, 1.f, 4);
            P.BoxF(W.X, FootY, 3.f, FootH, MenuA2::Brass, 0.f, 5);
            SP.Text(W.X + 18.f, FootY + FootH * 0.5f,
                TourLoc::Pick(
                    TEXT("Note: Read-only binding reference (custom rebinding not yet enabled); Reset / Save bar hidden. DirectInput8 wheel shift paddles activate automatically when connected."),
                    TEXT("\u6CE8\uFF1A\u672C\u9875\u4E3A\u53EA\u8BFB\u952E\u4F4D\u4E00\u89C8\uFF08\u6682\u4E0D\u652F\u6301\u81EA\u5B9A\u4E49\u6539\u952E\uFF09\uFF0C\u5DF2\u81EA\u52A8\u9690\u85CF\u5E95\u90E8\u300C\u6062\u590D\u9ED8\u8BA4 / \u5E94\u7528\u5E76\u4FDD\u5B58\u300D\u64CD\u4F5C\u680F\uFF1B\u8FDE\u63A5 DirectInput8 \u786C\u4EF6\u65B9\u5411\u76D8\u65F6\u81EA\u52A8\u542F\u7528\u6362\u6321\u62E8\u7247\u3002")),
                11, MenuA2::InkSub, W.W - 36.f, false, "Regular");
        }
    }
}

FString FormatLiveUpscaling(const TourSettings::FUpscalingApplyResult& R)
{
    static const TCHAR* ModeNamesEn[] = {
        TEXT("TSR Native"), TEXT("TSR Quality"), TEXT("TSR Balanced"),
        TEXT("DLSS Quality"), TEXT("DLSS Balanced"), TEXT("DLSS Perf")
    };
    static const TCHAR* ModeNamesZh[] = {
        TEXT("TSR \u539F\u751F"), TEXT("TSR \u8D28\u91CF"), TEXT("TSR \u5E73\u8861"),
        TEXT("DLSS \u8D28\u91CF"), TEXT("DLSS \u5E73\u8861"), TEXT("DLSS \u6027\u80FD")
    };
    const int32 Idx = FMath::Clamp(int32(R.AppliedMode), 0, int32(UE_ARRAY_COUNT(ModeNamesEn)) - 1);
    const TCHAR* ModeName = TourLoc::IsChinese() ? ModeNamesZh[Idx] : ModeNamesEn[Idx];
    FString Out = TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u5F53\u524D\u751F\u6548\uFF1A%s"), ModeName)
        : FString::Printf(TEXT("ACTIVE: %s"), ModeName);
    if (!R.bDlssActive)
        Out += FString::Printf(TEXT(" (%.0f%%)"), R.AppliedScreenPercentage > 0.f ? R.AppliedScreenPercentage : 100.f);
    if (R.bRayReconstructionActive) Out += TEXT(" \u00B7 RR");
    if (R.bReflexActive) Out += TEXT(" \u00B7 Reflex");
    if (R.AppliedFrameGeneration >= 2) Out += FString::Printf(TEXT(" \u00B7 FG %dx"), R.AppliedFrameGeneration);
    return Out;
}

void FPanel::Settings(const ATourDriver& Car) const
{
    using namespace TourSettings;
    const auto& M = Car.SettingsMenu;
    const auto& Caps = Car.CachedUpscalingCaps;
    const bool bInMenu = Car.IsInMenu();
    const bool IsBindings = M.IsBindingsCategory();
    const bool IsCredits = M.IsCreditsCategory();
    const bool bZoneCat = (M.FocusZone == ESettingsFocusZone::CategoryBar);
    const bool bZoneOpt = (M.FocusZone == ESettingsFocusZone::Options);
    const bool bZoneAct = (M.FocusZone == ESettingsFocusZone::Actions);
    const bool bZh = TourLoc::IsChinese();
    const ETourInputDevice InputDev = TourInput::GetActiveDevice();
    const bool bPad = (InputDev == ETourInputDevice::Gamepad);

    // 1. Opaque Matte Obsidian Backdrop (ZERO SBackgroundBlur!) + Rail/Header.
    BoxF(0.f, 0.f, 1600.f, 900.f, bInMenu ? MenuA2::Obsidian : RGB(0x080b11, 0.96f), 0.f, 0);
    if (bInMenu)
    {
        GradientBox(MenuA2::RailW, 0.f, 1600.f - MenuA2::RailW, 900.f, {
            FSlateGradientStop(FVector2D(0.0, 0.0), RGB(0x141b27, 0.70f)),
            FSlateGradientStop(FVector2D(0.0, 1.0), RGB(0x0a0d13, 1.0f))
        }, Orient_Horizontal, 0.f, 1);
        LeftNavRail(4, false);
    }
    TopBrandStrip(bInMenu);

    const FArea W = SettingsWorkspaceArea(bInMenu);
    const FPanel SP{Geo, List, Z + 5};

    // 2. Single-Row Horizontal LT/RT 7-Category Tab Bar (Y = 100..146; zero double-left-sidebar squeeze!)
    StrokeBoxF(W.X, 100.f, W.W, 46.f, MenuA2::Surface, 2.f, bZoneCat ? MenuA2::CrimsonHi : MenuA2::Hairline, bZoneCat ? 1.3f : 1.f, 4);
    TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadLT : (bInMenu ? ETourGlyph::KeyLeft : ETourGlyph::KeyQ),
        W.X + 23.f, 123.f, 0.86f, false, bZoneCat, 6);
    for (int32 I = 0; I < CategoryCount; ++I)
    {
        const FArea TabR = SettingsCategoryTabArea(I, bInMenu);
        const bool bActive = (I == M.Category);
        if (bActive)
        {
            BoxF(TabR.X, TabR.Y + 2.f, TabR.W, TabR.H - 4.f, MenuA2::SurfaceActive, 1.f, 5);
            BoxF(TabR.X, TabR.Y + TabR.H - 5.f, TabR.W, 3.f, MenuA2::Crimson, 0.f, 6);
        }
        const FString CatLbl = bZh ? FString(CategoryName(ECategory(I))) : FString(CategoryName(ECategory(I))).ToUpper();
        SP.Text(TabR.X + TabR.W * 0.5f, TabR.Y + TabR.H * 0.5f,
            FString::Printf(TEXT("%02d  %s"), I + 1, *CatLbl),
            12, bActive ? MenuA2::InkPrimary : MenuA2::InkSub, TabR.W - 14.f, true, "Bold", true);
    }
    TourInput::DrawGlyphSlate(*this, bPad ? ETourGlyph::PadRT : (bInMenu ? ETourGlyph::KeyRight : ETourGlyph::KeyE),
        W.X + W.W - 23.f, 123.f, 0.86f, false, bZoneCat, 6);

    // =========================================================================
    // 3A. BINDINGS TAB (Category 5): Full-width read-only Gamepad Schematic +
    //     3-Column Keyboard Matrix; Reset Defaults / Apply & Save HIDDEN!
    // =========================================================================
    if (IsBindings)
    {
        DrawBindingsTab(*this, Car, W, bInMenu, bZoneOpt);
    }
    // =========================================================================
    // 3B. CREDITS TAB (Category 6): All 6 TourCredits.inl rows in 2x3 grid;
    //     Right inspector & Reset Defaults / Apply & Save buttons COMPLETELY HIDDEN!
    // =========================================================================
    else if (IsCredits)
    {
#include "../Menu/TourCredits.inl"
        constexpr int32 CreditCount = UE_ARRAY_COUNT(Entries); // All 6 entries!
        constexpr float ColGap = 18.f;
        constexpr float RowGap = 14.f;
        const float CardW = (W.W - ColGap) * 0.5f;
        const float CardH = 198.f;
        const float GridTopY = 166.f;

        const FSlateFontInfo NoteFont = TourLoc::MakeSlateFont(11.f, FName(TEXT("Regular")));
        for (int32 I = 0; I < CreditCount; ++I)
        {
            const auto& Row = Entries[I];
            const int32 Col = I % 2;
            const int32 R = I / 2;
            const float CX = W.X + float(Col) * (CardW + ColGap);
            const float CY = GridTopY + float(R) * (CardH + RowGap);

            StrokeBoxF(CX, CY, CardW, CardH, MenuA2::CardBg, 2.f, MenuA2::Hairline, 1.f, 4);
            BoxF(CX, CY, 3.f, CardH, MenuA2::Brass, 0.f, 5);

            // Top tag + license pill
            SP.Text(CX + 20.f, CY + 22.f, LocalizedCreditTag(Row.Tag), 11, MenuA2::Brass, 220.f, false, "Bold");
            StrokeBoxF(CX + CardW - 102.f, CY + 11.f, 84.f, 22.f, RGB(0xffffff, 0.08f), 2.f, MenuA2::Hairline, 1.f, 5);
            SP.Text(CX + CardW - 60.f, CY + 22.f, Row.License, 10, MenuA2::InkPrimary, 76.f, true, "Bold");

            // Title & Author
            SP.Text(CX + 20.f, CY + 54.f, Row.Title, 16, MenuA2::InkPrimary, CardW - 40.f, false, "Bold");
            SP.Text(CX + 20.f, CY + 80.f, Row.Author, 12, MenuA2::InkSub, CardW - 40.f, false, "Regular");

            // Multi-line wrapped note
            const TArray<FString> NoteLines = WrapDescriptionLines(Row.Note, Measure, NoteFont, CardW - 40.f, 3);
            for (int32 L = 0; L < NoteLines.Num(); ++L)
            {
                SP.Text(CX + 20.f, CY + 108.f + float(L) * 18.f, NoteLines[L], 11, MenuA2::InkMute, CardW - 40.f, false, "Regular");
            }

            // Source URL footer
            SP.Text(CX + 20.f, CY + CardH - 20.f, Row.Source, 10, RGB(0x7892b0, 1.f), CardW - 40.f, false, "Regular");
        }
    }
    // =========================================================================
    // 3B. EDITABLE SETTINGS CATEGORIES (0..4): Top-aligned fixed-height rows
    //     + Dynamic Context Inspector + Display-ONLY Live Pipeline card
    // =========================================================================
    else
    {
        const bool IsDisplayDlss = (M.Category == int(ECategory::CameraDisplay));
        const bool bIsGT3 = M.Context.bIsGT3;
        auto RowAvailable = [&](ESettingId Id, FString* OutReason = nullptr) -> bool
        {
            if (Id == ESettingId::Upscaler)
            {
                if (OutReason && !Caps.bDlssAvailable) *OutReason = Caps.DlssUnavailableReason;
                return true;
            }
            return IsSettingAvailable(Id, M.Draft, Caps, bIsGT3, OutReason);
        };
        auto RowValue = [&](ESettingId Id) -> FString
        {
            if (Id == ESettingId::EscLevel && bIsGT3 && !M.Draft.bEscOverridden)
                return FString(TourLoc::Pick(TEXT("OFF"), TEXT("\u5173")));
            return CleanValue(ValueText(M.Draft, Id));
        };

        const float InspW = 496.f;
        const float GapX = 28.f;
        const float ListX = W.X;
        const float ListW = W.W - InspW - GapX;
        const float InspX = ListX + ListW + GapX;
        const float BodyTopY = 164.f;
        constexpr float RowPitch = 58.f;
        constexpr float RowH = 52.f;

        const int32 First = FirstRow(M);
        const int32 VisibleCount = FMath::Min(SettingsVisibleRows, M.RowCount() - First);

        // Slim scrollbar when category exceeds 10 visible rows
        if (M.RowCount() > SettingsVisibleRows)
        {
            const float BarH = float(SettingsVisibleRows) * RowPitch - 6.f;
            BoxF(ListX + ListW + 8.f, BodyTopY, 3.f, BarH, MenuA2::Hairline, 1.f, 4);
            const float ThumbY = BodyTopY + BarH * float(First) / float(M.RowCount());
            const float ThumbH = FMath::Max(24.f, BarH * float(SettingsVisibleRows) / float(M.RowCount()));
            BoxF(ListX + ListW + 8.f, ThumbY, 3.f, ThumbH, MenuA2::Crimson, 1.f, 5);
        }

        // Fixed top-aligned rows (ZERO vertical space-between voids on short categories!)
        for (int32 VIdx = 0; VIdx < VisibleCount; ++VIdx)
        {
            const int32 I = First + VIdx;
            const ESettingId Id = M.RowId(I);
            const FOptionDef* D = FindOption(Id);
            if (!D) continue;

            const float RY = BodyTopY + float(VIdx) * RowPitch;
            const float MidY = RY + RowH * 0.5f;
            const bool RowSel = (I == M.Selection);
            const bool bFocused = RowSel && bZoneOpt;
            FString RowReason;
            const bool Avail = RowAvailable(Id, &RowReason);

            if (bFocused)
            {
                BoxF(ListX, RY, ListW, RowH, RGB(0x19212f, 0.96f), 2.f, 4);
                BoxF(ListX, RY, 4.f, RowH, Avail ? MenuA2::Crimson : MenuA2::WarnAmber, 0.f, 5);
            }
            else if (RowSel)
            {
                BoxF(ListX, RY, ListW, RowH, RGB(0xffffff, 0.04f), 2.f, 4);
                BoxF(ListX, RY, 3.f, RowH, ScaleAlpha(MenuA2::Crimson, 0.55f), 0.f, 5);
            }
            BoxF(ListX, RY + RowPitch - 2.f, ListW, 1.f, RGB(0xffffff, 0.07f), 0.f, 4);

            const C LabelCol = !Avail ? MenuA2::InkMute : (bFocused ? MenuA2::InkPrimary : MenuA2::InkPrimary);
            SP.Text(ListX + 18.f, MidY, OptionLabel(D->Id), 14, LabelCol, ListW - 320.f, false, bFocused ? "Bold" : "Regular");

            if (!Avail)
            {
                // Locked badge
                const float LkW = 148.f;
                const float LkX = ListX + ListW - LkW - 14.f;
                StrokeBoxF(LkX, MidY - 14.f, LkW, 28.f, ScaleAlpha(MenuA2::WarnAmber, 0.14f), 2.f, ScaleAlpha(MenuA2::WarnAmber, 0.42f), 1.f, 5);
                SP.Text(LkX + LkW * 0.5f, MidY, TourLoc::Pick(TEXT("LOCKED"), TEXT("\u5DF2\u9501\u5B9A")), 11, MenuA2::WarnAmber, LkW - 12.f, true, "Bold");
            }
            else if (D->Kind == EOptionKind::Toggle)
            {
                // High-contrast Scheme A2 Segmented Off | On switch (On = warm ceramic white bg + obsidian bold ink!)
                const bool bOn = IsToggleOn(M.Draft, Id);
                constexpr float SegTotalW = 184.f;
                constexpr float SegH = 34.f;
                const float SegX = ListX + ListW - SegTotalW - 14.f;
                const float SegY = MidY - SegH * 0.5f;
                const float HalfW = (SegTotalW - 6.f) * 0.5f;
                StrokeBoxF(SegX, SegY, SegTotalW, SegH, MenuA2::Surface, 2.f, bFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, 1.f, 5);

                // Left segment: Off
                if (!bOn)
                {
                    BoxF(SegX + 2.f, SegY + 2.f, HalfW, SegH - 4.f, RGB(0x2a3343, 1.f), 1.f, 6);
                }
                SP.Text(SegX + 2.f + HalfW * 0.5f, MidY, TourLoc::Pick(TEXT("Off"), TEXT("\u5173\u95ED")), 12,
                    !bOn ? RGB(0xe6e9ef, 1.f) : MenuA2::InkMute, HalfW - 6.f, true, "Bold");

                // Right segment: On (ceramic white #F4F3EF bg + obsidian #0A0D13 bold ink!)
                const float OnX = SegX + 4.f + HalfW;
                if (bOn)
                {
                    BoxF(OnX, SegY + 2.f, HalfW, SegH - 4.f, MenuA2::InkPrimary, 1.f, 6);
                }
                SP.Text(OnX + HalfW * 0.5f, MidY, TourLoc::Pick(TEXT("On"), TEXT("\u5F00\u542F")), 12,
                    bOn ? MenuA2::Obsidian : MenuA2::InkMute, HalfW - 6.f, true, "Bold");
            }
            else if (D->Kind == EOptionKind::Slider && D->Max > D->Min)
            {
                // Machined [-] + Crimson progress bar + [+] + tabular value
                const double Frac = FMath::Clamp((NumericValue(M.Draft, Id) - D->Min) / (D->Max - D->Min), 0.0, 1.0);
                constexpr float TotalW = 286.f;
                const float CtrlX = ListX + ListW - TotalW - 14.f;
                const C BtnBdr = bFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2;

                StrokeBoxF(CtrlX, MidY - 13.f, 26.f, 26.f, MenuA2::Surface, 2.f, BtnBdr, 1.f, 5);
                SP.Text(CtrlX + 13.f, MidY, TEXT("\u2212"), 13, MenuA2::InkPrimary, 20.f, true, "Bold");

                const float BarX = CtrlX + 34.f;
                const float BarW = 148.f;
                BoxF(BarX, MidY - 3.f, BarW, 6.f, RGB(0xffffff, 0.14f), 1.f, 5);
                if (Frac > 0.002)
                {
                    BoxF(BarX, MidY - 3.f, FMath::Max(4.f, float(BarW * Frac)), 6.f, MenuA2::CrimsonHi, 1.f, 6);
                }
                BoxF(BarX + float(BarW * Frac) - 2.5f, MidY - 7.f, 5.f, 14.f, MenuA2::InkPrimary, 1.f, 7);

                const float PlusX = BarX + BarW + 8.f;
                StrokeBoxF(PlusX, MidY - 13.f, 26.f, 26.f, MenuA2::Surface, 2.f, BtnBdr, 1.f, 5);
                SP.Text(PlusX + 13.f, MidY, TEXT("+"), 13, MenuA2::InkPrimary, 20.f, true, "Bold");

                SP.Text(PlusX + 34.f, MidY, RowValue(Id), 12, MenuA2::InkPrimary, 66.f, false, "Bold", true);
            }
            else
            {
                // Choice machined < Value > stepper (avoid forced monospace on CJK strings like 轻度（自动恢复）).
                constexpr float StepW = 248.f;
                constexpr float StepH = 34.f;
                const float StepX = ListX + ListW - StepW - 14.f;
                StrokeBoxF(StepX, MidY - StepH * 0.5f, StepW, StepH, MenuA2::Surface, 2.f,
                    bFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, bFocused ? 1.3f : 1.f, 5);
                const C ArrCol = bFocused ? MenuA2::InkPrimary : MenuA2::InkSub;
                SP.Arrow(StepX + 16.f, MidY, -1, ArrCol);
                SP.Arrow(StepX + StepW - 16.f, MidY, 1, ArrCol);
                const FString ChoiceVal = RowValue(Id);
                SP.Text(StepX + StepW * 0.5f, MidY, ChoiceVal, 13, MenuA2::InkPrimary, StepW - 56.f, true, "Bold", !ContainsCjkText(ChoiceVal));
            }
        }

        // =====================================================================
        // RIGHT DYNAMIC CONTEXT INSPECTOR
        // =====================================================================
        {
            const float CardY = BodyTopY;
            const float CardH = IsDisplayDlss ? 286.f : 340.f;
            StrokeBoxF(InspX, CardY, InspW, CardH, MenuA2::CardBg, 2.f, MenuA2::Hairline, 1.f, 4);
            BoxF(InspX, CardY, InspW, 2.f, MenuA2::Brass, 0.f, 5);

            if (const FOptionDef* D = FindOption(M.SelectedId()))
            {
                FString SelReason;
                const bool SelAvail = RowAvailable(D->Id, &SelReason);

                const FString CatTag = bZh ? FString(CategoryName(ECategory(M.Category))) : FString(CategoryName(ECategory(M.Category))).ToUpper();
                SP.Text(InspX + 22.f, CardY + 24.f,
                    FString::Printf(TEXT("%s  \u00B7  %02d / %02d"), *CatTag, M.Selection + 1, M.RowCount()),
                    11, MenuA2::Brass, InspW - 44.f, false, "Bold", !ContainsCjkText(CatTag));
                SP.Text(InspX + 22.f, CardY + 54.f, OptionLabel(D->Id), 20, MenuA2::InkPrimary, InspW - 44.f, false, "Bold");

                const FSlateFontInfo DescFont = TourLoc::MakeSlateFont(12.5f, FName(TEXT("Regular")));
                const int32 MaxDescLines = IsDisplayDlss ? 3 : 5;
                const TArray<FString> DescLines = WrapDescriptionLines(OptionDescription(D->Id), Measure, DescFont, InspW - 44.f, MaxDescLines);
                float CurY = CardY + 84.f;
                for (const FString& Line : DescLines)
                {
                    SP.Text(InspX + 22.f, CurY, Line, 12, MenuA2::InkSub, InspW - 44.f, false, "Regular");
                    CurY += 21.f;
                }

                // Live Default Value + Optional Slider Range + Apply Mode Metadata Grid
                FTourSettings Defaults;
                ResetToDefaults(Defaults);
                const FString DefaultValStr = CleanValue(ValueText(Defaults, D->Id));
                const float MetaY = CardY + CardH - ((!SelAvail || (D->Id == ESettingId::Upscaler && !Caps.bDlssAvailable)) ? 104.f : 62.f);
                BoxF(InspX + 22.f, MetaY - 12.f, InspW - 44.f, 1.f, MenuA2::Hairline, 0.f, 5);
                if (D->Kind == EOptionKind::Slider && D->Max > D->Min)
                {
                    auto FormatSliderBound = [&](double BoundVal) -> FString
                    {
                        if (D->bPercent)
                        {
                            return FString::Printf(TEXT("%.0f%%"), BoundVal * 100.0);
                        }
                        if (D->Unit && *D->Unit)
                        {
                            return FString::Printf(TEXT("%+.0f %s"), BoundVal, D->Unit);
                        }
                        return FString::Printf(TEXT("%.2f"), BoundVal);
                    };
                    const FString RangeStr = FString::Printf(TEXT("%s \u2013 %s"),
                        *FormatSliderBound(D->Min), *FormatSliderBound(D->Max));

                    SP.Text(InspX + 22.f, MetaY + 4.f, TourLoc::Pick(TEXT("DEFAULT"), TEXT("\u9ED8\u8BA4\u503C")), 10, MenuA2::InkMute, 120.f, false, "Bold");
                    SP.Text(InspX + 22.f, MetaY + 24.f, DefaultValStr, 13, MenuA2::InkPrimary, 120.f, false, "Bold", !ContainsCjkText(DefaultValStr));

                    SP.Text(InspX + 150.f, MetaY + 4.f, TourLoc::Pick(TEXT("RANGE"), TEXT("\u8C03\u8282\u8303\u56F4")), 10, MenuA2::InkMute, 146.f, false, "Bold");
                    SP.Text(InspX + 150.f, MetaY + 24.f, RangeStr, 12, MenuA2::Brass, 146.f, false, "Bold", true);

                    SP.Text(InspX + 306.f, MetaY + 4.f, TourLoc::Pick(TEXT("APPLY"), TEXT("\u751F\u6548\u65F6\u673A")), 10, MenuA2::InkMute, 168.f, false, "Bold");
                    SP.Text(InspX + 306.f, MetaY + 24.f, SettingApplyBehaviorLabel(D->Id), 12, MenuA2::InkPrimary, 168.f, false, "Bold");
                }
                else
                {
                    SP.Text(InspX + 22.f, MetaY + 4.f, TourLoc::Pick(TEXT("DEFAULT VALUE"), TEXT("\u9ED8\u8BA4\u503C")), 10, MenuA2::InkMute, 200.f, false, "Bold");
                    SP.Text(InspX + 22.f, MetaY + 24.f, DefaultValStr, 13, MenuA2::InkPrimary, 210.f, false, "Bold", !ContainsCjkText(DefaultValStr));

                    SP.Text(InspX + 250.f, MetaY + 4.f, TourLoc::Pick(TEXT("APPLY BEHAVIOR"), TEXT("\u751F\u6548\u65F6\u673A")), 10, MenuA2::InkMute, 220.f, false, "Bold");
                    SP.Text(InspX + 250.f, MetaY + 24.f, SettingApplyBehaviorLabel(D->Id), 13, MenuA2::InkPrimary, 224.f, false, "Bold");
                }

                if (!SelAvail && !SelReason.IsEmpty())
                {
                    const float DepY = CardY + CardH - 52.f;
                    BoxF(InspX + 22.f, DepY, InspW - 44.f, 38.f, ScaleAlpha(MenuA2::WarnAmber, 0.11f), 2.f, 5);
                    BoxF(InspX + 22.f, DepY, 3.f, 38.f, MenuA2::WarnAmber, 0.f, 6);
                    SP.Text(InspX + 34.f, DepY + 19.f, SelReason, 11, RGB(0xe5c088, 1.f), InspW - 64.f, false, "Regular");
                }
                else if (D->Id == ESettingId::Upscaler && !Caps.bDlssAvailable && !SelReason.IsEmpty())
                {
                    const float DepY = CardY + CardH - 52.f;
                    BoxF(InspX + 22.f, DepY, InspW - 44.f, 38.f, ScaleAlpha(MenuA2::Brass, 0.10f), 2.f, 5);
                    BoxF(InspX + 22.f, DepY, 3.f, 38.f, MenuA2::Brass, 0.f, 6);
                    SP.Text(InspX + 34.f, DepY + 19.f, SelReason, 11, RGB(0xe5c088, 1.f), InspW - 64.f, false, "Regular");
                }
            }

            // LIVE RENDER PIPELINE CARD — STRICTLY ONLY ON DISPLAY & GRAPHICS (Category 2)! Zero prototype/example wording!
            if (IsDisplayDlss)
            {
                const float PipeY = CardY + CardH + 14.f;
                const float PipeH = 228.f;
                StrokeBoxF(InspX, PipeY, InspW, PipeH, RGB(0x0e131b, 0.92f), 2.f, MenuA2::Hairline, 1.f, 4);
                BoxF(InspX, PipeY, InspW, 2.f, MenuA2::Crimson, 0.f, 5);

                SP.Text(InspX + 22.f, PipeY + 24.f,
                    TourLoc::Pick(TEXT("LIVE PIPELINE"), TEXT("\u5B9E\u65F6\u6E32\u67D3\u7BA1\u7EBF")),
                    11, MenuA2::Brass, 160.f, false, "Bold");

                const FString LiveStatus = FormatLiveUpscaling(Car.LastUpscalingApply);
                const bool bDlssLive = Car.LastUpscalingApply.bDlssActive;
                StrokeBoxF(InspX + 188.f, PipeY + 12.f, InspW - 210.f, 24.f,
                    ScaleAlpha(MenuA2::OnlineEmerald, bDlssLive ? 0.16f : 0.08f), 2.f,
                    ScaleAlpha(MenuA2::OnlineEmerald, bDlssLive ? 0.45f : 0.24f), 1.f, 5);
                SP.Text(InspX + 188.f + (InspW - 210.f) * 0.5f, PipeY + 24.f, LiveStatus, 10,
                    bDlssLive ? MenuA2::EmeraldText : MenuA2::InkSub, InspW - 222.f, true, "Bold");

                BoxF(InspX + 22.f, PipeY + 46.f, InspW - 44.f, 1.f, MenuA2::Hairline, 0.f, 5);

                const TCHAR* PipeLabels[4] = {
                    TourLoc::Pick(TEXT("Upscaler"), TEXT("\u8D85\u5206\u6A21\u5F0F")),
                    TourLoc::Pick(TEXT("NVIDIA Reflex"), TEXT("NVIDIA Reflex \u4F4E\u5EF6\u8FDF")),
                    TourLoc::Pick(TEXT("Ray Reconstruction"), TEXT("DLSS \u5149\u7EBF\u91CD\u5EFA (RR)")),
                    TourLoc::Pick(TEXT("Frame Generation"), TEXT("DLSS \u5E27\u751F\u6210 (FG)"))
                };
                for (int32 T = 0; T < 4; ++T)
                {
                    const ESettingId Tid = UpscaleIds[T];
                    const float RY = PipeY + 68.f + float(T) * 38.f;
                    FString TReason;
                    const bool TAvail = RowAvailable(Tid, &TReason);
                    const bool TActive = (Tid == ESettingId::Upscaler && IsDlssUpscaler(M.Draft.Upscaler)) ||
                        (Tid == ESettingId::Reflex && M.Draft.bReflex) ||
                        (Tid == ESettingId::RayReconstruction && M.Draft.bRayReconstruction) ||
                        (Tid == ESettingId::FrameGeneration && M.Draft.FrameGeneration >= 2);
                    SP.Text(InspX + 22.f, RY, PipeLabels[T], 12, TAvail ? MenuA2::InkSub : MenuA2::InkMute, 220.f, false, "Regular");
                    const FString ValText = !TAvail
                        ? FString(TourLoc::Pick(TEXT("Locked"), TEXT("\u5DF2\u9501\u5B9A")))
                        : CleanValue(ValueText(M.Draft, Tid));
                    SP.Text(InspX + 260.f, RY, ValText, 12,
                        !TAvail ? MenuA2::WarnAmber : (TActive ? MenuA2::EmeraldText : MenuA2::InkPrimary), 214.f, false, "Bold");
                    if (T < 3) BoxF(InspX + 22.f, RY + 19.f, InspW - 44.f, 1.f, RGB(0xffffff, 0.06f), 0.f, 5);
                }
            }

            // Live Status / Save Hint
            const bool StatusWarn = Car.SettingsStatus.StartsWith(TEXT("Save failed")) || Car.SettingsStatus.Contains(TEXT("Unavailable")) ||
                Car.SettingsStatus.Contains(TEXT("Requires")) || Car.SettingsStatus.Contains(TEXT("Disabled")) ||
                Car.SettingsStatus.StartsWith(TEXT("\u4FDD\u5B58\u5931\u8D25")) || Car.SettingsStatus.Contains(TEXT("\u4E0D\u53EF\u7528")) ||
                Car.SettingsStatus.Contains(TEXT("\u4E0D\u652F\u6301")) || Car.SettingsStatus.Contains(TEXT("\u9700\u8981"));
            const C StatusCol = Car.SettingsStatus.IsEmpty() ? MenuA2::InkMute : (StatusWarn ? MenuA2::WarnAmber : MenuA2::EmeraldText);
            const FString DefaultHint = TourInput::SettingsDefaultHint(M.bDirty, InputDev);
            SP.Text(InspX, 742.f, Car.SettingsStatus.IsEmpty() ? DefaultHint : Car.SettingsStatus, 12, StatusCol, InspW, false, "Regular");
        }

        // Bottom Settings Action Bar (Reset Defaults left, Apply & Save right) — strictly hidden on Credits!
        BoxF(W.X, 774.f, W.W, 1.f, MenuA2::Hairline, 0.f, 4);
        const FArea RB = SettingsResetBtnArea(bInMenu);
        const FArea AB = SettingsApplyBtnArea(bInMenu);
        const bool bResetFocused = bZoneAct && M.ActionButton == ESettingsActionButton::ResetDefaults;
        const bool bApplyFocused = bZoneAct && M.ActionButton == ESettingsActionButton::ApplyAndSave;

        StrokeBoxF(RB.X, RB.Y, RB.W, RB.H, bResetFocused ? MenuA2::SurfaceActive : MenuA2::Surface, 2.f,
            bResetFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, bResetFocused ? 1.4f : 1.f, 5);
        const TourInput::FPromptItem ResetItem{
            bPad ? ETourGlyph::PadX : ETourGlyph::KeyR,
            ETourGlyph::Count,
            TourLoc::Pick(TEXT("Reset Defaults"), TEXT("\u6062\u590D\u9ED8\u8BA4")),
            false
        };
        TourInput::DrawPromptStripSlate(*this, MakeArrayView(&ResetItem, 1),
            RB.X + 10.f, RB.Y + RB.H * 0.5f, RB.W - 20.f,
            bResetFocused ? MenuA2::InkPrimary : MenuA2::InkSub, 12.f, 0.82f, 0.f, true, false, 6);

        if (M.bDirty)
        {
            if (bApplyFocused)
            {
                StrokeBoxF(AB.X - 2.f, AB.Y - 2.f, AB.W + 4.f, AB.H + 4.f, FLinearColor::Transparent, 2.f, MenuA2::InkPrimary, 1.5f, 5);
            }
            GradientBox(AB.X, AB.Y, AB.W, AB.H, {
                FSlateGradientStop(FVector2D(0.0, 0.0), MenuA2::CrimsonHi),
                FSlateGradientStop(FVector2D(0.0, 1.0), MenuA2::Crimson)
            }, Orient_Horizontal, 2.f, 5);
            BoxF(AB.X + 1.f, AB.Y + 1.f, AB.W - 2.f, 1.f, RGB(0xffffff, 0.28f), 0.f, 6);
            const ETourGlyph ApplyGlyph = bApplyFocused
                ? (bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter)
                : (bPad ? ETourGlyph::PadY : ETourGlyph::KeyF);
            const TourInput::FPromptItem ApplyItem{
                ApplyGlyph,
                ETourGlyph::Count,
                TourLoc::Pick(TEXT("Apply & Save"), TEXT("\u5E94\u7528\u5E76\u4FDD\u5B58")),
                false
            };
            TourInput::DrawPromptStripSlate(*this, MakeArrayView(&ApplyItem, 1),
                AB.X + 10.f, AB.Y + AB.H * 0.5f, AB.W - 20.f,
                RGB(0xffffff, 1.f), 12.5f, 0.84f, 0.f, true, true, 7);
        }
        else
        {
            StrokeBoxF(AB.X, AB.Y, AB.W, AB.H, RGB(0x0d121a, 0.72f), 2.f, MenuA2::Hairline, 1.f, 5);
            SP.Text(AB.X + AB.W * 0.5f, AB.Y + AB.H * 0.5f,
                TourLoc::Pick(TEXT("SAVED"), TEXT("\u5DF2\u4FDD\u5B58")),
                12, MenuA2::InkMute, AB.W - 16.f, true, "Bold");
        }
    }

    // 4. Bottom Single-Device Input Footer
    const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildSettingsFooterItems(
        bInMenu, IsCredits, InputDev, IsBindings, M.BindingsTab == TourBindings::EBindingViewTab::Gamepad);
    TourInput::DrawPromptStripSlate(*this, FooterItems, W.X, 868.f, W.W - 160.f, MenuA2::InkSub, 11.5f, 0.84f, 20.f, false, false, 6);

    const bool bBackFocused = bZoneAct && M.ActionButton == ESettingsActionButton::Back;
    if (bBackFocused)
    {
        StrokeBoxF(W.X + W.W - 146.f, 852.f, 146.f, 32.f, MenuA2::SurfaceActive, 2.f, MenuA2::CrimsonHi, 1.2f, 5);
    }
    const TourInput::FPromptItem BackItem{
        bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc,
        ETourGlyph::Count,
        TourLoc::Pick(TEXT("Back"), TEXT("\u8FD4\u56DE")),
        false
    };
    TourInput::DrawPromptStripSlate(*this, MakeArrayView(&BackItem, 1),
        W.X + W.W - 142.f, 868.f, 138.f,
        bBackFocused ? MenuA2::InkPrimary : MenuA2::InkSub, 11.5f, 0.84f, 0.f, true, false, 6);
}
}
