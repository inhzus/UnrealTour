#include "TourDisplayInternal.h"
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
        case ESettingId::Hud:               return Draft.bHud;
        case ESettingId::ProximityRadar:    return Draft.bShowProximityRadar;
        case ESettingId::ManualCooldownLap: return Draft.bManualCooldownLap;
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
    const bool IsCredits = (M.Category == int(ECategory::Credits));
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

    // 2. Single-Row Horizontal LT/RT 6-Category Tab Bar (Y = 100..146; zero double-left-sidebar squeeze!)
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
    // 3A. CREDITS TAB (Category 5): All 6 TourCredits.inl rows in 2x3 grid;
    //     Right inspector & Reset Defaults / Apply & Save buttons COMPLETELY HIDDEN!
    // =========================================================================
    if (IsCredits)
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
                // Choice machined < Value > stepper
                constexpr float StepW = 248.f;
                constexpr float StepH = 34.f;
                const float StepX = ListX + ListW - StepW - 14.f;
                StrokeBoxF(StepX, MidY - StepH * 0.5f, StepW, StepH, MenuA2::Surface, 2.f,
                    bFocused ? MenuA2::CrimsonHi : MenuA2::Hairline2, bFocused ? 1.3f : 1.f, 5);
                const C ArrCol = bFocused ? MenuA2::InkPrimary : MenuA2::InkSub;
                SP.Arrow(StepX + 16.f, MidY, -1, ArrCol);
                SP.Arrow(StepX + StepW - 16.f, MidY, 1, ArrCol);
                SP.Text(StepX + StepW * 0.5f, MidY, RowValue(Id), 13, MenuA2::InkPrimary, StepW - 56.f, true, "Bold", true);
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
                    11, MenuA2::Brass, InspW - 44.f, false, "Bold", true);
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

                // Live Default Value + Apply Mode Metadata Grid
                FTourSettings Defaults;
                ResetToDefaults(Defaults);
                const FString DefaultValStr = CleanValue(ValueText(Defaults, D->Id));
                const float MetaY = CardY + CardH - ((!SelAvail || (D->Id == ESettingId::Upscaler && !Caps.bDlssAvailable)) ? 104.f : 62.f);
                BoxF(InspX + 22.f, MetaY - 12.f, InspW - 44.f, 1.f, MenuA2::Hairline, 0.f, 5);
                SP.Text(InspX + 22.f, MetaY + 4.f, TourLoc::Pick(TEXT("DEFAULT VALUE"), TEXT("\u9ED8\u8BA4\u503C")), 10, MenuA2::InkMute, 200.f, false, "Bold");
                SP.Text(InspX + 22.f, MetaY + 24.f, DefaultValStr, 13, MenuA2::InkPrimary, 210.f, false, "Bold", true);

                SP.Text(InspX + 250.f, MetaY + 4.f, TourLoc::Pick(TEXT("APPLY BEHAVIOR"), TEXT("\u751F\u6548\u65F6\u673A")), 10, MenuA2::InkMute, 220.f, false, "Bold");
                SP.Text(InspX + 250.f, MetaY + 24.f, SettingApplyBehaviorLabel(D->Id), 13, MenuA2::InkPrimary, 224.f, false, "Bold");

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
    const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildSettingsFooterItems(bInMenu, IsCredits, InputDev);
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
