#include "TourSlateRaceResults.h"
#include "TourDisplayInternal.h"
#include "../TourMode.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourInputGlyphs.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourRaceResults
{
namespace
{
    uint64 GLastClickFrame = 0;
    FVector2D GLastPointerSlate = FVector2D::ZeroVector;
    bool GHasPointerSample = false;

    FString FormatClockMs(double Seconds)
    {
        if (!FMath::IsFinite(Seconds) || Seconds <= 0.001)
        {
            return FString(TEXT("\u2014"));
        }
        const int64 TotalMs = FMath::Max<int64>(1, FMath::RoundToInt64(Seconds * 1000.0));
        const int64 Ms = TotalMs % 1000;
        const int64 TotalSec = TotalMs / 1000;
        const int64 Sec = TotalSec % 60;
        const int64 TotalMin = TotalSec / 60;
        const int64 Min = TotalMin % 60;
        const int64 Hours = TotalMin / 60;
        if (Hours > 0)
        {
            return FString::Printf(TEXT("%lld:%02lld:%02lld.%03lld"), Hours, Min, Sec, Ms);
        }
        return FString::Printf(TEXT("%lld:%02lld.%03lld"), Min, Sec, Ms);
    }

    FString CircuitSubtitleName(TourTrackRegistry::ETourCircuitId CircuitId)
    {
        const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(CircuitId);
        if (TourLoc::IsChinese())
        {
            if (Desc.ShortNameZh && *Desc.ShortNameZh)
            {
                return FString(Desc.ShortNameZh);
            }
            if (Desc.ShortName && *Desc.ShortName)
            {
                return FString(Desc.ShortName);
            }
            return FString(TEXT("\u8D5B\u9053"));
        }
        const TCHAR* Raw = (Desc.ShortName && *Desc.ShortName)
            ? Desc.ShortName
            : ((Desc.DisplayName && *Desc.DisplayName) ? Desc.DisplayName : TEXT("CIRCUIT"));
        return FString(Raw).ToUpper();
    }

    FString VehicleSubtitleName(const TourVehicleRegistry::FVehicleEntry& Vehicle)
    {
        if (Vehicle.HudModelLabel && *Vehicle.HudModelLabel)
        {
            return FString(Vehicle.HudModelLabel).ToUpper();
        }
        if (Vehicle.HeroTitle && *Vehicle.HeroTitle)
        {
            return FString(Vehicle.HeroTitle).ToUpper();
        }
        if (Vehicle.DisplayName && *Vehicle.DisplayName)
        {
            return FString(Vehicle.DisplayName).ToUpper();
        }
        return FString(TEXT("SU7 ULTRA"));
    }

    bool ActivateButtonDeduped(ATourDriver& Car, EButton Button)
    {
        if (!Car.IsRaceResultsInteractive()) return false;
        if (GLastClickFrame > 0 && GFrameCounter <= GLastClickFrame + 1) return true;
        GLastClickFrame = GFrameCounter;
        Car.SetRaceResultsFocusIndex(int32(Button));
        Car.TriggerRaceResultsAction(Button == EButton::RaceAgain
            ? TourRace::ERaceResultsAction::RaceAgain
            : TourRace::ERaceResultsAction::ReturnToMenu);
        return true;
    }

    void DrawResultsTable(
        const TourUI::FPanel& P,
        const TArray<TourRace::FCarRaceResult>& Results,
        bool bSpectate,
        TourTrackRegistry::ETourCircuitId CircuitId,
        int32 LapCount,
        const TourVehicleRegistry::FVehicleEntry& Vehicle,
        int32 FocusedButtonIndex,
        float ScrimAlpha = 0.64f,
        float CardAlpha = 1.0f,
        float CardSlideYPx = 0.0f,
        ETourWeather Weather = ETourWeather::Clear,
        const double* BestSectorsPtr = nullptr,
        const TourRaceRules::FCarPenaltyLedger* StewardLedger = nullptr)
    {
        using namespace TourUI;
        constexpr int32 BaseDepth = 14;
        constexpr float K = TourHudLayout::DesignToSlate;
        const ETourInputDevice InputDev = TourInput::GetActiveDevice();
        const bool bPad = (InputDev == ETourInputDevice::Gamepad);

        const TourRace::FCarRaceResult* RefRow = Results.IsEmpty() ? nullptr : &Results[0];
        if (!bSpectate)
        {
            for (const TourRace::FCarRaceResult& Row : Results)
            {
                if (Row.bIsPlayer)
                {
                    RefRow = &Row;
                    break;
                }
            }
        }

        const int32 PlayerRank = RefRow ? FMath::Max(1, RefRow->FinalPosition) : 1;
        const double HeaderTotalTimeS = RefRow ? RefRow->AdjustedTotalTimeS : 0.0;
        const bool bShowCleanBadge = (RefRow != nullptr) && RefRow->bCleanRace && (RefRow->TotalPenaltyS <= 0.05);

        // 1. Full-viewport obsidian scrim covering the entire 9-anchor viewport (ZERO SBackgroundBlur).
        if (ScrimAlpha > 0.002f)
        {
            const FPanel ScrimP = P.WithHudAnchor(EHudAnchor::TopLeft);
            const float FullW = FMath::Max(TourHudLayout::DesignRefW, P.HudLayout.DesignW);
            const float FullH = FMath::Max(TourHudLayout::DesignRefH, P.HudLayout.DesignH);
            ScrimP.HudBox(0.f, 0.f, FullW, FullH,
                RGB(0x06080d, FMath::Clamp(ScrimAlpha, 0.f, 1.f)), BaseDepth);
        }
        if (CardAlpha <= 0.002f)
        {
            return;
        }
        const TourUI::FPanel CardP = P.WithHudAnchor(EHudAnchor::MiddleCenter).WithOpacityOffset(CardAlpha, CardSlideYPx);

        // 2. Centered Scheme A2 Race Classification Sheet (deep obsidian #121721 + brass/crimson hierarchy).
        const float CX = CardDesignX;
        const float CY = CardDesignY;
        const float CW = CardDesignW;
        const float CH = CardDesignH;

        const C CardFill    = MenuA2::ModalBg;        // #121721 @ 0.98
        const C BandFill    = MenuA2::Surface;        // #121720
        const C CardBorder  = MenuA2::Hairline2;
        const C DividerCol  = MenuA2::Hairline;
        const C RowDivCol   = RGB(0xffffff, 0.055f);
        const C VioletFL    = RGB(0xc084fc, 1.f);

        FPanel::FScopedClip Clip(CardP, CX, CY, CW, CH);
        CardP.HudBox(CX, CY, CW, CH, CardFill, BaseDepth + 1);
        CardP.HudBox(CX, CY, CW, HeaderDesignH, BandFill, BaseDepth + 1);
        CardP.HudRuleH(CX, CY + CH - 1.f, CW, CardBorder, BaseDepth + 2);
        CardP.HudRuleV(CX, CY, CH, CardBorder, BaseDepth + 2);
        CardP.HudRuleV(CX + CW - 1.f, CY, CH, CardBorder, BaseDepth + 2);

        // 3. Header Band (Y = 196..312, H = 116 px) — champagne brass for P1, anodized crimson for P2-P3.
        const C TopRuleCol = (!bSpectate && PlayerRank == 1)
            ? MenuA2::Brass
            : ((!bSpectate && PlayerRank <= 3) ? MenuA2::Crimson : MenuA2::Hairline2);
        CardP.HudBox(CX, CY, CW, 2.f, TopRuleCol, BaseDepth + 2);
        CardP.HudBox(CX + 28.f, CY + 22.f, 40.f, 3.f,
            (!bSpectate && PlayerRank == 1) ? MenuA2::Brass : MenuA2::Crimson, BaseDepth + 2);

        const FString Headline = FormatHeadline(bSpectate, PlayerRank);
        const C HeadlineCol = (!bSpectate && PlayerRank == 1) ? MenuA2::Brass : MenuA2::InkPrimary;
        CardP.HudText(CX + 28.f, CY + 66.f, Headline, 34.f, HeadlineCol, -1,
            "Bold", false, BaseDepth + 3, 560.f, 22.f);

        // Right-aligned Clean Race badge (MenuA2 Emerald, 0-2 px) + Total Race Time.
        const float RightEdgeX = CX + CW - 28.f; // 1452
        float TimeRightX = RightEdgeX;
        if (bShowCleanBadge)
        {
            const float BadgeW = 142.f;
            const float BadgeH = 28.f;
            const float BadgeX = RightEdgeX - BadgeW; // 1310
            const float BadgeY = CY + 36.f;
            CardP.HudBox(BadgeX, BadgeY, BadgeW, BadgeH, ScaleAlpha(MenuA2::OnlineEmerald, 0.14f), BaseDepth + 2);
            CardP.HudBox(BadgeX, BadgeY, 2.f, BadgeH, MenuA2::OnlineEmerald, BaseDepth + 3);
            CardP.HudRuleH(BadgeX, BadgeY, BadgeW, ScaleAlpha(MenuA2::OnlineEmerald, 0.45f), BaseDepth + 3);
            CardP.HudRuleH(BadgeX, BadgeY + BadgeH - 1.f, BadgeW, ScaleAlpha(MenuA2::OnlineEmerald, 0.45f), BaseDepth + 3);
            CardP.HudRuleV(BadgeX + BadgeW - 1.f, BadgeY, BadgeH, ScaleAlpha(MenuA2::OnlineEmerald, 0.45f), BaseDepth + 3);
            CardP.HudText(BadgeX + BadgeW * 0.5f + 1.f, BadgeY + 19.f, CleanRaceBadgeLabel(), 11.5f, MenuA2::EmeraldText,
                0, "Bold", false, BaseDepth + 3, BadgeW - 12.f, 9.5f);
            TimeRightX = BadgeX - 24.f; // 1286
        }

        CardP.HudText(TimeRightX, CY + 38.f, TotalTimeLabel(), 11.f, MenuA2::Brass, +1, "Bold", false, BaseDepth + 3, 180.f, 9.f);
        CardP.HudText(TimeRightX, CY + 66.f, FormatTotalTime(HeaderTotalTimeS), 25.f, MenuA2::InkPrimary, +1, "Bold", true, BaseDepth + 3, 220.f, 16.f);

        const FString Subtitle = TourUI::FormatRaceResultsSubtitleWithWeather(CircuitId, LapCount, Vehicle, bSpectate, Weather);
        CardP.HudText(CX + 28.f, CY + 97.f, Subtitle, 13.f, MenuA2::InkSub, -1, "Regular", false, BaseDepth + 3, CW - 56.f, 10.f);

        CardP.HudRuleH(CX, ColHeaderDesignY, CW, DividerCol, BaseDepth + 2);

        // 4. Column Header Band (Y = 312..348, H = 36 px).
        CardP.HudBox(CX, ColHeaderDesignY + 1.f, CW, ColHeaderDesignH - 2.f, MenuA2::Surface2, BaseDepth + 2);
        const float ColHdrBaseY = ColHeaderDesignY + 23.5f;
        const C ColHdrCol = MenuA2::InkMute;
        CardP.HudText(ColPosX + ColPosW * 0.5f, ColHdrBaseY, ColumnHeaderPos(), 11.5f, ColHdrCol, 0, "Bold", false, BaseDepth + 3, ColPosW, 9.f);
        CardP.HudText(ColDriverX, ColHdrBaseY, ColumnHeaderDriver(), 11.5f, ColHdrCol, -1, "Bold", false, BaseDepth + 3, ColDriverW, 9.f);
        CardP.HudText(ColTimeX + ColTimeW - 8.f, ColHdrBaseY, ColumnHeaderTime(), 11.5f, ColHdrCol, +1, "Bold", false, BaseDepth + 3, ColTimeW - 8.f, 9.f);
        CardP.HudText(ColPenaltyX + ColPenaltyW * 0.5f, ColHdrBaseY, ColumnHeaderPenalty(), 11.5f, ColHdrCol, 0, "Bold", false, BaseDepth + 3, ColPenaltyW, 9.f);
        CardP.HudText(ColBestLapX + ColBestLapW - 8.f, ColHdrBaseY, ColumnHeaderBestLap(), 11.5f, ColHdrCol, +1, "Bold", false, BaseDepth + 3, ColBestLapW - 8.f, 9.f);

        CardP.HudRuleH(CX, TableDesignY, CW, DividerCol, BaseDepth + 2);

        // 5. P1..P8 Classification Table Rows (Y = 348..732, 8 x 48 px).
        const int32 ShowCount = FMath::Min(Results.Num(), MaxVisibleRows);
        for (int32 I = 0; I < ShowCount; ++I)
        {
            const TourRace::FCarRaceResult& Row = Results[I];
            const FTourHudRect R = ComputeRowRectDesign(I);
            const float RowBaseY = R.Y + 30.5f;
            const bool bPlayer = Row.bIsPlayer;

            if (bPlayer)
            {
                CardP.HudBox(R.X, R.Y, R.W, R.H, ScaleAlpha(MenuA2::Brass, 0.11f), BaseDepth + 2);
                CardP.HudBox(R.X, R.Y, 3.f, R.H, MenuA2::Crimson, BaseDepth + 4);
                CardP.HudRuleH(R.X, R.Y, R.W, ScaleAlpha(MenuA2::Brass, 0.34f), BaseDepth + 3);
                CardP.HudRuleH(R.X, R.Y + R.H - 1.f, R.W, ScaleAlpha(MenuA2::Brass, 0.34f), BaseDepth + 3);
            }
            else if ((I % 2) == 1)
            {
                CardP.HudBox(R.X, R.Y, R.W, R.H, RGB(0xffffff, 0.022f), BaseDepth + 2);
            }
            if (!bPlayer && I + 1 < ShowCount)
            {
                CardP.HudRuleH(R.X + 16.f, R.Y + R.H - 1.f, R.W - 32.f, RowDivCol, BaseDepth + 2);
            }

            // Column 1: POS
            const C PosCol = bPlayer ? MenuA2::Brass : (Row.FinalPosition == 1 ? MenuA2::InkPrimary : MenuA2::InkSub);
            CardP.HudText(ColPosX + ColPosW * 0.5f, RowBaseY, FString::FromInt(Row.FinalPosition),
                17.f, PosCol, 0, "Bold", true, BaseDepth + 3, ColPosW - 8.f, 12.f);

            // Column 2: 4 px brand color bar + monospace vehicle tag [SU7]/[HUR]/[992] + driver name
            const C BrandAccent = (Row.HudAccentColor.A > 0.01f) ? Row.HudAccentColor : Row.Identity.AccentColor;
            CardP.HudBox(ColDriverX, R.Y + 11.f, 4.f, 26.f, BrandAccent, BaseDepth + 3);

            const FString TagText = !Row.HudShortTag.IsEmpty()
                ? Row.HudShortTag
                : FString(TourVehicleRegistry::GetVehicleSpec(Row.VehicleId).HudShortTag);
            const float TagX = ColDriverX + 14.f;
            const float TagY = R.Y + 12.f;
            const float TagW = 54.f;
            const float TagH = 24.f;
            CardP.HudBox(TagX, TagY, TagW, TagH, ScaleAlpha(BrandAccent, bPlayer ? 0.20f : 0.12f), BaseDepth + 3);
            CardP.HudRuleH(TagX, TagY, TagW, ScaleAlpha(BrandAccent, 0.42f), BaseDepth + 4);
            CardP.HudRuleH(TagX, TagY + TagH - 1.f, TagW, ScaleAlpha(BrandAccent, 0.42f), BaseDepth + 4);
            CardP.HudText(TagX + TagW * 0.5f, R.Y + 29.f, TagText, 12.f, TintPaperWithAccent(BrandAccent, 0.22f),
                0, "Bold", true, BaseDepth + 4, TagW - 6.f, 9.5f);

            const FString DriverName = FormatDriverDisplayName(Row);
            const C NameCol = bPlayer ? MenuA2::InkPrimary : MenuA2::InkPrimary;
            CardP.HudText(ColDriverX + 82.f, RowBaseY, DriverName, 16.f, NameCol, -1,
                bPlayer ? "Bold" : "Regular", false, BaseDepth + 3, ColDriverW - 90.f, 11.5f);

            // Column 3: TIME / GAP
            const FString TimeOrGap = FormatGapToWinner(Row);
            const C TimeCol = bPlayer ? MenuA2::Brass : (Row.FinalPosition == 1 ? MenuA2::InkPrimary : MenuA2::InkSub);
            CardP.HudText(ColTimeX + ColTimeW - 8.f, RowBaseY, TimeOrGap, 15.5f, TimeCol, +1, "Bold", true, BaseDepth + 3, ColTimeW - 14.f, 11.f);

            // Column 4: PENALTY (warm amber +3.0s pill if > 0.05 s, muted — if clean)
            const FString PenText = FormatPenalty(Row.TotalPenaltyS);
            if (Row.TotalPenaltyS > 0.05)
            {
                const float PillW = 80.f;
                const float PillH = 24.f;
                const float PillX = ColPenaltyX + (ColPenaltyW - PillW) * 0.5f;
                const float PillY = R.Y + 12.f;
                CardP.HudBox(PillX, PillY, PillW, PillH, ScaleAlpha(MenuA2::WarnAmber, 0.16f), BaseDepth + 3);
                CardP.HudRuleH(PillX, PillY, PillW, ScaleAlpha(MenuA2::WarnAmber, 0.55f), BaseDepth + 4);
                CardP.HudRuleH(PillX, PillY + PillH - 1.f, PillW, ScaleAlpha(MenuA2::WarnAmber, 0.55f), BaseDepth + 4);
                CardP.HudRuleV(PillX, PillY, PillH, ScaleAlpha(MenuA2::WarnAmber, 0.55f), BaseDepth + 4);
                CardP.HudRuleV(PillX + PillW - 1.f, PillY, PillH, ScaleAlpha(MenuA2::WarnAmber, 0.55f), BaseDepth + 4);
                CardP.HudText(ColPenaltyX + ColPenaltyW * 0.5f, R.Y + 29.f, PenText, 12.5f, MenuA2::WarnAmber,
                    0, "Bold", true, BaseDepth + 4, PillW - 8.f, 9.5f);
            }
            else
            {
                CardP.HudText(ColPenaltyX + ColPenaltyW * 0.5f, RowBaseY, PenText, 15.f, ScaleAlpha(MenuA2::InkMute, 0.65f),
                    0, "Regular", false, BaseDepth + 3, ColPenaltyW - 12.f, 11.f);
            }

            // Column 5: BEST LAP (violet #C084FC + FL micro-tag for overall Fastest Clean Lap)
            const FString BestLapText = FormatBestLap(Row.BestCleanLapS);
            if (Row.bHasFastestLap && Row.BestCleanLapS > 0.01)
            {
                const float FlW = 28.f;
                const float FlH = 18.f;
                const float FlX = ColBestLapX + 2.f;
                const float FlY = R.Y + 15.f;
                CardP.HudBox(FlX, FlY, FlW, FlH, ScaleAlpha(VioletFL, 0.22f), BaseDepth + 3);
                CardP.HudRuleH(FlX, FlY, FlW, ScaleAlpha(VioletFL, 0.72f), BaseDepth + 4);
                CardP.HudRuleH(FlX, FlY + FlH - 1.f, FlW, ScaleAlpha(VioletFL, 0.72f), BaseDepth + 4);
                CardP.HudText(FlX + FlW * 0.5f, R.Y + 28.5f, TEXT("FL"), 10.f, VioletFL, 0, "Bold", false, BaseDepth + 4, FlW - 4.f, 8.f);

                CardP.HudText(ColBestLapX + ColBestLapW - 8.f, RowBaseY, BestLapText, 15.f, VioletFL,
                    +1, "Bold", true, BaseDepth + 3, ColBestLapW - 40.f, 11.f);
            }
            else
            {
                const C BestCol = (Row.BestCleanLapS > 0.01)
                    ? (bPlayer ? MenuA2::InkPrimary : MenuA2::InkSub)
                    : ScaleAlpha(MenuA2::InkMute, 0.65f);
                CardP.HudText(ColBestLapX + ColBestLapW - 8.f, RowBaseY, BestLapText, 15.f, BestCol,
                    +1, Row.BestCleanLapS > 0.01 ? "Bold" : "Regular", true, BaseDepth + 3, ColBestLapW - 12.f, 11.f);
            }
        }

        // 5b. Telemetry & Steward Archive Band (Y = 732..766, H = 34 px): S1/S2/S3 best sectors + penalty reasons.
        CardP.HudRuleH(CX, ArchiveStripDesignY, CW, DividerCol, BaseDepth + 2);
        CardP.HudBox(CX, ArchiveStripDesignY + 1.f, CW, ArchiveStripDesignH - 1.f, MenuA2::Surface, BaseDepth + 2);
        const float ArchBaseY = ArchiveStripDesignY + 22.f;

        const double SafeSectors[3] = {
            BestSectorsPtr ? BestSectorsPtr[0] : 0.0,
            BestSectorsPtr ? BestSectorsPtr[1] : 0.0,
            BestSectorsPtr ? BestSectorsPtr[2] : 0.0
        };
        const FString SectorLine = FormatRaceResultsBestSectorsLine(SafeSectors);
        CardP.HudText(CX + 28.f, ArchBaseY, SectorLine, 12.5f, MenuA2::InkSub, -1, "Bold", false, BaseDepth + 3, 520.f, 10.f);

        const FRaceResultsStewardSummary StewardSum = EvaluateRaceResultsStewardSummary(StewardLedger, RefRow);
        CardP.HudText(CX + CW - 28.f, ArchBaseY, StewardSum.SummaryText, 12.5f, StewardSum.AccentColor, +1, "Bold", false, BaseDepth + 3, 460.f, 10.f);

        // 6. Primary Action Buttons Band (Y = 766..840) — Scheme A2 2 px architectural machined buttons (zero 10 px pills).
        CardP.HudRuleH(CX, ArchiveStripDesignY + ArchiveStripDesignH, CW, DividerCol, BaseDepth + 2);
        const int32 ActiveBtn = TourMenu::WrapIndex(FocusedButtonIndex, ButtonCount);

        for (int32 B = 0; B < ButtonCount; ++B)
        {
            const EButton Btn = EButton(B);
            const FTourHudRect BR = ComputeButtonRectDesign(Btn);
            const bool bFocused = (B == ActiveBtn);

            const C TextCol = bFocused ? MenuA2::InkPrimary : MenuA2::InkSub;
            if (bFocused)
            {
                CardP.GradientBox(BR.X * K, BR.Y * K, BR.W * K, BR.H * K, {
                    FSlateGradientStop(FVector2D(0.0, 0.0), MenuA2::CrimsonHi),
                    FSlateGradientStop(FVector2D(0.0, 1.0), MenuA2::Crimson)
                }, Orient_Horizontal, 2.f, BaseDepth + 2);
                CardP.HudBox(BR.X + 1.f, BR.Y + 1.f, BR.W - 2.f, 1.f, RGB(0xffffff, 0.25f), BaseDepth + 3);
            }
            else
            {
                CardP.StrokeBoxF(BR.X * K, BR.Y * K, BR.W * K, BR.H * K,
                    MenuA2::Surface, 2.f, MenuA2::Hairline2, 1.f, BaseDepth + 2);
            }

            const ETourGlyph Glyph = (Btn == EButton::RaceAgain)
                ? (bPad ? ETourGlyph::PadA : ETourGlyph::KeyEnter)
                : (bPad ? ETourGlyph::PadB : ETourGlyph::KeyEsc);
            const TourInput::FPromptItem BtnPrompt{
                Glyph,
                ETourGlyph::Count,
                ButtonLabel(Btn),
                false
            };
            TourInput::DrawPromptStripSlate(
                CardP,
                MakeArrayView(&BtnPrompt, 1),
                (BR.X + 16.f) * K,
                (BR.Y + BR.H * 0.5f) * K,
                (BR.W - 32.f) * K,
                TextCol,
                14.f,
                bPad ? 0.94f : 0.86f,
                0.f,
                true,
                bFocused,
                BaseDepth + 4);
        }

        // 7. Footer Single-Device Graphic Glyph Bar (Y = 840..884, H = 44 px).
        CardP.HudRuleH(CX, FooterDesignY, CW, DividerCol, BaseDepth + 2);
        CardP.HudBox(CX, FooterDesignY + 1.f, CW, FooterDesignH - 1.f, MenuA2::Obsidian, BaseDepth + 2);
        const TArray<TourInput::FPromptItem> FooterItems = TourInput::BuildRaceResultsFooterItems(InputDev);
        TourInput::DrawPromptStripSlate(
            CardP,
            FooterItems,
            (CX + 24.f) * K,
            (FooterDesignY + FooterDesignH * 0.5f) * K,
            (CW - 48.f) * K,
            MenuA2::InkSub,
            10.5f,
            0.84f,
            24.f,
            true,
            false,
            BaseDepth + 3);
    }
}

FString FormatHeadline(bool bSpectate, int32 PlayerRank)
{
    if (bSpectate)
    {
        return TourLoc::Pick(TEXT("RACE COMPLETE"), TEXT("\u6BD4\u8D5B\u7ED3\u675F"));
    }
    const int32 Rank = FMath::Max(1, PlayerRank);
    if (Rank == 1)
    {
        return TourLoc::Pick(
            TEXT("P1  \u00B7  VICTORY"),
            TEXT("\u7B2C 1 \u540D  \u00B7  \u593A\u51A0"));
    }
    if (Rank <= 3)
    {
        return TourLoc::IsChinese()
            ? FString::Printf(TEXT("\u7B2C %d \u540D  \u00B7  \u9886\u5956\u53F0"), Rank)
            : FString::Printf(TEXT("P%d  \u00B7  PODIUM"), Rank);
    }
    return TourLoc::IsChinese()
        ? FString::Printf(TEXT("\u7B2C %d \u540D  \u00B7  \u5B8C\u8D5B"), Rank)
        : FString::Printf(TEXT("P%d  \u00B7  FINISHED"), Rank);
}

FString FormatSubtitle(
    TourTrackRegistry::ETourCircuitId CircuitId,
    int32 LapCount,
    const TourVehicleRegistry::FVehicleEntry& Vehicle,
    bool bSpectate)
{
    const FString Circuit = CircuitSubtitleName(CircuitId);
    const int32 Laps = FMath::Max(1, LapCount);
    const FString LapsPart = TourLoc::IsChinese()
        ? FString::Printf(TEXT("%d \u5708"), Laps)
        : (Laps == 1 ? FString(TEXT("1 LAP")) : FString::Printf(TEXT("%d LAPS"), Laps));
    if (bSpectate)
    {
        const FString SpecTag = TourLoc::Pick(TEXT("SPECTATE"), TEXT("\u89C2\u6218"));
        return FString::Printf(TEXT("%s  \u00B7  %s  \u00B7  %s"), *Circuit, *LapsPart, *SpecTag);
    }
    return FString::Printf(TEXT("%s  \u00B7  %s  \u00B7  %s"), *Circuit, *LapsPart, *VehicleSubtitleName(Vehicle));
}

FString FormatTotalTime(double Seconds)
{
    return FormatClockMs(Seconds);
}

FString FormatGapToWinner(const TourRace::FCarRaceResult& Row)
{
    if (Row.FinalPosition <= 1)
    {
        return FormatClockMs(Row.AdjustedTotalTimeS);
    }
    if (Row.LapsDown > 0)
    {
        if (TourLoc::IsChinese())
        {
            return FString::Printf(TEXT("+%d \u5708"), Row.LapsDown);
        }
        return Row.LapsDown == 1
            ? FString(TEXT("+1 LAP"))
            : FString::Printf(TEXT("+%d LAPS"), Row.LapsDown);
    }
    const double GapS = FMath::Max(0.0, Row.GapToWinnerS);
    if (GapS >= 60.0)
    {
        return FString::Printf(TEXT("+%s"), *FormatClockMs(GapS));
    }
    return FString::Printf(TEXT("+%.3f s"), GapS);
}

FString FormatPenalty(double PenaltySeconds)
{
    if (!FMath::IsFinite(PenaltySeconds) || PenaltySeconds <= 0.05)
    {
        return FString(TEXT("\u2014"));
    }
    return FString::Printf(TEXT("+%.1fs"), PenaltySeconds);
}

FString FormatBestLap(double BestLapSeconds)
{
    return FormatClockMs(BestLapSeconds);
}

FString FormatDriverDisplayName(const TourRace::FCarRaceResult& Row)
{
    if (Row.bIsPlayer)
    {
        return TourLoc::Pick(TEXT("Player (YOU)"), TEXT("\u73A9\u5BB6\uFF08\u4F60\uFF09"));
    }
    if (TourLoc::IsChinese())
    {
        if (!Row.Identity.DisplayNameZh.IsEmpty())
        {
            return Row.Identity.DisplayNameZh;
        }
        const FString ResolvedZh = TourRace::ResolveLocalizedAiDisplayName(Row.Identity.DisplayName);
        if (!ResolvedZh.IsEmpty())
        {
            return ResolvedZh;
        }
    }
    return !Row.Identity.DisplayName.IsEmpty() ? Row.Identity.DisplayName : Row.Identity.ShortCode;
}

const TCHAR* ButtonLabel(EButton Button)
{
    switch (Button)
    {
        case EButton::RaceAgain:    return TourLoc::Pick(TEXT("RACE AGAIN"), TEXT("\u518D\u6765\u4E00\u5C40"));
        case EButton::ReturnToMenu: return TourLoc::Pick(TEXT("RETURN TO MENU"), TEXT("\u8FD4\u56DE\u83DC\u5355"));
        default:                    return TEXT("");
    }
}

const TCHAR* CleanRaceBadgeLabel()
{
    return TourLoc::Pick(TEXT("CLEAN RACE"), TEXT("\u96F6\u7F5A\u65F6\u5B8C\u8D5B"));
}

const TCHAR* TotalTimeLabel()
{
    return TourLoc::Pick(TEXT("TOTAL TIME"), TEXT("\u603B\u7528\u65F6"));
}

const TCHAR* ColumnHeaderPos()
{
    return TourLoc::Pick(TEXT("POS"), TEXT("\u540D\u6B21"));
}

const TCHAR* ColumnHeaderDriver()
{
    return TourLoc::Pick(TEXT("DRIVER / VEHICLE"), TEXT("\u8F66\u624B / \u8F66\u578B"));
}

const TCHAR* ColumnHeaderTime()
{
    return TourLoc::Pick(TEXT("TIME / GAP"), TEXT("\u6210\u7EE9 / \u5DEE\u8DDD"));
}

const TCHAR* ColumnHeaderPenalty()
{
    return TourLoc::Pick(TEXT("PENALTY"), TEXT("\u7F5A\u65F6"));
}

const TCHAR* ColumnHeaderBestLap()
{
    return TourLoc::Pick(TEXT("BEST LAP"), TEXT("\u6700\u5FEB\u5708"));
}

FTourHudRect ComputeCardRectDesign()
{
    return FTourHudRect{CardDesignX, CardDesignY, CardDesignW, CardDesignH, true};
}

FTourHudRect ComputeCardRectSlate()
{
    constexpr float K = TourHudLayout::DesignToSlate;
    return FTourHudRect{CardDesignX * K, CardDesignY * K, CardDesignW * K, CardDesignH * K, true};
}

FTourHudRect ComputeRowRectDesign(int32 RowIndex)
{
    if (RowIndex < 0 || RowIndex >= MaxVisibleRows) return {};
    return FTourHudRect{
        CardDesignX,
        TableDesignY + float(RowIndex) * RowDesignH,
        CardDesignW,
        RowDesignH,
        true
    };
}

FTourHudRect ComputeButtonRectDesign(EButton Button)
{
    const int32 Idx = int32(Button);
    if (Idx < 0 || Idx >= ButtonCount) return {};
    const float X = (Button == EButton::RaceAgain) ? Button0DesignX : Button1DesignX;
    return FTourHudRect{X, ButtonDesignY, ButtonDesignW, ButtonDesignH, true};
}

FTourHudRect ComputeButtonRectSlate(EButton Button)
{
    const FTourHudRect D = ComputeButtonRectDesign(Button);
    if (!D.bVisible) return {};
    constexpr float K = TourHudLayout::DesignToSlate;
    return FTourHudRect{D.X * K, D.Y * K, D.W * K, D.H * K, true};
}

int32 HitTestButtonSlate(float SlateX, float SlateY)
{
    for (int32 I = 0; I < ButtonCount; ++I)
    {
        const FTourHudRect R = ComputeButtonRectSlate(EButton(I));
        if (R.bVisible && SlateX >= R.X && SlateX < R.X + R.W && SlateY >= R.Y && SlateY < R.Y + R.H)
        {
            return I;
        }
    }
    return INDEX_NONE;
}

FName ButtonHitBoxName(EButton Button)
{
    static const FName Names[ButtonCount] = {
        FName(TEXT("RaceResultsAgain")),
        FName(TEXT("RaceResultsMenu")),
    };
    const int32 Idx = FMath::Clamp(int32(Button), 0, ButtonCount - 1);
    return Names[Idx];
}

bool ParseButtonHitBoxName(FName BoxName, EButton& OutButton)
{
    for (int32 I = 0; I < ButtonCount; ++I)
    {
        if (BoxName == ButtonHitBoxName(EButton(I)))
        {
            OutButton = EButton(I);
            return true;
        }
    }
    return false;
}

void Draw(const TourUI::FPanel& Panel, const ATourDriver& Car)
{
    if (!Car.IsRaceResultsOpen() || Car.IsSettingsOpen()) return;
    const int32 LapGoal = Car.GetActiveLapGoal() > 0 ? Car.GetActiveLapGoal() : TourMenu::DefaultLapCount;
    const TourRace::FFinishPresentationState& Finish = Car.GetFinishPresentation();
    const ETourWeather ActiveWeather = Car.GetWeatherTelemetry().bValid
        ? Car.GetWeatherTelemetry().SelectedPreset
        : Car.Menu.Weather;
    const ATourDriver* RefCar = Car.IsSpectatorSession() ? Car.GetFocusedCar() : &Car;
    if (!RefCar) RefCar = &Car;
    const TourUI::FContinuousDeltaSnapshot DeltaSnap = TourUI::GetContinuousDeltaSnapshot(RefCar->Instruments);
    DrawResultsTable(
        Panel,
        Car.GetFinalResults(),
        Car.IsSpectatorSession(),
        Car.ActiveTrackId(),
        LapGoal,
        Car.Vehicle(),
        Car.GetRaceResultsFocusIndex(),
        Finish.ResultsScrimAlpha,
        Finish.ResultsCardAlpha,
        Finish.ResultsSlideYPx,
        ActiveWeather,
        DeltaSnap.BestSectorS,
        &RefCar->GetPenaltyLedger());
}

bool HandleHitBox(ATourDriver& Car, FName BoxName)
{
    if (!Car.IsRaceResultsInteractive() || Car.IsSettingsOpen()) return false;
    EButton Btn = EButton::RaceAgain;
    if (!ParseButtonHitBoxName(BoxName, Btn)) return false;
    return ActivateButtonDeduped(Car, Btn);
}

bool HandlePointerClick(ATourDriver& Car, float SlateX, float SlateY)
{
    if (!Car.IsRaceResultsInteractive() || Car.IsSettingsOpen()) return false;
    const int32 HitIdx = HitTestButtonSlate(SlateX, SlateY);
    if (HitIdx == INDEX_NONE) return false;
    return ActivateButtonDeduped(Car, EButton(HitIdx));
}

void UpdatePointerHover(ATourDriver& Car, float SlateX, float SlateY)
{
    if (!Car.IsRaceResultsInteractive() || Car.IsSettingsOpen()) return;
    const FVector2D Pos(SlateX, SlateY);
    const bool bMoved = !GHasPointerSample || FVector2D::DistSquared(Pos, GLastPointerSlate) > 1.0;
    GLastPointerSlate = Pos;
    GHasPointerSample = true;
    const int32 HitIdx = HitTestButtonSlate(SlateX, SlateY);
    if (bMoved && HitIdx != INDEX_NONE)
    {
        Car.SetRaceResultsFocusIndex(HitIdx);
    }
}

#if WITH_DEV_AUTOMATION_TESTS
TArray<TourRace::FCarRaceResult> BuildPreviewFixtureResults()
{
    struct FSpec
    {
        int32 CarIndex;
        int32 AiSlotOrdinal;
        TourRace::ECarRole Role;
        ETourVehicleId VehicleId;
        double RawTimeS;
        double PenaltyS;
        int32 Warnings;
        int32 Penalties;
        double BestLapS;
    };

    static const FSpec Specs[8] = {
        {1, 0,          TourRace::ECarRole::AI,    ETourVehicleId::Porsche992Gt3R, 372.405, 0.0, 0, 0, 122.418},
        {0, INDEX_NONE, TourRace::ECarRole::Human, ETourVehicleId::HuracanGt3,     374.283, 0.0, 0, 0, 123.112},
        {2, 1,          TourRace::ECarRole::AI,    ETourVehicleId::HuracanGt3,     373.620, 3.0, 4, 1, 122.980},
        {3, 2,          TourRace::ECarRole::AI,    ETourVehicleId::Porsche992Gt3R, 378.445, 0.0, 1, 0, 124.015},
        {4, 3,          TourRace::ECarRole::AI,    ETourVehicleId::Su7Ultra,       381.317, 0.0, 0, 0, 124.510},
        {5, 4,          TourRace::ECarRole::AI,    ETourVehicleId::HuracanGt3,     383.739, 0.0, 2, 0, 125.120},
        {6, 5,          TourRace::ECarRole::AI,    ETourVehicleId::Porsche992Gt3R, 382.295, 5.0, 1, 1, 125.402},
        {7, 6,          TourRace::ECarRole::AI,    ETourVehicleId::Su7Ultra,       390.825, 0.0, 0, 0, 126.105},
    };

    TArray<TourRace::FCarFinishInput> Inputs;
    Inputs.Reserve(8);
    constexpr double TrackLengthM = 5891.0;
    for (int32 I = 0; I < 8; ++I)
    {
        const FSpec& S = Specs[I];
        const auto& Veh = TourVehicleRegistry::GetVehicleSpec(S.VehicleId);
        TourRace::FCarFinishInput In;
        In.CarIndex = S.CarIndex;
        In.Identity.CarIndex = S.CarIndex;
        In.Identity.GridSlot = I;
        if (S.Role == TourRace::ECarRole::Human)
        {
            In.Identity.DisplayName = TEXT("Player");
            In.Identity.DisplayNameZh = TEXT("\u73A9\u5BB6");
            In.Identity.ShortCode = TEXT("PLY");
            In.Identity.ShortCodeZh = TEXT("\u73A9\u5BB6");
        }
        else
        {
            In.Identity.DisplayName = TourRace::AiSlotDisplayName(S.AiSlotOrdinal);
            In.Identity.DisplayNameZh = TourRace::AiSlotDisplayNameZh(S.AiSlotOrdinal);
            In.Identity.ShortCode = TourRace::AiSlotShortCode(S.AiSlotOrdinal);
            In.Identity.ShortCodeZh = TourRace::AiSlotShortCodeZh(S.AiSlotOrdinal);
        }
        In.Identity.Role = S.Role;
        In.Identity.AccentColor = Veh.HudAccentColor;
        In.VehicleId = S.VehicleId;
        In.CompletedLaps = 3;
        In.TotalProgressM = 3.0 * TrackLengthM;
        In.BestCleanLapS = S.BestLapS;
        In.TotalPenaltyS = S.PenaltyS;
        In.WarningCount = S.Warnings;
        In.PenaltyCount = S.Penalties;
        In.bFinished = true;
        In.RawFinishTimeS = S.RawTimeS;
        Inputs.Add(MoveTemp(In));
    }
    return TourRace::ComputeFinalResults(Inputs, 3, TrackLengthM, 391.0);
}

bool IsPreviewOverlayRequested()
{
    static const bool bRequested = FParse::Param(FCommandLine::Get(), TEXT("TourMenuRaceResultsPreview"));
    return bRequested;
}

void DrawPreviewFixture(
    const TourUI::FPanel& Panel,
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TourVehicleRegistry::FVehicleEntry& Vehicle,
    int32 FocusedButtonIndex)
{
    const TArray<TourRace::FCarRaceResult> Fixture = BuildPreviewFixtureResults();
    const double FixtureSectors[3] = {36.412, 48.205, 38.495};
    TourRaceRules::FCarPenaltyLedger FixtureLedger;
    FixtureLedger.WarningCount = 2;
    FixtureLedger.PenaltyCount = 0;
    FixtureLedger.TotalPenaltyS = 0.0;
    DrawResultsTable(Panel, Fixture, false, CircuitId, 3, Vehicle, FocusedButtonIndex,
        0.64f, 1.0f, 0.0f, ETourWeather::Clear, FixtureSectors, &FixtureLedger);
}
#endif
}

namespace TourUI
{
    FString FormatRaceResultsSubtitleWithWeather(
        TourTrackRegistry::ETourCircuitId CircuitId,
        int32 LapCount,
        const TourVehicleRegistry::FVehicleEntry& Vehicle,
        bool bSpectate,
        ETourWeather Weather)
    {
        const FString Base = TourRaceResults::FormatSubtitle(CircuitId, LapCount, Vehicle, bSpectate);
        const TCHAR* WeatherLabel = FormatLocalizedWeatherSubtitleLabel(Weather);
        return FString::Printf(TEXT("%s  \u00B7  %s"), *Base, WeatherLabel);
    }
}
