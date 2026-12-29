#include "TourDisplayInternal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

namespace TourUI
{
void FPanel::DrawRaceOrder(const ATourDriver& Car, const ATourDriver* View) const
{
    const auto& Rows = Car.GetStandings();
    const bool bSpectate = Car.IsSpectatorSession();
    const bool bMulti = Car.IsMultiCarSession();
    const bool bFooter = bSpectate || Car.bAutoDrive;

    const FTourHudRect OrderRect = TourHudLayout::ComputeOrderRect(
        Car.Settings.bHud, bMulti, Rows.Num(),
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);

    if (OrderRect.bVisible)
    {
        int32 FocusRowIdx = 0;
        int32 FocusRank = 1;
        for (int32 I = 0; I < Rows.Num(); ++I)
        {
            if (Rows[I].CarIndex == Car.GetFocusCarIndex())
            {
                FocusRowIdx = I;
                FocusRank = Rows[I].Rank;
                break;
            }
        }

        int32 StartIdx = 0;
        int32 DisplayCount = 0;
        TourHudLayout::ComputeOrderWindow(Rows.Num(), FocusRowIdx, StartIdx, DisplayCount);

        const float PanelX = TourHudLayout::LeftRailDesignX;       // 32.f
        const float PanelY = TourHudLayout::LeftRailDesignTopY;    // 32.f
        const float PanelW = TourHudLayout::LeftRailDesignW;       // 268.f
        const float HeaderH = TourHudLayout::OrderHeaderDesignH;   // 45.f
        const float RowH = TourHudLayout::OrderRowDesignH;         // 38.f
        const float PanelH = HeaderH + float(DisplayCount) * RowH;
        const bool bGridHold = Car.IsStartHoldActive() && Car.GetRaceElapsedSeconds() <= 0.01;

        // P1.2-C: Fixed-width 268 px standings tower with MaxWidthDesign-clamped columns; redundant FScopedClip pruned.
        // Opaque charcoal body (#151517) + #232326 header band; square edges, zero glow/blur.
        HudBox(PanelX, PanelY, PanelW, PanelH, RaceHud::Surface, 0);
        HudBox(PanelX, PanelY, PanelW, HeaderH, RaceHud::Header, 1);

        // Header: P8 (amber) / 8 (primary) and right-aligned GAP or INT mode toggle (100% English).
        EStandingsGapMode GapMode = GetStandingsGapMode();
#if WITH_DEV_AUTOMATION_TESTS
        {
            FString PreviewMode;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
                && PreviewMode.Equals(TEXT("interval"), ESearchCase::IgnoreCase))
            {
                GapMode = EStandingsGapMode::IntervalToAhead;
            }
        }
#endif
        const FString PosStr = FString::Printf(TEXT("P%d"), FocusRank);
        HudText(PanelX + 16.f, PanelY + 31.f, PosStr, 26.f, RaceHud::FocusAmber, -1, "Bold", true, 2);
        const float TotalX = PanelX + ((FocusRank >= 10) ? 68.f : 54.f);
        HudText(TotalX, PanelY + 31.f, FString::Printf(TEXT("/ %d"), Rows.Num()), 19.f, RaceHud::Primary, -1, "Bold", true, 2);
        const bool bIntMode = (GapMode == EStandingsGapMode::IntervalToAhead);
        HudText(PanelX + PanelW - 16.f, PanelY + 30.f, StandingsModeHeaderLabel(GapMode), 16.f,
            bIntMode ? RaceHud::FocusAmber : RaceHud::Secondary, 1, "Bold", false, 2, 68.f, 11.f);
        if (bIntMode)
        {
            HudBox(PanelX + PanelW - 50.f, PanelY + HeaderH - 2.f, 34.f, 2.f, RaceHud::FocusAmber, 2);
        }

        for (int32 I = 0; I < DisplayCount; ++I)
        {
            const auto& R = Rows[StartIdx + I];
            const bool bOn = (R.CarIndex == Car.GetFocusCarIndex());
            const FStandingsRowView RowView = EvaluateStandingsRowView(R, I, bOn);
            const float RowY = RowView.RowRect.Y;
            double RowPenaltyS = R.TotalPenaltyS;
#if WITH_DEV_AUTOMATION_TESTS
            FString PreviewMode;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
                && PreviewMode.Equals(TEXT("penalties"), ESearchCase::IgnoreCase))
            {
                if (I == 1) RowPenaltyS = 3.0;
                else if (I == 3) RowPenaltyS = 5.0;
                else if (bOn) RowPenaltyS = 3.0;
            }
#endif
            const TourHudLayout::FTourStandingsPenaltyLayout PenLayout =
                TourHudLayout::ComputeStandingsRowPenaltyLayout(RowY, RowPenaltyS);

            if (bOn)
            {
                HudBox(PanelX, RowY, PanelW, RowH, RaceHud::FocusAmber, 1);
            }
            else
            {
                HudRuleH(PanelX, RowY, PanelW, RaceHud::RowHairline, 1);
            }

            const C MainTextCol = bOn ? RaceHud::Surface : RaceHud::Primary;

            // Rank digit.
            HudText(RowView.RankRect.X + RowView.RankRect.W * 0.5f, RowY + 26.f,
                FString::FromInt(R.Rank), 18.5f, MainTextCol, 0, "Bold", true, 3, RowView.RankRect.W, 13.f);

            // Neutral vehicle tag: 3 px grey/charcoal left rule + compact monospace vehicle code (SU7 / HUR / 992).
            if (!RowView.ShortTag.IsEmpty())
            {
                HudBox(RowView.VehicleAccentRect.X, RowView.VehicleAccentRect.Y,
                    RowView.VehicleAccentRect.W, RowView.VehicleAccentRect.H, RowView.AccentColor, 2);
                HudText(RowView.VehicleTagRect.X + 3.f, RowY + 25.f,
                    RowView.ShortTag, 14.f, RowView.TagTextColor, -1, "Bold", true, 3,
                    RowView.VehicleTagRect.W - 3.f, 10.f);
            }

            // Driver broadcast code (always English-only 3-letter code on the in-race HUD).
            const FString Code = TourHudLayout::FormatStandingsDriverCode(R.Identity);
            HudText(PenLayout.DriverCodeRect.X, RowY + 26.f, Code, 18.f, MainTextCol,
                -1, "Bold", false, 3, PenLayout.DriverCodeRect.W, 12.f);

            // Compact penalty readout (+3s / +5s) between driver code and gap.
            if (PenLayout.bShowPenalty && PenLayout.PenaltyPillRect.bVisible)
            {
                const FTourHudRect& PR = PenLayout.PenaltyPillRect;
                if (bOn)
                {
                    // Dark charcoal badge preserves crisp contrast for #FFBC87 penalty text on the amber focus row.
                    HudBox(PR.X, PR.Y - 1.f, PR.W, PR.H + 2.f, RaceHud::Surface, 2);
                    HudText(PR.X + PR.W * 0.5f, RowY + 24.5f, PenLayout.PenaltyText,
                        13.5f, RaceHud::Caution, 0, "Bold", true, 3, PR.W - 4.f, 10.f);
                }
                else
                {
                    HudText(PR.X + PR.W * 0.5f, RowY + 25.f, PenLayout.PenaltyText,
                        14.f, RaceHud::Caution, 0, "Bold", true, 3, PR.W, 10.f);
                }
            }

            // Gap to leader (GAP) or interval to car ahead (INT), Regular weight tabular, right-aligned.
            const FString Gap = FormatStandingsRowGapOrInt(Rows, StartIdx + I, GapMode, bGridHold);
            HudText(PenLayout.GapRect.X + PenLayout.GapRect.W, RowY + 26.f, Gap, 17.5f, MainTextCol,
                1, "Regular", true, 3, PenLayout.GapRect.W, 11.5f);
        }
    }

    // Flush Auto / Spectate footer directly beneath the order tower (or at y=32 if alone).
    const FTourHudRect FooterRect = TourHudLayout::ComputeLeftFooterRect(
        Car.Settings.bHud, bMulti, Rows.Num(), bFooter,
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (FooterRect.bVisible)
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const float PanelX = TourHudLayout::LeftRailDesignX;
        const float PanelY = FooterRect.Y / K;
        const float PanelW = TourHudLayout::LeftRailDesignW;
        const float PanelH = TourHudLayout::LeftFooterDesignH;

        // P1.2-C: Fixed-width 268 px footer with MaxWidthDesign-clamped text; redundant FScopedClip pruned.
        HudBox(PanelX, PanelY, PanelW, PanelH, RaceHud::Header, 0);
        HudRuleH(PanelX, PanelY, PanelW, RaceHud::Rule, 1);

        if (bSpectate)
        {
            // Amber focus edge bar on Spectate controls.
            HudBox(PanelX, PanelY, 3.f, PanelH, RaceHud::FocusAmber, 2);

            // Crisp vector chevrons centered in prev (32..80, cx=56) and next (252..300, cx=276).
            const float Cy = (PanelY + PanelH * 0.5f) * K;
            const float Dx = 5.5f * K;
            const float Dy = 6.5f * K;
            const float LeftCx = (PanelX + TourHudLayout::SpectatePrevDesignW * 0.5f) * K;
            const float RightCx = (PanelX + PanelW - TourHudLayout::SpectateNextDesignW * 0.5f) * K;
            const float CenterX = PanelX + PanelW * 0.5f;
            Path({V(LeftCx + Dx * 0.5f, Cy - Dy), V(LeftCx - Dx * 0.5f, Cy), V(LeftCx + Dx * 0.5f, Cy + Dy)}, RaceHud::Primary, 2.f * K, 2);
            Path({V(RightCx - Dx * 0.5f, Cy - Dy), V(RightCx + Dx * 0.5f, Cy), V(RightCx - Dx * 0.5f, Cy + Dy)}, RaceHud::Primary, 2.f * K, 2);
            if (Car.bAutoDrive)
            {
                HudText(CenterX, PanelY + 26.f, TourHudLayout::ExitSpectateLabel(), 15.f, RaceHud::Primary, 0, "Bold", false, 2, 156.f, 11.f);
            }
            else
            {
                HudText(CenterX, PanelY + 25.f, TourHudLayout::SpectateModeLabel(), 13.5f, RaceHud::Secondary, 0, "Bold", false, 2, 156.f, 10.f);
            }
        }
        else if (Car.bAutoDrive)
        {
            HudText(PanelX + PanelW * 0.5f, PanelY + 26.f, TourHudLayout::ExitAutoDriveLabel(), 15.f, RaceHud::Primary, 0, "Bold", false, 2, 236.f, 11.f);
        }
    }
}
}
