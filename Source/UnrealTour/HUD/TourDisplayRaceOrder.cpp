#include "TourDisplayInternal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#endif

namespace TourUI
{
void FPanel::DrawRaceOrder(const ATourDriver& Car, const ATourDriver* View) const
{
    const auto& Rows = Car.GetHudRuntimeState().StandingsLatch.GetDisplayedRows(Car.GetStandings());
    const bool bSpectate = Car.IsSpectatorSession();
    const bool bMulti = Car.IsMultiCarSession();
    const bool bFooter = bSpectate || Car.bAutoDrive;

    const bool bShowStandings = EvaluateHudProfileVisibility(Car.Settings.HudProfile).bShowStandings;
    const FTourHudRect OrderRect = TourHudLayout::ComputeOrderRect(
        bShowStandings, bMulti, Rows.Num(),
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
        // Opaque charcoal body (#151517) + #232326 header band + crisp 1 px #414144 perimeter frame (HUD 2.3A dusk/wet clarity).
        HudBox(PanelX, PanelY, PanelW, PanelH, RaceHud::Surface, 0);
        HudBox(PanelX, PanelY, PanelW, HeaderH, RaceHud::Header, 1);
        HudRuleH(PanelX, PanelY, PanelW, RaceHud::Rule, 4);
        HudRuleH(PanelX, PanelY + PanelH - 1.f, PanelW, RaceHud::Rule, 4);
        HudRuleV(PanelX, PanelY, PanelH, RaceHud::Rule, 4);
        HudRuleV(PanelX + PanelW - 1.f, PanelY, PanelH, RaceHud::Rule, 4);

        // Header: P8 (amber) / 8 (primary) and right-aligned GAP or INT mode toggle (100% English).
        EStandingsGapMode GapMode = Car.GetHudRuntimeState().GetStandingsGapMode();
        bool bHud22StandingsPreview = false;
#if WITH_DEV_AUTOMATION_TESTS
        {
            FString PreviewMode;
            if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false))
            {
                if (PreviewMode.Equals(TEXT("interval"), ESearchCase::IgnoreCase)
                    || PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase))
                {
                    GapMode = EStandingsGapMode::IntervalToAhead;
                }
                if (PreviewMode.Equals(TEXT("hud22_broadcast"), ESearchCase::IgnoreCase))
                {
                    bHud22StandingsPreview = true;
                }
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

        constexpr float K = TourHudLayout::DesignToSlate;
        for (int32 I = 0; I < DisplayCount; ++I)
        {
            const auto& R = Rows[StartIdx + I];
            const bool bOn = (R.CarIndex == Car.GetFocusCarIndex());
            FStandingsRowView RowView = EvaluateStandingsRowView(R, I, bOn);
            const float RowY = RowView.RowRect.Y;
            double RowPenaltyS = R.TotalPenaltyS;
#if WITH_DEV_AUTOMATION_TESTS
            {
                FString PreviewMode;
                if (FParse::Value(FCommandLine::Get(), TEXT("TourHudPreview="), PreviewMode, false)
                    && PreviewMode.Equals(TEXT("penalties"), ESearchCase::IgnoreCase))
                {
                    if (I == 1) RowPenaltyS = 3.0;
                    else if (I == 3) RowPenaltyS = 5.0;
                    else if (bOn) RowPenaltyS = 3.0;
                }
            }
            if (bHud22StandingsPreview)
            {
                if (I == 1)
                {
                    RowView.bHasFastestLap = true;
                    RowView.FastestLapBarRect.bVisible = true;
                    RowView.GapTrend = EGapTrend::Closing;
                }
                else if (I == 2)
                {
                    RowView.GapTrend = EGapTrend::Closing;
                }
                else if (I == 3)
                {
                    RowView.GapTrend = EGapTrend::Opening;
                }
                else if (I == 4)
                {
                    RowView.bRecovering = true;
                }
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

            // HUD 2.2A: Purple Fastest Lap left-edge tab (4 px at PanelX=32, zero collision with Rank X=40).
            if (RowView.bHasFastestLap && RowView.FastestLapBarRect.bVisible)
            {
                const FAssistHudRect& FR = RowView.FastestLapBarRect;
                if (bOn)
                {
                    HudBox(FR.X, FR.Y - 1.f, FR.W + 1.f, FR.H + 2.f, RaceHud::Surface, 2);
                }
                HudBox(FR.X, FR.Y, FR.W, FR.H, RaceHud::FastestPurple, 3);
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
            const bool bShowRecBadge = RowView.bRecovering && !PenLayout.bShowPenalty;
            const float CodeMaxW = bShowRecBadge ? 44.f : PenLayout.DriverCodeRect.W;
            HudText(PenLayout.DriverCodeRect.X, RowY + 26.f, Code, 18.f, MainTextCol,
                -1, "Bold", false, 3, CodeMaxW, 12.f);

            // Compact penalty readout (+3s / +5s) or REC badge between driver code and gap.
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
            else if (bShowRecBadge)
            {
                constexpr float RecX = 164.f;
                const float RecY = RowY + 10.f;
                constexpr float RecW = 36.f;
                constexpr float RecH = 18.f;
                HudBox(RecX, RecY, RecW, RecH, bOn ? RaceHud::Surface : ScaleAlpha(RaceHud::FocusAmber, 0.20f), 2);
                HudText(RecX + RecW * 0.5f, RowY + 24.f, TEXT("REC"),
                    11.5f, RaceHud::FocusAmber, 0, "Bold", false, 3, RecW - 4.f, 9.5f);
            }

            // Gap to leader (GAP) or interval to car ahead (INT), Regular weight tabular, right-aligned.
            // In INT mode, render subtle 5x4 gap-trend chevron when |dGap/dt| >= GapTrendDisplayMinSps.
            const bool bShowIntTrend = bIntMode && !bGridHold && (R.Rank > 1)
                && (RowView.GapTrend != EGapTrend::Steady) && !bShowRecBadge && !PenLayout.bShowPenalty;
            if (bShowIntTrend)
            {
                const float ChevCx = (PenLayout.GapRect.X + 18.f) * K;
                const float ChevCy = (RowY + 20.f) * K;
                const float HalfW = 2.8f * K;
                const float HalfH = 2.2f * K;
                if (RowView.GapTrend == EGapTrend::Closing)
                {
                    const C Col = bOn ? RaceHud::Surface : RaceHud::Positive;
                    Poly3(V(ChevCx - HalfW, ChevCy - HalfH), V(ChevCx, ChevCy + HalfH), V(ChevCx + HalfW, ChevCy - HalfH),
                        Col, 1.6f * K, 3);
                }
                else
                {
                    const C Col = bOn ? RaceHud::Surface : RaceHud::Caution;
                    Poly3(V(ChevCx - HalfW, ChevCy + HalfH), V(ChevCx, ChevCy - HalfH), V(ChevCx + HalfW, ChevCy + HalfH),
                        Col, 1.6f * K, 3);
                }
            }
            const FString Gap = FormatStandingsRowGapOrInt(Rows, StartIdx + I, GapMode, bGridHold);
            const float GapMaxW = bShowRecBadge ? 80.f : (bShowIntTrend ? (PenLayout.GapRect.W - 24.f) : PenLayout.GapRect.W);
            HudText(PenLayout.GapRect.X + PenLayout.GapRect.W, RowY + 26.f, Gap, 17.5f, MainTextCol,
                1, "Regular", true, 3, GapMaxW, 11.5f);
        }
    }

    // Flush Auto / Spectate footer directly beneath the order tower (or at y=32 if alone).
    const FTourHudRect FooterRect = TourHudLayout::ComputeLeftFooterRect(
        bShowStandings, bMulti, Rows.Num(), bFooter,
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (FooterRect.bVisible)
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const float PanelX = TourHudLayout::LeftRailDesignX;
        const float PanelY = FooterRect.Y / K;
        const float PanelW = TourHudLayout::LeftRailDesignW;
        const float PanelH = TourHudLayout::LeftFooterDesignH;

        // P1.2-C: Fixed-width 268 px footer with MaxWidthDesign-clamped text; crisp 1 px #414144 side/bottom frame.
        HudBox(PanelX, PanelY, PanelW, PanelH, RaceHud::Header, 0);
        HudRuleH(PanelX, PanelY, PanelW, RaceHud::Rule, 1);
        HudRuleH(PanelX, PanelY + PanelH - 1.f, PanelW, RaceHud::Rule, 4);
        HudRuleV(PanelX, PanelY, PanelH, RaceHud::Rule, 4);
        HudRuleV(PanelX + PanelW - 1.f, PanelY, PanelH, RaceHud::Rule, 4);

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
            Poly3(V(LeftCx + Dx * 0.5f, Cy - Dy), V(LeftCx - Dx * 0.5f, Cy), V(LeftCx + Dx * 0.5f, Cy + Dy), RaceHud::Primary, 2.f * K, 2);
            Poly3(V(RightCx - Dx * 0.5f, Cy - Dy), V(RightCx + Dx * 0.5f, Cy), V(RightCx - Dx * 0.5f, Cy + Dy), RaceHud::Primary, 2.f * K, 2);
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
