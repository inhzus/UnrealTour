#include "TourDisplayInternal.h"

namespace TourUI
{
void FPanel::DrawRaceOrder(const ATourDriver& Car, const ATourDriver* /*View*/) const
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

        const float PanelX = TourHudLayout::LeftRailDesignX;
        const float PanelY = TourHudLayout::LeftRailDesignTopY;
        const float PanelW = TourHudLayout::LeftRailDesignW;
        const float PanelH = TourHudLayout::OrderHeaderDesignH + float(DisplayCount) * TourHudLayout::OrderRowDesignH;
        const bool bGridHold = Car.IsStartHoldActive() && Car.GetRaceElapsedSeconds() <= 0.01;

        FScopedClip Clip(*this, PanelX, PanelY, PanelW, PanelH);
        HudGlass(PanelX, PanelY, PanelW, PanelH);

        // Header: P4 / 8 and GAP / 差距.
        const FString PosStr = FString::Printf(TEXT("P%d"), FocusRank);
        HudText(51.f, 60.f, PosStr, 19.f, HudFocus, -1, "Bold", true, 2);
        const float TotalX = (FocusRank >= 10) ? 94.f : 84.f;
        HudText(TotalX, 60.f, FString::Printf(TEXT("/ %d"), Rows.Num()), 14.f, HudSecondary, -1, "Bold", true, 2);
        HudText(279.f, 59.f, TourHudLayout::StandingsGapLabel(), 12.f, HudSecondary, 1, "Bold", false, 2, 64.f, 10.f);

        for (int32 I = 0; I < DisplayCount; ++I)
        {
            const auto& R = Rows[StartIdx + I];
            const bool bOn = (R.CarIndex == Car.GetFocusCarIndex());
            const float RowY = 72.f + float(I) * TourHudLayout::OrderRowDesignH;

            HudRuleH(PanelX, RowY, PanelW, HudRule, 1);
            if (bOn)
            {
                HudBox(PanelX, RowY, PanelW, TourHudLayout::OrderRowDesignH, ScaleAlpha(HudFocus, 0.095f), 1);
                HudBox(PanelX, RowY, 3.f, TourHudLayout::OrderRowDesignH, HudFocus, 2);
            }

            HudText(60.f, RowY + 24.f, FString::FromInt(R.Rank), 17.f, bOn ? HudFocus : HudSecondary, 0, "Bold", true, 3);
            const FString Code = (R.Identity.Role == TourRace::ECarRole::Human)
                ? FString(TEXT("PLY"))
                : R.Identity.ShortCode;
            HudText(87.f, RowY + 24.f, Code, 18.f, bOn ? HudFocus : HudPaper, -1, "Bold", false, 3, 74.f, 12.f);

            const FString Gap = (bGridHold || R.Rank == 1)
                ? FString(TEXT("\u2014"))
                : (R.LapsBehind > 0)
                    ? FString::Printf(TEXT("+%dL"), R.LapsBehind)
                    : FString::Printf(TEXT("+%.3f"), R.GapToLeaderS);
            HudText(279.f, RowY + 24.f, Gap, 17.f, bOn ? HudFocus : HudPaper, 1, "Regular", true, 3, 108.f, 11.f);
        }
    }

    // Flush Auto / Spectate footer directly beneath the order tower (or at y=36 if alone).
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

        FScopedClip Clip(*this, PanelX, PanelY, PanelW, PanelH);
        HudGlass(PanelX, PanelY, PanelW, PanelH);

        if (bSpectate)
        {
            // Crisp vector chevrons centered in x=36..84 (cx=60) and x=246..294 (cx=270).
            const float Cy = (PanelY + PanelH * 0.5f) * K;
            const float Dx = 5.5f * K;
            const float Dy = 6.5f * K;
            const float LeftCx = 60.f * K;
            const float RightCx = 270.f * K;
            Path({V(LeftCx + Dx * 0.5f, Cy - Dy), V(LeftCx - Dx * 0.5f, Cy), V(LeftCx + Dx * 0.5f, Cy + Dy)}, HudPaper, 2.f * K, 2);
            Path({V(RightCx - Dx * 0.5f, Cy - Dy), V(RightCx + Dx * 0.5f, Cy), V(RightCx - Dx * 0.5f, Cy + Dy)}, HudPaper, 2.f * K, 2);
            if (Car.bAutoDrive)
            {
                HudText(165.f, PanelY + 28.f, TourHudLayout::ExitSpectateLabel(), 15.f, HudPaper, 0, "Bold", false, 2, 148.f, 11.f);
            }
            else
            {
                HudText(165.f, PanelY + 27.f, TourHudLayout::SpectateModeLabel(), 13.f, HudSecondary, 0, "Bold", false, 2, 148.f, 10.f);
            }
        }
        else if (Car.bAutoDrive)
        {
            HudText(165.f, PanelY + 28.f, TourHudLayout::ExitAutoDriveLabel(), 15.f, HudPaper, 0, "Bold", false, 2, 234.f, 11.f);
        }
    }
}
}
