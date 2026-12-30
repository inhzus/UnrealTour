#include "TourDisplayInternal.h"

namespace TourHudLayout
{
TourSettings::EPerfOverlayMode NextPerfOverlayMode(TourSettings::EPerfOverlayMode Current)
{
    using TourSettings::EPerfOverlayMode;
    switch (Current)
    {
    case EPerfOverlayMode::Compact: return EPerfOverlayMode::Detailed;
    case EPerfOverlayMode::Detailed: return EPerfOverlayMode::Off;
    case EPerfOverlayMode::Off:
    default:
        return EPerfOverlayMode::Compact;
    }
}

FTourPerfOverlayRect ComputePerfOverlayRect(
    float VirtualW, float VirtualH,
    TourSettings::EPerfOverlayMode Mode,
    bool bHudVisible, bool bMultiCar, bool bInMenu, bool bSettingsOpen, bool bInspect,
    int32 TotalOrderRows, bool bFooterVisible)
{
    FTourPerfOverlayRect Out;
    if (Mode == TourSettings::EPerfOverlayMode::Off || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    if (VirtualW < SafeFrameW || VirtualH < SafeFrameH)
    {
        VirtualW = FMath::Max(VirtualW, SafeFrameW);
        VirtualH = FMath::Max(VirtualH, SafeFrameH);
    }

    const bool bDetailed = (Mode == TourSettings::EPerfOverlayMode::Detailed);
    Out.X = LeftRailX;
    Out.W = LeftRailW;
    Out.H = bDetailed ? DetailedH : CompactH;

    float NextY = LeftRailTopY;
    if (bHudVisible)
    {
        const int32 RawRows = (TotalOrderRows >= 0) ? TotalOrderRows : (bMultiCar ? MaxOrderRows : 0);
        const FTourHudRect Order = ComputeOrderRect(true, bMultiCar, RawRows, false, false, false);
        const FTourHudRect Footer = ComputeLeftFooterRect(true, bMultiCar, RawRows, bFooterVisible, false, false, false);
        if (Footer.bVisible)
        {
            NextY = Footer.Y + Footer.H + LeftRailGap;
        }
        else if (Order.bVisible)
        {
            NextY = Order.Y + Order.H + LeftRailGap;
        }
    }

    Out.Y = NextY;
    Out.bVisible = true;
    return Out;
}
}

namespace TourUI
{
void FPanel::DrawPerfOverlay(const ATourDriver& Car) const
{
    using TourSettings::EPerfOverlayMode;
    const EPerfOverlayMode Mode = Car.Settings.PerfOverlay;
    const bool bFooter = Car.IsSpectatorSession() || Car.bAutoDrive;
    const bool bShowStandings = EvaluateHudProfileVisibility(Car.Settings.HudProfile).bShowStandings;
    const FTourPerfOverlayRect R = TourHudLayout::ComputePerfOverlayRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Mode, bShowStandings, Car.IsMultiCarSession(),
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect,
        Car.GetStandings().Num(), bFooter);
    if (!R.bVisible) return;

    const TourPerf::FTourPerfOverlayStats& S = Car.GetPerfOverlayStats();
    const bool bDetailed = (Mode == EPerfOverlayMode::Detailed);
    const bool bHasFg = S.FrameGenMultiplier >= 2 && S.OutputFpsEstimate > 0.f;
    const float EffectiveFps = bHasFg ? S.OutputFpsEstimate : S.FpsSmoothed;

    const C FpsCol = !S.bHasValidTiming ? RaceHud::Secondary
        : EffectiveFps >= 60.f ? RaceHud::Positive
        : EffectiveFps >= 30.f ? RaceHud::Caution
        : RaceHud::Critical;

    constexpr float K = TourHudLayout::DesignToSlate;
    const float PanelX = TourHudLayout::LeftRailDesignX; // 32.f
    const float PanelY = R.Y / K;
    const float PanelW = TourHudLayout::LeftRailDesignW; // 268.f
    const float CompactHDesign = TourHudLayout::PerfCompactDesignH; // 32.f
    const float PanelH = bDetailed ? TourHudLayout::PerfDetailedDesignH : CompactHDesign;
    const float LeftTextX = PanelX + 16.f;             // 48.f
    const float RightTextX = PanelX + PanelW - 16.f;   // 284.f

    // P1.2-C: Fixed-width 268 px perf overlay with MaxWidthDesign-clamped text; redundant FScopedClip pruned.
    // Flush #232326 footer band for compact row, plus #151517 opaque charcoal for expanded diagnostics + 1 px #414144 frame.
    HudBox(PanelX, PanelY, PanelW, CompactHDesign, RaceHud::Header, 0);
    if (bDetailed)
    {
        HudBox(PanelX, PanelY + CompactHDesign, PanelW, PanelH - CompactHDesign, RaceHud::Surface, 0);
        HudRuleH(PanelX, PanelY + CompactHDesign, PanelW, RaceHud::Rule, 1);
    }
    HudRuleH(PanelX, PanelY, PanelW, RaceHud::Rule, 1);
    HudRuleH(PanelX, PanelY + PanelH - 1.f, PanelW, RaceHud::Rule, 3);
    HudRuleV(PanelX, PanelY, PanelH, RaceHud::Rule, 3);
    HudRuleV(PanelX + PanelW - 1.f, PanelY, PanelH, RaceHud::Rule, 3);

    // Row 1 (Compact & Detailed): FPS, 1% low, frame time ms.
    const float Row1Y = PanelY + 21.5f;
    FString FpsStr;
    FString LowStr;
    FString MsStr;
    if (!S.bHasValidTiming)
    {
        FpsStr = TEXT("\u2014 FPS");
        LowStr = TEXT("1% \u2014");
        MsStr = TEXT("\u2014 ms");
    }
    else if (bHasFg)
    {
        FpsStr = FString::Printf(TEXT("%d->%d FPS"),
            FMath::RoundToInt(S.FpsSmoothed), FMath::RoundToInt(S.OutputFpsEstimate));
        LowStr = FString::Printf(TEXT("1%% %d"), FMath::RoundToInt(S.FpsOnePercentLow));
        MsStr = FString::Printf(TEXT("%.1f ms"), S.FrameTimeMs);
    }
    else
    {
        FpsStr = FString::Printf(TEXT("%d FPS"), FMath::RoundToInt(S.FpsSmoothed));
        LowStr = FString::Printf(TEXT("1%% %d"), FMath::RoundToInt(S.FpsOnePercentLow));
        MsStr = FString::Printf(TEXT("%.1f ms"), S.FrameTimeMs);
    }

    HudText(LeftTextX, Row1Y, FpsStr, 15.f, FpsCol, -1, "Bold", true, 2, bHasFg ? 98.f : 80.f, 11.f);
    HudText(bHasFg ? (LeftTextX + 102.f) : (LeftTextX + 86.f), Row1Y, LowStr, 14.f, RaceHud::Secondary, -1, "Bold", true, 2, 74.f, 11.f);
    HudText(RightTextX, Row1Y, MsStr, 15.f, RaceHud::Primary, 1, "Bold", true, 2, 68.f, 11.f);

    if (!bDetailed)
    {
        return;
    }

    // Detailed rows 2-4 (12 px detail, bounded columns, zero embedded F3 label).
    const FString TimingsLine = S.bHasValidTiming
        ? FString::Printf(TEXT("CPU %.1f   RT %.1f   RHI %.1f   GPU %.1f ms"),
            S.GameThreadMs, S.RenderThreadMs, S.RhiThreadMs, S.GpuTimeMs)
        : FString(TEXT("CPU \u2014   RT \u2014   RHI \u2014   GPU \u2014 ms"));
    HudText(LeftTextX, PanelY + 50.f, TimingsLine, 12.f, RaceHud::Secondary, -1, "Bold", true, 2, 236.f, 9.5f);

    const bool bGpuOk = S.bGpuUtilValid && S.GpuUtilPercent >= 0.f;
    const bool bVramOk = S.bVramValid && S.VramUsedMb >= 0.f;
    const FString GpuStr = bGpuOk
        ? FString::Printf(TEXT("GPU %d%%"), FMath::RoundToInt(S.GpuUtilPercent))
        : FString(TEXT("GPU \u2014"));
    FString VramStr;
    if (bVramOk && S.VramBudgetMb > 0.f)
    {
        VramStr = FString::Printf(TEXT("VRAM %d / %d MB"),
            FMath::RoundToInt(S.VramUsedMb), FMath::RoundToInt(S.VramBudgetMb));
    }
    else if (bVramOk)
    {
        VramStr = FString::Printf(TEXT("VRAM %d MB"), FMath::RoundToInt(S.VramUsedMb));
    }
    else
    {
        VramStr = TEXT("VRAM \u2014");
    }
    HudText(LeftTextX, PanelY + 69.f, GpuStr, 12.f, RaceHud::Secondary, -1, "Bold", true, 2, 76.f, 9.5f);
    HudText(RightTextX, PanelY + 69.f, VramStr, 12.f, RaceHud::Secondary, 1, "Bold", true, 2, 154.f, 9.5f);

    const FString ModeStr = S.ModeTag[0] ? FString(S.ModeTag) : FString(TEXT("TSR 100%"));
    HudText(LeftTextX, PanelY + 87.f, ModeStr, 12.f, RaceHud::Secondary, -1, "Bold", true, 2, 236.f, 9.f);
}
}
