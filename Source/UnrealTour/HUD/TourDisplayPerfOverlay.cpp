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
        const int32 ShownRows = bMultiCar ? FMath::Clamp(RawRows, 0, MaxOrderRows) : 0;
        if (ShownRows > 0)
        {
            NextY += OrderHeaderH + float(ShownRows) * OrderRowH + LeftRailGap;
        }
        if (bFooterVisible)
        {
            NextY += LeftFooterH + LeftRailGap;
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
    const FTourPerfOverlayRect R = TourHudLayout::ComputePerfOverlayRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Mode, Car.Settings.bHud, Car.IsMultiCarSession(),
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect,
        Car.GetStandings().Num(), bFooter);
    if (!R.bVisible) return;

    const TourPerf::FTourPerfOverlayStats& S = Car.GetPerfOverlayStats();
    const bool bDetailed = (Mode == EPerfOverlayMode::Detailed);
    const bool bHasFg = S.FrameGenMultiplier >= 2 && S.OutputFpsEstimate > 0.f;
    const float EffectiveFps = bHasFg ? S.OutputFpsEstimate : S.FpsSmoothed;

    const C FpsCol = !S.bHasValidTiming ? HudSecondary
        : EffectiveFps >= 60.f ? HudPositive
        : EffectiveFps >= 30.f ? HudCaution
        : HudCritical;

    constexpr float K = TourHudLayout::DesignToSlate;
    const float PanelX = TourHudLayout::LeftRailDesignX;
    const float PanelY = R.Y / K;
    const float PanelW = TourHudLayout::LeftRailDesignW;
    const float PanelH = bDetailed ? TourHudLayout::PerfDetailedDesignH : TourHudLayout::PerfCompactDesignH;

    FScopedClip Clip(*this, PanelX, PanelY, PanelW, PanelH);
    HudGlass(PanelX, PanelY, PanelW, PanelH);

    // Row 1 (Compact & Detailed): FPS, 1% low, frame time ms.
    const float Row1Y = PanelY + 23.f;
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

    HudText(48.f, Row1Y, FpsStr, 15.f, FpsCol, -1, "Bold", true, 2, bHasFg ? 96.f : 78.f, 11.f);
    HudText(bHasFg ? 148.f : 130.f, Row1Y, LowStr, 14.f, HudSecondary, -1, "Bold", true, 2, 74.f, 11.f);
    HudText(282.f, Row1Y, MsStr, 15.f, HudPaper, 1, "Bold", true, 2, 66.f, 11.f);

    if (!bDetailed)
    {
        return;
    }

    // Detailed rows 2-4 (12 px detail, bounded columns, shorten mode tag last, zero embedded F3 label).
    const FString TimingsLine = S.bHasValidTiming
        ? FString::Printf(TEXT("CPU %.1f   RT %.1f   RHI %.1f   GPU %.1f ms"),
            S.GameThreadMs, S.RenderThreadMs, S.RhiThreadMs, S.GpuTimeMs)
        : FString(TEXT("CPU \u2014   RT \u2014   RHI \u2014   GPU \u2014 ms"));
    HudText(48.f, PanelY + 45.f, TimingsLine, 12.f, HudSecondary, -1, "Bold", true, 2, 234.f, 9.5f);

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
    HudText(48.f, PanelY + 64.f, GpuStr, 12.f, HudSecondary, -1, "Bold", true, 2, 76.f, 9.5f);
    HudText(282.f, PanelY + 64.f, VramStr, 12.f, HudSecondary, 1, "Bold", true, 2, 152.f, 9.5f);

    const FString ModeStr = S.ModeTag[0] ? FString(S.ModeTag) : FString(TEXT("TSR 100%"));
    HudText(48.f, PanelY + 83.f, ModeStr, 12.f, HudSecondary, -1, "Bold", true, 2, 234.f, 9.f);
}
}
