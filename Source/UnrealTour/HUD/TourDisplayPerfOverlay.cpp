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
    bool bHudVisible, bool /*bMultiCar*/, bool bInMenu, bool bSettingsOpen, bool bInspect)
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
    Out.W = bDetailed ? DetailedW : CompactW;
    Out.H = bDetailed ? DetailedH : CompactH;
    Out.X = bHudVisible ? (TowerX + TowerW + PerfGapX) : TowerX;
    Out.Y = TowerY;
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
    const FTourPerfOverlayRect R = TourHudLayout::ComputePerfOverlayRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Mode, Car.Settings.bHud, Car.IsMultiCarSession(),
        Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (!R.bVisible) return;

    const TourPerf::FTourPerfOverlayStats& S = Car.GetPerfOverlayStats();
    const bool bDetailed = (Mode == EPerfOverlayMode::Detailed);
    const bool bHasFg = S.FrameGenMultiplier >= 2 && S.OutputFpsEstimate > 0.f;
    const float EffectiveFps = bHasFg ? S.OutputFpsEstimate : S.FpsSmoothed;

    const C StatusCol = !S.bHasValidTiming ? Ice
        : EffectiveFps >= 60.f ? Lime
        : EffectiveFps >= 30.f ? Amber
        : Crimson;

    const bool bDlssTag = FCString::Stristr(S.ModeTag, TEXT("DLSS")) != nullptr;
    const C ModeCol = bDlssTag ? Lime : Mist;

    const int Radius = bDetailed ? 12 : 10;
    GlassBox(R.X, R.Y, R.W, R.H, RGB(0x070d16, bDetailed ? .88f : .86f), Radius, RGB(0xffffff, .18f));
    Box(R.X + 4.f, R.Y + (bDetailed ? 8.f : 6.f), 3.f, R.H - (bDetailed ? 16.f : 12.f), StatusCol, 1, 1);
    Box(R.X + 12.f, R.Y + 1.f, R.W - 24.f, 1.f, RGB(0xffffff, .14f), 0, 1);

    TCHAR BufA[64];
    TCHAR BufB[64];
    TCHAR BufC[64];
    const float LeftX = R.X + 13.f;
    const float InnerW = R.W - 22.f;

    if (!bDetailed)
    {
        // Compact (248x40): 2 crisp monospaced rows — zero overlap with Race Tower or Alert Banner.
        const float Row1Y = R.Y + 13.f;
        const float Row2Y = R.Y + 28.f;
        if (!S.bHasValidTiming)
        {
            Text(LeftX, Row1Y, TEXT("FPS ---"), 9, StatusCol, 72.f, false, "Bold", true);
            Text(LeftX + 74.f, Row1Y, TEXT("--.-ms"), 9, Paper, 62.f, false, "Bold", true);
            Text(LeftX + 142.f, Row1Y, TEXT("1%L ---"), 9, Mist, 84.f, false, "Bold", true);
        }
        else if (bHasFg)
        {
            FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("FPS %d->%d"),
                FMath::RoundToInt(S.FpsSmoothed), FMath::RoundToInt(S.OutputFpsEstimate));
            FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("%.1fms"), S.FrameTimeMs);
            FCString::Snprintf(BufC, UE_ARRAY_COUNT(BufC), TEXT("1%%L %d"), FMath::RoundToInt(S.FpsOnePercentLow));
            Text(LeftX, Row1Y, BufA, 9, StatusCol, 98.f, false, "Bold", true);
            Text(LeftX + 102.f, Row1Y, BufB, 9, Paper, 56.f, false, "Bold", true);
            Text(LeftX + 162.f, Row1Y, BufC, 9, Mist, 66.f, false, "Bold", true);
        }
        else
        {
            FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("FPS %3d"), FMath::RoundToInt(S.FpsSmoothed));
            FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("%4.1fms"), S.FrameTimeMs);
            FCString::Snprintf(BufC, UE_ARRAY_COUNT(BufC), TEXT("1%%L %3d"), FMath::RoundToInt(S.FpsOnePercentLow));
            Text(LeftX, Row1Y, BufA, 9, StatusCol, 72.f, false, "Bold", true);
            Text(LeftX + 74.f, Row1Y, BufB, 9, Paper, 62.f, false, "Bold", true);
            Text(LeftX + 142.f, Row1Y, BufC, 9, Mist, 84.f, false, "Bold", true);
        }

        const bool bGpuOk = S.bGpuUtilValid && S.GpuUtilPercent >= 0.f;
        const bool bVramOk = S.bVramValid && S.VramUsedMb >= 0.f;
        if (bGpuOk) FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("GPU %2d%%"), FMath::RoundToInt(S.GpuUtilPercent));
        else FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("GPU N/A"));

        if (bVramOk) FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("%dMB"), FMath::RoundToInt(S.VramUsedMb));
        else FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("VRAM N/A"));

        Text(LeftX, Row2Y, BufA, 8, bGpuOk ? Ice : Muted, 62.f, false, "Bold", true);
        Text(LeftX + 66.f, Row2Y, BufB, 8, bVramOk ? Paper : Muted, 64.f, false, "Bold", true);
        Text(LeftX + 134.f, Row2Y, S.ModeTag[0] ? S.ModeTag : TEXT("TSR 100%"), 8, ModeCol, 92.f, false, "Bold", true);
        return;
    }

    // Detailed (286x76): 4 monospaced telemetry rows aligned with top broadcast HUD.
    const float Row1Y = R.Y + 13.f;
    const float DivY  = R.Y + 23.f;
    const float Row2Y = R.Y + 34.f;
    const float Row3Y = R.Y + 49.f;
    const float Row4Y = R.Y + 64.f;

    if (!S.bHasValidTiming)
    {
        Text(LeftX, Row1Y, TEXT("FPS ---.-"), 9, StatusCol, 94.f, false, "Bold", true);
        Text(LeftX + 100.f, Row1Y, TEXT("1%L ---.-"), 9, Mist, 86.f, false, "Bold", true);
        Text(LeftX + 194.f, Row1Y, TEXT("--.- ms"), 9, Paper, 70.f, false, "Bold", true);
    }
    else if (bHasFg)
    {
        FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("FPS %d->%d"),
            FMath::RoundToInt(S.FpsSmoothed), FMath::RoundToInt(S.OutputFpsEstimate));
        FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("1%%L %d"), FMath::RoundToInt(S.FpsOnePercentLow));
        FCString::Snprintf(BufC, UE_ARRAY_COUNT(BufC), TEXT("%.1f ms"), S.FrameTimeMs);
        Text(LeftX, Row1Y, BufA, 9, StatusCol, 108.f, false, "Bold", true);
        Text(LeftX + 114.f, Row1Y, BufB, 9, Mist, 72.f, false, "Bold", true);
        Text(LeftX + 194.f, Row1Y, BufC, 9, Paper, 70.f, false, "Bold", true);
    }
    else
    {
        FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("FPS %5.1f"), S.FpsSmoothed);
        FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("1%%L %5.1f"), S.FpsOnePercentLow);
        FCString::Snprintf(BufC, UE_ARRAY_COUNT(BufC), TEXT("%4.1f ms"), S.FrameTimeMs);
        Text(LeftX, Row1Y, BufA, 9, StatusCol, 94.f, false, "Bold", true);
        Text(LeftX + 100.f, Row1Y, BufB, 9, Mist, 88.f, false, "Bold", true);
        Text(LeftX + 194.f, Row1Y, BufC, 9, Paper, 70.f, false, "Bold", true);
    }

    Box(LeftX, DivY, InnerW, 1.f, Rule, 0, 1);

    if (S.bHasValidTiming)
    {
        FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("CPU %.1f  RT %.1f  RHI %.1f  GPU %.1fms"),
            S.GameThreadMs, S.RenderThreadMs, S.RhiThreadMs, S.GpuTimeMs);
    }
    else
    {
        FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("CPU --.-  RT --.-  RHI --.-  GPU --.-ms"));
    }
    Text(LeftX, Row2Y, BufA, 8, Paper, InnerW, false, "Bold", true);

    const bool bGpuOk = S.bGpuUtilValid && S.GpuUtilPercent >= 0.f;
    const bool bVramOk = S.bVramValid && S.VramUsedMb >= 0.f;
    if (bGpuOk) FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("GPU %3d%%"), FMath::RoundToInt(S.GpuUtilPercent));
    else FCString::Snprintf(BufA, UE_ARRAY_COUNT(BufA), TEXT("GPU N/A"));

    if (bVramOk && S.VramBudgetMb > 0.f)
    {
        FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("VRAM %d / %d MB"),
            FMath::RoundToInt(S.VramUsedMb), FMath::RoundToInt(S.VramBudgetMb));
    }
    else if (bVramOk)
    {
        FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("VRAM %d MB"), FMath::RoundToInt(S.VramUsedMb));
    }
    else
    {
        FCString::Snprintf(BufB, UE_ARRAY_COUNT(BufB), TEXT("VRAM N/A"));
    }
    Text(LeftX, Row3Y, BufA, 8, bGpuOk ? Ice : Muted, 74.f, false, "Bold", true);
    Text(LeftX + 80.f, Row3Y, BufB, 8, bVramOk ? Paper : Muted, InnerW - 80.f, false, "Bold", true);

    Text(LeftX, Row4Y, S.ModeTag[0] ? S.ModeTag : TEXT("TSR 100%"), 8, ModeCol, InnerW - 30.f, false, "Bold", true);
    Text(R.X + R.W - 24.f, Row4Y, TEXT("F3"), 8, Muted, 20.f, false, "Bold", true);
}
}
