#include "TourDisplayInternal.h"

namespace TourHudLayout
{
FTourStartLightsRect ComputeStartLightsRect(
    float VirtualW, float VirtualH,
    TourStart::ETourStartPhase Phase,
    bool bInMenu, bool bSettingsOpen, bool bInspect)
{
    FTourStartLightsRect Out;
    if (Phase == TourStart::ETourStartPhase::Active || bInMenu || bSettingsOpen || bInspect)
    {
        return Out;
    }
    if (VirtualW < SafeFrameW || VirtualH < SafeFrameH)
    {
        VirtualW = FMath::Max(VirtualW, SafeFrameW);
        VirtualH = FMath::Max(VirtualH, SafeFrameH);
    }

    Out.X = StartLightsX;
    Out.Y = StartLightsY;
    Out.W = StartLightsW;
    Out.H = StartLightsH;
    Out.bVisible = true;
    return Out;
}
}

namespace TourUI
{
void FPanel::DrawStartLights(const ATourDriver& Car) const
{
    using TourStart::ETourStartPhase;
    const TourStart::FTourStartSequenceState& Seq = Car.GetStartSequence();
    const FTourStartLightsRect R = TourHudLayout::ComputeStartLightsRect(
        TourHudLayout::SafeFrameW, TourHudLayout::SafeFrameH,
        Seq.Phase, Car.IsInMenu(), Car.IsSettingsOpen(), Car.bInspect);
    if (!R.bVisible)
    {
        return;
    }

    const bool bRedLights = (Seq.Phase == ETourStartPhase::RedLights);
    const bool bAllRed = (Seq.Phase == ETourStartPhase::AllRedHold);
    const bool bGo = (Seq.Phase == ETourStartPhase::GoBanner);

    const float Alpha = bGo ? FMath::Clamp(Seq.GoBannerAlpha, 0.f, 1.f) : 1.f;
    if (Alpha <= 0.01f)
    {
        return;
    }

    constexpr float K = TourHudLayout::DesignToSlate;
    constexpr float PanelX = TourHudLayout::StartLightsDesignX; // 750
    constexpr float PanelY = TourHudLayout::StartLightsDesignY; // 32
    constexpr float PanelW = TourHudLayout::StartLightsDesignW; // 420
    constexpr float PanelH = TourHudLayout::StartLightsDesignH; // 96

    // P1.2-C: Fixed-width 420x96 start lights box with strictly bounded pods; redundant FScopedClip pruned.
    HudBox(PanelX, PanelY, PanelW, PanelH, ScaleAlpha(RaceHud::Surface, Alpha), 0);
    HudRuleH(PanelX, PanelY, PanelW, ScaleAlpha(RaceHud::Rule, Alpha), 1);

    // GoBanner extinguishes all five lenses immediately and displays only GO / 起步! in the same footprint.
    if (bGo)
    {
        HudText(960.f, PanelY + 66.f, TourHudLayout::StartLightsGoLabel(), 48.f, ScaleAlpha(RaceHud::Positive, Alpha), 0, "Bold", false, 2, 380.f, 32.f);
        return;
    }

    constexpr int32 PodCount = TourStart::FStartSequenceConfig::TotalRedLights; // 5
    const int32 LitCount = bAllRed
        ? PodCount
        : bRedLights
            ? FMath::Clamp(Seq.LitRedLights, 0, PodCount)
            : 0;

    // Five dark circular sockets centered at x = 804 + 78*i, y = PanelY + 48 (80); socket r=30, lens r=25.
    for (int32 I = 0; I < PodCount; ++I)
    {
        const float Cx = (804.f + 78.f * float(I)) * K;
        const float Cy = (PanelY + 48.f) * K;
        CircleFill(Cx, Cy, 30.f * K, ScaleAlpha(RaceHud::Socket, Alpha), 1);
        CircleStroke(Cx, Cy, 30.f * K, ScaleAlpha(RaceHud::Rule, Alpha), 1.f * K, 36, 2);
        if (I < LitCount)
        {
            CircleFill(Cx, Cy, 25.f * K, ScaleAlpha(RaceHud::StartRedLens, Alpha), 3);
        }
    }
}
}
