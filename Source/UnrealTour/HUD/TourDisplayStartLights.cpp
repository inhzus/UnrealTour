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
namespace
{
inline C ScaleAlpha(C Color, float Alpha)
{
    Color.A *= Alpha;
    return Color;
}

inline float QuantizeBorderAlpha(float Alpha)
{
    // Bound GlassBox static brush cache cardinality while preserving smooth fade-out.
    return FMath::RoundToFloat(FMath::Clamp(Alpha, 0.f, 1.f) * 16.f) / 16.f;
}
}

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

    const bool bStaging = (Seq.Phase == ETourStartPhase::Staging);
    const bool bRedLights = (Seq.Phase == ETourStartPhase::RedLights);
    const bool bAllRed = (Seq.Phase == ETourStartPhase::AllRedHold);
    const bool bGo = (Seq.Phase == ETourStartPhase::GoBanner);

    const float Alpha = bGo ? FMath::Clamp(Seq.GoBannerAlpha, 0.f, 1.f) : 1.f;
    if (Alpha <= 0.01f)
    {
        return;
    }
    const float BorderAlpha = QuantizeBorderAlpha(Alpha);

    // Every primitive stays strictly inside [R.X, R.X + R.W] x [R.Y, R.Y + R.H] = [570, 1030] x [128, 236].
    // Top motorsport light-bridge rail & mounting clamps (R.Y .. R.Y + 6).
    Box(R.X + 46.f, R.Y, R.W - 92.f, 5.f, RGB(0x141f2e, 0.94f * Alpha), 2, 0);
    Box(R.X + 54.f, R.Y + 1.f, R.W - 108.f, 1.f, RGB(0xffffff, 0.22f * Alpha), 0, 0);
    Box(R.X + 82.f, R.Y + 4.f, 16.f, 4.f, RGB(0x1d2b3e, 0.96f * Alpha), 1, 0);
    Box(R.X + R.W - 98.f, R.Y + 4.f, 16.f, 4.f, RGB(0x1d2b3e, 0.96f * Alpha), 1, 0);

    // Main dark carbon / smoked-glass gantry housing (R.Y + 6 .. R.Y + 108).
    const float BodyY = R.Y + 6.f;
    const float BodyH = R.H - 6.f; // 102 px
    const C HousingBorder = bGo
        ? RGB(0x3be87a, 0.62f * BorderAlpha)
        : bAllRed
            ? RGB(0xff3838, 0.56f * BorderAlpha)
            : RGB(0xffffff, 0.20f * BorderAlpha);
    GlassBox(R.X, BodyY, R.W, BodyH, RGB(0x070d16, 0.92f * Alpha), 18, HousingBorder, 0);

    // Crisp metallic top rim reflection inside housing.
    Box(R.X + 18.f, BodyY + 1.f, R.W - 36.f, 1.f,
        bGo ? RGB(0xdcff39, 0.50f * Alpha) : RGB(0xffffff, 0.18f * Alpha), 0, 0);

    // Recessed inner carbon backplate behind the 5 FIA light pods (height 64 px).
    Box(R.X + 10.f, BodyY + 6.f, R.W - 20.f, 64.f, RGB(0x04080f, 0.88f * Alpha), 12, 0);

    // Subtle GO launch side accents on the outer gantry shell.
    if (bGo)
    {
        Box(R.X + 4.f, BodyY + 14.f, 3.f, BodyH - 28.f, RGB(0x2ce673, 0.90f * Alpha), 1, 0);
        Box(R.X + R.W - 7.f, BodyY + 14.f, 3.f, BodyH - 28.f, RGB(0x2ce673, 0.90f * Alpha), 1, 0);
    }

    // Five recessed circular FIA light pods: 5 * 72 + 4 * 14 = 416 px, centered in 460 px (margin = 22 px).
    constexpr int32 PodCount = TourStart::FStartSequenceConfig::TotalRedLights;
    constexpr float PodW = 72.f;
    constexpr float PodH = 56.f;
    constexpr float PodGap = 14.f;
    const float FirstPodX = R.X + (R.W - (PodCount * PodW + (PodCount - 1) * PodGap)) * 0.5f;
    const float PodY = BodyY + 10.f; // R.Y + 16 .. R.Y + 72

    const int32 LitCount = (bRedLights || bAllRed) ? FMath::Clamp(Seq.LitRedLights, 0, PodCount) : 0;
    const float HoldPulse = bAllRed
        ? (0.94f + 0.06f * FMath::Sin(float(Seq.ElapsedS * 14.0)))
        : 1.0f;

    for (int32 I = 0; I < PodCount; ++I)
    {
        const float PodX = FirstPodX + float(I) * (PodW + PodGap);
        const float Cx = PodX + PodW * 0.5f;
        const float Cy = PodY + PodH * 0.5f;
        const bool bLit = (I < LitCount);

        // Individual recessed pod housing bezel.
        const C PodBorder = bLit
            ? RGB(0xff3838, (bAllRed ? 0.68f : 0.54f) * BorderAlpha)
            : bGo
                ? RGB(0x3be87a, 0.28f * BorderAlpha)
                : RGB(0xffffff, 0.11f * BorderAlpha);
        GlassBox(PodX, PodY, PodW, PodH, RGB(0x0b121e, 0.96f * Alpha), 11, PodBorder, 0);

        // Recessed circular optic well (44 px diameter) centered in pod.
        Box(Cx - 22.f, Cy - 22.f, 44.f, 44.f, RGB(0x05080d, 0.98f * Alpha), 22, 1);

        if (bLit)
        {
            // Freshly lit pod gets a brief crisp ignition flash during its first 140 ms.
            const double PodLitAtS = TourStart::FStartSequenceConfig::StagingDurationS
                + double(I) * TourStart::FStartSequenceConfig::RedLightIntervalS;
            const float SinceLit = FMath::Max(0.f, float(Seq.ElapsedS - PodLitAtS));
            const float FlashBoost = 1.f + 0.18f * FMath::Clamp(1.f - SinceLit / 0.14f, 0.f, 1.f);
            const float GlowScale = FMath::Clamp(HoldPulse * FlashBoost, 0.85f, 1.25f);

            // Soft radial crimson bloom layers kept strictly inside the pod frame.
            Box(Cx - 31.f, Cy - 25.f, 62.f, 50.f, RGB(0xff1414, FMath::Min(0.24f * GlowScale, 0.30f) * Alpha), 25, 1);
            Box(Cx - 24.f, Cy - 24.f, 48.f, 48.f, RGB(0xff1e1e, FMath::Min(0.42f * GlowScale, 0.52f) * Alpha), 24, 1);

            // Vivid FIA crimson circular emitter lens (38 px diameter).
            Box(Cx - 19.f, Cy - 19.f, 38.f, 38.f, RGB(0xff1e24, 1.0f * Alpha), 19, 2);

            // Hot incandescent inner core & center hotspot.
            Box(Cx - 13.f, Cy - 13.f, 26.f, 26.f, RGB(0xff5a52, (bAllRed ? 0.96f : 0.88f) * Alpha), 13, 2);
            Box(Cx - 7.f, Cy - 7.f, 14.f, 14.f, RGB(0xffc9c4, (bAllRed ? 0.95f : 0.82f) * Alpha), 7, 3);

            // Crisp specular glass lens highlight at upper-left.
            Box(Cx - 11.f, Cy - 12.f, 11.f, 5.f, RGB(0xffffff, 0.72f * Alpha), 3, 3);
        }
        else
        {
            // Extinguished smoked-crimson lens (snap-off on GO! or dark during Staging).
            const C DarkLens = bGo ? RGB(0x141d24, 0.94f * Alpha) : RGB(0x281015, 0.94f * Alpha);
            const C InnerWell = bGo ? RGB(0x0c1319, 0.92f * Alpha) : RGB(0x18090d, 0.90f * Alpha);
            Box(Cx - 19.f, Cy - 19.f, 38.f, 38.f, DarkLens, 19, 2);
            Box(Cx - 14.f, Cy - 14.f, 28.f, 28.f, InnerWell, 14, 2);
            // Subtle cold glass reflection glint.
            Box(Cx - 10.f, Cy - 11.f, 10.f, 4.f, RGB(0xffffff, (bGo ? 0.14f : 0.10f) * Alpha), 2, 3);
        }
    }

    // Bottom status & countdown footer (R.Y + 78 .. R.Y + 104).
    // All footer backgrounds remain at Depth = 0 so FPanel::Text (Z + 1) renders cleanly above them.
    const float DivY = R.Y + 78.f;
    const float StatusY = R.Y + 93.f;
    if (bGo)
    {
        Box(R.X + 18.f, DivY, R.W - 36.f, 2.f, RGB(0x2ce673, 0.92f * Alpha), 1, 0);
        Box(R.X + 18.f, DivY + 4.f, R.W - 36.f, 22.f, RGB(0x16c964, 0.24f * Alpha), 8, 0);
        Text(R.X + R.W * 0.5f, StatusY, TEXT("LIGHTS OUT  ·  GO!"), 13,
            ScaleAlpha(Lime, Alpha), R.W - 48.f, true, "BoldItalic");
        return;
    }

    const C DivCol = bAllRed
        ? RGB(0xff3333, 0.56f * Alpha)
        : bRedLights
            ? RGB(0xff3333, 0.30f * Alpha)
            : RGB(0xffffff, 0.14f * Alpha);
    Box(R.X + 18.f, DivY, R.W - 36.f, 1.f, DivCol, 0, 0);

    const int32 CountdownSec = Seq.CountdownCeilingSeconds();
    const float DotPulse = bStaging ? (0.65f + 0.35f * FMath::Sin(float(Seq.ElapsedS * 4.5))) : 1.f;
    const C DotCol = bAllRed
        ? Amber
        : bRedLights
            ? RGB(0xff2626, 1.0f)
            : RGB(0x63d2ff, DotPulse);
    Box(R.X + 24.f, StatusY - 3.f, 6.f, 6.f, DotCol, 3, 0);

    FString StatusLabel;
    C LabelCol = Mist;
    if (bStaging)
    {
        StatusLabel = TEXT("GRID READY  ·  HOLD THROTTLE TO REV");
        LabelCol = Mist;
    }
    else if (bRedLights)
    {
        StatusLabel = FString::Printf(TEXT("FIVE RED LIGHTS  ·  %d / %d"), LitCount, PodCount);
        LabelCol = Paper;
    }
    else
    {
        StatusLabel = TEXT("ALL RED  ·  HOLD POSITION");
        LabelCol = Amber;
    }
    Text(R.X + 38.f, StatusY, StatusLabel, 10, LabelCol, 326.f, false, "Bold");

    // Monospaced countdown badge aligned cleanly at bottom-right of gantry.
    const float BadgeW = 58.f;
    const float BadgeH = 20.f;
    const float BadgeX = R.X + R.W - 20.f - BadgeW;
    const float BadgeY = StatusY - BadgeH * 0.5f;
    const C BadgeFill = bAllRed
        ? RGB(0xff2626, 0.36f)
        : bRedLights
            ? RGB(0xff2626, 0.20f)
            : RGB(0xffffff, 0.08f);
    Box(BadgeX, BadgeY, BadgeW, BadgeH, BadgeFill, 6, 0);

    const FString CountText = FString::Printf(TEXT("T-%02d"), CountdownSec);
    Text(BadgeX + BadgeW * 0.5f, StatusY, CountText, 11,
        bStaging ? Ice : Paper, BadgeW - 8.f, true, "Bold", true);
}
}
