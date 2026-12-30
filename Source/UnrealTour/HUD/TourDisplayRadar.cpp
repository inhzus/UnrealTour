#include "TourDisplayRadar.h"
#include "TourDisplayInternal.h"
#include "Rendering/DrawElements.h"

namespace TourRadar
{
namespace
{
    inline double SanitizeLengthM(double InLen)
    {
        return (FMath::IsFinite(InLen) && InLen > 1.0) ? FMath::Clamp(InLen, 3.2, 6.0) : DefaultCarLengthM;
    }

    inline double SanitizeWidthM(double InWid)
    {
        return (FMath::IsFinite(InWid) && InWid > 0.8) ? FMath::Clamp(InWid, 1.5, 2.6) : DefaultCarWidthM;
    }

    inline bool IsInsideEnvelope(double ForwardM, double RightM, double DistM, double MarginM)
    {
        return (DistM <= DetectRadialMaxM + MarginM)
            && (ForwardM >= -(DetectRearMaxM + MarginM))
            && (ForwardM <= (DetectFrontMaxM + MarginM))
            && (FMath::Abs(RightM) <= (DetectLateralMaxM + MarginM));
    }

    inline void EscalateArc(FDirectionalArc& Arc, EThreatTier Tier, float Intensity)
    {
        if (Tier == EThreatTier::None || Intensity <= 0.f) return;
        if (static_cast<uint8>(Tier) > static_cast<uint8>(Arc.Tier))
        {
            Arc.Tier = Tier;
            Arc.TargetIntensity = Intensity;
        }
        else if (Tier == Arc.Tier)
        {
            Arc.TargetIntensity = FMath::Max(Arc.TargetIntensity, Intensity);
        }
    }

    inline void SmoothArc(FDirectionalArc& Arc, float Dt)
    {
        if (Arc.Tier != EThreatTier::None && Arc.TargetIntensity > 0.f)
        {
            Arc.DisplayTier = Arc.Tier;
            const float Alpha = (Dt > 0.f) ? (1.f - FMath::Exp(-Dt / ArcRiseTauS)) : 1.f;
            Arc.SmoothedIntensity = FMath::Lerp(Arc.SmoothedIntensity, Arc.TargetIntensity, Alpha);
        }
        else
        {
            const float Alpha = (Dt > 0.f) ? (1.f - FMath::Exp(-Dt / ArcDecayTauS)) : 1.f;
            Arc.SmoothedIntensity = FMath::Lerp(Arc.SmoothedIntensity, 0.f, Alpha);
            if (Arc.SmoothedIntensity < 0.015f)
            {
                Arc.SmoothedIntensity = 0.f;
                Arc.DisplayTier = EThreatTier::None;
            }
        }
    }

    inline void UpdateChannelBias(
        float& InOutNorm,
        bool& InOutHasThreat,
        bool bActiveNow,
        float TargetNorm,
        const FDirectionalArc& Arc,
        float Dt)
    {
        if (bActiveNow)
        {
            const float ClampedTarget = FMath::Clamp(TargetNorm, -1.f, 1.f);
            if (!InOutHasThreat || Arc.SmoothedIntensity < 0.02f || Dt <= 0.f)
            {
                InOutNorm = ClampedTarget;
            }
            else
            {
                const float Blend = 1.f - FMath::Exp(-Dt / BeaconPosTauS);
                InOutNorm = FMath::Lerp(InOutNorm, ClampedTarget, Blend);
            }
            InOutHasThreat = true;
        }
        else
        {
            InOutHasThreat = false;
            if (Arc.DisplayTier == EThreatTier::None && Arc.SmoothedIntensity <= 0.001f)
            {
                InOutNorm = 0.f;
            }
        }
    }

    inline float ComputeApproachingIntensity(double DistM)
    {
        const float ProxT = FMath::Clamp(
            float((OuterRangeM - DistM) / FMath::Max(1.0, double(OuterRangeM) - NearRangeM)),
            0.f, 1.f);
        return FMath::Lerp(0.35f, 0.55f, ProxT);
    }

    // HUD 2.2A: Unified through FHudRoundedBrushCache (bounded 128-entry LRU, zero private static TMap).
    const FSlateRoundedBoxBrush* GetTaperedBrush(float TopRadius, float BottomRadius)
    {
        return TourUI::FHudRoundedBrushCache::Get().AcquireRounded4Brush(
            FVector4(TopRadius, TopRadius, BottomRadius, BottomRadius),
            FLinearColor::Transparent,
            0.f);
    }

    // Draw a solid anti-aliased rotated rounded box centered at (CxSlate, CySlate).
    void DrawRotatedRoundedBox(
        const TourUI::FPanel& Panel,
        float CxSlate,
        float CySlate,
        float WSlate,
        float HSlate,
        float AngleRad,
        float TopRadiusSlate,
        float BottomRadiusSlate,
        const FLinearColor& Tint,
        int32 Depth)
    {
        if (Panel.Opacity <= 0.002f || WSlate <= 0.2f || HSlate <= 0.2f || Tint.A <= 0.002f) return;
        const FSlateRoundedBoxBrush* Brush = GetTaperedBrush(TopRadiusSlate, BottomRadiusSlate);
        if (!Brush) return;
        FSlateDrawElement::MakeRotatedBox(
            Panel.List,
            Panel.Z + Depth,
            Panel.At(CxSlate - WSlate * 0.5f, CySlate - HSlate * 0.5f, WSlate, HSlate),
            Brush,
            ESlateDrawEffect::None,
            AngleRad,
            TOptional<FVector2f>(),
            FSlateDrawElement::RelativeToElement,
            Panel.ModColor(Tint));
    }

    // Draw a crisp top-down solid GT3 racecar silhouette using native rotated rounded boxes.
    void DrawGtCarSilhouette(
        const TourUI::FPanel& Panel,
        float CxSlate,
        float CySlate,
        float WidthSlate,
        float LengthSlate,
        float RelativeYawRad,
        const FLinearColor& BodyColor,
        const FLinearColor& HaloColor,
        const FLinearColor& CanopyColor,
        bool bEgoCar,
        int32 BaseDepth)
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const float CosY = FMath::Cos(RelativeYawRad);
        const float SinY = FMath::Sin(RelativeYawRad);

        auto OffsetCenter = [&](float LocalRight, float LocalForward, float& OutX, float& OutY)
        {
            const float RotRight = LocalRight * CosY + LocalForward * SinY;
            const float RotForward = -LocalRight * SinY + LocalForward * CosY;
            OutX = CxSlate + RotRight;
            OutY = CySlate - RotForward;
        };

        const float NoseR = WidthSlate * 0.42f;
        const float TailR = WidthSlate * 0.16f;
        const float HaloPad = (bEgoCar ? 2.0f : 1.6f) * K;

        DrawRotatedRoundedBox(Panel, CxSlate, CySlate,
            WidthSlate + HaloPad, LengthSlate + HaloPad,
            RelativeYawRad, NoseR + HaloPad * 0.4f, TailR + HaloPad * 0.3f,
            HaloColor, BaseDepth);

        DrawRotatedRoundedBox(Panel, CxSlate, CySlate,
            WidthSlate, LengthSlate,
            RelativeYawRad, NoseR, TailR,
            BodyColor, BaseDepth + 1);

        float CanopyX = 0.f, CanopyY = 0.f;
        OffsetCenter(0.f, LengthSlate * 0.05f, CanopyX, CanopyY);
        const float CanopyW = WidthSlate * 0.62f;
        const float CanopyL = LengthSlate * 0.36f;
        DrawRotatedRoundedBox(Panel, CanopyX, CanopyY,
            CanopyW, CanopyL,
            RelativeYawRad, CanopyW * 0.38f, CanopyW * 0.18f,
            CanopyColor, BaseDepth + 2);

        float WingX = 0.f, WingY = 0.f;
        OffsetCenter(0.f, -LengthSlate * 0.42f, WingX, WingY);
        DrawRotatedRoundedBox(Panel, WingX, WingY,
            WidthSlate * 0.92f, FMath::Max(1.2f * K, LengthSlate * 0.08f),
            RelativeYawRad, 0.4f * K, 0.4f * K,
            CanopyColor, BaseDepth + 2);
    }

    // Pure Slate solid vector chevron pointing Left (DirX = -1) or Right (DirX = +1)
    // in 1920x1080 design coordinates. Uses stepped 1 px slices so DX12 & NullRHI
    // render razor-sharp triangles with zero external textures.
    void DrawSideChevron(
        const TourUI::FPanel& Panel,
        float BaseDesignX,
        float CenterDesignY,
        float WidthDesign,
        float HeightDesign,
        float DirX,
        const FLinearColor& Color,
        int32 Depth)
    {
        if (Color.A <= 0.002f || WidthDesign <= 0.5f || HeightDesign <= 1.f) return;
        const int32 Steps = FMath::Clamp(FMath::RoundToInt(WidthDesign), 3, 12);
        const float StepW = WidthDesign / float(Steps);
        for (int32 I = 0; I < Steps; ++I)
        {
            const float Frac = 1.f - (float(I) + 0.5f) / float(Steps);
            const float SliceH = FMath::Max(1.5f, HeightDesign * Frac);
            const float SliceX = (DirX < 0.f)
                ? (BaseDesignX - float(I + 1) * StepW)
                : (BaseDesignX + float(I) * StepW);
            Panel.HudBox(SliceX, CenterDesignY - SliceH * 0.5f, StepW + 0.35f, SliceH, Color, Depth);
        }
    }

    // Pure Slate solid vector downward chevron pointing South (toward rear traffic).
    void DrawDownChevron(
        const TourUI::FPanel& Panel,
        float CenterDesignX,
        float TopDesignY,
        float WidthDesign,
        float HeightDesign,
        const FLinearColor& Color,
        int32 Depth)
    {
        if (Color.A <= 0.002f || WidthDesign <= 1.f || HeightDesign <= 0.5f) return;
        const int32 Steps = FMath::Clamp(FMath::RoundToInt(HeightDesign), 3, 10);
        const float StepH = HeightDesign / float(Steps);
        for (int32 I = 0; I < Steps; ++I)
        {
            const float Frac = 1.f - (float(I) + 0.5f) / float(Steps);
            const float SliceW = FMath::Max(2.f, WidthDesign * Frac);
            const float SliceY = TopDesignY + float(I) * StepH;
            Panel.HudBox(CenterDesignX - SliceW * 0.5f, SliceY, SliceW, StepH + 0.35f, Color, Depth);
        }
    }

    // Render one vertical perimeter alert rail (Left: bLeft=true, Right: bLeft=false).
    void DrawVerticalAlertRail(
        const TourUI::FPanel& Panel,
        bool bLeft,
        const FDirectionalArc& Arc,
        float ForwardNorm,
        float MasterAlpha)
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const float RailX = bLeft ? LeftRailCoreDesignX : RightRailCoreDesignX;
        const float RailY = bLeft ? LeftRailDesignY : RightRailDesignY;
        const float RailW = bLeft ? LeftRailCoreDesignW : RightRailCoreDesignW;
        const float RailH = bLeft ? LeftRailDesignH : RightRailDesignH;
        const float TroughX = bLeft ? (LeftRailCoreDesignX + LeftRailCoreDesignW) : RightTroughDesignX;

        // 1. Crisp 4 px pure-black isolation trough separating the alert rail from the instrument bar.
        Panel.HudBox(TroughX, RailY, TroughDesignW, RailH,
            TourUI::ScaleAlpha(TourUI::RaceHud::Socket, MasterAlpha), 0);

        // 2. Dark opaque LED housing + subtle baseline track when radar is active.
        Panel.HudBox(RailX, RailY, RailW, RailH,
            TourUI::ScaleAlpha(TourUI::RaceHud::Socket, 0.96f * MasterAlpha), 0);
        Panel.HudBox(RailX + 1.5f, RailY + 2.f, RailW - 3.f, RailH - 4.f,
            TourUI::RGB(0xffffff, 0.10f * MasterAlpha), 1);
        const float OuterRuleX = bLeft ? RailX : (RailX + RailW - 1.f);
        Panel.HudRuleV(OuterRuleX, RailY, RailH,
            TourUI::ScaleAlpha(TourUI::RaceHud::Rule, 0.72f * MasterAlpha), 2);

        const float Effective = FMath::Clamp(Arc.SmoothedIntensity * MasterAlpha, 0.f, 1.f);
        if (Arc.DisplayTier == EThreatTier::None || Effective <= 0.01f)
        {
            return;
        }

        const bool bDanger = (Arc.DisplayTier == EThreatTier::Danger);
        const bool bClosing = (Arc.DisplayTier == EThreatTier::Closing);
        const FLinearColor TierCol = ResolveFlankRailColor(Arc.DisplayTier);

        // Bias vertical hotspot toward the rival's longitudinal position (-1 = rear/bottom, +1 = front/top).
        const float RailCenterY = RailY + RailH * 0.5f;
        const float MaxShiftY = bDanger ? 18.f : (bClosing ? 32.f : 40.f);
        const float HotspotCy = FMath::Clamp(
            RailCenterY - FMath::Clamp(ForwardNorm, -1.f, 1.f) * MaxShiftY,
            RailY + 18.f,
            RailY + RailH - 18.f);

        // 3. Soft outward bloom strictly contained within the 10 px chevron channel (zero TV CAM / Dock overlap).
        // HUD 2.3A: Zero-alloc stack gradient stops rendered via pooled POD box strips.
        const float BloomW = bDanger ? 10.f : (bClosing ? 8.f : 6.f);
        const float BloomX = bLeft ? (RailX - BloomW) : (RailX + RailW);
        const float BloomAlpha = (bDanger ? 0.44f : (bClosing ? 0.30f : 0.16f)) * Effective;
        FLinearColor BloomNear = TierCol;
        BloomNear.A = BloomAlpha;
        FLinearColor BloomFar = TierCol;
        BloomFar.A = 0.f;
        const FSlateGradientStop BloomStops[2] = {
            FSlateGradientStop(FVector2D(0.0, 0.0), bLeft ? BloomFar : BloomNear),
            FSlateGradientStop(FVector2D(1.0, 0.0), bLeft ? BloomNear : BloomFar)
        };
        Panel.GradientBoxZeroAlloc(BloomX * K, RailY * K, BloomW * K, RailH * K,
            MakeArrayView(BloomStops), Orient_Horizontal, 2, 6);

        // 4. Active LED rail bar with vertical gradient focused on HotspotCy.
        const float ActiveH = bDanger ? RailH : (bClosing ? 114.f : 78.f);
        const float ActiveY = FMath::Clamp(HotspotCy - ActiveH * 0.5f, RailY, RailY + RailH - ActiveH);
        const float PeakAlpha = bDanger
            ? FMath::Clamp(0.98f * Effective, 0.f, 1.f)
            : (bClosing
                ? FMath::Clamp(0.95f * Effective, 0.f, 1.f)
                : FMath::Clamp(TierCol.A * (0.65f + 0.70f * Effective), 0.f, 0.62f));

        FLinearColor EdgeCol = TierCol;
        EdgeCol.A = bDanger ? (0.78f * PeakAlpha) : (0.14f * PeakAlpha);
        FLinearColor PeakCol = TierCol;
        PeakCol.A = PeakAlpha;

        const float PeakFrac = FMath::Clamp((HotspotCy - ActiveY) / FMath::Max(1.f, ActiveH), 0.18f, 0.82f);
        const FSlateGradientStop BarStops[3] = {
            FSlateGradientStop(FVector2D(0.0, 0.0), EdgeCol),
            FSlateGradientStop(FVector2D(0.0, double(PeakFrac)), PeakCol),
            FSlateGradientStop(FVector2D(0.0, 1.0), EdgeCol)
        };
        Panel.GradientBoxZeroAlloc(RailX * K, ActiveY * K, RailW * K, ActiveH * K,
            MakeArrayView(BarStops), Orient_Vertical, 3, 12);

        // 5. Crisp bright LED core filament on Closing & Danger so alerts read instantly even during hard braking.
        if (bDanger || bClosing)
        {
            const float CoreH = bDanger ? 108.f : 72.f;
            const float CoreY = FMath::Clamp(HotspotCy - CoreH * 0.5f, RailY + 8.f, RailY + RailH - 8.f - CoreH);
            const FLinearColor CoreCol = bDanger
                ? TourUI::RGB(0xffd6d9, 0.96f * Effective)
                : TourUI::RGB(0xfff0cc, 0.86f * Effective);
            Panel.HudBox(RailX + 2.5f, CoreY, 3.f, CoreH, CoreCol, 4);
        }

        // 6. Outward directional chevron (◄ left / ► right), strictly inside [478..486] or [1434..1442].
        const float ChevW = bDanger ? 8.f : (bClosing ? 7.f : 6.f);
        const float ChevH = bDanger ? 20.f : (bClosing ? 16.f : 12.f);
        const float ChevBaseX = bLeft ? (RailX - 2.f) : (RailX + RailW + 2.f);
        const float ChevDir = bLeft ? -1.f : 1.f;
        FLinearColor ChevCol = TierCol;
        ChevCol.A = bDanger ? (0.98f * Effective) : (bClosing ? (0.92f * Effective) : FMath::Min(0.65f, PeakAlpha * 1.15f));
        DrawSideChevron(Panel, ChevBaseX, HotspotCy, ChevW, ChevH, ChevDir, ChevCol, 5);

        if (bDanger)
        {
            // Crisp bright inner core on Danger chevron for unmistakable door-to-door peripheral contrast.
            DrawSideChevron(Panel, ChevBaseX, HotspotCy, 4.f, 10.f, ChevDir,
                TourUI::RGB(0xffecee, 0.90f * Effective), 6);
        }
    }

    // Render bottom rear sliding-beacon rail (640..1280, y=1060..1068) + downward chevron (y=1070..1076).
    void DrawRearAlertRail(
        const TourUI::FPanel& Panel,
        const FDirectionalArc& Arc,
        float ClosestRearRightNorm,
        float MasterAlpha)
    {
        constexpr float K = TourHudLayout::DesignToSlate;

        // 1. Crisp 4 px pure-black isolation trough below the 920x152 bottom strip (y=1056..1060).
        Panel.HudBox(RearRailDesignX, RearTroughDesignY, RearRailDesignW, TroughDesignW,
            TourUI::ScaleAlpha(TourUI::RaceHud::Socket, MasterAlpha), 0);

        // 2. Dark opaque rear LED housing + dim baseline track + subtle centerline tick.
        Panel.HudBox(RearRailDesignX, RearRailDesignY, RearRailDesignW, RearRailDesignH,
            TourUI::ScaleAlpha(TourUI::RaceHud::Socket, 0.96f * MasterAlpha), 0);
        Panel.HudBox(RearRailDesignX + 2.f, RearRailDesignY + 2.f, RearRailDesignW - 4.f, RearRailDesignH - 4.f,
            TourUI::RGB(0xffffff, 0.10f * MasterAlpha), 1);
        Panel.HudRuleH(RearRailDesignX, RearRailDesignY + RearRailDesignH - 1.f, RearRailDesignW,
            TourUI::ScaleAlpha(TourUI::RaceHud::Rule, 0.65f * MasterAlpha), 2);
        Panel.HudBox(TourHudLayout::StripSpeedCenterDesignX - 0.5f, RearRailDesignY + 1.f, 1.f, RearRailDesignH - 2.f,
            TourUI::RGB(0xffffff, 0.22f * MasterAlpha), 2);

        const float Effective = FMath::Clamp(Arc.SmoothedIntensity * MasterAlpha, 0.f, 1.f);
        if (Arc.DisplayTier == EThreatTier::None || Effective <= 0.01f)
        {
            return;
        }

        const bool bDanger = (Arc.DisplayTier == EThreatTier::Danger);
        const bool bClosing = (Arc.DisplayTier == EThreatTier::Closing);
        const FLinearColor TierCol = ResolveRearRailColor(Arc.DisplayTier);

        const float WashW = bDanger ? RearRailDesignW : (bClosing ? 420.f : 320.f);
        const float BeaconW = bDanger ? 220.f : (bClosing ? 140.f : 104.f);
        const float CoreW = bDanger ? 68.f : (bClosing ? 48.f : 38.f);

        const float BeaconCx = ComputeRearBeaconCenterDesignX(ClosestRearRightNorm, BeaconW * 0.5f);
        const float WashX = FMath::Clamp(BeaconCx - WashW * 0.5f, RearRailDesignX, RearRailDesignX + RearRailDesignW - WashW);
        const float WashPeakFrac = FMath::Clamp((BeaconCx - WashX) / FMath::Max(1.f, WashW), 0.12f, 0.88f);

        const float PeakAlpha = bDanger
            ? FMath::Clamp(0.98f * Effective, 0.f, 1.f)
            : (bClosing
                ? FMath::Clamp(0.94f * Effective, 0.f, 1.f)
                : FMath::Clamp(0.84f * (0.45f + 0.55f * Effective), 0.f, 0.88f));

        {
            TourUI::FPanel::FScopedClip RailClip(Panel, RearRailDesignX, RearRailDesignY, RearRailDesignW, RearRailDesignH);

            // Soft horizontal wash centered on BeaconCx (HUD 2.3A zero-alloc stack gradient stops).
            FLinearColor WashEdge = TierCol;
            WashEdge.A = bDanger ? (0.36f * PeakAlpha) : (0.06f * PeakAlpha);
            FLinearColor WashPeak = TierCol;
            WashPeak.A = 0.82f * PeakAlpha;
            const FSlateGradientStop WashStops[3] = {
                FSlateGradientStop(FVector2D(0.0, 0.0), WashEdge),
                FSlateGradientStop(FVector2D(double(WashPeakFrac), 0.0), WashPeak),
                FSlateGradientStop(FVector2D(1.0, 0.0), WashEdge)
            };
            Panel.GradientBoxZeroAlloc(WashX * K, RearRailDesignY * K, WashW * K, RearRailDesignH * K,
                MakeArrayView(WashStops), Orient_Horizontal, 3, 16);

            // Solid sliding beacon hotspot tracking ClosestRearRightNorm.
            FLinearColor BeaconCol = TierCol;
            BeaconCol.A = PeakAlpha;
            Panel.HudBox(BeaconCx - BeaconW * 0.5f, RearRailDesignY, BeaconW, RearRailDesignH, BeaconCol, 4);

            // Crisp bright LED core filament inside the beacon.
            const FLinearColor CoreCol = bDanger
                ? TourUI::RGB(0xffd6d9, 0.96f * PeakAlpha)
                : (bClosing
                    ? TourUI::RGB(0xfff5d6, 0.92f * PeakAlpha)
                    : TourUI::RGB(0xe0f2fe, 0.90f * PeakAlpha));
            Panel.HudBox(BeaconCx - CoreW * 0.5f, RearRailDesignY + 1.5f, CoreW, RearRailDesignH - 3.f, CoreCol, 5);
        }

        // Downward directional chevron ▼ tracking BeaconCx, cleanly inside y=1070..1076 (4 px inside 1080p).
        const float ChevW = bDanger ? 18.f : (bClosing ? 16.f : 14.f);
        const float ChevH = 6.f;
        const float ChevCx = FMath::Clamp(BeaconCx, RearRailDesignX + 12.f, RearRailDesignX + RearRailDesignW - 12.f);
        FLinearColor ChevCol = TierCol;
        ChevCol.A = PeakAlpha;
        DrawDownChevron(Panel, ChevCx, RearRailDesignY + RearRailDesignH + 2.f, ChevW, ChevH, ChevCol, 5);
    }

    // Render the flush auto-show right micro-radar dock (112x152 @ 1448, 904).
    void DrawMicroRadarDock(
        const TourUI::FPanel& Panel,
        const FRuntimeState& Radar,
        float Alpha)
    {
        constexpr float K = TourHudLayout::DesignToSlate;

        // 1. Flat opaque charcoal surface + dark header + crisp 1 px #414144 square border (Item 281).
        Panel.HudBox(DockDesignX, DockDesignY, DockDesignW, DockDesignH,
            TourUI::ScaleAlpha(TourUI::RaceHud::Surface, Alpha), 0);
        Panel.HudBox(DockDesignX, DockDesignY, DockDesignW, DockHeaderDesignH,
            TourUI::ScaleAlpha(TourUI::RaceHud::Header, Alpha), 1);
        Panel.HudRuleH(DockDesignX, DockDesignY + DockHeaderDesignH, DockDesignW,
            TourUI::ScaleAlpha(TourUI::RaceHud::Rule, Alpha), 2);

        // Minimal strictly English-only header ("PROX" / "26M", HUD 2.2B 11 px Bold, min 10 px, caps 52 / 44).
        Panel.HudText(DockDesignX + 8.f, DockDesignY + 14.f, FString(DockHeaderLabel), TourUI::MicroFontHud::RadarProxEm,
            TourUI::ScaleAlpha(TourUI::RaceHud::Secondary, Alpha), -1, "Bold", false, 3,
            TourUI::MicroFontHud::RadarProxMaxW, TourUI::MicroFontHud::RadarProxMinEm);
        Panel.HudText(DockDesignX + DockDesignW - 8.f, DockDesignY + 14.f, FString(DockRangeLabel), TourUI::MicroFontHud::RadarRangeEm,
            TourUI::ScaleAlpha(TourUI::RaceHud::NeutralBar, Alpha), +1, "Bold", true, 3,
            TourUI::MicroFontHud::RadarRangeMaxW, TourUI::MicroFontHud::RadarRangeMinEm);

        // 2. Clipped tactical 2D radar body (1449..1559, 925..1055).
        {
            TourUI::FPanel::FScopedClip BodyClip(
                Panel,
                DockDesignX + 1.f,
                DockDesignY + DockHeaderDesignH + 1.f,
                DockDesignW - 2.f,
                DockDesignH - DockHeaderDesignH - 2.f);

            const float Cx = DockCenterDesignX * K;
            const float Cy = DockCenterDesignY * K;
            const float PxPerM = DockPxPerMDesign * K;

            // Range rings (8 m inner, 16 m outer) + subtle hairline crosshairs.
            const float R8 = InnerRingM * PxPerM;
            const float R16 = MidRingM * PxPerM;
            const bool bDangerTint = Radar.HasDangerThreat();
            const FLinearColor InnerRingCol = bDangerTint
                ? TourUI::ScaleAlpha(TourUI::RaceHud::RadarDanger, 0.64f * Alpha)
                : TourUI::RGB(0xffffff, 0.22f * Alpha);
            Panel.CircleStroke(Cx, Cy, R8, InnerRingCol, (bDangerTint ? 1.3f : 1.0f) * K, 36, 2);
            Panel.CircleStroke(Cx, Cy, R16, TourUI::RGB(0xffffff, 0.14f * Alpha), 1.0f * K, 44, 2);

            const FLinearColor CrossCol = TourUI::RGB(0xffffff, 0.10f * Alpha);
            Panel.Line(
                TourUI::V(Cx, (DockDesignY + DockHeaderDesignH + 4.f) * K),
                TourUI::V(Cx, (DockDesignY + DockDesignH - 4.f) * K), CrossCol, 1.0f * K, 2);
            Panel.Line(
                TourUI::V((DockDesignX + 4.f) * K, Cy),
                TourUI::V((DockDesignX + DockDesignW - 4.f) * K, Cy), CrossCol, 1.0f * K, 2);

            // Crisp nose-up heading tick at top center of dock body.
            const float TickTopY = (DockDesignY + DockHeaderDesignH + 4.f) * K;
            Panel.Poly3(
                TourUI::V(Cx - 4.f * K, TickTopY + 4.f * K),
                TourUI::V(Cx, TickTopY),
                TourUI::V(Cx + 4.f * K, TickTopY + 4.f * K),
                TourUI::ScaleAlpha(TourUI::RaceHud::Primary, 0.65f * Alpha), 1.3f * K, 3);

            // Synchronized inner edge accent strips mirroring Left / Right / Rear LED rails.
            const float LeftEff = FMath::Clamp(Radar.LeftArc.SmoothedIntensity * Alpha, 0.f, 1.f);
            if (Radar.LeftArc.DisplayTier != EThreatTier::None && LeftEff > 0.01f)
            {
                FLinearColor C = ResolveFlankRailColor(Radar.LeftArc.DisplayTier);
                C.A = (Radar.LeftArc.DisplayTier == EThreatTier::Approaching) ? (0.58f * LeftEff) : (0.95f * LeftEff);
                const float StripH = (Radar.LeftArc.DisplayTier == EThreatTier::Danger) ? 100.f : 68.f;
                const float StripCy = FMath::Clamp(
                    DockCenterDesignY - Radar.ClosestLeftForwardNorm * 26.f,
                    DockDesignY + DockHeaderDesignH + 4.f + StripH * 0.5f,
                    DockDesignY + DockDesignH - 4.f - StripH * 0.5f);
                Panel.HudBox(DockDesignX + 1.f, StripCy - StripH * 0.5f, 3.5f, StripH, C, 3);
            }

            const float RightEff = FMath::Clamp(Radar.RightArc.SmoothedIntensity * Alpha, 0.f, 1.f);
            if (Radar.RightArc.DisplayTier != EThreatTier::None && RightEff > 0.01f)
            {
                FLinearColor C = ResolveFlankRailColor(Radar.RightArc.DisplayTier);
                C.A = (Radar.RightArc.DisplayTier == EThreatTier::Approaching) ? (0.58f * RightEff) : (0.95f * RightEff);
                const float StripH = (Radar.RightArc.DisplayTier == EThreatTier::Danger) ? 100.f : 68.f;
                const float StripCy = FMath::Clamp(
                    DockCenterDesignY - Radar.ClosestRightForwardNorm * 26.f,
                    DockDesignY + DockHeaderDesignH + 4.f + StripH * 0.5f,
                    DockDesignY + DockDesignH - 4.f - StripH * 0.5f);
                Panel.HudBox(DockDesignX + DockDesignW - 4.5f, StripCy - StripH * 0.5f, 3.5f, StripH, C, 3);
            }

            const float RearEff = FMath::Clamp(Radar.RearArc.SmoothedIntensity * Alpha, 0.f, 1.f);
            if (Radar.RearArc.DisplayTier != EThreatTier::None && RearEff > 0.01f)
            {
                FLinearColor C = ResolveRearRailColor(Radar.RearArc.DisplayTier);
                C.A = (Radar.RearArc.DisplayTier == EThreatTier::Approaching) ? (0.78f * RearEff) : (0.95f * RearEff);
                const float StripW = (Radar.RearArc.DisplayTier == EThreatTier::Danger) ? 92.f : 64.f;
                const float StripCx = FMath::Clamp(
                    DockCenterDesignX + Radar.ClosestRearRightNorm * 24.f,
                    DockDesignX + 5.f + StripW * 0.5f,
                    DockDesignX + DockDesignW - 5.f - StripW * 0.5f);
                Panel.HudBox(StripCx - StripW * 0.5f, DockDesignY + DockDesignH - 4.5f, StripW, 3.5f, C, 3);
            }

            // Rival 2D car silhouettes with exact relative position & yaw angle.
            constexpr float IconScale = 1.48f;
            for (const FRivalBlip& Blip : Radar.Blips)
            {
                const float BlipAlpha = Alpha * Blip.RimAlpha;
                if (BlipAlpha <= 0.01f) continue;

                const float Bx = Cx + float(Blip.RightM) * PxPerM;
                const float By = Cy - float(Blip.ForwardM) * PxPerM;
                const float Bw = FMath::Max(7.0f * K, float(Blip.WidthM) * PxPerM * IconScale);
                const float Bl = FMath::Max(15.0f * K, float(Blip.LengthM) * PxPerM * IconScale);

                FLinearColor BodyCol;
                FLinearColor HaloCol;
                if (Blip.Tier == EThreatTier::Danger)
                {
                    BodyCol = TourUI::ScaleAlpha(TourUI::RaceHud::RadarDanger, 0.98f * BlipAlpha);
                    HaloCol = TourUI::ScaleAlpha(TourUI::RaceHud::RadarDangerHalo, 0.92f * BlipAlpha);
                }
                else if (Blip.Tier == EThreatTier::Closing)
                {
                    BodyCol = TourUI::ScaleAlpha(TourUI::RaceHud::RadarFlankClosing, 0.97f * BlipAlpha);
                    HaloCol = TourUI::ScaleAlpha(TourUI::RaceHud::RadarClosingHalo, 0.90f * BlipAlpha);
                }
                else
                {
                    const bool bMostlyRear = (Blip.ForwardM < -0.5 * Radar.EgoLengthM)
                        && (FMath::Abs(Blip.RightM) <= FMath::Abs(Blip.ForwardM) * 0.72);
                    FLinearColor ApproachBase = bMostlyRear
                        ? TourUI::RaceHud::RadarRearApproach
                        : TourUI::RaceHud::RadarFlankApproach;
                    ApproachBase.A = 1.f;
                    BodyCol = TourUI::ScaleAlpha(ApproachBase, (bMostlyRear ? 0.94f : 0.92f) * BlipAlpha);
                    HaloCol = TourUI::ScaleAlpha(TourUI::RaceHud::Socket, 0.90f * BlipAlpha);
                }
                const FLinearColor CanopyCol = TourUI::ScaleAlpha(TourUI::RaceHud::Surface, 0.88f * BlipAlpha);

                DrawGtCarSilhouette(Panel, Bx, By, Bw, Bl,
                    float(Blip.RelativeYawRad), BodyCol, HaloCol, CanopyCol, /*bEgoCar=*/false, 5);
            }

            // Ego car silhouette at dock center (bright white fill + crisp #090909 halo).
            const float EgoW = FMath::Max(7.5f * K, float(Radar.EgoWidthM) * PxPerM * 1.55f);
            const float EgoL = FMath::Max(16.0f * K, float(Radar.EgoLengthM) * PxPerM * 1.55f);
            DrawGtCarSilhouette(Panel, Cx, Cy, EgoW, EgoL, 0.f,
                TourUI::ScaleAlpha(TourUI::RaceHud::Primary, 0.99f * Alpha),
                TourUI::ScaleAlpha(TourUI::RaceHud::Socket, 0.95f * Alpha),
                TourUI::ScaleAlpha(TourUI::RaceHud::Surface, 0.90f * Alpha),
                /*bEgoCar=*/true, 7);
        }

        // 3. Outer 1 px square structural border (#414144) matching Item 281 aesthetic.
        const FLinearColor BorderCol = TourUI::ScaleAlpha(TourUI::RaceHud::Rule, Alpha);
        Panel.HudRuleH(DockDesignX, DockDesignY, DockDesignW, BorderCol, 9);
        Panel.HudRuleH(DockDesignX, DockDesignY + DockDesignH - 1.f, DockDesignW, BorderCol, 9);
        Panel.HudRuleV(DockDesignX, DockDesignY, DockDesignH, BorderCol, 9);
        Panel.HudRuleV(DockDesignX + DockDesignW - 1.f, DockDesignY, DockDesignH, BorderCol, 9);
    }
}

FLinearColor ResolveRearRailColor(EThreatTier Tier)
{
    switch (Tier)
    {
    case EThreatTier::Approaching: return TourUI::RaceHud::RadarRearApproach;
    case EThreatTier::Closing:     return TourUI::RaceHud::RadarRearClosing;
    case EThreatTier::Danger:      return TourUI::RaceHud::RadarDanger;
    default:                       return FLinearColor(0.f, 0.f, 0.f, 0.f);
    }
}

FLinearColor ResolveFlankRailColor(EThreatTier Tier)
{
    switch (Tier)
    {
    case EThreatTier::Approaching: return TourUI::RaceHud::RadarFlankApproach;
    case EThreatTier::Closing:     return TourUI::RaceHud::RadarFlankClosing;
    case EThreatTier::Danger:      return TourUI::RaceHud::RadarDanger;
    default:                       return FLinearColor(0.f, 0.f, 0.f, 0.f);
    }
}

bool IsLaunchRadarSuppressed(
    bool bStandingStartEnabled,
    double RaceElapsedS,
    double FocusSpeedKph,
    double AbsSteerDeg)
{
    if (!bStandingStartEnabled || !FMath::IsFinite(RaceElapsedS) || RaceElapsedS < 0.0)
    {
        return false;
    }
    if (RaceElapsedS >= LaunchSuppressDurationS)
    {
        return false;
    }
    const double SafeSpeed = FMath::IsFinite(FocusSpeedKph) ? FMath::Abs(FocusSpeedKph) : 0.0;
    const double SafeSteer = FMath::IsFinite(AbsSteerDeg) ? FMath::Abs(AbsSteerDeg) : 0.0;
    // Suppress while low-speed (< 25 km/h) OR accelerating straight off the staggered grid (|steer| <= 10 deg).
    // If the driver steers aggressively (> 10 deg) above 25 km/h, wake radar immediately for side-by-side safety.
    return (SafeSpeed < LaunchSuppressSpeedKph) || (SafeSteer <= LaunchSuppressMaxSteerDeg);
}

bool ShouldUpdateProximityRadar(
    bool bParticipantCar,
    bool bHudVisible,
    bool bRadarEnabled,
    bool bInMenu,
    bool bSettingsOpen,
    bool bPauseOpen,
    bool bResultsOpen,
    bool bFinishBlocking,
    bool bInspect,
    bool bHasRoute,
    bool bMultiCarSession,
    bool bStartHoldActive,
    bool bSpectateBroadcastActive,
    bool bTvBroadcastCameraActive,
    bool bStandingStartEnabled,
    double RaceElapsedS,
    double FocusSpeedKph,
    double AbsSteerDeg)
{
    return !bParticipantCar
        && bHudVisible
        && bRadarEnabled
        && !bInMenu
        && !bSettingsOpen
        && !bPauseOpen
        && !bResultsOpen
        && !bFinishBlocking
        && !bInspect
        && bHasRoute
        && bMultiCarSession
        && !bStartHoldActive
        && !bSpectateBroadcastActive
        && !bTvBroadcastCameraActive
        && !IsLaunchRadarSuppressed(bStandingStartEnabled, RaceElapsedS, FocusSpeedKph, AbsSteerDeg);
}

float ComputeRearBeaconCenterDesignX(float ClosestRearRightNorm, float HalfBeaconWidthDesign)
{
    const float SafeHalf = FMath::Clamp(HalfBeaconWidthDesign, 0.f, RearRailDesignW * 0.5f);
    const float MinCx = RearRailDesignX + SafeHalf;
    const float MaxCx = RearRailDesignX + RearRailDesignW - SafeHalf;
    const float RailCenter = RearRailDesignX + RearRailDesignW * 0.5f;
    const float Travel = FMath::Max(0.f, (RearRailDesignW * 0.5f) - SafeHalf);
    const float ClampedNorm = FMath::IsFinite(ClosestRearRightNorm)
        ? FMath::Clamp(ClosestRearRightNorm, -1.f, 1.f)
        : 0.f;
    return FMath::Clamp(RailCenter + ClampedNorm * Travel, MinCx, MaxCx);
}

FOptionALayoutRects ComputeOptionALayoutRects(
    bool bHudVisible, bool bRadarEnabled,
    bool bInMenu, bool bSettingsOpen, bool bPauseOpen, bool bResultsOpen, bool bInspect)
{
    FOptionALayoutRects Out;
    if (!bHudVisible || !bRadarEnabled || bInMenu || bSettingsOpen || bPauseOpen || bResultsOpen || bInspect)
    {
        return Out;
    }

    constexpr float K = TourHudLayout::DesignToSlate;
    auto MakeRect = [](float X, float Y, float W, float H) -> FTourHudRect
    {
        FTourHudRect R;
        R.X = X * K;
        R.Y = Y * K;
        R.W = W * K;
        R.H = H * K;
        R.bVisible = true;
        return R;
    };

    Out.LeftRail      = MakeRect(LeftRailFootprintDesignX, LeftRailDesignY, LeftRailFootprintDesignW, LeftRailDesignH);
    Out.LeftRailCore  = MakeRect(LeftRailCoreDesignX, LeftRailDesignY, LeftRailCoreDesignW, LeftRailDesignH);
    Out.RightRail     = MakeRect(RightRailFootprintDesignX, RightRailDesignY, RightRailFootprintDesignW, RightRailDesignH);
    Out.RightRailCore = MakeRect(RightRailCoreDesignX, RightRailDesignY, RightRailCoreDesignW, RightRailDesignH);
    Out.RearRail      = MakeRect(RearRailDesignX, RearRailFootprintDesignY, RearRailDesignW, RearRailFootprintDesignH);
    Out.RearRailCore  = MakeRect(RearRailDesignX, RearRailDesignY, RearRailDesignW, RearRailDesignH);
    Out.MicroDock     = MakeRect(DockDesignX, DockDesignY, DockDesignW, DockDesignH);
    return Out;
}

FTourHudRect ComputeRadarRect(
    bool bHudVisible, bool bRadarEnabled,
    bool bInMenu, bool bSettingsOpen, bool bPauseOpen, bool bResultsOpen, bool bInspect)
{
    return ComputeOptionALayoutRects(
        bHudVisible, bRadarEnabled, bInMenu, bSettingsOpen, bPauseOpen, bResultsOpen, bInspect).MicroDock;
}

void ProjectRivalToEgoLocal(
    const FCarPoseInput& Focus,
    const FCarPoseInput& Rival,
    double& OutForwardM,
    double& OutRightM,
    double& OutRelativeYawRad,
    double& OutClosingSpeedMps)
{
    FVector2D Fwd2D(Focus.WorldForward.X, Focus.WorldForward.Y);
    if (!Fwd2D.Normalize(1.e-6))
    {
        Fwd2D = FVector2D(1.0, 0.0);
    }
    // UE left-handed Z-up coordinate system: +X forward, +Y right -> Right2D = (-Fwd.Y, +Fwd.X).
    const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);

    const FVector2D Delta2DM(
        (Rival.WorldPosCm.X - Focus.WorldPosCm.X) * 0.01,
        (Rival.WorldPosCm.Y - Focus.WorldPosCm.Y) * 0.01);

    OutForwardM = FVector2D::DotProduct(Delta2DM, Fwd2D);
    OutRightM = FVector2D::DotProduct(Delta2DM, Right2D);

    FVector2D RivalFwd2D(Rival.WorldForward.X, Rival.WorldForward.Y);
    if (!RivalFwd2D.Normalize(1.e-6))
    {
        RivalFwd2D = Fwd2D;
    }
    const double RelFwd = FVector2D::DotProduct(RivalFwd2D, Fwd2D);
    const double RelRight = FVector2D::DotProduct(RivalFwd2D, Right2D);
    // +angle rotates clockwise (toward +Right on the nose-up radar).
    OutRelativeYawRad = FMath::Atan2(RelRight, RelFwd);

    const FVector2D RelVel2DMps(
        (Rival.WorldVelCmps.X - Focus.WorldVelCmps.X) * 0.01,
        (Rival.WorldVelCmps.Y - Focus.WorldVelCmps.Y) * 0.01);
    const double DistM = Delta2DM.Size();
    if (DistM > 1.e-4)
    {
        // Positive when rival is closing distance toward focus car.
        OutClosingSpeedMps = -FVector2D::DotProduct(RelVel2DMps, Delta2DM / DistM);
    }
    else
    {
        OutClosingSpeedMps = 0.0;
    }
}

void UpdateState(
    FRuntimeState& State,
    float Dt,
    bool bAllowed,
    const FCarPoseInput& Focus,
    TArrayView<const FCarPoseInput> Rivals)
{
    if (!bAllowed)
    {
        State.Reset();
        return;
    }

    const float SafeDt = FMath::Clamp(FMath::IsFinite(Dt) ? Dt : 0.f, 0.f, 0.25f);
    const double EgoLen = SanitizeLengthM(Focus.LengthM);
    const double EgoWid = SanitizeWidthM(Focus.WidthM);
    State.EgoLengthM = EgoLen;
    State.EgoWidthM = EgoWid;

    State.Blips.Reset();
    State.LeftArc.Tier = EThreatTier::None;
    State.LeftArc.TargetIntensity = 0.f;
    State.RightArc.Tier = EThreatTier::None;
    State.RightArc.TargetIntensity = 0.f;
    State.RearArc.Tier = EThreatTier::None;
    State.RearArc.TargetIntensity = 0.f;

    bool bAnyInEntryEnvelope = false;
    bool bAnyInHoldEnvelope = false;

    // Track highest-priority (highest tier, tie-break closest distance) contributor per channel.
    EThreatTier BestRearTier = EThreatTier::None;
    double BestRearDistM = double(OuterRangeM) + 1.0;
    float TargetRearRightNorm = 0.f;

    EThreatTier BestLeftTier = EThreatTier::None;
    double BestLeftDistM = double(OuterRangeM) + 1.0;
    float TargetLeftForwardNorm = 0.f;

    EThreatTier BestRightTier = EThreatTier::None;
    double BestRightDistM = double(OuterRangeM) + 1.0;
    float TargetRightForwardNorm = 0.f;

    auto RecordChannel = [](
        FDirectionalArc& Arc,
        EThreatTier Tier,
        float Intensity,
        double DistM,
        float BiasNorm,
        EThreatTier& BestTier,
        double& BestDistM,
        float& OutBiasNorm)
    {
        EscalateArc(Arc, Tier, Intensity);
        const bool bHigherTier = static_cast<uint8>(Tier) > static_cast<uint8>(BestTier);
        const bool bSameTierCloser = (Tier == BestTier) && (DistM < BestDistM);
        if (bHigherTier || bSameTierCloser)
        {
            BestTier = Tier;
            BestDistM = DistM;
            OutBiasNorm = FMath::Clamp(BiasNorm, -1.f, 1.f);
        }
    };

    for (const FCarPoseInput& Rival : Rivals)
    {
        double ForwardM = 0.0, RightM = 0.0, RelYawRad = 0.0, ClosingMps = 0.0;
        ProjectRivalToEgoLocal(Focus, Rival, ForwardM, RightM, RelYawRad, ClosingMps);

        const double DistM = FMath::Sqrt(ForwardM * ForwardM + RightM * RightM);
        if (!FMath::IsFinite(DistM)) continue;

        if (IsInsideEnvelope(ForwardM, RightM, DistM, 0.0))
        {
            bAnyInEntryEnvelope = true;
            bAnyInHoldEnvelope = true;
        }
        else if (IsInsideEnvelope(ForwardM, RightM, DistM, HysteresisMarginM))
        {
            bAnyInHoldEnvelope = true;
        }

        // Only populate blips inside the radar display radius.
        if (DistM > OuterRangeM)
        {
            continue;
        }

        const double RivalLen = SanitizeLengthM(Rival.LengthM);
        const double RivalWid = SanitizeWidthM(Rival.WidthM);
        const double HalfLenSum = 0.5 * (EgoLen + RivalLen);
        const double AbsLongM = FMath::Abs(ForwardM);
        const double AbsLatM = FMath::Abs(RightM);
        const double LongBumperGapM = FMath::Max(0.0, AbsLongM - HalfLenSum);

        const bool bSideBySide = (AbsLongM <= HalfLenSum + SideOverlapLongPadM) && (AbsLatM <= SideOverlapLatMaxM);
        const bool bImminentBumper = (LongBumperGapM <= ImminentBumperGapM) && (AbsLatM <= ImminentBumperLatMaxM);
        const bool bBehind = (ForwardM < 0.0);
        const bool bRapidRearApproach = bBehind && (ClosingMps >= RapidClosingSpeedMps)
            && (DistM <= RapidClosingRangeM) && (AbsLatM <= 6.5);
        const bool bNear = (DistM <= NearRangeM);

        EThreatTier Tier = EThreatTier::Approaching;
        if (bSideBySide || bImminentBumper)
        {
            Tier = EThreatTier::Danger;
        }
        else if (bNear || bRapidRearApproach)
        {
            Tier = EThreatTier::Closing;
        }

        // Smooth edge fade from 23.5 m to 26.0 m so blips glide softly onto the dock edge.
        const float RimAlpha = (DistM <= OuterRangeM - 2.5)
            ? 1.f
            : FMath::Clamp(float((OuterRangeM - DistM) / 2.5), 0.f, 1.f);

        FRivalBlip Blip;
        Blip.ForwardM = ForwardM;
        Blip.RightM = RightM;
        Blip.DistanceM = DistM;
        Blip.RelativeYawRad = RelYawRad;
        Blip.ClosingSpeedMps = ClosingMps;
        Blip.LengthM = RivalLen;
        Blip.WidthM = RivalWid;
        Blip.RimAlpha = RimAlpha;
        Blip.Tier = Tier;
        Blip.bSideBySide = bSideBySide;
        State.Blips.Add(Blip);

        const float RearBiasNorm = FMath::Clamp(float(RightM / RearBeaconLateralSpanM), -1.f, 1.f);
        const float FlankBiasNorm = FMath::Clamp(float(ForwardM / FlankLongitudinalSpanM), -1.f, 1.f);

        // Escalate independent 3-way directional rails (Left, Right, Rear) across ALL 3 tiers.
        if (bSideBySide)
        {
            const float LatProx = FMath::Clamp(
                1.f - 0.32f * float(FMath::Max(0.0, AbsLatM - 2.4) / (SideOverlapLatMaxM - 2.4)),
                0.68f, 1.f);
            if (RightM < 0.0)
            {
                RecordChannel(State.LeftArc, EThreatTier::Danger, LatProx, DistM, FlankBiasNorm,
                    BestLeftTier, BestLeftDistM, TargetLeftForwardNorm);
            }
            else
            {
                RecordChannel(State.RightArc, EThreatTier::Danger, LatProx, DistM, FlankBiasNorm,
                    BestRightTier, BestRightDistM, TargetRightForwardNorm);
            }
            // If rival is also tucked right into rear quarter while overlapping, light Rear too.
            if (ForwardM < -HalfLenSum * 0.55 && AbsLatM <= 3.0)
            {
                RecordChannel(State.RearArc, EThreatTier::Danger, 0.78f, DistM, RearBiasNorm,
                    BestRearTier, BestRearDistM, TargetRearRightNorm);
            }
        }
        else if (bBehind)
        {
            const double LatRatio = AbsLatM / FMath::Max(1.0, AbsLongM);
            if (Tier == EThreatTier::Danger || Tier == EThreatTier::Closing)
            {
                const float RearProx = (Tier == EThreatTier::Danger)
                    ? 1.0f
                    : FMath::Clamp(1.f - float((DistM - 6.0) / 10.0), 0.52f, 0.92f);

                if (LatRatio <= 0.68)
                {
                    RecordChannel(State.RearArc, Tier, RearProx, DistM, RearBiasNorm,
                        BestRearTier, BestRearDistM, TargetRearRightNorm);
                }
                // Rear-quarter blind spot diving on either side lights the flank rail independently.
                if (AbsLatM >= 1.8 && AbsLongM <= HalfLenSum + 4.5)
                {
                    if (RightM < 0.0)
                    {
                        RecordChannel(State.LeftArc, Tier, RearProx * 0.85f, DistM, FlankBiasNorm,
                            BestLeftTier, BestLeftDistM, TargetLeftForwardNorm);
                    }
                    else
                    {
                        RecordChannel(State.RightArc, Tier, RearProx * 0.85f, DistM, FlankBiasNorm,
                            BestRightTier, BestRightDistM, TargetRightForwardNorm);
                    }
                }
            }
            else
            {
                // Option A: subtle Approaching (10..26 m) output so players feel slipstream & flank traffic early.
                const float ApproachInt = ComputeApproachingIntensity(DistM);
                if (LatRatio <= 0.68)
                {
                    RecordChannel(State.RearArc, EThreatTier::Approaching, ApproachInt, DistM, RearBiasNorm,
                        BestRearTier, BestRearDistM, TargetRearRightNorm);
                }
                if ((AbsLatM >= 2.2 && LatRatio >= 0.16 && AbsLatM <= DetectLateralMaxM) || (LatRatio > 0.68 && AbsLatM <= DetectLateralMaxM))
                {
                    if (RightM < 0.0)
                    {
                        RecordChannel(State.LeftArc, EThreatTier::Approaching, ApproachInt, DistM, FlankBiasNorm,
                            BestLeftTier, BestLeftDistM, TargetLeftForwardNorm);
                    }
                    else
                    {
                        RecordChannel(State.RightArc, EThreatTier::Approaching, ApproachInt, DistM, FlankBiasNorm,
                            BestRightTier, BestRightDistM, TargetRightForwardNorm);
                    }
                }
            }
        }
        else if (ForwardM <= DetectFrontMaxM && AbsLatM >= 2.0 && AbsLatM <= DetectLateralMaxM)
        {
            // Front-left / front-right flank traffic (not dead-ahead in windshield) drives Left/Right rails.
            const float FlankInt = (Tier == EThreatTier::Danger)
                ? 0.88f
                : ((Tier == EThreatTier::Closing)
                    ? FMath::Clamp(1.f - float((DistM - 5.0) / 8.0), 0.55f, 0.88f)
                    : ComputeApproachingIntensity(DistM));
            if (RightM < 0.0)
            {
                RecordChannel(State.LeftArc, Tier, FlankInt, DistM, FlankBiasNorm,
                    BestLeftTier, BestLeftDistM, TargetLeftForwardNorm);
            }
            else
            {
                RecordChannel(State.RightArc, Tier, FlankInt, DistM, FlankBiasNorm,
                    BestRightTier, BestRightDistM, TargetRightForwardNorm);
            }
        }
    }

    // Hysteresis latch: engage immediately on entry; hold inside +2.5 m margin; release after ReleaseHoldS.
    if (bAnyInEntryEnvelope)
    {
        State.bEngaged = true;
        State.ReleaseHoldTimerS = ReleaseHoldS;
    }
    else if (State.bEngaged)
    {
        if (bAnyInHoldEnvelope)
        {
            State.ReleaseHoldTimerS = ReleaseHoldS;
        }
        else
        {
            State.ReleaseHoldTimerS = FMath::Max(0.f, State.ReleaseHoldTimerS - SafeDt);
            if (State.ReleaseHoldTimerS <= 0.f)
            {
                State.bEngaged = false;
            }
        }
    }

    // Smooth master visibility alpha ramp.
    if (State.bEngaged)
    {
        const float Step = (FadeInDurationS > 0.f) ? (SafeDt / FadeInDurationS) : 1.f;
        State.Alpha = FMath::Clamp(State.Alpha + Step, 0.f, 1.f);
    }
    else
    {
        const float Step = (FadeOutDurationS > 0.f) ? (SafeDt / FadeOutDurationS) : 1.f;
        State.Alpha = FMath::Clamp(State.Alpha - Step, 0.f, 1.f);
    }

    SmoothArc(State.LeftArc, SafeDt);
    SmoothArc(State.RightArc, SafeDt);
    SmoothArc(State.RearArc, SafeDt);

    UpdateChannelBias(State.ClosestRearRightNorm, State.bHasRearThreat,
        BestRearTier != EThreatTier::None, TargetRearRightNorm, State.RearArc, SafeDt);
    UpdateChannelBias(State.ClosestLeftForwardNorm, State.bHasLeftThreat,
        BestLeftTier != EThreatTier::None, TargetLeftForwardNorm, State.LeftArc, SafeDt);
    UpdateChannelBias(State.ClosestRightForwardNorm, State.bHasRightThreat,
        BestRightTier != EThreatTier::None, TargetRightForwardNorm, State.RightArc, SafeDt);
    State.ClosestRearDistM = (BestRearTier != EThreatTier::None) ? float(BestRearDistM) : OuterRangeM;

    // Sort blips back-to-front by threat tier so Red danger markers always paint crisply on top.
    State.Blips.Sort([](const FRivalBlip& A, const FRivalBlip& B)
    {
        if (A.Tier != B.Tier) return static_cast<uint8>(A.Tier) < static_cast<uint8>(B.Tier);
        return A.DistanceM > B.DistanceM;
    });
}
} // namespace TourRadar

namespace TourUI
{
void FPanel::DrawProximityRadar(const ATourDriver& Car, const ATourDriver* View) const
{
    if (!View) return;

    const FTourHudRect DockRect = TourRadar::ComputeRadarRect(
        Car.Settings.bHud,
        Car.Settings.bShowProximityRadar,
        Car.IsInMenu(),
        Car.IsSettingsOpen(),
        Car.IsPauseMenuOpen(),
        Car.IsRaceResultsOpen(),
        Car.bInspect);
    if (!DockRect.bVisible) return;

    const TourRadar::FRuntimeState& Radar = Car.GetProximityRadar();
    if (!Radar.IsVisible()) return;

    const float Alpha = FMath::Clamp(Radar.Alpha, 0.f, 1.f);

    // 1. 3-Way Perimeter LED Alert Rails (Left, Right, Bottom Rear Sliding Beacon)
    //    with 4 px pure-black #090909 isolation troughs preventing BrakeCue bleed.
    TourRadar::DrawVerticalAlertRail(*this, /*bLeft=*/true,  Radar.LeftArc,  Radar.ClosestLeftForwardNorm,  Alpha);
    TourRadar::DrawVerticalAlertRail(*this, /*bLeft=*/false, Radar.RightArc, Radar.ClosestRightForwardNorm, Alpha);
    TourRadar::DrawRearAlertRail(*this, Radar.RearArc, Radar.ClosestRearRightNorm, Alpha);

    // 2. Flush Auto-Show Right Micro-Radar Dock (112x152 @ 1448, 904), Alpha=0 when clear.
    TourRadar::DrawMicroRadarDock(*this, Radar, Alpha);
}
} // namespace TourUI
