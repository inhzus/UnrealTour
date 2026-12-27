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

    // Cached rounded-box brush for crisp tapered GT3 car silhouettes & cockpit canopies.
    const FSlateRoundedBoxBrush* GetTaperedBrush(float TopRadius, float BottomRadius)
    {
        const uint32 RTop = static_cast<uint32>(FMath::Clamp(FMath::RoundToInt(TopRadius * 4.f), 0, 255));
        const uint32 RBot = static_cast<uint32>(FMath::Clamp(FMath::RoundToInt(BottomRadius * 4.f), 0, 255));
        const uint64 Key = (uint64(RTop) << 16) ^ uint64(RBot);
        static TMap<uint64, TUniquePtr<FSlateRoundedBoxBrush>> Brushes;
        auto& Brush = Brushes.FindOrAdd(Key);
        if (!Brush)
        {
            const float RT = float(RTop) * 0.25f;
            const float RB = float(RBot) * 0.25f;
            Brush = MakeUnique<FSlateRoundedBoxBrush>(
                FLinearColor::White,
                FVector4(RT, RT, RB, RB));
        }
        return Brush.Get();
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

    // Draw a smooth circular arc polyline via native antialiased Slate MakeLines.
    void DrawArcPolyline(
        const TourUI::FPanel& Panel,
        float CxSlate,
        float CySlate,
        float RadiusSlate,
        float StartAngleDeg,
        float EndAngleDeg,
        const FLinearColor& Color,
        float ThicknessSlate,
        int32 Segments,
        int32 Depth)
    {
        if (Color.A <= 0.002f || ThicknessSlate <= 0.1f || Segments < 2) return;
        TArray<FVector2D> Pts;
        Pts.Reserve(Segments + 1);
        for (int32 I = 0; I <= Segments; ++I)
        {
            const float U = float(I) / float(Segments);
            const float Rad = FMath::DegreesToRadians(FMath::Lerp(StartAngleDeg, EndAngleDeg, U));
            Pts.Add(FVector2D(
                double(CxSlate + RadiusSlate * FMath::Cos(Rad)),
                double(CySlate + RadiusSlate * FMath::Sin(Rad))));
        }
        Panel.Path(MoveTemp(Pts), Color, ThicknessSlate, Depth);
    }

    // Draw a crisp top-down solid GT3 racecar silhouette using native rotated rounded boxes:
    // dark halo outline -> tapered solid GT body -> recessed dark windshield/canopy -> rear wing accent.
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

        // Local offset helper: (LocalRight, LocalForward) rotated by RelativeYawRad clockwise.
        auto OffsetCenter = [&](float LocalRight, float LocalForward, float& OutX, float& OutY)
        {
            const float RotRight = LocalRight * CosY + LocalForward * SinY;
            const float RotForward = -LocalRight * SinY + LocalForward * CosY;
            OutX = CxSlate + RotRight;
            OutY = CySlate - RotForward;
        };

        const float NoseR = WidthSlate * 0.42f;
        const float TailR = WidthSlate * 0.16f;
        const float HaloPad = (bEgoCar ? 2.4f : 1.8f) * K;

        // 1. Subtle dark separation halo so closely battling cars stay crisply distinct.
        DrawRotatedRoundedBox(Panel, CxSlate, CySlate,
            WidthSlate + HaloPad, LengthSlate + HaloPad,
            RelativeYawRad, NoseR + HaloPad * 0.4f, TailR + HaloPad * 0.3f,
            HaloColor, BaseDepth);

        // 2. Solid filled GT3 body (tapered rounded nose, crisp rear tail).
        DrawRotatedRoundedBox(Panel, CxSlate, CySlate,
            WidthSlate, LengthSlate,
            RelativeYawRad, NoseR, TailR,
            BodyColor, BaseDepth + 1);

        // 3. Recessed dark windshield / cockpit canopy notch slightly ahead of center (instant nose-up cue).
        float CanopyX = 0.f, CanopyY = 0.f;
        OffsetCenter(0.f, LengthSlate * 0.05f, CanopyX, CanopyY);
        const float CanopyW = WidthSlate * 0.62f;
        const float CanopyL = LengthSlate * 0.36f;
        DrawRotatedRoundedBox(Panel, CanopyX, CanopyY,
            CanopyW, CanopyL,
            RelativeYawRad, CanopyW * 0.38f, CanopyW * 0.18f,
            CanopyColor, BaseDepth + 2);

        // 4. Subtle rear wing bar at tail for unmistakable GT3 silhouette.
        float WingX = 0.f, WingY = 0.f;
        OffsetCenter(0.f, -LengthSlate * 0.42f, WingX, WingY);
        DrawRotatedRoundedBox(Panel, WingX, WingY,
            WidthSlate * 0.92f, FMath::Max(1.4f * K, LengthSlate * 0.08f),
            RelativeYawRad, 0.5f * K, 0.5f * K,
            CanopyColor, BaseDepth + 2);
    }

    // Authentic GT7 directional perimeter warning arc:
    // layered concentric inner glow wash + bold tapered core arc + soft outer bloom halo.
    void DrawDirectionalThreatArc(
        const TourUI::FPanel& Panel,
        float CxSlate,
        float CySlate,
        float DialRSlate,
        float K,
        float StartAngleDeg,
        float EndAngleDeg,
        const FDirectionalArc& Arc,
        float RadarAlpha)
    {
        const float Effective = FMath::Clamp(Arc.SmoothedIntensity * RadarAlpha, 0.f, 1.f);
        if (Arc.DisplayTier == EThreatTier::None || Effective <= 0.01f) return;

        const bool bRed = (Arc.DisplayTier == EThreatTier::Danger);
        const FLinearColor CoreCol = bRed ? TourUI::RGB(0xff242a, 1.f) : TourUI::RGB(0xffa726, 1.f);
        const FLinearColor GlowCol = bRed ? TourUI::RGB(0xff1a22, 1.f) : TourUI::RGB(0xff9414, 1.f);
        const float MidAngle = 0.5f * (StartAngleDeg + EndAngleDeg);
        const float HalfSpan = 0.5f * (EndAngleDeg - StartAngleDeg);

        // 1. Soft inner radial glow wash (4 concentric bands stepping inward from perimeter).
        struct FWashBand { float InsetPx; float ThickPx; float SpanScale; float AlphaMult; };
        const FWashBand WashBands[4] = {
            {16.0f, 5.5f, 0.72f, bRed ? 0.10f : 0.06f},
            {11.5f, 5.5f, 0.80f, bRed ? 0.18f : 0.11f},
            { 7.2f, 5.2f, 0.88f, bRed ? 0.28f : 0.17f},
            { 3.5f, 4.4f, 0.94f, bRed ? 0.42f : 0.26f},
        };
        for (const FWashBand& Band : WashBands)
        {
            FLinearColor C = GlowCol;
            C.A = Band.AlphaMult * Effective;
            const float Span = HalfSpan * Band.SpanScale;
            DrawArcPolyline(Panel, CxSlate, CySlate,
                DialRSlate - Band.InsetPx * K,
                MidAngle - Span, MidAngle + Span,
                C, Band.ThickPx * K, 24, 3);
        }

        // 2. Bold crisp GT7 perimeter warning arc with sleek 3-tier tapered tips.
        const float CoreR = DialRSlate - 1.0f * K;
        FLinearColor TipCol = CoreCol;
        TipCol.A = (bRed ? 0.50f : 0.42f) * Effective;
        DrawArcPolyline(Panel, CxSlate, CySlate, CoreR,
            StartAngleDeg, EndAngleDeg,
            TipCol, (bRed ? 3.2f : 2.5f) * K, 28, 4);

        FLinearColor MidCol = CoreCol;
        MidCol.A = (bRed ? 0.82f : 0.72f) * Effective;
        DrawArcPolyline(Panel, CxSlate, CySlate, CoreR,
            MidAngle - HalfSpan * 0.88f, MidAngle + HalfSpan * 0.88f,
            MidCol, (bRed ? 4.6f : 3.6f) * K, 26, 5);

        FLinearColor PeakCol = CoreCol;
        PeakCol.A = (bRed ? 0.98f : 0.90f) * Effective;
        DrawArcPolyline(Panel, CxSlate, CySlate, CoreR,
            MidAngle - HalfSpan * 0.70f, MidAngle + HalfSpan * 0.70f,
            PeakCol, (bRed ? 5.8f : 4.4f) * K, 24, 5);

        // 3. Soft outer perimeter halo bloom (contained cleanly within OuterHaloRadiusDesign = 108 px).
        FLinearColor OuterHalo1 = GlowCol;
        OuterHalo1.A = (bRed ? 0.36f : 0.22f) * Effective;
        DrawArcPolyline(Panel, CxSlate, CySlate, DialRSlate + 2.6f * K,
            MidAngle - HalfSpan * 0.86f, MidAngle + HalfSpan * 0.86f,
            OuterHalo1, (bRed ? 4.2f : 3.2f) * K, 24, 4);

        FLinearColor OuterHalo2 = GlowCol;
        OuterHalo2.A = (bRed ? 0.16f : 0.09f) * Effective;
        DrawArcPolyline(Panel, CxSlate, CySlate, DialRSlate + 5.2f * K,
            MidAngle - HalfSpan * 0.74f, MidAngle + HalfSpan * 0.74f,
            OuterHalo2, (bRed ? 3.0f : 2.2f) * K, 22, 4);
    }
}

FTourHudRect ComputeRadarRect(
    bool bHudVisible, bool bRadarEnabled,
    bool bInMenu, bool bSettingsOpen, bool bPauseOpen, bool bResultsOpen, bool bInspect)
{
    FTourHudRect Out;
    if (!bHudVisible || !bRadarEnabled || bInMenu || bSettingsOpen || bPauseOpen || bResultsOpen || bInspect)
    {
        return Out;
    }
    constexpr float K = TourHudLayout::DesignToSlate;
    const float BoxX = (CenterDesignX - OuterHaloRadiusDesign) * K;
    const float BoxY = (CenterDesignY - OuterHaloRadiusDesign) * K;
    const float BoxSize = (OuterHaloRadiusDesign * 2.f) * K;
    Out.X = BoxX;
    Out.Y = BoxY;
    Out.W = BoxSize;
    Out.H = BoxSize;
    Out.bVisible = true;
    return Out;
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

        // Only populate blips inside the circular radar display radius.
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

        // Smooth edge fade from 23.5 m to 26.0 m so blips glide softly onto the dial rim.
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

        // Escalate independent GT7 directional arcs (Left, Right, Rear).
        if (bSideBySide)
        {
            const float LatProx = FMath::Clamp(
                1.f - 0.32f * float(FMath::Max(0.0, AbsLatM - 2.4) / (SideOverlapLatMaxM - 2.4)),
                0.68f, 1.f);
            if (RightM < 0.0)
            {
                EscalateArc(State.LeftArc, EThreatTier::Danger, LatProx);
            }
            else
            {
                EscalateArc(State.RightArc, EThreatTier::Danger, LatProx);
            }
            // If rival is also tucked right into rear quarter while overlapping, subtly light Rear too.
            if (ForwardM < -HalfLenSum * 0.55 && AbsLatM <= 3.0)
            {
                EscalateArc(State.RearArc, EThreatTier::Danger, 0.78f);
            }
        }
        else if (bBehind && (Tier == EThreatTier::Danger || Tier == EThreatTier::Closing))
        {
            const double LatRatio = AbsLatM / FMath::Max(1.0, AbsLongM);
            const float RearProx = (Tier == EThreatTier::Danger)
                ? 1.0f
                : FMath::Clamp(1.f - float((DistM - 6.0) / 10.0), 0.52f, 0.92f);

            if (LatRatio <= 0.68)
            {
                EscalateArc(State.RearArc, Tier, RearProx);
            }
            // Rear-quarter blind spot diving on either side lights the flank arc independently.
            if (AbsLatM >= 1.8 && AbsLongM <= HalfLenSum + 4.5)
            {
                FDirectionalArc& Flank = (RightM < 0.0) ? State.LeftArc : State.RightArc;
                EscalateArc(Flank, Tier, RearProx * 0.85f);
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

    const FTourHudRect Rect = TourRadar::ComputeRadarRect(
        Car.Settings.bHud,
        Car.Settings.bShowProximityRadar,
        Car.IsInMenu(),
        Car.IsSettingsOpen(),
        Car.IsPauseMenuOpen(),
        Car.IsRaceResultsOpen(),
        Car.bInspect);
    if (!Rect.bVisible) return;

    const TourRadar::FRuntimeState& Radar = Car.GetProximityRadar();
    if (!Radar.IsVisible()) return;

    const float Alpha = FMath::Clamp(Radar.Alpha, 0.f, 1.f);
    constexpr float K = TourHudLayout::DesignToSlate;
    const float Cx = TourRadar::CenterDesignX * K;
    const float Cy = TourRadar::CenterDesignY * K;
    const float DialR = TourRadar::DialRadiusDesign * K;
    const float PxPerM = DialR / TourRadar::OuterRangeM;

    // 1. Translucent dark GT7 circular glass dial backdrop + crisp outer bevel.
    CircleFill(Cx, Cy, DialR + 1.8f * K, RGB(0x04060a, 0.50f * Alpha), 0);
    CircleFill(Cx, Cy, DialR, RGB(0x0a0d14, 0.74f * Alpha), 1);

    // 2. Concentric range rings (8 m danger ring, 16 m mid ring, 26 m outer perimeter).
    const float R8 = TourRadar::InnerRingM * PxPerM;
    const float R16 = TourRadar::MidRingM * PxPerM;
    const bool bDangerRingTint = Radar.HasDangerThreat();
    const C InnerRingCol = bDangerRingTint
        ? RGB(0xff3838, 0.56f * Alpha)
        : RGB(0xffffff, 0.28f * Alpha);
    CircleStroke(Cx, Cy, R8, InnerRingCol, (bDangerRingTint ? 1.35f : 1.0f) * K, 48, 2);
    CircleStroke(Cx, Cy, R16, RGB(0xffffff, 0.18f * Alpha), 1.0f * K, 56, 2);
    CircleStroke(Cx, Cy, DialR, RGB(0xffffff, 0.36f * Alpha), 1.5f * K, 64, 2);

    // 3. Subtle hairline crosshairs (gapped around ego car) + crisp cardinal perimeter ticks.
    const C CrossCol = RGB(0xffffff, 0.12f * Alpha);
    const float EgoGapY = float(Radar.EgoLengthM) * PxPerM * 0.72f;
    const float EgoGapX = float(Radar.EgoWidthM) * PxPerM * 0.90f;
    Path({V(Cx, Cy - DialR + 4.f * K), V(Cx, Cy - EgoGapY)}, CrossCol, 1.0f * K, 2);
    Path({V(Cx, Cy + EgoGapY), V(Cx, Cy + DialR - 4.f * K)}, CrossCol, 1.0f * K, 2);
    Path({V(Cx - DialR + 4.f * K, Cy), V(Cx - EgoGapX, Cy)}, CrossCol, 1.0f * K, 2);
    Path({V(Cx + EgoGapX, Cy), V(Cx + DialR - 4.f * K, Cy)}, CrossCol, 1.0f * K, 2);

    // Cardinal tick marks at 3, 6, 9 o'clock + crisp North heading-up chevron at 12 o'clock.
    const C TickCol = RGB(0xffffff, 0.42f * Alpha);
    const float TickLen = 6.5f * K;
    Path({V(Cx, Cy + DialR - TickLen), V(Cx, Cy + DialR)}, TickCol, 1.35f * K, 3);
    Path({V(Cx - DialR, Cy), V(Cx - DialR + TickLen, Cy)}, TickCol, 1.35f * K, 3);
    Path({V(Cx + DialR - TickLen, Cy), V(Cx + DialR, Cy)}, TickCol, 1.35f * K, 3);
    const float NorthY = Cy - DialR;
    Path({V(Cx - 5.0f * K, NorthY + 7.5f * K), V(Cx, NorthY + 2.0f * K), V(Cx + 5.0f * K, NorthY + 7.5f * K)},
        RGB(0xf7f9fc, 0.72f * Alpha), 1.6f * K, 3);

    // 4. Independent GT7 Directional Perimeter Threat Arcs (Left, Right, Rear).
    //    Screen angle convention: 0 = East(+X), +90 = South(+Y/Rear), 180 = West(-X/Left), -90 = North(-Y/Front).
    TourRadar::DrawDirectionalThreatArc(*this, Cx, Cy, DialR, K, 136.f, 224.f, Radar.LeftArc, Alpha);
    TourRadar::DrawDirectionalThreatArc(*this, Cx, Cy, DialR, K, -44.f,  44.f, Radar.RightArc, Alpha);
    TourRadar::DrawDirectionalThreatArc(*this, Cx, Cy, DialR, K,  50.f, 130.f, Radar.RearArc, Alpha);

    // 5. Rival Car Silhouettes (true 2D car-local projection & relative yaw, GT7 color escalation).
    //    1.16x crisp readability boost while preserving true aspect ratio & exact center-to-center coordinates.
    constexpr float IconScale = 1.16f;
    for (const TourRadar::FRivalBlip& Blip : Radar.Blips)
    {
        const float BlipAlpha = Alpha * Blip.RimAlpha;
        if (BlipAlpha <= 0.01f) continue;

        const float Bx = Cx + float(Blip.RightM) * PxPerM;
        const float By = Cy - float(Blip.ForwardM) * PxPerM;
        const float Bw = FMath::Max(7.5f * K, float(Blip.WidthM) * PxPerM * IconScale);
        const float Bl = FMath::Max(16.5f * K, float(Blip.LengthM) * PxPerM * IconScale);

        C BodyCol;
        C HaloCol;
        if (Blip.Tier == TourRadar::EThreatTier::Danger)
        {
            BodyCol = RGB(0xff2930, 0.98f * BlipAlpha);
            HaloCol = RGB(0x280406, 0.92f * BlipAlpha);
        }
        else if (Blip.Tier == TourRadar::EThreatTier::Closing)
        {
            BodyCol = RGB(0xffa928, 0.97f * BlipAlpha);
            HaloCol = RGB(0x241404, 0.90f * BlipAlpha);
        }
        else
        {
            BodyCol = RGB(0xe2e8f2, 0.94f * BlipAlpha);
            HaloCol = RGB(0x0c1018, 0.88f * BlipAlpha);
        }
        const C CanopyCol = RGB(0x0d1018, 0.86f * BlipAlpha);

        TourRadar::DrawGtCarSilhouette(*this, Bx, By, Bw, Bl,
            float(Blip.RelativeYawRad), BodyCol, HaloCol, CanopyCol, /*bEgoCar=*/false, 6);
    }

    // 6. Ego Car Silhouette at exact center (nose-up, bright ice-white fill with crisp dark canopy).
    const float EgoW = FMath::Max(8.0f * K, float(Radar.EgoWidthM) * PxPerM * IconScale);
    const float EgoL = FMath::Max(17.5f * K, float(Radar.EgoLengthM) * PxPerM * IconScale);
    const C EgoFill = RGB(0xf8faff, 0.99f * Alpha);
    const C EgoHalo = RGB(0x070a10, 0.94f * Alpha);
    const C EgoCanopy = RGB(0x101520, 0.88f * Alpha);
    TourRadar::DrawGtCarSilhouette(*this, Cx, Cy, EgoW, EgoL,
        0.f, EgoFill, EgoHalo, EgoCanopy, /*bEgoCar=*/true, 9);
}
} // namespace TourUI
