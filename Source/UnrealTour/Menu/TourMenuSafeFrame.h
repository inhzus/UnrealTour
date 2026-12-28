#pragma once

#include "CoreMinimal.h"

namespace TourMenuSafeFrame
{
    struct FRect
    {
        float X = 0.f;
        float Y = 0.f;
        float W = 0.f;
        float H = 0.f;

        constexpr float Right() const { return X + W; }
        constexpr float Bottom() const { return Y + H; }
    };

    // Single-source-of-truth 1600x900 Slate canvas & Scheme A2 CIRCUIT page UI occlusion rects.
    // Shared identically by TourSlateMenu.cpp, TourSlateAIGrid.cpp, TourMenuStage.cpp
    // (Pillar 1 Auto-Framed Overview Solver), and TourMenuTests.cpp (Pillar 3 Gate).
    inline constexpr float CanvasW = 1600.f;
    inline constexpr float CanvasH = 900.f;
    inline constexpr double BaselineAspect = double(CanvasW) / double(CanvasH); // 16:9

    // Scheme A2 (Left Slim Vertical Rail 6.8u = 109 px + Unobstructed Multi-Angle Circuit Showcase):
    // - Left Slim Rail: X in [0..109]
    // - Top Brand & Driver Strip: Y <= 76
    // - Top-Left Circuit Tab Strip & Metadata: X in [147..720], Y in [104..204]
    // - Top-Right 2D Circuit Diagram (Orbit/Trackside ONLY; auto-collapsed on Top-Down Overview!):
    //   X in [1280..1555], Y in [104..324]
    // - Bottom Camera Bar + Compact Session Summary / Confirm CTA: Y >= 732
    // - Bottom Footer Key Strip: Y >= 848
    inline constexpr FRect LeftNavRail        {   0.f,   0.f,  109.f, 900.f }; // 6.8u slim vertical nav rail
    inline constexpr FRect HeaderBar          { 147.f,  22.f, 1408.f,  54.f }; // Y <= 76
    inline constexpr FRect HeroTitleCard      { 147.f, 104.f,  573.f,  80.f }; // Top-left unboxed track tabs & stats (X=147..720, Y=104..184)
    inline constexpr FRect RightDiagramCard   {1280.f, 104.f,  275.f, 220.f }; // 2D circuit map (Orbit/Trackside only; hidden on TopDown)
    inline constexpr FRect RightCameraCard    { 147.f, 732.f,  560.f,  92.f }; // Bottom-left camera caption & 3-view switcher bar
    inline constexpr FRect RightPanelColumn   {1280.f, 104.f,  275.f, 220.f }; // Orbit/Trackside top-right map only (no right wall on Overview!)
    inline constexpr FRect AiTriggerChip      {1158.f, 496.f,  397.f,  44.f }; // Integrated Home session row 4 (AI Lineup & DNA)
    inline constexpr FRect BottomSessionDock  { 147.f, 732.f, 1408.f,  92.f }; // Bottom camera bar (left) + compact summary/CTA (right)
    inline constexpr FRect BottomConfirmCta   {1355.f, 774.f,  200.f,  46.f }; // Compact bottom-right Confirm CTA
    inline constexpr FRect BottomFooterStrip  { 147.f, 848.f, 1408.f,  44.f }; // Bottom key-prompt strip

    // Scheme A2 HOME right session column layout (X = 1158..1555, Y = 102..820) — single source of truth
    // shared across TourSlateMenu.cpp, TourSlate.cpp hitboxes, and TourMenuTests.cpp zero-overlap gates.
    inline constexpr float HomeColX           = 1158.f;
    inline constexpr float HomeColW           =  397.f;
    inline constexpr float HomeRowH           =   44.f;
    inline constexpr float HomeStepperW       =  204.f;
    inline constexpr float HomeStepperH       =   32.f;
    inline constexpr float HomeStepperX       = HomeColX + HomeColW - HomeStepperW; // 1351.f
    inline constexpr float HomeStepperOffsetY = (HomeRowH - HomeStepperH) * 0.5f;   // 6.f
    inline constexpr FRect HomeCircuitPreview {1158.f, 102.f,  397.f, 192.f }; // Y = 102..294 (2D map centered Y=234)
    inline constexpr FRect HomeRaceModeBar    {1158.f, 308.f,  397.f,  44.f }; // Y = 308..352
    inline constexpr FRect HomeRowLaps        {1158.f, 364.f,  397.f,  44.f }; // Row 1: Y = 364..408
    inline constexpr FRect HomeRowAICount     {1158.f, 408.f,  397.f,  44.f }; // Row 2: Y = 408..452
    inline constexpr FRect HomeRowDifficulty  {1158.f, 452.f,  397.f,  44.f }; // Row 3: Y = 452..496
    inline constexpr FRect HomeRowAILineup    {1158.f, 496.f,  397.f,  44.f }; // Row 4: Y = 496..540 (matches AiTriggerChip)
    inline constexpr FRect HomeRowTimeOfDay   {1158.f, 540.f,  397.f,  44.f }; // Row 5: Y = 540..584
    inline constexpr FRect HomeRowWeather     {1158.f, 584.f,  397.f,  44.f }; // Row 6: Y = 584..628
    inline constexpr FRect HomeRowTireCompound{1158.f, 628.f,  397.f,  44.f }; // Row 7: Y = 628..672
    inline constexpr FRect HomeSummaryLine    {1158.f, 688.f,  397.f,  22.f }; // Y = 688..710 (36 px clear above CTA)
    inline constexpr FRect HomeStartCta       {1158.f, 746.f,  397.f,  74.f }; // Y = 746..820

    // Scheme A2 CIRCUIT bottom-right atmosphere steppers (100% inside BottomSessionDock Y = 732..824!)
    // and [TAB] Circuit Guide drawer (10 px clear gap above bottom dock steppers).
    // Weather stepper widened to 244 px (text MaxW = 150 px) so 8-state EN/zh-CN presets never shrink or clip.
    inline constexpr FRect CircuitTimeOfDayStepper {1065.f, 732.f, 236.f, 34.f }; // X = 1065..1301, Y = 732..766
    inline constexpr FRect CircuitWeatherStepper   {1311.f, 732.f, 244.f, 34.f }; // X = 1311..1555, Y = 732..766
    inline constexpr FRect CircuitGuideDrawer      {1035.f, 104.f, 520.f, 618.f}; // Y = 104..722 (10 px gap above 732)

    // Single-source scalable CIRCUIT top track tab bar strictly bounded inside HeroTitleCard (X = 147..720).
    // - N <= 5: equal tiles inside 573 px (N <= 3 -> 142 px, N == 4 -> 138 px, N == 5 -> 109 px)
    // - N >= 6: 4-slot sliding window + < > arrows (30 px each, 4 x 120 px tiles), total 570 px <= 573 px.
    // Shared 1:1 across TourSlateMenu.cpp, TourSlate.cpp hitboxes, TourMenuTests.cpp, and TourMenuGameTests.cpp.
    struct FCircuitTabRect
    {
        float X = 0.f;
        float Y = 0.f;
        float W = 0.f;
        float H = 0.f;
        bool bVisible = false;

        constexpr float Right() const { return X + W; }
        constexpr float Bottom() const { return Y + H; }
        constexpr float CenterX() const { return X + W * 0.5f; }
        constexpr float CenterY() const { return Y + H * 0.5f; }
    };

    inline constexpr float CircuitTabY      = 124.f;
    inline constexpr float CircuitTabH      =  38.f;
    inline constexpr float CircuitTabGap    =   6.f;
    inline constexpr float CircuitTabArrowW =  30.f;
    inline constexpr int32 CircuitTabWindowSlots = 4;

    inline bool ComputeCircuitTabArrowRects(int32 NumTracks, FRect& OutPrev, FRect& OutNext)
    {
        if (NumTracks < 6)
        {
            OutPrev = FRect{};
            OutNext = FRect{};
            return false;
        }
        const float InnerW = HeroTitleCard.W - 2.f * CircuitTabArrowW - float(CircuitTabWindowSlots + 1) * CircuitTabGap;
        const float SlotW = FMath::FloorToFloat(InnerW / float(CircuitTabWindowSlots)); // 120.f
        OutPrev = FRect{ HeroTitleCard.X, CircuitTabY, CircuitTabArrowW, CircuitTabH };
        const float NextX = HeroTitleCard.X + CircuitTabArrowW + CircuitTabGap
            + float(CircuitTabWindowSlots) * (SlotW + CircuitTabGap);
        OutNext = FRect{ NextX, CircuitTabY, CircuitTabArrowW, CircuitTabH };
        return true;
    }

    inline FCircuitTabRect ComputeCircuitTabRect(int32 NumTracks, int32 SelectedIdx, int32 Index)
    {
        FCircuitTabRect Out;
        if (NumTracks <= 0 || Index < 0 || Index >= NumTracks)
        {
            return Out;
        }
        Out.Y = CircuitTabY;
        Out.H = CircuitTabH;
        if (NumTracks <= 5)
        {
            const float EqualW = FMath::FloorToFloat(
                (HeroTitleCard.W - CircuitTabGap * float(NumTracks - 1)) / float(NumTracks));
            const float TabW = FMath::Min(142.f, EqualW); // N<=3 -> 142, N==4 -> 138, N==5 -> 109
            Out.X = HeroTitleCard.X + float(Index) * (TabW + CircuitTabGap);
            Out.W = TabW;
            Out.bVisible = true;
            return Out;
        }

        const int32 SafeSel = FMath::Clamp(SelectedIdx, 0, NumTracks - 1);
        const int32 WindowStart = FMath::Clamp(SafeSel - 1, 0, NumTracks - CircuitTabWindowSlots);
        if (Index < WindowStart || Index >= WindowStart + CircuitTabWindowSlots)
        {
            return Out;
        }
        const int32 Slot = Index - WindowStart;
        const float InnerW = HeroTitleCard.W - 2.f * CircuitTabArrowW - float(CircuitTabWindowSlots + 1) * CircuitTabGap;
        const float SlotW = FMath::FloorToFloat(InnerW / float(CircuitTabWindowSlots)); // 120.f
        Out.X = HeroTitleCard.X + CircuitTabArrowW + CircuitTabGap + float(Slot) * (SlotW + CircuitTabGap);
        Out.W = SlotW;
        Out.bVisible = true;
        return Out;
    }

    // Ray-preserving 2D segment clip from an interior anchor InsidePt toward FarPt against [MinX..MaxX] x [MinY..MaxY].
    // Preserves the exact line direction (InsidePt -> FarPt) without per-axis angle bending.
    inline FVector2D ClipSegmentToBox2D(const FVector2D& InsidePt, const FVector2D& FarPt,
        double MinX, double MaxX, double MinY, double MaxY)
    {
        const FVector2D ClampedStart(
            FMath::Clamp(InsidePt.X, MinX, MaxX),
            FMath::Clamp(InsidePt.Y, MinY, MaxY));
        const FVector2D D = FarPt - ClampedStart;
        double TMax = 1.0;
        auto ClipAxis = [&](double Start, double Delta, double Lo, double Hi)
        {
            if (FMath::Abs(Delta) <= 1.e-9) return;
            const double TExit = (Delta > 0.0) ? ((Hi - Start) / Delta) : ((Lo - Start) / Delta);
            if (TExit >= 0.0) TMax = FMath::Min(TMax, TExit);
        };
        ClipAxis(ClampedStart.X, D.X, MinX, MaxX);
        ClipAxis(ClampedStart.Y, D.Y, MinY, MaxY);
        TMax = FMath::Clamp(TMax, 0.0, 1.0);
        return ClampedStart + D * TMax;
    }

    // Usable horizontal canvas width on Overview (right side is 100% open because 2D minimap
    // auto-hides on TopDown Overview and there is no bulky right config panel!).
    inline constexpr float OverviewCanvasWidthPx = CanvasW - LeftNavRail.Right() - 32.f; // 1459 px

    // Scheme A2 Overview Safe Region (Top-Down view):
    // Strictly excludes Left Slim Vertical Rail (X <= 109), viewport edges, Top Brand Strip (Y <= 76),
    // Bottom Camera Bar & Compact Confirm CTA (Y >= 732), and Bottom Footer Strip (Y >= 848) plus MarginPx.
    // Right side is 100% unobstructed because the 2D minimap automatically collapses on Top-Down view!
    // Permits outer overview track edges to lightly pass behind the unboxed top-left track tabs
    // (X in [147..720], Y in [104..204]) for maximum sweeping helicopter presence.
    inline bool IsPointInCircuitOverviewSafeRegion(float SlateX, float SlateY, float MarginPx = 16.f)
    {
        if (!FMath::IsFinite(SlateX) || !FMath::IsFinite(SlateY)) return false;
        const float M = FMath::Max(0.f, MarginPx);

        if (SlateX < LeftNavRail.Right() + M || SlateX > CanvasW - M) return false;
        if (SlateY < HeaderBar.Bottom() + M || SlateY > BottomSessionDock.Y - M) return false;

        return true;
    }

    // Strict Hero Safe Region (used by Hero AERIAL View 0 & TRACKSIDE View 2 focus checks):
    // Excludes EVERY UI element including the Left Nav Rail, Top-Left Circuit Tabs (X<=720, Y<=162)
    // & Telemetry Metadata Strip (X<=585, Y<=184), Top-Right 2D Minimap Card, and Bottom Camera Bar.
    inline bool IsPointInCircuitHeroSafeRegion(float SlateX, float SlateY, float MarginPx = 16.f)
    {
        if (!IsPointInCircuitOverviewSafeRegion(SlateX, SlateY, MarginPx)) return false;
        const float M = FMath::Max(0.f, MarginPx);

        // Top-Left scalable Circuit Tabs (X = 147..720, Y = 104..162) & telemetry metadata line (X = 147..585, Y = 162..184).
        if (SlateX <= HeroTitleCard.Right() + M && SlateY <= CircuitTabY + CircuitTabH + M) return false;
        if (SlateX <= (HeroTitleCard.X + 438.f) + M && SlateY <= HeroTitleCard.Bottom() + M) return false;

        // Top-Right 2D Circuit Diagram card (visible on Orbit & Trackside).
        if (SlateX >= RightDiagramCard.X - M && SlateY <= RightDiagramCard.Bottom() + M) return false;

        return true;
    }

    // Exact UE 5.9 AspectRatio_MaintainYFOV projection half-tangents (UCameraComponent baseline 16:9).
    inline void ComputeMaintainYFovHalfTangents(float FovDeg, float AspectRatio, double& OutTanHalfX, double& OutTanHalfY)
    {
        const double SafeAspect = FMath::Clamp(double(AspectRatio), 0.5, 4.0);
        const double SafeFovDeg = FMath::Clamp(double(FovDeg), 5.0, 150.0);
        const double TanHalfBaselineX = FMath::Tan(FMath::DegreesToRadians(SafeFovDeg * 0.5));
        OutTanHalfY = TanHalfBaselineX / BaselineAspect;
        OutTanHalfX = OutTanHalfY * SafeAspect;
    }

    // Converts a 1600x900 Slate coordinate back to viewport NDC [-1, +1] under SScaleBox::ScaleToFit.
    inline void CircuitSlateToNdc(float SlateX, float SlateY, float AspectRatio, double& OutNdcX, double& OutNdcY)
    {
        const double SafeAspect = FMath::Clamp(double(AspectRatio), 0.5, 4.0);
        double ScreenU = 0.5;
        double ScreenV = 0.5;
        if (SafeAspect <= BaselineAspect)
        {
            ScreenU = double(SlateX) / double(CanvasW);
            ScreenV = 0.5 + (double(SlateY) - double(CanvasH) * 0.5) * (SafeAspect / double(CanvasW));
        }
        else
        {
            ScreenU = 0.5 + (double(SlateX) - double(CanvasW) * 0.5) / (double(CanvasH) * SafeAspect);
            ScreenV = double(SlateY) / double(CanvasH);
        }
        OutNdcX = ScreenU * 2.0 - 1.0;
        OutNdcY = 1.0 - ScreenV * 2.0;
    }

    // Projects a 3D world point (cm) into 1600x900 Slate coordinates using exact UE 5.9
    // AspectRatio_MaintainYFOV projection + centered SScaleBox::ScaleToFit mapping.
    // Returns false if behind the camera (CamDepth <= 1 cm).
    inline bool ProjectWorldToCircuitSlate(const FVector& Eye, const FRotator& Rot, float FovDeg, float AspectRatio,
        const FVector& WorldPt, float& OutSlateX, float& OutSlateY, double& OutCamDepth,
        float* OutNdcX = nullptr, float* OutNdcY = nullptr)
    {
        const FRotationMatrix RotMat(Rot);
        const FVector Fwd = RotMat.GetUnitAxis(EAxis::X);
        const FVector Right = RotMat.GetUnitAxis(EAxis::Y);
        const FVector Up = RotMat.GetUnitAxis(EAxis::Z);

        const FVector Delta = WorldPt - Eye;
        OutCamDepth = FVector::DotProduct(Delta, Fwd);
        if (OutCamDepth <= 1.0)
        {
            OutSlateX = 0.f;
            OutSlateY = 0.f;
            if (OutNdcX) *OutNdcX = 0.f;
            if (OutNdcY) *OutNdcY = 0.f;
            return false;
        }

        double TanHalfX = 0.0, TanHalfY = 0.0;
        ComputeMaintainYFovHalfTangents(FovDeg, AspectRatio, TanHalfX, TanHalfY);

        const double NdcX = FVector::DotProduct(Delta, Right) / (OutCamDepth * TanHalfX);
        const double NdcY = FVector::DotProduct(Delta, Up) / (OutCamDepth * TanHalfY);
        if (OutNdcX) *OutNdcX = float(NdcX);
        if (OutNdcY) *OutNdcY = float(NdcY);

        const double ScreenU = 0.5 + 0.5 * NdcX;
        const double ScreenV = 0.5 - 0.5 * NdcY;
        const double SafeAspect = FMath::Clamp(double(AspectRatio), 0.5, 4.0);

        if (SafeAspect <= BaselineAspect)
        {
            OutSlateX = float(ScreenU * double(CanvasW));
            OutSlateY = float(double(CanvasH) * 0.5 + (ScreenV - 0.5) * (double(CanvasW) / SafeAspect));
        }
        else
        {
            OutSlateX = float(double(CanvasW) * 0.5 + (ScreenU - 0.5) * (double(CanvasH) * SafeAspect));
            OutSlateY = float(ScreenV * double(CanvasH));
        }
        return true;
    }
}
