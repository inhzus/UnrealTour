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

    // Single-source-of-truth 1600x900 Slate canvas & CIRCUIT page UI occlusion rects.
    // Shared identically by TourSlateMenu.cpp, TourSlateAIGrid.cpp, TourMenuStage.cpp
    // (Pillar 1 Auto-Framed Overview Solver), and TourMenuTests.cpp (Pillar 3 Gate).
    inline constexpr float CanvasW = 1600.f;
    inline constexpr float CanvasH = 900.f;
    inline constexpr double BaselineAspect = double(CanvasW) / double(CanvasH); // 16:9

    inline constexpr FRect HeaderBar          {  60.f,  25.f, 1480.f,  66.f }; // Y <= 91
    inline constexpr FRect HeroTitleCard      {  60.f, 119.f,  493.f, 176.f }; // Translucent top-left glass card
    inline constexpr FRect RightDiagramCard   {1190.f, 123.f,  350.f, 305.f }; // 2D circuit layout card
    inline constexpr FRect RightCameraCard    {1190.f, 442.f,  350.f,  98.f }; // 3-view camera selector card
    inline constexpr FRect RightPanelColumn   {1190.f, 123.f,  350.f, 417.f }; // Unified right column [1190..1540] x [123..540]
    inline constexpr FRect AiTriggerChip      { 770.f, 691.f,  224.f,  32.f }; // AI Cars chip (default Race=7 AI)
    inline constexpr FRect BottomSessionDock  {  60.f, 729.f, 1136.f,  94.f }; // Bottom session bar
    inline constexpr FRect BottomConfirmCta   {1216.f, 729.f,  324.f,  94.f }; // Bottom confirm / start CTA
    inline constexpr FRect BottomFooterStrip  {  60.f, 840.f, 1480.f,  42.f }; // Bottom key-prompt strip

    // Usable horizontal canvas width strictly to the left of the Right 2D Map + Camera View column
    // (with standard 16 px padding on left edge and before X = 1190).
    inline constexpr float OverviewCanvasWidthPx = RightPanelColumn.X - 32.f; // 1158 px

    // Owner-approved Overview Safe Region:
    // Strictly excludes viewport edges, Top Header Bar (Y <= 91), Right 2D Map + Camera View Column
    // (X >= 1190, Y <= 540), AI Cars Trigger Chip (X in [770..994], Y >= 691), Bottom Session Dock
    // & Confirm CTA (Y >= 729), and Bottom Footer Strip (Y >= 840) plus MarginPx on all sides.
    // Permits outer overview track edges to lightly pass behind the translucent top-left Hero Title Card
    // (X in [60..553], Y in [119..295]) for ~15-20% closer helicopter zoom and larger circuit presence.
    inline bool IsPointInCircuitOverviewSafeRegion(float SlateX, float SlateY, float MarginPx = 16.f)
    {
        if (!FMath::IsFinite(SlateX) || !FMath::IsFinite(SlateY)) return false;
        const float M = FMath::Max(0.f, MarginPx);

        // Outer viewport + Top Header Bar + Bottom Session Dock / Confirm CTA / Footer Strip.
        if (SlateX < M || SlateX > CanvasW - M) return false;
        if (SlateY < HeaderBar.Bottom() + M || SlateY > BottomSessionDock.Y - M) return false;

        // Right 2D Circuit Layout + Camera View column (and right/top gutters adjacent to it).
        if (SlateX >= RightPanelColumn.X - M && SlateY <= RightPanelColumn.Bottom() + M) return false;

        // AI Cars Trigger Chip perched immediately above the Bottom Session Dock.
        if (SlateX >= AiTriggerChip.X - M && SlateX <= AiTriggerChip.Right() + M &&
            SlateY >= AiTriggerChip.Y - M)
        {
            return false;
        }

        return true;
    }

    // Strict Hero Safe Region (used by Hero AERIAL View 0 & TRACKSIDE View 2 focus checks):
    // Excludes EVERY UI panel including the Top-Left Circuit Hero Title Card (X <= 553, Y <= 295).
    inline bool IsPointInCircuitHeroSafeRegion(float SlateX, float SlateY, float MarginPx = 16.f)
    {
        if (!IsPointInCircuitOverviewSafeRegion(SlateX, SlateY, MarginPx)) return false;
        const float M = FMath::Max(0.f, MarginPx);

        // Top-Left Circuit Hero Title Card (and left/top gutters adjacent to it).
        if (SlateX <= HeroTitleCard.Right() + M && SlateY <= HeroTitleCard.Bottom() + M) return false;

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
