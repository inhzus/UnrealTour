#pragma once

#include "CoreMinimal.h"
#include "Widgets/SLeafWidget.h"
#include "../AI/TourAIDriverProfile.h"

namespace TourUI { struct FPanel; }

// Pure 6-axis AI Driver Personality Radar Chart geometry, value mapping,
// Slate painting, and reusable SLeafWidget (STourAiRadarChart) — Bot Item 315.
// Axis mapping matches TourAI::FDriverDNA 1:1 with zero magic mismatch:
//   0 (-90 deg, Top)          : LineStyleVU       [-1..+1] -> 0.5 + 0.5 * VU
//   1 (-30 deg, Top-Right)    : BrakeAggression   [ 0.. 1]
//   2 (+30 deg, Bottom-Right) : RacecraftBoldness [ 0.. 1]
//   3 (+90 deg, Bottom)       : DefenseCommitment [ 0.. 1]
//   4 (+150 deg, Bottom-Left) : PressureComposure [ 0.. 1]
//   5 (-150 deg, Top-Left)    : TireManagement    [ 0.. 1]
namespace TourAiRadar
{
    inline constexpr int32 AxisCount = 6;
    inline constexpr int32 RingCount = 4; // 25%, 50%, 75%, 100%

    // Ordered preset stepper list matching natural driver grid order.
    UNREALTOUR_API TourAI::EDriverArchetype ArchetypeByOrderIndex(int32 OrderIndex);
    UNREALTOUR_API int32 ArchetypeOrderIndex(TourAI::EDriverArchetype Archetype);
    UNREALTOUR_API TourAI::EDriverArchetype StepArchetype(TourAI::EDriverArchetype Current, int32 Delta);

    // Exact 6-axis math helpers (shared between Slate renderer and automated tests).
    UNREALTOUR_API float AxisAngleRad(int32 AxisIndex);
    UNREALTOUR_API FVector2D AxisUnitVector(int32 AxisIndex);
    UNREALTOUR_API double GetAxisRawValue(const TourAI::FDriverDNA& DNA, int32 AxisIndex);
    UNREALTOUR_API void SetAxisRawValue(TourAI::FDriverDNA& DNA, int32 AxisIndex, double RawValue);
    UNREALTOUR_API double AxisStepSize(int32 AxisIndex);
    UNREALTOUR_API float NormalizeAxisValue(const TourAI::FDriverDNA& DNA, int32 AxisIndex);
    UNREALTOUR_API FVector2D ComputeVertex(const FVector2D& Center, float OuterRadius, int32 AxisIndex, float NormalizedRadius);
    UNREALTOUR_API void ComputeRingVertices(const FVector2D& Center, float OuterRadius, float RingFraction, TArray<FVector2D>& OutClosedLoop);
    UNREALTOUR_API void ComputeDataPolygon(const TourAI::FDriverDNA& DNA, const FVector2D& Center, float OuterRadius, TArray<FVector2D>& OutVertices);

    // Axis readout formatting & motorsport accent color.
    UNREALTOUR_API FString FormatLineStyleValue(double LineStyleVU);
    UNREALTOUR_API FString FormatAxisValue(const TourAI::FDriverDNA& DNA, int32 AxisIndex);
    UNREALTOUR_API FLinearColor ArchetypeAccentColor(TourAI::EDriverArchetype Archetype, bool bIsCustom);

    // Renders the complete 6-axis radar chart inside a 1920x1080 design-space rectangle
    // on an existing TourUI::FPanel (zero SBackgroundBlur, crisp 2 px anti-aliased strokes).
    UNREALTOUR_API void PaintRadarOnPanel(
        const TourUI::FPanel& Panel,
        float DesignX,
        float DesignY,
        float DesignW,
        float DesignH,
        const TourAI::FDriverDNA& DNA,
        FLinearColor AccentColor,
        int32 HighlightAxisIndex = INDEX_NONE,
        int32 BaseDepth = 15);
}

// Reusable standalone Slate 6-axis AI personality radar chart widget.
class UNREALTOUR_API STourAiRadarChart final : public SLeafWidget
{
public:
    SLATE_BEGIN_ARGS(STourAiRadarChart)
        : _DriverDNA(TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced))
        , _AccentColor(FLinearColor(0.714f, 1.0f, 0.200f, 1.0f))
        , _HighlightAxisIndex(INDEX_NONE)
        , _DesiredSize(FVector2D(460.0, 260.0))
    {}
        SLATE_ATTRIBUTE(TourAI::FDriverDNA, DriverDNA)
        SLATE_ATTRIBUTE(FLinearColor, AccentColor)
        SLATE_ATTRIBUTE(int32, HighlightAxisIndex)
        SLATE_ARGUMENT(FVector2D, DesiredSize)
    SLATE_END_ARGS()

    void Construct(const FArguments& InArgs);
    void SetDriverDNA(const TourAI::FDriverDNA& InDNA);
    void SetAccentColor(const FLinearColor& InColor);
    void SetHighlightAxisIndex(int32 InAxisIndex);

    virtual FVector2D ComputeDesiredSize(float LayoutScaleMultiplier) const override;
    virtual int32 OnPaint(
        const FPaintArgs& Args,
        const FGeometry& AllottedGeometry,
        const FSlateRect& MyCullingRect,
        FSlateWindowElementList& OutDrawElements,
        int32 LayerId,
        const FWidgetStyle& InWidgetStyle,
        bool bParentEnabled) const override;

private:
    TAttribute<TourAI::FDriverDNA> DriverDNAAttr;
    TAttribute<FLinearColor> AccentColorAttr;
    TAttribute<int32> HighlightAxisAttr;
    FVector2D WidgetDesiredSize = FVector2D(460.0, 260.0);
};
