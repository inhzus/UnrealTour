#pragma once

#include "TourHudPalette.h"
#include "TourHudViewContracts.h"
#include "TourHudFontCache.h"
#include "../Menu/TourInputGlyphs.h"
#include "Framework/Application/SlateApplication.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Styling/CoreStyle.h"

namespace TourUI
{
// =========================================================================
// HUD & UI 2.0 Wave 1: Frame-Safe Bounded Rounded-Brush Cache
//   Eliminates the unbounded static TMap memory leak in StrokeBoxF /
//   RoundedBox4 / GlassBox when opacity fades frame-by-frame (0 -> 1).
//   - Quantizes border alpha to 16 steps (0..15) so continuous fades reuse
//     at most 16 discrete keys instead of 256.
//   - Enforces a strict MaxActiveEntries (128) LRU cap and only frees
//     brushes that have been unused for >= 2 frames so in-flight Slate
//     FSlateWindowElementList pointers are never invalidated.
//   - Sharp 0-radius boxes draw directly via WhiteBrush with 0 brush allocs.
// =========================================================================
class FHudRoundedBrushCache
{
public:
    static constexpr int32 MaxActiveEntries = 128;
    static constexpr uint64 SafeRetireFrameLag = 2;

    static FHudRoundedBrushCache& Get()
    {
        static FHudRoundedBrushCache Instance;
        return Instance;
    }

    static C QuantizeBorderColor(C Border)
    {
        const FColor Srgb = Border.ToFColor(true);
        const uint8 AlphaStep = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt((float(Srgb.A) / 255.f) * 15.f), 0, 15));
        const uint8 QuantAlpha = static_cast<uint8>(FMath::RoundToInt((float(AlphaStep) / 15.f) * 255.f));
        C Out = C::FromSRGBColor(FColor(Srgb.R, Srgb.G, Srgb.B, 255));
        Out.A = float(QuantAlpha) / 255.f;
        return Out;
    }

    static uint32 QuantizedColorKey(C Border)
    {
        const FColor Srgb = Border.ToFColor(true);
        const uint32 AlphaStep = static_cast<uint32>(FMath::Clamp(FMath::RoundToInt((float(Srgb.A) / 255.f) * 15.f), 0, 15));
        return (AlphaStep << 24) | (uint32(Srgb.R) << 16) | (uint32(Srgb.G) << 8) | uint32(Srgb.B);
    }

    const FSlateRoundedBoxBrush* AcquireFillBrush(float Radius, uint64 FrameCounter = GFrameCounter)
    {
        const uint64 RKey = uint64(FMath::Clamp(FMath::RoundToInt(Radius * 4.f), 0, 4095));
        const uint64 Key = (uint64(1) << 62) | RKey;
        return AcquireInternal(Key, FrameCounter, [RKey]()
        {
            return MakeUnique<FSlateRoundedBoxBrush>(C::White, float(RKey) * 0.25f);
        });
    }

    const FSlateRoundedBoxBrush* AcquireStrokeBrush(float Radius, C Border, float BorderWidth, uint64 FrameCounter = GFrameCounter)
    {
        const C QBorder = QuantizeBorderColor(Border);
        const uint64 RKey = uint64(FMath::Clamp(FMath::RoundToInt(Radius * 4.f), 0, 1023));
        const uint64 WKey = uint64(FMath::Clamp(FMath::RoundToInt(BorderWidth * 4.f), 1, 63));
        const uint64 CKey = uint64(QuantizedColorKey(QBorder));
        const uint64 Key = (uint64(2) << 62) | (RKey << 44) | (WKey << 36) | CKey;
        return AcquireInternal(Key, FrameCounter, [RKey, WKey, QBorder]()
        {
            return MakeUnique<FSlateRoundedBoxBrush>(C::White, float(RKey) * 0.25f, QBorder, float(WKey) * 0.25f);
        });
    }

    const FSlateRoundedBoxBrush* AcquireRounded4Brush(const FVector4& Radii, C Border, float BorderWidth, uint64 FrameCounter = GFrameCounter)
    {
        const C QBorder = QuantizeBorderColor(Border);
        const uint64 R0 = uint64(FMath::Clamp(FMath::RoundToInt(Radii.X * 2.f), 0, 127));
        const uint64 R1 = uint64(FMath::Clamp(FMath::RoundToInt(Radii.Y * 2.f), 0, 127));
        const uint64 R2 = uint64(FMath::Clamp(FMath::RoundToInt(Radii.Z * 2.f), 0, 127));
        const uint64 R3 = uint64(FMath::Clamp(FMath::RoundToInt(Radii.W * 2.f), 0, 127));
        const uint64 WKey = uint64(FMath::Clamp(FMath::RoundToInt(BorderWidth * 4.f), 0, 31));
        const uint64 CKey = uint64(QuantizedColorKey(QBorder));
        const uint64 GeomHash = HashCombineFast(
            HashCombineFast(uint32(R0 | (R1 << 8)), uint32(R2 | (R3 << 8))),
            uint32(WKey));
        const uint64 Key = (uint64(3) << 62) | ((uint64(GeomHash) & 0x3FFFFFFFULL) << 32) | CKey;
        return AcquireInternal(Key, FrameCounter, [R0, R1, R2, R3, WKey, QBorder]()
        {
            const FVector4 Q(float(R0) * 0.5f, float(R1) * 0.5f, float(R2) * 0.5f, float(R3) * 0.5f);
            return MakeUnique<FSlateRoundedBoxBrush>(C::White, Q, QBorder, float(WKey) * 0.25f);
        });
    }

    int32 GetActiveCount() const { return Entries.Num(); }
    int32 GetDeferredCount() const { return DeferredRelease.Num(); }
    int32 GetTotalOwnedCount() const { return Entries.Num() + DeferredRelease.Num(); }
    int32 GetMaxCapacity() const { return MaxActiveEntries; }

    void ResetForTests()
    {
        Entries.Reset();
        DeferredRelease.Reset();
        AccessClock = 0;
    }

private:
    struct FEntry
    {
        TUniquePtr<FSlateRoundedBoxBrush> Brush;
        uint64 LastUsedFrame = 0;
        uint64 LastAccessSeq = 0;
    };

    struct FDeferredEntry
    {
        TUniquePtr<FSlateRoundedBoxBrush> Brush;
        uint64 RetireAfterFrame = 0;
    };

    void PurgeExpiredDeferred(uint64 CurrentFrame)
    {
        for (int32 I = DeferredRelease.Num() - 1; I >= 0; --I)
        {
            if (CurrentFrame >= DeferredRelease[I].RetireAfterFrame)
            {
                DeferredRelease.RemoveAtSwap(I, EAllowShrinking::No);
            }
        }
    }

    void EvictIfAtCapacity(uint64 CurrentFrame)
    {
        if (Entries.Num() < MaxActiveEntries)
        {
            return;
        }
        uint64 VictimKey = 0;
        uint64 BestSeq = TNumericLimits<uint64>::Max();
        bool bFoundSafeVictim = false;

        for (const auto& Pair : Entries)
        {
            const bool bSafeNow = (CurrentFrame >= Pair.Value.LastUsedFrame + SafeRetireFrameLag);
            if (bSafeNow)
            {
                if (!bFoundSafeVictim || Pair.Value.LastAccessSeq < BestSeq)
                {
                    bFoundSafeVictim = true;
                    BestSeq = Pair.Value.LastAccessSeq;
                    VictimKey = Pair.Key;
                }
            }
            else if (!bFoundSafeVictim && Pair.Value.LastAccessSeq < BestSeq)
            {
                BestSeq = Pair.Value.LastAccessSeq;
                VictimKey = Pair.Key;
            }
        }

        if (FEntry* Victim = Entries.Find(VictimKey))
        {
            if (!bFoundSafeVictim && Victim->Brush.IsValid())
            {
                DeferredRelease.Add(FDeferredEntry{MoveTemp(Victim->Brush), Victim->LastUsedFrame + SafeRetireFrameLag});
            }
            Entries.Remove(VictimKey);
        }
    }

    template <typename TFactory>
    const FSlateRoundedBoxBrush* AcquireInternal(uint64 Key, uint64 CurrentFrame, TFactory&& Factory)
    {
        if (DeferredRelease.Num() > 0)
        {
            PurgeExpiredDeferred(CurrentFrame);
        }
        ++AccessClock;
        if (FEntry* Found = Entries.Find(Key))
        {
            Found->LastUsedFrame = CurrentFrame;
            Found->LastAccessSeq = AccessClock;
            return Found->Brush.Get();
        }
        EvictIfAtCapacity(CurrentFrame);
        FEntry& Added = Entries.Add(Key);
        Added.Brush = Factory();
        Added.LastUsedFrame = CurrentFrame;
        Added.LastAccessSeq = AccessClock;
        return Added.Brush.Get();
    }

    TMap<uint64, FEntry> Entries;
    TArray<FDeferredEntry> DeferredRelease;
    uint64 AccessClock = 0;
};

struct FPanel
{
    const FGeometry& Geo;
    FSlateWindowElementList& List;
    int32 Z;
    float Opacity = 1.f;
    float OffsetYDesign = 0.f;
    FHudViewportLayout HudLayout = FHudViewportLayout();
    float AnchorOffsetXDesign = 0.f;
    float AnchorOffsetYDesign = 0.f;
    const TSharedRef<FSlateFontMeasure> Measure = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
    const TSharedRef<FSlateFontCache> FontCache = FSlateApplication::Get().GetRenderer()->GetFontCache();

    FPanel WithOpacityOffset(float NewOpacity, float NewOffsetYDesign = 0.f) const
    {
        return FPanel{
            Geo, List, Z,
            Opacity * FMath::Clamp(NewOpacity, 0.f, 1.f),
            OffsetYDesign + NewOffsetYDesign,
            HudLayout,
            AnchorOffsetXDesign,
            AnchorOffsetYDesign,
            Measure, FontCache
        };
    }

    FPanel WithHudLayout(const FHudViewportLayout& InLayout) const
    {
        return FPanel{
            Geo, List, Z,
            Opacity,
            OffsetYDesign,
            InLayout,
            0.f,
            0.f,
            Measure, FontCache
        };
    }

    FPanel WithHudAnchor(EHudAnchor Anchor) const
    {
        const V Off = ComputeAnchorOffsetDesign(HudLayout, Anchor);
        return FPanel{
            Geo, List, Z,
            Opacity,
            OffsetYDesign,
            HudLayout,
            float(Off.X),
            float(Off.Y),
            Measure, FontCache
        };
    }

    C ModColor(C Color) const
    {
        Color.A *= FMath::Clamp(Opacity, 0.f, 1.f);
        return Color;
    }

    float OffsetYSlate() const
    {
        return OffsetYDesign * TourHudLayout::DesignToSlate;
    }

    float AnchorOffsetXSlate() const
    {
        return AnchorOffsetXDesign * TourHudLayout::DesignToSlate;
    }

    float AnchorOffsetYSlate() const
    {
        return AnchorOffsetYDesign * TourHudLayout::DesignToSlate;
    }

    FPaintGeometry At(float X, float Y, float W, float H) const
    {
        return Geo.ToPaintGeometry(
            FVector2f(W, H),
            FSlateLayoutTransform(FVector2f(X + AnchorOffsetXSlate(), Y + AnchorOffsetYSlate() + OffsetYSlate())));
    }

    void Box(float X, float Y, float W, float H, C Color, int Radius = 0, int Depth = 0) const
    {
        if (Opacity <= 0.002f) return;
        const FSlateBrush* Brush = (Radius <= 0)
            ? FCoreStyle::Get().GetBrush("WhiteBrush")
            : static_cast<const FSlateBrush*>(FHudRoundedBrushCache::Get().AcquireFillBrush(float(Radius)));
        FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, H), Brush, ESlateDrawEffect::None, ModColor(Color));
    }

    // Crisp circular lower-right 70/30 diagonal split wedge for 2-tone MinimalistStripe & RaceLivery swatch chips.
    void DrawCircleDiagonalSplit(float CenterX, float CenterY, float Radius, C SplitColor, int Depth = 3) const
    {
        if (Opacity <= 0.002f) return;
        const float ShiftX = AnchorOffsetXSlate();
        const float ShiftY = AnchorOffsetYSlate() + OffsetYSlate();
        const C FinalCol = ModColor(SplitColor);
        constexpr float InvSqrt2 = 0.70710678f;
        const float R = FMath::Max(2.f, Radius - 0.6f);
        const float StartD = R * 0.22f;
        const float EndD = R - 0.8f;
        constexpr int32 Steps = 8;
        const float StepD = (EndD - StartD) / float(Steps);
        const float Thickness = StepD * 1.45f;
        const FPaintGeometry PaintGeo = Geo.ToPaintGeometry();
        // Wave 2.2C (C1): Reuse static GameThread scratch buffer (eliminates 9 heap TArray allocs/call).
        static TArray<FVector2D> SegScratch;
        SegScratch.SetNumUninitialized(2, EAllowShrinking::No);
        for (int32 I = 0; I <= Steps; ++I)
        {
            const float D = StartD + float(I) * StepD;
            const float HalfChord = FMath::Sqrt(FMath::Max(0.f, R * R - D * D));
            const float TrimH = FMath::Max(0.25f, HalfChord - 0.5f);
            const float MidX = CenterX + ShiftX + D * InvSqrt2;
            const float MidY = CenterY + ShiftY + D * InvSqrt2;
            const float Dx = TrimH * InvSqrt2;
            const float Dy = -TrimH * InvSqrt2;
            SegScratch[0] = FVector2D(MidX - Dx, MidY - Dy);
            SegScratch[1] = FVector2D(MidX + Dx, MidY + Dy);
            FSlateDrawElement::MakeLines(List, Z + Depth, PaintGeo, SegScratch, ESlateDrawEffect::None, FinalCol, true, Thickness);
        }
    }

    void BoxF(float X, float Y, float W, float H, C Color, float Radius = 0.f, int Depth = 0) const
    {
        if (Opacity <= 0.002f) return;
        const FSlateBrush* Brush = (Radius <= 0.01f)
            ? FCoreStyle::Get().GetBrush("WhiteBrush")
            : static_cast<const FSlateBrush*>(FHudRoundedBrushCache::Get().AcquireFillBrush(Radius));
        FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, H), Brush, ESlateDrawEffect::None, ModColor(Color));
    }

    void StrokeBoxF(float X, float Y, float W, float H, C Fill, float Radius, C Border, float BorderWidth = 1.f, int Depth = 0) const
    {
        if (Opacity <= 0.002f) return;
        const C ModFill = ModColor(Fill);
        const C ModBorder = ModColor(Border);
        if (Radius <= 0.01f)
        {
            const FSlateBrush* White = FCoreStyle::Get().GetBrush("WhiteBrush");
            if (ModFill.A > 0.002f)
            {
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, H), White, ESlateDrawEffect::None, ModFill);
            }
            if (ModBorder.A > 0.002f && BorderWidth > 0.01f)
            {
                const float BW = FMath::Max(0.5f, BorderWidth);
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, BW), White, ESlateDrawEffect::None, ModBorder);
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y + H - BW, W, BW), White, ESlateDrawEffect::None, ModBorder);
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, BW, H), White, ESlateDrawEffect::None, ModBorder);
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X + W - BW, Y, BW, H), White, ESlateDrawEffect::None, ModBorder);
            }
            return;
        }
        const FSlateRoundedBoxBrush* Brush = FHudRoundedBrushCache::Get().AcquireStrokeBrush(Radius, ModBorder, BorderWidth);
        FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, H), Brush, ESlateDrawEffect::None, ModFill);
    }

    void RoundedBox4(float X, float Y, float W, float H, C Fill, const FVector4& Radii, C Border, float BorderWidth = 1.f, int Depth = 0) const
    {
        if (Opacity <= 0.002f) return;
        if (Radii.X <= 0.01f && Radii.Y <= 0.01f && Radii.Z <= 0.01f && Radii.W <= 0.01f)
        {
            StrokeBoxF(X, Y, W, H, Fill, 0.f, Border, BorderWidth, Depth);
            return;
        }
        const C ModBorder = ModColor(Border);
        const FSlateRoundedBoxBrush* Brush = FHudRoundedBrushCache::Get().AcquireRounded4Brush(Radii, ModBorder, BorderWidth);
        FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, H), Brush, ESlateDrawEffect::None, ModColor(Fill));
    }

    void GradientBox(float X, float Y, float W, float H, TArray<FSlateGradientStop> Stops, EOrientation Orientation, float Radius = 0.f, int Depth = 0) const
    {
        if (Opacity <= 0.002f) return;
        if (Opacity < 0.999f)
        {
            for (FSlateGradientStop& Stop : Stops) Stop.Color = ModColor(Stop.Color);
        }
        FSlateDrawElement::MakeGradient(List, Z + Depth, At(X, Y, W, H), MoveTemp(Stops), Orientation, ESlateDrawEffect::None, FVector4f(Radius, Radius, Radius, Radius));
    }

    // HUD 2.3A: Pure piecewise-linear gradient stop evaluator (zero heap allocations; unit-testable).
    // Stop coordinates use normalized [0..1] positions along Orientation when called from GradientBoxZeroAlloc.
    static C EvaluateGradientStopColor(TArrayView<const FSlateGradientStop> Stops, EOrientation Orientation, float T)
    {
        if (Stops.Num() <= 0) return FLinearColor::Transparent;
        if (Stops.Num() == 1) return Stops[0].Color;
        auto StopCoord = [Orientation](const FSlateGradientStop& S) -> float
        {
            return float((Orientation == Orient_Vertical) ? S.Position.Y : S.Position.X);
        };
        if (T <= StopCoord(Stops[0])) return Stops[0].Color;
        for (int32 I = 1; I < Stops.Num(); ++I)
        {
            const float A = StopCoord(Stops[I - 1]);
            const float B = StopCoord(Stops[I]);
            if (T <= B || I == Stops.Num() - 1)
            {
                const float Span = B - A;
                const float Alpha = (Span > 1.e-5f) ? FMath::Clamp((T - A) / Span, 0.f, 1.f) : 1.f;
                return FMath::Lerp(Stops[I - 1].Color, Stops[I].Color, Alpha);
            }
        }
        return Stops.Last().Color;
    }

    // HUD 2.3A: Zero-allocation rectangular linear gradient rendered via pooled POD FSlateBoxElement strips
    // (eliminates both caller TArray<FSlateGradientStop> and UE 5.9 FSlateGradientElement internal heap allocs).
    void GradientBoxZeroAlloc(float X, float Y, float W, float H, TArrayView<const FSlateGradientStop> Stops,
        EOrientation Orientation, int Depth = 0, int32 Bands = 12) const
    {
        if (Opacity <= 0.002f || W <= 0.01f || H <= 0.01f || Stops.Num() <= 0) return;
        const FSlateBrush* White = FCoreStyle::Get().GetBrush("WhiteBrush");
        if (Stops.Num() == 1)
        {
            const C Col = ModColor(Stops[0].Color);
            if (Col.A > 0.002f)
            {
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y, W, H), White, ESlateDrawEffect::None, Col);
            }
            return;
        }
        const int32 NumBands = FMath::Clamp(Bands, 2, 24);
        const float InvBands = 1.f / float(NumBands);
        for (int32 I = 0; I < NumBands; ++I)
        {
            const float T0 = float(I) * InvBands;
            const float T1 = float(I + 1) * InvBands;
            const float TMid = 0.5f * (T0 + T1);
            const C Col = ModColor(EvaluateGradientStopColor(Stops, Orientation, TMid));
            if (Col.A <= 0.002f) continue;
            if (Orientation == Orient_Vertical)
            {
                const float Y0 = Y + H * T0;
                const float BandH = (I + 1 == NumBands) ? (Y + H - Y0) : (H * InvBands + 0.25f);
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X, Y0, W, BandH), White, ESlateDrawEffect::None, Col);
            }
            else
            {
                const float X0 = X + W * T0;
                const float BandW = (I + 1 == NumBands) ? (X + W - X0) : (W * InvBands + 0.25f);
                FSlateDrawElement::MakeBox(List, Z + Depth, At(X0, Y, BandW, H), White, ESlateDrawEffect::None, Col);
            }
        }
    }

    struct FScopedClip
    {
        FSlateWindowElementList& List;
        FScopedClip(const FPanel& P, float DesignX, float DesignY, float DesignW, float DesignH)
            : List(P.List)
        {
            constexpr float K = TourHudLayout::DesignToSlate;
            List.PushClip(FSlateClippingZone(P.At(DesignX * K, DesignY * K, DesignW * K, DesignH * K)));
        }
        ~FScopedClip() { List.PopClip(); }
    };

    float SnapRuleSlate(float DesignPx = 1.f) const
    {
        constexpr float K = TourHudLayout::DesignToSlate;
        const float Scale = FMath::Max(0.25f, Geo.GetAccumulatedLayoutTransform().GetScale());
        return FMath::Max(DesignPx * K, 1.f / Scale);
    }

    void HudBox(float DesignX, float DesignY, float DesignW, float DesignH, C Color, int Depth = 0) const
    {
        if (Opacity <= 0.002f || DesignW <= 0.f || DesignH <= 0.f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        FSlateDrawElement::MakeBox(List, Z + Depth,
            At(DesignX * K, DesignY * K, DesignW * K, DesignH * K),
            FCoreStyle::Get().GetBrush("WhiteBrush"), ESlateDrawEffect::None, ModColor(Color));
    }

    void HudRuleH(float DesignX, float DesignY, float DesignW, C Color, int Depth = 1) const
    {
        if (Opacity <= 0.002f || DesignW <= 0.f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        FSlateDrawElement::MakeBox(List, Z + Depth,
            At(DesignX * K, DesignY * K, DesignW * K, SnapRuleSlate(1.f)),
            FCoreStyle::Get().GetBrush("WhiteBrush"), ESlateDrawEffect::None, ModColor(Color));
    }

    void HudRuleV(float DesignX, float DesignY, float DesignH, C Color, int Depth = 1) const
    {
        if (Opacity <= 0.002f || DesignH <= 0.f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        FSlateDrawElement::MakeBox(List, Z + Depth,
            At(DesignX * K, DesignY * K, SnapRuleSlate(1.f), DesignH * K),
            FCoreStyle::Get().GetBrush("WhiteBrush"), ESlateDrawEffect::None, ModColor(Color));
    }

    // Unified HUD baseline-anchored text in 1920x1080 design coordinates with true tabular digit advances.
    // P1.2-C: Emits a single FSlateDrawElement::MakeShapedText using pre-cached 0..9 and ASCII templates.
    void HudText(float DesignX, float DesignBaselineY, const FString& Value, float EmPx1080, C Color,
        int Align = -1, FName Face = "Bold", bool bTabular = true, int Depth = 2,
        float MaxWidthDesign = 0.f, float MinEmPx1080 = 9.f) const
    {
        if (Opacity <= 0.002f || Value.IsEmpty()) return;
        Color = ModColor(Color);
        constexpr float K = TourHudLayout::DesignToSlate;

        FHudFontMetricsEntry* Entry = nullptr;
        bool bHasDigit = false;
        float TotalW = 0.f;
        FVector2D WholeExtent = FVector2D::ZeroVector;
        TArray<FHudNonDigitRun, TInlineAllocator<TourHudFontConstants::InlineRunCapacity>> Runs;
        FHudFontMetricsCache::EvaluateHudTextLayout(
            *Measure, Value, EmPx1080, Face, bTabular, MaxWidthDesign, MinEmPx1080,
            Entry, bHasDigit, TotalW, WholeExtent, Runs);

        const float DrawY = DesignBaselineY * K - Entry->BaselineOff;
        const float AnchorX = DesignX * K;
        float CursorX = (Align < 0) ? AnchorX : (Align > 0) ? (AnchorX - TotalW) : (AnchorX - TotalW * 0.5f);

        const float FontScale = FMath::Max(
            TourHudFontConstants::MinValidFontScale,
            Geo.GetAccumulatedLayoutTransform().GetScale());
        const FShapedGlyphSequencePtr ShapedSeq = FHudFontMetricsCache::GetOrBuildHudShapedSequence(
            *FontCache, *Entry, FontScale, Value, bHasDigit, MakeArrayView(Runs));
        if (ShapedSeq.IsValid() && ShapedSeq->GetGlyphsToRender().Num() > 0 && ShapedSeq->GetMaxTextHeight() > 0)
        {
            const float BoxH = bHasDigit
                ? FMath::Max(float(Entry->DigitExtents[0].Y), Entry->BaselineOff)
                : float(WholeExtent.Y);
            FSlateDrawElement::MakeShapedText(
                List, Z + Depth, At(CursorX, DrawY, TotalW, BoxH),
                ShapedSeq.ToSharedRef(), ESlateDrawEffect::None, Color, Color);
            return;
        }

        if (!bHasDigit)
        {
            FSlateDrawElement::MakeText(List, Z + Depth, At(CursorX, DrawY, WholeExtent.X, WholeExtent.Y),
                Value, Entry->Font, ESlateDrawEffect::None, Color);
            return;
        }

        int32 RunIdx = 0;
        int32 RunStart = -1;
        const int32 Len = Value.Len();
        for (int32 I = 0; I <= Len; ++I)
        {
            const bool bIsDigit = (I < Len) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
            if (I == Len || bIsDigit)
            {
                if (RunStart >= 0)
                {
                    const FHudNonDigitRun& R = Runs[RunIdx++];
                    if (R.CoreLen > 0)
                    {
                        FSlateDrawElement::MakeText(
                            List, Z + Depth,
                            At(CursorX + float(R.LeadSpaces) * Entry->SpaceW, DrawY, R.CoreExtent.X, R.CoreExtent.Y),
                            Value, R.CoreStart, R.CoreStart + R.CoreLen, Entry->Font, ESlateDrawEffect::None, Color);
                    }
                    CursorX += R.RunWidth;
                    RunStart = -1;
                }
                if (bIsDigit)
                {
                    const int32 DigitIdx = int32(Value[I] - TEXT('0'));
                    const FVector2D& Ext = Entry->DigitExtents[DigitIdx];
                    FSlateDrawElement::MakeText(
                        List, Z + Depth,
                        At(CursorX + Entry->DigitPadX[DigitIdx], DrawY, Ext.X, Ext.Y),
                        FHudFontMetricsCache::DigitString(DigitIdx), Entry->Font, ESlateDrawEffect::None, Color);
                    CursorX += Entry->MaxDigitW;
                }
            }
            else if (RunStart < 0)
            {
                RunStart = I;
            }
        }
    }

    void TextBaseline(float X, float BaselineY, const FString& Value, float EmPx1080, C Color, int Align = 0,
        FName Face = "Bold", float TrackPx1080 = 0.f, bool bTabular = false, int Depth = 2) const
    {
        if (Opacity <= 0.002f || Value.IsEmpty()) return;
        Color = ModColor(Color);
        if (FMath::Abs(TrackPx1080) <= 0.01f && !bTabular)
        {
            FHudFontMetricsEntry& Entry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, EmPx1080, Face);
            const FVector2D Extent = FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(Value));
            const float DrawX = (Align < 0) ? X : (Align > 0) ? (X - float(Extent.X)) : (X - float(Extent.X) * 0.5f);
            const float DrawY = BaselineY - Entry.BaselineOff;
            const float FontScale = FMath::Max(
                TourHudFontConstants::MinValidFontScale,
                Geo.GetAccumulatedLayoutTransform().GetScale());
            const FShapedGlyphSequencePtr ShapedSeq = FHudFontMetricsCache::GetOrBuildHudShapedSequence(
                *FontCache, Entry, FontScale, Value, /*bHasDigit=*/false, TArrayView<const FHudNonDigitRun>());
            if (ShapedSeq.IsValid() && ShapedSeq->GetGlyphsToRender().Num() > 0 && ShapedSeq->GetMaxTextHeight() > 0)
            {
                FSlateDrawElement::MakeShapedText(
                    List, Z + Depth, At(DrawX, DrawY, Extent.X, Extent.Y),
                    ShapedSeq.ToSharedRef(), ESlateDrawEffect::None, Color, Color);
                return;
            }
            FSlateDrawElement::MakeText(List, Z + Depth, At(DrawX, DrawY, Extent.X, Extent.Y), Value, Entry.Font, ESlateDrawEffect::None, Color);
            return;
        }
        const float PtSize = FMath::Max(TourHudFontConstants::MinPtSize, EmPx1080 * TourHudFontConstants::Em1080ToSlatePtScale);
        FSlateFontInfo Font = TourLoc::MakeSlateFont(PtSize, Face);
        if (FMath::Abs(TrackPx1080) > 0.01f)
            Font.LetterSpacing = FMath::RoundToInt((TrackPx1080 / FMath::Max(1.f, EmPx1080)) * 1000.f);
        if (bTabular)
        {
            Font.bForceMonospaced = true;
            Font.MonospacedWidth = 0.58f;
        }
        const FVector2D Extent = Measure->Measure(FStringView(Value), Font);
        const float MaxCharH = float(Measure->GetMaxCharacterHeight(Font, 1.f));
        const float BaselineOff = MaxCharH + float(Measure->GetBaseline(Font, 1.f));
        const float DrawX = (Align < 0) ? X : (Align > 0) ? (X - float(Extent.X)) : (X - float(Extent.X) * 0.5f);
        const float DrawY = BaselineY - BaselineOff;
        FSlateDrawElement::MakeText(List, Z + Depth, At(DrawX, DrawY, Extent.X, Extent.Y), Value, Font, ESlateDrawEffect::None, Color);
    }

    void CircleStroke(float Cx, float Cy, float R, C Color, float Width, int Segments = 36, int Depth = 1) const
    {
        static TMap<int, TArray<FVector2f>> UnitCircleCache;
        TArray<FVector2f>& UnitPts = UnitCircleCache.FindOrAdd(Segments);
        if (UnitPts.Num() != Segments + 1)
        {
            UnitPts.SetNumUninitialized(Segments + 1);
            for (int I = 0; I <= Segments; ++I)
            {
                const float A = (float(I) / float(Segments)) * 2.f * UE_PI;
                UnitPts[I] = FVector2f(FMath::Cos(A), FMath::Sin(A));
            }
        }
        // Wave 2.2C (C1): Reuse static GameThread scratch buffer (zero per-call heap TArray allocs).
        static TArray<V> CircleScratch;
        CircleScratch.SetNumUninitialized(Segments + 1, EAllowShrinking::No);
        for (int I = 0; I <= Segments; ++I)
        {
            CircleScratch[I] = V(Cx + R * UnitPts[I].X, Cy + R * UnitPts[I].Y);
        }
        Path(CircleScratch, Color, Width, Depth);
    }

    void CircleFill(float Cx, float Cy, float R, C Color, int Depth = 1) const
    {
        BoxF(Cx - R, Cy - R, R * 2.f, R * 2.f, Color, R, Depth);
    }

    void GlassBox(float X, float Y, float W, float H, C Fill, int Radius, C Border = Edge, int Depth = 0) const
    {
        StrokeBoxF(X, Y, W, H, Fill, float(FMath::Max(0, Radius)), Border, 1.f, Depth);
    }

    void Text(float X, float Y, const FString& Value, int Size, C Color, float MaxW, bool Center = false, FName Face = "Bold", bool bMonospaced = false) const
    {
        if (Opacity <= 0.002f || Value.IsEmpty()) return;
        Color = ModColor(Color);
        if (!bMonospaced && float(Size) >= TourHudFontConstants::MinPtSize)
        {
            const float EquivEm = float(Size) / TourHudFontConstants::Em1080ToSlatePtScale;
            FHudFontMetricsEntry& Entry = FHudFontMetricsCache::Get().FindOrBuild(*Measure, EquivEm, Face);
            const FVector2D Extent = FHudFontMetricsCache::MeasureCoreView(*Measure, Entry, FStringView(Value));
            if (Extent.X <= MaxW)
            {
                const float DrawX = X - (Center ? float(Extent.X) * 0.5f : 0.f);
                const float DrawY = Y - float(Extent.Y) * 0.5f;
                const float FontScale = FMath::Max(
                    TourHudFontConstants::MinValidFontScale,
                    Geo.GetAccumulatedLayoutTransform().GetScale());
                const FShapedGlyphSequencePtr ShapedSeq = FHudFontMetricsCache::GetOrBuildHudShapedSequence(
                    *FontCache, Entry, FontScale, Value, /*bHasDigit=*/false, TArrayView<const FHudNonDigitRun>());
                if (ShapedSeq.IsValid() && ShapedSeq->GetGlyphsToRender().Num() > 0 && ShapedSeq->GetMaxTextHeight() > 0)
                {
                    FSlateDrawElement::MakeShapedText(
                        List, Z + 1, At(DrawX, DrawY, Extent.X, Extent.Y),
                        ShapedSeq.ToSharedRef(), ESlateDrawEffect::None, Color, Color);
                    return;
                }
                FSlateDrawElement::MakeText(List, Z + 1, At(DrawX, DrawY, Extent.X, Extent.Y),
                    Value, Entry.Font, ESlateDrawEffect::None, Color);
                return;
            }
        }
        FSlateFontInfo Font = TourLoc::MakeSlateFont(float(Size), Face);
        if (bMonospaced) Font.bForceMonospaced = true;
        FString Shown = Value;
        auto Extent = Measure->Measure(FStringView(Shown), Font);
        if (Extent.X > MaxW)
        {
            Font.Size = FMath::Max(7.f, FMath::FloorToFloat(Size * MaxW / Extent.X));
            Extent = Measure->Measure(FStringView(Shown), Font);
            while (Extent.X > MaxW && Font.Size > 7.f)
            {
                Font.Size = FMath::Max(7.f, Font.Size - 1.f);
                Extent = Measure->Measure(FStringView(Shown), Font);
            }
            if (Extent.X > MaxW)
            {
                while (Shown.Len() > 4 && Measure->Measure(Shown + TEXT("\u2026"), Font).X > MaxW)
                    Shown.LeftChopInline(1, EAllowShrinking::No);
                Shown += TEXT("\u2026");
                Extent = Measure->Measure(FStringView(Shown), Font);
            }
        }
        FSlateDrawElement::MakeText(List, Z + 1, At(X - (Center ? Extent.X * .5f : 0.f), Y - Extent.Y * .5f, Extent.X, Extent.Y),
            Shown, Font, ESlateDrawEffect::None, Color);
    }

    void Path(const TArray<V>& Points, C Color, float Width, int Depth = 0) const
    {
        if (Opacity <= 0.002f || Points.Num() < 2) return;
        const float ShiftX = AnchorOffsetXSlate();
        const float ShiftY = AnchorOffsetYSlate() + OffsetYSlate();
        const FPaintGeometry PaintGeo = (FMath::Abs(ShiftX) > 1.e-4f || FMath::Abs(ShiftY) > 1.e-4f)
            ? Geo.ToPaintGeometry(FSlateLayoutTransform(FVector2f(ShiftX, ShiftY)))
            : Geo.ToPaintGeometry();
        const float Scale = FMath::Max(1.f, Geo.GetAccumulatedLayoutTransform().GetScale());
        FSlateDrawElement::MakeLines(List, Z + Depth, PaintGeo, Points, ESlateDrawEffect::None, ModColor(Color), true, Width * Scale);
    }

    void Line(V A, V B, C Color, float Width, int Depth = 0) const
    {
        // HUD 2.2A: Zero-allocation static scratch buffer for 2-point segments (coordinates with Perf 2.2C).
        static TArray<V> LineScratch;
        LineScratch.SetNumUninitialized(2, EAllowShrinking::No);
        LineScratch[0] = A;
        LineScratch[1] = B;
        Path(LineScratch, Color, Width, Depth);
    }

    void Poly3(V P0, V P1, V P2, C Color, float Width, int Depth = 0) const
    {
        // HUD 2.2A: Zero-allocation static scratch buffer for 3-point chevrons/wedges.
        static TArray<V> Poly3Scratch;
        Poly3Scratch.SetNumUninitialized(3, EAllowShrinking::No);
        Poly3Scratch[0] = P0;
        Poly3Scratch[1] = P1;
        Poly3Scratch[2] = P2;
        Path(Poly3Scratch, Color, Width, Depth);
    }

    void Arrow(float X, float Y, int Dir, C Color = Paper) const
    {
        static TArray<V> ArrowScratch;
        ArrowScratch.SetNumUninitialized(3, EAllowShrinking::No);
        ArrowScratch[0] = V(X - 4 * Dir, Y - 7);
        ArrowScratch[1] = V(X + 3 * Dir, Y);
        ArrowScratch[2] = V(X - 4 * Dir, Y + 7);
        Path(ArrowScratch, Color, 2);
    }

    // HUD 2.2B: Shared zero-alloc EV bidirectional power/regen rail (30% zero divider; Driving Strip & B1).
    void DrawEvBidirectionalPowerBar(float DesignX, float DesignY, float DesignW, float DesignH,
        float SignedFrac, bool bValid, int32 BaseDepth = 1) const
    {
        if (Opacity <= 0.002f || DesignW <= 0.f || DesignH <= 0.f) return;
        HudBox(DesignX, DesignY, DesignW, DesignH, RaceHud::RailTrackBg, BaseDepth);
        const float ZeroX = DesignX + 0.30f * DesignW;
        if (bValid && FMath::IsFinite(SignedFrac) && FMath::Abs(SignedFrac) > 0.005f)
        {
            const float ClampedF = FMath::Clamp(SignedFrac, -1.f, 1.f);
            const float Len = FMath::Max(2.f, DesignW * (ClampedF < 0.f ? 0.30f : 0.70f) * FMath::Abs(ClampedF));
            if (ClampedF < 0.f)
            {
                HudBox(ZeroX - Len, DesignY, Len, DesignH, RaceHud::RainBlue, BaseDepth + 1);
            }
            else
            {
                const C DriveCol = (ClampedF >= 0.88f) ? RaceHud::FocusAmber : RaceHud::Positive;
                HudBox(ZeroX, DesignY, Len, DesignH, DriveCol, BaseDepth + 1);
            }
        }
        HudBox(ZeroX - 1.f, DesignY, 2.f, DesignH, RaceHud::Primary, BaseDepth + 2);
    }

    // HUD 2.2B: Shared zero-alloc 60-deg diagonal amber hatch for ABS/TC cut intervals (Driving Strip & B1).
    // Uses dx = 4h/7 over dy = -h (atan2(7,4) = 60.26 deg) at 6 px horizontal pitch, extended 1 px along slope before clip.
    void DrawPedalCutHatch(float DesignX, float DesignY, float DesignW, float DesignH, int32 BaseDepth = 2) const
    {
        if (Opacity <= 0.002f || DesignW <= 0.5f || DesignH <= 0.5f) return;
        constexpr float K = TourHudLayout::DesignToSlate;
        HudBox(DesignX, DesignY, DesignW, DesignH, RaceHud::PedalCutBed, BaseDepth);
        FScopedClip Clip(*this, DesignX, DesignY, DesignW, DesignH);
        const float RunX = (4.f / 7.f) * DesignH;
        constexpr float InvSlopeLen = 1.f / 8.06225775f; // 1 / sqrt(4^2 + 7^2)
        constexpr float ExtX = 4.f * InvSlopeLen;        // ~0.4961 design px
        constexpr float ExtY = -7.f * InvSlopeLen;       // ~-0.8682 design px
        const int32 StartIdx = -FMath::CeilToInt((RunX + 2.f) / 6.f);
        const int32 EndIdx = FMath::CeilToInt((DesignW + 2.f) / 6.f);
        for (int32 I = StartIdx; I <= EndIdx; ++I)
        {
            const float Off = 6.f * float(I);
            const V A((DesignX + Off - ExtX) * K, (DesignY + DesignH - ExtY) * K);
            const V B((DesignX + Off + RunX + ExtX) * K, (DesignY + ExtY) * K);
            Line(A, B, RaceHud::PedalCutStripe, 2.4f * K, BaseDepth + 1);
        }
    }

    void Map(float X, float Y, float W, double Progress = 0., const TArray<double>* Others = nullptr,
             TourTrackRegistry::ETourCircuitId TrackId = TourTrackRegistry::ETourCircuitId::SilverstoneGP,
             double Sector1Frac = double(FTourTelemetry::SplitOne) / FTourTelemetry::Bins,
             const FMenuMapCameraFrustum* CameraFrustum = nullptr) const;
    void HeaderBar(int Selected, bool bInMenu = true) const;
    void LeftNavRail(int SelectedTab, bool bQuitFocused = false) const;
    void TopBrandStrip(bool bInMenu = true) const;
    void Menu(const ATourDriver& Car) const;
    void Settings(const ATourDriver& Car) const;
    void Broadcast(const ATourDriver& Car) const;
    // HUD 2.2A -> Perf 2.3B handoff: explicit slow-rail (2-10 Hz) vs fast-dynamic (60 Hz) HUD draw entry points.
    void DrawSlowRailHud(const ATourDriver& Car, const ATourDriver* View, bool bUseBroadcastHud) const;
    void DrawFastDynamicHud(const ATourDriver& Car, const ATourDriver* View, bool bUseBroadcastHud) const;
    void DrawFinishOverlays(const ATourDriver& Car) const;
    void PauseMenu(const ATourDriver& Car) const;

private:
    void DrawRaceOrder(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawLapTimerAndAlerts(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawMinimap(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawMinimapStaticTrackAndWind(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawMinimapCarMarkers(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawProximityRadar(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawInstrumentCluster(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawTvCameraZoneBadge(const ATourDriver& Car, bool bPreviewTvBadge = false) const;
    void DrawMfdSlot(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawSpectateBroadcast(const ATourDriver& Car, const ATourDriver* View) const;
    void DrawPerfOverlay(const ATourDriver& Car) const;
    void DrawPhysicsDebug(const ATourDriver& Car) const;
    void DrawStartLights(const ATourDriver& Car) const;
};
}
