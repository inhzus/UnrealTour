#pragma once

#include "TourHudPalette.h"
#include "../TourDisplay.h"
#include "../Menu/TourLocalization.h"
#include "Fonts/FontCache.h"
#include "Fonts/FontMeasure.h"

namespace TourUI
{
// P1.1-D: Zero-allocation HUD font metrics cache constants (zero magic numbers).
namespace TourHudFontConstants
{
    inline constexpr float MinPtSize = 5.5f;                       // pt, lower clamp matching legacy HudText
    inline constexpr float Em1080ToSlatePtScale = 0.625f;          // 5/6 (1600/1920) * 72/96 pt/px
    inline constexpr float MinSpaceWidthPx = 1.0f;                 // px, lower clamp on measured space advance
    inline constexpr float MaxWidthShrinkEpsilonPx = 1.0f;         // px, minimum width before shrink ratio
    inline constexpr float MinEmShrinkStepPx = 1.0f;               // px, iterative shrink decrement
    inline constexpr float MinEmShrinkSlackPx = 0.5f;              // px, stop margin above MinEmPx1080
    inline constexpr int32 DigitCount = 10;                        // '0'..'9'
    inline constexpr TCHAR FirstAsciiChar = 32;                    // printable ASCII start (' ')
    inline constexpr int32 PrintableAsciiCount = 95;               // printable ASCII 32..126
    inline constexpr int32 StringCacheSlotCount = 64;              // power-of-two direct-mapped string extent cache
    inline constexpr int32 StringCacheSlotMask = StringCacheSlotCount - 1;
    inline constexpr int32 MaxCachedStringLen = 48;                // cap cached string length to short HUD tokens
    inline constexpr int32 InlineRunCapacity = 16;                 // stack non-digit run buffer (0 heap allocs)
    inline constexpr int32 MaxCacheEntries = 256;                  // bounded cache capacity

    // P1.2-C: Single-element FShapedGlyphSequence Slate HUD batching constants (zero magic numbers).
    inline constexpr int32 ShapedSeqCacheSlotCount = 128;          // power-of-two direct-mapped shaped text cache
    inline constexpr int32 ShapedSeqCacheSlotMask = ShapedSeqCacheSlotCount - 1;
    inline constexpr int32 ShapedRunCacheSlotCount = 64;           // power-of-two cache for multi-char non-digit runs
    inline constexpr int32 ShapedRunCacheSlotMask = ShapedRunCacheSlotCount - 1;
    inline constexpr int32 MaxCachedShapedTextLen = 64;            // chars, cap cached full-string length
    inline constexpr int32 ShapedGlyphReserveCount = 32;           // glyphs, pre-reserve per tabular string assembly
    inline constexpr float MinValidFontScale = 0.01f;              // dimensionless, guard against degenerate zero scale
    inline constexpr float FontScaleQuantizeFactor = 256.0f;       // 1/256 scale quantization step for map key
    inline constexpr int32 MaxScaleCachesPerFont = 8;              // bounded DPI scale caches per font entry
    inline constexpr uint8 GlyphTemplateUncached = 0u;
    inline constexpr uint8 GlyphTemplateValid = 1u;
    inline constexpr uint8 GlyphTemplateFallback = 2u;
    inline constexpr TCHAR CommonPrewarmAsciiChars[] = TEXT(" .:+-/%PSLMHKsmC"); // frequent HUD ASCII tokens
}

struct FHudCachedStringExtent
{
    FString Text;
    FVector2D Extent = FVector2D::ZeroVector;
    bool bValid = false;
};

struct FHudCachedShapedSeq
{
    FString Text;
    FShapedGlyphSequencePtr Sequence;
    bool bTabular = false;
};

// P1.2-C: Per-(FontEntry, ViewportFontScale) shaped glyph template table & 128-slot full-string cache.
struct FHudShapedScaleCache
{
    float FontScale = 1.0f;
    int16 TextBaseline = 0;
    uint16 MaxTextHeight = 0;
    const UObject* FontMaterial = nullptr;
    bool bMaterialIsStencil = false;
    FFontOutlineSettings OutlineSettings;
    bool bInitialized = false;
    bool bDigitsValid = false;
    FShapedGlyphSequencePtr ValidationSeq;
    FShapedGlyphEntry DigitGlyphs[TourHudFontConstants::DigitCount];
    FShapedGlyphEntry AsciiGlyphs[TourHudFontConstants::PrintableAsciiCount];
    uint8 AsciiGlyphState[TourHudFontConstants::PrintableAsciiCount] = {};
    FHudCachedShapedSeq FullSeqSlots[TourHudFontConstants::ShapedSeqCacheSlotCount];
    FHudCachedShapedSeq RunSeqSlots[TourHudFontConstants::ShapedRunCacheSlotCount];

    void Reset()
    {
        bInitialized = false;
        bDigitsValid = false;
        MaxTextHeight = 0;
        TextBaseline = 0;
        FontMaterial = nullptr;
        bMaterialIsStencil = false;
        ValidationSeq.Reset();
        FMemory::Memzero(AsciiGlyphState, sizeof(AsciiGlyphState));
        for (FHudCachedShapedSeq& Slot : FullSeqSlots)
        {
            Slot.Text.Reset();
            Slot.Sequence.Reset();
            Slot.bTabular = false;
        }
        for (FHudCachedShapedSeq& Slot : RunSeqSlots)
        {
            Slot.Text.Reset();
            Slot.Sequence.Reset();
            Slot.bTabular = false;
        }
    }
};

struct FHudFontMetricsEntry
{
    FSlateFontInfo Font;
    float SpaceW = TourHudFontConstants::MinSpaceWidthPx;
    float MaxDigitW = 0.f;
    float BaselineOff = 0.f;
    FVector2D DigitExtents[TourHudFontConstants::DigitCount] = {};
    float DigitPadX[TourHudFontConstants::DigitCount] = {};
    FVector2D AsciiExtents[TourHudFontConstants::PrintableAsciiCount] = {};
    uint8 AsciiValid[TourHudFontConstants::PrintableAsciiCount] = {};
    FHudCachedStringExtent StringSlots[TourHudFontConstants::StringCacheSlotCount];
    TMap<uint32, FHudShapedScaleCache> ShapedByScale;
    uint32 LastScaleKey = 0;
    FHudShapedScaleCache* LastScaleCache = nullptr;
};

struct FHudNonDigitRun
{
    int32 CoreStart = 0;
    int32 CoreLen = 0;
    int32 LeadSpaces = 0;
    float RunWidth = 0.f;
    FVector2D CoreExtent = FVector2D::ZeroVector;
};

// O(1) process-wide HUD font metrics cache keyed by (Language, Face, ExactPtSizeBits).
class FHudFontMetricsCache
{
public:
    struct FKey
    {
        uint8 Language = 0;
        FName EffectiveFace;
        uint32 PtSizeBits = 0;

        bool operator==(const FKey& Other) const
        {
            return Language == Other.Language
                && EffectiveFace == Other.EffectiveFace
                && PtSizeBits == Other.PtSizeBits;
        }

        friend uint32 GetTypeHash(const FKey& K)
        {
            const uint32 H = HashCombineFast(::GetTypeHash(K.Language), GetTypeHash(K.EffectiveFace));
            return HashCombineFast(H, ::GetTypeHash(K.PtSizeBits));
        }
    };

    static FHudFontMetricsCache& Get()
    {
        static FHudFontMetricsCache Instance;
        return Instance;
    }

    static const FString& DigitString(int32 DigitIndex)
    {
        static const FString Digits[TourHudFontConstants::DigitCount] = {
            TEXT("0"), TEXT("1"), TEXT("2"), TEXT("3"), TEXT("4"),
            TEXT("5"), TEXT("6"), TEXT("7"), TEXT("8"), TEXT("9")
        };
        return Digits[FMath::Clamp(DigitIndex, 0, TourHudFontConstants::DigitCount - 1)];
    }

    FHudFontMetricsEntry& FindOrBuild(const FSlateFontMeasure& MeasureService, float EmPx1080, FName Face)
    {
        if (CachedMeasureService != &MeasureService)
        {
            Entries.Reset();
            CachedMeasureService = &MeasureService;
        }
        if (Entries.Num() >= TourHudFontConstants::MaxCacheEntries)
        {
            Entries.Reset();
        }

        const float PtSize = FMath::Max(
            TourHudFontConstants::MinPtSize,
            EmPx1080 * TourHudFontConstants::Em1080ToSlatePtScale);
        const FName EffectiveFace = Face.IsNone() ? FName(TEXT("Regular")) : Face;

        FKey Key;
        Key.Language = static_cast<uint8>(TourLoc::GetLanguage());
        Key.EffectiveFace = EffectiveFace;
        Key.PtSizeBits = BitCast<uint32>(PtSize);

        if (FHudFontMetricsEntry* Found = Entries.Find(Key))
        {
            ++CacheHits;
            return *Found;
        }

        ++CacheMisses;
        FHudFontMetricsEntry& Entry = Entries.Add(Key);
        Entry.Font = TourLoc::MakeSlateFont(PtSize, EffectiveFace);
        Entry.SpaceW = FMath::Max(
            TourHudFontConstants::MinSpaceWidthPx,
            float(MeasureService.Measure(FStringView(TEXT("A A")), Entry.Font).X
                - MeasureService.Measure(FStringView(TEXT("AA")), Entry.Font).X));
        Entry.MaxDigitW = 0.f;
        for (int32 D = 0; D < TourHudFontConstants::DigitCount; ++D)
        {
            const FVector2D Ext = MeasureService.Measure(DigitString(D), Entry.Font);
            Entry.DigitExtents[D] = Ext;
            Entry.MaxDigitW = FMath::Max(Entry.MaxDigitW, float(Ext.X));
        }
        for (int32 D = 0; D < TourHudFontConstants::DigitCount; ++D)
        {
            Entry.DigitPadX[D] = FMath::Max(0.f, (Entry.MaxDigitW - float(Entry.DigitExtents[D].X)) * 0.5f);
        }
        const float MaxCharH = float(MeasureService.GetMaxCharacterHeight(Entry.Font, 1.f));
        Entry.BaselineOff = MaxCharH + float(MeasureService.GetBaseline(Entry.Font, 1.f));
        return Entry;
    }

    static FVector2D MeasureCoreView(const FSlateFontMeasure& MeasureService, FHudFontMetricsEntry& Entry, FStringView CoreView)
    {
        const int32 Len = CoreView.Len();
        if (Len == 1)
        {
            const TCHAR Ch = CoreView[0];
            if (Ch >= TourHudFontConstants::FirstAsciiChar
                && Ch < TourHudFontConstants::FirstAsciiChar + TourHudFontConstants::PrintableAsciiCount)
            {
                const int32 Idx = int32(Ch - TourHudFontConstants::FirstAsciiChar);
                if (!Entry.AsciiValid[Idx])
                {
                    Entry.AsciiExtents[Idx] = MeasureService.Measure(CoreView, Entry.Font);
                    Entry.AsciiValid[Idx] = 1u;
                }
                return Entry.AsciiExtents[Idx];
            }
        }
        if (Len > 1 && Len <= TourHudFontConstants::MaxCachedStringLen)
        {
            const uint32 Hash = GetTypeHash(CoreView);
            FHudCachedStringExtent& Slot = Entry.StringSlots[Hash & TourHudFontConstants::StringCacheSlotMask];
            if (Slot.bValid
                && Slot.Text.Len() == Len
                && FCString::Strncmp(*Slot.Text, CoreView.GetData(), Len) == 0)
            {
                return Slot.Extent;
            }
            const FVector2D Measured = MeasureService.Measure(CoreView, Entry.Font);
            Slot.Text.Reset();
            Slot.Text.AppendChars(CoreView.GetData(), Len);
            Slot.Extent = Measured;
            Slot.bValid = true;
            return Measured;
        }
        return MeasureService.Measure(CoreView, Entry.Font);
    }

    static void EvaluateHudTextLayout(
        const FSlateFontMeasure& MeasureService,
        const FString& Value,
        float EmPx1080,
        FName Face,
        bool bTabular,
        float MaxWidthDesign,
        float MinEmPx1080,
        FHudFontMetricsEntry*& OutEntry,
        bool& OutHasDigit,
        float& OutTotalW,
        FVector2D& OutWholeExtent,
        TArray<FHudNonDigitRun, TInlineAllocator<TourHudFontConstants::InlineRunCapacity>>& OutRuns)
    {
        OutHasDigit = false;
        if (bTabular)
        {
            for (TCHAR Ch : Value)
            {
                if (Ch >= TEXT('0') && Ch <= TEXT('9'))
                {
                    OutHasDigit = true;
                    break;
                }
            }
        }

        FHudFontMetricsCache& Cache = Get();
        const FStringView ValueView(Value);

        auto MeasureLayout = [&](float TestEm)
        {
            OutRuns.Reset();
            OutEntry = &Cache.FindOrBuild(MeasureService, TestEm, Face);
            if (!OutHasDigit)
            {
                OutWholeExtent = MeasureCoreView(MeasureService, *OutEntry, ValueView);
                OutTotalW = float(OutWholeExtent.X);
                return;
            }
            OutTotalW = 0.f;
            int32 RunStart = -1;
            const int32 Len = Value.Len();
            for (int32 I = 0; I <= Len; ++I)
            {
                const bool bIsDigit = (I < Len) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
                if (I == Len || bIsDigit)
                {
                    if (RunStart >= 0)
                    {
                        const int32 RunLen = I - RunStart;
                        int32 Lead = 0;
                        while (Lead < RunLen && Value[RunStart + Lead] == TEXT(' '))
                        {
                            ++Lead;
                        }
                        int32 Trail = 0;
                        while (Lead + Trail < RunLen && Value[RunStart + RunLen - 1 - Trail] == TEXT(' '))
                        {
                            ++Trail;
                        }
                        const int32 CoreLen = RunLen - Lead - Trail;
                        const int32 CoreStart = RunStart + Lead;
                        FVector2D CoreExt = FVector2D::ZeroVector;
                        if (CoreLen > 0)
                        {
                            CoreExt = MeasureCoreView(MeasureService, *OutEntry, ValueView.Mid(CoreStart, CoreLen));
                        }
                        const float RunW = float(Lead + Trail) * OutEntry->SpaceW + float(CoreExt.X);
                        OutTotalW += RunW;
                        OutRuns.Add(FHudNonDigitRun{CoreStart, CoreLen, Lead, RunW, CoreExt});
                        RunStart = -1;
                    }
                    if (bIsDigit)
                    {
                        OutTotalW += OutEntry->MaxDigitW;
                    }
                }
                else if (RunStart < 0)
                {
                    RunStart = I;
                }
            }
        };

        float ChosenEm = EmPx1080;
        MeasureLayout(ChosenEm);

        if (MaxWidthDesign > 0.f)
        {
            const float MaxSlateW = MaxWidthDesign * TourHudLayout::DesignToSlate;
            if (OutTotalW > MaxSlateW && OutTotalW > TourHudFontConstants::MaxWidthShrinkEpsilonPx)
            {
                ChosenEm = FMath::Clamp(ChosenEm * (MaxSlateW / OutTotalW), MinEmPx1080, EmPx1080);
                MeasureLayout(ChosenEm);
                while (OutTotalW > MaxSlateW && ChosenEm > MinEmPx1080 + TourHudFontConstants::MinEmShrinkSlackPx)
                {
                    ChosenEm = FMath::Max(MinEmPx1080, ChosenEm - TourHudFontConstants::MinEmShrinkStepPx);
                    MeasureLayout(ChosenEm);
                }
            }
        }
    }

    static FHudShapedScaleCache& FindOrBuildShapedScaleCache(
        FSlateFontCache& FontCache,
        FHudFontMetricsEntry& Entry,
        float FontScale)
    {
        const float SafeScale = FMath::Max(TourHudFontConstants::MinValidFontScale, FontScale);
        const uint32 ScaleKey = static_cast<uint32>(FMath::RoundToInt(SafeScale * TourHudFontConstants::FontScaleQuantizeFactor));
        if (Entry.LastScaleCache != nullptr && Entry.LastScaleKey == ScaleKey)
        {
            FHudShapedScaleCache& CachedSC = *Entry.LastScaleCache;
            if (CachedSC.bInitialized && CachedSC.ValidationSeq.IsValid() && !CachedSC.ValidationSeq->IsDirty())
            {
                return CachedSC;
            }
        }
        if (Entry.ShapedByScale.Num() >= TourHudFontConstants::MaxScaleCachesPerFont && !Entry.ShapedByScale.Contains(ScaleKey))
        {
            Entry.ShapedByScale.Reset();
            Entry.LastScaleCache = nullptr;
            Entry.LastScaleKey = 0;
        }

        FHudShapedScaleCache& SC = Entry.ShapedByScale.FindOrAdd(ScaleKey);
        Entry.LastScaleKey = ScaleKey;
        Entry.LastScaleCache = &SC;
        if (SC.bInitialized && SC.ValidationSeq.IsValid() && !SC.ValidationSeq->IsDirty())
        {
            return SC;
        }

        SC.Reset();
        SC.FontScale = SafeScale;
        SC.bInitialized = true;
        SC.bDigitsValid = true;

        for (int32 D = 0; D < TourHudFontConstants::DigitCount; ++D)
        {
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeUnidirectionalText(
                DigitString(D), Entry.Font, SafeScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            if (D == 0)
            {
                SC.ValidationSeq = Seq;
                SC.TextBaseline = Seq->GetTextBaseline();
                SC.MaxTextHeight = Seq->GetMaxTextHeight();
                SC.FontMaterial = Seq->GetFontMaterial();
                SC.bMaterialIsStencil = Seq->IsMaterialStencil();
                SC.OutlineSettings = Seq->GetFontOutlineSettings();
            }
            const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();
            if (Glyphs.Num() == 1 && Glyphs[0].FontFaceData.IsValid())
            {
                SC.DigitGlyphs[D] = Glyphs[0];
            }
            else
            {
                SC.bDigitsValid = false;
            }
        }

        for (const TCHAR* P = TourHudFontConstants::CommonPrewarmAsciiChars; *P != TEXT('\0'); ++P)
        {
            const TCHAR Ch = *P;
            if (Ch >= TourHudFontConstants::FirstAsciiChar
                && Ch < TourHudFontConstants::FirstAsciiChar + TourHudFontConstants::PrintableAsciiCount)
            {
                const int32 Idx = int32(Ch - TourHudFontConstants::FirstAsciiChar);
                if (SC.AsciiGlyphState[Idx] == TourHudFontConstants::GlyphTemplateUncached)
                {
                    const FShapedGlyphSequenceRef Seq = FontCache.ShapeUnidirectionalText(
                        &Ch, 0, 1, Entry.Font, SafeScale,
                        TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
                    const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();
                    if (Glyphs.Num() == 1 && Glyphs[0].FontFaceData.IsValid())
                    {
                        SC.AsciiGlyphs[Idx] = Glyphs[0];
                        SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateValid;
                    }
                    else
                    {
                        SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateFallback;
                    }
                }
            }
        }
        return SC;
    }

    static bool TryGetAsciiGlyphTemplate(
        FSlateFontCache& FontCache,
        const FSlateFontInfo& Font,
        FHudShapedScaleCache& SC,
        TCHAR Ch,
        FShapedGlyphEntry& OutGlyph)
    {
        if (Ch < TourHudFontConstants::FirstAsciiChar
            || Ch >= TourHudFontConstants::FirstAsciiChar + TourHudFontConstants::PrintableAsciiCount)
        {
            return false;
        }
        const int32 Idx = int32(Ch - TourHudFontConstants::FirstAsciiChar);
        if (SC.AsciiGlyphState[Idx] == TourHudFontConstants::GlyphTemplateUncached)
        {
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeUnidirectionalText(
                &Ch, 0, 1, Font, SC.FontScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();
            if (Glyphs.Num() == 1 && Glyphs[0].FontFaceData.IsValid())
            {
                SC.AsciiGlyphs[Idx] = Glyphs[0];
                SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateValid;
            }
            else
            {
                SC.AsciiGlyphState[Idx] = TourHudFontConstants::GlyphTemplateFallback;
            }
        }
        if (SC.AsciiGlyphState[Idx] == TourHudFontConstants::GlyphTemplateValid)
        {
            OutGlyph = SC.AsciiGlyphs[Idx];
            return true;
        }
        return false;
    }

    static FShapedGlyphSequencePtr GetOrShapeRunSequence(
        FSlateFontCache& FontCache,
        const FSlateFontInfo& Font,
        FHudShapedScaleCache& SC,
        FStringView RunView)
    {
        const int32 Len = RunView.Len();
        if (Len <= 0)
        {
            return nullptr;
        }
        if (Len <= TourHudFontConstants::MaxCachedShapedTextLen)
        {
            const uint32 Hash = GetTypeHash(RunView);
            FHudCachedShapedSeq& Slot = SC.RunSeqSlots[Hash & TourHudFontConstants::ShapedRunCacheSlotMask];
            if (Slot.Sequence.IsValid()
                && !Slot.Sequence->IsDirty()
                && Slot.Text.Len() == Len
                && FCString::Strncmp(*Slot.Text, RunView.GetData(), Len) == 0)
            {
                return Slot.Sequence;
            }
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeBidirectionalText(
                RunView.GetData(), 0, Len, Font, SC.FontScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            Slot.Text.Reset();
            Slot.Text.AppendChars(RunView.GetData(), Len);
            Slot.Sequence = Seq;
            Slot.bTabular = false;
            return Seq;
        }
        return FontCache.ShapeBidirectionalText(
            RunView.GetData(), 0, Len, Font, SC.FontScale,
            TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
    }

    static int32 ComputeLegacyHudTextElementCount(
        bool bHasDigit,
        const FString& Value,
        TArrayView<const FHudNonDigitRun> Runs)
    {
        if (Value.IsEmpty())
        {
            return 0;
        }
        if (!bHasDigit)
        {
            return 1;
        }
        int32 Count = 0;
        for (const FHudNonDigitRun& R : Runs)
        {
            if (R.CoreLen > 0)
            {
                ++Count;
            }
        }
        for (TCHAR Ch : Value)
        {
            if (Ch >= TEXT('0') && Ch <= TEXT('9'))
            {
                ++Count;
            }
        }
        return Count;
    }

    static FShapedGlyphSequencePtr GetOrBuildHudShapedSequence(
        FSlateFontCache& FontCache,
        FHudFontMetricsEntry& Entry,
        float FontScale,
        const FString& Value,
        bool bHasDigit,
        TArrayView<const FHudNonDigitRun> Runs,
        bool* bOutCacheHit = nullptr)
    {
        if (bOutCacheHit)
        {
            *bOutCacheHit = false;
        }
        if (Value.IsEmpty())
        {
            return nullptr;
        }

        FHudShapedScaleCache& SC = FindOrBuildShapedScaleCache(FontCache, Entry, FontScale);
        if (SC.MaxTextHeight == 0)
        {
            return nullptr;
        }

        const int32 Len = Value.Len();
        const bool bCacheable = (Len <= TourHudFontConstants::MaxCachedShapedTextLen);
        FHudCachedShapedSeq* FullSlot = nullptr;
        if (bCacheable)
        {
            const uint32 Hash = HashCombineFast(GetTypeHash(FStringView(Value)), bHasDigit ? 1u : 0u);
            FullSlot = &SC.FullSeqSlots[Hash & TourHudFontConstants::ShapedSeqCacheSlotMask];
            if (FullSlot->Sequence.IsValid()
                && !FullSlot->Sequence->IsDirty()
                && FullSlot->bTabular == bHasDigit
                && FullSlot->Text.Len() == Len
                && FCString::Strncmp(*FullSlot->Text, *Value, Len) == 0)
            {
                if (bOutCacheHit)
                {
                    *bOutCacheHit = true;
                }
                return FullSlot->Sequence;
            }
        }

        FShapedGlyphSequencePtr BuiltSeq;
        if (!bHasDigit)
        {
            const FShapedGlyphSequenceRef Seq = FontCache.ShapeBidirectionalText(
                Value, Entry.Font, SC.FontScale,
                TextBiDi::ETextDirection::LeftToRight, ETextShapingMethod::Auto);
            if (Seq->GetGlyphsToRender().Num() > 0 && Seq->GetMaxTextHeight() > 0)
            {
                BuiltSeq = Seq;
            }
        }
        else if (SC.bDigitsValid)
        {
            TArray<FShapedGlyphEntry> Glyphs;
            Glyphs.Reserve(FMath::Max(Len, TourHudFontConstants::ShapedGlyphReserveCount));

            const float Scale = SC.FontScale;
            const FStringView ValueView(Value);
            float RelX = 0.0f;
            int32 PenPx = 0;
            int32 RunIdx = 0;
            int32 RunStart = -1;

            for (int32 I = 0; I <= Len; ++I)
            {
                const bool bIsDigit = (I < Len) && (Value[I] >= TEXT('0') && Value[I] <= TEXT('9'));
                if (I == Len || bIsDigit)
                {
                    if (RunStart >= 0)
                    {
                        const FHudNonDigitRun& R = Runs[RunIdx++];
                        const float LeadW = float(R.LeadSpaces) * Entry.SpaceW;
                        RelX += LeadW;
                        if (R.CoreLen > 0)
                        {
                            const int32 RunStartPx = FMath::RoundToInt(RelX * Scale);
                            FShapedGlyphEntry SingleGlyph;
                            if (R.CoreLen == 1 && TryGetAsciiGlyphTemplate(FontCache, Entry.Font, SC, Value[R.CoreStart], SingleGlyph))
                            {
                                SingleGlyph.SourceIndex = R.CoreStart;
                                const int32 DeltaPx = RunStartPx - PenPx;
                                SingleGlyph.XOffset = static_cast<int16>(FMath::Clamp<int32>(int32(SingleGlyph.XOffset) + DeltaPx, MIN_int16, MAX_int16));
                                const int32 AdvPx = FMath::Clamp<int32>(int32(SingleGlyph.XAdvance) + DeltaPx, MIN_int16, MAX_int16);
                                SingleGlyph.XAdvance = static_cast<int16>(AdvPx);
                                PenPx += AdvPx;
                                Glyphs.Add(SingleGlyph);
                            }
                            else
                            {
                                const FShapedGlyphSequencePtr RunSeq = GetOrShapeRunSequence(
                                    FontCache, Entry.Font, SC, ValueView.Mid(R.CoreStart, R.CoreLen));
                                if (RunSeq.IsValid())
                                {
                                    const TArray<FShapedGlyphEntry>& RunGlyphs = RunSeq->GetGlyphsToRender();
                                    for (int32 GIdx = 0; GIdx < RunGlyphs.Num(); ++GIdx)
                                    {
                                        FShapedGlyphEntry G = RunGlyphs[GIdx];
                                        G.SourceIndex = R.CoreStart + G.SourceIndex;
                                        if (GIdx == 0)
                                        {
                                            const int32 DeltaPx = RunStartPx - PenPx;
                                            G.XOffset = static_cast<int16>(FMath::Clamp<int32>(int32(G.XOffset) + DeltaPx, MIN_int16, MAX_int16));
                                            G.XAdvance = static_cast<int16>(FMath::Clamp<int32>(int32(G.XAdvance) + DeltaPx, MIN_int16, MAX_int16));
                                        }
                                        PenPx += int32(G.XAdvance);
                                        Glyphs.Add(G);
                                    }
                                }
                            }
                        }
                        RelX += (R.RunWidth - LeadW);
                        RunStart = -1;
                    }

                    if (bIsDigit)
                    {
                        const int32 DigitIdx = int32(Value[I] - TEXT('0'));
                        FShapedGlyphEntry G = SC.DigitGlyphs[DigitIdx];
                        G.SourceIndex = I;
                        const int32 DigitTargetPx = FMath::RoundToInt((RelX + Entry.DigitPadX[DigitIdx]) * Scale);
                        const int32 NextSlotPx = FMath::RoundToInt((RelX + Entry.MaxDigitW) * Scale);
                        const int32 OffsetDeltaPx = DigitTargetPx - PenPx;
                        const int32 AdvancePx = NextSlotPx - PenPx;
                        G.XOffset = static_cast<int16>(FMath::Clamp<int32>(int32(G.XOffset) + OffsetDeltaPx, MIN_int16, MAX_int16));
                        G.XAdvance = static_cast<int16>(FMath::Clamp<int32>(AdvancePx, MIN_int16, MAX_int16));
                        PenPx += int32(G.XAdvance);
                        RelX += Entry.MaxDigitW;
                        Glyphs.Add(G);
                    }
                }
                else if (RunStart < 0)
                {
                    RunStart = I;
                }
            }

            if (Glyphs.Num() > 0)
            {
                BuiltSeq = MakeShared<FShapedGlyphSequence>(
                    MoveTemp(Glyphs),
                    SC.TextBaseline,
                    SC.MaxTextHeight,
                    SC.FontMaterial,
                    SC.bMaterialIsStencil,
                    SC.OutlineSettings,
                    FShapedGlyphSequence::FSourceTextRange(0, Len));
            }
        }

        if (bCacheable && FullSlot && BuiltSeq.IsValid())
        {
            FullSlot->Text = Value;
            FullSlot->Sequence = BuiltSeq;
            FullSlot->bTabular = bHasDigit;
        }
        return BuiltSeq;
    }

    void Reset()
    {
        Entries.Reset();
        CachedMeasureService = nullptr;
        CacheHits = 0;
        CacheMisses = 0;
    }

    uint64 GetCacheHits() const { return CacheHits; }
    uint64 GetCacheMisses() const { return CacheMisses; }
    int32 GetEntryCount() const { return Entries.Num(); }

private:
    const FSlateFontMeasure* CachedMeasureService = nullptr;
    TMap<FKey, FHudFontMetricsEntry> Entries;
    uint64 CacheHits = 0;
    uint64 CacheMisses = 0;
};
}
