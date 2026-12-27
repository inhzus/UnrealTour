#include "TourLocalization.h"

#include "Engine/Font.h"
#include "Fonts/CompositeFont.h"
#include "Fonts/UnicodeBlockRange.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "UObject/Package.h"
#include "UObject/WeakObjectPtr.h"
#include <atomic>

namespace TourLoc
{
namespace
{
    std::atomic<uint8> GActiveLanguage{static_cast<uint8>(ETourLanguage::English)};

    FString NormalizeFontPath(FString Path)
    {
        Path.ReplaceInline(TEXT("\\"), TEXT("/"));
        return Path;
    }

    FString EngineSlateFontPath(const TCHAR* Filename)
    {
        return NormalizeFontPath(FPaths::EngineContentDir() / TEXT("Slate") / TEXT("Fonts") / Filename);
    }

    bool FileExistsNonEmpty(const FString& Path)
    {
        return !Path.IsEmpty() && IFileManager::Get().FileExists(*Path) && IFileManager::Get().FileSize(*Path) > 0;
    }

    void AppendRange(FCompositeSubFont& SubFont, EUnicodeBlockRange Block)
    {
        SubFont.CharacterRanges.Add(FUnicodeBlockRange::GetUnicodeBlockRange(Block).GetRange());
    }

    TSharedRef<const FCompositeFont> BuildCompositeFont()
    {
        TSharedRef<FCompositeFont> Font = MakeShared<FCompositeFont>();

        auto AddDefault = [&](const TCHAR* Name, const TCHAR* Filename, EFontHinting Hinting = EFontHinting::Default)
        {
            const FString FullPath = EngineSlateFontPath(Filename);
            if (FileExistsNonEmpty(FullPath))
            {
                Font->DefaultTypeface.AppendFont(Name, FullPath, Hinting, EFontLoadingPolicy::LazyLoad);
            }
        };

        // Preserve UE's crisp Roboto typeface for Latin, digits, units, and motorsport acronyms.
        AddDefault(TEXT("Regular"), TEXT("Roboto-Regular.ttf"));
        AddDefault(TEXT("Italic"), TEXT("Roboto-Italic.ttf"));
        AddDefault(TEXT("Bold"), TEXT("Roboto-Bold.ttf"));
        AddDefault(TEXT("BoldItalic"), TEXT("Roboto-BoldItalic.ttf"));
        AddDefault(TEXT("BoldCondensed"), TEXT("Roboto-BoldCondensed.ttf"));
        AddDefault(TEXT("BoldCondensedItalic"), TEXT("Roboto-BoldCondensedItalic.ttf"));
        AddDefault(TEXT("Black"), TEXT("Roboto-Black.ttf"));
        AddDefault(TEXT("BlackItalic"), TEXT("Roboto-BlackItalic.ttf"));
        AddDefault(TEXT("Medium"), TEXT("Roboto-Medium.ttf"));
        AddDefault(TEXT("Light"), TEXT("Roboto-Light.ttf"));
        AddDefault(TEXT("VeryLight"), TEXT("Roboto-Light.ttf"), EFontHinting::Auto);
        AddDefault(TEXT("Mono"), TEXT("DroidSansMono.ttf"));

        FString CjkRegular;
        FString CjkBold;
        ResolveCjkFontFiles(CjkRegular, CjkBold);
        if (CjkBold.IsEmpty()) CjkBold = CjkRegular;
        if (CjkRegular.IsEmpty()) CjkRegular = CjkBold;

        if (!CjkRegular.IsEmpty())
        {
            // Dedicated CJK sub-typeface active unconditionally (independent of UE culture
            // and GIsEditor) so Simplified Chinese renders crisply in both -game and Editor.
            FCompositeSubFont& CjkSub = Font->SubTypefaces.AddDefaulted_GetRef();
            CjkSub.ScalingFactor = 0.96f;
            AppendRange(CjkSub, EUnicodeBlockRange::CJKRadicalsSupplement);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKSymbolsAndPunctuation);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKStrokes);
            AppendRange(CjkSub, EUnicodeBlockRange::EnclosedCJKLettersAndMonths);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKCompatibility);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKUnifiedIdeographsExtensionA);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKUnifiedIdeographs);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKCompatibilityIdeographs);
            AppendRange(CjkSub, EUnicodeBlockRange::CJKCompatibilityForms);
            AppendRange(CjkSub, EUnicodeBlockRange::HalfwidthAndFullwidthForms);

            auto AddCjk = [&](const TCHAR* Name, const FString& Path)
            {
                CjkSub.Typeface.AppendFont(Name, Path, EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
            };
            AddCjk(TEXT("Regular"), CjkRegular);
            AddCjk(TEXT("Italic"), CjkRegular);
            AddCjk(TEXT("Light"), CjkRegular);
            AddCjk(TEXT("VeryLight"), CjkRegular);
            AddCjk(TEXT("Mono"), CjkRegular);
            AddCjk(TEXT("Bold"), CjkBold);
            AddCjk(TEXT("BoldItalic"), CjkBold);
            AddCjk(TEXT("BoldCondensed"), CjkBold);
            AddCjk(TEXT("BoldCondensedItalic"), CjkBold);
            AddCjk(TEXT("Medium"), CjkBold);
            AddCjk(TEXT("Black"), CjkBold);
            AddCjk(TEXT("BlackItalic"), CjkBold);

            // Last-resort fallback typeface ensures zero missing-glyph tofu boxes.
            Font->FallbackTypeface.ScalingFactor = 0.96f;
            Font->FallbackTypeface.Typeface.AppendFont(TEXT("Regular"), CjkRegular, EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
            Font->FallbackTypeface.Typeface.AppendFont(TEXT("Bold"), CjkBold, EFontHinting::Default, EFontLoadingPolicy::LazyLoad);
        }

        return Font;
    }
}

void SetLanguage(ETourLanguage Language)
{
    const uint8 Raw = (Language == ETourLanguage::SimplifiedChinese)
        ? static_cast<uint8>(ETourLanguage::SimplifiedChinese)
        : static_cast<uint8>(ETourLanguage::English);
    GActiveLanguage.store(Raw, std::memory_order_relaxed);
}

ETourLanguage GetLanguage()
{
    return GActiveLanguage.load(std::memory_order_relaxed) == static_cast<uint8>(ETourLanguage::SimplifiedChinese)
        ? ETourLanguage::SimplifiedChinese
        : ETourLanguage::English;
}

const TCHAR* LanguageKey(ETourLanguage Language)
{
    return Language == ETourLanguage::SimplifiedChinese ? TEXT("zh-CN") : TEXT("en");
}

bool TryParseLanguage(const FString& Raw, ETourLanguage& OutLanguage)
{
    const FString Lower = Raw.TrimStartAndEnd().ToLower();
    if (Lower == TEXT("en") || Lower == TEXT("en-us") || Lower == TEXT("en_us") ||
        Lower == TEXT("english") || Lower == TEXT("0"))
    {
        OutLanguage = ETourLanguage::English;
        return true;
    }
    if (Lower == TEXT("zh-cn") || Lower == TEXT("zh_cn") || Lower == TEXT("zh-hans") ||
        Lower == TEXT("zh_hans") || Lower == TEXT("zh") || Lower == TEXT("cn") ||
        Lower == TEXT("chinese") || Lower == TEXT("schinese") || Lower == TEXT("1"))
    {
        OutLanguage = ETourLanguage::SimplifiedChinese;
        return true;
    }
    return false;
}

const TCHAR* LanguageNativeLabel(ETourLanguage Language)
{
    // "English" / "简体中文" (explicit \uXXXX UTF-16 escapes — zero MSVC codepage risk)
    return Language == ETourLanguage::SimplifiedChinese
        ? TEXT("\u7B80\u4F53\u4E2D\u6587")
        : TEXT("English");
}

bool ResolveCjkFontFiles(FString& OutRegularPath, FString& OutBoldPath)
{
    OutRegularPath.Reset();
    OutBoldPath.Reset();

    TArray<FString> FontDirs;
#if PLATFORM_WINDOWS
    const FString WinDir = FPlatformMisc::GetEnvironmentVariable(TEXT("WINDIR"));
    if (!WinDir.IsEmpty())
    {
        FontDirs.AddUnique(NormalizeFontPath(WinDir / TEXT("Fonts")));
    }
    FontDirs.AddUnique(TEXT("C:/Windows/Fonts"));
#endif

    struct FCandidatePair
    {
        const TCHAR* Regular;
        const TCHAR* Bold;
    };
    static const FCandidatePair WindowsCandidates[] = {
        {TEXT("msyh.ttc"), TEXT("msyhbd.ttc")},     // Microsoft YaHei (standard Win10/11, crisp Regular + Bold)
        {TEXT("Deng.ttf"), TEXT("Dengb.ttf")},      // DengXian (standard Win10/11)
        {TEXT("simhei.ttf"), TEXT("simhei.ttf")},   // SimHei fallback
    };

    for (const FString& Dir : FontDirs)
    {
        for (const FCandidatePair& Pair : WindowsCandidates)
        {
            const FString RegPath = NormalizeFontPath(Dir / Pair.Regular);
            if (FileExistsNonEmpty(RegPath))
            {
                const FString BoldPath = NormalizeFontPath(Dir / Pair.Bold);
                OutRegularPath = RegPath;
                OutBoldPath = FileExistsNonEmpty(BoldPath) ? BoldPath : RegPath;
                return true;
            }
        }
    }

    // Cross-platform fallback bundled with Unreal Engine.
    const FString DroidFallback = EngineSlateFontPath(TEXT("DroidSansFallback.ttf"));
    if (FileExistsNonEmpty(DroidFallback))
    {
        OutRegularPath = DroidFallback;
        OutBoldPath = DroidFallback;
        return true;
    }

    return false;
}

TSharedRef<const FCompositeFont> GetCompositeFont()
{
    static FCriticalSection Mutex;
    static TSharedPtr<const FCompositeFont> Cached;
    FScopeLock Lock(&Mutex);
    if (!Cached.IsValid())
    {
        Cached = BuildCompositeFont();
    }
    return Cached.ToSharedRef();
}

FSlateFontInfo MakeSlateFont(float Size, bool bBold)
{
    return MakeSlateFont(Size, bBold ? FName(TEXT("Bold")) : FName(TEXT("Regular")));
}

FSlateFontInfo MakeSlateFont(float Size, FName TypefaceName)
{
    const float ClampedSize = FMath::Max(1.f, Size);
    const FName EffectiveFace = TypefaceName.IsNone() ? FName(TEXT("Regular")) : TypefaceName;
    return FSlateFontInfo(GetCompositeFont(), ClampedSize, EffectiveFace);
}

UFont* GetCanvasFont()
{
    static TWeakObjectPtr<UFont> CachedCanvasFont;
    if (CachedCanvasFont.IsValid())
    {
        return CachedCanvasFont.Get();
    }
    if (!UObjectInitialized() || IsEngineExitRequested())
    {
        return nullptr;
    }
    UFont* Font = NewObject<UFont>(GetTransientPackage(), NAME_None, RF_Transient);
    if (!Font)
    {
        return nullptr;
    }
    Font->FontCacheType = EFontCacheType::Runtime;
    Font->RuntimeFontSource = ERuntimeFontSource::Asset;
    Font->LegacyFontSize = 18;
    Font->LegacyFontName = TEXT("Bold");
    Font->GetMutableInternalCompositeFont() = *GetCompositeFont();
    Font->AddToRoot();
    CachedCanvasFont = Font;
    return Font;
}

FSlateFontInfo MakeCanvasFontInfo(float Size, bool bBold)
{
    return MakeSlateFont(Size, bBold);
}

const TCHAR* AiArchetypeName(TourAI::EDriverArchetype Archetype)
{
    using TourAI::EDriverArchetype;
    switch (Archetype)
    {
    case EDriverArchetype::PrecisionPace:
        return Pick(TEXT("Precision Pace"), TEXT("\u7CBE\u51C6\u8282\u594F"));
    case EDriverArchetype::ApexHunter:
        return Pick(TEXT("Apex Hunter"), TEXT("\u5F2F\u5FC3\u730E\u624B"));
    case EDriverArchetype::DefensiveWall:
        return Pick(TEXT("Defensive Wall"), TEXT("\u94C1\u58C1\u9632\u5B88"));
    case EDriverArchetype::QualifyingCharger:
        return Pick(TEXT("Qualifying Charger"), TEXT("\u6392\u4F4D\u51B2\u523A"));
    case EDriverArchetype::TireWhisperer:
        return Pick(TEXT("Tire Whisperer"), TEXT("\u8F6E\u80CE\u5927\u5E08"));
    case EDriverArchetype::SwitchbackArtist:
        return Pick(TEXT("Switchback Artist"), TEXT("\u53CD\u5207\u5927\u5E08"));
    case EDriverArchetype::Opportunist:
        return Pick(TEXT("Opportunist"), TEXT("\u673A\u4F1A\u4E3B\u4E49"));
    case EDriverArchetype::Balanced:
    default:
        return Pick(TEXT("Balanced"), TEXT("\u5747\u8861\u7B56\u7565"));
    }
}

const TCHAR* AiArchetypeShortTag(TourAI::EDriverArchetype Archetype)
{
    using TourAI::EDriverArchetype;
    switch (Archetype)
    {
    case EDriverArchetype::PrecisionPace:
        return Pick(TEXT("U-MOMENTUM"), TEXT("U\u7EBF\u63A7\u901F"));
    case EDriverArchetype::ApexHunter:
        return Pick(TEXT("V-BRAKER"), TEXT("V\u7EBF\u665A\u5239"));
    case EDriverArchetype::DefensiveWall:
        return Pick(TEXT("IRON WALL"), TEXT("\u94C1\u58C1\u9632\u5B88"));
    case EDriverArchetype::QualifyingCharger:
        return Pick(TEXT("CHARGER"), TEXT("\u6781\u9650\u51B2\u523A"));
    case EDriverArchetype::TireWhisperer:
        return Pick(TEXT("TIRE CARE"), TEXT("\u63A7\u6E29\u5927\u5E08"));
    case EDriverArchetype::SwitchbackArtist:
        return Pick(TEXT("SWITCHBACK"), TEXT("\u53CD\u5207\u4E13\u5BB6"));
    case EDriverArchetype::Opportunist:
        return Pick(TEXT("OPPORTUNIST"), TEXT("\u673A\u4F1A\u4E3B\u4E49"));
    case EDriverArchetype::Balanced:
    default:
        return Pick(TEXT("STRATEGIST"), TEXT("\u5747\u8861\u7B56\u7565"));
    }
}

const TCHAR* AiArchetypeSummary(TourAI::EDriverArchetype Archetype)
{
    using TourAI::EDriverArchetype;
    switch (Archetype)
    {
    case EDriverArchetype::PrecisionPace:
        return Pick(
            TEXT("Smooth U-line corner speed, high composure under pressure, strong tire conservation."),
            TEXT("\u987A\u6ED1U\u578B\u8D70\u7EBF\u4FDD\u6301\u8FC7\u5F2F\u901F\u5EA6\uFF0C\u6297\u538B\u6C89\u7A33\u4E14\u4FDD\u80CE\u51FA\u8272\u3002"));
    case EDriverArchetype::ApexHunter:
        return Pick(
            TEXT("Deep V-line late braking and bold inside dives; hard on front tire temperatures."),
            TEXT("\u6DF1\u665A\u5239V\u578B\u5207\u5F2F\u4E0E\u679C\u65AD\u5185\u7EBF\u5F3A\u63D2\uFF0C\u8FDB\u653B\u9510\u5229\u4F46\u80CE\u6E29\u8D1F\u62C5\u9AD8\u3002"));
    case EDriverArchetype::DefensiveWall:
        return Pick(
            TEXT("Proactive FIA one-move inside defense and firm apex protection against late dives."),
            TEXT("\u4E3B\u52A8\u5185\u7EBF\u5408\u89C4\u9632\u5B88\uFF0C\u64C5\u957F\u5C01\u9501\u665A\u5239\u8DEF\u7EBF\u4E0E\u5B88\u4F4F\u5F2F\u5FC3\u3002"));
    case EDriverArchetype::QualifyingCharger:
        return Pick(
            TEXT("Maximum early-stint attack and braking aggression; vulnerable to tire heat and rear pressure."),
            TEXT("\u524D\u671F\u6781\u9650\u8FDB\u653B\u4E0E\u6FC0\u8FDB\u5239\u8F66\uFF0C\u957F\u8DDD\u79BB\u6613\u53D7\u80CE\u6E29\u4E0E\u8FFD\u51FB\u538B\u529B\u5F71\u54CD\u3002"));
    case EDriverArchetype::TireWhisperer:
        return Pick(
            TEXT("Gentle U-line inputs and peak thermal discipline for strong late-stint grip."),
            TEXT("\u67D4\u548CU\u578B\u8D70\u7EBF\u914D\u9876\u7EA7\u80CE\u6E29\u63A7\u5236\uFF0C\u6BD4\u8D5B\u540E\u6BB5\u6293\u5730\u529B\u4F18\u52BF\u660E\u663E\u3002"));
    case EDriverArchetype::SwitchbackArtist:
        return Pick(
            TEXT("Sharp V-line late apexes engineered to square off exits and execute over-under cutbacks."),
            TEXT("\u6781\u81F4V\u578B\u665A\u5F2F\u5FC3\u8D70\u7EBF\uFF0C\u64C5\u957F\u5229\u7528\u51FA\u5F2F\u52A0\u901F\u5B8C\u6210\u4EA4\u53C9\u53CD\u5207\u8D85\u8F66\u3002"));
    case EDriverArchetype::Opportunist:
        return Pick(
            TEXT("Aggressive passer who pounces on any gap, trading defensive firmness for attack speed."),
            TEXT("\u55C5\u89C9\u654F\u9510\u7684\u8FDB\u653B\u578B\u8F66\u624B\uFF0C\u6293\u7A7A\u5F53\u679C\u65AD\u4F46\u9632\u5B88\u504F\u67D4\u3002"));
    case EDriverArchetype::Balanced:
    default:
        return Pick(
            TEXT("Neutral baseline across all 6 axes with composed racecraft and steady tire wear."),
            TEXT("\u516D\u7EF4\u5747\u8861\u7684\u57FA\u51C6\u8F66\u624B\uFF0C\u653B\u5B88\u517C\u5907\u4E14\u8282\u594F\u7A33\u5B9A\u3002"));
    }
}

const TCHAR* AiCustomTag()
{
    return Pick(TEXT("CUSTOM"), TEXT("\u81EA\u5B9A\u4E49"));
}

const TCHAR* AiCustomSummary()
{
    return Pick(
        TEXT("Custom 6-axis Driver DNA tuned directly by player."),
        TEXT("\u73A9\u5BB6\u624B\u52A8\u5FAE\u8C03\u7684\u516D\u7EF4\u8F66\u624B\u6027\u683C\u53C2\u6570\u3002"));
}

const TCHAR* AiDnaAxisLabel(int32 AxisIndex)
{
    switch (AxisIndex)
    {
    case 0:  return Pick(TEXT("V/U LINE"), TEXT("\u8D70\u7EBF V/U"));
    case 1:  return Pick(TEXT("BRAKING"), TEXT("\u665A\u5239\u6FC0\u8FDB"));
    case 2:  return Pick(TEXT("BOLDNESS"), TEXT("\u8D85\u8F66\u80C6\u8BC6"));
    case 3:  return Pick(TEXT("DEFENSE"), TEXT("\u9632\u5B88\u786C\u5EA6"));
    case 4:  return Pick(TEXT("COMPOSURE"), TEXT("\u6297\u538B\u7A33\u5B9A"));
    case 5:  return Pick(TEXT("TIRE CARE"), TEXT("\u4FDD\u80CE\u63A7\u6E29"));
    default: return TEXT("");
    }
}
}
