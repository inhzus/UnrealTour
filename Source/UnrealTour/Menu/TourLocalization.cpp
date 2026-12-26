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
}
