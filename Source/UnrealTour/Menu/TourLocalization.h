#pragma once

#include "CoreMinimal.h"
#include "Fonts/SlateFontInfo.h"
#include "../AI/TourAIDriverProfile.h"

class UFont;
struct FCompositeFont;

// Supported UI/HUD display languages.
// Persisted in Saved/UserSettings.ini under [Interface] Language=en | zh-CN.
enum class ETourLanguage : uint8
{
    English = 0,
    SimplifiedChinese = 1
};

// Shared localization and CJK composite font foundation used by both Menu/Settings
// (ui) and In-Game Pause/HUD (hud). Zero-allocation string lookup; all C++ source
// literals use explicit \uXXXX Unicode escapes so MSVC produces exact UTF-16
// strings regardless of Windows host ANSI codepage.
namespace TourLoc
{
    // Global active language state (hot-swappable at runtime with zero restart).
    void SetLanguage(ETourLanguage Language);
    ETourLanguage GetLanguage();
    inline bool IsChinese() { return GetLanguage() == ETourLanguage::SimplifiedChinese; }

    // Serialization helpers for INI / CLI ("en" / "zh-CN").
    const TCHAR* LanguageKey(ETourLanguage Language);
    bool TryParseLanguage(const FString& Raw, ETourLanguage& OutLanguage);

    // Native endonym shown in BOTH languages ("English" / "简体中文") so a user can
    // always recognize and recover their language setting.
    const TCHAR* LanguageNativeLabel(ETourLanguage Language);

    // Fast, zero-allocation localized literal selector.
    inline const TCHAR* Pick(const TCHAR* En, const TCHAR* ZhCn)
    {
        return IsChinese() ? ZhCn : En;
    }

    inline FString PickString(const FString& En, const FString& ZhCn)
    {
        return IsChinese() ? ZhCn : En;
    }

    // Resolves the best available CJK font files on the current platform
    // (Windows: Microsoft YaHei msyh.ttc/msyhbd.ttc -> DengXian -> SimHei ->
    // UE bundled DroidSansFallback.ttf). Returns true when valid files exist.
    bool ResolveCjkFontFiles(FString& OutRegularPath, FString& OutBoldPath);

    // Shared composite font: UE Roboto DefaultTypeface (preserving crisp motorsport
    // Latin/digits/acronyms) + CJK SubTypeface & FallbackTypeface (zero tofu boxes).
    TSharedRef<const FCompositeFont> GetCompositeFont();

    // Slate font helpers (drop-in replacement for FCoreStyle::GetDefaultFontStyle).
    FSlateFontInfo MakeSlateFont(float Size, bool bBold = false);
    FSlateFontInfo MakeSlateFont(float Size, FName TypefaceName);

    // Canvas / HUD runtime font helpers for hud team (Item 213) to render crisp CJK
    // via FCanvas::DrawText or FCanvasTextItem with zero duplication.
    UFont* GetCanvasFont();
    FSlateFontInfo MakeCanvasFontInfo(float Size, bool bBold = false);

    // Localized AI driver personality & 6-axis DNA labels (EN + zh-CN, Bot Item 315).
    UNREALTOUR_API const TCHAR* AiArchetypeName(TourAI::EDriverArchetype Archetype);
    UNREALTOUR_API const TCHAR* AiArchetypeShortTag(TourAI::EDriverArchetype Archetype);
    UNREALTOUR_API const TCHAR* AiArchetypeSummary(TourAI::EDriverArchetype Archetype);
    UNREALTOUR_API const TCHAR* AiCustomTag();
    UNREALTOUR_API const TCHAR* AiCustomSummary();
    UNREALTOUR_API const TCHAR* AiDnaAxisLabel(int32 AxisIndex);
}
