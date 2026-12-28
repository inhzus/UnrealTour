#include "CoreMinimal.h"
#include "TourLocalization.h"
#include "TourMenuModel.h"
#include "../TourSettings.h"
#include "../HUD/TourDisplayInternal.h"
#include "../HUD/TourSlateRaceResults.h"
#include "Engine/Font.h"
#include "Fonts/CompositeFont.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
    struct FScopedLanguageRestore
    {
        ETourLanguage Saved;
        FScopedLanguageRestore() : Saved(TourLoc::GetLanguage()) {}
        ~FScopedLanguageRestore() { TourLoc::SetLanguage(Saved); }
    };

    bool MatchesUtf16Codepoints(const FString& Str, std::initializer_list<uint16> Expected)
    {
        if (Str.Len() != int32(Expected.size())) return false;
        int32 I = 0;
        for (uint16 Cp : Expected)
        {
            if (static_cast<uint16>(Str[I++]) != Cp) return false;
        }
        return true;
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMenuLocalizationTest, "UnrealTour.Menu.Localization",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMenuLocalizationTest::RunTest(const FString&)
{
    FScopedLanguageRestore LangGuard;

    // 1. Exact UTF-16 Chinese codepoint integrity (guarantees zero MSVC codepage mojibake).
    {
        const FString NativeZh(TourLoc::LanguageNativeLabel(ETourLanguage::SimplifiedChinese));
        const FString NativeEn(TourLoc::LanguageNativeLabel(ETourLanguage::English));
        TestEqual(TEXT("English native label"), NativeEn, FString(TEXT("English")));
        TestTrue(TEXT("Simplified Chinese native label has exact UTF-16 codepoints (简体中文)"),
            MatchesUtf16Codepoints(NativeZh, {0x7B80, 0x4F53, 0x4E2D, 0x6587}));

        // Native endonyms stay recognizable regardless of currently active language.
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestEqual(TEXT("English native label stays English in zh-CN"),
            FString(TourLoc::LanguageNativeLabel(ETourLanguage::English)), FString(TEXT("English")));
        TestTrue(TEXT("Chinese native label stays 简体中文 in zh-CN"),
            MatchesUtf16Codepoints(TourLoc::LanguageNativeLabel(ETourLanguage::SimplifiedChinese),
                {0x7B80, 0x4F53, 0x4E2D, 0x6587}));
        TourLoc::SetLanguage(ETourLanguage::English);
        TestTrue(TEXT("Chinese native label stays 简体中文 in en"),
            MatchesUtf16Codepoints(TourLoc::LanguageNativeLabel(ETourLanguage::SimplifiedChinese),
                {0x7B80, 0x4F53, 0x4E2D, 0x6587}));

        // Verify Pick() exact codepoints for core tabs (主页 / 车库 / 赛道 / 设置).
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestTrue(TEXT("Settings category Audio is 音频"),
            MatchesUtf16Codepoints(TourSettings::CategoryName(TourSettings::ECategory::Audio), {0x97F3, 0x9891}));
        TestTrue(TEXT("Settings category Controls is 操控"),
            MatchesUtf16Codepoints(TourSettings::CategoryName(TourSettings::ECategory::Controls), {0x64CD, 0x63A7}));
        TestTrue(TEXT("Settings category Bindings is 键位"),
            MatchesUtf16Codepoints(TourSettings::CategoryName(TourSettings::ECategory::Bindings), {0x952E, 0x4F4D}));
        TestTrue(TEXT("Settings category Credits is 关于"),
            MatchesUtf16Codepoints(TourSettings::CategoryName(TourSettings::ECategory::Credits), {0x5173, 0x4E8E}));
        TestTrue(TEXT("MapView Orbit short label is 航拍"),
            MatchesUtf16Codepoints(TourMenu::MapViewShortLabel(TourMenu::EMapView::Orbit), {0x822A, 0x62CD}));
        TestTrue(TEXT("MapView TopDown short label is 俯瞰"),
            MatchesUtf16Codepoints(TourMenu::MapViewShortLabel(TourMenu::EMapView::TopDown), {0x4FEF, 0x77B0}));
        TestTrue(TEXT("MapView Cinematic short label is 赛道边"),
            MatchesUtf16Codepoints(TourMenu::MapViewShortLabel(TourMenu::EMapView::Cinematic), {0x8D5B, 0x9053, 0x8FB9}));
        TestTrue(TEXT("Race mode label is 正赛"),
            MatchesUtf16Codepoints(TourMenu::RaceModeLabel(TourMenu::ERaceMode::Race), {0x6B63, 0x8D5B}));
        TestTrue(TEXT("Qualifying mode label is 排位赛"),
            MatchesUtf16Codepoints(TourMenu::RaceModeLabel(TourMenu::ERaceMode::Qualifying), {0x6392, 0x4F4D, 0x8D5B}));
        TestTrue(TEXT("Spectate mode label is 观战"),
            MatchesUtf16Codepoints(TourMenu::RaceModeLabel(TourMenu::ERaceMode::Spectate), {0x89C2, 0x6218}));
        TestTrue(TEXT("LapCount focus label is 圈数"),
            MatchesUtf16Codepoints(TourMenu::FocusLabel(TourMenu::EFocus::LapCount), {0x5708, 0x6570}));
        TestTrue(TEXT("Qualifying auto-upgrade toast is zh-CN"),
            TourMenu::QualifyingAutoUpgradeToast().Contains(TEXT("\u6B63\u8D5B\u6A21\u5F0F")) &&
            TourMenu::QualifyingAutoUpgradeToast().Contains(TEXT("AI")));
        TestTrue(TEXT("Race results Race Again button is 再来一局"),
            MatchesUtf16Codepoints(TourRaceResults::ButtonLabel(TourRaceResults::EButton::RaceAgain), {0x518D, 0x6765, 0x4E00, 0x5C40}));
        TestTrue(TEXT("Race results Return To Menu button is 返回菜单"),
            MatchesUtf16Codepoints(TourRaceResults::ButtonLabel(TourRaceResults::EButton::ReturnToMenu), {0x8FD4, 0x56DE, 0x83DC, 0x5355}));
        TestTrue(TEXT("Race results Spectate headline is 比赛结束"),
            MatchesUtf16Codepoints(TourRaceResults::FormatHeadline(true, 1), {0x6BD4, 0x8D5B, 0x7ED3, 0x675F}));
        TestTrue(TEXT("Race results Penalty preserves authentic +3.0s format in zh-CN"),
            TourRaceResults::FormatPenalty(3.0) == TEXT("+3.0s"));

        // Verify Suzuka Circuit zh-CN localization across circuit name, country, direction, captions & corner notes.
        const TourMenu::FTrackEntry* SuzukaTrack = nullptr;
        for (const TourMenu::FTrackEntry& T : TourMenu::Tracks())
        {
            if (T.CircuitId == TourTrackRegistry::ETourCircuitId::SuzukaGP) { SuzukaTrack = &T; break; }
        }
        TestNotNull(TEXT("Suzuka registered in TourMenu::Tracks()"), SuzukaTrack);
        if (SuzukaTrack)
        {
            TestTrue(TEXT("ZH Suzuka name is 铃鹿赛道"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackName(*SuzukaTrack), {0x94C3, 0x9E7F, 0x8D5B, 0x9053}));
            TestTrue(TEXT("ZH Suzuka country is 日本"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackCountry(*SuzukaTrack), {0x65E5, 0x672C}));
            TestTrue(TEXT("ZH Suzuka direction is 8字形"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackDirection(*SuzukaTrack), {0x0038, 0x5B57, 0x5F62}));
            TestTrue(TEXT("ZH Suzuka summary mentions 8 字形 & 130R"),
                TourMenu::LocalizedTrackSummary(*SuzukaTrack).Contains(TEXT("130R")) &&
                TourMenu::LocalizedTrackSummary(*SuzukaTrack).Contains(TEXT("\u7ACB\u4EA4\u6865")));
            TestTrue(TEXT("ZH Suzuka Aerial caption mentions 大观览车"),
                TourMenu::MapViewLocationCaption(TourMenu::EMapView::Orbit, SuzukaTrack).Contains(TEXT("\u5927\u89C2\u89C8\u8F66")));
            TestTrue(TEXT("ZH Suzuka Overview caption mentions 铃鹿"),
                TourMenu::MapViewLocationCaption(TourMenu::EMapView::TopDown, SuzukaTrack).Contains(TEXT("\u94C3\u9E7F")));
            TestTrue(TEXT("ZH Suzuka Trackside caption mentions 立体交叉桥"),
                TourMenu::MapViewLocationCaption(TourMenu::EMapView::Cinematic, SuzukaTrack).Contains(TEXT("\u7ACB\u4F53\u4EA4\u53C9\u6865")));
            TestEqual(TEXT("Suzuka has 6 corner highlights"), SuzukaTrack->Highlights.Num(), 6);
            for (int32 HIdx = 0; HIdx < SuzukaTrack->Highlights.Num(); ++HIdx)
            {
                const FString NoteZh = TourMenu::LocalizedCornerNote(*SuzukaTrack, HIdx);
                TestTrue(*FString::Printf(TEXT("ZH Suzuka highlight %d note is localized"), HIdx),
                    !NoteZh.IsEmpty() && NoteZh != SuzukaTrack->Highlights[HIdx].Note);
            }
        }

        // Verify Monza GP zh-CN + EN localization & data-driven Desc.CountryZh + LocalizedTrackTabName across all circuits.
        const TourMenu::FTrackEntry* MonzaTrack = nullptr;
        for (const TourMenu::FTrackEntry& T : TourMenu::Tracks())
        {
            if (T.CircuitId == TourTrackRegistry::ETourCircuitId::MonzaGP) { MonzaTrack = &T; break; }
        }
        TestNotNull(TEXT("Monza GP registered in TourMenu::Tracks()"), MonzaTrack);
        if (MonzaTrack)
        {
            TestTrue(TEXT("ZH Monza full name is 蒙扎国家赛车场"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackName(*MonzaTrack),
                    {0x8499, 0x624E, 0x56FD, 0x5BB6, 0x8D5B, 0x8F66, 0x573A}));
            TestTrue(TEXT("ZH Monza tab short name is 蒙扎赛道"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackTabName(*MonzaTrack),
                    {0x8499, 0x624E, 0x8D5B, 0x9053}));
            TestTrue(TEXT("ZH Monza country is 意大利"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackCountry(*MonzaTrack),
                    {0x610F, 0x5927, 0x5229}));
            TestTrue(TEXT("ZH Monza direction is 顺时针"),
                MatchesUtf16Codepoints(TourMenu::LocalizedTrackDirection(*MonzaTrack),
                    {0x987A, 0x65F6, 0x9488}));
            TestTrue(TEXT("ZH Monza summary localized and concise (<= 44 chars)"),
                !TourMenu::LocalizedTrackSummary(*MonzaTrack).IsEmpty() &&
                TourMenu::LocalizedTrackSummary(*MonzaTrack) != MonzaTrack->CharacterSummary &&
                TourMenu::LocalizedTrackSummary(*MonzaTrack).Len() <= 44);
            TestTrue(TEXT("ZH Monza Aerial caption localized"),
                TourMenu::MapViewLocationCaption(TourMenu::EMapView::Orbit, MonzaTrack).Contains(TEXT("\u4E3B\u76F4\u9053")));
            TestTrue(TEXT("ZH Monza Overview caption localized"),
                TourMenu::MapViewLocationCaption(TourMenu::EMapView::TopDown, MonzaTrack).Contains(TEXT("\u8499\u624E")));
            TestTrue(TEXT("ZH Monza Trackside caption localized"),
                TourMenu::MapViewLocationCaption(TourMenu::EMapView::Cinematic, MonzaTrack).Contains(TEXT("\u963F\u65AF\u5361\u91CC")));
            TestEqual(TEXT("Monza has 6 corner highlights"), MonzaTrack->Highlights.Num(), 6);
            for (int32 HIdx = 0; HIdx < MonzaTrack->Highlights.Num(); ++HIdx)
            {
                const FString NoteZh = TourMenu::LocalizedCornerNote(*MonzaTrack, HIdx);
                TestTrue(*FString::Printf(TEXT("ZH Monza highlight %d note localized & <= 44 chars"), HIdx),
                    !NoteZh.IsEmpty() && NoteZh != MonzaTrack->Highlights[HIdx].Note && NoteZh.Len() <= 44);
            }
        }
        for (const TourMenu::FTrackEntry& T : TourMenu::Tracks())
        {
            TestFalse(*FString::Printf(TEXT("ZH country localized via Desc.CountryZh for %s"), *T.Id),
                TourMenu::LocalizedTrackCountry(T) == T.CountryTag);
            TestFalse(*FString::Printf(TEXT("ZH tab short name non-empty for %s"), *T.Id),
                TourMenu::LocalizedTrackTabName(T).IsEmpty());
        }
        TourLoc::SetLanguage(ETourLanguage::English);
        if (MonzaTrack)
        {
            TestEqual(TEXT("EN Monza tab short name is Monza GP"),
                TourMenu::LocalizedTrackTabName(*MonzaTrack), FString(TEXT("Monza GP")));
        }
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
    }

    // 2. Language parsing & INI round-trip for en and zh-CN + CLI override.
    {
        ETourLanguage Parsed = ETourLanguage::English;
        TestTrue(TEXT("Parse zh-CN"), TourLoc::TryParseLanguage(TEXT("zh-CN"), Parsed) && Parsed == ETourLanguage::SimplifiedChinese);
        TestTrue(TEXT("Parse zh-Hans"), TourLoc::TryParseLanguage(TEXT("zh-Hans"), Parsed) && Parsed == ETourLanguage::SimplifiedChinese);
        TestTrue(TEXT("Parse en"), TourLoc::TryParseLanguage(TEXT("en"), Parsed) && Parsed == ETourLanguage::English);
        TestFalse(TEXT("Reject unknown language"), TourLoc::TryParseLanguage(TEXT("klingon"), Parsed));
        TestEqual(TEXT("LanguageKey en"), FString(TourLoc::LanguageKey(ETourLanguage::English)), FString(TEXT("en")));
        TestEqual(TEXT("LanguageKey zh-CN"), FString(TourLoc::LanguageKey(ETourLanguage::SimplifiedChinese)), FString(TEXT("zh-CN")));

        using namespace TourSettings;
        const FString Dir = FPaths::ProjectSavedDir() / TEXT("Settings/LocTests");
        IFileManager::Get().MakeDirectory(*Dir, true);
        const FString IniPath = Dir / TEXT("LangRoundTrip.ini");
        IFileManager::Get().Delete(*IniPath, false, true, true);

        FTourSettings ZhSettings;
        ResetToDefaults(ZhSettings);
        ZhSettings.Language = ETourLanguage::SimplifiedChinese;
        FString Err;
        TestTrue(TEXT("Save zh-CN to INI"), SaveToFile(ZhSettings, IniPath, &Err));

        FString IniContent;
        TestTrue(TEXT("Read saved INI"), FFileHelper::LoadFileToString(IniContent, *IniPath));
        TestTrue(TEXT("INI contains [Interface] Language=zh-CN"),
            IniContent.Contains(TEXT("[Interface]")) && IniContent.Contains(TEXT("Language=zh-CN")));

        FTourSettings Loaded;
        ResetToDefaults(Loaded);
        TestTrue(TEXT("Load zh-CN from INI"), LoadFromFile(Loaded, IniPath, &Err));
        TestEqual(TEXT("Loaded language is SimplifiedChinese"), Loaded.Language, ETourLanguage::SimplifiedChinese);

        // Save back English and verify round-trip.
        Loaded.Language = ETourLanguage::English;
        TestTrue(TEXT("Save en to INI"), SaveToFile(Loaded, IniPath, &Err));
        TestTrue(TEXT("Read saved en INI"), FFileHelper::LoadFileToString(IniContent, *IniPath));
        TestTrue(TEXT("INI contains Language=en"), IniContent.Contains(TEXT("Language=en")));
        FTourSettings LoadedEn;
        LoadedEn.Language = ETourLanguage::SimplifiedChinese;
        TestTrue(TEXT("Load en from INI"), LoadFromFile(LoadedEn, IniPath, &Err));
        TestEqual(TEXT("Loaded language is English"), LoadedEn.Language, ETourLanguage::English);

        // CLI override -TourLang=zh-CN wins over saved en.
        const FCliOverrides CliZh = ParseCommandLine(TEXT("-TourLang=zh-CN"));
        TestTrue(TEXT("CLI parses -TourLang=zh-CN"), CliZh.Language.IsSet() && CliZh.Language.GetValue() == ETourLanguage::SimplifiedChinese);
        FTourSettings Defaults;
        ResetToDefaults(Defaults);
        const FTourSettings ResolvedZh = Resolve(Defaults, LoadedEn, CliZh);
        TestEqual(TEXT("CLI -TourLang=zh-CN overrides saved English"), ResolvedZh.Language, ETourLanguage::SimplifiedChinese);

        IFileManager::Get().Delete(*IniPath, false, true, true);
    }

    // 3. Live hot-switch & "Do NOT over-translate" motorsport glossary check.
    {
        using namespace TourSettings;
        FTourSettings S;
        ResetToDefaults(S);

        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("EN Category 0"), FString(CategoryName(ECategory::PhysicsBrakes)), FString(TEXT("ASSISTS & PHYSICS")));
        TestEqual(TEXT("EN Category 5 Bindings"), FString(CategoryName(ECategory::Bindings)), FString(TEXT("BINDINGS")));
        TestEqual(TEXT("EN MapView Orbit"), TourMenu::MapViewShortLabel(TourMenu::EMapView::Orbit), FString(TEXT("AERIAL")));
        TestEqual(TEXT("EN ManualShift AUTO"), ValueText(S, ESettingId::ManualShiftMode), FString(TEXT("AUTO")));
        TestEqual(TEXT("EN Language row label includes bilingual hint"),
            FString(OptionLabel(ESettingId::Language)), FString(TEXT("Language / \u8BED\u8A00")));

        // Hot-switch to Simplified Chinese and verify all labels update live without restart.
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestNotEqual(TEXT("ZH Category 0 differs from EN"), FString(CategoryName(ECategory::PhysicsBrakes)), FString(TEXT("ASSISTS & PHYSICS")));
        TestTrue(TEXT("ZH Display tab preserves DLSS acronym"),
            FString(CategoryName(ECategory::CameraDisplay)).Contains(TEXT("DLSS")));
        TestTrue(TEXT("ZH ABS label preserves ABS acronym"),
            FString(OptionLabel(ESettingId::AbsMode)) == TEXT("ABS"));
        TestTrue(TEXT("ZH TC label preserves TC acronym"),
            FString(OptionLabel(ESettingId::TcLevel)).Contains(TEXT("TC")));
        TestTrue(TEXT("ZH ESP label preserves ESP acronym"),
            FString(OptionLabel(ESettingId::EscLevel)).Contains(TEXT("ESP")));
        TestTrue(TEXT("ZH Gearbox label is 变速箱"),
            MatchesUtf16Codepoints(OptionLabel(ESettingId::ManualShiftMode), {0x53D8, 0x901F, 0x7BB1}));
        TestTrue(TEXT("ZH Countersteer Assist label is 反打辅助"),
            MatchesUtf16Codepoints(OptionLabel(ESettingId::CountersteerAssist), {0x53CD, 0x6253, 0x8F85, 0x52A9}));
        TestTrue(TEXT("ZH Braking Aid label is 刹车辅助 and HUD Cue preserves HUD"),
            MatchesUtf16Codepoints(OptionLabel(ESettingId::BrakingAid), {0x5239, 0x8F66, 0x8F85, 0x52A9}) &&
            ValueText(S, ESettingId::BrakingAid).Contains(TEXT("HUD")));
        TestTrue(TEXT("ZH FFB label preserves FFB acronym"),
            FString(OptionLabel(ESettingId::FfbGain)).Contains(TEXT("FFB")));
        TestTrue(TEXT("ZH Upscaler value preserves TSR acronym"),
            ValueText(S, ESettingId::Upscaler).Contains(TEXT("TSR")));
        TestTrue(TEXT("ZH CleanValue strips (默认) suffix cleanly"),
            !TourUI::CleanValue(ValueText(S, ESettingId::AiDifficulty)).Contains(TEXT("\u9ED8\u8BA4")));
        TestTrue(TEXT("ZH Language row label stays bilingual"),
            FString(OptionLabel(ESettingId::Language)).Contains(TEXT("Language")));

        // Vehicle hero names stay authentic (never over-translated).
        for (const TourMenu::FVehicleEntry& V : TourMenu::Vehicles())
        {
            if (V.Id == TEXT("su7-ultra"))
            {
                TestEqual(TEXT("SU7 HeroTitle preserved"), V.HeroTitle, FString(TEXT("SU7 Ultra")));
                TestTrue(TEXT("SU7 ZH drivetrain preserves AWD"), TourMenu::LocalizedVehicleDrivetrain(V).Contains(TEXT("AWD")));
            }
            if (V.Id == TEXT("porsche-992-gt3-r"))
            {
                TestEqual(TEXT("911 GT3 R HeroTitle preserved"), V.HeroTitle, FString(TEXT("911 GT3 R")));
                TestTrue(TEXT("911 GT3 R ZH drivetrain preserves Flat-6 RWD"),
                    TourMenu::LocalizedVehicleDrivetrain(V).Contains(TEXT("Flat-6")) &&
                    TourMenu::LocalizedVehicleDrivetrain(V).Contains(TEXT("RWD")));
            }
        }

        // Hot-switch back to English restores every label cleanly.
        TourLoc::SetLanguage(ETourLanguage::English);
        TestEqual(TEXT("Restored EN Category 0"), FString(CategoryName(ECategory::PhysicsBrakes)), FString(TEXT("ASSISTS & PHYSICS")));
        TestEqual(TEXT("Restored EN MapView Orbit"), TourMenu::MapViewShortLabel(TourMenu::EMapView::Orbit), FString(TEXT("AERIAL")));
    }

    // 4. CJK composite font resolution (Slate + Canvas).
    {
        FString RegPath, BoldPath;
        TestTrue(TEXT("CJK font files resolve on host"), TourLoc::ResolveCjkFontFiles(RegPath, BoldPath));
        TestTrue(TEXT("Resolved regular CJK font exists and is non-empty"),
            !RegPath.IsEmpty() && IFileManager::Get().FileExists(*RegPath) && IFileManager::Get().FileSize(*RegPath) > 0);
        TestTrue(TEXT("Resolved bold CJK font exists and is non-empty"),
            !BoldPath.IsEmpty() && IFileManager::Get().FileExists(*BoldPath) && IFileManager::Get().FileSize(*BoldPath) > 0);

        const TSharedRef<const FCompositeFont> Composite = TourLoc::GetCompositeFont();
        TestTrue(TEXT("Composite font preserves Roboto default typeface"), Composite->DefaultTypeface.Fonts.Num() >= 4);
        TestTrue(TEXT("Composite font registers CJK SubTypeface"), Composite->SubTypefaces.Num() >= 1);
        TestTrue(TEXT("Composite font registers CJK FallbackTypeface"), Composite->FallbackTypeface.Typeface.Fonts.Num() >= 1);
        if (Composite->SubTypefaces.Num() >= 1)
        {
            bool bCoversSimplifiedHan = false;
            for (const FInt32Range& R : Composite->SubTypefaces[0].CharacterRanges)
            {
                if (R.Contains(0x7B80) && R.Contains(0x4E2D) && R.Contains(0x6587))
                {
                    bCoversSimplifiedHan = true;
                    break;
                }
            }
            TestTrue(TEXT("CJK SubTypeface covers Simplified Chinese Han ideographs (简体中文)"), bCoversSimplifiedHan);
        }

        const FSlateFontInfo SlateBold = TourLoc::MakeSlateFont(16.f, true);
        TestTrue(TEXT("MakeSlateFont binds our shared composite font"),
            SlateBold.CompositeFont == Composite && SlateBold.TypefaceFontName == FName(TEXT("Bold")));

        UFont* CanvasFont = TourLoc::GetCanvasFont();
        TestNotNull(TEXT("GetCanvasFont builds a valid runtime UFont for Canvas HUD"), CanvasFont);
        if (CanvasFont)
        {
            TestEqual(TEXT("Canvas UFont uses Runtime font cache"), CanvasFont->FontCacheType, EFontCacheType::Runtime);
            TestTrue(TEXT("Canvas UFont embeds CJK SubTypeface"), CanvasFont->GetInternalCompositeFont().SubTypefaces.Num() >= 1);
        }
    }

    return true;
}

#endif
