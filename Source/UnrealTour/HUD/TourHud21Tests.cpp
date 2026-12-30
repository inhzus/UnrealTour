#if WITH_DEV_AUTOMATION_TESTS

#include "TourDisplayInternal.h"
#include "TourDisplayPhysicsDebug.h"
#include "TourDisplayRadar.h"
#include "../TourRaceSession.h"
#include "../TourSettings.h"
#include "../Menu/TourInputBindingsData.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace TourHud21TestDetail
{
    bool ContainsCjk(const FString& Text)
    {
        for (TCHAR Ch : Text)
        {
            const uint32 Cp = static_cast<uint32>(Ch);
            if ((Cp >= 0x4E00u && Cp <= 0x9FFFu) || (Cp >= 0x3400u && Cp <= 0x4DBFu)
                || (Cp >= 0x3000u && Cp <= 0x303Fu) || (Cp >= 0xFF00u && Cp <= 0xFFEFu))
            {
                return true;
            }
        }
        return false;
    }

    bool RectsOverlap(const FTourHudRect& A, const FTourHudRect& B)
    {
        return A.bVisible && B.bVisible
            && A.X < B.X + B.W - 0.05f && A.X + A.W > B.X + 0.05f
            && A.Y < B.Y + B.H - 0.05f && A.Y + A.H > B.Y + 0.05f;
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud21Wave21ATest, "UnrealTour.Display.Hud21Wave21A",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud21Wave21ATest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud21TestDetail::ContainsCjk;
    using TourHud21TestDetail::RectsOverlap;

    struct FScopedRestore
    {
        ETourLanguage SavedLang;
        EStandingsGapMode SavedGapMode;
        bool SavedBroadcast;
        FScopedRestore()
            : SavedLang(TourLoc::GetLanguage())
            , SavedGapMode(GetStandingsGapMode())
            , SavedBroadcast(IsSpectateBroadcastHudEnabled())
        {
        }
        ~FScopedRestore()
        {
            TourLoc::SetLanguage(SavedLang);
            SetStandingsGapMode(SavedGapMode);
            SetSpectateBroadcastHudEnabled(SavedBroadcast);
        }
    } Guard;

    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

    // =========================================================================
    // 1. Track A (G1): BuildGridSlots-backed 8-car Spectate & Race racing number
    //    accuracy + StripLeadingRacingNumber (zero off-by-one, zero duplicate #NN)
    // =========================================================================
    {
        TestEqual(TEXT("Strip #99 D. Vance"), StripLeadingRacingNumber(TEXT("#99 D. Vance")), FString(TEXT("D. Vance")));
        TestEqual(TEXT("Strip #07 X. Zhao"), StripLeadingRacingNumber(TEXT("#07 X. Zhao")), FString(TEXT("X. Zhao")));
        TestEqual(TEXT("Strip plain name unchanged"), StripLeadingRacingNumber(TEXT("Marco Rossi")), FString(TEXT("Marco Rossi")));

        TourMenu::FMenuState SpecMenu;
        TourMenu::SetRaceMode(SpecMenu, TourMenu::ERaceMode::Spectate);
        TourMenu::SetAICount(SpecMenu, 8);
        const TArray<TourRace::FGridSlotSpec> SpecSlots = TourRace::BuildGrid(SpecMenu);
        TestEqual(TEXT("Spectate BuildGridSlots builds 8 cars"), SpecSlots.Num(), 8);

        TSet<int32> SeenNumbers;
        TArray<TourRace::FCarStanding> SpecRows;
        SpecRows.SetNum(SpecSlots.Num());

        for (int32 I = 0; I < SpecSlots.Num(); ++I)
        {
            const TourRace::FDriverIdentity& Id = SpecSlots[I].Identity;
            const int32 ExpectedNum = TourRace::AiSlotRacingNumber(I);
            const int32 ResolvedNum = ResolveHudCarRacingNumber(Id, Id.CarIndex);
            TestEqual(*FString::Printf(TEXT("Spectate slot %d exact racing number #%d"), I, ExpectedNum), ResolvedNum, ExpectedNum);
            TestFalse(*FString::Printf(TEXT("Spectate slot %d racing number unique"), I), SeenNumbers.Contains(ResolvedNum));
            SeenNumbers.Add(ResolvedNum);

            FBroadcastLowerThirdInput LTIn;
            LTIn.Rank = I + 1;
            LTIn.TotalCars = SpecSlots.Num();
            LTIn.RacingNumber = ResolvedNum;
            LTIn.DriverNameEn = Id.DisplayName;
            LTIn.Archetype = Id.Archetype;
            LTIn.bIsAiDriver = true;
            LTIn.VehicleId = ETourVehicleId::HuracanGt3;
            LTIn.TireCompound = ETourTireCompound::Wet;
            LTIn.CameraTag = FormatSpectateChaseCameraTag(FTourChaseCamera::EView::Hood);

            const FBroadcastLowerThirdView LTV = EvaluateBroadcastLowerThirdView(
                LTIn, true, true, false, false, false, false, false);
            TestEqual(*FString::Printf(TEXT("Lower-Third slot %d pill #%d"), I, ExpectedNum),
                LTV.NumberText, FString::Printf(TEXT("#%d"), ExpectedNum));
            TestFalse(*FString::Printf(TEXT("Lower-Third slot %d DriverNameText has no duplicate # prefix (%s)"), I, *LTV.DriverNameText),
                LTV.DriverNameText.Contains(TEXT("#")));
            TestTrue(*FString::Printf(TEXT("Lower-Third slot %d DriverNameText non-empty"), I), !LTV.DriverNameText.IsEmpty());
            TestFalse(*FString::Printf(TEXT("Lower-Third slot %d 0 CJK under zh-CN"), I),
                ContainsCjk(LTV.DriverNameText) || ContainsCjk(LTV.ArchetypeTag) || ContainsCjk(LTV.CameraBadgeText) || ContainsCjk(LTV.CompoundText));

            auto& R = SpecRows[I];
            R.CarIndex = Id.CarIndex;
            R.Rank = I + 1;
            R.GapToLeaderS = double(I) * 0.30;
            R.VehicleId = ETourVehicleId::HuracanGt3;
            R.Identity = Id;
        }

        // Verify Battle Bar uses exact non-off-by-one numbers for P3 (#44) vs P4 (#99 D. Vance).
        const FBroadcastBattleView Battle34 = EvaluateBroadcastBattleView(SpecRows, SpecSlots[3].Identity.CarIndex, false, true);
        TestTrue(TEXT("Battle bar visible for P3 vs P4"), Battle34.bVisible);
        TestEqual(TEXT("Battle defender P3 has #44"), Battle34.DefenderNumText, FString::Printf(TEXT("#%d"), TourRace::AiSlotRacingNumber(2)));
        TestEqual(TEXT("Battle attacker P4 (#99 D. Vance) has #99"), Battle34.AttackerNumText, FString::Printf(TEXT("#%d"), TourRace::AiSlotRacingNumber(3)));

        // Also check Qualifying 1-AI edge case (GridSlot=1, Preset 0 = #27 H. Sato).
        TourMenu::FMenuState QualiMenu;
        TourMenu::SetRaceMode(QualiMenu, TourMenu::ERaceMode::Qualifying);
        TourMenu::SetAICount(QualiMenu, 1);
        const TArray<TourRace::FGridSlotSpec> QualiSlots = TourRace::BuildGrid(QualiMenu);
        if (QualiSlots.Num() >= 2)
        {
            TestEqual(TEXT("Qualifying 1-AI resolves #27 from DisplayName despite GridSlot=1"),
                ResolveHudCarRacingNumber(QualiSlots[1].Identity, QualiSlots[1].Identity.CarIndex),
                TourRace::AiSlotRacingNumber(0));
        }
    }

    // =========================================================================
    // 2. Track A (G2): Real CameraTag mapping & WET compound check
    // =========================================================================
    {
        TestEqual(TEXT("Close chase tag"), FString(FormatSpectateChaseCameraTag(FTourChaseCamera::EView::Close)), FString(TEXT("CLOSE")));
        TestEqual(TEXT("Far chase tag"),   FString(FormatSpectateChaseCameraTag(FTourChaseCamera::EView::Far)),   FString(TEXT("FAR")));
        TestEqual(TEXT("Hood cam tag"),    FString(FormatSpectateChaseCameraTag(FTourChaseCamera::EView::Hood)),  FString(TEXT("HOOD")));

        FBroadcastLowerThirdInput HoodIn;
        HoodIn.bTvCameraActive = false;
        HoodIn.CameraTag = FormatSpectateChaseCameraTag(FTourChaseCamera::EView::Hood);
        HoodIn.TireCompound = ETourTireCompound::Wet;
        const FBroadcastLowerThirdView HoodV = EvaluateBroadcastLowerThirdView(
            HoodIn, true, true, false, false, false, false, false);
        TestEqual(TEXT("Non-TV Hood camera renders HOOD badge"), HoodV.CameraBadgeText, FString(TEXT("HOOD")));
        TestTrue(TEXT("Wet compound sets bIsWetCompound and WET label"), HoodV.bIsWetCompound && HoodV.CompoundText == TEXT("WET"));
    }

    // =========================================================================
    // 3. Track A (G3 & G4): PhysicsDebugCompact >= 16 px clear above MFD &
    //    Edge-to-Edge Modal Scrim on 21:9 with HudSafeZoneMarginPct = 20%
    // =========================================================================
    {
        const float CompactBottomY = TourPhysicsDebug::CompactDesignY + TourPhysicsDebug::CompactDesignH;
        TestTrue(TEXT("PhysicsDebug Compact bottom <= MFD top - 16 px"),
            CompactBottomY <= MfdHud::PanelDesignY - 16.f + 0.01f);

        struct FVpCase { const TCHAR* Name; float W, H, SafePct; };
        const FVpCase VpCases[] = {
            {TEXT("1080p_0pct"),    1920.f, 1080.f, 0.00f},
            {TEXT("4K_0pct"),       3840.f, 2160.f, 0.00f},
            {TEXT("2560x1080_0"),   2560.f, 1080.f, 0.00f},
            {TEXT("2560x1080_20"),  2560.f, 1080.f, 0.20f},
            {TEXT("3440x1440_20"),  3440.f, 1440.f, 0.20f},
            {TEXT("1920x1200_0"),   1920.f, 1200.f, 0.00f},
        };
        for (const FVpCase& VC : VpCases)
        {
            const FHudViewportLayout L = ResolveHudViewportLayout(VC.W, VC.H, VC.SafePct);
            const FTourHudRect CompactPx = ResolveAnchoredRectPixels(L, EHudAnchor::TopRight,
                {TourPhysicsDebug::CompactDesignX, TourPhysicsDebug::CompactDesignY,
                 TourPhysicsDebug::CompactDesignW, TourPhysicsDebug::CompactDesignH, true});
            const FTourHudRect MfdPx = ResolveAnchoredRectPixels(L, EHudAnchor::BottomRight,
                {MfdHud::PanelDesignX, MfdHud::PanelDesignY, MfdHud::PanelDesignW, MfdHud::PanelDesignH, true});
            const FTourHudRect WindPx = ResolveAnchoredRectPixels(L, EHudAnchor::TopRight,
                {MinimapWindHud::FooterDesignX, MinimapWindHud::FooterDesignY,
                 MinimapWindHud::FooterDesignW, MinimapWindHud::FooterDesignH, true});
            TestFalse(*FString::Printf(TEXT("%s PhysicsDebugCompact vs MFD zero overlap"), VC.Name),
                RectsOverlap(CompactPx, MfdPx));
            TestFalse(*FString::Printf(TEXT("%s PhysicsDebugCompact vs WindFooter zero overlap"), VC.Name),
                RectsOverlap(CompactPx, WindPx));

            // G4: Full-viewport modal scrim starts at X=0, Y=0 and spans full DesignW x DesignH regardless of SafeMarginDesignX.
            const FTourHudRect Scrim = ComputeModalScrimRectDesign(L);
            TestTrue(*FString::Printf(TEXT("%s Modal scrim starts at (0,0) and covers full DesignW x DesignH"), VC.Name),
                Scrim.bVisible
                && FMath::IsNearlyZero(Scrim.X, 0.01f)
                && FMath::IsNearlyZero(Scrim.Y, 0.01f)
                && Scrim.W >= L.DesignW - 0.01f
                && Scrim.H >= L.DesignH - 0.01f);
        }
    }

    // =========================================================================
    // 4. Track B2: Dual-Delta Label, Dry TRK Temp Restoration, Minimap Yellow Flag
    // =========================================================================
    {
        for (int32 S = 1; S <= 3; ++S)
        {
            const FString Lbl = FormatTimingSectorDeltaLabel(S);
            TestEqual(*FString::Printf(TEXT("Sector %d delta label"), S), Lbl, FString::Printf(TEXT("S%d DELTA"), S));
            TestFalse(*FString::Printf(TEXT("Sector %d delta label 0 CJK under zh-CN"), S), ContainsCjk(Lbl));
        }

        // B2.2: Steady dry restores TRK XX°C while damp/wet/soaked/forecast stay unchanged.
        FTourWeatherRuntimeTelemetry DryWx;
        DryWx.bValid = true;
        DryWx.CurrentState = ETourResolvedWeatherState::Clear;
        DryWx.TrackWetness = 0.0f;
        DryWx.TrackTempC = 34.6f;
        const FMinimapWindView DryV = EvaluateMinimapWindView(TourTrackRegistry::ETourCircuitId::SilverstoneGP, DryWx);
        TestEqual(TEXT("Steady dry restores TRK 35C"), DryV.SurfaceText, FString(TEXT("TRK 35\u00B0C")));
        TestFalse(TEXT("TRK 35C has 0 CJK under zh-CN"), ContainsCjk(DryV.SurfaceText));

        FTourWeatherRuntimeTelemetry WetWx = DryWx;
        WetWx.CurrentState = ETourResolvedWeatherState::HeavyRain;
        WetWx.TrackWetness = 0.92f;
        WetWx.WaterDepthMm = 2.6f;
        const FMinimapWindView WetV = EvaluateMinimapWindView(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, WetWx);
        TestEqual(TEXT("Soaked rain keeps SOAK 2.6MM"), WetV.SurfaceText, FString(TEXT("SOAK 2.6MM")));

        // B2.3: Minimap FIA Yellow sector highlight contract.
        TourCircuitSignals::FLiveCircuitSignalSnapshot Sig;
        Sig.bValid = true;
        Sig.SectorFlags[0] = TourCircuitSignals::EFiaFlagState::Green;
        Sig.SectorFlags[1] = TourCircuitSignals::EFiaFlagState::DoubleYellow;
        Sig.SectorFlags[2] = TourCircuitSignals::EFiaFlagState::Yellow;
        Sig.BlinkPhase01 = 0.80f;
        const FMinimapSectorVisuals MV = EvaluateMinimapSectorVisuals(&Sig);
        TestFalse(TEXT("S1 green not yellow on minimap"), MV.bSectorYellow[0]);
        TestTrue(TEXT("S2 double yellow highlighted on minimap"), MV.bSectorYellow[1] && MV.bSectorDoubleYellow[1]);
        TestTrue(TEXT("S3 single yellow highlighted on minimap"), MV.bSectorYellow[2] && !MV.bSectorDoubleYellow[2]);
        TestTrue(TEXT("Yellow pulse alpha preserved"), FMath::IsNearlyEqual(MV.YellowPulseAlpha, 0.80f, 1.e-3f));

        Sig.bStartHoldActive = true;
        const FMinimapSectorVisuals HoldMV = EvaluateMinimapSectorVisuals(&Sig);
        TestFalse(TEXT("StartHold suppresses minimap yellow highlight"), HoldMV.bSectorYellow[1]);
    }

    // =========================================================================
    // 5. Track C: Persistence, Spectate Gamepad Bindings & Source Hygiene
    // =========================================================================
    {
        // C2: UserSettings.ini round-trip persistence for bSpectateBroadcastHud & StandingsGapMode.
        const FString TempIni = FPaths::ProjectSavedDir() / TEXT("Tests") / TEXT("Hud21SettingsRoundTrip.ini");
        TourSettings::FTourSettings Saved;
        TourSettings::ResetToDefaults(Saved);
        TestTrue(TEXT("Default bSpectateBroadcastHud is true"), Saved.bSpectateBroadcastHud);
        TestEqual(TEXT("Default StandingsGapMode is 0 (GAP)"), int32(Saved.StandingsGapMode), 0);

        Saved.bSpectateBroadcastHud = false;
        Saved.StandingsGapMode = 1;
        FString Err;
        TestTrue(TEXT("SaveToFile succeeds"), TourSettings::SaveToFile(Saved, TempIni, &Err));

        TourSettings::FTourSettings Loaded;
        TourSettings::ResetToDefaults(Loaded);
        TestTrue(TEXT("LoadFromFile succeeds"), TourSettings::LoadFromFile(Loaded, TempIni, &Err));
        TestFalse(TEXT("Loaded bSpectateBroadcastHud == false"), Loaded.bSpectateBroadcastHud);
        TestEqual(TEXT("Loaded StandingsGapMode == 1 (INT)"), int32(Loaded.StandingsGapMode), 1);
        IFileManager::Get().Delete(*TempIni, false, true, true);

        // C1: Spectate Gamepad bindings & updated ProximityRadar description.
        bool bHasPadYBroadcast = false;
        bool bHasPadL3GapInt = false;
        for (const auto& E : TourBindings::GetAllBindings())
        {
            const FString En(E.ActionEn);
            if (En.Contains(TEXT("Broadcast HUD Mode")) && E.PadToken && FString(E.PadToken) == TEXT("Y"))
                bHasPadYBroadcast = true;
            if (En.Contains(TEXT("Standings GAP / INT")) && E.PadToken && FString(E.PadToken) == TEXT("L3"))
                bHasPadL3GapInt = true;
        }
        TestTrue(TEXT("Bindings maps Broadcast HUD Mode to Gamepad Y"), bHasPadYBroadcast);
        TestTrue(TEXT("Bindings maps Standings GAP / INT to Gamepad L3"), bHasPadL3GapInt);

        const FString RadarDescEn(TourSettings::FindOption(TourSettings::ESettingId::ProximityRadar)->Description);
        TestFalse(TEXT("ProximityRadar description no longer claims circular radar"),
            RadarDescEn.ToLower().Contains(TEXT("circular")));

        // C3: Source hygiene verification (dead DrawWeatherStrip purged, uncached MakeSlateFont purged, zero-copy Minimap Path).
        FString PanelH, InstCpp, MinimapCpp;
        TestTrue(TEXT("Read TourHudPanel.h"),
            FFileHelper::LoadFileToString(PanelH, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourHudPanel.h"))));
        TestTrue(TEXT("Read TourDisplayInstruments.cpp"),
            FFileHelper::LoadFileToString(InstCpp, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourDisplayInstruments.cpp"))));
        TestTrue(TEXT("Read TourDisplayMinimap.cpp"),
            FFileHelper::LoadFileToString(MinimapCpp, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourDisplayMinimap.cpp"))));
        TestFalse(TEXT("TourHudPanel.h removed dead DrawWeatherStrip"), PanelH.Contains(TEXT("DrawWeatherStrip")));
        TestFalse(TEXT("TourDisplayInstruments.cpp removed dead DrawWeatherStrip"), InstCpp.Contains(TEXT("DrawWeatherStrip")));
        TestFalse(TEXT("TourDisplayInstruments.cpp purged uncached MakeSlateFont"), InstCpp.Contains(TEXT("TourLoc::MakeSlateFont")));
        TestFalse(TEXT("TourDisplayMinimap.cpp purged per-frame TArray<V>(Cached.SlateLoop) copy"),
            MinimapCpp.Contains(TEXT("TArray<V>(Cached.SlateLoop)")));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud21TrackB1Test, "UnrealTour.Display.Hud21TrackB1",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud21TrackB1Test::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud21TestDetail::ContainsCjk;
    using TourHud21TestDetail::RectsOverlap;

    struct FScopedRestore
    {
        ETourLanguage SavedLang;
        bool SavedBroadcast;
        FScopedRestore()
            : SavedLang(TourLoc::GetLanguage())
            , SavedBroadcast(IsSpectateBroadcastHudEnabled())
        {
        }
        ~FScopedRestore()
        {
            TourLoc::SetLanguage(SavedLang);
            SetSpectateBroadcastHudEnabled(SavedBroadcast);
        }
    } Guard;

    // Enforce strict 0 CJK under zh-CN throughout Track B1 verification.
    TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

    // =========================================================================
    // 1. Variant B Geometry & Dead-Center Speed (0 px center error 0..399 km/h)
    //    + Fixed Upper Rails (0 px jump across Driving & all Spectate cameras)
    // =========================================================================
    {
        TestTrue(TEXT("Lower-Third Variant B exact 792x92 at (564, 964)"),
            FMath::IsNearlyEqual(BroadcastHud::LowerThirdDesignX, 564.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::LowerThirdDesignY, 964.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::LowerThirdDesignW, 792.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::LowerThirdDesignH, 92.f, 0.01f));
        TestTrue(TEXT("Rev bar exact 216x10 at (852, 974)"),
            FMath::IsNearlyEqual(BroadcastHud::RevBarDesignX, 852.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::RevBarDesignY, 974.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::RevBarDesignW, 216.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::RevBarDesignH, 10.f, 0.01f));
        TestTrue(TEXT("Battle Bar exact 704x44 at (608, 908), 12 px above Lower-Third"),
            FMath::IsNearlyEqual(BroadcastHud::BattleBarDesignX, 608.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::BattleBarDesignY, 908.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::BattleBarDesignW, 704.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::BattleBarDesignH, 44.f, 0.01f)
            && FMath::IsNearlyEqual(BroadcastHud::LowerThirdDesignY - (BroadcastHud::BattleBarDesignY + BroadcastHud::BattleBarDesignH), 12.f, 0.01f));

        // Verify dead-center speed anchor X=960 @ 1920 and X=1280 @ 2560 across 0..399 km/h.
        const FHudViewportLayout L1080 = ResolveHudViewportLayout(1920.f, 1080.f, 0.00f);
        const FHudViewportLayout L2560 = ResolveHudViewportLayout(2560.f, 1080.f, 0.20f);
        const FTourHudRect LT1080 = ResolveAnchoredRectDesign(L1080, EHudAnchor::BottomCenter,
            {BroadcastHud::LowerThirdDesignX, BroadcastHud::LowerThirdDesignY,
             BroadcastHud::LowerThirdDesignW, BroadcastHud::LowerThirdDesignH, true});
        const FTourHudRect LT2560 = ResolveAnchoredRectDesign(L2560, EHudAnchor::BottomCenter,
            {BroadcastHud::LowerThirdDesignX, BroadcastHud::LowerThirdDesignY,
             BroadcastHud::LowerThirdDesignW, BroadcastHud::LowerThirdDesignH, true});
        TestTrue(TEXT("Lower-Third @ 1920 placed at X=564, center=960"),
            FMath::IsNearlyEqual(LT1080.X, 564.f, 0.01f) && FMath::IsNearlyEqual(LT1080.X + LT1080.W * 0.5f, 960.f, 0.01f));
        TestTrue(TEXT("Lower-Third @ 2560 placed at X=884, center=1280"),
            FMath::IsNearlyEqual(LT2560.X, 884.f, 0.01f) && FMath::IsNearlyEqual(LT2560.X + LT2560.W * 0.5f, 1280.f, 0.01f));

        const int32 TestSpeeds[] = {0, 7, 42, 99, 100, 173, 299, 399};
        for (int32 Spd : TestSpeeds)
        {
            FBroadcastLowerThirdInput SpIn;
            SpIn.SpeedKph = double(Spd);
            SpIn.Rpm = 7420.0;
            SpIn.RedlineRpm = 8000.0;
            const FBroadcastLowerThirdView SpV = EvaluateBroadcastLowerThirdView(
                SpIn, true, true, false, false, false, false, false);
            TestEqual(*FString::Printf(TEXT("Speed %d formatted cleanly"), Spd), SpV.SpeedText, FString::FromInt(Spd));
            TestTrue(*FString::Printf(TEXT("Speed %d anchored at exact center X=960"), Spd),
                FMath::IsNearlyEqual(SpV.SpeedCenterDesignX, 960.f, 0.001f));
            const float Center2560 = SpV.SpeedCenterDesignX + float(ComputeAnchorOffsetDesign(L2560, EHudAnchor::BottomCenter).X);
            TestTrue(*FString::Printf(TEXT("Speed %d anchored at exact center X=1280 @ 2560"), Spd),
                FMath::IsNearlyEqual(Center2560, 1280.f, 0.001f));
            TestFalse(TEXT("Lower-Third has zero duplicate camera badge"), SpV.bHasCameraBadgeInLowerThird);
        }

        // Fixed Upper Rails (0 px jump): Top-Left Standings (268x389 @ Y=32) & Top-Right (360x364 @ Y=32).
        const FTourHudRect Order8 = ComputeOrderRect(true, true, 8, false, false, false);
        const FTourHudRect SpecFoot = ComputeLeftFooterRect(true, true, 8, true, false, false, false);
        const float TotalLeftHDesign = (Order8.H + SpecFoot.H) / DesignToSlate;
        TestTrue(TEXT("Top-Left Standings + Footer exact 268x389 at Y=32"),
            FMath::IsNearlyEqual(Order8.X / DesignToSlate, 32.f, 0.05f)
            && FMath::IsNearlyEqual(Order8.Y / DesignToSlate, 32.f, 0.05f)
            && FMath::IsNearlyEqual(Order8.W / DesignToSlate, 268.f, 0.05f)
            && FMath::IsNearlyEqual(TotalLeftHDesign, 389.f, 0.05f));
        TestTrue(TEXT("Top-Right Timing(136)+Minimap(200)+Weather(28) locked at Y=32/168/368"),
            FMath::IsNearlyEqual(TimingDesignY, 32.f, 0.01f)
            && FMath::IsNearlyEqual(MinimapDesignY, 168.f, 0.01f)
            && FMath::IsNearlyEqual(MinimapWindHud::FooterDesignY, 368.f, 0.01f)
            && FMath::IsNearlyEqual(MinimapWindHud::FooterDesignH, 28.f, 0.01f));
    }

    // =========================================================================
    // 2. Dynamic Tyre Utilization Height (Owner Override: live usage, NOT 1-Wear)
    // =========================================================================
    {
        // High wear (0.85 -> 15% life remaining) must NOT drive height; live grip/load usage drives height!
        FTourTelemetry Tel;
        Tel.bHasValidSample = true;
        Tel.SampleStaleS = 0.016;
        for (int32 I = 0; I < 4; ++I)
        {
            Tel.TireDisplay[I].bThermalValid = true;
            Tel.TireDisplay[I].bValid = true;
            Tel.TireDisplay[I].DisplayTempC = 92.0;
            Tel.TireDisplay[I].Wear = 0.85; // Low remaining life (15%)
        }
        Tel.TireDisplay[0].bDamaged = true;

        // Heavy straight-line braking: Fronts heavily loaded & near grip limit, Rears unloaded & low grip.
        for (int32 Step = 0; Step < 20; ++Step)
        {
            Tel.Tires[0].Update(0.016, 1.65, 0.95, 0.04); // FL heavy brake
            Tel.Tires[1].Update(0.016, 1.60, 0.92, 0.04); // FR heavy brake
            Tel.Tires[2].Update(0.016, 0.38, 0.55, 0.01); // RL unloaded
            Tel.Tires[3].Update(0.016, 0.40, 0.52, 0.01); // RR unloaded
        }
        FBroadcastLowerThirdInput BrakeIn;
        PopulateBroadcastTelemetryInput(BrakeIn, Tel, 0.90f, 0.0f, true);
        const FBroadcastLowerThirdView BrakeV = EvaluateBroadcastLowerThirdView(
            BrakeIn, true, true, false, false, false, false, false);

        TestTrue(TEXT("Braking FL usage high (> 0.85) despite 85% static wear"),
            BrakeV.Tyres[0].bUsageValid && BrakeV.Tyres[0].UsageFrac01 > 0.85f);
        TestTrue(TEXT("Braking RL usage much lower (< 0.40) than FL (> 0.85)"),
            BrakeV.Tyres[2].bUsageValid && BrakeV.Tyres[2].UsageFrac01 < 0.40f
            && (BrakeV.Tyres[0].UsageFrac01 - BrakeV.Tyres[2].UsageFrac01) > 0.45f);
        TestTrue(TEXT("FL damaged flag preserved on tyre block outline"), BrakeV.Tyres[0].bDamaged);
        TestTrue(TEXT("Tyre block positions match exact Variant B local X=740/768, Y=14/52"),
            FMath::IsNearlyEqual(BrakeV.Tyres[0].RectDesign.X, 564.f + 740.f, 0.01f)
            && FMath::IsNearlyEqual(BrakeV.Tyres[0].RectDesign.Y, 964.f + 14.f, 0.01f)
            && FMath::IsNearlyEqual(BrakeV.Tyres[1].RectDesign.X, 564.f + 768.f, 0.01f)
            && FMath::IsNearlyEqual(BrakeV.Tyres[2].RectDesign.Y, 964.f + 52.f, 0.01f)
            && FMath::IsNearlyEqual(BrakeV.Tyres[3].RectDesign.W, 14.f, 0.01f)
            && FMath::IsNearlyEqual(BrakeV.Tyres[3].RectDesign.H, 26.f, 0.01f));

        // Transition to coasting: usage drops dramatically to near-zero (< 0.08) proving huge dynamic range.
        for (int32 Step = 0; Step < 40; ++Step)
        {
            for (int32 W = 0; W < 4; ++W) Tel.Tires[W].Update(0.016, 1.0, 0.02, 0.0);
        }
        FBroadcastLowerThirdInput CoastIn;
        PopulateBroadcastTelemetryInput(CoastIn, Tel, 0.0f, 0.0f, true);
        const FBroadcastLowerThirdView CoastV = EvaluateBroadcastLowerThirdView(
            CoastIn, true, true, false, false, false, false, false);
        TestTrue(TEXT("Coast usage drops below 0.08 (dynamic range > 0.80)"),
            CoastV.Tyres[0].bUsageValid && CoastV.Tyres[0].UsageFrac01 < 0.08f);

        // Stale telemetry -> bUsageValid false (shows neutral dash, NOT a false full tyre) and G dot hidden.
        Tel.SampleStaleS = 0.50;
        FBroadcastLowerThirdInput StaleIn;
        PopulateBroadcastTelemetryInput(StaleIn, Tel, 0.0f, 0.0f, true);
        const FBroadcastLowerThirdView StaleV = EvaluateBroadcastLowerThirdView(
            StaleIn, true, true, false, false, false, false, false);
        TestFalse(TEXT("Stale tyre block does not claim valid usage"), StaleV.Tyres[0].bUsageValid);
        TestFalse(TEXT("Stale G-meter hides dot and shows dash"), StaleV.bShowGDot);
        TestEqual(TEXT("Stale G-meter scalar text"), StaleV.GScalarText, FString(TEXT("\u2014 G")));
    }

    // =========================================================================
    // 3. SU7 Ultra EV Branch (DCKW / Drive-Regen Bar / SOC%), Pedal Modulation & 2G Circle
    // =========================================================================
    {
        FTourTelemetry EvTel;
        EvTel.bHasValidSample = true;
        EvTel.SampleStaleS = 0.016;
        EvTel.SignedSpeedKph = 162.0;
        EvTel.DCKW = -146.0;
        EvTel.BatterySocPct = 76.0;
        EvTel.bHudAccelInit = true;
        EvTel.HudLatG = 1.80;
        EvTel.HudLongG = -1.60; // Combined Mag = sqrt(3.24 + 2.56) = 2.408 G (> 2G ring -> dot clamped!)
        EvTel.AbsModeIndex = 3;
        EvTel.MeanAbsScale = 0.62;
        EvTel.bAbsBarActive = true;

        FBroadcastLowerThirdInput EvIn;
        EvIn.VehicleId = ETourVehicleId::Su7Ultra;
        EvIn.DriverNameEn = TEXT("#07 X. Zhao");
        EvIn.RacingNumber = 7;
        EvIn.TireCompound = ETourTireCompound::Wet;
        PopulateBroadcastTelemetryInput(EvIn, EvTel, 0.85f, 0.0f, false);
        const FBroadcastLowerThirdView EvV = EvaluateBroadcastLowerThirdView(
            EvIn, true, true, false, false, false, false, false);

        TestTrue(TEXT("SU7 Ultra EV branch enabled"), EvV.bIsEv && EvV.bEvRegen);
        TestEqual(TEXT("SU7 EV flow label is REGEN"), EvV.EvFlowText, FString(TEXT("REGEN")));
        TestEqual(TEXT("SU7 EV signed regen DCKW"), EvV.EvKwText, FString(TEXT("\u2212146")));
        TestEqual(TEXT("SU7 EV SOC%"), EvV.EvSocText, FString(TEXT("76%")));
        TestTrue(TEXT("SU7 EV regen bar fraction negative"), EvV.EvBarSignedFrac < -0.20f);
        TestTrue(TEXT("ABS pedal modulation active with split & ABS tag"),
            EvV.PedalView.bAbsActive && EvV.PedalView.bShowAbsSplit && EvV.BrakeTagText == TEXT("ABS"));
        // Verify 2G dot clamping while scalar preserves unclamped magnitude (~2.41 G).
        const float DotDx = EvV.GDotDesignX - EvV.GCenterDesignX;
        const float DotDy = EvV.GDotDesignY - EvV.GCenterDesignY;
        const float DotDist = FMath::Sqrt(DotDx * DotDx + DotDy * DotDy);
        TestTrue(TEXT("2G friction circle dot clamped to outer 2G radius"),
            EvV.bShowGDot && FMath::IsNearlyEqual(DotDist, EvV.GOuterRadiusDesign, 0.15f));
        TestEqual(TEXT("Combined |G| scalar reports unclamped 2.41 G"), EvV.GScalarText, FString(TEXT("2.41 G")));
        TestFalse(TEXT("SU7 EV zh-CN 0 CJK"),
            ContainsCjk(EvV.DriverNameText) || ContainsCjk(EvV.EvFlowText)
            || ContainsCjk(EvV.EvKwText) || ContainsCjk(EvV.EvSocText) || ContainsCjk(EvV.DamageText));

        // GT3 downshift BLIP & positive EV DRIVE check.
        FTourTelemetry BlipTel;
        BlipTel.bHasValidSample = true;
        BlipTel.SampleStaleS = 0.016;
        BlipTel.Rpm = 7420.0;
        BlipTel.RedlineRpm = 8000.0;
        BlipTel.Gear = 4;
        BlipTel.ShiftBlipRatio = 0.42;
        FBroadcastLowerThirdInput BlipIn;
        PopulateBroadcastTelemetryInput(BlipIn, BlipTel, 0.35f, 0.0f, true);
        const FBroadcastLowerThirdView BlipV = EvaluateBroadcastLowerThirdView(
            BlipIn, true, true, false, false, false, false, false);
        TestTrue(TEXT("GT3 downshift auto-blip lights BLIP tag"),
            BlipV.PedalView.bShowShiftBlip && BlipV.ThrottleTagText == TEXT("BLIP"));
        TestEqual(TEXT("GT3 numeric RPM formatted with comma"), BlipV.RpmText, FString(TEXT("7,420")));
    }

    // =========================================================================
    // 4. Battle Bar Director Sync, Atomic Cut Swap & Stateful Hysteresis
    // =========================================================================
    {
        TArray<TourRace::FCarStanding> Rows;
        Rows.SetNum(4);
        auto SetupRow = [&](int32 Idx, int32 CarIdx, int32 Rank, double GapS, const TCHAR* Code, const TCHAR* Name)
        {
            Rows[Idx].CarIndex = CarIdx;
            Rows[Idx].Rank = Rank;
            Rows[Idx].GapToLeaderS = GapS;
            Rows[Idx].VehicleId = ETourVehicleId::MercedesAmgGt3Evo;
            Rows[Idx].Identity.CarIndex = CarIdx;
            Rows[Idx].Identity.Role = TourRace::ECarRole::AI;
            Rows[Idx].Identity.ShortCode = Code;
            Rows[Idx].Identity.DisplayName = Name;
            Rows[Idx].Identity.GridSlot = Idx;
        };
        SetupRow(0, 10, 1, 0.000, TEXT("SAT"), TEXT("#27 H. Sato"));
        SetupRow(1, 20, 2, 0.561, TEXT("WEB"), TEXT("#44 M. Weber"));
        SetupRow(2, 30, 3, 0.943, TEXT("CON"), TEXT("#83 L. Conti"));
        SetupRow(3, 40, 4, 2.633, TEXT("VAN"), TEXT("#99 D. Vance"));

        FBroadcastBattleHysteresisState State;

        // 4A. Director 2-car battle sync (Focus=P3 #83, DirectorRival=P2 #44 -> ordered P2 vs P3, BATTLE FOR P2).
        FBroadcastBattleSyncInput DirIn;
        DirIn.FocusCarIndex = 30;
        DirIn.bTvCameraActive = true;
        DirIn.bTvAutoBattle = true;
        DirIn.bDirectorTwoCarBattleActive = true;
        DirIn.DirectorBattleRivalCarIndex = 20;
        DirIn.TvCameraCutId = 1;
        DirIn.Dt = 0.05;
        const FBroadcastBattleView DirV1 = StepBroadcastBattleView(State, Rows, DirIn);
        TestTrue(TEXT("Director 2-car battle visible & synced"), DirV1.bVisible && DirV1.bDirectorSynced);
        TestEqual(TEXT("Director battle ordered by rank -> BATTLE FOR P2"), DirV1.HeaderText, FString(TEXT("BATTLE FOR P2")));
        TestEqual(TEXT("Defender is P2 WEB"), DirV1.DefenderCode, FString(TEXT("WEB")));
        TestEqual(TEXT("Attacker is P3 CON and focused"), DirV1.AttackerCode, FString(TEXT("CON")));
        TestTrue(TEXT("Attacker highlighted as focus"), DirV1.bAttackerIsFocus && !DirV1.bDefenderIsFocus);

        // Atomic swap on cut to a solo shot with stale pair (Focus=P4 #99, gap=1.69s > 1.25s, director battle OFF).
        DirIn.FocusCarIndex = 40;
        DirIn.bDirectorTwoCarBattleActive = false;
        DirIn.DirectorBattleRivalCarIndex = INDEX_NONE;
        DirIn.TvCameraCutId = 2;
        DirIn.Dt = 0.016;
        const FBroadcastBattleView SoloCut = StepBroadcastBattleView(State, Rows, DirIn);
        TestFalse(TEXT("Cut to solo shot immediately clears stale battle pair"), SoloCut.bVisible);

        // 4B. Gap-driven hysteresis: Enter <= 1.25 s, Hold >= 2.0 s even if gap spikes >= 1.55 s, Exit >= 1.55 s, 0.20 s fade.
        State.Reset();
        auto StepGap = [&](double GapS, double DtS) -> FBroadcastBattleView
        {
            Rows[3].GapToLeaderS = Rows[2].GapToLeaderS + GapS;
            FBroadcastBattleSyncInput In;
            In.FocusCarIndex = 40; // P4 chasing P3
            In.bTvCameraActive = false;
            In.bTvAutoBattle = false;
            In.Dt = DtS;
            return StepBroadcastBattleView(State, Rows, In);
        };

        // Start outside enter threshold (1.40 s) -> stays off.
        TestFalse(TEXT("Gap 1.40s (>1.25s) does not enter"), StepGap(1.40, 0.05).bVisible);

        // Cross below 1.25 s -> enters & fades in over 0.20 s.
        const FBroadcastBattleView Enter1 = StepGap(1.22, 0.05);
        TestTrue(TEXT("Gap 1.22s enters with smooth fade-in (0 < alpha < 1)"),
            Enter1.bVisible && Enter1.Opacity > 0.20f && Enter1.Opacity < 0.30f);
        FBroadcastBattleView FullIn;
        for (int32 K = 0; K < 4; ++K) FullIn = StepGap(1.22, 0.05);
        TestTrue(TEXT("After 0.20s fade-in Opacity reaches 1.0"),
            FullIn.bVisible && FMath::IsNearlyEqual(FullIn.Opacity, 1.0f, 0.01f));

        // Spike to 1.65 s BEFORE MinHold 2.0 s -> MUST STAY HELD!
        const FBroadcastBattleView HeldDuringSpike = StepGap(1.65, 0.20);
        TestTrue(TEXT("Gap 1.65s during MinHold (<2.0s) stays held at Opacity=1"),
            HeldDuringSpike.bVisible && FMath::IsNearlyEqual(HeldDuringSpike.Opacity, 1.0f, 0.01f));

        // Advance past 2.0 s while staying inside deadband [1.25, 1.55) -> MUST STAY HELD!
        for (int32 K = 0; K < 10; ++K) StepGap(1.45, 0.20); // +2.0s elapsed
        const FBroadcastBattleView HeldInDeadband = StepGap(1.50, 0.10);
        TestTrue(TEXT("Gap 1.50s (<1.55s exit) after MinHold stays held (deadband)"),
            HeldInDeadband.bVisible && FMath::IsNearlyEqual(HeldInDeadband.Opacity, 1.0f, 0.01f));

        // Cross >= 1.55 s after MinHold -> begins smooth 0.20 s fade-out!
        const FBroadcastBattleView FadeOut1 = StepGap(1.60, 0.10);
        TestTrue(TEXT("Gap 1.60s after MinHold fades out smoothly (Opacity ~0.5)"),
            FadeOut1.bVisible && FadeOut1.Opacity > 0.40f && FadeOut1.Opacity < 0.60f);
        const FBroadcastBattleView FadeOutDone = StepGap(1.60, 0.12);
        TestFalse(TEXT("After 0.20s fade-out Battle Bar hidden"), FadeOutDone.bVisible);

        // Dip to 1.30 s (inside deadband while OFF) -> MUST NOT re-enter!
        TestFalse(TEXT("Gap 1.30s (>1.25s) while off does not re-enter"), StepGap(1.30, 0.05).bVisible);
    }

    // =========================================================================
    // 5. Sole Bottom-Left Camera Badge & Pairwise Non-Overlap across Viewports
    // =========================================================================
    {
        const FSpectateCameraBadgeView TvAuto = EvaluateSpectateCameraBadgeView(
            true, true, true, true, false, TEXT("La Source"), FTourChaseCamera::EView::Close,
            false, false, false, false, false);
        TestTrue(TEXT("TV AUTO badge visible with zone"), TvAuto.bVisible && TvAuto.ModeText == TEXT("TV AUTO") && TvAuto.ZoneText == TEXT("LA SOURCE"));

        const FSpectateCameraBadgeView TvHold = EvaluateSpectateCameraBadgeView(
            true, true, true, true, true, TEXT("Start / Finish"), FTourChaseCamera::EView::Close,
            false, false, false, false, false);
        TestTrue(TEXT("TV HOLD badge visible with zone"), TvHold.bVisible && TvHold.ModeText == TEXT("TV HOLD") && TvHold.ZoneText == TEXT("START / FINISH"));

        const FSpectateCameraBadgeView HoodCam = EvaluateSpectateCameraBadgeView(
            true, true, false, false, false, TEXT("La Source"), FTourChaseCamera::EView::Hood,
            false, false, false, false, false);
        TestTrue(TEXT("HOOD badge visible with empty zone"), HoodCam.bVisible && HoodCam.ModeText == TEXT("HOOD") && HoodCam.ZoneText.IsEmpty());

        const FSpectateCameraBadgeView DriveHidden = EvaluateSpectateCameraBadgeView(
            true, false, false, false, false, TEXT(""), FTourChaseCamera::EView::Close,
            false, false, false, false, false);
        TestFalse(TEXT("Camera badge hidden in manual driving"), DriveHidden.bVisible);

        TestFalse(TEXT("Camera badge strings 0 CJK under zh-CN"),
            ContainsCjk(TvAuto.ModeText) || ContainsCjk(TvAuto.ZoneText)
            || ContainsCjk(TvHold.ModeText) || ContainsCjk(HoodCam.ModeText));

        struct FVpCase { const TCHAR* Name; float W, H, SafePct; };
        const FVpCase VpCases[] = {
            {TEXT("1080p_0pct"),    1920.f, 1080.f, 0.00f},
            {TEXT("1080p_20pct"),   1920.f, 1080.f, 0.20f},
            {TEXT("4K_0pct"),       3840.f, 2160.f, 0.00f},
            {TEXT("4K_20pct"),      3840.f, 2160.f, 0.20f},
            {TEXT("21x9_0pct"),     2560.f, 1080.f, 0.00f},
            {TEXT("21x9_20pct"),    2560.f, 1080.f, 0.20f},
            {TEXT("3440x1440_20"),  3440.f, 1440.f, 0.20f},
        };
        for (const FVpCase& VC : VpCases)
        {
            const FHudViewportLayout L = ResolveHudViewportLayout(VC.W, VC.H, VC.SafePct);
            struct FPanelBox { const TCHAR* Name; EHudAnchor Anchor; FTourHudRect Ref; };
            const FPanelBox Panels[] = {
                {TEXT("Standings"),   EHudAnchor::TopLeft,      {32.f, 32.f, 268.f, 389.f, true}},
                {TEXT("TopReserve"),  EHudAnchor::TopCenter,    {750.f, 32.f, 420.f, 96.f, true}},
                {TEXT("Timing"),      EHudAnchor::TopRight,     {1528.f, 32.f, 360.f, 136.f, true}},
                {TEXT("Minimap"),     EHudAnchor::TopRight,     {1528.f, 168.f, 360.f, 200.f, true}},
                {TEXT("WeatherWind"), EHudAnchor::TopRight,     {1528.f, 368.f, 360.f, 28.f, true}},
                {TEXT("CameraBadge"), EHudAnchor::BottomLeft,   {BroadcastHud::CameraBadgeDesignX, BroadcastHud::CameraBadgeDesignY, BroadcastHud::CameraBadgeMaxW, BroadcastHud::CameraBadgeDesignH, true}},
                {TEXT("BattleBar"),   EHudAnchor::BottomCenter, {BroadcastHud::BattleBarDesignX, BroadcastHud::BattleBarDesignY, BroadcastHud::BattleBarDesignW, BroadcastHud::BattleBarDesignH, true}},
                {TEXT("LowerThird"),  EHudAnchor::BottomCenter, {BroadcastHud::LowerThirdDesignX, BroadcastHud::LowerThirdDesignY, BroadcastHud::LowerThirdDesignW, BroadcastHud::LowerThirdDesignH, true}},
            };
            TArray<FTourHudRect> Placed;
            for (const FPanelBox& P : Panels)
            {
                const FTourHudRect R = ResolveAnchoredRectPixels(L, P.Anchor, P.Ref);
                TestTrue(*FString::Printf(TEXT("TrackB1 %s %s inside viewport"), VC.Name, P.Name),
                    R.X >= -0.5f && R.Y >= -0.5f && R.X + R.W <= VC.W + 0.5f && R.Y + R.H <= VC.H + 0.5f);
                Placed.Add(R);
            }
            for (int32 A = 0; A < Placed.Num(); ++A)
            {
                for (int32 B = A + 1; B < Placed.Num(); ++B)
                {
                    TestFalse(*FString::Printf(TEXT("TrackB1 %s pairwise non-overlap: %s vs %s"),
                        VC.Name, Panels[A].Name, Panels[B].Name),
                        RectsOverlap(Placed[A], Placed[B]));
                }
            }
        }
    }

    return true;
}

#endif
