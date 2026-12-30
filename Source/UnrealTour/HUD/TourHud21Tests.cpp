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

#endif
