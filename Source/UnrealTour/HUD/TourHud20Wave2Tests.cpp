#if WITH_DEV_AUTOMATION_TESTS

#include "TourDisplayInternal.h"
#include "TourDisplayPhysicsDebug.h"
#include "TourDisplayRadar.h"
#include "../Menu/TourInputBindingsData.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace TourHud20Wave2TestDetail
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud20Wave2Test, "UnrealTour.Display.Hud20Wave2",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud20Wave2Test::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud20Wave2TestDetail::ContainsCjk;
    using TourHud20Wave2TestDetail::RectsOverlap;

    struct FScopedRestore
    {
        ETourLanguage SavedLang;
        EMfdPage SavedMfdPage;
        bool SavedBroadcast;
        FScopedRestore()
            : SavedLang(TourLoc::GetLanguage())
            , SavedMfdPage(GetMfdPinnedPage())
            , SavedBroadcast(IsSpectateBroadcastHudEnabled())
        {
        }
        ~FScopedRestore()
        {
            TourLoc::SetLanguage(SavedLang);
            SetMfdPinnedPage(SavedMfdPage);
            SetSpectateBroadcastHudEnabled(SavedBroadcast);
        }
    } Guard;

    // =========================================================================
    // 1. Single-Slot MFD Page Cycling, Auto-Popup & Physics 1.7 Electronics Link
    // =========================================================================
    {
        SetMfdPinnedPage(EMfdPage::Off);
        TestEqual(TEXT("MFD cycle Off -> Electronics"), CycleMfdPage(1), EMfdPage::Electronics);
        TestEqual(TEXT("MFD cycle Electronics -> TyresBrakes"), CycleMfdPage(1), EMfdPage::TyresBrakes);
        TestEqual(TEXT("MFD cycle TyresBrakes -> Relative"), CycleMfdPage(1), EMfdPage::Relative);
        TestEqual(TEXT("MFD cycle Relative -> Stint"), CycleMfdPage(1), EMfdPage::Stint);
        TestEqual(TEXT("MFD cycle Stint -> Off"), CycleMfdPage(1), EMfdPage::Off);

        // Auto-popup on D-Pad adjustment while unpinned (Off) uses Physics 1.7 ActiveAlpha fade-out.
        FTourMfdTelemetry Gt3Mfd;
        Gt3Mfd.bValid = true;
        Gt3Mfd.bVisible = true;
        Gt3Mfd.ActiveAlpha = 0.65f;
        Gt3Mfd.SelectedRow = ETourMfdRow::BrakeBias;
        Gt3Mfd.bBrakeBiasEditable = true;
        Gt3Mfd.BrakeBiasFrontPct = 62.5f;
        Gt3Mfd.BrakeBiasBasePct = 61.0f;
        Gt3Mfd.BrakeBiasDeltaPct = 1.5f;
        Gt3Mfd.BrakeBiasMinPct = 55.0f;
        Gt3Mfd.BrakeBiasMaxPct = 67.0f;
        Gt3Mfd.TcTierIndex = 2;
        Gt3Mfd.TcLevel = 0.50f;
        Gt3Mfd.Tc2Level = 0.60f;
        Gt3Mfd.AbsModeIndex = 3;

        const FMfdEffectivePageView AutoPop = EvaluateMfdEffectivePage(
            EMfdPage::Off, Gt3Mfd, true, false, false, false, false, false, false);
        TestTrue(TEXT("Unpinned MFD auto-pops Electronics while Physics 1.7 ActiveAlpha > 0"),
            AutoPop.bVisible && AutoPop.bAutoPopupActive && AutoPop.EffectivePage == EMfdPage::Electronics);
        TestTrue(TEXT("Auto-pop Opacity matches ActiveAlpha (0.65)"),
            FMath::IsNearlyEqual(AutoPop.Opacity, 0.65f, 1.e-3f));

        // Hidden in Spectate mode (no player tuning clutter).
        const FMfdEffectivePageView HiddenInSpec = EvaluateMfdEffectivePage(
            EMfdPage::Electronics, Gt3Mfd, true, true, false, false, false, false, false);
        TestFalse(TEXT("MFD strictly hidden in Spectate mode"), HiddenInSpec.bVisible);

        // GT3 Electronics binding: editable BB + signed delta + TC1/TC2 + ABS mode.
        FTourTelemetry Gt3Data;
        Gt3Data.bHasValidSample = true;
        Gt3Data.SampleStaleS = 0.016;
        const FMfdElectronicsView Gt3Elec = EvaluateMfdElectronicsView(Gt3Mfd, Gt3Data, true);
        TestTrue(TEXT("GT3 Brake Bias editable"), Gt3Elec.bBrakeBiasEditable && Gt3Elec.Rows[0].bEditable);
        TestEqual(TEXT("GT3 Brake Bias value"), Gt3Elec.Rows[0].ValueText, FString(TEXT("62.5%")));
        TestEqual(TEXT("GT3 Brake Bias delta"), Gt3Elec.Rows[0].SubText, FString(TEXT("+1.5%")));
        TestTrue(TEXT("GT3 SelectedRow highlights BrakeBias"), Gt3Elec.Rows[0].bSelected && !Gt3Elec.Rows[1].bSelected);
        TestEqual(TEXT("GT3 TC tier text"), Gt3Elec.Rows[1].ValueText, FString(TEXT("MED")));
        TestEqual(TEXT("GT3 TC1/TC2 readout"), Gt3Elec.Rows[1].SubText, FString(TEXT("5/6")));
        TestEqual(TEXT("GT3 ABS mode text"), Gt3Elec.Rows[2].ValueText, FString(TEXT("3 DEF")));

        // SU7 Ultra EV Electronics binding: read-only FIXED brake bias, eTCS readout.
        FTourMfdTelemetry EvMfd = Gt3Mfd;
        EvMfd.bBrakeBiasEditable = false;
        EvMfd.BrakeBiasFrontPct = 61.0f;
        EvMfd.BrakeBiasDeltaPct = 0.0f;
        EvMfd.SelectedRow = ETourMfdRow::TractionControl;
        EvMfd.TcTierIndex = 1;
        EvMfd.TcLevel = 0.25f;
        EvMfd.Tc2Level = 0.0f;
        const FMfdElectronicsView EvElec = EvaluateMfdElectronicsView(EvMfd, Gt3Data, false);
        TestFalse(TEXT("SU7 EV Brake Bias clearly marked non-editable"), EvElec.bBrakeBiasEditable || EvElec.Rows[0].bEditable);
        TestEqual(TEXT("SU7 EV Brake Bias sub-tag is FIXED"), EvElec.Rows[0].SubText, FString(TEXT("FIXED")));
        TestTrue(TEXT("SU7 EV TC row labeled eTCS and selected"),
            EvElec.Rows[1].Label.Contains(TEXT("eTCS")) && EvElec.Rows[1].bSelected);
    }

    // =========================================================================
    // 2. MFD Tyres & Brakes, Relative (Loop-Wrapped), and Stint Pages
    // =========================================================================
    {
        FTourTelemetry Data;
        Data.bHasValidSample = true;
        Data.SampleStaleS = 0.016;
        for (int32 I = 0; I < 4; ++I)
        {
            Data.TireDisplay[I].bThermalValid = true;
            Data.TireDisplay[I].bValid = true;
            Data.TireDisplay[I].DisplayTempC = 90.0 + double(I) * 2.0;
            Data.TireDisplay[I].PressureKPa = 185.0; // ~26.8 PSI
            Data.TireDisplay[I].Wear = 0.10;         // 90% tread life
        }
        Data.BrakeDiscFrontC = 695.0;
        Data.BrakePadFrontC = 450.0;
        Data.BrakeFluidC = 165.0;
        Data.BrakeFadeMin = 0.88;

        const FMfdTyresBrakesView TV = EvaluateMfdTyresBrakesView(Data);
        TestEqual(TEXT("FL temp formatted"), TV.Corners[0].TempText, FString(TEXT("90\u00B0C")));
        TestTrue(TEXT("FL pressure converted to PSI"), TV.Corners[0].PressureText.Contains(TEXT("26.8 PSI")));
        TestEqual(TEXT("FL life formatted"), TV.Corners[0].LifeText, FString(TEXT("90%")));
        TestEqual(TEXT("High disc temp / fade reports FADE"), TV.BrakeStatusText, FString(TEXT("FADE")));

        // Relative page: wrap-around + lap-class coloring.
        TArray<TourRace::FCarStanding> Standings;
        Standings.SetNum(5);
        auto MakeCar = [&](int32 Idx, int32 CarId, int32 Rank, int32 LapC, double StM, double GapS, const TCHAR* Code)
        {
            auto& R = Standings[Idx];
            R.CarIndex = CarId; R.Rank = Rank; R.LapCount = LapC; R.StationM = StM;
            R.GapToLeaderS = GapS; R.SpeedKph = 200.0; R.VehicleId = ETourVehicleId::HuracanGt3;
            R.Identity.CarIndex = CarId;
            R.Identity.Role = (CarId == 0) ? TourRace::ECarRole::Human : TourRace::ECarRole::AI;
            R.Identity.ShortCode = Code; R.Identity.DisplayName = Code;
        };
        MakeCar(0, 1, 1, 3, 2100.0, 0.00, TEXT("ROS")); // 1 lap ahead
        MakeCar(1, 2, 2, 2, 2060.0, 1.10, TEXT("VER")); // same lap ahead
        MakeCar(2, 0, 3, 2, 2000.0, 2.30, TEXT("PLY")); // focus
        MakeCar(3, 3, 4, 2, 1940.0, 3.40, TEXT("LIN")); // same lap behind
        MakeCar(4, 4, 5, 1, 1880.0, 5.00, TEXT("KAI")); // 1 lap behind

        const FMfdRelativeView RV = EvaluateMfdRelativeView(Standings, 0, 5891.0);
        TestEqual(TEXT("Relative shows 5 rows (2 ahead + focus + 2 behind)"), RV.RowCount, 5);
        TestTrue(TEXT("Focus car sits in middle slot [2]"), RV.Rows[2].bIsFocus && RV.Rows[2].DriverCode == TEXT("PLY"));
        TestEqual(TEXT("Row 0 ahead lap classified AheadLap"), RV.Rows[0].LapClass, EMfdRelativeLapClass::AheadLap);
        TestEqual(TEXT("Row 4 lapped car classified BehindLap"), RV.Rows[4].LapClass, EMfdRelativeLapClass::BehindLap);
        TestTrue(TEXT("Row 1 ahead gap positive"), RV.Rows[1].GapText.StartsWith(TEXT("+")));
        TestTrue(TEXT("Row 3 behind gap negative"), RV.Rows[3].GapText.StartsWith(TEXT("\u2212")));

        // Stint page: current lap, best/last/pred, S1/S2/S3, damage.
        FContinuousDeltaSnapshot DSnap;
        DSnap.bHasReference = true;
        DSnap.bDeltaValid = true;
        DSnap.PredictedLapS = 118.210;
        DSnap.BestSectorS[0] = 36.41;
        DSnap.BestSectorS[1] = 48.20;
        DSnap.BestSectorS[2] = 38.49;
        const FMfdStintView SV = EvaluateMfdStintView(Data, DSnap, 2, 3, 45.0, 118.412, 119.104, true);
        TestEqual(TEXT("Stint lap header"), SV.LapText, FString(TEXT("LAP 2 / 3")));
        TestEqual(TEXT("Stint best lap"), SV.BestLapText, FString(TEXT("1:58.412")));
        TestEqual(TEXT("Stint pred lap"), SV.PredLapText, FString(TEXT("1:58.210")));
        TestEqual(TEXT("Stint S1 text"), SV.SectorTexts[0], FString(TEXT("S1 36.41")));
        TestEqual(TEXT("Stint damage OK"), SV.DamageValue, FString(TEXT("OK")));
    }

    // =========================================================================
    // 3. GTWC Broadcast Lower-Third & BATTLE FOR Px (100% English under zh-CN)
    // =========================================================================
    {
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);

        FBroadcastLowerThirdInput LTIn;
        LTIn.Rank = 2;
        LTIn.TotalCars = 8;
        LTIn.RacingNumber = 83;
        LTIn.DriverNameEn = TEXT("Marco Rossi");
        LTIn.Archetype = TourAI::EDriverArchetype::ApexHunter;
        LTIn.bIsAiDriver = true;
        LTIn.VehicleId = ETourVehicleId::HuracanGt3;
        LTIn.TireCompound = ETourTireCompound::Slick;
        LTIn.bIsGT3 = true;
        LTIn.Gear = 4;
        LTIn.SpeedKph = 242.0;
        LTIn.Rpm = 7800.0;
        LTIn.RedlineRpm = 8600.0;
        LTIn.CurrentLap = 2;
        LTIn.TotalLaps = 3;
        LTIn.BestLapS = 118.412;
        LTIn.GapToLeaderS = 0.340;
        LTIn.IntervalToAheadS = 0.340;
        LTIn.bTvCameraActive = true;
        LTIn.bTvAutoBattle = true;

        const FBroadcastLowerThirdView LTV = EvaluateBroadcastLowerThirdView(
            LTIn, true, true, false, false, false, false, false);
        TestTrue(TEXT("GTWC Lower-Third visible in spectate broadcast"), LTV.bVisible);
        TestEqual(TEXT("Lower-Third position"), LTV.PositionText, FString(TEXT("P2")));
        TestEqual(TEXT("Lower-Third racing number"), LTV.NumberText, FString(TEXT("#83")));
        TestEqual(TEXT("Lower-Third compound"), LTV.CompoundText, FString(TEXT("SLICK")));
        TestEqual(TEXT("Lower-Third gear"), LTV.GearText, FString(TEXT("4")));
        TestEqual(TEXT("Lower-Third speed"), LTV.SpeedText, FString(TEXT("242")));
        TestEqual(TEXT("Lower-Third camera tag"), LTV.CameraBadgeText, FString(TEXT("TV AUTO")));

        TArray<TourRace::FCarStanding> BattleRows;
        BattleRows.SetNum(3);
        BattleRows[0].CarIndex = 1; BattleRows[0].Rank = 1; BattleRows[0].GapToLeaderS = 0.000;
        BattleRows[0].VehicleId = ETourVehicleId::Porsche992Gt3R;
        BattleRows[0].Identity.Role = TourRace::ECarRole::AI; BattleRows[0].Identity.ShortCode = TEXT("VER");
        BattleRows[1].CarIndex = 2; BattleRows[1].Rank = 2; BattleRows[1].GapToLeaderS = 0.340;
        BattleRows[1].VehicleId = ETourVehicleId::HuracanGt3;
        BattleRows[1].Identity.Role = TourRace::ECarRole::AI; BattleRows[1].Identity.ShortCode = TEXT("ROS");
        BattleRows[2].CarIndex = 3; BattleRows[2].Rank = 3; BattleRows[2].GapToLeaderS = 2.600;
        BattleRows[2].VehicleId = ETourVehicleId::Su7Ultra;
        BattleRows[2].Identity.Role = TourRace::ECarRole::AI; BattleRows[2].Identity.ShortCode = TEXT("LIN");

        const FBroadcastBattleView BV = EvaluateBroadcastBattleView(BattleRows, 2, false, true);
        TestTrue(TEXT("BATTLE FOR P1 triggers when gap 0.34s <= 1.25s"), BV.bVisible && BV.bInvolvesFocus);
        TestEqual(TEXT("Battle header text"), BV.HeaderText, FString(TEXT("BATTLE FOR P1")));
        TestEqual(TEXT("Battle gap text"), BV.GapText, FString(TEXT("+0.340 s")));
        TestEqual(TEXT("Battle defender code"), BV.DefenderCode, FString(TEXT("VER")));
        TestEqual(TEXT("Battle attacker code"), BV.AttackerCode, FString(TEXT("ROS")));

        // Strict ZERO-CJK verification under zh-CN across ALL MFD pages & GTWC Broadcast strings!
        TestFalse(TEXT("zh-CN: Lower-Third driver name 0 CJK"), ContainsCjk(LTV.DriverNameText));
        TestFalse(TEXT("zh-CN: Lower-Third archetype 0 CJK"), ContainsCjk(LTV.ArchetypeTag));
        TestFalse(TEXT("zh-CN: Lower-Third model 0 CJK"), ContainsCjk(LTV.VehicleModelText));
        TestFalse(TEXT("zh-CN: Lower-Third compound 0 CJK"), ContainsCjk(LTV.CompoundText));
        TestFalse(TEXT("zh-CN: Lower-Third lap/best/gap 0 CJK"),
            ContainsCjk(LTV.LapText) || ContainsCjk(LTV.BestLapText) || ContainsCjk(LTV.GapText) || ContainsCjk(LTV.CameraBadgeText));
        TestFalse(TEXT("zh-CN: Battle header/codes/gap 0 CJK"),
            ContainsCjk(BV.HeaderText) || ContainsCjk(BV.DefenderCode) || ContainsCjk(BV.AttackerCode) || ContainsCjk(BV.GapText));

        for (int32 P = int32(EMfdPage::Electronics); P < int32(EMfdPage::Count); ++P)
        {
            TestFalse(*FString::Printf(TEXT("zh-CN: MFD page %d title 0 CJK"), P), ContainsCjk(MfdPageTitle(EMfdPage(P))));
            TestFalse(*FString::Printf(TEXT("zh-CN: MFD page %d tab 0 CJK"), P), ContainsCjk(MfdPageShortTab(EMfdPage(P))));
        }

        FTourMfdTelemetry ZhMfd;
        ZhMfd.bValid = true; ZhMfd.bVisible = true; ZhMfd.ActiveAlpha = 1.f; ZhMfd.bBrakeBiasEditable = true;
        FTourTelemetry ZhData;
        ZhData.bHasValidSample = true; ZhData.SampleStaleS = 0.016;
        const FMfdElectronicsView ZhElec = EvaluateMfdElectronicsView(ZhMfd, ZhData, true);
        TestFalse(TEXT("zh-CN: MFD Electronics 0 CJK"),
            ContainsCjk(ZhElec.Rows[0].Label) || ContainsCjk(ZhElec.Rows[0].ValueText) || ContainsCjk(ZhElec.Rows[0].SubText)
            || ContainsCjk(ZhElec.Rows[1].Label) || ContainsCjk(ZhElec.Rows[2].Label) || ContainsCjk(ZhElec.FooterHint));
        const FMfdTyresBrakesView ZhTyre = EvaluateMfdTyresBrakesView(ZhData);
        TestFalse(TEXT("zh-CN: MFD Tyres & Brakes 0 CJK"),
            ContainsCjk(ZhTyre.DiscTempText) || ContainsCjk(ZhTyre.BrakeStatusText) || ContainsCjk(ZhTyre.FooterHint));
        const FMfdRelativeView ZhRel = EvaluateMfdRelativeView(BattleRows, 2, 5891.0);
        TestFalse(TEXT("zh-CN: MFD Relative 0 CJK"),
            ContainsCjk(ZhRel.Rows[0].DriverCode) || ContainsCjk(ZhRel.Rows[0].GapText) || ContainsCjk(ZhRel.FooterHint));
        const FMfdStintView ZhStint = EvaluateMfdStintView(ZhData, FContinuousDeltaSnapshot{}, 2, 3, 50.0, 118.0, 119.0, true);
        TestFalse(TEXT("zh-CN: MFD Stint 0 CJK"),
            ContainsCjk(ZhStint.LapText) || ContainsCjk(ZhStint.DamageValue) || ContainsCjk(ZhStint.ConditionRightText) || ContainsCjk(ZhStint.FooterHint));
    }

    // =========================================================================
    // 4. 9-Anchor Zero-Overlap Verification (Driving + MFD & GTWC Broadcast)
    //    across 16:9, 21:9 (2560x1080 & 3440x1440), 16:10, and SafeZone 0%/10%/20%
    // =========================================================================
    {
        struct FViewportCase { const TCHAR* Name; float W, H; float SafePct; };
        const FViewportCase Cases[] = {
            {TEXT("1920x1080_0pct"),  1920.f, 1080.f, 0.00f},
            {TEXT("3840x2160_0pct"),  3840.f, 2160.f, 0.00f},
            {TEXT("2560x1080_0pct"),  2560.f, 1080.f, 0.00f},
            {TEXT("2560x1080_10pct"), 2560.f, 1080.f, 0.10f},
            {TEXT("2560x1080_20pct"), 2560.f, 1080.f, 0.20f},
            {TEXT("3440x1440_0pct"),  3440.f, 1440.f, 0.00f},
            {TEXT("1920x1200_0pct"),  1920.f, 1200.f, 0.00f},
        };
        for (const FViewportCase& VC : Cases)
        {
            const FHudViewportLayout L = ResolveHudViewportLayout(VC.W, VC.H, VC.SafePct);

            // 4A. Driving HUD + Single-Slot MFD + Option A Radar Dock + PhysicsDebug Compact
            struct FAnchoredWidget { const TCHAR* Name; EHudAnchor Anchor; FTourHudRect Ref; };
            const FAnchoredWidget DriveWidgets[] = {
                {TEXT("Order8"),             EHudAnchor::TopLeft,      {32.f, 32.f, 268.f, 349.f, true}},
                {TEXT("DeltaBar"),           EHudAnchor::TopCenter,    {820.f, 28.f, 280.f, 38.f, true}},
                {TEXT("AlertSlot"),          EHudAnchor::TopCenter,    {710.f, 70.f, 500.f, 56.f, true}},
                {TEXT("Timing"),             EHudAnchor::TopRight,     {1528.f, 32.f, 360.f, 136.f, true}},
                {TEXT("Minimap"),            EHudAnchor::TopRight,     {1528.f, 168.f, 360.f, 200.f, true}},
                {TEXT("WindFooter"),         EHudAnchor::TopRight,     {MinimapWindHud::FooterDesignX, MinimapWindHud::FooterDesignY, MinimapWindHud::FooterDesignW, MinimapWindHud::FooterDesignH, true}},
                {TEXT("PhysicsDebugCompact"),EHudAnchor::TopRight,     {TourPhysicsDebug::CompactDesignX, TourPhysicsDebug::CompactDesignY, TourPhysicsDebug::CompactDesignW, TourPhysicsDebug::CompactDesignH, true}},
                {TEXT("BottomStrip"),        EHudAnchor::BottomCenter, {500.f, 904.f, 920.f, 152.f, true}},
                {TEXT("RadarDock"),          EHudAnchor::BottomCenter, {1448.f, 904.f, 112.f, 152.f, true}},
                {TEXT("MfdSlot"),            EHudAnchor::BottomRight,  {MfdHud::PanelDesignX, MfdHud::PanelDesignY, MfdHud::PanelDesignW, MfdHud::PanelDesignH, true}},
            };
            TArray<FTourHudRect> DrivePlaced;
            for (const FAnchoredWidget& W : DriveWidgets)
            {
                const FTourHudRect R = ResolveAnchoredRectPixels(L, W.Anchor, W.Ref);
                TestTrue(*FString::Printf(TEXT("Drive %s %s inside viewport"), VC.Name, W.Name),
                    R.X >= -0.5f && R.Y >= -0.5f && R.X + R.W <= VC.W + 0.5f && R.Y + R.H <= VC.H + 0.5f);
                DrivePlaced.Add(R);
            }
            for (int32 A = 0; A < DrivePlaced.Num(); ++A)
            {
                for (int32 B = A + 1; B < DrivePlaced.Num(); ++B)
                {
                    TestFalse(*FString::Printf(TEXT("Drive %s zero overlap: %s vs %s"),
                        VC.Name, DriveWidgets[A].Name, DriveWidgets[B].Name),
                        RectsOverlap(DrivePlaced[A], DrivePlaced[B]));
                }
            }

            // 4B. GTWC Spectate Broadcast HUD (Lower-Third + Battle Bar + TV CAM + Standings + Right Rail)
            const FAnchoredWidget BcWidgets[] = {
                {TEXT("Order8"),       EHudAnchor::TopLeft,      {32.f, 32.f, 268.f, 349.f, true}},
                {TEXT("LeftFooter"),   EHudAnchor::TopLeft,      {32.f, 381.f, 268.f, 40.f, true}},
                {TEXT("TvCam"),        EHudAnchor::BottomLeft,   {BroadcastHud::CameraBadgeDesignX, BroadcastHud::CameraBadgeDesignY, BroadcastHud::CameraBadgeMaxW, BroadcastHud::CameraBadgeDesignH, true}},
                {TEXT("Timing"),       EHudAnchor::TopRight,     {1528.f, 32.f, 360.f, 136.f, true}},
                {TEXT("Minimap"),      EHudAnchor::TopRight,     {1528.f, 168.f, 360.f, 200.f, true}},
                {TEXT("WindFooter"),   EHudAnchor::TopRight,     {MinimapWindHud::FooterDesignX, MinimapWindHud::FooterDesignY, MinimapWindHud::FooterDesignW, MinimapWindHud::FooterDesignH, true}},
                {TEXT("LowerThird"),   EHudAnchor::BottomCenter, {BroadcastHud::LowerThirdDesignX, BroadcastHud::LowerThirdDesignY, BroadcastHud::LowerThirdDesignW, BroadcastHud::LowerThirdDesignH, true}},
                {TEXT("BattleBar"),    EHudAnchor::BottomCenter, {BroadcastHud::BattleBarDesignX, BroadcastHud::BattleBarDesignY, BroadcastHud::BattleBarDesignW, BroadcastHud::BattleBarDesignH, true}},
            };
            TArray<FTourHudRect> BcPlaced;
            for (const FAnchoredWidget& W : BcWidgets)
            {
                const FTourHudRect R = ResolveAnchoredRectPixels(L, W.Anchor, W.Ref);
                TestTrue(*FString::Printf(TEXT("Broadcast %s %s inside viewport"), VC.Name, W.Name),
                    R.X >= -0.5f && R.Y >= -0.5f && R.X + R.W <= VC.W + 0.5f && R.Y + R.H <= VC.H + 0.5f);
                BcPlaced.Add(R);
            }
            for (int32 A = 0; A < BcPlaced.Num(); ++A)
            {
                for (int32 B = A + 1; B < BcPlaced.Num(); ++B)
                {
                    TestFalse(*FString::Printf(TEXT("Broadcast %s zero overlap: %s vs %s"),
                        VC.Name, BcWidgets[A].Name, BcWidgets[B].Name),
                        RectsOverlap(BcPlaced[A], BcPlaced[B]));
                }
            }
        }
    }

    // =========================================================================
    // 5. Settings (BrakeGamma + HudSafeZoneMarginPct), Bindings & Legacy Cleanup
    // =========================================================================
    {
        using namespace TourSettings;
        const FOptionDef* GammaDef = FindOption(ESettingId::BrakeGamma);
        TestNotNull(TEXT("BrakeGamma setting descriptor exists"), GammaDef);
        if (GammaDef)
        {
            TestEqual(TEXT("BrakeGamma is Slider"), GammaDef->Kind, EOptionKind::Slider);
            TestTrue(TEXT("BrakeGamma range is [0.80..2.20]"),
                FMath::IsNearlyEqual(GammaDef->Min, 0.80, 1.e-4) && FMath::IsNearlyEqual(GammaDef->Max, 2.20, 1.e-4));
            const double MidClick = ComputeSliderTargetValueFromClick(500.f + 148.f * 0.5f, 500.f, 148.f, GammaDef->Min, GammaDef->Max);
            TestTrue(TEXT("BrakeGamma slider midpoint direct-click maps to 1.50"), FMath::IsNearlyEqual(MidClick, 1.50, 1.e-3));
        }

        const FOptionDef* SafeZoneDef = FindOption(ESettingId::HudSafeZoneMarginPct);
        TestNotNull(TEXT("HudSafeZoneMarginPct setting descriptor exists"), SafeZoneDef);
        if (SafeZoneDef)
        {
            TestEqual(TEXT("HudSafeZoneMarginPct in Driving tab"), SafeZoneDef->Category, ECategory::Driving);
            TestEqual(TEXT("HudSafeZoneMarginPct is Slider"), SafeZoneDef->Kind, EOptionKind::Slider);
            TestTrue(TEXT("HudSafeZoneMarginPct range [0.00..0.20]"),
                FMath::IsNearlyEqual(SafeZoneDef->Min, 0.0, 1.e-4) && FMath::IsNearlyEqual(SafeZoneDef->Max, 0.20, 1.e-4));
        }

        // Verify TourInputBindingsData documents MFD D-Pad tuning, MFD page cycle, GAP/INT, and Broadcast view.
        bool bHasMfdTune = false, bHasMfdPage = false, bHasGapInt = false, bHasBroadcast = false;
        for (const auto& E : TourBindings::GetAllBindings())
        {
            const FString En(E.ActionEn);
            if (En.Contains(TEXT("MFD Live Tuning"))) bHasMfdTune = true;
            if (En.Contains(TEXT("Cycle MFD Page"))) bHasMfdPage = true;
            if (En.Contains(TEXT("GAP / INT"))) bHasGapInt = true;
            if (En.Contains(TEXT("Broadcast"))) bHasBroadcast = true;
        }
        TestTrue(TEXT("Bindings documents MFD Live Tuning"), bHasMfdTune);
        TestTrue(TEXT("Bindings documents Cycle MFD Page"), bHasMfdPage);
        TestTrue(TEXT("Bindings documents Standings GAP / INT"), bHasGapInt);
        TestTrue(TEXT("Bindings documents Broadcast HUD Mode"), bHasBroadcast);

        // Verify deprecated declarations purged from TourDisplay.h.
        FString DisplayHeader;
        TestTrue(TEXT("Read TourDisplay.h"),
            FFileHelper::LoadFileToString(DisplayHeader, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/TourDisplay.h"))));
        TestFalse(TEXT("TourDisplay.h purged StartLightsGoLabel"), DisplayHeader.Contains(TEXT("StartLightsGoLabel")));
        TestFalse(TEXT("TourDisplay.h purged RecoverToTrackHintLabel"), DisplayHeader.Contains(TEXT("RecoverToTrackHintLabel")));
        TestFalse(TEXT("TourDisplay.h purged FormatSignedMarginM"), DisplayHeader.Contains(TEXT("FormatSignedMarginM")));
        TestFalse(TEXT("TourDisplay.h purged dead GTrail field"), DisplayHeader.Contains(TEXT("GTrail")));
        TestFalse(TEXT("TourDisplay.h purged dead GPeakBuf field"), DisplayHeader.Contains(TEXT("GPeakBuf")));
    }

    return true;
}

#endif
