#if WITH_DEV_AUTOMATION_TESTS

#include "TourDisplayInternal.h"
#include "TourSlatePauseMenu.h"
#include "TourSlateRaceResults.h"
#include "TourDisplayRadar.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace TourHud20Wave1TestDetail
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud20Wave1FoundationTest, "UnrealTour.Display.Hud20Wave1Foundation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud20Wave1FoundationTest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud20Wave1TestDetail::ContainsCjk;
    using TourHud20Wave1TestDetail::RectsOverlap;

    struct FScopedRestore
    {
        ETourLanguage SavedLang;
        EStandingsGapMode SavedGapMode;
        FScopedRestore()
            : SavedLang(TourLoc::GetLanguage())
            , SavedGapMode(GetStandingsGapMode())
        {
        }
        ~FScopedRestore()
        {
            TourLoc::SetLanguage(SavedLang);
            SetStandingsGapMode(SavedGapMode);
            FHudRoundedBrushCache::Get().ResetForTests();
        }
    } Guard;

    // =========================================================================
    // 1. Bounded Rounded-Brush Cache: 1000-frame fade produces ZERO unbounded growth
    // =========================================================================
    {
        FHudRoundedBrushCache& Cache = FHudRoundedBrushCache::Get();
        Cache.ResetForTests();

        int32 CountAtFrame1000 = 0;
        for (uint64 Frame = 1; Frame <= 2000; ++Frame)
        {
            const float Alpha = float(Frame % 1000) / 1000.f;
            const C FadeWhite(1.f, 1.f, 1.f, Alpha);
            const C FadeAmber(1.f, 0.74f, 0.26f, Alpha);
            const C FadeCrimson(0.77f, 0.16f, 0.20f, Alpha);

            // Stress StrokeBoxF, RoundedBox4, and Fill brushes across varied radii/colors every frame.
            const float VaryingRadius = 1.f + float(Frame % 16) * 0.5f;
            TestNotNull(TEXT("StrokeBrush non-null"), Cache.AcquireStrokeBrush(VaryingRadius, FadeWhite, 1.f, Frame));
            TestNotNull(TEXT("StrokeBrush amber non-null"), Cache.AcquireStrokeBrush(2.f, FadeAmber, 1.5f, Frame));
            TestNotNull(TEXT("Rounded4Brush non-null"), Cache.AcquireRounded4Brush(FVector4(2.f, 2.f, 0.f, 0.f), FadeCrimson, 1.f, Frame));
            TestNotNull(TEXT("FillBrush non-null"), Cache.AcquireFillBrush(VaryingRadius, Frame));

            TestTrue(TEXT("Active brush count stays strictly <= MaxActiveEntries"),
                Cache.GetActiveCount() <= Cache.GetMaxCapacity());

            if (Frame == 1000)
            {
                CountAtFrame1000 = Cache.GetTotalOwnedCount();
            }
        }
        const int32 CountAtFrame2000 = Cache.GetTotalOwnedCount();
        TestTrue(TEXT("Total owned brush count stays bounded at frame 1000 (<= 128)"),
            CountAtFrame1000 <= Cache.GetMaxCapacity());
        TestTrue(TEXT("Total owned brush count stays bounded at frame 2000 (<= 128)"),
            CountAtFrame2000 <= Cache.GetMaxCapacity());
        TestEqual(TEXT("Zero unbounded growth between frame 1000 and frame 2000"),
            CountAtFrame2000, CountAtFrame1000);

        // Endpoint alpha fidelity check (0.0 -> 0.0, 1.0 -> 1.0).
        TestTrue(TEXT("QuantizeBorderColor preserves alpha=0"),
            FMath::IsNearlyZero(FHudRoundedBrushCache::QuantizeBorderColor(C(1.f, 1.f, 1.f, 0.f)).A, 1.e-4f));
        TestTrue(TEXT("QuantizeBorderColor preserves alpha=1"),
            FMath::IsNearlyEqual(FHudRoundedBrushCache::QuantizeBorderColor(C(1.f, 1.f, 1.f, 1.f)).A, 1.f, 1.e-4f));
    }

    // =========================================================================
    // 2. Continuous Full-Lap Delta Bar Calculation, Clamping & Non-Overlap
    // =========================================================================
    {
        FTourTelemetry Data;
        TourDrive::FLap Lap;
        constexpr double TrackLen = 300000.0; // 3000 m test loop (600 bins x 500 units)

        // Lap 1: Reference lap @ 0.100 s/bin = 60.000 s total.
        for (int32 I = 1; I <= 600; ++I)
        {
            Lap.Advance(0.100, (I % 600) * 500.0, TrackLen, true);
            Data.UpdateSplit(Lap, TrackLen);
        }

        // Lap 2: Faster by 0.002 s/bin -> at bin 250 (inside Sector 2),
        // cumulative full-lap delta = 250 * (-0.002) = -0.500 s, predicted = 59.500 s.
        for (int32 I = 1; I <= 250; ++I)
        {
            Lap.Advance(0.098, I * 500.0, TrackLen, true);
            Data.UpdateSplit(Lap, TrackLen);
        }
        TestEqual(TEXT("Lap 2 bin 250 is Sector 2"), Data.Sector, 2);
        const FContinuousDeltaSnapshot SnapFast = GetContinuousDeltaSnapshot(Data);
        TestTrue(TEXT("Continuous delta has reference and is valid"), SnapFast.bHasReference && SnapFast.bDeltaValid);
        TestTrue(TEXT("Continuous delta accumulates across S1->S2 without resetting (-0.500 s)"),
            FMath::IsNearlyEqual(SnapFast.FullLapDeltaS, -0.500, 0.005));
        TestTrue(TEXT("Predicted lap matches Reference + ContinuousDelta (59.500 s)"),
            FMath::IsNearlyEqual(SnapFast.PredictedLapS, 59.500, 0.01));
        TestTrue(TEXT("Best S1 sector recorded cleanly"), SnapFast.BestSectorS[0] > 10.0);

        const FDeltaBarView FastBar = EvaluateDeltaBarView(
            SnapFast, true, true, false, false, false, false, false, false, false);
        TestTrue(TEXT("Delta bar visible on valid flying lap"), FastBar.bVisible && FastBar.bFaster && !FastBar.bSlower);
        TestTrue(TEXT("Faster (-0.50 s) fills rightward (+0.50) in green"),
            FMath::IsNearlyEqual(FastBar.SignedBarNorm, 0.50f, 0.01f) && FastBar.BarColor.Equals(RaceHud::Positive, 1.e-3f));
        TestTrue(TEXT("Delta bar core size is exact 280 x 22"),
            FMath::IsNearlyEqual(FastBar.BarRectDesign.W, 280.f) && FMath::IsNearlyEqual(FastBar.BarRectDesign.H, 22.f));
        TestTrue(TEXT("Delta bar sits cleanly above Alert Banner (Y=70) with >= 4 px gap"),
            FastBar.TotalRectDesign.Y + FastBar.TotalRectDesign.H <= AlertDesignY - 4.f + 0.01f);
        TestTrue(TEXT("Delta bar PredText starts with PRED"), FastBar.PredText.StartsWith(TEXT("PRED ")));

        // Slower clamping check (+1.80 s -> clamped to -1.0f leftward red).
        FContinuousDeltaSnapshot SnapSlow = SnapFast;
        SnapSlow.FullLapDeltaS = 1.80;
        SnapSlow.PredictedLapS = 61.80;
        const FDeltaBarView SlowBar = EvaluateDeltaBarView(
            SnapSlow, true, true, false, false, false, false, false, false, false);
        TestTrue(TEXT("Slower (+1.80 s) clamps to -1.0 leftward red"),
            SlowBar.bVisible && SlowBar.bSlower && FMath::IsNearlyEqual(SlowBar.SignedBarNorm, -1.0f, 1.e-4f)
            && SlowBar.BarColor.Equals(RaceHud::Critical, 1.e-3f));

        // Suppression checks: invalid lap, start lights, recovery prompt, menu/settings/results.
        TestFalse(TEXT("Delta bar hidden on invalid lap"),
            EvaluateDeltaBarView(SnapFast, true, false, false, false, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Delta bar hidden during start lights"),
            EvaluateDeltaBarView(SnapFast, true, true, false, true, false, false, false, false, false).bVisible);
        TestFalse(TEXT("Delta bar hidden during recovery prompt"),
            EvaluateDeltaBarView(SnapFast, true, true, false, false, true, false, false, false, false).bVisible);
        TestFalse(TEXT("Delta bar hidden in menu"),
            EvaluateDeltaBarView(SnapFast, true, true, false, false, false, true, false, false, false).bVisible);
        Data.ResetRun();
        TestFalse(TEXT("ResetRun clears continuous delta snapshot"), GetContinuousDeltaSnapshot(Data).bHasReference);
    }

    // =========================================================================
    // 3. Standings GAP / INT Mode Toggle & Formatting (100% English under zh-CN)
    // =========================================================================
    {
        SetStandingsGapMode(EStandingsGapMode::GapToLeader);
        TestEqual(TEXT("Default standings mode is GAP"), GetStandingsGapMode(), EStandingsGapMode::GapToLeader);
        TestEqual(TEXT("GAP header label"), FString(StandingsModeHeaderLabel(EStandingsGapMode::GapToLeader)), FString(TEXT("GAP")));
        TestEqual(TEXT("Toggle switches to INT"), ToggleStandingsGapMode(), EStandingsGapMode::IntervalToAhead);
        TestEqual(TEXT("INT header label"), FString(StandingsModeHeaderLabel(EStandingsGapMode::IntervalToAhead)), FString(TEXT("INT")));

        TArray<TourRace::FCarStanding> Rows;
        Rows.SetNum(4);
        Rows[0].Rank = 1; Rows[0].GapToLeaderS = 0.0;   Rows[0].LapsBehind = 0;
        Rows[1].Rank = 2; Rows[1].GapToLeaderS = 1.250; Rows[1].LapsBehind = 0;
        Rows[2].Rank = 3; Rows[2].GapToLeaderS = 3.100; Rows[2].LapsBehind = 0;
        Rows[3].Rank = 4; Rows[3].GapToLeaderS = 65.0;  Rows[3].LapsBehind = 1;

        TestEqual(TEXT("P1 GAP is em-dash"), FormatStandingsRowGapOrInt(Rows, 0, EStandingsGapMode::GapToLeader, false), FString(TEXT("\u2014")));
        TestEqual(TEXT("P1 INT is em-dash"), FormatStandingsRowGapOrInt(Rows, 0, EStandingsGapMode::IntervalToAhead, false), FString(TEXT("\u2014")));
        TestEqual(TEXT("P3 GAP is +3.100"), FormatStandingsRowGapOrInt(Rows, 2, EStandingsGapMode::GapToLeader, false), FString(TEXT("+3.100")));
        TestEqual(TEXT("P3 INT is +1.850 (to P2)"), FormatStandingsRowGapOrInt(Rows, 2, EStandingsGapMode::IntervalToAhead, false), FString(TEXT("+1.850")));
        TestEqual(TEXT("P4 lapped GAP is +1L"), FormatStandingsRowGapOrInt(Rows, 3, EStandingsGapMode::GapToLeader, false), FString(TEXT("+1L")));
        TestEqual(TEXT("P4 lapped INT is +1L"), FormatStandingsRowGapOrInt(Rows, 3, EStandingsGapMode::IntervalToAhead, false), FString(TEXT("+1L")));

        // Zero-CJK check under zh-CN for Delta Bar and Standings GAP/INT.
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestFalse(TEXT("zh-CN: GAP header has 0 CJK"), ContainsCjk(StandingsModeHeaderLabel(EStandingsGapMode::GapToLeader)));
        TestFalse(TEXT("zh-CN: INT header has 0 CJK"), ContainsCjk(StandingsModeHeaderLabel(EStandingsGapMode::IntervalToAhead)));
        TestFalse(TEXT("zh-CN: INT value has 0 CJK"), ContainsCjk(FormatStandingsRowGapOrInt(Rows, 2, EStandingsGapMode::IntervalToAhead, false)));

        FContinuousDeltaSnapshot ZhSnap;
        ZhSnap.bHasReference = true;
        ZhSnap.bDeltaValid = true;
        ZhSnap.ReferenceLapS = 118.66;
        ZhSnap.FullLapDeltaS = -0.342;
        ZhSnap.PredictedLapS = 118.318;
        const FDeltaBarView ZhDelta = EvaluateDeltaBarView(ZhSnap, true, true, false, false, false, false, false, false, false);
        TestFalse(TEXT("zh-CN: Delta label has 0 CJK"), ContainsCjk(ZhDelta.LabelText));
        TestFalse(TEXT("zh-CN: Delta value has 0 CJK"), ContainsCjk(ZhDelta.DeltaText));
        TestFalse(TEXT("zh-CN: Delta PRED text has 0 CJK"), ContainsCjk(ZhDelta.PredText));
    }

    // =========================================================================
    // 4. 9-Anchor Responsive In-Race HUD Layout (16:9 / 21:9 / 3440x1440 / 16:10)
    // =========================================================================
    {
        // 4A. 16:9 exact 1:1 parity
        const FHudViewportLayout L1080 = ResolveHudViewportLayout(1920.f, 1080.f);
        TestTrue(TEXT("1080p ExtraDesignW/H == 0"),
            FMath::IsNearlyZero(L1080.ExtraDesignW, 0.01f) && FMath::IsNearlyZero(L1080.ExtraDesignH, 0.01f));
        TestTrue(TEXT("1080p SlateW/H == 1600x900"),
            FMath::IsNearlyEqual(L1080.SlateW, 1600.f, 0.01f) && FMath::IsNearlyEqual(L1080.SlateH, 900.f, 0.01f));

        // 4B. 21:9 (2560x1080 & 3440x1440): left/right hug edges, center stays centered, >25% wider center view
        const FHudViewportLayout L2560 = ResolveHudViewportLayout(2560.f, 1080.f);
        TestTrue(TEXT("2560x1080 DesignW == 2560, DesignH == 1080"),
            FMath::IsNearlyEqual(L2560.DesignW, 2560.f, 0.1f) && FMath::IsNearlyEqual(L2560.DesignH, 1080.f, 0.1f));
        const FTourHudRect OrderRef{LeftRailDesignX, LeftRailDesignTopY, LeftRailDesignW, OrderHeaderDesignH + 8.f * OrderRowDesignH, true};
        const FTourHudRect TimingRef{TimingDesignX, TimingDesignY, TimingDesignW, TimingDesignH, true};
        const FTourHudRect StripRef{StripDesignX, StripDesignY, StripDesignW, StripDesignH, true};
        const FTourHudRect DeltaRef{DeltaBarHud::TotalDesignX, DeltaBarHud::TotalDesignY, DeltaBarHud::TotalDesignW, DeltaBarHud::TotalDesignH, true};

        const FTourHudRect Order2560 = ResolveAnchoredRectPixels(L2560, EHudAnchor::TopLeft, OrderRef);
        const FTourHudRect Timing2560 = ResolveAnchoredRectPixels(L2560, EHudAnchor::TopRight, TimingRef);
        const FTourHudRect Strip2560 = ResolveAnchoredRectPixels(L2560, EHudAnchor::BottomCenter, StripRef);
        const FTourHudRect Delta2560 = ResolveAnchoredRectPixels(L2560, EHudAnchor::TopCenter, DeltaRef);

        TestTrue(TEXT("2560x1080 Order hugs left edge at X=32 px"), FMath::IsNearlyEqual(Order2560.X, 32.f, 0.5f));
        TestTrue(TEXT("2560x1080 Timing hugs right edge at X=2168 px (32 px right margin)"),
            FMath::IsNearlyEqual(Timing2560.X + Timing2560.W, 2560.f - 32.f, 0.5f));
        TestTrue(TEXT("2560x1080 BottomStrip dead-centered at X=1280 px"),
            FMath::IsNearlyEqual(Strip2560.X + Strip2560.W * 0.5f, 1280.f, 0.5f));
        TestTrue(TEXT("2560x1080 DeltaBar dead-centered at X=1280 px"),
            FMath::IsNearlyEqual(Delta2560.X + Delta2560.W * 0.5f, 1280.f, 0.5f));

        const float ClearCorridor16x9 = TimingDesignX - (LeftRailDesignX + LeftRailDesignW); // 1228
        const float ClearCorridor21x9 = Timing2560.X - (Order2560.X + Order2560.W);          // 1868
        TestTrue(TEXT("21:9 frees >25% wider central viewport corridor"),
            ClearCorridor21x9 >= ClearCorridor16x9 * 1.25f);

        // 4C. 16:10 (1920x1200): BottomStrip hugs bottom edge (24 px clearance), NOT floating 60 px up
        const FHudViewportLayout L1610 = ResolveHudViewportLayout(1920.f, 1200.f);
        const FTourHudRect Strip1610 = ResolveAnchoredRectPixels(L1610, EHudAnchor::BottomCenter, StripRef);
        TestTrue(TEXT("1920x1200 BottomStrip anchored 24 px above bottom edge (Y=1024)"),
            FMath::IsNearlyEqual(Strip1610.Y + Strip1610.H, 1200.f - StripDesignBottomMargin, 0.5f));

        // 4D. Pairwise zero-overlap verification across all 4 viewport aspect ratios
        struct FViewportCase { const TCHAR* Name; float W, H; };
        const FViewportCase Cases[] = {
            {TEXT("1920x1080"), 1920.f, 1080.f},
            {TEXT("2560x1080"), 2560.f, 1080.f},
            {TEXT("3440x1440"), 3440.f, 1440.f},
            {TEXT("1920x1200"), 1920.f, 1200.f},
        };
        for (const FViewportCase& VC : Cases)
        {
            const FHudViewportLayout L = ResolveHudViewportLayout(VC.W, VC.H);
            struct FAnchoredWidget { const TCHAR* Name; EHudAnchor Anchor; FTourHudRect Ref; };
            const FAnchoredWidget Widgets[] = {
                {TEXT("Order8"),       EHudAnchor::TopLeft,      {32.f, 32.f, 268.f, 349.f, true}},
                {TEXT("LeftFooter"),   EHudAnchor::TopLeft,      {32.f, 381.f, 268.f, 40.f, true}},
                {TEXT("PerfDetailed"), EHudAnchor::TopLeft,      {32.f, 421.f, 268.f, 96.f, true}},
                {TEXT("TvCam"),        EHudAnchor::BottomLeft,   {32.f, 1022.f, 420.f, 34.f, true}},
                {TEXT("DeltaBar"),     EHudAnchor::TopCenter,    {820.f, 28.f, 280.f, 38.f, true}},
                {TEXT("AlertSlot"),    EHudAnchor::TopCenter,    {710.f, 70.f, 500.f, 56.f, true}},
                {TEXT("Timing"),       EHudAnchor::TopRight,     {1528.f, 32.f, 360.f, 136.f, true}},
                {TEXT("Minimap"),      EHudAnchor::TopRight,     {1528.f, 168.f, 360.f, 200.f, true}},
                {TEXT("WindFooter"),   EHudAnchor::TopRight,     {MinimapWindHud::FooterDesignX, MinimapWindHud::FooterDesignY, MinimapWindHud::FooterDesignW, MinimapWindHud::FooterDesignH, true}},
                {TEXT("BottomStrip"),  EHudAnchor::BottomCenter, {500.f, 904.f, 920.f, 152.f, true}},
                {TEXT("RadarDock"),    EHudAnchor::BottomCenter, {1448.f, 904.f, 112.f, 152.f, true}},
                {TEXT("SpectatePill"), EHudAnchor::BottomCenter, {748.f, 862.f, 424.f, 34.f, true}},
            };

            TArray<FTourHudRect> Placed;
            for (const FAnchoredWidget& W : Widgets)
            {
                const FTourHudRect R = ResolveAnchoredRectPixels(L, W.Anchor, W.Ref);
                TestTrue(*FString::Printf(TEXT("%s %s strictly inside viewport"), VC.Name, W.Name),
                    R.X >= -0.5f && R.Y >= -0.5f && R.X + R.W <= VC.W + 0.5f && R.Y + R.H <= VC.H + 0.5f);
                Placed.Add(R);
            }
            for (int32 A = 0; A < Placed.Num(); ++A)
            {
                for (int32 B = A + 1; B < Placed.Num(); ++B)
                {
                    TestFalse(*FString::Printf(TEXT("%s zero overlap: %s vs %s"),
                        VC.Name, Widgets[A].Name, Widgets[B].Name),
                        RectsOverlap(Placed[A], Placed[B]));
                }
            }
        }
    }

    // =========================================================================
    // 5. Pause Summary, Inline Restart Confirm, Race Results Sectors/Steward & V3 Purge
    // =========================================================================
    {
        TourLoc::SetLanguage(ETourLanguage::English);
        FPauseRaceSummaryInput PIn;
        PIn.CurrentLap = 2; PIn.TotalLaps = 3; PIn.bMultiCar = true; PIn.Rank = 2; PIn.TotalCars = 8;
        PIn.BestLapS = 118.412; PIn.bHasDamage = false;
        const FPauseRaceSummaryView SumEn = EvaluatePauseRaceSummary(PIn);
        TestEqual(TEXT("EN Pause summary Lap"), SumEn.LapText, FString(TEXT("LAP 2/3")));
        TestEqual(TEXT("EN Pause summary Rank"), SumEn.RankText, FString(TEXT("P2 / 8")));
        TestEqual(TEXT("EN Pause summary Best"), SumEn.BestLapText, FString(TEXT("BEST 1:58.412")));
        TestEqual(TEXT("EN Pause summary Damage OK"), SumEn.DamageText, FString(TEXT("OK")));

        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        PIn.bHasDamage = true; PIn.bDamageCritical = true;
        const FPauseRaceSummaryView SumZh = EvaluatePauseRaceSummary(PIn);
        TestTrue(TEXT("ZH Pause summary Lap localized"), ContainsCjk(SumZh.LapText));
        TestTrue(TEXT("ZH Pause summary Best localized"), ContainsCjk(SumZh.BestLapText));
        TestTrue(TEXT("ZH Pause summary Damage localized"), ContainsCjk(SumZh.DamageText));
        TestTrue(TEXT("ZH Restart confirm label localized"), ContainsCjk(TourPauseMenu::RestartConfirmLabel()));

        // Inline Restart confirmation state resets cleanly on MoveSelection / SetSelection / Open / Close.
        TourPauseMenu::FState PState;
        PState.Open(10);
        PState.SetSelection(int32(TourPauseMenu::EOption::Restart));
        PState.bRestartConfirmPending = true;
        PState.MoveSelection(1);
        TestFalse(TEXT("Moving away from Restart cancels inline confirm"), PState.bRestartConfirmPending);
        PState.SetSelection(int32(TourPauseMenu::EOption::Restart));
        PState.bRestartConfirmPending = true;
        PState.CancelRestartConfirm();
        TestFalse(TEXT("CancelRestartConfirm clears confirm flag"), PState.bRestartConfirmPending);

        // Race Results best sectors & steward breakdown (EN & zh-CN).
        TourLoc::SetLanguage(ETourLanguage::English);
        const double Sectors[3] = {36.412, 48.205, 38.495};
        const FString SecEn = FormatRaceResultsBestSectorsLine(Sectors);
        TestTrue(TEXT("EN Best Sectors includes S1/S2/S3"),
            SecEn.Contains(TEXT("S1 36.412")) && SecEn.Contains(TEXT("S2 48.205")) && SecEn.Contains(TEXT("S3 38.495")));

        TourRaceRules::FCarPenaltyLedger Ledger;
        TestTrue(TEXT("Clean ledger produces Clean summary"),
            EvaluateRaceResultsStewardSummary(&Ledger, nullptr).bClean);
        Ledger.WarningCount = 4;
        Ledger.PenaltyCount = 1;
        Ledger.SevereCutCount = 1;
        Ledger.TotalPenaltyS = 8.0;
        const FRaceResultsStewardSummary PenEn = EvaluateRaceResultsStewardSummary(&Ledger, nullptr);
        TestTrue(TEXT("Penalty ledger details corner cut, warnings and +8.0s"),
            !PenEn.bClean && PenEn.bHasPenalty
            && PenEn.SummaryText.Contains(TEXT("CORNER CUT"))
            && PenEn.SummaryText.Contains(TEXT("+8.0s")));

        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TestTrue(TEXT("ZH Best Sectors localized"), ContainsCjk(FormatRaceResultsBestSectorsLine(Sectors)));
        TestTrue(TEXT("ZH Steward summary localized"), ContainsCjk(EvaluateRaceResultsStewardSummary(&Ledger, nullptr).SummaryText));

        // Verify source hygiene: Pause & RaceResults code purged of V3 HudFocus/HudIce/BoldItalic/10.f pills.
        FString PauseSrc, ResultsSrc;
        TestTrue(TEXT("Read TourSlatePauseMenu.cpp"),
            FFileHelper::LoadFileToString(PauseSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourSlatePauseMenu.cpp"))));
        TestTrue(TEXT("Read TourSlateRaceResults.cpp"),
            FFileHelper::LoadFileToString(ResultsSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourSlateRaceResults.cpp"))));
        auto StripLineComments = [](const FString& In) -> FString
        {
            TArray<FString> Lines;
            In.ParseIntoArrayLines(Lines, false);
            FString Out;
            for (const FString& L : Lines)
            {
                const int32 Cmt = L.Find(TEXT("//"));
                Out += (Cmt != INDEX_NONE) ? L.Left(Cmt) : L;
                Out += TEXT("\n");
            }
            return Out;
        };
        const FString PauseCode = StripLineComments(PauseSrc);
        const FString ResultsCode = StripLineComments(ResultsSrc);
        TestFalse(TEXT("PauseMenu code purged HudFocus"), PauseCode.Contains(TEXT("HudFocus")));
        TestFalse(TEXT("PauseMenu code purged HudIce"), PauseCode.Contains(TEXT("HudIce")));
        TestFalse(TEXT("PauseMenu code purged BoldItalic"), PauseCode.Contains(TEXT("BoldItalic")));
        TestFalse(TEXT("RaceResults code purged HudFocus"), ResultsCode.Contains(TEXT("HudFocus")));
        TestFalse(TEXT("RaceResults code purged HudIce"), ResultsCode.Contains(TEXT("HudIce")));
        TestFalse(TEXT("RaceResults code purged BoldItalic"), ResultsCode.Contains(TEXT("BoldItalic")));
        TestFalse(TEXT("RaceResults code purged 10.f rounded pill buttons"),
            ResultsCode.Contains(TEXT("BoxF(")) && ResultsCode.Contains(TEXT("FillCol, 10.f")));
    }

    // =========================================================================
    // 6. Settings Slider Direct Click-to-Set Mapping
    // =========================================================================
    {
        constexpr float BarX = 500.f;
        constexpr float BarW = 148.f;
        TestTrue(TEXT("Slider click at 0% maps to Min"),
            FMath::IsNearlyEqual(ComputeSliderTargetValueFromClick(BarX, BarX, BarW, 0.0, 100.0), 0.0, 1.e-4));
        TestTrue(TEXT("Slider click at 25% maps to 25"),
            FMath::IsNearlyEqual(ComputeSliderTargetValueFromClick(BarX + BarW * 0.25f, BarX, BarW, 0.0, 100.0), 25.0, 1.e-4));
        TestTrue(TEXT("Slider click at 75% maps to 75"),
            FMath::IsNearlyEqual(ComputeSliderTargetValueFromClick(BarX + BarW * 0.75f, BarX, BarW, 0.0, 100.0), 75.0, 1.e-4));
        TestTrue(TEXT("Slider click at 100% maps to Max"),
            FMath::IsNearlyEqual(ComputeSliderTargetValueFromClick(BarX + BarW, BarX, BarW, 0.0, 100.0), 100.0, 1.e-4));
        TestTrue(TEXT("Slider click beyond right clamps to Max"),
            FMath::IsNearlyEqual(ComputeSliderTargetValueFromClick(BarX + BarW + 30.f, BarX, BarW, 0.0, 100.0), 100.0, 1.e-4));
    }

    return true;
}

#endif
