#include "TourDisplayInternal.h"
#include "TourDisplayRadar.h"
#include "TourHudPanel.h"
#include "TourSlateInvalidation.h"
#include "../TourDisplay.h"
#include "../TourRaceSession.h"
#include "../Menu/TourLocalization.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include <limits>

namespace TourHud23TestDetail
{
    bool ContainsCjk(const FString& Text)
    {
        for (TCHAR Ch : Text)
        {
            const uint32 Code = static_cast<uint32>(Ch);
            if ((Code >= 0x4E00u && Code <= 0x9FFFu)
                || (Code >= 0x3400u && Code <= 0x4DBFu)
                || (Code >= 0x3000u && Code <= 0x303Fu)
                || (Code >= 0xFF00u && Code <= 0xFFEFu))
            {
                return true;
            }
        }
        return false;
    }

    struct FScopedLangGuard
    {
        ETourLanguage Prev;
        explicit FScopedLangGuard(ETourLanguage NewLang)
            : Prev(TourLoc::GetLanguage())
        {
            TourLoc::SetLanguage(NewLang);
        }
        ~FScopedLangGuard()
        {
            TourLoc::SetLanguage(Prev);
        }
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud23Wave23ATest, "UnrealTour.Display.Hud23Wave23A",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud23Wave23ATest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud23TestDetail::ContainsCjk;

    TourHud23TestDetail::FScopedLangGuard ZhGuard(ETourLanguage::SimplifiedChinese);

    // 1. Unfocused AI lightweight sector-split tracking (0 heap alloc, feeds SessionBestSectorS & Spectate).
    {
        constexpr double TrackLenCm = 300000.0; // 3000 m
        FTourTelemetry AiTel;
        FTourTelemetry PlayerTel;
        TourDrive::FLap AiLap;
        TourDrive::FLap PlayerLap;

        // Faster unfocused AI completes 1 full lap in 54.0 s (0.090 s/step * 600 steps) via lightweight mode.
        for (int32 I = 1; I <= 600; ++I)
        {
            AiLap.Advance(0.090, (I % 600) * 500.0, TrackLenCm, true);
            AiTel.UpdateSplit(AiLap, TrackLenCm, /*bLightweightSectorOnly=*/true);
        }
        // Slower focused player completes 1 full lap in 60.0 s (0.100 s/step * 600 steps) via full mode.
        for (int32 I = 1; I <= 600; ++I)
        {
            PlayerLap.Advance(0.100, (I % 600) * 500.0, TrackLenCm, true);
            PlayerTel.UpdateSplit(PlayerLap, TrackLenCm, /*bLightweightSectorOnly=*/false);
        }

        const FContinuousDeltaSnapshot AiSnap = GetContinuousDeltaSnapshot(AiTel);
        const FContinuousDeltaSnapshot PlayerSnap = GetContinuousDeltaSnapshot(PlayerTel);

        TestTrue(TEXT("Unfocused AI lightweight split populates ReferenceLapS (~54 s)"),
            AiSnap.bHasReference && FMath::IsNearlyEqual(AiSnap.ReferenceLapS, 54.0, 0.25));
        TestTrue(TEXT("Unfocused AI lightweight split populates BestSectorS[0..2]"),
            AiSnap.BestSectorS[0] > 10.0 && AiSnap.BestSectorS[1] > 10.0 && AiSnap.BestSectorS[2] > 10.0);
        TestTrue(TEXT("Unfocused AI BestSectorS[0] faster than Player BestSectorS[0]"),
            AiSnap.BestSectorS[0] < PlayerSnap.BestSectorS[0]);
        TestFalse(TEXT("Unfocused AI lightweight path skips per-tick Delta calculation"),
            AiTel.Delta.IsSet());

        // Feed both into SessionBestSectorS tracker: faster unfocused AI MUST deny slower player purple S1..S3.
        TourRace::FLiveRaceAwarenessTracker Tracker;
        TourRace::UpdateSessionBestSectors(Tracker, /*CarIndex=*/1, AiSnap.BestSectorS);
        TourRace::UpdateSessionBestSectors(Tracker, /*CarIndex=*/0, PlayerSnap.BestSectorS);

        for (int32 S = 0; S < 3; ++S)
        {
            TestEqual(*FString::Printf(TEXT("SessionBestSectorCarIndex[%d] belongs to faster unfocused AI (1)"), S),
                Tracker.SessionBestSectorCarIndex[S], 1);
            TestTrue(*FString::Printf(TEXT("SessionBestSectorS[%d] matches AI best sector"), S),
                FMath::IsNearlyEqual(Tracker.SessionBestSectorS[S], AiSnap.BestSectorS[S], 1.e-4));
        }

        // Now player runs S1 on Lap 2 at 19.0 s (PB vs 20.0 s, but slower than AI 18.0 s) -> Green PersonalBest, NOT Purple.
        for (int32 I = 1; I <= 210; ++I)
        {
            PlayerLap.Advance(0.095, I * 500.0, TrackLenCm, true);
            PlayerTel.UpdateSplit(PlayerLap, TrackLenCm, false);
        }
        const FContinuousDeltaSnapshot PlayerLap2 = GetContinuousDeltaSnapshot(PlayerTel);
        TourRace::UpdateSessionBestSectors(Tracker, /*CarIndex=*/0, PlayerLap2.BestSectorS);
        ESectorPaceState PlayerPace[3] = {};
        EvaluateFocusSectorPaceStates(2, PlayerLap2, Tracker.SessionBestSectorS, PlayerPace);
        TestEqual(TEXT("Player S1 PB slower than unfocused AI S1 is PersonalBest (green), NOT SessionBest (purple)"),
            PlayerPace[0], ESectorPaceState::PersonalBest);

        // Spectate focus switch onto AI immediately inherits warm Reference & computes live Delta on first focused tick.
        AiLap.Advance(0.088, 500.0, TrackLenCm, true);
        AiTel.UpdateSplit(AiLap, TrackLenCm, /*bLightweightSectorOnly=*/false);
        TestTrue(TEXT("Spectate focus switch onto AI immediately produces valid live Delta"), AiTel.Delta.IsSet());
        const FContinuousDeltaSnapshot AiFocusedSnap = GetContinuousDeltaSnapshot(AiTel);
        TestTrue(TEXT("Spectate focus switch retains warm ReferenceLapS and PredictedLapS"),
            AiFocusedSnap.bHasReference && AiFocusedSnap.bDeltaValid && AiFocusedSnap.PredictedLapS > 30.0);
    }

    // 2. Complete FSlowHudDirtyKey coverage & hash sensitivity for Perf 2.3B invalidation safety.
    {
        FSlowHudDirtyKey Base;
        Base.TrackId = 2;
        Base.StandingsCount = 8;
        Base.FocusCarIndex = 0;
        Base.WeatherState = 1;
        Base.WeatherWetnessPct = 35;
        Base.WeatherForecastState = 2;
        Base.WeatherWaterDepthTenthsMm = 14;
        Base.WindHeadingDeg = 120;
        Base.VisibilityFlagsMask = 0x00;
        Base.MfdContentSignature = 0x1122334455667788ull;
        Base.PerfDetailedSignature = 0x8877665544332211ull;

        const uint64 BaseHash = Base.ComputeHash();
        FSlowHudDirtyKey Copy = Base;
        TestTrue(TEXT("Identical FSlowHudDirtyKey equals and hashes identically"), Base == Copy && BaseHash == Copy.ComputeHash());

        auto ExpectDirty = [&](const TCHAR* Name, auto Mutator)
        {
            FSlowHudDirtyKey K = Base;
            Mutator(K);
            TestTrue(Name, K != Base && K.ComputeHash() != BaseHash);
        };

        ExpectDirty(TEXT("WeatherWetnessPct dirties FSlowHudDirtyKey"), [](FSlowHudDirtyKey& K) { K.WeatherWetnessPct = 36; });
        ExpectDirty(TEXT("WeatherForecastState dirties FSlowHudDirtyKey"), [](FSlowHudDirtyKey& K) { K.WeatherForecastState = 3; });
        ExpectDirty(TEXT("WeatherWaterDepthTenthsMm dirties FSlowHudDirtyKey"), [](FSlowHudDirtyKey& K) { K.WeatherWaterDepthTenthsMm = 15; });
        ExpectDirty(TEXT("WindHeadingDeg dirties FSlowHudDirtyKey"), [](FSlowHudDirtyKey& K) { K.WindHeadingDeg = 125; });
        ExpectDirty(TEXT("VisibilityFlagsMask (modal/grid-hold/inspect) dirties FSlowHudDirtyKey"),
            [](FSlowHudDirtyKey& K) { K.VisibilityFlagsMask |= 0x01; });
        ExpectDirty(TEXT("MfdContentSignature (MFD Pages 2/3/4) dirties FSlowHudDirtyKey"),
            [](FSlowHudDirtyKey& K) { K.MfdContentSignature ^= 0x10ull; });
        ExpectDirty(TEXT("PerfDetailedSignature (F3 Detailed) dirties FSlowHudDirtyKey"),
            [](FSlowHudDirtyKey& K) { K.PerfDetailedSignature ^= 0x20ull; });
    }

    // 3. Zero-alloc radar gradient evaluator parity (normalized [0..1] 2-stop Horizontal & 3-stop Vertical).
    {
        const FSlateGradientStop HStops[2] = {
            FSlateGradientStop(FVector2D(0.0, 0.0), FLinearColor(1.f, 0.f, 0.f, 0.0f)),
            FSlateGradientStop(FVector2D(1.0, 0.0), FLinearColor(1.f, 0.f, 0.f, 0.8f)),
        };
        const C H0 = FPanel::EvaluateGradientStopColor(MakeArrayView(HStops), Orient_Horizontal, 0.0f);
        const C HMid = FPanel::EvaluateGradientStopColor(MakeArrayView(HStops), Orient_Horizontal, 0.5f);
        const C H1 = FPanel::EvaluateGradientStopColor(MakeArrayView(HStops), Orient_Horizontal, 1.0f);
        TestTrue(TEXT("Horizontal gradient start alpha == 0.0"), FMath::IsNearlyEqual(H0.A, 0.0f, 1.e-4f));
        TestTrue(TEXT("Horizontal gradient midpoint alpha == 0.4"), FMath::IsNearlyEqual(HMid.A, 0.4f, 1.e-4f));
        TestTrue(TEXT("Horizontal gradient end alpha == 0.8"), FMath::IsNearlyEqual(H1.A, 0.8f, 1.e-4f));

        const FSlateGradientStop VStops[3] = {
            FSlateGradientStop(FVector2D(0.0, 0.0), FLinearColor(0.2f, 0.4f, 0.8f, 0.0f)),
            FSlateGradientStop(FVector2D(0.0, 0.4), FLinearColor(0.2f, 0.4f, 0.8f, 1.0f)),
            FSlateGradientStop(FVector2D(0.0, 1.0), FLinearColor(0.2f, 0.4f, 0.8f, 0.0f)),
        };
        const C VQuarter = FPanel::EvaluateGradientStopColor(MakeArrayView(VStops), Orient_Vertical, 0.2f);
        const C VPeak = FPanel::EvaluateGradientStopColor(MakeArrayView(VStops), Orient_Vertical, 0.4f);
        const C VTail = FPanel::EvaluateGradientStopColor(MakeArrayView(VStops), Orient_Vertical, 0.7f);
        TestTrue(TEXT("Vertical 3-stop rising midpoint alpha == 0.5"), FMath::IsNearlyEqual(VQuarter.A, 0.5f, 1.e-4f));
        TestTrue(TEXT("Vertical 3-stop peak alpha == 1.0"), FMath::IsNearlyEqual(VPeak.A, 1.0f, 1.e-4f));
        TestTrue(TEXT("Vertical 3-stop falling midpoint alpha == 0.5"), FMath::IsNearlyEqual(VTail.A, 0.5f, 1.e-4f));
        TestTrue(TEXT("Vertical 3-stop clamps past end cleanly"),
            FMath::IsNearlyEqual(FPanel::EvaluateGradientStopColor(MakeArrayView(VStops), Orient_Vertical, 1.4f).A, 0.0f, 1.e-4f));
    }

    // 4. MFD Page 2 strict > 0.08 hydroplane parity & unified brake fade (< 0.95) + Front/Rear rotor heat parity.
    {
        FTourTelemetry Tel;
        Tel.bHasValidSample = true;
        Tel.SampleStaleS = 0.016;
        // Exact 0.08 boundary MUST be hidden; 0.0800001 MUST show; invalid flag suppresses even 0.50.
        Tel.TireDisplay[0].HydroplaneFactor = 0.08;
        Tel.TireDisplay[0].bHydroplaneValid = true;
        Tel.TireDisplay[1].HydroplaneFactor = 0.0800001;
        Tel.TireDisplay[1].bHydroplaneValid = true;
        Tel.TireDisplay[2].HydroplaneFactor = 0.50;
        Tel.TireDisplay[2].bHydroplaneValid = false;
        Tel.TireDisplay[3].HydroplaneFactor = 0.03;
        Tel.TireDisplay[3].bHydroplaneValid = true;

        Tel.BrakeDiscFrontC = 632.0;
        Tel.bBrakeDiscFrontValid = true;
        Tel.BrakeDiscRearC = 514.0;
        Tel.bBrakeDiscRearValid = false; // Invalid rear -> must show R — and secondary color
        Tel.BrakePadFrontC = 410.0;
        Tel.BrakeFluidC = 145.0;
        Tel.BrakeFadeMin = 0.95; // At boundary 0.95 -> NOT FADE (strictly < 0.95)
        Tel.UpdateBrakeHeatHysteresis(false);

        const FMfdTyresBrakesView V1 = EvaluateMfdTyresBrakesView(Tel);
        TestFalse(TEXT("MFD Page 2 hides exact 0.08 hydroplane (strict > 0.08 parity)"), V1.Corners[0].bAquaplaning);
        TestTrue(TEXT("MFD Page 2 shows 0.0800001 hydroplane"), V1.Corners[1].bAquaplaning);
        TestFalse(TEXT("MFD Page 2 suppresses invalid hydroplane flag even at 0.50"), V1.Corners[2].bAquaplaning);
        TestFalse(TEXT("MFD Page 2 hides 0.03 hydroplane"), V1.Corners[3].bAquaplaning);
        TestEqual(TEXT("MFD Page 2 Front disc text formatted as F 632°"), V1.DiscTempText, FString(TEXT("F 632\u00B0")));
        TestEqual(TEXT("MFD Page 2 Front 632 C colored Critical"), V1.DiscColor, RaceHud::Critical);
        TestFalse(TEXT("MFD Page 2 invalid rear reports bRearDiscValid=false"), V1.bRearDiscValid);
        TestEqual(TEXT("MFD Page 2 invalid rear formatted as R —"), V1.RearDiscTempText, FString(TEXT("R \u2014")));
        TestEqual(TEXT("MFD Page 2 invalid rear colored Secondary"), V1.RearDiscColor, RaceHud::Secondary);
        TestEqual(TEXT("MFD Page 2 Front 632 C with Fade=0.95 reports HOT (Critical)"), V1.BrakeStatusText, FString(TEXT("HOT")));
        TestEqual(TEXT("MFD Page 2 HOT status colored Critical"), V1.BrakeStatusColor, RaceHud::Critical);

        // Enable valid Rear 514 C (Amber) and drop Front to 410 C (Cool): status should be HOT (FocusAmber) driven by rear!
        Tel.BrakeDiscFrontC = 410.0;
        Tel.bBrakeDiscRearValid = true;
        Tel.BrakeHeatFrontState = ETourBrakeHeatCueState::Cool;
        Tel.BrakeHeatRearState = ETourBrakeHeatCueState::Cool;
        Tel.UpdateBrakeHeatHysteresis(false);
        const FMfdTyresBrakesView V2 = EvaluateMfdTyresBrakesView(Tel);
        TestTrue(TEXT("MFD Page 2 valid rear reports bRearDiscValid=true"), V2.bRearDiscValid);
        TestEqual(TEXT("MFD Page 2 valid rear formatted as R 514°"), V2.RearDiscTempText, FString(TEXT("R 514\u00B0")));
        TestEqual(TEXT("MFD Page 2 Rear 514 C colored FocusAmber"), V2.RearDiscColor, RaceHud::FocusAmber);
        TestEqual(TEXT("MFD Page 2 Front 410 C colored Primary"), V2.DiscColor, RaceHud::Primary);
        TestEqual(TEXT("MFD Page 2 Rear Amber alone elevates status to HOT Amber"), V2.BrakeStatusText, FString(TEXT("HOT")));
        TestEqual(TEXT("MFD Page 2 Rear Amber status colored FocusAmber"), V2.BrakeStatusColor, RaceHud::FocusAmber);

        // Drop Fade to 0.94 (< 0.95 unified threshold) -> FADE Critical (matches TopCenter BRAKE FADE alert).
        Tel.BrakeFadeMin = 0.94;
        const FMfdTyresBrakesView V3 = EvaluateMfdTyresBrakesView(Tel);
        TestEqual(TEXT("MFD Page 2 Fade 0.94 (< 0.95) reports FADE"), V3.BrakeStatusText, FString(TEXT("FADE")));
        TestEqual(TEXT("MFD Page 2 FADE colored Critical"), V3.BrakeStatusColor, RaceHud::Critical);
        TestFalse(TEXT("MFD Page 2 texts zero CJK under zh-CN"),
            ContainsCjk(V3.DiscTempText) || ContainsCjk(V3.RearDiscTempText)
            || ContainsCjk(V3.PadTempText) || ContainsCjk(V3.FluidTempText)
            || ContainsCjk(V3.BrakeStatusText) || ContainsCjk(V3.AquaStatusText));
    }

    // 5. Standing-start post-lights-out low-speed straight-launch radar desensitization.
    {
        using namespace TourRadar;
        TestTrue(TEXT("Suppressed at 0.5 s post-launch, 15 km/h, 0 deg steer"),
            IsLaunchRadarSuppressed(/*bStandingStartEnabled=*/true, 0.5, 15.0, 0.0));
        TestTrue(TEXT("Suppressed at 1.2 s post-launch, 45 km/h, 3 deg straight launch (within 1.5 s window)"),
            IsLaunchRadarSuppressed(true, 1.2, 45.0, 3.0));
        TestFalse(TEXT("Wakes immediately on lateral chop (14 deg steer) at 0.8 s, 35 km/h"),
            IsLaunchRadarSuppressed(true, 0.8, 35.0, 14.0));
        TestTrue(TEXT("Still suppressed at 0.8 s, 10 km/h (< 25 km/h) even with wheel wiggle"),
            IsLaunchRadarSuppressed(true, 0.8, 10.0, 14.0));
        TestFalse(TEXT("Wakes unconditionally at 1.5 s even if car is stalled at 0 km/h"),
            IsLaunchRadarSuppressed(true, 1.5, 0.0, 0.0));
        TestFalse(TEXT("Never suppressed when standing start is disabled (rolling / hotlap)"),
            IsLaunchRadarSuppressed(false, 0.4, 10.0, 0.0));

        // End-to-end ShouldUpdateProximityRadar gate check.
        TestFalse(TEXT("ShouldUpdateProximityRadar suppresses straight standing-start launch at t=0.6 s"),
            ShouldUpdateProximityRadar(
                false, true, true, false, false, false, false, false, false, true, true,
                false, false, false,
                /*bStandingStartEnabled=*/true, /*RaceElapsedS=*/0.6, /*FocusSpeedKph=*/18.0, /*AbsSteerDeg=*/2.0));
        TestTrue(TEXT("ShouldUpdateProximityRadar enables immediately at t=1.6 s post-launch"),
            ShouldUpdateProximityRadar(
                false, true, true, false, false, false, false, false, false, true, true,
                false, false, false,
                true, 1.6, 80.0, 2.0));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud23Wave23BTest, "UnrealTour.Display.Hud23Wave23B",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud23Wave23BTest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using namespace TourSettings;
    using TourHud23TestDetail::ContainsCjk;

    TourHud23TestDetail::FScopedLangGuard LangGuard(ETourLanguage::English);

    // 1. HUD Profile visibility matrix (Full / Minimal / Off) + PerfOverlay snap + FSlowHudDirtyKey sensitivity.
    {
        const FHudProfileVisibility Full = EvaluateHudProfileVisibility(EHudProfile::Full);
        TestTrue(TEXT("Full shows DrivingStrip, Alerts, Radar, StartLights"),
            Full.bShowDrivingStrip && Full.bShowPriorityAlerts && Full.bShowProximityRadar && Full.bShowStartLights);
        TestTrue(TEXT("Full shows Standings, Timing, Minimap, DeltaBar, PinnedMfd, Broadcast"),
            Full.bShowStandings && Full.bShowTimingHeader && Full.bShowMinimap && Full.bShowDeltaBar
            && Full.bShowPinnedMfd && Full.bShowTransientMfdPopup && Full.bShowSpectateBroadcast);

        const FHudProfileVisibility Min = EvaluateHudProfileVisibility(EHudProfile::Minimal);
        TestTrue(TEXT("Minimal retains DrivingStrip, PriorityAlerts, ProximityRadar, StartLights, TransientMfdPopup"),
            Min.bShowDrivingStrip && Min.bShowPriorityAlerts && Min.bShowProximityRadar
            && Min.bShowStartLights && Min.bShowTransientMfdPopup);
        TestFalse(TEXT("Minimal hides Standings, TimingHeader, Minimap, DeltaBar, PinnedMfd"),
            Min.bShowStandings || Min.bShowTimingHeader || Min.bShowMinimap
            || Min.bShowDeltaBar || Min.bShowPinnedMfd);

        const FHudProfileVisibility Off = EvaluateHudProfileVisibility(EHudProfile::Off);
        TestTrue(TEXT("Off keeps StartLights"), Off.bShowStartLights);
        TestFalse(TEXT("Off hides all driving HUD panels"),
            Off.bShowDrivingStrip || Off.bShowPriorityAlerts || Off.bShowProximityRadar
            || Off.bShowStandings || Off.bShowTimingHeader || Off.bShowMinimap
            || Off.bShowDeltaBar || Off.bShowPinnedMfd || Off.bShowTransientMfdPopup || Off.bShowSpectateBroadcast);

        // In Minimal mode, PerfOverlay docks neatly at LeftRailTopY when Standings is hidden.
        const FTourPerfOverlayRect PerfFull = ComputePerfOverlayRect(
            SafeFrameW, SafeFrameH, EPerfOverlayMode::Compact,
            Full.bShowStandings, /*bMultiCar=*/true, false, false, false, 8, false);
        const FTourPerfOverlayRect PerfMin = ComputePerfOverlayRect(
            SafeFrameW, SafeFrameH, EPerfOverlayMode::Compact,
            Min.bShowStandings, /*bMultiCar=*/true, false, false, false, 8, false);
        TestTrue(TEXT("Full multi-car PerfOverlay sits below Standings"), PerfFull.bVisible && PerfFull.Y > LeftRailTopY + 100.f);
        TestTrue(TEXT("Minimal multi-car PerfOverlay snaps cleanly to LeftRailTopY"),
            PerfMin.bVisible && FMath::IsNearlyEqual(PerfMin.Y, LeftRailTopY, 0.01f));

        // FSlowHudDirtyKey invalidates cleanly on HudProfile switch (Full <-> Minimal <-> Off).
        FSlowHudDirtyKey KeyFull;
        KeyFull.HudProfile = uint8(EHudProfile::Full);
        FSlowHudDirtyKey KeyMin = KeyFull;
        KeyMin.HudProfile = uint8(EHudProfile::Minimal);
        FSlowHudDirtyKey KeyOff = KeyFull;
        KeyOff.HudProfile = uint8(EHudProfile::Off);
        TestTrue(TEXT("FSlowHudDirtyKey distinguishes Full vs Minimal"),
            KeyFull != KeyMin && KeyFull.ComputeHash() != KeyMin.ComputeHash());
        TestTrue(TEXT("FSlowHudDirtyKey distinguishes Minimal vs Off"),
            KeyMin != KeyOff && KeyMin.ComputeHash() != KeyOff.ComputeHash());
    }

    // 2. UserSettings.ini round-trip, legacy HUD=On/Off migration, MfdPinnedPage persistence & CLI overrides.
    {
        const FString Dir = FPaths::ProjectSavedDir() / TEXT("Settings/Tests");
        IFileManager::Get().MakeDirectory(*Dir, true);
        const FString Path = Dir / TEXT("Hud23BSettingsTest.ini");
        IFileManager::Get().Delete(*Path, false, true, true);

        FTourSettings Custom;
        ResetToDefaults(Custom);
        Custom.SetHudProfile(EHudProfile::Minimal);
        Custom.MfdPinnedPage = uint8(EMfdPage::Relative);
        Custom.StandingsGapMode = 1;
        Custom.bSpectateBroadcastHud = false;
        Custom.HudSafeZoneMarginPct = 0.14;

        FString Err;
        TestTrue(TEXT("Save Wave 2.3B settings"), SaveToFile(Custom, Path, &Err) && Err.IsEmpty());
        FString Content;
        TestTrue(TEXT("Read saved Wave 2.3B INI"), FFileHelper::LoadFileToString(Content, *Path));
        TestTrue(TEXT("INI writes Hud=minimal, MfdPinnedPage=relative, StandingsGapMode=int, SpectateBroadcastHud=0"),
            Content.Contains(TEXT("Hud=minimal"))
            && Content.Contains(TEXT("MfdPinnedPage=relative"))
            && Content.Contains(TEXT("StandingsGapMode=int"))
            && Content.Contains(TEXT("SpectateBroadcastHud=0")));

        FTourSettings Loaded;
        ResetToDefaults(Loaded);
        TestTrue(TEXT("Load Wave 2.3B settings without warnings"), LoadFromFile(Loaded, Path, &Err) && Err.IsEmpty());
        TestEqual(TEXT("Loaded HudProfile is Minimal"), Loaded.HudProfile, EHudProfile::Minimal);
        TestTrue(TEXT("Loaded bHud mirror stays true for Minimal"), Loaded.bHud);
        TestEqual(TEXT("Loaded MfdPinnedPage is Relative (3)"), Loaded.MfdPinnedPage, uint8(EMfdPage::Relative));
        TestEqual(TEXT("Loaded StandingsGapMode is INT (1)"), Loaded.StandingsGapMode, uint8(1));
        TestFalse(TEXT("Loaded bSpectateBroadcastHud is false"), Loaded.bSpectateBroadcastHud);

        // Legacy HUD=1 / HUD=0 / HUD=On / HUD=Off + legacy true/false SpectateBroadcastHud migration.
        const FString LegacyOffPath = Dir / TEXT("Hud23BLegacyOff.ini");
        FFileHelper::SaveStringToFile(
            FString(TEXT("[Display]\r\nHud=0\r\nSpectateBroadcastHud=false\r\nStandingsGapMode=int\r\n")),
            *LegacyOffPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        FTourSettings LegOff;
        ResetToDefaults(LegOff);
        TestTrue(TEXT("Legacy Hud=0 loads with 0 warnings"), LoadFromFile(LegOff, LegacyOffPath, &Err) && Err.IsEmpty());
        TestEqual(TEXT("Legacy Hud=0 migrates to EHudProfile::Off"), LegOff.HudProfile, EHudProfile::Off);
        TestFalse(TEXT("Legacy Hud=0 sets bHud=false"), LegOff.bHud);
        TestFalse(TEXT("Legacy SpectateBroadcastHud=false loads"), LegOff.bSpectateBroadcastHud);
        TestEqual(TEXT("Legacy StandingsGapMode=int loads"), LegOff.StandingsGapMode, uint8(1));

        const FString LegacyOnPath = Dir / TEXT("Hud23BLegacyOn.ini");
        FFileHelper::SaveStringToFile(
            FString(TEXT("[Display]\r\nHud=On\r\nMfdPinnedPage=stint\r\n")),
            *LegacyOnPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        FTourSettings LegOn;
        ResetToDefaults(LegOn);
        LegOn.SetHudProfile(EHudProfile::Off);
        TestTrue(TEXT("Legacy Hud=On loads with 0 warnings"), LoadFromFile(LegOn, LegacyOnPath, &Err) && Err.IsEmpty());
        TestEqual(TEXT("Legacy Hud=On migrates to EHudProfile::Full"), LegOn.HudProfile, EHudProfile::Full);
        TestTrue(TEXT("Legacy Hud=On sets bHud=true"), LegOn.bHud);
        TestEqual(TEXT("MfdPinnedPage=stint loads as Stint (4)"), LegOn.MfdPinnedPage, uint8(EMfdPage::Stint));

        // CLI override -TourHudProfile=minimal.
        FTourSettings Defaults;
        ResetToDefaults(Defaults);
        const FCliOverrides Cli = ParseCommandLine(TEXT("-TourHudProfile=minimal -TourHudSafeZone=12"));
        const FTourSettings Resolved = Resolve(Defaults, Defaults, Cli);
        TestEqual(TEXT("CLI -TourHudProfile=minimal resolves Minimal"), Resolved.HudProfile, EHudProfile::Minimal);
        TestTrue(TEXT("CLI -TourHudProfile=minimal keeps bHud=true"), Resolved.bHud);
        TestTrue(TEXT("CLI -TourHudSafeZone=12 resolves 0.12"), FMath::IsNearlyEqual(Resolved.HudSafeZoneMarginPct, 0.12, 1.e-4));

        IFileManager::Get().Delete(*Path, false, true, true);
        IFileManager::Get().Delete(*LegacyOffPath, false, true, true);
        IFileManager::Get().Delete(*LegacyOnPath, false, true, true);
    }

    // 3. F1 Settings exposure (EN + zh-CN bilingual), honest Ultrawide HUD Inset semantics & zero overlap.
    {
        const ESettingId ExposedIds[] = {
            ESettingId::Hud,
            ESettingId::HudSafeZoneMarginPct,
            ESettingId::StandingsGapMode,
            ESettingId::SpectateBroadcastHud
        };
        for (ESettingId Id : ExposedIds)
        {
            const FOptionDef* Def = FindOption(Id);
            TestNotNull(TEXT("Wave 2.3B setting descriptor exists"), Def);
            if (!Def) continue;
            TestEqual(TEXT("Wave 2.3B setting lives in Driving category"), Def->Category, ECategory::Driving);

            TourLoc::SetLanguage(ETourLanguage::English);
            const FString EnLabel(OptionLabel(Id));
            const FString EnDesc(OptionDescription(Id));
            TestTrue(TEXT("EN label/description non-empty and 0 CJK"),
                !EnLabel.IsEmpty() && !EnDesc.IsEmpty() && !ContainsCjk(EnLabel) && !ContainsCjk(EnDesc));

            TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
            const FString ZhLabel(OptionLabel(Id));
            const FString ZhDesc(OptionDescription(Id));
            TestTrue(TEXT("ZH label/description non-empty, contains CJK, and differs from EN"),
                !ZhLabel.IsEmpty() && !ZhDesc.IsEmpty() && ContainsCjk(ZhLabel) && ContainsCjk(ZhDesc)
                && ZhLabel != EnLabel && ZhDesc != EnDesc);
        }

        // Honest Ultrawide HUD Inset semantics: 16:9 & 16:10 stay 0 px inset (preserving >=12 px Dock<->MFD clearance),
        // while 21:9 & 32:9 apply active SafeMarginDesignX with zero overlaps.
        TestFalse(TEXT("1080p 16:9 does not apply ultrawide inset"), IsUltrawideHudInsetActive(1920.f, 1080.f));
        TestFalse(TEXT("4K 16:9 does not apply ultrawide inset"), IsUltrawideHudInsetActive(3840.f, 2160.f));
        TestFalse(TEXT("16:10 does not apply ultrawide inset"), IsUltrawideHudInsetActive(1920.f, 1200.f));
        TestTrue(TEXT("21:9 2560x1080 activates ultrawide inset"), IsUltrawideHudInsetActive(2560.f, 1080.f));
        TestTrue(TEXT("32:9 3840x1080 activates ultrawide inset"), IsUltrawideHudInsetActive(3840.f, 1080.f));
        TestTrue(TEXT("1080p @ 20% slider stays at SafeMarginDesignX == 0 (no Radar<->MFD collision)"),
            FMath::IsNearlyZero(ResolveHudViewportLayout(1920.f, 1080.f, 0.20f).SafeMarginDesignX, 1.e-4f));
        TestTrue(TEXT("2560x1080 @ 20% slider applies 64 design px inset"),
            FMath::IsNearlyEqual(ResolveHudViewportLayout(2560.f, 1080.f, 0.20f).SafeMarginDesignX, 64.f, 0.01f));
    }

    // 4. Session-owned FTourHudRuntimeState isolation, Settings sync, ResetRun() & zero global mutable statics.
    {
        FTourHudRuntimeState SessionA;
        FTourHudRuntimeState SessionB;

        SessionA.SetMfdPinnedPage(EMfdPage::TyresBrakes);
        SessionA.SetStandingsGapMode(EStandingsGapMode::IntervalToAhead);
        SessionA.SetSpectateBroadcastHudEnabled(false);
        SessionA.BroadcastBattleState.bLatched = true;
        SessionA.BroadcastBattleState.Opacity = 0.85f;
        SessionA.BroadcastBattleState.LatchedDefCarIndex = 1;
        SessionA.BroadcastBattleState.LatchedAtkCarIndex = 2;
        TArray<TourRace::FCarStanding> LatchInitRows;
        LatchInitRows.SetNum(2);
        LatchInitRows[0].CarIndex = 0; LatchInitRows[0].Rank = 1; LatchInitRows[0].GapToLeaderS = 0.0;
        LatchInitRows[1].CarIndex = 1; LatchInitRows[1].Rank = 2; LatchInitRows[1].GapToLeaderS = 1.234;
        SessionA.StandingsLatch.Update(0.0, LatchInitRows, EStandingsGapMode::GapToLeader, false);

        // SessionB must remain completely unaffected by SessionA mutations.
        TestEqual(TEXT("SessionB MfdPinnedPage isolated"), SessionB.GetMfdPinnedPage(), EMfdPage::Off);
        TestEqual(TEXT("SessionB StandingsGapMode isolated"), SessionB.GetStandingsGapMode(), EStandingsGapMode::GapToLeader);
        TestTrue(TEXT("SessionB SpectateBroadcastHud isolated"), SessionB.IsSpectateBroadcastHudEnabled());
        TestFalse(TEXT("SessionB BroadcastBattleState isolated"), SessionB.BroadcastBattleState.bLatched);
        TestFalse(TEXT("SessionB StandingsLatch isolated"), SessionB.StandingsLatch.bHasLatchedSnapshot);

        // ResetRun() clears transient battle state and standings latch while preserving user preferences.
        SessionA.ResetRun();
        TestFalse(TEXT("ResetRun clears BroadcastBattleState latch"), SessionA.BroadcastBattleState.bLatched);
        TestTrue(TEXT("ResetRun zeros BroadcastBattleState opacity"), FMath::IsNearlyZero(SessionA.BroadcastBattleState.Opacity, 1.e-4f));
        TestFalse(TEXT("ResetRun clears StandingsLatch snapshot"), SessionA.StandingsLatch.bHasLatchedSnapshot);
        TestEqual(TEXT("ResetRun clears StandingsLatch rows"), SessionA.StandingsLatch.LatchedRows.Num(), 0);
        TestEqual(TEXT("ResetRun preserves MfdPinnedPage"), SessionA.GetMfdPinnedPage(), EMfdPage::TyresBrakes);
        TestEqual(TEXT("ResetRun preserves StandingsGapMode"), SessionA.GetStandingsGapMode(), EStandingsGapMode::IntervalToAhead);
        TestFalse(TEXT("ResetRun preserves SpectateBroadcastHud"), SessionA.IsSpectateBroadcastHudEnabled());

        // SyncFromSettings() applies persisted settings cleanly.
        FTourSettings Persisted;
        ResetToDefaults(Persisted);
        Persisted.MfdPinnedPage = uint8(EMfdPage::Stint);
        Persisted.StandingsGapMode = 1;
        Persisted.bSpectateBroadcastHud = false;
        SessionB.SyncFromSettings(Persisted);
        TestEqual(TEXT("SyncFromSettings sets MfdPinnedPage"), SessionB.GetMfdPinnedPage(), EMfdPage::Stint);
        TestEqual(TEXT("SyncFromSettings sets StandingsGapMode"), SessionB.GetStandingsGapMode(), EStandingsGapMode::IntervalToAhead);
        TestFalse(TEXT("SyncFromSettings sets SpectateBroadcastHud"), SessionB.IsSpectateBroadcastHudEnabled());

        // ResetAll() restores factory defaults.
        SessionB.ResetAll();
        TestEqual(TEXT("ResetAll restores MfdPinnedPage=Off"), SessionB.GetMfdPinnedPage(), EMfdPage::Off);
        TestEqual(TEXT("ResetAll restores StandingsGapMode=GapToLeader"), SessionB.GetStandingsGapMode(), EStandingsGapMode::GapToLeader);
        TestTrue(TEXT("ResetAll restores SpectateBroadcastHud=true"), SessionB.IsSpectateBroadcastHudEnabled());

        // Per-car FTourTelemetry ContinuousDelta isolation & ResetRun() cleanup.
        FTourTelemetry TelA;
        FTourTelemetry TelB;
        TourDrive::FLap LapA;
        constexpr double TrackLenCm = 300000.0;
        for (int32 I = 1; I <= 600; ++I)
        {
            LapA.Advance(0.100, (I % 600) * 500.0, TrackLenCm, true);
            TelA.UpdateSplit(LapA, TrackLenCm, false);
        }
        TestTrue(TEXT("TelA populated ContinuousDelta reference"), GetContinuousDeltaSnapshot(TelA).bHasReference);
        TestFalse(TEXT("TelB ContinuousDelta remains isolated"), GetContinuousDeltaSnapshot(TelB).bHasReference);
        TelA.ResetRun();
        TestFalse(TEXT("TelA ResetRun clears ContinuousDelta"), GetContinuousDeltaSnapshot(TelA).bHasReference);

        // Source guard: TourDisplayTelemetry.cpp is cleanly modularized into 5+1 domain TUs and
        // all 5 process-global mutable HUD statics are absent across all HUD TUs.
        TestFalse(TEXT("Monolithic TourDisplayTelemetry.cpp retired"),
            IFileManager::Get().FileExists(*(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourDisplayTelemetry.cpp"))));
        const TCHAR* SplitHudSources[] = {
            TEXT("Source/UnrealTour/HUD/TourTelemetryCore.cpp"),
            TEXT("Source/UnrealTour/HUD/TourHudLayoutContracts.cpp"),
            TEXT("Source/UnrealTour/HUD/TourHudMfdContracts.cpp"),
            TEXT("Source/UnrealTour/HUD/TourHudBroadcastContracts.cpp"),
            TEXT("Source/UnrealTour/HUD/TourHudDirtyKey.cpp"),
            TEXT("Source/UnrealTour/HUD/TourDisplayMfd.cpp"),
        };
        for (const TCHAR* RelPath : SplitHudSources)
        {
            FString SrcText;
            TestTrue(FString::Printf(TEXT("Read %s"), RelPath),
                FFileHelper::LoadFileToString(SrcText, *(FPaths::ProjectDir() / RelPath)));
            TestFalse(FString::Printf(TEXT("%s has no GMfdPinnedPage"), RelPath), SrcText.Contains(TEXT("GMfdPinnedPage")));
            TestFalse(FString::Printf(TEXT("%s has no GStandingsGapMode"), RelPath), SrcText.Contains(TEXT("GStandingsGapMode")));
            TestFalse(FString::Printf(TEXT("%s has no GSpectateBroadcastHudEnabled"), RelPath), SrcText.Contains(TEXT("GSpectateBroadcastHudEnabled")));
            TestFalse(FString::Printf(TEXT("%s has no GContinuousDeltaMap"), RelPath), SrcText.Contains(TEXT("GContinuousDeltaMap")));
            TestFalse(FString::Printf(TEXT("%s has no GetBroadcastBattleStateMap"), RelPath), SrcText.Contains(TEXT("GetBroadcastBattleStateMap")));
        }
    }

    // 5. Option 1 / Visuals 3.2B 6-camera HUD badge parity (0 CJK under zh-CN) & Full/Minimal 1080p + 21:9 framing.
    {
        struct FCamBadgeCase
        {
            FTourChaseCamera::EView View;
            const TCHAR* ExpectedTag;
        };
        const FCamBadgeCase CamCases[6] = {
            { FTourChaseCamera::EView::Close,   TEXT("CLOSE") },
            { FTourChaseCamera::EView::Far,     TEXT("FAR") },
            { FTourChaseCamera::EView::Hood,    TEXT("HOOD") },
            { FTourChaseCamera::EView::Roof,    TEXT("ROOF") },
            { FTourChaseCamera::EView::Onboard, TEXT("ONBOARD") },
            { FTourChaseCamera::EView::Bumper,  TEXT("BUMPER") },
        };

        const ETourLanguage Langs[2] = { ETourLanguage::English, ETourLanguage::SimplifiedChinese };
        for (ETourLanguage Lang : Langs)
        {
            TourLoc::SetLanguage(Lang);
            const TCHAR* LangTag = (Lang == ETourLanguage::English) ? TEXT("EN") : TEXT("ZH");

            for (const FCamBadgeCase& C : CamCases)
            {
                const FString Tag(FormatSpectateChaseCameraTag(C.View));
                TestEqual(FString::Printf(TEXT("[%s] FormatSpectateChaseCameraTag == %s"), LangTag, C.ExpectedTag),
                    Tag, FString(C.ExpectedTag));
                TestFalse(FString::Printf(TEXT("[%s] Camera tag %s has 0 CJK"), LangTag, C.ExpectedTag),
                    ContainsCjk(Tag));

                // Spectate camera badge (both Full and Minimal keep bHudVisible = true).
                const FSpectateCameraBadgeView SpecBadge = EvaluateSpectateCameraBadgeView(
                    /*bHudVisible=*/true, /*bSpectatorSession=*/true, /*bTvCameraActive=*/false,
                    false, false, TEXT("La Source"), C.View,
                    false, false, false, false, false);
                TestTrue(FString::Printf(TEXT("[%s] Spectate badge %s visible with empty zone"), LangTag, C.ExpectedTag),
                    SpecBadge.bVisible && SpecBadge.ModeText == C.ExpectedTag && SpecBadge.ZoneText.IsEmpty());
                TestFalse(FString::Printf(TEXT("[%s] Spectate badge %s has 0 CJK"), LangTag, C.ExpectedTag),
                    ContainsCjk(SpecBadge.ModeText));
                TestTrue(FString::Printf(TEXT("[%s] Spectate badge %s bounded to (32,1020,388,36)"), LangTag, C.ExpectedTag),
                    FMath::IsNearlyEqual(SpecBadge.MaxRectDesign.X, BroadcastHud::CameraBadgeDesignX, 0.01f)
                    && FMath::IsNearlyEqual(SpecBadge.MaxRectDesign.Y, BroadcastHud::CameraBadgeDesignY, 0.01f)
                    && FMath::IsNearlyEqual(SpecBadge.MaxRectDesign.W, BroadcastHud::CameraBadgeMaxW, 0.01f)
                    && FMath::IsNearlyEqual(SpecBadge.MaxRectDesign.H, BroadcastHud::CameraBadgeDesignH, 0.01f));

                // Hidden in manual Driving (zero clutter on Roof/Onboard/Bumper) and hidden when HUD Off.
                const FSpectateCameraBadgeView DriveBadge = EvaluateSpectateCameraBadgeView(
                    /*bHudVisible=*/true, /*bSpectatorSession=*/false, /*bTvCameraActive=*/false,
                    false, false, TEXT(""), C.View,
                    false, false, false, false, false);
                TestFalse(FString::Printf(TEXT("[%s] Driving %s keeps camera badge hidden"), LangTag, C.ExpectedTag),
                    DriveBadge.bVisible);

                const FSpectateCameraBadgeView OffBadge = EvaluateSpectateCameraBadgeView(
                    /*bHudVisible=*/false, /*bSpectatorSession=*/true, /*bTvCameraActive=*/false,
                    false, false, TEXT(""), C.View,
                    false, false, false, false, false);
                TestFalse(FString::Printf(TEXT("[%s] HUD Off suppresses %s camera badge"), LangTag, C.ExpectedTag),
                    OffBadge.bVisible);

                // Lower-Third CameraTag parity for all 6 views under EN & zh-CN.
                FBroadcastLowerThirdInput LTIn;
                LTIn.bTvCameraActive = false;
                LTIn.CameraTag = Tag;
                LTIn.DriverNameEn = TEXT("#44 M. Weber");
                LTIn.VehicleId = ETourVehicleId::HuracanGt3;
                const FBroadcastLowerThirdView LTV = EvaluateBroadcastLowerThirdView(
                    LTIn, true, true, false, false, false, false, false);
                TestEqual(FString::Printf(TEXT("[%s] Lower-Third CameraBadgeText == %s"), LangTag, C.ExpectedTag),
                    LTV.CameraBadgeText, FString(C.ExpectedTag));
                TestFalse(FString::Printf(TEXT("[%s] Lower-Third %s has 0 CJK"), LangTag, C.ExpectedTag),
                    ContainsCjk(LTV.CameraBadgeText) || ContainsCjk(LTV.DriverNameText));
            }
        }

        // Pairwise zero-overlap geometry across 1080p (16:9) and 21:9 (0% and 20% safe zone) for Full & Minimal.
        struct FRect2D
        {
            float X0, Y0, X1, Y1;
            bool Overlaps(const FRect2D& O) const
            {
                return X0 < O.X1 - 0.5f && X1 > O.X0 + 0.5f && Y0 < O.Y1 - 0.5f && Y1 > O.Y0 + 0.5f;
            }
        };
        auto MapDesignRect = [](const FHudViewportLayout& L, EHudAnchor Anchor, float DX, float DY, float DW, float DH) -> FRect2D
        {
            const FTourHudRect Px = ResolveAnchoredRectPixels(L, Anchor, FTourHudRect{ DX, DY, DW, DH, true });
            return { Px.X, Px.Y, Px.X + Px.W, Px.Y + Px.H };
        };

        struct FVpSpec { const TCHAR* Name; float W, H, SafePct; };
        const FVpSpec Viewports[] = {
            { TEXT("1080p_0pct"),   1920.f, 1080.f, 0.00f },
            { TEXT("21x9_0pct"),    2560.f, 1080.f, 0.00f },
            { TEXT("21x9_20pct"),   2560.f, 1080.f, 0.20f },
            { TEXT("3440x1440_20"), 3440.f, 1440.f, 0.20f },
        };
        for (const FVpSpec& VP : Viewports)
        {
            const FHudViewportLayout L = ResolveHudViewportLayout(VP.W, VP.H, VP.SafePct);
            const FRect2D Standings = MapDesignRect(L, EHudAnchor::TopLeft, 32.f, 32.f, 268.f, 389.f);
            const FRect2D Delta     = MapDesignRect(L, EHudAnchor::TopCenter, DeltaBarHud::TotalDesignX, DeltaBarHud::TotalDesignY, DeltaBarHud::TotalDesignW, DeltaBarHud::TotalDesignH);
            const FRect2D Timing    = MapDesignRect(L, EHudAnchor::TopRight, 1528.f, 32.f, 360.f, 136.f);
            const FRect2D Minimap   = MapDesignRect(L, EHudAnchor::TopRight, 1624.f, 184.f, 264.f, 250.f);
            const FRect2D Strip     = MapDesignRect(L, EHudAnchor::BottomCenter, StripDesignX, StripDesignY, StripDesignW, StripDesignH);
            const FRect2D RadarL    = MapDesignRect(L, EHudAnchor::BottomCenter, 478.f, 904.f, 16.f, 152.f);
            const FRect2D RadarR    = MapDesignRect(L, EHudAnchor::BottomCenter, 1426.f, 904.f, 16.f, 152.f);
            const FRect2D Mfd       = MapDesignRect(L, EHudAnchor::BottomRight, MfdHud::PanelDesignX, MfdHud::PanelDesignY, MfdHud::PanelDesignW, MfdHud::PanelDesignH);
            const FRect2D Lower3rd  = MapDesignRect(L, EHudAnchor::BottomCenter, BroadcastHud::LowerThirdDesignX, BroadcastHud::LowerThirdDesignY, BroadcastHud::LowerThirdDesignW, BroadcastHud::LowerThirdDesignH);
            const FRect2D BattleBar = MapDesignRect(L, EHudAnchor::BottomCenter, BroadcastHud::BattleBarDesignX, BroadcastHud::BattleBarDesignY, BroadcastHud::BattleBarDesignW, BroadcastHud::BattleBarDesignH);
            const FRect2D CamBadge  = MapDesignRect(L, EHudAnchor::BottomLeft, BroadcastHud::CameraBadgeDesignX, BroadcastHud::CameraBadgeDesignY, BroadcastHud::CameraBadgeMaxW, BroadcastHud::CameraBadgeDesignH);

            // Driving Full: 0 pairwise overlaps.
            const FRect2D DrivingFull[] = { Standings, Delta, Timing, Minimap, Strip, RadarL, RadarR, Mfd };
            for (int32 A = 0; A < UE_ARRAY_COUNT(DrivingFull); ++A)
            {
                for (int32 B = A + 1; B < UE_ARRAY_COUNT(DrivingFull); ++B)
                {
                    TestFalse(FString::Printf(TEXT("[%s] Driving Full panel %d vs %d 0 overlap"), VP.Name, A, B),
                        DrivingFull[A].Overlaps(DrivingFull[B]));
                }
            }

            // Spectate Full & Minimal: Bottom-Left Camera Badge (ROOF/ONBOARD/BUMPER) clears Standings, Radar, Lower-Third & Battle Bar.
            TestFalse(FString::Printf(TEXT("[%s] CamBadge vs Standings 0 overlap"), VP.Name), CamBadge.Overlaps(Standings));
            TestFalse(FString::Printf(TEXT("[%s] CamBadge vs RadarL 0 overlap"), VP.Name), CamBadge.Overlaps(RadarL));
            TestFalse(FString::Printf(TEXT("[%s] CamBadge vs LowerThird 0 overlap"), VP.Name), CamBadge.Overlaps(Lower3rd));
            TestFalse(FString::Printf(TEXT("[%s] CamBadge vs BattleBar 0 overlap"), VP.Name), CamBadge.Overlaps(BattleBar));
            TestFalse(FString::Printf(TEXT("[%s] BattleBar vs LowerThird 0 overlap"), VP.Name), BattleBar.Overlaps(Lower3rd));

            // Minimal Driving leaves upper >= 82% of viewport clear (Strip top at 904 / 1080 = 83.7%) for Roof/Onboard/Bumper sightlines.
            TestTrue(FString::Printf(TEXT("[%s] Minimal Driving upper sightline >= 82%% clear"), VP.Name),
                (Strip.Y0 / VP.H) >= 0.82f);
        }
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHudSlowRailCadenceTest, "UnrealTour.Display.SlowRailCadence4Hz",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHudSlowRailCadenceTest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourSlateInvalidation;

    // 1. Phase-locked 4.0 Hz (0.25 s) uniformity across non-multiple framerate (~113 fps) with zero cumulative drift.
    {
        FTourPhaseLockedCadenceClock Clock;
        Clock.IntervalSec = ResolveCadenceIntervalSec(ETourHudCadenceTier::Broadcast4Hz);
        Clock.SafetyIntervalSec = SlowRailSafetyRefreshIntervalSec;
        TestTrue(TEXT("Broadcast4Hz interval == 0.25 s"), FMath::IsNearlyEqual(Clock.IntervalSec, 0.25, 1.e-6));

        const double FrameDt = 1.0 / 113.0; // Non-divisor of 0.25 s to stress phase carry
        TArray<double> PaintTimes;
        for (int32 Step = 0; Step <= 1700; ++Step)
        {
            const double T = double(Step) * FrameDt;
            const FTourPhaseLockedCadenceDecision Dec = Clock.Evaluate(
                T, /*bForceInvalidate=*/false, /*bDiscreteDirty=*/false,
                /*bContinuousDirty=*/true, /*bLiveRaceHeartbeatActive=*/true,
                /*bDeterministicImmediate=*/false);
            if (Dec.bShouldRepaint)
            {
                PaintTimes.Add(T);
            }
        }
        // Over ~15.04 s: initial paint at t=0 plus 60 phase-locked beats (0.25 .. 15.00 s) = 61 paints.
        TestEqual(TEXT("15.04 s @ 4.0 Hz produces exactly 61 paints (t=0 + 60 beats)"), PaintTimes.Num(), 61);
        double MaxErrMs = 0.0;
        double MaxIntervalMs = 0.0;
        double MinIntervalMs = 1.e9;
        for (int32 I = 0; I < PaintTimes.Num(); ++I)
        {
            const double ExpectedT = double(I) * 0.25;
            const double ErrMs = FMath::Abs(PaintTimes[I] - ExpectedT) * 1000.0;
            MaxErrMs = FMath::Max(MaxErrMs, ErrMs);
            if (I > 0)
            {
                const double DtMs = (PaintTimes[I] - PaintTimes[I - 1]) * 1000.0;
                MinIntervalMs = FMath::Min(MinIntervalMs, DtMs);
                MaxIntervalMs = FMath::Max(MaxIntervalMs, DtMs);
            }
        }
        TestTrue(TEXT("Cumulative phase error stays within 1 frame (< 9.5 ms) over 15 s"), MaxErrMs < 9.5);
        TestTrue(TEXT("All continuous intervals stay tightly bounded within [240, 260] ms"),
            MinIntervalMs >= 240.0 && MaxIntervalMs <= 260.0);
    }

    // 2. Discrete-interrupt phase isolation: mid-interval focus/rank/MFD repaints fire at 0-frame latency
    //    WITHOUT resetting or shifting the 0.25 s continuous grid.
    {
        FTourPhaseLockedCadenceClock Clock;
        const FTourPhaseLockedCadenceDecision InitDec = Clock.Evaluate(0.0, false, false, true, true, false);
        TestTrue(TEXT("Initial paint fires at t=0.0"), InitDec.bShouldRepaint);

        // Discrete interrupt at t=0.11 s -> immediate repaint, NextContinuousTickSec remains 0.25 s.
        const FTourPhaseLockedCadenceDecision Disc1 = Clock.Evaluate(0.11, false, true, true, true, false);
        TestTrue(TEXT("Discrete interrupt at t=0.11 s repaints immediately"), Disc1.bShouldRepaint && Disc1.bDiscreteTrigger);
        TestTrue(TEXT("Discrete interrupt at t=0.11 s does not shift NextContinuousTickSec from 0.25 s"),
            FMath::IsNearlyEqual(Clock.NextContinuousTickSec, 0.25, 1.e-6));

        // Frame at t=0.24 s -> still throttled.
        TestFalse(TEXT("Continuous dirty throttled at t=0.24 s"),
            Clock.Evaluate(0.24, false, false, true, true, false).bShouldRepaint);

        // Continuous beat fires right on schedule at t=0.25 s (only 0.14 s after discrete interrupt, NOT stalled to 0.36 s).
        const FTourPhaseLockedCadenceDecision Cont1 = Clock.Evaluate(0.25, false, false, true, true, false);
        TestTrue(TEXT("Continuous beat fires on schedule at t=0.25 s"), Cont1.bShouldRepaint && Cont1.bContinuousTrigger);
        TestTrue(TEXT("NextContinuousTickSec advances to 0.50 s"),
            FMath::IsNearlyEqual(Clock.NextContinuousTickSec, 0.50, 1.e-6));

        // Hitch recovery (> 2 intervals behind): snaps forward cleanly to Now + 0.25 s without catch-up bursts.
        const FTourPhaseLockedCadenceDecision Hitch = Clock.Evaluate(2.30, false, false, true, true, false);
        TestTrue(TEXT("Post-hitch beat repaints once"), Hitch.bShouldRepaint && Hitch.bContinuousTrigger);
        TestTrue(TEXT("Post-hitch snaps NextContinuousTickSec to 2.55 s"),
            FMath::IsNearlyEqual(Clock.NextContinuousTickSec, 2.55, 1.e-6));
        TestFalse(TEXT("Frame immediately after hitch (2.31 s) does not burst"),
            Clock.Evaluate(2.31, false, false, true, true, false).bShouldRepaint);
    }

    // 3. Bounded active-race safety heartbeat (1.0 s) vs 0 Hz idle caching & deterministic immediate mode.
    {
        TestTrue(TEXT("SlowRailSafetyRefreshIntervalSec == 1.0 s"),
            FMath::IsNearlyEqual(SlowRailSafetyRefreshIntervalSec, 1.0, 1.e-6));
        FTourPhaseLockedCadenceClock Clock;
        Clock.Evaluate(0.0, false, false, false, true, false);
        TestFalse(TEXT("Live race clean frame at t=0.25 s waits for 1.0 s safety interval"),
            Clock.Evaluate(0.25, false, false, false, true, false).bShouldRepaint);
        TestFalse(TEXT("Live race clean frame at t=0.50 s waits for 1.0 s safety interval"),
            Clock.Evaluate(0.50, false, false, false, true, false).bShouldRepaint);
        TestFalse(TEXT("Live race clean frame at t=0.75 s waits for 1.0 s safety interval"),
            Clock.Evaluate(0.75, false, false, false, true, false).bShouldRepaint);
        const FTourPhaseLockedCadenceDecision Safe = Clock.Evaluate(1.00, false, false, false, true, false);
        TestTrue(TEXT("Live race clean frame triggers bounded safety heartbeat at t=1.00 s"),
            Safe.bShouldRepaint && Safe.bSafetyHeartbeatTrigger);

        // Idle / grid-hold / pause (bLiveRaceHeartbeatActive == false): 0 repaints over 5 seconds.
        FTourPhaseLockedCadenceClock IdleClock;
        IdleClock.Evaluate(0.0, false, false, false, false, false);
        int32 IdlePaints = 0;
        for (int32 I = 1; I <= 200; ++I)
        {
            if (IdleClock.Evaluate(double(I) * 0.025, false, false, false, false, false).bShouldRepaint)
            {
                ++IdlePaints;
            }
        }
        TestEqual(TEXT("Idle/paused/grid-hold screen stays at 0 Hz (0 repaints)"), IdlePaints, 0);

        // Deterministic automation / fixed-timestep mode: dirty continuous repaints immediately; clean skips.
        FTourPhaseLockedCadenceClock DetClock;
        DetClock.Evaluate(0.0, false, false, false, true, true);
        TestTrue(TEXT("Deterministic mode repaints dirty continuous key at t=0.016 s"),
            DetClock.Evaluate(0.016, false, false, true, true, true).bShouldRepaint);
        TestFalse(TEXT("Deterministic mode skips clean key at t=0.032 s"),
            DetClock.Evaluate(0.032, false, false, false, true, true).bShouldRepaint);
    }

    // 4. 1:1 millisecond (0.001 s) GAP/INT dirtying + structural order signature + 3-decimal (+%.3f) formatting.
    {
        TArray<TourRace::FCarStanding> Rows;
        Rows.SetNum(4);
        for (int32 I = 0; I < 4; ++I)
        {
            Rows[I].CarIndex = I;
            Rows[I].Rank = I + 1;
            Rows[I].LapsBehind = 0;
        }
        Rows[0].GapToLeaderS = 0.0;
        Rows[1].GapToLeaderS = 1.010;
        Rows[2].GapToLeaderS = 1.980; // Interval to P2 = 0.970 s
        Rows[3].GapToLeaderS = 4.500;

        uint64 GapOrderA = 0, GapTimeA = 0;
        ComputeStandingsDirtySignatures(Rows, EStandingsGapMode::GapToLeader, false, GapOrderA, GapTimeA);

        // Single 0.001 s (1 ms) GAP step dirties GAP TimingSignature while leaving OrderSignature untouched.
        Rows[1].GapToLeaderS = 1.011;
        uint64 GapOrderB = 0, GapTimeB = 0;
        ComputeStandingsDirtySignatures(Rows, EStandingsGapMode::GapToLeader, false, GapOrderB, GapTimeB);
        TestEqual(TEXT("Numeric gap change leaves discrete OrderSignature untouched"), GapOrderA, GapOrderB);
        TestNotEqual(TEXT("0.001 s gap change (1.010 -> 1.011) dirties GAP TimingSignature"), GapTimeA, GapTimeB);

        // INT-mode 1 ms sensitivity check: shift P3 interval 0.970 -> 0.971 s.
        Rows[1].GapToLeaderS = 1.010;
        Rows[2].GapToLeaderS = 1.980;
        uint64 IntOrderA = 0, IntTimeA = 0;
        ComputeStandingsDirtySignatures(Rows, EStandingsGapMode::IntervalToAhead, false, IntOrderA, IntTimeA);

        Rows[2].GapToLeaderS = 1.981;
        uint64 IntOrderB = 0, IntTimeB = 0;
        ComputeStandingsDirtySignatures(Rows, EStandingsGapMode::IntervalToAhead, false, IntOrderB, IntTimeB);
        TestEqual(TEXT("INT numeric shift leaves discrete OrderSignature untouched"), IntOrderA, IntOrderB);
        TestNotEqual(TEXT("INT mode detects single 0.001 s interval step (0.970 -> 0.971)"), IntTimeA, IntTimeB);

        // Structural rank swap dirties OrderSignature.
        Swap(Rows[1].CarIndex, Rows[2].CarIndex);
        uint64 SwapOrder = 0, SwapTime = 0;
        ComputeStandingsDirtySignatures(Rows, EStandingsGapMode::GapToLeader, false, SwapOrder, SwapTime);
        TestNotEqual(TEXT("Position swap dirties OrderSignature"), IntOrderB, SwapOrder);

        // Display format precision contract: Standings Tower uses +%.3f (3 decimals, non-negative finite clamped)
        // while Battle Bar preserves 60 Hz +%.3f s (100% English under zh-CN).
        TourHud23TestDetail::FScopedLangGuard ZhGuard(ETourLanguage::SimplifiedChinese);
        Rows[1].CarIndex = 1; Rows[1].Rank = 2; Rows[1].GapToLeaderS = 1.256;
        Rows[2].CarIndex = 2; Rows[2].Rank = 3; Rows[2].GapToLeaderS = 1.598; // INT = 0.342 s
        const FString GapStr = FormatStandingsRowGapOrInt(Rows, 1, EStandingsGapMode::GapToLeader, false);
        const FString IntStr = FormatStandingsRowGapOrInt(Rows, 2, EStandingsGapMode::IntervalToAhead, false);
        TestEqual(TEXT("Standings GAP formats 3 decimals (+1.256)"), GapStr, FString(TEXT("+1.256")));
        TestEqual(TEXT("Standings INT formats 3 decimals (+0.342)"), IntStr, FString(TEXT("+0.342")));
        TestFalse(TEXT("zh-CN: Standings GAP has 0 CJK"), TourHud23TestDetail::ContainsCjk(GapStr));
        TestFalse(TEXT("zh-CN: Standings INT has 0 CJK"), TourHud23TestDetail::ContainsCjk(IntStr));

        // Negative zero / negative / NaN clamp cleanly to +0.000 (never -0.000 or NaN); grid hold & P1 remain em-dash.
        Rows[1].GapToLeaderS = -0.0;
        TestEqual(TEXT("Negative zero clamps to +0.000"),
            FormatStandingsRowGapOrInt(Rows, 1, EStandingsGapMode::GapToLeader, false), FString(TEXT("+0.000")));
        Rows[1].GapToLeaderS = std::numeric_limits<double>::quiet_NaN();
        TestEqual(TEXT("NaN GAP clamps to +0.000"),
            FormatStandingsRowGapOrInt(Rows, 1, EStandingsGapMode::GapToLeader, false), FString(TEXT("+0.000")));
        Rows[1].GapToLeaderS = 1.256;
        TestEqual(TEXT("Grid hold displays em-dash"),
            FormatStandingsRowGapOrInt(Rows, 1, EStandingsGapMode::GapToLeader, true), FString(TEXT("\u2014")));

        const FBroadcastBattleView Battle = EvaluateBroadcastBattleView(Rows, /*FocusCarIndex=*/2, /*bGridHold=*/false, /*bAllowGlobalFallback=*/true);
        TestTrue(TEXT("Battle Bar visible for 0.342 s duel"), Battle.bVisible);
        TestEqual(TEXT("Battle Bar preserves 60 Hz 3-decimal millisecond readout (+0.342 s)"),
            Battle.GapText, FString(TEXT("+0.342 s")));
        TestFalse(TEXT("zh-CN: Battle Bar gap text has 0 CJK"), TourHud23TestDetail::ContainsCjk(Battle.GapText));
    }

    // 5. Item 683: 1.0 Hz (1.0 s) phase-locked Standings Display Latch uniformity, mid-second isolation & hard transitions.
    {
        TestTrue(TEXT("StandingsGapRefreshIntervalSec == 1.0 s"),
            FMath::IsNearlyEqual(StandingsGapRefreshIntervalSec, 1.0, 1.e-6));

        auto MakeRows = [](int32 Car1, double Gap1, int32 Car2, double Gap2) -> TArray<TourRace::FCarStanding>
        {
            TArray<TourRace::FCarStanding> R;
            R.SetNum(3);
            R[0].CarIndex = 0;    R[0].Rank = 1; R[0].GapToLeaderS = 0.0;
            R[1].CarIndex = Car1; R[1].Rank = 2; R[1].GapToLeaderS = Gap1;
            R[2].CarIndex = Car2; R[2].Rank = 3; R[2].GapToLeaderS = Gap2;
            return R;
        };

        // 5A. Phase-locked 1.0 Hz uniformity across non-multiple framerate (~113 fps) over 15.04 s.
        {
            FTourStandingsDisplayLatch Latch;
            const double FrameDt = 1.0 / 113.0;
            TArray<double> LatchTimes;
            for (int32 Step = 0; Step <= 1700; ++Step)
            {
                const double T = double(Step) * FrameDt;
                const TArray<TourRace::FCarStanding> Live = MakeRows(1, 0.500 + T * 0.1, 2, 1.200 + T * 0.2);
                if (Latch.Update(T, Live, EStandingsGapMode::GapToLeader, false))
                {
                    LatchTimes.Add(T);
                }
            }
            // Over 15.04 s: initial latch at t=0 plus 15 phase-locked 1.0 s beats (1.0 .. 15.0 s) = 16 latches.
            TestEqual(TEXT("15.04 s @ 1.0 Hz produces exactly 16 standings latches (t=0 + 15 beats)"), LatchTimes.Num(), 16);
            double MaxErrMs = 0.0;
            double MinDtMs = 1.e9;
            double MaxDtMs = 0.0;
            for (int32 I = 0; I < LatchTimes.Num(); ++I)
            {
                MaxErrMs = FMath::Max(MaxErrMs, FMath::Abs(LatchTimes[I] - double(I)) * 1000.0);
                if (I > 0)
                {
                    const double DtMs = (LatchTimes[I] - LatchTimes[I - 1]) * 1000.0;
                    MinDtMs = FMath::Min(MinDtMs, DtMs);
                    MaxDtMs = FMath::Max(MaxDtMs, DtMs);
                }
            }
            TestTrue(TEXT("1.0 Hz cumulative phase error stays within 1 frame (< 9.5 ms) over 15 s"), MaxErrMs < 9.5);
            TestTrue(TEXT("1.0 Hz latch intervals stay tightly bounded within [990, 1010] ms"),
                MinDtMs >= 990.0 && MaxDtMs <= 1010.0);
        }

        // 5B. Mid-second isolation (rank order + GAP latched together; zero leak during mid-second SlowRail repaints).
        {
            FTourStandingsDisplayLatch Latch;
            const TArray<TourRace::FCarStanding> Live0 = MakeRows(1, 0.412, 2, 0.885);
            TestTrue(TEXT("Initial sample latches immediately at t=0.0"),
                Latch.Update(0.0, Live0, EStandingsGapMode::GapToLeader, false));
            uint64 Order0 = 0, Time0 = 0;
            ComputeStandingsDirtySignatures(Latch.GetDisplayedRows(Live0), EStandingsGapMode::GapToLeader, false, Order0, Time0);

            // Simulate mid-second side-by-side swap + rapid GAP drift at t=0.25, 0.50, 0.75 s (4 Hz F3/MFD repaint frames).
            const TArray<TourRace::FCarStanding> LiveMid = MakeRows(2, 0.501, 1, 0.549);
            for (const double T : {0.25, 0.50, 0.75, 0.99})
            {
                TestFalse(FString::Printf(TEXT("Mid-second t=%.2f s does not re-latch standings"), T),
                    Latch.Update(T, LiveMid, EStandingsGapMode::GapToLeader, false));
                const TArray<TourRace::FCarStanding>& Disp = Latch.GetDisplayedRows(LiveMid);
                TestEqual(TEXT("Mid-second displayed P2 remains Car 1 (order frozen)"), Disp[1].CarIndex, 1);
                TestEqual(TEXT("Mid-second displayed P2 GAP remains +0.412 (zero mid-second leak)"),
                    FormatStandingsRowGapOrInt(Disp, 1, EStandingsGapMode::GapToLeader, false), FString(TEXT("+0.412")));
                uint64 OrderMid = 0, TimeMid = 0;
                ComputeStandingsDirtySignatures(Disp, EStandingsGapMode::GapToLeader, false, OrderMid, TimeMid);
                TestEqual(TEXT("Mid-second OrderSignature invariant"), OrderMid, Order0);
                TestEqual(TEXT("Mid-second TimingSignature invariant"), TimeMid, Time0);
            }

            // At t=1.00 s: both rank order AND GAP update atomically together.
            TestTrue(TEXT("Beat at t=1.00 s latches updated order + GAP together"),
                Latch.Update(1.00, LiveMid, EStandingsGapMode::GapToLeader, false));
            const TArray<TourRace::FCarStanding>& Disp1 = Latch.GetDisplayedRows(LiveMid);
            TestEqual(TEXT("t=1.00 s displayed P2 updated to Car 2"), Disp1[1].CarIndex, 2);
            TestEqual(TEXT("t=1.00 s displayed P2 GAP updated to +0.501"),
                FormatStandingsRowGapOrInt(Disp1, 1, EStandingsGapMode::GapToLeader, false), FString(TEXT("+0.501")));
            TestEqual(TEXT("t=1.00 s displayed P3 GAP updated to +0.549"),
                FormatStandingsRowGapOrInt(Disp1, 2, EStandingsGapMode::GapToLeader, false), FString(TEXT("+0.549")));

            // 5C. Hard lifecycle 0-frame refreshes without shifting the 1.0 s phase grid.
            // Manual GAP <-> INT toggle at t=1.35 s refreshes immediately, while next continuous beat remains t=2.00 s.
            const TArray<TourRace::FCarStanding> LiveToggle = MakeRows(2, 0.610, 1, 0.780);
            TestTrue(TEXT("Manual GAP->INT toggle at t=1.35 s refreshes immediately (0-frame)"),
                Latch.Update(1.35, LiveToggle, EStandingsGapMode::IntervalToAhead, false));
            TestEqual(TEXT("INT toggle shows fresh interval +0.170 immediately"),
                FormatStandingsRowGapOrInt(Latch.GetDisplayedRows(LiveToggle), 2, EStandingsGapMode::IntervalToAhead, false),
                FString(TEXT("+0.170")));
            TestTrue(TEXT("GAP->INT toggle preserves 1.0 s phase grid at NextContinuousTickSec=2.00 s"),
                FMath::IsNearlyEqual(Latch.Clock.NextContinuousTickSec, 2.00, 1.e-6));

            // GridHold transition refreshes immediately at t=1.60 s.
            TestTrue(TEXT("bGridHold entry at t=1.60 s refreshes immediately"),
                Latch.Update(1.60, LiveToggle, EStandingsGapMode::IntervalToAhead, true));
            TestTrue(TEXT("bGridHold exit (Lights Out) at t=1.70 s refreshes immediately"),
                Latch.Update(1.70, LiveToggle, EStandingsGapMode::IntervalToAhead, false));

            // StandingsCount change refreshes immediately at t=1.80 s.
            TArray<TourRace::FCarStanding> Expanded = LiveToggle;
            TourRace::FCarStanding Row4;
            Row4.CarIndex = 3; Row4.Rank = 4; Row4.GapToLeaderS = 2.456;
            Expanded.Add(Row4);
            TestTrue(TEXT("StandingsCount change at t=1.80 s refreshes immediately"),
                Latch.Update(1.80, Expanded, EStandingsGapMode::IntervalToAhead, false));
            TestEqual(TEXT("Expanded latched row count == 4"), Latch.GetDisplayedRows(Expanded).Num(), 4);

            // Reset() clears latch so next sample refreshes immediately.
            Latch.Reset();
            TestFalse(TEXT("Reset clears bHasLatchedSnapshot"), Latch.bHasLatchedSnapshot);
            TestTrue(TEXT("Post-reset sample refreshes immediately at t=1.85 s"),
                Latch.Update(1.85, Live0, EStandingsGapMode::GapToLeader, false));
        }
    }

    return true;
}
#endif
