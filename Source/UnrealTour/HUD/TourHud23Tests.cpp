#include "TourDisplayInternal.h"
#include "TourDisplayRadar.h"
#include "TourHudPanel.h"
#include "TourSlateInvalidation.h"
#include "../TourDisplay.h"
#include "../TourRaceSession.h"
#include "../Menu/TourLocalization.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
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
#endif
