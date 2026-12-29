#include "TourDisplayInternal.h"
#include "TourDisplayRadar.h"
#include "../TourCircuitSignals.h"
#include "../TourDisplay.h"
#include "../TourRaceRules.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

namespace
{
    bool ContainsCjkCodepoint(const FString& Str)
    {
        for (TCHAR Ch : Str)
        {
            const uint32 Cp = static_cast<uint32>(Ch);
            if ((Cp >= 0x2E80 && Cp <= 0x9FFF) || (Cp >= 0xF900 && Cp <= 0xFAFF)
                || (Cp >= 0xFE30 && Cp <= 0xFE4F) || (Cp >= 0xFF00 && Cp <= 0xFFEF))
            {
                return true;
            }
        }
        return false;
    }

    struct FScopedZhCnLanguage
    {
        ETourLanguage Saved;
        FScopedZhCnLanguage()
            : Saved(TourLoc::GetLanguage())
        {
            TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        }
        ~FScopedZhCnLanguage()
        {
            TourLoc::SetLanguage(Saved);
        }
    };

    TourCircuitSignals::FLiveCircuitSignalSnapshot MakeValidLiveSnapshot()
    {
        using TourCircuitSignals::EFiaFlagState;
        TourCircuitSignals::FLiveCircuitSignalSnapshot Snap;
        Snap.bValid = true;
        Snap.GlobalFlag = EFiaFlagState::Green;
        Snap.SectorFlags[0] = EFiaFlagState::Green;
        Snap.SectorFlags[1] = EFiaFlagState::Green;
        Snap.SectorFlags[2] = EFiaFlagState::Green;
        Snap.FocusCarFlag = EFiaFlagState::Off;
        Snap.FocusCarFlagSector = 0;
        Snap.BlinkPhase01 = TourCircuitSignals::FConfig::BlinkHighValue;
        return Snap;
    }

    TourRaceRules::FStewardEvent MakeStewardEvent(TourRaceRules::EStewardVerdict Verdict)
    {
        TourRaceRules::FStewardEvent Ev;
        Ev.Verdict = Verdict;
        Ev.DisplayDurationS = 2.5;
        Ev.RemainingDisplayS = 2.0;
        switch (Verdict)
        {
            case TourRaceRules::EStewardVerdict::Warning1:
                Ev.StrikeNumber = 1;
                break;
            case TourRaceRules::EStewardVerdict::Warning3Final:
                Ev.StrikeNumber = 3;
                break;
            case TourRaceRules::EStewardVerdict::Penalty3s:
                Ev.StrikeNumber = 4;
                Ev.PenaltyAddedS = 3.0;
                Ev.TotalPenaltyS = 3.0;
                break;
            case TourRaceRules::EStewardVerdict::SevereCutPenalty5s:
                Ev.PenaltyAddedS = 5.0;
                Ev.TotalPenaltyS = 5.0;
                break;
            default:
                break;
        }
        return Ev;
    }
} // namespace

// 1. Strict RFC 3.2 10-tier Priority Ladder & 100% English-only (Zero CJK under zh-CN).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayLiveSignalsPriorityAndEnglishTest,
    "UnrealTour.Display.LiveSignalsPriorityAndEnglish",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDisplayLiveSignalsPriorityAndEnglishTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using TourCircuitSignals::EFiaFlagState;
    using TourCircuitSignals::FLiveCircuitSignalSnapshot;
    using TourRaceRules::EStewardVerdict;
    using TourRaceRules::FStewardEvent;

    FScopedZhCnLanguage ForceZhCn;

    const FStewardEvent Penalty3s = MakeStewardEvent(EStewardVerdict::Penalty3s);
    const FStewardEvent SevereCut = MakeStewardEvent(EStewardVerdict::SevereCutPenalty5s);
    const FStewardEvent Warn1 = MakeStewardEvent(EStewardVerdict::Warning1);
    const FStewardEvent Warn3 = MakeStewardEvent(EStewardVerdict::Warning3Final);
    const FStewardEvent OffTrackNoGain = MakeStewardEvent(EStewardVerdict::OffTrackNoGain);

    // Build snapshots for every FIA flag HUD alert tier.
    FLiveCircuitSignalSnapshot DoubleYellowSnap = MakeValidLiveSnapshot();
    DoubleYellowSnap.GlobalFlag = EFiaFlagState::DoubleYellow;
    DoubleYellowSnap.SectorFlags[1] = EFiaFlagState::DoubleYellow;
    DoubleYellowSnap.FocusCarFlag = EFiaFlagState::DoubleYellow;
    DoubleYellowSnap.FocusCarFlagSector = 2;
    DoubleYellowSnap.BlinkPhase01 = 0.25f;

    FLiveCircuitSignalSnapshot YellowSnap = MakeValidLiveSnapshot();
    YellowSnap.GlobalFlag = EFiaFlagState::Yellow;
    YellowSnap.SectorFlags[2] = EFiaFlagState::Yellow;
    YellowSnap.FocusCarFlag = EFiaFlagState::Yellow;
    YellowSnap.FocusCarFlagSector = 3;
    YellowSnap.BlinkPhase01 = 1.0f;

    FLiveCircuitSignalSnapshot BlueSnap = MakeValidLiveSnapshot();
    BlueSnap.FocusCarFlag = EFiaFlagState::Blue;
    BlueSnap.bFocusCarBlueFlag = true;

    FLiveCircuitSignalSnapshot SlipperySnap = MakeValidLiveSnapshot();
    SlipperySnap.FocusCarFlag = EFiaFlagState::SurfaceSlippery;
    SlipperySnap.SlipperyToastRemainS = 2.6f;

    FLiveCircuitSignalSnapshot GreenClearSnap = MakeValidLiveSnapshot();
    GreenClearSnap.FocusCarFlag = EFiaFlagState::Green;
    GreenClearSnap.GreenClearToastRemainS = 1.5f;

    // Tier 1: WRONG WAY beats BRAKE FADE, DOUBLE YELLOW, and everything else.
    {
        const FTourHudAlert A = EvaluateActiveAlert(
            true, true, false, 0.80, true, true, true, true, true, true, &SevereCut, &DoubleYellowSnap);
        TestEqual(TEXT("P1 WRONG WAY beats BrakeFade & DoubleYellow"), A.Kind, ETourHudAlertKind::WrongWay);
        TestEqual(TEXT("P1 WRONG WAY English text"), A.Text, FString(TEXT("WRONG WAY")));
        TestFalse(TEXT("P1 WRONG WAY zero CJK under zh-CN"), ContainsCjkCodepoint(A.Text));
    }

    // Tier 2: BRAKE FADE & BRAKE TEMP beat DOUBLE YELLOW / YELLOW FLAG.
    {
        const FTourHudAlert Fade = EvaluateActiveAlert(
            false, true, false, 0.90, true, true, true, true, true, true, &SevereCut, &DoubleYellowSnap);
        TestEqual(TEXT("P2 BRAKE FADE beats DoubleYellow"), Fade.Kind, ETourHudAlertKind::BrakeFade);
        TestFalse(TEXT("P2 BRAKE FADE zero CJK under zh-CN"), ContainsCjkCodepoint(Fade.Text));

        const FTourHudAlert Temp = EvaluateActiveAlert(
            false, true, false, 1.0, true, true, true, true, true, true, &SevereCut, &DoubleYellowSnap);
        TestEqual(TEXT("P2 BRAKE TEMP beats DoubleYellow"), Temp.Kind, ETourHudAlertKind::BrakeTemp);
        TestFalse(TEXT("P2 BRAKE TEMP zero CJK under zh-CN"), ContainsCjkCodepoint(Temp.Text));
    }

    // Tier 3: DOUBLE YELLOW · S<n> / YELLOW FLAG · S<n> beat TRACK LIMIT +5.0s, FINAL LAP, BLUE FLAG, etc.
    {
        const FTourHudAlert DY = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, true, &SevereCut, &DoubleYellowSnap);
        TestEqual(TEXT("P3 DOUBLE YELLOW beats CornerCut +5.0s & FinalLap"), DY.Kind, ETourHudAlertKind::DoubleYellowFlag);
        TestEqual(TEXT("P3 DOUBLE YELLOW exact EN string"), DY.Text, FString(TEXT("DOUBLE YELLOW \u00B7 S2")));
        TestEqual(TEXT("P3 DOUBLE YELLOW tone FiaYellow"), DY.Tone, ETourHudAlertTone::FiaYellow);
        TestEqual(TEXT("P3 DOUBLE YELLOW flag icon"), DY.FiaFlagIcon, EFiaFlagState::DoubleYellow);
        TestTrue(TEXT("P3 DOUBLE YELLOW propagates BlinkPhase01"), FMath::IsNearlyEqual(DY.BlinkPhase01, 0.25f, 1.e-4f));
        TestFalse(TEXT("P3 DOUBLE YELLOW zero CJK under zh-CN"), ContainsCjkCodepoint(DY.Text));

        const FTourHudAlert Y = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, true, &Penalty3s, &YellowSnap);
        TestEqual(TEXT("P3 YELLOW FLAG beats TrackLimit +3.0s & FinalLap"), Y.Kind, ETourHudAlertKind::YellowFlag);
        TestEqual(TEXT("P3 YELLOW FLAG exact EN string"), Y.Text, FString(TEXT("YELLOW FLAG \u00B7 S3")));
        TestEqual(TEXT("P3 YELLOW FLAG tone FiaYellow"), Y.Tone, ETourHudAlertTone::FiaYellow);
        TestEqual(TEXT("P3 YELLOW FLAG flag icon"), Y.FiaFlagIcon, EFiaFlagState::Yellow);
        TestTrue(TEXT("P3 YELLOW FLAG propagates BlinkPhase01"), FMath::IsNearlyEqual(Y.BlinkPhase01, 1.0f, 1.e-4f));
        TestFalse(TEXT("P3 YELLOW FLAG zero CJK under zh-CN"), ContainsCjkCodepoint(Y.Text));
    }

    // Tier 4: TRACK LIMIT +3.0s / +5.0s / CORNER CUT beats FINAL LAP & BLUE FLAG.
    {
        const FTourHudAlert Pen = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, true, &Penalty3s, &BlueSnap);
        TestEqual(TEXT("P4 Penalty beats FinalLap & BlueFlag"), Pen.Kind, ETourHudAlertKind::TrackLimitPenalty);
        TestFalse(TEXT("P4 Penalty zero CJK under zh-CN"), ContainsCjkCodepoint(Pen.Text));
    }

    // Tier 5: FINAL LAP beats BLUE FLAG.
    {
        const FTourHudAlert FL = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, true, &Warn3, &BlueSnap);
        TestEqual(TEXT("P5 FINAL LAP beats BlueFlag & Warning3"), FL.Kind, ETourHudAlertKind::FinalLap);
        TestEqual(TEXT("P5 FINAL LAP exact EN string"), FL.Text, FString(TEXT("FINAL LAP")));
        TestFalse(TEXT("P5 FINAL LAP zero CJK under zh-CN"), ContainsCjkCodepoint(FL.Text));
    }

    // Tier 6: BLUE FLAG beats TRACK LIMIT 1/3..3/3, LOCK, RECOVERY, SLIPPERY, GREEN CLEAR, LAP INVALID.
    {
        const FTourHudAlert Blue = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, false, &Warn3, &BlueSnap);
        TestEqual(TEXT("P6 BLUE FLAG beats TrackLimit 3/3 Warning"), Blue.Kind, ETourHudAlertKind::BlueFlag);
        TestEqual(TEXT("P6 BLUE FLAG exact EN string"), Blue.Text, FString(TEXT("BLUE FLAG")));
        TestEqual(TEXT("P6 BLUE FLAG tone FiaBlue"), Blue.Tone, ETourHudAlertTone::FiaBlue);
        TestEqual(TEXT("P6 BLUE FLAG flag icon"), Blue.FiaFlagIcon, EFiaFlagState::Blue);
        TestFalse(TEXT("P6 BLUE FLAG zero CJK under zh-CN"), ContainsCjkCodepoint(Blue.Text));
    }

    // Tier 7: TRACK LIMIT 1/3..3/3 beats LOCK / RECOVERY / SLIPPERY / GREEN CLEAR.
    {
        const FTourHudAlert W1 = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, false, &Warn1, &SlipperySnap);
        TestEqual(TEXT("P7 TrackLimit 1/3 beats Lock & SlipperySurface"), W1.Kind, ETourHudAlertKind::TrackLimitWarning);
        TestFalse(TEXT("P7 Warning zero CJK under zh-CN"), ContainsCjkCodepoint(W1.Text));
    }

    // Tier 8: LOCK & RECOVERY beat SLIPPERY SURFACE & GREEN FLAG · CLEAR.
    {
        const FTourHudAlert Lock = EvaluateActiveAlert(
            false, true, false, 1.0, false, true, true, true, true, false, &OffTrackNoGain, &SlipperySnap);
        TestEqual(TEXT("P8 LOCK beats Recovery & SlipperySurface"), Lock.Kind, ETourHudAlertKind::WheelLock);

        const FTourHudAlert Rec = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, true, true, true, false, &OffTrackNoGain, &GreenClearSnap);
        TestEqual(TEXT("P8 RECOVERY beats GreenFlagClear & LapInvalid"), Rec.Kind, ETourHudAlertKind::Recovery);
    }

    // Tier 9: SLIPPERY SURFACE (3.0 s toast) & GREEN FLAG · CLEAR (1.8 s toast) beat LAP INVALID & OFF TRACK.
    {
        const FTourHudAlert Slip = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, true, true, false, &OffTrackNoGain, &SlipperySnap);
        TestEqual(TEXT("P9 SLIPPERY SURFACE beats LapInvalid & OffTrack"), Slip.Kind, ETourHudAlertKind::SlipperySurface);
        TestEqual(TEXT("P9 SLIPPERY SURFACE exact EN string"), Slip.Text, FString(TEXT("SLIPPERY SURFACE")));
        TestEqual(TEXT("P9 SLIPPERY SURFACE tone FiaYellow"), Slip.Tone, ETourHudAlertTone::FiaYellow);
        TestEqual(TEXT("P9 SLIPPERY SURFACE flag icon"), Slip.FiaFlagIcon, EFiaFlagState::SurfaceSlippery);
        TestFalse(TEXT("P9 SLIPPERY SURFACE zero CJK under zh-CN"), ContainsCjkCodepoint(Slip.Text));

        const FTourHudAlert Green = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, true, true, false, &OffTrackNoGain, &GreenClearSnap);
        TestEqual(TEXT("P9 GREEN FLAG CLEAR beats LapInvalid & OffTrack"), Green.Kind, ETourHudAlertKind::GreenFlagClear);
        TestEqual(TEXT("P9 GREEN FLAG CLEAR exact EN string"), Green.Text, FString(TEXT("GREEN FLAG \u00B7 CLEAR")));
        TestEqual(TEXT("P9 GREEN FLAG CLEAR tone FiaGreen"), Green.Tone, ETourHudAlertTone::FiaGreen);
        TestEqual(TEXT("P9 GREEN FLAG CLEAR flag icon"), Green.FiaFlagIcon, EFiaFlagState::Green);
        TestFalse(TEXT("P9 GREEN FLAG CLEAR zero CJK under zh-CN"), ContainsCjkCodepoint(Green.Text));
    }

    // Tier 10: LAP INVALID & OFF TRACK · NO TIME GAINED appear cleanly when no live flag toast is active.
    {
        const FLiveCircuitSignalSnapshot ClearSnap = MakeValidLiveSnapshot();
        const FTourHudAlert Inv = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, true, true, false, &OffTrackNoGain, &ClearSnap);
        TestEqual(TEXT("P10 LAP INVALID shown when no live flag active"), Inv.Kind, ETourHudAlertKind::LapInvalid);

        const FTourHudAlert NoGain = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, &OffTrackNoGain, &ClearSnap);
        TestEqual(TEXT("P10 OFF TRACK NO TIME GAINED shown when no higher alert"), NoGain.Kind, ETourHudAlertKind::OffTrackNoGain);
    }

    // Guards: MenuShowcase, StartHold, Checkered, invalid snapshot, and 11-arg forwarding never leak stale flags.
    {
        FLiveCircuitSignalSnapshot MenuSnap = DoubleYellowSnap;
        MenuSnap.bInMenuShowcase = true;
        TestEqual(TEXT("MenuShowcase suppresses live HUD flag"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, nullptr, &MenuSnap).Kind,
            ETourHudAlertKind::None);

        FLiveCircuitSignalSnapshot HoldSnap = DoubleYellowSnap;
        HoldSnap.bStartHoldActive = true;
        TestEqual(TEXT("StartHold suppresses live HUD flag"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, nullptr, &HoldSnap).Kind,
            ETourHudAlertKind::None);

        FLiveCircuitSignalSnapshot CheckeredSnap = DoubleYellowSnap;
        CheckeredSnap.GlobalFlag = EFiaFlagState::Checkered;
        TestEqual(TEXT("Checkered global flag suppresses alert banner override"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, nullptr, &CheckeredSnap).Kind,
            ETourHudAlertKind::None);

        FLiveCircuitSignalSnapshot InvalidSnap = DoubleYellowSnap;
        InvalidSnap.bValid = false;
        TestEqual(TEXT("Invalid snapshot suppresses live HUD flag"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, nullptr, &InvalidSnap).Kind,
            ETourHudAlertKind::None);

        // 11-arg overload forwards nullptr cleanly and matches 12-arg(..., nullptr).
        const FTourHudAlert A11 = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, true, &Warn1);
        const FTourHudAlert A12 = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, true, &Warn1, nullptr);
        TestEqual(TEXT("11-arg forwards cleanly to 12-arg(nullptr)"), A11.Kind, A12.Kind);
        TestEqual(TEXT("11-arg text matches 12-arg(nullptr)"), A11.Text, A12.Text);

        // NaN BlinkPhase01 sanitizes cleanly to 1.0f.
        FLiveCircuitSignalSnapshot NanBlinkSnap = YellowSnap;
        NanBlinkSnap.BlinkPhase01 = std::numeric_limits<float>::quiet_NaN();
        const FTourHudAlert Sanitized = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, &NanBlinkSnap);
        TestTrue(TEXT("NaN BlinkPhase01 sanitized to 1.0f"), FMath::IsNearlyEqual(Sanitized.BlinkPhase01, 1.0f, 1.e-4f));
    }

    return true;
}

// 2. Top-Right S1/S2/S3 Sector Yellow Bar Mapping, Exact Coordinates (0 extra pixels) & BlinkPhase01 Sync.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayLiveSignalsSectorBarsTest,
    "UnrealTour.Display.LiveSignalsSectorBars",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDisplayLiveSignalsSectorBarsTest::RunTest(const FString&)
{
    using namespace TourUI;
    using TourCircuitSignals::EFiaFlagState;
    using TourCircuitSignals::FLiveCircuitSignalSnapshot;

    // A. Baseline without live signals: preserves exact (1710 + i*42, 53, 36 x 4) geometry & Primary/Secondary/Pending colors.
    {
        const FTourSectorBarsView Base = EvaluateSectorBarsView(2, nullptr);
        for (int32 I = 0; I < 3; ++I)
        {
            const FTourSectorBarView& B = Base.Bars[I];
            TestFalse(TEXT("Null live signals never marks sector yellow"), B.bYellowActive);
            TestTrue(TEXT("Exact sector bar X = 1710 + i*42"),
                FMath::IsNearlyEqual(B.RectDesign.X, 1710.f + float(I) * 42.f, 1.e-4f));
            TestTrue(TEXT("Exact sector bar Y = 53"), FMath::IsNearlyEqual(B.RectDesign.Y, 53.f, 1.e-4f));
            TestTrue(TEXT("Exact sector bar W = 36"), FMath::IsNearlyEqual(B.RectDesign.W, 36.f, 1.e-4f));
            TestTrue(TEXT("Exact sector bar H = 4"), FMath::IsNearlyEqual(B.RectDesign.H, 4.f, 1.e-4f));
            TestTrue(TEXT("Sector bar strictly inside Timing Header (1528..1888, 32..77)"),
                B.RectDesign.Inside(TourHudLayout::TimingDesignX, TourHudLayout::TimingDesignY,
                    TourHudLayout::TimingDesignW, 45.f));
        }
        TestTrue(TEXT("Completed S1 is Secondary"), Base.Bars[0].Color.Equals(RaceHud::Secondary, 1.e-4f));
        TestTrue(TEXT("Current S2 is Primary"), Base.Bars[1].Color.Equals(RaceHud::Primary, 1.e-4f));
        TestTrue(TEXT("Pending S3 is Pending"), Base.Bars[2].Color.Equals(RaceHud::Pending, 1.e-4f));
    }

    // B. Sector 2 Yellow / DoubleYellow turns S2 bar FIA Yellow #F5C400 while S1/S3 remain untouched;
    //    exact same 36x4 pixel footprint (0 new pixels).
    {
        FLiveCircuitSignalSnapshot Snap = MakeValidLiveSnapshot();
        Snap.SectorFlags[0] = EFiaFlagState::Green;
        Snap.SectorFlags[1] = EFiaFlagState::DoubleYellow;
        Snap.SectorFlags[2] = EFiaFlagState::SurfaceSlippery;
        Snap.BlinkPhase01 = 1.0f;

        const FTourSectorBarsView High = EvaluateSectorBarsView(1, &Snap);
        TestFalse(TEXT("S1 Green stays non-yellow"), High.Bars[0].bYellowActive);
        TestTrue(TEXT("S1 Current stays Primary"), High.Bars[0].Color.Equals(RaceHud::Primary, 1.e-4f));
        TestTrue(TEXT("S2 DoubleYellow activates FIA yellow bar"), High.Bars[1].bYellowActive && High.Bars[1].bDoubleYellow);
        TestTrue(TEXT("S2 high blink phase is full #F5C400"), High.Bars[1].Color.Equals(RaceHud::FiaYellow, 1.e-4f));
        TestFalse(TEXT("S3 Slippery does not false-trigger yellow sector bar"), High.Bars[2].bYellowActive);
        TestTrue(TEXT("S3 Pending stays Pending"), High.Bars[2].Color.Equals(RaceHud::Pending, 1.e-4f));

        // Low blink phase (0.25) pulses alpha cleanly to YellowPulseMinAlpha (0.35) in sync with 3D panels.
        Snap.BlinkPhase01 = TourCircuitSignals::FConfig::BlinkLowValue;
        const FTourSectorBarsView Low = EvaluateSectorBarsView(1, &Snap);
        TestTrue(TEXT("S2 low blink phase modulates pulse alpha to 0.35"),
            FMath::IsNearlyEqual(Low.Bars[1].PulseAlpha, LiveSignalHud::YellowPulseMinAlpha, 1.e-4f));
        TestTrue(TEXT("S2 low blink preserves #F5C400 RGB with pulsed alpha"),
            Low.Bars[1].Color.Equals(ScaleAlpha(RaceHud::FiaYellow, LiveSignalHud::YellowPulseMinAlpha), 1.e-4f));

        // StartHold & MenuShowcase suppress yellow sector bars cleanly.
        Snap.bStartHoldActive = true;
        TestFalse(TEXT("StartHold suppresses S2 yellow sector bar"), EvaluateSectorBarsView(1, &Snap).Bars[1].bYellowActive);
        Snap.bStartHoldActive = false;
        Snap.bInMenuShowcase = true;
        TestFalse(TEXT("MenuShowcase suppresses S2 yellow sector bar"), EvaluateSectorBarsView(1, &Snap).Bars[1].bYellowActive);
    }

    return true;
}

// 3. Zero-Overlap Geometry Proof against Minimap, WeatherStrip, ProximityRadar, StartLights & LeftWing
//    + Pure FIA Lights-Out (No "GO") StartLights Contract Verification.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDisplayLiveSignalsZeroOverlapAndLightsOutTest,
    "UnrealTour.Display.LiveSignalsZeroOverlapAndLightsOut",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourDisplayLiveSignalsZeroOverlapAndLightsOutTest::RunTest(const FString&)
{
    using namespace TourHudLayout;
    using namespace TourUI;
    using TourCircuitSignals::EFiaFlagState;
    using TourCircuitSignals::FLiveCircuitSignalSnapshot;

    // Worst-case expanded top-center FIA flag banner (max 500 x 56 centered at X=960 -> [710..1210, 70..126]).
    const FAssistHudRect MaxAlertBannerDesign{
        960.f - AlertDesignMaxW * 0.5f, AlertDesignY, AlertDesignMaxW, AlertDesignH, true
    };
    const FAssistHudRect FlagIconDesign{
        MaxAlertBannerDesign.X + LiveSignalHud::FlagIconOffsetDesignX,
        MaxAlertBannerDesign.Y + LiveSignalHud::FlagIconOffsetDesignY,
        LiveSignalHud::FlagIconDesignW,
        LiveSignalHud::FlagIconDesignH,
        true
    };
    TestTrue(TEXT("32x26 FIA flag icon strictly inside top-center alert banner"),
        FlagIconDesign.Inside(MaxAlertBannerDesign.X, MaxAlertBannerDesign.Y, MaxAlertBannerDesign.W, MaxAlertBannerDesign.H));

    // Convert 1600x900 Slate-space FTourHudRect back to 1920x1080 design-space for exact pairwise checks.
    auto ToDesign = [](const FTourHudRect& R) -> FAssistHudRect
    {
        return {
            R.X / DesignToSlate, R.Y / DesignToSlate,
            R.W / DesignToSlate, R.H / DesignToSlate, R.bVisible
        };
    };

    const FAssistHudRect TimingBoxDesign{TimingDesignX, TimingDesignY, TimingDesignW, TimingDesignH, true};
    const FAssistHudRect MinimapBoxDesign{MinimapDesignX, MinimapDesignY, MinimapDesignW, MinimapDesignH, true};
    const FAssistHudRect WeatherStripDesign{
        WeatherHud::StripDesignX, WeatherHud::StripDesignY,
        WeatherHud::StripDesignW, WeatherHud::StripDesignH, true};
    const FAssistHudRect LeftWingDesign{StripDesignX, StripDesignY, 232.f, StripDesignH, true};
    const FAssistHudRect FullStripDesign{StripDesignX, StripDesignY, StripDesignW, StripDesignH, true};
    const FAssistHudRect StandingsDesign = ToDesign(ComputeOrderRect(true, true, 8, false, false, false));

    const TourRadar::FOptionALayoutRects RadarRects = TourRadar::ComputeOptionALayoutRects(
        true, true, false, false, false, false, false);
    const FAssistHudRect RadarLeftDesign = ToDesign(RadarRects.LeftRail);
    const FAssistHudRect RadarRightDesign = ToDesign(RadarRects.RightRail);
    const FAssistHudRect RadarRearDesign = ToDesign(RadarRects.RearRail);
    const FAssistHudRect RadarDockDesign = ToDesign(RadarRects.MicroDock);

    // A. Top-center max-width FIA flag banner has 0-px overlap with every simultaneously visible HUD region.
    TestFalse(TEXT("FIA banner 0-px overlap with Standings"), MaxAlertBannerDesign.Intersects(StandingsDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with Timing"), MaxAlertBannerDesign.Intersects(TimingBoxDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with Minimap"), MaxAlertBannerDesign.Intersects(MinimapBoxDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with WeatherStrip"), MaxAlertBannerDesign.Intersects(WeatherStripDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with Bottom LeftWing"), MaxAlertBannerDesign.Intersects(LeftWingDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with Bottom InstrumentStrip"), MaxAlertBannerDesign.Intersects(FullStripDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with ProximityRadar LeftRail"), MaxAlertBannerDesign.Intersects(RadarLeftDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with ProximityRadar RightRail"), MaxAlertBannerDesign.Intersects(RadarRightDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with ProximityRadar RearRail"), MaxAlertBannerDesign.Intersects(RadarRearDesign));
    TestFalse(TEXT("FIA banner 0-px overlap with ProximityRadar MicroDock"), MaxAlertBannerDesign.Intersects(RadarDockDesign));

    // B. Strict mutual exclusion with StartLights across all active start phases (including Lights-Out GoBanner).
    const TourStart::ETourStartPhase StartPhases[] = {
        TourStart::ETourStartPhase::Staging,
        TourStart::ETourStartPhase::RedLights,
        TourStart::ETourStartPhase::AllRedHold,
        TourStart::ETourStartPhase::GoBanner,
    };
    for (TourStart::ETourStartPhase Phase : StartPhases)
    {
        const FTourStartLightsRect SL = ComputeStartLightsRect(SafeFrameW, SafeFrameH, Phase, false, false, false);
        TestTrue(TEXT("StartLights visible during active start phase"), SL.bVisible);
        TestFalse(TEXT("Alert banner strictly mutually exclusive with StartLights"),
            ComputeAlertBannerRect(true, true, SL.bVisible, false, false, false, false, false).bVisible);
    }

    // C. Top-right S1/S2/S3 sector yellow bars have 0-px overlap with Minimap, WeatherStrip, ProximityRadar, StartLights & LeftWing.
    FLiveCircuitSignalSnapshot AllYellowSnap = MakeValidLiveSnapshot();
    AllYellowSnap.SectorFlags[0] = EFiaFlagState::Yellow;
    AllYellowSnap.SectorFlags[1] = EFiaFlagState::DoubleYellow;
    AllYellowSnap.SectorFlags[2] = EFiaFlagState::Yellow;
    const FTourSectorBarsView Bars = EvaluateSectorBarsView(2, &AllYellowSnap);
    const FAssistHudRect StartLightsDesign{
        StartLightsDesignX, StartLightsDesignY, StartLightsDesignW, StartLightsDesignH, true};
    for (int32 I = 0; I < 3; ++I)
    {
        const FAssistHudRect& R = Bars.Bars[I].RectDesign;
        TestFalse(TEXT("Sector bar 0-px overlap with Minimap"), R.Intersects(MinimapBoxDesign));
        TestFalse(TEXT("Sector bar 0-px overlap with WeatherStrip"), R.Intersects(WeatherStripDesign));
        TestFalse(TEXT("Sector bar 0-px overlap with StartLights"), R.Intersects(StartLightsDesign));
        TestFalse(TEXT("Sector bar 0-px overlap with LeftWing"), R.Intersects(LeftWingDesign));
        TestFalse(TEXT("Sector bar 0-px overlap with ProximityRadar MicroDock"), R.Intersects(RadarDockDesign));
        for (int32 J = I + 1; J < 3; ++J)
        {
            TestFalse(TEXT("Sector bars strictly disjoint from each other"), R.Intersects(Bars.Bars[J].RectDesign));
        }
    }

    // D. End-to-end Wave 0 -> Wave 1B signal pipeline verification (Yellow dwell -> HUD -> Clear toast -> Dry->Wet -> Soaked).
    {
        using namespace TourCircuitSignals;
        FScopedZhCnLanguage ForceZhCn;

        FEvaluatorState State;
        FLiveCircuitSignalSnapshot Snap;
        FEvaluationInput In;
        In.Dt = 0.05f;
        In.StartSequence.Reset(true);
        In.TrackLengthM = 6000.f;
        In.bMultiCarSession = true;
        In.bQualifyingMode = false;
        In.FocusCarIndex = 0;
        In.FocusCarStationM = 2000.f;

        // Lights-Out phase (T=10.3 s): StartLights uses pure FIA lights-out (0 red pods, NO "GO" text),
        // and HUD alert banner does not inject any "GO" string.
        In.StartSequence.Advance(10.3, false);
        UpdateLiveSignals(State, In, Snap);
        TestEqual(TEXT("Lights-Out snapshot phase is GoBanner"), Snap.StartPhase, TourStart::ETourStartPhase::GoBanner);
        TestEqual(TEXT("Lights-Out snapshot forces 0 lit red pods"), int32(Snap.LitRedPods), 0);
        const FTourHudAlert LightsOutAlert = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, &Snap);
        TestEqual(TEXT("Lights-Out produces no arcade GO alert banner"), LightsOutAlert.Kind, ETourHudAlertKind::None);
        TestFalse(TEXT("Lights-Out alert text never contains GO"), LightsOutAlert.Text.Contains(TEXT("GO")));

        // Active racing: stopped rival in S2 triggers YELLOW FLAG · S2 + S2 yellow sector bar after 0.45 s dwell.
        In.StartSequence.SkipImmediate();
        In.StartSequence.RaceElapsedS = 20.0;
        FCarSignalInput Cars[2];
        Cars[0].CarIndex = 0;
        Cars[0].StationM = 2000.f;
        Cars[0].TotalProgressM = 3000.f;
        Cars[0].SpeedMps = 55.f;
        Cars[0].RefSpeedMps = 60.f;
        Cars[1].CarIndex = 1;
        Cars[1].StationM = 2200.f;
        Cars[1].TotalProgressM = 3200.f;
        Cars[1].SpeedMps = 12.f;
        Cars[1].RefSpeedMps = 55.f;
        In.Cars = Cars;
        In.NumCars = 2;

        for (int32 Step = 0; Step < 12; ++Step) // 0.60 s > 0.45 s dwell
        {
            UpdateLiveSignals(State, In, Snap);
        }
        const FTourHudAlert LiveYellow = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, &Snap);
        TestEqual(TEXT("Pipeline yellow resolves HUD YellowFlag"), LiveYellow.Kind, ETourHudAlertKind::YellowFlag);
        TestEqual(TEXT("Pipeline yellow headline is YELLOW FLAG · S2"), LiveYellow.Text, FString(TEXT("YELLOW FLAG \u00B7 S2")));
        TestFalse(TEXT("Pipeline yellow zero CJK under zh-CN"), ContainsCjkCodepoint(LiveYellow.Text));
        TestTrue(TEXT("Pipeline yellow lights top-right S2 sector bar"),
            EvaluateSectorBarsView(1, &Snap).Bars[1].bYellowActive);

        // Even when BRAKE TEMP occupies top-center slot, S2 sector bar still stays yellow for peripheral awareness.
        const FTourHudAlert BrakeOverride = EvaluateActiveAlert(
            false, true, false, 1.0, true, false, false, false, false, false, nullptr, &Snap);
        TestEqual(TEXT("BRAKE TEMP takes top-center slot over YellowFlag"), BrakeOverride.Kind, ETourHudAlertKind::BrakeTemp);
        TestTrue(TEXT("Top-right S2 bar stays yellow while BRAKE TEMP occupies top-center"),
            EvaluateSectorBarsView(1, &Snap).Bars[1].bYellowActive);

        // Obstacle clears -> after 2.0 s release hysteresis, HUD shows 1.8 s GREEN FLAG · CLEAR toast.
        Cars[1].SpeedMps = 55.f;
        for (int32 Step = 0; Step < 42; ++Step) // 2.10 s > 2.0 s release hold
        {
            UpdateLiveSignals(State, In, Snap);
        }
        const FTourHudAlert LiveGreen = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, &Snap);
        TestEqual(TEXT("Pipeline post-yellow resolves HUD GreenFlagClear"), LiveGreen.Kind, ETourHudAlertKind::GreenFlagClear);
        TestEqual(TEXT("Pipeline post-yellow headline is GREEN FLAG · CLEAR"), LiveGreen.Text, FString(TEXT("GREEN FLAG \u00B7 CLEAR")));
        TestFalse(TEXT("Pipeline S2 sector bar clears back to normal"), EvaluateSectorBarsView(1, &Snap).Bars[1].bYellowActive);

        // Dry -> Wet transition triggers 3.0 s SLIPPERY SURFACE toast, then expires; sustained Soaked does not re-hijack HUD.
        In.TrackWetness01 = 0.55f;
        In.WaterDepthMm = 0.60f;
        UpdateLiveSignals(State, In, Snap);
        const FTourHudAlert LiveSlip = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, &Snap);
        TestEqual(TEXT("Pipeline Dry->Wet resolves HUD SlipperySurface"), LiveSlip.Kind, ETourHudAlertKind::SlipperySurface);
        TestEqual(TEXT("Pipeline Dry->Wet headline is SLIPPERY SURFACE"), LiveSlip.Text, FString(TEXT("SLIPPERY SURFACE")));

        for (int32 Step = 0; Step < 64; ++Step) // 3.20 s > 3.0 s toast
        {
            UpdateLiveSignals(State, In, Snap);
        }
        In.TrackWetness01 = 0.95f;
        In.WaterDepthMm = 2.80f;
        UpdateLiveSignals(State, In, Snap);
        TestEqual(TEXT("Sustained Soaked after toast expiry does not permanently hijack top-center HUD"),
            EvaluateActiveAlert(false, true, false, 1.0, false, false, false, false, false, false, nullptr, &Snap).Kind,
            ETourHudAlertKind::None);
    }

    return true;
}
#endif
