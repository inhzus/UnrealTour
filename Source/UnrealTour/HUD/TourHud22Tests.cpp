#include "TourDisplayInternal.h"
#include "TourDisplayRadar.h"
#include "TourSlateInvalidation.h"
#include "../TourDisplay.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../Menu/TourLocalization.h"
#include "../Vehicle/Physics/TourBrakeSurface.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

namespace TourHud22TestDetail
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud22Wave22ATest, "UnrealTour.Display.Hud22Wave22A",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud22Wave22ATest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud22TestDetail::ContainsCjk;

    TourHud22TestDetail::FScopedLangGuard ZhGuard(ETourLanguage::SimplifiedChinese);

    // 1. Item 591 SU7 EV SOC spacing constants & 100% EV readout contract (zero CJK).
    {
        TestTrue(TEXT("EV SOC named gap >= 4 px"), BroadcastHud::EvSocGapDesign >= 4.f);
        TestTrue(TEXT("EV SOC slot padding leaves >= 60 px inside 72 px slot"),
            (BroadcastHud::LowerThirdRpmSlotW - 2.f * BroadcastHud::EvSocSlotPadDesign) >= 60.f);
        TestTrue(TEXT("EV SOC label smaller than value for hierarchy"),
            BroadcastHud::EvSocLabelEm < BroadcastHud::EvSocValueEm);

        FBroadcastLowerThirdInput EvIn;
        EvIn.bIsGT3 = false;
        EvIn.VehicleId = ETourVehicleId::Su7Ultra;
        EvIn.DriverNameEn = TEXT("#83 L. Conti");
        EvIn.EvPowerKw = 112.0;
        EvIn.EvSocPct = 100.0;
        EvIn.SpeedKph = 214.0;
        EvIn.bStale = false;
        const FBroadcastLowerThirdView EvV = EvaluateBroadcastLowerThirdView(
            EvIn, true, true, false, false, false, false, false);
        TestTrue(TEXT("EV Lower-Third visible"), EvV.bVisible && EvV.bIsEv);
        TestEqual(TEXT("EV 100% SOC formatted cleanly"), EvV.EvSocText, FString(TEXT("100%")));
        TestFalse(TEXT("EV SOC text zero CJK under zh-CN"), ContainsCjk(EvV.EvSocText));
        TestEqual(TEXT("Variant B speed dead-center preserved"), EvV.SpeedCenterDesignX, 960.f);
    }

    // 2. Proximity Radar gating fixes (StartHold, Spectate Broadcast, non-ego TV camera) & palette unification.
    {
        TestTrue(TEXT("Radar updates in active multi-car driving"),
            TourRadar::ShouldUpdateProximityRadar(
                false, true, true, false, false, false, false, false, false, true, true,
                false, false, false));
        TestFalse(TEXT("Radar suppressed during Standing-Start Grid Hold (0 km/h false alarm fix)"),
            TourRadar::ShouldUpdateProximityRadar(
                false, true, true, false, false, false, false, false, false, true, true,
                /*bStartHoldActive=*/true, false, false));
        TestFalse(TEXT("Radar skipped when Spectate Broadcast HUD hides radar"),
            TourRadar::ShouldUpdateProximityRadar(
                false, true, true, false, false, false, false, false, false, true, true,
                false, /*bSpectateBroadcastActive=*/true, false));
        TestFalse(TEXT("Radar suppressed on non-ego TV Broadcast camera"),
            TourRadar::ShouldUpdateProximityRadar(
                false, true, true, false, false, false, false, false, false, true, true,
                false, false, /*bTvBroadcastCameraActive=*/true));

        TestTrue(TEXT("Radar rear danger color matches RaceHud::RadarDanger"),
            TourRadar::ResolveRearRailColor(TourRadar::EThreatTier::Danger) == RaceHud::RadarDanger);
        TestTrue(TEXT("Radar flank closing color matches RaceHud::RadarFlankClosing"),
            TourRadar::ResolveFlankRailColor(TourRadar::EThreatTier::Closing) == RaceHud::RadarFlankClosing);
        TestTrue(TEXT("Radar rear approaching color matches RaceHud::RadarRearApproach"),
            TourRadar::ResolveRearRailColor(TourRadar::EThreatTier::Approaching) == RaceHud::RadarRearApproach);
    }

    // 3. SU7 Ultra EV BRAKE FADE parity via named BrakeFadeAlertThreshold.
    {
        const FTourHudAlert EvFade = EvaluateActiveAlert(
            false, /*bIsGT3=*/false, /*bStale=*/false,
            BrakeFadeAlertThreshold - 0.02, /*bBrakeWarning=*/true,
            false, false, false, false, false, nullptr, nullptr, nullptr);
        TestEqual(TEXT("SU7 EV triggers BRAKE FADE below named threshold"), EvFade.Kind, ETourHudAlertKind::BrakeFade);
        TestEqual(TEXT("BRAKE FADE text is English"), EvFade.Text, FString(TEXT("BRAKE FADE")));
        TestFalse(TEXT("BRAKE FADE zero CJK"), ContainsCjk(EvFade.Text));

        const FTourHudAlert EvOkFade = EvaluateActiveAlert(
            false, /*bIsGT3=*/false, /*bStale=*/false,
            BrakeFadeAlertThreshold + 0.01, /*bBrakeWarning=*/true,
            false, false, false, false, false, nullptr, nullptr, nullptr);
        TestEqual(TEXT("Above BrakeFadeAlertThreshold falls through to BRAKE TEMP"), EvOkFade.Kind, ETourHudAlertKind::BrakeTemp);
    }

    // 4. Live Overall Fastest Lap (Purple) + priority strictly below FIA Flags & Penalties + Gap Trend damping.
    {
        TourRace::FLiveRaceAwarenessTracker Tracker;
        TArray<TourRace::FCarStanding> Rows;
        Rows.SetNum(3);
        for (int32 I = 0; I < 3; ++I)
        {
            Rows[I].CarIndex = I;
            Rows[I].Rank = I + 1;
            Rows[I].Identity.CarIndex = I;
            Rows[I].Identity.Role = TourRace::ECarRole::AI;
            Rows[I].Identity.ShortCode = (I == 0) ? TEXT("SAT") : (I == 1 ? TEXT("WEB") : TEXT("CON"));
            Rows[I].GapToLeaderS = double(I) * 0.80;
            Rows[I].BestCleanLapS = (I == 1) ? 118.412 : ((I == 0) ? 119.200 : 0.0);
        }

        int32 NewFlCar = INDEX_NONE;
        double NewFlTime = 0.0;
        TourRace::UpdateLiveRaceAwareness(Tracker, Rows, 0.10, false, NewFlCar, NewFlTime);
        TestEqual(TEXT("Fastest lap holder is Car 1"), NewFlCar, 1);
        TestTrue(TEXT("Fastest lap time matches 118.412"), FMath::IsNearlyEqual(NewFlTime, 118.412, 1.e-3));
        TestFalse(TEXT("Car 0 does not hold FL"), Rows[0].bHasFastestLap);
        TestTrue(TEXT("Car 1 holds FL"), Rows[1].bHasFastestLap);
        TestFalse(TEXT("Car 2 does not hold FL"), Rows[2].bHasFastestLap);

        // StandingsRowView exposes collision-free left purple FL bar at X=32..36 (clear of Rank X=40).
        const FStandingsRowView FlRowV = EvaluateStandingsRowView(Rows[1], 1, false);
        TestTrue(TEXT("Standings row marks bHasFastestLap"), FlRowV.bHasFastestLap && FlRowV.FastestLapBarRect.bVisible);
        TestTrue(TEXT("FL bar clears RankRect"), FlRowV.FastestLapBarRect.X + FlRowV.FastestLapBarRect.W <= FlRowV.RankRect.X);

        // Step gap closing on Car 1 (-0.30 s/s) over 2 seconds and gap opening on Car 2 (+0.25 s/s).
        for (int32 Step = 0; Step < 20; ++Step)
        {
            Rows[1].GapToLeaderS = FMath::Max(0.10, Rows[1].GapToLeaderS - 0.030);
            Rows[2].GapToLeaderS = Rows[1].GapToLeaderS + 0.80 + double(Step + 1) * 0.025;
            TourRace::UpdateLiveRaceAwareness(Tracker, Rows, 0.10, false, NewFlCar, NewFlTime);
        }
        TestEqual(TEXT("Repeat tick does not re-trigger FL toast"), NewFlCar, INDEX_NONE);
        TestTrue(TEXT("Car 1 has closing gap trend"), Rows[1].bHasGapTrend && EvaluateGapTrend(Rows[1].GapTrendSecPerSec, true) == EGapTrend::Closing);
        TestTrue(TEXT("Car 2 has opening gap trend"), Rows[2].bHasGapTrend && EvaluateGapTrend(Rows[2].GapTrendSecPerSec, true) == EGapTrend::Opening);

        // Battle Bar propagates attacker's closing gap trend.
        const FBroadcastBattleView BattleV = EvaluateBroadcastBattleView(Rows, 1, false, false);
        TestTrue(TEXT("Battle Bar visible for P1 vs P2"), BattleV.bVisible);
        TestEqual(TEXT("Battle Bar exposes Closing gap trend"), BattleV.GapTrend, EGapTrend::Closing);

        // Fastest Lap toast alert priority: shows when clear, strictly preempted by FIA Yellow/Blue/Penalty/Brake.
        FTourFastestLapToast Toast;
        Toast.Trigger(1, TEXT("WEB"), 118.412);
        const FTourHudAlert FlAlert = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, nullptr, &Toast);
        TestEqual(TEXT("Fastest Lap alert shown when clear"), FlAlert.Kind, ETourHudAlertKind::FastestLap);
        TestEqual(TEXT("Fastest Lap alert uses FiaPurple tone"), FlAlert.Tone, ETourHudAlertTone::FiaPurple);
        TestTrue(TEXT("Fastest Lap alert includes English headline & time"),
            FlAlert.Text.Contains(TEXT("FASTEST LAP")) && FlAlert.Text.Contains(TEXT("WEB")) && FlAlert.Text.Contains(TEXT("1:58.412")));
        TestFalse(TEXT("Fastest Lap alert zero CJK under zh-CN"), ContainsCjk(FlAlert.Text));

        TourCircuitSignals::FLiveCircuitSignalSnapshot BlueSnap;
        BlueSnap.bValid = true;
        BlueSnap.FocusCarFlag = TourCircuitSignals::EFiaFlagState::Blue;
        BlueSnap.bFocusCarBlueFlag = true;
        const FTourHudAlert Preempted = EvaluateActiveAlert(
            false, true, false, 1.0, false, false, false, false, false, false, nullptr, &BlueSnap, &Toast);
        TestEqual(TEXT("FIA Blue Flag preempts Fastest Lap toast"), Preempted.Kind, ETourHudAlertKind::BlueFlag);

        // Hitch guard: a single 2.3 s spike is clamped to 0.25 s and cannot skip the toast.
        Toast.Step(FTourFastestLapToast::DisplayDurationS + 0.1f);
        TestTrue(TEXT("Fastest Lap toast resists single-frame hitch"), Toast.bActive);
        for (int32 Tick = 0; Tick < 25; ++Tick)
        {
            Toast.Step(0.10f);
        }
        TestFalse(TEXT("Fastest Lap toast expires cleanly over normal frames"), Toast.bActive);
    }

    // 5. Sector Pace Coloring (Purple SB / Green PB / Caution slow) + Yellow / Double-Yellow override.
    {
        FContinuousDeltaSnapshot DeltaSnap;
        DeltaSnap.CurrentSectorS[0] = 35.100; // Matches session best
        DeltaSnap.BestSectorS[0]    = 35.100;
        DeltaSnap.CurrentSectorS[1] = 46.800; // Personal best, slower than session best 46.200
        DeltaSnap.BestSectorS[1]    = 46.800;
        const double SessionBest[3] = {35.100, 46.200, 38.000};
        ESectorPaceState Pace[3] = {};
        EvaluateFocusSectorPaceStates(3, DeltaSnap, SessionBest, Pace);
        TestEqual(TEXT("S1 is SessionBest"), Pace[0], ESectorPaceState::SessionBest);
        TestEqual(TEXT("S2 is PersonalBest"), Pace[1], ESectorPaceState::PersonalBest);
        TestEqual(TEXT("S3 is Active"), Pace[2], ESectorPaceState::Active);

        const FTourSectorBarsView PaceBars = EvaluateSectorBarsView(3, nullptr, Pace);
        TestTrue(TEXT("S1 bar colored FastestPurple"), PaceBars.Bars[0].Color == RaceHud::FastestPurple);
        TestTrue(TEXT("S2 bar colored Positive green"), PaceBars.Bars[1].Color == RaceHud::Positive);
        TestTrue(TEXT("S3 active bar colored Primary"), PaceBars.Bars[2].Color == RaceHud::Primary);

        TourCircuitSignals::FLiveCircuitSignalSnapshot DySnap;
        DySnap.bValid = true;
        DySnap.SectorFlags[0] = TourCircuitSignals::EFiaFlagState::DoubleYellow;
        DySnap.SectorFlags[1] = TourCircuitSignals::EFiaFlagState::Yellow;
        DySnap.BlinkPhase01 = 1.0f;
        const FTourSectorBarsView FlagBars = EvaluateSectorBarsView(3, &DySnap, Pace);
        TestTrue(TEXT("DoubleYellow overrides Purple S1 and sets bDoubleYellow"),
            FlagBars.Bars[0].bYellowActive && FlagBars.Bars[0].bDoubleYellow);
        TestTrue(TEXT("Single Yellow overrides Green S2 with bDoubleYellow=false"),
            FlagBars.Bars[1].bYellowActive && !FlagBars.Bars[1].bDoubleYellow);
    }

    // 6. Persistent Track-Limit Strikes (TL 1/3..3/3), Standings REC badge, MFD Stint steward readout, and Wet AQUA status.
    {
        const FTourTimingRow3Layout Strike2 = ComputeTimingRow3Layout(0.0, false, false, 2);
        TestTrue(TEXT("Timing Row 3 shows TL 2/3"), Strike2.bShowTrackLimitStrikes && !Strike2.bFinalStrikeWarning);
        TestEqual(TEXT("TL 2/3 text"), Strike2.RightBadgeText, FString(TEXT("TL 2/3")));
        TestFalse(TEXT("TL 2/3 zero CJK"), ContainsCjk(Strike2.RightBadgeText));

        const FTourTimingRow3Layout Strike3 = ComputeTimingRow3Layout(0.0, false, false, 3);
        TestTrue(TEXT("Timing Row 3 escalates TL 3/3 to Final Warning"), Strike3.bShowTrackLimitStrikes && Strike3.bFinalStrikeWarning);
        TestEqual(TEXT("TL 3/3 text"), Strike3.RightBadgeText, FString(TEXT("TL 3/3")));

        const FTourTimingRow3Layout PenaltyWins = ComputeTimingRow3Layout(3.0, false, false, 4);
        TestTrue(TEXT("Active time penalty overrides TL strikes"), PenaltyWins.bShowPenalty && !PenaltyWins.bShowTrackLimitStrikes);

        const FTourTimingRow3Layout QualiHidesTl = ComputeTimingRow3Layout(0.0, true, false, 2);
        TestFalse(TEXT("Qualifying suppresses Race TL X/3 strikes"), QualiHidesTl.bShowTrackLimitStrikes);

        FTourTelemetry WetTel;
        WetTel.bHasValidSample = true;
        WetTel.SampleStaleS = 0.01;
        WetTel.TireDisplay[0].bThermalValid = true;
        WetTel.TireDisplay[0].DisplayTempC = 65.0;
        WetTel.TireDisplay[0].HydroplaneFactor = 0.35;
        WetTel.TireDisplay[0].bHydroplaneValid = true;
        WetTel.TireDisplay[1].HydroplaneFactor = 0.02;
        WetTel.TireDisplay[1].bHydroplaneValid = true;
        const FMfdTyresBrakesView MfdWet = EvaluateMfdTyresBrakesView(WetTel);
        TestTrue(TEXT("MFD FL triggers aquaplane flag above HydroplaneWarnThreshold"), MfdWet.Corners[0].bAquaplaning);
        TestFalse(TEXT("MFD FR stays clear below HydroplaneWarnThreshold"), MfdWet.Corners[1].bAquaplaning);
        TestTrue(TEXT("MFD summary reports AQUA"), MfdWet.bAnyAquaplaning && MfdWet.AquaStatusText == TEXT("AQUA"));
        TestFalse(TEXT("MFD AQUA zero CJK"), ContainsCjk(MfdWet.AquaStatusText));

        const FContinuousDeltaSnapshot EmptyDelta;
        const FMfdStintView StintV = EvaluateMfdStintView(WetTel, EmptyDelta, 2, 3, 45.0, 118.4, 119.1, true, 3, 0.0);
        TestEqual(TEXT("MFD Stint surfaces persistent TL 3/3"), StintV.StewardText, FString(TEXT("TL 3/3")));
        TestFalse(TEXT("MFD Stint steward text zero CJK"), ContainsCjk(StintV.StewardText));
    }

    // 7. Perf 2.3B Slow-Rail Dirty Key hashing determinism & cadence gate compatibility.
    {
        FSlowHudDirtyKey K1;
        K1.TrackId = 1;
        K1.StandingsCount = 8;
        K1.FocusCarIndex = 2;
        K1.FastestLapCarIndex = 1;
        FSlowHudDirtyKey K2 = K1;
        TestEqual(TEXT("Identical FSlowHudDirtyKey produces identical hash"), K1.ComputeHash(), K2.ComputeHash());
        K2.FastestLapCarIndex = 3;
        TestNotEqual(TEXT("Changed FastestLapCarIndex alters FSlowHudDirtyKey hash"), K1.ComputeHash(), K2.ComputeHash());

        TourSlateInvalidation::FTourHudPanelCadenceGate Gate;
        Gate.Tier = TourSlateInvalidation::ETourHudCadenceTier::Medium5Hz;
        TestTrue(TEXT("Cadence gate refreshes on initial hash"), Gate.ShouldRefresh(1.0, K1.ComputeHash()));
        TestFalse(TEXT("Cadence gate skips within 5 Hz interval for same hash"), Gate.ShouldRefresh(1.05, K1.ComputeHash()));
        TestTrue(TEXT("Cadence gate refreshes immediately on dirty key change"), Gate.ShouldRefresh(1.06, K2.ComputeHash()));
    }

    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHud22Wave22BTest, "UnrealTour.Display.Hud22Wave22B",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourHud22Wave22BTest::RunTest(const FString&)
{
    using namespace TourUI;
    using namespace TourHudLayout;
    using TourHud22TestDetail::ContainsCjk;

    TourHud22TestDetail::FScopedLangGuard ZhGuard(ETourLanguage::SimplifiedChinese);

    const double DummyRatios[6] = {3.1, 2.2, 1.6, 1.25, 1.0, 0.85};
    const TourDrive::FBrakeCue EmptyCue;

    // 1. SU7 Ultra EV bidirectional power/regen bar parity & RainBlue regen contract.
    {
        // Regen -256 kW against 320 kW peak regen -> f = -0.80, zero at 251 + 0.30*417 = 376.10, fill [276.02, 376.10).
        const FEvPowerRailView RegenV = EvaluateEvPowerRailView(-256.0, false);
        TestTrue(TEXT("EV -256 kW valid & regen"), RegenV.bValid && RegenV.bRegen && RegenV.RoundedKw == -256);
        TestTrue(TEXT("EV -256 kW signed fraction == -0.8"), FMath::IsNearlyEqual(RegenV.SignedFrac, -0.8f, 1.e-4f));
        const float ZeroLocalX = 251.f + 0.30f * 417.f;
        const float RegenLen = FMath::Max(2.f, 417.f * 0.30f * FMath::Abs(RegenV.SignedFrac));
        TestTrue(TEXT("EV zero divider at local x376.1"), FMath::IsNearlyEqual(ZeroLocalX, 376.1f, 1.e-3f));
        TestTrue(TEXT("EV -256 kW left edge at x276.02"), FMath::IsNearlyEqual(ZeroLocalX - RegenLen, 276.02f, 0.02f));

        // Drive +798 kW against 1330 kW peak drive -> f = +0.60, right edge 551.24.
        const FEvPowerRailView DriveV = EvaluateEvPowerRailView(798.0, false);
        TestTrue(TEXT("EV +798 kW valid & not regen"), DriveV.bValid && !DriveV.bRegen && DriveV.RoundedKw == 798);
        TestTrue(TEXT("EV +798 kW signed fraction == +0.6"), FMath::IsNearlyEqual(DriveV.SignedFrac, 0.6f, 1.e-4f));
        const float DriveLen = FMath::Max(2.f, 417.f * 0.70f * FMath::Abs(DriveV.SignedFrac));
        TestTrue(TEXT("EV +798 kW right edge at x551.24"), FMath::IsNearlyEqual(ZeroLocalX + DriveLen, 551.24f, 0.02f));

        // Peak drive >= 0.88 triggers amber threshold (1200 / 1330 = 0.902).
        const FEvPowerRailView PeakV = EvaluateEvPowerRailView(1200.0, false);
        TestTrue(TEXT("EV +1200 kW crosses 0.88 peak amber threshold"), PeakV.bValid && PeakV.SignedFrac >= 0.88f);

        // Tiny -0.3 kW rounds to 0 -> coast (bRegen=false, SignedFrac=0).
        const FEvPowerRailView CoastV = EvaluateEvPowerRailView(-0.3, false);
        TestTrue(TEXT("EV -0.3 kW rounds to coast zero"), CoastV.bValid && !CoastV.bRegen && CoastV.SignedFrac == 0.f);

        // Non-finite DCKW -> invalid power, SOC validity remains independent.
        FTourTelemetry NanEvTel;
        NanEvTel.bHasValidSample = true;
        NanEvTel.SampleStaleS = 0.0;
        NanEvTel.VehicleId = ETourVehicleId::Su7Ultra;
        NanEvTel.DCKW = std::numeric_limits<double>::quiet_NaN();
        NanEvTel.BatterySocPct = 76.0;
        const FAssistTelemetryView NanAss = EvaluateAssistTelemetryView(NanEvTel, false);
        const FBottomHudV4View NanV = EvaluateBottomHudV4View(
            NanEvTel, ETourVehicleId::Su7Ultra, false, false, false, true, true, EmptyCue, 140.0, 0.f,
            0.35, 3.5, DummyRatios, 8200.0, NanAss);
        TestFalse(TEXT("NaN DCKW marks EV power invalid"), NanV.bEvPowerValid);
        TestFalse(TEXT("NaN DCKW does not flag regen"), NanV.bEvRegen);
        TestEqual(TEXT("NaN DCKW yields zero signed bar frac"), NanV.EvBarSignedFrac, 0.f);
        TestEqual(TEXT("NaN DCKW shows dash kW"), NanV.RightTopText, FString(TEXT("\u2014 kW")));
        TestEqual(TEXT("SOC remains valid independently of NaN DCKW"), NanV.RightBottomText, FString(TEXT("76% SOC")));
        TestFalse(TEXT("EV text zero CJK under zh-CN"), ContainsCjk(NanV.RightTopText) || ContainsCjk(NanV.RightBottomText));

        // Driving Strip and B1 Lower-Third share exact signed fraction and bEvRegen.
        FTourTelemetry RegenTel;
        RegenTel.bHasValidSample = true;
        RegenTel.SampleStaleS = 0.0;
        RegenTel.VehicleId = ETourVehicleId::Su7Ultra;
        RegenTel.DCKW = -256.0;
        RegenTel.BatterySocPct = 76.0;
        const FAssistTelemetryView RegAss = EvaluateAssistTelemetryView(RegenTel, false);
        const FBottomHudV4View DriveStripV = EvaluateBottomHudV4View(
            RegenTel, ETourVehicleId::Su7Ultra, false, false, false, true, true, EmptyCue, 213.0, 0.5f,
            0.35, 3.5, DummyRatios, 8200.0, RegAss);
        FBroadcastLowerThirdInput B1In;
        B1In.VehicleId = ETourVehicleId::Su7Ultra;
        B1In.DriverNameEn = TEXT("#83 L. Conti");
        PopulateBroadcastTelemetryInput(B1In, RegenTel, 0.5f, 0.f, false);
        const FBroadcastLowerThirdView B1V = EvaluateBroadcastLowerThirdView(B1In, true, true, false, false, false, false, false);
        TestTrue(TEXT("Driving Strip & B1 agree on EV regen flag"), DriveStripV.bEvRegen && B1V.bEvRegen);
        TestTrue(TEXT("Driving Strip & B1 share exact EV signed fraction"),
            FMath::IsNearlyEqual(DriveStripV.EvBarSignedFrac, B1V.EvBarSignedFrac, 1.e-5f));
        TestEqual(TEXT("B1 regen label uses RainBlue"), B1V.EvFlowColor, RaceHud::RainBlue);
    }

    // 2. Driving G-meter, hatched pedal modulation, and unified RaceHud::ShiftBlip palette token.
    {
        TestEqual(TEXT("RaceHud::ShiftBlip is opaque #B8ECFF"), RaceHud::ShiftBlip, RGB(0xb8ecff, 1.f));
        TestEqual(TEXT("RaceHud::GMeterBed is opaque #101012"), RaceHud::GMeterBed, RGB(0x101012, 1.f));
        TestEqual(TEXT("RaceHud::PedalCutBed is opaque #493720"), RaceHud::PedalCutBed, RGB(0x493720, 1.f));
        TestEqual(TEXT("RaceHud::PedalCutStripe is opaque #FDBA48"), RaceHud::PedalCutStripe, RGB(0xfdba48, 1.f));

        FTourTelemetry GTel;
        GTel.bHasValidSample = true;
        GTel.SampleStaleS = 0.0;
        GTel.bHudAccelInit = true;
        GTel.HudLatG = 2.0;
        GTel.HudLongG = -2.0; // Magnitude = 2.828 > 2.0 -> clamped to outer radius 48, text 2.83 G.
        const FAssistTelemetryView GAss = EvaluateAssistTelemetryView(GTel, true);
        const FBottomHudV4View GV = EvaluateBottomHudV4View(
            GTel, ETourVehicleId::MercedesAmgGt3Evo, true, false, false, true, true, EmptyCue, 180.0, 0.f,
            0.35, 3.5, DummyRatios, 8600.0, GAss);
        TestTrue(TEXT("G-meter dot shown for valid sample"), GV.bShowGDot);
        TestEqual(TEXT("G-meter R1 == 24, R2 == 48"), GV.GInnerRadiusDesign, 24.f);
        TestEqual(TEXT("G-meter R2 == 48"), GV.GOuterRadiusDesign, 48.f);
        const float DistFromCenter = FVector2D(GV.GDotDesignX - GV.GCenterDesignX, GV.GDotDesignY - GV.GCenterDesignY).Size();
        TestTrue(TEXT("High-G dot clamps to R2=48"), FMath::IsNearlyEqual(DistFromCenter, 48.f, 0.05f));
        TestEqual(TEXT("G magnitude computed before clamping"), GV.GScalarText, FString(TEXT("2.83 G")));

        GTel.SampleStaleS = 1.0; // Stale -> hide live dot and emit dash.
        const FBottomHudV4View GStaleV = EvaluateBottomHudV4View(
            GTel, ETourVehicleId::MercedesAmgGt3Evo, true, false, false, true, true, EmptyCue, 180.0, 0.f,
            0.35, 3.5, DummyRatios, 8600.0, EvaluateAssistTelemetryView(GTel, true));
        TestFalse(TEXT("Stale G-meter hides live dot"), GStaleV.bShowGDot);
        TestEqual(TEXT("Stale G-meter emits dash with G"), GStaleV.GScalarText, FString(TEXT("\u2014 G")));

        // Pedal modulation: ABS split + TC cut + blip without false raw tick.
        FTourPedalModulationInput PedIn;
        PedIn.RawBrakeInput = 0.90;
        PedIn.MeanAbsScale = 0.55;
        PedIn.bAbsArmed = true;
        PedIn.bAbsActive = true;
        PedIn.RawThrottleInput = 0.0;
        PedIn.ShiftBlip = 0.45;
        PedIn.bIsGT3 = true;
        const FTourPedalModulationView PedV = EvaluatePedalModulationView(PedIn);
        TestTrue(TEXT("ABS split active for vertical hatch"), PedV.bShowAbsSplit && PedV.RawBrakeHeight > PedV.EffectiveBrakeHeight);
        TestTrue(TEXT("Blip active on off-throttle downshift with zero raw throttle tick"),
            PedV.bShowShiftBlip && PedV.RawThrottleHeight <= 0.005f);
    }

    // 3. Left Wing restored full-height (28 px) solid opaque thermal tread bars (pre-ea5717d8 semantics, decoupled from Usage).
    {
        TestEqual(TEXT("Driving left wing tread rib height == 28 px"), DrivingWingHud::RibHeightDesign, 28.f);

        // Verify full-height thermal color ramp (cold -> optimal -> hot -> overheated) stays solid opaque (A == 1.0).
        const C ColdCol = HudThermalColor(55.0, 78.0, 102.0);
        const C OptCol  = HudThermalColor(90.0, 78.0, 102.0);
        const C HotCol  = HudThermalColor(120.0, 78.0, 102.0);
        const C OverCol = HudThermalColor(140.0, 78.0, 102.0);
        TestTrue(TEXT("Thermal tread colors are 100% opaque (alpha == 1.0)"),
            FMath::IsNearlyEqual(ColdCol.A, 1.f, 1.e-4f)
            && FMath::IsNearlyEqual(OptCol.A, 1.f, 1.e-4f)
            && FMath::IsNearlyEqual(HotCol.A, 1.f, 1.e-4f)
            && FMath::IsNearlyEqual(OverCol.A, 1.f, 1.e-4f));
        TestTrue(TEXT("Cold tread is cooler blue than optimal (B > R)"), ColdCol.B > ColdCol.R);
        TestTrue(TEXT("Overheated tread is redder than hot amber (R > G)"), OverCol.R > OverCol.G && OverCol.G < HotCol.G);

        // Left-wing cues (Water Lift / Brake Heat) stay independent of FTire::Usage validity/level.
        FTourTelemetry UsageTel;
        UsageTel.bHasValidSample = true;
        UsageTel.SampleStaleS = 0.0;
        UsageTel.Tires[0].bUsageValid = false; UsageTel.Tires[0].Usage = 0.0;
        UsageTel.TireDisplay[0].bHydroplaneValid = true;
        UsageTel.TireDisplay[0].HydroplaneFactor = 0.25;
        const FDrivingLeftWingCuesView WV = EvaluateDrivingLeftWingCuesView(UsageTel);
        TestTrue(TEXT("Water Lift stays active even when FTire::Usage is invalid/zero"), WV.bWaterLiftVisible[0]);
    }

    // 4. Per-wheel Water Lift strict > 0.08 double boundary, validity gating & geometry clearances.
    {
        TestTrue(TEXT("HydroplaneWarnThreshold matches TourBrakeSurface::Constants::HydroplaneWarnFactor (0.08)"),
            FMath::IsNearlyEqual(TourBrakeSurface::Constants::HydroplaneWarnFactor, 0.08, 1.e-12)
            && FMath::IsNearlyEqual(HydroplaneWarnThreshold, TourBrakeSurface::Constants::HydroplaneWarnFactor, 1.e-12));

        FTourTelemetry WetTel;
        WetTel.bHasValidSample = true;
        WetTel.SampleStaleS = 0.0;
        const double SampleHydro[4] = {0.27, 0.15, 0.03, 0.08}; // Exact spec rain sample: only FL/FR light.
        for (int32 I = 0; I < 4; ++I)
        {
            WetTel.TireDisplay[I].HydroplaneFactor = SampleHydro[I];
            WetTel.TireDisplay[I].bHydroplaneValid = true;
        }
        const FDrivingLeftWingCuesView LiftV = EvaluateDrivingLeftWingCuesView(WetTel);
        TestTrue(TEXT("FL 0.27 > 0.08 lights water lift"), LiftV.bWaterLiftVisible[0]);
        TestTrue(TEXT("FR 0.15 > 0.08 lights water lift"), LiftV.bWaterLiftVisible[1]);
        TestFalse(TEXT("RL 0.03 <= 0.08 hides water lift"), LiftV.bWaterLiftVisible[2]);
        TestFalse(TEXT("RR 0.08 == 0.08 strictly hidden (strictly greater than)"), LiftV.bWaterLiftVisible[3]);

        // Double-precision check just above 0.08 before float narrowing + invalid/out-of-range/stale rejection.
        TestTrue(TEXT("Double 0.0800001 > 0.08 lights water lift"), ShouldShowWheelWaterLiftCue(0.0800001, true, false));
        TestFalse(TEXT("Invalid bit suppresses water lift even at 0.50"), ShouldShowWheelWaterLiftCue(0.50, false, false));
        TestFalse(TEXT("NaN hydroplane suppressed"), ShouldShowWheelWaterLiftCue(std::numeric_limits<double>::quiet_NaN(), true, false));
        TestFalse(TEXT("Out-of-range hydroplane (>1.0) suppressed"), ShouldShowWheelWaterLiftCue(1.25, true, false));
        TestFalse(TEXT("Stale telemetry suppresses water lift"), ShouldShowWheelWaterLiftCue(0.50, true, true));

        // Clearance geometry: bed (CellX-16, CellY+20, 9, 17) leaves 1 px before notch (CellX-6) and 1 px above load rail (CellY+38).
        const FAssistHudRect& FlBed = LiftV.WaterLiftBedRectsDesign[0];
        const float FlCellX = StripDesignX + 18.f;
        const float FlCellY = StripDesignY + 20.f;
        TestEqual(TEXT("Water lift bed width == 9"), FlBed.W, 9.f);
        TestEqual(TEXT("Water lift bed height == 17"), FlBed.H, 17.f);
        TestEqual(TEXT("Water lift right edge leaves 1 px before damage notch"), (FlCellX - 6.f) - (FlBed.X + FlBed.W), 1.f);
        TestEqual(TEXT("Water lift bottom edge leaves 1 px before load rail"), (FlCellY + 38.f) - (FlBed.Y + FlBed.H), 1.f);

        // ResetHudVisualHistory clears hydroplane validity on car/focus switch.
        WetTel.ResetHudVisualHistory();
        TestFalse(TEXT("ResetHudVisualHistory clears bHydroplaneValid"), WetTel.TireDisplay[0].bHydroplaneValid);
    }

    // 5. BrakeDiscRearC + 480 C Amber / 600 C Red stateful anti-flicker hysteresis (15 C deadband) & reset.
    {
        TestEqual(TEXT("BrakeHeatAmberEnterC == 480"), BrakeHeatAmberEnterC, 480.0);
        TestEqual(TEXT("BrakeHeatAmberExitC == 465"), BrakeHeatAmberExitC, 465.0);
        TestEqual(TEXT("BrakeHeatRedEnterC == 600"), BrakeHeatRedEnterC, 600.0);
        TestEqual(TEXT("BrakeHeatRedExitC == 585"), BrakeHeatRedExitC, 585.0);

        ETourBrakeHeatCueState S = ETourBrakeHeatCueState::Cool;
        S = StepBrakeHeatCueHysteresis(S, 479.9, true, false);
        TestEqual(TEXT("479.9 C stays Cool"), S, ETourBrakeHeatCueState::Cool);
        S = StepBrakeHeatCueHysteresis(S, 480.0, true, false);
        TestEqual(TEXT("480.0 C enters Amber"), S, ETourBrakeHeatCueState::Amber);
        // Chatter below 480 C down to 465 C must stay Amber (zero flicker).
        S = StepBrakeHeatCueHysteresis(S, 478.0, true, false);
        TestEqual(TEXT("478.0 C holds Amber"), S, ETourBrakeHeatCueState::Amber);
        S = StepBrakeHeatCueHysteresis(S, 465.0, true, false);
        TestEqual(TEXT("465.0 C boundary holds Amber"), S, ETourBrakeHeatCueState::Amber);
        S = StepBrakeHeatCueHysteresis(S, 464.9, true, false);
        TestEqual(TEXT("464.9 C exits Amber to Cool"), S, ETourBrakeHeatCueState::Cool);
        S = StepBrakeHeatCueHysteresis(S, 475.0, true, false);
        TestEqual(TEXT("475.0 C after exit stays Cool until 480 C"), S, ETourBrakeHeatCueState::Cool);

        // Escalate to Red at 600 C and verify 585 C deadband anti-flicker.
        S = StepBrakeHeatCueHysteresis(S, 599.9, true, false);
        TestEqual(TEXT("599.9 C enters Amber (not Red)"), S, ETourBrakeHeatCueState::Amber);
        S = StepBrakeHeatCueHysteresis(S, 600.0, true, false);
        TestEqual(TEXT("600.0 C enters Red"), S, ETourBrakeHeatCueState::Red);
        S = StepBrakeHeatCueHysteresis(S, 596.0, true, false);
        TestEqual(TEXT("596.0 C holds Red"), S, ETourBrakeHeatCueState::Red);
        S = StepBrakeHeatCueHysteresis(S, 585.0, true, false);
        TestEqual(TEXT("585.0 C boundary holds Red"), S, ETourBrakeHeatCueState::Red);
        S = StepBrakeHeatCueHysteresis(S, 584.9, true, false);
        TestEqual(TEXT("584.9 C drops from Red to Amber"), S, ETourBrakeHeatCueState::Amber);
        S = StepBrakeHeatCueHysteresis(S, 595.0, true, false);
        TestEqual(TEXT("595.0 C after Red exit stays Amber until 600 C"), S, ETourBrakeHeatCueState::Amber);

        // Direct Cool -> Red jump, invalid/stale immediate suppression, and rear independence from front.
        TestEqual(TEXT("Cool -> 632 C jumps directly to Red"),
            StepBrakeHeatCueHysteresis(ETourBrakeHeatCueState::Cool, 632.0, true, false), ETourBrakeHeatCueState::Red);
        TestEqual(TEXT("Invalid reading forces Cool"),
            StepBrakeHeatCueHysteresis(ETourBrakeHeatCueState::Red, 650.0, false, false), ETourBrakeHeatCueState::Cool);
        TestEqual(TEXT("Stale reading forces Cool"),
            StepBrakeHeatCueHysteresis(ETourBrakeHeatCueState::Red, 650.0, true, true), ETourBrakeHeatCueState::Cool);

        FTourTelemetry BrkTel;
        BrkTel.bHasValidSample = true;
        BrkTel.SampleStaleS = 0.0;
        BrkTel.BrakeDiscFrontC = 632.0;
        BrkTel.bBrakeDiscFrontValid = true;
        BrkTel.BrakeDiscRearC = 514.0;
        BrkTel.bBrakeDiscRearValid = false; // Invalid rear MUST be suppressed, never inferred from front!
        BrkTel.UpdateBrakeHeatHysteresis(false);
        const FDrivingLeftWingCuesView BrkV1 = EvaluateDrivingLeftWingCuesView(BrkTel);
        TestTrue(TEXT("Front 632 C shows Red Critical icon"),
            BrkV1.bFrontBrakeVisible && BrkV1.FrontBrakeState == ETourBrakeHeatCueState::Red && BrkV1.FrontBrakeColor == RaceHud::Critical);
        TestFalse(TEXT("Invalid rear axle is suppressed (never inferred from front)"), BrkV1.bRearBrakeVisible);

        // Enable valid rear 514 C -> Amber FocusAmber at (220, 98), 5 px clear of wing rule (x232).
        BrkTel.bBrakeDiscRearValid = true;
        BrkTel.UpdateBrakeHeatHysteresis(false);
        const FDrivingLeftWingCuesView BrkV2 = EvaluateDrivingLeftWingCuesView(BrkTel);
        TestTrue(TEXT("Rear 514 C shows Amber FocusAmber icon"),
            BrkV2.bRearBrakeVisible && BrkV2.RearBrakeState == ETourBrakeHeatCueState::Amber && BrkV2.RearBrakeColor == RaceHud::FocusAmber);
        TestEqual(TEXT("Front disc right edge leaves 5 px to x232 rule"),
            (StripDesignX + 232.f) - (BrkV2.FrontBrakeBoundsDesign.X + BrkV2.FrontBrakeBoundsDesign.W), 5.f);
        TestEqual(TEXT("Rear disc right edge leaves 5 px to x232 rule"),
            (StripDesignX + 232.f) - (BrkV2.RearBrakeBoundsDesign.X + BrkV2.RearBrakeBoundsDesign.W), 5.f);

        // Car/session switch reset clears brake heat hysteresis cleanly.
        BrkTel.ResetHudVisualHistory();
        TestEqual(TEXT("ResetHudVisualHistory clears Front brake heat state"), BrkTel.BrakeHeatFrontState, ETourBrakeHeatCueState::Cool);
        TestEqual(TEXT("ResetHudVisualHistory clears Rear brake heat state"), BrkTel.BrakeHeatRearState, ETourBrakeHeatCueState::Cool);
        TestFalse(TEXT("ResetHudVisualHistory clears front/rear brake validity"),
            BrkTel.bBrakeDiscFrontValid || BrkTel.bBrakeDiscRearValid);
    }

    // 6. Native 1080p secondary micro-font caps (exact 7 Bold HudText bumps, unchanged width caps).
    {
        TestEqual(TEXT("DELTA nominal 11, min 9.5, cap 48"), MicroFontHud::DeltaLabelEm, 11.f);
        TestEqual(TEXT("DELTA min 9.5"), MicroFontHud::DeltaLabelMinEm, 9.5f);
        TestEqual(TEXT("DELTA cap 48"), MicroFontHud::DeltaLabelMaxW, 48.f);

        TestEqual(TEXT("PRED nominal 11"), MicroFontHud::PredLabelEm, 11.f);
        TestEqual(TEXT("PRED min 9.5"), MicroFontHud::PredLabelMinEm, 9.5f);
        TestEqual(TEXT("PRED cap 106"), MicroFontHud::PredLabelMaxW, 106.f);

        TestEqual(TEXT("S1/S2/S3 DELTA nominal 11"), MicroFontHud::SectorDeltaLabelEm, 11.f);
        TestEqual(TEXT("S1/S2/S3 DELTA min 10"), MicroFontHud::SectorDeltaLabelMinEm, 10.f);
        TestEqual(TEXT("S1/S2/S3 DELTA cap 104"), MicroFontHud::SectorDeltaLabelMaxW, 104.f);

        TestEqual(TEXT("MFD tabs nominal 11"), MicroFontHud::MfdTabEm, 11.f);
        TestEqual(TEXT("MFD tabs min 9.5"), MicroFontHud::MfdTabMinEm, 9.5f);
        TestEqual(TEXT("MFD tabs cap 29"), MicroFontHud::MfdTabMaxW, 29.f);

        TestEqual(TEXT("MFD footer nominal 11"), MicroFontHud::MfdFooterEm, 11.f);
        TestEqual(TEXT("MFD footer min 9.5"), MicroFontHud::MfdFooterMinEm, 9.5f);
        TestEqual(TEXT("MFD footer cap 288"), MicroFontHud::MfdFooterMaxW, 288.f);

        TestEqual(TEXT("Radar PROX nominal 11"), MicroFontHud::RadarProxEm, 11.f);
        TestEqual(TEXT("Radar PROX min 10"), MicroFontHud::RadarProxMinEm, 10.f);
        TestEqual(TEXT("Radar PROX cap 52"), MicroFontHud::RadarProxMaxW, 52.f);

        TestEqual(TEXT("Radar 26M nominal 11"), MicroFontHud::RadarRangeEm, 11.f);
        TestEqual(TEXT("Radar 26M min 10"), MicroFontHud::RadarRangeMinEm, 10.f);
        TestEqual(TEXT("Radar 26M cap 44"), MicroFontHud::RadarRangeMaxW, 44.f);
    }

    // 7. Layout matrix: 0 px upper-rail jump, 0 px speed-center error, >= 12 px independent panel clearances
    //    across 1080p / 4K / 21:9 at SafeZone 0% and 20%, and 0 CJK under zh-CN.
    {
        struct FViewportCase { float W; float H; float SafeZone; };
        const FViewportCase Cases[] = {
            {1920.f, 1080.f, 0.00f}, {1920.f, 1080.f, 0.20f},
            {3840.f, 2160.f, 0.00f}, {3840.f, 2160.f, 0.20f},
            {2560.f, 1080.f, 0.00f}, {2560.f, 1080.f, 0.20f}
        };

        auto RectGapPx = [](const FTourHudRect& A, const FTourHudRect& B) -> float
        {
            const float Dx = FMath::Max(0.f, FMath::Max(A.X - (B.X + B.W), B.X - (A.X + A.W)));
            const float Dy = FMath::Max(0.f, FMath::Max(A.Y - (B.Y + B.H), B.Y - (A.Y + A.H)));
            return FMath::Max(Dx, Dy);
        };

        const FTourHudRect StandingsRef{32.f, 32.f, 268.f, 389.f, true};
        const FTourHudRect DeltaRef{820.f, 28.f, 280.f, 38.f, true};
        const FTourHudRect RightRailRef{1528.f, 32.f, 360.f, 364.f, true};
        const FTourHudRect DrivingRef{500.f, 904.f, 920.f, 152.f, true};
        const FTourHudRect DockRef{1448.f, 904.f, 112.f, 152.f, true};
        const FTourHudRect MfdRef{1584.f, 852.f, 304.f, 204.f, true};
        const FTourHudRect CamRef{32.f, 1020.f, 388.f, 36.f, true};
        const FTourHudRect BattleRef{608.f, 908.f, 704.f, 44.f, true};
        const FTourHudRect FocusBRef{564.f, 964.f, 792.f, 92.f, true};

        for (const FViewportCase& C : Cases)
        {
            const FHudViewportLayout L = ResolveHudViewportLayout(C.W, C.H, C.SafeZone);
            const FTourHudRect Stand = ResolveAnchoredRectPixels(L, EHudAnchor::TopLeft, StandingsRef);
            const FTourHudRect Delta = ResolveAnchoredRectPixels(L, EHudAnchor::TopCenter, DeltaRef);
            const FTourHudRect Right = ResolveAnchoredRectPixels(L, EHudAnchor::TopRight, RightRailRef);
            const FTourHudRect Drive = ResolveAnchoredRectPixels(L, EHudAnchor::BottomCenter, DrivingRef);
            const FTourHudRect Dock  = ResolveAnchoredRectPixels(L, EHudAnchor::BottomCenter, DockRef);
            const FTourHudRect Mfd   = ResolveAnchoredRectPixels(L, EHudAnchor::BottomRight, MfdRef);
            const FTourHudRect Cam   = ResolveAnchoredRectPixels(L, EHudAnchor::BottomLeft, CamRef);
            const FTourHudRect Bat   = ResolveAnchoredRectPixels(L, EHudAnchor::BottomCenter, BattleRef);
            const FTourHudRect Foc   = ResolveAnchoredRectPixels(L, EHudAnchor::BottomCenter, FocusBRef);

            // 0 px upper-rail jump: Top Y remains fixed at 32 * scale (28 * scale for Delta) across all SafeZones.
            TestTrue(TEXT("Upper standings Y fixed (0 px jump)"), FMath::IsNearlyEqual(Stand.Y, 32.f * L.DesignToPixelScale, 0.01f));
            TestTrue(TEXT("Upper right rail Y fixed (0 px jump)"), FMath::IsNearlyEqual(Right.Y, 32.f * L.DesignToPixelScale, 0.01f));
            TestTrue(TEXT("Speed dead-center error == 0 px"),
                FMath::IsNearlyEqual(Drive.X + Drive.W * 0.5f, C.W * 0.5f, 0.01f)
                && FMath::IsNearlyEqual(Foc.X + Foc.W * 0.5f, C.W * 0.5f, 0.01f));

            // Independent visible panel clearances >= 12 px (scaled with resolution; 24 px @ 4K).
            const float MinReqPx = 12.f * L.DesignToPixelScale - 0.01f;
            TestTrue(TEXT("Driving <-> Dock >= 12 px"), RectGapPx(Drive, Dock) >= MinReqPx);
            TestTrue(TEXT("Dock <-> MFD >= 12 px"), RectGapPx(Dock, Mfd) >= MinReqPx);
            TestTrue(TEXT("Standings <-> Delta >= 12 px"), RectGapPx(Stand, Delta) >= MinReqPx);
            TestTrue(TEXT("Delta <-> RightRail >= 12 px"), RectGapPx(Delta, Right) >= MinReqPx);
            TestTrue(TEXT("Battle <-> Focus B >= 12 px"), RectGapPx(Bat, Foc) >= MinReqPx);
            TestTrue(TEXT("Spectate Cam <-> Focus B >= 12 px"), RectGapPx(Cam, Foc) >= MinReqPx);
        }

        // Verify zero CJK across driving HUD labels under zh-CN.
        TestFalse(TEXT("Brake labels zero CJK"),
            ContainsCjk(BrakeTurnLabel()) || ContainsCjk(BrakeTargetLabel())
            || ContainsCjk(BrakeCueLabel()) || ContainsCjk(FormatTimingSectorDeltaLabel(1))
            || ContainsCjk(TourRadar::DockHeaderLabel) || ContainsCjk(TourRadar::DockRangeLabel));
    }

    return true;
}
#endif
