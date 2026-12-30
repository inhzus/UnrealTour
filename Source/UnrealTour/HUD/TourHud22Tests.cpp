#include "TourDisplayInternal.h"
#include "TourDisplayRadar.h"
#include "TourSlateInvalidation.h"
#include "../TourDisplay.h"
#include "../TourRaceRules.h"
#include "../TourRaceSession.h"
#include "../Menu/TourLocalization.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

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
        WetTel.TireDisplay[1].HydroplaneFactor = 0.02;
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
#endif
