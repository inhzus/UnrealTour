#include "TourMode.h"
#include "TourRaceRules.h"
#include "Mode/TourModeInternal.h"
#include "Track/CircuitLayout.h"
#include "Track/TourTrack.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourChecks, "UnrealTour.Drive.GripAndTiming", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    TestTrue(TEXT("Airborne tires have no grip"), ContactForce(0, 500, 1, true).IsZero());
    const auto Mixed = ContactForce(3200, 4500, .1, true);
    TestTrue(TEXT("Combined forces stay within grip"), Mixed.Size() <= 4288.001 && Mixed.Y < 0);
    TestTrue(TEXT("Grass reduces grip"), ContactForce(3200, 5000, 0, false).Size() < Mixed.Size());
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute R;
    R.Init(Samples, ATourTrack::HalfWidth);
    TestTrue(TEXT("Grid on route"), R.At(0).Equals(FVector2D(TourModeInternal::GridOrigin), .1));
    TestTrue(TEXT("Start is tangent to +X"), R.Project(FVector2D(TourModeInternal::GridOrigin)).Tangent.X > .999);
    TestTrue(TEXT("A tire can touch runoff independently"),
        R.Project(FVector2D(TourModeInternal::GridOrigin) + FVector2D(0, R.HalfWidth + 2), 0).Distance > R.HalfWidth);
    TestTrue(TEXT("Remainder wraps to last segment"), R.At(-50).Equals(R.At(R.Length - 50), .01));
    FLap L;
    L.Advance(.04, R.Length - 75, R.Length, true);
    L.Advance(.04, 15, R.Length, true);
    TestEqual(TEXT("Reversing over grid gives no lap"), L.Count, 0);
    L.ResetRun();
    const int32 N = Samples.Num();
    for (int32 Lap = 0; Lap < 2; ++Lap)
    {
        for (int32 I = 1; I <= N; ++I)
        {
            const FVector2D P(Samples[I % N]);
            const auto OnRoute = R.Project(P);
            if (OnRoute.Distance > .1 || !OnRoute.Point.Equals(P, .1))
            {
                AddError(TEXT("Route projection left the centerline"));
                return false;
            }
            L.Advance(.1, OnRoute.Along, R.Length, Lap != 0 || I != N / 2);
        }
        TestEqual(TEXT("Invalid lap then clean lap"), L.Count, Lap);
    }
    TestTrue(TEXT("Accurate lap time"), FMath::IsNearlyEqual(L.Best, .1 * N, .001));
    L.ResetRun();
    L.Advance(.01, R.Length * .25, R.Length, true);
    TestFalse(TEXT("Jumping ahead invalidates the lap"), L.bValid);
    TestTrue(TEXT("Restart retains the best lap"), L.Best > 0.);
    L.ResetRun();
    L.Advance(.10, 0., R.Length, true);
    L.Advance(.01, 500., R.Length, true);
    TestTrue(TEXT("50 m/s after a long frame stays valid"), L.bValid);
    L.Advance(.10, 1000., R.Length, true);
    TestFalse(TEXT("A long next frame cannot excuse a teleport"), L.bValid);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackLimitsTest, "UnrealTour.Drive.TrackLimits",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourTrackLimitsTest::RunTest(const FString&)
{
    using namespace TourDrive;
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute R;
    R.Init(Samples, ATourTrack::HalfWidth);
    const TourCircuit::FLayout Course;

    auto EvalCar = [&](FTrackLimits& Limits, double Dt, double Station, double LatOffsetCm)
    {
        const int32 EdgeIdx = Course.Sample(Station);
        const FVector Center = Course.At(EdgeIdx);
        const FVector Fwd = Course.Along(EdgeIdx);
        const FVector Right = Course.Right(EdgeIdx);
        const FVector2D Pos2D(Center.X + Right.X * LatOffsetCm, Center.Y + Right.Y * LatOffsetCm);
        const FVector2D Fwd2D = FVector2D(Fwd.X, Fwd.Y).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
        constexpr double Front = 138., Rear = 132., HalfTrack = 92.;
        const double LongOff[4] = {Front, Front, -Rear, -Rear};
        const double LatOff[4] = {-HalfTrack, HalfTrack, -HalfTrack, HalfTrack};
        double Excess[4] = {};
        for (int32 I = 0; I < 4; ++I)
        {
            const FVector2D WPos = Pos2D + Fwd2D * LongOff[I] + Right2D * LatOff[I];
            const auto WP = R.Project(WPos, EdgeIdx);
            const double HalfW = TourCircuit::FLayout::Width(WP.Edge);
            const double Across = FVector2D::CrossProduct(WP.Tangent, WPos - WP.Point);
            const double Probe = Across >= 0. ? (HalfW + 51.5) : -(HalfW + 51.5);
            const bool bKerb = FTourChaseCamera::KerbAt(WP.Along, Probe, HalfW) > .05;
            const double Edge = HalfW + (bKerb ? FTrackLimits::KerbWidthCm : 0.) + FTrackLimits::TireTreadHalfCm;
            Excess[I] = WP.Distance - Edge;
        }
        return Limits.Update(Dt, Excess);
    };

    // 1. Normal driving on Hamilton Straight stays valid.
    FTrackLimits Limits;
    FLap Lap;
    Lap.ResetRun();
    const double StraightHalfW = TourCircuit::FLayout::Width(Course.Sample(10000.));
    TestTrue(TEXT("Centerline driving stays valid"), EvalCar(Limits, .05, 10000., 0.));
    // 2. Two wheels over the white line on a straight (inner 2 wheels still on asphalt) stays valid.
    TestTrue(TEXT("Two wheels over white line stays valid (FIA rule)"), EvalCar(Limits, .05, 10000., StraightHalfW));

    // 3. Drive smoothly from grid to Abbey (Bend 0) and ride the legal apex kerb:
    // car center is past asphalt HalfWidth, yet inner wheels remain on asphalt/kerb -> strictly legal!
    const auto& Bend = Course.Bends[0];
    const double ApexStation = (Bend.Entry + Bend.Exit) * .5;
    const double ApexHalfW = TourCircuit::FLayout::Width(Course.Sample(ApexStation));
    const double InsideSign = Bend.SignedAngle >= 0. ? 1. : -1.;
    for (double S = 200.; S < ApexStation; S += 200.)
        Lap.Advance(.05, S, R.Length, true);
    for (int32 K = 0; K < 10; ++K)
    {
        const bool Ok = EvalCar(Limits, .05, ApexStation, InsideSign * (ApexHalfW + 85.));
        TestTrue(TEXT("Riding legal painted kerb stays valid"), Ok);
        Lap.Advance(.05, ApexStation + K * 50., R.Length, Ok);
    }
    TestTrue(TEXT("Lap remains valid after kerb riding"), Lap.bValid);

    // 4. Brief <0.25s tiny 4-wheel graze does not falsely invalidate.
    Limits.Reset();
    const double SlightOut = StraightHalfW + 92. + FTrackLimits::TireTreadHalfCm + 25.; // all 4 wheels 25cm past white line
    TestTrue(TEXT("Single-frame 25cm graze absorbed by debounce"), EvalCar(Limits, .05, 12000., SlightOut));
    TestTrue(TEXT("Returning to asphalt resets debounce"), EvalCar(Limits, .05, 12100., 0.));

    // 5. Sustained >=0.25s 4-wheel off-track excursion invalidates the lap.
    Limits.Reset();
    bool SustainedOk = true;
    for (int32 K = 0; K < 6; ++K) SustainedOk = EvalCar(Limits, .05, 13000. + K * 40., SlightOut);
    TestFalse(TEXT("Sustained 4-wheel off-track triggers invalid"), SustainedOk);
    Lap.Advance(.05, 13300., R.Length, SustainedOk);
    TestFalse(TEXT("Lap marked invalid after sustained 4-wheel off-track"), Lap.bValid);

    // 6. Deep 4-wheel corner cut (>=1.0 m beyond limit) invalidates immediately.
    Limits.Reset();
    const double DeepCut = StraightHalfW + 92. + FTrackLimits::TireTreadHalfCm + 120.;
    TestFalse(TEXT("Deep 4-wheel corner cut invalidates immediately"), EvalCar(Limits, .01, 15000., DeepCut));

    // 7. Crossing Start/Finish resets cleanly so the next lap starts valid and counts cleanly.
    Limits.Reset();
    Lap.Advance(.05, R.Length - 150., R.Length, true);
    Lap.Advance(.05, 50., R.Length, true);
    TestTrue(TEXT("Crossing Start/Finish resets Lap.bValid for the next lap"), Lap.bValid);
    TestEqual(TEXT("Invalidated lap did not increment completed count"), Lap.Count, 0);
    // Complete a full clean lap after reset and confirm it is credited.
    for (int32 I = 1; I <= Samples.Num(); ++I)
    {
        const auto OnRoute = R.Project(FVector2D(Samples[I % Samples.Num()]));
        Lap.Advance(.1, OnRoute.Along, R.Length, true);
    }
    TestTrue(TEXT("Subsequent clean lap stays valid"), Lap.bValid);
    TestEqual(TEXT("Subsequent clean lap is credited"), Lap.Count, 1);

    // 8. Race mode FLap::Advance(bRaceCountingMode=true): off-track lap ALWAYS counts on S/F crossing
    //    (>= 85% track length) so cars never teleport backwards in Standings, while dirty laps cannot claim Best!
    {
        FLap RaceLap;
        RaceLap.ResetGridSlot(-800.0, R.Length);
        // Launch over S/F does not prematurely credit Lap 1.
        RaceLap.Advance(0.1, R.Length - 400.0, R.Length, true, true);
        RaceLap.Advance(0.1, 100.0, R.Length, true, true);
        TestEqual(TEXT("Race staggered launch crossing does not credit Lap 1"), RaceLap.Count, 0);

        const int32 N = Samples.Num();
        for (int32 I = 2; I <= N + 1; ++I)
        {
            const auto On = R.Project(FVector2D(Samples[I % N]));
            const bool bOffAtMid = (I == N / 2);
            RaceLap.Advance(0.1, On.Along, R.Length, !bOffAtMid, true);
        }
        TestEqual(TEXT("Race mode dirty lap STILL increments Lap.Count (no rank teleport)"), RaceLap.Count, 1);
        TestFalse(TEXT("Race mode dirty lap marked bLastLapClean=false"), RaceLap.bLastLapClean);
        TestEqual(TEXT("Race mode dirty lap excluded from Best (Fastest Clean Lap)"), RaceLap.Best, 0.0);
        TestTrue(TEXT("Race mode next lap starts clean after S/F"), RaceLap.bCleanLap && RaceLap.bValid);

        // Complete Lap 2 cleanly: both Count and Best update.
        for (int32 I = 2; I <= N + 1; ++I)
        {
            const auto On = R.Project(FVector2D(Samples[I % N]));
            RaceLap.Advance(0.1, On.Along, R.Length, true, true);
        }
        TestEqual(TEXT("Race mode clean Lap 2 increments Lap.Count"), RaceLap.Count, 2);
        TestTrue(TEXT("Race mode clean Lap 2 sets Best lap"), RaceLap.bLastLapClean && RaceLap.Best > 0.0);
    }

    // 9. Qualifying final-300m cut invalidates BOTH outgoing and next flying lap.
    {
        FLap QualiLap;
        QualiLap.ResetRun();
        const double TrackLenM = R.Length * 0.01;
        QualiLap.Advance(0.1, R.Length - 40000.0, R.Length, true, false);
        TestFalse(TEXT("On track before final 300 m has bNextLapInvalid=false"), QualiLap.bNextLapInvalid);
        // 4-wheels-out at TrackLength - 150 m (inside final 300 m before S/F).
        QualiLap.Advance(0.1, R.Length - 15000.0, R.Length, false, false);
        TestFalse(TEXT("Qualifying final-300m cut invalidates current lap"), QualiLap.bValid);
        TestTrue(TEXT("Qualifying final-300m cut arms bNextLapInvalid"), QualiLap.bNextLapInvalid);
        // Cross S/F cleanly back on asphalt: next flying lap must start invalid!
        QualiLap.Advance(0.1, R.Length - 200.0, R.Length, true, false);
        QualiLap.Advance(0.1, 200.0, R.Length, true, false);
        TestEqual(TEXT("Qualifying invalidated lap not counted"), QualiLap.Count, 0);
        TestFalse(TEXT("Qualifying next flying lap starts invalid after final-300m cut"), QualiLap.bValid);
        TestFalse(TEXT("Qualifying bNextLapInvalid consumed on S/F crossing"), QualiLap.bNextLapInvalid);

        TourRaceRules::FTrackLimitSteward QualiSteward;
        QualiSteward.Reset(TourRaceRules::EStewardRuleSet::Qualifying);
        TourRaceRules::FStewardTickInput QIn;
        QIn.Dt = 0.05;
        QIn.TrackLengthM = TrackLenM;
        QIn.StationM = TrackLenM - 120.0; // inside final 300 m
        QIn.SpeedMps = 55.0;
        QIn.WheelsOutsideCount = 4;
        QIn.bFourWheelsOut = true;
        const TourRaceRules::FStewardEvent QEv = QualiSteward.Tick(QIn);
        TestEqual(TEXT("Qualifying steward emits QualiLapAndNextInvalid in final 300 m"),
            QEv.Verdict, TourRaceRules::EStewardVerdict::QualiLapAndNextInvalid);
        TestTrue(TEXT("Qualifying steward ledger flags bNextLapInvalid"), QualiSteward.GetLedger().bNextLapInvalid);
    }

    // 10. FIA Option A1 Race Steward: advantage filter (gravel / speed loss / recovery),
    //     3-strike warning ladder -> +3.0s -> +5.0s, and blatant inside chicane cut (+5.0s).
    {
        using namespace TourRaceRules;
        const double TrackLenM = 5891.0;
        double ClockS = 10.0;

        auto RunExcursion = [&](FTrackLimitSteward& Steward,
            double StartStationM, double EntrySpeedMps, double ExitSpeedMps,
            double StationAdvancePerTickM, double DrivenArcPerTickM, int32 OffTicks,
            double CurvInvM, double LatM, double GravelFrac, bool bTriggerRecovery,
            double PreviewSpeedMps = -1.0) -> FStewardEvent
        {
            FStewardEvent LastVerdict;
            const double Dt = 0.05;
            const double EffectivePreviewMps = (PreviewSpeedMps >= 0.0) ? PreviewSpeedMps : EntrySpeedMps;
            double StationM = StartStationM;
            for (int32 T = 0; T < OffTicks; ++T)
            {
                ClockS += Dt;
                StationM = FMath::Fmod(StationM + StationAdvancePerTickM, TrackLenM);
                FStewardTickInput In;
                In.Dt = Dt;
                In.RaceElapsedS = ClockS;
                In.TrackLengthM = TrackLenM;
                In.StationM = StationM;
                In.LateralOffsetM = LatM;
                In.SpeedMps = FMath::Lerp(EntrySpeedMps, ExitSpeedMps, double(T + 1) / double(OffTicks));
                In.TrackPreviewSpeedMps = EffectivePreviewMps;
                In.SignedCurvatureInvM = CurvInvM;
                In.DrivenStep2DM = DrivenArcPerTickM;
                In.MinWheelExcessM = 0.6;
                In.WheelsOutsideCount = 4;
                In.PeakGravelFraction = GravelFrac;
                In.bFourWheelsOut = true;
                const FStewardEvent Ev = Steward.Tick(In);
                if (Ev.Verdict != EStewardVerdict::None) LastVerdict = Ev;
                if (bTriggerRecovery && T == OffTicks / 2) Steward.NotifyTrackRecovery();
            }
            // Rejoin cleanly past RejoinHysteresisS (0.35 s = 8 ticks @ 0.05 s).
            for (int32 T = 0; T < 10; ++T)
            {
                ClockS += Dt;
                StationM = FMath::Fmod(StationM + ExitSpeedMps * Dt, TrackLenM);
                FStewardTickInput In;
                In.Dt = Dt;
                In.RaceElapsedS = ClockS;
                In.TrackLengthM = TrackLenM;
                In.StationM = StationM;
                In.LateralOffsetM = 0.0;
                In.SpeedMps = ExitSpeedMps;
                In.TrackPreviewSpeedMps = EffectivePreviewMps;
                In.SignedCurvatureInvM = 0.0;
                In.DrivenStep2DM = ExitSpeedMps * Dt;
                In.MinWheelExcessM = -2.0;
                In.WheelsOutsideCount = 0;
                In.PeakGravelFraction = 0.0;
                In.bFourWheelsOut = false;
                const FStewardEvent Ev = Steward.Tick(In);
                if (Ev.Verdict != EStewardVerdict::None) LastVerdict = Ev;
            }
            // Wait out ExcursionCooldownS (1.0 s) on track.
            for (int32 T = 0; T < 25; ++T)
            {
                ClockS += Dt;
                StationM = FMath::Fmod(StationM + ExitSpeedMps * Dt, TrackLenM);
                FStewardTickInput In;
                In.Dt = Dt;
                In.RaceElapsedS = ClockS;
                In.TrackLengthM = TrackLenM;
                In.StationM = StationM;
                In.SpeedMps = ExitSpeedMps;
                In.DrivenStep2DM = ExitSpeedMps * Dt;
                In.WheelsOutsideCount = 0;
                In.bFourWheelsOut = false;
                Steward.Tick(In);
            }
            return LastVerdict;
        };

        FTrackLimitSteward Steward;
        Steward.Reset(EStewardRuleSet::RaceFiaA1);

        // 10a. Gravel trap wide exit: 0 strikes, +0.0 s (OffTrackNoGain).
        const FStewardEvent GravelEv = RunExcursion(Steward, 1000.0, 50.0, 30.0, 1.8, 2.0, 10, 0.01, -9.0, 0.45, false);
        TestEqual(TEXT("Gravel trap wide exit emits OffTrackNoGain"), GravelEv.Verdict, EStewardVerdict::OffTrackNoGain);
        TestEqual(TEXT("Gravel trap adds 0 strikes"), Steward.GetLedger().WarningCount, 0);
        TestEqual(TEXT("Gravel trap adds 0.0 s penalty"), Steward.GetLedger().TotalPenaltyS, 0.0);

        // 10b. Speed-loss runoff without shortcut: 0 strikes, +0.0 s (OffTrackNoGain).
        const FStewardEvent LossEv = RunExcursion(Steward, 1500.0, 50.0, 35.0, 1.9, 2.0, 10, 0.01, -9.0, 0.0, false);
        TestEqual(TEXT("Speed-loss runoff emits OffTrackNoGain"), LossEv.Verdict, EStewardVerdict::OffTrackNoGain);
        TestEqual(TEXT("Speed-loss runoff adds 0 strikes"), Steward.GetLedger().WarningCount, 0);

        // 10c. Track recovery during off-track: 0 strikes, +0.0 s (OffTrackNoGain).
        const FStewardEvent RecovEv = RunExcursion(Steward, 2000.0, 50.0, 50.0, 3.0, 2.5, 10, 0.01, +9.0, 0.0, true);
        TestEqual(TEXT("Track recovery excursion emits OffTrackNoGain"), RecovEv.Verdict, EStewardVerdict::OffTrackNoGain);
        TestEqual(TEXT("Track recovery adds 0 strikes"), Steward.GetLedger().WarningCount, 0);

        // 10d. 5 advantage-gaining inside corner cuts (moderate ~5 m chord):
        //      Warning1 -> Warning2 -> Warning3Final -> Penalty3s (+3.0s) -> Penalty5s (+5.0s) = +8.0s total!
        const EStewardVerdict ExpectedLadder[5] = {
            EStewardVerdict::Warning1,
            EStewardVerdict::Warning2,
            EStewardVerdict::Warning3Final,
            EStewardVerdict::Penalty3s,
            EStewardVerdict::Penalty5s
        };
        for (int32 StrikeIdx = 0; StrikeIdx < 5; ++StrikeIdx)
        {
            const FStewardEvent Ev = RunExcursion(Steward, 2500.0 + StrikeIdx * 200.0,
                50.0, 50.0, 3.0, 2.5, 10, 0.01, +9.0, 0.0, false);
            TestEqual(*FString::Printf(TEXT("Strike %d verdict matches FIA A1 ladder"), StrikeIdx + 1),
                Ev.Verdict, ExpectedLadder[StrikeIdx]);
        }
        TestEqual(TEXT("5 strikes accumulate WarningCount == 5"), Steward.GetLedger().WarningCount, 5);
        TestEqual(TEXT("Strikes 4 (+3s) + 5 (+5s) total +8.0 s"), Steward.GetLedger().TotalPenaltyS, 8.0);

        // 10e. Blatant inside chicane cut (>= 18 m chord savings) immediately adds +5.0 s bypassing warnings!
        FTrackLimitSteward CutSteward;
        CutSteward.Reset(EStewardRuleSet::RaceFiaA1);
        const FStewardEvent CutEv = RunExcursion(CutSteward, 4000.0, 50.0, 50.0, 5.0, 2.5, 10, 0.015, +10.0, 0.0, false);
        TestEqual(TEXT("Blatant inside chicane cut emits SevereCutPenalty5s immediately"),
            CutEv.Verdict, EStewardVerdict::SevereCutPenalty5s);
        TestEqual(TEXT("Blatant chicane cut adds +5.0 s penalty"), CutSteward.GetLedger().TotalPenaltyS, 5.0);
        TestEqual(TEXT("Blatant chicane cut bypasses warning strike count"), CutSteward.GetLedger().WarningCount, 0);
        TestEqual(TEXT("Blatant chicane cut increments SevereCutCount"), CutSteward.GetLedger().SevereCutCount, 1);

        // 10f. Asphalt escape-road slow-yield (Monza T1/T4 bollard slalom: ChordSavings >= 18 m,
        //      LiveGainS <= 0.0, visibly slowing): MUST NOT draw false +5.0 s SevereCutPenalty5s!
        FTrackLimitSteward EscapeSteward;
        EscapeSteward.Reset(EStewardRuleSet::RaceFiaA1);
        const FStewardEvent EscapeEv = RunExcursion(EscapeSteward, 4200.0, 45.0, 14.0, 1.6, 1.0, 40,
            0.015, +10.0, 0.0, false, 20.0);
        TestEqual(TEXT("Escape-road slow-yield emits OffTrackNoGain instead of SevereCutPenalty5s"),
            EscapeEv.Verdict, EStewardVerdict::OffTrackNoGain);
        TestEqual(TEXT("Escape-road slow-yield incurs 0.0 s penalty"), EscapeSteward.GetLedger().TotalPenaltyS, 0.0);
        TestEqual(TEXT("Escape-road slow-yield records 0 SevereCutCount"), EscapeSteward.GetLedger().SevereCutCount, 0);
        TestEqual(TEXT("Escape-road slow-yield records 0 WarningCount"), EscapeSteward.GetLedger().WarningCount, 0);

        // 10g. Escape-road time-loss yield with partial rejoin acceleration (ChordSavings >= 18 m,
        //      EstTimeGainS <= 0.0 throughout): MUST NOT draw +5.0 s SevereCutPenalty5s!
        FTrackLimitSteward YieldAccelSteward;
        YieldAccelSteward.Reset(EStewardRuleSet::RaceFiaA1);
        const FStewardEvent YieldAccelEv = RunExcursion(YieldAccelSteward, 4400.0, 42.0, 38.0, 1.6, 1.0, 40,
            0.015, +10.0, 0.0, false, 20.0);
        TestNotEqual(TEXT("Time-losing escape excursion never emits SevereCutPenalty5s"),
            YieldAccelEv.Verdict, EStewardVerdict::SevereCutPenalty5s);
        TestEqual(TEXT("Time-losing escape excursion incurs 0.0 s penalty"), YieldAccelSteward.GetLedger().TotalPenaltyS, 0.0);
        TestEqual(TEXT("Time-losing escape excursion records 0 SevereCutCount"), YieldAccelSteward.GetLedger().SevereCutCount, 0);

        // 10h. High-speed straight-line chicane cut (enters at 55 m/s, cuts 20 m/s chicane at 42 m/s,
        //      ChordSavings >= 18 m, LiveGainS > 0.0): STILL receives immediate +5.0 s SevereCutPenalty5s!
        FTrackLimitSteward FastCutSteward;
        FastCutSteward.Reset(EStewardRuleSet::RaceFiaA1);
        const FStewardEvent FastCutEv = RunExcursion(FastCutSteward, 4600.0, 55.0, 42.0, 4.6, 2.2, 12,
            0.015, +10.0, 0.0, false, 20.0);
        TestEqual(TEXT("High-speed straight-line chicane cutter emits SevereCutPenalty5s immediately"),
            FastCutEv.Verdict, EStewardVerdict::SevereCutPenalty5s);
        TestEqual(TEXT("High-speed straight-line chicane cutter receives +5.0 s penalty"),
            FastCutSteward.GetLedger().TotalPenaltyS, 5.0);
        TestEqual(TEXT("High-speed straight-line chicane cutter increments SevereCutCount"),
            FastCutSteward.GetLedger().SevereCutCount, 1);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStandingStartStateMachineTest, "UnrealTour.Drive.StandingStartStateMachine",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourStandingStartStateMachineTest::RunTest(const FString&)
{
    using namespace TourStart;

    // 1. Verify exact 10.0 s five-red-lights timeline at 60 Hz & 120 Hz.
    for (int32 Fps : {60, 120})
    {
        const double Dt = 1.0 / double(Fps);
        FTourStartSequenceState St;
        St.Reset(true);
        TestEqual(TEXT("Starts in Staging"), St.Phase, ETourStartPhase::Staging);
        TestTrue(TEXT("Hold active at T=0"), St.IsHoldActive());
        TestEqual(TEXT("Zero lights lit at T=0"), St.LitRedLights, 0);
        TestEqual(TEXT("Countdown ceiling 10 at T=0"), St.CountdownCeilingSeconds(), 10);

        TArray<double> LightTimes;
        double GoTime = -1.0;
        for (int32 Frame = 1; Frame <= Fps * 12; ++Frame)
        {
            const FStartSequenceEvent Ev = St.Advance(Dt, false);
            const double T = Frame * Dt;
            if (Ev.Kind == EStartEventKind::RedLightLit)
            {
                TestEqual(TEXT("Sequential light index"), Ev.LightIndex, LightTimes.Num() + 1);
                LightTimes.Add(T);
            }
            else if (Ev.Kind == EStartEventKind::LightsOutGo)
            {
                TestTrue(TEXT("LightsOutGo fires exactly once"), GoTime < 0.0);
                GoTime = T;
            }
            if (T < 9.95)
            {
                TestTrue(TEXT("Held before 10s"), St.IsHoldActive());
                TestEqual(TEXT("RaceElapsedS frozen at 0 while held"), St.RaceElapsedS, 0.0);
            }
            if (T > 10.05 && T < 10.95)
            {
                TestEqual(TEXT("GoBanner active after launch"), St.Phase, ETourStartPhase::GoBanner);
                TestFalse(TEXT("Hold released at GoBanner"), St.IsHoldActive());
                TestTrue(TEXT("GoBanner full alpha during hold"), FMath::IsNearlyEqual(St.GoBannerAlpha, 1.0f, 1e-3f));
            }
        }
        TestEqual(TEXT("Exactly 5 red light events fired"), LightTimes.Num(), 5);
        for (int32 I = 0; I < LightTimes.Num(); ++I)
        {
            const double Expected = 5.0 + double(I);
            TestTrue(TEXT("Red light fires at exact 1 Hz cadence"), FMath::Abs(LightTimes[I] - Expected) <= Dt + 1e-6);
        }
        TestTrue(TEXT("LightsOutGo fires at exact 10.0 s"), FMath::Abs(GoTime - 10.0) <= Dt + 1e-6);
        TestEqual(TEXT("Transitions to Active after 11.5 s"), St.Phase, ETourStartPhase::Active);
        TestFalse(TEXT("HUD hidden once Active"), St.IsHudVisible());
        TestTrue(TEXT("RaceElapsedS measures time since 10.0 s"), FMath::IsNearlyEqual(St.RaceElapsedS, 2.0, Dt + 1e-6));

        // Reset after race launch (e.g. R key ReturnToGrid in Solo/Race/Spectate) restarts 10.0 s cleanly.
        St.Reset(true);
        TestEqual(TEXT("Reset returns to Staging"), St.Phase, ETourStartPhase::Staging);
        TestTrue(TEXT("Reset re-engages start hold"), St.IsHoldActive());
        TestEqual(TEXT("Reset clears LitRedLights"), St.LitRedLights, 0);
        TestEqual(TEXT("Reset clears RaceElapsedS"), St.RaceElapsedS, 0.0);
        TestEqual(TEXT("Reset clears ElapsedS"), St.ElapsedS, 0.0);
    }

    // 2. Verify F1 Settings pause freezes countdown cleanly.
    {
        FTourStartSequenceState St;
        St.Reset(true);
        St.Advance(4.5, false);
        const FStartSequenceEvent PausedEv = St.Advance(2.0, true);
        TestEqual(TEXT("No event while paused"), PausedEv.Kind, EStartEventKind::None);
        TestTrue(TEXT("ElapsedS frozen while paused"), FMath::IsNearlyEqual(St.ElapsedS, 4.5, 1e-9));
        TestEqual(TEXT("Still Staging while paused"), St.Phase, ETourStartPhase::Staging);
        const FStartSequenceEvent ResumedEv = St.Advance(0.6, false);
        TestEqual(TEXT("Light 1 fires after unpause"), ResumedEv.Kind, EStartEventKind::RedLightLit);
        TestEqual(TEXT("Light 1 index"), ResumedEv.LightIndex, 1);
    }

    // 3. Verify SkipImmediate & CLI auto-skip priority matrix.
    {
        FTourStartSequenceState Skipped;
        Skipped.Reset(false);
        TestEqual(TEXT("SkipImmediate enters Active"), Skipped.Phase, ETourStartPhase::Active);
        TestFalse(TEXT("SkipImmediate has no hold"), Skipped.IsHoldActive());
        Skipped.Advance(1.25, false);
        TestTrue(TEXT("Skipped RaceElapsedS tracks total time"), FMath::IsNearlyEqual(Skipped.RaceElapsedS, 1.25, 1e-9));

        TestTrue(TEXT("Interactive game enables countdown"),
            ShouldEnableFromCommandLine(TEXT("-game -TourMenu"), false, false, false, false, false, false, false, 0));
        TestFalse(TEXT("-TourSkipStartCountdown disables countdown"),
            ShouldEnableFromCommandLine(TEXT("-game -TourSkipStartCountdown"), false, false, false, false, false, false, false, 0));
        TestFalse(TEXT("Auto-skip in Smoke"),
            ShouldEnableFromCommandLine(TEXT("-game -TourSmoke"), false, true, false, false, false, false, false, 0));
        TestFalse(TEXT("Auto-skip in bounded AI laps"),
            ShouldEnableFromCommandLine(TEXT("-game -TourAI -TourAILaps=2"), false, false, false, false, false, false, false, 2));
        TestFalse(TEXT("Auto-skip in regular TourHudShot"),
            ShouldEnableFromCommandLine(TEXT("-game -TourHudShot=out.png"), false, false, false, false, false, false, false, 0));
        TestTrue(TEXT("-TourForceStartCountdown overrides TourHudShot & AI laps"),
            ShouldEnableFromCommandLine(TEXT("-game -TourForceStartCountdown -TourHudShot=out.png"), false, false, false, false, false, false, false, 2));
        TestFalse(TEXT("-TourSkipStartCountdown wins over Force"),
            ShouldEnableFromCommandLine(TEXT("-TourSkipStartCountdown -TourForceStartCountdown"), false, false, false, false, false, false, false, 0));
    }
    return true;
}
#endif
