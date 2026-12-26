#include "TourAITacticalPlanner.h"
#include "TourAISpatialField.h"

namespace TourAI
{
namespace TacticalDetail
{
    inline ERacePhase ClassifyRacePhase(
        int32 LapCount,
        int32 LapGoal,
        double TotalProgressM,
        const FAITireThermalSnapshot& Thermal)
    {
        if (Thermal.bValid && (Thermal.FrontMaxFlashC > 122.0 || Thermal.RearMaxFlashC > 124.0
            || Thermal.FrontMeanTreadC > 103.0))
        {
            return ERacePhase::ThermalRecovery;
        }
        if (LapCount == 0 && TotalProgressM < 750.0)
        {
            return ERacePhase::Lap1Survival;
        }
        if (LapGoal > 0 && LapCount >= LapGoal - 1)
        {
            return ERacePhase::ClosingLapUrgency;
        }
        return ERacePhase::MidRaceSetup;
    }
}

FTacticalHorizonPlan FTourAITacticalPlanner::EvaluateHorizon(const FTacticalEvalInput& Input)
{
    FTacticalHorizonPlan Plan;
    Plan.RacePhase = TacticalDetail::ClassifyRacePhase(
        Input.LapCount, Input.LapGoal, Input.TotalProgressM, Input.Thermal);

    // 1. Race-phase strategic modulation (RFC Section 1.4).
    switch (Plan.RacePhase)
    {
    case ERacePhase::Lap1Survival:
        Plan.MinPassUtilityThreshold = 0.55;
        Plan.SideBySideExtraClearanceM = 0.25;
        Plan.DefenseAssertivenessScale = 0.85;
        break;
    case ERacePhase::ClosingLapUrgency:
        Plan.MinPassUtilityThreshold = 0.28;
        Plan.SideBySideExtraClearanceM = 0.0;
        Plan.DefenseAssertivenessScale = 1.20;
        break;
    case ERacePhase::ThermalRecovery:
        Plan.MinPassUtilityThreshold = 0.44;
        Plan.SideBySideExtraClearanceM = 0.10;
        Plan.DefenseAssertivenessScale = 0.90;
        break;
    case ERacePhase::MidRaceSetup:
    default:
        Plan.MinPassUtilityThreshold = 0.36;
        Plan.SideBySideExtraClearanceM = 0.0;
        Plan.DefenseAssertivenessScale = 1.0;
        break;
    }

    // 2. Query 2-3 consecutive corners ahead across a speed-scaled 350-650 m horizon.
    const double HorizonM = FMath::Clamp(350.0 + (Input.Ego.SpeedMps - 30.0) * 6.0, 350.0, 650.0);
    const bool bHasTopo = Input.TrackPreview && Input.TrackPreview->HasTopology()
        && Input.TrackPreview->Topology->IsValid();

    if (bHasTopo)
    {
        Plan.NumCorners = Input.TrackPreview->Topology->QueryHorizon(
            Input.Ego.StationM, HorizonM, Plan.Corners);
    }
    else
    {
        // Synthetic fallback corner when unit tests call EvaluateRacecraft without a full circuit graph.
        const double AbsK = FMath::Abs(Input.UpcomingSignedCurvInvM);
        FHorizonCornerRef& C0 = Plan.Corners[0];
        C0.CornerId = 0;
        C0.TurnSign = (AbsK > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0;
        C0.DistToBrakeM = (AbsK > 0.0025) ? 40.0 : 180.0;
        C0.DistToEntryM = (AbsK > 0.0025) ? 65.0 : 240.0;
        C0.DistToApexM = (AbsK > 0.0025) ? 95.0 : 280.0;
        C0.DistToExitM = C0.DistToApexM + 45.0;
        C0.PeakAeroLatG = (Input.Ego.SpeedMps * Input.Ego.SpeedMps * AbsK) / 9.81;
        C0.MinApexSpeedMps = (AbsK > 0.012) ? 26.0 : ((AbsK > 0.005) ? 40.0 : 62.0);
        C0.MinRoadWidthM = Input.SafeHalfWidthM * 2.0 + 4.0;
        C0.MinUsableWidthM = FMath::Max(0.0, C0.MinRoadWidthM - 4.0);
        C0.OvertakeScore = (C0.PeakAeroLatG > 1.30 && C0.MinApexSpeedMps > 46.0) ? 0.15 : 0.65;
        C0.ExitLeverageScore = (AbsK > 0.010) ? 0.55 : 0.25;
        C0.bIsHighSpeedAeroSweeper = (Input.Ego.SpeedMps > 46.0 && AbsK > 0.0040 && AbsK < 0.012 && C0.PeakAeroLatG > 1.25);
        C0.bIsHairpinOrChicane = (Input.MidCurvAbs > 0.015);
        C0.bValid = true;
        Plan.NumCorners = 1;
    }

    const FHorizonCornerRef* C0 = (Plan.NumCorners >= 1 && Plan.Corners[0].bValid) ? &Plan.Corners[0] : nullptr;
    const FHorizonCornerRef* C1 = (Plan.NumCorners >= 2 && Plan.Corners[1].bValid) ? &Plan.Corners[1] : nullptr;

    if (C0)
    {
        Plan.ActiveCornerId = C0->CornerId;
        Plan.InsideSign = C0->TurnSign;
        Plan.bOppositeSignLinkedHandover = (C0->GapToNextCornerM < 120.0 && C0->NextCornerSign == -C0->TurnSign)
            || (C1 && C1->TurnSign == -C0->TurnSign && C0->GapToNextCornerM < 120.0);

        // Aero-committed sweeper or rapid high-G linked S-bend complex ahead (Eau Rouge/Raidillon,
        // Maggotts/Becketts, Blanchimont) -- strictly physics-derived (zero hardcoded corner names!).
        const bool bC0AeroSweep = C0->bIsHighSpeedAeroSweeper && C0->DistToEntryM <= 155.0;
        const bool bC1AeroSweep = C1 && C1->bIsHighSpeedAeroSweeper && C1->DistToEntryM <= 135.0
            && C0->MinApexSpeedMps > 46.0;
        const bool bRapidHighGEsses = C0->bIsLinkedComplex
            && (C0->OvertakeScore < 0.28)
            && (C0->PeakAeroLatG >= 1.32)
            && (C0->MinApexSpeedMps >= 33.0)
            && (C0->DistToEntryM <= 120.0)
            && (Input.Ego.SpeedMps > 33.0);
        Plan.bHighSpeedSweeperAhead = ((bC0AeroSweep || bC1AeroSweep) && (Input.Ego.SpeedMps > 42.0))
            || bRapidHighGEsses;
        Plan.bTightHairpinAhead = (C0->bIsHairpinOrChicane && C0->DistToEntryM <= 145.0)
            || (Input.MidCurvAbs > 0.0155);
    }

    // Also refine high-speed sweeper check using real TrackPreview samples when available
    // (guarantees flat-out Eau Rouge/Raidillon/Maggotts detection even if Ego is mid-transition).
    if (Input.TrackPreview && Input.TrackPreview->HasSamples() && !Plan.bHighSpeedSweeperAhead)
    {
        double MinRefV = 999.0;
        double MinRefAcc = 99.0;
        double PeakAeroG = 0.0;
        for (double DistM : { 0.0, 25.0, 50.0, 75.0, 100.0, 125.0, 165.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Input.Ego.StationM + DistM, RV, RK, RLat, RHw, RAcc);
            MinRefV = FMath::Min(MinRefV, RV);
            MinRefAcc = FMath::Min(MinRefAcc, RAcc);
            if (DistM <= 125.5 && RV > 42.0)
            {
                PeakAeroG = FMath::Max(PeakAeroG, (RV * RV * FMath::Abs(RK)) / 9.81);
            }
        }
        if (MinRefV > 42.0 && MinRefAcc > -5.5 && PeakAeroG > 1.22 && Input.Ego.SpeedMps > 42.0)
        {
            Plan.bHighSpeedSweeperAhead = true;
        }
    }

    // 3. Pull-out timing D_pullout(V, dV, |dn_target|) right before braking boards (RFC Section 1.3).
    //    Typically 55-115 m before the braking board (~1.0-1.5 s lateral transition at 2.4-2.8 m/s).
    constexpr double NominalLaneShiftM = 2.85;
    constexpr double NominalPullOutRateMps = 2.65;
    const double LaneChangeTimeS = NominalLaneShiftM / NominalPullOutRateMps;
    Plan.PullOutDistBeforeBrakeM = FMath::Clamp(Input.Ego.SpeedMps * LaneChangeTimeS + 22.0, 55.0, 118.0);

    // 4. Read lead car's defensive posture, inside corridor openness, pull-out timing, and exit leverage.
    const FNeighborPrediction* Ahead = (Input.SpatialField && Input.SpatialField->ClosestAheadIdx != INDEX_NONE)
        ? &Input.SpatialField->Neighbors[Input.SpatialField->ClosestAheadIdx] : nullptr;

    if (Ahead && C0)
    {
        const double CombinedHalfW = Input.Ego.HalfWidthM + Ahead->HalfWidthM;
        const int32 InsideSign = Plan.InsideSign;

        if (InsideSign != 0)
        {
            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            const double DistToInsideEdgeM = (InsideSign > 0)
                ? (Input.SafeHalfWidthM - LeadLatM)
                : (LeadLatM - (-Input.SafeHalfWidthM));
            const bool bLeadMovingInside = (Ahead->LateralVelMps * InsideSign) > 0.45;
            const double MinInsideRoomNeededM = CombinedHalfW + 0.85;
            const double LeadInsideOffsetFromPlanM = (LeadLatM - Input.PlannedLineLatM) * InsideSign;

            // Lead is genuinely defending inside ONLY when positioned off the optimal line toward the inside
            // (or parked tightly on the inside edge leaving < 1 car width before turn-in), not merely on the
            // normal racing line near apex.
            const bool bBeforeTurnIn = (C0->DistToEntryM > 15.0) || (C0->DistToApexM > 35.0);
            Plan.bLeadDefendingInside = bBeforeTurnIn
                && ((LeadInsideOffsetFromPlanM >= 0.90 && DistToInsideEdgeM < MinInsideRoomNeededM + 0.60)
                    || (DistToInsideEdgeM < CombinedHalfW + 0.45 && (LeadLatM * InsideSign) > 1.25)
                    || (DistToInsideEdgeM < 3.0 && LeadInsideOffsetFromPlanM >= 0.45 && bLeadMovingInside));
            Plan.bLeadInsideOpen = (DistToInsideEdgeM >= MinInsideRoomNeededM) && !bLeadMovingInside;
        }

        // Stay tucked in slipstream on long straights until reaching D_pullout or close bumper gap (< 13.5 m).
        const double Draft = Input.SpatialField->Wake.DraftFactor;
        const double ClosingMps = Input.Ego.SpeedMps - Ahead->SpeedMps;
        const bool bOnStraightBeforeBrake = (C0->DistToBrakeM > Plan.PullOutDistBeforeBrakeM + 60.0)
            && (Input.NearCurvAbs < 0.0028);
        if (bOnStraightBeforeBrake && Draft >= 0.12
            && Ahead->InitialBumperGapM > 13.5 && Ahead->InitialBumperGapM < 38.0
            && ClosingMps < 1.8)
        {
            Plan.bStayInTowBeforePullOut = true;
        }
        Plan.bInPullOutWindow = (C0->DistToBrakeM <= Plan.PullOutDistBeforeBrakeM + 60.0 && C0->DistToBrakeM > -35.0)
            || (Ahead->InitialBumperGapM <= 13.5)
            || (ClosingMps >= 1.8 && Ahead->InitialBumperGapM <= 22.0);

        // Multi-corner exit-leverage evaluation: when squaring off c0 (La Source, Aintree, Luffield, Chapel)
        // onto a long straight beats a low-percentage dive into a covered or tight entry!
        const bool bNextCornerGoodPass = (C1 && C1->OvertakeScore >= 0.55);
        const bool bLowOrCoveredEntry = Plan.bLeadDefendingInside
            || (C0->OvertakeScore < 0.44)
            || (Plan.RacePhase == ERacePhase::Lap1Survival && C0->bIsHairpinOrChicane);
        if (C0->ExitLeverageScore >= 0.42 && bLowOrCoveredEntry
            && C0->DistToEntryM <= 155.0 && C0->DistToExitM > 15.0)
        {
            Plan.bPreferExitSetupOverDive = true;
        }
        else if (C0->ExitLeverageScore >= 0.65 && bNextCornerGoodPass && Plan.bLeadDefendingInside
            && C0->DistToEntryM <= 170.0)
        {
            Plan.bPreferExitSetupOverDive = true;
        }

        // 5. Dirty-Air Escape Line (RFC Section 1.3):
        //    When following 8-35 m behind in a high-speed aero corner (PeakAeroLatG > 1.22 g, V > 44 m/s)
        //    without an immediate pass window, offset 0.7-1.4 m laterally out of the turbulent wake cone
        //    to feed clean air to the front splitter & protect front slick surface temperatures!
        //    Disabled during Lap 1 launch survival and clamped strictly inside conservative asphalt margin
        //    so a fast aero sweeper (Abbey/Eau Rouge/Maggotts) never nudges a car toward outside runoff.
        const bool bInDirtyAirWindow = (Plan.RacePhase != ERacePhase::Lap1Survival)
            && (Ahead->InitialBumperGapM >= 7.5 && Ahead->InitialBumperGapM <= 35.0)
            && (Draft >= 0.16)
            && (Input.Ego.SpeedMps >= 46.0)
            && (Input.MidCurvAbs < 0.0085)
            && (C0->MinApexSpeedMps >= 45.0)
            && (Plan.bHighSpeedSweeperAhead || (C0->PeakAeroLatG >= 1.25 && C0->DistToEntryM <= 95.0));
        if (bInDirtyAirWindow)
        {
            const double ThermalBoostM = (Plan.RacePhase == ERacePhase::ThermalRecovery) ? 0.18 : 0.0;
            const double DesiredMagM = FMath::Clamp(0.75 + 0.52 * Draft + ThermalBoostM, 0.70, 1.38);
            const double EscapeBoundM = FMath::Min(Input.SafeHalfWidthM - 0.65, 3.25);
            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            const double LeftSpace = (Input.PlannedLineLatM - DesiredMagM) - (-EscapeBoundM);
            const double RightSpace = EscapeBoundM - (Input.PlannedLineLatM + DesiredMagM);

            // Pick side away from lead car (or toward centerline) that stays strictly inside EscapeBoundM.
            int32 EscapeSign = (LeadLatM >= Input.PlannedLineLatM) ? -1 : +1;
            if (EscapeSign < 0 && LeftSpace < 0.0 && RightSpace >= 0.0) EscapeSign = +1;
            else if (EscapeSign > 0 && RightSpace < 0.0 && LeftSpace >= 0.0) EscapeSign = -1;

            const double CandidateLatM = FMath::Clamp(
                Input.PlannedLineLatM + EscapeSign * DesiredMagM,
                -EscapeBoundM,
                EscapeBoundM);
            const double ActualOffsetM = CandidateLatM - Input.PlannedLineLatM;
            if (FMath::Abs(ActualOffsetM) >= 0.65)
            {
                Plan.DirtyAirEscapeOffsetM = ActualOffsetM;
                Plan.bDirtyAirEscapeActive = true;
            }
        }
    }

    return Plan;
}
}
