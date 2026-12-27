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
        const FAITireThermalSnapshot& Thermal,
        const FDriverDNA& DNA)
    {
        const double FlashOnsetC = DNA.ThermalFlashOnsetC();
        const double TreadOnsetC = DNA.ThermalTreadOnsetC();
        if (Thermal.bValid && (Thermal.FrontMaxFlashC > FlashOnsetC + 4.0
            || Thermal.RearMaxFlashC > FlashOnsetC + 6.0
            || Thermal.FrontMeanTreadC > TreadOnsetC + 3.0))
        {
            return ERacePhase::ThermalRecovery;
        }
        if (LapCount == 0 && TotalProgressM < 900.0)
        {
            return ERacePhase::Lap1Survival;
        }
        if (LapGoal > 0 && LapCount >= LapGoal - 1)
        {
            return ERacePhase::ClosingLapUrgency;
        }
        return ERacePhase::MidRaceSetup;
    }

    // Deterministic splitmix64 hash in [0, 1] seeded strictly by (CarIndex, LapCount, CornerId, Salt).
    // Zero FMath::Rand(), 100% bit-deterministic across repeated runs.
    inline double DeterministicUnitHash(int32 CarIndex, int32 LapCount, int32 CornerId, uint32 Salt)
    {
        uint64 X = uint64(uint32(CarIndex) + 1u) * 0x9E3779B97F4A7C15ULL
            ^ uint64(uint32(LapCount) + 17u) * 0xBF58476D1CE4E5B9ULL
            ^ uint64(uint32(CornerId) + 53u) * 0x94D049BB133111EBULL
            ^ uint64(Salt + 101u) * 0xD6E8FEB86659FD93ULL;
        X = (X ^ (X >> 30)) * 0xBF58476D1CE4E5B9ULL;
        X = (X ^ (X >> 27)) * 0x94D049BB133111EBULL;
        X = X ^ (X >> 31);
        return double(X >> 11) * (1.0 / double(1ULL << 53));
    }
}

FTacticalHorizonPlan FTourAITacticalPlanner::EvaluateHorizon(const FTacticalEvalInput& Input)
{
    FTacticalHorizonPlan Plan;
    Plan.RacePhase = TacticalDetail::ClassifyRacePhase(
        Input.LapCount, Input.LapGoal, Input.TotalProgressM, Input.Thermal, Input.DriverDNA);

    // 0. Step 13 3-Zone Tire Thermal & Wear Coupling (RFC Section 4.4):
    //    Causally translates live MF6.2 FlashC / TreadC / GripScale / Wear + DNA.TireManagement
    //    into smooth push-vs-conserve pacing, grip conservatism, and rear exit slip risk.
    if (Input.Thermal.bValid)
    {
        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const double FlashOnsetC = Input.DriverDNA.ThermalFlashOnsetC();
        const double TreadOnsetC = Input.DriverDNA.ThermalTreadOnsetC();
        const double PeakFlashC = FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC);
        const double PeakTreadC = FMath::Max(Input.Thermal.FrontMeanTreadC, Input.Thermal.RearMeanTreadC);
        const double MinTreadC = FMath::Min(Input.Thermal.FrontMeanTreadC, Input.Thermal.RearMeanTreadC);
        const double MinGripScale = FMath::Min(Input.Thermal.FrontGripScale, Input.Thermal.RearGripScale);
        const double MaxWear = FMath::Max(Input.Thermal.FrontWear, Input.Thermal.RearWear);

        const double OverheatFlashFrac = FMath::Clamp((PeakFlashC - FlashOnsetC) / 22.0, 0.0, 1.0);
        const double OverheatTreadFrac = FMath::Clamp((PeakTreadC - TreadOnsetC) / 14.0, 0.0, 1.0);
        const double ColdTireFrac = FMath::Clamp((73.0 - MinTreadC) / 18.0, 0.0, 1.0);
        const double GripDeficit = FMath::Clamp(1.0 - MinGripScale, 0.0, 0.20);
        const double WearFrac = FMath::Clamp(MaxWear, 0.0, 1.0);

        // Closing-lap urgency allows drivers to spend more of their thermal tire margin.
        const double UrgencyRelax = (Plan.RacePhase == ERacePhase::ClosingLapUrgency) ? 0.65 : 1.0;
        const double MgmtWeight = (0.45 + 0.55 * TireMgmt) * UrgencyRelax;

        Plan.ThermalGripConservatism = FMath::Clamp(
            1.0 - (0.028 * OverheatFlashFrac * MgmtWeight
                + 0.018 * OverheatTreadFrac * MgmtWeight
                + 0.022 * ColdTireFrac
                + 0.035 * WearFrac
                + 0.32 * GripDeficit),
            0.91, 1.0);
        Plan.ThermalPaceScale = FMath::Clamp(
            1.0 - (0.020 * OverheatFlashFrac * MgmtWeight
                + 0.014 * OverheatTreadFrac * MgmtWeight
                + 0.015 * ColdTireFrac
                + 0.028 * WearFrac
                + 0.24 * GripDeficit),
            0.94, 1.0);
        // Elevated rear flash skin temperature feeds directly into pressure-gated exit slip risk.
        Plan.ThermalRearExitRisk = FMath::Clamp((Input.Thermal.RearMaxFlashC - 108.0) / 22.0, 0.0, 1.0);
    }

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
        C0.BrakingEnergyJPerKg = (C0.MinApexSpeedMps < Input.Ego.SpeedMps)
            ? 0.5 * (Input.Ego.SpeedMps * Input.Ego.SpeedMps - C0.MinApexSpeedMps * C0.MinApexSpeedMps) : 0.0;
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
    //    Typically 38-75 m before the braking board (~0.85 s lateral transition at 3.3 m/s) so attackers
    //    maximize full slipstream tow right up to the braking zone before pulling out to out-brake!
    constexpr double NominalLaneShiftM = 2.85;
    constexpr double NominalPullOutRateMps = 3.30;
    const double LaneChangeTimeS = NominalLaneShiftM / NominalPullOutRateMps;
    Plan.PullOutDistBeforeBrakeM = FMath::Clamp(Input.Ego.SpeedMps * LaneChangeTimeS + 14.0, 38.0, 78.0);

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
            const bool bBeforeTurnIn = (C0->DistToEntryM > 8.0) || (C0->DistToApexM > 24.0);
            Plan.bLeadDefendingInside = bBeforeTurnIn
                && ((LeadInsideOffsetFromPlanM >= 0.90 && DistToInsideEdgeM < MinInsideRoomNeededM + 1.35)
                    || (LeadInsideOffsetFromPlanM >= 1.60)
                    || (DistToInsideEdgeM < CombinedHalfW + 0.55 && (LeadLatM * InsideSign) > 1.00)
                    || (DistToInsideEdgeM < 3.4 && LeadInsideOffsetFromPlanM >= 0.45 && bLeadMovingInside));
            Plan.bLeadInsideOpen = (DistToInsideEdgeM >= MinInsideRoomNeededM) && !bLeadMovingInside;
        }

        // Stay tucked in slipstream on long straights while catching up (> 13.5 m away) well before
        // the pull-out zone so attackers arrive at PullOutDist + 55 m with peak +6-8 km/h tow!
        const double Draft = Input.SpatialField->Wake.DraftFactor;
        const double ClosingMps = Input.Ego.SpeedMps - Ahead->SpeedMps;
        const bool bOnStraightBeforeBrake = (C0->DistToBrakeM > Plan.PullOutDistBeforeBrakeM + 55.0)
            && (Input.NearCurvAbs < 0.0028);
        if (bOnStraightBeforeBrake && Draft >= 0.12
            && Ahead->InitialBumperGapM > 13.5 && Ahead->InitialBumperGapM < 42.0
            && ClosingMps < 1.8)
        {
            Plan.bStayInTowBeforePullOut = true;
        }
        Plan.bInPullOutWindow = (C0->DistToBrakeM <= Plan.PullOutDistBeforeBrakeM + 55.0 && C0->DistToBrakeM > -30.0)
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

        // 5. Dirty-Air Escape Line (RFC Section 1.3 & 4.4):
        //    When following 7.5-38 m behind in a high-speed aero corner (PeakAeroLatG > 1.22 g, V > 45 m/s)
        //    without an immediate pass window, offset 0.7-1.4 m laterally out of the turbulent wake cone
        //    to feed clean air to the front splitter & protect front slick surface temperatures!
        //    DNA.TireManagement + elevated Step 13 FrontMaxFlashC dynamically increase urgency and offset.
        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const bool bFrontHeating = Input.Thermal.bValid
            && (Input.Thermal.FrontMaxFlashC > Input.DriverDNA.ThermalFlashOnsetC() - 5.0
                || Input.Thermal.FrontMeanTreadC > Input.DriverDNA.ThermalTreadOnsetC() - 2.0);
        const double MinDraftForEscape = (bFrontHeating || TireMgmt >= 0.75) ? 0.11 : 0.16;
        const bool bInDirtyAirWindow = (Plan.RacePhase != ERacePhase::Lap1Survival)
            && (Ahead->InitialBumperGapM >= 7.5 && Ahead->InitialBumperGapM <= (bFrontHeating ? 39.0 : 35.0))
            && (Draft >= MinDraftForEscape)
            && (Input.Ego.SpeedMps >= (bFrontHeating ? 43.0 : 46.0))
            && (Input.MidCurvAbs < 0.0088)
            && (C0->MinApexSpeedMps >= (bFrontHeating ? 42.0 : 45.0))
            && (Plan.bHighSpeedSweeperAhead || (C0->PeakAeroLatG >= (bFrontHeating ? 1.18 : 1.25) && C0->DistToEntryM <= 105.0));
        if (bInDirtyAirWindow)
        {
            const double ThermalBoostM = (Plan.RacePhase == ERacePhase::ThermalRecovery)
                ? 0.24 : (bFrontHeating ? (0.12 + 0.14 * TireMgmt) : (0.06 * TireMgmt));
            const double DesiredMagM = FMath::Clamp(0.75 + 0.52 * Draft + ThermalBoostM, 0.70, 1.42);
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

FPressureMistakeOutput FTourAITacticalPlanner::UpdatePressureAndMistakes(
    const FPressureEvalInput& Input,
    FPressureMistakeState& State)
{
    FPressureMistakeOutput Out;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    State.MistakeCooldownS = FMath::Max(0.0, State.MistakeCooldownS - SafeDt);

    // 1. Detect genuine racing pressure (HARD GATE: strictly FALSE in clean air!).
    //    Pressure sources:
    //      (a) Pursuing rival behind within < 0.60 s (and < 32 m bumper gap),
    //      (b) Active wheel-to-wheel side-by-side or active defense under threat,
    //      (c) Heavy braking into dirty air (AeroDraft > 0.25) with elevated tire flash temp (> 110 C).
    double CloseRearGapS = 99.0;
    double RearThreatLatM = Input.Ego.LateralM;
    bool bHasClosePursuer = false;
    bool bCloseCarInlineAhead = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        const double RefSpeedMps = FMath::Max(18.0, Input.Ego.SpeedMps);
        if (Field.ClosestBehindIdx != INDEX_NONE)
        {
            const FNeighborPrediction& Behind = Field.Neighbors[Field.ClosestBehindIdx];
            if (Behind.InitialBumperGapM >= 0.0 && Behind.InitialBumperGapM <= 34.0)
            {
                CloseRearGapS = Behind.InitialBumperGapM / RefSpeedMps;
                if (CloseRearGapS < 0.60)
                {
                    bHasClosePursuer = true;
                    RearThreatLatM = Input.Ego.LateralM + Behind.InitialDnM;
                }
            }
        }
        // Check rear-quarter blind-spot threats as well.
        for (int32 RearIdx : { Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Rq = Field.Neighbors[RearIdx];
            if (Rq.InitialBumperGapM >= 0.0 && Rq.InitialBumperGapM <= 18.0)
            {
                const double GapS = Rq.InitialBumperGapM / RefSpeedMps;
                if (GapS < 0.60)
                {
                    bHasClosePursuer = true;
                    CloseRearGapS = FMath::Min(CloseRearGapS, GapS);
                    RearThreatLatM = Input.Ego.LateralM + Rq.InitialDnM;
                }
            }
        }
        if (Field.ClosestInlineAheadIdx != INDEX_NONE)
        {
            const FNeighborPrediction& Ahead = Field.Neighbors[Field.ClosestInlineAheadIdx];
            if (Ahead.InitialBumperGapM < 18.0)
            {
                bCloseCarInlineAhead = true;
            }
        }
    }

    const double LiveDraft = Input.SpatialField ? Input.SpatialField->Wake.DraftFactor : 0.0;
    const double PeakFlashC = Input.Thermal.bValid
        ? FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC) : 85.0;
    const double RearFlashC = Input.Thermal.bValid ? Input.Thermal.RearMaxFlashC : 85.0;
    const bool bDirtyAirThermalBraking = (LiveDraft >= 0.25) && (Input.Ego.AccelMps2 < -3.0) && (PeakFlashC > 110.0);

    const bool bUnderGenuinePressure = bHasClosePursuer || Input.bSideBySide || Input.bActiveDefense || bDirtyAirThermalBraking;
    Out.bUnderGenuinePressure = bUnderGenuinePressure;

    // 2. Integrate cognitive stress with DNA.PressureComposure & Step 13 thermal amplification.
    if (bUnderGenuinePressure)
    {
        State.SustainedPressureS += SafeDt;
        const double Vulnerability = Input.DriverDNA.PressureVulnerability();
        const double GapIntensity = bHasClosePursuer
            ? FMath::Clamp((0.62 - CloseRearGapS) / 0.48, 0.35, 1.35)
            : (Input.bActiveDefense ? 0.95 : (Input.bSideBySide ? 0.85 : 0.65));
        const double ThermalAmp = (PeakFlashC > 106.0)
            ? FMath::Clamp(1.0 + 0.035 * (PeakFlashC - 106.0), 1.0, 1.75) : 1.0;
        const double TargetStress = FMath::Clamp(0.68 * Vulnerability * GapIntensity * ThermalAmp, 0.0, 1.0);
        const double RiseRate = 0.36 * Vulnerability * ThermalAmp;
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, FMath::Max(State.PressureLevel, TargetStress), SafeDt, RiseRate);
    }
    else
    {
        // Clean air: decay pressure rapidly and clear sustained pressure timer.
        State.SustainedPressureS = FMath::Max(0.0, State.SustainedPressureS - SafeDt * 2.5);
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, 0.0, SafeDt, 0.35);
    }
    State.PeakPressureLevel = FMath::Max(State.PeakPressureLevel, State.PressureLevel);

    // 3. Cancel any active mistake immediately if safety conditions tighten (side-by-side, close car ahead,
    //    or close car directly inline behind within speed-scaled safety buffer where throttle hesitation
    //    could risk a bumper tap!).
    bool bCloseInlineBehind = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        const double SafeRearBufM = FMath::Max(10.0, 0.16 * Input.Ego.SpeedMps);
        for (int32 RearIdx : { Field.ClosestBehindIdx, Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Behind = Field.Neighbors[RearIdx];
            if (Behind.InitialBumperGapM < SafeRearBufM
                && FMath::Abs(Behind.InitialDnM) < (Input.Ego.HalfWidthM + Behind.HalfWidthM + 1.15))
            {
                bCloseInlineBehind = true;
                break;
            }
        }
    }
    if (State.MistakeTimerS > 0.0)
    {
        State.MistakeTimerS = FMath::Max(0.0, State.MistakeTimerS - SafeDt);
        if (Input.bSideBySide || bCloseCarInlineAhead || bCloseInlineBehind || State.MistakeTimerS <= 0.0)
        {
            State.MistakeTimerS = 0.0;
            State.ActiveMistakeFlavor = 0;
            State.BrakeDelayBiasM = 0.0;
            State.ApexWideOffsetM = 0.0;
            State.ExitThrottleScale = 1.0;
        }
    }

    // 4. Trigger a bounded, recoverable micro-mistake ONLY when under genuine sustained pressure.
    //    HARD INVARIANT: bUnderGenuinePressure MUST be true -> ZERO clean-air mistakes on High or any tier!
    const FHorizonCornerRef* C0 = (Input.Horizon && Input.Horizon->NumCorners > 0 && Input.Horizon->Corners[0].bValid)
        ? &Input.Horizon->Corners[0] : nullptr;
    const double TriggerThreshold = Input.bHighDifficulty ? 0.49 : 0.43;
    const double MinSustainedS = Input.bHighDifficulty ? 2.0 : 1.7;

    if (bUnderGenuinePressure
        && !Input.bSideBySide
        && !bCloseCarInlineAhead
        && !bCloseInlineBehind
        && State.MistakeTimerS <= 0.0
        && State.MistakeCooldownS <= 0.0
        && State.PressureLevel >= TriggerThreshold
        && State.SustainedPressureS >= MinSustainedS
        && Input.Ego.SpeedMps > 20.0
        && C0 != nullptr
        && !C0->bIsHighSpeedAeroSweeper)
    {
        const bool bInBrakeEntryWindow = ((C0->DistToBrakeM <= 85.0) || (C0->DistToApexM > 12.0 && C0->DistToApexM <= 165.0))
            && (C0->MinApexSpeedMps < 48.0);
        const bool bInCornerExitWindow = (C0->DistToApexM <= 24.0 || C0->DistToExitM <= 55.0)
            && (C0->MinApexSpeedMps < 48.0);
        if ((bInBrakeEntryWindow || bInCornerExitWindow) && C0->CornerId != State.ActiveMistakeCornerId)
        {
            // Deterministic per-corner stress breaking-point threshold modulated by rear tire heat (zero FMath::Rand!).
            const double Roll = TacticalDetail::DeterministicUnitHash(
                Input.Ego.CarIndex, Input.LapCount, C0->CornerId, uint32(Input.DriverDNA.Archetype) + 7u);
            const double RearHeatAssist = 0.08 * (Input.Horizon ? Input.Horizon->ThermalRearExitRisk : 0.0);
            const double CornerStressThreshold = FMath::Clamp(TriggerThreshold + 0.16 * Roll - RearHeatAssist, TriggerThreshold, 0.74);

            if (State.PressureLevel >= CornerStressThreshold)
            {
                const double MagRoll = TacticalDetail::DeterministicUnitHash(
                    Input.Ego.CarIndex, Input.LapCount, C0->CornerId, 99u);
                const bool bPreferExitHesitation = bInCornerExitWindow
                    || (RearFlashC > 102.0) || (MagRoll > 0.30);

                State.ActiveMistakeCornerId = C0->CornerId;
                State.MistakeCooldownS = 35.0;
                ++State.MistakesTriggered;

                // Check whether any rival is within 14 m longitudinally before permitting lateral apex drift
                // so a pressure bobble NEVER drifts sideways into a nearby car (strict 0-contact safety!).
                bool bAnyCloseNeighbor = false;
                if (Input.SpatialField)
                {
                    for (int32 NIdx = 0; NIdx < Input.SpatialField->NumNeighbors; ++NIdx)
                    {
                        if (FMath::Abs(Input.SpatialField->Neighbors[NIdx].InitialDsM) < 14.0)
                        {
                            bAnyCloseNeighbor = true;
                            break;
                        }
                    }
                }

                if (bPreferExitHesitation || bAnyCloseNeighbor || RearFlashC > 122.0)
                {
                    // Flavor 2: Authentic recoverable corner-exit traction hesitation (brief pedal feather
                    // catching rear slick slip on exit, costing ~0.18-0.30 s with 0 contact risk since
                    // !bCloseInlineBehind guarantees a speed-scaled clear buffer -> opens real overtake windows!).
                    const double RearHeatExtra = FMath::Clamp((RearFlashC - 102.0) / 22.0, 0.0, 1.0) * 0.04;
                    State.ActiveMistakeFlavor = 2;
                    State.MistakeTimerS = FMath::Lerp(0.85, 1.15, MagRoll);
                    State.BrakeDelayBiasM = 0.0;
                    State.ApexWideOffsetM = 0.0;
                    State.ExitThrottleScale = FMath::Clamp(0.76 - 0.06 * MagRoll - RearHeatExtra, 0.68, 0.78);
                }
                else
                {
                    // Flavor 1: Slight 1.4-2.2 m late-brake entry + recoverable 0.25-0.40 m wide apex run +
                    // brief exit traction recovery (strictly inside asphalt & away from rivals -> switchback window!).
                    const int32 OutwardSign = (C0->TurnSign != 0) ? -C0->TurnSign : ((Input.PlannedLineLatM >= 0.0) ? -1 : +1);
                    const double DesiredWideM = OutwardSign * FMath::Lerp(0.25, 0.40, MagRoll);
                    const double SafeBoundM = FMath::Max(1.5, Input.SafeHalfWidthM - 1.80);
                    const double CandidateLat = FMath::Clamp(Input.PlannedLineLatM + DesiredWideM, -SafeBoundM, SafeBoundM);
                    double SafeWideOffset = CandidateLat - Input.PlannedLineLatM;
                    if (bHasClosePursuer && ((SafeWideOffset * (RearThreatLatM - Input.Ego.LateralM)) > 0.0)
                        && FMath::Abs(RearThreatLatM - Input.Ego.LateralM) < 3.2)
                    {
                        SafeWideOffset = 0.0;
                    }
                    State.ActiveMistakeFlavor = 1;
                    State.MistakeTimerS = FMath::Lerp(0.85, 1.10, MagRoll);
                    State.BrakeDelayBiasM = FMath::Lerp(1.4, 2.2, MagRoll);
                    State.ApexWideOffsetM = SafeWideOffset;
                    State.ExitThrottleScale = FMath::Lerp(0.78, 0.70, MagRoll);
                }
                // Release half of accumulated pressure after the human bobble.
                State.PressureLevel *= 0.45;
            }
        }
    }

    Out.PressureLevel = State.PressureLevel;
    Out.bMistakeActive = (State.MistakeTimerS > 0.0);
    if (Out.bMistakeActive)
    {
        Out.BrakeDelayBiasM = State.BrakeDelayBiasM;
        Out.ApexWideOffsetM = State.ApexWideOffsetM;
        Out.ExitThrottleScale = State.ExitThrottleScale;
    }
    return Out;
}
}
