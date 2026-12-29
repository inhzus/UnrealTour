#include "TourAITacticalPlanner.h"
#include "TourAISpatialField.h"

namespace TourAI
{
namespace TacticalDetail
{
    // AI 4.5 Pillar 4: Compact physical tactical & cognitive pressure parameters (34 fields, down from 207).
    struct FTacticalConfig
    {
        double SweeperPreviewAheadM;
        double SweeperMinSpeedMps;
        double SweeperPeakAeroLatG;
        double CrestUnloadThresholdG;
        double PullOutTimeBeforeBrakeS;
        double PullOutBaseBufferM;
        double PullOutDistMinM;
        double PullOutDistMaxM;
        double TowStayMinGapM;
        double TowStayMaxGapM;
        double TowStayMaxClosingMps;
        double CleanAirMinOffsetM;
        double CleanAirMaxOffsetM;
        double CleanAirMaxCurvRatio;
        double Lap1SurvivalEndM;
        double HorizonMinM;
        double HorizonMaxM;
        double LinkedHandoverGapM;
        double ThermalPaceScaleMin;
        double ThermalPaceScaleMax;
        double GripConservMin;
        double PressureTriggerHigh;
        double PressureTriggerNonHigh;
        double PressureMinSustainedHighS;
        double PressureMinSustainedNonHighS;
        double PressureCooldownS;
        double PressureDeadAsternGapM;
        double PressureApexWideMinM;
        double PressureApexWideMaxM;
        double PressureExitThrottleMin;
        double PressureExitThrottleMax;
    };

    inline constexpr FTacticalConfig TCfg = {
        .SweeperPreviewAheadM        = 145.0,
        .SweeperMinSpeedMps          = 45.0,
        .SweeperPeakAeroLatG         = 1.20,
        .CrestUnloadThresholdG       = 0.20,
        .PullOutTimeBeforeBrakeS     = 0.95,
        .PullOutBaseBufferM          = 22.0,
        .PullOutDistMinM             = 52.0,
        .PullOutDistMaxM             = 105.0,
        .TowStayMinGapM              = 5.2,
        .TowStayMaxGapM              = 42.0,
        .TowStayMaxClosingMps        = 2.05,
        .CleanAirMinOffsetM          = 0.55,
        .CleanAirMaxOffsetM          = 0.85,
        .CleanAirMaxCurvRatio        = 1.03,
        .Lap1SurvivalEndM            = 900.0,
        .HorizonMinM                 = 350.0,
        .HorizonMaxM                 = 650.0,
        .LinkedHandoverGapM          = 120.0,
        .ThermalPaceScaleMin         = 0.94,
        .ThermalPaceScaleMax         = 1.004,
        .GripConservMin              = 0.91,
        .PressureTriggerHigh         = 0.48,
        .PressureTriggerNonHigh      = 0.36,
        .PressureMinSustainedHighS   = 2.0,
        .PressureMinSustainedNonHighS = 1.2,
        .PressureCooldownS           = 36.0,
        .PressureDeadAsternGapM      = 4.5,
        .PressureApexWideMinM        = 0.35,
        .PressureApexWideMaxM        = 0.55,
        .PressureExitThrottleMin     = 0.82,
        .PressureExitThrottleMax     = 0.88
    };

    inline ERacePhase ClassifyRacePhase(
        int32 LapCount, int32 LapGoal, double TotalProgressM,
        const FAITireThermalSnapshot& Thermal, const FDriverDNA& DNA)
    {
        const double FlashOnsetC = DNA.ThermalFlashOnsetC();
        const double TreadOnsetC = DNA.ThermalTreadOnsetC();
        if (Thermal.bValid && (Thermal.FrontMaxFlashC > FlashOnsetC + 4.0
            || Thermal.RearMaxFlashC > FlashOnsetC + 6.0
            || Thermal.FrontMeanTreadC > TreadOnsetC + 3.0))
        {
            return ERacePhase::ThermalRecovery;
        }
        if (LapCount == 0 && TotalProgressM < TCfg.Lap1SurvivalEndM)
            return ERacePhase::Lap1Survival;
        if (LapGoal > 0 && LapCount >= LapGoal - 1)
            return ERacePhase::ClosingLapUrgency;
        return ERacePhase::MidRaceSetup;
    }

    // Deterministic splitmix64 hash in [0, 1] seeded strictly by (CarIndex, LapCount, CornerId, Salt).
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
    using namespace TacticalDetail;

    FTacticalHorizonPlan Plan;
    Plan.RacePhase = ClassifyRacePhase(
        Input.LapCount, Input.LapGoal, Input.TotalProgressM, Input.Thermal, Input.DriverDNA);

    // 0. Physics 1.3 Direct Thermal / Blister / 3-Zone Wear Coupling (AI 4.5 Pillar 4):
    //    Consumes real Physics 1.3 GripScale, Blister, and 3-zone wear directly instead of
    //    duplicate heuristic GripTrimWear/PaceTrimWear/SprinterLateFade lookup tables.
    if (Input.Thermal.bValid)
    {
        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const double FlashOnsetC = Input.DriverDNA.ThermalFlashOnsetC();
        const double TreadOnsetC = Input.DriverDNA.ThermalTreadOnsetC();
        const double PeakFlashC = FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC);
        const double PeakTreadC = FMath::Max(Input.Thermal.FrontMeanTreadC, Input.Thermal.RearMeanTreadC);
        const double MinTreadC = FMath::Min(Input.Thermal.FrontMeanTreadC, Input.Thermal.RearMeanTreadC);
        const double MinGripScale = FMath::Min(Input.Thermal.FrontGripScale, Input.Thermal.RearGripScale);
        const double MaxBlister = FMath::Max(Input.Thermal.FrontBlister, Input.Thermal.RearBlister);
        const double MaxWear = FMath::Max(
            FMath::Max(Input.Thermal.FrontWear, Input.Thermal.RearWear),
            FMath::Max(Input.Thermal.FrontZoneWearMax, Input.Thermal.RearZoneWearMax));

        const double OverheatFlash = FMath::Clamp((PeakFlashC - FlashOnsetC) / 22.0, 0.0, 1.0);
        const double OverheatTread = FMath::Clamp((PeakTreadC - TreadOnsetC) / 14.0, 0.0, 1.0);
        const double ColdTire = FMath::Clamp((73.0 - MinTreadC) / 18.0, 0.0, 1.0);
        const double GripDeficit = FMath::Clamp(1.0 - MinGripScale, 0.0, 0.20) + 0.08 * FMath::Clamp(MaxBlister, 0.0, 1.0);
        const double UrgencyRelax = (Plan.RacePhase == ERacePhase::ClosingLapUrgency) ? 0.75 : 1.0;
        const double FadeSens = FMath::Lerp(1.15, 0.55, TireMgmt) * UrgencyRelax;

        const double SprinterW = (TireMgmt < 0.45) ? FMath::Clamp((0.45 - TireMgmt) / 0.20, 0.25, 1.0) : 0.0;
        const double MasterW = (TireMgmt >= 0.85) ? FMath::Clamp((TireMgmt - 0.85) / 0.11, 0.35, 1.0) : 0.0;
        const double WarmLoadW = SmoothStepRange(80.0, 88.0, PeakTreadC);
        double StintPaceDelta = 0.0;
        double StintGripTrim = 0.0;
        if (Input.LapCount == 0)
        {
            if (SprinterW > 0.0 && OverheatFlash <= 0.05 && ColdTire <= 0.25)
                StintPaceDelta = +0.0035 * SprinterW;
            else if (MasterW > 0.0)
            {
                StintPaceDelta = -0.0025 * MasterW;
                StintGripTrim = 0.0020 * MasterW;
            }
        }
        else if (SprinterW > 0.0 && WarmLoadW > 0.0)
        {
            const double LateFade = (Input.LapCount >= 2 ? 0.0075 : 0.0045) * SprinterW * WarmLoadW;
            StintPaceDelta = -LateFade;
            StintGripTrim = LateFade;
        }

        const double ThermalLoss = (0.028 * OverheatFlash + 0.018 * OverheatTread) * FadeSens
            + 0.022 * ColdTire + 0.030 * FMath::Clamp(MaxWear, 0.0, 1.0) + 0.32 * GripDeficit;
        Plan.ThermalGripConservatism = FMath::Clamp(1.0 - ThermalLoss - StintGripTrim, TCfg.GripConservMin, 1.0);
        Plan.ThermalPaceScale = FMath::Clamp(1.0 + StintPaceDelta - 0.78 * ThermalLoss, TCfg.ThermalPaceScaleMin, TCfg.ThermalPaceScaleMax);
        Plan.ThermalRearExitRisk = FMath::Clamp((Input.Thermal.RearMaxFlashC - 108.0) / 22.0, 0.0, 1.0);
    }

    switch (Plan.RacePhase)
    {
    case ERacePhase::Lap1Survival:
        Plan.MinPassUtilityThreshold = 0.55; Plan.SideBySideExtraClearanceM = 0.25; Plan.DefenseAssertivenessScale = 0.85;
        break;
    case ERacePhase::ClosingLapUrgency:
        Plan.MinPassUtilityThreshold = 0.28; Plan.SideBySideExtraClearanceM = 0.0;  Plan.DefenseAssertivenessScale = 1.20;
        break;
    case ERacePhase::ThermalRecovery:
        Plan.MinPassUtilityThreshold = 0.44; Plan.SideBySideExtraClearanceM = 0.10; Plan.DefenseAssertivenessScale = 0.90;
        break;
    default:
        Plan.MinPassUtilityThreshold = 0.36; Plan.SideBySideExtraClearanceM = 0.0;  Plan.DefenseAssertivenessScale = 1.0;
        break;
    }

    const double HorizonM = FMath::Clamp(TCfg.HorizonMinM + (Input.Ego.SpeedMps - 30.0) * 6.0, TCfg.HorizonMinM, TCfg.HorizonMaxM);
    const bool bHasTopo = Input.TrackPreview && Input.TrackPreview->HasTopology() && Input.TrackPreview->Topology->IsValid();

    if (bHasTopo)
    {
        Plan.NumCorners = Input.TrackPreview->Topology->QueryHorizon(Input.Ego.StationM, HorizonM, Plan.Corners);
    }
    else
    {
        const double AbsK = FMath::Abs(Input.UpcomingSignedCurvInvM);
        FHorizonCornerRef& C0 = Plan.Corners[0];
        C0.CornerId = 0;
        C0.TurnSign = (AbsK > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0;
        C0.DistToBrakeM = (AbsK > 0.0025) ? 40.0 : 180.0;
        C0.DistToEntryM = (AbsK > 0.0025) ? 65.0 : 240.0;
        C0.DistToApexM  = (AbsK > 0.0025) ? 95.0 : 280.0;
        C0.DistToExitM  = C0.DistToApexM + 45.0;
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
        Plan.bOppositeSignLinkedHandover = (C0->GapToNextCornerM < TCfg.LinkedHandoverGapM && C0->NextCornerSign == -C0->TurnSign)
            || (C1 && C1->TurnSign == -C0->TurnSign && C0->GapToNextCornerM < TCfg.LinkedHandoverGapM);
        Plan.bTightHairpinAhead = (C0->bIsHairpinOrChicane && C0->DistToEntryM <= 145.0) || (Input.MidCurvAbs > 0.0155);
    }

    bool bVerticalCrestUnload = false;
    bool bInHighSpeedAeroCommitment = false;
    if (Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        double MinRefV = PhysConst.LargeSpeedMps;
        double MinRefAcc = PhysConst.LargeScalar;
        double PeakAeroLatG = 0.0;
        double PeakCrestUnloadG = 0.0;
        double MinVertCurv = 0.0;

        for (double DistM = -35.0; DistM <= TCfg.SweeperPreviewAheadM + 0.5; DistM += 10.0)
        {
            const double SampleS = Input.Ego.StationM + DistM;
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = PhysConst.DefaultTrackHalfWidthM, RAcc = 0.0, RVertK = 0.0;
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, SampleS, RV, RK, RLat, RHw, RAcc, &RVertK);

            if (DistM >= 0.0 && DistM <= 60.5)
            {
                MinRefV = FMath::Min(MinRefV, RV);
                MinRefAcc = FMath::Min(MinRefAcc, RAcc);
            }
            if (DistM >= -25.0 && DistM <= TCfg.SweeperPreviewAheadM)
            {
                double DV = 0.0, DK = 0.0, LatM = 0.0, LatP = 0.0, DHw = PhysConst.DefaultTrackHalfWidthM, DAcc = 0.0;
                FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, SampleS - 20.0, DV, DK, LatM, DHw, DAcc);
                FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, SampleS + 20.0, DV, DK, LatP, DHw, DAcc);
                const double RoadCurv = RK - (LatP - 2.0 * RLat + LatM) / 400.0;
                PeakAeroLatG = FMath::Max(PeakAeroLatG, (RV * RV * FMath::Max(FMath::Abs(RK), FMath::Abs(RoadCurv))) / 9.81);
            }
            if (RVertK < 0.0)
            {
                MinVertCurv = FMath::Min(MinVertCurv, RVertK);
                const double Uv = FMath::Max(RV, Input.Ego.SpeedMps);
                PeakCrestUnloadG = FMath::Max(PeakCrestUnloadG, (Uv * Uv * (-RVertK)) / 9.81);
            }
        }

        const bool bAeroSweeperSpan = (Input.Ego.SpeedMps > TCfg.SweeperMinSpeedMps)
            && (PeakAeroLatG > TCfg.SweeperPeakAeroLatG) && (MinRefV > 42.0) && (MinRefAcc > -5.5);
        bVerticalCrestUnload = (Input.Ego.SpeedMps > 50.0) && (MinRefV > 42.0) && (MinRefAcc > -5.5)
            && ((PeakCrestUnloadG > TCfg.CrestUnloadThresholdG) || (MinVertCurv < -0.008));
        bInHighSpeedAeroCommitment = bAeroSweeperSpan || bVerticalCrestUnload;
    }

    bool bRapidHighGEsses = false;
    bool bTopoFallbackSweeper = false;
    if (C0)
    {
        const bool bC0AeroSweep = C0->bIsHighSpeedAeroSweeper && C0->DistToEntryM <= 155.0;
        const bool bC1AeroSweep = C1 && C1->bIsHighSpeedAeroSweeper && C1->DistToEntryM <= 135.0 && C0->MinApexSpeedMps > 46.0;
        bRapidHighGEsses = C0->bIsLinkedComplex && (C0->OvertakeScore < 0.28) && (C0->PeakAeroLatG >= 1.32)
            && (C0->MinApexSpeedMps >= 33.0) && (C0->DistToEntryM <= 120.0) && (Input.Ego.SpeedMps > 33.0);
        bTopoFallbackSweeper = (bC0AeroSweep || bC1AeroSweep) && (Input.Ego.SpeedMps > 42.0);
    }
    Plan.bHighSpeedSweeperAhead = bInHighSpeedAeroCommitment || bRapidHighGEsses || bTopoFallbackSweeper;

    double WetPullOutScale = 1.0;
    if (Input.TrackPreview && Input.TrackPreview->WetnessField.IsWetActive())
    {
        const double EffMuRatio = Input.TrackPreview->QueryWetMuRatio(Input.Ego.StationM, Input.Ego.LateralM, true);
        WetPullOutScale = 1.0 / FMath::Clamp(FMath::Sqrt(EffMuRatio), 0.72, 1.0);
    }
    Plan.PullOutDistBeforeBrakeM = FMath::Clamp(
        (Input.Ego.SpeedMps * TCfg.PullOutTimeBeforeBrakeS + TCfg.PullOutBaseBufferM) * WetPullOutScale,
        TCfg.PullOutDistMinM, TCfg.PullOutDistMaxM * WetPullOutScale);

    const FNeighborPrediction* Ahead = (Input.SpatialField && Input.SpatialField->ClosestAheadIdx != INDEX_NONE)
        ? &Input.SpatialField->Neighbors[Input.SpatialField->ClosestAheadIdx] : nullptr;

    if (Ahead && C0)
    {
        const double CombinedHalfW = Input.Ego.HalfWidthM + Ahead->HalfWidthM;
        const int32 InsideSign = Plan.InsideSign;

        if (InsideSign != 0)
        {
            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            const double DistToInsideEdgeM = (InsideSign > 0) ? (Input.SafeHalfWidthM - LeadLatM) : (LeadLatM + Input.SafeHalfWidthM);
            const bool bLeadMovingInside = (Ahead->LateralVelMps * InsideSign) > 0.45;
            const double MinInsideRoomNeededM = CombinedHalfW + 0.85;
            const double LeadInsideOffsetFromPlanM = (LeadLatM - Input.PlannedLineLatM) * InsideSign;

            const bool bBeforeTurnIn = (C0->DistToEntryM > 8.0) || (C0->DistToApexM > 24.0);
            Plan.bLeadDefendingInside = bBeforeTurnIn
                && ((LeadInsideOffsetFromPlanM >= 0.90 && DistToInsideEdgeM < MinInsideRoomNeededM + 1.35)
                    || (LeadInsideOffsetFromPlanM >= 1.60)
                    || (DistToInsideEdgeM < CombinedHalfW + 0.55 && (LeadLatM * InsideSign) > 1.0)
                    || (DistToInsideEdgeM < 3.4 && LeadInsideOffsetFromPlanM >= 0.45 && bLeadMovingInside));
            Plan.bLeadInsideOpen = (DistToInsideEdgeM >= MinInsideRoomNeededM) && !bLeadMovingInside;
        }

        const double Draft = Input.SpatialField->Wake.DraftFactor;
        const double PotentialTowDraft = FTourAISpatialField::ComputeWakeFactor(
            Ahead->InitialBumperGapM, 0.0, Input.Ego.SpeedMps, Ahead->HalfWidthM);
        const double ClosingMps = Input.Ego.SpeedMps - Ahead->SpeedMps;
        const bool bCloseSlingshotRelease = (Ahead->InitialBumperGapM <= 5.5) && (ClosingMps >= 1.2);
        const bool bOnStraightBeforeBrake = (C0->DistToBrakeM > Plan.PullOutDistBeforeBrakeM + 35.0) && (Input.NearCurvAbs < 0.0028);
        if (bOnStraightBeforeBrake && PotentialTowDraft >= 0.12
            && Ahead->InitialBumperGapM > TCfg.TowStayMinGapM && Ahead->InitialBumperGapM < TCfg.TowStayMaxGapM
            && !bCloseSlingshotRelease && ClosingMps < TCfg.TowStayMaxClosingMps)
        {
            Plan.bStayInTowBeforePullOut = true;
        }
        Plan.bInPullOutWindow = (C0->DistToBrakeM <= Plan.PullOutDistBeforeBrakeM + 35.0 && C0->DistToBrakeM > -30.0)
            || (Ahead->InitialBumperGapM <= TCfg.TowStayMinGapM)
            || bCloseSlingshotRelease
            || (ClosingMps >= TCfg.TowStayMaxClosingMps && Ahead->InitialBumperGapM <= 22.0);

        const bool bNextCornerGoodPass = (C1 && C1->OvertakeScore >= 0.55);
        const bool bLowOrCoveredEntry = Plan.bLeadDefendingInside
            || (C0->OvertakeScore < 0.44)
            || (Plan.RacePhase == ERacePhase::Lap1Survival && C0->bIsHairpinOrChicane);
        if ((C0->ExitLeverageScore >= 0.42 && bLowOrCoveredEntry && C0->DistToEntryM <= 155.0 && C0->DistToExitM > 15.0)
            || (C0->ExitLeverageScore >= 0.65 && bNextCornerGoodPass && Plan.bLeadDefendingInside && C0->DistToEntryM <= 170.0))
        {
            Plan.bPreferExitSetupOverDive = true;
        }

        const double TrailTimeGapS = Ahead->InitialBumperGapM / FMath::Max(15.0, Input.Ego.SpeedMps);
        const bool bTightChicaneEntry = C0->bIsHairpinOrChicane && (C0->GapToNextCornerM < 55.0) && (C0->NextCornerSign == -C0->TurnSign);
        if (Input.LapCount >= 1 && Plan.RacePhase != ERacePhase::Lap1Survival
            && (Input.SpatialField->ClosestSideIdx == INDEX_NONE)
            && !Plan.bHighSpeedSweeperAhead && !bVerticalCrestUnload && !bTightChicaneEntry
            && (Plan.InsideSign != 0) && (C0->ExitLeverageScore >= 0.38) && (C0->MinApexSpeedMps <= 50.0)
            && (C0->DistToEntryM <= 125.0) && (C0->DistToExitM > 0.0)
            && (Ahead->InitialBumperGapM >= 6.0) && (TrailTimeGapS >= 0.30 && TrailTimeGapS <= 0.95))
        {
            const int32 VOutsideSign = -Plan.InsideSign;
            const double LeverageFrac = SmoothStepRange(0.38, 0.85, C0->ExitLeverageScore);
            const double StyleBias = FMath::Clamp(0.5 * (Input.DriverDNA.LineStyleVU + 1.0), 0.0, 1.0);
            const double DesiredVOffsetM = FMath::Clamp(0.52 + 0.24 * LeverageFrac + 0.14 * StyleBias, 0.50, 0.90);
            const double SafeVBoundM = FMath::Max(1.0, Input.SafeHalfWidthM - 0.95);
            const double ActualVOffM = FMath::Clamp(Input.PlannedLineLatM + double(VOutsideSign) * DesiredVOffsetM, -SafeVBoundM, SafeVBoundM) - Input.PlannedLineLatM;
            if (FMath::Abs(ActualVOffM) >= 0.35)
            {
                Plan.ProactiveVLineOffsetM = ActualVOffM;
                Plan.ProactiveVLineExitStraightM = C0->FollowingStraightM;
                Plan.bProactiveVLineSetupActive = true;
            }
        }

        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const double HeatW = (Input.Thermal.bValid
            && (Input.Thermal.FrontMaxFlashC > Input.DriverDNA.ThermalFlashOnsetC() - 5.0
                || Input.Thermal.FrontMeanTreadC > Input.DriverDNA.ThermalTreadOnsetC() - 2.0)) ? 1.0 : 0.0;
        const double CareW = FMath::Max(HeatW, (TireMgmt >= 0.75) ? 1.0 : 0.0);
        const bool bInDirtyAirWindow = (Plan.RacePhase != ERacePhase::Lap1Survival) && !bVerticalCrestUnload
            && (Ahead->InitialBumperGapM >= 6.5 && Ahead->InitialBumperGapM <= 35.0 + 4.0 * HeatW)
            && (Draft >= 0.14 - 0.03 * CareW)
            && (Input.Ego.SpeedMps >= 45.0 - 2.0 * HeatW)
            && (Input.MidCurvAbs < 0.0088)
            && (C0->MinApexSpeedMps >= 40.0 - 2.0 * HeatW)
            && (Plan.bHighSpeedSweeperAhead || (C0->PeakAeroLatG >= 1.20 - 0.06 * HeatW && C0->DistToEntryM <= 185.0));
        if (bInDirtyAirWindow)
        {
            const double ThermalBoostM = (Plan.RacePhase == ERacePhase::ThermalRecovery)
                ? 0.14 : (0.06 * HeatW + (0.04 + 0.04 * HeatW) * TireMgmt);
            const double MaxEscM = (HeatW > 0.0 || Plan.RacePhase == ERacePhase::ThermalRecovery) ? TCfg.CleanAirMaxOffsetM : 0.80;
            const double DesiredMagM = FMath::Clamp(TCfg.CleanAirMinOffsetM + 0.35 * Draft + ThermalBoostM, TCfg.CleanAirMinOffsetM, MaxEscM);
            const double EscapeBoundM = FMath::Min(Input.SafeHalfWidthM - 0.65, 3.25);

            auto EvaluateCleanAirSign = [&](int32 Sign, double& OutActualOffsetM, double& OutMaxCurvRatio) -> bool
            {
                OutActualOffsetM = FMath::Clamp(Input.PlannedLineLatM + double(Sign) * DesiredMagM, -EscapeBoundM, EscapeBoundM) - Input.PlannedLineLatM;
                if (FMath::Abs(OutActualOffsetM) < TCfg.CleanAirMinOffsetM)
                {
                    OutMaxCurvRatio = PhysConst.LargeScalar;
                    return false;
                }
                double WorstRatio = 1.0;
                if (Input.TrackPreview && Input.TrackPreview->HasSamples())
                {
                    for (double DistM = 0.0; DistM <= 80.5; DistM += 20.0)
                    {
                        double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = PhysConst.DefaultTrackHalfWidthM, RAcc = 0.0;
                        FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Input.Ego.StationM + DistM, RV, RK, RLat, RHw, RAcc);
                        const double AbsK = FMath::Abs(RK);
                        if (AbsK > 0.0022)
                        {
                            const bool bInside = (RK * OutActualOffsetM) > 0.0;
                            const double Ratio = bInside
                                ? (1.0 / FMath::Max(0.20, 1.0 - AbsK * FMath::Abs(OutActualOffsetM)))
                                : (1.0 / (1.0 + AbsK * FMath::Abs(OutActualOffsetM)));
                            WorstRatio = FMath::Max(WorstRatio, Ratio);
                        }
                    }
                }
                else if (C0 && C0->TurnSign != 0 && FMath::Abs(Input.UpcomingSignedCurvInvM) > 0.0022)
                {
                    const bool bInside = (C0->TurnSign * Sign) > 0;
                    const double AbsK = FMath::Abs(Input.UpcomingSignedCurvInvM);
                    WorstRatio = bInside
                        ? (1.0 / FMath::Max(0.20, 1.0 - AbsK * FMath::Abs(OutActualOffsetM)))
                        : (1.0 / (1.0 + AbsK * FMath::Abs(OutActualOffsetM)));
                }
                OutMaxCurvRatio = WorstRatio;
                return WorstRatio <= TCfg.CleanAirMaxCurvRatio;
            };

            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            const int32 PreferredSign = (Plan.InsideSign != 0) ? -Plan.InsideSign : ((LeadLatM >= Input.PlannedLineLatM) ? -1 : +1);
            double PrefOffM = 0.0, PrefRatio = PhysConst.LargeScalar, AltOffM = 0.0, AltRatio = PhysConst.LargeScalar;
            const bool bPrefSafe = EvaluateCleanAirSign(PreferredSign, PrefOffM, PrefRatio);
            const bool bAltSafe = EvaluateCleanAirSign(-PreferredSign, AltOffM, AltRatio);
            const double ChosenOffM = (bPrefSafe && (!bAltSafe || PrefRatio <= AltRatio + 0.005)) ? PrefOffM : (bAltSafe ? AltOffM : 0.0);
            if (FMath::Abs(ChosenOffM) >= TCfg.CleanAirMinOffsetM)
            {
                Plan.DirtyAirEscapeOffsetM = ChosenOffM;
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
    using namespace TacticalDetail;

    FPressureMistakeOutput Out;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    State.MistakeCooldownS = FMath::Max(0.0, State.MistakeCooldownS - SafeDt);

    double CloseRearGapS = PhysConst.LargeTimeS;
    double RearThreatLatM = Input.Ego.LateralM;
    bool bHasClosePursuer = false;
    bool bCloseCarInlineAhead = false;
    bool bDeadAsternBehind = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        const double RefSpeedMps = FMath::Max(18.0, Input.Ego.SpeedMps);
        for (int32 RearIdx : { Field.ClosestBehindIdx, Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Nb = Field.Neighbors[RearIdx];
            const double MaxGapM = (RearIdx == Field.ClosestBehindIdx) ? 34.0 : 18.0;
            if (Nb.InitialBumperGapM >= 0.0 && Nb.InitialBumperGapM <= MaxGapM)
            {
                const double GapS = Nb.InitialBumperGapM / RefSpeedMps;
                if (GapS < 0.60)
                {
                    bHasClosePursuer = true;
                    if (GapS < CloseRearGapS)
                    {
                        CloseRearGapS = GapS;
                        RearThreatLatM = Input.Ego.LateralM + Nb.InitialDnM;
                    }
                }
            }
            if (Nb.InitialBumperGapM < TCfg.PressureDeadAsternGapM
                && FMath::Abs(Nb.InitialDnM) < (Input.Ego.HalfWidthM + Nb.HalfWidthM + 0.35))
            {
                bDeadAsternBehind = true;
            }
        }
        if (Field.ClosestInlineAheadIdx != INDEX_NONE && Field.Neighbors[Field.ClosestInlineAheadIdx].InitialBumperGapM < 18.0)
        {
            bCloseCarInlineAhead = true;
        }
    }

    const double LiveDraft = Input.SpatialField ? Input.SpatialField->Wake.DraftFactor : 0.0;
    const double PeakFlashC = Input.Thermal.bValid
        ? FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC) : PhysConst.AmbientTreadTempC;
    const double RearFlashC = Input.Thermal.bValid ? Input.Thermal.RearMaxFlashC : PhysConst.AmbientTreadTempC;
    const bool bDirtyAirThermalBraking = (LiveDraft >= 0.25) && (Input.Ego.AccelMps2 < -3.0) && (PeakFlashC > 110.0);

    const bool bUnderGenuinePressure = bHasClosePursuer || Input.bSideBySide || Input.bActiveDefense || bDirtyAirThermalBraking;
    Out.bUnderGenuinePressure = bUnderGenuinePressure;

    if (bUnderGenuinePressure)
    {
        State.SustainedPressureS += SafeDt;
        const double Vulnerability = Input.DriverDNA.PressureVulnerability();
        const double GapIntensity = bHasClosePursuer
            ? FMath::Clamp((0.62 - CloseRearGapS) / 0.48, 0.35, 1.35)
            : (Input.bActiveDefense ? 0.95 : (Input.bSideBySide ? 0.85 : 0.65));
        const double ThermalAmp = (PeakFlashC > 106.0) ? FMath::Clamp(1.0 + 0.035 * (PeakFlashC - 106.0), 1.0, 1.75) : 1.0;
        const double TargetStress = FMath::Clamp(0.68 * Vulnerability * GapIntensity * ThermalAmp, 0.0, 1.0);
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, FMath::Max(State.PressureLevel, TargetStress), SafeDt, 0.36 * Vulnerability * ThermalAmp);
    }
    else
    {
        State.SustainedPressureS = FMath::Max(0.0, State.SustainedPressureS - SafeDt * 2.5);
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, 0.0, SafeDt, 0.35);
    }
    State.PeakPressureLevel = FMath::Max(State.PeakPressureLevel, State.PressureLevel);

    if (State.MistakeTimerS > 0.0)
    {
        State.MistakeTimerS = FMath::Max(0.0, State.MistakeTimerS - SafeDt);
        if (bDeadAsternBehind)
        {
            State.BrakeDelayBiasM = 0.0;
            State.ExitThrottleScale = 1.0;
            if (FMath::Abs(State.ApexWideOffsetM) < 1.e-4) State.MistakeTimerS = 0.0;
        }
        if (Input.bSideBySide || bCloseCarInlineAhead || State.MistakeTimerS <= 0.0)
        {
            State.MistakeTimerS = 0.0;
            State.ActiveMistakeFlavor = 0;
            State.BrakeDelayBiasM = 0.0;
            State.ApexWideOffsetM = 0.0;
            State.ExitThrottleScale = 1.0;
        }
    }

    const FHorizonCornerRef* C0 = (Input.Horizon && Input.Horizon->NumCorners > 0 && Input.Horizon->Corners[0].bValid)
        ? &Input.Horizon->Corners[0] : nullptr;
    const double TriggerThreshold = Input.bHighDifficulty ? TCfg.PressureTriggerHigh : TCfg.PressureTriggerNonHigh;
    const double MinSustainedS = Input.bHighDifficulty ? TCfg.PressureMinSustainedHighS : TCfg.PressureMinSustainedNonHighS;

    if (bUnderGenuinePressure
        && !(Input.Horizon && Input.Horizon->RacePhase == ERacePhase::Lap1Survival)
        && !Input.bSideBySide && !bCloseCarInlineAhead
        && State.MistakeTimerS <= 0.0 && State.MistakeCooldownS <= 0.0
        && State.PressureLevel >= TriggerThreshold && State.SustainedPressureS >= MinSustainedS
        && Input.Ego.SpeedMps > 20.0 && C0 != nullptr && !C0->bIsHighSpeedAeroSweeper)
    {
        const bool bInBrakeEntryWindow = ((C0->DistToBrakeM <= 85.0) || (C0->DistToApexM > 12.0 && C0->DistToApexM <= 165.0))
            && (C0->MinApexSpeedMps < 48.0);
        const bool bInCornerExitWindow = (C0->DistToApexM <= 24.0 || C0->DistToExitM <= 55.0)
            && (C0->MinApexSpeedMps < 48.0);
        if ((bInBrakeEntryWindow || bInCornerExitWindow) && C0->CornerId != State.ActiveMistakeCornerId)
        {
            const double Roll = DeterministicUnitHash(Input.Ego.CarIndex, Input.LapCount, C0->CornerId, uint32(Input.DriverDNA.Archetype) + 7u);
            const double RearHeatAssist = 0.08 * (Input.Horizon ? Input.Horizon->ThermalRearExitRisk : 0.0);
            const double CornerStressThreshold = FMath::Clamp(TriggerThreshold + 0.14 * Roll - RearHeatAssist, TriggerThreshold, 0.68);

            if (State.PressureLevel >= CornerStressThreshold)
            {
                const double MagRoll = DeterministicUnitHash(Input.Ego.CarIndex, Input.LapCount, C0->CornerId, 99u);
                bool bAnyCloseLateralNeighbor = false;
                if (Input.SpatialField)
                {
                    for (int32 NIdx = 0; NIdx < Input.SpatialField->NumNeighbors; ++NIdx)
                    {
                        if (FMath::Abs(Input.SpatialField->Neighbors[NIdx].InitialDsM) < 8.5)
                        {
                            bAnyCloseLateralNeighbor = true;
                            break;
                        }
                    }
                }
                const int32 OutwardSign = (C0->TurnSign != 0) ? -C0->TurnSign : ((Input.PlannedLineLatM >= 0.0) ? -1 : +1);
                const double SafeBoundM = FMath::Max(1.0, Input.SafeHalfWidthM - 1.40);
                const double CandidateLat = FMath::Clamp(
                    Input.PlannedLineLatM + OutwardSign * FMath::Lerp(TCfg.PressureApexWideMinM, TCfg.PressureApexWideMaxM, MagRoll),
                    -SafeBoundM, SafeBoundM);
                double SafeWideOffset = (bAnyCloseLateralNeighbor || C0->MinApexSpeedMps > 38.0) ? 0.0 : (CandidateLat - Input.PlannedLineLatM);
                if (bHasClosePursuer && ((SafeWideOffset * (RearThreatLatM - Input.Ego.LateralM)) > 0.0)
                    && FMath::Abs(RearThreatLatM - Input.Ego.LateralM) < 3.2)
                {
                    SafeWideOffset = 0.0;
                }

                if (bDeadAsternBehind)
                {
                    if (FMath::Abs(SafeWideOffset) >= 0.20)
                    {
                        State.ActiveMistakeCornerId = C0->CornerId;
                        State.MistakeCooldownS = TCfg.PressureCooldownS;
                        ++State.MistakesTriggered;
                        State.ActiveMistakeFlavor = 1;
                        State.MistakeTimerS = FMath::Lerp(0.80, 1.05, MagRoll);
                        State.BrakeDelayBiasM = 0.0;
                        State.ApexWideOffsetM = SafeWideOffset;
                        State.ExitThrottleScale = 1.0;
                        State.PressureLevel *= 0.45;
                    }
                }
                else
                {
                    const bool bPreferExitHesitation = bInCornerExitWindow || (RearFlashC > 106.0)
                        || (MagRoll > 0.45) || (FMath::Abs(SafeWideOffset) < 0.20);
                    State.ActiveMistakeCornerId = C0->CornerId;
                    State.MistakeCooldownS = TCfg.PressureCooldownS;
                    ++State.MistakesTriggered;
                    State.ActiveMistakeFlavor = bPreferExitHesitation ? 2 : 1;
                    State.MistakeTimerS = FMath::Lerp(0.85, bPreferExitHesitation ? 1.15 : 1.10, MagRoll);
                    State.BrakeDelayBiasM = 0.0;
                    State.ApexWideOffsetM = bPreferExitHesitation ? 0.0 : SafeWideOffset;
                    State.ExitThrottleScale = FMath::Lerp(TCfg.PressureExitThrottleMax, TCfg.PressureExitThrottleMin, MagRoll);
                    State.PressureLevel *= 0.45;
                }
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
