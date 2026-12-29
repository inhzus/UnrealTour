#include "TourAIFrenetLattice.h"
#include "TourAILateralSafety.h"

namespace TourAI
{
namespace FrenetDetail
{
    // Pure mathematical coefficients for closed-form C^2 quintic Hermite polynomial (zero domain/config coupling).
    struct FQuinticMathCoeff
    {
        double MinLenM;
        double C3D0;
        double C3D1;
        double C4D0;
        double C4D1;
        double C5D0;
        double C5D1;
        double D1C3;
        double D1C4;
        double D1C5;
        double D2C3;
        double D2C4;
        double D2C5;
        double D3C3;
        double D3C4;
        double D3C5;
    };

    inline constexpr FQuinticMathCoeff QuinticMath = {
        .MinLenM = 5.0,
        .C3D0    = 10.0,
        .C3D1    = 4.0,
        .C4D0    = 15.0,
        .C4D1    = 7.0,
        .C5D0    = 6.0,
        .C5D1    = 3.0,
        .D1C3    = 3.0,
        .D1C4    = 4.0,
        .D1C5    = 5.0,
        .D2C3    = 6.0,
        .D2C4    = 12.0,
        .D2C5    = 20.0,
        .D3C3    = 6.0,
        .D3C4    = 24.0,
        .D3C5    = 60.0
    };

    // Consolidated execution & scoring parameters for the C^2 Frenet lattice & CBF filter (Item 355 + RC-5 de-aliasing).
    struct FLatticeExecConfig
    {
        double PolyDefaultLenM;
        double CbfMinAvailLatMps2;
        double CbfPairwiseReactS;
        double CbfPairwisePadM;
        double CbfNeighborScanRangeM;
        double CbfPullGain;
        double CbfVelGain;
        double CbfMaxOutwardPullM;
        double CbfTightApexCurvInvM;
        double LaunchHoldEndM;
        double LaunchBlendEndM;
        double LaunchMaxTimeS;
        double LaunchProgressEndM;
        double LaunchNearStartM;
        double HorizonMinSpeedMps;
        double HorizonMaxSpeedMps;
        double HorizonSlopeClamp;
        double HorizonCurvClamp;
        double BaseTransTimeS;
        double BaseTransMinM;
        double BaseTransMaxM;
        double PassTransTimeS;
        double PassTransMinM;
        double PassTransMaxM;
        double PassBlendRateMps;
        double SbsBlendRateMps;
        double DefendBlendRateMps;
        double FeintBlendRateMps;
        double DeadlockYieldDurS;
        double DeadlockPostLaunchM;
        double SbsCornerConcedeS;
        double SbsCornerDeadlockS;
        double SbsStraightDeadlockS;
        double MarginSmallM;
        double MarginDoorM;
        double MarginWideM;
        double MarginBufferM;
        double MarginTightM;
        double MarginSafetyM;
        double UtilityBaseInside;
        double UtilityBaseOutside;
        double UtilityMidGain;
        double UtilityLowGain;
        double UtilityHighGain;
        double UtilityStrongBias;
        double UtilityCommitBias;
        double UtilityZipperBias;
        double CurvLowBandInvM;
        double CurvMidBandInvM;
        double CurvHighBandInvM;
        double SpeedMinFallbackMps;
        double SpeedFloorMps;
        double DistShortM;
        double DistMediumM;
        double DistLongM;
        double DistApproachM;
        double DistFarM;
        // Semantically typed Frenet lattice & CBF constants (RC-5 de-aliasing)
        double CbfLongOverlapPadM;
        double CbfSafeGapMarginM;
        double CbfCarAccelGain;
        double CbfNoCloseMaxDecelMps2;
        double CbfRivalMaxAccelMps2;
        double CbfBrakeDecelScale;
        double CbfMinRecoveryLatAccelMps2;
        double CbfLatRecoveryUnsatScale;
        double CbfLatRecoverySatScale;
        double InsideCbfVelGainLoS;
        double InsideCbfVelGainHiS;
        double InsideCbfFfFadeDenomM;
        double InsideCbfThrottleSlopePerM;
        double InsideCbfThrottleFloor;
        double OutsideCbfFfFadeDenomM;
        double OutsideCbfOutwardVelThreshMps;
        double OutsideCbfThreatScale;
        double OutsideCbfThrottleSlopePerM;
        double OutsideCbfBrakeViolationThreshM;
        double OutsideCbfBrakeOutwardVelMps;
        double OutsideCbfBrakeViolationScale;
        double OutsideCbfBrakeFloorCap;
        double OutsideCbfFrictionCapFloor;
        double KerbCbfVelGainS;
        double KerbCbfFfFadeDenomM;
        double KerbCbfFfFadeMax;
        double StartGridLateTrackFrac;
        double HorizonMaxEstAccelMps2;
        double HorizonEstAccelBlend;
        double HorizonSlopeMinSpeedMps;
        double HoldFallbackCostIntent;
        double TowStayMinActiveW;
        double TowStayMinDraft;
        double LaunchOverlapLongPadM;
        double LaunchZipperBlendRateMps;
        double Lap1ZipperExtraClearM;
        double ThreeWideMinRoadWidthPadM;
        double ThreeWideCarCount;
        double ThreeWideExtraWidthPadM;
        double ThreeWideMinCorridorRoomM;
        double ThreeWideBehindDsM;
        double ThreeWideOutsideDsM;
        double ParallelPolyMinLenM;
        double SbsActivelyClosingMps;
        double SbsStraightSlowerDiffMps;
        double SbsInsideLeadMaxDsM;
        double Lap1ZipperCostIntentScale;
        double PhaseDoorClearanceScale;
        double DefaultPassScore;
        double DefaultExitScore;
        double CommitRangeExtraGapM;
        double CommitRangeAdaptiveFrac;
        double PullOutMinAheadGapM;
        double CandidateEvalBlendRateMps;
        double DnaBoldRef;
        double DnaBoldScale;
        double DnaBrakeDiveRef;
        double DnaBrakeDiveScale;
        double SpeedUrgencyHiMps;
        double SpeedUrgencyDraftGainMps;
        double SpeedUrgencyAheadBrakeBoostMps;
        double SpeedUrgencyDefendBoostMps;
        double LowPassScoreLo;
        double LowPassScoreHi;
        double Lap1BrkLungeAccelMps2;
        double LateNoOverlapPen;
        double FeintDefenderLatVelMps;
        double FeintCutbackMinExitScore;
        double FeintOutsideBlendRateMps;
        double FeintTargetOffsetM;
        double SameSideAbortInsetM;
        double SameSideAbortBlendRateMps;
        double SameSideAbortCostIntent;
        double FeintPassScoreWeight;
        double LateBrakeEgoAccelMps2;
        double LateBrakeDistThreshM;
        double InsideAlreadyBonus;
        double InsideDefBlockPen;
        double InsideBoldWeight;
        double OutsideDiveBiasWeight;
        double OutsideAlreadyBonus;
        double OutsideTightApexPen;
        double OutsideBoldWeight;
        double CutbackWideSetupOffsetM;
        double CutbackVLineStyleWeight;
        double CutbackHandoverYieldPen;
        double CutbackExitSetupBonus;
        double CutbackArmedBonus;
        double ProactiveVLineEdgePadM;
        double ProactiveVLineMinTtcS;
        double ProactiveVLineExitWeight;
        double ProactiveVLineStyleWeight;
        double CleanAirMinTtcS;
        double CleanAirBlendRateMps;
        double CleanAirCostIntent;
        double DefRearThreatMinGapM;
        double DefRearQuarterGuardGapM;
        double DefDefaultPassScore;
        double DefDefaultExitScore;
        double DefTightApexInsetM;
        double DefAlreadyInsideTolM;
        double DefD3MinGapM;
        double DefD3MaxGapM;
        double DefD3MinExitScore;
        double DefApexBlendStartDistM;
        double DefBehindPhaseMinSpeedMps;
        double DefBehindPhaseMaxS;
        double DefChallengerTowMaxDnM;
        double DefPassZoneMinScore;
        double DefPassZoneMinDistM;
        double DefClosingTrueMinMps;
        double DefCloseGapThreshM;
        double DefCloseGapClosingFloorMps;
        double DefMinEffScale;
        double DefAnchorExtraInsetM;
        double DefMirrorShiftScaleM;
        double DefMidSqueezeMinExitScore;
        double DefMidSqueezeMaxClosingMps;
        double DefMidSqueezeMaxCommit;
        double DefMidSqueezeShiftScaleM;
        double DefProactiveShiftScaleM;
        double EdgeCostLegalMarginM;
        double EdgeCostBandWidthFrac;
        double EdgeCostRatioCap;
        double RoadMetricDenomFloor;
        double TowDecayEndTimeS;
        double OverspeedBonusCapMps;
        double OverspeedFadeEndTimeS;
        double DoorCostPenCap;
        double OutBrakeAggRef;
        double OutBrakeLeadBonus;
        double OutBrakeGapRampStartM;
        double ExitGainSpeedScaleMps;
        double ExitGainBonusCap;
        // WP1: Per-car launch corridor, predictive merge gating & early aggression ramp
        double LaunchMergePredHorizonS;
        double LaunchMergePredLongPadM;
        double LaunchSafeDoorSpacingM;
        double LaunchEncroachDoorMarginM;
        double LaunchEncroachVelLeadS;
        double LaunchEncroachVelLeadMaxM;
        double LaunchCornerReleaseEntryM;
        double LaunchCornerReleaseBrakeM;
        double LaunchEarlyPackEndM;
        double LaunchEarlyPackMinDoorM;
        double LaunchEarlyPackMinTtcS;
        double LaunchEarlyPackBlendMinMps;
        double CbfLatClosingReactS;
        double CbfLatClosingMaxPadM;
        double CbfPredOverlapHorizonS;
        // WP2: Stateful C6 wet-line / dynamic dry-line scanner
        double WetLineEntryGainThresh;
        double WetLineExitGainThresh;
        double WetLineContinuityPenPerM;
        double WetLineSideHoldCooldownS;
        double WetLineDeepPuddleBypassMm;
        double WetLineTargetTauS;
        double WetLineMaxBlendRateMps;
        double WetLineStraightQuietMuGain;
        double WetLineStartSilenceProgressM;
        // WP3: Gentle wet passive CBF pull scaling floor
        double WetCbfPullScaleFloor;
        // WP4: Non-emergency lattice dwell & side-rival lateral smoothing
        double NonEmergencyDwellS;
        double DwellBypassTtcS;
        double DwellBypassCostDelta;
        double SideRivalLatFilterTauS;
    };

    inline constexpr FLatticeExecConfig LExec = {
        .PolyDefaultLenM       = 40.0,
        .CbfMinAvailLatMps2    = 4.0,
        .CbfPairwiseReactS     = 0.14,
        .CbfPairwisePadM       = 1.25,
        .CbfNeighborScanRangeM = 45.0,
        .CbfPullGain           = 2.60,
        .CbfVelGain            = 0.45,
        .CbfMaxOutwardPullM    = 2.85,
        .CbfTightApexCurvInvM  = 0.011,
        .LaunchHoldEndM        = 105.0,
        .LaunchBlendEndM       = 240.0,
        .LaunchMaxTimeS        = 4.2,
        .LaunchProgressEndM    = 320.0,
        .LaunchNearStartM      = 155.0,
        .HorizonMinSpeedMps    = 8.0,
        .HorizonMaxSpeedMps    = 115.0,
        .HorizonSlopeClamp     = 0.22,
        .HorizonCurvClamp      = 0.020,
        .BaseTransTimeS        = 1.20,
        .BaseTransMinM         = 24.0,
        .BaseTransMaxM         = 88.0,
        .PassTransTimeS        = 0.90,
        .PassTransMinM         = 20.0,
        .PassTransMaxM         = 68.0,
        .PassBlendRateMps      = 3.4,
        .SbsBlendRateMps       = 4.0,
        .DefendBlendRateMps    = 2.9,
        .FeintBlendRateMps     = 2.8,
        .DeadlockYieldDurS     = 2.0,
        .DeadlockPostLaunchM   = 700.0,
        .SbsCornerConcedeS     = 1.65,
        .SbsCornerDeadlockS    = 3.0,
        .SbsStraightDeadlockS  = 2.8,
        .MarginSmallM          = 0.15,
        .MarginDoorM           = 0.35,
        .MarginWideM           = 0.85,
        .MarginBufferM         = 0.65,
        .MarginTightM          = 0.55,
        .MarginSafetyM         = 0.45,
        .UtilityBaseInside     = 0.72,
        .UtilityBaseOutside    = 0.62,
        .UtilityMidGain        = 0.30,
        .UtilityLowGain        = 0.20,
        .UtilityHighGain       = 0.95,
        .UtilityStrongBias     = 1.20,
        .UtilityCommitBias     = 1.15,
        .UtilityZipperBias     = 1.35,
        .CurvLowBandInvM       = 0.0025,
        .CurvMidBandInvM       = 0.0055,
        .CurvHighBandInvM      = 0.012,
        .SpeedMinFallbackMps   = 15.0,
        .SpeedFloorMps         = 6.0,
        .DistShortM            = 12.0,
        .DistMediumM           = 18.0,
        .DistLongM             = 28.0,
        .DistApproachM         = 85.0,
        .DistFarM              = 145.0,
        .CbfLongOverlapPadM    = 0.10,
        .CbfSafeGapMarginM     = 1.35,
        .CbfCarAccelGain       = 2.5,
        .CbfNoCloseMaxDecelMps2 = 6.0,
        .CbfRivalMaxAccelMps2  = 4.0,
        .CbfBrakeDecelScale    = 0.85,
        .CbfMinRecoveryLatAccelMps2 = 5.0,
        .CbfLatRecoveryUnsatScale = 0.85,
        .CbfLatRecoverySatScale = 0.55,
        .InsideCbfVelGainLoS   = 0.30,
        .InsideCbfVelGainHiS   = 0.45,
        .InsideCbfFfFadeDenomM = 0.55,
        .InsideCbfThrottleSlopePerM = 0.85,
        .InsideCbfThrottleFloor = 0.45,
        .OutsideCbfFfFadeDenomM = 0.45,
        .OutsideCbfOutwardVelThreshMps = 0.65,
        .OutsideCbfThreatScale = 0.65,
        .OutsideCbfThrottleSlopePerM = 1.25,
        .OutsideCbfBrakeViolationThreshM = 0.18,
        .OutsideCbfBrakeOutwardVelMps = 0.55,
        .OutsideCbfBrakeViolationScale = 0.85,
        .OutsideCbfBrakeFloorCap = 0.65,
        .OutsideCbfFrictionCapFloor = 0.35,
        .KerbCbfVelGainS       = 0.30,
        .KerbCbfFfFadeDenomM   = 0.45,
        .KerbCbfFfFadeMax      = 0.45,
        .StartGridLateTrackFrac = 0.85,
        .HorizonMaxEstAccelMps2 = 5.0,
        .HorizonEstAccelBlend  = 0.45,
        .HorizonSlopeMinSpeedMps = 10.0,
        .HoldFallbackCostIntent = 0.60,
        .TowStayMinActiveW     = 0.35,
        .TowStayMinDraft       = 0.10,
        .LaunchOverlapLongPadM = 4.5,
        .LaunchZipperBlendRateMps = 1.25,
        .Lap1ZipperExtraClearM = 0.22,
        .ThreeWideMinRoadWidthPadM = 4.0,
        .ThreeWideCarCount     = 3.0,
        .ThreeWideExtraWidthPadM = 3.0,
        .ThreeWideMinCorridorRoomM = 1.15,
        .ThreeWideBehindDsM    = 0.15,
        .ThreeWideOutsideDsM   = 0.60,
        .ParallelPolyMinLenM   = 16.0,
        .SbsActivelyClosingMps = 0.30,
        .SbsStraightSlowerDiffMps = 0.15,
        .SbsInsideLeadMaxDsM   = 0.85,
        .Lap1ZipperCostIntentScale = 0.18,
        .PhaseDoorClearanceScale = 0.90,
        .DefaultPassScore      = 0.65,
        .DefaultExitScore      = 0.30,
        .CommitRangeExtraGapM  = 4.0,
        .CommitRangeAdaptiveFrac = 0.90,
        .PullOutMinAheadGapM   = 1.8,
        .CandidateEvalBlendRateMps = 3.2,
        .DnaBoldRef            = 0.65,
        .DnaBoldScale          = 0.45,
        .DnaBrakeDiveRef       = 0.65,
        .DnaBrakeDiveScale     = 0.42,
        .SpeedUrgencyHiMps     = 1.25,
        .SpeedUrgencyDraftGainMps = 0.90,
        .SpeedUrgencyAheadBrakeBoostMps = 0.65,
        .SpeedUrgencyDefendBoostMps = 0.45,
        .LowPassScoreLo        = 0.18,
        .LowPassScoreHi        = 0.45,
        .Lap1BrkLungeAccelMps2 = 2.5,
        .LateNoOverlapPen      = 1.25,
        .FeintDefenderLatVelMps = 0.45,
        .FeintCutbackMinExitScore = 0.45,
        .FeintOutsideBlendRateMps = 3.2,
        .FeintTargetOffsetM    = 1.35,
        .SameSideAbortInsetM   = 0.90,
        .SameSideAbortBlendRateMps = 1.6,
        .SameSideAbortCostIntent = 1.25,
        .FeintPassScoreWeight  = 0.35,
        .LateBrakeEgoAccelMps2 = 1.5,
        .LateBrakeDistThreshM  = 45.0,
        .InsideAlreadyBonus    = 0.30,
        .InsideDefBlockPen     = 0.45,
        .InsideBoldWeight      = 0.85,
        .OutsideDiveBiasWeight = 0.42,
        .OutsideAlreadyBonus   = 0.22,
        .OutsideTightApexPen   = 0.42,
        .OutsideBoldWeight     = 0.65,
        .CutbackWideSetupOffsetM = 0.95,
        .CutbackVLineStyleWeight = 0.28,
        .CutbackHandoverYieldPen = 0.55,
        .CutbackExitSetupBonus = 0.28,
        .CutbackArmedBonus     = 0.30,
        .ProactiveVLineEdgePadM = 0.95,
        .ProactiveVLineMinTtcS = 1.35,
        .ProactiveVLineExitWeight = 0.42,
        .ProactiveVLineStyleWeight = 0.18,
        .CleanAirMinTtcS       = 1.50,
        .CleanAirBlendRateMps  = 1.6,
        .CleanAirCostIntent    = 0.58,
        .DefRearThreatMinGapM  = 4.0,
        .DefRearQuarterGuardGapM = 6.0,
        .DefDefaultPassScore   = 0.60,
        .DefDefaultExitScore   = 0.30,
        .DefTightApexInsetM    = 1.35,
        .DefAlreadyInsideTolM  = 1.35,
        .DefD3MinGapM          = 4.0,
        .DefD3MaxGapM          = 20.0,
        .DefD3MinExitScore     = 0.42,
        .DefApexBlendStartDistM = 4.0,
        .DefBehindPhaseMinSpeedMps = 12.0,
        .DefBehindPhaseMaxS    = 0.45,
        .DefChallengerTowMaxDnM = 3.0,
        .DefPassZoneMinScore   = 0.22,
        .DefPassZoneMinDistM   = 8.0,
        .DefClosingTrueMinMps  = 0.15,
        .DefCloseGapThreshM    = 15.0,
        .DefCloseGapClosingFloorMps = 0.45,
        .DefMinEffScale        = 0.15,
        .DefAnchorExtraInsetM  = 0.30,
        .DefMirrorShiftScaleM  = 0.90,
        .DefMidSqueezeMinExitScore = 0.42,
        .DefMidSqueezeMaxClosingMps = 1.35,
        .DefMidSqueezeMaxCommit = 0.85,
        .DefMidSqueezeShiftScaleM = 0.95,
        .DefProactiveShiftScaleM = 1.20,
        .EdgeCostLegalMarginM  = 0.18,
        .EdgeCostBandWidthFrac = 0.45,
        .EdgeCostRatioCap      = 2.5,
        .RoadMetricDenomFloor  = 0.35,
        .TowDecayEndTimeS      = 3.0,
        .OverspeedBonusCapMps  = 3.0,
        .OverspeedFadeEndTimeS = 2.5,
        .DoorCostPenCap        = 2.5,
        .OutBrakeAggRef        = 0.55,
        .OutBrakeLeadBonus     = 0.35,
        .OutBrakeGapRampStartM = 15.0,
        .ExitGainSpeedScaleMps = 40.0,
        .ExitGainBonusCap      = 0.10,
        .LaunchMergePredHorizonS = 1.6,
        .LaunchMergePredLongPadM = 2.5,
        .LaunchSafeDoorSpacingM = 1.15,
        .LaunchEncroachDoorMarginM = 0.95,
        .LaunchEncroachVelLeadS = 0.25,
        .LaunchEncroachVelLeadMaxM = 0.65,
        .LaunchCornerReleaseEntryM = 45.0,
        .LaunchCornerReleaseBrakeM = 20.0,
        .LaunchEarlyPackEndM   = 220.0,
        .LaunchEarlyPackMinDoorM = 1.20,
        .LaunchEarlyPackMinTtcS = 1.80,
        .LaunchEarlyPackBlendMinMps = 1.50,
        .CbfLatClosingReactS   = 0.25,
        .CbfLatClosingMaxPadM  = 1.20,
        .CbfPredOverlapHorizonS = 0.65,
        .WetLineEntryGainThresh = 0.022,
        .WetLineExitGainThresh = 0.008,
        .WetLineContinuityPenPerM = 0.028,
        .WetLineSideHoldCooldownS = 2.0,
        .WetLineDeepPuddleBypassMm = 0.80,
        .WetLineTargetTauS     = 0.65,
        .WetLineMaxBlendRateMps = 1.35,
        .WetLineStraightQuietMuGain = 0.03,
        .WetLineStartSilenceProgressM = 260.0,
        .WetCbfPullScaleFloor  = 0.55,
        .NonEmergencyDwellS    = 0.50,
        .DwellBypassTtcS       = 1.50,
        .DwellBypassCostDelta  = 0.90,
        .SideRivalLatFilterTauS = 0.12
    };

    inline const FCarKinematicInput* FindKinCar(const FCarKinematicInput* AllCars, int32 NumCars, int32 CarIndex)
    {
        if (!AllCars) return nullptr;
        for (int32 I = 0; I < NumCars; ++I)
        {
            if (AllCars[I].CarIndex == CarIndex)
                return &AllCars[I];
        }
        return nullptr;
    }

    inline ELaneSlot ClassifySlot(double TrackLatM, double RivalLatM, int32 InsideSign, bool bHasLeft, bool bHasRight)
    {
        if (bHasLeft && bHasRight)
            return ELaneSlot::Middle;
        if (InsideSign == 0)
            return (TrackLatM <= RivalLatM) ? ELaneSlot::Inside : ELaneSlot::Outside;
        const bool bOnInsideOfRival = ((TrackLatM - RivalLatM) * InsideSign) > 0.0;
        return bOnInsideOfRival ? ELaneSlot::Inside : ELaneSlot::Outside;
    }

    struct FHorizonRoadNode
    {
        double TimeS = 0.0;
        double DsM = 0.0;
        double StationM = 0.0;
        double RefSpeedMps = PhysConst.DefaultRefSpeedMps;
        double SignedCurvInvM = 0.0;
        double PlanLatM = 0.0;
        double HalfWidthM = PhysConst.DefaultTrackHalfWidthM;
        double PlanAccelMps2 = 0.0;
        int32 PredStepIdx = 0;
    };
}

// =============================================================================
// FQuinticLateralPoly — Exact Closed-Form C^2 Quintic Frenet Polynomial
// =============================================================================

FQuinticLateralPoly FQuinticLateralPoly::Solve(
    double N0, double NPrime0, double NDoublePrime0,
    double NF, double NPrimeF, double TransitionLenM)
{
    const FrenetDetail::FQuinticMathCoeff& QM = FrenetDetail::QuinticMath;
    FQuinticLateralPoly P;
    const double L = FMath::Max(QM.MinLenM, TransitionLenM);
    P.LengthM = L;
    P.TargetLatM = NF;
    P.TargetSlope = NPrimeF;

    const double C0 = N0;
    const double C1 = NPrime0 * L;
    const double C2 = 0.5 * NDoublePrime0 * L * L;

    const double D0 = NF - (C0 + C1 + C2);
    const double D1 = NPrimeF * L - (C1 + 2.0 * C2);
    const double D2 = -2.0 * C2; // Target end curvature n''(1) = 0 for clean C^2 settle.

    P.C0 = C0;
    P.C1 = C1;
    P.C2 = C2;
    P.C3 = QM.C3D0 * D0 - QM.C3D1 * D1 + 0.5 * D2;
    P.C4 = -QM.C4D0 * D0 + QM.C4D1 * D1 - D2;
    P.C5 = QM.C5D0 * D0 - QM.C5D1 * D1 + 0.5 * D2;
    return P;
}

double FQuinticLateralPoly::EvalPos(double DsM) const
{
    if (DsM <= 0.0) return C0;
    if (DsM >= LengthM) return TargetLatM + TargetSlope * (DsM - LengthM);
    const double X = DsM / LengthM;
    return C0 + X * (C1 + X * (C2 + X * (C3 + X * (C4 + X * C5))));
}

double FQuinticLateralPoly::EvalSlope(double DsM) const
{
    if (DsM <= 0.0) return C1 / LengthM;
    if (DsM >= LengthM) return TargetSlope;
    const FrenetDetail::FQuinticMathCoeff& QM = FrenetDetail::QuinticMath;
    const double X = DsM / LengthM;
    const double D = C1 + X * (2.0 * C2 + X * (QM.D1C3 * C3 + X * (QM.D1C4 * C4 + X * QM.D1C5 * C5)));
    return D / LengthM;
}

double FQuinticLateralPoly::EvalCurv(double DsM) const
{
    if (DsM <= 0.0) return (2.0 * C2) / (LengthM * LengthM);
    if (DsM >= LengthM) return 0.0;
    const FrenetDetail::FQuinticMathCoeff& QM = FrenetDetail::QuinticMath;
    const double X = DsM / LengthM;
    const double D2 = 2.0 * C2 + X * (QM.D2C3 * C3 + X * (QM.D2C4 * C4 + X * QM.D2C5 * C5));
    return D2 / (LengthM * LengthM);
}

double FQuinticLateralPoly::EvalThirdDeriv(double DsM) const
{
    if (DsM < 0.0 || DsM >= LengthM) return 0.0;
    const FrenetDetail::FQuinticMathCoeff& QM = FrenetDetail::QuinticMath;
    const double X = DsM / LengthM;
    const double D3 = QM.D3C3 * C3 + X * (QM.D3C4 * C4 + X * QM.D3C5 * C5);
    return D3 / (LengthM * LengthM * LengthM);
}

// =============================================================================
// FTourAISafetyCBF — Non-Bypassable Hard Control Barrier Function & FIA Filter
// =============================================================================

double FTourAISafetyCBF::ComputeTrackBoundaryBarrier(
    double CenterLatM,
    double LatVelMps,
    double TrackHalfWidthM,
    double CarHalfWidthM,
    double MarginM,
    double AvailLatAccelMps2)
{
    const double SafeLimitM = FMath::Max(0.5, TrackHalfWidthM - CarHalfWidthM - MarginM);
    const double OutwardSign = (CenterLatM >= 0.0) ? +1.0 : -1.0;
    const double OutwardVelMps = FMath::Max(0.0, OutwardSign * LatVelMps);
    const double SafeAyMps2 = FMath::Max(FrenetDetail::LExec.CbfMinAvailLatMps2, AvailLatAccelMps2);
    const double StoppingLatM = (OutwardVelMps * OutwardVelMps) / (2.0 * SafeAyMps2);
    return SafeLimitM - FMath::Abs(CenterLatM) - StoppingLatM;
}

double FTourAISafetyCBF::ComputePairwiseCarBarrier(
    double DsM,
    double DnM,
    double ClosingSpeedMps,
    double CombHalfLenM,
    double CombHalfWidthM,
    double DoorMarginM,
    double MaxBrakeDecelMps2)
{
    const double PosClose = FMath::Max(0.0, ClosingSpeedMps);
    const double SafeDecel = FMath::Max(FrenetDetail::LExec.CbfMinAvailLatMps2, MaxBrakeDecelMps2);
    // Reaction + stopping-distance longitudinal semi-axis; lateral door semi-axis.
    const double StopDistM = 0.14 * PosClose + (PosClose * PosClose) / (2.0 * SafeDecel);
    const double LEff = FMath::Max(2.0, CombHalfLenM + FrenetDetail::LExec.CbfPairwisePadM + StopDistM);
    const double WEff = FMath::Max(PhysConst.SafeLatBoundFloorM, CombHalfWidthM + DoorMarginM);
    const double NormS = DsM / LEff;
    const double NormN = DnM / WEff;
    return (NormS * NormS + NormN * NormN) - 1.0;
}

FCbfPlanFilterOutput FTourAISafetyCBF::FilterPlan(
    const FCbfPlanFilterInput& Input,
    double ProposedTrackLatM,
    double ProposedAccelMps2,
    double ProposedSpeedCapMps)
{
    using namespace FrenetLatticeCal;

    FCbfPlanFilterOutput Out;
    Out.SafeTrackLatM = ProposedTrackLatM;
    Out.CbfMaxAccelMps2 = ProposedAccelMps2;
    Out.CbfSpeedCapMps = ProposedSpeedCapMps;

    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeHalfW = (Input.TrackHalfWidthM > 1.0 && Input.SafeHalfWidthM <= 0.0)
        ? FTourAILateralSafety::ComputeCornerSafeCorridorM(Input.TrackHalfWidthM, Ego.HalfWidthM, Ego.SpeedMps, Input.UpcomingAbsCurvInvM, false)
        : Input.SafeHalfWidthM;

    // 1. Track-Boundary CBF (strictly invariant on exact free-air TUMFTM line unless outward drift threatens white line).
    const double MarginForCbf = Input.bPreserveExactPlannedLine
        ? Cfg.FreeAirWhiteLineMarginM
        : FMath::Max(FrenetDetail::LExec.MarginSmallM, Input.TrackHalfWidthM - Ego.HalfWidthM - SafeHalfW);
    Out.TrackBarrierH = ComputeTrackBoundaryBarrier(
        Ego.LateralM, Ego.LateralVelMps,
        Input.TrackHalfWidthM, Ego.HalfWidthM,
        MarginForCbf, Input.MaxLatAccelMps2);

    if (!Input.bPreserveExactPlannedLine)
    {
        const double BoundM = SafeHalfW;
        if (Out.SafeTrackLatM > BoundM || Out.SafeTrackLatM < -BoundM)
        {
            Out.SafeTrackLatM = FMath::Clamp(Out.SafeTrackLatM, -BoundM, BoundM);
            Out.bTrackBarrierActive = true;
        }
        // If current outward velocity threatens the barrier (h_track < 0), project target inward strictly.
        if (Out.TrackBarrierH < 0.0)
        {
            const double InwardDir = (Ego.LateralM >= 0.0) ? -1.0 : +1.0;
            const double RequiredInwardLat = Ego.LateralM + InwardDir * FMath::Clamp(-Out.TrackBarrierH * 1.4, FrenetDetail::LExec.MarginSmallM, PhysConst.SafeLatBoundFloorM);
            if ((InwardDir < 0.0 && Out.SafeTrackLatM > RequiredInwardLat)
                || (InwardDir > 0.0 && Out.SafeTrackLatM < RequiredInwardLat))
            {
                Out.SafeTrackLatM = FMath::Clamp(RequiredInwardLat, -BoundM, BoundM);
                Out.bTrackBarrierActive = true;
            }
        }
    }
    else if (Out.TrackBarrierH < -FrenetDetail::LExec.MarginSmallM)
    {
        // Even on nominal line, extreme lateral perturbation gets rescued inside dry asphalt.
        const double WhiteBound = FMath::Max(1.0, Input.TrackHalfWidthM - Ego.HalfWidthM - Cfg.FreeAirWhiteLineMarginM);
        Out.SafeTrackLatM = FMath::Clamp(Out.SafeTrackLatM, -WhiteBound, WhiteBound);
        Out.bTrackBarrierActive = true;
    }

    // 2. Pairwise Car-to-Car Stopping-Distance Elliptical CBF over all tracked neighbors.
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            const double CombHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
            const double CombHalfW = Ego.HalfWidthM + Nb.HalfWidthM;
            const double RivalLatM = Ego.LateralM + Nb.InitialDnM;

            // Only close neighbors within 45 m can threaten the stopping-distance ellipsoid.
            if (FMath::Abs(Nb.InitialDsM) > FrenetDetail::LExec.CbfNeighborScanRangeM) continue;

            const double ClosingMps = (Nb.InitialDsM > 0.0) ? (Ego.SpeedMps - Nb.SpeedMps) : 0.0;
            const double AbsDnNow = FMath::Abs(Nb.InitialDnM);
            const double AbsDnTarget = FMath::Abs(RivalLatM - Out.SafeTrackLatM);
            // Parallel-Lane Longitudinal CBF Release (Item 327 Wave 2):
            // When Ego is committed to an open parallel passing corridor (|dn| >= CombW + 0.35 m),
            // use strictly door clearance width W_eff = CombW + 0.35 m in longitudinal CBF so the
            // attacker carries 100% of its slipstream speed past the defender.
            const bool bParallelPassCorridor = Input.bCommittedParallelPass
                && !Nb.bLongitudinalOverlapNow
                && (AbsDnNow >= CombHalfW + Cfg.CbfParallelPassDoorMarginM
                    || AbsDnTarget >= CombHalfW + Cfg.CbfParallelPassDoorMarginM);
            const double LongDoorMarginM = bParallelPassCorridor
                ? Cfg.CbfParallelPassDoorMarginM
                : Cfg.FiaMandatoryDoorMarginM;
            const double HCar = ComputePairwiseCarBarrier(
                Nb.InitialDsM, Nb.InitialDnM, ClosingMps,
                CombHalfLen, CombHalfW, LongDoorMarginM, Input.MaxBrakeDecelMps2);
            Out.MinCarBarrierH = FMath::Min(Out.MinCarBarrierH, HCar);

            // A. Lateral door barrier when longitudinally overlapped (or imminently overlapping within 0.65 s
            //    from an adjacent lane during launch hold or active lateral convergence at speed — never
            //    triggering false lateral shoves during low-speed hairpin braking queues!).
            const bool bRivalOnLeftPred = (RivalLatM < Ego.LateralM)
                || (FMath::IsNearlyEqual(RivalLatM, Ego.LateralM, PhysConst.SmallEpsilon) && Ego.CarIndex > Nb.CarIndex);
            const double LatClosingPredMps = FMath::Max(0.0, bRivalOnLeftPred
                ? (Nb.LateralVelMps - Ego.LateralVelMps)
                : (Ego.LateralVelMps - Nb.LateralVelMps));
            const double PredOverlapPadM = CombHalfLen
                + (Input.bLaunchHoldExemptLongitudinal ? FrenetDetail::LExec.LaunchMergePredLongPadM : 1.0);
            const double DsAfterPredM = Nb.InitialDsM + (Nb.SpeedMps - Ego.SpeedMps) * FrenetDetail::LExec.CbfPredOverlapHorizonS;
            const double MinPredDsM = FMath::Min(Nb.InitialDsM, DsAfterPredM);
            const double MaxPredDsM = FMath::Max(Nb.InitialDsM, DsAfterPredM);
            const bool bAdjacentLaneNow = (AbsDnNow >= CombHalfW - FrenetDetail::LExec.MarginDoorM);
            const bool bImminentAdjacentOverlap = !Nb.bLongitudinalOverlapNow
                && bAdjacentLaneNow
                && (MinPredDsM <= PredOverlapPadM && MaxPredDsM >= -PredOverlapPadM)
                && (Input.bLaunchHoldExemptLongitudinal
                    || (AbsDnNow < CombHalfW + Cfg.FiaMandatoryDoorMarginM + FrenetDetail::LExec.MarginBufferM));
            if (Nb.bLongitudinalOverlapNow || bImminentAdjacentOverlap)
            {
                const bool bRivalOnLeft = bRivalOnLeftPred;
                const double LatClosingMps = LatClosingPredMps;
                const double LatBrakeAccelMps2 = FMath::Max(FrenetDetail::LExec.CbfMinRecoveryLatAccelMps2, Input.MaxLatAccelMps2 * 0.5);
                const double LatStopPadM = (LatClosingMps > FrenetDetail::LExec.MarginSmallM)
                    ? FMath::Clamp(
                        (LatClosingMps * LatClosingMps) / (2.0 * LatBrakeAccelMps2)
                            + FrenetDetail::LExec.CbfLatClosingReactS * LatClosingMps,
                        0.0, FrenetDetail::LExec.CbfLatClosingMaxPadM)
                    : 0.0;
                const double MinLatSpace = CombHalfW + Cfg.FiaMandatoryDoorMarginM + LatStopPadM;
                if (bRivalOnLeft)
                {
                    const double MinAllowed = FMath::Min(SafeHalfW, RivalLatM + MinLatSpace);
                    if (Out.SafeTrackLatM < MinAllowed - 0.01)
                    {
                        Out.SafeTrackLatM = MinAllowed;
                        Out.bCarBarrierActive = true;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                }
                else
                {
                    const double MaxAllowed = FMath::Max(-SafeHalfW, RivalLatM - MinLatSpace);
                    if (Out.SafeTrackLatM > MaxAllowed + 0.01)
                    {
                        Out.SafeTrackLatM = MaxAllowed;
                        Out.bCarBarrierActive = true;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                }
            }
            // B. Longitudinal stopping-distance barrier ONLY when rival is ahead AND laterally overlapping
            //    our trajectory (exempt during launch hold where same-column spacing is handled separately).
            if (!Nb.bLongitudinalOverlapNow && !Input.bLaunchHoldExemptLongitudinal && Nb.InitialDsM > CombHalfLen + FrenetDetail::LExec.CbfLongOverlapPadM && HCar < 0.0)
            {
                const double LatCheckNowM = bParallelPassCorridor
                    ? (CombHalfW + Cfg.CbfParallelPassDoorMarginM)
                    : (CombHalfW + FrenetDetail::LExec.MarginSafetyM);
                const double LatCheckTargetM = bParallelPassCorridor
                    ? (CombHalfW + Cfg.CbfParallelPassDoorMarginM)
                    : (CombHalfW + FrenetDetail::LExec.MarginTightM);
                if (AbsDnNow < LatCheckNowM && AbsDnTarget < LatCheckTargetM)
                {
                    // Compute exact minimal CBF braking acceleration enforcing h_dot + gamma * h >= 0.
                    const double SafeGap = FMath::Max(PhysConst.SmallEpsilon, Nb.InitialBumperGapArcM - FrenetDetail::LExec.CbfSafeGapMarginM);
                    const double ReqDecel = (ClosingMps > 0.0)
                        ? FMath::Clamp((ClosingMps * ClosingMps) / (2.0 * SafeGap) + Cfg.CbfCarGammaPerS * (-HCar) * FrenetDetail::LExec.CbfCarAccelGain,
                            0.0, Input.MaxBrakeDecelMps2)
                        : FMath::Clamp(Cfg.CbfCarGammaPerS * (-HCar) * 2.0, 0.0, FrenetDetail::LExec.CbfNoCloseMaxDecelMps2);
                    const double RivalAcc = FMath::Clamp(Nb.FilteredAccelMps2, -PhysConst.DefaultLatAccelMps2, FrenetDetail::LExec.CbfRivalMaxAccelMps2);
                    const double CbfAccelLimit = FMath::Min(RivalAcc, 0.0) - ReqDecel;
                    const double CbfVLimit = FMath::Sqrt(FMath::Max(0.0,
                        Nb.SpeedMps * Nb.SpeedMps + 2.0 * FMath::Max(FrenetDetail::LExec.CbfMinAvailLatMps2, Input.MaxBrakeDecelMps2 * FrenetDetail::LExec.CbfBrakeDecelScale) * SafeGap));

                    if (CbfAccelLimit < Out.CbfMaxAccelMps2)
                    {
                        Out.CbfMaxAccelMps2 = CbfAccelLimit;
                        Out.bCarBarrierActive = true;
                        Out.bLongitudinalCbfActive = true;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                    if (Out.CbfSpeedCapMps <= 0.0 || CbfVLimit < Out.CbfSpeedCapMps)
                    {
                        Out.CbfSpeedCapMps = CbfVLimit;
                    }
                }
            }
        }
    }

    return Out;
}

FCbfDriveFilterOutput FTourAISafetyCBF::FilterDriveExecution(const FCbfDriveFilterInput& Input)
{
    using namespace FrenetLatticeCal;

    FCbfDriveFilterOutput Out;
    const double PeakAy = FMath::Max(FrenetDetail::LExec.CbfMinAvailLatMps2, Input.PeakLatAccelMps2);
    const double RLat = FMath::Clamp(FMath::Abs(Input.CurrentLatAccelMps2) / PeakAy, 0.0, 1.0);
    Out.FrictionCircleBrakeCap = FMath::Sqrt(FMath::Max(0.0, 1.0 - RLat * RLat));

    // Available inward lateral recovery authority (reduced slightly when tires are already saturated).
    const double AvailLatRecoveryMps2 = FMath::Max(FrenetDetail::LExec.CbfMinRecoveryLatAccelMps2, PeakAy * FMath::Lerp(FrenetDetail::LExec.CbfLatRecoveryUnsatScale, FrenetDetail::LExec.CbfLatRecoverySatScale, RLat));
    const double EdgeSign = (Input.CurCenterLatM >= 0.0) ? +1.0 : -1.0;

    // 1. Primary FIA White-Line Control Barrier Function h_track(n, n_dot):
    //    When clean inside the track with no outward velocity, h_track > 0 -> STRICTLY ZERO intervention!
    //    When outward drift (rear tire spin, off-camber exit, pressure mistake, or racecraft squeeze)
    //    approaches the white line, stopping-distance term n_dot^2/(2*a_y) activates BEFORE crossing!
    const double EffMarginM = Input.bMistakeWideActive
        ? FMath::Max(Input.InwardEdgeMarginM, 0.14)
        : Input.InwardEdgeMarginM;
    const double HTrack = ComputeTrackBoundaryBarrier(
        Input.CurCenterLatM, Input.LatVelMps,
        Input.TrackHalfWidthM, Input.CarHalfWidthM,
        EffMarginM, AvailLatRecoveryMps2);
    Out.TrackBarrierH = HTrack;

    // 2. Inner-Apex Stepped Kerb-Lip CBF (eliminates 1-frame inside-wheel kerb unloading at tight hairpins
    //    like Silverstone Vale without touching straight or medium-corner pace!).
    //    Activates ONLY on the inside of tight corners (|K| > 0.011) when inward position + velocity
    //    approaches within KerbLipCbfMarginM (16 cm) of the painted white line / kerb lip.
    const double AbsK = FMath::Abs(Input.LocalSignedCurvInvM);
    const bool bOnInsideOfTightApex = (AbsK > 0.011) && ((Input.CurCenterLatM * Input.LocalSignedCurvInvM) > 0.0);
    double HKerb = 1.0;
    if (bOnInsideOfTightApex)
    {
        HKerb = ComputeTrackBoundaryBarrier(
            Input.CurCenterLatM, Input.LatVelMps,
            Input.TrackHalfWidthM, Input.CarHalfWidthM,
            KerbLipCbfMarginM, AvailLatRecoveryMps2);
    }

    // Apply minimal inward aim correction from whichever barrier is violated.
    // On the INSIDE apex of a corner (CurCenterLatM * LocalSignedCurvInvM > 0, |K| > 0.0020),
    // never yank +2.85 m outward, kill 100% corner curvature feedforward, or slam heavy CBF brakes
    // (which launches high-speed 230 kph cars off the outside of Maggotts/Becketts!); apply only a
    // gentle kerb-clearance nudge while preserving full hard white-line CBF on outside edges & straights.
    const double OutwardVelMps = FMath::Max(0.0, EdgeSign * Input.LatVelMps);
    const bool bOnInsideOfCorner = (AbsK > Cfg.InsideCornerCbfMinCurvInvM)
        && ((Input.CurCenterLatM * Input.LocalSignedCurvInvM) > 0.0);
    if (HTrack < 0.0)
    {
        const double ViolationM = -HTrack;
        Out.bEdgeCbfTriggered = true;
        if (bOnInsideOfCorner)
        {
            const double SafeEdgeDistM = FMath::Max(0.5, Input.TrackHalfWidthM - Input.CarHalfWidthM);
            const double PastAsphaltM = FMath::Abs(Input.CurCenterLatM) - SafeEdgeDistM;
            // AI 4.4 Wave 1 (RC-2): Velocity-predictive inside CBF for multi-car / off-line cornering
            // (activates steering pullback proactively across [0.25, 0.75] m predicted intrusion while
            //  preserving Solo High legal-kerb tolerance untouched).
            const bool bUsePredictiveInsideCbf = Input.bRacecraftOffLine || Input.bMultiCarActive;
            const double PredPastAsphaltM = PastAsphaltM + (OutwardVelMps * OutwardVelMps) / (2.0 * AvailLatRecoveryMps2);
            const double InsideCutW = bUsePredictiveInsideCbf
                ? SmoothStepRange(Cfg.InsideCornerCbfPredStartM, Cfg.InsideCornerCbfPredFullM, PredPastAsphaltM)
                : SmoothStepRange(Cfg.InsideCornerCbfEscalateStartM, Cfg.InsideCornerCbfEscalateFullM, PastAsphaltM);
            const double EffMaxPullM = FMath::Lerp(Cfg.InsideCornerCbfMaxPullM, Cfg.InsideCornerCbfEscalateMaxPullM, InsideCutW);
            const double EffMaxFfFade = FMath::Lerp(Cfg.InsideCornerCbfMaxFfFade, Cfg.InsideCornerCbfEscalateMaxFfFade, InsideCutW);
            const double PullGain = FMath::Lerp(1.85, 2.50, InsideCutW);
            const double VelGain = FMath::Lerp(FrenetDetail::LExec.InsideCbfVelGainLoS, FrenetDetail::LExec.InsideCbfVelGainHiS, InsideCutW);
            Out.InwardAimPullM = -EdgeSign * FMath::Clamp(ViolationM * PullGain + OutwardVelMps * VelGain, 0.0, EffMaxPullM);
            Out.SteerFeedforwardFade = FMath::Clamp(ViolationM / FrenetDetail::LExec.InsideCbfFfFadeDenomM, 0.0, EffMaxFfFade);
            if (PastAsphaltM > Cfg.InsideCornerCbfPastAsphaltTrimStartM)
            {
                const double RawInsideThrottle = FMath::Clamp(
                    1.0 - FrenetDetail::LExec.InsideCbfThrottleSlopePerM * (PastAsphaltM - Cfg.InsideCornerCbfPastAsphaltTrimStartM),
                    FrenetDetail::LExec.InsideCbfThrottleFloor, 1.0);
                // Prevent lift-off oversteer on inner kerbs when rear tires already carry > 0.05 rad slip.
                Out.ThrottleScale = (FMath::Abs(Input.RearSlipRad) > Cfg.InsideCornerCbfRearSlipGuardRad)
                    ? FMath::Max(RawInsideThrottle, Cfg.InsideCornerCbfRearSlipThrottleFloor)
                    : RawInsideThrottle;
            }
        }
        else
        {
            // Exact CBF inward pullback combining barrier violation and outward velocity-arrest gain
            // (enforces h_dot + gamma*h >= 0 to stop extreme outward spins strictly inside the white line!).
            // WP3: Gently scale wet CBF pull gain while still on asphalt (PastAsphaltM <= 0) to eliminate
            // whip-oscillation, restoring full authority smoothly if the car actually breaches asphalt!
            const double SafeEdgeDistM = FMath::Max(0.5, Input.TrackHalfWidthM - Input.CarHalfWidthM);
            const double PastAsphaltM = FMath::Abs(Input.CurCenterLatM) - SafeEdgeDistM;
            const double BreachRescueW = SmoothStepRange(0.0, PhysConst.Quarter, PastAsphaltM);
            const double BaseWetCbfScale = (Input.WetGripScale < 0.999)
                ? FMath::Clamp(FMath::Sqrt(FMath::Max(0.0, Input.WetGripScale)), FrenetDetail::LExec.WetCbfPullScaleFloor, 1.0)
                : 1.0;
            const double WetCbfScale = FMath::Lerp(BaseWetCbfScale, 1.0, BreachRescueW);
            const double EffPullGain = FrenetDetail::LExec.CbfPullGain * WetCbfScale;
            const double EffMaxOutwardPullM = FrenetDetail::LExec.CbfMaxOutwardPullM * WetCbfScale;
            const double EffFfFadeDenomM = FrenetDetail::LExec.OutsideCbfFfFadeDenomM / WetCbfScale;
            Out.InwardAimPullM = -EdgeSign * FMath::Clamp(
                ViolationM * EffPullGain + OutwardVelMps * FrenetDetail::LExec.CbfVelGain,
                0.0, EffMaxOutwardPullM);
            Out.SteerFeedforwardFade = FMath::Clamp(
                (ViolationM + OutwardVelMps * 0.12) / EffFfFadeDenomM, 0.0, 1.0);

            // Smooth proportional throttle trim + friction-circle-safe CBF braking ONLY when genuinely
            // drifting outward past the white-line barrier (strictly neutral 1.0 / 0.0 on clean solo laps
            // and parallel straight overtakes inside asphalt!).
            const double AbsRearSlipRad = FMath::Abs(Input.RearSlipRad);
            if (PastAsphaltM > 0.0 || (ViolationM > 0.12 && OutwardVelMps > FrenetDetail::LExec.OutsideCbfOutwardVelThreshMps))
            {
                const double Threat = FMath::Max(PastAsphaltM, (ViolationM - 0.12) * FrenetDetail::LExec.OutsideCbfThreatScale);
                double RawOutsideThrottle = FMath::Clamp(1.0 - FrenetDetail::LExec.OutsideCbfThrottleSlopePerM * Threat, 0.08, 1.0);
                // Prevent high-speed (> 180 kph) lift-off oversteer snaps when touching an outside kerb with live rear slip
                // (deep spins >= 0.165 rad remain governed by UniversalYawGuardW).
                if (Input.SpeedMps > Cfg.OutsideCbfHighSpeedLiftMinMps
                    && AbsRearSlipRad > Cfg.OutsideCbfHighSpeedLiftSlipLoRad
                    && AbsRearSlipRad < Cfg.OutsideCbfHighSpeedLiftSlipHiRad)
                {
                    RawOutsideThrottle = FMath::Max(RawOutsideThrottle, Cfg.OutsideCbfHighSpeedLiftThrottleFloor);
                }
                Out.ThrottleScale = RawOutsideThrottle;
            }
            if (PastAsphaltM > PhysConst.SmallEpsilon || (ViolationM > FrenetDetail::LExec.OutsideCbfBrakeViolationThreshM && OutwardVelMps > FrenetDetail::LExec.OutsideCbfBrakeOutwardVelMps))
            {
                // Fade outside-edge CBF braking smoothly to 0 as rear slip enters oversteer (never slam brakes
                // on an already-oversteering RWD GT3, while applying full braking to understeering washouts!).
                const double RearSlipBrakeSafeW = 1.0 - SmoothStepRange(
                    Cfg.OutsideCbfBrakeSlipFadeLoRad, Cfg.OutsideCbfBrakeSlipFadeHiRad, AbsRearSlipRad);
                const double BrakeSeverity = FMath::Max(PastAsphaltM - 0.02, (ViolationM - 0.16) * FrenetDetail::LExec.OutsideCbfBrakeViolationScale);
                Out.CbfBrakeFloor = FMath::Clamp(BrakeSeverity * 0.82, 0.0, FrenetDetail::LExec.OutsideCbfBrakeFloorCap)
                    * FMath::Max(FrenetDetail::LExec.OutsideCbfFrictionCapFloor, Out.FrictionCircleBrakeCap)
                    * RearSlipBrakeSafeW;
            }
        }
    }
    else if (HKerb < 0.0)
    {
        // Gentle minimal outward pullback off the stepped inner apex kerb lip (typically 6..24 cm).
        const double KerbViolationM = -HKerb;
        Out.InwardAimPullM = -EdgeSign * FMath::Clamp(KerbViolationM * 1.85 + OutwardVelMps * FrenetDetail::LExec.KerbCbfVelGainS, 0.0, 0.52);
        Out.SteerFeedforwardFade = FMath::Clamp(KerbViolationM / FrenetDetail::LExec.KerbCbfFfFadeDenomM, 0.0, FrenetDetail::LExec.KerbCbfFfFadeMax);
        Out.bKerbLipCbfTriggered = true;
    }

    return Out;
}

// =============================================================================
// FTourAIFrenetLattice — Unified 9-Candidate C^2 Quintic Frenet Lattice Planner
// =============================================================================

double FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(
    double EgoSpeedMps,
    double ApexSpeedMps,
    double EgoBrakeDecelMps2,
    double LeadBrakeDecelMps2,
    double ClosingSpeedMps,
    double AeroDraft,
    double BrakeAggression,
    double TireGripAdvantage)
{
    using namespace FrenetLatticeCal;
    const double V = FMath::Max(0.0, EgoSpeedMps);
    const double VApex = FMath::Clamp(ApexSpeedMps, 0.0, V);
    const double SafeLeadDecel = FMath::Max(FrenetDetail::LExec.SpeedFloorMps, LeadBrakeDecelMps2);
    const double AggGain = 0.055 * FMath::Clamp(BrakeAggression - 0.50, 0.0, FrenetDetail::LExec.MarginTightM);
    const double GripGain = FrenetDetail::LExec.MarginSafetyM * FMath::Clamp(TireGripAdvantage, 0.0, 0.12);
    const double SafeEgoDecel = FMath::Max(FrenetDetail::LExec.SpeedFloorMps, EgoBrakeDecelMps2 * (1.0 + AggGain + GripGain));

    const double PullOutTermM = V * Cfg.AdaptiveAttackPullOutTimeS;
    const double BrakeDiffTermM = 0.5 * FMath::Max(0.0, V * V - VApex * VApex)
        * FMath::Max(0.0, (1.0 / SafeLeadDecel) - (1.0 / SafeEgoDecel));
    const double EffectiveClosingMps = FMath::Max(0.0,
        ClosingSpeedMps + FMath::Clamp(AeroDraft, 0.0, 1.0) * Cfg.SlipstreamFreeSpeedMaxGainMps);
    const double ApproachClosureM = EffectiveClosingMps * Cfg.AdaptiveAttackApproachTimeS;

    return FMath::Clamp(PullOutTermM + BrakeDiffTermM + ApproachClosureM,
        Cfg.AdaptiveAttackRangeMinM, Cfg.AdaptiveAttackRangeMaxM);
}

FLatticeEvalOutput FTourAIFrenetLattice::EvaluateLattice(
    const FLatticeEvalInput& Input,
    FLatticeMemory& LatticeMem)
{
    using namespace FrenetLatticeCal;

    FLatticeEvalOutput Out;
    Out.TargetTrackLatM = Input.PlannedLineLatM;
    Out.NextTickLatM = Input.PlannedLineLatM;
    Out.BlendRateMps = PhysConst.DefaultBlendRateMps;

    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    const double SafeHalfW = (Input.RawHalfWidthM > 1.0 && Input.SafeHalfWidthM <= 0.0)
        ? FTourAILateralSafety::ComputeCornerSafeCorridorM(Input.RawHalfWidthM, Ego.HalfWidthM, Ego.SpeedMps, FMath::Abs(Input.UpcomingSignedCurvInvM), false)
        : Input.SafeHalfWidthM;
    const double TrackLenM = Input.TrackLengthM;
    const double SafeSpeedMps = FMath::Max(PhysConst.MinSafeSpeedMps, Ego.SpeedMps);
    const double AbsUpcomingK = FMath::Abs(Input.UpcomingSignedCurvInvM);

    // Tick deadlock yield cooldown, wet-line side-hold cooldown & non-emergency winner dwell timers.
    LatticeMem.DeadlockYieldTimerS = FMath::Max(0.0, LatticeMem.DeadlockYieldTimerS - SafeDt);
    LatticeMem.WetLineSideHoldTimerS = FMath::Max(0.0, LatticeMem.WetLineSideHoldTimerS - SafeDt);
    LatticeMem.LastWinnerDwellS = FMath::Min(10.0, LatticeMem.LastWinnerDwellS + SafeDt);

    // Initialize all 9 candidate slots cleanly (strictly zero-heap stack POD).
    for (int32 I = 0; I < MaxLatticeCandidates; ++I)
    {
        Out.Candidates[I] = {};
        Out.Candidates[I].Id = ELatticeCandidateId(I);
    }

    if (!Input.SpatialField || !Input.Horizon)
    {
        Out.Candidates[0].bValid = true;
        Out.Candidates[0].TargetTrackLatM = Input.PlannedLineLatM;
        Out.Candidates[0].TotalCost = 0.0;
        Out.WinnerIndex = 0;
        Out.WinnerId = ELatticeCandidateId::NominalRacingLine;
        return Out;
    }

    const FSpatialField& Field = *Input.SpatialField;
    const FTacticalHorizonPlan& Horizon = *Input.Horizon;
    const FHorizonCornerRef* C0 = (Horizon.NumCorners > 0 && Horizon.Corners[0].bValid)
        ? &Horizon.Corners[0] : nullptr;

    // -------------------------------------------------------------------------
    // 1. WP1: Per-Car Launch Travel Distance Safety Corridor & Lap 1 Zipper Geometry
    //    Uses each car's individual travel distance from its own grid slot (LaunchTravelM)
    //    instead of absolute S/F station so P4-P8 get identical straight-line launch
    //    protection (0-105 m strict lane hold, 105-240 m predictive-gated gentle merge).
    // -------------------------------------------------------------------------
    const double LaunchHoldEndM = FrenetDetail::LExec.LaunchHoldEndM;
    const double LaunchBlendEndM = Cfg.LaunchBlendTravelEndM;
    const double LaunchMaxTimeS = FrenetDetail::LExec.LaunchMaxTimeS;
    const double LaunchHardMaxTimeS = Cfg.LaunchHardMaxTimeS;
    const double SignedCurProgressM = (Input.LapCount == 0 && Input.TotalProgressM <= 0.5 && TrackLenM > FrenetDetail::LExec.DistApproachM && Ego.StationM > TrackLenM * 0.5)
        ? (Ego.StationM - TrackLenM)
        : Input.TotalProgressM;
    if (Input.LapCount == 0 && !LatticeMem.bLaunchOriginSet
        && Input.RaceElapsedS >= 0.0 && Input.RaceElapsedS <= FrenetDetail::LExec.MarginDoorM
        && Ego.SpeedMps < FrenetDetail::LExec.HorizonMinSpeedMps)
    {
        LatticeMem.bLaunchOriginSet = true;
        LatticeMem.LaunchOriginProgressM = SignedCurProgressM;
    }
    const double LaunchTravelM = LatticeMem.bLaunchOriginSet
        ? FMath::Max(0.0, SignedCurProgressM - LatticeMem.LaunchOriginProgressM)
        : FMath::Max(0.0, Input.TotalProgressM);
    const bool bLaunchCornerTurnIn = Input.bHasTrackSamples
        && (Input.NearCurvAbs >= PhysConst.CurvCornerInvM
            || (LaunchTravelM >= LaunchHoldEndM
                && (Input.MidCurvAbs >= PhysConst.CurvMidCornerInvM
                    || (C0 && C0->bValid && (C0->DistToEntryM <= FrenetDetail::LExec.LaunchCornerReleaseEntryM
                        || (C0->DistToBrakeM <= FrenetDetail::LExec.LaunchCornerReleaseBrakeM && Ego.AccelMps2 < PhysConst.HardBrakeAccelMps2)))))
            || (C0 && C0->bValid && C0->DistToEntryM < FrenetDetail::LExec.DistLongM));
    const bool bInLaunchCorridor = (Input.LapCount == 0)
        && (Input.RaceElapsedS >= 0.0) && (Input.RaceElapsedS < LaunchHardMaxTimeS)
        && (LaunchTravelM < LaunchBlendEndM)
        && !bLaunchCornerTurnIn
        && (FMath::Abs(Input.GridLateralOffsetM) > PhysConst.Quarter);
    const FTacticalCircuitGraph* ActiveTopo = (Input.TrackPreview && Input.TrackPreview->HasTopology())
        ? Input.TrackPreview->Topology : nullptr;
    const double Lap1FunnelEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, FrenetDetail::LExec.DistApproachM, 560.0);
    const double Lap1HairpinExitEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, FrenetDetail::LExec.DistApproachM, Cfg.Lap1HairpinExitMaxProgressM);
    const bool bLap1ZipperFunnel = (Input.LapCount == 0)
        && (Input.TotalProgressM < Lap1FunnelEndM)
        && (FMath::Abs(Input.GridLateralOffsetM) > PhysConst.Quarter)
        && ((Ego.StationM < Lap1FunnelEndM) || (Ego.StationM > TrackLenM * FrenetDetail::LExec.StartGridLateTrackFrac));

    const TourWetness::FTrackWetnessFieldView* WetField =
        (Input.TrackPreview && Input.TrackPreview->WetnessField.IsWetActive())
        ? &Input.TrackPreview->WetnessField : nullptr;
    const bool bWetFieldActive = (WetField != nullptr);

    // Free-air exact fast path: preserves 0.000 s/lap clean solo pace & deterministic zero-offset invariance!
    // Wave 2B: Gated strictly to !bWetFieldActive so wet/drying tracks evaluate emergent wet-line & dry-line!
    if (!bWetFieldActive && !bInLaunchCorridor && Field.NumNeighbors == 0
        && Input.PrevHoldTimerS <= 0.0 && Input.PrevDefendHoldTimerS <= 0.0)
    {
        FLatticeCandidate& C0Cand = Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
        C0Cand.Maneuver = EManeuverType::Clear;
        C0Cand.LaneSlot = ELaneSlot::None;
        C0Cand.TargetTrackLatM = Input.PlannedLineLatM;
        C0Cand.BlendRateMps = PhysConst.DefaultBlendRateMps;
        C0Cand.bUseCenterlineLat = false;
        C0Cand.bValid = true;
        C0Cand.TotalCost = 0.0;
        C0Cand.Poly = FQuinticLateralPoly::Solve(Ego.LateralM, 0.0, 0.0, Input.PlannedLineLatM, 0.0, FrenetDetail::LExec.PolyDefaultLenM);

        LatticeMem.LastWinner = ELatticeCandidateId::NominalRacingLine;
        LatticeMem.LastLatCurvInvM = 0.0;
        LatticeMem.LastWinnerDwellS = 1.0;
        LatticeMem.SideBySideDurationS = 0.0;
        LatticeMem.SideBySideRivalIndex = INDEX_NONE;
        LatticeMem.FilteredSideRivalId = INDEX_NONE;
        LatticeMem.bWetLineLatched = false;
        LatticeMem.WetLineSideHoldTimerS = 0.0;
        LatticeMem.WetLineCommittedSideSign = 0;
        LatticeMem.ProactiveVLineExitLatchS = 0.0;
        LatticeMem.ProactiveVLineCornerId = INDEX_NONE;
        LatticeMem.ProactiveVLineInsideSign = 0;
        LatticeMem.ProactiveVLineSetupOffM = 0.0;

        Out.WinnerIndex = 0;
        Out.WinnerId = ELatticeCandidateId::NominalRacingLine;
        Out.Maneuver = EManeuverType::Clear;
        Out.TargetTrackLatM = Input.PlannedLineLatM;
        Out.WinningPoly = C0Cand.Poly;
        Out.NextTickLatM = Input.PlannedLineLatM;
        Out.NextTickSlope = 0.0;
        Out.NextTickCurvInvM = 0.0;
        Out.bHasQuinticPoly = false;
        Out.BlendRateMps = PhysConst.DefaultBlendRateMps;
        Out.bUseCenterlineLat = false;
        Out.bActive = false;
        return Out;
    }

    // Resolve operational neighbor pointers.
    const FNeighborPrediction* SidePred = (Field.ClosestSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestSideIdx] : nullptr;
    const FNeighborPrediction* LeftSidePred = (Field.ClosestLeftSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestLeftSideIdx] : nullptr;
    const FNeighborPrediction* RightSidePred = (Field.ClosestRightSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestRightSideIdx] : nullptr;
    const FNeighborPrediction* AheadPred = (Field.ClosestAheadIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestAheadIdx] : nullptr;
    const FNeighborPrediction* BehindPred = (Field.ClosestBehindIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestBehindIdx] : nullptr;

    const FCarKinematicInput* ClosestSide = SidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, SidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestLeftSide = LeftSidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, LeftSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestRightSide = RightSidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, RightSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestAhead = AheadPred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, AheadPred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestBehind = BehindPred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, BehindPred->CarIndex) : nullptr;

    const double BestAheadGapM = AheadPred ? AheadPred->InitialBumperGapM : PhysConst.HugeCost;
    const double BestAheadDs = AheadPred ? AheadPred->InitialDsM : PhysConst.HugeCost;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : PhysConst.HugeCost;
    const double ComputedAeroDraft = Field.Wake.DraftFactor;

    // Wave 2B: Physical rooster-tail water spray factor S_spray from existing ComputeWakeFactor (0 when dry).
    double LeadSprayFactor = 0.0;
    if (bWetFieldActive && ClosestAhead && ComputedAeroDraft > 1.e-4)
    {
        const double LeadWet = WetField->QuerySurfaceWetnessAndGrip(
            ClosestAhead->StationM, ClosestAhead->LateralM, Input.RawHalfWidthM).WetnessFrac;
        LeadSprayFactor = FTourAISpatialField::ComputeSprayFactor(
            ComputedAeroDraft, LeadWet, ClosestAhead->SpeedMps);
    }

    // Mounted compound wet grip & hydroplaning parameters from FAIVehicleCapabilityView (0 heap alloc).
    const bool bHasCapWet = (Input.TrackPreview && Input.TrackPreview->VehicleCapability.bValid);
    const TourWetPhysics::FTireWetDrainSpec WetDrainSpec = bHasCapWet
        ? Input.TrackPreview->VehicleCapability.WetDrainSpec
        : TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
    const double WetDryMu = bHasCapWet ? Input.TrackPreview->VehicleCapability.DryMuBaseline : 1.58;
    const double WetWetMu = bHasCapWet ? Input.TrackPreview->VehicleCapability.WetMuBaseline : 0.78;
    const double WetHalfTrackM = bHasCapWet ? Input.TrackPreview->VehicleCapability.HalfTrackM : 0.85;
    const double WetNomLoadN = bHasCapWet ? Input.TrackPreview->VehicleCapability.NominalWheelLoadN : 3200.0;
    const double WetTireWidthM = bHasCapWet ? (2.0 * FMath::Max(0.10, Input.TrackPreview->VehicleCapability.TireTreadHalfM)) : 0.32;
    const bool bWetPlanBaked = bHasCapWet ? Input.TrackPreview->VehicleCapability.bPlanBakedWet : false;

    // Tick RC-4c proactive V-Line exit-straightening latch; clear cleanly once corner exits or side-by-side starts.
    LatticeMem.ProactiveVLineExitLatchS = FMath::Max(0.0, LatticeMem.ProactiveVLineExitLatchS - SafeDt);
    if (ClosestSide || Horizon.bHighSpeedSweeperAhead || !C0 || !C0->bValid
        || C0->CornerId != LatticeMem.ProactiveVLineCornerId || C0->DistToExitM <= 0.0)
    {
        LatticeMem.ProactiveVLineExitLatchS = 0.0;
        LatticeMem.ProactiveVLineCornerId = INDEX_NONE;
        LatticeMem.ProactiveVLineInsideSign = 0;
        LatticeMem.ProactiveVLineSetupOffM = 0.0;
    }

    // Track continuous side-by-side duration to cleanly resolve prolonged deadlocks (e.g. 24.8 s Spa stalls!).
    if (ClosestSide)
    {
        if (LatticeMem.SideBySideRivalIndex == ClosestSide->CarIndex)
            LatticeMem.SideBySideDurationS += SafeDt;
        else
        {
            LatticeMem.SideBySideRivalIndex = ClosestSide->CarIndex;
            LatticeMem.SideBySideDurationS = SafeDt;
        }
    }
    else
    {
        LatticeMem.SideBySideDurationS = 0.0;
        LatticeMem.SideBySideRivalIndex = INDEX_NONE;
    }

    // -------------------------------------------------------------------------
    // 2. Pre-sample 8 Horizon Road Nodes ONCE per tick (O(8) binary searches, 0 heap)
    // -------------------------------------------------------------------------
    TStaticArray<FrenetDetail::FHorizonRoadNode, LatticeHorizonNodes> RoadNodes;
    const double EstAccel = FMath::Clamp(Ego.bHasFilteredAccel ? Ego.FilteredAccelMps2 : Ego.AccelMps2, -14.0, FrenetDetail::LExec.HorizonMaxEstAccelMps2);
    for (int32 K = 0; K < LatticeHorizonNodes; ++K)
    {
        FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
        RN.TimeS = HorizonTimesS[K];
        const double VPred = FMath::Clamp(Ego.SpeedMps + EstAccel * FMath::Min(RN.TimeS, 1.0) * FrenetDetail::LExec.HorizonEstAccelBlend, PhysConst.MinCornerSpeedMps, 115.0);
        RN.DsM = FMath::Max(1.0, 0.5 * (Ego.SpeedMps + VPred) * RN.TimeS);
        RN.StationM = WrapStationPositiveM(Ego.StationM + RN.DsM, TrackLenM);
        RN.PredStepIdx = FMath::Clamp(FMath::RoundToInt(RN.TimeS / PredStepDtS) - 1, 0, PredHorizonSteps - 1);
        if (Input.TrackPreview && Input.TrackPreview->HasSamples())
        {
            FTourAISpatialField::SampleTrackPreview(
                *Input.TrackPreview, RN.StationM,
                RN.RefSpeedMps, RN.SignedCurvInvM, RN.PlanLatM, RN.HalfWidthM, RN.PlanAccelMps2);
        }
        else
        {
            RN.RefSpeedMps = FMath::Max(FrenetDetail::LExec.SpeedMinFallbackMps, Ego.SpeedMps);
            RN.SignedCurvInvM = Input.UpcomingSignedCurvInvM;
            RN.PlanLatM = Input.PlannedLineLatM;
            RN.HalfWidthM = Input.RawHalfWidthM;
            RN.PlanAccelMps2 = 0.0;
        }
    }

    // Current C^2 Frenet state (n0, n'0, n''0).
    const double N0 = Ego.LateralM;
    const double NPrime0 = FMath::Clamp(Ego.LateralVelMps / FMath::Max(FrenetDetail::LExec.HorizonSlopeMinSpeedMps, Ego.SpeedMps), -FrenetDetail::LExec.HorizonSlopeClamp, FrenetDetail::LExec.HorizonSlopeClamp);
    const double NDoublePrime0 = FMath::Clamp(LatticeMem.LastLatCurvInvM, -FrenetDetail::LExec.HorizonCurvClamp, FrenetDetail::LExec.HorizonCurvClamp);
    const double BaseTransLenM = FMath::Clamp(SafeSpeedMps * FrenetDetail::LExec.BaseTransTimeS, FrenetDetail::LExec.BaseTransMinM, FrenetDetail::LExec.BaseTransMaxM);
    const double PassTransLenM = FMath::Clamp(SafeSpeedMps * FrenetDetail::LExec.PassTransTimeS, FrenetDetail::LExec.PassTransMinM, FrenetDetail::LExec.PassTransMaxM);

    // Determine upcoming corner inside sign (+1 right, -1 left).
    int32 InsideSign = (Horizon.InsideSign != 0)
        ? Horizon.InsideSign
        : ((AbsUpcomingK > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0);
    if (InsideSign == 0 && Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        for (double LookM : { 120.0, 200.0, 280.0, 360.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = PhysConst.DefaultTrackHalfWidthM, RAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Ego.StationM + LookM, RV, RK, RLat, RHw, RAcc);
            if (FMath::Abs(RK) > PhysConst.CurvStraightInvM)
            {
                InsideSign = (RK > 0.0) ? +1 : -1;
                break;
            }
        }
    }
    const int32 OutsideSign = (InsideSign != 0) ? -InsideSign : -1;

    // -------------------------------------------------------------------------
    // 3. Populate All 9 Canonical Frenet Lattice Candidates (C0..C8)
    // -------------------------------------------------------------------------
    const bool bLap1HairpinSurvival = (Horizon.RacePhase == ERacePhase::Lap1Survival)
        && (Horizon.bTightHairpinAhead || bLap1ZipperFunnel);

    // --- C8: HoldCurrentCorridor (FIA hard-braking / fallback anchor — ONLY active when needed,
    //     never competing against C0 NominalRacingLine during normal cornering/drafting!) ---
    {
        FLatticeCandidate& C8 = Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)];
        C8.Maneuver = EManeuverType::Clear;
        C8.LaneSlot = ELaneSlot::None;
        C8.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
        C8.BlendRateMps = 0.6;
        C8.bUseCenterlineLat = true;
        C8.bValid = false; // Enabled strictly as fallback if C0 is FIA-masked or no other candidate survives
        C8.CostIntent = FrenetDetail::LExec.HoldFallbackCostIntent;
        C8.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C8.TargetTrackLatM, 0.0, BaseTransLenM);
    }

    // --- C0: NominalRacingLine (DNA V/Base/U optimal line, tow-tuck, or safe rejoin) ---
    double ActiveTowStayW = 0.0;
    {
        FLatticeCandidate& C0Cand = Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
        double TargetLat = Input.PlannedLineLatM;
        EManeuverType Man = EManeuverType::Clear;
        double Blend = PhysConst.DefaultBlendRateMps;
        bool bUseCL = false;
        int32 OppIdx = INDEX_NONE;

        const bool bJustPassedBehind = ClosestBehind
            && (BestBehindGapM < Cfg.SafeRejoinRearGapM)
            && (Input.PrevHoldTimerS > 0.0)
            && (Input.PrevChosenPassSign != 0)
            && (Input.PrevTargetCarIndex == ClosestBehind->CarIndex);
        double C0TowStayBonus = 0.0;
        if (bJustPassedBehind)
        {
            const double RejoinClearM = Ego.HalfWidthM + ClosestBehind->HalfWidthM + Input.SideBySideClearanceM;
            const double DnBehind = FMath::Abs(ClosestBehind->LateralM - Ego.LateralM);
            if (FMath::Abs(Input.PrevLastDesiredOffsetM) > FrenetDetail::LExec.MarginDoorM && DnBehind < RejoinClearM + 0.8)
            {
                Man = EManeuverType::SafeRejoin;
                TargetLat = FMath::Clamp(Input.PlannedLineLatM + Input.PrevLastDesiredOffsetM, -SafeHalfW, SafeHalfW);
                Blend = 1.2;
                OppIdx = ClosestBehind->CarIndex;
            }
        }
        else if (ClosestAhead && AheadPred && !bInLaunchCorridor)
        {
            // Real slingshot straight-line tow-stay tactical term J_tactical(C0) (Item 351 AI 4.2 Wave 2):
            // Hold wake core tightly down to 5.2 m on long straights, then smoothly ramp C0TowStayBonus to 0.0
            // over 15 m once entering DistToBrakeM <= PullOutDistBeforeBrakeM + 35 m OR (gap <= 5.5 m && Closing >= 1.2 m/s)
            // so C1/C2 slingshots cleanly out of the wake right into the braking zone!
            const double DistToBrakeC0 = C0 ? C0->DistToBrakeM : 140.0;
            const double PullOutDistM = Horizon.PullOutDistBeforeBrakeM;
            const double ClosingC0Mps = Ego.SpeedMps - ClosestAhead->SpeedMps;
            const bool bCommittedToAhead = (Input.PrevAttackCommitTimerS > 0.0)
                && (Input.PrevCommittedTargetId == ClosestAhead->CarIndex)
                && (Input.PrevCommittedPassSign != 0);
            const double PullOutRampEndM = PullOutDistM + Cfg.TowStayWindowLeadM;
            const double PullOutRampStartM = PullOutRampEndM - Cfg.TowStayWindowRampM;
            const double StraightBeforePullOutW = Input.bHasTrackSamples
                ? (SmoothStepRange(PullOutRampStartM, PullOutRampEndM, DistToBrakeC0)
                    * (1.0 - SmoothStepRange(0.0020, 0.0040, Input.NearCurvAbs)))
                : 0.0;
            const double GapTowStayW = SmoothStepRange(Cfg.TowStayMinGapM - 1.0, Cfg.TowStayMinGapM + Cfg.TowStayGapRampM, BestAheadGapM);
            const double CloseRangeW = 1.0 - SmoothStepRange(Cfg.TowStayFastCloseGapM, Cfg.TowStayFastCloseGapM + Cfg.TowStayGapRampM, BestAheadGapM);
            const double FastCloseW = SmoothStepRange(Cfg.TowStayFastCloseMps - Cfg.TowStayFastCloseFadeMps, Cfg.TowStayFastCloseMps, ClosingC0Mps);
            const double NotSlingshotReleaseW = 1.0 - CloseRangeW * FastCloseW;
            const double NotHugeClosingW = 1.0 - SmoothStepRange(Cfg.TowStayHugeClosingStartMps, Cfg.TowStayHugeClosingEndMps, ClosingC0Mps);
            const double PotentialTowDraft = FTourAISpatialField::ComputeWakeFactor(
                BestAheadGapM, 0.0, Ego.SpeedMps, ClosestAhead->HalfWidthM);
            const bool bCleanAirPreEntryTowExempt = Horizon.bDirtyAirEscapeActive
                && (!Input.bHasTrackSamples
                    || (C0 && C0->DistToEntryM >= Cfg.CleanAirPreEntryMinDistM
                        && C0->DistToEntryM <= Cfg.CleanAirPreEntryMaxDistM
                        && Input.NearCurvAbs < Cfg.CleanAirPreEntryMaxCurvInvM));
            const double SprayTowAtten = (LeadSprayFactor > 1.e-4)
                ? (1.0 - WetGripCal::SprayTowStayAtten * LeadSprayFactor) : 1.0;
            const double TowStayW = (bCommittedToAhead || bCleanAirPreEntryTowExempt)
                ? 0.0
                : (StraightBeforePullOutW * GapTowStayW * NotSlingshotReleaseW * NotHugeClosingW * SprayTowAtten);
            ActiveTowStayW = TowStayW;
            C0TowStayBonus = -Cfg.TowStayBonusWeight * PotentialTowDraft * TowStayW;

            if (TowStayW > FrenetDetail::LExec.TowStayMinActiveW && PotentialTowDraft >= FrenetDetail::LExec.TowStayMinDraft
                && AheadPred->FilteredAccelMps2 > PhysConst.HardBrakeAccelMps2 && Input.NearCurvAbs < FrenetDetail::LExec.CurvLowBandInvM)
            {
                Man = EManeuverType::Drafting;
                TargetLat = FMath::Clamp(ClosestAhead->LateralM, -SafeHalfW, SafeHalfW);
                Blend = 2.4;
                OppIdx = ClosestAhead->CarIndex;
            }
            else if (BestAheadGapM < FrenetDetail::LExec.CbfNeighborScanRangeM)
            {
                Man = EManeuverType::Drafting;
                OppIdx = ClosestAhead->CarIndex;
            }
        }

        C0Cand.Maneuver = Man;
        C0Cand.LaneSlot = ELaneSlot::None;
        C0Cand.TargetTrackLatM = TargetLat;
        C0Cand.BlendRateMps = Blend;
        C0Cand.PrimaryOpponentIndex = OppIdx;
        C0Cand.bUseCenterlineLat = bUseCL;
        C0Cand.bValid = true;
        C0Cand.CostIntent = C0TowStayBonus;
        C0Cand.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, TargetLat, 0.0, BaseTransLenM);
    }

    // --- C3 (Left) & C4 (Right): Standing-Start Launch / Lap 1 Two-Lane Zipper OR 2-Wide / 3-Wide Parallel ---
    // WP1: Interrupt launch zipper ONLY when a side rival genuinely encroaches closer than clean grid-column
    // spacing (< CombW + 0.95 m, plus velocity lead when actively closing > 0.35 m/s) so staggered grid
    // columns stay smoothly inside bActiveLaunchZipper instead of bouncing off white lines in C3/C4!
    const double LaunchEncroachClosingMps = (ClosestSide && SidePred)
        ? FMath::Max(0.0, (ClosestSide->LateralM < Ego.LateralM)
            ? (SidePred->LateralVelMps - Ego.LateralVelMps)
            : (Ego.LateralVelMps - SidePred->LateralVelMps))
        : 0.0;
    const double LaunchEncroachLeadM = (LaunchEncroachClosingMps > Cfg.SideBySideConvergenceMinClosingMps)
        ? FMath::Clamp(
            FrenetDetail::LExec.LaunchEncroachVelLeadS * LaunchEncroachClosingMps,
            0.0, FrenetDetail::LExec.LaunchEncroachVelLeadMaxM)
        : 0.0;
    const bool bLaunchLateralEncroach = ClosestSide
        && (FMath::Abs(ClosestSide->LateralM - Ego.LateralM)
            < (Ego.HalfWidthM + ClosestSide->HalfWidthM + FrenetDetail::LExec.LaunchEncroachDoorMarginM + LaunchEncroachLeadM));
    const bool bActiveLaunchZipper = bInLaunchCorridor && !bLaunchLateralEncroach;

    if (bActiveLaunchZipper)
    {
        // WP1: 0-105 m (or t < 4.2 s) strict grid-column hold; 105-240 m predictive closing-velocity-gated gentle merge!
        const double BlendAlpha = (Input.RaceElapsedS < LaunchMaxTimeS || LaunchTravelM <= LaunchHoldEndM)
            ? 0.0
            : SmoothStepRange(LaunchHoldEndM, LaunchBlendEndM, LaunchTravelM);
        double DesiredLat = FMath::Lerp(Input.GridLateralOffsetM, Input.PlannedLineLatM, BlendAlpha);
        bool bLaunchShiftedByNeighbor = false;

        // Protect adjacent staggered grid overlaps AND fast-closing rear adjacent-column cars over T_merge = 1.6 s!
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            const double CombHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
            const bool bStaticOverlap = (FMath::Abs(Nb.InitialDsM) <= CombHalfLen + FrenetDetail::LExec.LaunchOverlapLongPadM);
            const double PredPadM = CombHalfLen + FrenetDetail::LExec.LaunchMergePredLongPadM;
            const double DsEndM = Nb.InitialDsM + (Nb.SpeedMps - Ego.SpeedMps) * FrenetDetail::LExec.LaunchMergePredHorizonS;
            const double MinDsM = FMath::Min(Nb.InitialDsM, DsEndM);
            const double MaxDsM = FMath::Max(Nb.InitialDsM, DsEndM);
            const bool bPredMergeOverlap = (MinDsM <= PredPadM && MaxDsM >= -PredPadM);
            if (!bStaticOverlap && !bPredMergeOverlap) continue;

            const double OtherLat = Ego.LateralM + Nb.InitialDnM;
            const double SafeLaunchSpacingM = Ego.HalfWidthM + Nb.HalfWidthM + FrenetDetail::LExec.LaunchSafeDoorSpacingM;
            // Freeze any inward merge toward an adjacent rival that currently overlaps or will overlap within 1.6 s.
            if ((DesiredLat - Ego.LateralM) * (OtherLat - Ego.LateralM) > 0.0)
            {
                const double HoldColLatM = (FMath::Abs(Ego.LateralM - Input.GridLateralOffsetM) <= FrenetDetail::LExec.MarginBufferM)
                    ? Input.GridLateralOffsetM : Ego.LateralM;
                DesiredLat = (OtherLat < Ego.LateralM)
                    ? FMath::Max(DesiredLat, HoldColLatM)
                    : FMath::Min(DesiredLat, HoldColLatM);
                bLaunchShiftedByNeighbor = true;
            }
            if (OtherLat < Ego.LateralM)
            {
                const double Pushed = FMath::Max(DesiredLat, OtherLat + SafeLaunchSpacingM);
                if (Pushed > DesiredLat + 1.e-4) bLaunchShiftedByNeighbor = true;
                DesiredLat = Pushed;
            }
            else if (OtherLat > Ego.LateralM)
            {
                const double Pushed = FMath::Min(DesiredLat, OtherLat - SafeLaunchSpacingM);
                if (Pushed < DesiredLat - 1.e-4) bLaunchShiftedByNeighbor = true;
                DesiredLat = Pushed;
            }
        }
        // Pause diagonal merge toward a close braking car ahead on launch straight.
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= FrenetDetail::LExec.DistMediumM) continue;
            const bool bLeadBrk = (Nb.FilteredAccelMps2 < -0.6);
            if (bLeadBrk && ((DesiredLat - Ego.LateralM) * Nb.InitialDnM > 0.0))
            {
                DesiredLat = Ego.LateralM;
                bLaunchShiftedByNeighbor = true;
            }
        }

        const double LaunchLatBound = bLaunchShiftedByNeighbor
            ? SafeHalfW : FMath::Max(SafeHalfW, FMath::Abs(Input.PlannedLineLatM));
        DesiredLat = FMath::Clamp(DesiredLat, -LaunchLatBound, LaunchLatBound);

        const ELatticeCandidateId ZipId = (Input.GridLateralOffsetM < 0.0)
            ? ELatticeCandidateId::LeftZipperOrTwoWide
            : ELatticeCandidateId::RightZipperOrTwoWide;
        FLatticeCandidate& CZip = Out.Candidates[int32(ZipId)];
        CZip.Maneuver = EManeuverType::Clear;
        CZip.LaneSlot = (Input.GridLateralOffsetM < 0.0) ? ELaneSlot::Inside : ELaneSlot::Outside;
        CZip.TargetTrackLatM = DesiredLat;
        CZip.BlendRateMps = FrenetDetail::LExec.LaunchZipperBlendRateMps;
        CZip.bUseCenterlineLat = true;
        CZip.bValid = true;
        CZip.CostIntent = -FrenetDetail::LExec.UtilityStrongBias; // Strong standing-start grid column discipline
        const double ZipTransLenM = FMath::Clamp(SafeSpeedMps * FrenetDetail::LExec.PassTransTimeS, FrenetDetail::LExec.PassTransMinM, 65.0);
        CZip.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, DesiredLat, 0.0, ZipTransLenM);

        // Mask non-zipper racecraft moves during initial standing-start launch hold so grid stays crisp.
        Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)].bMasked = true;
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bMasked = true;
        Out.bInLaunchZipper = true;
    }
    else if (ClosestSide)
    {
        // Active side-by-side (2-wide / 3-wide): build explicit parallel left/right corridors (C3/C4).
        const double AbsUpcomingKSide = Input.MidCurvAbs;
        const double CornerExtraClearM = (AbsUpcomingKSide > FrenetDetail::LExec.CurvHighBandInvM) ? Cfg.SideBySideHairpinExtraClearM
            : ((AbsUpcomingKSide > FrenetDetail::LExec.CurvMidBandInvM) ? Cfg.SideBySideCornerExtraClearM : 0.0);
        const double PhaseExtraClearM = FMath::Max(Horizon.SideBySideExtraClearanceM, bLap1ZipperFunnel ? FrenetDetail::LExec.Lap1ZipperExtraClearM : 0.0);
        const double HumanSideCushionM = ClosestSide->bIsHuman ? Cfg.HumanDoorSafetyCushionM : 0.0;
        const double DoorBufferM = FMath::Max(0.82, Input.SideBySideClearanceM * 0.92) + CornerExtraClearM + PhaseExtraClearM + HumanSideCushionM;
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + DoorBufferM;
        const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);

        ELaneSlot AssignedSlot = FrenetDetail::ClassifySlot(
            Ego.LateralM, ClosestSide->LateralM, InsideSign,
            ClosestLeftSide != nullptr, ClosestRightSide != nullptr);

        double ParallelLat = Input.PlannedLineLatM;
        double ActiveLatStopPadM = 0.0;
        bool b3WideLift = false;
        if (ClosestLeftSide && ClosestRightSide)
        {
            AssignedSlot = ELaneSlot::Middle;
            const double LeftEdge = ClosestLeftSide->LateralM + Ego.HalfWidthM + ClosestLeftSide->HalfWidthM;
            const double RightEdge = ClosestRightSide->LateralM - Ego.HalfWidthM - ClosestRightSide->HalfWidthM;
            ParallelLat = FMath::Clamp(0.5 * (LeftEdge + RightEdge), -SafeHalfW, SafeHalfW);
            const double CorridorRoomM = RightEdge - LeftEdge;
            const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
            const double MinRoadW = C0 ? C0->MinRoadWidthM : (SafeHalfW * 2.0 + FrenetDetail::LExec.ThreeWideMinRoadWidthPadM);
            const bool bNarrowOrBrake = (DistToBrake < 140.0)
                || (MinRoadW < FrenetDetail::LExec.ThreeWideCarCount * (2.0 * Ego.HalfWidthM) + FrenetDetail::LExec.ThreeWideExtraWidthPadM)
                || (AbsUpcomingKSide >= PhysConst.CurvGentleInvM)
                || Horizon.bTightHairpinAhead
                || bLap1HairpinSurvival;
            if (CorridorRoomM < FrenetDetail::LExec.ThreeWideMinCorridorRoomM || bNarrowOrBrake)
            {
                b3WideLift = true;
            }
        }
        else
        {
            const bool bOtherOnLeft = (ClosestSide->LateralM < Ego.LateralM)
                || (FMath::IsNearlyEqual(ClosestSide->LateralM, Ego.LateralM, PhysConst.SmallEpsilon) && Ego.CarIndex > ClosestSide->CarIndex);
            // WP4: Light tau=0.12 s low-pass filtering on ClosestSide->LateralM prevents 2-wide spring
            // resonance while clamping toward the closer/safer side so encroaching rivals are never lagged!
            if (LatticeMem.FilteredSideRivalId != ClosestSide->CarIndex)
            {
                LatticeMem.FilteredSideRivalId = ClosestSide->CarIndex;
                LatticeMem.FilteredSideRivalLatM = ClosestSide->LateralM;
            }
            else
            {
                const double SideFilterAlpha = SafeDt / (FrenetDetail::LExec.SideRivalLatFilterTauS + SafeDt);
                LatticeMem.FilteredSideRivalLatM = FMath::Lerp(
                    LatticeMem.FilteredSideRivalLatM, ClosestSide->LateralM, SideFilterAlpha);
            }
            const double EffSideRivalLatM = bOtherOnLeft
                ? FMath::Max(LatticeMem.FilteredSideRivalLatM, ClosestSide->LateralM)
                : FMath::Min(LatticeMem.FilteredSideRivalLatM, ClosestSide->LateralM);
            // Physical lateral closing-velocity stopping-distance door buffer (Item 329 Wave 4C + Item 350 AI 4.2 Wave 1):
            // WP1: SideBySideConvergenceMinProgressM lowered from 260 m -> 15 m so closing-velocity
            // door padding is active from lights-out! Strictly 0.000 m when running parallel!
            const bool bOverlapSideNow = (Field.ClosestSideIdx != INDEX_NONE)
                && Field.Neighbors[Field.ClosestSideIdx].bLongitudinalOverlapNow;
            const double SideLatVelMps = bOverlapSideNow
                ? Field.Neighbors[Field.ClosestSideIdx].LateralVelMps : 0.0;
            const double RawSideClosingLatMps = bOverlapSideNow
                ? FMath::Max(0.0, bOtherOnLeft ? (SideLatVelMps - Ego.LateralVelMps) : (Ego.LateralVelMps - SideLatVelMps))
                : 0.0;
            const double MaxCornerKNow = FMath::Max(AbsUpcomingKSide, Input.NearCurvAbs);
            const bool bCornerSideSwipeRisk = bOverlapSideNow
                && (Input.TotalProgressM >= Cfg.CornerSideSwipeMinProgressM)
                && (Ego.SpeedMps >= Cfg.CornerSideSwipeMinSpeedMps)
                && (MaxCornerKNow >= Cfg.CornerSideSwipeMinCurvInvM)
                && (MaxCornerKNow < Cfg.CornerSideSwipeMaxCurvInvM);
            const bool bUniversalConvergenceRisk = bOverlapSideNow
                && (Input.TotalProgressM >= Cfg.SideBySideConvergenceMinProgressM)
                && (RawSideClosingLatMps > Cfg.SideBySideConvergenceMinClosingMps);
            const double SideClosingLatMps = (bCornerSideSwipeRisk || bUniversalConvergenceRisk)
                ? RawSideClosingLatMps : 0.0;
            const double LatStopPadM = (SideClosingLatMps > 0.0)
                ? FMath::Clamp(
                    (SideClosingLatMps * SideClosingLatMps) / (2.0 * Cfg.SideBySideLatDecelMps2)
                    + Cfg.SideBySideClosingTimeS * SideClosingLatMps,
                    0.0, Cfg.SideBySideMaxClosingPadM)
                : 0.0;
            ActiveLatStopPadM = LatStopPadM;
            const double DynMinLatSpacingM = MinLatSpacingM + LatStopPadM;
            ParallelLat = bOtherOnLeft
                ? FMath::Max(Input.PlannedLineLatM, EffSideRivalLatM + DynMinLatSpacingM)
                : FMath::Min(Input.PlannedLineLatM, EffSideRivalLatM - DynMinLatSpacingM);
            // Wave 4C + AI 4.2 Wave 1: Tight-hairpin 2-wide/3-wide safe outer asphalt inset:
            // - Lap 1 La Source exit retains 0.90 m inset (Lap1HairpinOuterInsetM) past 180 m launch grid.
            // - ALL laps on tight hairpins (|K| >= 0.0135 || MinApex <= 25.0 m/s within 110 m entry window)
            //   apply HairpinOuterInsetM = 0.78 m on the outside of the bend, protecting Village, The Loop,
            //   Suzuka Hairpin, and Lap 2+ Rivage while keeping standing-start grid (< 180 m) & fast sweepers untouched!
            const bool bTightHairpinZone = (C0 && C0->MinApexSpeedMps <= Cfg.Lap1TightHairpinMaxApexMps)
                || (Input.TotalProgressM >= Cfg.Lap1HairpinExitMinProgressM
                    && Input.TotalProgressM < Lap1HairpinExitEndM
                    && Ego.SpeedMps <= Cfg.Lap1HairpinExitMaxSpeedMps
                    && (Horizon.bTightHairpinAhead || Input.NearCurvAbs >= Cfg.Lap1HairpinExitMinCurvInvM));
            const bool bOnHairpinOutside = (AssignedSlot == ELaneSlot::Outside)
                || (InsideSign != 0 && ParallelLat * InsideSign < 0.0);
            const bool bLap1HairpinInset = bLap1HairpinSurvival && bTightHairpinZone
                && (Input.TotalProgressM >= Cfg.Lap1HairpinExitMinProgressM || bOnHairpinOutside);
            const bool bAllLapTightHairpin = (Input.TotalProgressM >= Cfg.Lap1HairpinExitMinProgressM)
                && ((MaxCornerKNow >= Cfg.TightHairpinInsetMinCurvInvM)
                    || (C0 && C0->bValid && C0->MinApexSpeedMps <= Cfg.TightHairpinInsetMaxApexMps
                        && C0->DistToEntryM <= Cfg.TightHairpinInsetMaxDistM));
            const double ActiveHairpinInsetM = bLap1HairpinInset
                ? Cfg.Lap1HairpinOuterInsetM
                : ((bAllLapTightHairpin && bOnHairpinOutside) ? HairpinOuterInsetM : 0.0);
            const double RawParBoundM = (ActiveHairpinInsetM > 0.0)
                ? FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - ActiveHairpinInsetM) : SafeHalfW;
            // Never let the outer-asphalt inset shove Ego laterally INTO an overlapped rival's door:
            // preserve at least CombW + TwoWideCleanDoorPadM (capped at SafeHalfW) on the rival-facing side.
            const double MinDoorClearSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + Cfg.TwoWideCleanDoorPadM;
            if (bOtherOnLeft)
            {
                const double EffUpperM = FMath::Min(SafeHalfW, FMath::Max(RawParBoundM, ClosestSide->LateralM + MinDoorClearSpacingM));
                ParallelLat = FMath::Clamp(ParallelLat, -RawParBoundM, EffUpperM);
            }
            else
            {
                const double EffLowerM = FMath::Max(-SafeHalfW, FMath::Min(-RawParBoundM, ClosestSide->LateralM - MinDoorClearSpacingM));
                ParallelLat = FMath::Clamp(ParallelLat, EffLowerM, RawParBoundM);
            }

            // Check 3-wide outer/rear axle threat approaching a corner.
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestSide->CarIndex || !Nb.bLongitudinalOverlapNow) continue;
                const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
                if (DistToBrake < 190.0 || AbsUpcomingKSide >= 0.0020 || Horizon.bTightHairpinAhead
                    || bLap1HairpinSurvival || Horizon.RacePhase == ERacePhase::Lap1Survival)
                {
                    const bool bBehindBoth = (SideDs > FrenetDetail::LExec.ThreeWideBehindDsM && Nb.InitialDsM > FrenetDetail::LExec.ThreeWideBehindDsM);
                    const bool bOutsideAndNotAhead = (AssignedSlot == ELaneSlot::Outside && SideDs > -FrenetDetail::LExec.ThreeWideOutsideDsM);
                    if (bBehindBoth || bOutsideAndNotAhead)
                    {
                        b3WideLift = true;
                        break;
                    }
                }
            }
        }

        const bool bOnLeftSlot = (ParallelLat <= ClosestSide->LateralM);
        const ELatticeCandidateId ParId = bOnLeftSlot
            ? ELatticeCandidateId::LeftZipperOrTwoWide
            : ELatticeCandidateId::RightZipperOrTwoWide;

        FLatticeCandidate& CPar = Out.Candidates[int32(ParId)];
        CPar.Maneuver = b3WideLift ? EManeuverType::StrategicYield : EManeuverType::SustainedSideBySide;
        CPar.LaneSlot = AssignedSlot;
        CPar.TargetTrackLatM = ParallelLat;
        CPar.BlendRateMps = FrenetDetail::LExec.SbsBlendRateMps;
        CPar.PrimaryOpponentIndex = ClosestSide->CarIndex;
        CPar.PassSign = (Ego.LateralM >= ClosestSide->LateralM) ? +1 : -1;
        CPar.bUseCenterlineLat = true;
        CPar.bValid = true;
        CPar.CostIntent = -FrenetDetail::LExec.UtilityHighGain; // Parallel racing corridor strictly preserves door clearance
        CPar.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, ParallelLat, 0.0,
            FMath::Clamp(SafeSpeedMps * 0.75, FrenetDetail::LExec.ParallelPolyMinLenM, 65.0));

        // Mask C0 if C0 would steer into the overlapped side rival (including dynamic closing stopping-distance pad)!
        const double C0DistToSide = FMath::Abs(Out.Candidates[0].TargetTrackLatM - ClosestSide->LateralM);
        if (C0DistToSide < Ego.HalfWidthM + ClosestSide->HalfWidthM + Cfg.FiaMandatoryDoorMarginM + ActiveLatStopPadM)
        {
            Out.Candidates[0].bMasked = true;
        }
        // Decisive Side-by-Side Deadlock & Apex-Concession Resolution:
        //   CRITICAL: NEVER penalize an attacker who is actively closing (Ego.SpeedMps > Rival.SpeedMps + 0.30)!
        //   1. Corner-entry apex concession (> 1.6 s SBS post-launch, approaching a real corner):
        //      if Ego is on the disadvantaged OUTSIDE and trailing (SideDs > 0.20 m) without closing speed,
        //      concede cleanly into the slipstream/switchback instead of stalling both cars through the apex!
        //   2. Corner-entry general deadlock (> 3.4 s SBS, trailing SideDs > 0.50 m, NOT actively closing):
        //      resolve cleanly so battles never stall both cars for 25 s.
        //   3. Straight/sweeper stalemate breaker (> 3.2 s SBS post-launch, NOT actively closing):
        //      trailing or slower parallel car slots cleanly behind to re-enter slipstream tow.
        const bool bPostLaunchRacing = (Input.TotalProgressM >= 700.0);
        const bool bActivelyClosing = (Ego.SpeedMps > ClosestSide->SpeedMps + FrenetDetail::LExec.SbsActivelyClosingMps);
        const bool bCornerApproaching = (AbsUpcomingKSide > PhysConst.CurvCornerInvM) || (C0 && C0->DistToEntryM < 105.0);
        const bool bOutsideApexConcession = bPostLaunchRacing && !bActivelyClosing
            && (LatticeMem.SideBySideDurationS > FrenetDetail::LExec.SbsCornerConcedeS) && bCornerApproaching
            && (AssignedSlot == ELaneSlot::Outside) && (SideDs > PhysConst.Quarter);
        const bool bCornerDeadlockYield = bPostLaunchRacing && !bActivelyClosing
            && (LatticeMem.SideBySideDurationS > FrenetDetail::LExec.SbsCornerDeadlockS) && bCornerApproaching
            && (SideDs > 0.50);
        const bool bStraightDeadlockYield = bPostLaunchRacing && !bActivelyClosing
            && (LatticeMem.SideBySideDurationS > FrenetDetail::LExec.SbsStraightDeadlockS)
            && (SideDs > PhysConst.Quarter || (FMath::Abs(SideDs) <= PhysConst.Quarter && Ego.SpeedMps < ClosestSide->SpeedMps - FrenetDetail::LExec.SbsStraightSlowerDiffMps));
        if (!b3WideLift && (bOutsideApexConcession || bCornerDeadlockYield || bStraightDeadlockYield))
        {
            Out.bDeadlockResolved = true;
            LatticeMem.DeadlockYieldTimerS = 2.0;
            LatticeMem.DeadlockYieldRivalIndex = ClosestSide->CarIndex;
        }
        // Track whether Ego is nose-ahead or actively overtaking in the duel (authorizes late-brake pass completion).
        if (!b3WideLift && !Out.bDeadlockResolved && (SideDs < 0.0 || bActivelyClosing || (AssignedSlot == ELaneSlot::Inside && SideDs < FrenetDetail::LExec.SbsInsideLeadMaxDsM)))
        {
            Out.bAttackLeadingDuel = true;
        }

        Out.bSideBySide = true;
        Out.bTriggered3WideLift = b3WideLift;
    }
    else if (bLap1ZipperFunnel && AheadPred && BestAheadGapM < FrenetDetail::LExec.DistMediumM
        && Input.MidCurvAbs < 0.0075 && Input.TotalProgressM < 420.0)
    {
        // Post-130 m Lap 1 Two-Lane Zipper Funnel (130..420 m, straight/gentle entry ONLY — never inside hairpins!):
        // Smooth bounded offset relative to PlannedLineLatM when inline blocked ahead, fading cleanly to 0
        // without fighting the racing line or inducing steering chatter!
        const bool bLeftCol = (Input.GridLateralOffsetM < 0.0);
        const double AbsDnAhead = FMath::Abs(AheadPred->InitialDnM);
        const double CombWAhead = Ego.HalfWidthM + AheadPred->HalfWidthM;
        const double ZipperFade = (1.0 - SmoothStepRange(240.0, 420.0, Input.TotalProgressM))
            * (1.0 - SmoothStepRange(PhysConst.CurvGentleInvM, 0.0075, Input.MidCurvAbs));
        if (ZipperFade > FrenetDetail::LExec.UtilityLowGain && AbsDnAhead < CombWAhead + FrenetDetail::LExec.MarginBufferM)
        {
            const double ZipperLat = FMath::Clamp(
                Input.PlannedLineLatM + (bLeftCol ? -1.10 : +1.10) * ZipperFade, -SafeHalfW, SafeHalfW);
            const ELatticeCandidateId ZipId = bLeftCol
                ? ELatticeCandidateId::LeftZipperOrTwoWide
                : ELatticeCandidateId::RightZipperOrTwoWide;
            FLatticeCandidate& CZip = Out.Candidates[int32(ZipId)];
            CZip.Maneuver = EManeuverType::Drafting;
            CZip.LaneSlot = bLeftCol ? ELaneSlot::Inside : ELaneSlot::Outside;
            CZip.TargetTrackLatM = ZipperLat;
            CZip.BlendRateMps = 2.0;
            CZip.PrimaryOpponentIndex = AheadPred->CarIndex;
            CZip.bUseCenterlineLat = false;
            CZip.bValid = true;
            CZip.CostIntent = -FrenetDetail::LExec.Lap1ZipperCostIntentScale * ZipperFade;
            CZip.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, ZipperLat, 0.0, BaseTransLenM);
            Out.bInLaunchZipper = true;
        }
    }

    // --- C1 (InsideAttack), C2 (OutsideSweep), C7 (SwitchbackCutback), C6 (CleanAirWakeEscape) ---
    // Item 328 Wave 3: Retire the 7-layer boolean pre-gate gauntlet!
    // Boolean validity Cand.bValid checks ONLY 3 physical/FIA hard constraints:
    //   1. Track-boundary feasibility over immediate 1.50 s curved-road quintic transition ([-SafeHalfW, +SafeHalfW])
    //   2. Immediate non-collision clearance against non-target cars over 1.50 s (DoorGap >= 0.45 m, MinTtcS >= 1.15 s)
    //   3. Hard FIA / Sweeper safety (!bHighSpeedSweeper, no 3-wide squeeze into narrow corners RoadWidth < 3*W_car + 2.4 m).
    // All former tactical pre-gates (bHasAttackUrgency, bStayInTowBeforePullOut, bCanO1/O2/O3,
    // bTightHairpin, bLap1HairpinLockout) are replaced by continuous physical terms inside J(T)!
    if (!bActiveLaunchZipper && !ClosestSide && ClosestAhead && AheadPred
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        const double Dn = ClosestAhead->LateralM - Ego.LateralM;
        const double AbsDn = FMath::Abs(Dn);
        const double CombinedHalfW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
        const bool bAheadIsHuman = ClosestAhead->bIsHuman || AheadPred->bIsHuman;
        const double HumanDoorPadM = bAheadIsHuman ? Cfg.HumanDoorSafetyCushionM : 0.0;
        const double PhaseDoorMarginM = ((Horizon.RacePhase == ERacePhase::Lap1Survival)
            ? FMath::Max(Cfg.Lap1DoorClearanceMarginM, Input.SideBySideClearanceM * FrenetDetail::LExec.PhaseDoorClearanceScale)
            : FMath::Max(FrenetDetail::LExec.MarginWideM, Input.SideBySideClearanceM * FrenetDetail::LExec.PhaseDoorClearanceScale)) + HumanDoorPadM;
        const double MinLatSpacingM = CombinedHalfW + PhaseDoorMarginM;
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double AheadAccelClamped = FMath::Clamp(AheadPred->FilteredAccelMps2, -PhysConst.DefaultLatAccelMps2, PhysConst.MaxAccelClampMps2);
        const bool bAheadBraking = (AheadAccelClamped < PhysConst.HardBrakeAccelMps2);
        const double AttackTierScale = (Input.DifficultyTier >= 2) ? 1.0
            : ((Input.DifficultyTier == 1) ? Cfg.MediumAttackUtilityScale : Cfg.LowAttackUtilityScale);
        const double AttackTierPen = (Input.DifficultyTier >= 2) ? 0.0
            : ((Input.DifficultyTier == 1) ? Cfg.MediumAttackCostPenalty : Cfg.LowAttackCostPenalty);

        const double C0PassScore = C0 ? C0->OvertakeScore : FrenetDetail::LExec.DefaultPassScore;
        const double C0ExitScore = C0 ? C0->ExitLeverageScore : FrenetDetail::LExec.DefaultExitScore;
        const double C0Handover = C0 ? C0->OutsideHandoverScore : 0.0;
        const double DistToBrakeM = C0 ? C0->DistToBrakeM : 120.0;
        const double DistToEntryM = C0 ? C0->DistToEntryM : 150.0;
        const double DistToApexM = C0 ? C0->DistToApexM : 180.0;
        const double MinRoadW = C0 ? C0->MinRoadWidthM : (Input.RawHalfWidthM * 2.0);

        // Hard Constraint #3: Sweeper / Crest commitment, high-G corner turn-in safety & narrow-corner 3-wide prevention.
        // Prevents initiating a FRESH (!bAttackCommitted) off-line pull-out right into the turn-in of a
        // 130-235 kph high-G aero corner (Maggotts, Degner 1, Eau Rouge, Pouhon, 130R) across the full 95 m
        // pull-out transition while keeping 100% of genuine braking zones (< 130 kph apex) wide open!
        const bool bHighGAeroSweeperEntry = C0
            && (C0->DistToEntryM <= Cfg.HighGAeroSweeperDistM)
            && (C0->PeakAeroLatG >= Cfg.HighGCornerEntryLatG)
            && (C0->MinApexSpeedMps >= Cfg.HighGAeroSweeperMinApexMps);
        const bool bHighGCornerEntryGuard = Input.bHasTrackSamples
            && (Ego.SpeedMps > Cfg.HighGCornerEntryMinSpeedMps)
            && ((Input.NearCurvAbs >= Cfg.HighGCornerEntryCurvInvM)
                || (C0 && C0->DistToEntryM <= Cfg.HighGCornerEntryDistM && C0->PeakAeroLatG >= Cfg.HighGCornerEntryLatG)
                || bHighGAeroSweeperEntry);
        const bool bHardSweeperBlock = Horizon.bHighSpeedSweeperAhead;
        const bool bHardNarrow3Wide = Field.bHas3WideThreat
            && (MinRoadW < FrenetDetail::LExec.ThreeWideCarCount * (2.0 * Ego.HalfWidthM) + Cfg.ThreeWideNarrowCornerPadM);
        const bool bInDeadlockCooldown = (LatticeMem.DeadlockYieldTimerS > 0.0)
            && (LatticeMem.DeadlockYieldRivalIndex == ClosestAhead->CarIndex);

        // AI 4.3 Wave 3: Braking-kinematics adaptive attack evaluation window D_eval in [22.0, 38.0] m
        // derived from closing speed, slipstream tow closure, and braking-distance differential (zero rubber-banding).
        const double EgoCapBrakeDecel = (Input.TrackPreview && Input.TrackPreview->VehicleCapability.bValid)
            ? Input.TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2
            : ((Input.TrackPreview && Input.TrackPreview->PeakBrakeDecelMps2 > 1.0)
                ? Input.TrackPreview->PeakBrakeDecelMps2 : Cfg.CbfFallbackBrakeDecelMps2);
        const double KinApexSpeedMps = (C0 && C0->bValid && DistToBrakeM <= 185.0)
            ? C0->MinApexSpeedMps : Ego.SpeedMps;
        const double StintFreshnessAdv = (Input.LapCount >= 1 && Horizon.ThermalGripConservatism >= 0.992)
            ? FMath::Clamp((Input.DriverDNA.TireManagement - 0.50) * 0.06, 0.0, 0.03) : 0.0;
        const double RawAdaptiveAttackRangeM = ComputeAdaptiveAttackEvalRangeM(
            Ego.SpeedMps, KinApexSpeedMps, EgoCapBrakeDecel, EgoCapBrakeDecel,
            ClosingMps, ComputedAeroDraft, Input.DriverDNA.BrakeAggression, StintFreshnessAdv);
        const double AdaptiveAttackRangeM = (Input.LapCount >= 1)
            ? RawAdaptiveAttackRangeM
            : 24.0;

        // Stateful Attack Commitment Latch (Item 328 Wave 3 + Wave 3 adaptive kinematic range):
        // Active when AttackCommitTimerS > 0 on this target (or legacy HoldTimerS still running).
        const double CommitRangeCeilingM = (Input.LapCount >= 1)
            ? FMath::Max(Cfg.AttackCommitMaxGapM + FrenetDetail::LExec.CommitRangeExtraGapM, AdaptiveAttackRangeM * FrenetDetail::LExec.CommitRangeAdaptiveFrac)
            : (Cfg.AttackCommitMaxGapM + FrenetDetail::LExec.CommitRangeExtraGapM);
        const bool bAttackCommitted = (Input.PrevAttackCommitTimerS > 0.0)
            && (Input.PrevCommittedTargetId == ClosestAhead->CarIndex)
            && (Input.PrevCommittedPassSign != 0)
            && !bHardSweeperBlock
            && (BestAheadGapM <= CommitRangeCeilingM);
        const int32 CommittedSign = bAttackCommitted ? Input.PrevCommittedPassSign : 0;

        // Graceful Turn-In Abort: ONLY if still clearly behind at true turn-in (DistToApexM <= 18 m && gap > 3.4 m),
        // smoothly yield longitudinally on Ego's EXISTING side (NO cross-track swerve!) and transition to C7 exit switchback.
        // P1-06: Trigger 6.0 m earlier when a Human target has clearly begun turning in (LateralVelMps * InsideSign > 0.6 m/s).
        const bool bHumanTurningIn = bAheadIsHuman && (InsideSign != 0)
            && ((AheadPred->LateralVelMps * double(InsideSign)) > Cfg.HumanTurnInLatVelThreshMps);
        const double EffectiveGracefulAbortDistM = Cfg.AttackGracefulAbortDistM
            + (bHumanTurningIn ? Cfg.HumanTurnInEarlyAbortDistM : 0.0);
        const bool bGracefulAbortNow = bAttackCommitted
            && Input.bHasTrackSamples
            && (DistToApexM <= EffectiveGracefulAbortDistM)
            && (BestAheadGapM > Cfg.AttackGracefulAbortGapM);
        const bool bHoldApexParallelNow = bAttackCommitted
            && !bGracefulAbortNow
            && (BestAheadGapM <= Cfg.AttackHoldOverlapGapM || DistToApexM > Cfg.AttackHoldTurnInDistM);

        // Hard Constraints #1 & #2: Curved-road 1.50 s transition feasibility & non-target clearance.
        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        const bool bLeftInBounds = (LeftLaneLat >= -SafeHalfW);
        const bool bRightInBounds = (RightLaneLat <= SafeHalfW);
        const bool bRearLeftClose = (Field.ClosestRearLeftIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < Cfg.CandidateRearQuarterGuardM);
        const bool bRearRightClose = (Field.ClosestRearRightIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < Cfg.CandidateRearQuarterGuardM);
        const bool bPhysicalPullOutRoom = bAttackCommitted
            || (AbsDn >= CombinedHalfW + PhysConst.Quarter)
            || (BestAheadGapM >= FrenetDetail::LExec.PullOutMinAheadGapM);

        // WP1: Early-launch & Lap 1 T1 funnel aggression ramp:
        // enforce stricter lane door clearance (>= 1.20 m), MinTtcS >= 1.80 s, rear-quarter approaching
        // neighbor checks, gentle BlendRateMps ramp, and suppress fresh dive-bombs during Lap 1 T1 braking!
        const bool bEarlyLaunchPack = (Input.LapCount == 0)
            && ((LaunchTravelM < FrenetDetail::LExec.LaunchEarlyPackEndM) || bLap1ZipperFunnel)
            && (FMath::Abs(Input.GridLateralOffsetM) > PhysConst.Quarter || Field.NumNeighbors > 1);
        const bool bLap1T1BrakeLockout = bLap1ZipperFunnel && !bAttackCommitted
            && (bAheadBraking || Ego.AccelMps2 < -1.5 || DistToBrakeM < 65.0);
        const double EffCandMinDoorM = bEarlyLaunchPack
            ? FMath::Max(Cfg.CandidateMinDoorClearanceM, FrenetDetail::LExec.LaunchEarlyPackMinDoorM)
            : Cfg.CandidateMinDoorClearanceM;
        const double EffCandMinTtcS = bEarlyLaunchPack
            ? FMath::Max(Cfg.CandidateMinNonTargetTtcS, FrenetDetail::LExec.LaunchEarlyPackMinTtcS)
            : Cfg.CandidateMinNonTargetTtcS;
        const double LaunchBlendRampW = bEarlyLaunchPack
            ? (bLap1ZipperFunnel ? 0.25 : SmoothStepRange(LaunchHoldEndM, FrenetDetail::LExec.LaunchEarlyPackEndM, LaunchTravelM))
            : 1.0;

        bool bEarlyRearLeftApproach = false;
        bool bEarlyRearRightApproach = false;
        if (bEarlyLaunchPack)
        {
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.InitialDsM >= 0.0 || Nb.InitialDsM < -FrenetDetail::LExec.DistMediumM) continue;
                const double CombHalfLen = CombinedLongitudinalExtentM(
                    Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                    Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
                const double DsAfterM = Nb.InitialDsM + (Nb.SpeedMps - Ego.SpeedMps) * FrenetDetail::LExec.LaunchMergePredHorizonS;
                if (DsAfterM >= -(CombHalfLen + FrenetDetail::LExec.LaunchMergePredLongPadM))
                {
                    if (Nb.InitialDnM < -0.5) bEarlyRearLeftApproach = true;
                    if (Nb.InitialDnM > +0.5) bEarlyRearRightApproach = true;
                }
            }
        }

        bool bLeftOpen = false;
        bool bRightOpen = false;
        if (!bHardSweeperBlock && !bHardNarrow3Wide && !bInDeadlockCooldown && !bLap1T1BrakeLockout
            && (bAttackCommitted || !bHighGCornerEntryGuard)
            && bPhysicalPullOutRoom && (BestAheadGapM <= AdaptiveAttackRangeM) && Input.TrackPreview)
        {
            if (bLeftInBounds && !bRearLeftClose && !bEarlyRearLeftApproach)
            {
                const FCandidateLaneSafety SafeL = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LeftLaneLat, FrenetDetail::LExec.CandidateEvalBlendRateMps,
                    EffCandMinDoorM, ClosestAhead->CarIndex, Cfg.CandidateFeasibilityHorizonS);
                bLeftOpen = SafeL.bCorridorOpen && (SafeL.MinTtcS >= EffCandMinTtcS);
            }
            if (bRightInBounds && !bRearRightClose && !bEarlyRearRightApproach)
            {
                const FCandidateLaneSafety SafeR = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RightLaneLat, FrenetDetail::LExec.CandidateEvalBlendRateMps,
                    EffCandMinDoorM, ClosestAhead->CarIndex, Cfg.CandidateFeasibilityHorizonS);
                bRightOpen = SafeR.bCorridorOpen && (SafeR.MinTtcS >= EffCandMinTtcS);
            }
        }

        const bool bInsideIsRight = (InsideSign > 0);
        const bool bInsideOpen = (InsideSign != 0) ? (bInsideIsRight ? bRightOpen : bLeftOpen) : (bLeftOpen || bRightOpen);
        const bool bOutsideOpen = (InsideSign != 0) ? (bInsideIsRight ? bLeftOpen : bRightOpen) : (bLeftOpen || bRightOpen);
        const double InsideLaneLat = (InsideSign != 0) ? (bInsideIsRight ? RightLaneLat : LeftLaneLat) : RightLaneLat;
        const double OutsideLaneLat = (InsideSign != 0) ? (bInsideIsRight ? LeftLaneLat : RightLaneLat) : LeftLaneLat;
        const double BoldBonus = (Input.DriverDNA.RacecraftBoldness - FrenetDetail::LExec.DnaBoldRef) * FrenetDetail::LExec.DnaBoldScale;
        const double BrakeDiveBonus = (Input.DriverDNA.BrakeAggression - FrenetDetail::LExec.DnaBrakeDiveRef) * FrenetDetail::LExec.DnaBrakeDiveScale;
        const double LineStyleVU = FMath::Clamp(Input.DriverDNA.LineStyleVU, -1.0, 1.0);

        // Smooth continuous proximity, speed/draft urgency & corner costs (replacing all binary pre-gates).
        // Never subsidizes off-line pull-outs mid-corner (Maggotts/Esses/Loop/Dunlop) or beyond AdaptiveAttackRangeM!
        const double ProxW = 1.0 - SmoothStepRange(FrenetDetail::LExec.DistShortM, AdaptiveAttackRangeM, BestAheadGapM);
        const double SpeedUrgency = SmoothStepRange(-PhysConst.ModerateRatio, FrenetDetail::LExec.SpeedUrgencyHiMps,
            ClosingMps + FrenetDetail::LExec.SpeedUrgencyDraftGainMps * ComputedAeroDraft + (bAheadBraking ? FrenetDetail::LExec.SpeedUrgencyAheadBrakeBoostMps : 0.0)
            + (Horizon.bLeadDefendingInside ? FrenetDetail::LExec.SpeedUrgencyDefendBoostMps : 0.0));
        // Continuous physical mid-corner & non-passing-zone initiation costs (zero on straights / real braking zones,
        // skipped when already committed before turn-in or in synthetic preview-less tests!).
        const double MidCornerInitPen = (bAttackCommitted || !Input.bHasTrackSamples)
            ? 0.0
            : (SmoothStepRange(Cfg.MidCornerInitCurvOnsetInvM, Cfg.MidCornerInitCurvFullInvM, Input.NearCurvAbs) * Cfg.MidCornerInitCostWeight
                + SmoothStepRange(0.0085, 0.0155, Input.MidCurvAbs) * Cfg.MidCornerMidCurvCostWeight);
        const double LowPassZonePen = (bAttackCommitted || !Input.bHasTrackSamples)
            ? 0.0
            : ((1.0 - SmoothStepRange(FrenetDetail::LExec.LowPassScoreLo, FrenetDetail::LExec.LowPassScoreHi, C0PassScore)) * Cfg.LowPassZoneCostWeight);
        // Smooth hairpin & Lap 1 survival cost (non-binary: still allows genuine overtakes when J_time wins,
        // while naturally keeping Lap 1 braking traffic like La Source P8 from lunging into braking P7!).
        const double HairpinCurvW = SmoothStepRange(0.0145, 0.0220, Input.MidCurvAbs);
        const double Lap1BrkLungePen = (bLap1HairpinSurvival && bAheadBraking && Ego.AccelMps2 < -FrenetDetail::LExec.Lap1BrkLungeAccelMps2 && BestAheadGapM > 1.0)
            ? 1.65 : 0.0;
        const double HairpinSoftPen = HairpinCurvW * (bLap1HairpinSurvival ? Cfg.HairpinSoftPenLap1 : Cfg.HairpinSoftPenPostLap1)
            + Lap1BrkLungePen + MidCornerInitPen + LowPassZonePen;
        const double LateNoOverlapPen = (!bAttackCommitted && Input.bHasTrackSamples
            && DistToApexM <= EffectiveGracefulAbortDistM && BestAheadGapM > Cfg.AttackGracefulAbortGapM)
            ? FrenetDetail::LExec.LateNoOverlapPen : 0.0;

        // Active O5 Dummy Feint continuation or instant snap to unguarded outside!
        const bool bFeintContinuation = !bHardSweeperBlock && !bHardNarrow3Wide
            && (Input.PrevDummyFeintTimerS > 0.0)
            && (Input.PrevDummyFeintTargetCar == ClosestAhead->CarIndex)
            && (DistToBrakeM > Cfg.FeintContinueMinDistToBrakeM)
            && (Input.NearCurvAbs < 0.0032);
        if (bFeintContinuation)
        {
            const bool bDefenderBit = Horizon.bLeadDefendingInside
                || ((AheadPred->LateralVelMps * Input.PrevDummyFeintSign) > FrenetDetail::LExec.FeintDefenderLatVelMps);
            if (bDefenderBit && bOutsideOpen)
            {
                FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                C2.Maneuver = (C0ExitScore >= FrenetDetail::LExec.FeintCutbackMinExitScore && !Horizon.bOppositeSignLinkedHandover)
                    ? EManeuverType::OverUnderCutback : EManeuverType::OutsideSweepMomentum;
                C2.LaneSlot = ELaneSlot::Outside;
                C2.TargetTrackLatM = FMath::Clamp(OutsideLaneLat, -SafeHalfW, SafeHalfW);
                C2.BlendRateMps = FrenetDetail::LExec.FeintOutsideBlendRateMps;
                C2.PassSign = OutsideSign;
                C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C2.bUseCenterlineLat = true;
                C2.bValid = true;
                C2.CostIntent = -1.45;
                C2.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C2.TargetTrackLatM, 0.0, BaseTransLenM);
            }
            else if (bLeftOpen || bRightOpen)
            {
                FLatticeCandidate& C1 = Out.Candidates[int32(ELatticeCandidateId::InsideAttack)];
                C1.Maneuver = EManeuverType::DummyFeint;
                C1.LaneSlot = ELaneSlot::Inside;
                C1.TargetTrackLatM = FMath::Clamp(ClosestAhead->LateralM + Input.PrevDummyFeintSign * FrenetDetail::LExec.FeintTargetOffsetM, -SafeHalfW, SafeHalfW);
                C1.BlendRateMps = FrenetDetail::LExec.FeintBlendRateMps;
                C1.PassSign = Input.PrevDummyFeintSign;
                C1.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C1.bUseCenterlineLat = false;
                C1.bValid = true;
                C1.CostIntent = -FrenetDetail::LExec.UtilityZipperBias;
                C1.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C1.TargetTrackLatM, 0.0, BaseTransLenM);
            }
        }
        else if (bGracefulAbortNow)
        {
            // Graceful Same-Side Turn-In Abort -> Exit Switchback (C7) on Ego's EXISTING side!
            // Pulls strictly inside safe corner bound (never pins Ego onto outside grass!) with zero cross-track snap!
            const double SameSideBound = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - FrenetDetail::LExec.SameSideAbortInsetM);
            const double SameSideHoldLat = FMath::Clamp(Ego.LateralM, -SameSideBound, SameSideBound);
            FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
            C7.Maneuver = EManeuverType::OverUnderCutback;
            C7.LaneSlot = (CommittedSign == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
            C7.TargetTrackLatM = SameSideHoldLat;
            C7.BlendRateMps = FrenetDetail::LExec.SameSideAbortBlendRateMps;
            C7.PassSign = (InsideSign != 0) ? InsideSign : CommittedSign;
            C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            C7.bUseCenterlineLat = true;
            C7.bCutbackSetupCap = true;
            C7.bValid = true;
            C7.CostIntent = -FrenetDetail::LExec.SameSideAbortCostIntent; // Decisively prevents cross-track C0 snap-back!
            C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, SameSideHoldLat, 0.0, BaseTransLenM);
            Out.bGracefulTurnInAbort = true;
        }
        else if (!bHardSweeperBlock && !bHardNarrow3Wide && !bInDeadlockCooldown
            && (bLeftOpen || bRightOpen))
        {
            const double MaxPassK = FMath::Max(Input.MidCurvAbs, Input.NearCurvAbs);
            const double CornerEdgeInsetM = SmoothStepRange(PhysConst.CurvGentleInvM, 0.0120, MaxPassK) * Cfg.CornerPassEdgeExtraInsetM;
            const double WetPassEdgeInsetM = bWetFieldActive
                ? FMath::Lerp(0.0, 0.42, FMath::Clamp(WetField->MeanTrackWetness, 0.0, 1.0)) : 0.0;
            const double PassBound = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - CornerEdgeInsetM - WetPassEdgeInsetM);
            const double TowStayPullOutGate = 1.0 - ActiveTowStayW * Cfg.TowStayAttackSuppressScale;
            const double ActiveGainGate = ProxW * FMath::Max(FrenetDetail::LExec.UtilityLowGain, SpeedUrgency) * TowStayPullOutGate;

            // --- C1: InsideAttack (O5 DummyFeint / O1 SlipstreamInside / O2 LateBrakeDive) ---
            if (bInsideOpen)
            {
                const int32 SignIn = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
                const double LatIn = FMath::Clamp((SignIn > 0) ? RightLaneLat : LeftLaneLat, -PassBound, PassBound);

                const bool bDefendableHeavyBrake = !C0
                    || (C0->BrakingEnergyJPerKg >= Cfg.FeintMinBrakeEnergyJ
                        || C0->MinApexSpeedMps <= Cfg.OutBrakeRealZoneMaxApexMps);
                const bool bCanFeint = (InsideSign != 0) && bOutsideOpen
                    && (Input.DriverDNA.RacecraftBoldness >= Cfg.FeintMinBoldness)
                    && (Input.DummyFeintsUsedThisStraight == 0)
                    && !bAttackCommitted
                    && !bAheadBraking
                    && (Input.NearCurvAbs < PhysConst.CurvMildInvM)
                    && (DistToBrakeM >= Cfg.FeintMinDistToBrakeM && DistToBrakeM <= Cfg.FeintMaxDistToBrakeM)
                    && (BestAheadGapM >= Cfg.FeintMinGapM && BestAheadGapM <= Cfg.FeintMaxGapM)
                    && (C0PassScore >= PhysConst.ModerateRatio)
                    && bDefendableHeavyBrake
                    && (Horizon.RacePhase != ERacePhase::Lap1Survival)
                    && (ClosingMps > PhysConst.Quarter || ComputedAeroDraft >= 0.14);

                FLatticeCandidate& C1 = Out.Candidates[int32(ELatticeCandidateId::InsideAttack)];
                if (bCanFeint)
                {
                    C1.Maneuver = EManeuverType::DummyFeint;
                    C1.TargetTrackLatM = FMath::Clamp(ClosestAhead->LateralM + InsideSign * 1.30, -SafeHalfW, SafeHalfW);
                    C1.BlendRateMps = FrenetDetail::LExec.FeintBlendRateMps;
                    C1.PassSign = InsideSign;
                    C1.bUseCenterlineLat = false;
                    C1.CostIntent = -(1.68 + FrenetDetail::LExec.FeintPassScoreWeight * C0PassScore + PhysConst.Quarter * ComputedAeroDraft);
                }
                else
                {
                    const bool bLateBrakePhase = bAheadBraking
                        || (Ego.AccelMps2 < -FrenetDetail::LExec.LateBrakeEgoAccelMps2)
                        || (DistToBrakeM <= FrenetDetail::LExec.LateBrakeDistThreshM && BestAheadGapM <= 14.5 && Ego.AccelMps2 < 0.2);
                    C1.Maneuver = bLateBrakePhase
                        ? EManeuverType::InsideLateBrakeDive
                        : EManeuverType::SlipstreamLatePullInside;
                    C1.TargetTrackLatM = LatIn;
                    const double RawC1Blend = bLateBrakePhase ? 3.5 : FrenetDetail::LExec.PassBlendRateMps;
                    C1.BlendRateMps = FMath::Lerp(FrenetDetail::LExec.LaunchEarlyPackBlendMinMps, RawC1Blend, LaunchBlendRampW);
                    C1.PassSign = SignIn;
                    C1.bUseCenterlineLat = true;

                    const double AlreadyOnInsideBonus = ((Ego.LateralM - ClosestAhead->LateralM) * SignIn > 0.50) ? FrenetDetail::LExec.InsideAlreadyBonus : 0.0;
                    const double DefBlockPen = Horizon.bLeadDefendingInside ? FrenetDetail::LExec.InsideDefBlockPen : 0.0;
                    const double CommitBonus = (bHoldApexParallelNow && CommittedSign == SignIn) ? Cfg.AttackCommitCostBonus : 0.0;
                    const double BaseUtility = AttackTierScale * (ActiveGainGate * (FrenetDetail::LExec.UtilityBaseInside + 0.36 * C0PassScore + 0.32 * ComputedAeroDraft
                        + 0.24 * Input.InsideDiveBias + (bLateBrakePhase ? BrakeDiveBonus : 0.0) + BoldBonus * FrenetDetail::LExec.InsideBoldWeight)
                        + AlreadyOnInsideBonus * ProxW);
                    const double SprayPeekBonusIn = (LeadSprayFactor > 1.e-4
                        && FMath::Abs(LatIn - ClosestAhead->LateralM) >= 0.5 * (Ego.HalfWidthM + ClosestAhead->HalfWidthM))
                        ? (WetGripCal::SprayPeekCostBonus * LeadSprayFactor) : 0.0;
                    C1.CostIntent = -(BaseUtility - HairpinSoftPen - LateNoOverlapPen - DefBlockPen - AttackTierPen + SprayPeekBonusIn) + CommitBonus;
                }
                C1.LaneSlot = ELaneSlot::Inside;
                C1.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C1.bValid = true;
                C1.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C1.TargetTrackLatM, 0.0, PassTransLenM);
            }

            // --- C2: OutsideSweep (O3 OutsideSweepMomentum) ---
            if (bOutsideOpen)
            {
                const int32 SignO3 = (InsideSign != 0) ? OutsideSign : (bLeftOpen ? -1 : +1);
                const double RawLatO3 = (SignO3 > 0) ? RightLaneLat : LeftLaneLat;
                const double OutBound = FMath::Max(PhysConst.SafeLatBoundFloorM, PassBound - FrenetDetail::LExec.MarginSmallM);
                const double HandoverBonus = Horizon.bOppositeSignLinkedHandover ? (0.98 * C0Handover) : 0.0;
                const double DefCoverBonus = Horizon.bLeadDefendingInside ? FrenetDetail::LExec.UtilityBaseOutside : 0.0;
                const double BiasBonus = FrenetDetail::LExec.OutsideDiveBiasWeight * (-Input.InsideDiveBias) + 0.24 * FMath::Max(0.0, -LineStyleVU);
                const double AlreadyOutBonus = ((Ego.LateralM - ClosestAhead->LateralM) * SignO3 > 0.50) ? FrenetDetail::LExec.OutsideAlreadyBonus : 0.0;
                const double TightSingleApexPen = (!Horizon.bLeadDefendingInside && !Horizon.bOppositeSignLinkedHandover
                    && C0 && C0->MinApexSpeedMps < 27.0 && DistToApexM < FrenetDetail::LExec.DistApproachM) ? FrenetDetail::LExec.OutsideTightApexPen : 0.0;
                const double CommitBonus = (bHoldApexParallelNow && CommittedSign == SignO3) ? Cfg.AttackCommitCostBonus : 0.0;

                const double BaseUtility = AttackTierScale * (ActiveGainGate * (FrenetDetail::LExec.UtilityBaseOutside + FrenetDetail::LExec.UtilityMidGain * C0PassScore + 0.26 * ComputedAeroDraft
                    + HandoverBonus + DefCoverBonus + BiasBonus + BoldBonus * FrenetDetail::LExec.OutsideBoldWeight)
                    + AlreadyOutBonus * ProxW);

                FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                C2.Maneuver = EManeuverType::OutsideSweepMomentum;
                C2.LaneSlot = ELaneSlot::Outside;
                C2.TargetTrackLatM = FMath::Clamp(RawLatO3, -OutBound, OutBound);
                C2.BlendRateMps = FMath::Lerp(FrenetDetail::LExec.LaunchEarlyPackBlendMinMps, 3.3, LaunchBlendRampW);
                C2.PassSign = SignO3;
                C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C2.bUseCenterlineLat = true;
                C2.bValid = true;
                const double SprayPeekBonusOut = (LeadSprayFactor > 1.e-4
                    && FMath::Abs(FMath::Clamp(RawLatO3, -OutBound, OutBound) - ClosestAhead->LateralM) >= 0.5 * (Ego.HalfWidthM + ClosestAhead->HalfWidthM))
                    ? (WetGripCal::SprayPeekCostBonus * LeadSprayFactor) : 0.0;
                C2.CostIntent = -(BaseUtility - HairpinSoftPen - LateNoOverlapPen - TightSingleApexPen - AttackTierPen + SprayPeekBonusOut) + CommitBonus;
                C2.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C2.TargetTrackLatM, 0.0, PassTransLenM);
            }

            // --- C7: SwitchbackCutback (O4 OverUnderCutback) ---
            // Triggers strictly on genuine inside-defender counters or armed switchbacks (never randomly
            // swinging wide at normal un-defended corners!). When Horizon.bLeadDefendingInside is true
            // within gap <= 15 m & DistToEntryM <= 115 m, grant a decisive late-apex Over-Under utility
            // bonus and remove artificial setup capping so the attacker squares off and blasts past on exit!
            if ((InsideSign != 0) && !bLap1ZipperFunnel
                && (BestAheadGapM <= FrenetDetail::LExec.DistMediumM)
                && (DistToEntryM <= Cfg.SwitchbackDefendMaxEntryDistM)
                && (Horizon.bLeadDefendingInside || Input.PrevSwitchbackArmedTimerS > 0.0))
            {
                const bool bSwitchbackExitPhase = (DistToApexM <= Cfg.SwitchbackExitPhaseDistM);
                const bool bLeadDefendCounterWindow = Horizon.bLeadDefendingInside
                    && (BestAheadGapM <= Cfg.SwitchbackDefendMaxGapM)
                    && (DistToEntryM <= Cfg.SwitchbackDefendMaxEntryDistM);
                const double CutbackBound = FMath::Max(PhysConst.SafeLatBoundFloorM, PassBound - FrenetDetail::LExec.MarginDoorM);
                const int32 SignO4 = (bSwitchbackExitPhase && bInsideOpen) ? InsideSign : OutsideSign;
                const double WideSetupLat = bOutsideOpen
                    ? OutsideLaneLat
                    : (Input.PlannedLineLatM + OutsideSign * FrenetDetail::LExec.CutbackWideSetupOffsetM);
                const double LatO4 = bSwitchbackExitPhase
                    ? FMath::Clamp(bInsideOpen ? InsideLaneLat : (Input.PlannedLineLatM + InsideSign * 1.4), -CutbackBound, CutbackBound)
                    : FMath::Clamp(WideSetupLat, -CutbackBound, CutbackBound);
                const double VLineCutbackBonus = FrenetDetail::LExec.CutbackVLineStyleWeight * FMath::Max(0.0, LineStyleVU);
                const double HandoverYieldPen = Horizon.bOppositeSignLinkedHandover ? FrenetDetail::LExec.CutbackHandoverYieldPen : 0.0;
                const double DefendCounterBonus = bLeadDefendCounterWindow
                    ? Cfg.SwitchbackDefendBonus : (Horizon.bLeadDefendingInside ? FrenetDetail::LExec.UtilityBaseOutside : 0.0);
                const double UO4 = 0.32 * ProxW
                    + FrenetDetail::LExec.UtilityBaseInside * C0ExitScore
                    + DefendCounterBonus
                    + (Horizon.bPreferExitSetupOverDive ? FrenetDetail::LExec.CutbackExitSetupBonus : 0.0)
                    + (Input.PrevSwitchbackArmedTimerS > 0.0 ? FrenetDetail::LExec.CutbackArmedBonus : 0.0)
                    + VLineCutbackBonus
                    - HandoverYieldPen
                    - Lap1BrkLungePen;

                FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
                C7.Maneuver = EManeuverType::OverUnderCutback;
                C7.LaneSlot = (SignO4 == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
                C7.TargetTrackLatM = LatO4;
                C7.BlendRateMps = FrenetDetail::LExec.FeintBlendRateMps;
                C7.PassSign = SignO4;
                C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C7.bUseCenterlineLat = true;
                C7.bCutbackSetupCap = false;
                C7.bValid = true;
                C7.CostIntent = -UO4;
                C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, LatO4, 0.0, PassTransLenM);
            }
        }

        // AI 4.3 Wave 3 + AI 4.4 Wave 2 (RC-4c): Proactive V-Line Setup & Exit-Straightening Latch.
        // Evaluates independently of direct C1/C2 pass availability when trailing 0.30..0.95 s into a corner
        // with ExitLeverageScore >= 0.38, and latches smoothly from DistToApexM <= 14 m through DistToExitM > 0
        // so proactive V-Line carries its exit-speed advantage cleanly onto the following straight instead of
        // snapping back to C0 at the apex!
        FLatticeCandidate& C7Proactive = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
        const bool bVLineExitLatchLive = (LatticeMem.ProactiveVLineExitLatchS > 0.0)
            && C0 && C0->bValid && (C0->CornerId == LatticeMem.ProactiveVLineCornerId)
            && (DistToApexM <= Cfg.ProactiveVLineApexPhaseDistM) && (C0->DistToExitM > 0.0);
        if (!C7Proactive.bValid && (Horizon.bProactiveVLineSetupActive || bVLineExitLatchLive)
            && !bLap1ZipperFunnel && !bHardSweeperBlock && !bHardNarrow3Wide && !bInDeadlockCooldown
            && (InsideSign != 0) && Input.TrackPreview)
        {
            const bool bVLineLateApexPhase = (DistToApexM <= Cfg.ProactiveVLineApexPhaseDistM) && (!C0 || C0->DistToExitM > 0.0);
            const double VSafeBound = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - FrenetDetail::LExec.ProactiveVLineEdgePadM);
            const double ActiveSetupOffM = Horizon.bProactiveVLineSetupActive
                ? Horizon.ProactiveVLineOffsetM : LatticeMem.ProactiveVLineSetupOffM;
            const int32 ActiveVInsideSign = (LatticeMem.ProactiveVLineInsideSign != 0 && bVLineExitLatchLive)
                ? LatticeMem.ProactiveVLineInsideSign : InsideSign;
            const double SetupApexTaperW = SmoothStepRange(
                Cfg.ProactiveVLineApexPhaseDistM, Cfg.ProactiveVLineApexPhaseDistM + 16.0, DistToApexM);
            double RawVTargetLat = Input.PlannedLineLatM + ActiveSetupOffM * SetupApexTaperW;
            if (bVLineLateApexPhase)
            {
                // Strictly zero outward setup offset at or past apex (DistToApexM <= 14 m):
                // hold a gentle inside-straightening exit corridor through DistToExitM > 0!
                const double DistToExitM = C0 ? FMath::Max(0.0, C0->DistToExitM) : 0.0;
                const double ExitProgress = 1.0 - SmoothStepRange(0.0, Cfg.ProactiveVLineExitStraightenSpanM, DistToExitM);
                const double InsideStraightenM = double(ActiveVInsideSign) * Cfg.ProactiveVLineExitInsideBiasM * FMath::Sin(UE_DOUBLE_PI * ExitProgress);
                RawVTargetLat = Input.PlannedLineLatM + InsideStraightenM;
            }
            const double VTargetLat = FMath::Clamp(RawVTargetLat, -VSafeBound, VSafeBound);
            const FCandidateLaneSafety VSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, VTargetLat, 2.0,
                Cfg.CandidateMinDoorClearanceM + FrenetDetail::LExec.MarginSmallM, ClosestAhead->CarIndex, Cfg.CandidateFeasibilityHorizonS);
            if (VSafe.bCorridorOpen && VSafe.MinTtcS >= FrenetDetail::LExec.ProactiveVLineMinTtcS)
            {
                const double BaseUVLine = AttackTierScale * (0.46 + FrenetDetail::LExec.ProactiveVLineExitWeight * C0ExitScore
                    + FrenetDetail::LExec.ProactiveVLineStyleWeight * FMath::Max(0.0, LineStyleVU)) - Lap1BrkLungePen - AttackTierPen;
                const double UVLine = bVLineLateApexPhase
                    ? FMath::Max(BaseUVLine, AttackTierScale * Cfg.ProactiveVLineExitLatchCostIntent - AttackTierPen)
                    : BaseUVLine;
                C7Proactive.Maneuver = EManeuverType::OverUnderCutback;
                C7Proactive.LaneSlot = bVLineLateApexPhase ? ELaneSlot::Inside : ELaneSlot::Outside;
                C7Proactive.TargetTrackLatM = VTargetLat;
                C7Proactive.BlendRateMps = 1.9;
                C7Proactive.PassSign = bVLineLateApexPhase ? ActiveVInsideSign : OutsideSign;
                C7Proactive.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C7Proactive.bUseCenterlineLat = false;
                C7Proactive.bCutbackSetupCap = false;
                C7Proactive.bValid = true;
                C7Proactive.CostIntent = -UVLine;
                C7Proactive.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, VTargetLat, 0.0, BaseTransLenM);
            }
        }

        // --- C6: CleanAirWakeEscape (AI 4.4 Wave 2 RC-4a) ---
        // Fixed A && !A dead code: align C6 strictly to the pre-entry high-speed sweeper setup band
        // (95-180 m before corner entry, NOT blocked by bHardSweeperBlock or < 30 m bHighGCornerEntryGuard),
        // applying a modest 0.55-0.85 m clean-air relative offset with full curvature feedforward intact!
        const bool bCleanAirInPreEntryBand = !Input.bHasTrackSamples
            || (C0 && C0->DistToEntryM >= Cfg.CleanAirPreEntryMinDistM
                && C0->DistToEntryM <= Cfg.CleanAirPreEntryMaxDistM
                && Input.NearCurvAbs < Cfg.CleanAirPreEntryMaxCurvInvM);
        if (Horizon.bDirtyAirEscapeActive && Input.TrackPreview && !bLap1HairpinSurvival
            && bCleanAirInPreEntryBand)
        {
            const double CleanAirBoundM = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - Cfg.CleanAirEdgeSafetyPadM);
            const double BoundedEscOffM = FMath::Clamp(Horizon.DirtyAirEscapeOffsetM, -Cfg.CleanAirMaxOffsetClampM, Cfg.CleanAirMaxOffsetClampM);
            const double EscapeLat = FMath::Clamp(
                Input.PlannedLineLatM + BoundedEscOffM, -CleanAirBoundM, CleanAirBoundM);
            const FCandidateLaneSafety EscapeSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, EscapeLat, PhysConst.DefaultBlendRateMps, PhysConst.ThreeQuarter, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
            if (EscapeSafe.bCorridorOpen && EscapeSafe.MinTtcS >= FrenetDetail::LExec.CleanAirMinTtcS)
            {
                FLatticeCandidate& C6 = Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)];
                C6.Maneuver = EManeuverType::DirtyAirEscape;
                C6.LaneSlot = ELaneSlot::None;
                C6.TargetTrackLatM = EscapeLat;
                C6.BlendRateMps = FrenetDetail::LExec.CleanAirBlendRateMps;
                C6.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C6.bUseCenterlineLat = false;
                C6.bValid = true;
                C6.CostIntent = -FrenetDetail::LExec.CleanAirCostIntent; // Beats passive drafting C0 when aero sweeper washout hits; yields to active passes
                C6.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, EscapeLat, 0.0, BaseTransLenM);
            }
        }
    }

    // RC-4c standalone V-Line exit-straightening latch continuation when C0->DistToExitM > 0 even if ClosestAhead just cleared!
    if (!bActiveLaunchZipper && !ClosestSide && !ClosestAhead
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense
        && !bLap1ZipperFunnel && !Horizon.bHighSpeedSweeperAhead
        && (LatticeMem.ProactiveVLineExitLatchS > 0.0)
        && C0 && C0->bValid && (C0->CornerId == LatticeMem.ProactiveVLineCornerId)
        && (C0->DistToApexM <= Cfg.ProactiveVLineApexPhaseDistM) && (C0->DistToExitM > 0.0)
        && (LatticeMem.ProactiveVLineInsideSign != 0) && Input.TrackPreview)
    {
        FLatticeCandidate& C7Latch = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
        if (!C7Latch.bValid)
        {
            const double VSafeBound = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - FrenetDetail::LExec.ProactiveVLineEdgePadM);
            const double ExitProgress = 1.0 - SmoothStepRange(0.0, Cfg.ProactiveVLineExitStraightenSpanM, FMath::Max(0.0, C0->DistToExitM));
            const double InsideStraightenM = double(LatticeMem.ProactiveVLineInsideSign) * Cfg.ProactiveVLineExitInsideBiasM * FMath::Sin(UE_DOUBLE_PI * ExitProgress);
            const double VTargetLat = FMath::Clamp(Input.PlannedLineLatM + InsideStraightenM, -VSafeBound, VSafeBound);
            const FCandidateLaneSafety VSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, VTargetLat, 2.0,
                Cfg.CandidateMinDoorClearanceM + FrenetDetail::LExec.MarginSmallM, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
            if (VSafe.bCorridorOpen && VSafe.MinTtcS >= FrenetDetail::LExec.ProactiveVLineMinTtcS)
            {
                C7Latch.Maneuver = EManeuverType::OverUnderCutback;
                C7Latch.LaneSlot = ELaneSlot::Inside;
                C7Latch.TargetTrackLatM = VTargetLat;
                C7Latch.BlendRateMps = 1.9;
                C7Latch.PassSign = LatticeMem.ProactiveVLineInsideSign;
                C7Latch.PrimaryOpponentIndex = INDEX_NONE;
                C7Latch.bUseCenterlineLat = false;
                C7Latch.bCutbackSetupCap = false;
                C7Latch.bValid = true;
                C7Latch.CostIntent = -Cfg.ProactiveVLineExitLatchCostIntent;
                C7Latch.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, VTargetLat, 0.0, BaseTransLenM);
            }
        }
    }

    // WP2: Stateful C6 Wet-Line, Dynamic Dry-Line & Spray-Peek 5-Lane Lateral Grip Scanner.
    //   - 4-node lookahead {1, 3, 4, 6} (0.50 / 1.00 / 1.50 / 2.50 s) averages out OrganicPuddleMod 86 m ripples
    //   - Schmitt hysteresis (+0.022 enter / +0.008 exit) + 0.028/m continuity penalty + 2.0 s cross-centerline cooldown
    //   - First-order low-pass target smoothing (tau = 0.65 s, max rate 1.35 m/s) once latched
    //   - bUseCenterlineLat = true so the C^2 quintic polynomial executes smoothly (never discarded!)
    //   - Quiet on clean straights with negligible grip delta (< 0.03 mu gain & no deep puddles) & silent < 260 m at start!
    const bool bWetLineStartSilence = (Input.LapCount == 0)
        && (Input.TotalProgressM < FrenetDetail::LExec.WetLineStartSilenceProgressM)
        && (FMath::Abs(Input.GridLateralOffsetM) > PhysConst.Quarter
            || Field.NumNeighbors > 0
            || Ego.StationM < FrenetDetail::LExec.WetLineStartSilenceProgressM);
    // WP2: Release C6 centerline wet-line smoothly before corner turn-in & inside tight chicanes/hairpins
    // so full out-in-out SharedPlan geometry + curvature feedforward + WP3 wet-edge clamp govern cornering!
    const bool bInWetCornerTurnInZone = (Input.NearCurvAbs >= PhysConst.CurvCornerInvM)
        || (Input.MidCurvAbs >= PhysConst.CurvMidCornerInvM)
        || (C0 && C0->bValid && C0->DistToEntryM <= FrenetDetail::LExec.LaunchCornerReleaseEntryM
            && C0->MinApexSpeedMps <= FrenetDetail::LExec.ExitGainSpeedScaleMps);
    if (bWetFieldActive && !bWetLineStartSilence && !bInWetCornerTurnInZone
        && !Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)].bValid
        && !bActiveLaunchZipper && !bLap1ZipperFunnel && !ClosestSide
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        const double MeanTrackWet = FMath::Clamp(WetField->MeanTrackWetness, 0.0, 1.0);
        // Keep generous wet edge inset inside white lines so wet-line selection never hugs wet painted kerbs.
        const double WetEdgeInsetM = FMath::Lerp(FrenetDetail::LExec.MarginSmallM, WetGripCal::WetEdgeMarginFullWetM + FrenetDetail::LExec.MarginSmallM, MeanTrackWet);
        const double WetScanBoundM = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - WetEdgeInsetM);
        constexpr int32 NumWetProbes = 4;
        constexpr int32 WetProbeNodes[NumWetProbes] = { 1, 3, 4, 6 }; // 0.50, 1.00, 1.50, 2.50 s ahead
        const double CombWLead = ClosestAhead ? (Ego.HalfWidthM + ClosestAhead->HalfWidthM) : 2.0;

        struct FWetLaneEval
        {
            double Score = -1.e9;
            double MeanEffMu = 1.0;
            double MaxWaterDepthMm = 0.0;
        };

        // Check whether current latched lane has a deep standing-water puddle or traffic block
        // that justifies bypassing the 2.0 s cross-centerline side-hold cooldown.
        bool bCurrentLaneHasDeepPuddle = false;
        bool bCurrentLaneBlocked = false;
        if (LatticeMem.bWetLineLatched)
        {
            for (int32 PIdx = 0; PIdx < NumWetProbes; ++PIdx)
            {
                const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[WetProbeNodes[PIdx]];
                const double NodeBoundM = FMath::Max(1.0, RN.HalfWidthM - Ego.HalfWidthM - WetEdgeInsetM);
                const double CurNodeLat = FMath::Clamp(LatticeMem.LastWetLineLatM, -NodeBoundM, +NodeBoundM);
                const FWheelTrackWetGripSample CurWS = WetGripCal::SampleWheelTracks(
                    *WetField, RN.StationM, CurNodeLat, WetHalfTrackM, RN.HalfWidthM,
                    FMath::Max(12.0, RN.RefSpeedMps), WetDryMu, WetWetMu,
                    WetNomLoadN, WetTireWidthM, WetDrainSpec, bWetPlanBaked,
                    -1.0, -1.0, /*bComputeWaterDrag=*/false);
                if (CurWS.MaxWaterDepthMm > WetDrainSpec.DrainThresholdMm + FrenetDetail::LExec.WetLineDeepPuddleBypassMm)
                {
                    bCurrentLaneHasDeepPuddle = true;
                    break;
                }
            }
            if (Field.NumNeighbors > 0 && Input.TrackPreview)
            {
                const FCandidateLaneSafety CurSafe = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LatticeMem.LastWetLineLatM, FrenetDetail::LExec.WetLineMaxBlendRateMps,
                    Cfg.CandidateMinDoorClearanceM + 0.15, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
                bCurrentLaneBlocked = !CurSafe.bCorridorOpen || CurSafe.MinTtcS < 1.25;
            }
        }
        const bool bEnforceSideHold = LatticeMem.bWetLineLatched
            && (LatticeMem.WetLineSideHoldTimerS > 0.0)
            && (LatticeMem.WetLineCommittedSideSign != 0)
            && !bCurrentLaneHasDeepPuddle
            && !bCurrentLaneBlocked;

        auto ScoreWetLane = [&](double CandLatM) -> FWetLaneEval
        {
            FWetLaneEval Eval;
            double ScoreSum = 0.0;
            double MuSum = 0.0;
            double MaxDepthMm = 0.0;
            for (int32 PIdx = 0; PIdx < NumWetProbes; ++PIdx)
            {
                const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[WetProbeNodes[PIdx]];
                const double NodeBoundM = FMath::Max(1.0, RN.HalfWidthM - Ego.HalfWidthM - WetEdgeInsetM);
                const double NodeLat = FMath::Clamp(CandLatM, -NodeBoundM, +NodeBoundM);
                const FWheelTrackWetGripSample WS = WetGripCal::SampleWheelTracks(
                    *WetField, RN.StationM, NodeLat, WetHalfTrackM, RN.HalfWidthM,
                    FMath::Max(12.0, RN.RefSpeedMps), WetDryMu, WetWetMu,
                    WetNomLoadN, WetTireWidthM, WetDrainSpec, bWetPlanBaked,
                    -1.0, -1.0, /*bComputeWaterDrag=*/false);
                const double EffMu = FMath::Clamp(
                    WS.MuEffMean - WetGripCal::LatticeSplitMuPenaltyWeight * WS.AbsSplitMu, 0.14, 1.25);
                const double DevFromPlanM = FMath::Abs(NodeLat - RN.PlanLatM);
                const double CurvArcW = SmoothStepRange(0.004, 0.018, FMath::Abs(RN.SignedCurvInvM));
                const double ArcPenalty = 0.006 * DevFromPlanM + 0.014 * CurvArcW * DevFromPlanM * DevFromPlanM;
                ScoreSum += FMath::Sqrt(EffMu) - ArcPenalty;
                MuSum += EffMu;
                MaxDepthMm = FMath::Max(MaxDepthMm, WS.MaxWaterDepthMm);
            }
            double AvgScore = ScoreSum / double(NumWetProbes);
            // Stateful continuity penalty when latched (0.028/m) prevents ping-ponging across rubbered centerlines!
            const double ContinuityRefLatM = LatticeMem.bWetLineLatched ? LatticeMem.LastWetLineLatM : N0;
            const double ContinuityWeight = LatticeMem.bWetLineLatched
                ? FrenetDetail::LExec.WetLineContinuityPenPerM : (FrenetDetail::LExec.WetLineContinuityPenPerM * PhysConst.Quarter);
            AvgScore -= ContinuityWeight * FMath::Abs(CandLatM - ContinuityRefLatM);
            if (LeadSprayFactor > 0.15 && ClosestAhead
                && FMath::Abs(CandLatM - ClosestAhead->LateralM) >= 0.5 * CombWLead)
            {
                AvgScore += 0.045 * LeadSprayFactor;
            }
            Eval.Score = AvgScore;
            Eval.MeanEffMu = MuSum / double(NumWetProbes);
            Eval.MaxWaterDepthMm = MaxDepthMm;
            return Eval;
        };

        const double NominalLatClampedM = FMath::Clamp(Input.PlannedLineLatM, -WetScanBoundM, WetScanBoundM);
        const FWetLaneEval NominalEval = ScoreWetLane(NominalLatClampedM);
        double BestGripLatM = NominalLatClampedM;
        FWetLaneEval BestEval = NominalEval;

        auto ConsiderLane = [&](double CandLatM)
        {
            if (bEnforceSideHold && (CandLatM * double(LatticeMem.WetLineCommittedSideSign) < -0.25))
            {
                return;
            }
            const FWetLaneEval CandEval = ScoreWetLane(CandLatM);
            if (CandEval.Score > BestEval.Score)
            {
                BestEval = CandEval;
                BestGripLatM = CandLatM;
            }
        };

        const double LaneStepM = (WetScanBoundM * 1.90) / 4.0;
        for (int32 LaneIdx = 0; LaneIdx < 5; ++LaneIdx)
        {
            const double CandLatM = FMath::Clamp(-0.95 * WetScanBoundM + double(LaneIdx) * LaneStepM, -WetScanBoundM, WetScanBoundM);
            ConsiderLane(CandLatM);
        }
        // Always re-evaluate the currently latched lane so narrow grooves / committed sides never drop out between bins.
        if (LatticeMem.bWetLineLatched)
        {
            ConsiderLane(FMath::Clamp(LatticeMem.LastWetLineLatM, -WetScanBoundM, WetScanBoundM));
        }
        // 3-point local refinement around winning lane to lock smoothly onto narrow drying grooves.
        const double RefineHalfStepM = 0.45 * LaneStepM;
        const double BaseBestLatM = BestGripLatM;
        for (double DeltaRefM : { -RefineHalfStepM, +RefineHalfStepM })
        {
            ConsiderLane(FMath::Clamp(BaseBestLatM + DeltaRefM, -WetScanBoundM, WetScanBoundM));
        }

        const double MaxWetRelOffM = FMath::Lerp(2.8, 1.8, SmoothStepRange(0.003, 0.015, FMath::Max(Input.NearCurvAbs, Input.MidCurvAbs)));
        const double RawBoundedWetLatM = FMath::Clamp(
            Input.PlannedLineLatM + FMath::Clamp(BestGripLatM - Input.PlannedLineLatM, -MaxWetRelOffM, MaxWetRelOffM),
            -WetScanBoundM, WetScanBoundM);
        const bool bSprayPeekWarranted = (LeadSprayFactor > 0.25 && ClosestAhead
            && FMath::Abs(RawBoundedWetLatM - ClosestAhead->LateralM) >= 0.5 * CombWLead);

        // Quiet on clean straights with negligible grip delta and no deep standing water.
        const bool bCleanStraight = (FMath::Max(Input.NearCurvAbs, Input.MidCurvAbs) < PhysConst.CurvStraightInvM);
        const bool bNegligibleStraightDelta = bCleanStraight && !bSprayPeekWarranted
            && (NominalEval.MaxWaterDepthMm < WetDrainSpec.DrainThresholdMm)
            && (FMath::Abs(BestEval.MeanEffMu - NominalEval.MeanEffMu) < FrenetDetail::LExec.WetLineStraightQuietMuGain);

        const double ActiveScoreThresh = LatticeMem.bWetLineLatched
            ? FrenetDetail::LExec.WetLineExitGainThresh
            : FrenetDetail::LExec.WetLineEntryGainThresh;
        const bool bWantsWetLine = !bNegligibleStraightDelta
            && ((BestEval.Score > NominalEval.Score + ActiveScoreThresh) || bSprayPeekWarranted);

        if (bWantsWetLine)
        {
            bool bCorridorClear = true;
            if (Field.NumNeighbors > 0 && Input.TrackPreview)
            {
                const FCandidateLaneSafety GripSafe = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RawBoundedWetLatM, FrenetDetail::LExec.WetLineMaxBlendRateMps,
                    Cfg.CandidateMinDoorClearanceM + 0.15, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
                bCorridorClear = GripSafe.bCorridorOpen && GripSafe.MinTtcS >= 1.25;
            }
            if (bCorridorClear)
            {
                double FinalWetTargetLatM = RawBoundedWetLatM;
                if (!LatticeMem.bWetLineLatched)
                {
                    LatticeMem.bWetLineLatched = true;
                    LatticeMem.SmoothedWetTargetLatM = RawBoundedWetLatM;
                    LatticeMem.LastWetLineLatM = RawBoundedWetLatM;
                    LatticeMem.WetLineCommittedSideSign = (RawBoundedWetLatM >= 0.0) ? +1 : -1;
                    LatticeMem.WetLineSideHoldTimerS = FrenetDetail::LExec.WetLineSideHoldCooldownS;
                }
                else
                {
                    const double TargetAlpha = SafeDt / (FrenetDetail::LExec.WetLineTargetTauS + SafeDt);
                    const double LpfTargetM = FMath::Lerp(LatticeMem.SmoothedWetTargetLatM, RawBoundedWetLatM, TargetAlpha);
                    const double MaxTargetStepM = FrenetDetail::LExec.WetLineMaxBlendRateMps * SafeDt;
                    FinalWetTargetLatM = FMath::Clamp(
                        LatticeMem.SmoothedWetTargetLatM + FMath::Clamp(LpfTargetM - LatticeMem.SmoothedWetTargetLatM, -MaxTargetStepM, MaxTargetStepM),
                        -WetScanBoundM, WetScanBoundM);
                    const int32 NewSideSign = (FinalWetTargetLatM >= 0.0) ? +1 : -1;
                    if (LatticeMem.WetLineCommittedSideSign != 0 && NewSideSign != LatticeMem.WetLineCommittedSideSign)
                    {
                        LatticeMem.WetLineSideHoldTimerS = FrenetDetail::LExec.WetLineSideHoldCooldownS;
                    }
                    LatticeMem.WetLineCommittedSideSign = NewSideSign;
                    LatticeMem.SmoothedWetTargetLatM = FinalWetTargetLatM;
                    LatticeMem.LastWetLineLatM = FinalWetTargetLatM;
                }

                FLatticeCandidate& C6Grip = Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)];
                C6Grip.Maneuver = bSprayPeekWarranted ? EManeuverType::DirtyAirEscape : EManeuverType::Clear;
                C6Grip.LaneSlot = ELaneSlot::None;
                C6Grip.TargetTrackLatM = FinalWetTargetLatM;
                C6Grip.BlendRateMps = FrenetDetail::LExec.WetLineMaxBlendRateMps;
                C6Grip.PrimaryOpponentIndex = bSprayPeekWarranted ? ClosestAhead->CarIndex : INDEX_NONE;
                C6Grip.bUseCenterlineLat = true;
                C6Grip.bValid = true;
                C6Grip.CostIntent = bSprayPeekWarranted ? (-WetGripCal::SprayPeekCostBonus * LeadSprayFactor) : 0.0;
                C6Grip.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, FinalWetTargetLatM, 0.0, BaseTransLenM);
            }
        }
        else
        {
            LatticeMem.bWetLineLatched = false;
            LatticeMem.WetLineCommittedSideSign = 0;
        }
    }
    else if (!bWetFieldActive || bInWetCornerTurnInZone)
    {
        LatticeMem.bWetLineLatched = false;
        LatticeMem.WetLineCommittedSideSign = 0;
    }

    // --- C5: DefensiveCover (D1 ProactiveOneMoveInside / D2 MidTrackSqueeze / D3 ExitProtection / D4 MirrorMgmt) ---
    // P1-02 / P1-03 / P1-04: Strictly disabled during BlueFlagYield (lapped car / quali out-lap) and CooldownCruise!
    if (!bActiveLaunchZipper && !ClosestSide && ClosestBehind && InsideSign != 0
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        int32 NumRearThreats = 0;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            if (Nb.InitialDsM < 0.0 && Nb.InitialBumperGapM >= FrenetDetail::LExec.DefRearThreatMinGapM && Nb.InitialBumperGapM <= 42.0)
                ++NumRearThreats;
        }

        // Only suppress defense if a car directly ahead (< 11 m) actually blocks our inside defensive lane!
        const bool bBlockedAheadForDefend = ClosestAhead && (BestAheadGapM < 11.0)
            && ((ClosestAhead->LateralM - Input.PlannedLineLatM) * InsideSign > 0.5
                || FMath::Abs(ClosestAhead->LateralM - Ego.LateralM) < 2.4);
        const bool bRearQuarterThreat = (Field.ClosestRearLeftIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < FrenetDetail::LExec.DefRearQuarterGuardGapM)
            || (Field.ClosestRearRightIdx != INDEX_NONE
                && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < FrenetDetail::LExec.DefRearQuarterGuardGapM);
        const bool bBrakingHardLock = (Ego.AccelMps2 < PhysConst.HardBrakeAccelMps2);
        const double C0PassScoreDef = C0 ? C0->OvertakeScore : FrenetDetail::LExec.DefDefaultPassScore;
        const double C0ExitScoreDef = C0 ? C0->ExitLeverageScore : FrenetDetail::LExec.DefDefaultExitScore;
        const double C0BrakeEnergyDef = C0 ? C0->BrakingEnergyJPerKg : 900.0;
        const double DistToBrakeDef = C0 ? C0->DistToBrakeM : 140.0;
        const double DistToEntryDef = C0 ? C0->DistToEntryM : 160.0;
        const double DistToApexDef = C0 ? C0->DistToApexM : 190.0;
        const double DistToExitDef = C0 ? C0->DistToExitM : 220.0;
        const double DefBound = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - FrenetDetail::LExec.MarginSmallM);
        // Wave 4C + Wave 2E: High-aero S-bend C5 defense initiation guard (Maggotts/Becketts, Pouhon, 130R, Ascari, Suzuka Esses):
        // Prevents leaders from INITIATING inside defense (<= 240 m before entry) into 180-285+ kph high-aero corners
        // (MinApexSpeedMps >= 36 m/s = 130 kph), while NEVER aborting an already-committed braking defense mid-zone!
        const double DefenseHighAeroMinSpeedMps = PhysConst.DefaultRefSpeedMps;
        const double DefenseHighAeroLatG        = 1.30;
        const double DefenseHighAeroInitDistM   = YellowFlagScanWindowM;
        const double DefenseHighAeroMinApexMps  = FrenetLatticeCal::Cfg.HighGCornerEntryMinSpeedMps;
        const bool bHighAeroSBendDefenseGuard = Input.bHasTrackSamples
            && (Ego.SpeedMps >= DefenseHighAeroMinSpeedMps)
            && C0 && (C0->DistToEntryM <= DefenseHighAeroInitDistM)
            && (C0->PeakAeroLatG >= DefenseHighAeroLatG)
            && (C0->MinApexSpeedMps >= DefenseHighAeroMinApexMps);

        // D3: ExitProtectionDefense & Smooth Inside-Apex Defense Blending (Item 328 Wave 3):
        // Instead of dropping C5 at DistToApex <= 28 m and snapping back across the track toward outside
        // PlannedLineLatM, blend C5 smoothly into an inside-apex cornering arc (BlendRate = 1.6 m/s)
        // from turn-in (DistToApex <= 32 m) through apex exit (DistToExit > 8 m), then unwind cleanly!
        // On tight hairpins/chicanes (bIsHairpinOrChicane), reserve geometric pure-pursuit chord clearance
        // inside CornerProtectBound so inside defense never chords across the inner kerb, and release
        // cleanly at apex on opposite-sign linked chicanes so the car threads the second half cleanly!
        const bool bTightChicaneDefense = C0 && C0->bIsHairpinOrChicane;
        const double CornerProtectBound = FMath::Max(PhysConst.SafeLatBoundFloorM, SafeHalfW - PhysConst.Quarter);
        const double TightInsideApexCapM = bTightChicaneDefense
            ? FMath::Max(1.2, CornerProtectBound - FrenetDetail::LExec.DefTightApexInsetM)
            : (CornerProtectBound - PhysConst.Quarter);
        const double RawInsideApexLat = InsideSign * FMath::Min(
            TightInsideApexCapM,
            FMath::Max(bTightChicaneDefense ? FMath::Min(Cfg.DefenseInsideApexOffsetM, TightInsideApexCapM) : Cfg.DefenseInsideApexOffsetM,
                FMath::Abs(Ego.LateralM)));
        const double InsideApexLat = FMath::Clamp(RawInsideApexLat, -CornerProtectBound, CornerProtectBound);
        const bool bAlreadyOnInside = ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= FrenetDetail::LExec.MarginWideM)
            || ((Ego.LateralM * InsideSign) >= 0.80)
            || (FMath::Abs(Ego.LateralM - InsideApexLat) < FrenetDetail::LExec.DefAlreadyInsideTolM);
        const bool bHasCommittedDefense = (Input.DefendMovesUsedThisStraight >= 1)
            || (Input.PrevExitProtectTimerS > 0.0);
        const bool bLinkedChicaneRelease = bTightChicaneDefense && Horizon.bOppositeSignLinkedHandover
            && (DistToApexDef <= 22.0);

        // Smooth inside-apex turn-in & cornering arc for ANY committed inside defender (DistToApex <= 32 m -> DistToExit > 8 m).
        const bool bSmoothInsideApexBlend = !bRearQuarterThreat && !bBlockedAheadForDefend && !bLap1ZipperFunnel
            && !bLinkedChicaneRelease
            && C0 && bHasCommittedDefense && bAlreadyOnInside
            && (BestBehindGapM >= 3.5 && BestBehindGapM <= FrenetDetail::LExec.DistLongM)
            && (DistToApexDef <= Cfg.DefenseApexBlendStartDistM)
            && (DistToExitDef > Cfg.DefenseApexReleaseExitDistM);
        const bool bCanD3 = !bRearQuarterThreat && !bBlockedAheadForDefend && !bLap1ZipperFunnel
            && !bLinkedChicaneRelease
            && BestBehindGapM >= FrenetDetail::LExec.DefD3MinGapM && BestBehindGapM < FrenetDetail::LExec.DefD3MaxGapM
            && C0 && (C0ExitScoreDef >= FrenetDetail::LExec.DefD3MinExitScore || (C0BrakeEnergyDef >= 550.0 && Input.DefendMovesUsedThisStraight >= 1))
            && DistToEntryDef <= 75.0 && DistToExitDef > Cfg.DefenseApexReleaseExitDistM
            && bHasCommittedDefense
            && (!bBrakingHardLock || bAlreadyOnInside);
        // FIA-Legal Straight-Line Braking Hold: while braking BEFORE turn-in (DistToApexDef > 32 m),
        // hold straight on the committed inside corridor (DeltaLat == 0.0 -> 100% FIA legal!),
        // handing off seamlessly into bSmoothInsideApexBlend at DistToApexDef <= 32 m with ZERO snap-back!
        const bool bHoldCommittedDefenseInBrake = bBrakingHardLock
            && !bRearQuarterThreat && !bLap1ZipperFunnel
            && (Input.DefendMovesUsedThisStraight >= 1)
            && ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 1.00)
            && (BestBehindGapM >= 3.5 && BestBehindGapM <= FrenetDetail::LExec.DistLongM)
            && C0 && (DistToApexDef > Cfg.DefenseApexBlendStartDistM) && (DistToBrakeDef <= 125.0);
        // Adaptive kinematic defense awareness window [22.0, 38.0] m matching attacker braking/tow kinematics.
        const double DefBaseDecel = (Input.TrackPreview && Input.TrackPreview->VehicleCapability.bValid)
            ? Input.TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2 : Cfg.CbfFallbackBrakeDecelMps2;
        const double DefApexV = (C0 && C0->bValid && DistToBrakeDef <= 185.0) ? C0->MinApexSpeedMps : ClosestBehind->SpeedMps;
        const double RearClosingEstMps = FMath::Max(0.0, ClosestBehind->SpeedMps - Ego.SpeedMps);
        const double RearWakeEst = FTourAISpatialField::ComputeWakeFactor(
            BestBehindGapM, FMath::Abs(ClosestBehind->LateralM - Ego.LateralM), ClosestBehind->SpeedMps, Ego.HalfWidthM);
        const double RawAdaptiveDefendRangeM = ComputeAdaptiveAttackEvalRangeM(
            ClosestBehind->SpeedMps, DefApexV, DefBaseDecel, DefBaseDecel,
            RearClosingEstMps, RearWakeEst, FrenetDetail::LExec.UtilityBaseInside, 0.0);
        const double AdaptiveDefendRangeM = (Input.LapCount >= 1)
            ? FMath::Clamp(RawAdaptiveDefendRangeM, 22.0, 36.0)
            : 32.0;
        if (bSmoothInsideApexBlend)
        {
            const double ApexBlendW = 1.0 - SmoothStepRange(FrenetDetail::LExec.DefApexBlendStartDistM, Cfg.DefenseApexBlendStartDistM, DistToApexDef);
            const double BlendedApexLat = FMath::Clamp(
                FMath::Lerp(Ego.LateralM, InsideApexLat, FMath::Max(PhysConst.Quarter, ApexBlendW)),
                -CornerProtectBound, CornerProtectBound);
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = EManeuverType::ExitProtectionDefense;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = BlendedApexLat;
            C5.BlendRateMps = Cfg.DefenseApexBlendRateMps; // Smooth 1.6 m/s inside-apex arc, zero cross-track snap!
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(BlendedApexLat - Input.PlannedLineLatM);
            C5.bUseCenterlineLat = true;
            C5.bValid = true;
            C5.CostIntent = -FrenetDetail::LExec.UtilityStrongBias;
            C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, BlendedApexLat, 0.0, BaseTransLenM);
        }
        else if (bCanD3)
        {
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = EManeuverType::ExitProtectionDefense;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = bBrakingHardLock
                ? FMath::Clamp(Ego.LateralM, -CornerProtectBound, CornerProtectBound) : InsideApexLat;
            C5.BlendRateMps = bBrakingHardLock ? 0.0 : Cfg.DefenseApexBlendRateMps;
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(C5.TargetTrackLatM - Input.PlannedLineLatM);
            C5.bUseCenterlineLat = true;
            C5.bValid = true;
            C5.CostIntent = -1.10;
            C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C5.TargetTrackLatM, 0.0, BaseTransLenM);
        }
        else if (bHoldCommittedDefenseInBrake)
        {
            const double HeldLat = FMath::Clamp(Ego.LateralM, -DefBound, DefBound);
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = IsDefensivePlay(Input.PrevActiveManeuver)
                ? Input.PrevActiveManeuver : EManeuverType::ProactiveOneMoveInside;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = HeldLat;
            C5.BlendRateMps = 0.0; // Strictly straight-line hold under braking (0.0 m lateral move -> 100% FIA legal!)
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(HeldLat - Input.PlannedLineLatM);
            C5.bUseCenterlineLat = true;
            C5.bValid = true;
            C5.CostIntent = -FrenetDetail::LExec.UtilityCommitBias;
            C5.Poly = FQuinticLateralPoly::Solve(N0, 0.0, 0.0, HeldLat, 0.0, BaseTransLenM);
        }
        else if (!bBrakingHardLock && !bRearQuarterThreat && !bBlockedAheadForDefend
            && !bLap1ZipperFunnel && !bLap1HairpinSurvival && !Horizon.bHighSpeedSweeperAhead
            && !bHighAeroSBendDefenseGuard
            && BestBehindGapM >= FrenetDetail::LExec.DefRearThreatMinGapM && BestBehindGapM <= AdaptiveDefendRangeM && Ego.AccelMps2 > -1.0
            && Input.NearCurvAbs < FrenetDetail::LExec.CurvMidBandInvM)
        {
            const double BehindDs = BestBehindGapM + Ego.EffectiveRearOverhangM() + ClosestBehind->EffectiveFrontOverhangM();
            const double BehindPhaseS = FMath::Clamp(BehindDs / FMath::Max(ClosestBehind->SpeedMps, FrenetDetail::LExec.DefBehindPhaseMinSpeedMps), 0.0, FrenetDetail::LExec.DefBehindPhaseMaxS);
            const double EgoAccelClamped = FMath::Clamp(Ego.AccelMps2, -PhysConst.DefaultLatAccelMps2, PhysConst.MaxAccelClampMps2);
            const double RawClosingMps = ClosestBehind->SpeedMps - Ego.SpeedMps;
            const double TrueClosingMps = RawClosingMps + EgoAccelClamped * BehindPhaseS;
            const bool bChallengerInTow = (BestBehindGapM < 26.0)
                && (FMath::Abs(ClosestBehind->LateralM - Ego.LateralM) < FrenetDetail::LExec.DefChallengerTowMaxDnM)
                && (Ego.SpeedMps > 32.0);
            const bool bApproachingPassZone = ((C0PassScoreDef >= FrenetDetail::LExec.DefPassZoneMinScore || C0BrakeEnergyDef >= 420.0)
                    && DistToBrakeDef >= FrenetDetail::LExec.DefPassZoneMinDistM && DistToBrakeDef <= 340.0)
                || (!Input.bHasTrackSamples && AbsUpcomingK < FrenetDetail::LExec.CurvMidBandInvM);
            const bool bThreatened = bApproachingPassZone
                && ((RawClosingMps > PhysConst.Quarter && TrueClosingMps > FrenetDetail::LExec.DefClosingTrueMinMps)
                    || (bChallengerInTow && BestBehindGapM < 22.0 && RawClosingMps > 0.02)
                    || (BestBehindGapM < FrenetDetail::LExec.DefCloseGapThreshM && RawClosingMps > -FrenetDetail::LExec.DefCloseGapClosingFloorMps));

            Out.bThreatenedDefenseApproach = bThreatened;
            if (bThreatened || Input.PrevDefendHoldTimerS > 0.0)
            {
                const bool bCanUseSingleMove = (Input.DefendMovesUsedThisStraight == 0) || (Input.PrevDefendHoldTimerS > 0.0);
                if (!bCanUseSingleMove)
                {
                    Out.FiaMaskFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
                }
                else
                {
                    const double BaseDefend = FMath::Max(Input.DefenseAssertiveness, Input.DriverDNA.DefenseCommitment);
                    const double DefenseTierScale = (Input.DifficultyTier >= 2) ? 1.0
                        : ((Input.DifficultyTier == 1) ? Cfg.MediumDefenseAssertivenessScale : Cfg.LowDefenseAssertivenessScale);
                    const double EffDefend = FMath::Clamp(BaseDefend * Horizon.DefenseAssertivenessScale * DefenseTierScale, FrenetDetail::LExec.DefMinEffScale, 1.0);
                    EManeuverType DefPlay = Input.PrevActiveManeuver;
                    double ShiftM = Input.PrevDefendShiftM;

                    if (Input.PrevDefendHoldTimerS <= 0.0)
                    {
                        // Full unmistakably visible inside defensive shift (2.5-4.0 m) crossing cleanly
                        // onto the inside half of the track while strictly leaving >= 1 car width outside!
                        // On tight hairpins/chicanes (bTightChicaneDefense), respect chord-safe InsideApexCapM
                        // so straight-line inside defense never puts inner wheels across the chicane kerb.
                        const double InsideAnchorCapM = bTightChicaneDefense
                            ? TightInsideApexCapM : FMath::Max(0.8, DefBound - FrenetDetail::LExec.DefAnchorExtraInsetM);
                        const double InsideAnchorLat = InsideSign * InsideAnchorCapM;
                        const double AvailShiftM = FMath::Max(1.60, (InsideAnchorLat - Input.PlannedLineLatM) * InsideSign);
                        if (NumRearThreats >= 2 && BestBehindGapM <= 26.0)
                        {
                            DefPlay = EManeuverType::MultiCarMirrorManagement;
                            ShiftM = InsideSign * FMath::Min(AvailShiftM, FMath::Clamp(2.20 + FrenetDetail::LExec.DefMirrorShiftScaleM * EffDefend, 2.10, 3.25));
                        }
                        else if (C0ExitScoreDef >= FrenetDetail::LExec.DefMidSqueezeMinExitScore && RawClosingMps < FrenetDetail::LExec.DefMidSqueezeMaxClosingMps && BestBehindGapM >= 10.5
                            && Input.DriverDNA.DefenseCommitment < FrenetDetail::LExec.DefMidSqueezeMaxCommit)
                        {
                            DefPlay = EManeuverType::MidTrackSqueeze;
                            ShiftM = InsideSign * FMath::Min(AvailShiftM, FMath::Clamp(2.05 + FrenetDetail::LExec.DefMidSqueezeShiftScaleM * EffDefend, 2.00, 3.10));
                        }
                        else
                        {
                            DefPlay = EManeuverType::ProactiveOneMoveInside;
                            ShiftM = InsideSign * FMath::Min(AvailShiftM, FMath::Clamp(2.35 + FrenetDetail::LExec.DefProactiveShiftScaleM * EffDefend, 2.35, 3.55));
                        }
                    }
                    else if (!IsDefensivePlay(DefPlay))
                    {
                        DefPlay = EManeuverType::ProactiveOneMoveInside;
                    }

                    const double TargetLat = FMath::Clamp(Input.PlannedLineLatM + ShiftM, -DefBound, DefBound);
                    FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
                    C5.Maneuver = DefPlay;
                    C5.LaneSlot = (DefPlay == EManeuverType::ProactiveOneMoveInside) ? ELaneSlot::Inside : ELaneSlot::Middle;
                    C5.TargetTrackLatM = TargetLat;
                    C5.BlendRateMps = 2.9;
                    C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
                    C5.DefendShiftAppliedM = FMath::Abs(TargetLat - Input.PlannedLineLatM);
                    C5.bUseCenterlineLat = true;
                    C5.bValid = true;
                    C5.CostIntent = -FrenetDetail::LExec.UtilityCommitBias;
                    C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, TargetLat, 0.0, BaseTransLenM);
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. Pre-Selection FIA Candidate Masking (Corner-Safe No Moving Under Braking, 1-Car-Width)
    // -------------------------------------------------------------------------
    const double FiaDistToEntryM = C0 ? C0->DistToEntryM : PhysConst.LargeDistM;
    const bool bBeforeCornerTurnIn = (Input.NearCurvAbs < Cfg.FiaRule1MaxStraightCurvInvM)
        && (FiaDistToEntryM > Cfg.FiaRule1MinDistToEntryM);
    const bool bInStraightBrakeZone = bBeforeCornerTurnIn
        && (Ego.AccelMps2 < Cfg.FiaRule1HardBrakeAccelMps2);
    const double CurOffFromPlanM = FMath::Abs(Ego.LateralM - Input.PlannedLineLatM);
    int32 NumSurvivingNonFallback = 0;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked || CIdx == int32(ELatticeCandidateId::HoldCurrentCorridor)) continue;

        // FIA Rule 1 (Wave 1 Item 326): Mask reactive defensive/off-line lateral moves toward a rear rival
        // STRICTLY in straight-line braking zones BEFORE corner turn-in (|K_near| < 0.0042 && DistToEntryM > 14 m).
        // Offensive overtaking plays against a car ahead (C1/C2/C7), CleanAirWakeEscape (C6), apex turn-in,
        // and holding an established straight line are NEVER flagged as defensive moving under braking!
        const bool bIsOffensiveOrCleanAir = IsOffensivePlay(Cand.Maneuver)
            || (Cand.Maneuver == EManeuverType::DirtyAirEscape)
            || (Cand.Maneuver == EManeuverType::StrategicYield);
        const double CandDeltaLat = Cand.TargetTrackLatM - Ego.LateralM;
        const bool bIsStraightLineHold = (FMath::Abs(CandDeltaLat) <= Cfg.FiaRule1StraightHoldTolM)
            || (Cand.BlendRateMps <= Cfg.FiaRule1StraightHoldBlendRateMps);
        const bool bDefBrk = bBeforeCornerTurnIn
            && (Ego.AccelMps2 < Cfg.FiaRule1DefendBrakeAccelMps2)
            && IsDefensivePlay(Cand.Maneuver)
            && (Cand.Maneuver != EManeuverType::ExitProtectionDefense)
            && !bIsStraightLineHold;
        if (!bIsOffensiveOrCleanAir && !bIsStraightLineHold && (bInStraightBrakeZone || bDefBrk))
        {
            const double CandOffFromPlanM = FMath::Abs(Cand.TargetTrackLatM - Input.PlannedLineLatM);
            const bool bMovingAwayFromPlan = (CandOffFromPlanM > Cfg.FiaRule1MinOffLineOffsetM)
                && (CandOffFromPlanM > CurOffFromPlanM + Cfg.FiaRule1MoveAwayFromPlanTolM);
            for (int32 I = 0; I < Field.NumNeighbors; ++I)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[I];
                if (Nb.InitialDsM >= 0.0 || Nb.InitialBumperGapM > Cfg.FiaRule1RearRivalMaxGapM) continue;
                const bool bTowardRear = (CandDeltaLat * Nb.InitialDnM > 0.0)
                    && (FMath::Abs(CandDeltaLat) > Cfg.FiaRule1MinMoveTowardRivalM);
                if (bDefBrk || (bInStraightBrakeZone && bTowardRear && bMovingAwayFromPlan && !Out.bSideBySide && !Out.bInLaunchZipper))
                {
                    Cand.bMasked = true;
                    Cand.FiaBlockFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                    Out.FiaMaskFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                    break;
                }
            }
        }
        if (Cand.bValid && !Cand.bMasked)
        {
            ++NumSurvivingNonFallback;
        }
    }
    // Activate C8 HoldCurrentCorridor ONLY when every normal candidate was FIA-masked (guarantees always-feasible fallback
    // without ever competing against C0 NominalRacingLine during routine drafting or cornering!).
    if (NumSurvivingNonFallback == 0)
    {
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bValid = true;
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bMasked = false;
    }

    // -------------------------------------------------------------------------
    // 5. Evaluate Single Dimensionless Physical Cost Function J(T) Across All Valid Candidates
    // -------------------------------------------------------------------------
    // Precompute wet track-edge wetness ONCE per 8 horizon nodes (0 heap alloc, saves ~48 SampleFast/tick)
    // and cache C0 NominalRacingLine wet grip samples for reuse by nearby candidates.
    TStaticArray<double, LatticeHorizonNodes> NodeEdgeWetL;
    TStaticArray<double, LatticeHorizonNodes> NodeEdgeWetR;
    TStaticArray<double, LatticeHorizonNodes> C0WetLatM;
    TStaticArray<double, LatticeHorizonNodes> C0WetEffMu;
    bool bHasC0WetCache = false;
    if (bWetFieldActive)
    {
        for (int32 K = 0; K < LatticeHorizonNodes; ++K)
        {
            const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
            NodeEdgeWetL[K] = WetField->QuerySurfaceWetnessAndGrip(RN.StationM, -(RN.HalfWidthM - 0.10), RN.HalfWidthM).WetnessFrac;
            NodeEdgeWetR[K] = WetField->QuerySurfaceWetnessAndGrip(RN.StationM, +(RN.HalfWidthM - 0.10), RN.HalfWidthM).WetnessFrac;
            C0WetLatM[K] = 0.0;
            C0WetEffMu[K] = 1.0;
        }
    }

    double MinHorizonTimeS = PhysConst.HugeCost;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;

        double TravelTimeS = 0.0;
        double PrevDs = 0.0;
        double JerkCostSum = 0.0;
        double EdgeCostSum = 0.0;
        double MaxCarPenalty = 0.0;
        double MinCarClear = PhysConst.LargeClearanceM;
        double MinCandTtc = PhysConst.LargeTimeS;
        double WorstEdge = PhysConst.LargeClearanceM;
        double ExitSpeedMps = SafeSpeedMps;
        const bool bIsNominalLine = (Cand.Id == ELatticeCandidateId::NominalRacingLine);

        for (int32 K = 0; K < LatticeHorizonNodes; ++K)
        {
            const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
            const double Ds = RN.DsM;
            const double StepDs = FMath::Max(0.5, Ds - PrevDs);
            PrevDs = Ds;

            const double LatK = Cand.Poly.EvalPos(Ds);
            const double CurvLatK = Cand.Poly.EvalCurv(Ds);
            const double JerkLatK = Cand.Poly.EvalThirdDeriv(Ds) * SafeSpeedMps * SafeSpeedMps * SafeSpeedMps;

            // (A) C^2 Lateral Jerk Smoothness term.
            const double NormJerk = JerkLatK / Cfg.RefLateralJerkMps3;
            JerkCostSum += FMath::Min(9.0, NormJerk * NormJerk);

            // (B) Strict FIA Track-Edge Margin term (off-line candidates only when dry; wet widens edge margin
            //     0.22 m -> 0.55-0.75 m on slippery wet painted lines/kerbs across all candidates!).
            double EdgeLegalMarginM = FrenetDetail::LExec.EdgeCostLegalMarginM;
            double EdgeWetK = 0.0;
            if (bWetFieldActive)
            {
                EdgeWetK = (LatK >= 0.0) ? NodeEdgeWetR[K] : NodeEdgeWetL[K];
                EdgeLegalMarginM = FMath::Lerp(
                    WetGripCal::WetEdgeMarginDryM, WetGripCal::WetEdgeMarginFullWetM,
                    FMath::Clamp(EdgeWetK, 0.0, 1.0));
            }
            const double LegalHalf = FMath::Max(1.0, RN.HalfWidthM - Ego.HalfWidthM - EdgeLegalMarginM);
            const double EdgeMarginK = LegalHalf - FMath::Abs(LatK);
            WorstEdge = FMath::Min(WorstEdge, EdgeMarginK);
            if (!bIsNominalLine || (bWetFieldActive && EdgeWetK > 0.15))
            {
                const double EdgeBandM = FrenetDetail::LExec.EdgeCostBandWidthFrac * (2.0 * Ego.HalfWidthM);
                if (EdgeMarginK < EdgeBandM)
                {
                    const double Ratio = FMath::Clamp(1.0 - EdgeMarginK / EdgeBandM, 0.0, FrenetDetail::LExec.EdgeCostRatioCap);
                    EdgeCostSum += Ratio * Ratio;
                }
            }

            // (C) True Traffic-Blocked Time-Progress Speed V_free vs V_blocked (Item 328 Wave 3)
            //     + Wave 2B local mu_eff(s_k, d_k, v) minus split-mu penalty across all 8 lookahead nodes!
            const double Denom = FMath::Max(FrenetDetail::LExec.RoadMetricDenomFloor, 1.0 - RN.SignedCurvInvM * LatK);
            const double EffK = FMath::Abs((RN.SignedCurvInvM + CurvLatK) / Denom);
            const double BaseK = FMath::Abs(RN.SignedCurvInvM);
            double NodeSpeedMps = RN.RefSpeedMps;
            if (BaseK > FrenetDetail::LExec.CurvLowBandInvM && EffK > BaseK * 1.03)
            {
                NodeSpeedMps *= FMath::Clamp(FMath::Sqrt(BaseK / EffK), 0.78, 1.0);
            }
            if (bWetFieldActive)
            {
                double EffMuNode = 1.0;
                if (!bIsNominalLine && bHasC0WetCache && FMath::Abs(LatK - C0WetLatM[K]) <= 0.15)
                {
                    EffMuNode = C0WetEffMu[K];
                }
                else
                {
                    const FWheelTrackWetGripSample WetNode = WetGripCal::SampleWheelTracks(
                        *WetField, RN.StationM, LatK, WetHalfTrackM, RN.HalfWidthM,
                        FMath::Max(12.0, NodeSpeedMps), WetDryMu, WetWetMu,
                        WetNomLoadN, WetTireWidthM, WetDrainSpec, bWetPlanBaked,
                        -1.0, -1.0, /*bComputeWaterDrag=*/false);
                    EffMuNode = FMath::Clamp(
                        WetNode.MuEffMean - WetGripCal::LatticeSplitMuPenaltyWeight * WetNode.AbsSplitMu, 0.14, 1.25);
                    if (bIsNominalLine)
                    {
                        C0WetLatM[K] = LatK;
                        C0WetEffMu[K] = EffMuNode;
                    }
                }
                NodeSpeedMps *= FMath::Clamp(FMath::Sqrt(EffMuNode), 0.42, 1.12);
            }
            if (BaseK < PhysConst.CurvGentleInvM)
            {
                const double TowDecay = 1.0 - SmoothStepRange(1.2, FrenetDetail::LExec.TowDecayEndTimeS, RN.TimeS);
                const bool bEarlyPullOutWakeLoss = !bIsNominalLine
                    && (Cand.Id == ELatticeCandidateId::InsideAttack || Cand.Id == ELatticeCandidateId::OutsideSweep)
                    && (Cand.Maneuver != EManeuverType::DummyFeint)
                    && (ActiveTowStayW > 1.e-4);
                const double WakeRetainScale = bEarlyPullOutWakeLoss
                    ? (1.0 - ActiveTowStayW * Cfg.TowStayPullOutWakeLossFrac) : 1.0;
                const double DeltaVTowMps = ComputedAeroDraft * Cfg.SlipstreamFreeSpeedMaxGainMps * TowDecay * WakeRetainScale
                    + FMath::Clamp(Ego.SpeedMps - RN.RefSpeedMps, 0.0, FrenetDetail::LExec.OverspeedBonusCapMps) * (1.0 - SmoothStepRange(0.5, FrenetDetail::LExec.OverspeedFadeEndTimeS, RN.TimeS));
                NodeSpeedMps += DeltaVTowMps;
            }

            // (D) Multi-car predicted clearance & inline traffic blockage over FSpatialField rollout!
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (FMath::Abs(Nb.InitialDsM) > 65.0) continue;
                const FPredictedTrajectoryPoint& Pt = Nb.Steps[RN.PredStepIdx];
                const double DsAtK = FTourAISpatialField::WrapStationDeltaM(RN.StationM, Pt.StationM, TrackLenM);
                const double CombLen = CombinedLongitudinalExtentM(
                    Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                    Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), DsAtK);
                const double CombW = Ego.HalfWidthM + Nb.HalfWidthM;
                const double AbsDnK = FMath::Abs(Pt.LateralM - LatK);

                // Inline blockage ahead slows blocked lane's traversal speed to V_blocked = min(V_free_tow, V_lead),
                // comparing against ego's potential tow-assisted free speed with 0.15 m/s threshold (Item 351 Wave 2)
                // so identical single-spec cars carrying slipstream generate genuine C0 blocking CostTime > 0!
                const double BlockRangeM = (BaseK < PhysConst.CurvGentleInvM) ? Cfg.TrafficBlockLookaheadM : Cfg.TrafficBlockCornerLookM;
                const bool bAheadInBlockBand = (DsAtK > CombLen * 0.4 && DsAtK < BlockRangeM)
                    || (Nb.InitialDsM > 0.0 && Nb.InitialBumperGapM < BlockRangeM
                        && DsAtK > -CombLen && DsAtK <= CombLen * 0.4);
                const bool bSwitchbackTargetCutUnder = (Cand.Id == ELatticeCandidateId::SwitchbackCutback)
                    && !Out.bGracefulTurnInAbort
                    && Horizon.bLeadDefendingInside
                    && (Nb.CarIndex == Cand.PrimaryOpponentIndex)
                    && (RN.TimeS >= Cfg.SwitchbackExitGainStartTimeS);
                if (bAheadInBlockBand && !bSwitchbackTargetCutUnder && AbsDnK < CombW + Cfg.TrafficBlockLatPadM
                    && Pt.SpeedMps < NodeSpeedMps - Cfg.TrafficBlockSpeedThreshMps)
                {
                    const double BlockW = 1.0 - SmoothStepRange(CombW + FrenetDetail::LExec.MarginSmallM, CombW + Cfg.TrafficBlockLatPadM, AbsDnK);
                    const double CappedV = FMath::Lerp(NodeSpeedMps, FMath::Min(NodeSpeedMps, Pt.SpeedMps), BlockW);
                    NodeSpeedMps = FMath::Min(NodeSpeedMps, CappedV);
                }

                // Side-by-side / lateral overlap clearance barrier:
                // - Longitudinal drafting on C0 is handled by Layer 2 continuous follower (never a fake +20 collision!).
                // - Offensive passing plays (C1/C2/C7) already validated clearance via EvaluateCandidateLane(..., IgnoreTarget),
                //   so ignore TargetCar's speculative late-horizon drift back toward PlanLat (while strictly enforcing full
                //   clearance against all OTHER cars in the pack + Hard CBF!).
                const bool bLongitudinalDraftOnC0 = bIsNominalLine && !Nb.bLongitudinalOverlapNow && (Nb.InitialDsM > CombLen * 0.8);
                const bool bPassTargetValidated = IsOffensivePlay(Cand.Maneuver)
                    && (Cand.Maneuver != EManeuverType::SustainedSideBySide)
                    && (Nb.CarIndex == Cand.PrimaryOpponentIndex);
                if (!bLongitudinalDraftOnC0 && !bPassTargetValidated && FMath::Abs(DsAtK) < CombLen + 1.4)
                {
                    const double DoorGap = AbsDnK - CombW;
                    MinCarClear = FMath::Min(MinCarClear, DoorGap);
                    if (DoorGap < Cfg.FiaMandatoryDoorMarginM)
                    {
                        const double Pen = FMath::Clamp((Cfg.FiaMandatoryDoorMarginM - DoorGap) / Cfg.FiaMandatoryDoorMarginM, 0.0, FrenetDetail::LExec.DoorCostPenCap);
                        MaxCarPenalty = FMath::Max(MaxCarPenalty, Pen * Pen * 2.0);
                    }
                }
                else if (DsAtK > 0.0 && AbsDnK < CombW + FrenetDetail::LExec.MarginDoorM && Ego.SpeedMps > Pt.SpeedMps + 0.3)
                {
                    const double GapK = FMath::Max(0.1, DsAtK - CombLen);
                    MinCandTtc = FMath::Min(MinCandTtc, GapK / (Ego.SpeedMps - Pt.SpeedMps));
                }
            }

            // Genuine C7 Over-Under switchback & Wave 3 Proactive V-Line post-apex exit traction advantage
            // (reflects physical cleaner entry aero + squared-off straighter exit radius onto following straight).
            const bool bSwitchbackExitBoost = (Cand.Id == ELatticeCandidateId::SwitchbackCutback)
                && !Out.bGracefulTurnInAbort
                && (RN.TimeS >= Cfg.SwitchbackExitGainStartTimeS)
                && ((Horizon.bLeadDefendingInside && BestAheadGapM <= Cfg.SwitchbackDefendMaxGapM)
                    || Horizon.bProactiveVLineSetupActive
                    || (LatticeMem.ProactiveVLineExitLatchS > 0.0));
            if (bSwitchbackExitBoost)
            {
                const double ExitGainW = SmoothStepRange(Cfg.SwitchbackExitGainStartTimeS, 2.0, RN.TimeS);
                const double ModeScale = Horizon.bLeadDefendingInside ? 1.0 : FrenetDetail::LExec.UtilityBaseInside;
                NodeSpeedMps += Cfg.SwitchbackExitSpeedGainMps * ModeScale * ExitGainW;
            }

            NodeSpeedMps = FMath::Max(FrenetDetail::LExec.SpeedFloorMps, NodeSpeedMps);
            TravelTimeS += StepDs / NodeSpeedMps;
            ExitSpeedMps = NodeSpeedMps;
        }
        if (bIsNominalLine && bWetFieldActive)
        {
            bHasC0WetCache = true;
        }

        // Braking-zone out-braking time gain DeltaT_brake for late-brakers in open passing lanes (C1/C2).
        // Inside the pull-out window with close gap <= 14 m ahead of a real braking zone (< 144 kph apex
        // or >= 350 J/kg braking energy), elevate out-braking gain up to 0.26 s (Item 351 Wave 2).
        const bool bRealBrakingZone = C0
            && (C0->MinApexSpeedMps < Cfg.OutBrakeRealZoneMaxApexMps || C0->BrakingEnergyJPerKg >= Cfg.OutBrakeRealZoneMinEnergyJ);
        if ((Cand.Id == ELatticeCandidateId::InsideAttack || Cand.Id == ELatticeCandidateId::OutsideSweep)
            && ClosestAhead && AheadPred && C0 && bRealBrakingZone && C0->DistToBrakeM <= FrenetDetail::LExec.DistFarM && C0->DistToBrakeM > -35.0)
        {
            const bool bLeadBrkNow = (AheadPred->FilteredAccelMps2 < PhysConst.HardBrakeAccelMps2);
            const bool bClosePullOutBrakeWindow = (BestAheadGapM <= Cfg.OutBrakePullOutMaxGapM) && Horizon.bInPullOutWindow;
            const double EffMaxOutBrakeS = bClosePullOutBrakeWindow ? Cfg.OutBrakeTimeGainMaxS : Cfg.OutBrakeTimeGainBaseS;
            const double BrakeAdv = FMath::Clamp(
                (Input.DriverDNA.BrakeAggression - FrenetDetail::LExec.OutBrakeAggRef) * 1.4
                + (bLeadBrkNow ? FrenetDetail::LExec.OutBrakeLeadBonus : 0.0)
                + (bClosePullOutBrakeWindow ? Cfg.OutBrakePullOutBaseAdv : 0.0), 0.0, 1.0);
            const double GapGainCeilM = (Input.LapCount >= 1) ? Cfg.AdaptiveAttackRangeMaxM : 24.0;
            const double GapGainW = 1.0 - SmoothStepRange(FrenetDetail::LExec.OutBrakeGapRampStartM, GapGainCeilM, BestAheadGapM);
            const double DeltaTBrakeS = EffMaxOutBrakeS * BrakeAdv * GapGainW;
            TravelTimeS = FMath::Max(0.1, TravelTimeS - DeltaTBrakeS);
        }

        Cand.HorizonTimeS = TravelTimeS;
        Cand.PredictedExitSpeedMps = ExitSpeedMps;
        Cand.CostSmooth = JerkCostSum / double(LatticeHorizonNodes);
        Cand.CostEdge = EdgeCostSum / double(LatticeHorizonNodes);
        Cand.CostCar = MaxCarPenalty;
        Cand.MinCarClearanceM = MinCarClear;
        Cand.MinTtcS = MinCandTtc;
        Cand.WorstEdgeMarginM = WorstEdge;
        Cand.CostHysteresis = (Cand.Id == LatticeMem.LastWinner) ? -1.0 : 0.0;
        MinHorizonTimeS = FMath::Min(MinHorizonTimeS, TravelTimeS);
    }

    // Normalize CostTime as seconds lost over the 3.0 s horizon (so +0.18 s gain * WeightTimeProgress 2.40 = +0.432)
    // and pick minimum J(T).
    int32 BestIdx = int32(ELatticeCandidateId::HoldCurrentCorridor);
    double BestCost = PhysConst.HugeCost;

    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;

        Cand.CostTime = FMath::Clamp(Cand.HorizonTimeS - MinHorizonTimeS, 0.0, 2.0);
        // Subtle exit-speed gain bonus breaking straight/corner exit deadlocks.
        const double ExitGainBonus = FMath::Clamp((Cand.PredictedExitSpeedMps - SafeSpeedMps) / FrenetDetail::LExec.ExitGainSpeedScaleMps, -FrenetDetail::LExec.ExitGainBonusCap, FrenetDetail::LExec.ExitGainBonusCap);

        Cand.TotalCost = Cfg.WeightTimeProgress * (Cand.CostTime - ExitGainBonus)
            + Cfg.WeightSmoothness * Cand.CostSmooth
            + Cfg.WeightEdgeMargin * Cand.CostEdge
            + Cfg.WeightCarClearance * Cand.CostCar
            + Cfg.WeightIntentDNA * Cand.CostIntent
            + Cfg.WeightHysteresis * Cand.CostHysteresis;

        if (Cand.TotalCost < BestCost)
        {
            BestCost = Cand.TotalCost;
            BestIdx = CIdx;
        }
    }

    // WP4: Non-emergency 0.50 s minimum dwell preventing multi-car lattice candidate chatter
    // (C0/C1/C2/C5/C6 rapid ping-pong), with immediate unconditional bypass for any safety event!
    const int32 PrevWinnerIdx = int32(LatticeMem.LastWinner);
    if (BestIdx != PrevWinnerIdx
        && PrevWinnerIdx >= 0 && PrevWinnerIdx < MaxLatticeCandidates
        && LatticeMem.LastWinnerDwellS < FrenetDetail::LExec.NonEmergencyDwellS)
    {
        const FLatticeCandidate& PrevCand = Out.Candidates[PrevWinnerIdx];
        const FLatticeCandidate& NewCand = Out.Candidates[BestIdx];
        const bool bSafetyDwellBypass = Out.bSideBySide
            || Out.bInLaunchZipper
            || Out.bTriggered3WideLift
            || Out.bGracefulTurnInAbort
            || Field.bYellowFlagAhead
            || Input.bBlueFlagYieldActive
            || (Field.MinOverallTtcS < FrenetDetail::LExec.DwellBypassTtcS)
            || (PrevCand.MinTtcS < FrenetDetail::LExec.DwellBypassTtcS)
            || (PrevCand.MinCarClearanceM < Cfg.FiaMandatoryDoorMarginM)
            || (PrevCand.WorstEdgeMarginM < PhysConst.Quarter)
            || (NewCand.Maneuver == EManeuverType::SafeRejoin)
            || (NewCand.Maneuver == EManeuverType::StrategicYield)
            || ((PrevCand.TotalCost - BestCost) > FrenetDetail::LExec.DwellBypassCostDelta);
        if (PrevCand.bValid && !PrevCand.bMasked && !bSafetyDwellBypass)
        {
            BestIdx = PrevWinnerIdx;
            BestCost = PrevCand.TotalCost;
        }
    }

    // Populate winning trajectory output & update C^2 continuity memory.
    const FLatticeCandidate& Win = Out.Candidates[BestIdx];
    const double StepDsM = FMath::Max(PhysConst.Quarter, SafeSpeedMps * SafeDt);
    Out.WinnerIndex = BestIdx;
    Out.WinnerId = Win.Id;
    Out.Maneuver = Win.Maneuver;
    Out.LaneSlot = Win.LaneSlot;
    Out.TargetTrackLatM = Win.TargetTrackLatM;
    Out.WinningPoly = Win.Poly;
    Out.NextTickLatM = Win.Poly.EvalPos(StepDsM);
    Out.NextTickSlope = Win.Poly.EvalSlope(StepDsM);
    Out.NextTickCurvInvM = FMath::Clamp(Win.Poly.EvalCurv(StepDsM), -FrenetDetail::LExec.HorizonCurvClamp, FrenetDetail::LExec.HorizonCurvClamp);
    // Expose active C^2 quintic polynomial directly for execution whenever running a non-nominal
    // corridor/maneuver or smoothly transitioning back onto C0 from off-line (strictly false on
    // clean-air zero-offset C0 so solo lap times remain bit-identical).
    Out.bHasQuinticPoly = Win.bUseCenterlineLat
        || (Win.Id != ELatticeCandidateId::NominalRacingLine)
        || (FMath::Abs(Ego.LateralM - Input.PlannedLineLatM) > 0.08);
    Out.BlendRateMps = Win.BlendRateMps;
    Out.UtilityScore = -Win.CostIntent;
    Out.DefendShiftAppliedM = Win.DefendShiftAppliedM;
    Out.PassSign = Win.PassSign;
    Out.PrimaryOpponentIndex = Win.PrimaryOpponentIndex;
    Out.bUseCenterlineLat = Win.bUseCenterlineLat;
    Out.bCutbackSetupCap = Win.bCutbackSetupCap;
    Out.bCommittedHold = (Input.PrevAttackCommitTimerS > 0.0)
        && !Out.bGracefulTurnInAbort
        && (Win.Id == ELatticeCandidateId::InsideAttack || Win.Id == ELatticeCandidateId::OutsideSweep)
        && (Win.PassSign == Input.PrevCommittedPassSign);
    Out.bActive = (Win.Id != ELatticeCandidateId::NominalRacingLine)
        || (Win.Maneuver != EManeuverType::Clear);

    if (Win.Id != LatticeMem.LastWinner)
    {
        LatticeMem.LastWinnerDwellS = 0.0;
    }
    LatticeMem.LastWinner = Win.Id;
    LatticeMem.LastLatCurvInvM = Out.NextTickCurvInvM;
    // Arm/refresh RC-4c proactive V-Line exit-straightening latch when C7 proactive setup wins approaching apex.
    if (Win.Id == ELatticeCandidateId::SwitchbackCutback
        && !Win.bUseCenterlineLat
        && !Out.bGracefulTurnInAbort
        && C0 && C0->bValid && C0->DistToExitM > 0.0
        && (Horizon.bProactiveVLineSetupActive || LatticeMem.ProactiveVLineExitLatchS > 0.0))
    {
        LatticeMem.ProactiveVLineCornerId = C0->CornerId;
        if (Horizon.bProactiveVLineSetupActive)
        {
            if (InsideSign != 0) LatticeMem.ProactiveVLineInsideSign = InsideSign;
            if (C0->DistToApexM > Cfg.ProactiveVLineApexPhaseDistM)
            {
                LatticeMem.ProactiveVLineSetupOffM = Horizon.ProactiveVLineOffsetM;
            }
            LatticeMem.ProactiveVLineExitLatchS = Cfg.ProactiveVLineExitLatchMaxS;
        }
    }
    return Out;
}
}
