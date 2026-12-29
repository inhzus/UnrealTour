#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"

namespace TourAI
{
    // Fixed zero-heap capacities for the AI 4.0 Wave 2 Unified C^2 Frenet Lattice & Hard CBF Filter.
    inline constexpr int32 MaxLatticeCandidates = 9;
    inline constexpr int32 LatticeHorizonNodes = 8;

    // 9 canonical Frenet lateral trajectory candidates evaluated in a single track-centerline frame.
    enum class ELatticeCandidateId : uint8
    {
        NominalRacingLine = 0,     // C0: DNA V/Base/U optimal racing line
        InsideAttack = 1,          // C1: Inside overtake / late-pull / dive / dummy feint
        OutsideSweep = 2,          // C2: Outside momentum sweep / linked-corner handover
        LeftZipperOrTwoWide = 3,   // C3: Left 2-wide parallel corridor / Lap 1 left zipper column
        RightZipperOrTwoWide = 4,  // C4: Right 2-wide parallel corridor / Lap 1 right zipper column
        DefensiveCover = 5,        // C5: FIA-legal proactive inside / mid-track / mirror / exit defense
        CleanAirWakeEscape = 6,    // C6: Clean-air wake escape in high-speed aero sweepers
        SwitchbackCutback = 7,     // C7: Over-under switchback wide entry -> inside apex cutback
        HoldCurrentCorridor = 8,   // C8: Zero-jerk current-corridor anchor (always FIA-safe fallback)
        Count = 9
    };

    // Named dimensionless / physical constants for Layer 3 Frenet Lattice & Hard CBF (RFC Section 2.3 & 2.4.1).
    // Strictly <= 6 top-level dimensionless cost weights; zero per-circuit or per-car branches.
    namespace FrenetLatticeCal
    {
        inline constexpr double DefenseInsideCostMinProgressM = 260.0; // m: post-standing-start progress floor
        inline constexpr double HairpinOuterInsetM            = 0.78;   // m: all-lap tight-hairpin outer asphalt inset
        inline constexpr double HorizonTimesS[LatticeHorizonNodes] = {
            0.25, 0.50, 0.75, 1.00, 1.50, 2.00, 2.50, 3.00
        };
        inline constexpr double KerbLipCbfMarginM          = 0.23;
        inline constexpr double CbfBrakeCapacitySafetyScale = 0.94;  // dimensionless usable brake margin
        inline constexpr double CbfBrakeDecelMinMps2        = 11.0;  // m/s^2 lower safety clamp
        inline constexpr double CbfBrakeDecelMaxMps2        = 20.5;  // m/s^2 upper GT3 aero-brake clamp
        inline constexpr double CbfLatAccelMinMps2          = 10.0;  // m/s^2 lower lateral capacity clamp
        inline constexpr double CbfLatAccelMaxMps2          = 24.0;  // m/s^2 upper GT3 aero-cornering clamp
        inline constexpr double UnifiedCenterlineExitRangeM = 45.0;
        struct FFrenetLatticeConfig
        {
            double WeightTimeProgress;
            double WeightSmoothness;
            double WeightEdgeMargin;
            double WeightCarClearance;
            double WeightIntentDNA;
            double WeightHysteresis;
            double CandidateFeasibilityHorizonS;
            double CandidateMinDoorClearanceM;
            double CandidateMinNonTargetTtcS;
            double CandidateRearQuarterGuardM;
            double ThreeWideNarrowCornerPadM;
            double Lap1DoorClearanceMarginM;
            double TrafficBlockLookaheadM;
            double TrafficBlockCornerLookM;
            double TrafficBlockLatPadM;
            double TrafficBlockSpeedThreshMps;
            double SlipstreamFreeSpeedMaxGainMps;
            double OutBrakeTimeGainBaseS;
            double OutBrakeTimeGainMaxS;
            double OutBrakePullOutMaxGapM;
            double OutBrakePullOutBaseAdv;
            double OutBrakeRealZoneMaxApexMps;
            double OutBrakeRealZoneMinEnergyJ;
            double HighGCornerEntryMinSpeedMps;
            double HighGCornerEntryCurvInvM;
            double HighGCornerEntryDistM;
            double HighGAeroSweeperDistM;
            double HighGAeroSweeperMinApexMps;
            double HighGCornerEntryLatG;
            double HairpinSoftPenLap1;
            double HairpinSoftPenPostLap1;
            double TwoWideExitReleaseMaxCurvInvM;
            double AdaptiveAttackRangeMinM;
            double AdaptiveAttackRangeMaxM;
            double AdaptiveAttackPullOutTimeS;
            double AdaptiveAttackApproachTimeS;
            double MidCornerInitCurvOnsetInvM;
            double MidCornerInitCurvFullInvM;
            double MidCornerInitCostWeight;
            double MidCornerMidCurvCostWeight;
            double LowPassZoneCostWeight;
            double CornerPassEdgeExtraInsetM;
            double AttackCommitMaxInitCurvInvM;
            double SweeperTwoWideYieldDropMps;
            double TowStayWindowLeadM;
            double TowStayWindowRampM;
            double TowStayMinGapM;
            double TowStayGapRampM;
            double TowStayFastCloseGapM;
            double TowStayFastCloseMps;
            double TowStayFastCloseFadeMps;
            double TowStayHugeClosingStartMps;
            double TowStayHugeClosingEndMps;
            double TowStayBonusWeight;
            double TowStayAttackSuppressScale;
            double TowStayPullOutWakeLossFrac;
            double AttackCommitDurationS;
            double AttackCommitMinLatOffsetM;
            double AttackCommitMaxGapM;
            double AttackCommitCostBonus;
            double AttackHoldOverlapGapM;
            double AttackHoldTurnInDistM;
            double AttackGracefulAbortDistM;
            double AttackGracefulAbortGapM;
            double TwoWideExitReleaseDistM;
            double TwoWideExitStraightCurvInvM;
            double FiaRule3TurnInApexDistM;
            double FiaRule3TurnInCurvInvM;
            double FiaRule3NoOverlapGapM;
            double FiaRule3FarBehindGapM;
            double FiaRule3InlineLatPadM;
            double DefenseApexBlendStartDistM;
            double DefenseApexReleaseExitDistM;
            double DefenseApexBlendRateMps;
            double DefenseInsideApexOffsetM;
            double SwitchbackDefendMaxGapM;
            double SwitchbackDefendMaxEntryDistM;
            double SwitchbackDefendBonus;
            double SwitchbackExitPhaseDistM;
            double SwitchbackExitSpeedGainMps;
            double SwitchbackExitGainStartTimeS;
            double TwoWideCleanDoorPadM;
            double SqueezeYieldMinSpeedFrac;
            double SqueezeYieldMaxDropMps;
            double SqueezeDoorContactPadM;
            double SqueezeDoorContactDropMps;
            double SafeRejoinRearGapM;
            double SideBySideHairpinExtraClearM;
            double SideBySideCornerExtraClearM;
            double SideBySideLatDecelMps2;
            double SideBySideClosingTimeS;
            double SideBySideMaxClosingPadM;
            double CornerSideSwipeMinCurvInvM;
            double CornerSideSwipeMaxCurvInvM;
            double CornerSideSwipeMinSpeedMps;
            double CornerSideSwipeMinProgressM;
            double SideBySideConvergenceMinProgressM;
            double SideBySideConvergenceMinClosingMps;
            double Lap1HairpinOuterInsetM;
            double Lap1TightHairpinMaxApexMps;
            double Lap1HairpinExitMinProgressM;
            double Lap1HairpinExitMaxProgressM;
            double Lap1HairpinExitMaxSpeedMps;
            double Lap1HairpinExitMinCurvInvM;
            double TightHairpinInsetMinCurvInvM;
            double TightHairpinInsetMaxApexMps;
            double TightHairpinInsetMaxDistM;
            double InsideCornerCbfMinCurvInvM;
            double InsideCornerCbfMaxPullM;
            double InsideCornerCbfMaxFfFade;
            double InsideCornerCbfPastAsphaltTrimStartM;
            double InsideCornerCbfEscalateStartM;
            double InsideCornerCbfEscalateFullM;
            double InsideCornerCbfPredStartM;
            double InsideCornerCbfPredFullM;
            double InsideCornerCbfRearSlipGuardRad;
            double InsideCornerCbfRearSlipThrottleFloor;
            double OutsideCbfBrakeSlipFadeLoRad;
            double OutsideCbfBrakeSlipFadeHiRad;
            double OutsideCbfHighSpeedLiftMinMps;
            double OutsideCbfHighSpeedLiftSlipLoRad;
            double OutsideCbfHighSpeedLiftSlipHiRad;
            double OutsideCbfHighSpeedLiftThrottleFloor;
            double InsideCornerCbfEscalateMaxPullM;
            double InsideCornerCbfEscalateMaxFfFade;
            double RefLateralJerkMps3;
            double CbfCarGammaPerS;
            double FiaMandatoryDoorMarginM;
            double CbfParallelPassDoorMarginM;
            double FreeAirWhiteLineMarginM;
            double CbfFallbackBrakeDecelMps2;
            double CbfFallbackLatAccelMps2;
            double FiaRule1MaxStraightCurvInvM;
            double FiaRule1MinDistToEntryM;
            double FiaRule1HardBrakeAccelMps2;
            double FiaRule1DefendBrakeAccelMps2;
            double FiaRule1RearRivalMaxGapM;
            double FiaRule1StraightHoldTolM;
            double FiaRule1StraightHoldBlendRateMps;
            double FiaRule1MinMoveTowardRivalM;
            double FiaRule1MinOffLineOffsetM;
            double FiaRule1MoveAwayFromPlanTolM;
            double HumanDoorSafetyCushionM;
            double HumanTurnInLatVelThreshMps;
            double HumanTurnInEarlyAbortDistM;
            double MediumAttackUtilityScale;
            double LowAttackUtilityScale;
            double MediumAttackCostPenalty;
            double LowAttackCostPenalty;
            double MediumDefenseAssertivenessScale;
            double LowDefenseAssertivenessScale;
            // AI 4.4 Wave 2 (RC-4a/b/c): C6 pre-entry sweeper setup band, O5 TowStay-decoupled feint window, C7 V-Line exit latch.
            double CleanAirPreEntryMinDistM;
            double CleanAirPreEntryMaxDistM;
            double CleanAirPreEntryMaxCurvInvM;
            double CleanAirMaxOffsetClampM;
            double CleanAirEdgeSafetyPadM;
            double FeintMinDistToBrakeM;
            double FeintMaxDistToBrakeM;
            double FeintContinueMinDistToBrakeM;
            double FeintMinBoldness;
            double FeintMinBrakeEnergyJ;
            double FeintMinGapM;
            double FeintMaxGapM;
            double ProactiveVLineApexPhaseDistM;
            double ProactiveVLineExitLatchMaxS;
            double ProactiveVLineExitStraightenSpanM;
            double ProactiveVLineExitInsideBiasM;
            double ProactiveVLineExitLatchCostIntent;
            // WP1: Shared per-car launch corridor horizon constants (SSOT for Lattice & ManeuverEngine)
            double LaunchHardMaxTimeS;
            double LaunchBlendTravelEndM;
        };
        inline constexpr FFrenetLatticeConfig Cfg = {
            .WeightTimeProgress = 2.40,
            .WeightSmoothness = 0.14,
            .WeightEdgeMargin = 0.36,
            .WeightCarClearance = 1.65,
            .WeightIntentDNA = 0.85,
            .WeightHysteresis = 0.30,
            .CandidateFeasibilityHorizonS = 1.50,
            .CandidateMinDoorClearanceM = 0.45,
            .CandidateMinNonTargetTtcS = 1.15,
            .CandidateRearQuarterGuardM = 4.50,
            .ThreeWideNarrowCornerPadM = 2.40,
            .Lap1DoorClearanceMarginM = 0.85,
            .TrafficBlockLookaheadM = 32.0,
            .TrafficBlockCornerLookM = 18.0,
            .TrafficBlockLatPadM = 0.65,
            .TrafficBlockSpeedThreshMps = 0.15,
            .SlipstreamFreeSpeedMaxGainMps = 3.20,
            .OutBrakeTimeGainBaseS = 0.16,
            .OutBrakeTimeGainMaxS = 0.26,
            .OutBrakePullOutMaxGapM = 14.0,
            .OutBrakePullOutBaseAdv = 0.35,
            .OutBrakeRealZoneMaxApexMps = 40.0,
            .OutBrakeRealZoneMinEnergyJ = 350.0,
            .HighGCornerEntryMinSpeedMps = 36.0,
            .HighGCornerEntryCurvInvM = 0.0038,
            .HighGCornerEntryDistM = 30.0,
            .HighGAeroSweeperDistM = 95.0,
            .HighGAeroSweeperMinApexMps = 36.0,
            .HighGCornerEntryLatG = 1.25,
            .HairpinSoftPenLap1 = 0.95,
            .HairpinSoftPenPostLap1 = 0.12,
            .TwoWideExitReleaseMaxCurvInvM = 0.0120,
            .AdaptiveAttackRangeMinM = 22.0,
            .AdaptiveAttackRangeMaxM = 38.0,
            .AdaptiveAttackPullOutTimeS = 0.34,
            .AdaptiveAttackApproachTimeS = 2.20,
            .MidCornerInitCurvOnsetInvM = 0.0038,
            .MidCornerInitCurvFullInvM = 0.0080,
            .MidCornerInitCostWeight = 1.45,
            .MidCornerMidCurvCostWeight = 0.70,
            .LowPassZoneCostWeight = 0.80,
            .CornerPassEdgeExtraInsetM = 1.15,
            .AttackCommitMaxInitCurvInvM = 0.0050,
            .SweeperTwoWideYieldDropMps = 3.50,
            .TowStayWindowLeadM = 35.0,
            .TowStayWindowRampM = 15.0,
            .TowStayMinGapM = 5.2,
            .TowStayGapRampM = 2.0,
            .TowStayFastCloseGapM = 5.5,
            .TowStayFastCloseMps = 1.2,
            .TowStayFastCloseFadeMps = 0.6,
            .TowStayHugeClosingStartMps = 1.35,
            .TowStayHugeClosingEndMps = 2.05,
            .TowStayBonusWeight = 0.62,
            .TowStayAttackSuppressScale = 0.85,
            .TowStayPullOutWakeLossFrac = 0.75,
            .AttackCommitDurationS = 2.20,
            .AttackCommitMinLatOffsetM = 1.50,
            .AttackCommitMaxGapM = 22.0,
            .AttackCommitCostBonus = -0.65,
            .AttackHoldOverlapGapM = 1.20,
            .AttackHoldTurnInDistM = 25.0,
            .AttackGracefulAbortDistM = 18.0,
            .AttackGracefulAbortGapM = 3.40,
            .TwoWideExitReleaseDistM = 25.0,
            .TwoWideExitStraightCurvInvM = 0.0035,
            .FiaRule3TurnInApexDistM = 22.0,
            .FiaRule3TurnInCurvInvM = 0.0085,
            .FiaRule3NoOverlapGapM = 2.20,
            .FiaRule3FarBehindGapM = 4.20,
            .FiaRule3InlineLatPadM = 0.20,
            .DefenseApexBlendStartDistM = 32.0,
            .DefenseApexReleaseExitDistM = 8.0,
            .DefenseApexBlendRateMps = 1.60,
            .DefenseInsideApexOffsetM = 2.15,
            .SwitchbackDefendMaxGapM = 15.0,
            .SwitchbackDefendMaxEntryDistM = 115.0,
            .SwitchbackDefendBonus = 0.95,
            .SwitchbackExitPhaseDistM = 20.0,
            .SwitchbackExitSpeedGainMps = 1.60,
            .SwitchbackExitGainStartTimeS = 1.00,
            .TwoWideCleanDoorPadM = 0.45,
            .SqueezeYieldMinSpeedFrac = 0.82,
            .SqueezeYieldMaxDropMps = 1.50,
            .SqueezeDoorContactPadM = 0.15,
            .SqueezeDoorContactDropMps = 2.40,
            .SafeRejoinRearGapM = 6.50,
            .SideBySideHairpinExtraClearM = 0.62,
            .SideBySideCornerExtraClearM = 0.28,
            .SideBySideLatDecelMps2 = 7.0,
            .SideBySideClosingTimeS = 0.22,
            .SideBySideMaxClosingPadM = 1.60,
            .CornerSideSwipeMinCurvInvM = 0.0045,
            .CornerSideSwipeMaxCurvInvM = 0.0190,
            .CornerSideSwipeMinSpeedMps = 22.0,
            .CornerSideSwipeMinProgressM = 450.0,
            .SideBySideConvergenceMinProgressM = 15.0,
            .SideBySideConvergenceMinClosingMps = 0.45,
            .Lap1HairpinOuterInsetM = 0.90,
            .Lap1TightHairpinMaxApexMps = 25.0,
            .Lap1HairpinExitMinProgressM = 180.0,
            .Lap1HairpinExitMaxProgressM = 450.0,
            .Lap1HairpinExitMaxSpeedMps = 32.0,
            .Lap1HairpinExitMinCurvInvM = 0.014,
            .TightHairpinInsetMinCurvInvM = 0.0135,
            .TightHairpinInsetMaxApexMps = 25.0,
            .TightHairpinInsetMaxDistM = 110.0,
            .InsideCornerCbfMinCurvInvM = 0.0020,
            .InsideCornerCbfMaxPullM = 0.55,
            .InsideCornerCbfMaxFfFade = 0.25,
            .InsideCornerCbfPastAsphaltTrimStartM = 0.45,
            .InsideCornerCbfEscalateStartM = 0.62,
            .InsideCornerCbfEscalateFullM = 1.05,
            .InsideCornerCbfPredStartM = 0.10,
            .InsideCornerCbfPredFullM = 0.55,
            .InsideCornerCbfRearSlipGuardRad = 0.05,
            .InsideCornerCbfRearSlipThrottleFloor = 0.85,
            .OutsideCbfBrakeSlipFadeLoRad = 0.085,
            .OutsideCbfBrakeSlipFadeHiRad = 0.145,
            .OutsideCbfHighSpeedLiftMinMps = 50.0,
            .OutsideCbfHighSpeedLiftSlipLoRad = 0.075,
            .OutsideCbfHighSpeedLiftSlipHiRad = 0.165,
            .OutsideCbfHighSpeedLiftThrottleFloor = 0.38,
            .InsideCornerCbfEscalateMaxPullM = 2.35,
            .InsideCornerCbfEscalateMaxFfFade = 0.72,
            .RefLateralJerkMps3 = 28.0,
            .CbfCarGammaPerS = 3.4,
            .FiaMandatoryDoorMarginM = 0.65,
            .CbfParallelPassDoorMarginM = 0.35,
            .FreeAirWhiteLineMarginM = 0.04,
            .CbfFallbackBrakeDecelMps2 = 15.0,
            .CbfFallbackLatAccelMps2 = 16.0,
            .FiaRule1MaxStraightCurvInvM = 0.0042,
            .FiaRule1MinDistToEntryM = 14.0,
            .FiaRule1HardBrakeAccelMps2 = -2.5,
            .FiaRule1DefendBrakeAccelMps2 = -1.2,
            .FiaRule1RearRivalMaxGapM = 22.0,
            .FiaRule1StraightHoldTolM = 0.05,
            .FiaRule1StraightHoldBlendRateMps = 1.e-3,
            .FiaRule1MinMoveTowardRivalM = 0.15,
            .FiaRule1MinOffLineOffsetM = 0.35,
            .FiaRule1MoveAwayFromPlanTolM = 0.10,
            .HumanDoorSafetyCushionM = 0.25,
            .HumanTurnInLatVelThreshMps = 0.60,
            .HumanTurnInEarlyAbortDistM = 6.00,
            .MediumAttackUtilityScale = 0.78,
            .LowAttackUtilityScale = 0.55,
            .MediumAttackCostPenalty = 0.18,
            .LowAttackCostPenalty = 0.42,
            .MediumDefenseAssertivenessScale = 0.72,
            .LowDefenseAssertivenessScale = 0.45,
            .CleanAirPreEntryMinDistM = 95.0,
            .CleanAirPreEntryMaxDistM = 180.0,
            .CleanAirPreEntryMaxCurvInvM = 0.0045,
            .CleanAirMaxOffsetClampM = 0.85,
            .CleanAirEdgeSafetyPadM = 0.55,
            .FeintMinDistToBrakeM = 115.0,
            .FeintMaxDistToBrakeM = 195.0,
            .FeintContinueMinDistToBrakeM = 108.0,
            .FeintMinBoldness = 0.72,
            .FeintMinBrakeEnergyJ = 350.0,
            .FeintMinGapM = 6.0,
            .FeintMaxGapM = 24.0,
            .ProactiveVLineApexPhaseDistM = 14.0,
            .ProactiveVLineExitLatchMaxS = 2.20,
            .ProactiveVLineExitStraightenSpanM = 36.0,
            .ProactiveVLineExitInsideBiasM = 0.14,
            .ProactiveVLineExitLatchCostIntent = 0.72,
            .LaunchHardMaxTimeS = 9.5,
            .LaunchBlendTravelEndM = 240.0
        };
    }

    // FQuinticLateralPoly is declared in TourAIRacecraftTypes.h (shared POD) and implemented in TourAIFrenetLattice.cpp.

    // Single evaluated candidate trajectory inside the 9-candidate Frenet lattice (strictly POD).
    struct FLatticeCandidate
    {
        ELatticeCandidateId Id = ELatticeCandidateId::NominalRacingLine;
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        FQuinticLateralPoly Poly;

        double TargetTrackLatM = 0.0;
        double BlendRateMps = 2.0;
        double HorizonTimeS = 3.0;
        double PredictedExitSpeedMps = 50.0;
        double MinCarClearanceM = 99.0;
        double MinTtcS = 99.0;
        double WorstEdgeMarginM = 99.0;

        double CostTime = 0.0;
        double CostSmooth = 0.0;
        double CostEdge = 0.0;
        double CostCar = 0.0;
        double CostIntent = 0.0;
        double CostHysteresis = 0.0;
        double TotalCost = 1.e9;

        int32 PassSign = 0;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        double DefendShiftAppliedM = 0.0;
        uint8 FiaBlockFlags = 0;
        bool bUseCenterlineLat = true;
        bool bCutbackSetupCap = false;
        bool bMasked = false;
        bool bValid = false;
    };

    // Persistent zero-heap lattice continuity memory (embedded inside FManeuverMemory / FRacecraftMemory).
    struct FLatticeMemory
    {
        ELatticeCandidateId LastWinner = ELatticeCandidateId::NominalRacingLine;
        double LastLatCurvInvM = 0.0;
        double LastWinnerDwellS = 1.0;
        double SideBySideDurationS = 0.0;
        int32 SideBySideRivalIndex = INDEX_NONE;
        double FilteredSideRivalLatM = 0.0;
        int32 FilteredSideRivalId = INDEX_NONE;
        double DeadlockYieldTimerS = 0.0;
        int32 DeadlockYieldRivalIndex = INDEX_NONE;
        // WP1: Per-car standing-start travel origin latch (zero track-specific station assumptions).
        bool bLaunchOriginSet = false;
        double LaunchOriginProgressM = 0.0;
        // WP2: Stateful C6 wet-line / dynamic dry-line scanner memory (Schmitt hysteresis + side-hold cooldown).
        bool bWetLineLatched = false;
        double LastWetLineLatM = 0.0;
        double SmoothedWetTargetLatM = 0.0;
        double WetLineSideHoldTimerS = 0.0;
        int32 WetLineCommittedSideSign = 0;
        // AI 4.4 Wave 2 (RC-4c): Smooth proactive V-Line exit straightening latch (DistToApex <= 14 m -> DistToExit > 0).
        double ProactiveVLineExitLatchS = 0.0;
        int32 ProactiveVLineCornerId = INDEX_NONE;
        int32 ProactiveVLineInsideSign = 0;
        double ProactiveVLineSetupOffM = 0.0;
    };

    // Input bundle for unified 9-candidate C^2 Frenet lattice evaluation (pure POD, zero heap).
    struct FLatticeEvalInput
    {
        FCarKinematicInput Ego;
        const FCarKinematicInput* AllCars = nullptr;
        int32 NumCars = 0;
        double TrackLengthM = 0.0;
        double SafeHalfWidthM = 4.15;
        double RawHalfWidthM = 7.2;
        double PlannedLineLatM = 0.0;
        double UpcomingSignedCurvInvM = 0.0;
        double NearCurvAbs = 0.0;
        double MidCurvAbs = 0.0;
        double GridLateralOffsetM = 0.0;
        double RaceElapsedS = 0.0;
        double TotalProgressM = 0.0;
        int32 LapCount = 0;
        double Dt = 1.0 / 60.0;
        bool bHasTrackSamples = false;

        double FollowingGapTimeS = 0.55;
        double MinFollowGapM = 7.5;
        double OvertakeCommitThresholdMps = 0.90;
        double InsideDiveBias = 0.0;
        double DefenseAssertiveness = 0.55;
        double SideBySideClearanceM = 1.05;

        FDriverDNA DriverDNA;
        const FSpatialField* SpatialField = nullptr;
        const FTacticalHorizonPlan* Horizon = nullptr;
        const FTrackPreviewView* TrackPreview = nullptr;

        // Tactical hysteresis state from FManeuverMemory (passed by value / POD).
        int32 PrevChosenPassSign = 0;
        int32 PrevTargetCarIndex = INDEX_NONE;
        double PrevHoldTimerS = 0.0;
        double PrevAttackCommitTimerS = 0.0;
        int32 PrevCommittedPassSign = 0;
        int32 PrevCommittedTargetId = INDEX_NONE;
        double PrevDefendHoldTimerS = 0.0;
        double PrevDefendShiftM = 0.0;
        double PrevLastDesiredOffsetM = 0.0;
        int32 DefendMovesUsedThisStraight = 0;
        EManeuverType PrevActiveManeuver = EManeuverType::Clear;
        double PrevDummyFeintTimerS = 0.0;
        int32 PrevDummyFeintSign = 0;
        int32 PrevDummyFeintTargetCar = INDEX_NONE;
        int32 DummyFeintsUsedThisStraight = 0;
        double PrevSwitchbackArmedTimerS = 0.0;
        int32 PrevSwitchbackTargetCar = INDEX_NONE;
        double PrevExitProtectTimerS = 0.0;
        // AI 4.3 Wave 2 (P1-02 / P1-03 / P1-04 / P1-05): Difficulty tier (0=Low,1=Med,2=High) & yield/cooldown guards.
        uint8 DifficultyTier = 2;
        bool bBlueFlagYieldActive = false;
        bool bDisableAttackDefense = false;
    };

    // Output of unified 9-candidate C^2 Frenet lattice evaluation (pure POD, zero heap).
    struct FLatticeEvalOutput
    {
        int32 WinnerIndex = 0;
        ELatticeCandidateId WinnerId = ELatticeCandidateId::NominalRacingLine;
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        double TargetTrackLatM = 0.0;
        FQuinticLateralPoly WinningPoly;
        double NextTickLatM = 0.0;
        double NextTickSlope = 0.0;
        double NextTickCurvInvM = 0.0;
        bool bHasQuinticPoly = false;
        double BlendRateMps = 2.0;
        double UtilityScore = 0.0;
        double DefendShiftAppliedM = 0.0;
        int32 PassSign = 0;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        uint8 FiaMaskFlags = 0;
        bool bUseCenterlineLat = false;
        bool bSideBySide = false;
        bool bTriggered3WideLift = false;
        bool bCutbackSetupCap = false;
        bool bInLaunchZipper = false;
        bool bActive = false;
        bool bThreatenedDefenseApproach = false;
        bool bDeadlockResolved = false;
        bool bAttackLeadingDuel = false;
        bool bGracefulTurnInAbort = false;
        bool bCommittedHold = false;

        TStaticArray<FLatticeCandidate, MaxLatticeCandidates> Candidates;
    };

    // =========================================================================
    // HARD CONTROL BARRIER FUNCTION (CBF) & FIA SAFETY FILTER (POD, ZERO HEAP)
    // =========================================================================

    // Input for planning-layer pairwise rival + track-boundary CBF filter.
    struct FCbfPlanFilterInput
    {
        FCarKinematicInput Ego;
        const FSpatialField* SpatialField = nullptr;
        double TrackHalfWidthM = 7.2;
        double SafeHalfWidthM = 4.15;
        double PlannedLineLatM = 0.0;
        double UpcomingAbsCurvInvM = 0.0;
        double MaxLatAccelMps2 = 16.0;
        double MaxBrakeDecelMps2 = 15.0;
        double Dt = 1.0 / 60.0;
        bool bPreserveExactPlannedLine = false;
        bool bIsSideBySide = false;
        bool bCommittedParallelPass = false;
        // WP1: During standing-start hold, keep lateral door + track CBF active while leaving
        // same-column longitudinal spacing to the dedicated launch-corridor follower.
        bool bLaunchHoldExemptLongitudinal = false;
    };

    // Output of planning-layer CBF safety projection.
    struct FCbfPlanFilterOutput
    {
        double SafeTrackLatM = 0.0;
        double CbfMaxAccelMps2 = 100.0;       // Upper bound on longitudinal acceleration (100 = unconstrained)
        double CbfSpeedCapMps = 0.0;          // 0 = unconstrained
        double TrackBarrierH = 1.0;           // h_track(n, n_dot) >= 0 when strictly inside FIA corridor
        double MinCarBarrierH = 1.0;          // min_j h_ij >= 0 when outside rival stopping-distance ellipsoid
        bool bTrackBarrierActive = false;
        bool bCarBarrierActive = false;
        bool bLongitudinalCbfActive = false;
        int32 BlockingCarIndex = INDEX_NONE;
    };

    // Input for execution-layer steering & pedal CBF filter inside FRacingDriver::Drive().
    struct FCbfDriveFilterInput
    {
        double CurCenterLatM = 0.0;           // Car CG lateral coordinate from track centerline (m, + = right)
        double LatVelMps = 0.0;               // Car lateral velocity perpendicular to centerline (m/s, + = right)
        double SpeedMps = 0.0;                // Car forward speed (m/s)
        double TrackHalfWidthM = 7.2;         // Local paved asphalt half-width (m)
        double CarHalfWidthM = 1.0;           // Car half-width (m)
        double LocalSignedCurvInvM = 0.0;     // Signed road curvature (+ right, - left)
        double PeakLatAccelMps2 = 16.0;       // Live friction-circle peak lateral acceleration (m/s^2)
        double PeakBrakeAccelMps2 = 16.0;     // Live peak longitudinal braking deceleration (m/s^2)
        double CurrentLatAccelMps2 = 0.0;     // Measured/filtered lateral acceleration magnitude (m/s^2)
        double InwardEdgeMarginM = 0.05;      // FIA corridor inward margin (m)
        double RearSlipRad = 0.0;             // Live rear axle slip angle (rad) for kerb lift-off oversteer guard
        double WetGripScale = 1.0;            // WP3: Live wet grip ratio [0.18..1.0] (1.0 when dry) for gentle wet CBF pull scaling
        bool bRacecraftOffLine = false;       // True when running an off-line / 2-wide racecraft trajectory
        bool bMultiCarActive = false;         // True whenever multi-car racecraft context is active (strictly false on Solo)
        bool bMistakeWideActive = false;      // True when pressure-gated wide apex drift is active
    };

    // Output of execution-layer CBF filter (minimal corrective intervention; strictly 0 in clean interior).
    struct FCbfDriveFilterOutput
    {
        double TrackBarrierH = 1.0;           // h_track(n, n_dot) >= 0 inside safe invariant set
        double InwardAimPullM = 0.0;          // Signed lateral aim-point correction (m) toward track interior
        double SteerFeedforwardFade = 0.0;    // [0..1] fade out open-loop curvature FF when arresting edge drift
        double ThrottleScale = 1.0;           // [0.10..1.0] smooth CBF throttle trim arresting outward spin/drift
        double CbfBrakeFloor = 0.0;           // [0.0..0.55] minimal friction-circle-safe CBF braking on severe edge breach
        double FrictionCircleBrakeCap = 1.0;  // [0..1] friction-circle longitudinal/lateral CBF budget
        bool bEdgeCbfTriggered = false;
        bool bKerbLipCbfTriggered = false;
    };

    // Unified 9-Candidate C^2 Quintic Frenet Lateral Lattice Planner (Layer 3B).
    class FTourAIFrenetLattice
    {
    public:
        // AI 4.3 Wave 3: Pure-physics braking-kinematics adaptive attack/defense window D_eval in [22.0, 38.0] m:
        //   D_eval = clamp(v * t_pullout + max(0, (v^2 - v_apex^2)/2 * (1/a_lead - 1/a_ego))
        //                  + max(0, dv_close + draft * dv_tow) * t_approach, 22.0, 38.0)
        // Replaces static 24.0 m AttackEvalMaxGapM across all circuits with zero rubber-banding.
        static double ComputeAdaptiveAttackEvalRangeM(
            double EgoSpeedMps,
            double ApexSpeedMps,
            double EgoBrakeDecelMps2,
            double LeadBrakeDecelMps2,
            double ClosingSpeedMps,
            double AeroDraft,
            double BrakeAggression,
            double TireGripAdvantage = 0.0);

        // Evaluate all 9 C^2 quintic Frenet candidates over the 3.0 s predictive horizon,
        // apply FIA pre-selection masking, score with the single dimensionless physical cost J(T),
        // and return the optimal feasible trajectory (strictly 0 heap allocations, deterministic).
        static FLatticeEvalOutput EvaluateLattice(
            const FLatticeEvalInput& Input,
            FLatticeMemory& InOutLatticeMem);
    };

    // Non-Bypassable Hard Control Barrier Function & FIA Track-Limits Safety Filter (Layer 3C).
    class FTourAISafetyCBF
    {
    public:
        // Evaluate Track-Boundary CBF scalar h_track(n, n_dot):
        //   h_track = (HalfWidth - CarHalfWidth - Margin) - |n| - max(0, sgn(n)*n_dot)^2 / (2 * a_y_avail)
        static double ComputeTrackBoundaryBarrier(
            double CenterLatM,
            double LatVelMps,
            double TrackHalfWidthM,
            double CarHalfWidthM,
            double MarginM,
            double AvailLatAccelMps2);

        // Evaluate Pairwise Car-to-Car Elliptical Stopping-Distance CBF scalar h_ij:
        //   h_ij = (ds / L_eff)^2 + (dn / W_eff)^2 - 1
        static double ComputePairwiseCarBarrier(
            double DsM,
            double DnM,
            double ClosingSpeedMps,
            double CombHalfLenM,
            double CombHalfWidthM,
            double DoorMarginM,
            double MaxBrakeDecelMps2);

        // Planning-layer non-bypassable CBF projection on target lateral coordinate & longitudinal ceiling.
        static FCbfPlanFilterOutput FilterPlan(
            const FCbfPlanFilterInput& Input,
            double ProposedTrackLatM,
            double ProposedAccelMps2,
            double ProposedSpeedCapMps);

        // Execution-layer non-bypassable Track-Boundary + Kerb-Lip + Friction-Circle CBF filter.
        static FCbfDriveFilterOutput FilterDriveExecution(const FCbfDriveFilterInput& Input);
    };
}
