#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"

namespace TourAI
{
    // Fixed zero-heap capacities for the Unified C^2 Frenet Lattice & Planning CBF Filter.
    inline constexpr int32 MaxLatticeCandidates = 9;
    inline constexpr int32 LatticeHorizonNodes = 8;

    // 9 canonical Frenet lateral trajectory candidates evaluated in a single track-centerline frame.
    enum class ELatticeCandidateId : uint8
    {
        NominalRacingLine = 0,     // C0: DNA V/Base/U optimal racing line
        InsideAttack = 1,          // C1: Inside overtake / late-pull / dive / dummy feint
        OutsideSweep = 2,          // C2: Outside momentum sweep / linked-corner handover
        LeftZipperOrTwoWide = 3,   // C3: Left 2-wide reciprocal corridor / launch left column
        RightZipperOrTwoWide = 4,  // C4: Right 2-wide reciprocal corridor / launch right column
        DefensiveCover = 5,        // C5: FIA-legal proactive inside / mid-track / mirror / exit defense
        CleanAirWakeEscape = 6,    // C6: Clean-air wake escape / dynamic wet-line scanner
        SwitchbackCutback = 7,     // C7: Over-under switchback wide entry -> inside apex cutback
        HoldCurrentCorridor = 8,   // C8: Zero-jerk current-corridor anchor (always FIA-safe fallback)
        Count = 9
    };

    // AI 4.5 Pillar 4: Compact physical & dimensionless parameters for Layer 3 Frenet Lattice & Planning CBF
    // (reduced from 406 fields across FFrenetLatticeConfig + FLatticeExecConfig to 36 physical parameters).
    namespace FrenetLatticeCal
    {
        inline constexpr double DefenseInsideCostMinProgressM = 260.0; // m: post-standing-start progress floor
        inline constexpr double HairpinOuterInsetM            = 0.78;  // m: all-lap tight-hairpin outer asphalt inset
        inline constexpr double HorizonTimesS[LatticeHorizonNodes] = {
            0.25, 0.50, 0.75, 1.00, 1.50, 2.00, 2.50, 3.00
        };
        inline constexpr double CbfBrakeCapacitySafetyScale = 0.94;  // dimensionless usable brake margin
        inline constexpr double CbfBrakeDecelMinMps2        = 11.0;  // m/s^2 lower safety clamp
        inline constexpr double CbfBrakeDecelMaxMps2        = 20.5;  // m/s^2 upper GT3 aero-brake clamp
        inline constexpr double CbfLatAccelMinMps2          = 10.0;  // m/s^2 lower lateral capacity clamp
        inline constexpr double CbfLatAccelMaxMps2          = 24.0;  // m/s^2 upper GT3 aero-cornering clamp

        struct FFrenetLatticeConfig
        {
            // 6 top-level dimensionless physical cost weights J(T)
            double WeightTimeProgress;          // s^-1: time-loss cost weight
            double WeightSmoothness;            // normalized lateral jerk energy weight
            double WeightEdgeMargin;            // continuous track-boundary barrier h_track weight
            double WeightCarClearance;          // continuous car-clearance barrier h_car weight
            double WeightIntentDNA;             // driver DNA / tactical intent weight
            double WeightHysteresis;            // candidate continuity hysteresis weight

            // Physical feasibility & door clearance margins
            double CandidateFeasibilityHorizonS;
            double CandidateMinDoorClearanceM;
            double CandidateMinNonTargetTtcS;
            double CandidateRearQuarterGuardM;
            double FiaMandatoryDoorMarginM;
            double CbfParallelPassDoorMarginM;
            double TwoWideCleanDoorPadM;
            double FreeAirWhiteLineMarginM;
            double HumanDoorSafetyCushionM;
            double RefLateralJerkMps3;
            double CbfCarGammaPerS;
            double CbfFallbackBrakeDecelMps2;
            double CbfFallbackLatAccelMps2;

            // Slipstream & kinematic attack window physics
            double SlipstreamFreeSpeedMaxGainMps;
            double AdaptiveAttackRangeMinM;
            double AdaptiveAttackRangeMaxM;
            double AdaptiveAttackPullOutTimeS;
            double AdaptiveAttackApproachTimeS;
            double AttackCommitDurationS;
            double AttackCommitMinLatOffsetM;
            double AttackCommitMaxGapM;
            double AttackGracefulAbortDistM;
            double AttackGracefulAbortGapM;
            double SafeRejoinRearGapM;

            // Standing-start topology-adaptive launch homotopy timeout & non-emergency dwell
            double LaunchHardMaxTimeS;
            double NonEmergencyDwellS;

            // FIA Rule 1 / Rule 3 physical thresholds (consumed once by EnforceFIAContract)
            double FiaRule1MaxStraightCurvInvM;
            double FiaRule1MinDistToEntryM;
            double FiaRule1RearRivalMaxGapM;
            double FiaRule3TurnInApexDistM;
        };

        inline constexpr FFrenetLatticeConfig Cfg = {
            .WeightTimeProgress             = 2.40,
            .WeightSmoothness               = 0.14,
            .WeightEdgeMargin               = 0.36,
            .WeightCarClearance             = 1.65,
            .WeightIntentDNA                = 0.85,
            .WeightHysteresis               = 0.30,
            .CandidateFeasibilityHorizonS   = 1.50,
            .CandidateMinDoorClearanceM     = 0.45,
            .CandidateMinNonTargetTtcS      = 1.15,
            .CandidateRearQuarterGuardM     = 4.50,
            .FiaMandatoryDoorMarginM        = 0.65,
            .CbfParallelPassDoorMarginM     = 0.35,
            .TwoWideCleanDoorPadM           = 0.45,
            .FreeAirWhiteLineMarginM        = 0.04,
            .HumanDoorSafetyCushionM        = 0.25,
            .RefLateralJerkMps3             = 28.0,
            .CbfCarGammaPerS                = 3.4,
            .CbfFallbackBrakeDecelMps2      = 15.0,
            .CbfFallbackLatAccelMps2        = 16.0,
            .SlipstreamFreeSpeedMaxGainMps  = 3.20,
            .AdaptiveAttackRangeMinM        = 22.0,
            .AdaptiveAttackRangeMaxM        = 38.0,
            .AdaptiveAttackPullOutTimeS     = 0.34,
            .AdaptiveAttackApproachTimeS    = 2.20,
            .AttackCommitDurationS          = 2.20,
            .AttackCommitMinLatOffsetM      = 1.50,
            .AttackCommitMaxGapM            = 22.0,
            .AttackGracefulAbortDistM       = 18.0,
            .AttackGracefulAbortGapM        = 3.40,
            .SafeRejoinRearGapM             = 6.50,
            .LaunchHardMaxTimeS             = 9.5,
            .NonEmergencyDwellS             = 0.50,
            .FiaRule1MaxStraightCurvInvM    = 0.0042,
            .FiaRule1MinDistToEntryM        = 14.0,
            .FiaRule1RearRivalMaxGapM       = 22.0,
            .FiaRule3TurnInApexDistM        = 22.0
        };
    }

    // AI 4.5 Pillar 3: Topology-adaptive standing-start to T1 homotopy parameters (POD).
    struct FLaunchHomotopyState
    {
        double AlphaMerge = 1.0;        // [0, 1] smooth C^1 homotopy parameter from grid column to planned line
        double HoldEndM = 95.0;         // m: initial grid-hold travel distance
        double HomotopyEndM = 240.0;    // m: smooth merge completion distance (extends through T1 on short straights)
        bool bActive = false;           // True while standing-start homotopy corridor is active
        bool bShortStraightT1 = false;  // True when T1 brake point <= 240 m (e.g. Spa La Source, Silverstone Abbey)
    };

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
        double DeadlockYieldTimerS = 0.0;
        int32 DeadlockYieldRivalIndex = INDEX_NONE;
        // Per-car standing-start travel origin latch (zero track-specific station assumptions).
        bool bLaunchOriginSet = false;
        double LaunchOriginProgressM = 0.0;
        // Stateful C6 wet-line / dynamic dry-line scanner memory (Schmitt hysteresis + side-hold cooldown).
        bool bWetLineLatched = false;
        double LastWetLineLatM = 0.0;
        double SmoothedWetTargetLatM = 0.0;
        double WetLineSideHoldTimerS = 0.0;
        int32 WetLineCommittedSideSign = 0;
        // Smooth proactive V-Line exit straightening latch (DistToApex <= 14 m -> DistToExit > 0).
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
        bool bNarrowSingleFileYield = false;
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
    // PLANNING-LAYER CONTROL BARRIER FUNCTION (CBF) FILTER (POD, ZERO HEAP)
    // (Execution-layer FilterDriveExecution retired by AI 4.5 W2 Smooth-CBF-QP)
    // =========================================================================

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
        bool bLaunchHoldExemptLongitudinal = false;
    };

    struct FCbfPlanFilterOutput
    {
        double SafeTrackLatM = 0.0;
        double CbfMaxAccelMps2 = 100.0;
        double CbfSpeedCapMps = 0.0;
        double TrackBarrierH = 1.0;
        double MinCarBarrierH = 1.0;
        bool bTrackBarrierActive = false;
        bool bCarBarrierActive = false;
        bool bLongitudinalCbfActive = false;
        int32 BlockingCarIndex = INDEX_NONE;
    };

    // Unified 9-Candidate C^2 Quintic Frenet Lateral Lattice Planner (Layer 3B).
    class FTourAIFrenetLattice
    {
    public:
        // Pure-physics braking-kinematics adaptive attack/defense window D_eval in [22.0, 38.0] m.
        static double ComputeAdaptiveAttackEvalRangeM(
            double EgoSpeedMps,
            double ApexSpeedMps,
            double EgoBrakeDecelMps2,
            double LeadBrakeDecelMps2,
            double ClosingSpeedMps,
            double AeroDraft,
            double BrakeAggression,
            double TireGripAdvantage = 0.0);

        // AI 4.5 Pillar 3: Topology-adaptive standing-start to T1 launch homotopy parameter alpha_merge in [0, 1].
        // Eliminates fixed 105 m hard exit by reading FTacticalCircuitGraph::Corners[0] (or curvature fallback).
        static FLaunchHomotopyState ComputeLaunchHomotopy(
            int32 LapCount,
            double RaceElapsedS,
            double LaunchTravelM,
            double GridLateralOffsetM,
            double AbsUpcomingCurvInvM,
            const FTacticalCircuitGraph* Topology);

        // Evaluate all 9 C^2 quintic Frenet candidates over the 3.0 s predictive horizon,
        // score with the pure-physical cost J(T), and return the optimal feasible trajectory.
        static FLatticeEvalOutput EvaluateLattice(
            const FLatticeEvalInput& Input,
            FLatticeMemory& InOutLatticeMem);
    };

    // Planning-Layer Non-Bypassable Control Barrier Function Safety Filter (Layer 3C).
    class FTourAISafetyCBF
    {
    public:
        // Track-Boundary CBF scalar h_track(n, n_dot).
        static double ComputeTrackBoundaryBarrier(
            double CenterLatM,
            double LatVelMps,
            double TrackHalfWidthM,
            double CarHalfWidthM,
            double MarginM,
            double AvailLatAccelMps2);

        // Pairwise Car-to-Car Elliptical Stopping-Distance CBF scalar h_ij.
        static double ComputePairwiseCarBarrier(
            double DsM,
            double DnM,
            double ClosingSpeedMps,
            double CombHalfLenM,
            double CombHalfWidthM,
            double DoorMarginM,
            double MaxBrakeDecelMps2);

        // Planning-layer non-bypassable CBF projection using symmetric reciprocal half-planes.
        static FCbfPlanFilterOutput FilterPlan(
            const FCbfPlanFilterInput& Input,
            double ProposedTrackLatM,
            double ProposedAccelMps2,
            double ProposedSpeedCapMps);
    };
}
