#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"
#include "TourAIFrenetLattice.h"

namespace TourAI
{
    // Persistent zero-heap tactical hysteresis & FIA state memory owned per car.
    struct FManeuverMemory
    {
        int32 ChosenPassSign = 0;               // -1 left, +1 right, 0 none
        int32 TargetCarIndex = INDEX_NONE;
        double HoldTimerS = 0.0;
        double AttackCommitTimerS = 0.0;        // Stateful 2.2 s Wave 3 attack commitment latch
        int32 CommittedPassSign = 0;            // Latched passing side (-1 left, +1 right)
        int32 CommittedTargetId = INDEX_NONE;   // Latched target car index
        double DefendHoldTimerS = 0.0;
        double DefendShiftM = 0.0;
        double LastDesiredOffsetM = 0.0;
        int32 DefendMovesUsedThisStraight = 0;
        int32 LastDefenseResetCornerId = INDEX_NONE;
        EManeuverType ActiveManeuver = EManeuverType::Clear;
        ELaneSlot ActiveLaneSlot = ELaneSlot::None;
        double DummyFeintTimerS = 0.0;
        int32 DummyFeintSign = 0;
        int32 DummyFeintTargetCar = INDEX_NONE;
        int32 DummyFeintsUsedThisStraight = 0;
        int32 LastFeintResetCornerId = INDEX_NONE;
        double SwitchbackArmedTimerS = 0.0;
        int32 SwitchbackTargetCar = INDEX_NONE;
        double ExitProtectTimerS = 0.0;
        double BrakingLockedLatM = 0.0;
        bool bBrakingLatLocked = false;
        double FollowStateHoldS = 0.0;
        double PrevFollowCapMps = 0.0;
        bool bWasYielding = false;
        double SlowDeadlockTimerS = 0.0;
        // AI 4.3 Wave 2 (P1-02 / P1-03): Blue Flag & Qualifying courtesy persistence (zero side-to-side chatter).
        bool bBlueFlagActive = false;
        int32 BlueFlagLeaderCarIndex = INDEX_NONE;
        int32 BlueFlagYieldSign = 0;
        FLatticeMemory LatticeMem;
    };

    // Pure-C++ personality/DNA racecraft traits passed into the Maneuver Engine
    // (decoupled from TourRacingDriver.h so AI/ modules stay self-contained).
    struct FManeuverPersonalityInput
    {
        double FollowingGapTimeS = 0.55;
        double MinFollowGapM = 7.5;
        double OvertakeCommitThresholdMps = 0.90;
        double InsideDiveBias = 0.0;
        double DefenseAssertiveness = 0.55;
        double SideBySideClearanceM = 1.05;
    };

    // C^1-continuous IDM/MPC longitudinal follower input (pure POD, zero heap).
    struct FContinuousFollowInput
    {
        FCarKinematicInput Ego;
        FCarKinematicInput Ahead;
        double GapArcM = 10.0;
        double HardBumperBufferM = 2.0;
        double AbsUpcomingK = 0.0;
        double CornerApproachWeight = 0.0;
        double CornerSeverity = 0.0;
        double DirtyAirDownforceScale = 1.0;
        double AeroDraft = 0.0;
        double RacecraftBoldness = 0.5;
        double LeadPlanAccelMps2 = 0.0;
        double LeadPlanSpeedMps = 0.0;
        double EgoPlanSpeedMps = 0.0;
        double LeadApexFloorMps = 0.0;
        // [Physical] m/s: Unclamped upcoming corner apex reference speed (for inline hairpin crawl floor).
        double CornerApexRefMps = 0.0;
        // [Physical] m/s^2: Ego vehicle-specific peak braking capacity Car.BrakeCapacityN(V)/Car.Mass * 0.94
        // (<= 0 falls back to legacy synthetic curve for unit tests without a vehicle envelope).
        double EgoPeakBrakeDecelMps2 = 0.0;
        // [Physical] m: cumulative race distance traveled (gates post-launch >= 350 m crawl floor).
        double TotalProgressM = 0.0;
        bool bHasTrackPlan = false;
        bool bTightCornerMode = false;
        bool bCompactPackStart = false;
        // AI 4.3 Wave 2 (P1-05): EAIDifficulty tier (0=Low, 1=Med, 2=High) scaling h_DNA & braking headway.
        uint8 DifficultyTier = 2;
        // Wave 2B: Physical rooster-tail water spray factor S_spray [0..1] from ComputeWakeFactor
        // widening in-wake headway +0.10..0.14 s * S_spray (strictly 0.0 when dry or out of wake!).
        double SprayFactor = 0.0;
    };

    // C^1-continuous IDM/MPC longitudinal follower output (zero heap, zero binary 0-cap snap).
    struct FContinuousFollowOutput
    {
        double SpeedEnvelopeMps = 0.0;          // Smooth continuous kinematic speed ceiling VKin
        double AccelCmdMps2 = 100.0;            // Continuous overdamped PD + unexpected-decel feedforward command
        double DesiredGapM = 5.0;               // Dynamic desired gap s* (straight tow <-> corner flow buffer)
        double GapErrorM = 0.0;                 // GapArcM - DesiredGapM
        double DirectTtcS = 99.0;               // Physical TTC to inline car ahead (for Zone 3 emergency gate)
        double LeadAccelLpfMps2 = 0.0;          // LPF lead acceleration used
        double DeltaLeadAccUnexpectedMps2 = 0.0;// Min(0, LeadAccLpf - EffectiveLeadPlanBrake)
        double UnexpStopWeight = 0.0;           // Smooth [0..1] unexpected-stop activation weight (0 during planned corner braking)
        bool bActive = false;
    };

    // Full 10-Play FIA GT3 Maneuver Engine (6 Offensive O1-O6, 4 Defensive D1-D4),
    // Explicit 2-Wide / 3-Wide Corridor Partitioning & Hairpin Etiquette Protocol,
    // and Non-Bypassable Hard FIA Rules of Engagement Verifier (RFC Sections 2.4 & 3).
    // Strictly 0 heap allocations per tick and 100% bit-deterministic.
    class FTourAIManeuverEngine
    {
    public:
        struct FManeuverEvalInput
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
            // AI 4.3 Wave 2 (P1-04 / P1-05): Difficulty tier (0=Low,1=Med,2=High) & post-finish cooldown flag.
            uint8 DifficultyTier = 2;
            bool bDisableAttackDefense = false;
            FManeuverPersonalityInput Personality;
            FDriverDNA DriverDNA;
            const FSpatialField* SpatialField = nullptr;
            const FTacticalHorizonPlan* Horizon = nullptr;
            const FTrackPreviewView* TrackPreview = nullptr;
        };

        // Compute station-anticipated lead planned braking acceleration a_plan_lead_ant = min_{u in [0, DeltaSTol]} a_plan(s_lead + u),
        // with DeltaSTol = max(18.0 m, 0.35 * V_lead) for AI leads and max(28.0 m, 0.55 * V_lead) for Human leads (Item 327 Wave 2).
        static double SampleAnticipatedLeadPlanAccel(
            const FTrackPreviewView& TrackPreview,
            const FCarKinematicInput& Ahead);

        // Evaluate C^1-continuous longitudinal follower with unexpected-relative-to-plan lead
        // deceleration feedforward and corner-apex-floored kinematic braking envelope (directly unit-testable).
        static FContinuousFollowOutput EvaluateContinuousFollower(const FContinuousFollowInput& In);

        // Evaluate utility + game-theoretic maneuver choice, 2-wide/3-wide lane partitioning,
        // and apply the non-bypassable Hard FIA Rules of Engagement Verifier.
        static FManeuverPlan Evaluate(
            const FManeuverEvalInput& Input,
            FManeuverMemory& InOutMemory);

        // Standalone non-bypassable FIA Rules of Engagement hard constraint filter (also directly unit-testable):
        //   1. Zero moving under braking toward any rear rival within 22 m
        //   2. Max 1 defensive move per straight
        //   3. Mandatory 1-car-width + safety margin when any significant overlap exists
        //   4. Anti-dive-bomb guard when no legitimate front-axle overlap exists before turn-in
        static void EnforceFIAContract(
            const FManeuverEvalInput& Input,
            const FManeuverMemory& Memory,
            FManeuverPlan& InOutPlan);
    };
}
