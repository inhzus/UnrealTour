#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"

namespace TourAI
{
    // Persistent zero-heap tactical hysteresis & FIA state memory owned per car.
    struct FManeuverMemory
    {
        int32 ChosenPassSign = 0;               // -1 left, +1 right, 0 none
        int32 TargetCarIndex = INDEX_NONE;
        double HoldTimerS = 0.0;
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
            FManeuverPersonalityInput Personality;
            FDriverDNA DriverDNA;
            const FSpatialField* SpatialField = nullptr;
            const FTacticalHorizonPlan* Horizon = nullptr;
            const FTrackPreviewView* TrackPreview = nullptr;
        };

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
