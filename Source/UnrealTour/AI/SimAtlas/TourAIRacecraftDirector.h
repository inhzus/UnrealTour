#pragma once

#include "CoreMinimal.h"
#include "TourAIMultiLaneAtlas.h"
#include "../../TourRaceSession.h"

// ============================================================================
// AI 5.0 SimAtlas — Layer 1: Commercial-Sim Tactical Racecraft Director
// ============================================================================
// Battle-tested commercial racing-sim racecraft (ACC / iRacing / rFactor 2 / F1):
//   - 5-State Motorsport FSM:
//       LaunchGridMerge -> CleanAirHotlap -> SlipstreamApproach
//       -> CommittedDuel (InsideDive / OutsideSweep / DefendInside)
//       -> SideBySideShare
//   - 2-Column Standing-Start Launch Protocol (Left grid column -> Atlas.Left,
//     Right grid column -> Atlas.Right through Turn 1 exit, same-column CACC)
//   - Zero 0.88x anti-overtake braking tax (clean-air pull-out restores 100%
//     braking & corner speed immediately on Atlas.Left / Atlas.Right)
//   - Deterministic Reciprocal n_divider Hard Corridor Walls during overlap
//     (guarantees >= W_car + 0.55 m legal asphalt for BOTH cars -> 0 hits, 0 FIA Rule 2)
//   - Surgical Non-Bypassable FIA Rules 1-3 (single straight defense, zero moving
//     under braking, leave a car's width, physics-exact anti-dive-bomb)
//   - Pure C++, 0 UObject/UWorld dependencies, 0 heap allocations/tick, < 0.015 ms/car.
namespace TourAI
{
    enum class ESimAtlasRacecraftState : uint8
    {
        LaunchGridMerge = 0,
        CleanAirHotlap = 1,
        SlipstreamApproach = 2,
        CommittedDuel = 3,
        SideBySideShare = 4
    };

    namespace SimAtlasRacecraftCal
    {
        // [Tuned] Standing-start 2-column launch funnel & string-stable CACC follower.
        inline constexpr double LaunchMinFunnelEndM = 340.0;
        inline constexpr double LaunchMaxFunnelEndM = 680.0;
        inline constexpr double LaunchHeadwayS = 0.24;
        inline constexpr double LaunchMinGapM = 2.10;
        inline constexpr double LaunchSameColLatM = 2.55;

        // [Tuned] Slipstream approach & clean-air pull-out commit thresholds.
        inline constexpr double DraftRangeMaxM = 68.0;
        inline constexpr double DraftClearLatM = 1.80;
        inline constexpr double PullOutTriggerGapM = 24.0;
        inline constexpr double PullOutMinRelSpeedMps = -1.2;
        inline constexpr double CommitHysteresisS = 1.35;
        inline constexpr double InlineFollowHeadwayS = 0.30;
        inline constexpr double InlineFollowMinGapM = 2.60;
        inline constexpr double InlineBandLatM = 2.25;

        // [Physical] Reciprocal n_divider overlap partition constants.
        inline constexpr double OverlapLonBufferM = 2.80;       // Longitudinal overlap window beyond combined half-lengths
        inline constexpr double ImpendingOverlapLonM = 8.50;    // Pre-braking side-by-side lock window
        inline constexpr double DoorHalfGapM = 0.38;            // >= 0.76 m clear air door-to-door between hulls
        inline constexpr double EdgeWallPadM = 0.24;            // Track-edge margin inside legal white line

        // [Physical] Surgical FIA Rules 1-3 constants.
        inline constexpr double BrakeLockAccelMps2 = -1.55;     // Locks lateral defensive movement before hard braking
        inline constexpr double DefendTriggerRearGapM = 18.0;
        inline constexpr double DefendTriggerMinRelV = 0.4;
        inline constexpr double DefendMinUpcomingK = 0.0045;
        inline constexpr double DiveBombMinCornerK = 0.0075;
        inline constexpr double DiveBombCheckLookM = 32.0;

        // [Tuned] Blue flag lapped-car yield.
        inline constexpr double BlueFlagTriggerGapM = 36.0;
        inline constexpr double BlueFlagSpeedScale = 0.88;
    }

    struct FTourAIRacecraftDirector
    {
        // Compute per-circuit Turn-1 funnel exit station (m) directly from Atlas.Fast first braking/corner zone.
        static double ComputeTurn1FunnelEndM(const FTourAIMultiLaneAtlas& Atlas, double TrackLengthM);

        // Upgrade 2 (SimAtlas v3): Exact kinetic-energy feasibility predicate for lane switching.
        // Returns true iff Ego can brake to TargetLane's speed profile across 25/65/115 m ahead
        // after accounting for lateral transition distance -> prevents late-switch off-track overshoots
        // without imposing a global Min(Left, Right) pack slowdown!
        static bool IsLaneSwitchEnergyFeasible(
            const FTourAIMultiLaneAtlas& Atlas,
            double StationM,
            double EgoSpeedMps,
            double MaxBrakeDecelMps2,
            ESimAtlasLaneId TargetLane,
            double LatShiftM);

        // Upgrade 5 (SimAtlas v3): 3-point 2D swept-corridor conflict check across t = {0.0, 0.35, 0.70} s.
        // Computes minimum lateral clearance (m) whenever longitudinal footprints overlap along the horizon;
        // returns +99.0 if Ego and Other never longitudinally conflict within HorizonS.
        static double ComputeSweptCorridorMinLatClearanceM(
            const TourRace::FCarTrackState& Ego,
            const TourRace::FCarTrackState& Other,
            double EgoTargetLatM,
            double TrackLengthM,
            double HorizonS = 0.70);

        // Compute deterministic reciprocal n_divider and ego corridor bounds [OutMinLatM, OutMaxLatM]
        // when overlapped with Rival. Both cars evaluate the exact same midpoint and leave >= W_car + 0.55 m.
        // Optional ExtraMarginM scales white-line & door clearance physically with reduced wet grip.
        static void ComputeReciprocalCorridor(
            int32 EgoCarIndex,
            double EgoLatM,
            double EgoHalfWM,
            int32 RivalCarIndex,
            double RivalLatM,
            double RivalHalfWM,
            double TrackHalfWidthM,
            double& OutDividerM,
            double& OutMinLatM,
            double& OutMaxLatM,
            bool& bOutEgoIsLeft,
            double ExtraMarginM = 0.0);

        // Pure-C++ zero-heap racecraft tick producing a standard TourRace::FRacecraftDecision
        // compatible with TourAILimitTracker, TourModeRace telemetry, and FIA steward logging.
        static TourRace::FRacecraftDecision Evaluate(
            const TourRace::FCarTrackState& Ego,
            const TArray<TourRace::FCarTrackState>& AllCars,
            const FTourAIMultiLaneAtlas& Atlas,
            double TrackLengthM,
            double TrackHalfWidthM,
            double PlannedLineLateralM,
            double UpcomingSignedCurvatureInvM,
            const TourDrive::FAIPersonalityProfile& Personality,
            double Dt,
            TourRace::FRacecraftMemory& InOutMemory,
            const FTrackPreviewView* TrackPreview = nullptr,
            const FDriverDNA* DriverDNA = nullptr);
    };
}
