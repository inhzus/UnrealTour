#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

// Pure-C++, zero-heap-allocation-per-tick POD types shared across the AI 3.0
// modular racecraft stack (Source/UnrealTour/AI/).
// Zero UObject / UWorld / AActor dependencies for deterministic headless testing.
namespace TourAI
{
    // Fixed capacities guaranteeing 0 heap allocations per tick for 8–16 car grids.
    inline constexpr int32 MaxTrackedNeighbors = 12;
    inline constexpr int32 PredHorizonSteps = 14;         // 14 * 0.25 s = 3.50 s horizon
    inline constexpr double PredStepDtS = 0.25;
    inline constexpr int32 NumCorridorSlices = 8;         // {0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0} s
    inline constexpr int32 MaxCorridorIntervals = 4;
    inline constexpr int32 MaxDisplacedArcSamples = 31;   // 0..180 m at 6.0 m spacing
    inline constexpr double DisplacedArcStepM = 6.0;

    // Realistic FIA GT3 aerodynamic wake envelope (RFC-AI-3.0-Racecraft Section 1.3).
    // Strictly 0.0 draft beyond 70.0 m; C^1 cosine taper across [58.0, 70.0] m;
    // asymmetric front-splitter-biased dirty-air downforce washout (-19% F / -9% R).
    inline constexpr double Gt3DraftMaxRangeM = 70.0;
    inline constexpr double Gt3DraftTaperStartM = 58.0;
    inline constexpr double Gt3DraftDecayM = 28.0;
    inline constexpr double Gt3DraftMinSpeedMps = 15.0;
    inline constexpr double Gt3WakeLateralCapM = 3.2;
    inline constexpr double Gt3DraftFrontDownforceLoss = 0.19;
    inline constexpr double Gt3DraftRearDownforceLoss = 0.09;
    // FrontBalance=0.39 -> 0.39*0.19 + 0.61*0.09 = 0.129 (~13% net downforce washout).
    inline constexpr double Gt3DraftNetDownforceLoss = 0.129;

    // 360-degree Frenet spatial sector classification around Ego.
    enum class ESpatialSector : uint8
    {
        FrontCenter = 0,
        FrontLeft = 1,
        FrontRight = 2,
        AlongsideLeft = 3,
        AlongsideRight = 4,
        RearQuarterLeft = 5,
        RearQuarterRight = 6,
        RearCenter = 7
    };

    // Explicit dynamic lane allocation for 2-wide and 3-wide pack geometry.
    enum class ELaneSlot : uint8
    {
        None = 0,
        Inside = 1,
        Middle = 2,
        Outside = 3
    };

    // Granular AI 3.0 tactical maneuver identifier (maps cleanly to legacy TourRace::ERacecraftState).
    enum class EManeuverType : uint8
    {
        Clear = 0,
        Drafting = 1,
        SlipstreamLatePullInside = 2,
        InsideLateBrakeDive = 3,
        OutsideSweepMomentum = 4,
        OverUnderCutback = 5,
        SustainedSideBySide = 6,
        ProactiveOneMoveInside = 7,
        MidTrackSqueeze = 8,
        SafeRejoin = 9,
        StrategicYield = 10
    };

    // Read-only Step 13 TourTireMF62 3-zone thermal snapshot (populated in 3.0-C; neutral defaults in 3.0-A).
    struct FAITireThermalSnapshot
    {
        double FrontMeanTreadC = 85.0;
        double RearMeanTreadC = 85.0;
        double FrontMaxFlashC = 85.0;
        double RearMaxFlashC = 85.0;
        double FrontGripScale = 1.0;
        double RearGripScale = 1.0;
        double FrontPressureKPa = 186.0;
        double RearPressureKPa = 186.0;
        bool bValid = false;
    };

    // Evaluated FIA GT3 slipstream & dirty-air wake sample for Ego.
    struct FAerodynamicWakeSample
    {
        double DraftFactor = 0.0;           // Normalized [0..1], strictly 0.0 beyond 70.0 m
        double FrontDownforceScale = 1.0;   // 1.0 - 0.19 * DraftFactor
        double RearDownforceScale = 1.0;    // 1.0 - 0.09 * DraftFactor
        double TotalDownforceScale = 1.0;   // Net total downforce scale (~1.0 - 0.129 * DraftFactor)
        int32 LeadCarIndex = INDEX_NONE;
        double LeadGapM = 999.0;
        double WakeHalfWidthM = 0.0;
    };

    // Non-owning read-only view of a circuit's solved racing line, speed profile & road half-widths.
    // Zero copies and zero heap allocations; when Samples == nullptr, falls back to scalar preview.
    struct FTrackPreviewView
    {
        const TourBrakePlanner::FRouteSample* Samples = nullptr;
        int32 NumSamples = 0;
        const double* HalfWidthsM = nullptr;
        int32 NumHalfWidths = 0;
        double TrackLengthM = 0.0;

        // Scalar fallback values used when Samples == nullptr (e.g., synthetic unit-test calls).
        double FallbackHalfWidthM = 7.2;
        double FallbackPlanLatM = 0.0;
        double FallbackUpcomingK = 0.0;
        double FallbackSpeedMps = 60.0;

        bool HasSamples() const { return Samples != nullptr && NumSamples >= 3 && TrackLengthM > 1.0; }
    };

    // Lightweight Frenet snapshot of a single car (mirrors TourRace::FCarTrackState without circular headers).
    struct FCarKinematicInput
    {
        int32 CarIndex = 0;
        double StationM = 0.0;
        double LateralM = 0.0;
        double SpeedMps = 0.0;
        double AccelMps2 = 0.0;
        double LateralVelMps = 0.0;
        double HalfWidthM = 1.0;
        double HalfLengthM = 2.3;
    };

    // Single predicted point along a 2-4 s kinodynamic trajectory rollout.
    struct FPredictedTrajectoryPoint
    {
        double TimeS = 0.0;
        double StationM = 0.0;
        double LateralM = 0.0;
        double SpeedMps = 0.0;
        double LateralSigmaM = 0.08;
    };

    // 360-degree tracked neighbor with full 3.5 s predicted trajectory and continuous safety metrics.
    struct FNeighborPrediction
    {
        int32 CarIndex = INDEX_NONE;
        ESpatialSector Sector = ESpatialSector::FrontCenter;
        double InitialDsM = 0.0;
        double InitialBumperGapM = 999.0;
        double InitialDnM = 0.0;            // Other.LateralM - Ego.LateralM
        double SpeedMps = 0.0;
        double AccelMps2 = 0.0;
        double LateralVelMps = 0.0;
        double HalfWidthM = 1.0;
        double HalfLengthM = 2.3;
        double MinTtcS = 99.0;
        double MinLatClearanceM = 99.0;
        double MaxOverlapProb = 0.0;
        bool bLongitudinalOverlapNow = false;
        bool bPredictedOverlap = false;
        bool bSameLaneNow = false;
        TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps> Steps;
    };

    // Single contiguous collision-free lateral interval [LeftM, RightM] for Ego's center.
    struct FCorridorInterval
    {
        double LeftM = 0.0;
        double RightM = 0.0;

        double WidthM() const { return FMath::Max(0.0, RightM - LeftM); }
        bool Contains(double LatM) const { return LatM >= LeftM && LatM <= RightM; }
    };

    // Open lateral corridors at one future time horizon slice t_k.
    struct FCorridorSlice
    {
        double TimeS = 0.0;
        double StationM = 0.0;
        double TrackLeftBoundM = -4.5;
        double TrackRightBoundM = 4.5;
        int32 NumIntervals = 0;
        TStaticArray<FCorridorInterval, MaxCorridorIntervals> Intervals;
    };

    // Complete zero-allocation 360-degree dynamic occupancy, trajectory prediction & corridor graph.
    struct FSpatialField
    {
        int32 NumNeighbors = 0;
        TStaticArray<FNeighborPrediction, MaxTrackedNeighbors> Neighbors;
        TStaticArray<FCorridorSlice, NumCorridorSlices> CorridorSlices;
        FAerodynamicWakeSample Wake;

        // Indices into Neighbors[] (INDEX_NONE when sector is empty).
        int32 ClosestAheadIdx = INDEX_NONE;
        int32 ClosestInlineAheadIdx = INDEX_NONE;
        int32 ClosestSideIdx = INDEX_NONE;
        int32 ClosestLeftSideIdx = INDEX_NONE;
        int32 ClosestRightSideIdx = INDEX_NONE;
        int32 ClosestBehindIdx = INDEX_NONE;
        int32 ClosestRearLeftIdx = INDEX_NONE;
        int32 ClosestRearRightIdx = INDEX_NONE;

        double NearestGapM = 999.0;
        double MinOverallTtcS = 99.0;
        double EgoSafeLeftBoundM = -4.5;
        double EgoSafeRightBoundM = 4.5;
        bool bHas3WideThreat = false;

        void Reset()
        {
            NumNeighbors = 0;
            Wake = {};
            ClosestAheadIdx = INDEX_NONE;
            ClosestInlineAheadIdx = INDEX_NONE;
            ClosestSideIdx = INDEX_NONE;
            ClosestLeftSideIdx = INDEX_NONE;
            ClosestRightSideIdx = INDEX_NONE;
            ClosestBehindIdx = INDEX_NONE;
            ClosestRearLeftIdx = INDEX_NONE;
            ClosestRearRightIdx = INDEX_NONE;
            NearestGapM = 999.0;
            MinOverallTtcS = 99.0;
            EgoSafeLeftBoundM = -4.5;
            EgoSafeRightBoundM = 4.5;
            bHas3WideThreat = false;
            for (int32 K = 0; K < NumCorridorSlices; ++K)
            {
                CorridorSlices[K] = {};
            }
        }
    };

    // Candidate lane safety evaluation output over the 3.5 s predictive horizon.
    struct FCandidateLaneSafety
    {
        double MinTtcS = 99.0;
        double MinLatClearanceM = 99.0;
        double MaxOverlapProb = 0.0;
        double WorstCorridorMarginM = 99.0;
        int32 BlockingCarIndex = INDEX_NONE;
        bool bCorridorOpen = true;
        bool bBrakingZoneOverlapSafe = true;
    };

    // Exact Displaced-Arc Coupled ggv off-line braking/cornering solver result.
    struct FDisplacedArcResult
    {
        double SpeedCapMps = 0.0;           // 0 = uncapped
        double PeakEffectiveCurvInvM = 0.0; // Peak |kappa_eff| along displaced path
        double MinApexSpeedMps = 0.0;       // Lowest displaced-arc corner limit ahead
        double StraightBrakeDecelMps2 = 0.0;// Straight-line coupled brake capacity used
        bool bActive = false;
    };

    // Per-rival lateral velocity tracker entry stored inside FRacecraftMemory (zero heap).
    struct FTrackedRivalMotion
    {
        int32 CarIndex = INDEX_NONE;
        double PrevLateralM = 0.0;
        double LateralVelMps = 0.0;
        uint32 LastTickStamp = 0;
    };
}
