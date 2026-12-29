#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"

namespace TourAI
{
    // Pure-C++, zero-heap-allocation 360-degree dynamic occupancy, realistic 65-70 m GT3
    // aerodynamic wake model, 2-4 s kinodynamic trajectory predictor, and dynamic free-corridor
    // slice graph. Designed for <= 0.45 ms/tick across 8-car grids and 100% determinism.
    class FTourAISpatialField
    {
    public:
        // Wrap signed longitudinal separation (Other - Ego) onto [-TrackLengthM/2, +TrackLengthM/2).
        static double WrapStationDeltaM(double EgoStationM, double OtherStationM, double TrackLengthM);

        // Compute realistic aerodynamic wake factor [0..1] for a lead car ahead at BumperGapM.
        // Uses real vehicle FAIVehicleCapabilityView wake envelope when supplied (zero GT3Race() hardcode).
        static double ComputeWakeFactor(
            double BumperGapM,
            double AbsLateralDeltaM,
            double EgoSpeedMps,
            double LeadHalfWidthM,
            double* OutWakeHalfWidthM = nullptr,
            const FAIVehicleCapabilityView* Capability = nullptr);

        // Wave 2B: Compute physical rooster-tail water spray factor S_spray [0..1] directly from
        // existing aerodynamic wake DraftFactor, lead-car surface wetness [0..1], and lead speed (m/s).
        // Strictly 0.0 when dry or outside the wake cone (zero extra O(N^2) cost).
        static double ComputeSprayFactor(
            double DraftFactor,
            double LeadWetness01,
            double LeadSpeedMps);

        // Compute symmetric maximum aerodynamic wake draft [0..1] for Ego across AllCars.
        // Shared verbatim by BuildSpatialField (AI Car 1..7) and Human Car 0 in TourModeDrive.cpp
        // to guarantee bit-identical (<= 1e-6) Human vs AI slipstream/dirty-air parity.
        static double ComputeMaxWakeDraft(
            const FCarKinematicInput& Ego,
            const FCarKinematicInput* AllCars,
            int32 NumCars,
            double TrackLengthM,
            FAerodynamicWakeSample* OutSample = nullptr,
            const FAIVehicleCapabilityView* Capability = nullptr);

        // Compute full legal asphalt safe half-width for multi-car racecraft (releasing full survey width
        // instead of AI 2.0's artificial 3.45 m cap while keeping all 4 wheels strictly inside track limits).
        static double ComputeLegalSafeHalfWidthM(double TrackHalfWidthM, double EgoHalfWidthM, double EdgeMarginM = 0.85);

        // AI 4.5 Pillar 3: Deterministic symmetric ORCA-style 2-car lateral half-plane partition.
        // Guarantees bit-identical SplitPlaneLatM for car i and car j with zero inter-car communication.
        static FReciprocalCorridor ComputeReciprocalHalfPlane(
            double EgoLatM, double EgoHalfWidthM, int32 EgoCarIndex,
            double RivalLatM, double RivalHalfWidthM, int32 RivalCarIndex,
            double SafeHalfWidthM, double DoorMarginM);

        // Sample track reference speed, signed curvature, optimal line offset, half-width, planned accel,
        // and optional vertical curvature (1/m; + valley, - crest) at any wrapped CenterStationM
        // using O(log N) binary search (zero heap allocations).
        static void SampleTrackPreview(
            const FTrackPreviewView& Preview,
            double StationM,
            double& OutSpeedMps,
            double& OutSignedK,
            double& OutPlanLatM,
            double& OutHalfWidthM,
            double& OutPlannedAccelMps2,
            double* OutVertCurvInvM = nullptr);

        // Build complete 360-degree spatial field, 3.5 s kinodynamic neighbor predictions,
        // aerodynamic wake sample, and 8-horizon dynamic corridor slice graph in OutField.
        // Zero heap allocations; caller owns OutField (stack or pre-allocated member).
        static void BuildSpatialField(
            const FCarKinematicInput& Ego,
            const FCarKinematicInput* AllCars,
            int32 NumCars,
            const FTrackPreviewView& Preview,
            FSpatialField& OutField);

        // [Physical] s: default curved-road transition feasibility horizon for EvaluateCandidateLane
        // (Item 328 Wave 3: shortened from 3.50 s / ~220 m constant-lateral rollout to 1.50 s quintic transition).
        static constexpr double CandidateLaneFeasibilityHorizonS = 1.50;

        // Evaluate a candidate maneuver lane (TargetTrackLatM, BlendRateMps) against actual curved road
        // half-widths and every predicted neighbor in SpatialField over [0, HorizonTimeS] (default 1.50 s)
        // along a smooth C^2 quintic transition to obtain continuous TTC, lateral clearance,
        // overlap probability, and corridor feasibility.
        static FCandidateLaneSafety EvaluateCandidateLane(
            const FCarKinematicInput& Ego,
            const FSpatialField& SpatialField,
            const FTrackPreviewView& Preview,
            double TargetTrackLatM,
            double BlendRateMps,
            double MinDoorClearanceM,
            int32 IgnoreCarIndex = INDEX_NONE,
            double HorizonTimeS = CandidateLaneFeasibilityHorizonS);
    };
}
