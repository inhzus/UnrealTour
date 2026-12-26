#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "../Track/TourCircuitSurvey.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

namespace TourAI
{
    // Track-agnostic Multi-Corner Tactical Graph (RFC-AI-3.0-Racecraft Section 1.1 & 1.2).
    // Built ONCE per circuit at Plan() time purely from FTourCircuitSurvey + FRouteBrakePlan
    // with ZERO hardcoded corner names or station indices.
    // Immutable after Build(); all runtime queries are O(log C) with strictly 0 heap allocations.
    struct FTacticalCircuitGraph
    {
        double TrackLengthM = 0.0;
        TArray<FTacticalCornerNode> Corners;
        TArray<FTacticalStraightNode> Straights;

        bool IsValid() const { return TrackLengthM > 1.0 && !Corners.IsEmpty(); }
        void Reset()
        {
            TrackLengthM = 0.0;
            Corners.Reset();
            Straights.Reset();
        }

        // Build the complete tactical graph purely from solved brake-plan samples & road widths.
        // Optional Survey provides bend geometry and 3D grade/width verification when available.
        static FTacticalCircuitGraph Build(
            const TourBrakePlanner::FRouteBrakePlan& Plan,
            const double* HalfWidthsM,
            int32 NumHalfWidths,
            double InTrackLengthM,
            const TourCircuit::FTourCircuitSurvey* Survey = nullptr,
            double RefCarWidthM = 2.0);

        // Find the next 1..TacticalHorizonCorners (up to 3) upcoming corners within MaxHorizonM
        // ahead of StationM (wrapping cleanly across start/finish). Zero heap allocations.
        int32 QueryHorizon(
            double StationM,
            double MaxHorizonM,
            TStaticArray<FHorizonCornerRef, TacticalHorizonCorners>& OutHorizon) const;

        // Find the corner currently being negotiated ([BrakePointM - 25 m, ExitStationM])
        // or the next upcoming corner index (for deterministic per-corner defense/feint resets).
        int32 FindActiveOrNextCornerIndex(double StationM) const;

        // Find the corner node whose [EntryStationM - PadM, ExitStationM + PadM] or apex is closest
        // to QueryStationM (helper for unit tests & diagnostics; zero heap allocations).
        const FTacticalCornerNode* FindCornerNearStation(double QueryStationM, double MaxDistM = 120.0) const;
    };
}
