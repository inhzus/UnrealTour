#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "TourAICircuitTopology.h"

namespace TourAI
{
    // Pure-C++, zero-heap-allocation 2-3 Corner Tactical Planner (RFC-AI-3.0-Racecraft Sections 1.2-1.4).
    // Evaluates 350-650 m multi-corner horizon, race-phase strategy, slipstream pull-out timing
    // (D_pullout), defender line reading, exit-leverage setup, and high-speed dirty-air escape lines.
    class FTourAITacticalPlanner
    {
    public:
        struct FTacticalEvalInput
        {
            FCarKinematicInput Ego;
            int32 LapCount = 0;
            int32 LapGoal = 0;
            double TotalProgressM = 0.0;
            double GridLateralOffsetM = 0.0;
            double SafeHalfWidthM = 4.15;
            double PlannedLineLatM = 0.0;
            double UpcomingSignedCurvInvM = 0.0;
            double NearCurvAbs = 0.0;
            double MidCurvAbs = 0.0;
            double SideBySideClearanceM = 1.05;
            double DefenseAssertiveness = 0.55;
            const FSpatialField* SpatialField = nullptr;
            const FTrackPreviewView* TrackPreview = nullptr;
            FAITireThermalSnapshot Thermal;
        };

        // Evaluate 2-3 consecutive corners ahead, race phase, pull-out timing, defender read,
        // and dirty-air escape line into a stack-allocated FTacticalHorizonPlan (0 heap allocs).
        static FTacticalHorizonPlan EvaluateHorizon(const FTacticalEvalInput& Input);
    };
}
