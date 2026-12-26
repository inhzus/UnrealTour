#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAICircuitTopology.h"

namespace TourAI
{
    // Pure-C++, zero-heap-allocation 2-3 Corner Tactical Planner (RFC-AI-3.0-Racecraft Sections 1.2-1.4, 4.3-4.4).
    // Evaluates 350-650 m multi-corner horizon, race-phase strategy, slipstream pull-out timing
    // (D_pullout), defender line reading, exit-leverage setup, high-speed dirty-air escape lines,
    // Step 13 3-zone tire thermal/wear push-vs-conserve pacing, and deterministic pressure-gated micro-mistakes.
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
            FDriverDNA DriverDNA;
        };

        struct FPressureEvalInput
        {
            FCarKinematicInput Ego;
            int32 LapCount = 0;
            double Dt = 1.0 / 60.0;
            double SafeHalfWidthM = 4.15;
            double PlannedLineLatM = 0.0;
            bool bSideBySide = false;
            bool bActiveDefense = false;
            bool bHighDifficulty = false;
            const FSpatialField* SpatialField = nullptr;
            const FTacticalHorizonPlan* Horizon = nullptr;
            FAITireThermalSnapshot Thermal;
            FDriverDNA DriverDNA;
        };

        // Evaluate 2-3 consecutive corners ahead, race phase, pull-out timing, defender read,
        // Step 13 thermal push/conserve pacing, and dirty-air escape line (0 heap allocs).
        static FTacticalHorizonPlan EvaluateHorizon(const FTacticalEvalInput& Input);

        // Advance the deterministic, zero-heap cognitive pressure integrator and emit bounded,
        // recoverable micro-mistakes ONLY under genuine sustained racing pressure.
        // Hard invariant: ZERO clean-air unforced mistakes (guaranteed on High & all tiers).
        static FPressureMistakeOutput UpdatePressureAndMistakes(
            const FPressureEvalInput& Input,
            FPressureMistakeState& InOutState);
    };
}
