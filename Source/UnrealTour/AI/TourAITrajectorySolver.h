#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "../TourRoute.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

namespace TourAI
{
    // Exact Displaced-Arc Curvature + Coupled Friction-Ellipse ggv Off-Line Braking Solver
    // (RFC-AI-3.0-Racecraft Section 2.3).
    // Replaces AI 2.0's punitive 0.68x straight-line braking penalty with true 2D displaced path
    // curvature and coupled friction-ellipse backward speed integration:
    //   - 100% straight-line braking capacity on straight approach (|kappa_eff| ~ 0)
    //   - Exact friction-ellipse decel taper (1 - r_lat^2)^p as the car turns into a tighter inside arc
    //   - Full legal asphalt width clamping from FTourCircuitSurvey::HalfWidthsCm
    //   - Strictly 0 heap allocations per tick (TStaticArray<..., 31>, < 15 us CPU).
    class FTourAITrajectorySolver
    {
    public:
        struct FOffLineSolveInput
        {
            const TourDrive::FRoute* Line = nullptr;
            const TourBrakePlanner::FRouteBrakePlan* SharedPlan = nullptr;
            const double* CenterHalfWidthsM = nullptr;
            int32 NumHalfWidths = 0;

            TourBrakePlanner::FBrakeEnvelope BrakeEnv;
            double LateralUse = 0.88;
            double BrakeUse = 0.90;
            double DownforceUse = 0.90;
            double TrailBrakeExponent = 0.70;
            double VehicleHalfWidthM = 1.0;

            double HereAlongM = 0.0;
            double CurrentSpeedMps = 0.0;
            double CurrentOffsetM = 0.0;
            double TargetOffsetM = 0.0;
            double TargetTrackLateralM = 0.0;
            bool bUseTrackCenterlineLat = false;
            double BlendRateMps = 2.5;
            double DirtyAirDownforceScale = 1.0;
            bool bSteep3DCircuit = false;
            FAITireThermalSnapshot Thermal;
        };

        // Solve exact displaced-arc curvature and coupled friction-ellipse braking speed cap
        // across [0, 180 m] ahead of HereAlongM. Zero heap allocations.
        static FDisplacedArcResult SolveDisplacedArcBraking(const FOffLineSolveInput& Input);

        // Compute legal lateral offset clamp at a given station using full asphalt width from
        // FTourCircuitSurvey::HalfWidthsCm (releasing AI 2.0's artificial 3.50 m cap).
        static double ClampRacecraftOffsetToLegalAsphalt(
            double PlannedOffsetM,
            double DesiredLineOffsetM,
            double TrackHalfWidthM,
            double VehicleHalfWidthM,
            double EdgeMarginM = 0.85);
    };
}
