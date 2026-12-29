#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "../TourRoute.h"
#include "../Vehicle/Physics/TourBrakePlanner.h"

namespace TourAI
{
    // Shared cached V / Base / U cornering line-family basis (RFC Section 4.2).
    // Built once per (circuit, difficulty, vehicle corridor) and shared across all grid cars
    // so V-line (+1.0), Base (0.0), and U-line (-1.0) drivers achieve >= 0.45 m genuine
    // geometric differentiation with zero per-tick allocations and strict asphalt-limit safety.
    struct FCircuitLineFamilyBasis
    {
        TArray<FVector2D> CenterPointsM;
        TArray<FVector2D> CenterRightNormals;
        TArray<double> BaseOffsetsM;
        TArray<double> ULineOffsetsM;
        TArray<double> VLineOffsetsM;
        TArray<FVector2D> BasePointsM;
        TArray<double> BaseSignedCurvInvM;
        double CornerSpreadMaxM = 0.0;     // Peak |V - U| lateral spread in corners (m)
        double CornerSpreadMedianM = 0.0;  // Median |V - U| lateral spread in corners (m)

        bool IsValid() const { return CenterPointsM.Num() >= 3 && BaseOffsetsM.Num() == CenterPointsM.Num(); }
    };

    // AI 4.5 Pillar 1: Unified Coupled Dual-Axle Friction-Circle Backward Feasible Speed Solver.
    // Directly consumes TourTireMF62 staggered axle load sensitivity, TourAero (incl. Physics 1.3
    // circuit trim, duct drag & asymmetric dirty-air downforce loss), 3D banking/grade/vertical
    // curvature, TourWetPhysics per-wheel L/R mu + NASA TN D-2056 hydroplaning, and Physics 1.3
    // wear/blister snapshots along the actual C^2 planned path (zero empirical speed discounts,
    // strictly 0 heap allocations per tick).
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
            double CurrentLatVelMps = 0.0;
            double CurrentOffsetM = 0.0;
            double TargetOffsetM = 0.0;
            double TargetTrackLateralM = 0.0;
            double CurrentTrackLateralM = 0.0;
            bool bHasCurrentTrackLateral = false;
            bool bUseTrackCenterlineLat = false;
            bool bSideBySide = false;
            bool bActiveInsideDefense = false;
            double BlendRateMps = 2.5;
            double DirtyAirDownforceScale = 1.0;
            double DirtyAirFrontDownforceScale = 1.0;
            double DirtyAirRearDownforceScale = 1.0;
            double DirtyAirDragScale = 1.0;
            double LiveDraft = 0.0;
            const FQuinticLateralPoly* QuinticPoly = nullptr;
            FAITireThermalSnapshot Thermal;
            // Wave 2B: Lock-free 2048x64 wetness view & mounted tire compound wet specs for 31-point (s,d) puddle braking.
            const TourWetness::FTrackWetnessFieldView* WetnessField = nullptr;
            TourWetPhysics::FTireWetDrainSpec WetDrainSpec = TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
            double DryMuBaseline = 1.58;
            double WetMuBaseline = 0.78;
            double HalfTrackM = 0.85;
            double NominalWheelLoadN = 3200.0;
            double TireWidthM = 0.32;
            double PerceivedWetness = -1.0;
            bool bPlanBakedWet = false;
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

        // Build (or retrieve from deterministic process cache) the 3-basis V/Base/U line family
        // for a circuit + base racing-line config. Shared immutably across all cars on the grid.
        static TSharedRef<const FCircuitLineFamilyBasis> GetOrBuildLineFamilyBasis(
            const TArray<FVector2D>& CenterPointsM,
            const TArray<double>& CenterStationsM,
            const TArray<double>& HalfWidthsM,
            const TArray<double>& LeftKerbBonusM,
            const TArray<double>& RightKerbBonusM,
            const TourBrakePlanner::FRacingLineConfig& BaseConfig,
            const TArray<double>* LeftExitKerbBonusM = nullptr,
            const TArray<double>* RightExitKerbBonusM = nullptr);

        // Blend a driver's nominal racing line from (Line_U, Line_Base, Line_V) using LineStyleVU in [-1..+1].
        // When |LineStyleVU| < 1e-4, returns Line_Base bit-identically (preserving solo 3.0-B pace).
        static void BlendLineFamily(
            const FCircuitLineFamilyBasis& Basis,
            double LineStyleVU,
            TArray<FVector2D>& OutLinePointsM,
            TArray<double>& OutOffsetsM,
            TArray<double>& OutSignedCurvatureInvM);
    };
}
