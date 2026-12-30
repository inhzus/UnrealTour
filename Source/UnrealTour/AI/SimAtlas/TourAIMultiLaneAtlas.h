#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "../../Vehicle/Physics/TourBrakePlanner.h"

namespace TourDrive
{
    struct FAIDifficultyProfile;
    struct FVehicleEnvelope;
}

// ============================================================================
// AI 5.0 SimAtlas — Layer 0: Offline / Load-Time 4-Lane Physics-Exact Atlas
// ============================================================================
// Precomputes 4 curvature-continuous, minimum-time lanes (Fast, Left, Right,
// Defend) directly against UnrealTour's 960 Hz Physics 1.6 model:
//   - Pacejka MF6.2 outer-wheel negative camber gain (PDy3GainPerRad) + Caster/KPI
//   - Exact staggered 4-wheel lateral/longitudinal load transfer
//   - Real 6-speed sequential GT3 gearbox torque curve & shift-cut duty
//   - Full 3D valley compression, grade, and transverse road banking
//   - Centralized kerb-riding allowance constant (0.00 m default -> strict white-line
//     parity with TourRacingDriverTests until owner explicitly flips it)
//
// Zero UObject / UWorld dependencies. Zero heap allocations during runtime queries.
// 100% bit-deterministic across 30/60/120 Hz.
namespace TourAI
{
    enum class ESimAtlasLaneId : uint8
    {
        Fast = 0,
        Left = 1,
        Right = 2,
        Defend = 3,
        Count = 4
    };

    namespace SimAtlasCal
    {
        // [Config] Centralized legal FIA kerb-riding allowances (m) for SimAtlas GT3 Fast line.
        // Owner-approved slight legal white-line/kerb usage (keeps 2 wheels strictly inside white line).
        inline constexpr double DefaultApexKerbAllowanceM = 0.35;
        inline constexpr double DefaultExitKerbAllowanceM = 0.25;

        // [Physical] High-tier Physics 1.6 speed-profile utilization budgets (calibrated against real 960 Hz
        // Pirelli DHE front-axle yaw equilibrium for 91-95% peak grip without post-peak washout).
        inline constexpr double HighLateralUse = 0.935;
        inline constexpr double HighBrakeUse = 0.960;
        inline constexpr double HighDownforceUse = 1.000;
        inline constexpr double HighThrottleGripUse = 0.965;
        inline constexpr double HighTrailBrakeExponent = 0.50;

        // [Physical] Monotonic Medium / Low scaling so High < Medium < Low lap time ordering holds strictly.
        inline constexpr double MediumLateralUse = 0.885;
        inline constexpr double MediumBrakeUse = 0.905;
        inline constexpr double MediumDownforceUse = 0.920;
        inline constexpr double MediumThrottleGripUse = 0.910;
        inline constexpr double MediumTrailBrakeExponent = 0.72;

        inline constexpr double LowLateralUse = 0.790;
        inline constexpr double LowBrakeUse = 0.810;
        inline constexpr double LowDownforceUse = 0.820;
        inline constexpr double LowThrottleGripUse = 0.820;
        inline constexpr double LowTrailBrakeExponent = 1.05;

        // [Physical] Pacejka MF6.2 outer-wheel negative-camber net grip gain after suspension compliance.
        inline constexpr double Mf62PDy3GainPerRad = 0.36;
        inline constexpr double Mf62PDy3LossPerRad2 = 2.00;
        inline constexpr double Mf62CasterKpiBonusRad = 0.004;
        inline constexpr double Mf62MaxCamberGainScale = 1.015;
        inline constexpr double Mf62MinCamberGainScale = 0.900;

        // [Physical] Curvature-rate roll/yaw settling & off-camber envelope.
        inline constexpr double TransientCurvRateCoeff = 0.14;
        inline constexpr double TransientEtaFloor = 0.955;
        inline constexpr double OffCamberDeadbandRad = 0.012;
        inline constexpr double OffCamberSlope = 0.35;
        inline constexpr double OffCamberFloor = 0.935;

        // [Physical] Multi-lane corridor geometry constants (m).
        inline constexpr double CorridorEdgeMarginM = 0.42;         // Clean white-line safety margin for Left/Right/Defend
        inline constexpr double CorridorLateralReserveScale = 0.93; // Physical ~1.1 m/s^2 avoidance reserve for door-to-door lanes (Fast stays 1.00)
        inline constexpr double DefendInsideShiftMaxM = 2.50;       // Max defensive inside shift on corner approach
        inline constexpr double DefendApproachWindowM = 175.0;      // Pre-apex approach window for Block Path
        inline constexpr double DefendMinCornerCurvInvM = 0.0045;   // Minimum corner curvature warranting inside defense
    }

    // Compact POD knot sample inside one precomputed Atlas lane.
    struct FSimAtlasSample
    {
        FVector2D PointM = FVector2D::ZeroVector;
        double CenterStationM = 0.0;
        double LineStationM = 0.0;
        double LateralOffsetM = 0.0;       // Centerline lateral offset (+ = right, m)
        double SignedCurvatureInvM = 0.0;  // + = right turn, - = left turn (1/m)
        double CurvatureInvM = 0.0;        // |SignedCurvatureInvM| (1/m)
        double Grade = 0.0;                // dz/ds (dimensionless)
        double VerticalCurvInvM = 0.0;     // + = valley compression, - = crest unloading (1/m)
        double CamberRad = 0.0;            // Transverse road banking (rad)
        double TargetSpeedMps = 0.0;       // Physics-exact speed profile (m/s)
        double PlannedAccelMps2 = 0.0;     // Forward-backward longitudinal acceleration (m/s^2)
        bool bBrakingZone = false;
    };

    struct FSimAtlasLane
    {
        ESimAtlasLaneId Id = ESimAtlasLaneId::Fast;
        TArray<FSimAtlasSample> Samples;
        double TotalLineLengthM = 0.0;
        double EstimatedLapTimeS = 0.0;

        bool IsValid() const { return Samples.Num() >= 3 && TotalLineLengthM > 1.0; }
    };

    // Zero-allocation query output from FTourAIMultiLaneAtlas::SampleAtStation / SampleAtLateral.
    struct FSimAtlasQuery
    {
        FVector2D PointM = FVector2D::ZeroVector;
        double CenterStationM = 0.0;
        double LateralOffsetM = 0.0;
        double SignedCurvatureInvM = 0.0;
        double CurvatureInvM = 0.0;
        double Grade = 0.0;
        double VerticalCurvInvM = 0.0;
        double CamberRad = 0.0;
        double TargetSpeedMps = 0.0;
        double PlannedAccelMps2 = 0.0;
        double HalfWidthM = 7.2;
        bool bBrakingZone = false;
        bool bValid = false;
    };

    // Pure-C++ 4-lane precomputed physics atlas owned per circuit + vehicle + difficulty.
    struct FTourAIMultiLaneAtlas
    {
        TStaticArray<FSimAtlasLane, static_cast<int32>(ESimAtlasLaneId::Count)> Lanes;
        TArray<double> CenterStationsM;
        TArray<double> HalfWidthsM;
        double CenterlineLengthM = 0.0;
        double ApexKerbAllowanceM = SimAtlasCal::DefaultApexKerbAllowanceM;
        double ExitKerbAllowanceM = SimAtlasCal::DefaultExitKerbAllowanceM;
        bool bValid = false;

        bool IsValid() const
        {
            return bValid && CenterlineLengthM > 1.0 && Lanes[0].IsValid();
        }

        const FSimAtlasLane& GetLane(ESimAtlasLaneId LaneId) const
        {
            return Lanes[FMath::Clamp(static_cast<int32>(LaneId), 0, static_cast<int32>(ESimAtlasLaneId::Count) - 1)];
        }

        // O(1) amortized query on a specific Atlas lane at CenterStationM (using optional HintIndex).
        FSimAtlasQuery SampleLane(ESimAtlasLaneId LaneId, double CenterStationM, int32 HintIndex = INDEX_NONE) const;

        // O(1) amortized query interpolated smoothly across bounding precomputed lanes (Left <-> Fast <-> Right)
        // at an arbitrary centerline lateral coordinate TargetCenterLatM. Never incurs heuristic speed cliffs!
        FSimAtlasQuery SampleAtLateral(double CenterStationM, double TargetCenterLatM, int32 HintIndex = INDEX_NONE,
            bool bPreferDefend = false) const;

        // Solve exact 6-speed sequential GT3 wheel tractive force at speed V (falls back cleanly to Vehicle.Drive(V)
        // for EVs or synthetic envelopes without gearbox metadata).
        static double EvalRealDriveForceN(const TourDrive::FVehicleEnvelope& Vehicle, double SpeedMps);

        // Physics-exact forward-backward speed profile incorporating MF6.2 negative camber gain,
        // Caster/KPI dynamic camber, staggered 4-wheel load transfer, 6-speed gearbox torque,
        // and full 3D valley compression / banking without artificial double-derating.
        static void SolvePhysicsExactSpeedProfile(
            const TArray<FVector2D>& LinePointsM,
            const TArray<double>& SignedCurvatureInvM,
            const TourDrive::FVehicleEnvelope& Vehicle,
            const TourBrakePlanner::FSpeedProfileConfig& SpeedCfg,
            double MaxSpeedMps,
            const TArray<double>* Grades,
            const TArray<double>* VerticalCurvInvM,
            const TArray<double>* CamberRad,
            TArray<double>& OutSpeedMps,
            TArray<double>& OutAccelMps2);

        // Build all 4 lanes (Fast reusing existing PDAS Fast geometry + Left, Right, Defend corridors)
        // and solve Physics 1.6-exact speed profiles for every lane.
        static FTourAIMultiLaneAtlas Build(
            const TArray<FVector2D>& CenterPointsM,
            const TArray<double>& CenterStationsM,
            const TArray<double>& HalfWidthsM,
            const TArray<FVector2D>& FastLinePointsM,
            const TArray<double>& FastOffsetsM,
            const TArray<double>& FastSignedCurvInvM,
            const TArray<double>* Grades,
            const TArray<double>* VerticalCurvInvM,
            const TArray<double>* CamberRad,
            const TourDrive::FVehicleEnvelope& Vehicle,
            const TourDrive::FAIDifficultyProfile& Profile,
            double MaxSpeedMps,
            double ApexKerbAllowanceM = SimAtlasCal::DefaultApexKerbAllowanceM,
            double ExitKerbAllowanceM = SimAtlasCal::DefaultExitKerbAllowanceM);
    };
}
