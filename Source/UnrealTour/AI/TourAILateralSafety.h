#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIFrenetLattice.h"
#include "../TourRoute.h"

namespace TourDrive
{
    struct FAIDifficultyProfile;
    struct FRacecraftInput;
    struct FVehicleEnvelope;
}

namespace TourAI
{
    // AI 4.3 Wave 1: Unified 4-Wheel Yaw Geometric Lateral Safety & Tracking Module.
    // Replaces all 5 duplicate track-boundary calculations across TourRaceSession,
    // TourRacingDriver (2x), TourAIFrenetLattice, and TourAITrajectorySolver with ONE
    // pure function ComputeCornerSafeCorridorM(...), upgrades white-line CBF to exact
    // 4-wheel yaw projection W_eff(psi) with stop-distance width lookahead W_half(s + ds_stop),
    // and houses lateral tracking + steering control extracted cleanly from FRacingDriver::Drive().
    namespace LateralSafetyCal
    {
        // [Physical] Curvature/speed blend windows for unified ComputeCornerEdgeMarginM (reuses
        // TourDrive::LateralControlCalibration edge margin constants directly — zero duplication).
        inline constexpr double CornerCurvStartInvM         = 0.0035;// 1/m
        inline constexpr double CornerCurvFullInvM          = 0.0095;// 1/m
        inline constexpr double HairpinCurvSpanInvM         = 0.0100;// 1/m
        inline constexpr double SweeperSpeedStartMps        = 52.0;  // m/s
        inline constexpr double SweeperSpeedFullMps         = 62.0;  // m/s
        inline constexpr double SweeperCurvStartInvM        = 0.0025;// 1/m
        inline constexpr double SweeperCurvFullInvM         = 0.0055;// 1/m
        // [Physical] Stop-distance width lookahead cap (m) for W_half(s + delta_s_stop).
        inline constexpr double MaxStopWidthLookaheadM      = 45.0;  // m
        // [Physical] Universal post-peak high-speed yaw-guard constants (zero Car.bGT3 branches).
        inline constexpr double YawGuardSpeedOnsetMps       = 32.0;  // m/s (~115 kph)
        inline constexpr double YawGuardSpeedFullMps        = 46.0;  // m/s (~166 kph)
        inline constexpr double YawGuardSlipOnsetRad        = 0.115; // rad (~6.6 deg)
        inline constexpr double YawGuardSlipFullRad         = 0.175; // rad (~10.0 deg)
        inline constexpr double YawGuardMinOvershootRadS    = 0.12;  // rad/s
        inline constexpr double YawGuardFullOvershootRadS   = 0.30;  // rad/s
        inline constexpr double YawGuardExtraDampGainS      = 0.26;  // s
        inline constexpr double YawGuardCountersteerBoost   = 1.95;  // dimensionless
        // [Physical] Universal hot-rear steering-rate damping constants (zero Car.bGT3 branches).
        inline constexpr double HotRearFlashOnsetC          = 132.0; // deg C
        inline constexpr double HotRearSteerDampFullC       = 155.0; // deg C
        inline constexpr double HotRearSlipOnsetRad         = 0.075; // rad
        inline constexpr double HotRearSteerDampPerRad      = 4.5;   // 1/rad
        inline constexpr double HotRearSteerMinScale        = 0.40;  // dimensionless
    }

    // Persistent lateral controller state owned by FRacingDriver (pure POD, zero heap).
    struct FLateralControlState
    {
        double CurrentLateralOffsetM = 0.0;
        double CurrentTrackLateralM = 0.0;
        bool bTrackingCenterlineLat = false;
        double UnifiedCenterlineHoldTimerS = 0.0;
        double PrevHerePlanOffM = 0.0;
        bool bHasPrevHerePlanOff = false;
        double LastActiveQuinticSlope = 0.0;
        double LastActiveQuinticCurvInvM = 0.0;
        FQuinticLateralPoly ActiveExecQuinticPoly;
        double ActiveExecQuinticProgressM = 0.0;
        double ActiveExecQuinticTargetLatM = 0.0;
        bool bHasActiveExecQuintic = false;
        bool bActiveExecQuinticIsReturn = false;
        double ReturnDevM = 0.0;
        double ReturnDevRateMps = 0.0;
        bool bReturnDevInitialized = false;
        double FilteredSteerRad = 0.0;
        double LastAppliedFfWeight = 0.58;
        double LastQuinticCurvFfInvM = 0.0;
        double LastHighSpeedYawGuardW = 0.0;
        double TotalDistanceM = 0.0;

        void Reset()
        {
            *this = FLateralControlState{};
        }
    };

    struct FLateralControlInput
    {
        double SafeDt = 1.0 / 60.0;
        const TourDrive::FRoute* Line = nullptr;
        const TourBrakePlanner::FRouteBrakePlan* SharedPlan = nullptr;
        const TArray<double>* CenterHalfWidthsM = nullptr;
        const TArray<double>* SignedCurvature = nullptr;
        const TourDrive::FVehicleEnvelope* Car = nullptr;
        const TourDrive::FAIDifficultyProfile* Profile = nullptr;
        const TourDrive::FRacecraftInput* ActiveRacecraft = nullptr;
        FAIVehicleCapabilityView Capability;
        FAITireThermalSnapshot EffectiveThermal;

        TourDrive::FProjection Here;
        FVector2D Position = FVector2D::ZeroVector;
        FVector2D Forward = FVector2D(1.0, 0.0);
        FVector2D Velocity = FVector2D::ZeroVector;
        double SpeedMps = 0.0;
        double ForwardV = 0.0;
        double YawRate = 0.0;
        double RearSlip = 0.0;
        double FrontVelAngle = 0.0;
        double Stress = 0.0;
        double Confidence = 1.0;
        double RearCm = 145.0;
        double WheelbaseM = 2.65;
        double SteerLimitDeg = 26.0;
        double TargetLateralOffsetM = 0.0;
        double LateralOffsetBlendRateMps = 2.5;
        double ActiveGravelFraction = 0.0;
        double FilteredLatAccelMps2 = 0.0;
        bool bHasDriven = false;
        bool bReleaseGravelSteerClamp = false;
        // AI 4.3 Wave 2 (P1-05): Per-car + per-corner-ID human skill variance inputs (zero on High & straights).
        const FTacticalCircuitGraph* CircuitTopology = nullptr;
        int32 CarIndex = 0;
    };

    struct FLateralControlOutput
    {
        float Steering = 0.0f;
        double AppliedOffsetM = 0.0;
        double CrossTrackM = 0.0;
        double OutwardErrM = 0.0;
        double FrontUndersteerExcessRad = 0.0;
        double CountersteerRad = 0.0;
        double CbfThrottleScale = 1.0;
        double CbfBrakeFloor = 0.0;
        double HighSpeedYawGuardW = 0.0;
        double KNow = 0.0;
        bool bCommandingOffLineCorridor = false;
        double YawProjectedHalfWidthM = 1.0;
        double StopLookaheadHalfWidthM = 7.2;
    };

    class FTourAILateralSafety
    {
    public:
        // Single source of truth for edge-relative racecraft asphalt clearance margin (m).
        static double ComputeCornerEdgeMarginM(
            double SpeedMps,
            double AbsCurvInvM,
            bool bRelativeOffsetMode = false);

        // Single source of truth for legal safe center half-width (m), replacing all 5 legacy duplicates.
        static double ComputeCornerSafeCorridorM(
            double TrackHalfWidthM,
            double CarHalfWidthM,
            double SpeedMps,
            double AbsCurvInvM,
            bool bRelativeOffsetMode = false);

        // Exact 4-wheel yaw-projected half-width:
        //   W_eff(psi) = (HalfTrackM + TireTreadHalfM) * cos(psi) + max(L_f, L_r) * |sin(psi)|
        // Never returns less than CarHalfWidthM (chassis hull floor at psi=0).
        static double ComputeYawProjectedHalfWidthM(
            double HeadingYawRad,
            double CarHalfWidthM,
            double HalfTrackM,
            double TireTreadHalfM,
            double FrontAxleM,
            double RearAxleM);

        // Longitudinal stopping distance delta_s_stop = v * max(0, sgn(n)*n_dot) / a_y_avail (m).
        static double ComputeLateralStopLookaheadM(
            double CenterLatM,
            double LatVelMps,
            double SpeedMps,
            double AvailLatAccelMps2);

        // Evaluate 4-wheel yaw-projected white-line CBF scalar h_track(s, n, n_dot, psi):
        //   h_track = W_half(s + ds_stop) - W_eff(psi) - Margin - |n| - max(0, sgn(n)*n_dot)^2 / (2*a_y_avail)
        static double ComputeFourWheelYawBarrier(
            double CenterLatM,
            double LatVelMps,
            double HeadingYawRad,
            double LookaheadTrackHalfWidthM,
            double CarHalfWidthM,
            double HalfTrackM,
            double TireTreadHalfM,
            double FrontAxleM,
            double RearAxleM,
            double MarginM,
            double AvailLatAccelMps2);

        // AI 4.3 Wave 2 (P1-05): Deterministic per-car + per-corner-ID human skill variance
        // (replaces legacy 470 m / 730 m sine-wave weaving & pace jitter!).
        // Strictly ZERO on High difficulty and strictly ZERO on straights (straight lateral variance < 0.02 m).
        static FHumanCornerSkillVariance ComputeHumanCornerSkillVariance(
            int32 CarIndex,
            uint8 DifficultyTier,
            double StationM,
            double TrackLengthM,
            const FTacticalCircuitGraph* Topology,
            double LocalAbsCurvInvM,
            double PlannedLineLatM,
            double TrackHalfWidthM,
            double CarHalfWidthM,
            bool bSideBySide);

        // Full lateral control step extracted cleanly from FRacingDriver::Drive().
        static FLateralControlOutput ComputeLateralControl(
            const FLateralControlInput& In,
            FLateralControlState& State);
    };
}
