#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"
#include "../TourRoute.h"

namespace TourDrive
{
    struct FAIDifficultyProfile;
    struct FRacecraftInput;
    struct FVehicleEnvelope;
}

namespace TourAI
{
    // AI 4.3 Wave 1: Unified 4-Constraint Physical Longitudinal Arbitrator (7 Layers -> 1).
    // Consolidates all longitudinal speed/pedal capping into ONE orthogonal physical envelope:
    //   v_goal(s) = min(v_grip_ellipse, v_brake_kinematic, v_gap_ttc, v_thermal_envelope)
    // - Single dirty-air deduction via FAIVehicleCapabilityView (no 4x stacking)
    // - Merged straight/curved slipstream braking + displaced-arc friction-ellipse integration
    // - P0-05 240 m yellow-flag kinematic stop constraint d_stop = v^2/(2*a_brk_eff) + 0.25*v + 6 m
    // - Single universal thermal/power-to-weight stability envelope (ZERO Car.bGT3 branches!)
    // Pure C++, zero heap allocations, deterministic.
    namespace LongitudinalCal
    {
        // [Physical] Universal thermal-grip & high-speed power-to-weight stability constants (no Car.bGT3).
        inline constexpr double RearFlashOnsetC            = 132.0; // deg C: above clean solo peaks (108-120 C)
        inline constexpr double SevereFlashOnsetC          = 142.0; // deg C: progressive linked-corner flash margin
        inline constexpr double HotRearGoalSlopePerC       = 0.0018;// 1/deg C
        inline constexpr double SevereFlashGoalSlopePerC   = 0.0042;// 1/deg C
        inline constexpr double HotRearGoalMinScale        = 0.80;  // dimensionless
        inline constexpr double HotRearThrottleSlopePerC   = 0.022; // 1/deg C
        inline constexpr double HotRearThrottleMinScale    = 0.35;  // dimensionless
        inline constexpr double HotRearSlipOnsetRad        = 0.075; // rad
        inline constexpr double HotRearSlipFullRad         = 0.095; // rad
        // [Physical] Universal power-to-weight yaw-guard throttle floor (replaces !Car.bGT3 PowerNorm*).
        inline constexpr double YawGuardThrottleFloorBase  = 0.62;  // dimensionless: stabilizing floor at RefPowerToWeight
        inline constexpr double YawGuardRefPowerToWeight   = 310.0; // W/kg: reference race GT power-to-weight
        inline constexpr double YawGuardThrottleFloorMin   = 0.28;  // dimensionless: high-power AWD/hypercar floor
        // [Physical] Unified braking lookahead parameters (replaces SlipstreamBrakeCal 8-point LUT).
        inline constexpr double BrakeLookaheadStepM        = 18.0;  // m: continuous forward horizon step (18..180 m)
        inline constexpr int32  BrakeLookaheadSteps        = 10;    // 10 * 18 m = 180 m horizon
        inline constexpr double BrakeMarginScale           = 0.88;  // dimensionless: single usable brake margin
        inline constexpr double CommittedWakeExemptDraft   = 0.35;  // dimensionless: out-of-wake attacker exemption
        // [Physical] Off-line cap slew rates (m/s^2).
        inline constexpr double OffLineDropSlewMps2        = 38.0;  // m/s^2
        inline constexpr double OffLineRiseNominalMps2     = 18.0;  // m/s^2
        inline constexpr double OffLineRiseTwoWideExitMps2 = 32.0;  // m/s^2
        // [Physical] P0-05 yellow-flag kinematic stop margin.
        inline constexpr double YellowFlagReactionTimeS    = 0.25;  // s
        inline constexpr double YellowFlagStopPadM         = 6.0;   // m
        inline constexpr double YellowFlagEmergencyPadM    = 14.0;  // m
        // [Physical] P1-04 Unified Post-Finish CooldownCruise parameters (replaces BenchmarkTargetKph!).
        inline constexpr double CooldownComfortDecelMps2   = 2.45;  // m/s^2 (<= 0.25 g smooth straight cruise decel)
        inline constexpr double CooldownEmergencyBrakeCap  = 0.55;  // dimensionless: lifted 0.18 -> 0.55 for 270+ kph T1 safety
        inline constexpr double CooldownNormalBrakeCap     = 0.24;  // dimensionless: smooth <= 0.25 g normal cruise brake
        inline constexpr double CooldownMaxThrottle        = 0.28;  // dimensionless: gentle cruise throttle
        inline constexpr double CooldownLookaheadHorizonM  = 210.0; // m: T1 braking lookahead from 270+ kph finish crossing
        inline constexpr double CooldownLookaheadStepM     = 15.0;  // m: forward sample spacing along SharedHighBrakePlan
        inline constexpr double CooldownCornerSafetyScale  = 0.88;  // dimensionless: conservative cornering margin on cooldown lap
    }

    // P1-04: Unified Post-Finish CooldownCruise input/output (shared by Spectate Car 0, Player auto-cruise, & AI 1..7).
    struct FCooldownCruiseInput
    {
        const TourDrive::FRoute* Route = nullptr;
        const TourBrakePlanner::FRouteBrakePlan* SharedPlan = nullptr;
        double RoadAlongCm = 0.0;
        int32 RoadEdge = 0;
        double TrackHalfWidthM = 7.2;
        double CarHalfWidthM = 1.0;
        double EgoStationM = 0.0;
        double EgoLateralM = 0.0;
        double SpeedMps = 0.0;
        double MaxCruiseSpeedKph = 115.0;
        double EffectiveBrakeDecelMps2 = 12.0;
        const FCarKinematicInput* NearbyCars = nullptr;
        int32 NumNearbyCars = 0;
        int32 EgoCarIndex = 0;
    };

    struct FCooldownCruiseOutput
    {
        double TargetSpeedKph = 85.0;
        double SafeCornerSpeedKph = 85.0;
        double AvoidLateralM = 0.0;
        float Throttle = 0.0f;
        float Brake = 0.0f;
        bool bEmergencyCornerBraking = false;
    };

    // Persistent longitudinal controller state owned by FRacingDriver (pure POD, zero heap).
    struct FLongitudinalArbitratorState
    {
        double SmoothedUndersteerTrim = 0.0;
        double SmoothedOffLineCapMps = 0.0;
        double SmoothedFollowCapMps = 0.0;
        double FilteredCmdAccelMps2 = 0.0;
        double FilteredLatAccelMps2 = 0.0;
        double FilteredFrontSlipAbs = 0.0;
        double PrevSideMps = 0.0;
        double SteadyBrakeTimeS = 0.0;
        double TimeSinceThrottleS = 1.0;
        double TimeSinceBrakeS = 1.0;
        double PrevThrottle = 0.0;
        double PrevBrake = 0.0;
        bool bHasDriven = false;

        void Reset()
        {
            *this = FLongitudinalArbitratorState{};
        }
    };

    struct FLongitudinalArbitratorInput
    {
        double SafeDt = 1.0 / 60.0;
        const TourDrive::FRoute* Line = nullptr;
        const TourBrakePlanner::FRouteBrakePlan* SharedPlan = nullptr;
        const TArray<double>* Speed = nullptr;
        const TArray<double>* Curvature = nullptr;
        const TArray<double>* CenterHalfWidthsM = nullptr;
        const TourDrive::FVehicleEnvelope* Car = nullptr;
        const TourDrive::FAIDifficultyProfile* Profile = nullptr;
        const TourDrive::FRacecraftInput* ActiveRacecraft = nullptr;
        FAIVehicleCapabilityView Capability;
        FAITireThermalSnapshot EffectiveThermal;

        TourDrive::FProjection Here;
        FVector2D Velocity = FVector2D::ZeroVector;
        double SpeedMps = 0.0;
        double ForwardV = 0.0;
        double SideMps = 0.0;
        double YawRate = 0.0;
        double Slip = 0.0;
        double RearSlip = 0.0;
        double FrontSlip = 0.0;
        double Stress = 0.0;
        double Confidence = 1.0;
        double FilteredSteerRad = 0.0;
        double CurrentLateralOffsetM = 0.0;
        double TargetLateralOffsetM = 0.0;
        double CurrentTrackLateralM = 0.0;
        double AppliedOffsetM = 0.0;
        double LateralOffsetBlendRateMps = 2.5;
        double CrossTrackM = 0.0;
        double OutwardErrM = 0.0;
        double FrontUndersteerExcessRad = 0.0;
        double HighSpeedYawGuardW = 0.0;
        double CbfThrottleScale = 1.0;
        double CbfBrakeFloor = 0.0;
        double ActiveGravelFraction = 0.0;
        double ActiveMaxTireDebris = 0.0;
        bool bCommandingOffLineCorridor = false;
        bool bShiftActive = false;
        // AI 4.3 Wave 2 (P1-05): Per-car + per-corner-ID human skill variance inputs.
        const FTacticalCircuitGraph* CircuitTopology = nullptr;
        int32 CarIndex = 0;
    };

    struct FLongitudinalArbitratorOutput
    {
        // The 4 orthogonal physical upper bounds (m/s) -> VGoalMps = min(all 4).
        double VGripEllipseMps = 0.0;
        double VBrakeKinematicMps = 0.0;
        double VGapTtcMps = 0.0;
        double VThermalEnvelopeMps = 0.0;
        double VGoalMps = 0.0;

        float Throttle = 0.0f;
        float Brake = 0.0f;
        double TargetKph = 0.0;
        double PlannedSpeedMps = 0.0;
        double OffLineSpeedCapMps = 0.0;
        double RacecraftSpeedCapMps = 0.0;
        double LateralUtilRatio = 0.0;
        double TrailBrakeShare = 0.0;
        double LocalCurvInvM = 0.0;
        bool bOffLineBrakeCompActive = false;
        bool bTrailBraking = false;
    };

    class FTourAILongitudinalArbitrator
    {
    public:
        // Compute exact P0-05 kinematic stopping distance d_stop = v^2 / (2*a_brk_eff) + 0.25*v + 6 m.
        static double ComputeYellowFlagStopDistM(double SpeedMps, double EffectiveBrakeDecelMps2);

        // Compute P0-05 yellow-flag safe speed ceiling given obstacle gap & speed.
        static double ComputeYellowFlagSpeedCapMps(
            double BumperGapM, double EgoSpeedMps, double ObstacleSpeedMps, double EffectiveBrakeDecelMps2);

        // Execute the unified 4-constraint physical longitudinal arbitrator & pedal shaper.
        static FLongitudinalArbitratorOutput Evaluate(
            const FLongitudinalArbitratorInput& In,
            FLongitudinalArbitratorState& State);

        // AI 4.3 Wave 2 (P1-04): Unified SharedHighBrakePlan-grounded CooldownCruise controller
        // shared across Spectate Car 0, Player auto-cruise, and AI Participants 1..7 (zero BenchmarkTargetKph!).
        static FCooldownCruiseOutput EvaluateCooldownCruise(const FCooldownCruiseInput& In);
    };
}
