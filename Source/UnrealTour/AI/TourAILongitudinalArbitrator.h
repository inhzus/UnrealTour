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
    // Consolidated physical configuration for unified 4-constraint longitudinal arbitrator & cooldown cruise
    // (Item 355 RFC cleanup: deletes dead BrakeLookaheadStepM/Steps & consolidates empirical scalars).
    struct FLongitudinalConfig
    {
        // Universal thermal-grip & power-to-weight yaw-guard stability
        double RearFlashOnsetC;
        double SevereFlashOnsetC;
        double HotRearGoalSlopePerC;
        double SevereFlashGoalSlopePerC;
        double HotRearGoalMinScale;
        double HotRearThrottleSlopePerC;
        double HotRearThrottleMinScale;
        double HotRearSlipOnsetRad;
        double HotRearSlipFullRad;
        double YawGuardThrottleFloorBase;
        double YawGuardLowSpeedThrottleFloor;
        double YawGuardLowSpeedFloorBlendLoMps;
        double YawGuardLowSpeedFloorBlendHiMps;
        double YawGuardDeepSpinCutLoRad;
        double YawGuardDeepSpinCutHiRad;
        double YawGuardRefPowerToWeight;
        double YawGuardThrottleFloorMin;
        // Braking lookahead & off-line slew
        double BrakeMarginScale;
        double CommittedWakeExemptDraft;
        double OffLineDropSlewMps2;
        double OffLineRiseNominalMps2;
        double OffLineRiseTwoWideExitMps2;
        // P0-05 yellow-flag kinematic stop
        double YellowFlagReactionTimeS;
        double YellowFlagStopPadM;
        double YellowFlagEmergencyPadM;
        // P1-04 CooldownCruise
        double CooldownComfortDecelMps2;
        double CooldownEmergencyBrakeCap;
        double CooldownNormalBrakeCap;
        double CooldownMaxThrottle;
        double CooldownLookaheadHorizonM;
        double CooldownLookaheadStepM;
        double CooldownCornerSafetyScale;
        // Pedal, jerk & friction-circle shaping
        double SpeedFeedbackGainPerS;
        double ForceDeadbandN;
        double LateBrakeMaxShiftM;
        double LateBrakeMaxScale;
        double TowBoostDraftGainMps;
        double TowBoostAttackFloorMps;
        double FollowSlewMinMps2;
        double FollowSlewMaxMps2;
        double FollowReleaseSlewMps2;
        double HardBufSpeedSlopeS;
        double HardBufMinM;
        double HardBufMaxNormM;
        double HardBufMaxHighSpeedM;
        double SlipGainCool;
        double SlipGainHot;
        double PedalUnderGoalGain;
        double PedalUnderGoalMaxBoost;
        double BrakeAttackEmergencyPerS;
        double BrakeAttackStraightPerS;
        double BrakeAttackCornerHighPerS;
        double BrakeAttackRipplePerS;
        double ThrottleOffDecayPerS;
        double ThrottleReleaseRatePerS;
    };

    namespace LongitudinalCal
    {
        // Publicly audited usable brake margin (referenced by TourAI4ControlTests).
        inline constexpr double BrakeMarginScale = 0.88;

        inline constexpr FLongitudinalConfig Cfg = {
            .RearFlashOnsetC            = 132.0,
            .SevereFlashOnsetC          = 142.0,
            .HotRearGoalSlopePerC       = 0.0018,
            .SevereFlashGoalSlopePerC   = 0.0042,
            .HotRearGoalMinScale        = 0.80,
            .HotRearThrottleSlopePerC   = 0.022,
            .HotRearThrottleMinScale    = 0.35,
            .HotRearSlipOnsetRad        = 0.075,
            .HotRearSlipFullRad         = 0.095,
            .YawGuardThrottleFloorBase  = 0.33,
            .YawGuardLowSpeedThrottleFloor = 0.15,
            .YawGuardLowSpeedFloorBlendLoMps = 22.0,
            .YawGuardLowSpeedFloorBlendHiMps = 34.0,
            .YawGuardDeepSpinCutLoRad   = 0.24,
            .YawGuardDeepSpinCutHiRad   = 0.38,
            .YawGuardRefPowerToWeight   = 310.0,
            .YawGuardThrottleFloorMin   = 0.12,
            .BrakeMarginScale           = BrakeMarginScale,
            .CommittedWakeExemptDraft   = 0.35,
            .OffLineDropSlewMps2        = 38.0,
            .OffLineRiseNominalMps2     = 18.0,
            .OffLineRiseTwoWideExitMps2 = 32.0,
            .YellowFlagReactionTimeS    = 0.25,
            .YellowFlagStopPadM         = 6.0,
            .YellowFlagEmergencyPadM    = 14.0,
            .CooldownComfortDecelMps2   = 2.45,
            .CooldownEmergencyBrakeCap  = 0.55,
            .CooldownNormalBrakeCap     = 0.24,
            .CooldownMaxThrottle        = 0.28,
            .CooldownLookaheadHorizonM  = 210.0,
            .CooldownLookaheadStepM     = 15.0,
            .CooldownCornerSafetyScale  = 0.88,
            .SpeedFeedbackGainPerS      = 2.2,
            .ForceDeadbandN             = 35.0,
            .LateBrakeMaxShiftM         = 5.5,
            .LateBrakeMaxScale          = 1.048,
            .TowBoostDraftGainMps       = 3.6,
            .TowBoostAttackFloorMps     = 2.4,
            .FollowSlewMinMps2          = 14.0,
            .FollowSlewMaxMps2          = 42.0,
            .FollowReleaseSlewMps2      = 18.0,
            .HardBufSpeedSlopeS         = 0.052,
            .HardBufMinM                = 1.85,
            .HardBufMaxNormM            = 2.95,
            .HardBufMaxHighSpeedM       = 3.85,
            .SlipGainCool               = 6.5,
            .SlipGainHot                = 10.5,
            .PedalUnderGoalGain         = 0.18,
            .PedalUnderGoalMaxBoost     = 0.35,
            .BrakeAttackEmergencyPerS   = 26.0,
            .BrakeAttackStraightPerS    = 20.0,
            .BrakeAttackCornerHighPerS  = 15.0,
            .BrakeAttackRipplePerS      = 1.8,
            .ThrottleOffDecayPerS       = 28.0,
            .ThrottleReleaseRatePerS    = 22.0
        };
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
        // Wave 2B: Lock-free 2048x64 wetness view & 60 Hz continuous wet grip state (strictly neutral when dry).
        const TourWetness::FTrackWetnessFieldView* WetnessField = nullptr;
        double PerceivedWetness = 0.0;
        double LocalWetMuRatio = 1.0;
        double LocalHydroScale = 1.0;
        double LocalWaterDragN = 0.0;
        double HotRearFlashOnsetC = 132.0;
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
