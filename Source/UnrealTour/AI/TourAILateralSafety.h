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
    // Consolidated physical configuration for 4-wheel yaw lateral safety & tracking (Item 355 RFC cleanup).
    struct FLateralSafetyConfig
    {
        double CornerCurvStartInvM;
        double CornerCurvFullInvM;
        double HairpinCurvSpanInvM;
        double SweeperSpeedStartMps;
        double SweeperSpeedFullMps;
        double SweeperCurvStartInvM;
        double SweeperCurvFullInvM;
        double RelativeSweeperSpeedMps;
        double MaxStopWidthLookaheadM;
        double MaxYawProjClampRad;
        double YawGuardSpeedOnsetMps;
        double YawGuardSpeedFullMps;
        double YawGuardHighSpeedBlendLoMps;
        double YawGuardHighSpeedBlendHiMps;
        double YawGuardLowSpeedSlipOnsetRad;
        double YawGuardLowSpeedSlipFullRad;
        double YawGuardSlipOnsetRad;
        double YawGuardSlipFullRad;
        double YawGuardSevereSlipOnsetRad;
        double YawGuardSevereSlipFullRad;
        double YawGuardMinOvershootRadS;
        double YawGuardFullOvershootRadS;
        double YawGuardExtraDampGainS;
        double YawGuardCountersteerBoost;
        double HotRearCatchUnbindSlipLoRad;
        double HotRearCatchUnbindSlipHiRad;
        double SagittaCurvOnsetInvM;
        double SagittaCurvFullInvM;
        double SagittaInsideLatFullM;
        double SagittaEdgeMarginM;
        double SagittaMaxCompM;
        double HotRearFlashOnsetC;
        double HotRearSteerDampFullC;
        double HotRearSlipOnsetRad;
        double HotRearSteerDampPerRad;
        double HotRearSteerMinScale;
        // P1-05 human corner skill variance bands
        double LowEarlyBrakeMinM;
        double LowEarlyBrakeMaxM;
        double MedEarlyBrakeMinM;
        double MedEarlyBrakeMaxM;
        double LowApexOffsetMinM;
        double LowApexOffsetMaxM;
        double MedApexOffsetMinM;
        double MedApexOffsetMaxM;
        double LowExitThrottleMin;
        double LowExitThrottleMax;
        double MedExitThrottleMin;
        double MedExitThrottleMax;
        double HumanWhiteLinePadM;
        double HumanBrakeLeadWinM;
        double HumanExitTrailWinM;
        double HumanOutwardBiasProb;
        // Tracking & steering clamps
        double FfPreviewTimeS;
        double FfPreviewMinM;
        double FfPreviewMaxM;
        double UndersteerFfClampRad;
        double StanleyHeadingGain;
        double StanleyHeadingClampRad;
        double StanleyStressCeil;
        double StanleyStressSpan;
        double StanleyMinGripFade;
        double SteerRateBwScale;
        double SteerRateMinRadS;
        double SteerRateMaxRadS;
        // Semantically typed lateral safety & execution constants (RC-5 de-aliasing)
        double MinStopLookaheadLatAccelMps2;
        double HumanExitRampSpanM;
        double HumanPseudoCornerSpanM;
        double ExecQuinticMinValidLenM;
        double ExecQuinticUrgentMinLenM;
        double ExecQuinticMaxLenM;
        double OffsetZeroTolM;
        double LookaheadCurvExtraAheadM;
        double CenterlineReturnLookMinS;
        double CbfMinPeakLatAccelMps2;
        double CbfMinRecoveryLatAccelMps2;
        double CbfMinPeakBrakeAccelMps2;
        double CbfBrakeEvalMinSpeedMps;
        double ThermalBalanceUndersteerGain;
        double StanleyMinSpeedDenomMps;
        double YawGuardFrontClampDisableW;
        // WP3: Proactive wet-edge C^1 soft target clamp & passive wet CBF margin constants
        double WetPlanSoftClampDryInsetM;
        double WetPlanSoftClampFullWetInsetM;
        double WetPlanSoftClampBandM;
        double PassiveWetCbfMaxExtraMarginM;
        // WP4: C^1 transition smoothing & quintic curvature continuity across bUseCenterlineLat switches
        double ModeTransitionTauS;
        double QuinticFfSmoothHz;
        double ExecQuinticResolveTargetTolM;
        double ExecQuinticResolveCurvDamp;
    };

    inline constexpr FLateralSafetyConfig LatSafetyCfg = {
        .CornerCurvStartInvM       = 0.0035,
        .CornerCurvFullInvM        = 0.0095,
        .HairpinCurvSpanInvM       = 0.0100,
        .SweeperSpeedStartMps      = 52.0,
        .SweeperSpeedFullMps       = 62.0,
        .SweeperCurvStartInvM      = 0.0025,
        .SweeperCurvFullInvM       = 0.0055,
        .RelativeSweeperSpeedMps   = 55.0,
        .MaxStopWidthLookaheadM    = 45.0,
        .MaxYawProjClampRad        = 0.55,
        .YawGuardSpeedOnsetMps     = 10.0,
        .YawGuardSpeedFullMps      = 16.0,
        .YawGuardHighSpeedBlendLoMps = 24.0,
        .YawGuardHighSpeedBlendHiMps = 34.0,
        .YawGuardLowSpeedSlipOnsetRad = 0.130,
        .YawGuardLowSpeedSlipFullRad  = 0.185,
        .YawGuardSlipOnsetRad      = 0.115,
        .YawGuardSlipFullRad       = 0.165,
        .YawGuardSevereSlipOnsetRad = 0.175,
        .YawGuardSevereSlipFullRad  = 0.245,
        .YawGuardMinOvershootRadS  = 0.08,
        .YawGuardFullOvershootRadS = 0.28,
        .YawGuardExtraDampGainS    = 0.34,
        .YawGuardCountersteerBoost = 2.05,
        .HotRearCatchUnbindSlipLoRad = 0.125,
        .HotRearCatchUnbindSlipHiRad = 0.165,
        .SagittaCurvOnsetInvM      = 0.0080,
        .SagittaCurvFullInvM       = 0.0150,
        .SagittaInsideLatFullM     = 0.80,
        .SagittaEdgeMarginM        = 0.45,
        .SagittaMaxCompM           = 0.70,
        .HotRearFlashOnsetC        = 132.0,
        .HotRearSteerDampFullC     = 155.0,
        .HotRearSlipOnsetRad       = 0.075,
        .HotRearSteerDampPerRad    = 4.5,
        .HotRearSteerMinScale      = 0.40,
        .LowEarlyBrakeMinM         = 7.0,
        .LowEarlyBrakeMaxM         = 12.0,
        .MedEarlyBrakeMinM         = 4.0,
        .MedEarlyBrakeMaxM         = 7.5,
        .LowApexOffsetMinM         = 0.38,
        .LowApexOffsetMaxM         = 0.60,
        .MedApexOffsetMinM         = 0.25,
        .MedApexOffsetMaxM         = 0.38,
        .LowExitThrottleMin        = 0.88,
        .LowExitThrottleMax        = 0.94,
        .MedExitThrottleMin        = 0.94,
        .MedExitThrottleMax        = 0.98,
        .HumanWhiteLinePadM        = 0.35,
        .HumanBrakeLeadWinM        = 28.0,
        .HumanExitTrailWinM        = 35.0,
        .HumanOutwardBiasProb      = 0.72,
        .FfPreviewTimeS            = 0.14,
        .FfPreviewMinM             = 3.0,
        .FfPreviewMaxM             = 10.0,
        .UndersteerFfClampRad      = 0.062,
        .StanleyHeadingGain        = 0.40,
        .StanleyHeadingClampRad    = 0.055,
        .StanleyStressCeil         = 0.155,
        .StanleyStressSpan         = 0.060,
        .StanleyMinGripFade        = 0.35,
        .SteerRateBwScale          = 0.055,
        .SteerRateMinRadS          = 0.45,
        .SteerRateMaxRadS          = 1.35,
        .MinStopLookaheadLatAccelMps2 = 5.0,
        .HumanExitRampSpanM        = 10.0,
        .HumanPseudoCornerSpanM    = 180.0,
        .ExecQuinticMinValidLenM   = 5.0,
        .ExecQuinticUrgentMinLenM  = 8.0,
        .ExecQuinticMaxLenM        = 120.0,
        .OffsetZeroTolM            = 0.05,
        .LookaheadCurvExtraAheadM  = 10.0,
        .CenterlineReturnLookMinS  = 0.05,
        .CbfMinPeakLatAccelMps2    = 8.0,
        .CbfMinRecoveryLatAccelMps2 = 5.0,
        .CbfMinPeakBrakeAccelMps2  = 8.0,
        .CbfBrakeEvalMinSpeedMps   = 10.0,
        .ThermalBalanceUndersteerGain = 1.5,
        .StanleyMinSpeedDenomMps   = 10.0,
        .YawGuardFrontClampDisableW = 0.05,
        .WetPlanSoftClampDryInsetM = 0.14,
        .WetPlanSoftClampFullWetInsetM = 0.34,
        .WetPlanSoftClampBandM     = 0.38,
        .PassiveWetCbfMaxExtraMarginM = 0.14,
        .ModeTransitionTauS        = 0.15,
        .QuinticFfSmoothHz         = 20.0,
        .ExecQuinticResolveTargetTolM = 0.45,
        .ExecQuinticResolveCurvDamp = 0.85
    };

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
        // WP4: Smooth C^1 transition state across bUseCenterlineLat mode switches (strictly neutral on clean dry solo).
        double SmoothedFfWeight = 0.58;
        double SmoothedCenterlinePlanSlope = 0.0;
        double SmoothedCenterlinePlanCurvInvM = 0.0;
        double SmoothedGuardMarginM = 0.05;
        double SmoothedQuinticSlopeFf = 0.0;
        bool bModeTransitionStateInit = false;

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
        // Wave 2B: Wet grip, hydroplaning & split-mu yaw feedforward inputs (strictly neutral when dry).
        double LocalWetMuRatio = 1.0;
        double LocalHydroScale = 1.0;
        double SplitMuDelta = 0.0;
        double PrevBrakePedal = 0.0;
        double LocalEdgeWetness = 0.0;
        bool bWetActive = false;
    };

    struct FLateralControlOutput
    {
        float Steering = 0.0f;
        double AppliedOffsetM = 0.0;
        double CrossTrackM = 0.0;
        double OutwardErrM = 0.0;
        double FrontUndersteerExcessRad = 0.0;
        double CountersteerRad = 0.0;
        double SplitMuCountersteerRad = 0.0;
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

        // AI 4.4 Wave 1 (RC-2): Analytical circular-arc pure-pursuit chord sagitta compensation (m).
        // Compensates inner-apex chord cutting delta = (1 - w_ff) * (1/8) * L^2 * |K| clamped [0, 0.70] m
        // strictly on off-line multi-car inside bends (strictly 0.0 on Solo and outside bends).
        static double ComputePurePursuitSagittaCompM(
            double LookaheadDistM,
            double SignedCurvInvM,
            double FfWeight,
            double InsideLateralM,
            bool bCommandingOffLineCorridor,
            double TrackHalfWidthM = 0.0,
            double CarHalfWidthM = 0.0);

        // Full lateral control step extracted cleanly from FRacingDriver::Drive().
        static FLateralControlOutput ComputeLateralControl(
            const FLateralControlInput& In,
            FLateralControlState& State);
    };
}
