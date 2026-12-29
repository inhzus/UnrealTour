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
    // AI 4.5 Pillar 2: Unified Single-Frame Centerline Frenet Preview Control +
    // Continuous C^1 Analytical Smooth-CBF-QP on Curvature kappa_cmd.
    // Replaces the legacy 3-coordinate switching machine, Pure Pursuit + Sagitta patch,
    // WetPlanSoftClamp, and discrete bUseYawProj/bOnPlanSide switches with one pure-SI
    // 2-DOF physical preview controller and a ~15-FLOP zero-heap closed-form 1D CBF-QP.
    struct FLateralSafetyConfig
    {
        // Corner corridor geometry bands [SI]
        double CornerCurvStartInvM;           // 1/m, straight-to-corner edge margin onset
        double CornerCurvFullInvM;            // 1/m, full corner edge margin curvature
        double HairpinCurvSpanInvM;           // 1/m, hairpin blend span above threshold
        double SweeperSpeedStartMps;          // m/s, high-speed sweeper onset
        double SweeperSpeedFullMps;           // m/s, high-speed sweeper full weight
        double SweeperCurvStartInvM;          // 1/m, sweeper curvature onset
        double SweeperCurvFullInvM;           // 1/m, sweeper full curvature
        double RelativeSweeperSpeedMps;       // m/s, relative-mode sweeper threshold
        double MaxStopWidthLookaheadM;        // m, cap on stop-distance track-width lookahead
        double MaxYawProjClampRad;            // rad, max yaw projection clamp (~31.5 deg)

        // Post-peak universal yaw-guard & thermal rear-catch physical thresholds [SI]
        double YawGuardSpeedOnsetMps;         // m/s
        double YawGuardSpeedFullMps;          // m/s
        double YawGuardHighSpeedBlendLoMps;   // m/s
        double YawGuardHighSpeedBlendHiMps;   // m/s
        double YawGuardLowSpeedSlipOnsetRad;  // rad
        double YawGuardLowSpeedSlipFullRad;   // rad
        double YawGuardSlipOnsetRad;          // rad
        double YawGuardSlipFullRad;           // rad
        double YawGuardSevereSlipOnsetRad;    // rad
        double YawGuardSevereSlipFullRad;     // rad
        double YawGuardMinOvershootRadS;      // rad/s
        double YawGuardFullOvershootRadS;     // rad/s
        double YawGuardExtraDampGainS;        // s
        double YawGuardCountersteerBoost;     // dimensionless
        double HotRearCatchUnbindSlipLoRad;   // rad
        double HotRearCatchUnbindSlipHiRad;   // rad
        double HotRearFlashOnsetC;            // deg C, tire rubber flash-overheat onset
        double HotRearSteerDampFullC;         // deg C, full thermal steer-rate damping
        double HotRearSlipOnsetRad;           // rad
        double HotRearSteerDampPerRad;        // 1/rad
        double HotRearSteerMinScale;          // dimensionless

        // P1-05 human corner skill variance bands (Medium / Low difficulty; 0 on High)
        double LowEarlyBrakeMinM;             // m
        double LowEarlyBrakeMaxM;             // m
        double MedEarlyBrakeMinM;             // m
        double MedEarlyBrakeMaxM;             // m
        double LowApexOffsetMinM;             // m
        double LowApexOffsetMaxM;             // m
        double MedApexOffsetMinM;             // m
        double MedApexOffsetMaxM;             // m
        double LowExitThrottleMin;            // dimensionless
        double LowExitThrottleMax;            // dimensionless
        double MedExitThrottleMin;            // dimensionless
        double MedExitThrottleMax;            // dimensionless
        double HumanWhiteLinePadM;            // m
        double HumanBrakeLeadWinM;            // m
        double HumanExitTrailWinM;            // m
        double HumanOutwardBiasProb;          // dimensionless

        // 2-DOF Frenet preview control & Continuous C^1 Smooth-CBF-QP physical parameters [SI]
        double UndersteerFfClampRad;          // rad, max steady-state understeer FF angle
        double ThermalBalanceUndersteerGain;  // dimensionless, front/rear thermal grip balance shift
        double SteerRateBwScale;              // rad/s per Hz, driver hand-speed slew scaling
        double SteerRateMinRadS;              // rad/s, minimum steering rate limit
        double SteerRateMaxRadS;              // rad/s, maximum steering rate limit
        double SmoothCbfTauS;                 // s, HO-CBF lateral preview time constant tau_b
        double SmoothCbfGamma1PerS;           // 1/s, interior class-K approach rate gamma_1
        double SmoothCbfGamma2PerS;           // 1/s, breach class-K recovery boost gamma_2
        double SmoothCbfSoftplusEpsM;         // m, C^inf softplus transition width epsilon
    };

    inline constexpr FLateralSafetyConfig LatSafetyCfg = {
        .CornerCurvStartInvM          = 0.0035,
        .CornerCurvFullInvM           = 0.0095,
        .HairpinCurvSpanInvM          = 0.0100,
        .SweeperSpeedStartMps         = 52.0,
        .SweeperSpeedFullMps          = 62.0,
        .SweeperCurvStartInvM         = 0.0025,
        .SweeperCurvFullInvM          = 0.0055,
        .RelativeSweeperSpeedMps      = 55.0,
        .MaxStopWidthLookaheadM       = 45.0,
        .MaxYawProjClampRad           = 0.55,
        .YawGuardSpeedOnsetMps        = 10.0,
        .YawGuardSpeedFullMps         = 16.0,
        .YawGuardHighSpeedBlendLoMps  = 24.0,
        .YawGuardHighSpeedBlendHiMps  = 34.0,
        .YawGuardLowSpeedSlipOnsetRad = 0.130,
        .YawGuardLowSpeedSlipFullRad  = 0.185,
        .YawGuardSlipOnsetRad         = 0.115,
        .YawGuardSlipFullRad          = 0.165,
        .YawGuardSevereSlipOnsetRad   = 0.175,
        .YawGuardSevereSlipFullRad    = 0.245,
        .YawGuardMinOvershootRadS     = 0.08,
        .YawGuardFullOvershootRadS    = 0.28,
        .YawGuardExtraDampGainS       = 0.34,
        .YawGuardCountersteerBoost    = 2.05,
        .HotRearCatchUnbindSlipLoRad  = 0.125,
        .HotRearCatchUnbindSlipHiRad  = 0.165,
        .HotRearFlashOnsetC           = 132.0,
        .HotRearSteerDampFullC        = 155.0,
        .HotRearSlipOnsetRad          = 0.075,
        .HotRearSteerDampPerRad       = 4.5,
        .HotRearSteerMinScale         = 0.40,
        .LowEarlyBrakeMinM            = 7.0,
        .LowEarlyBrakeMaxM            = 12.0,
        .MedEarlyBrakeMinM            = 4.0,
        .MedEarlyBrakeMaxM            = 7.5,
        .LowApexOffsetMinM            = 0.38,
        .LowApexOffsetMaxM            = 0.60,
        .MedApexOffsetMinM            = 0.25,
        .MedApexOffsetMaxM            = 0.38,
        .LowExitThrottleMin           = 0.88,
        .LowExitThrottleMax           = 0.94,
        .MedExitThrottleMin           = 0.94,
        .MedExitThrottleMax           = 0.98,
        .HumanWhiteLinePadM           = 0.35,
        .HumanBrakeLeadWinM           = 28.0,
        .HumanExitTrailWinM           = 35.0,
        .HumanOutwardBiasProb         = 0.72,
        .UndersteerFfClampRad         = 0.062,
        .ThermalBalanceUndersteerGain = 1.5,
        .SteerRateBwScale             = 0.055,
        .SteerRateMinRadS             = 0.45,
        .SteerRateMaxRadS             = 1.35,
        .SmoothCbfTauS                = 0.16,
        .SmoothCbfGamma1PerS          = 2.6,
        .SmoothCbfGamma2PerS          = 3.4,
        .SmoothCbfSoftplusEpsM        = 0.12
    };

    // AI 4.5 Pillar 2: Pure-SI Continuous C^1 Analytical Smooth-CBF-QP on Curvature kappa_cmd.
    // Strictly zero heap allocations (~15 FLOPs closed-form 1D QP).
    struct FSmoothCbfInput
    {
        double CenterLatM = 0.0;              // [Physical] m, car CG lateral coordinate from centerline (+ right)
        double CenterLatVelMps = 0.0;         // [Physical] m/s, centerline Frenet lateral velocity n_dot (+ right)
        double HeadingTrackYawRad = 0.0;      // [Physical] rad, heading yaw relative to track centerline psi_track
        double SpeedMps = 0.0;                // [Physical] m/s, vehicle forward speed v
        double NominalCurvInvM = 0.0;         // [Physical] 1/m, unconstrained 2-DOF preview curvature kappa_nom
        double RoadCurvInvM = 0.0;            // [Physical] 1/m, track centerline signed curvature kappa_road (+ right)
        double TrackHalfWidthRightM = 7.2;    // [Physical] m, stop-lookahead right asphalt half-width W_R
        double TrackHalfWidthLeftM = 7.2;     // [Physical] m, stop-lookahead left asphalt half-width W_L
        double CarHalfWidthM = 1.0;           // [Physical] m, chassis half-width
        double HalfTrackM = 0.85;             // [Physical] m, half track width T/2
        double TireTreadHalfM = 0.16;         // [Physical] m, half tire tread width
        double FrontAxleM = 1.40;             // [Physical] m, CG to front axle L_f
        double RearAxleM = 1.25;              // [Physical] m, CG to rear axle L_r
        double MarginRightM = 0.05;           // [Physical] m, continuous right-edge inward margin m_R
        double MarginLeftM = 0.05;            // [Physical] m, continuous left-edge inward margin m_L
        double PeakLatAccelMps2 = 16.0;       // [Physical] m/s^2, friction-circle peak lateral accel a_y,max(mu)
        double AvailRecoveryAccelMps2 = 12.0; // [Physical] m/s^2, available inward recovery accel a_y,rec
        double RearSlipRad = 0.0;             // [Physical] rad, live rear axle slip angle
        double CbfEnvelopeWeight = 1.0;       // [Dimensionless] C^1 envelope in [0..1] (0.0 on clean dry solo C0)
        double YawProjWeight = 1.0;           // [Dimensionless] C^1 yaw-projection weight in [0..1]
        double SteerMaxCurvInvM = 0.25;       // [Physical] 1/m, kinematic steering-lock curvature limit
    };

    struct FSmoothCbfOutput
    {
        double SafeCurvInvM = 0.0;            // [Derived] 1/m, closed-form 1D QP optimal safe curvature kappa_cmd
        double BarrierRightM = 1.0;           // [Derived] m, C^1 right white-line HO-CBF h_R(n, n_dot, psi)
        double BarrierLeftM = 1.0;            // [Derived] m, C^1 left white-line HO-CBF h_L(n, n_dot, psi)
        double MinBarrierM = 1.0;             // [Derived] m, min(h_R, h_L)
        double CurvDeltaInvM = 0.0;           // [Derived] 1/m, kappa_cmd - kappa_nom
        double YawProjectedHalfWidthM = 1.0;  // [Derived] m, effective 4-wheel yaw-projected half-width W_eff(psi)
        double ThrottleScale = 1.0;           // [Derived] [0.10..1.0], C^1 smooth throttle trim on asphalt breach
        double BrakeFloor = 0.0;              // [Derived] [0.0..0.55], C^1 rear-slip-safe brake floor on asphalt breach
    };

    // Minimal single-frame centerline Frenet controller state (pure POD, zero heap, zero mode-switch flags).
    struct FLateralControlState
    {
        double CurrentLateralOffsetM = 0.0;   // n_ref - n_plan(s) (m)
        double CurrentTrackLateralM = 0.0;    // Unified centerline reference n_ref(s) (m)
        double RefSlope = 0.0;                // Centerline reference slope n'_ref(s) (m/m)
        double RefCurvInvM = 0.0;             // Centerline reference curvature offset n''_ref(s) (1/m)
        FQuinticLateralPoly ActiveExecQuinticPoly;
        double ActiveExecQuinticProgressM = 0.0;
        double ActiveExecQuinticTargetLatM = 0.0;
        bool bHasActiveExecQuintic = false;
        double FilteredSteerRad = 0.0;
        double LastAppliedFfWeight = 1.0;     // Full 2-DOF physical feedforward weight (always continuous)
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
        const TourDrive::FRoute* CenterLine = nullptr;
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
        const FTacticalCircuitGraph* CircuitTopology = nullptr;
        int32 CarIndex = 0;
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
        double NominalCurvInvM = 0.0;
        double SafeCurvInvM = 0.0;
        double CbfCurvDeltaInvM = 0.0;
        double TrackBarrierH = 1.0;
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

        // Single source of truth for legal safe center half-width (m).
        static double ComputeCornerSafeCorridorM(
            double TrackHalfWidthM,
            double CarHalfWidthM,
            double SpeedMps,
            double AbsCurvInvM,
            bool bRelativeOffsetMode = false);

        // Exact 4-wheel yaw-projected half-width:
        //   W_eff(psi) = (HalfTrackM + TireTreadHalfM) * cos(psi) + max(L_f, L_r) * |sin(psi)|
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

        // Evaluate 4-wheel yaw-projected white-line CBF scalar h_track(s, n, n_dot, psi).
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

        // AI 4.5 Pillar 2: Continuous C^1 analytical 1D Smooth-CBF-QP on curvature kappa_cmd (~15 FLOPs, zero heap).
        //   kappa_cmd = argmin_{kappa in [-kappa_max(mu), kappa_max(mu)]} 0.5*(kappa - kappa_nom)^2
        //               s.t.  h_dot_R(kappa) + alpha(h_R) >= 0,  h_dot_L(kappa) + alpha(h_L) >= 0
        //   with alpha(h) = gamma_1 * h - gamma_2 * (softplus_eps(-h) - eps * ln(2)) globally C^inf smooth.
        static FSmoothCbfOutput SolveSmoothCbfQp(const FSmoothCbfInput& In);

        // AI 4.3 Wave 2 (P1-05): Deterministic per-car + per-corner-ID human skill variance
        // (strictly ZERO on High difficulty and strictly ZERO on straights).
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

        // Full unified centerline Frenet preview + Smooth-CBF-QP lateral control step.
        static FLateralControlOutput ComputeLateralControl(
            const FLateralControlInput& In,
            FLateralControlState& State);
    };
}
