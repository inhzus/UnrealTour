#pragma once
#include "CoreMinimal.h"

// Braking-distance and corner-entry planner for the overhauled grip, brake and
// active-aero envelope. Used by AutoDrive (TourRacingDriver), the manual brake
// cue (TourManual) and the stop-test validation gates. It deliberately applies
// configurable use factors below the theoretical limit so the car has margin
// for transients, combined slip and driver reaction.
namespace TourBrakePlanner
{
    // Named SI calibration constants for the 3D plan-coupled player brake cue (Item 217).
    // Every constant has explicit physical units and engineering rationale; verified by
    // FTourBrakeCueSynergyTest and FTourDisplayV3BrakingAndTelemetryTest across Spa & Silverstone.
    namespace BrakeCueCalibration
    {
        // [Rationale] Visual anticipation lead time (s) for a driver already watching the Prepare
        // countdown bar; replaces 0.25 s surprise hazard latency so Margin=0 lands +4..+10 m ahead of optimal.
        inline constexpr double DefaultLeadTimeS = 0.05;          // s
        // [Rationale] Shared 3D player reference plan lateral grip utilization (dimensionless, 0..1).
        inline constexpr double PlanLateralUse = 0.93;            // dimensionless
        // [Rationale] Shared 3D player reference plan straight-line braking utilization (dimensionless, 0..1).
        inline constexpr double PlanBrakeUse = 0.93;              // dimensionless
        // [Rationale] Shared 3D player reference plan aerodynamic downforce trust factor (dimensionless, 0..1).
        inline constexpr double PlanDownforceUse = 0.96;          // dimensionless
        // [Physical] Friction-ellipse combined-slip exponent p in (1 - r_lat^2)^p for human trail-braking.
        inline constexpr double PlanTrailBrakeExponent = 0.52;    // dimensionless
        // [Physical] Effective active braking aero deployment fraction during heavy straight braking
        // (TourBrakeAero AttackTauS = 0.12 s reaches 95% deployment within 0.36 s).
        inline constexpr double ActiveAeroCueFraction = 0.90;     // dimensionless
        // [Rationale] Maximum forward lookahead distance along centerline for candidate upcoming bends (m).
        inline constexpr double MaxBendLookaheadM = 450.0;        // m
        // [Rationale] Calm Prepare countdown horizon time constant (s): ~1.5 s gives clear anticipation
        // without prematurely lighting before Spa Start/Finish line.
        inline constexpr double PrepareTimeHorizonS = 1.50;       // s
        // [Rationale] Minimum and maximum Prepare countdown horizon distance clamps (m).
        inline constexpr double PrepareHorizonMinM = 45.0;        // m
        inline constexpr double PrepareHorizonMaxM = 115.0;       // m
        // [Rationale] Bounded anti-flicker hysteresis distance (m) for releasing an active bBrake cue;
        // eliminates permanent red latch when the driver lifts or slows past Margin = +6 m.
        inline constexpr double BrakeReleaseHysteresisM = 6.0;    // m
        // [Rationale] Excess speed deadband above corner apex speed (m/s) required to trigger bBrake.
        inline constexpr double BrakeSpeedExcessMps = 0.60;       // m/s (~2.16 km/h)
        // [Rationale] Live grip threshold below which the 3D plan speed profile scales by sqrt(LiveGripScale).
        inline constexpr double GripDegradeThreshold = 0.98;      // dimensionless
        // [Rationale] Distance ahead of apex (m) within which pinched-inside lateral offset trims corner speed.
        inline constexpr double PinchedEntryWindowM = 90.0;       // m
        // [Rationale] Margin threshold (m) below which an unbraked cue escalates from optimal Brake to BrakeUrgent.
        inline constexpr double UrgentLateMarginM = -8.0;         // m
        // [Estimated/Tuned] Dynamic braking-dive CG height drop (m, 40 mm) under heavy 1.8-2.2 g GT3 braking
        // (maps static 0.42 m Huracan CG -> 0.38 m matching FBrakeEnvelope::GT3Race()).
        inline constexpr double Gt3BrakingDiveCgDropM = 0.04;     // m
        // [Tuned] Minimum physical CG height safety floor (m) for braking load-transfer calculation.
        inline constexpr double MinCueCgHeightM = 0.25;           // m
    }

    struct FBrakeEnvelope
    {
        double MassKg = 2435.;
        double Gravity = 9.81;
        double AirDensity = 1.225;
        double Mu = 1.44;
        double LoadRefN = 6600.;
        double FrontLoadRefN = 0.; // Optional staggered front-axle load reference (N); 0 = use LoadRefN
        double RearLoadRefN = 0.; // Optional staggered rear-axle load reference (N); 0 = use LoadRefN
        double LoadSlope = .06;
        double LoadClampMin = .74;
        double LoadClampMax = 1.08;
        double BaseClA = .48;
        double BaseCdA = .72;
        double BrakeDeltaClA = .95;
        double BrakeDeltaCdA = .10;
        double BrakeFrontShare = .44;
        double Crr = .013;
        double CgHeightM = .45;
        double WheelbaseM = 3.0;
        double WheelRadiusM = .35;
        double StaticFrontShare = .40;
        double FrontAeroBalance = .44;
        double DrivenGripFraction = 1.;
        double DriveMu = 0.; // Optional forward-drive mu override (0 = use Mu)
        // Optional longitudinal braking friction & load-sensitivity overrides (from MF6.2 PDx1/PDx2;
        // 0 / < 0 falls back to Mu / LoadSlope for backward compatibility with synthetic envelopes).
        double BrakeMu = 0.;              // [Physical] dimensionless, longitudinal peak braking mu
        double BrakeLoadSlopeFront = -1.; // [Physical] dimensionless, front longitudinal load sensitivity (-PDx2)
        double BrakeLoadSlopeRear = -1.;  // [Physical] dimensionless, rear longitudinal load sensitivity (-PDx2)
        double AbsEfficiency = 1.0;       // [Derived] dimensionless, sustained ABS modulation efficiency
        double AbsHighSpeedSlipLoss = 0.; // [Derived] dimensionless, additional ABS slip-curve loss at 90 m/s
        double TransientLatTauS = 0.0;    // [Derived] s, yaw/roll transient curvature-rate time constant
        double HalfTrackM = 0.85;         // [Physical] m, half track width for lateral load-transfer grip sensitivity
        double RollStiffnessNmPerRad = 0.;// [Physical] N*m/rad, total 4-corner spring+ARB roll stiffness K_phi (0 = rigid/legacy)
        double StaticCamberAvgRad = 0.;   // [Physical] rad, average static wheel camber (- = inward negative camber)
        double BrakeTorqueFrontNm = 7300.;
        double BrakeTorqueRearNm = 3660.;
        double BrakeUse = .92;
        double LateralUse = .88;
        double DownforceUse = .85;
        double ReactionTimeS = .60;

        static FBrakeEnvelope GT3Race();
        static FBrakeEnvelope RoadLegacy();
    };

    // Corner window along centerline stations (metres) for brake-cue queries.
    struct FBendWindow
    {
        double EntryM = 0.;
        double ExitM = 0.;
        double SignedAngleRad = 0.;
    };

    // Named SI calibration constants for the track-adaptive white-line-hugging out-in-out
    // racing-line solver, opt-in kerb-riding hook, and PDAS active-set convergence (Item 228).
    // Default AI tiers strictly hug the painted white line on dry asphalt with ZERO kerb riding;
    // future aggressive AI archetypes opt in cleanly via ApexKerbAllowanceM / ExitKerbAllowanceM > 0.
    namespace RacingLineCalibration
    {
        // [Tuned] Minimum non-kerb chassis-edge margin inside the painted white line (m).
        inline constexpr double DefaultHardAsphaltMinMarginM = 0.18;     // m
        // [Tuned] Track-adaptive centerline offset sanity guard (m); replaces legacy 4.75/5.10 m caps.
        inline constexpr double TrackAdaptiveMaxOffsetGuardM = 12.0;     // m
        // [Real] FIA kerb-height safety ceiling (cm): disables opt-in kerb riding on tall sausage kerbs (> 6.5 cm).
        inline constexpr double MaxRideableKerbPeakHeightCm = 6.5;       // cm
        // [Real] Inner apex kerb inset matching TourCircuitSurvey::KerbEnvelopeAt (m).
        inline constexpr double InnerKerbInsetM = 6.0;                   // m
        // [Real] Outer exit kerb start offset past bend midpoint matching KerbEnvelopeAt (m).
        inline constexpr double OuterKerbStartOffsetM = 5.0;             // m
        // [Real] Outer exit kerb end extension past bend exit matching KerbEnvelopeAt (m).
        inline constexpr double OuterKerbEndExtendM = 16.5;              // m
        // [Tuned] Smooth internal taper length strictly inside physical KerbEnvelopeAt footprint (m).
        inline constexpr double KerbInternalTaperM = 14.0;               // m

        // [Tuned] Outer SQP re-linearization passes for exact nonlinear discrete Frenet curvature (count).
        inline constexpr int32 PdasDefaultOuterIterations = 5;           // count
        // [Tuned] Maximum Primal-Dual Active Set iterations per SQP pass (count); eliminates Maggotts/Chapel truncation.
        inline constexpr int32 PdasDefaultMaxIterations = 64;            // count
        // [Tuned] Internal safety ceiling on PDAS active-set iterations per SQP pass (count).
        inline constexpr int32 PdasInternalMaxIterationsCap = 80;        // count
        // [Derived] Scaled Levenberg-Marquardt diagonal regularization ratio (dimensionless)
        // ensuring strict diagonal dominance & monotone PDAS active-set convergence across S-complexes.
        inline constexpr double PdasLmDiagRegularization = 1.0e-5;       // dimensionless

        // [Tuned] High-tier default white-line-hugging corridor (outer tire ~0.28 m inside white line, 0 kerb riding).
        inline constexpr double HighEdgeMarginM = 0.22;                  // m
        inline constexpr double HighMaxOffsetM = TrackAdaptiveMaxOffsetGuardM; // m
        inline constexpr double HighApexKerbAllowanceM = 0.00;           // m
        inline constexpr double HighExitKerbAllowanceM = 0.00;           // m
        inline constexpr double HighCorridorBlend = 1.00;                // dimensionless
        inline constexpr double HighExitCurvatureWeight = 0.30;          // dimensionless
        inline constexpr double HighCurvatureRateWeight = 11.0;          // m^2

        // [Tuned] Medium-tier default white-line-hugging corridor (0 kerb riding).
        inline constexpr double MediumEdgeMarginM = 0.70;                // m
        inline constexpr double MediumMaxOffsetM = TrackAdaptiveMaxOffsetGuardM; // m
        inline constexpr double MediumApexKerbAllowanceM = 0.00;         // m
        inline constexpr double MediumExitKerbAllowanceM = 0.00;         // m
        inline constexpr double MediumCorridorBlend = 1.00;              // dimensionless
        inline constexpr double MediumExitCurvatureWeight = 0.26;        // dimensionless
        inline constexpr double MediumCurvatureRateWeight = 11.0;        // m^2

        // [Tuned] Low-tier conservative novice corridor (0 kerb riding).
        inline constexpr double LowEdgeMarginM = 1.50;                   // m
        inline constexpr double LowMaxOffsetM = TrackAdaptiveMaxOffsetGuardM; // m
        inline constexpr double LowApexKerbAllowanceM = 0.00;            // m
        inline constexpr double LowExitKerbAllowanceM = 0.00;            // m
        inline constexpr double LowCorridorBlend = 0.80;                 // dimensionless
        inline constexpr double LowExitCurvatureWeight = 0.14;           // dimensionless
        inline constexpr double LowCurvatureRateWeight = 12.0;           // m^2
    }

    // Optional convergence diagnostics from SolveOutInOutLine's warm-started PDAS solver.
    struct FPdasConvergenceStats
    {
        int32 OuterSqpPasses = 0;
        int32 MaxPdasIterationsUsed = 0;
        int32 TotalPdasIterations = 0;
        int32 UnconvergedSqpPasses = 0;
        bool AllPassesConverged() const { return OuterSqpPasses > 0 && UnconvergedSqpPasses == 0; }
    };

    // Named parameters for the shared out-in-out minimum-curvature racing-line solver.
    struct FRacingLineConfig
    {
        // [Real] Half of the vehicle chassis width (m).
        double VehicleHalfWidthM = 1.0;
        // [Tuned] Lateral clearance reserved between chassis edge and painted white line (m).
        double EdgeMarginM = RacingLineCalibration::MediumEdgeMarginM;
        // [Tuned] Track-adaptive centerline excursion sanity ceiling (m).
        double MaxOffsetM = RacingLineCalibration::MediumMaxOffsetM;
        // [Tuned] Opt-in inward clearance permitted ONLY on inner apex kerbs (m; 0.00 m for default AI).
        double ApexKerbAllowanceM = RacingLineCalibration::MediumApexKerbAllowanceM;
        // [Tuned] Opt-in outward clearance permitted ONLY on outer exit kerbs (m; 0.00 m for default AI).
        double ExitKerbAllowanceM = RacingLineCalibration::MediumExitKerbAllowanceM;
        // [Tuned] Asymmetric exit-curvature penalty so corners bias toward late-apex / early-straightening.
        double ExitCurvatureWeight = RacingLineCalibration::MediumExitCurvatureWeight;
        // [Tuned] Fraction of computed lateral corridor used (0..1; <1 pulls novice lines closer to center).
        double CorridorBlend = RacingLineCalibration::MediumCorridorBlend;
        // [Tuned] Step-size coefficient retained for config compatibility.
        double GradientStepScale = 0.006;
        // [Tuned] Projected-gradient iterations retained for config compatibility.
        int32 IterationsPerLevel = 250;
        // [Tuned] Curvature-rate regularization lambda (m^2) in integral(w*k^2 + lambda*(dk/ds)^2 ds).
        // Suppresses entry/apex V-kinks and sharp steering-rate spikes across all circuit geometries.
        double CurvatureRateWeight = RacingLineCalibration::MediumCurvatureRateWeight;
        // [Tuned] Local-peak IRLS curvature exponent in [0, 1.2] flattening corner curvature peaks
        // so corners sweep smooth near-constant-radius arcs (optimal Copse/Maggotts/Abbey balance at 0.50).
        double PeakCurvatureWeightPower = 0.50;
        // [Tuned] Track-agnostic coarse QP spline knot spacing (m); adapts automatically to any loop length.
        double TargetKnotSpacingM = 6.0;
        // [Tuned] Outer SQP re-linearization passes for exact nonlinear discrete Frenet curvature.
        int32 QpOuterIterations = RacingLineCalibration::PdasDefaultOuterIterations;
        // [Tuned] Maximum Primal-Dual Active Set iterations per SQP pass.
        int32 ActiveSetMaxIterations = RacingLineCalibration::PdasDefaultMaxIterations;
    };

    // Named parameters for the shared forward-backward speed & braking profile solver.
    struct FSpeedProfileConfig
    {
        // [Rationale] Fraction of physical peak lateral tire+aero grip budgeted for steady cornering (0..1).
        double LateralUse = 0.88;
        // [Rationale] Fraction of physical peak braking tire+aero capacity budgeted for straight braking (0..1).
        double BrakeUse = 0.92;
        // [Rationale] Fraction of aero downforce trusted by the speed planner (0..1).
        double DownforceUse = 0.85;
        // [Rationale] Fraction of driven-axle traction budgeted for corner-exit acceleration (0..1).
        double ThrottleGripUse = 0.90;
        // [Physical] Friction-ellipse combined-slip exponent p in (1 - r_lat^2)^p:
        // p = 0.50 is the exact circular/elliptical friction limit (full trail-braking);
        // larger p reduces simultaneous braking + cornering overlap.
        double TrailBrakeExponent = 0.70;
        // [Physical] Active aero braking deployment fraction (0..1; ignored when BrakeDeltaClA == 0).
        double BrakeDeploy = 1.0;
        // [Rationale] Deceleration threshold (m/s^2) marking a planned braking zone for telemetry and cue alignment.
        double BrakingAccelThresholdMps2 = -1.2;
        // [Rationale] Optional explicit speed ceiling (m/s, 0 = uncapped).
        double MaxSpeedCapMps = 0.0;
    };

    struct FRouteSample
    {
        FVector2D PointM = FVector2D::ZeroVector;
        double LineStationM = 0.;
        double CenterStationM = 0.;
        double LateralOffsetM = 0.;
        double SignedCurvatureInvM = 0.;
        double CurvatureInvM = 0.;
        double Grade = 0.;
        double VerticalCurvInvM = 0.;
        double CamberRad = 0.;
        double TargetSpeedMps = 0.;
        double PlannedAccelMps2 = 0.;
        bool bBrakingZone = false;
    };

    // Solved physics-coupled out-in-out racing line and forward-backward speed/braking plan.
    // Shared between High-tier racing AI and the player's HUD brake cue / brake assist.
    struct FRouteBrakePlan
    {
        TArray<FRouteSample> Samples;
        TArray<FBendWindow> Bends;
        double TotalLineLengthM = 0.;
        double CenterlineLengthM = 0.;
        FBrakeEnvelope Envelope;
        FSpeedProfileConfig SpeedConfig;

        bool IsValid() const { return Samples.Num() >= 3 && TotalLineLengthM > 1. && CenterlineLengthM > 1.; }
        double SpeedAtCenterStationM(double CenterStationM) const;
        double CurvatureAtCenterStationM(double CenterStationM) const;
        double OffsetAtCenterStationM(double CenterStationM) const;
        double AccelAtCenterStationM(double CenterStationM) const;
        double GradeAtCenterStationM(double CenterStationM) const;
    };

    struct FBrakeCueQuery
    {
        int32 Turn = 0;
        bool bRight = false;
        bool bBrake = false;
        double TargetKph = 0.;
        double MarginM = 0.;
        double DistanceToCornerM = 0.;
        double BrakePointStationM = 0.;
        double ApexStationM = 0.;
        double PrepareHorizonM = 0.;
    };

    struct FDecelBreakdown
    {
        double SpeedMps = 0.;
        double DownforceN = 0.;
        double DragN = 0.;
        double FrontLoadN = 0.;
        double RearLoadN = 0.;
        double FrontTireN = 0.;
        double RearTireN = 0.;
        double TorqueLimitN = 0.;
        double TotalN = 0.;
        double DecelMps2 = 0.;
        double DecelG = 0.;
        double DownforceUsed = 0.;
    };

    FDecelBreakdown DecelAtSpeed(const FBrakeEnvelope& Env, double SpeedMps,
        double BrakeDeploy = 1., double SurfaceMuScale = 1., double GradientDeg = 0.);
    double StopDistanceM(const FBrakeEnvelope& Env, double V0Mps, double V1Mps,
        double BrakeDeploy = 1., double SurfaceMuScale = 1., double GradientDeg = 0.);
    double CornerSpeedMps(const FBrakeEnvelope& Env, double RadiusM, double LateralUseScale = 1.);
    double LateralAccelG(const FBrakeEnvelope& Env, double SpeedMps, double LateralUseScale = 1.);
    double ReactionDistanceM(const FBrakeEnvelope& Env, double SpeedMps, double ReactionTimeS = -1.);
    double BrakePointDistanceM(const FBrakeEnvelope& Env, double V0Mps, double VCornerMps,
        double SurfaceMuScale = 1., double ReactionTimeS = -1.);
    double MaxSpeedForDistanceM(const FBrakeEnvelope& Env, double AvailableDistanceM,
        double VCornerMps, double SurfaceMuScale = 1., double ReactionTimeS = -1.);
    double EstimateLapTimeDeltaS(const FBrakeEnvelope& OldEnv, const FBrakeEnvelope& NewEnv,
        double StraightLengthM, int32 CornerCount = 10);

    // Solve a smooth, exit-prioritized out-in-out racing line within track & opt-in kerb bounds.
    void SolveOutInOutLine(const TArray<FVector2D>& CenterPointsM, const TArray<double>& HalfWidthsM,
        const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
        const FRacingLineConfig& Config, TArray<FVector2D>& OutLinePointsM,
        TArray<double>& OutOffsetsM, TArray<double>& OutSignedCurvatureInvM,
        const TArray<double>* LeftExitKerbBonusM = nullptr,
        const TArray<double>* RightExitKerbBonusM = nullptr,
        FPdasConvergenceStats* OutConvergenceStats = nullptr);

    // Solve a physics-coupled forward-backward speed and braking profile along a closed loop.
    // Continuous 3D road geometry (Grades dz/ds, VerticalCurvInvM 1/R_v, CamberRad transverse banking)
    // and optional SignedCurvatureInvM (for signed transient curvature-rate bandwidth) evaluate cleanly
    // to exact flat physics when zero/nullptr with zero binary elevation thresholds.
    void SolveSpeedProfile(const TArray<FVector2D>& LinePointsM, const TArray<double>& AbsCurvatureInvM,
        const FBrakeEnvelope& Env, const FSpeedProfileConfig& Config,
        TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
        double MaxSpeedMps, TArray<double>& OutSpeedMps, TArray<double>& OutAccelMps2,
        const TArray<double>* Grades = nullptr, const TArray<double>* VerticalCurvInvM = nullptr,
        const TArray<double>* CamberRad = nullptr, const TArray<double>* SignedCurvatureInvM = nullptr);

    // Build a complete shared out-in-out racing line & braking plan for a circuit + vehicle.
    FRouteBrakePlan BuildRouteBrakePlan(const TArray<FVector2D>& CenterPointsM,
        const TArray<double>& CenterStationsM, const TArray<double>& HalfWidthsM,
        const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
        const FBrakeEnvelope& Env, const FRacingLineConfig& LineCfg, const FSpeedProfileConfig& SpeedCfg,
        TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
        double MaxSpeedMps,
        const TArray<double>* Grades = nullptr, const TArray<double>* VerticalCurvInvM = nullptr,
        const TArray<double>* LeftExitKerbBonusM = nullptr,
        const TArray<double>* RightExitKerbBonusM = nullptr,
        const TArray<double>* CamberRad = nullptr);

    // Query the player brake cue directly against a shared High-tier FRouteBrakePlan.
    FBrakeCueQuery EvaluateRouteBrakeCue(const FRouteBrakePlan& Plan, double CenterStationM,
        double OffsetM, double SpeedMps, double CurrentAccelMps2, double ReactionTimeS,
        double LiveGripScale, double CueLateralUse, double CueBrakeUse,
        const TArray<FBendWindow>& Bends, int32 PreviousTurn = 0);
}
