#pragma once

#include "TourRoute.h"
#include "Vehicle/Physics/TourBrakePlanner.h"

namespace TourUltra { struct FVehicleState; }

namespace TourDrive
{
enum class EAIDifficulty : uint8
{
    Low = 0,
    Medium = 1,
    High = 2
};

const TCHAR* DifficultyName(EAIDifficulty Difficulty);
bool ParseDifficulty(const FString& Text, EAIDifficulty& Out);

// Named, SI-annotated racing-AI calibration profile per difficulty tier.
// Differentiation is physical (racing line, friction-circle utilization,
// trail-braking depth, throttle/steering dynamics), never artificial top-speed caps.
struct FAIDifficultyProfile
{
    EAIDifficulty Tier = EAIDifficulty::Medium;

    // --- Out-in-out racing-line solver parameters ---
    // [Rationale] Lateral clearance between chassis edge and asphalt edge (m).
    double EdgeMarginM = 1.80;
    // [Rationale] Hard centerline lateral excursion cap (m); keeps chassis well inside track limits (<6 m).
    double MaxOffsetM = 4.75;
    // [Rationale] Extra inward clearance permitted ONLY on inside apex kerb zones (m).
    double ApexKerbAllowanceM = 0.0;
    // [Rationale] Asymmetric exit-curvature penalty prioritizing late-apex / early-straightening exits.
    double ExitCurvatureWeight = 0.65;
    // [Rationale] Fraction of available lateral corridor used (0..1; <1 keeps novice lines near center).
    double CorridorBlend = 1.0;

    // --- Physics-coupled forward-backward speed & braking solver parameters ---
    // [Rationale] Fraction of peak tire+aero lateral grip budgeted for cornering (0..1).
    double LateralUse = 0.88;
    // [Rationale] Fraction of peak tire+aero braking capacity budgeted for straight braking (0..1).
    double BrakeUse = 0.90;
    // [Rationale] Fraction of aerodynamic downforce trusted by the speed planner (0..1).
    double DownforceUse = 0.85;
    // [Rationale] Fraction of driven-axle traction budgeted for corner-exit acceleration (0..1).
    double ThrottleGripUse = 0.90;
    // [Physical] Friction-ellipse combined-slip exponent p in (1 - r_lat^2)^p:
    // 0.50 = exact circular/elliptical friction limit (full trail-braking).
    double TrailBrakeExponent = 0.70;

    // --- Closed-loop advanced driving-technique controller parameters ---
    // [Rationale] Active front-load trail-braking blend (0 = shed brake early, 1 = full friction-ellipse trail).
    double TrailBrakeBlend = 0.55;
    // [Rationale] Subtle front-loading brake trim gain when understeering on corner entry (1/(rad/s)).
    double TrailBrakeYawTrimGain = 0.25;
    // [Rationale] Peak straight-line brake pedal demand ceiling (0..1).
    double MaxBrakePedal = 0.92;
    // [Rationale] Braking anticipation horizon (s) compensating hydraulic build lag (GT3 attack tau = 0.095 s).
    double BrakeAnticipationS = 0.095;
    // [Rationale] Progressive throttle application slew rate (1/s).
    double ThrottleRampPerS = 3.80;
    // [Rationale] Smooth brake-release slew rate into the apex (1/s).
    double BrakeReleaseRatePerS = 6.00;
    // [Rationale] Steering command responsiveness bandwidth (1/s; simulates driver reaction/hand speed).
    double SteerBandwidthHz = 8.00;
    // [Rationale] Pure-pursuit preview time constant (s), clamped to [MinLookaheadM, MaxLookaheadM].
    double LookaheadTimeS = 0.44;
    double MinLookaheadM = 8.5;
    double MaxLookaheadM = 34.0;
    // [Rationale] Yaw-rate damping gain on steering angle (s).
    double YawDampGain = 0.25;
    // [Rationale] Stanley cross-track error gain (1/s) eliminating steady-state corner widening under trail-braking.
    double StanleyGainPerS = 1.10;
    // [Rationale] Active oversteer countersteer gain on excess rear slip angle (dimensionless).
    double CountersteerGain = 0.72;
    // [Source/Rationale] Normal rear slip deadband before countersteer engages (rad, ~2.9 deg).
    double RearSlipDeadbandRad = 0.050;
    // [Rationale] Front tire washout limiter blend (0..1) capping steering past peak slick slip angle.
    double FrontWashoutLimitGain = 0.65;
    // [Source] Peak front slip angle envelope (rad): TourUltra::FSpec::PeakAngle (0.125 rad = 7.16 deg) + margin.
    double PeakFrontSlipRad = 0.165;
    // [Source/Rationale] Measured tire slip threshold (rad) before reducing pace confidence.
    double SlipReserveStartRad = 0.095;
    // [Rationale] Cross-track distance (m) from racing line before off-line recovery speed trim begins.
    double RecoveryStartM = 1.15;
    // [Rationale] Deterministic low-frequency pace imperfection amplitude (fraction; 0 on High).
    double PaceJitterAmplitude = 0.004;
    // [Rationale] Deterministic low-frequency lateral line wander amplitude (m; 0 on High).
    double LineJitterAmplitudeM = 0.04;

    TourBrakePlanner::FRacingLineConfig ToLineConfig(double VehicleHalfWidthM) const;
    TourBrakePlanner::FSpeedProfileConfig ToSpeedConfig(double MaxSpeedCapMps) const;

    static FAIDifficultyProfile ForDifficulty(EAIDifficulty Difficulty);
};

// Per-tick observability snapshot from the closed-loop AI controller.
struct FDriverTelemetry
{
    double PlannedSpeedMps = 0.;
    double GoalSpeedMps = 0.;
    double LateralUtilRatio = 0.;
    double TrailBrakeShare = 0.;
    double RearSlipRad = 0.;
    double FrontSlipRad = 0.;
    double CountersteerRad = 0.;
    double LateralOffsetM = 0.;
    double CurvatureInvM = 0.;
    double Confidence = 1.;
    bool bTrailBraking = false;
};

// Planning estimates only. SI units, totals across all driven/braked wheels.
// Keep in sync with the force model in ATourDriver::Tick.
struct FVehicleEnvelope
{
    double Mass = 1300., DriveForce = 8800., Power = 350000., BrakeForce = 19200.;
    double Rolling = 240., Drag = .46, Damping = .008;
    double HalfWidth = 1., Grip = 1.34, DrivenGripFraction = .51;
    double DriveGrip = 1.34; // traction envelope for forward drive (launch calibration)
    double RedlineMps = 0.;  // Optional drivetrain limit, independent of user cap.

    // Extended physical parameters coupled into TourBrakePlanner (zero/neutral defaults
    // preserve legacy synthetic vehicle unit-test behavior).
    double BaseClA = 0., BaseCdA = 0.;
    double BrakeDeltaClA = 0., BrakeDeltaCdA = 0.;
    double LoadRefN = 6600., RearLoadRefN = 0., LoadSlope = 0., LoadClampMin = .74, LoadClampMax = 1.08;
    double Crr = 0., CgHeightM = .45, WheelbaseM = 3.0, WheelRadiusM = .35;
    double StaticFrontShare = .40, FrontAeroBalance = .44;
    double BrakeTorqueFrontNm = 0., BrakeTorqueRearNm = 0.;

    bool bUltra = false;
    bool bGT3 = false;
    double AvailableDCWatts = 0.;
    void UseUltra(double GripScale);
    void UseGT3(double GripScale, const TourUltra::FVehicleState& State);
    // Explicit package selection so AutoDrive plans against the same grip,
    // brake capacity and active aero that the active/compat/mode setup uses.
    void UseUltra(double GripScale, bool bPhysicsCompat, const TCHAR* BrakeModeName);
    TourBrakePlanner::FBrakeEnvelope BuildBrakeEnvelope() const;
    double BrakeCapacityN(double SpeedMps) const;
    double Resistance(double Speed) const;
    double Drive(double Speed) const;
    double Pedal(double RequiredForce, double Speed) const;
};

struct FRacingDriver
{
    FVehicleEnvelope Car;
    FRoute Line;
    TArray<double> Speed, Curvature;
    TourBrakePlanner::FRouteBrakePlan SharedPlan;
    EAIDifficulty Difficulty = EAIDifficulty::Medium;
    FAIDifficultyProfile Profile = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::Medium);
    FDriverTelemetry LastTelemetry;
    double Confidence = 1.;

    void Plan(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph,
        EAIDifficulty InDifficulty = EAIDifficulty::Medium);
    // Build the High-tier physics-coupled out-in-out route plan shared with TourBrakePlanner / FBrakeCue.
    static TourBrakePlanner::FRouteBrakePlan BuildSharedHighPlan(const FRoute& Road,
        const FVehicleEnvelope& Vehicle, double CapKph = 0.);

    // Re-plan the speed profile for the DC power actually expected over the
    // next second. The fitted line and curvature stay fixed.
    void SetPowerBudget(double Watts);

    // Racecraft lateral-offset hook (metres, + = right of racing line).
    // Smoothly blended and clamped inside safe track margins during Drive().
    void SetLateralOffset(double OffsetMeters, double BlendRateMps = 2.5);
    double GetCurrentLateralOffsetM() const { return CurrentLateralOffsetM; }
    double GetTargetLateralOffsetM() const { return TargetLateralOffsetM; }

    // Position and axle geometry in UE cm, velocity in m/s, yaw in rad/s,
    // measured absolute tire slip in radians and steering limit in degrees.
    void Drive(double Dt, int32 RoadEdge, FVector2D Position, FVector2D Forward, FVector2D Velocity,
               double YawRate, double Slip, double Rear, double Wheelbase, double Limit,
               float& Steering, float& Throttle, float& Brake, double& TargetKph);

    double SpeedCapKph = 0., PlanPowerWatts = 0.;
    void UpdateSpeeds();

private:
    TArray<FVector2D> LinePointsM;
    TArray<double> CenterHalfWidthsM;
    double TargetLateralOffsetM = 0.;
    double CurrentLateralOffsetM = 0.;
    double LateralOffsetBlendRateMps = 2.5;
    double FilteredSteerRad = 0.;
    double PrevThrottle = 0.;
    double PrevBrake = 0.;
    double TotalDistanceM = 0.;
    bool bHasDriven = false;
};
}
