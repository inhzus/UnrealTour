#pragma once

#include "AI/TourAIRacecraftTypes.h"
#include "AI/TourAIDriverProfile.h"
#include "AI/TourAICircuitTopology.h"
#include "AI/TourAILateralSafety.h"
#include "AI/TourAILongitudinalArbitrator.h"
#include "TourRoute.h"
#include "TourStartSequence.h"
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

// Named, physically meaningful AI driving personalities.
// Differentiation comes from cornering geometry, braking/trail-braking physics,
// steering/throttle dynamics, and racecraft tendencies — never fake speed multipliers.
enum class EAIPersonality : uint8
{
    Balanced = 0,      // Neutral baseline (preserves existing single-car 3-tier AI exactly)
    ApexHunter = 1,    // Aggressive / late-braker: deeper trail-braking, tighter kerb attack, inside dives
    PrecisionPace = 2, // Smooth / exit-focused: earlier braking, late-apex square-off, stronger exit traction
    Count = 3
};

const TCHAR* PersonalityName(EAIPersonality Personality);
const TCHAR* PersonalityShortTag(EAIPersonality Personality);
bool ParsePersonality(const FString& Text, EAIPersonality& Out);

struct FAIPersonalityProfile
{
    EAIPersonality Kind = EAIPersonality::Balanced;

    // --- Out-in-out geometry modifiers ---
    // [Tuned] Shift in painted white-line clearance (m); negative = tighter edge attack.
    double EdgeMarginDeltaM = 0.0;
    // [Tuned] Opt-in shift in inside apex kerb allowance (m; 0.00 m for default AI).
    double ApexKerbDeltaM = 0.0;
    // [Tuned] Opt-in shift in outer exit kerb allowance (m; 0.00 m for default AI).
    double ExitKerbDeltaM = 0.0;
    // [Tuned] Shift in exit-curvature weighting; positive = later apex to straighten exit earlier.
    double ExitCurvatureWeightDelta = 0.0;

    // --- Friction-circle braking, cornering & traction modifiers ---
    // [Rationale] Multiplicative trim on straight/entry braking utilization (>1 = later braking point).
    double BrakeUseScale = 1.0;
    // [Rationale] Multiplicative trim on mid-corner lateral grip utilization.
    double LateralUseScale = 1.0;
    // [Rationale] Multiplicative trim on corner-exit driven-axle traction utilization (>1 = earlier exit drive).
    double ThrottleGripUseScale = 1.0;
    // [Physical] Delta on friction-ellipse combined-slip exponent p (negative = deeper trail-braking).
    double TrailBrakeExponentDelta = 0.0;

    // --- Closed-loop pedal & steering shaping ---
    // [Rationale] Delta on active trail-braking blend (0..1).
    double TrailBrakeBlendDelta = 0.0;
    // [Rationale] Scale on turn-in front-load yaw-trim gain.
    double TrailBrakeYawTrimScale = 1.0;
    // [Rationale] Scale on straight-line peak brake pedal ceiling.
    double MaxBrakePedalScale = 1.0;
    // [Rationale] Scale on hydraulic brake anticipation horizon (<1 = later brake attack).
    double BrakeAnticipationScale = 1.0;
    // [Rationale] Scale on progressive throttle slew rate (>1 = sharper, <1 = smoother).
    double ThrottleRampScale = 1.0;
    // [Rationale] Scale on brake release slew rate into apex.
    double BrakeReleaseRateScale = 1.0;
    // [Rationale] Scale on steering command bandwidth (>1 = snappier turn-in, <1 = silky smooth).
    double SteerBandwidthScale = 1.0;
    // [Rationale] Scale on pure-pursuit preview horizon (<1 = sharper attack, >1 = smoother arc).
    double LookaheadScale = 1.0;
    // [Rationale] Delta on tire slip reserve threshold (rad).
    double SlipReserveDeltaRad = 0.0;
    // [Rationale] Scale on active oversteer countersteer gain.
    double CountersteerScale = 1.0;

    // --- Multi-car racecraft tendencies ---
    // [Rationale] Target slipstream following time gap when trailing inline (s).
    double FollowingGapTimeS = 0.55;
    // [Rationale] Hard minimum bumper-to-bumper following gap when inline (m).
    double MinFollowGapM = 7.5;
    // [Rationale] Closing speed required to commit to an overtaking lane change (m/s).
    double OvertakeCommitThresholdMps = 0.9;
    // [Rationale] Passing lane preference into corners (+1 = aggressive inside dive, -1 = outside/switchback).
    double InsideDiveBias = 0.0;
    // [Rationale] Defensive inside-line shift assertiveness when challenged from behind (0..1).
    double DefenseAssertiveness = 0.55;
    // [Rationale] Lateral door-to-door clearance kept when side-by-side with another car (m).
    double SideBySideClearanceM = 1.05;

    static FAIPersonalityProfile ForPersonality(EAIPersonality Personality);
    static FAIPersonalityProfile ForDriverDNA(const TourAI::FDriverDNA& DNA);
};

// Named, SI-annotated racing-AI calibration profile per difficulty tier.
// Differentiation is physical (racing line, friction-circle utilization,
// trail-braking depth, throttle/steering dynamics), never artificial top-speed caps.
struct FAIDifficultyProfile
{
    EAIDifficulty Tier = EAIDifficulty::Medium;

    // --- Out-in-out racing-line solver parameters ---
    // [Tuned] Lateral clearance between chassis edge and painted white line (m).
    double EdgeMarginM = TourBrakePlanner::RacingLineCalibration::MediumEdgeMarginM;
    // [Tuned] Track-adaptive centerline lateral excursion sanity ceiling (m).
    double MaxOffsetM = TourBrakePlanner::RacingLineCalibration::MediumMaxOffsetM;
    // [Tuned] Opt-in inward clearance permitted ONLY on inside apex kerb zones (m; 0.00 m default).
    double ApexKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::MediumApexKerbAllowanceM;
    // [Tuned] Opt-in outward clearance permitted ONLY on outer exit kerb zones (m; 0.00 m default).
    double ExitKerbAllowanceM = TourBrakePlanner::RacingLineCalibration::MediumExitKerbAllowanceM;
    // [Tuned] Asymmetric exit-curvature penalty prioritizing late-apex / early-straightening exits.
    double ExitCurvatureWeight = TourBrakePlanner::RacingLineCalibration::MediumExitCurvatureWeight;
    // [Tuned] Fraction of available lateral corridor used (0..1; <1 keeps novice lines near center).
    double CorridorBlend = TourBrakePlanner::RacingLineCalibration::MediumCorridorBlend;
    // [Tuned] Curvature-rate regularization lambda (m^2) suppressing entry/apex curvature kinks.
    double CurvatureRateWeight = TourBrakePlanner::RacingLineCalibration::MediumCurvatureRateWeight;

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
    FAIDifficultyProfile ApplyPersonality(EAIPersonality Personality) const;
    FAIDifficultyProfile ApplyDriverDNA(const TourAI::FDriverDNA& DNA) const;
};

// External multi-car racecraft command fed cleanly into FRacingDriver each tick.
struct FRacecraftInput
{
    // Desired lateral offset from optimal racing line (m, + = right).
    double LateralOffsetM = 0.0;
    // Desired lateral coordinate directly from track centerline (m, + = right).
    // When bUseTrackCenterlineLat is true, FRacingDriver slews in track-centerline coordinates
    // so turn-in swings of the optimal racing line never induce lag or door-drift during 2-wide battles.
    double TargetTrackLateralM = 0.0;
    // Lateral offset slew rate (m/s).
    double BlendRateMps = 2.5;
    // Optional longitudinal safety speed cap (m/s; 0 = uncapped).
    double LongitudinalSpeedCapMps = 0.0;
    // Lead vehicle longitudinal acceleration (m/s^2, LPF filtered) for smooth launch/draft feedforward.
    double LeadAccelMps2 = 0.0;
    // Bumper gap minus desired following gap (m; > 0 = room to accelerate).
    double GapErrorM = 0.0;
    // C^1-continuous IDM/MPC longitudinal follower acceleration ceiling (m/s^2) when bHasContinuousFollow is true.
    double FollowAccelCmdMps2 = 0.0;
    // Smooth C^1 lateral inline relevance weight [0..1] for continuous follower handoff.
    double FollowLaneWeight = 0.0;
    // Physical time-to-collision (s) and curved-corridor bumper gap (m) to closest inline lead car
    // for the strict Zone 3 collision-imminent emergency gate (TTC < 0.75 s).
    double InlineTtcS = 99.0;
    double InlineBumperGapM = 999.0;
    // Normalized aerodynamic slipstream factor [0.0 free air .. 1.0 peak draft] (Phase 2A/2.0-B hook).
    double AeroDraft = 0.0;
    // Active racecraft state tag (mirrors TourRace::ERacecraftState).
    uint8 State = 0;
    // True when following a longitudinal lead car whose LeadAccelMps2 is valid.
    bool bHasLongitudinalLead = false;
    // True when FollowAccelCmdMps2 & FollowLaneWeight supply continuous C^1 IDM/MPC following control.
    bool bHasContinuousFollow = false;
    // True when TargetTrackLateralM should be tracked directly in centerline coordinates.
    bool bUseTrackCenterlineLat = false;
    // True when actively running a passing/defending/side-by-side offset.
    bool bActive = false;
    // True when longitudinally overlapped 2-wide / 3-wide with a rival (Item 329 Wave 4C).
    bool bSideBySide = false;
    // True when actively executing a committed passing play (O1/O2/O3/O4) or leading a side-by-side duel,
    // authorizing short-term physics-legal tire/brake utilization push (gated strictly on cool tires & CBF).
    bool bCommittedAttack = false;
    // True when 2-wide without imminent door-contact risk within 25 m of corner exit (Item 351 AI 4.2 Wave 2),
    // raising SmoothedOffLineCapMps recovery slew from 18.0 -> 32.0 m/s^2 for crisp 2-wide exit acceleration.
    bool bTwoWideExitRelease = false;
    // True when actively defending the inside line (C5, post-launch; Item 352 AI 4.2 Wave 3),
    // restoring physical 0.88 inside geometric tightening in SolveDisplacedArcBraking.
    bool bActiveInsideDefense = false;
    // Step 13 3-zone tire thermal & wear coupling (1.0 when optimal / !Thermal.bValid).
    double ThermalPaceScale = 1.0;
    double ThermalGripConservatism = 1.0;
    TourAI::FAITireThermalSnapshot Thermal;
    // Direct C^2 quintic Frenet trajectory & 35 m unified track-centerline proximity (Item 329 Wave 4).
    TourAI::FQuinticLateralPoly QuinticPoly;
    double QuinticNextLatM = 0.0;
    double QuinticSlope = 0.0;
    double QuinticCurvInvM = 0.0;
    double NearestRivalGapM = 999.0;
    bool bHasQuinticPoly = false;
    // Bounded, recoverable pressure-gated micro-mistake terms (strictly neutral in clean air).
    double MistakeBrakeDelayM = 0.0;
    double MistakeApexWideOffsetM = 0.0;
    double MistakeExitThrottleScale = 1.0;
    // AI 4.3 Wave 1 (P0-05 & P0-02): 240 m yellow-flag stop constraint & recovery gravel steer release.
    double YellowFlagStopGapM = 999.0;
    double YellowFlagObstacleSpeedMps = 0.0;
    bool bYellowFlagBlocked = false;
    bool bReleaseGravelSteerClamp = false;
    // AI 4.3 Wave 2 (P1-02 / P1-03 / P1-04): Mutually exclusive top-level driver mode & Blue Flag speed scale.
    TourAI::EAIDriverMode DriverMode = TourAI::EAIDriverMode::Racing;
    double BlueFlagSpeedScale = 1.0;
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
    double OffLineSpeedCapMps = 0.;
    double RacecraftSpeedCapMps = 0.;
    uint8 RacecraftState = 0;
    bool bTrailBraking = false;
    bool bOffLineBrakeCompActive = false;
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
    double FullBrakeDeltaClA = 0., FullBrakeDeltaCdA = 0.; // Unscaled active braking aero for cue plan
    double LoadRefN = 6600., FrontLoadRefN = 0., RearLoadRefN = 0., LoadSlope = 0., LoadClampMin = .74, LoadClampMax = 1.08;
    double Crr = 0., CgHeightM = .45, WheelbaseM = 3.0, HalfTrackM = .85, WheelRadiusM = .35;
    double StaticFrontShare = .40, FrontAeroBalance = .44;
    double BrakeTorqueFrontNm = 0., BrakeTorqueRearNm = 0.;
    // AI 4.0 Layer 1 physics-derived calibration fields (0 / neutral defaults preserve legacy synthetic tests).
    double PeakSlipAngleRad = 0.125;
    double PeakSlipRatio = 0.10;
    double BrakeMu = 0.;
    double BrakeLoadSlopeFront = -1.;
    double BrakeLoadSlopeRear = -1.;
    double FrontCorneringStiffNPerRad = 0.;
    double RearCorneringStiffNPerRad = 0.;
    double TransientLatTauS = 0.;
    double AbsEfficiency = 1.0;
    double AbsHighSpeedSlipLoss = 0.;
    double BrakeAttackTauS = 0.030;
    double UndersteerGradientRadPerMps2 = 0.0020;
    double CalibratedBrakeAnticipationS = 0.;
    double RollStiffnessNmPerRad = 0.;
    double StaticCamberAvgRad = 0.;
    // AI 4.3 Wave 1 (L0): 4-wheel geometry, real TourAero wake envelope & calibrated lookahead.
    double TireTreadHalfM = 0.16;
    double FrontOverhangM = 2.30;
    double RearOverhangM = 2.10;
    double AeroDraftStrength = 0.40;
    double AeroDraftMaxRangeM = TourAI::Gt3DraftMaxRangeM;
    double AeroDraftTaperStartM = TourAI::Gt3DraftTaperStartM;
    double AeroDraftDecayM = TourAI::Gt3DraftDecayM;
    double AeroDraftFrontDownforceLoss = TourAI::Gt3DraftFrontDownforceLoss;
    double AeroDraftRearDownforceLoss = TourAI::Gt3DraftRearDownforceLoss;
    double AeroDraftNetDownforceLoss = TourAI::Gt3DraftNetDownforceLoss;
    double CalibratedLookaheadTimeS = 0.0;
    double CalibratedMinLookaheadM = 0.0;
    double CalibratedMaxLookaheadM = 0.0;

    bool bUltra = false;
    bool bGT3 = false;
    // AI 4.3 Wave 2 (P1-07): True physical wet surface wetness [0..1] for standing-water hydroplaning
    // (replaces legacy hardcoded WetFactor = 0.78!). Strictly 0.0 on dry asphalt.
    bool bWetMode = false;
    double Wetness = 0.0;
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
    TArray<double> Speed, Curvature, SignedCurvature;
    TourBrakePlanner::FRouteBrakePlan SharedPlan;
    TourAI::FTacticalCircuitGraph CircuitTopology;
    EAIDifficulty Difficulty = EAIDifficulty::Medium;
    EAIPersonality Personality = EAIPersonality::Balanced;
    TourAI::FDriverDNA DriverDNA = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced);
    TourAI::FAITireThermalSnapshot LiveThermal;
    double LineFamilyCornerSpreadMaxM = 0.0;
    double LineFamilyCornerSpreadMedianM = 0.0;
    double IsoPaceTrimApplied = 1.0;
    int32 IsoPaceBrentIterations = 0;
    FAIDifficultyProfile Profile = FAIDifficultyProfile::ForDifficulty(EAIDifficulty::Medium);
    FAIPersonalityProfile PersonalityProfile = FAIPersonalityProfile::ForPersonality(EAIPersonality::Balanced);
    FDriverTelemetry LastTelemetry;
    double Confidence = 1.;

    void Plan(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph,
        EAIDifficulty InDifficulty = EAIDifficulty::Medium,
        EAIPersonality InPersonality = EAIPersonality::Balanced,
        const TourAI::FDriverDNA* InDriverDNA = nullptr);
    // AI 4.3 Wave 2 (P1-08): Hot-swap SharedPlan / Line / Speed / Profile mid-session WITHOUT zeroing
    // live FilteredSteerRad, FilteredCmdAccelMps2, PrevThrottle/PrevBrake, or TotalDistanceM!
    void ReplanPreservingRuntimeState(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph,
        EAIDifficulty InDifficulty = EAIDifficulty::Medium,
        EAIPersonality InPersonality = EAIPersonality::Balanced,
        const TourAI::FDriverDNA* InDriverDNA = nullptr);
    void SetDriverCarIndex(int32 InCarIndex) { DriverCarIndex = InCarIndex; }
    int32 GetDriverCarIndex() const { return DriverCarIndex; }
    double GetFilteredSteerRadForTest() const { return LateralState.FilteredSteerRad; }
    double GetFilteredCmdAccelForTest() const { return LongitudinalState.FilteredCmdAccelMps2; }
    double GetTotalDistanceMForTest() const { return LateralState.TotalDistanceM; }
    double GetPrevThrottleForTest() const { return LongitudinalState.PrevThrottle; }
    double GetPrevBrakeForTest() const { return LongitudinalState.PrevBrake; }
    void SetThermalSnapshot(const TourAI::FAITireThermalSnapshot& InThermal) { LiveThermal = InThermal; }
    // Build the High-tier physics-coupled out-in-out route plan shared with TourBrakePlanner / FBrakeCue.
    static TourBrakePlanner::FRouteBrakePlan BuildSharedHighPlan(const FRoute& Road,
        const FVehicleEnvelope& Vehicle, double CapKph = 0.);

    // Batch deduplicated parallel pre-solver + cache warm for multi-car grids & menu pre-warming.
    struct FPlanBatchRequest
    {
        FVehicleEnvelope Vehicle;
        double SpeedCapKph = 0.;
        EAIDifficulty Difficulty = EAIDifficulty::Medium;
        EAIPersonality Personality = EAIPersonality::Balanced;
        bool bUseDriverDNA = false;
        TourAI::FDriverDNA DriverDNA = TourAI::FDriverDNA::ForArchetype(TourAI::EDriverArchetype::Balanced);
    };
    static void PrewarmPlansBatch(const FRoute& Road, const TArray<FPlanBatchRequest>& Requests);
    static void ClearPlanCacheForTest();
    static void GetPlanCacheStatsForTest(int32& OutMemoryHits, int32& OutDiskHits, int32& OutBuilds);

    // Re-plan the speed profile for the DC power actually expected over the
    // next second. The fitted line and curvature stay fixed.
    void SetPowerBudget(double Watts);

    // Racecraft lateral-offset hook (metres, + = right of racing line).
    // Smoothly blended and clamped inside safe track margins during Drive().
    void SetLateralOffset(double OffsetMeters, double BlendRateMps = 2.5);
    void SetRacecraftInput(const FRacecraftInput& Input);
    // Option B: Live off-track gravel & dirty-tire contamination feedback (both 0.0 on clean asphalt).
    void SetSurfaceFeedback(double GravelFraction, double MaxTireDebris);
    // Reset transient controller filters, offsets, launch distance, and confidence
    // before a standing-start launch (e.g. during 10 s grid hold or after ReturnToGrid).
    void ResetForStandingStart();
    double GetCurrentLateralOffsetM() const { return LateralState.CurrentLateralOffsetM; }
    double GetTargetLateralOffsetM() const { return TargetLateralOffsetM; }
    double GetCurrentTrackLateralM() const { return LateralState.CurrentTrackLateralM; }
    bool IsTrackingCenterlineLat() const { return LateralState.bTrackingCenterlineLat; }
    double GetLastAppliedFfWeight() const { return LateralState.LastAppliedFfWeight; }
    double GetLastQuinticCurvFfInvM() const { return LateralState.LastQuinticCurvFfInvM; }
    double GetLastHighSpeedYawGuardW() const { return LateralState.LastHighSpeedYawGuardW; }
    double GetActiveAeroDraft() const { return FMath::Clamp(ActiveRacecraft.AeroDraft, 0., 1.); }
    // AI 4.3 Wave 1 (L0): Unified real-vehicle physics capability bundle shared across all AI modules.
    TourAI::FAIVehicleCapabilityView BuildCapabilityView(double SpeedMps, double MuScale = 1.0, double AeroScale = 1.0) const;
    const TourAI::FAIVehicleCapabilityView& GetCapabilityView() const { return CachedCapability; }
    const TourAI::FLongitudinalArbitratorOutput& GetLastLongitudinalOutput() const { return LastLongOut; }
    const TourAI::FLateralControlOutput& GetLastLateralOutput() const { return LastLatOut; }
    // Physical mid-corner dirty-air cornering speed budget scale (Item 329 Wave 4):
    //   sqrt(max(MinBudgetScale^2, 1 - FrontAeroCornerGain * Gt3DraftFrontDownforceLoss * LiveDraft * AeroCornerW))
    // Strictly 1.0 in clean air (LiveDraft == 0) and on straights (AbsCurvInvM <= CurvOnsetInvM).
    static double ComputeDirtyAirCornerSpeedScale(
        double LiveDraft, double SpeedMps, double AbsCurvInvM, double VerticalCurvInvM = 0.0);
    double SampleSignedCurvatureAhead(int32 NearEdge, double AheadMeters) const;
    double SamplePlannedLateralOffsetM(int32 EdgeIndex) const;
    double SampleHalfWidthM(int32 EdgeIndex) const;
    // Build a zero-allocation non-owning preview view over the solved racing line & road widths
    // for TourAI::FTourAISpatialField 2-4 s kinodynamic trajectory prediction.
    TourAI::FTrackPreviewView BuildTrackPreviewView(double TrackLengthM, double FallbackHalfWidthM,
        double FallbackPlanLatM, double FallbackUpcomingK, double FallbackSpeedMps) const;

    // Straight-line pre-downshift advisory (-1 downshift, 0 none) for sequential GT3 gearboxes.
    // Triggers only during heavy low-lat-G straight braking when planned corner target speed
    // requires a lower gear and predicted next-gear RPM stays safely below redline.
    int32 ComputeAdvisoryShift(int32 RoadEdge, double SpeedMps, double BrakePedal,
        double LatAccelMps2, int32 CurrentGear, double WheelRadiusM, double FinalDrive,
        const double* GearRatios, int32 NumGears, double RedlineRpm, bool bShiftActive) const;

    // Position and axle geometry in UE cm, velocity in m/s, yaw in rad/s,
    // measured absolute tire slip in radians and steering limit in degrees.
    // Optional bShiftActive freezes high-frequency brake chatter during gearbox shift events.
    // Optional PositionZCm enables 3D Z-aware Project3D deck disambiguation on
    // multi-deck crossovers (Suzuka Figure-8) if RoadEdge == INDEX_NONE.
    void Drive(double Dt, int32 RoadEdge, FVector2D Position, FVector2D Forward, FVector2D Velocity,
               double YawRate, double Slip, double Rear, double Wheelbase, double Limit,
               float& Steering, float& Throttle, float& Brake, double& TargetKph,
               bool bShiftActive = false, double PositionZCm = 0.0);

    double SpeedCapKph = 0., PlanPowerWatts = 0.;
    void UpdateSpeeds();

private:
    TArray<FVector2D> LinePointsM;
    TArray<double> CenterHalfWidthsM;
    double TargetLateralOffsetM = 0.;
    double LateralOffsetBlendRateMps = 2.5;
    FRacecraftInput ActiveRacecraft;
    double ActiveGravelFraction = 0.;
    double ActiveMaxTireDebris = 0.;
    TourAI::FAIVehicleCapabilityView CachedCapability;
    TourAI::FLateralControlState LateralState;
    TourAI::FLongitudinalArbitratorState LongitudinalState;
    TourAI::FLateralControlOutput LastLatOut;
    TourAI::FLongitudinalArbitratorOutput LastLongOut;
    int32 DriverCarIndex = 0;
};

// Build inner apex & outer exit kerb masks from a circuit survey, gated by MaxRideableKerbPeakHeightCm.
// Exposed for deterministic unit verification of opt-in kerb hooks.
void BuildSurveyKerbMasks(const TourCircuit::FTourCircuitSurvey& Survey,
    const TArray<double>& CenterStationsM,
    TArray<double>& OutLeftApexKerb, TArray<double>& OutRightApexKerb,
    TArray<double>& OutLeftExitKerb, TArray<double>& OutRightExitKerb);

// Named SI calibration constants for edge-relative lateral guardrails and Stanley apex tracking (Item 228).
namespace LateralControlCalibration
{
    // [Tuned] Free-air steering guardrail inward margin inside (HalfWidth - Car.HalfWidth) (m).
    inline constexpr double FreeAirSteerGuardInwardMarginM = 0.05;      // m
    // [Tuned] Racecraft steering guardrail inward margin inside (HalfWidth - Car.HalfWidth) (m);
    // active only during off-line/2-wide maneuvers (not clean inline drafting on the white line).
    inline constexpr double RacecraftSteerGuardInwardMarginM = 0.40;    // m
    // [Tuned] Free-air throttle-cut overshoot allowance past (HalfWidth - Car.HalfWidth) (m);
    // triggers only if pushing outside asphalt onto grass/runoff past the white line.
    inline constexpr double FreeAirThrottleGuardOvershootM = 0.08;      // m
    // [Tuned] Racecraft throttle-cut inward margin inside (HalfWidth - Car.HalfWidth) (m);
    // active only during off-line/2-wide maneuvers so inline drafters keep 100% corner-exit throttle.
    inline constexpr double RacecraftThrottleGuardInwardMarginM = 0.28; // m
    // [Tuned] Corner outward lateral-velocity deadband (m/s) before predictive steering edge guarding activates.
    inline constexpr double OutwardEdgeVelDeadbandMps = 1.20;           // m/s
    // [Tuned] Predictive outward-velocity lookahead horizon (s) for corner racecraft steering edge guarding.
    inline constexpr double RacecraftOutwardEdgeLookaheadS = 0.22;      // s
    // [Tuned] Pressure-mistake apex-wide lateral drift ceiling (m) bounded for white-line corridors.
    inline constexpr double PressureMistakeMaxWideOffsetM = 0.30;       // m
    // [Tuned] Pressure-mistake brake-delay anticipation scale (dimensionless) bounded for white-line corridors.
    inline constexpr double PressureMistakeBrakeDelayScale = 0.35;      // dimensionless
    // [Tuned] Standing-start launch calm ramp distance window (m) preventing 1st-gear diagonal overshoot toward far-edge racing lines.
    inline constexpr double LaunchCalmStartDistanceM = 12.0;            // m
    inline constexpr double LaunchCalmEndDistanceM = 95.0;              // m
    // [Tuned] Initial standing-start pure-pursuit lookahead floor (m) for smooth launch merge.
    inline constexpr double LaunchMinLookaheadM = 32.0;                 // m
    // [Tuned] Edge-relative racecraft straight-line asphalt clearance (m).
    inline constexpr double StraightRacecraftEdgeMarginM = 0.35;        // m
    // [Tuned] Edge-relative racecraft cornering asphalt clearance (m; smoothly blended over K in [0.0035, 0.0095]).
    inline constexpr double CornerRacecraftEdgeMarginM = 0.55;          // m
    // [Tuned] Edge-relative racecraft tight-hairpin asphalt clearance (m; smoothly blended above HairpinCurvatureThresholdInvM).
    inline constexpr double HairpinRacecraftEdgeMarginM = 0.72;         // m
    // [Tuned] Curvature ramp start (1/m) for smooth tight-hairpin racecraft clearance blending (La Source, Bus Stop, Village, Vale).
    inline constexpr double HairpinCurvatureThresholdInvM = 0.016;      // 1/m
    // [Tuned] Edge-relative relative-offset racecraft clearance on straights/low-speed corners (m).
    inline constexpr double RelativeRacecraftEdgeMarginM = 0.45;        // m
    // [Tuned] Edge-relative relative-offset clearance in high-speed sweepers (>55 m/s, e.g. Blanchimont) (m).
    inline constexpr double HighSpeedSweeperRelativeEdgeMarginM = 0.90; // m
    // [Tuned] Clean-corner preview curvature feedforward blend (dimensionless; raised 0.50 -> 0.58).
    inline constexpr double CleanCornerFeedforwardWeight = 0.58;        // dimensionless
    // [Tuned] Active lane-change preview curvature feedforward blend (dimensionless).
    inline constexpr double LaneChangeFeedforwardWeight = 0.15;         // dimensionless
    // [Tuned] Stanley cross-track steering correction clamp (rad; raised 0.075 -> 0.095 rad).
    inline constexpr double StanleyCrossTrackClampRad = 0.095;          // rad
    // [Tuned] Centerline-to-racing-line return bridge handoff threshold (m; Item 250 Pillar 1):
    // when exiting centerline tracking mode (Launch Corridor / O6_SideBySide) back to the planned
    // racing line, remain in centerline projection until within this distance of HerePlanOffM (or
    // after crossing onto it) so rapid LookIdx PlanOff swings never induce overshoot wobble.
    inline constexpr double CenterlineReturnBridgeThreshM = 0.25;       // m
    // [Tuned] Symmetric finite-difference half-span (m; Item 250 Pillar 1) used on near-straight
    // centerline sections to recover true track-centerline slope and curvature across sweeping
    // racing lines (e.g. Spa S/F straight -0.77 -> -5.98 m, Silverstone straights).
    inline constexpr double CenterlinePlanFiniteDiffStepM = 6.0;        // m
    // [Tuned] Clamp ceiling on racing-line lateral-offset second derivative d^2(PlanOff)/ds^2
    // (1/m; Item 250 Pillar 1) during near-straight centerline curvature recovery.
    inline constexpr double CenterlinePlanCurvClampInvM = 0.012;        // 1/m
    // [Tuned] Curvature fade window (1/m; Item 250 Pillar 1) restricting centerline PlanOff
    // slope/curvature compensation strictly to near-straight sections (1.0 <= 0.0020, 0.0 >= 0.0045).
    inline constexpr double CenterlineStraightCompFadeStartInvM = 0.0020; // 1/m
    inline constexpr double CenterlineStraightCompFadeEndInvM = 0.0045;   // 1/m
    // [Physical] Unified 35 m track-centerline state hysteresis & C^2 quintic execution constants (Item 329 Wave 4).
    inline constexpr double UnifiedCenterlineEnterRangeM = 35.0;          // m: rival proximity entering unified frame
    inline constexpr double UnifiedCenterlineExitRangeM = 45.0;           // m: hysteresis distance exiting unified frame
    inline constexpr double UnifiedCenterlineSettleHoldS = 1.20;          // s: post-maneuver settle timer avoiding mode chatter
    inline constexpr double UnifiedCenterlineReleaseErrM = 0.08;          // m: max offset from racing line to release to solo frame
    inline constexpr double QuinticLaneChangeFeedforwardWeight = 0.52;    // dimensionless: smooth C^2 curvature FF during lane changes
    inline constexpr double SideBySideUrgentFeedforwardWeight = 0.28;   // dimensionless: responsive pursuit FF during urgent 2-wide door clearance
    inline constexpr double QuinticPeakSlopeFactor = 1.875;             // dimensionless: exact 15/8 peak derivative factor of C^2 quintic (10x^3-15x^4+6x^5)
    inline constexpr double QuinticResolveTargetTolM = 0.35;            // m: persistent quintic target-change deadband preventing fixed-L re-solve instability
    inline constexpr double QuinticResolveCurvDamp = 0.50;              // dimensionless: damping on NDoublePrime0 on target change for unconditional stability
    inline constexpr double QuinticMaxInitSlope = 0.15;                 // rad/m: initial slope bound when solving a fresh C^2 quintic
    inline constexpr double QuinticMaxInitCurvInvM = 0.008;             // 1/m: initial curvature bound when solving a fresh C^2 quintic
    inline constexpr double QuinticAimPreviewFrac = 0.25;               // dimensionless: gentle C^2 lookahead fraction avoiding 32 m launch-horizon overshoot
    inline constexpr double QuinticAimPreviewCapM = 5.0;                // m: cap on quintic aim preview distance beyond CurrentTrackLateralM
    inline constexpr double QuinticMaxSlopeFeedforward = 0.25;            // rad/m (dn/ds clamp ~14 deg)
    inline constexpr double QuinticMaxCurvFeedforwardInvM = 0.020;        // 1/m: C^2 quintic curvature feedforward clamp
    // [Control-Theory] Critically-damped (zeta = 1.0) C^2 deviation-frame return-to-C0 gains (Item 329 Wave 4B):
    // Tracks deviation e(t) = n(t) - n_plan(s(t)) with e_ddot = -w^2*e - 2*w*e_dot so pure C0 cars have
    // strictly 0.000 m phase lag through rapid S-bends (Eau Rouge, Maggotts/Becketts, Spoon) while maneuver
    // exit decays smoothly inside legal track edges with zero overshoot and zero stale shove-off.
    inline constexpr double CenterlineReturnOmegaPerS = 3.20;             // rad/s: critically-damped natural frequency
    inline constexpr double CenterlineReturnMaxAccelMps2 = 10.0;          // m/s^2: C^2 lateral acceleration cap during return
    inline constexpr double CenterlineReturnLookMaxS = 0.45;              // s: max lookahead decay horizon for closed-form e_look(t)
}

// Named SI calibration constants for physical mid-corner dirty-air cornering speed budget (Item 329 Wave 4).
// Reflects TourAero's -14% physical front-splitter downforce washout in 150-235 kph high-aero corners
// (Maggotts/Becketts, Suzuka Degner 1 -> ~2.8-4.0% smooth cornering speed budget trim), while remaining
// strictly 1.000 (0.0% trim) in clean air, on straights, and in low-speed mechanical-grip hairpins.
namespace DirtyAirCornerBudgetCal
{
    // [Physical] 1/m: road curvature onset (R = 357 m; strictly 0 on straights) and full aero cornering load (R = 139 m).
    inline constexpr double CurvOnsetInvM = 0.0028;
    inline constexpr double CurvFullInvM  = 0.0072;
    // [Physical] m/s: speed onset (~108 kph) and full high-aero sensitivity (~158 kph; covers Degner 1 & Maggotts).
    inline constexpr double SpeedOnsetMps = 30.0;
    inline constexpr double SpeedFullMps  = 44.0;
    // [Physical] dimensionless k_aero in sqrt(1 - k_aero * Gt3DraftFrontDownforceLoss * LiveDraft * AeroCornerW):
    // Item 351 AI 4.2 Wave 2: tuned 0.65 -> 0.42 (~-1.8%..-2.8% feedforward trim matching physical TourAero
    // -14%/-6% downforce loss without double-penalizing Abbey/Farm into a 14.7 m gap blow-up).
    inline constexpr double FrontAeroCornerGain = 0.42;
    // [Physical] dimensionless lower safety floor on dirty-air cornering speed budget scale.
    inline constexpr double MinBudgetScale = 0.90;
    // [Physical] dimensionless valley-compression normal-load credit (VertK > 0, e.g. Spa Eau Rouge adds +0.8 g
    // mechanical vertical load, offsetting fractional aero normal-load loss while remaining 0 on flat corners).
    inline constexpr double ValleyCompressionCreditScale = 0.85;
    // [Physical] m/s^2: standard gravitational acceleration for valley-compression G normalization.
    inline constexpr double GravityMps2 = 9.81;
}

// [Estimated/Tuned] Option B minimal AI gravel-escape & dirty-tire cornering awareness constants.
// Strictly inactive when ActiveGravelFraction <= AiSurfaceActiveThreshold and
// ActiveMaxTireDebris <= AiSurfaceActiveThreshold (0.000 change on dry asphalt/kerbs).
inline constexpr double AiSurfaceActiveThreshold = 0.02;       // dimensionless, activation deadband
inline constexpr double AiGravelSteerCapRad = 0.22;            // rad (~12.6 deg), straight-wheel gravel escape steer limit
inline constexpr double AiGravelThrottleCap = 0.55;            // dimensionless, progressive gravel escape throttle cap preventing spin-digging
inline constexpr double AiGravelEscapeSpeedMps = 14.0;         // m/s (~50 km/h), smooth gravel-escape target speed floor
inline constexpr double AiDirtyTireCornerSpeedMargin = 0.11;   // dimensionless, -11% corner speed at 100% dirty tires (~sqrt(1-0.22))

// Deterministic personality-flavored stationary grid launch-revving pedal [0..1]
// during the 10 s standing-start countdown (Phase 2B implemented by ai team).
float ComputeGridLaunchRevPedal(
    TourStart::ETourStartPhase Phase,
    double PhaseElapsedS,
    int32 LitRedLights,
    int32 CarIndex,
    EAIPersonality Personality);

// AI 4.3 Wave 2 (P1-05): Deterministic difficulty + DNA staggered standing-start launch reaction delay (s).
// High: 0.08-0.16 s, Medium: 0.16-0.28 s, Low: 0.26-0.42 s.
double ComputeLaunchReactionDelayS(
    EAIDifficulty Difficulty,
    int32 CarIndex,
    const TourAI::FDriverDNA& DNA);
}
