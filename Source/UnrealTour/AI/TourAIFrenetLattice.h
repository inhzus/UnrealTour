#pragma once

#include "CoreMinimal.h"
#include "Containers/StaticArray.h"
#include "TourAIRacecraftTypes.h"
#include "TourAIDriverProfile.h"
#include "TourAISpatialField.h"
#include "TourAITacticalPlanner.h"

namespace TourAI
{
    // Fixed zero-heap capacities for the AI 4.0 Wave 2 Unified C^2 Frenet Lattice & Hard CBF Filter.
    inline constexpr int32 MaxLatticeCandidates = 9;
    inline constexpr int32 LatticeHorizonNodes = 8;

    // 9 canonical Frenet lateral trajectory candidates evaluated in a single track-centerline frame.
    enum class ELatticeCandidateId : uint8
    {
        NominalRacingLine = 0,     // C0: DNA V/Base/U optimal racing line
        InsideAttack = 1,          // C1: Inside overtake / late-pull / dive / dummy feint
        OutsideSweep = 2,          // C2: Outside momentum sweep / linked-corner handover
        LeftZipperOrTwoWide = 3,   // C3: Left 2-wide parallel corridor / Lap 1 left zipper column
        RightZipperOrTwoWide = 4,  // C4: Right 2-wide parallel corridor / Lap 1 right zipper column
        DefensiveCover = 5,        // C5: FIA-legal proactive inside / mid-track / mirror / exit defense
        CleanAirWakeEscape = 6,    // C6: Clean-air wake escape in high-speed aero sweepers
        SwitchbackCutback = 7,     // C7: Over-under switchback wide entry -> inside apex cutback
        HoldCurrentCorridor = 8,   // C8: Zero-jerk current-corridor anchor (always FIA-safe fallback)
        Count = 9
    };

    // Named dimensionless / physical constants for Layer 3 Frenet Lattice & Hard CBF (RFC Section 2.3 & 2.4.1).
    // Strictly <= 6 top-level dimensionless cost weights; zero per-circuit or per-car branches.
    namespace FrenetLatticeCal
    {
        // [Dimensionless] 6 top-level normalized physical cost functional weights J(T).
        inline constexpr double WeightTimeProgress = 1.00;
        inline constexpr double WeightSmoothness   = 0.16;
        inline constexpr double WeightEdgeMargin   = 0.42;
        inline constexpr double WeightCarClearance = 1.65;
        inline constexpr double WeightIntentDNA    = 0.85;
        inline constexpr double WeightHysteresis   = 0.14;

        // [Physical] m/s^3 reference lateral jerk normalization for dimensionless C^2 smoothness cost
        // (calibrated to crisp 3.0 m / 1.55 s GT3 quintic lane change RMS jerk ~20 m/s^3).
        inline constexpr double RefLateralJerkMps3 = 28.0;

        // [Derived] s: horizon evaluation times matching FSpatialField corridor slices (0.25..3.0 s).
        inline constexpr double HorizonTimesS[LatticeHorizonNodes] = {
            0.25, 0.50, 0.75, 1.00, 1.50, 2.00, 2.50, 3.00
        };

        // [Dimensionless] CBF forward-invariance decay rates gamma (s^-1).
        inline constexpr double CbfTrackGammaPerS = 4.2;
        inline constexpr double CbfCarGammaPerS   = 3.4;

        // [Physical] m: mandatory FIA door clearance margin and kerb-lip inward asphalt buffer.
        inline constexpr double FiaMandatoryDoorMarginM    = 0.65;
        // [Physical] m: strict door clearance width (W_eff = CombW + 0.35 m) for longitudinal CBF
        // when committed to an open parallel passing corridor (Item 327 Wave 2).
        inline constexpr double CbfParallelPassDoorMarginM = 0.35;
        inline constexpr double KerbLipCbfMarginM          = 0.23;
        inline constexpr double FreeAirWhiteLineMarginM    = 0.04;

        // [Physical] Vehicle-specific CBF braking & lateral ceiling bounds (Item 327 Wave 2):
        // PeakBrakeDecelMps2 derived from Car.BrakeCapacityN(V)/Car.Mass * 0.94 (~19.2-20.4 m/s^2 GT3).
        inline constexpr double CbfBrakeCapacitySafetyScale = 0.94;  // dimensionless usable brake margin
        inline constexpr double CbfBrakeDecelMinMps2        = 11.0;  // m/s^2 lower safety clamp
        inline constexpr double CbfBrakeDecelMaxMps2        = 20.5;  // m/s^2 upper GT3 aero-brake clamp
        inline constexpr double CbfFallbackBrakeDecelMps2   = 15.0;  // m/s^2 legacy synthetic fallback when preview lacks envelope
        inline constexpr double CbfLatAccelMinMps2          = 10.0;  // m/s^2 lower lateral capacity clamp
        inline constexpr double CbfLatAccelMaxMps2          = 24.0;  // m/s^2 upper GT3 aero-cornering clamp
        inline constexpr double CbfFallbackLatAccelMps2     = 16.0;  // m/s^2 legacy synthetic fallback when preview lacks envelope

        // [FIA Rule 1] Corner-safe straight-line braking zone bounds (Wave 1 Item 326):
        // Restricts moving-under-braking enforcement strictly to straight-line braking zones
        // BEFORE corner turn-in so normal apex turn-in is never frozen mid-corner.
        // [Physical] m^-1: maximum road curvature for straight-line braking zone (R > 238 m).
        inline constexpr double FiaRule1MaxStraightCurvInvM      = 0.0042;
        // [Physical] m: minimum distance ahead of corner entry before turn-in begins.
        inline constexpr double FiaRule1MinDistToEntryM          = 14.0;
        // [Physical] m/s^2: straight-line braking deceleration threshold for reactive move guard.
        inline constexpr double FiaRule1HardBrakeAccelMps2       = -2.5;
        // [Physical] m/s^2: braking deceleration threshold for active defensive plays before turn-in.
        inline constexpr double FiaRule1DefendBrakeAccelMps2     = -1.2;
        // [Physical] m: rear challenger proximity window for FIA Rule 1.
        inline constexpr double FiaRule1RearRivalMaxGapM         = 22.0;
        // [Physical] m: lateral tolerance within which holding an established line is strictly straight.
        inline constexpr double FiaRule1StraightHoldTolM         = 0.05;
        // [Physical] m/s: blend rate threshold at or below which a hold command is strictly straight (no lateral slew).
        inline constexpr double FiaRule1StraightHoldBlendRateMps = 1.e-3;
        // [Physical] m: minimum lateral shift toward a rear rival to count as a blocking move.
        inline constexpr double FiaRule1MinMoveTowardRivalM  = 0.15;
        // [Physical] m: minimum off-line deviation from planned racing line for reactive move-away guard.
        inline constexpr double FiaRule1MinOffLineOffsetM    = 0.35;
        // [Physical] m: minimum outward increase in |lat - PlannedLineLat| confirming movement away from racing line.
        inline constexpr double FiaRule1MoveAwayFromPlanTolM = 0.10;
    }

    // Exact closed-form C^2 quintic Frenet lateral polynomial:
    //   n(xi) = c0 + c1*xi + c2*xi^2 + c3*xi^3 + c4*xi^4 + c5*xi^5,  xi = clamp(ds / L_tr, 0, 1)
    // Satisfies n(0)=n0, n'(0)=n'0, n''(0)=n''0 and n(1)=nf, n'(1)=n'f, n''(1)=0 in ~25 FLOPs, 0 heap allocs.
    struct FQuinticLateralPoly
    {
        double C0 = 0.0;
        double C1 = 0.0;
        double C2 = 0.0;
        double C3 = 0.0;
        double C4 = 0.0;
        double C5 = 0.0;
        double LengthM = 40.0;
        double TargetLatM = 0.0;
        double TargetSlope = 0.0;

        static FQuinticLateralPoly Solve(
            double N0, double NPrime0, double NDoublePrime0,
            double NF, double NPrimeF, double TransitionLenM);

        double EvalPos(double DsM) const;
        double EvalSlope(double DsM) const;
        double EvalCurv(double DsM) const;
        double EvalThirdDeriv(double DsM) const;
    };

    // Single evaluated candidate trajectory inside the 9-candidate Frenet lattice (strictly POD).
    struct FLatticeCandidate
    {
        ELatticeCandidateId Id = ELatticeCandidateId::NominalRacingLine;
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        FQuinticLateralPoly Poly;

        double TargetTrackLatM = 0.0;
        double BlendRateMps = 2.0;
        double HorizonTimeS = 3.0;
        double PredictedExitSpeedMps = 50.0;
        double MinCarClearanceM = 99.0;
        double MinTtcS = 99.0;
        double WorstEdgeMarginM = 99.0;

        double CostTime = 0.0;
        double CostSmooth = 0.0;
        double CostEdge = 0.0;
        double CostCar = 0.0;
        double CostIntent = 0.0;
        double CostHysteresis = 0.0;
        double TotalCost = 1.e9;

        int32 PassSign = 0;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        double DefendShiftAppliedM = 0.0;
        uint8 FiaBlockFlags = 0;
        bool bUseCenterlineLat = true;
        bool bCutbackSetupCap = false;
        bool bMasked = false;
        bool bValid = false;
    };

    // Persistent zero-heap lattice continuity memory (embedded inside FManeuverMemory / FRacecraftMemory).
    struct FLatticeMemory
    {
        ELatticeCandidateId LastWinner = ELatticeCandidateId::NominalRacingLine;
        double LastLatCurvInvM = 0.0;
        double SideBySideDurationS = 0.0;
        int32 SideBySideRivalIndex = INDEX_NONE;
        double DeadlockYieldTimerS = 0.0;
        int32 DeadlockYieldRivalIndex = INDEX_NONE;
    };

    // Input bundle for unified 9-candidate C^2 Frenet lattice evaluation (pure POD, zero heap).
    struct FLatticeEvalInput
    {
        FCarKinematicInput Ego;
        const FCarKinematicInput* AllCars = nullptr;
        int32 NumCars = 0;
        double TrackLengthM = 0.0;
        double SafeHalfWidthM = 4.15;
        double RawHalfWidthM = 7.2;
        double PlannedLineLatM = 0.0;
        double UpcomingSignedCurvInvM = 0.0;
        double NearCurvAbs = 0.0;
        double MidCurvAbs = 0.0;
        double GridLateralOffsetM = 0.0;
        double RaceElapsedS = 0.0;
        double TotalProgressM = 0.0;
        int32 LapCount = 0;
        double Dt = 1.0 / 60.0;
        bool bHasTrackSamples = false;

        double FollowingGapTimeS = 0.55;
        double MinFollowGapM = 7.5;
        double OvertakeCommitThresholdMps = 0.90;
        double InsideDiveBias = 0.0;
        double DefenseAssertiveness = 0.55;
        double SideBySideClearanceM = 1.05;

        FDriverDNA DriverDNA;
        const FSpatialField* SpatialField = nullptr;
        const FTacticalHorizonPlan* Horizon = nullptr;
        const FTrackPreviewView* TrackPreview = nullptr;

        // Tactical hysteresis state from FManeuverMemory (passed by value / POD).
        int32 PrevChosenPassSign = 0;
        int32 PrevTargetCarIndex = INDEX_NONE;
        double PrevHoldTimerS = 0.0;
        double PrevDefendHoldTimerS = 0.0;
        double PrevDefendShiftM = 0.0;
        double PrevLastDesiredOffsetM = 0.0;
        int32 DefendMovesUsedThisStraight = 0;
        EManeuverType PrevActiveManeuver = EManeuverType::Clear;
        double PrevDummyFeintTimerS = 0.0;
        int32 PrevDummyFeintSign = 0;
        int32 PrevDummyFeintTargetCar = INDEX_NONE;
        int32 DummyFeintsUsedThisStraight = 0;
        double PrevSwitchbackArmedTimerS = 0.0;
        int32 PrevSwitchbackTargetCar = INDEX_NONE;
        double PrevExitProtectTimerS = 0.0;
    };

    // Output of unified 9-candidate C^2 Frenet lattice evaluation (pure POD, zero heap).
    struct FLatticeEvalOutput
    {
        int32 WinnerIndex = 0;
        ELatticeCandidateId WinnerId = ELatticeCandidateId::NominalRacingLine;
        EManeuverType Maneuver = EManeuverType::Clear;
        ELaneSlot LaneSlot = ELaneSlot::None;
        double TargetTrackLatM = 0.0;
        double NextTickLatM = 0.0;
        double NextTickSlope = 0.0;
        double NextTickCurvInvM = 0.0;
        double BlendRateMps = 2.0;
        double UtilityScore = 0.0;
        double DefendShiftAppliedM = 0.0;
        int32 PassSign = 0;
        int32 PrimaryOpponentIndex = INDEX_NONE;
        uint8 FiaMaskFlags = 0;
        bool bUseCenterlineLat = false;
        bool bSideBySide = false;
        bool bTriggered3WideLift = false;
        bool bCutbackSetupCap = false;
        bool bInLaunchZipper = false;
        bool bActive = false;
        bool bThreatenedDefenseApproach = false;
        bool bDeadlockResolved = false;
        bool bAttackLeadingDuel = false;

        TStaticArray<FLatticeCandidate, MaxLatticeCandidates> Candidates;
    };

    // =========================================================================
    // HARD CONTROL BARRIER FUNCTION (CBF) & FIA SAFETY FILTER (POD, ZERO HEAP)
    // =========================================================================

    // Input for planning-layer pairwise rival + track-boundary CBF filter.
    struct FCbfPlanFilterInput
    {
        FCarKinematicInput Ego;
        const FSpatialField* SpatialField = nullptr;
        double TrackHalfWidthM = 7.2;
        double SafeHalfWidthM = 4.15;
        double PlannedLineLatM = 0.0;
        double UpcomingAbsCurvInvM = 0.0;
        double MaxLatAccelMps2 = 16.0;
        double MaxBrakeDecelMps2 = 15.0;
        double Dt = 1.0 / 60.0;
        bool bPreserveExactPlannedLine = false;
        bool bIsSideBySide = false;
        bool bCommittedParallelPass = false;
    };

    // Output of planning-layer CBF safety projection.
    struct FCbfPlanFilterOutput
    {
        double SafeTrackLatM = 0.0;
        double CbfMaxAccelMps2 = 100.0;       // Upper bound on longitudinal acceleration (100 = unconstrained)
        double CbfSpeedCapMps = 0.0;          // 0 = unconstrained
        double TrackBarrierH = 1.0;           // h_track(n, n_dot) >= 0 when strictly inside FIA corridor
        double MinCarBarrierH = 1.0;          // min_j h_ij >= 0 when outside rival stopping-distance ellipsoid
        bool bTrackBarrierActive = false;
        bool bCarBarrierActive = false;
        bool bLongitudinalCbfActive = false;
        int32 BlockingCarIndex = INDEX_NONE;
    };

    // Input for execution-layer steering & pedal CBF filter inside FRacingDriver::Drive().
    struct FCbfDriveFilterInput
    {
        double CurCenterLatM = 0.0;           // Car CG lateral coordinate from track centerline (m, + = right)
        double LatVelMps = 0.0;               // Car lateral velocity perpendicular to centerline (m/s, + = right)
        double SpeedMps = 0.0;                // Car forward speed (m/s)
        double TrackHalfWidthM = 7.2;         // Local paved asphalt half-width (m)
        double CarHalfWidthM = 1.0;           // Car half-width (m)
        double LocalSignedCurvInvM = 0.0;     // Signed road curvature (+ right, - left)
        double PeakLatAccelMps2 = 16.0;       // Live friction-circle peak lateral acceleration (m/s^2)
        double PeakBrakeAccelMps2 = 16.0;     // Live peak longitudinal braking deceleration (m/s^2)
        double CurrentLatAccelMps2 = 0.0;     // Measured/filtered lateral acceleration magnitude (m/s^2)
        double InwardEdgeMarginM = 0.05;      // FIA corridor inward margin (m)
        bool bRacecraftOffLine = false;       // True when running an off-line / 2-wide racecraft trajectory
        bool bMistakeWideActive = false;      // True when pressure-gated wide apex drift is active
    };

    // Output of execution-layer CBF filter (minimal corrective intervention; strictly 0 in clean interior).
    struct FCbfDriveFilterOutput
    {
        double TrackBarrierH = 1.0;           // h_track(n, n_dot) >= 0 inside safe invariant set
        double InwardAimPullM = 0.0;          // Signed lateral aim-point correction (m) toward track interior
        double SteerFeedforwardFade = 0.0;    // [0..1] fade out open-loop curvature FF when arresting edge drift
        double ThrottleScale = 1.0;           // [0.10..1.0] smooth CBF throttle trim arresting outward spin/drift
        double CbfBrakeFloor = 0.0;           // [0.0..0.55] minimal friction-circle-safe CBF braking on severe edge breach
        double FrictionCircleBrakeCap = 1.0;  // [0..1] friction-circle longitudinal/lateral CBF budget
        bool bEdgeCbfTriggered = false;
        bool bKerbLipCbfTriggered = false;
    };

    // Unified 9-Candidate C^2 Quintic Frenet Lateral Lattice Planner (Layer 3B).
    class FTourAIFrenetLattice
    {
    public:
        // Evaluate all 9 C^2 quintic Frenet candidates over the 3.0 s predictive horizon,
        // apply FIA pre-selection masking, score with the single dimensionless physical cost J(T),
        // and return the optimal feasible trajectory (strictly 0 heap allocations, deterministic).
        static FLatticeEvalOutput EvaluateLattice(
            const FLatticeEvalInput& Input,
            FLatticeMemory& InOutLatticeMem);
    };

    // Non-Bypassable Hard Control Barrier Function & FIA Track-Limits Safety Filter (Layer 3C).
    class FTourAISafetyCBF
    {
    public:
        // Evaluate Track-Boundary CBF scalar h_track(n, n_dot):
        //   h_track = (HalfWidth - CarHalfWidth - Margin) - |n| - max(0, sgn(n)*n_dot)^2 / (2 * a_y_avail)
        static double ComputeTrackBoundaryBarrier(
            double CenterLatM,
            double LatVelMps,
            double TrackHalfWidthM,
            double CarHalfWidthM,
            double MarginM,
            double AvailLatAccelMps2);

        // Evaluate Pairwise Car-to-Car Elliptical Stopping-Distance CBF scalar h_ij:
        //   h_ij = (ds / L_eff)^2 + (dn / W_eff)^2 - 1
        static double ComputePairwiseCarBarrier(
            double DsM,
            double DnM,
            double ClosingSpeedMps,
            double CombHalfLenM,
            double CombHalfWidthM,
            double DoorMarginM,
            double MaxBrakeDecelMps2);

        // Planning-layer non-bypassable CBF projection on target lateral coordinate & longitudinal ceiling.
        static FCbfPlanFilterOutput FilterPlan(
            const FCbfPlanFilterInput& Input,
            double ProposedTrackLatM,
            double ProposedAccelMps2,
            double ProposedSpeedCapMps);

        // Execution-layer non-bypassable Track-Boundary + Kerb-Lip + Friction-Circle CBF filter.
        static FCbfDriveFilterOutput FilterDriveExecution(const FCbfDriveFilterInput& Input);
    };
}
