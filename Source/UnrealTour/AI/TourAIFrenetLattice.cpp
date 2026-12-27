#include "TourAIFrenetLattice.h"

namespace TourAI
{
namespace FrenetDetail
{
    inline const FCarKinematicInput* FindKinCar(const FCarKinematicInput* AllCars, int32 NumCars, int32 CarIndex)
    {
        if (!AllCars) return nullptr;
        for (int32 I = 0; I < NumCars; ++I)
        {
            if (AllCars[I].CarIndex == CarIndex)
                return &AllCars[I];
        }
        return nullptr;
    }

    inline ELaneSlot ClassifySlot(double TrackLatM, double RivalLatM, int32 InsideSign, bool bHasLeft, bool bHasRight)
    {
        if (bHasLeft && bHasRight)
            return ELaneSlot::Middle;
        if (InsideSign == 0)
            return (TrackLatM <= RivalLatM) ? ELaneSlot::Inside : ELaneSlot::Outside;
        const bool bOnInsideOfRival = ((TrackLatM - RivalLatM) * InsideSign) > 0.0;
        return bOnInsideOfRival ? ELaneSlot::Inside : ELaneSlot::Outside;
    }

    struct FHorizonRoadNode
    {
        double TimeS = 0.0;
        double DsM = 0.0;
        double StationM = 0.0;
        double RefSpeedMps = 50.0;
        double SignedCurvInvM = 0.0;
        double PlanLatM = 0.0;
        double HalfWidthM = 7.2;
        double PlanAccelMps2 = 0.0;
        int32 PredStepIdx = 0;
    };
}

// =============================================================================
// FQuinticLateralPoly — Exact Closed-Form C^2 Quintic Frenet Polynomial
// =============================================================================

FQuinticLateralPoly FQuinticLateralPoly::Solve(
    double N0, double NPrime0, double NDoublePrime0,
    double NF, double NPrimeF, double TransitionLenM)
{
    FQuinticLateralPoly P;
    const double L = FMath::Max(5.0, TransitionLenM);
    P.LengthM = L;
    P.TargetLatM = NF;
    P.TargetSlope = NPrimeF;

    const double C0 = N0;
    const double C1 = NPrime0 * L;
    const double C2 = 0.5 * NDoublePrime0 * L * L;

    const double D0 = NF - (C0 + C1 + C2);
    const double D1 = NPrimeF * L - (C1 + 2.0 * C2);
    const double D2 = -2.0 * C2; // Target end curvature n''(1) = 0 for clean C^2 settle.

    P.C0 = C0;
    P.C1 = C1;
    P.C2 = C2;
    P.C3 = 10.0 * D0 - 4.0 * D1 + 0.5 * D2;
    P.C4 = -15.0 * D0 + 7.0 * D1 - D2;
    P.C5 = 6.0 * D0 - 3.0 * D1 + 0.5 * D2;
    return P;
}

double FQuinticLateralPoly::EvalPos(double DsM) const
{
    if (DsM <= 0.0) return C0;
    if (DsM >= LengthM) return TargetLatM + TargetSlope * (DsM - LengthM);
    const double X = DsM / LengthM;
    return C0 + X * (C1 + X * (C2 + X * (C3 + X * (C4 + X * C5))));
}

double FQuinticLateralPoly::EvalSlope(double DsM) const
{
    if (DsM <= 0.0) return C1 / LengthM;
    if (DsM >= LengthM) return TargetSlope;
    const double X = DsM / LengthM;
    const double D = C1 + X * (2.0 * C2 + X * (3.0 * C3 + X * (4.0 * C4 + X * 5.0 * C5)));
    return D / LengthM;
}

double FQuinticLateralPoly::EvalCurv(double DsM) const
{
    if (DsM <= 0.0) return (2.0 * C2) / (LengthM * LengthM);
    if (DsM >= LengthM) return 0.0;
    const double X = DsM / LengthM;
    const double D2 = 2.0 * C2 + X * (6.0 * C3 + X * (12.0 * C4 + X * 20.0 * C5));
    return D2 / (LengthM * LengthM);
}

double FQuinticLateralPoly::EvalThirdDeriv(double DsM) const
{
    if (DsM < 0.0 || DsM >= LengthM) return 0.0;
    const double X = DsM / LengthM;
    const double D3 = 6.0 * C3 + X * (24.0 * C4 + X * 60.0 * C5);
    return D3 / (LengthM * LengthM * LengthM);
}

// =============================================================================
// FTourAISafetyCBF — Non-Bypassable Hard Control Barrier Function & FIA Filter
// =============================================================================

double FTourAISafetyCBF::ComputeTrackBoundaryBarrier(
    double CenterLatM,
    double LatVelMps,
    double TrackHalfWidthM,
    double CarHalfWidthM,
    double MarginM,
    double AvailLatAccelMps2)
{
    const double SafeLimitM = FMath::Max(0.5, TrackHalfWidthM - CarHalfWidthM - MarginM);
    const double OutwardSign = (CenterLatM >= 0.0) ? +1.0 : -1.0;
    const double OutwardVelMps = FMath::Max(0.0, OutwardSign * LatVelMps);
    const double SafeAyMps2 = FMath::Max(4.0, AvailLatAccelMps2);
    const double StoppingLatM = (OutwardVelMps * OutwardVelMps) / (2.0 * SafeAyMps2);
    return SafeLimitM - FMath::Abs(CenterLatM) - StoppingLatM;
}

double FTourAISafetyCBF::ComputePairwiseCarBarrier(
    double DsM,
    double DnM,
    double ClosingSpeedMps,
    double CombHalfLenM,
    double CombHalfWidthM,
    double DoorMarginM,
    double MaxBrakeDecelMps2)
{
    const double PosClose = FMath::Max(0.0, ClosingSpeedMps);
    const double SafeDecel = FMath::Max(4.0, MaxBrakeDecelMps2);
    // Reaction + stopping-distance longitudinal semi-axis; lateral door semi-axis.
    const double StopDistM = 0.14 * PosClose + (PosClose * PosClose) / (2.0 * SafeDecel);
    const double LEff = FMath::Max(2.0, CombHalfLenM + 1.25 + StopDistM);
    const double WEff = FMath::Max(1.5, CombHalfWidthM + DoorMarginM);
    const double NormS = DsM / LEff;
    const double NormN = DnM / WEff;
    return (NormS * NormS + NormN * NormN) - 1.0;
}

FCbfPlanFilterOutput FTourAISafetyCBF::FilterPlan(
    const FCbfPlanFilterInput& Input,
    double ProposedTrackLatM,
    double ProposedAccelMps2,
    double ProposedSpeedCapMps)
{
    using namespace FrenetLatticeCal;

    FCbfPlanFilterOutput Out;
    Out.SafeTrackLatM = ProposedTrackLatM;
    Out.CbfMaxAccelMps2 = ProposedAccelMps2;
    Out.CbfSpeedCapMps = ProposedSpeedCapMps;

    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeHalfW = Input.SafeHalfWidthM;

    // 1. Track-Boundary CBF (strictly invariant on exact free-air TUMFTM line unless outward drift threatens white line).
    const double MarginForCbf = Input.bPreserveExactPlannedLine
        ? FreeAirWhiteLineMarginM
        : FMath::Max(0.15, Input.TrackHalfWidthM - Ego.HalfWidthM - SafeHalfW);
    Out.TrackBarrierH = ComputeTrackBoundaryBarrier(
        Ego.LateralM, Ego.LateralVelMps,
        Input.TrackHalfWidthM, Ego.HalfWidthM,
        MarginForCbf, Input.MaxLatAccelMps2);

    if (!Input.bPreserveExactPlannedLine)
    {
        const double BoundM = SafeHalfW;
        if (Out.SafeTrackLatM > BoundM || Out.SafeTrackLatM < -BoundM)
        {
            Out.SafeTrackLatM = FMath::Clamp(Out.SafeTrackLatM, -BoundM, BoundM);
            Out.bTrackBarrierActive = true;
        }
        // If current outward velocity threatens the barrier (h_track < 0), project target inward strictly.
        if (Out.TrackBarrierH < 0.0)
        {
            const double InwardDir = (Ego.LateralM >= 0.0) ? -1.0 : +1.0;
            const double RequiredInwardLat = Ego.LateralM + InwardDir * FMath::Clamp(-Out.TrackBarrierH * 1.4, 0.15, 1.50);
            if ((InwardDir < 0.0 && Out.SafeTrackLatM > RequiredInwardLat)
                || (InwardDir > 0.0 && Out.SafeTrackLatM < RequiredInwardLat))
            {
                Out.SafeTrackLatM = FMath::Clamp(RequiredInwardLat, -BoundM, BoundM);
                Out.bTrackBarrierActive = true;
            }
        }
    }
    else if (Out.TrackBarrierH < -0.15)
    {
        // Even on nominal line, extreme lateral perturbation gets rescued inside dry asphalt.
        const double WhiteBound = FMath::Max(1.0, Input.TrackHalfWidthM - Ego.HalfWidthM - FreeAirWhiteLineMarginM);
        Out.SafeTrackLatM = FMath::Clamp(Out.SafeTrackLatM, -WhiteBound, WhiteBound);
        Out.bTrackBarrierActive = true;
    }

    // 2. Pairwise Car-to-Car Stopping-Distance Elliptical CBF over all tracked neighbors.
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            const double CombHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
            const double CombHalfW = Ego.HalfWidthM + Nb.HalfWidthM;
            const double RivalLatM = Ego.LateralM + Nb.InitialDnM;

            // Only close neighbors within 45 m can threaten the stopping-distance ellipsoid.
            if (FMath::Abs(Nb.InitialDsM) > 45.0) continue;

            const double ClosingMps = (Nb.InitialDsM > 0.0) ? (Ego.SpeedMps - Nb.SpeedMps) : 0.0;
            const double AbsDnNow = FMath::Abs(Nb.InitialDnM);
            const double AbsDnTarget = FMath::Abs(RivalLatM - Out.SafeTrackLatM);
            // Parallel-Lane Longitudinal CBF Release (Item 327 Wave 2):
            // When Ego is committed to an open parallel passing corridor (|dn| >= CombW + 0.35 m),
            // use strictly door clearance width W_eff = CombW + 0.35 m in longitudinal CBF so the
            // attacker carries 100% of its slipstream speed past the defender.
            const bool bParallelPassCorridor = Input.bCommittedParallelPass
                && !Nb.bLongitudinalOverlapNow
                && (AbsDnNow >= CombHalfW + CbfParallelPassDoorMarginM
                    || AbsDnTarget >= CombHalfW + CbfParallelPassDoorMarginM);
            const double LongDoorMarginM = bParallelPassCorridor
                ? CbfParallelPassDoorMarginM
                : FiaMandatoryDoorMarginM;
            const double HCar = ComputePairwiseCarBarrier(
                Nb.InitialDsM, Nb.InitialDnM, ClosingMps,
                CombHalfLen, CombHalfW, LongDoorMarginM, Input.MaxBrakeDecelMps2);
            Out.MinCarBarrierH = FMath::Min(Out.MinCarBarrierH, HCar);

            // A. Lateral door barrier when longitudinally overlapped (mandatory >= W_comb + 0.65 m).
            if (Nb.bLongitudinalOverlapNow)
            {
                const double MinLatSpace = CombHalfW + FiaMandatoryDoorMarginM;
                const bool bRivalOnLeft = (RivalLatM < Ego.LateralM)
                    || (FMath::IsNearlyEqual(RivalLatM, Ego.LateralM, 0.05) && Ego.CarIndex > Nb.CarIndex);
                if (bRivalOnLeft)
                {
                    const double MinAllowed = FMath::Min(SafeHalfW, RivalLatM + MinLatSpace);
                    if (Out.SafeTrackLatM < MinAllowed - 0.01)
                    {
                        Out.SafeTrackLatM = MinAllowed;
                        Out.bCarBarrierActive = true;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                }
                else
                {
                    const double MaxAllowed = FMath::Max(-SafeHalfW, RivalLatM - MinLatSpace);
                    if (Out.SafeTrackLatM > MaxAllowed + 0.01)
                    {
                        Out.SafeTrackLatM = MaxAllowed;
                        Out.bCarBarrierActive = true;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                }
            }
            // B. Longitudinal stopping-distance barrier ONLY when rival is ahead AND laterally overlapping
            //    our trajectory. Committed parallel passers (|dn| >= W_comb + 0.35 m) satisfy h_ij >= 0
            //    under W_eff = W_comb + 0.35 m and NEVER receive false longitudinal braking!
            else if (Nb.InitialDsM > CombHalfLen + 0.10 && HCar < 0.0)
            {
                const double LatCheckNowM = bParallelPassCorridor
                    ? (CombHalfW + CbfParallelPassDoorMarginM)
                    : (CombHalfW + 0.45);
                const double LatCheckTargetM = bParallelPassCorridor
                    ? (CombHalfW + CbfParallelPassDoorMarginM)
                    : (CombHalfW + 0.55);
                if (AbsDnNow < LatCheckNowM && AbsDnTarget < LatCheckTargetM)
                {
                    // Compute exact minimal CBF braking acceleration enforcing h_dot + gamma * h >= 0.
                    const double SafeGap = FMath::Max(0.05, Nb.InitialBumperGapArcM - 1.35);
                    const double ReqDecel = (ClosingMps > 0.0)
                        ? FMath::Clamp((ClosingMps * ClosingMps) / (2.0 * SafeGap) + CbfCarGammaPerS * (-HCar) * 2.5,
                            0.0, Input.MaxBrakeDecelMps2)
                        : FMath::Clamp(CbfCarGammaPerS * (-HCar) * 2.0, 0.0, 6.0);
                    const double RivalAcc = FMath::Clamp(Nb.FilteredAccelMps2, -16.0, 4.0);
                    const double CbfAccelLimit = FMath::Min(RivalAcc, 0.0) - ReqDecel;
                    const double CbfVLimit = FMath::Sqrt(FMath::Max(0.0,
                        Nb.SpeedMps * Nb.SpeedMps + 2.0 * FMath::Max(4.0, Input.MaxBrakeDecelMps2 * 0.85) * SafeGap));

                    if (CbfAccelLimit < Out.CbfMaxAccelMps2)
                    {
                        Out.CbfMaxAccelMps2 = CbfAccelLimit;
                        Out.bCarBarrierActive = true;
                        Out.bLongitudinalCbfActive = true;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                    if (Out.CbfSpeedCapMps <= 0.0 || CbfVLimit < Out.CbfSpeedCapMps)
                    {
                        Out.CbfSpeedCapMps = CbfVLimit;
                    }
                }
            }
        }
    }

    return Out;
}

FCbfDriveFilterOutput FTourAISafetyCBF::FilterDriveExecution(const FCbfDriveFilterInput& Input)
{
    using namespace FrenetLatticeCal;

    FCbfDriveFilterOutput Out;
    const double PeakAy = FMath::Max(4.0, Input.PeakLatAccelMps2);
    const double RLat = FMath::Clamp(FMath::Abs(Input.CurrentLatAccelMps2) / PeakAy, 0.0, 1.0);
    Out.FrictionCircleBrakeCap = FMath::Sqrt(FMath::Max(0.0, 1.0 - RLat * RLat));

    // Available inward lateral recovery authority (reduced slightly when tires are already saturated).
    const double AvailLatRecoveryMps2 = FMath::Max(5.0, PeakAy * FMath::Lerp(0.85, 0.55, RLat));
    const double EdgeSign = (Input.CurCenterLatM >= 0.0) ? +1.0 : -1.0;

    // 1. Primary FIA White-Line Control Barrier Function h_track(n, n_dot):
    //    When clean inside the track with no outward velocity, h_track > 0 -> STRICTLY ZERO intervention!
    //    When outward drift (rear tire spin, off-camber exit, pressure mistake, or racecraft squeeze)
    //    approaches the white line, stopping-distance term n_dot^2/(2*a_y) activates BEFORE crossing!
    const double EffMarginM = Input.bMistakeWideActive
        ? FMath::Max(Input.InwardEdgeMarginM, 0.14)
        : Input.InwardEdgeMarginM;
    const double HTrack = ComputeTrackBoundaryBarrier(
        Input.CurCenterLatM, Input.LatVelMps,
        Input.TrackHalfWidthM, Input.CarHalfWidthM,
        EffMarginM, AvailLatRecoveryMps2);
    Out.TrackBarrierH = HTrack;

    // 2. Inner-Apex Stepped Kerb-Lip CBF (eliminates 1-frame inside-wheel kerb unloading at tight hairpins
    //    like Silverstone Vale without touching straight or medium-corner pace!).
    //    Activates ONLY on the inside of tight corners (|K| > 0.011) when inward position + velocity
    //    approaches within KerbLipCbfMarginM (16 cm) of the painted white line / kerb lip.
    const double AbsK = FMath::Abs(Input.LocalSignedCurvInvM);
    const bool bOnInsideOfTightApex = (AbsK > 0.011) && ((Input.CurCenterLatM * Input.LocalSignedCurvInvM) > 0.0);
    double HKerb = 1.0;
    if (bOnInsideOfTightApex)
    {
        HKerb = ComputeTrackBoundaryBarrier(
            Input.CurCenterLatM, Input.LatVelMps,
            Input.TrackHalfWidthM, Input.CarHalfWidthM,
            KerbLipCbfMarginM, AvailLatRecoveryMps2);
    }

    // Apply minimal inward aim correction from whichever barrier is violated.
    const double OutwardVelMps = FMath::Max(0.0, EdgeSign * Input.LatVelMps);
    if (HTrack < 0.0)
    {
        const double ViolationM = -HTrack;
        // Exact CBF inward pullback combining barrier violation and outward velocity-arrest gain
        // (enforces h_dot + gamma*h >= 0 to stop extreme outward spins strictly inside the white line!).
        Out.InwardAimPullM = -EdgeSign * FMath::Clamp(ViolationM * 2.60 + OutwardVelMps * 0.45, 0.0, 2.85);
        Out.SteerFeedforwardFade = FMath::Clamp((ViolationM + OutwardVelMps * 0.12) / 0.45, 0.0, 1.0);
        Out.bEdgeCbfTriggered = true;

        // Smooth proportional throttle trim + friction-circle-safe CBF braking ONLY when genuinely
        // drifting outward past the white-line barrier (eliminates Suzuka T6 192 C rear-spin exit washout;
        // strictly neutral 1.0 / 0.0 on clean solo laps and parallel straight overtakes inside asphalt!).
        const double SafeEdgeDistM = FMath::Max(0.5, Input.TrackHalfWidthM - Input.CarHalfWidthM);
        const double PastAsphaltM = FMath::Abs(Input.CurCenterLatM) - SafeEdgeDistM;
        if (PastAsphaltM > 0.0 || (ViolationM > 0.12 && OutwardVelMps > 0.65))
        {
            const double Threat = FMath::Max(PastAsphaltM, (ViolationM - 0.12) * 0.65);
            Out.ThrottleScale = FMath::Clamp(1.0 - 1.25 * Threat, 0.08, 1.0);
        }
        if (PastAsphaltM > 0.05 || (ViolationM > 0.18 && OutwardVelMps > 0.55))
        {
            const double BrakeSeverity = FMath::Max(PastAsphaltM - 0.02, (ViolationM - 0.16) * 0.85);
            Out.CbfBrakeFloor = FMath::Clamp(BrakeSeverity * 0.82, 0.0, 0.65) * FMath::Max(0.35, Out.FrictionCircleBrakeCap);
        }
    }
    else if (HKerb < 0.0)
    {
        // Gentle minimal outward pullback off the stepped inner apex kerb lip (typically 6..24 cm).
        const double KerbViolationM = -HKerb;
        Out.InwardAimPullM = -EdgeSign * FMath::Clamp(KerbViolationM * 1.85 + OutwardVelMps * 0.30, 0.0, 0.52);
        Out.SteerFeedforwardFade = FMath::Clamp(KerbViolationM / 0.45, 0.0, 0.45);
        Out.bKerbLipCbfTriggered = true;
    }

    return Out;
}

// =============================================================================
// FTourAIFrenetLattice — Unified 9-Candidate C^2 Quintic Frenet Lattice Planner
// =============================================================================

FLatticeEvalOutput FTourAIFrenetLattice::EvaluateLattice(
    const FLatticeEvalInput& Input,
    FLatticeMemory& LatticeMem)
{
    using namespace FrenetLatticeCal;

    FLatticeEvalOutput Out;
    Out.TargetTrackLatM = Input.PlannedLineLatM;
    Out.NextTickLatM = Input.PlannedLineLatM;
    Out.BlendRateMps = 1.8;

    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    const double SafeHalfW = Input.SafeHalfWidthM;
    const double TrackLenM = Input.TrackLengthM;
    const double SafeSpeedMps = FMath::Max(5.0, Ego.SpeedMps);
    const double AbsUpcomingK = FMath::Abs(Input.UpcomingSignedCurvInvM);

    // Tick deadlock yield cooldown timer.
    LatticeMem.DeadlockYieldTimerS = FMath::Max(0.0, LatticeMem.DeadlockYieldTimerS - SafeDt);

    // Initialize all 9 candidate slots cleanly (strictly zero-heap stack POD).
    for (int32 I = 0; I < MaxLatticeCandidates; ++I)
    {
        Out.Candidates[I] = {};
        Out.Candidates[I].Id = ELatticeCandidateId(I);
    }

    if (!Input.SpatialField || !Input.Horizon)
    {
        Out.Candidates[0].bValid = true;
        Out.Candidates[0].TargetTrackLatM = Input.PlannedLineLatM;
        Out.Candidates[0].TotalCost = 0.0;
        Out.WinnerIndex = 0;
        Out.WinnerId = ELatticeCandidateId::NominalRacingLine;
        return Out;
    }

    const FSpatialField& Field = *Input.SpatialField;
    const FTacticalHorizonPlan& Horizon = *Input.Horizon;
    const FHorizonCornerRef* C0 = (Horizon.NumCorners > 0 && Horizon.Corners[0].bValid)
        ? &Horizon.Corners[0] : nullptr;

    // -------------------------------------------------------------------------
    // 1. Standing-Start Launch Hold & Lap 1 Two-Lane Zipper Geometry
    // -------------------------------------------------------------------------
    constexpr double LaunchHoldEndM = 45.0;
    constexpr double LaunchBlendEndM = 130.0;
    constexpr double LaunchMaxTimeS = 4.6;
    const bool bNearStartGrid = (Input.TotalProgressM < 260.0)
        && ((Ego.StationM > TrackLenM * 0.85) || (Ego.StationM < 155.0));
    const double LaunchMetricM = bNearStartGrid
        ? ((Ego.StationM > TrackLenM * 0.5) ? (Ego.StationM - TrackLenM) : Ego.StationM)
        : Input.TotalProgressM;
    const bool bInLaunchCorridor = (Input.LapCount == 0)
        && (Input.RaceElapsedS >= 0.0) && (Input.TotalProgressM < 260.0)
        && (Input.RaceElapsedS < LaunchMaxTimeS || LaunchMetricM < LaunchBlendEndM)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25);
    const bool bLap1ZipperFunnel = (Input.LapCount == 0)
        && (Input.TotalProgressM < 560.0)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25)
        && ((Ego.StationM < 560.0) || (Ego.StationM > TrackLenM * 0.85));

    // Free-air exact fast path: preserves 0.000 s/lap clean solo pace & deterministic zero-offset invariance!
    if (!bInLaunchCorridor && Field.NumNeighbors == 0
        && Input.PrevHoldTimerS <= 0.0 && Input.PrevDefendHoldTimerS <= 0.0)
    {
        FLatticeCandidate& C0Cand = Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
        C0Cand.Maneuver = EManeuverType::Clear;
        C0Cand.LaneSlot = ELaneSlot::None;
        C0Cand.TargetTrackLatM = Input.PlannedLineLatM;
        C0Cand.BlendRateMps = 1.8;
        C0Cand.bUseCenterlineLat = false;
        C0Cand.bValid = true;
        C0Cand.TotalCost = 0.0;
        C0Cand.Poly = FQuinticLateralPoly::Solve(Ego.LateralM, 0.0, 0.0, Input.PlannedLineLatM, 0.0, 40.0);

        LatticeMem.LastWinner = ELatticeCandidateId::NominalRacingLine;
        LatticeMem.LastLatCurvInvM = 0.0;
        LatticeMem.SideBySideDurationS = 0.0;
        LatticeMem.SideBySideRivalIndex = INDEX_NONE;

        Out.WinnerIndex = 0;
        Out.WinnerId = ELatticeCandidateId::NominalRacingLine;
        Out.Maneuver = EManeuverType::Clear;
        Out.TargetTrackLatM = Input.PlannedLineLatM;
        Out.NextTickLatM = Input.PlannedLineLatM;
        Out.BlendRateMps = 1.8;
        Out.bUseCenterlineLat = false;
        Out.bActive = false;
        return Out;
    }

    // Resolve operational neighbor pointers.
    const FNeighborPrediction* SidePred = (Field.ClosestSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestSideIdx] : nullptr;
    const FNeighborPrediction* LeftSidePred = (Field.ClosestLeftSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestLeftSideIdx] : nullptr;
    const FNeighborPrediction* RightSidePred = (Field.ClosestRightSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestRightSideIdx] : nullptr;
    const FNeighborPrediction* AheadPred = (Field.ClosestAheadIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestAheadIdx] : nullptr;
    const FNeighborPrediction* BehindPred = (Field.ClosestBehindIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestBehindIdx] : nullptr;

    const FCarKinematicInput* ClosestSide = SidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, SidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestLeftSide = LeftSidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, LeftSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestRightSide = RightSidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, RightSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestAhead = AheadPred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, AheadPred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestBehind = BehindPred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, BehindPred->CarIndex) : nullptr;

    const double BestAheadGapM = AheadPred ? AheadPred->InitialBumperGapM : 1.e9;
    const double BestAheadDs = AheadPred ? AheadPred->InitialDsM : 1.e9;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : 1.e9;
    const double ComputedAeroDraft = Field.Wake.DraftFactor;

    // Track continuous side-by-side duration to cleanly resolve prolonged deadlocks (e.g. 24.8 s Spa stalls!).
    if (ClosestSide)
    {
        if (LatticeMem.SideBySideRivalIndex == ClosestSide->CarIndex)
            LatticeMem.SideBySideDurationS += SafeDt;
        else
        {
            LatticeMem.SideBySideRivalIndex = ClosestSide->CarIndex;
            LatticeMem.SideBySideDurationS = SafeDt;
        }
    }
    else
    {
        LatticeMem.SideBySideDurationS = 0.0;
        LatticeMem.SideBySideRivalIndex = INDEX_NONE;
    }

    // -------------------------------------------------------------------------
    // 2. Pre-sample 8 Horizon Road Nodes ONCE per tick (O(8) binary searches, 0 heap)
    // -------------------------------------------------------------------------
    TStaticArray<FrenetDetail::FHorizonRoadNode, LatticeHorizonNodes> RoadNodes;
    const double EstAccel = FMath::Clamp(Ego.bHasFilteredAccel ? Ego.FilteredAccelMps2 : Ego.AccelMps2, -14.0, 5.0);
    for (int32 K = 0; K < LatticeHorizonNodes; ++K)
    {
        FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
        RN.TimeS = HorizonTimesS[K];
        const double VPred = FMath::Clamp(Ego.SpeedMps + EstAccel * FMath::Min(RN.TimeS, 1.0) * 0.45, 8.0, 90.0);
        RN.DsM = FMath::Max(1.0, 0.5 * (Ego.SpeedMps + VPred) * RN.TimeS);
        RN.StationM = WrapStationPositiveM(Ego.StationM + RN.DsM, TrackLenM);
        RN.PredStepIdx = FMath::Clamp(FMath::RoundToInt(RN.TimeS / PredStepDtS) - 1, 0, PredHorizonSteps - 1);
        if (Input.TrackPreview && Input.TrackPreview->HasSamples())
        {
            FTourAISpatialField::SampleTrackPreview(
                *Input.TrackPreview, RN.StationM,
                RN.RefSpeedMps, RN.SignedCurvInvM, RN.PlanLatM, RN.HalfWidthM, RN.PlanAccelMps2);
        }
        else
        {
            RN.RefSpeedMps = FMath::Max(15.0, Ego.SpeedMps);
            RN.SignedCurvInvM = Input.UpcomingSignedCurvInvM;
            RN.PlanLatM = Input.PlannedLineLatM;
            RN.HalfWidthM = Input.RawHalfWidthM;
            RN.PlanAccelMps2 = 0.0;
        }
    }

    // Current C^2 Frenet state (n0, n'0, n''0).
    const double N0 = Ego.LateralM;
    const double NPrime0 = FMath::Clamp(Ego.LateralVelMps / FMath::Max(10.0, Ego.SpeedMps), -0.22, 0.22);
    const double NDoublePrime0 = FMath::Clamp(LatticeMem.LastLatCurvInvM, -0.020, 0.020);
    const double BaseTransLenM = FMath::Clamp(SafeSpeedMps * 1.20, 24.0, 88.0);
    const double PassTransLenM = FMath::Clamp(SafeSpeedMps * 0.90, 20.0, 68.0);

    // Determine upcoming corner inside sign (+1 right, -1 left).
    int32 InsideSign = (Horizon.InsideSign != 0)
        ? Horizon.InsideSign
        : ((AbsUpcomingK > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0);
    if (InsideSign == 0 && Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        for (double LookM : { 120.0, 200.0, 280.0, 360.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Ego.StationM + LookM, RV, RK, RLat, RHw, RAcc);
            if (FMath::Abs(RK) > 0.0022)
            {
                InsideSign = (RK > 0.0) ? +1 : -1;
                break;
            }
        }
    }
    const int32 OutsideSign = (InsideSign != 0) ? -InsideSign : -1;

    // -------------------------------------------------------------------------
    // 3. Populate All 9 Canonical Frenet Lattice Candidates (C0..C8)
    // -------------------------------------------------------------------------
    const bool bLap1HairpinSurvival = (Horizon.RacePhase == ERacePhase::Lap1Survival)
        && (Horizon.bTightHairpinAhead || bLap1ZipperFunnel);

    // --- C8: HoldCurrentCorridor (FIA hard-braking / fallback anchor — ONLY active when needed,
    //     never competing against C0 NominalRacingLine during normal cornering/drafting!) ---
    {
        FLatticeCandidate& C8 = Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)];
        C8.Maneuver = EManeuverType::Clear;
        C8.LaneSlot = ELaneSlot::None;
        C8.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
        C8.BlendRateMps = 0.6;
        C8.bUseCenterlineLat = true;
        C8.bValid = false; // Enabled strictly as fallback if C0 is FIA-masked or no other candidate survives
        C8.CostIntent = 0.60;
        C8.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C8.TargetTrackLatM, 0.0, BaseTransLenM);
    }

    // --- C0: NominalRacingLine (DNA V/Base/U optimal line, tow-tuck, or safe rejoin) ---
    {
        FLatticeCandidate& C0Cand = Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
        double TargetLat = Input.PlannedLineLatM;
        EManeuverType Man = EManeuverType::Clear;
        double Blend = 1.8;
        bool bUseCL = false;
        int32 OppIdx = INDEX_NONE;

        const bool bJustPassedBehind = ClosestBehind
            && (BestBehindGapM < 4.0)
            && (Input.PrevHoldTimerS > 0.0)
            && (Input.PrevChosenPassSign != 0)
            && (Input.PrevTargetCarIndex == ClosestBehind->CarIndex);
        if (bJustPassedBehind)
        {
            const double RejoinClearM = Ego.HalfWidthM + ClosestBehind->HalfWidthM + Input.SideBySideClearanceM;
            const double DnBehind = FMath::Abs(ClosestBehind->LateralM - Ego.LateralM);
            if (FMath::Abs(Input.PrevLastDesiredOffsetM) > 0.35 && DnBehind < RejoinClearM + 0.8)
            {
                Man = EManeuverType::SafeRejoin;
                TargetLat = FMath::Clamp(Input.PlannedLineLatM + Input.PrevLastDesiredOffsetM, -SafeHalfW, SafeHalfW);
                Blend = 1.2;
                OppIdx = ClosestBehind->CarIndex;
            }
        }
        else if (ClosestAhead && AheadPred && Horizon.bStayInTowBeforePullOut
            && AheadPred->FilteredAccelMps2 > -1.2 && Input.NearCurvAbs < 0.0025 && !bInLaunchCorridor)
        {
            // Tuck cleanly behind lead car's wake core to maximize +4-8 km/h tow before D_pullout.
            Man = EManeuverType::Drafting;
            TargetLat = FMath::Clamp(ClosestAhead->LateralM, -SafeHalfW, SafeHalfW);
            Blend = 1.8;
            OppIdx = ClosestAhead->CarIndex;
        }
        else if (ClosestAhead && AheadPred && BestAheadGapM < 45.0)
        {
            Man = EManeuverType::Drafting;
            OppIdx = ClosestAhead->CarIndex;
        }

        C0Cand.Maneuver = Man;
        C0Cand.LaneSlot = ELaneSlot::None;
        C0Cand.TargetTrackLatM = TargetLat;
        C0Cand.BlendRateMps = Blend;
        C0Cand.PrimaryOpponentIndex = OppIdx;
        C0Cand.bUseCenterlineLat = bUseCL;
        C0Cand.bValid = true;
        C0Cand.CostIntent = 0.0; // Reference zero-bias baseline
        C0Cand.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, TargetLat, 0.0, BaseTransLenM);
    }

    // --- C3 (Left) & C4 (Right): Standing-Start Launch / Lap 1 Two-Lane Zipper OR 2-Wide / 3-Wide Parallel ---
    const bool bLaunchLateralEncroach = ClosestSide
        && (FMath::Abs(ClosestSide->LateralM - Ego.LateralM) < (Ego.HalfWidthM + ClosestSide->HalfWidthM + 0.75));
    const bool bActiveLaunchZipper = bInLaunchCorridor && !bLaunchLateralEncroach;

    if (bActiveLaunchZipper)
    {
        const double BlendAlpha = FMath::SmoothStep(LaunchHoldEndM, LaunchBlendEndM, LaunchMetricM);
        double DesiredLat = FMath::Lerp(Input.GridLateralOffsetM, Input.PlannedLineLatM, BlendAlpha);
        bool bLaunchShiftedByNeighbor = false;

        // Protect adjacent staggered grid overlaps (Pillar 4B) with zero weave!
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            const double CombHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
            if (FMath::Abs(Nb.InitialDsM) > CombHalfLen + 2.2) continue;
            const double OtherLat = Ego.LateralM + Nb.InitialDnM;
            const double SafeLaunchSpacingM = Ego.HalfWidthM + Nb.HalfWidthM + 1.08;
            if (OtherLat < Ego.LateralM)
            {
                const double Pushed = FMath::Max(DesiredLat, OtherLat + SafeLaunchSpacingM);
                if (Pushed > DesiredLat + 1.e-4) bLaunchShiftedByNeighbor = true;
                DesiredLat = Pushed;
            }
            else if (OtherLat > Ego.LateralM)
            {
                const double Pushed = FMath::Min(DesiredLat, OtherLat - SafeLaunchSpacingM);
                if (Pushed < DesiredLat - 1.e-4) bLaunchShiftedByNeighbor = true;
                DesiredLat = Pushed;
            }
        }
        // Pause diagonal merge toward a close braking car ahead on launch straight.
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= 18.0) continue;
            const bool bLeadBrk = (Nb.FilteredAccelMps2 < -0.6);
            if (bLeadBrk && ((DesiredLat - Ego.LateralM) * Nb.InitialDnM > 0.0))
            {
                DesiredLat = Ego.LateralM;
                bLaunchShiftedByNeighbor = true;
            }
        }

        const double LaunchLatBound = bLaunchShiftedByNeighbor
            ? SafeHalfW : FMath::Max(SafeHalfW, FMath::Abs(Input.PlannedLineLatM));
        DesiredLat = FMath::Clamp(DesiredLat, -LaunchLatBound, LaunchLatBound);

        const ELatticeCandidateId ZipId = (Input.GridLateralOffsetM < 0.0)
            ? ELatticeCandidateId::LeftZipperOrTwoWide
            : ELatticeCandidateId::RightZipperOrTwoWide;
        FLatticeCandidate& CZip = Out.Candidates[int32(ZipId)];
        CZip.Maneuver = EManeuverType::Clear;
        CZip.LaneSlot = (Input.GridLateralOffsetM < 0.0) ? ELaneSlot::Inside : ELaneSlot::Outside;
        CZip.TargetTrackLatM = DesiredLat;
        CZip.BlendRateMps = 3.0;
        CZip.bUseCenterlineLat = true;
        CZip.bValid = true;
        CZip.CostIntent = -1.20; // Strong standing-start grid column discipline
        CZip.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, DesiredLat, 0.0,
            FMath::Clamp(SafeSpeedMps * 0.90, 20.0, 65.0));

        // Mask non-zipper racecraft moves during initial standing-start launch hold so grid stays crisp.
        Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)].bMasked = true;
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bMasked = true;
        Out.bInLaunchZipper = true;
    }
    else if (ClosestSide)
    {
        // Active side-by-side (2-wide / 3-wide): build explicit parallel left/right corridors (C3/C4).
        const double AbsUpcomingKSide = Input.MidCurvAbs;
        const double CornerExtraClearM = (AbsUpcomingKSide > 0.012) ? 0.48
            : ((AbsUpcomingKSide > 0.0055) ? 0.25 : 0.0);
        const double PhaseExtraClearM = FMath::Max(Horizon.SideBySideExtraClearanceM, bLap1ZipperFunnel ? 0.22 : 0.0);
        const double DoorBufferM = FMath::Max(0.82, Input.SideBySideClearanceM * 0.92) + CornerExtraClearM + PhaseExtraClearM;
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + DoorBufferM;
        const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);

        ELaneSlot AssignedSlot = FrenetDetail::ClassifySlot(
            Ego.LateralM, ClosestSide->LateralM, InsideSign,
            ClosestLeftSide != nullptr, ClosestRightSide != nullptr);

        double ParallelLat = Input.PlannedLineLatM;
        bool b3WideLift = false;
        if (ClosestLeftSide && ClosestRightSide)
        {
            AssignedSlot = ELaneSlot::Middle;
            const double LeftEdge = ClosestLeftSide->LateralM + Ego.HalfWidthM + ClosestLeftSide->HalfWidthM;
            const double RightEdge = ClosestRightSide->LateralM - Ego.HalfWidthM - ClosestRightSide->HalfWidthM;
            ParallelLat = FMath::Clamp(0.5 * (LeftEdge + RightEdge), -SafeHalfW, SafeHalfW);
            const double CorridorRoomM = RightEdge - LeftEdge;
            const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
            const double MinRoadW = C0 ? C0->MinRoadWidthM : (SafeHalfW * 2.0 + 4.0);
            const bool bNarrowOrBrake = (DistToBrake < 140.0)
                || (MinRoadW < 3.0 * (2.0 * Ego.HalfWidthM) + 3.0)
                || (AbsUpcomingKSide >= 0.0035)
                || Horizon.bTightHairpinAhead
                || bLap1HairpinSurvival;
            if (CorridorRoomM < 1.15 || bNarrowOrBrake)
            {
                b3WideLift = true;
            }
        }
        else
        {
            const bool bOtherOnLeft = (ClosestSide->LateralM < Ego.LateralM)
                || (FMath::IsNearlyEqual(ClosestSide->LateralM, Ego.LateralM, 0.05) && Ego.CarIndex > ClosestSide->CarIndex);
            ParallelLat = bOtherOnLeft
                ? FMath::Max(Input.PlannedLineLatM, ClosestSide->LateralM + MinLatSpacingM)
                : FMath::Min(Input.PlannedLineLatM, ClosestSide->LateralM - MinLatSpacingM);
            ParallelLat = FMath::Clamp(ParallelLat, -SafeHalfW, SafeHalfW);

            // Check 3-wide outer/rear axle threat approaching a corner.
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestSide->CarIndex || !Nb.bLongitudinalOverlapNow) continue;
                const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
                if (DistToBrake < 190.0 || AbsUpcomingKSide >= 0.0020 || Horizon.bTightHairpinAhead
                    || bLap1HairpinSurvival || Horizon.RacePhase == ERacePhase::Lap1Survival)
                {
                    const bool bBehindBoth = (SideDs > 0.15 && Nb.InitialDsM > 0.15);
                    const bool bOutsideAndNotAhead = (AssignedSlot == ELaneSlot::Outside && SideDs > -0.60);
                    if (bBehindBoth || bOutsideAndNotAhead)
                    {
                        b3WideLift = true;
                        break;
                    }
                }
            }
        }

        const bool bOnLeftSlot = (ParallelLat <= ClosestSide->LateralM);
        const ELatticeCandidateId ParId = bOnLeftSlot
            ? ELatticeCandidateId::LeftZipperOrTwoWide
            : ELatticeCandidateId::RightZipperOrTwoWide;
        FLatticeCandidate& CPar = Out.Candidates[int32(ParId)];
        CPar.Maneuver = b3WideLift ? EManeuverType::StrategicYield : EManeuverType::SustainedSideBySide;
        CPar.LaneSlot = AssignedSlot;
        CPar.TargetTrackLatM = ParallelLat;
        CPar.BlendRateMps = 4.0;
        CPar.PrimaryOpponentIndex = ClosestSide->CarIndex;
        CPar.PassSign = (Ego.LateralM >= ClosestSide->LateralM) ? +1 : -1;
        CPar.bUseCenterlineLat = true;
        CPar.bValid = true;
        CPar.CostIntent = -0.95; // Parallel racing corridor strictly preserves door clearance
        CPar.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, ParallelLat, 0.0,
            FMath::Clamp(SafeSpeedMps * 0.70, 16.0, 55.0));

        // Mask C0 if C0 would steer into the overlapped side rival!
        const double C0DistToSide = FMath::Abs(Out.Candidates[0].TargetTrackLatM - ClosestSide->LateralM);
        if (C0DistToSide < Ego.HalfWidthM + ClosestSide->HalfWidthM + FiaMandatoryDoorMarginM)
        {
            Out.Candidates[0].bMasked = true;
        }
        // Decisive Side-by-Side Deadlock & Apex-Concession Resolution:
        //   CRITICAL: NEVER penalize an attacker who is actively closing (Ego.SpeedMps > Rival.SpeedMps + 0.30)!
        //   1. Corner-entry apex concession (> 1.6 s SBS post-launch, approaching a real corner):
        //      if Ego is on the disadvantaged OUTSIDE and trailing (SideDs > 0.20 m) without closing speed,
        //      concede cleanly into the slipstream/switchback instead of stalling both cars through the apex!
        //   2. Corner-entry general deadlock (> 3.4 s SBS, trailing SideDs > 0.50 m, NOT actively closing):
        //      resolve cleanly so battles never stall both cars for 25 s.
        //   3. Straight/sweeper stalemate breaker (> 3.2 s SBS post-launch, NOT actively closing):
        //      trailing or slower parallel car slots cleanly behind to re-enter slipstream tow.
        const bool bPostLaunchRacing = (Input.TotalProgressM >= 700.0);
        const bool bActivelyClosing = (Ego.SpeedMps > ClosestSide->SpeedMps + 0.30);
        const bool bCornerApproaching = (AbsUpcomingKSide > 0.0045) || (C0 && C0->DistToEntryM < 105.0);
        const bool bOutsideApexConcession = bPostLaunchRacing && !bActivelyClosing
            && (LatticeMem.SideBySideDurationS > 1.8) && bCornerApproaching
            && (AssignedSlot == ELaneSlot::Outside) && (SideDs > 0.25);
        const bool bCornerDeadlockYield = bPostLaunchRacing && !bActivelyClosing
            && (LatticeMem.SideBySideDurationS > 3.4) && bCornerApproaching
            && (SideDs > 0.50);
        const bool bStraightDeadlockYield = bPostLaunchRacing && !bActivelyClosing
            && (LatticeMem.SideBySideDurationS > 3.2)
            && (SideDs > 0.25 || (FMath::Abs(SideDs) <= 0.25 && Ego.SpeedMps < ClosestSide->SpeedMps - 0.15));
        if (!b3WideLift && (bOutsideApexConcession || bCornerDeadlockYield || bStraightDeadlockYield))
        {
            Out.bDeadlockResolved = true;
            LatticeMem.DeadlockYieldTimerS = 2.0;
            LatticeMem.DeadlockYieldRivalIndex = ClosestSide->CarIndex;
        }
        // Track whether Ego is nose-ahead or actively overtaking in the duel (authorizes late-brake pass completion).
        if (!b3WideLift && !Out.bDeadlockResolved && (SideDs < 0.0 || bActivelyClosing || (AssignedSlot == ELaneSlot::Inside && SideDs < 0.85)))
        {
            Out.bAttackLeadingDuel = true;
        }

        Out.bSideBySide = true;
        Out.bTriggered3WideLift = b3WideLift;
    }
    else if (bLap1ZipperFunnel && AheadPred && BestAheadGapM < 18.0
        && Input.MidCurvAbs < 0.0075 && Input.TotalProgressM < 420.0)
    {
        // Post-130 m Lap 1 Two-Lane Zipper Funnel (130..420 m, straight/gentle entry ONLY — never inside hairpins!):
        // Smooth bounded offset relative to PlannedLineLatM when inline blocked ahead, fading cleanly to 0
        // without fighting the racing line or inducing steering chatter!
        const bool bLeftCol = (Input.GridLateralOffsetM < 0.0);
        const double AbsDnAhead = FMath::Abs(AheadPred->InitialDnM);
        const double CombWAhead = Ego.HalfWidthM + AheadPred->HalfWidthM;
        const double ZipperFade = (1.0 - SmoothStepRange(240.0, 420.0, Input.TotalProgressM))
            * (1.0 - SmoothStepRange(0.0035, 0.0075, Input.MidCurvAbs));
        if (ZipperFade > 0.20 && AbsDnAhead < CombWAhead + 0.65)
        {
            const double ZipperLat = FMath::Clamp(
                Input.PlannedLineLatM + (bLeftCol ? -1.10 : +1.10) * ZipperFade, -SafeHalfW, SafeHalfW);
            const ELatticeCandidateId ZipId = bLeftCol
                ? ELatticeCandidateId::LeftZipperOrTwoWide
                : ELatticeCandidateId::RightZipperOrTwoWide;
            FLatticeCandidate& CZip = Out.Candidates[int32(ZipId)];
            CZip.Maneuver = EManeuverType::Drafting;
            CZip.LaneSlot = bLeftCol ? ELaneSlot::Inside : ELaneSlot::Outside;
            CZip.TargetTrackLatM = ZipperLat;
            CZip.BlendRateMps = 2.0;
            CZip.PrimaryOpponentIndex = AheadPred->CarIndex;
            CZip.bUseCenterlineLat = false;
            CZip.bValid = true;
            CZip.CostIntent = -0.18 * ZipperFade;
            CZip.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, ZipperLat, 0.0, BaseTransLenM);
            Out.bInLaunchZipper = true;
        }
    }

    // --- C1 (InsideAttack), C2 (OutsideSweep), C7 (SwitchbackCutback), C6 (CleanAirWakeEscape) ---
    if (!bActiveLaunchZipper && !ClosestSide && ClosestAhead && AheadPred)
    {
        const double Dn = ClosestAhead->LateralM - Ego.LateralM;
        const double AbsDn = FMath::Abs(Dn);
        const double CombinedHalfW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
        const double MinLatSpacingM = CombinedHalfW + FMath::Max(0.95, Input.SideBySideClearanceM);
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double PhaseLeadS = FMath::Clamp(BestAheadDs / FMath::Max(Ego.SpeedMps, 12.0), 0.0, 0.45);
        const double AheadAccelClamped = FMath::Clamp(AheadPred->FilteredAccelMps2, -16.0, 10.0);
        const double TrueClosingMps = ClosingMps + AheadAccelClamped * PhaseLeadS;
        const bool bAheadBraking = (AheadAccelClamped < (bLap1ZipperFunnel ? -0.45 : -1.2));
        const bool bHighSpeedSweeper = Horizon.bHighSpeedSweeperAhead;
        const bool bTightHairpin = Input.MidCurvAbs > 0.0155;

        const bool bLap1HairpinLockout = (bLap1ZipperFunnel
                && (bAheadBraking || AbsUpcomingK > 0.0025 || ClosingMps <= 2.2))
            || (bLap1HairpinSurvival
                && (bAheadBraking || Horizon.bTightHairpinAhead || (C0 && C0->DistToEntryM < 150.0)));

        const bool bAlreadyCommitted = (Input.PrevHoldTimerS > 0.0)
            && (Input.PrevTargetCarIndex == ClosestAhead->CarIndex)
            && (Input.PrevChosenPassSign != 0)
            && !bHighSpeedSweeper
            && !bLap1HairpinLockout
            && (BestAheadGapM < 26.0);
        const bool bClearToPullOut = bAlreadyCommitted
            || (AbsDn >= CombinedHalfW + 0.30)
            || (BestAheadGapM >= 2.8);

        const double C0PassScore = C0 ? C0->OvertakeScore : 0.65;
        const double C0ExitScore = C0 ? C0->ExitLeverageScore : 0.30;
        const double C0Handover = C0 ? C0->OutsideHandoverScore : 0.0;
        const double C0BrakeEnergy = C0 ? C0->BrakingEnergyJPerKg : 900.0;
        const double DistToBrakeM = C0 ? C0->DistToBrakeM : 120.0;
        const double DistToEntryM = C0 ? C0->DistToEntryM : 150.0;
        const double DistToApexM = C0 ? C0->DistToApexM : 180.0;
        const bool bRealPassZone = !Input.bHasTrackSamples
            || (C0PassScore >= 0.22)
            || (C0BrakeEnergy >= 420.0 && (!C0 || !C0->bIsHighSpeedAeroSweeper));

        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        const bool bLeftInBounds = (LeftLaneLat >= -SafeHalfW);
        const bool bRightInBounds = (RightLaneLat <= SafeHalfW);
        const bool bRearLeftClose = (Field.ClosestRearLeftIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < 6.0);
        const bool bRearRightClose = (Field.ClosestRearRightIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < 6.0);

        const bool bCanConsiderAttack = !bHighSpeedSweeper && !bLap1HairpinLockout && bClearToPullOut
            && !(LatticeMem.DeadlockYieldTimerS > 0.0 && LatticeMem.DeadlockYieldRivalIndex == ClosestAhead->CarIndex);
        const bool bCanConsiderDirectPass = bCanConsiderAttack && !bTightHairpin;
        const bool bCloseBrakingChallenge = bRealPassZone
            && (BestAheadGapM <= 19.0)
            && (DistToBrakeM <= 185.0 && DistToBrakeM > -25.0)
            && (ClosingMps > -0.45)
            && (Ego.AccelMps2 > -3.0);
        const bool bDefenderInsideCounter = Horizon.bLeadDefendingInside
            && (BestAheadGapM <= 24.0)
            && (DistToEntryM <= 220.0)
            && (ClosingMps > -0.60);
        const bool bHasAttackUrgency = bAlreadyCommitted
            || (Input.PrevDummyFeintTimerS > 0.0 && Input.PrevDummyFeintTargetCar == ClosestAhead->CarIndex)
            || (Input.PrevSwitchbackArmedTimerS > 0.0 && Input.PrevSwitchbackTargetCar == ClosestAhead->CarIndex)
            || (ClosingMps > 0.70 && BestAheadGapM < 28.0 && TrueClosingMps > Input.OvertakeCommitThresholdMps * 0.40)
            || (ClosingMps > 0.45 && BestAheadGapM < 21.0 && TrueClosingMps > Input.OvertakeCommitThresholdMps * 0.35)
            || (ComputedAeroDraft >= 0.08 && BestAheadGapM < 26.0 && ClosingMps > 0.02 && Ego.AccelMps2 > -2.5)
            || (Horizon.bInPullOutWindow && ComputedAeroDraft >= 0.08 && BestAheadGapM < 26.0 && ClosingMps > -0.15 && Ego.AccelMps2 > -2.8)
            || (ComputedAeroDraft >= 0.08 && DistToBrakeM >= 115.0 && DistToBrakeM <= 245.0 && BestAheadGapM < 24.0 && ClosingMps > 0.05)
            || (bAheadBraking && ClosestAhead->SpeedMps > 22.0 && BestAheadGapM < 18.0 && ClosingMps > 0.15 && Ego.SpeedMps > 24.0)
            || bCloseBrakingChallenge
            || bDefenderInsideCounter;

        bool bLeftOpen = false;
        bool bRightOpen = false;
        if (bCanConsiderAttack && bHasAttackUrgency && Input.TrackPreview)
        {
            if (bLeftInBounds && !bRearLeftClose)
            {
                const FCandidateLaneSafety SafeL = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LeftLaneLat, 3.0, 0.60, ClosestAhead->CarIndex);
                bLeftOpen = SafeL.bCorridorOpen && (SafeL.MinTtcS >= 1.65);
            }
            if (bRightInBounds && !bRearRightClose)
            {
                const FCandidateLaneSafety SafeR = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RightLaneLat, 3.0, 0.60, ClosestAhead->CarIndex);
                bRightOpen = SafeR.bCorridorOpen && (SafeR.MinTtcS >= 1.65);
            }
        }

        const bool bInsideIsRight = (InsideSign > 0);
        const bool bInsideOpen = (InsideSign != 0) ? (bInsideIsRight ? bRightOpen : bLeftOpen) : (bLeftOpen || bRightOpen);
        const bool bOutsideOpen = (InsideSign != 0) ? (bInsideIsRight ? bLeftOpen : bRightOpen) : (bLeftOpen || bRightOpen);
        const double InsideLaneLat = (InsideSign != 0) ? (bInsideIsRight ? RightLaneLat : LeftLaneLat) : RightLaneLat;
        const double OutsideLaneLat = (InsideSign != 0) ? (bInsideIsRight ? LeftLaneLat : RightLaneLat) : LeftLaneLat;
        const double BoldBonus = (Input.DriverDNA.RacecraftBoldness - 0.65) * 0.45;
        const double BrakeDiveBonus = (Input.DriverDNA.BrakeAggression - 0.65) * 0.42;
        const double LineStyleVU = FMath::Clamp(Input.DriverDNA.LineStyleVU, -1.0, 1.0);

        // Active O5 Dummy Feint continuation or instant snap to unguarded outside!
        const bool bFeintContinuation = bCanConsiderAttack && bHasAttackUrgency
            && (Input.PrevDummyFeintTimerS > 0.0)
            && (Input.PrevDummyFeintTargetCar == ClosestAhead->CarIndex)
            && (DistToBrakeM > 115.0)
            && (Input.NearCurvAbs < 0.0032);
        if (bFeintContinuation)
        {
            const bool bDefenderBit = Horizon.bLeadDefendingInside
                || ((AheadPred->LateralVelMps * Input.PrevDummyFeintSign) > 0.45);
            if (bDefenderBit && bOutsideOpen)
            {
                FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                C2.Maneuver = (C0ExitScore >= 0.45 && !Horizon.bOppositeSignLinkedHandover)
                    ? EManeuverType::OverUnderCutback : EManeuverType::OutsideSweepMomentum;
                C2.LaneSlot = ELaneSlot::Outside;
                C2.TargetTrackLatM = FMath::Clamp(OutsideLaneLat, -SafeHalfW, SafeHalfW);
                C2.BlendRateMps = 3.2;
                C2.PassSign = OutsideSign;
                C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C2.bUseCenterlineLat = true;
                C2.bValid = true;
                C2.CostIntent = -1.45;
                C2.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C2.TargetTrackLatM, 0.0, BaseTransLenM);
            }
            else if (bLeftOpen || bRightOpen)
            {
                FLatticeCandidate& C1 = Out.Candidates[int32(ELatticeCandidateId::InsideAttack)];
                C1.Maneuver = EManeuverType::DummyFeint;
                C1.LaneSlot = ELaneSlot::Inside;
                C1.TargetTrackLatM = FMath::Clamp(ClosestAhead->LateralM + Input.PrevDummyFeintSign * 1.35, -SafeHalfW, SafeHalfW);
                C1.BlendRateMps = 2.8;
                C1.PassSign = Input.PrevDummyFeintSign;
                C1.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C1.bUseCenterlineLat = false;
                C1.bValid = true;
                C1.CostIntent = -1.35;
                C1.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C1.TargetTrackLatM, 0.0, BaseTransLenM);
            }
        }
        else if (bCanConsiderAttack && bHasAttackUrgency && (bLeftOpen || bRightOpen)
            && (!Horizon.bStayInTowBeforePullOut || bAlreadyCommitted || (DistToBrakeM >= 125.0 && DistToBrakeM <= 235.0)))
        {
            const bool bAllowPullOutNow = bAlreadyCommitted || !Horizon.bStayInTowBeforePullOut
                || Horizon.bInPullOutWindow || bAheadBraking || (BestAheadGapM <= 11.5);
            const bool bAtTurnInNoOverlap = Input.bHasTrackSamples
                && ((C0 && C0->DistToApexM <= 52.0) || Input.NearCurvAbs > 0.0065)
                && (BestAheadGapM > 0.35);

            // --- C1: InsideAttack (O5 DummyFeint / O1 SlipstreamInside / O2 LateBrakeDive) ---
            const bool bCanFeint = bCanConsiderDirectPass && (InsideSign != 0) && bInsideOpen && bOutsideOpen
                && (Input.DummyFeintsUsedThisStraight == 0)
                && !bAlreadyCommitted
                && !bAheadBraking
                && (Input.NearCurvAbs < 0.0028)
                && (DistToBrakeM >= 125.0 && DistToBrakeM <= 235.0)
                && (BestAheadGapM >= 7.0 && BestAheadGapM <= 22.0)
                && (C0PassScore >= 0.40)
                && (Horizon.RacePhase != ERacePhase::Lap1Survival)
                && (ClosingMps > 0.25 || ComputedAeroDraft >= 0.14);

            EManeuverType C1Play = EManeuverType::Clear;
            double C1Utility = -1.0;
            double C1TargetLat = InsideLaneLat;
            double C1Blend = 3.1;
            int32 C1Sign = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
            bool C1UseCL = true;

            if (bCanFeint)
            {
                C1Play = EManeuverType::DummyFeint;
                C1Utility = 1.68 + 0.35 * C0PassScore + 0.25 * ComputedAeroDraft;
                C1TargetLat = FMath::Clamp(ClosestAhead->LateralM + InsideSign * 1.30, -SafeHalfW, SafeHalfW);
                C1Blend = 2.8;
                C1Sign = InsideSign;
                C1UseCL = false;
            }
            if (bAllowPullOutNow && bCanConsiderDirectPass && bInsideOpen)
            {
                const int32 SignIn = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
                const double LatIn = FMath::Clamp((SignIn > 0) ? RightLaneLat : LeftLaneLat, -SafeHalfW, SafeHalfW);

                // O1: Slipstream Tow & Late-Pull Inside Attack
                const double AlreadyOnInsideBonus = ((Ego.LateralM - ClosestAhead->LateralM) * SignIn > 0.50) ? 0.42 : 0.0;
                const bool bCanO1 = (bRealPassZone || C0PassScore >= Horizon.MinPassUtilityThreshold * 0.60)
                    && (Input.NearCurvAbs < 0.0058 || !Input.bHasTrackSamples)
                    && (ComputedAeroDraft >= 0.08 || bCloseBrakingChallenge
                        || (bAlreadyCommitted && Input.PrevActiveManeuver == EManeuverType::SlipstreamLatePullInside))
                    && (BestAheadGapM <= (Horizon.bInPullOutWindow ? 26.0 : 22.0))
                    && (ClosingMps > (Horizon.bInPullOutWindow ? -0.35 : 0.04) || bAlreadyCommitted || bCloseBrakingChallenge)
                    && (!Horizon.bPreferExitSetupOverDive || C0PassScore >= 0.45);
                if (bCanO1)
                {
                    const double UO1 = 0.95 + 0.48 * C0PassScore + 0.44 * ComputedAeroDraft
                        + 0.28 * Input.InsideDiveBias + BoldBonus + AlreadyOnInsideBonus;
                    if (UO1 > C1Utility)
                    {
                        C1Play = EManeuverType::SlipstreamLatePullInside;
                        C1Utility = UO1;
                        C1TargetLat = LatIn;
                        C1Blend = 3.5;
                        C1Sign = SignIn;
                        C1UseCL = true;
                    }
                }

                // O2: Inside Late-Braking Dive (FIA anti-dive-bomb pre-checked!)
                const bool bCanO2 = !bAtTurnInNoOverlap
                    && (Input.NearCurvAbs < 0.0062 || !Input.bHasTrackSamples)
                    && (BestAheadGapM <= 18.0)
                    && (bRealPassZone || C0PassScore >= Horizon.MinPassUtilityThreshold * 0.72)
                    && ((bAheadBraking && ClosingMps > 0.15 && ClosestAhead->SpeedMps > 22.0)
                        || (ClosingMps > 0.35 && TrueClosingMps > Input.OvertakeCommitThresholdMps * 0.45)
                        || (bCloseBrakingChallenge && DistToBrakeM <= 85.0 && BestAheadGapM <= 14.5)
                        || (bAlreadyCommitted && Input.PrevActiveManeuver == EManeuverType::InsideLateBrakeDive));
                if (bCanO2)
                {
                    const double UO2 = 0.92 + 0.50 * C0PassScore + (bAheadBraking ? 0.38 : 0.0)
                        + 0.34 * Input.InsideDiveBias + BrakeDiveBonus + BoldBonus
                        + ((Ego.LateralM - ClosestAhead->LateralM) * SignIn > 0.0 ? 0.14 : 0.0);
                    if (UO2 > C1Utility)
                    {
                        C1Play = EManeuverType::InsideLateBrakeDive;
                        C1Utility = UO2;
                        C1TargetLat = LatIn;
                        C1Blend = 3.6;
                        C1Sign = SignIn;
                        C1UseCL = true;
                    }
                }
            }

            if (C1Play != EManeuverType::Clear && C1Utility > 0.0)
            {
                const double MaxPassK = FMath::Max(Input.MidCurvAbs, Input.NearCurvAbs);
                const double PassBound = (MaxPassK > 0.0055) ? FMath::Max(1.5, SafeHalfW - 0.18) : SafeHalfW;
                FLatticeCandidate& C1 = Out.Candidates[int32(ELatticeCandidateId::InsideAttack)];
                C1.Maneuver = C1Play;
                C1.LaneSlot = ELaneSlot::Inside;
                C1.TargetTrackLatM = FMath::Clamp(C1TargetLat, -PassBound, PassBound);
                C1.BlendRateMps = C1Blend;
                C1.PassSign = C1Sign;
                C1.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C1.bUseCenterlineLat = C1UseCL;
                C1.bValid = true;
                C1.CostIntent = -C1Utility;
                C1.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C1.TargetTrackLatM, 0.0, PassTransLenM);
            }

            // --- C2: OutsideSweep (O3 OutsideSweepMomentum) ---
            if (bAllowPullOutNow && bCanConsiderDirectPass && bOutsideOpen)
            {
                const FHorizonCornerRef* C1Ref = (Horizon.NumCorners >= 2 && Horizon.Corners[1].bValid)
                    ? &Horizon.Corners[1] : nullptr;
                const bool bNextIsTightHairpin = C1Ref && C1Ref->bIsHairpinOrChicane && C1Ref->MinApexSpeedMps < 25.5;
                const bool bO3ZoneValid = bRealPassZone
                    || (C0PassScore >= Horizon.MinPassUtilityThreshold * 0.65)
                    || (Horizon.bLeadDefendingInside && (C0PassScore >= 0.18 || C0BrakeEnergy >= 350.0));
                const bool bAlreadyCommittedInside = (InsideSign != 0) && bInsideOpen && !Horizon.bLeadDefendingInside
                    && ((Ego.LateralM - ClosestAhead->LateralM) * InsideSign > 0.60);
                const bool bCanO3 = bO3ZoneValid
                    && !bAlreadyCommittedInside
                    && (!Horizon.bTightHairpinAhead || Horizon.bLeadDefendingInside)
                    && !(C0 && C0->MinApexSpeedMps < 27.0 && C0->DistToApexM < 85.0 && !Horizon.bLeadDefendingInside)
                    && !(Horizon.bOppositeSignLinkedHandover && bNextIsTightHairpin && C0PassScore < 0.45)
                    && (Input.NearCurvAbs < 0.0065 || !Input.bHasTrackSamples)
                    && (BestAheadGapM <= (Horizon.bLeadDefendingInside ? 24.0 : 21.0))
                    && (ClosingMps > 0.25 || bAheadBraking || bAlreadyCommitted || Horizon.bLeadDefendingInside || bCloseBrakingChallenge)
                    && (Horizon.bOppositeSignLinkedHandover || Horizon.bLeadDefendingInside
                        || Input.InsideDiveBias < -0.10 || LineStyleVU < -0.30 || !bInsideOpen || (InsideSign == 0));
                if (bCanO3)
                {
                    const int32 SignO3 = (InsideSign != 0) ? OutsideSign : (bLeftOpen ? -1 : +1);
                    const double RawLatO3 = (SignO3 > 0) ? RightLaneLat : LeftLaneLat;
                    const double OutBound = (Input.MidCurvAbs > 0.0055) ? FMath::Max(1.5, SafeHalfW - 0.28) : SafeHalfW;
                    const double HandoverBonus = Horizon.bOppositeSignLinkedHandover ? (0.45 + 0.50 * C0Handover) : 0.0;
                    const double DefCoverBonus = Horizon.bLeadDefendingInside ? 0.52 : 0.0;
                    const double BiasBonus = 0.46 * (-Input.InsideDiveBias) + 0.24 * FMath::Max(0.0, -LineStyleVU);
                    const double UO3 = 0.78 + 0.36 * C0PassScore + 0.32 * ComputedAeroDraft
                        + HandoverBonus + DefCoverBonus + BiasBonus + BoldBonus * 0.7
                        + ((Ego.LateralM - ClosestAhead->LateralM) * SignO3 > 0.0 ? 0.12 : 0.0);

                    FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                    C2.Maneuver = EManeuverType::OutsideSweepMomentum;
                    C2.LaneSlot = ELaneSlot::Outside;
                    C2.TargetTrackLatM = FMath::Clamp(RawLatO3, -OutBound, OutBound);
                    C2.BlendRateMps = 3.4;
                    C2.PassSign = SignO3;
                    C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                    C2.bUseCenterlineLat = true;
                    C2.bValid = true;
                    C2.CostIntent = -UO3;
                    C2.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C2.TargetTrackLatM, 0.0, PassTransLenM);
                }
            }

            // --- C7: SwitchbackCutback (O4 OverUnderCutback) ---
            // Reserved strictly for genuine close corner-entry switchbacks (<= 105 m to entry) so C7
            // never steals straight-line C2 OutsideSweep overtakes or slows attackers 180 m early!
            if (bAllowPullOutNow && (InsideSign != 0) && !bLap1ZipperFunnel
                && (C0ExitScore >= 0.36)
                && (Horizon.bLeadDefendingInside || Input.PrevSwitchbackArmedTimerS > 0.0)
                && (BestAheadGapM <= 15.5)
                && (DistToEntryM <= 115.0)
                && (bOutsideOpen || bInsideOpen))
            {
                const bool bSwitchbackExitPhase = (DistToApexM <= 16.0);
                const double CutbackBound = FMath::Max(1.5, SafeHalfW - 0.55);
                const int32 SignO4 = (bSwitchbackExitPhase && bInsideOpen) ? InsideSign : OutsideSign;
                const double WideSetupLat = bOutsideOpen
                    ? OutsideLaneLat
                    : (Input.PlannedLineLatM + OutsideSign * 0.95);
                const double LatO4 = bSwitchbackExitPhase
                    ? FMath::Clamp(bInsideOpen ? InsideLaneLat : (Input.PlannedLineLatM + InsideSign * 1.4), -CutbackBound, CutbackBound)
                    : FMath::Clamp(WideSetupLat, -CutbackBound, CutbackBound);
                const double VLineCutbackBonus = 0.26 * FMath::Max(0.0, LineStyleVU);
                const double UO4 = 0.72 + 0.56 * C0ExitScore
                    + (Horizon.bLeadDefendingInside ? 0.52 : 0.0)
                    + (Horizon.bPreferExitSetupOverDive ? 0.22 : 0.0)
                    + (bAtTurnInNoOverlap ? 0.25 : 0.0)
                    + VLineCutbackBonus;

                FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
                C7.Maneuver = EManeuverType::OverUnderCutback;
                C7.LaneSlot = (SignO4 == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
                C7.TargetTrackLatM = LatO4;
                C7.BlendRateMps = 2.8;
                C7.PassSign = SignO4;
                C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C7.bUseCenterlineLat = true;
                C7.bCutbackSetupCap = !bSwitchbackExitPhase && !bOutsideOpen;
                C7.bValid = true;
                C7.CostIntent = -UO4;
                C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, LatO4, 0.0, PassTransLenM);
            }
        }

        // --- C6: CleanAirWakeEscape ---
        if (Horizon.bDirtyAirEscapeActive && Input.TrackPreview && !bLap1HairpinSurvival)
        {
            const double EscapeLat = FMath::Clamp(
                Input.PlannedLineLatM + Horizon.DirtyAirEscapeOffsetM, -SafeHalfW, SafeHalfW);
            const FCandidateLaneSafety EscapeSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, EscapeLat, 1.8, 0.75);
            if (EscapeSafe.bCorridorOpen && EscapeSafe.MinTtcS >= 2.2)
            {
                FLatticeCandidate& C6 = Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)];
                C6.Maneuver = EManeuverType::DirtyAirEscape;
                C6.LaneSlot = ELaneSlot::None;
                C6.TargetTrackLatM = EscapeLat;
                C6.BlendRateMps = 1.6;
                C6.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C6.bUseCenterlineLat = false;
                C6.bValid = true;
                C6.CostIntent = -0.35; // Beats passive drafting C0 when aero sweeper washout hits; yields to active passes
                C6.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, EscapeLat, 0.0, BaseTransLenM);
            }
        }
    }

    // --- C5: DefensiveCover (D1 ProactiveOneMoveInside / D2 MidTrackSqueeze / D3 ExitProtection / D4 MirrorMgmt) ---
    if (!bActiveLaunchZipper && !ClosestSide && ClosestBehind && InsideSign != 0)
    {
        int32 NumRearThreats = 0;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            if (Nb.InitialDsM < 0.0 && Nb.InitialBumperGapM >= 4.0 && Nb.InitialBumperGapM <= 42.0)
                ++NumRearThreats;
        }

        // Only suppress defense if a car directly ahead (< 11 m) actually blocks our inside defensive lane!
        const bool bBlockedAheadForDefend = ClosestAhead && (BestAheadGapM < 11.0)
            && ((ClosestAhead->LateralM - Input.PlannedLineLatM) * InsideSign > 0.5
                || FMath::Abs(ClosestAhead->LateralM - Ego.LateralM) < 2.4);
        const bool bRearQuarterThreat = (Field.ClosestRearLeftIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < 6.0)
            || (Field.ClosestRearRightIdx != INDEX_NONE
                && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < 6.0);
        const bool bBrakingHardLock = (Ego.AccelMps2 < -1.2);
        const double C0PassScoreDef = C0 ? C0->OvertakeScore : 0.60;
        const double C0ExitScoreDef = C0 ? C0->ExitLeverageScore : 0.30;
        const double C0BrakeEnergyDef = C0 ? C0->BrakingEnergyJPerKg : 900.0;
        const double DistToBrakeDef = C0 ? C0->DistToBrakeM : 140.0;
        const double DistToEntryDef = C0 ? C0->DistToEntryM : 160.0;
        const double DistToApexDef = C0 ? C0->DistToApexM : 190.0;
        const double DistToExitDef = C0 ? C0->DistToExitM : 220.0;
        const double DefBound = FMath::Max(1.5, SafeHalfW - 0.15);

        // D3: ExitProtectionDefense
        const double CornerProtectBound = FMath::Max(1.5, SafeHalfW - 0.25);
        const double InsideApexLat = FMath::Clamp(
            Input.PlannedLineLatM + InsideSign * 2.15, -CornerProtectBound, CornerProtectBound);
        const bool bAlreadyOnInside = ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 1.00)
            || (FMath::Abs(Ego.LateralM - InsideApexLat) < 1.35);
        const bool bCanD3 = !bRearQuarterThreat && !bBlockedAheadForDefend && !bLap1ZipperFunnel
            && BestBehindGapM >= 4.0 && BestBehindGapM < 20.0
            && C0 && (C0ExitScoreDef >= 0.42 || (C0BrakeEnergyDef >= 550.0 && Input.DefendMovesUsedThisStraight >= 1))
            && DistToEntryDef <= 75.0 && DistToExitDef > 12.0
            && (Input.DefendMovesUsedThisStraight >= 1 || Input.PrevExitProtectTimerS > 0.0)
            && (!bBrakingHardLock || bAlreadyOnInside);
        // FIA-Legal Braking-Zone Hold: if the defender ALREADY completed its 1 legal inside move BEFORE
        // braking (|n - n_nom| >= 1.0 m toward InsideSign), hold straight on that committed inside corridor
        // through straight-line braking (DeltaLat == 0.0 -> 0 moving under braking!), releasing smoothly
        // right at turn-in (DistToEntryDef > 5.0 && DistToApexDef > 28.0) so the defender rotates cleanly!
        const bool bHoldCommittedDefenseInBrake = bBrakingHardLock
            && !bRearQuarterThreat && !bLap1ZipperFunnel
            && (Input.DefendMovesUsedThisStraight >= 1)
            && ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 1.00)
            && (BestBehindGapM >= 3.5 && BestBehindGapM <= 28.0)
            && C0 && (DistToEntryDef > 5.0) && (DistToApexDef > 28.0) && (DistToBrakeDef <= 125.0);
        if (bCanD3)
        {
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = EManeuverType::ExitProtectionDefense;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = bBrakingHardLock
                ? FMath::Clamp(Ego.LateralM, -CornerProtectBound, CornerProtectBound) : InsideApexLat;
            C5.BlendRateMps = bBrakingHardLock ? 0.0 : 2.1;
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(C5.TargetTrackLatM - Input.PlannedLineLatM);
            C5.bUseCenterlineLat = true;
            C5.bValid = true;
            C5.CostIntent = -1.10;
            C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C5.TargetTrackLatM, 0.0, BaseTransLenM);
        }
        else if (bHoldCommittedDefenseInBrake)
        {
            const double HeldLat = FMath::Clamp(Ego.LateralM, -DefBound, DefBound);
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = IsDefensivePlay(Input.PrevActiveManeuver)
                ? Input.PrevActiveManeuver : EManeuverType::ProactiveOneMoveInside;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = HeldLat;
            C5.BlendRateMps = 0.0; // Strictly straight-line hold under braking (0.0 m lateral move -> 100% FIA legal!)
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(HeldLat - Input.PlannedLineLatM);
            C5.bUseCenterlineLat = true;
            C5.bValid = true;
            C5.CostIntent = -1.15;
            C5.Poly = FQuinticLateralPoly::Solve(N0, 0.0, 0.0, HeldLat, 0.0, BaseTransLenM);
        }
        else if (!bBrakingHardLock && !bRearQuarterThreat && !bBlockedAheadForDefend
            && !bLap1ZipperFunnel && !bLap1HairpinSurvival && !Horizon.bHighSpeedSweeperAhead
            && BestBehindGapM >= 4.0 && BestBehindGapM <= 32.0 && Ego.AccelMps2 > -1.0
            && Input.NearCurvAbs < 0.0055)
        {
            const double BehindDs = BestBehindGapM + Ego.EffectiveRearOverhangM() + ClosestBehind->EffectiveFrontOverhangM();
            const double BehindPhaseS = FMath::Clamp(BehindDs / FMath::Max(ClosestBehind->SpeedMps, 12.0), 0.0, 0.45);
            const double EgoAccelClamped = FMath::Clamp(Ego.AccelMps2, -16.0, 10.0);
            const double RawClosingMps = ClosestBehind->SpeedMps - Ego.SpeedMps;
            const double TrueClosingMps = RawClosingMps + EgoAccelClamped * BehindPhaseS;
            const bool bChallengerInTow = (BestBehindGapM < 26.0)
                && (FMath::Abs(ClosestBehind->LateralM - Ego.LateralM) < 3.0)
                && (Ego.SpeedMps > 32.0);
            const bool bApproachingPassZone = ((C0PassScoreDef >= 0.22 || C0BrakeEnergyDef >= 420.0)
                    && DistToBrakeDef >= 8.0 && DistToBrakeDef <= 340.0)
                || (!Input.bHasTrackSamples && AbsUpcomingK < 0.0055);
            const bool bThreatened = bApproachingPassZone
                && ((RawClosingMps > 0.25 && TrueClosingMps > 0.15)
                    || (bChallengerInTow && BestBehindGapM < 22.0 && RawClosingMps > 0.02)
                    || (BestBehindGapM < 15.0 && RawClosingMps > -0.45));

            Out.bThreatenedDefenseApproach = bThreatened;
            if (bThreatened || Input.PrevDefendHoldTimerS > 0.0)
            {
                const bool bCanUseSingleMove = (Input.DefendMovesUsedThisStraight == 0) || (Input.PrevDefendHoldTimerS > 0.0);
                if (!bCanUseSingleMove)
                {
                    Out.FiaMaskFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
                }
                else
                {
                    const double BaseDefend = FMath::Max(Input.DefenseAssertiveness, Input.DriverDNA.DefenseCommitment);
                    const double EffDefend = FMath::Clamp(BaseDefend * Horizon.DefenseAssertivenessScale, 0.25, 1.0);
                    EManeuverType DefPlay = Input.PrevActiveManeuver;
                    double ShiftM = Input.PrevDefendShiftM;

                    if (Input.PrevDefendHoldTimerS <= 0.0)
                    {
                        // Full unmistakably visible inside defensive shift (2.5-4.0 m) crossing cleanly
                        // onto the inside half of the track while strictly leaving >= 1 car width outside!
                        const double InsideAnchorLat = InsideSign * FMath::Max(0.8, DefBound - 0.30);
                        const double AvailShiftM = FMath::Max(1.60, (InsideAnchorLat - Input.PlannedLineLatM) * InsideSign);
                        if (NumRearThreats >= 2 && BestBehindGapM <= 26.0)
                        {
                            DefPlay = EManeuverType::MultiCarMirrorManagement;
                            ShiftM = InsideSign * FMath::Min(AvailShiftM, FMath::Clamp(2.20 + 0.90 * EffDefend, 2.10, 3.25));
                        }
                        else if (C0ExitScoreDef >= 0.42 && RawClosingMps < 1.35 && BestBehindGapM >= 10.5
                            && Input.DriverDNA.DefenseCommitment < 0.85)
                        {
                            DefPlay = EManeuverType::MidTrackSqueeze;
                            ShiftM = InsideSign * FMath::Min(AvailShiftM, FMath::Clamp(2.05 + 0.95 * EffDefend, 2.00, 3.10));
                        }
                        else
                        {
                            DefPlay = EManeuverType::ProactiveOneMoveInside;
                            ShiftM = InsideSign * FMath::Min(AvailShiftM, FMath::Clamp(2.35 + 1.20 * EffDefend, 2.35, 3.55));
                        }
                    }
                    else if (!IsDefensivePlay(DefPlay))
                    {
                        DefPlay = EManeuverType::ProactiveOneMoveInside;
                    }

                    const double TargetLat = FMath::Clamp(Input.PlannedLineLatM + ShiftM, -DefBound, DefBound);
                    FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
                    C5.Maneuver = DefPlay;
                    C5.LaneSlot = (DefPlay == EManeuverType::ProactiveOneMoveInside) ? ELaneSlot::Inside : ELaneSlot::Middle;
                    C5.TargetTrackLatM = TargetLat;
                    C5.BlendRateMps = 2.9;
                    C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
                    C5.DefendShiftAppliedM = FMath::Abs(TargetLat - Input.PlannedLineLatM);
                    C5.bUseCenterlineLat = true;
                    C5.bValid = true;
                    C5.CostIntent = -1.15;
                    C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, TargetLat, 0.0, BaseTransLenM);
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. Pre-Selection FIA Candidate Masking (Corner-Safe No Moving Under Braking, 1-Car-Width)
    // -------------------------------------------------------------------------
    const double FiaDistToEntryM = C0 ? C0->DistToEntryM : 999.0;
    const bool bBeforeCornerTurnIn = (Input.NearCurvAbs < FiaRule1MaxStraightCurvInvM)
        && (FiaDistToEntryM > FiaRule1MinDistToEntryM);
    const bool bInStraightBrakeZone = bBeforeCornerTurnIn
        && (Ego.AccelMps2 < FiaRule1HardBrakeAccelMps2);
    const double CurOffFromPlanM = FMath::Abs(Ego.LateralM - Input.PlannedLineLatM);
    int32 NumSurvivingNonFallback = 0;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked || CIdx == int32(ELatticeCandidateId::HoldCurrentCorridor)) continue;

        // FIA Rule 1 (Wave 1 Item 326): Mask reactive defensive/off-line lateral moves toward a rear rival
        // STRICTLY in straight-line braking zones BEFORE corner turn-in (|K_near| < 0.0042 && DistToEntryM > 14 m).
        // Offensive overtaking plays against a car ahead (C1/C2/C7), CleanAirWakeEscape (C6), apex turn-in,
        // and holding an established straight line are NEVER flagged as defensive moving under braking!
        const bool bIsOffensiveOrCleanAir = IsOffensivePlay(Cand.Maneuver)
            || (Cand.Maneuver == EManeuverType::DirtyAirEscape)
            || (Cand.Maneuver == EManeuverType::StrategicYield);
        const double CandDeltaLat = Cand.TargetTrackLatM - Ego.LateralM;
        const bool bIsStraightLineHold = (FMath::Abs(CandDeltaLat) <= FiaRule1StraightHoldTolM)
            || (Cand.BlendRateMps <= FiaRule1StraightHoldBlendRateMps);
        const bool bDefBrk = bBeforeCornerTurnIn
            && (Ego.AccelMps2 < FiaRule1DefendBrakeAccelMps2)
            && IsDefensivePlay(Cand.Maneuver)
            && (Cand.Maneuver != EManeuverType::ExitProtectionDefense)
            && !bIsStraightLineHold;
        if (!bIsOffensiveOrCleanAir && !bIsStraightLineHold && (bInStraightBrakeZone || bDefBrk))
        {
            const double CandOffFromPlanM = FMath::Abs(Cand.TargetTrackLatM - Input.PlannedLineLatM);
            const bool bMovingAwayFromPlan = (CandOffFromPlanM > FiaRule1MinOffLineOffsetM)
                && (CandOffFromPlanM > CurOffFromPlanM + FiaRule1MoveAwayFromPlanTolM);
            for (int32 I = 0; I < Field.NumNeighbors; ++I)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[I];
                if (Nb.InitialDsM >= 0.0 || Nb.InitialBumperGapM > FiaRule1RearRivalMaxGapM) continue;
                const bool bTowardRear = (CandDeltaLat * Nb.InitialDnM > 0.0)
                    && (FMath::Abs(CandDeltaLat) > FiaRule1MinMoveTowardRivalM);
                if (bDefBrk || (bInStraightBrakeZone && bTowardRear && bMovingAwayFromPlan && !Out.bSideBySide && !Out.bInLaunchZipper))
                {
                    Cand.bMasked = true;
                    Cand.FiaBlockFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                    Out.FiaMaskFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                    break;
                }
            }
        }
        if (Cand.bValid && !Cand.bMasked)
        {
            ++NumSurvivingNonFallback;
        }
    }
    // Activate C8 HoldCurrentCorridor ONLY when every normal candidate was FIA-masked (guarantees always-feasible fallback
    // without ever competing against C0 NominalRacingLine during routine drafting or cornering!).
    if (NumSurvivingNonFallback == 0)
    {
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bValid = true;
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bMasked = false;
    }

    // -------------------------------------------------------------------------
    // 5. Evaluate Single Dimensionless Physical Cost Function J(T) Across All Valid Candidates
    // -------------------------------------------------------------------------
    double MinHorizonTimeS = 1.e9;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;

        double TravelTimeS = 0.0;
        double PrevDs = 0.0;
        double JerkCostSum = 0.0;
        double EdgeCostSum = 0.0;
        double MaxCarPenalty = 0.0;
        double MinCarClear = 99.0;
        double MinCandTtc = 99.0;
        double WorstEdge = 99.0;
        double ExitSpeedMps = SafeSpeedMps;
        const bool bIsNominalLine = (Cand.Id == ELatticeCandidateId::NominalRacingLine);

        for (int32 K = 0; K < LatticeHorizonNodes; ++K)
        {
            const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
            const double Ds = RN.DsM;
            const double StepDs = FMath::Max(0.5, Ds - PrevDs);
            PrevDs = Ds;

            const double LatK = Cand.Poly.EvalPos(Ds);
            const double CurvLatK = Cand.Poly.EvalCurv(Ds);
            const double JerkLatK = Cand.Poly.EvalThirdDeriv(Ds) * SafeSpeedMps * SafeSpeedMps * SafeSpeedMps;

            // (A) C^2 Lateral Jerk Smoothness term.
            const double NormJerk = JerkLatK / RefLateralJerkMps3;
            JerkCostSum += FMath::Min(9.0, NormJerk * NormJerk);

            // (B) Strict FIA Track-Edge Margin term (off-line candidates only; never penalize validated TUMFTM C0!).
            const double LegalHalf = FMath::Max(1.0, RN.HalfWidthM - Ego.HalfWidthM - 0.18);
            const double EdgeMarginK = LegalHalf - FMath::Abs(LatK);
            WorstEdge = FMath::Min(WorstEdge, EdgeMarginK);
            if (!bIsNominalLine)
            {
                const double EdgeBandM = 0.45 * (2.0 * Ego.HalfWidthM);
                if (EdgeMarginK < EdgeBandM)
                {
                    const double Ratio = FMath::Clamp(1.0 - EdgeMarginK / EdgeBandM, 0.0, 2.5);
                    EdgeCostSum += Ratio * Ratio;
                }
            }

            // (C) Displaced-arc effective curvature speed + inline blockage speed -> true travel time!
            const double Denom = FMath::Max(0.35, 1.0 - RN.SignedCurvInvM * LatK);
            const double EffK = FMath::Abs((RN.SignedCurvInvM + CurvLatK) / Denom);
            const double BaseK = FMath::Abs(RN.SignedCurvInvM);
            double NodeSpeedMps = RN.RefSpeedMps;
            if (BaseK > 0.0025 && EffK > BaseK * 1.03)
            {
                NodeSpeedMps *= FMath::Clamp(FMath::Sqrt(BaseK / EffK), 0.72, 1.0);
            }

            // (D) Multi-car predicted clearance & inline traffic speed over FSpatialField rollout!
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (FMath::Abs(Nb.InitialDsM) > 65.0) continue;
                const FPredictedTrajectoryPoint& Pt = Nb.Steps[RN.PredStepIdx];
                const double DsAtK = FTourAISpatialField::WrapStationDeltaM(RN.StationM, Pt.StationM, TrackLenM);
                const double CombLen = CombinedLongitudinalExtentM(
                    Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                    Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), DsAtK);
                const double CombW = Ego.HalfWidthM + Nb.HalfWidthM;
                const double AbsDnK = FMath::Abs(Pt.LateralM - LatK);

                // Inline blockage ahead slows blocked lane's traversal time (physically motivating open C1/C2!),
                // while Layer 2 continuous follower handles longitudinal spacing safely (never a fake +20 collision!).
                if (DsAtK > CombLen * 0.5 && DsAtK < 24.0 && AbsDnK < CombW + 0.55)
                {
                    const double BlockW = 1.0 - SmoothStepRange(CombW + 0.15, CombW + 0.55, AbsDnK);
                    const double CappedV = FMath::Lerp(NodeSpeedMps, FMath::Min(NodeSpeedMps, Pt.SpeedMps), BlockW);
                    NodeSpeedMps = FMath::Min(NodeSpeedMps, CappedV);
                }

                // Side-by-side / lateral overlap clearance barrier:
                // - Longitudinal drafting on C0 is handled by Layer 2 continuous follower (never a fake +20 collision!).
                // - Offensive passing plays (C1/C2/C7) already validated clearance via EvaluateCandidateLane(..., IgnoreTarget),
                //   so ignore TargetCar's speculative late-horizon drift back toward PlanLat (while strictly enforcing full
                //   clearance against all OTHER cars in the pack + Hard CBF!).
                const bool bLongitudinalDraftOnC0 = bIsNominalLine && !Nb.bLongitudinalOverlapNow && (Nb.InitialDsM > CombLen * 0.8);
                const bool bPassTargetValidated = IsOffensivePlay(Cand.Maneuver)
                    && (Cand.Maneuver != EManeuverType::SustainedSideBySide)
                    && (Nb.CarIndex == Cand.PrimaryOpponentIndex);
                if (!bLongitudinalDraftOnC0 && !bPassTargetValidated && FMath::Abs(DsAtK) < CombLen + 1.4)
                {
                    const double DoorGap = AbsDnK - CombW;
                    MinCarClear = FMath::Min(MinCarClear, DoorGap);
                    if (DoorGap < FiaMandatoryDoorMarginM)
                    {
                        const double Pen = FMath::Clamp((FiaMandatoryDoorMarginM - DoorGap) / FiaMandatoryDoorMarginM, 0.0, 2.5);
                        MaxCarPenalty = FMath::Max(MaxCarPenalty, Pen * Pen * 2.0);
                    }
                }
                else if (DsAtK > 0.0 && AbsDnK < CombW + 0.35 && Ego.SpeedMps > Pt.SpeedMps + 0.3)
                {
                    const double GapK = FMath::Max(0.1, DsAtK - CombLen);
                    MinCandTtc = FMath::Min(MinCandTtc, GapK / (Ego.SpeedMps - Pt.SpeedMps));
                }
            }

            NodeSpeedMps = FMath::Max(6.0, NodeSpeedMps);
            TravelTimeS += StepDs / NodeSpeedMps;
            ExitSpeedMps = NodeSpeedMps;
        }

        Cand.HorizonTimeS = TravelTimeS;
        Cand.PredictedExitSpeedMps = ExitSpeedMps;
        Cand.CostSmooth = JerkCostSum / double(LatticeHorizonNodes);
        Cand.CostEdge = EdgeCostSum / double(LatticeHorizonNodes);
        Cand.CostCar = MaxCarPenalty;
        Cand.MinCarClearanceM = MinCarClear;
        Cand.MinTtcS = MinCandTtc;
        Cand.WorstEdgeMarginM = WorstEdge;
        Cand.CostHysteresis = (Cand.Id == LatticeMem.LastWinner) ? -1.0 : 0.0;
        MinHorizonTimeS = FMath::Min(MinHorizonTimeS, TravelTimeS);
    }

    // Normalize CostTime relative to fastest feasible trajectory and pick minimum J(T).
    int32 BestIdx = int32(ELatticeCandidateId::HoldCurrentCorridor);
    double BestCost = 1.e12;
    const double NormHorizonS = FMath::Max(1.0, HorizonTimesS[LatticeHorizonNodes - 1]);

    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;

        Cand.CostTime = FMath::Clamp((Cand.HorizonTimeS - MinHorizonTimeS) / NormHorizonS, 0.0, 2.0);
        // Subtle exit-speed gain bonus breaking straight/corner exit deadlocks.
        const double ExitGainBonus = FMath::Clamp((Cand.PredictedExitSpeedMps - SafeSpeedMps) / 40.0, -0.10, 0.10);

        Cand.TotalCost = WeightTimeProgress * (Cand.CostTime - ExitGainBonus)
            + WeightSmoothness * Cand.CostSmooth
            + WeightEdgeMargin * Cand.CostEdge
            + WeightCarClearance * Cand.CostCar
            + WeightIntentDNA * Cand.CostIntent
            + WeightHysteresis * Cand.CostHysteresis;

        if (Cand.TotalCost < BestCost)
        {
            BestCost = Cand.TotalCost;
            BestIdx = CIdx;
        }
    }

    // Populate winning trajectory output & update C^2 continuity memory.
    const FLatticeCandidate& Win = Out.Candidates[BestIdx];
    const double StepDsM = FMath::Max(0.25, SafeSpeedMps * SafeDt);
    Out.WinnerIndex = BestIdx;
    Out.WinnerId = Win.Id;
    Out.Maneuver = Win.Maneuver;
    Out.LaneSlot = Win.LaneSlot;
    Out.TargetTrackLatM = Win.TargetTrackLatM;
    Out.NextTickLatM = Win.Poly.EvalPos(StepDsM);
    Out.NextTickSlope = Win.Poly.EvalSlope(StepDsM);
    Out.NextTickCurvInvM = FMath::Clamp(Win.Poly.EvalCurv(StepDsM), -0.020, 0.020);
    Out.BlendRateMps = Win.BlendRateMps;
    Out.UtilityScore = -Win.CostIntent;
    Out.DefendShiftAppliedM = Win.DefendShiftAppliedM;
    Out.PassSign = Win.PassSign;
    Out.PrimaryOpponentIndex = Win.PrimaryOpponentIndex;
    Out.bUseCenterlineLat = Win.bUseCenterlineLat;
    Out.bCutbackSetupCap = Win.bCutbackSetupCap;
    Out.bActive = (Win.Id != ELatticeCandidateId::NominalRacingLine)
        || (Win.Maneuver != EManeuverType::Clear);

    LatticeMem.LastWinner = Win.Id;
    LatticeMem.LastLatCurvInvM = Out.NextTickCurvInvM;
    return Out;
}
}
