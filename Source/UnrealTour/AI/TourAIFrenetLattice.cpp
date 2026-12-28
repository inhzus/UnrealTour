#include "TourAIFrenetLattice.h"
#include "TourAILateralSafety.h"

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
    const double SafeHalfW = (Input.TrackHalfWidthM > 1.0 && Input.SafeHalfWidthM <= 0.0)
        ? FTourAILateralSafety::ComputeCornerSafeCorridorM(Input.TrackHalfWidthM, Ego.HalfWidthM, Ego.SpeedMps, Input.UpcomingAbsCurvInvM, false)
        : Input.SafeHalfWidthM;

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
    // On the INSIDE apex of a corner (CurCenterLatM * LocalSignedCurvInvM > 0, |K| > 0.0020),
    // never yank +2.85 m outward, kill 100% corner curvature feedforward, or slam heavy CBF brakes
    // (which launches high-speed 230 kph cars off the outside of Maggotts/Becketts!); apply only a
    // gentle kerb-clearance nudge while preserving full hard white-line CBF on outside edges & straights.
    const double OutwardVelMps = FMath::Max(0.0, EdgeSign * Input.LatVelMps);
    const bool bOnInsideOfCorner = (AbsK > InsideCornerCbfMinCurvInvM)
        && ((Input.CurCenterLatM * Input.LocalSignedCurvInvM) > 0.0);
    if (HTrack < 0.0)
    {
        const double ViolationM = -HTrack;
        Out.bEdgeCbfTriggered = true;
        if (bOnInsideOfCorner)
        {
            const double SafeEdgeDistM = FMath::Max(0.5, Input.TrackHalfWidthM - Input.CarHalfWidthM);
            const double PastAsphaltM = FMath::Abs(Input.CurCenterLatM) - SafeEdgeDistM;
            const double InsideCutW = SmoothStepRange(
                InsideCornerCbfEscalateStartM, InsideCornerCbfEscalateFullM, PastAsphaltM);
            const double EffMaxPullM = FMath::Lerp(InsideCornerCbfMaxPullM, InsideCornerCbfEscalateMaxPullM, InsideCutW);
            const double EffMaxFfFade = FMath::Lerp(InsideCornerCbfMaxFfFade, InsideCornerCbfEscalateMaxFfFade, InsideCutW);
            const double PullGain = FMath::Lerp(1.85, 2.50, InsideCutW);
            const double VelGain = FMath::Lerp(0.30, 0.45, InsideCutW);
            Out.InwardAimPullM = -EdgeSign * FMath::Clamp(ViolationM * PullGain + OutwardVelMps * VelGain, 0.0, EffMaxPullM);
            Out.SteerFeedforwardFade = FMath::Clamp(ViolationM / 0.55, 0.0, EffMaxFfFade);
            if (PastAsphaltM > InsideCornerCbfPastAsphaltTrimStartM)
            {
                Out.ThrottleScale = FMath::Clamp(1.0 - 0.85 * (PastAsphaltM - InsideCornerCbfPastAsphaltTrimStartM), 0.45, 1.0);
            }
        }
        else
        {
            // Exact CBF inward pullback combining barrier violation and outward velocity-arrest gain
            // (enforces h_dot + gamma*h >= 0 to stop extreme outward spins strictly inside the white line!).
            Out.InwardAimPullM = -EdgeSign * FMath::Clamp(ViolationM * 2.60 + OutwardVelMps * 0.45, 0.0, 2.85);
            Out.SteerFeedforwardFade = FMath::Clamp((ViolationM + OutwardVelMps * 0.12) / 0.45, 0.0, 1.0);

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
    const double SafeHalfW = (Input.RawHalfWidthM > 1.0 && Input.SafeHalfWidthM <= 0.0)
        ? FTourAILateralSafety::ComputeCornerSafeCorridorM(Input.RawHalfWidthM, Ego.HalfWidthM, Ego.SpeedMps, FMath::Abs(Input.UpcomingSignedCurvInvM), false)
        : Input.SafeHalfWidthM;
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
    const FTacticalCircuitGraph* ActiveTopo = (Input.TrackPreview && Input.TrackPreview->HasTopology())
        ? Input.TrackPreview->Topology : nullptr;
    const double Lap1FunnelEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, 85.0, 560.0);
    const double Lap1HairpinExitEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, 85.0, Lap1HairpinExitMaxProgressM);
    const bool bLap1ZipperFunnel = (Input.LapCount == 0)
        && (Input.TotalProgressM < Lap1FunnelEndM)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25)
        && ((Ego.StationM < Lap1FunnelEndM) || (Ego.StationM > TrackLenM * 0.85));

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
        Out.WinningPoly = C0Cand.Poly;
        Out.NextTickLatM = Input.PlannedLineLatM;
        Out.NextTickSlope = 0.0;
        Out.NextTickCurvInvM = 0.0;
        Out.bHasQuinticPoly = false;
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
        const double VPred = FMath::Clamp(Ego.SpeedMps + EstAccel * FMath::Min(RN.TimeS, 1.0) * 0.45, 8.0, 115.0);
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
    double ActiveTowStayW = 0.0;
    {
        FLatticeCandidate& C0Cand = Out.Candidates[int32(ELatticeCandidateId::NominalRacingLine)];
        double TargetLat = Input.PlannedLineLatM;
        EManeuverType Man = EManeuverType::Clear;
        double Blend = 1.8;
        bool bUseCL = false;
        int32 OppIdx = INDEX_NONE;

        const bool bJustPassedBehind = ClosestBehind
            && (BestBehindGapM < SafeRejoinRearGapM)
            && (Input.PrevHoldTimerS > 0.0)
            && (Input.PrevChosenPassSign != 0)
            && (Input.PrevTargetCarIndex == ClosestBehind->CarIndex);
        double C0TowStayBonus = 0.0;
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
        else if (ClosestAhead && AheadPred && !bInLaunchCorridor)
        {
            // Real slingshot straight-line tow-stay tactical term J_tactical(C0) (Item 351 AI 4.2 Wave 2):
            // Hold wake core tightly down to 5.2 m on long straights, then smoothly ramp C0TowStayBonus to 0.0
            // over 15 m once entering DistToBrakeM <= PullOutDistBeforeBrakeM + 35 m OR (gap <= 5.5 m && Closing >= 1.2 m/s)
            // so C1/C2 slingshots cleanly out of the wake right into the braking zone!
            const double DistToBrakeC0 = C0 ? C0->DistToBrakeM : 140.0;
            const double PullOutDistM = Horizon.PullOutDistBeforeBrakeM;
            const double ClosingC0Mps = Ego.SpeedMps - ClosestAhead->SpeedMps;
            const bool bCommittedToAhead = (Input.PrevAttackCommitTimerS > 0.0)
                && (Input.PrevCommittedTargetId == ClosestAhead->CarIndex)
                && (Input.PrevCommittedPassSign != 0);
            const double PullOutRampEndM = PullOutDistM + TowStayWindowLeadM;
            const double PullOutRampStartM = PullOutRampEndM - TowStayWindowRampM;
            const double StraightBeforePullOutW = Input.bHasTrackSamples
                ? (SmoothStepRange(PullOutRampStartM, PullOutRampEndM, DistToBrakeC0)
                    * (1.0 - SmoothStepRange(0.0020, 0.0040, Input.NearCurvAbs)))
                : 0.0;
            const double GapTowStayW = SmoothStepRange(TowStayMinGapM - 1.0, TowStayMinGapM + TowStayGapRampM, BestAheadGapM);
            const double CloseRangeW = 1.0 - SmoothStepRange(TowStayFastCloseGapM, TowStayFastCloseGapM + TowStayGapRampM, BestAheadGapM);
            const double FastCloseW = SmoothStepRange(TowStayFastCloseMps - TowStayFastCloseFadeMps, TowStayFastCloseMps, ClosingC0Mps);
            const double NotSlingshotReleaseW = 1.0 - CloseRangeW * FastCloseW;
            const double NotHugeClosingW = 1.0 - SmoothStepRange(TowStayHugeClosingStartMps, TowStayHugeClosingEndMps, ClosingC0Mps);
            const double PotentialTowDraft = FTourAISpatialField::ComputeWakeFactor(
                BestAheadGapM, 0.0, Ego.SpeedMps, ClosestAhead->HalfWidthM);
            const double TowStayW = bCommittedToAhead
                ? 0.0
                : (StraightBeforePullOutW * GapTowStayW * NotSlingshotReleaseW * NotHugeClosingW);
            ActiveTowStayW = TowStayW;
            C0TowStayBonus = -TowStayBonusWeight * PotentialTowDraft * TowStayW;

            if (TowStayW > 0.35 && PotentialTowDraft >= 0.10
                && AheadPred->FilteredAccelMps2 > -1.2 && Input.NearCurvAbs < 0.0025)
            {
                Man = EManeuverType::Drafting;
                TargetLat = FMath::Clamp(ClosestAhead->LateralM, -SafeHalfW, SafeHalfW);
                Blend = 2.4;
                OppIdx = ClosestAhead->CarIndex;
            }
            else if (BestAheadGapM < 45.0)
            {
                Man = EManeuverType::Drafting;
                OppIdx = ClosestAhead->CarIndex;
            }
        }

        C0Cand.Maneuver = Man;
        C0Cand.LaneSlot = ELaneSlot::None;
        C0Cand.TargetTrackLatM = TargetLat;
        C0Cand.BlendRateMps = Blend;
        C0Cand.PrimaryOpponentIndex = OppIdx;
        C0Cand.bUseCenterlineLat = bUseCL;
        C0Cand.bValid = true;
        C0Cand.CostIntent = C0TowStayBonus;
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
        const double CornerExtraClearM = (AbsUpcomingKSide > 0.012) ? SideBySideHairpinExtraClearM
            : ((AbsUpcomingKSide > 0.0055) ? SideBySideCornerExtraClearM : 0.0);
        const double PhaseExtraClearM = FMath::Max(Horizon.SideBySideExtraClearanceM, bLap1ZipperFunnel ? 0.22 : 0.0);
        const double HumanSideCushionM = ClosestSide->bIsHuman ? HumanDoorSafetyCushionM : 0.0;
        const double DoorBufferM = FMath::Max(0.82, Input.SideBySideClearanceM * 0.92) + CornerExtraClearM + PhaseExtraClearM + HumanSideCushionM;
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + DoorBufferM;
        const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);

        ELaneSlot AssignedSlot = FrenetDetail::ClassifySlot(
            Ego.LateralM, ClosestSide->LateralM, InsideSign,
            ClosestLeftSide != nullptr, ClosestRightSide != nullptr);

        double ParallelLat = Input.PlannedLineLatM;
        double ActiveLatStopPadM = 0.0;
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
            // Physical lateral closing-velocity stopping-distance door buffer (Item 329 Wave 4C + Item 350 AI 4.2 Wave 1):
            // Active during post-launch cornering (TotalProgressM >= 450 m && |K| >= 0.0045) AND universally on
            // straights & corner exits once past standing-start grid (TotalProgressM >= 260 m && bLongitudinalOverlapNow
            // && SideClosingLatMps > 0.45 m/s, e.g. Spa L3 La Source exit); strictly 0.000 m when running parallel!
            const bool bOverlapSideNow = (Field.ClosestSideIdx != INDEX_NONE)
                && Field.Neighbors[Field.ClosestSideIdx].bLongitudinalOverlapNow;
            const double SideLatVelMps = bOverlapSideNow
                ? Field.Neighbors[Field.ClosestSideIdx].LateralVelMps : 0.0;
            const double RawSideClosingLatMps = bOverlapSideNow
                ? FMath::Max(0.0, bOtherOnLeft ? (SideLatVelMps - Ego.LateralVelMps) : (Ego.LateralVelMps - SideLatVelMps))
                : 0.0;
            const double MaxCornerKNow = FMath::Max(AbsUpcomingKSide, Input.NearCurvAbs);
            const bool bCornerSideSwipeRisk = bOverlapSideNow
                && (Input.TotalProgressM >= CornerSideSwipeMinProgressM)
                && (Ego.SpeedMps >= CornerSideSwipeMinSpeedMps)
                && (MaxCornerKNow >= CornerSideSwipeMinCurvInvM)
                && (MaxCornerKNow < CornerSideSwipeMaxCurvInvM);
            const bool bUniversalConvergenceRisk = bOverlapSideNow
                && (Input.TotalProgressM >= SideBySideConvergenceMinProgressM)
                && (RawSideClosingLatMps > SideBySideConvergenceMinClosingMps);
            const double SideClosingLatMps = (bCornerSideSwipeRisk || bUniversalConvergenceRisk)
                ? RawSideClosingLatMps : 0.0;
            const double LatStopPadM = (SideClosingLatMps > 0.0)
                ? FMath::Clamp(
                    (SideClosingLatMps * SideClosingLatMps) / (2.0 * SideBySideLatDecelMps2)
                    + SideBySideClosingTimeS * SideClosingLatMps,
                    0.0, SideBySideMaxClosingPadM)
                : 0.0;
            ActiveLatStopPadM = LatStopPadM;
            const double DynMinLatSpacingM = MinLatSpacingM + LatStopPadM;
            ParallelLat = bOtherOnLeft
                ? FMath::Max(Input.PlannedLineLatM, ClosestSide->LateralM + DynMinLatSpacingM)
                : FMath::Min(Input.PlannedLineLatM, ClosestSide->LateralM - DynMinLatSpacingM);
            // Wave 4C + AI 4.2 Wave 1: Tight-hairpin 2-wide/3-wide safe outer asphalt inset:
            // - Lap 1 La Source exit retains 0.90 m inset (Lap1HairpinOuterInsetM) past 180 m launch grid.
            // - ALL laps on tight hairpins (|K| >= 0.0135 || MinApex <= 25.0 m/s within 110 m entry window)
            //   apply HairpinOuterInsetM = 0.78 m on the outside of the bend, protecting Village, The Loop,
            //   Suzuka Hairpin, and Lap 2+ Rivage while keeping standing-start grid (< 180 m) & fast sweepers untouched!
            const bool bTightHairpinZone = (C0 && C0->MinApexSpeedMps <= Lap1TightHairpinMaxApexMps)
                || (Input.TotalProgressM >= Lap1HairpinExitMinProgressM
                    && Input.TotalProgressM < Lap1HairpinExitEndM
                    && Ego.SpeedMps <= Lap1HairpinExitMaxSpeedMps
                    && (Horizon.bTightHairpinAhead || Input.NearCurvAbs >= Lap1HairpinExitMinCurvInvM));
            const bool bOnHairpinOutside = (AssignedSlot == ELaneSlot::Outside)
                || (InsideSign != 0 && ParallelLat * InsideSign < 0.0);
            const bool bLap1HairpinInset = bLap1HairpinSurvival && bTightHairpinZone
                && (Input.TotalProgressM >= Lap1HairpinExitMinProgressM || bOnHairpinOutside);
            const bool bAllLapTightHairpin = (Input.TotalProgressM >= Lap1HairpinExitMinProgressM)
                && ((MaxCornerKNow >= TightHairpinInsetMinCurvInvM)
                    || (C0 && C0->bValid && C0->MinApexSpeedMps <= TightHairpinInsetMaxApexMps
                        && C0->DistToEntryM <= TightHairpinInsetMaxDistM));
            const double ActiveHairpinInsetM = bLap1HairpinInset
                ? Lap1HairpinOuterInsetM
                : ((bAllLapTightHairpin && bOnHairpinOutside) ? HairpinOuterInsetM : 0.0);
            const double RawParBoundM = (ActiveHairpinInsetM > 0.0)
                ? FMath::Max(1.5, SafeHalfW - ActiveHairpinInsetM) : SafeHalfW;
            // Never let the outer-asphalt inset shove Ego laterally INTO an overlapped rival's door:
            // preserve at least CombW + TwoWideCleanDoorPadM (capped at SafeHalfW) on the rival-facing side.
            const double MinDoorClearSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + TwoWideCleanDoorPadM;
            if (bOtherOnLeft)
            {
                const double EffUpperM = FMath::Min(SafeHalfW, FMath::Max(RawParBoundM, ClosestSide->LateralM + MinDoorClearSpacingM));
                ParallelLat = FMath::Clamp(ParallelLat, -RawParBoundM, EffUpperM);
            }
            else
            {
                const double EffLowerM = FMath::Max(-SafeHalfW, FMath::Min(-RawParBoundM, ClosestSide->LateralM - MinDoorClearSpacingM));
                ParallelLat = FMath::Clamp(ParallelLat, EffLowerM, RawParBoundM);
            }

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

        // Mask C0 if C0 would steer into the overlapped side rival (including dynamic closing stopping-distance pad)!
        const double C0DistToSide = FMath::Abs(Out.Candidates[0].TargetTrackLatM - ClosestSide->LateralM);
        if (C0DistToSide < Ego.HalfWidthM + ClosestSide->HalfWidthM + FiaMandatoryDoorMarginM + ActiveLatStopPadM)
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
    // Item 328 Wave 3: Retire the 7-layer boolean pre-gate gauntlet!
    // Boolean validity Cand.bValid checks ONLY 3 physical/FIA hard constraints:
    //   1. Track-boundary feasibility over immediate 1.50 s curved-road quintic transition ([-SafeHalfW, +SafeHalfW])
    //   2. Immediate non-collision clearance against non-target cars over 1.50 s (DoorGap >= 0.45 m, MinTtcS >= 1.15 s)
    //   3. Hard FIA / Sweeper safety (!bHighSpeedSweeper, no 3-wide squeeze into narrow corners RoadWidth < 3*W_car + 2.4 m).
    // All former tactical pre-gates (bHasAttackUrgency, bStayInTowBeforePullOut, bCanO1/O2/O3,
    // bTightHairpin, bLap1HairpinLockout) are replaced by continuous physical terms inside J(T)!
    if (!bActiveLaunchZipper && !ClosestSide && ClosestAhead && AheadPred
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        const double Dn = ClosestAhead->LateralM - Ego.LateralM;
        const double AbsDn = FMath::Abs(Dn);
        const double CombinedHalfW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
        const bool bAheadIsHuman = ClosestAhead->bIsHuman || AheadPred->bIsHuman;
        const double HumanDoorPadM = bAheadIsHuman ? HumanDoorSafetyCushionM : 0.0;
        const double PhaseDoorMarginM = ((Horizon.RacePhase == ERacePhase::Lap1Survival)
            ? FMath::Max(Lap1DoorClearanceMarginM, Input.SideBySideClearanceM * 0.90)
            : FMath::Max(0.85, Input.SideBySideClearanceM * 0.90)) + HumanDoorPadM;
        const double MinLatSpacingM = CombinedHalfW + PhaseDoorMarginM;
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double AheadAccelClamped = FMath::Clamp(AheadPred->FilteredAccelMps2, -16.0, 10.0);
        const bool bAheadBraking = (AheadAccelClamped < -1.2);
        const double AttackTierScale = (Input.DifficultyTier >= 2) ? 1.0
            : ((Input.DifficultyTier == 1) ? MediumAttackUtilityScale : LowAttackUtilityScale);
        const double AttackTierPen = (Input.DifficultyTier >= 2) ? 0.0
            : ((Input.DifficultyTier == 1) ? MediumAttackCostPenalty : LowAttackCostPenalty);

        const double C0PassScore = C0 ? C0->OvertakeScore : 0.65;
        const double C0ExitScore = C0 ? C0->ExitLeverageScore : 0.30;
        const double C0Handover = C0 ? C0->OutsideHandoverScore : 0.0;
        const double DistToBrakeM = C0 ? C0->DistToBrakeM : 120.0;
        const double DistToEntryM = C0 ? C0->DistToEntryM : 150.0;
        const double DistToApexM = C0 ? C0->DistToApexM : 180.0;
        const double MinRoadW = C0 ? C0->MinRoadWidthM : (Input.RawHalfWidthM * 2.0);

        // Hard Constraint #3: Sweeper / Crest commitment, high-G corner turn-in safety & narrow-corner 3-wide prevention.
        // Prevents initiating a FRESH (!bAttackCommitted) off-line pull-out right into the turn-in of a
        // 130-235 kph high-G aero corner (Maggotts, Degner 1, Eau Rouge, Pouhon, 130R) across the full 95 m
        // pull-out transition while keeping 100% of genuine braking zones (< 130 kph apex) wide open!
        const bool bHighGAeroSweeperEntry = C0
            && (C0->DistToEntryM <= HighGAeroSweeperDistM)
            && (C0->PeakAeroLatG >= HighGCornerEntryLatG)
            && (C0->MinApexSpeedMps >= HighGAeroSweeperMinApexMps);
        const bool bHighGCornerEntryGuard = Input.bHasTrackSamples
            && (Ego.SpeedMps > HighGCornerEntryMinSpeedMps)
            && ((Input.NearCurvAbs >= HighGCornerEntryCurvInvM)
                || (C0 && C0->DistToEntryM <= HighGCornerEntryDistM && C0->PeakAeroLatG >= HighGCornerEntryLatG)
                || bHighGAeroSweeperEntry);
        const bool bHardSweeperBlock = Horizon.bHighSpeedSweeperAhead;
        const bool bHardNarrow3Wide = Field.bHas3WideThreat
            && (MinRoadW < 3.0 * (2.0 * Ego.HalfWidthM) + ThreeWideNarrowCornerPadM);
        const bool bInDeadlockCooldown = (LatticeMem.DeadlockYieldTimerS > 0.0)
            && (LatticeMem.DeadlockYieldRivalIndex == ClosestAhead->CarIndex);

        // Stateful Attack Commitment Latch (Item 328 Wave 3):
        // Active when AttackCommitTimerS > 0 on this target (or legacy HoldTimerS still running).
        const bool bAttackCommitted = (Input.PrevAttackCommitTimerS > 0.0)
            && (Input.PrevCommittedTargetId == ClosestAhead->CarIndex)
            && (Input.PrevCommittedPassSign != 0)
            && !bHardSweeperBlock
            && (BestAheadGapM <= AttackCommitMaxGapM + 4.0);
        const int32 CommittedSign = bAttackCommitted ? Input.PrevCommittedPassSign : 0;

        // Graceful Turn-In Abort: ONLY if still clearly behind at true turn-in (DistToApexM <= 18 m && gap > 3.4 m),
        // smoothly yield longitudinally on Ego's EXISTING side (NO cross-track swerve!) and transition to C7 exit switchback.
        // P1-06: Trigger 6.0 m earlier when a Human target has clearly begun turning in (LateralVelMps * InsideSign > 0.6 m/s).
        const bool bHumanTurningIn = bAheadIsHuman && (InsideSign != 0)
            && ((AheadPred->LateralVelMps * double(InsideSign)) > HumanTurnInLatVelThreshMps);
        const double EffectiveGracefulAbortDistM = AttackGracefulAbortDistM
            + (bHumanTurningIn ? HumanTurnInEarlyAbortDistM : 0.0);
        const bool bGracefulAbortNow = bAttackCommitted
            && Input.bHasTrackSamples
            && (DistToApexM <= EffectiveGracefulAbortDistM)
            && (BestAheadGapM > AttackGracefulAbortGapM);
        const bool bHoldApexParallelNow = bAttackCommitted
            && !bGracefulAbortNow
            && (BestAheadGapM <= AttackHoldOverlapGapM || DistToApexM > AttackHoldTurnInDistM);

        // Hard Constraints #1 & #2: Curved-road 1.50 s transition feasibility & non-target clearance.
        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        const bool bLeftInBounds = (LeftLaneLat >= -SafeHalfW);
        const bool bRightInBounds = (RightLaneLat <= SafeHalfW);
        const bool bRearLeftClose = (Field.ClosestRearLeftIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < CandidateRearQuarterGuardM);
        const bool bRearRightClose = (Field.ClosestRearRightIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < CandidateRearQuarterGuardM);
        const bool bPhysicalPullOutRoom = bAttackCommitted
            || (AbsDn >= CombinedHalfW + 0.25)
            || (BestAheadGapM >= 1.8);

        bool bLeftOpen = false;
        bool bRightOpen = false;
        if (!bHardSweeperBlock && !bHardNarrow3Wide && !bInDeadlockCooldown
            && (bAttackCommitted || !bHighGCornerEntryGuard)
            && bPhysicalPullOutRoom && (BestAheadGapM <= AttackEvalMaxGapM) && Input.TrackPreview)
        {
            if (bLeftInBounds && !bRearLeftClose)
            {
                const FCandidateLaneSafety SafeL = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LeftLaneLat, 3.2,
                    CandidateMinDoorClearanceM, ClosestAhead->CarIndex, CandidateFeasibilityHorizonS);
                bLeftOpen = SafeL.bCorridorOpen && (SafeL.MinTtcS >= CandidateMinNonTargetTtcS);
            }
            if (bRightInBounds && !bRearRightClose)
            {
                const FCandidateLaneSafety SafeR = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RightLaneLat, 3.2,
                    CandidateMinDoorClearanceM, ClosestAhead->CarIndex, CandidateFeasibilityHorizonS);
                bRightOpen = SafeR.bCorridorOpen && (SafeR.MinTtcS >= CandidateMinNonTargetTtcS);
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

        // Smooth continuous proximity, speed/draft urgency & corner costs (replacing all binary pre-gates).
        // Never subsidizes off-line pull-outs mid-corner (Maggotts/Esses/Loop/Dunlop) or far behind (> 24 m)!
        const double ProxW = 1.0 - SmoothStepRange(12.0, AttackEvalMaxGapM, BestAheadGapM);
        const double SpeedUrgency = SmoothStepRange(-0.40, 1.25,
            ClosingMps + 0.90 * ComputedAeroDraft + (bAheadBraking ? 0.65 : 0.0)
            + (Horizon.bLeadDefendingInside ? 0.45 : 0.0));
        // Continuous physical mid-corner & non-passing-zone initiation costs (zero on straights / real braking zones,
        // skipped when already committed before turn-in or in synthetic preview-less tests!).
        const double MidCornerInitPen = (bAttackCommitted || !Input.bHasTrackSamples)
            ? 0.0
            : (SmoothStepRange(MidCornerInitCurvOnsetInvM, MidCornerInitCurvFullInvM, Input.NearCurvAbs) * MidCornerInitCostWeight
                + SmoothStepRange(0.0085, 0.0155, Input.MidCurvAbs) * MidCornerMidCurvCostWeight);
        const double LowPassZonePen = (bAttackCommitted || !Input.bHasTrackSamples)
            ? 0.0
            : ((1.0 - SmoothStepRange(0.18, 0.45, C0PassScore)) * LowPassZoneCostWeight);
        // Smooth hairpin & Lap 1 survival cost (non-binary: still allows genuine overtakes when J_time wins,
        // while naturally keeping Lap 1 braking traffic like La Source P8 from lunging into braking P7!).
        const double HairpinCurvW = SmoothStepRange(0.0145, 0.0220, Input.MidCurvAbs);
        const double Lap1BrkLungePen = (bLap1HairpinSurvival && bAheadBraking && Ego.AccelMps2 < -2.5 && BestAheadGapM > 1.0)
            ? 1.65 : 0.0;
        const double HairpinSoftPen = HairpinCurvW * (bLap1HairpinSurvival ? HairpinSoftPenLap1 : HairpinSoftPenPostLap1)
            + Lap1BrkLungePen + MidCornerInitPen + LowPassZonePen;
        const double LateNoOverlapPen = (!bAttackCommitted && Input.bHasTrackSamples
            && DistToApexM <= EffectiveGracefulAbortDistM && BestAheadGapM > AttackGracefulAbortGapM)
            ? 1.25 : 0.0;

        // Active O5 Dummy Feint continuation or instant snap to unguarded outside!
        const bool bFeintContinuation = !bHardSweeperBlock && !bHardNarrow3Wide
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
        else if (bGracefulAbortNow)
        {
            // Graceful Same-Side Turn-In Abort -> Exit Switchback (C7) on Ego's EXISTING side!
            // Pulls strictly inside safe corner bound (never pins Ego onto outside grass!) with zero cross-track snap!
            const double SameSideBound = FMath::Max(1.5, SafeHalfW - 0.90);
            const double SameSideHoldLat = FMath::Clamp(Ego.LateralM, -SameSideBound, SameSideBound);
            FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
            C7.Maneuver = EManeuverType::OverUnderCutback;
            C7.LaneSlot = (CommittedSign == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
            C7.TargetTrackLatM = SameSideHoldLat;
            C7.BlendRateMps = 1.6;
            C7.PassSign = (InsideSign != 0) ? InsideSign : CommittedSign;
            C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            C7.bUseCenterlineLat = true;
            C7.bCutbackSetupCap = true;
            C7.bValid = true;
            C7.CostIntent = -1.25; // Decisively prevents cross-track C0 snap-back!
            C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, SameSideHoldLat, 0.0, BaseTransLenM);
            Out.bGracefulTurnInAbort = true;
        }
        else if (!bHardSweeperBlock && !bHardNarrow3Wide && !bInDeadlockCooldown
            && (bLeftOpen || bRightOpen))
        {
            const double MaxPassK = FMath::Max(Input.MidCurvAbs, Input.NearCurvAbs);
            const double CornerEdgeInsetM = SmoothStepRange(0.0035, 0.0120, MaxPassK) * CornerPassEdgeExtraInsetM;
            const double PassBound = FMath::Max(1.5, SafeHalfW - CornerEdgeInsetM);
            const double TowStayPullOutGate = 1.0 - ActiveTowStayW * TowStayAttackSuppressScale;
            const double ActiveGainGate = ProxW * FMath::Max(0.20, SpeedUrgency) * TowStayPullOutGate;

            // --- C1: InsideAttack (O5 DummyFeint / O1 SlipstreamInside / O2 LateBrakeDive) ---
            if (bInsideOpen)
            {
                const int32 SignIn = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
                const double LatIn = FMath::Clamp((SignIn > 0) ? RightLaneLat : LeftLaneLat, -PassBound, PassBound);

                const bool bCanFeint = (InsideSign != 0) && bOutsideOpen
                    && (Input.DummyFeintsUsedThisStraight == 0)
                    && !bAttackCommitted
                    && !bAheadBraking
                    && (Input.NearCurvAbs < 0.0028)
                    && (DistToBrakeM >= 125.0 && DistToBrakeM <= 235.0)
                    && (BestAheadGapM >= 7.0 && BestAheadGapM <= 22.0)
                    && (C0PassScore >= 0.40)
                    && (Horizon.RacePhase != ERacePhase::Lap1Survival)
                    && (ClosingMps > 0.25 || ComputedAeroDraft >= 0.14);

                FLatticeCandidate& C1 = Out.Candidates[int32(ELatticeCandidateId::InsideAttack)];
                if (bCanFeint)
                {
                    C1.Maneuver = EManeuverType::DummyFeint;
                    C1.TargetTrackLatM = FMath::Clamp(ClosestAhead->LateralM + InsideSign * 1.30, -SafeHalfW, SafeHalfW);
                    C1.BlendRateMps = 2.8;
                    C1.PassSign = InsideSign;
                    C1.bUseCenterlineLat = false;
                    C1.CostIntent = -(1.68 + 0.35 * C0PassScore + 0.25 * ComputedAeroDraft);
                }
                else
                {
                    const bool bLateBrakePhase = bAheadBraking
                        || (Ego.AccelMps2 < -1.5)
                        || (DistToBrakeM <= 45.0 && BestAheadGapM <= 14.5 && Ego.AccelMps2 < 0.2);
                    C1.Maneuver = bLateBrakePhase
                        ? EManeuverType::InsideLateBrakeDive
                        : EManeuverType::SlipstreamLatePullInside;
                    C1.TargetTrackLatM = LatIn;
                    C1.BlendRateMps = bLateBrakePhase ? 3.5 : 3.4;
                    C1.PassSign = SignIn;
                    C1.bUseCenterlineLat = true;

                    const double AlreadyOnInsideBonus = ((Ego.LateralM - ClosestAhead->LateralM) * SignIn > 0.50) ? 0.30 : 0.0;
                    const double DefBlockPen = Horizon.bLeadDefendingInside ? 0.45 : 0.0;
                    const double CommitBonus = (bHoldApexParallelNow && CommittedSign == SignIn) ? AttackCommitCostBonus : 0.0;
                    const double BaseUtility = AttackTierScale * (ActiveGainGate * (0.72 + 0.36 * C0PassScore + 0.32 * ComputedAeroDraft
                        + 0.24 * Input.InsideDiveBias + (bLateBrakePhase ? BrakeDiveBonus : 0.0) + BoldBonus * 0.85)
                        + AlreadyOnInsideBonus * ProxW);
                    C1.CostIntent = -(BaseUtility - HairpinSoftPen - LateNoOverlapPen - DefBlockPen - AttackTierPen) + CommitBonus;
                }
                C1.LaneSlot = ELaneSlot::Inside;
                C1.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C1.bValid = true;
                C1.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C1.TargetTrackLatM, 0.0, PassTransLenM);
            }

            // --- C2: OutsideSweep (O3 OutsideSweepMomentum) ---
            if (bOutsideOpen)
            {
                const int32 SignO3 = (InsideSign != 0) ? OutsideSign : (bLeftOpen ? -1 : +1);
                const double RawLatO3 = (SignO3 > 0) ? RightLaneLat : LeftLaneLat;
                const double OutBound = FMath::Max(1.5, PassBound - 0.15);
                const double HandoverBonus = Horizon.bOppositeSignLinkedHandover ? (0.98 * C0Handover) : 0.0;
                const double DefCoverBonus = Horizon.bLeadDefendingInside ? 0.62 : 0.0;
                const double BiasBonus = 0.42 * (-Input.InsideDiveBias) + 0.24 * FMath::Max(0.0, -LineStyleVU);
                const double AlreadyOutBonus = ((Ego.LateralM - ClosestAhead->LateralM) * SignO3 > 0.50) ? 0.22 : 0.0;
                const double TightSingleApexPen = (!Horizon.bLeadDefendingInside && !Horizon.bOppositeSignLinkedHandover
                    && C0 && C0->MinApexSpeedMps < 27.0 && DistToApexM < 85.0) ? 0.42 : 0.0;
                const double CommitBonus = (bHoldApexParallelNow && CommittedSign == SignO3) ? AttackCommitCostBonus : 0.0;

                const double BaseUtility = AttackTierScale * (ActiveGainGate * (0.62 + 0.30 * C0PassScore + 0.26 * ComputedAeroDraft
                    + HandoverBonus + DefCoverBonus + BiasBonus + BoldBonus * 0.65)
                    + AlreadyOutBonus * ProxW);

                FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                C2.Maneuver = EManeuverType::OutsideSweepMomentum;
                C2.LaneSlot = ELaneSlot::Outside;
                C2.TargetTrackLatM = FMath::Clamp(RawLatO3, -OutBound, OutBound);
                C2.BlendRateMps = 3.3;
                C2.PassSign = SignO3;
                C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C2.bUseCenterlineLat = true;
                C2.bValid = true;
                C2.CostIntent = -(BaseUtility - HairpinSoftPen - LateNoOverlapPen - TightSingleApexPen - AttackTierPen) + CommitBonus;
                C2.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C2.TargetTrackLatM, 0.0, PassTransLenM);
            }

            // --- C7: SwitchbackCutback (O4 OverUnderCutback) ---
            // Triggers strictly on genuine inside-defender counters or armed switchbacks (never randomly
            // swinging wide at normal un-defended corners!). When Horizon.bLeadDefendingInside is true
            // within gap <= 15 m & DistToEntryM <= 115 m, grant a decisive late-apex Over-Under utility
            // bonus and remove artificial setup capping so the attacker squares off and blasts past on exit!
            if ((InsideSign != 0) && !bLap1ZipperFunnel
                && (BestAheadGapM <= 18.0)
                && (DistToEntryM <= SwitchbackDefendMaxEntryDistM)
                && (Horizon.bLeadDefendingInside || Input.PrevSwitchbackArmedTimerS > 0.0))
            {
                const bool bSwitchbackExitPhase = (DistToApexM <= SwitchbackExitPhaseDistM);
                const bool bLeadDefendCounterWindow = Horizon.bLeadDefendingInside
                    && (BestAheadGapM <= SwitchbackDefendMaxGapM)
                    && (DistToEntryM <= SwitchbackDefendMaxEntryDistM);
                const double CutbackBound = FMath::Max(1.5, PassBound - 0.35);
                const int32 SignO4 = (bSwitchbackExitPhase && bInsideOpen) ? InsideSign : OutsideSign;
                const double WideSetupLat = bOutsideOpen
                    ? OutsideLaneLat
                    : (Input.PlannedLineLatM + OutsideSign * 0.95);
                const double LatO4 = bSwitchbackExitPhase
                    ? FMath::Clamp(bInsideOpen ? InsideLaneLat : (Input.PlannedLineLatM + InsideSign * 1.4), -CutbackBound, CutbackBound)
                    : FMath::Clamp(WideSetupLat, -CutbackBound, CutbackBound);
                const double VLineCutbackBonus = 0.28 * FMath::Max(0.0, LineStyleVU);
                const double HandoverYieldPen = Horizon.bOppositeSignLinkedHandover ? 0.55 : 0.0;
                const double DefendCounterBonus = bLeadDefendCounterWindow
                    ? SwitchbackDefendBonus : (Horizon.bLeadDefendingInside ? 0.62 : 0.0);
                const double UO4 = 0.32 * ProxW
                    + 0.72 * C0ExitScore
                    + DefendCounterBonus
                    + (Horizon.bPreferExitSetupOverDive ? 0.28 : 0.0)
                    + (Input.PrevSwitchbackArmedTimerS > 0.0 ? 0.30 : 0.0)
                    + VLineCutbackBonus
                    - HandoverYieldPen
                    - Lap1BrkLungePen;

                FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
                C7.Maneuver = EManeuverType::OverUnderCutback;
                C7.LaneSlot = (SignO4 == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
                C7.TargetTrackLatM = LatO4;
                C7.BlendRateMps = 2.8;
                C7.PassSign = SignO4;
                C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C7.bUseCenterlineLat = true;
                C7.bCutbackSetupCap = false;
                C7.bValid = true;
                C7.CostIntent = -UO4;
                C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, LatO4, 0.0, PassTransLenM);
            }
        }

        // --- C6: CleanAirWakeEscape ---
        // Guard against high-G corner turn-in & aero sweepers (Maggotts, Pouhon, 130R):
        // Wave 4's physical DirtyAirCornerSpeedScale smoothly trims cornering speed on C0
        // without pushing cars toward the outside grass or dropping curvature feedforward at 230 kph!
        if (Horizon.bDirtyAirEscapeActive && Input.TrackPreview && !bLap1HairpinSurvival
            && !bHighGCornerEntryGuard && !bHardSweeperBlock)
        {
            const double EscapeLat = FMath::Clamp(
                Input.PlannedLineLatM + Horizon.DirtyAirEscapeOffsetM, -SafeHalfW, SafeHalfW);
            const FCandidateLaneSafety EscapeSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, EscapeLat, 1.8, 0.75, INDEX_NONE, CandidateFeasibilityHorizonS);
            if (EscapeSafe.bCorridorOpen && EscapeSafe.MinTtcS >= 1.50)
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
    // P1-02 / P1-03 / P1-04: Strictly disabled during BlueFlagYield (lapped car / quali out-lap) and CooldownCruise!
    if (!bActiveLaunchZipper && !ClosestSide && ClosestBehind && InsideSign != 0
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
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
        // Wave 4C + Wave 2E: High-aero S-bend C5 defense initiation guard (Maggotts/Becketts, Pouhon, 130R, Ascari, Suzuka Esses):
        // Prevents leaders from INITIATING inside defense (<= 240 m before entry) into 180-285+ kph high-aero corners
        // (MinApexSpeedMps >= 36 m/s = 130 kph), while NEVER aborting an already-committed braking defense mid-zone!
        constexpr double DefenseHighAeroMinSpeedMps = 50.0; // m/s (180 kph)
        constexpr double DefenseHighAeroLatG        = 1.30; // g
        constexpr double DefenseHighAeroInitDistM   = 240.0;// m before corner entry (initiation guard)
        constexpr double DefenseHighAeroMinApexMps  = 36.0; // m/s (130 kph; excludes braking zones <= 115 kph)
        const bool bHighAeroSBendDefenseGuard = Input.bHasTrackSamples
            && (Ego.SpeedMps >= DefenseHighAeroMinSpeedMps)
            && C0 && (C0->DistToEntryM <= DefenseHighAeroInitDistM)
            && (C0->PeakAeroLatG >= DefenseHighAeroLatG)
            && (C0->MinApexSpeedMps >= DefenseHighAeroMinApexMps);

        // D3: ExitProtectionDefense & Smooth Inside-Apex Defense Blending (Item 328 Wave 3):
        // Instead of dropping C5 at DistToApex <= 28 m and snapping back across the track toward outside
        // PlannedLineLatM, blend C5 smoothly into an inside-apex cornering arc (BlendRate = 1.6 m/s)
        // from turn-in (DistToApex <= 32 m) through apex exit (DistToExit > 8 m), then unwind cleanly!
        // On tight hairpins/chicanes (bIsHairpinOrChicane), reserve geometric pure-pursuit chord clearance
        // inside CornerProtectBound so inside defense never chords across the inner kerb, and release
        // cleanly at apex on opposite-sign linked chicanes so the car threads the second half cleanly!
        const bool bTightChicaneDefense = C0 && C0->bIsHairpinOrChicane;
        const double CornerProtectBound = FMath::Max(1.5, SafeHalfW - 0.25);
        const double TightInsideApexCapM = bTightChicaneDefense
            ? FMath::Max(1.2, CornerProtectBound - 1.35)
            : (CornerProtectBound - 0.25);
        const double RawInsideApexLat = InsideSign * FMath::Min(
            TightInsideApexCapM,
            FMath::Max(bTightChicaneDefense ? FMath::Min(DefenseInsideApexOffsetM, TightInsideApexCapM) : DefenseInsideApexOffsetM,
                FMath::Abs(Ego.LateralM)));
        const double InsideApexLat = FMath::Clamp(RawInsideApexLat, -CornerProtectBound, CornerProtectBound);
        const bool bAlreadyOnInside = ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 0.85)
            || ((Ego.LateralM * InsideSign) >= 0.80)
            || (FMath::Abs(Ego.LateralM - InsideApexLat) < 1.35);
        const bool bHasCommittedDefense = (Input.DefendMovesUsedThisStraight >= 1)
            || (Input.PrevExitProtectTimerS > 0.0);
        const bool bLinkedChicaneRelease = bTightChicaneDefense && Horizon.bOppositeSignLinkedHandover
            && (DistToApexDef <= 22.0);

        // Smooth inside-apex turn-in & cornering arc for ANY committed inside defender (DistToApex <= 32 m -> DistToExit > 8 m).
        const bool bSmoothInsideApexBlend = !bRearQuarterThreat && !bBlockedAheadForDefend && !bLap1ZipperFunnel
            && !bLinkedChicaneRelease
            && C0 && bHasCommittedDefense && bAlreadyOnInside
            && (BestBehindGapM >= 3.5 && BestBehindGapM <= 28.0)
            && (DistToApexDef <= DefenseApexBlendStartDistM)
            && (DistToExitDef > DefenseApexReleaseExitDistM);
        const bool bCanD3 = !bRearQuarterThreat && !bBlockedAheadForDefend && !bLap1ZipperFunnel
            && !bLinkedChicaneRelease
            && BestBehindGapM >= 4.0 && BestBehindGapM < 20.0
            && C0 && (C0ExitScoreDef >= 0.42 || (C0BrakeEnergyDef >= 550.0 && Input.DefendMovesUsedThisStraight >= 1))
            && DistToEntryDef <= 75.0 && DistToExitDef > DefenseApexReleaseExitDistM
            && bHasCommittedDefense
            && (!bBrakingHardLock || bAlreadyOnInside);
        // FIA-Legal Straight-Line Braking Hold: while braking BEFORE turn-in (DistToApexDef > 32 m),
        // hold straight on the committed inside corridor (DeltaLat == 0.0 -> 100% FIA legal!),
        // handing off seamlessly into bSmoothInsideApexBlend at DistToApexDef <= 32 m with ZERO snap-back!
        const bool bHoldCommittedDefenseInBrake = bBrakingHardLock
            && !bRearQuarterThreat && !bLap1ZipperFunnel
            && (Input.DefendMovesUsedThisStraight >= 1)
            && ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 1.00)
            && (BestBehindGapM >= 3.5 && BestBehindGapM <= 28.0)
            && C0 && (DistToApexDef > DefenseApexBlendStartDistM) && (DistToBrakeDef <= 125.0);
        if (bSmoothInsideApexBlend)
        {
            const double ApexBlendW = 1.0 - SmoothStepRange(4.0, DefenseApexBlendStartDistM, DistToApexDef);
            const double BlendedApexLat = FMath::Clamp(
                FMath::Lerp(Ego.LateralM, InsideApexLat, FMath::Max(0.25, ApexBlendW)),
                -CornerProtectBound, CornerProtectBound);
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = EManeuverType::ExitProtectionDefense;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = BlendedApexLat;
            C5.BlendRateMps = DefenseApexBlendRateMps; // Smooth 1.6 m/s inside-apex arc, zero cross-track snap!
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(BlendedApexLat - Input.PlannedLineLatM);
            C5.bUseCenterlineLat = true;
            C5.bValid = true;
            C5.CostIntent = -1.20;
            C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, BlendedApexLat, 0.0, BaseTransLenM);
        }
        else if (bCanD3)
        {
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            C5.Maneuver = EManeuverType::ExitProtectionDefense;
            C5.LaneSlot = ELaneSlot::Inside;
            C5.TargetTrackLatM = bBrakingHardLock
                ? FMath::Clamp(Ego.LateralM, -CornerProtectBound, CornerProtectBound) : InsideApexLat;
            C5.BlendRateMps = bBrakingHardLock ? 0.0 : DefenseApexBlendRateMps;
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
            && !bHighAeroSBendDefenseGuard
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
                    const double DefenseTierScale = (Input.DifficultyTier >= 2) ? 1.0
                        : ((Input.DifficultyTier == 1) ? MediumDefenseAssertivenessScale : LowDefenseAssertivenessScale);
                    const double EffDefend = FMath::Clamp(BaseDefend * Horizon.DefenseAssertivenessScale * DefenseTierScale, 0.15, 1.0);
                    EManeuverType DefPlay = Input.PrevActiveManeuver;
                    double ShiftM = Input.PrevDefendShiftM;

                    if (Input.PrevDefendHoldTimerS <= 0.0)
                    {
                        // Full unmistakably visible inside defensive shift (2.5-4.0 m) crossing cleanly
                        // onto the inside half of the track while strictly leaving >= 1 car width outside!
                        // On tight hairpins/chicanes (bTightChicaneDefense), respect chord-safe InsideApexCapM
                        // so straight-line inside defense never puts inner wheels across the chicane kerb.
                        const double InsideAnchorCapM = bTightChicaneDefense
                            ? TightInsideApexCapM : FMath::Max(0.8, DefBound - 0.30);
                        const double InsideAnchorLat = InsideSign * InsideAnchorCapM;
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

            // (C) True Traffic-Blocked Time-Progress Speed V_free vs V_blocked (Item 328 Wave 3):
            // Compute unobstructed slipstream/pace speed V_free(s_k) = V_ego_plan + DeltaV_tow
            // (with displaced-arc curvature scaling in corners), then cap to V_blocked = min(V_free, V_lead)
            // whenever a candidate stays behind a slower/braking car (Ds < 32 m && AbsDn < CombW + 0.65 m)!
            const double Denom = FMath::Max(0.35, 1.0 - RN.SignedCurvInvM * LatK);
            const double EffK = FMath::Abs((RN.SignedCurvInvM + CurvLatK) / Denom);
            const double BaseK = FMath::Abs(RN.SignedCurvInvM);
            double NodeSpeedMps = RN.RefSpeedMps;
            if (BaseK > 0.0025 && EffK > BaseK * 1.03)
            {
                NodeSpeedMps *= FMath::Clamp(FMath::Sqrt(BaseK / EffK), 0.78, 1.0);
            }
            if (BaseK < 0.0035)
            {
                const double TowDecay = 1.0 - SmoothStepRange(1.2, 3.0, RN.TimeS);
                const bool bEarlyPullOutWakeLoss = !bIsNominalLine
                    && (Cand.Id == ELatticeCandidateId::InsideAttack || Cand.Id == ELatticeCandidateId::OutsideSweep)
                    && (ActiveTowStayW > 1.e-4);
                const double WakeRetainScale = bEarlyPullOutWakeLoss
                    ? (1.0 - ActiveTowStayW * TowStayPullOutWakeLossFrac) : 1.0;
                const double DeltaVTowMps = ComputedAeroDraft * SlipstreamFreeSpeedMaxGainMps * TowDecay * WakeRetainScale
                    + FMath::Clamp(Ego.SpeedMps - RN.RefSpeedMps, 0.0, 3.0) * (1.0 - SmoothStepRange(0.5, 2.5, RN.TimeS));
                NodeSpeedMps += DeltaVTowMps;
            }

            // (D) Multi-car predicted clearance & inline traffic blockage over FSpatialField rollout!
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

                // Inline blockage ahead slows blocked lane's traversal speed to V_blocked = min(V_free_tow, V_lead),
                // comparing against ego's potential tow-assisted free speed with 0.15 m/s threshold (Item 351 Wave 2)
                // so identical single-spec cars carrying slipstream generate genuine C0 blocking CostTime > 0!
                const double BlockRangeM = (BaseK < 0.0035) ? TrafficBlockLookaheadM : TrafficBlockCornerLookM;
                const bool bAheadInBlockBand = (DsAtK > CombLen * 0.4 && DsAtK < BlockRangeM)
                    || (Nb.InitialDsM > 0.0 && Nb.InitialBumperGapM < BlockRangeM
                        && DsAtK > -CombLen && DsAtK <= CombLen * 0.4);
                const bool bSwitchbackTargetCutUnder = (Cand.Id == ELatticeCandidateId::SwitchbackCutback)
                    && !Out.bGracefulTurnInAbort
                    && Horizon.bLeadDefendingInside
                    && (Nb.CarIndex == Cand.PrimaryOpponentIndex)
                    && (RN.TimeS >= SwitchbackExitGainStartTimeS);
                if (bAheadInBlockBand && !bSwitchbackTargetCutUnder && AbsDnK < CombW + TrafficBlockLatPadM
                    && Pt.SpeedMps < NodeSpeedMps - TrafficBlockSpeedThreshMps)
                {
                    const double BlockW = 1.0 - SmoothStepRange(CombW + 0.15, CombW + TrafficBlockLatPadM, AbsDnK);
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

            // Genuine C7 Over-Under switchback post-apex exit traction advantage over an inside defender
            // (Item 352 AI 4.2 Wave 3: reflects physical squared-off exit speed vs tighter inside arc).
            if (Cand.Id == ELatticeCandidateId::SwitchbackCutback
                && !Out.bGracefulTurnInAbort
                && Horizon.bLeadDefendingInside
                && (BestAheadGapM <= SwitchbackDefendMaxGapM)
                && (RN.TimeS >= SwitchbackExitGainStartTimeS))
            {
                const double ExitGainW = SmoothStepRange(SwitchbackExitGainStartTimeS, 2.0, RN.TimeS);
                NodeSpeedMps += SwitchbackExitSpeedGainMps * ExitGainW;
            }

            NodeSpeedMps = FMath::Max(6.0, NodeSpeedMps);
            TravelTimeS += StepDs / NodeSpeedMps;
            ExitSpeedMps = NodeSpeedMps;
        }

        // Braking-zone out-braking time gain DeltaT_brake for late-brakers in open passing lanes (C1/C2).
        // Inside the pull-out window with close gap <= 14 m ahead of a real braking zone (< 144 kph apex
        // or >= 350 J/kg braking energy), elevate out-braking gain up to 0.26 s (Item 351 Wave 2).
        const bool bRealBrakingZone = C0
            && (C0->MinApexSpeedMps < OutBrakeRealZoneMaxApexMps || C0->BrakingEnergyJPerKg >= OutBrakeRealZoneMinEnergyJ);
        if ((Cand.Id == ELatticeCandidateId::InsideAttack || Cand.Id == ELatticeCandidateId::OutsideSweep)
            && ClosestAhead && AheadPred && C0 && bRealBrakingZone && C0->DistToBrakeM <= 145.0 && C0->DistToBrakeM > -35.0)
        {
            const bool bLeadBrkNow = (AheadPred->FilteredAccelMps2 < -1.2);
            const bool bClosePullOutBrakeWindow = (BestAheadGapM <= OutBrakePullOutMaxGapM) && Horizon.bInPullOutWindow;
            const double EffMaxOutBrakeS = bClosePullOutBrakeWindow ? OutBrakeTimeGainMaxS : OutBrakeTimeGainBaseS;
            const double BrakeAdv = FMath::Clamp(
                (Input.DriverDNA.BrakeAggression - 0.55) * 1.4
                + (bLeadBrkNow ? 0.35 : 0.0)
                + (bClosePullOutBrakeWindow ? OutBrakePullOutBaseAdv : 0.0), 0.0, 1.0);
            const double GapGainW = 1.0 - SmoothStepRange(15.0, 30.0, BestAheadGapM);
            const double DeltaTBrakeS = EffMaxOutBrakeS * BrakeAdv * GapGainW;
            TravelTimeS = FMath::Max(0.1, TravelTimeS - DeltaTBrakeS);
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

    // Normalize CostTime as seconds lost over the 3.0 s horizon (so +0.18 s gain * WeightTimeProgress 2.40 = +0.432)
    // and pick minimum J(T).
    int32 BestIdx = int32(ELatticeCandidateId::HoldCurrentCorridor);
    double BestCost = 1.e12;

    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;

        Cand.CostTime = FMath::Clamp(Cand.HorizonTimeS - MinHorizonTimeS, 0.0, 2.0);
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
    Out.WinningPoly = Win.Poly;
    Out.NextTickLatM = Win.Poly.EvalPos(StepDsM);
    Out.NextTickSlope = Win.Poly.EvalSlope(StepDsM);
    Out.NextTickCurvInvM = FMath::Clamp(Win.Poly.EvalCurv(StepDsM), -0.020, 0.020);
    // Expose active C^2 quintic polynomial directly for execution whenever running a non-nominal
    // corridor/maneuver or smoothly transitioning back onto C0 from off-line (strictly false on
    // clean-air zero-offset C0 so solo lap times remain bit-identical).
    Out.bHasQuinticPoly = Win.bUseCenterlineLat
        || (Win.Id != ELatticeCandidateId::NominalRacingLine)
        || (FMath::Abs(Ego.LateralM - Input.PlannedLineLatM) > 0.08);
    Out.BlendRateMps = Win.BlendRateMps;
    Out.UtilityScore = -Win.CostIntent;
    Out.DefendShiftAppliedM = Win.DefendShiftAppliedM;
    Out.PassSign = Win.PassSign;
    Out.PrimaryOpponentIndex = Win.PrimaryOpponentIndex;
    Out.bUseCenterlineLat = Win.bUseCenterlineLat;
    Out.bCutbackSetupCap = Win.bCutbackSetupCap;
    Out.bCommittedHold = (Input.PrevAttackCommitTimerS > 0.0)
        && !Out.bGracefulTurnInAbort
        && (Win.Id == ELatticeCandidateId::InsideAttack || Win.Id == ELatticeCandidateId::OutsideSweep)
        && (Win.PassSign == Input.PrevCommittedPassSign);
    Out.bActive = (Win.Id != ELatticeCandidateId::NominalRacingLine)
        || (Win.Maneuver != EManeuverType::Clear);

    LatticeMem.LastWinner = Win.Id;
    LatticeMem.LastLatCurvInvM = Out.NextTickCurvInvM;
    return Out;
}
}
