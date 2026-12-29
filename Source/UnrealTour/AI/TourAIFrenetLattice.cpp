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
        return (((TrackLatM - RivalLatM) * InsideSign) > 0.0) ? ELaneSlot::Inside : ELaneSlot::Outside;
    }

    struct FHorizonRoadNode
    {
        double TimeS = 0.0;
        double DsM = 0.0;
        double StationM = 0.0;
        double RefSpeedMps = PhysConst.DefaultRefSpeedMps;
        double SignedCurvInvM = 0.0;
        double PlanLatM = 0.0;
        double HalfWidthM = PhysConst.DefaultTrackHalfWidthM;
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
    const double D2 = -2.0 * C2;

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
    return (C1 + X * (2.0 * C2 + X * (3.0 * C3 + X * (4.0 * C4 + X * 5.0 * C5)))) / LengthM;
}

double FQuinticLateralPoly::EvalCurv(double DsM) const
{
    if (DsM <= 0.0) return (2.0 * C2) / (LengthM * LengthM);
    if (DsM >= LengthM) return 0.0;
    const double X = DsM / LengthM;
    return (2.0 * C2 + X * (6.0 * C3 + X * (12.0 * C4 + X * 20.0 * C5))) / (LengthM * LengthM);
}

double FQuinticLateralPoly::EvalThirdDeriv(double DsM) const
{
    if (DsM < 0.0 || DsM >= LengthM) return 0.0;
    const double X = DsM / LengthM;
    return (6.0 * C3 + X * (24.0 * C4 + X * 60.0 * C5)) / (LengthM * LengthM * LengthM);
}

// =============================================================================
// FTourAISafetyCBF — Planning-Layer Non-Bypassable CBF with Reciprocal Half-Planes
// =============================================================================

double FTourAISafetyCBF::ComputeTrackBoundaryBarrier(
    double CenterLatM, double LatVelMps,
    double TrackHalfWidthM, double CarHalfWidthM,
    double MarginM, double AvailLatAccelMps2)
{
    const double SafeLimitM = FMath::Max(0.5, TrackHalfWidthM - CarHalfWidthM - MarginM);
    const double OutwardVelMps = FMath::Max(0.0, ((CenterLatM >= 0.0) ? +1.0 : -1.0) * LatVelMps);
    const double SafeAy = FMath::Max(4.0, AvailLatAccelMps2);
    return SafeLimitM - FMath::Abs(CenterLatM) - (OutwardVelMps * OutwardVelMps) / (2.0 * SafeAy);
}

double FTourAISafetyCBF::ComputePairwiseCarBarrier(
    double DsM, double DnM, double ClosingSpeedMps,
    double CombHalfLenM, double CombHalfWidthM,
    double DoorMarginM, double MaxBrakeDecelMps2)
{
    const double PosClose = FMath::Max(0.0, ClosingSpeedMps);
    const double SafeDecel = FMath::Max(4.0, MaxBrakeDecelMps2);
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

    // 1. Track-Boundary CBF (invariant on exact free-air TUMFTM line unless outward drift threatens white line).
    const double MarginForCbf = Input.bPreserveExactPlannedLine
        ? Cfg.FreeAirWhiteLineMarginM
        : FMath::Max(0.15, Input.TrackHalfWidthM - Ego.HalfWidthM - SafeHalfW);
    Out.TrackBarrierH = ComputeTrackBoundaryBarrier(
        Ego.LateralM, Ego.LateralVelMps, Input.TrackHalfWidthM, Ego.HalfWidthM, MarginForCbf, Input.MaxLatAccelMps2);

    if (!Input.bPreserveExactPlannedLine)
    {
        if (FMath::Abs(Out.SafeTrackLatM) > SafeHalfW)
        {
            Out.SafeTrackLatM = FMath::Clamp(Out.SafeTrackLatM, -SafeHalfW, SafeHalfW);
            Out.bTrackBarrierActive = true;
        }
        if (Out.TrackBarrierH < 0.0)
        {
            const double InwardDir = (Ego.LateralM >= 0.0) ? -1.0 : +1.0;
            const double ReqInward = Ego.LateralM + InwardDir * FMath::Clamp(-Out.TrackBarrierH * 1.4, 0.15, 1.5);
            if ((InwardDir < 0.0 && Out.SafeTrackLatM > ReqInward) || (InwardDir > 0.0 && Out.SafeTrackLatM < ReqInward))
            {
                Out.SafeTrackLatM = FMath::Clamp(ReqInward, -SafeHalfW, SafeHalfW);
                Out.bTrackBarrierActive = true;
            }
        }
    }
    else if (Out.TrackBarrierH < -0.15)
    {
        const double WhiteBound = FMath::Max(1.0, Input.TrackHalfWidthM - Ego.HalfWidthM - Cfg.FreeAirWhiteLineMarginM);
        Out.SafeTrackLatM = FMath::Clamp(Out.SafeTrackLatM, -WhiteBound, WhiteBound);
        Out.bTrackBarrierActive = true;
    }

    // 2. Pairwise Car-to-Car CBF with AI 4.5 Pillar 3 Symmetric Reciprocal Half-Plane Partitioning.
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            if (FMath::Abs(Nb.InitialDsM) > 45.0) continue;

            const double CombHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
            const double CombHalfW = Ego.HalfWidthM + Nb.HalfWidthM;
            const double RivalLatM = Ego.LateralM + Nb.InitialDnM;
            const double ClosingMps = (Nb.InitialDsM > 0.0) ? (Ego.SpeedMps - Nb.SpeedMps) : 0.0;
            const double AbsDnNow = FMath::Abs(Nb.InitialDnM);
            const double AbsDnTarget = FMath::Abs(RivalLatM - Out.SafeTrackLatM);

            const bool bParallelPassCorridor = Input.bCommittedParallelPass && !Nb.bLongitudinalOverlapNow
                && (AbsDnNow >= CombHalfW + Cfg.CbfParallelPassDoorMarginM
                    || AbsDnTarget >= CombHalfW + Cfg.CbfParallelPassDoorMarginM);
            const double LongDoorMarginM = bParallelPassCorridor ? Cfg.CbfParallelPassDoorMarginM : Cfg.FiaMandatoryDoorMarginM;
            const double HCar = ComputePairwiseCarBarrier(
                Nb.InitialDsM, Nb.InitialDnM, ClosingMps, CombHalfLen, CombHalfW, LongDoorMarginM, Input.MaxBrakeDecelMps2);
            Out.MinCarBarrierH = FMath::Min(Out.MinCarBarrierH, HCar);

            // A. Symmetric reciprocal lateral door barrier when currently overlapped or predicted overlapping within 1.0 s.
            const double PredHorizonS = Input.bLaunchHoldExemptLongitudinal ? 1.50 : 0.85;
            const double PredPadM = CombHalfLen + (Input.bLaunchHoldExemptLongitudinal ? 2.5 : 1.0);
            const double DsAfterM = Nb.InitialDsM + (Nb.SpeedMps - Ego.SpeedMps) * PredHorizonS;
            const bool bImminentAdjacentOverlap = !Nb.bLongitudinalOverlapNow
                && (AbsDnNow >= CombHalfW - 0.35)
                && (FMath::Min(Nb.InitialDsM, DsAfterM) <= PredPadM && FMath::Max(Nb.InitialDsM, DsAfterM) >= -PredPadM)
                && (Input.bLaunchHoldExemptLongitudinal || AbsDnNow < CombHalfW + Cfg.FiaMandatoryDoorMarginM + 0.65);

            if (Nb.bLongitudinalOverlapNow || bImminentAdjacentOverlap)
            {
                const bool bRivalOnLeft = (RivalLatM < Ego.LateralM - 1.e-4)
                    || (FMath::IsNearlyEqual(RivalLatM, Ego.LateralM, 1.e-4) && Ego.CarIndex > Nb.CarIndex);
                const double LatClosingMps = FMath::Max(0.0, bRivalOnLeft
                    ? (Nb.LateralVelMps - Ego.LateralVelMps) : (Ego.LateralVelMps - Nb.LateralVelMps));
                const double LatBrakeAcc = FMath::Max(5.0, Input.MaxLatAccelMps2 * 0.5);
                const double LatStopPadM = (LatClosingMps > 0.15)
                    ? FMath::Clamp((LatClosingMps * LatClosingMps) / (2.0 * LatBrakeAcc) + 0.22 * LatClosingMps, 0.0, 1.20)
                    : 0.0;
                const double EffDoorMarginM = Cfg.FiaMandatoryDoorMarginM + LatStopPadM;

                // Symmetric ORCA half-plane split guarantees bit-identical divider for both cars in the pair
                // while still enforcing mandatory absolute clearance from RivalLatM when currently overlapped.
                const FReciprocalCorridor Recip = FTourAISpatialField::ComputeReciprocalHalfPlane(
                    Ego.LateralM, Ego.HalfWidthM, Ego.CarIndex,
                    RivalLatM, Nb.HalfWidthM, Nb.CarIndex,
                    SafeHalfW, EffDoorMarginM);

                double ClampedLat = FMath::Clamp(Out.SafeTrackLatM, Recip.EgoMinLatM, Recip.EgoMaxLatM);
                if (Nb.bLongitudinalOverlapNow && !Recip.bCorridorPinched)
                {
                    const double DirectClear = CombHalfW + Cfg.FiaMandatoryDoorMarginM;
                    ClampedLat = Recip.bEgoOnLeft
                        ? FMath::Min(ClampedLat, FMath::Max(-SafeHalfW, RivalLatM - DirectClear))
                        : FMath::Max(ClampedLat, FMath::Min(+SafeHalfW, RivalLatM + DirectClear));
                }
                if (FMath::Abs(ClampedLat - Out.SafeTrackLatM) > 0.01)
                {
                    Out.SafeTrackLatM = ClampedLat;
                    Out.bCarBarrierActive = true;
                    Out.BlockingCarIndex = Nb.CarIndex;
                }
            }

            // B. Longitudinal stopping-distance barrier when rival is ahead and laterally overlapping trajectory.
            if (!Nb.bLongitudinalOverlapNow && !Input.bLaunchHoldExemptLongitudinal && Nb.InitialDsM > CombHalfLen + 0.10 && HCar < 0.0)
            {
                const double LatCheckNowM = bParallelPassCorridor ? (CombHalfW + Cfg.CbfParallelPassDoorMarginM) : (CombHalfW + 0.45);
                const double LatCheckTgtM = bParallelPassCorridor ? (CombHalfW + Cfg.CbfParallelPassDoorMarginM) : (CombHalfW + 0.55);
                if (AbsDnNow < LatCheckNowM && AbsDnTarget < LatCheckTgtM)
                {
                    const double SafeGap = FMath::Max(0.05, Nb.InitialBumperGapArcM - 1.35);
                    const double ReqDecel = (ClosingMps > 0.0)
                        ? FMath::Clamp((ClosingMps * ClosingMps) / (2.0 * SafeGap) + Cfg.CbfCarGammaPerS * (-HCar) * 2.5, 0.0, Input.MaxBrakeDecelMps2)
                        : FMath::Clamp(Cfg.CbfCarGammaPerS * (-HCar) * 2.0, 0.0, 6.0);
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

// =============================================================================
// FTourAIFrenetLattice — Topology-Adaptive Launch Homotopy + Reciprocal Corridor
// =============================================================================

double FTourAIFrenetLattice::ComputeAdaptiveAttackEvalRangeM(
    double EgoSpeedMps, double ApexSpeedMps,
    double EgoBrakeDecelMps2, double LeadBrakeDecelMps2,
    double ClosingSpeedMps, double AeroDraft,
    double BrakeAggression, double TireGripAdvantage)
{
    using namespace FrenetLatticeCal;
    const double V = FMath::Max(0.0, EgoSpeedMps);
    const double VApex = FMath::Clamp(ApexSpeedMps, 0.0, V);
    const double SafeLeadDecel = FMath::Max(6.0, LeadBrakeDecelMps2);
    const double AggGain = 0.055 * FMath::Clamp(BrakeAggression - 0.50, 0.0, 0.55);
    const double GripGain = 0.45 * FMath::Clamp(TireGripAdvantage, 0.0, 0.12);
    const double SafeEgoDecel = FMath::Max(6.0, EgoBrakeDecelMps2 * (1.0 + AggGain + GripGain));

    const double PullOutTermM = V * Cfg.AdaptiveAttackPullOutTimeS;
    const double BrakeDiffTermM = 0.5 * FMath::Max(0.0, V * V - VApex * VApex)
        * FMath::Max(0.0, (1.0 / SafeLeadDecel) - (1.0 / SafeEgoDecel));
    const double EffCloseMps = FMath::Max(0.0,
        ClosingSpeedMps + FMath::Clamp(AeroDraft, 0.0, 1.0) * Cfg.SlipstreamFreeSpeedMaxGainMps);

    return FMath::Clamp(PullOutTermM + BrakeDiffTermM + EffCloseMps * Cfg.AdaptiveAttackApproachTimeS,
        Cfg.AdaptiveAttackRangeMinM, Cfg.AdaptiveAttackRangeMaxM);
}

FLaunchHomotopyState FTourAIFrenetLattice::ComputeLaunchHomotopy(
    int32 LapCount, double RaceElapsedS, double LaunchTravelM,
    double GridLateralOffsetM, double AbsUpcomingCurvInvM,
    const FTacticalCircuitGraph* Topology)
{
    using namespace FrenetLatticeCal;
    FLaunchHomotopyState Out;

    if (LapCount != 0 || RaceElapsedS < 0.0 || RaceElapsedS >= Cfg.LaunchHardMaxTimeS
        || FMath::Abs(GridLateralOffsetM) <= 0.25)
    {
        return Out;
    }

    if (Topology && Topology->IsValid() && !Topology->Corners.IsEmpty())
    {
        const FTacticalCornerNode& T1 = Topology->Corners[0];
        const double T1BrakeM = FMath::Max(50.0, T1.BrakePointM);
        const double T1ApexM = FMath::Max(T1BrakeM + 40.0, T1.ApexStationM);
        const double T1ExitM = FMath::Max(T1ApexM + 20.0, T1.ExitStationM);

        if (T1BrakeM <= 240.0)
        {
            // Short/medium straight into T1 (e.g. Spa La Source 146 m, Silverstone Abbey 168 m):
            // Extend continuous 2-column homotopy smoothly THROUGH T1 braking and apex so cars never
            // snap abruptly out of staggered grid columns inside T1 braking!
            Out.bShortStraightT1 = true;
            Out.HoldEndM = FMath::Clamp(0.45 * T1BrakeM, 45.0, 90.0);
            Out.HomotopyEndM = FMath::Min(T1ExitM + 40.0, T1ApexM + (T1.bIsHairpinOrChicane ? 55.0 : 35.0));
        }
        else
        {
            // Long straight into T1 (e.g. Monza 324 m, Suzuka 324 m): smooth merge before T1 braking.
            Out.bShortStraightT1 = false;
            Out.HoldEndM = FMath::Clamp(0.32 * T1BrakeM, 65.0, 115.0);
            Out.HomotopyEndM = FMath::Clamp(T1BrakeM - 30.0, Out.HoldEndM + 75.0, 260.0);
        }
    }
    else
    {
        // Curvature-adaptive fallback when called without a full circuit graph (e.g. StandingStartAI):
        // smoothly extend through an immediate curved T1 instead of hard-dropping mid-corner!
        const bool bApproachingCorner = (AbsUpcomingCurvInvM > 0.0028);
        Out.bShortStraightT1 = bApproachingCorner;
        Out.HoldEndM = 85.0;
        Out.HomotopyEndM = bApproachingCorner ? 310.0 : 240.0;
    }

    if (LaunchTravelM >= Out.HomotopyEndM)
    {
        Out.AlphaMerge = 1.0;
        Out.bActive = false;
        return Out;
    }

    Out.bActive = true;
    const double RawAlpha = (LaunchTravelM <= Out.HoldEndM && RaceElapsedS < 4.0)
        ? 0.0
        : SmoothStepRange(Out.HoldEndM, Out.HomotopyEndM, LaunchTravelM);
    // Keep straight-phase merge modest on short-straight T1s until entering the corner homotopy arc.
    Out.AlphaMerge = Out.bShortStraightT1 ? (RawAlpha * RawAlpha) : RawAlpha;
    return Out;
}

FLatticeEvalOutput FTourAIFrenetLattice::EvaluateLattice(
    const FLatticeEvalInput& Input,
    FLatticeMemory& LatticeMem)
{
    using namespace FrenetLatticeCal;

    FLatticeEvalOutput Out;
    Out.TargetTrackLatM = Input.PlannedLineLatM;
    Out.NextTickLatM = Input.PlannedLineLatM;
    Out.BlendRateMps = PhysConst.DefaultBlendRateMps;

    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    const double SafeHalfW = (Input.RawHalfWidthM > 1.0 && Input.SafeHalfWidthM <= 0.0)
        ? FTourAILateralSafety::ComputeCornerSafeCorridorM(Input.RawHalfWidthM, Ego.HalfWidthM, Ego.SpeedMps, FMath::Abs(Input.UpcomingSignedCurvInvM), false)
        : Input.SafeHalfWidthM;
    const double TrackLenM = Input.TrackLengthM;
    const double SafeSpeedMps = FMath::Max(PhysConst.MinSafeSpeedMps, Ego.SpeedMps);
    const double AbsUpcomingK = FMath::Abs(Input.UpcomingSignedCurvInvM);

    LatticeMem.DeadlockYieldTimerS = FMath::Max(0.0, LatticeMem.DeadlockYieldTimerS - SafeDt);
    LatticeMem.WetLineSideHoldTimerS = FMath::Max(0.0, LatticeMem.WetLineSideHoldTimerS - SafeDt);
    LatticeMem.LastWinnerDwellS = FMath::Min(10.0, LatticeMem.LastWinnerDwellS + SafeDt);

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
        return Out;
    }

    const FSpatialField& Field = *Input.SpatialField;
    const FTacticalHorizonPlan& Horizon = *Input.Horizon;
    const FHorizonCornerRef* C0 = (Horizon.NumCorners > 0 && Horizon.Corners[0].bValid) ? &Horizon.Corners[0] : nullptr;
    const FTacticalCircuitGraph* ActiveTopo = (Input.TrackPreview && Input.TrackPreview->HasTopology()) ? Input.TrackPreview->Topology : nullptr;

    // -------------------------------------------------------------------------
    // 1. Pillar 3: Topology-Adaptive Standing-Start to T1 Homotopy
    // -------------------------------------------------------------------------
    const double SignedCurProgressM = (Input.LapCount == 0 && Input.TotalProgressM <= 0.5 && TrackLenM > 85.0 && Ego.StationM > TrackLenM * 0.5)
        ? (Ego.StationM - TrackLenM) : Input.TotalProgressM;
    if (Input.LapCount == 0 && !LatticeMem.bLaunchOriginSet
        && Input.RaceElapsedS >= 0.0 && Input.RaceElapsedS <= 0.35 && Ego.SpeedMps < 8.0)
    {
        LatticeMem.bLaunchOriginSet = true;
        LatticeMem.LaunchOriginProgressM = SignedCurProgressM;
    }
    const double LaunchTravelM = LatticeMem.bLaunchOriginSet
        ? FMath::Max(0.0, SignedCurProgressM - LatticeMem.LaunchOriginProgressM)
        : FMath::Max(0.0, Input.TotalProgressM);

    const FLaunchHomotopyState LaunchHom = ComputeLaunchHomotopy(
        Input.LapCount, Input.RaceElapsedS, LaunchTravelM, Input.GridLateralOffsetM,
        FMath::Max(AbsUpcomingK, Input.NearCurvAbs), ActiveTopo);

    const double Lap1FunnelEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, 85.0, 560.0);
    const double Lap1HairpinExitEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, 85.0, 450.0);
    const bool bLap1ZipperFunnel = (Input.LapCount == 0) && (Input.TotalProgressM < Lap1FunnelEndM)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25)
        && ((Ego.StationM < Lap1FunnelEndM) || (Ego.StationM > TrackLenM * 0.85));

    const TourWetness::FTrackWetnessFieldView* WetField =
        (Input.TrackPreview && Input.TrackPreview->WetnessField.IsWetActive()) ? &Input.TrackPreview->WetnessField : nullptr;
    const bool bWetFieldActive = (WetField != nullptr);

    // Free-air exact fast path: guarantees bit-exact +0.000 s dry solo invariance.
    if (!bWetFieldActive && !LaunchHom.bActive && Field.NumNeighbors == 0
        && Input.PrevHoldTimerS <= 0.0 && Input.PrevDefendHoldTimerS <= 0.0)
    {
        FLatticeCandidate& C0Cand = Out.Candidates[0];
        C0Cand.TargetTrackLatM = Input.PlannedLineLatM;
        C0Cand.BlendRateMps = PhysConst.DefaultBlendRateMps;
        C0Cand.bUseCenterlineLat = false;
        C0Cand.bValid = true;
        C0Cand.TotalCost = 0.0;
        C0Cand.Poly = FQuinticLateralPoly::Solve(Ego.LateralM, 0.0, 0.0, Input.PlannedLineLatM, 0.0, 40.0);

        LatticeMem.LastWinner = ELatticeCandidateId::NominalRacingLine;
        LatticeMem.LastLatCurvInvM = 0.0;
        LatticeMem.LastWinnerDwellS = 1.0;
        LatticeMem.SideBySideDurationS = 0.0;
        LatticeMem.SideBySideRivalIndex = INDEX_NONE;
        LatticeMem.bWetLineLatched = false;
        LatticeMem.WetLineSideHoldTimerS = 0.0;
        LatticeMem.WetLineCommittedSideSign = 0;
        LatticeMem.ProactiveVLineExitLatchS = 0.0;
        LatticeMem.ProactiveVLineCornerId = INDEX_NONE;
        LatticeMem.ProactiveVLineInsideSign = 0;
        LatticeMem.ProactiveVLineSetupOffM = 0.0;

        Out.WinningPoly = C0Cand.Poly;
        return Out;
    }

    const FNeighborPrediction* SidePred = (Field.ClosestSideIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestSideIdx] : nullptr;
    const FNeighborPrediction* LeftSidePred = (Field.ClosestLeftSideIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestLeftSideIdx] : nullptr;
    const FNeighborPrediction* RightSidePred = (Field.ClosestRightSideIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestRightSideIdx] : nullptr;
    const FNeighborPrediction* AheadPred = (Field.ClosestAheadIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestAheadIdx] : nullptr;
    const FNeighborPrediction* BehindPred = (Field.ClosestBehindIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestBehindIdx] : nullptr;

    const FCarKinematicInput* ClosestSide = SidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, SidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestLeftSide = LeftSidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, LeftSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestRightSide = RightSidePred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, RightSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestAhead = AheadPred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, AheadPred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestBehind = BehindPred ? FrenetDetail::FindKinCar(Input.AllCars, Input.NumCars, BehindPred->CarIndex) : nullptr;

    const double BestAheadGapM = AheadPred ? AheadPred->InitialBumperGapM : PhysConst.HugeCost;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : PhysConst.HugeCost;
    const double ComputedAeroDraft = Field.Wake.DraftFactor;

    double LeadSprayFactor = 0.0;
    if (bWetFieldActive && ClosestAhead && ComputedAeroDraft > 1.e-4)
    {
        const double LeadWet = WetField->QuerySurfaceWetnessAndGrip(ClosestAhead->StationM, ClosestAhead->LateralM, Input.RawHalfWidthM).WetnessFrac;
        LeadSprayFactor = FTourAISpatialField::ComputeSprayFactor(ComputedAeroDraft, LeadWet, ClosestAhead->SpeedMps);
    }

    const bool bHasCapWet = (Input.TrackPreview && Input.TrackPreview->VehicleCapability.bValid);
    const TourWetPhysics::FTireWetDrainSpec WetDrainSpec = bHasCapWet
        ? Input.TrackPreview->VehicleCapability.WetDrainSpec : TourWetPhysics::FTireWetDrainSpec::Gt3DrySlick();
    const double WetDryMu = bHasCapWet ? Input.TrackPreview->VehicleCapability.DryMuBaseline : 1.58;
    const double WetWetMu = bHasCapWet ? Input.TrackPreview->VehicleCapability.WetMuBaseline : 0.78;
    const double WetHalfTrackM = bHasCapWet ? Input.TrackPreview->VehicleCapability.HalfTrackM : 0.85;
    const double WetNomLoadN = bHasCapWet ? Input.TrackPreview->VehicleCapability.NominalWheelLoadN : 3200.0;
    const double WetTireWidthM = bHasCapWet ? (2.0 * FMath::Max(0.10, Input.TrackPreview->VehicleCapability.TireTreadHalfM)) : 0.32;
    const bool bWetPlanBaked = bHasCapWet ? Input.TrackPreview->VehicleCapability.bPlanBakedWet : false;

    LatticeMem.ProactiveVLineExitLatchS = FMath::Max(0.0, LatticeMem.ProactiveVLineExitLatchS - SafeDt);
    if (ClosestSide || Horizon.bHighSpeedSweeperAhead || !C0 || !C0->bValid
        || C0->CornerId != LatticeMem.ProactiveVLineCornerId || C0->DistToExitM <= 0.0)
    {
        LatticeMem.ProactiveVLineExitLatchS = 0.0;
        LatticeMem.ProactiveVLineCornerId = INDEX_NONE;
        LatticeMem.ProactiveVLineInsideSign = 0;
        LatticeMem.ProactiveVLineSetupOffM = 0.0;
    }

    if (ClosestSide)
    {
        if (LatticeMem.SideBySideRivalIndex == ClosestSide->CarIndex) LatticeMem.SideBySideDurationS += SafeDt;
        else { LatticeMem.SideBySideRivalIndex = ClosestSide->CarIndex; LatticeMem.SideBySideDurationS = SafeDt; }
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
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, RN.StationM,
                RN.RefSpeedMps, RN.SignedCurvInvM, RN.PlanLatM, RN.HalfWidthM, RN.PlanAccelMps2);
        }
        else
        {
            RN.RefSpeedMps = FMath::Max(15.0, Ego.SpeedMps);
            RN.SignedCurvInvM = Input.UpcomingSignedCurvInvM;
            RN.PlanLatM = Input.PlannedLineLatM;
            RN.HalfWidthM = Input.RawHalfWidthM;
        }
    }

    const double N0 = Ego.LateralM;
    const double NPrime0 = FMath::Clamp(Ego.LateralVelMps / FMath::Max(10.0, Ego.SpeedMps), -0.22, 0.22);
    const double NDoublePrime0 = FMath::Clamp(LatticeMem.LastLatCurvInvM, -0.020, 0.020);
    const double BaseTransLenM = FMath::Clamp(SafeSpeedMps * 1.20, 24.0, 88.0);
    const double PassTransLenM = FMath::Clamp(SafeSpeedMps * 0.90, 20.0, 68.0);

    int32 InsideSign = (Horizon.InsideSign != 0)
        ? Horizon.InsideSign : ((AbsUpcomingK > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0);
    if (InsideSign == 0 && Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        for (double LookM : { 120.0, 200.0, 280.0, 360.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Ego.StationM + LookM, RV, RK, RLat, RHw, RAcc);
            if (FMath::Abs(RK) > 0.0022) { InsideSign = (RK > 0.0) ? +1 : -1; break; }
        }
    }
    const int32 OutsideSign = (InsideSign != 0) ? -InsideSign : -1;
    const bool bLap1HairpinSurvival = (Horizon.RacePhase == ERacePhase::Lap1Survival) && (Horizon.bTightHairpinAhead || bLap1ZipperFunnel);

    // -------------------------------------------------------------------------
    // 3. Populate 9 Canonical Frenet Lattice Candidates (C0..C8)
    // -------------------------------------------------------------------------
    {
        FLatticeCandidate& C8 = Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)];
        C8.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
        C8.BlendRateMps = 0.6;
        C8.bUseCenterlineLat = true;
        C8.bValid = false;
        C8.CostIntent = 0.60;
        C8.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C8.TargetTrackLatM, 0.0, BaseTransLenM);
    }

    // --- C0: NominalRacingLine ---
    double ActiveTowStayW = 0.0;
    {
        FLatticeCandidate& C0Cand = Out.Candidates[0];
        double TargetLat = Input.PlannedLineLatM;
        EManeuverType Man = EManeuverType::Clear;
        double Blend = PhysConst.DefaultBlendRateMps;
        int32 OppIdx = INDEX_NONE;
        double C0TowStayBonus = 0.0;

        const bool bJustPassedBehind = ClosestBehind && (BestBehindGapM < Cfg.SafeRejoinRearGapM)
            && (Input.PrevHoldTimerS > 0.0) && (Input.PrevChosenPassSign != 0) && (Input.PrevTargetCarIndex == ClosestBehind->CarIndex);
        if (bJustPassedBehind)
        {
            const double RejoinClearM = Ego.HalfWidthM + ClosestBehind->HalfWidthM + Input.SideBySideClearanceM;
            if (FMath::Abs(Input.PrevLastDesiredOffsetM) > 0.35 && FMath::Abs(ClosestBehind->LateralM - Ego.LateralM) < RejoinClearM + 0.8)
            {
                Man = EManeuverType::SafeRejoin;
                TargetLat = FMath::Clamp(Input.PlannedLineLatM + Input.PrevLastDesiredOffsetM, -SafeHalfW, SafeHalfW);
                Blend = 1.2;
                OppIdx = ClosestBehind->CarIndex;
            }
        }
        else if (ClosestAhead && AheadPred && !LaunchHom.bActive)
        {
            const double DistToBrakeC0 = C0 ? C0->DistToBrakeM : 140.0;
            const double PullOutRampEndM = Horizon.PullOutDistBeforeBrakeM + 35.0;
            const double ClosingC0Mps = Ego.SpeedMps - ClosestAhead->SpeedMps;
            const bool bCommittedToAhead = (Input.PrevAttackCommitTimerS > 0.0)
                && (Input.PrevCommittedTargetId == ClosestAhead->CarIndex) && (Input.PrevCommittedPassSign != 0);
            const double StraightBeforePullOutW = Input.bHasTrackSamples
                ? (SmoothStepRange(PullOutRampEndM - 15.0, PullOutRampEndM, DistToBrakeC0) * (1.0 - SmoothStepRange(0.0020, 0.0040, Input.NearCurvAbs)))
                : 0.0;
            const double GapTowStayW = SmoothStepRange(4.2, 7.2, BestAheadGapM);
            const double NotSlingshotW = 1.0 - (1.0 - SmoothStepRange(5.5, 7.5, BestAheadGapM)) * SmoothStepRange(0.6, 1.2, ClosingC0Mps);
            const double NotHugeCloseW = 1.0 - SmoothStepRange(1.35, 2.05, ClosingC0Mps);
            const double PotentialTowDraft = FTourAISpatialField::ComputeWakeFactor(BestAheadGapM, 0.0, Ego.SpeedMps, ClosestAhead->HalfWidthM);
            const bool bCleanAirTowExempt = Horizon.bDirtyAirEscapeActive
                && (!Input.bHasTrackSamples || (C0 && C0->DistToEntryM >= 95.0 && C0->DistToEntryM <= 180.0 && Input.NearCurvAbs < 0.0045));
            const double SprayAtten = (LeadSprayFactor > 1.e-4) ? (1.0 - WetGripCal::SprayTowStayAtten * LeadSprayFactor) : 1.0;
            const double TowStayW = (bCommittedToAhead || bCleanAirTowExempt)
                ? 0.0 : (StraightBeforePullOutW * GapTowStayW * NotSlingshotW * NotHugeCloseW * SprayAtten);
            ActiveTowStayW = TowStayW;
            C0TowStayBonus = -0.62 * PotentialTowDraft * TowStayW;

            if (TowStayW > 0.35 && PotentialTowDraft >= 0.10 && AheadPred->FilteredAccelMps2 > -1.2 && Input.NearCurvAbs < 0.0025)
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
        C0Cand.TargetTrackLatM = TargetLat;
        C0Cand.BlendRateMps = Blend;
        C0Cand.PrimaryOpponentIndex = OppIdx;
        C0Cand.bUseCenterlineLat = false;
        C0Cand.bValid = true;
        C0Cand.CostIntent = C0TowStayBonus;
        C0Cand.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, TargetLat, 0.0, BaseTransLenM);
    }

    // --- C3 (Left) & C4 (Right): Topology-Adaptive Launch Homotopy OR Symmetric Reciprocal 2-Wide/3-Wide ---
    if (LaunchHom.bActive)
    {
        // Continuous homotopy target from grid column -> planned line, constrained symmetrically by
        // deterministic ORCA reciprocal half-planes for every current or 1.5 s predicted overlapping neighbor!
        double DesiredLat = FMath::Lerp(Input.GridLateralOffsetM, Input.PlannedLineLatM, LaunchHom.AlphaMerge);
        bool bHasNeighborConstraint = false;
        const double WetDoorAddM = bWetFieldActive ? FMath::Lerp(0.0, 0.40, FMath::Clamp(WetField->MeanTrackWetness, 0.0, 1.0)) : 0.0;
        const double LaunchDoorMarginM = 1.05 + WetDoorAddM;

        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            const double CombHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), Nb.InitialDsM);
            const double ClosingLaunchMps = Ego.SpeedMps - Nb.SpeedMps;
            const double PredPadM = CombHalfLen + 2.2;
            const double DsEndM = Nb.InitialDsM + (Nb.SpeedMps - Ego.SpeedMps) * 1.50;
            const bool bOverlapNowOrSoon = (FMath::Abs(Nb.InitialDsM) <= CombHalfLen + 1.2)
                || (FMath::Min(Nb.InitialDsM, DsEndM) <= PredPadM
                    && FMath::Max(Nb.InitialDsM, DsEndM) >= -PredPadM
                    && (FMath::Abs(Nb.InitialDsM) <= CombHalfLen + 2.5 || (ClosingLaunchMps * Nb.InitialDsM) > 0.25));
            if (!bOverlapNowOrSoon) continue;

            const double OtherLat = Ego.LateralM + Nb.InitialDnM;
            const FReciprocalCorridor Recip = FTourAISpatialField::ComputeReciprocalHalfPlane(
                Ego.LateralM, Ego.HalfWidthM, Ego.CarIndex,
                OtherLat, Nb.HalfWidthM, Nb.CarIndex,
                SafeHalfW, LaunchDoorMarginM);

            // Freeze diagonal merge toward an overlapping/approaching adjacent column and enforce reciprocal half-plane.
            if ((DesiredLat - Ego.LateralM) * (OtherLat - Ego.LateralM) > 0.0)
            {
                const double HoldColLatM = (FMath::Abs(Ego.LateralM - Input.GridLateralOffsetM) <= 0.65)
                    ? Input.GridLateralOffsetM : Ego.LateralM;
                DesiredLat = Recip.bEgoOnLeft ? FMath::Min(DesiredLat, HoldColLatM) : FMath::Max(DesiredLat, HoldColLatM);
            }
            const double BoundedLat = FMath::Clamp(DesiredLat, Recip.EgoMinLatM, Recip.EgoMaxLatM);
            if (FMath::Abs(BoundedLat - DesiredLat) > 1.e-4) bHasNeighborConstraint = true;
            DesiredLat = BoundedLat;
        }

        // Pause diagonal merge toward a close braking car ahead on the launch straight.
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM > 0.0 && Nb.InitialBumperGapM < 18.0 && Nb.FilteredAccelMps2 < -0.6
                && ((DesiredLat - Ego.LateralM) * Nb.InitialDnM > 0.0))
            {
                DesiredLat = Ego.LateralM;
                bHasNeighborConstraint = true;
            }
        }

        const double LaunchBound = bHasNeighborConstraint ? SafeHalfW : FMath::Max(SafeHalfW, FMath::Abs(Input.PlannedLineLatM));
        DesiredLat = FMath::Clamp(DesiredLat, -LaunchBound, LaunchBound);

        const ELatticeCandidateId ZipId = (Input.GridLateralOffsetM < 0.0)
            ? ELatticeCandidateId::LeftZipperOrTwoWide : ELatticeCandidateId::RightZipperOrTwoWide;
        FLatticeCandidate& CZip = Out.Candidates[int32(ZipId)];
        CZip.Maneuver = ClosestSide ? EManeuverType::SustainedSideBySide : EManeuverType::Clear;
        CZip.LaneSlot = (Input.GridLateralOffsetM < 0.0) ? ELaneSlot::Inside : ELaneSlot::Outside;
        CZip.TargetTrackLatM = DesiredLat;
        CZip.BlendRateMps = ClosestSide ? 2.6 : 1.45;
        CZip.PrimaryOpponentIndex = ClosestSide ? ClosestSide->CarIndex : INDEX_NONE;
        CZip.bUseCenterlineLat = true;
        CZip.bValid = true;
        CZip.CostIntent = -1.20;
        CZip.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, DesiredLat, 0.0, FMath::Clamp(SafeSpeedMps * 0.90, 20.0, 65.0));

        Out.Candidates[0].bMasked = true;
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bMasked = true;
        Out.bInLaunchZipper = true;
        Out.bSideBySide = (ClosestSide != nullptr);
    }
    else if (ClosestSide)
    {
        // Pillar 3: Symmetric Reciprocal ORCA-style 2-wide / 3-wide corridor partitioning.
        const double AbsUpcomingKSide = Input.MidCurvAbs;
        const double MaxCornerKNow = FMath::Max(AbsUpcomingKSide, Input.NearCurvAbs);
        const double CornerExtraClearM = (AbsUpcomingKSide > 0.012) ? 0.62 : ((AbsUpcomingKSide > 0.0055) ? 0.28 : 0.0);
        const double WetExtraClearM = bWetFieldActive ? FMath::Lerp(0.0, 0.38, FMath::Clamp(WetField->MeanTrackWetness, 0.0, 1.0)) : 0.0;
        const double PhaseExtraClearM = FMath::Max(Horizon.SideBySideExtraClearanceM, bLap1ZipperFunnel ? 0.22 : 0.0);
        const double HumanCushionM = ClosestSide->bIsHuman ? Cfg.HumanDoorSafetyCushionM : 0.0;
        const double DoorBufferM = FMath::Max(0.85, Input.SideBySideClearanceM * 0.92) + CornerExtraClearM + WetExtraClearM + PhaseExtraClearM + HumanCushionM;
        const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);

        ELaneSlot AssignedSlot = FrenetDetail::ClassifySlot(
            Ego.LateralM, ClosestSide->LateralM, InsideSign, ClosestLeftSide != nullptr, ClosestRightSide != nullptr);

        double ParallelLat = Input.PlannedLineLatM;
        double ActiveLatStopPadM = 0.0;
        bool b3WideLift = false;
        bool bRecipPinched = false;

        if (ClosestLeftSide && ClosestRightSide)
        {
            AssignedSlot = ELaneSlot::Middle;
            const double LeftEdge = ClosestLeftSide->LateralM + Ego.HalfWidthM + ClosestLeftSide->HalfWidthM;
            const double RightEdge = ClosestRightSide->LateralM - Ego.HalfWidthM - ClosestRightSide->HalfWidthM;
            ParallelLat = FMath::Clamp(0.5 * (LeftEdge + RightEdge), -SafeHalfW, SafeHalfW);
            const double MinRoadW = C0 ? C0->MinRoadWidthM : (SafeHalfW * 2.0 + 4.0);
            if ((RightEdge - LeftEdge) < 1.15 || (C0 && C0->DistToBrakeM < 140.0)
                || MinRoadW < 3.0 * (2.0 * Ego.HalfWidthM) + 3.0
                || AbsUpcomingKSide >= 0.0035 || Horizon.bTightHairpinAhead || bLap1HairpinSurvival)
            {
                b3WideLift = true;
            }
        }
        else
        {
            const bool bOverlapSideNow = (SidePred && SidePred->bLongitudinalOverlapNow);
            const bool bOtherOnLeft = (ClosestSide->LateralM < Ego.LateralM - 1.e-4)
                || (FMath::IsNearlyEqual(ClosestSide->LateralM, Ego.LateralM, 1.e-4) && Ego.CarIndex > ClosestSide->CarIndex);
            const double SideLatVel = bOverlapSideNow ? SidePred->LateralVelMps : 0.0;
            const double RawClosingLat = bOverlapSideNow
                ? FMath::Max(0.0, bOtherOnLeft ? (SideLatVel - Ego.LateralVelMps) : (Ego.LateralVelMps - SideLatVel)) : 0.0;
            if (bOverlapSideNow && RawClosingLat > 0.45 && Input.TotalProgressM >= 15.0)
            {
                ActiveLatStopPadM = FMath::Clamp((RawClosingLat * RawClosingLat) / 14.0 + 0.22 * RawClosingLat, 0.0, 1.60);
            }

            // Tight-hairpin outer asphalt inset (protects Village / Loop / Suzuka Hairpin / Rivage outside exit).
            const bool bTightHairpinZone = (C0 && C0->MinApexSpeedMps <= 25.0)
                || (Input.TotalProgressM >= 180.0 && Input.TotalProgressM < Lap1HairpinExitEndM
                    && Ego.SpeedMps <= 32.0 && (Horizon.bTightHairpinAhead || Input.NearCurvAbs >= 0.014));
            const bool bOnHairpinOutside = (AssignedSlot == ELaneSlot::Outside)
                || (InsideSign != 0 && Input.PlannedLineLatM * InsideSign < 0.0);
            const bool bLap1Inset = bLap1HairpinSurvival && bTightHairpinZone && (Input.TotalProgressM >= 180.0 || bOnHairpinOutside);
            const bool bAllLapInset = (Input.TotalProgressM >= 180.0)
                && ((MaxCornerKNow >= 0.0135) || (C0 && C0->bValid && C0->MinApexSpeedMps <= 25.0 && C0->DistToEntryM <= 110.0));
            const double HairpinInsetM = bLap1Inset ? 0.90 : ((bAllLapInset && bOnHairpinOutside) ? HairpinOuterInsetM : 0.0);
            const double EffSafeBoundM = (HairpinInsetM > 0.0) ? FMath::Max(1.5, SafeHalfW - HairpinInsetM) : SafeHalfW;

            // Deterministic symmetric ORCA half-plane split (bit-identical n_split for both cars -> zero spring resonance!).
            const FReciprocalCorridor Recip = FTourAISpatialField::ComputeReciprocalHalfPlane(
                Ego.LateralM, Ego.HalfWidthM, Ego.CarIndex,
                ClosestSide->LateralM, ClosestSide->HalfWidthM, ClosestSide->CarIndex,
                EffSafeBoundM, DoorBufferM + ActiveLatStopPadM);
            bRecipPinched = Recip.bCorridorPinched;
            ParallelLat = FMath::Clamp(Input.PlannedLineLatM, Recip.EgoMinLatM, Recip.EgoMaxLatM);

            // Preserve door clearance if hairpin inset tightened EffSafeBoundM while still overlapped.
            const double MinDoorSpaceM = Ego.HalfWidthM + ClosestSide->HalfWidthM + Cfg.TwoWideCleanDoorPadM;
            if (bOtherOnLeft)
            {
                ParallelLat = FMath::Clamp(ParallelLat, -EffSafeBoundM, FMath::Min(SafeHalfW, FMath::Max(EffSafeBoundM, ClosestSide->LateralM + MinDoorSpaceM)));
                if (ParallelLat < ClosestSide->LateralM + MinDoorSpaceM)
                    ParallelLat = FMath::Min(SafeHalfW, ClosestSide->LateralM + MinDoorSpaceM);
            }
            else
            {
                ParallelLat = FMath::Clamp(ParallelLat, FMath::Max(-SafeHalfW, FMath::Min(-EffSafeBoundM, ClosestSide->LateralM - MinDoorSpaceM)), EffSafeBoundM);
                if (ParallelLat > ClosestSide->LateralM - MinDoorSpaceM)
                    ParallelLat = FMath::Max(-SafeHalfW, ClosestSide->LateralM - MinDoorSpaceM);
            }

            // Also respect any 2nd overlapped neighbor (3-wide outer/rear threat approaching corner).
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestSide->CarIndex || !Nb.bLongitudinalOverlapNow) continue;
                const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
                if (DistToBrake < 190.0 || AbsUpcomingKSide >= 0.0020 || Horizon.bTightHairpinAhead
                    || bLap1HairpinSurvival || Horizon.RacePhase == ERacePhase::Lap1Survival)
                {
                    if ((SideDs > 0.15 && Nb.InitialDsM > 0.15) || (AssignedSlot == ELaneSlot::Outside && SideDs > -0.60))
                    {
                        b3WideLift = true;
                        break;
                    }
                }
            }
        }

        const bool bEgoTrailingForSingleFile = (SideDs > 0.25)
            || (FMath::Abs(SideDs) <= 0.25 && Ego.CarIndex > ClosestSide->CarIndex);
        const bool bNarrowYieldNow = (Field.bNarrowAheadSingleFile || bRecipPinched) && bEgoTrailingForSingleFile;

        const ELatticeCandidateId ParId = (ParallelLat <= ClosestSide->LateralM)
            ? ELatticeCandidateId::LeftZipperOrTwoWide : ELatticeCandidateId::RightZipperOrTwoWide;
        FLatticeCandidate& CPar = Out.Candidates[int32(ParId)];
        CPar.Maneuver = (b3WideLift || bNarrowYieldNow) ? EManeuverType::StrategicYield : EManeuverType::SustainedSideBySide;
        CPar.LaneSlot = AssignedSlot;
        CPar.TargetTrackLatM = ParallelLat;
        CPar.BlendRateMps = 4.0;
        CPar.PrimaryOpponentIndex = ClosestSide->CarIndex;
        CPar.PassSign = (Ego.LateralM >= ClosestSide->LateralM) ? +1 : -1;
        CPar.bUseCenterlineLat = true;
        CPar.bValid = true;
        CPar.CostIntent = -0.95;
        CPar.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, ParallelLat, 0.0, FMath::Clamp(SafeSpeedMps * 0.75, 22.0, 65.0));

        if (FMath::Abs(Out.Candidates[0].TargetTrackLatM - ClosestSide->LateralM)
            < Ego.HalfWidthM + ClosestSide->HalfWidthM + Cfg.FiaMandatoryDoorMarginM + ActiveLatStopPadM)
        {
            Out.Candidates[0].bMasked = true;
        }

        const bool bPostLaunch = (Input.TotalProgressM >= 700.0);
        const bool bActivelyClosing = (Ego.SpeedMps > ClosestSide->SpeedMps + 0.30);
        const bool bCornerNear = (AbsUpcomingKSide > 0.0045) || (C0 && C0->DistToEntryM < 105.0);
        const bool bDeadlockBreak = bPostLaunch && !bActivelyClosing
            && ((LatticeMem.SideBySideDurationS > 1.65 && bCornerNear && AssignedSlot == ELaneSlot::Outside && SideDs > 0.25)
                || (LatticeMem.SideBySideDurationS > 3.0 && bCornerNear && SideDs > 0.50)
                || (LatticeMem.SideBySideDurationS > 2.8 && (SideDs > 0.25 || (FMath::Abs(SideDs) <= 0.25 && Ego.SpeedMps < ClosestSide->SpeedMps - 0.15))));
        if (!b3WideLift && bDeadlockBreak)
        {
            Out.bDeadlockResolved = true;
            LatticeMem.DeadlockYieldTimerS = 2.0;
            LatticeMem.DeadlockYieldRivalIndex = ClosestSide->CarIndex;
        }
        if (!b3WideLift && !bNarrowYieldNow && !Out.bDeadlockResolved
            && (SideDs < 0.0 || bActivelyClosing || (AssignedSlot == ELaneSlot::Inside && SideDs < 0.85)))
        {
            Out.bAttackLeadingDuel = true;
        }

        Out.bSideBySide = true;
        Out.bTriggered3WideLift = b3WideLift;
        Out.bNarrowSingleFileYield = bNarrowYieldNow;
    }

    // --- C1 (InsideAttack), C2 (OutsideSweep), C7 (SwitchbackCutback), C6 (CleanAirWakeEscape) ---
    if (!LaunchHom.bActive && !ClosestSide && ClosestAhead && AheadPred
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        const double AbsDn = FMath::Abs(ClosestAhead->LateralM - Ego.LateralM);
        const double CombinedHalfW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
        const bool bAheadIsHuman = ClosestAhead->bIsHuman || AheadPred->bIsHuman;
        const double PhaseDoorMarginM = FMath::Max(0.85, Input.SideBySideClearanceM * 0.90)
            + (bAheadIsHuman ? Cfg.HumanDoorSafetyCushionM : 0.0);
        const double MinLatSpacingM = CombinedHalfW + PhaseDoorMarginM;
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double AheadAccel = FMath::Clamp(AheadPred->FilteredAccelMps2, -16.0, 10.0);
        const bool bAheadBraking = (AheadAccel < -1.2);
        const double AttackTierScale = (Input.DifficultyTier >= 2) ? 1.0 : ((Input.DifficultyTier == 1) ? 0.78 : 0.55);
        const double AttackTierPen = (Input.DifficultyTier >= 2) ? 0.0 : ((Input.DifficultyTier == 1) ? 0.18 : 0.42);

        const double C0PassScore = C0 ? C0->OvertakeScore : 0.65;
        const double C0ExitScore = C0 ? C0->ExitLeverageScore : 0.30;
        const double C0Handover = C0 ? C0->OutsideHandoverScore : 0.0;
        const double DistToBrakeM = C0 ? C0->DistToBrakeM : 120.0;
        const double DistToEntryM = C0 ? C0->DistToEntryM : 150.0;
        const double DistToApexM = C0 ? C0->DistToApexM : 180.0;
        const double MinRoadW = C0 ? C0->MinRoadWidthM : (Input.RawHalfWidthM * 2.0);

        const bool bHighGEntryGuard = Input.bHasTrackSamples && (Ego.SpeedMps > 36.0)
            && ((Input.NearCurvAbs >= 0.0038)
                || (C0 && C0->DistToEntryM <= 30.0 && C0->PeakAeroLatG >= 1.25)
                || (C0 && C0->DistToEntryM <= 95.0 && C0->PeakAeroLatG >= 1.25 && C0->MinApexSpeedMps >= 36.0));
        const bool bHardSweeperOrPinch = Horizon.bHighSpeedSweeperAhead || Field.bNarrowAheadSingleFile;
        const bool bHardNarrow3Wide = Field.bHas3WideThreat && (MinRoadW < 6.0 * Ego.HalfWidthM + 2.40);
        const bool bInDeadlockCool = (LatticeMem.DeadlockYieldTimerS > 0.0) && (LatticeMem.DeadlockYieldRivalIndex == ClosestAhead->CarIndex);

        const double EgoCapDecel = (Input.TrackPreview && Input.TrackPreview->VehicleCapability.bValid)
            ? Input.TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2
            : ((Input.TrackPreview && Input.TrackPreview->PeakBrakeDecelMps2 > 1.0) ? Input.TrackPreview->PeakBrakeDecelMps2 : Cfg.CbfFallbackBrakeDecelMps2);
        const double KinApexV = (C0 && C0->bValid && DistToBrakeM <= 185.0) ? C0->MinApexSpeedMps : Ego.SpeedMps;
        const double StintAdv = (Input.LapCount >= 1 && Horizon.ThermalGripConservatism >= 0.992)
            ? FMath::Clamp((Input.DriverDNA.TireManagement - 0.50) * 0.06, 0.0, 0.03) : 0.0;
        const double AdaptiveAttackRangeM = (Input.LapCount >= 1)
            ? ComputeAdaptiveAttackEvalRangeM(Ego.SpeedMps, KinApexV, EgoCapDecel, EgoCapDecel, ClosingMps, ComputedAeroDraft, Input.DriverDNA.BrakeAggression, StintAdv)
            : 24.0;

        const double CommitRangeCeilM = (Input.LapCount >= 1)
            ? FMath::Max(Cfg.AttackCommitMaxGapM + 4.0, AdaptiveAttackRangeM * 0.90) : (Cfg.AttackCommitMaxGapM + 4.0);
        const bool bAttackCommitted = (Input.PrevAttackCommitTimerS > 0.0)
            && (Input.PrevCommittedTargetId == ClosestAhead->CarIndex) && (Input.PrevCommittedPassSign != 0)
            && !bHardSweeperOrPinch && (BestAheadGapM <= CommitRangeCeilM);
        const int32 CommittedSign = bAttackCommitted ? Input.PrevCommittedPassSign : 0;

        const bool bHumanTurningIn = bAheadIsHuman && (InsideSign != 0) && ((AheadPred->LateralVelMps * double(InsideSign)) > 0.60);
        const double EffAbortDistM = Cfg.AttackGracefulAbortDistM + (bHumanTurningIn ? 6.0 : 0.0);
        const bool bGracefulAbortNow = bAttackCommitted && Input.bHasTrackSamples
            && (DistToApexM <= EffAbortDistM) && (BestAheadGapM > Cfg.AttackGracefulAbortGapM);
        const bool bHoldApexParallel = bAttackCommitted && !bGracefulAbortNow
            && (BestAheadGapM <= 1.20 || DistToApexM > 25.0);

        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        const bool bRearLeftClose = (Field.ClosestRearLeftIdx != INDEX_NONE && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < Cfg.CandidateRearQuarterGuardM);
        const bool bRearRightClose = (Field.ClosestRearRightIdx != INDEX_NONE && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < Cfg.CandidateRearQuarterGuardM);
        const bool bEarlyPack = (Input.LapCount == 0) && bLap1ZipperFunnel;
        const bool bLap1T1BrakeLock = bEarlyPack && !bAttackCommitted && (bAheadBraking || Ego.AccelMps2 < -1.5 || DistToBrakeM < 65.0);
        const double EffMinDoorM = bEarlyPack ? FMath::Max(Cfg.CandidateMinDoorClearanceM, 1.20) : Cfg.CandidateMinDoorClearanceM;
        const double EffMinTtcS = bEarlyPack ? FMath::Max(Cfg.CandidateMinNonTargetTtcS, 1.80) : Cfg.CandidateMinNonTargetTtcS;

        bool bLeftOpen = false;
        bool bRightOpen = false;
        if (!bHardSweeperOrPinch && !bHardNarrow3Wide && !bInDeadlockCool && !bLap1T1BrakeLock
            && (bAttackCommitted || !bHighGEntryGuard)
            && (bAttackCommitted || AbsDn >= CombinedHalfW + 0.25 || BestAheadGapM >= 1.8)
            && (BestAheadGapM <= AdaptiveAttackRangeM) && Input.TrackPreview)
        {
            if (LeftLaneLat >= -SafeHalfW && !bRearLeftClose)
            {
                const FCandidateLaneSafety SafeL = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LeftLaneLat, 3.2, EffMinDoorM, ClosestAhead->CarIndex, Cfg.CandidateFeasibilityHorizonS);
                bLeftOpen = SafeL.bCorridorOpen && (SafeL.MinTtcS >= EffMinTtcS);
            }
            if (RightLaneLat <= SafeHalfW && !bRearRightClose)
            {
                const FCandidateLaneSafety SafeR = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RightLaneLat, 3.2, EffMinDoorM, ClosestAhead->CarIndex, Cfg.CandidateFeasibilityHorizonS);
                bRightOpen = SafeR.bCorridorOpen && (SafeR.MinTtcS >= EffMinTtcS);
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

        const double ProxW = 1.0 - SmoothStepRange(12.0, AdaptiveAttackRangeM, BestAheadGapM);
        const double SpeedUrgency = SmoothStepRange(-0.40, 1.25,
            ClosingMps + 0.90 * ComputedAeroDraft + (bAheadBraking ? 0.65 : 0.0) + (Horizon.bLeadDefendingInside ? 0.45 : 0.0));
        const double MidCornerInitPen = (bAttackCommitted || !Input.bHasTrackSamples) ? 0.0
            : (SmoothStepRange(0.0038, 0.0080, Input.NearCurvAbs) * 1.45 + SmoothStepRange(0.0085, 0.0155, Input.MidCurvAbs) * 0.70);
        const double LowPassPen = (bAttackCommitted || !Input.bHasTrackSamples) ? 0.0
            : ((1.0 - SmoothStepRange(0.18, 0.45, C0PassScore)) * 0.80);
        const double Lap1BrkLungePen = (bLap1HairpinSurvival && bAheadBraking && Ego.AccelMps2 < -2.5 && BestAheadGapM > 1.0) ? 1.65 : 0.0;
        const double HairpinSoftPen = SmoothStepRange(0.0145, 0.0220, Input.MidCurvAbs) * (bLap1HairpinSurvival ? 0.95 : 0.12)
            + Lap1BrkLungePen + MidCornerInitPen + LowPassPen;
        const double LateNoOverlapPen = (!bAttackCommitted && Input.bHasTrackSamples && DistToApexM <= EffAbortDistM && BestAheadGapM > Cfg.AttackGracefulAbortGapM) ? 1.25 : 0.0;

        const bool bFeintCont = !bHardSweeperOrPinch && !bHardNarrow3Wide
            && (Input.PrevDummyFeintTimerS > 0.0) && (Input.PrevDummyFeintTargetCar == ClosestAhead->CarIndex)
            && (DistToBrakeM > 108.0) && (Input.NearCurvAbs < 0.0032);
        if (bFeintCont)
        {
            const bool bDefenderBit = Horizon.bLeadDefendingInside || ((AheadPred->LateralVelMps * Input.PrevDummyFeintSign) > 0.45);
            if (bDefenderBit && bOutsideOpen)
            {
                FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                C2.Maneuver = (C0ExitScore >= 0.45 && !Horizon.bOppositeSignLinkedHandover) ? EManeuverType::OverUnderCutback : EManeuverType::OutsideSweepMomentum;
                C2.LaneSlot = ELaneSlot::Outside;
                C2.TargetTrackLatM = FMath::Clamp(OutsideLaneLat, -SafeHalfW, SafeHalfW);
                C2.BlendRateMps = 3.2;
                C2.PassSign = OutsideSign;
                C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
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
            const double SameSideBound = FMath::Max(1.5, SafeHalfW - 0.90);
            const double HoldLat = FMath::Clamp(Ego.LateralM, -SameSideBound, SameSideBound);
            FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
            C7.Maneuver = EManeuverType::OverUnderCutback;
            C7.LaneSlot = (CommittedSign == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
            C7.TargetTrackLatM = HoldLat;
            C7.BlendRateMps = 1.6;
            C7.PassSign = (InsideSign != 0) ? InsideSign : CommittedSign;
            C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            C7.bCutbackSetupCap = true;
            C7.bValid = true;
            C7.CostIntent = -1.25;
            C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, HoldLat, 0.0, BaseTransLenM);
            Out.bGracefulTurnInAbort = true;
        }
        else if (!bHardSweeperOrPinch && !bHardNarrow3Wide && !bInDeadlockCool && (bLeftOpen || bRightOpen))
        {
            const double CornerEdgeInsetM = SmoothStepRange(0.0035, 0.0120, FMath::Max(Input.MidCurvAbs, Input.NearCurvAbs)) * 1.15;
            const double WetEdgeInsetM = bWetFieldActive ? FMath::Lerp(0.0, 0.42, FMath::Clamp(WetField->MeanTrackWetness, 0.0, 1.0)) : 0.0;
            const double PassBound = FMath::Max(1.5, SafeHalfW - CornerEdgeInsetM - WetEdgeInsetM);
            const double ActiveGainGate = ProxW * FMath::Max(0.20, SpeedUrgency) * (1.0 - ActiveTowStayW * 0.85);
            const double LaunchBlendW = bEarlyPack ? 0.30 : 1.0;

            if (bInsideOpen)
            {
                const int32 SignIn = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
                const double LatIn = FMath::Clamp((SignIn > 0) ? RightLaneLat : LeftLaneLat, -PassBound, PassBound);
                const bool bCanFeint = (InsideSign != 0) && bOutsideOpen && (Input.DriverDNA.RacecraftBoldness >= 0.72)
                    && (Input.DummyFeintsUsedThisStraight == 0) && !bAttackCommitted && !bAheadBraking
                    && (Input.NearCurvAbs < 0.0028) && (DistToBrakeM >= 115.0 && DistToBrakeM <= 195.0)
                    && (BestAheadGapM >= 6.0 && BestAheadGapM <= 24.0) && (C0PassScore >= 0.40)
                    && (!C0 || C0->BrakingEnergyJPerKg >= 350.0 || C0->MinApexSpeedMps <= 40.0)
                    && (Horizon.RacePhase != ERacePhase::Lap1Survival) && (ClosingMps > 0.25 || ComputedAeroDraft >= 0.14);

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
                    const bool bLateBrake = bAheadBraking || (Ego.AccelMps2 < -1.5) || (DistToBrakeM <= 45.0 && BestAheadGapM <= 14.5 && Ego.AccelMps2 < 0.2);
                    C1.Maneuver = bLateBrake ? EManeuverType::InsideLateBrakeDive : EManeuverType::SlipstreamLatePullInside;
                    C1.TargetTrackLatM = LatIn;
                    C1.BlendRateMps = FMath::Lerp(1.5, bLateBrake ? 3.5 : 3.4, LaunchBlendW);
                    C1.PassSign = SignIn;
                    const double AlreadyBonus = ((Ego.LateralM - ClosestAhead->LateralM) * SignIn > 0.50) ? 0.30 : 0.0;
                    const double CommitBonus = (bHoldApexParallel && CommittedSign == SignIn) ? -0.65 : 0.0;
                    const double BaseU = AttackTierScale * (ActiveGainGate * (0.72 + 0.36 * C0PassScore + 0.32 * ComputedAeroDraft
                        + 0.24 * Input.InsideDiveBias + (bLateBrake ? BrakeDiveBonus : 0.0) + 0.85 * BoldBonus) + AlreadyBonus * ProxW);
                    const double SprayBonus = (LeadSprayFactor > 1.e-4 && FMath::Abs(LatIn - ClosestAhead->LateralM) >= 0.5 * CombinedHalfW)
                        ? (WetGripCal::SprayPeekCostBonus * LeadSprayFactor) : 0.0;
                    C1.CostIntent = -(BaseU - HairpinSoftPen - LateNoOverlapPen - (Horizon.bLeadDefendingInside ? 0.45 : 0.0) - AttackTierPen + SprayBonus) + CommitBonus;
                }
                C1.LaneSlot = ELaneSlot::Inside;
                C1.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C1.bValid = true;
                C1.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C1.TargetTrackLatM, 0.0, PassTransLenM);
            }

            if (bOutsideOpen)
            {
                const int32 SignO3 = (InsideSign != 0) ? OutsideSign : (bLeftOpen ? -1 : +1);
                const double OutBound = FMath::Max(1.5, PassBound - 0.15);
                const double LatO3 = FMath::Clamp((SignO3 > 0) ? RightLaneLat : LeftLaneLat, -OutBound, OutBound);
                const double BaseU = AttackTierScale * (ActiveGainGate * (0.62 + 0.30 * C0PassScore + 0.26 * ComputedAeroDraft
                    + (Horizon.bOppositeSignLinkedHandover ? 0.98 * C0Handover : 0.0)
                    + (Horizon.bLeadDefendingInside ? 0.62 : 0.0)
                    + 0.42 * (-Input.InsideDiveBias) + 0.24 * FMath::Max(0.0, -LineStyleVU) + 0.65 * BoldBonus)
                    + (((Ego.LateralM - ClosestAhead->LateralM) * SignO3 > 0.50) ? 0.22 * ProxW : 0.0));
                const double TightPen = (!Horizon.bLeadDefendingInside && !Horizon.bOppositeSignLinkedHandover
                    && C0 && C0->MinApexSpeedMps < 27.0 && DistToApexM < 85.0) ? 0.42 : 0.0;
                const double SprayBonus = (LeadSprayFactor > 1.e-4 && FMath::Abs(LatO3 - ClosestAhead->LateralM) >= 0.5 * CombinedHalfW)
                    ? (WetGripCal::SprayPeekCostBonus * LeadSprayFactor) : 0.0;

                FLatticeCandidate& C2 = Out.Candidates[int32(ELatticeCandidateId::OutsideSweep)];
                C2.Maneuver = EManeuverType::OutsideSweepMomentum;
                C2.LaneSlot = ELaneSlot::Outside;
                C2.TargetTrackLatM = LatO3;
                C2.BlendRateMps = FMath::Lerp(1.5, 3.3, LaunchBlendW);
                C2.PassSign = SignO3;
                C2.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C2.bValid = true;
                C2.CostIntent = -(BaseU - HairpinSoftPen - LateNoOverlapPen - TightPen - AttackTierPen + SprayBonus)
                    + ((bHoldApexParallel && CommittedSign == SignO3) ? -0.65 : 0.0);
                C2.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, LatO3, 0.0, PassTransLenM);
            }

            if ((InsideSign != 0) && !bLap1ZipperFunnel && (BestAheadGapM <= 18.0) && (DistToEntryM <= 115.0)
                && (Horizon.bLeadDefendingInside || Input.PrevSwitchbackArmedTimerS > 0.0))
            {
                const bool bExitPhase = (DistToApexM <= 20.0);
                const double CutBound = FMath::Max(1.5, PassBound - 0.35);
                const int32 SignO4 = (bExitPhase && bInsideOpen) ? InsideSign : OutsideSign;
                const double RawO4 = bExitPhase
                    ? (bInsideOpen ? InsideLaneLat : (Input.PlannedLineLatM + InsideSign * 1.4))
                    : (bOutsideOpen ? OutsideLaneLat : (Input.PlannedLineLatM + OutsideSign * 0.95));
                const double UO4 = 0.32 * ProxW + 0.72 * C0ExitScore
                    + ((Horizon.bLeadDefendingInside && BestAheadGapM <= 15.0) ? 0.95 : (Horizon.bLeadDefendingInside ? 0.62 : 0.0))
                    + (Horizon.bPreferExitSetupOverDive ? 0.28 : 0.0)
                    + (Input.PrevSwitchbackArmedTimerS > 0.0 ? 0.30 : 0.0)
                    + 0.28 * FMath::Max(0.0, LineStyleVU) - (Horizon.bOppositeSignLinkedHandover ? 0.55 : 0.0) - Lap1BrkLungePen;

                FLatticeCandidate& C7 = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
                C7.Maneuver = EManeuverType::OverUnderCutback;
                C7.LaneSlot = (SignO4 == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
                C7.TargetTrackLatM = FMath::Clamp(RawO4, -CutBound, CutBound);
                C7.BlendRateMps = 2.8;
                C7.PassSign = SignO4;
                C7.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C7.bValid = true;
                C7.CostIntent = -UO4;
                C7.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, C7.TargetTrackLatM, 0.0, PassTransLenM);
            }
        }

        // Proactive V-Line Setup & Exit-Straightening Latch (C7).
        FLatticeCandidate& C7Pro = Out.Candidates[int32(ELatticeCandidateId::SwitchbackCutback)];
        const bool bVLineLatchLive = (LatticeMem.ProactiveVLineExitLatchS > 0.0) && C0 && C0->bValid
            && (C0->CornerId == LatticeMem.ProactiveVLineCornerId) && (DistToApexM <= 14.0) && (C0->DistToExitM > 0.0);
        if (!C7Pro.bValid && (Horizon.bProactiveVLineSetupActive || bVLineLatchLive)
            && !bLap1ZipperFunnel && !bHardSweeperOrPinch && !bHardNarrow3Wide && !bInDeadlockCool
            && (InsideSign != 0) && Input.TrackPreview)
        {
            const bool bLateApex = (DistToApexM <= 14.0) && (!C0 || C0->DistToExitM > 0.0);
            const double VBound = FMath::Max(1.5, SafeHalfW - 0.95);
            const double SetupOff = Horizon.bProactiveVLineSetupActive ? Horizon.ProactiveVLineOffsetM : LatticeMem.ProactiveVLineSetupOffM;
            const int32 VInside = (LatticeMem.ProactiveVLineInsideSign != 0 && bVLineLatchLive) ? LatticeMem.ProactiveVLineInsideSign : InsideSign;
            double RawVLat = Input.PlannedLineLatM + SetupOff * SmoothStepRange(14.0, 30.0, DistToApexM);
            if (bLateApex)
            {
                const double ExitProg = 1.0 - SmoothStepRange(0.0, 36.0, C0 ? FMath::Max(0.0, C0->DistToExitM) : 0.0);
                RawVLat = Input.PlannedLineLatM + double(VInside) * 0.14 * FMath::Sin(UE_DOUBLE_PI * ExitProg);
            }
            const double VTargetLat = FMath::Clamp(RawVLat, -VBound, VBound);
            const FCandidateLaneSafety VSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, VTargetLat, 2.0, Cfg.CandidateMinDoorClearanceM + 0.15, ClosestAhead->CarIndex, Cfg.CandidateFeasibilityHorizonS);
            if (VSafe.bCorridorOpen && VSafe.MinTtcS >= 1.35)
            {
                const double BaseU = AttackTierScale * (0.46 + 0.42 * C0ExitScore + 0.18 * FMath::Max(0.0, LineStyleVU)) - Lap1BrkLungePen - AttackTierPen;
                C7Pro.Maneuver = EManeuverType::OverUnderCutback;
                C7Pro.LaneSlot = bLateApex ? ELaneSlot::Inside : ELaneSlot::Outside;
                C7Pro.TargetTrackLatM = VTargetLat;
                C7Pro.BlendRateMps = 1.9;
                C7Pro.PassSign = bLateApex ? VInside : OutsideSign;
                C7Pro.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C7Pro.bUseCenterlineLat = false;
                C7Pro.bValid = true;
                C7Pro.CostIntent = -(bLateApex ? FMath::Max(BaseU, AttackTierScale * 0.72 - AttackTierPen) : BaseU);
                C7Pro.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, VTargetLat, 0.0, BaseTransLenM);
            }
        }

        // --- C6: CleanAirWakeEscape (pre-entry high-speed sweeper band 95-180 m) ---
        const bool bPreEntryBand = !Input.bHasTrackSamples
            || (C0 && C0->DistToEntryM >= 95.0 && C0->DistToEntryM <= 180.0 && Input.NearCurvAbs < 0.0045);
        if (Horizon.bDirtyAirEscapeActive && Input.TrackPreview && !bLap1HairpinSurvival && bPreEntryBand)
        {
            const double EscBound = FMath::Max(1.5, SafeHalfW - 0.55);
            const double EscLat = FMath::Clamp(Input.PlannedLineLatM + FMath::Clamp(Horizon.DirtyAirEscapeOffsetM, -0.85, 0.85), -EscBound, EscBound);
            const FCandidateLaneSafety EscSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, EscLat, 1.6, Cfg.CandidateMinDoorClearanceM + 0.25, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
            if (EscSafe.bCorridorOpen && EscSafe.MinTtcS >= 1.50)
            {
                FLatticeCandidate& C6 = Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)];
                C6.Maneuver = EManeuverType::DirtyAirEscape;
                C6.TargetTrackLatM = EscLat;
                C6.BlendRateMps = 1.6;
                C6.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                C6.bUseCenterlineLat = false;
                C6.bValid = true;
                C6.CostIntent = -0.58;
                C6.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, EscLat, 0.0, BaseTransLenM);
            }
        }
    }

    // --- C6 Wet-Line / Dynamic Dry-Line Scanner (Stateful Schmitt hysteresis + 2.0 s side-hold) ---
    const bool bWetLineStartSilence = (Input.LapCount == 0) && (Input.TotalProgressM < 260.0)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25 || Field.NumNeighbors > 0 || Ego.StationM < 260.0);
    const bool bInWetTurnInZone = (Input.NearCurvAbs >= PhysConst.CurvCornerInvM)
        || (Input.MidCurvAbs >= PhysConst.CurvMidCornerInvM)
        || (C0 && C0->bValid && C0->DistToEntryM <= 45.0 && C0->MinApexSpeedMps <= 40.0);
    if (bWetFieldActive && !bWetLineStartSilence && !LaunchHom.bActive && !bLap1ZipperFunnel && !ClosestSide
        && !bInWetTurnInZone && !Horizon.bHighSpeedSweeperAhead
        && !Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)].bValid
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        const double WetEdgeInsetM = FMath::Lerp(WetGripCal::WetEdgeMarginDryM, WetGripCal::WetEdgeMarginFullWetM, FMath::Clamp(WetField->MeanTrackWetness, 0.0, 1.0));
        const double WetScanBoundM = FMath::Max(1.0, FMath::Min(SafeHalfW, Input.RawHalfWidthM - Ego.HalfWidthM - WetEdgeInsetM));
        constexpr int32 WetProbeNodes[4] = { 1, 3, 4, 6 };
        const double CombWLead = ClosestAhead ? (Ego.HalfWidthM + ClosestAhead->HalfWidthM) : 2.0;

        bool bBypassSideHold = false;
        if (LatticeMem.bWetLineLatched)
        {
            for (int32 NodeIdx : WetProbeNodes)
            {
                const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[NodeIdx];
                const double CurLat = FMath::Clamp(LatticeMem.LastWetLineLatM, -(RN.HalfWidthM - Ego.HalfWidthM - WetEdgeInsetM), +(RN.HalfWidthM - Ego.HalfWidthM - WetEdgeInsetM));
                const FWheelTrackWetGripSample CurWS = WetGripCal::SampleWheelTracks(
                    *WetField, RN.StationM, CurLat, WetHalfTrackM, RN.HalfWidthM, FMath::Max(12.0, RN.RefSpeedMps),
                    WetDryMu, WetWetMu, WetNomLoadN, WetTireWidthM, WetDrainSpec, bWetPlanBaked, -1.0, -1.0, false);
                if (CurWS.MaxWaterDepthMm > WetDrainSpec.DrainThresholdMm + 0.80) { bBypassSideHold = true; break; }
            }
            if (!bBypassSideHold && Field.NumNeighbors > 0 && Input.TrackPreview)
            {
                const FCandidateLaneSafety CurSafe = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LatticeMem.LastWetLineLatM, 1.35, Cfg.CandidateMinDoorClearanceM + 0.15, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
                bBypassSideHold = !CurSafe.bCorridorOpen || CurSafe.MinTtcS < 1.25;
            }
        }
        const bool bEnforceSideHold = LatticeMem.bWetLineLatched && (LatticeMem.WetLineSideHoldTimerS > 0.0)
            && (LatticeMem.WetLineCommittedSideSign != 0) && !bBypassSideHold;

        struct FWetLaneEval { double Score = -1.e9; double MeanMu = 1.0; double MaxDepthMm = 0.0; };
        auto ScoreWetLane = [&](double CandLatM) -> FWetLaneEval
        {
            FWetLaneEval Ev;
            double ScoreSum = 0.0, MuSum = 0.0, MaxDepth = 0.0;
            for (int32 NodeIdx : WetProbeNodes)
            {
                const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[NodeIdx];
                const double NBnd = FMath::Max(1.0, RN.HalfWidthM - Ego.HalfWidthM - WetEdgeInsetM);
                const double NLat = FMath::Clamp(CandLatM, -NBnd, +NBnd);
                const FWheelTrackWetGripSample WS = WetGripCal::SampleWheelTracks(
                    *WetField, RN.StationM, NLat, WetHalfTrackM, RN.HalfWidthM, FMath::Max(12.0, RN.RefSpeedMps),
                    WetDryMu, WetWetMu, WetNomLoadN, WetTireWidthM, WetDrainSpec, bWetPlanBaked, -1.0, -1.0, false);
                const double EffMu = FMath::Clamp(WS.MuEffMean - WetGripCal::LatticeSplitMuPenaltyWeight * WS.AbsSplitMu, 0.14, 1.25);
                const double Dev = FMath::Abs(NLat - RN.PlanLatM);
                ScoreSum += FMath::Sqrt(EffMu) - (0.006 * Dev + 0.014 * SmoothStepRange(0.004, 0.018, FMath::Abs(RN.SignedCurvInvM)) * Dev * Dev);
                MuSum += EffMu;
                MaxDepth = FMath::Max(MaxDepth, WS.MaxWaterDepthMm);
            }
            const double ContRef = LatticeMem.bWetLineLatched ? LatticeMem.LastWetLineLatM : N0;
            double Avg = ScoreSum * 0.25 - (LatticeMem.bWetLineLatched ? 0.028 : 0.007) * FMath::Abs(CandLatM - ContRef);
            if (LeadSprayFactor > 0.15 && ClosestAhead && FMath::Abs(CandLatM - ClosestAhead->LateralM) >= 0.5 * CombWLead)
                Avg += 0.045 * LeadSprayFactor;
            Ev.Score = Avg; Ev.MeanMu = MuSum * 0.25; Ev.MaxDepthMm = MaxDepth;
            return Ev;
        };

        const double NomLat = FMath::Clamp(Input.PlannedLineLatM, -WetScanBoundM, WetScanBoundM);
        const FWetLaneEval NomEv = ScoreWetLane(NomLat);
        double BestLat = NomLat;
        FWetLaneEval BestEv = NomEv;
        auto TryLane = [&](double CandLatM)
        {
            if (bEnforceSideHold && (CandLatM * double(LatticeMem.WetLineCommittedSideSign) < -0.25)) return;
            const FWetLaneEval Ev = ScoreWetLane(CandLatM);
            if (Ev.Score > BestEv.Score) { BestEv = Ev; BestLat = CandLatM; }
        };
        const double StepM = (WetScanBoundM * 1.90) / 4.0;
        for (int32 I = 0; I < 5; ++I) TryLane(FMath::Clamp(-0.95 * WetScanBoundM + double(I) * StepM, -WetScanBoundM, WetScanBoundM));
        if (LatticeMem.bWetLineLatched) TryLane(FMath::Clamp(LatticeMem.LastWetLineLatM, -WetScanBoundM, WetScanBoundM));
        const double BaseBest = BestLat;
        TryLane(FMath::Clamp(BaseBest - 0.45 * StepM, -WetScanBoundM, WetScanBoundM));
        TryLane(FMath::Clamp(BaseBest + 0.45 * StepM, -WetScanBoundM, WetScanBoundM));

        const double MaxRelM = FMath::Lerp(2.8, 1.8, SmoothStepRange(0.003, 0.015, FMath::Max(Input.NearCurvAbs, Input.MidCurvAbs)));
        const double RawWetLat = FMath::Clamp(Input.PlannedLineLatM + FMath::Clamp(BestLat - Input.PlannedLineLatM, -MaxRelM, MaxRelM), -WetScanBoundM, WetScanBoundM);
        const bool bSprayPeek = (LeadSprayFactor > 0.25 && ClosestAhead && FMath::Abs(RawWetLat - ClosestAhead->LateralM) >= 0.5 * CombWLead);
        const bool bStraightQuiet = (FMath::Max(Input.NearCurvAbs, Input.MidCurvAbs) < 0.0022) && !bSprayPeek
            && (NomEv.MaxDepthMm < WetDrainSpec.DrainThresholdMm) && (FMath::Abs(BestEv.MeanMu - NomEv.MeanMu) < 0.03);
        const bool bWantsWet = !bStraightQuiet && ((BestEv.Score > NomEv.Score + (LatticeMem.bWetLineLatched ? 0.008 : 0.022)) || bSprayPeek);

        if (bWantsWet)
        {
            bool bClear = true;
            if (Field.NumNeighbors > 0 && Input.TrackPreview)
            {
                const FCandidateLaneSafety SafeW = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RawWetLat, 1.35, Cfg.CandidateMinDoorClearanceM + 0.15, INDEX_NONE, Cfg.CandidateFeasibilityHorizonS);
                bClear = SafeW.bCorridorOpen && SafeW.MinTtcS >= 1.25;
            }
            if (bClear)
            {
                double FinalLat = RawWetLat;
                if (!LatticeMem.bWetLineLatched)
                {
                    LatticeMem.bWetLineLatched = true;
                    LatticeMem.SmoothedWetTargetLatM = RawWetLat;
                    LatticeMem.WetLineCommittedSideSign = (RawWetLat >= 0.0) ? +1 : -1;
                    LatticeMem.WetLineSideHoldTimerS = 2.0;
                }
                else
                {
                    const double Lpf = FMath::Lerp(LatticeMem.SmoothedWetTargetLatM, RawWetLat, SafeDt / (0.65 + SafeDt));
                    FinalLat = FMath::Clamp(LatticeMem.SmoothedWetTargetLatM + FMath::Clamp(Lpf - LatticeMem.SmoothedWetTargetLatM, -1.35 * SafeDt, 1.35 * SafeDt), -WetScanBoundM, WetScanBoundM);
                    const int32 NewSign = (FinalLat >= 0.0) ? +1 : -1;
                    if (LatticeMem.WetLineCommittedSideSign != 0 && NewSign != LatticeMem.WetLineCommittedSideSign) LatticeMem.WetLineSideHoldTimerS = 2.0;
                    LatticeMem.WetLineCommittedSideSign = NewSign;
                    LatticeMem.SmoothedWetTargetLatM = FinalLat;
                }
                LatticeMem.LastWetLineLatM = FinalLat;
                FLatticeCandidate& C6G = Out.Candidates[int32(ELatticeCandidateId::CleanAirWakeEscape)];
                C6G.Maneuver = bSprayPeek ? EManeuverType::DirtyAirEscape : EManeuverType::Clear;
                C6G.TargetTrackLatM = FinalLat;
                C6G.BlendRateMps = 1.35;
                C6G.PrimaryOpponentIndex = bSprayPeek ? ClosestAhead->CarIndex : INDEX_NONE;
                C6G.bUseCenterlineLat = true;
                C6G.bValid = true;
                C6G.CostIntent = bSprayPeek ? (-WetGripCal::SprayPeekCostBonus * LeadSprayFactor) : 0.0;
                C6G.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, FinalLat, 0.0, BaseTransLenM);
            }
        }
        else { LatticeMem.bWetLineLatched = false; LatticeMem.WetLineCommittedSideSign = 0; }
    }
    else if (!bWetFieldActive || bInWetTurnInZone)
    {
        LatticeMem.bWetLineLatched = false;
        LatticeMem.WetLineCommittedSideSign = 0;
    }

    // --- C5: DefensiveCover (D1 ProactiveInside / D2 MidTrackSqueeze / D3 ExitProtection / D4 MirrorMgmt) ---
    if (!LaunchHom.bActive && !ClosestSide && ClosestBehind && InsideSign != 0
        && !Input.bBlueFlagYieldActive && !Input.bDisableAttackDefense)
    {
        int32 NumRearThreats = 0;
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
            if (Field.Neighbors[I].InitialDsM < 0.0 && Field.Neighbors[I].InitialBumperGapM >= 4.0 && Field.Neighbors[I].InitialBumperGapM <= 42.0) ++NumRearThreats;

        const bool bBlockedAhead = ClosestAhead && (BestAheadGapM < 11.0)
            && (((ClosestAhead->LateralM - Input.PlannedLineLatM) * InsideSign > 0.5) || FMath::Abs(ClosestAhead->LateralM - Ego.LateralM) < 2.4);
        const bool bRearQThreat = (Field.ClosestRearLeftIdx != INDEX_NONE && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < 6.0)
            || (Field.ClosestRearRightIdx != INDEX_NONE && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < 6.0);
        const bool bBrakingLock = (Ego.AccelMps2 < -1.2);
        const double C0PassDef = C0 ? C0->OvertakeScore : 0.60;
        const double C0ExitDef = C0 ? C0->ExitLeverageScore : 0.30;
        const double C0EnergyDef = C0 ? C0->BrakingEnergyJPerKg : 900.0;
        const double DistToBrakeDef = C0 ? C0->DistToBrakeM : 140.0;
        const double DistToEntryDef = C0 ? C0->DistToEntryM : 160.0;
        const double DistToApexDef = C0 ? C0->DistToApexM : 190.0;
        const double DistToExitDef = C0 ? C0->DistToExitM : 220.0;
        const double DefBound = FMath::Max(1.5, SafeHalfW - 0.15);
        const bool bHighAeroSBendGuard = Input.bHasTrackSamples && (Ego.SpeedMps >= 50.0)
            && C0 && (C0->DistToEntryM <= YellowFlagScanWindowM) && (C0->PeakAeroLatG >= 1.30) && (C0->MinApexSpeedMps >= 36.0);

        const bool bTightChicane = C0 && C0->bIsHairpinOrChicane;
        const double CornerProtectBound = FMath::Max(1.5, SafeHalfW - 0.25);
        const double TightInsideCap = bTightChicane ? FMath::Max(1.2, CornerProtectBound - 1.35) : (CornerProtectBound - 0.25);
        const double InsideApexLat = FMath::Clamp(
            InsideSign * FMath::Min(TightInsideCap, FMath::Max(bTightChicane ? FMath::Min(2.15, TightInsideCap) : 2.15, FMath::Abs(Ego.LateralM))),
            -CornerProtectBound, CornerProtectBound);
        const bool bAlreadyInside = ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 0.85)
            || ((Ego.LateralM * InsideSign) >= 0.80) || (FMath::Abs(Ego.LateralM - InsideApexLat) < 1.35);
        const bool bHasDefCommitted = (Input.DefendMovesUsedThisStraight >= 1) || (Input.PrevExitProtectTimerS > 0.0);
        const bool bLinkedRelease = bTightChicane && Horizon.bOppositeSignLinkedHandover && (DistToApexDef <= 22.0);

        const bool bSmoothApexBlend = !bRearQThreat && !bBlockedAhead && !bLap1ZipperFunnel && !bLinkedRelease
            && C0 && bHasDefCommitted && bAlreadyInside && (BestBehindGapM >= 3.5 && BestBehindGapM <= 28.0)
            && (DistToApexDef <= 32.0) && (DistToExitDef > 8.0);
        const bool bCanD3 = !bRearQThreat && !bBlockedAhead && !bLap1ZipperFunnel && !bLinkedRelease
            && (BestBehindGapM >= 4.0 && BestBehindGapM < 20.0)
            && C0 && (C0ExitDef >= 0.42 || (C0EnergyDef >= 550.0 && Input.DefendMovesUsedThisStraight >= 1))
            && (DistToEntryDef <= 75.0 && DistToExitDef > 8.0) && bHasDefCommitted && (!bBrakingLock || bAlreadyInside);
        const bool bHoldInBrake = bBrakingLock && !bRearQThreat && !bLap1ZipperFunnel
            && (Input.DefendMovesUsedThisStraight >= 1) && ((Ego.LateralM - Input.PlannedLineLatM) * InsideSign >= 1.0)
            && (BestBehindGapM >= 3.5 && BestBehindGapM <= 28.0) && C0 && (DistToApexDef > 32.0) && (DistToBrakeDef <= 125.0);

        const double DefBaseDecel = (Input.TrackPreview && Input.TrackPreview->VehicleCapability.bValid)
            ? Input.TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2 : Cfg.CbfFallbackBrakeDecelMps2;
        const double DefApexV = (C0 && C0->bValid && DistToBrakeDef <= 185.0) ? C0->MinApexSpeedMps : ClosestBehind->SpeedMps;
        const double RearWake = FTourAISpatialField::ComputeWakeFactor(BestBehindGapM, FMath::Abs(ClosestBehind->LateralM - Ego.LateralM), ClosestBehind->SpeedMps, Ego.HalfWidthM);
        const double AdaptiveDefRangeM = (Input.LapCount >= 1)
            ? FMath::Clamp(ComputeAdaptiveAttackEvalRangeM(ClosestBehind->SpeedMps, DefApexV, DefBaseDecel, DefBaseDecel, FMath::Max(0.0, ClosestBehind->SpeedMps - Ego.SpeedMps), RearWake, 0.72, 0.0), 22.0, 36.0)
            : 32.0;

        if (bSmoothApexBlend || bCanD3 || bHoldInBrake)
        {
            FLatticeCandidate& C5 = Out.Candidates[int32(ELatticeCandidateId::DefensiveCover)];
            if (bSmoothApexBlend)
            {
                const double W = FMath::Max(0.25, 1.0 - SmoothStepRange(4.0, 32.0, DistToApexDef));
                C5.Maneuver = EManeuverType::ExitProtectionDefense;
                C5.TargetTrackLatM = FMath::Clamp(FMath::Lerp(Ego.LateralM, InsideApexLat, W), -CornerProtectBound, CornerProtectBound);
                C5.BlendRateMps = 1.60;
                C5.CostIntent = -1.20;
            }
            else if (bCanD3)
            {
                C5.Maneuver = EManeuverType::ExitProtectionDefense;
                C5.TargetTrackLatM = bBrakingLock ? FMath::Clamp(Ego.LateralM, -CornerProtectBound, CornerProtectBound) : InsideApexLat;
                C5.BlendRateMps = bBrakingLock ? 0.0 : 1.60;
                C5.CostIntent = -1.10;
            }
            else
            {
                C5.Maneuver = IsDefensivePlay(Input.PrevActiveManeuver) ? Input.PrevActiveManeuver : EManeuverType::ProactiveOneMoveInside;
                C5.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -DefBound, DefBound);
                C5.BlendRateMps = 0.0;
                C5.CostIntent = -1.15;
            }
            C5.LaneSlot = ELaneSlot::Inside;
            C5.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            C5.DefendShiftAppliedM = FMath::Abs(C5.TargetTrackLatM - Input.PlannedLineLatM);
            C5.bValid = true;
            C5.Poly = FQuinticLateralPoly::Solve(N0, bHoldInBrake ? 0.0 : NPrime0, bHoldInBrake ? 0.0 : NDoublePrime0, C5.TargetTrackLatM, 0.0, BaseTransLenM);
        }
        else if (!bBrakingLock && !bRearQThreat && !bBlockedAhead && !bLap1ZipperFunnel && !bLap1HairpinSurvival
            && !Horizon.bHighSpeedSweeperAhead && !bHighAeroSBendGuard
            && BestBehindGapM >= 4.0 && BestBehindGapM <= AdaptiveDefRangeM && Ego.AccelMps2 > -1.0 && Input.NearCurvAbs < 0.0055)
        {
            const double BehindDs = BestBehindGapM + Ego.EffectiveRearOverhangM() + ClosestBehind->EffectiveFrontOverhangM();
            const double BehindPhaseS = FMath::Clamp(BehindDs / FMath::Max(ClosestBehind->SpeedMps, 12.0), 0.0, 0.45);
            const double RawCloseMps = ClosestBehind->SpeedMps - Ego.SpeedMps;
            const double TrueCloseMps = RawCloseMps + FMath::Clamp(Ego.AccelMps2, -16.0, 10.0) * BehindPhaseS;
            const bool bTowThreat = (BestBehindGapM < 26.0) && (FMath::Abs(ClosestBehind->LateralM - Ego.LateralM) < 3.0) && (Ego.SpeedMps > 32.0);
            const bool bPassZone = ((C0PassDef >= 0.22 || C0EnergyDef >= 420.0) && DistToBrakeDef >= 8.0 && DistToBrakeDef <= 340.0)
                || (!Input.bHasTrackSamples && AbsUpcomingK < 0.0055);
            const bool bThreatened = bPassZone && ((RawCloseMps > 0.25 && TrueCloseMps > 0.15)
                || (bTowThreat && BestBehindGapM < 22.0 && RawCloseMps > 0.02)
                || (BestBehindGapM < 15.0 && RawCloseMps > -0.45));

            Out.bThreatenedDefenseApproach = bThreatened;
            if (bThreatened || Input.PrevDefendHoldTimerS > 0.0)
            {
                // Propose C5 cleanly; single authoritative FIA Rule 2 enforcement lives in EnforceFIAContract.
                const double DefTier = (Input.DifficultyTier >= 2) ? 1.0 : ((Input.DifficultyTier == 1) ? 0.72 : 0.45);
                const double EffDef = FMath::Clamp(FMath::Max(Input.DefenseAssertiveness, Input.DriverDNA.DefenseCommitment) * Horizon.DefenseAssertivenessScale * DefTier, 0.15, 1.0);
                EManeuverType DefPlay = Input.PrevActiveManeuver;
                double ShiftM = Input.PrevDefendShiftM;

                if (Input.PrevDefendHoldTimerS <= 0.0)
                {
                    const double AnchorCap = bTightChicane ? TightInsideCap : FMath::Max(0.8, DefBound - 0.30);
                    const double AvailShift = FMath::Max(1.60, (InsideSign * AnchorCap - Input.PlannedLineLatM) * InsideSign);
                    if (NumRearThreats >= 2 && BestBehindGapM <= 26.0)
                    {
                        DefPlay = EManeuverType::MultiCarMirrorManagement;
                        ShiftM = InsideSign * FMath::Min(AvailShift, FMath::Clamp(2.20 + 0.90 * EffDef, 2.10, 3.25));
                    }
                    else if (C0ExitDef >= 0.42 && RawCloseMps < 1.35 && BestBehindGapM >= 10.5 && Input.DriverDNA.DefenseCommitment < 0.85)
                    {
                        DefPlay = EManeuverType::MidTrackSqueeze;
                        ShiftM = InsideSign * FMath::Min(AvailShift, FMath::Clamp(2.05 + 0.95 * EffDef, 2.00, 3.10));
                    }
                    else
                    {
                        DefPlay = EManeuverType::ProactiveOneMoveInside;
                        ShiftM = InsideSign * FMath::Min(AvailShift, FMath::Clamp(2.35 + 1.20 * EffDef, 2.35, 3.55));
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
                C5.bValid = true;
                C5.CostIntent = -1.15;
                C5.Poly = FQuinticLateralPoly::Solve(N0, NPrime0, NDoublePrime0, TargetLat, 0.0, BaseTransLenM);
            }
        }
    }

    // Ensure at least one valid fallback candidate exists (single authoritative FIA enforcement runs in EnforceFIAContract).
    bool bAnyValid = false;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates - 1; ++CIdx)
        if (Out.Candidates[CIdx].bValid && !Out.Candidates[CIdx].bMasked) { bAnyValid = true; break; }
    if (!bAnyValid)
    {
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bValid = true;
        Out.Candidates[int32(ELatticeCandidateId::HoldCurrentCorridor)].bMasked = false;
    }

    // -------------------------------------------------------------------------
    // 4. Evaluate Pure-Physical Cost Function J(T) Across All Valid Candidates:
    //    Time loss Delta_t [s], normalized lateral jerk energy, continuous barrier
    //    margins (h_track, h_car), driver DNA preference, and continuity hysteresis.
    // -------------------------------------------------------------------------
    TStaticArray<double, LatticeHorizonNodes> NodeEdgeWetL, NodeEdgeWetR, C0WetLatM, C0WetEffMu;
    bool bHasC0WetCache = false;
    if (bWetFieldActive)
    {
        for (int32 K = 0; K < LatticeHorizonNodes; ++K)
        {
            const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
            NodeEdgeWetL[K] = WetField->QuerySurfaceWetnessAndGrip(RN.StationM, -(RN.HalfWidthM - 0.10), RN.HalfWidthM).WetnessFrac;
            NodeEdgeWetR[K] = WetField->QuerySurfaceWetnessAndGrip(RN.StationM, +(RN.HalfWidthM - 0.10), RN.HalfWidthM).WetnessFrac;
            C0WetLatM[K] = 0.0; C0WetEffMu[K] = 1.0;
        }
    }

    double MinHorizonTimeS = PhysConst.HugeCost;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;

        double TravelTimeS = 0.0, PrevDs = 0.0, JerkSum = 0.0, EdgeSum = 0.0, MaxCarPen = 0.0;
        double MinCarClear = PhysConst.LargeClearanceM, MinCandTtc = PhysConst.LargeTimeS, WorstEdge = PhysConst.LargeClearanceM;
        double ExitSpeedMps = SafeSpeedMps;
        const bool bIsNominal = (Cand.Id == ELatticeCandidateId::NominalRacingLine);

        for (int32 K = 0; K < LatticeHorizonNodes; ++K)
        {
            const FrenetDetail::FHorizonRoadNode& RN = RoadNodes[K];
            const double Ds = RN.DsM;
            const double StepDs = FMath::Max(0.5, Ds - PrevDs);
            PrevDs = Ds;

            const double LatK = Cand.Poly.EvalPos(Ds);
            const double CurvLatK = Cand.Poly.EvalCurv(Ds);
            const double JerkLatK = Cand.Poly.EvalThirdDeriv(Ds) * SafeSpeedMps * SafeSpeedMps * SafeSpeedMps;

            const double NormJerk = JerkLatK / Cfg.RefLateralJerkMps3;
            JerkSum += FMath::Min(9.0, NormJerk * NormJerk);

            double EdgeWetK = 0.0;
            double EdgeLegalM = 0.18;
            if (bWetFieldActive)
            {
                EdgeWetK = (LatK >= 0.0) ? NodeEdgeWetR[K] : NodeEdgeWetL[K];
                EdgeLegalM = FMath::Lerp(WetGripCal::WetEdgeMarginDryM, WetGripCal::WetEdgeMarginFullWetM, FMath::Clamp(EdgeWetK, 0.0, 1.0));
            }
            const double HTrackK = FMath::Max(1.0, RN.HalfWidthM - Ego.HalfWidthM - EdgeLegalM) - FMath::Abs(LatK);
            WorstEdge = FMath::Min(WorstEdge, HTrackK);
            if (!bIsNominal || (bWetFieldActive && EdgeWetK > 0.15))
            {
                const double EdgeBandM = 0.90 * Ego.HalfWidthM;
                if (HTrackK < EdgeBandM)
                {
                    const double R = FMath::Clamp(1.0 - HTrackK / EdgeBandM, 0.0, 2.5);
                    EdgeSum += R * R;
                }
            }

            const double Denom = FMath::Max(0.35, 1.0 - RN.SignedCurvInvM * LatK);
            const double EffK = FMath::Abs((RN.SignedCurvInvM + CurvLatK) / Denom);
            const double BaseK = FMath::Abs(RN.SignedCurvInvM);
            double NodeSpeedMps = RN.RefSpeedMps;
            if (BaseK > 0.0025 && EffK > BaseK * 1.03)
                NodeSpeedMps *= FMath::Clamp(FMath::Sqrt(BaseK / EffK), 0.78, 1.0);

            if (bWetFieldActive)
            {
                double EffMu = 1.0;
                if (!bIsNominal && bHasC0WetCache && FMath::Abs(LatK - C0WetLatM[K]) <= 0.15)
                {
                    EffMu = C0WetEffMu[K];
                }
                else
                {
                    const FWheelTrackWetGripSample WN = WetGripCal::SampleWheelTracks(
                        *WetField, RN.StationM, LatK, WetHalfTrackM, RN.HalfWidthM, FMath::Max(12.0, NodeSpeedMps),
                        WetDryMu, WetWetMu, WetNomLoadN, WetTireWidthM, WetDrainSpec, bWetPlanBaked, -1.0, -1.0, false);
                    EffMu = FMath::Clamp(WN.MuEffMean - WetGripCal::LatticeSplitMuPenaltyWeight * WN.AbsSplitMu, 0.14, 1.25);
                    if (bIsNominal) { C0WetLatM[K] = LatK; C0WetEffMu[K] = EffMu; }
                }
                NodeSpeedMps *= FMath::Clamp(FMath::Sqrt(EffMu), 0.42, 1.12);
            }
            if (BaseK < 0.0035)
            {
                const double TowDecay = 1.0 - SmoothStepRange(1.2, 3.0, RN.TimeS);
                const bool bEarlyWakeLoss = !bIsNominal && (Cand.Id == ELatticeCandidateId::InsideAttack || Cand.Id == ELatticeCandidateId::OutsideSweep)
                    && (Cand.Maneuver != EManeuverType::DummyFeint) && (ActiveTowStayW > 1.e-4);
                const double WakeScale = bEarlyWakeLoss ? (1.0 - ActiveTowStayW * 0.75) : 1.0;
                NodeSpeedMps += ComputedAeroDraft * Cfg.SlipstreamFreeSpeedMaxGainMps * TowDecay * WakeScale
                    + FMath::Clamp(Ego.SpeedMps - RN.RefSpeedMps, 0.0, 3.0) * (1.0 - SmoothStepRange(0.5, 2.5, RN.TimeS));
            }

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

                const double BlockRangeM = (BaseK < 0.0035) ? 32.0 : 18.0;
                const bool bAheadInBlock = (DsAtK > CombLen * 0.4 && DsAtK < BlockRangeM)
                    || (Nb.InitialDsM > 0.0 && Nb.InitialBumperGapM < BlockRangeM && DsAtK > -CombLen && DsAtK <= CombLen * 0.4);
                const bool bCutUnder = (Cand.Id == ELatticeCandidateId::SwitchbackCutback) && !Out.bGracefulTurnInAbort
                    && Horizon.bLeadDefendingInside && (Nb.CarIndex == Cand.PrimaryOpponentIndex) && (RN.TimeS >= 1.0);
                if (bAheadInBlock && !bCutUnder && AbsDnK < CombW + 0.65 && Pt.SpeedMps < NodeSpeedMps - 0.15)
                {
                    const double BlockW = 1.0 - SmoothStepRange(CombW + 0.15, CombW + 0.65, AbsDnK);
                    NodeSpeedMps = FMath::Min(NodeSpeedMps, FMath::Lerp(NodeSpeedMps, FMath::Min(NodeSpeedMps, Pt.SpeedMps), BlockW));
                }

                const bool bDraftOnC0 = bIsNominal && !Nb.bLongitudinalOverlapNow && (Nb.InitialDsM > CombLen * 0.8);
                const bool bPassTargetVal = IsOffensivePlay(Cand.Maneuver) && (Cand.Maneuver != EManeuverType::SustainedSideBySide) && (Nb.CarIndex == Cand.PrimaryOpponentIndex);
                if (!bDraftOnC0 && !bPassTargetVal && FMath::Abs(DsAtK) < CombLen + 1.4)
                {
                    const double HCarK = AbsDnK - CombW;
                    MinCarClear = FMath::Min(MinCarClear, HCarK);
                    if (HCarK < Cfg.FiaMandatoryDoorMarginM)
                    {
                        const double Pen = FMath::Clamp((Cfg.FiaMandatoryDoorMarginM - HCarK) / Cfg.FiaMandatoryDoorMarginM, 0.0, 2.5);
                        MaxCarPen = FMath::Max(MaxCarPen, Pen * Pen * 2.0);
                    }
                }
                else if (DsAtK > 0.0 && AbsDnK < CombW + 0.35 && Ego.SpeedMps > Pt.SpeedMps + 0.3)
                {
                    MinCandTtc = FMath::Min(MinCandTtc, FMath::Max(0.1, DsAtK - CombLen) / (Ego.SpeedMps - Pt.SpeedMps));
                }
            }

            if (Cand.Id == ELatticeCandidateId::SwitchbackCutback && !Out.bGracefulTurnInAbort && RN.TimeS >= 1.0
                && ((Horizon.bLeadDefendingInside && BestAheadGapM <= 15.0) || Horizon.bProactiveVLineSetupActive || LatticeMem.ProactiveVLineExitLatchS > 0.0))
            {
                NodeSpeedMps += 1.60 * (Horizon.bLeadDefendingInside ? 1.0 : 0.72) * SmoothStepRange(1.0, 2.0, RN.TimeS);
            }

            NodeSpeedMps = FMath::Max(6.0, NodeSpeedMps);
            TravelTimeS += StepDs / NodeSpeedMps;
            ExitSpeedMps = NodeSpeedMps;
        }
        if (bIsNominal && bWetFieldActive) bHasC0WetCache = true;

        if ((Cand.Id == ELatticeCandidateId::InsideAttack || Cand.Id == ELatticeCandidateId::OutsideSweep)
            && ClosestAhead && AheadPred && C0 && (C0->MinApexSpeedMps < 40.0 || C0->BrakingEnergyJPerKg >= 350.0)
            && C0->DistToBrakeM <= 145.0 && C0->DistToBrakeM > -35.0)
        {
            const bool bCloseWindow = (BestAheadGapM <= 14.0) && Horizon.bInPullOutWindow;
            const double BrakeAdv = FMath::Clamp(
                (Input.DriverDNA.BrakeAggression - 0.55) * 1.4
                + ((AheadPred->FilteredAccelMps2 < -1.2) ? 0.35 : 0.0)
                + (bCloseWindow ? 0.35 : 0.0), 0.0, 1.0);
            const double GapGainW = 1.0 - SmoothStepRange(15.0, (Input.LapCount >= 1) ? Cfg.AdaptiveAttackRangeMaxM : 24.0, BestAheadGapM);
            TravelTimeS = FMath::Max(0.1, TravelTimeS - (bCloseWindow ? 0.26 : 0.16) * BrakeAdv * GapGainW);
        }

        Cand.HorizonTimeS = TravelTimeS;
        Cand.PredictedExitSpeedMps = ExitSpeedMps;
        Cand.CostSmooth = JerkSum / double(LatticeHorizonNodes);
        Cand.CostEdge = EdgeSum / double(LatticeHorizonNodes);
        Cand.CostCar = MaxCarPen;
        Cand.MinCarClearanceM = MinCarClear;
        Cand.MinTtcS = MinCandTtc;
        Cand.WorstEdgeMarginM = WorstEdge;
        Cand.CostHysteresis = (Cand.Id == LatticeMem.LastWinner) ? -1.0 : 0.0;
        MinHorizonTimeS = FMath::Min(MinHorizonTimeS, TravelTimeS);
    }

    int32 BestIdx = int32(ELatticeCandidateId::HoldCurrentCorridor);
    double BestCost = PhysConst.HugeCost;
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
    {
        FLatticeCandidate& Cand = Out.Candidates[CIdx];
        if (!Cand.bValid || Cand.bMasked) continue;
        Cand.CostTime = FMath::Clamp(Cand.HorizonTimeS - MinHorizonTimeS, 0.0, 2.0);
        const double ExitBonus = FMath::Clamp((Cand.PredictedExitSpeedMps - SafeSpeedMps) / 40.0, -0.10, 0.10);
        Cand.TotalCost = Cfg.WeightTimeProgress * (Cand.CostTime - ExitBonus)
            + Cfg.WeightSmoothness * Cand.CostSmooth
            + Cfg.WeightEdgeMargin * Cand.CostEdge
            + Cfg.WeightCarClearance * Cand.CostCar
            + Cfg.WeightIntentDNA * Cand.CostIntent
            + Cfg.WeightHysteresis * Cand.CostHysteresis;
        if (Cand.TotalCost < BestCost) { BestCost = Cand.TotalCost; BestIdx = CIdx; }
    }

    // Non-emergency minimum dwell preventing rapid multi-car candidate chatter (unconditional safety bypass).
    const int32 PrevIdx = int32(LatticeMem.LastWinner);
    if (BestIdx != PrevIdx && PrevIdx >= 0 && PrevIdx < MaxLatticeCandidates && LatticeMem.LastWinnerDwellS < Cfg.NonEmergencyDwellS)
    {
        const FLatticeCandidate& PrevC = Out.Candidates[PrevIdx];
        const FLatticeCandidate& NewC = Out.Candidates[BestIdx];
        const bool bSafetyBypass = Out.bSideBySide || Out.bInLaunchZipper || Out.bTriggered3WideLift || Out.bNarrowSingleFileYield
            || Out.bGracefulTurnInAbort || Field.bYellowFlagAhead || Input.bBlueFlagYieldActive
            || (Field.MinOverallTtcS < 1.50) || (PrevC.MinTtcS < 1.50)
            || (PrevC.MinCarClearanceM < Cfg.FiaMandatoryDoorMarginM) || (PrevC.WorstEdgeMarginM < 0.25)
            || (NewC.Maneuver == EManeuverType::SafeRejoin) || (NewC.Maneuver == EManeuverType::StrategicYield)
            || ((PrevC.TotalCost - BestCost) > 0.90);
        if (PrevC.bValid && !PrevC.bMasked && !bSafetyBypass) { BestIdx = PrevIdx; BestCost = PrevC.TotalCost; }
    }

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
    Out.bHasQuinticPoly = Win.bUseCenterlineLat || (Win.Id != ELatticeCandidateId::NominalRacingLine) || (FMath::Abs(Ego.LateralM - Input.PlannedLineLatM) > 0.08);
    Out.BlendRateMps = Win.BlendRateMps;
    Out.UtilityScore = -Win.CostIntent;
    Out.DefendShiftAppliedM = Win.DefendShiftAppliedM;
    Out.PassSign = Win.PassSign;
    Out.PrimaryOpponentIndex = Win.PrimaryOpponentIndex;
    Out.bUseCenterlineLat = Win.bUseCenterlineLat;
    Out.bCutbackSetupCap = Win.bCutbackSetupCap;
    Out.bCommittedHold = (Input.PrevAttackCommitTimerS > 0.0) && !Out.bGracefulTurnInAbort
        && (Win.Id == ELatticeCandidateId::InsideAttack || Win.Id == ELatticeCandidateId::OutsideSweep)
        && (Win.PassSign == Input.PrevCommittedPassSign);
    Out.bActive = (Win.Id != ELatticeCandidateId::NominalRacingLine) || (Win.Maneuver != EManeuverType::Clear);

    if (Win.Id != LatticeMem.LastWinner) LatticeMem.LastWinnerDwellS = 0.0;
    LatticeMem.LastWinner = Win.Id;
    LatticeMem.LastLatCurvInvM = Out.NextTickCurvInvM;

    if (Win.Id == ELatticeCandidateId::SwitchbackCutback && !Win.bUseCenterlineLat && !Out.bGracefulTurnInAbort
        && C0 && C0->bValid && C0->DistToExitM > 0.0 && (Horizon.bProactiveVLineSetupActive || LatticeMem.ProactiveVLineExitLatchS > 0.0))
    {
        LatticeMem.ProactiveVLineCornerId = C0->CornerId;
        if (Horizon.bProactiveVLineSetupActive)
        {
            if (InsideSign != 0) LatticeMem.ProactiveVLineInsideSign = InsideSign;
            if (C0->DistToApexM > 14.0) LatticeMem.ProactiveVLineSetupOffM = Horizon.ProactiveVLineOffsetM;
            LatticeMem.ProactiveVLineExitLatchS = 2.20;
        }
    }
    return Out;
}
}
