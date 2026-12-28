#include "TourAIRecoveryController.h"
#include "TourAISpatialField.h"

namespace TourAI
{
double FTourAIRecoveryController::ComputeMinRearTrafficTtcS(
    double StationM,
    double EgoSpeedMps,
    int32 RejoinSideSign,
    double TrackLengthM,
    const FCarKinematicInput* AllCars,
    int32 NumCars,
    int32 EgoCarIndex)
{
    using namespace RecoveryCal;
    if (!AllCars || NumCars <= 1) return 99.0;

    double MinTtcS = 99.0;
    const double SideSignD = (RejoinSideSign >= 0) ? 1.0 : -1.0;

    for (int32 I = 0; I < NumCars; ++I)
    {
        const FCarKinematicInput& Other = AllCars[I];
        if (Other.CarIndex == EgoCarIndex) continue;

        // Ignore cars on the opposite half-width safely clear of our rejoin edge.
        const bool bOnOppositeHalf = (Other.LateralM * SideSignD) < -RearTrafficSameHalfPadM;
        if (bOnOppositeHalf) continue;

        const double Ds = FTourAISpatialField::WrapStationDeltaM(StationM, Other.StationM, TrackLengthM);
        // Immediate side/front overlap on the same half-width blocks rejoin immediately (TTC = 0).
        if (Ds >= -12.0 && Ds <= RearTrafficOverlapFrontM)
        {
            return 0.0;
        }
        // Rear approaching cars within RearTrafficScanWindowM (160 m).
        if (Ds < 0.0 && Ds >= -RearTrafficScanWindowM)
        {
            const double ClosingMps = Other.SpeedMps - FMath::Max(0.0, EgoSpeedMps);
            if (ClosingMps > 0.5)
            {
                const double GapM = FMath::Max(0.0, -Ds - 4.6);
                const double TtcS = GapM / ClosingMps;
                MinTtcS = FMath::Min(MinTtcS, TtcS);
            }
        }
    }
    return MinTtcS;
}

bool FTourAIRecoveryController::IsTeleportWindowClear(
    double StationM,
    double TrackLengthM,
    const FCarKinematicInput* AllCars,
    int32 NumCars,
    int32 EgoCarIndex)
{
    using namespace RecoveryCal;
    if (!AllCars || NumCars <= 1) return true;

    for (int32 I = 0; I < NumCars; ++I)
    {
        const FCarKinematicInput& Other = AllCars[I];
        if (Other.CarIndex == EgoCarIndex) continue;

        const double Ds = FTourAISpatialField::WrapStationDeltaM(StationM, Other.StationM, TrackLengthM);
        if (Ds >= -TeleportClearRearM && Ds <= TeleportClearFrontM)
        {
            return false;
        }
    }
    return true;
}

FAIRecoveryOutput FTourAIRecoveryController::Step(const FAIRecoveryInput& In, FAIRecoveryState& State)
{
    using namespace RecoveryCal;

    FAIRecoveryOutput Out;
    if (In.bStartHold)
    {
        State.Reset();
        return Out;
    }

    const double SafeDt = FMath::Clamp(In.Dt, 1.e-4, 0.25);
    const double AbsHeadingRad = FMath::Abs(In.HeadingErrorRad);
    const double WhiteEdgeM = FMath::Max(1.0, In.TrackHalfWidthM - In.CarHalfWidthM);
    const bool bOffTrack = (FMath::Abs(In.LateralM) > WhiteEdgeM + OffTrackEdgePadM)
        || (In.GravelFraction > GravelTriggerFrac);
    const bool bFlippedOrFallen = (In.ActorUpZ < OverturnedUpZ) || (In.PositionZCm < In.FallOutFloorZCm);

    // Tick post-rejoin gentle yield timer when back in normal racing.
    if (State.Phase == EAIRecoveryPhase::None)
    {
        if (State.RejoinGentleTimerS > 0.0)
        {
            State.RejoinGentleTimerS = FMath::Max(0.0, State.RejoinGentleTimerS - SafeDt);
            const double RefFloorMps = FMath::Max(10.0, In.RefSpeedMps * RejoinRefSpeedFrac);
            if (State.RejoinGentleTimerS > 0.0 || In.SpeedMps < RefFloorMps)
            {
                Out.bGentleRejoinYield = (State.RejoinGentleTimerS > 0.0);
                Out.RejoinTargetLatM = double(State.RejoinSideSign) * FMath::Max(0.5, WhiteEdgeM - RejoinEdgeInsetM);
            }
        }

        // Accumulate trigger dwell timers.
        if (bOffTrack && In.SpeedMps < OffTrackSlowSpeedMps)
            State.OffTrackLowSpeedDwellS += SafeDt;
        else
            State.OffTrackLowSpeedDwellS = 0.0;

        if (AbsHeadingRad > WrongHeadingAngleRad && In.SpeedMps < WrongHeadingSpeedMps)
            State.WrongHeadingDwellS += SafeDt;
        else
            State.WrongHeadingDwellS = 0.0;

        const bool bTriggerOffTrack = (State.OffTrackLowSpeedDwellS >= OffTrackSlowDwellS);
        const bool bTriggerHeading  = (State.WrongHeadingDwellS >= WrongHeadingDwellS);
        const bool bTriggerStall    = (In.StalledSeconds >= StallTriggerS) && (In.SpeedMps < 2.0);

        if (bFlippedOrFallen)
        {
            State.Phase = EAIRecoveryPhase::SafeTeleportFallback;
            State.PhaseTimerS = 0.0;
            State.TotalRecoveryS = 0.0;
            State.RejoinSideSign = (In.LateralM >= 0.0) ? +1 : -1;
        }
        else if (bTriggerOffTrack || bTriggerHeading || bTriggerStall)
        {
            State.PhaseTimerS = 0.0;
            State.TotalRecoveryS = 0.0;
            State.ReverseDistM = 0.0;
            State.bHasReversedEnough = false;
            State.RejoinSideSign = (In.LateralM >= 0.0) ? +1 : -1;
            // Enter Phase 1 (UnstickReverse) whenever heading is bad (> 35 deg) OR stalled against barrier.
            const bool bNeedReverse = (AbsHeadingRad >= ReverseAlignedHeadingRad) || bTriggerStall;
            State.Phase = bNeedReverse ? EAIRecoveryPhase::UnstickReverse : EAIRecoveryPhase::SafeRejoin;
        }
        else
        {
            return Out;
        }
    }

    // Active recovery state (Phase 1..3).
    State.PhaseTimerS += SafeDt;
    State.TotalRecoveryS += SafeDt;
    Out.bRecovering = true;
    Out.bReleaseGravelSteerClamp = true;

    // Immediate Phase 3 escalation on flip, fall-out, or > 6.5 s total recovery timeout.
    if (bFlippedOrFallen || State.TotalRecoveryS > TeleportFallbackTimeoutS)
    {
        State.Phase = EAIRecoveryPhase::SafeTeleportFallback;
    }

    const double TargetEdgeLatM = double(State.RejoinSideSign) * FMath::Max(0.5, WhiteEdgeM - RejoinEdgeInsetM);
    Out.RejoinTargetLatM = TargetEdgeLatM;

    if (State.Phase == EAIRecoveryPhase::UnstickReverse)
    {
        Out.Phase = EAIRecoveryPhase::UnstickReverse;
        Out.bOverrideControls = true;

        // Track actual reverse travel distance.
        if (In.SignedForwardSpeedMps < -0.1)
        {
            State.ReverseDistM += (-In.SignedForwardSpeedMps) * SafeDt;
        }

        const bool bReachedMinReverse = (State.ReverseDistM >= ReverseMinDistM);
        const bool bReachedMaxReverse = (State.ReverseDistM >= ReverseMaxDistM);
        const bool bHeadingAligned = (AbsHeadingRad < ReverseAlignedHeadingRad);
        const bool bReverseDone = (bReachedMinReverse && bHeadingAligned)
            || bReachedMaxReverse
            || (State.PhaseTimerS >= ReversePhaseTimeoutS);

        if (bReverseDone)
        {
            State.bHasReversedEnough = true;
            // Bring reverse motion to a clean stop and shift back to forward gear before Phase 2.
            if (In.CurrentGear < 0)
            {
                if (FMath::Abs(In.SignedForwardSpeedMps) > 1.2)
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = 0.70f;
                    Out.SteerNorm = 0.0f;
                }
                else
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = 0.35f;
                    Out.ShiftRequest = +1; // Return from Reverse (-1) to 1st/Drive (+1)
                }
                return Out;
            }
            State.Phase = EAIRecoveryPhase::SafeRejoin;
            State.PhaseTimerS = 0.0;
        }
        else
        {
            // Engage Reverse (-1) for both GT3 sequential gearbox and SU7 EV negative-torque drive.
            if (In.CurrentGear >= 0)
            {
                if (FMath::Abs(In.SignedForwardSpeedMps) >= ReverseShiftSpeedCeilingMps)
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = 0.75f;
                    Out.SteerNorm = 0.0f;
                }
                else
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = 0.25f;
                    Out.ShiftRequest = -1;
                }
                return Out;
            }

            // Counter-steer in reverse to swing the nose toward the track tangent (and away from the barrier).
            // In reverse, positive steer (+right) swings the nose left (-HeadingErrorRad).
            double DesiredRevSteer = FMath::Clamp(In.HeadingErrorRad * 1.45, -1.0, 1.0);
            if (FMath::Abs(DesiredRevSteer) < 0.35)
            {
                // Ensure decisive full-lock swing away from the outer wall side.
                DesiredRevSteer = (In.LateralM >= 0.0) ? +0.85 : -0.85;
            }
            Out.SteerNorm = float(FMath::Clamp(DesiredRevSteer, -1.0, 1.0));
            const double RevSpeed = FMath::Max(0.0, -In.SignedForwardSpeedMps);
            if (RevSpeed < ReverseMaxSpeedMps)
            {
                const double BaseThr = In.bIsGT3 ? ReverseThrottleGt3 : ReverseThrottleEv;
                const double Taper = FMath::Clamp((ReverseMaxSpeedMps - RevSpeed) / 1.5, 0.25, 1.0);
                Out.Throttle = float(BaseThr * Taper);
                Out.Brake = 0.0f;
            }
            else
            {
                Out.Throttle = 0.0f;
                Out.Brake = 0.25f;
            }
            return Out;
        }
    }

    if (State.Phase == EAIRecoveryPhase::SafeRejoin)
    {
        Out.Phase = EAIRecoveryPhase::SafeRejoin;
        Out.bOverrideControls = true;

        // Guarantee forward gear is engaged.
        if (In.CurrentGear < 0)
        {
            Out.Throttle = 0.0f;
            Out.Brake = 0.50f;
            if (FMath::Abs(In.SignedForwardSpeedMps) < ReverseShiftSpeedCeilingMps)
            {
                Out.ShiftRequest = +1;
            }
            return Out;
        }

        // Check rear 160 m traffic TTC before crossing onto asphalt edge.
        const double MinRearTtcS = ComputeMinRearTrafficTtcS(
            In.StationM, In.SpeedMps, State.RejoinSideSign,
            In.TrackLengthM, In.AllCars, In.NumCars, In.EgoCarIndex);
        Out.MinRearTrafficTtcS = MinRearTtcS;

        const bool bStillOutsideEdge = (FMath::Abs(In.LateralM) > WhiteEdgeM);
        const bool bTrafficBlocking = bStillOutsideEdge && (MinRearTtcS <= RearTrafficMinTtcS);
        State.bWaitingForTraffic = bTrafficBlocking;
        Out.bWaitingForTraffic = bTrafficBlocking;

        // Compute shallow (< 18 deg) merge heading toward same-side edge inset.
        const double LatErrM = TargetEdgeLatM - In.LateralM;
        const double DesiredHeadingRad = FMath::Clamp(LatErrM * 0.14, -RejoinMaxAngleRad, RejoinMaxAngleRad);
        const double HeadingDeltaRad = DesiredHeadingRad - In.HeadingErrorRad;
        Out.SteerNorm = float(FMath::Clamp(HeadingDeltaRad * 1.85, -1.0, 1.0));

        if (bTrafficBlocking)
        {
            // Hold safely at the edge without pulling into oncoming traffic; pause timeout escalation gently.
            Out.Throttle = 0.0f;
            Out.Brake = 0.65f;
            Out.RejoinSpeedCapMps = 0.0;
            // Do not prematurely teleport while patiently yielding to dense race traffic unless stuck > 10 s.
            if (State.TotalRecoveryS > TeleportFallbackTimeoutS - 0.5)
            {
                State.TotalRecoveryS = TeleportFallbackTimeoutS - 0.5;
            }
            return Out;
        }

        const double RejoinSpeedTargetMps = FMath::Min(RejoinMaxSpeedMps,
            FMath::Max(12.0, In.RefSpeedMps * RejoinRefSpeedFrac));
        Out.RejoinSpeedCapMps = RejoinSpeedTargetMps;

        if (In.SpeedMps < RejoinSpeedTargetMps)
        {
            const double SpeedErr = RejoinSpeedTargetMps - In.SpeedMps;
            Out.Throttle = float(FMath::Clamp(0.32 + 0.04 * SpeedErr, 0.25, 0.62));
            Out.Brake = 0.0f;
        }
        else
        {
            Out.Throttle = 0.0f;
            Out.Brake = 0.15f;
        }

        // Complete SafeRejoin once back inside white line with aligned heading (< 22 deg).
        if (!bStillOutsideEdge && AbsHeadingRad < RejoinDoneHeadingRad && In.SpeedMps >= 5.0)
        {
            State.Phase = EAIRecoveryPhase::None;
            State.PhaseTimerS = 0.0;
            State.TotalRecoveryS = 0.0;
            State.OffTrackLowSpeedDwellS = 0.0;
            State.WrongHeadingDwellS = 0.0;
            State.RejoinGentleTimerS = RejoinGentleYieldS;
            State.bWaitingForTraffic = false;
            ++State.RecoveriesCompleted;
            Out.Phase = EAIRecoveryPhase::None;
            Out.bOverrideControls = false;
            Out.bRecovering = false;
            Out.bGentleRejoinYield = true;
        }
        return Out;
    }

    // Phase 3: SafeTeleportFallback — request SelectSafeRecoverySpot ONLY when [-35 m, +20 m] is traffic-clear.
    Out.Phase = EAIRecoveryPhase::SafeTeleportFallback;
    Out.bOverrideControls = true;
    Out.Throttle = 0.0f;
    Out.Brake = 0.85f;
    Out.SteerNorm = 0.0f;
    Out.bRequestSafeTeleport = IsTeleportWindowClear(
        In.StationM, In.TrackLengthM, In.AllCars, In.NumCars, In.EgoCarIndex);
    if (Out.bRequestSafeTeleport)
    {
        ++State.TeleportsExecuted;
    }
    return Out;
}
}
