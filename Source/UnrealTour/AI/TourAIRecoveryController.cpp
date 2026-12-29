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
    const FRecoveryConfig& C = RecoveryCfg;
    if (!AllCars || NumCars <= 1) return PhysConst.LargeTimeS;

    double MinTtcS = PhysConst.LargeTimeS;
    const double SideSignD = (RejoinSideSign >= 0) ? 1.0 : -1.0;

    for (int32 I = 0; I < NumCars; ++I)
    {
        const FCarKinematicInput& Other = AllCars[I];
        if (Other.CarIndex == EgoCarIndex) continue;

        const bool bOnOppositeHalf = (Other.LateralM * SideSignD) < -C.RearTrafficSameHalfPadM;
        if (bOnOppositeHalf) continue;

        const double Ds = FTourAISpatialField::WrapStationDeltaM(StationM, Other.StationM, TrackLengthM);
        if (Ds >= -C.RearTrafficOverlapRearM && Ds <= C.RearTrafficOverlapFrontM)
        {
            return 0.0;
        }
        if (Ds < 0.0 && Ds >= -C.RearTrafficScanWindowM)
        {
            const double ClosingMps = Other.SpeedMps - FMath::Max(0.0, EgoSpeedMps);
            if (ClosingMps > 0.5)
            {
                const double GapM = FMath::Max(0.0, -Ds - C.RearTrafficCarLenM);
                MinTtcS = FMath::Min(MinTtcS, GapM / ClosingMps);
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
    const FRecoveryConfig& C = RecoveryCfg;
    if (!AllCars || NumCars <= 1) return true;

    for (int32 I = 0; I < NumCars; ++I)
    {
        const FCarKinematicInput& Other = AllCars[I];
        if (Other.CarIndex == EgoCarIndex) continue;

        const double Ds = FTourAISpatialField::WrapStationDeltaM(StationM, Other.StationM, TrackLengthM);
        if (Ds >= -C.TeleportClearRearM && Ds <= C.TeleportClearFrontM)
        {
            return false;
        }
    }
    return true;
}

FAIRecoveryOutput FTourAIRecoveryController::Step(const FAIRecoveryInput& In, FAIRecoveryState& State)
{
    const FRecoveryConfig& C = RecoveryCfg;

    FAIRecoveryOutput Out;
    if (In.bStartHold)
    {
        State.Reset();
        return Out;
    }

    const double SafeDt = FMath::Clamp(In.Dt, 1.e-4, PhysConst.Quarter);
    const double AbsHeadingRad = FMath::Abs(In.HeadingErrorRad);
    const double WhiteEdgeM = FMath::Max(1.0, In.TrackHalfWidthM - In.CarHalfWidthM);
    const bool bOffTrack = (FMath::Abs(In.LateralM) > WhiteEdgeM + C.OffTrackEdgePadM)
        || (In.GravelFraction > C.GravelTriggerFrac);
    const bool bFlippedOrFallen = (In.ActorUpZ < C.OverturnedUpZ) || (In.PositionZCm < In.FallOutFloorZCm);

    if (State.Phase == EAIRecoveryPhase::None)
    {
        if (State.RejoinGentleTimerS > 0.0)
        {
            State.RejoinGentleTimerS = FMath::Max(0.0, State.RejoinGentleTimerS - SafeDt);
            const double RefFloorMps = FMath::Max(C.WrongHeadingSpeedMps, In.RefSpeedMps * C.RejoinRefSpeedFrac);
            if (State.RejoinGentleTimerS > 0.0 || In.SpeedMps < RefFloorMps)
            {
                Out.bGentleRejoinYield = (State.RejoinGentleTimerS > 0.0);
                Out.RejoinTargetLatM = double(State.RejoinSideSign) * FMath::Max(0.5, WhiteEdgeM - C.RejoinEdgeInsetM);
            }
        }

        if (bOffTrack && In.SpeedMps < C.OffTrackSlowSpeedMps)
            State.OffTrackLowSpeedDwellS += SafeDt;
        else
            State.OffTrackLowSpeedDwellS = 0.0;

        if (AbsHeadingRad > C.WrongHeadingAngleRad && In.SpeedMps < C.WrongHeadingSpeedMps)
            State.WrongHeadingDwellS += SafeDt;
        else
            State.WrongHeadingDwellS = 0.0;

        bool bWaitingInAsphaltTraffic = false;
        bool bBlockedCloseBehind = false;
        if (!bOffTrack && AbsHeadingRad < C.ReverseAlignedHeadingRad && In.AllCars && In.NumCars > 1)
        {
            for (int32 I = 0; I < In.NumCars; ++I)
            {
                const FCarKinematicInput& Other = In.AllCars[I];
                if (Other.CarIndex == In.EgoCarIndex) continue;
                const double Ds = FTourAISpatialField::WrapStationDeltaM(In.StationM, Other.StationM, In.TrackLengthM);
                if (Ds > 0.0 && Ds <= 28.0 && Other.SpeedMps < 6.0 && FMath::Abs(Other.LateralM - In.LateralM) < 4.5)
                    bWaitingInAsphaltTraffic = true;
                if (Ds < 0.0 && Ds >= -10.0 && FMath::Abs(Other.LateralM - In.LateralM) < 3.5)
                    bBlockedCloseBehind = true;
            }
        }

        const bool bTriggerOffTrack = (State.OffTrackLowSpeedDwellS >= C.OffTrackSlowDwellS);
        const bool bTriggerHeading  = (State.WrongHeadingDwellS >= C.WrongHeadingDwellS);
        const bool bTriggerStall    = !bWaitingInAsphaltTraffic && (In.StalledSeconds >= C.StallTriggerS) && (In.SpeedMps < 2.0);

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
            const bool bNeedReverse = (AbsHeadingRad >= C.ReverseAlignedHeadingRad)
                || (bTriggerStall && (bOffTrack || !bBlockedCloseBehind));
            State.Phase = bNeedReverse ? EAIRecoveryPhase::UnstickReverse : EAIRecoveryPhase::SafeRejoin;
        }
        else
        {
            return Out;
        }
    }

    State.PhaseTimerS += SafeDt;
    State.TotalRecoveryS += SafeDt;
    Out.bRecovering = true;
    Out.bReleaseGravelSteerClamp = true;

    if (bFlippedOrFallen || State.TotalRecoveryS > C.TeleportFallbackTimeoutS)
    {
        State.Phase = EAIRecoveryPhase::SafeTeleportFallback;
    }

    const double TargetEdgeLatM = double(State.RejoinSideSign) * FMath::Max(0.5, WhiteEdgeM - C.RejoinEdgeInsetM);
    Out.RejoinTargetLatM = TargetEdgeLatM;

    if (State.Phase == EAIRecoveryPhase::UnstickReverse)
    {
        Out.Phase = EAIRecoveryPhase::UnstickReverse;
        Out.bOverrideControls = true;

        if (In.SignedForwardSpeedMps < -0.1)
        {
            State.ReverseDistM += (-In.SignedForwardSpeedMps) * SafeDt;
        }

        const bool bReachedMinReverse = (State.ReverseDistM >= C.ReverseMinDistM);
        const bool bReachedMaxReverse = (State.ReverseDistM >= C.ReverseMaxDistM);
        const bool bHeadingAligned = (AbsHeadingRad < C.ReverseAlignedHeadingRad);
        const bool bReverseDone = (bReachedMinReverse && bHeadingAligned)
            || bReachedMaxReverse
            || (State.PhaseTimerS >= C.ReversePhaseTimeoutS);

        if (bReverseDone)
        {
            State.bHasReversedEnough = true;
            if (In.CurrentGear < 0)
            {
                if (FMath::Abs(In.SignedForwardSpeedMps) > C.ReverseStopSpeedMps)
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = C.ReverseStopBrake;
                    Out.SteerNorm = 0.0f;
                }
                else
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = C.ReverseShiftBrake;
                    Out.ShiftRequest = +1;
                }
                return Out;
            }
            State.Phase = EAIRecoveryPhase::SafeRejoin;
            State.PhaseTimerS = 0.0;
        }
        else
        {
            if (In.CurrentGear >= 0)
            {
                if (FMath::Abs(In.SignedForwardSpeedMps) >= C.ReverseShiftSpeedCeilingMps)
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = C.ReversePreShiftBrake;
                    Out.SteerNorm = 0.0f;
                }
                else
                {
                    Out.Throttle = 0.0f;
                    Out.Brake = C.ReverseHoldBrake;
                    Out.ShiftRequest = -1;
                }
                return Out;
            }

            double DesiredRevSteer = FMath::Clamp(In.HeadingErrorRad * C.ReverseSteerGain, -1.0, 1.0);
            if (FMath::Abs(DesiredRevSteer) < C.ReverseMinSteerAbs)
            {
                DesiredRevSteer = (In.LateralM >= 0.0) ? +C.ReverseFallbackSteer : -C.ReverseFallbackSteer;
            }
            Out.SteerNorm = float(FMath::Clamp(DesiredRevSteer, -1.0, 1.0));
            const double RevSpeed = FMath::Max(0.0, -In.SignedForwardSpeedMps);
            if (RevSpeed < C.ReverseMaxSpeedMps)
            {
                const double BaseThr = In.bIsGT3 ? C.ReverseThrottleGt3 : C.ReverseThrottleEv;
                const double Taper = FMath::Clamp((C.ReverseMaxSpeedMps - RevSpeed) / C.ReverseTaperSpanMps, PhysConst.Quarter, 1.0);
                Out.Throttle = float(BaseThr * Taper);
                Out.Brake = 0.0f;
            }
            else
            {
                Out.Throttle = 0.0f;
                Out.Brake = C.ReverseHoldBrake;
            }
            return Out;
        }
    }

    if (State.Phase == EAIRecoveryPhase::SafeRejoin)
    {
        Out.Phase = EAIRecoveryPhase::SafeRejoin;
        Out.bOverrideControls = true;

        if (In.CurrentGear < 0)
        {
            Out.Throttle = 0.0f;
            Out.Brake = 0.50f;
            if (FMath::Abs(In.SignedForwardSpeedMps) < C.ReverseShiftSpeedCeilingMps)
            {
                Out.ShiftRequest = +1;
            }
            return Out;
        }

        const double MinRearTtcS = ComputeMinRearTrafficTtcS(
            In.StationM, In.SpeedMps, State.RejoinSideSign,
            In.TrackLengthM, In.AllCars, In.NumCars, In.EgoCarIndex);
        Out.MinRearTrafficTtcS = MinRearTtcS;

        const bool bStillOutsideEdge = (FMath::Abs(In.LateralM) > WhiteEdgeM);
        const bool bTrafficBlocking = bStillOutsideEdge && (MinRearTtcS <= C.RearTrafficMinTtcS);
        State.bWaitingForTraffic = bTrafficBlocking;
        Out.bWaitingForTraffic = bTrafficBlocking;

        const double LatErrM = TargetEdgeLatM - In.LateralM;
        const double DesiredHeadingRad = FMath::Clamp(LatErrM * C.RejoinLatToHeadingGain, -C.RejoinMaxAngleRad, C.RejoinMaxAngleRad);
        const double HeadingDeltaRad = DesiredHeadingRad - In.HeadingErrorRad;
        Out.SteerNorm = float(FMath::Clamp(HeadingDeltaRad * C.RejoinHeadingSteerGain, -1.0, 1.0));

        if (bTrafficBlocking)
        {
            Out.Throttle = 0.0f;
            Out.Brake = C.RejoinWaitBrake;
            Out.RejoinSpeedCapMps = 0.0;
            if (State.TotalRecoveryS > C.TeleportFallbackTimeoutS - 0.5)
            {
                State.TotalRecoveryS = C.TeleportFallbackTimeoutS - 0.5;
            }
            return Out;
        }

        const double RejoinSpeedTargetMps = FMath::Min(C.RejoinMaxSpeedMps,
            FMath::Max(C.RejoinMinSpeedMps, In.RefSpeedMps * C.RejoinRefSpeedFrac));
        Out.RejoinSpeedCapMps = RejoinSpeedTargetMps;

        if (In.SpeedMps < RejoinSpeedTargetMps)
        {
            const double SpeedErr = RejoinSpeedTargetMps - In.SpeedMps;
            Out.Throttle = float(FMath::Clamp(C.RejoinThrottleBase + C.RejoinThrottleErrGain * SpeedErr, PhysConst.Quarter, C.RejoinThrottleMax));
            Out.Brake = 0.0f;
        }
        else
        {
            Out.Throttle = 0.0f;
            Out.Brake = C.RejoinOverspeedBrake;
        }

        if (!bStillOutsideEdge && AbsHeadingRad < C.RejoinDoneHeadingRad && In.SpeedMps >= PhysConst.MinSafeSpeedMps)
        {
            State.Phase = EAIRecoveryPhase::None;
            State.PhaseTimerS = 0.0;
            State.TotalRecoveryS = 0.0;
            State.OffTrackLowSpeedDwellS = 0.0;
            State.WrongHeadingDwellS = 0.0;
            State.RejoinGentleTimerS = C.RejoinGentleYieldS;
            State.bWaitingForTraffic = false;
            ++State.RecoveriesCompleted;
            Out.Phase = EAIRecoveryPhase::None;
            Out.bOverrideControls = false;
            Out.bRecovering = false;
            Out.bGentleRejoinYield = true;
        }
        return Out;
    }

    Out.Phase = EAIRecoveryPhase::SafeTeleportFallback;
    Out.bOverrideControls = true;
    Out.Throttle = 0.0f;
    Out.Brake = C.TeleportHoldBrake;
    Out.SteerNorm = 0.0f;
    Out.bRequestSafeTeleport = IsTeleportWindowClear(
        In.StationM, In.TrackLengthM, In.AllCars, In.NumCars, In.EgoCarIndex);
    if (!Out.bRequestSafeTeleport && State.TotalRecoveryS > C.TeleportFallbackTimeoutS + 2.5
        && In.AllCars && In.NumCars > 1)
    {
        // Mutual stopped-queue deadlock breaker: if zero moving cars (>= 2.0 m/s) occupy the teleport window,
        // release the front-most stalled car (deterministic lowest-CarIndex tie-break) so queues never freeze!
        bool bMovingCarInWindow = false;
        bool bStalledAhead = false;
        for (int32 I = 0; I < In.NumCars; ++I)
        {
            const FCarKinematicInput& Other = In.AllCars[I];
            if (Other.CarIndex == In.EgoCarIndex) continue;
            const double Ds = FTourAISpatialField::WrapStationDeltaM(In.StationM, Other.StationM, In.TrackLengthM);
            if (Ds >= -C.TeleportClearRearM && Ds <= C.TeleportClearFrontM)
            {
                if (Other.SpeedMps >= 2.0) bMovingCarInWindow = true;
                else if (Ds > 0.25 || (FMath::Abs(Ds) <= 0.25 && Other.CarIndex < In.EgoCarIndex)) bStalledAhead = true;
            }
        }
        if (!bMovingCarInWindow && !bStalledAhead)
        {
            Out.bRequestSafeTeleport = true;
        }
    }
    if (Out.bRequestSafeTeleport)
    {
        ++State.TeleportsExecuted;
    }
    return Out;
}
}
