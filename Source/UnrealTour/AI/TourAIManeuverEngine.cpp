#include "TourAIManeuverEngine.h"

namespace TourAI
{
namespace ManeuverDetail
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

    // Compute physically accurate anti-rear-end speed cap when trailing an inline car ahead.
    inline double ComputeInlineBrakingCap(
        const FCarKinematicInput& Ego,
        const FCarKinematicInput& Ahead,
        double GapM,
        double HardBumperBufferM,
        double AbsUpcomingK,
        double DirtyAirDownforceScale,
        double AeroDraft,
        bool bTightCornerMode)
    {
        constexpr double FollowBrakeDecelStraightMps2 = 11.5;
        constexpr double FollowBrakeDecelCornerMps2 = 7.2;
        constexpr double FollowBrakeDecelApexMps2 = 3.8;

        if (GapM <= HardBumperBufferM)
        {
            return FMath::Max(4.0, Ahead.SpeedMps - 2.6 * (HardBumperBufferM - GapM) - 0.8);
        }

        const double AheadAcc = FMath::Clamp(Ahead.AccelMps2, -19.5, 10.0);
        const bool bAheadBraking = (AheadAcc < -1.0);
        const double ClosingMps = Ego.SpeedMps - Ahead.SpeedMps;
        const bool bMatchedBraking = bAheadBraking
            && (Ego.AccelMps2 <= AheadAcc + 1.2)
            && (ClosingMps <= 0.4);
        const bool bCornerClosing = (AbsUpcomingK > 0.0042) && (ClosingMps > 0.45);
        const bool bUltraHighSpeedDraftBrake = bAheadBraking && AheadAcc < -8.0
            && Ego.SpeedMps > 54.0 && AeroDraft >= 0.25;
        const bool bSustainedDirtyAirBrake = bAheadBraking && AheadAcc < -10.0
            && AeroDraft >= 0.35 && GapM < 18.0 && ClosingMps > 0.65;
        const bool bHeavySlipstreamClose = bUltraHighSpeedDraftBrake || bSustainedDirtyAirBrake
            || (bAheadBraking && AheadAcc < -9.5 && AeroDraft >= 0.50 && ClosingMps > 1.5);

        const double BrakeDeltaMps2 = FMath::Max(0.0, Ego.AccelMps2 - AheadAcc);
        const double DraftReactGain = bHeavySlipstreamClose ? 0.38 : 0.18;
        const double DraftReactM = (AeroDraft >= 0.12)
            ? (DraftReactGain * AeroDraft * FMath::Max(0.0, ClosingMps)) : 0.0;
        const double HeavyDraftBufferM = (bHeavySlipstreamClose && ClosingMps > 2.2) ? 1.0 : 0.0;
        const double ReactionDistM = ((bAheadBraking && !bMatchedBraking)
            ? (0.34 * FMath::Max(0.0, ClosingMps) + 0.065 * BrakeDeltaMps2)
            : (bCornerClosing ? (0.35 * ClosingMps) : 0.0)) + DraftReactM + HeavyDraftBufferM;
        const double SafeGapM = FMath::Max(0.0, GapM - HardBumperBufferM - ReactionDistM);

        double KinematicCap = 0.0;
        if (bAheadBraking)
        {
            const double StraightMaxBrakeMps2 = (Ego.SpeedMps > 74.0) ? 13.5 : 15.6;
            const bool bTightChicaneDraft = (Ego.SpeedMps < 52.0 && AbsUpcomingK > 0.014 && AeroDraft >= 0.30);
            const double BaseMaxBrakeMps2 = (bTightChicaneDraft || bTightCornerMode) ? 7.6
                : ((Ego.SpeedMps < 46.0 && AbsUpcomingK > 0.015) ? 8.0
                    : ((Ego.SpeedMps < 46.0 && AbsUpcomingK > 0.0095 && AeroDraft >= 0.60) ? 8.8
                        : ((AbsUpcomingK > 0.005) ? 11.5 : StraightMaxBrakeMps2)));
            const double EgoMaxBrakeMps2 = BaseMaxBrakeMps2 * DirtyAirDownforceScale;
            const double MinExcessFloor = (bHeavySlipstreamClose || bTightChicaneDraft || bTightCornerMode)
                ? 0.12
                : FMath::Lerp(0.18, 1.05, FMath::Clamp((GapM - 5.5) / 6.5, 0.0, 1.0));
            const double ExcessBrakeMps2 = FMath::Clamp(EgoMaxBrakeMps2 + AheadAcc, MinExcessFloor, 5.5);
            KinematicCap = Ahead.SpeedMps + FMath::Sqrt(2.0 * ExcessBrakeMps2 * SafeGapM);
        }
        else
        {
            const double BaseDecel = bCornerClosing
                ? FollowBrakeDecelApexMps2
                : ((AbsUpcomingK > 0.005) ? FollowBrakeDecelCornerMps2 : FollowBrakeDecelStraightMps2);
            KinematicCap = FMath::Sqrt(FMath::Max(0.0,
                Ahead.SpeedMps * Ahead.SpeedMps + 2.0 * (BaseDecel * DirtyAirDownforceScale) * SafeGapM));
        }

        constexpr double ReactionHorizonS = 0.55;
        const double PredictedGapM = GapM
            - ReactionHorizonS * FMath::Max(0.0, ClosingMps)
            - 0.5 * ReactionHorizonS * ReactionHorizonS * (bAheadBraking ? BrakeDeltaMps2 : 0.0);
        if ((!bMatchedBraking || PredictedGapM < HardBumperBufferM + 0.80) && Ego.SpeedMps > KinematicCap)
        {
            return KinematicCap;
        }
        if ((bAheadBraking && !bMatchedBraking && PredictedGapM < HardBumperBufferM + 0.60)
            || (bCornerClosing && PredictedGapM < HardBumperBufferM + 0.60))
        {
            const double ExtraYieldMps = FMath::Clamp((ClosingMps - 0.8) * 0.25, 0.0, 0.45);
            return FMath::Min(KinematicCap, FMath::Max(4.0, Ahead.SpeedMps - ExtraYieldMps));
        }
        return 0.0;
    }

    inline double ComputeSimpleLaneBrakeCap(
        const FCarKinematicInput& Ego,
        const FCarKinematicInput& Ahead,
        double GapM,
        double HardBumperBufferM,
        double AbsUpcomingK,
        double DirtyAirDownforceScale)
    {
        if (GapM <= HardBumperBufferM)
            return FMath::Max(4.0, Ahead.SpeedMps - 2.6 * (HardBumperBufferM - GapM) - 0.8);
        const double ReactDistM = (Ahead.AccelMps2 < -2.0)
            ? (0.28 * FMath::Max(0.0, Ego.SpeedMps - Ahead.SpeedMps)) : 0.0;
        const double SafeGap = FMath::Max(0.0, GapM - HardBumperBufferM - ReactDistM);
        if (Ahead.AccelMps2 < -1.0)
        {
            const double Acc = FMath::Clamp(Ahead.AccelMps2, -19.5, 0.0);
            const double EgoMaxB = ((AbsUpcomingK > 0.005) ? 11.5 : 15.2) * DirtyAirDownforceScale;
            const double Excess = FMath::Clamp(EgoMaxB + Acc, 0.12, 5.5);
            return Ahead.SpeedMps + FMath::Sqrt(2.0 * Excess * SafeGap);
        }
        return FMath::Sqrt(FMath::Max(0.0, Ahead.SpeedMps * Ahead.SpeedMps + 2.0 * 11.5 * SafeGap));
    }

    inline ELaneSlot ClassifyLaneSlot(double TrackLatM, double RivalLatM, int32 InsideSign, bool bHasLeft, bool bHasRight)
    {
        if (bHasLeft && bHasRight)
            return ELaneSlot::Middle;
        if (InsideSign == 0)
            return (TrackLatM <= RivalLatM) ? ELaneSlot::Inside : ELaneSlot::Outside;
        const bool bOnInsideOfRival = ((TrackLatM - RivalLatM) * InsideSign) > 0.0;
        return bOnInsideOfRival ? ELaneSlot::Inside : ELaneSlot::Outside;
    }
}

void FTourAIManeuverEngine::EnforceFIAContract(
    const FManeuverEvalInput& Input,
    const FManeuverMemory& Memory,
    FManeuverPlan& InOutPlan)
{
    if (!Input.SpatialField)
        return;

    const FSpatialField& Field = *Input.SpatialField;
    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeHalfW = Input.SafeHalfWidthM;
    const FHorizonCornerRef* C0 = (Input.Horizon && Input.Horizon->NumCorners > 0 && Input.Horizon->Corners[0].bValid)
        ? &Input.Horizon->Corners[0] : nullptr;

    // -------------------------------------------------------------------------
    // FIA Rule 1: ZERO MOVING UNDER BRAKING
    // Once Ego is braking (Accel < -2.2 m/s^2, or < -1.2 m/s^2 for defensive plays)
    // with any rear rival within 22 m behind, forbid lateral movement toward that rival
    // and forbid any defensive lane shift!
    // -------------------------------------------------------------------------
    const bool bHardBraking = (Ego.AccelMps2 < -2.2);
    const bool bDefendBraking = (Ego.AccelMps2 < -1.2) && IsDefensivePlay(InOutPlan.Maneuver)
        && (InOutPlan.Maneuver != EManeuverType::ExitProtectionDefense);

    if (bHardBraking || bDefendBraking)
    {
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            if (Nb.InitialDsM >= 0.0 || Nb.InitialBumperGapM > 22.0) continue;

            const double RivalLatM = Ego.LateralM + Nb.InitialDnM;
            const double DesiredDeltaLat = InOutPlan.TargetTrackLatM - Ego.LateralM;
            const bool bMovingTowardRearRival = (DesiredDeltaLat * (RivalLatM - Ego.LateralM)) > 0.0
                && FMath::Abs(DesiredDeltaLat) > 0.15;
            // Only freeze off-line / defensive moves toward a rear rival under braking; never freeze
            // normal racing-line tracking (TargetTrackLatM == PlannedLineLatM) when Ego is NOT defending!
            const bool bIntentionalOffLineMove = (FMath::Abs(InOutPlan.TargetTrackLatM - Input.PlannedLineLatM) > 0.35)
                || (Memory.DefendMovesUsedThisStraight >= 1 && Nb.InitialBumperGapM < 12.0 && FMath::Abs(Ego.LateralM - Input.PlannedLineLatM) > 0.75);

            if (bDefendBraking || (bHardBraking && bMovingTowardRearRival && bIntentionalOffLineMove && !InOutPlan.bSideBySide))
            {
                InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                if (IsDefensivePlay(InOutPlan.Maneuver))
                {
                    InOutPlan.Maneuver = EManeuverType::Clear;
                    InOutPlan.DefendShiftAppliedM = 0.0;
                    InOutPlan.bActive = false;
                }
                // Hold established centerline coordinate straight through braking (0.0 m/s defensive slew).
                InOutPlan.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
                InOutPlan.BlendRateMps = 0.25;
                break;
            }
        }
    }

    // -------------------------------------------------------------------------
    // FIA Rule 2: MAX 1 DEFENSIVE MOVE PER STRAIGHT
    // Block any second defensive lane change once DefendMovesUsedThisStraight >= 1
    // (unless holding the already-latched single move or holding apex in D3 ExitProtection).
    // -------------------------------------------------------------------------
    if (IsDefensivePlay(InOutPlan.Maneuver)
        && InOutPlan.Maneuver != EManeuverType::ExitProtectionDefense
        && Memory.DefendMovesUsedThisStraight >= 1
        && Memory.DefendHoldTimerS <= 0.0)
    {
        InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
        InOutPlan.Maneuver = EManeuverType::Clear;
        InOutPlan.TargetTrackLatM = Input.PlannedLineLatM;
        InOutPlan.DefendShiftAppliedM = 0.0;
        InOutPlan.bActive = false;
    }

    // -------------------------------------------------------------------------
    // FIA Rule 3: ANTI-DIVE-BOMB ENFORCEMENT
    // Prohibit inside late-braking dives (O2) when Ego has NO legitimate front-axle overlap
    // before turn-in (DistToApexM <= 50 m or NearCurvAbs > 0.0068 on real track samples).
    // -------------------------------------------------------------------------
    if (InOutPlan.Maneuver == EManeuverType::InsideLateBrakeDive
        && Field.ClosestAheadIdx != INDEX_NONE)
    {
        const FNeighborPrediction& Ahead = Field.Neighbors[Field.ClosestAheadIdx];
        const bool bAtTurnInReal = Input.bHasTrackSamples
            && ((C0 && C0->DistToApexM <= 50.0) || Input.NearCurvAbs > 0.0068);
        const bool bNoOverlap = (Ahead.InitialBumperGapM > 0.35);
        if (bAtTurnInReal && bNoOverlap)
        {
            InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedDiveBombNoOverlap);
            InOutPlan.Maneuver = EManeuverType::StrategicYield;
            InOutPlan.TargetTrackLatM = Input.PlannedLineLatM;
            InOutPlan.bUseTrackCenterlineLat = false;
            InOutPlan.BlendRateMps = 2.0;
            if (const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Ahead.CarIndex))
            {
                const double HardBuf = FMath::Clamp(0.052 * Ego.SpeedMps, 1.85, 2.95);
                const double YieldCap = ManeuverDetail::ComputeSimpleLaneBrakeCap(
                    Ego, *AheadCar, Ahead.InitialBumperGapM, HardBuf,
                    FMath::Abs(Input.UpcomingSignedCurvInvM), Field.Wake.TotalDownforceScale);
                if (YieldCap > 0.0 && (InOutPlan.SpeedCapMps <= 0.0 || YieldCap < InOutPlan.SpeedCapMps))
                {
                    InOutPlan.SpeedCapMps = YieldCap;
                    InOutPlan.bHasLongitudinalLead = true;
                    InOutPlan.LeadAccelMps2 = AheadCar->AccelMps2;
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // FIA Rule 4: MANDATORY 1-CAR-WIDTH + SAFETY MARGIN WHEN OVERLAPPED
    // Whenever any neighbor has active longitudinal overlap (|ds| <= L_comb + 0.80 m),
    // guarantee >= W_comb + 0.65 m center-to-center spacing (1 car width + safety margin).
    // -------------------------------------------------------------------------
    constexpr double MandatoryFiaDoorMarginM = 0.65;
    for (int32 I = 0; I < Field.NumNeighbors; ++I)
    {
        const FNeighborPrediction& Nb = Field.Neighbors[I];
        if (!Nb.bLongitudinalOverlapNow) continue;

        const double RivalLatM = Ego.LateralM + Nb.InitialDnM;
        const double MinSpacingM = Ego.HalfWidthM + Nb.HalfWidthM + MandatoryFiaDoorMarginM;
        const bool bRivalOnLeft = (RivalLatM < Ego.LateralM)
            || (FMath::IsNearlyEqual(RivalLatM, Ego.LateralM, 0.05) && Ego.CarIndex > Nb.CarIndex);

        if (bRivalOnLeft)
        {
            const double MinAllowedLat = FMath::Min(SafeHalfW, RivalLatM + MinSpacingM);
            if (InOutPlan.TargetTrackLatM < MinAllowedLat - 0.02)
            {
                InOutPlan.TargetTrackLatM = MinAllowedLat;
                InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::EnforcedOneCarWidth);
            }
        }
        else
        {
            const double MaxAllowedLat = FMath::Max(-SafeHalfW, RivalLatM - MinSpacingM);
            if (InOutPlan.TargetTrackLatM > MaxAllowedLat + 0.02)
            {
                InOutPlan.TargetTrackLatM = MaxAllowedLat;
                InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::EnforcedOneCarWidth);
            }
        }
    }

    InOutPlan.TargetTrackLatM = FMath::Clamp(InOutPlan.TargetTrackLatM, -SafeHalfW, SafeHalfW);
}

FManeuverPlan FTourAIManeuverEngine::Evaluate(
    const FManeuverEvalInput& Input,
    FManeuverMemory& Mem)
{
    FManeuverPlan Plan;
    Plan.TargetTrackLatM = Input.PlannedLineLatM;
    Plan.BlendRateMps = 1.8;

    if (!Input.SpatialField || !Input.Horizon)
        return Plan;

    const FSpatialField& Field = *Input.SpatialField;
    const FTacticalHorizonPlan& Horizon = *Input.Horizon;
    const FCarKinematicInput& Ego = Input.Ego;
    const FManeuverPersonalityInput& Pers = Input.Personality;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    const double SafeHalfW = Input.SafeHalfWidthM;
    const double TrackLenM = Input.TrackLengthM;
    const double AbsUpcomingKGlobal = FMath::Abs(Input.UpcomingSignedCurvInvM);
    const double ComputedAeroDraft = Field.Wake.DraftFactor;
    const double DirtyAirDownforceScale = Field.Wake.TotalDownforceScale;

    const FHorizonCornerRef* C0 = (Horizon.NumCorners > 0 && Horizon.Corners[0].bValid)
        ? &Horizon.Corners[0] : nullptr;

    // Tick persistent hysteresis timers.
    Mem.HoldTimerS = FMath::Max(0.0, Mem.HoldTimerS - SafeDt);
    Mem.DefendHoldTimerS = FMath::Max(0.0, Mem.DefendHoldTimerS - SafeDt);
    Mem.DummyFeintTimerS = FMath::Max(0.0, Mem.DummyFeintTimerS - SafeDt);
    Mem.SwitchbackArmedTimerS = FMath::Max(0.0, Mem.SwitchbackArmedTimerS - SafeDt);
    Mem.ExitProtectTimerS = FMath::Max(0.0, Mem.ExitProtectTimerS - SafeDt);

    // Resolve operational neighbor pointers.
    const FNeighborPrediction* SidePred = (Field.ClosestSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestSideIdx] : nullptr;
    const FNeighborPrediction* LeftSidePred = (Field.ClosestLeftSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestLeftSideIdx] : nullptr;
    const FNeighborPrediction* RightSidePred = (Field.ClosestRightSideIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestRightSideIdx] : nullptr;
    const FNeighborPrediction* AheadPred = (Field.ClosestAheadIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestAheadIdx] : nullptr;
    const FNeighborPrediction* InlineAheadPred = (Field.ClosestInlineAheadIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestInlineAheadIdx] : nullptr;
    const FNeighborPrediction* BehindPred = (Field.ClosestBehindIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestBehindIdx] : nullptr;

    const FCarKinematicInput* ClosestSide = SidePred ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, SidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestLeftSide = LeftSidePred ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, LeftSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestRightSide = RightSidePred ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, RightSidePred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestAhead = AheadPred ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, AheadPred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestInlineAhead = (InlineAheadPred && (!AheadPred || InlineAheadPred->CarIndex != AheadPred->CarIndex))
        ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, InlineAheadPred->CarIndex) : nullptr;
    const FCarKinematicInput* ClosestBehind = BehindPred ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, BehindPred->CarIndex) : nullptr;

    const double BestAheadGapM = AheadPred ? AheadPred->InitialBumperGapM : 1.e9;
    const double BestAheadDs = AheadPred ? AheadPred->InitialDsM : 1.e9;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : 1.e9;
    const double HardBumperBufferM = FMath::Clamp(0.052 * Ego.SpeedMps, 1.85, (Ego.SpeedMps > 76.0) ? 3.85 : 2.95);

    // Reset FIA one-move defensive latch & 1-feint-per-straight latch ONLY after passing a corner apex
    // (or when topology is absent, on high curvature / cleared rear threat).
    const bool bCornerAdvanced = (Horizon.ActiveCornerId != INDEX_NONE)
        && (Mem.LastDefenseResetCornerId != INDEX_NONE)
        && (Horizon.ActiveCornerId != Mem.LastDefenseResetCornerId);
    if (bCornerAdvanced || (!Input.bHasTrackSamples && (AbsUpcomingKGlobal > 0.0065 || !ClosestBehind || BestBehindGapM > 38.0)))
    {
        Mem.DefendMovesUsedThisStraight = 0;
        Mem.LastDefenseResetCornerId = Horizon.ActiveCornerId;
    }
    if (Horizon.ActiveCornerId != INDEX_NONE && Mem.LastFeintResetCornerId != INDEX_NONE
        && Horizon.ActiveCornerId != Mem.LastFeintResetCornerId)
    {
        Mem.DummyFeintsUsedThisStraight = 0;
        Mem.LastFeintResetCornerId = Horizon.ActiveCornerId;
    }

    auto FinishPlan = [&](FManeuverPlan& P, bool bApplyFia = true) -> FManeuverPlan
    {
        if (bApplyFia)
        {
            EnforceFIAContract(Input, Mem, P);
        }
        Mem.ActiveManeuver = P.Maneuver;
        Mem.ActiveLaneSlot = P.LaneSlot;
        Mem.LastDesiredOffsetM = P.TargetTrackLatM - Input.PlannedLineLatM;
        return P;
    };

    // =========================================================================
    // PRIORITY 0: STANDING-START LAUNCH CORRIDOR (100% preserved for FIA grids)
    // =========================================================================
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
    const bool bLaunchLateralEncroach = ClosestSide
        && (FMath::Abs(ClosestSide->LateralM - Ego.LateralM) < (Ego.HalfWidthM + ClosestSide->HalfWidthM + 0.75));
    if (bInLaunchCorridor && !bLaunchLateralEncroach)
    {
        const double BlendAlpha = FMath::SmoothStep(LaunchHoldEndM, LaunchBlendEndM, LaunchMetricM);
        double DesiredLat = FMath::Lerp(Input.GridLateralOffsetM, Input.PlannedLineLatM, BlendAlpha);
        double SpeedCapMps = 0.0;
        bool bHasLead = false;
        double LeadAccel = 0.0;
        double GapErr = 0.0;
        int32 OppIdx = INDEX_NONE;
        if (ClosestAhead)
        {
            const double AbsDn = FMath::Abs(ClosestAhead->LateralM - Ego.LateralM);
            const double CombinedW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
            const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
            const bool bLeadBrakingLaunch = (ClosestAhead->AccelMps2 < -0.6);
            const bool bLeadCoastingCloseSameLane = (ClosestAhead->AccelMps2 < -0.15 || ClosingMps > 0.65)
                && (AbsDn < CombinedW + 1.45) && (BestAheadGapM < 12.0);
            const double WideGridBrakeMargin = (FMath::Abs(Input.GridLateralOffsetM) > 2.4) ? 4.20 : 2.20;
            const double InlineThresh = CombinedW
                + (bLeadBrakingLaunch ? WideGridBrakeMargin : 0.75);
            const double LaunchGuardM = bLeadBrakingLaunch ? 36.0 : 16.0;

            // Pause diagonal lateral merge toward a close braking/slowing car ahead so rear-grid cars
            // (e.g. P8 Balanced behind early-braking/lifting P7 PrecisionPace) never sweep into P7's corner!
            if ((bLeadBrakingLaunch || bLeadCoastingCloseSameLane) && BestAheadGapM < 18.0
                && ((DesiredLat - Ego.LateralM) * (ClosestAhead->LateralM - Ego.LateralM) > 0.0))
            {
                DesiredLat = Ego.LateralM;
            }

            if ((AbsDn < InlineThresh || bLeadCoastingCloseSameLane)
                && (BestAheadGapM < HardBumperBufferM + 1.5 || bLeadBrakingLaunch || bLeadCoastingCloseSameLane || (ClosingMps > 0.4 && BestAheadGapM < LaunchGuardM))
                && BestAheadGapM < LaunchGuardM)
            {
                if (bLeadBrakingLaunch || bLeadCoastingCloseSameLane)
                {
                    SpeedCapMps = ManeuverDetail::ComputeInlineBrakingCap(
                        Ego, *ClosestAhead, BestAheadGapM, HardBumperBufferM,
                        AbsUpcomingKGlobal, DirtyAirDownforceScale, ComputedAeroDraft, true);
                    if (SpeedCapMps <= 0.0 && bLeadCoastingCloseSameLane && BestAheadGapM < 8.0 && ClosingMps > 0.35)
                    {
                        SpeedCapMps = FMath::Max(6.0, ClosestAhead->SpeedMps + FMath::Max(0.0, (BestAheadGapM - HardBumperBufferM) * 0.45));
                    }
                }
                else
                {
                    const double SafeGap = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM);
                    SpeedCapMps = FMath::Sqrt(FMath::Max(0.0,
                        ClosestAhead->SpeedMps * ClosestAhead->SpeedMps + 2.0 * 11.5 * SafeGap));
                }
                if (SpeedCapMps > 0.0)
                {
                    bHasLead = true;
                    LeadAccel = ClosestAhead->AccelMps2;
                    GapErr = BestAheadGapM - (HardBumperBufferM + 2.5);
                    OppIdx = ClosestAhead->CarIndex;
                }
            }
        }
        Plan.Maneuver = SpeedCapMps > 0.0 ? EManeuverType::Drafting : EManeuverType::Clear;
        Plan.TargetTrackLatM = FMath::Clamp(DesiredLat, -SafeHalfW, SafeHalfW);
        Plan.BlendRateMps = 3.4;
        Plan.SpeedCapMps = SpeedCapMps;
        Plan.LeadAccelMps2 = LeadAccel;
        Plan.GapErrorM = GapErr;
        Plan.PrimaryOpponentIndex = OppIdx;
        Plan.bHasLongitudinalLead = bHasLead;
        Plan.bActive = true;
        Mem.LastDesiredOffsetM = 0.0;
        return FinishPlan(Plan, false);
    }

    const bool bLap1T1PackFunnel = (Input.LapCount == 0)
        && (Input.TotalProgressM < 560.0)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25)
        && ((Ego.StationM < 560.0) || (Ego.StationM > TrackLenM * 0.85));
    const bool bLap1HairpinSurvival = (Horizon.RacePhase == ERacePhase::Lap1Survival)
        && (Horizon.bTightHairpinAhead || bLap1T1PackFunnel);

    // =========================================================================
    // PRIORITY 1: O6 SUSTAINED SIDE-BY-SIDE & EXPLICIT 2-WIDE / 3-WIDE PROTOCOL
    // Includes 3-Wide Self-Preservation Strategic Lift & Hairpin Etiquette
    // (cleanly eliminating Lap 1 La Source 2-wide/3-wide rubs!).
    // =========================================================================
    if (ClosestSide)
    {
        const double AbsUpcomingKSide = Input.MidCurvAbs;
        const double CornerExtraClearM = (AbsUpcomingKSide > 0.012) ? 0.58
            : ((AbsUpcomingKSide > 0.0055) ? 0.30 : 0.0);
        const double PhaseExtraClearM = FMath::Max(Horizon.SideBySideExtraClearanceM, bLap1T1PackFunnel ? 0.25 : 0.0);
        const double DoorBufferM = FMath::Max(0.85, Pers.SideBySideClearanceM * 0.95) + CornerExtraClearM + PhaseExtraClearM;
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + DoorBufferM;
        double DesiredTrackLat = Input.PlannedLineLatM;
        double SqueezeYieldCapMps = 0.0;
        bool bTriggered3WideLift = false;
        const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);
        const double AbsDnSide = FMath::Abs(ClosestSide->LateralM - Ego.LateralM);
        const double SideCombinedHalfW = Ego.HalfWidthM + ClosestSide->HalfWidthM;
        const int32 InsideSign = Horizon.InsideSign;

        ELaneSlot AssignedSlot = ManeuverDetail::ClassifyLaneSlot(
            Ego.LateralM, ClosestSide->LateralM, InsideSign,
            ClosestLeftSide != nullptr, ClosestRightSide != nullptr);

        // Check for 3-wide bilateral flanking OR 3-car tight pack approaching a narrowing bend/hairpin.
        if (ClosestLeftSide && ClosestRightSide)
        {
            AssignedSlot = ELaneSlot::Middle;
            const double LeftEdge = ClosestLeftSide->LateralM + Ego.HalfWidthM + ClosestLeftSide->HalfWidthM;
            const double RightEdge = ClosestRightSide->LateralM - Ego.HalfWidthM - ClosestRightSide->HalfWidthM;
            DesiredTrackLat = 0.5 * (LeftEdge + RightEdge);
            const double CorridorRoomM = RightEdge - LeftEdge;

            const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
            const double MinRoadW = C0 ? C0->MinRoadWidthM : (SafeHalfW * 2.0 + 4.0);
            const bool bNarrowingOrBrakeZone = (DistToBrake < 140.0)
                || (MinRoadW < 3.0 * (2.0 * Ego.HalfWidthM) + 3.0)
                || (AbsUpcomingKSide >= 0.0035)
                || Horizon.bTightHairpinAhead
                || bLap1HairpinSurvival;
            const bool bTightClearance = (CorridorRoomM < 1.15);

            if (bTightClearance || bNarrowingOrBrakeZone)
            {
                // Middle car executes decisive early 3-wide self-preservation strategic lift before turn-in!
                const double PeerMinV = FMath::Min(ClosestLeftSide->SpeedMps, ClosestRightSide->SpeedMps);
                const double LiftDropMps = (bTightClearance || bLap1T1PackFunnel || Horizon.bTightHairpinAhead) ? 4.2 : 3.2;
                SqueezeYieldCapMps = FMath::Max(5.0, PeerMinV - LiftDropMps);
                bTriggered3WideLift = true;
            }
        }
        else
        {
            // Explicit 2-Wide Corridor Partitioning (Inside vs Outside) using full legal asphalt width.
            const bool bOtherOnLeft = (ClosestSide->LateralM < Ego.LateralM)
                || (FMath::IsNearlyEqual(ClosestSide->LateralM, Ego.LateralM, 0.05) && Ego.CarIndex > ClosestSide->CarIndex);
            if (bOtherOnLeft)
                DesiredTrackLat = FMath::Max(Input.PlannedLineLatM, ClosestSide->LateralM + MinLatSpacingM);
            else
                DesiredTrackLat = FMath::Min(Input.PlannedLineLatM, ClosestSide->LateralM - MinLatSpacingM);

            // Detect 3-wide where Ego is on the OUTSIDE or REAR-MOST axle of a 3-car horizontal cluster!
            bool b3WideOuterOrRearLift = false;
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestSide->CarIndex || !Nb.bLongitudinalOverlapNow) continue;
                const double DistToBrake = C0 ? C0->DistToBrakeM : 200.0;
                if (DistToBrake < 190.0 || AbsUpcomingKSide >= 0.0020 || Horizon.bTightHairpinAhead || bLap1HairpinSurvival || Horizon.RacePhase == ERacePhase::Lap1Survival)
                {
                    const bool bBehindBoth = (SideDs > 0.15 && Nb.InitialDsM > 0.15);
                    const bool bOutsideAndNotAhead = (AssignedSlot == ELaneSlot::Outside && SideDs > -0.60);
                    if (bBehindBoth || bOutsideAndNotAhead)
                    {
                        b3WideOuterOrRearLift = true;
                        break;
                    }
                }
            }

            const double CornerSafeBound = (AbsUpcomingKSide > 0.0055) ? FMath::Min(SafeHalfW, 3.60)
                : ((AbsUpcomingKSide > 0.0035) ? FMath::Min(SafeHalfW, 4.45) : SafeHalfW);
            const double ClampedDesiredLat = FMath::Clamp(DesiredTrackLat, -CornerSafeBound, CornerSafeBound);
            const double AchievableLatClear = FMath::Abs(ClampedDesiredLat - ClosestSide->LateralM);
            const bool bTrackEdgePinch = AchievableLatClear < (SideCombinedHalfW + 0.55);
            const bool bEgoTrailingOrTie = (SideDs > 0.12)
                || (FMath::Abs(SideDs) <= 0.12 && Ego.CarIndex > ClosestSide->CarIndex);

            // Hairpin etiquette protocol (eliminates tight-apex squeezes like Spa Lap 1 La Source & Silverstone Village/Loop):
            // Preserve strict Lap 1 & squeezed-entry safety, while allowing clean 2-wide battles with legitimate
            // FIA overlap (SideDs <= 2.2 m) and >= 0.60 m door clearance to actually complete overtakes after Lap 1!
            const bool bVeryTightHairpin = C0 && C0->bIsHairpinOrChicane && (C0->MinApexSpeedMps < 25.0);
            const bool bTightHairpinEntryYield = Horizon.bTightHairpinAhead
                && C0 && (C0->MinApexSpeedMps < 27.5)
                && (C0->DistToApexM <= 95.0)
                && bEgoTrailingOrTie
                && (bLap1HairpinSurvival
                    || (AbsDnSide < SideCombinedHalfW + 0.58)
                    || (bVeryTightHairpin && SideDs > 1.55));
            const bool bLap1Corner2WideYield = (Horizon.RacePhase == ERacePhase::Lap1Survival)
                && (AbsUpcomingKSide > 0.0095)
                && bEgoTrailingOrTie;
            const bool bTightHairpinDoorSqueeze = (Ego.SpeedMps < 36.0) && (AbsUpcomingKSide > 0.015)
                && (AbsDnSide < SideCombinedHalfW + ((AbsUpcomingKSide > 0.018) ? 1.05 : 0.68))
                && bEgoTrailingOrTie;
            const bool bCornerDoorProximityYield = (AbsUpcomingKSide > 0.0068)
                && (AbsDnSide < SideCombinedHalfW + ((AbsUpcomingKSide > 0.013) ? 0.65 : 0.48))
                && bEgoTrailingOrTie;
            const bool bLap1T1BrakingSqueeze = bLap1T1PackFunnel
                && bEgoTrailingOrTie
                && (AbsUpcomingKSide > 0.0040 || ClosestSide->AccelMps2 < -1.0 || Horizon.bHighSpeedSweeperAhead || Horizon.bTightHairpinAhead);
            const bool bHighSpeedSweeperSideYield = Horizon.bHighSpeedSweeperAhead && bEgoTrailingOrTie;

            if (b3WideOuterOrRearLift)
            {
                SqueezeYieldCapMps = FMath::Max(5.0, ClosestSide->SpeedMps - 3.4);
                bTriggered3WideLift = true;
            }
            else if ((bTrackEdgePinch && SideDs > -0.60) || bTightHairpinEntryYield || bLap1Corner2WideYield || bTightHairpinDoorSqueeze
                || bCornerDoorProximityYield || bLap1T1BrakingSqueeze || bHighSpeedSweeperSideYield)
            {
                const double YieldDropMps = (bHighSpeedSweeperSideYield || bLap1T1BrakingSqueeze || bVeryTightHairpin) ? 3.0 : 1.7;
                SqueezeYieldCapMps = FMath::Max(5.0, ClosestSide->SpeedMps - YieldDropMps);
            }
        }

        // Anti-rear-end guard against EVERY car ahead in Ego's lane in the 360-degree spatial field.
        double SpeedCapMps = SqueezeYieldCapMps;
        bool bHasLead = (SqueezeYieldCapMps > 0.0 && SideDs > 0.0);
        double LeadAccel = bHasLead ? ClosestSide->AccelMps2 : 0.0;
        double GapErr = bHasLead ? -1.5 : 0.0;

        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= 34.0) continue;
            const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
            if (!AheadCar) continue;

            const double DnAhead = FMath::Abs(AheadCar->LateralM - Ego.LateralM);
            const double AheadCombW = Ego.HalfWidthM + AheadCar->HalfWidthM;
            const double GapM = Nb.InitialBumperGapM;

            if (AheadCar->CarIndex == ClosestSide->CarIndex)
            {
                const bool bLeadBrakingStagger = AheadCar->AccelMps2 < -1.0;
                const double StaggerLatMargin = (bLeadBrakingStagger && bLap1HairpinSurvival)
                    ? 1.35 : (bLeadBrakingStagger ? 0.58 : 0.35);
                if (AbsDnSide < SideCombinedHalfW + StaggerLatMargin && GapM < (bLeadBrakingStagger ? 18.0 : 12.0))
                {
                    const double AheadCap = ManeuverDetail::ComputeSimpleLaneBrakeCap(
                        Ego, *AheadCar, GapM, HardBumperBufferM, AbsUpcomingKSide, DirtyAirDownforceScale);
                    if (SpeedCapMps <= 0.0 || AheadCap < SpeedCapMps)
                    {
                        SpeedCapMps = AheadCap;
                        bHasLead = true;
                        LeadAccel = AheadCar->AccelMps2;
                        GapErr = GapM - (HardBumperBufferM + 2.0);
                    }
                }
                continue;
            }

            const double MultiPackLatPad = bLap1HairpinSurvival ? 1.15 : 0.65;
            const bool bAheadInOurLane = (DnAhead < AheadCombW + MultiPackLatPad) || (Nb.MinTtcS < 2.0);
            if (bAheadInOurLane)
            {
                const double AheadCap = ManeuverDetail::ComputeSimpleLaneBrakeCap(
                    Ego, *AheadCar, GapM, HardBumperBufferM, AbsUpcomingKSide, DirtyAirDownforceScale);
                if (SpeedCapMps <= 0.0 || AheadCap < SpeedCapMps)
                {
                    SpeedCapMps = AheadCap;
                    bHasLead = true;
                    LeadAccel = AheadCar->AccelMps2;
                    GapErr = GapM - (HardBumperBufferM + 2.5);
                }
            }
        }

        if (Mem.TargetCarIndex == ClosestSide->CarIndex || Mem.ChosenPassSign == 0)
        {
            Mem.TargetCarIndex = ClosestSide->CarIndex;
            Mem.ChosenPassSign = (Ego.LateralM >= ClosestSide->LateralM) ? +1 : -1;
            Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.5);
        }

        const double SideCornerBound = (AbsUpcomingKSide > 0.0035) ? FMath::Min(SafeHalfW, 4.95) : SafeHalfW;
        Plan.Maneuver = bTriggered3WideLift ? EManeuverType::StrategicYield : EManeuverType::SustainedSideBySide;
        Plan.LaneSlot = AssignedSlot;
        Plan.TargetTrackLatM = FMath::Clamp(DesiredTrackLat, -SideCornerBound, SideCornerBound);
        Plan.BlendRateMps = 4.0;
        Plan.SpeedCapMps = SpeedCapMps;
        Plan.LeadAccelMps2 = LeadAccel;
        Plan.GapErrorM = GapErr;
        Plan.PrimaryOpponentIndex = ClosestSide->CarIndex;
        Plan.bUseTrackCenterlineLat = true;
        Plan.bSideBySide = true;
        Plan.bHasLongitudinalLead = bHasLead;
        Plan.bActive = true;
        if (bTriggered3WideLift)
            Plan.FiaFlags |= ToMask(EFIAEnforcementFlags::Enforced3WideLift);
        return FinishPlan(Plan);
    }

    // =========================================================================
    // PRIORITY 2: 6 OFFENSIVE PLAYS (O1-O5; O6 handled above) + DIRTY-AIR ESCAPE
    // Evaluated via continuous Utility Matrix J(m) with 2-3 corner tactical horizon!
    // =========================================================================
    if (ClosestAhead && AheadPred)
    {
        const double Dn = ClosestAhead->LateralM - Ego.LateralM;
        const double AbsDn = FMath::Abs(Dn);
        const double CombinedHalfW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
        const double MinLatSpacingM = CombinedHalfW + FMath::Max(0.85, Pers.SideBySideClearanceM * 0.92);
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double DesiredFollowGapM = FMath::Max(Pers.MinFollowGapM, Ego.SpeedMps * Pers.FollowingGapTimeS);

        const double PhaseLeadS = FMath::Clamp(BestAheadDs / FMath::Max(Ego.SpeedMps, 12.0), 0.0, 0.45);
        const double AheadAccelClamped = FMath::Clamp(ClosestAhead->AccelMps2, -16.0, 10.0);
        const double TrueClosingMps = ClosingMps + AheadAccelClamped * PhaseLeadS;
        const bool bAheadBraking = (AheadAccelClamped < (bLap1T1PackFunnel ? -0.45 : -1.2));
        const bool bHighSpeedSweeper = Horizon.bHighSpeedSweeperAhead;
        const bool bTightHairpin = Input.MidCurvAbs > 0.0155;

        if (bHighSpeedSweeper || (bLap1HairpinSurvival && bAheadBraking))
        {
            Mem.HoldTimerS = 0.0;
            Mem.DummyFeintTimerS = 0.0;
        }

        // Lap 1 opening-complex / La Source & Abbey T1 pack survival: never launch a fresh overtake
        // lunge right out of the standing-start corridor into T1 braking or a tight Lap 1 hairpin
        // without already being cleanly side-by-side!
        const bool bLap1HairpinLockout = (bLap1T1PackFunnel
                && (bAheadBraking || AbsUpcomingKGlobal > 0.0025 || ClosingMps <= 2.2))
            || (bLap1HairpinSurvival
                && (bAheadBraking || Horizon.bTightHairpinAhead || (C0 && C0->DistToEntryM < 150.0)));

        const bool bAlreadyCommitted = (Mem.HoldTimerS > 0.0)
            && (Mem.TargetCarIndex == ClosestAhead->CarIndex)
            && (Mem.ChosenPassSign != 0)
            && !bHighSpeedSweeper
            && !bLap1HairpinLockout
            && (BestAheadGapM < 24.0);

        const bool bClearToPullOut = bAlreadyCommitted
            || (AbsDn >= CombinedHalfW + 0.30)
            || (BestAheadGapM >= 3.0);

        const double C0PassScore = C0 ? C0->OvertakeScore : 0.65;
        const double C0ExitScore = C0 ? C0->ExitLeverageScore : 0.30;
        const double C0Handover = C0 ? C0->OutsideHandoverScore : 0.0;
        const double DistToBrakeM = C0 ? C0->DistToBrakeM : 120.0;
        const double DistToEntryM = C0 ? C0->DistToEntryM : 150.0;
        const double DistToApexM = C0 ? C0->DistToApexM : 180.0;
        const int32 InsideSign = (Horizon.InsideSign != 0)
            ? Horizon.InsideSign
            : ((AbsUpcomingKGlobal > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0);

        // Compute candidate Left (-1) and Right (+1) corridors via 3.5 s predictive safety check.
        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        const bool bLeftInBounds = (LeftLaneLat >= -SafeHalfW);
        const bool bRightInBounds = (RightLaneLat <= SafeHalfW);
        const bool bRearLeftClose = (Field.ClosestRearLeftIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < 6.0);
        const bool bRearRightClose = (Field.ClosestRearRightIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < 6.0);

        FCandidateLaneSafety LeftSafety, RightSafety;
        bool bLeftOpen = false;
        bool bRightOpen = false;

        const bool bCanConsiderAttack = !bHighSpeedSweeper && !bLap1HairpinLockout && bClearToPullOut;
        const bool bCanConsiderDirectPass = bCanConsiderAttack && !bTightHairpin;
        const bool bHasAttackUrgency = bAlreadyCommitted
            || (Mem.DummyFeintTimerS > 0.0 && Mem.DummyFeintTargetCar == ClosestAhead->CarIndex)
            || (Mem.SwitchbackArmedTimerS > 0.0 && Mem.SwitchbackTargetCar == ClosestAhead->CarIndex)
            || (ClosingMps > 1.75 && BestAheadGapM < 24.0 && TrueClosingMps > Pers.OvertakeCommitThresholdMps * 0.65)
            || (ClosingMps > 1.25 && BestAheadGapM < 14.0 && TrueClosingMps > Pers.OvertakeCommitThresholdMps * 0.65)
            || (ComputedAeroDraft >= 0.12 && BestAheadGapM < 13.5 && ClosingMps > 0.45 && TrueClosingMps > 0.35 && Ego.AccelMps2 > -2.5)
            || (ComputedAeroDraft >= 0.12 && DistToBrakeM >= 125.0 && DistToBrakeM <= 235.0 && BestAheadGapM < 21.0 && ClosingMps > 0.25)
            || (bAheadBraking && ClosestAhead->SpeedMps > 28.0 && BestAheadGapM < 13.5 && ClosingMps > 0.65 && Ego.SpeedMps > 32.0)
            || (Horizon.bLeadDefendingInside && C0ExitScore >= 0.38 && BestAheadGapM < 15.0 && DistToEntryM <= 145.0 && ClosingMps > 0.15);

        if (bCanConsiderAttack && bHasAttackUrgency && Input.TrackPreview)
        {
            if (bLeftInBounds && !bRearLeftClose)
            {
                LeftSafety = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, LeftLaneLat, 3.0, 0.60, ClosestAhead->CarIndex);
                bLeftOpen = LeftSafety.bCorridorOpen && (LeftSafety.MinTtcS >= 1.65);
            }
            if (bRightInBounds && !bRearRightClose)
            {
                RightSafety = FTourAISpatialField::EvaluateCandidateLane(
                    Ego, Field, *Input.TrackPreview, RightLaneLat, 3.0, 0.60, ClosestAhead->CarIndex);
                bRightOpen = RightSafety.bCorridorOpen && (RightSafety.MinTtcS >= 1.65);
            }
        }

        const bool bInsideIsRight = (InsideSign > 0);
        const bool bInsideOpen = (InsideSign != 0) ? (bInsideIsRight ? bRightOpen : bLeftOpen) : (bLeftOpen || bRightOpen);
        const bool bOutsideOpen = (InsideSign != 0) ? (bInsideIsRight ? bLeftOpen : bRightOpen) : (bLeftOpen || bRightOpen);
        const double InsideLaneLat = (InsideSign != 0) ? (bInsideIsRight ? RightLaneLat : LeftLaneLat) : RightLaneLat;
        const double OutsideLaneLat = (InsideSign != 0) ? (bInsideIsRight ? LeftLaneLat : RightLaneLat) : LeftLaneLat;
        const int32 OutsideSign = (InsideSign != 0) ? -InsideSign : -1;

        // ---------------------------------------------------------------------
        // Evaluate Utility J(m) across Offensive Plays O1, O2, O3, O4, O5!
        // ---------------------------------------------------------------------
        EManeuverType BestOffPlay = EManeuverType::Clear;
        int32 BestPassSign = 0;
        double BestTargetLat = Input.PlannedLineLatM;
        double BestBlendRate = 3.0;
        double BestUtility = -1.0;
        bool bUseCutbackSetupSpeed = false;

        if (bCanConsiderAttack && bHasAttackUrgency && (bLeftOpen || bRightOpen))
        {
            // Check active Dummy Feint (O5) continuation or handoff!
            if (Mem.DummyFeintTimerS > 0.0 && Mem.DummyFeintTargetCar == ClosestAhead->CarIndex
                && DistToBrakeM > 115.0 && Input.NearCurvAbs < 0.0032)
            {
                const bool bDefenderBitFeint = Horizon.bLeadDefendingInside
                    || ((AheadPred->LateralVelMps * Mem.DummyFeintSign) > 0.45);
                if (bDefenderBitFeint && bOutsideOpen)
                {
                    // Defender burned its 1 FIA defensive move! Snap immediately to unguarded outside (O3/O4)!
                    Mem.DummyFeintTimerS = 0.0;
                    BestOffPlay = (C0ExitScore >= 0.45 && !Horizon.bOppositeSignLinkedHandover)
                        ? EManeuverType::OverUnderCutback : EManeuverType::OutsideSweepMomentum;
                    BestPassSign = OutsideSign;
                    BestTargetLat = OutsideLaneLat;
                    BestBlendRate = 3.2;
                    BestUtility = 1.45;
                }
                else
                {
                    // Continue brief 0.55 s feint show toward inside.
                    BestOffPlay = EManeuverType::DummyFeint;
                    BestPassSign = Mem.DummyFeintSign;
                    BestTargetLat = FMath::Clamp(ClosestAhead->LateralM + Mem.DummyFeintSign * 1.35, -SafeHalfW, SafeHalfW);
                    BestBlendRate = 2.8;
                    BestUtility = 1.35;
                }
            }
            else if (!Horizon.bStayInTowBeforePullOut || bAlreadyCommitted || (DistToBrakeM >= 125.0 && DistToBrakeM <= 235.0))
            {
                auto ConsiderPlay = [&](EManeuverType Play, int32 Sign, double LatM, double BlendMps, double Utility, bool bCutbackCap = false)
                {
                    if (Utility > BestUtility)
                    {
                        BestUtility = Utility;
                        BestOffPlay = Play;
                        BestPassSign = Sign;
                        BestTargetLat = LatM;
                        BestBlendRate = BlendMps;
                        bUseCutbackSetupSpeed = bCutbackCap;
                    }
                };

                const double HystBonus = 0.22;

                // O5: Dummy / Feint (straight approach 125-235 m before braking, both lanes open, max 1/straight).
                const bool bCanFeint = bCanConsiderDirectPass && (InsideSign != 0) && bInsideOpen && bOutsideOpen
                    && (Mem.DummyFeintsUsedThisStraight == 0)
                    && !bAlreadyCommitted
                    && !bAheadBraking
                    && (Input.NearCurvAbs < 0.0028)
                    && (DistToBrakeM >= 125.0 && DistToBrakeM <= 235.0)
                    && (BestAheadGapM >= 7.0 && BestAheadGapM <= 22.0)
                    && (C0PassScore >= 0.40)
                    && (Horizon.RacePhase != ERacePhase::Lap1Survival)
                    && (ClosingMps > 0.25 || ComputedAeroDraft >= 0.14);
                if (bCanFeint)
                {
                    const double UFeint = 1.10 + 0.35 * C0PassScore + 0.25 * ComputedAeroDraft;
                    ConsiderPlay(EManeuverType::DummyFeint, InsideSign,
                        FMath::Clamp(ClosestAhead->LateralM + InsideSign * 1.30, -SafeHalfW, SafeHalfW),
                        2.8, UFeint);
                }

                // Only evaluate pull-out attacks if NOT intentionally staying tucked in slipstream far before D_pullout!
                const bool bAllowPullOutNow = bAlreadyCommitted || !Horizon.bStayInTowBeforePullOut
                    || Horizon.bInPullOutWindow || bAheadBraking || (BestAheadGapM <= 11.5);
                if (bAllowPullOutNow)
                {
                    // O1: Slipstream Tow & Late-Pull Inside Attack.
                    const double BoldBonus = (Input.DriverDNA.RacecraftBoldness - 0.65) * 0.45;
                    const double BrakeDiveBonus = (Input.DriverDNA.BrakeAggression - 0.65) * 0.42;
                    const double LineStyleVU = FMath::Clamp(Input.DriverDNA.LineStyleVU, -1.0, 1.0);
                    const bool bCanO1 = bCanConsiderDirectPass && bInsideOpen
                        && (C0PassScore >= Horizon.MinPassUtilityThreshold * 0.65 || !Input.bHasTrackSamples)
                        && (Input.NearCurvAbs < 0.0055 || !Input.bHasTrackSamples)
                        && (ComputedAeroDraft >= 0.10 || (bAlreadyCommitted && Mem.ActiveManeuver == EManeuverType::SlipstreamLatePullInside))
                        && (BestAheadGapM <= (Horizon.bInPullOutWindow ? 21.5 : 19.5))
                        && (ClosingMps > (Horizon.bInPullOutWindow ? 0.22 : 0.30) || bAlreadyCommitted)
                        && (!Horizon.bPreferExitSetupOverDive || C0PassScore >= 0.55);
                    if (bCanO1)
                    {
                        const int32 SignO1 = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
                        const double LatO1 = (SignO1 > 0) ? RightLaneLat : LeftLaneLat;
                        const double Hyst = (Mem.ActiveManeuver == EManeuverType::SlipstreamLatePullInside && bAlreadyCommitted) ? HystBonus : 0.0;
                        const double UO1 = 0.56 + 0.44 * C0PassScore + 0.40 * ComputedAeroDraft
                            + 0.28 * Pers.InsideDiveBias + BoldBonus + Hyst;
                        ConsiderPlay(EManeuverType::SlipstreamLatePullInside, SignO1, LatO1, 3.1, UO1);
                    }

                    // O2: Inside Late-Braking Dive / Trail-Brake Out-Braking (with FIA anti-dive-bomb check).
                    const bool bAtTurnInNoOverlap = Input.bHasTrackSamples
                        && ((C0 && C0->DistToApexM <= 52.0) || Input.NearCurvAbs > 0.0065)
                        && (BestAheadGapM > 0.35);
                    const bool bCanO2 = bCanConsiderDirectPass && bInsideOpen
                        && !bAtTurnInNoOverlap
                        && (Input.NearCurvAbs < 0.0060 || !Input.bHasTrackSamples)
                        && (BestAheadGapM <= 13.5)
                        && (C0PassScore >= Horizon.MinPassUtilityThreshold * 0.85 || !Input.bHasTrackSamples)
                        && ((bAheadBraking && ClosingMps > 0.50 && ClosestAhead->SpeedMps > 26.0)
                            || (ClosingMps > 0.65 && TrueClosingMps > Pers.OvertakeCommitThresholdMps * 0.65)
                            || (bAlreadyCommitted && Mem.ActiveManeuver == EManeuverType::InsideLateBrakeDive));
                    if (bCanO2)
                    {
                        const int32 SignO2 = (InsideSign != 0) ? InsideSign : (bRightOpen ? +1 : -1);
                        const double LatO2 = (SignO2 > 0) ? RightLaneLat : LeftLaneLat;
                        const double Hyst = (Mem.ActiveManeuver == EManeuverType::InsideLateBrakeDive && bAlreadyCommitted) ? HystBonus : 0.0;
                        const double BrakeBonus = bAheadBraking ? 0.28 : 0.0;
                        const double UO2 = 0.52 + 0.46 * C0PassScore + BrakeBonus
                            + 0.34 * Pers.InsideDiveBias + BrakeDiveBonus + BoldBonus
                            + ((Ego.LateralM - ClosestAhead->LateralM) * SignO2 > 0.0 ? 0.14 : 0.0)
                            + Hyst;
                        ConsiderPlay(EManeuverType::InsideLateBrakeDive, SignO2, LatO2, 3.2, UO2);
                    }

                    // O3: Outside Sweep & Momentum Hold (turning outside at c0 into inside at opposite-sign c1!).
                    const FHorizonCornerRef* C1Ref = (Horizon.NumCorners >= 2 && Horizon.Corners[1].bValid)
                        ? &Horizon.Corners[1] : nullptr;
                    const bool bNextIsTightHairpin = C1Ref && C1Ref->bIsHairpinOrChicane && C1Ref->MinApexSpeedMps < 25.5;
                    const bool bO3ZoneValid = !Input.bHasTrackSamples
                        || (C0PassScore >= Horizon.MinPassUtilityThreshold * 0.70)
                        || (Horizon.bLeadDefendingInside && C0PassScore >= 0.25);
                    const bool bCanO3 = bCanConsiderDirectPass && bOutsideOpen
                        && bO3ZoneValid
                        && (!Horizon.bTightHairpinAhead || Horizon.bLeadDefendingInside)
                        && !(C0 && C0->MinApexSpeedMps < 27.0 && C0->DistToApexM < 85.0 && !Horizon.bLeadDefendingInside)
                        && !(Horizon.bOppositeSignLinkedHandover && bNextIsTightHairpin && C0PassScore < 0.45)
                        && (Input.NearCurvAbs < 0.0065 || !Input.bHasTrackSamples)
                        && (BestAheadGapM <= 18.0)
                        && (ClosingMps > 0.50 || bAheadBraking || bAlreadyCommitted || Horizon.bLeadDefendingInside)
                        && (Horizon.bOppositeSignLinkedHandover || Horizon.bLeadDefendingInside
                            || Pers.InsideDiveBias < -0.15 || LineStyleVU < -0.35 || !bInsideOpen || (InsideSign == 0));
                    if (bCanO3)
                    {
                        const int32 SignO3 = (InsideSign != 0) ? OutsideSign : (bLeftOpen ? -1 : +1);
                        const double RawLatO3 = (SignO3 > 0) ? RightLaneLat : LeftLaneLat;
                        const double OutsideCornerBound = (Input.MidCurvAbs > 0.0055) ? FMath::Min(SafeHalfW, 3.05) : SafeHalfW;
                        const double LatO3 = FMath::Clamp(RawLatO3, -OutsideCornerBound, OutsideCornerBound);
                        const double Hyst = (Mem.ActiveManeuver == EManeuverType::OutsideSweepMomentum && bAlreadyCommitted) ? HystBonus : 0.0;
                        const double HandoverBonus = Horizon.bOppositeSignLinkedHandover ? (0.36 + 0.45 * C0Handover) : 0.0;
                        const double DefCoverBonus = Horizon.bLeadDefendingInside ? 0.38 : 0.0;
                        const double BiasBonus = 0.46 * (-Pers.InsideDiveBias) + 0.22 * FMath::Max(0.0, -LineStyleVU);
                        const double UO3 = 0.44 + 0.36 * C0PassScore + 0.32 * ComputedAeroDraft
                            + HandoverBonus + DefCoverBonus + BiasBonus + BoldBonus * 0.7
                            + ((Ego.LateralM - ClosestAhead->LateralM) * SignO3 > 0.0 ? 0.10 : 0.0)
                            + Hyst;
                        ConsiderPlay(EManeuverType::OutsideSweepMomentum, SignO3, LatO3, 2.9, UO3);
                    }

                    // O4: Over-Under / Cutback / Switchback (when defender tightly covers inside into high-U_exit corner!).
                    const bool bCanO4 = (InsideSign != 0)
                        && !bLap1T1PackFunnel
                        && (C0ExitScore >= 0.40)
                        && (Horizon.bLeadDefendingInside || Mem.SwitchbackArmedTimerS > 0.0)
                        && (BestAheadGapM <= 15.0)
                        && (DistToEntryM <= 135.0)
                        && (bOutsideOpen || bInsideOpen);
                    if (bCanO4)
                    {
                        // Entry phase (DistToApexM > 16 m): stay cleanly on wide racing-line entry (clamped <= 3.25 m
                        // so a switchback setup NEVER washes wide past track limits!).
                        // Exit phase (DistToApexM <= 16 m): dive underneath onto the inside exit corridor!
                        const bool bSwitchbackExitPhase = (DistToApexM <= 16.0);
                        const double CutbackBound = FMath::Min(SafeHalfW, 3.25);
                        const int32 SignO4 = (bSwitchbackExitPhase && bInsideOpen) ? InsideSign : OutsideSign;
                        const double LatO4 = bSwitchbackExitPhase
                            ? FMath::Clamp(bInsideOpen ? InsideLaneLat : (Input.PlannedLineLatM + InsideSign * 1.4), -CutbackBound, CutbackBound)
                            : FMath::Clamp(Input.PlannedLineLatM + OutsideSign * 0.90, -CutbackBound, CutbackBound);
                        const double Hyst = (Mem.ActiveManeuver == EManeuverType::OverUnderCutback && Mem.SwitchbackArmedTimerS > 0.0) ? HystBonus : 0.0;
                        const double VLineCutbackBonus = 0.24 * FMath::Max(0.0, LineStyleVU);
                        const double UO4 = 0.44 + 0.52 * C0ExitScore
                            + (Horizon.bLeadDefendingInside ? 0.45 : 0.0)
                            + (Horizon.bPreferExitSetupOverDive ? 0.18 : 0.0)
                            + (bAtTurnInNoOverlap ? 0.25 : 0.0)
                            + VLineCutbackBonus
                            + Hyst;
                        ConsiderPlay(EManeuverType::OverUnderCutback, SignO4, LatO4, 2.6, UO4, !bSwitchbackExitPhase);
                    }
                }
            }
        }

        // Preserve hysteresis across ticks for the chosen passing play.
        int32 PassSign = 0;
        if (BestOffPlay != EManeuverType::Clear && BestPassSign != 0)
        {
            PassSign = BestPassSign;
            if (BestOffPlay == EManeuverType::DummyFeint)
            {
                if (Mem.DummyFeintTimerS <= 0.0)
                {
                    Mem.DummyFeintTimerS = 0.55;
                    Mem.DummyFeintSign = BestPassSign;
                    Mem.DummyFeintTargetCar = ClosestAhead->CarIndex;
                    Mem.DummyFeintsUsedThisStraight = 1;
                    Mem.LastFeintResetCornerId = Horizon.ActiveCornerId;
                }
            }
            else if (BestOffPlay == EManeuverType::OverUnderCutback)
            {
                Mem.SwitchbackArmedTimerS = FMath::Max(Mem.SwitchbackArmedTimerS, 1.8);
                Mem.SwitchbackTargetCar = ClosestAhead->CarIndex;
                Mem.ChosenPassSign = PassSign;
                Mem.TargetCarIndex = ClosestAhead->CarIndex;
                Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.8);
            }
            else
            {
                if (!bAlreadyCommitted)
                {
                    Mem.ChosenPassSign = PassSign;
                    Mem.TargetCarIndex = ClosestAhead->CarIndex;
                    Mem.HoldTimerS = 2.4;
                }
                else if (ClosingMps > 0.35 || AbsDn >= CombinedHalfW + 0.30)
                {
                    Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.5);
                }
            }
        }

        // Predictive parallel-lane check (preserves 3.0-A braking-zone overtaking persistence!).
        const bool bEgoOnChosenPassSide = (PassSign != 0)
            && ((PassSign > 0 && Ego.LateralM > ClosestAhead->LateralM)
                || (PassSign < 0 && Ego.LateralM < ClosestAhead->LateralM));
        const double RelLatClosingMps = (Ego.LateralM > ClosestAhead->LateralM)
            ? (AheadPred->LateralVelMps - Ego.LateralVelMps)
            : (Ego.LateralVelMps - AheadPred->LateralVelMps);
        const bool bCornerOrBrakePhase = bAheadBraking || (Input.NearCurvAbs > 0.0045);
        const bool bNoOverlapTurnInGate = Input.bHasTrackSamples
            && ((Input.NearCurvAbs > 0.0065) || (Input.MidCurvAbs > 0.013))
            && (BestAheadGapM > 0.25)
            && (bAheadBraking || Input.NearCurvAbs > 0.0080 || Input.MidCurvAbs > 0.015);
        const double RequiredParallelDoorM = bCornerOrBrakePhase ? 0.68 : 0.48;
        const double MaxLatClosingMps = bCornerOrBrakePhase ? 0.35 : 0.85;
        const bool bParallelPassEstablished = bEgoOnChosenPassSide
            && !bNoOverlapTurnInGate
            && !bLap1HairpinLockout
            && (BestOffPlay != EManeuverType::DummyFeint)
            && (AbsDn >= CombinedHalfW + RequiredParallelDoorM)
            && (RelLatClosingMps < MaxLatClosingMps);

        const bool bLap1HairpinFunnelConverge = (bLap1HairpinSurvival || bLap1T1PackFunnel)
            && (bAheadBraking || AheadAccelClamped < -0.35 || Horizon.bTightHairpinAhead || BestAheadGapM < 10.5)
            && (BestAheadGapM > 0.25) && (AbsDn < 7.0);
        const bool bPredictedConvergence = (!bParallelPassEstablished
            && (AheadPred->MinTtcS < 2.35
                || (bAheadBraking && AheadAccelClamped < -10.0 && AheadPred->bPredictedOverlap
                    && AheadPred->MinLatClearanceM < 2.2)))
            || bLap1HairpinFunnelConverge;
        const double InlineClearThreshM = CombinedHalfW + (PassSign != 0 ? RequiredParallelDoorM : 0.75);
        const bool bStillInline = !bParallelPassEstablished
            && ((AbsDn < InlineClearThreshM) || bPredictedConvergence);

        double SpeedCapMps = 0.0;
        const double GapErr = BestAheadGapM - DesiredFollowGapM;
        const bool bUltraHighSpeedDraftBrake = bAheadBraking && AheadAccelClamped < -8.0
            && Ego.SpeedMps > 75.5 && ComputedAeroDraft >= 0.25;
        const bool bHeavySlipstreamClose = bUltraHighSpeedDraftBrake
            || (bAheadBraking && AheadAccelClamped < -9.5 && ComputedAeroDraft >= 0.45 && ClosingMps > 0.85);
        const double DraftExtraRangeM = bHeavySlipstreamClose
            ? (10.0 * FMath::Max(ComputedAeroDraft, 0.55))
            : ((bAheadBraking && ComputedAeroDraft >= 0.25 && ClosingMps > 1.5) ? (4.0 * ComputedAeroDraft) : 0.0);
        const double MaxInlineRangeM = (Ego.SpeedMps > 74.0) ? 62.0 : 48.0;
        const double InlineGuardRangeM = bAheadBraking
            ? (FMath::Clamp(0.62 * Ego.SpeedMps, 26.0, MaxInlineRangeM) + DraftExtraRangeM)
            : ((PassSign != 0 && BestOffPlay != EManeuverType::DummyFeint)
                ? (HardBumperBufferM + 2.2 + 0.55 * FMath::Max(0.0, ClosingMps))
                : 18.0);

        if (bStillInline && BestAheadGapM < InlineGuardRangeM)
        {
            const double EffBufferM = HardBumperBufferM + (bLap1T1PackFunnel ? 0.80 : 0.0);
            SpeedCapMps = ManeuverDetail::ComputeInlineBrakingCap(
                Ego, *ClosestAhead, BestAheadGapM, EffBufferM,
                AbsUpcomingKGlobal, DirtyAirDownforceScale, ComputedAeroDraft,
                bLap1HairpinSurvival || bLap1T1PackFunnel);
        }

        // Over-Under Cutback entry setup speed modulation: gently avoid running into the defender's
        // tight inside apex so Ego can pivot underneath cleanly on exit!
        if (bUseCutbackSetupSpeed && BestAheadGapM < 6.5)
        {
            const double SetupCap = FMath::Max(8.0, ClosestAhead->SpeedMps + 1.4);
            if (SpeedCapMps <= 0.0 || SetupCap < SpeedCapMps)
            {
                SpeedCapMps = SetupCap;
            }
        }

        // Multi-car pack anti-rear-end guard against ClosestInlineAhead.
        if (ClosestInlineAhead && InlineAheadPred && InlineAheadPred->InitialBumperGapM < 36.0)
        {
            const double InlineCap = ManeuverDetail::ComputeSimpleLaneBrakeCap(
                Ego, *ClosestInlineAhead, InlineAheadPred->InitialBumperGapM, HardBumperBufferM,
                AbsUpcomingKGlobal, DirtyAirDownforceScale);
            if (InlineCap > 0.0 && Ego.SpeedMps > InlineCap && (SpeedCapMps <= 0.0 || InlineCap < SpeedCapMps))
            {
                SpeedCapMps = InlineCap;
            }
        }

        if (PassSign != 0 && BestOffPlay != EManeuverType::Clear)
        {
            const double MaxPassK = FMath::Max(Input.MidCurvAbs, Input.NearCurvAbs);
            const double PassCornerBound = (MaxPassK > 0.0055)
                ? FMath::Min(SafeHalfW, 3.65)
                : ((MaxPassK > 0.0030) ? FMath::Min(SafeHalfW, 4.35) : FMath::Min(SafeHalfW, 4.75));
            const double PassTrackLat = FMath::Clamp(BestTargetLat, -PassCornerBound, PassCornerBound);
            // Ensure NO 3rd car ahead in our chosen passing lane is close & braking!
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestAhead->CarIndex || Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= 36.0) continue;
                const FCarKinematicInput* OtherAhead = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
                if (!OtherAhead) continue;
                const double CombW = Ego.HalfWidthM + OtherAhead->HalfWidthM;
                const double DnToPassLane = FMath::Abs(OtherAhead->LateralM - PassTrackLat);
                const double DnToEgo = FMath::Abs(OtherAhead->LateralM - Ego.LateralM);
                if (DnToPassLane < CombW + 0.65 || DnToEgo < CombW + 0.55)
                {
                    const double OtherCap = ManeuverDetail::ComputeSimpleLaneBrakeCap(
                        Ego, *OtherAhead, Nb.InitialBumperGapM, HardBumperBufferM,
                        AbsUpcomingKGlobal, DirtyAirDownforceScale);
                    if (OtherCap > 0.0 && Ego.SpeedMps > OtherCap && (SpeedCapMps <= 0.0 || OtherCap < SpeedCapMps))
                    {
                        SpeedCapMps = OtherCap;
                    }
                }
            }

            Plan.Maneuver = BestOffPlay;
            Plan.LaneSlot = (PassSign == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
            Plan.TargetTrackLatM = PassTrackLat;
            Plan.BlendRateMps = BestBlendRate;
            Plan.SpeedCapMps = SpeedCapMps;
            Plan.LeadAccelMps2 = ClosestAhead->AccelMps2;
            Plan.GapErrorM = GapErr;
            Plan.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            Plan.UtilityScore = BestUtility;
            Plan.bUseTrackCenterlineLat = (BestOffPlay != EManeuverType::DummyFeint);
            Plan.bHasLongitudinalLead = (SpeedCapMps > 0.0);
            Plan.bActive = true;
            return FinishPlan(Plan);
        }

        // Dirty-Air Escape Line (RFC Section 1.3): when following 8-35 m in a high-speed aero corner
        // without an active pass, offset 0.7-1.4 m laterally out of turbulent wake (if corridor is safe!).
        if (Horizon.bDirtyAirEscapeActive && Input.TrackPreview && !bLap1HairpinSurvival)
        {
            const double EscapeTrackLat = FMath::Clamp(
                Input.PlannedLineLatM + Horizon.DirtyAirEscapeOffsetM, -SafeHalfW, SafeHalfW);
            const FCandidateLaneSafety EscapeSafe = FTourAISpatialField::EvaluateCandidateLane(
                Ego, Field, *Input.TrackPreview, EscapeTrackLat, 1.8, 0.75);
            if (EscapeSafe.bCorridorOpen && EscapeSafe.MinTtcS >= 2.2)
            {
                Plan.Maneuver = EManeuverType::DirtyAirEscape;
                Plan.TargetTrackLatM = EscapeTrackLat;
                Plan.BlendRateMps = 1.6;
                Plan.SpeedCapMps = SpeedCapMps;
                Plan.LeadAccelMps2 = ClosestAhead->AccelMps2;
                Plan.GapErrorM = GapErr;
                Plan.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                Plan.bHasLongitudinalLead = (SpeedCapMps > 0.0);
                Plan.bActive = true;
                return FinishPlan(Plan);
            }
        }

        // Slipstream Tow Tuck (while waiting for D_pullout on a long straight!) or inline follow/yield.
        if (bStillInline && (SpeedCapMps > 0.0 || BestAheadGapM < DesiredFollowGapM * 1.4 || Horizon.bStayInTowBeforePullOut))
        {
            double FollowTargetLat = Input.PlannedLineLatM;
            double FollowBlendRate = 2.0;
            if (Horizon.bStayInTowBeforePullOut && SpeedCapMps <= 0.0 && !bAheadBraking && Input.NearCurvAbs < 0.0025)
            {
                // Tuck cleanly behind lead car's wake core to maximize +4-8 km/h tow before D_pullout.
                FollowTargetLat = FMath::Clamp(ClosestAhead->LateralM, -SafeHalfW, SafeHalfW);
                FollowBlendRate = 1.8;
            }
            Plan.Maneuver = SpeedCapMps > 0.0 ? EManeuverType::StrategicYield : EManeuverType::Drafting;
            Plan.TargetTrackLatM = FollowTargetLat;
            Plan.BlendRateMps = FollowBlendRate;
            Plan.SpeedCapMps = SpeedCapMps;
            Plan.LeadAccelMps2 = ClosestAhead->AccelMps2;
            Plan.GapErrorM = GapErr;
            Plan.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            Plan.bHasLongitudinalLead = (SpeedCapMps > 0.0);
            Plan.bActive = true;
            return FinishPlan(Plan);
        }
    }

    // =========================================================================
    // PRIORITY 3: SAFE REJOIN + FULL 4-PLAY DEFENSIVE ENGINE (D1-D4)
    // =========================================================================
    const bool bJustPassedBehind = ClosestBehind
        && (BestBehindGapM < 4.0)
        && (Mem.HoldTimerS > 0.0)
        && (Mem.ChosenPassSign != 0)
        && (Mem.TargetCarIndex == ClosestBehind->CarIndex);
    if (bJustPassedBehind)
    {
        const double RejoinClearM = Ego.HalfWidthM + ClosestBehind->HalfWidthM + Pers.SideBySideClearanceM;
        const double DnBehind = FMath::Abs(ClosestBehind->LateralM - Ego.LateralM);
        if (FMath::Abs(Mem.LastDesiredOffsetM) > 0.35 && DnBehind < RejoinClearM + 0.8)
        {
            Plan.Maneuver = EManeuverType::SafeRejoin;
            Plan.TargetTrackLatM = FMath::Clamp(Input.PlannedLineLatM + Mem.LastDesiredOffsetM, -SafeHalfW, SafeHalfW);
            Plan.BlendRateMps = 1.2;
            Plan.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            Plan.bActive = true;
            return FinishPlan(Plan);
        }
    }

    // Count rear threats within 42 m for D4 (Multi-Car Mirror Management: P2 + P3 behind!).
    int32 NumRearThreats = 0;
    for (int32 I = 0; I < Field.NumNeighbors; ++I)
    {
        const FNeighborPrediction& Nb = Field.Neighbors[I];
        if (Nb.InitialDsM < 0.0 && Nb.InitialBumperGapM >= 4.0 && Nb.InitialBumperGapM <= 42.0)
        {
            ++NumRearThreats;
        }
    }

    const bool bBlockedAheadForDefend = ClosestAhead && (BestAheadGapM < 26.0)
        && (ClosestAhead->AccelMps2 < -0.5 || Ego.SpeedMps > ClosestAhead->SpeedMps + 1.0);
    const bool bRearQuarterThreat = (Field.ClosestRearLeftIdx != INDEX_NONE
        && Field.Neighbors[Field.ClosestRearLeftIdx].InitialBumperGapM < 7.0)
        || (Field.ClosestRearRightIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestRearRightIdx].InitialBumperGapM < 7.0);
    const bool bBrakingHardLock = (Ego.AccelMps2 < -1.2);

    const double C0PassScoreDef = C0 ? C0->OvertakeScore : 0.60;
    const double C0ExitScoreDef = C0 ? C0->ExitLeverageScore : 0.30;
    const double DistToBrakeDef = C0 ? C0->DistToBrakeM : 140.0;
    const double DistToEntryDef = C0 ? C0->DistToEntryM : 160.0;
    const double DistToExitDef = C0 ? C0->DistToExitM : 220.0;

    // Determine inside sign of upcoming passing corner (using multi-corner topology first, then preview fallback).
    int32 DefendInsideSign = Horizon.InsideSign;
    if (DefendInsideSign == 0 && AbsUpcomingKGlobal > 0.0012)
    {
        DefendInsideSign = (Input.UpcomingSignedCurvInvM > 0.0) ? +1 : -1;
    }
    if (DefendInsideSign == 0 && Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        for (double LookM : { 120.0, 200.0, 280.0, 360.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Ego.StationM + LookM, RV, RK, RLat, RHw, RAcc);
            if (FMath::Abs(RK) > 0.0022)
            {
                DefendInsideSign = (RK > 0.0) ? +1 : -1;
                break;
            }
        }
    }

    // D3: Exit-Protection Defense (defeating switchbacks ONLY after Ego genuinely defended inside
    // on the approach straight into a high-U_exit corner — never jumping across the track from free air!).
    if (ClosestBehind && !bRearQuarterThreat && !bBlockedAheadForDefend && !bLap1T1PackFunnel
        && DefendInsideSign != 0
        && BestBehindGapM >= 4.5 && BestBehindGapM < 18.0
        && C0 && C0ExitScoreDef >= 0.44
        && DistToEntryDef <= 75.0 && DistToExitDef > 12.0
        && (Mem.DefendMovesUsedThisStraight >= 1 || Mem.ExitProtectTimerS > 0.0))
    {
        const double CornerProtectBound = FMath::Min(SafeHalfW, 3.35);
        const double InsideApexLat = FMath::Clamp(
            Input.PlannedLineLatM + DefendInsideSign * 1.65, -CornerProtectBound, CornerProtectBound);
        // Never move laterally toward the rival under braking: only hold already-established inside line!
        const bool bAlreadyOnInside = FMath::Abs(Ego.LateralM - InsideApexLat) < 1.15;
        if (!bBrakingHardLock || bAlreadyOnInside)
        {
            Mem.ExitProtectTimerS = FMath::Max(Mem.ExitProtectTimerS, 0.85);
            Plan.Maneuver = EManeuverType::ExitProtectionDefense;
            Plan.LaneSlot = ELaneSlot::Inside;
            Plan.TargetTrackLatM = bBrakingHardLock ? FMath::Clamp(Ego.LateralM, -CornerProtectBound, CornerProtectBound) : InsideApexLat;
            Plan.BlendRateMps = bBrakingHardLock ? 0.4 : 1.8;
            Plan.PrimaryOpponentIndex = ClosestBehind->CarIndex;
            Plan.DefendShiftAppliedM = FMath::Abs(Plan.TargetTrackLatM - Input.PlannedLineLatM);
            Plan.bActive = true;
            return FinishPlan(Plan);
        }
    }

    if (bBrakingHardLock || !ClosestBehind || BestBehindGapM < 6.0 || bRearQuarterThreat
        || bBlockedAheadForDefend || Input.NearCurvAbs > 0.0055)
    {
        Mem.DefendHoldTimerS = 0.0;
    }

    if (ClosestBehind && DefendInsideSign != 0 && !bBrakingHardLock && !bRearQuarterThreat && !bBlockedAheadForDefend
        && !bLap1T1PackFunnel && !Horizon.bHighSpeedSweeperAhead
        && BestBehindGapM >= 6.0 && BestBehindGapM <= 34.0 && Ego.AccelMps2 > -1.0
        && Input.NearCurvAbs < 0.0055)
    {
        const double BehindDs = BestBehindGapM + Ego.HalfLengthM + ClosestBehind->HalfLengthM;
        const double BehindPhaseS = FMath::Clamp(BehindDs / FMath::Max(ClosestBehind->SpeedMps, 12.0), 0.0, 0.45);
        const double EgoAccelClamped = FMath::Clamp(Ego.AccelMps2, -16.0, 10.0);
        const double RawClosingMps = ClosestBehind->SpeedMps - Ego.SpeedMps;
        const double TrueClosingMps = RawClosingMps + EgoAccelClamped * BehindPhaseS;
        const bool bChallengerInTow = (BestBehindGapM < 28.0)
            && (FMath::Abs(ClosestBehind->LateralM - Ego.LateralM) < 2.4)
            && (Ego.SpeedMps > 38.0);
        const bool bApproachingPassZone = (C0PassScoreDef >= 0.35 && DistToBrakeDef >= 45.0 && DistToBrakeDef <= 360.0)
            || (!Input.bHasTrackSamples && AbsUpcomingKGlobal < 0.0055);
        const bool bThreatened = bApproachingPassZone
            && ((RawClosingMps > 0.50 && TrueClosingMps > 0.40)
                || (bChallengerInTow && BestBehindGapM < 28.0 && RawClosingMps > 0.05)
                || (BestBehindGapM < 15.0 && RawClosingMps > -0.10));

        Plan.bThreatenedDefenseApproach = bThreatened;

        if (bThreatened || Mem.DefendHoldTimerS > 0.0)
        {
            const bool bCanUseSingleMove = (Mem.DefendMovesUsedThisStraight == 0) || (Mem.DefendHoldTimerS > 0.0);
            if (!bCanUseSingleMove)
            {
                // FIA hard 1-move limit: challenger switched sides after we already used our 1 move!
                Plan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
            }
            else
            {
                const double BaseDefend = FMath::Max(Pers.DefenseAssertiveness, Input.DriverDNA.DefenseCommitment);
                const double EffDefend = FMath::Clamp(BaseDefend * Horizon.DefenseAssertivenessScale, 0.15, 1.0);
                EManeuverType DefPlay = Mem.ActiveManeuver;

                if (Mem.DefendHoldTimerS <= 0.0)
                {
                    // Choose among D4 (Multi-Car Mirror), D2 (Mid-Track Squeeze), and D1 (Proactive One-Move Inside).
                    if (NumRearThreats >= 2 && BestBehindGapM <= 24.0)
                    {
                        DefPlay = EManeuverType::MultiCarMirrorManagement;
                        Mem.DefendShiftM = DefendInsideSign * FMath::Clamp(1.30 + 0.35 * EffDefend, 1.28, 1.65);
                    }
                    else if (C0ExitScoreDef >= 0.42 && RawClosingMps < 1.35 && BestBehindGapM >= 10.5
                        && Input.DriverDNA.DefenseCommitment < 0.85)
                    {
                        DefPlay = EManeuverType::MidTrackSqueeze;
                        Mem.DefendShiftM = DefendInsideSign * FMath::Clamp(1.32 + 0.48 * EffDefend, 1.30, 1.80);
                    }
                    else
                    {
                        DefPlay = EManeuverType::ProactiveOneMoveInside;
                        // Decisive >= 1.35 m inside positioning BEFORE braking zone (leaving < 1 car width inside).
                        const double DesiredShiftMag = FMath::Clamp(1.40 + 0.95 * EffDefend, 1.35, 2.35);
                        Mem.DefendShiftM = DefendInsideSign * DesiredShiftMag;
                    }
                    Mem.DefendHoldTimerS = 1.8;
                    Mem.DefendMovesUsedThisStraight = 1;
                    Mem.LastDefenseResetCornerId = Horizon.ActiveCornerId;
                }
                else if (!IsDefensivePlay(DefPlay))
                {
                    DefPlay = EManeuverType::ProactiveOneMoveInside;
                }

                const double DefBound = FMath::Min(SafeHalfW, 3.85);
                const double TargetLat = FMath::Clamp(Input.PlannedLineLatM + Mem.DefendShiftM, -DefBound, DefBound);
                Plan.Maneuver = DefPlay;
                Plan.LaneSlot = (DefPlay == EManeuverType::ProactiveOneMoveInside) ? ELaneSlot::Inside : ELaneSlot::Middle;
                Plan.TargetTrackLatM = TargetLat;
                Plan.BlendRateMps = 2.1;
                Plan.PrimaryOpponentIndex = ClosestBehind->CarIndex;
                Plan.DefendShiftAppliedM = FMath::Abs(TargetLat - Input.PlannedLineLatM);
                Plan.bActive = true;
                return FinishPlan(Plan);
            }
        }
    }

    // =========================================================================
    // PRIORITY 4: CLEAR / FREE AIR -- smooth return onto optimal racing line
    // =========================================================================
    Mem.ChosenPassSign = 0;
    Mem.TargetCarIndex = INDEX_NONE;
    Mem.LastDesiredOffsetM = 0.0;
    Plan.Maneuver = EManeuverType::Clear;
    Plan.LaneSlot = ELaneSlot::None;
    Plan.TargetTrackLatM = Input.PlannedLineLatM;
    Plan.BlendRateMps = 1.8;
    Plan.bActive = false;
    return FinishPlan(Plan);
}
}
