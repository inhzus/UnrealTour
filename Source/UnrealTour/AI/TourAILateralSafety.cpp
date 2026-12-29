#include "TourAILateralSafety.h"
#include "TourAICircuitTopology.h"
#include "TourAISpatialField.h"
#include "TourAITrajectorySolver.h"
#include "../TourRacingDriver.h"

namespace TourAI
{
namespace LateralSafetyDetail
{
    inline FVector2D RightNormal2D(FVector2D T) { return FVector2D(-T.Y, T.X); }

    // WP3: C^1-smooth symmetric soft clamp saturating gently inside [-CapM, +CapM]
    // with zero interior distortion for |ValueM| <= CapM - BandM.
    inline double SoftClampSymmetricM(double ValueM, double CapM, double BandM)
    {
        const double SafeCap = FMath::Max(0.5, CapM);
        const double SafeBand = FMath::Clamp(BandM, 0.05, SafeCap * 0.65);
        const double AbsV = FMath::Abs(ValueM);
        const double SoftStart = FMath::Max(0.0, SafeCap - SafeBand);
        if (AbsV <= SoftStart)
        {
            return ValueM;
        }
        const double Excess = AbsV - SoftStart;
        const double ClampedMag = SoftStart + SafeBand * FMath::Tanh(Excess / SafeBand);
        return (ValueM >= 0.0) ? ClampedMag : -ClampedMag;
    }

    inline double SamplePlanOffInterpM(const TourDrive::FRoute& Line,
        const TourBrakePlanner::FRouteBrakePlan& SharedPlan, double AlongCm)
    {
        const int32 NS = SharedPlan.Samples.Num();
        if (NS < 2 || Line.Length <= 0.0) return 0.0;
        const double WrappedCm = FMath::Fmod(FMath::Fmod(AlongCm, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, WrappedCm) - 1, 0, NS - 1);
        const int32 Next = (Idx + 1) % NS;
        const double SegCm = Line.Stations[Idx + 1] - Line.Stations[Idx];
        const double Frac = (Next == 0 && WrappedCm == 0.0) ? 1.0
            : FMath::Clamp((WrappedCm - Line.Stations[Idx]) / FMath::Max(1.0, SegCm), 0.0, 1.0);
        return FMath::Lerp(SharedPlan.Samples[Idx].LateralOffsetM, SharedPlan.Samples[Next].LateralOffsetM, Frac);
    }

    inline double SampleHalfWidthInterpM(const TourDrive::FRoute& Line,
        const TArray<double>* CenterHalfWidthsM, double AlongCm)
    {
        if (!CenterHalfWidthsM || CenterHalfWidthsM->Num() < 2 || Line.Length <= 0.0)
            return Line.HalfWidth * 0.01;
        const int32 N = CenterHalfWidthsM->Num();
        const double WrappedCm = FMath::Fmod(FMath::Fmod(AlongCm, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, WrappedCm) - 1, 0, N - 1);
        const int32 Next = (Idx + 1) % N;
        const double SegCm = Line.Stations[Idx + 1] - Line.Stations[Idx];
        const double Frac = (Next == 0 && WrappedCm == 0.0) ? 1.0
            : FMath::Clamp((WrappedCm - Line.Stations[Idx]) / FMath::Max(1.0, SegCm), 0.0, 1.0);
        return FMath::Lerp((*CenterHalfWidthsM)[Idx], (*CenterHalfWidthsM)[Next], Frac);
    }

    inline double SampleSignedCurvatureAhead(const TourDrive::FRoute& Line,
        const TArray<double>& SignedCurvature, int32 NearEdge, double AheadMeters)
    {
        const int32 N = SignedCurvature.Num();
        if (N < 3 || Line.Length <= 0.0) return 0.0;
        const int32 BaseEdge = FMath::Clamp(NearEdge, 0, N - 1);
        const double BaseCm = Line.Stations[BaseEdge];
        const double TargetCm = FMath::Fmod(FMath::Fmod(BaseCm + AheadMeters * 100.0, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, TargetCm) - 1, 0, N - 1);
        return SignedCurvature[Idx];
    }
}

double FTourAILateralSafety::ComputeCornerEdgeMarginM(
    double SpeedMps,
    double AbsCurvInvM,
    bool bRelativeOffsetMode)
{
    const FLateralSafetyConfig& C = LatSafetyCfg;
    using namespace TourDrive::LateralControlCalibration;
    const double K = FMath::Abs(AbsCurvInvM);
    const double HairpinBlend = SmoothStepRange(HairpinCurvatureThresholdInvM, HairpinCurvatureThresholdInvM + C.HairpinCurvSpanInvM, K);

    if (bRelativeOffsetMode)
    {
        const double BaseRel = (SpeedMps > C.RelativeSweeperSpeedMps && K > C.SweeperCurvStartInvM)
            ? HighSpeedSweeperRelativeEdgeMarginM
            : Cfg.RelativeRacecraftEdgeMarginM;
        return FMath::Max(BaseRel, FMath::Lerp(BaseRel, HairpinRacecraftEdgeMarginM, HairpinBlend));
    }

    const double CornerBlend = SmoothStepRange(C.CornerCurvStartInvM, C.CornerCurvFullInvM, K);
    const double SweeperBlend = SmoothStepRange(C.SweeperSpeedStartMps, C.SweeperSpeedFullMps, SpeedMps)
        * SmoothStepRange(C.SweeperCurvStartInvM, C.SweeperCurvFullInvM, K);
    const double BaseMargin = FMath::Lerp(StraightRacecraftEdgeMarginM, CornerRacecraftEdgeMarginM, CornerBlend);
    const double HairpinMargin = FMath::Lerp(BaseMargin, HairpinRacecraftEdgeMarginM, HairpinBlend);
    return FMath::Max(HairpinMargin, FMath::Lerp(BaseMargin, HighSpeedSweeperRelativeEdgeMarginM, SweeperBlend));
}

double FTourAILateralSafety::ComputeCornerSafeCorridorM(
    double TrackHalfWidthM,
    double CarHalfWidthM,
    double SpeedMps,
    double AbsCurvInvM,
    bool bRelativeOffsetMode)
{
    const double EdgeMarginM = ComputeCornerEdgeMarginM(SpeedMps, AbsCurvInvM, bRelativeOffsetMode);
    return FTourAISpatialField::ComputeLegalSafeHalfWidthM(TrackHalfWidthM, CarHalfWidthM, EdgeMarginM);
}

double FTourAILateralSafety::ComputeYawProjectedHalfWidthM(
    double HeadingYawRad,
    double CarHalfWidthM,
    double HalfTrackM,
    double TireTreadHalfM,
    double FrontAxleM,
    double RearAxleM)
{
    const double ClampedPsi = FMath::Clamp(FMath::Abs(HeadingYawRad), 0.0, LatSafetyCfg.MaxYawProjClampRad);
    const double SafeTrackTire = FMath::Max(0.5, HalfTrackM + TireTreadHalfM);
    const double MaxLeverM = FMath::Max(0.5, FMath::Max(FrontAxleM, RearAxleM));
    const double WEffYaw = SafeTrackTire * FMath::Cos(ClampedPsi) + MaxLeverM * FMath::Sin(ClampedPsi);
    return FMath::Max(CarHalfWidthM, WEffYaw);
}

double FTourAILateralSafety::ComputeLateralStopLookaheadM(
    double CenterLatM,
    double LatVelMps,
    double SpeedMps,
    double AvailLatAccelMps2)
{
    const double OutwardSign = (CenterLatM >= 0.0) ? +1.0 : -1.0;
    const double OutwardVelMps = FMath::Max(0.0, OutwardSign * LatVelMps);
    if (OutwardVelMps <= 1.e-4 || SpeedMps <= 1.0) return 0.0;
    const double SafeAy = FMath::Max(LatSafetyCfg.MinStopLookaheadLatAccelMps2, AvailLatAccelMps2);
    return FMath::Clamp((SpeedMps * OutwardVelMps) / SafeAy, 0.0, LatSafetyCfg.MaxStopWidthLookaheadM);
}

double FTourAILateralSafety::ComputeFourWheelYawBarrier(
    double CenterLatM,
    double LatVelMps,
    double HeadingYawRad,
    double LookaheadTrackHalfWidthM,
    double CarHalfWidthM,
    double HalfTrackM,
    double TireTreadHalfM,
    double FrontAxleM,
    double RearAxleM,
    double MarginM,
    double AvailLatAccelMps2)
{
    const double WEff = ComputeYawProjectedHalfWidthM(
        HeadingYawRad, CarHalfWidthM, HalfTrackM, TireTreadHalfM, FrontAxleM, RearAxleM);
    return FTourAISafetyCBF::ComputeTrackBoundaryBarrier(
        CenterLatM, LatVelMps, LookaheadTrackHalfWidthM, WEff, MarginM, AvailLatAccelMps2);
}

FHumanCornerSkillVariance FTourAILateralSafety::ComputeHumanCornerSkillVariance(
    int32 CarIndex,
    uint8 DifficultyTier,
    double StationM,
    double TrackLengthM,
    const FTacticalCircuitGraph* Topology,
    double LocalAbsCurvInvM,
    double PlannedLineLatM,
    double TrackHalfWidthM,
    double CarHalfWidthM,
    bool bSideBySide)
{
    FHumanCornerSkillVariance Out;
    // Strictly ZERO on High difficulty (guarantees +0.000 s Solo High zero regression).
    if (DifficultyTier >= 2)
    {
        return Out;
    }

    const FLateralSafetyConfig& C = LatSafetyCfg;
    const bool bLow = (DifficultyTier == 0);
    const double EarlyMinM = bLow ? C.LowEarlyBrakeMinM : C.MedEarlyBrakeMinM;
    const double EarlyMaxM = bLow ? C.LowEarlyBrakeMaxM : C.MedEarlyBrakeMaxM;
    const double ApexMinM  = bLow ? C.LowApexOffsetMinM : C.MedApexOffsetMinM;
    const double ApexMaxM  = bLow ? C.LowApexOffsetMaxM : C.MedApexOffsetMaxM;
    const double ExitMinSc = bLow ? C.LowExitThrottleMin : C.MedExitThrottleMin;
    const double ExitMaxSc = bLow ? C.LowExitThrottleMax : C.MedExitThrottleMax;
    const double WhiteLineSafeBoundM = FMath::Max(0.50, TrackHalfWidthM - CarHalfWidthM - C.HumanWhiteLinePadM);

    if (Topology && Topology->IsValid() && TrackLengthM > 1.0)
    {
        const double WrappedS = WrapStationPositiveM(StationM, TrackLengthM);

        for (const FTacticalCornerNode& Corner : Topology->Corners)
        {
            const double BrakeStartM = WrapStationPositiveM(Corner.BrakePointM - C.HumanBrakeLeadWinM, TrackLengthM);
            const double SpanBrakeToExitM = WrapStationForwardM(BrakeStartM, Corner.ExitStationM, TrackLengthM) + C.HumanExitTrailWinM;
            const double RelFromStartM = WrapStationForwardM(BrakeStartM, WrappedS, TrackLengthM);
            if (RelFromStartM > SpanBrakeToExitM) continue;

            const double UBrake = HashCarCornerUnit(CarIndex, Corner.CornerId, 1u);
            const double UApex  = HashCarCornerUnit(CarIndex, Corner.CornerId, 2u);
            const double USign  = HashCarCornerUnit(CarIndex, Corner.CornerId, 3u);
            const double UExit  = HashCarCornerUnit(CarIndex, Corner.CornerId, 4u);

            Out.ActiveCornerId = Corner.CornerId;
            Out.bInCornerWindow = true;

            const double DistStartToApexM = WrapStationForwardM(BrakeStartM, Corner.ApexStationM, TrackLengthM);
            if (RelFromStartM <= DistStartToApexM)
            {
                const double BrakeEnvW = SmoothStepRange(0.0, C.HumanBrakeLeadWinM, RelFromStartM)
                    * (1.0 - SmoothStepRange(FMath::Max(0.0, DistStartToApexM - 15.0), DistStartToApexM, RelFromStartM));
                Out.EarlyBrakeShiftM = FMath::Lerp(EarlyMinM, EarlyMaxM, UBrake) * BrakeEnvW;
            }

            const double DistStartToEntryM = WrapStationForwardM(BrakeStartM, Corner.EntryStationM, TrackLengthM);
            const double DistStartToExitM  = WrapStationForwardM(BrakeStartM, Corner.ExitStationM, TrackLengthM);
            const double CornerCurvGate = SmoothStepRange(PhysConst.CurvStraightInvM, 0.0050, LocalAbsCurvInvM);
            if (!bSideBySide && CornerCurvGate > 1.e-4 && RelFromStartM >= DistStartToEntryM && RelFromStartM <= DistStartToExitM)
            {
                const double BellW = ((RelFromStartM <= DistStartToApexM)
                    ? SmoothStepRange(DistStartToEntryM, DistStartToApexM, RelFromStartM)
                    : (1.0 - SmoothStepRange(DistStartToApexM, DistStartToExitM, RelFromStartM))) * CornerCurvGate;
                const double MissSign = (USign < C.HumanOutwardBiasProb) ? double(-Corner.TurnSign) : double(Corner.TurnSign);
                const double RawOffM = MissSign * FMath::Lerp(ApexMinM, ApexMaxM, UApex) * BellW;
                const double ClampedTargetLatM = FMath::Clamp(PlannedLineLatM + RawOffM, -WhiteLineSafeBoundM, WhiteLineSafeBoundM);
                Out.ApexOffsetM = ClampedTargetLatM - PlannedLineLatM;
            }

            if (RelFromStartM >= DistStartToApexM && RelFromStartM <= DistStartToExitM + C.HumanExitTrailWinM)
            {
                const double ExitEnvW = SmoothStepRange(DistStartToApexM, DistStartToApexM + C.HumanExitRampSpanM, RelFromStartM)
                    * (1.0 - SmoothStepRange(DistStartToExitM, DistStartToExitM + C.HumanExitTrailWinM, RelFromStartM));
                Out.ExitThrottleScale = FMath::Lerp(1.0, FMath::Lerp(ExitMinSc, ExitMaxSc, UExit), ExitEnvW);
            }
            return Out;
        }
        return Out;
    }

    if (LocalAbsCurvInvM >= 0.0040)
    {
        const int32 PseudoCornerId = int32(FMath::FloorToDouble(FMath::Max(0.0, StationM) / C.HumanPseudoCornerSpanM));
        const double CurvBellW = SmoothStepRange(0.0040, C.CornerCurvFullInvM, LocalAbsCurvInvM);
        const double UBrake = HashCarCornerUnit(CarIndex, PseudoCornerId, 1u);
        const double UApex  = HashCarCornerUnit(CarIndex, PseudoCornerId, 2u);
        const double USign  = HashCarCornerUnit(CarIndex, PseudoCornerId, 3u);
        const double UExit  = HashCarCornerUnit(CarIndex, PseudoCornerId, 4u);
        Out.ActiveCornerId = PseudoCornerId;
        Out.bInCornerWindow = true;
        Out.EarlyBrakeShiftM = FMath::Lerp(EarlyMinM, EarlyMaxM, UBrake) * CurvBellW;
        if (!bSideBySide)
        {
            const double RawOffM = ((USign < 0.5) ? -1.0 : +1.0) * FMath::Lerp(ApexMinM, ApexMaxM, UApex) * CurvBellW;
            const double ClampedTargetLatM = FMath::Clamp(PlannedLineLatM + RawOffM, -WhiteLineSafeBoundM, WhiteLineSafeBoundM);
            Out.ApexOffsetM = ClampedTargetLatM - PlannedLineLatM;
        }
        Out.ExitThrottleScale = FMath::Lerp(1.0, FMath::Lerp(ExitMinSc, ExitMaxSc, UExit), CurvBellW);
    }
    return Out;
}

double FTourAILateralSafety::ComputePurePursuitSagittaCompM(
    double LookaheadDistM,
    double SignedCurvInvM,
    double FfWeight,
    double InsideLateralM,
    bool bCommandingOffLineCorridor,
    double TrackHalfWidthM,
    double CarHalfWidthM)
{
    if (!bCommandingOffLineCorridor)
    {
        return 0.0;
    }
    const double AbsK = FMath::Abs(SignedCurvInvM);
    if (AbsK <= LatSafetyCfg.SagittaCurvOnsetInvM || LookaheadDistM <= 0.5)
    {
        return 0.0;
    }
    const double BendSign = (SignedCurvInvM > 0.0) ? +1.0 : -1.0;
    const double InsideDepthM = InsideLateralM * BendSign;
    if (InsideDepthM <= 0.0)
    {
        return 0.0;
    }
    const double CurvW = SmoothStepRange(LatSafetyCfg.SagittaCurvOnsetInvM, LatSafetyCfg.SagittaCurvFullInvM, AbsK);
    const double InsideW = SmoothStepRange(0.0, LatSafetyCfg.SagittaInsideLatFullM, InsideDepthM);
    const double PursuitShare = FMath::Clamp(1.0 - FfWeight, 0.0, 1.0);
    const double RawSagittaM = PursuitShare * 0.125 * LookaheadDistM * LookaheadDistM * AbsK * CurvW * InsideW;
    double CompM = RawSagittaM;
    // When track width is known, only compensate the exact chord intrusion that actually threatens
    // the inside white-line corridor (prevents pushing mid-track inside cars into outside 2-wide rivals!).
    if (TrackHalfWidthM > 1.0)
    {
        const double InsideSafeBoundM = FMath::Max(1.0, TrackHalfWidthM - CarHalfWidthM - LatSafetyCfg.SagittaEdgeMarginM);
        const double ChordIntrusionM = FMath::Max(0.0, InsideDepthM + RawSagittaM - InsideSafeBoundM);
        CompM = FMath::Min(RawSagittaM, ChordIntrusionM);
    }
    return FMath::Clamp(CompM, 0.0, LatSafetyCfg.SagittaMaxCompM);
}

FLateralControlOutput FTourAILateralSafety::ComputeLateralControl(
    const FLateralControlInput& In,
    FLateralControlState& State)
{
    using namespace TourDrive::LateralControlCalibration;
    using namespace LateralSafetyDetail;

    FLateralControlOutput Out;
    if (!In.Line || !In.SharedPlan || !In.Car || !In.Profile || !In.ActiveRacecraft || !In.SignedCurvature)
    {
        return Out;
    }

    const TourDrive::FRoute& Line = *In.Line;
    const TourBrakePlanner::FRouteBrakePlan& SharedPlan = *In.SharedPlan;
    const TourDrive::FVehicleEnvelope& Car = *In.Car;
    const TourDrive::FAIDifficultyProfile& Profile = *In.Profile;
    const TourDrive::FRacecraftInput& ActiveRacecraft = *In.ActiveRacecraft;
    const TArray<double>& SignedCurvature = *In.SignedCurvature;
    const double SafeDt = In.SafeDt;
    const double V = In.SpeedMps;
    const double MaxOffsetStep = In.LateralOffsetBlendRateMps * SafeDt;
    const int32 N = SharedPlan.Samples.Num();
    const bool bHasPlanSamples = (N >= 3 && N == SignedCurvature.Num());

    // 1. Unified 35 m Track-Centerline Lateral State & Persistent C^2 Quintic Execution
    const bool bCommandingOffLineCorridor = ActiveRacecraft.bActive && ActiveRacecraft.bUseTrackCenterlineLat && bHasPlanSamples;
    const bool bWithinUnifiedEnterRange = ActiveRacecraft.bActive
        && (ActiveRacecraft.NearestRivalGapM <= Cfg.UnifiedCenterlineEnterRangeM) && bHasPlanSamples;
    const bool bWithinUnifiedExitRange = ActiveRacecraft.bActive
        && (ActiveRacecraft.NearestRivalGapM <= Cfg.UnifiedCenterlineExitRangeM) && bHasPlanSamples;
    Out.bCommandingOffLineCorridor = bCommandingOffLineCorridor;

    State.UnifiedCenterlineHoldTimerS = FMath::Max(0.0, State.UnifiedCenterlineHoldTimerS - SafeDt);
    if (bCommandingOffLineCorridor || bWithinUnifiedEnterRange)
    {
        State.UnifiedCenterlineHoldTimerS = Cfg.UnifiedCenterlineSettleHoldS;
    }
    const bool bKeepUnifiedFrameAlive = bCommandingOffLineCorridor
        || bWithinUnifiedExitRange
        || (ActiveRacecraft.bActive && State.UnifiedCenterlineHoldTimerS > 0.0);

    bool bCenterlineActive = false;
    bool bUnifiedAlignedOnC0 = false;
    bool bUnifiedReturningToC0 = false;
    bool bUseQuinticExec = false;
    double ActiveQuinticEvalDsM = 0.0;
    double ReturnTrackCurvFfInvM = 0.0;
    double ReturnTrackSlopeFf = 0.0;
    double DesiredCenterLatM = 0.0;

    const bool bEnterUnifiedNow = !State.bTrackingCenterlineLat && (bCommandingOffLineCorridor || bWithinUnifiedEnterRange);
    const double HerePlanOffInterpM = (bHasPlanSamples && (bEnterUnifiedNow || State.bTrackingCenterlineLat))
        ? SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along)
        : (bHasPlanSamples ? SharedPlan.Samples[In.Here.Edge].LateralOffsetM : 0.0);

    const double HereHalfWM = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(In.Here.Edge))
        ? (*In.CenterHalfWidthsM)[In.Here.Edge] : (Line.HalfWidth * 0.01);
    const double HereAheadK = FMath::Max(
        FMath::Abs(SampleSignedCurvatureAhead(Line, SignedCurvature, In.Here.Edge, 0.0)),
        FMath::Abs(SampleSignedCurvatureAhead(Line, SignedCurvature, In.Here.Edge, 30.0)));
    // Unified single-source-of-truth corridor bound!
    const double HereSafeCenterBound = ComputeCornerSafeCorridorM(HereHalfWM, Car.HalfWidth, V, HereAheadK, false);

    const double StepDsExecM = FMath::Max(0.10, FMath::Max(PhysConst.MinSafeSpeedMps, V) * SafeDt);
    const double PlanRateDiffStepM = Cfg.CenterlinePlanFiniteDiffStepM;
    const double HerePlanSlopeMPerM = (bHasPlanSamples && (bEnterUnifiedNow || State.bTrackingCenterlineLat))
        ? ((SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along + PlanRateDiffStepM * 100.0)
            - SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along - PlanRateDiffStepM * 100.0)) / (2.0 * PlanRateDiffStepM))
        : 0.0;
    const double HerePlanOffRateMps = HerePlanSlopeMPerM * V;

    if (bEnterUnifiedNow)
    {
        const double ActualOffNowM = ((In.Position - In.Here.Point) | RightNormal2D(In.Here.Tangent)) * 0.01;
        const double ActualCenterLatNow = HerePlanOffInterpM + ActualOffNowM;
        if (bCommandingOffLineCorridor)
        {
            State.CurrentTrackLateralM = FMath::Clamp(ActualCenterLatNow, -HereSafeCenterBound, HereSafeCenterBound);
            State.ReturnDevM = 0.0;
            State.ReturnDevRateMps = 0.0;
            State.bReturnDevInitialized = false;
        }
        else
        {
            const double SeedBound = FMath::Max(HereSafeCenterBound, FMath::Abs(HerePlanOffInterpM));
            if (FMath::Abs(ActualOffNowM) <= Cfg.UnifiedCenterlineReleaseErrM)
            {
                State.CurrentTrackLateralM = HerePlanOffInterpM;
                State.ReturnDevM = 0.0;
            }
            else
            {
                State.CurrentTrackLateralM = FMath::Clamp(ActualCenterLatNow, -SeedBound, SeedBound);
                State.ReturnDevM = State.CurrentTrackLateralM - HerePlanOffInterpM;
            }
            State.ReturnDevRateMps = 0.0;
            State.bReturnDevInitialized = true;
        }
        State.bTrackingCenterlineLat = true;
        State.PrevHerePlanOffM = HerePlanOffInterpM;
        State.bHasPrevHerePlanOff = true;
        State.LastActiveQuinticSlope = 0.0;
        State.LastActiveQuinticCurvInvM = 0.0;
        State.bHasActiveExecQuintic = false;
        State.bActiveExecQuinticIsReturn = false;
    }

    if (bCommandingOffLineCorridor)
    {
        bCenterlineActive = true;
        State.bReturnDevInitialized = false;
        DesiredCenterLatM = FMath::Clamp(ActiveRacecraft.TargetTrackLateralM, -HereSafeCenterBound, HereSafeCenterBound);
        if (ActiveRacecraft.bHasQuinticPoly && ActiveRacecraft.QuinticPoly.LengthM >= LatSafetyCfg.ExecQuinticMinValidLenM)
        {
            bUseQuinticExec = true;
            const bool bUrgentSideBySide = (In.LateralOffsetBlendRateMps >= 3.8);
            const double DeltaLatExec = FMath::Abs(DesiredCenterLatM - State.CurrentTrackLateralM);
            const bool bNeedSolve = !State.bHasActiveExecQuintic || State.bActiveExecQuinticIsReturn
                || (FMath::Abs(DesiredCenterLatM - State.ActiveExecQuinticTargetLatM) > (bUrgentSideBySide ? Cfg.QuinticResolveTargetTolM : LatSafetyCfg.ExecQuinticResolveTargetTolM))
                || (State.ActiveExecQuinticProgressM >= State.ActiveExecQuinticPoly.LengthM && DeltaLatExec > 0.06);
            if (bNeedSolve)
            {
                const double SafeSpdExec = FMath::Max(PhysConst.MinSafeSpeedMps, V);
                const double RateMatchedLenM = Cfg.QuinticPeakSlopeFactor * DeltaLatExec * SafeSpdExec
                    / FMath::Max(0.5, In.LateralOffsetBlendRateMps);
                const double MinExecPolyLenM = bUrgentSideBySide ? LatSafetyCfg.ExecQuinticUrgentMinLenM : 18.0;
                const double ExecPolyLenM = FMath::Clamp(
                    FMath::Max(RateMatchedLenM, FMath::Min(ActiveRacecraft.QuinticPoly.LengthM, MinExecPolyLenM)),
                    LatSafetyCfg.ExecQuinticUrgentMinLenM, LatSafetyCfg.ExecQuinticMaxLenM);
                const double InitSlope = FMath::Clamp(State.LastActiveQuinticSlope, -Cfg.QuinticMaxInitSlope, Cfg.QuinticMaxInitSlope);
                const double InitCurv = FMath::Clamp(State.LastActiveQuinticCurvInvM * LatSafetyCfg.ExecQuinticResolveCurvDamp,
                    -Cfg.QuinticMaxInitCurvInvM, Cfg.QuinticMaxInitCurvInvM);
                State.ActiveExecQuinticPoly = FQuinticLateralPoly::Solve(
                    State.CurrentTrackLateralM, InitSlope, InitCurv, DesiredCenterLatM, 0.0, ExecPolyLenM);
                State.ActiveExecQuinticProgressM = 0.0;
                State.ActiveExecQuinticTargetLatM = DesiredCenterLatM;
                State.bHasActiveExecQuintic = true;
                State.bActiveExecQuinticIsReturn = false;
            }
            State.ActiveExecQuinticProgressM = FMath::Min(
                State.ActiveExecQuinticPoly.LengthM, State.ActiveExecQuinticProgressM + StepDsExecM);
            ActiveQuinticEvalDsM = State.ActiveExecQuinticProgressM;
            const double QNextLatM = State.ActiveExecQuinticPoly.EvalPos(ActiveQuinticEvalDsM);
            const double QStepM = FMath::Clamp(QNextLatM - State.CurrentTrackLateralM, -MaxOffsetStep, MaxOffsetStep);
            const double MinConvergeFrac = bUrgentSideBySide ? 0.98 : 0.45;
            const double MinConvergeStepM = (DeltaLatExec > LatSafetyCfg.OffsetZeroTolM && State.ActiveExecQuinticProgressM < State.ActiveExecQuinticPoly.LengthM * PhysConst.Quarter)
                ? FMath::Sign(DesiredCenterLatM - State.CurrentTrackLateralM) * FMath::Min(DeltaLatExec, MaxOffsetStep * MinConvergeFrac)
                : 0.0;
            const double ChosenStepM = (FMath::Abs(QStepM) >= FMath::Abs(MinConvergeStepM)) ? QStepM : MinConvergeStepM;
            State.CurrentTrackLateralM = FMath::Clamp(State.CurrentTrackLateralM + ChosenStepM, -HereSafeCenterBound, HereSafeCenterBound);
            State.LastActiveQuinticSlope = FMath::Clamp(
                State.ActiveExecQuinticPoly.EvalSlope(ActiveQuinticEvalDsM),
                -Cfg.QuinticMaxSlopeFeedforward, Cfg.QuinticMaxSlopeFeedforward);
            State.LastActiveQuinticCurvInvM = FMath::Clamp(
                State.ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM),
                -Cfg.QuinticMaxCurvFeedforwardInvM, Cfg.QuinticMaxCurvFeedforwardInvM);
        }
        else
        {
            State.CurrentTrackLateralM += FMath::Clamp(DesiredCenterLatM - State.CurrentTrackLateralM, -MaxOffsetStep, MaxOffsetStep);
            State.LastActiveQuinticSlope = 0.0;
            State.LastActiveQuinticCurvInvM = 0.0;
            State.bHasActiveExecQuintic = false;
        }
        State.CurrentLateralOffsetM = State.CurrentTrackLateralM - HerePlanOffInterpM;
        State.PrevHerePlanOffM = HerePlanOffInterpM;
        State.bHasPrevHerePlanOff = true;
    }
    else if (State.bTrackingCenterlineLat && bHasPlanSamples)
    {
        const double SafeReturnBound = FMath::Max(1.0, HereHalfWM - Car.HalfWidth - FreeAirSteerGuardInwardMarginM);
        const double ActualOffFromLineM = ((In.Position - In.Here.Point) | RightNormal2D(In.Here.Tangent)) * 0.01;
        if (FMath::Abs(In.TargetLateralOffsetM) < LatSafetyCfg.OffsetZeroTolM)
        {
            State.bHasActiveExecQuintic = false;
            State.bActiveExecQuinticIsReturn = false;
            const double SafeVRet = FMath::Max(6.0, V);
            if (!State.bReturnDevInitialized)
            {
                State.ReturnDevM = State.CurrentTrackLateralM - HerePlanOffInterpM;
                const double ExitingCenterVelMps = FMath::Clamp(
                    State.LastActiveQuinticSlope * SafeVRet,
                    -In.LateralOffsetBlendRateMps, In.LateralOffsetBlendRateMps);
                State.ReturnDevRateMps = FMath::Clamp(
                    ExitingCenterVelMps - HerePlanOffRateMps,
                    -In.LateralOffsetBlendRateMps, In.LateralOffsetBlendRateMps);
                State.bReturnDevInitialized = true;
            }
            const double ReleaseThreshM = bKeepUnifiedFrameAlive ? Cfg.UnifiedCenterlineReleaseErrM : CenterlineReturnBridgeThreshM;
            const bool bCrossedOntoPlan = (FMath::Abs(State.ReturnDevM) > 1.e-6)
                && (State.ReturnDevM * ActualOffFromLineM <= 0.0)
                && (FMath::Abs(ActualOffFromLineM) <= 0.65);

            if (FMath::Abs(State.ReturnDevM) <= ReleaseThreshM || bCrossedOntoPlan)
            {
                State.ReturnDevM = 0.0;
                State.ReturnDevRateMps = 0.0;
                State.CurrentTrackLateralM = HerePlanOffInterpM;
                State.CurrentLateralOffsetM = 0.0;
                State.LastActiveQuinticSlope = 0.0;
                State.LastActiveQuinticCurvInvM = 0.0;
                if (bKeepUnifiedFrameAlive)
                {
                    bCenterlineActive = true;
                    bUnifiedAlignedOnC0 = true;
                }
                else
                {
                    State.bTrackingCenterlineLat = false;
                    State.bReturnDevInitialized = false;
                }
            }
            else
            {
                if (State.bHasPrevHerePlanOff)
                {
                    const double DeltaPlanOffM = HerePlanOffInterpM - State.PrevHerePlanOffM;
                    if (State.ReturnDevM * DeltaPlanOffM > 0.0)
                    {
                        const double AbsorbedDevM = State.ReturnDevM - DeltaPlanOffM;
                        State.ReturnDevM = (AbsorbedDevM * State.ReturnDevM <= 0.0) ? 0.0 : AbsorbedDevM;
                    }
                }
                if (FMath::Abs(ActualOffFromLineM) < FMath::Abs(State.ReturnDevM)
                    && (ActualOffFromLineM * State.ReturnDevM > 0.0))
                {
                    State.ReturnDevM = ActualOffFromLineM;
                }
                const double Omega = Cfg.CenterlineReturnOmegaPerS;
                const double AccDev = FMath::Clamp(
                    -(Omega * Omega) * State.ReturnDevM - 2.0 * Omega * State.ReturnDevRateMps,
                    -Cfg.CenterlineReturnMaxAccelMps2, Cfg.CenterlineReturnMaxAccelMps2);
                State.ReturnDevRateMps = FMath::Clamp(
                    State.ReturnDevRateMps + AccDev * SafeDt,
                    -In.LateralOffsetBlendRateMps, In.LateralOffsetBlendRateMps);
                const double PrevDevM = State.ReturnDevM;
                const double DampedStepM = FMath::Clamp(State.ReturnDevRateMps * SafeDt, -MaxOffsetStep, MaxOffsetStep);
                const double MinContractStepM = -FMath::Sign(PrevDevM) * FMath::Min(FMath::Abs(PrevDevM), MaxOffsetStep * 0.65);
                const double ChosenDevStepM = (DampedStepM * PrevDevM < 0.0 && FMath::Abs(DampedStepM) >= FMath::Abs(MinContractStepM))
                    ? DampedStepM : MinContractStepM;
                double NextDevM = PrevDevM + ChosenDevStepM;
                const double CmdBoundM = FMath::Max(HereSafeCenterBound, FMath::Abs(HerePlanOffInterpM));
                const double CmdCenterLatM = FMath::Clamp(HerePlanOffInterpM + NextDevM, -CmdBoundM, CmdBoundM);
                NextDevM = CmdCenterLatM - HerePlanOffInterpM;
                DesiredCenterLatM = HerePlanOffInterpM;

                if ((PrevDevM * NextDevM <= 0.0) || (FMath::Abs(NextDevM) <= ReleaseThreshM))
                {
                    State.ReturnDevM = 0.0;
                    State.ReturnDevRateMps = 0.0;
                    State.CurrentTrackLateralM = HerePlanOffInterpM;
                    State.CurrentLateralOffsetM = 0.0;
                    State.LastActiveQuinticSlope = 0.0;
                    State.LastActiveQuinticCurvInvM = 0.0;
                    if (bKeepUnifiedFrameAlive)
                    {
                        bCenterlineActive = true;
                        bUnifiedAlignedOnC0 = true;
                    }
                    else
                    {
                        State.bTrackingCenterlineLat = false;
                        State.bReturnDevInitialized = false;
                    }
                }
                else
                {
                    State.ReturnDevM = NextDevM;
                    State.CurrentTrackLateralM = CmdCenterLatM;
                    State.CurrentLateralOffsetM = State.ReturnDevM;
                    ReturnTrackSlopeFf = FMath::Clamp(State.ReturnDevRateMps / SafeVRet,
                        -Cfg.QuinticMaxSlopeFeedforward, Cfg.QuinticMaxSlopeFeedforward);
                    ReturnTrackCurvFfInvM = FMath::Clamp(AccDev / (SafeVRet * SafeVRet),
                        -Cfg.QuinticMaxCurvFeedforwardInvM, Cfg.QuinticMaxCurvFeedforwardInvM);
                    State.LastActiveQuinticSlope = FMath::Clamp(
                        (HerePlanOffRateMps + State.ReturnDevRateMps) / SafeVRet,
                        -Cfg.QuinticMaxSlopeFeedforward, Cfg.QuinticMaxSlopeFeedforward);
                    State.LastActiveQuinticCurvInvM = ReturnTrackCurvFfInvM;
                    bCenterlineActive = true;
                    bUnifiedReturningToC0 = true;
                }
            }
            State.PrevHerePlanOffM = HerePlanOffInterpM;
            State.bHasPrevHerePlanOff = true;
        }
        else
        {
            const double ClampedNow = FMath::Clamp(State.CurrentTrackLateralM, -SafeReturnBound, SafeReturnBound);
            State.CurrentLateralOffsetM = ClampedNow - HerePlanOffInterpM;
            State.CurrentLateralOffsetM += FMath::Clamp(In.TargetLateralOffsetM - State.CurrentLateralOffsetM, -MaxOffsetStep, MaxOffsetStep);
            State.CurrentTrackLateralM = FMath::Clamp(HerePlanOffInterpM + State.CurrentLateralOffsetM, -SafeReturnBound, SafeReturnBound);
            State.LastActiveQuinticSlope = 0.0;
            State.LastActiveQuinticCurvInvM = 0.0;
            State.bHasActiveExecQuintic = false;
            State.bActiveExecQuinticIsReturn = false;
            State.ReturnDevM = 0.0;
            State.ReturnDevRateMps = 0.0;
            State.bReturnDevInitialized = false;
            State.PrevHerePlanOffM = HerePlanOffInterpM;
            State.bHasPrevHerePlanOff = true;
            if (!bKeepUnifiedFrameAlive)
            {
                State.bTrackingCenterlineLat = false;
            }
        }
    }
    else
    {
        State.bHasActiveExecQuintic = false;
        State.bActiveExecQuinticIsReturn = false;
        State.ReturnDevM = 0.0;
        State.ReturnDevRateMps = 0.0;
        State.bReturnDevInitialized = false;
        if (!In.bHasDriven && ActiveRacecraft.bActive)
        {
            const double ActualOffFromLineM = ((In.Position - In.Here.Point) | RightNormal2D(In.Here.Tangent)) * 0.01;
            State.CurrentLateralOffsetM = FMath::Clamp(ActualOffFromLineM, -10.5, 10.5);
        }
        if (FMath::Abs(In.TargetLateralOffsetM) < LatSafetyCfg.OffsetZeroTolM && FMath::Abs(State.CurrentLateralOffsetM) > PhysConst.Quarter)
        {
            const double ActualOffFromLineM = ((In.Position - In.Here.Point) | RightNormal2D(In.Here.Tangent)) * 0.01;
            if (State.CurrentLateralOffsetM * ActualOffFromLineM <= 0.0)
                State.CurrentLateralOffsetM = 0.0;
            else if (FMath::Abs(ActualOffFromLineM) < FMath::Abs(State.CurrentLateralOffsetM))
                State.CurrentLateralOffsetM = ActualOffFromLineM;
        }
        State.CurrentLateralOffsetM += FMath::Clamp(In.TargetLateralOffsetM - State.CurrentLateralOffsetM, -MaxOffsetStep, MaxOffsetStep);
        State.LastActiveQuinticSlope = 0.0;
        State.LastActiveQuinticCurvInvM = 0.0;
    }

    const double StationM = In.Here.Along * 0.01;
    State.TotalDistanceM += V * SafeDt;
    // P1-05: Replaced legacy 470 m sine-wave weaving with deterministic per-car + per-corner-ID
    // human skill variance (strictly 0.0 m on straights and strictly 0.0 m on High difficulty!).
    const double HereAbsCurvInvM = bHasPlanSamples ? FMath::Abs(SignedCurvature[In.Here.Edge]) : 0.0;
    const FHumanCornerSkillVariance HumanVar = ComputeHumanCornerSkillVariance(
        In.CarIndex,
        uint8(Profile.Tier),
        StationM,
        Line.Length * 0.01,
        In.CircuitTopology,
        HereAbsCurvInvM,
        HerePlanOffInterpM,
        HereHalfWM,
        Car.HalfWidth,
        ActiveRacecraft.bSideBySide);
    const double CornerApexVarianceM = (!bCommandingOffLineCorridor && !ActiveRacecraft.bSideBySide)
        ? HumanVar.ApexOffsetM : 0.0;

    const double LaunchCalm = (State.TotalDistanceM < LaunchCalmEndDistanceM && V < 48.0)
        ? FMath::SmoothStep(LaunchCalmStartDistanceM, LaunchCalmEndDistanceM, State.TotalDistanceM)
        : 1.0;

    const double LookM = FMath::Clamp(
        V * Profile.LookaheadTimeS * (0.90 + 0.30 * (1.0 - In.Confidence)),
        FMath::Lerp(LaunchMinLookaheadM, Profile.MinLookaheadM, LaunchCalm),
        Profile.MaxLookaheadM);
    const double LookAlongCm = In.Here.Along + LookM * 100.0;
    const FVector2D LookPoint = Line.At(LookAlongCm);
    const FVector2D LookTangent = (Line.At(LookAlongCm + 200.0) - Line.At(LookAlongCm - 200.0)).GetSafeNormal();

    const double MistakeWideM = (!bCommandingOffLineCorridor && FMath::Abs(ActiveRacecraft.MistakeApexWideOffsetM) > 1.e-4)
        ? FMath::Clamp(ActiveRacecraft.MistakeApexWideOffsetM, -PressureMistakeMaxWideOffsetM, PressureMistakeMaxWideOffsetM)
        : 0.0;
    double AppliedOffsetM = State.CurrentLateralOffsetM + CornerApexVarianceM + MistakeWideM;

    if (!bUnifiedAlignedOnC0 && (bCenterlineActive || FMath::Abs(State.CurrentLateralOffsetM + MistakeWideM) > LatSafetyCfg.OffsetZeroTolM) && bHasPlanSamples)
    {
        const int32 LookIdx = FMath::Clamp(Line.SampleIndex(LookAlongCm), 0, N - 1);
        const double PlanOff = bCenterlineActive
            ? SamplePlanOffInterpM(Line, SharedPlan, LookAlongCm)
            : SharedPlan.Samples[LookIdx].LateralOffsetM;
        const double HalfW = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(LookIdx))
            ? (*In.CenterHalfWidthsM)[LookIdx] : (Line.HalfWidth * 0.01);
        const double LookK = FMath::Abs(SampleSignedCurvatureAhead(Line, SignedCurvature, LookIdx, LatSafetyCfg.LookaheadCurvExtraAheadM));

        if (bCenterlineActive)
        {
            const double LookSafeBound = ComputeCornerSafeCorridorM(HalfW, Car.HalfWidth, V, LookK, false);
            if (bUnifiedReturningToC0)
            {
                const double Omega = Cfg.CenterlineReturnOmegaPerS;
                const double TLookS = FMath::Clamp(LookM / FMath::Max(6.0, V), LatSafetyCfg.CenterlineReturnLookMinS, Cfg.CenterlineReturnLookMaxS);
                const double ExpW = FMath::Exp(-Omega * TLookS);
                double ELookM = (State.ReturnDevM + (State.ReturnDevRateMps + Omega * State.ReturnDevM) * TLookS) * ExpW;
                if (ELookM * State.ReturnDevM <= 0.0) ELookM = 0.0;
                else if (FMath::Abs(ELookM) > FMath::Abs(State.ReturnDevM)) ELookM = State.ReturnDevM;
                const double PlanSwingToLookM = PlanOff - HerePlanOffInterpM;
                double TargetLookCenterLatM = PlanOff + ELookM;
                if (!bKeepUnifiedFrameAlive && (State.ReturnDevM * PlanSwingToLookM > 0.0))
                {
                    TargetLookCenterLatM = State.CurrentTrackLateralM;
                }
                else if (State.ReturnDevM * PlanSwingToLookM > 0.0)
                {
                    const double RemainingGapAtLookM = State.ReturnDevM - PlanSwingToLookM;
                    if (RemainingGapAtLookM * State.ReturnDevM <= 0.0)
                        TargetLookCenterLatM = PlanOff;
                    else
                        TargetLookCenterLatM = PlanOff + FMath::Sign(State.ReturnDevM) * FMath::Min(FMath::Abs(ELookM), FMath::Abs(RemainingGapAtLookM));
                }
                const double LookClampBound = FMath::Max(LookSafeBound, FMath::Abs(PlanOff));
                AppliedOffsetM = FMath::Clamp(TargetLookCenterLatM + CornerApexVarianceM, -LookClampBound, LookClampBound) - PlanOff;
            }
            else if (bCommandingOffLineCorridor && bUseQuinticExec)
            {
                const double PreviewDsM = FMath::Min(LookM * Cfg.QuinticAimPreviewFrac, Cfg.QuinticAimPreviewCapM);
                const double AimCenterLatM = State.ActiveExecQuinticPoly.EvalPos(ActiveQuinticEvalDsM + PreviewDsM);
                AppliedOffsetM = FMath::Clamp(AimCenterLatM, -LookSafeBound, LookSafeBound) - PlanOff;
            }
            else
            {
                AppliedOffsetM = FMath::Clamp(State.CurrentTrackLateralM + CornerApexVarianceM, -LookSafeBound, LookSafeBound) - PlanOff;
            }
        }
        else
        {
            const double RelEdgeMarginM = ComputeCornerEdgeMarginM(V, LookK, true);
            AppliedOffsetM = FTourAITrajectorySolver::ClampRacecraftOffsetToLegalAsphalt(
                PlanOff, AppliedOffsetM, HalfW, Car.HalfWidth, RelEdgeMarginM);
            const double HerePlanOff = SharedPlan.Samples[In.Here.Edge].LateralOffsetM;
            const double BaseEdgeCap = FMath::Max(1.0, HereHalfWM - Car.HalfWidth - RelEdgeMarginM);
            const double HereEdgeCap = FMath::Max(BaseEdgeCap, FMath::Abs(HerePlanOff));
            AppliedOffsetM = FMath::Clamp(HerePlanOff + AppliedOffsetM, -HereEdgeCap, HereEdgeCap) - HerePlanOff;
        }
    }

    // 2. AI 4.3 Unified 4-Wheel Yaw Projection White-Line CBF with Stop-Distance Width Lookahead
    //    W_eff(psi) = (HalfTrackM + TireTreadHalfM) * cos(psi) + max(L_f, L_r) * |sin(psi)|
    //    h_track(s, n, n_dot, psi) = W_half(s + delta_s_stop) - W_eff(psi) - m_fia - |n| - v_out^2/(2*a_y)
    // WP3: Proactive C^1 soft target-level wet-edge inward clamping (strictly inactive when !In.bWetActive)
    // decouples smooth wet-edge avoidance from reactive white-line CBF so dry-baked SharedPlan lines
    // near painted kerbs never trigger sudden +/-0.55 steering whip oscillations.
    const double RawHeadingErrRad = FMath::Atan2(FVector2D::CrossProduct(In.Forward, In.Here.Tangent),
        FMath::Max(1.e-4, In.Forward | In.Here.Tangent));
    const double KNow = SampleSignedCurvatureAhead(Line, SignedCurvature, In.Here.Edge, 0.0);
    Out.KNow = KNow;

    const bool bModeSmoothingActive = ActiveRacecraft.bActive || In.bWetActive || bCenterlineActive;
    const double ModeTransitionHz = 1.0 / FMath::Max(0.02, LatSafetyCfg.ModeTransitionTauS);

    double NominalAppliedOffsetM = AppliedOffsetM;
    double WetHereTargetOffsetM = AppliedOffsetM;
    bool bHasWetHereTargetOffset = false;
    double GuardFfFade = 0.0;
    double CbfThrottleScale = 1.0;
    double CbfBrakeFloor = 0.0;
    if (bHasPlanSamples)
    {
        const int32 LookIdx = FMath::Clamp(Line.SampleIndex(LookAlongCm), 0, N - 1);
        const double HerePlanOffM = HerePlanOffInterpM;
        const double LookPlanOffM = SamplePlanOffInterpM(Line, SharedPlan, LookAlongCm);
        const double LookCenterHalfW = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(LookIdx))
            ? (*In.CenterHalfWidthsM)[LookIdx] : (Line.HalfWidth * 0.01);
        const double CurCenterLatM = HerePlanOffM + (((In.Position - In.Here.Point) | RightNormal2D(In.Here.Tangent)) * 0.01);
        const double CenterLatVelMps = In.Velocity | RightNormal2D(In.Here.Tangent);

        double EffPlanLatForClearanceM = HerePlanOffM;
        if (In.bWetActive && In.LocalEdgeWetness > LatSafetyCfg.OffsetZeroTolM)
        {
            const double EdgeWet01 = FMath::Clamp(In.LocalEdgeWetness, 0.0, 1.0);
            const double WetTargetInsetM = FMath::Lerp(
                LatSafetyCfg.WetPlanSoftClampDryInsetM, LatSafetyCfg.WetPlanSoftClampFullWetInsetM, EdgeWet01);
            const double WetLookCapM = FMath::Max(1.0, LookCenterHalfW - Car.HalfWidth - WetTargetInsetM);
            const double RawLookCenterLatM = LookPlanOffM + AppliedOffsetM;
            const double SoftLookCenterLatM = SoftClampSymmetricM(
                RawLookCenterLatM, WetLookCapM, LatSafetyCfg.WetPlanSoftClampBandM);
            AppliedOffsetM = SoftLookCenterLatM - LookPlanOffM;
            NominalAppliedOffsetM = AppliedOffsetM;

            const double WetHereCapM = FMath::Max(1.0, HereHalfWM - Car.HalfWidth - WetTargetInsetM);
            EffPlanLatForClearanceM = SoftClampSymmetricM(HerePlanOffM, WetHereCapM, LatSafetyCfg.WetPlanSoftClampBandM);
            const double RawHereTargetCenterLatM = bCenterlineActive
                ? State.CurrentTrackLateralM
                : (HerePlanOffM + State.CurrentLateralOffsetM + CornerApexVarianceM + MistakeWideM);
            const double SoftHereTargetCenterLatM = SoftClampSymmetricM(
                RawHereTargetCenterLatM, WetHereCapM, LatSafetyCfg.WetPlanSoftClampBandM);
            WetHereTargetOffsetM = SoftHereTargetCenterLatM - HerePlanOffM;
            bHasWetHereTargetOffset = true;
        }

        const double CombinedWetLatScale = In.bWetActive
            ? FMath::Clamp(In.LocalWetMuRatio * In.LocalHydroScale, 0.18, 1.15) : 1.0;
        const double PeakAyMps2 = FMath::Max(
            In.bWetActive ? 3.5 : LatSafetyCfg.CbfMinPeakLatAccelMps2,
            Car.Grip * 9.81 * CombinedWetLatScale);
        const double RLatEst = FMath::Clamp(FMath::Abs(In.FilteredLatAccelMps2) / PeakAyMps2, 0.0, 1.0);
        const double AvailLatRecMps2 = FMath::Max(
            In.bWetActive ? 2.8 : LatSafetyCfg.CbfMinRecoveryLatAccelMps2,
            PeakAyMps2 * FMath::Lerp(0.85, 0.55, RLatEst));

        // Exact 4-wheel yaw-projected half-width & stop-distance track half-width lookahead W_half(s + ds_stop).
        const double HalfTrackM = In.Capability.bValid ? In.Capability.HalfTrackM : Car.HalfTrackM;
        const double TreadHalfM = In.Capability.bValid ? In.Capability.TireTreadHalfM : 0.16;
        const double FrontAxleM = In.Capability.bValid ? In.Capability.FrontAxleM : (Car.WheelbaseM * (1.0 - Car.StaticFrontShare));
        const double RearAxleM  = In.Capability.bValid ? In.Capability.RearAxleM  : (Car.WheelbaseM * Car.StaticFrontShare);
        // True track-relative heading yaw angle psi relative to track centerline/white line
        // (subtracting racing-line diagonal slope so parallel cars have psi == 0).
        const double PlanSlopeHere = (bHasPlanSamples && Line.Length > 1.0)
            ? ((SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along + PlanRateDiffStepM * 100.0)
                - SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along - PlanRateDiffStepM * 100.0)) / (2.0 * PlanRateDiffStepM))
            : 0.0;
        const double PsiTrackRad = RawHeadingErrRad - FMath::Atan(PlanSlopeHere);
        const double YawHalfWidthM = ComputeYawProjectedHalfWidthM(
            PsiTrackRad, Car.HalfWidth, HalfTrackM, TreadHalfM, FrontAxleM, RearAxleM);
        const double StopLookDsM = ComputeLateralStopLookaheadM(CurCenterLatM, CenterLatVelMps, V, AvailLatRecMps2);
        const double StopHalfWM = (StopLookDsM > 0.5)
            ? FMath::Min(HereHalfWM, SampleHalfWidthInterpM(Line, In.CenterHalfWidthsM, In.Here.Along + StopLookDsM * 100.0))
            : HereHalfWM;
        Out.YawProjectedHalfWidthM = YawHalfWidthM;
        Out.StopLookaheadHalfWidthM = StopHalfWM;

        const bool bOnPlanSide = (CurCenterLatM * HerePlanOffM > 0.0);
        const double PlanEdgeClearanceM = FMath::Max(
            FreeAirSteerGuardInwardMarginM,
            (HereHalfWM - Car.HalfWidth) - FMath::Abs(EffPlanLatForClearanceM));
        const bool bRacecraftGuard = bCommandingOffLineCorridor
            && (!bOnPlanSide || (FMath::Abs(CurCenterLatM) > FMath::Abs(EffPlanLatForClearanceM) + 0.15));
        // WP3: Passive white-line CBF adds only a gentle wet margin (+0..0.14 m) and restores
        // PlanEdgeClearanceM compatibility cap so passive CBF triggers ONLY on actual outward drift!
        const double PassiveWetCbfExtraM = (In.bWetActive && In.LocalEdgeWetness > LatSafetyCfg.OffsetZeroTolM)
            ? FMath::Lerp(0.0, LatSafetyCfg.PassiveWetCbfMaxExtraMarginM, FMath::Clamp(In.LocalEdgeWetness, 0.0, 1.0))
            : 0.0;
        const double TargetRawGuardMarginM = bRacecraftGuard
            ? (RacecraftSteerGuardInwardMarginM + PassiveWetCbfExtraM)
            : (FreeAirSteerGuardInwardMarginM + PassiveWetCbfExtraM);
        double RawGuardMarginM = TargetRawGuardMarginM;
        if (bModeSmoothingActive && State.bModeTransitionStateInit)
        {
            // Instant upward safety rise (zero lag on CBF activation!), smooth 0.15 s downward release.
            RawGuardMarginM = (TargetRawGuardMarginM > State.SmoothedGuardMarginM)
                ? TargetRawGuardMarginM
                : FMath::FInterpTo(State.SmoothedGuardMarginM, TargetRawGuardMarginM, SafeDt, ModeTransitionHz);
        }
        State.SmoothedGuardMarginM = RawGuardMarginM;
        const double GuardInwardMarginM = bOnPlanSide
            ? FMath::Min(RawGuardMarginM, PlanEdgeClearanceM)
            : RawGuardMarginM;

        // Activate exact 4-wheel yaw projection + stop-distance width lookahead whenever the car
        // is in multi-car racecraft drifting outward or off-line, or executing a pressure mistake —
        // strictly inactive on clean solo racing lines (preserves exact +0.000 s solo baselines!).
        const double OutwardVelNowMps = FMath::Max(0.0, ((CurCenterLatM >= 0.0) ? +1.0 : -1.0) * CenterLatVelMps);
        const bool bCleanSoloOnLine = !ActiveRacecraft.bActive
            && (FMath::Abs(MistakeWideM) < 1.e-4)
            && bOnPlanSide
            && (FMath::Abs(CurCenterLatM) <= FMath::Abs(HerePlanOffM) + PhysConst.Quarter);
        const bool bUseYawProj = !bCleanSoloOnLine
            && (bRacecraftGuard
                || (OutwardVelNowMps > 0.15)
                || !bOnPlanSide
                || (FMath::Abs(CurCenterLatM) > FMath::Abs(HerePlanOffM) + 0.12)
                || (FMath::Abs(MistakeWideM) > 1.e-4));
        const double EffCbfCarHalfW = bUseYawProj ? YawHalfWidthM : Car.HalfWidth;
        const double YawExcessM = FMath::Max(0.0, EffCbfCarHalfW - Car.HalfWidth);
        const double EffGuardMarginM = bUseYawProj
            ? FMath::Max(FreeAirSteerGuardInwardMarginM, GuardInwardMarginM - 0.35 * YawExcessM)
            : GuardInwardMarginM;
        const double EffCbfTrackHalfW = bUseYawProj ? StopHalfWM : HereHalfWM;
        const double LookGuardLimitM = FMath::Max(1.0, LookCenterHalfW - EffCbfCarHalfW - EffGuardMarginM);

        FCbfDriveFilterInput CbfDriveIn;
        CbfDriveIn.CurCenterLatM = CurCenterLatM;
        CbfDriveIn.LatVelMps = CenterLatVelMps;
        CbfDriveIn.SpeedMps = V;
        CbfDriveIn.TrackHalfWidthM = EffCbfTrackHalfW;
        CbfDriveIn.CarHalfWidthM = EffCbfCarHalfW;
        CbfDriveIn.LocalSignedCurvInvM = KNow;
        CbfDriveIn.PeakLatAccelMps2 = PeakAyMps2;
        CbfDriveIn.PeakBrakeAccelMps2 = FMath::Max(LatSafetyCfg.CbfMinPeakBrakeAccelMps2, In.Capability.bValid
            ? In.Capability.PeakBrakeDecelMps2
            : (Car.BrakeCapacityN(FMath::Max(LatSafetyCfg.CbfBrakeEvalMinSpeedMps, V)) / FMath::Max(100.0, Car.Mass)));
        CbfDriveIn.CurrentLatAccelMps2 = In.FilteredLatAccelMps2;
        CbfDriveIn.InwardEdgeMarginM = EffGuardMarginM;
        CbfDriveIn.RearSlipRad = In.RearSlip;
        CbfDriveIn.WetGripScale = In.bWetActive ? CombinedWetLatScale : 1.0;
        CbfDriveIn.bRacecraftOffLine = bRacecraftGuard;
        CbfDriveIn.bMultiCarActive = ActiveRacecraft.bActive;
        CbfDriveIn.bMistakeWideActive = (FMath::Abs(MistakeWideM) > 1.e-4);

        const FCbfDriveFilterOutput CbfDriveOut = FTourAISafetyCBF::FilterDriveExecution(CbfDriveIn);
        if (CbfDriveOut.bEdgeCbfTriggered || CbfDriveOut.bKerbLipCbfTriggered)
        {
            const double PulledLookCenterLat = LookPlanOffM + AppliedOffsetM + CbfDriveOut.InwardAimPullM;
            const double ClampLim = CbfDriveOut.bEdgeCbfTriggered
                ? LookGuardLimitM : FMath::Max(1.0, LookCenterHalfW - EffCbfCarHalfW - FrenetLatticeCal::KerbLipCbfMarginM);
            AppliedOffsetM = FMath::Clamp(PulledLookCenterLat, -ClampLim, ClampLim) - LookPlanOffM;
            GuardFfFade = CbfDriveOut.SteerFeedforwardFade;
        }
        CbfThrottleScale = CbfDriveOut.ThrottleScale;
        CbfBrakeFloor = CbfDriveOut.CbfBrakeFloor;
    }
    Out.AppliedOffsetM = AppliedOffsetM;
    Out.CbfThrottleScale = CbfThrottleScale;
    Out.CbfBrakeFloor = CbfBrakeFloor;

    // 3. Rear-Axle Pure Pursuit (with RC-2 Analytical Chord Sagitta Comp) + Preview Curvature Feedforward + Stanley + Universal Yaw Guard
    double RawFfWeight = CleanCornerFeedforwardWeight;
    if (bUseQuinticExec || bUnifiedReturningToC0)
    {
        const double QuinticErrM = bUnifiedReturningToC0
            ? FMath::Abs(State.CurrentLateralOffsetM)
            : FMath::Abs(DesiredCenterLatM - State.CurrentTrackLateralM);
        const double QuinticTransBlend = SmoothStepRange(0.10, 1.00, QuinticErrM);
        const double TargetTransFf = (!bUnifiedReturningToC0 && In.LateralOffsetBlendRateMps >= 3.8)
            ? Cfg.SideBySideUrgentFeedforwardWeight : Cfg.QuinticLaneChangeFeedforwardWeight;
        RawFfWeight = FMath::Lerp(FMath::Lerp(CleanCornerFeedforwardWeight, TargetTransFf, QuinticTransBlend),
            Cfg.LaneChangeFeedforwardWeight, GuardFfFade);
    }
    else if (bUnifiedAlignedOnC0)
    {
        RawFfWeight = FMath::Lerp(CleanCornerFeedforwardWeight, Cfg.LaneChangeFeedforwardWeight, GuardFfFade);
    }
    else
    {
        const double LatShiftErrM = bCenterlineActive
            ? FMath::Abs(DesiredCenterLatM - State.CurrentTrackLateralM)
            : FMath::Abs(In.TargetLateralOffsetM - State.CurrentLateralOffsetM);
        const bool bGentleRelOffset = !bCenterlineActive && (FMath::Abs(In.TargetLateralOffsetM) <= 1.25);
        const double TargetRelFf = bGentleRelOffset ? Cfg.QuinticLaneChangeFeedforwardWeight : Cfg.LaneChangeFeedforwardWeight;
        const double OffsetShiftBlend = FMath::Clamp(LatShiftErrM / 1.0, 0.0, 1.0);
        RawFfWeight = FMath::Lerp(FMath::Lerp(CleanCornerFeedforwardWeight, TargetRelFf, OffsetShiftBlend),
            Cfg.LaneChangeFeedforwardWeight, GuardFfFade);
    }
    // WP4: Smooth FfWeight over 0.15 s across bUseCenterlineLat switches (instant drop preserved if CBF fires).
    double FfWeight = RawFfWeight;
    if (bModeSmoothingActive && State.bModeTransitionStateInit && GuardFfFade <= 0.10)
    {
        FfWeight = FMath::FInterpTo(State.SmoothedFfWeight, RawFfWeight, SafeDt, ModeTransitionHz);
    }
    State.SmoothedFfWeight = FfWeight;
    State.LastAppliedFfWeight = FfWeight;

    // RC-2 Analytical Pure-Pursuit Chord Sagitta Compensation (strictly multi-car off-line/returning tight bends; Solo untouched!):
    double SagittaOutwardShiftM = 0.0;
    const bool bAllowSagittaComp = (bCommandingOffLineCorridor || bUnifiedReturningToC0) && ActiveRacecraft.bActive;
    if (bAllowSagittaComp && bHasPlanSamples)
    {
        const int32 LookIdxSag = FMath::Clamp(Line.SampleIndex(LookAlongCm), 0, N - 1);
        const double LookPlanOffSagM = SamplePlanOffInterpM(Line, SharedPlan, LookAlongCm);
        const double LookHalfWSagM = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(LookIdxSag))
            ? (*In.CenterHalfWidthsM)[LookIdxSag] : (Line.HalfWidth * 0.01);
        const double SignedKChord = SampleSignedCurvatureAhead(Line, SignedCurvature, In.Here.Edge, LookM * 0.5);
        const double TargetLookCenterLatM = LookPlanOffSagM + AppliedOffsetM;
        const double CurCenterLatSagM = HerePlanOffInterpM + (((In.Position - In.Here.Point) | RightNormal2D(In.Here.Tangent)) * 0.01);
        const double BendSignSag = (SignedKChord > 0.0) ? +1.0 : -1.0;
        const double MaxInsideSignedLatM = (FMath::Abs(SignedKChord) > 1.e-6)
            ? (BendSignSag * FMath::Max(TargetLookCenterLatM * BendSignSag, CurCenterLatSagM * BendSignSag))
            : 0.0;
        const double SagittaMagM = ComputePurePursuitSagittaCompM(
            LookM, SignedKChord, FfWeight, MaxInsideSignedLatM, bAllowSagittaComp, LookHalfWSagM, Car.HalfWidth);
        if (SagittaMagM > 1.e-4)
        {
            // Shift outward (-BendSignSag along RightNormal) while clamping strictly inside opposite white line.
            const double RawShiftedCenterLatM = TargetLookCenterLatM - BendSignSag * SagittaMagM;
            const double MaxOppSafeBoundM = FMath::Max(1.0, LookHalfWSagM - Car.HalfWidth - FreeAirSteerGuardInwardMarginM);
            const double ClampedShiftedCenterLatM = FMath::Clamp(RawShiftedCenterLatM, -MaxOppSafeBoundM, MaxOppSafeBoundM);
            SagittaOutwardShiftM = ClampedShiftedCenterLatM - TargetLookCenterLatM;
        }
    }

    const FVector2D TargetPoint = LookPoint + RightNormal2D(LookTangent) * ((AppliedOffsetM + SagittaOutwardShiftM) * 100.0);
    const FVector2D Delta = TargetPoint - In.Position + In.Forward * In.RearCm;
    const double KPursuit = 200.0 * FVector2D::CrossProduct(In.Forward, Delta) / FMath::Max(1.0, Delta.SizeSquared());

    const FLateralSafetyConfig& LatC = LatSafetyCfg;
    const double FfPreviewM = FMath::Clamp(V * LatC.FfPreviewTimeS, LatC.FfPreviewMinM, LatC.FfPreviewMaxM);
    const double KMid = SampleSignedCurvatureAhead(Line, SignedCurvature, In.Here.Edge, FfPreviewM * 0.5);
    const double KFar = SampleSignedCurvatureAhead(Line, SignedCurvature, In.Here.Edge, FfPreviewM);
    double KPreview = PhysConst.Quarter * KNow + 0.50 * KMid + PhysConst.Quarter * KFar;
    double TargetCenterlinePlanSlope = 0.0;
    double TargetCenterlinePlanCurv = 0.0;
    if (bCommandingOffLineCorridor && bHasPlanSamples)
    {
        const double StraightCompWeight = 1.0 - SmoothStepRange(
            Cfg.CenterlineStraightCompFadeStartInvM, Cfg.CenterlineStraightCompFadeEndInvM, FMath::Abs(KPreview));
        if (StraightCompWeight > 1.e-4)
        {
            const double DiffStepM = Cfg.CenterlinePlanFiniteDiffStepM;
            const double PlanOffPlusM = SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along + DiffStepM * 100.0);
            const double PlanOffMinusM = SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along - DiffStepM * 100.0);
            TargetCenterlinePlanSlope = StraightCompWeight * ((PlanOffPlusM - PlanOffMinusM) / (2.0 * DiffStepM));
            const double PlanCurvAtHere = FMath::Clamp(
                (PlanOffPlusM - 2.0 * HerePlanOffInterpM + PlanOffMinusM) / (DiffStepM * DiffStepM),
                -Cfg.CenterlinePlanCurvClampInvM, Cfg.CenterlinePlanCurvClampInvM);
            TargetCenterlinePlanCurv = StraightCompWeight * PlanCurvAtHere;
        }
    }
    double CenterlinePlanSlopeAtHere = TargetCenterlinePlanSlope;
    double CenterlinePlanCurvAtHere = TargetCenterlinePlanCurv;
    if (bModeSmoothingActive && State.bModeTransitionStateInit)
    {
        CenterlinePlanSlopeAtHere = FMath::FInterpTo(
            State.SmoothedCenterlinePlanSlope, TargetCenterlinePlanSlope, SafeDt, ModeTransitionHz);
        CenterlinePlanCurvAtHere = FMath::FInterpTo(
            State.SmoothedCenterlinePlanCurvInvM, TargetCenterlinePlanCurv, SafeDt, ModeTransitionHz);
    }
    State.SmoothedCenterlinePlanSlope = CenterlinePlanSlopeAtHere;
    State.SmoothedCenterlinePlanCurvInvM = CenterlinePlanCurvAtHere;
    KPreview -= CenterlinePlanCurvAtHere;

    double RawQuinticSlopeFf = 0.0;
    double RawQuinticCurvFf = 0.0;
    if (bUseQuinticExec)
    {
        const double QCurv0 = State.ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM);
        const double QCurvMid = State.ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM + FfPreviewM * 0.5);
        const double QCurvFar = State.ActiveExecQuinticPoly.EvalCurv(ActiveQuinticEvalDsM + FfPreviewM);
        const double RawQuinticCurv = PhysConst.Quarter * QCurv0 + 0.50 * QCurvMid + PhysConst.Quarter * QCurvFar;
        const double MetricDenom = FMath::Max(0.50, 1.0 - KPreview * State.CurrentTrackLateralM);
        RawQuinticCurvFf = FMath::Clamp(RawQuinticCurv / MetricDenom, -Cfg.QuinticMaxCurvFeedforwardInvM, Cfg.QuinticMaxCurvFeedforwardInvM);
        RawQuinticSlopeFf = FMath::Clamp(
            State.ActiveExecQuinticPoly.EvalSlope(ActiveQuinticEvalDsM + FfPreviewM * PhysConst.Quarter),
            -Cfg.QuinticMaxSlopeFeedforward, Cfg.QuinticMaxSlopeFeedforward);
    }
    else if (bUnifiedReturningToC0)
    {
        const double MetricDenom = FMath::Max(0.50, 1.0 - KPreview * State.CurrentTrackLateralM);
        RawQuinticCurvFf = FMath::Clamp(ReturnTrackCurvFfInvM / MetricDenom, -Cfg.QuinticMaxCurvFeedforwardInvM, Cfg.QuinticMaxCurvFeedforwardInvM);
        RawQuinticSlopeFf = ReturnTrackSlopeFf;
    }
    double QuinticCurvFf = RawQuinticCurvFf;
    double QuinticSlopeFf = RawQuinticSlopeFf;
    if (bModeSmoothingActive && State.bModeTransitionStateInit)
    {
        // WP4: Smooth open-loop quintic curvature & slope FF across resolves/returns (zero feedback lag!).
        QuinticCurvFf = FMath::FInterpTo(State.LastQuinticCurvFfInvM, RawQuinticCurvFf, SafeDt, LatSafetyCfg.QuinticFfSmoothHz);
        QuinticSlopeFf = FMath::FInterpTo(State.SmoothedQuinticSlopeFf, RawQuinticSlopeFf, SafeDt, LatSafetyCfg.QuinticFfSmoothHz);
    }
    KPreview += QuinticCurvFf;
    State.LastQuinticCurvFfInvM = QuinticCurvFf;
    State.SmoothedQuinticSlopeFf = QuinticSlopeFf;
    State.bModeTransitionStateInit = true;

    const double FrontRearBalanceShift = In.EffectiveThermal.bValid
        ? FMath::Clamp(In.EffectiveThermal.RearGripScale - In.EffectiveThermal.FrontGripScale, -0.10, 0.10) : 0.0;
    const double UndersteerFfRadPerMps2 = Car.UndersteerGradientRadPerMps2 * (1.0 + LatC.ThermalBalanceUndersteerGain * FMath::Max(0.0, FrontRearBalanceShift));
    const double FfCurvAngleRad = FMath::Atan(In.WheelbaseM * KPreview)
        + FMath::Clamp(UndersteerFfRadPerMps2 * V * V * KPreview, -LatC.UndersteerFfClampRad, LatC.UndersteerFfClampRad);

    const double PursuitAngleRad = FMath::Atan(In.WheelbaseM * KPursuit);
    const double BaseSteerRad = FMath::Lerp(PursuitAngleRad, FfCurvAngleRad, FfWeight);
    const double DesiredYaw = V * FMath::Lerp(KPursuit, KPreview, FfWeight);
    const double YawError = DesiredYaw - In.YawRate;

    const FVector2D LineRight = RightNormal2D(In.Here.Tangent);
    // WP3: Fix CrossTrackM double-injection bug! Always compute Stanley cross-track error against
    // the nominal (pre-CBF) target offset so CbfDriveOut.InwardAimPullM is NEVER injected twice
    // into both Pure Pursuit and Stanley simultaneously.
    const double NominalHereOffsetM = bHasWetHereTargetOffset
        ? WetHereTargetOffsetM
        : (bUnifiedAlignedOnC0
            ? NominalAppliedOffsetM
            : (bCenterlineActive ? (State.CurrentTrackLateralM - HerePlanOffInterpM) : NominalAppliedOffsetM));
    const double CrossTrackM = ((In.Position - In.Here.Point) | LineRight) * 0.01 - NominalHereOffsetM;
    const double CornerDir = (FMath::Abs(KNow) > 0.004) ? (KNow > 0.0 ? 1.0 : -1.0) : 0.0;
    Out.CrossTrackM = CrossTrackM;
    Out.OutwardErrM = (CornerDir != 0.0) ? FMath::Max(0.0, -CrossTrackM * CornerDir) : 0.0;

    const double BaseHeadingErrRad = (bCommandingOffLineCorridor || FMath::Abs(CenterlinePlanSlopeAtHere) > 1.e-5)
        ? (RawHeadingErrRad - FMath::Atan(CenterlinePlanSlopeAtHere))
        : RawHeadingErrRad;
    const double HeadingErrRad = (bUseQuinticExec || bUnifiedReturningToC0 || FMath::Abs(QuinticSlopeFf) > 1.e-5)
        ? (BaseHeadingErrRad + FMath::Atan(QuinticSlopeFf))
        : BaseHeadingErrRad;
    const double StanleyGripFade = FMath::Clamp((LatC.StanleyStressCeil - In.Stress) / LatC.StanleyStressSpan, LatC.StanleyMinGripFade, 1.0)
        * FMath::Lerp(0.10, 1.0, LaunchCalm);
    const double StanleySteerRad = (FMath::Clamp(
        -FMath::Atan2(Profile.StanleyGainPerS * CrossTrackM, FMath::Max(LatC.StanleyMinSpeedDenomMps, V)),
        -StanleyCrossTrackClampRad, StanleyCrossTrackClampRad)
        + FMath::Clamp(HeadingErrRad * LatC.StanleyHeadingGain, -LatC.StanleyHeadingClampRad, LatC.StanleyHeadingClampRad)) * StanleyGripFade;

    // AI 4.4 Wave 1 (RC-1) + Wave 2B: Universal post-peak yaw guard active from V >= 10 m/s,
    // with wet slip-angle envelope scaling clamp(sqrt(mu_eff / mu_dry), 0.68, 1.0) so wet oversteer
    // breakaway (peaking at ~4.5-5.5 deg) triggers early countersteer & yaw damping cleanly!
    const double WetSlipEnvelopeScale = In.bWetActive
        ? FMath::Clamp(FMath::Sqrt(FMath::Clamp(In.LocalWetMuRatio * In.LocalHydroScale, 0.18, 1.0)),
            WetGripCal::WetSlipEnvelopeMinScale, 1.0)
        : 1.0;
    const double AbsRearSlipRad = FMath::Abs(In.RearSlip);
    const double YawOvershootInSpinDir = (YawError * In.RearSlip > 0.0) ? FMath::Abs(YawError) : 0.0;
    const double HighSpeedSlipBlend = SmoothStepRange(LatC.YawGuardHighSpeedBlendLoMps, LatC.YawGuardHighSpeedBlendHiMps, V);
    const double EffSlipOnsetRad = FMath::Lerp(LatC.YawGuardLowSpeedSlipOnsetRad, LatC.YawGuardSlipOnsetRad, HighSpeedSlipBlend) * WetSlipEnvelopeScale;
    const double EffSlipFullRad  = FMath::Lerp(LatC.YawGuardLowSpeedSlipFullRad, LatC.YawGuardSlipFullRad, HighSpeedSlipBlend) * WetSlipEnvelopeScale;
    const double EffSevereSlipOnsetRad = LatC.YawGuardSevereSlipOnsetRad * WetSlipEnvelopeScale;
    const double EffSevereSlipFullRad  = LatC.YawGuardSevereSlipFullRad * WetSlipEnvelopeScale;
    const double SevereSlipW = SmoothStepRange(EffSevereSlipOnsetRad, EffSevereSlipFullRad, AbsRearSlipRad);
    const double YawOrSevereW = FMath::Max(
        SmoothStepRange(EffSlipOnsetRad, EffSlipFullRad, AbsRearSlipRad)
            * SmoothStepRange(LatC.YawGuardMinOvershootRadS, LatC.YawGuardFullOvershootRadS, YawOvershootInSpinDir),
        SevereSlipW);
    const double UniversalYawGuardW =
        SmoothStepRange(LatC.YawGuardSpeedOnsetMps, LatC.YawGuardSpeedFullMps, V) * YawOrSevereW;
    State.LastHighSpeedYawGuardW = UniversalYawGuardW;
    Out.HighSpeedYawGuardW = UniversalYawGuardW;

    const double DiffYawGuardScale = FMath::Clamp(Profile.CountersteerGain, 0.45, 1.0);
    const double EffYawDampGain = Profile.YawDampGain + LatC.YawGuardExtraDampGainS * UniversalYawGuardW * DiffYawGuardScale;
    const double EffRearDeadbandRad = Profile.RearSlipDeadbandRad * WetSlipEnvelopeScale;
    const double ExcessRearSlip = In.RearSlip - FMath::Clamp(In.RearSlip, -EffRearDeadbandRad, EffRearDeadbandRad);
    const double CountersteerRad = Profile.CountersteerGain * ExcessRearSlip;
    Out.CountersteerRad = CountersteerRad;

    // Wave 2B: Gentle braking split-mu countersteer feedforward when |mu_L - mu_R| > 0.08.
    // SplitMuDelta = MuEffL - MuEffR: when Left grips more than Right (+), braking pulls yaw left (-),
    // so feedforward applies a bounded gentle steer right (+) proportional to (mu_L - mu_R) * PrevBrake.
    double SplitMuCountersteerRad = 0.0;
    if (In.bWetActive && In.PrevBrakePedal > 0.15 && FMath::Abs(In.SplitMuDelta) > WetGripCal::SplitMuOnsetDelta)
    {
        const double ExcessSplit = FMath::Abs(In.SplitMuDelta) - WetGripCal::SplitMuOnsetDelta;
        const double BrakeW = SmoothStepRange(0.15, 0.75, In.PrevBrakePedal);
        const double SpeedW = SmoothStepRange(12.0, 35.0, V);
        const double RawSplitSteer = FMath::Sign(In.SplitMuDelta)
            * WetGripCal::SplitMuCountersteerGainRad * ExcessSplit * BrakeW * SpeedW;
        SplitMuCountersteerRad = FMath::Clamp(RawSplitSteer, -WetGripCal::SplitMuMaxSteerRad, WetGripCal::SplitMuMaxSteerRad);
    }
    Out.SplitMuCountersteerRad = SplitMuCountersteerRad;

    double CommandAngleRad = BaseSteerRad + StanleySteerRad + EffYawDampGain * YawError + CountersteerRad + SplitMuCountersteerRad;

    double FrontUndersteerExcessRad = 0.0;
    // AI 4.4 Wave 1 (RC-1/RC-2): Only bypass front-slip peak clamp when CommandAngleRad is genuinely
    // COUNTERSTEERING in the rear-slip direction (CommandAngleRad * In.RearSlip > 0).
    // Never release front washout clamp while steering INTO the turn, which previously allowed
    // mild normal cornering slip (|RearSlip| >= 0.075 rad) to snap steering to 1.00 full lock and
    // collapse front MF6.2 cornering grip into severe outside understeer washout!
    const bool bCountersteeringCmd = (CommandAngleRad * In.RearSlip) > 0.0;
    const bool bBypassFrontWashout = ActiveRacecraft.bActive
        ? (bCountersteeringCmd && (FMath::Abs(ExcessRearSlip) >= 0.03 || UniversalYawGuardW >= LatC.YawGuardFrontClampDisableW))
        : (FMath::Abs(ExcessRearSlip) >= 0.03 || UniversalYawGuardW >= LatC.YawGuardFrontClampDisableW);
    const double EffPeakFrontSlipRad = Profile.PeakFrontSlipRad * WetSlipEnvelopeScale;
    if (V > 12.0 && Profile.FrontWashoutLimitGain > 0.0 && !bBypassFrontWashout)
    {
        const double ClampedFront = FMath::Clamp(CommandAngleRad,
            In.FrontVelAngle - EffPeakFrontSlipRad,
            In.FrontVelAngle + EffPeakFrontSlipRad);
        FrontUndersteerExcessRad = FMath::Abs(CommandAngleRad - ClampedFront);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, ClampedFront, Profile.FrontWashoutLimitGain);
    }
    Out.FrontUndersteerExcessRad = FrontUndersteerExcessRad;

    if (!In.bReleaseGravelSteerClamp && In.ActiveGravelFraction > TourDrive::AiSurfaceActiveThreshold)
    {
        const double GravelClampedSteer = FMath::Clamp(CommandAngleRad, -TourDrive::AiGravelSteerCapRad, TourDrive::AiGravelSteerCapRad);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, GravelClampedSteer, In.ActiveGravelFraction);
    }

    const bool bRearFlashHot = In.EffectiveThermal.bValid && (In.EffectiveThermal.RearMaxFlashC > LatC.HotRearFlashOnsetC);
    const double ExcessThermalRearSlipRad = FMath::Max(0.0, AbsRearSlipRad - LatC.HotRearSlipOnsetRad);
    double RearFlashSteerRateScale = 1.0;
    if (bRearFlashHot && ExcessThermalRearSlipRad > 0.0)
    {
        const double RearFlashHotBlend = SmoothStepRange(LatC.HotRearFlashOnsetC, LatC.HotRearSteerDampFullC, In.EffectiveThermal.RearMaxFlashC);
        const double RawSteerDamp = FMath::Clamp(1.0 - LatC.HotRearSteerDampPerRad * ExcessThermalRearSlipRad, LatC.HotRearSteerMinScale, 1.0);
        RearFlashSteerRateScale = FMath::Lerp(1.0, RawSteerDamp, RearFlashHotBlend);
    }

    if (!In.bHasDriven)
    {
        State.FilteredSteerRad = CommandAngleRad;
    }
    else
    {
        const double BaseSteerRateRadPerS = FMath::Clamp(LatC.SteerRateBwScale * Profile.SteerBandwidthHz, LatC.SteerRateMinRadS, LatC.SteerRateMaxRadS);
        const double BandwidthNext = FMath::FInterpTo(State.FilteredSteerRad, CommandAngleRad, SafeDt, Profile.SteerBandwidthHz);
        const double DesiredSteerDelta = BandwidthNext - State.FilteredSteerRad;
        // AI 4.4 Wave 1 (RC-1): Decouple hot-rear steering damping from urgent countersteer catch!
        const bool bCatchingOversteer = (FMath::Abs(CountersteerRad) > 0.02) && ((DesiredSteerDelta * CountersteerRad) > 0.0);
        const double CatchUnbindW = FMath::Max(UniversalYawGuardW,
            SmoothStepRange(LatC.HotRearCatchUnbindSlipLoRad, LatC.HotRearCatchUnbindSlipHiRad, AbsRearSlipRad));
        const double CountersteerBoost = bCatchingOversteer
            ? (bRearFlashHot
                ? FMath::Lerp(1.25, FMath::Lerp(1.60, LatC.YawGuardCountersteerBoost, UniversalYawGuardW), CatchUnbindW)
                : FMath::Lerp(1.60, LatC.YawGuardCountersteerBoost, UniversalYawGuardW))
            : 1.0;
        const double EffectiveSteerDamp = bCatchingOversteer
            ? FMath::Lerp(RearFlashSteerRateScale, 1.0, CatchUnbindW)
            : RearFlashSteerRateScale;
        const double MaxStep = BaseSteerRateRadPerS * CountersteerBoost * EffectiveSteerDamp * SafeDt;
        State.FilteredSteerRad += FMath::Clamp(DesiredSteerDelta, -MaxStep, MaxStep);
    }

    Out.Steering = float(FMath::Clamp(FMath::RadiansToDegrees(State.FilteredSteerRad) / FMath::Max(0.1, In.SteerLimitDeg), -1.0, 1.0));
    return Out;
}
}
