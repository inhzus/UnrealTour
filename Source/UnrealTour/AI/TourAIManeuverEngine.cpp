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

    // Named SI control-theory constants for string-stable longitudinal pack following (Item 268).
    // Eliminates spatial-phase braking cascades while preserving Item 224's C^1-continuous 3-zone feel.
    namespace FollowControlCal
    {
        // [Control-Theory] m: straight-line slipstream bumper clearance above HardBumperBufferM.
        inline constexpr double StraightGapBasePadM = 0.55;
        // [Control-Theory] s: straight-line velocity-proportional headway (~2.9 m at 250 km/h).
        inline constexpr double StraightTimeHeadwayS = 0.042;
        // [Control-Theory] m: compact Lap 1 pack-start corner flow buffer preventing accordion blowout.
        inline constexpr double CompactStartFlowBufferM = 0.60;
        // [Control-Theory] m: right-sized corner-entry flow buffer range [low .. high severity].
        inline constexpr double CornerFlowBufferMinM = 0.80;
        inline constexpr double CornerFlowBufferMaxM = 1.40;
        // [Control-Theory] s: compact Lap 1 corner time headway.
        inline constexpr double CompactStartCornerHeadwayS = 0.060;
        // [Control-Theory] s: steady-state corner time headway range [bold .. cautious].
        inline constexpr double CornerTimeHeadwayBoldS = 0.060;
        inline constexpr double CornerTimeHeadwayCautiousS = 0.090;
        // [Control-Theory] s^2/m: unexpected-braking gap padding gain (zero during normal planned corner braking).
        inline constexpr double UnexpBrakeGapGainCompact = 0.04;
        inline constexpr double UnexpBrakeGapGainNormal = 0.08;
        // [Control-Theory] m: forward route-plan sampling tolerance (~1 route sample / 0.10 s at 220 km/h)
        // absorbing EarlyBraker vs LateBraker DNA braking-board offset without excusing mid-straight braking.
        inline constexpr double LeadBrakeBoardToleranceM = 6.0;
        // [Control-Theory] dimensionless fraction of LeadApexFloorMps below which a crawling/stalled lead car
        // inside a braking zone loses planned-braking credit (ensures stopped obstacles still trigger full braking
        // without falsely firing on Lap 1 standing-start approaches that are slower than flying-lap speed!).
        inline constexpr double LeadCrawlFloorFracInner = 0.35;
        inline constexpr double LeadCrawlFloorFracOuter = 0.65;
        // [Control-Theory] m/s^2: unexpected deceleration band over which VKinBrake's corner-apex floor
        // smoothly drops toward 0 m/s for genuine straight-line emergency/pileup stopping protection.
        inline constexpr double UnexpStopFloorInnerMps2 = 2.5;
        inline constexpr double UnexpStopFloorOuterMps2 = 8.0;
        // [Control-Theory] m: tightly localized proximity window [DesiredGapM + 2.0 .. +8.0 m] for
        // unexpected-deceleration feedforward so distant straight-line trailers do not mirror upstream braking.
        inline constexpr double FfProxNegInnerPadM = 2.0;
        inline constexpr double FfProxNegOuterPadM = 8.0;
        // [Control-Theory] dimensionless: keep full positive corner-exit acceleration feedforward (1.0)
        // whenever LeadAcc > 0 so trailers launch cleanly out of corners without losing exit throttle.
        inline constexpr double FfProxPosGain = 1.0;
        // [Control-Theory] m and m/s: straight-line surplus-gap + kinematic headroom gate preventing
        // premature mechanical braking on straights when GapErrorM > +2.0 m and Ego.V < VKin - 1.5 m/s.
        inline constexpr double NoEarlyBrakeGapInnerM = 1.0;
        inline constexpr double NoEarlyBrakeGapOuterM = 2.0;
        inline constexpr double NoEarlyBrakeHeadroomInnerMps = 0.75;
        inline constexpr double NoEarlyBrakeHeadroomOuterMps = 1.50;
        // [Control-Theory] m^-1: curvature band below which track segment is treated as a straight for gating.
        inline constexpr double StraightCurvGateInnerInvM = 0.0020;
        inline constexpr double StraightCurvGateOuterInvM = 0.0055;
        // [Control-Theory] m/s: minimum physically realistic corner-apex floor on valid circuit plans (~21.6 km/h).
        inline constexpr double MinCircuitApexFloorMps = 6.0;
    }

    struct FTrackFollowContext
    {
        double LeadPlanAccelMps2 = 0.0;
        double LeadPlanSpeedMps = 0.0;
        double EgoPlanSpeedMps = 0.0;
        double LeadApexFloorMps = 0.0;
        bool bHasPlan = false;
    };

    inline FTrackFollowContext SampleTrackFollowContext(
        const FTrackPreviewView* TrackPreview,
        const FHorizonCornerRef* C0,
        const FCarKinematicInput& Ego,
        const FCarKinematicInput& Ahead)
    {
        FTrackFollowContext Ctx;
        if (TrackPreview && TrackPreview->HasSamples())
        {
            double LeadV0 = 0.0, LeadK0 = 0.0, LeadLat0 = 0.0, LeadHw0 = 7.2, LeadAcc0 = 0.0;
            FTourAISpatialField::SampleTrackPreview(
                *TrackPreview, Ahead.StationM, LeadV0, LeadK0, LeadLat0, LeadHw0, LeadAcc0);

            double LeadV6 = 0.0, LeadK6 = 0.0, LeadLat6 = 0.0, LeadHw6 = 7.2, LeadAcc6 = 0.0;
            FTourAISpatialField::SampleTrackPreview(
                *TrackPreview, Ahead.StationM + FollowControlCal::LeadBrakeBoardToleranceM,
                LeadV6, LeadK6, LeadLat6, LeadHw6, LeadAcc6);

            double EgoV0 = 0.0, EgoK0 = 0.0, EgoLat0 = 0.0, EgoHw0 = 7.2, EgoAcc0 = 0.0;
            FTourAISpatialField::SampleTrackPreview(
                *TrackPreview, Ego.StationM, EgoV0, EgoK0, EgoLat0, EgoHw0, EgoAcc0);

            Ctx.LeadPlanAccelMps2 = FMath::Min(LeadAcc0, LeadAcc6);
            Ctx.LeadPlanSpeedMps = LeadV0;
            Ctx.EgoPlanSpeedMps = EgoV0;

            // Sample minimum planned corner-apex speed along Ahead's physical braking horizon
            // (bounded by v^2 / 22 m/s^2 so distant unrelated corners do not depress the floor).
            double ApexFloorMps = FMath::Min(LeadV0, LeadV6);
            const double BrakeLookM = FMath::Clamp((Ahead.SpeedMps * Ahead.SpeedMps) / 22.0, 20.0, 140.0);
            for (double Frac : { 0.25, 0.50, 0.75, 1.0 })
            {
                double SV = 0.0, SK = 0.0, SLat = 0.0, SHw = 7.2, SAcc = 0.0;
                FTourAISpatialField::SampleTrackPreview(
                    *TrackPreview, Ahead.StationM + BrakeLookM * Frac, SV, SK, SLat, SHw, SAcc);
                ApexFloorMps = FMath::Min(ApexFloorMps, SV);
            }
            if (C0 && C0->bValid && C0->DistToExitM > 0.0 && C0->DistToBrakeM < 140.0)
            {
                ApexFloorMps = FMath::Min(ApexFloorMps, C0->MinApexSpeedMps);
            }
            Ctx.LeadApexFloorMps = FMath::Clamp(
                ApexFloorMps,
                FollowControlCal::MinCircuitApexFloorMps,
                FMath::Max(FollowControlCal::MinCircuitApexFloorMps, Ahead.SpeedMps));
            Ctx.bHasPlan = true;
        }
        else if (C0 && C0->bValid && C0->MinApexSpeedMps > 0.0)
        {
            Ctx.LeadApexFloorMps = FMath::Min(Ahead.SpeedMps, C0->MinApexSpeedMps);
        }
        return Ctx;
    }

    inline FContinuousFollowOutput ComputeContinuousFollower(
        const FCarKinematicInput& Ego,
        const FCarKinematicInput& Ahead,
        double GapArcM,
        double HardBumperBufferM,
        double AbsUpcomingK,
        double CornerApproachWeight,
        double CornerSeverity,
        double DirtyAirDownforceScale,
        double AeroDraft,
        double RacecraftBoldness,
        bool bTightCornerMode,
        const FTrackPreviewView* TrackPreview = nullptr,
        const FHorizonCornerRef* C0 = nullptr,
        bool bCompactPackStart = false)
    {
        const FTrackFollowContext Ctx = SampleTrackFollowContext(TrackPreview, C0, Ego, Ahead);
        FContinuousFollowInput In;
        In.Ego = Ego;
        In.Ahead = Ahead;
        In.GapArcM = GapArcM;
        In.HardBumperBufferM = HardBumperBufferM;
        In.AbsUpcomingK = AbsUpcomingK;
        In.CornerApproachWeight = CornerApproachWeight;
        In.CornerSeverity = CornerSeverity;
        In.DirtyAirDownforceScale = DirtyAirDownforceScale;
        In.AeroDraft = AeroDraft;
        In.RacecraftBoldness = RacecraftBoldness;
        In.LeadPlanAccelMps2 = Ctx.LeadPlanAccelMps2;
        In.LeadPlanSpeedMps = Ctx.LeadPlanSpeedMps;
        In.EgoPlanSpeedMps = Ctx.EgoPlanSpeedMps;
        In.LeadApexFloorMps = Ctx.LeadApexFloorMps;
        In.bHasTrackPlan = Ctx.bHasPlan;
        In.bTightCornerMode = bTightCornerMode;
        In.bCompactPackStart = bCompactPackStart;
        return FTourAIManeuverEngine::EvaluateContinuousFollower(In);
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

FContinuousFollowOutput FTourAIManeuverEngine::EvaluateContinuousFollower(const FContinuousFollowInput& In)
{
    using namespace ManeuverDetail::FollowControlCal;

    FContinuousFollowOutput Out;
    Out.bActive = true;

    const FCarKinematicInput& Ego = In.Ego;
    const FCarKinematicInput& Ahead = In.Ahead;
    const double GapArcM = In.GapArcM;
    const double HardBumperBufferM = In.HardBumperBufferM;

    const double LeadAcc = FMath::Clamp(
        Ahead.bHasFilteredAccel ? Ahead.FilteredAccelMps2 : Ahead.AccelMps2, -21.0, 9.0);
    Out.LeadAccelLpfMps2 = LeadAcc;

    // -------------------------------------------------------------------------
    // Unexpected-relative-to-plan lead deceleration (eliminates spatial-phase braking cascade):
    // Only negative planned braking (Min(0, LeadPlanAccel)) excuses negative LeadAcc, gated only
    // against genuinely crawled/stalled obstacles (< 65% of corner apex speed) so Lap 1 standing-start
    // approaches (slower than flying-lap TargetSpeedMps) STILL suppress spatial-phase braking cascades!
    // -------------------------------------------------------------------------
    const double BaseApexFloorMps = FMath::Clamp(In.LeadApexFloorMps, 0.0, FMath::Max(0.0, Ahead.SpeedMps));
    double EffectiveLeadPlanBrakeMps2 = 0.0;
    if (In.bHasTrackPlan)
    {
        const double RefApexMps = FMath::Max(MinCircuitApexFloorMps, In.LeadApexFloorMps);
        const double LeadNotCrawlingW = SmoothStepRange(
            LeadCrawlFloorFracInner * RefApexMps,
            LeadCrawlFloorFracOuter * RefApexMps,
            Ahead.SpeedMps);
        EffectiveLeadPlanBrakeMps2 = FMath::Min(0.0, In.LeadPlanAccelMps2) * LeadNotCrawlingW;
    }
    const double DeltaLeadAccUnexpected = FMath::Min(0.0, LeadAcc - EffectiveLeadPlanBrakeMps2);
    Out.DeltaLeadAccUnexpectedMps2 = DeltaLeadAccUnexpected;

    const double ClosingMps = Ego.SpeedMps - Ahead.SpeedMps;
    const double CurvW = SmoothStepRange(0.0025, 0.0110, In.AbsUpcomingK);
    const double CornerW = FMath::Clamp(FMath::Max(CurvW, In.CornerApproachWeight), 0.0, 1.0);

    // Strictly C^infinity smooth braking magnitudes (zero binary cliffs!).
    const double LeadBrakeW = SmoothStepRange(0.45, 2.80, -LeadAcc);
    const double UnexpBrakeSmooth = 0.5 * (-DeltaLeadAccUnexpected
        + FMath::Sqrt(DeltaLeadAccUnexpected * DeltaLeadAccUnexpected + 1.0));
    const double UnexpBrakeW = SmoothStepRange(0.45, 2.80, -DeltaLeadAccUnexpected);

    // Right-sized dynamic equilibrium headway s*(v, kappa, corner_entry):
    // - Straight tow (CornerW=0): tight slipstream tow preserving O1/O2/O5 attack closeness.
    // - Cornering / approach (CornerW->1): compact flow buffer & corner time headway that keeps packs
    //   tight through corners while avoiding bumper-to-bumper apex accordion stalls.
    const double StraightDesGapM = HardBumperBufferM + StraightGapBasePadM + StraightTimeHeadwayS * Ego.SpeedMps;
    const double FlowBufferM = In.bCompactPackStart
        ? CompactStartFlowBufferM
        : FMath::Lerp(CornerFlowBufferMinM, CornerFlowBufferMaxM, FMath::Clamp(In.CornerSeverity, 0.0, 1.0));
    const double CornerTimeHeadwayS = In.bCompactPackStart
        ? CompactStartCornerHeadwayS
        : FMath::Lerp(CornerTimeHeadwayCautiousS, CornerTimeHeadwayBoldS, FMath::Clamp(In.RacecraftBoldness, 0.0, 1.0));
    const double CornerDesGapM = HardBumperBufferM + FlowBufferM + CornerTimeHeadwayS * Ego.SpeedMps;

    double DesiredGapM = FMath::Lerp(StraightDesGapM, CornerDesGapM, CornerW);
    const double UnexpBrakeGapGain = In.bCompactPackStart ? UnexpBrakeGapGainCompact : UnexpBrakeGapGainNormal;
    DesiredGapM += UnexpBrakeGapGain * UnexpBrakeSmooth * (1.0 + 0.35 * In.AeroDraft);
    Out.DesiredGapM = DesiredGapM;
    Out.GapErrorM = GapArcM - DesiredGapM;

    // -------------------------------------------------------------------------
    // Exact C^1-continuous kinematic braking envelope VKin with corner-apex floor V_floor:
    // Predicts Ahead decelerating down to VFloorEff (the upcoming corner apex speed, blended to 0
    // only under severe unexpected straight-line braking) rather than assuming Ahead brakes at -15 m/s^2
    // all the way to 0 km/h!
    // -------------------------------------------------------------------------
    const double HighDraftBrakeW = SmoothStepRange(6.0, 11.0, -DeltaLeadAccUnexpected)
        * SmoothStepRange(0.20, 0.55, In.AeroDraft);
    const double DraftReactGain = FMath::Lerp(0.10, 0.32, HighDraftBrakeW);
    const double ReactDistM = (0.22 * UnexpBrakeW + 0.08 * CornerW + DraftReactGain * In.AeroDraft)
        * FMath::Max(0.0, ClosingMps) + 0.030 * UnexpBrakeSmooth;
    const double SafeGapM = FMath::Max(0.0, GapArcM - HardBumperBufferM - ReactDistM);

    const double HighSpeedTaper = SmoothStepRange(68.0, 78.0, Ego.SpeedMps);
    const double StraightMaxBrake = FMath::Lerp(15.2, 13.4, HighSpeedTaper);
    const double CornerMaxBrake = In.bTightCornerMode
        ? 9.4 : FMath::Lerp(11.6, 8.8, SmoothStepRange(0.006, 0.016, In.AbsUpcomingK));
    // Incorporate the route brake plan's real aero-downforce braking capability (up to ~21 m/s^2 for GT3)
    // so high-speed braking zones like Silverstone Village do not under-estimate Ego's true stopping power.
    const double PlanBrakeCapMps2 = In.bHasTrackPlan ? FMath::Clamp(-In.LeadPlanAccelMps2, 0.0, 21.0) : 0.0;
    const double BaseEgoMaxBrake = FMath::Max(
        FMath::Lerp(StraightMaxBrake, CornerMaxBrake, CurvW),
        PlanBrakeCapMps2);
    const double EgoMaxBrake = BaseEgoMaxBrake * In.DirtyAirDownforceScale;

    const double CoastDecel = FMath::Lerp(10.8, 5.2, CornerW) * In.DirtyAirDownforceScale;
    const double VKinCoast = FMath::Sqrt(FMath::Max(0.0,
        Ahead.SpeedMps * Ahead.SpeedMps + 2.0 * CoastDecel * SafeGapM));

    const double UnexpStopW = SmoothStepRange(
        UnexpStopFloorInnerMps2, UnexpStopFloorOuterMps2, -DeltaLeadAccUnexpected);
    const double VFloorEffMps = BaseApexFloorMps * (1.0 - UnexpStopW);

    // Strictly C^1-continuous and monotonically non-increasing in LeadDecelMps2:
    // - When LeadDecel <= EgoMaxBrake: reduces to exact spatial-phase curve sqrt(v_L^2 + 2*b_E*SafeGapM).
    // - When LeadDecel > EgoMaxBrake (e.g., dirty-air deficit): accounts for the exact braking deficit over
    //   Ahead's remaining braking distance to VFloorEffMps (NOT to 0 km/h unless braking unexpectedly!).
    const double LeadDecelMps2 = FMath::Max(0.0, -LeadAcc);
    const double EffLeadDecelMps2 = FMath::Max(LeadDecelMps2, FMath::Max(1.e-3, EgoMaxBrake));
    const double LeadBrakeDistToFloorM = FMath::Max(0.0,
        Ahead.SpeedMps * Ahead.SpeedMps - VFloorEffMps * VFloorEffMps) / (2.0 * EffLeadDecelMps2);
    const double VKinBrake = FMath::Sqrt(FMath::Max(0.0,
        VFloorEffMps * VFloorEffMps + 2.0 * EgoMaxBrake * (SafeGapM + LeadBrakeDistToFloorM)));

    double VKin = FMath::Lerp(VKinCoast, VKinBrake, LeadBrakeW);
    if (GapArcM < HardBumperBufferM)
    {
        // Never explode Pen for negative longitudinal gaps (side-by-side cars): cap Pen to HardBumperBufferM!
        const double Pen = FMath::Clamp(HardBumperBufferM - FMath::Max(0.0, GapArcM), 0.0, HardBumperBufferM);
        const double CloseCap = FMath::Max(4.0,
            Ahead.SpeedMps - 1.8 * Pen - 0.5 * SmoothStepRange(0.0, 0.6, Pen));
        VKin = FMath::Min(VKin, CloseCap);
    }
    Out.SpeedEnvelopeMps = VKin;

    // -------------------------------------------------------------------------
    // String-stable overdamped C^1 IDM/MPC acceleration law:
    // - Unexpected deceleration feedforward localized tightly to [DesiredGapM + 2 .. +8 m].
    // - Full corner-exit positive feedforward (FfProxPosGain = 1.0) when LeadAcc > 0.
    // - Spatial-phase velocity credit cancels planned braking-zone speed differences between
    //   Ahead (already past braking board) and Ego (still approaching braking board with surplus gap).
    // -------------------------------------------------------------------------
    const double FfProxNeg = 1.0 - SmoothStepRange(
        DesiredGapM + FfProxNegInnerPadM, DesiredGapM + FfProxNegOuterPadM, GapArcM);
    const double LeadAccFf = (LeadAcc < 0.0)
        ? (DeltaLeadAccUnexpected * FfProxNeg)
        : (LeadAcc * FfProxPosGain);

    const double OpenStraightRelax = (1.0 - CornerW) * (1.0 - UnexpBrakeW);
    const double SurplusGapFade = FMath::Lerp(1.0, 0.25, SmoothStepRange(1.5, 7.5, Out.GapErrorM));
    const double NotHardUnexpBrake = 1.0 - SmoothStepRange(2.5, 6.0, -DeltaLeadAccUnexpected);
    const double CloseDampW = FMath::Lerp(
        FMath::Lerp(1.0, SurplusGapFade, NotHardUnexpBrake),
        1.0 - SmoothStepRange(2.0, 10.0, Out.GapErrorM),
        OpenStraightRelax);
    const double KsEff = (Out.GapErrorM >= 0.0) ? FMath::Lerp(0.55, 0.90, OpenStraightRelax) : 0.48;
    const double EffGapErrM = (Out.GapErrorM >= 0.0)
        ? Out.GapErrorM
        : (-3.0 * FMath::Tanh(-Out.GapErrorM / 3.0));

    double SpatialPhaseDvCreditMps = 0.0;
    if (In.bHasTrackPlan && In.EgoPlanSpeedMps > In.LeadPlanSpeedMps)
    {
        const double PlanSpatialDvMps = In.EgoPlanSpeedMps - In.LeadPlanSpeedMps;
        const double SurplusCreditW = SmoothStepRange(0.5, 3.5, Out.GapErrorM)
            * (1.0 - SmoothStepRange(VKin - 3.0, VKin - 0.5, Ego.SpeedMps))
            * (1.0 - UnexpStopW);
        SpatialPhaseDvCreditMps = PlanSpatialDvMps * SurplusCreditW;
    }
    const double RelVelForTrackMps = FMath::Min(0.0, (Ahead.SpeedMps - Ego.SpeedMps) + SpatialPhaseDvCreditMps)
        + FMath::Max(0.0, Ahead.SpeedMps - Ego.SpeedMps);

    const double ATrack = LeadAccFf
        + (1.40 * CloseDampW) * RelVelForTrackMps
        + KsEff * EffGapErrM;

    // Smooth kinematic barrier ceiling with sliding-mode d(VKin)/dt feedforward:
    // - Below VKin - 1.0 m/s: BarrierEngageW == 0 -> uses ONLY DeltaLeadAccUnexpected * FfProxNeg (0 early braking).
    // - Once Ego actually reaches VKin (-1.0..+1.5 m/s): smoothly brings in Min(0, LeadAcc) = d(VKin)/dt so Ego
    //   tracks the kinematic braking envelope cleanly without overshooting by +20 km/h into the lead bumper!
    const double BarrierEngageW = SmoothStepRange(-1.5, 1.0, Ego.SpeedMps - VKin);
    const double UnexpBarrierFf = DeltaLeadAccUnexpected * FfProxNeg;
    const double BarrierLeadFf = FMath::Lerp(UnexpBarrierFf, FMath::Min(0.0, LeadAcc), BarrierEngageW);
    const double AEnv = BarrierLeadFf + 1.75 * (VKin - Ego.SpeedMps);
    double AccelCmd = FMath::Min(ATrack, AEnv);

    // Straight-line surplus-gap gate: NEVER command premature mechanical braking on a straight when
    // GapErrorM > +2.0 m and Ego.SpeedMps < VKin - 1.5 m/s (C^1 ramp across [1..2 m] and [0.75..1.5 m/s]).
    const double StraightGateW = 1.0 - SmoothStepRange(
        StraightCurvGateInnerInvM, StraightCurvGateOuterInvM, In.AbsUpcomingK);
    const double SurplusGateW = SmoothStepRange(
        NoEarlyBrakeGapInnerM, NoEarlyBrakeGapOuterM, Out.GapErrorM);
    const double KinHeadroomGateW = SmoothStepRange(
        NoEarlyBrakeHeadroomInnerMps, NoEarlyBrakeHeadroomOuterMps, VKin - Ego.SpeedMps);
    const double NoEarlyBrakeW = StraightGateW * SurplusGateW * KinHeadroomGateW * (1.0 - UnexpStopW);
    if (AccelCmd < 0.0 && NoEarlyBrakeW > 0.0)
    {
        AccelCmd = FMath::Lerp(AccelCmd, 0.0, NoEarlyBrakeW);
    }
    Out.AccelCmdMps2 = AccelCmd;

    // Physical kinematic TTC (including relative acceleration when lead brakes abruptly!)
    // for Pillar 3 Zone 3 strict emergency collision gate (TTC < 0.75 s).
    const double EffGapM = FMath::Max(0.0, GapArcM - 0.5 * HardBumperBufferM);
    const double EgoAcc = Ego.bHasFilteredAccel ? Ego.FilteredAccelMps2 : Ego.AccelMps2;
    const double RelAcc = FMath::Max(0.0, EgoAcc - LeadAcc);
    double KinTtcS = 99.0;
    if (RelAcc > 0.5)
    {
        const double Disc = ClosingMps * ClosingMps + 2.0 * RelAcc * EffGapM;
        const double T = (-ClosingMps + FMath::Sqrt(FMath::Max(0.0, Disc))) / RelAcc;
        if (T >= 0.0) KinTtcS = T;
    }
    else if (ClosingMps > 0.25)
    {
        KinTtcS = EffGapM / ClosingMps;
    }
    if (GapArcM < HardBumperBufferM * 0.92 && ClosingMps > -0.25)
    {
        KinTtcS = FMath::Min(KinTtcS, 0.50);
    }
    Out.DirectTtcS = KinTtcS;
    return Out;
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
                const FContinuousFollowOutput YieldOut = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *AheadCar, Ahead.InitialBumperGapArcM, HardBuf,
                    FMath::Abs(Input.UpcomingSignedCurvInvM), 0.75, 0.65,
                    Field.Wake.TotalDownforceScale, Field.Wake.DraftFactor,
                    Input.DriverDNA.RacecraftBoldness, true, Input.TrackPreview, C0, false);
                if (YieldOut.SpeedEnvelopeMps > 0.0
                    && (InOutPlan.SpeedCapMps <= 0.0 || YieldOut.SpeedEnvelopeMps < InOutPlan.SpeedCapMps))
                {
                    InOutPlan.SpeedCapMps = YieldOut.SpeedEnvelopeMps;
                    InOutPlan.FollowAccelCmdMps2 = YieldOut.AccelCmdMps2;
                    InOutPlan.FollowLaneWeight = 1.0;
                    InOutPlan.InlineTtcS = FMath::Min(YieldOut.DirectTtcS, Ahead.MinTtcS);
                    InOutPlan.InlineBumperGapM = Ahead.InitialBumperGapArcM;
                    InOutPlan.bHasContinuousFollow = true;
                    InOutPlan.bHasLongitudinalLead = true;
                    InOutPlan.LeadAccelMps2 = YieldOut.LeadAccelLpfMps2;
                    InOutPlan.GapErrorM = YieldOut.GapErrorM;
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

    // Pillar 4 (Item 224) + Item 228: NEVER clamp the car's own already-validated TUMFTM racing line
    // (TargetTrackLatM == PlannedLineLatM) in Free Air (Clear & !bActive) or on-line Drafting/Yielding
    // when no FIA rule moved the car off-line; clamp all off-line racecraft maneuvers to edge-relative SafeHalfW.
    const bool bOnPlannedRacingLine = FMath::IsNearlyEqual(InOutPlan.TargetTrackLatM, Input.PlannedLineLatM, 1.e-6)
        && (InOutPlan.FiaFlags == 0);
    if (!bOnPlannedRacingLine)
    {
        InOutPlan.TargetTrackLatM = FMath::Clamp(InOutPlan.TargetTrackLatM, -SafeHalfW, SafeHalfW);
    }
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
    Mem.FollowStateHoldS = FMath::Max(0.0, Mem.FollowStateHoldS - SafeDt);

    // Pillar 1: Predictive corner-entry anticipation & severity for the 2-3 m corner-entry flow buffer.
    // Keep approach window compact (10..55 m before entry) so straight slipstream runs (60..200 m)
    // stay right on the lead gearbox for authentic O1/O2/O5 overtaking!
    const double EntryApproachWindowW = (C0 && C0->DistToExitM > 12.0)
        ? (1.0 - SmoothStepRange(10.0, 55.0, C0->DistToEntryM)) : 0.0;
    const double EntrySpeedDropW = C0
        ? SmoothStepRange(6.0, 24.0, Ego.SpeedMps - C0->MinApexSpeedMps) : 0.0;
    const double CornerApproachWeight = EntryApproachWindowW * EntrySpeedDropW;
    const double CornerSeverity = FMath::Clamp(
        FMath::Max(
            SmoothStepRange(0.0030, 0.0150, FMath::Max(Input.NearCurvAbs, Input.MidCurvAbs)),
            EntryApproachWindowW * SmoothStepRange(8.0, 28.0, Ego.SpeedMps - (C0 ? C0->MinApexSpeedMps : Ego.SpeedMps))),
        0.0, 1.0);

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
    // PRIORITY 0: STANDING-START LAUNCH CORRIDOR (100% preserved for FIA grids,
    // upgraded with Pillar 4 side-overlap guard preventing t = 6.17 s merge rub!)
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
        bool bLaunchShiftedByNeighbor = false;

        // Pillar 4: Check ALL overlapped / near-overlapped side neighbors BEFORE blending laterally across
        // the grid so right-column cars never build leftward lateral inertia into an adjacent left-column car
        // (window = CombHalfLen + 2.2 m = 6.8 m: protects adjacent overlaps like t=6.17 s C1<->C2 without
        // falsely blocking full 8.0 m staggered grid rows ahead!).
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            const double CombHalfLen = Ego.HalfLengthM + Nb.HalfLengthM;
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

        double SpeedCapMps = 0.0;
        double FollowAccelCmd = 0.0;
        double FollowLaneW = 0.0;
        double InlineTtc = 99.0;
        double InlineGap = 999.0;
        bool bHasLead = false;
        bool bHasContFollow = false;
        double LeadAccel = 0.0;
        double GapErr = 0.0;
        int32 OppIdx = INDEX_NONE;
        // Check BOTH ClosestAhead and ClosestInlineAhead in the launch corridor so a staggered adjacent-column
        // car (e.g. C5 on right) NEVER masks a braking car directly ahead in Ego's own column (e.g. C4 on left)!
        auto CheckLaunchAhead = [&](const FCarKinematicInput* CandCar, const FNeighborPrediction* CandPred)
        {
            if (!CandCar || !CandPred) return;
            const double CandGapM = CandPred->InitialBumperGapM;
            const double CandGapArcM = CandPred->InitialBumperGapArcM;
            const double AbsDn = FMath::Abs(CandCar->LateralM - Ego.LateralM);
            const double CombinedW = Ego.HalfWidthM + CandCar->HalfWidthM;
            const double ClosingMps = Ego.SpeedMps - CandCar->SpeedMps;
            const double AheadAccLpf = CandPred->FilteredAccelMps2;
            const bool bLeadBrakingLaunch = (AheadAccLpf < -0.6);
            const bool bLeadCoastingCloseSameLane = (AheadAccLpf < -0.15 || ClosingMps > 0.65)
                && (AbsDn < CombinedW + 1.45) && (CandGapM < 12.0);
            const double WideGridBrakeMargin = (FMath::Abs(Input.GridLateralOffsetM) > 2.4) ? 4.20 : 2.20;
            const double InlineThresh = CombinedW
                + (bLeadBrakingLaunch ? WideGridBrakeMargin : 0.70);
            const double LaunchGuardM = bLeadBrakingLaunch ? 38.0 : 16.0;

            // Pause diagonal lateral merge toward a close braking/slowing car ahead.
            if ((bLeadBrakingLaunch || bLeadCoastingCloseSameLane) && CandGapM < 18.0
                && ((DesiredLat - Ego.LateralM) * (CandCar->LateralM - Ego.LateralM) > 0.0))
            {
                DesiredLat = Ego.LateralM;
            }

            if ((AbsDn < InlineThresh || bLeadCoastingCloseSameLane)
                && (CandGapM < HardBumperBufferM + 1.5 || bLeadBrakingLaunch || bLeadCoastingCloseSameLane || (ClosingMps > 0.4 && CandGapM < LaunchGuardM))
                && CandGapM < LaunchGuardM)
            {
                const FContinuousFollowOutput LaunchFollow = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *CandCar, CandGapArcM, HardBumperBufferM,
                    AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                    DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness,
                    bLeadBrakingLaunch || bLeadCoastingCloseSameLane, Input.TrackPreview, C0, true);
                double CandLaneW = 1.0 - SmoothStepRange(InlineThresh - 0.55, InlineThresh + 0.35, AbsDn);
                if (bLeadBrakingLaunch || bLeadCoastingCloseSameLane)
                {
                    CandLaneW = FMath::Max(CandLaneW, 0.90);
                }
                if (!bHasContFollow || LaunchFollow.SpeedEnvelopeMps < SpeedCapMps)
                {
                    SpeedCapMps = LaunchFollow.SpeedEnvelopeMps;
                }
                if (!bHasContFollow || LaunchFollow.AccelCmdMps2 < FollowAccelCmd)
                {
                    FollowAccelCmd = LaunchFollow.AccelCmdMps2;
                    LeadAccel = LaunchFollow.LeadAccelLpfMps2;
                    GapErr = LaunchFollow.GapErrorM;
                    OppIdx = CandCar->CarIndex;
                }
                FollowLaneW = FMath::Max(FollowLaneW, CandLaneW);
                InlineTtc = FMath::Min(InlineTtc, FMath::Min(LaunchFollow.DirectTtcS, CandPred->MinTtcS));
                InlineGap = FMath::Min(InlineGap, CandGapArcM);
                bHasLead = true;
                bHasContFollow = true;
            }
        };
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapArcM <= 0.25 || Nb.InitialBumperGapM >= 38.0) continue;
            if (const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex))
            {
                CheckLaunchAhead(AheadCar, &Nb);
            }
        }
        Plan.Maneuver = bHasLead ? EManeuverType::Drafting : EManeuverType::Clear;
        // Allow unimpeded Pole/Free-Air cars to finish blending cleanly onto PlannedLineLatM (e.g. -4.84 m
        // on Spa) without clipping at -SafeHalfW (-4.15 m) and causing an exit jump at stn=130 m!
        const double LaunchLatBound = bLaunchShiftedByNeighbor
            ? SafeHalfW : FMath::Max(SafeHalfW, FMath::Abs(Input.PlannedLineLatM));
        Plan.TargetTrackLatM = FMath::Clamp(DesiredLat, -LaunchLatBound, LaunchLatBound);
        // Pillar 1 (Item 250): Run Priority 0 Launch Corridor in track-centerline coordinates
        // to eliminate both the 0..3.1 s cold-start relative-offset slew drag/snap-back (RC-1)
        // and curved-straight LookIdx PlanOff drift on sweeping S/F straights such as Spa (RC-3).
        Plan.bUseTrackCenterlineLat = true;
        Plan.BlendRateMps = 3.0;
        Plan.SpeedCapMps = SpeedCapMps;
        Plan.FollowAccelCmdMps2 = FollowAccelCmd;
        Plan.FollowLaneWeight = FollowLaneW;
        Plan.InlineTtcS = InlineTtc;
        Plan.InlineBumperGapM = InlineGap;
        Plan.LeadAccelMps2 = LeadAccel;
        Plan.GapErrorM = GapErr;
        Plan.PrimaryOpponentIndex = OppIdx;
        Plan.bHasLongitudinalLead = bHasLead;
        Plan.bHasContinuousFollow = bHasContFollow;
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

            // Edge-relative corner corridor margin (replaces legacy 3.60 / 4.45 m centerline ceilings).
            constexpr double SideBySideCornerBufferM = 0.20; // [Tuned] m
            const double CornerSafeBound = (AbsUpcomingKSide > 0.0055)
                ? FMath::Max(1.5, SafeHalfW - SideBySideCornerBufferM) : SafeHalfW;
            const double ClampedDesiredLat = FMath::Clamp(DesiredTrackLat, -CornerSafeBound, CornerSafeBound);
            const double AchievableLatClear = FMath::Abs(ClampedDesiredLat - ClosestSide->LateralM);
            const bool bTrackEdgePinch = AchievableLatClear < (SideCombinedHalfW + 0.55);
            const bool bEgoTrailingOrTie = (SideDs > 0.12)
                || (FMath::Abs(SideDs) <= 0.12 && Ego.CarIndex > ClosestSide->CarIndex);

            // Hairpin etiquette protocol (eliminates tight-apex squeezes like Spa Lap 1 La Source & Silverstone Village/Loop):
            // Pillar 4: Gate bTightHairpinEntryYield strictly on actual lateral door proximity (AbsDnSide < W_comb + 1.40 m)
            // so a car with > 3.5 m clear lateral space never receives a phantom -24 km/h mid-hairpin yield slam!
            const bool bVeryTightHairpin = C0 && C0->bIsHairpinOrChicane && (C0->MinApexSpeedMps < 25.0);
            const bool bTightHairpinEntryYield = Horizon.bTightHairpinAhead
                && C0 && (C0->MinApexSpeedMps < 27.5)
                && (C0->DistToApexM <= 95.0)
                && bEgoTrailingOrTie
                && (bLap1HairpinSurvival
                    || (AbsDnSide < SideCombinedHalfW + 0.58)
                    || (bVeryTightHairpin && SideDs > 1.55 && AbsDnSide < SideCombinedHalfW + 1.40));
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
                SqueezeYieldCapMps = FMath::Max(bLap1T1PackFunnel ? 13.5 : 8.0, ClosestSide->SpeedMps - 2.6);
                bTriggered3WideLift = true;
            }
            else if ((bTrackEdgePinch && SideDs > -0.60) || bTightHairpinEntryYield || bLap1Corner2WideYield || bTightHairpinDoorSqueeze
                || bCornerDoorProximityYield || bLap1T1BrakingSqueeze || bHighSpeedSweeperSideYield)
            {
                const double YieldDropMps = bHighSpeedSweeperSideYield ? 2.4
                    : (bLap1T1BrakingSqueeze ? 1.5 : (bVeryTightHairpin ? 1.6 : 1.2));
                SqueezeYieldCapMps = FMath::Max(bLap1T1PackFunnel ? 13.5 : 8.0, ClosestSide->SpeedMps - YieldDropMps);
            }
        }

        // Anti-rear-end guard against EVERY car ahead in Ego's lane in the 360-degree spatial field
        // using Pillar 2 continuous IDM/MPC follower (zero step snaps!).
        double SpeedCapMps = SqueezeYieldCapMps;
        double FollowAccelCmd = 100.0;
        double FollowLaneW = 0.0;
        double InlineTtc = 99.0;
        double InlineGap = 999.0;
        bool bHasLead = (SqueezeYieldCapMps > 0.0 && SideDs > 0.0);
        bool bHasContFollow = false;
        const double SideAccLpf = SidePred ? SidePred->FilteredAccelMps2 : ClosestSide->AccelMps2;
        double LeadAccel = bHasLead ? SideAccLpf : 0.0;
        double GapErr = bHasLead ? -1.0 : 0.0;
        if (SqueezeYieldCapMps > 0.0)
        {
            // Pillar 4: Smooth proportional yield tracking (never compound SideAccLpf - 3.2 m/s^2 across
            // 8 grid cars into a Lap 1 T1 standstill!). Once Ego <= SqueezeYieldCapMps, release brake cleanly.
            const double SideYieldRefAcc = FMath::Clamp(SideAccLpf * 0.55, -7.0, 0.0);
            FollowAccelCmd = SideYieldRefAcc + 1.45 * (SqueezeYieldCapMps - Ego.SpeedMps);
            FollowLaneW = 1.0;
            bHasContFollow = true;
        }

        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= 34.0) continue;
            const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
            if (!AheadCar) continue;

            const double DnAhead = FMath::Abs(AheadCar->LateralM - Ego.LateralM);
            const double AheadCombW = Ego.HalfWidthM + AheadCar->HalfWidthM;
            const double GapArcM = Nb.InitialBumperGapArcM;

            if (AheadCar->CarIndex == ClosestSide->CarIndex)
            {
                // Only engage longitudinal rear-end following against a staggered car if its rear bumper
                // is ACTUALLY ahead of Ego's front bumper (GapArcM > 0.25 m) — NEVER treat a car alongside
                // Ego's doors (GapArcM < 0) as an inline rear-end penetration!
                const bool bLeadBrakingStagger = Nb.FilteredAccelMps2 < -1.0;
                const double StaggerLatMargin = (bLeadBrakingStagger && bLap1HairpinSurvival)
                    ? 1.10 : (bLeadBrakingStagger ? 0.55 : 0.35);
                if (GapArcM > 0.25 && AbsDnSide < SideCombinedHalfW + StaggerLatMargin && GapArcM < (bLeadBrakingStagger ? 18.0 : 12.0))
                {
                    const FContinuousFollowOutput SideFollow = ManeuverDetail::ComputeContinuousFollower(
                        Ego, *AheadCar, GapArcM, HardBumperBufferM, AbsUpcomingKSide,
                        CornerApproachWeight, CornerSeverity, DirtyAirDownforceScale, ComputedAeroDraft,
                        Input.DriverDNA.RacecraftBoldness, bLap1HairpinSurvival, Input.TrackPreview, C0, bLap1T1PackFunnel);
                    if (SpeedCapMps <= 0.0 || SideFollow.SpeedEnvelopeMps < SpeedCapMps)
                    {
                        SpeedCapMps = SideFollow.SpeedEnvelopeMps;
                    }
                    if (!bHasContFollow || SideFollow.AccelCmdMps2 < FollowAccelCmd)
                    {
                        FollowAccelCmd = SideFollow.AccelCmdMps2;
                        LeadAccel = SideFollow.LeadAccelLpfMps2;
                        GapErr = SideFollow.GapErrorM;
                    }
                    FollowLaneW = FMath::Max(FollowLaneW, 1.0 - SmoothStepRange(SideCombinedHalfW + 0.10, SideCombinedHalfW + StaggerLatMargin + 0.35, AbsDnSide));
                    InlineTtc = FMath::Min(InlineTtc, FMath::Min(SideFollow.DirectTtcS, Nb.MinTtcS));
                    InlineGap = FMath::Min(InlineGap, GapArcM);
                    bHasLead = true;
                    bHasContFollow = true;
                }
                continue;
            }

            if (GapArcM <= 0.25) continue;
            const double MultiPackLatPad = bLap1HairpinSurvival ? 1.00 : 0.65;
            const double DirectAheadW = 1.0 - SmoothStepRange(AheadCombW + 0.25, AheadCombW + MultiPackLatPad + 0.45, DnAhead);
            const double TtcAheadW = 1.0 - SmoothStepRange(1.20, 2.20, Nb.MinTtcS);
            const double PackAheadW = FMath::Max(DirectAheadW, TtcAheadW);
            if (PackAheadW > 0.05)
            {
                const FContinuousFollowOutput PackFollow = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *AheadCar, GapArcM, HardBumperBufferM, AbsUpcomingKSide,
                    CornerApproachWeight, CornerSeverity, DirtyAirDownforceScale, ComputedAeroDraft,
                    Input.DriverDNA.RacecraftBoldness, bLap1HairpinSurvival, Input.TrackPreview, C0, bLap1T1PackFunnel);
                if (SpeedCapMps <= 0.0 || PackFollow.SpeedEnvelopeMps < SpeedCapMps)
                {
                    SpeedCapMps = PackFollow.SpeedEnvelopeMps;
                }
                if (!bHasContFollow || PackFollow.AccelCmdMps2 < FollowAccelCmd)
                {
                    FollowAccelCmd = PackFollow.AccelCmdMps2;
                    LeadAccel = PackFollow.LeadAccelLpfMps2;
                    GapErr = PackFollow.GapErrorM;
                }
                FollowLaneW = FMath::Max(FollowLaneW, PackAheadW);
                InlineTtc = FMath::Min(InlineTtc, FMath::Min(PackFollow.DirectTtcS, Nb.MinTtcS));
                InlineGap = FMath::Min(InlineGap, GapArcM);
                bHasLead = true;
                bHasContFollow = true;
            }
        }

        if (Mem.TargetCarIndex == ClosestSide->CarIndex || Mem.ChosenPassSign == 0)
        {
            Mem.TargetCarIndex = ClosestSide->CarIndex;
            Mem.ChosenPassSign = (Ego.LateralM >= ClosestSide->LateralM) ? +1 : -1;
            Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.5);
        }

        const double SideCornerBound = SafeHalfW;
        Plan.Maneuver = bTriggered3WideLift ? EManeuverType::StrategicYield : EManeuverType::SustainedSideBySide;
        Plan.LaneSlot = AssignedSlot;
        Plan.TargetTrackLatM = FMath::Clamp(DesiredTrackLat, -SideCornerBound, SideCornerBound);
        Plan.BlendRateMps = 4.0;
        Plan.SpeedCapMps = SpeedCapMps;
        Plan.FollowAccelCmdMps2 = bHasContFollow ? FollowAccelCmd : 0.0;
        Plan.FollowLaneWeight = bHasContFollow ? FollowLaneW : 0.0;
        Plan.InlineTtcS = InlineTtc;
        Plan.InlineBumperGapM = InlineGap;
        Plan.LeadAccelMps2 = LeadAccel;
        Plan.GapErrorM = GapErr;
        Plan.PrimaryOpponentIndex = ClosestSide->CarIndex;
        Plan.bUseTrackCenterlineLat = true;
        Plan.bSideBySide = true;
        Plan.bHasLongitudinalLead = bHasLead;
        Plan.bHasContinuousFollow = bHasContFollow;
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
        // Pillar 1: Use LPF lead-car acceleration and curved-corridor arc-length gap throughout Priority 2!
        const double AheadAccelClamped = FMath::Clamp(AheadPred->FilteredAccelMps2, -16.0, 10.0);
        const double AheadGapArcM = AheadPred->InitialBumperGapArcM;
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
                        constexpr double OutsideSweepCornerBufferM = 0.35; // [Tuned] m
                        const double OutsideCornerBound = (Input.MidCurvAbs > 0.0055)
                            ? FMath::Max(1.5, SafeHalfW - OutsideSweepCornerBufferM) : SafeHalfW;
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
                        // Entry phase (DistToApexM > 16 m): stay cleanly inside edge-relative legal corridor
                        // so a switchback setup NEVER washes wide past the white line.
                        // Exit phase (DistToApexM <= 16 m): dive underneath onto the inside exit corridor!
                        constexpr double SwitchbackEdgeBufferM = 0.25; // [Tuned] m
                        const bool bSwitchbackExitPhase = (DistToApexM <= 16.0);
                        const double CutbackBound = FMath::Max(1.5, SafeHalfW - SwitchbackEdgeBufferM);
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

        // Pillar 1+2: Smooth C^1 lateral inline relevance weight w_lane in [0, 1] & continuous IDM/MPC follower
        // (eliminating binary bStillInline / ComputeInlineBrakingCap 0 <-> cap square-wave snaps!).
        const double InlineClearInnerM = CombinedHalfW + (PassSign != 0 ? (RequiredParallelDoorM - 0.30) : 0.35);
        const double InlineClearOuterM = CombinedHalfW + (PassSign != 0 ? (RequiredParallelDoorM + 0.65) : 1.55);
        const double DirectLaneW = 1.0 - SmoothStepRange(InlineClearInnerM, InlineClearOuterM, AbsDn);
        const double TtcConvW = 1.0 - SmoothStepRange(1.25, 2.55, AheadPred->MinTtcS);
        const double BrakeOverlapW = AheadPred->bPredictedOverlap
            ? (SmoothStepRange(5.0, 10.5, -AheadAccelClamped) * (1.0 - SmoothStepRange(0.5, 2.4, AheadPred->MinLatClearanceM)))
            : 0.0;
        const double FunnelConvW = ((bLap1HairpinSurvival || bLap1T1PackFunnel) && AheadGapArcM > 0.25)
            ? ((1.0 - SmoothStepRange(3.8, 7.2, AbsDn))
                * FMath::Max(SmoothStepRange(0.25, 1.5, -AheadAccelClamped), 1.0 - SmoothStepRange(5.0, 12.0, AheadGapArcM)))
            : 0.0;
        const double RawLaneW = bParallelPassEstablished
            ? 0.0 : FMath::Clamp(FMath::Max(FMath::Max(DirectLaneW, TtcConvW), FMath::Max(BrakeOverlapW, FunnelConvW)), 0.0, 1.0);

        const double FollowHorizonM = FMath::Clamp(0.68 * Ego.SpeedMps, 34.0, 64.0)
            + 8.0 * SmoothStepRange(0.20, 0.60, ComputedAeroDraft);
        const double RangeFadeW = 1.0 - SmoothStepRange(FollowHorizonM - 12.0, FollowHorizonM, AheadGapArcM);
        double LaneWeight = RawLaneW * RangeFadeW;

        double SpeedCapMps = 0.0;
        double FollowAccelCmd = 100.0;
        double FollowGapErr = AheadGapArcM - DesiredFollowGapM;
        double InlineTtc = 99.0;
        double InlineGap = 999.0;
        double FollowLeadAcc = AheadAccelClamped;
        bool bHasContFollow = false;

        if (LaneWeight > 0.01)
        {
            const double EffBufferM = HardBumperBufferM + (bLap1T1PackFunnel ? 0.25 : 0.0);
            const FContinuousFollowOutput MainFollow = ManeuverDetail::ComputeContinuousFollower(
                Ego, *ClosestAhead, AheadGapArcM, EffBufferM,
                AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness,
                bLap1HairpinSurvival || bLap1T1PackFunnel, Input.TrackPreview, C0, bLap1T1PackFunnel);
            // Smoothly relax speed envelope as LaneWeight -> 0 so handoff to free-air/passing is strictly C^1!
            const double RelaxBoostMps = 45.0 * (1.0 - LaneWeight) * (1.0 - LaneWeight);
            SpeedCapMps = MainFollow.SpeedEnvelopeMps + RelaxBoostMps;
            FollowAccelCmd = MainFollow.AccelCmdMps2;
            FollowGapErr = MainFollow.GapErrorM;
            InlineTtc = FMath::Min(MainFollow.DirectTtcS, AheadPred->MinTtcS);
            InlineGap = AheadGapArcM;
            FollowLeadAcc = MainFollow.LeadAccelLpfMps2;
            bHasContFollow = true;
        }

        // Over-Under Cutback entry setup speed modulation: gently avoid running into the defender's
        // tight inside apex so Ego can pivot underneath cleanly on exit!
        if (bUseCutbackSetupSpeed && AheadGapArcM < 7.0)
        {
            const double SetupCap = FMath::Max(8.0, ClosestAhead->SpeedMps + 1.4);
            const double SetupAcc = AheadAccelClamped + 1.4 * (SetupCap - Ego.SpeedMps);
            if (!bHasContFollow || SetupCap < SpeedCapMps)
            {
                SpeedCapMps = SetupCap;
            }
            if (!bHasContFollow || SetupAcc < FollowAccelCmd)
            {
                FollowAccelCmd = SetupAcc;
                LaneWeight = FMath::Max(LaneWeight, 0.85);
                bHasContFollow = true;
            }
        }

        // Multi-car pack anti-rear-end guard against ClosestInlineAhead (continuous!).
        if (ClosestInlineAhead && InlineAheadPred && InlineAheadPred->InitialBumperGapArcM < 38.0)
        {
            const FContinuousFollowOutput InlineFollow = ManeuverDetail::ComputeContinuousFollower(
                Ego, *ClosestInlineAhead, InlineAheadPred->InitialBumperGapArcM, HardBumperBufferM,
                AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness,
                bLap1HairpinSurvival || bLap1T1PackFunnel, Input.TrackPreview, C0, bLap1T1PackFunnel);
            const double InRangeW = 1.0 - SmoothStepRange(28.0, 38.0, InlineAheadPred->InitialBumperGapArcM);
            if (InRangeW > 0.05)
            {
                if (!bHasContFollow || InlineFollow.SpeedEnvelopeMps < SpeedCapMps)
                {
                    SpeedCapMps = InlineFollow.SpeedEnvelopeMps;
                }
                if (!bHasContFollow || InlineFollow.AccelCmdMps2 < FollowAccelCmd)
                {
                    FollowAccelCmd = InlineFollow.AccelCmdMps2;
                    FollowGapErr = InlineFollow.GapErrorM;
                    FollowLeadAcc = InlineFollow.LeadAccelLpfMps2;
                }
                LaneWeight = FMath::Max(LaneWeight, InRangeW);
                InlineTtc = FMath::Min(InlineTtc, FMath::Min(InlineFollow.DirectTtcS, InlineAheadPred->MinTtcS));
                InlineGap = FMath::Min(InlineGap, InlineAheadPred->InitialBumperGapArcM);
                bHasContFollow = true;
            }
        }

        if (PassSign != 0 && BestOffPlay != EManeuverType::Clear)
        {
            constexpr double PassCornerEdgeBufferM = 0.20; // [Tuned] m
            const double MaxPassK = FMath::Max(Input.MidCurvAbs, Input.NearCurvAbs);
            const double PassCornerBound = (MaxPassK > 0.0055)
                ? FMath::Max(1.5, SafeHalfW - PassCornerEdgeBufferM) : SafeHalfW;
            const double PassTrackLat = FMath::Clamp(BestTargetLat, -PassCornerBound, PassCornerBound);
            // Ensure NO 3rd car ahead in our chosen passing lane is close & braking!
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestAhead->CarIndex || Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapArcM <= 0.25 || Nb.InitialBumperGapArcM >= 36.0) continue;
                const FCarKinematicInput* OtherAhead = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
                if (!OtherAhead) continue;
                const double CombW = Ego.HalfWidthM + OtherAhead->HalfWidthM;
                const double DnToPassLane = FMath::Abs(OtherAhead->LateralM - PassTrackLat);
                const double DnToEgo = FMath::Abs(OtherAhead->LateralM - Ego.LateralM);
                const double PassLaneW = FMath::Max(
                    1.0 - SmoothStepRange(CombW + 0.25, CombW + 1.05, DnToPassLane),
                    1.0 - SmoothStepRange(CombW + 0.15, CombW + 0.95, DnToEgo));
                if (PassLaneW > 0.10)
                {
                    const FContinuousFollowOutput OtherFollow = ManeuverDetail::ComputeContinuousFollower(
                        Ego, *OtherAhead, Nb.InitialBumperGapArcM, HardBumperBufferM,
                        AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                        DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness, false,
                        Input.TrackPreview, C0, false);
                    if (!bHasContFollow || OtherFollow.SpeedEnvelopeMps < SpeedCapMps)
                    {
                        SpeedCapMps = OtherFollow.SpeedEnvelopeMps;
                    }
                    if (!bHasContFollow || OtherFollow.AccelCmdMps2 < FollowAccelCmd)
                    {
                        FollowAccelCmd = OtherFollow.AccelCmdMps2;
                        FollowLeadAcc = OtherFollow.LeadAccelLpfMps2;
                    }
                    LaneWeight = FMath::Max(LaneWeight, PassLaneW);
                    InlineTtc = FMath::Min(InlineTtc, FMath::Min(OtherFollow.DirectTtcS, Nb.MinTtcS));
                    InlineGap = FMath::Min(InlineGap, Nb.InitialBumperGapArcM);
                    bHasContFollow = true;
                }
            }

            Plan.Maneuver = BestOffPlay;
            Plan.LaneSlot = (PassSign == InsideSign) ? ELaneSlot::Inside : ELaneSlot::Outside;
            Plan.TargetTrackLatM = PassTrackLat;
            Plan.BlendRateMps = BestBlendRate;
            Plan.SpeedCapMps = bHasContFollow ? SpeedCapMps : 0.0;
            Plan.FollowAccelCmdMps2 = bHasContFollow ? FollowAccelCmd : 0.0;
            Plan.FollowLaneWeight = bHasContFollow ? LaneWeight : 0.0;
            Plan.InlineTtcS = InlineTtc;
            Plan.InlineBumperGapM = InlineGap;
            Plan.LeadAccelMps2 = FollowLeadAcc;
            Plan.GapErrorM = FollowGapErr;
            Plan.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            Plan.UtilityScore = BestUtility;
            Plan.bUseTrackCenterlineLat = (BestOffPlay != EManeuverType::DummyFeint);
            Plan.bHasLongitudinalLead = bHasContFollow;
            Plan.bHasContinuousFollow = bHasContFollow;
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
                Plan.SpeedCapMps = bHasContFollow ? SpeedCapMps : 0.0;
                Plan.FollowAccelCmdMps2 = bHasContFollow ? FollowAccelCmd : 0.0;
                Plan.FollowLaneWeight = bHasContFollow ? LaneWeight : 0.0;
                Plan.InlineTtcS = InlineTtc;
                Plan.InlineBumperGapM = InlineGap;
                Plan.LeadAccelMps2 = FollowLeadAcc;
                Plan.GapErrorM = FollowGapErr;
                Plan.PrimaryOpponentIndex = ClosestAhead->CarIndex;
                Plan.bHasLongitudinalLead = bHasContFollow;
                Plan.bHasContinuousFollow = bHasContFollow;
                Plan.bActive = true;
                return FinishPlan(Plan);
            }
        }

        // Slipstream Tow Tuck (while waiting for D_pullout on a long straight!) or continuous inline follow.
        // Pillar 2: Decouple maneuver label from binary SpeedCap > 0 using 0.40 s dwell hysteresis so
        // Drafting <-> StrategicYield NEVER chatters at 30 Hz!
        if (bHasContFollow || (RawLaneW > 0.15 && (AheadGapArcM < DesiredFollowGapM * 1.6 || Horizon.bStayInTowBeforePullOut)))
        {
            double FollowTargetLat = Input.PlannedLineLatM;
            double FollowBlendRate = 2.0;
            const bool bHardYieldDemand = bHasContFollow
                && ((FollowAccelCmd < -3.6 && Ego.SpeedMps > SpeedCapMps - 0.5)
                    || (AheadGapArcM < HardBumperBufferM + 0.90));
            const bool bCalmFollowDemand = !bHasContFollow
                || (FollowAccelCmd > -1.8 && AheadGapArcM > HardBumperBufferM + 2.2);

            if (bHardYieldDemand && !Mem.bWasYielding)
            {
                Mem.bWasYielding = true;
                Mem.FollowStateHoldS = 0.40;
            }
            else if (bCalmFollowDemand && Mem.bWasYielding && Mem.FollowStateHoldS <= 0.0)
            {
                Mem.bWasYielding = false;
                Mem.FollowStateHoldS = 0.40;
            }

            if (Horizon.bStayInTowBeforePullOut && !Mem.bWasYielding && !bAheadBraking && Input.NearCurvAbs < 0.0025)
            {
                // Tuck cleanly behind lead car's wake core to maximize +4-8 km/h tow before D_pullout.
                FollowTargetLat = FMath::Clamp(ClosestAhead->LateralM, -SafeHalfW, SafeHalfW);
                FollowBlendRate = 1.8;
            }
            Plan.Maneuver = Mem.bWasYielding ? EManeuverType::StrategicYield : EManeuverType::Drafting;
            Plan.TargetTrackLatM = FollowTargetLat;
            Plan.BlendRateMps = FollowBlendRate;
            Plan.SpeedCapMps = bHasContFollow ? SpeedCapMps : 0.0;
            Plan.FollowAccelCmdMps2 = bHasContFollow ? FollowAccelCmd : 0.0;
            Plan.FollowLaneWeight = bHasContFollow ? LaneWeight : 0.0;
            Plan.InlineTtcS = InlineTtc;
            Plan.InlineBumperGapM = InlineGap;
            Plan.LeadAccelMps2 = FollowLeadAcc;
            Plan.GapErrorM = FollowGapErr;
            Plan.PrimaryOpponentIndex = ClosestAhead->CarIndex;
            Plan.bHasLongitudinalLead = bHasContFollow;
            Plan.bHasContinuousFollow = bHasContFollow;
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
        constexpr double ExitProtectEdgeBufferM = 0.25; // [Tuned] m
        const double CornerProtectBound = FMath::Max(1.5, SafeHalfW - ExitProtectEdgeBufferM);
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

                constexpr double DefenseEdgeBufferM = 0.15; // [Tuned] m
                const double DefBound = FMath::Max(1.5, SafeHalfW - DefenseEdgeBufferM);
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
