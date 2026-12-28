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

    // Named SI control-theory constants for station-anticipated string-stable longitudinal pack following
    // (Item 268 + Item 327 AI 4.1 Wave 2). Eliminates false UnexpStopW panic waves, triple brake-pumping,
    // and Chapel/Esses pack taps while preserving C^1-continuous 3-zone feel.
    namespace FollowControlCal
    {
        // [Control-Theory] m: straight-line slipstream bumper clearance above HardBumperBufferM.
        inline constexpr double StraightGapBasePadM = 0.35;
        // [Control-Theory] m: compact Lap 1 pack-start corner flow buffer preventing accordion blowout.
        inline constexpr double CompactStartFlowBufferM = 0.60;
        // [Control-Theory] m: right-sized corner-entry flow buffer range [low .. high severity].
        inline constexpr double CornerFlowBufferMinM = 0.80;
        inline constexpr double CornerFlowBufferMaxM = 1.40;
        // [Control-Theory] s: H_inf string-stable constant-time-headway range h_DNA by difficulty (P1-05):
        // High [0.11, 0.17] s (unchanged) -> Med [0.22, 0.28] s -> Low [0.35, 0.45] s.
        inline constexpr double TimeHeadwayBoldS = 0.11;
        inline constexpr double TimeHeadwayCautiousS = 0.17;
        inline constexpr double TimeHeadwayMedBoldS = 0.22;
        inline constexpr double TimeHeadwayMedCautiousS = 0.28;
        inline constexpr double TimeHeadwayLowBoldS = 0.35;
        inline constexpr double TimeHeadwayLowCautiousS = 0.45;
        // [Control-Theory] s^2/m: unexpected-braking gap padding gain (zero during normal planned corner braking).
        inline constexpr double UnexpBrakeGapGainCompact = 0.04;
        inline constexpr double UnexpBrakeGapGainNormal = 0.08;
        // [Control-Theory] m & s: station-anticipated lead braking horizon [-DeltaSBackTol, +DeltaSTol] (Item 327 Wave 2).
        // Forward horizon absorbs AI DNA / Human early braking; backward trail horizon absorbs LPF/hydraulic
        // brake-release lag at apex and late-braker trail-braking without masking genuine straight-line brake checks.
        inline constexpr double AiLeadBrakeHorizonMinM = 18.0;
        inline constexpr double AiLeadBrakeHorizonTimeS = 0.35;
        inline constexpr double AiLeadBrakeTrailMinM = 10.0;
        inline constexpr double AiLeadBrakeTrailTimeS = 0.20;
        inline constexpr double HumanLeadBrakeHorizonMinM = 28.0;
        inline constexpr double HumanLeadBrakeHorizonTimeS = 0.55;
        inline constexpr double HumanLeadBrakeTrailMinM = 14.0;
        inline constexpr double HumanLeadBrakeTrailTimeS = 0.28;
        inline constexpr int32 LeadBrakeHorizonSamples = 6;
        inline constexpr int32 LeadBrakeTrailSamples = 3;
        // [Control-Theory] dimensionless fraction of LeadApexFloorMps below which a crawling/stalled lead car
        // inside a braking zone loses planned-braking credit.
        inline constexpr double LeadCrawlFloorFracInner = 0.35;
        inline constexpr double LeadCrawlFloorFracOuter = 0.65;
        // [Control-Theory] dimensionless & m/s: smooth non-zero VFloor stall threshold (Item 327 Wave 2).
        // VFloor stays smoothly above 0 while Ahead moves normally (>= 0.55 * V_apex_lead), dropping toward
        // max(0, V_lead - 2.0) ONLY when Ahead is genuinely stalled/crawling (< 0.55 * V_apex_lead).
        inline constexpr double LeadStallSpeedFrac = 0.55;
        inline constexpr double LeadStallBlendMarginFrac = 0.15;
        inline constexpr double LeadStallSafetyDropMps = 2.0;
        inline constexpr double UnexpFloorTrimMaxFrac = 0.35;
        // [Control-Theory] m/s^2: unexpected deceleration band over which UnexpStopW ramps smoothly [0..1].
        inline constexpr double UnexpStopFloorInnerMps2 = 2.5;
        inline constexpr double UnexpStopFloorOuterMps2 = 8.0;
        // [Control-Theory] m: tightly localized proximity window [DesiredGapM + 2.0 .. +8.0 m] for
        // unexpected-deceleration feedforward so distant straight-line trailers do not mirror upstream braking.
        inline constexpr double FfProxNegInnerPadM = 2.0;
        inline constexpr double FfProxNegOuterPadM = 8.0;
        // [Control-Theory] dimensionless: keep full positive corner-exit acceleration feedforward (1.0).
        inline constexpr double FfProxPosGain = 1.0;
        // [Control-Theory] m and m/s: straight-line & flat-out sweeper surplus-gap + kinematic headroom gate
        // preventing premature mechanical braking when Ego has ample gap and V_ego < V_kin - 1.5 m/s.
        inline constexpr double NoEarlyBrakeGapInnerM = 1.0;
        inline constexpr double NoEarlyBrakeGapOuterM = 2.0;
        inline constexpr double NoEarlyBrakeHeadroomInnerMps = 0.75;
        inline constexpr double NoEarlyBrakeHeadroomOuterMps = 1.50;
        // [Control-Theory] m/s^2, m^-1 & m: flat-out sweeper (Eau Rouge, 130R, Blanchimont) protection constants.
        inline constexpr double FlatOutAccelThreshMps2 = -1.0;
        inline constexpr double FlatOutAccelMinMps2 = -2.2;
        inline constexpr double FlatOutMaxCurvInnerInvM = 0.0065;
        inline constexpr double FlatOutMaxCurvOuterInvM = 0.0110;
        inline constexpr double FlatOutNoBrakeInnerPadM = 2.0;
        inline constexpr double FlatOutNoBrakeOuterPadM = 3.0;
        // [Physical] m/s^2: GT3 straight-line lift-off aero + engine-braking coast deceleration
        // for Galilean-invariant moving-frame VKinCoast = V_lead + sqrt(2 * a_coast * g_safe).
        inline constexpr double StraightCoastDecelMps2 = 3.2;
        // [Physical] dimensionless: friction-circle corner braking fractions of vehicle-specific PeakBrakeDecelMps2.
        inline constexpr double TightCornerBrakeFrac = 0.56;
        inline constexpr double CornerBrakeFracLowK = 0.68;
        inline constexpr double CornerBrakeFracHighK = 0.52;
        // [Control-Theory] m^-1: curvature band below which track segment is treated as a straight for gating.
        inline constexpr double StraightCurvGateInnerInvM = 0.0020;
        inline constexpr double StraightCurvGateOuterInvM = 0.0055;
        // [Control-Theory] m/s: minimum physically realistic corner-apex floor on valid circuit plans (~21.6 km/h).
        inline constexpr double MinCircuitApexFloorMps = 6.0;
        // [Physics] dimensionless: feedforward trim weight for dirty-air downforce washout (Wave 1 Item 326).
        // TourAero::Evaluate() already applies full physical dirty-air downforce loss in the tire/suspension
        // solver; AI follower planning applies only a mild 35% feedforward anticipation trim to avoid double-counting.
        inline constexpr double DirtyAirFeedforwardWeight = 0.35;
        // [Physical] m: standing-start launch physical corridor margins above CombW (Wave 1 Item 326).
        // Keeps LaunchHold strictly inside ego's grid column (~2.55 m inline, decaying to 0 at ~2.85 m)
        // so cars never brake for the adjacent staggered grid column (|dn| ~ 3.5 m).
        inline constexpr double LaunchInlineCorridorMarginM = 0.55;
        inline constexpr double LaunchInlineFadeInnerMarginM = 0.15;
        inline constexpr double LaunchInlineFadeOuterMarginM = 0.85;
        inline constexpr double LaunchBrakeGuardDistM = 38.0;
        inline constexpr double LaunchCoastGuardDistM = 16.0;
        inline constexpr double LaunchCloseCoastDistM = 12.0;
        // [Physical] m & dimensionless: Lap 1 hairpin funnel two-tier corridor constants (Item 329 Wave 4).
        // Inline corridor (AbsDn < CombW + 1.15 m) uses full collision-avoidance follower; adjacent
        // staggered grid column (CombW + 0.35 m .. 5.8 m) uses a smooth pace-matching funnel cap floored
        // at >= 78% of hairpin apex speed so 8 staggered cars brake cleanly into Spa La Source with
        // ZERO contacts AND ZERO 31-33 kph accordion stall (minVRatio >= 0.72)!
        inline constexpr double HairpinFunnelInlineInnerPadM = 0.25;  // m: CombW + 0.25 (~2.25 m)
        inline constexpr double HairpinFunnelInlineOuterPadM = 1.15;  // m: CombW + 1.15 (~3.15 m < 3.5 m)
        inline constexpr double HairpinFunnelAdjInnerM       = 3.40;  // m: adjacent-column funnel full weight
        inline constexpr double HairpinFunnelAdjOuterM       = 6.40;  // m: adjacent-column funnel fade-out
        inline constexpr double HairpinFunnelLeadSpeedFrac   = 0.90;  // dimensionless: smooth adjacent-column pace match
        inline constexpr double HairpinFunnelMinApexFrac     = 0.78;  // dimensionless: non-stall hairpin apex speed floor
        inline constexpr double HairpinFunnelMinApexFloorMps = 16.0;  // m/s (~58 kph) fallback apex speed floor
        inline constexpr double HairpinFunnelMaxBrakeMps2    = -11.5; // m/s^2: smooth adjacent-column funnel decel cap
        inline constexpr double Lap1HairpinSideAntiRearPadM  = 0.85;  // m: side-by-side anti-rear-end lateral pad
        // [Control-Theory] Compact Lap 1 hairpin moving-pack CloseCap non-cascade floor (Item 329 Wave 4):
        // When Ahead is actively moving (>= 12 m/s) through T1, prevent stacked -1.8*Pen drops from
        // cascading 65 -> 46 -> 31 -> 22 kph across rows 5..8 while preserving full stop for stalled cars.
        inline constexpr double CompactCloseCapMovingLeadMps = 12.0;  // m/s (~43 kph)
        inline constexpr double CompactCloseCapMinLeadFrac   = 0.80;  // dimensionless
        inline constexpr double CompactCloseCapPenSlopePerS  = 1.15;  // 1/s
        // [Physical] Multi-car inline hairpin crawl floor (Item 329 Wave 4B):
        // Prevents 8-car accordion cascade stalls below 65% of hairpin apex speed when gap > 1.50 m
        // and the lead car is already rolling/accelerating past the apex (LeadAcc > -1.0 m/s^2),
        // while keeping full collision-stopping authority for gaps <= 1.50 m or hard-braking/stalled leads.
        inline constexpr double InlineHairpinCrawlMinGapM      = 1.50;  // m: minimum bumper gap to engage crawl floor (rolling/exiting lead)
        inline constexpr double InlineHairpinCrawlCompactGapM  = 1.85;  // m: minimum bumper gap for compact Lap 1 hairpin entry non-cascade floor
        inline constexpr double InlineHairpinCrawlLeadAccMps2  = -1.00; // m/s^2: lead not hard-braking (rolling/exiting)
        inline constexpr double InlineHairpinCrawlApexFrac     = 0.68;  // dimensionless: >= 68% of ApexRef floor
        inline constexpr double InlineHairpinCrawlMinCurvInvM  = 0.008; // 1/m: hairpin/slow-corner curvature threshold
        inline constexpr double InlineHairpinCrawlMaxApexMps   = 28.0;  // m/s (~100 kph): restrict crawl floor strictly to hairpins/slow corners
        inline constexpr double InlineHairpinCrawlMinEgoMps    = 8.0;   // m/s (~29 kph): exclude standing-start acceleration from rest (< 350 m)
        inline constexpr double InlineHairpinCrawlMinLeadFrac  = 0.62;  // dimensionless: lead must not be stalled (< 62% ApexRef)
        inline constexpr double InlineHairpinCrawlHoldGainPerS = 1.25;  // 1/s: smooth non-stall recovery accel gain
        // [Physical] Post-launch low-speed hairpin crawl floor & multi-car deadlock release (Item 350 AI 4.2 Wave 1):
        // Once past standing-start launch (>= 350 m), lower ego crawl-floor speed gate to 3.0 m/s so slow-chicane
        // multi-car stacks (Spa Bus Stop) stay protected; if a front-most car with open track ahead stalls < 20 kph
        // for > 1.5 s, release it smoothly to >= 8.5 m/s so deadlocks break cleanly without wall pushes.
        inline constexpr double InlineHairpinCrawlPostLaunchProgressM = 350.0; // m: post-launch progress lowering ego floor gate
        inline constexpr double InlineHairpinCrawlPostLaunchMinEgoMps = 3.0;   // m/s (~10.8 kph): post-launch crawl floor speed gate
        inline constexpr double SlowDeadlockSpeedThreshMps            = 5.56;  // m/s (~20.0 kph): low-speed deadlock ceiling
        inline constexpr double SlowDeadlockPersistS                  = 1.50;  // s: dwell duration before front-most release
        inline constexpr double SlowDeadlockReleaseHysteresisS        = 0.25;  // s: release latch margin until reaching release speed
        inline constexpr double SlowDeadlockOpenAheadGapM             = 6.50;  // m: clear inline gap confirming front-most stalled car
        inline constexpr double SlowDeadlockReleaseSpeedMps           = 8.50;  // m/s (~30.6 kph): minimum release speed floor
        inline constexpr double SlowDeadlockReleaseAccelGainPerS      = 1.60;  // 1/s: smooth release recovery acceleration gain
    }

    struct FTrackFollowContext
    {
        double LeadPlanAccelMps2 = 0.0;
        double LeadPlanSpeedMps = 0.0;
        double EgoPlanSpeedMps = 0.0;
        double LeadApexFloorMps = 0.0;
        double CornerApexRefMps = 0.0;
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

            double EgoV0 = 0.0, EgoK0 = 0.0, EgoLat0 = 0.0, EgoHw0 = 7.2, EgoAcc0 = 0.0;
            FTourAISpatialField::SampleTrackPreview(
                *TrackPreview, Ego.StationM, EgoV0, EgoK0, EgoLat0, EgoHw0, EgoAcc0);

            // Station-anticipated braking horizon: min_{u in [0, DeltaSTol]} a_plan(s_lead + u).
            Ctx.LeadPlanAccelMps2 = FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(*TrackPreview, Ahead);
            Ctx.LeadPlanSpeedMps = LeadV0;
            Ctx.EgoPlanSpeedMps = EgoV0;

            double ApexFloorMps = LeadV0;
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
            Ctx.CornerApexRefMps = FMath::Max(FollowControlCal::MinCircuitApexFloorMps, ApexFloorMps);
            Ctx.LeadApexFloorMps = FMath::Clamp(
                ApexFloorMps,
                FollowControlCal::MinCircuitApexFloorMps,
                FMath::Max(FollowControlCal::MinCircuitApexFloorMps, Ahead.SpeedMps));
            Ctx.bHasPlan = true;
        }
        else if (C0 && C0->bValid && C0->MinApexSpeedMps > 0.0)
        {
            Ctx.CornerApexRefMps = FMath::Max(FollowControlCal::MinCircuitApexFloorMps, C0->MinApexSpeedMps);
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
        bool bCompactPackStart = false,
        double TotalProgressM = 0.0,
        uint8 DifficultyTier = 2)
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
        In.CornerApexRefMps = Ctx.CornerApexRefMps;
        // P1-05: On Low/Med tiers, use FAIVehicleCapabilityView.EffectiveBrakeDecelMps2 (BrakeUse * MaxBrakePedal)
        // so the follower never overestimates Low/Med braking capacity and never causes rear-end pileups.
        // High tier preserves exact PeakBrakeDecelMps2 (zero regression).
        if (DifficultyTier < 2 && TrackPreview && TrackPreview->VehicleCapability.bValid
            && TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2 > 1.0)
        {
            In.EgoPeakBrakeDecelMps2 = TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2;
        }
        else
        {
            In.EgoPeakBrakeDecelMps2 = (TrackPreview && TrackPreview->PeakBrakeDecelMps2 > 1.0)
                ? TrackPreview->PeakBrakeDecelMps2 : 0.0;
        }
        // Topology-anchored post-launch progress normalization (auto-adapts Spa ~420 m, Monza ~665 m).
        if (TrackPreview && TrackPreview->HasTopology())
        {
            const double FirstCornerPostLaunchM = ComputeLap1FirstCornerFunnelEndM(
                TrackPreview->Topology, 85.0, FollowControlCal::InlineHairpinCrawlPostLaunchProgressM);
            In.TotalProgressM = (TotalProgressM >= FirstCornerPostLaunchM)
                ? FMath::Max(TotalProgressM, FollowControlCal::InlineHairpinCrawlPostLaunchProgressM)
                : FMath::Min(TotalProgressM, FollowControlCal::InlineHairpinCrawlPostLaunchProgressM - 1.0);
        }
        else
        {
            In.TotalProgressM = TotalProgressM;
        }
        In.bHasTrackPlan = Ctx.bHasPlan;
        In.bTightCornerMode = bTightCornerMode;
        In.bCompactPackStart = bCompactPackStart;
        In.DifficultyTier = DifficultyTier;
        return FTourAIManeuverEngine::EvaluateContinuousFollower(In);
    }
}

double FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(
    const FTrackPreviewView& TrackPreview,
    const FCarKinematicInput& Ahead)
{
    using namespace ManeuverDetail::FollowControlCal;

    if (!TrackPreview.HasSamples())
    {
        return 0.0;
    }
    double LeadV0 = 0.0, LeadK0 = 0.0, LeadLat0 = 0.0, LeadHw0 = 7.2, MinPlanAcc = 0.0;
    FTourAISpatialField::SampleTrackPreview(
        TrackPreview, Ahead.StationM, LeadV0, LeadK0, LeadLat0, LeadHw0, MinPlanAcc);

    const double SafeLeadSpeedMps = FMath::Max(0.0, Ahead.SpeedMps);
    const double DeltaSTolM = Ahead.bIsHuman
        ? FMath::Max(HumanLeadBrakeHorizonMinM, HumanLeadBrakeHorizonTimeS * SafeLeadSpeedMps)
        : FMath::Max(AiLeadBrakeHorizonMinM, AiLeadBrakeHorizonTimeS * SafeLeadSpeedMps);
    const double DeltaSBackTolM = Ahead.bIsHuman
        ? FMath::Max(HumanLeadBrakeTrailMinM, HumanLeadBrakeTrailTimeS * SafeLeadSpeedMps)
        : FMath::Max(AiLeadBrakeTrailMinM, AiLeadBrakeTrailTimeS * SafeLeadSpeedMps);
    for (int32 K = 1; K <= LeadBrakeHorizonSamples; ++K)
    {
        const double U = DeltaSTolM * (double(K) / double(LeadBrakeHorizonSamples));
        double SV = 0.0, SK = 0.0, SLat = 0.0, SHw = 7.2, SAcc = 0.0;
        FTourAISpatialField::SampleTrackPreview(
            TrackPreview, Ahead.StationM + U, SV, SK, SLat, SHw, SAcc);
        MinPlanAcc = FMath::Min(MinPlanAcc, SAcc);
    }
    for (int32 K = 1; K <= LeadBrakeTrailSamples; ++K)
    {
        const double U = DeltaSBackTolM * (double(K) / double(LeadBrakeTrailSamples));
        double SV = 0.0, SK = 0.0, SLat = 0.0, SHw = 7.2, SAcc = 0.0;
        FTourAISpatialField::SampleTrackPreview(
            TrackPreview, Ahead.StationM - U, SV, SK, SLat, SHw, SAcc);
        MinPlanAcc = FMath::Min(MinPlanAcc, SAcc);
    }
    return MinPlanAcc;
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

    const double LeadBrakeW = SmoothStepRange(0.45, 2.80, -LeadAcc);
    const double UnexpBrakeSmooth = 0.5 * (-DeltaLeadAccUnexpected
        + FMath::Sqrt(DeltaLeadAccUnexpected * DeltaLeadAccUnexpected + 1.0));
    const double UnexpBrakeW = SmoothStepRange(0.45, 2.80, -DeltaLeadAccUnexpected);

    // High-speed flat-out sweeper detection (Eau Rouge, 130R, Blanchimont, straights):
    // When both planned and live lead acceleration stay flat-out (> -1.0 m/s^2), suppress corner pad
    // inflation and enable flat-out NoEarlyBrakeW protection so trailing cars stay committed!
    const double FlatOutLeadW = SmoothStepRange(FlatOutAccelMinMps2, FlatOutAccelThreshMps2, LeadAcc);
    const double FlatOutPlanW = In.bHasTrackPlan
        ? SmoothStepRange(FlatOutAccelMinMps2, FlatOutAccelThreshMps2, In.LeadPlanAccelMps2)
        : 1.0;
    const double FlatOutSweeperW = FlatOutLeadW * FlatOutPlanW
        * (1.0 - SmoothStepRange(FlatOutMaxCurvInnerInvM, FlatOutMaxCurvOuterInvM, In.AbsUpcomingK));

    // Constant-time-headway H_inf string-stable desired gap: g_des = g_hard + g_pad(K) + h_DNA * V_ego.
    // P1-05: High [0.11, 0.17] s -> Medium [0.22, 0.28] s -> Low [0.35, 0.45] s.
    const double ClampedBold = FMath::Clamp(In.RacecraftBoldness, 0.0, 1.0);
    double HeadwayDnaS = TimeHeadwayBoldS;
    if (In.DifficultyTier >= 2)
    {
        HeadwayDnaS = In.bCompactPackStart
            ? TimeHeadwayBoldS
            : FMath::Lerp(TimeHeadwayCautiousS, TimeHeadwayBoldS, ClampedBold);
    }
    else if (In.DifficultyTier == 1)
    {
        HeadwayDnaS = In.bCompactPackStart
            ? TimeHeadwayMedBoldS
            : FMath::Lerp(TimeHeadwayMedCautiousS, TimeHeadwayMedBoldS, ClampedBold);
    }
    else
    {
        HeadwayDnaS = In.bCompactPackStart
            ? TimeHeadwayLowBoldS
            : FMath::Lerp(TimeHeadwayLowCautiousS, TimeHeadwayLowBoldS, ClampedBold);
    }
    const double FlowBufferM = In.bCompactPackStart
        ? CompactStartFlowBufferM
        : FMath::Lerp(CornerFlowBufferMinM, CornerFlowBufferMaxM, FMath::Clamp(In.CornerSeverity, 0.0, 1.0));
    const double EffectiveCornerPadW = CornerW * (1.0 - FlatOutSweeperW);
    const double GapPadM = FMath::Lerp(StraightGapBasePadM, FlowBufferM, EffectiveCornerPadW);

    double DesiredGapM = HardBumperBufferM + GapPadM + HeadwayDnaS * Ego.SpeedMps;
    const double UnexpBrakeGapGain = In.bCompactPackStart ? UnexpBrakeGapGainCompact : UnexpBrakeGapGainNormal;
    DesiredGapM += UnexpBrakeGapGain * UnexpBrakeSmooth * (1.0 + 0.35 * In.AeroDraft);
    Out.DesiredGapM = DesiredGapM;
    Out.GapErrorM = GapArcM - DesiredGapM;

    const double HighDraftBrakeW = SmoothStepRange(6.0, 11.0, -DeltaLeadAccUnexpected)
        * SmoothStepRange(0.20, 0.55, In.AeroDraft);
    const double DraftReactGain = FMath::Lerp(0.10, 0.32, HighDraftBrakeW);
    const double ReactDistM = (0.22 * UnexpBrakeW + 0.08 * EffectiveCornerPadW + DraftReactGain * In.AeroDraft)
        * FMath::Max(0.0, ClosingMps) + 0.030 * UnexpBrakeSmooth;
    const double SafeGapM = FMath::Max(0.0, GapArcM - HardBumperBufferM - ReactDistM);

    // Ego physical braking capacity a_brk_ego(V) from Car.BrakeCapacityN(V)/Car.Mass * 0.94 when available.
    double StraightMaxBrake = 0.0;
    double CornerMaxBrake = 0.0;
    if (In.EgoPeakBrakeDecelMps2 > 1.0)
    {
        StraightMaxBrake = In.EgoPeakBrakeDecelMps2;
        const double CornerFrac = In.bTightCornerMode
            ? TightCornerBrakeFrac
            : FMath::Lerp(CornerBrakeFracLowK, CornerBrakeFracHighK, SmoothStepRange(0.006, 0.016, In.AbsUpcomingK));
        CornerMaxBrake = In.EgoPeakBrakeDecelMps2 * CornerFrac;
    }
    else
    {
        const double HighSpeedTaper = SmoothStepRange(68.0, 78.0, Ego.SpeedMps);
        StraightMaxBrake = FMath::Lerp(15.2, 13.4, HighSpeedTaper);
        CornerMaxBrake = In.bTightCornerMode
            ? 9.4 : FMath::Lerp(11.6, 8.8, SmoothStepRange(0.006, 0.016, In.AbsUpcomingK));
    }
    const double PlanBrakeCapMps2 = In.bHasTrackPlan ? FMath::Clamp(-In.LeadPlanAccelMps2, 0.0, 21.0) : 0.0;
    const double BaseEgoMaxBrake = FMath::Max(
        FMath::Lerp(StraightMaxBrake, CornerMaxBrake, CurvW),
        PlanBrakeCapMps2);
    const double EgoMaxBrake = BaseEgoMaxBrake * In.DirtyAirDownforceScale;

    // Galilean-invariant moving-frame kinematic envelopes (Item 327 Wave 2):
    // While Ego brakes from V_ego to V_floor over t_E = (V_ego - V_floor)/a_E and Lead brakes to V_floor
    // over t_L = (V_lead - V_floor)/a_L, Lead continues rolling at V_floor during (t_E - t_L), giving the exact
    // non-collision boundary:
    //   (V_ego - V_floor)^2 / (2*a_E) <= g_safe + max(0, V_lead - V_floor)^2 / (2*a_L)
    //   => VKinBrake = V_floor + sqrt(2 * a_E * (g_safe + max(0, V_lead - V_floor)^2 / (2*a_L)))
    // Reduces identically to sqrt(V_lead^2*(a_E/a_L) + 2*a_E*g_safe) when V_floor == 0 (stalled car),
    // and eliminates artificial -8 m/s apex-approach VKin collapse that amplified 8-car braking cascades!
    const double CoastDecel = FMath::Lerp(StraightCoastDecelMps2 * In.DirtyAirDownforceScale, EgoMaxBrake, CornerW);
    const double VKinCoast = Ahead.SpeedMps + FMath::Sqrt(FMath::Max(0.0, 2.0 * CoastDecel * SafeGapM));

    // Smooth non-zero VFloor: never collapses to 0 m/s unless Ahead is genuinely stalled (< 0.55 * V_apex_lead).
    const double UnexpStopW = SmoothStepRange(
        UnexpStopFloorInnerMps2, UnexpStopFloorOuterMps2, -DeltaLeadAccUnexpected);
    Out.UnexpStopWeight = UnexpStopW;
    const double MovingFloorMps = BaseApexFloorMps * (1.0 - UnexpFloorTrimMaxFrac * UnexpStopW);
    const double StalledFloorMps = FMath::Min(BaseApexFloorMps, FMath::Max(0.0, Ahead.SpeedMps - LeadStallSafetyDropMps));
    const double RefApexForStallMps = FMath::Max(MinCircuitApexFloorMps, In.LeadApexFloorMps);
    const double MovingAheadW = (BaseApexFloorMps > 1.e-3)
        ? SmoothStepRange(
            (LeadStallSpeedFrac - LeadStallBlendMarginFrac) * RefApexForStallMps,
            LeadStallSpeedFrac * RefApexForStallMps,
            Ahead.SpeedMps)
        : 0.0;
    const double VFloorEffMps = FMath::Lerp(StalledFloorMps, MovingFloorMps, MovingAheadW);

    const double LeadDecelMps2 = FMath::Max(0.0, -LeadAcc);
    const double EffLeadDecelMps2 = FMath::Max(LeadDecelMps2, FMath::Max(1.e-3, EgoMaxBrake));
    const double LeadRelToFloorMps = FMath::Max(0.0, Ahead.SpeedMps - VFloorEffMps);
    const double LeadRelBrakeDistM = (LeadRelToFloorMps * LeadRelToFloorMps) / (2.0 * EffLeadDecelMps2);
    const double VKinBrake = VFloorEffMps + FMath::Sqrt(FMath::Max(0.0,
        2.0 * EgoMaxBrake * (SafeGapM + LeadRelBrakeDistM)));

    double VKin = FMath::Lerp(VKinCoast, VKinBrake, LeadBrakeW);
    const bool bHairpinCrawlZone = In.bTightCornerMode || (In.AbsUpcomingK >= InlineHairpinCrawlMinCurvInvM);
    const double CrawlApexRefMps = (In.CornerApexRefMps > MinCircuitApexFloorMps)
        ? In.CornerApexRefMps
        : FMath::Max(MinCircuitApexFloorMps, In.LeadApexFloorMps);
    const bool bLeadRollingSafe = (GapArcM > InlineHairpinCrawlMinGapM)
        && (LeadAcc > InlineHairpinCrawlLeadAccMps2);
    const bool bCompactEntryNonCascade = In.bCompactPackStart
        && (GapArcM > InlineHairpinCrawlCompactGapM);
    const double EffCrawlMinEgoMps = (In.TotalProgressM >= InlineHairpinCrawlPostLaunchProgressM)
        ? InlineHairpinCrawlPostLaunchMinEgoMps : InlineHairpinCrawlMinEgoMps;
    const bool bInlineHairpinCrawlFloor = bHairpinCrawlZone
        && (CrawlApexRefMps <= InlineHairpinCrawlMaxApexMps)
        && (Ego.SpeedMps >= EffCrawlMinEgoMps)
        && (bLeadRollingSafe || bCompactEntryNonCascade)
        && (Ahead.SpeedMps >= InlineHairpinCrawlMinLeadFrac * CrawlApexRefMps);
    const double InlineHairpinFloorMps = InlineHairpinCrawlApexFrac * CrawlApexRefMps;

    if (GapArcM < HardBumperBufferM)
    {
        const double Pen = FMath::Clamp(HardBumperBufferM - FMath::Max(0.0, GapArcM), 0.0, HardBumperBufferM);
        const double RawCloseCap = Ahead.SpeedMps - 1.8 * Pen - 0.5 * SmoothStepRange(0.0, 0.6, Pen);
        double CloseCap = (In.bCompactPackStart && Ahead.SpeedMps >= CompactCloseCapMovingLeadMps)
            ? FMath::Max(CompactCloseCapMinLeadFrac * Ahead.SpeedMps, Ahead.SpeedMps - CompactCloseCapPenSlopePerS * Pen)
            : FMath::Max(4.0, RawCloseCap);
        if (bInlineHairpinCrawlFloor)
        {
            CloseCap = FMath::Max(CloseCap, InlineHairpinFloorMps);
        }
        VKin = FMath::Min(VKin, CloseCap);
    }
    if (bInlineHairpinCrawlFloor)
    {
        VKin = FMath::Max(VKin, InlineHairpinFloorMps);
    }
    Out.SpeedEnvelopeMps = VKin;

    const double FfProxNeg = 1.0 - SmoothStepRange(
        DesiredGapM + FfProxNegInnerPadM, DesiredGapM + FfProxNegOuterPadM, GapArcM);
    const double LeadAccFf = (LeadAcc < 0.0)
        ? (DeltaLeadAccUnexpected * FfProxNeg)
        : (LeadAcc * FfProxPosGain);

    const double OpenStraightRelax = (1.0 - EffectiveCornerPadW) * (1.0 - UnexpBrakeW);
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

    const double BarrierEngageW = SmoothStepRange(-1.5, 1.0, Ego.SpeedMps - VKin);
    const double UnexpBarrierFf = DeltaLeadAccUnexpected * FfProxNeg;
    const double BarrierLeadFf = FMath::Lerp(UnexpBarrierFf, FMath::Min(0.0, LeadAcc), BarrierEngageW);
    const double AEnv = BarrierLeadFf + 1.75 * (VKin - Ego.SpeedMps);
    double AccelCmd = FMath::Min(ATrack, AEnv);

    const double StraightGateW = 1.0 - SmoothStepRange(
        StraightCurvGateInnerInvM, StraightCurvGateOuterInvM, In.AbsUpcomingK);
    const double SurplusGateW = SmoothStepRange(
        NoEarlyBrakeGapInnerM, NoEarlyBrakeGapOuterM, Out.GapErrorM);
    const double FlatOutSurplusGateW = SmoothStepRange(
        FlatOutNoBrakeInnerPadM, FlatOutNoBrakeOuterPadM, GapArcM - HardBumperBufferM);
    const double KinHeadroomGateW = SmoothStepRange(
        NoEarlyBrakeHeadroomInnerMps, NoEarlyBrakeHeadroomOuterMps, VKin - Ego.SpeedMps);
    const double NoEarlyBrakeW = FMath::Max(StraightGateW * SurplusGateW, FlatOutSweeperW * FlatOutSurplusGateW)
        * KinHeadroomGateW * (1.0 - UnexpStopW);
    if (AccelCmd < 0.0 && NoEarlyBrakeW > 0.0)
    {
        AccelCmd = FMath::Lerp(AccelCmd, 0.0, NoEarlyBrakeW);
    }
    if (bInlineHairpinCrawlFloor && Ego.SpeedMps <= InlineHairpinFloorMps + 0.5)
    {
        const double CrawlHoldAcc = InlineHairpinCrawlHoldGainPerS * (InlineHairpinFloorMps - Ego.SpeedMps);
        AccelCmd = FMath::Max(AccelCmd, CrawlHoldAcc);
    }
    Out.AccelCmdMps2 = AccelCmd;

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

    // FIA Rule 1 (Wave 1 Item 326): ZERO MOVING UNDER BRAKING toward any rear rival within 22 m,
    // strictly restricted to straight-line braking zones BEFORE corner turn-in:
    //   bInStraightBrakeZone = (|K_near| < 0.0042 m^-1) && (DistToEntryM > 14.0 m) && (Accel < -2.5 m/s^2)
    // Turning into the corner toward the apex (DistToEntryM <= 14 m or |K_near| >= 0.0042) or holding
    // an already-established straight line (|DesiredDeltaLat| <= 0.05 m) is NEVER frozen!
    const double PlanDeltaLatNow = InOutPlan.TargetTrackLatM - Ego.LateralM;
    const bool bHoldingStraightUnderBrake = (FMath::Abs(PlanDeltaLatNow) <= FrenetLatticeCal::FiaRule1StraightHoldTolM)
        || (InOutPlan.BlendRateMps <= FrenetLatticeCal::FiaRule1StraightHoldBlendRateMps);
    const double FiaDistToEntryM = C0 ? C0->DistToEntryM : 999.0;
    const bool bBeforeCornerTurnIn = (Input.NearCurvAbs < FrenetLatticeCal::FiaRule1MaxStraightCurvInvM)
        && (FiaDistToEntryM > FrenetLatticeCal::FiaRule1MinDistToEntryM);
    const bool bInStraightBrakeZone = bBeforeCornerTurnIn
        && (Ego.AccelMps2 < FrenetLatticeCal::FiaRule1HardBrakeAccelMps2);
    const bool bDefendBraking = bBeforeCornerTurnIn
        && (Ego.AccelMps2 < FrenetLatticeCal::FiaRule1DefendBrakeAccelMps2)
        && IsDefensivePlay(InOutPlan.Maneuver)
        && (InOutPlan.Maneuver != EManeuverType::ExitProtectionDefense)
        && !bHoldingStraightUnderBrake;

    const bool bIsOffensiveOrCleanAir = IsOffensivePlay(InOutPlan.Maneuver)
        || (InOutPlan.Maneuver == EManeuverType::DirtyAirEscape)
        || (InOutPlan.Maneuver == EManeuverType::StrategicYield);
    if (!bIsOffensiveOrCleanAir && !bHoldingStraightUnderBrake && (bInStraightBrakeZone || bDefendBraking))
    {
        const double CurOffFromPlanM = FMath::Abs(Ego.LateralM - Input.PlannedLineLatM);
        const double TgtOffFromPlanM = FMath::Abs(InOutPlan.TargetTrackLatM - Input.PlannedLineLatM);
        const bool bMovingAwayFromPlan = (TgtOffFromPlanM > FrenetLatticeCal::FiaRule1MinOffLineOffsetM)
            && (TgtOffFromPlanM > CurOffFromPlanM + FrenetLatticeCal::FiaRule1MoveAwayFromPlanTolM);
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            if (Nb.InitialDsM >= 0.0 || Nb.InitialBumperGapM > FrenetLatticeCal::FiaRule1RearRivalMaxGapM) continue;

            const double RivalLatM = Ego.LateralM + Nb.InitialDnM;
            const double DesiredDeltaLat = InOutPlan.TargetTrackLatM - Ego.LateralM;
            const bool bMovingTowardRearRival = (DesiredDeltaLat * (RivalLatM - Ego.LateralM)) > 0.0
                && (FMath::Abs(DesiredDeltaLat) > FrenetLatticeCal::FiaRule1MinMoveTowardRivalM);

            if (bDefendBraking || (bInStraightBrakeZone && bMovingTowardRearRival && bMovingAwayFromPlan && !InOutPlan.bSideBySide))
            {
                InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                if (IsDefensivePlay(InOutPlan.Maneuver))
                {
                    InOutPlan.Maneuver = EManeuverType::Clear;
                    InOutPlan.DefendShiftAppliedM = 0.0;
                    InOutPlan.bActive = false;
                }
                InOutPlan.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
                InOutPlan.BlendRateMps = 0.25;
                break;
            }
        }
    }

    // FIA Rule 2: MAX 1 DEFENSIVE MOVE PER STRAIGHT (holding an already-established line under braking is NOT a 2nd move!).
    if (IsDefensivePlay(InOutPlan.Maneuver)
        && InOutPlan.Maneuver != EManeuverType::ExitProtectionDefense
        && !bHoldingStraightUnderBrake
        && Memory.DefendMovesUsedThisStraight >= 1
        && Memory.DefendHoldTimerS <= 0.0)
    {
        InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
        InOutPlan.Maneuver = EManeuverType::Clear;
        InOutPlan.TargetTrackLatM = Input.PlannedLineLatM;
        InOutPlan.DefendShiftAppliedM = 0.0;
        InOutPlan.bActive = false;
    }

    // FIA Rule 3 (Item 328 Wave 3): ANTI-DIVE-BOMB ENFORCEMENT strictly at true turn-in!
    // Fires ONLY at true turn-in (DistToApexM <= 22 m or |K_near| >= 0.0085) when Ego has NO overlap
    // (gap > 2.2 m && |n_ego - n_lead| < CombW + 0.2 m, or genuine > 1-car-length lunge gap > 4.2 m).
    // Yields smoothly on Ego's EXISTING side (NO violent cross-track swerve back to PlannedLineLatM!).
    if (InOutPlan.Maneuver == EManeuverType::InsideLateBrakeDive
        && Field.ClosestAheadIdx != INDEX_NONE)
    {
        const FNeighborPrediction& Ahead = Field.Neighbors[Field.ClosestAheadIdx];
        const bool bAtTurnInReal = Input.bHasTrackSamples
            && ((C0 && C0->DistToApexM <= FrenetLatticeCal::FiaRule3TurnInApexDistM)
                || Input.NearCurvAbs >= FrenetLatticeCal::FiaRule3TurnInCurvInvM);
        const double CombW = Ego.HalfWidthM + Ahead.HalfWidthM;
        const bool bInlineDive = (Ahead.InitialBumperGapM > FrenetLatticeCal::FiaRule3NoOverlapGapM)
            && (FMath::Abs(Ahead.InitialDnM) < CombW + FrenetLatticeCal::FiaRule3InlineLatPadM);
        const bool bFarBehindLunge = (Ahead.InitialBumperGapM > FrenetLatticeCal::FiaRule3FarBehindGapM);
        if (bAtTurnInReal && (bInlineDive || bFarBehindLunge))
        {
            InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedDiveBombNoOverlap);
            InOutPlan.Maneuver = EManeuverType::StrategicYield;
            // Hold smooth existing-side corridor strictly inside safe corner bound (never pins car on outside grass!).
            const double SafeYieldBoundM = FMath::Max(1.5, SafeHalfW - 0.90);
            InOutPlan.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeYieldBoundM, SafeYieldBoundM);
            InOutPlan.bUseTrackCenterlineLat = true;
            InOutPlan.BlendRateMps = 1.6;
            if (const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Ahead.CarIndex))
            {
                const double HardBuf = FMath::Clamp(0.052 * Ego.SpeedMps, 1.85, 2.95);
                const double YieldDirtyDf = 1.0 - ManeuverDetail::FollowControlCal::DirtyAirFeedforwardWeight
                    * (1.0 - FMath::Clamp(Field.Wake.TotalDownforceScale, 0.65, 1.0));
                const FContinuousFollowOutput YieldOut = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *AheadCar, Ahead.InitialBumperGapArcM, HardBuf,
                    FMath::Abs(Input.UpcomingSignedCurvInvM), 0.75, 0.65,
                    YieldDirtyDf, Field.Wake.DraftFactor,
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

    // FIA Rule 4: MANDATORY 1-CAR-WIDTH + SAFETY MARGIN WHEN OVERLAPPED.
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
    // Mild 35% feedforward dirty-air trim (Wave 1 Item 326): TourAero::Evaluate() already applies
    // full physical dirty-air downforce loss inside the vehicle solver, avoiding double-counting!
    const double DirtyAirDownforceScale = 1.0
        - ManeuverDetail::FollowControlCal::DirtyAirFeedforwardWeight
            * (1.0 - FMath::Clamp(Field.Wake.TotalDownforceScale, 0.65, 1.0));
    const FHorizonCornerRef* C0 = (Horizon.NumCorners > 0 && Horizon.Corners[0].bValid)
        ? &Horizon.Corners[0] : nullptr;

    // 1. Tick persistent hysteresis timers and reset per-straight FIA latches after corner advance.
    Mem.HoldTimerS = FMath::Max(0.0, Mem.HoldTimerS - SafeDt);
    Mem.AttackCommitTimerS = FMath::Max(0.0, Mem.AttackCommitTimerS - SafeDt);
    if (Mem.AttackCommitTimerS <= 0.0 || Horizon.bHighSpeedSweeperAhead)
    {
        Mem.AttackCommitTimerS = 0.0;
        Mem.CommittedPassSign = 0;
        Mem.CommittedTargetId = INDEX_NONE;
    }
    Mem.DefendHoldTimerS = FMath::Max(0.0, Mem.DefendHoldTimerS - SafeDt);
    Mem.DummyFeintTimerS = FMath::Max(0.0, Mem.DummyFeintTimerS - SafeDt);
    Mem.SwitchbackArmedTimerS = FMath::Max(0.0, Mem.SwitchbackArmedTimerS - SafeDt);
    Mem.ExitProtectTimerS = FMath::Max(0.0, Mem.ExitProtectTimerS - SafeDt);
    Mem.FollowStateHoldS = FMath::Max(0.0, Mem.FollowStateHoldS - SafeDt);

    const FNeighborPrediction* BehindPred = (Field.ClosestBehindIdx != INDEX_NONE)
        ? &Field.Neighbors[Field.ClosestBehindIdx] : nullptr;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : 1.e9;

    const bool bCornerAdvanced = (Horizon.ActiveCornerId != INDEX_NONE)
        && (Mem.LastDefenseResetCornerId != INDEX_NONE)
        && (Horizon.ActiveCornerId != Mem.LastDefenseResetCornerId);
    if (bCornerAdvanced || (!Input.bHasTrackSamples && (AbsUpcomingKGlobal > 0.0065 || !BehindPred || BestBehindGapM > 38.0)))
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

    // Expire defense hold when turning into apex, rear threat clears, or braking BEFORE establishing inside line.
    const bool bEstablishedInsideHold = (Mem.DefendMovesUsedThisStraight >= 1)
        && (FMath::Abs(Ego.LateralM - Input.PlannedLineLatM) >= 1.00);
    if ((Ego.AccelMps2 < -1.2 && !bEstablishedInsideHold)
        || !BehindPred || BestBehindGapM < 4.0 || Input.NearCurvAbs > 0.0065)
    {
        Mem.DefendHoldTimerS = 0.0;
    }

    // -------------------------------------------------------------------------
    // 1b. AI 4.3 Wave 2 (P1-02 / P1-03): Blue Flag Lapping & Qualifying Flying-Lap Courtesy
    //     Detects approaching lead-lap car (<= 45 m) for a lapped car (LapsBehind > Other.LapsBehind
    //     or DeltaTotalProgressM >= 0.85 * TrackLenM) OR approaching flying-lap rival (< 60 m)
    //     for an out-lap/slow-lap Qualifying AI (!Ego.bOnTimedFlyingLap && Other.bOnTimedFlyingLap).
    //     Disables C5 defense, shifts smoothly 2.5-3.5 m off the racing line, applies -8% courtesy
    //     speed lift, and smoothly resumes once the leader clears +8.0 m ahead!
    // -------------------------------------------------------------------------
    const FCarKinematicInput* BlueFlagLeader = nullptr;
    double BlueFlagLeaderDsM = -999.0;
    double BlueFlagLeaderBumperGapM = 999.0;
    bool bBlueFlagYieldActive = false;
    if (Input.AllCars && Input.NumCars > 1 && !Ego.bFinishedRace)
    {
        double BestTriggerDistM = 1.e9;
        for (int32 K = 0; K < Input.NumCars; ++K)
        {
            const FCarKinematicInput& Other = Input.AllCars[K];
            if (Other.CarIndex == Ego.CarIndex || Other.bRecovering) continue;

            const double DeltaProgM = Other.TotalProgressM - Ego.TotalProgressM;
            const bool bRaceBlueFlag = (Ego.LapsBehind > Other.LapsBehind)
                || (TrackLenM > 1.0 && DeltaProgM >= BlueFlagCal::LappedProgressRatio * TrackLenM);
            const bool bQualiBlueFlag = (!Ego.bOnTimedFlyingLap && Other.bOnTimedFlyingLap);
            if (!bRaceBlueFlag && !bQualiBlueFlag) continue;

            const double Ds = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLenM);
            const double CombLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Ds);
            const double BumperGapM = FMath::Abs(Ds) - CombLen;
            const double MaxApproachM = bQualiBlueFlag
                ? BlueFlagCal::QualiApproachTriggerM : BlueFlagCal::ApproachTriggerDistM;

            const bool bWasYieldingToThis = Mem.bBlueFlagActive && (Mem.BlueFlagLeaderCarIndex == Other.CarIndex);
            const bool bApproachingBehind = (Ds <= 0.0) && (BumperGapM <= MaxApproachM);
            const bool bAlongside = (FMath::Abs(Ds) <= CombLen + 0.80);
            const bool bClearingAhead = bWasYieldingToThis && (Ds > 0.0) && (BumperGapM < BlueFlagCal::ClearAheadDistM);
            if (bApproachingBehind || bAlongside || bClearingAhead)
            {
                const double Metric = FMath::Abs(Ds);
                if (Metric < BestTriggerDistM)
                {
                    BestTriggerDistM = Metric;
                    BlueFlagLeader = &Other;
                    BlueFlagLeaderDsM = Ds;
                    BlueFlagLeaderBumperGapM = BumperGapM;
                    bBlueFlagYieldActive = true;
                }
            }
        }
    }
    if (!bBlueFlagYieldActive)
    {
        Mem.bBlueFlagActive = false;
        Mem.BlueFlagLeaderCarIndex = INDEX_NONE;
        Mem.BlueFlagYieldSign = 0;
    }
    else
    {
        // Suppress any lingering defensive latch immediately upon Blue Flag trigger.
        Mem.DefendHoldTimerS = 0.0;
        Mem.ExitProtectTimerS = 0.0;
    }

    const bool bDisableAttackDefense = Input.bDisableAttackDefense || Ego.bFinishedRace;

    // -------------------------------------------------------------------------
    // 2. LAYER 3B: UNIFIED 9-CANDIDATE C^2 QUINTIC FRENET LATERAL LATTICE
    //    Replaces legacy Priority 0..4 lateral waterfall with a single continuous
    //    cost-minimized trajectory over C0..C8 + Lap 1 Two-Lane Zipper.
    // -------------------------------------------------------------------------
    FLatticeEvalInput LatIn;
    LatIn.Ego = Ego;
    LatIn.AllCars = Input.AllCars;
    LatIn.NumCars = Input.NumCars;
    LatIn.TrackLengthM = TrackLenM;
    LatIn.SafeHalfWidthM = SafeHalfW;
    LatIn.RawHalfWidthM = Input.RawHalfWidthM;
    LatIn.PlannedLineLatM = Input.PlannedLineLatM;
    LatIn.UpcomingSignedCurvInvM = Input.UpcomingSignedCurvInvM;
    LatIn.NearCurvAbs = Input.NearCurvAbs;
    LatIn.MidCurvAbs = Input.MidCurvAbs;
    LatIn.GridLateralOffsetM = Input.GridLateralOffsetM;
    LatIn.RaceElapsedS = Input.RaceElapsedS;
    LatIn.TotalProgressM = Input.TotalProgressM;
    LatIn.LapCount = Input.LapCount;
    LatIn.Dt = SafeDt;
    LatIn.bHasTrackSamples = Input.bHasTrackSamples;
    LatIn.FollowingGapTimeS = Pers.FollowingGapTimeS;
    LatIn.MinFollowGapM = Pers.MinFollowGapM;
    LatIn.OvertakeCommitThresholdMps = Pers.OvertakeCommitThresholdMps;
    LatIn.InsideDiveBias = Pers.InsideDiveBias;
    LatIn.DefenseAssertiveness = Pers.DefenseAssertiveness;
    LatIn.SideBySideClearanceM = Pers.SideBySideClearanceM;
    LatIn.DriverDNA = Input.DriverDNA;
    LatIn.SpatialField = Input.SpatialField;
    LatIn.Horizon = Input.Horizon;
    LatIn.TrackPreview = Input.TrackPreview;
    LatIn.PrevChosenPassSign = Mem.ChosenPassSign;
    LatIn.PrevTargetCarIndex = Mem.TargetCarIndex;
    LatIn.PrevHoldTimerS = Mem.HoldTimerS;
    LatIn.PrevAttackCommitTimerS = Mem.AttackCommitTimerS;
    LatIn.PrevCommittedPassSign = Mem.CommittedPassSign;
    LatIn.PrevCommittedTargetId = Mem.CommittedTargetId;
    LatIn.PrevDefendHoldTimerS = Mem.DefendHoldTimerS;
    LatIn.PrevDefendShiftM = Mem.DefendShiftM;
    LatIn.PrevLastDesiredOffsetM = Mem.LastDesiredOffsetM;
    LatIn.DefendMovesUsedThisStraight = Mem.DefendMovesUsedThisStraight;
    LatIn.PrevActiveManeuver = Mem.ActiveManeuver;
    LatIn.PrevDummyFeintTimerS = Mem.DummyFeintTimerS;
    LatIn.PrevDummyFeintSign = Mem.DummyFeintSign;
    LatIn.PrevDummyFeintTargetCar = Mem.DummyFeintTargetCar;
    LatIn.DummyFeintsUsedThisStraight = Mem.DummyFeintsUsedThisStraight;
    LatIn.PrevSwitchbackArmedTimerS = Mem.SwitchbackArmedTimerS;
    LatIn.PrevSwitchbackTargetCar = Mem.SwitchbackTargetCar;
    LatIn.PrevExitProtectTimerS = Mem.ExitProtectTimerS;
    LatIn.DifficultyTier = Input.DifficultyTier;
    LatIn.bBlueFlagYieldActive = bBlueFlagYieldActive;
    LatIn.bDisableAttackDefense = bDisableAttackDefense;

    const FLatticeEvalOutput LatOut = FTourAIFrenetLattice::EvaluateLattice(LatIn, Mem.LatticeMem);

    // -------------------------------------------------------------------------
    // 3. Synchronize Persistent Tactical Hysteresis & FIA Latch Memory
    // -------------------------------------------------------------------------
    Plan.Maneuver = LatOut.Maneuver;
    Plan.LaneSlot = LatOut.LaneSlot;
    Plan.TargetTrackLatM = LatOut.TargetTrackLatM;
    Plan.BlendRateMps = LatOut.BlendRateMps;
    Plan.UtilityScore = LatOut.UtilityScore;
    Plan.DefendShiftAppliedM = LatOut.DefendShiftAppliedM;
    Plan.PrimaryOpponentIndex = LatOut.PrimaryOpponentIndex;
    Plan.FiaFlags = LatOut.FiaMaskFlags;
    Plan.bUseTrackCenterlineLat = LatOut.bUseCenterlineLat;
    Plan.bSideBySide = LatOut.bSideBySide;
    Plan.bActive = LatOut.bActive;
    Plan.bThreatenedDefenseApproach = LatOut.bThreatenedDefenseApproach;
    Plan.QuinticPoly = LatOut.WinningPoly;
    Plan.QuinticNextLatM = LatOut.NextTickLatM;
    Plan.QuinticSlope = LatOut.NextTickSlope;
    Plan.QuinticCurvInvM = LatOut.NextTickCurvInvM;
    Plan.bHasQuinticPoly = LatOut.bHasQuinticPoly;
    Plan.LatticeWinnerId = uint8(LatOut.WinnerId);
    Plan.NominalLineLatM = Input.PlannedLineLatM;
    {
        uint16 ValidMask = 0;
        for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
        {
            if (LatOut.Candidates[CIdx].bValid && !LatOut.Candidates[CIdx].bMasked)
                ValidMask |= uint16(1u << CIdx);
        }
        Plan.LatticeValidMask = ValidMask;
    }

    if (LatOut.bTriggered3WideLift)
    {
        Plan.FiaFlags |= ToMask(EFIAEnforcementFlags::Enforced3WideLift);
    }

    if (LatOut.Maneuver == EManeuverType::DummyFeint)
    {
        if (Mem.DummyFeintTimerS <= 0.0)
        {
            Mem.DummyFeintTimerS = 0.55;
            Mem.DummyFeintSign = LatOut.PassSign;
            Mem.DummyFeintTargetCar = LatOut.PrimaryOpponentIndex;
            Mem.DummyFeintsUsedThisStraight = 1;
            Mem.LastFeintResetCornerId = Horizon.ActiveCornerId;
        }
    }
    else if (LatOut.Maneuver == EManeuverType::OverUnderCutback)
    {
        Mem.DummyFeintTimerS = 0.0;
        Mem.SwitchbackArmedTimerS = FMath::Max(Mem.SwitchbackArmedTimerS, 1.8);
        Mem.SwitchbackTargetCar = LatOut.PrimaryOpponentIndex;
        Mem.ChosenPassSign = LatOut.PassSign;
        Mem.TargetCarIndex = LatOut.PrimaryOpponentIndex;
        Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.8);
        if (LatOut.bGracefulTurnInAbort)
        {
            Mem.AttackCommitTimerS = 0.0;
            Mem.CommittedPassSign = 0;
            Mem.CommittedTargetId = INDEX_NONE;
        }
    }
    else if (IsOffensivePlay(LatOut.Maneuver) && LatOut.PassSign != 0)
    {
        Mem.DummyFeintTimerS = 0.0;
        if (Mem.TargetCarIndex != LatOut.PrimaryOpponentIndex || Mem.HoldTimerS <= 0.0)
        {
            Mem.ChosenPassSign = LatOut.PassSign;
            Mem.TargetCarIndex = LatOut.PrimaryOpponentIndex;
            Mem.HoldTimerS = LatOut.bSideBySide ? 1.5 : 2.4;
        }
        else
        {
            Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.5);
        }

        // Stateful Attack Commitment Latch (Item 328 Wave 3):
        // Once C1/C2 wins before mid-corner turn-in and Ego pulls off-line (|n_ego - n_lead| >= 1.5 m,
        // gap <= 22 m), latch AttackCommitTimerS = 2.2 s, CommittedPassSign, CommittedTargetId!
        if ((LatOut.WinnerId == ELatticeCandidateId::InsideAttack
            || LatOut.WinnerId == ELatticeCandidateId::OutsideSweep)
            && !Horizon.bStayInTowBeforePullOut
            && Input.NearCurvAbs < FrenetLatticeCal::AttackCommitMaxInitCurvInvM
            && Field.ClosestAheadIdx != INDEX_NONE)
        {
            const FNeighborPrediction& AheadP = Field.Neighbors[Field.ClosestAheadIdx];
            if (AheadP.CarIndex == LatOut.PrimaryOpponentIndex
                && FMath::Abs(AheadP.InitialDnM) >= FrenetLatticeCal::AttackCommitMinLatOffsetM
                && AheadP.InitialBumperGapM <= FrenetLatticeCal::AttackCommitMaxGapM)
            {
                Mem.AttackCommitTimerS = FMath::Max(Mem.AttackCommitTimerS, FrenetLatticeCal::AttackCommitDurationS);
                Mem.CommittedPassSign = LatOut.PassSign;
                Mem.CommittedTargetId = LatOut.PrimaryOpponentIndex;
            }
        }
        else if (LatOut.bSideBySide && Field.ClosestSideIdx != INDEX_NONE
            && Field.Neighbors[Field.ClosestSideIdx].CarIndex == Mem.CommittedTargetId)
        {
            // Keep commitment alive cleanly while side-by-side through apex.
            Mem.AttackCommitTimerS = FMath::Max(Mem.AttackCommitTimerS, 0.75);
        }
    }
    else if (LatOut.Maneuver == EManeuverType::ExitProtectionDefense)
    {
        Mem.ExitProtectTimerS = FMath::Max(Mem.ExitProtectTimerS, 0.85);
    }
    else if (IsDefensivePlay(LatOut.Maneuver))
    {
        if (Mem.DefendHoldTimerS <= 0.0 && Mem.DefendMovesUsedThisStraight == 0)
        {
            Mem.DefendShiftM = Plan.TargetTrackLatM - Input.PlannedLineLatM;
            Mem.DefendHoldTimerS = 3.2;
            Mem.DefendMovesUsedThisStraight = 1;
            Mem.LastDefenseResetCornerId = Horizon.ActiveCornerId;
        }
    }
    else if (LatOut.Maneuver == EManeuverType::Clear && !LatOut.bInLaunchZipper)
    {
        Mem.ChosenPassSign = 0;
        Mem.TargetCarIndex = INDEX_NONE;
        Mem.AttackCommitTimerS = 0.0;
        Mem.CommittedPassSign = 0;
        Mem.CommittedTargetId = INDEX_NONE;
    }

    // Fast path for pure free air (0 neighbors, no 240 m yellow-flag obstacle, no blue-flag yield, not in launch zipper).
    if (!LatOut.bInLaunchZipper && Field.NumNeighbors == 0 && !Field.bYellowFlagAhead && !LatOut.bActive && !bBlueFlagYieldActive)
    {
        if (bDisableAttackDefense)
        {
            Plan.DriverMode = EAIDriverMode::CooldownCruise;
        }
        Mem.ActiveManeuver = Plan.Maneuver;
        Mem.ActiveLaneSlot = Plan.LaneSlot;
        Mem.LastDesiredOffsetM = 0.0;
        return Plan;
    }

    if (bDisableAttackDefense)
    {
        Plan.DriverMode = EAIDriverMode::CooldownCruise;
    }

    // AI 4.3 Wave 2 (P1-02 / P1-03): Execute smooth off-line BlueFlagYield trajectory + -8% courtesy lift.
    if (bBlueFlagYieldActive && BlueFlagLeader && !LatOut.bInLaunchZipper)
    {
        int32 YieldSign = Mem.BlueFlagYieldSign;
        if (!Mem.bBlueFlagActive || Mem.BlueFlagLeaderCarIndex != BlueFlagLeader->CarIndex || YieldSign == 0)
        {
            const double RoomRightM = SafeHalfW - Input.PlannedLineLatM;
            const double RoomLeftM  = Input.PlannedLineLatM - (-SafeHalfW);
            const double LeaderOffPlanM = BlueFlagLeader->LateralM - Input.PlannedLineLatM;
            if (FMath::Abs(LeaderOffPlanM) >= 1.10)
            {
                YieldSign = (LeaderOffPlanM > 0.0) ? -1 : +1;
            }
            else if (FMath::Abs(RoomRightM - RoomLeftM) >= 0.60)
            {
                YieldSign = (RoomRightM >= RoomLeftM) ? +1 : -1;
            }
            else if (Horizon.InsideSign != 0)
            {
                // Default to outside of upcoming corner so leader keeps clean apex turn-in.
                YieldSign = -Horizon.InsideSign;
            }
            else
            {
                YieldSign = (Ego.LateralM >= BlueFlagLeader->LateralM) ? +1 : -1;
            }
            Mem.bBlueFlagActive = true;
            Mem.BlueFlagLeaderCarIndex = BlueFlagLeader->CarIndex;
            Mem.BlueFlagYieldSign = YieldSign;
        }

        // Shift 2.5-3.5 m off the racing line on straights/non-apex sections; keep safe interior margin at tight apexes.
        const double NonApexW = 1.0 - SmoothStepRange(0.006, BlueFlagCal::NonApexCurvLimitInvM, Input.NearCurvAbs);
        const double DesiredShiftM = FMath::Lerp(BlueFlagCal::YieldOffLineMinM * 0.70, BlueFlagCal::YieldOffLineNominalM, NonApexW);
        double YieldLatM = FMath::Clamp(Input.PlannedLineLatM + double(YieldSign) * DesiredShiftM, -SafeHalfW, SafeHalfW);

        // Ensure >= 2.5 m off-line on straights whenever track width permits, and never cut into leader's lane!
        const double CombW = Ego.HalfWidthM + BlueFlagLeader->HalfWidthM;
        const double MinSafeSepM = CombW + 0.90;
        if (FMath::Abs(YieldLatM - BlueFlagLeader->LateralM) < MinSafeSepM)
        {
            const double PushLatM = FMath::Clamp(BlueFlagLeader->LateralM + double(YieldSign) * MinSafeSepM, -SafeHalfW, SafeHalfW);
            if (FMath::Abs(PushLatM - BlueFlagLeader->LateralM) > FMath::Abs(YieldLatM - BlueFlagLeader->LateralM))
            {
                YieldLatM = PushLatM;
            }
        }

        const double SafeSpdB = FMath::Max(10.0, Ego.SpeedMps);
        const double NPrime0 = FMath::Clamp(Ego.LateralVelMps / SafeSpdB, -0.18, 0.18);
        const double NDoublePrime0 = FMath::Clamp(Mem.LatticeMem.LastLatCurvInvM, -0.012, 0.012);
        const double YieldPolyLenM = FMath::Clamp(SafeSpdB * 1.15, 22.0, 75.0);
        const double StepDsM = FMath::Max(0.20, SafeSpdB * SafeDt);

        Plan.DriverMode = EAIDriverMode::BlueFlagYield;
        Plan.Maneuver = EManeuverType::StrategicYield;
        Plan.LaneSlot = (YieldSign < 0) ? ELaneSlot::Inside : ELaneSlot::Outside;
        Plan.TargetTrackLatM = YieldLatM;
        Plan.BlendRateMps = BlueFlagCal::YieldBlendRateMps;
        Plan.PrimaryOpponentIndex = BlueFlagLeader->CarIndex;
        Plan.bUseTrackCenterlineLat = true;
        Plan.bActive = true;
        Plan.BlueFlagSpeedScale = BlueFlagCal::YieldSpeedScale;
        Plan.QuinticPoly = FQuinticLateralPoly::Solve(Ego.LateralM, NPrime0, NDoublePrime0, YieldLatM, 0.0, YieldPolyLenM);
        Plan.QuinticNextLatM = Plan.QuinticPoly.EvalPos(StepDsM);
        Plan.QuinticSlope = Plan.QuinticPoly.EvalSlope(StepDsM);
        Plan.QuinticCurvInvM = FMath::Clamp(Plan.QuinticPoly.EvalCurv(StepDsM), -0.015, 0.015);
        Plan.bHasQuinticPoly = true;
        // Suppress unused-variable warnings on BlueFlagLeaderDsM/BlueFlagLeaderBumperGapM while documenting clearance.
        (void)BlueFlagLeaderDsM;
        (void)BlueFlagLeaderBumperGapM;
    }

    // AI 4.3 Wave 1 (P0-05): 240 m Yellow-Flag Stationary/Slow Obstacle Bypass & Kinematic Stop.
    // Evaluates clear-half bypass corridor 120-160 m early (clearance >= CombW + 1.2 m) with smooth
    // C^2 quintic transition; if track is blocked by multiple obstacles, feeds exact kinematic stop
    // gap/speed directly into v_gap_ttc (eliminating 200+ kph rear-end collisions).
    if (Field.bYellowFlagAhead && Field.NumYellowFlagObstacles > 0 && !LatOut.bInLaunchZipper
        && !(Input.LapCount == 0 && Input.TotalProgressM < 220.0 && !Field.YellowFlagObstacles[0].bRecovering))
    {
        constexpr double YellowBypassTriggerDistM = 185.0; // m: start C^2 bypass 120-185 m early
        constexpr double YellowBypassClearPadM    = 1.20;  // m: required lateral margin CombW + 1.2 m
        constexpr double YellowClusterSpanM       = 35.0;  // m: obstacles within 35 m form a joint block

        const FYellowFlagObstacle& PrimaryObs = Field.YellowFlagObstacles[0];
        if (PrimaryObs.DsM > 0.0 && PrimaryObs.DsM <= YellowFlagScanWindowM)
        {
            // Sample track half-width at the obstacle station so bypass stays strictly inside white lines.
            double ObsRefV = 50.0, ObsRefK = 0.0, ObsRefLat = 0.0, ObsHalfW = Input.RawHalfWidthM, ObsRefAcc = 0.0;
            if (Input.TrackPreview)
            {
                FTourAISpatialField::SampleTrackPreview(
                    *Input.TrackPreview, Ego.StationM + PrimaryObs.DsM, ObsRefV, ObsRefK, ObsRefLat, ObsHalfW, ObsRefAcc);
            }
            const double ObsSafeBoundM = FTourAISpatialField::ComputeLegalSafeHalfWidthM(
                ObsHalfW, Ego.HalfWidthM, 0.55);

            // Compute open lateral intervals around all yellow-flag obstacles in the primary cluster.
            double LeftClearRightEdgeM = ObsSafeBoundM;
            double RightClearLeftEdgeM = -ObsSafeBoundM;
            bool bLeftBlocked = false;
            bool bRightBlocked = false;
            double ClusterMinLeftBlockM = +ObsSafeBoundM;
            double ClusterMaxRightBlockM = -ObsSafeBoundM;

            for (int32 OIdx = 0; OIdx < Field.NumYellowFlagObstacles; ++OIdx)
            {
                const FYellowFlagObstacle& Obs = Field.YellowFlagObstacles[OIdx];
                if (Obs.DsM > PrimaryObs.DsM + YellowClusterSpanM) break;
                const double ReqClearM = Ego.HalfWidthM + Obs.HalfWidthM + YellowBypassClearPadM;
                ClusterMinLeftBlockM = FMath::Min(ClusterMinLeftBlockM, Obs.LateralM - ReqClearM);
                ClusterMaxRightBlockM = FMath::Max(ClusterMaxRightBlockM, Obs.LateralM + ReqClearM);
            }

            // Evaluate candidate left bypass [-ObsSafeBoundM, ClusterMinLeftBlockM] and right bypass [ClusterMaxRightBlockM, +ObsSafeBoundM].
            const bool bHasLeftCorridor = (ClusterMinLeftBlockM >= -ObsSafeBoundM + 0.10);
            const bool bHasRightCorridor = (ClusterMaxRightBlockM <= ObsSafeBoundM - 0.10);
            const double LeftCorridorWidthM = bHasLeftCorridor ? (ClusterMinLeftBlockM - (-ObsSafeBoundM)) : 0.0;
            const double RightCorridorWidthM = bHasRightCorridor ? (ObsSafeBoundM - ClusterMaxRightBlockM) : 0.0;

            const double PrimaryReqClearM = Ego.HalfWidthM + PrimaryObs.HalfWidthM + YellowBypassClearPadM;
            const bool bEgoClearNow = (FMath::Abs(Ego.LateralM - PrimaryObs.LateralM) >= PrimaryReqClearM);
            const bool bAnyClusterInPath = (Ego.LateralM > ClusterMinLeftBlockM && Ego.LateralM < ClusterMaxRightBlockM);

            if ((bHasLeftCorridor || bHasRightCorridor) && PrimaryObs.DsM <= YellowBypassTriggerDistM)
            {
                // Pick the wider / closer open bypass lane centered cleanly away from obstacle & white line.
                const double LeftTargetLatM = FMath::Clamp(
                    FMath::Min(ClusterMinLeftBlockM - 0.35, -ObsSafeBoundM + 0.5 * LeftCorridorWidthM),
                    -ObsSafeBoundM, ClusterMinLeftBlockM);
                const double RightTargetLatM = FMath::Clamp(
                    FMath::Max(ClusterMaxRightBlockM + 0.35, ObsSafeBoundM - 0.5 * RightCorridorWidthM),
                    ClusterMaxRightBlockM, ObsSafeBoundM);

                double ChosenBypassLatM = Input.PlannedLineLatM;
                if (bHasLeftCorridor && bHasRightCorridor)
                {
                    const double ScoreL = LeftCorridorWidthM - 0.25 * FMath::Abs(LeftTargetLatM - Ego.LateralM);
                    const double ScoreR = RightCorridorWidthM - 0.25 * FMath::Abs(RightTargetLatM - Ego.LateralM);
                    ChosenBypassLatM = (ScoreL >= ScoreR) ? LeftTargetLatM : RightTargetLatM;
                }
                else
                {
                    ChosenBypassLatM = bHasLeftCorridor ? LeftTargetLatM : RightTargetLatM;
                }

                // Command smooth early C^2 quintic bypass corridor (120-160 m smooth transition).
                const double SafeSpdY = FMath::Max(12.0, Ego.SpeedMps);
                const double NPrime0 = FMath::Clamp(Ego.LateralVelMps / SafeSpdY, -0.20, 0.20);
                const double NDoublePrime0 = FMath::Clamp(Mem.LatticeMem.LastLatCurvInvM, -0.015, 0.015);
                const double BypassPolyLenM = FMath::Clamp(PrimaryObs.DsM * 0.62, 30.0, 120.0);
                const double StepDsM = FMath::Max(0.25, SafeSpdY * SafeDt);
                Plan.TargetTrackLatM = FMath::Clamp(ChosenBypassLatM, -SafeHalfW, SafeHalfW);
                Plan.bUseTrackCenterlineLat = true;
                Plan.BlendRateMps = FMath::Clamp(FMath::Abs(Plan.TargetTrackLatM - Ego.LateralM) / FMath::Max(0.8, PrimaryObs.DsM / SafeSpdY), 2.2, 4.8);
                Plan.QuinticPoly = FQuinticLateralPoly::Solve(
                    Ego.LateralM, NPrime0, NDoublePrime0, Plan.TargetTrackLatM, 0.0, BypassPolyLenM);
                Plan.QuinticNextLatM = Plan.QuinticPoly.EvalPos(StepDsM);
                Plan.QuinticSlope = Plan.QuinticPoly.EvalSlope(StepDsM);
                Plan.QuinticCurvInvM = FMath::Clamp(Plan.QuinticPoly.EvalCurv(StepDsM), -0.018, 0.018);
                Plan.bHasQuinticPoly = true;
                Plan.Maneuver = EManeuverType::SafeRejoin;
                Plan.PrimaryOpponentIndex = PrimaryObs.CarIndex;
                Plan.bActive = true;
                Plan.bYellowFlagBypassing = true;

                // While still laterally overlapping the obstacle within stopping distance, also arm safety stop cap!
                if (!bEgoClearNow && bAnyClusterInPath && PrimaryObs.BumperGapM < 90.0)
                {
                    Plan.bYellowFlagBlocked = true;
                    Plan.YellowFlagStopGapM = PrimaryObs.BumperGapM;
                    Plan.YellowFlagObstacleSpeedMps = PrimaryObs.SpeedMps;
                }
            }
            else if (!bHasLeftCorridor && !bHasRightCorridor)
            {
                // Full track blocked by multiple obstacles: engage exact kinematic stopping distance in v_gap_ttc!
                Plan.bYellowFlagBlocked = true;
                Plan.YellowFlagStopGapM = PrimaryObs.BumperGapM;
                Plan.YellowFlagObstacleSpeedMps = PrimaryObs.SpeedMps;
                Plan.PrimaryOpponentIndex = PrimaryObs.CarIndex;
                Plan.bActive = true;
            }
            else if (bAnyClusterInPath && PrimaryObs.BumperGapM < 220.0)
            {
                // Obstacle > 185 m ahead but directly in path: pre-arm kinematic stop check if closing at 300+ kph.
                Plan.bYellowFlagBlocked = true;
                Plan.YellowFlagStopGapM = PrimaryObs.BumperGapM;
                Plan.YellowFlagObstacleSpeedMps = PrimaryObs.SpeedMps;
                Plan.bActive = true;
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. LAYER 2: STATION-ALIGNED STRING-STABLE LONGITUDINAL FOLLOWING
    //    Coupled seamlessly to the winning Frenet trajectory (releasing premature
    //    inline braking drag during open parallel pull-outs so passes complete!).
    // -------------------------------------------------------------------------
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
    const double HardBumperBufferM = FMath::Clamp(0.052 * Ego.SpeedMps, 1.85, (Ego.SpeedMps > 76.0) ? 3.85 : 2.95);

    const bool bNearStartGrid = (Input.TotalProgressM < 260.0)
        && ((Ego.StationM > TrackLenM * 0.85) || (Ego.StationM < 155.0));
    const double LaunchMetricM = bNearStartGrid
        ? ((Ego.StationM > TrackLenM * 0.5) ? (Ego.StationM - TrackLenM) : Ego.StationM)
        : Input.TotalProgressM;
    const bool bInLaunchHold = (Input.LapCount == 0)
        && (Input.RaceElapsedS >= 0.0) && (Input.TotalProgressM < 260.0)
        && (Input.RaceElapsedS < 4.6 || LaunchMetricM < 130.0)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25)
        && LatOut.bInLaunchZipper && !LatOut.bSideBySide;
    const FTacticalCircuitGraph* ActiveTopo = (Input.TrackPreview && Input.TrackPreview->HasTopology())
        ? Input.TrackPreview->Topology : nullptr;
    const double Lap1FunnelEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, 85.0, 560.0);
    const bool bLap1ZipperCompact = (Input.LapCount == 0) && (Input.TotalProgressM < Lap1FunnelEndM)
        && (FMath::Abs(Input.GridLateralOffsetM) > 0.25);
    const bool bLap1HairpinSurvival = (Horizon.RacePhase == ERacePhase::Lap1Survival)
        && (Horizon.bTightHairpinAhead || bLap1ZipperCompact);

    double SpeedCapMps = 0.0;
    double FollowAccelCmd = 100.0;
    double FollowLaneW = 0.0;
    double InlineTtc = 99.0;
    double InlineGap = 999.0;
    double LeadAccel = 0.0;
    double GapErr = 0.0;
    bool bHasLead = false;
    bool bHasContFollow = false;

    auto AccumulateFollow = [&](const FContinuousFollowOutput& FOut, double CandLaneW, double CandTtc, double CandGap, int32 OppIdx)
    {
        if (!bHasContFollow || FOut.SpeedEnvelopeMps < SpeedCapMps)
        {
            SpeedCapMps = FOut.SpeedEnvelopeMps;
        }
        if (!bHasContFollow || FOut.AccelCmdMps2 < FollowAccelCmd)
        {
            FollowAccelCmd = FOut.AccelCmdMps2;
            LeadAccel = FOut.LeadAccelLpfMps2;
            GapErr = FOut.GapErrorM;
            if (Plan.PrimaryOpponentIndex == INDEX_NONE) Plan.PrimaryOpponentIndex = OppIdx;
        }
        FollowLaneW = FMath::Max(FollowLaneW, CandLaneW);
        InlineTtc = FMath::Min(InlineTtc, FMath::Min(FOut.DirectTtcS, CandTtc));
        InlineGap = FMath::Min(InlineGap, CandGap);
        bHasLead = true;
        bHasContFollow = true;
    };

    if (bInLaunchHold)
    {
        // Standing-start launch corridor longitudinal protection strictly within ego's physical
        // grid column (W_inline = CombW + 0.55 m, smooth decay across [CombW + 0.15 m, CombW + 0.85 m]).
        // Adjacent staggered grid columns (|dn| ~ 3.5 m) remain completely unimpeded (Wave 1 Item 326).
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapArcM <= 0.25
                || Nb.InitialBumperGapM >= ManeuverDetail::FollowControlCal::LaunchBrakeGuardDistM) continue;
            const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
            if (!AheadCar) continue;
            const double AbsDn = FMath::Abs(AheadCar->LateralM - Ego.LateralM);
            const double CombW = Ego.HalfWidthM + AheadCar->HalfWidthM;
            const double FadeInnerM = CombW + ManeuverDetail::FollowControlCal::LaunchInlineFadeInnerMarginM;
            const double FadeOuterM = CombW + ManeuverDetail::FollowControlCal::LaunchInlineFadeOuterMarginM;
            const double InlineThresh = CombW + ManeuverDetail::FollowControlCal::LaunchInlineCorridorMarginM;
            if (AbsDn >= FadeOuterM) continue;

            const double ClosingMps = Ego.SpeedMps - AheadCar->SpeedMps;
            const bool bLeadBrk = (Nb.FilteredAccelMps2 < -0.6);
            const bool bCloseCoast = (Nb.FilteredAccelMps2 < -0.15 || ClosingMps > 0.65)
                && (AbsDn < FadeOuterM)
                && (Nb.InitialBumperGapM < ManeuverDetail::FollowControlCal::LaunchCloseCoastDistM);
            const double LaunchGuardM = bLeadBrk
                ? ManeuverDetail::FollowControlCal::LaunchBrakeGuardDistM
                : ManeuverDetail::FollowControlCal::LaunchCoastGuardDistM;
            if ((AbsDn < InlineThresh || bCloseCoast)
                && (Nb.InitialBumperGapM < HardBumperBufferM + 1.5 || bLeadBrk || bCloseCoast || (ClosingMps > 0.4 && Nb.InitialBumperGapM < LaunchGuardM))
                && Nb.InitialBumperGapM < LaunchGuardM)
            {
                const double LW = 1.0 - SmoothStepRange(FadeInnerM, FadeOuterM, AbsDn);
                if (LW <= 0.01) continue;
                const FContinuousFollowOutput LOut = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *AheadCar, Nb.InitialBumperGapArcM, HardBumperBufferM,
                    AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                    DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness,
                    bLeadBrk || bCloseCoast, Input.TrackPreview, C0, true, Input.TotalProgressM, Input.DifficultyTier);
                AccumulateFollow(LOut, LW, Nb.MinTtcS, Nb.InitialBumperGapArcM, AheadCar->CarIndex);
            }
        }
        if (bHasLead) Plan.Maneuver = EManeuverType::Drafting;
    }
    else if (LatOut.bSideBySide && Field.ClosestSideIdx != INDEX_NONE)
    {
        // Side-by-side longitudinal coordination:
        // - Straight / clean parallel: ZERO artificial yielding so faster/slipstreaming car completes pass!
        // - Yield ONLY on genuine 3-wide pinch, track-edge pinch, high-speed aero sweeper, tight hairpin
        //   door squeeze (AbsDn < W_comb + 0.65 m), or deadlock resolution (> 3.2 s trailing into corner).
        const FNeighborPrediction& SidePred = Field.Neighbors[Field.ClosestSideIdx];
        const FCarKinematicInput* ClosestSide = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, SidePred.CarIndex);
        if (ClosestSide)
        {
            const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);
            const double AbsDnSide = FMath::Abs(ClosestSide->LateralM - Ego.LateralM);
            const double SideCombW = Ego.HalfWidthM + ClosestSide->HalfWidthM;
            const double AbsUpcomingKSide = Input.MidCurvAbs;
            const bool bEgoTrailingOrTie = (SideDs > 0.35)
                || (FMath::Abs(SideDs) <= 0.15 && Ego.CarIndex > ClosestSide->CarIndex);

            // Side-by-Side Speed Preservation (Item 328 Wave 3):
            // NEVER apply SqueezeYieldCapMps drops when AbsDnSide >= SideCombW + 0.45 m (clean 2-wide!).
            // Cap any genuine squeeze yield to max(0.82 * ClosestSide.SpeedMps, ClosestSide.SpeedMps - 1.5)
            // so 2-wide duels never stall below minVRatio >= 0.72!
            const bool bCleanTwoWide = !LatOut.bTriggered3WideLift
                && (AbsDnSide >= SideCombW + FrenetLatticeCal::TwoWideCleanDoorPadM);
            const double AchievableLatClear = FMath::Abs(FMath::Clamp(Plan.TargetTrackLatM, -SafeHalfW, SafeHalfW) - ClosestSide->LateralM);
            const bool bTrackEdgePinch = !bCleanTwoWide && (AchievableLatClear < (SideCombW + 0.35));
            const bool bTightDoorSqueeze = !bCleanTwoWide
                && (AbsUpcomingKSide > 0.0095)
                && (AbsDnSide < SideCombW + FrenetLatticeCal::TwoWideCleanDoorPadM)
                && (SideDs > 0.40);
            const bool bVeryTightHairpinYield = !bCleanTwoWide
                && Horizon.bTightHairpinAhead && C0 && (C0->MinApexSpeedMps < 25.0)
                && (C0->DistToApexM <= 80.0) && bEgoTrailingOrTie
                && (bLap1HairpinSurvival || (AbsDnSide < SideCombW + FrenetLatticeCal::TwoWideCleanDoorPadM));
            const bool bHighSpeedSweeperYield = Horizon.bHighSpeedSweeperAhead && bEgoTrailingOrTie;

            double SqueezeYieldCapMps = 0.0;
            if (LatOut.bTriggered3WideLift)
            {
                const FCarKinematicInput* LeftSide = (Field.ClosestLeftSideIdx != INDEX_NONE)
                    ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Field.Neighbors[Field.ClosestLeftSideIdx].CarIndex) : nullptr;
                const FCarKinematicInput* RightSide = (Field.ClosestRightSideIdx != INDEX_NONE)
                    ? ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Field.Neighbors[Field.ClosestRightSideIdx].CarIndex) : nullptr;
                const double PeerMinV = (LeftSide && RightSide)
                    ? FMath::Min(LeftSide->SpeedMps, RightSide->SpeedMps) : ClosestSide->SpeedMps;
                const double DropMps = (LeftSide && RightSide) ? 2.4 : 1.8;
                SqueezeYieldCapMps = FMath::Max(
                    bLap1ZipperCompact ? 15.0 : 9.0,
                    FMath::Max(FrenetLatticeCal::SqueezeYieldMinSpeedFrac * PeerMinV, PeerMinV - DropMps));
            }
            else if (bHighSpeedSweeperYield)
            {
                // Cleanly slot single-file before high-speed aero sweepers (Eau Rouge / Raidillon)
                // while still staying >= 82% of rival speed so cars never stall!
                const double SweeperYieldFloorMps = FMath::Max(
                    FrenetLatticeCal::SqueezeYieldMinSpeedFrac * ClosestSide->SpeedMps,
                    ClosestSide->SpeedMps - FrenetLatticeCal::SweeperTwoWideYieldDropMps);
                SqueezeYieldCapMps = FMath::Max(bLap1ZipperCompact ? 13.5 : 8.0, SweeperYieldFloorMps);
            }
            else if ((bTrackEdgePinch && SideDs > -0.60) || bTightDoorSqueeze || bVeryTightHairpinYield
                || LatOut.bDeadlockResolved)
            {
                const bool bDoorContactRisk = (AbsDnSide < SideCombW + FrenetLatticeCal::SqueezeDoorContactPadM);
                const double EffMaxDropMps = bDoorContactRisk
                    ? FrenetLatticeCal::SqueezeDoorContactDropMps : FrenetLatticeCal::SqueezeYieldMaxDropMps;
                const double SafeYieldFloorMps = FMath::Max(
                    FrenetLatticeCal::SqueezeYieldMinSpeedFrac * ClosestSide->SpeedMps,
                    ClosestSide->SpeedMps - EffMaxDropMps);
                SqueezeYieldCapMps = FMath::Max(bLap1ZipperCompact ? 13.5 : 8.0, SafeYieldFloorMps);
            }

            if (SqueezeYieldCapMps > 0.0)
            {
                // AI 4.3 Wave 1: Deleted duplicate SqueezeYield InlineHairpinCrawlFloor clone;
                // single unified traffic-exit hairpin floor lives exclusively in EvaluateContinuousFollower!
                const double SideAccLpf = SidePred.FilteredAccelMps2;
                const double SideYieldRefAcc = FMath::Clamp(SideAccLpf * 0.55, -7.0, 0.0);
                SpeedCapMps = SqueezeYieldCapMps;
                FollowAccelCmd = SideYieldRefAcc + 1.45 * (SqueezeYieldCapMps - Ego.SpeedMps);
                FollowLaneW = 1.0;
                LeadAccel = SideAccLpf;
                GapErr = -1.0;
                bHasLead = (SideDs > 0.0);
                bHasContFollow = true;
            }

            const bool bDoorContactRiskAll = (AbsDnSide < SideCombW + FrenetLatticeCal::SqueezeDoorContactPadM);
            Plan.bTwoWideExitRelease = !bDoorContactRiskAll
                && !LatOut.bTriggered3WideLift
                && !LatOut.bDeadlockResolved
                && ((C0 && C0->bValid && C0->DistToExitM <= FrenetLatticeCal::TwoWideExitReleaseDistM
                        && Input.NearCurvAbs < FrenetLatticeCal::TwoWideExitReleaseMaxCurvInvM)
                    || (AbsUpcomingKSide < FrenetLatticeCal::TwoWideExitStraightCurvInvM));

            // Anti-rear-end guard against every car ACTUALLY ahead of Ego's front bumper in Ego's lane.
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapArcM <= 0.25 || Nb.InitialBumperGapM >= 34.0) continue;
                const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
                if (!AheadCar) continue;
                const double DnAhead = FMath::Abs(AheadCar->LateralM - Ego.LateralM);
                const double AheadCombW = Ego.HalfWidthM + AheadCar->HalfWidthM;
                const double LatPad = (AheadCar->CarIndex == ClosestSide->CarIndex)
                    ? 0.45 : (bLap1HairpinSurvival ? ManeuverDetail::FollowControlCal::Lap1HairpinSideAntiRearPadM : 0.60);
                const double DirectW = 1.0 - SmoothStepRange(AheadCombW + 0.15, AheadCombW + LatPad + 0.40, DnAhead);
                const double TtcW = (AheadCar->CarIndex == ClosestSide->CarIndex) ? 0.0 : (1.0 - SmoothStepRange(1.20, 2.20, Nb.MinTtcS));
                const double PackW = FMath::Max(DirectW, TtcW);
                if (PackW > 0.05)
                {
                    const FContinuousFollowOutput POut = ManeuverDetail::ComputeContinuousFollower(
                        Ego, *AheadCar, Nb.InitialBumperGapArcM, HardBumperBufferM, AbsUpcomingKSide,
                        CornerApproachWeight, CornerSeverity, DirtyAirDownforceScale, ComputedAeroDraft,
                        Input.DriverDNA.RacecraftBoldness, bLap1HairpinSurvival, Input.TrackPreview, C0,
                        bLap1ZipperCompact, Input.TotalProgressM, Input.DifficultyTier);
                    AccumulateFollow(POut, PackW, Nb.MinTtcS, Nb.InitialBumperGapArcM, AheadCar->CarIndex);
                }
            }
        }
    }
    else if (Field.ClosestAheadIdx != INDEX_NONE)
    {
        const FNeighborPrediction& AheadPred = Field.Neighbors[Field.ClosestAheadIdx];
        const FCarKinematicInput* ClosestAhead = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, AheadPred.CarIndex);
        if (ClosestAhead)
        {
            const double AbsDn = FMath::Abs(ClosestAhead->LateralM - Ego.LateralM);
            const double CombW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
            const double AheadGapArcM = AheadPred.InitialBumperGapArcM;
            const double AheadAccLpf = FMath::Clamp(AheadPred.FilteredAccelMps2, -16.0, 10.0);
            const bool bAheadBraking = (AheadAccLpf < (bLap1ZipperCompact ? -0.45 : -1.2));
            const bool bActivePassPlay = IsOffensivePlay(Plan.Maneuver) && (Plan.Maneuver != EManeuverType::DummyFeint) && (LatOut.PassSign != 0);

            // Wave 3 pass-completion release (Item 328): retires legacy bNoOverlapTurnInGate swerves!
            // Committed parallel attackers (C1/C2/C7) release premature inline drag smoothly so they carry
            // full slipstream & late-braking speed into the corner; only a graceful same-side turn-in abort
            // (DistToApexM <= 28 m && gap > 2.5 m) smoothly re-engages longitudinal yielding on Ego's side.
            const bool bEgoOnPassSide = bActivePassPlay
                && ((LatOut.PassSign > 0 && Ego.LateralM > ClosestAhead->LateralM)
                    || (LatOut.PassSign < 0 && Ego.LateralM < ClosestAhead->LateralM));
            const double RelLatClosingMps = (Ego.LateralM > ClosestAhead->LateralM)
                ? (AheadPred.LateralVelMps - Ego.LateralVelMps)
                : (Ego.LateralVelMps - AheadPred.LateralVelMps);
            const double ClosingOnAheadMps = FMath::Max(0.0, Ego.SpeedMps - ClosestAhead->SpeedMps);
            const double TargetClearOfLeadM = FMath::Abs(Plan.TargetTrackLatM - ClosestAhead->LateralM);
            const double LatRemToClearM = FMath::Max(0.0, (CombW + 0.25) - AbsDn);
            const double PullOutTimeToClearS = LatRemToClearM / FMath::Max(2.2, Plan.BlendRateMps);
            const bool bModerateBrakeClearing = bActivePassPlay && (AheadAccLpf > -6.5) && !LatOut.bGracefulTurnInAbort
                && (TargetClearOfLeadM >= CombW + 0.65)
                && (AbsDn >= CombW - 0.15) && (RelLatClosingMps < -0.35)
                && (AheadGapArcM > HardBumperBufferM + 0.90);
            // Smooth straight-line clear-before-bumper release (zero binary -1.2 m/s^2 step cliff!):
            // Only releases inline follower while still inline (AbsDn ~ 0) on straights/gentle entries
            // (|K| < 0.0055) with smooth lead-accel blend; mid-corner inline following stays 100% C^1 continuous!
            const double StraightClearCurvW = 1.0 - SmoothStepRange(0.0035, 0.0070, AbsUpcomingKGlobal);
            const double LeadNotHardBrkW = SmoothStepRange(-3.0, -0.4, AheadAccLpf);
            const double ClearBeforeBumperW = (bActivePassPlay && !LatOut.bGracefulTurnInAbort
                && (TargetClearOfLeadM >= CombW + 0.65)
                && (AheadGapArcM > HardBumperBufferM + ClosingOnAheadMps * PullOutTimeToClearS + 0.60))
                ? (StraightClearCurvW * LeadNotHardBrkW)
                : 0.0;
            const bool bParallelPassEstablished = !LatOut.bGracefulTurnInAbort
                && (bModerateBrakeClearing
                    || (bEgoOnPassSide && ((AbsDn >= CombW + 0.35 && RelLatClosingMps < 0.70)
                        || (AheadAccLpf > -5.0 && AbsDn >= CombW + 0.15 && RelLatClosingMps < -0.25))));

            const double ClearInnerM = bActivePassPlay ? (CombW - 0.10) : (CombW + 0.35);
            const double ClearOuterM = bActivePassPlay ? (CombW + 0.55) : (CombW + 1.45);
            const double DirectLaneW = 1.0 - SmoothStepRange(ClearInnerM, ClearOuterM, AbsDn);
            const double TtcConvW = bParallelPassEstablished ? 0.0 : (1.0 - SmoothStepRange(1.25, 2.40, AheadPred.MinTtcS));
            const double BrakeOverlapW = (!bParallelPassEstablished && AheadPred.bPredictedOverlap)
                ? (SmoothStepRange(5.0, 10.5, -AheadAccLpf) * (1.0 - SmoothStepRange(0.5, 2.2, AheadPred.MinLatClearanceM)))
                : 0.0;
            // Two-tier Lap 1 hairpin funnel guard (Item 329 Wave 4):
            // Tier 1 (inline AbsDn < CombW + 1.15 m): full collision-avoidance continuous follower.
            // Tier 2 (adjacent staggered column AbsDn in [CombW + 0.35, 6.4 m]): smooth pace-matching
            // funnel cap floored at >= 78% of hairpin apex speed — prevents both 8-car La Source
            // contacts AND 31-33 kph cross-column accordion braking stalls!
            double InlineFunnelW = 0.0;
            double AdjFunnelW = 0.0;
            if (bLap1HairpinSurvival && !LatOut.bInLaunchZipper && AheadGapArcM > 0.25)
            {
                using namespace ManeuverDetail::FollowControlCal;
                const double FunnelTriggerW = FMath::Max(
                    SmoothStepRange(0.25, 1.5, -AheadAccLpf),
                    1.0 - SmoothStepRange(5.0, 11.0, AheadGapArcM));
                InlineFunnelW = (1.0 - SmoothStepRange(
                    CombW + HairpinFunnelInlineInnerPadM, CombW + HairpinFunnelInlineOuterPadM, AbsDn))
                    * FunnelTriggerW;
                if (AbsDn >= CombW + 0.35)
                {
                    AdjFunnelW = (1.0 - SmoothStepRange(HairpinFunnelAdjInnerM, HairpinFunnelAdjOuterM, AbsDn))
                        * FunnelTriggerW;
                }
            }
            const double BaseLaneW = FMath::Clamp(FMath::Max(FMath::Max(DirectLaneW, TtcConvW), FMath::Max(BrakeOverlapW, InlineFunnelW)), 0.0, 1.0);
            const double RawLaneW = bParallelPassEstablished
                ? 0.0 : (BaseLaneW * (1.0 - ClearBeforeBumperW));
            const double FollowHorizonM = FMath::Clamp(1.05 * Ego.SpeedMps, 40.0, 105.0);
            const double RangeFadeW = 1.0 - SmoothStepRange(FollowHorizonM - 12.0, FollowHorizonM, AheadGapArcM);
            const double LaneW = RawLaneW * RangeFadeW;

            if (LaneW > 0.01)
            {
                const double EffBufferM = HardBumperBufferM + (bLap1ZipperCompact ? 0.20 : 0.0);
                FContinuousFollowOutput MOut = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *ClosestAhead, AheadGapArcM, EffBufferM,
                    AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                    DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness,
                    bLap1HairpinSurvival, Input.TrackPreview, C0, bLap1ZipperCompact, Input.TotalProgressM, Input.DifficultyTier);
                MOut.SpeedEnvelopeMps += 45.0 * (1.0 - LaneW) * (1.0 - LaneW);
                // When the rival is laterally separated in the adjacent staggered column on Lap 1
                // hairpin entry (AbsDn >= CombW + 0.55 m), floor the continuous cap at the non-stall
                // hairpin funnel pace so TtcConvW alone cannot trigger a 31 kph accordion cascade.
                if (bLap1HairpinSurvival && AbsDn >= CombW + 0.55 && AheadGapArcM > HardBumperBufferM)
                {
                    using namespace ManeuverDetail::FollowControlCal;
                    const double ApexRefMps = (C0 && C0->bValid && C0->MinApexSpeedMps > 10.0)
                        ? C0->MinApexSpeedMps : HairpinFunnelMinApexFloorMps;
                    const double NonStallFloorMps = FMath::Max(
                        HairpinFunnelMinApexFrac * ApexRefMps,
                        HairpinFunnelLeadSpeedFrac * ClosestAhead->SpeedMps);
                    MOut.SpeedEnvelopeMps = FMath::Max(MOut.SpeedEnvelopeMps, NonStallFloorMps);
                    MOut.AccelCmdMps2 = FMath::Max(MOut.AccelCmdMps2,
                        FMath::Clamp(AheadAccLpf * 0.75 + 1.15 * (NonStallFloorMps - Ego.SpeedMps), HairpinFunnelMaxBrakeMps2, 4.0));
                }
                AccumulateFollow(MOut, LaneW, AheadPred.MinTtcS, AheadGapArcM, ClosestAhead->CarIndex);
            }
            if (AdjFunnelW > 0.05 && !bParallelPassEstablished)
            {
                using namespace ManeuverDetail::FollowControlCal;
                const double AdjEffW = AdjFunnelW * RangeFadeW;
                if (AdjEffW > 0.05)
                {
                    const double ApexRefMps = (C0 && C0->bValid && C0->MinApexSpeedMps > 10.0)
                        ? C0->MinApexSpeedMps : HairpinFunnelMinApexFloorMps;
                    const double FunnelPaceCapMps = FMath::Max(
                        HairpinFunnelMinApexFrac * ApexRefMps,
                        HairpinFunnelLeadSpeedFrac * ClosestAhead->SpeedMps);
                    FContinuousFollowOutput AdjOut;
                    AdjOut.bActive = true;
                    AdjOut.SpeedEnvelopeMps = FunnelPaceCapMps + 25.0 * (1.0 - AdjEffW) * (1.0 - AdjEffW);
                    AdjOut.AccelCmdMps2 = FMath::Clamp(
                        AheadAccLpf * 0.75 + 1.15 * (FunnelPaceCapMps - Ego.SpeedMps),
                        HairpinFunnelMaxBrakeMps2, 4.0);
                    AdjOut.LeadAccelLpfMps2 = AheadAccLpf;
                    AdjOut.GapErrorM = FMath::Max(0.0, AheadGapArcM - HardBumperBufferM);
                    AdjOut.DirectTtcS = AheadPred.MinTtcS;
                    AccumulateFollow(AdjOut, AdjEffW, AheadPred.MinTtcS, AheadGapArcM, ClosestAhead->CarIndex);
                }
            }

            // Item 352 AI 4.2 Wave 3: Removed artificial bCutbackSetupCap acceleration ceiling
            // so genuine C7 Over-Under switchback attackers square off the corner and accelerate
            // unobstructed past tight inside defenders (protected by continuous follower & Hard CBF).

            // Multi-car guard against any other car directly in our chosen trajectory lane (e.g. ClosestInlineAhead
            // or a 3rd car blocking the passing lane).
            for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
            {
                const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestAhead->CarIndex || Nb.InitialDsM <= 0.0
                    || Nb.InitialBumperGapArcM <= 0.25 || Nb.InitialBumperGapArcM >= 38.0) continue;
                const FCarKinematicInput* OtherAhead = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
                if (!OtherAhead) continue;
                const double OtherCombW = Ego.HalfWidthM + OtherAhead->HalfWidthM;
                const double DnToTarget = FMath::Abs(OtherAhead->LateralM - Plan.TargetTrackLatM);
                const double DnToEgo = FMath::Abs(OtherAhead->LateralM - Ego.LateralM);
                const double OtherLaneW = FMath::Max(
                    1.0 - SmoothStepRange(OtherCombW + 0.15, OtherCombW + 0.90, DnToTarget),
                    1.0 - SmoothStepRange(OtherCombW + 0.15, OtherCombW + 0.90, DnToEgo))
                    * (1.0 - SmoothStepRange(28.0, 38.0, Nb.InitialBumperGapArcM));
                if (OtherLaneW > 0.08)
                {
                    FContinuousFollowOutput OOut = ManeuverDetail::ComputeContinuousFollower(
                        Ego, *OtherAhead, Nb.InitialBumperGapArcM, HardBumperBufferM,
                        AbsUpcomingKGlobal, CornerApproachWeight, CornerSeverity,
                        DirtyAirDownforceScale, ComputedAeroDraft, Input.DriverDNA.RacecraftBoldness,
                        bLap1HairpinSurvival, Input.TrackPreview, C0, bLap1ZipperCompact, Input.TotalProgressM, Input.DifficultyTier);
                    if (bLap1HairpinSurvival && DnToEgo >= OtherCombW + 0.55 && Nb.InitialBumperGapArcM > HardBumperBufferM)
                    {
                        using namespace ManeuverDetail::FollowControlCal;
                        const double ApexRefMps = (C0 && C0->bValid && C0->MinApexSpeedMps > 10.0)
                            ? C0->MinApexSpeedMps : HairpinFunnelMinApexFloorMps;
                        const double NonStallFloorMps = FMath::Max(
                            HairpinFunnelMinApexFrac * ApexRefMps,
                            HairpinFunnelLeadSpeedFrac * OtherAhead->SpeedMps);
                        OOut.SpeedEnvelopeMps = FMath::Max(OOut.SpeedEnvelopeMps, NonStallFloorMps);
                    }
                    AccumulateFollow(OOut, OtherLaneW, Nb.MinTtcS, Nb.InitialBumperGapArcM, OtherAhead->CarIndex);
                }
            }

            // Pillar 2 dwell hysteresis for Drafting <-> StrategicYield label stability (zero 30 Hz chatter).
            if (Plan.Maneuver == EManeuverType::Drafting || (Plan.Maneuver == EManeuverType::Clear && bHasContFollow))
            {
                const bool bHardYield = bHasContFollow
                    && ((FollowAccelCmd < -3.6 && Ego.SpeedMps > SpeedCapMps - 0.5)
                        || (AheadGapArcM < HardBumperBufferM + 0.90));
                const bool bCalmFollow = !bHasContFollow
                    || (FollowAccelCmd > -1.8 && AheadGapArcM > HardBumperBufferM + 2.2);
                if (bHardYield && !Mem.bWasYielding)
                {
                    Mem.bWasYielding = true;
                    Mem.FollowStateHoldS = 0.40;
                }
                else if (bCalmFollow && Mem.bWasYielding && Mem.FollowStateHoldS <= 0.0)
                {
                    Mem.bWasYielding = false;
                    Mem.FollowStateHoldS = 0.40;
                }
                if (bHasContFollow || Horizon.bStayInTowBeforePullOut)
                {
                    Plan.Maneuver = Mem.bWasYielding ? EManeuverType::StrategicYield : EManeuverType::Drafting;
                    Plan.bActive = true;
                }
            }
        }
    }

    Plan.SpeedCapMps = bHasContFollow ? SpeedCapMps : 0.0;
    Plan.FollowAccelCmdMps2 = bHasContFollow ? FollowAccelCmd : 0.0;
    Plan.FollowLaneWeight = bHasContFollow ? FollowLaneW : 0.0;
    Plan.InlineTtcS = InlineTtc;
    Plan.InlineBumperGapM = InlineGap;
    Plan.LeadAccelMps2 = LeadAccel;
    Plan.GapErrorM = GapErr;
    Plan.bHasLongitudinalLead = bHasLead;
    Plan.bHasContinuousFollow = bHasContFollow;

    // Post-launch multi-car low-speed deadlock detector & front-most car release (Item 350 AI 4.2 Wave 1):
    // If Ego stalls < 20 kph (5.56 m/s) in multi-car traffic past 350 m with open inline track ahead (>= 6.5 m)
    // and no overlapped side rival nose-ahead, accumulate SlowDeadlockTimerS; once > 1.5 s, release Ego's
    // speed cap & follow/CBF ceiling to >= 8.5 m/s so slow chicanes (Spa Bus Stop) break lockups cleanly!
    bool bDeadlockFrontRelease = false;
    {
        using namespace ManeuverDetail::FollowControlCal;
        double MinInlineFrontGapM = 999.0;
        bool bSideRivalAhead = false;
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            const double CombW = Ego.HalfWidthM + Nb.HalfWidthM;
            if (Nb.InitialDsM > 0.0 && FMath::Abs(Nb.InitialDnM) < CombW + 0.60)
            {
                MinInlineFrontGapM = FMath::Min(MinInlineFrontGapM, Nb.InitialBumperGapArcM);
            }
            if (Nb.bLongitudinalOverlapNow
                && (Nb.InitialDsM > 0.15 || (FMath::Abs(Nb.InitialDsM) <= 0.15 && Nb.CarIndex < Ego.CarIndex)))
            {
                bSideRivalAhead = true;
            }
        }
        const double FirstCornerPostLaunchM = ComputeLap1FirstCornerFunnelEndM(
            ActiveTopo, 85.0, InlineHairpinCrawlPostLaunchProgressM);
        const bool bPostLaunch = (Input.TotalProgressM >= FirstCornerPostLaunchM);
        const bool bOpenInlineAhead = (MinInlineFrontGapM >= SlowDeadlockOpenAheadGapM);
        const bool bSlowMultiCarStall = bPostLaunch
            && (Ego.SpeedMps < SlowDeadlockSpeedThreshMps)
            && (Field.NumNeighbors > 0)
            && bOpenInlineAhead
            && !bSideRivalAhead;
        if (bSlowMultiCarStall)
        {
            Mem.SlowDeadlockTimerS += SafeDt;
        }
        else if (Mem.SlowDeadlockTimerS > SlowDeadlockPersistS
            && bPostLaunch && bOpenInlineAhead && !bSideRivalAhead
            && Ego.SpeedMps < SlowDeadlockReleaseSpeedMps)
        {
            // Keep release latched until Ego smoothly accelerates up to SlowDeadlockReleaseSpeedMps.
            Mem.SlowDeadlockTimerS = FMath::Max(Mem.SlowDeadlockTimerS, SlowDeadlockPersistS + SlowDeadlockReleaseHysteresisS);
        }
        else
        {
            Mem.SlowDeadlockTimerS = 0.0;
        }
        bDeadlockFrontRelease = (Mem.SlowDeadlockTimerS > SlowDeadlockPersistS)
            && bPostLaunch && bOpenInlineAhead && !bSideRivalAhead;
        if (bDeadlockFrontRelease)
        {
            if (Plan.SpeedCapMps > 0.0 && Plan.SpeedCapMps < SlowDeadlockReleaseSpeedMps)
            {
                Plan.SpeedCapMps = SlowDeadlockReleaseSpeedMps;
            }
            if (Plan.bHasContinuousFollow)
            {
                const double ReleaseAcc = SlowDeadlockReleaseAccelGainPerS * (SlowDeadlockReleaseSpeedMps - Ego.SpeedMps);
                Plan.FollowAccelCmdMps2 = FMath::Max(Plan.FollowAccelCmdMps2, ReleaseAcc);
            }
        }
    }

    // -------------------------------------------------------------------------
    // 5. LAYER 3C: NON-BYPASSABLE HARD CBF & FIA SAFETY FILTER
    //    Guarantees rival stopping-distance ellipsoid + FIA track-limits corridor
    //    + all 4 FIA Rules of Engagement before any command reaches FRacingDriver.
    // -------------------------------------------------------------------------
    if (!bInLaunchHold)
    {
        const double EgoPeakBrakeMps2 = (Input.TrackPreview && Input.TrackPreview->PeakBrakeDecelMps2 > 1.0)
            ? Input.TrackPreview->PeakBrakeDecelMps2 : FrenetLatticeCal::CbfFallbackBrakeDecelMps2;
        const double EgoPeakLatMps2 = (Input.TrackPreview && Input.TrackPreview->PeakLatAccelMps2 > 1.0)
            ? Input.TrackPreview->PeakLatAccelMps2 : FrenetLatticeCal::CbfFallbackLatAccelMps2;
        FCbfPlanFilterInput CbfIn;
        CbfIn.Ego = Ego;
        CbfIn.SpatialField = Input.SpatialField;
        CbfIn.TrackHalfWidthM = Input.RawHalfWidthM;
        CbfIn.SafeHalfWidthM = SafeHalfW;
        CbfIn.PlannedLineLatM = Input.PlannedLineLatM;
        CbfIn.UpcomingAbsCurvInvM = AbsUpcomingKGlobal;
        CbfIn.MaxLatAccelMps2 = EgoPeakLatMps2;
        CbfIn.MaxBrakeDecelMps2 = EgoPeakBrakeMps2;
        CbfIn.Dt = SafeDt;
        CbfIn.bPreserveExactPlannedLine = FMath::IsNearlyEqual(Plan.TargetTrackLatM, Input.PlannedLineLatM, 1.e-6)
            && (Plan.FiaFlags == 0);
        CbfIn.bIsSideBySide = Plan.bSideBySide;
        CbfIn.bCommittedParallelPass = IsOffensivePlay(Plan.Maneuver) && (Plan.Maneuver != EManeuverType::DummyFeint);

        const FCbfPlanFilterOutput CbfOut = FTourAISafetyCBF::FilterPlan(
            CbfIn, Plan.TargetTrackLatM,
            bHasContFollow ? Plan.FollowAccelCmdMps2 : 100.0,
            Plan.SpeedCapMps);

        if (CbfOut.bTrackBarrierActive || CbfOut.bCarBarrierActive)
        {
            Plan.TargetTrackLatM = CbfOut.SafeTrackLatM;
        }
        if (CbfOut.bLongitudinalCbfActive)
        {
            // AI 4.3 Wave 1: Deleted duplicate CBF InlineHairpinCrawlFloor clone;
            // single unified exit floor lives exclusively in EvaluateContinuousFollower!
            const double EffCbfMaxAcc = CbfOut.CbfMaxAccelMps2;
            const double EffCbfSpeedCap = CbfOut.CbfSpeedCapMps;

            if (!Plan.bHasContinuousFollow || EffCbfMaxAcc < Plan.FollowAccelCmdMps2)
            {
                Plan.FollowAccelCmdMps2 = EffCbfMaxAcc;
                Plan.FollowLaneWeight = FMath::Max(Plan.FollowLaneWeight, 0.90);
                Plan.bHasContinuousFollow = true;
                Plan.bHasLongitudinalLead = true;
                Plan.bActive = true;
            }
            if (EffCbfSpeedCap > 0.0 && (Plan.SpeedCapMps <= 0.0 || EffCbfSpeedCap < Plan.SpeedCapMps))
            {
                Plan.SpeedCapMps = EffCbfSpeedCap;
            }
        }
        if (bDeadlockFrontRelease)
        {
            using namespace ManeuverDetail::FollowControlCal;
            if (Plan.SpeedCapMps > 0.0 && Plan.SpeedCapMps < SlowDeadlockReleaseSpeedMps)
            {
                Plan.SpeedCapMps = SlowDeadlockReleaseSpeedMps;
            }
            if (Plan.bHasContinuousFollow)
            {
                const double ReleaseAcc = SlowDeadlockReleaseAccelGainPerS * (SlowDeadlockReleaseSpeedMps - Ego.SpeedMps);
                Plan.FollowAccelCmdMps2 = FMath::Max(Plan.FollowAccelCmdMps2, ReleaseAcc);
            }
        }

        const double PreSafetyLatM = Plan.TargetTrackLatM;
        EnforceFIAContract(Input, Mem, Plan);
        // Keep C^2 quintic execution polynomial strictly synchronized with CBF / FIA safety clamps
        // so Hard CBF & FIA rules are NEVER bypassed by a pre-clamp polynomial (Item 329 Wave 4).
        if (Plan.bHasQuinticPoly && FMath::Abs(Plan.TargetTrackLatM - PreSafetyLatM) > 1.e-4)
        {
            const double SafeSpd = FMath::Max(5.0, Ego.SpeedMps);
            const double NPrime0 = FMath::Clamp(Ego.LateralVelMps / FMath::Max(10.0, Ego.SpeedMps), -0.22, 0.22);
            const double NDoublePrime0 = FMath::Clamp(Mem.LatticeMem.LastLatCurvInvM, -0.020, 0.020);
            const double PolyLen = FMath::Max(15.0, Plan.QuinticPoly.LengthM);
            Plan.QuinticPoly = FQuinticLateralPoly::Solve(
                Ego.LateralM, NPrime0, NDoublePrime0, Plan.TargetTrackLatM, 0.0, PolyLen);
            const double StepDsM = FMath::Max(0.25, SafeSpd * SafeDt);
            Plan.QuinticNextLatM = Plan.QuinticPoly.EvalPos(StepDsM);
            Plan.QuinticSlope = Plan.QuinticPoly.EvalSlope(StepDsM);
            Plan.QuinticCurvInvM = FMath::Clamp(Plan.QuinticPoly.EvalCurv(StepDsM), -0.020, 0.020);
            Mem.LatticeMem.LastLatCurvInvM = Plan.QuinticCurvInvM;
        }
    }

    // Mark committed physics-legal attack push for direct passing plays (O1/O2/O3) or nose-ahead
    // side-by-side duels (never active for O4 OverUnderCutback slow-in switchbacks, launch hold,
    // 3-wide lift, deadlock yield, or defensive plays!).
    const bool bIsDirectAttackPlay = (Plan.Maneuver == EManeuverType::SlipstreamLatePullInside
        || Plan.Maneuver == EManeuverType::InsideLateBrakeDive
        || Plan.Maneuver == EManeuverType::OutsideSweepMomentum);
    Plan.bCommittedAttack = !bInLaunchHold && !LatOut.bTriggered3WideLift && !LatOut.bDeadlockResolved
        && (bIsDirectAttackPlay || LatOut.bAttackLeadingDuel);

    Mem.ActiveManeuver = Plan.Maneuver;
    Mem.ActiveLaneSlot = Plan.LaneSlot;
    Mem.LastDesiredOffsetM = bInLaunchHold ? 0.0 : (Plan.TargetTrackLatM - Input.PlannedLineLatM);
    return Plan;
}
}
