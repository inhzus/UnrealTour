#include "TourAIManeuverEngine.h"

namespace TourAI
{
namespace ManeuverDetail
{
    // AI 4.5 Pillar 4: Compact physical control parameters for continuous longitudinal following & safety
    // (reduced from 195 fields across FManeuverExecConfig + FFollowControlConfig to 28 physical parameters).
    struct FFollowControlConfig
    {
        // Constant-time-headway H_inf string-stable spacing [SI]
        double TimeHeadwayHighBoldS;
        double TimeHeadwayHighCautiousS;
        double TimeHeadwayMedBoldS;
        double TimeHeadwayMedCautiousS;
        double TimeHeadwayLowBoldS;
        double TimeHeadwayLowCautiousS;
        double HardBufSpeedSlopeS;
        double HardBufMinM;
        double HardBufMaxNormM;
        double HardBufMaxHighM;
        double MinCircuitApexFloorMps;
        double DirtyAirFeedforwardWeight;
        double StraightCoastDecelMps2;

        // Station-anticipated lead braking horizon [SI]
        double AiLeadHorizonMinM;
        double AiLeadHorizonTimeS;
        double HumanLeadHorizonMinM;
        double HumanLeadHorizonTimeS;

        // Yellow-flag bypass & slow-deadlock escape [SI]
        double YellowBypassTriggerDistM;
        double YellowBypassClearPadM;
        double SlowDeadlockSpeedMps;
        double SlowDeadlockPersistS;
        double SlowDeadlockOpenGapM;
        double SlowDeadlockReleaseSpeedMps;

        // Single-file pinch yield floors [SI]
        double YieldMinSpeedFrac;
        double YieldMaxDropMps;
        double SweeperYieldDropMps;
        double DoorContactDropMps;
        double FollowHysteresisS;
    };

    inline constexpr FFollowControlConfig FCfg = {
        .TimeHeadwayHighBoldS       = 0.11,
        .TimeHeadwayHighCautiousS   = 0.17,
        .TimeHeadwayMedBoldS        = 0.22,
        .TimeHeadwayMedCautiousS    = 0.28,
        .TimeHeadwayLowBoldS        = 0.35,
        .TimeHeadwayLowCautiousS    = 0.45,
        .HardBufSpeedSlopeS         = 0.052,
        .HardBufMinM                = 1.85,
        .HardBufMaxNormM            = 2.95,
        .HardBufMaxHighM            = 3.85,
        .MinCircuitApexFloorMps     = 6.0,
        .DirtyAirFeedforwardWeight  = 0.35,
        .StraightCoastDecelMps2     = 3.2,
        .AiLeadHorizonMinM          = 18.0,
        .AiLeadHorizonTimeS         = 0.35,
        .HumanLeadHorizonMinM       = 28.0,
        .HumanLeadHorizonTimeS      = 0.55,
        .YellowBypassTriggerDistM   = 185.0,
        .YellowBypassClearPadM      = 1.20,
        .SlowDeadlockSpeedMps       = 5.56,
        .SlowDeadlockPersistS       = 0.90,
        .SlowDeadlockOpenGapM       = 5.50,
        .SlowDeadlockReleaseSpeedMps = 8.50,
        .YieldMinSpeedFrac          = 0.82,
        .YieldMaxDropMps            = 1.50,
        .SweeperYieldDropMps        = 3.50,
        .DoorContactDropMps         = 2.40,
        .FollowHysteresisS          = 0.40
    };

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
            FTourAISpatialField::SampleTrackPreview(*TrackPreview, Ahead.StationM, LeadV0, LeadK0, LeadLat0, LeadHw0, LeadAcc0);
            double EgoV0 = 0.0, EgoK0 = 0.0, EgoLat0 = 0.0, EgoHw0 = 7.2, EgoAcc0 = 0.0;
            FTourAISpatialField::SampleTrackPreview(*TrackPreview, Ego.StationM, EgoV0, EgoK0, EgoLat0, EgoHw0, EgoAcc0);

            Ctx.LeadPlanAccelMps2 = FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(*TrackPreview, Ahead);
            Ctx.LeadPlanSpeedMps = LeadV0;
            Ctx.EgoPlanSpeedMps = EgoV0;

            double ApexFloorMps = LeadV0;
            const double BrakeLookM = FMath::Clamp((Ahead.SpeedMps * Ahead.SpeedMps) / 22.0, 20.0, 140.0);
            for (double Frac : { 0.25, 0.50, 0.75, 1.0 })
            {
                double SV = 0.0, SK = 0.0, SLat = 0.0, SHw = 7.2, SAcc = 0.0;
                FTourAISpatialField::SampleTrackPreview(*TrackPreview, Ahead.StationM + BrakeLookM * Frac, SV, SK, SLat, SHw, SAcc);
                ApexFloorMps = FMath::Min(ApexFloorMps, SV);
            }
            if (C0 && C0->bValid && C0->DistToExitM > 0.0 && C0->DistToBrakeM < 140.0)
                ApexFloorMps = FMath::Min(ApexFloorMps, C0->MinApexSpeedMps);

            Ctx.CornerApexRefMps = FMath::Max(FCfg.MinCircuitApexFloorMps, ApexFloorMps);
            Ctx.LeadApexFloorMps = FMath::Clamp(ApexFloorMps, FCfg.MinCircuitApexFloorMps, FMath::Max(FCfg.MinCircuitApexFloorMps, Ahead.SpeedMps));
            Ctx.bHasPlan = true;
        }
        else if (C0 && C0->bValid && C0->MinApexSpeedMps > 0.0)
        {
            Ctx.CornerApexRefMps = FMath::Max(FCfg.MinCircuitApexFloorMps, C0->MinApexSpeedMps);
            Ctx.LeadApexFloorMps = FMath::Min(Ahead.SpeedMps, C0->MinApexSpeedMps);
        }
        return Ctx;
    }

    inline FContinuousFollowOutput ComputeContinuousFollower(
        const FCarKinematicInput& Ego,
        const FCarKinematicInput& Ahead,
        double GapArcM, double HardBumperBufferM, double AbsUpcomingK,
        double CornerApproachWeight, double CornerSeverity,
        double DirtyAirDownforceScale, double AeroDraft, double RacecraftBoldness,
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
        if (DifficultyTier < 2 && TrackPreview && TrackPreview->VehicleCapability.bValid && TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2 > 1.0)
            In.EgoPeakBrakeDecelMps2 = TrackPreview->VehicleCapability.EffectiveBrakeDecelMps2;
        else
            In.EgoPeakBrakeDecelMps2 = (TrackPreview && TrackPreview->PeakBrakeDecelMps2 > 1.0) ? TrackPreview->PeakBrakeDecelMps2 : 0.0;
        if (TrackPreview && TrackPreview->WetnessField.IsWetActive())
        {
            const double MuWet = FMath::Max(0.30, TrackPreview->QueryWetMuRatio(Ego.StationM, Ego.LateralM, true));
            const double BaseBrk = (In.EgoPeakBrakeDecelMps2 > 1.0) ? In.EgoPeakBrakeDecelMps2 : FrenetLatticeCal::Cfg.CbfFallbackBrakeDecelMps2;
            In.EgoPeakBrakeDecelMps2 = FMath::Max(4.5, BaseBrk * MuWet);
        }

        if (TrackPreview && TrackPreview->HasTopology())
        {
            const double PostLaunchM = ComputeLap1FirstCornerFunnelEndM(TrackPreview->Topology, 85.0, 350.0);
            In.TotalProgressM = (TotalProgressM >= PostLaunchM) ? FMath::Max(TotalProgressM, 350.0) : FMath::Min(TotalProgressM, 349.0);
        }
        else
        {
            In.TotalProgressM = TotalProgressM;
        }
        In.bHasTrackPlan = Ctx.bHasPlan;
        In.bTightCornerMode = bTightCornerMode;
        In.bCompactPackStart = bCompactPackStart;
        In.DifficultyTier = DifficultyTier;
        if (TrackPreview && TrackPreview->WetnessField.IsWetActive() && AeroDraft > 1.e-4)
        {
            const double LeadWet = TrackPreview->WetnessField.QuerySurfaceWetnessAndGrip(Ahead.StationM, Ahead.LateralM).WetnessFrac;
            In.SprayFactor = FTourAISpatialField::ComputeSprayFactor(AeroDraft, LeadWet, Ahead.SpeedMps);
        }
        return FTourAIManeuverEngine::EvaluateContinuousFollower(In);
    }
}

double FTourAIManeuverEngine::SampleAnticipatedLeadPlanAccel(
    const FTrackPreviewView& TrackPreview,
    const FCarKinematicInput& Ahead)
{
    using namespace ManeuverDetail;
    if (!TrackPreview.HasSamples()) return 0.0;

    double LeadV0 = 0.0, LeadK0 = 0.0, LeadLat0 = 0.0, LeadHw0 = 7.2, MinPlanAcc = 0.0;
    FTourAISpatialField::SampleTrackPreview(TrackPreview, Ahead.StationM, LeadV0, LeadK0, LeadLat0, LeadHw0, MinPlanAcc);

    const double SafeV = FMath::Max(0.0, Ahead.SpeedMps);
    const double FwdSpanM = Ahead.bIsHuman
        ? FMath::Max(FCfg.HumanLeadHorizonMinM, FCfg.HumanLeadHorizonTimeS * SafeV)
        : FMath::Max(FCfg.AiLeadHorizonMinM, FCfg.AiLeadHorizonTimeS * SafeV);
    const double BackSpanM = 0.55 * FwdSpanM;
    for (int32 K = 1; K <= 6; ++K)
    {
        double SV = 0.0, SK = 0.0, SLat = 0.0, SHw = 7.2, SAcc = 0.0;
        FTourAISpatialField::SampleTrackPreview(TrackPreview, Ahead.StationM + FwdSpanM * (double(K) / 6.0), SV, SK, SLat, SHw, SAcc);
        MinPlanAcc = FMath::Min(MinPlanAcc, SAcc);
    }
    for (int32 K = 1; K <= 3; ++K)
    {
        double SV = 0.0, SK = 0.0, SLat = 0.0, SHw = 7.2, SAcc = 0.0;
        FTourAISpatialField::SampleTrackPreview(TrackPreview, Ahead.StationM - BackSpanM * (double(K) / 3.0), SV, SK, SLat, SHw, SAcc);
        MinPlanAcc = FMath::Min(MinPlanAcc, SAcc);
    }
    return MinPlanAcc;
}

FContinuousFollowOutput FTourAIManeuverEngine::EvaluateContinuousFollower(const FContinuousFollowInput& In)
{
    using namespace ManeuverDetail;

    FContinuousFollowOutput Out;
    Out.bActive = true;

    const FCarKinematicInput& Ego = In.Ego;
    const FCarKinematicInput& Ahead = In.Ahead;
    const double GapArcM = In.GapArcM;
    const double HardBufM = In.HardBumperBufferM;

    const double LeadAcc = FMath::Clamp(Ahead.bHasFilteredAccel ? Ahead.FilteredAccelMps2 : Ahead.AccelMps2, -21.0, 9.0);
    Out.LeadAccelLpfMps2 = LeadAcc;

    const double BaseApexFloorMps = FMath::Clamp(In.LeadApexFloorMps, 0.0, FMath::Max(0.0, Ahead.SpeedMps));
    double EffLeadPlanBrakeMps2 = 0.0;
    if (In.bHasTrackPlan)
    {
        const double RefApex = FMath::Max(FCfg.MinCircuitApexFloorMps, In.LeadApexFloorMps);
        EffLeadPlanBrakeMps2 = FMath::Min(0.0, In.LeadPlanAccelMps2) * SmoothStepRange(0.35 * RefApex, 0.65 * RefApex, Ahead.SpeedMps);
    }
    const double DeltaLeadAccUnexp = FMath::Min(0.0, LeadAcc - EffLeadPlanBrakeMps2);
    Out.DeltaLeadAccUnexpectedMps2 = DeltaLeadAccUnexp;

    const double ClosingMps = Ego.SpeedMps - Ahead.SpeedMps;
    const double CurvW = SmoothStepRange(0.0025, 0.0110, In.AbsUpcomingK);
    const double CornerW = FMath::Clamp(FMath::Max(CurvW, In.CornerApproachWeight), 0.0, 1.0);
    const double LeadBrakeW = SmoothStepRange(0.45, 2.80, -LeadAcc);
    const double UnexpBrakeSmooth = 0.5 * (-DeltaLeadAccUnexp + FMath::Sqrt(DeltaLeadAccUnexp * DeltaLeadAccUnexp + 1.0));
    const double UnexpBrakeW = SmoothStepRange(0.45, 2.80, -DeltaLeadAccUnexp);

    const double FlatOutSweeperW = SmoothStepRange(-2.2, -1.0, LeadAcc)
        * (In.bHasTrackPlan ? SmoothStepRange(-2.2, -1.0, In.LeadPlanAccelMps2) : 1.0)
        * (1.0 - SmoothStepRange(0.0065, 0.0110, In.AbsUpcomingK));

    const double Bold = FMath::Clamp(In.RacecraftBoldness, 0.0, 1.0);
    double HeadwayS = (In.DifficultyTier >= 2)
        ? (In.bCompactPackStart ? FCfg.TimeHeadwayHighBoldS : FMath::Lerp(FCfg.TimeHeadwayHighCautiousS, FCfg.TimeHeadwayHighBoldS, Bold))
        : ((In.DifficultyTier == 1)
            ? (In.bCompactPackStart ? FCfg.TimeHeadwayMedBoldS : FMath::Lerp(FCfg.TimeHeadwayMedCautiousS, FCfg.TimeHeadwayMedBoldS, Bold))
            : (In.bCompactPackStart ? FCfg.TimeHeadwayLowBoldS : FMath::Lerp(FCfg.TimeHeadwayLowCautiousS, FCfg.TimeHeadwayLowBoldS, Bold)));
    const double Spray = FMath::Clamp(In.SprayFactor, 0.0, 1.0);
    if (Spray > 1.e-4)
        HeadwayS += FMath::Lerp(WetGripCal::SprayHeadwayAddMaxS, WetGripCal::SprayHeadwayAddMinS, Bold) * Spray;

    const double FlowBufM = In.bCompactPackStart ? 0.60 : FMath::Lerp(0.80, 1.40, FMath::Clamp(In.CornerSeverity, 0.0, 1.0));
    const double EffCornerPadW = CornerW * (1.0 - FlatOutSweeperW);
    const double DesiredGapM = HardBufM + FMath::Lerp(0.35, FlowBufM, EffCornerPadW) + HeadwayS * Ego.SpeedMps
        + (In.bCompactPackStart ? 0.04 : 0.08) * UnexpBrakeSmooth * (1.0 + 0.35 * In.AeroDraft);
    Out.DesiredGapM = DesiredGapM;
    Out.GapErrorM = GapArcM - DesiredGapM;

    const double HighDraftBrkW = SmoothStepRange(6.0, 11.0, -DeltaLeadAccUnexp) * SmoothStepRange(0.20, 0.55, In.AeroDraft);
    const double DraftReact = FMath::Lerp(0.10, 0.32, HighDraftBrkW) + 0.10 * Spray;
    const double ReactDistM = (0.22 * UnexpBrakeW + 0.08 * EffCornerPadW + DraftReact * In.AeroDraft) * FMath::Max(0.0, ClosingMps) + 0.030 * UnexpBrakeSmooth;
    const double SafeGapM = FMath::Max(0.0, GapArcM - HardBufM - ReactDistM);

    double StraightBrake = 0.0, CornerBrake = 0.0;
    if (In.EgoPeakBrakeDecelMps2 > 1.0)
    {
        StraightBrake = In.EgoPeakBrakeDecelMps2;
        CornerBrake = In.EgoPeakBrakeDecelMps2 * (In.bTightCornerMode ? 0.56 : FMath::Lerp(0.68, 0.52, SmoothStepRange(0.006, 0.016, In.AbsUpcomingK)));
    }
    else
    {
        StraightBrake = FMath::Lerp(15.2, 13.4, SmoothStepRange(68.0, 78.0, Ego.SpeedMps));
        CornerBrake = In.bTightCornerMode ? 9.4 : FMath::Lerp(11.6, 8.8, SmoothStepRange(0.006, 0.016, In.AbsUpcomingK));
    }
    const double RawPlanBrk = In.bHasTrackPlan ? FMath::Clamp(-In.LeadPlanAccelMps2, 0.0, 21.0) : 0.0;
    const double PlanBrkCap = (In.EgoPeakBrakeDecelMps2 > 1.0) ? FMath::Min(RawPlanBrk, StraightBrake) : RawPlanBrk;
    const double EgoMaxBrake = FMath::Max(FMath::Lerp(StraightBrake, CornerBrake, CurvW), PlanBrkCap) * In.DirtyAirDownforceScale;

    const double CoastDecel = FMath::Lerp(FCfg.StraightCoastDecelMps2 * In.DirtyAirDownforceScale, EgoMaxBrake, CornerW);
    const double VKinCoast = Ahead.SpeedMps + FMath::Sqrt(FMath::Max(0.0, 2.0 * CoastDecel * SafeGapM));

    const double UnexpStopW = SmoothStepRange(2.5, 8.0, -DeltaLeadAccUnexp);
    Out.UnexpStopWeight = UnexpStopW;
    const double RefApexStall = FMath::Max(FCfg.MinCircuitApexFloorMps, In.LeadApexFloorMps);
    const double MovingW = (BaseApexFloorMps > 1.e-3) ? SmoothStepRange(0.40 * RefApexStall, 0.55 * RefApexStall, Ahead.SpeedMps) : 0.0;
    const double VFloorEff = FMath::Lerp(FMath::Min(BaseApexFloorMps, FMath::Max(0.0, Ahead.SpeedMps - 2.0)), BaseApexFloorMps * (1.0 - 0.35 * UnexpStopW), MovingW);

    const double EffLeadDecel = FMath::Max(FMath::Max(0.0, -LeadAcc), FMath::Max(1.e-3, EgoMaxBrake));
    const double LeadRelV = FMath::Max(0.0, Ahead.SpeedMps - VFloorEff);
    const double VKinBrake = VFloorEff + FMath::Sqrt(FMath::Max(0.0, 2.0 * EgoMaxBrake * (SafeGapM + (LeadRelV * LeadRelV) / (2.0 * EffLeadDecel))));

    double VKin = FMath::Lerp(VKinCoast, VKinBrake, LeadBrakeW);
    const double CrawlApexRef = (In.CornerApexRefMps > FCfg.MinCircuitApexFloorMps) ? In.CornerApexRefMps : RefApexStall;
    const double CrawlMinEgo = (In.TotalProgressM >= 350.0) ? 3.0 : 8.0;
    const bool bHairpinCrawlFloor = (In.bTightCornerMode || In.AbsUpcomingK >= 0.008)
        && (CrawlApexRef <= 28.0) && (Ego.SpeedMps >= CrawlMinEgo)
        && ((GapArcM > 1.50 && LeadAcc > -1.0) || (In.bCompactPackStart && GapArcM > 1.85))
        && (Ahead.SpeedMps >= 0.62 * CrawlApexRef);
    const double CrawlFloorMps = 0.68 * CrawlApexRef;

    if (GapArcM < HardBufM)
    {
        const double Pen = FMath::Clamp(HardBufM - FMath::Max(0.0, GapArcM), 0.0, HardBufM);
        double CloseCap = (In.bCompactPackStart && Ahead.SpeedMps >= 12.0)
            ? FMath::Max(0.80 * Ahead.SpeedMps, Ahead.SpeedMps - 1.15 * Pen)
            : FMath::Max(4.0, Ahead.SpeedMps - 1.8 * Pen - 0.5 * SmoothStepRange(0.0, 0.6, Pen));
        if (bHairpinCrawlFloor) CloseCap = FMath::Max(CloseCap, CrawlFloorMps);
        VKin = FMath::Min(VKin, CloseCap);
    }
    if (bHairpinCrawlFloor) VKin = FMath::Max(VKin, CrawlFloorMps);
    Out.SpeedEnvelopeMps = VKin;

    const double FfProxNeg = 1.0 - SmoothStepRange(DesiredGapM + 2.0, DesiredGapM + 8.0, GapArcM);
    const double LeadAccFf = (LeadAcc < 0.0)
        ? (DeltaLeadAccUnexp * FfProxNeg)
        : (LeadAcc * SmoothStepRange(-1.5, 1.0, Out.GapErrorM));
    const double OpenStrRelax = (1.0 - EffCornerPadW) * (1.0 - UnexpBrakeW);
    const double SurplusFade = FMath::Lerp(1.0, 0.25, SmoothStepRange(1.5, 7.5, Out.GapErrorM));
    const double CloseDampW = FMath::Lerp(
        FMath::Lerp(1.0, SurplusFade, 1.0 - SmoothStepRange(2.5, 6.0, -DeltaLeadAccUnexp)),
        1.0 - SmoothStepRange(2.0, 10.0, Out.GapErrorM), OpenStrRelax);
    const double KsEff = (Out.GapErrorM >= 0.0) ? FMath::Lerp(0.55, 0.90, OpenStrRelax) : 0.48;
    const double EffGapErrM = (Out.GapErrorM >= 0.0) ? Out.GapErrorM : (-3.0 * FMath::Tanh(-Out.GapErrorM / 3.0));

    double SpatialDvCredit = 0.0;
    if (In.bHasTrackPlan && In.EgoPlanSpeedMps > In.LeadPlanSpeedMps)
    {
        SpatialDvCredit = (In.EgoPlanSpeedMps - In.LeadPlanSpeedMps) * SmoothStepRange(0.5, 3.5, Out.GapErrorM)
            * (1.0 - SmoothStepRange(VKin - 3.0, VKin - 0.5, Ego.SpeedMps)) * (1.0 - UnexpStopW);
    }
    const double RelVTrack = FMath::Min(0.0, (Ahead.SpeedMps - Ego.SpeedMps) + SpatialDvCredit) + FMath::Max(0.0, Ahead.SpeedMps - Ego.SpeedMps);
    const double ATrack = LeadAccFf + (1.40 * CloseDampW) * RelVTrack + KsEff * EffGapErrM;
    const double BarrierLeadFf = FMath::Lerp(DeltaLeadAccUnexp * FfProxNeg, FMath::Min(0.0, LeadAcc), SmoothStepRange(-1.5, 1.0, Ego.SpeedMps - VKin));
    double AccelCmd = FMath::Min(ATrack, BarrierLeadFf + 1.75 * (VKin - Ego.SpeedMps));

    const double NoEarlyBrakeW = FMath::Max(
        (1.0 - SmoothStepRange(0.0020, 0.0055, In.AbsUpcomingK)) * SmoothStepRange(1.0, 2.0, Out.GapErrorM),
        FlatOutSweeperW * SmoothStepRange(2.0, 3.0, GapArcM - HardBufM))
        * SmoothStepRange(0.75, 1.50, VKin - Ego.SpeedMps) * (1.0 - UnexpStopW);
    if (AccelCmd < 0.0 && NoEarlyBrakeW > 0.0) AccelCmd = FMath::Lerp(AccelCmd, 0.0, NoEarlyBrakeW);
    if (bHairpinCrawlFloor && Ego.SpeedMps <= CrawlFloorMps + 0.5)
        AccelCmd = FMath::Max(AccelCmd, 1.25 * (CrawlFloorMps - Ego.SpeedMps));
    Out.AccelCmdMps2 = AccelCmd;

    const double EffGapM = FMath::Max(0.0, GapArcM - 0.5 * HardBufM);
    const double RelAcc = FMath::Max(0.0, (Ego.bHasFilteredAccel ? Ego.FilteredAccelMps2 : Ego.AccelMps2) - LeadAcc);
    double KinTtcS = PhysConst.LargeTimeS;
    if (RelAcc > 0.5)
    {
        const double T = (-ClosingMps + FMath::Sqrt(FMath::Max(0.0, ClosingMps * ClosingMps + 2.0 * RelAcc * EffGapM))) / RelAcc;
        if (T >= 0.0) KinTtcS = T;
    }
    else if (ClosingMps > 0.25)
    {
        KinTtcS = EffGapM / ClosingMps;
    }
    if (GapArcM < HardBufM * 0.92 && ClosingMps > -0.25) KinTtcS = FMath::Min(KinTtcS, 0.50);
    Out.DirectTtcS = KinTtcS;
    return Out;
}

// =============================================================================
// SINGLE AUTHORITATIVE FIA RULES OF ENGAGEMENT ENFORCER (Rules 1-4 executed once)
// =============================================================================

void FTourAIManeuverEngine::EnforceFIAContract(
    const FManeuverEvalInput& Input,
    const FManeuverMemory& Memory,
    FManeuverPlan& InOutPlan)
{
    if (!Input.SpatialField) return;

    const FSpatialField& Field = *Input.SpatialField;
    const FCarKinematicInput& Ego = Input.Ego;
    const double SafeHalfW = Input.SafeHalfWidthM;
    const FHorizonCornerRef* C0 = (Input.Horizon && Input.Horizon->NumCorners > 0 && Input.Horizon->Corners[0].bValid)
        ? &Input.Horizon->Corners[0] : nullptr;

    // FIA Rule 1: Zero moving under straight-line braking toward any rear rival within 22 m.
    const double PlanDeltaLat = InOutPlan.TargetTrackLatM - Ego.LateralM;
    const bool bHoldingStraight = (FMath::Abs(PlanDeltaLat) <= 0.05) || (InOutPlan.BlendRateMps <= 1.e-3);
    const bool bBeforeTurnIn = (Input.NearCurvAbs < FrenetLatticeCal::Cfg.FiaRule1MaxStraightCurvInvM)
        && ((C0 ? C0->DistToEntryM : PhysConst.LargeDistM) > FrenetLatticeCal::Cfg.FiaRule1MinDistToEntryM);
    const bool bInStraightBrake = bBeforeTurnIn && (Ego.AccelMps2 < -2.5);
    const bool bDefendBraking = bBeforeTurnIn && (Ego.AccelMps2 < -1.2)
        && IsDefensivePlay(InOutPlan.Maneuver) && (InOutPlan.Maneuver != EManeuverType::ExitProtectionDefense) && !bHoldingStraight;
    const bool bOffensiveOrClean = IsOffensivePlay(InOutPlan.Maneuver)
        || (InOutPlan.Maneuver == EManeuverType::DirtyAirEscape) || (InOutPlan.Maneuver == EManeuverType::StrategicYield);

    if (!bOffensiveOrClean && !bHoldingStraight && (bInStraightBrake || bDefendBraking))
    {
        const double CurOffM = FMath::Abs(Ego.LateralM - Input.PlannedLineLatM);
        const double TgtOffM = FMath::Abs(InOutPlan.TargetTrackLatM - Input.PlannedLineLatM);
        const bool bMovingOffPlan = (TgtOffM > 0.35) && (TgtOffM > CurOffM + 0.10);
        for (int32 I = 0; I < Field.NumNeighbors; ++I)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[I];
            if (Nb.InitialDsM >= 0.0 || Nb.InitialBumperGapM > FrenetLatticeCal::Cfg.FiaRule1RearRivalMaxGapM) continue;
            const bool bTowardRear = (PlanDeltaLat * Nb.InitialDnM > 0.0) && (FMath::Abs(PlanDeltaLat) > 0.15);
            if (bDefendBraking || (bInStraightBrake && bTowardRear && bMovingOffPlan && !InOutPlan.bSideBySide))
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

    // FIA Rule 2: Max 1 defensive move per straight.
    if (IsDefensivePlay(InOutPlan.Maneuver) && (InOutPlan.Maneuver != EManeuverType::ExitProtectionDefense)
        && !bHoldingStraight && Memory.DefendMovesUsedThisStraight >= 1 && Memory.DefendHoldTimerS <= 0.0)
    {
        InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
        InOutPlan.Maneuver = EManeuverType::Clear;
        InOutPlan.TargetTrackLatM = Input.PlannedLineLatM;
        InOutPlan.DefendShiftAppliedM = 0.0;
        InOutPlan.bActive = false;
    }

    // FIA Rule 3: Anti-dive-bomb guard strictly at true turn-in with no overlap (smooth existing-side yield).
    if (InOutPlan.Maneuver == EManeuverType::InsideLateBrakeDive && Field.ClosestAheadIdx != INDEX_NONE)
    {
        const FNeighborPrediction& Ahead = Field.Neighbors[Field.ClosestAheadIdx];
        const bool bAtTurnIn = Input.bHasTrackSamples
            && ((C0 && C0->DistToApexM <= FrenetLatticeCal::Cfg.FiaRule3TurnInApexDistM) || Input.NearCurvAbs >= 0.0085);
        const double CombW = Ego.HalfWidthM + Ahead.HalfWidthM;
        const bool bNoOverlapDive = (Ahead.InitialBumperGapM > 2.20 && FMath::Abs(Ahead.InitialDnM) < CombW + 0.20)
            || (Ahead.InitialBumperGapM > 4.20);
        if (bAtTurnIn && bNoOverlapDive)
        {
            InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedDiveBombNoOverlap);
            InOutPlan.Maneuver = EManeuverType::StrategicYield;
            const double SafeYieldBnd = FMath::Max(1.5, SafeHalfW - 0.90);
            InOutPlan.TargetTrackLatM = FMath::Clamp(Ego.LateralM, -SafeYieldBnd, SafeYieldBnd);
            InOutPlan.bUseTrackCenterlineLat = true;
            InOutPlan.BlendRateMps = 1.6;
            if (const FCarKinematicInput* AheadCar = ManeuverDetail::FindKinCar(Input.AllCars, Input.NumCars, Ahead.CarIndex))
            {
                const double HardBuf = FMath::Clamp(ManeuverDetail::FCfg.HardBufSpeedSlopeS * Ego.SpeedMps, ManeuverDetail::FCfg.HardBufMinM, ManeuverDetail::FCfg.HardBufMaxNormM);
                const double DirtyDf = 1.0 - ManeuverDetail::FCfg.DirtyAirFeedforwardWeight * (1.0 - FMath::Clamp(Field.Wake.TotalDownforceScale, 0.65, 1.0));
                const FContinuousFollowOutput YOut = ManeuverDetail::ComputeContinuousFollower(
                    Ego, *AheadCar, Ahead.InitialBumperGapArcM, HardBuf, FMath::Abs(Input.UpcomingSignedCurvInvM),
                    0.75, 0.65, DirtyDf, Field.Wake.DraftFactor, Input.DriverDNA.RacecraftBoldness, true, Input.TrackPreview, C0, false);
                if (YOut.SpeedEnvelopeMps > 0.0 && (InOutPlan.SpeedCapMps <= 0.0 || YOut.SpeedEnvelopeMps < InOutPlan.SpeedCapMps))
                {
                    InOutPlan.SpeedCapMps = YOut.SpeedEnvelopeMps;
                    InOutPlan.FollowAccelCmdMps2 = YOut.AccelCmdMps2;
                    InOutPlan.FollowLaneWeight = 1.0;
                    InOutPlan.InlineTtcS = FMath::Min(YOut.DirectTtcS, Ahead.MinTtcS);
                    InOutPlan.InlineBumperGapM = Ahead.InitialBumperGapArcM;
                    InOutPlan.bHasContinuousFollow = true;
                    InOutPlan.bHasLongitudinalLead = true;
                    InOutPlan.LeadAccelMps2 = YOut.LeadAccelLpfMps2;
                    InOutPlan.GapErrorM = YOut.GapErrorM;
                }
            }
        }
    }

    // FIA Rule 4: Mandatory 1-car-width + 0.65 m door margin when overlapped.
    const double FiaDoorM = FrenetLatticeCal::Cfg.FiaMandatoryDoorMarginM;
    for (int32 I = 0; I < Field.NumNeighbors; ++I)
    {
        const FNeighborPrediction& Nb = Field.Neighbors[I];
        if (!Nb.bLongitudinalOverlapNow) continue;
        const double RivalLatM = Ego.LateralM + Nb.InitialDnM;
        const double MinSpaceM = Ego.HalfWidthM + Nb.HalfWidthM + FiaDoorM;
        const bool bRivalLeft = (RivalLatM < Ego.LateralM) || (FMath::IsNearlyEqual(RivalLatM, Ego.LateralM, 0.05) && Ego.CarIndex > Nb.CarIndex);
        if (bRivalLeft)
        {
            const double MinAllowed = FMath::Min(SafeHalfW, RivalLatM + MinSpaceM);
            if (InOutPlan.TargetTrackLatM < MinAllowed - 0.02) { InOutPlan.TargetTrackLatM = MinAllowed; InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::EnforcedOneCarWidth); }
        }
        else
        {
            const double MaxAllowed = FMath::Max(-SafeHalfW, RivalLatM - MinSpaceM);
            if (InOutPlan.TargetTrackLatM > MaxAllowed + 0.02) { InOutPlan.TargetTrackLatM = MaxAllowed; InOutPlan.FiaFlags |= ToMask(EFIAEnforcementFlags::EnforcedOneCarWidth); }
        }
    }

    if (!(FMath::IsNearlyEqual(InOutPlan.TargetTrackLatM, Input.PlannedLineLatM, 1.e-6) && InOutPlan.FiaFlags == 0))
    {
        InOutPlan.TargetTrackLatM = FMath::Clamp(InOutPlan.TargetTrackLatM, -SafeHalfW, SafeHalfW);
    }
}

FManeuverPlan FTourAIManeuverEngine::Evaluate(
    const FManeuverEvalInput& Input,
    FManeuverMemory& Mem)
{
    using namespace ManeuverDetail;

    FManeuverPlan Plan;
    Plan.TargetTrackLatM = Input.PlannedLineLatM;
    Plan.BlendRateMps = PhysConst.DefaultBlendRateMps;

    if (!Input.SpatialField || !Input.Horizon) return Plan;

    const FSpatialField& Field = *Input.SpatialField;
    const FTacticalHorizonPlan& Horizon = *Input.Horizon;
    const FCarKinematicInput& Ego = Input.Ego;
    const FManeuverPersonalityInput& Pers = Input.Personality;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    const double SafeHalfW = Input.SafeHalfWidthM;
    const double TrackLenM = Input.TrackLengthM;
    const double AbsUpcomingK = FMath::Abs(Input.UpcomingSignedCurvInvM);
    const double AeroDraft = Field.Wake.DraftFactor;
    const double DirtyDfScale = 1.0 - FCfg.DirtyAirFeedforwardWeight * (1.0 - FMath::Clamp(Field.Wake.TotalDownforceScale, 0.65, 1.0));
    const FHorizonCornerRef* C0 = (Horizon.NumCorners > 0 && Horizon.Corners[0].bValid) ? &Horizon.Corners[0] : nullptr;

    // 1. Tick persistent hysteresis timers & per-corner FIA resets.
    Mem.HoldTimerS = FMath::Max(0.0, Mem.HoldTimerS - SafeDt);
    Mem.AttackCommitTimerS = FMath::Max(0.0, Mem.AttackCommitTimerS - SafeDt);
    if (Mem.AttackCommitTimerS <= 0.0 || Horizon.bHighSpeedSweeperAhead)
    {
        Mem.AttackCommitTimerS = 0.0; Mem.CommittedPassSign = 0; Mem.CommittedTargetId = INDEX_NONE;
    }
    Mem.DefendHoldTimerS = FMath::Max(0.0, Mem.DefendHoldTimerS - SafeDt);
    Mem.DummyFeintTimerS = FMath::Max(0.0, Mem.DummyFeintTimerS - SafeDt);
    Mem.SwitchbackArmedTimerS = FMath::Max(0.0, Mem.SwitchbackArmedTimerS - SafeDt);
    Mem.ExitProtectTimerS = FMath::Max(0.0, Mem.ExitProtectTimerS - SafeDt);
    Mem.FollowStateHoldS = FMath::Max(0.0, Mem.FollowStateHoldS - SafeDt);

    const FNeighborPrediction* BehindPred = (Field.ClosestBehindIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestBehindIdx] : nullptr;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : PhysConst.HugeCost;

    const bool bCornerAdvanced = (Horizon.ActiveCornerId != INDEX_NONE) && (Mem.LastDefenseResetCornerId != INDEX_NONE)
        && (Horizon.ActiveCornerId != Mem.LastDefenseResetCornerId);
    if (bCornerAdvanced || (!Input.bHasTrackSamples && (AbsUpcomingK > 0.0065 || !BehindPred || BestBehindGapM > 38.0)))
    {
        Mem.DefendMovesUsedThisStraight = 0;
        Mem.LastDefenseResetCornerId = Horizon.ActiveCornerId;
    }
    if (Horizon.ActiveCornerId != INDEX_NONE && Mem.LastFeintResetCornerId != INDEX_NONE && Horizon.ActiveCornerId != Mem.LastFeintResetCornerId)
    {
        Mem.DummyFeintsUsedThisStraight = 0;
        Mem.LastFeintResetCornerId = Horizon.ActiveCornerId;
    }
    const bool bEstablishedInsideHold = (Mem.DefendMovesUsedThisStraight >= 1) && (FMath::Abs(Ego.LateralM - Input.PlannedLineLatM) >= 1.0);
    if ((Ego.AccelMps2 < -1.2 && !bEstablishedInsideHold) || !BehindPred || BestBehindGapM < 4.0 || Input.NearCurvAbs > 0.0065)
        Mem.DefendHoldTimerS = 0.0;

    // 1b. Blue Flag & Qualifying Flying-Lap Courtesy detection.
    const FCarKinematicInput* BlueFlagLeader = nullptr;
    bool bBlueFlagYieldActive = false;
    if (Input.AllCars && Input.NumCars > 1 && !Ego.bFinishedRace)
    {
        double BestTriggerM = PhysConst.HugeCost;
        for (int32 K = 0; K < Input.NumCars; ++K)
        {
            const FCarKinematicInput& Other = Input.AllCars[K];
            if (Other.CarIndex == Ego.CarIndex || Other.bRecovering) continue;
            const bool bRaceBlue = (Ego.LapsBehind > Other.LapsBehind)
                || (TrackLenM > 1.0 && (Other.TotalProgressM - Ego.TotalProgressM) >= BlueFlagCal::Cfg.LappedProgressRatio * TrackLenM);
            const bool bQualiBlue = (!Ego.bOnTimedFlyingLap && Other.bOnTimedFlyingLap);
            if (!bRaceBlue && !bQualiBlue) continue;

            const double Ds = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLenM);
            const double CombLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Ds);
            const double GapM = FMath::Abs(Ds) - CombLen;
            const double MaxAppM = bQualiBlue ? BlueFlagCal::Cfg.QualiApproachTriggerM : BlueFlagCal::Cfg.ApproachTriggerDistM;
            const bool bWasYield = Mem.bBlueFlagActive && (Mem.BlueFlagLeaderCarIndex == Other.CarIndex);
            if ((Ds <= 0.0 && GapM <= MaxAppM) || (FMath::Abs(Ds) <= CombLen + 0.80) || (bWasYield && Ds > 0.0 && GapM < BlueFlagCal::Cfg.ClearAheadDistM))
            {
                if (FMath::Abs(Ds) < BestTriggerM) { BestTriggerM = FMath::Abs(Ds); BlueFlagLeader = &Other; bBlueFlagYieldActive = true; }
            }
        }
    }
    if (!bBlueFlagYieldActive) { Mem.bBlueFlagActive = false; Mem.BlueFlagLeaderCarIndex = INDEX_NONE; Mem.BlueFlagYieldSign = 0; }
    else { Mem.DefendHoldTimerS = 0.0; Mem.ExitProtectTimerS = 0.0; }

    const bool bDisableAttackDefense = Input.bDisableAttackDefense || Ego.bFinishedRace;

    // 2. Layer 3B: Evaluate 9-Candidate C^2 Frenet Lattice (with Launch Homotopy & Reciprocal Corridor).
    FLatticeEvalInput LatIn;
    LatIn.Ego = Ego; LatIn.AllCars = Input.AllCars; LatIn.NumCars = Input.NumCars;
    LatIn.TrackLengthM = TrackLenM; LatIn.SafeHalfWidthM = SafeHalfW; LatIn.RawHalfWidthM = Input.RawHalfWidthM;
    LatIn.PlannedLineLatM = Input.PlannedLineLatM; LatIn.UpcomingSignedCurvInvM = Input.UpcomingSignedCurvInvM;
    LatIn.NearCurvAbs = Input.NearCurvAbs; LatIn.MidCurvAbs = Input.MidCurvAbs;
    LatIn.GridLateralOffsetM = Input.GridLateralOffsetM; LatIn.RaceElapsedS = Input.RaceElapsedS;
    LatIn.TotalProgressM = Input.TotalProgressM; LatIn.LapCount = Input.LapCount; LatIn.Dt = SafeDt;
    LatIn.bHasTrackSamples = Input.bHasTrackSamples;
    LatIn.FollowingGapTimeS = Pers.FollowingGapTimeS; LatIn.MinFollowGapM = Pers.MinFollowGapM;
    LatIn.OvertakeCommitThresholdMps = Pers.OvertakeCommitThresholdMps; LatIn.InsideDiveBias = Pers.InsideDiveBias;
    LatIn.DefenseAssertiveness = Pers.DefenseAssertiveness; LatIn.SideBySideClearanceM = Pers.SideBySideClearanceM;
    LatIn.DriverDNA = Input.DriverDNA; LatIn.SpatialField = Input.SpatialField; LatIn.Horizon = Input.Horizon;
    LatIn.TrackPreview = Input.TrackPreview;
    LatIn.PrevChosenPassSign = Mem.ChosenPassSign; LatIn.PrevTargetCarIndex = Mem.TargetCarIndex;
    LatIn.PrevHoldTimerS = Mem.HoldTimerS; LatIn.PrevAttackCommitTimerS = Mem.AttackCommitTimerS;
    LatIn.PrevCommittedPassSign = Mem.CommittedPassSign; LatIn.PrevCommittedTargetId = Mem.CommittedTargetId;
    LatIn.PrevDefendHoldTimerS = Mem.DefendHoldTimerS; LatIn.PrevDefendShiftM = Mem.DefendShiftM;
    LatIn.PrevLastDesiredOffsetM = Mem.LastDesiredOffsetM; LatIn.DefendMovesUsedThisStraight = Mem.DefendMovesUsedThisStraight;
    LatIn.PrevActiveManeuver = Mem.ActiveManeuver; LatIn.PrevDummyFeintTimerS = Mem.DummyFeintTimerS;
    LatIn.PrevDummyFeintSign = Mem.DummyFeintSign; LatIn.PrevDummyFeintTargetCar = Mem.DummyFeintTargetCar;
    LatIn.DummyFeintsUsedThisStraight = Mem.DummyFeintsUsedThisStraight;
    LatIn.PrevSwitchbackArmedTimerS = Mem.SwitchbackArmedTimerS; LatIn.PrevSwitchbackTargetCar = Mem.SwitchbackTargetCar;
    LatIn.PrevExitProtectTimerS = Mem.ExitProtectTimerS;
    LatIn.DifficultyTier = Input.DifficultyTier; LatIn.bBlueFlagYieldActive = bBlueFlagYieldActive;
    LatIn.bDisableAttackDefense = bDisableAttackDefense;

    const FLatticeEvalOutput LatOut = FTourAIFrenetLattice::EvaluateLattice(LatIn, Mem.LatticeMem);

    // 3. Synchronize lattice winner & tactical memory.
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
    for (int32 CIdx = 0; CIdx < MaxLatticeCandidates; ++CIdx)
        if (LatOut.Candidates[CIdx].bValid && !LatOut.Candidates[CIdx].bMasked) Plan.LatticeValidMask |= uint16(1u << CIdx);
    if (LatOut.bTriggered3WideLift) Plan.FiaFlags |= ToMask(EFIAEnforcementFlags::Enforced3WideLift);

    if (LatOut.Maneuver == EManeuverType::DummyFeint)
    {
        if (Mem.DummyFeintTimerS <= 0.0)
        {
            Mem.DummyFeintTimerS = 0.55; Mem.DummyFeintSign = LatOut.PassSign;
            Mem.DummyFeintTargetCar = LatOut.PrimaryOpponentIndex; Mem.DummyFeintsUsedThisStraight = 1;
            Mem.LastFeintResetCornerId = Horizon.ActiveCornerId;
        }
    }
    else if (LatOut.Maneuver == EManeuverType::OverUnderCutback)
    {
        Mem.DummyFeintTimerS = 0.0;
        Mem.SwitchbackArmedTimerS = FMath::Max(Mem.SwitchbackArmedTimerS, 1.8);
        Mem.SwitchbackTargetCar = LatOut.PrimaryOpponentIndex;
        Mem.ChosenPassSign = LatOut.PassSign; Mem.TargetCarIndex = LatOut.PrimaryOpponentIndex;
        Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.8);
        if (LatOut.bGracefulTurnInAbort) { Mem.AttackCommitTimerS = 0.0; Mem.CommittedPassSign = 0; Mem.CommittedTargetId = INDEX_NONE; }
    }
    else if (IsOffensivePlay(LatOut.Maneuver) && LatOut.PassSign != 0)
    {
        Mem.DummyFeintTimerS = 0.0;
        if (Mem.TargetCarIndex != LatOut.PrimaryOpponentIndex || Mem.HoldTimerS <= 0.0)
        {
            Mem.ChosenPassSign = LatOut.PassSign; Mem.TargetCarIndex = LatOut.PrimaryOpponentIndex;
            Mem.HoldTimerS = LatOut.bSideBySide ? 1.5 : 2.4;
        }
        else Mem.HoldTimerS = FMath::Max(Mem.HoldTimerS, 1.5);

        if ((LatOut.WinnerId == ELatticeCandidateId::InsideAttack || LatOut.WinnerId == ELatticeCandidateId::OutsideSweep)
            && !Horizon.bStayInTowBeforePullOut && Input.NearCurvAbs < 0.0050 && Field.ClosestAheadIdx != INDEX_NONE)
        {
            const FNeighborPrediction& AheadP = Field.Neighbors[Field.ClosestAheadIdx];
            if (AheadP.CarIndex == LatOut.PrimaryOpponentIndex && FMath::Abs(AheadP.InitialDnM) >= FrenetLatticeCal::Cfg.AttackCommitMinLatOffsetM
                && AheadP.InitialBumperGapM <= ((Input.LapCount >= 1) ? 28.0 : FrenetLatticeCal::Cfg.AttackCommitMaxGapM))
            {
                Mem.AttackCommitTimerS = FMath::Max(Mem.AttackCommitTimerS, FrenetLatticeCal::Cfg.AttackCommitDurationS);
                Mem.CommittedPassSign = LatOut.PassSign; Mem.CommittedTargetId = LatOut.PrimaryOpponentIndex;
            }
        }
        else if (LatOut.bSideBySide && Field.ClosestSideIdx != INDEX_NONE && Field.Neighbors[Field.ClosestSideIdx].CarIndex == Mem.CommittedTargetId)
        {
            Mem.AttackCommitTimerS = FMath::Max(Mem.AttackCommitTimerS, 0.75);
        }
    }
    else if (LatOut.Maneuver == EManeuverType::ExitProtectionDefense)
    {
        Mem.ExitProtectTimerS = FMath::Max(Mem.ExitProtectTimerS, 0.85);
    }
    else if (LatOut.Maneuver == EManeuverType::Clear && !LatOut.bInLaunchZipper)
    {
        Mem.ChosenPassSign = 0; Mem.TargetCarIndex = INDEX_NONE;
        Mem.AttackCommitTimerS = 0.0; Mem.CommittedPassSign = 0; Mem.CommittedTargetId = INDEX_NONE;
    }

    if (!LatOut.bInLaunchZipper && Field.NumNeighbors == 0 && !Field.bYellowFlagAhead && !LatOut.bActive && !bBlueFlagYieldActive)
    {
        if (bDisableAttackDefense) Plan.DriverMode = EAIDriverMode::CooldownCruise;
        Mem.ActiveManeuver = Plan.Maneuver; Mem.ActiveLaneSlot = Plan.LaneSlot; Mem.LastDesiredOffsetM = 0.0;
        return Plan;
    }
    if (bDisableAttackDefense) Plan.DriverMode = EAIDriverMode::CooldownCruise;

    // 3b. Blue Flag smooth off-line yield corridor.
    if (bBlueFlagYieldActive && BlueFlagLeader && !LatOut.bInLaunchZipper)
    {
        int32 YieldSign = Mem.BlueFlagYieldSign;
        if (!Mem.bBlueFlagActive || Mem.BlueFlagLeaderCarIndex != BlueFlagLeader->CarIndex || YieldSign == 0)
        {
            const double RoomR = SafeHalfW - Input.PlannedLineLatM, RoomL = Input.PlannedLineLatM + SafeHalfW;
            const double LeadOff = BlueFlagLeader->LateralM - Input.PlannedLineLatM;
            if (FMath::Abs(LeadOff) >= 1.10) YieldSign = (LeadOff > 0.0) ? -1 : +1;
            else if (FMath::Abs(RoomR - RoomL) >= 0.60) YieldSign = (RoomR >= RoomL) ? +1 : -1;
            else if (Horizon.InsideSign != 0) YieldSign = -Horizon.InsideSign;
            else YieldSign = (Ego.LateralM >= BlueFlagLeader->LateralM) ? +1 : -1;
            Mem.bBlueFlagActive = true; Mem.BlueFlagLeaderCarIndex = BlueFlagLeader->CarIndex; Mem.BlueFlagYieldSign = YieldSign;
        }
        const double NonApexW = 1.0 - SmoothStepRange(0.006, BlueFlagCal::Cfg.NonApexCurvLimitInvM, Input.NearCurvAbs);
        double YieldLat = FMath::Clamp(Input.PlannedLineLatM + double(YieldSign) * FMath::Lerp(BlueFlagCal::Cfg.YieldOffLineMinM * 0.70, BlueFlagCal::Cfg.YieldOffLineNominalM, NonApexW), -SafeHalfW, SafeHalfW);
        const double MinSep = Ego.HalfWidthM + BlueFlagLeader->HalfWidthM + 0.90;
        if (FMath::Abs(YieldLat - BlueFlagLeader->LateralM) < MinSep)
        {
            const double PushLat = FMath::Clamp(BlueFlagLeader->LateralM + double(YieldSign) * MinSep, -SafeHalfW, SafeHalfW);
            if (FMath::Abs(PushLat - BlueFlagLeader->LateralM) > FMath::Abs(YieldLat - BlueFlagLeader->LateralM)) YieldLat = PushLat;
        }
        const double SafeSpd = FMath::Max(10.0, Ego.SpeedMps);
        const double StepDs = FMath::Max(0.20, SafeSpd * SafeDt);
        Plan.DriverMode = EAIDriverMode::BlueFlagYield; Plan.Maneuver = EManeuverType::StrategicYield;
        Plan.LaneSlot = (YieldSign < 0) ? ELaneSlot::Inside : ELaneSlot::Outside;
        Plan.TargetTrackLatM = YieldLat; Plan.BlendRateMps = BlueFlagCal::Cfg.YieldBlendRateMps;
        Plan.PrimaryOpponentIndex = BlueFlagLeader->CarIndex; Plan.bUseTrackCenterlineLat = true; Plan.bActive = true;
        Plan.BlueFlagSpeedScale = BlueFlagCal::Cfg.YieldSpeedScale;
        Plan.QuinticPoly = FQuinticLateralPoly::Solve(Ego.LateralM, FMath::Clamp(Ego.LateralVelMps / SafeSpd, -0.18, 0.18),
            FMath::Clamp(Mem.LatticeMem.LastLatCurvInvM, -0.012, 0.012), YieldLat, 0.0, FMath::Clamp(SafeSpd * 1.15, 22.0, 75.0));
        Plan.QuinticNextLatM = Plan.QuinticPoly.EvalPos(StepDs); Plan.QuinticSlope = Plan.QuinticPoly.EvalSlope(StepDs);
        Plan.QuinticCurvInvM = FMath::Clamp(Plan.QuinticPoly.EvalCurv(StepDs), -0.015, 0.015); Plan.bHasQuinticPoly = true;
    }

    // 3c. 240 m Yellow-Flag Stationary/Slow Obstacle Bypass & Kinematic Stop.
    if (Field.bYellowFlagAhead && Field.NumYellowFlagObstacles > 0 && !LatOut.bInLaunchZipper
        && !(Input.LapCount == 0 && Input.TotalProgressM < 220.0 && !Field.YellowFlagObstacles[0].bRecovering))
    {
        const FYellowFlagObstacle& PrimaryObs = Field.YellowFlagObstacles[0];
        if (PrimaryObs.DsM > 0.0 && PrimaryObs.DsM <= YellowFlagScanWindowM)
        {
            double ObsV = 50.0, ObsK = 0.0, ObsLat = 0.0, ObsHalfW = Input.RawHalfWidthM, ObsAcc = 0.0;
            if (Input.TrackPreview) FTourAISpatialField::SampleTrackPreview(*Input.TrackPreview, Ego.StationM + PrimaryObs.DsM, ObsV, ObsK, ObsLat, ObsHalfW, ObsAcc);
            const double ObsBnd = FTourAISpatialField::ComputeLegalSafeHalfWidthM(ObsHalfW, Ego.HalfWidthM, 0.55);
            double MinLeftBlk = +ObsBnd, MaxRightBlk = -ObsBnd;
            for (int32 OIdx = 0; OIdx < Field.NumYellowFlagObstacles; ++OIdx)
            {
                const FYellowFlagObstacle& Obs = Field.YellowFlagObstacles[OIdx];
                if (Obs.DsM > PrimaryObs.DsM + 35.0) break;
                const double ReqC = Ego.HalfWidthM + Obs.HalfWidthM + FCfg.YellowBypassClearPadM;
                MinLeftBlk = FMath::Min(MinLeftBlk, Obs.LateralM - ReqC);
                MaxRightBlk = FMath::Max(MaxRightBlk, Obs.LateralM + ReqC);
            }
            const bool bHasL = (MinLeftBlk >= -ObsBnd + 0.10), bHasR = (MaxRightBlk <= ObsBnd - 0.10);
            const double LeftW = bHasL ? (MinLeftBlk + ObsBnd) : 0.0, RightW = bHasR ? (ObsBnd - MaxRightBlk) : 0.0;
            const bool bClearNow = (FMath::Abs(Ego.LateralM - PrimaryObs.LateralM) >= Ego.HalfWidthM + PrimaryObs.HalfWidthM + FCfg.YellowBypassClearPadM);
            const bool bInPath = (Ego.LateralM > MinLeftBlk && Ego.LateralM < MaxRightBlk);

            if ((bHasL || bHasR) && PrimaryObs.DsM <= FCfg.YellowBypassTriggerDistM)
            {
                const double LTarget = FMath::Clamp(FMath::Min(MinLeftBlk - 0.35, -ObsBnd + 0.5 * LeftW), -ObsBnd, MinLeftBlk);
                const double RTarget = FMath::Clamp(FMath::Max(MaxRightBlk + 0.35, ObsBnd - 0.5 * RightW), MaxRightBlk, ObsBnd);
                const double ChosenLat = (bHasL && bHasR)
                    ? (((LeftW - 0.25 * FMath::Abs(LTarget - Ego.LateralM)) >= (RightW - 0.25 * FMath::Abs(RTarget - Ego.LateralM))) ? LTarget : RTarget)
                    : (bHasL ? LTarget : RTarget);
                const double SafeSpd = FMath::Max(12.0, Ego.SpeedMps);
                const double StepDs = FMath::Max(0.25, SafeSpd * SafeDt);
                Plan.TargetTrackLatM = FMath::Clamp(ChosenLat, -SafeHalfW, SafeHalfW);
                Plan.bUseTrackCenterlineLat = true;
                Plan.BlendRateMps = FMath::Clamp(FMath::Abs(Plan.TargetTrackLatM - Ego.LateralM) / FMath::Max(0.8, PrimaryObs.DsM / SafeSpd), 2.2, 4.8);
                Plan.QuinticPoly = FQuinticLateralPoly::Solve(Ego.LateralM, FMath::Clamp(Ego.LateralVelMps / SafeSpd, -0.20, 0.20),
                    FMath::Clamp(Mem.LatticeMem.LastLatCurvInvM, -0.015, 0.015), Plan.TargetTrackLatM, 0.0, FMath::Clamp(PrimaryObs.DsM * 0.62, 30.0, 120.0));
                Plan.QuinticNextLatM = Plan.QuinticPoly.EvalPos(StepDs); Plan.QuinticSlope = Plan.QuinticPoly.EvalSlope(StepDs);
                Plan.QuinticCurvInvM = FMath::Clamp(Plan.QuinticPoly.EvalCurv(StepDs), -0.018, 0.018); Plan.bHasQuinticPoly = true;
                Plan.Maneuver = EManeuverType::SafeRejoin; Plan.PrimaryOpponentIndex = PrimaryObs.CarIndex;
                Plan.bActive = true; Plan.bYellowFlagBypassing = true;
                if (!bClearNow && bInPath && PrimaryObs.BumperGapM < 90.0)
                {
                    Plan.bYellowFlagBlocked = true;
                    Plan.YellowFlagStopGapM = PrimaryObs.BumperGapM;
                    // When an open bypass corridor exists and gap > 7.5 m, maintain a >= 6.0 m/s crawl-bypass
                    // speed floor so the car keeps rolling laterally into the open lane instead of stopping dead at 0 m/s!
                    Plan.YellowFlagObstacleSpeedMps = (PrimaryObs.BumperGapM > 7.5)
                        ? FMath::Max(6.0, PrimaryObs.SpeedMps) : PrimaryObs.SpeedMps;
                }
            }
            else if ((!bHasL && !bHasR) || (bInPath && PrimaryObs.BumperGapM < 220.0))
            {
                Plan.bYellowFlagBlocked = true; Plan.YellowFlagStopGapM = PrimaryObs.BumperGapM;
                Plan.YellowFlagObstacleSpeedMps = PrimaryObs.SpeedMps; Plan.PrimaryOpponentIndex = PrimaryObs.CarIndex; Plan.bActive = true;
            }
        }
    }

    // -------------------------------------------------------------------------
    // 4. AI 4.5 Pillar 3: FOUR-IN-ONE UNIFIED MULTI-NEIGHBOR LONGITUDINAL FOLLOWER
    //    Replaces 4 overlapping branches (bInLaunchHold / bSideBySide / ClosestAhead / AdjFunnelW)
    //    with ONE spatiotemporal occupancy-weighted continuous follower + clean pinch/narrow yield.
    // -------------------------------------------------------------------------
    const double EntryApproachW = (C0 && C0->DistToExitM > 12.0) ? (1.0 - SmoothStepRange(10.0, 55.0, C0->DistToEntryM)) : 0.0;
    const double CornerApproachW = EntryApproachW * (C0 ? SmoothStepRange(6.0, 24.0, Ego.SpeedMps - C0->MinApexSpeedMps) : 0.0);
    const double CornerSeverity = FMath::Clamp(FMath::Max(
        SmoothStepRange(0.0030, 0.0150, FMath::Max(Input.NearCurvAbs, Input.MidCurvAbs)),
        EntryApproachW * SmoothStepRange(8.0, 28.0, Ego.SpeedMps - (C0 ? C0->MinApexSpeedMps : Ego.SpeedMps))), 0.0, 1.0);
    const double HardBufM = FMath::Clamp(FCfg.HardBufSpeedSlopeS * Ego.SpeedMps, FCfg.HardBufMinM, (Ego.SpeedMps > 76.0) ? FCfg.HardBufMaxHighM : FCfg.HardBufMaxNormM);

    const FTacticalCircuitGraph* ActiveTopo = (Input.TrackPreview && Input.TrackPreview->HasTopology()) ? Input.TrackPreview->Topology : nullptr;
    const double Lap1FunnelEndM = ComputeLap1FirstCornerFunnelEndM(ActiveTopo, 85.0, 560.0);
    const bool bInLaunchHold = LatOut.bInLaunchZipper && !LatOut.bSideBySide;
    const bool bLap1ZipperCompact = (Input.LapCount == 0) && (Input.TotalProgressM < Lap1FunnelEndM) && (FMath::Abs(Input.GridLateralOffsetM) > 0.25);
    const bool bLap1HairpinSurvival = (Horizon.RacePhase == ERacePhase::Lap1Survival) && (Horizon.bTightHairpinAhead || bLap1ZipperCompact);

    double SpeedCapMps = 0.0, FollowAccelCmd = 100.0, FollowLaneW = 0.0;
    double InlineTtc = PhysConst.LargeTimeS, InlineGap = PhysConst.LargeDistM, LeadAccel = 0.0, GapErr = 0.0;
    bool bHasLead = false, bHasContFollow = false;

    auto AccumulateFollow = [&](const FContinuousFollowOutput& FOut, double CandLaneW, double CandTtc, double CandGap, int32 OppIdx)
    {
        if (!bHasContFollow || FOut.SpeedEnvelopeMps < SpeedCapMps) SpeedCapMps = FOut.SpeedEnvelopeMps;
        if (!bHasContFollow || FOut.AccelCmdMps2 < FollowAccelCmd)
        {
            FollowAccelCmd = FOut.AccelCmdMps2; LeadAccel = FOut.LeadAccelLpfMps2; GapErr = FOut.GapErrorM;
            if (Plan.PrimaryOpponentIndex == INDEX_NONE) Plan.PrimaryOpponentIndex = OppIdx;
        }
        FollowLaneW = FMath::Max(FollowLaneW, CandLaneW);
        InlineTtc = FMath::Min(InlineTtc, FMath::Min(FOut.DirectTtcS, CandTtc));
        InlineGap = FMath::Min(InlineGap, CandGap);
        bHasLead = true;
        bHasContFollow = true;
    };

    // 4A. Side-by-side single-file slotting ONLY for genuine pinch / narrow-ahead / 3-wide / sweeper / deadlock.
    const FNeighborPrediction* SidePred = (LatOut.bSideBySide && Field.ClosestSideIdx != INDEX_NONE) ? &Field.Neighbors[Field.ClosestSideIdx] : nullptr;
    const FCarKinematicInput* ClosestSide = SidePred ? FindKinCar(Input.AllCars, Input.NumCars, SidePred->CarIndex) : nullptr;
    if (ClosestSide)
    {
        const double SideDs = FTourAISpatialField::WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLenM);
        const double AbsDnSide = FMath::Abs(ClosestSide->LateralM - Ego.LateralM);
        const double SideCombW = Ego.HalfWidthM + ClosestSide->HalfWidthM;
        const bool bTrailingOrTie = (SideDs > 0.35) || (FMath::Abs(SideDs) <= 0.15 && Ego.CarIndex > ClosestSide->CarIndex);
        const bool bCleanTwoWide = !LatOut.bTriggered3WideLift && !LatOut.bNarrowSingleFileYield
            && (AbsDnSide >= SideCombW + FrenetLatticeCal::Cfg.TwoWideCleanDoorPadM);
        const double AchievableClear = FMath::Abs(FMath::Clamp(Plan.TargetTrackLatM, -SafeHalfW, SafeHalfW) - ClosestSide->LateralM);
        const bool bPinchOrTight = !bCleanTwoWide && ((AchievableClear < SideCombW + 0.35 && SideDs > -0.60)
            || (Input.MidCurvAbs > 0.0095 && AbsDnSide < SideCombW + 0.45 && SideDs > 0.40)
            || (Horizon.bTightHairpinAhead && C0 && C0->MinApexSpeedMps < 25.0 && C0->DistToApexM <= 80.0 && bTrailingOrTie));

        double YieldCapMps = 0.0;
        if (LatOut.bTriggered3WideLift)
        {
            const FCarKinematicInput* LSide = (Field.ClosestLeftSideIdx != INDEX_NONE) ? FindKinCar(Input.AllCars, Input.NumCars, Field.Neighbors[Field.ClosestLeftSideIdx].CarIndex) : nullptr;
            const FCarKinematicInput* RSide = (Field.ClosestRightSideIdx != INDEX_NONE) ? FindKinCar(Input.AllCars, Input.NumCars, Field.Neighbors[Field.ClosestRightSideIdx].CarIndex) : nullptr;
            const double PeerMinV = (LSide && RSide) ? FMath::Min(LSide->SpeedMps, RSide->SpeedMps) : ClosestSide->SpeedMps;
            YieldCapMps = FMath::Max(bLap1ZipperCompact ? 15.0 : 9.0, FMath::Max(FCfg.YieldMinSpeedFrac * PeerMinV, PeerMinV - ((LSide && RSide) ? 2.4 : 1.8)));
        }
        else if (LatOut.bNarrowSingleFileYield || (Horizon.bHighSpeedSweeperAhead && bTrailingOrTie))
        {
            // Smooth 1.5-2.0 s lookahead single-file tuck before narrow/wet high-speed corners!
            YieldCapMps = FMath::Max(bLap1ZipperCompact ? 13.5 : 8.0,
                FMath::Max(FCfg.YieldMinSpeedFrac * ClosestSide->SpeedMps, ClosestSide->SpeedMps - FCfg.SweeperYieldDropMps));
        }
        else if (bPinchOrTight || LatOut.bDeadlockResolved)
        {
            const double DropMps = (AbsDnSide < SideCombW + 0.15) ? FCfg.DoorContactDropMps : FCfg.YieldMaxDropMps;
            YieldCapMps = FMath::Max(bLap1ZipperCompact ? 13.5 : 8.0,
                FMath::Max(FCfg.YieldMinSpeedFrac * ClosestSide->SpeedMps, ClosestSide->SpeedMps - DropMps));
        }
        if (YieldCapMps > 0.0)
        {
            SpeedCapMps = YieldCapMps;
            FollowAccelCmd = FMath::Clamp(SidePred->FilteredAccelMps2 * 0.55, -7.0, 0.0) + 1.45 * (YieldCapMps - Ego.SpeedMps);
            FollowLaneW = 1.0; LeadAccel = SidePred->FilteredAccelMps2; GapErr = -1.0;
            bHasLead = (SideDs > 0.0); bHasContFollow = true;
        }
        Plan.bTwoWideExitRelease = (AbsDnSide >= SideCombW + 0.15) && !LatOut.bTriggered3WideLift && !LatOut.bNarrowSingleFileYield && !LatOut.bDeadlockResolved
            && ((C0 && C0->bValid && C0->DistToExitM <= 25.0 && Input.NearCurvAbs < 0.012) || (Input.MidCurvAbs < 0.0035));
    }

    // 4B. Single unified spatiotemporal occupancy-weighted multi-neighbor longitudinal follower.
    const double FollowHorizonM = bInLaunchHold ? 38.0 : FMath::Clamp(1.05 * Ego.SpeedMps, 40.0, 105.0);
    const bool bActivePassPlay = IsOffensivePlay(Plan.Maneuver) && (Plan.Maneuver != EManeuverType::DummyFeint) && (LatOut.PassSign != 0);
    const int32 PrimaryAheadIdx = (Field.ClosestAheadIdx != INDEX_NONE) ? Field.Neighbors[Field.ClosestAheadIdx].CarIndex : INDEX_NONE;

    for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
    {
        const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
        if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapArcM <= 0.25 || Nb.InitialBumperGapM >= FollowHorizonM) continue;
        const FCarKinematicInput* AheadCar = FindKinCar(Input.AllCars, Input.NumCars, Nb.CarIndex);
        if (!AheadCar) continue;

        const double CombW = Ego.HalfWidthM + AheadCar->HalfWidthM;
        const double DnEgo = FMath::Abs(AheadCar->LateralM - Ego.LateralM);
        const double DnTgt = FMath::Abs(AheadCar->LateralM - Plan.TargetTrackLatM);
        const double NbGapArcM = Nb.InitialBumperGapArcM;
        const double NbAccLpf = FMath::Clamp(Nb.FilteredAccelMps2, -16.0, 10.0);
        const bool bIsClosestSide = (ClosestSide && AheadCar->CarIndex == ClosestSide->CarIndex);
        const bool bIsPrimaryAhead = (AheadCar->CarIndex == PrimaryAheadIdx);

        double OccW = 0.0;
        bool bAdjFunnelOnly = false;
        if (bInLaunchHold)
        {
            // Standing-start grid column discipline: strictly protect own column, leave staggered adjacent columns free
            // on straights, while synchronizing Lap 1 hairpin braking when an adjacent column brakes hard ahead.
            const double ClosingMps = Ego.SpeedMps - AheadCar->SpeedMps;
            const bool bLeadBrk = (NbAccLpf < -0.6);
            const bool bCloseCoast = (NbAccLpf < -0.15 || ClosingMps > 0.65) && (Nb.InitialBumperGapM < 12.0);
            const double GuardDistM = bLeadBrk ? 38.0 : 16.0;
            if (DnEgo < CombW + 0.85 && Nb.InitialBumperGapM < GuardDistM
                && (DnEgo < CombW + 0.55 || bCloseCoast)
                && (Nb.InitialBumperGapM < HardBufM + 1.5 || bLeadBrk || bCloseCoast || ClosingMps > 0.4))
            {
                OccW = 1.0 - SmoothStepRange(CombW + 0.15, CombW + 0.85, DnEgo);
            }
            else if (Horizon.bTightHairpinAhead && NbAccLpf < -2.0 && Ego.SpeedMps > 12.0
                && DnEgo >= CombW + 0.35 && DnEgo < 6.40 && Nb.InitialBumperGapM < 25.0)
            {
                const double TrigW = FMath::Max(SmoothStepRange(0.25, 1.5, -NbAccLpf), 1.0 - SmoothStepRange(5.0, 11.0, NbGapArcM));
                OccW = (1.0 - SmoothStepRange(3.40, 6.40, DnEgo)) * TrigW;
                bAdjFunnelOnly = true;
            }
        }
        else if (bIsPrimaryAhead && !ClosestSide)
        {
            // Release premature inline braking drag cleanly during committed open parallel pull-outs!
            const bool bEgoOnPassSide = bActivePassPlay && ((LatOut.PassSign > 0) ? (Ego.LateralM > AheadCar->LateralM) : (Ego.LateralM < AheadCar->LateralM));
            const double RelLatClose = (Ego.LateralM > AheadCar->LateralM) ? (Nb.LateralVelMps - Ego.LateralVelMps) : (Ego.LateralVelMps - Nb.LateralVelMps);
            const double ClosingMps = FMath::Max(0.0, Ego.SpeedMps - AheadCar->SpeedMps);
            const double PullOutClearS = FMath::Max(0.0, (CombW + 0.25) - DnEgo) / FMath::Max(2.2, Plan.BlendRateMps);
            const double ClearBeforeBumperW = (bActivePassPlay && !LatOut.bGracefulTurnInAbort
                && DnTgt >= CombW + 0.65 && NbGapArcM > HardBufM + ClosingMps * PullOutClearS + 0.60)
                ? ((1.0 - SmoothStepRange(0.0035, 0.0070, AbsUpcomingK)) * SmoothStepRange(-3.0, -0.4, NbAccLpf)) : 0.0;
            const bool bParallelClear = !LatOut.bGracefulTurnInAbort && (
                (bActivePassPlay && NbAccLpf > -6.5 && DnTgt >= CombW + 0.65 && DnEgo >= CombW - 0.15 && RelLatClose < -0.35 && NbGapArcM > HardBufM + 0.90)
                || (bEgoOnPassSide && ((DnEgo >= CombW + 0.35 && RelLatClose < 0.70) || (NbAccLpf > -5.0 && DnEgo >= CombW + 0.15 && RelLatClose < -0.25))));

            const double DirectW = 1.0 - SmoothStepRange(bActivePassPlay ? (CombW - 0.10) : (CombW + 0.35), bActivePassPlay ? (CombW + 0.55) : (CombW + 1.45), DnEgo);
            const double TtcW = bParallelClear ? 0.0 : (1.0 - SmoothStepRange(1.25, 2.40, Nb.MinTtcS));
            const double BrakeOvW = (!bParallelClear && Nb.bPredictedOverlap)
                ? (SmoothStepRange(5.0, 10.5, -NbAccLpf) * (1.0 - SmoothStepRange(0.5, 2.2, Nb.MinLatClearanceM))) : 0.0;
            const double RangeFade = 1.0 - SmoothStepRange(FollowHorizonM - 12.0, FollowHorizonM, NbGapArcM);
            OccW = bParallelClear ? 0.0 : (FMath::Clamp(FMath::Max(DirectW, FMath::Max(TtcW, BrakeOvW)), 0.0, 1.0) * (1.0 - ClearBeforeBumperW) * RangeFade);
            if (!bParallelClear && bLap1HairpinSurvival && DnEgo >= CombW + 0.35 && DnEgo < 6.40)
            {
                const double TrigW = FMath::Max(SmoothStepRange(0.25, 1.5, -NbAccLpf), 1.0 - SmoothStepRange(5.0, 11.0, NbGapArcM));
                const double AdjW = (1.0 - SmoothStepRange(3.40, 6.40, DnEgo)) * TrigW * RangeFade;
                if (AdjW > OccW) { OccW = AdjW; bAdjFunnelOnly = true; }
            }
        }
        else
        {
            // Any secondary neighbor ahead (during side-by-side or multi-car packs): protect current & target lane!
            if (Nb.InitialBumperGapM >= 34.0) continue;
            const double PadOuter = bIsClosestSide ? 0.85 : (bLap1HairpinSurvival ? 1.25 : 0.95);
            const double DirectW = 1.0 - SmoothStepRange(CombW + 0.15, CombW + PadOuter, DnEgo);
            const double TargetW = (bIsClosestSide || ClosestSide) ? 0.0 : (1.0 - SmoothStepRange(CombW + 0.15, CombW + 0.90, DnTgt));
            const double TtcW = bIsClosestSide ? 0.0 : (1.0 - SmoothStepRange(1.20, 2.20, Nb.MinTtcS));
            const double RangeFade = 1.0 - SmoothStepRange(24.0, 34.0, NbGapArcM);
            OccW = FMath::Max(FMath::Max(DirectW, TargetW), TtcW) * RangeFade;
        }

        if (OccW > 0.02)
        {
            const bool bAdjColumnPaceFloor = bAdjFunnelOnly
                || (bLap1HairpinSurvival && DnEgo >= CombW + 0.55 && NbGapArcM > HardBufM);
            if (bAdjFunnelOnly)
            {
                const double ApexRef = (C0 && C0->bValid && C0->MinApexSpeedMps > 10.0) ? C0->MinApexSpeedMps : 16.0;
                const double PaceCap = FMath::Max(0.78 * ApexRef, 0.90 * AheadCar->SpeedMps);
                FContinuousFollowOutput AdjOut;
                AdjOut.bActive = true;
                AdjOut.SpeedEnvelopeMps = PaceCap + 25.0 * (1.0 - OccW) * (1.0 - OccW);
                AdjOut.AccelCmdMps2 = FMath::Clamp(NbAccLpf * 0.75 + 1.15 * (PaceCap - Ego.SpeedMps), -11.5, 4.0);
                AdjOut.LeadAccelLpfMps2 = NbAccLpf;
                AdjOut.GapErrorM = FMath::Max(0.0, NbGapArcM - HardBufM);
                AdjOut.DirectTtcS = Nb.MinTtcS;
                AccumulateFollow(AdjOut, OccW, Nb.MinTtcS, NbGapArcM, AheadCar->CarIndex);
            }
            else
            {
                const double EffBufM = HardBufM + (bLap1ZipperCompact ? 0.20 : 0.0);
                FContinuousFollowOutput FOut = ComputeContinuousFollower(
                    Ego, *AheadCar, NbGapArcM, EffBufM, ClosestSide ? Input.MidCurvAbs : AbsUpcomingK,
                    CornerApproachW, CornerSeverity, DirtyDfScale, AeroDraft, Input.DriverDNA.RacecraftBoldness,
                    bLap1HairpinSurvival || (bInLaunchHold && NbAccLpf < -0.6),
                    Input.TrackPreview, C0, bLap1ZipperCompact || bInLaunchHold, Input.TotalProgressM, Input.DifficultyTier);
                if (bAdjColumnPaceFloor)
                {
                    const double ApexRef = (C0 && C0->bValid && C0->MinApexSpeedMps > 10.0) ? C0->MinApexSpeedMps : 16.0;
                    const double NonStallFloor = FMath::Max(0.78 * ApexRef, 0.90 * AheadCar->SpeedMps);
                    FOut.SpeedEnvelopeMps = FMath::Max(FOut.SpeedEnvelopeMps, NonStallFloor);
                    FOut.AccelCmdMps2 = FMath::Max(FOut.AccelCmdMps2, FMath::Clamp(NbAccLpf * 0.75 + 1.15 * (NonStallFloor - Ego.SpeedMps), -11.5, 4.0));
                }
                if (!bInLaunchHold && OccW < 0.99)
                {
                    FOut.SpeedEnvelopeMps += 45.0 * (1.0 - OccW) * (1.0 - OccW);
                    FOut.AccelCmdMps2 = FMath::Lerp(4.0, FOut.AccelCmdMps2, OccW);
                }
                AccumulateFollow(FOut, OccW, Nb.MinTtcS, NbGapArcM, AheadCar->CarIndex);
            }
        }
    }

    if (bInLaunchHold && bHasLead) Plan.Maneuver = EManeuverType::Drafting;

    // Label dwell hysteresis for Drafting <-> StrategicYield stability.
    if (!bInLaunchHold && !ClosestSide && Field.ClosestAheadIdx != INDEX_NONE
        && (Plan.Maneuver == EManeuverType::Drafting || (Plan.Maneuver == EManeuverType::Clear && bHasContFollow)))
    {
        const double AheadGapM = Field.Neighbors[Field.ClosestAheadIdx].InitialBumperGapArcM;
        const bool bHardYield = bHasContFollow && ((FollowAccelCmd < -3.6 && Ego.SpeedMps > SpeedCapMps - 0.5) || (AheadGapM < HardBufM + 0.90));
        const bool bCalmFollow = !bHasContFollow || (FollowAccelCmd > -1.8 && AheadGapM > HardBufM + 2.2);
        if (bHardYield && !Mem.bWasYielding) { Mem.bWasYielding = true; Mem.FollowStateHoldS = FCfg.FollowHysteresisS; }
        else if (bCalmFollow && Mem.bWasYielding && Mem.FollowStateHoldS <= 0.0) { Mem.bWasYielding = false; Mem.FollowStateHoldS = FCfg.FollowHysteresisS; }
        if (bHasContFollow || Horizon.bStayInTowBeforePullOut)
        {
            Plan.Maneuver = Mem.bWasYielding ? EManeuverType::StrategicYield : EManeuverType::Drafting;
            Plan.bActive = true;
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

    // Post-launch low-speed deadlock breaker (breaks slow chicane multi-car lockups cleanly).
    bool bDeadlockFrontRelease = false;
    {
        double MinFrontGapM = PhysConst.LargeDistM;
        bool bSideAhead = false;
        for (int32 NIdx = 0; NIdx < Field.NumNeighbors; ++NIdx)
        {
            const FNeighborPrediction& Nb = Field.Neighbors[NIdx];
            if (!Nb.bLongitudinalOverlapNow && Nb.InitialDsM > 0.0 && Nb.InitialBumperGapArcM > 0.0
                && FMath::Abs(Nb.InitialDnM) < Ego.HalfWidthM + Nb.HalfWidthM + 0.60)
                MinFrontGapM = FMath::Min(MinFrontGapM, Nb.InitialBumperGapArcM);
            if (Nb.bLongitudinalOverlapNow && (Nb.InitialDsM > 0.15 || (FMath::Abs(Nb.InitialDsM) <= 0.15 && Nb.CarIndex < Ego.CarIndex)))
                bSideAhead = true;
        }
        const bool bPostLaunch = (Input.TotalProgressM >= 120.0) || (Input.RaceElapsedS >= 10.0);
        const bool bOpenAhead = (MinFrontGapM >= FCfg.SlowDeadlockOpenGapM);
        if (bPostLaunch && Ego.SpeedMps < FCfg.SlowDeadlockSpeedMps && Field.NumNeighbors > 0 && bOpenAhead && !bSideAhead)
            Mem.SlowDeadlockTimerS += SafeDt;
        else if (Mem.SlowDeadlockTimerS > FCfg.SlowDeadlockPersistS && bPostLaunch && bOpenAhead && !bSideAhead && Ego.SpeedMps < FCfg.SlowDeadlockReleaseSpeedMps)
            Mem.SlowDeadlockTimerS = FMath::Max(Mem.SlowDeadlockTimerS, FCfg.SlowDeadlockPersistS + 0.25);
        else
            Mem.SlowDeadlockTimerS = 0.0;

        bDeadlockFrontRelease = (Mem.SlowDeadlockTimerS > FCfg.SlowDeadlockPersistS) && bPostLaunch && bOpenAhead && !bSideAhead;
    }

    // 5. Layer 3C: Non-Bypassable Planning CBF & Single Authoritative FIA Contract Enforcement.
    {
        const double CbfWetMuScale = (Input.TrackPreview && Input.TrackPreview->WetnessField.IsWetActive())
            ? FMath::Max(0.30, Input.TrackPreview->QueryWetMuRatio(Ego.StationM, Ego.LateralM, true)) : 1.0;
        FCbfPlanFilterInput CbfIn;
        CbfIn.Ego = Ego;
        CbfIn.SpatialField = Input.SpatialField;
        CbfIn.TrackHalfWidthM = Input.RawHalfWidthM;
        CbfIn.SafeHalfWidthM = SafeHalfW;
        CbfIn.PlannedLineLatM = Input.PlannedLineLatM;
        CbfIn.UpcomingAbsCurvInvM = AbsUpcomingK;
        CbfIn.MaxLatAccelMps2 = FMath::Max(4.5, ((Input.TrackPreview && Input.TrackPreview->PeakLatAccelMps2 > 1.0) ? Input.TrackPreview->PeakLatAccelMps2 : FrenetLatticeCal::Cfg.CbfFallbackLatAccelMps2) * CbfWetMuScale);
        CbfIn.MaxBrakeDecelMps2 = FMath::Max(4.5, ((Input.TrackPreview && Input.TrackPreview->PeakBrakeDecelMps2 > 1.0) ? Input.TrackPreview->PeakBrakeDecelMps2 : FrenetLatticeCal::Cfg.CbfFallbackBrakeDecelMps2) * CbfWetMuScale);
        CbfIn.Dt = SafeDt;
        CbfIn.bPreserveExactPlannedLine = !bInLaunchHold && FMath::IsNearlyEqual(Plan.TargetTrackLatM, Input.PlannedLineLatM, 1.e-6) && (Plan.FiaFlags == 0);
        CbfIn.bIsSideBySide = Plan.bSideBySide;
        CbfIn.bCommittedParallelPass = !bInLaunchHold && IsOffensivePlay(Plan.Maneuver) && (Plan.Maneuver != EManeuverType::DummyFeint);
        CbfIn.bLaunchHoldExemptLongitudinal = bInLaunchHold;

        const FCbfPlanFilterOutput CbfOut = FTourAISafetyCBF::FilterPlan(
            CbfIn, Plan.TargetTrackLatM, bHasContFollow ? Plan.FollowAccelCmdMps2 : 100.0, Plan.SpeedCapMps);

        if (CbfOut.bTrackBarrierActive || CbfOut.bCarBarrierActive) Plan.TargetTrackLatM = CbfOut.SafeTrackLatM;
        if (!bInLaunchHold && CbfOut.bLongitudinalCbfActive)
        {
            if (!Plan.bHasContinuousFollow || CbfOut.CbfMaxAccelMps2 < Plan.FollowAccelCmdMps2)
            {
                Plan.FollowAccelCmdMps2 = CbfOut.CbfMaxAccelMps2;
                Plan.FollowLaneWeight = FMath::Max(Plan.FollowLaneWeight, 0.90);
                Plan.bHasContinuousFollow = true; Plan.bHasLongitudinalLead = true; Plan.bActive = true;
            }
            if (CbfOut.CbfSpeedCapMps > 0.0 && (Plan.SpeedCapMps <= 0.0 || CbfOut.CbfSpeedCapMps < Plan.SpeedCapMps))
                Plan.SpeedCapMps = CbfOut.CbfSpeedCapMps;
        }
        if (bDeadlockFrontRelease)
        {
            Plan.bYellowFlagBlocked = false;
            if (Plan.SpeedCapMps > 0.0 && Plan.SpeedCapMps < FCfg.SlowDeadlockReleaseSpeedMps) Plan.SpeedCapMps = FCfg.SlowDeadlockReleaseSpeedMps;
            if (Plan.bHasContinuousFollow) Plan.FollowAccelCmdMps2 = FMath::Max(Plan.FollowAccelCmdMps2, 1.60 * (FCfg.SlowDeadlockReleaseSpeedMps - Ego.SpeedMps));
        }

        const double PreSafetyLatM = Plan.TargetTrackLatM;
        if (!bInLaunchHold)
        {
            EnforceFIAContract(Input, Mem, Plan);
        }

        // Latch FIA 1-move defense counter strictly AFTER single-pass EnforceFIAContract confirms legality!
        if (IsDefensivePlay(Plan.Maneuver) && Plan.Maneuver != EManeuverType::ExitProtectionDefense
            && Mem.DefendHoldTimerS <= 0.0 && Mem.DefendMovesUsedThisStraight == 0)
        {
            Mem.DefendShiftM = Plan.TargetTrackLatM - Input.PlannedLineLatM;
            Mem.DefendHoldTimerS = 3.2;
            Mem.DefendMovesUsedThisStraight = 1;
            Mem.LastDefenseResetCornerId = Horizon.ActiveCornerId;
        }

        // Keep C^2 quintic polynomial synchronized with CBF / FIA clamps.
        if (Plan.bHasQuinticPoly && FMath::Abs(Plan.TargetTrackLatM - PreSafetyLatM) > 1.e-4)
        {
            const double SafeSpd = FMath::Max(5.0, Ego.SpeedMps);
            Plan.QuinticPoly = FQuinticLateralPoly::Solve(Ego.LateralM,
                FMath::Clamp(Ego.LateralVelMps / FMath::Max(10.0, Ego.SpeedMps), -0.22, 0.22),
                FMath::Clamp(Mem.LatticeMem.LastLatCurvInvM, -0.020, 0.020),
                Plan.TargetTrackLatM, 0.0, FMath::Max(15.0, Plan.QuinticPoly.LengthM));
            const double StepDs = FMath::Max(0.25, SafeSpd * SafeDt);
            Plan.QuinticNextLatM = Plan.QuinticPoly.EvalPos(StepDs);
            Plan.QuinticSlope = Plan.QuinticPoly.EvalSlope(StepDs);
            Plan.QuinticCurvInvM = FMath::Clamp(Plan.QuinticPoly.EvalCurv(StepDs), -0.020, 0.020);
            Mem.LatticeMem.LastLatCurvInvM = Plan.QuinticCurvInvM;
        }
    }

    const bool bIsDirectAttack = (Plan.Maneuver == EManeuverType::SlipstreamLatePullInside
        || Plan.Maneuver == EManeuverType::InsideLateBrakeDive
        || Plan.Maneuver == EManeuverType::OutsideSweepMomentum);
    Plan.bCommittedAttack = !bInLaunchHold && !LatOut.bTriggered3WideLift && !LatOut.bNarrowSingleFileYield
        && !LatOut.bDeadlockResolved && (bIsDirectAttack || LatOut.bAttackLeadingDuel);

    Mem.ActiveManeuver = Plan.Maneuver;
    Mem.ActiveLaneSlot = Plan.LaneSlot;
    Mem.LastDesiredOffsetM = bInLaunchHold ? 0.0 : (Plan.TargetTrackLatM - Input.PlannedLineLatM);
    return Plan;
}
}
