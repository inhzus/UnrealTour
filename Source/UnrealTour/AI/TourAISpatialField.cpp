#include "TourAISpatialField.h"
#include "../Vehicle/Physics/TourAero.h"

namespace TourAI
{
namespace SpatialFieldDetail
{
    // Compact sensing & prediction parameters (AI 4.5 W3 cleanup).
    struct FSpatialFieldConfig
    {
        double AheadSenseWindowM;
        double RearSenseWindowM;
        double SideBySideBufferM;
        double RolloutObsDecayTauS;
        double RolloutSpeedTrackTauS;
        double RolloutAiLatVelTauS;
        double RolloutAiMaxLatSigmaM;
        double CorridorLongMarginM;
        double CorridorLatMarginM;
        double CandidateHardDoorFloorM;
    };

    inline constexpr FSpatialFieldConfig SpatialCfg = {
        .AheadSenseWindowM       = 140.0,
        .RearSenseWindowM        = 65.0,
        .SideBySideBufferM       = 2.2,
        .RolloutObsDecayTauS     = 0.45,
        .RolloutSpeedTrackTauS   = 0.55,
        .RolloutAiLatVelTauS     = 0.55,
        .RolloutAiMaxLatSigmaM   = 0.55,
        .CorridorLongMarginM     = 1.8,
        .CorridorLatMarginM      = 0.55,
        .CandidateHardDoorFloorM = 0.25
    };

    struct FSelectedCandidate
    {
        int32 ArrayIdx = INDEX_NONE;
        double DsM = 0.0;
        double BumperGapM = PhysConst.LargeDistM;
        double AbsDsM = PhysConst.HugeCost;
    };

    inline double WrapStationPositive(double StationM, double TrackLengthM)
    {
        if (TrackLengthM <= 1.e-6) return StationM;
        const double Mod = FMath::Fmod(StationM, TrackLengthM);
        return Mod < 0.0 ? (Mod + TrackLengthM) : Mod;
    }

    // Horizon times (s) for the 8 dynamic corridor slices covering 0.0..4.0 s.
    inline constexpr double CorridorSliceTimesS[NumCorridorSlices] = {
        0.0, 0.25, 0.50, 1.00, 1.50, 2.00, 3.00, 4.00
    };

    // Classify a rival into one of the 8 continuous 360-degree Frenet sectors.
    ESpatialSector ClassifySector(double DsM, double DnM, double CombinedHalfLenM, double CombinedHalfWidthM)
    {
        const double AbsDs = FMath::Abs(DsM);
        if (AbsDs <= CombinedHalfLenM + 0.80)
        {
            return (DnM < 0.0) ? ESpatialSector::AlongsideLeft : ESpatialSector::AlongsideRight;
        }
        if (DsM > 0.0)
        {
            if (FMath::Abs(DnM) <= CombinedHalfWidthM + 0.65)
                return ESpatialSector::FrontCenter;
            return (DnM < 0.0) ? ESpatialSector::FrontLeft : ESpatialSector::FrontRight;
        }
        // Behind Ego (DsM < 0)
        const double RearBumperGapM = AbsDs - CombinedHalfLenM;
        if (RearBumperGapM <= 14.0 && FMath::Abs(DnM) > CombinedHalfWidthM * 0.55)
        {
            return (DnM < 0.0) ? ESpatialSector::RearQuarterLeft : ESpatialSector::RearQuarterRight;
        }
        return ESpatialSector::RearCenter;
    }

    // Smooth approximation of longitudinal/lateral overlap probability given separation & sigma.
    double ComputeOverlapProb(double GapM, double SigmaM)
    {
        const double SafeSigma = FMath::Max(0.05, SigmaM);
        if (GapM <= 0.0) return 1.0;
        const double Z = GapM / SafeSigma;
        if (Z >= 4.0) return 0.0;
        return FMath::Exp(-0.5 * Z * Z);
    }

    // Subtract blocked lateral interval [BlockLeft, BlockRight] from a list of open intervals in place.
    void SubtractBlockedInterval(FCorridorSlice& Slice, double BlockLeft, double BlockRight)
    {
        if (BlockRight <= BlockLeft || Slice.NumIntervals <= 0) return;

        TStaticArray<FCorridorInterval, MaxCorridorIntervals> Next;
        int32 NextCount = 0;

        for (int32 I = 0; I < Slice.NumIntervals; ++I)
        {
            const FCorridorInterval Cur = Slice.Intervals[I];
            if (BlockRight <= Cur.LeftM || BlockLeft >= Cur.RightM)
            {
                if (NextCount < MaxCorridorIntervals)
                    Next[NextCount++] = Cur;
                continue;
            }
            if (BlockLeft > Cur.LeftM && NextCount < MaxCorridorIntervals)
            {
                FCorridorInterval LeftPiece;
                LeftPiece.LeftM = Cur.LeftM;
                LeftPiece.RightM = BlockLeft;
                if (LeftPiece.WidthM() > 0.05)
                    Next[NextCount++] = LeftPiece;
            }
            if (BlockRight < Cur.RightM && NextCount < MaxCorridorIntervals)
            {
                FCorridorInterval RightPiece;
                RightPiece.LeftM = BlockRight;
                RightPiece.RightM = Cur.RightM;
                if (RightPiece.WidthM() > 0.05)
                    Next[NextCount++] = RightPiece;
            }
        }

        Slice.NumIntervals = NextCount;
        for (int32 I = 0; I < NextCount; ++I)
            Slice.Intervals[I] = Next[I];
    }

    // Roll a car's kinodynamic trajectory forward over PredHorizonSteps (0.25..3.50 s) using the
    // track preview's real braking/cornering reference curve (zero heap allocations).
    void RolloutCarTrajectory(
        const FCarKinematicInput& Car,
        const FTrackPreviewView& Preview,
        bool bHoldLateralLane,
        double TargetHoldLatM,
        double BlendRateMps,
        TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps>& OutSteps)
    {
        double RefV0 = 0.0, RefK0 = 0.0, RefLat0 = 0.0, RefHw0 = PhysConst.DefaultTrackHalfWidthM, RefAcc0 = 0.0;
        FTourAISpatialField::SampleTrackPreview(Preview, Car.StationM, RefV0, RefK0, RefLat0, RefHw0, RefAcc0);
        const double PaceRatio = (Preview.HasSamples() && RefV0 > PhysConst.MinCornerSpeedMps)
            ? FMath::Clamp(Car.SpeedMps / RefV0, 0.80, 1.06) : 1.0;

        double S = Car.StationM;
        double V = FMath::Max(0.0, Car.SpeedMps);
        double Lat = Car.LateralM;
        double LatVel = FMath::Clamp(Car.LateralVelMps, -4.5, 4.5);
        const double EffectiveAcc0 = Car.bHasFilteredAccel ? Car.FilteredAccelMps2 : Car.AccelMps2;
        const double ObsAcc0 = FMath::Clamp(EffectiveAcc0, -16.5, 8.0);
        const double TrackLenM = Preview.TrackLengthM;

        for (int32 K = 0; K < PredHorizonSteps; ++K)
        {
            const double T = (K + 1) * PredStepDtS;
            double RefV = 0.0, RefK = 0.0, RefLat = 0.0, RefHw = PhysConst.DefaultTrackHalfWidthM, RefAcc = 0.0;
            FTourAISpatialField::SampleTrackPreview(Preview, S, RefV, RefK, RefLat, RefHw, RefAcc);

            const double ObsWeight = FMath::Exp(-T / SpatialCfg.RolloutObsDecayTauS);
            double PlanAcc = ObsAcc0;
            if (Preview.HasSamples())
            {
                const bool bApproachingBrakeZone = (RefAcc < -0.5) || (RefV < RefV0 - 1.5);
                const double GoalV = bApproachingBrakeZone
                    ? FMath::Max(PhysConst.MinSafeSpeedMps, RefV * PaceRatio)
                    : FMath::Max(V, RefV * PaceRatio);
                const double TrackAcc = FMath::Clamp(RefAcc + (GoalV - V) / SpatialCfg.RolloutSpeedTrackTauS, -16.0, 5.5);
                PlanAcc = FMath::Lerp(TrackAcc, ObsAcc0, ObsWeight);
                if (bApproachingBrakeZone && GoalV < V - 1.5 && TrackAcc < PlanAcc)
                {
                    PlanAcc = FMath::Lerp(PlanAcc, TrackAcc, 0.65);
                }
            }
            else
            {
                PlanAcc = ObsAcc0 * FMath::Exp(-T / 0.90);
            }

            const double NextV = FMath::Clamp(V + PlanAcc * PredStepDtS, 0.0, 110.0);
            const double AvgV = 0.5 * (V + NextV);
            S = WrapStationPositive(S + AvgV * PredStepDtS, TrackLenM);
            V = NextV;

            const double SafeHw = FTourAISpatialField::ComputeLegalSafeHalfWidthM(RefHw, Car.HalfWidthM, PhysConst.ThreeQuarter);
            if (bHoldLateralLane)
            {
                const double ClampedTgt = FMath::Clamp(TargetHoldLatM, -SafeHw, SafeHw);
                const double Step = FMath::Clamp(ClampedTgt - Lat, -BlendRateMps * PredStepDtS, BlendRateMps * PredStepDtS);
                Lat += Step;
            }
            else
            {
                // P1-06: For Human Car 0, extrapolate with velocity inertia instead of hard snapping onto the AI
                // racing line, and widen lateral uncertainty sigma (0.12 + 0.24*T, capped 0.95 m).
                const double RelaxTarget = Preview.HasSamples() ? FMath::Clamp(RefLat, -SafeHw, SafeHw) : Preview.FallbackPlanLatM;
                if (Car.bIsHuman)
                {
                    const double DesireVel = FMath::Clamp((RelaxTarget - Lat) / 4.20, -1.0, 1.0);
                    const double VelBlend = FMath::Exp(-PredStepDtS / 1.65);
                    LatVel = LatVel * VelBlend + DesireVel * (1.0 - VelBlend);
                    Lat = FMath::Clamp(Lat + LatVel * PredStepDtS, -SafeHw, SafeHw);
                }
                else
                {
                    // Relax smoothly from current lateral velocity toward the racing line (or hold if already far off).
                    const double DesireVel = FMath::Clamp((RelaxTarget - Lat) / 1.45, -2.2, 2.2);
                    const double VelBlend = FMath::Exp(-PredStepDtS / SpatialCfg.RolloutAiLatVelTauS);
                    LatVel = LatVel * VelBlend + DesireVel * (1.0 - VelBlend);
                    Lat = FMath::Clamp(Lat + LatVel * PredStepDtS, -SafeHw, SafeHw);
                }
            }

            FPredictedTrajectoryPoint Pt;
            Pt.TimeS = T;
            Pt.StationM = S;
            Pt.LateralM = Lat;
            Pt.SpeedMps = V;
            Pt.LateralSigmaM = Car.bIsHuman
                ? FMath::Min(0.95, 0.12 + 0.24 * T)
                : FMath::Min(SpatialCfg.RolloutAiMaxLatSigmaM, 0.08 + 0.14 * T);
            OutSteps[K] = Pt;
        }
    }

    // Interpolate a rolled-out trajectory at arbitrary time T in [0, PredHorizonSteps * PredStepDtS].
    void SampleTrajectoryAtTime(
        const FCarKinematicInput& Start,
        const TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps>& Steps,
        double TimeS,
        double TrackLengthM,
        double& OutStationM,
        double& OutLateralM,
        double& OutSpeedMps,
        double& OutSigmaM)
    {
        if (TimeS <= 0.0)
        {
            OutStationM = Start.StationM;
            OutLateralM = Start.LateralM;
            OutSpeedMps = Start.SpeedMps;
            OutSigmaM = Start.bIsHuman ? 0.12 : 0.08;
            return;
        }
        const double MaxT = PredHorizonSteps * PredStepDtS;
        const double ClampedT = FMath::Clamp(TimeS, 0.0, MaxT);
        const double FIdx = ClampedT / PredStepDtS;
        const int32 Hi = FMath::Clamp(FMath::CeilToInt(FIdx) - 1, 0, PredHorizonSteps - 1);
        const int32 Lo = Hi - 1;
        const double S0 = (Lo < 0) ? Start.StationM : Steps[Lo].StationM;
        const double L0 = (Lo < 0) ? Start.LateralM : Steps[Lo].LateralM;
        const double V0 = (Lo < 0) ? Start.SpeedMps : Steps[Lo].SpeedMps;
        const double Sig0 = (Lo < 0) ? (Start.bIsHuman ? 0.12 : 0.08) : Steps[Lo].LateralSigmaM;
        const double T0 = (Lo < 0) ? 0.0 : Steps[Lo].TimeS;
        const double T1 = Steps[Hi].TimeS;
        const double Alpha = (T1 > T0 + 1.e-6) ? FMath::Clamp((ClampedT - T0) / (T1 - T0), 0.0, 1.0) : 1.0;

        const double Ds = FTourAISpatialField::WrapStationDeltaM(S0, Steps[Hi].StationM, TrackLengthM);
        OutStationM = WrapStationPositive(S0 + Ds * Alpha, TrackLengthM);
        OutLateralM = FMath::Lerp(L0, Steps[Hi].LateralM, Alpha);
        OutSpeedMps = FMath::Lerp(V0, Steps[Hi].SpeedMps, Alpha);
        OutSigmaM = FMath::Lerp(Sig0, Steps[Hi].LateralSigmaM, Alpha);
    }

    // Evaluate calibrated longitudinal wake decay directly from FAIVehicleCapabilityView
    // (eliminating hardcoded TourAero::FAeroMap::GT3Race() so SU7 & all GT3s share real aero maps).
    double ComputeLongitudinalWakeStrength(double BumperGapM, double EgoSpeedMps, const FAIVehicleCapabilityView* Cap)
    {
        const double MaxRangeM = (Cap && Cap->bValid && Cap->DraftMaxRangeM > 1.0)
            ? Cap->DraftMaxRangeM : Gt3DraftMaxRangeM;
        if (BumperGapM < 0.0 || BumperGapM >= MaxRangeM || EgoSpeedMps < Gt3DraftMinSpeedMps)
            return 0.0;

        TourAero::FAeroMap DraftMap;
        DraftMap.DraftingStrength = (Cap && Cap->bValid && Cap->DraftStrength > 0.0)
            ? Cap->DraftStrength : TourAero::Gt3DraftingStrength;
        DraftMap.DraftingDecayM = (Cap && Cap->bValid && Cap->DraftDecayM > 1.0)
            ? Cap->DraftDecayM : Gt3DraftDecayM;
        DraftMap.DraftingTaperStartM = (Cap && Cap->bValid && Cap->DraftTaperStartM > 0.0)
            ? Cap->DraftTaperStartM : Gt3DraftTaperStartM;
        DraftMap.DraftingMaxRangeM = MaxRangeM;
        const double LongWake = TourAero::DraftStrengthAtGap(BumperGapM, EgoSpeedMps, DraftMap);
        return FMath::Clamp(LongWake, 0.0, 1.0);
    }
}

double FTourAISpatialField::WrapStationDeltaM(double EgoStationM, double OtherStationM, double TrackLengthM)
{
    if (TrackLengthM <= 0.0) return OtherStationM - EgoStationM;
    double Delta = FMath::Fmod(OtherStationM - EgoStationM, TrackLengthM);
    if (Delta >= TrackLengthM * 0.5) Delta -= TrackLengthM;
    else if (Delta < -TrackLengthM * 0.5) Delta += TrackLengthM;
    return Delta;
}

double FTourAISpatialField::ComputeWakeFactor(
    double BumperGapM,
    double AbsLateralDeltaM,
    double EgoSpeedMps,
    double LeadHalfWidthM,
    double* OutWakeHalfWidthM,
    const FAIVehicleCapabilityView* Capability)
{
    if (!FMath::IsFinite(BumperGapM) || !FMath::IsFinite(AbsLateralDeltaM) || !FMath::IsFinite(EgoSpeedMps))
    {
        if (OutWakeHalfWidthM) *OutWakeHalfWidthM = 0.0;
        return 0.0;
    }
    const double MaxRangeM = (Capability && Capability->bValid && Capability->DraftMaxRangeM > 1.0)
        ? Capability->DraftMaxRangeM : Gt3DraftMaxRangeM;
    if (BumperGapM < 0.0 || BumperGapM >= MaxRangeM || EgoSpeedMps < Gt3DraftMinSpeedMps)
    {
        if (OutWakeHalfWidthM) *OutWakeHalfWidthM = 0.0;
        return 0.0;
    }

    // RFC Section 1.3 lateral wake cone: W_wake(d) = min(3.2, 0.5*W_lead + 0.25 + 0.028*d).
    // Since LeadHalfWidthM = 0.5*W_lead, this is exact.
    const double SafeLeadHalfW = FMath::Max(0.5, LeadHalfWidthM);
    const double WakeHalfW = FMath::Min(Gt3WakeLateralCapM, SafeLeadHalfW + PhysConst.Quarter + 0.028 * BumperGapM);
    if (OutWakeHalfWidthM) *OutWakeHalfWidthM = WakeHalfW;

    if (AbsLateralDeltaM >= WakeHalfW * 2.5)
        return 0.0;

    const double LongWake = SpatialFieldDetail::ComputeLongitudinalWakeStrength(BumperGapM, EgoSpeedMps, Capability);
    if (LongWake <= 1.e-6)
        return 0.0;

    // Raised super-Gaussian lateral dropoff: strong inside core (|dn| < 0.5 m),
    // sheds > 75% of tow cleanly by 1.8-2.4 m lateral pull-out.
    const double LatRatio = AbsLateralDeltaM / FMath::Max(0.5, WakeHalfW);
    const double LatOverlap = FMath::Exp(-1.15 * FMath::Pow(LatRatio, 2.5));
    return FMath::Clamp(LongWake * LatOverlap, 0.0, 1.0);
}

double FTourAISpatialField::ComputeSprayFactor(
    double DraftFactor,
    double LeadWetness01,
    double LeadSpeedMps)
{
    const double ClampedDraft = FMath::Clamp(DraftFactor, 0.0, 1.0);
    if (ClampedDraft <= 1.e-4
        || LeadWetness01 <= WetGripCal::SprayWetOnset
        || LeadSpeedMps <= WetGripCal::SpraySpeedOnsetMps)
    {
        return 0.0;
    }
    const double WetW = SmoothStepRange(WetGripCal::SprayWetOnset, WetGripCal::SprayWetFull, LeadWetness01);
    const double SpeedW = SmoothStepRange(WetGripCal::SpraySpeedOnsetMps, WetGripCal::SpraySpeedFullMps, LeadSpeedMps);
    return FMath::Clamp(ClampedDraft * WetW * SpeedW, 0.0, 1.0);
}

double FTourAISpatialField::ComputeMaxWakeDraft(
    const FCarKinematicInput& Ego,
    const FCarKinematicInput* AllCars,
    int32 NumCars,
    double TrackLengthM,
    FAerodynamicWakeSample* OutSample,
    const FAIVehicleCapabilityView* Capability)
{
    FAerodynamicWakeSample Sample;
    const double MaxRangeM = (Capability && Capability->bValid && Capability->DraftMaxRangeM > 1.0)
        ? Capability->DraftMaxRangeM : Gt3DraftMaxRangeM;
    const double FrontLoss = (Capability && Capability->bValid) ? Capability->DraftFrontDownforceLoss : Gt3DraftFrontDownforceLoss;
    const double RearLoss  = (Capability && Capability->bValid) ? Capability->DraftRearDownforceLoss  : Gt3DraftRearDownforceLoss;
    const double NetLoss   = (Capability && Capability->bValid) ? Capability->DraftNetDownforceLoss   : Gt3DraftNetDownforceLoss;
    if (AllCars && NumCars > 1)
    {
        for (int32 I = 0; I < NumCars; ++I)
        {
            const FCarKinematicInput& Other = AllCars[I];
            if (Other.CarIndex == Ego.CarIndex) continue;

            const double Ds = WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLengthM);
            const double CombinedHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Ds);
            const double BumperGapM = FMath::Abs(Ds) - CombinedHalfLen;

            if (Ds > 0.0 && BumperGapM >= 0.0 && BumperGapM < MaxRangeM)
            {
                double WakeHw = 0.0;
                const double Draft = ComputeWakeFactor(BumperGapM, FMath::Abs(Other.LateralM - Ego.LateralM),
                    Ego.SpeedMps, Other.HalfWidthM, &WakeHw, Capability);
                if (Draft > Sample.DraftFactor)
                {
                    Sample.DraftFactor = Draft;
                    Sample.FrontDownforceScale = FMath::Clamp(1.0 - FrontLoss * Draft, 0.5, 1.0);
                    Sample.RearDownforceScale = FMath::Clamp(1.0 - RearLoss * Draft, 0.5, 1.0);
                    Sample.TotalDownforceScale = FMath::Clamp(1.0 - NetLoss * Draft, 0.5, 1.0);
                    Sample.LeadCarIndex = Other.CarIndex;
                    Sample.LeadGapM = BumperGapM;
                    Sample.WakeHalfWidthM = WakeHw;
                }
            }
        }
    }
    if (OutSample) *OutSample = Sample;
    return Sample.DraftFactor;
}

double FTourAISpatialField::ComputeLegalSafeHalfWidthM(double TrackHalfWidthM, double EgoHalfWidthM, double EdgeMarginM)
{
    const double SafeHw = FMath::Max(2.0, TrackHalfWidthM);
    const double SafeVeh = FMath::Clamp(EgoHalfWidthM, 0.5, PhysConst.SafeLatBoundFloorM);
    const double SafeMargin = FMath::Max(0.35, EdgeMarginM);
    return FMath::Max(1.0, FMath::Min(SafeHw - SafeVeh - SafeMargin, 12.0));
}

FReciprocalCorridor FTourAISpatialField::ComputeReciprocalHalfPlane(
    double EgoLatM, double EgoHalfWidthM, int32 EgoCarIndex,
    double RivalLatM, double RivalHalfWidthM, int32 RivalCarIndex,
    double SafeHalfWidthM, double DoorMarginM)
{
    FReciprocalCorridor Out;
    const double SafeHw = FMath::Max(1.0, SafeHalfWidthM);
    const double WSep = FMath::Max(0.5, EgoHalfWidthM + RivalHalfWidthM + FMath::Max(0.0, DoorMarginM));
    const double HalfSep = 0.5 * WSep;
    Out.SeparationWidthM = WSep;
    Out.bEgoOnLeft = (EgoLatM < RivalLatM - 1.e-4)
        || (FMath::IsNearlyEqual(EgoLatM, RivalLatM, 1.e-4) && EgoCarIndex < RivalCarIndex);

    if (SafeHw <= HalfSep)
    {
        Out.bCorridorPinched = true;
        Out.SplitPlaneLatM = 0.0;
        Out.EgoMinLatM = -SafeHw;
        Out.EgoMaxLatM = +SafeHw;
        return Out;
    }

    const double MaxSplitMag = SafeHw - HalfSep;
    Out.SplitPlaneLatM = FMath::Clamp(0.5 * (EgoLatM + RivalLatM), -MaxSplitMag, MaxSplitMag);
    if (Out.bEgoOnLeft)
    {
        Out.EgoMinLatM = -SafeHw;
        Out.EgoMaxLatM = FMath::Clamp(Out.SplitPlaneLatM - HalfSep, -SafeHw, SafeHw);
    }
    else
    {
        Out.EgoMinLatM = FMath::Clamp(Out.SplitPlaneLatM + HalfSep, -SafeHw, SafeHw);
        Out.EgoMaxLatM = +SafeHw;
    }
    return Out;
}

void FTourAISpatialField::SampleTrackPreview(
    const FTrackPreviewView& Preview,
    double StationM,
    double& OutSpeedMps,
    double& OutSignedK,
    double& OutPlanLatM,
    double& OutHalfWidthM,
    double& OutPlannedAccelMps2,
    double* OutVertCurvInvM)
{
    if (!Preview.HasSamples())
    {
        OutSpeedMps = Preview.FallbackSpeedMps;
        OutSignedK = Preview.FallbackUpcomingK;
        OutPlanLatM = Preview.FallbackPlanLatM;
        OutHalfWidthM = Preview.FallbackHalfWidthM;
        OutPlannedAccelMps2 = 0.0;
        if (OutVertCurvInvM) *OutVertCurvInvM = 0.0;
        return;
    }

    const int32 N = Preview.NumSamples;
    const double Len = Preview.TrackLengthM;
    const double S = SpatialFieldDetail::WrapStationPositive(StationM, Len);

    int32 Lo = 0, Hi = N - 1;
    while (Lo < Hi)
    {
        const int32 Mid = (Lo + Hi + 1) / 2;
        if (Preview.Samples[Mid].CenterStationM <= S) Lo = Mid;
        else Hi = Mid - 1;
    }
    const int32 Next = (Lo + 1) % N;
    const double S0 = Preview.Samples[Lo].CenterStationM;
    const double S1 = (Next == 0) ? Len : Preview.Samples[Next].CenterStationM;
    const double Span = FMath::Max(1.e-6, S1 - S0);
    const double Alpha = FMath::Clamp((S - S0) / Span, 0.0, 1.0);

    const auto& A = Preview.Samples[Lo];
    const auto& B = Preview.Samples[Next];
    OutSpeedMps = FMath::Lerp(A.TargetSpeedMps, B.TargetSpeedMps, Alpha);
    OutSignedK = FMath::Lerp(A.SignedCurvatureInvM, B.SignedCurvatureInvM, Alpha);
    OutPlanLatM = FMath::Lerp(A.LateralOffsetM, B.LateralOffsetM, Alpha);
    OutPlannedAccelMps2 = FMath::Lerp(A.PlannedAccelMps2, B.PlannedAccelMps2, Alpha);
    if (OutVertCurvInvM)
    {
        *OutVertCurvInvM = FMath::Lerp(A.VerticalCurvInvM, B.VerticalCurvInvM, Alpha);
    }
    if (Preview.HalfWidthsM && Preview.NumHalfWidths == N)
    {
        OutHalfWidthM = FMath::Lerp(Preview.HalfWidthsM[Lo], Preview.HalfWidthsM[Next], Alpha);
    }
    else
    {
        OutHalfWidthM = Preview.FallbackHalfWidthM;
    }
}

void FTourAISpatialField::BuildSpatialField(
    const FCarKinematicInput& Ego,
    const FCarKinematicInput* AllCars,
    int32 NumCars,
    const FTrackPreviewView& Preview,
    FSpatialField& OutField)
{
    OutField.Reset();

    const auto& C = SpatialFieldDetail::SpatialCfg;
    const double TrackLenM = Preview.TrackLengthM;
    double EgoRefV = 0.0, EgoRefK = 0.0, EgoRefLat = 0.0, EgoHalfW = Preview.FallbackHalfWidthM, EgoRefAcc = 0.0;
    SampleTrackPreview(Preview, Ego.StationM, EgoRefV, EgoRefK, EgoRefLat, EgoHalfW, EgoRefAcc);
    const double EgoSafeBound = ComputeLegalSafeHalfWidthM(EgoHalfW, Ego.HalfWidthM, 0.85);
    OutField.EgoSafeLeftBoundM = -EgoSafeBound;
    OutField.EgoSafeRightBoundM = EgoSafeBound;

    if (!AllCars || NumCars <= 1)
    {
        TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps> EgoSoloSteps;
        SpatialFieldDetail::RolloutCarTrajectory(Ego, Preview, false, Ego.LateralM, 2.0, EgoSoloSteps);
        for (int32 SIdx = 0; SIdx < NumCorridorSlices; ++SIdx)
        {
            double St = 0.0, Lat = 0.0, Spd = 0.0, Sig = 0.0;
            SpatialFieldDetail::SampleTrajectoryAtTime(Ego, EgoSoloSteps, SpatialFieldDetail::CorridorSliceTimesS[SIdx], TrackLenM, St, Lat, Spd, Sig);
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = EgoHalfW, RAcc = 0.0;
            SampleTrackPreview(Preview, St, RV, RK, RLat, RHw, RAcc);
            const double Bnd = ComputeLegalSafeHalfWidthM(RHw, Ego.HalfWidthM, 0.55);
            FCorridorSlice& Slice = OutField.CorridorSlices[SIdx];
            Slice.TimeS = SpatialFieldDetail::CorridorSliceTimesS[SIdx];
            Slice.StationM = St;
            Slice.TrackLeftBoundM = -Bnd;
            Slice.TrackRightBoundM = Bnd;
            Slice.NumIntervals = 1;
            Slice.Intervals[0] = { -Bnd, Bnd };
        }
        return;
    }

    const FAIVehicleCapabilityView* ActiveCap = Preview.VehicleCapability.bValid ? &Preview.VehicleCapability : nullptr;
    ComputeMaxWakeDraft(Ego, AllCars, NumCars, TrackLenM, &OutField.Wake, ActiveCap);

    TStaticArray<SpatialFieldDetail::FSelectedCandidate, MaxTrackedNeighbors> Selected;
    int32 NumSelected = 0;

    for (int32 I = 0; I < NumCars; ++I)
    {
        const FCarKinematicInput& Other = AllCars[I];
        if (Other.CarIndex == Ego.CarIndex) continue;

        const double Ds = WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLenM);
        const double CombinedHalfLen = CombinedLongitudinalExtentM(
            Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
            Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Ds);
        const double BumperGapM = FMath::Abs(Ds) - CombinedHalfLen;
        OutField.NearestGapM = FMath::Min(OutField.NearestGapM, FMath::Max(0.0, BumperGapM));

        if (Ds > 0.0 && Ds <= YellowFlagScanWindowM && Ego.SpeedMps >= 18.0)
        {
            double OtherRefV = 0.0, OtherRefK = 0.0, OtherRefLat = 0.0, OtherHalfW = EgoHalfW, OtherRefAcc = 0.0;
            SampleTrackPreview(Preview, Other.StationM, OtherRefV, OtherRefK, OtherRefLat, OtherHalfW, OtherRefAcc);
            const bool bPlanBakedWetNow = (ActiveCap && ActiveCap->bPlanBakedWet);
            const double WetSpeedScale = (Preview.WetnessField.IsWetActive() && !bPlanBakedWetNow)
                ? FMath::Sqrt(Preview.QueryWetMuRatio(Other.StationM, Other.LateralM, true)) : 1.0;
            const double EffOtherRefV = OtherRefV * WetSpeedScale;
            const bool bNormalCornerBraking = (Other.SpeedMps >= 8.0) && (OtherRefAcc < -2.0 || FMath::Abs(OtherRefK) > 0.008);
            const bool bMuchSlowerThanEgo = (Other.SpeedMps < 0.65 * Ego.SpeedMps);
            const bool bSlowRelative = Preview.HasSamples() && bMuchSlowerThanEgo && !bNormalCornerBraking
                && (EffOtherRefV >= 18.0)
                && (Other.SpeedMps < 0.35 * EffOtherRefV);
            const bool bFastSectionObstacle = bMuchSlowerThanEgo && !bNormalCornerBraking
                && (Preview.HasSamples()
                    ? (EffOtherRefV >= 30.0 && Other.SpeedMps < 8.0)
                    : (Other.SpeedMps < PhysConst.MinSafeSpeedMps));
            if (Other.bRecovering || bSlowRelative || bFastSectionObstacle)
            {
                FYellowFlagObstacle Obs;
                Obs.CarIndex = Other.CarIndex;
                Obs.DsM = Ds;
                Obs.BumperGapM = FMath::Max(0.0, BumperGapM);
                Obs.LateralM = Other.LateralM;
                Obs.HalfWidthM = Other.HalfWidthM;
                Obs.SpeedMps = Other.SpeedMps;
                Obs.RefSpeedMps = OtherRefV;
                Obs.bRecovering = Other.bRecovering;
                if (OutField.NumYellowFlagObstacles < MaxYellowFlagObstacles)
                {
                    OutField.YellowFlagObstacles[OutField.NumYellowFlagObstacles++] = Obs;
                }
                else if (Obs.DsM < OutField.YellowFlagObstacles[MaxYellowFlagObstacles - 1].DsM)
                {
                    OutField.YellowFlagObstacles[MaxYellowFlagObstacles - 1] = Obs;
                }
                for (int32 K = OutField.NumYellowFlagObstacles - 1; K > 0; --K)
                {
                    if (OutField.YellowFlagObstacles[K].DsM < OutField.YellowFlagObstacles[K - 1].DsM)
                    {
                        Swap(OutField.YellowFlagObstacles[K], OutField.YellowFlagObstacles[K - 1]);
                    }
                    else break;
                }
                OutField.bYellowFlagAhead = true;
            }
        }

        if (Ds > C.AheadSenseWindowM || Ds < -C.RearSenseWindowM)
            continue;

        const double AbsDs = FMath::Abs(Ds);
        if (NumSelected < MaxTrackedNeighbors)
        {
            Selected[NumSelected++] = { I, Ds, BumperGapM, AbsDs };
        }
        else
        {
            int32 WorstIdx = 0;
            for (int32 K = 1; K < MaxTrackedNeighbors; ++K)
            {
                if (Selected[K].AbsDsM > Selected[WorstIdx].AbsDsM)
                    WorstIdx = K;
            }
            if (AbsDs < Selected[WorstIdx].AbsDsM)
            {
                Selected[WorstIdx] = { I, Ds, BumperGapM, AbsDs };
            }
        }
    }

    for (int32 I = 1; I < NumSelected; ++I)
    {
        const SpatialFieldDetail::FSelectedCandidate Key = Selected[I];
        int32 J = I - 1;
        while (J >= 0 && (Selected[J].AbsDsM > Key.AbsDsM
            || (FMath::IsNearlyEqual(Selected[J].AbsDsM, Key.AbsDsM, 1.e-6)
                && AllCars[Selected[J].ArrayIdx].CarIndex > AllCars[Key.ArrayIdx].CarIndex)))
        {
            Selected[J + 1] = Selected[J];
            --J;
        }
        Selected[J + 1] = Key;
    }

    TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps> EgoBaselineSteps;
    SpatialFieldDetail::RolloutCarTrajectory(Ego, Preview, false, Ego.LateralM, 2.0, EgoBaselineSteps);

    const double SideBySideBufferM = C.SideBySideBufferM;
    double BestSideAbsDs = PhysConst.HugeCost;
    double BestLeftSideAbsDn = PhysConst.HugeCost;
    double BestRightSideAbsDn = PhysConst.HugeCost;
    double BestAheadGap = PhysConst.HugeCost;
    double BestInlineAheadGap = PhysConst.HugeCost;
    bool bFoundDirectInlineAhead = false;
    double BestBehindGap = PhysConst.HugeCost;
    double BestRearLeftGap = PhysConst.HugeCost;
    double BestRearRightGap = PhysConst.HugeCost;

    OutField.NumNeighbors = NumSelected;
    for (int32 NIdx = 0; NIdx < NumSelected; ++NIdx)
    {
        const FCarKinematicInput& Other = AllCars[Selected[NIdx].ArrayIdx];
        FNeighborPrediction& Pred = OutField.Neighbors[NIdx];
        Pred.CarIndex = Other.CarIndex;
        Pred.InitialDsM = Selected[NIdx].DsM;
        Pred.InitialBumperGapM = Selected[NIdx].BumperGapM;
        Pred.InitialDnM = Other.LateralM - Ego.LateralM;
        Pred.SpeedMps = Other.SpeedMps;
        Pred.AccelMps2 = Other.AccelMps2;
        Pred.FilteredAccelMps2 = Other.bHasFilteredAccel ? Other.FilteredAccelMps2 : Other.AccelMps2;
        Pred.LateralVelMps = Other.LateralVelMps;
        Pred.HalfWidthM = Other.HalfWidthM;
        Pred.HalfLengthM = Other.HalfLengthM;
        Pred.FrontOverhangM = Other.FrontOverhangM;
        Pred.RearOverhangM = Other.RearOverhangM;
        Pred.bIsHuman = Other.bIsHuman;

        const double CombinedHalfLen = CombinedLongitudinalExtentM(
            Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
            Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Pred.InitialDsM);
        // Pillar 1: Curved-corridor arc-length headway ds_arc = ds_center * clamp(1 - n_avg * kappa, 0.72, 1.28)
        // eliminating inside/outside path-length distortion and curved-corner chord jitter within 65 m.
        double DsArc = Pred.InitialDsM;
        const double AbsDsCenter = FMath::Abs(Pred.InitialDsM);
        if (Preview.HasSamples() && AbsDsCenter < 65.0)
        {
            const double MidS = SpatialFieldDetail::WrapStationPositive(Ego.StationM + 0.5 * Pred.InitialDsM, TrackLenM);
            double MidV = 0.0, MidK = 0.0, MidLat = 0.0, MidHw = EgoHalfW, MidAcc = 0.0;
            SampleTrackPreview(Preview, MidS, MidV, MidK, MidLat, MidHw, MidAcc);
            const double MeanLatM = 0.5 * (Ego.LateralM + Other.LateralM);
            const double RawArcScale = FMath::Clamp(1.0 - MeanLatM * MidK, 0.72, 1.28);
            const double LocalBlend = 1.0 - SmoothStepRange(30.0, 65.0, AbsDsCenter);
            DsArc = Pred.InitialDsM * FMath::Lerp(1.0, RawArcScale, LocalBlend);
        }
        Pred.InitialDsArcM = DsArc;
        Pred.InitialBumperGapArcM = FMath::Abs(DsArc) - CombinedHalfLen;

        const double CombinedHalfW = Ego.HalfWidthM + Other.HalfWidthM;
        const double AbsDs = FMath::Abs(Pred.InitialDsM);
        const double AbsDn = FMath::Abs(Pred.InitialDnM);
        Pred.Sector = SpatialFieldDetail::ClassifySector(Pred.InitialDsM, Pred.InitialDnM, CombinedHalfLen, CombinedHalfW);
        Pred.bLongitudinalOverlapNow = (AbsDs <= CombinedHalfLen + 0.80);
        Pred.bSameLaneNow = (AbsDn < CombinedHalfW + 0.55);

        // Determine whether neighbor is currently overlapped with any car (if so, it will hold its lane
        // instead of cutting blindly back to the racing line in our prediction).
        bool bNeighborHoldingLane = Pred.bLongitudinalOverlapNow;
        if (!bNeighborHoldingLane)
        {
            for (int32 M = 0; M < NumSelected; ++M)
            {
                if (M == NIdx) continue;
                const FCarKinematicInput& Peer = AllCars[Selected[M].ArrayIdx];
                const double SignedPeerDs = WrapStationDeltaM(Other.StationM, Peer.StationM, TrackLenM);
                const double PeerCombLen = CombinedLongitudinalExtentM(
                    Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(),
                    Peer.EffectiveFrontOverhangM(), Peer.EffectiveRearOverhangM(), SignedPeerDs);
                if (FMath::Abs(SignedPeerDs) <= PeerCombLen + 1.0)
                {
                    bNeighborHoldingLane = true;
                    break;
                }
            }
        }

        SpatialFieldDetail::RolloutCarTrajectory(Other, Preview, bNeighborHoldingLane, Other.LateralM, 1.8, Pred.Steps);

        // Compute continuous TTC, lateral clearance & overlap probability against Ego's baseline rollout.
        Pred.MinTtcS = PhysConst.LargeTimeS;
        Pred.MinLatClearanceM = PhysConst.LargeClearanceM;
        Pred.MaxOverlapProb = 0.0;
        Pred.bPredictedOverlap = false;

        for (int32 K = 0; K < PredHorizonSteps; ++K)
        {
            const FPredictedTrajectoryPoint& Ep = EgoBaselineSteps[K];
            const FPredictedTrajectoryPoint& Op = Pred.Steps[K];
            const double SignedDsK = WrapStationDeltaM(Ep.StationM, Op.StationM, TrackLenM);
            const double DsK = FMath::Abs(SignedDsK);
            const double CombLenK = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), SignedDsK);
            const double DnK = FMath::Abs(Op.LateralM - Ep.LateralM);
            const double LatClearK = DnK - CombinedHalfW;
            if (DsK <= CombLenK + 1.6)
            {
                Pred.bPredictedOverlap = true;
                Pred.MinLatClearanceM = FMath::Min(Pred.MinLatClearanceM, LatClearK);
                const double Prob = SpatialFieldDetail::ComputeOverlapProb(LatClearK, Op.LateralSigmaM);
                Pred.MaxOverlapProb = FMath::Max(Pred.MaxOverlapProb, Prob);
            }
            if (DsK <= CombLenK + 0.65 && LatClearK < 0.35 + 0.35 * Op.LateralSigmaM)
            {
                Pred.MinTtcS = FMath::Min(Pred.MinTtcS, Ep.TimeS);
            }
        }
        OutField.MinOverallTtcS = FMath::Min(OutField.MinOverallTtcS, Pred.MinTtcS);

        // Classify into primary operational slots (matching exact bumper/staggered geometry).
        const bool bActualOverlap = (AbsDs <= CombinedHalfLen - 0.60);
        const bool bStaggeredClose = (AbsDs <= CombinedHalfLen + SideBySideBufferM)
            && (AbsDn >= CombinedHalfW - 0.10);
        const bool bClearBesideForAhead = (AbsDs <= CombinedHalfLen - 0.80)
            && (AbsDn >= CombinedHalfW - 0.05);

        if (bActualOverlap || bStaggeredClose)
        {
            if (AbsDs < BestSideAbsDs)
            {
                BestSideAbsDs = AbsDs;
                OutField.ClosestSideIdx = NIdx;
            }
            if (Pred.InitialDnM < 0.0 && AbsDn < BestLeftSideAbsDn)
            {
                BestLeftSideAbsDn = AbsDn;
                OutField.ClosestLeftSideIdx = NIdx;
            }
            else if (Pred.InitialDnM >= 0.0 && AbsDn < BestRightSideAbsDn)
            {
                BestRightSideAbsDn = AbsDn;
                OutField.ClosestRightSideIdx = NIdx;
            }
        }

        if (Pred.InitialDsM > 0.0 && Pred.InitialBumperGapM < 75.0 && !bClearBesideForAhead)
        {
            if (Pred.InitialBumperGapM < BestAheadGap)
            {
                BestAheadGap = Pred.InitialBumperGapM;
                OutField.ClosestAheadIdx = NIdx;
            }
            // Also track the closest car ahead actually in or imminently converging into Ego's lane
            // so an adjacent-lane car in a multi-car pack can never mask a braking car directly ahead!
            // Strictly prioritize directly-inline cars over distant adjacent-lane trajectories.
            const bool bDirectlyInline = (AbsDn < CombinedHalfW + 0.95);
            const bool bImminentTtc = (Pred.MinTtcS < 1.50);
            if (bDirectlyInline)
            {
                if (!bFoundDirectInlineAhead || Pred.InitialBumperGapM < BestInlineAheadGap)
                {
                    bFoundDirectInlineAhead = true;
                    BestInlineAheadGap = Pred.InitialBumperGapM;
                    OutField.ClosestInlineAheadIdx = NIdx;
                }
            }
            else if (bImminentTtc && !bFoundDirectInlineAhead && Pred.InitialBumperGapM < BestInlineAheadGap)
            {
                BestInlineAheadGap = Pred.InitialBumperGapM;
                OutField.ClosestInlineAheadIdx = NIdx;
            }
        }
        else if (Pred.InitialDsM < 0.0 && Pred.InitialBumperGapM < 45.0 && !bActualOverlap && !bStaggeredClose)
        {
            if (Pred.InitialBumperGapM < BestBehindGap)
            {
                BestBehindGap = Pred.InitialBumperGapM;
                OutField.ClosestBehindIdx = NIdx;
            }
            if (Pred.Sector == ESpatialSector::RearQuarterLeft && Pred.InitialBumperGapM < BestRearLeftGap)
            {
                BestRearLeftGap = Pred.InitialBumperGapM;
                OutField.ClosestRearLeftIdx = NIdx;
            }
            else if (Pred.Sector == ESpatialSector::RearQuarterRight && Pred.InitialBumperGapM < BestRearRightGap)
            {
                BestRearRightGap = Pred.InitialBumperGapM;
                OutField.ClosestRearRightIdx = NIdx;
            }
        }
    }

    OutField.bHas3WideThreat = (OutField.ClosestLeftSideIdx != INDEX_NONE && OutField.ClosestRightSideIdx != INDEX_NONE);

    // 4. Build the 8-horizon Dynamic Free-Corridor Slice Graph (t = 0.0 .. 4.0 s)
    //    and AI 4.5 Pillar 3 2.0 s forward narrow/wet single-file gate (zero extra binary searches).
    const bool bWetActive = Preview.WetnessField.IsWetActive();
    const double DryMu = (ActiveCap && ActiveCap->DryMuBaseline > 0.2) ? ActiveCap->DryMuBaseline : 1.58;
    const double WetMu = (ActiveCap && ActiveCap->WetMuBaseline > 0.2) ? ActiveCap->WetMuBaseline : 0.78;
    for (int32 SIdx = 0; SIdx < NumCorridorSlices; ++SIdx)
    {
        const double T = SpatialFieldDetail::CorridorSliceTimesS[SIdx];
        double EgoSt = 0.0, EgoLat = 0.0, EgoSpd = 0.0, EgoSig = 0.0;
        SpatialFieldDetail::SampleTrajectoryAtTime(Ego, EgoBaselineSteps, T, TrackLenM, EgoSt, EgoLat, EgoSpd, EgoSig);

        double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = EgoHalfW, RAcc = 0.0;
        SampleTrackPreview(Preview, EgoSt, RV, RK, RLat, RHw, RAcc);
        const double Bnd = ComputeLegalSafeHalfWidthM(RHw, Ego.HalfWidthM, 0.55);

        if (T >= 0.25 && T <= 2.00)
        {
            const double WetFrac = bWetActive
                ? FMath::Clamp(Preview.WetnessField.QuerySurfaceWetnessAndGrip(EgoSt, 0.0, RHw).WetnessFrac, 0.0, 1.0)
                : 0.0;
            const double MuWet = bWetActive
                ? WetGripCal::ComputeCompoundSurfaceMuRatio(WetFrac, DryMu, WetMu) : 1.0;
            const double AbsK = FMath::Abs(RK);
            const double SpeedRef = FMath::Max(RV, EgoSpd);
            const double LatG = (SpeedRef * SpeedRef * AbsK) / 9.81;
            const double EdgeMarginM = FMath::Lerp(0.55, 0.85, WetFrac) + 0.35 * SmoothStepRange(0.005, 0.015, AbsK);
            const double WAvailM = 2.0 * FMath::Max(0.0, RHw - EdgeMarginM);
            const double WetLatDemand = LatG / FMath::Max(0.35, MuWet);
            const double WashoutAddM = bWetActive
                ? (7.5 * SmoothStepRange(1.45, 2.25, WetLatDemand)
                    * SmoothStepRange(38.0, 52.0, SpeedRef)
                    * SmoothStepRange(0.20, 0.70, WetFrac))
                : 0.0;
            const double WDoorM = FMath::Lerp(0.95, 1.65, 1.0 - MuWet)
                + 0.75 * SmoothStepRange(1.10, 1.70, LatG) + WashoutAddM;
            const double WReqM = 4.0 * Ego.HalfWidthM + WDoorM;
            if (WAvailM < OutField.NarrowAheadMinAvailWidthM)
            {
                OutField.NarrowAheadMinAvailWidthM = WAvailM;
                OutField.NarrowAheadReqWidthM = WReqM;
            }
            if (WAvailM < WReqM)
            {
                OutField.bNarrowAheadSingleFile = true;
                OutField.NarrowAheadTimeS = FMath::Min(OutField.NarrowAheadTimeS, T);
            }
        }

        FCorridorSlice& Slice = OutField.CorridorSlices[SIdx];
        Slice.TimeS = T;
        Slice.StationM = EgoSt;
        Slice.TrackLeftBoundM = -Bnd;
        Slice.TrackRightBoundM = Bnd;
        Slice.NumIntervals = 1;
        Slice.Intervals[0] = { -Bnd, Bnd };

        for (int32 NIdx = 0; NIdx < NumSelected; ++NIdx)
        {
            const FCarKinematicInput& Other = AllCars[Selected[NIdx].ArrayIdx];
            const FNeighborPrediction& Pred = OutField.Neighbors[NIdx];

            double OthSt = 0.0, OthLat = 0.0, OthSpd = 0.0, OthSig = 0.0;
            SpatialFieldDetail::SampleTrajectoryAtTime(Other, Pred.Steps, T, TrackLenM, OthSt, OthLat, OthSpd, OthSig);

            const double SignedDsT = WrapStationDeltaM(EgoSt, OthSt, TrackLenM);
            const double DsT = FMath::Abs(SignedDsT);
            const double CombLenT = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), SignedDsT);
            const double LongWindow = CombLenT + C.CorridorLongMarginM + 0.35 * T;
            if (DsT <= LongWindow)
            {
                const double LatMargin = Ego.HalfWidthM + Other.HalfWidthM + C.CorridorLatMarginM + 0.25 * OthSig;
                SpatialFieldDetail::SubtractBlockedInterval(Slice, OthLat - LatMargin, OthLat + LatMargin);
            }
        }
    }
}

FCandidateLaneSafety FTourAISpatialField::EvaluateCandidateLane(
    const FCarKinematicInput& Ego,
    const FSpatialField& SpatialField,
    const FTrackPreviewView& Preview,
    double TargetTrackLatM,
    double BlendRateMps,
    double MinDoorClearanceM,
    int32 IgnoreCarIndex,
    double HorizonTimeS)
{
    const auto& C = SpatialFieldDetail::SpatialCfg;
    FCandidateLaneSafety Out;
    const double TrackLenM = Preview.TrackLengthM;

    const double ClampedHorizonS = FMath::Clamp(HorizonTimeS, PredStepDtS, PredHorizonSteps * PredStepDtS);
    const int32 EvalSteps = FMath::Clamp(FMath::CeilToInt(ClampedHorizonS / PredStepDtS), 1, PredHorizonSteps);

    TStaticArray<FPredictedTrajectoryPoint, PredHorizonSteps> EgoCandSteps;
    SpatialFieldDetail::RolloutCarTrajectory(Ego, Preview, true, TargetTrackLatM, FMath::Max(0.5, BlendRateMps), EgoCandSteps);

    const double DeltaLatM = TargetTrackLatM - Ego.LateralM;
    const double TransTimeS = FMath::Clamp(FMath::Abs(DeltaLatM) / FMath::Max(1.5, BlendRateMps), 0.35, 1.35);
    const double SafeDoorClear = FMath::Max(0.35, MinDoorClearanceM);

    for (int32 K = 0; K < EvalSteps; ++K)
    {
        FPredictedTrajectoryPoint& Ep = EgoCandSteps[K];
        const double U = FMath::Clamp(Ep.TimeS / TransTimeS, 0.0, 1.0);
        const double QuinticBlend = U * U * U * (10.0 + U * (-15.0 + 6.0 * U));
        Ep.LateralM = Ego.LateralM + DeltaLatM * QuinticBlend;

        double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = Preview.FallbackHalfWidthM, RAcc = 0.0;
        SampleTrackPreview(Preview, Ep.StationM, RV, RK, RLat, RHw, RAcc);
        const double LegalBnd = ComputeLegalSafeHalfWidthM(RHw, Ego.HalfWidthM, 0.45);
        const double EdgeMargin = LegalBnd - FMath::Abs(Ep.LateralM);
        Out.WorstCorridorMarginM = FMath::Min(Out.WorstCorridorMarginM, EdgeMargin);
        if (EdgeMargin < -0.15)
        {
            Out.bCorridorOpen = false;
        }
    }

    for (int32 NIdx = 0; NIdx < SpatialField.NumNeighbors; ++NIdx)
    {
        const FNeighborPrediction& Nb = SpatialField.Neighbors[NIdx];
        if (Nb.CarIndex == IgnoreCarIndex) continue;

        const double CombinedHalfW = Ego.HalfWidthM + Nb.HalfWidthM;

        for (int32 K = 0; K < EvalSteps; ++K)
        {
            const FPredictedTrajectoryPoint& Ep = EgoCandSteps[K];
            const FPredictedTrajectoryPoint& Op = Nb.Steps[K];
            const double SignedDsK = WrapStationDeltaM(Ep.StationM, Op.StationM, TrackLenM);
            const double DsK = FMath::Abs(SignedDsK);
            const double CombinedHalfLen = CombinedLongitudinalExtentM(
                Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
                Nb.EffectiveFrontOverhangM(), Nb.EffectiveRearOverhangM(), SignedDsK);
            const double DnK = FMath::Abs(Op.LateralM - Ep.LateralM);
            const double DoorClearK = DnK - CombinedHalfW;

            if (DsK <= CombinedHalfLen + 1.50)
            {
                Out.MinLatClearanceM = FMath::Min(Out.MinLatClearanceM, DoorClearK);
                const double Prob = SpatialFieldDetail::ComputeOverlapProb(DoorClearK, Op.LateralSigmaM);
                Out.MaxOverlapProb = FMath::Max(Out.MaxOverlapProb, Prob);

                if (DoorClearK < SafeDoorClear)
                {
                    if (Ep.TimeS < Out.MinTtcS)
                    {
                        Out.MinTtcS = Ep.TimeS;
                        Out.BlockingCarIndex = Nb.CarIndex;
                    }
                    Out.bBrakingZoneOverlapSafe = false;
                    if (DoorClearK < C.CandidateHardDoorFloorM)
                    {
                        Out.bCorridorOpen = false;
                    }
                }
            }
        }
    }

    return Out;
}
}
