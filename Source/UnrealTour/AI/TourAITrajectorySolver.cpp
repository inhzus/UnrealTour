#include "TourAITrajectorySolver.h"
#include "TourAISpatialField.h"

namespace TourAI
{
namespace TrajectorySolverDetail
{
    inline FVector2D RightNormal2D(FVector2D Tangent)
    {
        return FVector2D(-Tangent.Y, Tangent.X);
    }

    inline double SignedCircumCurvatureM(const FVector2D& Pm, const FVector2D& P0, const FVector2D& Pp)
    {
        const FVector2D A = P0 - Pm;
        const FVector2D B = Pp - P0;
        const double Denom = A.Size() * B.Size() * (A + B).Size();
        return Denom > 1.e-7 ? (2.0 * FVector2D::CrossProduct(A, B) / Denom) : 0.0;
    }

    inline double WrapPositiveM(double Val, double Len)
    {
        if (Len <= 1.e-6) return Val;
        const double M = FMath::Fmod(Val, Len);
        return M < 0.0 ? (M + Len) : M;
    }
}

double FTourAITrajectorySolver::ClampRacecraftOffsetToLegalAsphalt(
    double PlannedOffsetM,
    double DesiredLineOffsetM,
    double TrackHalfWidthM,
    double VehicleHalfWidthM,
    double EdgeMarginM)
{
    const double SafeBound = FTourAISpatialField::ComputeLegalSafeHalfWidthM(
        TrackHalfWidthM, VehicleHalfWidthM, EdgeMarginM);
    const double ClampedTotal = FMath::Clamp(PlannedOffsetM + DesiredLineOffsetM, -SafeBound, SafeBound);
    return ClampedTotal - PlannedOffsetM;
}

FDisplacedArcResult FTourAITrajectorySolver::SolveDisplacedArcBraking(const FOffLineSolveInput& Input)
{
    FDisplacedArcResult Out;
    if (!Input.Line || !Input.SharedPlan || !Input.SharedPlan->IsValid())
        return Out;

    const TourDrive::FRoute& Line = *Input.Line;
    const TourBrakePlanner::FRouteBrakePlan& Plan = *Input.SharedPlan;
    const int32 N = Plan.Samples.Num();
    if (N < 3 || Line.Length <= 1.0 || Line.Stations.Num() < N + 1)
        return Out;

    if (!Input.bUseTrackCenterlineLat
        && FMath::Abs(Input.CurrentOffsetM) < 0.20 && FMath::Abs(Input.TargetOffsetM) < 0.20)
        return Out;

    const double LineLenM = Line.Length * 0.01;
    const double SafeSpeed = FMath::Max(8.0, Input.CurrentSpeedMps);

    // Optional live Step 13 thermal grip scaling (1.0 when !bValid).
    const double ThermalGripScale = Input.Thermal.bValid
        ? FMath::Clamp(0.5 * (Input.Thermal.FrontGripScale + Input.Thermal.RearGripScale), 0.72, 1.05)
        : 1.0;
    const double DirtyDfScale = FMath::Clamp(Input.DirtyAirDownforceScale, 0.65, 1.0);
    const double EffDownforceUse = FMath::Clamp(Input.DownforceUse * DirtyDfScale, 0.1, 1.2);
    const double EffLatUse = FMath::Clamp(Input.LateralUse * ThermalGripScale, 0.35, 1.0);
    const double EffBrakeUse = FMath::Clamp(Input.BrakeUse * ThermalGripScale, 0.35, 1.0);
    const double TrailExp = FMath::Clamp(Input.TrailBrakeExponent, 0.40, 2.0);
    const double Mass = FMath::Max(100.0, Input.BrakeEnv.MassKg);
    const double Gravity = FMath::Max(1.0, Input.BrakeEnv.Gravity);

    TourBrakePlanner::FBrakeEnvelope CornerEnv = Input.BrakeEnv;
    CornerEnv.LateralUse = EffLatUse;
    CornerEnv.DownforceUse = EffDownforceUse;

    TourBrakePlanner::FBrakeEnvelope BrakeLatEnv = Input.BrakeEnv;
    BrakeLatEnv.LateralUse = FMath::Clamp(FMath::Max(EffLatUse * 0.99, 0.91), 0.91, 0.94);
    BrakeLatEnv.DownforceUse = EffDownforceUse;

    TourBrakePlanner::FBrakeEnvelope BrakeEnv = Input.BrakeEnv;
    BrakeEnv.BrakeUse = EffBrakeUse;
    BrakeEnv.DownforceUse = EffDownforceUse;

    // 1. Sample 31 displaced 2D points across [0, 180 m] ahead of HereAlongM (strictly stack-allocated).
    //    When bUseTrackCenterlineLat is true, build the exact parallel corridor along TargetTrackLateralM
    //    so turn-in swings of the optimal racing line never distort the displaced corner arc.
    TStaticArray<FVector2D, MaxDisplacedArcSamples> DispPts;
    TStaticArray<double, MaxDisplacedArcSamples> OptSpeed;
    TStaticArray<double, MaxDisplacedArcSamples> OptSignedK;
    TStaticArray<double, MaxDisplacedArcSamples> AppliedOff;
    TStaticArray<double, MaxDisplacedArcSamples> GradeRad;

    const double EvalOffsetM = (FMath::Abs(Input.TargetOffsetM) > 0.25)
        ? Input.TargetOffsetM : Input.CurrentOffsetM;

    for (int32 I = 0; I < MaxDisplacedArcSamples; ++I)
    {
        const double SampleAlongM = TrajectorySolverDetail::WrapPositiveM(Input.HereAlongM + I * DisplacedArcStepM, LineLenM);
        const double SampleAlongCm = SampleAlongM * 100.0;
        const int32 Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, SampleAlongCm) - 1, 0, N - 1);
        const int32 NextEdge = (Edge + 1) % N;
        const double SpanCm = FMath::Max(1.e-4, Line.Stations[Edge + 1] - Line.Stations[Edge]);
        const double Alpha = FMath::Clamp((SampleAlongCm - Line.Stations[Edge]) / SpanCm, 0.0, 1.0);

        const FVector2D BasePtM = FMath::Lerp(Plan.Samples[Edge].PointM, Plan.Samples[NextEdge].PointM, Alpha);
        const FVector2D Tang = (Plan.Samples[NextEdge].PointM - Plan.Samples[Edge].PointM).GetSafeNormal();
        const FVector2D Nrm = TrajectorySolverDetail::RightNormal2D(Tang);

        const double PlanLat = FMath::Lerp(Plan.Samples[Edge].LateralOffsetM, Plan.Samples[NextEdge].LateralOffsetM, Alpha);
        const double HalfW = (Input.CenterHalfWidthsM && Input.NumHalfWidths == N)
            ? FMath::Lerp(Input.CenterHalfWidthsM[Edge], Input.CenterHalfWidthsM[NextEdge], Alpha)
            : (Line.HalfWidth * 0.01);

        const double RawLineOff = Input.bUseTrackCenterlineLat
            ? (Input.TargetTrackLateralM - PlanLat) : EvalOffsetM;
        const double LegalOff = ClampRacecraftOffsetToLegalAsphalt(
            PlanLat, RawLineOff, HalfW, Input.VehicleHalfWidthM, 0.85);
        AppliedOff[I] = LegalOff;
        DispPts[I] = BasePtM + Nrm * LegalOff;
        OptSpeed[I] = FMath::Lerp(Plan.Samples[Edge].TargetSpeedMps, Plan.Samples[NextEdge].TargetSpeedMps, Alpha);
        OptSignedK[I] = FMath::Lerp(Plan.Samples[Edge].SignedCurvatureInvM, Plan.Samples[NextEdge].SignedCurvatureInvM, Alpha);
        const double Grade = Input.bSteep3DCircuit
            ? FMath::Lerp(Plan.Samples[Edge].Grade, Plan.Samples[NextEdge].Grade, Alpha) : 0.0;
        GradeRad[I] = FMath::Clamp(FMath::Atan(Grade), -0.52, 0.52);
    }

    // 2. Compute exact discrete displaced-path curvature K_eff[I] and displaced corner speed ceiling V_lim[I].
    //    Straight segments (|K_opt| <= 0.0022) remain completely uncapped so pull-outs keep 100% tow speed.
    TStaticArray<double, MaxDisplacedArcSamples> AbsKEff;
    TStaticArray<double, MaxDisplacedArcSamples> SegLenM;
    TStaticArray<double, MaxDisplacedArcSamples> VLim;

    double PeakAbsK = 0.0;
    double MinApexV = 999.0;
    bool bHasTighterArcAhead = false;

    for (int32 I = 0; I < MaxDisplacedArcSamples; ++I)
    {
        const double OptK = OptSignedK[I];
        const double AbsOptK = FMath::Abs(OptK);
        double SignedKDisp = OptK;
        if (AbsOptK > 0.0085 && I >= 1 && I <= MaxDisplacedArcSamples - 2)
        {
            SignedKDisp = TrajectorySolverDetail::SignedCircumCurvatureM(DispPts[I - 1], DispPts[I], DispPts[I + 1]);
        }
        else if (I >= 2 && I <= MaxDisplacedArcSamples - 3)
        {
            SignedKDisp = TrajectorySolverDetail::SignedCircumCurvatureM(DispPts[I - 2], DispPts[I], DispPts[I + 2]);
        }
        else if (I >= 1 && I <= MaxDisplacedArcSamples - 2)
        {
            SignedKDisp = TrajectorySolverDetail::SignedCircumCurvatureM(DispPts[I - 1], DispPts[I], DispPts[I + 1]);
        }

        const bool bRoadCurves = AbsOptK > 0.0022;
        const bool bInsideOfBend = bRoadCurves && ((OptK * AppliedOff[I]) > 0.0);
        const bool bOutsideOfBend = bRoadCurves && ((OptK * AppliedOff[I]) < 0.0) && (FMath::Abs(AppliedOff[I]) > 0.40);

        double EffAbsK = AbsOptK;
        if (bInsideOfBend)
        {
            const double InsideM = FMath::Abs(AppliedOff[I]);
            const double ROpt = 1.0 / AbsOptK;
            const double REff = FMath::Max(8.0, ROpt - InsideM * 1.05);
            const double AnalyticAbsK = 1.0 / REff;
            EffAbsK = FMath::Max(FMath::Abs(SignedKDisp), AnalyticAbsK);
        }
        else if (bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves))
        {
            // A parallel centerline lane (whether outside or inside) cannot cut across the full track width
            // like the TUMFTM out-in-out racing line; use its true displaced-path curvature so both inside
            // and outside 2-wide cars respect their true geometric cornering radius without washing wide!
            EffAbsK = FMath::Max(FMath::Abs(SignedKDisp), (bOutsideOfBend && FMath::Abs(AppliedOff[I]) > 1.5) ? (AbsOptK * 1.06) : 0.0);
        }
        else if (bRoadCurves)
        {
            EffAbsK = FMath::Abs(SignedKDisp);
        }
        else
        {
            // Straight segment: zero curvature penalty (100% straight-line braking & acceleration).
            EffAbsK = 0.0;
        }

        AbsKEff[I] = EffAbsK;
        PeakAbsK = FMath::Max(PeakAbsK, EffAbsK);

        double LocalLimit = 120.0;
        if (bInsideOfBend && EffAbsK > AbsOptK * 1.02)
        {
            bHasTighterArcAhead = true;
            const double PhysCornerV = TourBrakePlanner::CornerSpeedMps(CornerEnv, 1.0 / EffAbsK);
            const double GeoScaledV = OptSpeed[I] * FMath::Sqrt(AbsOptK / EffAbsK) * 0.985;
            LocalLimit = FMath::Min(PhysCornerV, GeoScaledV);
            MinApexV = FMath::Min(MinApexV, LocalLimit);
        }
        else if ((bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves)) && EffAbsK > AbsOptK * 1.04)
        {
            bHasTighterArcAhead = true;
            const double PhysCornerV = TourBrakePlanner::CornerSpeedMps(CornerEnv, 1.0 / EffAbsK);
            const double OutMargin = (bOutsideOfBend && FMath::Abs(AppliedOff[I]) > 1.5) ? 0.955 : 0.980;
            const double GeoScaledV = OptSpeed[I] * FMath::Sqrt(AbsOptK / EffAbsK) * OutMargin;
            LocalLimit = FMath::Min(PhysCornerV, GeoScaledV);
            MinApexV = FMath::Min(MinApexV, LocalLimit);
        }
        VLim[I] = LocalLimit;

        if (I + 1 < MaxDisplacedArcSamples)
        {
            SegLenM[I] = FMath::Max(0.5, (DispPts[I + 1] - DispPts[I]).Size());
        }
    }
    SegLenM[MaxDisplacedArcSamples - 1] = DisplacedArcStepM;

    // 3. Exact coupled friction-ellipse ggv backward speed integration from I = 29 down to 0.
    //    Straight approach (|K_eff| == 0) gets 100% straight-line braking capacity (NEVER 0.68x!).
    const TourBrakePlanner::FDecelBreakdown StraightDecel = TourBrakePlanner::DecelAtSpeed(BrakeEnv, SafeSpeed, 1.0);
    Out.StraightBrakeDecelMps2 = StraightDecel.DecelMps2;
    Out.PeakEffectiveCurvInvM = PeakAbsK;
    Out.MinApexSpeedMps = (MinApexV < 900.0) ? MinApexV : 0.0;

    if (!bHasTighterArcAhead)
        return Out;

    TStaticArray<double, MaxDisplacedArcSamples> VBack;
    VBack[MaxDisplacedArcSamples - 1] = VLim[MaxDisplacedArcSamples - 1];

    for (int32 I = MaxDisplacedArcSamples - 2; I >= 0; --I)
    {
        const double VNext = VBack[I + 1];
        const double KMid = 0.5 * (AbsKEff[I] + AbsKEff[I + 1]);
        const double Slope = Input.bSteep3DCircuit ? 0.5 * (GradeRad[I] + GradeRad[I + 1]) : 0.0;
        const double GradDeg = Input.bSteep3DCircuit ? FMath::RadiansToDegrees(Slope) : 0.0;

        const TourBrakePlanner::FDecelBreakdown Dec = TourBrakePlanner::DecelAtSpeed(BrakeEnv, VNext, 1.0, 1.0, GradDeg);
        const double AeroRollN = Dec.DragN + FMath::Max(0.0, BrakeEnv.Crr) * (Dec.FrontLoadN + Dec.RearLoadN);
        const double TireBrakeN = FMath::Max(0.0, Dec.TotalN - AeroRollN);

        const double MaxLatMps2 = FMath::Max(0.5, TourBrakePlanner::LateralAccelG(BrakeLatEnv, VNext, 1.0) * Gravity);
        const double RLat = FMath::Clamp((VNext * VNext * KMid) / MaxLatMps2, 0.0, 1.0);
        const double LongShare = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), TrailExp);
        const double GradeAccel = Input.bSteep3DCircuit ? (Gravity * FMath::Sin(Slope)) : 0.0;

        const double CoupledBrakeMps2 = FMath::Max(0.5, (TireBrakeN * LongShare + AeroRollN) / Mass + GradeAccel);
        const double VEntry = FMath::Sqrt(VNext * VNext + 2.0 * CoupledBrakeMps2 * SegLenM[I]);
        VBack[I] = FMath::Min(VLim[I], VEntry);
    }

    const double SolvedEntryCap = VBack[0];
    if (SolvedEntryCap > 1.0 && SolvedEntryCap < OptSpeed[0] - 0.15)
    {
        Out.SpeedCapMps = SolvedEntryCap;
        Out.bActive = true;
    }
    return Out;
}
}
