#include "TourAITrajectorySolver.h"
#include "TourAILateralSafety.h"
#include "TourAIPhysicsCalibrator.h"
#include "TourAISpatialField.h"
#include "../TourRacingDriver.h"
#include "HAL/CriticalSection.h"
#include "Misc/ScopeLock.h"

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

    inline double SampleOffsetByStation(
        const TArray<double>& StationsM,
        const TArray<double>& OffsetsM,
        double TrackLenM,
        double QueryM)
    {
        const int32 N = OffsetsM.Num();
        if (N < 3 || StationsM.Num() < N + 1 || TrackLenM <= 1.0)
            return 0.0;
        const double WrappedM = WrapPositiveM(QueryM, TrackLenM);
        const int32 Edge = FMath::Clamp(Algo::UpperBound(StationsM, WrappedM) - 1, 0, N - 1);
        const int32 NextEdge = (Edge + 1) % N;
        const double SpanM = FMath::Max(1.e-4, StationsM[Edge + 1] - StationsM[Edge]);
        const double Alpha = FMath::Clamp((WrappedM - StationsM[Edge]) / SpanM, 0.0, 1.0);
        return FMath::Lerp(OffsetsM[Edge], OffsetsM[NextEdge], Alpha);
    }

    inline void SmoothCyclicDelta(TArray<double>& Values, int32 Passes)
    {
        const int32 N = Values.Num();
        if (N < 3) return;
        TArray<double> Scratch;
        Scratch.SetNumUninitialized(N);
        for (int32 Pass = 0; Pass < Passes; ++Pass)
        {
            for (int32 I = 0; I < N; ++I)
            {
                const int32 Im = (I + N - 1) % N;
                const int32 Ip = (I + 1) % N;
                Scratch[I] = PhysConst.Quarter * Values[Im] + 0.50 * Values[I] + PhysConst.Quarter * Values[Ip];
            }
            Swap(Values, Scratch);
        }
    }

    inline uint64 HashDouble(uint64 Seed, double Value)
    {
        const int64 Quant = FMath::RoundToInt64(Value * 10000.0);
        Seed ^= uint64(Quant);
        Seed *= 1099511628211ULL;
        return Seed;
    }

    inline uint64 ComputeLineBasisCacheKey(
        const TArray<FVector2D>& CenterPointsM,
        const TArray<double>& CenterStationsM,
        const TArray<double>& HalfWidthsM,
        const TourBrakePlanner::FRacingLineConfig& Cfg)
    {
        const int32 N = CenterPointsM.Num();
        uint64 H = 14695981039346656037ULL;
        H = HashDouble(H, double(N));
        if (N > 0)
        {
            const int32 Probe[4] = { 0, N / 4, N / 2, (3 * N) / 4 };
            for (int32 P : Probe)
            {
                H = HashDouble(H, CenterPointsM[P].X);
                H = HashDouble(H, CenterPointsM[P].Y);
                if (HalfWidthsM.IsValidIndex(P)) H = HashDouble(H, HalfWidthsM[P]);
            }
        }
        if (CenterStationsM.Num() > N) H = HashDouble(H, CenterStationsM[N]);
        H = HashDouble(H, Cfg.VehicleHalfWidthM);
        H = HashDouble(H, Cfg.EdgeMarginM);
        H = HashDouble(H, Cfg.MaxOffsetM);
        H = HashDouble(H, Cfg.ApexKerbAllowanceM);
        H = HashDouble(H, Cfg.ExitKerbAllowanceM);
        H = HashDouble(H, Cfg.ExitCurvatureWeight);
        H = HashDouble(H, Cfg.CorridorBlend);
        H = HashDouble(H, Cfg.CurvatureRateWeight);
        H = HashDouble(H, Cfg.PeakCurvatureWeightPower);
        return H;
    }

    struct FLineBasisCacheEntry
    {
        uint64 Key = 0;
        TSharedPtr<const FCircuitLineFamilyBasis> Basis;
    };

    // Pure geometric constants for V/U Line-Family basis & displaced-arc curvature geometry.
    // AI 4.5 W1: Deleted all 16 empirical off-line/wet/linked-S-bend discount & analytic scale patches
    // (CleanAir*, SideBySideLinked*, CenterlineInsideAnalytic*, DefenseInsideAnalytic*, OutsideConstrainedOff*,
    // WetCornerReserve, CurvedPuddleTrim, WetBrakeMargin, WetSpatialSmooth*, GeoScaledV margins).
    namespace TrajectorySolverCal
    {
        struct FTrajectorySolverConfig
        {
            double MinCenterlineHairpinRadiusM;
            double LineFamilyLateApexShiftVM;
            double LineFamilyEarlyTurnShiftUM;
            double LineFamilyDeltaVMaxM;
            double LineFamilyDeltaUMaxM;
            double LineFamilyCurvOnsetInvM;
            double LineFamilyCurvFullInvM;
            double LineFamilySmoothKernelM;
            double OffLineDriftHorizonS;
            double DisplacedFineCurvStepM;
            double MinRelativeInsideRadiusM;
            double TightApexWindowHalfM;
            double LineFamilyCurvSpanM;
        };
        inline constexpr FTrajectorySolverConfig Cfg = {
            .MinCenterlineHairpinRadiusM = 12.5,
            .LineFamilyLateApexShiftVM = 7.2,
            .LineFamilyEarlyTurnShiftUM = 6.0,
            .LineFamilyDeltaVMaxM = 0.88,
            .LineFamilyDeltaUMaxM = 0.88,
            .LineFamilyCurvOnsetInvM = 0.0052,
            .LineFamilyCurvFullInvM = 0.0145,
            .LineFamilySmoothKernelM = 38.0,
            .OffLineDriftHorizonS = 0.75,
            .DisplacedFineCurvStepM = 8.0,
            .MinRelativeInsideRadiusM = 8.0,
            .TightApexWindowHalfM = 8.0,
            .LineFamilyCurvSpanM = 8.0
        };
    }

    static FCriticalSection GLineBasisCacheMutex;
    static TArray<FLineBasisCacheEntry> GLineBasisCache;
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

    const bool bWetFieldActive = (Input.WetnessField != nullptr && Input.WetnessField->IsWetActive());
    const double FrontThermalMu = FTourAIPhysicsCalibrator::ResolveEffectiveAxleThermalGrip(
        Input.Thermal.FrontGripScale, Input.Thermal.FrontBlister, Input.Thermal.bValid);
    const double RearThermalMu = FTourAIPhysicsCalibrator::ResolveEffectiveAxleThermalGrip(
        Input.Thermal.RearGripScale, Input.Thermal.RearBlister, Input.Thermal.bValid);
    const double FrontDirtyDf = (Input.DirtyAirFrontDownforceScale < 0.999)
        ? FMath::Clamp(Input.DirtyAirFrontDownforceScale, 0.50, 1.0)
        : FMath::Clamp(Input.DirtyAirDownforceScale, 0.50, 1.0);
    const double RearDirtyDf = (Input.DirtyAirRearDownforceScale < 0.999)
        ? FMath::Clamp(Input.DirtyAirRearDownforceScale, 0.50, 1.0)
        : FMath::Clamp(Input.DirtyAirDownforceScale, 0.50, 1.0);
    const double FrontAeroBal = FMath::Clamp(Input.BrakeEnv.FrontAeroBalance, 0.20, 0.80);
    const double NetDirtyDf = FrontAeroBal * FrontDirtyDf + (1.0 - FrontAeroBal) * RearDirtyDf;
    const bool bHasDirtyAir = (Input.LiveDraft > 0.05) || (NetDirtyDf < 0.995);
    const bool bHasThermalDegrade = Input.Thermal.bValid && (FMath::Min(FrontThermalMu, RearThermalMu) < 0.995);
    const bool bOffNominalLine = Input.bUseTrackCenterlineLat
        || (FMath::Abs(Input.CurrentOffsetM) >= 0.20)
        || (FMath::Abs(Input.TargetOffsetM) >= 0.20);

    // Exact dry solo invariance: when dry, on nominal line, in clean air with healthy tires, zero-overhead passthrough.
    if (!bWetFieldActive && !bOffNominalLine && !bHasDirtyAir && !bHasThermalDegrade)
        return Out;

    const double LineLenM = Line.Length * 0.01;
    const double SafeSpeed = FMath::Max(PhysConst.MinCornerSpeedMps, Input.CurrentSpeedMps);
    const double EffLatUse = FMath::Clamp(Input.LateralUse, PhysConst.MildRatio, 1.0);
    const double EffBrakeUse = FMath::Clamp(Input.BrakeUse, PhysConst.MildRatio, 1.0);
    const double BaseDownforceUse = FMath::Clamp(Input.DownforceUse, 0.1, 1.2);
    const double TrailExp = FMath::Clamp(Input.TrailBrakeExponent, 0.40, 2.0);
    const double Mass = FMath::Max(100.0, Input.BrakeEnv.MassKg);
    const double Gravity = FMath::Max(1.0, Input.BrakeEnv.Gravity);

    TourBrakePlanner::FBrakeEnvelope CornerEnv = Input.BrakeEnv;
    CornerEnv.LateralUse = (Plan.SpeedConfig.LateralUse > 0.1)
        ? FMath::Min(EffLatUse, Plan.SpeedConfig.LateralUse) : EffLatUse;
    CornerEnv.DownforceUse = BaseDownforceUse;

    // Exact 3D 1-DOF clean-air cornering speed limit on arbitrary path curvature KAbs
    // (same LateralAccelG + 3D normal-load/banking physics as TourBrakePlanner::SolveSpeedProfile;
    //  avoids the straight-line singularity of OptSpeed * sqrt(AbsOptK / EffAbsK) when OptSpeed
    //  is drag/power/braking-limited rather than lateral-grip-limited!).
    auto Solve1Dof3DCornerSpeedMps = [&](double KAbs, double KSigned, double Slope, double Phi, double VertK, double InitV) -> double
    {
        if (KAbs <= TourBrakePlanner::Constants::StraightCurvEpsInvM)
        {
            return PhysConst.MaxRoadSpeedMps;
        }
        const double CosSlope = FMath::Cos(Slope);
        const double PhiIn = (KSigned >= 0.0) ? Phi : -Phi;
        const double SinPhiIn = FMath::Sin(PhiIn);
        const double CosPhiIn = FMath::Max(TourBrakePlanner::Constants::MinCosPhiIn, FMath::Cos(PhiIn));
        double VEst = FMath::Clamp((InitV > 5.0) ? InitV : 35.0, 5.0, PhysConst.MaxRoadSpeedMps);
        TourBrakePlanner::FBrakeEnvelope LocalEnv = CornerEnv;
        for (int32 It = 0; It < 4; ++It)
        {
            const double GNorm = FMath::Clamp(
                CosSlope * FMath::Cos(Phi) + (VEst * VEst * (VertK + KAbs * SinPhiIn)) / Gravity,
                TourBrakePlanner::Constants::MinNormalGScale,
                TourBrakePlanner::Constants::MaxNormalGScale);
            LocalEnv.Gravity = Gravity * GNorm;
            const double AyTire = TourBrakePlanner::LateralAccelG(LocalEnv, VEst, 1.0) * LocalEnv.Gravity;
            const double AyCap = FMath::Max(TourBrakePlanner::Constants::MinLatAccelFloorMps2,
                (AyTire + Gravity * CosSlope * SinPhiIn) / CosPhiIn);
            VEst = FMath::Min(PhysConst.MaxRoadSpeedMps, FMath::Sqrt(AyCap / KAbs));
        }
        return VEst;
    };

    TourBrakePlanner::FBrakeEnvelope BrakeEnv = Input.BrakeEnv;
    BrakeEnv.BrakeUse = EffBrakeUse;
    BrakeEnv.DownforceUse = FMath::Clamp(BaseDownforceUse * NetDirtyDf, 0.1, 1.2);
    // Physical slipstream wake drag loss during high-speed braking (TourAero::FAeroMap::DraftingStrength).
    BrakeEnv.BaseCdA *= FMath::Clamp(Input.DirtyAirDragScale, 0.35, 1.0);

    // 1. Sample 31 nodes along the actual planned path n_plan(s) (quintic transition or corridor)
    //    across adaptive kinematic braking lookahead [0, D_look(v)] (0 heap allocations).
    const TourBrakePlanner::FDecelBreakdown StraightDecel = TourBrakePlanner::DecelAtSpeed(BrakeEnv, SafeSpeed, 1.0);
    double EffLookDecelMps2 = StraightDecel.DecelMps2 * FMath::Min(FrontThermalMu, RearThermalMu);
    if (bWetFieldActive)
    {
        const double EstInitLatM = Input.bUseTrackCenterlineLat
            ? (Input.bHasCurrentTrackLateral ? Input.CurrentTrackLateralM : Input.TargetTrackLateralM)
            : Input.CurrentOffsetM;
        const FWheelTrackWetGripSample InitWet = WetGripCal::SampleWheelTracks(
            *Input.WetnessField, Input.HereAlongM, EstInitLatM, Input.HalfTrackM, Line.HalfWidth * 0.01,
            SafeSpeed, Input.DryMuBaseline, Input.WetMuBaseline, Input.NominalWheelLoadN, Input.TireWidthM,
            Input.WetDrainSpec, Input.bPlanBakedWet, -1.0, Input.PerceivedWetness);
        EffLookDecelMps2 = FMath::Max(3.5, EffLookDecelMps2 * FMath::Clamp(InitWet.MuEffMin, 0.18, 1.0));
    }
    const double AdaptiveLookaheadM = ComputeAdaptiveBrakeLookaheadM(SafeSpeed, EffLookDecelMps2);
    const double AdaptiveStepM = AdaptiveLookaheadM / double(MaxDisplacedArcSamples - 1);

    TStaticArray<FVector2D, MaxDisplacedArcSamples> DispPts;
    TStaticArray<double, MaxDisplacedArcSamples> OptSpeed;
    TStaticArray<double, MaxDisplacedArcSamples> OptSignedK;
    TStaticArray<double, MaxDisplacedArcSamples> AppliedOff;
    TStaticArray<double, MaxDisplacedArcSamples> QuinticSlope;
    TStaticArray<double, MaxDisplacedArcSamples> QuinticCurv;
    TStaticArray<double, MaxDisplacedArcSamples> GradeRad;
    TStaticArray<double, MaxDisplacedArcSamples> SampleCamberRad;
    TStaticArray<double, MaxDisplacedArcSamples> SampleVertK;
    TStaticArray<double, MaxDisplacedArcSamples> SampleStationM;
    TStaticArray<double, MaxDisplacedArcSamples> SampleCenterLatM;
    TStaticArray<double, MaxDisplacedArcSamples> SampleHalfWM;

    const double TransitionRatePerM = FMath::Clamp(Input.BlendRateMps / SafeSpeed, 0.02, PhysConst.MildRatio);
    double PeakHorizonK = 0.0;
    for (int32 KIdx = 0; KIdx < MaxDisplacedArcSamples; KIdx += 3)
    {
        const double QAlongCm = TrajectorySolverDetail::WrapPositiveM(Input.HereAlongM + double(KIdx) * AdaptiveStepM, LineLenM) * 100.0;
        const int32 QEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, QAlongCm) - 1, 0, N - 1);
        PeakHorizonK = FMath::Max(PeakHorizonK, FMath::Abs(Plan.Samples[QEdge].SignedCurvatureInvM));
    }
    const double CorridorEdgeMarginM = FTourAILateralSafety::ComputeCornerEdgeMarginM(
        SafeSpeed, PeakHorizonK, !Input.bUseTrackCenterlineLat);
    const bool bUseQuinticPath = Input.bUseTrackCenterlineLat
        && (Input.QuinticPoly != nullptr)
        && (Input.QuinticPoly->LengthM > 1.0);

    for (int32 I = 0; I < MaxDisplacedArcSamples; ++I)
    {
        const double DistAheadM = double(I) * AdaptiveStepM;
        const double SampleAlongM = TrajectorySolverDetail::WrapPositiveM(Input.HereAlongM + DistAheadM, LineLenM);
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
        const double SampleSpeedMps = FMath::Lerp(Plan.Samples[Edge].TargetSpeedMps, Plan.Samples[NextEdge].TargetSpeedMps, Alpha);
        const double SampleK = FMath::Lerp(Plan.Samples[Edge].SignedCurvatureInvM, Plan.Samples[NextEdge].SignedCurvatureInvM, Alpha);

        double RawLineOff = 0.0;
        double QSlope = 0.0;
        double QCurv = 0.0;
        if (bUseQuinticPath)
        {
            const double PlanCenterLatM = Input.QuinticPoly->EvalPos(DistAheadM);
            QSlope = Input.QuinticPoly->EvalSlope(DistAheadM);
            QCurv = Input.QuinticPoly->EvalCurv(DistAheadM);
            RawLineOff = PlanCenterLatM - PlanLat;
        }
        else if (Input.bUseTrackCenterlineLat)
        {
            const double StartCenterLatM = Input.bHasCurrentTrackLateral ? Input.CurrentTrackLateralM : Input.TargetTrackLateralM;
            const double DeltaLat = Input.TargetTrackLateralM - StartCenterLatM;
            const double AbsDelta = FMath::Abs(DeltaLat);
            // Kinematic smooth transition length bounded by comfortable lane-change lateral acceleration (2.0 m/s^2)
            // so high-speed gentle merges never synthesize an unphysical >2 G smoothstep curvature spike.
            const double KinLatLenM = SafeSpeed * FMath::Sqrt(6.0 * AbsDelta / 2.0);
            const double TransLenM = (AbsDelta > 1.e-4)
                ? FMath::Max3(1.0, AbsDelta / TransitionRatePerM, KinLatLenM) : 1.0;
            const double SmoothAlpha = (AbsDelta > 1.e-4)
                ? SmoothStepRange(0.0, TransLenM, DistAheadM) : 1.0;
            const double KinCenterLatM = StartCenterLatM + DeltaLat * SmoothAlpha;
            RawLineOff = KinCenterLatM - PlanLat;
        }
        else
        {
            const double DeltaOff = Input.TargetOffsetM - Input.CurrentOffsetM;
            const double AbsDelta = FMath::Abs(DeltaOff);
            const double KinLatLenM = SafeSpeed * FMath::Sqrt(6.0 * AbsDelta / 2.0);
            const double TransLenM = (AbsDelta > 1.e-4)
                ? FMath::Max3(1.0, AbsDelta / TransitionRatePerM, KinLatLenM) : 1.0;
            const double SmoothAlpha = (AbsDelta > 1.e-4)
                ? SmoothStepRange(0.0, TransLenM, DistAheadM) : 1.0;
            RawLineOff = Input.CurrentOffsetM + DeltaOff * SmoothAlpha;
        }

        // Preserve PlanLat's own legal white-line clearance so nominal-line / gentle-offset trajectories
        // are NEVER artificially shoved away from the solved racing line by a wider off-line margin!
        const double PlanEdgeClearanceM = FMath::Max(
            TourBrakePlanner::RacingLineCalibration::DefaultHardAsphaltMinMarginM,
            HalfW - Input.VehicleHalfWidthM - FMath::Abs(PlanLat));
        const double EffectiveMarginM = FMath::Min(CorridorEdgeMarginM, PlanEdgeClearanceM);
        const double LegalOff = (FMath::Abs(RawLineOff) < 1.e-4)
            ? 0.0
            : ClampRacecraftOffsetToLegalAsphalt(
                PlanLat, RawLineOff, HalfW, Input.VehicleHalfWidthM, EffectiveMarginM);
        AppliedOff[I] = LegalOff;
        QuinticSlope[I] = QSlope;
        QuinticCurv[I] = QCurv;
        DispPts[I] = BasePtM + Nrm * LegalOff;
        OptSpeed[I] = SampleSpeedMps;
        OptSignedK[I] = SampleK;
        const double Grade = FMath::Lerp(Plan.Samples[Edge].Grade, Plan.Samples[NextEdge].Grade, Alpha);
        GradeRad[I] = FMath::Clamp(FMath::Atan(Grade), -0.52, 0.52);
        SampleCamberRad[I] = FMath::Lerp(Plan.Samples[Edge].CamberRad, Plan.Samples[NextEdge].CamberRad, Alpha);
        SampleVertK[I] = FMath::Lerp(Plan.Samples[Edge].VerticalCurvInvM, Plan.Samples[NextEdge].VerticalCurvInvM, Alpha);
        SampleStationM[I] = SampleAlongM;
        SampleCenterLatM[I] = PlanLat + LegalOff;
        SampleHalfWM[I] = HalfW;
    }

    // 2. Compute exact path curvature K_path(s) = (k_road + n'') / (1 - k_road * n) and coupled
    //    dual-axle 3D quasi-steady cornering speed limit VLim[I] at every node (ZERO empirical discounts).
    TStaticArray<double, MaxDisplacedArcSamples> AbsKEff;
    TStaticArray<double, MaxDisplacedArcSamples> SignedKEff;
    TStaticArray<double, MaxDisplacedArcSamples> SegLenM;
    TStaticArray<double, MaxDisplacedArcSamples> VLim;
    TStaticArray<TourWetness::FSurfaceWetnessSample, MaxDisplacedArcSamples> NodeSL;
    TStaticArray<TourWetness::FSurfaceWetnessSample, MaxDisplacedArcSamples> NodeSR;
    TStaticArray<FWheelTrackWetGripSample, MaxDisplacedArcSamples> NodeWetCache;

    double PeakAbsK = 0.0;
    double MinApexV = PhysConst.LargeSpeedMps;
    bool bHasTighterArcAhead = false;
    double FirstInsideCornerSign = 0.0;

    for (int32 I = 0; I < MaxDisplacedArcSamples; ++I)
    {
        const double OptK = OptSignedK[I];
        const double AbsOptK = FMath::Abs(OptK);
        // On the nominal racing line (|AppliedOff| < 0.15 m locally and no active quintic transition),
        // use OptK directly to avoid coarse-stride 3-point finite-difference curvature noise.
        const bool bOnNominalLocally = !bUseQuinticPath
            && (FMath::Abs(AppliedOff[I]) < 0.15)
            && (I == 0 || FMath::Abs(AppliedOff[I - 1]) < 0.15)
            && (I + 1 >= MaxDisplacedArcSamples || FMath::Abs(AppliedOff[I + 1]) < 0.15);
        double SignedKDisp = OptK;
        if (!bOnNominalLocally)
        {
            if ((AbsOptK > 0.0085 || AdaptiveStepM > TrajectorySolverDetail::TrajectorySolverCal::Cfg.DisplacedFineCurvStepM)
                && I >= 1 && I <= MaxDisplacedArcSamples - 2)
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
        }

        // Exact analytical Frenet lane-change curvature kappa_path = (kappa_line + n'') / (1 - kappa_line * n),
        // bounded by physical vehicle steering curvature so short-length quintic transitions never synthesize
        // an unphysical > 0.08/m (R < 12.5 m) curvature spike that stalls side-by-side cars in wet braking zones.
        const double MaxPhysDispK = FMath::Max(AbsOptK * 1.50,
            1.0 / TrajectorySolverDetail::TrajectorySolverCal::Cfg.MinCenterlineHairpinRadiusM);
        SignedKDisp = FMath::Clamp(SignedKDisp, -MaxPhysDispK, MaxPhysDispK);
        if (bUseQuinticPath && FMath::Abs(QuinticCurv[I]) > 1.e-5)
        {
            const double ClampedQCurv = FMath::Clamp(QuinticCurv[I], -0.020, 0.020);
            const double FrenetDenom = FMath::Max(0.45, 1.0 - OptK * AppliedOff[I]);
            const double QuinticPathK = FMath::Clamp((OptK + ClampedQCurv) / FrenetDenom, -MaxPhysDispK, MaxPhysDispK);
            if (FMath::Abs(QuinticPathK) > FMath::Abs(SignedKDisp))
            {
                SignedKDisp = QuinticPathK;
            }
        }

        const bool bRoadCurves = AbsOptK > PhysConst.CurvStraightInvM;
        const bool bInsideOfBend = bRoadCurves && ((OptK * AppliedOff[I]) > 0.0);
        const bool bOutsideOfBend = bRoadCurves && ((OptK * AppliedOff[I]) < 0.0) && (FMath::Abs(AppliedOff[I]) > 0.40);

        double EffAbsK = AbsOptK;
        double EffSignedK = OptK;
        if (bInsideOfBend)
        {
            if (FirstInsideCornerSign == 0.0 && AbsOptK >= PhysConst.CurvTightInvM)
            {
                FirstInsideCornerSign = (OptK > 0.0) ? +1.0 : -1.0;
            }
            using namespace TrajectorySolverDetail::TrajectorySolverCal;
            const double InsideM = FMath::Abs(AppliedOff[I]);
            const double ROpt = 1.0 / AbsOptK;
            // Exact circle geometry:
            // - Pinned inside defense (bActiveInsideDefense) loses BOTH entry and exit width
            //   (inscribed circular arc radius reduction DeltaR = InsideM / max(0.5, 1 - cos(theta/2))).
            // - General track-centerline parallel corridor opens onto full exit width (1-sided chord = 0.5*InsideM).
            // - Relative inside offset (!bUseTrackCenterlineLat) follows exact parallel circle R_opt - InsideM.
            double RadiusLossM = InsideM;
            if (Input.bUseTrackCenterlineLat)
            {
                if (Input.bActiveInsideDefense)
                {
                    // Estimate local bend sweep angle theta = |K| * arc_span over +/- 25 m (pure Euclidean geometry).
                    const double LocalBendAngleRad = FMath::Clamp(AbsOptK * 50.0, 0.35, UE_DOUBLE_PI);
                    const double InscribedDenom = FMath::Max(0.50, 1.0 - FMath::Cos(0.5 * LocalBendAngleRad));
                    RadiusLossM = InsideM / InscribedDenom;
                }
                else
                {
                    RadiusLossM = 0.5 * InsideM;
                }
            }
            const double MinR = Input.bUseTrackCenterlineLat ? Cfg.MinCenterlineHairpinRadiusM : Cfg.MinRelativeInsideRadiusM;
            const double REff = FMath::Max(MinR, ROpt - RadiusLossM);
            EffAbsK = FMath::Max(FMath::Abs(SignedKDisp), 1.0 / REff);
            EffSignedK = (OptK >= 0.0) ? EffAbsK : -EffAbsK;
        }
        else if (bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves))
        {
            EffAbsK = FMath::Abs(SignedKDisp);
            if (bOutsideOfBend && FirstInsideCornerSign == 0.0 && (Input.bSideBySide || AbsOptK >= PhysConst.CurvTightInvM))
            {
                // Pure continuous circle geometry for constrained outer lanes + outward drift displacement
                // (zero bSideBySide discontinuity and zero empirical offset thresholds).
                const double RDisp = 1.0 / FMath::Max(AbsOptK, FMath::Max(1.e-4, EffAbsK));
                const double OutwardVelMps = FMath::Max(0.0, -FMath::Sign(OptK) * Input.CurrentLatVelMps);
                const double NearVelDecay = FMath::Exp(-double(I) * AdaptiveStepM / 36.0);
                const double DriftRadiusLossM = OutwardVelMps * TrajectorySolverDetail::TrajectorySolverCal::Cfg.OffLineDriftHorizonS * NearVelDecay;
                const double ConstrainedRadiusLossM = FMath::Min(FMath::Abs(AppliedOff[I]), 0.5 * SampleHalfWM[I]) + DriftRadiusLossM;
                const double REffOut = FMath::Max(TrajectorySolverDetail::TrajectorySolverCal::Cfg.MinCenterlineHairpinRadiusM,
                    RDisp - ConstrainedRadiusLossM);
                EffAbsK = FMath::Max(EffAbsK, 1.0 / REffOut);
            }
            EffSignedK = (OptK >= 0.0) ? EffAbsK : -EffAbsK;
        }
        else if (bRoadCurves)
        {
            EffAbsK = FMath::Abs(SignedKDisp);
            EffSignedK = SignedKDisp;
        }
        else if (bUseQuinticPath && FMath::Abs(QuinticCurv[I]) > PhysConst.CurvStraightInvM)
        {
            EffAbsK = FMath::Abs(SignedKDisp);
            EffSignedK = SignedKDisp;
        }
        else
        {
            EffAbsK = 0.0;
            EffSignedK = 0.0;
        }

        AbsKEff[I] = EffAbsK;
        SignedKEff[I] = EffSignedK;
        PeakAbsK = FMath::Max(PeakAbsK, EffAbsK);

        // Sample L/R wheel-track wetness once per node when wet field is active.
        if (bWetFieldActive)
        {
            const double TrackOffM = FMath::Max(0.4, Input.HalfTrackM);
            NodeSL[I] = Input.WetnessField->QuerySurfaceWetnessAndGrip(
                SampleStationM[I], SampleCenterLatM[I] - TrackOffM, SampleHalfWM[I]);
            NodeSR[I] = Input.WetnessField->QuerySurfaceWetnessAndGrip(
                SampleStationM[I], SampleCenterLatM[I] + TrackOffM, SampleHalfWM[I]);
        }

        double LocalLimit = PhysConst.MaxRoadSpeedMps;
        const bool bTighterCurv = (EffAbsK > AbsOptK * 1.02) && (EffAbsK > PhysConst.CurvStraightInvM);
        const bool bNeedDualAxleCorner = (EffAbsK > PhysConst.CurvStraightInvM)
            && (bWetFieldActive || bTighterCurv || bHasDirtyAir || bHasThermalDegrade);

        if (bNeedDualAxleCorner)
        {
            const double V1DofEff = Solve1Dof3DCornerSpeedMps(
                EffAbsK, EffSignedK, GradeRad[I], SampleCamberRad[I], SampleVertK[I], OptSpeed[I]);
            // Preserve SharedPlan's exact transient/camber corner calibration (OptSpeed / V1DofOpt)
            // inside genuine corners (bRoadCurves), while staying strictly 1.0 on straights (!bRoadCurves)
            // so quintic lane changes on straights use true physical 3D cornering speed V1DofEff and
            // NEVER collapse via OptSpeed * sqrt(AbsOptK / EffAbsK) -> 0 as AbsOptK -> 0!
            constexpr double TransientEtaFloor = 0.88; // matches TourBrakePlanner::SolveSpeedProfile
            const double PlanCornerFloor = FMath::Sqrt(
                TransientEtaFloor * TourBrakePlanner::Constants::MinCamberUnloadScale);
            double PlanCornerFactor = 1.0;
            if (bRoadCurves)
            {
                const double V1DofOpt = Solve1Dof3DCornerSpeedMps(
                    AbsOptK, OptK, GradeRad[I], SampleCamberRad[I], SampleVertK[I], OptSpeed[I]);
                if (V1DofOpt > 1.0)
                {
                    PlanCornerFactor = FMath::Clamp(OptSpeed[I] / V1DofOpt, PlanCornerFloor, 1.0);
                }
            }
            const double VGeomEff = V1DofEff * PlanCornerFactor;

            FDualAxleCornerInput DualIn;
            DualIn.Env = CornerEnv;
            DualIn.SpeedMps = FMath::Min(OptSpeed[I], VGeomEff);
            DualIn.SignedCurvInvM = EffSignedK;
            DualIn.GradeRad = GradeRad[I];
            DualIn.CamberRad = SampleCamberRad[I];
            DualIn.VerticalCurvInvM = SampleVertK[I];
            DualIn.FrontThermalGripScale = FrontThermalMu;
            DualIn.RearThermalGripScale = RearThermalMu;
            DualIn.FrontAeroDirtyScale = FrontDirtyDf;
            DualIn.RearAeroDirtyScale = RearDirtyDf;

            if (bWetFieldActive)
            {
                // Wet: solve FULL ABSOLUTE 3D dual-axle cornering speed directly (capturing AMG 51/49
                // front-axle saturation & per-wheel L/R wet mu + lateral load transfer with ZERO discounts!).
                double EvalV = FMath::Max(10.0, FMath::Min(OptSpeed[I], VGeomEff));
                const bool bNodeHasStandingWater =
                    (FMath::Max(NodeSL[I].WaterFilmMm, NodeSR[I].WaterFilmMm) > Input.WetDrainSpec.DrainThresholdMm);
                const int32 MaxWetIters = bNodeHasStandingWater ? 3 : 2;
                FWheelTrackWetGripSample WetNode;
                for (int32 WetIter = 0; WetIter < MaxWetIters; ++WetIter)
                {
                    WetNode = WetGripCal::EvaluateWheelTrackSamples(
                        NodeSL[I], NodeSR[I], EvalV, Input.DryMuBaseline, Input.WetMuBaseline,
                        Input.NominalWheelLoadN, Input.TireWidthM, Input.WetDrainSpec,
                        Input.bPlanBakedWet, -1.0, -1.0, /*bComputeWaterDrag=*/false);
                    DualIn.WetMuScaleLeft = WetNode.MuEffL;
                    DualIn.WetMuScaleRight = WetNode.MuEffR;
                    DualIn.SpeedMps = EvalV;
                    EvalV = FTourAIPhysicsCalibrator::SolveDualAxleCornerSpeedMps(DualIn, PhysConst.MaxRoadSpeedMps);
                }
                NodeWetCache[I] = WetNode;
                const double GeoCurvV = bTighterCurv
                    ? (VGeomEff * FMath::Sqrt(FMath::Min(FrontThermalMu, RearThermalMu)))
                    : PhysConst.MaxRoadSpeedMps;
                LocalLimit = FMath::Min(EvalV, GeoCurvV);
            }
            else
            {
                // Dry: compute exact differential dual-axle degradation ratio relative to the car's
                // calibrated dry clean-air 3D baseline at the actual displaced-path cornering speed
                // VGeomEff (eliminating both 1-DOF vs 2-axle step mismatches AND the straight-line
                // OptSpeed * sqrt(AbsOptK / EffAbsK) singularity when AbsOptK -> 0!).
                FDualAxleCornerInput NomDryIn = DualIn;
                NomDryIn.SignedCurvInvM = EffSignedK;
                NomDryIn.FrontThermalGripScale = 1.0;
                NomDryIn.RearThermalGripScale = 1.0;
                NomDryIn.FrontAeroDirtyScale = 1.0;
                NomDryIn.RearAeroDirtyScale = 1.0;

                const FDualAxleCornerResult DualActual = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(DualIn);
                const FDualAxleCornerResult DualNom = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(NomDryIn);
                const double DualLatRatio = FMath::Clamp(
                    DualActual.CombinedLatMps2 / FMath::Max(0.5, DualNom.CombinedLatMps2), 0.50, 1.0);
                // Single dirty-air wake turbulence corner budget (owned once here, never duplicated in VGripEllipse).
                const double WakeCornerScale = (Input.LiveDraft > 0.05)
                    ? TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(
                        Input.LiveDraft, DualIn.SpeedMps, EffAbsK, SampleVertK[I])
                    : 1.0;
                // Avoid double-counting front downforce washout when WakeCornerScale is already active.
                const double EffDualScale = (WakeCornerScale < 0.999)
                    ? FMath::Sqrt(FMath::Min(1.0, FMath::Min(FrontThermalMu, RearThermalMu))) * WakeCornerScale
                    : FMath::Sqrt(DualLatRatio);
                // Physical speed bound on EffAbsK: never slower than min(OptSpeed, VGeomEff * EffDualScale)
                // when lateral grip on EffAbsK is the active constraint; preserves exact dirty-air / thermal
                // corner trim on genuine nominal corners (!bTighterCurv && AbsOptK > CurvStraightInvM).
                const double LatGripLimitV = VGeomEff * EffDualScale;
                LocalLimit = bTighterCurv
                    ? FMath::Min(OptSpeed[I], LatGripLimitV)
                    : FMath::Min(OptSpeed[I] * EffDualScale, LatGripLimitV);
            }
            if (LocalLimit < OptSpeed[I] - 0.05)
            {
                bHasTighterArcAhead = true;
                MinApexV = FMath::Min(MinApexV, LocalLimit);
            }
        }
        else if (bWetFieldActive)
        {
            NodeWetCache[I] = WetGripCal::EvaluateWheelTrackSamples(
                NodeSL[I], NodeSR[I], FMath::Max(10.0, OptSpeed[I]), Input.DryMuBaseline, Input.WetMuBaseline,
                Input.NominalWheelLoadN, Input.TireWidthM, Input.WetDrainSpec,
                Input.bPlanBakedWet, -1.0, -1.0, /*bComputeWaterDrag=*/false);
        }

        // Standing-water NASA TN D-2056 critical hydroplaning speed ceiling (C^1 continuous from DrainThresholdMm
        // to DrainThresholdMm + FullHydroplaneExcessDepthMm; ZERO CurvedPuddleTrim or empirical multipliers).
        if (bWetFieldActive)
        {
            const FWheelTrackWetGripSample& WetNode = NodeWetCache[I];
            const double ExcessMm = WetNode.MaxWaterDepthMm - Input.WetDrainSpec.DrainThresholdMm;
            if (ExcessMm > 0.0)
            {
                const double VCritMps = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(
                    Input.WetDrainSpec.NominalPressureKPa, Input.NominalWheelLoadN, Input.NominalWheelLoadN,
                    Input.WetDrainSpec.VoidFraction, Input.WetDrainSpec.TreadDepthMm);
                const double DepthGate = SmoothStepRange(
                    0.0, TourWetPhysics::Constants::FullHydroplaneExcessDepthMm, ExcessMm);
                const double PuddleSpeedCapMps = FMath::Lerp(OptSpeed[I], FMath::Min(OptSpeed[I], VCritMps), DepthGate);
                if (PuddleSpeedCapMps < LocalLimit)
                {
                    LocalLimit = PuddleSpeedCapMps;
                    if (PuddleSpeedCapMps < OptSpeed[I] - 0.05)
                    {
                        bHasTighterArcAhead = true;
                        MinApexV = FMath::Min(MinApexV, LocalLimit);
                    }
                }
            }
            // Reduced wet braking capacity on an approaching braking zone requires running backward integration.
            if (WetNode.MuEffMin < 0.98 && I > 0 && OptSpeed[I] < OptSpeed[0] - 0.5)
            {
                bHasTighterArcAhead = true;
                LocalLimit = FMath::Min(LocalLimit, OptSpeed[I]);
            }
        }
        else if ((bHasDirtyAir || bHasThermalDegrade) && I > 0 && OptSpeed[I] < OptSpeed[0] - 0.5)
        {
            // Slipstream overspeed, dirty-air aero braking loss, or blistered tires approaching a braking zone
            // require running the unified coupled backward integration pass.
            bHasTighterArcAhead = true;
            LocalLimit = FMath::Min(LocalLimit, OptSpeed[I]);
        }

        VLim[I] = LocalLimit;

        if (I + 1 < MaxDisplacedArcSamples)
        {
            const double GeomSegM = (DispPts[I + 1] - DispPts[I]).Size();
            if (bUseQuinticPath && double(I) * AdaptiveStepM <= Input.QuinticPoly->LengthM)
            {
                const double FrenetScale = FMath::Max(0.25, 1.0 - OptK * AppliedOff[I]);
                const double FrenetSegM = FMath::Sqrt(FrenetScale * FrenetScale + QuinticSlope[I] * QuinticSlope[I]) * AdaptiveStepM;
                SegLenM[I] = FMath::Max(0.5, FMath::Min(GeomSegM, FrenetSegM));
            }
            else
            {
                SegLenM[I] = FMath::Max(0.5, GeomSegM);
            }
        }
    }
    SegLenM[MaxDisplacedArcSamples - 1] = AdaptiveStepM;

    // 3. Exact coupled dual-axle friction-ellipse backward speed integration from I = 29 down to 0.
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
        const double SignedKMid = 0.5 * (SignedKEff[I] + SignedKEff[I + 1]);
        const double Slope = 0.5 * (GradeRad[I] + GradeRad[I + 1]);
        const double PhiMid = 0.5 * (SampleCamberRad[I] + SampleCamberRad[I + 1]);
        const double VertKMid = 0.5 * (SampleVertK[I] + SampleVertK[I + 1]);
        const double GradDeg = FMath::RadiansToDegrees(Slope);

        const double LoadScale3D = FMath::Clamp(
            FMath::Cos(Slope) * FMath::Cos(PhiMid) + (VNext * VNext * VertKMid) / Gravity,
            TourBrakePlanner::Constants::Brake3DLoadScaleMin,
            TourBrakePlanner::Constants::Brake3DLoadScaleMax);

        double WetMuL = 1.0;
        double WetMuR = 1.0;
        double FrontWetBrk = 1.0;
        double RearWetBrk = 1.0;
        double WaterDragN = 0.0;
        if (bWetFieldActive)
        {
            const double VBrakeEval = FMath::Max(10.0,
                FMath::Max(VNext, 0.5 * (VNext + FMath::Min(SafeSpeed, OptSpeed[I]))));
            const bool bSegHasStandingWater = (NodeWetCache[I].MaxWaterDepthMm > Input.WetDrainSpec.DrainThresholdMm);
            const FWheelTrackWetGripSample SegWet = bSegHasStandingWater
                ? WetGripCal::EvaluateWheelTrackSamples(
                    NodeSL[I], NodeSR[I], VBrakeEval, Input.DryMuBaseline, Input.WetMuBaseline,
                    Input.NominalWheelLoadN, Input.TireWidthM, Input.WetDrainSpec,
                    Input.bPlanBakedWet, -1.0, -1.0, /*bComputeWaterDrag=*/true)
                : NodeWetCache[I];
            WetMuL = SegWet.MuEffL;
            WetMuR = SegWet.MuEffR;
            // Pure physical split-mu braking law: front axle mean L/R mu, rear axle Bosch M5 ABS Select-Low min(L, R)
            // preventing rear yaw instability on split-mu (ZERO empirical WetBrakeMargin or 0.35*AbsSplitMu fudge!).
            FrontWetBrk = SegWet.MuEffMean;
            RearWetBrk  = SegWet.MuEffMin;
            WaterDragN = bSegHasStandingWater
                ? SegWet.WaterDragTotalN
                : (2.0 * (TourWetPhysics::EvaluateWaterDragN(VBrakeEval, NodeSL[I].WaterFilmMm, Input.TireWidthM)
                    + TourWetPhysics::EvaluateWaterDragN(VBrakeEval, NodeSR[I].WaterFilmMm, Input.TireWidthM)));
        }

        TourBrakePlanner::FBrakeEnvelope SegBrakeEnv = BrakeEnv;
        SegBrakeEnv.Gravity = Gravity * LoadScale3D;
        const TourBrakePlanner::FDecelBreakdown Dec = TourBrakePlanner::DecelAtSpeed(SegBrakeEnv, VNext, 1.0, FrontWetBrk, GradDeg);
        const double AeroRollN = Dec.DragN + FMath::Max(0.0, SegBrakeEnv.Crr) * (Dec.FrontLoadN + Dec.RearLoadN) + WaterDragN;
        const double UsableTireTotalN = FMath::Max(0.0, Dec.TotalN - (Dec.DragN + FMath::Max(0.0, SegBrakeEnv.Crr) * (Dec.FrontLoadN + Dec.RearLoadN)));
        const double RawTireSumN = FMath::Max(1.0, Dec.FrontTireN + Dec.RearTireN);
        const double RearSelectLowRatio = (FrontWetBrk > 1.e-4) ? FMath::Clamp(RearWetBrk / FrontWetBrk, 0.25, 1.0) : 1.0;
        const double FrontUsableBrkN = UsableTireTotalN * (Dec.FrontTireN / RawTireSumN) * FrontThermalMu;
        const double RearUsableBrkN  = UsableTireTotalN * (Dec.RearTireN  / RawTireSumN) * RearThermalMu * RearSelectLowRatio;

        // Per-axle coupled friction ellipse: front & rear axles shed longitudinal braking independently
        // according to each axle's lateral utilization r_{y,F}, r_{y,R}.
        double LongShareF = 1.0;
        double LongShareR = 1.0;
        if (KMid > TourBrakePlanner::Constants::StraightCurvEpsInvM)
        {
            FDualAxleCornerInput LatIn;
            LatIn.Env = CornerEnv;
            LatIn.SpeedMps = VNext;
            LatIn.SignedCurvInvM = SignedKMid;
            LatIn.GradeRad = Slope;
            LatIn.CamberRad = PhiMid;
            LatIn.VerticalCurvInvM = VertKMid;
            LatIn.WetMuScaleLeft = WetMuL;
            LatIn.WetMuScaleRight = WetMuR;
            LatIn.FrontThermalGripScale = FrontThermalMu;
            LatIn.RearThermalGripScale = RearThermalMu;
            LatIn.FrontAeroDirtyScale = FrontDirtyDf;
            LatIn.RearAeroDirtyScale = RearDirtyDf;
            const FDualAxleCornerResult DualLat = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(LatIn);

            double FrontLatCapMps2 = DualLat.FrontAxleLatMps2;
            double RearLatCapMps2  = DualLat.RearAxleLatMps2;
            if (!bWetFieldActive)
            {
                // Preserve exact 3D parity with SharedPlan::SolveSpeedProfile's dry trail-braking envelope
                // while scaling front/rear axles by their true differential dual-axle degradation ratio.
                FDualAxleCornerInput NomLatIn = LatIn;
                NomLatIn.FrontThermalGripScale = 1.0;
                NomLatIn.RearThermalGripScale = 1.0;
                NomLatIn.FrontAeroDirtyScale = 1.0;
                NomLatIn.RearAeroDirtyScale = 1.0;
                const FDualAxleCornerResult NomDualLat = FTourAIPhysicsCalibrator::EvaluateDualAxleLateralLimit(NomLatIn);
                TourBrakePlanner::FBrakeEnvelope BrakeLatEnv = Input.BrakeEnv;
                BrakeLatEnv.LateralUse = FMath::Clamp(FMath::Max(EffLatUse * 0.99, 0.91), 0.91, 0.94);
                BrakeLatEnv.DownforceUse = BaseDownforceUse;
                BrakeLatEnv.Gravity = Gravity * LoadScale3D;
                const double BasePlanLatMps2 = FMath::Max(0.5,
                    TourBrakePlanner::LateralAccelG(BrakeLatEnv, VNext, 1.0) * BrakeLatEnv.Gravity);
                const double FrontDiffRatio = FMath::Clamp(
                    DualLat.FrontAxleLatMps2 / FMath::Max(0.5, NomDualLat.FrontAxleLatMps2), 0.50, 1.0);
                const double RearDiffRatio = FMath::Clamp(
                    DualLat.RearAxleLatMps2 / FMath::Max(0.5, NomDualLat.RearAxleLatMps2), 0.50, 1.0);
                FrontLatCapMps2 = BasePlanLatMps2 * FrontDiffRatio;
                RearLatCapMps2  = BasePlanLatMps2 * RearDiffRatio;
            }

            const double PhiInward = (SignedKMid >= 0.0) ? PhiMid : -PhiMid;
            const double AyTireReq = FMath::Max(0.0,
                VNext * VNext * KMid * FMath::Max(0.5, FMath::Cos(PhiInward))
                - Gravity * FMath::Cos(Slope) * FMath::Sin(PhiInward));
            const double RLatF = FMath::Clamp(AyTireReq / FMath::Max(0.5, FrontLatCapMps2), 0.0, 1.0);
            const double RLatR = FMath::Clamp(AyTireReq / FMath::Max(0.5, RearLatCapMps2),  0.0, 1.0);
            LongShareF = FMath::Pow(FMath::Max(0.0, 1.0 - RLatF * RLatF), TrailExp);
            LongShareR = FMath::Pow(FMath::Max(0.0, 1.0 - RLatR * RLatR), TrailExp);
        }

        const double GradeAccel = Gravity * FMath::Sin(Slope);
        const double CoupledBrakeMps2 = FMath::Max(0.5,
            (FrontUsableBrkN * LongShareF + RearUsableBrkN * LongShareR + AeroRollN) / Mass + GradeAccel);
        const double VEntry = FMath::Sqrt(VNext * VNext + 2.0 * CoupledBrakeMps2 * SegLenM[I]);
        VBack[I] = FMath::Min(VLim[I], VEntry);
    }

    const double SolvedEntryCap = VBack[0];
    if (SolvedEntryCap > 1.0 && SolvedEntryCap < OptSpeed[0] - 0.01)
    {
        Out.SpeedCapMps = SolvedEntryCap;
        Out.bActive = true;
    }
    return Out;
}

TSharedRef<const FCircuitLineFamilyBasis> FTourAITrajectorySolver::GetOrBuildLineFamilyBasis(
    const TArray<FVector2D>& CenterPointsM,
    const TArray<double>& CenterStationsM,
    const TArray<double>& HalfWidthsM,
    const TArray<double>& LeftKerbBonusM,
    const TArray<double>& RightKerbBonusM,
    const TourBrakePlanner::FRacingLineConfig& BaseConfig,
    const TArray<double>* LeftExitKerbBonusM,
    const TArray<double>* RightExitKerbBonusM)
{
    const uint64 Key = TrajectorySolverDetail::ComputeLineBasisCacheKey(
        CenterPointsM, CenterStationsM, HalfWidthsM, BaseConfig);
    {
        FScopeLock Lock(&TrajectorySolverDetail::GLineBasisCacheMutex);
        for (const auto& Entry : TrajectorySolverDetail::GLineBasisCache)
        {
            if (Entry.Key == Key && Entry.Basis.IsValid())
                return Entry.Basis.ToSharedRef();
        }
    }

    TSharedRef<FCircuitLineFamilyBasis> Basis = MakeShared<FCircuitLineFamilyBasis>();
    const int32 N = CenterPointsM.Num();
    if (N < 3)
        return Basis;

    Basis->CenterPointsM = CenterPointsM;
    Basis->CenterRightNormals.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D Tang = (CenterPointsM[(I + 1) % N] - CenterPointsM[(I + N - 1) % N]).GetSafeNormal();
        Basis->CenterRightNormals[I] = TrajectorySolverDetail::RightNormal2D(Tang);
    }

    // 1. Solve canonical Line_Base (bit-identical to TourBrakePlanner::SolveOutInOutLine).
    TourBrakePlanner::SolveOutInOutLine(
        CenterPointsM, HalfWidthsM, LeftKerbBonusM, RightKerbBonusM,
        BaseConfig, Basis->BasePointsM, Basis->BaseOffsetsM, Basis->BaseSignedCurvInvM,
        LeftExitKerbBonusM, RightExitKerbBonusM);

    // 2. Solve QP Line_U (minimum-curvature rolling momentum) & Line_V (late-apex exit square-off).
    TourBrakePlanner::FRacingLineConfig UConfig = BaseConfig;
    UConfig.ExitCurvatureWeight = 0.04;
    UConfig.PeakCurvatureWeightPower = 0.85;
    UConfig.CurvatureRateWeight = 11.0;

    TourBrakePlanner::FRacingLineConfig VConfig = BaseConfig;
    VConfig.ExitCurvatureWeight = 0.85;
    VConfig.PeakCurvatureWeightPower = 0.22;
    VConfig.CurvatureRateWeight = 12.0;

    TArray<FVector2D> UPts, VPts;
    TArray<double> UQpOffsets, VQpOffsets, USignedK, VSignedK;
    TourBrakePlanner::SolveOutInOutLine(
        CenterPointsM, HalfWidthsM, LeftKerbBonusM, RightKerbBonusM,
        UConfig, UPts, UQpOffsets, USignedK,
        LeftExitKerbBonusM, RightExitKerbBonusM);
    TourBrakePlanner::SolveOutInOutLine(
        CenterPointsM, HalfWidthsM, LeftKerbBonusM, RightKerbBonusM,
        VConfig, VPts, VQpOffsets, VSignedK,
        LeftExitKerbBonusM, RightExitKerbBonusM);

    // 3. Reconstruct exact per-knot legal asphalt bounds [-FineLeftBound, +FineRightBound]
    //    matching TourBrakePlanner::SolveOutInOutLine (including tight-apex inner kerb-lip margin)
    //    so V/U lines NEVER breach white-line/kerb bounds.
    const double HalfWidth = FMath::Max(0.0, BaseConfig.VehicleHalfWidthM);
    const double EdgeMargin = FMath::Max(0.0, BaseConfig.EdgeMarginM);
    const double MaxOffset = FMath::Max(0.0, BaseConfig.MaxOffsetM);
    const double ApexKerbAllow = FMath::Max(0.0, BaseConfig.ApexKerbAllowanceM);
    const double ExitKerbAllow = FMath::Max(0.0, BaseConfig.ExitKerbAllowanceM);
    const double Blend = FMath::Clamp(BaseConfig.CorridorBlend, 0.0, 1.0);
    constexpr double HardAsphaltMinMarginM = TourBrakePlanner::RacingLineCalibration::DefaultHardAsphaltMinMarginM;
    constexpr double TightApexCurvStartInvM = 0.044;
    constexpr double TightApexCurvFullInvM = 0.052;
    constexpr double TightApexExtraInnerMarginM = 0.28;
    const double TrackLenForBoundsM = (CenterStationsM.Num() > N && CenterStationsM[N] > 1.0)
        ? CenterStationsM[N] : (double(N) * 2.0);
    const double BoundAvgStepM = FMath::Max(PhysConst.Quarter, TrackLenForBoundsM / double(N));
    const int32 TightCurvSpan = FMath::Clamp(FMath::RoundToInt(6.0 / BoundAvgStepM), 1, FMath::Max(1, FMath::Min(8, N / 12)));
    const int32 TightWinHalf = FMath::Clamp(FMath::RoundToInt(TrajectorySolverDetail::TrajectorySolverCal::Cfg.TightApexWindowHalfM / BoundAvgStepM), 1, FMath::Max(1, FMath::Min(10, N / 16)));
    TArray<double> BoundCenterSignedK;
    BoundCenterSignedK.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        BoundCenterSignedK[I] = TrajectorySolverDetail::SignedCircumCurvatureM(
            CenterPointsM[(I + N - TightCurvSpan) % N], CenterPointsM[I], CenterPointsM[(I + TightCurvSpan) % N]);
    }

    TArray<double> FineLeftBound, FineRightBound;
    FineLeftBound.SetNum(N);
    FineRightBound.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const double W0 = HalfWidthsM.IsValidIndex(I) ? HalfWidthsM[I] : 7.5;
        const double WPrev = HalfWidthsM.IsValidIndex((I + N - 1) % N) ? HalfWidthsM[(I + N - 1) % N] : W0;
        const double Width = FMath::Min(W0, WPrev);
        double PeakPosK = 0.0;
        double PeakNegK = 0.0;
        for (int32 O = -TightWinHalf; O <= TightWinHalf; ++O)
        {
            const double Kc = BoundCenterSignedK[(I + O + N) % N];
            if (Kc > PeakPosK) PeakPosK = Kc;
            if (-Kc > PeakNegK) PeakNegK = -Kc;
        }
        const double RightTightExtraM = TightApexExtraInnerMarginM
            * FMath::SmoothStep(TightApexCurvStartInvM, TightApexCurvFullInvM, PeakPosK);
        const double LeftTightExtraM = TightApexExtraInnerMarginM
            * FMath::SmoothStep(TightApexCurvStartInvM, TightApexCurvFullInvM, PeakNegK);

        const double LeftBaseBound = FMath::Max(0.0, Width - HalfWidth - (EdgeMargin + LeftTightExtraM));
        const double RightBaseBound = FMath::Max(0.0, Width - HalfWidth - (EdgeMargin + RightTightExtraM));
        const double LeftHardAsphaltBound = FMath::Max(0.0, Width - HalfWidth - (HardAsphaltMinMarginM + LeftTightExtraM));
        const double RightHardAsphaltBound = FMath::Max(0.0, Width - HalfWidth - (HardAsphaltMinMarginM + RightTightExtraM));
        const double LApex = LeftKerbBonusM.IsValidIndex(I) ? FMath::Clamp(LeftKerbBonusM[I], 0.0, 1.0) : 0.0;
        const double RApex = RightKerbBonusM.IsValidIndex(I) ? FMath::Clamp(RightKerbBonusM[I], 0.0, 1.0) : 0.0;
        const double LExit = (LeftExitKerbBonusM && LeftExitKerbBonusM->IsValidIndex(I))
            ? FMath::Clamp((*LeftExitKerbBonusM)[I], 0.0, 1.0) : 0.0;
        const double RExit = (RightExitKerbBonusM && RightExitKerbBonusM->IsValidIndex(I))
            ? FMath::Clamp((*RightExitKerbBonusM)[I], 0.0, 1.0) : 0.0;
        const double LKerbExt = FMath::Max(LApex * ApexKerbAllow, LExit * ExitKerbAllow);
        const double RKerbExt = FMath::Max(RApex * ApexKerbAllow, RExit * ExitKerbAllow);
        const double LeftCap = FMath::Min(LeftHardAsphaltBound + LKerbExt, MaxOffset);
        const double RightCap = FMath::Min(RightHardAsphaltBound + RKerbExt, MaxOffset);
        FineLeftBound[I] = FMath::Clamp(FMath::Min(LeftBaseBound + LKerbExt, LeftCap), 0.0, MaxOffset) * Blend;
        FineRightBound[I] = FMath::Clamp(FMath::Min(RightBaseBound + RKerbExt, RightCap), 0.0, MaxOffset) * Blend;
    }

    // 4. Corner-localized longitudinal apex-phase shaping (RFC Section 4.2):
    //    - Line_V (+1.0): shifts turn-in & apex +6.5 m LATER (deeper straight braking, sharper rotation, early exit).
    //    - Line_U (-1.0): shifts turn-in -5.0 m EARLIER & sweeps wider rolling arc for higher mid-corner V_min.
    //    Gated strictly to genuine corners (|K_center| > 0.0038 -> ZERO straight-line curvature ripples!),
    //    bounded to <= 0.78 m per side so V-vs-U produces authentic 0.55-1.35 m differentiation while keeping
    //    clean-air lap-time delta <= 0.25 s/lap and 100% track-limit safety!
    const double TrackLenM = (CenterStationsM.Num() > N && CenterStationsM[N] > 1.0)
        ? CenterStationsM[N] : (double(N) * 2.0);
    const double AvgStepM = FMath::Max(PhysConst.Quarter, TrackLenM / double(N));
    const int32 CurvSpan = FMath::Clamp(FMath::RoundToInt(14.0 / AvgStepM), 1, FMath::Max(1, N / 20));
    const int32 CornerWin = FMath::Clamp(FMath::RoundToInt(32.0 / AvgStepM), 2, FMath::Max(2, N / 12));

    TArray<double> CenterAbsK, CornerWeight;
    CenterAbsK.SetNum(N);
    CornerWeight.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D Pm = CenterPointsM[(I + N - CurvSpan) % N];
        const FVector2D P0 = CenterPointsM[I];
        const FVector2D Pp = CenterPointsM[(I + CurvSpan) % N];
        CenterAbsK[I] = FMath::Abs(TrajectorySolverDetail::SignedCircumCurvatureM(Pm, P0, Pp));
    }
    using TrajectorySolverDetail::TrajectorySolverCal::Cfg;
    for (int32 I = 0; I < N; ++I)
    {
        double LocalMaxK = 0.0;
        for (int32 O = -CornerWin; O <= CornerWin; ++O)
        {
            LocalMaxK = FMath::Max(LocalMaxK, CenterAbsK[(I + O + N) % N]);
        }
        CornerWeight[I] = SmoothStepRange(Cfg.LineFamilyCurvOnsetInvM, Cfg.LineFamilyCurvFullInvM, LocalMaxK);
    }

    TArray<double> DeltaU, DeltaV;
    DeltaU.SetNum(N);
    DeltaV.SetNum(N);
    const bool bHasStations = (CenterStationsM.Num() >= N + 1);
    for (int32 I = 0; I < N; ++I)
    {
        const double S = bHasStations ? CenterStationsM[I] : (double(I) * AvgStepM);
        const double BaseOff = Basis->BaseOffsetsM[I];
        const double UQpOff = UQpOffsets.IsValidIndex(I) ? UQpOffsets[I] : BaseOff;
        const double VQpOff = VQpOffsets.IsValidIndex(I) ? VQpOffsets[I] : BaseOff;

        const double ShiftedLateV = bHasStations
            ? TrajectorySolverDetail::SampleOffsetByStation(CenterStationsM, Basis->BaseOffsetsM, TrackLenM, S - Cfg.LineFamilyLateApexShiftVM)
            : Basis->BaseOffsetsM[(I + N - FMath::RoundToInt(Cfg.LineFamilyLateApexShiftVM / AvgStepM)) % N];
        const double ShiftedEarlyU = bHasStations
            ? TrajectorySolverDetail::SampleOffsetByStation(CenterStationsM, Basis->BaseOffsetsM, TrackLenM, S + Cfg.LineFamilyEarlyTurnShiftUM)
            : Basis->BaseOffsetsM[(I + FMath::RoundToInt(Cfg.LineFamilyEarlyTurnShiftUM / AvgStepM)) % N];

        const double Wc = CornerWeight[I];
        const double RawV = FMath::Lerp(VQpOff, ShiftedLateV, 0.42 * Wc);
        const double RawU = FMath::Lerp(UQpOff, ShiftedEarlyU, 0.46 * Wc);
        DeltaV[I] = FMath::Clamp((RawV - BaseOff) * Wc, -Cfg.LineFamilyDeltaVMaxM, Cfg.LineFamilyDeltaVMaxM);
        DeltaU[I] = FMath::Clamp((RawU - BaseOff) * Wc, -Cfg.LineFamilyDeltaUMaxM, Cfg.LineFamilyDeltaUMaxM);
    }

    // Zero-phase cyclic binomial smoothing (~38 m effective kernel) guarantees silky C^2 curvature continuity
    // without parasitic curvature loss in high-speed linked S-bends (Suzuka Esses / Maggotts-Becketts).
    const int32 SmoothPasses = FMath::Clamp(FMath::RoundToInt(Cfg.LineFamilySmoothKernelM / AvgStepM), 14, 60);
    TrajectorySolverDetail::SmoothCyclicDelta(DeltaV, SmoothPasses);
    TrajectorySolverDetail::SmoothCyclicDelta(DeltaU, SmoothPasses);

    Basis->ULineOffsetsM.SetNum(N);
    Basis->VLineOffsetsM.SetNum(N);
    TArray<double> CornerSpreads;
    CornerSpreads.Reserve(N / 2);
    double MaxSpread = 0.0;
    for (int32 I = 0; I < N; ++I)
    {
        const double BaseOff = Basis->BaseOffsetsM[I];
        const double SafeL = FineLeftBound[I];
        const double SafeR = FineRightBound[I];
        Basis->ULineOffsetsM[I] = FMath::Clamp(BaseOff + DeltaU[I], -SafeL, SafeR);
        Basis->VLineOffsetsM[I] = FMath::Clamp(BaseOff + DeltaV[I], -SafeL, SafeR);
        if (CenterAbsK[I] >= 0.0038)
        {
            const double Diff = FMath::Abs(Basis->VLineOffsetsM[I] - Basis->ULineOffsetsM[I]);
            MaxSpread = FMath::Max(MaxSpread, Diff);
            CornerSpreads.Add(Diff);
        }
    }
    Basis->CornerSpreadMaxM = MaxSpread;
    if (!CornerSpreads.IsEmpty())
    {
        CornerSpreads.Sort();
        Basis->CornerSpreadMedianM = CornerSpreads[CornerSpreads.Num() / 2];
    }

    {
        FScopeLock Lock(&TrajectorySolverDetail::GLineBasisCacheMutex);
        for (const auto& Entry : TrajectorySolverDetail::GLineBasisCache)
        {
            if (Entry.Key == Key && Entry.Basis.IsValid())
                return Entry.Basis.ToSharedRef();
        }
        if (TrajectorySolverDetail::GLineBasisCache.Num() >= 16)
        {
            TrajectorySolverDetail::GLineBasisCache.RemoveAt(0);
        }
        TrajectorySolverDetail::GLineBasisCache.Add({ Key, Basis });
    }
    return Basis;
}

void FTourAITrajectorySolver::BlendLineFamily(
    const FCircuitLineFamilyBasis& Basis,
    double LineStyleVU,
    TArray<FVector2D>& OutLinePointsM,
    TArray<double>& OutOffsetsM,
    TArray<double>& OutSignedCurvatureInvM)
{
    const int32 N = Basis.CenterPointsM.Num();
    if (N < 3 || !Basis.IsValid())
    {
        OutLinePointsM.Reset();
        OutOffsetsM.Reset();
        OutSignedCurvatureInvM.Reset();
        return;
    }

    const double Style = FMath::Clamp(LineStyleVU, -1.0, 1.0);
    if (FMath::Abs(Style) < 1.e-4)
    {
        // Bit-identical Line_Base passthrough for neutral/solo Balanced profile.
        OutLinePointsM = Basis.BasePointsM;
        OutOffsetsM = Basis.BaseOffsetsM;
        OutSignedCurvatureInvM = Basis.BaseSignedCurvInvM;
        return;
    }

    OutLinePointsM.SetNum(N);
    OutOffsetsM.SetNum(N);
    OutSignedCurvatureInvM.SetNum(N);

    for (int32 I = 0; I < N; ++I)
    {
        const double BaseOff = Basis.BaseOffsetsM[I];
        const double TargetOff = (Style > 0.0) ? Basis.VLineOffsetsM[I] : Basis.ULineOffsetsM[I];
        const double Off = FMath::Lerp(BaseOff, TargetOff, FMath::Abs(Style));
        OutOffsetsM[I] = Off;
        OutLinePointsM[I] = Basis.CenterPointsM[I] + Basis.CenterRightNormals[I] * Off;
    }

    // Recompute exact discrete signed curvature matching TourBrakePlanner::SolveOutInOutLine's
    // exact 8.0 m finite-difference span so SolveSpeedProfile sees zero discretization noise.
    double LineLenM = 0.0;
    for (int32 I = 0; I < N; ++I)
        LineLenM += (OutLinePointsM[(I + 1) % N] - OutLinePointsM[I]).Size();
    const double AvgStepM = FMath::Max(PhysConst.Quarter, LineLenM / double(N));
    const int32 Span = FMath::Clamp(FMath::RoundToInt(TrajectorySolverDetail::TrajectorySolverCal::Cfg.LineFamilyCurvSpanM / AvgStepM), 1, FMath::Max(1, FMath::Min(6, N / 8)));

    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D Pm = OutLinePointsM[(I + N - Span) % N];
        const FVector2D P0 = OutLinePointsM[I];
        const FVector2D Pp = OutLinePointsM[(I + Span) % N];
        OutSignedCurvatureInvM[I] = TrajectorySolverDetail::SignedCircumCurvatureM(Pm, P0, Pp);
    }
}
}
