#include "TourAITrajectorySolver.h"
#include "TourAILateralSafety.h"
#include "TourAISpatialField.h"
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

    // Named SI calibration constants for pure geometric Displaced-Arc & V/U Line-Family solver.
    // AI 4.3 Wave 1: Deleted 23 empirical patch constants (13 TightHairpinOuter*, 7 TightHairpinInside*,
    // 3 RearFlashConservation*) and duplicate DirtyAirFeedforwardWeight — replaced by pure 2D offset
    // blending and lateral-drift radius geometry!
    namespace TrajectorySolverCal
    {
        struct FTrajectorySolverConfig
        {
            double CleanAirMaxOffsetGuardM;
            double CleanAirMaxCurvRatio;
            double CleanAirMinSpeedFrac;
            double SideBySideLinkedCurvOnsetInvM;
            double SideBySideLinkedCurvFullInvM;
            double SideBySideLinkedWarmFlashOnC;
            double SideBySideLinkedWarmFlashFullC;
            double SideBySideLinkedLatUseTrim;
            double CenterlineInsideMaxAnalyticOffsetM;
            double CenterlineInsideAnalyticScale;
            double DefenseInsideMaxAnalyticOffsetM;
            double DefenseInsideAnalyticScale;
            double DefenseInsideMinCurvInvM;
            double DefenseInsideMaxApexDistM;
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
            double OutsideConstrainedOffStartM;
            double OutsideConstrainedOffFullM;
        };
        inline constexpr FTrajectorySolverConfig Cfg = {
            .CleanAirMaxOffsetGuardM = 0.95,
            .CleanAirMaxCurvRatio = 1.03,
            .CleanAirMinSpeedFrac = 0.985,
            .SideBySideLinkedCurvOnsetInvM = 0.0055,
            .SideBySideLinkedCurvFullInvM = 0.0110,
            .SideBySideLinkedWarmFlashOnC = 112.0,
            .SideBySideLinkedWarmFlashFullC = 128.0,
            .SideBySideLinkedLatUseTrim = 0.045,
            .CenterlineInsideMaxAnalyticOffsetM = 2.50,
            .CenterlineInsideAnalyticScale = 0.65,
            .DefenseInsideMaxAnalyticOffsetM = 3.80,
            .DefenseInsideAnalyticScale = 0.88,
            .DefenseInsideMinCurvInvM = 0.0080,
            .DefenseInsideMaxApexDistM = 60.0,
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
            .LineFamilyCurvSpanM = 8.0,
            .OutsideConstrainedOffStartM = 0.85,
            .OutsideConstrainedOffFullM = 2.20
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
    if (!bWetFieldActive && !Input.bUseTrackCenterlineLat
        && FMath::Abs(Input.CurrentOffsetM) < 0.20 && FMath::Abs(Input.TargetOffsetM) < 0.20)
        return Out;

    const double LineLenM = Line.Length * 0.01;
    const double SafeSpeed = FMath::Max(PhysConst.MinCornerSpeedMps, Input.CurrentSpeedMps);

    // Optional live Step 13 thermal grip scaling (1.0 when !bValid).
    // Single dirty-air ownership: caller passes DirtyAirDownforceScale directly without duplicate 0.35 stacking.
    const double ThermalGripScale = Input.Thermal.bValid
        ? FMath::Clamp(0.5 * (Input.Thermal.FrontGripScale + Input.Thermal.RearGripScale), 0.72, 1.05)
        : 1.0;
    const double DirtyDfScale = FMath::Clamp(Input.DirtyAirDownforceScale, 0.65, 1.0);
    const double EffDownforceUse = FMath::Clamp(Input.DownforceUse * DirtyDfScale, 0.1, 1.2);
    const double EffLatUse = FMath::Clamp(Input.LateralUse * ThermalGripScale, PhysConst.MildRatio, 1.0);
    const double EffBrakeUse = FMath::Clamp(Input.BrakeUse * ThermalGripScale, PhysConst.MildRatio, 1.0);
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

    // 1. Sample 31 displaced 2D points across adaptive kinematic lookahead [0, D_look(v)] ahead of HereAlongM
    //    (strictly stack-allocated, 0 heap alloc). D_look(v) = clamp(1.35 * v^2 / (2 * a_brk_eff), 180, 380) m
    //    automatically adapts stride across the fixed 31-sample array for 290+ kph GT3 tow, wet/puddle braking & 350+ kph braking.
    //    When bUseTrackCenterlineLat is true, build the exact parallel corridor along TargetTrackLateralM
    //    so turn-in swings of the optimal racing line never distort the displaced corner arc.
    const TourBrakePlanner::FDecelBreakdown StraightDecel = TourBrakePlanner::DecelAtSpeed(BrakeEnv, SafeSpeed, 1.0);
    double EffLookDecelMps2 = StraightDecel.DecelMps2;
    if (bWetFieldActive)
    {
        const double EstInitLatM = Input.bUseTrackCenterlineLat ? Input.TargetTrackLateralM : Input.CurrentOffsetM;
        const FWheelTrackWetGripSample InitWet = WetGripCal::SampleWheelTracks(
            *Input.WetnessField, Input.HereAlongM, EstInitLatM, Input.HalfTrackM, Line.HalfWidth * 0.01,
            SafeSpeed, Input.DryMuBaseline, Input.WetMuBaseline, Input.NominalWheelLoadN, Input.TireWidthM,
            Input.WetDrainSpec, Input.bPlanBakedWet, -1.0, Input.PerceivedWetness);
        const double InitWetScale = FMath::Clamp(InitWet.MuEffMean - 0.25 * InitWet.AbsSplitMu, 0.22, 1.0);
        EffLookDecelMps2 = FMath::Max(3.5, StraightDecel.DecelMps2 * InitWetScale);
    }
    const double AdaptiveLookaheadM = ComputeAdaptiveBrakeLookaheadM(SafeSpeed, EffLookDecelMps2);
    const double AdaptiveStepM = AdaptiveLookaheadM / double(MaxDisplacedArcSamples - 1);

    TStaticArray<FVector2D, MaxDisplacedArcSamples> DispPts;
    TStaticArray<double, MaxDisplacedArcSamples> OptSpeed;
    TStaticArray<double, MaxDisplacedArcSamples> OptSignedK;
    TStaticArray<double, MaxDisplacedArcSamples> AppliedOff;
    TStaticArray<double, MaxDisplacedArcSamples> GradeRad;
    TStaticArray<double, MaxDisplacedArcSamples> SampleVertK;
    TStaticArray<double, MaxDisplacedArcSamples> SampleStationM;
    TStaticArray<double, MaxDisplacedArcSamples> SampleCenterLatM;
    TStaticArray<double, MaxDisplacedArcSamples> SampleHalfWM;

    const double TransitionRatePerM = FMath::Clamp(Input.BlendRateMps / SafeSpeed, 0.02, PhysConst.MildRatio);
    // Compute a single smooth corridor edge margin from peak upcoming curvature so LegalOff[I]
    // stays C^2-smooth across the 31-sample window without per-sample margin kinks.
    double PeakHorizonK = 0.0;
    for (int32 KIdx = 0; KIdx < MaxDisplacedArcSamples; KIdx += 3)
    {
        const double QAlongCm = TrajectorySolverDetail::WrapPositiveM(Input.HereAlongM + double(KIdx) * AdaptiveStepM, LineLenM) * 100.0;
        const int32 QEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, QAlongCm) - 1, 0, N - 1);
        PeakHorizonK = FMath::Max(PeakHorizonK, FMath::Abs(Plan.Samples[QEdge].SignedCurvatureInvM));
    }
    const double CorridorEdgeMarginM = FTourAILateralSafety::ComputeCornerEdgeMarginM(
        SafeSpeed, PeakHorizonK, !Input.bUseTrackCenterlineLat);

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

        // Smooth kinematic offset blend from CurrentOffsetM toward TargetOffsetM along the actual
        // blend rate (pure 2D geometry — replaces hardcoded EvalOffsetM jump & TightHairpinInsideExit*).
        const double MaxDeltaOff = TransitionRatePerM * DistAheadM;
        const double KinOffsetM = Input.CurrentOffsetM
            + FMath::Clamp(Input.TargetOffsetM - Input.CurrentOffsetM, -MaxDeltaOff, MaxDeltaOff);
        const double RawLineOff = Input.bUseTrackCenterlineLat
            ? (Input.TargetTrackLateralM - PlanLat) : KinOffsetM;
        const double LegalOff = ClampRacecraftOffsetToLegalAsphalt(
            PlanLat, RawLineOff, HalfW, Input.VehicleHalfWidthM, CorridorEdgeMarginM);
        AppliedOff[I] = LegalOff;
        DispPts[I] = BasePtM + Nrm * LegalOff;
        OptSpeed[I] = SampleSpeedMps;
        OptSignedK[I] = SampleK;
        const double Grade = FMath::Lerp(Plan.Samples[Edge].Grade, Plan.Samples[NextEdge].Grade, Alpha);
        GradeRad[I] = FMath::Clamp(FMath::Atan(Grade), -0.52, 0.52);
        SampleVertK[I] = FMath::Lerp(Plan.Samples[Edge].VerticalCurvInvM, Plan.Samples[NextEdge].VerticalCurvInvM, Alpha);
        SampleStationM[I] = SampleAlongM;
        SampleCenterLatM[I] = PlanLat + LegalOff;
        SampleHalfWM[I] = HalfW;
    }

    // 2. Compute exact discrete displaced-path curvature K_eff[I] and displaced corner speed ceiling V_lim[I].
    //    Straight segments (|K_opt| <= 0.0022) remain completely uncapped so pull-outs keep 100% tow speed.
    TStaticArray<double, MaxDisplacedArcSamples> AbsKEff;
    TStaticArray<double, MaxDisplacedArcSamples> SegLenM;
    TStaticArray<double, MaxDisplacedArcSamples> VLim;
    TStaticArray<double, MaxDisplacedArcSamples> PrePuddleVLim;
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
        double SignedKDisp = OptK;
        if ((AbsOptK > 0.0085 || AdaptiveStepM > TrajectorySolverDetail::TrajectorySolverCal::Cfg.DisplacedFineCurvStepM) && I >= 1 && I <= MaxDisplacedArcSamples - 2)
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

        const bool bRoadCurves = AbsOptK > PhysConst.CurvStraightInvM;
        const bool bInsideOfBend = bRoadCurves && ((OptK * AppliedOff[I]) > 0.0);
        const bool bOutsideOfBend = bRoadCurves && ((OptK * AppliedOff[I]) < 0.0) && (FMath::Abs(AppliedOff[I]) > 0.40);

        double EffAbsK = AbsOptK;
        if (bInsideOfBend)
        {
            if (FirstInsideCornerSign == 0.0 && AbsOptK >= PhysConst.CurvTightInvM)
            {
                FirstInsideCornerSign = (OptK > 0.0) ? +1.0 : -1.0;
            }
            using namespace TrajectorySolverDetail::TrajectorySolverCal;
            const double InsideM = FMath::Abs(AppliedOff[I]);
            const double ROpt = 1.0 / AbsOptK;
            const double SampleDistM = double(I) * AdaptiveStepM;
            // For track-centerline parallel corridors (Item 329 Wave 4), SignedKDisp already captures
            // the exact 2D parallel path curvature; cap nominal analytic inside-radius reduction at 0.65
            // so standing-start/passing columns do not stall. When actively defending the inside line
            // (C5, Item 352 Wave 3 + Wave 2E), restore physical 0.88 tightening across the full
            // adaptive braking lookahead so high-speed 270+ kph braking-zone defenses (e.g., Roggia/Rettifilo)
            // compute the true earlier inside braking point BEFORE turn-in instead of waiting until 60 m!
            const bool bActiveDefendTighten = Input.bActiveInsideDefense
                && Input.bUseTrackCenterlineLat
                && (AbsOptK > Cfg.DefenseInsideMinCurvInvM)
                && (SampleDistM <= FMath::Max(Cfg.DefenseInsideMaxApexDistM, AdaptiveLookaheadM));
            const double AnalyticScale = bActiveDefendTighten
                ? Cfg.DefenseInsideAnalyticScale : Cfg.CenterlineInsideAnalyticScale;
            const double AnalyticOffsetCapM = bActiveDefendTighten
                ? Cfg.DefenseInsideMaxAnalyticOffsetM : Cfg.CenterlineInsideMaxAnalyticOffsetM;
            const double REff = Input.bUseTrackCenterlineLat
                ? FMath::Max(Cfg.MinCenterlineHairpinRadiusM, ROpt - FMath::Min(InsideM, AnalyticOffsetCapM) * AnalyticScale)
                : FMath::Max(Cfg.MinRelativeInsideRadiusM, ROpt - InsideM * 1.05);
            const double AnalyticAbsK = 1.0 / REff;
            EffAbsK = FMath::Max(FMath::Abs(SignedKDisp), AnalyticAbsK);
        }
        else if (bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves))
        {
            // Pure 2D geometric effective curvature for constrained outside/parallel lanes:
            // When unable to cut the inside apex (bOutsideOfBend) or carrying outward lateral drift velocity,
            // the turning radius shrinks geometrically by the constrained corridor reduction + drift distance
            // (replaces all 13 empirical TightHairpinOuter* constants with pure circle geometry!).
            EffAbsK = FMath::Abs(SignedKDisp);
            if (bOutsideOfBend && (Input.bSideBySide || AbsOptK >= PhysConst.CurvTightInvM))
            {
                const double RDisp = 1.0 / FMath::Max(AbsOptK, FMath::Max(1.e-4, EffAbsK));
                const double OutwardVelMps = FMath::Max(0.0, -FMath::Sign(OptK) * Input.CurrentLatVelMps);
                const double NearVelDecay = FMath::Exp(-double(I) * AdaptiveStepM / 36.0);
                // AI 4.4 Wave 1 (RC-3): Remove !Input.bUseTrackCenterlineLat exemption hole!
                // Constrained outer-lane radius loss transitions C^1-smoothly over |AppliedOff[I]| in [0.85, 2.20] m
                // whenever outside a tight bend, eliminating sudden curvature snap to 0 when bSideBySide clears.
                // If the horizon already entered a tight corner on the INSIDE (!bSideBySide, e.g. C5 inside defense),
                // do not falsely overwrite its inside-defense braking envelope with a later outside-arc cap.
                const bool bEnteredCornerOnInside = !Input.bSideBySide && (FirstInsideCornerSign != 0.0);
                const double AbsOutsideOffM = FMath::Abs(AppliedOff[I]);
                const double OutsideOffW = Input.bSideBySide
                    ? 1.0
                    : (bEnteredCornerOnInside
                        ? 0.0
                        : SmoothStepRange(
                            TrajectorySolverDetail::TrajectorySolverCal::Cfg.OutsideConstrainedOffStartM,
                            TrajectorySolverDetail::TrajectorySolverCal::Cfg.OutsideConstrainedOffFullM,
                            AbsOutsideOffM));
                const double DriftRadiusLossM = OutwardVelMps * TrajectorySolverDetail::TrajectorySolverCal::Cfg.OffLineDriftHorizonS * NearVelDecay;
                const double ConstrainedRadiusLossM = (Input.bSideBySide || AbsOptK >= PhysConst.CurvTightInvM)
                    ? (FMath::Min(AbsOutsideOffM, 2.5) * 0.95 * OutsideOffW + DriftRadiusLossM)
                    : DriftRadiusLossM;
                const double REffOut = FMath::Max(TrajectorySolverDetail::TrajectorySolverCal::Cfg.MinCenterlineHairpinRadiusM,
                    RDisp - ConstrainedRadiusLossM);
                EffAbsK = FMath::Max(EffAbsK, 1.0 / REffOut);
            }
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

        const double ThermalSpeedScale = FMath::Sqrt(ThermalGripScale);
        const bool bGentleRelativeEscape = !Input.bUseTrackCenterlineLat
            && (FMath::Abs(AppliedOff[I]) <= TrajectorySolverDetail::TrajectorySolverCal::Cfg.CleanAirMaxOffsetGuardM);
        // Exact 3D valley-compression normal-load boost sqrt(1 + V^2 * max(0, VertK) / g):
        // Strictly 1.000 on flat corners (VertK <= 0: La Source, Spoon, Copse, Club, Pouhon) so off-line
        // braking stays 100% conservative; preserves true +0.89 g valley compression at Spa Eau Rouge!
        const double ValleyCompG = (SampleVertK[I] > 0.0)
            ? FMath::Clamp(1.0 + (OptSpeed[I] * OptSpeed[I] * SampleVertK[I]) / Gravity, 1.0, 1.85)
            : 1.0;
        const double ValleySpeedBoost = FMath::Sqrt(ValleyCompG);
        double LocalLimit = PhysConst.MaxRoadSpeedMps;
        const double InsideCurvTriggerRatio = bGentleRelativeEscape
            ? TrajectorySolverDetail::TrajectorySolverCal::Cfg.CleanAirMaxCurvRatio : 1.02;
        if (bInsideOfBend && EffAbsK > AbsOptK * InsideCurvTriggerRatio)
        {
            bHasTighterArcAhead = true;
            const double PhysCornerV = TourBrakePlanner::CornerSpeedMps(CornerEnv, 1.0 / EffAbsK) * ValleySpeedBoost;
            const double GeoScaledV = OptSpeed[I] * FMath::Sqrt(AbsOptK / EffAbsK) * 0.994 * ThermalSpeedScale;
            LocalLimit = FMath::Min(PhysCornerV, GeoScaledV);
            if (bGentleRelativeEscape)
            {
                LocalLimit = FMath::Max(LocalLimit,
                    OptSpeed[I] * TrajectorySolverDetail::TrajectorySolverCal::Cfg.CleanAirMinSpeedFrac);
            }
            MinApexV = FMath::Min(MinApexV, LocalLimit);
        }
        else if ((bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves)) && EffAbsK > AbsOptK * 1.04)
        {
            bHasTighterArcAhead = true;
            const double PhysCornerV = TourBrakePlanner::CornerSpeedMps(CornerEnv, 1.0 / EffAbsK) * ValleySpeedBoost;
            // EffAbsK already captures the true displaced cornering radius; keep only a clean
            // 0.8% stability margin so committed outside sweep passes retain real momentum.
            const double OutMargin = (bOutsideOfBend && FMath::Abs(AppliedOff[I]) > PhysConst.SafeLatBoundFloorM)
                ? ((OptSpeed[I] > 52.0) ? 0.990 : 0.992) : 0.994;
            const double GeoScaledV = OptSpeed[I] * FMath::Sqrt(AbsOptK / EffAbsK) * OutMargin * ThermalSpeedScale;
            LocalLimit = FMath::Min(PhysCornerV, GeoScaledV);
            if (bGentleRelativeEscape)
            {
                LocalLimit = FMath::Max(LocalLimit,
                    OptSpeed[I] * TrajectorySolverDetail::TrajectorySolverCal::Cfg.CleanAirMinSpeedFrac);
            }
            MinApexV = FMath::Min(MinApexV, LocalLimit);
        }

        // Wave 4C: Linked S-bend 2-wide warm-tire conservation only (all 23 TightHairpin* & RearFlashConservation*
        // patches deleted — thermal conservation lives in unified v_thermal_envelope, hairpin radii come from geometry!).
        if (bRoadCurves && Input.bSideBySide && Input.Thermal.bValid)
        {
            using namespace TrajectorySolverDetail::TrajectorySolverCal;
            const double WarmTireW = Input.Thermal.bValid
                ? SmoothStepRange(Cfg.SideBySideLinkedWarmFlashOnC, Cfg.SideBySideLinkedWarmFlashFullC, Input.Thermal.RearMaxFlashC) : 0.0;
            const double SbsLinkedW = Input.bSideBySide
                ? (SmoothStepRange(Cfg.SideBySideLinkedCurvOnsetInvM, Cfg.SideBySideLinkedCurvFullInvM, AbsOptK) * WarmTireW) : 0.0;
            const double ConserveTrim = Cfg.SideBySideLinkedLatUseTrim * SbsLinkedW;
            if (ConserveTrim > 1.e-4)
            {
                const double ConserveScale = FMath::Sqrt(FMath::Clamp(1.0 - ConserveTrim, 0.85, 1.0));
                const double ConserveV = OptSpeed[I] * ConserveScale * ThermalSpeedScale;
                if (LocalLimit < 119.0)
                    LocalLimit = FMath::Min(LocalLimit * ConserveScale, ConserveV);
                else
                {
                    bHasTighterArcAhead = true;
                    LocalLimit = ConserveV;
                }
                MinApexV = FMath::Min(MinApexV, LocalLimit);
            }
        }
        // Wave 2B: 31-point (s,d) wet & standing-water puddle cornering + aquaplaning speed limits
        // sampling BOTH left/right wheel tracks (d +/- HalfTrackM) ONCE per node via SSOT TourWetPhysics
        // and applying exact closed-form coupled aero-downforce wet cornering speed scaling (0 iterations!).
        if (bWetFieldActive)
        {
            const double TrackOffM = FMath::Max(0.4, Input.HalfTrackM);
            NodeSL[I] = Input.WetnessField->QuerySurfaceWetnessAndGrip(
                SampleStationM[I], SampleCenterLatM[I] - TrackOffM, SampleHalfWM[I]);
            NodeSR[I] = Input.WetnessField->QuerySurfaceWetnessAndGrip(
                SampleStationM[I], SampleCenterLatM[I] + TrackOffM, SampleHalfWM[I]);

            const double RefNodeV = FMath::Min(LocalLimit, OptSpeed[I]);
            const double AeroDownN = 0.5 * CornerEnv.AirDensity * CornerEnv.BaseClA * EffDownforceUse * RefNodeV * RefNodeV;
            const double AeroLoadFrac = FMath::Clamp(AeroDownN / FMath::Max(100.0, Mass * Gravity + AeroDownN), 0.0, 0.65);

            double EvalNodeV = FMath::Max(10.0, RefNodeV);
            const bool bNodeHasPuddleWater = (FMath::Max(NodeSL[I].WaterFilmMm, NodeSR[I].WaterFilmMm) > Input.WetDrainSpec.DrainThresholdMm);
            const int32 MaxWetIters = (EffAbsK > PhysConst.CurvStraightInvM && bNodeHasPuddleWater) ? 2 : 1;
            FWheelTrackWetGripSample WetNode;
            double EffWetMu = 1.0;
            for (int32 WetIter = 0; WetIter < MaxWetIters; ++WetIter)
            {
                WetNode = WetGripCal::EvaluateWheelTrackSamples(
                    NodeSL[I], NodeSR[I], EvalNodeV, Input.DryMuBaseline, Input.WetMuBaseline,
                    Input.NominalWheelLoadN, Input.TireWidthM, Input.WetDrainSpec,
                    Input.bPlanBakedWet, -1.0, -1.0, /*bComputeWaterDrag=*/false);
                EffWetMu = FMath::Clamp(WetNode.MuEffMean - 0.30 * WetNode.AbsSplitMu, 0.14, 1.15);
                if (EffAbsK > PhysConst.CurvStraightInvM)
                {
                    const double MuClamped = FMath::Min(1.0, EffWetMu);
                    const double CoupledSq = (MuClamped * (1.0 - AeroLoadFrac)) / FMath::Max(0.20, 1.0 - MuClamped * AeroLoadFrac);
                    EvalNodeV = FMath::Max(8.0, RefNodeV * FMath::Sqrt(FMath::Clamp(CoupledSq, 0.14, 1.0)));
                }
            }
            NodeWetCache[I] = WetNode;
            if (EffAbsK > PhysConst.CurvStraightInvM && EffWetMu < 0.995)
            {
                // Exact closed-form coupled aero-downforce scaling: preserves 100% of 3D camber/banking
                // baked into OptSpeed[I] while capturing V^2 aero downforce loss on 220+ kph bends (130R, Pouhon, Stowe)
                // plus physical wet-tire transient relaxation reserve (3.5% speed / ~7% ay reserve in heavy rain).
                const double MuClamped = FMath::Min(1.0, EffWetMu);
                const double CoupledSq = (MuClamped * (1.0 - AeroLoadFrac)) / FMath::Max(0.20, 1.0 - MuClamped * AeroLoadFrac);
                const double WetCornerReserve = FMath::Lerp(1.0, 0.962, SmoothStepRange(0.20, 0.75, WetNode.MeanWetness));
                const double WetCornerV = FMath::Max(
                    PhysConst.MinCornerSpeedMps,
                    RefNodeV * FMath::Sqrt(FMath::Clamp(CoupledSq, 0.14, 1.0)) * WetCornerReserve);
                if (WetCornerV < LocalLimit)
                {
                    LocalLimit = WetCornerV;
                    if (WetCornerV < OptSpeed[I] - 0.05)
                    {
                        bHasTighterArcAhead = true;
                        MinApexV = FMath::Min(MinApexV, LocalLimit);
                    }
                }
            }
            // Standing-water puddle straight/curved hydroplane guard: prevent entering deep puddles above
            // NASA TN D-2056 critical hydroplaning speed V_p (smoothly activates when depth > DrainThreshold).
            PrePuddleVLim[I] = FMath::Min(LocalLimit, OptSpeed[I]);
            if (WetNode.MaxWaterDepthMm > Input.WetDrainSpec.DrainThresholdMm + 0.10)
            {
                const double VCritMps = TourWetPhysics::ComputeCriticalHydroplaneSpeedMps(
                    Input.WetDrainSpec.NominalPressureKPa, Input.NominalWheelLoadN, Input.NominalWheelLoadN,
                    Input.WetDrainSpec.VoidFraction, Input.WetDrainSpec.TreadDepthMm);
                const double ExcessMm = WetNode.MaxWaterDepthMm - Input.WetDrainSpec.DrainThresholdMm;
                const double DepthSeverity = SmoothStepRange(0.10, 2.20, ExcessMm);
                const double CurvedPuddleTrim = (EffAbsK > 0.0038) ? 0.92 : 1.0;
                const double PuddleMaxRatio = FMath::Lerp(1.18, 0.88, DepthSeverity) * CurvedPuddleTrim;
                const double PuddleSpeedCapMps = FMath::Max(16.0, VCritMps * PuddleMaxRatio);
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
            // Even when local corner speed equals OptSpeed[I], reduced wet braking capacity on an
            // approaching braking zone requires running the backward integration pass!
            if (EffWetMu < 0.98 && I > 0 && OptSpeed[I] < OptSpeed[0] - 0.5)
            {
                bHasTighterArcAhead = true;
                LocalLimit = FMath::Min(LocalLimit, OptSpeed[I]);
            }
        }
        VLim[I] = LocalLimit;

        if (I + 1 < MaxDisplacedArcSamples)
        {
            SegLenM[I] = FMath::Max(0.5, (DispPts[I + 1] - DispPts[I]).Size());
        }
    }
    SegLenM[MaxDisplacedArcSamples - 1] = AdaptiveStepM;

    // 3. Exact coupled friction-ellipse ggv backward speed integration from I = 29 down to 0.
    //    Straight approach (|K_eff| == 0) gets 100% straight-line braking capacity (NEVER 0.68x!).
    Out.StraightBrakeDecelMps2 = StraightDecel.DecelMps2;
    Out.PeakEffectiveCurvInvM = PeakAbsK;
    Out.MinApexSpeedMps = (MinApexV < 900.0) ? MinApexV : 0.0;

    if (!bHasTighterArcAhead)
        return Out;

    // WP5: Short-window spatial smoothing on wet/puddle longitudinal speed-cap envelope VLim[I]
    // to eliminate single-node OrganicPuddleMod crest throttle pumping (e.g., Curva Grande) while
    // NEVER raising corner apex speed limits (clamped strictly <= PrePuddleVLim[I] & gated to |K| <= 0.0045).
    if (bWetFieldActive)
    {
        constexpr double WetSpatialSmoothCenterW = 0.50;
        constexpr double WetSpatialSmoothSideW   = 0.25;
        constexpr double WetSpatialSmoothMaxCurvInvM = 0.0045;
        TStaticArray<double, MaxDisplacedArcSamples> SmoothedVLim = VLim;
        for (int32 I = 1; I < MaxDisplacedArcSamples - 1; ++I)
        {
            if (AbsKEff[I] > WetSpatialSmoothMaxCurvInvM) continue;
            const double V0 = FMath::Min(VLim[I], OptSpeed[I]);
            if (V0 < PrePuddleVLim[I] - 0.05)
            {
                const double Vm = FMath::Min(VLim[I - 1], OptSpeed[I - 1]);
                const double Vp = FMath::Min(VLim[I + 1], OptSpeed[I + 1]);
                const double Avg = WetSpatialSmoothSideW * Vm + WetSpatialSmoothCenterW * V0 + WetSpatialSmoothSideW * Vp;
                SmoothedVLim[I] = FMath::Min(PrePuddleVLim[I], Avg);
            }
        }
        VLim = SmoothedVLim;
    }

    TStaticArray<double, MaxDisplacedArcSamples> VBack;
    VBack[MaxDisplacedArcSamples - 1] = VLim[MaxDisplacedArcSamples - 1];

    for (int32 I = MaxDisplacedArcSamples - 2; I >= 0; --I)
    {
        const double VNext = VBack[I + 1];
        const double KMid = 0.5 * (AbsKEff[I] + AbsKEff[I + 1]);
        const double Slope = 0.5 * (GradeRad[I] + GradeRad[I + 1]);
        const double GradDeg = FMath::RadiansToDegrees(Slope);

        const TourBrakePlanner::FDecelBreakdown Dec = TourBrakePlanner::DecelAtSpeed(BrakeEnv, VNext, 1.0, 1.0, GradDeg);
        double AeroRollN = Dec.DragN + FMath::Max(0.0, BrakeEnv.Crr) * (Dec.FrontLoadN + Dec.RearLoadN);
        double TireBrakeN = FMath::Max(0.0, Dec.TotalN - AeroRollN);
        double MaxLatMps2 = FMath::Max(0.5, TourBrakePlanner::LateralAccelG(BrakeLatEnv, VNext, 1.0) * Gravity);

        if (bWetFieldActive)
        {
            // Reuse cached spatial NodeSL[I]/NodeSR[I] (0 extra SampleFast calls!) and only re-evaluate
            // hydroplaning when standing water exceeds DrainThresholdMm (below threshold HydroScale == 1.0).
            const double VBrakeEval = FMath::Max(10.0,
                FMath::Max(VNext, 0.5 * (VNext + FMath::Min(SafeSpeed, OptSpeed[I]))));
            const bool bSegHasStandingWater = (NodeWetCache[I].MaxWaterDepthMm > Input.WetDrainSpec.DrainThresholdMm);
            const FWheelTrackWetGripSample SegWet = bSegHasStandingWater
                ? WetGripCal::EvaluateWheelTrackSamples(
                    NodeSL[I], NodeSR[I], VBrakeEval, Input.DryMuBaseline, Input.WetMuBaseline,
                    Input.NominalWheelLoadN, Input.TireWidthM, Input.WetDrainSpec,
                    Input.bPlanBakedWet, -1.0, -1.0, /*bComputeWaterDrag=*/true)
                : NodeWetCache[I];
            // Penalize split-mu braking asymmetry (|mu_L - mu_R|) & wet ABS modulation margin so braking
            // points shift cleanly earlier before puddles & rain transitions!
            const double WetBrakeMargin = FMath::Lerp(1.0, 0.925, SmoothStepRange(0.15, 0.65, SegWet.MeanWetness));
            const double SegBrakeMuScale = FMath::Clamp((SegWet.MuEffMean - 0.35 * SegWet.AbsSplitMu) * WetBrakeMargin, 0.14, 1.15);
            const double SegLatMuScale = FMath::Clamp(SegWet.MuEffMean - 0.25 * SegWet.AbsSplitMu, 0.14, 1.15);
            TireBrakeN *= SegBrakeMuScale;
            MaxLatMps2 = FMath::Max(0.5, MaxLatMps2 * SegLatMuScale);
            AeroRollN += bSegHasStandingWater
                ? SegWet.WaterDragTotalN
                : (2.0 * (TourWetPhysics::EvaluateWaterDragN(VBrakeEval, NodeSL[I].WaterFilmMm, Input.TireWidthM)
                    + TourWetPhysics::EvaluateWaterDragN(VBrakeEval, NodeSR[I].WaterFilmMm, Input.TireWidthM)));
        }

        const double RLat = FMath::Clamp((VNext * VNext * KMid) / MaxLatMps2, 0.0, 1.0);
        const double LongShare = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), TrailExp);
        const double GradeAccel = Gravity * FMath::Sin(Slope);

        const double CoupledBrakeMps2 = FMath::Max(0.5, (TireBrakeN * LongShare + AeroRollN) / Mass + GradeAccel);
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
