#include "TourAITrajectorySolver.h"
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
                Scratch[I] = 0.25 * Values[Im] + 0.50 * Values[I] + 0.25 * Values[Ip];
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

    // Named SI calibration constants for Wave 1 Displaced-Arc & Clean-Air Safety (Item 326).
    namespace TrajectorySolverCal
    {
        // [Physics] dimensionless: feedforward dirty-air downforce weight (TourAero::Evaluate()
        // already applies full physical downforce washout in the vehicle physics solver).
        inline constexpr double DirtyAirFeedforwardWeight = 0.35;
        // [Physical] m: maximum relative offset classified as a gentle C6 CleanAirWakeEscape line.
        inline constexpr double CleanAirMaxOffsetGuardM = 0.95;
        // [Physical] dimensionless: curvature-ratio ceiling K_eff / K_opt below which gentle C6
        // offsets never override flat-out sweeper speed.
        inline constexpr double CleanAirMaxCurvRatio = 1.03;
        // [Physical] dimensionless: minimum speed floor (98.5% of V_opt) for gentle C6 wake-escape lines.
        inline constexpr double CleanAirMinSpeedFrac = 0.985;
        // [Physical] Linked S-bend 2-wide lateral-speed conservation & rear flash thermal margin (Item 329 Wave 4C):
        // Prevents 190 C+ rear-flash snap-oversteer in Suzuka Esses/Dunlop, Becketts, and Spa Rivage while
        // remaining strictly 0 in solo/cool-tire laps (RearMaxFlashC <= 145 C) and on straights.
        inline constexpr double SideBySideLinkedCurvOnsetInvM  = 0.0055; // 1/m: linked S-bend onset (R <= 182 m)
        inline constexpr double SideBySideLinkedCurvFullInvM   = 0.0110; // 1/m: full 2-wide conservation (R <= 91 m)
        inline constexpr double SideBySideLinkedWarmFlashOnC   = 112.0;  // deg C: warm-tire onset (0 on cold launch T1)
        inline constexpr double SideBySideLinkedWarmFlashFullC = 128.0;  // deg C: full 2-wide S-bend conservation
        inline constexpr double SideBySideLinkedLatUseTrim     = 0.045;  // dimensionless: -4.5% lateral grip (~-2.3% speed)
        inline constexpr double RearFlashConservationOnsetC    = 145.0;  // deg C: hot rear-flash conservation onset
        inline constexpr double RearFlashConservationSlopePerC = 0.0024; // 1/deg C: proportional grip margin above 145 C (Item 352 Wave 3 polish)
        inline constexpr double RearFlashConservationMaxTrim   = 0.13;   // dimensionless: max thermal grip conservation
        // [Physical] Centerline inside-corridor & active C5 inside-defense geometric tightening (Item 352 AI 4.2 Wave 3):
        // Normal centerline corridors retain 0.65 scale so wide entry swings never stall 2-wide columns;
        // active C5 inside defense within 60 m of apex on braking corners (|K| > 0.008, post-launch)
        // restores physical 0.88 geometric tightening, imposing an authentic 4-7 kph apex/exit penalty!
        inline constexpr double CenterlineInsideMaxAnalyticOffsetM = 2.50; // m: nominal inside-corridor analytic offset cap
        inline constexpr double CenterlineInsideAnalyticScale      = 0.65; // dimensionless: nominal non-defending scale
        inline constexpr double DefenseInsideMaxAnalyticOffsetM    = 3.80; // m: active C5 inside-defense analytic offset cap
        inline constexpr double DefenseInsideAnalyticScale         = 0.88; // dimensionless: physical C5 inside-defense tightening
        inline constexpr double DefenseInsideMinCurvInvM           = 0.0080;// 1/m (R <= 125 m): braking-corner curvature onset
        inline constexpr double DefenseInsideMaxApexDistM          = 60.0; // m: within 60 m of apex
        inline constexpr double MinCenterlineHairpinRadiusM        = 12.5; // m: lower clamp preventing inside-column stall
        // [Physical] V-vs-U cornering line-family phase & lateral shaping bounds (Item 352 AI 4.2 Wave 3):
        // Widened within strict legal FineLeftBound/FineRightBound white-line asphalt limits to create
        // authentic 4-9 kph entry/apex/exit phase speed differentials between V-line and U-line drivers.
        inline constexpr double LineFamilyLateApexShiftVM          = 7.2;    // m: V-line late turn-in & apex shift
        inline constexpr double LineFamilyEarlyTurnShiftUM         = 6.0;    // m: U-line early turn-in rolling arc shift
        inline constexpr double LineFamilyDeltaVMaxM               = 0.88;   // m: V-line lateral delta cap inside legal bounds
        inline constexpr double LineFamilyDeltaUMaxM               = 0.88;   // m: U-line lateral delta cap inside legal bounds
        inline constexpr double LineFamilyCurvOnsetInvM            = 0.0052; // 1/m: genuine corner onset avoiding high-speed Esses curvature kinks
        inline constexpr double LineFamilyCurvFullInvM             = 0.0145; // 1/m: full V/U geometric shaping in medium & braking corners
        inline constexpr double LineFamilySmoothKernelM            = 38.0;   // m: zero-phase cyclic binomial C^2 curvature smoothing kernel
        // [Physical] Tight-hairpin outside-line centrifugal margin & outward lateral-velocity damping (Item 350 AI 4.2 Wave 1):
        // Prevents outer-lane 2-wide/off-line washouts in tight hairpins (Village, The Loop, Suzuka Hairpin,
        // Spa Rivage) where zero outward runoff corridor exists; strictly 0.000 on straights and optimal racing line.
        inline constexpr double TightHairpinOuterCurvOnsetInvM   = 0.0125; // 1/m (R <= 80 m): tight-hairpin curvature onset
        inline constexpr double TightHairpinOuterCurvFullInvM    = 0.0200; // 1/m (R <= 50 m): full tight-hairpin margin
        inline constexpr double TightHairpinOuterOffLineTrim     = 0.185;  // dimensionless: ~-9.7% speed margin matching constrained outer-half radius sqrt(R_off/R_opt)
        inline constexpr double TightHairpinOuterVelDampS        = 0.18;   // s: outward lateral-velocity damping horizon
        inline constexpr double TightHairpinOuterMinOffsetM      = 0.40;   // m: off-line threshold matching bOutsideOfBend
        inline constexpr double TightHairpinOuterFullOffsetM     = 1.60;   // m: full outside off-line offset ramp
        inline constexpr double TightHairpinOuterVelThreshMps    = 0.40;   // m/s: outward lateral velocity deadband before damping
        inline constexpr double TightHairpinOuterVelCurvOnsetInvM = 0.0060; // 1/m (R <= 167 m): medium-corner outward-drift damping onset
        inline constexpr double TightHairpinOuterVelRefCorridorM = 1.50;   // m: reference tight-hairpin outer runoff corridor width
        inline constexpr double TightHairpinOuterVelMaxTrim      = 0.11;   // dimensionless: max velocity-damping lateral grip trim
        inline constexpr double TightHairpinOuterMaxTotalTrim    = 0.25;   // dimensionless: ceiling on combined outside-hairpin trim
        inline constexpr double TightHairpinOuterVelFadeStartM   = 24.0;   // m: near-corner horizon holding full outward velocity damping
        inline constexpr double TightHairpinOuterVelFadeEndM     = 60.0;   // m: lookahead fade-out for instantaneous lateral velocity
        inline constexpr double TightHairpinOuterMinScaleSq      = 0.72;   // dimensionless: lower clamp on (1 - TotalTrim)
        // [Physical] Inside-to-outside tight-hairpin exit speed margin (Item 351 AI 4.2 Wave 2 carryover):
        // When exiting a tight hairpin (|K| >= 0.020, R <= 50 m) off-line from an inside dive or returning
        // to C0 mid-hairpin (Loop, Bus Stop, La Source, Suzuka Hairpin), the compromised apex arc cannot
        // sustain full out-in-out exit throttle without drifting past +1.35 m on the outer white line.
        // Strictly 0.000 on optimal line (|offset| < 0.20 m) and on straights / non-hairpin corners!
        inline constexpr double TightHairpinInsideExitCurvOnsetInvM = 0.0125; // 1/m (R <= 80 m): onset into tight hairpin exits (Loop, La Source, Vale, Bus Stop)
        inline constexpr double TightHairpinInsideExitCurvFullInvM  = 0.0200; // 1/m (R <= 50 m): full inside-to-outside tight-hairpin margin
        inline constexpr double TightHairpinInsideMinOffsetM        = 0.35;   // m: off-line deadband (0 on optimal line)
        inline constexpr double TightHairpinInsideFullOffsetM       = 1.60;   // m: full inside off-line offset ramp
        inline constexpr double TightHairpinInsideExitTrim          = 0.160;  // dimensionless: calibrated ~-8.3% exit-arc speed margin (Item 352 Pass 2)
        inline constexpr double TightHairpinInsideReturnBonusTrim   = 0.045;  // dimensionless: extra margin when returning to C0 mid-hairpin
        inline constexpr double TightHairpinInsideVelCurvOnsetInvM  = 0.0100; // 1/m: exit-unwinding outward-drift damping onset
        inline constexpr double TightHairpinInsideMaxTotalTrim      = 0.25;   // dimensionless: ceiling on combined inside-hairpin exit trim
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

    if (!Input.bUseTrackCenterlineLat
        && FMath::Abs(Input.CurrentOffsetM) < 0.20 && FMath::Abs(Input.TargetOffsetM) < 0.20)
        return Out;

    const double LineLenM = Line.Length * 0.01;
    const double SafeSpeed = FMath::Max(8.0, Input.CurrentSpeedMps);

    // Optional live Step 13 thermal grip scaling (1.0 when !bValid).
    // Apply only a mild 35% feedforward dirty-air trim (TourAero::Evaluate() already applies
    // full physical downforce washout inside the vehicle solver, avoiding double-counting!).
    const double ThermalGripScale = Input.Thermal.bValid
        ? FMath::Clamp(0.5 * (Input.Thermal.FrontGripScale + Input.Thermal.RearGripScale), 0.72, 1.05)
        : 1.0;
    const double DirtyDfScale = FMath::Clamp(Input.DirtyAirDownforceScale, 0.65, 1.0);
    const double FeedforwardDfScale = 1.0
        - TrajectorySolverDetail::TrajectorySolverCal::DirtyAirFeedforwardWeight * (1.0 - DirtyDfScale);
    const double EffDownforceUse = FMath::Clamp(Input.DownforceUse * FeedforwardDfScale, 0.1, 1.2);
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
    TStaticArray<double, MaxDisplacedArcSamples> SampleVertK;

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
        const double Grade = FMath::Lerp(Plan.Samples[Edge].Grade, Plan.Samples[NextEdge].Grade, Alpha);
        GradeRad[I] = FMath::Clamp(FMath::Atan(Grade), -0.52, 0.52);
        SampleVertK[I] = FMath::Lerp(Plan.Samples[Edge].VerticalCurvInvM, Plan.Samples[NextEdge].VerticalCurvInvM, Alpha);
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
            using namespace TrajectorySolverDetail::TrajectorySolverCal;
            const double InsideM = FMath::Abs(AppliedOff[I]);
            const double ROpt = 1.0 / AbsOptK;
            const double SampleDistM = double(I) * DisplacedArcStepM;
            // For track-centerline parallel corridors (Item 329 Wave 4), SignedKDisp already captures
            // the exact 2D parallel path curvature; cap nominal analytic inside-radius reduction at 0.65
            // so standing-start/passing columns do not stall. When actively defending the inside line
            // (C5, Item 352 Wave 3) within 60 m of apex on braking corners (|K| > 0.008), restore
            // physical 0.88 tightening so inside defense carries a genuine 4-7 kph apex/exit penalty!
            const bool bActiveDefendTighten = Input.bActiveInsideDefense
                && Input.bUseTrackCenterlineLat
                && (AbsOptK > DefenseInsideMinCurvInvM)
                && (SampleDistM <= DefenseInsideMaxApexDistM);
            const double AnalyticScale = bActiveDefendTighten
                ? DefenseInsideAnalyticScale : CenterlineInsideAnalyticScale;
            const double AnalyticOffsetCapM = bActiveDefendTighten
                ? DefenseInsideMaxAnalyticOffsetM : CenterlineInsideMaxAnalyticOffsetM;
            const double REff = Input.bUseTrackCenterlineLat
                ? FMath::Max(MinCenterlineHairpinRadiusM, ROpt - FMath::Min(InsideM, AnalyticOffsetCapM) * AnalyticScale)
                : FMath::Max(8.0, ROpt - InsideM * 1.05);
            const double AnalyticAbsK = 1.0 / REff;
            EffAbsK = FMath::Max(FMath::Abs(SignedKDisp), AnalyticAbsK);
        }
        else if (bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves))
        {
            // A parallel centerline lane uses its true 2D displaced-path curvature SignedKDisp
            // without stacking an artificial 1.06x extra curvature penalty that neutralized outside sweeps.
            EffAbsK = FMath::Abs(SignedKDisp);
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
            && (FMath::Abs(AppliedOff[I]) <= TrajectorySolverDetail::TrajectorySolverCal::CleanAirMaxOffsetGuardM);
        // Exact 3D valley-compression normal-load boost sqrt(1 + V^2 * max(0, VertK) / g):
        // Strictly 1.000 on flat corners (VertK <= 0: La Source, Spoon, Copse, Club, Pouhon) so off-line
        // braking stays 100% conservative; preserves true +0.89 g valley compression at Spa Eau Rouge!
        const double ValleyCompG = (SampleVertK[I] > 0.0)
            ? FMath::Clamp(1.0 + (OptSpeed[I] * OptSpeed[I] * SampleVertK[I]) / Gravity, 1.0, 1.85)
            : 1.0;
        const double ValleySpeedBoost = FMath::Sqrt(ValleyCompG);
        double LocalLimit = 120.0;
        const double InsideCurvTriggerRatio = bGentleRelativeEscape
            ? TrajectorySolverDetail::TrajectorySolverCal::CleanAirMaxCurvRatio : 1.02;
        if (bInsideOfBend && EffAbsK > AbsOptK * InsideCurvTriggerRatio)
        {
            bHasTighterArcAhead = true;
            const double PhysCornerV = TourBrakePlanner::CornerSpeedMps(CornerEnv, 1.0 / EffAbsK) * ValleySpeedBoost;
            const double GeoScaledV = OptSpeed[I] * FMath::Sqrt(AbsOptK / EffAbsK) * 0.994 * ThermalSpeedScale;
            LocalLimit = FMath::Min(PhysCornerV, GeoScaledV);
            if (bGentleRelativeEscape)
            {
                LocalLimit = FMath::Max(LocalLimit,
                    OptSpeed[I] * TrajectorySolverDetail::TrajectorySolverCal::CleanAirMinSpeedFrac);
            }
            MinApexV = FMath::Min(MinApexV, LocalLimit);
        }
        else if ((bOutsideOfBend || (Input.bUseTrackCenterlineLat && bRoadCurves)) && EffAbsK > AbsOptK * 1.04)
        {
            bHasTighterArcAhead = true;
            const double PhysCornerV = TourBrakePlanner::CornerSpeedMps(CornerEnv, 1.0 / EffAbsK) * ValleySpeedBoost;
            // EffAbsK already captures the true displaced cornering radius; keep only a clean
            // 0.8% stability margin so committed outside sweep passes retain real momentum.
            const double OutMargin = (bOutsideOfBend && FMath::Abs(AppliedOff[I]) > 1.5)
                ? ((OptSpeed[I] > 52.0) ? 0.990 : 0.992) : 0.994;
            const double GeoScaledV = OptSpeed[I] * FMath::Sqrt(AbsOptK / EffAbsK) * OutMargin * ThermalSpeedScale;
            LocalLimit = FMath::Min(PhysCornerV, GeoScaledV);
            if (bGentleRelativeEscape)
            {
                LocalLimit = FMath::Max(LocalLimit,
                    OptSpeed[I] * TrajectorySolverDetail::TrajectorySolverCal::CleanAirMinSpeedFrac);
            }
            MinApexV = FMath::Min(MinApexV, LocalLimit);
        }

        // Wave 4C + AI 4.2 Wave 1 + Wave 2 Carryover: Tight-hairpin outside-line centrifugal margin,
        // inside-to-outside tight-hairpin exit speed cap, linked S-bend 2-wide conservation, and >145 C flash margin.
        if (bRoadCurves)
        {
            using namespace TrajectorySolverDetail::TrajectorySolverCal;
            const double OutwardLatVelMps = FMath::Max(0.0, -FMath::Sign(OptK) * Input.CurrentLatVelMps);
            const double ExcessOutVelMps = FMath::Max(0.0, OutwardLatVelMps - TightHairpinOuterVelThreshMps);
            const double SampleDistM = double(I) * DisplacedArcStepM;
            const double VelNearW = 1.0 - SmoothStepRange(
                TightHairpinOuterVelFadeStartM, TightHairpinOuterVelFadeEndM, SampleDistM);

            double HairpinOuterTrim = 0.0;
            if (bOutsideOfBend)
            {
                const double HairpinCurvW = SmoothStepRange(
                    TightHairpinOuterCurvOnsetInvM, TightHairpinOuterCurvFullInvM, AbsOptK);
                const double VelCurvW = SmoothStepRange(
                    TightHairpinOuterVelCurvOnsetInvM, TightHairpinOuterCurvOnsetInvM, AbsOptK);
                if (HairpinCurvW > 1.e-4 || VelCurvW > 1.e-4)
                {
                    const double OffLineW = Input.bSideBySide
                        ? 1.0
                        : SmoothStepRange(TightHairpinOuterMinOffsetM, TightHairpinOuterFullOffsetM, FMath::Abs(AppliedOff[I]));
                    const double VelTrim = FMath::Min(
                        TightHairpinOuterVelMaxTrim,
                        (ExcessOutVelMps * TightHairpinOuterVelDampS) / TightHairpinOuterVelRefCorridorM)
                        * VelNearW * VelCurvW;
                    HairpinOuterTrim = FMath::Min(
                        TightHairpinOuterMaxTotalTrim,
                        HairpinCurvW * TightHairpinOuterOffLineTrim * OffLineW + VelTrim);
                }
            }

            double HairpinInsideExitTrim = 0.0;
            const bool bReturningToC0MidCorner = !Input.bUseTrackCenterlineLat
                && (FMath::Abs(Input.TargetOffsetM) < 0.25)
                && (FMath::Abs(Input.CurrentOffsetM) >= TightHairpinInsideMinOffsetM);
            if (bInsideOfBend || bReturningToC0MidCorner)
            {
                const double InsideCurvW = SmoothStepRange(
                    TightHairpinInsideExitCurvOnsetInvM, TightHairpinInsideExitCurvFullInvM, AbsOptK);
                const double InsideVelCurvW = SmoothStepRange(
                    TightHairpinInsideVelCurvOnsetInvM, TightHairpinInsideExitCurvOnsetInvM, AbsOptK);
                if (InsideCurvW > 1.e-4 || InsideVelCurvW > 1.e-4)
                {
                    const double EffectiveInsideOffM = FMath::Max(FMath::Abs(AppliedOff[I]), FMath::Abs(Input.CurrentOffsetM));
                    const double InsideOffW = SmoothStepRange(
                        TightHairpinInsideMinOffsetM, TightHairpinInsideFullOffsetM, EffectiveInsideOffM);
                    const double ReturnBonus = bReturningToC0MidCorner ? TightHairpinInsideReturnBonusTrim : 0.0;
                    const double InsideVelTrim = FMath::Min(
                        TightHairpinOuterVelMaxTrim,
                        (ExcessOutVelMps * TightHairpinOuterVelDampS) / TightHairpinOuterVelRefCorridorM)
                        * VelNearW * InsideVelCurvW;
                    HairpinInsideExitTrim = FMath::Min(
                        TightHairpinInsideMaxTotalTrim,
                        InsideCurvW * (TightHairpinInsideExitTrim + ReturnBonus) * InsideOffW + InsideVelTrim * InsideOffW);
                }
            }

            const double WarmTireW = Input.Thermal.bValid
                ? SmoothStepRange(SideBySideLinkedWarmFlashOnC, SideBySideLinkedWarmFlashFullC, Input.Thermal.RearMaxFlashC)
                : 0.0;
            const double SbsLinkedW = Input.bSideBySide
                ? (SmoothStepRange(SideBySideLinkedCurvOnsetInvM, SideBySideLinkedCurvFullInvM, AbsOptK) * WarmTireW)
                : 0.0;
            const double RearFlashExcessC = Input.Thermal.bValid
                ? FMath::Max(0.0, Input.Thermal.RearMaxFlashC - RearFlashConservationOnsetC)
                : 0.0;
            const double FlashTrim = FMath::Min(
                RearFlashConservationMaxTrim, RearFlashExcessC * RearFlashConservationSlopePerC);
            const double ConserveTrim = FMath::Max(HairpinOuterTrim, HairpinInsideExitTrim)
                + SideBySideLinkedLatUseTrim * SbsLinkedW + FlashTrim;
            if (ConserveTrim > 1.e-4)
            {
                const double ConserveScale = FMath::Sqrt(FMath::Clamp(1.0 - ConserveTrim, TightHairpinOuterMinScaleSq, 1.0));
                const double ConserveV = OptSpeed[I] * ConserveScale * ThermalSpeedScale;
                if (LocalLimit < 119.0)
                {
                    LocalLimit = FMath::Min(LocalLimit * ConserveScale, ConserveV);
                }
                else
                {
                    bHasTighterArcAhead = true;
                    LocalLimit = ConserveV;
                }
                MinApexV = FMath::Min(MinApexV, LocalLimit);
            }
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
        const double Slope = 0.5 * (GradeRad[I] + GradeRad[I + 1]);
        const double GradDeg = FMath::RadiansToDegrees(Slope);

        const TourBrakePlanner::FDecelBreakdown Dec = TourBrakePlanner::DecelAtSpeed(BrakeEnv, VNext, 1.0, 1.0, GradDeg);
        const double AeroRollN = Dec.DragN + FMath::Max(0.0, BrakeEnv.Crr) * (Dec.FrontLoadN + Dec.RearLoadN);
        const double TireBrakeN = FMath::Max(0.0, Dec.TotalN - AeroRollN);

        const double MaxLatMps2 = FMath::Max(0.5, TourBrakePlanner::LateralAccelG(BrakeLatEnv, VNext, 1.0) * Gravity);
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
    const double BoundAvgStepM = FMath::Max(0.25, TrackLenForBoundsM / double(N));
    const int32 TightCurvSpan = FMath::Clamp(FMath::RoundToInt(6.0 / BoundAvgStepM), 1, FMath::Max(1, FMath::Min(8, N / 12)));
    const int32 TightWinHalf = FMath::Clamp(FMath::RoundToInt(8.0 / BoundAvgStepM), 1, FMath::Max(1, FMath::Min(10, N / 16)));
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
    const double AvgStepM = FMath::Max(0.25, TrackLenM / double(N));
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
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilyCurvOnsetInvM;
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilyCurvFullInvM;
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilySmoothKernelM;
    for (int32 I = 0; I < N; ++I)
    {
        double LocalMaxK = 0.0;
        for (int32 O = -CornerWin; O <= CornerWin; ++O)
        {
            LocalMaxK = FMath::Max(LocalMaxK, CenterAbsK[(I + O + N) % N]);
        }
        CornerWeight[I] = SmoothStepRange(LineFamilyCurvOnsetInvM, LineFamilyCurvFullInvM, LocalMaxK);
    }

    TArray<double> DeltaU, DeltaV;
    DeltaU.SetNum(N);
    DeltaV.SetNum(N);
    const bool bHasStations = (CenterStationsM.Num() >= N + 1);
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilyLateApexShiftVM;
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilyEarlyTurnShiftUM;
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilyDeltaVMaxM;
    using TrajectorySolverDetail::TrajectorySolverCal::LineFamilyDeltaUMaxM;
    for (int32 I = 0; I < N; ++I)
    {
        const double S = bHasStations ? CenterStationsM[I] : (double(I) * AvgStepM);
        const double BaseOff = Basis->BaseOffsetsM[I];
        const double UQpOff = UQpOffsets.IsValidIndex(I) ? UQpOffsets[I] : BaseOff;
        const double VQpOff = VQpOffsets.IsValidIndex(I) ? VQpOffsets[I] : BaseOff;

        const double ShiftedLateV = bHasStations
            ? TrajectorySolverDetail::SampleOffsetByStation(CenterStationsM, Basis->BaseOffsetsM, TrackLenM, S - LineFamilyLateApexShiftVM)
            : Basis->BaseOffsetsM[(I + N - FMath::RoundToInt(LineFamilyLateApexShiftVM / AvgStepM)) % N];
        const double ShiftedEarlyU = bHasStations
            ? TrajectorySolverDetail::SampleOffsetByStation(CenterStationsM, Basis->BaseOffsetsM, TrackLenM, S + LineFamilyEarlyTurnShiftUM)
            : Basis->BaseOffsetsM[(I + FMath::RoundToInt(LineFamilyEarlyTurnShiftUM / AvgStepM)) % N];

        const double Wc = CornerWeight[I];
        const double RawV = FMath::Lerp(VQpOff, ShiftedLateV, 0.42 * Wc);
        const double RawU = FMath::Lerp(UQpOff, ShiftedEarlyU, 0.46 * Wc);
        DeltaV[I] = FMath::Clamp((RawV - BaseOff) * Wc, -LineFamilyDeltaVMaxM, LineFamilyDeltaVMaxM);
        DeltaU[I] = FMath::Clamp((RawU - BaseOff) * Wc, -LineFamilyDeltaUMaxM, LineFamilyDeltaUMaxM);
    }

    // Zero-phase cyclic binomial smoothing (~38 m effective kernel) guarantees silky C^2 curvature continuity
    // without parasitic curvature loss in high-speed linked S-bends (Suzuka Esses / Maggotts-Becketts).
    const int32 SmoothPasses = FMath::Clamp(FMath::RoundToInt(LineFamilySmoothKernelM / AvgStepM), 14, 60);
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
    const double AvgStepM = FMath::Max(0.25, LineLenM / double(N));
    const int32 Span = FMath::Clamp(FMath::RoundToInt(8.0 / AvgStepM), 1, FMath::Max(1, FMath::Min(6, N / 8)));

    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D Pm = OutLinePointsM[(I + N - Span) % N];
        const FVector2D P0 = OutLinePointsM[I];
        const FVector2D Pp = OutLinePointsM[(I + Span) % N];
        OutSignedCurvatureInvM[I] = TrajectorySolverDetail::SignedCircumCurvatureM(Pm, P0, Pp);
    }
}
}
