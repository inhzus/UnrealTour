#include "TourBrakePlanner.h"

namespace TourBrakePlanner
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double LoadMuWithRef(double LoadPerWheel, double RefN, const FBrakeEnvelope& Env)
{
    const double Ref = FMath::Max(1., FiniteOr(RefN, 6600.));
    return FMath::Clamp(1. - FMath::Max(0., Env.LoadSlope) * (LoadPerWheel / Ref - 1.),
        Env.LoadClampMin, Env.LoadClampMax);
}

double LoadMu(double LoadPerWheel, const FBrakeEnvelope& Env)
{
    return LoadMuWithRef(LoadPerWheel, Env.LoadRefN, Env);
}
}

FBrakeEnvelope FBrakeEnvelope::GT3Race()
{
    FBrakeEnvelope E;
    E.MassKg = 2435.;
    E.Mu = 1.44;
    E.LoadRefN = 6600.;
    E.LoadSlope = .06;
    E.LoadClampMin = .74;
    E.LoadClampMax = 1.08;
    E.BaseClA = .48;
    E.BaseCdA = .72;
    E.BrakeDeltaClA = .95;
    E.BrakeDeltaCdA = .10;
    E.BrakeFrontShare = .44;
    E.Crr = .013;
    E.CgHeightM = .45;
    E.WheelbaseM = 3.0;
    E.StaticFrontShare = .40;
    E.BrakeTorqueFrontNm = 7300.;
    E.BrakeTorqueRearNm = 3660.;
    E.BrakeUse = .92;
    E.LateralUse = .88;
    E.DownforceUse = .85;
    E.ReactionTimeS = .60;
    return E;
}

FBrakeEnvelope FBrakeEnvelope::RoadLegacy()
{
    FBrakeEnvelope E;
    E.MassKg = 2435.;
    E.Mu = 1.22;
    E.LoadRefN = 6000.;
    E.LoadSlope = .08;
    E.LoadClampMin = .72;
    E.LoadClampMax = 1.10;
    E.BaseClA = .48;
    E.BaseCdA = .72;
    E.BrakeDeltaClA = 0.;
    E.BrakeDeltaCdA = 0.;
    E.BrakeFrontShare = .40;
    E.Crr = .013;
    E.CgHeightM = .45;
    E.WheelbaseM = 3.0;
    E.StaticFrontShare = .40;
    E.BrakeTorqueFrontNm = 4500.;
    E.BrakeTorqueRearNm = 2500.;
    E.BrakeUse = .92;
    E.LateralUse = .88;
    E.DownforceUse = .85;
    E.ReactionTimeS = .60;
    return E;
}

FDecelBreakdown DecelAtSpeed(const FBrakeEnvelope& Env, double SpeedMps,
    double BrakeDeploy, double SurfaceMuScale, double GradientDeg)
{
    FDecelBreakdown Out;
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    Out.SpeedMps = V;
    const double Mass = FMath::Max(100., Env.MassKg);
    const double G = FMath::Max(1., Env.Gravity);
    const double Deploy = FMath::Clamp(FiniteOr(BrakeDeploy, 1.), 0., 1.);
    const double Surf = FMath::Clamp(FiniteOr(SurfaceMuScale, 1.), .05, 1.6);
    const double Q = .5 * FMath::Max(.2, Env.AirDensity) * V * V;
    const double Down = Q * (FMath::Max(0., Env.BaseClA) + FMath::Max(0., Env.BrakeDeltaClA) * Deploy);
    const double DownUsed = Down * FMath::Clamp(Env.DownforceUse, 0., 1.2);
    const double Drag = Q * (FMath::Max(0., Env.BaseCdA) + FMath::Max(0., Env.BrakeDeltaCdA) * Deploy);
    const double Share = FMath::Clamp(Env.BrakeFrontShare, .2, .8);
    const double StaticW = Mass * G;
    const double Wb = FMath::Max(.5, Env.WheelbaseM);
    const double H = FMath::Clamp(Env.CgHeightM, .05, 1.5);
    const double Mu = FMath::Max(.05, Env.Mu * Surf);
    const double WheelR = FMath::Max(.15, FiniteOr(Env.WheelRadiusM, .35));
    const double TorqueFrontN = 2. * FMath::Max(0., Env.BrakeTorqueFrontNm) / WheelR;
    const double TorqueRearN = 2. * FMath::Max(0., Env.BrakeTorqueRearNm) / WheelR;
    double A = 10.;
    for (int32 It = 0; It < 12; ++It)
    {
        const double Transfer = Mass * A * H / Wb;
        const double Nf = FMath::Max(1., StaticW * Env.StaticFrontShare + Share * DownUsed + Transfer);
        const double Nr = FMath::Max(1., StaticW * (1. - Env.StaticFrontShare) + (1. - Share) * DownUsed - Transfer);
        const double Ff = FMath::Min(Nf * Mu * LoadMu(Nf * .5, Env), TorqueFrontN);
        const double Fr = FMath::Min(Nr * Mu * LoadMu(Nr * .5, Env), TorqueRearN);
        Out.FrontLoadN = Nf;
        Out.RearLoadN = Nr;
        Out.FrontTireN = Ff;
        Out.RearTireN = Fr;
        Out.TorqueLimitN = TorqueFrontN + TorqueRearN;
        const double Grade = G * FMath::Sin(FMath::DegreesToRadians(FMath::Clamp(FiniteOr(GradientDeg, 0.), -45., 45.)));
        const double Neutral = FMath::Max(0., Env.BrakeUse) * (Ff + Fr) + Drag +
            FMath::Max(0., Env.Crr) * (Nf + Nr);
        A = (Neutral / Mass) + Grade;
        Out.TotalN = Neutral;
        Out.DownforceN = Down;
        Out.DownforceUsed = DownUsed;
        Out.DragN = Drag;
        Out.DecelMps2 = A;
        Out.DecelG = A / G;
    }
    return Out;
}

double LateralAccelG(const FBrakeEnvelope& Env, double SpeedMps, double LateralUseScale)
{
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Mass = FMath::Max(100., Env.MassKg);
    const double G = FMath::Max(1., Env.Gravity);
    const double Q = .5 * FMath::Max(.2, Env.AirDensity) * V * V;
    const double Down = Q * FMath::Max(0., Env.BaseClA) * FMath::Clamp(Env.DownforceUse, 0., 1.2);
    const double N = Mass * G + Down;
    const double LoadPerWheel = N * .25;
    const double Mu = Env.Mu * LoadMu(LoadPerWheel, Env) * FMath::Clamp(Env.LateralUse, 0., 1.) *
        FMath::Clamp(FiniteOr(LateralUseScale, 1.), .2, 1.5);
    // Lateral acceleration in g is effective friction times total normal load
    // divided by static weight: a_y / g = mu_eff * (m*g + F_down) / (m*g).
    return Mu * (N / (Mass * G));
}

double CornerSpeedMps(const FBrakeEnvelope& Env, double RadiusM, double LateralUseScale)
{
    const double Radius = FMath::Max(.5, FiniteOr(RadiusM, 10.));
    const double Mass = FMath::Max(100., Env.MassKg);
    const double G = FMath::Max(1., Env.Gravity);
    const double Rho = FMath::Max(.2, Env.AirDensity);
    const double ClA = FMath::Max(0., Env.BaseClA) * FMath::Clamp(Env.DownforceUse, 0., 1.2);
    const double Use = FMath::Clamp(Env.LateralUse, 0., 1.) * FMath::Clamp(FiniteOr(LateralUseScale, 1.), .2, 1.5);
    constexpr double MaxFlatOutMps = 100.; // 360 km/h ceiling when downforce exceeds centrifugal demand
    double V = FMath::Min(MaxFlatOutMps, FMath::Sqrt(FMath::Max(.1, Env.Mu * Use * G) * Radius));
    for (int32 It = 0; It < 10; ++It)
    {
        const double Q = .5 * Rho * V * V;
        const double N = Mass * G + Q * ClA;
        const double MuEff = FMath::Max(.05, Env.Mu * LoadMu(N * .25, Env) * Use);
        // Solve m*v^2/R = (m*g + 0.5*rho*ClA*v^2) * MuEff for v^2.
        const double Denom = Mass / Radius - .5 * Rho * ClA * MuEff;
        if (Denom <= 1.e-6) { V = MaxFlatOutMps; break; }
        V = FMath::Min(MaxFlatOutMps, FMath::Sqrt(FMath::Max(.1, Mass * G * MuEff / Denom)));
    }
    return V;
}

double StopDistanceM(const FBrakeEnvelope& Env, double V0Mps, double V1Mps,
    double BrakeDeploy, double SurfaceMuScale, double GradientDeg)
{
    double V = FMath::Max(0., FiniteOr(V0Mps, 0.));
    const double End = FMath::Clamp(FiniteOr(V1Mps, 0.), 0., V);
    if (!(V > End)) return 0.;
    const double Dt = 1. / 120.;
    double X = 0.;
    for (int32 K = 0; K < 120 * 40 && V > End; ++K)
    {
        const FDecelBreakdown D = DecelAtSpeed(Env, V, BrakeDeploy, SurfaceMuScale, GradientDeg);
        const double A = FMath::Max(.2, D.DecelMps2);
        const double NewV = FMath::Max(End, V - A * Dt);
        X += .5 * (V + NewV) * Dt;
        V = NewV;
    }
    return X;
}

double ReactionDistanceM(const FBrakeEnvelope& Env, double SpeedMps, double ReactionTimeS)
{
    const double T = ReactionTimeS >= 0. ? ReactionTimeS : Env.ReactionTimeS;
    return FMath::Max(0., T) * FMath::Max(0., FiniteOr(SpeedMps, 0.));
}

double BrakePointDistanceM(const FBrakeEnvelope& Env, double V0Mps, double VCornerMps,
    double SurfaceMuScale, double ReactionTimeS)
{
    return ReactionDistanceM(Env, V0Mps, ReactionTimeS) +
        StopDistanceM(Env, V0Mps, VCornerMps, 1., SurfaceMuScale);
}

double MaxSpeedForDistanceM(const FBrakeEnvelope& Env, double AvailableDistanceM,
    double VCornerMps, double SurfaceMuScale, double ReactionTimeS)
{
    const double Avail = FMath::Max(0., FiniteOr(AvailableDistanceM, 0.));
    const double Corner = FMath::Max(0., FiniteOr(VCornerMps, 0.));
    double Low = Corner, High = 140.;
    for (int32 It = 0; It < 30; ++It)
    {
        const double Mid = .5 * (Low + High);
        if (BrakePointDistanceM(Env, Mid, Corner, SurfaceMuScale, ReactionTimeS) <= Avail) Low = Mid;
        else High = Mid;
    }
    return Low;
}

double EstimateLapTimeDeltaS(const FBrakeEnvelope& OldEnv, const FBrakeEnvelope& NewEnv,
    double StraightLengthM, int32 CornerCount)
{
    const double Straight = FMath::Max(10., FiniteOr(StraightLengthM, 300.));
    const double V0 = 80.;
    const double Vc = 30.;
    const double OldStop = StopDistanceM(OldEnv, V0, Vc);
    const double NewStop = StopDistanceM(NewEnv, V0, Vc);
    const double OldThrottle = FMath::Max(1., Straight - OldStop);
    const double NewThrottle = FMath::Max(1., Straight - NewStop);
    const double SavedDistance = NewThrottle - OldThrottle;
    const double PerCorner = FMath::Clamp(double(FMath::Max(1, CornerCount)) * .15, .2, 2.);
    return -FMath::Clamp(FMath::Max(0., SavedDistance) / 60. * PerCorner, 0., 5.);
}

namespace
{
inline FVector2D RightNormal(FVector2D Tangent)
{
    return FVector2D(-Tangent.Y, Tangent.X);
}

// Signed inverse circumradius through three points in metres, returning 1/m (+ = right turn).
double SignedBendM(const TArray<FVector2D>& PointsM, int32 I, int32 Span)
{
    const int32 N = PointsM.Num();
    if (N < 3) return 0.;
    const int32 S = FMath::Clamp(Span, 1, FMath::Max(1, N / 4));
    const FVector2D A = PointsM[I] - PointsM[(I + N - S) % N];
    const FVector2D B = PointsM[(I + S) % N] - PointsM[I];
    const double Denom = A.Size() * B.Size() * (A + B).Size();
    return Denom > 1.e-9 ? (2. * FVector2D::CrossProduct(A, B) / Denom) : 0.;
}

// Linearly interpolate a scalar field in FRouteBrakePlan by centerline station (wrapped).
template <typename Getter>
double SamplePlanByCenterStation(const FRouteBrakePlan& Plan, double CenterStationM, Getter Get)
{
    const int32 N = Plan.Samples.Num();
    if (N < 1 || Plan.CenterlineLengthM <= 1.e-6) return 0.;
    const double Len = Plan.CenterlineLengthM;
    const double S = FMath::Fmod(FMath::Fmod(CenterStationM, Len) + Len, Len);
    int32 Lo = 0, Hi = N - 1;
    while (Lo < Hi)
    {
        const int32 Mid = (Lo + Hi + 1) / 2;
        if (Plan.Samples[Mid].CenterStationM <= S) Lo = Mid;
        else Hi = Mid - 1;
    }
    const int32 Next = (Lo + 1) % N;
    const double S0 = Plan.Samples[Lo].CenterStationM;
    const double S1 = (Next == 0) ? Len : Plan.Samples[Next].CenterStationM;
    const double Span = FMath::Max(1.e-6, S1 - S0);
    const double Alpha = FMath::Clamp((S - S0) / Span, 0., 1.);
    return FMath::Lerp(Get(Plan.Samples[Lo]), Get(Plan.Samples[Next]), Alpha);
}
}

double FRouteBrakePlan::SpeedAtCenterStationM(double CenterStationM) const
{
    return SamplePlanByCenterStation(*this, CenterStationM, [](const FRouteSample& S) { return S.TargetSpeedMps; });
}

double FRouteBrakePlan::CurvatureAtCenterStationM(double CenterStationM) const
{
    return SamplePlanByCenterStation(*this, CenterStationM, [](const FRouteSample& S) { return S.CurvatureInvM; });
}

double FRouteBrakePlan::OffsetAtCenterStationM(double CenterStationM) const
{
    return SamplePlanByCenterStation(*this, CenterStationM, [](const FRouteSample& S) { return S.LateralOffsetM; });
}

double FRouteBrakePlan::AccelAtCenterStationM(double CenterStationM) const
{
    return SamplePlanByCenterStation(*this, CenterStationM, [](const FRouteSample& S) { return S.PlannedAccelMps2; });
}

void SolveOutInOutLine(const TArray<FVector2D>& CenterPointsM, const TArray<double>& HalfWidthsM,
    const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
    const FRacingLineConfig& Config, TArray<FVector2D>& OutLinePointsM,
    TArray<double>& OutOffsetsM, TArray<double>& OutSignedCurvatureInvM)
{
    const int32 N = CenterPointsM.Num();
    OutLinePointsM.Reset();
    OutOffsetsM.Reset();
    OutSignedCurvatureInvM.Reset();
    if (N < 3) return;

    struct FKnot
    {
        FVector2D Center, Normal, Segment, Gradient;
        double LeftBound = 0., RightBound = 0., Weight = 1.;
        double Offset = 0., Trial = 0., Length = 1., K = 0.;
        FVector2D Point() const { return Center + Trial * Normal; }
    };

    double CenterLengthM = 0.;
    for (int32 I = 0; I < N; ++I)
        CenterLengthM += (CenterPointsM[(I + 1) % N] - CenterPointsM[I]).Size();

    const double HalfWidth = FMath::Max(0., FiniteOr(Config.VehicleHalfWidthM, 1.0));
    const double EdgeMargin = FMath::Max(0., FiniteOr(Config.EdgeMarginM, 1.80));
    const double MaxOffset = FMath::Max(0., FiniteOr(Config.MaxOffsetM, 4.75));
    const double KerbAllow = FMath::Max(0., FiniteOr(Config.ApexKerbAllowanceM, 0.0));
    const double ExitWeight = FMath::Max(0., FiniteOr(Config.ExitCurvatureWeight, 0.65));
    const double Blend = FMath::Clamp(FiniteOr(Config.CorridorBlend, 1.0), 0., 1.);
    const double StepScale = FMath::Clamp(FiniteOr(Config.GradientStepScale, 0.006), 1.e-4, 0.05);
    const int32 Iters = FMath::Clamp(Config.IterationsPerLevel, 20, 600);

    const int32 BendBack = FMath::Clamp(N / 290, 1, 10);
    const int32 BendAhead = FMath::Clamp(N / 245, 1, 12);
    const int32 BendSpan = FMath::Clamp(N / 490, 1, 6);

    TArray<FKnot> Knots;
    Knots.SetNum(N);
    double MaxWeight = 1.0;
    for (int32 I = 0; I < N; ++I)
    {
        FKnot& P = Knots[I];
        P.Center = CenterPointsM[I];
        P.Normal = RightNormal((CenterPointsM[(I + 1) % N] - CenterPointsM[(I + N - 1) % N]).GetSafeNormal());
        const double W0 = HalfWidthsM.IsValidIndex(I) ? HalfWidthsM[I] : 7.5;
        const double WPrev = HalfWidthsM.IsValidIndex((I + N - 1) % N) ? HalfWidthsM[(I + N - 1) % N] : W0;
        const double Width = FMath::Min(W0, WPrev);
        const double BaseBound = FMath::Max(0., Width - HalfWidth - EdgeMargin);
        const double LBonus = LeftKerbBonusM.IsValidIndex(I) ? FMath::Clamp(LeftKerbBonusM[I], 0., 1.) : 0.;
        const double RBonus = RightKerbBonusM.IsValidIndex(I) ? FMath::Clamp(RightKerbBonusM[I], 0., 1.) : 0.;
        P.LeftBound = FMath::Clamp(FMath::Min(BaseBound + LBonus * KerbAllow, MaxOffset), 0., MaxOffset) * Blend;
        P.RightBound = FMath::Clamp(FMath::Min(BaseBound + RBonus * KerbAllow, MaxOffset), 0., MaxOffset) * Blend;

        // Smoothly penalize curvature as the corner opens to prioritize late-apex exits
        // without over-pinching entry curvature into high-curvature V-kinks.
        const double Opening = FMath::Abs(SignedBendM(CenterPointsM, (I + N - BendBack) % N, BendSpan))
            - FMath::Abs(SignedBendM(CenterPointsM, (I + BendAhead) % N, BendSpan));
        P.Weight = 1. + ExitWeight * FMath::Clamp(Opening / .025, 0., 1.);
        MaxWeight = FMath::Max(MaxWeight, P.Weight);
    }

    // Multigrid Nesterov-accelerated projected gradient on integral(w * k^2 ds).
    // Normalize step by MaxWeight so non-uniform exit weights remain unconditionally stable.
    for (int32 Stride : {8, 4, 2, 1})
    {
        const int32 Count = N / Stride;
        if (Count < 6) continue;
        const double Spacing = CenterLengthM * Stride / N;
        auto At = [&](int32 Idx) -> FKnot& { return Knots[((Idx % Count + Count) % Count) * Stride]; };
        for (int32 Iter = 0; Iter < Iters; ++Iter)
        {
            for (int32 I = 0; I < Count; ++I)
            {
                FKnot& P = At(I);
                P.Segment = At(I + 1).Point() - P.Point();
                P.Length = FMath::Max(1.e-4, P.Segment.Size());
                P.Segment /= P.Length;
            }
            for (int32 I = 0; I < Count; ++I)
            {
                FKnot& P = At(I);
                const FKnot& Prev = At(I - 1);
                const double Angle = FMath::Atan2(FVector2D::CrossProduct(Prev.Segment, P.Segment),
                    Prev.Segment | P.Segment);
                P.K = 2. * Angle / (P.Length + Prev.Length);
            }
            for (int32 I = 0; I < Count; ++I)
            {
                FKnot& P = At(I);
                const FKnot& Next = At(I + 1);
                const double A = P.Weight * P.K;
                const double B = Next.Weight * Next.K;
                P.Gradient = RightNormal(P.Segment) * ((A - B) / P.Length)
                    - P.Segment * (.25 * (A * P.K + B * Next.K));
            }
            const double Step = (StepScale / MaxWeight) * Spacing * Spacing * Spacing;
            for (int32 I = 0; I < Count; ++I)
            {
                FKnot& P = At(I);
                const double Derivative = (At(I - 1).Gradient - P.Gradient) | P.Normal;
                const double Value = FMath::Clamp(P.Trial - Step * Derivative, -P.LeftBound, P.RightBound);
                P.Trial = Value + (Value - P.Offset) * Iter / (Iter + 3.);
                P.Offset = Value;
            }
        }
        for (int32 I = 0; I < Count; ++I)
        {
            const int32 Gap = (I + 1 == Count) ? (N - I * Stride) : Stride;
            for (int32 J = 0; J < Gap; ++J)
            {
                FKnot& P = Knots[I * Stride + J];
                const double Interp = FMath::Lerp(At(I).Offset, At(I + 1).Offset, double(J) / Gap);
                P.Trial = P.Offset = FMath::Clamp(Interp, -P.LeftBound, P.RightBound);
            }
        }
    }

    OutLinePointsM.SetNum(N);
    OutOffsetsM.SetNum(N);
    OutSignedCurvatureInvM.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        OutOffsetsM[I] = Knots[I].Offset;
        OutLinePointsM[I] = Knots[I].Center + Knots[I].Offset * Knots[I].Normal;
    }
    const int32 CurvSpan = FMath::Clamp(N / 700, 1, 4);
    for (int32 I = 0; I < N; ++I)
        OutSignedCurvatureInvM[I] = SignedBendM(OutLinePointsM, I, CurvSpan);
}

void SolveSpeedProfile(const TArray<FVector2D>& LinePointsM, const TArray<double>& AbsCurvatureInvM,
    const FBrakeEnvelope& Env, const FSpeedProfileConfig& Config,
    TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
    double MaxSpeedMps, TArray<double>& OutSpeedMps, TArray<double>& OutAccelMps2,
    const TArray<double>* Grades, const TArray<double>* VerticalCurvInvM)
{
    const int32 N = LinePointsM.Num();
    OutSpeedMps.Reset();
    OutAccelMps2.Reset();
    if (N < 3 || AbsCurvatureInvM.Num() != N) return;

    const bool bUseGrades = (Grades != nullptr && Grades->Num() == N);
    const bool bUseVertCurv = (VerticalCurvInvM != nullptr && VerticalCurvInvM->Num() == N);
    const bool bUse3D = bUseGrades || bUseVertCurv;
    TArray<double> GradeRad;
    TArray<double> VertK;
    if (bUse3D)
    {
        GradeRad.SetNumZeroed(N);
        VertK.SetNumZeroed(N);
        for (int32 I = 0; I < N; ++I)
        {
            if (bUseGrades)
                GradeRad[I] = FMath::Clamp(FMath::Atan(FiniteOr((*Grades)[I], 0.)), -0.52, 0.52);
            if (bUseVertCurv)
                VertK[I] = FMath::Clamp(FiniteOr((*VerticalCurvInvM)[I], 0.), -0.02, 0.02);
        }
    }

    const double Mass = FMath::Max(100., FiniteOr(Env.MassKg, 1300.));
    const double G = FMath::Max(1., FiniteOr(Env.Gravity, 9.81));
    const double Rho = FMath::Max(.2, FiniteOr(Env.AirDensity, 1.225));
    const double Wb = FMath::Max(.5, FiniteOr(Env.WheelbaseM, 3.0));
    const double CgH = FMath::Clamp(FiniteOr(Env.CgHeightM, .45), .05, 1.5);
    const double LatUse = FMath::Clamp(FiniteOr(Config.LateralUse, .88), .20, 1.0);
    const double BrkUse = FMath::Clamp(FiniteOr(Config.BrakeUse, .92), .20, 1.0);
    const double DfUse = FMath::Clamp(FiniteOr(Config.DownforceUse, .85), 0., 1.2);
    const double ThrUse = FMath::Clamp(FiniteOr(Config.ThrottleGripUse, .90), .20, 1.0);
    const double TrailExp = FMath::Clamp(FiniteOr(Config.TrailBrakeExponent, .70), .35, 2.5);
    const double Deploy = FMath::Clamp(FiniteOr(Config.BrakeDeploy, 1.0), 0., 1.0);
    const double Ceiling = Config.MaxSpeedCapMps > 0.
        ? FMath::Min(MaxSpeedMps, Config.MaxSpeedCapMps)
        : MaxSpeedMps;
    const double EffectiveMax = FMath::Max(1., FiniteOr(Ceiling, 60.));

    FBrakeEnvelope CornerEnv = Env;
    CornerEnv.LateralUse = LatUse;
    CornerEnv.DownforceUse = DfUse;

    FBrakeEnvelope PeakLatEnv = Env;
    PeakLatEnv.LateralUse = 1.0;
    PeakLatEnv.DownforceUse = DfUse;

    // [Estimated] Axle-limited lateral ceiling for trail-braking friction ellipse.
    // Prevents High-tier backward braking from overestimating combined braking at peak lateral G
    // while keeping Medium/Low braking zones crisp and physically realistic.
    FBrakeEnvelope BrakeLatEnv = Env;
    BrakeLatEnv.LateralUse = FMath::Clamp(FMath::Max(LatUse * 1.04, 0.94), 0.90, 0.96);
    BrakeLatEnv.DownforceUse = DfUse;

    FBrakeEnvelope BrakeEnv = Env;
    BrakeEnv.BrakeUse = BrkUse;
    BrakeEnv.DownforceUse = DfUse;

    TArray<double> SegLen;
    SegLen.SetNum(N);
    for (int32 I = 0; I < N; ++I)
        SegLen[I] = FMath::Max(1.e-3, (LinePointsM[(I + 1) % N] - LinePointsM[I]).Size());

    OutSpeedMps.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const double K = FMath::Max(0., FiniteOr(AbsCurvatureInvM[I], 0.));
        if (K < 1.e-5)
            OutSpeedMps[I] = EffectiveMax;
        else if (!bUse3D)
            OutSpeedMps[I] = FMath::Min(EffectiveMax, CornerSpeedMps(CornerEnv, 1. / K));
        else
        {
            double V = FMath::Min(EffectiveMax, CornerSpeedMps(CornerEnv, 1. / K));
            const double CosSlope = FMath::Cos(GradeRad[I]);
            const double Vk = VertK[I];
            for (int32 It = 0; It < 4; ++It)
            {
                const double LoadScale = FMath::Clamp(CosSlope + (V * V * Vk) / G, 0.25, 2.2);
                FBrakeEnvelope LocalEnv = CornerEnv;
                LocalEnv.Gravity = G * LoadScale;
                V = FMath::Min(EffectiveMax, CornerSpeedMps(LocalEnv, 1. / K));
            }
            OutSpeedMps[I] = V;
        }
    }

    auto BrakeAccelAt = [&](double V, double K, double SlopeRad) -> double
    {
        const double GradDeg = bUse3D ? FMath::RadiansToDegrees(SlopeRad) : 0.;
        const FDecelBreakdown D = DecelAtSpeed(BrakeEnv, V, Deploy, 1., GradDeg);
        const double AeroRollN = D.DragN + FMath::Max(0., Env.Crr) * (D.FrontLoadN + D.RearLoadN);
        const double TireBrakeN = FMath::Max(0., D.TotalN - AeroRollN);
        const double BrakeLatMps2 = FMath::Max(.5, LateralAccelG(BrakeLatEnv, V, 1.0) * G);
        const double RLat = FMath::Clamp((V * V * K) / BrakeLatMps2, 0., 1.);
        const double LongShare = FMath::Pow(FMath::Max(0., 1. - RLat * RLat), TrailExp);
        const double GradeAccel = bUse3D ? (G * FMath::Sin(SlopeRad)) : 0.;
        return FMath::Max(0.2, (TireBrakeN * LongShare + AeroRollN) / Mass + GradeAccel);
    };

    const double DriveMuEff = (Env.DriveMu > 0.) ? Env.DriveMu : Env.Mu;
    const double RearAeroShare = 1. - FMath::Clamp(FiniteOr(Env.FrontAeroBalance, .44), .2, .8);
    const double DrivenFrac = FMath::Clamp(FiniteOr(Env.DrivenGripFraction, 1.0), .1, 1.0);
    const bool bAllWheelDrive = DrivenFrac >= .99;

    auto DriveAccelAt = [&](double V, double K, double SlopeRad) -> double
    {
        const double Q = .5 * Rho * V * V;
        const double DownUsed = Q * FMath::Max(0., Env.BaseClA) * DfUse;
        const double PeakLatMps2 = FMath::Max(.5, LateralAccelG(PeakLatEnv, V, 1.0) * G);
        const double RLat = FMath::Clamp((V * V * K) / PeakLatMps2, 0., 1.);
        const double Share = FMath::Sqrt(FMath::Max(0., 1. - RLat * RLat));
        const double RawDriveN = FMath::Max(0., DriveForceN(V));
        const double ResN = FMath::Max(0., ResistanceN(V));

        double TractionCapN = 0.;
        if (bAllWheelDrive)
        {
            const double TotalLoadN = Mass * G + DownUsed;
            const double MuEff = DriveMuEff * LoadMu(TotalLoadN * .25, Env) * ThrUse;
            TractionCapN = TotalLoadN * MuEff * Share;
        }
        else
        {
            // Rear-driven axle: static rear weight + rear aero downforce + dynamic acceleration squat,
            // evaluated against the staggered rear tire load reference (e.g. GT3 325/705-18 RearLoadRefN).
            const double RearRefN = (Env.RearLoadRefN > 1.) ? Env.RearLoadRefN : Env.LoadRefN;
            const double BaseRearN = Mass * G * DrivenFrac + RearAeroShare * DownUsed;
            double Ax = 0.;
            for (int32 It = 0; It < 2; ++It)
            {
                const double SquatN = FMath::Clamp(Mass * FMath::Max(0., Ax) * CgH / Wb, 0., Mass * G * .22);
                const double RearN = BaseRearN + SquatN;
                const double MuEff = DriveMuEff * LoadMuWithRef(RearN * .5, RearRefN, Env) * ThrUse;
                TractionCapN = RearN * MuEff * Share;
                Ax = (FMath::Min(RawDriveN, TractionCapN) - ResN) / Mass;
            }
        }
        const double GradeResist = bUse3D ? (G * FMath::Sin(SlopeRad)) : 0.;
        return (FMath::Min(RawDriveN, TractionCapN) - ResN) / Mass - GradeResist;
    };

    // Backward braking pass (2 laps to propagate across start/finish seam).
    for (int32 J = 0; J < 2 * N; ++J)
    {
        const int32 I = N - 1 - (J % N);
        const int32 Prev = (I + N - 1) % N;
        const double Ds = SegLen[Prev];
        const double V = OutSpeedMps[I];
        const double KI = AbsCurvatureInvM[I];
        const double KPrev = AbsCurvatureInvM[Prev];
        const double SI = bUse3D ? GradeRad[I] : 0.;
        const double SPrev = bUse3D ? GradeRad[Prev] : 0.;
        const double A0 = BrakeAccelAt(V, KI, SI);
        const double VEst = FMath::Sqrt(FMath::Max(0., V * V + 2. * Ds * A0));
        const double AMid = BrakeAccelAt(.5 * (V + VEst), .5 * (KI + KPrev), .5 * (SI + SPrev));
        const double VNext = FMath::Sqrt(FMath::Max(0., V * V + 2. * Ds * AMid));
        OutSpeedMps[Prev] = FMath::Min(OutSpeedMps[Prev], VNext);
    }

    // Forward acceleration pass (2 laps to propagate across start/finish seam).
    for (int32 J = 0; J < 2 * N; ++J)
    {
        const int32 I = J % N;
        const int32 Next = (I + 1) % N;
        const double Ds = SegLen[I];
        const double V = OutSpeedMps[I];
        const double KI = AbsCurvatureInvM[I];
        const double KNext = AbsCurvatureInvM[Next];
        const double SI = bUse3D ? GradeRad[I] : 0.;
        const double SNext = bUse3D ? GradeRad[Next] : 0.;
        const double A0 = DriveAccelAt(V, KI, SI);
        const double VEst = FMath::Sqrt(FMath::Max(0., V * V + 2. * Ds * A0));
        const double AMid = DriveAccelAt(.5 * (V + VEst), .5 * (KI + KNext), .5 * (SI + SNext));
        const double VNext = FMath::Sqrt(FMath::Max(0., V * V + 2. * Ds * AMid));
        OutSpeedMps[Next] = FMath::Min(OutSpeedMps[Next], VNext);
    }

    OutAccelMps2.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const int32 Next = (I + 1) % N;
        OutAccelMps2[I] = (OutSpeedMps[Next] * OutSpeedMps[Next] - OutSpeedMps[I] * OutSpeedMps[I]) / (2. * SegLen[I]);
    }
}

FRouteBrakePlan BuildRouteBrakePlan(const TArray<FVector2D>& CenterPointsM,
    const TArray<double>& CenterStationsM, const TArray<double>& HalfWidthsM,
    const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
    const FBrakeEnvelope& Env, const FRacingLineConfig& LineCfg, const FSpeedProfileConfig& SpeedCfg,
    TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
    double MaxSpeedMps, const TArray<double>* Grades, const TArray<double>* VerticalCurvInvM)
{
    FRouteBrakePlan Plan;
    const int32 N = CenterPointsM.Num();
    if (N < 3 || CenterStationsM.Num() < N) return Plan;

    TArray<FVector2D> LinePts;
    TArray<double> Offsets, SignedCurv;
    SolveOutInOutLine(CenterPointsM, HalfWidthsM, LeftKerbBonusM, RightKerbBonusM, LineCfg,
        LinePts, Offsets, SignedCurv);
    if (LinePts.Num() != N) return Plan;

    TArray<double> AbsCurv;
    AbsCurv.SetNum(N);
    for (int32 I = 0; I < N; ++I) AbsCurv[I] = FMath::Abs(SignedCurv[I]);

    TArray<double> Speeds, Accels;
    SolveSpeedProfile(LinePts, AbsCurv, Env, SpeedCfg, DriveForceN, ResistanceN, MaxSpeedMps, Speeds, Accels,
        Grades, VerticalCurvInvM);
    if (Speeds.Num() != N) return Plan;

    Plan.Envelope = Env;
    Plan.SpeedConfig = SpeedCfg;
    Plan.Samples.SetNum(N);
    double LineAlong = 0.;
    for (int32 I = 0; I < N; ++I)
    {
        FRouteSample& S = Plan.Samples[I];
        S.PointM = LinePts[I];
        S.LineStationM = LineAlong;
        S.CenterStationM = CenterStationsM[I];
        S.LateralOffsetM = Offsets[I];
        S.SignedCurvatureInvM = SignedCurv[I];
        S.CurvatureInvM = AbsCurv[I];
        S.Grade = (Grades && Grades->IsValidIndex(I)) ? (*Grades)[I] : 0.;
        S.VerticalCurvInvM = (VerticalCurvInvM && VerticalCurvInvM->IsValidIndex(I)) ? (*VerticalCurvInvM)[I] : 0.;
        S.TargetSpeedMps = Speeds[I];
        S.PlannedAccelMps2 = Accels[I];
        S.bBrakingZone = Accels[I] <= SpeedCfg.BrakingAccelThresholdMps2;
        LineAlong += (LinePts[(I + 1) % N] - LinePts[I]).Size();
    }
    Plan.TotalLineLengthM = LineAlong;
    Plan.CenterlineLengthM = (CenterStationsM.Num() > N)
        ? CenterStationsM[N]
        : (CenterStationsM[N - 1] + (CenterPointsM[0] - CenterPointsM[N - 1]).Size());
    return Plan;
}

FBrakeCueQuery EvaluateRouteBrakeCue(const FRouteBrakePlan& Plan, double CenterStationM,
    double OffsetM, double SpeedMps, double CurrentAccelMps2, double ReactionTimeS,
    double LiveGripScale, double CueLateralUse, double CueBrakeUse,
    const TArray<FBendWindow>& Bends, int32 PreviousTurn)
{
    FBrakeCueQuery Out;
    if (!Plan.IsValid() || SpeedMps < 3. || Bends.IsEmpty()) return Out;

    const double Len = Plan.CenterlineLengthM;
    const double Station = FMath::Fmod(FMath::Fmod(CenterStationM, Len) + Len, Len);
    const double ReactS = FMath::Max(0., FiniteOr(ReactionTimeS, 0.25));
    const double Approach = SpeedMps + ReactS * FMath::Max(0., FiniteOr(CurrentAccelMps2, 0.));
    const double GripScale = FMath::Clamp(FiniteOr(LiveGripScale, 1.0), .35, 1.25);

    FBrakeEnvelope CueEnv = Plan.Envelope;
    CueEnv.Mu = FMath::Clamp(Plan.Envelope.Mu * GripScale, .35, 1.85);
    CueEnv.LateralUse = FMath::Clamp(FiniteOr(CueLateralUse, Plan.SpeedConfig.LateralUse), .30, 1.0);
    CueEnv.BrakeUse = FMath::Clamp(FiniteOr(CueBrakeUse, Plan.SpeedConfig.BrakeUse), .30, 1.0);
    CueEnv.DownforceUse = Plan.SpeedConfig.DownforceUse;
    CueEnv.ReactionTimeS = ReactS;

    // [Rationale] Trail-braking entry blend factor (0.25): aligns braking target
    // 25% into the entry-to-apex interval so human drivers finish heavy braking
    // by turn-in and trail-brake smoothly toward the High-tier AI apex.
    constexpr double CueTrailAnchorBlend = 0.25;

    const int32 N = Plan.Samples.Num();
    double BestScore = TNumericLimits<double>::Max();

    for (int32 Bi = 0; Bi < Bends.Num(); ++Bi)
    {
        const FBendWindow& B = Bends[Bi];
        // Locate the solved High-tier apex (minimum target speed sample) inside [EntryM, ExitM].
        int32 ApexIdx = INDEX_NONE;
        double MinSpeed = TNumericLimits<double>::Max();
        double PeakCurv = 0.;
        for (int32 I = 0; I < N; ++I)
        {
            const double Cs = Plan.Samples[I].CenterStationM;
            if (Cs >= B.EntryM && Cs <= B.ExitM)
            {
                if (Plan.Samples[I].TargetSpeedMps < MinSpeed)
                {
                    MinSpeed = Plan.Samples[I].TargetSpeedMps;
                    ApexIdx = I;
                }
                PeakCurv = FMath::Max(PeakCurv, Plan.Samples[I].CurvatureInvM);
            }
        }
        if (ApexIdx == INDEX_NONE) continue;

        const FRouteSample& Apex = Plan.Samples[ApexIdx];
        // Scan backward from apex past any constant-speed corner arc to locate
        // the High-tier AI's actual braking initiation station for this corner.
        int32 BrakeStartIdx = ApexIdx;
        bool bEnteredBraking = false;
        int32 NonBrakingRun = 0;
        const int32 MaxScan = FMath::Max(20, N / 4);
        const double EntryBackLimitM = FMath::Max(220., (Apex.CenterStationM - B.EntryM) + 180.);
        double ScannedM = 0.;
        for (int32 Back = 0; Back < MaxScan; ++Back)
        {
            const int32 Idx = (ApexIdx - Back + N) % N;
            const bool bHardBrk = Plan.Samples[Idx].bBrakingZone;
            const bool bAnyBrk = bHardBrk || Plan.Samples[Idx].PlannedAccelMps2 < -.5;
            if (bHardBrk) bEnteredBraking = true;
            if (bEnteredBraking && bAnyBrk)
            {
                BrakeStartIdx = Idx;
                NonBrakingRun = 0;
            }
            else if (bEnteredBraking)
            {
                if (++NonBrakingRun >= 4) break;
            }
            else
            {
                const int32 PrevIdx = (Idx - 1 + N) % N;
                ScannedM += (Plan.Samples[Idx].PointM - Plan.Samples[PrevIdx].PointM).Size();
                if (ScannedM > EntryBackLimitM) break;
            }
        }
        const double BrakeStartM = Plan.Samples[BrakeStartIdx].CenterStationM;

        // Effective radius on the solved out-in-out line, penalizing pinched inside entries.
        const double Sign = B.SignedAngleRad >= 0. ? 1. : -1.;
        const double LineRadiusM = 1. / FMath::Max(1.e-4, FMath::Max(Apex.CurvatureInvM, PeakCurv * .92));
        const double PinchedInsideM = FMath::Clamp((OffsetM - Apex.LateralOffsetM) * Sign, 0., 7.);
        const double EffRadiusM = FMath::Max(5., LineRadiusM - PinchedInsideM);

        // Compute target apex speed from the shared physics-coupled envelope on the solved line.
        const double GoalMps = CornerSpeedMps(CueEnv, EffRadiusM);
        const double AnchorM = FMath::Lerp(B.EntryM, Apex.CenterStationM, CueTrailAnchorBlend);
        const double AheadM = AnchorM - Station + (Station > B.ExitM ? Len : 0.);
        const double StopM = StopDistanceM(CueEnv, Approach, GoalMps, Plan.SpeedConfig.BrakeDeploy);
        const double Margin = FMath::Max(0., AheadM) - ReactionDistanceM(CueEnv, Approach, ReactS) - StopM;

        if (Margin > FMath::Max(90., 3. * SpeedMps)) continue;
        const bool bShouldBrake = (SpeedMps > GoalMps + .6) && (Margin <= 0. || PreviousTurn == Bi + 1);
        const double Score = bShouldBrake ? (FMath::Min(0., Margin) - 1000.) : FMath::Max(0., Margin);
        if (Score >= BestScore) continue;

        BestScore = Score;
        Out.Turn = Bi + 1;
        Out.bRight = B.SignedAngleRad > 0.;
        Out.bBrake = bShouldBrake;
        Out.TargetKph = GoalMps * 3.6;
        Out.MarginM = Margin;
        Out.BrakePointStationM = BrakeStartM;
        Out.ApexStationM = Apex.CenterStationM;
    }
    return Out;
}
}
