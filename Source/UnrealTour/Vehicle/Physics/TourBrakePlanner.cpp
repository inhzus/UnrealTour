#include "TourBrakePlanner.h"

namespace TourBrakePlanner
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double LoadMuWithRefAndSlope(double LoadPerWheel, double RefN, double Slope, const FBrakeEnvelope& Env)
{
    const double Ref = FMath::Max(1., FiniteOr(RefN, Constants::DefaultLoadRefN));
    return FMath::Clamp(1. - FMath::Max(0., Slope) * (LoadPerWheel / Ref - 1.),
        Env.LoadClampMin, Env.LoadClampMax);
}

double LoadMuWithRef(double LoadPerWheel, double RefN, const FBrakeEnvelope& Env)
{
    return LoadMuWithRefAndSlope(LoadPerWheel, RefN, Env.LoadSlope, Env);
}

double LoadMu(double LoadPerWheel, const FBrakeEnvelope& Env)
{
    return LoadMuWithRef(LoadPerWheel, Env.LoadRefN, Env);
}
}

FBrakeEnvelope FBrakeEnvelope::GT3Race()
{
    FBrakeEnvelope E;
    E.MassKg = Constants::DefaultMassKg;
    E.Mu = Constants::DefaultMu;
    E.LoadRefN = Constants::DefaultLoadRefN;
    E.LoadSlope = Constants::DefaultLoadSlope;
    E.LoadClampMin = Constants::DefaultLoadClampMin;
    E.LoadClampMax = Constants::DefaultLoadClampMax;
    E.BaseClA = Constants::DefaultBaseClA;
    E.BaseCdA = Constants::DefaultBaseCdA;
    E.BrakeDeltaClA = Constants::DefaultBrakeDeltaClA;
    E.BrakeDeltaCdA = Constants::DefaultBrakeDeltaCdA;
    E.BrakeFrontShare = Constants::DefaultBrakeFrontShare;
    E.Crr = Constants::DefaultCrr;
    E.CgHeightM = Constants::DefaultCgHeightM;
    E.WheelbaseM = Constants::DefaultWheelbaseM;
    E.StaticFrontShare = Constants::DefaultStaticFrontShare;
    E.BrakeTorqueFrontNm = Constants::DefaultBrakeTorqueFrontNm;
    E.BrakeTorqueRearNm = Constants::DefaultBrakeTorqueRearNm;
    E.BrakeUse = Constants::DefaultBrakeUse;
    E.LateralUse = Constants::DefaultLateralUse;
    E.DownforceUse = Constants::DefaultDownforceUse;
    E.ReactionTimeS = Constants::DefaultReactionTimeS;
    return E;
}

FBrakeEnvelope FBrakeEnvelope::RoadLegacy()
{
    FBrakeEnvelope E;
    E.MassKg = Constants::DefaultMassKg;
    E.Mu = Constants::RoadLegacyMu;
    E.LoadRefN = Constants::RoadLegacyLoadRefN;
    E.LoadSlope = Constants::RoadLegacyLoadSlope;
    E.LoadClampMin = Constants::RoadLegacyLoadClampMin;
    E.LoadClampMax = Constants::RoadLegacyLoadClampMax;
    E.BaseClA = Constants::DefaultBaseClA;
    E.BaseCdA = Constants::DefaultBaseCdA;
    E.BrakeDeltaClA = 0.;
    E.BrakeDeltaCdA = 0.;
    E.BrakeFrontShare = Constants::RoadLegacyBrakeFrontShare;
    E.Crr = Constants::DefaultCrr;
    E.CgHeightM = Constants::DefaultCgHeightM;
    E.WheelbaseM = Constants::DefaultWheelbaseM;
    E.StaticFrontShare = Constants::DefaultStaticFrontShare;
    E.BrakeTorqueFrontNm = Constants::RoadLegacyBrakeTorqueFrontNm;
    E.BrakeTorqueRearNm = Constants::RoadLegacyBrakeTorqueRearNm;
    E.BrakeUse = Constants::DefaultBrakeUse;
    E.LateralUse = Constants::DefaultLateralUse;
    E.DownforceUse = Constants::DefaultDownforceUse;
    E.ReactionTimeS = Constants::DefaultReactionTimeS;
    return E;
}

FDecelBreakdown DecelAtSpeed(const FBrakeEnvelope& Env, double SpeedMps,
    double BrakeDeploy, double SurfaceMuScale, double GradientDeg)
{
    FDecelBreakdown Out;
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    Out.SpeedMps = V;
    const double Mass = FMath::Max(Constants::MinMassKg, Env.MassKg);
    const double G = FMath::Max(1., Env.Gravity);
    const double Deploy = FMath::Clamp(FiniteOr(BrakeDeploy, 1.), 0., 1.);
    const double Surf = FMath::Clamp(FiniteOr(SurfaceMuScale, 1.),
        Constants::MinSurfaceMuScale, Constants::MaxSurfaceMuScale);
    const double Q = .5 * FMath::Max(Constants::MinAirDensityKgM3, Env.AirDensity) * V * V;
    const double Down = Q * (FMath::Max(0., Env.BaseClA) + FMath::Max(0., Env.BrakeDeltaClA) * Deploy);
    const double DownUsed = Down * FMath::Clamp(Env.DownforceUse, 0., Constants::MaxDownforceUse);
    const double Drag = Q * (FMath::Max(0., Env.BaseCdA) + FMath::Max(0., Env.BrakeDeltaCdA) * Deploy);
    const double Share = FMath::Clamp(Env.BrakeFrontShare, Constants::MinAeroShare, Constants::MaxAeroShare);
    const double StaticW = Mass * G;
    const double Wb = FMath::Max(Constants::MinWheelbaseM, Env.WheelbaseM);
    const double H = FMath::Clamp(Env.CgHeightM, Constants::MinCgHeightM, Constants::MaxCgHeightM);
    const double MuBase = (Env.BrakeMu > Constants::MinMuFloor) ? Env.BrakeMu : Env.Mu;
    const double Mu = FMath::Max(Constants::MinMuFloor, MuBase * Surf);
    const double FrontSlope = (Env.BrakeLoadSlopeFront >= 0.) ? Env.BrakeLoadSlopeFront : Env.LoadSlope;
    const double RearSlope = (Env.BrakeLoadSlopeRear >= 0.) ? Env.BrakeLoadSlopeRear : Env.LoadSlope;
    // [Derived] Speed-coupled sustained ABS modulation efficiency (1.0 when unset on synthetic envelopes).
    const double AbsSpeedFrac = FMath::Clamp(V / Constants::AbsRefSpeedMps, 0.0, 1.0);
    const double AbsEff = FMath::Clamp(FiniteOr(Env.AbsEfficiency, 1.0), Constants::MinAbsEfficiency, 1.0)
        * (1.0 - FMath::Clamp(FiniteOr(Env.AbsHighSpeedSlipLoss, 0.0), 0.0, Constants::MaxAbsHighSpeedSlipLoss) * AbsSpeedFrac);
    const double WheelR = FMath::Max(Constants::MinWheelRadiusM, FiniteOr(Env.WheelRadiusM, Constants::DefaultWheelRadiusM));
    const double TorqueFrontN = 2. * FMath::Max(0., Env.BrakeTorqueFrontNm) / WheelR;
    const double TorqueRearN = 2. * FMath::Max(0., Env.BrakeTorqueRearNm) / WheelR;
    const double FrontRefN = (Env.FrontLoadRefN > 1.) ? Env.FrontLoadRefN : Env.LoadRefN;
    const double RearRefN = (Env.RearLoadRefN > 1.) ? Env.RearLoadRefN : Env.LoadRefN;
    const double Grade = G * FMath::Sin(FMath::DegreesToRadians(
        FMath::Clamp(FiniteOr(GradientDeg, 0.), -Constants::MaxGradientDeg, Constants::MaxGradientDeg)));
    double A = Constants::DecelInitGuessMps2;
    double ForceDecelMps2 = Constants::DecelInitGuessMps2;
    for (int32 It = 0; It < 12; ++It)
    {
        // Exact road-frame pitch weight transfer driven by tire+aero longitudinal braking force (Neutral/Mass),
        // properly capturing higher front overload & rear unloading during steep downhill braking.
        const double Transfer = Mass * ForceDecelMps2 * H / Wb;
        const double Nf = FMath::Max(1., StaticW * Env.StaticFrontShare + Share * DownUsed + Transfer);
        const double Nr = FMath::Max(1., StaticW * (1. - Env.StaticFrontShare) + (1. - Share) * DownUsed - Transfer);
        const double Ff = FMath::Min(Nf * Mu * LoadMuWithRefAndSlope(Nf * .5, FrontRefN, FrontSlope, Env), TorqueFrontN);
        const double Fr = FMath::Min(Nr * Mu * LoadMuWithRefAndSlope(Nr * .5, RearRefN, RearSlope, Env), TorqueRearN);
        Out.FrontLoadN = Nf;
        Out.RearLoadN = Nr;
        Out.FrontTireN = Ff;
        Out.RearTireN = Fr;
        Out.TorqueLimitN = TorqueFrontN + TorqueRearN;
        const double Neutral = FMath::Max(0., Env.BrakeUse) * AbsEff * (Ff + Fr) + Drag +
            FMath::Max(0., Env.Crr) * (Nf + Nr);
        ForceDecelMps2 = Neutral / Mass;
        A = ForceDecelMps2 + Grade;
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
    const double Mass = FMath::Max(Constants::MinMassKg, Env.MassKg);
    const double G = FMath::Max(1., Env.Gravity);
    const double Q = .5 * FMath::Max(Constants::MinAirDensityKgM3, Env.AirDensity) * V * V;
    const double Down = Q * FMath::Max(0., Env.BaseClA) * FMath::Clamp(Env.DownforceUse, 0., Constants::MaxDownforceUse);
    const double N = Mass * G + Down;
    const double FzAvg = N * Constants::QuarterLoadFactor;
    const double Use = FMath::Clamp(Env.LateralUse, 0., 1.) *
        FMath::Clamp(FiniteOr(LateralUseScale, 1.), Constants::MinLateralUseScale, Constants::MaxLateralUseScale);
    // Lateral acceleration in g is effective friction times total normal load
    // divided by static weight: a_y / g = mu_eff * (m*g + F_down) / (m*g),
    // coupled with outer/inner lateral load-transfer tire load sensitivity (axle-weighted
    // staggered tire reference load) and physical body-roll outward camber loss so
    // Drive(), SolveDisplacedArcBraking(), and SolveSpeedProfile() share one consistent envelope.
    const double BaseG = (Env.Mu * LoadMu(FzAvg, Env) * Use) * (N / (Mass * G));
    const double HalfT = FMath::Max(Constants::MinHalfTrackM, FiniteOr(Env.HalfTrackM, Constants::DefaultHalfTrackM));
    const double CgH = FMath::Clamp(FiniteOr(Env.CgHeightM, Constants::DefaultCgHeightM),
        Constants::MinCgHeightM, Constants::MaxCgHeightM);
    const double RollStiffKPhi = FMath::Max(0.0, FiniteOr(Env.RollStiffnessNmPerRad, 0.0));
    const double StaticCamberRad = FMath::Clamp(FiniteOr(Env.StaticCamberAvgRad, 0.0),
        -Constants::MaxStaticCamberRad, Constants::MaxStaticCamberRad);
    if (Env.LoadSlope <= Constants::LoadSlopeActiveEps && RollStiffKPhi <= Constants::RollStiffActiveFloorNmPerRad)
        return BaseG;

    // [Physical] Axle-weighted tire reference load (accounts for staggered GT3 305/325 tires).
    const double FrontRef = (Env.FrontLoadRefN > 1.) ? Env.FrontLoadRefN : Env.LoadRefN;
    const double RearRef = (Env.RearLoadRefN > 1.) ? Env.RearLoadRefN : Env.LoadRefN;
    const double FrontShare = FMath::Clamp(FiniteOr(Env.StaticFrontShare, Constants::FallbackFrontShare),
        Constants::MinAeroShare, Constants::MaxAeroShare);
    const double MeanRefN = FrontShare * FrontRef + (1.0 - FrontShare) * RearRef;

    double AyG = BaseG;
    for (int32 It = 0; It < 3; ++It)
    {
        const double AyMps2 = AyG * G;
        const double LatTransferW = FMath::Clamp(
            Mass * AyMps2 * CgH / (Constants::LatTransferAxleDenom * HalfT),
            0.0, FzAvg * Constants::MaxLatTransferFrac);
        const double FzOut = FzAvg + LatTransferW;
        const double FzIn = FMath::Max(1.0, FzAvg - LatTransferW);
        const double EffWheelMuFactor = (FzOut * LoadMuWithRef(FzOut, MeanRefN, Env) + FzIn * LoadMuWithRef(FzIn, MeanRefN, Env))
            / FMath::Max(1.0, 2.0 * FzAvg);

        double EtaRollCamber = 1.0;
        if (RollStiffKPhi > Constants::RollStiffActiveFloorNmPerRad)
        {
            const double BodyRollRad = FMath::Clamp((Mass * AyMps2 * CgH) / RollStiffKPhi, 0.0, Constants::MaxBodyRollRad);
            const double OutwardCamberRad = FMath::Max(0.0, StaticCamberRad + BodyRollRad);
            if (OutwardCamberRad > Constants::OutwardCamberActiveEps)
            {
                constexpr double TireCamberThrustCoeff = 0.75; // [Physical] matches TourTire::FParams::CamberStiffness
                constexpr double TireCamberLossCoeff = 0.18;   // [Physical] matches TourTire::FParams::CamberGripLoss
                constexpr double TireCamberRefRad = 0.12;      // [Physical] matches TourTire::FParams::CamberRefRad
                const double CamberRatio = FMath::Min(OutwardCamberRad / TireCamberRefRad, Constants::MaxCamberRatio);
                const double RollLoss = TireCamberThrustCoeff * FMath::Sin(OutwardCamberRad)
                    + TireCamberLossCoeff * CamberRatio * CamberRatio;
                EtaRollCamber = FMath::Clamp(1.0 - RollLoss, Constants::MinRollCamberScale, 1.0);
            }
        }
        AyG = (Env.Mu * EffWheelMuFactor * EtaRollCamber * Use) * (N / (Mass * G));
    }
    return AyG;
}

double CornerSpeedMps(const FBrakeEnvelope& Env, double RadiusM, double LateralUseScale)
{
    const double Radius = FMath::Max(Constants::MinWheelbaseM, FiniteOr(RadiusM, Constants::FallbackCornerRadiusM));
    const double Mass = FMath::Max(Constants::MinMassKg, Env.MassKg);
    const double G = FMath::Max(1., Env.Gravity);
    const double Rho = FMath::Max(Constants::MinAirDensityKgM3, Env.AirDensity);
    const double ClA = FMath::Max(0., Env.BaseClA) * FMath::Clamp(Env.DownforceUse, 0., Constants::MaxDownforceUse);
    const double Use = FMath::Clamp(Env.LateralUse, 0., 1.) *
        FMath::Clamp(FiniteOr(LateralUseScale, 1.), Constants::MinLateralUseScale, Constants::MaxLateralUseScale);
    constexpr double MaxFlatOutMps = 100.; // 360 km/h ceiling when downforce exceeds centrifugal demand
    double V = FMath::Min(MaxFlatOutMps, FMath::Sqrt(FMath::Max(Constants::MinCornerLatAccelMps2, Env.Mu * Use * G) * Radius));
    for (int32 It = 0; It < 10; ++It)
    {
        const double Q = .5 * Rho * V * V;
        const double N = Mass * G + Q * ClA;
        const double MuEff = FMath::Max(Constants::MinMuFloor, Env.Mu * LoadMu(N * Constants::QuarterLoadFactor, Env) * Use);
        // Solve m*v^2/R = (m*g + 0.5*rho*ClA*v^2) * MuEff for v^2.
        const double Denom = Mass / Radius - .5 * Rho * ClA * MuEff;
        if (Denom <= Constants::CornerDenomEps) { V = MaxFlatOutMps; break; }
        V = FMath::Min(MaxFlatOutMps, FMath::Sqrt(FMath::Max(Constants::MinCornerLatAccelMps2, Mass * G * MuEff / Denom)));
    }
    return V;
}

double StopDistanceM(const FBrakeEnvelope& Env, double V0Mps, double V1Mps,
    double BrakeDeploy, double SurfaceMuScale, double GradientDeg)
{
    double V = FMath::Max(0., FiniteOr(V0Mps, 0.));
    const double End = FMath::Clamp(FiniteOr(V1Mps, 0.), 0., V);
    if (!(V > End)) return 0.;
    const double Dt = 1. / Constants::StopIntegrateHz;
    double X = 0.;
    for (int32 K = 0; K < 120 * 40 && V > End; ++K)
    {
        const FDecelBreakdown D = DecelAtSpeed(Env, V, BrakeDeploy, SurfaceMuScale, GradientDeg);
        const double A = FMath::Max(Constants::MinStopDecelMps2, D.DecelMps2);
        const double Drop = A * Dt;
        const bool bFinalStep = (V - Drop) <= End;
        const double StepDt = bFinalStep ? ((V - End) / A) : Dt;
        const double NewV = bFinalStep ? End : (V - Drop);
        X += .5 * (V + NewV) * StepDt;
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
    double Low = Corner, High = Constants::MaxSearchSpeedMps;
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
    const double Straight = FMath::Max(Constants::MinStraightLengthM,
        FiniteOr(StraightLengthM, Constants::FallbackStraightLengthM));
    const double V0 = Constants::LapDeltaRefEntrySpeedMps;
    const double Vc = Constants::LapDeltaRefCornerSpeedMps;
    const double OldStop = StopDistanceM(OldEnv, V0, Vc);
    const double NewStop = StopDistanceM(NewEnv, V0, Vc);
    const double OldThrottle = FMath::Max(1., Straight - OldStop);
    const double NewThrottle = FMath::Max(1., Straight - NewStop);
    const double SavedDistance = NewThrottle - OldThrottle;
    const double PerCorner = FMath::Clamp(
        double(FMath::Max(1, CornerCount)) * Constants::LapDeltaCornerWeight,
        Constants::LapDeltaMinCornerScale, 2.);
    return -FMath::Clamp(
        FMath::Max(0., SavedDistance) / Constants::LapDeltaSpeedNormMps * PerCorner,
        0., Constants::LapDeltaMaxSavedS);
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
    return Denom > Constants::BendDenomEps ? (2. * FVector2D::CrossProduct(A, B) / Denom) : 0.;
}

// Linearly interpolate a scalar field in FRouteBrakePlan by centerline station (wrapped).
template <typename Getter>
double SamplePlanByCenterStation(const FRouteBrakePlan& Plan, double CenterStationM, Getter Get)
{
    const int32 N = Plan.Samples.Num();
    if (N < 1 || Plan.CenterlineLengthM <= Constants::StationSpanEpsM) return 0.;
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
    const double Span = FMath::Max(Constants::StationSpanEpsM, S1 - S0);
    const double Alpha = FMath::Clamp((S - S0) / Span, 0., 1.);
    return FMath::Lerp(Get(Plan.Samples[Lo]), Get(Plan.Samples[Next]), Alpha);
}
// Track-agnostic cyclic banded SPD solver (half-bandwidth B <= 3, i.e. 7-diagonal matrix).
// Splits the N x N cyclic SPD system into a non-cyclic banded (N-B) x (N-B) block M11
// plus a tiny B x B Schur complement S = M22 - M12^T M11^-1 M12, solving in O(N * B^2).
struct FCyclicBandedSpdSolver
{
    static constexpr int32 MaxB = 3;
    int32 N = 0;
    int32 B = 0;
    int32 M = 0;
    TArray<double> LMat; // M * (B+1)
    TArray<double> M12;  // M * B
    TArray<double> Z;    // M * B
    double Ls[MaxB][MaxB] = {};

    void SolveM11InPlace(TArray<double>& Y) const
    {
        const int32 Stride = B + 1;
        for (int32 I = 0; I < M; ++I)
        {
            const double Yi = Y[I] / LMat[I * Stride];
            Y[I] = Yi;
            const int32 MaxD = FMath::Min(B, M - 1 - I);
            for (int32 D = 1; D <= MaxD; ++D)
                Y[I + D] -= LMat[I * Stride + D] * Yi;
        }
        for (int32 I = M - 1; I >= 0; --I)
        {
            double Val = Y[I];
            const int32 MaxD = FMath::Min(B, M - 1 - I);
            for (int32 D = 1; D <= MaxD; ++D)
                Val -= LMat[I * Stride + D] * Y[I + D];
            Y[I] = Val / LMat[I * Stride];
        }
    }

    bool Factor(const TArray<double> (&Bands)[MaxB + 1], int32 InN, int32 InB)
    {
        N = InN;
        B = FMath::Clamp(InB, 1, MaxB);
        if (N <= 2 * B + 1) return false;
        M = N - B;
        const int32 Stride = B + 1;
        LMat.SetNumZeroed(M * Stride);

        for (int32 I = 0; I < M; ++I)
        {
            const int32 MaxD = FMath::Min(B, M - 1 - I);
            for (int32 D = 0; D <= MaxD; ++D)
            {
                double Sum = Bands[D][I];
                const int32 KStart = FMath::Max(0, I + D - B);
                for (int32 K = KStart; K < I; ++K)
                    Sum -= LMat[K * Stride + (I - K)] * LMat[K * Stride + (I + D - K)];
                if (D == 0)
                    LMat[I * Stride] = FMath::Sqrt(FMath::Max(Constants::SpdCholeskyFloor, Sum));
                else
                    LMat[I * Stride + D] = Sum / LMat[I * Stride];
            }
        }

        M12.SetNumZeroed(M * B);
        for (int32 J = 0; J < B; ++J)
        {
            const int32 ColIdx = M + J;
            for (int32 I = 0; I < M; ++I)
            {
                const int32 D1 = (ColIdx - I + N) % N;
                const int32 D2 = (I - ColIdx + N) % N;
                if (D1 <= B) M12[I * B + J] = Bands[D1][I];
                else if (D2 <= B) M12[I * B + J] = Bands[D2][ColIdx];
            }
        }

        Z.SetNumZeroed(M * B);
        TArray<double> Col;
        Col.SetNumUninitialized(M);
        for (int32 J = 0; J < B; ++J)
        {
            for (int32 I = 0; I < M; ++I) Col[I] = M12[I * B + J];
            SolveM11InPlace(Col);
            for (int32 I = 0; I < M; ++I) Z[I * B + J] = Col[I];
        }

        double S[MaxB][MaxB] = {};
        for (int32 R = 0; R < B; ++R)
        {
            for (int32 C = R; C < B; ++C)
            {
                const int32 D = C - R;
                double Val = (D <= B) ? Bands[D][M + R] : 0.;
                for (int32 I = 0; I < M; ++I)
                    Val -= M12[I * B + R] * Z[I * B + C];
                S[R][C] = Val;
                S[C][R] = Val;
            }
        }

        for (int32 R = 0; R < B; ++R)
        {
            for (int32 C = R; C < B; ++C)
            {
                double Val = S[R][C];
                for (int32 K = 0; K < R; ++K) Val -= Ls[R][K] * Ls[C][K];
                if (R == C)
                    Ls[R][R] = FMath::Sqrt(FMath::Max(Constants::SpdCholeskyFloor, Val));
                else
                    Ls[C][R] = Val / Ls[R][R];
            }
        }
        return true;
    }

    void Solve(const TArray<double>& Rhs, TArray<double>& OutX) const
    {
        OutX.SetNumUninitialized(N);
        TArray<double> Y1;
        Y1.SetNumUninitialized(M);
        for (int32 I = 0; I < M; ++I) Y1[I] = Rhs[I];
        SolveM11InPlace(Y1);

        double R2[MaxB] = {};
        for (int32 J = 0; J < B; ++J)
        {
            double Dot = 0.;
            for (int32 I = 0; I < M; ++I) Dot += M12[I * B + J] * Y1[I];
            R2[J] = Rhs[M + J] - Dot;
        }
        double Z2[MaxB] = {};
        for (int32 R = 0; R < B; ++R)
        {
            double Val = R2[R];
            for (int32 K = 0; K < R; ++K) Val -= Ls[R][K] * Z2[K];
            Z2[R] = Val / Ls[R][R];
        }
        double X2[MaxB] = {};
        for (int32 R = B - 1; R >= 0; --R)
        {
            double Val = Z2[R];
            for (int32 K = R + 1; K < B; ++K) Val -= Ls[K][R] * X2[K];
            X2[R] = Val / Ls[R][R];
        }
        for (int32 I = 0; I < M; ++I)
        {
            double Corr = 0.;
            for (int32 J = 0; J < B; ++J) Corr += Z[I * B + J] * X2[J];
            OutX[I] = Y1[I] - Corr;
        }
        for (int32 J = 0; J < B; ++J) OutX[M + J] = X2[J];
    }
};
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

double FRouteBrakePlan::GradeAtCenterStationM(double CenterStationM) const
{
    return SamplePlanByCenterStation(*this, CenterStationM, [](const FRouteSample& S) { return S.Grade; });
}

void SolveOutInOutLine(const TArray<FVector2D>& CenterPointsM, const TArray<double>& HalfWidthsM,
    const TArray<double>& LeftKerbBonusM, const TArray<double>& RightKerbBonusM,
    const FRacingLineConfig& Config, TArray<FVector2D>& OutLinePointsM,
    TArray<double>& OutOffsetsM, TArray<double>& OutSignedCurvatureInvM,
    const TArray<double>* LeftExitKerbBonusM,
    const TArray<double>* RightExitKerbBonusM,
    FPdasConvergenceStats* OutConvergenceStats)
{
    const int32 N = CenterPointsM.Num();
    OutLinePointsM.Reset();
    OutOffsetsM.Reset();
    OutSignedCurvatureInvM.Reset();
    if (OutConvergenceStats) *OutConvergenceStats = FPdasConvergenceStats{};
    if (N < 3) return;

    double CenterLengthM = 0.;
    for (int32 I = 0; I < N; ++I)
        CenterLengthM += (CenterPointsM[(I + 1) % N] - CenterPointsM[I]).Size();
    const double AvgSpacingM = FMath::Max(Constants::MinAvgSpacingM, CenterLengthM / N);

    const double HalfWidth = FMath::Max(0., FiniteOr(Config.VehicleHalfWidthM, 1.0));
    const double EdgeMargin = FMath::Max(0., FiniteOr(Config.EdgeMarginM, RacingLineCalibration::MediumEdgeMarginM));
    const double MaxOffset = FMath::Max(0., FiniteOr(Config.MaxOffsetM, RacingLineCalibration::TrackAdaptiveMaxOffsetGuardM));
    const double ApexKerbAllow = FMath::Max(0., FiniteOr(Config.ApexKerbAllowanceM, 0.0));
    const double ExitKerbAllow = FMath::Max(0., FiniteOr(Config.ExitKerbAllowanceM, 0.0));
    const double ExitWeight = FMath::Max(0., FiniteOr(Config.ExitCurvatureWeight, RacingLineCalibration::MediumExitCurvatureWeight));
    const double Blend = FMath::Clamp(FiniteOr(Config.CorridorBlend, 1.0), 0., 1.);
    const double LamDk = FMath::Max(0., FiniteOr(Config.CurvatureRateWeight, RacingLineCalibration::MediumCurvatureRateWeight));
    const double IrlsPower = FMath::Clamp(
        FiniteOr(Config.PeakCurvatureWeightPower, Constants::DefaultPeakCurvWeightPower),
        0., Constants::MaxIrlsPower);
    const double TargetKnotSpacingM = FMath::Clamp(
        FiniteOr(Config.TargetKnotSpacingM, Constants::DefaultTargetKnotSpacingM),
        Constants::MinKnotSpacingM, Constants::MaxKnotSpacingM);
    const int32 SqpPasses = FMath::Clamp(Config.QpOuterIterations, 1, 8);
    const int32 PdasMaxIters = FMath::Clamp(Config.ActiveSetMaxIterations, 4, RacingLineCalibration::PdasInternalMaxIterationsCap);

    // Per-sample legal lateral bounds [-FineLeftBound, +FineRightBound] (metres).
    // On non-kerb asphalt, HardAsphaltMinMarginM = 0.18 m guarantees dry-asphalt clearance.
    // On tight hairpin/chicane apices (|K_center| > 0.044 m^-1, R < ~22.7 m where wheelbase
    // sagitta sweeps the inside rear wheel across stepped inner kerb lips), add a smooth geometric
    // inner asphalt margin (+0.28 m ramped over [0.044, 0.052] m^-1) so stepped inner kerb lips
    // never unload an inside wheel for 1 frame (general geometric rule, zero track hardcoding!).
    // Default AI tiers keep ApexKerbAllowanceM = ExitKerbAllowanceM = 0.00 m (zero kerb riding);
    // future aggressive AI archetypes cleanly opt in via ApexKerbAllowanceM > 0 / ExitKerbAllowanceM > 0.
    constexpr double HardAsphaltMinMarginM = RacingLineCalibration::DefaultHardAsphaltMinMarginM;
    constexpr double TightApexCurvStartInvM = 0.044;
    constexpr double TightApexCurvFullInvM = 0.052;
    constexpr double TightApexExtraInnerMarginM = 0.28;
    const int32 TightCurvSpan = FMath::Clamp(FMath::RoundToInt(Constants::TightCurvStencilLengthM / AvgSpacingM), 1, FMath::Max(1, FMath::Min(8, N / 12)));
    const int32 TightWinHalf = FMath::Clamp(FMath::RoundToInt(Constants::TightCurvWindowHalfM / AvgSpacingM), 1, FMath::Max(1, FMath::Min(10, N / 16)));
    TArray<double> CenterSignedK;
    CenterSignedK.SetNum(N);
    for (int32 I = 0; I < N; ++I)
        CenterSignedK[I] = SignedBendM(CenterPointsM, I, TightCurvSpan);

    TArray<double> FineLeftBound, FineRightBound;
    FineLeftBound.SetNum(N);
    FineRightBound.SetNum(N);
    double MaxAnyBound = 0.;
    for (int32 I = 0; I < N; ++I)
    {
        const double W0 = HalfWidthsM.IsValidIndex(I) ? HalfWidthsM[I] : Constants::DefaultTrackHalfWidthM;
        const double WPrev = HalfWidthsM.IsValidIndex((I + N - 1) % N) ? HalfWidthsM[(I + N - 1) % N] : W0;
        const double Width = FMath::Min(W0, WPrev);
        // Peak signed curvature inside +/-8 m window determines tight-apex inner kerb-lip margin.
        double PeakPosK = 0.0;
        double PeakNegK = 0.0;
        for (int32 O = -TightWinHalf; O <= TightWinHalf; ++O)
        {
            const double Kc = CenterSignedK[(I + O + N) % N];
            if (Kc > PeakPosK) PeakPosK = Kc;
            if (-Kc > PeakNegK) PeakNegK = -Kc;
        }
        const double RightTightExtraM = TightApexExtraInnerMarginM
            * FMath::SmoothStep(TightApexCurvStartInvM, TightApexCurvFullInvM, PeakPosK);
        const double LeftTightExtraM = TightApexExtraInnerMarginM
            * FMath::SmoothStep(TightApexCurvStartInvM, TightApexCurvFullInvM, PeakNegK);

        const double LeftBaseBound = FMath::Max(0., Width - HalfWidth - (EdgeMargin + LeftTightExtraM));
        const double RightBaseBound = FMath::Max(0., Width - HalfWidth - (EdgeMargin + RightTightExtraM));
        const double LeftHardAsphaltBound = FMath::Max(0., Width - HalfWidth - (HardAsphaltMinMarginM + LeftTightExtraM));
        const double RightHardAsphaltBound = FMath::Max(0., Width - HalfWidth - (HardAsphaltMinMarginM + RightTightExtraM));
        const double LApex = LeftKerbBonusM.IsValidIndex(I) ? FMath::Clamp(LeftKerbBonusM[I], 0., 1.) : 0.;
        const double RApex = RightKerbBonusM.IsValidIndex(I) ? FMath::Clamp(RightKerbBonusM[I], 0., 1.) : 0.;
        const double LExit = (LeftExitKerbBonusM && LeftExitKerbBonusM->IsValidIndex(I))
            ? FMath::Clamp((*LeftExitKerbBonusM)[I], 0., 1.) : 0.;
        const double RExit = (RightExitKerbBonusM && RightExitKerbBonusM->IsValidIndex(I))
            ? FMath::Clamp((*RightExitKerbBonusM)[I], 0., 1.) : 0.;
        const double LKerbExt = FMath::Max(LApex * ApexKerbAllow, LExit * ExitKerbAllow);
        const double RKerbExt = FMath::Max(RApex * ApexKerbAllow, RExit * ExitKerbAllow);
        const double LeftCap = FMath::Min(LeftHardAsphaltBound + LKerbExt, MaxOffset);
        const double RightCap = FMath::Min(RightHardAsphaltBound + RKerbExt, MaxOffset);
        FineLeftBound[I] = FMath::Clamp(FMath::Min(LeftBaseBound + LKerbExt, LeftCap), 0., MaxOffset) * Blend;
        FineRightBound[I] = FMath::Clamp(FMath::Min(RightBaseBound + RKerbExt, RightCap), 0., MaxOffset) * Blend;
        MaxAnyBound = FMath::Max(MaxAnyBound, FMath::Max(FineLeftBound[I], FineRightBound[I]));
    }

    // Track-agnostic coarse knot discretization for the TUMFTM Minimum-Curvature QP.
    const int32 Stride = FMath::Max(1, FMath::RoundToInt(TargetKnotSpacingM / AvgSpacingM));
    const int32 K = (N >= 16) ? FMath::Clamp(N / Stride, 12, N) : N;
    const int32 HalfBand = (LamDk > Constants::CurvRateActiveEps) ? 3 : 2;

    TArray<double> AlphaFine;
    AlphaFine.Init(0., N);

    if (MaxAnyBound > Constants::MinActiveBoundM && K > 2 * HalfBand + 2)
    {
        TArray<int32> IdxMap;
        IdxMap.SetNum(K);
        TArray<FVector2D> CoarseC, CoarseNrm;
        CoarseC.SetNum(K);
        CoarseNrm.SetNum(K);
        TArray<double> Lb, Rb, WExit;
        Lb.SetNum(K);
        Rb.SetNum(K);
        WExit.SetNum(K);

        const int32 HalfWin = FMath::Max(0, Stride / 2);
        for (int32 I = 0; I < K; ++I)
        {
            const int32 Idx = FMath::RoundToInt(double(I) * N / K) % N;
            IdxMap[I] = Idx;
            CoarseC[I] = CenterPointsM[Idx];
            double MinL = FineLeftBound[Idx];
            double MinR = FineRightBound[Idx];
            for (int32 O = -HalfWin; O <= HalfWin; ++O)
            {
                const int32 J = (Idx + O + N) % N;
                MinL = FMath::Min(MinL, FineLeftBound[J]);
                MinR = FMath::Min(MinR, FineRightBound[J]);
            }
            Lb[I] = -MinL;
            Rb[I] = MinR;
        }
        for (int32 I = 0; I < K; ++I)
        {
            const FVector2D Tang = (CoarseC[(I + 1) % K] - CoarseC[(I + K - 1) % K]).GetSafeNormal();
            CoarseNrm[I] = RightNormal(Tang);
        }

        const double CoarseSpacingM = FMath::Max(1., CenterLengthM / K);
        const int32 OpenLook = FMath::Clamp(FMath::RoundToInt(Constants::ExitOpenLookM / CoarseSpacingM), 1, FMath::Max(1, K / 6));
        const int32 OpenSpan = FMath::Clamp(OpenLook / 2, 1, FMath::Max(1, K / 12));
        for (int32 I = 0; I < K; ++I)
        {
            const double Opening = FMath::Abs(SignedBendM(CoarseC, (I + K - OpenLook) % K, OpenSpan))
                - FMath::Abs(SignedBendM(CoarseC, (I + OpenLook) % K, OpenSpan));
            WExit[I] = 1. + ExitWeight * FMath::Clamp(Opening / Constants::ExitOpenCurvScaleInvM, 0., 1.);
        }

        TArray<double> Alpha;
        Alpha.Init(0., K);
        TArray<FVector2D> R;
        R.SetNum(K);
        TArray<double> K0, HBar, HpArr, WIrls;
        K0.SetNum(K);
        HBar.SetNum(K);
        HpArr.SetNum(K);
        WIrls.SetNum(K);
        TArray<double> Jm, J0, Jp;
        Jm.SetNum(K);
        J0.SetNum(K);
        Jp.SetNum(K);

        TArray<double> H[FCyclicBandedSpdSolver::MaxB + 1];
        TArray<double> HMod[FCyclicBandedSpdSolver::MaxB + 1];
        for (int32 D = 0; D <= FCyclicBandedSpdSolver::MaxB; ++D)
        {
            H[D].SetNumZeroed(K);
            HMod[D].SetNumZeroed(K);
        }
        TArray<double> G, Rhs, StepD, Grad, Dlb, Drb;
        G.SetNum(K);
        Rhs.SetNum(K);
        StepD.SetNum(K);
        Grad.SetNum(K);
        Dlb.SetNum(K);
        Drb.SetNum(K);
        TArray<int8> Active, NewActive;
        TArray<uint8> FlipCounts;
        Active.Init(0, K);
        NewActive.SetNum(K);
        FlipCounts.Init(0, K);

        FCyclicBandedSpdSolver Solver;
        const int32 IrlsHalfWin = FMath::Clamp(FMath::RoundToInt(Constants::IrlsWindowHalfM / CoarseSpacingM), 3, FMath::Max(3, K / 6));

        // Sequential Quadratic Programming (TUMFTM Minimum-Curvature QP with dk/ds smoothness):
        // min sum_k W_k h_k k_k(alpha)^2 + lam_dk sum_k (k_{k+1} - k_k)^2 / h_k  s.t. alpha in [Lb, Rb].
        // Warm-start Active[I] across SQP passes 1..SqpPasses-1 so PDAS converges cleanly without
        // premature termination on rapid S-complexes (e.g. Silverstone Maggotts/Becketts/Chapel).
        for (int32 Sqp = 0; Sqp < SqpPasses; ++Sqp)
        {
            for (int32 I = 0; I < K; ++I)
                R[I] = CoarseC[I] + Alpha[I] * CoarseNrm[I];

            for (int32 I = 0; I < K; ++I)
            {
                const int32 Im = (I + K - 1) % K;
                const int32 Ip = (I + 1) % K;
                const FVector2D A = R[I] - R[Im];
                const FVector2D BVec = R[Ip] - R[I];
                const double Hm = FMath::Max(Constants::MinSegLenM, A.Size());
                const double Hp = FMath::Max(Constants::MinSegLenM, BVec.Size());
                const double Hb = 0.5 * (Hm + Hp);
                HBar[I] = Hb;
                HpArr[I] = Hp;
                const double Ang = FMath::Atan2(FVector2D::CrossProduct(A, BVec), A | BVec);
                const double Kk = Ang / Hb;
                K0[I] = Kk;

                const FVector2D Tang = (A / Hm + BVec / Hp).GetSafeNormal();
                const FVector2D LocalM = RightNormal(Tang);
                const double Cm = CoarseNrm[Im] | LocalM;
                const double C0 = CoarseNrm[I] | LocalM;
                const double Cp = CoarseNrm[Ip] | LocalM;
                // Exact discrete Frenet curvature Jacobian including the +k^2*c0 radius-metric term.
                Jm[I] = Cm / (Hb * Hm);
                J0[I] = -(1. / Hm + 1. / Hp) * C0 / Hb + Kk * Kk * C0;
                Jp[I] = Cp / (Hb * Hp);
            }

            if (Sqp >= 1 && IrlsPower > Constants::IrlsPowerActiveEps)
            {
                for (int32 I = 0; I < K; ++I)
                {
                    double LocalMaxK = Constants::IrlsMinLocalCurvInvM;
                    for (int32 O = -IrlsHalfWin; O <= IrlsHalfWin; ++O)
                        LocalMaxK = FMath::Max(LocalMaxK, FMath::Abs(K0[(I + O + K) % K]));
                    WIrls[I] = FMath::Pow(Constants::IrlsBaseWeight + FMath::Abs(K0[I]) / LocalMaxK, IrlsPower);
                }
            }
            else
            {
                for (int32 I = 0; I < K; ++I) WIrls[I] = 1.0;
            }

            for (int32 D = 0; D <= HalfBand; ++D)
                FMemory::Memzero(H[D].GetData(), sizeof(double) * K);
            FMemory::Memzero(G.GetData(), sizeof(double) * K);

            auto AddQuad = [&](const int32* Idxs, const double* Coeffs, int32 Len, double RhsConst, double Weight)
            {
                for (int32 AIdx = 0; AIdx < Len; ++AIdx)
                {
                    const int32 Ia = Idxs[AIdx];
                    const double Ca = Coeffs[AIdx];
                    G[Ia] += Weight * RhsConst * Ca;
                    for (int32 BIdx = AIdx; BIdx < Len; ++BIdx)
                    {
                        const int32 Ib = Idxs[BIdx];
                        const double Cb = Coeffs[BIdx];
                        const int32 D1 = (Ib - Ia + K) % K;
                        const int32 D2 = (Ia - Ib + K) % K;
                        if (D1 <= HalfBand) H[D1][Ia] += Weight * Ca * Cb;
                        else if (D2 <= HalfBand) H[D2][Ib] += Weight * Ca * Cb;
                    }
                }
            };

            for (int32 I = 0; I < K; ++I)
            {
                const int32 Idxs3[3] = {(I + K - 1) % K, I, (I + 1) % K};
                const double Coeffs3[3] = {Jm[I], J0[I], Jp[I]};
                AddQuad(Idxs3, Coeffs3, 3, K0[I], WExit[I] * WIrls[I] * HBar[I]);
            }

            if (LamDk > Constants::CurvRateActiveEps)
            {
                for (int32 I = 0; I < K; ++I)
                {
                    const int32 Im = (I + K - 1) % K;
                    const int32 Ip = (I + 1) % K;
                    const int32 Ipp = (I + 2) % K;
                    const int32 Idxs4[4] = {Im, I, Ip, Ipp};
                    const double Coeffs4[4] = {-Jm[I], Jm[Ip] - J0[I], J0[Ip] - Jp[I], Jp[Ip]};
                    AddQuad(Idxs4, Coeffs4, 4, K0[Ip] - K0[I], LamDk / HpArr[I]);
                }
            }

            // Locally-scaled Levenberg-Marquardt diagonal regularization ensures strict positive-definiteness
            // across both low-curvature straight knots and high-curvature corner knots without pulling
            // straight-section knots away from the painted white line.
            double MaxDiag = Constants::LmMinDiagFloor;
            for (int32 I = 0; I < K; ++I)
            {
                H[0][I] += FMath::Max(Constants::LmAbsDiagFloor, RacingLineCalibration::PdasLmDiagRegularization * H[0][I]);
                MaxDiag = FMath::Max(MaxDiag, H[0][I]);
                Dlb[I] = Lb[I] - Alpha[I];
                Drb[I] = Rb[I] - Alpha[I];
                // Keep Active[I] warm-started across SQP passes 1..SqpPasses-1 (zeroed only on pass 0).
                if (Sqp == 0) Active[I] = 0;
            }

            // Regularized Primal-Dual Active Set (Hintermuller-Ito-Kunisch) box-QP solver.
            const double PenaltyBig = Constants::PdasPenaltyMultiplier * MaxDiag;
            constexpr double KktTol = 1.e-7;
            constexpr uint8 NumericalCycleGuard = 8;
            StepD.Init(0., K);
            FlipCounts.Init(0, K);
            bool bPassConverged = false;
            int32 PassIters = 0;
            for (int32 It = 0; It < PdasMaxIters; ++It)
            {
                PassIters = It + 1;
                for (int32 D = 0; D <= HalfBand; ++D)
                    FMemory::Memcpy(HMod[D].GetData(), H[D].GetData(), sizeof(double) * K);
                for (int32 I = 0; I < K; ++I)
                {
                    Rhs[I] = -G[I];
                    if (Active[I] < 0)
                    {
                        HMod[0][I] += PenaltyBig;
                        Rhs[I] += PenaltyBig * Dlb[I];
                    }
                    else if (Active[I] > 0)
                    {
                        HMod[0][I] += PenaltyBig;
                        Rhs[I] += PenaltyBig * Drb[I];
                    }
                }
                if (!Solver.Factor(HMod, K, HalfBand)) break;
                Solver.Solve(Rhs, StepD);

                for (int32 I = 0; I < K; ++I) Grad[I] = G[I] + H[0][I] * StepD[I];
                for (int32 D = 1; D <= HalfBand; ++D)
                {
                    for (int32 I = 0; I < K; ++I)
                    {
                        const int32 In = (I + D) % K;
                        const double Val = H[D][I];
                        Grad[I] += Val * StepD[In];
                        Grad[In] += Val * StepD[I];
                    }
                }

                int32 Changed = 0;
                for (int32 I = 0; I < K; ++I)
                {
                    int8 Act = 0;
                    const bool bGuarded = FlipCounts[I] >= NumericalCycleGuard;
                    if (StepD[I] < Dlb[I] - KktTol || (Active[I] < 0 && (Grad[I] > -KktTol || bGuarded))) Act = -1;
                    else if (StepD[I] > Drb[I] + KktTol || (Active[I] > 0 && (Grad[I] < KktTol || bGuarded))) Act = 1;
                    NewActive[I] = Act;
                    if (Act != Active[I])
                    {
                        ++Changed;
                        if (FlipCounts[I] < 255) ++FlipCounts[I];
                    }
                }
                Swap(Active, NewActive);
                if (Changed == 0)
                {
                    bPassConverged = true;
                    break;
                }
            }
            if (OutConvergenceStats)
            {
                ++OutConvergenceStats->OuterSqpPasses;
                OutConvergenceStats->MaxPdasIterationsUsed = FMath::Max(OutConvergenceStats->MaxPdasIterationsUsed, PassIters);
                OutConvergenceStats->TotalPdasIterations += PassIters;
                if (!bPassConverged) ++OutConvergenceStats->UnconvergedSqpPasses;
            }

            const double Damp = (Sqp == 0) ? 1.0 : Constants::SqpFollowPassDamping;
            for (int32 I = 0; I < K; ++I)
                Alpha[I] = FMath::Clamp(Alpha[I] + Damp * StepD[I], Lb[I], Rb[I]);
        }

        // Smooth C^1 Catmull-Rom cubic spline upsampling from K coarse QP knots to all N samples,
        // clamped strictly inside per-sample track & apex-kerb bounds.
        for (int32 I = 0; I < K; ++I)
        {
            const int32 I0 = IdxMap[I];
            const int32 I1 = IdxMap[(I + 1) % K];
            const int32 Gap = ((I1 - I0 + N) % N) > 0 ? ((I1 - I0 + N) % N) : N;
            const double Am1 = Alpha[(I + K - 1) % K];
            const double A0 = Alpha[I];
            const double A1 = Alpha[(I + 1) % K];
            const double A2 = Alpha[(I + 2) % K];
            for (int32 J = 0; J < Gap; ++J)
            {
                const double T = double(J) / Gap;
                const double T2 = T * T;
                const double T3 = T2 * T;
                const double Interp = 0.5 * (
                    (2. * A0)
                    + (-Am1 + A1) * T
                    + (2. * Am1 - Constants::CatmullRomA0Weight * A0 + Constants::CatmullRomA1Weight * A1 - A2) * T2
                    + (-Am1 + Constants::CatmullRomCubicWeight * A0 - Constants::CatmullRomCubicWeight * A1 + A2) * T3);
                const int32 FineIdx = (I0 + J) % N;
                AlphaFine[FineIdx] = FMath::Clamp(Interp, -FineLeftBound[FineIdx], FineRightBound[FineIdx]);
            }
        }
    }

    OutLinePointsM.SetNum(N);
    OutOffsetsM.SetNum(N);
    OutSignedCurvatureInvM.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const FVector2D Nrm = RightNormal((CenterPointsM[(I + 1) % N] - CenterPointsM[(I + N - 1) % N]).GetSafeNormal());
        OutOffsetsM[I] = AlphaFine[I];
        OutLinePointsM[I] = CenterPointsM[I] + AlphaFine[I] * Nrm;
    }
    const int32 CurvSpan = FMath::Clamp(FMath::RoundToInt(Constants::FinalCurvStencilM / AvgSpacingM), 1, FMath::Max(1, FMath::Min(6, N / 8)));
    for (int32 I = 0; I < N; ++I)
        OutSignedCurvatureInvM[I] = SignedBendM(OutLinePointsM, I, CurvSpan);
}

void SolveSpeedProfile(const TArray<FVector2D>& LinePointsM, const TArray<double>& AbsCurvatureInvM,
    const FBrakeEnvelope& Env, const FSpeedProfileConfig& Config,
    TFunctionRef<double(double)> DriveForceN, TFunctionRef<double(double)> ResistanceN,
    double MaxSpeedMps, TArray<double>& OutSpeedMps, TArray<double>& OutAccelMps2,
    const TArray<double>* Grades, const TArray<double>* VerticalCurvInvM,
    const TArray<double>* CamberRad, const TArray<double>* SignedCurvatureInvM)
{
    const int32 N = LinePointsM.Num();
    OutSpeedMps.Reset();
    OutAccelMps2.Reset();
    if (N < 3 || AbsCurvatureInvM.Num() != N) return;

    const bool bUseGrades = (Grades != nullptr && Grades->Num() == N);
    const bool bUseVertCurv = (VerticalCurvInvM != nullptr && VerticalCurvInvM->Num() == N);
    const bool bUseCamber = (CamberRad != nullptr && CamberRad->Num() == N);
    const bool bHasSignedK = (SignedCurvatureInvM != nullptr && SignedCurvatureInvM->Num() == N);
    const bool bUse3D = bUseGrades || bUseVertCurv || bUseCamber;

    TArray<double> GradeRad;
    TArray<double> VertK;
    TArray<double> Camber;
    if (bUse3D)
    {
        GradeRad.SetNumZeroed(N);
        VertK.SetNumZeroed(N);
        Camber.SetNumZeroed(N);
        for (int32 I = 0; I < N; ++I)
        {
            if (bUseGrades)
                GradeRad[I] = FMath::Clamp(FMath::Atan(FiniteOr((*Grades)[I], 0.)),
                    -Constants::MaxGradeAngleRad, Constants::MaxGradeAngleRad);
            if (bUseVertCurv)
                VertK[I] = FMath::Clamp(FiniteOr((*VerticalCurvInvM)[I], 0.),
                    -Constants::MaxVertCurvInvM, Constants::MaxVertCurvInvM);
            if (bUseCamber)
                Camber[I] = FMath::Clamp(FiniteOr((*CamberRad)[I], 0.),
                    -Constants::MaxRoadCamberRad, Constants::MaxRoadCamberRad);
        }
    }

    const double Mass = FMath::Max(Constants::MinMassKg, FiniteOr(Env.MassKg, Constants::FallbackGt3MassKg));
    const double G = FMath::Max(1., FiniteOr(Env.Gravity, Constants::DefaultGravityMps2));
    const double Rho = FMath::Max(Constants::MinAirDensityKgM3, FiniteOr(Env.AirDensity, Constants::DefaultAirDensityKgM3));
    const double Wb = FMath::Max(Constants::MinWheelbaseM, FiniteOr(Env.WheelbaseM, Constants::DefaultWheelbaseM));
    const double HalfT = FMath::Max(Constants::MinHalfTrackM, FiniteOr(Env.HalfTrackM, Constants::DefaultHalfTrackM));
    const double CgH = FMath::Clamp(FiniteOr(Env.CgHeightM, Constants::DefaultCgHeightM),
        Constants::MinCgHeightM, Constants::MaxCgHeightM);
    const double TransientTau = FMath::Clamp(FiniteOr(Env.TransientLatTauS, 0.0), 0.0, Constants::MaxTransientTauS);
    const double RollStiffKPhi = FMath::Max(0.0, FiniteOr(Env.RollStiffnessNmPerRad, 0.0));
    const double StaticCamberRad = FMath::Clamp(FiniteOr(Env.StaticCamberAvgRad, 0.0),
        -Constants::MaxStaticCamberRad, Constants::MaxStaticCamberRad);
    const double LatUse = FMath::Clamp(FiniteOr(Config.LateralUse, Constants::DefaultLateralUse), Constants::MinUseFactor, 1.0);
    const double BrkUse = FMath::Clamp(FiniteOr(Config.BrakeUse, Constants::DefaultBrakeUse), Constants::MinUseFactor, 1.0);
    const double DfUse = FMath::Clamp(FiniteOr(Config.DownforceUse, Constants::DefaultDownforceUse), 0., Constants::MaxDownforceUse);
    const double ThrUse = FMath::Clamp(FiniteOr(Config.ThrottleGripUse, Constants::DefaultThrottleGripUse), Constants::MinUseFactor, 1.0);
    const double TrailExp = FMath::Clamp(
        FiniteOr(Config.TrailBrakeExponent, Constants::DefaultTrailBrakeExponent),
        Constants::MinTrailExp, Constants::MaxTrailExp);
    const double Deploy = FMath::Clamp(FiniteOr(Config.BrakeDeploy, 1.0), 0., 1.0);
    const double Ceiling = Config.MaxSpeedCapMps > 0.
        ? FMath::Min(MaxSpeedMps, Config.MaxSpeedCapMps)
        : MaxSpeedMps;
    const double EffectiveMax = FMath::Max(1., FiniteOr(Ceiling, Constants::FallbackMaxSpeedMps));
    const double ClAUsed = FMath::Max(0., Env.BaseClA) * DfUse;

    FBrakeEnvelope CornerEnv = Env;
    CornerEnv.LateralUse = LatUse;
    CornerEnv.DownforceUse = DfUse;

    FBrakeEnvelope PeakLatEnv = Env;
    PeakLatEnv.LateralUse = 1.0;
    PeakLatEnv.DownforceUse = DfUse;

    // [Estimated] Axle-limited lateral ceiling for combined braking+turning friction ellipse.
    FBrakeEnvelope BrakeLatEnv = Env;
    BrakeLatEnv.LateralUse = FMath::Clamp(
        FMath::Max(LatUse * Constants::BrakeLatUseRatio, Constants::BrakeLatUseMin),
        Constants::BrakeLatUseMin, Constants::BrakeLatUseMax);
    BrakeLatEnv.DownforceUse = DfUse;

    FBrakeEnvelope BrakeEnv = Env;
    BrakeEnv.BrakeUse = BrkUse;
    BrakeEnv.DownforceUse = DfUse;

    TArray<double> SegLen;
    SegLen.SetNum(N);
    double TotalLenM = 0.;
    for (int32 I = 0; I < N; ++I)
    {
        SegLen[I] = FMath::Max(Constants::MinSegLenM, (LinePointsM[(I + 1) % N] - LinePointsM[I]).Size());
        TotalLenM += SegLen[I];
    }

    // Precompute smooth curvature-rate |d(kappa)/ds| [m^-2] over a ~12 m symmetric stencil,
    // then propagate a causal upwind roll/yaw settling envelope (2-lap wrap) with decay length
    // L_settle = clamp(3.5 * tau_lat * V_ref, 12 m, 45 m) so S-bend reversals (Becketts, Esses)
    // carry physical lateral load-transfer lag cleanly into the following apex (where pointwise dk/ds = 0).
    TArray<double> AbsDkDs;
    if (TransientTau > Constants::TransientTauActiveEpsS)
    {
        AbsDkDs.SetNumZeroed(N);
        const double AvgStepM = FMath::Max(Constants::MinAvgSpacingM, TotalLenM / double(N));
        const int32 StencilSpan = FMath::Clamp(FMath::RoundToInt(Constants::DkDsStencilHalfM / AvgStepM), 1, FMath::Max(1, N / 12));
        const double SpanArcM = 2.0 * double(StencilSpan) * AvgStepM;
        for (int32 I = 0; I < N; ++I)
        {
            const int32 Im = (I - StencilSpan + N) % N;
            const int32 Ip = (I + StencilSpan) % N;
            const double Km = bHasSignedK ? FiniteOr((*SignedCurvatureInvM)[Im], 0.) : FiniteOr(AbsCurvatureInvM[Im], 0.);
            const double Kp = bHasSignedK ? FiniteOr((*SignedCurvatureInvM)[Ip], 0.) : FiniteOr(AbsCurvatureInvM[Ip], 0.);
            AbsDkDs[I] = FMath::Abs(Kp - Km) / FMath::Max(1.0, SpanArcM);
        }
        // [Derived] Upwind roll/yaw settling length (m): heavy high-tau_lat chassis carry
        // lateral load-transfer lag farther into rapid S-bend reversals than stiff high-aero cars.
        constexpr double SettleRefSpeedMps = 50.0;
        const double SettleLenM = FMath::Clamp(
            Constants::SettleLengthGain * TransientTau * SettleRefSpeedMps,
            Constants::SettleLengthMinM, Constants::SettleLengthMaxM);
        double EnvDkDs = 0.0;
        for (int32 Pass = 0; Pass < 2; ++Pass)
        {
            for (int32 I = 0; I < N; ++I)
            {
                const int32 Prev = (I - 1 + N) % N;
                const double Decay = FMath::Exp(-SegLen[Prev] / SettleLenM);
                EnvDkDs = FMath::Max(AbsDkDs[I], EnvDkDs * Decay);
                if (Pass == 1) AbsDkDs[I] = EnvDkDs;
            }
        }
    }

    // [Dimensionless] Transient roll/yaw lateral-jerk coupling coefficient in eta_trans = (1 + c * xi^2)^(-1/2),
    // where xi = tau_lat * v^3 * |dk/ds| / a_y_max is the dimensionless lateral jerk rate.
    constexpr double TransientCurvRateCoeff = 0.18;
    constexpr double TransientEtaFloor = 0.88;

    // Precompute forward-looking inward-camber drop rate max(0, -d(PhiInward)/ds) [rad/m]
    // so cresting / camber-reversing corner exits (where road banking falls away while turning,
    // unloading outer/rear tires dynamically) receive an automatic, 100% general 3D road-physics
    // margin in both cornering speed and corner-exit traction (strictly 0.0 on flat/steady roads).
    TArray<double> InwardCamberDropRate;
    if (bUse3D && bUseCamber && bHasSignedK)
    {
        InwardCamberDropRate.SetNumZeroed(N);
        const double AvgStepM = FMath::Max(Constants::MinAvgSpacingM, TotalLenM / double(N));
        const int32 CamSpan = FMath::Clamp(FMath::RoundToInt(Constants::CamberDropStencilM / AvgStepM), 1, FMath::Max(1, N / 12));
        const int32 AheadSpan = FMath::Clamp(FMath::RoundToInt(Constants::CamberDropAheadM / AvgStepM), 2, FMath::Max(2, N / 10));
        const double SpanArcM = double(CamSpan) * AvgStepM;
        TArray<double> RawDrop;
        RawDrop.SetNumZeroed(N);
        for (int32 I = 0; I < N; ++I)
        {
            const double SignedK = FiniteOr((*SignedCurvatureInvM)[I], 0.);
            if (FMath::Abs(SignedK) <= Constants::CamberDropMinCurvInvM) continue;
            const double TurnSign = (SignedK > 0.) ? 1.0 : -1.0;
            const int32 Ip = (I + CamSpan) % N;
            const double PhiNow = TurnSign * Camber[I];
            const double PhiFwd = TurnSign * Camber[Ip];
            // Positive when inward banking falls away / goes off-camber along the turn direction.
            RawDrop[I] = FMath::Max(0.0, (PhiNow - PhiFwd) / FMath::Max(1.0, SpanArcM));
        }
        // Forward-biased lookahead envelope (~22 m) so apex speed settles BEFORE the camber reversal hit.
        for (int32 I = 0; I < N; ++I)
        {
            double PeakDrop = RawDrop[I];
            for (int32 O = 1; O <= AheadSpan; ++O)
            {
                const double Decay = 1.0 - Constants::CamberDropAheadDecay * (double(O) / double(AheadSpan));
                PeakDrop = FMath::Max(PeakDrop, RawDrop[(I + O) % N] * Decay);
            }
            InwardCamberDropRate[I] = PeakDrop;
        }
    }

    OutSpeedMps.SetNum(N);
    for (int32 I = 0; I < N; ++I)
    {
        const double K = FMath::Max(0., FiniteOr(AbsCurvatureInvM[I], 0.));
        if (K < Constants::StraightCurvEpsInvM)
        {
            OutSpeedMps[I] = EffectiveMax;
            continue;
        }

        double V = FMath::Min(EffectiveMax, CornerSpeedMps(CornerEnv, 1. / K));
        const bool bNeedIterativeLatPhysics = bUse3D
            || (TransientTau > Constants::TransientTauActiveEpsS)
            || (Env.LoadSlope > Constants::LoadSlopeActiveEps && CgH > Constants::MinCgHeightM);
        if (bNeedIterativeLatPhysics)
        {
            const double Slope = bUse3D ? GradeRad[I] : 0.;
            const double CosSlope = bUse3D ? FMath::Cos(Slope) : 1.;
            const double Vk = bUse3D ? VertK[I] : 0.;
            const double Phi = bUse3D ? Camber[I] : 0.;
            const double SignedK = bHasSignedK ? FiniteOr((*SignedCurvatureInvM)[I], 0.) : 0.;
            // Inward banking angle (+ = banked into turn, - = off-camber; TourCircuitSurvey: +CamberRad = right edge lower).
            const double PhiInward = (bUseCamber && FMath::Abs(SignedK) > Constants::SignedCurvActiveEps)
                ? ((SignedK > 0.) ? Phi : -Phi) : 0.;
            const double CosSlopeCosPhi = CosSlope * FMath::Cos(Phi);
            const double SinPhiIn = FMath::Sin(PhiInward);
            const double CosPhiIn = FMath::Max(Constants::MinCosPhiIn, FMath::Cos(PhiInward));
            const double BankLatAccel = G * CosSlope * SinPhiIn;
            const double DkDs = (TransientTau > Constants::TransientTauActiveEpsS) ? AbsDkDs[I] : 0.;
            const double CamDropRate = InwardCamberDropRate.IsValidIndex(I) ? InwardCamberDropRate[I] : 0.0;
            const double OffCamberRad = FMath::Max(0.0, -PhiInward);

            for (int32 It = 0; It < 5; ++It)
            {
                const double GNorm = FMath::Clamp(
                    CosSlopeCosPhi + (V * V * (Vk + K * SinPhiIn)) / G,
                    Constants::MinNormalGScale, Constants::MaxNormalGScale);
                const double TotalLoadN = FMath::Max(Constants::MinNormalLoadN, Mass * G * GNorm + 0.5 * Rho * V * V * ClAUsed);
                const double FzAvg = Constants::QuarterLoadFactor * TotalLoadN;
                // Continuous outer/inner lateral load-transfer tire load sensitivity
                // using axle-weighted staggered tire reference load (matches LateralAccelG).
                const double FrontRef = (CornerEnv.FrontLoadRefN > 1.) ? CornerEnv.FrontLoadRefN : CornerEnv.LoadRefN;
                const double RearRef = (CornerEnv.RearLoadRefN > 1.) ? CornerEnv.RearLoadRefN : CornerEnv.LoadRefN;
                const double FrontShare = FMath::Clamp(
                    FiniteOr(CornerEnv.StaticFrontShare, Constants::FallbackFrontShare),
                    Constants::MinAeroShare, Constants::MaxAeroShare);
                const double MeanRefN = FrontShare * FrontRef + (1.0 - FrontShare) * RearRef;
                const double AyEst = V * V * K;
                const double LatTransferW = FMath::Clamp(
                    Mass * AyEst * CgH / (Constants::LatTransferAxleDenom * HalfT),
                    0.0, FzAvg * Constants::MaxLatTransferFrac);
                const double FzOut = FzAvg + LatTransferW;
                const double FzIn = FMath::Max(1.0, FzAvg - LatTransferW);
                const double EffWheelMuFactor = (FzOut * LoadMuWithRef(FzOut, MeanRefN, CornerEnv) + FzIn * LoadMuWithRef(FzIn, MeanRefN, CornerEnv))
                    / FMath::Max(1.0, 2.0 * FzAvg);
                const double BaseLatMps2 = FMath::Max(Constants::MinLatAccelFloorMps2,
                    (Env.Mu * EffWheelMuFactor * LatUse * TotalLoadN) / Mass);

                // Physical body-roll outward camber thrust & contact-patch rollover loss (from TourTire.cpp:
                // CamberStiffness = 0.75, CamberGripLoss = 0.18, CamberRefRad = 0.12).
                // Race cars with negative static camber + stiff coilovers stay negative-camber under cornering
                // (OutwardCamberRad == 0 -> EtaRollCamber == 1.000), while softer 0-camber road cars roll
                // outward into positive camber, physically shedding lateral grip without any class hacks!
                double EtaRollCamber = 1.0;
                if (RollStiffKPhi > Constants::RollStiffActiveFloorNmPerRad)
                {
                    const double BodyRollRad = FMath::Clamp((Mass * AyEst * CgH) / RollStiffKPhi, 0.0, Constants::MaxBodyRollRad);
                    const double OutwardCamberRad = FMath::Max(0.0, StaticCamberRad + BodyRollRad);
                    if (OutwardCamberRad > Constants::OutwardCamberActiveEps)
                    {
                        constexpr double TireCamberThrustCoeff = 0.75; // [Physical] matches TourTire::FParams::CamberStiffness
                        constexpr double TireCamberLossCoeff = 0.18;   // [Physical] matches TourTire::FParams::CamberGripLoss
                        constexpr double TireCamberRefRad = 0.12;      // [Physical] matches TourTire::FParams::CamberRefRad
                        const double CamberRatio = FMath::Min(OutwardCamberRad / TireCamberRefRad, Constants::MaxCamberRatio);
                        const double RollLoss = TireCamberThrustCoeff * FMath::Sin(OutwardCamberRad)
                            + TireCamberLossCoeff * CamberRatio * CamberRatio;
                        EtaRollCamber = FMath::Clamp(1.0 - RollLoss, Constants::MinRollCamberScale, 1.0);
                    }
                }

                double EtaTrans = 1.0;
                if (TransientTau > Constants::TransientTauActiveEpsS && DkDs > Constants::DkDsActiveEps)
                {
                    const double Xi = (TransientTau * V * V * V * DkDs) / BaseLatMps2;
                    EtaTrans = FMath::Max(TransientEtaFloor, 1.0 / FMath::Sqrt(1.0 + TransientCurvRateCoeff * Xi * Xi));
                }

                // General 3D camber-reversal & off-camber dynamic roll-unloading derate
                // (amplified smoothly for rear-heavy chassis where rear lateral inertia dominates on crests/reversals;
                // gated above 0.00025 rad/m camber-drop and 0.008 rad (~0.46 deg) off-camber so gentle flat-circuit
                // drainage crowns remain untouched!).
                double EtaCamberUnload = 1.0;
                const double EffCamDrop = FMath::Max(0.0, CamDropRate - Constants::CamberDropThresholdRadPerM);
                const double EffOffCam = FMath::Max(0.0, OffCamberRad - Constants::OffCamberDeadbandRad);
                if (bUse3D && (EffCamDrop > Constants::CamberDropActiveEps || EffOffCam > Constants::OffCamberActiveEps))
                {
                    const double RearBiasGain = 1.0
                        + Constants::RearBiasWeightSlope * FMath::Max(0.0, (1.0 - FrontShare) - Constants::RearBiasNeutralRearShare);
                    const double OmegaCamRadPerS = V * EffCamDrop;
                    const double RateFactor = 1.0 / FMath::Sqrt(
                        1.0 + Constants::CamberDropRateGain * RearBiasGain
                        * FMath::Square(OmegaCamRadPerS / Constants::CamberDropRefRateRadPerS));
                    const double OffCamFactor = FMath::Clamp(
                        1.0 - Constants::OffCamberDerateSlope * RearBiasGain * EffOffCam,
                        Constants::MinCamberUnloadScale, 1.0);
                    // Crest unloading (Vk < 0) compounds camber-drop unloading on corner exits.
                    const double CrestAmp = (Vk < Constants::CrestUnloadingEpsInvM)
                        ? FMath::Clamp(1.0 + (-Vk * V * V / G) * Constants::CrestAmpGain, 1.0, Constants::CrestAmpMax)
                        : 1.0;
                    EtaCamberUnload = FMath::Clamp(
                        FMath::Lerp(1.0, RateFactor * OffCamFactor, CrestAmp),
                        Constants::MinCamberUnloadScale, 1.0);
                }

                const double AvailLatMps2 = FMath::Max(Constants::MinLatAccelFloorMps2,
                    (BaseLatMps2 * EtaRollCamber * EtaTrans * EtaCamberUnload + BankLatAccel) / CosPhiIn);
                V = FMath::Min(EffectiveMax, FMath::Sqrt(AvailLatMps2 / K));
            }
        }
        OutSpeedMps[I] = V;
    }

    auto BrakeAccelAt = [&](double V, double K, double SlopeRad, double VertCurv, double PhiRad) -> double
    {
        const double GradDeg = bUse3D ? FMath::RadiansToDegrees(SlopeRad) : 0.;
        FBrakeEnvelope LocalBrakeEnv = BrakeEnv;
        FBrakeEnvelope LocalBrakeLatEnv = BrakeLatEnv;
        if (bUse3D)
        {
            // Continuous 3D road normal-load projection (slope, camber & crest/valley vertical curvature);
            // evaluates identically to 1.000 on flat unbanked sections with zero binary relief gates.
            const double LoadScale = FMath::Clamp(
                FMath::Cos(SlopeRad) * FMath::Cos(PhiRad) + (V * V * VertCurv) / G,
                Constants::Brake3DLoadScaleMin, Constants::Brake3DLoadScaleMax);
            LocalBrakeEnv.Gravity = G * LoadScale;
            LocalBrakeLatEnv.Gravity = G * LoadScale;
        }
        const FDecelBreakdown D = DecelAtSpeed(LocalBrakeEnv, V, Deploy, 1., GradDeg);
        const double AeroRollN = D.DragN + FMath::Max(0., Env.Crr) * (D.FrontLoadN + D.RearLoadN);
        const double TireBrakeN = FMath::Max(0., D.TotalN - AeroRollN);
        const double BrakeLatMps2 = FMath::Max(Constants::MinLatAccelFloorMps2,
            LateralAccelG(LocalBrakeLatEnv, V, 1.0) * LocalBrakeLatEnv.Gravity);
        const double RLat = FMath::Clamp((V * V * K) / BrakeLatMps2, 0., 1.);
        const double LongShare = FMath::Pow(FMath::Max(0., 1. - RLat * RLat), TrailExp);
        const double GradeAccel = bUse3D ? (G * FMath::Sin(SlopeRad)) : 0.;
        return FMath::Max(Constants::MinStopDecelMps2, (TireBrakeN * LongShare + AeroRollN) / Mass + GradeAccel);
    };

    const double DriveMuEff = (Env.DriveMu > 0.) ? Env.DriveMu : Env.Mu;
    const double RearAeroShare = 1. - FMath::Clamp(
        FiniteOr(Env.FrontAeroBalance, Constants::DefaultFrontAeroBalance),
        Constants::MinAeroShare, Constants::MaxAeroShare);
    const double DrivenFrac = FMath::Clamp(FiniteOr(Env.DrivenGripFraction, 1.0), Constants::MinDrivenFrac, 1.0);
    const bool bAllWheelDrive = DrivenFrac >= Constants::AwdDrivenFracThreshold;

    auto DriveAccelAt = [&](double V, double K, double SlopeRad, double VertCurv, double PhiRad, double CamDropRate) -> double
    {
        const double Q = .5 * Rho * V * V;
        const double DownUsed = Q * FMath::Max(0., Env.BaseClA) * DfUse;
        const double GNorm = bUse3D ? (G * FMath::Cos(SlopeRad) * FMath::Cos(PhiRad)) : G;
        const double PeakLatMps2 = FMath::Max(Constants::MinLatAccelFloorMps2, LateralAccelG(PeakLatEnv, V, 1.0) * GNorm);
        const double RLat = FMath::Clamp((V * V * K) / PeakLatMps2, 0., 1.);
        const double Share = FMath::Sqrt(FMath::Max(0., 1. - RLat * RLat));
        const double RawDriveN = FMath::Max(0., DriveForceN(V));
        const double ResN = FMath::Max(0., ResistanceN(V));

        // Corner-exit traction reserve when road banking drops sharply away while still turning (RLat > 0.45),
        // preventing rear-axle thermal-flash wheelspin on off-camber/camber-reversing exits (zero effect on flat straights!).
        double ExitUnloadScale = 1.0;
        const double EffExitCamDrop = FMath::Max(0.0, CamDropRate - Constants::CamberDropThresholdRadPerM);
        if (bUse3D && RLat > Constants::ExitUnloadLatOnset && EffExitCamDrop > Constants::CamberDropActiveEps)
        {
            const double CornerW = FMath::SmoothStep(Constants::ExitUnloadLatOnset, Constants::ExitUnloadLatFull, RLat);
            const double OmegaCam = V * EffExitCamDrop;
            const double CamPen = 1.0 / FMath::Sqrt(
                1.0 + Constants::ExitCamberRateGain * FMath::Square(OmegaCam / Constants::CamberDropRefRateRadPerS));
            const double CrestPen = (VertCurv < Constants::CrestUnloadingEpsInvM)
                ? FMath::Clamp(1.0 + (VertCurv * V * V / G) * Constants::ExitCrestGain, Constants::ExitCrestMinScale, 1.0)
                : 1.0;
            ExitUnloadScale = FMath::Lerp(1.0, FMath::Clamp(CamPen * CrestPen, Constants::ExitUnloadMinScale, 1.0), CornerW);
        }
        const double EffThrUse = ThrUse * ExitUnloadScale;

        const double GradeResist = bUse3D ? (G * FMath::Sin(SlopeRad)) : 0.;
        double TractionCapN = 0.;
        if (bAllWheelDrive)
        {
            const double TotalLoadN = Mass * GNorm + DownUsed;
            const double MuEff = DriveMuEff * LoadMu(TotalLoadN * Constants::QuarterLoadFactor, Env) * EffThrUse;
            TractionCapN = TotalLoadN * MuEff * Share;
        }
        else
        {
            // Rear-driven axle: static rear weight + rear aero downforce + dynamic acceleration squat,
            // evaluated against the staggered rear tire load reference (e.g. GT3 325/705-18 RearLoadRefN),
            // AND coupled with front-axle lateral load retention so acceleration squat never unloads the
            // front tires past their corner-exit steering limit (prevents low-speed exit push-wide).
            const double RearRefN = (Env.RearLoadRefN > 1.) ? Env.RearLoadRefN : Env.LoadRefN;
            const double BaseRearN = Mass * GNorm * DrivenFrac + RearAeroShare * DownUsed;
            const double FrontAeroShare = 1. - RearAeroShare;
            const double BaseFrontN = Mass * GNorm * Env.StaticFrontShare + FrontAeroShare * DownUsed;
            const double FrontLatDemandN = Env.StaticFrontShare * Mass * V * V * K;
            double Ax = 0.;
            for (int32 It = 0; It < 3; ++It)
            {
                const double SquatN = FMath::Clamp(Mass * FMath::Max(0., Ax) * CgH / Wb,
                    0., Mass * GNorm * Constants::MaxAccelSquatWeightFrac);
                const double RearN = BaseRearN + SquatN;
                const double MuEff = DriveMuEff * LoadMuWithRef(RearN * .5, RearRefN, Env) * EffThrUse;
                TractionCapN = RearN * MuEff * Share;
                double CandidateAx = (FMath::Min(RawDriveN, TractionCapN) - ResN) / Mass - GradeResist;
                if (CandidateAx > 0. && FrontLatDemandN > Constants::MinFrontLatDemandN)
                {
                    const double FrontN = FMath::Max(Constants::MinNormalLoadN, BaseFrontN - SquatN);
                    const double FrontLatCapN = FrontN * Env.Mu * LoadMu(FrontN * .5, Env) * LatUse;
                    if (FrontLatDemandN > FrontLatCapN * Constants::FrontLatSquatLimitFrac)
                    {
                        // Limit squat to preserve front-axle corner-exit lateral grip.
                        const double MaxSquatN = FMath::Max(0.,
                            BaseFrontN - (FrontLatDemandN / FMath::Max(Constants::MinFrontMuFloor,
                                Env.Mu * LoadMu(BaseFrontN * .5, Env) * LatUse * Constants::FrontLatSquatLimitFrac)));
                        const double FrontLimitedAx = (MaxSquatN * Wb) / FMath::Max(1., Mass * CgH);
                        CandidateAx = FMath::Min(CandidateAx, FMath::Max(0., FrontLimitedAx));
                    }
                }
                Ax = CandidateAx;
            }
            return Ax;
        }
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
        const double VkI = bUse3D ? VertK[I] : 0.;
        const double VkPrev = bUse3D ? VertK[Prev] : 0.;
        const double PhiI = bUse3D ? Camber[I] : 0.;
        const double PhiPrev = bUse3D ? Camber[Prev] : 0.;
        const double A0 = BrakeAccelAt(V, KI, SI, VkI, PhiI);
        const double VEst = FMath::Sqrt(FMath::Max(0., V * V + 2. * Ds * A0));
        const double AMid = BrakeAccelAt(.5 * (V + VEst), .5 * (KI + KPrev), .5 * (SI + SPrev), .5 * (VkI + VkPrev), .5 * (PhiI + PhiPrev));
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
        const double VkI = bUse3D ? VertK[I] : 0.;
        const double VkNext = bUse3D ? VertK[Next] : 0.;
        const double PhiI = bUse3D ? Camber[I] : 0.;
        const double PhiNext = bUse3D ? Camber[Next] : 0.;
        const double CdI = InwardCamberDropRate.IsValidIndex(I) ? InwardCamberDropRate[I] : 0.;
        const double CdNext = InwardCamberDropRate.IsValidIndex(Next) ? InwardCamberDropRate[Next] : 0.;
        const double A0 = DriveAccelAt(V, KI, SI, VkI, PhiI, CdI);
        const double VEst = FMath::Sqrt(FMath::Max(0., V * V + 2. * Ds * A0));
        const double AMid = DriveAccelAt(.5 * (V + VEst), .5 * (KI + KNext), .5 * (SI + SNext), .5 * (VkI + VkNext), .5 * (PhiI + PhiNext), .5 * (CdI + CdNext));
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
    double MaxSpeedMps, const TArray<double>* Grades, const TArray<double>* VerticalCurvInvM,
    const TArray<double>* LeftExitKerbBonusM, const TArray<double>* RightExitKerbBonusM,
    const TArray<double>* CamberRad)
{
    FRouteBrakePlan Plan;
    const int32 N = CenterPointsM.Num();
    if (N < 3 || CenterStationsM.Num() < N) return Plan;

    TArray<FVector2D> LinePts;
    TArray<double> Offsets, SignedCurv;
    SolveOutInOutLine(CenterPointsM, HalfWidthsM, LeftKerbBonusM, RightKerbBonusM, LineCfg,
        LinePts, Offsets, SignedCurv, LeftExitKerbBonusM, RightExitKerbBonusM);
    if (LinePts.Num() != N) return Plan;

    TArray<double> AbsCurv;
    AbsCurv.SetNum(N);
    for (int32 I = 0; I < N; ++I) AbsCurv[I] = FMath::Abs(SignedCurv[I]);

    TArray<double> Speeds, Accels;
    SolveSpeedProfile(LinePts, AbsCurv, Env, SpeedCfg, DriveForceN, ResistanceN, MaxSpeedMps, Speeds, Accels,
        Grades, VerticalCurvInvM, CamberRad, &SignedCurv);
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
        S.CamberRad = (CamberRad && CamberRad->IsValidIndex(I)) ? (*CamberRad)[I] : 0.;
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
    const TArray<FBendWindow>& ActiveBends = !Bends.IsEmpty() ? Bends : Plan.Bends;
    if (!Plan.IsValid() || SpeedMps < Constants::MinCueSpeedMps || ActiveBends.IsEmpty()) return Out;

    const double Len = Plan.CenterlineLengthM;
    auto WrapStation = [Len](double S) -> double
    {
        double W = FMath::Fmod(S, Len);
        if (W < 0.) W += Len;
        return W;
    };
    auto SignedForwardM = [Len](double FromS, double ToS) -> double
    {
        double D = FMath::Fmod(ToS - FromS, Len);
        if (D > 0.5 * Len) D -= Len;
        else if (D < -0.5 * Len) D += Len;
        return D;
    };

    const double Station = WrapStation(CenterStationM);
    const double LeadS = FMath::Max(0., FiniteOr(ReactionTimeS, BrakeCueCalibration::DefaultLeadTimeS));
    const double NetAccelMps2 = FMath::Max(0., FiniteOr(CurrentAccelMps2, 0.));
    const double VEff = SpeedMps + LeadS * NetAccelMps2;
    const double GripScale = FMath::Clamp(
        FiniteOr(LiveGripScale, 1.0),
        Constants::MinCueGripScale, Constants::MaxCueGripScale);
    const double PrepareHorizonM = FMath::Clamp(
        BrakeCueCalibration::PrepareTimeHorizonS * SpeedMps,
        BrakeCueCalibration::PrepareHorizonMinM,
        BrakeCueCalibration::PrepareHorizonMaxM);

    const double PlanLatUse = FMath::Max(Constants::MinUseFactor, FiniteOr(Plan.SpeedConfig.LateralUse, BrakeCueCalibration::PlanLateralUse));
    const double PlanBrkUse = FMath::Max(Constants::MinUseFactor, FiniteOr(Plan.SpeedConfig.BrakeUse, BrakeCueCalibration::PlanBrakeUse));
    const double LatRatio = FMath::Clamp(FiniteOr(CueLateralUse, PlanLatUse), Constants::MinCueUseFactor, 1.0) / PlanLatUse;
    const double BrkRatio = FMath::Clamp(FiniteOr(CueBrakeUse, PlanBrkUse), Constants::MinCueUseFactor, 1.0) / PlanBrkUse;
    const double GripSpeedScale = (GripScale < BrakeCueCalibration::GripDegradeThreshold)
        ? FMath::Sqrt(GripScale)
        : 1.0;

    FBrakeEnvelope CueEnv = Plan.Envelope;
    CueEnv.Mu = FMath::Clamp(Plan.Envelope.Mu * GripScale, Constants::MinCueGripScale, Constants::MaxCueMu);
    CueEnv.LateralUse = FMath::Clamp(FiniteOr(CueLateralUse, PlanLatUse), Constants::MinCueUseFactor, 1.0);
    CueEnv.BrakeUse = FMath::Clamp(FiniteOr(CueBrakeUse, PlanBrkUse), Constants::MinCueUseFactor, 1.0);
    CueEnv.DownforceUse = Plan.SpeedConfig.DownforceUse;
    CueEnv.ReactionTimeS = LeadS;

    const double StationGrade = Plan.GradeAtCenterStationM(Station);
    const int32 N = Plan.Samples.Num();
    double BestScore = TNumericLimits<double>::Max();

    for (int32 Bi = 0; Bi < ActiveBends.Num(); ++Bi)
    {
        const FBendWindow& B = ActiveBends[Bi];
        // Locate the solved High-tier apex (minimum target speed sample) inside [EntryM, ExitM].
        int32 ApexIdx = INDEX_NONE;
        double MinSpeed = TNumericLimits<double>::Max();
        const bool bWraps = B.EntryM > B.ExitM;
        for (int32 I = 0; I < N; ++I)
        {
            const double Cs = Plan.Samples[I].CenterStationM;
            const bool bInBend = bWraps ? (Cs >= B.EntryM || Cs <= B.ExitM) : (Cs >= B.EntryM && Cs <= B.ExitM);
            if (bInBend && Plan.Samples[I].TargetSpeedMps < MinSpeed)
            {
                MinSpeed = Plan.Samples[I].TargetSpeedMps;
                ApexIdx = I;
            }
        }
        if (ApexIdx == INDEX_NONE) continue;

        const FRouteSample& Apex = Plan.Samples[ApexIdx];
        const double AheadToApexM = SignedForwardM(Station, Apex.CenterStationM);
        const double AheadToEntryM = SignedForwardM(Station, B.EntryM);
        if (AheadToApexM <= 0. || AheadToEntryM > BrakeCueCalibration::MaxBendLookaheadM) continue;

        // Scan backward from apex past any constant-speed corner arc to locate
        // the solved 3D braking initiation station for this corner.
        int32 BrakeStartIdx = ApexIdx;
        bool bEnteredBraking = false;
        int32 NonBrakingRun = 0;
        const int32 MaxScan = FMath::Max(20, N / 4);
        const double EntryBackLimitM = FMath::Max(Constants::MinEntryBackScanM,
            FMath::Max(0., SignedForwardM(B.EntryM, Apex.CenterStationM)) + Constants::EntryBackMarginM);
        double ScannedM = 0.;
        for (int32 Back = 0; Back < MaxScan; ++Back)
        {
            const int32 Idx = (ApexIdx - Back + N) % N;
            const bool bHardBrk = Plan.Samples[Idx].bBrakingZone;
            const bool bAnyBrk = bHardBrk || Plan.Samples[Idx].PlannedAccelMps2 < Constants::MildBrakingAccelMps2;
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

        // Penalize pinched-inside entries only near turn-in (< PinchedEntryWindowM).
        const double Sign = B.SignedAngleRad >= 0. ? 1. : -1.;
        const double LineRadiusM = 1. / FMath::Max(Constants::MinCurvInvM, Apex.CurvatureInvM);
        const double PinchedInsideM = (AheadToApexM < BrakeCueCalibration::PinchedEntryWindowM)
            ? FMath::Clamp((OffsetM - Apex.LateralOffsetM) * Sign, 0., Constants::MaxPinchedInsideM)
            : 0.;
        const double PinchedSpeedScale = (PinchedInsideM > Constants::PinchedActiveEpsM && LineRadiusM < Constants::PinchedMaxRadiusM)
            ? FMath::Clamp(
                FMath::Sqrt(FMath::Max(Constants::MinEffectiveRadiusM, LineRadiusM - PinchedInsideM) / LineRadiusM),
                Constants::MinPinchedSpeedScale, 1.0)
            : 1.0;

        const double ApexSpeedScale = GripSpeedScale * PinchedSpeedScale * FMath::Sqrt(LatRatio);
        const double CurveSpeedScale = GripSpeedScale * PinchedSpeedScale * FMath::Sqrt(FMath::Min(LatRatio, BrkRatio));
        const double GoalMps = Apex.TargetSpeedMps * ApexSpeedScale;
        const double VStart = Plan.Samples[BrakeStartIdx].TargetSpeedMps * CurveSpeedScale;

        // Intersect VEff directly against the solved 3D forward-backward braking curve:
        // Case A (VEff <= VStart): normal approach / standing start / lift-and-coast -> interpolate S_cross on 3D ramp.
        // Case B (VEff > VStart): slipstream / overspeed / degraded grip -> extrapolate ahead with 3D longitudinal grade.
        double Margin = 0.;
        if (VEff <= GoalMps)
        {
            Margin = AheadToApexM - LeadS * SpeedMps;
        }
        else if (VEff <= VStart && BrakeStartIdx != ApexIdx)
        {
            double SCross = Apex.CenterStationM;
            int32 Idx = BrakeStartIdx;
            for (int32 Step = 0; Step < N && Idx != ApexIdx; ++Step)
            {
                const int32 NextIdx = (Idx + 1) % N;
                const double V0 = Plan.Samples[Idx].TargetSpeedMps * CurveSpeedScale;
                const double V1 = Plan.Samples[NextIdx].TargetSpeedMps * CurveSpeedScale;
                if (V1 <= VEff)
                {
                    const double Alpha = (V0 > V1 + Constants::RampSpeedEpsMps)
                        ? FMath::Clamp((V0 - VEff) / (V0 - V1), 0., 1.)
                        : 0.;
                    const double S0 = Plan.Samples[Idx].CenterStationM;
                    const double DS = SignedForwardM(S0, Plan.Samples[NextIdx].CenterStationM);
                    SCross = WrapStation(S0 + Alpha * DS);
                    break;
                }
                Idx = NextIdx;
            }
            Margin = SignedForwardM(Station, SCross) - LeadS * SpeedMps;
        }
        else
        {
            const double AvgGrade = 0.5 * (StationGrade + Plan.Samples[BrakeStartIdx].Grade);
            const double LocalGradeDeg = FMath::RadiansToDegrees(FMath::Atan(AvgGrade));
            const double ExtraM = StopDistanceM(CueEnv, VEff, VStart, Plan.SpeedConfig.BrakeDeploy, 1.0, LocalGradeDeg);
            Margin = SignedForwardM(Station, BrakeStartM) - ExtraM - LeadS * SpeedMps;
        }

        if (Margin > PrepareHorizonM) continue;
        // Bounded anti-flicker hysteresis (BrakeReleaseHysteresisM = 6 m) eliminates permanent red latch.
        const bool bShouldBrake = (SpeedMps > GoalMps + BrakeCueCalibration::BrakeSpeedExcessMps)
            && (Margin <= 0. || (PreviousTurn == Bi + 1 && Margin <= BrakeCueCalibration::BrakeReleaseHysteresisM));
        const double Score = bShouldBrake ? (FMath::Min(0., Margin) - Constants::ActiveBrakeScoreBias) : FMath::Max(0., Margin);
        if (Score >= BestScore) continue;

        BestScore = Score;
        Out.Turn = Bi + 1;
        Out.bRight = B.SignedAngleRad > 0.;
        Out.bBrake = bShouldBrake;
        Out.TargetKph = GoalMps * Constants::MpsToKph;
        Out.MarginM = Margin;
        Out.DistanceToCornerM = FMath::Max(0., AheadToApexM);
        Out.BrakePointStationM = BrakeStartM;
        Out.ApexStationM = Apex.CenterStationM;
        Out.PrepareHorizonM = PrepareHorizonM;
    }
    return Out;
}
}
