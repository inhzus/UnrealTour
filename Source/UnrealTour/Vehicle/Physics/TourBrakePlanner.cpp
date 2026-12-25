#include "TourBrakePlanner.h"

namespace TourBrakePlanner
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double LoadMu(double LoadPerWheel, const FBrakeEnvelope& Env)
{
    const double Ref = FMath::Max(1., FiniteOr(Env.LoadRefN, 6600.));
    return FMath::Clamp(1. - FMath::Max(0., Env.LoadSlope) * (LoadPerWheel / Ref - 1.),
        Env.LoadClampMin, Env.LoadClampMax);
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
    const double TorqueFrontN = 2. * FMath::Max(0., Env.BrakeTorqueFrontNm) / .35;
    const double TorqueRearN = 2. * FMath::Max(0., Env.BrakeTorqueRearNm) / .35;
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
}
