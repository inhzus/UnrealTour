#include "TourRoadRoughness.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourRoadRoughness
{
namespace
{
inline double FiniteOr(double Value, double Fallback)
{
    return FMath::IsFinite(Value) ? Value : Fallback;
}

// Deterministic SplitMix64 hash for spectral phase/angle generation.
inline uint64 SplitMix64(uint64& State)
{
    State += 0x9E3779B97F4A7C15ull;
    uint64 Z = State;
    Z = (Z ^ (Z >> 30u)) * 0xBF58476D1CE4E5B9ull;
    Z = (Z ^ (Z >> 27u)) * 0x94D049BB133111EBull;
    return Z ^ (Z >> 31u);
}

inline double Uniform01(uint64& State)
{
    // Top 53 bits -> exact double in [0, 1).
    return static_cast<double>(SplitMix64(State) >> 11u) * (1.0 / 9007199254740992.0);
}

// Exact boxcar Fourier transfer function sinc(theta) = sin(theta) / theta (radians).
inline double SincRad(double Theta)
{
    const double AbsT = FMath::Abs(Theta);
    if (AbsT < 1.0e-6)
    {
        return 1.0 - (Theta * Theta) / 6.0;
    }
    return FMath::Sin(Theta) / Theta;
}
} // namespace

double ReferencePsdM3(ESurfaceClass SurfaceClass)
{
    switch (SurfaceClass)
    {
    case ESurfaceClass::ClassA: return Constants::ClassAPsdM3;
    case ESurfaceClass::ClassB: return Constants::ClassBPsdM3;
    case ESurfaceClass::ClassC: return Constants::ClassCPsdM3;
    case ESurfaceClass::ClassD: return Constants::ClassDPsdM3;
    case ESurfaceClass::Flat:
    default:                    return 0.0;
    }
}

double TheoreticalRmsHeightM(ESurfaceClass SurfaceClass, double MinWavelengthM, double MaxWavelengthM)
{
    const double Gd = ReferencePsdM3(SurfaceClass);
    if (Gd <= 0.0)
    {
        return 0.0;
    }
    const double LambdaMin = FMath::Max(0.05, FiniteOr(MinWavelengthM, Constants::MinWavelengthM));
    const double LambdaMax = FMath::Max(LambdaMin + 0.05, FiniteOr(MaxWavelengthM, Constants::MaxWavelengthM));
    // Exact integral of G_d(n) = G_d(n_0) * (n / n_0)^(-2) over [1/LambdaMax, 1/LambdaMin]:
    // sigma^2 = G_d(n_0) * n_0^2 * (LambdaMax - LambdaMin).
    const double N0 = Constants::ReferenceSpatialFreqCpm;
    const double VarianceM2 = Gd * (N0 * N0) * (LambdaMax - LambdaMin);
    return FMath::Sqrt(FMath::Max(0.0, VarianceM2));
}

ESurfaceClass SurfaceClassFromTrackKind(int32 SurfaceKind, bool bOffTrack)
{
    switch (SurfaceKind)
    {
    case 0: // Dry asphalt
        return bOffTrack ? ESurfaceClass::ClassB : ESurfaceClass::ClassA;
    case 1: // Wet asphalt / paved runoff apron
        return bOffTrack ? ESurfaceClass::ClassB : ESurfaceClass::ClassA;
    case 2: // Physical 3D FIA concrete kerb (already carries physical mesh relief)
        return ESurfaceClass::Flat;
    case 3: // Grass verge
        return ESurfaceClass::ClassC;
    case 4: // Raked FIA Grade 1 pea-gravel trap (ISO Class D, ~14.2 mm RMS)
        return ESurfaceClass::ClassD;
    case 5: // Paved asphalt runoff apron (ISO Class B, ~3.55 mm RMS)
        return ESurfaceClass::ClassB;
    default:
        return ESurfaceClass::Flat;
    }
}

bool ShouldEnableRoadRoughness(const FRoughnessEnvironment& Env)
{
    return !Env.bStraightMode && !Env.bFlatBenchmark && !Env.bPhysicsCompat;
}

bool ShouldEnableRoadRoughness(bool bFlatBenchmark, bool bPhysicsCompat)
{
    const TCHAR* CmdLine = FCommandLine::Get();
    FRoughnessEnvironment Env;
    Env.bStraightMode = FParse::Param(CmdLine, TEXT("TourStraight"))
        || FParse::Param(CmdLine, TEXT("TourStraightTest"));
    Env.bFlatBenchmark = bFlatBenchmark;
    Env.bPhysicsCompat = bPhysicsCompat;
    return ShouldEnableRoadRoughness(Env);
}

FSpectrum FSpectrum::Build(const FRoughnessConfig& Cfg)
{
    FSpectrum Spec;
    Spec.BandCount = Constants::OctaveBandCount;
    Spec.MinWavelengthM = FMath::Max(0.05, FiniteOr(Cfg.MinWavelengthM, Constants::MinWavelengthM));
    Spec.MaxWavelengthM = FMath::Max(Spec.MinWavelengthM + 0.05, FiniteOr(Cfg.MaxWavelengthM, Constants::MaxWavelengthM));
    Spec.Seed = Cfg.Seed;

    const double NMin = 1.0 / Spec.MaxWavelengthM;
    const double NMax = 1.0 / Spec.MinWavelengthM;
    const double Ratio = NMax / NMin;
    const double N0 = Constants::ReferenceSpatialFreqCpm;
    const double TwoPi = 2.0 * UE_DOUBLE_PI;
    // Golden-angle quasirandom step in [0, pi) keeps wavevectors well-distributed
    // isotropically without aligning any long-wavelength mode onto the X or Y axis.
    constexpr double GoldenAngleRad = UE_DOUBLE_PI * 0.6180339887498948482;

    uint64 Rng = Spec.Seed ^ 0xA5A5A5A55A5A5A5Aull;
    for (int32 Band = 0; Band < Spec.BandCount; ++Band)
    {
        const double FracLo = static_cast<double>(Band) / static_cast<double>(Spec.BandCount);
        const double FracHi = static_cast<double>(Band + 1) / static_cast<double>(Spec.BandCount);
        const double NLo = NMin * FMath::Pow(Ratio, FracLo);
        const double NHi = NMin * FMath::Pow(Ratio, FracHi);
        const double NCenter = FMath::Sqrt(NLo * NHi);

        // Exact band variance per unit G_d(n_0) for w = 2:
        // int_{NLo}^{NHi} (n / n_0)^(-2) dn = n_0^2 * (1/NLo - 1/NHi).
        const double UnitVariance = (N0 * N0) * ((1.0 / NLo) - (1.0 / NHi));
        const double UnitAmp = FMath::Sqrt(2.0 * FMath::Max(0.0, UnitVariance));

        // Base quasirandom heading + small seeded jitter, keeping headings away from
        // degenerate axis-normal angles so any 1D straight slice preserves full RMS.
        constexpr double HeadingJitterSpanRad = 0.14; // [Tuned] rad (~8 deg) spectral heading jitter span
        constexpr double HeadingBaseOffsetRad = 0.23; // [Tuned] rad (~13.2 deg) non-axis-aligned base phase
        const double Jitter = (Uniform01(Rng) - 0.5) * HeadingJitterSpanRad;
        double Heading = FMath::Fmod(HeadingBaseOffsetRad + static_cast<double>(Band) * GoldenAngleRad + Jitter, UE_DOUBLE_PI);
        if (Heading < 0.0)
        {
            Heading += UE_DOUBLE_PI;
        }
        // Keep >= ~10 deg away from exact 0, pi/2, pi to avoid 0-projection straight-line slices.
        constexpr double AxisGuardRad = 0.175;
        if (Heading < AxisGuardRad)
        {
            Heading = AxisGuardRad;
        }
        else if (Heading > UE_DOUBLE_PI - AxisGuardRad)
        {
            Heading = UE_DOUBLE_PI - AxisGuardRad;
        }
        else if (FMath::Abs(Heading - (0.5 * UE_DOUBLE_PI)) < AxisGuardRad)
        {
            Heading = (Heading >= 0.5 * UE_DOUBLE_PI)
                ? (0.5 * UE_DOUBLE_PI + AxisGuardRad)
                : (0.5 * UE_DOUBLE_PI - AxisGuardRad);
        }

        const double KMag = TwoPi * NCenter;
        Spec.SpatialFreqCpm[Band] = NCenter;
        Spec.KxRadPerM[Band] = KMag * FMath::Cos(Heading);
        Spec.KyRadPerM[Band] = KMag * FMath::Sin(Heading);
        Spec.PhaseRad[Band] = TwoPi * Uniform01(Rng);
        Spec.UnitPsdAmp[Band] = UnitAmp;
    }

    return Spec;
}

const FSpectrum& DefaultSpectrum()
{
    static const FSpectrum Instance = FSpectrum::Build(FRoughnessConfig{});
    return Instance;
}

FRoughnessSample EvaluateWorld(double WorldXM, double WorldYM,
    const FVector2D& LongAxis2D, ESurfaceClass SurfaceClass,
    const FRoughnessConfig& Cfg, const FSpectrum& Spectrum)
{
    FRoughnessSample Out;
    if (!Cfg.bEnabled || SurfaceClass == ESurfaceClass::Flat)
    {
        return Out;
    }

    const double Scale = FMath::Clamp(FiniteOr(Cfg.AmplitudeScale, 1.0), 0.0, Constants::MaxAmplitudeScale);
    const double Gd = ReferencePsdM3(SurfaceClass);
    if (Scale <= 0.0 || Gd <= 0.0)
    {
        return Out;
    }

    const double X = FiniteOr(WorldXM, 0.0);
    const double Y = FiniteOr(WorldYM, 0.0);

    // Orthonormal 2D wheel contact-patch frame (Long = rolling axis, Lat = lateral axis).
    double Lx = FiniteOr(LongAxis2D.X, 1.0);
    double Ly = FiniteOr(LongAxis2D.Y, 0.0);
    const double LenSq = Lx * Lx + Ly * Ly;
    if (LenSq > 1.0e-12)
    {
        const double InvLen = FMath::InvSqrt(LenSq);
        Lx *= InvLen;
        Ly *= InvLen;
    }
    else
    {
        Lx = 1.0;
        Ly = 0.0;
    }
    const double Wx = -Ly;
    const double Wy = Lx;

    const double HalfPatchL = 0.5 * FMath::Max(0.0, FiniteOr(Cfg.PatchLengthM, Constants::DefaultPatchLengthM));
    const double HalfPatchW = 0.5 * FMath::Max(0.0, FiniteOr(Cfg.PatchWidthM, Constants::DefaultPatchWidthM));
    const double GainM = FMath::Sqrt(Gd) * Scale;

    double HeightM = 0.0;
    double dHdX = 0.0;
    double dHdY = 0.0;

    const int32 Count = FMath::Clamp(Spectrum.BandCount, 0, Constants::OctaveBandCount);
    for (int32 Band = 0; Band < Count; ++Band)
    {
        const double Kx = Spectrum.KxRadPerM[Band];
        const double Ky = Spectrum.KyRadPerM[Band];

        // Exact 2D rectangular tire contact-patch enveloping filter:
        // average of cos(k . (p + u*L + v*W) + phi) over [-L/2, +L/2] x [-W/2, +W/2].
        const double Kl = Kx * Lx + Ky * Ly;
        const double Kw = Kx * Wx + Ky * Wy;
        const double PatchFilter = SincRad(Kl * HalfPatchL) * SincRad(Kw * HalfPatchW);
        const double Amp = GainM * Spectrum.UnitPsdAmp[Band] * PatchFilter;

        const double Arg = Kx * X + Ky * Y + Spectrum.PhaseRad[Band];
        double SinVal = 0.0;
        double CosVal = 0.0;
        FMath::SinCos(&SinVal, &CosVal, Arg);

        HeightM += Amp * CosVal;
        dHdX -= Amp * Kx * SinVal;
        dHdY -= Amp * Ky * SinVal;
    }

    const double InvNorm = FMath::InvSqrt(1.0 + dHdX * dHdX + dHdY * dHdY);
    Out.HeightM = HeightM;
    Out.dHdX = dHdX;
    Out.dHdY = dHdY;
    Out.Normal = FVector(-dHdX * InvNorm, -dHdY * InvNorm, InvNorm);
    Out.SlopeRad = FMath::Acos(FMath::Clamp(Out.Normal.Z, -1.0, 1.0));
    return Out;
}

FRoughnessSample EvaluateWorld(double WorldXM, double WorldYM,
    const FVector2D& LongAxis2D, ESurfaceClass SurfaceClass,
    const FRoughnessConfig& Cfg)
{
    const FSpectrum& Def = DefaultSpectrum();
    if (Cfg.Seed == Def.Seed
        && FMath::Abs(Cfg.MinWavelengthM - Def.MinWavelengthM) < 1.0e-9
        && FMath::Abs(Cfg.MaxWavelengthM - Def.MaxWavelengthM) < 1.0e-9)
    {
        return EvaluateWorld(WorldXM, WorldYM, LongAxis2D, SurfaceClass, Cfg, Def);
    }
    const FSpectrum Custom = FSpectrum::Build(Cfg);
    return EvaluateWorld(WorldXM, WorldYM, LongAxis2D, SurfaceClass, Cfg, Custom);
}

FRoughnessSample EvaluateTrack(double StationM, double LateralM,
    ESurfaceClass SurfaceClass, const FRoughnessConfig& Cfg)
{
    return EvaluateWorld(StationM, LateralM, FVector2D(1.0, 0.0), SurfaceClass, Cfg);
}

FRoughnessSample EvaluatePointUnfiltered(double WorldXM, double WorldYM,
    ESurfaceClass SurfaceClass, const FRoughnessConfig& Cfg)
{
    FRoughnessConfig Unfiltered = Cfg;
    Unfiltered.PatchLengthM = 0.0;
    Unfiltered.PatchWidthM = 0.0;
    return EvaluateWorld(WorldXM, WorldYM, FVector2D(1.0, 0.0), SurfaceClass, Unfiltered);
}
} // namespace TourRoadRoughness
