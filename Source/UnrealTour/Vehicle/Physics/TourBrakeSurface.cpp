#include "TourBrakeSurface.h"

namespace TourBrakeSurface
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double Smooth01(double X)
{
    const double C = FMath::Clamp(X, 0., 1.);
    return C * C * (3. - 2. * C);
}

const FSurfaceBrakeSpec& SpecAt(int32 Index)
{
    static const FSurfaceBrakeSpec Table[SurfaceCount] = {
        // DryAsphalt
        {1.00, .013, .85, 80., 0.0, .60, 0.0, 1.00, 0.00, 0.00, 0.00},
        // WetAsphalt
        {.92 / 1.22, .016, .85, 65., 0.0, .60, 0.0, 1.00, 0.00, 0.00, 0.00},
        // StandingWater
        {.58, .020, .72, 55., 0.0, .60, 0.0, 1.04, 0.00, 0.00, 0.00},
        // Kerb (Wave 1B: WetnessDerate = 0.58 = 1 - 0.42 KerbWetSensitivity)
        {1.08 / 1.22, .015, .58, 80., 380.0, .60, 0.0, .95, 0.00, 0.00, 0.00},
        // Painted (Wave 1B: WetnessDerate = 0.57 = 1 - 0.43 PaintedWetSensitivity)
        {.84, .013, .57, 75., 0.0, .60, 0.0, 1.00, 0.00, 0.00, 0.00},
        // Gravel
        {.60 / 1.22, .060, .70, 80., 0.0, .55, .55, .55, .08, .10, .015},
        // Grass
        {.50 / 1.22, .045, .70, 80., 0.0, .55, .50, .60, .10, .08, .010},
        // Debris
        {.72, .020, .72, 70., 0.0, .60, 0.02, .65, .06, .00, .020}
    };
    return Table[FMath::Clamp(Index, 0, SurfaceCount - 1)];
}
}

const FSurfaceBrakeSpec& Lookup(EBrakeSurface Surface)
{
    return SpecAt(int32(Surface));
}

const TCHAR* SurfaceName(EBrakeSurface Surface)
{
    switch (Surface)
    {
    case EBrakeSurface::DryAsphalt: return TEXT("dry");
    case EBrakeSurface::WetAsphalt: return TEXT("wet");
    case EBrakeSurface::StandingWater: return TEXT("standing_water");
    case EBrakeSurface::Kerb: return TEXT("kerb");
    case EBrakeSurface::Painted: return TEXT("painted");
    case EBrakeSurface::Gravel: return TEXT("gravel");
    case EBrakeSurface::Grass: return TEXT("grass");
    case EBrakeSurface::Debris: return TEXT("debris");
    default: return TEXT("unknown");
    }
}

double SurfaceMuFor(EBrakeSurface Surface, double Wetness, double SpeedMps, bool& bOutHydroplane)
{
    bOutHydroplane = false;
    const FSurfaceBrakeSpec& Spec = Lookup(Surface);
    const double W = FMath::Clamp(FiniteOr(Wetness, 0.), 0., 1.);
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    double Mu = Spec.MuScale;
    if (Surface == EBrakeSurface::DryAsphalt)
        Mu *= FMath::Lerp(1., Lookup(EBrakeSurface::WetAsphalt).MuScale, W * Spec.WetnessDerate);
    else if (Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::StandingWater)
        Mu *= 1. - .15 * W;
    else if (Surface == EBrakeSurface::Kerb || Surface == EBrakeSurface::Painted)
        Mu *= FMath::Lerp(1., Spec.WetnessDerate, W);
    else
        Mu *= FMath::Lerp(1., Spec.WetnessDerate, W);

    // Wave 1B: Route hydroplaning strictly through Wave 0 SSOT TourWetPhysics (NASA TN D-2056).
    if ((Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::StandingWater) && W > 1.e-6)
    {
        const double ProxyDepthMm = (Surface == EBrakeSurface::StandingWater)
            ? (Constants::LegacyStandingWaterDepthMm * W)
            : (Constants::LegacyWetFilmDepthMm * W);
        const TourWetPhysics::FTireWetDrainSpec DefaultSpec = TourWetPhysics::FTireWetDrainSpec::RoadSport();
        const TourWetPhysics::FHydroplaningResult Hydro = TourWetPhysics::EvaluateHydroplaning(
            V, ProxyDepthMm, DefaultSpec.NominalPressureKPa,
            Constants::DefaultNominalLoadN, Constants::DefaultNominalLoadN, DefaultSpec);
        Mu *= Hydro.GripScale;
        bOutHydroplane = Hydro.HydroplaneFactor > Constants::HydroplaneWarnFactor;
    }
    return FMath::Clamp(Mu, .05, 1.5);
}

double GradientAccelMps2(double GradientDeg, double CrossSlopeDeg)
{
    const double G = FMath::DegreesToRadians(FMath::Clamp(FiniteOr(GradientDeg, 0.), -45., 45.));
    const double C = FMath::DegreesToRadians(FMath::Clamp(FiniteOr(CrossSlopeDeg, 0.), -45., 45.));
    // Positive gradient (uphill) increases normal load and adds deceleration;
    // downhill is negative. Cross slope gives a lateral acceleration.
    return 9.81 * FMath::Sin(G) + 9.81 * FMath::Sin(C) * 0.;
}

void ResetState(FState& State)
{
    State = FState{};
    State.bInitialized = true;
}

FEnvironmentOutput Evaluate(const FEnvironment& Env, double SpeedMps, const double LoadN[4])
{
    FEnvironmentOutput Out;
    const double V = FMath::Abs(FiniteOr(SpeedMps, 0.));
    const double Wet = FMath::Clamp(FiniteOr(Env.Wetness, 0.), 0., 1.);
    const double ScalarDebris = FMath::Clamp(FiniteOr(Env.Debris, 0.), 0., 1.);
    const double Grad = FMath::DegreesToRadians(FMath::Clamp(FiniteOr(Env.GradientDeg, 0.), -45., 45.));
    const double Cross = FMath::DegreesToRadians(FMath::Clamp(FiniteOr(Env.CrossSlopeDeg, 0.), -45., 45.));
    Out.NormalLoadScale = FMath::Clamp(FMath::Cos(Grad) * FMath::Cos(Cross), .3, 1.2);
    Out.GradeAccelMps2 = 9.81 * FMath::Sin(Grad);
    Out.LateralGradeAccelMps2 = 9.81 * FMath::Sin(Cross);
    Out.WaterFilm = Wet;
    double MaxWheelWet = Wet;
    double WorstDebris = 0.;
    double MinDebrisGrip = 1.;
    double MinDebrisCooling = 1.;
    bool bAnyHydro = false;
    bool bAnyFlat = false;
    for (int32 I = 0; I < 4; ++I)
    {
        const EBrakeSurface Surface = static_cast<EBrakeSurface>(FMath::Clamp(Env.Surface[I], 0, SurfaceCount - 1));
        const FSurfaceBrakeSpec& Spec = Lookup(Surface);
        const double WheelWet = (FMath::IsFinite(Env.WheelWetness[I]) && Env.WheelWetness[I] >= 0.)
            ? FMath::Clamp(Env.WheelWetness[I], 0., 1.)
            : Wet;
        MaxWheelWet = FMath::Max(MaxWheelWet, WheelWet);
        const double WheelV = (FMath::IsFinite(Env.WheelSpeedMps[I]) && Env.WheelSpeedMps[I] >= 0.)
            ? FMath::Abs(Env.WheelSpeedMps[I])
            : V;
        const bool bHasExplicitDepth = FMath::IsFinite(Env.WheelWaterDepthMm[I]) && Env.WheelWaterDepthMm[I] >= 0.;
        const double DepthMm = bHasExplicitDepth
            ? Env.WheelWaterDepthMm[I]
            : ((Surface == EBrakeSurface::StandingWater)
                ? (Constants::LegacyStandingWaterDepthMm * WheelWet)
                : ((Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::DryAsphalt) && WheelWet > 1.e-6
                    ? (Constants::LegacyWetFilmDepthMm * WheelWet)
                    : 0.0));
        Out.WheelWaterDepthMm[I] = DepthMm;

        // Base surface mu (without duplicate hydroplaning; NASA TN D-2056 applied once below).
        double SurfMu = Spec.MuScale;
        if (WheelWet > 0.)
        {
            if (Surface == EBrakeSurface::DryAsphalt)
                SurfMu *= FMath::Lerp(1., Lookup(EBrakeSurface::WetAsphalt).MuScale, WheelWet * Spec.WetnessDerate);
            else if (Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::StandingWater)
                SurfMu *= 1. - .15 * WheelWet;
            else
                SurfMu *= FMath::Lerp(1., Spec.WetnessDerate, WheelWet);
        }

        // Single-source NASA TN D-2056 hydroplaning evaluation (zero overhead when DepthMm == 0).
        const double Load = LoadN ? FMath::Max(0., FiniteOr(LoadN[I], 0.)) : 0.;
        if (DepthMm > 1.e-6 && WheelV > 1.e-3)
        {
            const double PressKPa = (FMath::IsFinite(Env.WheelPressureKPa[I]) && Env.WheelPressureKPa[I] > 1.0)
                ? Env.WheelPressureKPa[I]
                : Env.DrainSpec.NominalPressureKPa;
            const double NomLoad = (FMath::IsFinite(Env.NominalLoadN[I]) && Env.NominalLoadN[I] > 100.0)
                ? Env.NominalLoadN[I]
                : Constants::DefaultNominalLoadN;
            const double EffLoad = (Load > 1.0) ? Load : NomLoad;
            const TourWetPhysics::FHydroplaningResult Hydro = TourWetPhysics::EvaluateHydroplaning(
                WheelV, DepthMm, PressKPa, EffLoad, NomLoad, Env.DrainSpec);
            Out.HydroplaneFactor[I]     = Hydro.HydroplaneFactor;
            Out.HydroplaneGripScale[I]  = Hydro.GripScale;
            Out.HydroplaneTrailScale[I] = Hydro.AlignTrailScale;
            SurfMu *= Hydro.GripScale;
            if (Hydro.HydroplaneFactor > Constants::HydroplaneWarnFactor)
            {
                bAnyHydro = true;
            }
        }
        else
        {
            Out.HydroplaneFactor[I]     = 0.0;
            Out.HydroplaneGripScale[I]  = 1.0;
            Out.HydroplaneTrailScale[I] = 1.0;
        }

        if (Env.WheelRubberDensity[I] > 1.e-6
            && (Surface == EBrakeSurface::DryAsphalt || Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::StandingWater))
        {
            SurfMu *= TourWetPhysics::RubberLineWetFactor(Env.WheelRubberDensity[I], DepthMm);
        }
        SurfMu = FMath::Clamp(SurfMu, .05, 1.5);
        Out.SurfaceMu[I] = SurfMu;
        Out.Rolling[I] = Spec.Rolling * (1. + .15 * WheelWet);
        const double D = (FMath::IsFinite(Env.WheelDebris[I]) && Env.WheelDebris[I] >= 0.)
            ? FMath::Clamp(Env.WheelDebris[I], 0., 1.)
            : ScalarDebris;
        Out.WheelDebris[I] = D;
        Out.WheelDebrisGripScale[I] = FMath::Clamp(
            1. - Constants::DebrisMaxGripLoss * D, Constants::DebrisMinGripScale, 1.);
        Out.WheelDebrisCoolingScale[I] = FMath::Clamp(
            1. - Constants::DebrisMaxCoolingLoss * D, Constants::DebrisMinCoolingScale, 1.);
        WorstDebris = FMath::Max(WorstDebris, D);
        MinDebrisGrip = FMath::Min(MinDebrisGrip, Out.WheelDebrisGripScale[I]);
        MinDebrisCooling = FMath::Min(MinDebrisCooling, Out.WheelDebrisCoolingScale[I]);
        const double Flat = FMath::Clamp(FiniteOr(Env.Flatspot[I], 0.), 0., 1.);
        Out.FlatspotGripScale[I] = FMath::Clamp(1. - .30 * Flat, .60, 1.);
        bAnyFlat = bAnyFlat || Flat > .3;
        // Per-wheel mu: surface * wetness * hydroplaning * per-wheel debris * flatspot * cross-slope load.
        const double CrossScale = FMath::Clamp(1. + (I % 2 == 0 ? -1. : 1.) * FMath::Sin(Cross) * .12, .7, 1.3);
        Out.MuScale[I] = FMath::Clamp(SurfMu * Out.WheelDebrisGripScale[I] * Out.FlatspotGripScale[I] * CrossScale, .05, 1.6);
        Out.bKerb[I] = Surface == EBrakeSurface::Kerb || FMath::Clamp(FiniteOr(Env.Kerb[I], 0.), 0., 1.) > .25;
        if (Out.bKerb[I] && Load > 0.)
        {
            const double KerbWeight = FMath::Clamp(FMath::Max(FiniteOr(Env.Kerb[I], 0.), Surface == EBrakeSurface::Kerb ? 1. : 0.), 0., 1.);
            // Bounded vertical buzz scaled by load and speed.
            const double Amp = 380. * KerbWeight * FMath::Clamp(V / 60., 0., 1.6);
            Out.KerbRumbleForceN[I] = Amp * FMath::Sin(UE_DOUBLE_PI * 2. * (.6 * V) * 0.013) * .25;
        }
    }
    Out.WaterFilm = MaxWheelWet;
    Out.DebrisCoolingScale = MinDebrisCooling;
    Out.DebrisGripScale = MinDebrisGrip;
    Out.bDebrisWarning = WorstDebris > Constants::DebrisWarningThreshold;
    Out.bHydroplaning = bAnyHydro;
    Out.bFlatspotWarning = bAnyFlat;
    return Out;
}

FEnvironmentOutput Step(FState& State, const FStepInput& In)
{
    if (!State.bInitialized) ResetState(State);
    const double Dt = FMath::IsFinite(In.Dt) && In.Dt > 0. ? In.Dt : 0.;
    const double V = FMath::Max(0., FiniteOr(In.SpeedMps, 0.));
    // Option B: Per-wheel dirty-tire contamination pickup on loose surfaces (Gravel/Grass)
    // and distance + slip-scrubbed clearing on clean asphalt / paved runoff / kerb.
    // Zero clock-time clearing while stationary; 0% debris from clean paved runoff.
    double MaxWheelDebris = 0.;
    for (int32 I = 0; I < 4; ++I)
    {
        const EBrakeSurface S = static_cast<EBrakeSurface>(FMath::Clamp(In.Surface[I], 0, SurfaceCount - 1));
        const FSurfaceBrakeSpec& Spec = Lookup(S);
        const double WheelV = (FMath::IsFinite(In.WheelSpeedMps[I]) && In.WheelSpeedMps[I] >= 0.)
            ? FMath::Abs(In.WheelSpeedMps[I])
            : V;
        const double Slip = FMath::Abs(FiniteOr(In.SlipRatio[I], 0.));
        const double Alpha = FMath::Abs(FiniteOr(In.SlipAngleRad[I], 0.));
        if (Dt > 0.)
        {
            if (Spec.DebrisGainPerS > 0.)
            {
                const double Gain = Spec.DebrisGainPerS * FMath::Clamp(
                    WheelV / Constants::DebrisPickupSpeedRefMps, 0., Constants::DebrisPickupMaxSpeedMult);
                State.WheelDebris[I] = FMath::Clamp(State.WheelDebris[I] + Gain * Dt, 0., 1.);
            }
            else if (State.WheelDebris[I] > 0. && WheelV > 0.)
            {
                const double DistM = WheelV * Dt;
                const double SlipMag = FMath::Clamp(
                    Slip + Constants::DebrisLatSlipScrubWeight * Alpha, 0., Constants::DebrisMaxSlipScrubMag);
                const double ScrubMult = 1. + Constants::DebrisSlipScrubGain * SlipMag;
                const double Cleared = (DistM / Constants::DebrisScrubDistanceM) * ScrubMult;
                State.WheelDebris[I] = FMath::Clamp(State.WheelDebris[I] - Cleared, 0., 1.);
            }

            const bool bLocked = Slip > .35 && V > 3.;
            if (bLocked)
            {
                State.LockTime[I] += Dt;
                State.Flatspot[I] = FMath::Clamp(State.Flatspot[I] +
                    (Spec.FlatspotRatePerS > 0. ? Spec.FlatspotRatePerS : .08) * Dt * (Slip / .35), 0., 1.);
            }
            else
            {
                State.LockTime[I] = 0.;
                State.Flatspot[I] = FMath::Clamp(State.Flatspot[I] - .004 * Dt, 0., 1.);
            }
        }
        MaxWheelDebris = FMath::Max(MaxWheelDebris, State.WheelDebris[I]);
    }
    State.Debris = MaxWheelDebris;
    FEnvironment Env;
    Env.Wetness = In.Wetness;
    Env.TrackTempC = In.SurfaceTempC;
    Env.GradientDeg = In.GradientDeg;
    Env.CrossSlopeDeg = In.CrossSlopeDeg;
    Env.Debris = State.Debris;
    Env.DrainSpec = In.DrainSpec;
    for (int32 I = 0; I < 4; ++I)
    {
        Env.WheelDebris[I] = State.WheelDebris[I];
        Env.Surface[I] = In.Surface[I];
        Env.Kerb[I] = In.Kerb[I];
        Env.Flatspot[I] = State.Flatspot[I];
        Env.WheelWetness[I] = In.WheelWetness[I];
        Env.WheelWaterDepthMm[I] = In.WheelWaterDepthMm[I];
        Env.WheelSpeedMps[I] = In.WheelSpeedMps[I];
        Env.WheelPressureKPa[I] = In.WheelPressureKPa[I];
        Env.NominalLoadN[I] = In.NominalLoadN[I];
        Env.WheelRubberDensity[I] = In.WheelRubberDensity[I];
        Env.WheelPaintFraction[I] = In.WheelPaintFraction[I];
    }
    return Evaluate(Env, V, In.LoadN);
}

double BrakingDistanceOnSurfaceM(double V0Mps, double V1Mps, double Mu, double Wetness,
    double GradientDeg, double MassKg, double Crr, double DownArea, double CdA)
{
    const double Mass = FMath::Max(100., FiniteOr(MassKg, 2435.));
    double V = FMath::Max(0., FiniteOr(V0Mps, 0.));
    const double End = FMath::Clamp(FiniteOr(V1Mps, 0.), 0., V);
    if (!(V > End)) return 0.;
    const double Dt = 1. / 120.;
    const double GradeAccel = GradientAccelMps2(GradientDeg, 0.);
    bool bHydro = false;
    const double MuEff = FMath::Max(.05, FiniteOr(Mu, 1.)) *
        SurfaceMuFor(EBrakeSurface::DryAsphalt, Wetness, V, bHydro);
    double X = 0.;
    for (int32 K = 0; K < 120 * 40 && V > End; ++K)
    {
        const double Q = .5 * 1.225 * V * V;
        const double Down = Q * FMath::Max(0., DownArea);
        const double Drag = Q * FMath::Max(0., CdA);
        const double Tire = MuEff * (Mass * 9.81 + Down);
        const double Decel = (Tire + Drag + FMath::Max(0., Crr) * (Mass * 9.81 + Down)) / Mass + GradeAccel;
        const double NewV = FMath::Max(End, V - FMath::Max(.1, Decel) * Dt);
        X += .5 * (V + NewV) * Dt;
        V = NewV;
    }
    return X;
}
}
