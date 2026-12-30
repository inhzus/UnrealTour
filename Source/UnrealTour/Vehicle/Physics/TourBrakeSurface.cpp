#include "TourBrakeSurface.h"

namespace TourBrakeSurface
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

constexpr FSurfaceBrakeSpec MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId Id)
{
    const TourSurfaceTable::FSurfaceRow& R = TourSurfaceTable::GetRow(Id);
    return {
        R.DryMuRatio,
        R.RollingCrr,
        R.WetRetain,
        R.HydroplaneSpeedMps,
        R.KerbRumbleAmpN,
        R.KerbFreqHzPerMps,
        R.DebrisGainPerS,
        R.CoolingScale,
        R.LockFrictionLoss,
        R.FlatspotRatePerS,
        R.FlatspotRecoveryPerS
    };
}

const FSurfaceBrakeSpec& SpecAt(int32 Index)
{
    static constexpr FSurfaceBrakeSpec Table[SurfaceCount] = {
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::DryAsphalt),    // 0
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::WetAsphalt),    // 1
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::StandingWater), // 2
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::Kerb),          // 3
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::PaintedLine),   // 4
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::Gravel),        // 5
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::Grass),         // 6
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::Debris),        // 7
        MakeBrakeSpec(TourSurfaceTable::ETourSurfaceId::PavedRunoff)    // 8
    };
    return Table[FMath::Clamp(Index, 0, SurfaceCount - 1)];
}
}

TourSurfaceTable::ETourSurfaceId ToSurfaceId(EBrakeSurface Surface)
{
    switch (Surface)
    {
    case EBrakeSurface::WetAsphalt:    return TourSurfaceTable::ETourSurfaceId::WetAsphalt;
    case EBrakeSurface::StandingWater: return TourSurfaceTable::ETourSurfaceId::StandingWater;
    case EBrakeSurface::Kerb:          return TourSurfaceTable::ETourSurfaceId::Kerb;
    case EBrakeSurface::Painted:       return TourSurfaceTable::ETourSurfaceId::PaintedLine;
    case EBrakeSurface::Gravel:        return TourSurfaceTable::ETourSurfaceId::Gravel;
    case EBrakeSurface::Grass:         return TourSurfaceTable::ETourSurfaceId::Grass;
    case EBrakeSurface::Debris:        return TourSurfaceTable::ETourSurfaceId::Debris;
    case EBrakeSurface::PavedRunoff:   return TourSurfaceTable::ETourSurfaceId::PavedRunoff;
    case EBrakeSurface::DryAsphalt:
    default:                           return TourSurfaceTable::ETourSurfaceId::DryAsphalt;
    }
}

EBrakeSurface FromSurfaceId(TourSurfaceTable::ETourSurfaceId Id)
{
    switch (Id)
    {
    case TourSurfaceTable::ETourSurfaceId::WetAsphalt:    return EBrakeSurface::WetAsphalt;
    case TourSurfaceTable::ETourSurfaceId::Kerb:          return EBrakeSurface::Kerb;
    case TourSurfaceTable::ETourSurfaceId::Grass:         return EBrakeSurface::Grass;
    case TourSurfaceTable::ETourSurfaceId::Gravel:        return EBrakeSurface::Gravel;
    case TourSurfaceTable::ETourSurfaceId::PavedRunoff:   return EBrakeSurface::PavedRunoff;
    case TourSurfaceTable::ETourSurfaceId::PaintedLine:   return EBrakeSurface::Painted;
    case TourSurfaceTable::ETourSurfaceId::StandingWater: return EBrakeSurface::StandingWater;
    case TourSurfaceTable::ETourSurfaceId::Debris:        return EBrakeSurface::Debris;
    case TourSurfaceTable::ETourSurfaceId::DryAsphalt:
    default:                                              return EBrakeSurface::DryAsphalt;
    }
}

const FSurfaceBrakeSpec& Lookup(EBrakeSurface Surface)
{
    return SpecAt(int32(Surface));
}

const TCHAR* SurfaceName(EBrakeSurface Surface)
{
    const int32 Idx = int32(Surface);
    if (Idx < 0 || Idx >= SurfaceCount)
    {
        return TEXT("unknown");
    }
    return TourSurfaceTable::Name(ToSurfaceId(Surface));
}

double SurfaceMuFor(EBrakeSurface Surface, double Wetness, double SpeedMps, bool& bOutHydroplane)
{
    bOutHydroplane = false;
    const TourSurfaceTable::ETourSurfaceId SurfId = ToSurfaceId(Surface);
    const double W = FMath::Clamp(FiniteOr(Wetness, 0.0), 0.0, 1.0);
    const double V = FMath::Max(0.0, FiniteOr(SpeedMps, 0.0));
    double Mu = TourSurfaceTable::EvaluateSurfaceMu(SurfId, W) / TourSurfaceTable::Constants::ReferenceDryMu;

    // Wave 1B: Route hydroplaning strictly through Wave 0 SSOT TourWetPhysics (NASA TN D-2056).
    if ((Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::StandingWater)
        && W > TourSurfaceTable::Constants::SmallPositiveEps)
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
    return FMath::Clamp(Mu, Constants::MinSurfaceMuScale, Constants::MaxSurfaceMuScale);
}

double GradientAccelMps2(double GradientDeg, double CrossSlopeDeg)
{
    const double G = FMath::DegreesToRadians(
        FMath::Clamp(FiniteOr(GradientDeg, 0.0), -Constants::MaxGradientDeg, Constants::MaxGradientDeg));
    (void)CrossSlopeDeg;
    // Positive gradient (uphill) adds longitudinal deceleration; downhill is negative.
    return Constants::StandardGravityMps2 * FMath::Sin(G);
}

void ResetState(FState& State)
{
    State = FState{};
    State.bInitialized = true;
}

FEnvironmentOutput Evaluate(const FEnvironment& Env, double SpeedMps, const double LoadN[4])
{
    FEnvironmentOutput Out;
    const double V = FMath::Abs(FiniteOr(SpeedMps, 0.0));
    const double Wet = FMath::Clamp(FiniteOr(Env.Wetness, 0.0), 0.0, 1.0);
    const double ScalarDebris = FMath::Clamp(FiniteOr(Env.Debris, 0.0), 0.0, 1.0);
    const double Grad = FMath::DegreesToRadians(
        FMath::Clamp(FiniteOr(Env.GradientDeg, 0.0), -Constants::MaxGradientDeg, Constants::MaxGradientDeg));
    const double Cross = FMath::DegreesToRadians(
        FMath::Clamp(FiniteOr(Env.CrossSlopeDeg, 0.0), -Constants::MaxGradientDeg, Constants::MaxGradientDeg));
    Out.NormalLoadScale = FMath::Clamp(
        FMath::Cos(Grad) * FMath::Cos(Cross), Constants::MinNormalLoadScale, Constants::MaxNormalLoadScale);
    Out.GradeAccelMps2 = Constants::StandardGravityMps2 * FMath::Sin(Grad);
    Out.LateralGradeAccelMps2 = Constants::StandardGravityMps2 * FMath::Sin(Cross);
    Out.WaterFilm = Wet;
    double MaxWheelWet = Wet;
    double WorstDebris = 0.0;
    double MinDebrisGrip = 1.0;
    double MinDebrisCooling = 1.0;
    bool bAnyHydro = false;
    bool bAnyFlat = false;
    for (int32 I = 0; I < 4; ++I)
    {
        const EBrakeSurface Surface = static_cast<EBrakeSurface>(FMath::Clamp(Env.Surface[I], 0, SurfaceCount - 1));
        const TourSurfaceTable::ETourSurfaceId SurfId = ToSurfaceId(Surface);
        const TourSurfaceTable::FSurfaceRow& Row = TourSurfaceTable::GetRow(SurfId);
        const double WheelWet = (FMath::IsFinite(Env.WheelWetness[I]) && Env.WheelWetness[I] >= 0.0)
            ? FMath::Clamp(Env.WheelWetness[I], 0.0, 1.0)
            : Wet;
        MaxWheelWet = FMath::Max(MaxWheelWet, WheelWet);
        const double WheelV = (FMath::IsFinite(Env.WheelSpeedMps[I]) && Env.WheelSpeedMps[I] >= 0.0)
            ? FMath::Abs(Env.WheelSpeedMps[I])
            : V;
        const bool bHasExplicitDepth = FMath::IsFinite(Env.WheelWaterDepthMm[I]) && Env.WheelWaterDepthMm[I] >= 0.0;
        const double DepthMm = bHasExplicitDepth
            ? Env.WheelWaterDepthMm[I]
            : ((Surface == EBrakeSurface::StandingWater)
                ? (Constants::LegacyStandingWaterDepthMm * WheelWet)
                : ((Surface == EBrakeSurface::WetAsphalt || Surface == EBrakeSurface::DryAsphalt)
                    && WheelWet > TourSurfaceTable::Constants::SmallPositiveEps
                    ? (Constants::LegacyWetFilmDepthMm * WheelWet)
                    : 0.0));
        Out.WheelWaterDepthMm[I] = DepthMm;

        // Single-source surface mu + wet rubber-line inversion + painted-line blend via TourSurfaceTable SSOT.
        double SurfMu = TourSurfaceTable::EvaluateCompoundSurfaceMu(
            SurfId, WheelWet, DepthMm, Env.WheelRubberDensity[I], Env.WheelPaintFraction[I])
            / TourSurfaceTable::Constants::ReferenceDryMu;

        // Single-source NASA TN D-2056 hydroplaning evaluation (zero overhead when DepthMm == 0).
        const double Load = LoadN ? FMath::Max(0.0, FiniteOr(LoadN[I], 0.0)) : 0.0;
        if (DepthMm > TourSurfaceTable::Constants::SmallPositiveEps && WheelV > 1.0e-3)
        {
            const TourWetPhysics::FTireWetDrainSpec EffDrainSpec =
                (Env.DrainSpec.TreadDepthMm > 0.0 && Env.WheelWear[I] > 0.0)
                ? TourWetPhysics::ResolveWornDrainSpec(Env.DrainSpec, Env.WheelWear[I])
                : Env.DrainSpec;
            const double PressKPa = (FMath::IsFinite(Env.WheelPressureKPa[I]) && Env.WheelPressureKPa[I] > 1.0)
                ? Env.WheelPressureKPa[I]
                : EffDrainSpec.NominalPressureKPa;
            const double NomLoad = (FMath::IsFinite(Env.NominalLoadN[I]) && Env.NominalLoadN[I] > 100.0)
                ? Env.NominalLoadN[I]
                : Constants::DefaultNominalLoadN;
            const double EffLoad = (Load > 1.0) ? Load : NomLoad;
            const TourWetPhysics::FHydroplaningResult Hydro = TourWetPhysics::EvaluateHydroplaning(
                WheelV, DepthMm, PressKPa, EffLoad, NomLoad, EffDrainSpec);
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

        SurfMu = FMath::Clamp(SurfMu, Constants::MinSurfaceMuScale, Constants::MaxSurfaceMuScale);
        Out.SurfaceMu[I] = SurfMu;
        Out.Rolling[I] = TourSurfaceTable::EvaluateRollingResistance(SurfId, WheelWet);

        const double D = (FMath::IsFinite(Env.WheelDebris[I]) && Env.WheelDebris[I] >= 0.0)
            ? FMath::Clamp(Env.WheelDebris[I], 0.0, 1.0)
            : ScalarDebris;
        Out.WheelDebris[I] = D;
        Out.WheelDebrisGripScale[I] = FMath::Clamp(
            1.0 - Constants::DebrisMaxGripLoss * D, Constants::DebrisMinGripScale, 1.0);
        Out.WheelDebrisCoolingScale[I] = FMath::Clamp(
            1.0 - Constants::DebrisMaxCoolingLoss * D, Constants::DebrisMinCoolingScale, 1.0);
        WorstDebris = FMath::Max(WorstDebris, D);
        MinDebrisGrip = FMath::Min(MinDebrisGrip, Out.WheelDebrisGripScale[I]);
        MinDebrisCooling = FMath::Min(MinDebrisCooling, Out.WheelDebrisCoolingScale[I]);

        const double Flat = FMath::Clamp(FiniteOr(Env.Flatspot[I], 0.0), 0.0, 1.0);
        Out.FlatspotGripScale[I] = FMath::Clamp(
            1.0 - Constants::FlatspotMaxGripLoss * Flat, Constants::FlatspotMinGripScale, 1.0);
        bAnyFlat = bAnyFlat || (Flat > Constants::FlatspotWarningThreshold);

        // Per-wheel mu: surface * wetness * hydroplaning * per-wheel debris * flatspot * cross-slope load.
        const double CrossSign = (I % 2 == 0) ? -1.0 : 1.0;
        const double CrossScale = FMath::Clamp(
            1.0 + CrossSign * FMath::Sin(Cross) * Constants::CrossSlopeMuGain,
            Constants::MinCrossSlopeScale, Constants::MaxCrossSlopeScale);
        Out.MuScale[I] = FMath::Clamp(
            SurfMu * Out.WheelDebrisGripScale[I] * Out.FlatspotGripScale[I] * CrossScale,
            TourSurfaceTable::Constants::MinBrakeSurfaceMuScale,
            TourSurfaceTable::Constants::MaxBrakeSurfaceMuScale);
        Out.bKerb[I] = (Surface == EBrakeSurface::Kerb)
            || (FMath::Clamp(FiniteOr(Env.Kerb[I], 0.0), 0.0, 1.0) > Constants::KerbActiveThreshold);
        if (Out.bKerb[I] && Load > 0.0)
        {
            const double KerbWeight = FMath::Clamp(
                FMath::Max(FiniteOr(Env.Kerb[I], 0.0), Surface == EBrakeSurface::Kerb ? 1.0 : 0.0), 0.0, 1.0);
            const double KerbAmpN = (Row.KerbRumbleAmpN > 0.0)
                ? Row.KerbRumbleAmpN
                : TourSurfaceTable::GetRow(TourSurfaceTable::ETourSurfaceId::Kerb).KerbRumbleAmpN;
            // Bounded vertical buzz scaled by load and speed.
            const double Amp = KerbAmpN * KerbWeight
                * FMath::Clamp(V / Constants::KerbRumbleSpeedRefMps, 0.0, Constants::KerbRumbleSpeedScaleMax);
            Out.KerbRumbleForceN[I] = Amp
                * FMath::Sin(UE_DOUBLE_PI * 2.0 * (Row.KerbFreqHzPerMps * V) * Constants::KerbRumblePhaseTimeS)
                * Constants::KerbRumbleForceScale;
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
    const double Dt = (FMath::IsFinite(In.Dt) && In.Dt > 0.0) ? In.Dt : 0.0;
    const double V = FMath::Max(0.0, FiniteOr(In.SpeedMps, 0.0));
    // Option B: Per-wheel dirty-tire contamination pickup on loose surfaces (Gravel/Grass)
    // and distance + slip-scrubbed clearing on clean asphalt / paved runoff / kerb.
    // Zero clock-time clearing while stationary; 0% debris from clean paved runoff.
    double MaxWheelDebris = 0.0;
    for (int32 I = 0; I < 4; ++I)
    {
        const EBrakeSurface S = static_cast<EBrakeSurface>(FMath::Clamp(In.Surface[I], 0, SurfaceCount - 1));
        const FSurfaceBrakeSpec& Spec = Lookup(S);
        const double WheelV = (FMath::IsFinite(In.WheelSpeedMps[I]) && In.WheelSpeedMps[I] >= 0.0)
            ? FMath::Abs(In.WheelSpeedMps[I])
            : V;
        const double Slip = FMath::Abs(FiniteOr(In.SlipRatio[I], 0.0));
        const double Alpha = FMath::Abs(FiniteOr(In.SlipAngleRad[I], 0.0));
        if (Dt > 0.0)
        {
            if (Spec.DebrisGainPerS > 0.0)
            {
                const double Gain = Spec.DebrisGainPerS * FMath::Clamp(
                    WheelV / Constants::DebrisPickupSpeedRefMps, 0.0, Constants::DebrisPickupMaxSpeedMult);
                State.WheelDebris[I] = FMath::Clamp(State.WheelDebris[I] + Gain * Dt, 0.0, 1.0);
            }
            else if (State.WheelDebris[I] > 0.0 && WheelV > 0.0)
            {
                const double DistM = WheelV * Dt;
                const double SlipMag = FMath::Clamp(
                    Slip + Constants::DebrisLatSlipScrubWeight * Alpha, 0.0, Constants::DebrisMaxSlipScrubMag);
                const double ScrubMult = 1.0 + Constants::DebrisSlipScrubGain * SlipMag;
                const double Cleared = (DistM / Constants::DebrisScrubDistanceM) * ScrubMult;
                State.WheelDebris[I] = FMath::Clamp(State.WheelDebris[I] - Cleared, 0.0, 1.0);
            }

            const bool bLocked = (Slip > Constants::FlatspotLockSlipThresh) && (V > Constants::FlatspotLockSpeedFloorMps);
            if (bLocked)
            {
                State.LockTime[I] += Dt;
                const double FlatRate = (Spec.FlatspotRatePerS > 0.0)
                    ? Spec.FlatspotRatePerS
                    : Constants::FlatspotDefaultRatePerS;
                State.Flatspot[I] = FMath::Clamp(
                    State.Flatspot[I] + FlatRate * Dt * (Slip / Constants::FlatspotLockSlipThresh), 0.0, 1.0);
            }
            else
            {
                State.LockTime[I] = 0.0;
                if (State.Flatspot[I] > 0.0 && WheelV > 0.0)
                {
                    // Physics 2.1 Pillar 3 (P2): Rolling-distance flatspot wear-down
                    // (0.0 stationary healing when WheelV == 0, matching WheelDebris scrub).
                    const double RollScale = FMath::Clamp(
                        WheelV / Constants::FlatspotRecoveryRefSpeedMps, 0.0, Constants::FlatspotRecoveryMaxSpeedMult);
                    State.Flatspot[I] = FMath::Clamp(
                        State.Flatspot[I] - Constants::FlatspotDefaultRecoveryPerS * RollScale * Dt, 0.0, 1.0);
                }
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
        Env.WheelWear[I] = In.WheelWear[I];
    }
    return Evaluate(Env, V, In.LoadN);
}

double BrakingDistanceOnSurfaceM(double V0Mps, double V1Mps, double Mu, double Wetness,
    double GradientDeg, double MassKg, double Crr, double DownArea, double CdA)
{
    const double Mass = FMath::Max(Constants::MinBrakeMassKg, FiniteOr(MassKg, Constants::DefaultBrakeMassKg));
    double V = FMath::Max(0.0, FiniteOr(V0Mps, 0.0));
    const double End = FMath::Clamp(FiniteOr(V1Mps, 0.0), 0.0, V);
    if (!(V > End)) return 0.0;
    const double Dt = Constants::BrakeIntegrateDtS;
    const double GradeAccel = GradientAccelMps2(GradientDeg, 0.0);
    bool bHydro = false;
    const double MuEff = FMath::Max(Constants::MinSurfaceMuScale, FiniteOr(Mu, 1.0))
        * SurfaceMuFor(EBrakeSurface::DryAsphalt, Wetness, V, bHydro);
    double X = 0.0;
    for (int32 K = 0; K < Constants::BrakeIntegrateMaxSteps && V > End; ++K)
    {
        const double Q = 0.5 * Constants::AirDensityKgPerM3 * V * V;
        const double Down = Q * FMath::Max(0.0, DownArea);
        const double Drag = Q * FMath::Max(0.0, CdA);
        const double NormalN = Mass * Constants::StandardGravityMps2 + Down;
        const double Tire = MuEff * NormalN;
        const double Decel = (Tire + Drag + FMath::Max(0.0, Crr) * NormalN) / Mass + GradeAccel;
        const double NewV = FMath::Max(End, V - FMath::Max(Constants::MinBrakeDecelMps2, Decel) * Dt);
        X += 0.5 * (V + NewV) * Dt;
        V = NewV;
    }
    return X;
}
}
