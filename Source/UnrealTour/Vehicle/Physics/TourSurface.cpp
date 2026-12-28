#include "TourSurface.h"
#include "TourCollisionModel.h"
#include "TourWetPhysics.h"

namespace TourSurface
{
namespace
{
inline double FiniteOr(double V, double Fallback) { return FMath::IsFinite(V) ? V : Fallback; }
inline double Clamp(double V, double Lo, double Hi) { return FMath::Clamp(FiniteOr(V, Lo), Lo, Hi); }
}

TourSurfaceTable::ETourSurfaceId ToSurfaceId(ESurface S)
{
    switch (S)
    {
    case ESurface::Kerb:        return TourSurfaceTable::ETourSurfaceId::Kerb;
    case ESurface::Grass:       return TourSurfaceTable::ETourSurfaceId::Grass;
    case ESurface::Gravel:      return TourSurfaceTable::ETourSurfaceId::Gravel;
    case ESurface::WetAsphalt:  return TourSurfaceTable::ETourSurfaceId::WetAsphalt;
    case ESurface::Painted:     return TourSurfaceTable::ETourSurfaceId::PaintedLine;
    case ESurface::Wall:        return TourSurfaceTable::ETourSurfaceId::Wall;
    case ESurface::PavedRunoff: return TourSurfaceTable::ETourSurfaceId::PavedRunoff;
    case ESurface::Asphalt:
    default:                    return TourSurfaceTable::ETourSurfaceId::DryAsphalt;
    }
}

ESurface FromSurfaceId(TourSurfaceTable::ETourSurfaceId Id)
{
    switch (Id)
    {
    case TourSurfaceTable::ETourSurfaceId::WetAsphalt:  return ESurface::WetAsphalt;
    case TourSurfaceTable::ETourSurfaceId::Kerb:        return ESurface::Kerb;
    case TourSurfaceTable::ETourSurfaceId::Grass:       return ESurface::Grass;
    case TourSurfaceTable::ETourSurfaceId::Gravel:      return ESurface::Gravel;
    case TourSurfaceTable::ETourSurfaceId::PavedRunoff: return ESurface::PavedRunoff;
    case TourSurfaceTable::ETourSurfaceId::PaintedLine: return ESurface::Painted;
    case TourSurfaceTable::ETourSurfaceId::Wall:        return ESurface::Wall;
    case TourSurfaceTable::ETourSurfaceId::DryAsphalt:
    default:                                            return ESurface::Asphalt;
    }
}

int32 SurfaceIndex(ESurface S)
{
    return FMath::Clamp(int32(S), 0, int32(ESurface::Count) - 1);
}

FSurfaceMaterial Lookup(ESurface S, double Wetness, const FEnvironment* Env)
{
    const TourSurfaceTable::ETourSurfaceId SurfId = ToSurfaceId(S);
    const TourSurfaceTable::FSurfaceRow& Row = TourSurfaceTable::GetRow(SurfId);
    const double Wet = Clamp(Env ? Env->Wetness : Wetness, 0.0, 1.0);

    FSurfaceMaterial M;
    M.Mu                = TourSurfaceTable::EvaluateSurfaceMu(SurfId, Wet);
    M.RollingResistance = TourSurfaceTable::EvaluateRollingResistance(SurfId, Wet);
    M.RelaxScale        = Row.RelaxScale;
    M.KerbRumbleM       = Row.KerbRumbleM;
    M.KerbFreqHz        = Row.KerbFreqHz;
    M.WetSensitivity    = 1.0 - Row.WetRetain;
    M.Restitution       = Row.Restitution;
    M.WallFriction      = Row.WallFriction;

    if (Env)
    {
        // Rubbered racing line raises dry grip (+6%) and smoothly inverts to a polished-rubber
        // penalty (-13%) when wet via SSOT TourWetPhysics::RubberLineWetFactor; track temp
        // shifts grip mildly within a bounded +/-2.5% range.
        if (S == ESurface::Asphalt || S == ESurface::WetAsphalt || S == ESurface::Kerb)
        {
            const double Rubber = Clamp(Env->RubberLevel, 0.0, 1.0);
            const double EffDepthMm = (FMath::IsFinite(Env->WaterDepthMm) && Env->WaterDepthMm >= 0.0)
                ? Env->WaterDepthMm
                : ((S == ESurface::WetAsphalt
                    ? FMath::Max(Wet, Constants::LegacyWetAsphaltMinWetFloor)
                    : Wet) * Constants::LegacyWetFilmDepthProxyMm);
            M.Mu *= TourWetPhysics::RubberLineWetFactor(Rubber, EffDepthMm);
            const double TempDelta = Clamp(
                (Env->TrackTempC - Constants::TrackTempRefC) / Constants::TrackTempHalfSpanC,
                -1.0, 1.0);
            M.Mu *= 1.0 + TempDelta * Constants::TrackTempGripShiftMax;
        }
    }
    return M;
}

FSurfaceMaterial EffectiveMaterial(ESurface S, const FEnvironment& Env)
{
    return Lookup(S, Env.Wetness, &Env);
}

ESurface Classify(bool bPaved, double KerbAmount, double BeyondEdge, bool bGravel)
{
    if (!bPaved && KerbAmount > Constants::KerbClassifyThreshold && BeyondEdge > 0.0)
    {
        return ESurface::Kerb;
    }
    if (!bPaved)
    {
        return bGravel ? ESurface::Gravel : ESurface::Grass;
    }
    return ESurface::Asphalt;
}

FSlopeResult EvaluateSlope(double MassKg, double SlopeRad, double Mu, double Gravity, double LateralSlopeRad)
{
    FSlopeResult Out;
    const double M = FMath::Max(0.0, FiniteOr(MassKg, 0.0));
    const double G = FMath::Max(0.0, FiniteOr(Gravity, Constants::StandardGravityMps2));
    const double Theta = Clamp(SlopeRad, -Constants::MaxSlopeAngleRad, Constants::MaxSlopeAngleRad);
    const double Lat = Clamp(LateralSlopeRad, -Constants::MaxSlopeAngleRad, Constants::MaxSlopeAngleRad);
    // Approximate combined slope magnitude via the small-angle vector sum.
    const double TotalSlope = FMath::Sqrt(Theta * Theta + Lat * Lat);
    const double Normal = FMath::Max(0.0, M * G * FMath::Cos(FMath::Min(TotalSlope, Constants::MaxCombinedSlopeRad)));
    Out.NormalLoadN = Normal;
    Out.DownhillAccelMps2 = G * FMath::Sin(Theta);
    Out.LateralAccelMps2 = G * FMath::Sin(Lat);
    // Available friction along the road plane (capped by mu*normal).
    Out.FrictionCapacityN = FMath::Max(0.0, FiniteOr(Mu, 0.0)) * Normal;
    return Out;
}

FKerbRumble EvaluateKerb(ESurface S, double SpeedMps, double PhaseRad, double LoadN, double TimeS)
{
    FKerbRumble Out;
    if (S != ESurface::Kerb) return Out;
    const TourSurfaceTable::FSurfaceRow& Row = TourSurfaceTable::GetRow(TourSurfaceTable::ETourSurfaceId::Kerb);
    const double V = FMath::Max(0.0, FiniteOr(SpeedMps, 0.0));
    const double Load = FMath::Max(0.0, FiniteOr(LoadN, 0.0));
    if (!(V > TourSurfaceTable::Constants::SmallPositiveEps)
        || !(Load > TourSurfaceTable::Constants::SmallPositiveEps))
    {
        return Out;
    }
    // Rumble frequency scales with traversal speed over the profile pitch;
    // amplitude is bounded and proportional to vertical speed demand.
    const double SpeedRatio = V / Constants::KerbRefSpeedMps;
    Out.FrequencyHz = Row.KerbFreqHz * FMath::Clamp(SpeedRatio, Constants::KerbFreqScaleMin, Constants::KerbFreqScaleMax);
    Out.AmplitudeM = Clamp(
        Row.KerbRumbleM * FMath::Sqrt(FMath::Clamp(SpeedRatio, 0.0, Constants::KerbAmpSpeedRatioMax)),
        0.0, Constants::KerbAmpMaxM);
    const double Omega = 2.0 * UE_DOUBLE_PI * Out.FrequencyHz;
    const double Phase = FiniteOr(PhaseRad, 0.0) + Omega * FiniteOr(TimeS, 0.0);
    Out.VerticalSpeedMps = Out.AmplitudeM * Omega * FMath::Cos(Phase);
    // Equivalent vertical force for telemetry/shake, bounded to a share of load.
    const double RawForce = Load * Constants::KerbForceSinFraction * FMath::Sin(Phase)
        + Load * Constants::KerbForceCosFraction * FMath::Cos(Phase);
    const double MaxForce = Load * Constants::KerbForceMaxFraction;
    Out.VerticalForceN = Clamp(RawForce, -MaxForce, MaxForce);
    return Out;
}

FFloorResult EvaluateFloor(double NominalRideHeightM, double PitchRad, double RollRad,
    double VerticalSpeedMps, double ForwardSpeedMps, const FFloorConfig& C)
{
    FFloorResult Out;
    const double Nominal = FMath::Max(0.0, FiniteOr(NominalRideHeightM, Constants::DefaultNominalRideHeightM));
    const double Wb = FMath::Max(Constants::MinWheelbaseM, FiniteOr(C.WheelbaseM, Constants::DefaultWheelbaseM));
    const double Pitch = Clamp(PitchRad, -Constants::MaxAttitudeAngleRad, Constants::MaxAttitudeAngleRad);
    const double Roll = Clamp(RollRad, -Constants::MaxAttitudeAngleRad, Constants::MaxAttitudeAngleRad);
    const double FrontBase = Pitch * C.CgFromFrontM;
    const double RearBase = -Pitch * (Wb - C.CgFromFrontM);
    // Symmetric outside-corner roll dip: either left-turn (+Roll) or right-turn (-Roll)
    // lowers the outside splitter/undertray corner by |Roll| * TrackM / 2.
    const double HalfRollDrop = FMath::Abs(Roll) * C.TrackM * 0.5;
    Out.FrontRideHeightM = FMath::Max(0.0, Nominal - (FrontBase + HalfRollDrop));
    Out.RearRideHeightM = FMath::Max(0.0, Nominal - (RearBase + HalfRollDrop));
    const double Clearance = FMath::Max(Constants::MinFloorClearanceM, FiniteOr(C.ClearanceM, Constants::DefaultFloorClearanceM));
    const double Stiff = FMath::Max(0.0, FiniteOr(C.StiffnessNPerM, Constants::DefaultFloorStiffnessNPerM));
    const double Damp = FMath::Max(0.0, FiniteOr(C.DamperNsPerM, Constants::DefaultFloorDamperNsPerM));
    const double MaxF = FMath::Max(0.0, FiniteOr(C.MaxForceN, Constants::DefaultFloorMaxForceN));
    const double Vz = FiniteOr(VerticalSpeedMps, 0.0);
    auto AxleForce = [&](double RideHeight, double& Force)
    {
        const double Pen = Clearance - RideHeight;
        if (Pen <= 0.0) { Force = 0.0; return false; }
        // Wave 1B: bounded asymmetric upward rebound attenuation ONLY while Pen > 0 && Vz > 0.
        // 100% bit-identical during normal non-bottoming driving (Pen <= 0) and downward compression (Vz <= 0).
        const double Compression = (Vz > 0.0)
            ? FMath::Max(0.0, Stiff * Pen - TourCollisionModel::FloorReboundDampRatio * Damp * Vz)
            : (FMath::Max(0.0, Stiff * Pen) + Damp * FMath::Max(0.0, -Vz));
        Force = FMath::Clamp(Compression, 0.0, MaxF);
        return true;
    };
    Out.bTouching = AxleForce(Out.FrontRideHeightM, Out.FrontForceN);
    Out.bTouching = AxleForce(Out.RearRideHeightM, Out.RearForceN) || Out.bTouching;
    Out.NormalForceN = Out.FrontForceN + Out.RearForceN;
    const double Speed = FMath::Abs(FiniteOr(ForwardSpeedMps, 0.0));
    Out.DragForceN = Clamp(
        Out.NormalForceN * Clamp(C.FrictionMu, 0.0, Constants::MaxFloorFrictionMu)
            * FMath::Clamp(Speed / Constants::FloorDragSpeedRampMps, 0.0, 1.0),
        0.0, MaxF * Constants::FloorMaxDragMultiplier);
    return Out;
}

FBarrierResult ReflectBarrier(const FVector& Velocity, const FVector& Normal,
    double MassKg, double Restitution, double Friction)
{
    FBarrierResult Out;
    if (Normal.SizeSquared() > 1.0e-24 && FMath::IsFinite(Normal.X) && FMath::IsFinite(Normal.Y) && FMath::IsFinite(Normal.Z))
    {
        const FVector N = Normal.GetSafeNormal();
        const double Vn = Velocity | N; // negative when moving into the barrier
        if (Vn < 0.0)
        {
            const double E = Clamp(Restitution, 0.0, Constants::MaxBarrierRestitution);
            const double Mu = Clamp(Friction, 0.0, Constants::MaxBarrierFriction);
            const FVector Vt = Velocity - N * Vn;
            const double TangentialSpeed = Vt.Size();
            const double NormalDelta = -(1.0 + E) * Vn;
            // Coulomb friction impulse limited by normal impulse.
            const double MaxSlip = Mu * NormalDelta;
            const double SlipReduce = FMath::Min(TangentialSpeed, MaxSlip);
            const FVector VtNew = (TangentialSpeed > 1.0e-9)
                ? Vt * ((TangentialSpeed - SlipReduce) / TangentialSpeed)
                : FVector::ZeroVector;
            Out.Velocity = VtNew + N * (Vn + NormalDelta);
            const double Mass = FMath::Max(Constants::MinBarrierMassKg, FiniteOr(MassKg, 1.0));
            Out.NormalImpulseJ = Mass * NormalDelta;
            Out.TangentialImpulseJ = Mass * SlipReduce;
            const double Before = 0.5 * Mass * Velocity.SizeSquared();
            const double After = 0.5 * Mass * Out.Velocity.SizeSquared();
            Out.EnergyLossJ = FMath::Max(0.0, Before - After);
        }
        else
        {
            Out.Velocity = Velocity;
        }
    }
    else
    {
        Out.Velocity = Velocity;
    }
    return Out;
}
}
