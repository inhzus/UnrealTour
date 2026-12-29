#include "TourBrakeGrip.h"

namespace TourBrakeGrip
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double Smooth01(double X)
{
    const double C = FMath::Clamp(X, 0.0, 1.0);
    return C * C * (3.0 - 2.0 * C);
}
}

FCompoundSpec FCompoundSpec::RoadPS4S()        { return FromId(ECompoundId::RoadPS4S); }
FCompoundSpec FCompoundSpec::RaceSlickGT3()    { return FromId(ECompoundId::RaceSlickGT3); }
FCompoundSpec FCompoundSpec::PirelliDheGT3()   { return FromId(ECompoundId::PirelliDheGT3); }
FCompoundSpec FCompoundSpec::PirelliWhbGT3()   { return FromId(ECompoundId::PirelliWhbGT3); }
FCompoundSpec FCompoundSpec::WetIntermediate() { return FromId(ECompoundId::WetIntermediate); }
FCompoundSpec FCompoundSpec::EnduranceSlick()  { return FromId(ECompoundId::EnduranceSlick); }

FLaunchEnvelopeSpec FLaunchEnvelopeSpec::Default()
{
    return FLaunchEnvelopeSpec{};
}

void ApplyCompound(const FCompoundSpec& Compound, TourTire::FParams& Params)
{
    const FCompoundSpec& Def = FCompoundSpec::FromId(ECompoundId::RoadPS4S);
    Params.SurfaceMu[0] = FMath::Max(Constants::MinSurfaceDryMu, FiniteOr(Compound.DryMu, Def.DryMu));
    Params.SurfaceMu[1] = FMath::Max(Constants::MinSurfaceDryMu, FiniteOr(Compound.WetMu, Def.WetMu));
    Params.SurfaceMu[2] = FMath::Max(Constants::MinSurfaceDryMu, FiniteOr(Compound.KerbMu, Def.KerbMu));
    Params.SurfaceMu[3] = FMath::Max(Constants::MinSurfaceOffroadMu, FiniteOr(Compound.GrassMu, Def.GrassMu));
    Params.SurfaceMu[4] = FMath::Max(Constants::MinSurfaceOffroadMu, FiniteOr(Compound.GravelMu, Def.GravelMu));
    Params.SurfaceMu[5] = Params.SurfaceMu[0] * TourSurfaceTable::Constants::PavedRunoffMuFraction;
    Params.SurfaceMu[6] = Params.SurfaceMu[0] * TourSurfaceTable::Constants::PaintedLineMuFraction;
    Params.SurfaceRolling[0] = FMath::Max(Constants::MinRollingCrr, FiniteOr(Compound.RollingCrr, Def.RollingCrr));
    Params.LoadRefN = FMath::Max(Constants::MinLoadRefN, FiniteOr(Compound.LoadRefN, Constants::DefaultLoadRefN));
    Params.LoadSlope = FMath::Max(0.0, FiniteOr(Compound.LoadSlope, Constants::DefaultLoadSlope));
    Params.LoadClampMin = FMath::Clamp(
        FiniteOr(Compound.LoadClampMin, Constants::DefaultLoadClampMin), Constants::MinLoadClampMin, 1.0);
    Params.LoadClampMax = FMath::Clamp(
        FiniteOr(Compound.LoadClampMax, Constants::DefaultLoadClampMax),
        Constants::MinLoadClampMax, Constants::MaxLoadClampMax);
    Params.PeakSlipRatio = FMath::Max(Constants::MinPeakSlipRatio, FiniteOr(Compound.PeakSlipRatio, Constants::DefaultPeakSlipRatio));
    Params.RelaxLongM = FMath::Max(0.0, FiniteOr(Compound.RelaxLongM, Constants::DefaultRelaxLongM));
    Params.RelaxLatM = FMath::Max(0.0, FiniteOr(Compound.RelaxLatM, Constants::DefaultRelaxLatM));
    Params.bUseThreePhaseGt3WearCurve = Compound.bUseThreePhaseGt3WearCurve;
}

double GripAtLoad(double LoadN, double MuSurface, double LoadRefN, double LoadSlope,
    double ClampMin, double ClampMax)
{
    const double Load = FiniteOr(LoadN, 0.0);
    const double Mu = FiniteOr(MuSurface, 0.0);
    if (!(Load > 0.0) || !(Mu > 0.0)) return 0.0;
    const double Ref = FMath::Max(1.0, FiniteOr(LoadRefN, Constants::DefaultLoadRefN));
    const double Slope = FMath::Max(0.0, FiniteOr(LoadSlope, Constants::DefaultLoadSlope));
    const double Scale = FMath::Clamp(1.0 - Slope * (Load / Ref - 1.0), ClampMin, ClampMax);
    return Load * Mu * Scale;
}

double AxleCapacityN(const FCompoundSpec& Compound, double FrontLoadN, double RearLoadN,
    double& OutFrontN, double& OutRearN)
{
    OutFrontN = GripAtLoad(FrontLoadN, Compound.DryMu, Compound.LoadRefN, Compound.LoadSlope,
        Compound.LoadClampMin, Compound.LoadClampMax) * Compound.BrakeMuScale;
    OutRearN = GripAtLoad(RearLoadN, Compound.DryMu, Compound.LoadRefN, Compound.LoadSlope,
        Compound.LoadClampMin, Compound.LoadClampMax) * Compound.BrakeMuScale;
    return OutFrontN + OutRearN;
}

double WeightTransferN(double MassKg, double DecelG, double CgHeightM, double WheelbaseM)
{
    const double M = FMath::Max(0.0, FiniteOr(MassKg, 0.0));
    const double Wb = FMath::Max(Constants::MinWheelbaseM, FiniteOr(WheelbaseM, Constants::ReferenceWheelbaseM));
    const double H = FMath::Clamp(
        FiniteOr(CgHeightM, Constants::ReferenceCgHeightM), Constants::MinCgHeightM, Constants::MaxCgHeightM);
    return M * Constants::StandardGravityMps2 * FMath::Max(0.0, FiniteOr(DecelG, 0.0)) * H / Wb;
}

double MaxDecelG(double Mu, double LoadRefN, double LoadSlope, double MassKg,
    double DownforceN, double DragN, double Crr)
{
    const double M = FMath::Max(1.0, FiniteOr(MassKg, Constants::ReferenceMassKg));
    const double W = M * Constants::StandardGravityMps2;
    const double Down = FMath::Max(0.0, FiniteOr(DownforceN, 0.0));
    const double Drag = FMath::Max(0.0, FiniteOr(DragN, 0.0));
    const double N = W + Down;
    const double MuEff = FMath::Max(Constants::MinEvalMu, FiniteOr(Mu, 1.0));
    const double Ref = FMath::Max(1.0, FiniteOr(LoadRefN, Constants::DefaultLoadRefN));
    const double Slope = FMath::Max(0.0, FiniteOr(LoadSlope, Constants::DefaultLoadSlope));
    // Symmetric front/rear load split approximation for a straight stop.
    const double GripFactor = FMath::Clamp(
        1.0 - Slope * ((N * 0.5) / Ref - 1.0),
        Constants::MinMaxDecelGripFactor, Constants::MaxMaxDecelGripFactor);
    const double Tire = N * MuEff * GripFactor;
    const double SafeCrr = FMath::Max(0.0, FiniteOr(Crr, TourSurfaceTable::Table[0].RollingCrr));
    return (Tire + Drag + SafeCrr * N) / W;
}

double LaunchEnvelopeScale(double SpeedMps, const FLaunchEnvelopeSpec& Spec)
{
    if (!Spec.bEnabled) return 1.0;
    const double V = FMath::Max(0.0, FiniteOr(SpeedMps, 0.0));
    const double Start = FMath::Max(1.0, FiniteOr(Spec.BlendStartMps, Constants::LaunchFallbackStartMps));
    const double End = FMath::Max(Start + 1.0, FiniteOr(Spec.BlendEndMps, Constants::LaunchFallbackEndMps));
    const double Blend = Smooth01((V - Start) / (End - Start));
    const double Low = FMath::Clamp(
        FiniteOr(Spec.LowSpeedScale, Constants::LaunchLowSpeedScale), Constants::LaunchMinLowScale, 1.0);
    return FMath::Clamp(FMath::Lerp(Low, 1.0, Blend), Constants::LaunchMinOutputScale, 1.0);
}

double RequiredDecelG(double V0Mps, double V1Mps, double DistanceM)
{
    const double D = FMath::Max(TourSurfaceTable::Constants::SmallPositiveEps, FiniteOr(DistanceM, 1.0));
    const double V0 = FMath::Max(0.0, FiniteOr(V0Mps, 0.0));
    const double V1 = FMath::Clamp(FiniteOr(V1Mps, 0.0), 0.0, V0);
    return (V0 * V0 - V1 * V1) / (2.0 * D) / Constants::StandardGravityMps2;
}

double ConstantDecelDistanceM(double V0Mps, double V1Mps, double DecelG)
{
    const double G = FMath::Max(Constants::MinConstantDecelG, FiniteOr(DecelG, 1.0));
    const double V0 = FMath::Max(0.0, FiniteOr(V0Mps, 0.0));
    const double V1 = FMath::Clamp(FiniteOr(V1Mps, 0.0), 0.0, V0);
    return (V0 * V0 - V1 * V1) / (2.0 * G * Constants::StandardGravityMps2);
}

double EstimatedStopDistanceM(double V0Mps, double V1Mps, double Mu, double LoadRefN,
    double LoadSlope, double TotalClA, double TotalCdA, double MassKg,
    double DownforceFrontShare, double Crr, double CgHeightM)
{
    const double Mass = FMath::Max(Constants::MinStopMassKg, FiniteOr(MassKg, Constants::ReferenceMassKg));
    const double V1 = FMath::Max(Constants::MinStopEndSpeedMps, FiniteOr(V1Mps, 0.0));
    double V = FMath::Max(V1, FiniteOr(V0Mps, 0.0));
    if (!(V > V1)) return 0.0;
    const double Dt = Constants::StopIntegrateDtS;
    const double SafeClA = FMath::Max(0.0, FiniteOr(TotalClA, Constants::ReferenceAeroClA));
    const double SafeCdA = FMath::Max(0.0, FiniteOr(TotalCdA, Constants::ReferenceAeroCdA));
    const double Share = FMath::Clamp(
        FiniteOr(DownforceFrontShare, Constants::ReferenceAeroFrontShare),
        Constants::MinAeroShare, Constants::MaxAeroShare);
    const double CgH = FMath::Clamp(
        FiniteOr(CgHeightM, Constants::ReferenceCgHeightM), Constants::MinCgHeightM, Constants::MaxCgHeightM);
    const double SafeCrr = FMath::Max(0.0, Crr);
    const double WeightN = Mass * Constants::StandardGravityMps2;

    double X = 0.0;
    for (int32 Step = 0; Step < Constants::StopIntegrateMaxSteps && V > V1; ++Step)
    {
        const double Q = 0.5 * Constants::AirDensityKgPerM3 * V * V;
        const double Down = Q * SafeClA;
        const double Drag = Q * SafeCdA;
        // Fixed-point acceleration iteration including load transfer.
        double A = Constants::StopInitialDecelGuessMps2;
        for (int32 It = 0; It < Constants::StopFixedPointIters; ++It)
        {
            const double Transfer = Mass * A * CgH / Constants::ReferenceWheelbaseM;
            const double Nf = FMath::Max(1.0, Constants::ReferenceStaticFrontShare * WeightN + Share * Down + Transfer);
            const double Nr = FMath::Max(1.0, Constants::ReferenceStaticRearShare * WeightN + (1.0 - Share) * Down - Transfer);
            const double Ff = GripAtLoad(Nf * 0.5, Mu, LoadRefN, LoadSlope,
                Constants::DefaultLoadClampMin, Constants::DefaultLoadClampMax) * 2.0;
            const double Fr = GripAtLoad(Nr * 0.5, Mu, LoadRefN, LoadSlope,
                Constants::DefaultLoadClampMin, Constants::DefaultLoadClampMax) * 2.0;
            A = (Ff + Fr + Drag + SafeCrr * (Nf + Nr)) / Mass;
        }
        const double NewV = FMath::Max(V1, V - A * Dt);
        X += 0.5 * (V + NewV) * Dt;
        V = NewV;
    }
    return X;
}
}
