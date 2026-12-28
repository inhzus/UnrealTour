#include "TourTireMF62.h"
#include "TourWetPhysics.h"

namespace TourTireMF62
{
namespace
{
inline double FiniteOr(double Value, double Fallback)
{
    return FMath::IsFinite(Value) ? Value : Fallback;
}

inline double MagicSine(double D, double C, double B, double E, double X)
{
    const double BX = B * X;
    return D * FMath::Sin(C * FMath::Atan(BX - E * (BX - FMath::Atan(BX))));
}

inline double ZoneBulkGripScale(double TempC, const FThermal3ZoneParams& P)
{
    const double OptLow = P.OptimalLowC;
    const double OptHigh = FMath::Max(OptLow + 1.0, P.OptimalHighC);
    const double PeakC = 0.5 * (OptLow + OptHigh);
    const double HalfSpan = FMath::Max(0.5, 0.5 * (OptHigh - OptLow));
    const double EdgeDrop = FMath::Clamp(P.WindowEdgeGripDrop, 0.0, 0.05);
    const double EdgeGrip = 1.0 - EdgeDrop;

    if (TempC >= OptLow && TempC <= OptHigh)
    {
        const double Norm = (TempC - PeakC) / HalfSpan;
        return 1.0 - EdgeDrop * Norm * Norm;
    }
    if (TempC < OptLow)
    {
        const double Denom = FMath::Max(1.0, OptLow - P.ColdTempC);
        const double U = FMath::Clamp((TempC - P.ColdTempC) / Denom, 0.0, 1.0);
        const double K = FMath::Clamp(P.ColdCurveConcavity, 0.0, 0.95);
        const double Shape = U + K * U * (1.0 - U);
        return FMath::Lerp(P.ColdGrip, EdgeGrip, Shape);
    }
    const double Denom = FMath::Max(1.0, P.HotTempC - OptHigh);
    const double V = FMath::Clamp((TempC - OptHigh) / Denom, 0.0, 1.0);
    const double K = FMath::Clamp(P.HotCurveConvexity, 0.0, 0.95);
    const double Shape = (1.0 - K) * V + K * V * V;
    return FMath::Lerp(EdgeGrip, P.HotGrip, Shape);
}
struct FPureLongParams
{
    double MuX = 0.0;
    double Dx = 0.0;
    double Cx = 1.0;
    double KxKappa = 0.0;
    double Bx = 0.0;
    double Ex = 0.0;
};

inline FPureLongParams ComputePureLongParams(double Fz, double Dfz, double Dpi,
    double Gamma, double SurfaceLambdaMu, double ThermalLambdaMu, double RubberTempC,
    double LooseBlend, double WetFilmBlend, const FMF62Params& P)
{
    FPureLongParams L;
    const double TotalLambdaMu = FMath::Clamp(
        SurfaceLambdaMu * ThermalLambdaMu, 0.0, Constants::MaxSurfaceMuScale);
    const double PressMuX = FMath::Clamp(
        1.0 + P.PPx4 * Dpi * Dpi, Constants::MinPressureMuScale, Constants::MaxPressureMuScale);
    const double CamberMuX = FMath::Clamp(
        1.0 - P.PDx3 * Gamma * Gamma, Constants::MinCamberMuScale, 1.0);
    const double BaseMuX = FMath::Max(Constants::MinBaseMuFraction * P.PDx1, P.PDx1 + P.PDx2 * Dfz);
    L.MuX = BaseMuX * PressMuX * CamberMuX * TotalLambdaMu;
    L.Dx = Fz * L.MuX;
    L.Cx = FMath::Max(Constants::MinShapeFactorC, P.PCx1);
    const double StiffExp = (WetFilmBlend > 1.0e-12)
        ? FMath::Lerp(Constants::LowMuSurfaceStiffExponent, Constants::WetFilmStiffExponent, FMath::Clamp(WetFilmBlend, 0.0, 1.0))
        : Constants::LowMuSurfaceStiffExponent;
    const double LowMuStiffScale = FMath::Pow(
        FMath::Clamp(SurfaceLambdaMu, 0.0, 1.0), StiffExp);
    const double ThermalModulusScale = EvaluateThermalModulusScale(RubberTempC);
    L.KxKappa = Fz * FMath::Max(Constants::MinLongStiffnessNorm, P.PKx1 + P.PKx2 * Dfz)
        * FMath::Exp(P.PKx3 * Dfz)
        * FMath::Clamp(1.0 + P.PPx1 * Dpi, Constants::MinStiffPressScale, Constants::MaxStiffPressScale)
        * LowMuStiffScale
        * ThermalModulusScale;
    L.Ex = FMath::Clamp(P.PEx1 + P.PEx2 * Dfz, Constants::MinCurvatureE, Constants::MaxCurvatureE);
    if (LooseBlend > 1.0e-12)
    {
        const double LB = FMath::Clamp(LooseBlend, 0.0, 1.0);
        L.Cx = FMath::Max(Constants::MinShapeFactorC, FMath::Lerp(L.Cx, Constants::LooseSurfaceCxTarget, LB));
        L.Ex = FMath::Clamp(FMath::Lerp(L.Ex, Constants::LooseSurfaceExTarget, LB),
            Constants::MinCurvatureE, Constants::MaxCurvatureE);
        L.KxKappa *= FMath::Lerp(1.0, Constants::LooseSurfaceLongStiffScale, LB);
    }
    L.Bx = L.KxKappa / FMath::Max(L.Cx * L.Dx, 1.0e-3);
    return L;
}
} // namespace

double EvaluateThermalModulusScale(double RubberTempC)
{
    const double T = FiniteOr(RubberTempC, Constants::Gt3PeakTempC);
    if (T >= Constants::ThermalModulusOptLowC && T <= Constants::ThermalModulusOptHighC)
    {
        return 1.0;
    }
    if (T < Constants::ThermalModulusOptLowC)
    {
        const double Denom = FMath::Max(1.0, Constants::ThermalModulusOptLowC - Constants::ThermalModulusColdRefC);
        const double U = FMath::Clamp((Constants::ThermalModulusOptLowC - T) / Denom, 0.0, 1.0);
        return FMath::Lerp(1.0, Constants::ThermalModulusColdMaxScale, U);
    }
    const double Denom = FMath::Max(1.0, Constants::ThermalModulusHotRefC - Constants::ThermalModulusOptHighC);
    const double V = FMath::Clamp((T - Constants::ThermalModulusOptHighC) / Denom, 0.0, 1.0);
    const double Q = Constants::ThermalModulusHotQuadWeight;
    const double Blend = (1.0 - Q) * V + Q * V * V;
    return FMath::Lerp(1.0, Constants::ThermalModulusHotMinScale, Blend);
}

double EvaluatePressureGripScaleY(double PressureKPa, const FMF62Params& P)
{
    if (!FMath::IsFinite(PressureKPa) || !(PressureKPa > 0.0))
    {
        return 1.0;
    }
    const double Pi0 = FMath::Max(50.0, FiniteOr(P.NominalPressureKPa, Constants::Gt3NominalPressureKPa));
    const double Dpi = FMath::Clamp((PressureKPa - Pi0) / Pi0, -Constants::MaxAbsDpi, Constants::MaxAbsDpi);
    return FMath::Clamp(
        1.0 + P.PPy4 * Dpi * Dpi, Constants::MinPressureMuScale, Constants::MaxPressureMuScale);
}

FMF62Params FMF62Params::PirelliDheGT3Front()
{
    FMF62Params P;
    P.NominalLoadN = Constants::Gt3FrontNominalLoadN;
    P.UnloadedRadiusM = Constants::Gt3FrontRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    return P;
}

FMF62Params FMF62Params::PirelliDheGT3Rear()
{
    FMF62Params P;
    P.NominalLoadN = Constants::Gt3RearNominalLoadN;
    P.UnloadedRadiusM = Constants::Gt3RearRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    // Rear 325/705-18 has a 32% taller sidewall than front 305/645-18 (123.9 mm vs 93.9 mm):
    // crisp low/mid-load traction stiffness with natural high-load sidewall saturation.
    P.PKy1 = Constants::Gt3RearPKy1;
    P.PKy2 = Constants::Gt3RearPKy2;
    P.PEy2 = Constants::Gt3RearPEy2;
    // Normalized trail constant QDz1 applied to the larger 325/705-18 rear radius
    // keeps zero-slip trail at nominal load physically grounded (0.13235 * 0.352 = 46.6 mm).
    P.QDz1 = Constants::QDz1;
    return P;
}

FMF62Params FMF62Params::PirelliDhePorsche992Front()
{
    FMF62Params P;
    P.NominalLoadN = Constants::Porsche992FrontNominalLoadN;
    P.UnloadedRadiusM = Constants::Porsche992FrontRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKy1 = Constants::Porsche992FrontPKy1;
    P.PKy2 = Constants::Porsche992FrontPKy2;
    return P;
}

FMF62Params FMF62Params::PirelliDhePorsche992Rear()
{
    FMF62Params P;
    P.NominalLoadN = Constants::Porsche992RearNominalLoadN;
    P.UnloadedRadiusM = Constants::Porsche992RearRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKx1 = Constants::Porsche992RearPKx1;
    P.PDx2 = Constants::Porsche992RearPDx2;
    P.PKy1 = Constants::Porsche992RearPKy1;
    P.PKy2 = Constants::Porsche992RearPKy2;
    P.PEy2 = Constants::Porsche992RearPEy2;
    P.QDz1 = Constants::QDz1;
    return P;
}

FMF62Params FMF62Params::PirelliDheMercedesAmgFront()
{
    FMF62Params P;
    P.NominalLoadN = Constants::MercedesAmgFrontNominalLoadN;
    P.UnloadedRadiusM = Constants::MercedesAmgFrontRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKy1 = Constants::MercedesAmgFrontPKy1;
    P.PKy2 = Constants::MercedesAmgFrontPKy2;
    return P;
}

FMF62Params FMF62Params::PirelliDheMercedesAmgRear()
{
    FMF62Params P;
    P.NominalLoadN = Constants::MercedesAmgRearNominalLoadN;
    P.UnloadedRadiusM = Constants::MercedesAmgRearRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKx1 = Constants::MercedesAmgRearPKx1;
    P.PDx2 = Constants::MercedesAmgRearPDx2;
    P.PKy1 = Constants::MercedesAmgRearPKy1;
    P.PKy2 = Constants::MercedesAmgRearPKy2;
    P.PEy2 = Constants::MercedesAmgRearPEy2;
    P.QDz1 = Constants::QDz1;
    return P;
}

FMF62Params FMF62Params::PirelliDheBmwM4Front()
{
    FMF62Params P;
    P.NominalLoadN = Constants::BmwM4FrontNominalLoadN;
    P.UnloadedRadiusM = Constants::BmwM4FrontRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKy1 = Constants::BmwM4FrontPKy1;
    P.PKy2 = Constants::BmwM4FrontPKy2;
    return P;
}

FMF62Params FMF62Params::PirelliDheBmwM4Rear()
{
    FMF62Params P;
    P.NominalLoadN = Constants::BmwM4RearNominalLoadN;
    P.UnloadedRadiusM = Constants::BmwM4RearRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKx1 = Constants::BmwM4RearPKx1;
    P.PDx2 = Constants::BmwM4RearPDx2;
    P.PKy1 = Constants::BmwM4RearPKy1;
    P.PKy2 = Constants::BmwM4RearPKy2;
    P.PEy2 = Constants::BmwM4RearPEy2;
    P.QDz1 = Constants::QDz1;
    return P;
}

FMF62Params FMF62Params::PirelliDheMcLaren720SFront()
{
    FMF62Params P;
    P.NominalLoadN = Constants::McLaren720SFrontNominalLoadN;
    P.UnloadedRadiusM = Constants::McLaren720SFrontRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKy1 = Constants::McLaren720SFrontPKy1;
    P.PKy2 = Constants::McLaren720SFrontPKy2;
    return P;
}

FMF62Params FMF62Params::PirelliDheMcLaren720SRear()
{
    FMF62Params P;
    P.NominalLoadN = Constants::McLaren720SRearNominalLoadN;
    P.UnloadedRadiusM = Constants::McLaren720SRearRadiusM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKx1 = Constants::McLaren720SRearPKx1;
    P.PDx2 = Constants::McLaren720SRearPDx2;
    P.PKy1 = Constants::McLaren720SRearPKy1;
    P.PKy2 = Constants::McLaren720SRearPKy2;
    P.PEy2 = Constants::McLaren720SRearPEy2;
    P.QDz1 = Constants::QDz1;
    return P;
}

FMF62Params FMF62Params::ForGt3Axle(ETourVehicleId VehicleId, bool bFront)
{
    switch (VehicleId)
    {
    case ETourVehicleId::Porsche992Gt3R:
        return bFront ? PirelliDhePorsche992Front() : PirelliDhePorsche992Rear();
    case ETourVehicleId::MercedesAmgGt3Evo:
        return bFront ? PirelliDheMercedesAmgFront() : PirelliDheMercedesAmgRear();
    case ETourVehicleId::BmwM4Gt3:
        return bFront ? PirelliDheBmwM4Front() : PirelliDheBmwM4Rear();
    case ETourVehicleId::McLaren720SGt3:
        return bFront ? PirelliDheMcLaren720SFront() : PirelliDheMcLaren720SRear();
    case ETourVehicleId::HuracanGt3:
    default:
        return bFront ? PirelliDheGT3Front() : PirelliDheGT3Rear();
    }
}

FMF62Params FMF62Params::ForGt3AxleWet(ETourVehicleId VehicleId, bool bFront)
{
    FMF62Params P = ForGt3Axle(VehicleId, bFront);
    P.NominalPressureKPa = Constants::WhbNominalPressureKPa;
    P.PDx1 = Constants::WhbPDx1;
    P.PDy1 = Constants::WhbPDy1;
    P.PCx1 = Constants::WhbPCx1;
    P.PCy1 = Constants::WhbPCy1;
    P.PKx1 *= Constants::WhbLongStiffScale;
    P.PKy1 *= Constants::WhbCorneringStiffScale;
    return P;
}

FMF62Params FMF62Params::PirelliWhbGT3Front()
{
    return ForGt3AxleWet(ETourVehicleId::HuracanGt3, true);
}

FMF62Params FMF62Params::PirelliWhbGT3Rear()
{
    return ForGt3AxleWet(ETourVehicleId::HuracanGt3, false);
}

FThermal3ZoneParams FThermal3ZoneParams::PirelliWhbGT3()
{
    FThermal3ZoneParams P;
    P.ColdPressureKPa = Constants::WhbColdPressureKPa;
    P.ZoneTreadHeatCapacityJPerK = Constants::WhbZoneTreadHeatCapacityJPerK;
    P.CarcassHeatCapacityJPerK = Constants::WhbCarcassHeatCapacityJPerK;
    P.CoolBaseZoneWPerK = Constants::WhbCoolBaseZoneWPerK;
    P.CoolSpeedZoneWPerKPerMps = Constants::WhbCoolSpeedZoneWPerKPerMps;
    P.RoadConductionZoneWPerK = Constants::WhbRoadConductionZoneWPerK;
    P.CarcassCoolBaseWPerK = Constants::WhbCarcassCoolBaseWPerK;
    P.CarcassCoolSpeedWPerKPerMps = Constants::WhbCarcassCoolSpeedWPerKPerMps;
    P.WetEvapCoolBaseZoneWPerK = Constants::WhbWetEvapCoolBaseZoneWPerK;
    P.WetEvapCoolSpeedZoneWPerKPerMps = Constants::WhbWetEvapCoolSpeedZoneWPerKPerMps;
    P.FlashSlipHeatFraction = Constants::WhbFlashSlipHeatFraction;
    P.CarcassSlipHeatFraction = Constants::WhbCarcassSlipHeatFraction;
    P.RollingHysteresisTreadFraction = Constants::WhbRollingHysteresisTreadFraction;
    P.RollingHysteresisCarcassFraction = Constants::WhbRollingHysteresisCarcassFraction;
    P.OptimalLowC = Constants::WhbOptimalLowC;
    P.OptimalHighC = Constants::WhbOptimalHighC;
    P.ColdTempC = Constants::WhbColdTempC;
    P.HotTempC = Constants::WhbHotTempC;
    P.ColdGrip = Constants::WhbColdGrip;
    P.HotGrip = Constants::WhbHotGrip;
    P.FlashOverheatOnsetC = Constants::WhbFlashOverheatOnsetC;
    P.FlashOverheatSpanC = Constants::WhbFlashOverheatSpanC;
    P.FlashOverheatMaxLoss = Constants::WhbFlashOverheatMaxLoss;
    P.OverheatWearTempC = Constants::WhbOverheatWearTempC;
    P.OverheatWearMult = Constants::WhbOverheatWearMult;
    return P;
}

double SolveSlipRatioForForce(double TargetFxN, double LoadN, double CamberRad,
    double PressureKPa, double SurfaceMuScale, const FMF62Params& P,
    double* OutPeakForceXN, double LooseSurfaceBlend,
    double ThermalMuScale, double RubberTempC, double WetFilmBlend)
{
    if (OutPeakForceXN != nullptr)
    {
        *OutPeakForceXN = 0.0;
    }
    if (!FMath::IsFinite(TargetFxN) || !FMath::IsFinite(LoadN) || !FMath::IsFinite(CamberRad)
        || !FMath::IsFinite(PressureKPa) || !FMath::IsFinite(SurfaceMuScale)
        || !FMath::IsFinite(ThermalMuScale) || LoadN <= 0.0)
    {
        return 0.0;
    }

    const double Fz0 = FMath::Max(100.0, FiniteOr(P.NominalLoadN, Constants::Gt3FrontNominalLoadN));
    const double Pi0 = FMath::Max(50.0, FiniteOr(P.NominalPressureKPa, Constants::Gt3NominalPressureKPa));
    const double Dfz = FMath::Clamp((LoadN - Fz0) / Fz0, Constants::MinDfz, Constants::MaxDfz);
    const double Dpi = FMath::Clamp((PressureKPa - Pi0) / Pi0, -Constants::MaxAbsDpi, Constants::MaxAbsDpi);
    const double SurfLambdaMu = FMath::Clamp(SurfaceMuScale, 0.0, Constants::MaxSurfaceMuScale);
    const double ThermLambdaMu = FMath::Clamp(ThermalMuScale, 0.0, Constants::MaxSurfaceMuScale);
    const double Gamma = FMath::Clamp(CamberRad, -Constants::MaxCamberRad, Constants::MaxCamberRad);
    const double LooseBlend = FMath::Clamp(FiniteOr(LooseSurfaceBlend, 0.0), 0.0, 1.0);
    const double SafeWetBlend = FMath::Clamp(FiniteOr(WetFilmBlend, 0.0), 0.0, 1.0);

    if (SurfLambdaMu <= 0.0 || ThermLambdaMu <= 0.0)
    {
        return 0.0;
    }

    const FPureLongParams L = ComputePureLongParams(
        LoadN, Dfz, Dpi, Gamma, SurfLambdaMu, ThermLambdaMu, RubberTempC, LooseBlend, SafeWetBlend, P);
    if (OutPeakForceXN != nullptr)
    {
        *OutPeakForceXN = L.Dx;
    }
    if (!(L.Dx > 1.0e-6) || !(L.Bx > 1.0e-6))
    {
        return 0.0;
    }

    const double Y = FMath::Clamp(TargetFxN / L.Dx, -1.0, 1.0);
    const double AbsY = FMath::Abs(Y);
    if (AbsY <= 1.0e-12)
    {
        return 0.0;
    }

    // Invert MagicSine: sin(Cx * atan(u)) = |Y| -> u = tan(asin(|Y|) / Cx).
    const double Angle = FMath::Min(
        FMath::Asin(FMath::Min(AbsY, 0.999999)) / L.Cx,
        0.5 * UE_DOUBLE_PI - 1.0e-3);
    const double TargetU = FMath::Tan(Angle);

    // Solve z - Ex * (z - atan(z)) = TargetU for z = Bx * |kappa| (strictly monotone for Ex < 1).
    double Z = TargetU;
    for (int32 Iter = 0; Iter < 5; ++Iter)
    {
        const double AtanZ = FMath::Atan(Z);
        const double Residual = (Z - L.Ex * (Z - AtanZ)) - TargetU;
        const double Deriv = (1.0 - L.Ex) + L.Ex / (1.0 + Z * Z);
        Z = FMath::Max(0.0, Z - Residual / FMath::Max(1.0e-6, Deriv));
    }

    const double Kappa = (Y >= 0.0 ? 1.0 : -1.0) * (Z / L.Bx);
    return FMath::Clamp(Kappa, -Constants::MaxSlipRatio, Constants::MaxSlipRatio);
}

FMF62Output Evaluate(const FMF62Input& In, const FMF62Params& P)
{
    FMF62Output Out;

    if (!FMath::IsFinite(In.LoadN) || !FMath::IsFinite(In.SlipRatio)
        || !FMath::IsFinite(In.SlipAngleRad) || !FMath::IsFinite(In.CamberRad)
        || !FMath::IsFinite(In.ForwardSpeedMps) || !FMath::IsFinite(In.PressureKPa)
        || !FMath::IsFinite(In.SurfaceMuScale) || In.LoadN <= 0.0)
    {
        return Out;
    }

    const double Fz = In.LoadN;
    const double Fz0 = FMath::Max(100.0, FiniteOr(P.NominalLoadN, Constants::Gt3FrontNominalLoadN));
    const double R0 = FMath::Max(0.15, FiniteOr(P.UnloadedRadiusM, Constants::Gt3FrontRadiusM));
    const double Pi0 = FMath::Max(50.0, FiniteOr(P.NominalPressureKPa, Constants::Gt3NominalPressureKPa));

    const double Dfz = FMath::Clamp((Fz - Fz0) / Fz0, Constants::MinDfz, Constants::MaxDfz);
    const double Dpi = FMath::Clamp((In.PressureKPa - Pi0) / Pi0, -Constants::MaxAbsDpi, Constants::MaxAbsDpi);
    const double SurfLambdaMu = FMath::Clamp(In.SurfaceMuScale, 0.0, Constants::MaxSurfaceMuScale);
    const double ThermLambdaMu = FMath::Clamp(FiniteOr(In.ThermalMuScale, 1.0), 0.0, Constants::MaxSurfaceMuScale);
    const double TotalLambdaMu = FMath::Clamp(SurfLambdaMu * ThermLambdaMu, 0.0, Constants::MaxSurfaceMuScale);
    const double RubberTempC = FiniteOr(In.RubberTempC, Constants::Gt3PeakTempC);
    Out.NormalizedLoadDfz = Dfz;

    if (TotalLambdaMu <= 0.0)
    {
        return Out;
    }

    const double Kappa = FMath::Clamp(In.SlipRatio, -Constants::MaxSlipRatio, Constants::MaxSlipRatio);
    const double Alpha = FMath::Clamp(In.SlipAngleRad, -0.5 * UE_DOUBLE_PI, 0.5 * UE_DOUBLE_PI);
    const double Gamma = FMath::Clamp(In.CamberRad, -Constants::MaxCamberRad, Constants::MaxCamberRad);

    // Wheel-frame lateral slip convention: turning RIGHT has Alpha < 0 -> AlphaY > 0 -> Fy > 0.
    const double AlphaY = -Alpha;
    // Bounded tangent slip prevents tan(+-pi/2) blowup while matching tan(AlphaY) across driving range.
    const double SinAlphaY = FMath::Sin(AlphaY);
    const double CosAlpha = FMath::Cos(Alpha);
    const double TanAlphaSafe = SinAlphaY / FMath::Max(Constants::MinCosAlphaTanFloor, FMath::Abs(CosAlpha));

    const double LooseBlend = FMath::Clamp(FiniteOr(In.LooseSurfaceBlend, 0.0), 0.0, 1.0);
    const double WetFilmBlend = FMath::Clamp(FiniteOr(In.WetFilmBlend, 0.0), 0.0, 1.0);
    const double HydroFactor = FMath::Clamp(FiniteOr(In.HydroplaneFactor, 0.0), 0.0, 1.0);

    // =========================================================================
    // 1. Pure Longitudinal Force F_x0(kappa, F_z, gamma)
    // =========================================================================
    const FPureLongParams LongP = ComputePureLongParams(
        Fz, Dfz, Dpi, Gamma, SurfLambdaMu, ThermLambdaMu, RubberTempC, LooseBlend, WetFilmBlend, P);
    const double MuX = LongP.MuX;
    const double Dx = LongP.Dx;
    const double KxKappa = LongP.KxKappa;
    const double Fx0 = MagicSine(LongP.Dx, LongP.Cx, LongP.Bx, LongP.Ex, Kappa);

    // =========================================================================
    // 2. Pure Lateral Force F_y0(alpha, F_z, gamma)
    //    Includes load-dependent K_yalpha(F_z) -> alpha_peak(F_z) migration,
    //    outer-wheel negative-camber lateral grip gain, and camber thrust.
    // =========================================================================
    const double SmoothSignAlphaY = FMath::Tanh(AlphaY / Constants::CamberGainSmoothAlphaRad);
    const double DeltaCamberMu = (P.PDy3GainPerRad * SmoothSignAlphaY * Gamma)
        - (P.PDy3LossPerRad2 * Gamma * Gamma);
    const double CamberMuY = FMath::Clamp(
        1.0 + DeltaCamberMu, Constants::MinCamberMuScale, Constants::MaxCamberMuYScale);
    const double PressMuY = FMath::Clamp(
        1.0 + P.PPy4 * Dpi * Dpi, Constants::MinPressureMuScale, Constants::MaxPressureMuScale);
    const double BaseMuY = FMath::Max(Constants::MinBaseMuFraction * P.PDy1, P.PDy1 + P.PDy2 * Dfz);
    const double MuY = BaseMuY * PressMuY * CamberMuY * TotalLambdaMu;
    const double Dy = Fz * MuY;
    double Cy = FMath::Max(Constants::MinShapeFactorC, P.PCy1);

    // Decoupled stiffness scaling: LowMuStiffScale reflects surface shear compliance
    // (grass/wet/gravel; wet film uses WetFilmStiffExponent = 0.68 so dry-slick peak alpha
    // narrows from 6.9 deg -> 4.5-5.5 deg) while ThermalModulusScale applies the physically
    // signed rubber viscoelastic modulus curve.
    const double LatStiffExp = (WetFilmBlend > 1.0e-12)
        ? FMath::Lerp(Constants::LowMuSurfaceStiffExponent, Constants::WetFilmStiffExponent, WetFilmBlend)
        : Constants::LowMuSurfaceStiffExponent;
    const double LowMuStiffScale = FMath::Pow(
        FMath::Clamp(SurfLambdaMu, 0.0, 1.0), LatStiffExp);
    const double ThermalModulusScale = EvaluateThermalModulusScale(RubberTempC);
    const double LoadNormSat = Fz / FMath::Max(1.0, (P.PKy2 + P.PKy5 * Gamma * Gamma) * Fz0);
    double KyAlpha = FMath::Max(
        Constants::MinCorneringStiffNPerRad,
        P.PKy1 * Fz0 * FMath::Sin(P.PKy4 * FMath::Atan(LoadNormSat))
            * FMath::Clamp(1.0 - P.PKy3 * FMath::Abs(Gamma), Constants::MinCamberStiffScale, 1.0)
            * FMath::Clamp(1.0 + P.PPy1 * Dpi, Constants::MinStiffPressScale, Constants::MaxStiffPressScale)
            * LowMuStiffScale
            * ThermalModulusScale);
    double Ey = FMath::Clamp(P.PEy1 + P.PEy2 * Dfz, Constants::MinCurvatureE, Constants::MaxCurvatureE);
    if (LooseBlend > 1.0e-12)
    {
        Cy = FMath::Max(Constants::MinShapeFactorC, FMath::Lerp(Cy, Constants::LooseSurfaceCyTarget, LooseBlend));
        Ey = FMath::Clamp(FMath::Lerp(Ey, Constants::LooseSurfaceEyTarget, LooseBlend),
            Constants::MinCurvatureE, Constants::MaxCurvatureE);
        KyAlpha = FMath::Max(Constants::MinCorneringStiffNPerRad,
            KyAlpha * FMath::Lerp(1.0, Constants::LooseSurfaceLatStiffScale, LooseBlend));
    }

    const double By = KyAlpha / FMath::Max(Cy * Dy, 1.0e-3);

    // Camber thrust shift enters the MF6.2 slip argument so camber thrust stays
    // bounded cleanly within Dy even at zero slip angle and scales with surface friction.
    const double KyGamma = Fz * FMath::Max(0.0, P.PKy6 + P.PKy7 * Dfz) * LowMuStiffScale;
    const double ShyGamma = (KyGamma * Gamma) / FMath::Max(KyAlpha, 1.0);
    const double AlphaYStar = AlphaY + ShyGamma;
    const double Fy0 = MagicSine(Dy, Cy, By, Ey, AlphaYStar);

    // =========================================================================
    // 3. Combined-Slip Cosine Weighting (G_xalpha, G_ykappa)
    // =========================================================================
    const double BxAlpha = P.RBx1 * FMath::Cos(FMath::Atan(P.RBx2 * Kappa));
    const double GxAlpha = FMath::Clamp(
        FMath::Cos(P.RCx1 * FMath::Atan(BxAlpha * AlphaY)),
        Constants::MinCombinedWeight,
        1.0);

    const double ByKappa = P.RBy1 * FMath::Cos(FMath::Atan(P.RBy2 * AlphaY));
    const double GyMinWeight = (Kappa > Constants::LegacyWheelSpinEvalKappa)
        ? Constants::MinCombinedWeightSpin
        : Constants::MinCombinedWeight;
    const double GyKappa = FMath::Clamp(
        FMath::Cos(P.RCy1 * FMath::Atan(ByKappa * Kappa)),
        GyMinWeight,
        1.0);

    double Fx = GxAlpha * Fx0;
    double Fy = GyKappa * Fy0;

    // Smooth friction-ellipse envelope guard under extreme combined slip (+-90 deg / lockup).
    const double NormX = (Dx > 1.0e-6) ? (Fx / Dx) : 0.0;
    const double NormY = (Dy > 1.0e-6) ? (Fy / Dy) : 0.0;
    const double EllipseMag = FMath::Sqrt(NormX * NormX + NormY * NormY);
    if (EllipseMag > 1.0)
    {
        const double InvMag = 1.0 / EllipseMag;
        Fx *= InvMag;
        Fy *= InvMag;
    }

    // =========================================================================
    // 4. MF6.2 Pneumatic Trail t_p(alpha, F_z) with Negative Sign Reversal
    //    and Residual Aligning Torque M_zr
    // =========================================================================
    const double DtBase = R0 * (Fz / Fz0) * FMath::Max(Constants::MinNormTrailQDz, P.QDz1 + P.QDz2 * Dfz)
        * FMath::Clamp(1.0 - P.QDz3 * FMath::Abs(Gamma), Constants::MinTrailCamberScale, 1.0)
        * FMath::Clamp(1.0 + P.QPz1 * Dpi, Constants::MinTrailPressScale, Constants::MaxTrailPressScale);
    double Dt = FMath::Clamp(DtBase, Constants::MinPneumaticTrailM, Constants::MaxPneumaticTrailM);
    if (HydroFactor > 1.0e-9)
    {
        // Wave 1B: Hydrodynamic water wedge lifts contact patch leading edge, collapsing pneumatic trail
        // up to 85% (MaxHydroplaneTrailLoss) for authentic light/floating steering feel in puddles.
        Dt *= (1.0 - TourWetPhysics::Constants::MaxHydroplaneTrailLoss * HydroFactor);
    }

    const double Bt = FMath::Clamp(
        P.QBz1 + P.QBz2 * Dfz + P.QBz3 * Dfz * Dfz,
        Constants::MinTrailStiffnessBt,
        Constants::MaxTrailStiffnessBt);
    const double Ct = FMath::Max(Constants::MinTrailShapeCt, P.QCz1);
    const double Et = FMath::Clamp(P.QEz1, Constants::MinCurvatureE, Constants::MaxCurvatureE);

    const double StiffRatio = KxKappa / FMath::Max(KyAlpha, 1.0);
    const double AlphaTEq = FMath::Sqrt(AlphaY * AlphaY + (StiffRatio * Kappa) * (StiffRatio * Kappa));
    const double BtA = Bt * AlphaTEq;
    const double TrailCosArg = Ct * FMath::Atan(BtA - Et * (BtA - FMath::Atan(BtA)));
    const double PneumaticTrailM = Dt * FMath::Cos(TrailCosArg) * FMath::Max(0.0, CosAlpha);

    // Residual torque M_zr (zero at gamma=0 for clean symmetric straight-line zero torque).
    const double Br = FMath::Max(Constants::MinResidualDecayBr, P.QBz9 + P.QBz10 * By * Cy);
    const double Dr = Fz * R0 * (P.QDz8 + P.QDz9 * Dfz) * Gamma;
    const double ResidualTorqueNm = Dr * FMath::Cos(FMath::Atan(Br * AlphaTEq)) * FMath::Max(0.0, CosAlpha);
    const double AlignTorqueNm = PneumaticTrailM * Fy + ResidualTorqueNm;

    // Exact analytical MF6.2 peak lateral slip angle: MagicSine peaks where
    // C_y * atan(u) = pi/2 -> u = tan(pi / (2*C_y)), then solve z - E_y*(z - atan(z)) = u
    // for z = B_y * alpha_peak (strictly monotone for E_y < 1; 4 Newton steps reach <1e-6 rad).
    double AlphaPeakEstRad = Constants::MaxAlphaPeakEstRad;
    if (Cy > 1.0 + 1.0e-3 && By > 1.0e-3)
    {
        const double TargetU = FMath::Tan(0.5 * UE_DOUBLE_PI / Cy);
        double Z = TargetU;
        for (int32 Iter = 0; Iter < 4; ++Iter)
        {
            const double AtanZ = FMath::Atan(Z);
            const double Residual = (Z - Ey * (Z - AtanZ)) - TargetU;
            const double Deriv = (1.0 - Ey) + Ey / (1.0 + Z * Z);
            Z = FMath::Max(0.0, Z - Residual / FMath::Max(1.0e-6, Deriv));
        }
        AlphaPeakEstRad = FMath::Clamp(Z / By, Constants::MinAlphaPeakEstRad, Constants::MaxAlphaPeakEstRad);
    }

    // Frictional slip power for 3-zone thermal coupling.
    const double SpeedEff = FMath::Max(FMath::Abs(In.ForwardSpeedMps), Constants::SlipPowerSpeedFloorMps);
    const double VLongSlip = Kappa * SpeedEff;
    const double VLatSlip = TanAlphaSafe * SpeedEff;
    const double SlipPowerW = FMath::Max(0.0, FMath::Abs(Fx * VLongSlip) + FMath::Abs(Fy * VLatSlip));

    Out.FxN = FMath::IsFinite(Fx) ? Fx : 0.0;
    Out.FyN = FMath::IsFinite(Fy) ? Fy : 0.0;
    Out.FxPureN = FMath::IsFinite(Fx0) ? Fx0 : 0.0;
    Out.FyPureN = FMath::IsFinite(Fy0) ? Fy0 : 0.0;
    Out.GxAlpha = GxAlpha;
    Out.GyKappa = GyKappa;
    Out.MuX = MuX;
    Out.MuY = MuY;
    Out.PeakForceXN = Dx;
    Out.PeakForceYN = Dy;
    Out.CorneringStiffnessNPerRad = KyAlpha;
    Out.LongSlipStiffnessN = KxKappa;
    Out.PneumaticTrailM = FMath::IsFinite(PneumaticTrailM) ? PneumaticTrailM : 0.0;
    Out.ResidualTorqueNm = FMath::IsFinite(ResidualTorqueNm) ? ResidualTorqueNm : 0.0;
    Out.AlignTorqueNm = FMath::IsFinite(AlignTorqueNm) ? AlignTorqueNm : 0.0;
    Out.SlipPowerW = FMath::IsFinite(SlipPowerW) ? SlipPowerW : 0.0;
    Out.EffectiveAlphaPeakRad = AlphaPeakEstRad;
    return Out;
}

double FindPeakLateralSlipAngleRad(double LoadN, double CamberRad,
    const FMF62Params& P, double* OutPeakMuY,
    double SurfaceMuScale, double LooseSurfaceBlend)
{
    if (!FMath::IsFinite(LoadN) || LoadN <= 0.0)
    {
        if (OutPeakMuY != nullptr)
        {
            *OutPeakMuY = 0.0;
        }
        return 0.0;
    }

    // Coarse-to-fine deterministic sweep over [0.5 deg, 25 deg] (turning right: Alpha < 0, Fy > 0).
    double BestAlphaDeg = 7.0;
    double BestFy = -1.0;
    for (int32 Step = 1; Step <= 250; ++Step)
    {
        const double AlphaDeg = static_cast<double>(Step) * 0.1;
        FMF62Input In;
        In.LoadN = LoadN;
        In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
        In.CamberRad = CamberRad;
        In.ForwardSpeedMps = 40.0;
        In.SurfaceMuScale = SurfaceMuScale;
        In.LooseSurfaceBlend = LooseSurfaceBlend;
        const FMF62Output O = Evaluate(In, P);
        if (O.FyN > BestFy)
        {
            BestFy = O.FyN;
            BestAlphaDeg = AlphaDeg;
        }
    }

    // Fine 0.005 deg refinement around coarse peak.
    const double LoDeg = FMath::Max(0.1, BestAlphaDeg - 0.25);
    const double HiDeg = FMath::Min(26.0, BestAlphaDeg + 0.25);
    for (double AlphaDeg = LoDeg; AlphaDeg <= HiDeg + 1e-9; AlphaDeg += 0.005)
    {
        FMF62Input In;
        In.LoadN = LoadN;
        In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
        In.CamberRad = CamberRad;
        In.ForwardSpeedMps = 40.0;
        In.SurfaceMuScale = SurfaceMuScale;
        In.LooseSurfaceBlend = LooseSurfaceBlend;
        const FMF62Output O = Evaluate(In, P);
        if (O.FyN > BestFy)
        {
            BestFy = O.FyN;
            BestAlphaDeg = AlphaDeg;
        }
    }

    if (OutPeakMuY != nullptr)
    {
        *OutPeakMuY = BestFy / LoadN;
    }
    return FMath::DegreesToRadians(BestAlphaDeg);
}

// ============================================================================
// 3-Zone (Inner / Middle / Outer) + Fast Flash-Surface + Brake-Radiant Rim Heat
// ============================================================================

void FThermal3ZoneState::Init(double InitialTreadC, double InitialGasRimC, const FThermal3ZoneParams& P)
{
    const double T = FMath::Clamp(FiniteOr(InitialTreadC, 85.0), P.MinTempC, P.MaxTempC);
    const double G = FMath::Clamp(FiniteOr(InitialGasRimC, T - 10.0), P.MinTempC, P.MaxTempC);
    for (int32 Z = 0; Z < 3; ++Z)
    {
        FlashC[Z] = T;
        TreadC[Z] = T;
        ZoneLoadShare[Z] = 1.0 / 3.0;
    }
    CarcassC = T;
    GasRimC = G;
    const double CavityTempC = Constants::CavityGasRimWeight * GasRimC
        + (1.0 - Constants::CavityGasRimWeight) * CarcassC;
    PressureKPa = P.ColdPressureKPa * (CavityTempC + Constants::KelvinOffsetC)
        / FMath::Max(1.0, P.AmbientC + Constants::KelvinOffsetC);
    EffectiveGripScale = EvaluateThermal3ZoneGripScale(*this, P);
}

double EvaluateThermal3ZoneGripScale(const FThermal3ZoneState& State, const FThermal3ZoneParams& P)
{
    double Weights[3];
    double WeightSum = 0.0;
    for (int32 Z = 0; Z < 3; ++Z)
    {
        const double W = FMath::Max(0.0, FiniteOr(State.ZoneLoadShare[Z], 1.0 / 3.0));
        Weights[Z] = W;
        WeightSum += W;
    }
    if (!(WeightSum > 1.0e-6))
    {
        Weights[0] = Weights[1] = Weights[2] = 1.0 / 3.0;
        WeightSum = 1.0;
    }

    double WeightedScaleSum = 0.0;
    for (int32 Z = 0; Z < 3; ++Z)
    {
        const double BulkScale = ZoneBulkGripScale(FiniteOr(State.TreadC[Z], 85.0), P);
        const double FlashOver = FMath::Max(0.0, FiniteOr(State.FlashC[Z], 85.0) - P.FlashOverheatOnsetC);
        const double FlashFrac = FMath::Clamp(FlashOver / FMath::Max(1.0, P.FlashOverheatSpanC), 0.0, 1.0);
        const double FlashSmooth = FlashFrac * FlashFrac * (3.0 - 2.0 * FlashFrac);
        const double FlashPenalty = 1.0 - P.FlashOverheatMaxLoss * FlashSmooth;
        WeightedScaleSum += (Weights[Z] / WeightSum) * (BulkScale * FlashPenalty);
    }
    return FMath::Clamp(WeightedScaleSum, Constants::MinThermalGripScale, Constants::MaxThermalGripScale);
}

void StepThermal3Zone(FThermal3ZoneState& State, const FThermal3ZoneInput& In,
    const FThermal3ZoneParams& P, double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0))
    {
        State.EffectiveGripScale = EvaluateThermal3ZoneGripScale(State, P);
        return;
    }

    const double PowerW = FMath::Max(0.0, FiniteOr(In.SlipPowerW, 0.0));
    const double RollingW = FMath::Max(0.0, FiniteOr(In.RollingPowerW, 0.0));
    const double SpeedMps = FMath::Abs(FiniteOr(In.ForwardSpeedMps, 0.0));
    const double InwardCamber = FMath::Clamp(FiniteOr(In.InwardCamberRad, 0.0), -Constants::MaxCamberRad, Constants::MaxCamberRad);
    const double LatShift = FMath::Clamp(FiniteOr(In.LateralLoadShift, 0.0), -1.0, 1.0);
    const double RotorC = FMath::Clamp(FiniteOr(In.BrakeRotorTempC, P.AmbientC), P.MinTempC, Constants::MaxBrakeRotorTempC);
    const double Wetness = FMath::Clamp(FiniteOr(In.Wetness, 0.0), 0.0, 1.0);
    const bool bUseWaterDepth = FMath::IsFinite(In.WaterDepthMm) && (In.WaterDepthMm >= 0.0);
    const double WetCoolFactor = bUseWaterDepth
        ? TourWetPhysics::EvaluateWetCoolingFactor(In.WaterDepthMm)
        : Wetness;
    const double DryRoadC = FMath::Clamp(FiniteOr(In.RoadTempC, Constants::DefaultRoadTempC), P.MinTempC, P.MaxTempC);
    const double EffWaterTempC = bUseWaterDepth
        ? ((FMath::IsFinite(In.WaterTempC) && In.WaterTempC > -500.0)
            ? FMath::Clamp(In.WaterTempC, P.MinTempC, P.MaxTempC)
            : FMath::Clamp(P.AmbientC - Constants::DefaultWaterTempOffsetC, P.MinTempC, P.MaxTempC))
        : Constants::DefaultWetRoadTempC;
    const double RoadWetBlend = FMath::Clamp(WetCoolFactor, 0.0, 1.0);
    const double RoadC = RoadWetBlend > 1.0e-6
        ? FMath::Lerp(DryRoadC, EffWaterTempC, RoadWetBlend)
        : DryRoadC;

    // Distribute contact-patch load & energy across [0]=Inner, [1]=Middle, [2]=Outer based on
    // inward camber & cornering roll. Positive inward camber loads Inner; positive LateralLoadShift loads Outer.
    const double Bias = FMath::Clamp(
        P.CamberZoneShiftPerRad * InwardCamber - P.LateralLoadZoneShiftGain * LatShift,
        -Constants::MaxZoneHeatBias,
        Constants::MaxZoneHeatBias);
    const double RawShare[3] = {
        FMath::Clamp((1.0 / 3.0) + Bias, Constants::MinZoneHeatShare, Constants::MaxZoneHeatShare),
        1.0 / 3.0,
        FMath::Clamp((1.0 / 3.0) - Bias, Constants::MinZoneHeatShare, Constants::MaxZoneHeatShare)
    };
    const double ShareNorm = RawShare[0] + RawShare[1] + RawShare[2];
    const double ZoneShare[3] = {
        RawShare[0] / ShareNorm,
        RawShare[1] / ShareNorm,
        RawShare[2] / ShareNorm
    };
    for (int32 Z = 0; Z < 3; ++Z)
    {
        State.ZoneLoadShare[Z] = ZoneShare[Z];
    }

    const double CFlash = FMath::Max(50.0, P.FlashHeatCapacityJPerK);
    const double CTread = FMath::Max(100.0, P.ZoneTreadHeatCapacityJPerK);
    const double CCarcass = FMath::Max(500.0, P.CarcassHeatCapacityJPerK);
    const double CGasRim = FMath::Max(100.0, P.GasRimHeatCapacityJPerK);

    const double KCoolZone = FMath::Max(0.0, P.CoolBaseZoneWPerK + P.CoolSpeedZoneWPerKPerMps * SpeedMps);
    const double KRoadZone = FMath::Max(0.0, P.RoadConductionZoneWPerK);
    const double KWetZone = (WetCoolFactor > 1.0e-6)
        ? (WetCoolFactor * FMath::Max(0.0, P.WetEvapCoolBaseZoneWPerK + P.WetEvapCoolSpeedZoneWPerKPerMps * SpeedMps))
        : 0.0;
    const double KCoolCarcass = FMath::Max(0.0, P.CarcassCoolBaseWPerK + P.CarcassCoolSpeedWPerKPerMps * SpeedMps);
    const double KCoolRim = FMath::Max(0.0, P.RimCoolBaseWPerK + P.RimCoolSpeedWPerKPerMps * SpeedMps);
    const double RollingTreadFrac = FMath::Max(0.0, P.RollingHysteresisTreadFraction);
    const double RollingCarcFrac = FMath::Max(0.0, P.RollingHysteresisCarcassFraction);

    // Substep <= ThermalMaxSubstepS (0.02 s) for unconditional stability of the fast flash layer.
    const int32 SubSteps = FMath::Clamp(FMath::CeilToInt32(Dt / Constants::ThermalMaxSubstepS), 1, 512);
    const double H = Dt / static_cast<double>(SubSteps);

    for (int32 StepIdx = 0; StepIdx < SubSteps; ++StepIdx)
    {
        double NextFlash[3];
        double NextTread[3];
        double TotalTreadToCarcassW = 0.0;

        for (int32 Z = 0; Z < 3; ++Z)
        {
            const double QFlashW = PowerW * P.FlashSlipHeatFraction * ZoneShare[Z];
            const double FlashToTreadW = P.FlashToTreadWPerK * (State.FlashC[Z] - State.TreadC[Z]);
            const double CoolFlashW = KCoolZone * (State.FlashC[Z] - P.AmbientC);
            const double RoadCondW = (KRoadZone + KWetZone) * (State.FlashC[Z] - RoadC);
            NextFlash[Z] = FMath::Clamp(
                State.FlashC[Z] + H * (QFlashW - FlashToTreadW - CoolFlashW - RoadCondW) / CFlash,
                P.MinTempC,
                P.MaxTempC);

            double LateralFlowW = 0.0;
            if (Z > 0)
            {
                LateralFlowW += P.LateralZoneConductanceWPerK * (State.TreadC[Z - 1] - State.TreadC[Z]);
            }
            if (Z < 2)
            {
                LateralFlowW += P.LateralZoneConductanceWPerK * (State.TreadC[Z + 1] - State.TreadC[Z]);
            }
            const double QRollTreadW = RollingW * RollingTreadFrac * ZoneShare[Z];
            const double ToCarcassW = P.ZoneToCarcassWPerK * (State.TreadC[Z] - State.CarcassC);
            TotalTreadToCarcassW += ToCarcassW;

            NextTread[Z] = FMath::Clamp(
                State.TreadC[Z] + H * (FlashToTreadW + QRollTreadW + LateralFlowW - ToCarcassW) / CTread,
                P.MinTempC,
                P.MaxTempC);
        }

        const double QCarcassW = PowerW * P.CarcassSlipHeatFraction + RollingW * RollingCarcFrac;
        const double BrakeToRimW = P.BrakeToRimConductanceWPerK * (RotorC - State.GasRimC);
        const double RimToCarcassW = P.RimToCarcassConductanceWPerK * (State.GasRimC - State.CarcassC);
        const double CoolCarcassW = KCoolCarcass * (State.CarcassC - P.AmbientC);
        const double CoolRimW = KCoolRim * (State.GasRimC - P.AmbientC);

        const double NextCarcass = FMath::Clamp(
            State.CarcassC + H * (QCarcassW + TotalTreadToCarcassW + RimToCarcassW - CoolCarcassW) / CCarcass,
            P.MinTempC,
            P.MaxTempC);
        const double NextGasRim = FMath::Clamp(
            State.GasRimC + H * (BrakeToRimW - RimToCarcassW - CoolRimW) / CGasRim,
            P.MinTempC,
            P.MaxTempC);

        for (int32 Z = 0; Z < 3; ++Z)
        {
            State.FlashC[Z] = NextFlash[Z];
            State.TreadC[Z] = NextTread[Z];
        }
        State.CarcassC = NextCarcass;
        State.GasRimC = NextGasRim;
    }

    // Ideal-gas hot tire pressure driven by cavity gas + rim temperature (65%) and carcass (35%).
    const double CavityTempC = Constants::CavityGasRimWeight * State.GasRimC
        + (1.0 - Constants::CavityGasRimWeight) * State.CarcassC;
    State.PressureKPa = P.ColdPressureKPa * (CavityTempC + Constants::KelvinOffsetC)
        / FMath::Max(1.0, P.AmbientC + Constants::KelvinOffsetC);
    State.EffectiveGripScale = EvaluateThermal3ZoneGripScale(State, P);
}
} // namespace TourTireMF62
