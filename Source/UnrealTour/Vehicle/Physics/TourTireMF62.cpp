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
    const double EdgeDrop = FMath::Clamp(P.WindowEdgeGripDrop, 0.0, Constants::MaxWindowEdgeGripDrop);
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
        const double K = FMath::Clamp(P.ColdCurveConcavity, 0.0, Constants::MaxThermalCurveShape);
        const double Shape = U + K * U * (1.0 - U);
        return FMath::Lerp(P.ColdGrip, EdgeGrip, Shape);
    }
    const double Denom = FMath::Max(1.0, P.HotTempC - OptHigh);
    const double V = FMath::Clamp((TempC - OptHigh) / Denom, 0.0, 1.0);
    const double K = FMath::Clamp(P.HotCurveConvexity, 0.0, Constants::MaxThermalCurveShape);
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
    const double StiffExp = (WetFilmBlend > Constants::BlendActiveEps)
        ? FMath::Lerp(Constants::LowMuSurfaceStiffExponent, Constants::WetFilmStiffExponent, FMath::Clamp(WetFilmBlend, 0.0, 1.0))
        : Constants::LowMuSurfaceStiffExponent;
    const double LowMuStiffScale = FMath::Pow(
        FMath::Clamp(SurfaceLambdaMu, 0.0, 1.0), StiffExp);
    const double ThermalModulusScale = EvaluateThermalModulusScale(RubberTempC, P.bFullWetCompound);
    L.KxKappa = Fz * FMath::Max(Constants::MinLongStiffnessNorm, P.PKx1 + P.PKx2 * Dfz)
        * FMath::Exp(P.PKx3 * Dfz)
        * FMath::Clamp(1.0 + P.PPx1 * Dpi, Constants::MinStiffPressScale, Constants::MaxStiffPressScale)
        * LowMuStiffScale
        * ThermalModulusScale;
    L.Ex = FMath::Clamp(P.PEx1 + P.PEx2 * Dfz, Constants::MinCurvatureE, Constants::MaxCurvatureE);
    if (LooseBlend > Constants::BlendActiveEps)
    {
        const double LB = FMath::Clamp(LooseBlend, 0.0, 1.0);
        L.Cx = FMath::Max(Constants::MinShapeFactorC, FMath::Lerp(L.Cx, Constants::LooseSurfaceCxTarget, LB));
        L.Ex = FMath::Clamp(FMath::Lerp(L.Ex, Constants::LooseSurfaceExTarget, LB),
            Constants::MinCurvatureE, Constants::MaxCurvatureE);
        L.KxKappa *= FMath::Lerp(1.0, Constants::LooseSurfaceLongStiffScale, LB);
    }
    L.Bx = L.KxKappa / FMath::Max(L.Cx * L.Dx, Constants::MinMagicDenomN);
    return L;
}
} // namespace

double EvaluateLateralCurvatureEy(double Dfz, const FMF62Params& P)
{
    const double SafeDfz = FMath::Clamp(FiniteOr(Dfz, 0.0), Constants::MinDfz, Constants::MaxDfz);
    const double EyRaw = P.PEy1 + P.PEy2 * SafeDfz;
    double Ey = EyRaw;
    if (EyRaw > P.PEy1)
    {
        // C1 hyperbolic tangent cap: matches value (PEy1) and derivative (dEy/dEyRaw = 1) at EyRaw = PEy1
        // while smoothly saturating below MaxHighLoadCurvatureEy (0.25) at high aero/braking vertical loads.
        const double Span = Constants::MaxHighLoadCurvatureEy - P.PEy1;
        if (Span > Constants::MinPositiveTol)
        {
            Ey = P.PEy1 + Span * FMath::Tanh((EyRaw - P.PEy1) / Span);
        }
        else
        {
            Ey = FMath::Min(EyRaw, Constants::MaxHighLoadCurvatureEy);
        }
    }
    return FMath::Clamp(Ey, Constants::MinCurvatureE, Constants::MaxHighLoadCurvatureEy);
}

double EvaluateRelaxationLengthLatM(double LoadN, double NominalLoadN, double PressureKPa,
    double NominalPressureKPa, double SidewallHeightM, bool bWetCompound)
{
    const double SafeFz0 = (FMath::IsFinite(NominalLoadN) && NominalLoadN > 0.0)
        ? FMath::Max(Constants::MinNominalLoadN, NominalLoadN)
        : Constants::Gt3FrontNominalLoadN;
    const double SafeFz = (FMath::IsFinite(LoadN) && LoadN > 0.0) ? LoadN : 0.0;
    const double LoadRatio = FMath::Clamp(SafeFz / SafeFz0, Constants::RelaxLoadRatioMin, Constants::RelaxLoadRatioMax);

    const double SafePi0 = (FMath::IsFinite(NominalPressureKPa) && NominalPressureKPa > 0.0)
        ? FMath::Max(Constants::MinNominalPressureKPa, NominalPressureKPa)
        : (bWetCompound ? Constants::WhbNominalPressureKPa : Constants::Gt3NominalPressureKPa);
    const double Dpi = (FMath::IsFinite(PressureKPa) && PressureKPa > 0.0)
        ? FMath::Clamp((PressureKPa - SafePi0) / SafePi0, -Constants::RelaxMaxAbsDpi, Constants::RelaxMaxAbsDpi)
        : 0.0;

    const double SafeSidewallM = (FMath::IsFinite(SidewallHeightM) && SidewallHeightM > 0.0)
        ? FMath::Clamp(SidewallHeightM, Constants::RelaxMinSidewallHeightM, Constants::RelaxMaxSidewallHeightM)
        : Constants::Gt3FrontSidewallHeightM;

    const double SidewallSpanM = FMath::Max(Constants::MinPositiveTol, Constants::Gt3RearSidewallHeightM - Constants::Gt3FrontSidewallHeightM);
    const double SidewallSlope = (Constants::RelaxLatRearBaseM - Constants::RelaxLatFrontBaseM) / SidewallSpanM;
    double BaseSigmaM = Constants::RelaxLatFrontBaseM
        + SidewallSlope * (SafeSidewallM - Constants::Gt3FrontSidewallHeightM);
    if (bWetCompound)
    {
        BaseSigmaM += Constants::WhbRelaxLatTreadBlockOffsetM;
    }

    const double LoadScale = FMath::Pow(LoadRatio, Constants::RelaxLatLoadExponent);
    const double PressureScale = 1.0 + Constants::RelaxLatPressureSlope * Dpi;
    return FMath::Clamp(BaseSigmaM * LoadScale * PressureScale, Constants::RelaxLatMinM, Constants::RelaxLatMaxM);
}

double EvaluateRelaxationLengthM(double LoadN, double NominalLoadN, double PressureKPa,
    double NominalPressureKPa, double SidewallHeightM)
{
    return EvaluateRelaxationLengthLatM(LoadN, NominalLoadN, PressureKPa, NominalPressureKPa, SidewallHeightM, false);
}

double EvaluateRelaxationLengthLongM(double LoadN, double NominalLoadN, double PressureKPa,
    double NominalPressureKPa, bool bWetCompound)
{
    const double SafeFz0 = (FMath::IsFinite(NominalLoadN) && NominalLoadN > 0.0)
        ? FMath::Max(Constants::MinNominalLoadN, NominalLoadN)
        : Constants::Gt3FrontNominalLoadN;
    const double SafeFz = (FMath::IsFinite(LoadN) && LoadN > 0.0) ? LoadN : 0.0;
    const double LoadRatio = FMath::Clamp(SafeFz / SafeFz0, Constants::RelaxLoadRatioMin, Constants::RelaxLoadRatioMax);

    const double SafePi0 = (FMath::IsFinite(NominalPressureKPa) && NominalPressureKPa > 0.0)
        ? FMath::Max(Constants::MinNominalPressureKPa, NominalPressureKPa)
        : (bWetCompound ? Constants::WhbNominalPressureKPa : Constants::Gt3NominalPressureKPa);
    const double Dpi = (FMath::IsFinite(PressureKPa) && PressureKPa > 0.0)
        ? FMath::Clamp((PressureKPa - SafePi0) / SafePi0, -Constants::RelaxMaxAbsDpi, Constants::RelaxMaxAbsDpi)
        : 0.0;

    const double BaseLongM = bWetCompound ? Constants::RelaxLongWhbBaseM : Constants::RelaxLongDheBaseM;
    const double LoadScale = FMath::Pow(LoadRatio, Constants::RelaxLongLoadExponent);
    const double PressureScale = 1.0 + Constants::RelaxLongPressureSlope * Dpi;
    return FMath::Clamp(BaseLongM * LoadScale * PressureScale, Constants::RelaxLongMinM, Constants::RelaxLongMaxM);
}

double EvaluateThermalModulusScale(double RubberTempC, bool bFullWetCompound)
{
    const double OptLowC  = bFullWetCompound ? Constants::WhbOptimalLowC  : Constants::ThermalModulusOptLowC;
    const double OptHighC = bFullWetCompound ? Constants::WhbOptimalHighC : Constants::ThermalModulusOptHighC;
    const double ColdRefC = bFullWetCompound ? Constants::WhbColdTempC    : Constants::ThermalModulusColdRefC;
    const double HotRefC  = bFullWetCompound ? Constants::WhbHotTempC     : Constants::ThermalModulusHotRefC;
    const double FallbackC = bFullWetCompound ? Constants::WhbPeakTempC   : Constants::Gt3PeakTempC;
    const double T = FiniteOr(RubberTempC, FallbackC);
    if (T >= OptLowC && T <= OptHighC)
    {
        return 1.0;
    }
    if (T < OptLowC)
    {
        const double Denom = FMath::Max(1.0, OptLowC - ColdRefC);
        const double U = FMath::Clamp((OptLowC - T) / Denom, 0.0, 1.0);
        return FMath::Lerp(1.0, Constants::ThermalModulusColdMaxScale, U);
    }
    const double Denom = FMath::Max(1.0, HotRefC - OptHighC);
    const double V = FMath::Clamp((T - OptHighC) / Denom, 0.0, 1.0);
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
    const double Pi0 = FMath::Max(Constants::MinNominalPressureKPa, FiniteOr(P.NominalPressureKPa, Constants::Gt3NominalPressureKPa));
    const double Dpi = FMath::Clamp((PressureKPa - Pi0) / Pi0, -Constants::MaxAbsDpi, Constants::MaxAbsDpi);
    return FMath::Clamp(
        1.0 + P.PPy4 * Dpi * Dpi, Constants::MinPressureMuScale, Constants::MaxPressureMuScale);
}

FMF62Params FMF62Params::FromAxleRow(const FGt3MF62AxleRow& Row)
{
    FMF62Params P;
    P.NominalLoadN = Row.NominalLoadN;
    P.UnloadedRadiusM = Row.UnloadedRadiusM;
    P.SidewallHeightM = Row.SidewallHeightM;
    P.NominalPressureKPa = Constants::Gt3NominalPressureKPa;
    P.PKx1 = Row.PKx1;
    P.PDx2 = Row.PDx2;
    P.PKy1 = Row.PKy1;
    P.PKy2 = Row.PKy2;
    P.PEy2 = Row.PEy2;
    P.QDz1 = Constants::QDz1;
    return P;
}

FMF62Params FMF62Params::ForGt3Axle(ETourVehicleId VehicleId, bool bFront)
{
    const FGt3MF62CarRow& Row = GetGt3CarRow(VehicleId);
    return FromAxleRow(bFront ? Row.Front : Row.Rear);
}

FMF62Params FMF62Params::PirelliDheGT3Front()        { return ForGt3Axle(ETourVehicleId::HuracanGt3, true); }
FMF62Params FMF62Params::PirelliDheGT3Rear()         { return ForGt3Axle(ETourVehicleId::HuracanGt3, false); }
FMF62Params FMF62Params::PirelliDhePorsche992Front() { return ForGt3Axle(ETourVehicleId::Porsche992Gt3R, true); }
FMF62Params FMF62Params::PirelliDhePorsche992Rear()  { return ForGt3Axle(ETourVehicleId::Porsche992Gt3R, false); }
FMF62Params FMF62Params::PirelliDheMercedesAmgFront(){ return ForGt3Axle(ETourVehicleId::MercedesAmgGt3Evo, true); }
FMF62Params FMF62Params::PirelliDheMercedesAmgRear() { return ForGt3Axle(ETourVehicleId::MercedesAmgGt3Evo, false); }
FMF62Params FMF62Params::PirelliDheBmwM4Front()      { return ForGt3Axle(ETourVehicleId::BmwM4Gt3, true); }
FMF62Params FMF62Params::PirelliDheBmwM4Rear()       { return ForGt3Axle(ETourVehicleId::BmwM4Gt3, false); }
FMF62Params FMF62Params::PirelliDheMcLaren720SFront(){ return ForGt3Axle(ETourVehicleId::McLaren720SGt3, true); }
FMF62Params FMF62Params::PirelliDheMcLaren720SRear() { return ForGt3Axle(ETourVehicleId::McLaren720SGt3, false); }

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
    P.bFullWetCompound = true;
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
    P.NominalHotPressureKPa = Constants::WhbNominalPressureKPa;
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
    P.OverheatWearFullTempC = Constants::WhbOverheatWearTempC;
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

    const double Fz0 = FMath::Max(Constants::MinNominalLoadN, FiniteOr(P.NominalLoadN, Constants::Gt3FrontNominalLoadN));
    const double Pi0 = FMath::Max(Constants::MinNominalPressureKPa, FiniteOr(P.NominalPressureKPa, Constants::Gt3NominalPressureKPa));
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
    if (!(L.Dx > Constants::MinPositiveTol) || !(L.Bx > Constants::MinPositiveTol))
    {
        return 0.0;
    }

    const double Y = FMath::Clamp(TargetFxN / L.Dx, -1.0, 1.0);
    const double AbsY = FMath::Abs(Y);
    if (AbsY <= Constants::BlendActiveEps)
    {
        return 0.0;
    }

    // Invert MagicSine: sin(Cx * atan(u)) = |Y| -> u = tan(asin(|Y|) / Cx).
    const double Angle = FMath::Min(
        FMath::Asin(FMath::Min(AbsY, Constants::InverseForceMaxAsinArg)) / L.Cx,
        0.5 * UE_DOUBLE_PI - Constants::InverseForceAngleMarginRad);
    const double TargetU = FMath::Tan(Angle);

    // Solve z - Ex * (z - atan(z)) = TargetU for z = Bx * |kappa| (strictly monotone for Ex < 1).
    double Z = TargetU;
    for (int32 Iter = 0; Iter < Constants::InverseForceNewtonIters; ++Iter)
    {
        const double AtanZ = FMath::Atan(Z);
        const double Residual = (Z - L.Ex * (Z - AtanZ)) - TargetU;
        const double Deriv = (1.0 - L.Ex) + L.Ex / (1.0 + Z * Z);
        Z = FMath::Max(0.0, Z - Residual / FMath::Max(Constants::MinPositiveTol, Deriv));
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
    const double Fz0 = FMath::Max(Constants::MinNominalLoadN, FiniteOr(P.NominalLoadN, Constants::Gt3FrontNominalLoadN));
    const double R0 = FMath::Max(Constants::MinUnloadedRadiusM, FiniteOr(P.UnloadedRadiusM, Constants::Gt3FrontRadiusM));
    const double Pi0 = FMath::Max(Constants::MinNominalPressureKPa, FiniteOr(P.NominalPressureKPa, Constants::Gt3NominalPressureKPa));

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
    const double LatStiffExp = (WetFilmBlend > Constants::BlendActiveEps)
        ? FMath::Lerp(Constants::LowMuSurfaceStiffExponent, Constants::WetFilmStiffExponent, WetFilmBlend)
        : Constants::LowMuSurfaceStiffExponent;
    const double LowMuStiffScale = FMath::Pow(
        FMath::Clamp(SurfLambdaMu, 0.0, 1.0), LatStiffExp);
    const double ThermalModulusScale = EvaluateThermalModulusScale(RubberTempC, P.bFullWetCompound);
    const double LoadNormSat = Fz / FMath::Max(1.0, (P.PKy2 + P.PKy5 * Gamma * Gamma) * Fz0);
    double KyAlpha = FMath::Max(
        Constants::MinCorneringStiffNPerRad,
        P.PKy1 * Fz0 * FMath::Sin(P.PKy4 * FMath::Atan(LoadNormSat))
            * FMath::Clamp(1.0 - P.PKy3 * FMath::Abs(Gamma), Constants::MinCamberStiffScale, 1.0)
            * FMath::Clamp(1.0 + P.PPy1 * Dpi, Constants::MinStiffPressScale, Constants::MaxStiffPressScale)
            * LowMuStiffScale
            * ThermalModulusScale);
    double Ey = EvaluateLateralCurvatureEy(Dfz, P);
    if (LooseBlend > Constants::BlendActiveEps)
    {
        Cy = FMath::Max(Constants::MinShapeFactorC, FMath::Lerp(Cy, Constants::LooseSurfaceCyTarget, LooseBlend));
        Ey = FMath::Clamp(FMath::Lerp(Ey, Constants::LooseSurfaceEyTarget, LooseBlend),
            Constants::MinCurvatureE, Constants::MaxHighLoadCurvatureEy);
        KyAlpha = FMath::Max(Constants::MinCorneringStiffNPerRad,
            KyAlpha * FMath::Lerp(1.0, Constants::LooseSurfaceLatStiffScale, LooseBlend));
    }

    const double By = KyAlpha / FMath::Max(Cy * Dy, Constants::MinMagicDenomN);

    // Camber thrust shift enters the MF6.2 slip argument so camber thrust stays
    // bounded cleanly within Dy even at zero slip angle and scales with surface friction.
    // Physics 2.1 Pillar 3 (P2): Gate camber thrust smoothly to 0 at standstill (<= 0.1 m/s)
    // so parked cars experience zero spurious lateral creep (exact 1.0 >= 0.5 m/s).
    const double CamberSpeedGate = FMath::SmoothStep(
        Constants::CamberThrustSpeedMinMps, Constants::CamberThrustSpeedFullMps, FMath::Abs(In.ForwardSpeedMps));
    const double KyGamma = Fz * FMath::Max(0.0, P.PKy6 + P.PKy7 * Dfz) * LowMuStiffScale;
    const double ShyGamma = ((KyGamma * Gamma) / FMath::Max(KyAlpha, 1.0)) * CamberSpeedGate;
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
    const double SpinFloorBlend = FMath::SmoothStep(
        Constants::SpinWeightBlendStartKappa, Constants::SpinWeightBlendEndKappa, Kappa);
    const double GyMinWeight = FMath::Lerp(
        Constants::MinCombinedWeight, Constants::MinCombinedWeightSpin, SpinFloorBlend);
    const double GyKappa = FMath::Clamp(
        FMath::Cos(P.RCy1 * FMath::Atan(ByKappa * Kappa)),
        GyMinWeight,
        1.0);

    double Fx = GxAlpha * Fx0;
    double Fy = GyKappa * Fy0;

    // Smooth friction-ellipse envelope guard under extreme combined slip (+-90 deg / lockup).
    const double NormX = (Dx > Constants::MinPositiveTol) ? (Fx / Dx) : 0.0;
    const double NormY = (Dy > Constants::MinPositiveTol) ? (Fy / Dy) : 0.0;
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
    if (HydroFactor > Constants::MinHydroBlendEps)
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
    if (Cy > 1.0 + Constants::MinPeakCyMargin && By > Constants::MinMagicDenomN)
    {
        const double TargetU = FMath::Tan(0.5 * UE_DOUBLE_PI / Cy);
        double Z = TargetU;
        for (int32 Iter = 0; Iter < Constants::AlphaPeakNewtonIters; ++Iter)
        {
            const double AtanZ = FMath::Atan(Z);
            const double Residual = (Z - Ey * (Z - AtanZ)) - TargetU;
            const double Deriv = (1.0 - Ey) + Ey / (1.0 + Z * Z);
            Z = FMath::Max(0.0, Z - Residual / FMath::Max(Constants::MinPositiveTol, Deriv));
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

    // Coarse-to-fine deterministic sweep over [0.1 deg, 25.0 deg] (turning right: Alpha < 0, Fy > 0).
    double BestAlphaDeg = Constants::PeakSweepInitDeg;
    double BestFy = -1.0;
    for (int32 Step = 1; Step <= Constants::PeakSweepCoarseSteps; ++Step)
    {
        const double AlphaDeg = static_cast<double>(Step) * Constants::PeakSweepCoarseStepDeg;
        FMF62Input In;
        In.LoadN = LoadN;
        In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
        In.CamberRad = CamberRad;
        In.ForwardSpeedMps = Constants::PeakSweepRefSpeedMps;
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
    const double LoDeg = FMath::Max(Constants::PeakSweepMinDeg, BestAlphaDeg - Constants::PeakSweepRefineHalfSpanDeg);
    const double HiDeg = FMath::Min(Constants::PeakSweepMaxDeg, BestAlphaDeg + Constants::PeakSweepRefineHalfSpanDeg);
    for (double AlphaDeg = LoDeg; AlphaDeg <= HiDeg + Constants::SweepLoopEpsDeg; AlphaDeg += Constants::PeakSweepFineStepDeg)
    {
        FMF62Input In;
        In.LoadN = LoadN;
        In.SlipAngleRad = -FMath::DegreesToRadians(AlphaDeg);
        In.CamberRad = CamberRad;
        In.ForwardSpeedMps = Constants::PeakSweepRefSpeedMps;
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
    const double T = FMath::Clamp(FiniteOr(InitialTreadC, Constants::DefaultInitTreadC), P.MinTempC, P.MaxTempC);
    const double G = FMath::Clamp(FiniteOr(InitialGasRimC, T - Constants::DefaultInitGasRimOffsetC), P.MinTempC, P.MaxTempC);
    for (int32 Z = 0; Z < 3; ++Z)
    {
        FlashC[Z] = T;
        TreadC[Z] = T;
        ZoneLoadShare[Z] = 1.0 / 3.0;
        ZoneWear[Z] = 0.0;
    }
    Blister = 0.0;
    CarcassC = T;
    GasRimC = G;
    const double CavityTempC = Constants::CavityGasRimWeight * GasRimC
        + (1.0 - Constants::CavityGasRimWeight) * CarcassC;
    const double FillRefTempC = FMath::Clamp(
        FiniteOr(P.ColdFillRefTempC, Constants::ColdFillRefTempC), P.MinTempC, P.MaxTempC);
    PressureKPa = P.ColdPressureKPa * (CavityTempC + Constants::KelvinOffsetC)
        / FMath::Max(1.0, FillRefTempC + Constants::KelvinOffsetC);
    EffectiveGripScale = EvaluateThermal3ZoneGripScale(*this, P);
}

double EvaluateOverheatWearMultiplier(double TreadC, const FThermal3ZoneParams& P)
{
    const double MaxMult = FMath::Max(1.0, FiniteOr(P.OverheatWearMult, 1.0));
    if (!FMath::IsFinite(TreadC) || TreadC <= P.OverheatWearTempC || MaxMult <= 1.0)
    {
        return 1.0;
    }
    const double SpanC = P.OverheatWearFullTempC - P.OverheatWearTempC;
    if (SpanC <= Constants::MinPositiveTol)
    {
        return MaxMult;
    }
    const double Frac = FMath::Clamp((TreadC - P.OverheatWearTempC) / SpanC, 0.0, 1.0);
    return FMath::Lerp(1.0, MaxMult, Frac);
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
    if (!(WeightSum > Constants::MinPositiveTol))
    {
        Weights[0] = Weights[1] = Weights[2] = 1.0 / 3.0;
        WeightSum = 1.0;
    }

    double WeightedScaleSum = 0.0;
    for (int32 Z = 0; Z < 3; ++Z)
    {
        const double BulkScale = ZoneBulkGripScale(FiniteOr(State.TreadC[Z], Constants::DefaultInitTreadC), P);
        const double FlashOver = FMath::Max(0.0, FiniteOr(State.FlashC[Z], Constants::DefaultInitTreadC) - P.FlashOverheatOnsetC);
        const double FlashFrac = FMath::Clamp(FlashOver / FMath::Max(1.0, P.FlashOverheatSpanC), 0.0, 1.0);
        const double FlashSmooth = FlashFrac * FlashFrac * (3.0 - 2.0 * FlashFrac);
        const double FlashPenalty = 1.0 - P.FlashOverheatMaxLoss * FlashSmooth;
        WeightedScaleSum += (Weights[Z] / WeightSum) * (BulkScale * FlashPenalty);
    }
    const double MaxBlisterLoss = FMath::Clamp(FiniteOr(P.MaxBlisterGripLoss, 0.0), 0.0, Constants::MaxBlisterGripLossCeiling);
    const double BlisterFrac = FMath::Clamp(FiniteOr(State.Blister, 0.0), 0.0, 1.0);
    const double BlisterPenalty = 1.0 - MaxBlisterLoss * BlisterFrac;
    return FMath::Clamp(WeightedScaleSum * BlisterPenalty, Constants::MinThermalGripScale, Constants::MaxThermalGripScale);
}

double EvaluateThermal3ZoneWearGripScale(const FThermal3ZoneState& State, double WearGripLoss,
    double MinWearGripScale, bool bUseThreePhaseGt3WearCurve)
{
    const double Loss = FMath::Max(0.0, FiniteOr(WearGripLoss, Constants::DefaultZoneWearGripLoss));
    const double Floor = FMath::Clamp(FiniteOr(MinWearGripScale, Constants::MinZoneWearGripFloor),
        Constants::MinZoneWearGripFloor, 1.0);
    const double EndGrip = FMath::Clamp(1.0 - Loss, Constants::MinZoneWearGripFloor, 1.0);
    const double PlateauEndGrip = FMath::Max(EndGrip, Constants::Gt3ZoneWearPhase2EndGrip);
    const double Phase2Span = Constants::Gt3ZoneWearPhase2End - Constants::Gt3ZoneWearPhase1End;
    const double Phase3Span = 1.0 - Constants::Gt3ZoneWearPhase2End;
    const double Phase2Slope = (PlateauEndGrip - 1.0) / Phase2Span;
    const double Drop = PlateauEndGrip - EndGrip;
    const double M0 = FMath::Clamp(Phase2Slope * Phase3Span, -3.0 * Drop, 0.0);

    auto ZoneFactor = [&](double RawWear) -> double
    {
        const double W = FMath::Clamp(FiniteOr(RawWear, 0.0), 0.0, 1.0);
        if (!bUseThreePhaseGt3WearCurve)
        {
            return FMath::Clamp(1.0 - Loss * W, Floor, 1.0);
        }
        if (W <= Constants::Gt3ZoneWearPhase1End)
        {
            return 1.0;
        }
        if (W <= Constants::Gt3ZoneWearPhase2End)
        {
            const double T = (W - Constants::Gt3ZoneWearPhase1End) / Phase2Span;
            return FMath::Lerp(1.0, PlateauEndGrip, T);
        }
        const double U = FMath::Clamp((W - Constants::Gt3ZoneWearPhase2End) / Phase3Span, 0.0, 1.0);
        const double U2 = U * U;
        const double U3 = U2 * U;
        const double H00 = 2.0 * U3 - 3.0 * U2 + 1.0;
        const double H10 = U3 - 2.0 * U2 + U;
        const double H01 = -2.0 * U3 + 3.0 * U2;
        return FMath::Clamp(H00 * PlateauEndGrip + H10 * M0 + H01 * EndGrip, EndGrip, PlateauEndGrip);
    };

    double Weights[3];
    double WeightSum = 0.0;
    for (int32 Z = 0; Z < 3; ++Z)
    {
        const double W = FMath::Max(0.0, FiniteOr(State.ZoneLoadShare[Z], 1.0 / 3.0));
        Weights[Z] = W;
        WeightSum += W;
    }
    if (!(WeightSum > Constants::MinPositiveTol))
    {
        Weights[0] = Weights[1] = Weights[2] = 1.0 / 3.0;
        WeightSum = 1.0;
    }

    double WeightedGrip = 0.0;
    for (int32 Z = 0; Z < 3; ++Z)
    {
        WeightedGrip += (Weights[Z] / WeightSum) * ZoneFactor(State.ZoneWear[Z]);
    }
    return FMath::Clamp(WeightedGrip, Floor, 1.0);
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
    double WetCoolFactor = bUseWaterDepth
        ? TourWetPhysics::EvaluateWetCoolingFactor(In.WaterDepthMm)
        : Wetness;
    if (FMath::IsFinite(In.WetCoolingGrooveScale) && In.WetCoolingGrooveScale < 1.0)
    {
        WetCoolFactor *= FMath::Max(0.0, In.WetCoolingGrooveScale);
    }
    const double DryRoadC = FMath::Clamp(FiniteOr(In.RoadTempC, Constants::DefaultRoadTempC), P.MinTempC, P.MaxTempC);
    const double EffWaterTempC = bUseWaterDepth
        ? ((FMath::IsFinite(In.WaterTempC) && In.WaterTempC > Constants::WaterTempSentinelC)
            ? FMath::Clamp(In.WaterTempC, P.MinTempC, P.MaxTempC)
            : FMath::Clamp(P.AmbientC - Constants::DefaultWaterTempOffsetC, P.MinTempC, P.MaxTempC))
        : Constants::DefaultWetRoadTempC;
    const double RoadWetBlend = FMath::Clamp(WetCoolFactor, 0.0, 1.0);
    const double RoadC = RoadWetBlend > Constants::MinPositiveTol
        ? FMath::Lerp(DryRoadC, EffWaterTempC, RoadWetBlend)
        : DryRoadC;

    // Distribute contact-patch load & energy across [0]=Inner, [1]=Middle, [2]=Outer based on
    // inward camber, cornering roll, and inflation pressure deviation dp_i (Seam #3):
    //   - Positive inward camber loads Inner; positive LateralLoadShift loads Outer.
    //   - Overpressure (dp_i > 0) crowns the center (heats Mid); underpressure (dp_i < 0)
    //     collapses the center onto both shoulders (heats Inner & Outer).
    const double Bias = FMath::Clamp(
        P.CamberZoneShiftPerRad * InwardCamber - P.LateralLoadZoneShiftGain * LatShift,
        -Constants::MaxZoneHeatBias,
        Constants::MaxZoneHeatBias);
    const double Pi0 = FMath::Max(Constants::MinNominalPressureKPa,
        FiniteOr(P.NominalHotPressureKPa, Constants::Gt3NominalPressureKPa));
    const double LivePressureKPa = (FMath::IsFinite(State.PressureKPa) && State.PressureKPa > 0.0)
        ? State.PressureKPa
        : Pi0;
    const double PressureDpi = FMath::Clamp((LivePressureKPa - Pi0) / Pi0,
        -Constants::PressureCrownDeltaClamp, Constants::PressureCrownDeltaClamp);
    const double CrownShift = FMath::Clamp(
        FMath::Max(0.0, FiniteOr(P.PressureCrownShiftGain, Constants::PressureCrownShiftGain)) * PressureDpi,
        -Constants::MaxPressureCrownShift, Constants::MaxPressureCrownShift);
    const double RawShare[3] = {
        FMath::Clamp((1.0 / 3.0) + Bias - 0.5 * CrownShift, Constants::MinZoneHeatShare, Constants::MaxZoneHeatShare),
        FMath::Clamp((1.0 / 3.0) + CrownShift, Constants::MinZoneHeatShare, Constants::MaxZoneHeatShare),
        FMath::Clamp((1.0 / 3.0) - Bias - 0.5 * CrownShift, Constants::MinZoneHeatShare, Constants::MaxZoneHeatShare)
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

    const double CFlash = FMath::Max(Constants::MinFlashHeatCapacityJPerK, P.FlashHeatCapacityJPerK);
    const double CTread = FMath::Max(Constants::MinTreadHeatCapacityJPerK, P.ZoneTreadHeatCapacityJPerK);
    const double CCarcass = FMath::Max(Constants::MinCarcassHeatCapacityJPerK, P.CarcassHeatCapacityJPerK);
    const double CGasRim = FMath::Max(Constants::MinGasRimHeatCapacityJPerK, P.GasRimHeatCapacityJPerK);
    // Physics 1.3 Pillar 2A: Tread-thinning bulk heat capacitance per zone (70%..100% of CTread, unconditionally stable at 960 Hz).
    const double CTreadZone[3] = {
        FMath::Max(Constants::MinTreadHeatCapacityJPerK, CTread * State.ZoneHeatCapacityScale(0, P)),
        FMath::Max(Constants::MinTreadHeatCapacityJPerK, CTread * State.ZoneHeatCapacityScale(1, P)),
        FMath::Max(Constants::MinTreadHeatCapacityJPerK, CTread * State.ZoneHeatCapacityScale(2, P))
    };

    const double KCoolZone = FMath::Max(0.0, P.CoolBaseZoneWPerK + P.CoolSpeedZoneWPerKPerMps * SpeedMps);
    const double KRoadZone = FMath::Max(0.0, P.RoadConductionZoneWPerK);
    const double KWetZone = (WetCoolFactor > Constants::MinPositiveTol)
        ? (WetCoolFactor * FMath::Max(0.0, P.WetEvapCoolBaseZoneWPerK + P.WetEvapCoolSpeedZoneWPerKPerMps * SpeedMps))
        : 0.0;
    const double KCoolCarcass = FMath::Max(0.0, P.CarcassCoolBaseWPerK + P.CarcassCoolSpeedWPerKPerMps * SpeedMps);
    const double KCoolRim = FMath::Max(0.0, P.RimCoolBaseWPerK + P.RimCoolSpeedWPerKPerMps * SpeedMps);
    const double RollingTreadFrac = FMath::Max(0.0, P.RollingHysteresisTreadFraction);
    const double RollingCarcFrac = FMath::Max(0.0, P.RollingHysteresisCarcassFraction);

    // Substep <= ThermalMaxSubstepS (0.02 s) for unconditional stability of the fast flash layer.
    const int32 SubSteps = FMath::Clamp(FMath::CeilToInt32(Dt / Constants::ThermalMaxSubstepS), 1, Constants::MaxThermalSubsteps);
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
                State.TreadC[Z] + H * (FlashToTreadW + QRollTreadW + LateralFlowW - ToCarcassW) / CTreadZone[Z],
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

    // Physics 1.3 Pillar 2A: 3-zone asymmetric tread wear (Inner/Mid/Outer) & irreversible thermal blistering.
    const double StepEnergyMJ = (PowerW * Dt) / Constants::JoulesPerMegajoule;
    if (StepEnergyMJ > 0.0)
    {
        const double BaseZoneRate = FMath::Max(0.0, FiniteOr(P.ZoneWearRatePerMJ, 0.0));
        if (BaseZoneRate > 0.0)
        {
            for (int32 Z = 0; Z < 3; ++Z)
            {
                const double OhMult = EvaluateOverheatWearMultiplier(State.TreadC[Z], P);
                const double ZoneDensityScale = 3.0 * ZoneShare[Z];
                const double PrevWear = FMath::Clamp(FiniteOr(State.ZoneWear[Z], 0.0), 0.0, 1.0);
                State.ZoneWear[Z] = FMath::Clamp(PrevWear + StepEnergyMJ * BaseZoneRate * OhMult * ZoneDensityScale, 0.0, 1.0);
            }
        }
        const double WeightedBulkC = State.WeightedTreadC();
        const double BlisterRate = FMath::Max(0.0, FiniteOr(P.BlisterRatePerMJ, 0.0));
        if (BlisterRate > 0.0 && PowerW > P.BlisterMinSlipPowerW && WeightedBulkC > P.BlisterOnsetTempC)
        {
            const double BlisterSpanC = FMath::Max(1.0, P.BlisterFullTempC - P.BlisterOnsetTempC);
            const double TempSeverity = FMath::Clamp((WeightedBulkC - P.BlisterOnsetTempC) / BlisterSpanC, 0.0, 1.0);
            const double PrevBlister = FMath::Clamp(FiniteOr(State.Blister, 0.0), 0.0, 1.0);
            State.Blister = FMath::Clamp(PrevBlister + StepEnergyMJ * BlisterRate * TempSeverity, 0.0, 1.0);
        }
    }

    // Ideal-gas hot tire pressure driven by cavity gas + rim temperature (65%) and carcass (35%),
    // normalized against fixed garage ColdFillRefTempC (25 C) so live ambient air temp affects
    // convective cooling without spuriously altering fixed moles of fill gas nR/V.
    const double CavityTempC = Constants::CavityGasRimWeight * State.GasRimC
        + (1.0 - Constants::CavityGasRimWeight) * State.CarcassC;
    const double FillRefTempC = FMath::Clamp(
        FiniteOr(P.ColdFillRefTempC, Constants::ColdFillRefTempC), P.MinTempC, P.MaxTempC);
    State.PressureKPa = P.ColdPressureKPa * (CavityTempC + Constants::KelvinOffsetC)
        / FMath::Max(1.0, FillRefTempC + Constants::KelvinOffsetC);
    State.EffectiveGripScale = EvaluateThermal3ZoneGripScale(State, P);
}
} // namespace TourTireMF62
