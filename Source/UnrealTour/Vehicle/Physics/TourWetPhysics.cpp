#include "TourWetPhysics.h"
#include <cmath>

namespace TourWetPhysics
{
namespace
{
    FORCEINLINE double SmoothStep01(double Edge0, double Edge1, double X)
    {
        if (!FMath::IsFinite(X)) return 0.0;
        if (Edge1 <= Edge0) return (X >= Edge1) ? 1.0 : 0.0;
        const double T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
        return T * T * (3.0 - 2.0 * T);
    }
}

double ComputeCriticalHydroplaneSpeedMps(
    double PressureKPa,
    double LoadN,
    double NominalLoadN,
    double VoidFraction,
    double TreadDepthMm)
{
    const double SafeP = (FMath::IsFinite(PressureKPa) && PressureKPa > Constants::MinPressureKPa)
        ? PressureKPa
        : Constants::MinPressureKPa;

    double LoadRatio = 1.0;
    if (FMath::IsFinite(LoadN) && FMath::IsFinite(NominalLoadN) && NominalLoadN > 1.0)
    {
        LoadRatio = FMath::Clamp(LoadN / NominalLoadN, Constants::LoadRatioMin, Constants::LoadRatioMax);
    }
    const double LoadFactor = std::pow(LoadRatio, Constants::LoadExponent);

    const double SafeVoid  = FMath::IsFinite(VoidFraction) ? FMath::Clamp(VoidFraction, 0.0, 1.0) : 0.0;
    const double SafeDepth = FMath::IsFinite(TreadDepthMm) ? FMath::Max(0.0, TreadDepthMm) : 0.0;
    const double TreadFactor = 1.0 + Constants::TreadSpeedCoeffPerMm * SafeVoid * SafeDepth;

    return Constants::NasaBaseSpeedCoeff * FMath::Sqrt(SafeP) * LoadFactor * TreadFactor;
}

FHydroplaningResult EvaluateHydroplaning(
    double SpeedMps,
    double WaterDepthMm,
    double PressureKPa,
    double LoadN,
    double NominalLoadN,
    double VoidFraction,
    double TreadDepthMm,
    double DrainThresholdMm)
{
    FHydroplaningResult Out;
    Out.CriticalSpeedMps = ComputeCriticalHydroplaneSpeedMps(
        PressureKPa, LoadN, NominalLoadN, VoidFraction, TreadDepthMm);

    if (!FMath::IsFinite(SpeedMps) || !FMath::IsFinite(WaterDepthMm) || WaterDepthMm <= 0.0)
    {
        return Out;
    }

    const double SafeDrain = FMath::IsFinite(DrainThresholdMm) ? FMath::Max(0.0, DrainThresholdMm) : 0.0;
    Out.ExcessWaterMm = FMath::Max(0.0, WaterDepthMm - SafeDrain);
    if (Out.ExcessWaterMm <= 0.0)
    {
        return Out;
    }

    Out.DepthGate = SmoothStep01(0.0, Constants::FullHydroplaneExcessDepthMm, Out.ExcessWaterMm);
    const double AbsSpeed = FMath::Abs(SpeedMps);
    Out.SpeedGate = SmoothStep01(
        Constants::SpeedOnsetRatio * Out.CriticalSpeedMps,
        Constants::SpeedFullRatio * Out.CriticalSpeedMps,
        AbsSpeed);

    Out.HydroplaneFactor = FMath::Clamp(Out.DepthGate * Out.SpeedGate, 0.0, 1.0);
    Out.GripScale        = 1.0 - Constants::MaxHydroplaneGripLoss * Out.HydroplaneFactor;
    Out.AlignTrailScale  = 1.0 - Constants::MaxHydroplaneTrailLoss * Out.HydroplaneFactor;
    return Out;
}

double ComputeHydroplaneGripScale(
    double SpeedMps,
    double WaterDepthMm,
    double PressureKPa,
    double LoadN,
    double NominalLoadN,
    double VoidFraction,
    double TreadDepthMm,
    double DrainThresholdMm)
{
    return EvaluateHydroplaning(
        SpeedMps, WaterDepthMm, PressureKPa, LoadN, NominalLoadN,
        VoidFraction, TreadDepthMm, DrainThresholdMm).GripScale;
}

double EvaluateWaterDragN(
    double SpeedMps,
    double WaterDepthMm,
    double TireWidthM)
{
    if (!FMath::IsFinite(SpeedMps) || !FMath::IsFinite(WaterDepthMm) || !FMath::IsFinite(TireWidthM))
    {
        return 0.0;
    }
    const double AbsV = FMath::Abs(SpeedMps);
    if (AbsV <= 0.0 || WaterDepthMm <= 0.0 || TireWidthM <= 0.0)
    {
        return 0.0;
    }

    const double DepthM = WaterDepthMm * 1.e-3;
    const double SmoothGate = std::tanh(AbsV / Constants::SplashDragVelSmoothMps);
    return 0.5 * Constants::WaterDensityKgPerM3 * Constants::SplashDragCoeff
         * TireWidthM * DepthM * (AbsV * AbsV) * SmoothGate;
}

double RubberLineWetFactor(
    double RubberDensity,
    double WaterDepthMm)
{
    if (!FMath::IsFinite(RubberDensity) || RubberDensity <= 0.0)
    {
        return 1.0;
    }
    const double R = FMath::Clamp(RubberDensity, 0.0, 1.0);
    const double SafeDepth = (FMath::IsFinite(WaterDepthMm) && WaterDepthMm > 0.0) ? WaterDepthMm : 0.0;
    const double WetBlend = SmoothStep01(0.0, Constants::RubberInversionFullDepthMm, SafeDepth);
    const double Delta = FMath::Lerp(Constants::RubberDryBonusMax, -Constants::RubberWetPenaltyMax, WetBlend);
    return 1.0 + R * Delta;
}

double EvaluateWetCoolingFactor(double WaterDepthMm)
{
    if (!FMath::IsFinite(WaterDepthMm) || WaterDepthMm <= 0.0)
    {
        return 0.0;
    }
    const double FilmSat = WaterDepthMm / (WaterDepthMm + Constants::WetCoolHalfSatDepthMm);
    const double SplashBonus = Constants::WetCoolSplashBonusWeight
        * FMath::Clamp((WaterDepthMm - Constants::WetCoolSplashStartMm) / Constants::WetCoolSplashSpanMm, 0.0, 1.0);
    return FilmSat + SplashBonus;
}

FTireWetDrainSpec ResolveWornDrainSpec(
    const FTireWetDrainSpec& Base,
    double Wear01)
{
    // Slick tires (0 mm grooves) and unworn tires return Base verbatim (0 ULP).
    if (!FMath::IsFinite(Base.TreadDepthMm) || Base.TreadDepthMm <= 0.0)
    {
        return Base;
    }
    if (!FMath::IsFinite(Wear01) || Wear01 <= 0.0)
    {
        return Base;
    }
    const double W = FMath::Clamp(Wear01, 0.0, 1.0);
    const double Remain = 1.0 - W;
    const double FloorDepthMm = FMath::Min(Base.TreadDepthMm, Constants::WornTreadDepthFloorMm);
    const double SafeBaseDrainMm = FMath::IsFinite(Base.DrainThresholdMm) ? FMath::Max(0.0, Base.DrainThresholdMm) : 0.0;
    const double FloorDrainMm = FMath::Min(SafeBaseDrainMm, Constants::WornDrainThresholdFloorMm);

    FTireWetDrainSpec Out = Base;
    Out.TreadDepthMm = FloorDepthMm + (Base.TreadDepthMm - FloorDepthMm) * Remain;
    Out.DrainThresholdMm = FloorDrainMm + (SafeBaseDrainMm - FloorDrainMm) * Remain;
    return Out;
}

double EvaluateWornWetCoolingScale(
    const FTireWetDrainSpec& Base,
    double Wear01)
{
    if (!FMath::IsFinite(Base.TreadDepthMm) || Base.TreadDepthMm <= 0.0)
    {
        return 1.0;
    }
    if (!FMath::IsFinite(Wear01) || Wear01 <= 0.0)
    {
        return 1.0;
    }
    const double W = FMath::Clamp(Wear01, 0.0, 1.0);
    return 1.0 - Constants::WornWetCoolingLossMax * W;
}
}
