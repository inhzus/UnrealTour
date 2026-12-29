#include "TourBrakeHardware.h"

namespace TourBrakeHardware
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

inline double Clamp(double V, double Lo, double Hi)
{
    return FMath::Clamp(FiniteOr(V, Lo), Lo, Hi);
}

double Smooth01(double T)
{
    const double C = FMath::Clamp(T, 0.0, 1.0);
    return C * C * (Constants::SmoothStepLinearCoeff - Constants::SmoothStepCubicCoeff * C);
}

// Compile-time POD table of rotor material thermal fade curves (indexed by EDiscMaterial).
struct FDiscFadeCurveRow
{
    double StartC;    // C, surface temperature where rotor thermal fade begins [Real/Estimated]
    double EndC;      // C, surface temperature where rotor reaches minimum friction factor [Real/Estimated]
    double MinFactor; // dimensionless, friction scale floor at >= EndC [Estimated]
};

inline constexpr FDiscFadeCurveRow DiscFadeTable[3] = {
    { 660.0,  880.0, 0.48 }, // [0] EDiscMaterial::CastIron: grey cast iron glazing fade [Real/Estimated]
    { 800.0,  980.0, 0.60 }, // [1] EDiscMaterial::CarbonCeramic: SiC matrix fade envelope [Real/Estimated]
    { 900.0, 1100.0, 0.62 }, // [2] EDiscMaterial::CarbonCarbon: endurance carbon-carbon fade envelope [Real/Estimated]
};

// Compile-time POD hardware package preset descriptor (zero runtime allocations, 0-ULP bit-exact).
struct FPackagePresetRow
{
    EDiscMaterial DiscMaterial;
    double FrontOuterRadiusM;
    double FrontInnerRadiusM;
    double FrontThicknessM;
    double DiscDensityKgM3;
    double DiscSpecificHeatJPerKgK;
    double DiscEmissivity;
    double DiscVentilationFactor;
    double FrontRadiatingAreaM2;
    EPadCompound PadCompound;
    double FrontPadMuOptimal;
    double PadOptimalLowC;
    double PadOptimalHighC;
    double PadFadeStartC;
    double PadFadeEndC;
    double PadMinFade;
    double PadColdFraction;
    double FrontPadMassKg;
    double PadSpecificHeatJPerKgK;
    int32 FrontPistons;
    double FrontPistonDiameterM;
    double FrontPadMeanRadiusM;
    double CaliperClampEfficiency;
    double FrontDuctEfficiency;

    double RearOuterRadiusM;
    double RearInnerRadiusM;
    double RearThicknessM;
    double RearRadiatingAreaM2;
    double RearPadMuOptimal;
    double RearPadMassKg;
    int32 RearPistons;
    double RearPistonDiameterM;
    double RearPadMeanRadiusM;
    double RearDuctEfficiency;

    double MasterMaxLinePressureBar;
    double MasterRearLinePressureFactor;
    double MasterFrontShare;
    double MasterEbdMinShare;
    double MasterEbdMaxShare;
    double MasterPedalDeadTravel;
    double MasterPedalExponent;
    double MasterAttackTauS;
    double MasterReleaseTauS;
    bool bMasterBrakeByWire;

    double FluidDryBoilC;
    double FluidWetBoilC;
    double FluidBoilOnsetC;
    double FluidMinPressureScale;
    double FluidMassKg;

    double HandbrakeTorqueNm;
    double MaxEscDeltaNm;
    double FrontAirflowFactor;
    double RearAirflowFactor;
};

// Indexed presets: [0] CompatLegacy, [1] RoadCarbonCeramic (SU7 Ultra), [2] GT3RaceSprint.
inline constexpr FPackagePresetRow PackagePresets[3] = {
    // [0] CompatLegacy: legacy 380/360 mm cast-iron production caps (~4.5 / 2.5 kN*m per wheel) [Real/Estimated]
    {
        EDiscMaterial::CastIron, 0.190, 0.085, 0.032, 7200.0, 480.0, 0.80, 0.72, 0.30,
        EPadCompound::Street, 0.58, 80.0, 380.0, 420.0, 600.0, Constants::DefaultPadMinFade, 0.90,
        Constants::DefaultPadMassKg, Constants::DefaultPadSpecificHeatJPerKgK,
        6, 0.019, 0.1425, 0.97, 1.0,
        0.180, 0.080, 0.032, 0.30, 0.58, Constants::DefaultPadMassKg, 4, 0.019, 0.135, 1.0,
        150.0, 0.86, Constants::RoadDefaultFrontShare, Constants::DefaultEbdMinShare, Constants::DefaultEbdMaxShare,
        0.03, Constants::DefaultPedalExponent, Constants::DefaultAttackTauS, Constants::DefaultReleaseTauS, true,
        230.0, 155.0, 150.0, 0.30, Constants::DefaultFluidMassKg,
        0.0, 0.0, 0.9, 0.75
    },
    // [1] RoadCarbonCeramic: SU7 Ultra road CCB 404/390 mm discs, street-track pads [Real/Estimated]
    {
        EDiscMaterial::CarbonCeramic, 0.202, 0.090, 0.034, 2300.0, 1300.0, 0.86, 0.95, 0.40,
        EPadCompound::Street, 0.58, 80.0, 420.0, 460.0, 640.0, Constants::DefaultPadMinFade, 0.88,
        Constants::DefaultPadMassKg, Constants::DefaultPadSpecificHeatJPerKgK,
        6, 0.019, 0.1515, 0.97, 1.0,
        0.195, 0.085, 0.032, 0.40, 0.58, Constants::DefaultPadMassKg, 4, 0.019, 0.14625, 1.0,
        155.0, 0.865, Constants::RoadDefaultFrontShare, Constants::DefaultEbdMinShare, Constants::DefaultEbdMaxShare,
        0.04, Constants::DefaultPedalExponent, Constants::DefaultAttackTauS, Constants::DefaultReleaseTauS, true,
        230.0, 155.0, 150.0, 0.28, Constants::DefaultFluidMassKg,
        5000.0, 2000.0, 0.95, 0.8
    },
    // [2] GT3RaceSprint: 410/390 mm high-capacity sprint CCB baseline (~7.4 / 3.7 kN*m per wheel) [Real/Estimated]
    {
        EDiscMaterial::CarbonCeramic, 0.205, 0.085, 0.044, 2300.0, 1400.0, 0.90, 1.0, 0.52,
        EPadCompound::Race, 0.60, 55.0, 520.0, 560.0, 780.0, 0.45, 0.99,
        0.78, 1450.0,
        6, 0.024, 0.15375, 0.97, 1.15,
        0.195, 0.080, 0.040, 0.46, 0.58, 0.64, 4, 0.024, 0.14625, 0.90,
        150.0, 0.82, Constants::DefaultFrontShare, Constants::DefaultEbdMinShare, Constants::DefaultEbdMaxShare,
        0.035, 0.94, 0.020, 0.030, true,
        340.0, 290.0, 290.0, 0.22, 0.60,
        4200.0, 2500.0, 1.10, 0.90
    },
};

FPackageSpec BuildPackageFromPreset(const FPackagePresetRow& Row)
{
    FPackageSpec P;
    P.Front.Disc.Material = Row.DiscMaterial;
    P.Front.Disc.OuterRadiusM = Row.FrontOuterRadiusM;
    P.Front.Disc.InnerRadiusM = Row.FrontInnerRadiusM;
    P.Front.Disc.ThicknessM = Row.FrontThicknessM;
    P.Front.Disc.DensityKgM3 = Row.DiscDensityKgM3;
    P.Front.Disc.SpecificHeatJPerKgK = Row.DiscSpecificHeatJPerKgK;
    P.Front.Disc.Emissivity = Row.DiscEmissivity;
    P.Front.Disc.VentilationFactor = Row.DiscVentilationFactor;
    P.Front.Disc.RadiatingAreaM2 = Row.FrontRadiatingAreaM2;

    P.Front.Pad.Compound = Row.PadCompound;
    P.Front.Pad.MuOptimal = Row.FrontPadMuOptimal;
    P.Front.Pad.OptimalLowC = Row.PadOptimalLowC;
    P.Front.Pad.OptimalHighC = Row.PadOptimalHighC;
    P.Front.Pad.FadeStartC = Row.PadFadeStartC;
    P.Front.Pad.FadeEndC = Row.PadFadeEndC;
    P.Front.Pad.MinFade = Row.PadMinFade;
    P.Front.Pad.ColdFraction = Row.PadColdFraction;
    P.Front.Pad.PadMassKg = Row.FrontPadMassKg;
    P.Front.Pad.PadSpecificHeatJPerKgK = Row.PadSpecificHeatJPerKgK;

    P.Front.Caliper.Pistons = Row.FrontPistons;
    P.Front.Caliper.PistonDiameterM = Row.FrontPistonDiameterM;
    P.Front.Caliper.PadMeanRadiusM = Row.FrontPadMeanRadiusM;
    P.Front.Caliper.ClampEfficiency = Row.CaliperClampEfficiency;
    P.Front.DuctEfficiency = Row.FrontDuctEfficiency;

    P.Rear = P.Front;
    P.Rear.Disc.OuterRadiusM = Row.RearOuterRadiusM;
    P.Rear.Disc.InnerRadiusM = Row.RearInnerRadiusM;
    P.Rear.Disc.ThicknessM = Row.RearThicknessM;
    P.Rear.Disc.RadiatingAreaM2 = Row.RearRadiatingAreaM2;
    P.Rear.Pad.MuOptimal = Row.RearPadMuOptimal;
    P.Rear.Pad.PadMassKg = Row.RearPadMassKg;
    P.Rear.Caliper.Pistons = Row.RearPistons;
    P.Rear.Caliper.PistonDiameterM = Row.RearPistonDiameterM;
    P.Rear.Caliper.PadMeanRadiusM = Row.RearPadMeanRadiusM;
    P.Rear.DuctEfficiency = Row.RearDuctEfficiency;

    P.Master.MaxLinePressureBar = Row.MasterMaxLinePressureBar;
    P.Master.RearLinePressureFactor = Row.MasterRearLinePressureFactor;
    P.Master.FrontShare = Row.MasterFrontShare;
    P.Master.EbdMinShare = Row.MasterEbdMinShare;
    P.Master.EbdMaxShare = Row.MasterEbdMaxShare;
    P.Master.PedalDeadTravel = Row.MasterPedalDeadTravel;
    P.Master.PedalExponent = Row.MasterPedalExponent;
    P.Master.AttackTauS = Row.MasterAttackTauS;
    P.Master.ReleaseTauS = Row.MasterReleaseTauS;
    P.Master.bBrakeByWire = Row.bMasterBrakeByWire;
    P.Master.bMechanicalBalanceBar = false;

    P.Fluid.DryBoilC = Row.FluidDryBoilC;
    P.Fluid.WetBoilC = Row.FluidWetBoilC;
    P.Fluid.BoilOnsetC = Row.FluidBoilOnsetC;
    P.Fluid.MinPressureScale = Row.FluidMinPressureScale;
    P.Fluid.FluidMassKg = Row.FluidMassKg;

    P.HandbrakeTorqueNm = Row.HandbrakeTorqueNm;
    P.MaxEscDeltaNm = Row.MaxEscDeltaNm;
    P.FrontAirflowFactor = Row.FrontAirflowFactor;
    P.RearAirflowFactor = Row.RearAirflowFactor;
    return P;
}

// FIA GT3 mechanical dual-master-cylinder balance bar pressure ratio P_R / P_F:
//   P_R / P_F = Clamp((k_F / k_R) * ((1 - s_F) / s_F), BalanceBarMinPressureRatio, BalanceBarMaxPressureRatio)
// where k_F, k_R are front/rear torque-per-bar gains at optimal warm pad friction.
double BalanceBarRearPressureRatio(const FPackageSpec& Package, double TargetFrontShare)
{
    const double Share = FMath::Clamp(
        FiniteOr(TargetFrontShare, Package.Master.FrontShare),
        Package.Master.EbdMinShare, Package.Master.EbdMaxShare);
    const double FrontTorquePerBar = TorqueNm(
        ClampForceN(1.0, Package.Front.Caliper),
        FMath::Max(Constants::MinPadMu, Package.Front.Pad.MuOptimal),
        Package.Front.Caliper);
    const double RearTorquePerBar = TorqueNm(
        ClampForceN(1.0, Package.Rear.Caliper),
        FMath::Max(Constants::MinPadMu, Package.Rear.Pad.MuOptimal),
        Package.Rear.Caliper);
    const double TargetRearRatio = (1.0 - Share) / FMath::Max(Constants::MinShareDenom, Share);
    return FMath::Clamp(
        (FrontTorquePerBar / FMath::Max(Constants::MinTorquePerBarNm, RearTorquePerBar)) * TargetRearRatio,
        Constants::BalanceBarMinPressureRatio,
        Constants::BalanceBarMaxPressureRatio);
}
}

// --- Disc geometry ----------------------------------------------------------
double FDiscSpec::FrictionRadiusM() const
{
    const double Outer = FMath::Max(FiniteOr(OuterRadiusM, Constants::FallbackDiscOuterRadiusM), Constants::MinDiscOuterRadiusM);
    // Effective radius of an annular pad: weighted toward the outer half.
    return FMath::Clamp(Constants::FrictionRadiusOuterScale * Outer, Constants::MinDiscOuterRadiusM, Constants::MaxFrictionRadiusM);
}

double FDiscSpec::SweptVolumeM3() const
{
    const double Outer = FMath::Max(FiniteOr(OuterRadiusM, Constants::FallbackDiscOuterRadiusM), Constants::MinDiscOuterRadiusM);
    const double Inner = FMath::Clamp(FiniteOr(InnerRadiusM, Outer * Constants::FallbackDiscInnerRatio), 0.0, Outer * Constants::MaxDiscInnerRatio);
    const double Thickness = FMath::Max(FiniteOr(ThicknessM, Constants::FallbackDiscThicknessM), Constants::MinDiscThicknessM);
    const double Vent = FMath::Clamp(FiniteOr(VentilationFactor, 1.0), Constants::MinVentilationFactor, Constants::MaxVentilationFactor);
    return UE_DOUBLE_PI * (Outer * Outer - Inner * Inner) * Thickness * Vent;
}

double FDiscSpec::MassKg() const
{
    return FMath::Max(Constants::MinDiscMassKg,
        SweptVolumeM3() * FMath::Max(Constants::MinDiscDensityKgM3, FiniteOr(DensityKgM3, Constants::DefaultDiscDensityKgM3)));
}

double FDiscSpec::HeatCapacityJPerK() const
{
    return FMath::Max(Constants::MinDiscHeatCapacityJPerK,
        MassKg() * FMath::Max(Constants::MinDiscSpecificHeatJPerKgK, FiniteOr(SpecificHeatJPerKgK, Constants::FallbackDiscSpecificHeatJPerKgK)));
}

double FDiscSpec::FaceAreaM2() const
{
    const double Outer = FMath::Max(FiniteOr(OuterRadiusM, Constants::FallbackDiscOuterRadiusM), Constants::MinDiscOuterRadiusM);
    const double Inner = FMath::Clamp(FiniteOr(InnerRadiusM, Outer * Constants::FallbackDiscInnerRatio), 0.0, Outer * Constants::MaxDiscInnerRatio);
    return FMath::Max(Constants::MinDiscFaceAreaM2, UE_DOUBLE_PI * (Outer * Outer - Inner * Inner));
}

double FDiscSpec::RadiationAreaM2() const
{
    const double A = FiniteOr(RadiatingAreaM2, 0.0);
    return FMath::Clamp(A > 0.0 ? A : Constants::DefaultRadiationAreaScale * FaceAreaM2(),
        Constants::MinRadiationAreaM2, Constants::MaxRadiationAreaM2);
}

double FPadSpec::PadHeatCapacityJPerK() const
{
    return FMath::Max(Constants::MinPadHeatCapacityJPerK,
        FMath::Max(0.0, FiniteOr(PadMassKg, Constants::FallbackPadMassKg)) *
        FMath::Max(Constants::MinPadSpecificHeatJPerKgK, FiniteOr(PadSpecificHeatJPerKgK, Constants::FallbackPadSpecificHeatJPerKgK)));
}

double FPadSpec::MuScaleAtTemp(double TempC) const
{
    if (!FMath::IsFinite(TempC)) return 1.0;
    const double T = TempC;
    const double Low = FMath::Max(Constants::PadColdRefTempC, FiniteOr(OptimalLowC, Constants::DefaultPadOptimalLowC));
    const double High = FMath::Max(Low, FiniteOr(OptimalHighC, Constants::DefaultPadOptimalHighC));
    const double FadeStart = FMath::Max(High, FiniteOr(FadeStartC, Constants::FallbackPadFadeStartC));
    const double FadeEnd = FMath::Max(FadeStart + Constants::MinPadFadeSpanC, FiniteOr(FadeEndC, Constants::DefaultPadFadeEndC));
    const double Cold = FMath::Clamp(FiniteOr(ColdFraction, Constants::DefaultPadColdFraction), Constants::MinPadColdFraction, 1.0);
    if (T <= Constants::PadColdRefTempC) return Cold;
    if (T < Low)
    {
        const double X = (T - Constants::PadColdRefTempC) / (Low - Constants::PadColdRefTempC);
        return FMath::Clamp(FMath::Lerp(Cold, 1.0, Smooth01(X)), Constants::MinPadColdFraction, 1.0);
    }
    if (T <= FadeStart) return 1.0;
    const double FadeFloor = FiniteOr(MinFade, Constants::DefaultPadMinFade);
    if (T >= FadeEnd) return FMath::Clamp(FadeFloor, Constants::MinFadeFloor, 1.0);
    const double X = (T - FadeStart) / (FadeEnd - FadeStart);
    return FMath::Clamp(FMath::Lerp(1.0, FadeFloor, Smooth01(X)), Constants::MinFadeFloor, 1.0);
}

double FPadSpec::MuAtTemp(double TempC) const
{
    return FMath::Max(Constants::MinPadMu, FiniteOr(MuOptimal, Constants::FallbackPadMuOptimal) * MuScaleAtTemp(TempC));
}

double FCaliperSpec::PistonAreaM2() const
{
    const int32 Count = FMath::Clamp(FiniteOr(double(Pistons), Constants::FallbackPistonCount),
        Constants::MinPistonCount, Constants::MaxPistonCount);
    const double D = FMath::Clamp(FiniteOr(PistonDiameterM, Constants::FallbackPistonDiameterM),
        Constants::MinPistonDiameterM, Constants::MaxPistonDiameterM);
    return double(Count) * UE_DOUBLE_PI * Constants::CircleAreaQuarterFactor * D * D;
}

double FFluidSpec::HeatCapacityJPerK() const
{
    return FMath::Max(Constants::MinFluidHeatCapacityJPerK,
        FMath::Max(0.0, FiniteOr(FluidMassKg, Constants::FallbackFluidMassKg)) *
        FMath::Max(Constants::MinFluidSpecificHeatJPerKgK, FiniteOr(SpecificHeatJPerKgK, Constants::FallbackFluidSpecificHeatJPerKgK)));
}

// --- Thermal/material curves ------------------------------------------------
double DiscFadeFactor(double DiscSurfaceC, const FDiscSpec& Disc)
{
    if (!FMath::IsFinite(DiscSurfaceC)) return 1.0;
    const int32 MatIdx = static_cast<int32>(Disc.Material);
    const FDiscFadeCurveRow& Row = (MatIdx >= 0 && MatIdx < UE_ARRAY_COUNT(DiscFadeTable))
        ? DiscFadeTable[MatIdx]
        : DiscFadeTable[static_cast<int32>(EDiscMaterial::CarbonCeramic)];
    if (DiscSurfaceC <= Row.StartC) return 1.0;
    if (DiscSurfaceC >= Row.EndC) return Row.MinFactor;
    const double X = (DiscSurfaceC - Row.StartC) / (Row.EndC - Row.StartC);
    return FMath::Clamp(FMath::Lerp(1.0, Row.MinFactor, Smooth01(X)), Constants::MinFadeFloor, 1.0);
}

double PadMuScale(double PadTempC, const FPadSpec& Pad)
{
    return Pad.MuScaleAtTemp(PadTempC);
}

double FluidPressureScale(double FluidC, const FFluidSpec& Fluid)
{
    if (!FMath::IsFinite(FluidC)) return 1.0;
    const double Onset = FMath::Max(Constants::MinFluidBoilOnsetC, FiniteOr(Fluid.BoilOnsetC, Constants::DefaultFluidBoilOnsetC));
    const double Boil = FMath::Max(Onset + Constants::MinFluidBoilSpanC, FiniteOr(Fluid.DryBoilC, Constants::DefaultFluidDryBoilC));
    if (FluidC <= Onset) return 1.0;
    const double MinScale = FiniteOr(Fluid.MinPressureScale, Constants::DefaultFluidMinPressureScale);
    if (FluidC >= Boil) return FMath::Clamp(MinScale, Constants::MinFluidPressureScaleFloor, 1.0);
    const double X = (FluidC - Onset) / (Boil - Onset);
    return FMath::Clamp(FMath::Lerp(1.0, MinScale, Smooth01(X)), Constants::MinFluidPressureScaleFloor, 1.0);
}

double PedalPressureCurve(double Pedal, const FMasterCylinderSpec& Master)
{
    const double P = Clamp(Pedal, 0.0, 1.0);
    const double Dead = FMath::Clamp(FiniteOr(Master.PedalDeadTravel, Constants::DefaultPedalDeadTravel),
        0.0, Constants::MaxPedalDeadTravel);
    if (P <= Dead) return 0.0;
    const double X = (P - Dead) / FMath::Max(Constants::MinPedalActiveSpan, 1.0 - Dead);
    const double Exp = FMath::Clamp(FiniteOr(Master.PedalExponent, Constants::DefaultPedalExponent),
        Constants::MinPedalExponent, Constants::MaxPedalExponent);
    return FMath::Clamp(FMath::Pow(X, Exp), 0.0, 1.0);
}

double ClampForceN(double LinePressureBar, const FCaliperSpec& Caliper)
{
    const double Bar = FMath::Max(0.0, FiniteOr(LinePressureBar, 0.0));
    return Bar * Constants::BarToPascals * Caliper.PistonAreaM2() *
        FMath::Clamp(FiniteOr(Caliper.ClampEfficiency, Constants::DefaultClampEfficiency),
            Constants::MinClampEfficiency, Constants::MaxClampEfficiency);
}

double TorqueNm(double ClampForceNValue, double PadMu, const FCaliperSpec& Caliper)
{
    // Two friction faces (one each side of the disc).
    const double Radius = FMath::Clamp(FiniteOr(Caliper.PadMeanRadiusM, Constants::DefaultPadMeanRadiusM),
        Constants::MinPadMeanRadiusM, Constants::MaxPadMeanRadiusM);
    return Constants::DiscFrictionFaces * FMath::Max(0.0, FiniteOr(ClampForceNValue, 0.0)) *
        FMath::Max(0.0, FiniteOr(PadMu, 0.0)) * Radius /
        FMath::Max(Constants::MinBridgeStiffness, FiniteOr(Caliper.BridgeStiffness, Constants::DefaultBridgeStiffness));
}

// --- Packages ---------------------------------------------------------------
FPackageSpec FPackageSpec::CompatLegacy()      { return BuildPackageFromPreset(PackagePresets[0]); }
FPackageSpec FPackageSpec::RoadCarbonCeramic() { return BuildPackageFromPreset(PackagePresets[1]); }
FPackageSpec FPackageSpec::GT3RaceSprint()     { return BuildPackageFromPreset(PackagePresets[2]); }

// --- Hydraulics -------------------------------------------------------------
void LinePressuresBar(double Pedal, double FluidPressureFactor,
    const FMasterCylinderSpec& Master, double& OutFrontBar, double& OutRearBar)
{
    const double Curve = PedalPressureCurve(Pedal, Master);
    const double Fluid = FMath::Clamp(FiniteOr(FluidPressureFactor, 1.0), Constants::MinFluidPressureScaleFloor, 1.0);
    const double Line = FMath::Max(0.0, FiniteOr(Master.MaxLinePressureBar, Constants::DefaultMaxLinePressureBar)) * Curve * Fluid;
    OutFrontBar = Line;
    OutRearBar = Line * FMath::Clamp(FiniteOr(Master.RearLinePressureFactor, Constants::DefaultRearLinePressureFactor),
        Constants::MinRearLinePressureFactor, Constants::MaxRearLinePressureFactor);
}

double FullPedalTorqueNm(const FPackageSpec& Package, bool bFront)
{
    const FBrakeCornerSpec& Corner = bFront ? Package.Front : Package.Rear;
    double FrontBar = 0.0, RearBar = 0.0;
    LinePressuresBar(1.0, 1.0, Package.Master, FrontBar, RearBar);
    const double Bar = bFront ? FrontBar : RearBar;
    const double ClampVal = ClampForceN(Bar, Corner.Caliper);
    const double Mu = FMath::Max(Constants::MinPadMu, Corner.Pad.MuOptimal);
    return TorqueNm(ClampVal, Mu, Corner.Caliper);
}

double FrontTorqueShare(const FPackageSpec& Package)
{
    const double F = FullPedalTorqueNm(Package, true);
    const double R = FullPedalTorqueNm(Package, false);
    return (F + R) > Constants::MinTorqueSumDenomNm ? F / (F + R) : Constants::FallbackFrontTorqueShare;
}

double TotalFullPedalTorqueNm(const FPackageSpec& Package)
{
    return Constants::DiscFrictionFaces * (FullPedalTorqueNm(Package, true) + FullPedalTorqueNm(Package, false));
}

double TorqueToForceN(double TorqueNmValue, double WheelRadiusM)
{
    const double R = FMath::Clamp(FiniteOr(WheelRadiusM, Constants::DefaultWheelRadiusM),
        Constants::MinWheelRadiusM, Constants::MaxWheelRadiusM);
    return FMath::Max(0.0, FiniteOr(TorqueNmValue, 0.0)) / R;
}

double DuctAirflowFactor(double SpeedMps, double DuctOpening)
{
    const double V = FMath::Max(0.0, FiniteOr(SpeedMps, 0.0));
    const double Open = FMath::Clamp(FiniteOr(DuctOpening, 1.0), 0.0, 1.0);
    return FMath::Clamp(
        Constants::DuctBaseAirflow + Constants::DuctOpeningGain * Open +
        Constants::DuctSpeedGain * FMath::Sqrt(V / Constants::DuctRefSpeedMps) * Open,
        Constants::DuctMinAirflowFactor, Constants::DuctMaxAirflowFactor);
}

double StepDiscWetFilm(FDiscWetFilmState& State, EDiscMaterial Material,
    double WaterSprayFactor, double DiscSurfaceC, double LinePressureBar,
    double WheelSpeedMps, double Dt)
{
    const double Spray = Clamp(WaterSprayFactor, 0.0, 1.0);
    if (Spray <= WetFilmConstants::DryFastPathEps && State.FilmFraction <= WetFilmConstants::DryFastPathEps)
    {
        State.FilmFraction = 0.0;
        State.BiteScale = 1.0;
        return 1.0;
    }

    double MaxLoss = WetFilmConstants::CcbMaxBiteLoss;
    double WipeCoeff = WetFilmConstants::CcbWipeRatePerBarMps;
    switch (Material)
    {
    case EDiscMaterial::CastIron:
        MaxLoss = WetFilmConstants::CastIronMaxBiteLoss;
        WipeCoeff = WetFilmConstants::CastIronWipeRatePerBarMps;
        break;
    case EDiscMaterial::CarbonCarbon:
        MaxLoss = WetFilmConstants::CarbonCarbonMaxBiteLoss;
        WipeCoeff = WetFilmConstants::CarbonCarbonWipeRatePerBarMps;
        break;
    case EDiscMaterial::CarbonCeramic:
    default:
        break;
    }

    if (FMath::IsFinite(Dt) && Dt > 0.0)
    {
        const double TempC = FiniteOr(DiscSurfaceC, Constants::DefaultInitialTempC);
        const double Bar = FMath::Max(0.0, FiniteOr(LinePressureBar, 0.0));
        const double AbsV = FMath::Abs(FiniteOr(WheelSpeedMps, 0.0));
        const double SplashIn = (TempC < WetFilmConstants::SplashCutoffTempC)
            ? (WetFilmConstants::SplashBuildRatePerS * Spray)
            : 0.0;
        const double WipeOut = WipeCoeff * Bar * AbsV;
        const double BoilOut = WetFilmConstants::BoilRatePerSPerC
            * FMath::Max(0.0, TempC - WetFilmConstants::BoilOnsetTempC);
        const double TotalRate = SplashIn + WipeOut + BoilOut;
        double Theta = Clamp(State.FilmFraction, 0.0, 1.0);
        if (TotalRate > WetFilmConstants::DryFastPathEps)
        {
            const double Eq = SplashIn / TotalRate;
            Theta = Eq + (Theta - Eq) * FMath::Exp(-TotalRate * Dt);
        }
        State.FilmFraction = (Theta < WetFilmConstants::FilmSnapZeroEps && SplashIn <= 0.0)
            ? 0.0 : FMath::Clamp(Theta, 0.0, 1.0);
    }

    State.BiteScale = FMath::Clamp(1.0 - MaxLoss * State.FilmFraction, 1.0 - MaxLoss, 1.0);
    return State.BiteScale;
}

FCornerHydraulics EvaluateCorner(const FPackageSpec& Package, bool bFront, double Pedal,
    double EffectiveFrontShare, double FluidPressureFactor, const FThermalContext& Thermal)
{
    FCornerHydraulics Out;
    const FBrakeCornerSpec& Corner = bFront ? Package.Front : Package.Rear;
    const double P = Clamp(Pedal, 0.0, 1.0);
    Out.PedalEffective = P;
    Out.PistonAreaM2 = Corner.Caliper.PistonAreaM2();
    Out.FrictionRadiusM = FMath::Clamp(FiniteOr(Corner.Caliper.PadMeanRadiusM, Corner.Disc.FrictionRadiusM()),
        Constants::MinPadMeanRadiusM, Constants::MaxPadMeanRadiusM);

    double FrontBar = 0.0, RearBar = 0.0;
    const double FluidScale = FluidPressureScale(Thermal.FluidTempC, Package.Fluid);
    LinePressuresBar(P, FluidPressureFactor * FluidScale, Package.Master, FrontBar, RearBar);

    const double TargetShare = FMath::Clamp(
        EffectiveFrontShare > 0.0 ? EffectiveFrontShare : Package.Master.FrontShare,
        Package.Master.EbdMinShare, Package.Master.EbdMaxShare);
    if (!bFront)
    {
        if (Package.Master.bMechanicalBalanceBar)
        {
            // Physics 1.2 Pillar 1: Exact FIA GT3 mechanical dual-master-cylinder balance bar ratio
            // with physical bounds [0.40, 1.65] (eliminates legacy 0.82 * 1.50x clamping on 992/720S).
            RearBar = FrontBar * BalanceBarRearPressureRatio(Package, TargetShare);
        }
        else
        {
            // Legacy single-master proportioning + EBD rear trim (0-ULP bit-exact for SU7 EV / Road / Compat).
            const double BaseShare = FrontTorqueShare(Package);
            const double BaseRearRatio = (1.0 - BaseShare) / FMath::Max(Constants::MinShareDenom, BaseShare);
            const double TargetRearRatio = (1.0 - TargetShare) / FMath::Max(Constants::MinShareDenom, TargetShare);
            RearBar *= FMath::Clamp(TargetRearRatio / FMath::Max(Constants::MinShareDenom, BaseRearRatio),
                Constants::LegacyEbdMinRearScale, Constants::LegacyEbdMaxRearScale);
        }
    }
    const double Bar = FMath::Max(0.0, bFront ? FrontBar : RearBar);
    Out.LinePressureBar = Bar;
    Out.ClampForceN = ClampForceN(Bar, Corner.Caliper);

    Out.PadMu = Corner.Pad.MuAtTemp(Thermal.PadTempC);
    Out.PadMuScale = PadMuScale(Thermal.PadTempC, Corner.Pad);
    Out.DiscFadeScale = DiscFadeFactor(Thermal.DiscSurfaceC, Corner.Disc);
    Out.FluidPressureScale = FluidScale;
    Out.ThermalScale = FMath::Clamp(Out.PadMuScale * Out.DiscFadeScale * Out.FluidPressureScale,
        Constants::MinThermalScale, 1.0);
    Out.TorqueAtPressureNm = TorqueNm(Out.ClampForceN, Out.PadMu * Out.DiscFadeScale, Corner.Caliper);
    const double FullBar = bFront
        ? FMath::Max(0.0, Package.Master.MaxLinePressureBar)
        : (Package.Master.bMechanicalBalanceBar
            ? FMath::Max(0.0, Package.Master.MaxLinePressureBar * BalanceBarRearPressureRatio(Package, Package.Master.FrontShare))
            : FMath::Max(0.0, Package.Master.MaxLinePressureBar * Package.Master.RearLinePressureFactor));
    // Full-pedal torque uses the optimal (warm) pad so EBD/ABS have a stable reference.
    Out.MaxTorqueNm = TorqueNm(ClampForceN(FullBar, Corner.Caliper),
        Corner.Pad.MuOptimal * Out.DiscFadeScale, Corner.Caliper);
    return Out;
}

FCornerHydraulics EvaluateCorner(const FPackageSpec& Package, bool bFront, double Pedal,
    const FThermalContext& Thermal)
{
    return EvaluateCorner(Package, bFront, Pedal, Package.Master.FrontShare, 1.0, Thermal);
}
}
