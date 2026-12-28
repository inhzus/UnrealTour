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
    const double C = FMath::Clamp(T, 0., 1.);
    return C * C * (3. - 2. * C);
}
}

// --- Disc geometry ----------------------------------------------------------
double FDiscSpec::FrictionRadiusM() const
{
    const double Outer = FMath::Max(FiniteOr(OuterRadiusM, .15), .02);
    const double Inner = FMath::Clamp(FiniteOr(InnerRadiusM, Outer * .45), 0., Outer * .96);
    // Effective radius of an annular pad: weighted toward the outer half.
    return FMath::Clamp(.75 * Outer, .02, 2.);
}

double FDiscSpec::SweptVolumeM3() const
{
    const double Outer = FMath::Max(FiniteOr(OuterRadiusM, .15), .02);
    const double Inner = FMath::Clamp(FiniteOr(InnerRadiusM, Outer * .45), 0., Outer * .96);
    const double Thickness = FMath::Max(FiniteOr(ThicknessM, .03), .002);
    const double Vent = FMath::Clamp(FiniteOr(VentilationFactor, 1.), .3, 1.2);
    return UE_DOUBLE_PI * (Outer * Outer - Inner * Inner) * Thickness * Vent;
}

double FDiscSpec::MassKg() const
{
    return FMath::Max(.2, SweptVolumeM3() * FMath::Max(500., FiniteOr(DensityKgM3, 2300.)));
}

double FDiscSpec::HeatCapacityJPerK() const
{
    return FMath::Max(500., MassKg() * FMath::Max(200., FiniteOr(SpecificHeatJPerKgK, 800.)));
}

double FDiscSpec::FaceAreaM2() const
{
    const double Outer = FMath::Max(FiniteOr(OuterRadiusM, .15), .02);
    const double Inner = FMath::Clamp(FiniteOr(InnerRadiusM, Outer * .45), 0., Outer * .96);
    return FMath::Max(.005, UE_DOUBLE_PI * (Outer * Outer - Inner * Inner));
}

double FDiscSpec::RadiationAreaM2() const
{
    const double A = FiniteOr(RadiatingAreaM2, .0);
    return FMath::Clamp(A > 0. ? A : 2.2 * FaceAreaM2(), .01, 2.0);
}

double FPadSpec::PadHeatCapacityJPerK() const
{
    return FMath::Max(150., FMath::Max(0., FiniteOr(PadMassKg, .5)) *
        FMath::Max(300., FiniteOr(PadSpecificHeatJPerKgK, 900.)));
}

double FPadSpec::MuScaleAtTemp(double TempC) const
{
    if (!FMath::IsFinite(TempC)) return 1.;
    const double T = TempC;
    const double Low = FMath::Max(20., FiniteOr(OptimalLowC, 150.));
    const double High = FMath::Max(Low, FiniteOr(OptimalHighC, 450.));
    const double FadeStart = FMath::Max(High, FiniteOr(FadeStartC, 500.));
    const double FadeEnd = FMath::Max(FadeStart + 1., FiniteOr(FadeEndC, 630.));
    const double Cold = FMath::Clamp(FiniteOr(ColdFraction, .86), .2, 1.);
    if (T <= 20.) return Cold;
    if (T < Low)
    {
        const double X = (T - 20.) / (Low - 20.);
        return FMath::Clamp(FMath::Lerp(Cold, 1., Smooth01(X)), .2, 1.);
    }
    if (T <= FadeStart) return 1.;
    if (T >= FadeEnd) return FMath::Clamp(FiniteOr(MinFade, .36), .05, 1.);
    const double X = (T - FadeStart) / (FadeEnd - FadeStart);
    return FMath::Clamp(FMath::Lerp(1., FiniteOr(MinFade, .36), Smooth01(X)), .05, 1.);
}

double FPadSpec::MuAtTemp(double TempC) const
{
    return FMath::Max(.02, FiniteOr(MuOptimal, .55) * MuScaleAtTemp(TempC));
}

double FCaliperSpec::PistonAreaM2() const
{
    const int32 Count = FMath::Clamp(FiniteOr(double(Pistons), 4.), 1., 16.);
    const double D = FMath::Clamp(FiniteOr(PistonDiameterM, .025), .005, .08);
    return double(Count) * UE_DOUBLE_PI * .25 * D * D;
}

double FFluidSpec::HeatCapacityJPerK() const
{
    return FMath::Max(100., FMath::Max(0., FiniteOr(FluidMassKg, .4)) *
        FMath::Max(500., FiniteOr(SpecificHeatJPerKgK, 1800.)));
}

// --- Thermal/material curves ------------------------------------------------
double DiscFadeFactor(double DiscSurfaceC, const FDiscSpec& Disc)
{
    if (!FMath::IsFinite(DiscSurfaceC)) return 1.;
    double Start = 800., End = 980., MinFactor = .60;
    switch (Disc.Material)
    {
    case EDiscMaterial::CastIron: Start = 660.; End = 880.; MinFactor = .48; break;
    case EDiscMaterial::CarbonCarbon: Start = 900.; End = 1100.; MinFactor = .62; break;
    default: break;
    }
    if (DiscSurfaceC <= Start) return 1.;
    if (DiscSurfaceC >= End) return MinFactor;
    const double X = (DiscSurfaceC - Start) / (End - Start);
    return FMath::Clamp(FMath::Lerp(1., MinFactor, Smooth01(X)), .05, 1.);
}

double PadMuScale(double PadTempC, const FPadSpec& Pad)
{
    return Pad.MuScaleAtTemp(PadTempC);
}

double FluidPressureScale(double FluidC, const FFluidSpec& Fluid)
{
    if (!FMath::IsFinite(FluidC)) return 1.;
    const double Onset = FMath::Max(60., FiniteOr(Fluid.BoilOnsetC, 245.));
    const double Boil = FMath::Max(Onset + 5., FiniteOr(Fluid.DryBoilC, 320.));
    if (FluidC <= Onset) return 1.;
    if (FluidC >= Boil) return FMath::Clamp(FiniteOr(Fluid.MinPressureScale, .18), .02, 1.);
    const double X = (FluidC - Onset) / (Boil - Onset);
    return FMath::Clamp(FMath::Lerp(1., FiniteOr(Fluid.MinPressureScale, .18), Smooth01(X)), .02, 1.);
}

double PedalPressureCurve(double Pedal, const FMasterCylinderSpec& Master)
{
    const double P = Clamp(Pedal, 0., 1.);
    const double Dead = FMath::Clamp(FiniteOr(Master.PedalDeadTravel, .04), 0., .6);
    if (P <= Dead) return 0.;
    const double X = (P - Dead) / FMath::Max(.05, 1. - Dead);
    const double Exp = FMath::Clamp(FiniteOr(Master.PedalExponent, .92), .3, 3.);
    return FMath::Clamp(FMath::Pow(X, Exp), 0., 1.);
}

double ClampForceN(double LinePressureBar, const FCaliperSpec& Caliper)
{
    const double Bar = FMath::Max(0., FiniteOr(LinePressureBar, 0.));
    return Bar * 1.e5 * Caliper.PistonAreaM2() *
        FMath::Clamp(FiniteOr(Caliper.ClampEfficiency, .97), .2, 1.2);
}

double TorqueNm(double ClampForceNValue, double PadMu, const FCaliperSpec& Caliper)
{
    // Two friction faces (one each side of the disc).
    const double Radius = FMath::Clamp(FiniteOr(Caliper.PadMeanRadiusM, .15), .03, .6);
    return 2. * FMath::Max(0., FiniteOr(ClampForceNValue, 0.)) *
        FMath::Max(0., FiniteOr(PadMu, 0.)) * Radius / FMath::Max(.2, FiniteOr(Caliper.BridgeStiffness, 1.));
}

// --- Packages ---------------------------------------------------------------
FPackageSpec FPackageSpec::CompatLegacy()
{
    FPackageSpec P;
    P.Front.Disc.Material = EDiscMaterial::CastIron;
    P.Front.Disc.OuterRadiusM = .190;
    P.Front.Disc.InnerRadiusM = .085;
    P.Front.Disc.ThicknessM = .032;
    P.Front.Disc.DensityKgM3 = 7200.;
    P.Front.Disc.SpecificHeatJPerKgK = 480.;
    P.Front.Disc.Emissivity = .80;
    P.Front.Disc.VentilationFactor = .72;
    P.Front.Disc.RadiatingAreaM2 = .30;
    P.Front.Pad.Compound = EPadCompound::Street;
    P.Front.Pad.MuOptimal = .58;
    P.Front.Pad.OptimalLowC = 80.;
    P.Front.Pad.OptimalHighC = 380.;
    P.Front.Pad.FadeStartC = 420.;
    P.Front.Pad.FadeEndC = 600.;
    P.Front.Pad.ColdFraction = .90;
    P.Front.Caliper.Pistons = 6;
    P.Front.Caliper.PistonDiameterM = .019;
    P.Front.Caliper.PadMeanRadiusM = .1425;
    P.Front.Caliper.ClampEfficiency = .97;
    P.Rear = P.Front;
    P.Rear.Disc.OuterRadiusM = .180;
    P.Rear.Disc.InnerRadiusM = .080;
    P.Rear.Caliper.Pistons = 4;
    P.Rear.Caliper.PadMeanRadiusM = .135;
    P.Master.MaxLinePressureBar = 150.;
    P.Master.RearLinePressureFactor = .86;
    P.Master.FrontShare = .643;
    P.Master.PedalDeadTravel = .03;
    P.Fluid.DryBoilC = 230.;
    P.Fluid.WetBoilC = 155.;
    P.Fluid.BoilOnsetC = 150.;
    P.Fluid.MinPressureScale = .30;
    P.HandbrakeTorqueNm = 0.;
    P.MaxEscDeltaNm = 0.;
    P.FrontAirflowFactor = .9;
    P.RearAirflowFactor = .75;
    return P;
}

FPackageSpec FPackageSpec::RoadCarbonCeramic()
{
    FPackageSpec P;
    P.Front.Disc.Material = EDiscMaterial::CarbonCeramic;
    P.Front.Disc.OuterRadiusM = .202;
    P.Front.Disc.InnerRadiusM = .090;
    P.Front.Disc.ThicknessM = .034;
    P.Front.Disc.DensityKgM3 = 2300.;
    P.Front.Disc.SpecificHeatJPerKgK = 1300.;
    P.Front.Disc.Emissivity = .86;
    P.Front.Disc.VentilationFactor = .95;
    P.Front.Disc.RadiatingAreaM2 = .40;
    P.Front.Pad.Compound = EPadCompound::Street;
    P.Front.Pad.MuOptimal = .58;
    P.Front.Pad.OptimalLowC = 80.;
    P.Front.Pad.OptimalHighC = 420.;
    P.Front.Pad.FadeStartC = 460.;
    P.Front.Pad.FadeEndC = 640.;
    P.Front.Pad.ColdFraction = .88;
    P.Front.Caliper.Pistons = 6;
    P.Front.Caliper.PistonDiameterM = .019;
    P.Front.Caliper.PadMeanRadiusM = .1515;
    P.Front.Caliper.ClampEfficiency = .97;
    P.Rear = P.Front;
    P.Rear.Disc.OuterRadiusM = .195;
    P.Rear.Disc.InnerRadiusM = .085;
    P.Rear.Disc.ThicknessM = .032;
    P.Rear.Caliper.Pistons = 4;
    P.Rear.Caliper.PadMeanRadiusM = .14625;
    P.Rear.Pad.MuOptimal = .58;
    P.Master.MaxLinePressureBar = 155.;
    P.Master.RearLinePressureFactor = .865;
    P.Master.FrontShare = .643;
    P.Master.PedalDeadTravel = .04;
    P.Fluid.DryBoilC = 230.;
    P.Fluid.WetBoilC = 155.;
    P.Fluid.BoilOnsetC = 150.;
    P.Fluid.MinPressureScale = .28;
    P.HandbrakeTorqueNm = 5000.;
    P.MaxEscDeltaNm = 2000.;
    P.FrontAirflowFactor = .95;
    P.RearAirflowFactor = .8;
    return P;
}

FPackageSpec FPackageSpec::GT3RaceSprint()
{
    FPackageSpec P;
    P.Front.Disc.Material = EDiscMaterial::CarbonCeramic;
    P.Front.Disc.OuterRadiusM = .205;
    P.Front.Disc.InnerRadiusM = .085;
    P.Front.Disc.ThicknessM = .044;
    P.Front.Disc.DensityKgM3 = 2300.;
    P.Front.Disc.SpecificHeatJPerKgK = 1400.;
    P.Front.Disc.Emissivity = .90;
    P.Front.Disc.VentilationFactor = 1.0;
    P.Front.Disc.RadiatingAreaM2 = .52;
    P.Front.Pad.Compound = EPadCompound::Race;
    P.Front.Pad.MuOptimal = .60;
    P.Front.Pad.OptimalLowC = 55.;
    P.Front.Pad.OptimalHighC = 520.;
    P.Front.Pad.FadeStartC = 560.;
    P.Front.Pad.FadeEndC = 780.;
    P.Front.Pad.MinFade = .45;
    P.Front.Pad.ColdFraction = .99;
    P.Front.Pad.PadMassKg = .78;
    P.Front.Pad.PadSpecificHeatJPerKgK = 1450.;
    P.Front.Caliper.Pistons = 6;
    P.Front.Caliper.PistonDiameterM = .024;
    P.Front.Caliper.PadMeanRadiusM = .15375;
    P.Front.Caliper.ClampEfficiency = .97;
    P.Front.DuctEfficiency = 1.15;

    P.Rear = P.Front;
    P.Rear.Disc.OuterRadiusM = .195;
    P.Rear.Disc.InnerRadiusM = .080;
    P.Rear.Disc.ThicknessM = .040;
    P.Rear.Disc.RadiatingAreaM2 = .46;
    P.Rear.Pad.MuOptimal = .58;
    P.Rear.Pad.OptimalLowC = 55.;
    P.Rear.Pad.ColdFraction = .99;
    P.Rear.Pad.PadMassKg = .64;
    P.Rear.Pad.PadSpecificHeatJPerKgK = 1450.;
    P.Rear.Caliper.Pistons = 4;
    P.Rear.Caliper.PistonDiameterM = .024;
    P.Rear.Caliper.PadMeanRadiusM = .14625;
    P.Rear.DuctEfficiency = .90;

    P.Master.MaxLinePressureBar = 150.;
    P.Master.RearLinePressureFactor = .82;
    P.Master.FrontShare = .668;
    P.Master.EbdMinShare = .55;
    P.Master.EbdMaxShare = .76;
    P.Master.PedalDeadTravel = .035;
    P.Master.PedalExponent = .94;
    P.Master.AttackTauS = .020;
    P.Master.ReleaseTauS = .030;
    P.Master.bBrakeByWire = true;
    P.Fluid.DryBoilC = 340.;
    P.Fluid.WetBoilC = 290.;
    P.Fluid.BoilOnsetC = 290.;
    P.Fluid.MinPressureScale = .22;
    P.Fluid.FluidMassKg = .60;
    P.HandbrakeTorqueNm = 4200.;
    P.MaxEscDeltaNm = 2500.;
    P.FrontAirflowFactor = 1.10;
    P.RearAirflowFactor = .90;
    return P;
}

// --- Hydraulics -------------------------------------------------------------
void LinePressuresBar(double Pedal, double FluidPressureFactor,
    const FMasterCylinderSpec& Master, double& OutFrontBar, double& OutRearBar)
{
    const double Curve = PedalPressureCurve(Pedal, Master);
    const double Fluid = FMath::Clamp(FiniteOr(FluidPressureFactor, 1.), .02, 1.);
    const double Line = FMath::Max(0., FiniteOr(Master.MaxLinePressureBar, 150.)) * Curve * Fluid;
    OutFrontBar = Line;
    OutRearBar = Line * FMath::Clamp(FiniteOr(Master.RearLinePressureFactor, .82), .2, 1.2);
}

double FullPedalTorqueNm(const FPackageSpec& Package, bool bFront)
{
    const FBrakeCornerSpec& Corner = bFront ? Package.Front : Package.Rear;
    double FrontBar = 0., RearBar = 0.;
    LinePressuresBar(1., 1., Package.Master, FrontBar, RearBar);
    const double Bar = bFront ? FrontBar : RearBar;
    const double Clamp = ClampForceN(Bar, Corner.Caliper);
    const double Mu = FMath::Max(.02, Corner.Pad.MuOptimal);
    return TorqueNm(Clamp, Mu, Corner.Caliper);
}

double FrontTorqueShare(const FPackageSpec& Package)
{
    const double F = FullPedalTorqueNm(Package, true);
    const double R = FullPedalTorqueNm(Package, false);
    return (F + R) > 1.e-9 ? F / (F + R) : .5;
}

double TotalFullPedalTorqueNm(const FPackageSpec& Package)
{
    return 2. * (FullPedalTorqueNm(Package, true) + FullPedalTorqueNm(Package, false));
}

double TorqueToForceN(double TorqueNmValue, double WheelRadiusM)
{
    const double R = FMath::Clamp(FiniteOr(WheelRadiusM, .35), .05, 2.);
    return FMath::Max(0., FiniteOr(TorqueNmValue, 0.)) / R;
}

double DuctAirflowFactor(double SpeedMps, double DuctOpening)
{
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Open = FMath::Clamp(FiniteOr(DuctOpening, 1.), 0., 1.);
    return FMath::Clamp(.55 + .45 * Open + .35 * FMath::Sqrt(V / 40.) * Open, .5, 1.6);
}

double StepDiscWetFilm(FDiscWetFilmState& State, EDiscMaterial Material,
    double WaterSprayFactor, double DiscSurfaceC, double LinePressureBar,
    double WheelSpeedMps, double Dt)
{
    const double Spray = Clamp(WaterSprayFactor, 0., 1.);
    if (Spray <= 1.e-9 && State.FilmFraction <= 1.e-9)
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
        const double TempC = FiniteOr(DiscSurfaceC, 40.0);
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
        if (TotalRate > 1.e-9)
        {
            const double Eq = SplashIn / TotalRate;
            Theta = Eq + (Theta - Eq) * FMath::Exp(-TotalRate * Dt);
        }
        State.FilmFraction = (Theta < 1.e-7 && SplashIn <= 0.0) ? 0.0 : FMath::Clamp(Theta, 0.0, 1.0);
    }

    State.BiteScale = FMath::Clamp(1.0 - MaxLoss * State.FilmFraction, 1.0 - MaxLoss, 1.0);
    return State.BiteScale;
}

FCornerHydraulics EvaluateCorner(const FPackageSpec& Package, bool bFront, double Pedal,
    double EffectiveFrontShare, double FluidPressureFactor, const FThermalContext& Thermal)
{
    FCornerHydraulics Out;
    const FBrakeCornerSpec& Corner = bFront ? Package.Front : Package.Rear;
    const double P = Clamp(Pedal, 0., 1.);
    Out.PedalEffective = P;
    Out.PistonAreaM2 = Corner.Caliper.PistonAreaM2();
    Out.FrictionRadiusM = FMath::Clamp(FiniteOr(Corner.Caliper.PadMeanRadiusM, Corner.Disc.FrictionRadiusM()), .03, .6);

    double FrontBar = 0., RearBar = 0.;
    const double FluidScale = FluidPressureScale(Thermal.FluidTempC, Package.Fluid);
    LinePressuresBar(P, FluidPressureFactor * FluidScale, Package.Master, FrontBar, RearBar);

    // EBD trims the rear pressure so the axle torque share tracks the target.
    const double BaseShare = FrontTorqueShare(Package);
    const double TargetShare = FMath::Clamp(
        EffectiveFrontShare > 0. ? EffectiveFrontShare : Package.Master.FrontShare,
        Package.Master.EbdMinShare, Package.Master.EbdMaxShare);
    if (!bFront)
    {
        const double BaseRearRatio = (1. - BaseShare) / FMath::Max(1.e-4, BaseShare);
        const double TargetRearRatio = (1. - TargetShare) / FMath::Max(1.e-4, TargetShare);
        RearBar *= FMath::Clamp(TargetRearRatio / FMath::Max(1.e-4, BaseRearRatio), .45, 1.5);
    }
    const double Bar = FMath::Max(0., bFront ? FrontBar : RearBar);
    Out.LinePressureBar = Bar;
    Out.ClampForceN = ClampForceN(Bar, Corner.Caliper);

    Out.PadMu = Corner.Pad.MuAtTemp(Thermal.PadTempC);
    Out.PadMuScale = PadMuScale(Thermal.PadTempC, Corner.Pad);
    Out.DiscFadeScale = DiscFadeFactor(Thermal.DiscSurfaceC, Corner.Disc);
    Out.FluidPressureScale = FluidScale;
    Out.ThermalScale = FMath::Clamp(Out.PadMuScale * Out.DiscFadeScale * Out.FluidPressureScale, .01, 1.);
    Out.TorqueAtPressureNm = TorqueNm(Out.ClampForceN, Out.PadMu * Out.DiscFadeScale, Corner.Caliper);
    const double FullBar = bFront ? FMath::Max(0., Package.Master.MaxLinePressureBar)
        : FMath::Max(0., Package.Master.MaxLinePressureBar * Package.Master.RearLinePressureFactor);
    // Full-pedal torque uses the optimal (warm) pad so EBD/ABS have a stable reference.
    Out.MaxTorqueNm = TorqueNm(ClampForceN(FullBar, Corner.Caliper),
        Corner.Pad.MuOptimal * Out.DiscFadeScale, Corner.Caliper);
    return Out;
}

FCornerHydraulics EvaluateCorner(const FPackageSpec& Package, bool bFront, double Pedal,
    const FThermalContext& Thermal)
{
    return EvaluateCorner(Package, bFront, Pedal, Package.Master.FrontShare, 1., Thermal);
}
}
