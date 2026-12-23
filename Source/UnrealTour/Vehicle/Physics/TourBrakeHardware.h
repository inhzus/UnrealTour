#pragma once
#include "CoreMinimal.h"

// Physical brake hardware model for the UnrealTour braking overhaul.
//
// Pure deterministic SI calculations (no UObjects, no allocators, no world
// access). The model turns a pedal request into per-corner line pressure,
// clamp force, pad friction coefficient and wheel brake torque, using real
// disc/pad/caliper geometry:
//   * carbon-ceramic / cast-iron / carbon-carbon discs with mass, friction
//     radius, heat capacity, radiating area and emissivity;
//   * pad compounds with cold/optimal/hot bite curves and fade;
//   * opposed-piston calipers, master-cylinder / brake-by-wire pressure map,
//     hydraulic compliance, front/rear bias and EBD trim range;
//   * fluid boil / soft-pedal pressure loss;
//   * brake duct airflow factor consumed by TourBrakeThermal.
namespace TourBrakeHardware
{
    inline constexpr double SigmaWPerM2K4 = 5.670374419e-8;
    inline constexpr double KelvinOffset = 273.15;

    enum class EDiscMaterial : uint8
    {
        CastIron = 0,
        CarbonCeramic = 1,
        CarbonCarbon = 2
    };

    enum class EPadCompound : uint8
    {
        Street = 0,
        Endurance = 1,
        Sprint = 2,
        Race = 3
    };

    struct FDiscSpec
    {
        EDiscMaterial Material = EDiscMaterial::CarbonCeramic;
        double OuterRadiusM = .205;      // 410 mm front disc
        double InnerRadiusM = .095;
        double ThicknessM = .036;
        double DensityKgM3 = 2300.;
        double SpecificHeatJPerKgK = 1250.;
        double ConductivityWPerMK = 60.;
        double Emissivity = .86;
        double VentilationFactor = 1.;   // 1 = vented, .78 = solid
        double InterfaceAreaM2 = .020;   // pad swept area per friction face
        double RadiatingAreaM2 = .44;    // both faces + vanes, effective

        double FrictionRadiusM() const;
        double SweptVolumeM3() const;
        double MassKg() const;
        double HeatCapacityJPerK() const;
        double FaceAreaM2() const;
        double RadiationAreaM2() const;
    };

    struct FPadSpec
    {
        EPadCompound Compound = EPadCompound::Race;
        double MuCold = .54;
        double MuOptimal = .60;
        double MuHot = .48;
        double BiteExponent = .92;
        double OptimalLowC = 150.;
        double OptimalHighC = 450.;
        double FadeStartC = 430.;
        double FadeEndC = 630.;
        double MinFade = .36;            // friction scale at end of fade
        double ColdFraction = .86;       // cold mu as fraction of optimal
        double HotFraction = .90;        // hot mu as fraction of optimal
        double PadMassKg = .55;
        double PadSpecificHeatJPerKgK = 1250.;
        double PadHeatCapacityJPerK() const;
        double MuScaleAtTemp(double TempC) const;
        double MuAtTemp(double TempC) const;
    };

    struct FCaliperSpec
    {
        int32 Pistons = 6;               // total pistons on one side of the disc
        double PistonDiameterM = .024;
        double PistonAreaM2() const;
        double BridgeStiffness = 1.;     // compliance multiplier
        double PadMeanRadiusM = .150;
        double ClampEfficiency = .97;
    };

    struct FFluidSpec
    {
        double DryBoilC = 320.;
        double WetBoilC = 270.;
        double BoilOnsetC = 245.;        // soft pedal begins before dry boil
        double MinPressureScale = .18;
        double FluidMassKg = .42;
        double SpecificHeatJPerKgK = 1900.;
        double HeatCapacityJPerK() const;
    };

    struct FMasterCylinderSpec
    {
        double MaxLinePressureBar = 150.;
        double RearLinePressureFactor = .82; // proportioning / rear caliper bias
        double PedalDeadTravel = .04;
        double PedalExponent = .92;
        double AttackTauS = .025;
        double ReleaseTauS = .035;
        double FrontShare = .668;            // target front torque share at full pedal
        double EbdMinShare = .55;
        double EbdMaxShare = .76;
        double ComplianceBarPerM3 = 3.0e8;  // pedal softness when fluid boils
        bool bBrakeByWire = true;
    };

    struct FBrakeCornerSpec
    {
        FDiscSpec Disc;
        FPadSpec Pad;
        FCaliperSpec Caliper;
        double WheelRadiusM = .350;
        double DuctEfficiency = 1.;
    };

    struct FPackageSpec
    {
        FBrakeCornerSpec Front;
        FBrakeCornerSpec Rear;
        FMasterCylinderSpec Master;
        FFluidSpec Fluid;
        double HandbrakeTorqueNm = 4200.;
        double MaxEscDeltaNm = 2500.;
        double FrontAirflowFactor = 1.;
        double RearAirflowFactor = .82;

        // Legacy production caps (4,500 / 2,500 Nm per wheel, simple fluid).
        static FPackageSpec CompatLegacy();
        // SU7 Ultra road carbon-ceramic package (same torque envelope as legacy
        // but with realistic thermal mass and larger discs).
        static FPackageSpec RoadCarbonCeramic();
        // GT3-style sprint package: 410 mm / 6-piston front, 390 mm / 4-piston
        // rear carbon-ceramic discs, race pads, racing fluid, ~7.4 / 3.7 kNm per
        // wheel at full pedal.
        static FPackageSpec GT3RaceSprint();
    };

    struct FThermalContext
    {
        double PadTempC = 40.;
        double DiscSurfaceC = 40.;
        double FluidTempC = 40.;
    };

    struct FCornerHydraulics
    {
        double PedalEffective = 0.;
        double LinePressureBar = 0.;
        double ClampForceN = 0.;
        double PadMu = 0.;
        double PadMuScale = 1.;
        double DiscFadeScale = 1.;
        double FluidPressureScale = 1.;
        double ThermalScale = 1.;
        double TorqueAtPressureNm = 0.;
        double MaxTorqueNm = 0.;
        double PistonAreaM2 = 0.;
        double FrictionRadiusM = 0.;
    };

    // --- Material and thermal helpers ----------------------------------------
    double DiscFadeFactor(double DiscSurfaceC, const FDiscSpec& Disc);
    double PadMuScale(double PadTempC, const FPadSpec& Pad);
    double FluidPressureScale(double FluidC, const FFluidSpec& Fluid);
    double PedalPressureCurve(double Pedal, const FMasterCylinderSpec& Master);
    double ClampForceN(double LinePressureBar, const FCaliperSpec& Caliper);
    double TorqueNm(double ClampForceN, double PadMu, const FCaliperSpec& Caliper);

    // --- Hydraulic evaluation ------------------------------------------------
    void LinePressuresBar(double Pedal, double FluidPressureFactor,
        const FMasterCylinderSpec& Master, double& OutFrontBar, double& OutRearBar);
    FCornerHydraulics EvaluateCorner(const FPackageSpec& Package, bool bFront, double Pedal,
        double EffectiveFrontShare, double FluidPressureFactor, const FThermalContext& Thermal);
    FCornerHydraulics EvaluateCorner(const FPackageSpec& Package, bool bFront, double Pedal,
        const FThermalContext& Thermal = FThermalContext{});

    // Full-pedal cold torque per corner and per axle (diagnostics/tests).
    double FullPedalTorqueNm(const FPackageSpec& Package, bool bFront);
    double FrontTorqueShare(const FPackageSpec& Package);
    double TotalFullPedalTorqueNm(const FPackageSpec& Package);
    double TorqueToForceN(double TorqueNm, double WheelRadiusM);
    // Brake duct airflow factor in [0.5, 1.6] from speed and steering/duct state.
    double DuctAirflowFactor(double SpeedMps, double DuctOpening);
}
