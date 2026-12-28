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

    // [Real/Calibrated] Wave 1B disc wet-film bite & wheel-arch spray cooling SI constants:
    // - Carbon-Ceramic (SU7 Ultra CCB): -16% initial wet bite loss, ~0.25 s wipe under heavy braking.
    // - Slotted Cast-Iron (FIA GT3): -5% initial wet bite loss, ~0.08 s wipe under heavy braking.
    // - Wheel-arch water spray boosts convective disc cooling by +38%.
    namespace WetFilmConstants
    {
        inline constexpr double CcbMaxBiteLoss              = 0.16;   // dimensionless, -16% initial CCB wet bite loss
        inline constexpr double CcbWipeRatePerBarMps        = 0.0040; // (bar*m/s*s)^-1, ~90% wiped in 0.24 s @ 60 bar, 40 m/s
        inline constexpr double CastIronMaxBiteLoss         = 0.05;   // dimensionless, -5% initial slotted cast-iron wet bite loss
        inline constexpr double CastIronWipeRatePerBarMps   = 0.0125; // (bar*m/s*s)^-1, ~90% wiped in 0.08 s @ 60 bar, 40 m/s
        inline constexpr double CarbonCarbonMaxBiteLoss     = 0.14;   // dimensionless, carbon-carbon wet film loss
        inline constexpr double CarbonCarbonWipeRatePerBarMps = 0.0050; // (bar*m/s*s)^-1
        inline constexpr double SplashBuildRatePerS         = 2.20;   // s^-1, spray film buildup rate on cool wet rotor
        inline constexpr double SplashCutoffTempC           = 110.0;  // C, rotors >= 110 C flash-boil incoming water spray
        inline constexpr double BoilOnsetTempC              = 95.0;   // C, thermal water film evaporation onset
        inline constexpr double BoilRatePerSPerC            = 0.12;   // (s*C)^-1, evaporative boil-off rate above 95 C
        inline constexpr double SprayCoolingMaxBoost        = 0.38;   // dimensionless, +38% convective brake cooling at full spray
    }

    // Per-corner brake rotor surface water-film ODE state (pure POD, zero allocs).
    struct FDiscWetFilmState
    {
        double FilmFraction = 0.0; // [0..1], fraction of rotor swept face covered by water film
        double BiteScale    = 1.0; // [0.84..1.0], instantaneous wet-film brake friction multiplier
        void Reset() { FilmFraction = 0.0; BiteScale = 1.0; }
    };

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

    // Advances per-corner rotor water-film ODE (exact analytical step, unconditionally stable 30..960 Hz).
    // Returns instantaneous BiteScale in [0.84, 1.0] (strictly 1.0 with 0 ops when dry).
    double StepDiscWetFilm(FDiscWetFilmState& State, EDiscMaterial Material,
        double WaterSprayFactor, double DiscSurfaceC, double LinePressureBar,
        double WheelSpeedMps, double Dt);
}
