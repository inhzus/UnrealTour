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
//     FIA GT3 mechanical dual-master-cylinder balance bar, hydraulic compliance,
//     front/rear bias and EBD trim range;
//   * fluid boil / soft-pedal pressure loss;
//   * brake duct airflow factor consumed by TourBrakeThermal.
namespace TourBrakeHardware
{
    inline constexpr double SigmaWPerM2K4 = 5.670374419e-8; // W/(m^2*K^4), Stefan-Boltzmann constant [Real]
    inline constexpr double KelvinOffset = 273.15;          // K, Celsius-to-Kelvin offset [Real]

    // Named SI / dimensionless constants with engineering provenance for brake hardware geometry,
    // material fade envelopes, hydraulic master-cylinder/caliper conversions, and balance bar bounds.
    namespace Constants
    {
        // --- Disc geometry defaults & physical clamp bounds ---
        inline constexpr double DefaultDiscOuterRadiusM = 0.205;        // m (410 mm diameter), default front CCB disc outer radius [Real]
        inline constexpr double DefaultDiscInnerRadiusM = 0.095;        // m, default front disc hat/annulus inner radius [Real/Estimated]
        inline constexpr double DefaultDiscThicknessM = 0.036;          // m (36 mm), default vented disc thickness [Real]
        inline constexpr double DefaultDiscDensityKgM3 = 2300.0;        // kg/m^3, carbon-ceramic rotor density [Real]
        inline constexpr double DefaultDiscSpecificHeatJPerKgK = 1250.0;// J/(kg*K), carbon-ceramic specific heat [Real]
        inline constexpr double DefaultDiscConductivityWPerMK = 60.0;   // W/(m*K), rotor thermal conductivity [Real/Estimated]
        inline constexpr double DefaultDiscEmissivity = 0.86;           // dimensionless, dark oxidized rotor emissivity [Real/Estimated]
        inline constexpr double DefaultDiscVentilationFactor = 1.0;     // dimensionless, effective solid volume factor [Estimated]
        inline constexpr double DefaultDiscInterfaceAreaM2 = 0.020;     // m^2, pad swept area per friction face [Estimated]
        inline constexpr double DefaultDiscRadiatingAreaM2 = 0.44;      // m^2, both disc faces + cooling vanes [Estimated]
        inline constexpr double FallbackDiscOuterRadiusM = 0.15;        // m, non-finite outer radius fallback [Tuned]
        inline constexpr double MinDiscOuterRadiusM = 0.02;             // m, lower safety bound on outer radius [Tuned]
        inline constexpr double FallbackDiscInnerRatio = 0.45;          // dimensionless, fallback inner/outer radius ratio [Estimated]
        inline constexpr double MaxDiscInnerRatio = 0.96;               // dimensionless, upper safety bound on inner/outer ratio [Tuned]
        inline constexpr double FrictionRadiusOuterScale = 0.75;        // dimensionless, annular pad effective radius weight [Estimated]
        inline constexpr double MaxFrictionRadiusM = 2.0;               // m, upper safety bound on friction radius [Tuned]
        inline constexpr double FallbackDiscThicknessM = 0.03;          // m, non-finite disc thickness fallback [Tuned]
        inline constexpr double MinDiscThicknessM = 0.002;              // m, lower safety bound on disc thickness [Tuned]
        inline constexpr double MinVentilationFactor = 0.3;             // dimensionless, lower safety clamp on ventilation factor [Tuned]
        inline constexpr double MaxVentilationFactor = 1.2;             // dimensionless, upper safety clamp on ventilation factor [Tuned]
        inline constexpr double MinDiscMassKg = 0.2;                    // kg, lower safety bound on rotor mass [Tuned]
        inline constexpr double MinDiscDensityKgM3 = 500.0;             // kg/m^3, lower safety bound on rotor density [Tuned]
        inline constexpr double MinDiscHeatCapacityJPerK = 500.0;       // J/K, lower safety bound on rotor heat capacity [Tuned]
        inline constexpr double MinDiscSpecificHeatJPerKgK = 200.0;     // J/(kg*K), lower safety bound on specific heat [Tuned]
        inline constexpr double FallbackDiscSpecificHeatJPerKgK = 800.0;// J/(kg*K), non-finite specific heat fallback [Tuned]
        inline constexpr double MinDiscFaceAreaM2 = 0.005;              // m^2, lower safety bound on face area [Tuned]
        inline constexpr double DefaultRadiationAreaScale = 2.2;        // dimensionless, both faces + vane edge multiplier [Estimated]
        inline constexpr double MinRadiationAreaM2 = 0.01;              // m^2, lower safety bound on radiating area [Tuned]
        inline constexpr double MaxRadiationAreaM2 = 2.0;               // m^2, upper safety bound on radiating area [Tuned]

        // --- Pad thermal & friction curve defaults & bounds ---
        inline constexpr double DefaultPadMuCold = 0.54;                // dimensionless, default cold race pad friction [Real/Estimated]
        inline constexpr double DefaultPadMuOptimal = 0.60;             // dimensionless, default optimal race pad friction [Real/Estimated]
        inline constexpr double DefaultPadMuHot = 0.48;                 // dimensionless, default hot pad friction [Real/Estimated]
        inline constexpr double DefaultPadBiteExponent = 0.92;          // dimensionless, pad bite non-linearity [Tuned]
        inline constexpr double DefaultPadOptimalLowC = 150.0;          // C, default race pad working window lower bound [Real]
        inline constexpr double DefaultPadOptimalHighC = 450.0;         // C, default race pad working window upper bound [Real]
        inline constexpr double DefaultPadFadeStartC = 430.0;           // C, default pad fade onset temperature [Real/Estimated]
        inline constexpr double DefaultPadFadeEndC = 630.0;             // C, default pad full-fade temperature [Real/Estimated]
        inline constexpr double DefaultPadMinFade = 0.36;               // dimensionless, friction scale at end of fade [Estimated]
        inline constexpr double DefaultPadColdFraction = 0.86;          // dimensionless, cold mu as fraction of optimal [Estimated]
        inline constexpr double DefaultPadHotFraction = 0.90;           // dimensionless, hot mu as fraction of optimal [Estimated]
        inline constexpr double DefaultPadMassKg = 0.55;                // kg, per-corner pad set mass [Real/Estimated]
        inline constexpr double DefaultPadSpecificHeatJPerKgK = 1250.0; // J/(kg*K), pad composite specific heat [Estimated]
        inline constexpr double MinPadHeatCapacityJPerK = 150.0;        // J/K, lower safety bound on pad heat capacity [Tuned]
        inline constexpr double FallbackPadMassKg = 0.5;                // kg, non-finite pad mass fallback [Tuned]
        inline constexpr double MinPadSpecificHeatJPerKgK = 300.0;      // J/(kg*K), lower safety bound on pad Cp [Tuned]
        inline constexpr double FallbackPadSpecificHeatJPerKgK = 900.0; // J/(kg*K), non-finite pad Cp fallback [Tuned]
        inline constexpr double PadColdRefTempC = 20.0;                 // C, cold-pad baseline reference temperature [Real]
        inline constexpr double FallbackPadFadeStartC = 500.0;          // C, non-finite fade start fallback [Tuned]
        inline constexpr double MinPadFadeSpanC = 1.0;                  // C, minimum fade ramp span [Tuned]
        inline constexpr double MinPadColdFraction = 0.2;               // dimensionless, lower safety clamp on cold bite fraction [Tuned]
        inline constexpr double MinFadeFloor = 0.05;                    // dimensionless, absolute minimum fade multiplier [Tuned]
        inline constexpr double MinPadMu = 0.02;                        // dimensionless, lower safety bound on pad mu [Tuned]
        inline constexpr double FallbackPadMuOptimal = 0.55;            // dimensionless, non-finite pad mu fallback [Tuned]

        // --- Caliper geometry defaults & hydraulic conversion bounds ---
        inline constexpr int32 DefaultFrontPistonCount = 6;             // count, opposed-piston count per disc side [Real]
        inline constexpr double DefaultPistonDiameterM = 0.024;         // m (24 mm), default caliper piston bore [Real]
        inline constexpr double DefaultBridgeStiffness = 1.0;           // dimensionless, nominal caliper bridge stiffness [Real]
        inline constexpr double DefaultPadMeanRadiusM = 0.150;          // m, default pad centroid radius [Real/Estimated]
        inline constexpr double DefaultClampEfficiency = 0.97;          // dimensionless, piston seal mechanical efficiency [Real]
        inline constexpr double FallbackPistonCount = 4.0;              // count, non-finite piston count fallback [Tuned]
        inline constexpr double MinPistonCount = 1.0;                   // count, lower safety bound on piston count [Tuned]
        inline constexpr double MaxPistonCount = 16.0;                  // count, upper safety bound on piston count [Tuned]
        inline constexpr double FallbackPistonDiameterM = 0.025;        // m, non-finite piston diameter fallback [Tuned]
        inline constexpr double MinPistonDiameterM = 0.005;             // m, lower safety bound on piston bore [Tuned]
        inline constexpr double MaxPistonDiameterM = 0.08;              // m, upper safety bound on piston bore [Tuned]
        inline constexpr double CircleAreaQuarterFactor = 0.25;         // dimensionless, pi/4 * D^2 circle area factor [Real]
        inline constexpr double BarToPascals = 1.0e5;                   // Pa/bar, SI pressure conversion [Real]
        inline constexpr double MinClampEfficiency = 0.2;               // dimensionless, lower safety bound on clamp efficiency [Tuned]
        inline constexpr double MaxClampEfficiency = 1.2;               // dimensionless, upper safety bound on clamp efficiency [Tuned]
        inline constexpr double DiscFrictionFaces = 2.0;                // count, inboard + outboard friction faces per rotor [Real]
        inline constexpr double MinPadMeanRadiusM = 0.03;               // m, lower safety bound on pad mean radius [Tuned]
        inline constexpr double MaxPadMeanRadiusM = 0.6;                // m, upper safety bound on pad mean radius [Tuned]
        inline constexpr double MinBridgeStiffness = 0.2;               // dimensionless, lower safety bound on bridge stiffness [Tuned]

        // --- Brake fluid defaults & boil bounds ---
        inline constexpr double DefaultFluidDryBoilC = 320.0;           // C, motorsport DOT 4 dry boiling point [Real]
        inline constexpr double DefaultFluidWetBoilC = 270.0;           // C, motorsport DOT 4 wet boiling point [Real]
        inline constexpr double DefaultFluidBoilOnsetC = 245.0;         // C, soft-pedal vapour onset temperature [Real/Estimated]
        inline constexpr double DefaultFluidMinPressureScale = 0.18;    // dimensionless, residual pressure scale at full boil [Estimated]
        inline constexpr double DefaultFluidMassKg = 0.42;              // kg, caliper + line brake fluid thermal mass [Estimated]
        inline constexpr double DefaultFluidSpecificHeatJPerKgK = 1900.0;// J/(kg*K), glycol-ether brake fluid Cp [Real]
        inline constexpr double MinFluidHeatCapacityJPerK = 100.0;      // J/K, lower safety bound on fluid heat capacity [Tuned]
        inline constexpr double FallbackFluidMassKg = 0.4;              // kg, non-finite fluid mass fallback [Tuned]
        inline constexpr double MinFluidSpecificHeatJPerKgK = 500.0;    // J/(kg*K), lower safety bound on fluid Cp [Tuned]
        inline constexpr double FallbackFluidSpecificHeatJPerKgK = 1800.0;// J/(kg*K), non-finite fluid Cp fallback [Tuned]
        inline constexpr double MinFluidBoilOnsetC = 60.0;              // C, lower safety bound on boil onset [Tuned]
        inline constexpr double MinFluidBoilSpanC = 5.0;                // C, minimum boil transition span [Tuned]
        inline constexpr double MinFluidPressureScaleFloor = 0.02;      // dimensionless, absolute hydraulic pressure floor [Tuned]

        // --- Master cylinder, pedal curve, balance bar & EBD proportioning ---
        inline constexpr double DefaultMaxLinePressureBar = 150.0;      // bar, default full-pedal master line pressure [Real]
        inline constexpr double DefaultRearLinePressureFactor = 0.82;   // dimensionless, legacy single-master rear proportioning [Estimated]
        inline constexpr double MinRearLinePressureFactor = 0.2;        // dimensionless, lower safety clamp on rear proportioning [Tuned]
        inline constexpr double MaxRearLinePressureFactor = 1.2;        // dimensionless, upper safety clamp on rear proportioning [Tuned]
        inline constexpr double DefaultPedalDeadTravel = 0.04;          // dimensionless, pedal free-play dead travel [Real/Tuned]
        inline constexpr double MaxPedalDeadTravel = 0.6;               // dimensionless, upper safety bound on pedal dead travel [Tuned]
        inline constexpr double MinPedalActiveSpan = 0.05;              // dimensionless, minimum active pedal span [Tuned]
        inline constexpr double DefaultPedalExponent = 0.92;            // dimensionless, progressive pedal pressure exponent [Tuned]
        inline constexpr double MinPedalExponent = 0.3;                 // dimensionless, lower clamp on pedal exponent [Tuned]
        inline constexpr double MaxPedalExponent = 3.0;                 // dimensionless, upper clamp on pedal exponent [Tuned]
        inline constexpr double DefaultAttackTauS = 0.025;              // s, hydraulic pressure build lag tau [Real/Estimated]
        inline constexpr double DefaultReleaseTauS = 0.035;             // s, hydraulic pressure release lag tau [Real/Estimated]
        inline constexpr double DefaultFrontShare = 0.668;              // dimensionless, default front torque share [Estimated]
        inline constexpr double RoadDefaultFrontShare = 0.643;          // dimensionless, road/compat static front torque share [Real/Estimated]
        inline constexpr double DefaultEbdMinShare = 0.55;              // dimensionless, default EBD front share floor [Estimated]
        inline constexpr double DefaultEbdMaxShare = 0.76;              // dimensionless, default EBD front share ceiling [Estimated]
        inline constexpr double DefaultComplianceBarPerM3 = 3.0e8;      // bar/m^3, hydraulic line compliance [Estimated]
        inline constexpr double DefaultWheelRadiusM = 0.350;            // m, default rolling radius [Real]
        inline constexpr double MinWheelRadiusM = 0.05;                 // m, lower safety bound on wheel radius [Tuned]
        inline constexpr double MaxWheelRadiusM = 2.0;                  // m, upper safety bound on wheel radius [Tuned]
        inline constexpr double DefaultHandbrakeTorqueNm = 4200.0;      // N*m, default rear handbrake torque [Estimated]
        inline constexpr double DefaultMaxEscDeltaNm = 2500.0;          // N*m, default max per-wheel ESC brake delta [Estimated]
        inline constexpr double DefaultRearAirflowFactor = 0.82;        // dimensionless, default rear brake duct airflow factor [Estimated]
        inline constexpr double DefaultInitialTempC = 40.0;             // C, default initial thermal context temperature [Real]
        inline constexpr double MinShareDenom = 1.0e-4;                 // dimensionless, safe share denominator guard [Tuned]
        inline constexpr double MinTorquePerBarNm = 1.0e-6;             // N*m/bar, safe rear gain denominator guard [Tuned]
        inline constexpr double MinTorqueSumDenomNm = 1.0e-9;           // N*m, safe full-pedal torque sum guard [Tuned]
        inline constexpr double FallbackFrontTorqueShare = 0.5;         // dimensionless, fallback 50/50 share if zero torque [Tuned]
        inline constexpr double LegacyEbdMinRearScale = 0.45;           // dimensionless, legacy single-master EBD min rear trim [Tuned]
        inline constexpr double LegacyEbdMaxRearScale = 1.5;            // dimensionless, legacy single-master EBD max rear trim [Tuned]
        inline constexpr double BalanceBarMinPressureRatio = 0.40;      // dimensionless, FIA GT3 dual-master safe min P_R/P_F ratio [Real/Tuned]
        inline constexpr double BalanceBarMaxPressureRatio = 1.65;      // dimensionless, FIA GT3 dual-master safe max P_R/P_F ratio [Real/Tuned]
        inline constexpr double MinThermalScale = 0.01;                 // dimensionless, lower safety clamp on combined thermal scale [Tuned]

        // --- Brake duct airflow speed-dependent model ---
        inline constexpr double DuctBaseAirflow = 0.55;                 // dimensionless, standstill natural-convection airflow baseline [Estimated]
        inline constexpr double DuctOpeningGain = 0.45;                 // dimensionless, static duct opening contribution [Estimated]
        inline constexpr double DuctSpeedGain = 0.35;                   // dimensionless, ram-air speed scaling gain [Estimated]
        inline constexpr double DuctRefSpeedMps = 40.0;                 // m/s (144 km/h), reference speed for ram-air duct scaling [Estimated]
        inline constexpr double DuctMinAirflowFactor = 0.5;             // dimensionless, lower bound on duct airflow factor [Tuned]
        inline constexpr double DuctMaxAirflowFactor = 1.6;             // dimensionless, upper bound on duct airflow factor [Tuned]

        // --- Hermite smoothstep coefficients (3*t^2 - 2*t^3) ---
        inline constexpr double SmoothStepLinearCoeff = 3.0;            // dimensionless, cubic Hermite smoothstep linear coeff [Real]
        inline constexpr double SmoothStepCubicCoeff = 2.0;             // dimensionless, cubic Hermite smoothstep cubic coeff [Real]
    }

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
        inline constexpr double DryFastPathEps              = 1.0e-9; // dimensionless, dry/zero-rate fast-path epsilon [Tuned]
        inline constexpr double FilmSnapZeroEps             = 1.0e-7; // dimensionless, dry water-film snap-to-zero threshold [Tuned]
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
        double OuterRadiusM = Constants::DefaultDiscOuterRadiusM;
        double InnerRadiusM = Constants::DefaultDiscInnerRadiusM;
        double ThicknessM = Constants::DefaultDiscThicknessM;
        double DensityKgM3 = Constants::DefaultDiscDensityKgM3;
        double SpecificHeatJPerKgK = Constants::DefaultDiscSpecificHeatJPerKgK;
        double ConductivityWPerMK = Constants::DefaultDiscConductivityWPerMK;
        double Emissivity = Constants::DefaultDiscEmissivity;
        double VentilationFactor = Constants::DefaultDiscVentilationFactor; // 1 = vented, <1 = vane-core or solid
        double InterfaceAreaM2 = Constants::DefaultDiscInterfaceAreaM2;     // pad swept area per friction face
        double RadiatingAreaM2 = Constants::DefaultDiscRadiatingAreaM2;     // both faces + vanes, effective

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
        double MuCold = Constants::DefaultPadMuCold;
        double MuOptimal = Constants::DefaultPadMuOptimal;
        double MuHot = Constants::DefaultPadMuHot;
        double BiteExponent = Constants::DefaultPadBiteExponent;
        double OptimalLowC = Constants::DefaultPadOptimalLowC;
        double OptimalHighC = Constants::DefaultPadOptimalHighC;
        double FadeStartC = Constants::DefaultPadFadeStartC;
        double FadeEndC = Constants::DefaultPadFadeEndC;
        double MinFade = Constants::DefaultPadMinFade;             // friction scale at end of fade
        double ColdFraction = Constants::DefaultPadColdFraction;   // cold mu as fraction of optimal
        double HotFraction = Constants::DefaultPadHotFraction;     // hot mu as fraction of optimal
        double PadMassKg = Constants::DefaultPadMassKg;
        double PadSpecificHeatJPerKgK = Constants::DefaultPadSpecificHeatJPerKgK;
        double PadHeatCapacityJPerK() const;
        double MuScaleAtTemp(double TempC) const;
        double MuAtTemp(double TempC) const;
    };

    struct FCaliperSpec
    {
        int32 Pistons = Constants::DefaultFrontPistonCount;         // total pistons on one side of the disc
        double PistonDiameterM = Constants::DefaultPistonDiameterM;
        double PistonAreaM2() const;
        double BridgeStiffness = Constants::DefaultBridgeStiffness; // compliance multiplier
        double PadMeanRadiusM = Constants::DefaultPadMeanRadiusM;
        double ClampEfficiency = Constants::DefaultClampEfficiency;
    };

    struct FFluidSpec
    {
        double DryBoilC = Constants::DefaultFluidDryBoilC;
        double WetBoilC = Constants::DefaultFluidWetBoilC;
        double BoilOnsetC = Constants::DefaultFluidBoilOnsetC;      // soft pedal begins before dry boil
        double MinPressureScale = Constants::DefaultFluidMinPressureScale;
        double FluidMassKg = Constants::DefaultFluidMassKg;
        double SpecificHeatJPerKgK = Constants::DefaultFluidSpecificHeatJPerKgK;
        double HeatCapacityJPerK() const;
    };

    struct FMasterCylinderSpec
    {
        double MaxLinePressureBar = Constants::DefaultMaxLinePressureBar;
        double RearLinePressureFactor = Constants::DefaultRearLinePressureFactor; // single-master proportioning
        double PedalDeadTravel = Constants::DefaultPedalDeadTravel;
        double PedalExponent = Constants::DefaultPedalExponent;
        double AttackTauS = Constants::DefaultAttackTauS;
        double ReleaseTauS = Constants::DefaultReleaseTauS;
        double FrontShare = Constants::DefaultFrontShare;           // target front torque share at full pedal
        double EbdMinShare = Constants::DefaultEbdMinShare;
        double EbdMaxShare = Constants::DefaultEbdMaxShare;
        double ComplianceBarPerM3 = Constants::DefaultComplianceBarPerM3; // pedal softness when fluid boils
        bool bBrakeByWire = true;
        // Physics 1.2 Pillar 1: Opt-in FIA GT3 mechanical dual-master-cylinder balance bar.
        // True ONLY for FIA GT3 (ForGt3Vehicle); SU7 EV / RoadCarbonCeramic / CompatLegacy stay false
        // for 0-ULP bit-exact parity. When true, EvaluateCorner computes exact dual-master pressure
        // ratio P_R = P_F * Clamp((k_F / k_R) * ((1 - s_F) / s_F), 0.40, 1.65).
        bool bMechanicalBalanceBar = false;
    };

    struct FBrakeCornerSpec
    {
        FDiscSpec Disc;
        FPadSpec Pad;
        FCaliperSpec Caliper;
        double WheelRadiusM = Constants::DefaultWheelRadiusM;
        double DuctEfficiency = 1.0;
        // Physics 1.3 Pillar 1: Per-corner brake cooling duct opening [0..1].
        // Default 1.0 preserves 0-ULP parity for SU7 EV and unconfigured unit tests;
        // FIA GT3 circuit sessions apply FTourTrackDescriptor::DefaultBrakeDuctOpening.
        double DuctOpening = 1.0;
    };

    struct FPackageSpec
    {
        FBrakeCornerSpec Front;
        FBrakeCornerSpec Rear;
        FMasterCylinderSpec Master;
        FFluidSpec Fluid;
        double HandbrakeTorqueNm = Constants::DefaultHandbrakeTorqueNm;
        double MaxEscDeltaNm = Constants::DefaultMaxEscDeltaNm;
        double FrontAirflowFactor = 1.0;
        double RearAirflowFactor = Constants::DefaultRearAirflowFactor;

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
        double PadTempC = Constants::DefaultInitialTempC;
        double DiscSurfaceC = Constants::DefaultInitialTempC;
        double FluidTempC = Constants::DefaultInitialTempC;
    };

    struct FCornerHydraulics
    {
        double PedalEffective = 0.0;
        double LinePressureBar = 0.0;
        double ClampForceN = 0.0;
        double PadMu = 0.0;
        double PadMuScale = 1.0;
        double DiscFadeScale = 1.0;
        double FluidPressureScale = 1.0;
        double ThermalScale = 1.0;
        double TorqueAtPressureNm = 0.0;
        double MaxTorqueNm = 0.0;
        double PistonAreaM2 = 0.0;
        double FrictionRadiusM = 0.0;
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
