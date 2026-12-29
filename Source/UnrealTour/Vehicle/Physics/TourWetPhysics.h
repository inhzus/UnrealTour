#pragma once

#include "CoreMinimal.h"
#include <type_traits>

// Wave 0 Frozen Single-Source-of-Truth (SSOT) Hydroplaning, Water Drag & Wet Rubber Library.
//
// Pure SI gameplay physics: zero UObject, zero World, zero allocator, deterministic.
// Shared identically by 960 Hz Physics (UltraDrive / TourBrakeSurface / TourTireMF62),
// 60 Hz AI (TourAILongitudinalArbitrator / TourAITrajectorySolver / TourAIFrenetLattice),
// and Audio/HUD telemetry so Physics and AI never diverge on hydroplaning speed or grip.
namespace TourWetPhysics
{
    // --- Literature-Sourced Named SI Constants ---
    namespace Constants
    {
        // [Real] Fresh water mass density at 15-20 C (kg/m^3).
        inline constexpr double WaterDensityKgPerM3 = 1000.0;

        // [Real] NASA TN D-2056 (Horne & Dreher 1963; Horne 1984) hydrodynamic lift coefficient C_{L,H}.
        inline constexpr double NasaLiftCoeff = 0.643;

        // [Real] NASA TN D-2056 base dynamic hydroplaning speed coefficient:
        // V_{p0} = sqrt(2000 / (rho_w * C_{L,H})) = 1.7636 m/s per sqrt(p_kPa).
        inline constexpr double NasaBaseSpeedCoeff = 1.7636;

        // [Real] Vertical load footprint compaction exponent (F_z / F_{z0})^0.12.
        inline constexpr double LoadExponent = 0.12;
        inline constexpr double LoadRatioMin = 0.25;
        inline constexpr double LoadRatioMax = 2.50;

        // [Real] Minimum finite inflation pressure guard (kPa) for sqrt(p_kPa).
        inline constexpr double MinPressureKPa = 50.0;

        // [Real/Calibrated] Tread groove drainage critical-speed enhancement factor (1/mm,
        // Gallaway 1979 / Ong & Fwa 2007, calibrated to Pirelli WHB 65-85 L/s @ 300 km/h):
        // 1 + k_tread * phi_void * d_tread_mm.
        inline constexpr double TreadSpeedCoeffPerMm = 0.42;

        // [Real/Calibrated] Excess water depth above groove drain threshold for full lift separation (mm).
        inline constexpr double FullHydroplaneExcessDepthMm = 2.5;

        // [Real/Calibrated] Dynamic pressure lift transition band relative to critical speed V_p.
        inline constexpr double SpeedOnsetRatio = 0.75;
        inline constexpr double SpeedFullRatio  = 1.35;

        // [Real/Calibrated] Maximum friction loss at H_p = 1.0 (retains 18% viscous water-shear floor).
        inline constexpr double MaxHydroplaneGripLoss = 0.82;

        // [Real/Calibrated] Pneumatic trail collapse fraction at H_p = 1.0 (85% self-aligning drop).
        inline constexpr double MaxHydroplaneTrailLoss = 0.85;

        // [Real] Hydrodynamic bow-wave displacement drag coefficient C_{d,splash}
        // (Gengenbach 1968; Horne & Dreher 1963; literature range 0.70..0.85).
        inline constexpr double SplashDragCoeff = 0.75;

        // [Tuned] Smooth low-speed tanh velocity scale for hydrodynamic water drag (m/s).
        inline constexpr double SplashDragVelSmoothMps = 1.5;

        // [Real] Polished racing-line rubber grip inversion: +6% dry -> -13% wet at >= 0.25 mm water.
        inline constexpr double RubberDryBonusMax          = 0.06;
        inline constexpr double RubberWetPenaltyMax        = 0.13;
        inline constexpr double RubberInversionFullDepthMm = 0.25;

        // [Real/Calibrated] Tire wet-film evaporative + splash cooling curve parameters (mm).
        inline constexpr double WetCoolHalfSatDepthMm    = 0.15;
        inline constexpr double WetCoolSplashStartMm     = 1.0;
        inline constexpr double WetCoolSplashSpanMm      = 3.0;
        inline constexpr double WetCoolSplashBonusWeight = 0.35;

        // [Real/Calibrated] Physics 1.5 wet-tire tread-groove wear degradation parameters:
        // Grooved tires wear linearly from new tread depth down to a 1.0 mm residual floor
        // and degrade drain threshold smoothly down to 0.65 mm (asphalt MPD + shallow groove),
        // with evaporative/splash groove cooling reduced by up to 20% at full wear.
        inline constexpr double WornTreadDepthFloorMm     = 1.0;
        inline constexpr double WornDrainThresholdFloorMm = 0.65;
        inline constexpr double WornWetCoolingLossMax     = 0.20;

        // [Real] Per-compound physical tread drainage geometry constants (SI / mm / kPa).
        inline constexpr double Gt3DryVoidFraction        = 0.0;
        inline constexpr double Gt3DryTreadDepthMm        = 0.0;
        inline constexpr double Gt3DryDrainThresholdMm    = 0.40;
        inline constexpr double Gt3DryNominalPressureKPa  = 186.0;
        inline constexpr double Gt3WetVoidFraction        = 0.32;
        inline constexpr double Gt3WetTreadDepthMm        = 6.5;
        inline constexpr double Gt3WetDrainThresholdMm    = 2.40;
        inline constexpr double Gt3WetNominalPressureKPa  = 196.0;
        inline constexpr double RoadSportVoidFraction     = 0.22;
        inline constexpr double RoadSportTreadDepthMm     = 5.5;
        inline constexpr double RoadSportDrainThresholdMm = 1.50;
        inline constexpr double RoadSportNominalPressureKPa = 260.0;
        inline constexpr double DefaultCriticalSpeedMps   = 100.0;
    }

    // Per-compound physical tread drainage geometry (pure SI POD).
    struct FTireWetDrainSpec
    {
        double VoidFraction       = Constants::Gt3DryVoidFraction;       // dimensionless [0..1]
        double TreadDepthMm       = Constants::Gt3DryTreadDepthMm;       // mm
        double DrainThresholdMm   = Constants::Gt3DryDrainThresholdMm;   // mm (macro-texture MPD + groove volume)
        double NominalPressureKPa = Constants::Gt3DryNominalPressureKPa; // kPa

        // FIA GT3 Pirelli P Zero DHE/DHF Dry Slick (0 mm grooves; relies solely on asphalt MPD).
        static constexpr FTireWetDrainSpec Gt3DrySlick()
        {
            return { Constants::Gt3DryVoidFraction, Constants::Gt3DryTreadDepthMm,
                Constants::Gt3DryDrainThresholdMm, Constants::Gt3DryNominalPressureKPa };
        }
        // FIA GT3 Pirelli P Zero WHB Full-Wet (6.5 mm grooves, 32% void ratio, +0.10 bar hot pressure).
        static constexpr FTireWetDrainSpec Gt3FullWet()
        {
            return { Constants::Gt3WetVoidFraction, Constants::Gt3WetTreadDepthMm,
                Constants::Gt3WetDrainThresholdMm, Constants::Gt3WetNominalPressureKPa };
        }
        // Xiaomi SU7 Ultra Road Sport (PS4S / Trofeo RS: 5.5 mm grooves, 22% void ratio, 260 kPa).
        static constexpr FTireWetDrainSpec RoadSport()
        {
            return { Constants::RoadSportVoidFraction, Constants::RoadSportTreadDepthMm,
                Constants::RoadSportDrainThresholdMm, Constants::RoadSportNominalPressureKPa };
        }
    };
    static_assert(std::is_trivially_copyable_v<FTireWetDrainSpec>,
        "FTireWetDrainSpec must remain trivially copyable POD.");

    // Single-source hydroplaning evaluation output (SI).
    struct FHydroplaningResult
    {
        double CriticalSpeedMps = Constants::DefaultCriticalSpeedMps; // m/s, NASA TN D-2056 dynamic hydroplaning speed V_p
        double ExcessWaterMm    = 0.0;   // mm, max(0, WaterDepthMm - DrainThresholdMm)
        double DepthGate        = 0.0;   // [0..1], smooth water depth separation gate G_h
        double SpeedGate        = 0.0;   // [0..1], smooth dynamic pressure lift gate
        double HydroplaneFactor = 0.0;   // [0..1], combined lift ratio H_p = DepthGate * SpeedGate
        double GripScale        = 1.0;   // [0.18..1.0], 1 - 0.82 * H_p
        double AlignTrailScale  = 1.0;   // [0.15..1.0], 1 - 0.85 * H_p (FFB floating feel)
    };
    static_assert(std::is_trivially_copyable_v<FHydroplaningResult>,
        "FHydroplaningResult must remain trivially copyable POD.");

    // Computes NASA TN D-2056 critical dynamic hydroplaning speed V_p (m/s).
    UNREALTOUR_API double ComputeCriticalHydroplaneSpeedMps(
        double PressureKPa,
        double LoadN,
        double NominalLoadN,
        double VoidFraction,
        double TreadDepthMm);

    // Single-source NASA TN D-2056 hydroplaning evaluation (Physics & AI shared).
    UNREALTOUR_API FHydroplaningResult EvaluateHydroplaning(
        double SpeedMps,
        double WaterDepthMm,
        double PressureKPa,
        double LoadN,
        double NominalLoadN,
        double VoidFraction,
        double TreadDepthMm,
        double DrainThresholdMm);

    // Scalar grip-retention multiplier [0.18..1.0] from EvaluateHydroplaning.
    UNREALTOUR_API double ComputeHydroplaneGripScale(
        double SpeedMps,
        double WaterDepthMm,
        double PressureKPa,
        double LoadN,
        double NominalLoadN,
        double VoidFraction,
        double TreadDepthMm,
        double DrainThresholdMm);

    // Convenience overload accepting FTireWetDrainSpec directly.
    FORCEINLINE FHydroplaningResult EvaluateHydroplaning(
        double SpeedMps,
        double WaterDepthMm,
        double PressureKPa,
        double LoadN,
        double NominalLoadN,
        const FTireWetDrainSpec& Spec)
    {
        return EvaluateHydroplaning(
            SpeedMps, WaterDepthMm, PressureKPa, LoadN, NominalLoadN,
            Spec.VoidFraction, Spec.TreadDepthMm, Spec.DrainThresholdMm);
    }

    // Hydrodynamic bow-wave water displacement drag (N, non-negative magnitude opposing motion):
    //   F_drag = 0.5 * rho_w * C_{d,splash} * TireWidthM * (WaterDepthMm * 1e-3) * v^2 * tanh(|v| / 1.5).
    UNREALTOUR_API double EvaluateWaterDragN(
        double SpeedMps,
        double WaterDepthMm,
        double TireWidthM);

    // Smooth dry-to-wet racing-line rubber grip multiplier:
    //   WaterDepthMm == 0       -> 1.0 + 0.06 * RubberDensity (+6% dry grip)
    //   WaterDepthMm >= 0.25 mm -> 1.0 - 0.13 * RubberDensity (-13% wet polished-rubber penalty)
    UNREALTOUR_API double RubberLineWetFactor(
        double RubberDensity,
        double WaterDepthMm);

    // Local per-wheel water-film evaporative + splash cooling multiplier [0..1.35].
    UNREALTOUR_API double EvaluateWetCoolingFactor(double WaterDepthMm);

    // Physics 1.5: Resolves effective tread drainage geometry for a worn tire (pure SI).
    // Slicks (TreadDepthMm <= 0) and unworn tires (Wear01 <= 0) return Base verbatim (0 ULP).
    // Grooved tires reduce TreadDepthMm linearly to 1.0 mm floor and DrainThresholdMm smoothly
    // to 0.65 mm floor across Wear01 in [0, 1].
    UNREALTOUR_API FTireWetDrainSpec ResolveWornDrainSpec(
        const FTireWetDrainSpec& Base,
        double Wear01);

    // Physics 1.5: Groove-wear evaporative/splash cooling multiplier in [0.80, 1.00].
    // Returns exact 1.0 for slicks (TreadDepthMm <= 0) and unworn tires (Wear01 <= 0).
    UNREALTOUR_API double EvaluateWornWetCoolingScale(
        const FTireWetDrainSpec& Base,
        double Wear01);
}
