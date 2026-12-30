#pragma once
#include "CoreMinimal.h"
#include "TourBrakeHardware.h"

// Multi-node brake thermal model: disc surface, disc bulk, pad, caliper and
// brake-fluid temperatures per corner.
//
// Heat enters the disc surface and pad from friction power, conducts into the
// disc bulk / caliper / fluid, and leaves through speed- and duct-dependent
// convection plus grey-body radiation. Pad/disc fade and fluid boil factors
// are derived from the node temperatures and the hardware material curves so
// hardware, thermal and controller modules agree on every fade term.
// Integration uses fixed <= 1/240 s explicit substeps and is deterministic and
// bounded at 30-240 Hz outer frames.
namespace TourBrakeThermal
{
    // Named SI default constants for multi-node brake thermal structs (0-ULP bit-exact).
    namespace Defaults
    {
        inline constexpr double SurfaceMassShare = .22;               // dimensionless, disc surface thermal node share [Estimated]
        inline constexpr double DiscToAirBaseWPerK = 9.;              // W/K, standstill disc convective conductance [Estimated]
        inline constexpr double DiscToAirSpeedWPerKPerMps = 1.35;     // W/(K*sqrt(m/s)), speed-driven cooling gain [Estimated]
        inline constexpr double BulkToAirScale = .22;                 // dimensionless, bulk disc convective fraction [Estimated]
        inline constexpr double PadToAirWPerK = 6.;                   // W/K, pad backing plate cooling conductance [Estimated]
        inline constexpr double SurfaceToBulkWPerK = 2200.;           // W/K, disc surface-to-core conductance [Estimated]
        inline constexpr double PadToBulkWPerK = 260.;                // W/K, pad-to-disc contact conductance [Estimated]
        inline constexpr double PadToCaliperWPerK = 18.;              // W/K, pad-to-piston/caliper conductance [Estimated]
        inline constexpr double CaliperToAirWPerK = 6.;               // W/K, caliper body convective conductance [Estimated]
        inline constexpr double CaliperToFluidWPerK = 130.;           // W/K, caliper-to-fluid conductance [Estimated]
        inline constexpr double FluidToAirWPerK = 2.;                 // W/K, fluid line/reservoir cooling conductance [Estimated]
        inline constexpr double DiscHeatFraction = .92;               // dimensionless, friction power share entering rotor [Real/Estimated]
        inline constexpr double PadHeatFraction = .08;                // dimensionless, friction power share entering pad [Real/Estimated]
        inline constexpr double AmbientC = 35.;                       // C, reference ambient air temperature [Real]
        inline constexpr double InitialC = 40.;                       // C, cold-start brake node temperature [Real]
        inline constexpr double MinC = -20.;                          // C, lower numerical temperature clamp [Tuned]
        inline constexpr double MaxC = 1450.;                         // C, upper numerical temperature clamp [Tuned]
        inline constexpr double FluidWarnC = 200.;                    // C, fluid overheat warning threshold [Real/Estimated]
        inline constexpr double FadeWarnFraction = .15;               // dimensionless, pad fade warning threshold [Tuned]
        inline constexpr double PadFadeStartC = 460.;                 // C, pad fade onset temperature [Real/Estimated]
        inline constexpr double PadFadeEndC = 660.;                   // C, pad full-fade temperature [Real/Estimated]
        inline constexpr double PadMinFade = .36;                     // dimensionless, pad minimum friction factor [Estimated]
        inline constexpr double DiscFadeStartC = 720.;                // C, rotor fade onset temperature [Real/Estimated]
        inline constexpr double AmbientOverrideSentinelC = -1000.;    // C, sentinel value selecting Tuning.AmbientC [Tuned]
        inline constexpr double IsaSeaLevelAirDensityKgM3 = 1.225;    // kg/m^3, ISA sea-level reference air density for convective mass-flow scaling [Real]
    }

    struct FTuning
    {
        double SurfaceMassShare = Defaults::SurfaceMassShare;
        double DiscToAirBaseWPerK = Defaults::DiscToAirBaseWPerK;
        double DiscToAirSpeedWPerKPerMps = Defaults::DiscToAirSpeedWPerKPerMps;
        double BulkToAirScale = Defaults::BulkToAirScale;
        double PadToAirWPerK = Defaults::PadToAirWPerK;
        double SurfaceToBulkWPerK = Defaults::SurfaceToBulkWPerK;
        double PadToBulkWPerK = Defaults::PadToBulkWPerK;
        double PadToCaliperWPerK = Defaults::PadToCaliperWPerK;
        double CaliperToAirWPerK = Defaults::CaliperToAirWPerK;
        double CaliperToFluidWPerK = Defaults::CaliperToFluidWPerK;
        double FluidToAirWPerK = Defaults::FluidToAirWPerK;
        double DiscHeatFraction = Defaults::DiscHeatFraction;
        double PadHeatFraction = Defaults::PadHeatFraction;
        double AmbientC = Defaults::AmbientC;
        double InitialC = Defaults::InitialC;
        double MinC = Defaults::MinC;
        double MaxC = Defaults::MaxC;
        double FluidWarnC = Defaults::FluidWarnC;
        double FadeWarnFraction = Defaults::FadeWarnFraction;
        double PadFadeStartC = Defaults::PadFadeStartC;
        double PadFadeEndC = Defaults::PadFadeEndC;
        double PadMinFade = Defaults::PadMinFade;
        double DiscFadeStartC = Defaults::DiscFadeStartC;
        double AirflowDuctFactor = 1.;

        static FTuning GT3Sprint();
        static FTuning RoadCarbonCeramic();
    };

    struct FState
    {
        double DiscSurfaceC = Defaults::InitialC;
        double DiscBulkC = Defaults::InitialC;
        double PadC = Defaults::InitialC;
        double CaliperC = Defaults::InitialC;
        double FluidC = Defaults::InitialC;
        double LastFrictionPowerW = 0.;
        double LastCoolingPowerW = 0.;
        double LastRadiationPowerW = 0.;
        double PeakSurfaceC = Defaults::InitialC;
        double PeakBulkC = Defaults::InitialC;
        double PeakPadC = Defaults::InitialC;
        double PeakFluidC = Defaults::InitialC;
        double AccumulatedHeatJ = 0.;
        double AccumulatedCoolingJ = 0.;
        double PadFade = 1.;
        double DiscFade = 1.;
        double CombinedFade = 1.;
        double FluidPressureScale = 1.;
        bool bPadFadeWarning = false;
        bool bFluidWarning = false;
        bool bDiscGlow = false;
        bool bInitialized = false;
    };

    struct FInput
    {
        double FrictionPowerW = 0.;
        double SpeedMps = 0.;
        double AirflowFactor = 1.;
        double Dt = 0.;
        // Wave 1B wheel-arch water spray convective cooling boost (+38% at 1.0) & ambient override.
        double WaterSprayFactor = 0.; // [0..1], 0 = dry bit-identical
        double AmbientTempC = Defaults::AmbientOverrideSentinelC; // C, < -500 uses Tuning.AmbientC
        // Physics 2.1 Pillar 3 (P2): Live ISA air density scaling for convective brake cooling
        // (1.225 default => exact 1.0x multiplier for 0-ULP isolation on SU7 EV & standalone tests).
        double AirDensityKgM3 = Defaults::IsaSeaLevelAirDensityKgM3; // kg/m^3
    };

    struct FOutput
    {
        double DiscSurfaceC = Defaults::InitialC;
        double DiscBulkC = Defaults::InitialC;
        double PadC = Defaults::InitialC;
        double CaliperC = Defaults::InitialC;
        double FluidC = Defaults::InitialC;
        double PadFade = 1.;
        double DiscFade = 1.;
        double CombinedFade = 1.;
        double FluidPressureScale = 1.;
        double CoolingPowerW = 0.;
        double RadiationPowerW = 0.;
        bool bPadFadeWarning = false;
        bool bFluidWarning = false;
        bool bDiscGlow = false;
    };

    void ResetState(FState& State, const FTuning& Tuning);
    FTuning TuningForCorner(const TourBrakeHardware::FBrakeCornerSpec& Corner,
        const FTuning& Base, bool bFront);
    double CoolingConductanceWPerK(const TourBrakeHardware::FBrakeCornerSpec& Corner, const FTuning& Tuning,
        double SpeedMps, double AirflowFactor);
    double RadiationPowerW(const TourBrakeHardware::FDiscSpec& Disc,
        double SurfaceC, double AmbientC);
    void StepCorner(FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
        const TourBrakeHardware::FFluidSpec& Fluid, const FTuning& Tuning,
        const FInput& In);
    FOutput Describe(const FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
        const TourBrakeHardware::FFluidSpec& Fluid, const FTuning& Tuning);
    // Estimated seconds at a constant speed for the pad to cool to TargetPadC.
    double CooldownSecondsEstimate(const FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
        const FTuning& Tuning, double SpeedMps, double TargetPadC);
}
