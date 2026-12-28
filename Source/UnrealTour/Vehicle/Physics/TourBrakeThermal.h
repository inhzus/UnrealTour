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
    struct FTuning
    {
        double SurfaceMassShare = .22;
        double DiscToAirBaseWPerK = 9.;
        double DiscToAirSpeedWPerKPerMps = 1.35;
        double BulkToAirScale = .22;
        double PadToAirWPerK = 6.;
        double SurfaceToBulkWPerK = 2200.;
        double PadToBulkWPerK = 260.;
        double PadToCaliperWPerK = 18.;
        double CaliperToAirWPerK = 6.;
        double CaliperToFluidWPerK = 130.;
        double FluidToAirWPerK = 2.;
        double DiscHeatFraction = .92;
        double PadHeatFraction = .08;
        double AmbientC = 35.;
        double InitialC = 40.;
        double MinC = -20.;
        double MaxC = 1450.;
        double FluidWarnC = 200.;
        double FadeWarnFraction = .15;
        double PadFadeStartC = 460.;
        double PadFadeEndC = 660.;
        double PadMinFade = .36;
        double DiscFadeStartC = 720.;
        double AirflowDuctFactor = 1.;

        static FTuning GT3Sprint();
        static FTuning RoadCarbonCeramic();
    };

    struct FState
    {
        double DiscSurfaceC = 40.;
        double DiscBulkC = 40.;
        double PadC = 40.;
        double CaliperC = 40.;
        double FluidC = 40.;
        double LastFrictionPowerW = 0.;
        double LastCoolingPowerW = 0.;
        double LastRadiationPowerW = 0.;
        double PeakSurfaceC = 40.;
        double PeakBulkC = 40.;
        double PeakPadC = 40.;
        double PeakFluidC = 40.;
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
        double AmbientTempC = -1000.; // C, < -500 uses Tuning.AmbientC
    };

    struct FOutput
    {
        double DiscSurfaceC = 40.;
        double DiscBulkC = 40.;
        double PadC = 40.;
        double CaliperC = 40.;
        double FluidC = 40.;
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
