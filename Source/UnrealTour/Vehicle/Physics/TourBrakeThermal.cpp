#include "TourBrakeThermal.h"

namespace TourBrakeThermal
{
namespace
{
// Named SI constants and compile-time thermal tuning presets (zero inline magic floats, 0-ULP bit-exact).
namespace ThermalConstants
{
    inline constexpr double MinDuctEfficiency = 0.3;                 // dimensionless, lower safety clamp on corner duct efficiency [Tuned]
    inline constexpr double MaxDuctEfficiency = 1.8;                 // dimensionless, upper safety clamp on corner duct efficiency [Tuned]
    inline constexpr double RearDuctAirflowScale = 0.88;             // dimensionless, rear brake duct wake-shielding airflow factor [Estimated]
    inline constexpr double MinAirflowDuctFactor = 0.2;              // dimensionless, lower safety clamp on airflow duct factor [Tuned]
    inline constexpr double MaxAirflowDuctFactor = 3.0;              // dimensionless, upper safety clamp on airflow duct factor [Tuned]

    inline constexpr double MinAirflowFactor = 0.2;                  // dimensionless, lower safety clamp on external airflow factor [Tuned]
    inline constexpr double MaxAirflowFactor = 2.5;                  // dimensionless, upper safety clamp on external airflow factor [Tuned]
    inline constexpr double MinCoolingConductanceWPerK = 1.0;        // W/K, minimum convective cooling conductance [Tuned]

    inline constexpr double FallbackSurfaceTempC = 40.0;             // C, non-finite surface temperature fallback [Tuned]
    inline constexpr double FallbackAmbientTempC = 35.0;             // C, non-finite ambient temperature fallback [Tuned]
    inline constexpr double RadiationMinTempC = -100.0;              // C, lower physical bound for Stefan-Boltzmann radiation [Tuned]
    inline constexpr double RadiationMaxTempC = 2000.0;              // C, upper physical bound for Stefan-Boltzmann radiation [Tuned]
    inline constexpr double RadiationDefaultEmissivity = 0.85;       // dimensionless, fallback emissivity for RadiationPowerW [Estimated]
    inline constexpr double StepDefaultEmissivity = 0.86;            // dimensionless, fallback emissivity for StepCorner [Estimated]

    inline constexpr double MaxThermalSubstepDtS = 1.0 / 240.0;      // s (240 Hz), explicit Euler stability substep ceiling [Real/Tuned]
    inline constexpr double SubstepCeilEps = 1.0e-9;                 // dimensionless, exact-multiple substep ceiling epsilon [Tuned]
    inline constexpr int32 MaxThermalSubsteps = 32;                  // count, upper cap on thermal substeps per call [Tuned]
    inline constexpr double AmbientOverrideSentinelC = -500.0;       // C, ambient override sentinel threshold [Tuned]

    inline constexpr double MinDiscHeatCapacityJPerK = 1000.0;       // J/K, lower safety bound on disc heat capacity [Tuned]
    inline constexpr double FallbackSurfaceMassShare = 0.22;         // dimensionless, default surface thermal node mass share [Estimated]
    inline constexpr double MinSurfaceMassShare = 0.05;              // dimensionless, lower clamp on surface mass share [Tuned]
    inline constexpr double MaxSurfaceMassShare = 0.6;               // dimensionless, upper clamp on surface mass share [Tuned]
    inline constexpr double MinPadHeatCapacityJPerK = 150.0;         // J/K, lower safety bound on pad heat capacity [Tuned]
    inline constexpr double MinCaliperHeatCapacityJPerK = 600.0;     // J/K, lower safety bound on caliper heat capacity [Tuned]
    inline constexpr double CaliperHeatCapPerPistonJPerK = 550.0;    // J/(K*piston), aluminum monobloc caliper mass scaling [Estimated]
    inline constexpr double CaliperBaseHeatCapJPerK = 1200.0;        // J/K, caliper bridge base thermal capacity [Estimated]
    inline constexpr double MinFluidHeatCapacityJPerK = 200.0;       // J/K, lower safety bound on fluid heat capacity [Tuned]

    inline constexpr double MinSurfaceToBulkWPerK = 50.0;            // W/K, lower safety bound on disc surface-to-bulk conductance [Tuned]
    inline constexpr double MinPadToBulkWPerK = 20.0;                // W/K, lower safety bound on pad-to-bulk conductance [Tuned]
    inline constexpr double MinPadToCaliperWPerK = 2.0;              // W/K, lower safety bound on pad-to-caliper conductance [Tuned]
    inline constexpr double MinCaliperToAirWPerK = 1.0;              // W/K, lower safety bound on caliper-to-air conductance [Tuned]
    inline constexpr double MinCaliperToFluidWPerK = 10.0;           // W/K, lower safety bound on caliper-to-fluid conductance [Tuned]
    inline constexpr double MinFluidToAirWPerK = 0.5;                // W/K, lower safety bound on fluid-to-air conductance [Tuned]
    inline constexpr double MinPadToAirWPerK = 1.0;                  // W/K, lower safety bound on pad-to-air conductance [Tuned]

    inline constexpr double MinKelvinTempK = 1.0;                    // K, positive Kelvin floor [Real]
    inline constexpr double MinCombinedFade = 0.01;                  // dimensionless, combined thermal fade floor [Tuned]
    inline constexpr double MaxFadeWarnFraction = 0.9;               // dimensionless, upper clamp on fade warning fraction [Tuned]
    inline constexpr double FluidPressureWarnScale = 0.98;           // dimensionless, fluid boil warning threshold [Tuned]
    inline constexpr double DiscGlowThresholdC = 650.0;              // C, visible cherry-red rotor incandescence onset [Real]

    inline constexpr double FallbackCooldownTargetC = 80.0;          // C, non-finite cooldown target fallback [Tuned]
    inline constexpr double CooldownAmbientMarginC = 1.0;            // C, minimum target margin above ambient [Tuned]
    inline constexpr double MinCooldownTempSpanC = 1.0;              // C, safe denominator guard for pad-ambient span [Tuned]
    inline constexpr double MinCooldownEffHWPerK = 0.5;              // W/K, minimum lumped cooldown conductance [Tuned]
    inline constexpr double CooldownBulkSinkShare = 0.35;            // dimensionless, effective bulk disc thermal sink fraction [Estimated]
    inline constexpr double MinCooldownLogRatio = 1.0001;            // dimensionless, safe log argument floor [Tuned]
    inline constexpr double MinCooldownTargetSpanC = 0.1;            // C, safe denominator guard for target-ambient span [Tuned]
    inline constexpr double MaxCooldownEstimateS = 3600.0;           // s (1 hour), cooldown estimate ceiling [Tuned]
}

// Compile-time POD thermal preset descriptor (zero runtime allocations, 0-ULP bit-exact).
struct FThermalPresetRow
{
    double SurfaceMassShare;          // dimensionless, rotor surface thermal node fraction [Estimated]
    double DiscToAirBaseWPerK;        // W/K, standstill disc-to-air convective conductance [Estimated]
    double DiscToAirSpeedWPerKPerMps; // W/(K*sqrt(m/s)), speed-driven convective cooling gain [Estimated]
    double BulkToAirScale;            // dimensionless, bulk-to-air fraction of surface convection [Estimated]
    double PadToAirWPerK;             // W/K, pad backing plate convective cooling [Estimated]
    double SurfaceToBulkWPerK;        // W/K, rotor face-to-core thermal conductance [Estimated]
    double PadToBulkWPerK;            // W/K, pad-to-disc contact conductance [Estimated]
    double PadToCaliperWPerK;         // W/K, pad-to-piston/caliper conductance [Estimated]
    double CaliperToAirWPerK;         // W/K, caliper body convective cooling [Estimated]
    double CaliperToFluidWPerK;       // W/K, caliper-to-brake-fluid heat soak conductance [Estimated]
    double FluidToAirWPerK;           // W/K, line/reservoir fluid cooling conductance [Estimated]
    double DiscHeatFraction;          // dimensionless, friction power fraction entering rotor [Real/Estimated]
    double PadHeatFraction;           // dimensionless, friction power fraction entering pad [Real/Estimated]
    double AmbientC;                  // C, reference ambient air temperature [Real]
    double InitialC;                  // C, cold-start initial brake node temperature [Real]
    double MinC;                      // C, lower numerical temperature clamp [Tuned]
    double MaxC;                      // C, upper numerical temperature clamp [Tuned]
    double FluidWarnC;                // C, fluid overheat HUD warning threshold [Real/Estimated]
    double FadeWarnFraction;          // dimensionless, pad fade fraction triggering warning [Tuned]
    double PadFadeStartC;             // C, pad fade onset temperature [Real/Estimated]
    double PadFadeEndC;               // C, pad full-fade temperature [Real/Estimated]
    double PadMinFade;                // dimensionless, pad minimum friction factor [Estimated]
    double DiscFadeStartC;            // C, rotor fade onset temperature [Real/Estimated]
    double AirflowDuctFactor;         // dimensionless, baseline brake duct airflow multiplier [Estimated]
};

inline constexpr FThermalPresetRow ThermalPresets[2] = {
    // [0] GT3Sprint: high-airflow FIA GT3 / race sprint thermal network [Real/Estimated]
    {
        0.22, 12.0, 1.90, 0.28, 9.0, 3000.0, 350.0, 14.0, 12.0, 75.0, 3.0,
        0.92, 0.08, 35.0, 40.0, -20.0, 1450.0, 220.0, 0.15, 560.0, 780.0, 0.45, 800.0, 1.15
    },
    // [1] RoadCarbonCeramic: SU7 Ultra road CCB thermal network (preserves default PadToAir/CaliperToAir/FluidToAir) [Real/Estimated]
    {
        0.20, 8.0, 1.10, 0.20, 6.0, 2000.0, 240.0, 16.0, 6.0, 110.0, 2.0,
        0.92, 0.08, 35.0, 40.0, -20.0, 1450.0, 145.0, 0.15, 460.0, 640.0, 0.40, 700.0, 0.95
    },
};

FTuning BuildTuningFromPreset(const FThermalPresetRow& Row)
{
    FTuning T;
    T.SurfaceMassShare = Row.SurfaceMassShare;
    T.DiscToAirBaseWPerK = Row.DiscToAirBaseWPerK;
    T.DiscToAirSpeedWPerKPerMps = Row.DiscToAirSpeedWPerKPerMps;
    T.BulkToAirScale = Row.BulkToAirScale;
    T.PadToAirWPerK = Row.PadToAirWPerK;
    T.SurfaceToBulkWPerK = Row.SurfaceToBulkWPerK;
    T.PadToBulkWPerK = Row.PadToBulkWPerK;
    T.PadToCaliperWPerK = Row.PadToCaliperWPerK;
    T.CaliperToAirWPerK = Row.CaliperToAirWPerK;
    T.CaliperToFluidWPerK = Row.CaliperToFluidWPerK;
    T.FluidToAirWPerK = Row.FluidToAirWPerK;
    T.DiscHeatFraction = Row.DiscHeatFraction;
    T.PadHeatFraction = Row.PadHeatFraction;
    T.AmbientC = Row.AmbientC;
    T.InitialC = Row.InitialC;
    T.MinC = Row.MinC;
    T.MaxC = Row.MaxC;
    T.FluidWarnC = Row.FluidWarnC;
    T.FadeWarnFraction = Row.FadeWarnFraction;
    T.PadFadeStartC = Row.PadFadeStartC;
    T.PadFadeEndC = Row.PadFadeEndC;
    T.PadMinFade = Row.PadMinFade;
    T.DiscFadeStartC = Row.DiscFadeStartC;
    T.AirflowDuctFactor = Row.AirflowDuctFactor;
    return T;
}

inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

inline double Clamp(double V, double Lo, double Hi)
{
    return FMath::Clamp(FiniteOr(V, Lo), Lo, Hi);
}
}

FTuning FTuning::GT3Sprint()         { return BuildTuningFromPreset(ThermalPresets[0]); }
FTuning FTuning::RoadCarbonCeramic() { return BuildTuningFromPreset(ThermalPresets[1]); }

void ResetState(FState& State, const FTuning& Tuning)
{
    State = FState{};
    const double Initial = Clamp(Tuning.InitialC, Tuning.MinC, Tuning.MaxC);
    State.DiscSurfaceC = Initial;
    State.DiscBulkC = Initial;
    State.PadC = Initial;
    State.CaliperC = Initial;
    State.FluidC = Initial;
    State.PeakSurfaceC = Initial;
    State.PeakBulkC = Initial;
    State.PeakPadC = Initial;
    State.PeakFluidC = Initial;
    State.bInitialized = true;
}

FTuning TuningForCorner(const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const FTuning& Base, bool bFront)
{
    FTuning T = Base;
    const double Duct = FMath::Clamp(FiniteOr(Corner.DuctEfficiency, 1.0),
        ThermalConstants::MinDuctEfficiency, ThermalConstants::MaxDuctEfficiency);
    T.AirflowDuctFactor = FMath::Clamp(
        Base.AirflowDuctFactor * Duct * (bFront ? 1.0 : ThermalConstants::RearDuctAirflowScale),
        ThermalConstants::MinAirflowDuctFactor, ThermalConstants::MaxAirflowDuctFactor);
    return T;
}

double CoolingConductanceWPerK(const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const FTuning& Tuning, double SpeedMps, double AirflowFactor)
{
    const double V = FMath::Max(0.0, FiniteOr(SpeedMps, 0.0));
    const double Air = FMath::Clamp(FiniteOr(AirflowFactor, 1.0),
        ThermalConstants::MinAirflowFactor, ThermalConstants::MaxAirflowFactor);
    const double Duct = FMath::Clamp(FiniteOr(Tuning.AirflowDuctFactor, 1.0),
        ThermalConstants::MinAirflowDuctFactor, ThermalConstants::MaxAirflowDuctFactor);
    return FMath::Max(ThermalConstants::MinCoolingConductanceWPerK,
        (FMath::Max(0.0, Tuning.DiscToAirBaseWPerK) +
         FMath::Max(0.0, Tuning.DiscToAirSpeedWPerKPerMps) * FMath::Sqrt(V)) * Air * Duct);
}

double RadiationPowerW(const TourBrakeHardware::FDiscSpec& Disc, double SurfaceC, double AmbientC)
{
    const double Ts = FMath::Clamp(FiniteOr(SurfaceC, ThermalConstants::FallbackSurfaceTempC),
        ThermalConstants::RadiationMinTempC, ThermalConstants::RadiationMaxTempC) + TourBrakeHardware::KelvinOffset;
    const double Ta = FMath::Clamp(FiniteOr(AmbientC, ThermalConstants::FallbackAmbientTempC),
        ThermalConstants::RadiationMinTempC, ThermalConstants::RadiationMaxTempC) + TourBrakeHardware::KelvinOffset;
    const double Area = Disc.RadiationAreaM2();
    const double Emis = FMath::Clamp(FiniteOr(Disc.Emissivity, ThermalConstants::RadiationDefaultEmissivity), 0.0, 1.0);
    const double Power = Emis * TourBrakeHardware::SigmaWPerM2K4 * Area *
        (Ts * Ts * Ts * Ts - Ta * Ta * Ta * Ta);
    return FMath::Max(0.0, FMath::IsFinite(Power) ? Power : 0.0);
}

void StepCorner(FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const TourBrakeHardware::FFluidSpec& Fluid, const FTuning& Tuning, const FInput& In)
{
    if (!State.bInitialized) ResetState(State, Tuning);
    if (!FMath::IsFinite(In.Dt) || !(In.Dt > 0.0)) return;

    const double Dt = In.Dt;
    const int32 Substeps = FMath::Clamp(
        FMath::CeilToInt32(Dt / ThermalConstants::MaxThermalSubstepDtS - ThermalConstants::SubstepCeilEps),
        1, ThermalConstants::MaxThermalSubsteps);
    const double H = Dt / double(Substeps);
    const double Power = FMath::Max(0.0, FiniteOr(In.FrictionPowerW, 0.0));
    const double Speed = FMath::Max(0.0, FiniteOr(In.SpeedMps, 0.0));
    const double Airflow = FMath::Clamp(FiniteOr(In.AirflowFactor, 1.0),
        ThermalConstants::MinAirflowFactor, ThermalConstants::MaxAirflowFactor);
    const double Spray = FMath::Clamp(FiniteOr(In.WaterSprayFactor, 0.0), 0.0, 1.0);
    const double Ambient = (FMath::IsFinite(In.AmbientTempC) && In.AmbientTempC > ThermalConstants::AmbientOverrideSentinelC)
        ? FMath::Clamp(In.AmbientTempC, Tuning.MinC, Tuning.MaxC)
        : Tuning.AmbientC;
    const double DiscCapacity = FMath::Max(ThermalConstants::MinDiscHeatCapacityJPerK, Corner.Disc.HeatCapacityJPerK());
    const double Share = FMath::Clamp(FiniteOr(Tuning.SurfaceMassShare, ThermalConstants::FallbackSurfaceMassShare),
        ThermalConstants::MinSurfaceMassShare, ThermalConstants::MaxSurfaceMassShare);
    const double CS = DiscCapacity * Share;
    const double CB = DiscCapacity * (1.0 - Share);
    const double CP = FMath::Max(ThermalConstants::MinPadHeatCapacityJPerK, Corner.Pad.PadHeatCapacityJPerK());
    const double CC = FMath::Max(ThermalConstants::MinCaliperHeatCapacityJPerK,
        double(Corner.Caliper.Pistons) * ThermalConstants::CaliperHeatCapPerPistonJPerK + ThermalConstants::CaliperBaseHeatCapJPerK);
    const double CF = FMath::Max(ThermalConstants::MinFluidHeatCapacityJPerK, Fluid.HeatCapacityJPerK());
    const double Ksb = FMath::Max(ThermalConstants::MinSurfaceToBulkWPerK, Tuning.SurfaceToBulkWPerK);
    const double Kpb = FMath::Max(ThermalConstants::MinPadToBulkWPerK, Tuning.PadToBulkWPerK);
    const double Kpc = FMath::Max(ThermalConstants::MinPadToCaliperWPerK, Tuning.PadToCaliperWPerK);
    const double Kca = FMath::Max(ThermalConstants::MinCaliperToAirWPerK, Tuning.CaliperToAirWPerK);
    const double Kcf = FMath::Max(ThermalConstants::MinCaliperToFluidWPerK, Tuning.CaliperToFluidWPerK);
    const double Kfa = FMath::Max(ThermalConstants::MinFluidToAirWPerK, Tuning.FluidToAirWPerK);
    const double HpadAir = FMath::Max(ThermalConstants::MinPadToAirWPerK, Tuning.PadToAirWPerK);
    const double SprayCoolScale = (Spray > TourBrakeHardware::WetFilmConstants::DryFastPathEps)
        ? (1.0 + TourBrakeHardware::WetFilmConstants::SprayCoolingMaxBoost * Spray)
        : 1.0;
    const double RawAirDensity = FiniteOr(In.AirDensityKgM3, Defaults::IsaSeaLevelAirDensityKgM3);
    const double DensityCoolScale = (FMath::Abs(RawAirDensity - Defaults::IsaSeaLevelAirDensityKgM3) > 1.0e-9)
        ? FMath::Clamp(RawAirDensity / Defaults::IsaSeaLevelAirDensityKgM3, 0.50, 1.30)
        : 1.0;
    const double Hconv = CoolingConductanceWPerK(Corner, Tuning, Speed, Airflow) * SprayCoolScale * DensityCoolScale;
    const double Hbulk = Hconv * FMath::Max(0.0, Tuning.BulkToAirScale);

    double Ts = Clamp(State.DiscSurfaceC, Tuning.MinC, Tuning.MaxC);
    double Tb = Clamp(State.DiscBulkC, Tuning.MinC, Tuning.MaxC);
    double Tp = Clamp(State.PadC, Tuning.MinC, Tuning.MaxC);
    double Tc = Clamp(State.CaliperC, Tuning.MinC, Tuning.MaxC);
    double Tf = Clamp(State.FluidC, Tuning.MinC, Tuning.MaxC);
    double TotalCooling = 0.0;
    double TotalRadiation = 0.0;

    for (int32 K = 0; K < Substeps; ++K)
    {
        const double TsK = FMath::Max(ThermalConstants::MinKelvinTempK, Ts + TourBrakeHardware::KelvinOffset);
        const double TaK = FMath::Max(ThermalConstants::MinKelvinTempK, Ambient + TourBrakeHardware::KelvinOffset);
        const double Area = Corner.Disc.RadiationAreaM2();
        const double Emis = FMath::Clamp(FiniteOr(Corner.Disc.Emissivity, ThermalConstants::StepDefaultEmissivity), 0.0, 1.0);
        // Linearised radiation conductance around the current surface temperature.
        const double Hrad = Emis * TourBrakeHardware::SigmaWPerM2K4 * Area *
            (TsK * TsK + TaK * TaK) * (TsK + TaK);
        const double Qsurf = Power * FMath::Max(0.0, Tuning.DiscHeatFraction) +
            Ksb * (Tb - Ts) - (Hconv + Hrad) * (Ts - Ambient);
        const double Qbulk = Ksb * (Ts - Tb) + Kpb * (Tp - Tb) - Hbulk * (Tb - Ambient);
        const double Qpad = Power * FMath::Max(0.0, Tuning.PadHeatFraction) +
            Kpb * (Tb - Tp) + Kpc * (Tc - Tp) - HpadAir * (Tp - Ambient);
        const double Qcal = Kpc * (Tp - Tc) + Kcf * (Tf - Tc) - Kca * (Tc - Ambient);
        const double Qfluid = Kcf * (Tc - Tf) - Kfa * (Tf - Ambient);
        const double NextTs = Ts + H * Qsurf / CS;
        const double NextTb = Tb + H * Qbulk / CB;
        const double NextTp = Tp + H * Qpad / CP;
        const double NextTc = Tc + H * Qcal / CC;
        const double NextTf = Tf + H * Qfluid / CF;
        Ts = Clamp(NextTs, Tuning.MinC, Tuning.MaxC);
        Tb = Clamp(NextTb, Tuning.MinC, Tuning.MaxC);
        Tp = Clamp(NextTp, Tuning.MinC, Tuning.MaxC);
        Tc = Clamp(NextTc, Tuning.MinC, Tuning.MaxC);
        Tf = Clamp(NextTf, Tuning.MinC, Tuning.MaxC);
        TotalRadiation += Hrad * FMath::Max(0.0, Ts - Ambient) * H;
        TotalCooling += ((Hconv + Hrad) * FMath::Max(0.0, Ts - Ambient) +
            Hbulk * FMath::Max(0.0, Tb - Ambient) + HpadAir * FMath::Max(0.0, Tp - Ambient) +
            Kca * FMath::Max(0.0, Tc - Ambient) + Kfa * FMath::Max(0.0, Tf - Ambient)) * H;
    }

    State.DiscSurfaceC = Ts;
    State.DiscBulkC = Tb;
    State.PadC = Tp;
    State.CaliperC = Tc;
    State.FluidC = Tf;
    State.LastFrictionPowerW = Power;
    State.LastCoolingPowerW = Dt > 0.0 ? TotalCooling / Dt : 0.0;
    State.LastRadiationPowerW = Dt > 0.0 ? TotalRadiation / Dt : 0.0;
    State.PeakSurfaceC = FMath::Max(State.PeakSurfaceC, Ts);
    State.PeakBulkC = FMath::Max(State.PeakBulkC, Tb);
    State.PeakPadC = FMath::Max(State.PeakPadC, Tp);
    State.PeakFluidC = FMath::Max(State.PeakFluidC, Tf);
    State.AccumulatedHeatJ += Power * Dt;
    State.AccumulatedCoolingJ += TotalCooling;

    State.PadFade = TourBrakeHardware::PadMuScale(Tp, Corner.Pad);
    State.DiscFade = TourBrakeHardware::DiscFadeFactor(Ts, Corner.Disc);
    State.FluidPressureScale = TourBrakeHardware::FluidPressureScale(Tf, Fluid);
    State.CombinedFade = FMath::Clamp(State.PadFade * State.DiscFade, ThermalConstants::MinCombinedFade, 1.0);
    State.bPadFadeWarning = State.PadFade < 1.0 - FMath::Clamp(Tuning.FadeWarnFraction, 0.0, ThermalConstants::MaxFadeWarnFraction);
    State.bFluidWarning = Tf >= Tuning.FluidWarnC || State.FluidPressureScale < ThermalConstants::FluidPressureWarnScale;
    State.bDiscGlow = Ts >= ThermalConstants::DiscGlowThresholdC;
}

FOutput Describe(const FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const TourBrakeHardware::FFluidSpec& Fluid, const FTuning& Tuning)
{
    FOutput O;
    O.DiscSurfaceC = State.DiscSurfaceC;
    O.DiscBulkC = State.DiscBulkC;
    O.PadC = State.PadC;
    O.CaliperC = State.CaliperC;
    O.FluidC = State.FluidC;
    O.PadFade = State.PadFade;
    O.DiscFade = State.DiscFade;
    O.CombinedFade = State.CombinedFade;
    O.FluidPressureScale = State.FluidPressureScale;
    O.CoolingPowerW = State.LastCoolingPowerW;
    O.RadiationPowerW = State.LastRadiationPowerW;
    O.bPadFadeWarning = State.bPadFadeWarning ||
        State.PadFade < 1.0 - FMath::Clamp(Tuning.FadeWarnFraction, 0.0, ThermalConstants::MaxFadeWarnFraction);
    O.bFluidWarning = State.bFluidWarning || State.FluidC >= Tuning.FluidWarnC ||
        State.FluidPressureScale < ThermalConstants::FluidPressureWarnScale;
    O.bDiscGlow = State.bDiscGlow || State.DiscSurfaceC >= ThermalConstants::DiscGlowThresholdC;
    (void)Corner;
    (void)Fluid;
    return O;
}

double CooldownSecondsEstimate(const FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const FTuning& Tuning, double SpeedMps, double TargetPadC)
{
    const double Target = FMath::Max(Tuning.AmbientC + ThermalConstants::CooldownAmbientMarginC,
        FiniteOr(TargetPadC, ThermalConstants::FallbackCooldownTargetC));
    if (!(State.PadC > Target)) return 0.0;
    // Lumped estimate using the pad temperature and the disc bulk as the sink.
    const double Hconv = CoolingConductanceWPerK(Corner, Tuning, SpeedMps, 1.0);
    const double CP = FMath::Max(ThermalConstants::MinPadHeatCapacityJPerK, Corner.Pad.PadHeatCapacityJPerK());
    const double CB = FMath::Max(ThermalConstants::MinDiscHeatCapacityJPerK, Corner.Disc.HeatCapacityJPerK());
    const double CoolingRate = Hconv * (State.DiscBulkC - Tuning.AmbientC) /
        FMath::Max(ThermalConstants::MinCooldownTempSpanC, State.PadC - Tuning.AmbientC);
    const double EffH = FMath::Max(ThermalConstants::MinCooldownEffHWPerK,
        CoolingRate + Tuning.PadToCaliperWPerK + Tuning.PadToAirWPerK);
    const double Tau = (CP + CB * ThermalConstants::CooldownBulkSinkShare) / EffH;
    return FMath::Clamp(
        Tau * FMath::Loge(FMath::Max(ThermalConstants::MinCooldownLogRatio,
            (State.PadC - Tuning.AmbientC) / FMath::Max(ThermalConstants::MinCooldownTargetSpanC, Target - Tuning.AmbientC))),
        0.0, ThermalConstants::MaxCooldownEstimateS);
}
}
