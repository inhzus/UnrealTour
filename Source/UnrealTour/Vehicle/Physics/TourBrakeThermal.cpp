#include "TourBrakeThermal.h"

namespace TourBrakeThermal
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
}

FTuning FTuning::GT3Sprint()
{
    FTuning T;
    T.SurfaceMassShare = .22;
    T.DiscToAirBaseWPerK = 12.;
    T.DiscToAirSpeedWPerKPerMps = 1.90;
    T.BulkToAirScale = .28;
    T.PadToAirWPerK = 9.;
    T.SurfaceToBulkWPerK = 3000.;
    T.PadToBulkWPerK = 350.;
    T.PadToCaliperWPerK = 14.;
    T.CaliperToAirWPerK = 12.;
    T.CaliperToFluidWPerK = 75.;
    T.FluidToAirWPerK = 3.;
    T.DiscHeatFraction = .92;
    T.PadHeatFraction = .08;
    T.AmbientC = 35.;
    T.InitialC = 40.;
    T.MinC = -20.;
    T.MaxC = 1450.;
    T.FluidWarnC = 220.;
    T.FadeWarnFraction = .15;
    T.PadFadeStartC = 560.;
    T.PadFadeEndC = 780.;
    T.PadMinFade = .45;
    T.DiscFadeStartC = 800.;
    T.AirflowDuctFactor = 1.15;
    return T;
}

FTuning FTuning::RoadCarbonCeramic()
{
    FTuning T;
    T.SurfaceMassShare = .20;
    T.DiscToAirBaseWPerK = 8.;
    T.DiscToAirSpeedWPerKPerMps = 1.10;
    T.BulkToAirScale = .20;
    T.SurfaceToBulkWPerK = 2000.;
    T.PadToBulkWPerK = 240.;
    T.PadToCaliperWPerK = 16.;
    T.CaliperToFluidWPerK = 110.;
    T.AmbientC = 35.;
    T.InitialC = 40.;
    T.FluidWarnC = 145.;
    T.PadFadeStartC = 460.;
    T.PadFadeEndC = 640.;
    T.PadMinFade = .40;
    T.DiscFadeStartC = 700.;
    T.AirflowDuctFactor = .95;
    return T;
}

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
    const double Duct = FMath::Clamp(FiniteOr(Corner.DuctEfficiency, 1.), .3, 1.8);
    T.AirflowDuctFactor = FMath::Clamp(Base.AirflowDuctFactor * Duct * (bFront ? 1. : .88), .2, 3.);
    return T;
}

double CoolingConductanceWPerK(const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const FTuning& Tuning, double SpeedMps, double AirflowFactor)
{
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Air = FMath::Clamp(FiniteOr(AirflowFactor, 1.), .2, 2.5);
    const double Duct = FMath::Clamp(FiniteOr(Tuning.AirflowDuctFactor, 1.), .2, 3.);
    return FMath::Max(1., (FMath::Max(0., Tuning.DiscToAirBaseWPerK) +
        FMath::Max(0., Tuning.DiscToAirSpeedWPerKPerMps) * FMath::Sqrt(V)) * Air * Duct);
}

double RadiationPowerW(const TourBrakeHardware::FDiscSpec& Disc, double SurfaceC, double AmbientC)
{
    const double Ts = FMath::Clamp(FiniteOr(SurfaceC, 40.), -100., 2000.) + TourBrakeHardware::KelvinOffset;
    const double Ta = FMath::Clamp(FiniteOr(AmbientC, 35.), -100., 2000.) + TourBrakeHardware::KelvinOffset;
    const double Area = Disc.RadiationAreaM2();
    const double Emis = FMath::Clamp(FiniteOr(Disc.Emissivity, .85), 0., 1.);
    const double Power = Emis * TourBrakeHardware::SigmaWPerM2K4 * Area *
        (Ts * Ts * Ts * Ts - Ta * Ta * Ta * Ta);
    return FMath::Max(0., FMath::IsFinite(Power) ? Power : 0.);
}

void StepCorner(FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const TourBrakeHardware::FFluidSpec& Fluid, const FTuning& Tuning, const FInput& In)
{
    if (!State.bInitialized) ResetState(State, Tuning);
    if (!FMath::IsFinite(In.Dt) || !(In.Dt > 0.)) return;

    const double Dt = In.Dt;
    const int32 Substeps = FMath::Clamp(FMath::CeilToInt32(Dt / (1. / 240.) - 1.e-9), 1, 32);
    const double H = Dt / double(Substeps);
    const double Power = FMath::Max(0., FiniteOr(In.FrictionPowerW, 0.));
    const double Speed = FMath::Max(0., FiniteOr(In.SpeedMps, 0.));
    const double Airflow = FMath::Clamp(FiniteOr(In.AirflowFactor, 1.), .2, 2.5);
    const double Spray = FMath::Clamp(FiniteOr(In.WaterSprayFactor, 0.), 0., 1.);
    const double Ambient = (FMath::IsFinite(In.AmbientTempC) && In.AmbientTempC > -500.)
        ? FMath::Clamp(In.AmbientTempC, Tuning.MinC, Tuning.MaxC)
        : Tuning.AmbientC;
    const double DiscCapacity = FMath::Max(1000., Corner.Disc.HeatCapacityJPerK());
    const double Share = FMath::Clamp(FiniteOr(Tuning.SurfaceMassShare, .22), .05, .6);
    const double CS = DiscCapacity * Share;
    const double CB = DiscCapacity * (1. - Share);
    const double CP = FMath::Max(150., Corner.Pad.PadHeatCapacityJPerK());
    const double CC = FMath::Max(600., double(Corner.Caliper.Pistons) * 550. + 1200.);
    const double CF = FMath::Max(200., Fluid.HeatCapacityJPerK());
    const double Ksb = FMath::Max(50., Tuning.SurfaceToBulkWPerK);
    const double Kpb = FMath::Max(20., Tuning.PadToBulkWPerK);
    const double Kpc = FMath::Max(2., Tuning.PadToCaliperWPerK);
    const double Kca = FMath::Max(1., Tuning.CaliperToAirWPerK);
    const double Kcf = FMath::Max(10., Tuning.CaliperToFluidWPerK);
    const double Kfa = FMath::Max(.5, Tuning.FluidToAirWPerK);
    const double HpadAir = FMath::Max(1., Tuning.PadToAirWPerK);
    const double SprayCoolScale = (Spray > 1.e-9)
        ? (1. + TourBrakeHardware::WetFilmConstants::SprayCoolingMaxBoost * Spray)
        : 1.;
    const double Hconv = CoolingConductanceWPerK(Corner, Tuning, Speed, Airflow) * SprayCoolScale;
    const double Hbulk = Hconv * FMath::Max(0., Tuning.BulkToAirScale);

    double Ts = Clamp(State.DiscSurfaceC, Tuning.MinC, Tuning.MaxC);
    double Tb = Clamp(State.DiscBulkC, Tuning.MinC, Tuning.MaxC);
    double Tp = Clamp(State.PadC, Tuning.MinC, Tuning.MaxC);
    double Tc = Clamp(State.CaliperC, Tuning.MinC, Tuning.MaxC);
    double Tf = Clamp(State.FluidC, Tuning.MinC, Tuning.MaxC);
    double TotalCooling = 0.;
    double TotalRadiation = 0.;

    for (int32 K = 0; K < Substeps; ++K)
    {
        const double TsK = FMath::Max(1., Ts + TourBrakeHardware::KelvinOffset);
        const double TaK = FMath::Max(1., Ambient + TourBrakeHardware::KelvinOffset);
        const double Area = Corner.Disc.RadiationAreaM2();
        const double Emis = FMath::Clamp(FiniteOr(Corner.Disc.Emissivity, .86), 0., 1.);
        // Linearised radiation conductance around the current surface temperature.
        const double Hrad = Emis * TourBrakeHardware::SigmaWPerM2K4 * Area *
            (TsK * TsK + TaK * TaK) * (TsK + TaK);
        const double Qsurf = Power * FMath::Max(0., Tuning.DiscHeatFraction) +
            Ksb * (Tb - Ts) - (Hconv + Hrad) * (Ts - Ambient);
        const double Qbulk = Ksb * (Ts - Tb) + Kpb * (Tp - Tb) - Hbulk * (Tb - Ambient);
        const double Qpad = Power * FMath::Max(0., Tuning.PadHeatFraction) +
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
        TotalRadiation += Hrad * FMath::Max(0., Ts - Ambient) * H;
        TotalCooling += ((Hconv + Hrad) * FMath::Max(0., Ts - Ambient) +
            Hbulk * FMath::Max(0., Tb - Ambient) + HpadAir * FMath::Max(0., Tp - Ambient) +
            Kca * FMath::Max(0., Tc - Ambient) + Kfa * FMath::Max(0., Tf - Ambient)) * H;
    }

    State.DiscSurfaceC = Ts;
    State.DiscBulkC = Tb;
    State.PadC = Tp;
    State.CaliperC = Tc;
    State.FluidC = Tf;
    State.LastFrictionPowerW = Power;
    State.LastCoolingPowerW = Dt > 0. ? TotalCooling / Dt : 0.;
    State.LastRadiationPowerW = Dt > 0. ? TotalRadiation / Dt : 0.;
    State.PeakSurfaceC = FMath::Max(State.PeakSurfaceC, Ts);
    State.PeakBulkC = FMath::Max(State.PeakBulkC, Tb);
    State.PeakPadC = FMath::Max(State.PeakPadC, Tp);
    State.PeakFluidC = FMath::Max(State.PeakFluidC, Tf);
    State.AccumulatedHeatJ += Power * Dt;
    State.AccumulatedCoolingJ += TotalCooling;

    State.PadFade = TourBrakeHardware::PadMuScale(Tp, Corner.Pad);
    State.DiscFade = TourBrakeHardware::DiscFadeFactor(Ts, Corner.Disc);
    State.FluidPressureScale = TourBrakeHardware::FluidPressureScale(Tf, Fluid);
    State.CombinedFade = FMath::Clamp(State.PadFade * State.DiscFade, .01, 1.);
    State.bPadFadeWarning = State.PadFade < 1. - FMath::Clamp(Tuning.FadeWarnFraction, 0., .9);
    State.bFluidWarning = Tf >= Tuning.FluidWarnC || State.FluidPressureScale < .98;
    State.bDiscGlow = Ts >= 650.;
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
    O.bPadFadeWarning = State.bPadFadeWarning || State.PadFade < 1. - FMath::Clamp(Tuning.FadeWarnFraction, 0., .9);
    O.bFluidWarning = State.bFluidWarning || State.FluidC >= Tuning.FluidWarnC ||
        State.FluidPressureScale < .98;
    O.bDiscGlow = State.bDiscGlow || State.DiscSurfaceC >= 650.;
    (void)Corner;
    (void)Fluid;
    return O;
}

double CooldownSecondsEstimate(const FState& State, const TourBrakeHardware::FBrakeCornerSpec& Corner,
    const FTuning& Tuning, double SpeedMps, double TargetPadC)
{
    const double Target = FMath::Max(Tuning.AmbientC + 1., FiniteOr(TargetPadC, 80.));
    if (!(State.PadC > Target)) return 0.;
    // Lumped estimate using the pad temperature and the disc bulk as the sink.
    const double Hconv = CoolingConductanceWPerK(Corner, Tuning, SpeedMps, 1.);
    const double CP = FMath::Max(150., Corner.Pad.PadHeatCapacityJPerK());
    const double CB = FMath::Max(1000., Corner.Disc.HeatCapacityJPerK());
    const double Excess = State.PadC - Target;
    const double CoolingRate = Hconv * (State.DiscBulkC - Tuning.AmbientC) / FMath::Max(1., State.PadC - Tuning.AmbientC);
    const double EffH = FMath::Max(.5, CoolingRate + Tuning.PadToCaliperWPerK + Tuning.PadToAirWPerK);
    const double Tau = (CP + CB * .35) / EffH;
    return FMath::Clamp(Tau * FMath::Loge(FMath::Max(1.0001, (State.PadC - Tuning.AmbientC) /
        FMath::Max(.1, Target - Tuning.AmbientC))), 0., 3600.);
}
}
