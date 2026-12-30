#include "UltraDrive.h"
#include "TourAero.h"
#include "TourDrivetrain.h"
#include "TourSurfaceTable.h"
#include "TourWetPhysics.h"
#include <new>

namespace TourUltra
{
namespace
{
// Named SI simulation constants for UltraDrive.cpp (0-ULP bit-exact with calibrated EV & GT3 baselines).
namespace SimConstants
{
    // --- General numerical guards ---
    inline constexpr double TinyEps = 1.e-9;                     // dimensionless, zero-division guard [Tuned]
    inline constexpr double RatioEps = 1.e-6;                    // dimensionless, small ratio/fraction threshold [Tuned]
    inline constexpr double SmallEps = 1.e-4;                    // dimensionless, convergence / hysteresis guard [Tuned]
    inline constexpr double MilliEps = 1.e-3;                    // dimensionless, active pedal/clutch gate [Tuned]
    inline constexpr double MinPedalActive = 0.01;               // dimensionless, gas/brake active threshold [Tuned]
    inline constexpr double MinSpeedFloorMps = 0.01;             // m/s, speed denominator guard in FullDriveN [Tuned]
    inline constexpr double MinSlipDenomMps = 0.1;               // m/s, low-speed slip denominator floor [Tuned]
    inline constexpr double MinDrivetrainEff = 0.1;              // dimensionless, minimum drivetrain efficiency guard [Tuned]
    inline constexpr double RpmPerRadS = 30. / UE_DOUBLE_PI;     // RPM/(rad/s), exact rad/s -> RPM factor [Real]
    inline constexpr double RadSPerRpm = UE_DOUBLE_PI / 30.;     // (rad/s)/RPM, exact RPM -> rad/s factor [Real]
    inline constexpr double HalfRpmFactor = 30.;                 // s/min / 2, exact motor RPM numerator [Real]
    inline constexpr double SecondsPerMin = 60.;                 // s/min, RPM <-> rad/s conversion [Real]
    inline constexpr double CubicRootExp = 1. / 3.;              // dimensionless, inverse cubic slip-shape exponent [Real]

    // --- EV motor, battery & compat aero constants ---
    inline constexpr double MotorRpmTaperStartFrac = 0.97;       // dimensionless, motor redline torque taper onset [Estimated]
    inline constexpr double BatteryLowSocPowerW = 800000.;       // W, battery peak discharge power at 20% SOC [Real/Estimated]
    inline constexpr double BatteryLowSocKnee = 0.20;            // dimensionless, SOC knee for discharge taper [Real/Estimated]
    inline constexpr double BatterySocSpan = 0.70;               // dimensionless, SOC span from 20% to 90% full peak [Real/Estimated]
    inline constexpr double BatteryBoostRecoveryMaxW = 50000.;   // W, max burst energy buffer recharge rate [Estimated]
    inline constexpr double CompatAeroFrontWheelShare = 0.2;     // dimensionless, SU7 compat per-front-wheel aero share (20%) [Real]
    inline constexpr double CompatAeroRearWheelShare = 0.3;      // dimensionless, SU7 compat per-rear-wheel aero share (30%) [Real]
    inline constexpr double EvReverseMaxSpeedMps = 2.5;          // m/s (9 km/h), SU7 EV low-speed reverse engagement ceiling [Tuned]
    inline constexpr double EvReverseTopSpeedMps = 6.0;          // m/s (21.6 km/h), SU7 EV reverse top speed limit [Tuned]
    inline constexpr double EvReverseRollGuardMps = 0.1;         // m/s, forward/reverse roll guard before motor engagement [Tuned]
    inline constexpr double EvVectorScaleMax = 1.6;              // dimensionless, EV rear torque vectoring multiplier cap [Tuned]
    inline constexpr double EvRegenVectorMax = 1.5;              // dimensionless, EV regen torque vectoring multiplier cap [Tuned]
    inline constexpr double EvCompatRegenSocSpan = 0.04;         // dimensionless, SU7 compat full-pack regen taper SOC span [Real]
    inline constexpr double EvCompatRegenHandoffMps = 1.4;       // m/s, SU7 compat low-speed regen fade speed [Real]
    inline constexpr double EvMotorThermalDerateStartC = 55.;    // C, battery thermal derate onset for assists [Estimated]
    inline constexpr double EvMotorThermalDerateSlope = 0.015;   // 1/C, battery thermal derate slope [Estimated]
    inline constexpr double EvLaunchHoldMinPedal = 0.85;         // dimensionless, EV launch hold pedal threshold [Tuned]
    inline constexpr double EvLaunchHoldMinBrake = 0.20;         // dimensionless, EV launch hold brake threshold [Tuned]
    inline constexpr double EvLaunchArmMinGas = 0.9;             // dimensionless, EV launch arm gas threshold [Tuned]
    inline constexpr double EvLaunchArmMaxBrake = 0.05;          // dimensionless, EV launch arm max brake [Tuned]

    // --- Surface, wetness, launch envelope & tire constants ---
    inline constexpr double EnvAmbientUnsetC = -1000.;           // C, sentinel indicating default ambient temp [Tuned]
    inline constexpr double DefaultDrySurfaceTempC = 35.;        // C, nominal dry asphalt surface temp [Real]
    inline constexpr double LegacyWetDepthFullMm = 0.35;         // mm, water depth reaching 1.0 wetness [Estimated]
    inline constexpr double WetFullCompoundRollGain = 0.15;      // dimensionless, full-wet tire rolling drag gain when wet [Estimated]
    inline constexpr double WaterSprayDepthMinMm = 0.05;         // mm, brake water-spray onset depth [Estimated]
    inline constexpr double WaterSprayDepthFullMm = 1.50;        // mm, brake water-spray saturation depth [Estimated]
    inline constexpr double WaterSpraySpeedMinMps = 5.0;         // m/s, brake water-spray speed onset [Estimated]
    inline constexpr double WaterSpraySpeedFullMps = 30.0;       // m/s, brake water-spray speed saturation [Estimated]
    inline constexpr double WetCoolingMaxFactor = 1.35;          // dimensionless, SU7 wet tread convective cooling cap [Estimated]
    inline constexpr double LaunchEnvRoadClampMin = 0.72;        // dimensionless, SU7 launch envelope load-sensitivity floor [Tuned]
    inline constexpr double LaunchEnvRoadClampMax = 1.10;        // dimensionless, SU7 launch envelope load-sensitivity ceiling [Tuned]
    inline constexpr double LaunchEnvThrottleStart = 0.25;       // dimensionless, SU7 launch envelope blend onset [Tuned]
    inline constexpr double LaunchEnvThrottleFull = 0.85;        // dimensionless, SU7 launch envelope full blend [Tuned]
    inline constexpr double LaunchEnvMinScale = 0.15;            // dimensionless, SU7 launch envelope minimum scale floor [Tuned]
    inline constexpr double MinSlideScale = 0.45;                // dimensionless, minimum locked/spinning wheel slide scale [Tuned]
    inline constexpr double MinAlphaPeakRad = 0.02;              // rad (~1.15 deg), MF6.2 peak slip angle floor [Tuned]
    inline constexpr double BrakeDirSmoothSpeedMps = 0.6;        // m/s, zero-crossing brake/rolling direction ramp [Tuned]
    inline constexpr double LatBlendStartQy = 0.02;              // dimensionless, SU7 FrictionEllipse lateral blend onset [Tuned]
    inline constexpr double LatBlendSpanQy = 0.13;               // dimensionless, FrictionEllipse lateral blend span [Tuned]
    inline constexpr double ActiveLatGripMinScale = 0.9;         // dimensionless, active lateral grip multiplier floor [Tuned]
    inline constexpr double ActiveLatGripMaxScale = 1.1;         // dimensionless, active lateral grip multiplier ceiling [Tuned]
    inline constexpr double CompatTrailRhoSqGain = 4.;           // dimensionless, compat pneumatic trail slip decay coeff [Estimated]
    inline constexpr double OverheatWearActiveEps = 1.001;       // dimensionless, threshold enabling WHB overheat wear mult [Tuned]

    // --- Wheel rotational ODE & slip/lock/spin detector constants ---
    inline constexpr double MeasuredSlipMin = -1.5;              // dimensionless, lower clamp on measured wheel slip ratio [Tuned]
    inline constexpr double MeasuredSlipMax = 2.0;               // dimensionless, upper clamp on measured wheel slip ratio [Tuned]
    inline constexpr double SpinControlMaxBrake = 0.05;          // dimensionless, max brake pedal while TC/launch controls spin [Tuned]
    inline constexpr double MinContactGripN = 100.;              // N, minimum grip floor for linearized adhesion damping [Tuned]
    inline constexpr double MinContactSlipDenom = 0.05;          // m/s, minimum slip-rate denominator for adhesion damping [Tuned]
    inline constexpr double BaseMaxOmegaSpeedMult = 2.5;         // dimensionless, wheel speed ceiling multiplier [Tuned]
    inline constexpr double BaseMaxOmegaMarginRadS = 30.;        // rad/s, wheel speed ceiling additive floor [Tuned]
    inline constexpr double MinWheelOdeDenom = 0.1;              // kg*m^2, wheel ODE denominator safety floor [Tuned]
    inline constexpr double LockSpeedMinMps = 1.5;               // m/s, minimum vehicle speed for lockup/slide flags [Tuned]
    inline constexpr double LockSlipThreshold = -0.55;           // dimensionless, braking slip threshold for wheel lockup [Tuned]
    inline constexpr double LockSpinDwellS = 0.02;               // s (20 ms), dwell time latching lock/spin flag [Tuned]
    inline constexpr double SpinSlipThreshold = 0.20;            // dimensionless, drive slip threshold for wheelspin [Tuned]
    inline constexpr double SlideOnsetMinSlip = 0.18;            // dimensionless, minimum slip ratio initiating slide drop [Tuned]
    inline constexpr double SlideFullSlip = 0.60;                // dimensionless, slip ratio reaching full SlideGrip plateau [Tuned]
    inline constexpr double SlideAbsBypassSlip = 0.35;           // dimensionless, deep slip threshold applying slide drop with ABS on [Tuned]
    inline constexpr double SlideSpanMin = 0.05;                 // dimensionless, denominator guard for slide ramp [Tuned]
    inline constexpr double SlideSpinFloor = 0.35;               // dimensionless, minimum slide drop while wheel is spinning [Tuned]
    inline constexpr double SlideMinGripClamp = 0.4;             // dimensionless, absolute lower bound on WheelSlideScale [Tuned]
    inline constexpr double MinTurboOffBoostClamp = 0.5;         // dimensionless, minimum turbo off-boost torque fraction [Real/Estimated]
    inline constexpr double CrankInfinitySlipInit = 1.e9;        // dimensionless, sentinel min-reduction initializer [Tuned]
}

const FEngineTorqueCurve& ResolveEngineTorqueCurve(const FVehicleProfile& Prof)
{
    if (Prof.EngineTorqueCurve.Count > 0) return Prof.EngineTorqueCurve;
    static const FEngineTorqueCurve FallbackV10Curve = FEngineTorqueCurve::HuracanGt3V10();
    static const FEngineTorqueCurve FallbackFlat6Curve = FEngineTorqueCurve::Porsche992Flat6();
    static const FEngineTorqueCurve FallbackAmgCurve = FEngineTorqueCurve::MercedesAmgV8();
    static const FEngineTorqueCurve FallbackBmwCurve = FEngineTorqueCurve::BmwM4TurboI6();
    static const FEngineTorqueCurve FallbackMcLarenCurve = FEngineTorqueCurve::McLaren720STurboV8();
    switch (Prof.VehicleId)
    {
    case ETourVehicleId::Porsche992Gt3R: return FallbackFlat6Curve;
    case ETourVehicleId::MercedesAmgGt3Evo: return FallbackAmgCurve;
    case ETourVehicleId::BmwM4Gt3: return FallbackBmwCurve;
    case ETourVehicleId::McLaren720SGt3: return FallbackMcLarenCurve;
    case ETourVehicleId::HuracanGt3:
    default: return FallbackV10Curve;
    }
}

const FPowertrainCalibration& ResolvePowertrainCalibration(const FVehicleProfile& Prof)
{
    if (Prof.Powertrain.bConfigured) return Prof.Powertrain;
    static const FPowertrainCalibration FallbackHuracan = FPowertrainCalibration::HuracanGt3();
    static const FPowertrainCalibration FallbackPorsche = FPowertrainCalibration::Porsche992Gt3R();
    static const FPowertrainCalibration FallbackAmg = FPowertrainCalibration::MercedesAmgGt3Evo();
    static const FPowertrainCalibration FallbackBmw = FPowertrainCalibration::BmwM4Gt3();
    static const FPowertrainCalibration FallbackMcLaren = FPowertrainCalibration::McLaren720SGt3();
    switch (Prof.VehicleId)
    {
    case ETourVehicleId::Porsche992Gt3R: return FallbackPorsche;
    case ETourVehicleId::MercedesAmgGt3Evo: return FallbackAmg;
    case ETourVehicleId::BmwM4Gt3: return FallbackBmw;
    case ETourVehicleId::McLaren720SGt3: return FallbackMcLaren;
    case ETourVehicleId::HuracanGt3:
    default: return FallbackHuracan;
    }
}
}
double StepTorsionalDriveline(FDrivelineTorsionState& State, double InputAxleTorqueNm,
    double StiffnessNmPerRad, double DampingRatio, double ReducedAxleInertiaKgM2, double Dt)
{
    const double SafeTorque = FMath::IsFinite(InputAxleTorqueNm) ? InputAxleTorqueNm : 0.;
    if (!FMath::IsFinite(Dt) || !(Dt > 0.))
    {
        return SafeTorque;
    }
    const double K = FMath::Max(Gt3DrivelineMinStiffnessNmPerRad,
        FMath::IsFinite(StiffnessNmPerRad) ? StiffnessNmPerRad : Gt3DrivelineMinStiffnessNmPerRad);
    const double Zeta = FMath::Clamp(
        FMath::IsFinite(DampingRatio) ? DampingRatio : Gt3DrivelineNominalDampingRatio,
        Gt3DrivelineMinDampingRatio, 2.0);
    const double Ieq = FMath::Max(Gt3DrivelineMinReducedInertiaKgM2,
        FMath::IsFinite(ReducedAxleInertiaKgM2) ? ReducedAxleInertiaKgM2 : Gt3DrivelineMinReducedInertiaKgM2);
    const double C = 2. * Zeta * FMath::Sqrt(K * Ieq);
    const double CurTwist = FMath::IsFinite(State.TwistRad) ? State.TwistRad : 0.;
    const double CurVel = FMath::IsFinite(State.TwistVelRadS) ? State.TwistVelRadS : 0.;
    // Unconditionally A-stable closed-form backward Euler for 1-DOF overdamped torsional shaft
    // using a Standard Linear Solid (Zener) viscoelastic half-shaft + mount torque split (step overshoot <= 0.9%).
    const double Denom = Ieq + Dt * C + Dt * Dt * K;
    const double NextVel = (Ieq * CurVel + Dt * (SafeTorque - K * CurTwist)) / Denom;
    const double NextTwist = FMath::Clamp(CurTwist + Dt * NextVel,
        -Gt3DrivelineMaxTwistRad, Gt3DrivelineMaxTwistRad);
    State.TwistRad = NextTwist;
    State.TwistVelRadS = NextVel;
    return (1. - Gt3DrivelineDirectElasticShare) * (K * NextTwist)
        + Gt3DrivelineDirectElasticShare * SafeTorque;
}

double ComputeEffectiveWheelInertiaKgM2(const FVehicleProfile& Profile, int32 Corner,
    int32 Gear, double ClutchEngagement, bool bClutchOpenShift,
    double SpinCoupleBlend, bool bReflectedInertiaEnabled,
    double AbsIsolationBlend)
{
    if (!Profile.IsGt3Class() || !bReflectedInertiaEnabled)
    {
        return FSpec::WheelInertiaKgM2;
    }
    const FGt3DrivelineProfile& Drv = FGt3DrivelineTable::Find(Profile.VehicleId);
    const int32 ClampedCorner = FMath::Clamp(Corner, 0, 3);
    if (ClampedCorner < 2)
    {
        return Drv.FrontWheelInertiaKgM2;
    }
    const double BareRearIw = Drv.RearWheelInertiaKgM2;
    if (Gear == 0 || bClutchOpenShift)
    {
        return BareRearIw;
    }
    const double Clutch = FMath::Clamp(FMath::IsFinite(ClutchEngagement) ? ClutchEngagement : 0., 0., 1.);
    const double SpinBlend = FMath::Clamp(FMath::IsFinite(SpinCoupleBlend) ? SpinCoupleBlend : 0., 0., 1.);
    if (Clutch <= 0. || SpinBlend >= 1.)
    {
        return BareRearIw;
    }
    const double GearR = (Gear < 0)
        ? FMath::Max(1., Profile.ReverseRatio)
        : Profile.GearRatios[FMath::Clamp(Gear, 1, 6) - 1];
    const double TotalRatio = FMath::Abs(GearR * Profile.FinalDrive);
    const double Eff = FMath::Clamp(Profile.DrivetrainEfficiency, SimConstants::MinDrivetrainEff, 1.0);
    const double Ie = FMath::Max(0., Profile.EngineInertiaKgM2);
    double ReflectedOneWheel = 0.5 * Eff * Clutch * (1. - SpinBlend) * Ie * TotalRatio * TotalRatio;
    // Physical 2-mass elastic half-shaft high-frequency isolation during active Bosch M5 ABS
    // solenoid cycling (f_ABS ~ 22 Hz >> f_0 ~ 6 Hz half-shaft-vs-flywheel isolation frequency).
    const double IsoBlend = FMath::Clamp(FMath::IsFinite(AbsIsolationBlend) ? AbsIsolationBlend : 0., 0., 1.);
    if (IsoBlend > 0. && ReflectedOneWheel > 0.)
    {
        const double KHalf = 0.5 * FMath::Max(Gt3DrivelineMinStiffnessNmPerRad, Drv.TorsionalStiffnessNmPerRad);
        const double OmegaAbs = UE_DOUBLE_TWO_PI * Gt3DrivelineAbsIsoFreqHz;
        const double Transmissibility = KHalf / (KHalf + OmegaAbs * OmegaAbs * ReflectedOneWheel);
        ReflectedOneWheel *= FMath::Lerp(1., Transmissibility, IsoBlend);
    }
    return BareRearIw + ReflectedOneWheel;
}

void FFuelStintState::RecomputeMassAndCg(const FVehicleProfile& Profile)
{
    if (!bEnabled || !Profile.IsGt3Class())
    {
        EffectiveMassKg = Profile.MassKg;
        EffectiveCgFromFrontM = Profile.CgFromFrontAxleM;
        EffectiveCgHeightM = Profile.CgHeightM;
        InertiaScaleRatio = 1.;
        return;
    }
    const FGt3FuelTankProfile& Tank = FGt3FuelTankTable::Find(Profile.VehicleId);
    const double DryMassKg = FMath::Max(FuelMinEffectiveMassKg, FMath::IsFinite(Profile.MassKg) ? Profile.MassKg : FuelMinEffectiveMassKg);
    const double MaxFuelKg = FMath::Clamp(Tank.TankCapacityKg, 0., FuelMaxTankCapacityKg);
    const double SafeFuelKg = FMath::Clamp(FMath::IsFinite(FuelKg) ? FuelKg : 0., 0., MaxFuelKg);
    FuelKg = SafeFuelKg;
    EffectiveMassKg = DryMassKg + SafeFuelKg;
    EffectiveCgFromFrontM = (DryMassKg * Profile.CgFromFrontAxleM + SafeFuelKg * Tank.TankXFromFrontM) / EffectiveMassKg;
    EffectiveCgHeightM = (DryMassKg * Profile.CgHeightM + SafeFuelKg * Tank.TankZM) / EffectiveMassKg;
    InertiaScaleRatio = EffectiveMassKg / DryMassKg;
}

void FFuelStintState::Configure(const FVehicleProfile& Profile, double InFuelKg, bool bInConsumeFuel)
{
    if (!Profile.IsGt3Class())
    {
        Reset(Profile);
        return;
    }
    const FGt3FuelTankProfile& Tank = FGt3FuelTankTable::Find(Profile.VehicleId);
    const double MaxFuelKg = FMath::Clamp(Tank.TankCapacityKg, 0., FuelMaxTankCapacityKg);
    const double SafeFuelKg = FMath::Clamp(FMath::IsFinite(InFuelKg) ? InFuelKg : 0., 0., MaxFuelKg);
    bEnabled = true;
    bConsumeFuel = bInConsumeFuel;
    FuelKg = SafeFuelKg;
    InitialFuelKg = SafeFuelKg;
    FuelBurnedKg = 0.;
    LastBurnRateKgPerS = 0.;
    RecomputeMassAndCg(Profile);
}

void FFuelStintState::StepBurn(const FVehicleProfile& Profile, double CombustionTorqueNm, double EngineRpm, double Dt)
{
    if (!bEnabled || !Profile.IsGt3Class() || !FMath::IsFinite(Dt) || !(Dt > 0.))
    {
        return;
    }
    const FGt3FuelTankProfile& Tank = FGt3FuelTankTable::Find(Profile.VehicleId);
    if (bConsumeFuel && FuelKg > 0. && FMath::IsFinite(EngineRpm) && EngineRpm > 0.)
    {
        const double OmegaRadS = EngineRpm * (UE_DOUBLE_TWO_PI / SimConstants::SecondsPerMin);
        const double SafeCombNm = FMath::Max(0., FMath::IsFinite(CombustionTorqueNm) ? CombustionTorqueNm : 0.);
        const double ShaftPowerW = SafeCombNm * OmegaRadS;
        const double BurnRateKgPerS = FMath::Max(Tank.IdleFuelRateKgPerS,
            ShaftPowerW * Tank.BsfcGPerKwh * FuelBsfcGPerKwhToKgPerJ);
        const double DeltaFuelKg = FMath::Min(FuelKg, BurnRateKgPerS * Dt);
        FuelKg = FMath::Max(0., FuelKg - DeltaFuelKg);
        FuelBurnedKg += DeltaFuelKg;
        LastBurnRateKgPerS = DeltaFuelKg / Dt;
    }
    else
    {
        LastBurnRateKgPerS = 0.;
    }
    RecomputeMassAndCg(Profile);
}

double FMotor::Rpm(double TreadMps) const
{
    return FMath::Abs(TreadMps)*Ratio*SimConstants::HalfRpmFactor/(UE_DOUBLE_PI*FSpec::Radius);
}

double FMotor::TorqueNm(double RpmValue) const
{
    const double Speed=FMath::Abs(RpmValue);
    const double Taper=1.-FMath::SmoothStep(SimConstants::MotorRpmTaperStartFrac*MaxRpm,MaxRpm,Speed);
    // Bound shaft output beyond the torque/power intersection. A finite
    // voltage/current envelope is approximated here, not an OEM motor map.
    const double Omega=Speed*UE_DOUBLE_PI/SimConstants::HalfRpmFactor;
    const double AboveBase=FMath::Max(0.,Omega*StallNm/PeakW-1.);
    const double AvailableW=PeakW/(1.+FSpec::PowerFalloff*AboveBase);
    return Taper*FMath::Min(StallNm,AvailableW/FMath::Max(1.,Omega));
}

double FBattery::AvailableW(double Dt) const
{
    const double Peak=FMath::Lerp(SimConstants::BatteryLowSocPowerW,FSpec::PeakW,
        FMath::Clamp((Soc-SimConstants::BatteryLowSocKnee)/SimConstants::BatterySocSpan,0.,1.))
        * FMath::Clamp(Soc/SimConstants::BatteryLowSocKnee,0.,1.);
    return FMath::Min3(Peak,FSpec::RatedW+BoostJ/Dt,Soc*FSpec::UsableJ/Dt);
}

void FBattery::Advance(double DCWatts,double Dt)
{
    Soc=FMath::Clamp(Soc-DCWatts*Dt/FSpec::UsableJ,0.,1.);
    // Provisional overload integral. Recovery is deliberately slower than discharge.
    BoostJ=FMath::Clamp(BoostJ+FMath::Min(SimConstants::BatteryBoostRecoveryMaxW,FSpec::RatedW-DCWatts)*Dt,0.,FSpec::BurstJ);
}

double Grip(double LoadN,bool Asphalt)
{
    return TourTire::GripAtLoad(LoadN,Asphalt?TourTire::ESurface::DryAsphalt:TourTire::ESurface::Grass,
        0.,TourTire::FParams{});
}

// Stage 6: delegate to the canonical aero module with the calibrated
// Production map (sensitivities off), bit-identical to the scalar curves.
double Drag(double SpeedMps)
{
    static const TourAero::FAeroMap Map = TourAero::FAeroMap::Production();
    return TourAero::DragAtSpeed(SpeedMps, Map);
}
double Downforce(double SpeedMps)
{
    static const TourAero::FAeroMap Map = TourAero::FAeroMap::Production();
    return TourAero::DownforceAtSpeed(SpeedMps, Map);
}

double ComputeGravelPlowDragN(double GravelFrac, double LoadN, double WheelSpeedMps,
    double SlipAngleRad, double WheelSlipRatio)
{
    const double G = FMath::Clamp(FMath::IsFinite(GravelFrac) ? GravelFrac : 0., 0., 1.);
    if (G <= SimConstants::RatioEps || !FMath::IsFinite(LoadN) || LoadN <= 0. || !FMath::IsFinite(WheelSpeedMps))
    {
        return 0.;
    }
    const double Dir = FMath::Clamp(WheelSpeedMps / GravelPlowDirSmoothMps, -1., 1.);
    if (FMath::Abs(Dir) <= SimConstants::TinyEps)
    {
        return 0.;
    }
    const double AbsV = FMath::Abs(WheelSpeedMps);
    const double SpeedBlend = FMath::SmoothStep(GravelPlowRampStartMps, GravelPlowRampFullMps, AbsV);
    const double BaseCoeff = FMath::Lerp(GravelPlowLowSpeedCoeff, GravelPlowHighSpeedCoeff, SpeedBlend);
    const double Alpha = FMath::IsFinite(SlipAngleRad) ? FMath::Clamp(SlipAngleRad, -UE_DOUBLE_HALF_PI, UE_DOUBLE_HALF_PI) : 0.;
    const double SinA = FMath::Sin(Alpha);
    const double YawScale = 1. + GravelPlowYawFactor * SinA * SinA;
    const double PosSpin = FMath::IsFinite(WheelSlipRatio) ? FMath::Max(0., WheelSlipRatio) : 0.;
    const double DigScale = 1. + GravelPlowSpinDigGain * FMath::SmoothStep(GravelPlowSpinDigOnset, GravelPlowSpinDigFull, PosSpin);
    return G * Dir * BaseCoeff * YawScale * DigScale * LoadN;
}

double SlipShape(double R)
{
    return TourTire::SlipShape(R,TourTire::FParams{});
}

double LongitudinalLimit(double Qy)
{
    const double S=SlipShape(FMath::Abs(Qy));
    return FMath::Sqrt(FMath::Max(0.,1.-S*S));
}

void CombinedForces(double GripN,double Qy,double FxRequest,
    double& Qx,double& Fx,double& Fy,double& G)
{
    TourTire::CombinedForcesRequest(GripN,Qy,FxRequest,Qx,Fx,Fy,G,TourTire::FParams{});
}

double FullDriveN(double V,double AvailableDCWatts)
{
    const double Shaft=FrontMotor.Ratio*FrontMotor.TorqueNm(FrontMotor.Rpm(V))
        + 2.*RearMotor.Ratio*RearMotor.TorqueNm(RearMotor.Rpm(V));
    const double Electrical=FMath::Max(0.,AvailableDCWatts-FSpec::AuxW)*FSpec::InverterMotorEfficiency;
    return FSpec::GearEfficiency*FMath::Min(Shaft/FSpec::Radius,Electrical/FMath::Max(SimConstants::MinSpeedFloorMps,FMath::Abs(V)));
}

FOutput Step(const FContact (&C)[4],double SpeedMps,double Pedal,double Brake,FBattery& Pack,double Dt)
{
    return Step(C,SpeedMps,Pedal,Brake,Pack,nullptr,Dt);
}

FOutput Step(const FContact (&C)[4],double SpeedMps,double Pedal,double Brake,FBattery& Pack,
             FVehicleState* Vehicle,double Dt)
{
    FOutput Out;
    if (!(Dt>0.)) return Out;
    // The 6-argument/stateless path preserves the calibrated steady-state
    // forces exactly (compat rollback). Persistent FVehicleState enables the
    // active overhaul modes (FrictionEllipse + longitudinal transient, BrakeV2,
    // GT aero, assists, surface/kerb physics) and -TourPhysicsCompat restores
    // the same compat profile for gameplay rollback.
    // Only construct the compatibility fallback state when the caller did not
    // supply a persistent vehicle state. Production always passes &Vehicle, so
    // this removes a full ~kilobyte ResetCompat (tire/brake init) from every
    // inner substep while keeping the stateless 6-argument path identical.
    alignas(FVehicleState) unsigned char LocalStorage[sizeof(FVehicleState)];
    FVehicleState* LocalPtr=nullptr;
    if (!Vehicle)
    {
        LocalPtr=new (LocalStorage) FVehicleState();
        LocalPtr->ResetCompat();
    }
    FVehicleState& VS=Vehicle ? *Vehicle : *LocalPtr;
    const TourTire::FParams& TP=VS.Params;
    const FVehicleProfile& Prof=VS.Profile;
    const bool bGT3=Prof.bGT3();
    const double WheelRadius=Prof.WheelRadiusM;
    const double RearWheelRadius=Prof.WheelRadiusForCorner(2);
    // Active GT aero map (level reference equals the calibrated drag/downforce
    // curves exactly; pitch/ride-height/roll/yaw sensitivities are enabled).
    if (bGT3)
    {
        // Fixed-wing GT3 race aero: per-vehicle + circuit trim aero map & coupled brake duct drag dispatch (no airbrake).
        const TourAero::FAeroMap GT3Map=TourAero::FAeroMap::ForVehicle(Prof,VS.AeroTrimPackage,VS.BrakeDuctOpening);
        TourAero::FAeroState AS;
        AS.SpeedMps=(!VS.bPhysicsCompat && FMath::IsFinite(VS.AeroAirSpeedOverrideMps) && VS.AeroAirSpeedOverrideMps>=0.)
            ? VS.AeroAirSpeedOverrideMps
            : SpeedMps;
        AS.RideHeightFrontM=VS.AeroRideHeightFrontM;
        AS.RideHeightRearM=VS.AeroRideHeightRearM;
        AS.PitchRad=VS.AeroPitchRad;
        AS.RollRad=VS.AeroRollRad;
        AS.YawRad=VS.AeroYawRad;
        AS.YawRateRadS=VS.AssistYawRateRad;
        AS.DraftFactor=VS.AeroDraft;
        AS.CoolantTempC=VS.AeroCoolantTempC;
        if (!VS.bPhysicsCompat && FMath::IsFinite(VS.AeroAirDensityKgM3)
            && VS.AeroAirDensityKgM3 > 0. && VS.AeroAirDensityKgM3 != FSpec::AirDensity)
        {
            AS.AirDensityOverrideKgM3=VS.AeroAirDensityKgM3;
        }
        if (!VS.bPhysicsCompat && VS.DamageState.IsActive())
        {
            AS.DamageFrontDownforceScale=VS.DamageState.FrontDownforceScale();
            AS.DamageRearDownforceScale=VS.DamageState.RearDownforceScale();
            AS.DamageDragScale=VS.DamageState.AeroDragScale();
        }
        const TourAero::FAeroOutput Aero=TourAero::Evaluate(AS,GT3Map);
        Out.DragN=Aero.DragN;
        Out.DownN=Aero.DownforceN;
        Out.AeroWheelDownN[0]=Aero.FrontLeftDownN;
        Out.AeroWheelDownN[1]=Aero.FrontRightDownN;
        Out.AeroWheelDownN[2]=Aero.RearLeftDownN;
        Out.AeroWheelDownN[3]=Aero.RearRightDownN;
        Out.AeroSideN=Aero.SideForceN;
        Out.AeroYawMomentNm=Aero.YawMomentNm;
        Out.AeroCopFromFrontM=Aero.CopFromFrontM;
    }
    else if (VS.bBrakePackage)
    {
        TourBrakeAero::FAeroBrakeInput AB;
        AB.SpeedMps=SpeedMps;
        AB.BrakePedal=FMath::Clamp(Brake,0.,1.);
        AB.PitchRad=VS.AeroPitchRad;
        AB.RollRad=VS.AeroRollRad;
        AB.YawRad=VS.AeroYawRad;
        AB.RideHeightFrontM=VS.AeroRideHeightFrontM;
        AB.RideHeightRearM=VS.AeroRideHeightRearM;
        AB.CoolantTempC=VS.AeroCoolantTempC;
        AB.DraftFactor=VS.AeroDraft;
        AB.Dt=Dt;
        const TourBrakeAero::FAeroBrakeOutput Aero=TourBrakeAero::Step(VS.AeroBrakeState,VS.AeroBrakeSpec,AB);
        Out.DragN=Aero.DragN;
        Out.DownN=Aero.DownforceN;
        for (int32 I=0; I<4; ++I) Out.AeroWheelDownN[I]=Aero.WheelDownN[I];
        Out.AeroSideN=Aero.SideForceN;
        Out.AeroYawMomentNm=Aero.YawMomentNm;
        Out.AeroCopFromFrontM=Aero.CopFromFrontM;
        Out.AeroBrakeDeploy=Aero.Deploy;
        Out.AeroBrakeExtraDownN=Aero.ExtraDownN;
        Out.AeroBrakeExtraDragN=Aero.ExtraDragN;
        if (!VS.bPhysicsCompat && VS.DamageState.IsActive())
        {
            const double FrontDfScale=VS.DamageState.FrontDownforceScale();
            const double RearDfScale=VS.DamageState.RearDownforceScale();
            const double DragScale=VS.DamageState.AeroDragScale();
            Out.AeroWheelDownN[0]*=FrontDfScale;
            Out.AeroWheelDownN[1]*=FrontDfScale;
            Out.AeroWheelDownN[2]*=RearDfScale;
            Out.AeroWheelDownN[3]*=RearDfScale;
            Out.DownN=Out.AeroWheelDownN[0]+Out.AeroWheelDownN[1]+Out.AeroWheelDownN[2]+Out.AeroWheelDownN[3];
            Out.DragN*=DragScale;
        }
    }
    else if (VS.bAeroGT)
    {
        static const TourAero::FAeroMap GTMap=[]()
        {
            TourAero::FAeroMap M=TourAero::FAeroMap::GTRoadCar();
            // Cooling drag is disabled in the calibrated model because the
            // base CdA already includes nominal cooling; the duct map remains
            // available to the module/telemetry.
            M.CoolingDragCdA=0.;
            return M;
        }();
        TourAero::FAeroState AS;
        AS.SpeedMps=SpeedMps;
        AS.RideHeightFrontM=VS.AeroRideHeightFrontM;
        AS.RideHeightRearM=VS.AeroRideHeightRearM;
        AS.PitchRad=VS.AeroPitchRad;
        AS.RollRad=VS.AeroRollRad;
        AS.YawRad=VS.AeroYawRad;
        AS.YawRateRadS=VS.AssistYawRateRad;
        AS.DraftFactor=VS.AeroDraft;
        AS.CoolantTempC=VS.AeroCoolantTempC;
        if (!VS.bPhysicsCompat && VS.DamageState.IsActive())
        {
            AS.DamageFrontDownforceScale=VS.DamageState.FrontDownforceScale();
            AS.DamageRearDownforceScale=VS.DamageState.RearDownforceScale();
            AS.DamageDragScale=VS.DamageState.AeroDragScale();
        }
        const TourAero::FAeroOutput Aero=TourAero::Evaluate(AS,GTMap);
        Out.DragN=Aero.DragN;
        Out.DownN=Aero.DownforceN;
        Out.AeroWheelDownN[0]=Aero.FrontLeftDownN;
        Out.AeroWheelDownN[1]=Aero.FrontRightDownN;
        Out.AeroWheelDownN[2]=Aero.RearLeftDownN;
        Out.AeroWheelDownN[3]=Aero.RearRightDownN;
        Out.AeroSideN=Aero.SideForceN;
        Out.AeroYawMomentNm=Aero.YawMomentNm;
        Out.AeroCopFromFrontM=Aero.CopFromFrontM;
    }
    else
    {
        Out.DragN=Drag(SpeedMps);
        Out.DownN=Downforce(SpeedMps);
        Out.AeroWheelDownN[0]=SimConstants::CompatAeroFrontWheelShare*Out.DownN;
        Out.AeroWheelDownN[1]=SimConstants::CompatAeroFrontWheelShare*Out.DownN;
        Out.AeroWheelDownN[2]=SimConstants::CompatAeroRearWheelShare*Out.DownN;
        Out.AeroWheelDownN[3]=SimConstants::CompatAeroRearWheelShare*Out.DownN;
        Out.AeroSideN=0.;
        Out.AeroYawMomentNm=0.;
        Out.AeroCopFromFrontM=Constants::DefaultAeroCopFromFrontM;
    }
    Out.LimitW=Pack.AvailableW(Dt);
    const double Aux=FMath::Min(FSpec::AuxW,Out.LimitW);
    const double WheelBudget=(Out.LimitW-Aux)*FSpec::InverterMotorEfficiency*FSpec::GearEfficiency;
    // Progressive pedal with continuous brake-priority ramp [0.04, 0.12] in active
    // mode (aligned with GT3 AnalogDeadzone = 0.04; compat keeps legacy binary Brake > 0).
    // No power requested during a backwards roll until forward torque arrests it near rest.
    const double Stop=FMath::Clamp(Brake,0.,1.);
    const double RawPedal=FMath::Clamp(Pedal,0.,1.);
    const double RawDemand=RawPedal*(PedalProgressLinear+PedalProgressQuadratic*RawPedal);
    const double ThrottleAuth=VS.bPhysicsCompat
        ? (Stop>0. ? 0. : 1.)
        : (1.-FMath::SmoothStep(BrakePriorityStart,BrakePriorityFull,Stop));
    const double Gas=RawPedal*ThrottleAuth;
    Out.BrakeInput=Stop;
    double Demand=Gas*(PedalProgressLinear+PedalProgressQuadratic*Gas);
    // Step 3: initialize/measure wheel rotational state before the brake and
    // assist controllers consume slip. The observer uses the previous
    // substep's integrated omega with the current vehicle speed.
    if (VS.bWheelDynamics)
    {
        for (int32 I=0; I<4; ++I)
        {
            if (VS.bStartHold)
            {
                VS.WheelOmega[I]=0.;
                VS.WheelSlipMeasured[I]=0.;
                VS.WheelDynInitialized[I]=true;
                continue;
            }
            const double CornerRadius=Prof.WheelRadiusForCorner(I);
            if (!VS.WheelDynInitialized[I])
            {
                VS.WheelOmega[I]=FMath::IsFinite(C[I].SpeedMps) ? C[I].SpeedMps/CornerRadius : 0.;
                VS.WheelDynInitialized[I]=true;
            }
            const double Den=FMath::Max(FMath::Abs(C[I].SpeedMps),TP.SlipSpeedFloorMps);
            VS.WheelSlipMeasured[I]=FMath::Clamp((VS.WheelOmega[I]*CornerRadius-C[I].SpeedMps)/
                FMath::Max(SimConstants::MinSlipDenomMps,Den),SimConstants::MeasuredSlipMin,SimConstants::MeasuredSlipMax);
        }
    }
    // Wave 1B: Resolve per-wheel wetness, standing-water depth, rubber density & paint fraction.
    // Consumes lock-free SampleFast() output bridged from TourContactSim when active, else falls back
    // to per-wheel FContact inputs. Strictly short-circuits (0 ops) on dry tracks for bit-identity.
    double WheelWetness[4]={0.,0.,0.,0.};
    double WheelWaterDepthMm[4]={0.,0.,0.,0.};
    double WheelRubberDensity[4]={0.,0.,0.,0.};
    double WheelPaintFrac[4]={0.,0.,0.,0.};
    double WheelHydroFactor[4]={0.,0.,0.,0.};
    double WheelHydroGripScale[4]={1.,1.,1.,1.};
    double WheelHydroTrailScale[4]={1.,1.,1.,1.};
    bool bWheelWetActive[4]={false,false,false,false};
    const bool bHasLiveEnv=VS.BrakeSurfaceState.bLiveEnvValid;
    const double EnvWaterTempC=bHasLiveEnv
        ? VS.BrakeSurfaceState.LiveWaterTempC
        : (TP.AmbientC-TourTireMF62::Constants::DefaultWaterTempOffsetC);
    const double EnvDryRoadTempC=bHasLiveEnv
        ? VS.BrakeSurfaceState.LiveDryRoadTempC
        : TourTire::DefaultDryRoadTempC;
    const double EnvAmbientTempC=bHasLiveEnv
        ? VS.BrakeSurfaceState.LiveAmbientTempC
        : ((bGT3 && !VS.bPhysicsCompat) ? VS.TrackAmbientTempC : SimConstants::EnvAmbientUnsetC);
    VS.BrakeSurfaceState.bLiveEnvValid=false;
    for (int32 I=0; I<4; ++I)
    {
        const TourBrakeSurface::FSubstepWetContact& LiveW=VS.BrakeSurfaceState.LiveSubstepWet[I];
        if (LiveW.bValid)
        {
            WheelWetness[I]=FMath::Clamp(LiveW.SurfaceWetness,0.,1.);
            WheelWaterDepthMm[I]=FMath::Max(0.,LiveW.WaterDepthMm);
            WheelRubberDensity[I]=FMath::Clamp(LiveW.RubberDensity,0.,1.);
            WheelPaintFrac[I]=FMath::Clamp(LiveW.PaintFraction,0.,1.);
            VS.BrakeSurfaceState.LastUsedWet[I]=LiveW;
            VS.BrakeSurfaceState.LiveSubstepWet[I].bValid=false;
        }
        else
        {
            VS.BrakeSurfaceState.LastUsedWet[I].bValid=false;
            const double RawDepth=(FMath::IsFinite(C[I].WaterDepthMm) && C[I].WaterDepthMm>0.) ? C[I].WaterDepthMm : 0.;
            const double RawWet=FMath::Clamp(FMath::IsFinite(C[I].Wetness) ? C[I].Wetness : 0.,0.,1.);
            WheelWaterDepthMm[I]=(RawDepth>0.)
                ? RawDepth
                : ((RawWet>SimConstants::RatioEps) ? (TourBrakeSurface::Constants::LegacyFullWetDepthMm*RawWet*RawWet) : 0.);
            WheelWetness[I]=(RawWet>0.)
                ? RawWet
                : ((RawDepth>SimConstants::RatioEps) ? FMath::SmoothStep(0.,SimConstants::LegacyWetDepthFullMm,RawDepth) : 0.);
            WheelRubberDensity[I]=FMath::Clamp(FMath::IsFinite(C[I].RubberDensity) ? C[I].RubberDensity : 0.,0.,1.);
            WheelPaintFrac[I]=FMath::Clamp(FMath::IsFinite(C[I].PaintFraction) ? C[I].PaintFraction : 0.,0.,1.);
        }
        bWheelWetActive[I]=(WheelWetness[I]>SimConstants::RatioEps || WheelWaterDepthMm[I]>SimConstants::RatioEps
            || WheelRubberDensity[I]>SimConstants::RatioEps || WheelPaintFrac[I]>SimConstants::RatioEps);
    }

    // Surface environment is needed by both the brake controller and assists;
    // compute it once per substep (stateful, order unchanged relative to tire
    // thermal/force updates).
    TourBrakeSurface::FEnvironmentOutput SurfOut;
    double BrakeSurfMuScale[4]={1.,1.,1.,1.};
    const bool bUseBrakeSurface=VS.bBrakePackage&&VS.bBrakeSurfaceActive;
    const bool bUseMF62Pre=bGT3 && VS.bUseTireMF62 && !VS.bPhysicsCompat;
    // Physics 1.5 Direction 2: Resolve per-wheel worn wet-tire tread drainage spec
    // (fast-path skips out-of-line call when slick or Wear == 0 => 0 ULP, ~0 ns overhead).
    const bool bGroovedTire=VS.Compound.WetDrainSpec.TreadDepthMm>0.;
    double WheelWearPre[4]={0.,0.,0.,0.};
    TourWetPhysics::FTireWetDrainSpec WornDrainSpec[4];
    for (int32 I=0; I<4; ++I)
    {
        if (bGroovedTire)
        {
            double RawWear=VS.Tire[I].Wear;
            if (bUseMF62Pre)
            {
                const bool bExtWearOverride=FMath::Abs(VS.Tire[I].Wear-VS.LastSyncedWear[I])>SimConstants::SmallEps;
                RawWear=bExtWearOverride ? VS.Tire[I].Wear : VS.Thermal3Zone[I].MeanZoneWear();
            }
            WheelWearPre[I]=FMath::IsFinite(RawWear) ? FMath::Clamp(RawWear,0.,1.) : 0.;
            WornDrainSpec[I]=(WheelWearPre[I]>0.)
                ? TourWetPhysics::ResolveWornDrainSpec(VS.Compound.WetDrainSpec,WheelWearPre[I])
                : VS.Compound.WetDrainSpec;
        }
        else
        {
            WornDrainSpec[I]=VS.Compound.WetDrainSpec;
        }
        VS.EffectiveTreadDepthMm[I]=WornDrainSpec[I].TreadDepthMm;
        Out.EffectiveTreadDepthMm[I]=WornDrainSpec[I].TreadDepthMm;
        Out.Wheel[I].EffectiveTreadDepthMm=WornDrainSpec[I].TreadDepthMm;
    }
    if (bUseBrakeSurface)
    {
        TourBrakeSurface::FStepInput SIn;
        SIn.SpeedMps=SpeedMps;
        SIn.Dt=Dt;
        SIn.SurfaceTempC=bHasLiveEnv ? EnvDryRoadTempC : SimConstants::DefaultDrySurfaceTempC;
        SIn.GradientDeg=(bGT3 && !VS.bPhysicsCompat) ? VS.LiveRoadGradientDeg : 0.;
        SIn.CrossSlopeDeg=(bGT3 && !VS.bPhysicsCompat) ? VS.LiveRoadCrossSlopeDeg : 0.;
        SIn.DrainSpec=VS.Compound.WetDrainSpec;
        TourSurfaceTable::ETourSurfaceId SurfId[4]={
            TourSurfaceTable::ETourSurfaceId::DryAsphalt,
            TourSurfaceTable::ETourSurfaceId::DryAsphalt,
            TourSurfaceTable::ETourSurfaceId::DryAsphalt,
            TourSurfaceTable::ETourSurfaceId::DryAsphalt};
        for (int32 I=0; I<4; ++I)
        {
            SIn.LoadN[I]=C[I].LoadN;
            SIn.WheelSpeedMps[I]=FMath::Abs(C[I].SpeedMps);
            SIn.SlipAngleRad[I]=C[I].SlipAngleRad;
            // BUG-3: feed true measured braking wheel slip (<= 0 while braking) so
            // TourBrakeSurface::Step (|Slip| > 0.35) accumulates flat-spots on ABS-off
            // lockups without false-triggering on acceleration wheelspin or coasting.
            SIn.SlipRatio[I]=(VS.bWheelDynamics && Stop>SimConstants::MilliEps)
                ? FMath::Min(0.,VS.WheelSlipMeasured[I])
                : (Stop>SimConstants::MilliEps ? FMath::Min(0.,VS.Tire[I].RelaxKappa) : 0.);
            SIn.WheelWetness[I]=WheelWetness[I];
            SIn.WheelWaterDepthMm[I]=WheelWaterDepthMm[I];
            SIn.WheelRubberDensity[I]=WheelRubberDensity[I];
            SIn.WheelPaintFraction[I]=WheelPaintFrac[I];
            SIn.WheelWear[I]=WheelWearPre[I];
            SIn.WheelPressureKPa[I]=bUseMF62Pre
                ? (VS.bThermal ? VS.Thermal3Zone[I].PressureKPa : ((I<2) ? VS.TireMF62Front.NominalPressureKPa : VS.TireMF62Rear.NominalPressureKPa))
                : (VS.bThermal ? VS.Tire[I].PressureKPa : VS.Compound.WetDrainSpec.NominalPressureKPa);
            SIn.NominalLoadN[I]=(bGT3 && VS.FrontLoadRefN>1. && VS.RearLoadRefN>1.)
                ? ((I<2) ? VS.FrontLoadRefN : VS.RearLoadRefN)
                : TP.LoadRefN;
            SIn.Wetness=FMath::Max(SIn.Wetness,WheelWetness[I]);
            SurfId[I]=TourSurfaceTable::FromSurfaceKind(C[I].SurfaceKind,C[I].Asphalt);
            SIn.Surface[I]=int32(TourBrakeSurface::FromSurfaceId(SurfId[I]));
        }
        SurfOut=TourBrakeSurface::Step(VS.BrakeSurfaceState,SIn);
        // Physics 1.1 Pillar B: Unified single-source compound surface mu evaluation via
        // TourSurfaceTable (eliminates legacy dry/wet split and cancel-out Spec.MuScale division
        // while keeping dry asphalt exact 1.0 for 0 ULP SU7 EV parity and honoring Rain Wave 1B).
        const double DryMu0=FMath::Max(TourSurfaceTable::Constants::SmallPositiveEps,TP.SurfaceMu[0]);
        for (int32 I=0; I<4; ++I)
        {
            WheelHydroFactor[I]=SurfOut.HydroplaneFactor[I];
            WheelHydroGripScale[I]=SurfOut.HydroplaneGripScale[I];
            WheelHydroTrailScale[I]=SurfOut.HydroplaneTrailScale[I];
            const double SurfRatio=TourSurfaceTable::EvaluateCompoundSurfaceMu(
                SurfId[I],WheelWetness[I],WheelWaterDepthMm[I],
                WheelRubberDensity[I],WheelPaintFrac[I],TP.SurfaceMu)/DryMu0;
            BrakeSurfMuScale[I]=FMath::Clamp(
                SurfRatio*WheelHydroGripScale[I]*SurfOut.WheelDebrisGripScale[I]*SurfOut.FlatspotGripScale[I],
                TourSurfaceTable::Constants::MinBrakeSurfaceMuScale,
                TourSurfaceTable::Constants::MaxBrakeSurfaceMuScale);
        }
    }
    else
    {
        for (int32 I=0; I<4; ++I)
        {
            if (WheelWaterDepthMm[I]>SimConstants::RatioEps && FMath::Abs(C[I].SpeedMps)>SimConstants::MilliEps)
            {
                const double PressKPa=VS.bThermal ? VS.Tire[I].PressureKPa : WornDrainSpec[I].NominalPressureKPa;
                const double NomLoad=(bGT3 && VS.FrontLoadRefN>1. && VS.RearLoadRefN>1.)
                    ? ((I<2) ? VS.FrontLoadRefN : VS.RearLoadRefN)
                    : TP.LoadRefN;
                const double EffLoad=(C[I].LoadN>1.) ? C[I].LoadN : NomLoad;
                const TourWetPhysics::FHydroplaningResult Hydro=TourWetPhysics::EvaluateHydroplaning(
                    FMath::Abs(C[I].SpeedMps),WheelWaterDepthMm[I],PressKPa,EffLoad,NomLoad,WornDrainSpec[I]);
                WheelHydroFactor[I]=Hydro.HydroplaneFactor;
                WheelHydroGripScale[I]=Hydro.GripScale;
                WheelHydroTrailScale[I]=Hydro.AlignTrailScale;
            }
        }
    }
    const auto MixedSurfaceMu=[&](int32 I) -> double
    {
        // [Rationale] Bounds on the footprint mixed-surface friction ratio BlendMu / DomMu
        // (dimensionless, preserves existing Step 3 mixed-patch stability while keeping
        // 50/50 dry+kerb and 100% single-surface patches exact for both SU7 and GT3).
        static constexpr double MixedSurfaceBlendMinScale=.55;
        static constexpr double MixedSurfaceBlendMaxScale=1.15;
        const double FK=FMath::Clamp(C[I].KerbFraction,0.,1.);
        const double FG=FMath::Clamp(C[I].GrassFraction,0.,1.);
        const double FGravExplicit=FMath::Clamp(C[I].GravelFraction,0.,1.);
        const double FOff=FMath::Clamp(C[I].OffTrackFraction,0.,1.);
        const double WetFrac=WheelWetness[I];
        if (FK+FG+FGravExplicit+FOff<=SimConstants::SmallEps && (!bWheelWetActive[I] || bUseBrakeSurface)) return 1.;
        double Scale=1.;
        if (FK+FG+FGravExplicit+FOff>SimConstants::SmallEps)
        {
            // Physics 1.1 Pillar B: Single-source TourSurfaceTable evaluation (zero dual-table fallback).
            const double* CompoundMuPtr=(TP.SurfaceMu[0]>TourSurfaceTable::Constants::SmallPositiveEps)
                ? TP.SurfaceMu
                : nullptr;
            const double DryMu=TourSurfaceTable::EvaluateSurfaceMu(TourSurfaceTable::ETourSurfaceId::DryAsphalt,WetFrac,CompoundMuPtr);
            const double KerbMu=TourSurfaceTable::EvaluateSurfaceMu(TourSurfaceTable::ETourSurfaceId::Kerb,WetFrac,CompoundMuPtr);
            const double GrassMu=TourSurfaceTable::EvaluateSurfaceMu(TourSurfaceTable::ETourSurfaceId::Grass,WetFrac,CompoundMuPtr);
            const double GravelMu=TourSurfaceTable::EvaluateSurfaceMu(TourSurfaceTable::ETourSurfaceId::Gravel,WetFrac,CompoundMuPtr);
            const double PavedMu=TourSurfaceTable::EvaluateSurfaceMu(TourSurfaceTable::ETourSurfaceId::PavedRunoff,WetFrac,CompoundMuPtr);
            // Option B: use explicit GravelFraction (so clean PavedRunoff with Beyond > 0
            // never falsely evaluates FOff - FK - FG as Gravel!), keeping legacy fallback
            // only when SurfaceKind == 4 without explicit GravelFraction.
            const double FGravel=(FGravExplicit>SimConstants::RatioEps)
                ? FGravExplicit
                : (C[I].SurfaceKind==int32(TourTire::ESurface::Gravel) ? FMath::Clamp(FOff-FK-FG,0.,1.) : 0.);
            const double FPaved=(C[I].SurfaceKind==int32(TourTire::ESurface::PavedRunoff))
                ? FMath::Clamp(FOff-FK-FG-FGravel,0.,1.)
                : 0.;
            const double FDry=FMath::Clamp(1.-FK-FG-FGravel-FPaved,0.,1.);
            const double BlendMu=FDry*DryMu+FPaved*PavedMu+FK*KerbMu+FG*GrassMu+FGravel*GravelMu;
            const TourSurfaceTable::ETourSurfaceId DomId=
                TourSurfaceTable::FromSurfaceKind(C[I].SurfaceKind,C[I].Asphalt);
            const double DomMu=TourSurfaceTable::EvaluateSurfaceMu(DomId,WetFrac,CompoundMuPtr);
            Scale=DomMu>TourSurfaceTable::Constants::SmallPositiveEps
                ? FMath::Clamp(BlendMu/DomMu,MixedSurfaceBlendMinScale,MixedSurfaceBlendMaxScale)
                : 1.;
        }
        // Wave 1B: Legacy duplicate ad-hoc hydroplaning REMOVED; non-BrakeSurface callers apply
        // single-source NASA TN D-2056 WheelHydroGripScale and rubber inversion once here.
        if (!bUseBrakeSurface && bWheelWetActive[I])
        {
            Scale*=WheelHydroGripScale[I];
            if (WheelRubberDensity[I]>SimConstants::RatioEps
                && (C[I].SurfaceKind<=1))
            {
                Scale*=TourWetPhysics::RubberLineWetFactor(WheelRubberDensity[I],WheelWaterDepthMm[I]);
            }
        }
        return Scale;
    };
    // Calibrated launch traction envelope (SU7 EV): apply BEFORE computing
    // PreAssistDriveTorqueNm so TC feed-forward sees the actual homologated
    // motor demand rather than the pre-envelope raw peak.
    if (VS.bBrakePackage && VS.LaunchEnvelope.bEnabled && Demand>SimConstants::TinyEps && !bGT3)
    {
        const double FullDriveForce=FullDriveN(SpeedMps,Out.LimitW);
        double OldTraction=0.;
        for (int32 I=0; I<4; ++I)
            OldTraction+=TourBrakeGrip::GripAtLoad(C[I].LoadN,VS.LaunchEnvelope.RoadMu,
                VS.LaunchEnvelope.RoadLoadRefN,VS.LaunchEnvelope.RoadLoadSlope,
                SimConstants::LaunchEnvRoadClampMin,SimConstants::LaunchEnvRoadClampMax)*
                FMath::Clamp(C[I].GripScale,0.,1.);
        if (FullDriveForce>1.&&OldTraction>1.)
        {
            const double ThrottleBlend=FMath::SmoothStep(SimConstants::LaunchEnvThrottleStart,SimConstants::LaunchEnvThrottleFull,double(Gas));
            const double EnvScale=FMath::Clamp(OldTraction*VS.LaunchEnvelope.TractionGain/FullDriveForce,SimConstants::LaunchEnvMinScale,1.);
            Demand*=FMath::Lerp(1.,EnvScale,ThrottleBlend);
        }
    }
    // Pre-assist wheel drive torque demand (before TC/ESC/launch cuts) used by
    // TC feed-forward and wheel rotational dynamics.
    // P1-1: For GT3 ICE vehicles, compute actual per-gear rear-wheel ICE torque
    // request (0.0 on non-driven fronts [0..1]) instead of leaking SU7 Ultra's
    // 5,851 N*m EV motor torque into GT3 TC feed-forward!
    const bool bReverseGear = (VS.Gear == -1);
    if (!bGT3)
    {
        if (VS.bStartHold)
        {
            // Lock forward Drive during standing-start hold and discard any queued shift requests.
            VS.PendingShiftRequest = 0;
            VS.Gear = 1;
            VS.PendingGear = 1;
        }
        else
        {
            // AI 4.3 Wave 1 (P0-02): Allow SU7 EV negative-torque reverse via explicit ShiftRequest (-1/+1)
            // at low speed (< 2.5 m/s). Forward driving (VS.Gear >= 0) remains 100% bit-identical.
            const int32 EvShiftReq = VS.PendingShiftRequest;
            VS.PendingShiftRequest = 0;
            if (EvShiftReq < 0 && FMath::Abs(SpeedMps) < SimConstants::EvReverseMaxSpeedMps)
            {
                VS.Gear = -1;
                VS.PendingGear = -1;
            }
            else if (EvShiftReq > 0 && VS.Gear < 0 && FMath::Abs(SpeedMps) < SimConstants::EvReverseMaxSpeedMps)
            {
                VS.Gear = 1;
                VS.PendingGear = 1;
            }
        }
    }
    const bool bActiveReverseGear = (VS.Gear == -1);
    double PreAssistDriveTorqueNm[4]={0.,0.,0.,0.};
    if (!VS.bStartHold)
    {
        if (bGT3)
        {
            const double GearRatio = (VS.Gear == 0)
                ? 0.
                : (VS.Gear < 0 ? -FMath::Max(1., Prof.ReverseRatio) : Prof.GearRatios[FMath::Clamp(VS.Gear, 1, 6) - 1]);
            const double AbsTotalRatio = FMath::Abs(GearRatio * Prof.FinalDrive);
            if (AbsTotalRatio > SimConstants::RatioEps && Demand > SimConstants::TinyEps && VS.ShiftCutTimer <= 0. && VS.ShiftBlipTimer <= 0.)
            {
                const FEngineTorqueCurve& TorqueCurve = ResolveEngineTorqueCurve(Prof);
                double RawEngineNm = TorqueCurve.Evaluate(VS.EngineRpm);
                if (Prof.bTurbocharged)
                {
                    const double BoostScale = FMath::Lerp(
                        FMath::Clamp(Prof.TurboOffBoostTorqueFrac, SimConstants::MinTurboOffBoostClamp, 1.0), 1.0,
                        FMath::Clamp(VS.TurboBoostNorm, 0.0, 1.0));
                    RawEngineNm *= BoostScale;
                }
                if (Prof.ShiftTuning.FirstGearTorqueLimitNm > 0. && VS.Gear == 1)
                {
                    RawEngineNm = FMath::Min(RawEngineNm, Prof.ShiftTuning.FirstGearTorqueLimitNm);
                }
                const double LimiterAuth = VS.bLimiterActive ? 0. : 1.;
                const double EngineReqNm = FMath::Max(0., RawEngineNm * Demand * LimiterAuth);
                const double RearWheelReqNm = 0.5 * EngineReqNm * AbsTotalRatio * Prof.DrivetrainEfficiency;
                PreAssistDriveTorqueNm[2] = RearWheelReqNm;
                PreAssistDriveTorqueNm[3] = RearWheelReqNm;
            }
        }
        else
        {
            for (int32 I=0; I<4; ++I)
            {
                const TourUltra::FMotor& Motor=I<2 ? FrontMotor : RearMotor;
                const int32 N=I<2 ? 2 : 1;
                const double Rpm=Motor.Rpm(FMath::Abs(C[I].SpeedMps));
                PreAssistDriveTorqueNm[I]=Demand*Motor.TorqueNm(Rpm)*Motor.Ratio*FSpec::GearEfficiency/
                    FMath::Max(1,N);
            }
        }
    }
    TourAssists::FOutput AOut;
    // Stage 7 assists active: subtle GT traction/stability/launch intervention.
    if (VS.bAssists)
    {
        TourAssists::FInput AIn;
        AIn.SpeedMps=FMath::Abs(SpeedMps);
        AIn.SteerRad=VS.AssistSteerRad;
        AIn.YawRateRad=VS.AssistYawRateRad;
        AIn.SideslipRad=VS.AssistSideslipRad;
        AIn.Throttle=VS.bStartHold ? 0. : Gas;
        AIn.Brake=Stop;
        AIn.Dt=Dt;
        for (int32 I=0; I<4; ++I)
        {
            const double Kappa=FMath::IsFinite(VS.Tire[I].RelaxKappa) ?
                FMath::Max(0.,bReverseGear ? -VS.Tire[I].RelaxKappa : VS.Tire[I].RelaxKappa) : 0.;
            const double AlphaNorm=TP.PeakSlipAngle>SimConstants::RatioEps ? C[I].SlipAngleRad/TP.PeakSlipAngle : 0.;
            const double RelaxCombined=FMath::Sqrt(Kappa*Kappa+FMath::Square(AlphaNorm*TP.PeakSlipRatio));
            const double MeasPos=VS.bWheelDynamics
                ? FMath::Max(0.,bReverseGear ? -VS.WheelSlipMeasured[I] : VS.WheelSlipMeasured[I])
                : 0.;
            AIn.WheelSlipRatio[I]=FMath::Max(RelaxCombined,MeasPos);
            AIn.bDrivenWheel[I]=bGT3 ? (I>=2) : true;
            AIn.SurfaceKind[I]=C[I].SurfaceKind>=0 ? C[I].SurfaceKind : (C[I].Asphalt?0:3);
            AIn.WheelSlipRatioMeasured[I]=MeasPos;
            AIn.WheelOmegaRad[I]=VS.bWheelDynamics ? VS.WheelOmega[I] : 0.;
            AIn.WheelDriveTorqueRequestNm[I]=PreAssistDriveTorqueNm[I];
            const double EffMuScale=(bUseBrakeSurface?BrakeSurfMuScale[I]:1.)*MixedSurfaceMu(I);
            AIn.WheelGripN[I]=FMath::Max(1.,C[I].LoadN*TP.SurfaceMu[0]*
                FMath::Clamp(C[I].GripScale,0.,1.)*EffMuScale);
            AIn.WheelBrakeCapacityNm[I]=AIn.WheelGripN[I]*Prof.WheelRadiusForCorner(I);
            AIn.bWheelLocked[I]=VS.bWheelDynamics && VS.WheelLocked[I];
            AIn.bWheelSpinning[I]=VS.bWheelDynamics && VS.WheelSpinning[I];
            AIn.SurfaceMuScale[I]=EffMuScale;
            AIn.WheelWetness[I]=WheelWetness[I];
            AIn.WheelWaterDepthMm[I]=WheelWaterDepthMm[I];
        }
        AIn.Wetness=FMath::Max(FMath::Max(WheelWetness[0],WheelWetness[1]),
            FMath::Max(WheelWetness[2],WheelWetness[3]));
        AIn.LateralAccelMps2=VS.AssistLateralAccelMps2;
        AIn.YawAccelRadS2=VS.AssistYawAccelRadS2;
        AIn.RollRad=VS.AssistRollRad;
        AIn.SteerRateRadS=VS.AssistSteerRateRadS;
        AIn.DownforceN=VS.AssistDownforceN;
        AIn.WheelRadiusM=bGT3 ? RearWheelRadius : WheelRadius;
        AIn.bUseMeasuredWheelSlip=VS.AssistConfig.bUseWheelSlipSensor;
        AIn.bLaunchHold=!VS.bStartHold && (RawPedal>SimConstants::EvLaunchHoldMinPedal&&Stop>SimConstants::EvLaunchHoldMinBrake&&FMath::Abs(SpeedMps)<1.);
        AIn.bLaunchArmed=!VS.bStartHold && ((Gas>SimConstants::EvLaunchArmMinGas&&Stop<SimConstants::EvLaunchArmMaxBrake)||AIn.bLaunchHold)&&FMath::Abs(SpeedMps)<1.;
        AIn.BatterySoc=bGT3 ? 1. : Pack.Soc;
        AIn.MotorThermalScale=bGT3 ? 1. : FMath::Clamp(1.-FMath::Max(0.,VS.RegenState.BatteryTempC-SimConstants::EvMotorThermalDerateStartC)*SimConstants::EvMotorThermalDerateSlope,.5,1.);
        AOut=TourAssists::Step(VS.AssistState,VS.AssistConfig,AIn);
        double MaxCut=0.;
        for (int32 I=0; I<4; ++I)
        {
            MaxCut=FMath::Max(MaxCut,AOut.DriveCut[I]);
            VS.AssistBrakeDeltaNm[I]=AOut.BrakeDeltaNm[I];
            Out.AssistTcCutWheel[I]=AOut.DriveCut[I];
            Out.AssistTargetSlip[I]=AOut.TcTargetSlip[I];
            Out.AssistEscBrakeNm[I]=AOut.BrakeDeltaNm[I];
        }
        Out.AssistTcCut=AOut.TcCut;
        Out.AssistDriveCut=MaxCut;
        Out.AssistEscYawMomentNm=AOut.YawMomentRequestNm;
        Out.AssistLaunchScale=AOut.LaunchScale;
        Out.AssistRegenScale=AOut.RegenScale;
        Out.AssistVectorBias=AOut.VectorBias;
        Out.AssistVectorYawMomentNm=AOut.VectorYawMomentNm;
        Out.AssistPreset=AOut.Preset;
        Out.AssistMode=AOut.Mode;
        Out.AssistLaunchStage=AOut.LaunchStage;
        Out.bAssistEscActive=AOut.bEscActive;
        Out.bAssistTcActive=AOut.bTcActive;
        Out.bAssistLaunchActive=AOut.bLaunchActive;
        VS.AssistRegenScale=FMath::Clamp(AOut.RegenScale,0.,1.);
        Out.AssistTcLevel=VS.AssistConfig.TcLevel;
        Out.AssistEscLevel=VS.AssistConfig.EscLevel;
        Out.AssistVectorLevel=bGT3 ? 0. : VS.AssistConfig.VectorLevel;
        Out.AssistLaunchLevel=VS.AssistConfig.LaunchLevel;
        Out.AssistTc1Level=bGT3 ? VS.AssistConfig.TcLevel : 0.;
        Out.AssistTc2Level=bGT3 ? (VS.AssistConfig.Tc2Level>=0. ? VS.AssistConfig.Tc2Level : VS.AssistConfig.TcLevel) : 0.;
        Out.AssistEtcsLevel=bGT3 ? 0. : VS.AssistConfig.TcLevel;
        Out.bAssistTcIgnitionCutPulse=AOut.bTcIgnitionCutPulse;
        Out.AssistTcIntensity=AOut.TcCutIntensity;
        Out.bTorqueVectoringSupported=!bGT3;
        Out.AssistYawTargetRad=AOut.YawRateTargetRad;
        Out.AssistYawErrorRad=AOut.YawRateErrorRad;
        Out.AssistSideslipRad=VS.AssistSideslipRad;
        Out.AssistTcEvents=VS.AssistState.TcEvents;
        Out.AssistEscEvents=VS.AssistState.EscEvents;
        Out.AssistLaunchRuns=VS.AssistState.LaunchRuns;
        Out.AssistLaunchAborts=VS.AssistState.LaunchAborts;
        Out.bAssistLaunchAborted=AOut.bLaunchAborted;
    }
    else
    {
        for (double& Delta : VS.AssistBrakeDeltaNm) Delta=0.;
        VS.AssistRegenScale=1.;
        Out.AssistTcLevel=Out.AssistEscLevel=Out.AssistVectorLevel=Out.AssistLaunchLevel=0.;
        Out.AssistTc1Level=Out.AssistTc2Level=Out.AssistEtcsLevel=0.;
        Out.bAssistTcIgnitionCutPulse=false;
        Out.AssistTcIntensity=0.;
        Out.bTorqueVectoringSupported=!bGT3;
    }
    double Capacity[4],Compliance[4],DriveGripN[4],Qy[4],AlphaEff[4],ThermalScale[4],WearScale[4],CrrAll[4];
    double MF62SurfaceMuScale[4]={1.,1.,1.,1.};
    double MF62ThermalMuScale[4]={1.,1.,1.,1.};
    double MF62RubberTempC[4]={TourTireMF62::Constants::Gt3PeakTempC,TourTireMF62::Constants::Gt3PeakTempC,
        TourTireMF62::Constants::Gt3PeakTempC,TourTireMF62::Constants::Gt3PeakTempC};
    double MF62LatUtil[4]={0.,0.,0.,0.};
    double MF62GxAlpha[4]={1.,1.,1.,1.};
    double MF62SlipPowerW[4]={0.,0.,0.,0.};
    double GravelWeight[4]={0.,0.,0.,0.};
    double LooseBlend[4]={0.,0.,0.,0.};
    double Su7PeakSlipAngleEff[4]={TP.PeakSlipAngle,TP.PeakSlipAngle,TP.PeakSlipAngle,TP.PeakSlipAngle};
    const bool bUseMF62=bGT3 && VS.bUseTireMF62 && !VS.bPhysicsCompat;
    TourTire::ESurface Surface[4];
    for (int32 I=0; I<4; ++I)
    {
        FWheel& W=Out.Wheel[I];
        TourTire::ESurface Sur=C[I].Asphalt ? TourTire::ESurface::DryAsphalt : TourTire::ESurface::Grass;
        if (C[I].SurfaceKind>=0)
            Sur=static_cast<TourTire::ESurface>(FMath::Clamp(C[I].SurfaceKind,0,TourTire::SurfaceCount-1));
        Surface[I]=Sur;
        TourTire::FTireState& TS=VS.Tire[I];
        // Honor external test/grid overrides to Tire[I].TreadC and Tire[I].Wear
        // while keeping MF6.2 Thermal3Zone.ZoneWear[0..2] as the sole GT3 wear SSOT.
        if (bUseMF62 && VS.bThermal)
        {
            if (FMath::Abs(TS.TreadC-VS.LastSyncedTreadC[I])>SimConstants::SmallEps)
            {
                const double PrevZoneWear[3]={
                    VS.Thermal3Zone[I].ZoneWear[0],
                    VS.Thermal3Zone[I].ZoneWear[1],
                    VS.Thermal3Zone[I].ZoneWear[2]};
                VS.Thermal3Zone[I].Init(TS.TreadC,TS.TreadC,VS.Thermal3ZoneParams);
                for (int32 Z=0; Z<3; ++Z) VS.Thermal3Zone[I].ZoneWear[Z]=PrevZoneWear[Z];
                VS.LastSyncedTreadC[I]=VS.Thermal3Zone[I].MeanTreadC();
            }
            if (FMath::Abs(TS.Wear-VS.LastSyncedWear[I])>SimConstants::SmallEps)
            {
                const double SeedWear=FMath::Clamp(TS.Wear,0.,1.);
                for (int32 Z=0; Z<3; ++Z) VS.Thermal3Zone[I].ZoneWear[Z]=SeedWear;
                VS.LastSyncedWear[I]=SeedWear;
            }
            else
            {
                TS.Wear=FMath::Clamp(VS.Thermal3Zone[I].MeanZoneWear(),0.,1.);
                VS.LastSyncedWear[I]=TS.Wear;
            }
        }
        // Explicit/classified non-dry surfaces compute load-sensitive grip
        // from the surface table; dry asphalt keeps the averaged MeanGripN
        // straight-line path so the calibrated envelope is bit-exact.
        // Staggered GT3 axles apply their respective front/rear tire load ref.
        TourTire::FParams WheelTP=TP;
        const bool bStaggeredRef=(bGT3 && VS.FrontLoadRefN>1. && VS.RearLoadRefN>1.);
        if (bStaggeredRef) WheelTP.LoadRefN=(I<2) ? VS.FrontLoadRefN : VS.RearLoadRefN;
        const TourTire::FParams& GripTP=bStaggeredRef ? WheelTP : TP;
        const bool bSurfaceOverride=C[I].SurfaceKind>=0&&C[I].SurfaceKind!=int32(TourTire::ESurface::DryAsphalt);
        // Step 3 mixed-surface friction blend from Step 2 footprint fractions:
        // weighted μ relative to the dominant surface. Dry-only patches and
        // the straight/compat path (fractions 0) are exactly neutral.
        const double MixedMuFactor=MixedSurfaceMu(I);
        const double TScale=VS.bThermal
            ? (bUseMF62 ? VS.Thermal3Zone[I].EffectiveGripScale : TourTire::ThermalGripScale(TS.TreadC,TP))
            : 1.;
        // Physics 2.0 Wave 2 (Seam #3): GT3 grip wear degradation is driven directly by
        // load-weighted 3-zone ZoneWear[0..2] (single source of truth from Wave 1), while
        // SU7 EV / compat keeps legacy scalar TourTire::WearGripScale bit-identically.
        auto EvalGt3ZoneWearGripScale=[&](const TourTire::FTireState& S, const TourTireMF62::FThermal3ZoneState& Th3) -> double
        {
            const double BaseWear=TourTireMF62::EvaluateThermal3ZoneWearGripScale(
                Th3,TP.WearGripLoss,TP.MinWearGripScale,TP.bUseThreePhaseGt3WearCurve);
            const double Grain=FMath::Clamp(FMath::IsFinite(S.Grain) ? S.Grain : 0.,0.,1.);
            const double Cycles=double(FMath::Max(0,S.HeatCycles));
            const double Factor=BaseWear
                -FMath::Max(0.,TP.GrainGripLoss)*Grain
                -FMath::Max(0.,TP.HeatCycleGripLoss)*Cycles;
            return FMath::Clamp(Factor,
                FMath::Clamp(TP.MinWearGripScale,TourTire::Constants::MinWearGripFloor,1.),1.);
        };
        const double WScale=VS.bThermal
            ? (bUseMF62 ? EvalGt3ZoneWearGripScale(TS,VS.Thermal3Zone[I]) : TourTire::WearGripScale(TS,TP))
            : 1.;
        const double PScale=(VS.bThermal && !bUseMF62) ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.;
        ThermalScale[I]=TScale;
        WearScale[I]=WScale;
        const double SlideScale=VS.bWheelDynamics ? FMath::Clamp(VS.WheelSlideScale[I],SimConstants::MinSlideScale,1.) : 1.;
        W.SurfaceMuScale=(bUseBrakeSurface?BrakeSurfMuScale[I]:1.)*MixedMuFactor;
        const double RawAlpha=C[I].SlipAngleRad;
        const double Speed=FMath::Abs(C[I].SpeedMps);
        const int32 SurfIndex=FMath::Clamp(int32(Sur),0,TourTire::SurfaceCount-1);
        const double RelaxScale=TP.SurfaceRelaxScale[SurfIndex]>0. ? TP.SurfaceRelaxScale[SurfIndex] : 1.;
        const double GWeight = C[I].GravelFraction > SimConstants::RatioEps
            ? FMath::Clamp(C[I].GravelFraction, 0., 1.)
            : (Sur == TourTire::ESurface::Gravel ? 1.0 : 0.0);
        const double GrsWeight = C[I].GrassFraction > SimConstants::RatioEps
            ? FMath::Clamp(C[I].GrassFraction, 0., 1.)
            : (Sur == TourTire::ESurface::Grass ? 1.0 : 0.0);
        GravelWeight[I] = GWeight;
        LooseBlend[I] = (!VS.bPhysicsCompat && VS.bSurfaceActive)
            ? FMath::Clamp(GWeight + GrassLooseSurfaceBlend * GrsWeight, 0., 1.)
            : 0.;
        Su7PeakSlipAngleEff[I] = LooseBlend[I] > SimConstants::RatioEps
            ? FMath::Lerp(TP.PeakSlipAngle, GravelSu7PeakSlipAngleRad, LooseBlend[I])
            : TP.PeakSlipAngle;
        if (VS.bTransient)
        {
            if (!TS.bInitialized) TS.RelaxAlpha=RawAlpha;
            else
            {
                // Physics 1.1 Item 438: load-, pressure-, and sidewall-dependent GT3 lateral relaxation length.
                double EffectiveRelaxLatM=TP.RelaxLatM;
                if (bUseMF62)
                {
                    const TourTireMF62::FMF62Params& RelaxMFP=(I<2) ? VS.TireMF62Front : VS.TireMF62Rear;
                    const double RelaxPressKPa=VS.bThermal
                        ? VS.Thermal3Zone[I].PressureKPa
                        : RelaxMFP.NominalPressureKPa;
                    EffectiveRelaxLatM=TourTireMF62::EvaluateRelaxationLengthLatM(
                        C[I].LoadN,RelaxMFP.NominalLoadN,RelaxPressKPa,RelaxMFP.NominalPressureKPa,
                        RelaxMFP.SidewallHeightM,VS.Compound.bFullWetCompound);
                }
                const double TauLat=EffectiveRelaxLatM*RelaxScale/FMath::Max(Speed,TP.LowSpeedFloorMps);
                if (TauLat>SimConstants::TinyEps) TS.RelaxAlpha+=(RawAlpha-TS.RelaxAlpha)*(1.-FMath::Exp(-Dt/TauLat));
                else TS.RelaxAlpha=RawAlpha;
            }
            AlphaEff[I]=TS.RelaxAlpha;
        }
        else
        {
            TS.RelaxAlpha=RawAlpha;
            AlphaEff[I]=RawAlpha;
        }
        if (bUseMF62)
        {
            const TourTireMF62::FMF62Params& MFP=(I<2) ? VS.TireMF62Front : VS.TireMF62Rear;
            const double DryMuRef=FMath::Max(SimConstants::RatioEps,TP.SurfaceMu[0]);
            const double SurfRatio=bUseBrakeSurface
                ? BrakeSurfMuScale[I]
                : (TourTire::SurfaceMu(Sur,WheelWetness[I],GripTP)/DryMuRef);
            // Wave 1B: Guarantee MF6.2 scales strictly relative to the active compound's own
            // dry baseline (fixes legacy 1.436 wet-compound inflation even if TireMF62 wasn't swapped).
            const double CompoundToMfpScale=(FMath::Abs(DryMuRef-MFP.PDy1)>SimConstants::RatioEps && MFP.PDy1>SimConstants::RatioEps)
                ? (DryMuRef/MFP.PDy1)
                : 1.0;
            // P1-4: Separate surface shear compliance (SurfRatio * MixedMuFactor * GripScale * MfSlideScale)
            // from rubber thermal/wear peak grip (TScale * WScale) and viscoelastic rubber temperature so
            // grass/wet soften slip stiffness cleanly while cold slick rubber stays crisply stiffer and
            // overheated rubber softens naturally.
            const double MfSlideScale=(VS.bWheelDynamics && VS.WheelLocked[I]) ? SlideScale : 1.;
            MF62SurfaceMuScale[I]=SurfRatio*CompoundToMfpScale*MixedMuFactor*
                FMath::Clamp(C[I].GripScale,0.,1.)*MfSlideScale;
            MF62ThermalMuScale[I]=TScale*WScale;
            MF62RubberTempC[I]=VS.bThermal
                ? VS.Thermal3Zone[I].EffectiveModulusTempC()
                : (VS.Compound.bFullWetCompound ? TourTireMF62::Constants::WhbPeakTempC : TourTireMF62::Constants::Gt3PeakTempC);
            const double WetFilmBlend=(WheelWetness[I]>SimConstants::RatioEps && !VS.Compound.bFullWetCompound) ? WheelWetness[I] : 0.;
            TourTireMF62::FMF62Input PureLatIn;
            PureLatIn.LoadN=C[I].LoadN;
            PureLatIn.SlipRatio=0.;
            PureLatIn.SlipAngleRad=AlphaEff[I];
            PureLatIn.CamberRad=C[I].CamberRad;
            PureLatIn.ForwardSpeedMps=C[I].SpeedMps;
            PureLatIn.PressureKPa=VS.bThermal ? VS.Thermal3Zone[I].PressureKPa : MFP.NominalPressureKPa;
            PureLatIn.SurfaceMuScale=MF62SurfaceMuScale[I];
            PureLatIn.ThermalMuScale=MF62ThermalMuScale[I];
            PureLatIn.RubberTempC=MF62RubberTempC[I];
            PureLatIn.LooseSurfaceBlend=LooseBlend[I];
            PureLatIn.HydroplaneFactor=WheelHydroFactor[I];
            PureLatIn.WetFilmBlend=WetFilmBlend;
            const TourTireMF62::FMF62Output PureLatOut=TourTireMF62::Evaluate(PureLatIn,MFP);
            W.GripN=FMath::Max(PureLatOut.PeakForceXN,PureLatOut.PeakForceYN);
            DriveGripN[I]=W.GripN;
            const double AlphaPeak=FMath::Max(SimConstants::MinAlphaPeakRad,PureLatOut.EffectiveAlphaPeakRad);
            Qy[I]=-AlphaEff[I]/AlphaPeak;
            MF62LatUtil[I]=PureLatOut.PeakForceYN>SimConstants::RatioEps
                ? FMath::Clamp(FMath::Abs(PureLatOut.FyPureN)/PureLatOut.PeakForceYN,0.,1.)
                : 0.;
            MF62GxAlpha[I]=PureLatOut.GxAlpha;
            Capacity[I]=PureLatOut.PeakForceXN*PureLatOut.GxAlpha;
            Compliance[I]=TP.PeakSlipRatio*Speed/FMath::Max(1.,DriveGripN[I]);
        }
        else
        {
            const double BaseGrip=bUseBrakeSurface ?
                TourTire::GripAtLoad(C[I].LoadN,TourTire::ESurface::DryAsphalt,0.,GripTP)*BrakeSurfMuScale[I] :
                (bSurfaceOverride ?
                    TourTire::GripAtLoad(C[I].LoadN,Sur,WheelWetness[I],GripTP) :
                    (C[I].MeanGripN>=0. ? C[I].MeanGripN : TourTire::GripAtLoad(C[I].LoadN,Sur,WheelWetness[I],GripTP)));
            W.GripN=BaseGrip*TScale*WScale*PScale*FMath::Clamp(C[I].GripScale,0.,1.)*
                SlideScale*MixedMuFactor;
            if (VS.bBrakePackage)
            {
                const double OldRaw=TourBrakeGrip::GripAtLoad(C[I].LoadN,VS.LaunchEnvelope.RoadMu,
                    VS.LaunchEnvelope.RoadLoadRefN,VS.LaunchEnvelope.RoadLoadSlope,
                    SimConstants::LaunchEnvRoadClampMin,SimConstants::LaunchEnvRoadClampMax);
                const double NewRaw=TourBrakeGrip::GripAtLoad(C[I].LoadN,TP.SurfaceMu[0],TP.LoadRefN,
                    TP.LoadSlope,TP.LoadClampMin,TP.LoadClampMax);
                DriveGripN[I]=NewRaw>SimConstants::RatioEps ? W.GripN*(OldRaw/NewRaw) : W.GripN;
            }
            else DriveGripN[I]=W.GripN;
            Qy[I]=-AlphaEff[I]/Su7PeakSlipAngleEff[I];
            // Friction ellipse: lateral force follows the effective slip-shape
            // curve and default ABS/TCS caps longitudinal force to preserve
            // lateral grip in the calibrated compatibility mode.
            Capacity[I]=W.GripN*TourTire::LongitudinalLimit(Qy[I],TP);
            Compliance[I]=TP.PeakSlipRatio*Speed/FMath::Max(1.,DriveGripN[I]);
        }
        CrrAll[I]=bUseBrakeSurface
            ? ((VS.Compound.bFullWetCompound && (Sur==TourTire::ESurface::DryAsphalt || Sur==TourTire::ESurface::WetAsphalt))
                ? (TP.SurfaceRolling[0]*(1.+SimConstants::WetFullCompoundRollGain*WheelWetness[I]))
                : SurfOut.Rolling[I])
            : (VS.bSurfaceActive ? TourTire::SurfaceRollingResistance(Sur,WheelWetness[I],TP) : FSpec::Crr);
        if (!VS.bPhysicsCompat && VS.DamageState.IsActive())
        {
            const double RollDmgScale=VS.DamageState.CornerRollingScale(I);
            if (RollDmgScale!=1.) CrrAll[I]*=RollDmgScale;
        }
    }
    // Stage 5 braking stack: one TourBrakes::Step per substep for all four
    // wheels (pedal curve, bias, pressure lag, fade, ABS and handbrake/ESC
    // blending). ProductionCompat reproduces the old 4,500/2,500 Nm caps;
    // bBrakeV2 selects the full v2 spec.
    if (VS.bBrakePackage)
    {
        TourBrakeController::FControllerInput CB;
        CB.Pedal=Stop;
        CB.SpeedMps=SpeedMps;
        CB.SteeringRad=VS.AssistSteerRad;
        CB.YawRateRadS=VS.AssistYawRateRad;
        CB.SideslipRad=VS.AssistSideslipRad;
        CB.WheelRadiusM=WheelRadius;
        CB.Dt=Dt;
        CB.AmbientTempC=EnvAmbientTempC;
        if (bGT3 && !VS.bPhysicsCompat && FMath::IsFinite(VS.AeroAirDensityKgM3) && VS.AeroAirDensityKgM3 > 0.2)
        {
            CB.AirDensityKgM3=VS.AeroAirDensityKgM3;
        }
        // Physics 1.4 Pillar 1B: Dirty-air slipstream wake reduces GT3 brake cooling airflow
        // (at Draft = 0.80, -24% cooling airflow; strictly 1.0 when AeroDraft == 0 or on SU7 EV).
        const double WakeCoolingScale=(bGT3 && !VS.bPhysicsCompat && VS.AeroDraft>SimConstants::RatioEps)
            ? FMath::Clamp(1.-Gt3WakeBrakeCoolingLoss*FMath::Clamp(VS.AeroDraft,0.,1.),
                TourBrakeController::Constants::MinCoolingScale,1.)
            : 1.;
        for (int32 I=0; I<4; ++I)
        {
            const double CornerRadius=Prof.WheelRadiusForCorner(I);
            if (bGT3 && !VS.bPhysicsCompat)
            {
                CB.CornerWheelRadiusM[I]=CornerRadius;
            }
            CB.WheelSpeedMps[I]=(VS.bWheelDynamics && VS.WheelDynInitialized[I])
                ? (VS.WheelOmega[I]*CornerRadius) : C[I].SpeedMps;
            CB.SlipRatio[I]=(VS.bWheelDynamics && VS.BrakeControllerConfig.Abs.bUseWheelSlipSensor)
                ? VS.WheelSlipMeasured[I]
                : VS.Tire[I].RelaxKappa;
            CB.TireCapacityN[I]=Capacity[I];
            CB.TireLoadN[I]=C[I].LoadN;
            CB.LateralUtilization[I]=bUseMF62 ? MF62LatUtil[I] :
                FMath::Clamp(TourTire::SlipShape(FMath::Abs(Qy[I]),TP),0.,1.);
            CB.SurfaceMuScale[I]=(bUseBrakeSurface?BrakeSurfMuScale[I]:1.)*MixedSurfaceMu(I);
            const double BaseCoolScale=bUseBrakeSurface?SurfOut.WheelDebrisCoolingScale[I]:1.;
            CB.CoolingScale[I]=(WakeCoolingScale<1.) ? (BaseCoolScale*WakeCoolingScale) : BaseCoolScale;
            CB.WheelInertiaScale[I]=(bGT3 && VS.bGearReflectedInertia && !VS.bPhysicsCompat)
                ? (ComputeEffectiveWheelInertiaKgM2(Prof,I,VS.Gear,VS.ClutchEngagement,
                    VS.ShiftBlipTimer>0.,0.,true,1.) / FSpec::WheelInertiaKgM2)
                : 1.;
            CB.WaterSprayFactor[I]=(WheelWaterDepthMm[I]>SimConstants::RatioEps)
                ? (FMath::SmoothStep(SimConstants::WaterSprayDepthMinMm,SimConstants::WaterSprayDepthFullMm,WheelWaterDepthMm[I])
                    *FMath::SmoothStep(SimConstants::WaterSpraySpeedMinMps,SimConstants::WaterSpraySpeedFullMps,FMath::Abs(C[I].SpeedMps)))
                : 0.;
            CB.EscTorqueDeltaNm[I]=VS.bAssists ? VS.AssistBrakeDeltaNm[I] : 0.;
            CB.AvailableRegenTorqueNm[I]=bGT3 ? 0. : TourBrakeDrivetrain::AvailableRegenForceN(I,
                C[I].SpeedMps,Dt,Pack.Soc,VS.RegenState.BatteryTempC,VS.RegenSpec)*CornerRadius*
                FMath::Clamp(VS.AssistRegenScale,0.,1.);
            CB.bAbsEnabled[I]=true;
        }
        const TourBrakeController::FControllerOutput CBOut=TourBrakeController::Step(
            VS.BrakeControllerState,VS.BrakeControllerConfig,CB);
        Out.BrakeEffectivePedal=CBOut.EffectivePedal;
        Out.bBrakeAssistActive=CBOut.bBrakeAssistActive;
        Out.bDigitalBrake=CBOut.bDigitalInput;
        Out.BrakeEbdFrontShare=CBOut.EbdFrontShare;
        Out.RegenBlendScale=CBOut.RegenBlendScale;
        Out.bBrakeWarning=CBOut.bWarning;
        Out.bBrakeAbsActive=CBOut.bAnyAbsActive;
        Out.BrakeAbsIntensity=CBOut.AbsIntensity;
        Out.bBrakeLocked=CBOut.bAnyLocked;
        Out.AbsMode=CBOut.AbsMode;
        Out.AbsLevel=CBOut.AbsLevel;
        Out.bEbdEnabled=CBOut.EbdEnabled!=0;
        Out.EbdBaseShare=CBOut.EbdBaseShare;
        Out.EbdFrontLeftTrim=CBOut.EbdFrontLeftTrim;
        Out.EbdRearLeftTrim=CBOut.EbdRearLeftTrim;
        Out.BrakePadFadeMin=1.;
        Out.BrakeDiscFadeMin=1.;
        Out.BrakeFluidFadeMin=1.;
        Out.BrakeFluidMaxC=Constants::DefaultColdBrakeTempC;
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            const auto& BO=CBOut.Wheel[I];
            const double CornerRadius=Prof.WheelRadiusForCorner(I);
            const double Direction=FMath::Clamp(C[I].SpeedMps/SimConstants::BrakeDirSmoothSpeedMps,-1.,1.);
            // P2-11: Scale reverse-roll standstill friction braking priority by each
            // vehicle's actual brake hardware spec instead of hardcoded SU7 4500/2500 Nm;
            // never clamp friction brakes when intentionally driving GT3 in Reverse (-1).
            const double ReverseHoldMaxTorqueNm=TourBrakeHardware::FullPedalTorqueNm(
                VS.BrakeControllerConfig.Hardware, I<2);
            const double FrictionTorque=(!bActiveReverseGear && C[I].SpeedMps<ReverseRollHoldSpeedThresholdMps) ?
                FMath::Max(Stop,Gas)*ReverseHoldMaxTorqueNm-BO.RegenTorqueNm : BO.TotalTorqueNm;
            W.BrakeN=Direction*FMath::Min(FMath::Max(0.,FrictionTorque)/CornerRadius,Capacity[I]);
            W.RollingN=Direction*FMath::Min(CrrAll[I]*C[I].LoadN,Capacity[I]-FMath::Abs(W.BrakeN));
            W.DiscTempC=BO.DiscBulkC;
            W.BrakeFade=BO.CombinedFade;
            W.AbsScale=BO.AbsScale;
            W.bAbsActive=BO.bAbsActive;
            W.HandbrakeNm=BO.HandbrakeNm;
            W.BrakePressureBar=BO.PressureBar;
            W.BrakeFrictionTorqueNm=BO.FrictionTorqueNm;
            W.BrakeRegenTorqueNm=BO.RegenTorqueNm;
            W.BrakeTotalTorqueNm=BO.TotalTorqueNm;
            W.BrakeDiscSurfaceC=BO.DiscSurfaceC;
            W.BrakePadC=BO.PadC;
            W.BrakeCaliperC=BO.CaliperC;
            W.BrakeFluidC=BO.FluidC;
            W.BrakePadFade=BO.PadFade;
            W.BrakeAbsDuty=BO.AbsDuty;
            W.BrakeAbsCycles=BO.AbsCycles;
            W.BrakePadMu=BO.PadMu;
            W.bBrakeLocked=BO.bLocked;
            W.EbdScale=BO.EbdScale;
            W.EbdDeltaNm=BO.EbdDeltaNm;
            W.EscBrakeDeltaNm=BO.EscTorqueNm;
            W.AbsTargetSlip=BO.AbsTargetSlip;
            W.AbsSlip=BO.EstimatedSlip;
            Out.BrakePadFadeMin=FMath::Min(Out.BrakePadFadeMin,BO.PadFade);
            Out.BrakeDiscFadeMin=FMath::Min(Out.BrakeDiscFadeMin,BO.DiscFade);
            Out.BrakeFluidFadeMin=FMath::Min(Out.BrakeFluidFadeMin,BO.FluidFade);
            Out.BrakeFluidMaxC=FMath::Max(Out.BrakeFluidMaxC,BO.FluidC);
            Out.bBrakePadFadeWarning=Out.bBrakePadFadeWarning||BO.bPadFadeWarning;
            Out.bBrakeFluidWarning=Out.bBrakeFluidWarning||BO.bFluidWarning;
        }
        Out.BrakePressureFront=.5*(CBOut.Wheel[0].PressureBar+CBOut.Wheel[1].PressureBar);
        Out.BrakePressureRear=.5*(CBOut.Wheel[2].PressureBar+CBOut.Wheel[3].PressureBar);
        double BrakeForces[4]={},Caps[4]={};
        for (int32 I=0; I<4; ++I)
        {
            BrakeForces[I]=FMath::Abs(Out.Wheel[I].BrakeN);
            Caps[I]=Capacity[I];
        }
        if (bGT3)
        {
            Out.BrakeRegenEnergyJ=0.;
        }
        else
        {
            const TourBrakeDrivetrain::FRegenOutput ROut=TourBrakeDrivetrain::Step(VS.RegenState,
                VS.RegenSpec,SpeedMps,Pack.Soc,BrakeForces,Caps,Dt);
            Out.BrakeRegenEnergyJ=ROut.RegenEnergyJ;
        }
    }
    else
    {
        TourBrakes::FBrakeInput BIn;
        BIn.Pedal=Stop;
        BIn.Handbrake=0.;
        BIn.SpeedMps=SpeedMps;
        BIn.RadiusM=WheelRadius;
        for (int32 I=0; I<4; ++I)
        {
            const double CornerRadius=Prof.WheelRadiusForCorner(I);
            const double ReqTorque=(I<2 ? VS.BrakeSpec.MaxTorqueFrontNm : VS.BrakeSpec.MaxTorqueRearNm)*Stop;
            const double CapTorque=Capacity[I]*CornerRadius;
            BIn.WheelSlipRatio[I]=CapTorque>SimConstants::RatioEps ?
                -FMath::Clamp(ReqTorque/FMath::Max(1.,CapTorque),0.,1.)*TP.PeakSlipRatio : 0.;
            BIn.WheelSpeedMps[I]=C[I].SpeedMps;
            BIn.bAbsEnabled[I]=true;
            BIn.TireLongitudinalCapacityN[I]=Capacity[I];
            BIn.AvailableRegenTorqueNm[I]=0.;
            BIn.EscTorqueDeltaNm[I]=VS.bAssists ? VS.AssistBrakeDeltaNm[I] : 0.;
        }
        const TourBrakes::FBrakeOutput BOut=TourBrakes::Step(VS.BrakeState,VS.BrakeSpec,BIn,Dt);
        Out.AbsMode=0;
        Out.AbsLevel=0;
        Out.bEbdEnabled=false;
        Out.EbdBaseShare=VS.BrakeControllerConfig.Ebd.BaseFrontShare;
        Out.BrakeEbdFrontShare=Out.EbdBaseShare;
        Out.BrakePressureFront=BOut.PressureFront;
        Out.BrakePressureRear=BOut.PressureRear;
        Out.BrakeRegenEnergyJ=BOut.RegenEnergyJ;
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            const double CornerRadius=Prof.WheelRadiusForCorner(I);
            const double Direction=FMath::Clamp(C[I].SpeedMps/SimConstants::BrakeDirSmoothSpeedMps,-1.,1.);
            const double ReverseHoldMaxTorqueNm=(I<2) ? VS.BrakeSpec.MaxTorqueFrontNm : VS.BrakeSpec.MaxTorqueRearNm;
            const double FrictionTorque=(!bActiveReverseGear && C[I].SpeedMps<ReverseRollHoldSpeedThresholdMps) ?
                FMath::Max(Stop,Gas)*ReverseHoldMaxTorqueNm-BOut.RegenTorqueNm[I] : BOut.TorqueNm[I];
            W.BrakeN=Direction*FMath::Min(FMath::Max(0.,FrictionTorque)/CornerRadius,Capacity[I]);
            W.RollingN=Direction*FMath::Min(CrrAll[I]*C[I].LoadN,Capacity[I]-FMath::Abs(W.BrakeN));
            W.DiscTempC=BOut.DiscTempC[I];
            W.BrakeFade=BOut.Fade[I];
            W.bAbsActive=BOut.bAbsActive[I];
            W.AbsScale=BOut.AbsScale[I];
            W.HandbrakeNm=BOut.HandbrakeNm[I];
        }
    }

    // One open front differential, two independent rear motors. The DC budget is
    // partitioned by rated shaft power. Solve against loaded tread speed, including
    // slip losses, so a demand near the knee or redline cannot exceed the map.
    if (!bGT3 && VS.bStartHold)
    {
        // Standing-start EV pre-charge hold: zero wheel drive/brake/rolling forces
        // and zero battery traction drain while driving virtual pre-charge RPM for
        // instrument cluster & 800V inverter whine audio.
        const double TargetVirtual=RawPedal*EvStartHoldMaxVirtualRpm;
        VS.StartHoldVirtualRpm+=(TargetVirtual-VS.StartHoldVirtualRpm)*
            (1.-FMath::Exp(-Dt/EvStartHoldSpoolTauS));
        VS.StartHoldVirtualRpm=FMath::Clamp(VS.StartHoldVirtualRpm,0.,EvStartHoldMaxVirtualRpm);
        const double Norm=FMath::Clamp(VS.StartHoldVirtualRpm/EvStartHoldMaxVirtualRpm,0.,1.);
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            TourTire::FTireState& TS=VS.Tire[I];
            W.DriveN=0.;
            W.BrakeN=0.;
            W.RollingN=0.;
            W.RegenN=0.;
            W.Fx=0.;
            W.LateralN=0.;
            W.CombinedG=0.;
            W.Qx=0.;
            W.Qy=0.;
            W.AlignTorqueNm=0.;
            W.SlipRatio=0.;
            W.TreadMps=0.;
            W.TcCutPerWheel=0.;
            W.DriveCutPerWheel=0.;
            W.TvBrakeDeltaNm=0.;
            W.WheelDriveTorqueRequestNm=0.;
            VS.WheelDriveTorqueRequestNm[I]=0.;
            TS.RelaxKappa=0.;
            TS.RelaxAlpha=0.;
            W.RelaxKappa=0.;
            W.RelaxAlphaRad=0.;
            W.SlipAngleEffRad=0.;
            W.MuScale=ThermalScale[I]*WearScale[I]*(VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.);
        }
        Out.Rpm[0]=Out.Rpm[1]=Out.Rpm[2]=VS.StartHoldVirtualRpm;
        Out.TorqueNm[0]=Out.TorqueNm[1]=Out.TorqueNm[2]=0.;
        Out.EngineRpm=FMath::Lerp(EvStartHoldDisplayIdleRpm,EvStartHoldDisplayPeakRpm,Norm);
        Out.Gear=1;
        Out.DriveN=0.;
        Out.DriveW=0.;
        Out.BrakeN=0.;
        Out.RollingN=0.;
        Out.RegenN=0.;
        Out.RegenW=0.;
        Out.BrakeRegenEnergyJ=0.;
    }
    else if (!bGT3)
    {
    VS.StartHoldVirtualRpm=0.;
    for (int32 M=0; M<3; ++M)
    {
        const FMotor& Motor=M==0 ? FrontMotor : RearMotor;
        const int32 L=M==0 ? 0 : M+1, R=M==0 ? 1 : L;
        const int32 N=R-L+1;
        const double BaseSpeed=.5*(C[L].SpeedMps+C[R].SpeedMps);
        const double Slope=.5*(Compliance[L]+Compliance[R]);
        const double Share=Motor.PeakW/(FrontMotor.PeakW+2.*RearMotor.PeakW);
        const double Factor=Motor.Ratio*FSpec::GearEfficiency/(FSpec::Radius*N);
        const double FrontCut=FMath::Max(AOut.DriveCut[0],AOut.DriveCut[1]);
        const double WheelCut=M==0 ? FrontCut : AOut.DriveCut[L];
        const double LaunchScale=FMath::Clamp(AOut.LaunchScale,0.,1.);
        const double VectorScale=M==1 ? FMath::Clamp(1.+AOut.VectorBias,0.,SimConstants::EvVectorScaleMax) :
            (M==2 ? FMath::Clamp(1.-AOut.VectorBias,0.,SimConstants::EvVectorScaleMax) : 1.);
        const double MotorDemand=Demand*FMath::Clamp(1.-WheelCut,0.,1.)*LaunchScale*VectorScale;
        // P1: remove hidden Capacity pre-clamp in active mode so genuine wheel dynamics
        // and controlled Sport exit slip (10-18%) emerge naturally at low/zero eTCS;
        // keep Capacity pre-clamp only on compat rollback for exact legacy parity.
        const double DriveCapL=VS.bPhysicsCompat ? Capacity[L] : Out.Wheel[L].GripN;
        const double DriveCapR=VS.bPhysicsCompat ? Capacity[R] : Out.Wheel[R].GripN;
        double Low=0., High=FMath::Min3(DriveCapL,DriveCapR,MotorDemand*Motor.StallNm*Factor);
        if (bActiveReverseGear)
        {
            if (FMath::Max(C[L].SpeedMps,C[R].SpeedMps)>SimConstants::EvReverseRollGuardMps || BaseSpeed<=-SimConstants::EvReverseTopSpeedMps || WheelBudget<=0.) High=0.;
        }
        else
        {
            if (FMath::Min(C[L].SpeedMps,C[R].SpeedMps)<-SimConstants::EvReverseRollGuardMps || WheelBudget<=0.) High=0.;
        }
        for (int32 J=0; J<18 && High-Low>SimConstants::SmallEps; ++J)
        {
            const double Trial=.5*(Low+High);
            const double Speed=FMath::Abs(BaseSpeed+Slope*Trial);
            if (Trial<=MotorDemand*Motor.TorqueNm(Motor.Rpm(Speed))*Factor && Trial*N*Speed<=WheelBudget*Share)
                Low=Trial;
            else High=Trial;
        }
        const double LoadedSpeed=FMath::Abs(BaseSpeed+Slope*Low);
        const double ReqRpm=Motor.Rpm(LoadedSpeed);
        const double MapWheelTorqueNm=MotorDemand*Motor.TorqueNm(ReqRpm)*Motor.Ratio*
            FSpec::GearEfficiency/FMath::Max(1,N);
        const double PowerWheelTorqueNm=WheelBudget*Share*FSpec::Radius/
            (FMath::Max(1,N)*FMath::Max(1.,LoadedSpeed));
        const double ReqWheelTorqueNm=FMath::Max(0.,FMath::Min(MapWheelTorqueNm,PowerWheelTorqueNm));
        const double SignedDriveN = bActiveReverseGear ? -Low : Low;
        const double SignedWheelTorqueNm = bActiveReverseGear ? -ReqWheelTorqueNm : ReqWheelTorqueNm;
        for (int32 I=L; I<=R; ++I)
        {
            FWheel& W=Out.Wheel[I];
            TourTire::FTireState& TS=VS.Tire[I];
            W.DriveN=SignedDriveN;
            W.TcCutPerWheel=WheelCut;
            W.DriveCutPerWheel=WheelCut;
            W.TvBrakeDeltaNm=0.;
            W.WheelDriveTorqueRequestNm=SignedWheelTorqueNm;
            VS.WheelDriveTorqueRequestNm[I]=SignedWheelTorqueNm;
            W.SlipRatio=TP.PeakSlipRatio*(SignedDriveN-W.BrakeN)/FMath::Max(1.,W.GripN);
            W.TreadMps=C[I].SpeedMps+Compliance[I]*(SignedDriveN-W.BrakeN);
            const double Request=SignedDriveN-W.BrakeN-W.RollingN;
            const double Speed=FMath::Abs(C[I].SpeedMps);
            const double Y=W.GripN>SimConstants::TinyEps ? FMath::Clamp(Request/FMath::Max(SimConstants::TinyEps,W.GripN),-1.,1.) : 0.;
            const double KappaTarget=W.GripN>SimConstants::TinyEps ?
                FMath::Sign(Y)*(FMath::Abs(Y)>=1. ? 1. : 1.-FMath::Pow(1.-FMath::Abs(Y),SimConstants::CubicRootExp))*TP.PeakSlipRatio : 0.;
            if (VS.bTransient)
            {
                if (Gas<=SimConstants::TinyEps && Stop<=SimConstants::TinyEps) TS.RelaxKappa=KappaTarget;
                else if (!TS.bInitialized) TS.RelaxKappa=KappaTarget;
                else if (VS.bLongitudinalTransient)
                {
                    const int32 SurfIndex=FMath::Clamp(int32(Surface[I]),0,TourTire::SurfaceCount-1);
                    const double Relax=TP.SurfaceRelaxScale[SurfIndex]>0. ? TP.SurfaceRelaxScale[SurfIndex] : 1.;
                    const double TauLong=TP.RelaxLongM*Relax/FMath::Max(Speed,TP.LowSpeedFloorMps);
                    TS.RelaxKappa+=(KappaTarget-TS.RelaxKappa)*
                        (TauLong>SimConstants::TinyEps ? 1.-FMath::Exp(-Dt/TauLong) : 1.);
                }
                else TS.RelaxKappa=KappaTarget;
            }
            else TS.RelaxKappa=KappaTarget;
            double Fx,Fy,G;
            if (VS.Combined==TourTire::ECombinedMode::FrictionEllipse)
            {
                TourTire::FInputs In;
                In.LoadN=C[I].LoadN;
                In.ForwardSpeed=C[I].SpeedMps;
                In.SlipRatio=TS.RelaxKappa;
                In.SlipAngle=AlphaEff[I];
                In.CamberRad=C[I].CamberRad;
                In.GripScale=1.;
                In.Wetness=WheelWetness[I];
                In.Surface=Surface[I];
                const TourTire::FOutputs TO=TourTire::Evaluate(In,TP,TourTire::ECombinedMode::FrictionEllipse);
                const double ScaleFactor=TO.GripN>SimConstants::TinyEps ? W.GripN/TO.GripN : 0.;
                // Progressive combined-slip law: lateral force follows the
                // FrictionEllipse slip-vector direction (yields under drive/
                // brake demand), while longitudinal force keeps the calibrated
                // request/ellipse allocation so corner-exit traction and the
                // calibrated acceleration envelope are preserved.
                double QxBase=0.,FxBase=0.,FyBase=0.,GBase=0.;
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,QxBase,FxBase,FyBase,GBase,TP);
                const double LatBlend=FMath::Clamp((FMath::Abs(Qy[I])-SimConstants::LatBlendStartQy)/SimConstants::LatBlendSpanQy,0.,1.);
                Fx=FMath::Lerp(TO.Fx*ScaleFactor,FxBase,LatBlend);
                const double FyEllipse=TO.Fy*ScaleFactor;
                Fy=FMath::Lerp(FyBase,FyEllipse,FMath::Clamp(VS.CombinedLateralYield,0.,1.));
                Fy*=FMath::Clamp(VS.ActiveLateralGripScale,SimConstants::ActiveLatGripMinScale,SimConstants::ActiveLatGripMaxScale);
                // Re-enforce the friction circle after the GT tuning scale.
                const double Mag=FMath::Sqrt(Fx*Fx+Fy*Fy);
                if (Mag>W.GripN&&Mag>SimConstants::TinyEps)
                {
                    Fx*=W.GripN/Mag;
                    Fy*=W.GripN/Mag;
                }
                W.AlignTorqueNm=TO.AlignTorqueNm*ScaleFactor*WheelHydroTrailScale[I];
                W.PneumaticTrailM=TO.PneumaticTrailM*WheelHydroTrailScale[I];
                W.Qx=TO.NormalizedLongSlip;
                W.Qy=TO.NormalizedLatSlip;
                G=W.GripN>SimConstants::TinyEps ? FMath::Sqrt(Fx*Fx+Fy*Fy)/W.GripN : 0.;
            }
            else
            {
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,W.Qx,Fx,Fy,G,TP);
                const double Rho=FMath::Sqrt(FMath::Square(W.SlipRatio/TP.PeakSlipRatio)+Qy[I]*Qy[I]);
                const double Trail=(TP.PneumaticTrailM/(1.+SimConstants::CompatTrailRhoSqGain*Rho*Rho))*WheelHydroTrailScale[I];
                W.AlignTorqueNm=Trail*Fy;
                W.PneumaticTrailM=Trail;
            }
            W.Fx=Fx;
            W.LateralN=Fy;
            W.Qy=Qy[I];
            W.CombinedG=G;
            W.SlipAngleEffRad=AlphaEff[I];
            W.RelaxAlphaRad=TS.RelaxAlpha;
            W.RelaxKappa=TS.RelaxKappa;
            W.EffectiveAlphaPeakDeg=FMath::RadiansToDegrees(Su7PeakSlipAngleEff[I]);
            W.MuScale=ThermalScale[I]*WearScale[I]*(VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.);
            W.ThermalMuScale=ThermalScale[I];
            const double EffPeakMu=(C[I].LoadN>1.)
                ? (W.GripN/C[I].LoadN)
                : (TP.SurfaceMu[0]*W.MuScale*W.SurfaceMuScale*FMath::Clamp(C[I].GripScale,0.,1.));
            W.MuX=EffPeakMu;
            W.MuY=EffPeakMu;
            W.CorneringStiffnessNPerRad=(Su7PeakSlipAngleEff[I]>SimConstants::SmallEps) ? (W.GripN/Su7PeakSlipAngleEff[I]) : 0.;
        }
        const double Tread=.5*(Out.Wheel[L].TreadMps+Out.Wheel[R].TreadMps);
        Out.Rpm[M]=Motor.Rpm(Tread);
        // Brake blending. Friction fills any unavailable regen, including a full pack.
        double Available=0.;
        if (VS.bBrakePackage)
        {
            Available=TourBrakeDrivetrain::AvailableRegenForceN(M==0?0:(M==1?2:3),Tread,Dt,
                Pack.Soc,VS.RegenState.BatteryTempC,VS.RegenSpec);
            Available*=FMath::Clamp(VS.AssistRegenScale,0.,1.);
            // Step 4 coast/regen rear-motor torque vectoring bias.
            if (M==1) Available*=FMath::Clamp(1.-AOut.RegenVectorBias,.5,SimConstants::EvRegenVectorMax);
            else if (M==2) Available*=FMath::Clamp(1.+AOut.RegenVectorBias,.5,SimConstants::EvRegenVectorMax);
        }
        else
        {
            const double Charge=FMath::Clamp((1.-Pack.Soc)/SimConstants::EvCompatRegenSocSpan,0.,1.);
            const double RegenLimit=FMath::Min(FSpec::PeakRegenW*Charge,
                (1.-Pack.Soc)*FSpec::UsableJ/(Dt*FSpec::RegenEfficiency));
            const double MotorLimit=Motor.TorqueNm(Out.Rpm[M])*Motor.Ratio/(FSpec::Radius*N);
            Available=FMath::Min3(MotorLimit,Share*RegenLimit/(N*FMath::Max(1.,Tread)),
                Share*FSpec::PeakRegenG*FSpec::Mass*FSpec::Gravity/N);
        }
        // Regeneration cannot exceed the brake force the combined contact
        // actually transmits, so braking and energy recovery stay consistent.
        const double BrakeL=FMath::Clamp(-(Out.Wheel[L].Fx+Out.Wheel[L].RollingN),0.,Out.Wheel[L].BrakeN);
        const double BrakeR=FMath::Clamp(-(Out.Wheel[R].Fx+Out.Wheel[R].RollingN),0.,Out.Wheel[R].BrakeN);
        const double Regen=FMath::Clamp(FMath::Min(BrakeL,BrakeR),0.,Available)
            *FMath::SmoothStep(0.,SimConstants::EvCompatRegenHandoffMps,Tread);
        Out.TorqueNm[M]=Low/Factor-Regen*N*FSpec::Radius*FSpec::GearEfficiency/Motor.Ratio;
        Out.DriveW+=Low*N*FMath::Abs(Tread);
        Out.RegenW+=Regen*N*FMath::Max(0.,Tread);
        for (int32 I=L; I<=R; ++I)
        {
            FWheel& W=Out.Wheel[I];
            W.RegenN=Regen;
            Out.DriveN+=W.DriveN;
            Out.RegenN+=Regen;
            Out.BrakeN+=W.BrakeN;
            Out.RollingN+=W.RollingN;
        }
    }
    }
    double Gt3SpinCoupleBlend=0.;
    if (bGT3)
    {
        // --- FIA GT3 RWD: ICE engine, sintered race clutch,
        // 6-speed dog-ring sequential, mechanical RWD LSD ---
        // Named SI constants & per-vehicle shift / DBW / coast-braking calibrations (Physics 1.0 Pillar A).
        const FShiftTuning& ShiftCfg = Prof.ShiftTuning;
        const FPowertrainCalibration& PowertrainCfg = ResolvePowertrainCalibration(Prof);
        const double ShiftCutDurationS = ShiftCfg.ShiftCutDurationS;
        const double ShiftEngageDurationS = ShiftCfg.ShiftEngageDurationS;
        const double ShiftBlipDurationS = ShiftCfg.ShiftBlipDurationS;
        constexpr double ManualShiftCooldownS=.140;     // s, [Estimated] minimum manual paddle shift interval
        constexpr double AutoShiftCooldownS=.300;       // s, [Tuned] anti-hunting minimum auto-shift hold
        constexpr double ManualShiftHoldS=2.5;          // s, [Tuned] hold manual gear before auto-shift assists
        constexpr double OverRevGuardFrac=.96;          // dimensionless, [Real] ECU downshift over-rev protection (96% redline)
        constexpr double UpSyncGainNmPerRadS=14.0;      // N*m/(rad/s), [Estimated] ECU upshift ignition-retard crank sync damping
        constexpr double BlipThrottleTauS=.010;         // s, [Estimated] fast ECU auto-blip throttle actuator lag
        constexpr double BlipPropBandRpm=350.;          // RPM, [Tuned] tight proportional rev-match band holding full blip authority up to -350 rpm
        constexpr double BlipMatchTolRpm=60.;           // RPM, [Estimated] dog-ring engagement rev-match tolerance
        const double AutoUpMinRpm = ShiftCfg.AutoUpMinRpm;
        const double AutoDownBaseRpm = ShiftCfg.AutoDownBaseRpm;
        const double AutoDownLugRpm = ShiftCfg.AutoDownLugRpm;
        const double AutoDownBrakeRpm = ShiftCfg.AutoDownBrakeRpm;
        const double PowerLugRpm = ShiftCfg.AutoDownPowerLugRpm;
        constexpr double AutoShiftLatGInhibitMps2=8.5;  // m/s^2, [Real/Tuned] ~0.87 g lateral-G mid-corner upshift inhibit
        constexpr double AutoShiftRedlineBypassRpm=180.; // RPM, [Estimated] allow upshift near redline even at high lat-G
        const double LaunchPreloadRpm = ShiftCfg.LaunchPreloadRpm;
        const double LaunchClutchEngageRpm = ShiftCfg.LaunchClutchEngageRpm;
        const double LaunchClutchFullSpeedMps = ShiftCfg.LaunchClutchFullSpeedMps;
        const double ThrottleBodyTauS = FMath::Max(Gt3PowertrainConstants::MinThrottleTauS, PowertrainCfg.ThrottleBodyTauS);
        constexpr double LaunchPreloadMinPedal=.85;     // dimensionless, [Tuned] standstill launch-preload throttle threshold
        constexpr double LaunchPreloadMinBrake=.20;     // dimensionless, [Tuned] standstill launch-preload brake hold threshold
        constexpr double LaunchPreloadMaxSpeedMps=1.0;  // m/s, [Tuned] standstill launch-preload speed ceiling
        constexpr double LaunchPreloadThrottle=.70;     // dimensionless, [Tuned] throttle target during launch-RPM preload hold
        constexpr double AutoUpMinSpeedMps=2.0;         // m/s, [Tuned] minimum vehicle speed before auto-upshift above 1st
        constexpr double AutoUpGasMin=.10;              // dimensionless, [Tuned] light-throttle upshift map floor
        constexpr double AutoUpGasSpan=.65;             // dimensionless, [Tuned] throttle span scaling AutoUpMinRpm -> UpshiftRpm
        constexpr double AutoUpMinThrottle=.12;         // dimensionless, [Tuned] minimum throttle to trigger auto-upshift
        constexpr double AutoUpMaxBrake=.05;            // dimensionless, [Tuned] maximum brake pedal permitting auto-upshift
        constexpr double AutoDownOverRevMarginFrac=.90; // dimensionless, [Real/Tuned] conservative auto-downshift post-shift RPM ceiling
        constexpr double StandstillFirstGearSpeedMps=.5;// m/s, [Tuned] near-rest speed ceiling forcing automatic return to 1st
        constexpr double ShiftEngageMinTorqueScale=.25; // dimensionless, [Estimated] initial dog-ring engagement torque floor
        constexpr double IdleGainNmPerRpm=.35;          // N*m/RPM, [Tuned] proportional anti-stall idle air gain
        constexpr double IdleTorqueCapNm=140.;          // N*m, [Estimated] max idle air torque authority
        constexpr double ClutchLaunchWindowMinMps=10.;  // m/s, [Tuned] minimum launch-clutch evaluation speed window
        constexpr double ClutchLaunchWindowMarginMps=1.;// m/s, [Tuned] margin above LaunchClutchFullSpeedMps
        constexpr double ClutchLaunchEngageMinGas=.05;  // dimensionless, [Tuned] minimum gas to engage launch clutch
        constexpr double ClutchLaunchRpmMargin=150.;    // RPM, [Tuned] RPM margin above IdleRpm for launch clutch bite onset
        constexpr double ClutchLaunchSpeedStartMps=.5;  // m/s, [Tuned] road-speed onset for full launch clutch lockup blend
        constexpr double BurnoutClutchMinSpanRpm=800.;  // RPM, [Tuned] minimum RPM span from LaunchClutchEngageRpm to full burnout lock
        constexpr double LaunchClutchBaseRpmCap=.85;    // dimensionless, [Tuned] partial slip cap during normal launch bite
        constexpr double AntiStallIdleLowFrac=.75;      // dimensionless, [Tuned] standstill anti-stall clutch open RPM fraction
        constexpr double AntiStallIdleHighFrac=1.25;    // dimensionless, [Tuned] standstill anti-stall clutch closed RPM fraction
        constexpr double RollingAntiStallEntryFrac=1.10;// dimensionless, [Tuned] rolling coast anti-stall check threshold
        constexpr double RollingAntiStallLowFrac=.70;   // dimensionless, [Tuned] rolling coast anti-stall open RPM fraction
        constexpr double RollingAntiStallHighFrac=1.15; // dimensionless, [Tuned] rolling coast anti-stall closed RPM fraction
        constexpr double ClutchEngageTauS=.045;         // s, [Estimated] sintered multi-plate clutch engagement time constant
        constexpr double ClutchDisengageTauS=.020;      // s, [Estimated] fast hydraulic clutch disengagement time constant
        constexpr double MinEngineInertiaKgM2=.10;      // kg*m^2, [Estimated] minimum physical crankshaft inertia guard
        constexpr double ClutchSpringMinDtS=.008;       // s, [Estimated] semi-implicit clutch spring stiffness dt floor
        constexpr double ClutchFeedForwardFactor=.85;   // dimensionless, [Estimated] crank-to-clutch torque feedforward fraction
        constexpr double UpshiftClutchCapFactor=1.08;   // dimensionless, [Estimated] post-upshift dog-ring positive inertia ceiling multiplier
        constexpr double UpshiftClutchMinNm=40.;        // N*m, [Estimated] post-upshift dog-ring minimum positive torque floor
        constexpr double EngineMinCrankRpm=900.;        // RPM, [Estimated] crankshaft anti-stall lower speed clamp
        constexpr double EngineOverSpeedMarginRpm=120.; // RPM, [Estimated] crankshaft numerical overspeed ceiling above redline
        constexpr double MinTurboOffBoostFrac=.50;      // dimensionless, [Real/Estimated] minimum off-boost NA torque floor
        constexpr double MinActiveShiftDurationS=1.e-4; // s, [Estimated] division guard for normalized shift phase progress
        const FGt3DiffProfile& DiffProf = FGt3DiffTable::Find(Prof.VehicleId);
        const double LsdLockCapNm = DiffProf.LockCapNm;

        // Data-driven per-vehicle ICE full-load PCHIP torque curve (zero-alloc per-vehicle fallback).
        const FEngineTorqueCurve& TorqueCurve = ResolveEngineTorqueCurve(Prof);
        auto IceCombustionTorque=[&TorqueCurve](double Rpm) -> double
        {
            return TorqueCurve.Evaluate(Rpm);
        };

        const double TwoPi=UE_DOUBLE_PI*2.;
        const double RpmToRadS=TwoPi/SimConstants::SecondsPerMin;
        const double RadSToRpm=SimConstants::SecondsPerMin/TwoPi;
        const double Vrear=.5*(C[2].SpeedMps+C[3].SpeedMps);
        const double AbsV=FMath::Abs(Vrear);
        const bool bLaunchPreload=!VS.bStartHold
            && (RawPedal>LaunchPreloadMinPedal && Stop>LaunchPreloadMinBrake && AbsV<LaunchPreloadMaxSpeedMps);
        auto GearRatioAt=[&](int32 G) -> double
        {
            if (G==0) return 0.;
            if (G<0) return -FMath::Max(1.,Prof.ReverseRatio);
            return Prof.GearRatios[FMath::Clamp(G,1,6)-1];
        };
        auto WheelRpmForGear=[&](int32 G) -> double
        {
            const double R=FMath::Abs(GearRatioAt(G));
            return R>SimConstants::RatioEps ? AbsV*R*Prof.FinalDrive*RadSToRpm/RearWheelRadius : 0.;
        };

        // 1. Advance shift ECU timers & process manual / automatic shift logic.
        if (VS.bStartHold)
        {
            // Standing-start hold: lock pre-selected 1st gear with clutch open,
            // suppress paddle & auto shifts so the driver cannot accidentally shift
            // into neutral or higher gears before lights-out.
            VS.Gear=1;
            VS.PendingGear=1;
            VS.PendingShiftRequest=0;
            VS.AdvisoryShiftRequest=0;
            VS.ShiftCutTimer=0.;
            VS.ShiftBlipTimer=0.;
            VS.ShiftEngageTimer=0.;
            VS.DownshiftSyncTimer=0.;
            VS.DownshiftTorqueRampTimer=0.;
            VS.ShiftTimer=0.;
            VS.BlipThrottle=0.;
            VS.bOverRevProtected=false;
        }
        else
        {
        VS.ShiftCooldown=FMath::Max(0.,VS.ShiftCooldown-Dt);
        VS.ManualShiftHoldTimer=FMath::Max(0.,VS.ManualShiftHoldTimer-Dt);
        VS.bOverRevProtected=false;

        // Pending shift completion (dog-ring engagement after cut or blip).
        if (VS.ShiftCutTimer>0.)
        {
            VS.ShiftCutTimer=FMath::Max(0.,VS.ShiftCutTimer-Dt);
            if (VS.ShiftCutTimer<=0.)
            {
                VS.Gear=VS.PendingGear;
                VS.ShiftEngageTimer=ShiftEngageDurationS;
                VS.DownshiftSyncTimer=0.;
                VS.DownshiftTorqueRampTimer=0.;
                ++VS.ShiftEvents;
            }
        }
        if (VS.ShiftBlipTimer>0.)
        {
            VS.ShiftBlipTimer=FMath::Max(0.,VS.ShiftBlipTimer-Dt);
            const double BlipTargetRpm=WheelRpmForGear(VS.PendingGear);
            const double BlipErr=BlipTargetRpm-VS.EngineRpm;
            // Closed-loop proportional rev-match: match target gear RPM cleanly
            // and engage as soon as crank speed arrives within tolerance (or
            // crosses target on coarser unit-test timesteps without skipping
            // past the +/-60 rpm window).
            VS.BlipThrottle=FMath::Clamp(BlipErr/BlipPropBandRpm,0.,1.);
            if (VS.ShiftBlipTimer<=0. || BlipErr<=BlipMatchTolRpm)
            {
                VS.ShiftBlipTimer=0.;
                VS.Gear=VS.PendingGear;
                VS.ShiftEngageTimer=ShiftEngageDurationS;
                VS.DownshiftSyncTimer=DownshiftSyncDurationS;
                VS.DownshiftTorqueRampTimer=DownshiftTorqueRampDurationS;
                VS.BlipThrottle=0.;
                ++VS.ShiftEvents;
            }
        }
        if (VS.ShiftEngageTimer>0.)
            VS.ShiftEngageTimer=FMath::Max(0.,VS.ShiftEngageTimer-Dt);
        if (VS.DownshiftSyncTimer>0.)
            VS.DownshiftSyncTimer=FMath::Max(0.,VS.DownshiftSyncTimer-Dt);
        if (VS.DownshiftTorqueRampTimer>0.)
            VS.DownshiftTorqueRampTimer=FMath::Max(0.,VS.DownshiftTorqueRampTimer-Dt);
        VS.ShiftTimer=FMath::Max(VS.ShiftCutTimer,VS.ShiftBlipTimer);

        const bool bShiftInFlight=(VS.ShiftCutTimer>0. || VS.ShiftBlipTimer>0.);
        auto StartShift=[&](int32 TargetGear,bool bManual) -> bool
        {
            TargetGear=FMath::Clamp(TargetGear,-1,6);
            if (TargetGear==VS.Gear || bShiftInFlight) return false;
            if (TargetGear<0 && AbsV>=ReverseEngageMaxSpeedMps) return false;
            if (TargetGear>0 && Vrear<=-ForwardFromReverseMaxSpeedMps) return false;
            const bool bEmergencyRedline=(TargetGear>VS.Gear && VS.EngineRpm>=Prof.RedlineRpm-AutoShiftRedlineBypassRpm);
            const double Cooldown=(bManual || bEmergencyRedline) ? ManualShiftCooldownS : AutoShiftCooldownS;
            if (TargetGear<=0 || (VS.Gear<=0 && TargetGear==1))
            {
                VS.Gear=TargetGear;
                VS.PendingGear=TargetGear;
                VS.ShiftCooldown=Cooldown;
                if (bManual) VS.ManualShiftHoldTimer=ManualShiftHoldS;
                return true;
            }
            if (TargetGear>VS.Gear)
            {
                if (TargetGear>1 && AbsV<AutoUpMinSpeedMps && VS.Gear>=1 && !bManual) return false;
                VS.PendingGear=TargetGear;
                // Physics 1.0 SSOT: FShiftTuning::ShiftCutDurationS governs upshift ignition-cut duration directly
                // (eliminates legacy Clamp(Prof.ShiftTimeS, ..., ShiftCutDurationS) silent truncation).
                VS.ShiftCutTimer=ShiftCutDurationS;
                VS.ShiftCooldown=Cooldown;
                if (bManual) VS.ManualShiftHoldTimer=ManualShiftHoldS;
                return true;
            }
            if (TargetGear>=1)
            {
                const double PostRpm=WheelRpmForGear(TargetGear);
                if (PostRpm>Prof.RedlineRpm*OverRevGuardFrac)
                {
                    VS.bOverRevProtected=true;
                    return false;
                }
                VS.PendingGear=TargetGear;
                VS.ShiftBlipTimer=ShiftBlipDurationS;
                const double Deficit=FMath::Max(0.,PostRpm-VS.EngineRpm);
                VS.BlipThrottle=FMath::Clamp(Deficit/BlipPropBandRpm,0.,1.);
                VS.ShiftCooldown=Cooldown;
                if (bManual) VS.ManualShiftHoldTimer=ManualShiftHoldS;
                return true;
            }
            VS.Gear=TargetGear;
            VS.PendingGear=TargetGear;
            VS.ShiftCooldown=Cooldown;
            if (bManual) VS.ManualShiftHoldTimer=ManualShiftHoldS;
            return true;
        };

        // Consume manual paddle shift request (+1 up, -1 down) first, then optional
        // AI/ECU advisory shift request (which obeys auto-shift safety/over-rev guards
        // and does NOT lock ManualShiftHoldTimer).
        const int32 ManReq=VS.PendingShiftRequest;
        VS.PendingShiftRequest=0;
        const int32 AdvReq=VS.AdvisoryShiftRequest;
        VS.AdvisoryShiftRequest=0;
        const bool bHighLatG=FMath::Abs(VS.AssistLateralAccelMps2)>AutoShiftLatGInhibitMps2;
        const bool bPowerOnThrottle=(Gas>AutoDownThrottleInhibit);
        const bool bCornerDownAllowed=bPowerOnThrottle
            ? (VS.EngineRpm<PowerLugRpm)
            : (!bHighLatG || Stop>AutoDownLatGBrakeBypass || VS.EngineRpm<AutoDownLugRpm);
        if (ManReq!=0 && !bShiftInFlight)
        {
            int32 Want=VS.Gear;
            if (ManReq<0)
            {
                // P0-3: Allow manual downshift to Reverse (-1) from Neutral (0) or 1st (1)
                // when vehicle speed is below ReverseEngageMaxSpeedMps (2.5 m/s).
                if ((VS.Gear==0 || VS.Gear==1) && AbsV<ReverseEngageMaxSpeedMps)
                    Want=-1;
                else
                    Want=FMath::Clamp(VS.Gear-1,0,6);
            }
            else
            {
                if (VS.Gear==-1)
                    Want=(AbsV<ForwardFromReverseMaxSpeedMps) ? 1 : 0;
                else
                    Want=FMath::Clamp(VS.Gear+1,0,6);
            }
            StartShift(Want,true);
        }
        else if (AdvReq!=0 && !VS.bManualShiftMode && !bShiftInFlight && VS.ShiftCooldown<=0. && VS.ManualShiftHoldTimer<=0.)
        {
            const int32 Want=FMath::Clamp(VS.Gear+FMath::Sign(AdvReq),1,6);
            const bool bAdvUp=(Want>VS.Gear);
            const bool bNearRedline=VS.EngineRpm>=Prof.RedlineRpm-AutoShiftRedlineBypassRpm;
            const bool bAdvSafe=bAdvUp
                ? (!bHighLatG || bNearRedline)
                : bCornerDownAllowed;
            if (bAdvSafe)
                StartShift(Want,false);
        }
        else if (!VS.bManualShiftMode && !bShiftInFlight && VS.ShiftCooldown<=0. && VS.ManualShiftHoldTimer<=0.)
        {
            // P0-3: Only auto-engage 1st from Neutral (0); never kick Reverse (-1) into 1st!
            if (VS.Gear==0 && (Gas>AutoFirstFromNeutralGasThreshold || bLaunchPreload))
            {
                VS.Gear=1; VS.PendingGear=1;
            }
            else if (VS.Gear>=1)
            {
                const double UpThresh=FMath::Lerp(AutoUpMinRpm,Prof.UpshiftRpm,
                    FMath::Clamp((Gas-AutoUpGasMin)/AutoUpGasSpan,0.,1.));
                const double BaseDownThresh=FMath::Lerp(AutoDownBaseRpm,AutoDownBrakeRpm,FMath::Clamp(Stop,0.,1.));
                const double CoastBrakeDownThresh=BaseDownThresh-(bHighLatG ? AutoDownHysteresisRpm : 0.);
                double DownThresh=bPowerOnThrottle ? PowerLugRpm : CoastBrakeDownThresh;
                // P1-3: Use per-vehicle redline/ratio-matched AutoDownFirstGearRpm.
                if (VS.Gear==2) DownThresh=FMath::Min(DownThresh,ShiftCfg.AutoDownFirstGearRpm);
                const double MaxRearSpinSlip=VS.bWheelDynamics
                    ? FMath::Max(FMath::Max(0.,VS.WheelSlipMeasured[2]),FMath::Max(0.,VS.WheelSlipMeasured[3]))
                    : 0.;
                const bool bWheelspinHoldUp=(MaxRearSpinSlip>AutoUpWheelspinHoldKappa && AbsV<AutoUpWheelspinHoldMaxSpeedMps)
                    || (bHighLatG && MaxRearSpinSlip>RevFlareSlipOnset);
                const bool bNearRedline=(VS.EngineRpm>=Prof.RedlineRpm-AutoShiftRedlineBypassRpm) && !bWheelspinHoldUp;
                if (VS.Gear<6 && VS.EngineRpm>=UpThresh && Gas>AutoUpMinThrottle && Stop<AutoUpMaxBrake && (!bHighLatG || bNearRedline) && !bWheelspinHoldUp)
                    StartShift(VS.Gear+1,false);
                else if (VS.Gear>1 && VS.EngineRpm<DownThresh && WheelRpmForGear(VS.Gear-1)<Prof.RedlineRpm*AutoDownOverRevMarginFrac &&
                    bCornerDownAllowed)
                    StartShift(VS.Gear-1,false);
                else if (VS.Gear>1 && AbsV<StandstillFirstGearSpeedMps && WheelRpmForGear(VS.Gear)<Prof.IdleRpm)
                {
                    VS.Gear=1; VS.PendingGear=1;
                }
            }
        }
        }

        // 2. Per-car progressive DBW throttle map + continuous brake priority + rev-match blip.
        const double Gt3RawDemand = PowertrainCfg.EvaluateThrottleMap(RawPedal);
        const double Gt3Demand = PowertrainCfg.EvaluateThrottleMap(Gas);
        double TargetThrottle=0.;
        if (VS.bStartHold)
            TargetThrottle=Gt3RawDemand;
        else if (VS.ShiftBlipTimer>0.)
            TargetThrottle=VS.BlipThrottle;
        else if (bLaunchPreload)
            TargetThrottle=VS.EngineRpm<LaunchPreloadRpm ? LaunchPreloadThrottle : 0.;
        else
            TargetThrottle=Gt3Demand;
        const double EffThrTau=VS.ShiftBlipTimer>0. ? BlipThrottleTauS : ThrottleBodyTauS;
        const double ThrAlpha=1.-FMath::Exp(-Dt/EffThrTau);
        VS.EngineThrottle+=(TargetThrottle-VS.EngineThrottle)*ThrAlpha;

        // 3. Bosch MS6.4 soft-retard + rhythmic 32 Hz FIA rev limiter (reviving VS.LimiterPhase),
        //    shift cut, idle control & physical mechanical-friction + pumping-loss coast braking.
        const double SoftOnsetRpm = Prof.RedlineRpm - Gt3LimiterSoftBandRpm;
        const double HardEngageRpm = Prof.RedlineRpm - Gt3LimiterHardEngageMarginRpm;
        const double HardReleaseRpm = Prof.RedlineRpm - Gt3LimiterHardReleaseBandRpm;
        if (VS.EngineRpm >= HardEngageRpm)
            VS.bLimiterActive = true;
        else if (VS.EngineRpm <= HardReleaseRpm)
            VS.bLimiterActive = false;

        double LimiterScale = 1.;
        if (VS.bLimiterActive)
        {
            VS.LimiterPhase += Dt * Gt3LimiterFreqHz;
            if (VS.LimiterPhase >= 1.)
                VS.LimiterPhase -= FMath::FloorToDouble(VS.LimiterPhase);
            if (VS.EngineRpm >= Prof.RedlineRpm + Gt3LimiterOverSpeedCutRpm)
                LimiterScale = 0.;
            else if (VS.LimiterPhase < Gt3LimiterCutDutyCycle)
                LimiterScale = 0.;
            else
                LimiterScale = Gt3LimiterPulseFireScale;
        }
        else
        {
            if (VS.EngineRpm < SoftOnsetRpm)
                VS.LimiterPhase = 0.;
            if (VS.EngineRpm > SoftOnsetRpm)
            {
                const double SoftFrac = FMath::SmoothStep(SoftOnsetRpm, HardEngageRpm, VS.EngineRpm);
                LimiterScale = FMath::Lerp(1., Gt3LimiterSoftMinScale, SoftFrac);
            }
        }

        double ShiftTorqueScale=1.;
        if (VS.ShiftCutTimer>0.)
        {
            ShiftTorqueScale=0.;
        }
        else if (VS.ShiftEngageTimer>0.)
        {
            const double Prog=1.-FMath::Clamp(VS.ShiftEngageTimer/ShiftEngageDurationS,0.,1.);
            ShiftTorqueScale=FMath::Lerp(ShiftEngageMinTorqueScale,1.,FMath::SmoothStep(0.,1.,Prog));
        }

        const double IdleError=FMath::Max(0.,Prof.IdleRpm-VS.EngineRpm);
        double IdleFeedForwardNm=0.;
        if (VS.bStartHold)
        {
            const double IdleBaseDragNm = PowertrainCfg.EvaluateCoastDragNm(Prof.IdleRpm, VS.EngineThrottle);
            const double Taper=1.-FMath::SmoothStep(Prof.IdleRpm,Prof.IdleRpm+StartHoldIdleFeedForwardBandRpm,VS.EngineRpm);
            IdleFeedForwardNm=IdleBaseDragNm*Taper;
        }
        const double IdleTorque=FMath::Clamp(IdleFeedForwardNm+IdleError*IdleGainNmPerRpm,0.,IdleTorqueCapNm);

        const double FrictionTorqueNm = PowertrainCfg.EvaluateCoastDragNm(VS.EngineRpm, VS.EngineThrottle);

        // Wave 1B deterministic first-order twin-turbocharger boost ODE (active strictly when
        // Prof.bTurbocharged == true; NA engines keep BoostTorqueScale == 1.0 with zero overhead).
        double BoostTorqueScale=1.;
        if (Prof.bTurbocharged)
        {
            const double ExhaustFlow=FMath::SmoothStep(Prof.TurboSpoolStartRpm,Prof.TurboSpoolFullRpm,VS.EngineRpm);
            const double TargetBoost=FMath::Clamp(VS.EngineThrottle,0.,1.)*ExhaustFlow*LimiterScale;
            const double BaseTau=(TargetBoost>VS.TurboBoostNorm)
                ? (Prof.TurboSpoolTauS/FMath::Max(TurboMinSpoolFlowScale,ExhaustFlow))
                : ((VS.ShiftCutTimer>0.) ? (Prof.TurboDumpTauS*TurboShiftCutDumpTauScale) : Prof.TurboDumpTauS);
            const double BoostAlpha=1.-FMath::Exp(-Dt/FMath::Max(MinActiveShiftDurationS,BaseTau));
            VS.TurboBoostNorm=FMath::Clamp(VS.TurboBoostNorm+(TargetBoost-VS.TurboBoostNorm)*BoostAlpha,0.,1.);
            BoostTorqueScale=FMath::Lerp(FMath::Clamp(Prof.TurboOffBoostTorqueFrac,MinTurboOffBoostFrac,1.),1.,VS.TurboBoostNorm);
        }
        else
        {
            VS.TurboBoostNorm=0.;
        }

        double RawCombTorqueNm=IceCombustionTorque(VS.EngineRpm)*BoostTorqueScale;
        if (ShiftCfg.FirstGearTorqueLimitNm>0. && VS.Gear==1)
            RawCombTorqueNm=FMath::Min(RawCombTorqueNm,ShiftCfg.FirstGearTorqueLimitNm);
        const double CombTorqueNm=RawCombTorqueNm*VS.EngineThrottle*LimiterScale*ShiftTorqueScale;
        double NetEngineTorqueNm=CombTorqueNm+IdleTorque-FrictionTorqueNm;
        // Active ECU upshift crank synchronization: decelerate crank smoothly
        // toward target gear speed during the 42 ms cut so dog engagement has
        // minimal RPM mismatch and zero harsh flywheel-slam jerk.
        if (VS.ShiftCutTimer>0.)
        {
            const double TargetOmega=WheelRpmForGear(VS.PendingGear)*RpmToRadS;
            const double ExcessOmega=FMath::Max(0.,VS.EngineRpm*RpmToRadS-TargetOmega);
            NetEngineTorqueNm-=UpSyncGainNmPerRadS*ExcessOmega;
        }

        // 4. Race clutch coupling & crankshaft rotational ODE (I_e * d(omega_e)/dt).
        // When driven wheels spin above RevFlareSlipOnset, smoothly couple ShaftOmega to
        // physical driven-axle WheelOmega via an unconditionally A-stable 2-DOF reduced-inertia
        // update (exact bit-identical road-coupled path when MaxDrivenPosSlip <= RevFlareSlipOnset).
        const double GearRatio=GearRatioAt(VS.Gear);
        const double TotalRatio=GearRatio*Prof.FinalDrive;
        const double AbsTotalRatio=FMath::Abs(TotalRatio);
        const double RoadOmegaAvg=.5*(C[2].SpeedMps+C[3].SpeedMps)/RearWheelRadius;
        double PhysWheelOmegaSum=0.;
        double MinDrivenPosSlip=SimConstants::CrankInfinitySlipInit;
        int32 DrivenCount=0;
        for (int32 I=0; I<4; ++I)
        {
            if (!Prof.IsDrivenWheel(I)) continue;
            const double CornerR=FMath::Max(SimConstants::MinSlipDenomMps,Prof.WheelRadiusForCorner(I));
            const double WOmega=(VS.bWheelDynamics && VS.WheelDynInitialized[I])
                ? VS.WheelOmega[I]
                : (C[I].SpeedMps/CornerR);
            PhysWheelOmegaSum+=WOmega;
            ++DrivenCount;
            if (VS.bWheelDynamics)
                MinDrivenPosSlip=FMath::Min(MinDrivenPosSlip,FMath::Max(0.,VS.WheelSlipMeasured[I]));
        }
        if (DrivenCount<=0 || !VS.bWheelDynamics) MinDrivenPosSlip=0.;
        const double PhysWheelOmegaAvg=(DrivenCount>0) ? (PhysWheelOmegaSum/double(DrivenCount)) : RoadOmegaAvg;
        // Engage 2-DOF wheel-coupled rev-flare once ALL driven wheels on the axle break
        // traction (true two-wheel burnout / drift). Single inside-wheel spin in a corner
        // keeps full crank torque flowing through the Drexler LSD to the loaded outside wheel.
        const double SpinCoupleBlend=(VS.bWheelDynamics && !VS.bPhysicsCompat && !VS.bStartHold)
            ? FMath::SmoothStep(RevFlareSlipOnset,RevFlareSlipFull,MinDrivenPosSlip)
            : 0.;
        Gt3SpinCoupleBlend=SpinCoupleBlend;
        const double WheelOmegaAvg=FMath::Lerp(RoadOmegaAvg,PhysWheelOmegaAvg,SpinCoupleBlend);
        const double ShaftOmega=WheelOmegaAvg*TotalRatio;
        const double ShaftRpm=FMath::Abs(ShaftOmega)*RadSToRpm;
        const FGt3DrivelineProfile& DrivelineProf = FGt3DrivelineTable::Find(Prof.VehicleId);

        double TargetClutch=1.;
        // Pneumatic dog-ring upshift keeps clutch engaged (ignition cut unloads dogs);
        // only neutral, standing-start hold, launch preload, and downshift rev-match blip open the clutch.
        if (VS.bStartHold || VS.Gear==0 || bLaunchPreload || VS.ShiftBlipTimer>0.)
            TargetClutch=0.;
        else if (AbsV<FMath::Max(ClutchLaunchWindowMinMps,LaunchClutchFullSpeedMps+ClutchLaunchWindowMarginMps)
            && (VS.Gear==1 || VS.Gear==-1))
        {
            if (Gas>ClutchLaunchEngageMinGas)
            {
                // Progressive launch clutch engagement with RPM & road speed.
                const double RpmEngage=FMath::SmoothStep(Prof.IdleRpm+ClutchLaunchRpmMargin,LaunchClutchEngageRpm,VS.EngineRpm);
                const double SpdEngage=FMath::SmoothStep(ClutchLaunchSpeedStartMps,LaunchClutchFullSpeedMps,AbsV);
                const bool bTcOffForBurnout=(!VS.bAssists || VS.AssistConfig.TcLevel<=SimConstants::RatioEps);
                const double BurnoutFullLock=(Gas>BurnoutClutchFullLockGas && bTcOffForBurnout)
                    ? FMath::SmoothStep(LaunchClutchEngageRpm,FMath::Max(BurnoutClutchFullLockRpm,LaunchClutchEngageRpm+BurnoutClutchMinSpanRpm),VS.EngineRpm)
                    : 0.;
                const double RpmEngageCap=FMath::Lerp(LaunchClutchBaseRpmCap,1.,BurnoutFullLock);
                TargetClutch=FMath::Clamp(FMath::Max(RpmEngage*RpmEngageCap,SpdEngage),0.,1.);
            }
            else
            {
                // Anti-stall disengagement near rest.
                TargetClutch=FMath::SmoothStep(Prof.IdleRpm*AntiStallIdleLowFrac,Prof.IdleRpm*AntiStallIdleHighFrac,ShaftRpm);
            }
        }
        else if (ShaftRpm<Prof.IdleRpm*RollingAntiStallEntryFrac && Gas<ClutchLaunchEngageMinGas)
        {
            TargetClutch=FMath::SmoothStep(Prof.IdleRpm*RollingAntiStallLowFrac,Prof.IdleRpm*RollingAntiStallHighFrac,ShaftRpm);
        }
        if (VS.bStartHold)
        {
            VS.ClutchEngagement=0.;
        }
        else
        {
            const double ClutchTau=TargetClutch>VS.ClutchEngagement ? ClutchEngageTauS : ClutchDisengageTauS;
            VS.ClutchEngagement+=(TargetClutch-VS.ClutchEngagement)*(1.-FMath::Exp(-Dt/ClutchTau));
            VS.ClutchEngagement=FMath::Clamp(VS.ClutchEngagement,0.,1.);
        }

        const double EngineInertia=FMath::Max(MinEngineInertiaKgM2,Prof.EngineInertiaKgM2);
        const double OmegaEngine=VS.EngineRpm*RpmToRadS;
        const double ClutchCapNm=VS.ClutchEngagement*Prof.ClutchMaxTorqueNm;
        double ClutchTorqueNm=0.;
        if (AbsTotalRatio>SimConstants::RatioEps && ClutchCapNm>SimConstants::MilliEps && VS.ShiftCutTimer<=0.)
        {
            // Semi-implicit spring-damper clutch coupling: locks smoothly without
            // high-rate chatter at 30..1920 Hz while respecting physical slip cap.
            const double KClutch=EngineInertia/FMath::Max(Dt,ClutchSpringMinDtS);
            double RawClutch=KClutch*(OmegaEngine-ShaftOmega)+NetEngineTorqueNm*ClutchFeedForwardFactor;
            if (SpinCoupleBlend>SimConstants::RatioEps)
            {
                // Unconditionally A-stable 2-DOF reduced-inertia crank/axle coupling during
                // driven wheelspin: matches locked-clutch acceleration (T_e - T_road)/(I_e + I_a)
                // and decays relative slip monotonically by tau / (tau + Dt) at 30..1920 Hz.
                double EstRoadAxleNm=0.;
                for (int32 I=0; I<4; ++I)
                {
                    if (!Prof.IsDrivenWheel(I)) continue;
                    double EstFxN=0.;
                    if (bUseMF62)
                    {
                        const TourTireMF62::FMF62Params& MFP=(I<2) ? VS.TireMF62Front : VS.TireMF62Rear;
                        TourTireMF62::FMF62Input EstIn;
                        EstIn.LoadN=C[I].LoadN;
                        EstIn.SlipRatio=FMath::Clamp(VS.WheelSlipMeasured[I],
                            -TourTireMF62::Constants::MaxWheelSpinEvalKappa,
                            TourTireMF62::Constants::MaxWheelSpinEvalKappa);
                        EstIn.SlipAngleRad=AlphaEff[I];
                        EstIn.CamberRad=C[I].CamberRad;
                        EstIn.ForwardSpeedMps=C[I].SpeedMps;
                        EstIn.PressureKPa=VS.bThermal ? VS.Thermal3Zone[I].PressureKPa : MFP.NominalPressureKPa;
                        EstIn.SurfaceMuScale=MF62SurfaceMuScale[I];
                        EstIn.ThermalMuScale=MF62ThermalMuScale[I];
                        EstIn.RubberTempC=MF62RubberTempC[I];
                        EstIn.LooseSurfaceBlend=LooseBlend[I];
                        EstFxN=TourTireMF62::Evaluate(EstIn,MFP).FxN;
                    }
                    else
                    {
                        EstFxN=Capacity[I]*FMath::Clamp(VS.WheelSlideScale[I],SimConstants::MinSlideScale,1.);
                    }
                    const double CornerRadius=Prof.WheelRadiusForCorner(I);
                    const double Dir=C[I].SpeedMps>=0. ? 1. : -1.;
                    const double BrakeNm=Dir*FMath::Max(0.,FMath::IsFinite(Out.Wheel[I].BrakeTotalTorqueNm)
                        ? Out.Wheel[I].BrakeTotalTorqueNm : 0.);
                    EstRoadAxleNm+=EstFxN*CornerRadius+BrakeNm+Out.Wheel[I].RollingN*CornerRadius;
                }
                const double Eff=FMath::Max(SimConstants::MinDrivetrainEff,Prof.DrivetrainEfficiency);
                const double DrivenBareIw=(VS.bGearReflectedInertia && !VS.bPhysicsCompat)
                    ? DrivelineProf.RearWheelInertiaKgM2
                    : FSpec::WheelInertiaKgM2;
                const double AxleInertiaCrank=(double(FMath::Max(1,DrivenCount))*DrivenBareIw)
                    /FMath::Max(1.,Eff*AbsTotalRatio*AbsTotalRatio);
                const double SumInertia=EngineInertia+AxleInertiaCrank;
                const double ReducedInertia=(EngineInertia*AxleInertiaCrank)/FMath::Max(SimConstants::RatioEps,SumInertia);
                const double RoadTorqueCrank=EstRoadAxleNm/(Eff*TotalRatio);
                const double KClutch2Dof=ReducedInertia/FMath::Max(SimConstants::RatioEps,ClutchSyncTauS+Dt);
                const double RawClutch2Dof=KClutch2Dof*(OmegaEngine-ShaftOmega)
                    +(AxleInertiaCrank*NetEngineTorqueNm+EngineInertia*RoadTorqueCrank)/FMath::Max(SimConstants::RatioEps,SumInertia);
                RawClutch=FMath::Lerp(RawClutch,RawClutch2Dof,SpinCoupleBlend);
            }
            // During dog-ring re-engagement after an upshift cut, cap positive
            // inertial torque to the ramped combustion torque (which already
            // includes ShiftTorqueScale) so flywheel excess never slams the axle.
            if (VS.ShiftEngageTimer>0. && RawClutch>0.)
                RawClutch=FMath::Min(RawClutch,FMath::Max(CombTorqueNm*UpshiftClutchCapFactor,UpshiftClutchMinNm));
            // Symmetric downshift negative inertia cap: smoothly ramp engine-braking
            // re-engagement via ShiftTorqueScale during dog engagement, then hold the
            // steady back-torque ceiling through DownshiftSyncTimer so ShiftEngageTimer
            // expiry never drops the cap abruptly while EngineRpm finishes syncing.
            if ((VS.ShiftEngageTimer>0. || VS.DownshiftSyncTimer>0.) && RawClutch<0.)
            {
                const double NegScale=(VS.ShiftEngageTimer>0.) ? ShiftTorqueScale : 1.;
                const double NegCapNm=FMath::Max(FrictionTorqueNm*DownshiftClutchCapFactor,DownshiftClutchMinNm)
                    *NegScale;
                RawClutch=FMath::Max(RawClutch,-NegCapNm);
            }
            // Continuous brake priority: attenuate positive forward drive torque
            // smoothly over [0.04, 0.12] and enforce strictly <= 0 above 0.12
            // (engine braking < 0 stays active).
            if (RawClutch>0. && ThrottleAuth<1.)
                RawClutch*=ThrottleAuth;
            ClutchTorqueNm=FMath::Clamp(RawClutch,-ClutchCapNm,ClutchCapNm);
        }
        const double NextOmegaEngine=FMath::Clamp(
            OmegaEngine+(NetEngineTorqueNm-ClutchTorqueNm)*Dt/EngineInertia,
            EngineMinCrankRpm*RpmToRadS,(Prof.RedlineRpm+EngineOverSpeedMarginRpm)*RpmToRadS);
        VS.EngineRpm=NextOmegaEngine*RadSToRpm;
        VS.EngineTorqueNm=FMath::Max(0.,CombTorqueNm);

        if (VS.bStartHold)
        {
            // Disengaged driveline during standing-start hold: zero axle thrust,
            // zero wheel slip & zero tread wear while preserving V10 free-rev telemetry.
            VS.LastAxleTorqueNm=0.;
            VS.LsdLockTorqueNm=0.;
            VS.DrivelineTorsion.Reset();
            for (int32 I=0; I<4; ++I)
            {
                FWheel& W=Out.Wheel[I];
                TourTire::FTireState& TS=VS.Tire[I];
                W.DriveN=0.;
                W.BrakeN=0.;
                W.RollingN=0.;
                W.RegenN=0.;
                W.Fx=0.;
                W.LateralN=0.;
                W.CombinedG=0.;
                W.Qx=0.;
                W.Qy=0.;
                W.AlignTorqueNm=0.;
                W.SlipRatio=0.;
                W.TreadMps=0.;
                W.TcCutPerWheel=0.;
                W.DriveCutPerWheel=0.;
                W.WheelDriveTorqueRequestNm=0.;
                VS.WheelDriveTorqueRequestNm[I]=0.;
                TS.RelaxKappa=0.;
                TS.RelaxAlpha=0.;
                W.RelaxKappa=0.;
                W.RelaxAlphaRad=0.;
                W.SlipAngleEffRad=0.;
                const TourTireMF62::FMF62Params& HoldMFP=(I<2) ? VS.TireMF62Front : VS.TireMF62Rear;
                const double HoldPressMuY=(bUseMF62 && VS.bThermal)
                    ? TourTireMF62::EvaluatePressureGripScaleY(VS.Thermal3Zone[I].PressureKPa,HoldMFP)
                    : 1.;
                W.MuScale=bUseMF62
                    ? (ThermalScale[I]*WearScale[I]*HoldPressMuY)
                    : (ThermalScale[I]*WearScale[I]*(VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.));
            }
            Out.DriveN=0.;
            Out.DriveW=0.;
            Out.BrakeN=0.;
            Out.RollingN=0.;
        }
        else
        {
        // 5. Rear-axle torque with unified overdamped 1-DOF elastic driveline (Physics 1.4 Pillar 1A),
        // TC/Launch cuts, and mechanical RWD Drexler LSD.
        const double MaxDownshiftAxleRateNmPerS=DownshiftMaxAccelRateMps3*Prof.MassKg*RearWheelRadius;
        double AxleTorqueNm=0.;
        if (VS.bElasticDriveline && !VS.bPhysicsCompat)
        {
            const double NomGearRatio=(AbsTotalRatio>SimConstants::RatioEps)
                ? AbsTotalRatio
                : (Prof.GearRatios[1]*Prof.FinalDrive);
            const double IeAxle=FMath::Max(Gt3DrivelineMinReducedInertiaKgM2,
                FMath::Max(SimConstants::MinDrivetrainEff,Prof.DrivetrainEfficiency)*EngineInertia*NomGearRatio*NomGearRatio);
            const double IwAxle=2.*DrivelineProf.RearWheelInertiaKgM2;
            const double ReducedAxleI=(IeAxle*IwAxle)/FMath::Max(SimConstants::TinyEps,IeAxle+IwAxle);

            double TargetAxleTorqueNm=0.;
            if (AbsTotalRatio>SimConstants::RatioEps && VS.ShiftBlipTimer<=0. && VS.ShiftCutTimer<=0.)
            {
                TargetAxleTorqueNm=ClutchTorqueNm*TotalRatio*Prof.DrivetrainEfficiency;
                const bool bReverse=(VS.Gear==-1);
                const bool bDrivingTorque=bReverse ? (TargetAxleTorqueNm<0.) : (TargetAxleTorqueNm>0.);
                if (bDrivingTorque)
                {
                    const double RearCut=FMath::Max(AOut.DriveCut[2],AOut.DriveCut[3]);
                    const double LScale=FMath::Clamp(AOut.LaunchScale,0.,1.);
                    TargetAxleTorqueNm*=FMath::Clamp(1.-RearCut,0.,1.)*LScale;
                }
                else
                {
                    TargetAxleTorqueNm*=FMath::SmoothStep(EngineBrakeStandstillFadeStartMps,EngineBrakeStandstillFadeEndMps,AbsV);
                }
            }
            const double ElasticAxleTorqueNm=StepTorsionalDriveline(
                VS.DrivelineTorsion, TargetAxleTorqueNm,
                DrivelineProf.TorsionalStiffnessNmPerRad,
                DrivelineProf.TorsionalDampingRatio,
                ReducedAxleI, Dt);
            if (AbsTotalRatio<=SimConstants::RatioEps)
            {
                AxleTorqueNm=0.;
            }
            else if (VS.ShiftCutTimer>0.)
            {
                AxleTorqueNm=FMath::Max(0.,ElasticAxleTorqueNm);
            }
            else if (VS.ShiftBlipTimer>0.)
            {
                AxleTorqueNm=(VS.LastAxleTorqueNm>0. && Stop<=BrakePriorityStart)
                    ? FMath::Max(ElasticAxleTorqueNm,VS.LastAxleTorqueNm-MaxDownshiftAxleRateNmPerS*Dt)
                    : ElasticAxleTorqueNm;
            }
            else
            {
                AxleTorqueNm=ElasticAxleTorqueNm;
            }
            // Bosch-style post-downshift positive driveline anti-shunt slew guard (zero-windup sync).
            if (VS.DownshiftTorqueRampTimer>0. && VS.ShiftBlipTimer<=0. && VS.ShiftCutTimer<=0.)
            {
                const double MaxStepNm=MaxDownshiftAxleRateNmPerS*Dt;
                double ClampedTorqueNm=AxleTorqueNm;
                if (ClampedTorqueNm>VS.LastAxleTorqueNm && ClampedTorqueNm>0.)
                    ClampedTorqueNm=FMath::Min(ClampedTorqueNm,VS.LastAxleTorqueNm+MaxStepNm);
                else if (VS.LastAxleTorqueNm>0. && ClampedTorqueNm<VS.LastAxleTorqueNm && Stop<=BrakePriorityStart)
                    ClampedTorqueNm=FMath::Max(ClampedTorqueNm,VS.LastAxleTorqueNm-MaxStepNm);
                if (ClampedTorqueNm!=AxleTorqueNm)
                {
                    AxleTorqueNm=ClampedTorqueNm;
                    VS.DrivelineTorsion.TwistRad=FMath::Clamp(
                        AxleTorqueNm/FMath::Max(Gt3DrivelineMinStiffnessNmPerRad,DrivelineProf.TorsionalStiffnessNmPerRad),
                        -Gt3DrivelineMaxTwistRad,Gt3DrivelineMaxTwistRad);
                    VS.DrivelineTorsion.TwistVelRadS=0.;
                }
            }
            // Honor strict full brake priority (Stop >= BrakePriorityFull => ThrottleAuth == 0):
            // RawClutch already applied continuous ThrottleAuth over [0.04, 0.12], so only clamp
            // residual positive elastic stored torque once full brake priority is engaged.
            if (AxleTorqueNm>0. && ThrottleAuth<=SimConstants::TinyEps)
            {
                AxleTorqueNm=0.;
            }
        }
        else if (AbsTotalRatio>SimConstants::RatioEps)
        {
            if (VS.ShiftBlipTimer>0.)
            {
                const double UnloadDecay=VS.LastAxleTorqueNm*FMath::Exp(-Dt/ShiftBlipUnloadTauS);
                AxleTorqueNm=(VS.LastAxleTorqueNm>0. && Stop<=BrakePriorityStart)
                    ? FMath::Max(UnloadDecay,VS.LastAxleTorqueNm-MaxDownshiftAxleRateNmPerS*Dt)
                    : UnloadDecay;
            }
            else if (VS.ShiftCutTimer>0.)
            {
                AxleTorqueNm=FMath::Max(0.,VS.LastAxleTorqueNm)*FMath::Exp(-Dt/ShiftBlipUnloadTauS);
            }
            else
            {
                AxleTorqueNm=ClutchTorqueNm*TotalRatio*Prof.DrivetrainEfficiency;
            }
            const bool bReverse = (VS.Gear == -1);
            const bool bDrivingTorque = bReverse ? (AxleTorqueNm < 0.) : (AxleTorqueNm > 0.);
            if (bDrivingTorque)
            {
                const double RearCut=FMath::Max(AOut.DriveCut[2],AOut.DriveCut[3]);
                const double LScale=FMath::Clamp(AOut.LaunchScale,0.,1.);
                AxleTorqueNm*=FMath::Clamp(1.-RearCut,0.,1.)*LScale;
            }
            else
            {
                AxleTorqueNm*=FMath::SmoothStep(EngineBrakeStandstillFadeStartMps,EngineBrakeStandstillFadeEndMps,AbsV);
            }
            if (VS.DownshiftTorqueRampTimer>0. && VS.ShiftBlipTimer<=0. && VS.ShiftCutTimer<=0.)
            {
                const double MaxStepNm=MaxDownshiftAxleRateNmPerS*Dt;
                if (AxleTorqueNm>VS.LastAxleTorqueNm && AxleTorqueNm>0.)
                    AxleTorqueNm=FMath::Min(AxleTorqueNm,VS.LastAxleTorqueNm+MaxStepNm);
                else if (VS.LastAxleTorqueNm>0. && AxleTorqueNm<VS.LastAxleTorqueNm && Stop<=BrakePriorityStart)
                    AxleTorqueNm=FMath::Max(AxleTorqueNm,VS.LastAxleTorqueNm-MaxStepNm);
                if (AxleTorqueNm>0. && ThrottleAuth<1.)
                    AxleTorqueNm*=ThrottleAuth;
            }
        }
        VS.LastAxleTorqueNm=AxleTorqueNm;
        // Physics 1.2 Pillar 2A: Per-car Drexler mechanical multi-plate LSD with
        // real oil-bath clutch-pack viscous shear (6.0 N*m/(rad/s)) and C^infinity
        // tanh progressive engagement across wheel-speed differential.
        constexpr double LsdShaftCapacityGripScale = 2.0; // dimensionless, [Estimated] unclamped half-shaft torque headroom factor
        constexpr double LsdZeroYawMomentRequestNm = 0.0; // N*m, [Real] passive mechanical LSD receives zero active yaw-moment bias
        TourDrivetrain::FDifferentialConfig LsdCfg;
        LsdCfg.Mode=TourDrivetrain::FDifferentialConfig::EMode::Lsd;
        LsdCfg.PreloadNm=Prof.LsdPreloadNm;
        LsdCfg.PowerLock=Prof.LsdPowerLock;
        LsdCfg.CoastLock=Prof.LsdCoastLock;
        LsdCfg.LockingTorqueCapNm=LsdLockCapNm;
        LsdCfg.ViscousNmPerRadPerSec=DiffProf.ViscousNmPerRadS;
        LsdCfg.LockSpeedRefRadPerSec=DiffProf.LockSpeedRefRadS;
        LsdCfg.bSmoothEngagementTanh=true;
        TourDrivetrain::FDifferentialState LsdState;
        const double OmegaRL=VS.bWheelDynamics&&VS.WheelDynInitialized[2] ? VS.WheelOmega[2] : C[2].SpeedMps/RearWheelRadius;
        const double OmegaRR=VS.bWheelDynamics&&VS.WheelDynInitialized[3] ? VS.WheelOmega[3] : C[3].SpeedMps/RearWheelRadius;
        // P1: pass unclamped shaft torque ceiling into TourDrivetrain::Split (instead
        // of Capacity[I]*R) so the Drexler LSD transmits true post-TC torque to each
        // rear wheel without silently pre-clamping corner-exit drive under active TC.
        const double LsdCapL=FMath::Max(Out.Wheel[2].GripN*RearWheelRadius*LsdShaftCapacityGripScale,FMath::Abs(AxleTorqueNm));
        const double LsdCapR=FMath::Max(Out.Wheel[3].GripN*RearWheelRadius*LsdShaftCapacityGripScale,FMath::Abs(AxleTorqueNm));
        const TourDrivetrain::FDifferentialOutput LsdOut=TourDrivetrain::Split(
            LsdCfg,&LsdState,AxleTorqueNm,OmegaRL,OmegaRR,
            LsdCapL,LsdCapR,RearWheelRadius,LsdZeroYawMomentRequestNm,Prof.HalfTrackM);
        VS.LsdLockTorqueNm=LsdOut.LockTorqueNm;

        const bool bReverse = (VS.Gear == -1);
        VS.WheelDriveTorqueRequestNm[0]=VS.WheelDriveTorqueRequestNm[1]=0.;
        VS.WheelDriveTorqueRequestNm[2]=bReverse ? FMath::Min(0.,LsdOut.TorqueLeftNm) : FMath::Max(0.,LsdOut.TorqueLeftNm);
        VS.WheelDriveTorqueRequestNm[3]=bReverse ? FMath::Min(0.,LsdOut.TorqueRightNm) : FMath::Max(0.,LsdOut.TorqueRightNm);
        // P1: remove hidden Capacity[I] pre-clamp under active TC (no 0% vs 5% binary
        // cliff). Post-TC LSD torque up to physical tire grip flows directly into MF6.2
        // and the wheel rotational ODE so controlled 10-18% Sport exit slip emerges
        // naturally at low TC1/TC2 while high TC cleanly prevents spins.
        const double RearCapL=Out.Wheel[2].GripN;
        const double RearCapR=Out.Wheel[3].GripN;
        const double Low[4]={0.,0.,
            FMath::Clamp(LsdOut.TorqueLeftNm/RearWheelRadius,-RearCapL,RearCapL),
            FMath::Clamp(LsdOut.TorqueRightNm/RearWheelRadius,-RearCapR,RearCapR)};
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            TourTire::FTireState& TS=VS.Tire[I];
            W.DriveN=Low[I];
            W.RegenN=0.;
            W.TcCutPerWheel=I>=2 ? AOut.DriveCut[I] : 0.;
            W.DriveCutPerWheel=W.TcCutPerWheel;
            W.WheelDriveTorqueRequestNm=VS.WheelDriveTorqueRequestNm[I];
            W.SlipRatio=TP.PeakSlipRatio*(Low[I]-W.BrakeN)/FMath::Max(1.,W.GripN);
            W.TreadMps=C[I].SpeedMps+Compliance[I]*(Low[I]-W.BrakeN);
            const double Request=Low[I]-W.BrakeN-W.RollingN;
            const double Speed=FMath::Abs(C[I].SpeedMps);
            const TourTireMF62::FMF62Params& MFP=(I<2) ? VS.TireMF62Front : VS.TireMF62Rear;
            const double PressureKPa=VS.bThermal ? VS.Thermal3Zone[I].PressureKPa : MFP.NominalPressureKPa;
            double KappaTarget=0.;
            if (bUseMF62)
            {
                // Invert combined longitudinal force Fx = GxAlpha(alpha, kappa) * Fx0(kappa) == Request
                // with one fixed-point refinement for RBx2*kappa modulation so drive/brake requests within
                // the friction ellipse are honored accurately without false wheelspin or trail-brake starvation.
                const double WetFilmBlend=(WheelWetness[I]>SimConstants::RatioEps && !VS.Compound.bFullWetCompound) ? WheelWetness[I] : 0.;
                const double Gx0=FMath::Max(TourTireMF62::Constants::MinCombinedWeight,MF62GxAlpha[I]);
                const double KappaEst=TourTireMF62::SolveSlipRatioForForce(
                    Request/Gx0,C[I].LoadN,C[I].CamberRad,PressureKPa,MF62SurfaceMuScale[I],MFP,nullptr,
                    LooseBlend[I],MF62ThermalMuScale[I],MF62RubberTempC[I],WetFilmBlend);
                const double BxAlphaEst=MFP.RBx1*FMath::Cos(FMath::Atan(MFP.RBx2*KappaEst));
                const double GxEst=FMath::Clamp(
                    FMath::Cos(MFP.RCx1*FMath::Atan(BxAlphaEst*(-AlphaEff[I]))),
                    TourTireMF62::Constants::MinCombinedWeight,
                    1.);
                KappaTarget=TourTireMF62::SolveSlipRatioForForce(
                    Request/GxEst,C[I].LoadN,C[I].CamberRad,PressureKPa,MF62SurfaceMuScale[I],MFP,nullptr,
                    LooseBlend[I],MF62ThermalMuScale[I],MF62RubberTempC[I],WetFilmBlend);
            }
            else
            {
                const double Y=W.GripN>SimConstants::TinyEps ? FMath::Clamp(Request/FMath::Max(SimConstants::TinyEps,W.GripN),-1.,1.) : 0.;
                KappaTarget=W.GripN>SimConstants::TinyEps ?
                    FMath::Sign(Y)*(FMath::Abs(Y)>=1. ? 1. : 1.-FMath::Pow(1.-FMath::Abs(Y),SimConstants::CubicRootExp))*TP.PeakSlipRatio : 0.;
            }
            if (VS.bTransient)
            {
                const bool bStandstillCoast=(AbsV<CoastRelaxResetSpeedMps && Gas<=SimConstants::TinyEps && Stop<=SimConstants::TinyEps &&
                    VS.ShiftTimer<=0. && VS.ShiftEngageTimer<=0.);
                if (bStandstillCoast || !TS.bInitialized) TS.RelaxKappa=KappaTarget;
                else if (VS.bLongitudinalTransient)
                {
                    const int32 SurfIndex=FMath::Clamp(int32(Surface[I]),0,TourTire::SurfaceCount-1);
                    const double Relax=TP.SurfaceRelaxScale[SurfIndex]>0. ? TP.SurfaceRelaxScale[SurfIndex] : 1.;
                    // Physics 1.1 Item 438: load- and pressure-dependent GT3 longitudinal relaxation length.
                    const double EffectiveRelaxLongM=bUseMF62
                        ? TourTireMF62::EvaluateRelaxationLengthLongM(
                            C[I].LoadN,MFP.NominalLoadN,PressureKPa,MFP.NominalPressureKPa,VS.Compound.bFullWetCompound)
                        : TP.RelaxLongM;
                    const double TauLong=EffectiveRelaxLongM*Relax/FMath::Max(Speed,TP.LowSpeedFloorMps);
                    TS.RelaxKappa+=(KappaTarget-TS.RelaxKappa)*
                        (TauLong>SimConstants::TinyEps ? 1.-FMath::Exp(-Dt/TauLong) : 1.);
                }
                else TS.RelaxKappa=KappaTarget;
            }
            else TS.RelaxKappa=KappaTarget;
            double Fx=0.,Fy=0.,G=0.;
            if (bUseMF62)
            {
                // Step 13: Full Pacejka MF6.2 combined-slip force, load-dependent
                // alpha_peak(F_z), negative-camber grip gain, and true signed
                // pneumatic trail (reverses negative past peak slip for steering lightening).
                TourTireMF62::FMF62Input MFIn;
                MFIn.LoadN=C[I].LoadN;
                // Couple genuine measured wheelspin (including controlled 10-18% Sport
                // exit slip under low TC) and over-peak braking slip directly into MF6.2
                // combined-slip evaluation so throttle-steer and ABS flash-thermal/stop
                // trade-offs emerge directly from wheel rotational dynamics.
                double EvalKappa=TS.RelaxKappa;
                const bool bKineticSpinInput=VS.bWheelDynamics && !VS.bPhysicsCompat
                    && VS.WheelSlipMeasured[I]>RevFlareSlipOnset;
                if (VS.bWheelDynamics)
                {
                    if (!bReverse && VS.WheelSlipMeasured[I]>EvalKappa && (Gas>SimConstants::MinPedalActive || bKineticSpinInput))
                    {
                        EvalKappa=FMath::Min(VS.WheelSlipMeasured[I],TourTireMF62::Constants::MaxWheelSpinEvalKappa);
                    }
                    else if ((VS.WheelSlipMeasured[I]<EvalKappa) && (Stop>SimConstants::MinPedalActive || (bReverse && Gas>SimConstants::MinPedalActive)))
                    {
                        EvalKappa=FMath::Max(VS.WheelSlipMeasured[I],-TourTireMF62::Constants::MaxWheelSpinEvalKappa);
                    }
                }
                MFIn.SlipRatio=EvalKappa;
                MFIn.SlipAngleRad=AlphaEff[I];
                MFIn.CamberRad=C[I].CamberRad;
                MFIn.ForwardSpeedMps=C[I].SpeedMps;
                MFIn.PressureKPa=PressureKPa;
                MFIn.SurfaceMuScale=MF62SurfaceMuScale[I];
                MFIn.ThermalMuScale=MF62ThermalMuScale[I];
                MFIn.RubberTempC=MF62RubberTempC[I];
                MFIn.LooseSurfaceBlend=LooseBlend[I];
                MFIn.HydroplaneFactor=WheelHydroFactor[I];
                MFIn.WetFilmBlend=(WheelWetness[I]>SimConstants::RatioEps && !VS.Compound.bFullWetCompound) ? WheelWetness[I] : 0.;
                const TourTireMF62::FMF62Output MFO=TourTireMF62::Evaluate(MFIn,MFP);
                Fx=MFO.FxN;
                Fy=MFO.FyN;
                W.GripN=FMath::Max(MFO.PeakForceXN,MFO.PeakForceYN);
                W.MuX=MFO.MuX;
                W.MuY=MFO.MuY;
                W.CorneringStiffnessNPerRad=MFO.CorneringStiffnessNPerRad;
                W.AlignTorqueNm=MFO.AlignTorqueNm;
                W.PneumaticTrailM=MFO.PneumaticTrailM;
                W.EffectiveAlphaPeakDeg=FMath::RadiansToDegrees(MFO.EffectiveAlphaPeakRad);
                W.Qx=TS.RelaxKappa/FMath::Max(SimConstants::SmallEps,TP.PeakSlipRatio);
                W.Qy=-AlphaEff[I]/FMath::Max(SimConstants::MinAlphaPeakRad,MFO.EffectiveAlphaPeakRad);
                G=W.GripN>SimConstants::TinyEps ? FMath::Sqrt(Fx*Fx+Fy*Fy)/W.GripN : 0.;
                MF62SlipPowerW[I]=MFO.SlipPowerW;
            }
            else if (VS.Combined==TourTire::ECombinedMode::FrictionEllipse)
            {
                TourTire::FInputs In;
                In.LoadN=C[I].LoadN;
                In.ForwardSpeed=C[I].SpeedMps;
                In.SlipRatio=TS.RelaxKappa;
                In.SlipAngle=AlphaEff[I];
                In.CamberRad=C[I].CamberRad;
                In.GripScale=1.;
                In.Wetness=WheelWetness[I];
                In.Surface=Surface[I];
                const TourTire::FOutputs TO=TourTire::Evaluate(In,TP,TourTire::ECombinedMode::FrictionEllipse);
                const double ScaleFactor=TO.GripN>SimConstants::TinyEps ? W.GripN/TO.GripN : 0.;
                // Continuous longitudinal relaxation across all Qy: invert TS.RelaxKappa
                // through the exact pre-peak SlipShape law so CombinedForcesRequest receives
                // a TauLong-relaxed demand (bit-identical to Request at steady state so
                // ForceGraphReport 10/10 closure is preserved, while single-frame shift
                // impulses at |Qy| >= 0.17 are physically smoothed by carcass compliance).
                double RelaxedRequest=Request;
                if (VS.bTransient && VS.bLongitudinalTransient && W.GripN>SimConstants::TinyEps)
                {
                    const double RelaxNorm=FMath::Clamp(FMath::Abs(TS.RelaxKappa)/FMath::Max(SimConstants::RatioEps,TP.PeakSlipRatio),0.,1.);
                    RelaxedRequest=FMath::Sign(TS.RelaxKappa)*TourTire::SlipShape(RelaxNorm,TP)*W.GripN;
                }
                double QxBase=0.,FxBase=0.,FyBase=0.,GBase=0.;
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],RelaxedRequest,QxBase,FxBase,FyBase,GBase,TP);
                // Start lateral FxBase blend above GT3 static rear toe-in (0.15 deg -> |Qy|~0.021)
                // so straight-line upshifts keep full longitudinal tire relaxation.
                constexpr double Gt3LatBlendStartQy=.04;
                const double LatBlend=FMath::Clamp((FMath::Abs(Qy[I])-Gt3LatBlendStartQy)/SimConstants::LatBlendSpanQy,0.,1.);
                Fx=FMath::Lerp(TO.Fx*ScaleFactor,FxBase,LatBlend);
                const double FyEllipse=TO.Fy*ScaleFactor;
                Fy=FMath::Lerp(FyBase,FyEllipse,FMath::Clamp(VS.CombinedLateralYield,0.,1.));
                Fy*=FMath::Clamp(VS.ActiveLateralGripScale,SimConstants::ActiveLatGripMinScale,SimConstants::ActiveLatGripMaxScale);
                const double Mag=FMath::Sqrt(Fx*Fx+Fy*Fy);
                if (Mag>W.GripN&&Mag>SimConstants::TinyEps)
                {
                    Fx*=W.GripN/Mag;
                    Fy*=W.GripN/Mag;
                }
                W.AlignTorqueNm=TO.AlignTorqueNm*ScaleFactor*WheelHydroTrailScale[I];
                W.PneumaticTrailM=TO.PneumaticTrailM*WheelHydroTrailScale[I];
                W.EffectiveAlphaPeakDeg=FMath::RadiansToDegrees(TP.PeakSlipAngle);
                const double EffPeakMu=(C[I].LoadN>1.) ? (W.GripN/C[I].LoadN) : (TP.SurfaceMu[0]*ThermalScale[I]*WearScale[I]*W.SurfaceMuScale);
                W.MuX=EffPeakMu;
                W.MuY=EffPeakMu;
                W.CorneringStiffnessNPerRad=(TP.PeakSlipAngle>SimConstants::SmallEps) ? (W.GripN/TP.PeakSlipAngle) : 0.;
                W.Qx=TO.NormalizedLongSlip;
                W.Qy=TO.NormalizedLatSlip;
                G=W.GripN>SimConstants::TinyEps ? FMath::Sqrt(Fx*Fx+Fy*Fy)/W.GripN : 0.;
            }
            else
            {
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,W.Qx,Fx,Fy,G,TP);
                const double Rho=FMath::Sqrt(FMath::Square(W.SlipRatio/TP.PeakSlipRatio)+Qy[I]*Qy[I]);
                const double Trail=(TP.PneumaticTrailM/(1.+SimConstants::CompatTrailRhoSqGain*Rho*Rho))*WheelHydroTrailScale[I];
                W.AlignTorqueNm=Trail*Fy;
                W.PneumaticTrailM=Trail;
                W.EffectiveAlphaPeakDeg=FMath::RadiansToDegrees(TP.PeakSlipAngle);
                const double EffPeakMu=(C[I].LoadN>1.) ? (W.GripN/C[I].LoadN) : (TP.SurfaceMu[0]*ThermalScale[I]*WearScale[I]*W.SurfaceMuScale);
                W.MuX=EffPeakMu;
                W.MuY=EffPeakMu;
                W.CorneringStiffnessNPerRad=(TP.PeakSlipAngle>SimConstants::SmallEps) ? (W.GripN/TP.PeakSlipAngle) : 0.;
            }
            W.Fx=Fx;
            W.LateralN=Fy;
            if (!bUseMF62) W.Qy=Qy[I];
            W.CombinedG=G;
            W.SlipAngleEffRad=AlphaEff[I];
            W.RelaxAlphaRad=TS.RelaxAlpha;
            W.RelaxKappa=TS.RelaxKappa;
            W.ThermalMuScale=ThermalScale[I];
            const double StepPressMuY=(bUseMF62 && VS.bThermal)
                ? TourTireMF62::EvaluatePressureGripScaleY(PressureKPa,MFP)
                : 1.;
            W.MuScale=bUseMF62
                ? (ThermalScale[I]*WearScale[I]*StepPressMuY)
                : (ThermalScale[I]*WearScale[I]*(VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.));
            Out.DriveN+=W.DriveN;
            Out.BrakeN+=W.BrakeN;
            Out.RollingN+=W.RollingN;
            if (I>=2)
                Out.DriveW+=(bReverse ? FMath::Max(0.,-Low[I]) : FMath::Max(0.,Low[I]))*FMath::Abs(W.TreadMps);
        }
        }
        // Telemetry: true engine crankshaft RPM, sequential gear, clutch, shift cut, blip, limiter, LSD.
        Out.Rpm[0]=Out.Rpm[1]=Out.Rpm[2]=VS.EngineRpm;
        Out.TorqueNm[0]=Out.TorqueNm[1]=Out.TorqueNm[2]=VS.EngineTorqueNm;
        Out.EngineRequestedTorqueNm=FMath::Max(0.,RawCombTorqueNm*VS.EngineThrottle);
        Out.Gear=VS.Gear;
        Out.DiffMode=int32(TourDrivetrain::FDifferentialConfig::EMode::Lsd);
        Out.ShiftCut=ShiftTorqueScale;
        Out.EngineRpm=VS.EngineRpm;
        Out.ClutchEngagement=VS.ClutchEngagement;
        Out.ShiftBlip=VS.BlipThrottle;
        Out.LsdLockTorqueNm=VS.LsdLockTorqueNm;
        Out.bLimiterActive=VS.bLimiterActive;
        Out.bOverRevProtected=VS.bOverRevProtected;
        Out.TurboBoostNorm=Prof.bTurbocharged ? VS.TurboBoostNorm : 0.;
        Out.TurboBoostBar=Prof.bTurbocharged ? (VS.TurboBoostNorm*Prof.TurboMaxBoostBar) : 0.;
        Out.SignedDrivelineTorqueNm=ClutchTorqueNm;
        Out.EngineThrottleActual=VS.EngineThrottle;
        Out.ShaftRpm=ShaftRpm;
        Out.RpmRatePerSec=(Dt>SimConstants::TinyEps) ? ((NextOmegaEngine-OmegaEngine)/Dt*RadSToRpm) : 0.;
        if (VS.ShiftCutTimer>0.)
        {
            const double ActiveCutDurS=FMath::Max(MinActiveShiftDurationS,ShiftCutDurationS);
            Out.ShiftPhase=uint8(EShiftAudioPhase::UpshiftCut);
            Out.ShiftPhaseProgress=float(FMath::Clamp(1.-VS.ShiftCutTimer/ActiveCutDurS,0.,1.));
        }
        else if (VS.ShiftBlipTimer>0.)
        {
            Out.ShiftPhase=uint8(EShiftAudioPhase::DownshiftBlip);
            Out.ShiftPhaseProgress=float(FMath::Clamp(1.-VS.ShiftBlipTimer/FMath::Max(MinActiveShiftDurationS,ShiftBlipDurationS),0.,1.));
        }
        else if (VS.DownshiftSyncTimer>0.)
        {
            Out.ShiftPhase=uint8(EShiftAudioPhase::DownshiftSync);
            Out.ShiftPhaseProgress=float(FMath::Clamp(1.-VS.DownshiftSyncTimer/FMath::Max(MinActiveShiftDurationS,DownshiftSyncDurationS),0.,1.));
        }
        else if (VS.ShiftEngageTimer>0.)
        {
            Out.ShiftPhase=uint8(EShiftAudioPhase::UpshiftEngage);
            Out.ShiftPhaseProgress=float(FMath::Clamp(1.-VS.ShiftEngageTimer/FMath::Max(MinActiveShiftDurationS,ShiftEngageDurationS),0.,1.));
        }
        else
        {
            Out.ShiftPhase=uint8(EShiftAudioPhase::None);
            Out.ShiftPhaseProgress=0.f;
        }
        Out.ShiftEventCounter=uint32(FMath::Max(0,VS.ShiftEvents));
        Out.RegenN=0.;
        Out.RegenW=0.;
        Out.BrakeRegenEnergyJ=0.;
        // Physics 1.4 Pillar 1C: Opt-in BSFC fuel consumption & dynamic mass/CG update
        // (strictly bypassed when FuelStint.bEnabled == false for 0-ULP invariance).
        if (VS.FuelStint.bEnabled && !VS.bPhysicsCompat)
        {
            VS.FuelStint.StepBurn(Prof, CombTorqueNm, VS.EngineRpm, Dt);
        }
    }
    // --- Option B: External additive gravel plowing drag + Wave 1B hydrodynamic water drag ---
    // Applied OUTSIDE tire adhesion circle (remains additive under full braking!),
    // with exact 0.0 (zero ops) whenever GravelWeight[I] == 0 and WheelWaterDepthMm[I] == 0.
    Out.PlowDragN=0.;
    Out.MaxTireDebris=0.;
    double SumWaterDragN=0.;
    for (int32 I=0; I<4; ++I)
    {
        FWheel& W=Out.Wheel[I];
        const double WheelDeb=bUseBrakeSurface ? SurfOut.WheelDebris[I] : 0.;
        W.TireDebris=WheelDeb;
        Out.WheelDebris[I]=WheelDeb;
        Out.MaxTireDebris=FMath::Max(Out.MaxTireDebris,WheelDeb);
        W.WaterDepthMm=WheelWaterDepthMm[I];
        W.HydroplaneFactor=WheelHydroFactor[I];
        if (!VS.bStartHold && !VS.bPhysicsCompat && VS.bSurfaceActive && GravelWeight[I]>SimConstants::RatioEps && C[I].LoadN>0.)
        {
            const double MeasuredKappa=(VS.bWheelDynamics && VS.WheelDynInitialized[I])
                ? VS.WheelSlipMeasured[I]
                : W.SlipRatio;
            W.PlowDragN=ComputeGravelPlowDragN(
                GravelWeight[I],C[I].LoadN,C[I].SpeedMps,AlphaEff[I],MeasuredKappa);
            W.Fx-=W.PlowDragN;
            Out.PlowDragN+=W.PlowDragN;
        }
        else
        {
            W.PlowDragN=0.;
        }
        if (!VS.bStartHold && !VS.bPhysicsCompat && VS.bSurfaceActive && WheelWaterDepthMm[I]>SimConstants::RatioEps && C[I].LoadN>0.)
        {
            const double TireWidthM=bGT3 ? Prof.TireWidthMForCorner(I) : SU7Layout.TireWidthForCorner(I);
            const double DragMagN=TourWetPhysics::EvaluateWaterDragN(C[I].SpeedMps,WheelWaterDepthMm[I],TireWidthM);
            W.WaterDragN=(C[I].SpeedMps>=0.) ? DragMagN : -DragMagN;
            W.Fx-=W.WaterDragN;
            SumWaterDragN+=W.WaterDragN;
        }
        else
        {
            W.WaterDragN=0.;
        }
    }
    // --- Step 4 / P1 / P2 continuous semi-implicit wheel rotational dynamics --
    // I_w * d(omega)/dt = T_drive_post_tc - T_brake_post_abs - F_x * R.
    // Integrates physical wheel inertia with <= 2 ms internal substeps so 30 Hz
    // outer-step tests match 960 Hz production substeps. Excess post-TC drive or
    // post-ABS brake torque genuinely accelerates/decelerates the wheel so both
    // non-omniscient ABS (P2) and Sport exit slip (P1) emerge from real wheel ODEs.
    if (VS.bWheelDynamics && !VS.bStartHold)
    {
        constexpr double MaxWheelOdeStepS=0.002; // s (500 Hz min wheel-ODE stability step)
        const int32 WheelSubsteps=FMath::Clamp(FMath::CeilToInt(Dt/MaxWheelOdeStepS),1,16);
        const double SubDt=Dt/double(WheelSubsteps);
        int32 LockedCount=0, SpinningCount=0;
        const bool bAbsOn=VS.bBrakePackage&&VS.BrakeControllerConfig.Abs.bEnabled&&
            VS.BrakeControllerConfig.Abs.Mode!=TourBrakeController::EAbsMode::Off;
        const bool bTcOn=VS.bAssists&&VS.AssistConfig.TcLevel>SimConstants::RatioEps;
        const bool bLaunchLimits=VS.bAssists&&VS.AssistConfig.LaunchLevel>SimConstants::RatioEps&&AOut.bLaunchActive;
        const bool bSpinControlled=(bTcOn||bLaunchLimits)&&Stop<SimConstants::SpinControlMaxBrake&&Gas>SimConstants::MinPedalActive;
        const bool bUseReflectedIw=(bGT3 && VS.bGearReflectedInertia && !VS.bPhysicsCompat);
        const bool bClutchOpenShift=(VS.ShiftBlipTimer>0.);
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            const double CornerRadius=Prof.WheelRadiusForCorner(I);
            const double Dir=C[I].SpeedMps>=0. ? 1. : -1.;
            const double BrakeTorque=Dir*FMath::Max(0.,FMath::IsFinite(W.BrakeTotalTorqueNm)?W.BrakeTotalTorqueNm:0.);
            const double Fx=FMath::IsFinite(W.Fx) ? W.Fx : 0.;
            const double RawReqTorque=FMath::IsFinite(VS.WheelDriveTorqueRequestNm[I]) ?
                VS.WheelDriveTorqueRequestNm[I] : 0.;
            const double Den=FMath::Max(FMath::Abs(C[I].SpeedMps),TP.SlipSpeedFloorMps);
            const double DriveTorque=RawReqTorque;
            const double BrakeEff=BrakeTorque;
            const double RollingTorque=W.RollingN*CornerRadius;
            // Newton's 2nd law at the wheel hub: T_drive - T_brake - T_rolling - F_x_tread * R.
            // Granular PlowDragN and hydrodynamic WaterDragN act on the carcass/hub rather than
            // spinning the tread, so recover F_x_tread = Fx + PlowDragN + WaterDragN (exact Fx when dry).
            const double FxTread=Fx
                +(FMath::IsFinite(W.PlowDragN) ? W.PlowDragN : 0.)
                +(FMath::IsFinite(W.WaterDragN) ? W.WaterDragN : 0.);
            const double NetTorque=DriveTorque-BrakeEff-RollingTorque-FxTread*CornerRadius;
            const double CapTorqueNm=Capacity[I]*CornerRadius;
            // Apply linearized contact-patch damping while applied torque stays within
            // the tire's longitudinal friction capacity and the wheel is within elastic
            // adhesion (eliminates phantom wheelspin during 15 ms carcass relaxation windup);
            // genuine excess drive/brake torque or active GT3 TC-off kinetic burnout
            // evolves directly through I_w without artificial KSlip snapping on rev-limiter ticks.
            const bool bExcessBrake=Stop>SimConstants::MinPedalActive && FMath::Abs(BrakeEff)>CapTorqueNm+RollingTorque+1.;
            // Zero-double-counting wheel rotational inertia (Physics 2.1 Pillar 3):
            // - Under positive drive (Gas > 0.08, DriveTorque > 0), crank ODE already integrates I_e,
            //   so driven wheels spin against bare wheel+rotor+half-shaft inertia I_wR.
            // - Under off-throttle coasting (DriveTorque <= 0) and braking, smoothly couple
            //   gear-reflected engine inertia without a discontinuous step at Brake == 0.01,
            //   applying 2-mass elastic half-shaft high-frequency isolation during Bosch M5 ABS.
            const double BrakeCoupleFrac=FMath::SmoothStep(0.,0.05,Stop);
            const double CoastCoupleFrac=(DriveTorque<=0.) ? (1.-FMath::SmoothStep(0.,0.08,Gas)) : 0.;
            const double DecelCoupleFrac=FMath::Max(BrakeCoupleFrac,CoastCoupleFrac);
            const double AbsIsoBlend=(bAbsOn && BrakeCoupleFrac>0.)
                ? FMath::Clamp(FMath::Max(W.BrakeAbsDuty, (W.bAbsActive || Out.bBrakeAbsActive || bExcessBrake) ? 1. : 0.), 0., 1.)
                : 0.;
            const double WheelInertiaKgM2=bUseReflectedIw
                ? ComputeEffectiveWheelInertiaKgM2(Prof,I,VS.Gear,
                    VS.ClutchEngagement*DecelCoupleFrac,
                    bClutchOpenShift,Gt3SpinCoupleBlend,true,AbsIsoBlend)
                : FSpec::WheelInertiaKgM2;
            const bool bActiveReverse=(VS.Gear==-1);
            const bool bExcessDrive=Gas>SimConstants::MinPedalActive && (bActiveReverse
                ? (DriveTorque<-(CapTorqueNm+RollingTorque+1.))
                : (DriveTorque>CapTorqueNm+RollingTorque+1.));
            const bool bTcOffForSpin=(!VS.bAssists || VS.AssistConfig.TcLevel<=SimConstants::RatioEps);
            const double RoadOmega=C[I].SpeedMps/CornerRadius;
            const double SpinDetachThresholdRadS=FMath::Max(
                FMath::Abs(RoadOmega)*(1.+RevFlareSlipFull),
                FMath::Abs(RoadOmega)+StandstillSpinDetachRadS);
            const bool bKineticSpin=(bGT3 && !VS.bPhysicsCompat && bTcOffForSpin && Gas>SimConstants::MinPedalActive
                && C[I].SpeedMps>=0. && VS.WheelOmega[I]>SpinDetachThresholdRadS
                && VS.WheelSlipMeasured[I]>RevFlareSlipFull);
            const double OmegaRef=(C[I].SpeedMps/CornerRadius)*(1.+FMath::Clamp(VS.Tire[I].RelaxKappa,SimConstants::MeasuredSlipMin,SimConstants::MeasuredSlipMax));
            const double KSlip=(!bExcessBrake && !bExcessDrive && !bKineticSpin)
                ? (FMath::Max(SimConstants::MinContactGripN,W.GripN)*CornerRadius/FMath::Max(SimConstants::MinContactSlipDenom,TP.PeakSlipRatio*Den))
                : 0.;
            double Omega=VS.WheelOmega[I];
            const double BaseMaxOmega=FMath::Abs(C[I].SpeedMps)/CornerRadius*SimConstants::BaseMaxOmegaSpeedMult+SimConstants::BaseMaxOmegaMarginRadS;
            double MaxOmega=BaseMaxOmega;
            if (bGT3 && !VS.bPhysicsCompat)
            {
                const double GearR=(VS.Gear<0)
                    ? FMath::Max(1.,Prof.ReverseRatio)
                    : Prof.GearRatios[FMath::Clamp(VS.Gear>0 ? VS.Gear : 1,1,6)-1];
                const double EffRatio=FMath::Max(1.,GearR*Prof.FinalDrive);
                const double RedlineWheelOmega=(Prof.RedlineRpm+StandstillRedlineWheelMarginRpm)
                    *(UE_DOUBLE_TWO_PI/SimConstants::SecondsPerMin)/EffRatio;
                MaxOmega=FMath::Max(BaseMaxOmega,RedlineWheelOmega*StandstillMaxOmegaSafetyScale);
            }
            else if (!bGT3 && !VS.bPhysicsCompat && bTcOffForSpin)
            {
                const FMotor& WheelMotor=(I<2) ? FrontMotor : RearMotor;
                const double EvRedlineWheelOmega=WheelMotor.MaxRpm*(UE_DOUBLE_TWO_PI/SimConstants::SecondsPerMin)/WheelMotor.Ratio;
                MaxOmega=FMath::Max(BaseMaxOmega,EvRedlineWheelOmega*StandstillMaxOmegaSafetyScale);
            }
            const double ActiveForwardRatio=(bGT3 && VS.Gear>0)
                ? (Prof.GearRatios[FMath::Clamp(VS.Gear,1,6)-1]*Prof.FinalDrive)
                : 0.;
            const double EngineWheelCeiling=(bGT3 && ActiveForwardRatio>SimConstants::RatioEps)
                ? ((VS.EngineRpm*(UE_DOUBLE_TWO_PI/SimConstants::SecondsPerMin))/ActiveForwardRatio)
                : MaxOmega;
            // Only bound wheelspin against current crank speed when the engine is already
            // spinning ahead of road speed (standstill launch/burnout multi-rate 30 Hz guard),
            // never during rolling V > 0 initial corner-exit breakaway.
            const bool bClampDrivenToCrank=(bGT3 && !VS.bPhysicsCompat && Prof.IsDrivenWheel(I)
                && bExcessDrive && ActiveForwardRatio>SimConstants::RatioEps && VS.ClutchEngagement>SimConstants::MilliEps
                && EngineWheelCeiling>SpinDetachThresholdRadS);
            for (int32 Sub=0; Sub<WheelSubsteps; ++Sub)
            {
                double SubNetTorque=NetTorque;
                if (bClampDrivenToCrank && Omega>=EngineWheelCeiling && SubNetTorque>0.)
                    SubNetTorque=0.;
                const double Residual=SubNetTorque+KSlip*(OmegaRef-Omega);
                const double Denom=FMath::Max(SimConstants::MinWheelOdeDenom,WheelInertiaKgM2+SubDt*KSlip);
                double NextOmega=Omega+(Residual/Denom)*SubDt;
                if (bClampDrivenToCrank && Omega<=EngineWheelCeiling && NextOmega>EngineWheelCeiling)
                    NextOmega=EngineWheelCeiling;
                Omega=NextOmega;
                // P0-3: Allow negative wheel angular velocity in Reverse gear (or negative drive torque).
                const bool bAllowNegativeOmega=bActiveReverse || (DriveTorque<-SimConstants::RatioEps);
                if (!bAllowNegativeOmega && C[I].SpeedMps>=0. && Omega<0.) Omega=0.;
                if (bActiveReverse && C[I].SpeedMps<=0. && Omega>0.) Omega=0.;
                else if (!bActiveReverse && C[I].SpeedMps<0. && Omega>0.) Omega=0.;
                Omega=FMath::Clamp(Omega,-MaxOmega,MaxOmega);
            }
            VS.WheelOmega[I]=Omega;
            double Kappa=FMath::Clamp((Omega*CornerRadius-C[I].SpeedMps)/FMath::Max(SimConstants::MinSlipDenomMps,Den),SimConstants::MeasuredSlipMin,SimConstants::MeasuredSlipMax);
            if (!bActiveReverse && Stop<SimConstants::MinPedalActive && Gas>SimConstants::MinPedalActive && C[I].SpeedMps>=0. && Kappa<0.)
            {
                Omega=C[I].SpeedMps/CornerRadius;
                VS.WheelOmega[I]=Omega;
                Kappa=0.;
            }
            VS.WheelSlipMeasured[I]=Kappa;
            const bool bLockCandidate=C[I].SpeedMps>SimConstants::LockSpeedMinMps && Kappa<SimConstants::LockSlipThreshold && BrakeTorque>1.;
            VS.WheelLockTime[I]=bLockCandidate ? VS.WheelLockTime[I]+Dt :
                FMath::Max(0.,VS.WheelLockTime[I]-2.*Dt);
            VS.WheelLocked[I]=VS.WheelLockTime[I]>SimConstants::LockSpinDwellS;
            const bool bSpinCandidate=C[I].SpeedMps>=0. && Kappa>SimConstants::SpinSlipThreshold && RawReqTorque>1.;
            VS.WheelSpinTime[I]=bSpinCandidate ? VS.WheelSpinTime[I]+Dt :
                FMath::Max(0.,VS.WheelSpinTime[I]-2.*Dt);
            VS.WheelSpinning[I]=VS.WheelSpinTime[I]>SimConstants::LockSpinDwellS;
            const double Onset=FMath::Max(SimConstants::SlideOnsetMinSlip,TP.PeakSlipRatio*2.0);
            const double Full=SimConstants::SlideFullSlip;
            double SlideAmount=0.;
            if (VS.WheelLocked[I])
                SlideAmount=1.;
            else if (C[I].SpeedMps>SimConstants::LockSpeedMinMps && !bSpinControlled && (!bAbsOn || Stop<=SimConstants::MinPedalActive || FMath::Abs(Kappa)>SimConstants::SlideAbsBypassSlip) && FMath::Abs(Kappa)>Onset)
                SlideAmount=FMath::Clamp((FMath::Abs(Kappa)-Onset)/FMath::Max(SimConstants::SlideSpanMin,Full-Onset),0.,1.);
            if (C[I].SpeedMps>SimConstants::LockSpeedMinMps && !bSpinControlled && VS.WheelSpinning[I]) SlideAmount=FMath::Max(SlideAmount,SimConstants::SlideSpinFloor);
            if (C[I].SpeedMps>SimConstants::LockSpeedMinMps && !bAbsOn && !VS.WheelLocked[I] && Kappa<SimConstants::LockSlipThreshold) SlideAmount=FMath::Max(SlideAmount,.5);
            VS.WheelSlideScale[I]=FMath::Clamp(FMath::Lerp(1.,TP.SlideGrip,SlideAmount),
                FMath::Clamp(TP.SlideGrip,SimConstants::SlideMinGripClamp,1.),1.);
            W.WheelOmegaRad=Omega;
            W.WheelSlipMeasured=Kappa;
            W.TireSlideScale=VS.WheelSlideScale[I];
            W.bWheelLocked=VS.WheelLocked[I];
            W.bWheelSpinning=VS.WheelSpinning[I];
            if (W.bWheelLocked) ++LockedCount;
            if (W.bWheelSpinning) ++SpinningCount;
        }
        Out.WheelLockedCount=double(LockedCount);
        Out.WheelSpinningCount=double(SpinningCount);
        // Sync EV tri-motor rotor RPM with physical WheelOmega so eTCS=0 wheelspin
        // naturally flares SU7 Ultra 800V rotor whine without altering traction forces.
        if (!bGT3 && !VS.bPhysicsCompat)
        {
            for (int32 M=0; M<3; ++M)
            {
                const FMotor& Motor=(M==0) ? FrontMotor : RearMotor;
                const int32 L=(M==0) ? 0 : (M+1);
                const int32 R=(M==0) ? 1 : L;
                const double WheelTreadMps=.5*(VS.WheelOmega[L]+VS.WheelOmega[R])*Prof.WheelRadiusForCorner(L);
                Out.Rpm[M]=Motor.Rpm(WheelTreadMps);
            }
        }
    }
    else
    {
        for (int32 I=0; I<4; ++I)
        {
            VS.WheelOmega[I]=0.;
            VS.WheelSlipMeasured[I]=VS.bStartHold ? 0. : VS.Tire[I].RelaxKappa;
            VS.WheelSlideScale[I]=1.;
            VS.WheelLockTime[I]=0.;
            VS.WheelSpinTime[I]=0.;
            VS.WheelLocked[I]=false;
            VS.WheelSpinning[I]=false;
            Out.Wheel[I].WheelOmegaRad=0.;
            Out.Wheel[I].WheelSlipMeasured=VS.WheelSlipMeasured[I];
            Out.Wheel[I].TireSlideScale=1.;
            Out.Wheel[I].bWheelLocked=false;
            Out.Wheel[I].bWheelSpinning=false;
        }
        Out.WheelLockedCount=0.;
        Out.WheelSpinningCount=0.;
    }
    // Active combined-slip/longitudinal-transient telemetry keeps the physical
    // force identity in AppliedDriveN (Fx + brake + rolling). Out.DriveN keeps
    // its historical demand-based meaning (zero under brake/coast) used by
    // manual logs, steering cues and compat calibration tests.
    if (VS.bLongitudinalTransient||VS.Combined==TourTire::ECombinedMode::FrictionEllipse)
    {
        double SumFx=0.;
        for (int32 I=0; I<4; ++I) SumFx+=Out.Wheel[I].Fx;
        Out.AppliedDriveN=SumFx+Out.BrakeN+Out.RollingN+Out.PlowDragN+SumWaterDragN;
    }
    else Out.AppliedDriveN=Out.DriveN;
    // Thermal/wear/graining update, then expose final tire state telemetry.
    for (int32 I=0; I<4; ++I)
    {
        TourTire::FTireState& TS=VS.Tire[I];
        if (VS.bThermal)
        {
            const double RollingPowerW=FMath::Max(0.,CrrAll[I]*FMath::Max(0.,C[I].LoadN)*FMath::Abs(C[I].SpeedMps));
            const double Veff=FMath::Max(FMath::Abs(C[I].SpeedMps),FMath::Max(TP.SlipSpeedFloorMps,SimConstants::MinSlipDenomMps));
            // Couple measured wheelspin/lockup slip & true physical standstill slip velocity
            // (VSlipLon = WheelOmega * R - RoadSpeed, bounded by MaxThermalSlipVelMps) into
            // tread slip power so standing burnouts genuinely heat T_flash while keeping
            // dry-asphalt racing (|WheelSlipMeasured| <= RevFlareSlipOnset) bit-identical.
            const double EffKappa=VS.bWheelDynamics
                ? FMath::Max(FMath::Abs(TS.RelaxKappa),FMath::Abs(VS.WheelSlipMeasured[I]))
                : FMath::Abs(TS.RelaxKappa);
            const double LegacyLonSlipVelMps=EffKappa*Veff;
            const double PhysLonSlipVelMps=(VS.bWheelDynamics && !VS.bPhysicsCompat)
                ? FMath::Clamp(FMath::Abs(VS.WheelOmega[I]*Prof.WheelRadiusForCorner(I)-C[I].SpeedMps),0.,MaxThermalSlipVelMps)
                : 0.;
            const double ThermalLonSlipVelMps=(VS.bWheelDynamics && !VS.bPhysicsCompat
                && (FMath::Abs(VS.WheelSlipMeasured[I])>RevFlareSlipOnset || FMath::Abs(C[I].SpeedMps)<TP.SlipSpeedFloorMps))
                ? FMath::Max(LegacyLonSlipVelMps,PhysLonSlipVelMps)
                : LegacyLonSlipVelMps;

            if (bUseMF62)
            {
                // Physics 1.1 Pillar B: GT3 960 Hz thermal SSOT runs ONLY StepThermal3Zone +
                // StepConditionOnly (eliminating all 3,840/s redundant TourTire 2-node thermal steps).
                const double SideSign=(I%2) ? 1. : -1.;
                const double BaseLonSlipVelMps=FMath::Abs(TS.RelaxKappa)*Veff;
                const double ExtraLonSlipVelMps=VS.bWheelDynamics
                    ? FMath::Max(0.,ThermalLonSlipVelMps-BaseLonSlipVelMps)
                    : 0.;
                const double EffPowerW=(C[I].LoadN>0. && Out.Wheel[I].GripN>0.)
                    ? (MF62SlipPowerW[I]+FMath::Abs(Out.Wheel[I].Fx)*ExtraLonSlipVelMps)
                    : 0.;
                TourTireMF62::FThermal3ZoneInput ThIn;
                ThIn.SlipPowerW=EffPowerW;
                ThIn.ForwardSpeedMps=C[I].SpeedMps;
                // Positive InwardCamberRad when wheel top leans inboard toward centerline.
                ThIn.InwardCamberRad=C[I].CamberRad*(-SideSign);
                ThIn.BrakeRotorTempC=Out.Wheel[I].DiscTempC;
                // Positive LateralLoadShift when cornering force loads the outer shoulder.
                ThIn.LateralLoadShift=FMath::Clamp(
                    (-SideSign)*Out.Wheel[I].LateralN/FMath::Max(1.,Out.Wheel[I].GripN),-1.,1.);
                ThIn.RollingPowerW=RollingPowerW;
                ThIn.RoadTempC=bHasLiveEnv ? EnvDryRoadTempC : TourTireMF62::Constants::DefaultRoadTempC;
                ThIn.Wetness=WheelWetness[I];
                ThIn.WaterDepthMm=(WheelWaterDepthMm[I]>0. || bHasLiveEnv) ? WheelWaterDepthMm[I] : -1.0;
                ThIn.WaterTempC=bHasLiveEnv ? EnvWaterTempC : SimConstants::EnvAmbientUnsetC;
                ThIn.WetCoolingGrooveScale=(bGroovedTire && WheelWearPre[I]>0.)
                    ? TourWetPhysics::EvaluateWornWetCoolingScale(VS.Compound.WetDrainSpec,WheelWearPre[I])
                    : 1.0;
                // Physics 2.1 Pillar 3 (P2): Sync 3-zone tire cooling ambient with unified track ambient SSOT.
                if (FMath::IsFinite(EnvAmbientTempC) && EnvAmbientTempC > -500.)
                {
                    VS.Thermal3ZoneParams.AmbientC=FMath::Clamp(EnvAmbientTempC,-40.,65.);
                }
                TourTireMF62::StepThermal3Zone(VS.Thermal3Zone[I],ThIn,VS.Thermal3ZoneParams,Dt);
                TS.TreadC=VS.Thermal3Zone[I].MeanTreadC();
                TS.CarcassC=VS.Thermal3Zone[I].CarcassC;
                TS.GasRimC=VS.Thermal3Zone[I].GasRimC;
                TS.PressureKPa=VS.Thermal3Zone[I].PressureKPa;
                TS.LastThermalScale=VS.Thermal3Zone[I].EffectiveGripScale;
                VS.LastSyncedTreadC[I]=TS.TreadC;

                // Physics 2.0 Wave 1: Unified GT3 wear SSOT. StepThermal3Zone above is
                // the SOLE writer of GT3 tread wear (ZoneWear[0..2]); StepConditionOnly
                // advances only non-wear condition state (Grain, HeatCycles, SlipEnergy,
                // AgeSeconds) with bAdvanceWear=false, then read-only scalar TS.Wear is
                // mirrored from Thermal3Zone.MeanZoneWear() for telemetry & WearGripScale.
                const double ConditionSlipPowerW=(C[I].LoadN>0. && Out.Wheel[I].GripN>0.)
                    ? (FMath::Abs(Out.Wheel[I].Fx*ThermalLonSlipVelMps)+
                        FMath::Abs(Out.Wheel[I].LateralN*(FMath::Tan(FMath::Clamp(TS.RelaxAlpha,-TourTire::Constants::SlipPowerTanClampRad,TourTire::Constants::SlipPowerTanClampRad))*Veff)))
                    : 0.;
                TourTire::StepConditionOnly(TS,ConditionSlipPowerW,TS.TreadC,TP,Dt,0.0,/*bAdvanceWear=*/false);
                TS.Wear=FMath::Clamp(VS.Thermal3Zone[I].MeanZoneWear(),0.,1.);
                VS.LastSyncedWear[I]=TS.Wear;
                {
                    const double BaseWear=TourTireMF62::EvaluateThermal3ZoneWearGripScale(
                        VS.Thermal3Zone[I],TP.WearGripLoss,TP.MinWearGripScale,TP.bUseThreePhaseGt3WearCurve);
                    const double Grain=FMath::Clamp(FMath::IsFinite(TS.Grain) ? TS.Grain : 0.,0.,1.);
                    const double Cycles=double(FMath::Max(0,TS.HeatCycles));
                    TS.LastWearScale=FMath::Clamp(
                        BaseWear-FMath::Max(0.,TP.GrainGripLoss)*Grain-FMath::Max(0.,TP.HeatCycleGripLoss)*Cycles,
                        FMath::Clamp(TP.MinWearGripScale,TourTire::Constants::MinWearGripFloor,1.),1.);
                }
            }
            else
            {
                // SU7 Ultra EV & Compat path: preserved bit-identically (0 ULP drift on 0xABADB4E0010E52CC).
                double WheelWetCool=(WheelWaterDepthMm[I]>SimConstants::RatioEps)
                    ? FMath::Clamp(TourWetPhysics::EvaluateWetCoolingFactor(WheelWaterDepthMm[I]),0.,SimConstants::WetCoolingMaxFactor)
                    : WheelWetness[I];
                if (WheelWaterDepthMm[I]>SimConstants::RatioEps && WheelWearPre[I]>0. && VS.Compound.WetDrainSpec.TreadDepthMm>0.)
                {
                    WheelWetCool*=TourWetPhysics::EvaluateWornWetCoolingScale(VS.Compound.WetDrainSpec,WheelWearPre[I]);
                }
                TourTire::FInputs In;
                In.LoadN=C[I].LoadN;
                In.ForwardSpeed=C[I].SpeedMps;
                In.Wetness=FMath::Clamp(WheelWetCool,0.,1.);
                In.Surface=Surface[I];
                In.SlipRatio=TS.RelaxKappa;
                In.SlipAngle=TS.RelaxAlpha;
                In.BrakeRotorTempC=Out.Wheel[I].DiscTempC;
                In.RoadTempC=bHasLiveEnv ? EnvDryRoadTempC : TourTire::DefaultDryRoadTempC;
                In.RollingPowerW=RollingPowerW;
                TourTire::FOutputs TO;
                TO.Fx=Out.Wheel[I].Fx;
                TO.Fy=Out.Wheel[I].LateralN;
                TO.GripN=Out.Wheel[I].GripN;
                TO.SlipRatioEff=TS.RelaxKappa;
                TO.SlipAngleEff=TS.RelaxAlpha;
                TO.SlipPowerW=FMath::Abs(TO.Fx*ThermalLonSlipVelMps)+
                    FMath::Abs(TO.Fy*(FMath::Tan(FMath::Clamp(TS.RelaxAlpha,-TourTire::Constants::SlipPowerTanClampRad,TourTire::Constants::SlipPowerTanClampRad))*Veff));
                TourTire::StepState(TS,In,TO,TP,Dt);
            }
        }
        FWheel& W=Out.Wheel[I];
        W.TempC=TS.TreadC;
        W.CarcassC=TS.CarcassC;
        W.Wear=TS.Wear;
        W.Grain=TS.Grain;
        if (bGroovedTire)
        {
            const double PostWear=bUseMF62
                ? FMath::Clamp(VS.Thermal3Zone[I].MeanZoneWear(),0.,1.)
                : TS.Wear;
            const double PostTreadDepthMm=(PostWear>0.)
                ? TourWetPhysics::ResolveWornDrainSpec(VS.Compound.WetDrainSpec,PostWear).TreadDepthMm
                : VS.Compound.WetDrainSpec.TreadDepthMm;
            VS.EffectiveTreadDepthMm[I]=PostTreadDepthMm;
            Out.EffectiveTreadDepthMm[I]=PostTreadDepthMm;
            W.EffectiveTreadDepthMm=PostTreadDepthMm;
        }
        W.RelaxAlphaRad=TS.RelaxAlpha;
        W.RelaxKappa=TS.RelaxKappa;
        if (bUseMF62)
        {
            const TourTireMF62::FMF62Params& OutMFP=(I<2) ? VS.TireMF62Front : VS.TireMF62Rear;
            const double OutPressMuY=TourTireMF62::EvaluatePressureGripScaleY(VS.Thermal3Zone[I].PressureKPa,OutMFP);
            W.TireTempInnerC=VS.Thermal3Zone[I].TreadC[0];
            W.TireTempMidC=VS.Thermal3Zone[I].TreadC[1];
            W.TireTempOuterC=VS.Thermal3Zone[I].TreadC[2];
            W.TireFlashTempC=VS.Thermal3Zone[I].MeanFlashC();
            W.TireGasRimC=VS.Thermal3Zone[I].GasRimC;
            W.TirePressureKPa=VS.Thermal3Zone[I].PressureKPa;
            W.MuScale=VS.bThermal
                ? (VS.Thermal3Zone[I].EffectiveGripScale*TS.LastWearScale*OutPressMuY)
                : 1.;
        }
        else
        {
            W.TireTempInnerC=W.TireTempMidC=W.TireTempOuterC=W.TempC;
            W.TireFlashTempC=W.TempC;
            W.TireGasRimC=TS.GasRimC;
            W.TirePressureKPa=TS.PressureKPa;
            W.MuScale=(VS.bThermal ? TourTire::ThermalGripScale(TS.TreadC,TP)*
                TourTire::WearGripScale(TS,TP)*TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.);
        }
        TS.bInitialized=true;
    }
    if (bGT3)
    {
        Out.DCWatts=0.;
    }
    else
    {
        Out.DCWatts=Aux+Out.DriveW/(FSpec::GearEfficiency*FSpec::InverterMotorEfficiency)
            -Out.RegenW*FSpec::RegenEfficiency;
        Pack.Advance(Out.DCWatts,Dt);
    }
    if (LocalPtr) LocalPtr->~FVehicleState();
    return Out;
}
}
