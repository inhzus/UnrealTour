#pragma once
#include "CoreMinimal.h"

// Regenerative braking coordination for the braking overhaul.
//
// Computes per-wheel available regen force from the same motor torque maps,
// battery charge/SOC taper, usable energy, regen power and g limits as the
// calibrated EV powertrain, adds a battery thermal derate proxy and low-speed
// handoff, then blends regen against the transmitted brake force and tire
// capacity. Friction brakes always fill the shortfall. The default spec
// reproduces the existing production regen limits bit-for-bit.
namespace TourBrakeDrivetrain
{
    // Named SI constants for regenerative braking coordination (0-ULP bit-exact with calibrated EV spec).
    namespace Constants
    {
        inline constexpr double PeakRegenW = 400000.;               // W, SU7 Ultra peak electrical regen power [Real]
        inline constexpr double PeakRegenG = .6;                    // g, peak regenerative deceleration cap [Real/Estimated]
        inline constexpr double UsableKwh = 90.;                    // kWh, usable traction battery pack energy [Real]
        inline constexpr double JoulesPerKwh = 3600000.;            // J/kWh, SI energy conversion [Real]
        inline constexpr double UsableJ = UsableKwh * JoulesPerKwh; // J, usable traction battery pack energy [Real]
        inline constexpr double RegenEfficiency = .80;              // dimensionless, mechanical-to-pack regen efficiency [Estimated]
        inline constexpr double AuxW = 2000.;                       // W, auxiliary hotel load [Estimated]
        inline constexpr double MassKg = 2435.;                     // kg, SU7 Ultra curb + driver mass [Real]
        inline constexpr double RadiusM = .350;                     // m, SU7 Ultra effective rolling radius [Real]
        inline constexpr double GravityMps2 = 9.81;                 // m/s^2, standard gravitational acceleration [Real]
        inline constexpr double ChargeTaperSpanSoc = .04;           // dimensionless, full-pack SOC taper band [Real/Estimated]
        inline constexpr double HandoffEndMps = 1.4;                // m/s, low-speed friction handoff completion speed [Real]
        inline constexpr double FrontMotorPeakW = 288000.;          // W, front motor peak shaft power [Real]
        inline constexpr double RearMotorPeakW = 425000.;           // W, per-wheel rear motor peak shaft power [Real]
        inline constexpr double FrontMotorStallNm = 500.;           // N*m, front motor peak stall torque [Real]
        inline constexpr double RearMotorStallNm = 635.;            // N*m, per-wheel rear motor peak stall torque [Real]
        inline constexpr double FrontMotorRatio = 7.5;              // dimensionless, front final drive reduction ratio [Real]
        inline constexpr double RearMotorRatio = 9.5;               // dimensionless, rear final drive reduction ratio [Real]
        inline constexpr double FrontMotorMaxRpm = 21000.;          // RPM, front motor maximum speed [Real]
        inline constexpr double RearMotorMaxRpm = 27200.;           // RPM, rear motor maximum speed [Real]
        inline constexpr double PowerFalloff = .20;                 // dimensionless, high-speed inverter/field-weakening falloff [Estimated]
        inline constexpr double BatteryAmbientC = 35.;              // C, nominal pack ambient temperature [Real]
        inline constexpr double BatteryTempDerateStartC = 45.;      // C, thermal regen derate onset [Real/Estimated]
        inline constexpr double BatteryTempDerateEndC = 60.;        // C, thermal regen derate floor temp [Real/Estimated]
        inline constexpr double MinThermalDerate = .25;             // dimensionless, minimum pack thermal regen retention [Estimated]
        inline constexpr double BatteryHeatCapacityJPerK = 900000.; // J/K, traction battery thermal mass [Estimated]
        inline constexpr double BatteryCoolWPerK = 120.;            // W/K, pack liquid cooling conductance [Estimated]
        inline constexpr double BatteryHeatFraction = .02;          // dimensionless, regen I^2R internal pack heating share [Estimated]
        inline constexpr double FrictionBlendTauS = .04;            // s, regen-to-friction blend time constant [Tuned]
        inline constexpr double EngineBrakeRatio = 8.0;             // dimensionless, optional ICE engine-brake gear ratio [Estimated]
        inline constexpr double EngineBrakeEfficiency = .9;         // dimensionless, optional ICE reverse-drivetrain efficiency [Estimated]
        inline constexpr double EngineBrakeMinSpeedMps = 5.;        // m/s, minimum speed for engine-brake force [Tuned]

        // Runtime guard & fallback SI constants
        inline constexpr double DefaultSoc = .96;                   // dimensionless, non-finite SOC fallback [Real]
        inline constexpr double MinRadiusM = .05;                   // m, lower wheel radius safety clamp [Tuned]
        inline constexpr double MaxRadiusM = 2.;                    // m, upper wheel radius safety clamp [Tuned]
        inline constexpr double RpmHalfFactor = 30.;                // s/min / 2, rad/s <-> RPM factor [Real]
        inline constexpr double FallbackMaxRpm = 20000.;            // RPM, non-finite max RPM fallback [Tuned]
        inline constexpr double RedlineTaperStartFrac = .97;        // dimensionless, motor redline torque taper onset [Estimated]
        inline constexpr double FallbackPeakW = 300000.;            // W, non-finite motor peak power fallback [Tuned]
        inline constexpr double MinSocTaperSpan = .005;             // dimensionless, minimum SOC charge taper band [Tuned]
        inline constexpr double MinThermalClamp = .05;              // dimensionless, lower thermal derate safety clamp [Tuned]
        inline constexpr double SmoothstepCubicA = 3.;              // dimensionless, Hermite smoothstep 3x^2 - 2x^3 coeff [Real]
        inline constexpr double MinHandoffSpanMps = .05;            // m/s, minimum low-speed handoff ramp width [Tuned]
        inline constexpr double MinEngineBrakeRatio = .1;           // dimensionless, lower clamp on engine-brake ratio [Tuned]
        inline constexpr double MinEngineBrakeEff = .1;             // dimensionless, lower clamp on engine-brake efficiency [Tuned]
        inline constexpr double MaxEngineBrakeEff = 1.2;            // dimensionless, upper clamp on engine-brake efficiency [Tuned]
        inline constexpr double MinRegenDtS = 1e-4;                 // s, minimum timestep floor for energy-limit calc [Tuned]
        inline constexpr double FallbackRegenDtS = 1. / 120.;       // s, non-finite timestep fallback [Tuned]
        inline constexpr double MinRegenEfficiency = .05;           // dimensionless, lower efficiency safety guard [Tuned]
        inline constexpr double MinBatteryTempC = -20.;             // C, lower battery temperature clamp [Tuned]
        inline constexpr double MaxBatteryTempC = 80.;              // C, upper battery temperature clamp [Tuned]
        inline constexpr double MinBatteryHeatCapJPerK = 1000.;     // J/K, minimum pack heat capacity guard [Tuned]
    }

    struct FRegenSpec
    {
        double PeakRegenW = Constants::PeakRegenW;
        double PeakRegenG = Constants::PeakRegenG;
        double UsableJ = Constants::UsableJ;
        double RegenEfficiency = Constants::RegenEfficiency;
        double AuxW = Constants::AuxW;
        double MassKg = Constants::MassKg;
        double RadiusM = Constants::RadiusM;
        double ChargeTaperSpanSoc = Constants::ChargeTaperSpanSoc;
        double HandoffStartMps = 0.;
        double HandoffEndMps = Constants::HandoffEndMps;
        double FrontMotorPeakW = Constants::FrontMotorPeakW;
        double RearMotorPeakW = Constants::RearMotorPeakW;
        double FrontMotorStallNm = Constants::FrontMotorStallNm;
        double RearMotorStallNm = Constants::RearMotorStallNm;
        double FrontMotorRatio = Constants::FrontMotorRatio;
        double RearMotorRatio = Constants::RearMotorRatio;
        double FrontMotorMaxRpm = Constants::FrontMotorMaxRpm;
        double RearMotorMaxRpm = Constants::RearMotorMaxRpm;
        double PowerFalloff = Constants::PowerFalloff;
        double BatteryAmbientC = Constants::BatteryAmbientC;
        double BatteryTempDerateStartC = Constants::BatteryTempDerateStartC;
        double BatteryTempDerateEndC = Constants::BatteryTempDerateEndC;
        double MinThermalDerate = Constants::MinThermalDerate;
        double BatteryHeatCapacityJPerK = Constants::BatteryHeatCapacityJPerK;
        double BatteryCoolWPerK = Constants::BatteryCoolWPerK;
        double BatteryHeatFraction = Constants::BatteryHeatFraction; // fraction of regen power heating the pack
        double FrictionBlendTauS = Constants::FrictionBlendTauS;
        double MinFrictionShare = 0.;
        double EngineBrakeNm = 0.;
        double EngineBrakeRatio = Constants::EngineBrakeRatio;
        double EngineBrakeEfficiency = Constants::EngineBrakeEfficiency;
        double EngineBrakeMinSpeedMps = Constants::EngineBrakeMinSpeedMps;

        static FRegenSpec Production();
    };

    struct FRegenState
    {
        double BatteryTempC = Constants::BatteryAmbientC;
        double RegenEnergyJ = 0.;
        double LastRegenPowerW = 0.;
        double LastAvailableForceN = 0.;
        double BlendScale = 1.;
        double ThermalDerate = 1.;
        double SocTaper = 1.;
        double Handoff = 0.;
        bool bSocLimited = false;
        bool bInitialized = false;
    };

    struct FRegenOutput
    {
        double AvailableForceN[4] = {};
        double RegenForceN[4] = {};
        double RegenPowerW = 0.;
        double RegenEnergyJ = 0.;
        double TotalAvailableN = 0.;
        double TotalRegenN = 0.;
        double FrictionFillN[4] = {};
        double ThermalDerate = 1.;
        double SocTaper = 1.;
        double Handoff = 0.;
        double BlendScale = 1.;
        double EngineBrakeN = 0.;
        bool bSocLimited = false;
    };

    double MotorRpm(double TreadMps, double Ratio, double RadiusM);
    double MotorTorqueNm(double Rpm, double StallNm, double PeakW, double MaxRpm,
        double PowerFalloff = Constants::PowerFalloff);
    double SocTaper(double Soc, const FRegenSpec& Spec);
    double BatteryThermalDerate(double TempC, const FRegenSpec& Spec);
    double HandoffFactor(double SpeedMps, const FRegenSpec& Spec);
    double GroupShare(const FRegenSpec& Spec, bool bFront);
    double AvailableRegenForceN(int32 WheelIndex, double TreadMps, double Dt, double Soc,
        double BatteryTempC, const FRegenSpec& Spec);
    double EngineBrakeForceN(double SpeedMps, const FRegenSpec& Spec);
    void ResetState(FRegenState& State, const FRegenSpec& Spec);
    FRegenOutput Step(FRegenState& State, const FRegenSpec& Spec, double SpeedMps, double Soc,
        const double BrakeForceN[4], const double CapacityN[4], double Dt);
}
