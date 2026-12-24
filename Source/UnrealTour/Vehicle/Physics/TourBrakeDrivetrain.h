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
    struct FRegenSpec
    {
        double PeakRegenW = 400000.;
        double PeakRegenG = .6;
        double UsableJ = 90. * 3600000.;
        double RegenEfficiency = .80;
        double AuxW = 2000.;
        double MassKg = 2435.;
        double RadiusM = .350;
        double ChargeTaperSpanSoc = .04;
        double HandoffStartMps = 0.;
        double HandoffEndMps = 1.4;
        double FrontMotorPeakW = 288000.;
        double RearMotorPeakW = 425000.;
        double FrontMotorStallNm = 500.;
        double RearMotorStallNm = 635.;
        double FrontMotorRatio = 7.5;
        double RearMotorRatio = 9.5;
        double FrontMotorMaxRpm = 21000.;
        double RearMotorMaxRpm = 27200.;
        double PowerFalloff = .20;
        double BatteryAmbientC = 35.;
        double BatteryTempDerateStartC = 45.;
        double BatteryTempDerateEndC = 60.;
        double MinThermalDerate = .25;
        double BatteryHeatCapacityJPerK = 900000.;
        double BatteryCoolWPerK = 120.;
        double BatteryHeatFraction = .02; // fraction of regen power heating the pack
        double FrictionBlendTauS = .04;
        double MinFrictionShare = 0.;
        double EngineBrakeNm = 0.;
        double EngineBrakeRatio = 8.0;
        double EngineBrakeEfficiency = .9;
        double EngineBrakeMinSpeedMps = 5.;

        static FRegenSpec Production();
    };

    struct FRegenState
    {
        double BatteryTempC = 35.;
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
        double PowerFalloff = .20);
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
