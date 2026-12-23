#pragma once
#include "CoreMinimal.h"

// Stage 3 drivetrain layer. Pure POD structs (no TArray/allocations) so it can
// live in the Chaos physics callback state. Covers torque curves, gearbox and
// shift cuts, differential locking / torque vectoring, energy and regen
// limits, and launch control. Defaults reproduce the calibrated single-speed
// SU7 Ultra EV allocation exactly.
namespace TourDrivetrain
{
    struct FTorqueCurve
    {
        struct FPoint
        {
            double Rpm=0., TorqueNm=0.;
        };
        static constexpr int32 MaxPoints=8;
        FPoint Points[MaxPoints];
        int32 NumPoints=0;
        // Analytic path matches TourUltra::FMotor::TorqueNm operation for
        // operation at the calibrated parameters.
        bool bAnalytic=false;
        double StallNm=0., MaxRpm=0., PeakW=0., PowerFalloff=.20;
        static FTorqueCurve Analytic(double InStallNm,double InMaxRpm,double InPeakW,double InPowerFalloff=.20);
        static FTorqueCurve FromPoints(const FPoint* InPoints,int32 Count);
        double TorqueAt(double Rpm) const;
        double PowerAt(double Rpm) const;
    };

    struct FShiftConfig
    {
        static constexpr int32 MaxGears=8;
        double Ratios[MaxGears]={1.,1.,1.,1.,1.,1.,1.,1.};
        int32 NumGears=1;
        double FinalDrive=1.;
        double UpRpm=1.e9, DownRpm=0.;
        double CutSeconds=.12, RevMatchSeconds=.18, RevMatchBlipNm=80.;
        bool bAuto=false;
    };
    struct FShiftState
    {
        int32 Gear=0, PendingGear=-1;
        double CutRemaining=0., BlipRemaining=0.;
        int32 Shifts=0;
        void Reset();
    };
    struct FShiftOutput
    {
        double TorqueScale=1., BlipTorqueNm=0.;
        int32 Gear=0;
        bool bShifting=false;
    };
    double GearRatio(const FShiftConfig&,int32 Gear);
    double MotorRpmFromWheel(double WheelRpm,const FShiftConfig&,int32 Gear);
    double WheelRpmFromMotor(double MotorRpm,const FShiftConfig&,int32 Gear);
    FShiftOutput StepGearbox(FShiftState&,const FShiftConfig&,double MotorRpm,double Throttle,
        double Dt,bool bUpshift=false,bool bDownshift=false);

    enum class EDiffMode : uint8 { Open, Lsd, Locked, Vectoring };
    struct FDifferentialConfig
    {
        EDiffMode Mode=EDiffMode::Open;
        double PreloadNm=0., PowerLock=0., CoastLock=0., MaxLockNm=2500.;
        double VectorTorqueNm=0.;
    };
    struct FDifferentialOutput
    {
        double LeftNm=0., RightNm=0., LockNm=0., VectorNm=0.;
    };
    FDifferentialOutput SplitAxle(const FDifferentialConfig&,double TotalTorqueNm,
        double LeftSpeedMps,double RightSpeedMps,bool bDriving);

    struct FEnergyConfig
    {
        double UsableJ=90.*3600000.;
        double RatedW=600000., PeakW=1330000., LowSocPeakW=800000., AuxW=2000.;
        double BurstJ=(1330000.-600000.)*15., BurstRecoveryW=50000.;
        double RegenPeakW=400000., LowSpeedRegenMps=1.4;
        double GearEfficiency=.97, InverterEfficiency=.928, RegenEfficiency=.80;
        double MinSoc=.2, ChargeTaperSpan=.04;
    };
    struct FEnergyState
    {
        double Soc=.96, BoostJ=(1330000.-600000.)*15.;
        double AvailableW(const FEnergyConfig&,double Dt) const;
        void Reset(const FEnergyConfig& C) { Soc=.96; BoostJ=C.BurstJ; }
    };
    struct FEnergyOutput
    {
        double DriveW=0., RegenW=0., DcWatts=0., LimitW=0., RegenLimitW=0., RegenBlend=0.;
    };
    FEnergyOutput StepEnergy(FEnergyState&,const FEnergyConfig&,double RequestedDriveW,
        double RequestedRegenW,double SpeedMps,double Dt);
    // Friction brake force needed to fill the gap between the brake request
    // (capped by tire capacity) and the regen force actually transmitted.
    double FrictionFillN(double BrakeRequestN,double RegenForceN,double CapacityN);

    struct FLaunchConfig
    {
        bool bEnabled=false;
        double TargetSlipRatio=.12, StartSlipRatio=.08;
        double RampSeconds=1.2, SlipGain=8., MinScale=.15;
        double AbortSlipRatio=.30, AbortSeconds=.15, EndSpeedMps=28.;
    };
    struct FLaunchState
    {
        bool bActive=false, bArmed=false, bAborted=false;
        double Timer=0., AbortTime=0., MaxSlip=0.;
        int32 Runs=0, Aborts=0;
        void Reset();
    };
    struct FLaunchOutput
    {
        double TorqueScale=1., TargetSlip=0.;
        bool bActive=false, bAborted=false;
    };
    FLaunchOutput StepLaunch(FLaunchState&,const FLaunchConfig&,double Throttle,
        double SlipRatio,double SpeedMps,double Dt);

    struct FConfig
    {
        FTorqueCurve FrontCurve;
        FTorqueCurve RearCurve;
        FShiftConfig Gearbox;
        FDifferentialConfig FrontDiff, RearDiff;
        FEnergyConfig Energy;
        FLaunchConfig Launch;
        FConfig()
        {
            FrontCurve=FTorqueCurve::Analytic(500.,21000.,288000.,.20);
            RearCurve=FTorqueCurve::Analytic(635.,27200.,425000.,.20);
            Gearbox=FShiftConfig();
            FrontDiff=FDifferentialConfig();
            RearDiff=FDifferentialConfig();
            Energy=FEnergyConfig();
            Launch=FLaunchConfig();
        }
    };
    struct FState
    {
        FShiftState Shift;
        FEnergyState Energy;
        FLaunchState Launch;
        int32 DiffMode=0;
        void Reset();
    };
    struct FFrameOutput
    {
        double ShiftCut=1., LaunchScale=1., BlipTorqueNm=0.;
        int32 Gear=1, DiffMode=0;
        bool bShiftActive=false, bLaunchActive=false;
    };
    FFrameOutput StepState(FState&,const FConfig&,double FrontRpm,double RearRpm,
        double Throttle,double SlipRatio,double SpeedMps,double Dt);
}
