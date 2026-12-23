#pragma once
#include "CoreMinimal.h"

// Stage 2 tire model v2. Pure calculations, SI units, no UObject/world
// dependencies. The default parameter set reproduces the calibrated
// TourUltra compatibility profile exactly; optional states add relaxation
// length transient response, thermal/wear/graining/heat cycles, surface
// friction, camber thrust, aligning torque and a true slip-vector combined
// friction ellipse.
namespace TourTire
{
    enum class ESurface : uint8
    {
        DryAsphalt,
        WetAsphalt,
        Kerb,
        Grass,
        Gravel,
        Count
    };

    enum class ECombinedMode : uint8
    {
        // Calibrated production contract: lateral force follows SlipCurve and
        // never yields to drive/brake demand; longitudinal force is capped by
        // the remaining friction ellipse. Stable under ideal ABS/TCS.
        LateralPriority,
        // Dynamic combined slip: normalized longitudinal/lateral slip vector
        // drives a single curve; lateral force yields to longitudinal demand.
        FrictionEllipse
    };

    struct FParams
    {
        // Friction / load sensitivity (calibrated defaults = TourUltra::FSpec).
        double DryMu=1.22;
        double GrassMu=.50;
        double LoadRefN=6000.;
        double LoadSlope=.08;
        double LoadClampMin=.72;
        double LoadClampMax=1.10;
        // Peak and post-peak curve.
        double PeakSlipRatio=.10;
        double PeakSlipAngle=.125; // rad, 7.16 degrees
        double SlideGrip=.82;
        double SlideWidth=.8;
        // Relaxation length transients (metres of travel).
        double RelaxLongM=.08;
        double RelaxLatM=.40;
        double LowSpeedFloorMps=3.;
        double LongitudinalLowSpeedMps=6.;
        bool bLateralRelaxation=true;
        bool bLongitudinalTransient=false;
        // Thermal / wear / graining / heat cycles.
        double AmbientC=25.;
        double InitialTreadC=85.;
        double InitialCarcassC=85.;
        double OptimalTempC=90.;
        double WindowLowC=75.;
        double WindowHighC=110.;
        double ColdRefC=20.;
        double HotRefC=150.;
        double ColdGrip=.85;
        double HotGrip=.82;
        double HeatCapacityJPerK=30000.;
        double CarcassCapacityJPerK=60000.;
        double TreadCarcassConductanceWPerK=25.;
        double CoolBaseWPerK=2.;
        double CoolSpeedWPerKPerMps=.28;
        double CarcassCoolBaseWPerK=1.;
        double HeatFraction=.05;
        double HysteresisHeatPerNSpeed=.001;
        double WearRatePerMJ=2.e-5;
        double WearGripLoss=.25;
        double GrainStartTempC=60.;
        double GrainRatePerMJ=4.e-4;
        double GrainColdRatePerS=2.e-4;
        double GrainRecoveryPerS=2.e-3;
        double GrainGripLoss=.12;
        double HeatCycleLowC=60.;
        double HeatCycleHighC=85.;
        // Surface friction / rolling resistance / relaxation multipliers.
        double WetMuFactor=.62;
        double KerbMuFactor=.86;
        double GrassMuFactor=.41;
        double GravelMuFactor=.46;
        double WetCrrFactor=1.6;
        double KerbCrrFactor=1.1;
        double GrassCrrFactor=2.0;
        double GravelCrrFactor=3.2;
        double WetRelaxFactor=1.05;
        double KerbRelaxFactor=1.10;
        double GrassRelaxFactor=1.30;
        double GravelRelaxFactor=1.50;
        // Geometry-related tire terms.
        double CamberStiffnessPerRad=.9;
        double PneumaticTrailM=.045;
        double AlignDecayFactor=1.5;
    };

    struct FSurfaceParams
    {
        double Mu=1.22;
        double Crr=1.;
        double Relax=1.;
    };
    FSurfaceParams SurfaceParams(ESurface Surface,double Wetness,const FParams& P=FParams());

    struct FTireState
    {
        double RelaxKappa=0., RelaxAlpha=0.;
        double TreadC=85., CarcassC=85.;
        double Wear=0., Grain=0.;
        int32 HeatCycles=0;
        bool bInitialized=false;
        bool bHot=false;
        void Reset(const FParams& P=FParams())
        {
            RelaxKappa=RelaxAlpha=0.;
            TreadC=P.InitialTreadC;
            CarcassC=P.InitialCarcassC;
            Wear=Grain=0.;
            HeatCycles=0;
            bInitialized=false;
            bHot=TreadC>=P.HeatCycleHighC;
        }
    };

    struct FInputs
    {
        double LoadN=0., ForwardSpeed=0., LateralSpeed=0.;
        // Raw/effective slip inputs depending on the call site. Evaluate uses
        // them as effective slips; Relax() filters raw values into state.
        double SlipRatio=0., SlipAngle=0.;
        double CamberRad=0.;
        double GripScale=1.;
        double Wetness=0.;
        ESurface Surface=ESurface::DryAsphalt;
    };

    struct FOutputs
    {
        double Fx=0., Fy=0., AlignTorqueNm=0.;
        double GripN=0., Mu=0.;
        double Utilization=0., CombinedG=0.;
        double ThermalScale=1., WearScale=1.;
        double SlipRatioEff=0., SlipAngleEff=0.;
        double Qx=0., Qy=0.;
        ESurface Surface=ESurface::DryAsphalt;
    };

    double SlipCurve(double R,const FParams& P=FParams());
    double GripAtLoad(double LoadN,double Mu,const FParams& P=FParams());
    double SurfaceMu(ESurface Surface,double Wetness,const FParams& P=FParams());
    double SurfaceCrrScale(ESurface Surface,double Wetness,const FParams& P=FParams());
    double ThermalGripScale(double TempC,const FParams& P=FParams());
    double WearGripScale(const FTireState& State,const FParams& P=FParams());

    // One-step relaxation filter using exact exponential integration. First
    // call initialises to the raw slips (steady state).
    void Relax(FTireState& State,const FInputs& In,const FParams& P,double Dt);
    // Force evaluation at the supplied effective slips and optional state
    // (thermal/wear grip scaling). Non-finite or zero load returns zero force.
    FOutputs Evaluate(const FInputs& In,const FParams& P,const FTireState* State=nullptr,
        ECombinedMode Mode=ECombinedMode::LateralPriority);
    // Frictional heating, cooling, wear, graining and heat-cycle bookkeeping.
    // Uses Out.SlipRatioEff/SlipAngleEff and Out.Fx/Fy from the evaluation.
    void StepThermal(FTireState& State,const FInputs& In,const FOutputs& Out,
        const FParams& P,double Dt);

    // Wheel-spin dynamics: torque-driven wheel speed with tire relaxation,
    // thermal update and combined-slip force. Intended for Stage 3/5/7 and
    // tire unit tests. Brake torque always opposes rotation; Omega >= 0.
    struct FWheelDynamicsState
    {
        double Omega=0.;
        FTireState Tire;
        bool bInitialized=false;
        bool bLocked=false;
    };
    FOutputs StepWheel(FWheelDynamicsState& Wheel,double InertiaKgM2,double RadiusM,
        const FInputs& In,double DriveTorqueNm,double BrakeTorqueNm,const FParams& P,
        ECombinedMode Mode,double Dt);
}
