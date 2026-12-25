#include "UltraDrive.h"
#include "TourAero.h"
#include <new>

namespace TourUltra
{
double FMotor::Rpm(double TreadMps) const
{
    return FMath::Abs(TreadMps)*Ratio*30./(UE_DOUBLE_PI*FSpec::Radius);
}

double FMotor::TorqueNm(double RpmValue) const
{
    const double Speed=FMath::Abs(RpmValue);
    const double Taper=1.-FMath::SmoothStep(.97*MaxRpm,MaxRpm,Speed);
    // Bound shaft output beyond the torque/power intersection. A finite
    // voltage/current envelope is approximated here, not an OEM motor map.
    const double Omega=Speed*UE_DOUBLE_PI/30.;
    const double AboveBase=FMath::Max(0.,Omega*StallNm/PeakW-1.);
    const double AvailableW=PeakW/(1.+FSpec::PowerFalloff*AboveBase);
    return Taper*FMath::Min(StallNm,AvailableW/FMath::Max(1.,Omega));
}

double FBattery::AvailableW(double Dt) const
{
    const double Peak=FMath::Lerp(800000.,FSpec::PeakW,FMath::Clamp((Soc-.20)/.70,0.,1.))
        * FMath::Clamp(Soc/.20,0.,1.);
    return FMath::Min3(Peak,FSpec::RatedW+BoostJ/Dt,Soc*FSpec::UsableJ/Dt);
}

void FBattery::Advance(double DCWatts,double Dt)
{
    Soc=FMath::Clamp(Soc-DCWatts*Dt/FSpec::UsableJ,0.,1.);
    // Provisional overload integral. Recovery is deliberately slower than discharge.
    BoostJ=FMath::Clamp(BoostJ+FMath::Min(50000.,FSpec::RatedW-DCWatts)*Dt,0.,FSpec::BurstJ);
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
    return FSpec::GearEfficiency*FMath::Min(Shaft/FSpec::Radius,Electrical/FMath::Max(.01,FMath::Abs(V)));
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
    // Active GT aero map (level reference equals the calibrated drag/downforce
    // curves exactly; pitch/ride-height/roll/yaw sensitivities are enabled).
    if (bGT3)
    {
        // Fixed-wing GT3 race aero: high downforce (ClA 2.40), no airbrake.
        TourAero::FAeroMap GT3Map=TourAero::FAeroMap::GT3Race();
        GT3Map.CdA=Prof.BaseCdA;
        GT3Map.DownArea=Prof.BaseClA;
        GT3Map.FrontBalance=Prof.FrontAeroBalance;
        GT3Map.WheelbaseM=Prof.WheelbaseM;
        GT3Map.CgFromFrontAxleM=Prof.CgFromFrontAxleM;
        TourAero::FAeroState AS;
        AS.SpeedMps=SpeedMps;
        AS.RideHeightFrontM=VS.AeroRideHeightFrontM;
        AS.RideHeightRearM=VS.AeroRideHeightRearM;
        AS.PitchRad=VS.AeroPitchRad;
        AS.RollRad=VS.AeroRollRad;
        AS.YawRad=VS.AeroYawRad;
        AS.DraftFactor=VS.AeroDraft;
        AS.CoolantTempC=VS.AeroCoolantTempC;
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
        AS.DraftFactor=VS.AeroDraft;
        AS.CoolantTempC=VS.AeroCoolantTempC;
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
        Out.AeroWheelDownN[0]=.2*Out.DownN;
        Out.AeroWheelDownN[1]=.2*Out.DownN;
        Out.AeroWheelDownN[2]=.3*Out.DownN;
        Out.AeroWheelDownN[3]=.3*Out.DownN;
        Out.AeroSideN=0.;
        Out.AeroYawMomentNm=0.;
        Out.AeroCopFromFrontM=1.8;
    }
    Out.LimitW=Pack.AvailableW(Dt);
    const double Aux=FMath::Min(FSpec::AuxW,Out.LimitW);
    const double WheelBudget=(Out.LimitW-Aux)*FSpec::InverterMotorEfficiency*FSpec::GearEfficiency;
    // Progressive pedal with brake priority. No power requested during a backwards roll
    // until forward torque arrests it near rest (handled by friction braking below).
    const double Gas=Brake>0. ? 0. : FMath::Clamp(Pedal,0.,1.);
    const double Stop=FMath::Clamp(Brake,0.,1.);
    Out.BrakeInput=Stop;
    double Demand=Gas*(.4+.6*Gas);
    // Step 3: initialize/measure wheel rotational state before the brake and
    // assist controllers consume slip. The observer uses the previous
    // substep's integrated omega with the current vehicle speed.
    if (VS.bWheelDynamics)
    {
        for (int32 I=0; I<4; ++I)
        {
            if (!VS.WheelDynInitialized[I])
            {
                VS.WheelOmega[I]=FMath::IsFinite(C[I].SpeedMps) ? C[I].SpeedMps/FSpec::Radius : 0.;
                VS.WheelDynInitialized[I]=true;
            }
            const double Den=FMath::Max(FMath::Abs(C[I].SpeedMps),TP.SlipSpeedFloorMps);
            VS.WheelSlipMeasured[I]=FMath::Clamp((VS.WheelOmega[I]*FSpec::Radius-C[I].SpeedMps)/
                FMath::Max(.1,Den),-1.5,2.0);
        }
    }
    // Surface environment is needed by both the brake controller and assists;
    // compute it once per substep (stateful, order unchanged relative to tire
    // thermal/force updates).
    TourBrakeSurface::FEnvironmentOutput SurfOut;
    const bool bUseBrakeSurface=VS.bBrakePackage&&VS.bBrakeSurfaceActive;
    const double WetMode=(VS.bBrakePackage&&VS.BrakeControllerConfig.bWetMode) ? 1. : 0.;
    if (bUseBrakeSurface)
    {
        TourBrakeSurface::FStepInput SIn;
        SIn.SpeedMps=SpeedMps;
        SIn.Dt=Dt;
        SIn.SurfaceTempC=35.;
        SIn.GradientDeg=0.;
        SIn.CrossSlopeDeg=0.;
        for (int32 I=0; I<4; ++I)
        {
            SIn.LoadN[I]=C[I].LoadN;
            SIn.SlipRatio[I]=VS.Tire[I].RelaxKappa;
            SIn.Wetness=FMath::Max(SIn.Wetness,FMath::Max(FMath::Clamp(C[I].Wetness,0.,1.),WetMode));
            int32 Mapped=0;
            if (C[I].SurfaceKind<0) Mapped=C[I].Asphalt?0:6;
            else
            {
                switch (C[I].SurfaceKind)
                {
                case 1: Mapped=1; break; // wet asphalt
                case 2: Mapped=3; break; // kerb
                case 3: Mapped=6; break; // grass
                case 4: Mapped=5; break; // gravel
                default: Mapped=0; break; // dry
                }
            }
            SIn.Surface[I]=Mapped;
        }
        SurfOut=TourBrakeSurface::Step(VS.BrakeSurfaceState,SIn);
    }
    const auto MixedSurfaceMu=[&](int32 I) -> double
    {
        const double FK=FMath::Clamp(C[I].KerbFraction,0.,1.);
        const double FG=FMath::Clamp(C[I].GrassFraction,0.,1.);
        const double FOff=FMath::Clamp(C[I].OffTrackFraction,0.,1.);
        if (FK+FG+FOff<=1.e-4) return 1.;
        const double DryMu=TP.SurfaceMu[0];
        const double KerbMu=TP.SurfaceMu[2];
        const double GrassMu=TP.SurfaceMu[3];
        const double FDry=FMath::Max(0.,1.-FK-FG);
        const double BlendMu=FDry*DryMu+FK*KerbMu+FG*GrassMu+
            FMath::Clamp(FOff-FG,0.,1.)*TP.SurfaceMu[4];
        const double DomMu=C[I].SurfaceKind==2 ? KerbMu :
            (C[I].SurfaceKind==3 ? GrassMu : DryMu);
        return DomMu>1.e-6 ? FMath::Clamp(BlendMu/FMath::Max(.5,DomMu),.55,1.15) : 1.;
    };
    // Pre-assist wheel drive torque demand (before TC/ESC/launch cuts) used by
    // TC feed-forward and wheel rotational dynamics.
    double PreAssistDriveTorqueNm[4]={0.,0.,0.,0.};
    for (int32 I=0; I<4; ++I)
    {
        const TourUltra::FMotor& Motor=I<2 ? FrontMotor : RearMotor;
        const int32 N=I<2 ? 2 : 1;
        const double Rpm=Motor.Rpm(FMath::Abs(C[I].SpeedMps));
        PreAssistDriveTorqueNm[I]=Demand*Motor.TorqueNm(Rpm)*Motor.Ratio*FSpec::GearEfficiency/
            FMath::Max(1,N);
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
        AIn.Throttle=Gas;
        AIn.Brake=Stop;
        AIn.Dt=Dt;
        for (int32 I=0; I<4; ++I)
        {
            const double Kappa=FMath::IsFinite(VS.Tire[I].RelaxKappa) ?
                FMath::Max(0.,VS.Tire[I].RelaxKappa) : 0.;
            const double AlphaNorm=TP.PeakSlipAngle>1.e-6 ? C[I].SlipAngleRad/TP.PeakSlipAngle : 0.;
            AIn.WheelSlipRatio[I]=FMath::Sqrt(Kappa*Kappa+FMath::Square(AlphaNorm*TP.PeakSlipRatio));
            AIn.bDrivenWheel[I]=bGT3 ? (I>=2) : true;
            AIn.SurfaceKind[I]=C[I].SurfaceKind>=0 ? C[I].SurfaceKind : (C[I].Asphalt?0:3);
            AIn.WheelSlipRatioMeasured[I]=VS.bWheelDynamics ?
                FMath::Max(0.,VS.WheelSlipMeasured[I]) : 0.;
            AIn.WheelOmegaRad[I]=VS.bWheelDynamics ? VS.WheelOmega[I] : 0.;
            AIn.WheelDriveTorqueRequestNm[I]=PreAssistDriveTorqueNm[I];
            const double EffMuScale=(bUseBrakeSurface?SurfOut.MuScale[I]:1.)*MixedSurfaceMu(I);
            AIn.WheelGripN[I]=FMath::Max(1.,C[I].LoadN*TP.SurfaceMu[0]*
                FMath::Clamp(C[I].GripScale,0.,1.)*EffMuScale);
            AIn.WheelBrakeCapacityNm[I]=AIn.WheelGripN[I]*WheelRadius;
            AIn.bWheelLocked[I]=VS.bWheelDynamics && VS.WheelLocked[I];
            AIn.bWheelSpinning[I]=VS.bWheelDynamics && VS.WheelSpinning[I];
            AIn.SurfaceMuScale[I]=EffMuScale;
        }
        AIn.Wetness=FMath::Max(C[0].Wetness,WetMode);
        AIn.LateralAccelMps2=VS.AssistLateralAccelMps2;
        AIn.YawAccelRadS2=VS.AssistYawAccelRadS2;
        AIn.RollRad=VS.AssistRollRad;
        AIn.SteerRateRadS=VS.AssistSteerRateRadS;
        AIn.DownforceN=VS.AssistDownforceN;
        AIn.WheelRadiusM=FSpec::Radius;
        AIn.bUseMeasuredWheelSlip=VS.AssistConfig.bUseWheelSlipSensor;
        AIn.bLaunchArmed=(Gas>.9&&Stop<.05&&FMath::Abs(SpeedMps)<1.);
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
        Out.AssistVectorLevel=VS.AssistConfig.VectorLevel;
        Out.AssistLaunchLevel=VS.AssistConfig.LaunchLevel;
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
    }
    // Calibrated launch traction envelope: forward drive is capped at the
    // homologated road-tyre traction force while braking/cornering use the
    // full race compound. This preserves 0-100/0-400 m and top speed.
    if (VS.bBrakePackage && VS.LaunchEnvelope.bEnabled && Demand>1.e-9 && !bGT3)
    {
        const double FullDriveForce=FullDriveN(SpeedMps,Out.LimitW);
        double OldTraction=0.;
        for (int32 I=0; I<4; ++I)
            OldTraction+=TourBrakeGrip::GripAtLoad(C[I].LoadN,VS.LaunchEnvelope.RoadMu,
                VS.LaunchEnvelope.RoadLoadRefN,VS.LaunchEnvelope.RoadLoadSlope,.72,1.10)*
                FMath::Clamp(C[I].GripScale,0.,1.);
        if (FullDriveForce>1.&&OldTraction>1.)
        {
            // Apply the homologated traction cap to high-power launches only;
            // light partial throttle keeps the direct pedal response (and the
            // calibrated ground/kerb drive input) untouched.
            const double ThrottleBlend=FMath::SmoothStep(.25,.85,double(Gas));
            const double EnvScale=FMath::Clamp(OldTraction*VS.LaunchEnvelope.TractionGain/FullDriveForce,.15,1.);
            Demand*=FMath::Lerp(1.,EnvScale,ThrottleBlend);
        }
    }
    double Capacity[4],Compliance[4],DriveGripN[4],Qy[4],AlphaEff[4],ThermalScale[4],WearScale[4],CrrAll[4];
    TourTire::ESurface Surface[4];
    for (int32 I=0; I<4; ++I)
    {
        FWheel& W=Out.Wheel[I];
        TourTire::ESurface Sur=C[I].Asphalt ? TourTire::ESurface::DryAsphalt : TourTire::ESurface::Grass;
        if (C[I].SurfaceKind>=0)
            Sur=static_cast<TourTire::ESurface>(FMath::Clamp(C[I].SurfaceKind,0,TourTire::SurfaceCount-1));
        Surface[I]=Sur;
        TourTire::FTireState& TS=VS.Tire[I];
        // Explicit/classified non-dry surfaces compute load-sensitive grip
        // from the surface table; dry asphalt keeps the averaged MeanGripN
        // straight-line path so the calibrated envelope is bit-exact.
        const bool bSurfaceOverride=C[I].SurfaceKind>=0&&C[I].SurfaceKind!=int32(TourTire::ESurface::DryAsphalt);
        const double BaseGrip=bUseBrakeSurface ?
            TourTire::GripAtLoad(C[I].LoadN,TourTire::ESurface::DryAsphalt,0.,TP)*SurfOut.MuScale[I] :
            (bSurfaceOverride ?
                TourTire::GripAtLoad(C[I].LoadN,Sur,C[I].Wetness,TP) :
                (C[I].MeanGripN>=0. ? C[I].MeanGripN : TourTire::GripAtLoad(C[I].LoadN,Sur,C[I].Wetness,TP)));
        // Step 3 mixed-surface friction blend from Step 2 footprint fractions:
        // weighted μ relative to the dominant surface. Dry-only patches and
        // the straight/compat path (fractions 0) are exactly neutral.
        const double MixedMuFactor=MixedSurfaceMu(I);
        const double TScale=VS.bThermal ? TourTire::ThermalGripScale(TS.TreadC,TP) : 1.;
        const double WScale=VS.bThermal ? TourTire::WearGripScale(TS,TP) : 1.;
        const double PScale=VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.;
        ThermalScale[I]=TScale;
        WearScale[I]=WScale;
        const double SlideScale=VS.bWheelDynamics ? FMath::Clamp(VS.WheelSlideScale[I],.45,1.) : 1.;
        W.GripN=BaseGrip*TScale*WScale*PScale*FMath::Clamp(C[I].GripScale,0.,1.)*
            SlideScale*MixedMuFactor;
        W.SurfaceMuScale=(bUseBrakeSurface?SurfOut.MuScale[I]:1.)*MixedMuFactor;
        if (VS.bBrakePackage)
        {
            const double OldRaw=TourBrakeGrip::GripAtLoad(C[I].LoadN,VS.LaunchEnvelope.RoadMu,
                VS.LaunchEnvelope.RoadLoadRefN,VS.LaunchEnvelope.RoadLoadSlope,.72,1.10);
            const double NewRaw=TourBrakeGrip::GripAtLoad(C[I].LoadN,TP.SurfaceMu[0],TP.LoadRefN,
                TP.LoadSlope,TP.LoadClampMin,TP.LoadClampMax);
            DriveGripN[I]=NewRaw>1.e-6 ? W.GripN*(OldRaw/NewRaw) : W.GripN;
        }
        else DriveGripN[I]=W.GripN;
        const double RawAlpha=C[I].SlipAngleRad;
        const double Speed=FMath::Abs(C[I].SpeedMps);
        const int32 SurfIndex=FMath::Clamp(int32(Sur),0,TourTire::SurfaceCount-1);
        const double RelaxScale=TP.SurfaceRelaxScale[SurfIndex]>0. ? TP.SurfaceRelaxScale[SurfIndex] : 1.;
        if (VS.bTransient)
        {
            if (!TS.bInitialized) TS.RelaxAlpha=RawAlpha;
            else
            {
                const double TauLat=TP.RelaxLatM*RelaxScale/FMath::Max(Speed,TP.LowSpeedFloorMps);
                if (TauLat>1.e-9) TS.RelaxAlpha+=(RawAlpha-TS.RelaxAlpha)*(1.-FMath::Exp(-Dt/TauLat));
                else TS.RelaxAlpha=RawAlpha;
            }
            AlphaEff[I]=TS.RelaxAlpha;
        }
        else
        {
            TS.RelaxAlpha=RawAlpha;
            AlphaEff[I]=RawAlpha;
        }
        Qy[I]=-AlphaEff[I]/TP.PeakSlipAngle;
        // Friction ellipse: lateral force follows the effective slip-shape
        // curve and default ABS/TCS caps longitudinal force to preserve
        // lateral grip in the calibrated compatibility mode.
        Capacity[I]=W.GripN*TourTire::LongitudinalLimit(Qy[I],TP);
        Compliance[I]=TP.PeakSlipRatio*Speed/FMath::Max(1.,DriveGripN[I]);
        CrrAll[I]=bUseBrakeSurface ? SurfOut.Rolling[I] :
            (VS.bSurfaceActive ? TourTire::SurfaceRollingResistance(Sur,C[I].Wetness,TP) : FSpec::Crr);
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
        CB.WheelRadiusM=WheelRadius;
        CB.Dt=Dt;
        for (int32 I=0; I<4; ++I)
        {
            CB.WheelSpeedMps[I]=C[I].SpeedMps;
            CB.SlipRatio[I]=(VS.bWheelDynamics && VS.BrakeControllerConfig.Abs.bUseWheelSlipSensor) ?
                VS.WheelSlipMeasured[I] : VS.Tire[I].RelaxKappa;
            CB.TireCapacityN[I]=Capacity[I];
            CB.TireLoadN[I]=C[I].LoadN;
            CB.LateralUtilization[I]=FMath::Clamp(TourTire::SlipShape(FMath::Abs(Qy[I]),TP),0.,1.);
            CB.SurfaceMuScale[I]=(bUseBrakeSurface?SurfOut.MuScale[I]:1.)*MixedSurfaceMu(I);
            CB.CoolingScale[I]=bUseBrakeSurface?SurfOut.DebrisCoolingScale:1.;
            CB.EscTorqueDeltaNm[I]=VS.bAssists ? VS.AssistBrakeDeltaNm[I] : 0.;
            CB.AvailableRegenTorqueNm[I]=bGT3 ? 0. : TourBrakeDrivetrain::AvailableRegenForceN(I,
                C[I].SpeedMps,Dt,Pack.Soc,VS.RegenState.BatteryTempC,VS.RegenSpec)*WheelRadius*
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
        Out.BrakeFluidMaxC=40.;
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            const auto& BO=CBOut.Wheel[I];
            const double Direction=FMath::Clamp(C[I].SpeedMps/.6,-1.,1.);
            // Keep the old reverse-roll friction braking priority.
            const double FrictionTorque=C[I].SpeedMps<-.1 ?
                FMath::Max(Stop,Gas)*(I<2 ? 4500. : 2500.)-BO.RegenTorqueNm : BO.TotalTorqueNm;
            W.BrakeN=Direction*FMath::Min(FMath::Max(0.,FrictionTorque)/WheelRadius,Capacity[I]);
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
            const double ReqTorque=(I<2 ? VS.BrakeSpec.MaxTorqueFrontNm : VS.BrakeSpec.MaxTorqueRearNm)*Stop;
            const double CapTorque=Capacity[I]*WheelRadius;
            BIn.WheelSlipRatio[I]=CapTorque>1.e-6 ?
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
            const double Direction=FMath::Clamp(C[I].SpeedMps/.6,-1.,1.);
            const double FrictionTorque=C[I].SpeedMps<-.1 ?
                FMath::Max(Stop,Gas)*(I<2 ? 4500. : 2500.)-BOut.RegenTorqueNm[I] : BOut.TorqueNm[I];
            W.BrakeN=Direction*FMath::Min(FMath::Max(0.,FrictionTorque)/WheelRadius,Capacity[I]);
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
    if (!bGT3)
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
        const double VectorScale=M==1 ? FMath::Clamp(1.+AOut.VectorBias,0.,1.6) :
            (M==2 ? FMath::Clamp(1.-AOut.VectorBias,0.,1.6) : 1.);
        const double MotorDemand=Demand*FMath::Clamp(1.-WheelCut,0.,1.)*LaunchScale*VectorScale;
        double Low=0., High=FMath::Min3(Capacity[L],Capacity[R],MotorDemand*Motor.StallNm*Factor);
        if (FMath::Min(C[L].SpeedMps,C[R].SpeedMps)<-.1 || WheelBudget<=0.) High=0.;
        for (int32 J=0; J<18 && High-Low>1.e-4; ++J)
        {
            const double Trial=.5*(Low+High);
            const double Speed=FMath::Abs(BaseSpeed+Slope*Trial);
            if (Trial<=MotorDemand*Motor.TorqueNm(Motor.Rpm(Speed))*Factor && Trial*N*Speed<=WheelBudget*Share)
                Low=Trial;
            else High=Trial;
        }
        const double ReqRpm=Motor.Rpm(FMath::Abs(BaseSpeed));
        const double MapWheelTorqueNm=MotorDemand*Motor.TorqueNm(ReqRpm)*Motor.Ratio*
            FSpec::GearEfficiency/FMath::Max(1,N);
        const double PowerWheelTorqueNm=WheelBudget*Share*FSpec::Radius/
            (FMath::Max(1,N)*FMath::Max(1.,FMath::Abs(BaseSpeed)));
        const double ReqWheelTorqueNm=FMath::Max(0.,FMath::Min(MapWheelTorqueNm,PowerWheelTorqueNm));
        for (int32 I=L; I<=R; ++I)
        {
            FWheel& W=Out.Wheel[I];
            TourTire::FTireState& TS=VS.Tire[I];
            W.DriveN=Low;
            W.TcCutPerWheel=WheelCut;
            W.DriveCutPerWheel=WheelCut;
            W.TvBrakeDeltaNm=0.;
            W.WheelDriveTorqueRequestNm=ReqWheelTorqueNm;
            VS.WheelDriveTorqueRequestNm[I]=ReqWheelTorqueNm;
            W.SlipRatio=TP.PeakSlipRatio*(Low-W.BrakeN)/FMath::Max(1.,W.GripN);
            W.TreadMps=C[I].SpeedMps+Compliance[I]*(Low-W.BrakeN);
            const double Request=Low-W.BrakeN-W.RollingN;
            const double Speed=FMath::Abs(C[I].SpeedMps);
            const double Y=W.GripN>1.e-9 ? FMath::Clamp(Request/FMath::Max(1.e-9,W.GripN),-1.,1.) : 0.;
            const double KappaTarget=W.GripN>1.e-9 ?
                FMath::Sign(Y)*(FMath::Abs(Y)>=1. ? 1. : 1.-FMath::Pow(1.-FMath::Abs(Y),1./3.))*TP.PeakSlipRatio : 0.;
            if (VS.bTransient)
            {
                if (Gas<=1.e-9 && Stop<=1.e-9) TS.RelaxKappa=KappaTarget;
                else if (!TS.bInitialized) TS.RelaxKappa=KappaTarget;
                else if (VS.bLongitudinalTransient)
                {
                    const int32 SurfIndex=FMath::Clamp(int32(Surface[I]),0,TourTire::SurfaceCount-1);
                    const double Relax=TP.SurfaceRelaxScale[SurfIndex]>0. ? TP.SurfaceRelaxScale[SurfIndex] : 1.;
                    const double TauLong=TP.RelaxLongM*Relax/FMath::Max(Speed,TP.LowSpeedFloorMps);
                    TS.RelaxKappa+=(KappaTarget-TS.RelaxKappa)*
                        (TauLong>1.e-9 ? 1.-FMath::Exp(-Dt/TauLong) : 1.);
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
                In.Wetness=C[I].Wetness;
                In.Surface=Surface[I];
                const TourTire::FOutputs TO=TourTire::Evaluate(In,TP,TourTire::ECombinedMode::FrictionEllipse);
                const double ScaleFactor=TO.GripN>1.e-9 ? W.GripN/TO.GripN : 0.;
                // Progressive combined-slip law: lateral force follows the
                // FrictionEllipse slip-vector direction (yields under drive/
                // brake demand), while longitudinal force keeps the calibrated
                // request/ellipse allocation so corner-exit traction and the
                // calibrated acceleration envelope are preserved.
                double QxBase=0.,FxBase=0.,FyBase=0.,GBase=0.;
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,QxBase,FxBase,FyBase,GBase,TP);
                const double LatBlend=FMath::Clamp((FMath::Abs(Qy[I])-.02)/.13,0.,1.);
                Fx=FMath::Lerp(TO.Fx*ScaleFactor,FxBase,LatBlend);
                const double FyEllipse=TO.Fy*ScaleFactor;
                Fy=FMath::Lerp(FyBase,FyEllipse,FMath::Clamp(VS.CombinedLateralYield,0.,1.));
                Fy*=FMath::Clamp(VS.ActiveLateralGripScale,.9,1.1);
                // Re-enforce the friction circle after the GT tuning scale.
                const double Mag=FMath::Sqrt(Fx*Fx+Fy*Fy);
                if (Mag>W.GripN&&Mag>1.e-9)
                {
                    Fx*=W.GripN/Mag;
                    Fy*=W.GripN/Mag;
                }
                W.AlignTorqueNm=TO.AlignTorqueNm*ScaleFactor;
                W.Qx=TO.NormalizedLongSlip;
                W.Qy=TO.NormalizedLatSlip;
                G=W.GripN>1.e-9 ? FMath::Sqrt(Fx*Fx+Fy*Fy)/W.GripN : 0.;
            }
            else
            {
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,W.Qx,Fx,Fy,G,TP);
                const double Rho=FMath::Sqrt(FMath::Square(W.SlipRatio/TP.PeakSlipRatio)+Qy[I]*Qy[I]);
                const double Trail=TP.PneumaticTrailM/(1.+4.*Rho*Rho);
                W.AlignTorqueNm=Trail*Fy;
            }
            W.Fx=Fx;
            W.LateralN=Fy;
            W.Qy=Qy[I];
            W.CombinedG=G;
            W.SlipAngleEffRad=AlphaEff[I];
            W.RelaxAlphaRad=TS.RelaxAlpha;
            W.RelaxKappa=TS.RelaxKappa;
            W.MuScale=ThermalScale[I]*WearScale[I]*(VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.);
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
        }
        else
        {
            const double Charge=FMath::Clamp((1.-Pack.Soc)/.04,0.,1.);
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
            *FMath::SmoothStep(0.,1.4,Tread);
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
    if (bGT3)
    {
        // --- GT3 RWD: 5.2 L naturally aspirated V10, 6-speed sequential ---
        // Engine speed follows the driven rear wheels; below the launch
        // threshold the clutch slips and lets the engine rev with throttle.
        const double TwoPi=UE_DOUBLE_PI*2.;
        const double Vrear=.5*(C[2].SpeedMps+C[3].SpeedMps);
        const double AbsV=FMath::Abs(Vrear);
        auto WheelRpmForGear=[&](int32 G)
        {
            const int32 Index=FMath::Clamp(G,1,6)-1;
            return AbsV*Prof.GearRatios[Index]*Prof.FinalDrive*60./(TwoPi*WheelRadius);
        };
        if (VS.ShiftTimer>0.) VS.ShiftTimer=FMath::Max(0.,VS.ShiftTimer-Dt);
        const double WheelRpm=WheelRpmForGear(VS.Gear);
        if (VS.ShiftTimer<=0.)
        {
            if (VS.Gear<6 && VS.EngineRpm>=Prof.UpshiftRpm && Gas>.05)
            {
                ++VS.Gear;
                VS.ShiftTimer=Prof.ShiftTimeS;
                ++VS.ShiftEvents;
            }
            else if (VS.Gear>1 && VS.EngineRpm<Prof.DownshiftRpm)
            {
                const double LowerRpm=WheelRpmForGear(VS.Gear-1);
                if (LowerRpm<Prof.UpshiftRpm*.94)
                {
                    --VS.Gear;
                    VS.ShiftTimer=Prof.ShiftTimeS;
                    ++VS.ShiftEvents;
                }
            }
            else if (VS.Gear>1 && AbsV<.5 && WheelRpm<Prof.IdleRpm)
            {
                VS.Gear=1;
            }
        }
        const double LaunchRpm=Prof.IdleRpm+Gas*1600.;
        const double RpmTarget=FMath::Max(WheelRpmForGear(VS.Gear),LaunchRpm);
        VS.EngineRpm+=(RpmTarget-VS.EngineRpm)*FMath::Clamp(Dt/.035,0.,1.);
        VS.EngineRpm=FMath::Clamp(VS.EngineRpm,Prof.IdleRpm,Prof.RedlineRpm);
        const double OmegaPeak=Prof.PowerPeakRpm*TwoPi/60.;
        const double PowerTorque=Prof.PeakPowerW/FMath::Max(1.,OmegaPeak);
        auto EngineTorque=[&](double Rpm)
        {
            const double R=FMath::Clamp(Rpm,Prof.IdleRpm,Prof.RedlineRpm);
            double T;
            if (R<=Prof.TorquePeakRpm+500.)
                T=Prof.PeakTorqueNm*(.62+.38*FMath::SmoothStep(Prof.IdleRpm,4200.,R));
            else
            {
                const double From=Prof.TorquePeakRpm+500.;
                const double ToPeak=FMath::Lerp(Prof.PeakTorqueNm,PowerTorque,
                    FMath::Clamp((R-From)/FMath::Max(1.,Prof.PowerPeakRpm-From),0.,1.));
                T=R<=Prof.PowerPeakRpm ? ToPeak
                    : FMath::Lerp(PowerTorque,PowerTorque*.80,
                        FMath::Clamp((R-Prof.PowerPeakRpm)/FMath::Max(1.,Prof.RedlineRpm-Prof.PowerPeakRpm),0.,1.));
            }
            // Soft limiter.
            T*=1.-FMath::SmoothStep(Prof.RedlineRpm-180.,Prof.RedlineRpm,R);
            return T;
        };
        const double GearTotal=Prof.GearRatios[FMath::Clamp(VS.Gear,1,6)-1]*Prof.FinalDrive;
        const double EngineT=EngineTorque(VS.EngineRpm);
        VS.EngineTorqueNm=EngineT*Demand;
        const bool bShifting=VS.ShiftTimer>0.;
        double FdriveTotal=bShifting ? 0. :
            EngineT*GearTotal*Prof.DrivetrainEfficiency/WheelRadius*Demand;
        // Off-throttle engine braking (fades out near walking pace).
        if (!bShifting && Gas<.02 && Stop<.02 && AbsV>1.)
        {
            const double RpmFrac=FMath::Clamp((VS.EngineRpm-2000.)/FMath::Max(1.,Prof.RedlineRpm-2000.),0.,1.);
            const double BrakeNm=Prof.EngineBrakeNm*(.35+.65*RpmFrac);
            FdriveTotal-=BrakeNm*GearTotal*Prof.DrivetrainEfficiency/WheelRadius*
                FMath::SmoothStep(.8,3.,AbsV);
        }
        // Mechanical limited-slip differential: share rear drive force by
        // loaded capacity, clamped so one wheel can carry at most 75 %.
        double RearShare[2]={.5,.5};
        const double CapSum=Capacity[2]+Capacity[3];
        if (CapSum>1.e-6)
        {
            RearShare[0]=FMath::Clamp(Capacity[2]/CapSum,.25,.75);
            RearShare[1]=1.-RearShare[0];
        }
        VS.WheelDriveTorqueRequestNm[0]=VS.WheelDriveTorqueRequestNm[1]=0.;
        VS.WheelDriveTorqueRequestNm[2]=FMath::Max(0.,FdriveTotal*RearShare[0])*WheelRadius;
        VS.WheelDriveTorqueRequestNm[3]=FMath::Max(0.,FdriveTotal*RearShare[1])*WheelRadius;
        const double Low[4]={0.,0.,
            FMath::Clamp(FdriveTotal*RearShare[0],-Capacity[2],Capacity[2]),
            FMath::Clamp(FdriveTotal*RearShare[1],-Capacity[3],Capacity[3])};
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            TourTire::FTireState& TS=VS.Tire[I];
            W.DriveN=Low[I];
            W.RegenN=0.;
            W.SlipRatio=TP.PeakSlipRatio*(Low[I]-W.BrakeN)/FMath::Max(1.,W.GripN);
            W.TreadMps=C[I].SpeedMps+Compliance[I]*(Low[I]-W.BrakeN);
            const double Request=Low[I]-W.BrakeN-W.RollingN;
            const double Speed=FMath::Abs(C[I].SpeedMps);
            const double Y=W.GripN>1.e-9 ? FMath::Clamp(Request/FMath::Max(1.e-9,W.GripN),-1.,1.) : 0.;
            const double KappaTarget=W.GripN>1.e-9 ?
                FMath::Sign(Y)*(FMath::Abs(Y)>=1. ? 1. : 1.-FMath::Pow(1.-FMath::Abs(Y),1./3.))*TP.PeakSlipRatio : 0.;
            if (VS.bTransient)
            {
                if (Gas<=1.e-9 && Stop<=1.e-9) TS.RelaxKappa=KappaTarget;
                else if (!TS.bInitialized) TS.RelaxKappa=KappaTarget;
                else if (VS.bLongitudinalTransient)
                {
                    const int32 SurfIndex=FMath::Clamp(int32(Surface[I]),0,TourTire::SurfaceCount-1);
                    const double Relax=TP.SurfaceRelaxScale[SurfIndex]>0. ? TP.SurfaceRelaxScale[SurfIndex] : 1.;
                    const double TauLong=TP.RelaxLongM*Relax/FMath::Max(Speed,TP.LowSpeedFloorMps);
                    TS.RelaxKappa+=(KappaTarget-TS.RelaxKappa)*
                        (TauLong>1.e-9 ? 1.-FMath::Exp(-Dt/TauLong) : 1.);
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
                In.Wetness=C[I].Wetness;
                In.Surface=Surface[I];
                const TourTire::FOutputs TO=TourTire::Evaluate(In,TP,TourTire::ECombinedMode::FrictionEllipse);
                const double ScaleFactor=TO.GripN>1.e-9 ? W.GripN/TO.GripN : 0.;
                double QxBase=0.,FxBase=0.,FyBase=0.,GBase=0.;
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,QxBase,FxBase,FyBase,GBase,TP);
                const double LatBlend=FMath::Clamp((FMath::Abs(Qy[I])-.02)/.13,0.,1.);
                Fx=FMath::Lerp(TO.Fx*ScaleFactor,FxBase,LatBlend);
                const double FyEllipse=TO.Fy*ScaleFactor;
                Fy=FMath::Lerp(FyBase,FyEllipse,FMath::Clamp(VS.CombinedLateralYield,0.,1.));
                Fy*=FMath::Clamp(VS.ActiveLateralGripScale,.9,1.1);
                const double Mag=FMath::Sqrt(Fx*Fx+Fy*Fy);
                if (Mag>W.GripN&&Mag>1.e-9)
                {
                    Fx*=W.GripN/Mag;
                    Fy*=W.GripN/Mag;
                }
                W.AlignTorqueNm=TO.AlignTorqueNm*ScaleFactor;
                W.Qx=TO.NormalizedLongSlip;
                W.Qy=TO.NormalizedLatSlip;
                G=W.GripN>1.e-9 ? FMath::Sqrt(Fx*Fx+Fy*Fy)/W.GripN : 0.;
            }
            else
            {
                TourTire::CombinedForcesRequest(W.GripN,Qy[I],Request,W.Qx,Fx,Fy,G,TP);
                const double Rho=FMath::Sqrt(FMath::Square(W.SlipRatio/TP.PeakSlipRatio)+Qy[I]*Qy[I]);
                const double Trail=TP.PneumaticTrailM/(1.+4.*Rho*Rho);
                W.AlignTorqueNm=Trail*Fy;
            }
            W.Fx=Fx;
            W.LateralN=Fy;
            W.Qy=Qy[I];
            W.CombinedG=G;
            W.SlipAngleEffRad=AlphaEff[I];
            W.RelaxAlphaRad=TS.RelaxAlpha;
            W.RelaxKappa=TS.RelaxKappa;
            W.MuScale=ThermalScale[I]*WearScale[I]*(VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.);
            Out.DriveN+=W.DriveN;
            Out.BrakeN+=W.BrakeN;
            Out.RollingN+=W.RollingN;
            if (I>=2)
                Out.DriveW+=FMath::Max(0.,Low[I])*FMath::Abs(W.TreadMps);
        }
        // Telemetry: Rpm[0..2] carry engine rpm; Gear is the sequential gear.
        Out.Rpm[0]=Out.Rpm[1]=Out.Rpm[2]=VS.EngineRpm;
        Out.TorqueNm[0]=Out.TorqueNm[1]=Out.TorqueNm[2]=VS.EngineTorqueNm;
        Out.Gear=VS.Gear;
        Out.RegenN=0.;
        Out.RegenW=0.;
        Out.BrakeRegenEnergyJ=0.;
    }
    // --- Step 3 production wheel rotational dynamics -------------------------
    // I_w * d(omega)/dt = T_drive - T_brake - F_x * R. The state produces
    // measured wheel slip for ABS/TC/launch (1 substep sensor lag) and an
    // emergent lockup/spin flag. Sliding beyond the peak window reduces the
    // tire grip scale (peak -> SlideGrip) on subsequent substeps, so ABS-off
    // lockup and uncontrolled wheelspin are physically visible in the
    // production force path while ABS/TC keep the calibrated envelope.
    if (VS.bWheelDynamics)
    {
        constexpr double WheelInertiaKgM2=1.2;
        int32 LockedCount=0, SpinningCount=0;
        const bool bAbsOn=VS.bBrakePackage&&VS.BrakeControllerConfig.Abs.bEnabled&&
            VS.BrakeControllerConfig.Abs.Mode!=TourBrakeController::EAbsMode::Off;
        const bool bTcOn=VS.bAssists&&VS.AssistConfig.TcLevel>1.e-6;
        const bool bLaunchLimits=VS.bAssists&&VS.AssistConfig.LaunchLevel>1.e-6&&AOut.bLaunchActive;
        const bool bSpinControlled=(bTcOn||bLaunchLimits)&&Stop<.05&&Gas>.01;
        const bool bAbsAuthority=bAbsOn&&Stop>.01;
        const bool bTcAuthority=bSpinControlled&&Gas>.01;
        for (int32 I=0; I<4; ++I)
        {
            FWheel& W=Out.Wheel[I];
            if (bAbsAuthority||bTcAuthority)
            {
                // Calibrated operating regime: ABS/TC/launch are the force
                // authority. The observer publishes a coherent omega/slip pair
                // derived from the calibrated relaxed slip command; no
                // lockup/spin slide coupling is applied, preserving the
                // calibrated envelope bit-for-bit.
                const double KappaCal=FMath::Clamp(VS.Tire[I].RelaxKappa,-1.5,2.0);
                const double OmegaV=C[I].SpeedMps/WheelRadius;
                double Omega=OmegaV*(1.+KappaCal);
                if (C[I].SpeedMps>=0. && Omega<0.) Omega=0.;
                if (C[I].SpeedMps<0. && Omega>0.) Omega=0.;
                VS.WheelOmega[I]=Omega;
                VS.WheelSlipMeasured[I]=KappaCal;
                VS.WheelLockTime[I]=FMath::Max(0.,VS.WheelLockTime[I]-2.*Dt);
                VS.WheelSpinTime[I]=FMath::Max(0.,VS.WheelSpinTime[I]-2.*Dt);
                VS.WheelLocked[I]=false;
                VS.WheelSpinning[I]=false;
                VS.WheelSlideScale[I]=1.;
                W.WheelOmegaRad=Omega;
                W.WheelSlipMeasured=KappaCal;
                W.TireSlideScale=1.;
                W.bWheelLocked=false;
                W.bWheelSpinning=false;
                continue;
            }
            // Off-controller physical regime: integrated wheel inertia with
            // actual brake torque, uncapped motor torque request and tire Fx.
            const double Dir=C[I].SpeedMps>=0. ? 1. : -1.;
            const double BrakeTorque=Dir*FMath::Max(0.,FMath::IsFinite(W.BrakeTotalTorqueNm)?W.BrakeTotalTorqueNm:0.);
            const double Fx=FMath::IsFinite(W.Fx) ? W.Fx : 0.;
            const double ReqTorque=FMath::IsFinite(VS.WheelDriveTorqueRequestNm[I]) ?
                VS.WheelDriveTorqueRequestNm[I] : 0.;
            const double DOmega=(ReqTorque-BrakeTorque-Fx*WheelRadius)/
                FMath::Max(.1,WheelInertiaKgM2);
            double Omega=VS.WheelOmega[I]+DOmega*Dt;
            if (C[I].SpeedMps>=0. && Omega<0.) Omega=0.;
            if (C[I].SpeedMps<0. && Omega>0.) Omega=0.;
            const double MaxOmega=FMath::Abs(C[I].SpeedMps)/WheelRadius*2.5+30.;
            Omega=FMath::Clamp(Omega,-MaxOmega,MaxOmega);
            VS.WheelOmega[I]=Omega;
            const double Den=FMath::Max(FMath::Abs(C[I].SpeedMps),TP.SlipSpeedFloorMps);
            double Kappa=FMath::Clamp((Omega*WheelRadius-C[I].SpeedMps)/
                FMath::Max(.1,Den),-1.5,2.0);
            // Without a brake or lock request a driven wheel cannot roll slower
            // than the vehicle; clamp the off-controller observer's negative
            // slip so TC-off acceleration shows genuine spin instead of a
            // numerical rolling-speed lag.
            if (Stop<.01 && Gas>.01 && C[I].SpeedMps>=0. && Kappa<0.)
            {
                Omega=C[I].SpeedMps/WheelRadius;
                VS.WheelOmega[I]=Omega;
                Kappa=0.;
            }
            VS.WheelSlipMeasured[I]=Kappa;
            const bool bLockCandidate=C[I].SpeedMps>1.5 && Kappa<-.55 && BrakeTorque>1.;
            VS.WheelLockTime[I]=bLockCandidate ? VS.WheelLockTime[I]+Dt :
                FMath::Max(0.,VS.WheelLockTime[I]-2.*Dt);
            VS.WheelLocked[I]=VS.WheelLockTime[I]>.02;
            const bool bSpinCandidate=C[I].SpeedMps>=0. && Kappa>.20 && ReqTorque>1.;
            VS.WheelSpinTime[I]=bSpinCandidate ? VS.WheelSpinTime[I]+Dt :
                FMath::Max(0.,VS.WheelSpinTime[I]-2.*Dt);
            VS.WheelSpinning[I]=VS.WheelSpinTime[I]>.02;
            const double Onset=FMath::Max(.18,TP.PeakSlipRatio*2.0);
            const double Full=.60;
            double SlideAmount=0.;
            // Calibrated hybrid: with ABS/TC enabled the existing calibrated
            // slip-target controllers remain the force-control authority, so
            // the wheel observer does not perturb the baseline. Lockup/spin
            // slide coupling is active when ABS is disabled (or a lock persists
            // past the 80 ms hydraulic recovery window) and when TC/launch are
            // disabled (uncontrolled wheelspin). With both controllers active
            // the observer still reports real omega/slip/lock/spin telemetry.
            if (VS.WheelLocked[I])
                SlideAmount=1.;
            else if (!bSpinControlled && FMath::Abs(Kappa)>Onset)
                SlideAmount=FMath::Clamp((FMath::Abs(Kappa)-Onset)/FMath::Max(.05,Full-Onset),0.,1.);
            if (!bSpinControlled && VS.WheelSpinning[I]) SlideAmount=FMath::Max(SlideAmount,.35);
            if (!bAbsOn && !VS.WheelLocked[I] && Kappa<-.55) SlideAmount=FMath::Max(SlideAmount,.5);
            VS.WheelSlideScale[I]=FMath::Clamp(FMath::Lerp(1.,TP.SlideGrip,SlideAmount),
                FMath::Clamp(TP.SlideGrip,.4,1.),1.);
            W.WheelOmegaRad=Omega;
            W.WheelSlipMeasured=Kappa;
            W.TireSlideScale=VS.WheelSlideScale[I];
            const bool bLockCoupled=VS.WheelLocked[I];
            const bool bSpinCoupled=VS.WheelSpinning[I];
            W.bWheelLocked=bLockCoupled;
            W.bWheelSpinning=bSpinCoupled;
            if (bLockCoupled) ++LockedCount;
            if (bSpinCoupled) ++SpinningCount;
        }
        Out.WheelLockedCount=double(LockedCount);
        Out.WheelSpinningCount=double(SpinningCount);
    }
    else
    {
        for (int32 I=0; I<4; ++I)
        {
            VS.WheelOmega[I]=0.;
            VS.WheelSlipMeasured[I]=VS.Tire[I].RelaxKappa;
            VS.WheelSlideScale[I]=1.;
            VS.WheelLocked[I]=false;
            VS.WheelSpinning[I]=false;
            Out.Wheel[I].WheelOmegaRad=0.;
            Out.Wheel[I].WheelSlipMeasured=VS.Tire[I].RelaxKappa;
            Out.Wheel[I].TireSlideScale=1.;
            Out.Wheel[I].bWheelLocked=false;
            Out.Wheel[I].bWheelSpinning=false;
        }
    }
    // Active combined-slip/longitudinal-transient telemetry keeps the physical
    // force identity in AppliedDriveN (Fx + brake + rolling). Out.DriveN keeps
    // its historical demand-based meaning (zero under brake/coast) used by
    // manual logs, steering cues and compat calibration tests.
    if (VS.bLongitudinalTransient||VS.Combined==TourTire::ECombinedMode::FrictionEllipse)
    {
        double SumFx=0.;
        for (int32 I=0; I<4; ++I) SumFx+=Out.Wheel[I].Fx;
        Out.AppliedDriveN=SumFx+Out.BrakeN+Out.RollingN;
    }
    else Out.AppliedDriveN=Out.DriveN;
    // Thermal/wear/graining update, then expose final tire state telemetry.
    for (int32 I=0; I<4; ++I)
    {
        TourTire::FTireState& TS=VS.Tire[I];
        if (VS.bThermal)
        {
            TourTire::FInputs In;
            In.LoadN=C[I].LoadN;
            In.ForwardSpeed=C[I].SpeedMps;
            In.Wetness=C[I].Wetness;
            In.Surface=Surface[I];
            In.SlipRatio=TS.RelaxKappa;
            In.SlipAngle=TS.RelaxAlpha;
            TourTire::FOutputs TO;
            TO.Fx=Out.Wheel[I].Fx;
            TO.Fy=Out.Wheel[I].LateralN;
            TO.GripN=Out.Wheel[I].GripN;
            TO.SlipRatioEff=TS.RelaxKappa;
            TO.SlipAngleEff=TS.RelaxAlpha;
            const double Veff=FMath::Max(FMath::Abs(In.ForwardSpeed),FMath::Max(TP.SlipSpeedFloorMps,.1));
            TO.SlipPowerW=FMath::Abs(TO.Fx*(TS.RelaxKappa*Veff))+
                FMath::Abs(TO.Fy*(FMath::Tan(FMath::Clamp(TS.RelaxAlpha,-1.45,1.45))*Veff));
            // Slips passed in equal the current relaxed state, so StepState's
            // relaxation stage is a no-op and only thermal/wear advances.
            TourTire::StepState(TS,In,TO,TP,Dt);
        }
        FWheel& W=Out.Wheel[I];
        W.TempC=TS.TreadC;
        W.CarcassC=TS.CarcassC;
        W.Wear=TS.Wear;
        W.Grain=TS.Grain;
        W.RelaxAlphaRad=TS.RelaxAlpha;
        W.RelaxKappa=TS.RelaxKappa;
        W.MuScale=(VS.bThermal ? TourTire::ThermalGripScale(TS.TreadC,TP)*
            TourTire::WearGripScale(TS,TP)*TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.);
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
