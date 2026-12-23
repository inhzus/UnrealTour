#include "UltraDrive.h"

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

double Drag(double SpeedMps) { return .5*FSpec::AirDensity*FSpec::CdA*SpeedMps*SpeedMps; }
double Downforce(double SpeedMps) { return .5*FSpec::AirDensity*FSpec::DownArea*SpeedMps*SpeedMps; }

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
    // forces exactly. Persistent FVehicleState enables relaxation, thermal and
    // wear; the selected combined-slip mode defaults to LateralPriority.
    FVehicleState Local;
    Local.bTransient=false;
    Local.bThermal=false;
    FVehicleState& VS=Vehicle ? *Vehicle : Local;
    const TourTire::FParams& TP=VS.Params;
    Out.DragN=Drag(SpeedMps);
    Out.DownN=Downforce(SpeedMps);
    Out.LimitW=Pack.AvailableW(Dt);
    const double Aux=FMath::Min(FSpec::AuxW,Out.LimitW);
    const double WheelBudget=(Out.LimitW-Aux)*FSpec::InverterMotorEfficiency*FSpec::GearEfficiency;
    // Progressive pedal with brake priority. No power requested during a backwards roll
    // until forward torque arrests it near rest (handled by friction braking below).
    const double Gas=Brake>0. ? 0. : FMath::Clamp(Pedal,0.,1.);
    // Stage 3 drivetrain state: gearbox shift cut, launch control and the
    // analytic torque curves. Defaults (single gear, launch off, analytic
    // curves equal to FMotor) reproduce the calibrated allocation exactly.
    const double GearboxRpm=FrontMotor.Rpm(FMath::Abs(SpeedMps));
    const double SlipMeasure=.5*(VS.Tire[0].RelaxKappa+VS.Tire[2].RelaxKappa);
    const TourDrivetrain::FFrameOutput DriveFrame=TourDrivetrain::StepState(
        VS.DriveState,VS.DriveConfig,GearboxRpm,RearMotor.Rpm(FMath::Abs(SpeedMps)),
        Gas,SlipMeasure,SpeedMps,Dt);
    Out.Gear=DriveFrame.Gear;
    Out.ShiftCut=DriveFrame.ShiftCut;
    Out.LaunchScale=DriveFrame.LaunchScale;
    Out.DiffMode=DriveFrame.DiffMode;
    const double Demand=Gas*(.4+.6*Gas)*DriveFrame.ShiftCut*DriveFrame.LaunchScale;
    const double Stop=FMath::Clamp(Brake,0.,1.);
    double Capacity[4],Compliance[4],Qy[4],AlphaEff[4],ThermalScale[4],WearScale[4],CrrAll[4];
    TourTire::ESurface Surface[4];
    for (int32 I=0; I<4; ++I)
    {
        FWheel& W=Out.Wheel[I];
        TourTire::ESurface Sur=C[I].Asphalt ? TourTire::ESurface::DryAsphalt : TourTire::ESurface::Grass;
        if (C[I].SurfaceKind>=0)
            Sur=static_cast<TourTire::ESurface>(FMath::Clamp(C[I].SurfaceKind,0,TourTire::SurfaceCount-1));
        Surface[I]=Sur;
        TourTire::FTireState& TS=VS.Tire[I];
        const double BaseGrip=C[I].MeanGripN>=0. ? C[I].MeanGripN :
            TourTire::GripAtLoad(C[I].LoadN,Sur,C[I].Wetness,TP);
        const double TScale=VS.bThermal ? TourTire::ThermalGripScale(TS.TreadC,TP) : 1.;
        const double WScale=VS.bThermal ? TourTire::WearGripScale(TS,TP) : 1.;
        const double PScale=VS.bThermal ? TourTire::PressureGripScale(TS.PressureKPa,TP) : 1.;
        ThermalScale[I]=TScale;
        WearScale[I]=WScale;
        W.GripN=BaseGrip*TScale*WScale*PScale*FMath::Clamp(C[I].GripScale,0.,1.);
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
        Compliance[I]=TP.PeakSlipRatio*Speed/FMath::Max(1.,W.GripN);
        CrrAll[I]=TourTire::SurfaceRollingResistance(Sur,C[I].Wetness,TP);
    }
    // Stage 5 braking stack: one TourBrakes::Step per substep for all four
    // wheels (pedal curve, bias, pressure lag, fade, ABS and handbrake/ESC
    // blending). ProductionCompat reproduces the old 4,500/2,500 Nm caps;
    // bBrakeV2 selects the full v2 spec.
    TourBrakes::FBrakeInput BIn;
    BIn.Pedal=Stop;
    BIn.Handbrake=0.;
    BIn.SpeedMps=SpeedMps;
    BIn.RadiusM=FSpec::Radius;
    for (int32 I=0; I<4; ++I)
    {
        const double ReqTorque=(I<2 ? VS.BrakeSpec.MaxTorqueFrontNm : VS.BrakeSpec.MaxTorqueRearNm)*Stop;
        const double CapTorque=Capacity[I]*FSpec::Radius;
        BIn.WheelSlipRatio[I]=CapTorque>1.e-6 ?
            -FMath::Clamp(ReqTorque/FMath::Max(1.,CapTorque),0.,1.)*TP.PeakSlipRatio : 0.;
        BIn.WheelSpeedMps[I]=C[I].SpeedMps;
        BIn.bAbsEnabled[I]=true;
        BIn.TireLongitudinalCapacityN[I]=Capacity[I];
        BIn.AvailableRegenTorqueNm[I]=0.;
        BIn.EscTorqueDeltaNm[I]=0.;
    }
    const TourBrakes::FBrakeOutput BOut=TourBrakes::Step(VS.BrakeState,VS.BrakeSpec,BIn,Dt);
    Out.BrakePressureFront=BOut.PressureFront;
    Out.BrakePressureRear=BOut.PressureRear;
    Out.BrakeRegenEnergyJ=BOut.RegenEnergyJ;
    for (int32 I=0; I<4; ++I)
    {
        FWheel& W=Out.Wheel[I];
        const double Direction=FMath::Clamp(C[I].SpeedMps/.6,-1.,1.);
        // Keep the old reverse-roll friction braking priority.
        const double FrictionTorque=C[I].SpeedMps<-.1 ?
            FMath::Max(Stop,Gas)*(I<2 ? 4500. : 2500.)-BOut.RegenTorqueNm[I] : BOut.TorqueNm[I];
        W.BrakeN=Direction*FMath::Min(FMath::Max(0.,FrictionTorque)/FSpec::Radius,Capacity[I]);
        W.RollingN=Direction*FMath::Min(CrrAll[I]*C[I].LoadN,Capacity[I]-FMath::Abs(W.BrakeN));
        W.DiscTempC=BOut.DiscTempC[I];
        W.BrakeFade=BOut.Fade[I];
        W.bAbsActive=BOut.bAbsActive[I];
        W.AbsScale=BOut.AbsScale[I];
        W.HandbrakeNm=BOut.HandbrakeNm[I];
    }

    // One open front differential, two independent rear motors. The DC budget is
    // partitioned by rated shaft power. Solve against loaded tread speed, including
    // slip losses, so a demand near the knee or redline cannot exceed the map.
    for (int32 M=0; M<3; ++M)
    {
        const FMotor& Motor=M==0 ? FrontMotor : RearMotor;
        const int32 L=M==0 ? 0 : M+1, R=M==0 ? 1 : L;
        const int32 N=R-L+1;
        const double BaseSpeed=.5*(C[L].SpeedMps+C[R].SpeedMps);
        const double Slope=.5*(Compliance[L]+Compliance[R]);
        const double Share=Motor.PeakW/(FrontMotor.PeakW+2.*RearMotor.PeakW);
        const double Factor=Motor.Ratio*FSpec::GearEfficiency/(FSpec::Radius*N);
        const TourDrivetrain::FTorqueCurve& Curve=M==0 ? VS.DriveConfig.FrontCurve : VS.DriveConfig.RearCurve;
        double Low=0., High=FMath::Min3(Capacity[L],Capacity[R],Demand*Curve.TorqueAt(0.)*Factor);
        if (FMath::Min(C[L].SpeedMps,C[R].SpeedMps)<-.1 || WheelBudget<=0.) High=0.;
        for (int32 J=0; J<18 && High-Low>1.e-4; ++J)
        {
            const double Trial=.5*(Low+High);
            const double Speed=FMath::Abs(BaseSpeed+Slope*Trial);
            if (Trial<=Demand*Curve.TorqueAt(Motor.Rpm(Speed))*Factor && Trial*N*Speed<=WheelBudget*Share)
                Low=Trial;
            else High=Trial;
        }
        for (int32 I=L; I<=R; ++I)
        {
            FWheel& W=Out.Wheel[I];
            TourTire::FTireState& TS=VS.Tire[I];
            W.DriveN=Low;
            W.SlipRatio=TP.PeakSlipRatio*(Low-W.BrakeN)/FMath::Max(1.,W.GripN);
            W.TreadMps=C[I].SpeedMps+Compliance[I]*(Low-W.BrakeN);
            const double Request=Low-W.BrakeN-W.RollingN;
            const double Speed=FMath::Abs(C[I].SpeedMps);
            const double Y=W.GripN>1.e-9 ? FMath::Clamp(Request/FMath::Max(1.e-9,W.GripN),-1.,1.) : 0.;
            const double KappaTarget=W.GripN>1.e-9 ?
                FMath::Sign(Y)*(FMath::Abs(Y)>=1. ? 1. : 1.-FMath::Pow(1.-FMath::Abs(Y),1./3.))*TP.PeakSlipRatio : 0.;
            if (VS.bTransient)
            {
                if (!TS.bInitialized) TS.RelaxKappa=KappaTarget;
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
                Fx=TO.Fx*ScaleFactor;
                Fy=TO.Fy*ScaleFactor;
                W.AlignTorqueNm=TO.AlignTorqueNm*ScaleFactor;
                W.Qx=TO.NormalizedLongSlip;
                W.Qy=TO.NormalizedLatSlip;
                G=TO.Utilization;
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
        const double Charge=FMath::Clamp((1.-Pack.Soc)/.04,0.,1.);
        const double RegenLimit=FMath::Min(FSpec::PeakRegenW*Charge,
            (1.-Pack.Soc)*FSpec::UsableJ/(Dt*FSpec::RegenEfficiency));
        const double MotorLimit=Curve.TorqueAt(Out.Rpm[M])*Motor.Ratio/(FSpec::Radius*N);
        const double Available=FMath::Min3(MotorLimit,Share*RegenLimit/(N*FMath::Max(1.,Tread)),
            Share*FSpec::PeakRegenG*FSpec::Mass*FSpec::Gravity/N);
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
    Out.DCWatts=Aux+Out.DriveW/(FSpec::GearEfficiency*FSpec::InverterMotorEfficiency)
        -Out.RegenW*FSpec::RegenEfficiency;
    Pack.Advance(Out.DCWatts,Dt);
    return Out;
}
}
