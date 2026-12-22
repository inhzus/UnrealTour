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
    const double Load=FMath::Max(0.,LoadN);
    return Load*(Asphalt?FSpec::DryMu:FSpec::GrassMu)*FMath::Clamp(1.-.08*(Load/6000.-1.),.72,1.1);
}

double Drag(double SpeedMps) { return .5*FSpec::AirDensity*FSpec::CdA*SpeedMps*SpeedMps; }
double Downforce(double SpeedMps) { return .5*FSpec::AirDensity*FSpec::DownArea*SpeedMps*SpeedMps; }

double SlipShape(double R)
{
    if (!(R>0.)) return 0.;
    if (R<=1.)
    {
        const double T=1.-R;
        return 1.-T*T*T;
    }
    const double Z=(R-1.)/FSpec::SlideWidth;
    return FSpec::SlideGrip+(1.-FSpec::SlideGrip)/(1.+Z*Z);
}

double LongitudinalLimit(double Qy)
{
    const double S=SlipShape(FMath::Abs(Qy));
    return FMath::Sqrt(FMath::Max(0.,1.-S*S));
}

void CombinedForces(double GripN,double Qy,double FxRequest,
    double& Qx,double& Fx,double& Fy,double& G)
{
    Qx=Fx=Fy=G=0.;
    if (!(GripN>0.) || !FMath::IsFinite(GripN) || !FMath::IsFinite(Qy) || !FMath::IsFinite(FxRequest))
    {
        Qx=0.;
        return;
    }
    const double Sign=FxRequest>=0. ? 1. : -1.;
    const double Target=FMath::Abs(FxRequest);
    if (FMath::Abs(Qy)<1.e-9)
    {
        // Pure longitudinal branch is invertible in closed form, preserving
        // the calibrated straight-line demand and force cap exactly.
        const double Y=FMath::Clamp(Target/GripN,0.,1.);
        G=Y;
        Fx=Sign*Y*GripN;
        Fy=0.;
        Qx=Sign*(Y>=1. ? 1. : 1.-FMath::Pow(1.-Y,1./3.));
        return;
    }
    // Lateral force follows the slip-angle curve including its post-peak
    // fall-off. The remaining friction ellipse carries longitudinal force;
    // default ABS/TCS never trades lateral grip away for drive or braking.
    const double S=SlipShape(FMath::Abs(Qy));
    const double Cap=GripN*FMath::Sqrt(FMath::Max(0.,1.-S*S));
    const double MagFx=FMath::Min(Target,Cap);
    Fx=Sign*MagFx;
    Fy=GripN*S*FMath::Sign(Qy);
    Qx=Sign*MagFx/FMath::Max(1.e-9,GripN);
    G=FMath::Sqrt(Fx*Fx+Fy*Fy)/GripN;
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
    FOutput Out;
    if (!(Dt>0.)) return Out;
    Out.DragN=Drag(SpeedMps);
    Out.DownN=Downforce(SpeedMps);
    Out.LimitW=Pack.AvailableW(Dt);
    const double Aux=FMath::Min(FSpec::AuxW,Out.LimitW);
    const double WheelBudget=(Out.LimitW-Aux)*FSpec::InverterMotorEfficiency*FSpec::GearEfficiency;
    // Progressive pedal with brake priority. No power requested during a backwards roll
    // until forward torque arrests it near rest (handled by friction braking below).
    const double Gas=Brake>0. ? 0. : FMath::Clamp(Pedal,0.,1.);
    const double Demand=Gas*(.4+.6*Gas);
    const double Stop=FMath::Clamp(Brake,0.,1.);
    double Capacity[4], Compliance[4], Qy[4];
    for (int32 I=0; I<4; ++I)
    {
        FWheel& W=Out.Wheel[I];
        W.GripN=(C[I].MeanGripN>=0. ? C[I].MeanGripN : Grip(C[I].LoadN,C[I].Asphalt))*FMath::Clamp(C[I].GripScale,0.,1.);
        Qy[I]=-C[I].SlipAngleRad/FSpec::PeakAngle;
        // Friction ellipse: lateral force follows the slip-shape curve and
        // default ABS/TCS caps longitudinal force to preserve lateral grip.
        Capacity[I]=W.GripN*LongitudinalLimit(Qy[I]);
        Compliance[I]=FSpec::PeakSlip*FMath::Abs(C[I].SpeedMps)/FMath::Max(1.,W.GripN);
        const double Direction=FMath::Clamp(C[I].SpeedMps/.6,-1.,1.);
        const double BrakeFraction=C[I].SpeedMps<-.1 ? FMath::Max(Stop,Gas) : Stop;
        const double BrakeCapacity=(I<2 ? 4500. : 2500.)/FSpec::Radius;
        W.BrakeN=Direction*FMath::Min(BrakeFraction*BrakeCapacity,Capacity[I]);
        W.RollingN=Direction*FMath::Min(FSpec::Crr*C[I].LoadN,Capacity[I]-FMath::Abs(W.BrakeN));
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
        double Low=0., High=FMath::Min3(Capacity[L],Capacity[R],Demand*Motor.StallNm*Factor);
        if (FMath::Min(C[L].SpeedMps,C[R].SpeedMps)<-.1 || WheelBudget<=0.) High=0.;
        for (int32 J=0; J<18 && High-Low>1.e-4; ++J)
        {
            const double Trial=.5*(Low+High);
            const double Speed=FMath::Abs(BaseSpeed+Slope*Trial);
            if (Trial<=Demand*Motor.TorqueNm(Motor.Rpm(Speed))*Factor && Trial*N*Speed<=WheelBudget*Share)
                Low=Trial;
            else High=Trial;
        }
        for (int32 I=L; I<=R; ++I)
        {
            FWheel& W=Out.Wheel[I];
            W.DriveN=Low;
            W.SlipRatio=FSpec::PeakSlip*(Low-W.BrakeN)/FMath::Max(1.,W.GripN);
            W.TreadMps=C[I].SpeedMps+Compliance[I]*(Low-W.BrakeN);
            const double Request=Low-W.BrakeN-W.RollingN;
            double Fx,Fy,G;
            CombinedForces(W.GripN,Qy[I],Request,W.Qx,Fx,Fy,G);
            W.Fx=Fx;
            W.LateralN=Fy;
            W.Qy=Qy[I];
            W.CombinedG=G;
        }
        const double Tread=.5*(Out.Wheel[L].TreadMps+Out.Wheel[R].TreadMps);
        Out.Rpm[M]=Motor.Rpm(Tread);
        // Brake blending. Friction fills any unavailable regen, including a full pack.
        const double Charge=FMath::Clamp((1.-Pack.Soc)/.04,0.,1.);
        const double RegenLimit=FMath::Min(FSpec::PeakRegenW*Charge,
            (1.-Pack.Soc)*FSpec::UsableJ/(Dt*FSpec::RegenEfficiency));
        const double MotorLimit=Motor.TorqueNm(Out.Rpm[M])*Motor.Ratio/(FSpec::Radius*N);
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
    Out.DCWatts=Aux+Out.DriveW/(FSpec::GearEfficiency*FSpec::InverterMotorEfficiency)
        -Out.RegenW*FSpec::RegenEfficiency;
    Pack.Advance(Out.DCWatts,Dt);
    return Out;
}
}
