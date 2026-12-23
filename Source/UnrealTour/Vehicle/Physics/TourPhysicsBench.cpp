#include "TourPhysicsCore.h"
#include "TourContact.h"

namespace TourPhysics
{
namespace
{
double Flat(FVector,double& Beyond)
{
    Beyond=-1.;
    return 0.;
}

struct FRunState
{
    TourContact::FBody Body;
    TourUltra::FBattery Pack;
    TourUltra::FVehicleState* Vehicle=nullptr;
    double Time=0.;
    double MaxLoad=0.,MinLoad=1.e18,MaxTravel=0.,PeakSlip=0.,PeakRoll=0.,PeakPitch=0.,MaxBodySlip=0.;
    int64 Substeps=0;

    FRunState(TourUltra::FVehicleState* InVehicle=nullptr) : Vehicle(InVehicle)
    {
        Body.X=FVector(0.,0.,.50);
        Body.V=FVector::ZeroVector;
        Body.W=FVector::ZeroVector;
        Body.R=FQuat::Identity;
        const double BodyMass=TourUltra::FSpec::Mass;
        Body.Moment=FVector(BodyMass*(1.96*1.96+.66*.66)/12.,BodyMass*(4.88*4.88+.66*.66)/12.,
            BodyMass*(4.88*4.88+1.96*1.96)/12.);
        Body.Gravity=-9.81;
    }

    // One fixed inner tick: evaluate all forces at the midpoint-predicted
    // contact pose, then advance the rigid body by the same h (fixed-step loop).
    TourContact::FResult StepTick(const TourContact::FControls& C,double H)
    {
        TourContact::FResult R;
        TourContact::Solve(Body,C,Pack,H,1,Flat,
            [&](int32,double,const TourContact::FBody& B,const TourContact::FPoint* Points,
                const TourContact::FResult& S)
            {
                for (int32 I=0; I<4; ++I)
                {
                    const double Load=S.Tires[I].LoadN;
                    MaxLoad=FMath::Max(MaxLoad,Load);
                    if (Points[I].Supported || Load>0.) MinLoad=FMath::Min(MinLoad,Load);
                    MaxTravel=FMath::Max(MaxTravel,FMath::Abs(Points[I].Travel));
                    PeakSlip=FMath::Max(PeakSlip,FMath::Abs(S.Tires[I].SlipAngleRad));
                }
                const FRotator Rot=B.R.Rotator();
                PeakRoll=FMath::Max(PeakRoll,FMath::Abs(Rot.Roll));
                PeakPitch=FMath::Max(PeakPitch,FMath::Abs(Rot.Pitch));
                const FVector Fwd=B.R.GetForwardVector();
                const FVector Right=B.R.GetRightVector();
                const double U=B.V|FVector(Fwd.X,Fwd.Y,0.);
                if (U>2.)
                    MaxBodySlip=FMath::Max(MaxBodySlip,
                        FMath::Abs(FMath::RadiansToDegrees(FMath::Atan2(B.V|Right,U))));
            },R,Vehicle);
        Body.Advance(R.Force,R.Torque,H);
        ++Substeps;
        return R;
    }
};

double LerpValue(double A,double B,double F)
{
    return A+(B-A)*FMath::Clamp(F,0.,1.);
}

void FillCommon(FBenchmarkMetrics& M,const FRunState& Run)
{
    M.Duration=Run.Time;
    M.PeakRollDeg=Run.PeakRoll;
    M.PeakPitchDeg=Run.PeakPitch;
    M.PeakSlipDeg=FMath::RadiansToDegrees(Run.PeakSlip);
    M.MaxTravel=Run.MaxTravel;
    M.MaxLoad=Run.MaxLoad;
    M.MinLoad=Run.MinLoad>1.e17 ? 0. : Run.MinLoad;
    M.MaxBodySlipDeg=Run.MaxBodySlip;
    M.Substeps=Run.Substeps;
    M.bValid=FMath::IsFinite(M.To100)&&FMath::IsFinite(M.To200)&&FMath::IsFinite(M.Time400)&&
        FMath::IsFinite(M.TrapKph)&&FMath::IsFinite(M.PeakKph)&&FMath::IsFinite(M.Brake100)&&
        FMath::IsFinite(M.Brake200)&&FMath::IsFinite(M.MaxLoad)&&FMath::IsFinite(M.CornerAyG);
}

// Advance one outer frame as fixed inner ticks. Input is sampled per inner
// tick from TickStart time/state (no outer-frame aliasing); OnTick sees the
// post-tick body state together with the pre-tick position/velocity.
template<typename InputFn,typename TickFn>
void RunFrame(FRunState& Run,double FrameStart,double Dt,const FStepPolicy& Policy,
    InputFn&& Input,TickFn&& OnTick)
{
    const FSubstepPlan Plan=PlanSubsteps(Dt,Policy);
    if (Plan.Substeps<=0) return;
    for (int32 J=0; J<Plan.Substeps; ++J)
    {
        const double H=Plan.SubstepDt;
        const double TickStart=FrameStart+J*H;
        TourContact::FControls C;
        Input(TickStart,C,Run);
        const double PrevX=Run.Body.X.X,PrevVx=Run.Body.V.X;
        Run.StepTick(C,H);
        const double TickEnd=TickStart+H;
        Run.Time=TickEnd;
        OnTick(TickStart,H,TickEnd,C,PrevX,PrevVx,Run);
    }
}
}

FBenchmarkMetrics RunStraightBenchmark(double Hz,double DurationS,const FStepPolicy& Policy,TourUltra::FVehicleState* Vehicle)
{
    FBenchmarkMetrics M;
    M.Hz=Hz;
    if (!(Hz>0.)) { M.bValid=false; return M; }
    const double Dt=1./Hz;
    const double Target100=100./3.6,Target200=200./3.6;
    FRunState Run(Vehicle);
    const int32 Frames=FMath::RoundToInt32(DurationS*Hz);
    double StartT=-1.,StartX=0.;
    double X100=0.,X200=0.;
    bool bBraking=false;
    for (int32 K=0; K<Frames; ++K)
    {
        const double FrameStart=K*Dt;
        RunFrame(Run,FrameStart,Dt,Policy,
            [](double T,TourContact::FControls& C,FRunState&)
            {
                C.Pedal=(T>=2.-1.e-9 && T<62.-1.e-9) ? 1. : 0.;
                C.Brake=T>=72.-1.e-9 ? 1. : 0.;
            },
            [&](double TickStart,double H,double TickEnd,const TourContact::FControls& C,
                double PrevX,double PrevVx,FRunState& S)
            {
                const double X=S.Body.X.X,Vx=S.Body.V.X;
                if (C.Brake>0. && !bBraking) bBraking=true;
                if (StartT<0. && TickStart>=2.-1.e-9) { StartT=TickStart; StartX=PrevX; }
                if (StartT>=0.)
                {
                    if (M.To100<=0. && PrevVx<Target100 && Vx>=Target100)
                        M.To100=TickStart+(Target100-PrevVx)/FMath::Max(1.e-9,Vx-PrevVx)*H-StartT;
                    if (M.To200<=0. && PrevVx<Target200 && Vx>=Target200)
                        M.To200=TickStart+(Target200-PrevVx)/FMath::Max(1.e-9,Vx-PrevVx)*H-StartT;
                    if (M.Time400<=0. && PrevX<StartX+400. && X>=StartX+400.)
                    {
                        const double F=FMath::Clamp((StartX+400.-PrevX)/FMath::Max(1.e-9,X-PrevX),0.,1.);
                        M.Time400=TickStart+F*H-StartT;
                        M.TrapKph=LerpValue(PrevVx,Vx,F)*3.6;
                    }
                }
                if (bBraking)
                {
                    if (M.Brake100<=0. && PrevVx>=Target100 && Vx<Target100)
                    {
                        const double F=FMath::Clamp((Target100-PrevVx)/FMath::Min(-1.e-9,Vx-PrevVx),0.,1.);
                        X100=LerpValue(PrevX,X,F);
                        M.Brake100=1.e-6;
                    }
                    if (M.Brake200<=0. && PrevVx>=Target200 && Vx<Target200)
                    {
                        const double F=FMath::Clamp((Target200-PrevVx)/FMath::Min(-1.e-9,Vx-PrevVx),0.,1.);
                        X200=LerpValue(PrevX,X,F);
                        M.Brake200=1.e-6;
                    }
                }
                M.PeakKph=FMath::Max(M.PeakKph,Vx*3.6);
                (void)TickEnd;
            });
        if (bBraking && Run.Time>72.5 && Run.Body.V.Size2D()<.05) break;
    }
    // Stopping distances are measured from the speed crossing to rest, matching
    // the straight fixture and TestUltra.py rather than from brake application.
    if (bBraking)
    {
        const double StopX=Run.Body.X.X;
        M.Brake100=M.Brake100>0. ? StopX-X100 : 0.;
        M.Brake200=M.Brake200>0. ? StopX-X200 : 0.;
    }
    FillCommon(M,Run);
    return M;
}

FBenchmarkMetrics RunLaunchBenchmark(double Hz,const FStepPolicy& Policy,TourUltra::FVehicleState* Vehicle)
{
    FBenchmarkMetrics M;
    M.Hz=Hz;
    if (!(Hz>0.)) { M.bValid=false; return M; }
    const double Dt=1./Hz,Target100=100./3.6;
    FRunState Run(Vehicle);
    const int32 Frames=FMath::RoundToInt32(8.*Hz);
    for (int32 K=0; K<Frames; ++K)
    {
        RunFrame(Run,K*Dt,Dt,Policy,
            [](double,TourContact::FControls& C,FRunState&){ C.Pedal=1.; },
            [&](double TickStart,double H,double,const TourContact::FControls&,double,double PrevVx,FRunState& S)
            {
                const double Vx=S.Body.V.X;
                M.PeakKph=FMath::Max(M.PeakKph,Vx*3.6);
                if (M.To100<=0. && PrevVx<Target100 && Vx>=Target100)
                    M.To100=TickStart+(Target100-PrevVx)/FMath::Max(1.e-9,Vx-PrevVx)*H;
            });
    }
    FillCommon(M,Run);
    return M;
}

FBenchmarkMetrics RunBrakeBenchmark(double StartKph,double Hz,const FStepPolicy& Policy,TourUltra::FVehicleState* Vehicle)
{
    FBenchmarkMetrics M;
    M.Hz=Hz;
    if (!(Hz>0.)) { M.bValid=false; return M; }
    const double Dt=1./Hz;
    FRunState Run(Vehicle);
    Run.Body.V=FVector(StartKph/3.6,0.,0.);
    M.StopStartKph=StartKph;
    const double X0=Run.Body.X.X;
    const double Target100=100./3.6,Target200=200./3.6;
    const int32 Frames=FMath::RoundToInt32(20.*Hz);
    for (int32 K=0; K<Frames; ++K)
    {
        RunFrame(Run,K*Dt,Dt,Policy,
            [](double,TourContact::FControls& C,FRunState&){ C.Brake=1.; },
            [&](double TickStart,double H,double,const TourContact::FControls&,double PrevX,double PrevVx,FRunState& S)
            {
                const double X=S.Body.X.X,Vx=S.Body.V.X;
                if (M.Brake100<=0. && StartKph>100. && PrevVx>=Target100 && Vx<Target100)
                {
                    const double F=FMath::Clamp((Target100-PrevVx)/FMath::Min(-1.e-9,Vx-PrevVx),0.,1.);
                    M.Brake100=LerpValue(PrevX,X,F)-X0;
                }
                if (M.Brake200<=0. && StartKph>200. && PrevVx>=Target200 && Vx<Target200)
                {
                    const double F=FMath::Clamp((Target200-PrevVx)/FMath::Min(-1.e-9,Vx-PrevVx),0.,1.);
                    M.Brake200=LerpValue(PrevX,X,F)-X0;
                }
                (void)TickStart;
                (void)H;
            });
        if (Run.Body.V.X<.05) break;
    }
    M.StopDistance=Run.Body.X.X-X0;
    if (StartKph<=100.5 && StartKph>=99.5) M.Brake100=M.StopDistance;
    if (StartKph<=200.5 && StartKph>=199.5) M.Brake200=M.StopDistance;
    FillCommon(M,Run);
    return M;
}

FBenchmarkMetrics RunCornerBenchmark(double SpeedMps,double SteerDeg,double Hz,const FStepPolicy& Policy,TourUltra::FVehicleState* Vehicle)
{
    FBenchmarkMetrics M;
    M.Hz=Hz;
    if (!(Hz>0.)) { M.bValid=false; return M; }
    const double Dt=1./Hz;
    FRunState Run(Vehicle);
    Run.Body.V=FVector(SpeedMps,0.,0.);
    double SumAy=0.;
    int32 Samples=0;
    const int32 Frames=FMath::RoundToInt32(5.*Hz);
    for (int32 K=0; K<Frames; ++K)
    {
        RunFrame(Run,K*Dt,Dt,Policy,
            [&](double,TourContact::FControls& C,FRunState& S)
            {
                C.Steer=SteerDeg;
                C.Pedal=float(FMath::Clamp(.05+.25*(SpeedMps-S.Body.V.Size2D()),0.,.60));
            },
            [&](double,double,double TickEnd,const TourContact::FControls&,double,double,FRunState& S)
            {
                if (TickEnd>=4.-1.e-9)
                {
                    const double Ay=S.Body.W.Z*S.Body.V.Size2D();
                    SumAy+=Ay;
                    M.PeakAyG=FMath::Max(M.PeakAyG,FMath::Abs(Ay)/9.81);
                    ++Samples;
                }
            });
    }
    M.CornerAyG=SumAy/FMath::Max(1,Samples)/9.81;
    FillCommon(M,Run);
    return M;
}

FBenchmarkMetrics RunSlalomBenchmark(double Hz,const FStepPolicy& Policy)
{
    FBenchmarkMetrics M;
    M.Hz=Hz;
    if (!(Hz>0.)) { M.bValid=false; return M; }
    const double Dt=1./Hz;
    const double Speed=22.;
    FRunState Run;
    Run.Body.V=FVector(Speed,0.,0.);
    const int32 Frames=FMath::RoundToInt32(8.*Hz);
    for (int32 K=0; K<Frames; ++K)
    {
        RunFrame(Run,K*Dt,Dt,Policy,
            [&](double T,TourContact::FControls& C,FRunState& S)
            {
                C.Steer=2.0*FMath::Sin(2.*UE_DOUBLE_PI*T/2.5);
                C.Pedal=float(FMath::Clamp(.05+.25*(Speed-S.Body.V.Size2D()),0.,.60));
            },
            [&](double,double,double,const TourContact::FControls&,double,double,FRunState& S)
            {
                const double Ay=S.Body.W.Z*S.Body.V.Size2D();
                M.PeakAyG=FMath::Max(M.PeakAyG,FMath::Abs(Ay)/9.81);
            });
    }
    FillCommon(M,Run);
    return M;
}

FBenchmarkMetrics RunStepSteerBenchmark(double Hz,const FStepPolicy& Policy)
{
    FBenchmarkMetrics M;
    M.Hz=Hz;
    if (!(Hz>0.)) { M.bValid=false; return M; }
    const double Dt=1./Hz;
    const double Speed=30.;
    FRunState Run;
    Run.Body.V=FVector(Speed,0.,0.);
    double PeakYaw=0.,FinalYaw=0.;
    int32 FinalSamples=0;
    const int32 Frames=FMath::RoundToInt32(3.*Hz);
    for (int32 K=0; K<Frames; ++K)
    {
        RunFrame(Run,K*Dt,Dt,Policy,
            [&](double T,TourContact::FControls& C,FRunState& S)
            {
                C.Steer=T>=.5-1.e-9 ? 1.5 : 0.;
                C.Pedal=float(FMath::Clamp(.05+.25*(Speed-S.Body.V.Size2D()),0.,.5));
            },
            [&](double TickStart,double,double,const TourContact::FControls&,double,double,FRunState& S)
            {
                const double Yaw=S.Body.W.Z;
                if (TickStart>=.5-1.e-9) PeakYaw=FMath::Max(PeakYaw,Yaw);
                if (TickStart>=2.5-1.e-9) { FinalYaw+=Yaw; ++FinalSamples; }
            });
    }
    FinalYaw/=FMath::Max(1,FinalSamples);
    M.FinalYawDps=FMath::RadiansToDegrees(FinalYaw);
    const double PeakDps=FMath::RadiansToDegrees(PeakYaw);
    M.OvershootPct=FMath::Abs(M.FinalYawDps)>1.e-6 ?
        100.*(PeakDps/FMath::Abs(M.FinalYawDps)-1.) : 0.;
    M.PeakSlipDeg=Run.MaxBodySlip;
    M.MaxBodySlipDeg=Run.MaxBodySlip;
    FillCommon(M,Run);
    // FillCommon overwrites PeakSlipDeg with tire slip angle; keep body slip in MaxBodySlipDeg.
    return M;
}
}
