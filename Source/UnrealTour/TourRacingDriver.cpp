#include "TourRacingDriver.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourBrakeGrip.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourBrakePlanner.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Track/CircuitLayout.h"

namespace TourDrive
{
namespace
{
FVector2D Right(FVector2D T) { return FVector2D(-T.Y,T.X); }

// Signed inverse circumradius through three samples, in 1/m.
double Bend(const FRoute& Route, int32 I, int32 Span)
{
    const int32 N=Route.Points.Num()-1;
    const auto A=Route.Points[I]-Route.Points[(I+N-Span)%N];
    const auto B=Route.Points[(I+Span)%N]-Route.Points[I];
    return 200.*FVector2D::CrossProduct(A,B)/(A.Size()*B.Size()*(A+B).Size());
}

void FitLine(const FRoute& Road, double HalfWidth, FRoute& Line)
{
    struct FKnot
    {
        FVector2D Center, Normal, Segment, Gradient;
        double Bound, Weight, Offset=0., Trial=0., Length, K;
        FVector2D Point() const { return Center+Trial*Normal; }
    };
    const int32 N=Road.Points.Num()-1;
    TArray<FKnot> Knots;
    Knots.SetNum(N);
    for (int32 I=0; I<N; ++I)
    {
        FKnot& P=Knots[I];
        P.Center=Road.Points[I]*.01;
        P.Normal=Right((Road.Points[I+1]-Road.Points[(I+N-1)%N]).GetSafeNormal());
        // Reserve room for yaw, tracking errors and changes in road width.
        const double Width=FMath::Min(TourCircuit::FLayout::Width(I),TourCircuit::FLayout::Width(I-1))*.01;
        P.Bound=FMath::Max(0.,FMath::Min(Width-HalfWidth-1.8,4.75));
        // Penalise curvature more as the road opens so we can unwind the
        // steering and apply power earlier, including between linked apexes.
        const double Opening=FMath::Abs(Bend(Road,(I+N-10)%N,6))-FMath::Abs(Bend(Road,(I+12)%N,6));
        P.Weight=1.+.65*FMath::Clamp(Opening/.02,0.,1.);
    }

    // Projected accelerated gradient on sum(weight * turn^2 / local length).
    // Coarse passes place turn-in and track-out together. Refine down to
    // every survey sample, with periodic neighbours across the finish line.
    for (int32 Stride : {8,4,2,1})
    {
        const int32 Count=N/Stride;
        const double Spacing=Road.Length*.01*Stride/N;
        auto At=[&](int32 I)->FKnot& { return Knots[((I+Count)%Count)*Stride]; };
        for (int32 Iter=0; Iter<250; ++Iter)
        {
            for (int32 I=0; I<Count; ++I)
            {
                auto& P=At(I);
                P.Segment=At(I+1).Point()-P.Point();
                P.Length=P.Segment.Size();
                P.Segment/=P.Length;
            }
            for (int32 I=0; I<Count; ++I)
            {
                auto& P=At(I);
                const auto& Prev=At(I-1);
                const double Angle=FMath::Atan2(FVector2D::CrossProduct(Prev.Segment,P.Segment),Prev.Segment|P.Segment);
                P.K=2.*Angle/(P.Length+Prev.Length);
            }
            for (int32 I=0; I<Count; ++I)
            {
                auto& P=At(I);
                const auto& Next=At(I+1);
                const double A=P.Weight*P.K, B=Next.Weight*Next.K;
                P.Gradient=Right(P.Segment)*((A-B)/P.Length)-P.Segment*(.25*(A*P.K+B*Next.K));
            }
            const double Step=.006*Spacing*Spacing*Spacing;
            for (int32 I=0; I<Count; ++I)
            {
                auto& P=At(I);
                const double Derivative=(At(I-1).Gradient-P.Gradient)|P.Normal;
                const double Value=FMath::Clamp(P.Trial-Step*Derivative,-P.Bound,P.Bound);
                P.Trial=Value+(Value-P.Offset)*Iter/(Iter+3.);
                P.Offset=Value;
            }
        }
        for (int32 I=0; I<Count; ++I)
        {
            const int32 Gap=I+1==Count ? N-I*Stride : Stride;
            for (int32 J=0; J<Gap; ++J)
            {
                auto& P=Knots[I*Stride+J];
                P.Trial=P.Offset=FMath::Lerp(At(I).Offset,At(I+1).Offset,double(J)/Gap);
            }
        }
    }
    TArray<FVector> Points;
    Points.Reserve(N);
    for (const auto& P : Knots) Points.Emplace(P.Point()*100.,0.);
    Line.Init(Points,Road.HalfWidth);
}
}

void FVehicleEnvelope::UseUltra(double GripScale)
{
    UseUltra(GripScale,false,nullptr);
}

void FVehicleEnvelope::UseUltra(double GripScale, bool bPhysicsCompat, const TCHAR* BrakeModeName)
{
    using namespace TourUltra;
    bUltra=true;
    bGT3=false;
    Mass=FSpec::Mass;
    if (bPhysicsCompat)
    {
        // Pre-overhaul rollback: road compound, legacy brake torque, no active
        // aero or launch envelope (matches ResetCompat()).
        Grip=FSpec::DryMu*GripScale;
        DriveGrip=Grip;
        DrivenGripFraction=1.;
        AvailableDCWatts=FSpec::PeakW;
        DriveForce=FullDriveN(0.,AvailableDCWatts);
        Power=(FrontMotor.PeakW+2.*RearMotor.PeakW)*FSpec::GearEfficiency;
        BrakeForce=2.*(4500.+2500.)/FSpec::Radius;
        Rolling=FSpec::Crr*Mass*FSpec::Gravity;
        Damping=0.;
        Drag=TourUltra::Drag(1.)+FSpec::Crr*Downforce(1.);
        RedlineMps=FMath::Min(FrontMotor.MaxRpm/FrontMotor.Rpm(1.),RearMotor.MaxRpm/RearMotor.Rpm(1.));
        return;
    }
    const TourBrakeModes::EBrakeMode Mode =
        (BrakeModeName&&*BrakeModeName) ? TourBrakeModes::FSetupProfile::ParseMode(FString(BrakeModeName))
        : TourBrakeModes::EBrakeMode::Race;
    const TourBrakeModes::FSetupProfile Profile=
        TourBrakeModes::FSetupProfile::ForMode(Mode,GripScale);
    // Braking/cornering uses the selected compound; forward drive stays on the
    // calibrated road traction envelope when the launch envelope is enabled so
    // 0-400 m calibration is preserved.
    const double WetFactor=(Mode==TourBrakeModes::EBrakeMode::Wet) ? .78 : 1.;
    Grip=Profile.Compound.DryMu*GripScale*WetFactor;
    DriveGrip=Profile.Launch.bEnabled ? Profile.Launch.RoadMu*GripScale*WetFactor : Grip;
    DrivenGripFraction=1.;
    AvailableDCWatts=FSpec::PeakW;
    DriveForce=FullDriveN(0.,AvailableDCWatts);
    Power=(FrontMotor.PeakW+2.*RearMotor.PeakW)*FSpec::GearEfficiency;
    TourBrakePlanner::FBrakeEnvelope Env=TourBrakePlanner::FBrakeEnvelope::GT3Race();
    Env.Mu=Profile.Compound.DryMu;
    Env.LoadRefN=Profile.Compound.LoadRefN;
    Env.LoadSlope=Profile.Compound.LoadSlope;
    Env.LoadClampMin=Profile.Compound.LoadClampMin;
    Env.LoadClampMax=Profile.Compound.LoadClampMax;
    Env.BrakeDeltaClA=Profile.Aero.BrakeDeltaClA;
    Env.BrakeDeltaCdA=Profile.Aero.BrakeDeltaCdA;
    const double PeakDecel=TourBrakePlanner::DecelAtSpeed(Env,80.,1.).DecelMps2;
    BrakeForce=Mass*FMath::Max(6.,PeakDecel);
    Rolling=FSpec::Crr*Mass*FSpec::Gravity;
    Damping=0.;
    Drag=TourUltra::Drag(1.)+FSpec::Crr*Downforce(1.);
    RedlineMps=FMath::Min(FrontMotor.MaxRpm/FrontMotor.Rpm(1.),RearMotor.MaxRpm/RearMotor.Rpm(1.));
}

void FVehicleEnvelope::UseGT3(double GripScale, const TourUltra::FVehicleState& State)
{
    // Planner envelope for the Huracan GT3: 470 kW / 570 Nm V10, rear-drive
    // traction share 42/58, slick tyres and fixed-wing drag.
    const auto& E = State.Profile;
    bUltra=true;
    bGT3=true;
    Mass=E.MassKg;
    const auto& Compound=State.Compound;
    const double WetFactor=State.BrakeControllerConfig.bWetMode ? .78 : 1.;
    Grip=Compound.DryMu*GripScale*WetFactor;
    DriveGrip=Compound.DryMu*GripScale*WetFactor;
    // Preserve the calibrated conservative traction cap on corner exit.
    // Physical rear axle share is 58%, the planner budgets 42%.
    DrivenGripFraction=FMath::Min(E.StaticFrontShare,1.-E.StaticFrontShare);
    AvailableDCWatts=0.;
    const double R=E.WheelRadiusM;
    DriveForce=E.PeakTorqueNm*E.GearRatios[0]*E.FinalDrive*E.DrivetrainEfficiency/FMath::Max(.05,R);
    Power=E.PeakPowerW*E.DrivetrainEfficiency;
    Rolling=Compound.RollingCrr*Mass*9.81;
    Damping=0.;
    Drag=.5*1.225*(E.BaseCdA+Compound.RollingCrr*E.BaseClA);
    RedlineMps=2.*UE_DOUBLE_PI*R*E.RedlineRpm/(60.*E.GearRatios[5]*E.FinalDrive);
}

double FVehicleEnvelope::Resistance(double V) const
{
    return Rolling+V*(Mass*Damping+Drag*V);
}

double FVehicleEnvelope::Drive(double V) const
{
    if (bGT3 || !bUltra) return FMath::Min(DriveForce,Power/FMath::Max(1.,V));
    const double AvailableGrip=DriveGrip*(Mass*TourUltra::FSpec::Gravity+TourUltra::Downforce(V));
    // Estimate slip at full demand, then use the same shaft maps and battery cap as the pawn.
    const double Use=FMath::Min(1.,TourUltra::FullDriveN(V,AvailableDCWatts)/AvailableGrip);
    return TourUltra::FullDriveN(V*(1.+TourUltra::FSpec::PeakSlip*Use),AvailableDCWatts);
}

double FVehicleEnvelope::Pedal(double RequiredForce,double V) const
{
    const double Fraction=FMath::Clamp(RequiredForce/FMath::Max(1.,Drive(V)),0.,1.);
    return bUltra ? (FMath::Sqrt(.16+2.4*Fraction)-.4)/1.2 : Fraction;
}

void FRacingDriver::Plan(const FRoute& Road, const FVehicleEnvelope& Vehicle, double CapKph)
{
    Car=Vehicle;
    Confidence=1.;
    SpeedCapKph=CapKph;
    PlanPowerWatts=Car.AvailableDCWatts;
    FitLine(Road,Car.HalfWidth,Line);
    const int32 N=Line.Points.Num()-1;
    Speed.SetNum(N);
    Curvature.SetNum(N);
    for (int32 I=0; I<N; ++I)
        Curvature[I]=FMath::Abs(Bend(Line,I,4));
    UpdateSpeeds();
}

void FRacingDriver::SetPowerBudget(double Watts)
{
    // Legacy envelopes do not expose a DC limit. Quantise updates so a
    // slowly changing battery reserve does not churn the target every tick.
    if (!Car.bUltra || Car.bGT3 || Watts<=0. || FMath::Abs(Watts-PlanPowerWatts)<12000.)
        return;
    PlanPowerWatts=Watts;
    UpdateSpeeds();
}

void FRacingDriver::UpdateSpeeds()
{
    const int32 N=Curvature.Num();
    if (N<1 || Speed.Num()!=N) return;
    const double SavedWatts=Car.AvailableDCWatts;
    if (Car.bUltra && PlanPowerWatts>0.) Car.AvailableDCWatts=PlanPowerWatts;
    // The no-cap ceiling is where tractive force equals resistance.
    double Low=0., High=1.;
    while (Car.Drive(High)>Car.Resistance(High)) High*=2.;
    if (Car.RedlineMps>0.) High=FMath::Min(Car.RedlineMps,High);
    for (int32 I=0; I<24; ++I)
    {
        const double V=.5*(Low+High);
        if (Car.Drive(V)>Car.Resistance(V)) Low=V;
        else High=V;
    }
    // Allow one 30 Hz throttle step of headroom at an explicit cap.
    const double Headroom=Car.Drive(SpeedCapKph/3.6)/Car.Mass/30.;
    const double MaxSpeed=SpeedCapKph>0 ? FMath::Min(High,SpeedCapKph/3.6-Headroom) : High;
    const double Grip=Car.Grip*9.81;
    // Keep a margin for transient steering corrections. The lateral and
    // longitudinal demands then share the same friction circle instead of
    // discarding most of the available straight-line braking capability.
    constexpr double LateralUse=.88, BrakeUse=.95;
    for (int32 I=0; I<N; ++I)
        Speed[I]=FMath::Min(MaxSpeed,FMath::Sqrt(LateralUse*Grip/FMath::Max(.00001,Curvature[I])));
    // Integrate v^2 over actual line distance in both directions. Two passes
    // propagate constraints across the seam. Leave grip for steering corrections.
    for (int32 Direction : {-1,1})
    {
        for (int32 J=0; J<2*N; ++J)
        {
            const int32 I=Direction>0 ? J%N : N-1-J%N;
            const int32 Next=(I+N+Direction)%N;
            const int32 Edge=Direction>0 ? I : Next;
            const double Ds=.01*(Line.Stations[Edge+1]-Line.Stations[Edge]);
            const double V=Speed[I];
            const double Lateral=V*V*Curvature[I];
            const double Ratio=FMath::Clamp(Lateral/Grip,0.,1.);
            const double Share=FMath::Sqrt(FMath::Max(0.,1.-Ratio*Ratio));
            const double Accel=Direction>0 ?
                (FMath::Min(Car.Drive(V),Car.DrivenGripFraction*Grip*Car.Mass)*Share-Car.Resistance(V))/Car.Mass :
                (FMath::Min(Car.BrakeForce/Car.Mass,BrakeUse*Grip)*Share*Share+Car.Resistance(V)/Car.Mass);
            Speed[Next]=FMath::Min(Speed[Next],FMath::Sqrt(FMath::Max(0.,V*V+2.*Ds*Accel)));
        }
    }
    Car.AvailableDCWatts=SavedWatts;
}

void FRacingDriver::Drive(double Dt, int32 RoadEdge, FVector2D Position, FVector2D Forward, FVector2D Velocity,
                          double YawRate, double Slip, double Rear, double Wheelbase, double Limit,
                          float& Steering, float& Throttle, float& Brake, double& TargetKph)
{
    // The line and survey have one-to-one knots, but arc lengths differ.
    const auto Here=Line.Project(Position,RoadEdge);
    const double V=Velocity.Size();
    const double Side=FVector2D::CrossProduct(Forward,Velocity);
    const double RearSlip=(Side-YawRate*Rear*.01)/FMath::Max(9.,V);
    const double Stress=FMath::Max(FMath::Abs(RearSlip),Slip*.8);
    // Only intervene when tire slip is already beyond the normal cornering
    // range. The tire model and speed plan supply the normal grip limit.
    const double Reserve=FMath::Clamp((Stress-.095)*4.,0.,.30);
    Confidence=FMath::FInterpTo(Confidence,1.-Reserve,Dt,Reserve>1.-Confidence ? 6. : .55);

    // Rear axle pursuit. Lengthen preview on straights and under slip.
    // Damp yaw on turn-in and countersteer if the rear breaks loose.
    const double Look=FMath::Clamp(V*.9*(.48+.7*(1.-Confidence)),8.,34.);
    const FVector2D Delta=Line.At(Here.Along+Look*100.)-Position+Forward*Rear;
    const double K=200.*FVector2D::CrossProduct(Forward,Delta)/FMath::Max(1.,Delta.SizeSquared());
    const double YawError=V*K-YawRate;
    const double Angle=FMath::Atan(.01*Wheelbase*K)+.25*YawError+
        .6*(RearSlip-FMath::Clamp(RearSlip,-.055,.055));
    Steering=FMath::Clamp(FMath::RadiansToDegrees(Angle)/Limit,-1.,1.);

    // Interpolate target and feed forward the planned acceleration, including
    // the end of braking. Close the loop on measured speed and tire slip.
    const int32 I=Here.Edge, J=(I+1)%Speed.Num();
    const double Ds=Line.Stations[I+1]-Line.Stations[I];
    // The closing edge can win the nearest-segment tie at the stripe.
    // FRoute wraps its endpoint station to zero but retains that edge.
    const double Fraction=J==0 && Here.Along==0. ? 1. : (Here.Along-Line.Stations[I])/Ds;
    const double Recovery=FMath::Clamp((Here.Distance-90.)*.001,0.,.24);
    const double Goal=FMath::Lerp(Speed[I],Speed[J],Fraction)*Confidence*(1.-Recovery);
    TargetKph=Goal*3.6;
    const double Accel=50.*(FMath::Square(Speed[J])-FMath::Square(Speed[I]))/Ds;
    const double Force=Car.Mass*(Accel+3.0*(Goal-V))+Car.Resistance(V);
    const double Release=FMath::Clamp((Stress-.085)*10.,0.,1.);
    Throttle=Car.Pedal(Force,V)*(1.-Release);
    const double BrakeLimit=FMath::Clamp(.90-.020*FMath::Abs(YawRate)*V,.12,.92);
    Brake=FMath::Clamp(-Force/Car.BrakeForce,0.,BrakeLimit)*FMath::Clamp((.110-Stress)*20.,0.,1.);
}
}
