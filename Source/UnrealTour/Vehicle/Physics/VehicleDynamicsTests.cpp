#include "UltraDrive.h"
#include "TourContact.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Pure-physics measurements of the production tire and suspension path.
// They need no world, so they run quickly in the editor automation suite and
// print machine-readable TOUR DYNAMICS lines for before/after review.
namespace TourDynamics
{
constexpr double Mass=TourUltra::FSpec::Mass;
const FVector Inertia(Mass*(1.96*1.96+.66*.66)/12.,Mass*(4.88*4.88+.66*.66)/12.,
    Mass*(4.88*4.88+1.96*1.96)/12.);

TourContact::FBody Rest(double Height=.50)
{
    TourContact::FBody B;
    B.X=FVector(0.,0.,Height);
    B.V=FVector::ZeroVector;
    B.W=FVector::ZeroVector;
    B.R=FQuat::Identity;
    B.Moment=Inertia;
    B.Gravity=-9.81;
    return B;
}

struct FState
{
    TourContact::FBody Body=Rest();
    TourUltra::FBattery Pack;
    double Spin[4]={};
    double Time=0.;
    double MaxTravel=0.,MaxLoad=0.,MinLoad=1.e9,MaxVz=0.,MaxPitch=0.,MaxRoll=0.;
    double MaxBodySlip=0.;
};

double Flat(FVector,double& Beyond) { Beyond=-1.; return 0.; }

struct FRunOptions
{
    double Dt=1./120.;
    int32 N=8;
    int32 Steps=120;
    bool bFiniteOnly=false;
};

// Runs the production TourContact::Solve once per outer step and integrates
// the real body with the averaged force, matching the Chaos callback contract.
template<typename Surface, typename Observe, typename ControlFn>
void Run(FState& S,const FRunOptions& O,Surface&& Height,ControlFn&& Control,
         Observe&& ObserveOuter)
{
    for (int32 K=0; K<O.Steps; ++K)
    {
        TourContact::FControls C=Control(K,S);
        TourContact::FResult R;
        TourContact::Solve(S.Body,C,S.Pack,O.Dt,O.N,Height,
            [&](int32,double,const TourContact::FBody& B,const TourContact::FPoint* Points,const TourContact::FResult& Step)
            {
                for (int32 I=0; I<4; ++I)
                {
                    S.MaxTravel=FMath::Max(S.MaxTravel,FMath::Abs(Points[I].Travel));
                    S.MaxLoad=FMath::Max(S.MaxLoad,Step.Tires[I].LoadN);
                    if (Points[I].Supported || Step.Tires[I].LoadN>0.)
                        S.MinLoad=FMath::Min(S.MinLoad,Step.Tires[I].LoadN);
                }
                S.MaxVz=FMath::Max(S.MaxVz,FMath::Abs(B.V.Z));
                const FRotator Rot=B.R.Rotator();
                S.MaxPitch=FMath::Max(S.MaxPitch,FMath::Abs(Rot.Pitch));
                S.MaxRoll=FMath::Max(S.MaxRoll,FMath::Abs(Rot.Roll));
            },R);
        for (int32 I=0; I<4; ++I) S.Spin[I]+=R.Rotation[I];
        ObserveOuter(K,S,C,R);
        S.Body.Advance(R.Force,R.Torque,O.Dt);
        S.Time+=O.Dt;
        if (O.bFiniteOnly && (!FMath::IsFinite(R.Force.X) || !FMath::IsFinite(R.Force.Y) ||
            !FMath::IsFinite(R.Force.Z) || !FMath::IsFinite(S.Body.X.X))) break;
        const FVector Forward=S.Body.R.GetForwardVector();
        const double U=S.Body.V|FVector(Forward.X,Forward.Y,0.);
        const FVector Right=S.Body.R.GetRightVector();
        if (U>2.) S.MaxBodySlip=FMath::Max(S.MaxBodySlip,FMath::Abs(FMath::RadiansToDegrees(
            FMath::Atan2(S.Body.V|Right,U))));
    }
}

TourUltra::FOutput TireCase(double Load,double Speed,double SlipRad,double Pedal,double Brake,
                            bool Asphalt=true,double GripScale=1.)
{
    TourUltra::FContact C[4];
    for (auto& Patch : C) Patch={Load,Speed,SlipRad,Asphalt,GripScale,-1.};
    TourUltra::FBattery Pack;
    return TourUltra::Step(C,Speed,Pedal,Brake,Pack,1./120.);
}

void Print(const TCHAR* Group,const FString& Text)
{
    UE_LOG(LogTemp,Display,TEXT("TOUR DYNAMICS %s %s"),Group,*Text);
}

double Extract(const FString& Text,const TCHAR* Key)
{
    int32 Pos=Text.Find(Key);
    if (Pos==INDEX_NONE) return 0.;
    Pos+=FCString::Strlen(Key)+1;
    return FCString::Atod(*Text.Mid(Pos));
}
}
#endif

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireDynamicsTest,"UnrealTour.Drive.TireDynamics",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourTireDynamicsTest::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourDynamics;
    const double Angles[]={0.,1.,2.,3.,4.,5.,6.,7.16,8.,10.,15.,20.,25.};
    for (double Deg : Angles)
    {
        const auto O=TireCase(4000.,30.,FMath::DegreesToRadians(Deg),0.,0.);
        const auto& W=O.Wheel[0];
        Print(TEXT("tire"),FString::Printf(TEXT("lat angle_deg=%.2f load_N=4000 Fy_N=%.3f ratio=%.6f utilization=%.6f"),
            Deg,W.LateralN,W.GripN>1. ? -W.LateralN/W.GripN : 0.,
            W.GripN>1. ? FVector2D(W.LongitudinalN(),W.LateralN).Size()/W.GripN : 0.));
    }
    double Peak=0.,PeakDeg=0.,At20=0.;
    for (int32 K=0; K<=2000; ++K)
    {
        const double Deg=K*.01;
        const auto O=TireCase(4000.,30.,FMath::DegreesToRadians(Deg),0.,0.);
        const double Fy=-O.Wheel[0].LateralN;
        if (Fy>Peak) { Peak=Fy; PeakDeg=Deg; }
        if (K==2000) At20=Fy;
    }
    const auto PeakOut=TireCase(4000.,30.,FMath::DegreesToRadians(PeakDeg),0.,0.);
    const double PeakRatio=PeakOut.Wheel[0].GripN>1. ? Peak/PeakOut.Wheel[0].GripN : 0.;
    const auto At20Out=TireCase(4000.,30.,FMath::DegreesToRadians(20.),0.,0.);
    const double SlideRatio=At20Out.Wheel[0].GripN>1. ? At20/At20Out.Wheel[0].GripN : 0.;
    const auto At10Out=TireCase(4000.,30.,FMath::DegreesToRadians(10.),0.,0.);
    const double At10Ratio=At10Out.Wheel[0].GripN>1. ? -At10Out.Wheel[0].LateralN/At10Out.Wheel[0].GripN : 0.;
    Print(TEXT("tire"),FString::Printf(TEXT("peak angle_deg=%.4f peak_N=%.3f peak_ratio=%.6f slide20_ratio=%.6f"),
        PeakDeg,Peak,PeakRatio,SlideRatio));
    TestTrue(TEXT("Lateral force peaks near the design angle"),PeakDeg>5.&&PeakDeg<10.);
    TestTrue(TEXT("Lateral force stays bounded"),SlideRatio>.75&&SlideRatio<=1.001);
    TestTrue(TEXT("Post-peak lateral force falls off"),SlideRatio<PeakRatio-.05);
    TestTrue(TEXT("Post-peak lateral force decreases smoothly"),At10Ratio>SlideRatio+.05&&At10Ratio<PeakRatio);

    for (double Load : {1600.,3200.,4800.,8000.})
    {
        const auto O=TireCase(Load,30.,FMath::DegreesToRadians(PeakDeg),0.,0.);
        const auto G=TireCase(Load,30.,FMath::DegreesToRadians(PeakDeg),0.,0.,false);
        Print(TEXT("tire"),FString::Printf(TEXT("load load_N=%.0f mu_eff=%.5f grass_mu=%.5f"),
            Load,O.Wheel[0].GripN>1.?-O.Wheel[0].LateralN/Load:0.,
            G.Wheel[0].GripN>1.?-G.Wheel[0].LateralN/Load:0.));
        TestTrue(TEXT("Grass grip below dry"),FMath::Abs(G.Wheel[0].LateralN)<FMath::Abs(O.Wheel[0].LateralN)+.01);
        TestTrue(TEXT("Force ellipse holds"),FVector2D(O.Wheel[0].LongitudinalN(),O.Wheel[0].LateralN).Size()<=O.Wheel[0].GripN+.02);
    }
    const auto Zero=TireCase(4000.,30.,0.,0.,0.);
    const auto Pos=TireCase(4000.,30.,FMath::DegreesToRadians(4.),0.,0.);
    const auto Neg=TireCase(4000.,30.,FMath::DegreesToRadians(-4.),0.,0.);
    TestTrue(TEXT("Zero slip lateral force vanishes"),FMath::Abs(Zero.Wheel[0].LateralN)<1.);
    TestTrue(TEXT("Lateral sign mirrors"),FMath::Abs(Pos.Wheel[0].LateralN+Neg.Wheel[0].LateralN)<2.);

    const double SlipDeg=5.;
    const double Slip=FMath::DegreesToRadians(SlipDeg);
    const auto Coast=TireCase(4000.,30.,Slip,0.,0.);
    const auto Drive=TireCase(4000.,30.,Slip,1.,0.);
    const auto HalfDrive=TireCase(4000.,30.,Slip,.5f,0.);
    const auto Brake=TireCase(4000.,30.,Slip,0.,1.);
    const auto BrakeHalf=TireCase(4000.,30.,Slip,0.,.5);
    auto Utilization=[](const FOutput& O)
    {
        const auto& W=O.Wheel[0];
        return W.GripN>1. ? FVector2D(W.LongitudinalN(),W.LateralN).Size()/W.GripN : 0.;
    };
    Print(TEXT("combined"),FString::Printf(TEXT("study slip_deg=%.1f coast_Fy=%.3f drive_Fx=%.3f drive_Fy=%.3f half_Fx=%.3f half_Fy=%.3f brake_Fx=%.3f brake_Fy=%.3f half_b_Fx=%.3f half_b_Fy=%.3f util=%.5f"),
        SlipDeg,Coast.Wheel[0].LateralN,Drive.Wheel[0].LongitudinalN(),Drive.Wheel[0].LateralN,
        HalfDrive.Wheel[0].LongitudinalN(),HalfDrive.Wheel[0].LateralN,
        Brake.Wheel[0].LongitudinalN(),Brake.Wheel[0].LateralN,
        BrakeHalf.Wheel[0].LongitudinalN(),BrakeHalf.Wheel[0].LateralN,Utilization(Drive)));
    Print(TEXT("combined"),FString::Printf(TEXT("ratios drive_lat_keep=%.5f brake_lat_keep=%.5f drive_slip=%.5f"),
        FMath::Abs(Coast.Wheel[0].LateralN)>1. ? Drive.Wheel[0].LateralN/Coast.Wheel[0].LateralN : 1.,
        FMath::Abs(Coast.Wheel[0].LateralN)>1. ? Brake.Wheel[0].LateralN/Coast.Wheel[0].LateralN : 1.,
        Drive.Wheel[0].SlipRatio));
    TestTrue(TEXT("Combined force stays inside the grip circle"),Utilization(Drive)<=1.002);
    TestTrue(TEXT("Combined force stays inside brake circle"),Utilization(Brake)<=1.002);
    TestTrue(TEXT("Throttle produces forward force"),Drive.Wheel[0].LongitudinalN()>1000.);
    TestTrue(TEXT("Full brake produces rearward force"),Brake.Wheel[0].LongitudinalN()<-1000.);
    TestTrue(TEXT("Friction ellipse keeps lateral grip under drive"),
        FMath::Abs(Drive.Wheel[0].LateralN-Coast.Wheel[0].LateralN)<1.);
    TestTrue(TEXT("Friction ellipse keeps lateral grip under braking"),
        FMath::Abs(Brake.Wheel[0].LateralN-Coast.Wheel[0].LateralN)<1.);
    TestTrue(TEXT("Combined drive uses the friction limit"),Utilization(Drive)>.95&&Utilization(Drive)<=1.002);
    TestTrue(TEXT("Mirrored combined throttle stays symmetric"),
        FMath::Abs(TireCase(4000.,30.,-Slip,1.,0.).Wheel[0].LateralN+Drive.Wheel[0].LateralN)<5.);

    // Low-speed behavior through the production body path: 4 m/s forward and
    // 0.4 m/s sideways. The legacy 9 m/s denominator understated this 5.7 deg angle.
    FState Low;
    Low.Body.V=FVector(4.,.4,0.);
    TourContact::FResult LowR;
    TourUltra::FBattery Pack;
    TourContact::Solve(Low.Body,TourContact::FControls{},Pack,1./120.,8,Flat,
        [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},LowR);
    const double TrueSlip=FMath::Atan2(.4,4.);
    Print(TEXT("lowspeed"),FString::Printf(TEXT("slip true_deg=%.4f measured_deg=%.4f lat_N=%.3f ratio=%.5f"),
        FMath::RadiansToDegrees(TrueSlip),FMath::RadiansToDegrees(LowR.Tires[0].SlipAngleRad),
        LowR.Power.Wheel[0].LateralN,
        LowR.Power.Wheel[0].GripN>1.?-LowR.Power.Wheel[0].LateralN/LowR.Power.Wheel[0].GripN:0.));
    TestTrue(TEXT("Low-speed slip stays finite"),FMath::IsFinite(LowR.Power.Wheel[0].LateralN));
    TestTrue(TEXT("Low-speed slip opposes sideways motion"),LowR.Power.Wheel[0].LateralN<0.);
    TestTrue(TEXT("Low-speed slip stays below the true angle"),
        FMath::Abs(FMath::RadiansToDegrees(LowR.Tires[0].SlipAngleRad))<
        FMath::RadiansToDegrees(FMath::Atan2(.4,4.)));
    TestTrue(TEXT("Low-speed lateral force stays within grip"),
        FMath::Abs(LowR.Power.Wheel[0].LateralN)<=LowR.Power.Wheel[0].GripN+.01);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourHandlingDynamicsTest,"UnrealTour.Drive.HandlingDynamics",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourHandlingDynamicsTest::RunTest(const FString&)
{
    using namespace TourContact;
    using namespace TourDynamics;
    const double Dt=1./120.;
    auto ZeroControl=[](int32,const FState&){ return FControls{}; };

    // 1. Free drop from 0.25 m above static ride height.
    {
        FState S; S.Body=Rest(.75);
        double Landing=-1.,Rebound=-1.,Settle=-1.;
        bool Negative=false;
        FRunOptions O; O.Dt=Dt; O.N=8; O.Steps=360;
        Run(S,O,Flat,ZeroControl,[&](int32 K,const FState& State,const FControls&,const FResult& R)
        {
            double Total=0.;
            for (int32 I=0; I<4; ++I)
            {
                const double L=R.Tires[I].LoadN;
                if (L<-.001) Negative=true;
                Total+=L;
            }
            const double T=(K+1)*Dt;
            if (Landing<0. && Total>1.) Landing=T;
            if (Landing>=0. && T>Landing+.05) Rebound=FMath::Max(Rebound,State.Body.X.Z-.50);
            if (Landing>=0. && T>Landing+.2 && Settle<0. &&
                FMath::Abs(State.Body.X.Z-.50)<.005 && FMath::Abs(State.Body.V.Z)<.05) Settle=T;
        });
        Print(TEXT("drop"),FString::Printf(TEXT("init_m=0.25 landing_s=%.4f peak_travel_m=%.4f peak_load_N=%.1f max_vz=%.3f rebound_m=%.4f settle_s=%.3f"),
            Landing,S.MaxTravel,S.MaxLoad,S.MaxVz,Rebound,Settle));
        TestTrue(TEXT("Drop lands"),Landing>.15&&Landing<.30);
        TestTrue(TEXT("Drop does not overshoot the hard stop"),S.MaxTravel<=.1201);
        TestTrue(TEXT("Drop never pulls negative load"),!Negative);
        TestTrue(TEXT("Drop settles"),Settle>0.&&Settle<3.5);
        TestTrue(TEXT("Drop rebound is damped below 35 mm"),Rebound<.035);
    }

    // 2. 4 cm, 1.5 m raised cosine bump under the right wheels at 54 km/h.
    {
        auto Surface=[](FVector P,double& Beyond)
        {
            Beyond=-1.;
            if (P.Y>.2 && P.X>5.&&P.X<6.5)
                return .02*(1.-FMath::Cos(2.*UE_DOUBLE_PI*(P.X-5.)/1.5));
            return 0.;
        };
        FState S; S.Body.V=FVector(15.,0.,0.);
        double PeakRoll=0.,Settle=-1.,PeakLoad[4]={},PeakArb=0.,PeakTravelDiff=0.;
        FRunOptions O; O.Dt=Dt; O.N=8; O.Steps=150;
        Run(S,O,Surface,ZeroControl,[&](int32,const FState& State,const FControls&,const FResult& R)
        {
            for (int32 I=0; I<4; ++I)
            {
                PeakLoad[I]=FMath::Max(PeakLoad[I],R.Tires[I].LoadN);
                PeakArb=FMath::Max(PeakArb,FMath::Abs(R.Tires[I].ArbN));
                PeakTravelDiff=FMath::Max(PeakTravelDiff,FMath::Abs(R.Tires[I].TravelM));
            }
            const double Roll=State.Body.R.Rotator().Roll;
            PeakRoll=FMath::Max(PeakRoll,FMath::Abs(Roll));
            if (State.Time>.7 && Settle<0. && FMath::Abs(Roll)<.2 && FMath::Abs(State.Body.V.Z)<.02) Settle=State.Time;
        });
        Print(TEXT("bump"),FString::Printf(TEXT("speed_mps=15 height_m=0.04 peak_travel_m=%.4f peak_load_N=%.1f max_roll_deg=%.3f peak_arb_N=%.1f front_diag_N=%.1f rear_diag_N=%.1f settle_s=%.3f"),
            S.MaxTravel,S.MaxLoad,PeakRoll,PeakArb,
            (PeakLoad[1]+PeakLoad[3])-(PeakLoad[0]+PeakLoad[2]),(PeakLoad[3]+PeakLoad[2])-(PeakLoad[1]+PeakLoad[0]),Settle));
        TestTrue(TEXT("Bump stays within travel"),S.MaxTravel<=.1201);
        TestTrue(TEXT("Bump rolls the body"),PeakRoll>0.001);
        TestTrue(TEXT("Anti-roll bar is active on a single-wheel bump"),PeakArb>100.);
        TestTrue(TEXT("Bump travel stays clear of the hard stop"),S.MaxTravel<.08);
        auto Mirror=[](FVector P,double& Beyond)
        {
            Beyond=-1.;
            if (P.Y<-.2 && P.X>5.&&P.X<6.5)
                return .02*(1.-FMath::Cos(2.*UE_DOUBLE_PI*(P.X-5.)/1.5));
            return 0.;
        };
        FState M; M.Body.V=FVector(15.,0.,0.);
        double MirrorRoll=0.;
        Run(M,O,Mirror,ZeroControl,[&](int32,const FState& State,const FControls&,const FResult&)
        {
            MirrorRoll=FMath::Max(MirrorRoll,FMath::Abs(State.Body.R.Rotator().Roll));
        });
        Print(TEXT("bump"),FString::Printf(TEXT("mirror_peak_roll_deg=%.3f"),MirrorRoll));
        TestTrue(TEXT("Mirrored bump has matching roll magnitude"),FMath::Abs(PeakRoll-MirrorRoll)<.001);
    }

    // 3. High-speed raised kerb under the right wheels at 300 km/h.
    {
        auto Kerb=[](FVector P,double& Beyond)
        {
            Beyond=-1.;
            if (P.Y>.2 && P.X>50.&&P.X<51.03)
                return .022*(1.-FMath::Cos(2.*UE_DOUBLE_PI*(P.X-50.)/1.03));
            return 0.;
        };
        FState S; S.Body.V=FVector(300./3.6,0.,0.);
        double PeakVz=0.,PeakRoll=0.,MaxPitch=0.,MaxLoad=0.;
        FRunOptions O; O.Dt=Dt; O.N=8; O.Steps=120;
        Run(S,O,Kerb,ZeroControl,[&](int32,const FState& State,const FControls&,const FResult& R)
        {
            PeakVz=FMath::Max(PeakVz,FMath::Abs(State.Body.V.Z));
            const auto Rot=State.Body.R.Rotator();
            PeakRoll=FMath::Max(PeakRoll,FMath::Abs(Rot.Roll));
            MaxPitch=FMath::Max(MaxPitch,FMath::Abs(Rot.Pitch));
            MaxLoad=FMath::Max(MaxLoad,FMath::Max(FMath::Max(R.Tires[1].LoadN,R.Tires[3].LoadN),0.));
        });
        Print(TEXT("kerb"),FString::Printf(TEXT("speed_kph=300 height_m=0.044 peak_travel_m=%.4f peak_body_vz=%.4f peak_load_N=%.1f peak_roll_deg=%.3f peak_pitch_deg=%.3f"),
            S.MaxTravel,PeakVz,MaxLoad,PeakRoll,MaxPitch));
        TestTrue(TEXT("High-speed kerb never pulls negative load"),S.MinLoad>=0.);
        TestTrue(TEXT("High-speed kerb stays inside travel"),S.MaxTravel<=.1201);
        TestTrue(TEXT("High-speed kerb stays finite"),FMath::IsFinite(S.MaxLoad));
    }

    // 4. Steady cornering with a speed-hold pedal, reporting lateral
    // acceleration, balance (front/rear slip), sideslip and mirror symmetry.
    auto SteadyCorner=[](double Speed,double SteerDeg,double Seconds,double Sign,FString& Out)
    {
        FState S; S.Body.V=FVector(Speed,0.,0.);
        const double Dt=1./120.;
        double SumYaw=0.,SumAy=0.,SumSlip=0.,SumFSlip=0.,SumRSlip=0.,MaxAy=0.,MaxLoad=0.;
        int32 Samples=0;
        const int32 Steps=int32(Seconds*120.);
        for (int32 K=0; K<Steps; ++K)
        {
            FControls C;
            C.Steer=SteerDeg*Sign;
            C.Pedal=float(FMath::Clamp(.05+.25*(Speed-S.Body.V.Size2D()),0.,.60));
            FResult R;
            TourContact::Solve(S.Body,C,S.Pack,Dt,8,Flat,
                [](int32,double,const FBody&,const FPoint*,const FResult&){},R);
            const double Yaw=S.Body.W.Z;
            const double Ay=Yaw*S.Body.V.Size2D();
            MaxAy=FMath::Max(MaxAy,FMath::Abs(Ay));
            for (int32 I=0; I<4; ++I) MaxLoad=FMath::Max(MaxLoad,R.Tires[I].LoadN);
            if (K>=Steps-120)
            {
                SumYaw+=Yaw; SumAy+=Ay;
                const FVector Fwd=S.Body.R.GetForwardVector(),Right=S.Body.R.GetRightVector();
                const double U=S.Body.V|FVector(Fwd.X,Fwd.Y,0.);
                const double Vr=S.Body.V|Right;
                SumSlip+=FMath::RadiansToDegrees(FMath::Atan2(Vr,U));
                SumFSlip+=FMath::RadiansToDegrees(R.Tires[0].SlipAngleRad);
                SumRSlip+=FMath::RadiansToDegrees(R.Tires[2].SlipAngleRad);
                ++Samples;
            }
            S.Body.Advance(R.Force,R.Torque,Dt);
            S.Time+=Dt;
        }
        const double N=double(FMath::Max(1,Samples));
        const FRotator Rot=S.Body.R.Rotator();
        Out=FString::Printf(TEXT("speed_mps=%.1f steer_deg=%.2f yaw_dps=%.3f ay_g=%.4f peak_ay_g=%.4f body_slip_deg=%.3f front_slip_deg=%.3f rear_slip_deg=%.3f peak_load_N=%.1f roll_deg=%.3f pitch_deg=%.3f"),
            Speed,SteerDeg*Sign,FMath::RadiansToDegrees(SumYaw/N),SumAy/N/9.81,MaxAy/9.81,
            SumSlip/N,SumFSlip/N,SumRSlip/N,MaxLoad,Rot.Roll,Rot.Pitch);
    };
    const double CornerCases[][2]={{18.,2.},{18.,4.},{25.,1.5},{25.,3.},{32.,1.2},{32.,2.}};
    for (const auto& Case : CornerCases)
    {
        FString Text;
        SteadyCorner(Case[0],Case[1],5.,1.,Text);
        Print(TEXT("corner"),Text);
    }
    FString RightText,LeftText;
    SteadyCorner(25.,2.,4.,1.,RightText);
    SteadyCorner(25.,2.,4.,-1.,LeftText);
    const double RYaw=Extract(RightText,TEXT("yaw_dps")),RY=Extract(RightText,TEXT("ay_g"));
    const double LYaw=Extract(LeftText,TEXT("yaw_dps")),LAy=Extract(LeftText,TEXT("ay_g"));
    Print(TEXT("corner"),FString::Printf(TEXT("mirror right_yaw_dps=%.3f left_yaw_dps=%.3f right_ay_g=%.4f left_ay_g=%.4f"),
        RYaw,LYaw,RY,LAy));
    TestTrue(TEXT("Cornering is mirrored left/right"),FMath::Abs(RYaw+LYaw)<.05&&FMath::Abs(RY+LAy)<.002);
    TestTrue(TEXT("Steady cornering produces lateral acceleration"),FMath::Abs(RY)>.05);

    // 5. Straight braking and launch with weight transfer.
    auto BrakeDistance=[&](double Kph)
    {
        FState S; S.Body.V=FVector(Kph/3.6,0.,0.);
        const double X0=S.Body.X.X;
        double PeakFrontShare=0.,MinFrontShare=1.,PeakPitch=0.,PeakLoad=0.,MinLoad=1.e9,MaxVz=0.;
        for (int32 K=0; K<960 && S.Body.V.X>.05; ++K)
        {
            FControls C; C.Brake=1.;
            FResult R;
            TourContact::Solve(S.Body,C,S.Pack,Dt,8,Flat,
                [](int32,double,const FBody&,const FPoint*,const FResult&){},R);
            double Front=0.,Total=0.;
            for (int32 I=0; I<4; ++I)
            {
                const double L=R.Tires[I].LoadN;
                Total+=L; if (I<2) Front+=L;
                PeakLoad=FMath::Max(PeakLoad,L);
                if (L>0.) MinLoad=FMath::Min(MinLoad,L);
            }
            if (Total>1.) { PeakFrontShare=FMath::Max(PeakFrontShare,Front/Total); MinFrontShare=FMath::Min(MinFrontShare,Front/Total); }
            PeakPitch=FMath::Max(PeakPitch,FMath::Abs(S.Body.R.Rotator().Pitch));
            MaxVz=FMath::Max(MaxVz,FMath::Abs(S.Body.V.Z));
            S.Body.Advance(R.Force,R.Torque,Dt);
        }
        Print(TEXT("straight"),FString::Printf(TEXT("brake start_kph=%.0f dist_m=%.3f peak_front_share=%.4f min_front_share=%.4f peak_pitch_deg=%.3f peak_load_N=%.1f min_load_N=%.1f max_body_vz=%.4f"),
            Kph,S.Body.X.X-X0,PeakFrontShare,MinFrontShare,PeakPitch,PeakLoad,MinLoad,MaxVz));
        return S.Body.X.X-X0;
    };
    const double D100=BrakeDistance(100.),D200=BrakeDistance(200.);
    TestTrue(TEXT("100 km/h stopping distance in range"),D100>29.&&D100<37.);
    TestTrue(TEXT("200 km/h stopping distance in range"),D200>115.&&D200<140.);

    {
        FState S;
        const int32 Steps=480;
        double To100=-1.,PeakFrontShare=0.,MinFrontShare=1.,PeakPitch=0.,PeakLoad=0.,PeakDrive=0.,PeakSlip=0.;
        for (int32 K=0; K<Steps; ++K)
        {
            FControls C; C.Pedal=1.;
            FResult R;
            TourContact::Solve(S.Body,C,S.Pack,Dt,8,Flat,
                [](int32,double,const FBody&,const FPoint*,const FResult&){},R);
            double Front=0.,Total=0.;
            for (int32 I=0; I<4; ++I)
            {
                const double L=R.Tires[I].LoadN;
                Total+=L; if (I<2) Front+=L;
                PeakLoad=FMath::Max(PeakLoad,L);
                PeakDrive=FMath::Max(PeakDrive,R.Power.Wheel[I].LongitudinalN());
                PeakSlip=FMath::Max(PeakSlip,FMath::Abs(R.Power.Wheel[I].SlipRatio));
            }
            if (Total>1.) { PeakFrontShare=FMath::Max(PeakFrontShare,Front/Total); MinFrontShare=FMath::Min(MinFrontShare,Front/Total); }
            PeakPitch=FMath::Max(PeakPitch,FMath::Abs(S.Body.R.Rotator().Pitch));
            S.Body.Advance(R.Force,R.Torque,Dt);
            if (To100<0. && S.Body.V.X*3.6>=100.) To100=(K+1)*Dt;
        }
        Print(TEXT("straight"),FString::Printf(TEXT("launch to100_s=%.4f peak_front_share=%.4f min_front_share=%.4f peak_pitch_deg=%.3f peak_load_N=%.1f peak_drive_N=%.1f peak_slip=%.5f"),
            To100,PeakFrontShare,MinFrontShare,PeakPitch,PeakLoad,PeakDrive,PeakSlip));
        TestTrue(TEXT("Launch reaches 100 km/h in the calibrated envelope"),To100>2.1&&To100<2.8);
    }

    // 6. Step steer at 108 km/h: response, overshoot and sideslip; left/right mirror.
    auto StepSteer=[&](double Sign,FString& Out)
    {
        FState S; S.Body.V=FVector(30.,0.,0.);
        double PeakYaw=0.,FinalYaw=0.,PeakSlip=0.;
        const int32 Steps=360;
        for (int32 K=0; K<Steps; ++K)
        {
            FControls C;
            C.Steer=K>=60 ? 1.5*Sign : 0.;
            C.Pedal=float(FMath::Clamp(.05+.25*(30.-S.Body.V.Size2D()),0.,.5));
            FResult R;
            TourContact::Solve(S.Body,C,S.Pack,Dt,8,Flat,
                [](int32,double,const FBody&,const FPoint*,const FResult&){},R);
            const double Yaw=S.Body.W.Z*Sign;
            PeakYaw=FMath::Max(PeakYaw,Yaw);
            const FVector Fwd=S.Body.R.GetForwardVector(),Right=S.Body.R.GetRightVector();
            const double U=S.Body.V|FVector(Fwd.X,Fwd.Y,0.),Vr=S.Body.V|Right;
            if (U>2.) PeakSlip=FMath::Max(PeakSlip,FMath::Abs(FMath::RadiansToDegrees(FMath::Atan2(Vr,U))));
            if (K>=300) FinalYaw+=Yaw/60.;
            S.Body.Advance(R.Force,R.Torque,Dt);
        }
        Out=FString::Printf(TEXT("sign=%.0f final_yaw_dps=%.3f peak_yaw_dps=%.3f overshoot_pct=%.2f peak_sideslip_deg=%.3f"),
            Sign,FMath::RadiansToDegrees(FinalYaw),FMath::RadiansToDegrees(PeakYaw),
            FMath::Abs(FinalYaw)>1e-6 ? 100.*(PeakYaw/FMath::Abs(FinalYaw)-1.) : 0.,PeakSlip);
    };
    FString StepR,StepL; StepSteer(1.,StepR); StepSteer(-1.,StepL);
    Print(TEXT("step"),StepR); Print(TEXT("step"),StepL);
    TestTrue(TEXT("Step steer builds yaw rate"),Extract(StepR,TEXT("final_yaw_dps"))>1.);
    TestTrue(TEXT("Step steer mirrored"),FMath::Abs(Extract(StepR,TEXT("final_yaw_dps"))-Extract(StepL,TEXT("final_yaw_dps")))<.05);
    TestTrue(TEXT("Step steer overshoot stays moderate"),Extract(StepR,TEXT("overshoot_pct"))<10.);
    TestTrue(TEXT("Step steer sideslip stays bounded"),Extract(StepR,TEXT("peak_sideslip_deg"))<5.);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSuspensionModelTest,"UnrealTour.Drive.SuspensionModel",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourSuspensionModelTest::RunTest(const FString&)
{
    using namespace TourVehicle;
    using namespace TourDynamics;
    const double BumpLow=DamperForceBase(.10),ReboundLow=DamperForceBase(-.10);
    const double BumpHigh=DamperForceBase(1.),ReboundHigh=DamperForceBase(-1.);
    const double BumpHighSlope=(BumpHigh-DamperForceBase(DamperKnee))/(1.-DamperKnee);
    const double ReboundHighSlope=(-ReboundHigh+DamperForceBase(-DamperKnee))/(1.-DamperKnee);
    TestTrue(TEXT("Damper resists compression and extension"),BumpLow>0.&&ReboundLow<0.);
    TestTrue(TEXT("Low-speed rebound is stiffer than bump"),FMath::Abs(ReboundLow)>FMath::Abs(BumpLow)*1.2);
    TestTrue(TEXT("High-speed bump blow-off is digressive"),BumpHighSlope>0.&&BumpHighSlope<DamperBumpBase*.85);
    TestTrue(TEXT("High-speed rebound blow-off is digressive"),ReboundHighSlope>0.&&ReboundHighSlope<DamperReboundBase*.85);
    Print(TEXT("susp"),FString::Printf(TEXT("damper bump_0.1=%.1f rebound_0.1=%.1f bump_1.0=%.1f rebound_1.0=%.1f"),
        BumpLow,ReboundLow,BumpHigh,ReboundHigh));
    TestTrue(TEXT("Bump stop is inactive before its start"),BumpStopForceBase(BumpStopStart)==0.);
    TestTrue(TEXT("Bump stop rises progressively"),BumpStopForceBase(.12)>5.*BumpStopForceBase(.095));
    Print(TEXT("susp"),FString::Printf(TEXT("bumpstop travel_0.085=%.1f 0.095=%.1f 0.12=%.1f"),
        BumpStopForceBase(.085),BumpStopForceBase(.095),BumpStopForceBase(.12)));
    double Travel[4]={.03,-.03,0.,0.},Load[4]={1000.,1000.,1000.,1000.},Arb[4]={};
    AntiRoll(1.,Travel,Load,Arb);
    TestTrue(TEXT("Anti-roll bar transfers load to the compressed side"),
        Load[0]>1000.&&Load[1]<1000.&&Arb[0]>0.&&Arb[1]<0.);
    TestTrue(TEXT("Anti-roll transfer preserves axle load"),FMath::Abs(Load[0]+Load[1]-2000.)<1.e-6);
    double Travel2[4]={.2,-.2,0.,0.},Load2[4]={100.,100.,100.,100.},Arb2[4]={};
    AntiRoll(1.,Travel2,Load2,Arb2);
    TestTrue(TEXT("Anti-roll transfer never pulls negative load"),
        Load2[0]>=0.&&Load2[1]>=0.&&FMath::Abs(Load2[0]+Load2[1]-200.)<1.e-6);
    const auto Droop=CornerLoad(5000.,-.12,-10.,MassScale);
    TestTrue(TEXT("Full droop and rebound cannot pull negative load"),Droop.Load==0.);
    const auto Curb=CornerLoad(5000.,.12,2.,MassScale);
    TestTrue(TEXT("Full bump compresses without exceeding the load ceiling"),
        Curb.Load>5000.&&Curb.Load<=MaxLoadBase*MassScale+1.e-6&&Curb.BumpStop>0.);
    TestTrue(TEXT("Low-speed slip uses bounded regularisation"),
        FMath::Abs(SlipAngle(.4,4.)-FMath::Atan2(.4,9.))<1.e-9);
    TestTrue(TEXT("High-speed slip keeps the true angle"),
        FMath::Abs(SlipAngle(2.,40.)-FMath::Atan2(2.,40.))<1.e-9);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourFrameRateStabilityTest,"UnrealTour.Drive.FrameRateStability",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourFrameRateStabilityTest::RunTest(const FString&)
{
    using namespace TourContact;
    using namespace TourDynamics;
    double MinBrake=1.e9,MaxBrake=0.,MinAy=1.e9,MaxAy=0.;
    for (int32 Hz : {30,60,120,240})
    {
        const double Dt=1./Hz;
        FState B; B.Body.V=FVector(100./3.6,0.,0.);
        const double X0=B.Body.X.X;
        double PeakLoad=0.,MinLoad=1.e9;
        for (int32 K=0; K<12*Hz && B.Body.V.X>.05; ++K)
        {
            FControls C; C.Brake=1.;
            FResult R;
            Solve(B.Body,C,B.Pack,Dt,8,Flat,
                [&](int32,double,const FBody&,const FPoint*,const FResult& Step)
                {
                    for (int32 I=0; I<4; ++I)
                    {
                        PeakLoad=FMath::Max(PeakLoad,Step.Tires[I].LoadN);
                        MinLoad=FMath::Min(MinLoad,Step.Tires[I].LoadN);
                    }
                },R);
            B.Body.Advance(R.Force,R.Torque,Dt);
        }
        const double BrakeDist=B.Body.X.X-X0;
        FState S; S.Body.V=FVector(25.,0.,0.);
        double SumAy=0.,PeakRoll=0.,PeakTravel=0.;
        int32 Samples=0;
        const int32 Steps=4*Hz;
        for (int32 K=0; K<Steps; ++K)
        {
            FControls C; C.Steer=2.;
            C.Pedal=float(FMath::Clamp(.05+.25*(25.-S.Body.V.Size2D()),0.,.60));
            FResult R;
            Solve(S.Body,C,S.Pack,Dt,8,Flat,
                [&](int32,double,const FBody&,const FPoint* Points,const FResult&)
                {
                    for (int32 I=0; I<4; ++I)
                        PeakTravel=FMath::Max(PeakTravel,FMath::Abs(Points[I].Travel));
                },R);
            if (K>=Steps-Hz)
            {
                SumAy+=S.Body.W.Z*S.Body.V.Size2D();
                PeakRoll=FMath::Max(PeakRoll,FMath::Abs(S.Body.R.Rotator().Roll));
                ++Samples;
            }
            S.Body.Advance(R.Force,R.Torque,Dt);
        }
        const double Ay=SumAy/FMath::Max(1,Samples)/9.81;
        Print(TEXT("rate"),FString::Printf(TEXT("hz=%d brake100_m=%.3f corner_ay_g=%.4f peak_roll_deg=%.3f peak_travel_m=%.4f"),
            Hz,BrakeDist,Ay,PeakRoll,PeakTravel));
        TestTrue(TEXT("Frame-rate run stays finite and non-negative"),
            FMath::IsFinite(BrakeDist)&&FMath::IsFinite(Ay)&&MinLoad>=0.&&PeakLoad>0.&&PeakTravel<=.1201);
        MinBrake=FMath::Min(MinBrake,BrakeDist); MaxBrake=FMath::Max(MaxBrake,BrakeDist);
        MinAy=FMath::Min(MinAy,Ay); MaxAy=FMath::Max(MaxAy,Ay);
    }
    TestTrue(TEXT("Braking distance converges across 30-240 Hz"),(MaxBrake-MinBrake)/FMath::Max(1.e-9,MinBrake)<.03);
    TestTrue(TEXT("Cornering lateral acceleration converges across 30-240 Hz"),
        (MaxAy-MinAy)/FMath::Max(1.e-9,MinAy)<.03);
    return true;
}
#endif
