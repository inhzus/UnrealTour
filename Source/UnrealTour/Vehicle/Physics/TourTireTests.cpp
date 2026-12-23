#include "TourTire.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <limits>

// Stage 2 acceptance: slip ratio/angle, combined slip, load sensitivity,
// relaxation-length transients, peak/post-peak shape, surface friction,
// thermal/wear/graining/heat cycles, wheel-spin dynamics and production
// TourUltra::Step integration.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireModelV2Test,"UnrealTour.Drive.TireModelV2",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourTireModelV2Test::RunTest(const FString&)
{
    using namespace TourTire;
    const FParams P;
    const double NaN=std::numeric_limits<double>::quiet_NaN();
    const auto Print=[](const TCHAR* Group,const FString& Text)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR %s %s"),Group,*Text);
    };
    const auto Deg=[](double D){ return FMath::DegreesToRadians(D); };

    // 1. Curve, surfaces and load sensitivity.
    TestTrue(TEXT("Peak of slip curve is one"),FMath::IsNearlyEqual(SlipCurve(1.,P),1.,1e-12));
    TestTrue(TEXT("Post-peak curve matches the sliding plateau formula"),
        FMath::Abs(SlipCurve(2.,P)-(P.SlideGrip+(1.-P.SlideGrip)/(1.+FMath::Square(1./P.SlideWidth))))<1e-12);
    TestTrue(TEXT("Post-peak falls monotonically"),SlipCurve(3.,P)<SlipCurve(2.,P)&&SlipCurve(2.,P)<SlipCurve(1.01,P));
    TestTrue(TEXT("Pre-peak rises monotonically"),SlipCurve(.25,P)<SlipCurve(.5,P)&&SlipCurve(.5,P)<SlipCurve(.75,P));
    {
        const double Dry=SurfaceMu(ESurface::DryAsphalt,0.,P);
        const double Wet=SurfaceMu(ESurface::WetAsphalt,0.,P);
        const double Kerb=SurfaceMu(ESurface::Kerb,0.,P);
        const double Grass=SurfaceMu(ESurface::Grass,0.,P);
        const double Gravel=SurfaceMu(ESurface::Gravel,0.,P);
        const double Damp=SurfaceMu(ESurface::DryAsphalt,.5,P);
        Print(TEXT("TIRE"),FString::Printf(TEXT("surface dry=%.4f kerb=%.4f wet=%.4f gravel=%.4f grass=%.4f damp=%.4f"),
            Dry,Kerb,Wet,Gravel,Grass,Damp));
        TestTrue(TEXT("Calibrated dry and grass friction preserved"),
            FMath::IsNearlyEqual(Dry,1.22,1e-12)&&FMath::IsNearlyEqual(Grass,.50,1e-12));
        TestTrue(TEXT("Surface friction ordering"),Dry>Kerb&&Kerb>Wet&&Wet>Gravel&&Gravel>Grass);
        TestTrue(TEXT("Wetness reduces dry asphalt friction"),Damp<Dry&&Damp>Wet);
        TestTrue(TEXT("Rolling resistance ordering"),
            SurfaceCrrScale(ESurface::DryAsphalt,0.,P)<SurfaceCrrScale(ESurface::Kerb,0.,P)&&
            SurfaceCrrScale(ESurface::Kerb,0.,P)<SurfaceCrrScale(ESurface::WetAsphalt,0.,P)&&
            SurfaceCrrScale(ESurface::WetAsphalt,0.,P)<SurfaceCrrScale(ESurface::Grass,0.,P)&&
            SurfaceCrrScale(ESurface::Grass,0.,P)<SurfaceCrrScale(ESurface::Gravel,0.,P));
    }
    {
        double Previous=1.e9;
        for (double Load : {1600.,3200.,4800.,8000.})
        {
            FInputs In;
            In.LoadN=Load;
            In.ForwardSpeed=30.;
            In.SlipAngle=P.PeakSlipAngle;
            const FOutputs O=Evaluate(In,P);
            const double MuEff=Load>0. ? -O.Fy/Load : 0.;
            Print(TEXT("TIRE"),FString::Printf(TEXT("load load_N=%.0f mu_eff=%.5f grip_N=%.2f"),Load,MuEff,O.GripN));
            TestTrue(TEXT("Load sensitivity decreases effective mu with load"),MuEff<Previous);
            Previous=MuEff;
            TestTrue(TEXT("Force ellipse holds"),FMath::Sqrt(O.Fx*O.Fx+O.Fy*O.Fy)<=O.GripN+1e-6);
        }
        FInputs Low; Low.LoadN=100.; Low.SlipAngle=P.PeakSlipAngle;
        FInputs High; High.LoadN=30000.; High.SlipAngle=P.PeakSlipAngle;
        const double MuLow=Low.LoadN>0 ? -Evaluate(Low,P).Fy/Low.LoadN : 0.;
        const double MuHigh=High.LoadN>0 ? -Evaluate(High,P).Fy/High.LoadN : 0.;
        const double ExpectedLow=1.22*(1.-.08*(100./6000.-1.));
        TestTrue(TEXT("Load sensitivity clamps at extremes"),
            FMath::IsNearlyEqual(MuLow,ExpectedLow,1e-6)&&FMath::IsNearlyEqual(MuHigh,1.22*.72,1e-6));
        // Grass below dry.
        FInputs G=Low; G.LoadN=4000.; G.Surface=ESurface::Grass;
        FInputs D=G; D.Surface=ESurface::DryAsphalt;
        TestTrue(TEXT("Grass grip below dry"),FMath::Abs(Evaluate(G,P).Fy)<FMath::Abs(Evaluate(D,P).Fy)+.01);
    }

    // 2. Calibrated LateralPriority compatibility profile.
    {
        FInputs In;
        In.LoadN=4000.;
        In.ForwardSpeed=30.;
        In.SlipAngle=P.PeakSlipAngle;
        const FOutputs Peak=Evaluate(In,P);
        Print(TEXT("TIRE"),FString::Printf(TEXT("peak angle_deg=%.4f load_N=4000 ratio=%.6f"),
            FMath::RadiansToDegrees(P.PeakSlipAngle),-Peak.Fy/Peak.GripN));
        TestTrue(TEXT("Compatibility peak at the design angle"),
            FMath::Abs(-Peak.Fy/Peak.GripN-1.)<1.e-9);
        const double Angles[]={0.,2.,5.,7.16,10.,15.,20.,25.};
        for (double D : Angles)
        {
            In.SlipAngle=Deg(D);
            const FOutputs O=Evaluate(In,P);
            Print(TEXT("TIRE"),FString::Printf(TEXT("lat angle_deg=%.2f Fy_N=%.3f ratio=%.6f util=%.6f"),
                D,O.Fy,-O.Fy/O.GripN,O.Utilization));
        }
        In.SlipAngle=Deg(20.);
        const double Slide=-Evaluate(In,P).Fy/Evaluate(In,P).GripN;
        In.SlipAngle=Deg(10.);
        const double At10=-Evaluate(In,P).Fy/Evaluate(In,P).GripN;
        TestTrue(TEXT("Compatibility post-peak falloff matches calibrated table"),
            Slide>.83&&Slide<.87&&At10>Slide+.05&&At10<1.);
        // Lateral priority: lateral force is independent of longitudinal slip.
        In.SlipAngle=Deg(5.);
        In.SlipRatio=0.;
        const FOutputs Coast=Evaluate(In,P);
        In.SlipRatio=P.PeakSlipRatio;
        const FOutputs Drive=Evaluate(In,P);
        In.SlipRatio=-P.PeakSlipRatio;
        const FOutputs Brake=Evaluate(In,P);
        TestTrue(TEXT("Lateral-priority keeps lateral grip under drive"),
            FMath::Abs(Drive.Fy-Coast.Fy)<1e-9&&FMath::Abs(Brake.Fy-Coast.Fy)<1e-9);
        TestTrue(TEXT("Lateral-priority caps longitudinal force by the friction ellipse"),
            FMath::Abs(Drive.Fx)<FMath::Abs(Coast.GripN)&&Drive.Utilization<=1.0001);
        // Production CombinedForces agrees with Evaluate on the same demand.
        double Qx=0.,Fx=0.,Fy=0.,G=0.;
        TourUltra::CombinedForces(Coast.GripN,-Deg(5.)/P.PeakSlipAngle,3000.,Qx,Fx,Fy,G);
        const double Y=FMath::Clamp(3000./Coast.GripN,0.,1.);
        In.SlipRatio=FMath::Sign(Y)*(Y>=1. ? 1. : 1.-FMath::Pow(1.-Y,1./3.))*P.PeakSlipRatio;
        In.SlipAngle=Deg(5.);
        const FOutputs Eval=Evaluate(In,P);
        TestTrue(TEXT("Evaluate matches production CombinedForces"),FMath::Abs(Eval.Fx-Fx)<1e-6&&FMath::Abs(Eval.Fy-Fy)<1e-6);
        // Mirror symmetry.
        In.SlipRatio=P.PeakSlipRatio*.5;
        const FOutputs Pos=Evaluate(In,P);
        In.SlipRatio=-In.SlipRatio;
        In.SlipAngle=-In.SlipAngle;
        const FOutputs Neg=Evaluate(In,P);
        TestTrue(TEXT("Combined force mirrors"),FMath::Abs(Pos.Fx+Neg.Fx)<1e-6&&FMath::Abs(Pos.Fy+Neg.Fy)<1e-6);
        // Camber thrust and aligning torque.
        FInputs Camber;
        Camber.LoadN=4000.;
        Camber.ForwardSpeed=30.;
        Camber.CamberRad=.02;
        const FOutputs C0=Evaluate(Camber,P);
        Camber.CamberRad=-.02;
        const FOutputs C1=Evaluate(Camber,P);
        TestTrue(TEXT("Camber thrust follows camber sign"),C0.Fy>1.&&C1.Fy<-1.);
        double PeakMz=0.,PeakMzDeg=0.;
        for (int32 K=0; K<=2000; ++K)
        {
            const double D=K*.01;
            In.SlipAngle=Deg(D);
            In.SlipRatio=0.;
            const FOutputs O=Evaluate(In,P);
            TestTrue(TEXT("Aligning torque restores against lateral force"),O.AlignTorqueNm*O.Fy<=1e-9);
            if (FMath::Abs(O.AlignTorqueNm)>PeakMz) { PeakMz=FMath::Abs(O.AlignTorqueNm); PeakMzDeg=D; }
        }
        In.SlipAngle=0.;
        TestTrue(TEXT("Aligning torque vanishes at zero slip"),FMath::Abs(Evaluate(In,P).AlignTorqueNm)<1e-9);
        In.SlipAngle=Deg(20.);
        const double Mz20=FMath::Abs(Evaluate(In,P).AlignTorqueNm);
        Print(TEXT("TIRE"),FString::Printf(TEXT("align peak_Nm=%.3f peak_deg=%.2f at20_Nm=%.3f"),PeakMz,PeakMzDeg,Mz20));
        TestTrue(TEXT("Aligning torque peaks at small slip and falls with sliding"),
            PeakMzDeg>1.&&PeakMzDeg<10.&&Mz20<PeakMz*.6);
    }

    // 3. True combined-slip friction ellipse.
    {
        double MaxUtil=0.;
        for (double Load : {0.,1200.,3000.,6000.,9000.})
            for (double Kappa : {-0.2,-0.1,-0.05,0.,0.05,0.10,0.2})
                for (double Alpha : {-0.25,-0.125,-0.05,0.,0.05,0.125,0.25})
                {
                    FInputs In;
                    In.LoadN=Load;
                    In.ForwardSpeed=30.;
                    In.SlipRatio=Kappa;
                    In.SlipAngle=Alpha;
                    const FOutputs O=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse);
                    TestTrue(TEXT("Friction-ellipse forces are finite"),FMath::IsFinite(O.Fx)&&FMath::IsFinite(O.Fy));
                    if (Load<=0.) TestTrue(TEXT("Unloaded tire has no force"),O.Fx==0.&&O.Fy==0.);
                    else
                    {
                        MaxUtil=FMath::Max(MaxUtil,O.Utilization);
                        TestTrue(TEXT("Friction ellipse stays inside grip"),O.Utilization<=1.002);
                    }
                }
        Print(TEXT("TIRE"),FString::Printf(TEXT("ellipse max_util=%.6f"),MaxUtil));
        FInputs In;
        In.LoadN=4500.;
        In.ForwardSpeed=30.;
        In.SlipAngle=Deg(5.);
        In.SlipRatio=0.;
        const double Fy0=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse).Fy;
        In.SlipRatio=.05;
        const double Fy1=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse).Fy;
        In.SlipRatio=.10;
        const double Fy2=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse).Fy;
        Print(TEXT("TIRE"),FString::Printf(TEXT("ellipse lateral yield Fy0=%.2f Fy1=%.2f Fy2=%.2f"),Fy0,Fy1,Fy2));
        TestTrue(TEXT("Combined slip reduces lateral force under drive"),FMath::Abs(Fy0)>FMath::Abs(Fy1)&&FMath::Abs(Fy1)>FMath::Abs(Fy2));
        In.SlipAngle=0.;
        In.SlipRatio=.05;
        const double Fx0=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse).Fx;
        In.SlipAngle=Deg(8.);
        const double Fx1=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse).Fx;
        TestTrue(TEXT("Lateral slip reduces longitudinal force"),Fx0>Fx1&&Fx1>0.);
        In.SlipAngle=P.PeakSlipAngle;
        In.SlipRatio=0.;
        TestTrue(TEXT("Pure lateral reaches grip"),FMath::Abs(-Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse).Fy/4500.)>1.);
        In.SlipAngle=0.;
        In.SlipRatio=P.PeakSlipRatio;
        const FOutputs Pure=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Pure longitudinal reaches the grip capacity"),FMath::Abs(Pure.Fx-Pure.GripN)<1e-6);
        In.SlipRatio=NaN;
        const FOutputs Bad=Evaluate(In,P,nullptr,ECombinedMode::FrictionEllipse);
        TestTrue(TEXT("Non-finite slip produces no force"),Bad.Fx==0.&&Bad.Fy==0.);
    }

    // 4. Relaxation length transient response.
    {
        FTireState S;
        S.Reset(P);
        FInputs In;
        In.LoadN=4000.;
        In.ForwardSpeed=20.;
        In.SlipAngle=0.;
        In.Surface=ESurface::DryAsphalt;
        Relax(S,In,P,1./960.);
        TestTrue(TEXT("First relaxation call initialises to raw slip"),S.RelaxAlpha==0.);
        In.SlipAngle=.05;
        const double Tau=P.RelaxLatM/FMath::Max(In.ForwardSpeed,P.LowSpeedFloorMps);
        const int32 Steps=FMath::CeilToInt32(Tau*960.);
        for (int32 K=0; K<Steps; ++K) Relax(S,In,P,1./960.);
        const double Fraction=S.RelaxAlpha/.05;
        Print(TEXT("TIRE"),FString::Printf(TEXT("relax tau_s=%.5f fraction_at_tau=%.5f"),Tau,Fraction));
        TestTrue(TEXT("Relaxation reaches 63.2 percent at one time constant"),FMath::Abs(Fraction-.63212)<.02);
        for (int32 K=0; K<9600; ++K) Relax(S,In,P,1./960.);
        TestTrue(TEXT("Relaxation converges to the raw slip"),FMath::Abs(S.RelaxAlpha-.05)<1e-4);
        // Constant-time response independent of outer rate (exact exponential).
        double AlphaAt[4]={};
        const int32 Hzs[4]={30,60,120,240};
        for (int32 R=0; R<4; ++R)
        {
            FTireState Rate; Rate.Reset(P);
            FInputs StepIn=In;
            // Initialise at zero, then hold 0.05 rad for 30 ms using substeps
            // with h <= 1/960 s so every rate integrates the same time span.
            StepIn.SlipAngle=0.; Relax(Rate,StepIn,P,1./Hzs[R]);
            StepIn.SlipAngle=.05;
            const int32 Frames=FMath::Max(1,Hzs[R]/30);
            const int32 Sub=FMath::Clamp(FMath::CeilToInt32(1./(Hzs[R]*960.-1.e-9)),1,32);
            for (int32 K=0; K<Frames; ++K)
                for (int32 J=0; J<Sub; ++J) Relax(Rate,StepIn,P,1./(Hzs[R]*Sub));
            AlphaAt[R]=Rate.RelaxAlpha;
        }
        Print(TEXT("TIRE"),FString::Printf(TEXT("relax_rate alpha30=%.6f alpha60=%.6f alpha120=%.6f alpha240=%.6f"),
            AlphaAt[0],AlphaAt[1],AlphaAt[2],AlphaAt[3]));
        TestTrue(TEXT("Relaxation is rate-consistent"),FMath::Abs(AlphaAt[3]-AlphaAt[0])<1e-5);
        // Slower speed lags more.
        FTireState Slow; Slow.Reset(P); FTireState Fast; Fast.Reset(P);
        FInputs SI=In; SI.ForwardSpeed=5.; SI.SlipAngle=0.; Relax(Slow,SI,P,1./960.);
        FInputs FI=In; FI.ForwardSpeed=25.; FI.SlipAngle=0.; Relax(Fast,FI,P,1./960.);
        SI.SlipAngle=.05; FI.SlipAngle=.05;
        for (int32 K=0; K<96; ++K) { Relax(Slow,SI,P,1./960.); Relax(Fast,FI,P,1./960.); }
        TestTrue(TEXT("Lower speed has a longer relaxation time"),Slow.RelaxAlpha<Fast.RelaxAlpha);
        // Longitudinal relaxation is functional when enabled (wheel dynamics / mode).
        FParams LongP=P;
        LongP.bLongitudinalTransient=true;
        FTireState LS; LS.Reset(LongP);
        FInputs LI=In; LI.SlipRatio=0.; Relax(LS,LI,LongP,1./960.);
        LI.SlipRatio=.10;
        for (int32 K=0; K<4; ++K) Relax(LS,LI,LongP,1./960.);
        TestTrue(TEXT("Longitudinal relaxation lags under enabled transient"),LS.RelaxKappa>0.&&LS.RelaxKappa<.10);
    }

    // 5. Thermal window, heating/cooling, wear, graining and heat cycles.
    {
        TestTrue(TEXT("Thermal grip is flat inside the calibrated window"),
            FMath::IsNearlyEqual(ThermalGripScale(75.,P),1.,1e-12)&&
            FMath::IsNearlyEqual(ThermalGripScale(90.,P),1.,1e-12)&&
            FMath::IsNearlyEqual(ThermalGripScale(110.,P),1.,1e-12));
        TestTrue(TEXT("Cold and hot tires lose grip"),
            ThermalGripScale(20.,P)<.9&&ThermalGripScale(150.,P)<.9&&
            ThermalGripScale(20.,P)>ThermalGripScale(0.,P)-1e-9);
        FTireState S;
        S.Reset(P);
        const double T0=S.TreadC;
        FInputs In;
        In.LoadN=4000.;
        In.ForwardSpeed=10.;
        In.Surface=ESurface::DryAsphalt;
        FOutputs Out;
        Out.Fx=5000.;
        Out.Fy=3000.;
        Out.SlipRatioEff=.15;
        Out.SlipAngleEff=.10;
        In.ForwardSpeed=40.;
        for (int32 K=0; K<300; ++K) StepThermal(S,In,Out,P,1./60.);
        Print(TEXT("TIRE"),FString::Printf(TEXT("thermal heat T0=%.2f T1=%.2f wear=%.6f grain=%.6f cycles=%d"),
            T0,S.TreadC,S.Wear,S.Grain,S.HeatCycles));
        TestTrue(TEXT("Sliding heats the tread"),S.TreadC>T0+.05);
        TestTrue(TEXT("Sliding accumulates wear and reduces wear grip"),
            S.Wear>0.&&WearGripScale(S,P)<1.);
        // Cooling with zero slip at speed.
        FOutputs Zero;
        const double Hot=S.TreadC;
        for (int32 K=0; K<960; ++K) StepThermal(S,In,Zero,P,.25);
        TestTrue(TEXT("Zero slip cools the tread"),S.TreadC<Hot);
        // Hot running stays bounded and finite.
        FTireState HotRun;
        HotRun.Reset(P);
        FOutputs Hard;
        Hard.Fx=6000.;
        Hard.Fy=4000.;
        Hard.SlipRatioEff=.2;
        Hard.SlipAngleEff=.2;
        FInputs FastIn=In;
        FastIn.ForwardSpeed=60.;
        for (int32 K=0; K<300; ++K) StepThermal(HotRun,FastIn,Hard,P,1.);
        TestTrue(TEXT("High-slip running stays finite and bounded"),
            FMath::IsFinite(HotRun.TreadC)&&HotRun.TreadC<=200.&&HotRun.TreadC>P.WindowHighC);
        // Graining on a cold, heavily slipped tire and recovery when warm.
        FTireState Cold;
        Cold.Reset(P);
        Cold.TreadC=40.;
        Cold.CarcassC=40.;
        for (int32 K=0; K<120; ++K) StepThermal(Cold,In,Out,P,1./60.);
        const double GrainPeak=Cold.Grain;
        Cold.TreadC=90.;
        for (int32 K=0; K<120; ++K) StepThermal(Cold,In,Zero,P,1./60.);
        Print(TEXT("TIRE"),FString::Printf(TEXT("grain peak=%.6f recovered=%.6f"),GrainPeak,Cold.Grain));
        TestTrue(TEXT("Cold sliding generates graining"),GrainPeak>0.);
        TestTrue(TEXT("Warm clean running recovers graining"),Cold.Grain<GrainPeak*.5);
        // Heat cycles count cold->hot transitions once per excursion.
        FTireState Cycle;
        Cycle.Reset(P);
        Cycle.TreadC=50.;
        Cycle.CarcassC=50.;
        Cycle.bHot=false;
        Cycle.HeatCycles=0;
        FInputs CycleIn=In;
        CycleIn.ForwardSpeed=100.;
        FOutputs HotOut;
        HotOut.Fx=6000.;
        HotOut.Fy=0.;
        HotOut.SlipRatioEff=.15;
        for (int32 K=0; K<600 && Cycle.TreadC<P.HeatCycleHighC; ++K) StepThermal(Cycle,CycleIn,HotOut,P,1.);
        const int32 First=Cycle.HeatCycles;
        TestTrue(TEXT("Crossing the hot threshold counts a heat cycle"),Cycle.bHot&&First>=1);
        for (int32 K=0; K<6000 && Cycle.TreadC>P.HeatCycleLowC; ++K) StepThermal(Cycle,CycleIn,Zero,P,1.);
        TestTrue(TEXT("Cooling below the low threshold resets the hot flag"),!Cycle.bHot);
        for (int32 K=0; K<600 && Cycle.TreadC<P.HeatCycleHighC; ++K) StepThermal(Cycle,CycleIn,HotOut,P,1.);
        TestTrue(TEXT("Second heat cycle is counted"),Cycle.HeatCycles>First);
    }

    // 6. Wheel-spin dynamics (torque driven wheel).
    {
        FWheelDynamicsState W;
        FInputs In;
        In.LoadN=4500.;
        In.ForwardSpeed=10.;
        In.SlipAngle=0.;
        In.Surface=ESurface::DryAsphalt;
        const double Dt=1./960.;
        const double Radius=.35,Inertia=2.5;
        // Free rolling stays near vehicle speed.
        StepWheel(W,Inertia,Radius,In,0.,0.,P,ECombinedMode::FrictionEllipse,Dt);
        for (int32 K=0; K<480; ++K) StepWheel(W,Inertia,Radius,In,0.,0.,P,ECombinedMode::FrictionEllipse,Dt);
        TestTrue(TEXT("Unforced wheel rolls near vehicle speed"),FMath::Abs(W.Omega*Radius-In.ForwardSpeed)<.2);
        // Moderate drive builds small slip without wheelspin.
        FWheelDynamicsState Mid;
        FOutputs MidOut;
        for (int32 K=0; K<1920; ++K) MidOut=StepWheel(Mid,Inertia,Radius,In,800.,0.,P,ECombinedMode::FrictionEllipse,Dt);
        const double MidKappa=(Mid.Omega*Radius-10.)/10.;
        // High drive exceeds grip and causes wheelspin.
        FWheelDynamicsState Spin;
        FOutputs SpinOut;
        for (int32 K=0; K<1920; ++K) SpinOut=StepWheel(Spin,Inertia,Radius,In,4000.,0.,P,ECombinedMode::FrictionEllipse,Dt);
        const double SpinKappa=(Spin.Omega*Radius-10.)/10.;
        Print(TEXT("TIRE"),FString::Printf(TEXT("wheel mid_kappa=%.4f spin_kappa=%.4f spin_fx=%.1f spin_slip_kph=%.1f"),
            MidKappa,SpinKappa,SpinOut.Fx,(Spin.Omega*Radius-In.ForwardSpeed)*3.6));
        TestTrue(TEXT("Moderate drive stays below peak slip"),MidKappa>0.&&MidKappa<P.PeakSlipRatio);
        TestTrue(TEXT("Excessive torque spins the wheel past peak"),SpinKappa>P.PeakSlipRatio);
        TestTrue(TEXT("Wheelspin force stays inside grip"),FMath::Abs(SpinOut.Fx)<=SpinOut.GripN+.01);
        TestTrue(TEXT("Wheelspin heats the tire"),Spin.Tire.TreadC>P.InitialTreadC);
        // Braking can lock the wheel and reduce lateral capacity.
        FWheelDynamicsState Lock;
        In.ForwardSpeed=30.;
        In.SlipAngle=Deg(6.);
        FOutputs LockOut;
        for (int32 K=0; K<960; ++K) LockOut=StepWheel(Lock,Inertia,Radius,In,0.,9000.,P,ECombinedMode::FrictionEllipse,Dt);
        FWheelDynamicsState Free;
        FOutputs FreeOut;
        for (int32 K=0; K<960; ++K) FreeOut=StepWheel(Free,Inertia,Radius,In,0.,0.,P,ECombinedMode::FrictionEllipse,Dt);
        Print(TEXT("TIRE"),FString::Printf(TEXT("wheel lock_locked=%d lock_fy=%.1f free_fy=%.1f"),
            int32(Lock.bLocked),LockOut.Fy,FreeOut.Fy));
        TestTrue(TEXT("Heavy braking locks the wheel"),Lock.bLocked&&Lock.Omega<=1e-9);
        TestTrue(TEXT("Locked wheel loses lateral force"),FMath::Abs(LockOut.Fy)<FMath::Abs(FreeOut.Fy)*.9);
    }

    // 7. Production TourUltra::Step integration with persistent state.
    {
        const double Load=4000.,Speed=30.;
        TourUltra::FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=TourUltra::FContact{};
            C[I].LoadN=Load;
            C[I].SpeedMps=Speed;
            C[I].SlipAngleRad=Deg(2.);
            C[I].Asphalt=true;
            C[I].GripScale=1.;
            C[I].MeanGripN=-1.;
        }
        TourUltra::FBattery PackA,PackB;
        TourUltra::FVehicleState VS;
        const auto Stateless=TourUltra::Step(C,Speed,0.,0.,PackA,1./120.);
        const auto Stateful=TourUltra::Step(C,Speed,0.,0.,PackB,&VS,1./120.);
        TestTrue(TEXT("First stateful step matches the stateless compatibility path"),
            FMath::Abs(Stateless.Wheel[0].LateralN-Stateful.Wheel[0].LateralN)<1e-6);
        TestTrue(TEXT("Persistent state initialises"),
            VS.Tire[0].bInitialized&&FMath::IsFinite(VS.Tire[0].TreadC));
        // Sudden slip increase: transient force lags the steady value then converges.
        C[0].SlipAngleRad=Deg(5.);
        TourUltra::FBattery PackC;
        const auto Steady=TourUltra::Step(C,Speed,0.,0.,PackC,1./120.);
        auto LagOut=TourUltra::Step(C,Speed,0.,0.,PackB,&VS,1./120.);
        const double SteadyFy=Steady.Wheel[0].LateralN;
        const double FirstFy=LagOut.Wheel[0].LateralN;
        for (int32 K=0; K<120; ++K) LagOut=TourUltra::Step(C,Speed,0.,0.,PackB,&VS,1./120.);
        Print(TEXT("TIRE"),FString::Printf(TEXT("production relax steady_fy=%.2f first_fy=%.2f settled_fy=%.2f temp=%.2f mu=%.4f"),
            SteadyFy,FirstFy,LagOut.Wheel[0].LateralN,LagOut.Wheel[0].TempC,LagOut.Wheel[0].MuScale));
        TestTrue(TEXT("Production lateral relaxation lags a slip step"),
            FMath::Abs(FirstFy)<FMath::Abs(SteadyFy)-1.&&FMath::Abs(FirstFy)>1.);
        TestTrue(TEXT("Production relaxation converges to steady force"),
            FMath::Abs(LagOut.Wheel[0].LateralN-SteadyFy)<5.);
        TestTrue(TEXT("Tire telemetry stays finite"),FMath::IsFinite(LagOut.Wheel[0].TempC)&&
            FMath::IsFinite(LagOut.Wheel[0].Wear)&&LagOut.Wheel[0].MuScale>0.&&LagOut.Wheel[0].MuScale<=1.);
        // Friction-ellipse mode with longitudinal transient selected explicitly.
        TourUltra::FVehicleState VSE;
        VSE.Combined=TourTire::ECombinedMode::FrictionEllipse;
        VSE.Params.bLongitudinalTransient=true;
        C[0].SlipAngleRad=Deg(5.);
        TourUltra::FBattery PackE;
        double MaxUtil=0.;
        for (int32 K=0; K<60; ++K)
        {
            const auto O=TourUltra::Step(C,Speed,1.,0.,PackE,&VSE,1./60.);
            for (const auto& WheelOut : O.Wheel)
            {
                MaxUtil=FMath::Max(MaxUtil,WheelOut.CombinedG);
                TestTrue(TEXT("Friction-ellipse production force is finite"),
                    FMath::IsFinite(WheelOut.Fx)&&FMath::IsFinite(WheelOut.LateralN));
            }
        }
        Print(TEXT("TIRE"),FString::Printf(TEXT("production ellipse max_util=%.5f"),MaxUtil));
        TestTrue(TEXT("Friction-ellipse production stays inside the grip circle"),MaxUtil<=1.01);
        // Surface override: wet asphalt grip below dry in production Step.
        TourUltra::FContact Wet[4];
        for (int32 I=0; I<4; ++I)
        {
            Wet[I]=C[I];
            Wet[I].SurfaceKind=int32(ESurface::WetAsphalt);
        }
        TourUltra::FBattery PackW,PackD;
        const auto WetOut=TourUltra::Step(Wet,Speed,0.,0.,PackW,1./120.);
        const auto DryOut=TourUltra::Step(C,Speed,0.,0.,PackD,1./120.);
        TestTrue(TEXT("Wet surface lowers production grip"),
            WetOut.Wheel[0].GripN<DryOut.Wheel[0].GripN*.8&&WetOut.Wheel[0].GripN>1.);
    }
    return true;
}
#endif
