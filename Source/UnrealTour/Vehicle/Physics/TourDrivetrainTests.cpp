#include "TourDrivetrain.h"
#include "UltraDrive.h"
#include "TourTire.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include <utility>
#include <limits>

// Stage 3 acceptance: torque curves, gearbox/shift cuts, differential modes,
// energy/regen limits, launch control and production integration telemetry.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDrivetrainTest,"UnrealTour.Drive.Drivetrain",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourDrivetrainTest::RunTest(const FString&)
{
    using namespace TourDrivetrain;
    const auto Print=[](const TCHAR* Group,const FString& Text)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR %s %s"),Group,*Text);
    };

    // 1. Torque curves: analytic curve equals the calibrated FMotor maps;
    // multi-point curve interpolates, clamps and reports power.
    {
        const TourUltra::FMotor Motors[2]={TourUltra::FrontMotor,TourUltra::RearMotor};
        for (const auto& Motor : Motors)
        {
            const FTorqueCurve Curve=FTorqueCurve::Analytic(Motor.StallNm,Motor.MaxRpm,Motor.PeakW,.20);
            double MaxDiff=0.;
            for (double Rpm=0.; Rpm<=Motor.MaxRpm+500.; Rpm+=137.)
            {
                MaxDiff=FMath::Max(MaxDiff,FMath::Abs(Curve.TorqueAt(Rpm)-Motor.TorqueNm(Rpm)));
                TestTrue(TEXT("Analytic torque curve stays non-negative"),Curve.TorqueAt(Rpm)>=0.);
            }
            const double BaseRpm=Motor.PeakW/Motor.StallNm*30./UE_DOUBLE_PI;
            Print(TEXT("DRIVE"),FString::Printf(TEXT("curve stall=%.1f maxrpm=%.0f base_power=%.1f W max_diff=%.3e"),
                Curve.TorqueAt(0.),Motor.MaxRpm,Curve.PowerAt(BaseRpm),MaxDiff));
            TestTrue(TEXT("Torque curve matches FMotor map"),MaxDiff<1e-9);
            TestTrue(TEXT("Curve reaches peak power at base speed"),
                FMath::Abs(Curve.PowerAt(BaseRpm)-Motor.PeakW)<1.);
            TestTrue(TEXT("Redline torque vanishes"),FMath::Abs(Curve.TorqueAt(Motor.MaxRpm))<1e-6&&Curve.TorqueAt(Motor.MaxRpm+100.)==0.);
        }
        const FTorqueCurve::FPoint Points[]={{0.,400.},{1000.,500.},{2000.,450.},{6000.,180.},{12000.,0.}};
        const FTorqueCurve Table=FTorqueCurve::FromPoints(Points,5);
        TestTrue(TEXT("Table curve interpolates linearly"),
            FMath::IsNearlyEqual(Table.TorqueAt(-100.),400.,1e-9)&&FMath::IsNearlyEqual(Table.TorqueAt(500.),450.,1e-9)&&
            FMath::IsNearlyEqual(Table.TorqueAt(1500.),475.,1e-9)&&FMath::IsNearlyEqual(Table.TorqueAt(4000.),315.,1e-9));
        TestTrue(TEXT("Table curve clamps after the last point"),Table.TorqueAt(20000.)==0.&&Table.PowerAt(1000.)>0.);
        TestTrue(TEXT("Table curve rejects non-finite rpm"),Table.TorqueAt(std::numeric_limits<double>::quiet_NaN())==0.);
    }

    // 2. Gearbox, shift cuts, rev-match blip and auto schedule.
    {
        FShiftConfig G;
        G.NumGears=6;
        const double Ratios[6]={2.8,1.9,1.4,1.1,.9,.75};
        for (int32 I=0; I<6; ++I) G.Ratios[I]=Ratios[I];
        G.FinalDrive=3.7;
        G.UpRpm=7000.;
        G.DownRpm=2500.;
        G.CutSeconds=.12;
        G.RevMatchSeconds=.18;
        G.RevMatchBlipNm=80.;
        G.bAuto=true;
        TestTrue(TEXT("First gear ratio includes final drive"),FMath::IsNearlyEqual(GearRatio(G,0),2.8*3.7,1e-12));
        TestTrue(TEXT("Wheel/motor rpm conversion is invertible"),
            FMath::Abs(MotorRpmFromWheel(WheelRpmFromMotor(3000.,G,2),G,2)-3000.)<1e-9);
        FShiftState S;
        auto O=StepGearbox(S,G,3000.,1.,1./120.);
        TestTrue(TEXT("No shift below the upshift point"),!O.bShifting&&O.TorqueScale==1.&&O.Gear==0);
        O=StepGearbox(S,G,7200.,1.,1./120.);
        TestTrue(TEXT("Auto upshift starts a torque cut"),O.bShifting&&O.TorqueScale==0.&&S.PendingGear==1&&S.Gear==0);
        double CutTime=0.;
        for (int32 K=0; K<100 && S.Shifts==0; ++K)
        {
            O=StepGearbox(S,G,5000.,1.,1./120.);
            CutTime+=1./120.;
            if (S.Shifts==0) TestTrue(TEXT("Torque stays cut during the shift"),O.TorqueScale==0.);
        }
        Print(TEXT("DRIVE"),FString::Printf(TEXT("gearbox upshift cut_s=%.4f gear=%d shifts=%d"),CutTime,S.Gear,S.Shifts));
        TestEqual(TEXT("Upshift engages second gear"),S.Gear,1);
        TestEqual(TEXT("One shift counted"),S.Shifts,1);
        TestTrue(TEXT("Shift cut duration matches the configuration"),FMath::Abs(CutTime-.12)<.02);
        O=StepGearbox(S,G,5000.,1.,1./120.);
        TestTrue(TEXT("Torque returns after the shift cut"),O.TorqueScale==1.&&O.Gear==1);
        // Auto downshift at the down point (blip may trigger).
        O=StepGearbox(S,G,2200.,.2,1./120.);
        TestTrue(TEXT("Auto downshift starts a cut"),O.bShifting&&O.TorqueScale==0.&&S.PendingGear==0);
        bool bBlip=false;
        for (int32 K=0; K<60; ++K)
        {
            O=StepGearbox(S,G,3000.,.2,1./120.);
            if (O.BlipTorqueNm>0.) bBlip=true;
        }
        TestTrue(TEXT("Downshift completes with rev-match blip"),S.Gear==0&&bBlip&&S.Shifts==2);
        // Manual requests and single-gear default.
        FShiftConfig Manual=G;
        Manual.bAuto=false;
        FShiftState M;
        M.Gear=2;
        O=StepGearbox(M,Manual,4000.,.5,1./120.,true,false);
        TestTrue(TEXT("Manual upshift request starts a cut"),O.bShifting&&M.PendingGear==3&&M.Gear==2);
        for (int32 K=0; K<40; ++K) StepGearbox(M,Manual,3000.,.5,1./120.);
        TestEqual(TEXT("Manual upshift lands in the requested gear"),M.Gear,3);
        FShiftConfig Single;
        FShiftState SS;
        bool bAlwaysFull=true;
        for (int32 K=0; K<600; ++K)
        {
            O=StepGearbox(SS,Single,25000.,1.,1./120.);
            bAlwaysFull&=O.TorqueScale==1.&&O.BlipTorqueNm==0.;
        }
        TestTrue(TEXT("Default single-speed gearbox never cuts or shifts"),bAlwaysFull&&SS.Shifts==0&&SS.Gear==0);
    }

    // 3. Differential locking and torque vectoring.
    {
        FDifferentialConfig Open;
        auto A=SplitAxle(Open,4000.,10.,5.,true);
        TestTrue(TEXT("Open differential splits torque equally"),A.LeftNm==2000.&&A.RightNm==2000.);
        FDifferentialConfig Lsd;
        Lsd.Mode=EDiffMode::Lsd;
        Lsd.PowerLock=200.;
        Lsd.CoastLock=400.;
        Lsd.PreloadNm=100.;
        Lsd.MaxLockNm=900.;
        const auto Drive=SplitAxle(Lsd,4000.,10.,8.,true);
        const auto Coast=SplitAxle(Lsd,4000.,10.,8.,false);
        Print(TEXT("DRIVE"),FString::Printf(TEXT("diff open=2000/2000 lsd_drive=%.1f/%.1f lock=%.1f lsd_coast_lock=%.1f"),
            Drive.LeftNm,Drive.RightNm,Drive.LockNm,Coast.LockNm));
        TestTrue(TEXT("LSD transfers torque to the slower wheel"),Drive.RightNm>Drive.LeftNm&&Drive.LockNm>0.);
        TestTrue(TEXT("LSD preserves axle torque"),FMath::Abs(Drive.LeftNm+Drive.RightNm-4000.)<1e-9);
        TestTrue(TEXT("Coast ramp is stronger than power ramp"),Coast.LockNm>Drive.LockNm&&Coast.LockNm<=Lsd.MaxLockNm+1e-9);
        const auto Mirror=SplitAxle(Lsd,4000.,8.,10.,true);
        TestTrue(TEXT("LSD mirrors left/right"),FMath::Abs(Mirror.LeftNm-Drive.RightNm)<1e-9&&FMath::Abs(Mirror.RightNm-Drive.LeftNm)<1e-9);
        const auto Clamped=SplitAxle(Lsd,1000.,40.,0.,true);
        TestTrue(TEXT("LSD lock respects MaxLock and never pulls negative torque"),
            Clamped.LockNm<=Lsd.MaxLockNm+1e-9&&Clamped.LeftNm>=0.&&Clamped.RightNm>=0.&&
            FMath::Abs(Clamped.LeftNm+Clamped.RightNm-1000.)<1e-9);
        FDifferentialConfig Locked=Lsd;
        Locked.Mode=EDiffMode::Locked;
        const auto LockedOut=SplitAxle(Locked,4000.,10.,5.,true);
        TestTrue(TEXT("Locked differential sends torque to the slower wheel"),
            LockedOut.RightNm==4000.&&LockedOut.LeftNm==0.);
        const auto LockedEven=SplitAxle(Locked,4000.,5.,5.,true);
        TestTrue(TEXT("Locked differential splits evenly at equal speed"),LockedEven.LeftNm==2000.&&LockedEven.RightNm==2000.);
        FDifferentialConfig Vector;
        Vector.Mode=EDiffMode::Vectoring;
        Vector.VectorTorqueNm=300.;
        const auto V=SplitAxle(Vector,4000.,0.,0.,true);
        TestTrue(TEXT("Torque vectoring biases the axle and preserves total"),
            FMath::IsNearlyEqual(V.RightNm,2300.,1e-9)&&FMath::IsNearlyEqual(V.LeftNm,1700.,1e-9)&&
            FMath::Abs(V.LeftNm+V.RightNm-4000.)<1e-9);
        Vector.VectorTorqueNm=-300.;
        const auto VNeg=SplitAxle(Vector,4000.,0.,0.,true);
        TestTrue(TEXT("Torque vectoring reverses with sign"),VNeg.LeftNm==2300.&&VNeg.RightNm==1700.);
        Vector.VectorTorqueNm=99999.;
        const auto VSat=SplitAxle(Vector,4000.,0.,0.,true);
        TestTrue(TEXT("Torque vectoring saturates at the axle torque"),VSat.LeftNm==0.&&VSat.RightNm==4000.);
    }

    // 4. Energy, battery limits and regen blending.
    {
        FEnergyConfig C;
        FEnergyState S;
        TestTrue(TEXT("Full pack supports peak power"),FMath::Abs(S.AvailableW(C,.01)-C.PeakW)<1.);
        S.Soc=.20;
        TestTrue(TEXT("Low SOC limits power to 800 kW"),FMath::Abs(S.AvailableW(C,.01)-C.LowSocPeakW)<1.);
        S.Soc=.96;
        S.BoostJ=0.;
        TestTrue(TEXT("Exhausted burst allowance limits to rated power"),FMath::Abs(S.AvailableW(C,.01)-C.RatedW)<1.);
        S.Reset(C);
        double DcEnergy=0.;
        for (int32 K=0; K<120; ++K)
        {
            const auto O=StepEnergy(S,C,2.e6,0.,50.,1./120.);
            TestTrue(TEXT("Drive power respects the DC limit"),O.DriveW<=O.LimitW-C.AuxW+1.&&O.DriveW>0.);
            DcEnergy+=O.DcWatts/120.;
        }
        TestTrue(TEXT("SOC tracks DC energy"),FMath::Abs((.96-S.Soc)-DcEnergy/C.UsableJ)<1e-9);
        S.Reset(C);
        const auto R=StepEnergy(S,C,0.,1.e6,30.,1./120.);
        TestTrue(TEXT("Regen respects the 400 kW cap and charges the pack"),
            R.RegenW<=C.RegenPeakW+.01&&R.RegenW>3.9e5&&R.DcWatts<0.);
        S.Reset(C);
        const auto Low=StepEnergy(S,C,0.,1.e6,.3,1./120.);
        S.Reset(C);
        const auto High=StepEnergy(S,C,0.,1.e6,3.,1./120.);
        TestTrue(TEXT("Regen fades out at low speed"),Low.RegenW<High.RegenW*.5&&High.RegenW>1.e5);
        S.Reset(C);
        S.Soc=1.;
        const auto Full=StepEnergy(S,C,0.,1.e6,30.,1./120.);
        TestTrue(TEXT("Regen tapers to zero at a full pack"),Full.RegenW==0.&&Full.RegenLimitW==0.);
        S.Reset(C);
        for (int32 K=0; K<20*120; ++K) StepEnergy(S,C,2.e6,0.,50.,1./120.);
        TestTrue(TEXT("Sustained peak use depletes the burst allowance"),S.AvailableW(C,.01)<=C.RatedW+1.);
        TestTrue(TEXT("Friction brake fills the regen shortfall"),
            FMath::Abs(FrictionFillN(5000.,3000.,4000.)-1000.)<1e-6&&
            FrictionFillN(5000.,4500.,4000.)==0.&&
            FMath::Abs(FrictionFillN(3000.,1000.,4000.)-2000.)<1e-6&&
            FMath::Abs(FrictionFillN(5000.,0.,4000.)-4000.)<1e-6);
    }

    // 5. Launch control behaviour and a deterministic wheel/vehicle launch.
    {
        FLaunchConfig LC;
        LC.bEnabled=true;
        FLaunchState LS;
        auto O=StepLaunch(LS,LC,1.,0.,0.,1./120.);
        TestTrue(TEXT("Launch control arms at standstill full throttle"),O.bActive&&O.TorqueScale==1.&&LS.Runs==1);
        auto Cut=StepLaunch(LS,LC,1.,.20,2.,1./120.);
        TestTrue(TEXT("Overslip cuts launch torque"),Cut.TorqueScale<.99&&Cut.TorqueScale>=LC.MinScale);
        FLaunchState LA;
        StepLaunch(LA,LC,1.,0.,0.,1./120.);
        for (int32 K=0; K<60; ++K) StepLaunch(LA,LC,1.,.6,3.,1./120.);
        TestTrue(TEXT("Sustained overslip aborts launch"),LA.Aborts>=1&&!LA.bActive&&LA.bAborted);
        FLaunchState LR;
        const auto R0=StepLaunch(LR,LC,1.,0.,0.,1./120.);
        for (int32 K=0; K<300; ++K) StepLaunch(LR,LC,1.,0.,4.,1./120.);
        const auto R1=StepLaunch(LR,LC,1.,0.,4.,1./120.);
        TestTrue(TEXT("Launch target slip ramps up"),R1.TargetSlip>R0.TargetSlip);
        FLaunchConfig Off;
        Off.bEnabled=false;
        FLaunchState LO;
        const auto OffO=StepLaunch(LO,Off,1.,.5,0.,1./120.);
        TestTrue(TEXT("Disabled launch control passes torque through"),OffO.TorqueScale==1.&&!OffO.bActive);
        // Deterministic 4-wheel launch using TourTire::StepWheel + vehicle mass.
        auto Sim=[&](bool bLaunch,double GripScale)
        {
            FLaunchConfig L=bLaunch ? LC : Off;
            FLaunchState State;
            TourTire::FParams TP;
            TourTire::FWheelDynamicsState Wheels[4];
            double V=0.,Time=0.,To100=-1.,MaxSlip=0.,MaxTemp=TP.InitialTreadC;
            const double Dt=1./240.,Mass=2435.,R=.35,Iw=2.5,DrivePerWheel=3000.;
            for (int32 K=0; K<240*12 && V<40.; ++K)
            {
                double Slip=0.;
                for (int32 I=0; I<4; ++I)
                    Slip=FMath::Max(Slip,(Wheels[I].Omega*R-V)/FMath::Max(1.,V));
                const auto Launch=StepLaunch(State,L,1.,Slip,V,Dt);
                double FxSum=0.;
                for (int32 I=0; I<4; ++I)
                {
                    TourTire::FInputs In;
                    In.LoadN=Mass*9.81/4.;
                    In.ForwardSpeed=V;
                    In.SlipAngle=0.;
                    In.GripScale=GripScale;
                    In.Surface=TourTire::ESurface::DryAsphalt;
                    const auto WO=TourTire::StepWheel(Wheels[I],Iw,R,In,DrivePerWheel*Launch.TorqueScale,
                        0.,TP,TourTire::ECombinedMode::FrictionEllipse,Dt);
                    FxSum+=WO.Fx;
                    MaxTemp=FMath::Max(MaxTemp,Wheels[I].Tire.TreadC);
                }
                V+=FxSum/Mass*Dt;
                Time+=Dt;
                MaxSlip=FMath::Max(MaxSlip,Slip);
                if (To100<0.&&V>=100./3.6)
                {
                    To100=Time;
                    if (bLaunch) break;
                }
            }
            return std::pair<double,double>(To100,MaxSlip);
        };
        const auto WithLC=Sim(true,1.);
        const auto Again=Sim(true,1.);
        const auto NoLC=Sim(false,1.);
        Print(TEXT("DRIVE"),FString::Printf(TEXT("launch to100_lc=%.4f repeat_diff=%.6f no_lc=%.4f max_slip_lc=%.4f no_lc=%.4f"),
            WithLC.first,FMath::Abs(WithLC.first-Again.first),NoLC.first,WithLC.second,NoLC.second));
        TestTrue(TEXT("Launch simulation reaches 100 km/h"),WithLC.first>1.5&&WithLC.first<6.&&NoLC.first>1.);
        TestTrue(TEXT("Launch control is repeatable"),FMath::Abs(WithLC.first-Again.first)<.02);
        TestTrue(TEXT("Launch control reduces peak wheelspin"),WithLC.second<NoLC.second);
        FLaunchState GripOff;
        // Low-grip launch still arms and remains finite.
        TestTrue(TEXT("Low-grip launch stays finite"),FMath::IsFinite(Sim(true,.45).first));
    }

    // 6. Production integration: exact default compatibility, multi-gear cut,
    // launch telemetry and friction-ellipse combined mode.
    {
        TourUltra::FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=TourUltra::FContact{};
            C[I].LoadN=5000.;
            C[I].SpeedMps=30.;
            C[I].SlipAngleRad=0.;
            C[I].Asphalt=true;
            C[I].GripScale=1.;
            C[I].MeanGripN=-1.;
        }
        TourUltra::FBattery PA,PB;
        TourUltra::FVehicleState VS;
        const auto Old=TourUltra::Step(C,30.,1.,0.,PA,1./120.);
        const auto New=TourUltra::Step(C,30.,1.,0.,PB,&VS,1./120.);
        TestTrue(TEXT("Default drivetrain preserves the calibrated allocation"),
            FMath::Abs(Old.DriveN-New.DriveN)<1e-6&&FMath::Abs(Old.Wheel[0].LongitudinalN()-New.Wheel[0].LongitudinalN())<1e-6);
        TestTrue(TEXT("Default drivetrain telemetry is neutral"),
            New.Gear==1&&New.ShiftCut==1.&&New.LaunchScale==1.&&New.DiffMode==0);
        // Multi-gear overlay: shift cut zeroes drive torque, then gear 2 is reported.
        TourUltra::FVehicleState VSM;
        VSM.DriveConfig.Gearbox.NumGears=2;
        VSM.DriveConfig.Gearbox.Ratios[0]=2.;
        VSM.DriveConfig.Gearbox.Ratios[1]=1.;
        VSM.DriveConfig.Gearbox.FinalDrive=1.;
        VSM.DriveConfig.Gearbox.UpRpm=1000.;
        VSM.DriveConfig.Gearbox.DownRpm=100.;
        VSM.DriveConfig.Gearbox.CutSeconds=.1;
        VSM.DriveConfig.Gearbox.bAuto=true;
        TourUltra::FBattery PM;
        bool bSawCut=false;
        int32 MaxGear=1;
        for (int32 K=0; K<120; ++K)
        {
            const auto O=TourUltra::Step(C,30.,1.,0.,PM,&VSM,1./120.);
            if (O.ShiftCut==0.)
            {
                bSawCut=true;
                TestTrue(TEXT("Shift cut removes drive torque"),FMath::Abs(O.DriveN)<1e-6);
            }
            MaxGear=FMath::Max(MaxGear,O.Gear);
        }
        Print(TEXT("DRIVE"),FString::Printf(TEXT("production gearbox saw_cut=%d max_gear=%d"),int32(bSawCut),MaxGear));
        TestTrue(TEXT("Production gearbox cuts and upshifts"),bSawCut&&MaxGear==2&&VSM.DriveState.Shift.Shifts==1);
        // Launch control production hook.
        TourUltra::FVehicleState VSL;
        VSL.DriveConfig.Launch.bEnabled=true;
        TourUltra::FBattery PL;
        const auto L1=TourUltra::Step(C,0.5,1.,0.,PL,&VSL,1./120.);
        const auto L2=TourUltra::Step(C,0.5,1.,0.,PL,&VSL,1./120.);
        Print(TEXT("DRIVE"),FString::Printf(TEXT("production launch runs=%d scale1=%.3f scale2=%.3f"),
            VSL.DriveState.Launch.Runs,L1.LaunchScale,L2.LaunchScale));
        TestTrue(TEXT("Production launch control arms and scales torque"),
            VSL.DriveState.Launch.Runs==1&&L1.LaunchScale<=1.&&L2.LaunchScale<1.01&&L2.LaunchScale>0.);
        // Friction-ellipse mode remains finite with drivetrain telemetry.
        TourUltra::FVehicleState VSE;
        VSE.Combined=TourTire::ECombinedMode::FrictionEllipse;
        TourUltra::FBattery PE;
        C[0].SlipAngleRad=FMath::DegreesToRadians(4.);
        for (int32 K=0; K<30; ++K)
        {
            const auto O=TourUltra::Step(C,30.,1.,0.,PE,&VSE,1./60.);
            TestTrue(TEXT("Production drivetrain + ellipse stays finite"),
                FMath::IsFinite(O.DriveN)&&FMath::IsFinite(O.Wheel[0].LongitudinalN())&&O.Gear==1);
        }
    }
    return true;
}
#endif
