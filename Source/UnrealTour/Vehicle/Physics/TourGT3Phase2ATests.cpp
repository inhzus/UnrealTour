#include "TourAero.h"
#include "TourContact.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3Phase2ASmoothDrivetrainTest,
    "UnrealTour.Drive.GT3Phase2ASmoothDrivetrain",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::ProductFilter)

bool FTourGT3Phase2ASmoothDrivetrainTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[&](const FString& Line)
    {
        UE_LOG(LogTemp,Display,TEXT("PHASE2A %s"),*Line);
        AddInfo(Line);
    };
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    auto MakeGt3Body=[&](double SpeedMps) -> TourContact::FBody
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50);
        B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector;
        B.R=FQuat::Identity;
        B.Moment=FVector(472.3,2331.3,2725.7);
        B.Gravity=-FSpec::Gravity;
        B.MassKg=Gt3Prof.MassKg;
        return B;
    };
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    const double Dt=1./60.;

    // 1. P1 + P2: Corner 3->2 downshift at ~92 km/h, |ay| >= 0.95 g (|Qy| >= 0.25), Brake = 0.25.
    // Verifies negative clutch engagement cap, blip torsional unload, and continuous Qy relaxation:
    // peak rear longitudinal jerk <= 5.0 g/s, engagement RPM error < 90 rpm, zero rear wheel lockup.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        VS.bManualShiftMode=true; // isolate pure 3->2 downshift physics without auto-shift shifting earlier
        TourContact::FBody B=MakeGt3Body(98./3.6);
        VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.;
        VS.EngineRpm=(B.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[2]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
        FBattery Pack;
        double PeakRearJerkGS=0., EngageRpmErr=9999., MaxLatG=0., MaxQy=0.;
        int32 PeakJerkFrame=-1, PeakJerkGear=0;
        double PeakJerkPrevFx=0., PeakJerkFx=0., PeakJerkDrv=0., PeakJerkBrk=0., PeakJerkBlip=0., PeakJerkEng=0.;
        bool bRearLocked=false, bShifted=false, bShiftTriggered=false;
        double PrevRearAxG=0., PrevRearFx=0.;
        bool bHavePrev=false;
        int32 PrevGear=3;
        for (int32 K=0; K<70; ++K)
        {
            TourContact::FControls C;
            C.Steer=3.8;
            C.Brake=(K>=18) ? 0.25 : 0.0;
            C.Pedal=(K<18) ? 0.12 : 0.0;
            if (K==26)
            {
                C.ShiftRequest=-1;
                bShiftTriggered=true;
            }
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,Dt);
            const FVector Right=B.R.GetRightVector();
            const double LatG=FMath::Abs((Res.Force|Right)/(Gt3Prof.MassKg*FSpec::Gravity));
            const double RearFx=Res.Power.Wheel[2].Fx+Res.Power.Wheel[3].Fx;
            const double RearAxG=RearFx/(Gt3Prof.MassKg*FSpec::Gravity);
            const double RearQy=FMath::Max(FMath::Abs(Res.Power.Wheel[2].Qy),FMath::Abs(Res.Power.Wheel[3].Qy));
            if (K>=22 && K<=44)
            {
                MaxLatG=FMath::Max(MaxLatG,LatG);
                MaxQy=FMath::Max(MaxQy,RearQy);
            }
            if (VS.Gear==2 && PrevGear==3)
            {
                bShifted=true;
                const double Vrear=.5*(Res.Tires[2].SpeedMps+Res.Tires[3].SpeedMps);
                const double TargetRpm=(FMath::Abs(Vrear)/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[1]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
                EngageRpmErr=FMath::Abs(VS.EngineRpm-TargetRpm);
            }
            if (bShiftTriggered && K>=26 && K<=48 && bHavePrev)
            {
                const double Jerk=FMath::Abs(RearAxG-PrevRearAxG)/Dt;
                if (Jerk>PeakRearJerkGS)
                {
                    PeakRearJerkGS=Jerk;
                    PeakJerkFrame=K;
                    PeakJerkGear=VS.Gear;
                    PeakJerkPrevFx=PrevRearFx;
                    PeakJerkFx=RearFx;
                    PeakJerkDrv=Res.Power.Wheel[2].DriveN+Res.Power.Wheel[3].DriveN;
                    PeakJerkBrk=Res.Power.Wheel[2].BrakeN+Res.Power.Wheel[3].BrakeN;
                    PeakJerkBlip=VS.ShiftBlipTimer;
                    PeakJerkEng=VS.ShiftEngageTimer;
                }
            }
            if (bShiftTriggered && (Res.Power.Wheel[2].bWheelLocked || Res.Power.Wheel[3].bWheelLocked))
                bRearLocked=true;
            PrevRearAxG=RearAxG;
            PrevRearFx=RearFx;
            bHavePrev=true;
            PrevGear=VS.Gear;
        }
        Print(FString::Printf(TEXT("p1_p2 corner_3to2: shifted=%d latG=%.2f maxQy=%.2f rearJerk=%.2fg/s@K=%d(G%d prevFx=%.0f fx=%.0f drv=%.0f brk=%.0f blip=%.3f eng=%.3f) rpmErr=%.1f locked=%d"),
            int32(bShifted),MaxLatG,MaxQy,PeakRearJerkGS,PeakJerkFrame,PeakJerkGear,PeakJerkPrevFx,PeakJerkFx,PeakJerkDrv,PeakJerkBrk,PeakJerkBlip,PeakJerkEng,EngageRpmErr,int32(bRearLocked)));
        TestTrue(TEXT("P1/P2 corner 3->2 downshift completes at >=0.95g (|Qy|>=0.25) with rear jerk <=5.0 g/s, RPM err <90, no lockup"),
            bShifted && MaxLatG>=0.95 && MaxQy>=0.25 && PeakRearJerkGS<=5.0 && EngageRpmErr<90. && !bRearLocked);
    }

    // 2. P4: Continuous brake-priority ramp [0.04, 0.12] eliminates binary cutoff spikes.
    // Fixed Pedal = 0.50, Brake ramping from 0.25 -> 0.00 at 6/s:
    // Brake >= 0.12 keeps DriveN <= 0; transition is monotonic and peak longitudinal jerk <= 6.0 g/s;
    // bPhysicsCompat keeps legacy binary Brake > 0 cutoff.
    {
        TestTrue(TEXT("P4 named BrakePriorityStart=0.04 and BrakePriorityFull=0.12"),
            FMath::IsNearlyEqual(BrakePriorityStart,0.04,1e-9) &&
            FMath::IsNearlyEqual(BrakePriorityFull,0.12,1e-9));
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        VS.bManualShiftMode=true;
        TourContact::FBody B=MakeGt3Body(110./3.6);
        VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.;
        VS.EngineRpm=(B.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[2]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
        FBattery Pack;
        bool bZeroDriveAboveFull=true, bMonotonicDrive=true;
        double PrevDrive=-1.e9, PrevAxG=0., PeakJerkGS=0., MidRampDrive=0.;
        bool bHavePrev=false;
        for (int32 K=0; K<36; ++K)
        {
            const double Brake=FMath::Max(0.,0.25-6.0*K*Dt);
            TourContact::FControls C;
            C.Pedal=0.50;
            C.Brake=Brake;
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,Dt);
            const double DriveN=Res.Power.DriveN;
            if (Brake>=BrakePriorityFull+1e-6 && DriveN>1e-3) bZeroDriveAboveFull=false;
            if (Brake<BrakePriorityFull && Brake>BrakePriorityStart && DriveN>0.)
                MidRampDrive=FMath::Max(MidRampDrive,DriveN);
            if (K>4 && DriveN<PrevDrive-25.) bMonotonicDrive=false;
            const double AxG=Res.Force.X/(Gt3Prof.MassKg*FSpec::Gravity);
            if (K>4 && bHavePrev)
                PeakJerkGS=FMath::Max(PeakJerkGS,FMath::Abs(AxG-PrevAxG)/Dt);
            PrevDrive=DriveN;
            PrevAxG=AxG;
            bHavePrev=true;
        }
        // Verify compat mode retains binary cutoff for Brake = 0.02.
        FVehicleState VCompat; VCompat.ResetCompat();
        FBattery PackC;
        FContact CC[4];
        for (int32 I=0; I<4; ++I) CC[I]={6000.,30.,0.,true,1.,-1.};
        const FOutput CompatOut=Step(CC,30.,0.50,0.02,PackC,&VCompat,Dt);
        Print(FString::Printf(TEXT("p4 brake_priority: zeroAbove12=%d midRampDrive=%.1fN monotonic=%d peakJerk=%.2fg/s compatDrive=%.1fN"),
            int32(bZeroDriveAboveFull),MidRampDrive,int32(bMonotonicDrive),PeakJerkGS,CompatOut.DriveN));
        TestTrue(TEXT("P4 continuous [0.04,0.12] brake priority: DriveN<=0 above 0.12, smooth mid-ramp, monotonic, jerk<=6.0 g/s, compat binary"),
            bZeroDriveAboveFull && MidRampDrive>100. && bMonotonicDrive && PeakJerkGS<=6.0 && CompatOut.DriveN<=1e-6);
    }

    // 3. P2: Coasting & high-|Qy| (>=0.25) longitudinal relaxation is continuous (not bypassed in 1 substep)
    // and converges to steady-state CombinedForcesRequest.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        VS.bManualShiftMode=true;
        VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.; VS.EngineRpm=5200.;
        FBattery Pack;
        FContact C[4];
        for (int32 I=0; I<4; ++I) C[I]={3500.,28.,-0.06,true,1.,-1.}; // |Qy| ~ 0.48 >= 0.25
        // Settle initial positive drive state so RelaxKappa > 0.
        FOutput Settled;
        for (int32 K=0; K<60; ++K) Settled=Step(C,28.,0.60,0.,Pack,&VS,1./960.);
        const double InitKappaRL=VS.Tire[2].RelaxKappa;
        // Sudden lift to pure coasting (Pedal=0, Brake=0) at 28 m/s (> CoastRelaxResetSpeedMps):
        // RelaxKappa must relax smoothly over TauLong, NOT snap instantly on the first substep.
        const FOutput FirstCoast=Step(C,28.,0.,0.,Pack,&VS,1./960.);
        const double After1KappaRL=VS.Tire[2].RelaxKappa;
        FOutput SteadyCoast=FirstCoast;
        for (int32 K=0; K<80; ++K) SteadyCoast=Step(C,28.,0.,0.,Pack,&VS,1./960.);
        const double SteadyKappaRL=VS.Tire[2].RelaxKappa;
        const double JumpFrac=FMath::Abs(InitKappaRL-SteadyKappaRL)>1e-6
            ? FMath::Abs(After1KappaRL-InitKappaRL)/FMath::Abs(SteadyKappaRL-InitKappaRL) : 1.;
        Print(FString::Printf(TEXT("p2 coast_qy_relax: initK=%.5f after1=%.5f steady=%.5f jumpFrac=%.3f qy=%.2f"),
            InitKappaRL,After1KappaRL,SteadyKappaRL,JumpFrac,FMath::Abs(FirstCoast.Wheel[2].Qy)));
        TestTrue(TEXT("P2 coasting at |Qy|>=0.25 relaxes continuously via TauLong (no 1-substep snap)"),
            InitKappaRL>0.005 && SteadyKappaRL<0. && JumpFrac>0.005 && JumpFrac<0.50 &&
            FMath::Abs(FirstCoast.Wheel[2].Qy)>=0.25);
    }

    // 4. P3: Corner-braking vs corner-coasting auto-downshift guards (AutoDownLatGBrakeBypass = 0.16,
    // AutoDownHysteresisRpm = 250, AutoDownFirstGearRpm = 3500).
    // At |ay| > 1.0 g: coasting/final brake-release tail (Stop = 0.10 <= 0.16, RPM = 4000) stays in gear;
    // active corner-entry / trail braking (Stop = 0.25 > 0.16, RPM = 4150) downshifts cleanly
    // without stranding the car in 5th-6th gear; lugging (< 3500 rpm) always downshifts;
    // 2->1 downshift is reserved for < AutoDownFirstGearRpm (3500 rpm, ~52 km/h).
    {
        TestTrue(TEXT("P3 named AutoDownLatGBrakeBypass=0.16, AutoDownHysteresisRpm=250, and AutoDownFirstGearRpm=3500"),
            FMath::IsNearlyEqual(AutoDownLatGBrakeBypass,0.16,1e-9) &&
            FMath::IsNearlyEqual(AutoDownHysteresisRpm,250.,1e-9) &&
            FMath::IsNearlyEqual(AutoDownFirstGearRpm,3500.,1e-9));
        auto RunCornerAuto=[&](int32 StartGear,double Brake,double SpeedMps,double InitRpm) -> int32
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.Gear=StartGear; VS.PendingGear=StartGear; VS.ClutchEngagement=1.; VS.EngineRpm=InitRpm;
            VS.AssistLateralAccelMps2=11.0; // 1.12 g > AutoShiftLatGInhibitMps2 (8.5)
            FBattery Pack;
            FContact C[4];
            for (int32 I=0; I<4; ++I) C[I]={3500.,SpeedMps,0.,true,1.,-1.};
            for (int32 K=0; K<12; ++K)
            {
                VS.AssistLateralAccelMps2=11.0;
                Step(C,SpeedMps,0.,Brake,Pack,&VS,Dt);
            }
            return VS.PendingGear;
        };
        const int32 ReleaseTailGear=RunCornerAuto(3,0.10,25.,4000.);
        const int32 TrailBrakeGear=RunCornerAuto(3,0.25,26.,4150.);
        const int32 HeavyBrakeGear=RunCornerAuto(3,0.70,27.,4200.);
        const int32 LuggingGear=RunCornerAuto(3,0.0,21.,3200.);
        const int32 Sweeper2ndGear=RunCornerAuto(2,0.30,18.,4200.);
        const int32 Hairpin1stGear=RunCornerAuto(2,0.30,13.,3200.);
        Print(FString::Printf(TEXT("p3 corner_autodown: tail0.10->G%d trail0.25->G%d heavy0.70->G%d lug3200->G%d sweep2nd->G%d hairpin1st->G%d"),
            ReleaseTailGear,TrailBrakeGear,HeavyBrakeGear,LuggingGear,Sweeper2ndGear,Hairpin1stGear));
        TestTrue(TEXT("P3 high-lat-G inhibits release-tail (0.10) & 65 kph 2->1 shifts while allowing trail braking (0.25), heavy braking (0.70), lugging (<3500), and hairpin 2->1 (<3500)"),
            ReleaseTailGear==3 && TrailBrakeGear==2 && HeavyBrakeGear==2 && LuggingGear==2 &&
            Sweeper2ndGear==2 && Hairpin1stGear==1);
    }

    // 5. P3 + P5: AdvisoryShiftRequest via TourContact::FControls executes straight-line pre-downshift
    // without setting ManualShiftHoldTimer, and still respects OverRevGuardFrac = 0.96.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        TourContact::FBody B=MakeGt3Body(115./3.6);
        VS.Gear=4; VS.PendingGear=4; VS.ClutchEngagement=1.;
        VS.EngineRpm=(B.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[3]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
        FBattery Pack;
        for (int32 K=0; K<12; ++K)
        {
            TourContact::FControls C;
            C.Brake=0.60;
            if (K==0) C.AdvisoryShiftRequest=-1;
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,Dt);
        }
        const bool bAdvDownOk=(VS.Gear==3 && VS.ManualShiftHoldTimer==0.);
        // Over-rev guard check on AdvisoryShiftRequest: 220 km/h in 4th -> 3rd would exceed 96% redline.
        FVehicleState VOvr; VOvr.ApplyProfile(Gt3Prof);
        TourContact::FBody BOvr=MakeGt3Body(220./3.6);
        VOvr.Gear=4; VOvr.PendingGear=4; VOvr.ClutchEngagement=1.; VOvr.EngineRpm=7800.;
        FBattery PackO;
        TourContact::FControls COvr; COvr.Brake=0.5; COvr.AdvisoryShiftRequest=-1;
        TourContact::FResult ResO;
        // Use 1 substep so bOverRevProtected (which resets per substep) is inspected on the shift-request tick.
        TourContact::Solve(BOvr,COvr,PackO,1./960.,1,Flat,
            [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
            ResO,&VOvr);
        Print(FString::Printf(TEXT("p3_p5 advisory_shift: gear=%d manualHold=%.3f overRevProtected=%d overRevGear=%d"),
            VS.Gear,VS.ManualShiftHoldTimer,int32(VOvr.bOverRevProtected),VOvr.Gear));
        TestTrue(TEXT("P3/P5 AdvisoryShiftRequest shifts 4->3 with ManualShiftHoldTimer==0 and still obeys over-rev protection"),
            bAdvDownOk && VOvr.bOverRevProtected && VOvr.Gear==4);
    }

    // 6. P5: Controls.AeroDraft [0, 1] forwards cleanly to Vehicle->AeroDraft, scaling drag per
    // TourAero::FAeroMap::GT3Race() DraftingStrength = 0.36 while AeroDraft = 0.0 is bit-exact.
    {
        auto RunAeroDrag=[&](double Draft) -> double
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.bManualShiftMode=true;
            TourContact::FBody B=MakeGt3Body(240./3.6);
            VS.Gear=5; VS.PendingGear=5; VS.ClutchEngagement=1.; VS.EngineRpm=7600.;
            FBattery Pack;
            TourContact::FControls C; C.Pedal=1.0; C.AeroDraft=Draft;
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            return Res.Power.DragN;
        };
        const double DragClean=RunAeroDrag(0.0);
        const double DragDraft07=RunAeroDrag(0.7);
        const double DragDraft10=RunAeroDrag(1.0);
        const double Ratio07=DragClean>1e-6 ? DragDraft07/DragClean : 1.;
        const double ExpectedRatio07=1.-TourAero::FAeroMap::GT3Race().DraftingStrength*0.7;
        Print(FString::Printf(TEXT("p5 aero_draft: clean=%.1fN draft0.7=%.1fN (ratio=%.4f exp=%.4f) draft1.0=%.1fN"),
            DragClean,DragDraft07,Ratio07,ExpectedRatio07,DragDraft10));
        TestTrue(TEXT("P5 Controls.AeroDraft=0.7 scales GT3 drag by 1 - 0.36*0.7 (~0.748) monotonically"),
            DragClean>2000. && FMath::Abs(Ratio07-ExpectedRatio07)<0.015 && DragDraft10<DragDraft07);
    }

    // 7. G3 Fix: Full-throttle corner-exit kickdown guard (AutoDownThrottleInhibit = 0.35,
    // AutoDownPowerLugRpm = 2800). Prevents abrupt Gas=1.0 exit kickdowns at Brooklands/Vale (3rd)
    // and Stowe/Becketts (6th) while still allowing genuine severe-lugging recovery (<2800 rpm).
    {
        TestTrue(TEXT("G3 named AutoDownThrottleInhibit=0.35 and AutoDownPowerLugRpm=2800"),
            FMath::IsNearlyEqual(AutoDownThrottleInhibit,0.35,1e-9) &&
            FMath::IsNearlyEqual(AutoDownPowerLugRpm,2800.,1e-9));
        auto RunExitKickdown=[&](int32 StartGear,double SpeedMps,double InitRpm,double Pedal,double LatMps2) -> int32
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.Gear=StartGear; VS.PendingGear=StartGear; VS.ClutchEngagement=1.; VS.EngineRpm=InitRpm;
            FBattery Pack;
            FContact C[4];
            for (int32 I=0; I<4; ++I) C[I]={3500.,SpeedMps,0.,true,1.,-1.};
            for (int32 K=0; K<18; ++K)
            {
                VS.AssistLateralAccelMps2=LatMps2;
                Step(C,SpeedMps,Pedal,0.,Pack,&VS,Dt);
            }
            return VS.PendingGear;
        };
        const int32 BrooklandsExitGear=RunExitKickdown(3,86./3.6,4250.,1.0,4.5);
        const int32 StoweExitGear=RunExitKickdown(6,134./3.6,3950.,1.0,6.5);
        const int32 SevereLugRecoveryGear=RunExitKickdown(3,48./3.6,2500.,1.0,2.0);
        Print(FString::Printf(TEXT("g3 exit_kickdown_guard: brooklands3rd->G%d stowe6th->G%d severeLug2500->G%d"),
            BrooklandsExitGear,StoweExitGear,SevereLugRecoveryGear));
        TestTrue(TEXT("G3 full-throttle exit kickdown guard inhibits Brooklands 3->2 and Stowe 6->5 kickdowns while recovering severe lugging (<2800 rpm)"),
            BrooklandsExitGear==3 && StoweExitGear==6 && SevereLugRecoveryGear==2);
    }

    // 8. G3 Fix: Smooth post-downshift positive drive-torque re-application (DownshiftTorqueRampDurationS,
    // DownshiftMaxAccelRateMps3). Even when a power-on downshift DOES execute (severe lugging recovery
    // or manual paddle 3->2 at Gas=1.0), both blip unload and positive torque re-application stay <= 5.0 g/s.
    {
        TestTrue(TEXT("G3 named DownshiftTorqueRampDurationS=0.28 and DownshiftMaxAccelRateMps3=36.0"),
            FMath::IsNearlyEqual(DownshiftTorqueRampDurationS,0.280,1e-9) &&
            FMath::IsNearlyEqual(DownshiftMaxAccelRateMps3,36.0,1e-9));
        auto RunPowerDownshift=[&](double SpeedKph,bool bManualPaddle,double& OutPeakJerkGS,double& OutFinalDriveN,int32& OutGear)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.bManualShiftMode=bManualPaddle;
            TourContact::FBody B=MakeGt3Body(SpeedKph/3.6);
            VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.;
            VS.EngineRpm=(B.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[2]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
            if (!bManualPaddle) VS.ShiftCooldown=0.16; // let full-throttle 3rd-gear drive settle before auto lug-downshift fires
            FBattery Pack;
            OutPeakJerkGS=0.;
            OutFinalDriveN=0.;
            double PrevAxG=0.;
            bool bHavePrev=false;
            for (int32 K=0; K<55; ++K)
            {
                TourContact::FControls C;
                C.Pedal=1.0;
                if (bManualPaddle && K==10) C.ShiftRequest=-1;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                const double AxG=Res.Force.X/(Gt3Prof.MassKg*FSpec::Gravity);
                if (K>=8 && bHavePrev)
                    OutPeakJerkGS=FMath::Max(OutPeakJerkGS,FMath::Abs(AxG-PrevAxG)/Dt);
                PrevAxG=AxG;
                bHavePrev=true;
                OutFinalDriveN=Res.Power.DriveN;
            }
            OutGear=VS.Gear;
        };
        double LugPeakJerk=0., LugFinalDrive=0., ManPeakJerk=0., ManFinalDrive=0.;
        int32 LugGear=3, ManGear=3;
        RunPowerDownshift(48.,false,LugPeakJerk,LugFinalDrive,LugGear);
        RunPowerDownshift(86.,true,ManPeakJerk,ManFinalDrive,ManGear);
        Print(FString::Printf(TEXT("g3 post_downshift_pos_ramp: lug(48kph) G%d peakJerk=%.2fg/s finalDrv=%.0fN | man(86kph) G%d peakJerk=%.2fg/s finalDrv=%.0fN"),
            LugGear,LugPeakJerk,LugFinalDrive,ManGear,ManPeakJerk,ManFinalDrive));
        TestTrue(TEXT("G3 power-on 3->2 downshifts (lugging auto & full-throttle manual) complete into 2nd with smooth <=5.0 g/s ramp and full drive recovery"),
            LugGear==2 && LugPeakJerk<=5.0 && LugFinalDrive>7000. &&
            ManGear==2 && ManPeakJerk<=5.0 && ManFinalDrive>8000.);
    }

    // 9. G3 Fix: High Loop 3->2 low-RPM (~3500 rpm), high-lat-G (>=1.15 g), light-brake (0.07)
    // downshift stays <= 5.0 g/s past ShiftEngageTimer expiry (DownshiftSyncDurationS prevents
    // the post-engagement negative clutch torque cliff that caused 7.6 g/s in fca4e2b).
    {
        TestTrue(TEXT("G3 named DownshiftSyncDurationS=0.18"),
            FMath::IsNearlyEqual(DownshiftSyncDurationS,0.180,1e-9));
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        TourContact::FBody B=MakeGt3Body(74./3.6);
        VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.;
        VS.EngineRpm=(B.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[2]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
        VS.ShiftCooldown=0.25; // let high lateral-G (>=1.15 g) build before lugging 3->2 auto-downshift fires
        FBattery Pack;
        double PeakRearJerkGS=0., PeakBodyJerkGS=0., ShiftLatG=0.;
        TArray<double> RearAxHist, BodyAxHist;
        RearAxHist.Reserve(90);
        BodyAxHist.Reserve(90);
        bool bShifted=false;
        int32 PrevGear=3, ShiftFrame=-1;
        for (int32 K=0; K<90; ++K)
        {
            TourContact::FControls C;
            C.Steer=7.2;
            C.Brake=(K>=14) ? 0.07 : 0.0;
            C.Pedal=0.0;
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,Dt);
            const FVector Fwd=B.R.GetForwardVector();
            const FVector Right=B.R.GetRightVector();
            const double LatG=FMath::Abs((Res.Force|Right)/(Gt3Prof.MassKg*FSpec::Gravity));
            const double BodyAxG=(Res.Force|Fwd)/(Gt3Prof.MassKg*FSpec::Gravity);
            const double RearAxG=(Res.Power.Wheel[2].Fx+Res.Power.Wheel[3].Fx)/(Gt3Prof.MassKg*FSpec::Gravity);
            if (VS.Gear==2 && PrevGear==3) { bShifted=true; ShiftFrame=K; ShiftLatG=LatG; }
            RearAxHist.Add(RearAxG);
            BodyAxHist.Add(BodyAxG);
            PrevGear=VS.Gear;
        }
        if (ShiftFrame>=0)
        {
            const int32 Lo=FMath::Max(1,ShiftFrame-5);
            const int32 Hi=FMath::Min(RearAxHist.Num()-1,ShiftFrame+15);
            for (int32 K=Lo; K<=Hi; ++K)
            {
                PeakRearJerkGS=FMath::Max(PeakRearJerkGS,FMath::Abs(RearAxHist[K]-RearAxHist[K-1])/Dt);
                PeakBodyJerkGS=FMath::Max(PeakBodyJerkGS,FMath::Abs(BodyAxHist[K]-BodyAxHist[K-1])/Dt);
            }
        }
        Print(FString::Printf(TEXT("g3 loop_3to2: shifted=%d@K=%d shiftLatG=%.2f rearJerk=%.2fg/s bodyJerk=%.2fg/s"),
            int32(bShifted),ShiftFrame,ShiftLatG,PeakRearJerkGS,PeakBodyJerkGS));
        TestTrue(TEXT("G3 High Loop 3->2 low-RPM high-lat-G downshift completes past engagement with rear & body jerk <=5.0 g/s"),
            bShifted && ShiftLatG>=1.10 && PeakRearJerkGS<=5.0 && PeakBodyJerkGS<=5.0);
    }

    return true;
}
#endif
