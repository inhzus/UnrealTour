#include "TourAssists.h"
#include "TourBrakeController.h"
#include "TourBrakeModes.h"
#include "TourBrakePlanner.h"
#include "TourContact.h"
#include "TourContactSim.h"
#include "TourDrivetrain.h"
#include "TourSteering.h"
#include "UltraDrive.h"
#include "../TourCarBody.h"
#include "../TourVehicleRegistry.h"
#include "../../TourManual.h"
#include "../../TourSettings.h"
#include "../../Audio/TourSound.h"
#include "../../Camera/TourChaseCamera.h"
#include "../../Track/CircuitLayout.h"
#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSteeringHandlingAcceptanceTest,"UnrealTour.Drive.SteeringHandlingAcceptance",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourSteeringHandlingAcceptanceTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[](const FString& T){ UE_LOG(LogTemp,Display,TEXT("TOUR HANDLING %s"),*T); };
    const double Dt=1./60.;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeGt3Body=[&](double SpeedMps)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50); B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector; B.R=FQuat::Identity;
        B.MassKg=Gt3Prof.MassKg;
        B.Moment=FVector(800.,2400.,2808.);
        B.Gravity=-9.81;
        return B;
    };

    // 1. Simulated input paths: Keyboard (digital), Gamepad (analog quadratic mix),
    //    Wheel (simulated direct linear analog; hardware limitation: no physical FFB wheel attached).
    struct FInputProfile { const TCHAR* Name; bool bDigital; TourSteering::FInputFilter Filter; };
    TourSteering::FInputFilter KbF; KbF.Deadzone=.11; KbF.QuadraticMix=.48;
    TourSteering::FInputFilter PadF; PadF.Deadzone=.11; PadF.QuadraticMix=.48;
    TourSteering::FInputFilter WhlF; WhlF.Deadzone=0.; WhlF.QuadraticMix=0.; WhlF.WheelRatePerS=18.; WhlF.ReturnRatePerS=18.;
    const FInputProfile Profiles[]={
        {TEXT("keyboard_sim"), true,  KbF},
        {TEXT("gamepad_sim"),  false, PadF},
        {TEXT("wheel_sim"),    false, WhlF},
    };
    const double PeakAlphaDeg=FMath::RadiansToDegrees(TourTire::FParams{}.PeakSlipAngle);
    for (const auto& P : Profiles)
    {
        // A. Low-speed (30 km/h = 8.33 m/s): lock acquisition time, return time, turning radius.
        const double Vlow=30./3.6;
        const double LimitLow=TourSteering::PhysicalSteerLimitDeg(Vlow,Gt3Prof.WheelbaseM,26.,PeakAlphaDeg,2.05*9.81);
        float Norm=0.f;
        double LockTimeS=0., ReturnTimeS=0.;
        for (int32 K=1; K<=120; ++K)
        {
            Norm=TourDrive::ManualSteer(Norm,1.f,float(Dt),P.bDigital,P.Filter);
            if (LockTimeS==0. && Norm>=.95f) LockTimeS=K*Dt;
        }
        bool bReturnOvershoot=false;
        for (int32 K=1; K<=120; ++K)
        {
            Norm=TourDrive::ManualSteer(Norm,0.f,float(Dt),P.bDigital,P.Filter);
            if (Norm<-1e-4f) bReturnOvershoot=true;
            if (ReturnTimeS==0. && Norm<=.05f) ReturnTimeS=K*Dt;
        }
        // Steady-state 30 km/h turning radius at 60% lock.
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        TourContact::FBody B=MakeGt3Body(Vlow);
        FBattery Pack;
        double SteadyYaw=0., SteadyLatG=0.;
        for (int32 K=0; K<180; ++K)
        {
            const double SpeedNow=B.V.Size2D();
            const double Pedal=FMath::Clamp(.18+(Vlow-SpeedNow)*.15,0.,1.);
            TourContact::FControls C; C.Pedal=Pedal; C.Steer=.6*LimitLow;
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,Dt);
            if (K>=120) { SteadyYaw=FMath::Abs(B.W.Z); SteadyLatG=FMath::Abs(B.W.Z*B.V.Size2D())/9.81; }
        }
        const double TurnRadiusM=SteadyYaw>1e-3 ? B.V.Size2D()/SteadyYaw : 999.;
        Print(FString::Printf(TEXT("path=%s 30kph limit=%.2fdeg lock95=%.3fs ret05=%.3fs overshoot=%d R=%.2fm latG=%.2f"),
            P.Name,LimitLow,LockTimeS,ReturnTimeS,int32(bReturnOvershoot),TurnRadiusM,SteadyLatG));
        const double LockLimitS=P.bDigital ? .65 : .35;
        TestTrue(FString::Printf(TEXT("%s low-speed lock (<%.2fs), clean return (<0.35s, no overshoot), usable turning radius (<15m)"),P.Name,LockLimitS),
            LockTimeS>0.&&LockTimeS<LockLimitS&&ReturnTimeS>0.&&ReturnTimeS<.35&&!bReturnOvershoot&&TurnRadiusM>4.&&TurnRadiusM<15.);

        // B. High-speed lane change (+cmd -> -cmd -> 0) & stability at 120, 200, 250 km/h.
        // Direct linear wheel uses 0.25 (~30 deg steering wheel) at 250 km/h; keyboard/gamepad use 0.35.
        for (double Kph : {120., 200., 250.})
        {
            const double Vhi=Kph/3.6;
            const float PulseAmp=(!P.bDigital && P.Filter.QuadraticMix==0. && Kph>=240.) ? .20f : .35f;
            FVehicleState VHi; VHi.ApplyProfile(Gt3Prof);
            TourContact::FBody BH=MakeGt3Body(Vhi);
            FBattery PackH;
            float CurNorm=0.f;
            double PeakYawDps=0., FinalYawDps=0., PeakFfb=0., MaxSlipDeg=0.;
            int32 SignFlipsAfterZero=0;
            double PrevYaw=0.;
            for (int32 K=0; K<240; ++K)
            {
                const double T=K*Dt;
                const float RawCmd=T<.40 ? PulseAmp : (T<.80 ? -PulseAmp : 0.f);
                const float Cmd=P.bDigital ? RawCmd : float(TourSteering::ApplyCurve(RawCmd,P.Filter));
                const double Lim=TourSteering::PhysicalSteerLimitDeg(BH.V.Size2D(),Gt3Prof.WheelbaseM,26.,PeakAlphaDeg,2.05*9.81);
                CurNorm=TourDrive::ManualSteer(CurNorm,Cmd,float(Dt),P.bDigital,P.Filter);
                TourContact::FControls C; C.Pedal=.45; C.Steer=CurNorm*Lim;
                TourContact::FResult Res;
                TourContact::Solve(BH,C,PackH,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VHi);
                BH.Advance(Res.Force,Res.Torque,Dt);
                const double YawDps=FMath::RadiansToDegrees(BH.W.Z);
                PeakYawDps=FMath::Max(PeakYawDps,FMath::Abs(YawDps));
                PeakFfb=FMath::Max(PeakFfb,FMath::Abs(Res.Power.FfbNormalized));
                MaxSlipDeg=FMath::Max(MaxSlipDeg,FMath::RadiansToDegrees(FMath::Abs(VHi.AssistSideslipRad)));
                if (T>=1.20 && PrevYaw*YawDps<0. && FMath::Abs(YawDps)>1.0) ++SignFlipsAfterZero;
                PrevYaw=YawDps;
                if (K==239) FinalYawDps=FMath::Abs(YawDps);
            }
            Print(FString::Printf(TEXT("path=%s %.0fkph lane-change peakYaw=%.1fdps finalYaw=%.2fdps maxSlip=%.2fdeg flips=%d peakFfb=%.3f"),
                P.Name,Kph,PeakYawDps,FinalYawDps,MaxSlipDeg,SignFlipsAfterZero,PeakFfb));
            TestTrue(FString::Printf(TEXT("%s %.0fkph lane change is responsive, damped (<2.5 dps settled) with no overcorrection/spin"),P.Name,Kph),
                PeakYawDps>3.&&PeakYawDps<65.&&FinalYawDps<2.5&&MaxSlipDeg<15.&&SignFlipsAfterZero<=1&&PeakFfb>0.01);
        }
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3LimitAndTransientsTest,"UnrealTour.Drive.GT3LimitAndTransients",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourGT3LimitAndTransientsTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[](const FString& T){ UE_LOG(LogTemp,Display,TEXT("TOUR GT3LIMIT %s"),*T); };
    const double Dt=1./60.;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeGt3Body=[&](double SpeedMps)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50); B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector; B.R=FQuat::Identity;
        B.MassKg=Gt3Prof.MassKg;
        B.Moment=FVector(800.,2400.,2808.);
        B.Gravity=-9.81;
        return B;
    };

    // 1. Tire Fy vs slip angle curve across peak (0..22 deg) on GT3 slick (3500 N load).
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        const auto& TP=VS.Params;
        double PeakFy=0., PeakDeg=0., Fy14=0., Fy20=0.;
        for (int32 Deg=1; Deg<=22; ++Deg)
        {
            TourTire::FInputs In;
            In.LoadN=3500.; In.ForwardSpeed=40.; In.SlipRatio=0.;
            In.SlipAngle=FMath::DegreesToRadians(double(Deg));
            In.GripScale=1.; In.Surface=TourTire::ESurface::DryAsphalt;
            const auto O=TourTire::Evaluate(In,TP,TourTire::ECombinedMode::FrictionEllipse);
            const double FyAbs=FMath::Abs(O.Fy);
            if (FyAbs>PeakFy) { PeakFy=FyAbs; PeakDeg=double(Deg); }
            if (Deg==14) Fy14=FyAbs;
            if (Deg==20) Fy20=FyAbs;
        }
        Print(FString::Printf(TEXT("tire_curve peak_deg=%.1f peak_Fy=%.1fN Fy14=%.1fN (%.3f) Fy20=%.1fN (%.3f)"),
            PeakDeg,PeakFy,Fy14,Fy14/FMath::Max(1.,PeakFy),Fy20,Fy20/FMath::Max(1.,PeakFy)));
        TestTrue(TEXT("GT3 slick peaks at 6-9 deg and drops progressively past peak (<=0.82 at 20 deg)"),
            PeakDeg>=6.&&PeakDeg<=9.&&Fy14<PeakFy*.90&&Fy20<Fy14&&Fy20<PeakFy*.82);
    }

    // 2. GT3 straight braking calibration: 200->0 and 100->0 km/h (compare vs real GT3 100-115 m @ 200->0).
    {
        auto RunGt3Stop=[&](double StartKph)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.Gear=(StartKph>150.) ? 4 : 2;
            VS.PendingGear=VS.Gear;
            VS.ClutchEngagement=1.;
            const double WheelRadS=(StartKph/3.6)/FMath::Max(.1,Gt3Prof.WheelRadiusM);
            const double TotalRatio=Gt3Prof.GearRatios[VS.Gear]*Gt3Prof.FinalDrive;
            VS.EngineRpm=FMath::Clamp(WheelRadS*TotalRatio*60./(2.*UE_DOUBLE_PI),Gt3Prof.IdleRpm,Gt3Prof.RedlineRpm);
            TourContact::FBody B=MakeGt3Body(StartKph/3.6);
            FBattery Pack;
            const double X0=B.X.X;
            double PeakDecelG=0., MaxPitchDeg=0., MaxFL=0., MinRL=1e9;
            for (int32 K=0; K<600 && B.V.X>.1; ++K)
            {
                const double Vx0=B.V.X;
                TourContact::FControls C; C.Brake=1.;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                const double DecelG=(Vx0-B.V.X)/(Dt*9.81);
                PeakDecelG=FMath::Max(PeakDecelG,DecelG);
                const double PitchDeg=FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(B.R.GetForwardVector().Z,-1.,1.)));
                MaxPitchDeg=FMath::Min(MaxPitchDeg,PitchDeg);
                MaxFL=FMath::Max(MaxFL,Res.Tires[0].LoadN);
                MinRL=FMath::Min(MinRL,Res.Tires[2].LoadN);
            }
            Print(FString::Printf(TEXT("brake_stop %.0f->0 dist=%.2fm peakG=%.2fg minPitch=%.2fdeg maxFL=%.0fN minRL=%.0fN"),
                StartKph,B.X.X-X0,PeakDecelG,MaxPitchDeg,MaxFL,MinRL));
            return B.X.X-X0;
        };
        const double D100=RunGt3Stop(100.);
        const double D200=RunGt3Stop(200.);
        TestTrue(TEXT("GT3 100->0 (26-29 m) and 200->0 (95-108 m) match real FIA GT3 Pirelli P Zero DHE slick braking band"),
            D100>=26.&&D100<=29.&&D200>=95.&&D200<=108.);
    }

    // 3. Grip breakaway, spin/oversteer, countersteer & recovery: Assists ON vs OFF.
    // Enter a high-speed turn at 130 km/h (2nd/3rd gear), stab full RWD throttle to
    // provoke rear breakaway, then apply proportional countersteer + lift to recover.
    {
        auto RunBreakaway=[&](bool bAssistsOn)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            if (!bAssistsOn)
            {
                VS.AssistConfig.TcLevel=0.;
                VS.AssistConfig.EscLevel=0.;
                VS.AssistConfig.VectorLevel=0.;
                VS.AssistConfig.LaunchLevel=0.;
            }
            TourContact::FBody B=MakeGt3Body(130./3.6);
            VS.Gear=2; VS.PendingGear=2; VS.EngineRpm=6800.; VS.ClutchEngagement=1.;
            FBattery Pack;
            double PeakYawDps=0., PeakSlipDeg=0., RecoveryTimeS=-1., MaxRearSlipRatio=0.;
            bool bBrokeAway=false;
            for (int32 K=0; K<300; ++K)
            {
                const double T=K*Dt;
                const double YawDps=FMath::RadiansToDegrees(B.W.Z);
                const double SideslipDeg=FMath::RadiansToDegrees(FMath::Atan2(B.V|B.R.GetRightVector(),FMath::Max(1.,B.V|B.R.GetForwardVector())));
                double SteerDeg=0., Pedal=0.;
                if (T<.5) { SteerDeg=7.5; Pedal=.45; }
                else if (T<1.3) { SteerDeg=8.5; Pedal=1.0; } // provoke RWD power oversteer
                else
                {
                    // Driver countersteer + partial throttle lift to catch slide
                    SteerDeg=FMath::Clamp(-0.9*SideslipDeg-0.18*YawDps,-14.,14.);
                    Pedal=.25;
                }
                TourContact::FControls C; C.Pedal=Pedal; C.Steer=SteerDeg;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                PeakYawDps=FMath::Max(PeakYawDps,FMath::Abs(YawDps));
                PeakSlipDeg=FMath::Max(PeakSlipDeg,FMath::Abs(SideslipDeg));
                MaxRearSlipRatio=FMath::Max(MaxRearSlipRatio,FMath::Max(FMath::Abs(Res.Power.Wheel[2].WheelSlipMeasured),FMath::Abs(Res.Power.Wheel[3].WheelSlipMeasured)));
                if (T>=.5 && T<1.3 && FMath::Abs(SideslipDeg)>3.5) bBrokeAway=true;
                if (T>=1.3 && RecoveryTimeS<0. && FMath::Abs(SideslipDeg)<2.5 && FMath::Abs(YawDps)<8.)
                    RecoveryTimeS=T-1.3;
            }
            Print(FString::Printf(TEXT("breakaway assists=%d peakYaw=%.1fdps peakSlip=%.2fdeg rearKappa=%.3f broke=%d recover=%.2fs"),
                int32(bAssistsOn),PeakYawDps,PeakSlipDeg,MaxRearSlipRatio,int32(bBrokeAway),RecoveryTimeS));
            return TPair<double,double>(PeakSlipDeg,RecoveryTimeS);
        };
        const auto On=RunBreakaway(true);
        const auto Off=RunBreakaway(false);
        TestTrue(TEXT("Assists-OFF produces larger rear breakaway slip than Assists-ON and countersteer recovers cleanly"),
            Off.Key>On.Key+1.0 && Off.Value>=0. && Off.Value<2.5 && On.Value>=0. && On.Value<2.0);
    }

    // 4. Chassis transients: (a) trail braking into turn, (b) mid-corner lift, (c) corner-exit power-on.
    {
        auto RunTransient=[&](const TCHAR* Name,double SpeedKph,double SteerDeg,
            double Pedal0,double Brake0,double Pedal1,double Brake1)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.AssistConfig.TcLevel=0.; VS.AssistConfig.EscLevel=0.; // measure pure chassis physics
            TourContact::FBody B=MakeGt3Body(SpeedKph/3.6);
            VS.Gear=3; VS.PendingGear=3; VS.EngineRpm=6500.; VS.ClutchEngagement=1.;
            FBattery Pack;
            double Yaw0=0., LatG0=0., Pitch0=0., Roll0=0., FL0=0., RL0=0.;
            double Yaw1=0., LatG1=0., Pitch1=0., Roll1=0., FL1=0., RL1=0.;
            for (int32 K=0; K<150; ++K)
            {
                const double T=K*Dt;
                const bool bPhase1=T>=1.0;
                TourContact::FControls C;
                C.Steer=SteerDeg;
                C.Pedal=bPhase1 ? Pedal1 : Pedal0;
                C.Brake=bPhase1 ? Brake1 : Brake0;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                const double YawDps=FMath::RadiansToDegrees(B.W.Z);
                const double LatG=FMath::Abs(B.W.Z*B.V.Size2D())/9.81;
                const double PitchDeg=FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(B.R.GetForwardVector().Z,-1.,1.)));
                const double RollDeg=FMath::RadiansToDegrees(FMath::Atan2(-B.R.GetRightVector().Z,FMath::Max(.1,B.R.GetUpVector().Z)));
                if (K==58) { Yaw0=YawDps; LatG0=LatG; Pitch0=PitchDeg; Roll0=RollDeg; FL0=Res.Tires[0].LoadN; RL0=Res.Tires[2].LoadN; }
                if (K==85) { Yaw1=YawDps; LatG1=LatG; Pitch1=PitchDeg; Roll1=RollDeg; FL1=Res.Tires[0].LoadN; RL1=Res.Tires[2].LoadN; }
            }
            const double FrontShare0=FL0/FMath::Max(1.,FL0+RL0);
            const double FrontShare1=FL1/FMath::Max(1.,FL1+RL1);
            Print(FString::Printf(TEXT("transient=%s yaw=%.1f->%.1fdps latG=%.2f->%.2fg pitch=%.2f->%.2fdeg roll=%.2f->%.2fdeg FL=%.0f->%.0fN RL=%.0f->%.0fN frontShare=%.3f->%.3f"),
                Name,Yaw0,Yaw1,LatG0,LatG1,Pitch0,Pitch1,Roll0,Roll1,FL0,FL1,RL0,RL1,FrontShare0,FrontShare1));
            return TPair<double,double>(FrontShare1-FrontShare0, Pitch1-Pitch0);
        };
        const auto Trail=RunTransient(TEXT("trail_brake"),160.,5.5, 0.4,0.0, 0.0,0.45);
        const auto Lift =RunTransient(TEXT("mid_lift"),   150.,5.5, 0.85,0.0, 0.0,0.0);
        const auto Exit =RunTransient(TEXT("corner_exit"),120.,5.5, 0.15,0.0, 1.0,0.0);
        // Trail braking & mid-corner lift shift front load share forward and pitch nose down;
        // corner-exit full power shifts load rearward and pitches nose up (scaled for real GT3 82/88 kN/m race springs + 18% anti-dive).
        TestTrue(TEXT("Trail braking shifts load forward and pitches nose down"),Trail.Key>.04&&Trail.Value<-.22);
        TestTrue(TEXT("Mid-corner throttle lift shifts front load share forward and tucks nose"),Lift.Key>.004&&Lift.Value<-.08);
        TestTrue(TEXT("Corner-exit full power shifts load rearward and squats rear"),Exit.Key<-.02&&Exit.Value>.12);
    }

    // 5. Racing-line Abbey cue accuracy (TourManual::FBrakeCueConfig::RacingLineHalfWidthM).
    {
        TourBrakePlanner::FBrakeEnvelope Gt3Env=TourBrakePlanner::FBrakeEnvelope::GT3Race();
        Gt3Env.MassKg=1300.; Gt3Env.BaseClA=2.40; Gt3Env.BaseCdA=0.95;
        TourDrive::FBrakeCue CueLine, CueCenter;
        TourDrive::FBrakeCueConfig CenterOnly; CenterOnly.RacingLineHalfWidthM=0.;
        CueLine.Update(16000.,589092.,0.,65.,14.1,0.,&Gt3Env);
        CueCenter.Update(16000.,589092.,0.,65.,14.1,0.,&Gt3Env,CenterOnly);
        Print(FString::Printf(TEXT("abbey_cue racing_line=%.1fkph (margin=%.1fm) vs centerline=%.1fkph (margin=%.1fm)"),
            CueLine.TargetKph,CueLine.MarginM,CueCenter.TargetKph,CueCenter.MarginM));
        TestTrue(TEXT("Racing-line widening raises FIA-aligned Abbey T1 cue into realistic 142-165 kph range"),
            CueLine.Turn==1&&CueLine.TargetKph>142.&&CueLine.TargetKph<165.&&CueLine.TargetKph>CueCenter.TargetKph+10.);
    }

    // 6. Step 6 live-driving subsystem coupling: tire thermal/wear evolution (cold warmup +
    //    wheelspin overheat/wear) and GT3 aero ride-height/pitch/roll/yaw sensitivity.
    {
        // A. Cold GT3 slicks (45 C) start with reduced grip and warm up under load/slip;
        //    sustained TC-off wheelspin heats tread above optimal window and advances wear.
        FVehicleState VCold; VCold.ApplyProfile(Gt3Prof);
        for (int32 I=0; I<4; ++I) { VCold.Tire[I].TreadC=45.; VCold.Tire[I].CarcassC=45.; }
        TourContact::FBody BC=MakeGt3Body(40.);
        FBattery PackC;
        TourContact::FControls CC; CC.Pedal=.75; CC.Steer=5.5;
        TourContact::FResult R0;
        TourContact::Solve(BC,CC,PackC,Dt,16,Flat,
            [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
            R0,&VCold);
        const double ColdMu=R0.Power.Wheel[0].MuScale;
        const double ColdTemp=R0.Power.Wheel[0].TempC;
        TourContact::FResult RLast;
        for (int32 K=0; K<480; ++K)
        {
            TourContact::FResult StepRes;
            TourContact::Solve(BC,CC,PackC,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                StepRes,&VCold);
            BC.Advance(StepRes.Force,StepRes.Torque,Dt);
            RLast=StepRes;
        }
        const double WarmTemp=RLast.Power.Wheel[0].TempC;
        const double WarmMu=RLast.Power.Wheel[0].MuScale;
        const double WearAfter=RLast.Power.Wheel[0].Wear;
        Print(FString::Printf(TEXT("tire_thermal cold=%.1fC (mu=%.3f) -> warm=%.1fC (mu=%.3f) wear=%.5f"),
            ColdTemp,ColdMu,WarmTemp,WarmMu,WearAfter));
        TestTrue(TEXT("Cold GT3 slicks start below peak grip, warm up in live driving, and accumulate wear"),
            ColdMu<.95&&WarmTemp>ColdTemp+1.5&&WarmMu>ColdMu&&WearAfter>0.);

        // B. GT3 live aero coupling: braking dive shifts CoP forward; cornering roll shifts
        //    outer-vs-inner wheel downforce; high-speed sideslip generates restoring aero yaw moment.
        FVehicleState VA; VA.ApplyProfile(Gt3Prof);
        TourContact::FBody BA=MakeGt3Body(65.); // 234 km/h
        FBattery PackA;
        TourContact::FResult RLevel, RBrake, RTurn;
        TourContact::FControls CLevel; CLevel.Pedal=.5;
        TourContact::Solve(BA,CLevel,PackA,Dt,16,Flat,
            [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
            RLevel,&VA);
        TourContact::FControls CBrake; CBrake.Brake=1.;
        for (int32 K=0; K<18; ++K)
        {
            TourContact::FResult StepRes;
            TourContact::Solve(BA,CBrake,PackA,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                StepRes,&VA);
            BA.Advance(StepRes.Force,StepRes.Torque,Dt);
            RBrake=StepRes;
        }
        TourContact::FBody BT=MakeGt3Body(65.);
        BT.V.Y=6.5; // ~5.7 deg sideslip to right
        FVehicleState VT; VT.ApplyProfile(Gt3Prof);
        TourContact::FControls CTurn; CTurn.Pedal=.5; CTurn.Steer=4.;
        for (int32 K=0; K<18; ++K)
        {
            TourContact::FResult StepRes;
            TourContact::Solve(BT,CTurn,PackA,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                StepRes,&VT);
            BT.Advance(StepRes.Force,StepRes.Torque,Dt);
            RTurn=StepRes;
        }
        Print(FString::Printf(TEXT("aero_coupling cop_level=%.3fm cop_brake=%.3fm roll_dDown=%.1fN sideN=%.1fN yawNm=%.1fNm"),
            RLevel.Power.AeroCopFromFrontM,RBrake.Power.AeroCopFromFrontM,
            FMath::Abs(RTurn.Power.AeroWheelDownN[0]-RTurn.Power.AeroWheelDownN[1]),
            RTurn.Power.AeroSideN,RTurn.Power.AeroYawMomentNm));
        TestTrue(TEXT("Braking dive shifts GT3 aero CoP forward and cornering roll/yaw couple into wheel downforce and restoring moment"),
            RBrake.Power.AeroCopFromFrontM<RLevel.Power.AeroCopFromFrontM-.01&&
            FMath::Abs(RTurn.Power.AeroWheelDownN[0]-RTurn.Power.AeroWheelDownN[1])>25.&&
            FMath::Abs(RTurn.Power.AeroSideN)>100.&&FMath::Abs(RTurn.Power.AeroYawMomentNm)>10.);
    }
    return true;
}
#endif
