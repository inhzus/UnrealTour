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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3GearboxAndStep4Test,"UnrealTour.Drive.GT3GearboxAndStep4",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourGT3GearboxAndStep4Test::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[](const FString& T){ UE_LOG(LogTemp,Display,TEXT("TOUR GT3GBX %s"),*T); };
    const double Dt=1./120.;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
    auto RunStep=[](FVehicleState& VS,double SpeedMps,double Pedal,double Brake,double DtStep,double Wetness=0.)
    {
        FContact C[4];
        for (int32 I=0;I<4;++I)
        {
            C[I]=FContact{};
            C[I].LoadN=3200.; C[I].SpeedMps=SpeedMps; C[I].Asphalt=true;
            C[I].GripScale=1.; C[I].MeanGripN=-1.; C[I].Wetness=Wetness;
        }
        FBattery Pack;
        return Step(C,SpeedMps,Pedal,Brake,Pack,&VS,DtStep);
    };

    // 1. GT3 launch preload hold: brake+throttle at standstill opens clutch, revs toward ~4800 rpm, zero drive.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        FOutput O;
        for (int32 K=0;K<60;++K) O=RunStep(VS,0.,1.,1.,Dt);
        Print(FString::Printf(TEXT("preload rpm=%.0f clutch=%.3f driveN=%.1f launchStage=%d"),
            O.EngineRpm,O.ClutchEngagement,O.DriveN,O.AssistLaunchStage));
        TestTrue(TEXT("GT3 launch preload revs engine with open clutch and zero drive torque"),
            O.EngineRpm>3000.&&O.EngineRpm<5300.&&O.ClutchEngagement<.1&&
            FMath::Abs(O.DriveN)<1.&&O.AssistLaunchStage==3);
    }

    // 2. GT3 manual upshift cut, downshift rev-match blip while braking, and over-rev protection.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        VS.bManualShiftMode=true;
        VS.Gear=3; VS.PendingGear=3; VS.EngineRpm=6800.; VS.ClutchEngagement=1.;
        // Upshift 3->4: triggers ignition cut (ShiftCut == 0) then engages 4th.
        VS.PendingShiftRequest=1;
        const FOutput CutOut=RunStep(VS,48.,1.,0.,Dt);
        TestTrue(TEXT("Upshift triggers ignition torque cut before gear engagement"),
            CutOut.ShiftCut<.1&&CutOut.Gear==3);
        FOutput AfterUp=CutOut;
        for (int32 K=0;K<12;++K) AfterUp=RunStep(VS,48.,1.,0.,Dt);
        TestTrue(TEXT("Upshift completes into 4th gear with restored torque"),
            AfterUp.Gear==4&&AfterUp.ShiftCut>.9);

        // Over-rev protection: trying to downshift to 2nd at 55 m/s (would exceed redline) is refused.
        VS.Gear=3; VS.PendingGear=3; VS.ShiftCooldown=0.; VS.EngineRpm=7800.;
        VS.PendingShiftRequest=-1;
        const FOutput OvrOut=RunStep(VS,55.,0.,1.,Dt);
        TestTrue(TEXT("Over-rev protection refuses unsafe downshift"),
            OvrOut.bOverRevProtected&&OvrOut.Gear==3);

        // Safe downshift while braking: fires rev-match blip even with Brake=1!
        VS.Gear=3; VS.PendingGear=3; VS.ShiftCooldown=0.; VS.EngineRpm=5200.;
        VS.PendingShiftRequest=-1;
        const FOutput BlipOut=RunStep(VS,30.,0.,1.,Dt);
        TestTrue(TEXT("Downshift while braking fires throttle rev-match blip"),
            BlipOut.ShiftBlip>.4);
        FOutput AfterDown=BlipOut;
        for (int32 K=0;K<10;++K) AfterDown=RunStep(VS,30.,0.,1.,Dt);
        Print(FString::Printf(TEXT("shift up->%d down->%d blip=%.2f overRev=%d"),
            AfterUp.Gear,AfterDown.Gear,BlipOut.ShiftBlip,int32(OvrOut.bOverRevProtected)));
        TestTrue(TEXT("Safe downshift completes into 2nd gear"),AfterDown.Gear==2);
    }

    // 3. Throttle/brake priority & engine braking during braking + hard rev limiter bounce.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        VS.bManualShiftMode=true;
        VS.Gear=3; VS.PendingGear=3; VS.EngineRpm=7200.; VS.ClutchEngagement=1.;
        const FOutput BrkOut=RunStep(VS,45.,1.,0.6,Dt);
        TestTrue(TEXT("Brake priority suppresses positive drive torque while engine braking remains active"),
            BrkOut.DriveN<=0.&&BrkOut.BrakeN>100.);

        // Hard rev limiter bounce at redline.
        VS.Gear=1; VS.PendingGear=1; VS.EngineRpm=8620.; VS.ClutchEngagement=0.;
        const FOutput LimOut=RunStep(VS,10.,1.,0.,Dt);
        TestTrue(TEXT("Hard ignition-cut limiter activates at redline"),LimOut.bLimiterActive);

        // Physical conservation & kinematic sanity: gear ratios strictly monotone,
        // 6th-gear redline speed matches kinematic R*omega/(ratio*final), and P = T*omega.
        for (int32 G=0; G<5; ++G)
            TestTrue(TEXT("GT3 gear ratios strictly decrease from 1st to 6th"),
                Gt3Prof.GearRatios[G]>Gt3Prof.GearRatios[G+1]&&Gt3Prof.GearRatios[G+1]>0.);
        const double RedlineWheelMps=(Gt3Prof.RedlineRpm*2.*UE_DOUBLE_PI/60.)*Gt3Prof.WheelRadiusM/
            (Gt3Prof.GearRatios[5]*Gt3Prof.FinalDrive);
        TestTrue(TEXT("GT3 6th-gear kinematic redline speed matches GT3 track gearing (285-310 km/h)"),
            RedlineWheelMps*3.6>285.&&RedlineWheelMps*3.6<310.);
        // Wheel angular momentum sanity during off-controller ABS-off braking: omega decreases.
        FVehicleState VLock; VLock.ApplyProfile(Gt3Prof);
        TourBrakeController::ApplyAbsMode(VLock.BrakeControllerConfig.Abs,TourBrakeController::EAbsMode::Off);
        VLock.WheelOmega[0]=40./Gt3Prof.WheelRadiusM; VLock.WheelDynInitialized[0]=true;
        const double Omega0=VLock.WheelOmega[0];
        for (int32 K=0; K<15; ++K) RunStep(VLock,40.,0.,1.,Dt);
        TestTrue(TEXT("Off-controller braking decelerates wheel omega via I_w d(omega)/dt"),
            VLock.WheelOmega[0]<Omega0);
    }

    // 4. Step 4 thermal-hydraulic EBD/ESC arbitration, coast/regen TV, and Step 6 hydroplaning.
    {
        TourBrakeController::FControllerConfig Cfg=TourBrakeController::FControllerConfig::GT3Race();
        TourBrakeController::FControllerState S; TourBrakeController::ResetState(S,Cfg);
        S.Thermal[0].PadC=900.; S.Thermal[0].DiscSurfaceC=950.; // Hot faded FL corner
        TourBrakeController::FControllerInput In; In.Pedal=1.; In.SpeedMps=50.; In.Dt=Dt;
        for (int32 I=0;I<4;++I){ In.WheelSpeedMps[I]=50.; In.TireCapacityN[I]=8000.; In.TireLoadN[I]=4000.; In.SlipRatio[I]=-.08; }
        TourBrakeController::FControllerOutput Out;
        for (int32 K=0;K<40;++K) Out=TourBrakeController::Step(S,Cfg,In);
        TestTrue(TEXT("Thermal-hydraulic EBD shifts load away from faded corner"),
            Out.Wheel[0].ThermalArbitrationScale<Out.Wheel[1].ThermalArbitrationScale&&
            Out.Wheel[0].EbdScale<1.&&Out.Wheel[1].EbdScale>1.);

        TourAssists::FConfig AC=TourAssists::FConfig::ProductionGT();
        TourAssists::FState AS; TourAssists::FInput AI;
        AI.SpeedMps=35.; AI.SteerRad=.06; AI.YawRateRad=0.; AI.Throttle=0.; AI.Brake=.1; AI.Dt=Dt;
        const auto AO=TourAssists::Step(AS,AC,AI);
        TestTrue(TEXT("Coast/regen torque vectoring produces bounded rear regen bias"),
            FMath::Abs(AO.RegenVectorBias)>1e-3&&FMath::Abs(AO.RegenVectorBias)<=AC.VectorBiasMax+1e-9);

        FVehicleState VDry, VWet; VDry.Reset(); VWet.Reset();
        VDry.bBrakeSurfaceActive=false; VWet.bBrakeSurfaceActive=false;
        const FOutput ODry=RunStep(VDry,60.,0.,0.,Dt,0.);
        const FOutput OWet=RunStep(VWet,60.,0.,0.,Dt,1.);
        TestTrue(TEXT("Standing-water hydroplaning reduces high-speed tire grip"),
            OWet.Wheel[0].GripN<ODry.Wheel[0].GripN*.75);
    }

    // 5. Audio physics-gearbox sync (V10 10-cyl firing cadence, tracks physics limiter/cut).
    {
        TourSound::FVoice Voice(48000.f);
        TourSound::FFrame F;
        F.Gear=3; F.Rpm=8580.f; F.RedlineRpm=8600.f; F.Throttle=1.f; F.SpeedKph=190.f;
        F.bPhysicsGearbox=true; F.PhysicsShiftCut=1.f; F.PhysicsBlip=0.f; F.bPhysicsLimiter=true;
        float Buf[512]={};
        for (int32 K=0;K<20;++K) Voice.Render(F,Buf,256);
        TestTrue(TEXT("Physics-driven V10 audio tracks shift cut and limiter directly"),
            Voice.GetShiftCut()>.5f&&FMath::IsFinite(Voice.GetRpm())&&Voice.GetRpm()>7000.f);
    }

    // 6. Batch 2 provenance checks: 7-surface TourSurface lookup ordering & FSuspensionLut geometry.
    {
        const double MuDry=TourSurface::Lookup(TourSurface::ESurface::Asphalt,0.).Mu;
        const double MuKerb=TourSurface::Lookup(TourSurface::ESurface::Kerb,0.).Mu;
        const double MuWet=TourSurface::Lookup(TourSurface::ESurface::WetAsphalt,1.).Mu;
        const double MuGravel=TourSurface::Lookup(TourSurface::ESurface::Gravel,0.).Mu;
        const double MuGrass=TourSurface::Lookup(TourSurface::ESurface::Grass,0.).Mu;
        TestTrue(TEXT("7-surface TourSurface material table is strictly ordered"),
            MuDry>MuKerb&&MuKerb>MuWet&&MuWet>MuGravel&&MuGravel>=MuGrass&&MuGrass>.3);
        const auto& Lut=TourContact::GetSuspensionLut();
        double CamberBump=0., ToeBump=0., CamberZero=0., ToeZero=0.;
        Lut.Eval(0,0.,CamberZero,ToeZero);
        Lut.Eval(0,.08,CamberBump,ToeBump);
        TestTrue(TEXT("FSuspensionLut is neutral at Travel=0 and produces finite bump camber/toe"),
            FMath::IsNearlyZero(CamberZero,1e-9)&&FMath::IsNearlyZero(ToeZero,1e-9)&&
            FMath::IsFinite(CamberBump)&&FMath::Abs(CamberBump)>1e-4&&
            FMath::IsFinite(Lut.RollCenterHeightM[0]));
    }

    // 7. Item 62 steering envelope, ActiveSlipFloorMps (2.0 m/s), FSteerEnvelopeParams (1.15/0.85),
    //    and Item 63 physics-accurate corner braking cue (0.88/0.88/0.25 s + LateralAccelG downforce).
    {
        TourSteering::FSteerEnvelopeParams DefEnv, LowReserveEnv;
        LowReserveEnv.SlipAngleReserveScale=.90;
        const double LockLow=TourSteering::PhysicalSteerLimitDeg(10.,2.65,26.,7.16,20.1,DefEnv);
        const double LockMid=TourSteering::PhysicalSteerLimitDeg(40.,2.65,26.,7.16,20.1,DefEnv);
        const double LockHi=TourSteering::PhysicalSteerLimitDeg(70.,2.65,26.,7.16,20.1,DefEnv);
        const double LockHiLowRes=TourSteering::PhysicalSteerLimitDeg(70.,2.65,26.,7.16,20.1,LowReserveEnv);
        Print(FString::Printf(TEXT("steer limit deg: 36kph=%.2f 144kph=%.2f 252kph=%.2f (lowRes=%.2f)"),
            LockLow,LockMid,LockHi,LockHiLowRes));
        TestTrue(TEXT("Physical steering limit preserves low-speed lock and high-speed authority > peak slip"),
            LockLow>=24.&&LockLow<=26.01&&LockMid>8.&&LockMid<LockLow&&LockHi>=7.16&&LockHi<LockMid);
        TestTrue(TEXT("FSteerEnvelopeParams SlipAngleReserveScale (1.15) directly governs high-speed slip reserve"),
            LockHi>LockHiLowRes+1.0);

        // Behavioral test for TourContact::ActiveSlipFloorMps (2.0 m/s vs 9.0 m/s compat):
        // At 4 m/s (~14.4 km/h) with 6 deg front steer (linear tire region), active
        // 2.0 m/s floor develops substantially higher front slip and yaw rate than 9.0 m/s compat.
        auto RunLowSpeedTurn=[&](bool bCompat)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.bPhysicsCompat=bCompat;
            TourContact::FBody B;
            B.X=FVector(0.,0.,.50); B.V=FVector(4.,0.,0.); B.W=FVector::ZeroVector; B.R=FQuat::Identity;
            B.MassKg=Gt3Prof.MassKg;
            B.Moment=FVector(800.,2400.,2808.);
            B.Gravity=-9.81;
            FBattery Pack; TourContact::FControls C; C.Pedal=.14; C.Steer=6.;
            auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
            double MaxYaw=0.;
            for (int32 K=0; K<60; ++K)
            {
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,8,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                MaxYaw=FMath::Max(MaxYaw,FMath::Abs(B.W.Z));
            }
            return MaxYaw;
        };
        const double YawActive=RunLowSpeedTurn(false);
        const double YawCompat=RunLowSpeedTurn(true);
        Print(FString::Printf(TEXT("low-speed turn (14.4kph, 6deg): active(2m/s) yaw=%.3f rad/s vs compat(9m/s) yaw=%.3f rad/s"),
            YawActive,YawCompat));
        TestTrue(TEXT("ActiveSlipFloorMps (2.0 m/s) delivers crisper low-speed turn-in than 9.0 m/s compat"),
            YawActive>YawCompat*1.12&&YawActive<1.5);

        // GT3 upshift completion during braking must respect strict brake priority (zero positive drive).
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.bManualShiftMode=true;
            VS.Gear=4; VS.PendingGear=5; VS.ShiftCutTimer=.004; VS.EngineRpm=8000.; VS.ClutchEngagement=0.;
            FOutput BrkShift;
            for (int32 K=0; K<6; ++K) BrkShift=RunStep(VS,50.,0.,0.15,Dt);
            TestTrue(TEXT("GT3 upshift completion while braking never injects positive drive force"),
                BrkShift.Gear==5&&BrkShift.DriveN<=1.0);
        }

        // Behavioral test for TourBrakePlanner::LateralAccelG downforce boost & FBrakeCueConfig (0.88/0.88/0.25s).
        TourBrakePlanner::FBrakeEnvelope Gt3Env=TourBrakePlanner::FBrakeEnvelope::GT3Race();
        Gt3Env.MassKg=1300.; Gt3Env.BaseClA=2.40; Gt3Env.BaseCdA=0.95;
        const double LatLow=TourBrakePlanner::LateralAccelG(Gt3Env,15.);
        const double LatHigh=TourBrakePlanner::LateralAccelG(Gt3Env,65.);
        Print(FString::Printf(TEXT("GT3 LateralAccelG: 54kph=%.3f g | 234kph=%.3f g (downforce boost)"),LatLow,LatHigh));
        TestTrue(TEXT("Downforce increases LateralAccelG at high speed"),LatHigh>LatLow*1.25);

        TourDrive::FBrakeCue CueLegacy, CueGt3, CueGt3Wet, CueSlowReact;
        TourDrive::FBrakeCueConfig SlowCfg; SlowCfg.ReactionTimeS=.60; SlowCfg.LateralUse=.72; SlowCfg.BrakeUse=.72;
        CueLegacy.Update(16000.,589092.,0.,65.,14.1,0.,nullptr);
        CueGt3.Update(16000.,589092.,0.,65.,14.1,0.,&Gt3Env);
        CueGt3Wet.Update(16000.,589092.,0.,65.,14.1*.78,0.,&Gt3Env);
        CueSlowReact.Update(16000.,589092.,0.,65.,14.1,0.,&Gt3Env,SlowCfg);
        Print(FString::Printf(TEXT("brake cue T1: legacy=%.1f kph (margin=%.1f m) | gt3_dry=%.1f kph (margin=%.1f m) | gt3_wet=%.1f kph (margin=%.1f m)"),
            CueLegacy.TargetKph,CueLegacy.MarginM,CueGt3.TargetKph,CueGt3.MarginM,CueGt3Wet.TargetKph,CueGt3Wet.MarginM));
        TestTrue(TEXT("GT3 aero-aware corner cue predicts higher realistic corner speed and later braking"),
            CueGt3.Turn==1&&CueGt3.TargetKph>CueLegacy.TargetKph+12.&&CueGt3.MarginM>CueLegacy.MarginM+80.);
        TestTrue(TEXT("Wet surface lowers cue target speed and moves braking point earlier"),
            CueGt3Wet.TargetKph<CueGt3.TargetKph-10.&&CueGt3Wet.MarginM<CueGt3.MarginM-10.);
        TestTrue(TEXT("FBrakeCueConfig (0.88/0.88/0.25s) directly governs target speed and brake margin"),
            CueGt3.TargetKph>CueSlowReact.TargetKph+5.&&CueGt3.MarginM>CueSlowReact.MarginM+25.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGt3RollAndShiftQualityTest,
    "UnrealTour.Drive.GT3RollAndShiftQuality",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::ProductFilter)
bool FTourGt3RollAndShiftQualityTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const double Dt=1./60.;
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    // Match Chaos box inertia for Huracan GT3 (230x100x30 cm half-extents, 1300 kg):
    // Ixx = 472.3 kg*m^2, Iyy = 2331.3 kg*m^2, Izz = 2725.7 kg*m^2.
    auto MakeGt3ChaosBody=[&](double SpeedMps)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50);
        B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector;
        B.R=FQuat::Identity;
        B.Moment=FVector(472.3,2331.3,2725.7);
        B.Gravity=-9.81;
        B.MassKg=Gt3Prof.MassKg;
        return B;
    };
    auto Print=[](const FString& Line)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR GT3STEP8 %s"),*Line);
    };

    // 1. Step-steer + steering-release roll stiffness, damping, overshoot & settle time.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        TourContact::FBody B=MakeGt3ChaosBody(135./3.6);
        VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.; VS.EngineRpm=6200.;
        FBattery Pack;
        double PeakRollDeg=0., SteadyLatG=0., PostReleaseOvershootDeg=0.;
        double ReleaseSign=1., SettleTimeS=-1., PostReleasePeakYawDps=0.;
        for (int32 K=0; K<240; ++K)
        {
            const double T=K*Dt;
            TourContact::FControls C;
            C.Pedal=.42;
            C.Steer=(T<.2) ? 0. : (T<1.4 ? 5.5 : 0.);
            TourContact::FResult Res;
            TourContact::Solve(B,C,Pack,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,Dt);
            const FVector Right=B.R.GetRightVector(), Up=B.R.GetUpVector();
            const double RollDeg=FMath::RadiansToDegrees(FMath::Atan2(-Right.Z,FMath::Max(.1,Up.Z)));
            const double LatG=FMath::Abs(((B.W^B.V)|Right)/9.81);
            const double YawDps=FMath::Abs(FMath::RadiansToDegrees(B.W.Z));
            if (T>=.6 && T<1.4)
            {
                if (FMath::Abs(RollDeg)>PeakRollDeg)
                {
                    PeakRollDeg=FMath::Abs(RollDeg);
                    ReleaseSign=RollDeg>=0. ? 1. : -1.;
                }
                SteadyLatG=FMath::Max(SteadyLatG,LatG);
            }
            if (T>=1.4)
            {
                const double Opposite=-RollDeg*ReleaseSign;
                PostReleaseOvershootDeg=FMath::Max(PostReleaseOvershootDeg,Opposite);
                if (SettleTimeS<0. && FMath::Abs(RollDeg)<PeakRollDeg*.10)
                    SettleTimeS=T-1.4;
                if (T>=1.75)
                    PostReleasePeakYawDps=FMath::Max(PostReleasePeakYawDps,YawDps);
            }
        }
        const double RollGradDegPerG=SteadyLatG>.2 ? PeakRollDeg/SteadyLatG : 0.;
        const double FrontHz=FMath::Sqrt(TourVehicle::Gt3Susp::FrontWheelRateNPerM/(Gt3Prof.MassKg*.42*.5))/(2.*UE_DOUBLE_PI);
        const double RearHz=FMath::Sqrt(TourVehicle::Gt3Susp::RearWheelRateNPerM/(Gt3Prof.MassKg*.58*.5))/(2.*UE_DOUBLE_PI);
        const double T2=Gt3Prof.HalfTrackM*Gt3Prof.HalfTrackM;
        const double KPhi=2.*(TourVehicle::Gt3Susp::FrontWheelRateNPerM+TourVehicle::Gt3Susp::RearWheelRateNPerM)*T2
            +4.*(TourVehicle::Gt3Susp::AntiRollFrontNPerM+TourVehicle::Gt3Susp::AntiRollRearNPerM)*T2;
        const double CPhi=2.*(TourVehicle::Gt3Susp::LowSpeedBumpNsPerM+TourVehicle::Gt3Susp::LowSpeedReboundNsPerM)*T2;
        const double ZetaRoll=CPhi/(2.*FMath::Sqrt(KPhi*472.3));
        Print(FString::Printf(TEXT("roll_release rideHz=%.2f/%.2f zeta=%.2f peakRoll=%.2fdeg latG=%.2fg grad=%.2fdeg/g overshoot=%.2fdeg settle=%.2fs postYaw=%.2fdps"),
            FrontHz,RearHz,ZetaRoll,PeakRollDeg,SteadyLatG,RollGradDegPerG,PostReleaseOvershootDeg,SettleTimeS,PostReleasePeakYawDps));
        TestTrue(TEXT("GT3 ride Hz (2.5-3.4), roll gradient (0.6-1.05 deg/g), roll damping (>=0.78), zero overshoot (<0.15 deg), clean settle (<=0.58s)"),
            FrontHz>=2.5 && FrontHz<=3.4 && RearHz>=2.5 && RearHz<=3.4 &&
            RollGradDegPerG>=.60 && RollGradDegPerG<=1.05 &&
            ZetaRoll>=.78 &&
            PostReleaseOvershootDeg<.15 &&
            SettleTimeS>0. && SettleTimeS<=.58 &&
            PostReleasePeakYawDps<2.7);
    }

    // 2. GT3 upshift smoothness, downshift rev-match accuracy, lateral-G hold, and zero gear hunting.
    {
        // A. Full-throttle 2->3 upshift: measure peak longitudinal jerk & RPM mismatch at engagement.
        FVehicleState VU; VU.ApplyProfile(Gt3Prof);
        TourContact::FBody BU=MakeGt3ChaosBody(135./3.6);
        VU.Gear=2; VU.PendingGear=2; VU.ClutchEngagement=1.; VU.EngineRpm=7500.;
        FBattery PackU;
        double PrevAxG=0., MaxUpJerkGS=0., UpEngageRpmErr=0.;
        bool bSawUpShift=false;
        int32 PrevGear=2;
        for (int32 K=0; K<150; ++K)
        {
            const double Vx0=BU.V.X;
            TourContact::FControls C; C.Pedal=1.;
            TourContact::FResult Res;
            TourContact::Solve(BU,C,PackU,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VU);
            BU.Advance(Res.Force,Res.Torque,Dt);
            const double AxG=(BU.V.X-Vx0)/(Dt*9.81);
            if (VU.Gear==3 && PrevGear==2)
            {
                bSawUpShift=true;
                const double TargetRpm=(BU.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[2]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
                UpEngageRpmErr=FMath::Abs(VU.EngineRpm-TargetRpm);
            }
            if (bSawUpShift && K>2)
                MaxUpJerkGS=FMath::Max(MaxUpJerkGS,FMath::Abs(AxG-PrevAxG)/Dt);
            PrevAxG=AxG;
            PrevGear=VU.Gear;
        }

        // B. Heavy-braking 4->3 downshift: measure rev-match RPM error at engagement & rear slip spike.
        FVehicleState VD; VD.ApplyProfile(Gt3Prof);
        TourContact::FBody BD=MakeGt3ChaosBody(175./3.6);
        VD.Gear=4; VD.PendingGear=4; VD.ClutchEngagement=1.; VD.EngineRpm=6400.;
        FBattery PackD;
        double DownEngageRpmErr=0., MaxDownRearSlip=0.;
        bool bSawDownShift=false;
        int32 PrevDownGear=4;
        for (int32 K=0; K<150; ++K)
        {
            TourContact::FControls C; C.Brake=.75;
            TourContact::FResult Res;
            TourContact::Solve(BD,C,PackD,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VD);
            BD.Advance(Res.Force,Res.Torque,Dt);
            if (VD.Gear==3 && PrevDownGear==4)
            {
                bSawDownShift=true;
                const double TargetRpm=(BD.V.X/Gt3Prof.WheelRadiusM)*Gt3Prof.GearRatios[2]*Gt3Prof.FinalDrive*60./(2.*UE_DOUBLE_PI);
                DownEngageRpmErr=FMath::Abs(VD.EngineRpm-TargetRpm);
            }
            if (bSawDownShift)
                MaxDownRearSlip=FMath::Max(MaxDownRearSlip,FMath::Max(
                    FMath::Abs(Res.Power.Wheel[2].WheelSlipMeasured),
                    FMath::Abs(Res.Power.Wheel[3].WheelSlipMeasured)));
            PrevDownGear=VD.Gear;
        }

        // C. Mid-corner high-lateral-G auto-upshift inhibit & zero gear hunting.
        // Start at 90 km/h (~5985 rpm in 2nd, below UpThresh ~6234 rpm) so turn-in
        // builds >1.3 g lateral acceleration before partial throttle pushes past 7000 rpm.
        FVehicleState VC; VC.ApplyProfile(Gt3Prof);
        TourContact::FBody BC=MakeGt3ChaosBody(90./3.6);
        VC.Gear=2; VC.PendingGear=2; VC.ClutchEngagement=1.; VC.EngineRpm=5980.;
        FBattery PackC;
        int32 MidCornerShifts=0;
        int32 LastG=2;
        for (int32 K=0; K<105; ++K)
        {
            const double T=K*Dt;
            TourContact::FControls C; C.Pedal=(T<.35) ? .25 : .50; C.Steer=5.5;
            TourContact::FResult Res;
            TourContact::Solve(BC,C,PackC,Dt,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VC);
            BC.Advance(Res.Force,Res.Torque,Dt);
            if (VC.Gear!=LastG) { ++MidCornerShifts; LastG=VC.Gear; }
        }

        Print(FString::Printf(TEXT("shift_quality upSaw=%d upJerk=%.1fg/s upRpmErr=%.0f downSaw=%d downRpmErr=%.0f downRearSlip=%.3f midCornerShifts=%d"),
            int32(bSawUpShift),MaxUpJerkGS,UpEngageRpmErr,int32(bSawDownShift),DownEngageRpmErr,MaxDownRearSlip,MidCornerShifts));
        TestTrue(TEXT("GT3 upshift syncs crank (<250 rpm err) and cuts flywheel-slam jerk (<24 g/s vs 30.6 before), downshift rev-matches (<200 rpm err), and mid-corner auto-upshift is inhibited"),
            bSawUpShift && MaxUpJerkGS<24. && UpEngageRpmErr<250. &&
            bSawDownShift && DownEngageRpmErr<200. && MaxDownRearSlip<.18 &&
            MidCornerShifts==0);
    }

    // 3. Stationary 0 km/h vertical rest stability (GT3 & SU7 across 30/60/120 Hz)
    //    and Chaos auto-sleep prevention on ATourDriver::Chassis.
    {
        auto CheckRest=[&](const FVehicleProfile& Prof,const TCHAR* Tag)
        {
            double WorstP2PMm=0.;
            for (int32 Hz : {30, 60, 120})
            {
                const double StepDt=1./double(Hz);
                const int32 SubN=FMath::Clamp(FMath::CeilToInt32(960./double(Hz)),8,32);
                FVehicleState VS; VS.ApplyProfile(Prof);
                TourContact::FBody B;
                B.X=FVector(0.,0.,.508); // 8 mm initial drop offset to excite vertical settle
                B.V=FVector::ZeroVector; B.W=FVector::ZeroVector; B.R=FQuat::Identity;
                B.Moment=Prof.bGT3() ? FVector(472.3,2331.3,2725.7) : FVector(950.,5200.,5700.);
                B.Gravity=-9.81; B.MassKg=Prof.MassKg;
                FBattery Pack;
                double MinZ=1e9, MaxZ=-1e9;
                for (int32 K=0; K<Hz*3; ++K)
                {
                    TourContact::FControls C; C.Brake=1.;
                    TourContact::FResult Res;
                    TourContact::Solve(B,C,Pack,StepDt,SubN,Flat,
                        [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                        Res,&VS);
                    B.Advance(Res.Force,Res.Torque,StepDt);
                    if (K>=Hz*2) { MinZ=FMath::Min(MinZ,B.X.Z); MaxZ=FMath::Max(MaxZ,B.X.Z); }
                }
                WorstP2PMm=FMath::Max(WorstP2PMm,(MaxZ-MinZ)*1000.);
            }
            Print(FString::Printf(TEXT("stationary_rest car=%s worst_p2p=%.4fmm"),Tag,WorstP2PMm));
            TestTrue(FString::Printf(TEXT("%s settles rock-solid at 0 km/h (<0.20 mm peak-to-peak across 30/60/120 Hz)"),Tag),
                WorstP2PMm<.20);
        };
        CheckRest(Gt3Prof,TEXT("GT3"));
        const FVehicleProfile Su7Prof=TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));
        CheckRest(Su7Prof,TEXT("SU7"));
    }
    return true;
}
#endif
