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

// Step 3 driver-assist acceptance: multi-level ABS/EBD/TC/ESC/launch maps,
// per-wheel TC and rear-motor torque vectoring, richer ESC inputs, mixed-
// surface blending, and emergent production lockup/spin coupling.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDriverAssistControlTest,"UnrealTour.Drive.DriverAssistControl",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourDriverAssistControlTest::RunTest(const FString&)
{
    using namespace TourBrakeController;
    using namespace TourAssists;
    const auto Print=[](const FString& T){ UE_LOG(LogTemp,Display,TEXT("TOUR ASSISTCTL %s"),*T); };
    const double Dt=1./120.;

    // 1. ABS multi-level maps and EBD per-wheel split-mu trim.
    {
        FControllerConfig Cfg=FControllerConfig::GT3Race();
        TestTrue(TEXT("GT3Race ABS defaults to the calibrated Default map"),
            Cfg.Abs.Mode==EAbsMode::Default&&Cfg.Abs.bEnabled&&FMath::Abs(Cfg.Abs.TargetSlip-.10)<1e-9);
        FAbsConfig Weak=Cfg.Abs, Default=Cfg.Abs, Strong=Cfg.Abs, Comp=Cfg.Abs, Off=Cfg.Abs;
        ApplyAbsMode(Weak,EAbsMode::Weak); ApplyAbsMode(Default,EAbsMode::Default);
        ApplyAbsMode(Strong,EAbsMode::Strong); ApplyAbsMode(Comp,EAbsMode::Competition);
        ApplyAbsMode(Off,EAbsMode::Off);
        TestTrue(TEXT("ABS modes order intervention Weak>Default>Strong>Competition"),
            Weak.TargetSlip>Default.TargetSlip&&Default.TargetSlip>Strong.TargetSlip&&
            Strong.TargetSlip>Comp.TargetSlip);
        TestTrue(TEXT("ABS Off disables the controller and keeps finite targets"),
            !Off.bEnabled&&Off.Mode==EAbsMode::Off&&Off.TargetSlip>.05&&Off.TargetSlip<.15);
        TestTrue(TEXT("ABS mode names/parse round-trip"),
            ParseAbsMode(TEXT("weak"))==EAbsMode::Weak&&ParseAbsMode(TEXT("strong"))==EAbsMode::Strong&&
            ParseAbsMode(TEXT("off"))==EAbsMode::Off&&
            FString(AbsModeName(EAbsMode::Competition))==TEXT("competition"));

        FControllerState S; ResetState(S,Cfg);
        FControllerInput In; In.Pedal=1.; In.SpeedMps=40.; In.Dt=Dt;
        for (int32 I=0;I<4;++I){ In.WheelSpeedMps[I]=40.; In.TireCapacityN[I]=9000.; In.TireLoadN[I]=4000.; In.SlipRatio[I]=-.06; }
        FControllerOutput Sym;
        for (int32 K=0;K<60;++K) Sym=Step(S,Cfg,In);
        TestTrue(TEXT("Symmetric EBD per-wheel trim is exactly neutral"),
            Sym.Wheel[0].EbdScale==1.&&Sym.Wheel[1].EbdScale==1.&&
            FMath::Abs(Sym.EbdFrontLeftTrim)<1e-9);
        FControllerState Split; ResetState(Split,Cfg);
        FControllerInput Sp=In;
        Sp.TireCapacityN[0]=4000.; Sp.TireCapacityN[1]=12000.;
        Sp.SurfaceMuScale[0]=1.; Sp.SurfaceMuScale[1]=1.;
        FControllerOutput SO;
        for (int32 K=0;K<120;++K) SO=Step(Split,Cfg,Sp);
        Print(FString::Printf(TEXT("ebd split scales=%.3f/%.3f trim=%.3f/%.3f"),
            SO.Wheel[0].EbdScale,SO.Wheel[1].EbdScale,SO.EbdFrontLeftTrim,SO.EbdRearLeftTrim));
        TestTrue(TEXT("Split-mu EBD shifts brake torque toward the high-capacity wheel"),
            SO.Wheel[0].EbdScale<1.&&SO.Wheel[1].EbdScale>1.&&
            FMath::Abs(SO.Wheel[0].EbdScale+SO.Wheel[1].EbdScale-2.)<1e-9);
        TestTrue(TEXT("Split-mu EBD front/rear trims stay bounded"),
            FMath::Abs(SO.EbdFrontLeftTrim)<=Cfg.Ebd.MaxLeftRightTrim+1e-9);
    }

    // 2. ESC/ABS shared hydraulics at zero pedal: ESC delta gets ABS modulation.
    {
        FControllerConfig Cfg=FControllerConfig::GT3Race();
        FControllerState S; ResetState(S,Cfg);
        FControllerInput In; In.Pedal=0.; In.SpeedMps=40.; In.Dt=Dt;
        for (int32 I=0;I<4;++I){ In.WheelSpeedMps[I]=40.; In.TireCapacityN[I]=3000.; In.TireLoadN[I]=4000.; In.SlipRatio[I]=-.50; }
        In.EscTorqueDeltaNm[1]=1200.;
        FControllerOutput Out;
        for (int32 K=0;K<40;++K) Out=Step(S,Cfg,In);
        Print(FString::Printf(TEXT("esc/abs pedal0 escMod=%d abs=%d scale=%.3f total=%.0f"),
            int32(Out.Wheel[1].bEscModulated),int32(Out.Wheel[1].bAbsActive),
            Out.Wheel[1].AbsScale,Out.Wheel[1].TotalTorqueNm));
        TestTrue(TEXT("ESC-only brake delta is ABS-modulated at zero pedal"),
            Out.Wheel[1].bEscModulated&&Out.Wheel[1].AbsScale<=1.0&&
            Out.Wheel[1].TotalTorqueNm<=FMath::Max(1.,Out.Wheel[1].EscTorqueNm)+1.);
        FControllerState Base; ResetState(Base,Cfg);
        FControllerInput NoEsc=In; NoEsc.EscTorqueDeltaNm[1]=0.;
        FControllerOutput BOut;
        for (int32 K=0;K<10;++K) BOut=Step(Base,Cfg,NoEsc);
        TestTrue(TEXT("Zero pedal without ESC leaves ABS inactive"),
            !BOut.Wheel[1].bAbsActive&&BOut.Wheel[1].AbsScale==1.);
    }

    // 3. Per-wheel TC, surface target, ESC richer inputs, vectoring, launch.
    {
        FConfig C=FConfig::ProductionGT();
        C.TcIntegralGainPerS=0.; C.TcFeedForwardGain=0.;
        FState S; FInput In; In.SpeedMps=25.; In.Throttle=1.; In.Dt=Dt;
        In.WheelSlipRatio[0]=.05; In.WheelSlipRatio[1]=.30;
        In.WheelSlipRatio[2]=.30; In.WheelSlipRatio[3]=.05;
        FOutput O;
        for (int32 K=0;K<40;++K) O=Step(S,C,In);
        Print(FString::Printf(TEXT("tc per-wheel cuts=%.3f %.3f %.3f %.3f target=%.3f"),
            O.DriveCut[0],O.DriveCut[1],O.DriveCut[2],O.DriveCut[3],O.TcCut));
        TestTrue(TEXT("TC produces per-wheel cuts (slipping wheels cut, gripping wheels low)"),
            O.DriveCut[1]>.05&&O.DriveCut[2]>.05&&O.DriveCut[0]<O.DriveCut[1]&&
            O.DriveCut[3]<O.DriveCut[2]);
        TestTrue(TEXT("Per-wheel TC target slip is reported"),O.TcTargetSlip[0]>.01);
        FState SW; In.Wetness=1.; In.SurfaceKind[2]=3; In.SurfaceKind[3]=3;
        FOutput OW=Step(SW,C,In);
        TestTrue(TEXT("Wet/grass conditions raise the TC target slip"),
            OW.TcTargetSlip[0]>C.TcTargetSlipRatio&&OW.TcTargetSlip[2]>OW.TcTargetSlip[0]);

        // ESC new input paths (non-zero presets) and zero in the deadband.
        FConfig CR=FConfig::ForPreset(EPreset::Race);
        FState SR; FInput IR; IR.SpeedMps=30.; IR.Dt=Dt;
        IR.SteerRad=.02; IR.YawRateRad=YawRateTarget(30.,.02,CR);
        FOutput OR;
        for (int32 K=0;K<80;++K) OR=Step(SR,CR,IR);
        TestTrue(TEXT("ESC deadband stays idle without aux inputs"),
            FMath::Abs(OR.YawMomentRequestNm)<1e-9);
        CR.EscLateralGainNmPerMps2=1.0; CR.EscYawAccelGainNmPerRadS2=1.0;
        CR.EscRollGainNmPerRad=1.0; CR.EscSteerRateGainNmPerRad=.5;
        CR.EscSpeedScheduleMps=60.; CR.EscHighSpeedGainScale=1.4;
        CR.EscLevel=.80;
        FState SA; FInput IA=IR; IA.LateralAccelMps2=3.; IA.YawAccelRadS2=.5;
        IA.RollRad=.05; IA.SteerRateRadS=.2;
        FOutput OA;
        for (int32 K=0;K<10;++K) OA=Step(SA,CR,IA);
        TestTrue(TEXT("ESC uses lateral-g/yaw-accel/roll/steer-rate inputs"),
            FMath::Abs(OA.YawMomentRequestNm)>1.&&OA.bEscActive&&
            FMath::Abs(OA.YawMomentRequestNm)<=CR.EscMaxYawMomentNm+1e-6);
        // ESC brake delta capacity clipping.
        IA.WheelBrakeCapacityNm[1]=200.;
        FOutput OC=Step(SA,CR,IA);
        TestTrue(TEXT("ESC brake delta respects per-wheel capacity"),
            FMath::Abs(OC.BrakeDeltaNm[1])<=CR.EscMaxBrakeCapacityShare*200.+1e-6);

        // Vector bias: straight zero, turning nonzero bounded.
        FConfig CV=FConfig::ProductionGT();
        FState SV; FInput IV; IV.SpeedMps=30.; IV.SteerRad=.05; IV.YawRateRad=0.; IV.Dt=Dt;
        for (int32 I=0;I<4;++I) IV.WheelGripN[I]=5000.;
        FOutput OV;
        for (int32 K=0;K<10;++K) OV=Step(SV,CV,IV);
        Print(FString::Printf(TEXT("vector bias=%.3f moment=%.1f"),OV.VectorBias,OV.VectorYawMomentNm));
        TestTrue(TEXT("Torque vectoring biases rear motors under yaw error"),
            OV.VectorBias>0.&&OV.VectorBias<=CV.VectorBiasMax+1e-9&&OV.VectorYawMomentNm>0.);
        FState SStraight; FInput IS; IS.SpeedMps=30.; IS.Dt=Dt;
        for (int32 I=0;I<4;++I) IS.WheelGripN[I]=5000.;
        const FOutput OS=Step(SStraight,CV,IS);
        TestTrue(TEXT("Torque vectoring is exactly neutral straight"),OS.VectorBias==0.);

        // Launch modes/staging and surface-aware target.
        FConfig CL=FConfig::ForPreset(EPreset::Race);
        FState SL; FInput IL; IL.Throttle=1.; IL.Dt=Dt; IL.SpeedMps=.2;
        IL.bLaunchArmed=true; IL.WheelSlipRatio[0]=IL.WheelSlipRatio[1]=IL.WheelSlipRatio[2]=IL.WheelSlipRatio[3]=0.;
        FOutput OL;
        for (int32 K=0;K<20;++K){ IL.SpeedMps=.2+.01*K; OL=Step(SL,CL,IL); }
        Print(FString::Printf(TEXT("launch staged stage=%d scale=%.3f target=%.3f"),
            OL.LaunchStage,OL.LaunchScale,OL.LaunchTargetSlipRatio));
        TestTrue(TEXT("Staged launch reports stage/scale/target"),
            OL.bLaunchActive&&OL.LaunchStage>=1&&OL.LaunchStage<=3&&
            OL.LaunchScale>=CL.LaunchInitialScale-1e-9&&OL.LaunchScale<=1.&&
            OL.LaunchTargetSlipRatio>0.);
        FConfig COff=FConfig::ForPreset(EPreset::Off);
        FState SO; FInput IO=IL; IO.WheelSlipRatio[0]=.6;
        FOutput OO=Step(SO,COff,IO);
        TestTrue(TEXT("Off preset stays exactly neutral"),OO.DriveCut[0]==0.&&
            OO.VectorBias==0.&&OO.LaunchScale==1.&&!OO.bLaunchActive);
    }

    // 4. Audio/HUD cue hooks for TC/ESC/launch.
    {
        TourBrakeModes::FHudState Hud;
        Hud.bTcActive=true; Hud.TcCut=.4; Hud.bEscActive=true; Hud.EscYawMomentNm=450.;
        Hud.bLaunchActive=true;
        TourBrakeModes::FAudioCueState Cue;
        FControllerState S; FControllerConfig Cfg=FControllerConfig::GT3Race(); ResetState(S,Cfg);
        FControllerInput In; In.Dt=Dt; In.SpeedMps=20.;
        const auto Out=Step(S,Cfg,In);
        TourBrakeModes::UpdateAudioCues(Cue,Hud,Out,20.,Dt);
        TestTrue(TEXT("TC/ESC/launch audio cues are exposed"),
            Cue.TcPulseLevel>.35&&Cue.EscBeep>.1&&Cue.LaunchBeep>.1&&Cue.bActive);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDriverAssistVehicleTest,"UnrealTour.Drive.DriverAssistVehicle",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourDriverAssistVehicleTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[](const FString& T){ UE_LOG(LogTemp,Display,TEXT("TOUR ASSISTVEH %s"),*T); };
    const double Dt=1./120.;
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeBody=[](double SpeedMps)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50);
        B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector; B.R=FQuat::Identity;
        const double M=FSpec::Mass;
        B.Moment=FVector(M*(1.96*1.96+.66*.66)/12.,M*(4.88*4.88+.66*.66)/12.,
            M*(4.88*4.88+1.96*1.96)/12.);
        B.Gravity=-9.81;
        return B;
    };

    // 1. Production ABS-off lockup is emergent: wheel locks, sliding scale
    // drops, stop distance increases; ABS-on keeps the calibrated envelope.
    {
        struct FStop { double Dist=0.; bool bWheelLocked=false; double MinSlide=1.; double MaxSlip=0.; };
        auto RunStop=[&](bool bAbs)
        {
            FVehicleState VS; VS.Reset();
            if (!bAbs)
            {
                TourBrakeController::ApplyAbsMode(VS.BrakeControllerConfig.Abs,
                    TourBrakeController::EAbsMode::Off);
                VS.BrakeControllerState.Abs[0].Scale=1.;
            }
            TourContact::FBody Body=MakeBody(100./3.6);
            FBattery Pack; TourContact::FControls C; C.Brake=1.;
            FStop R; const double X0=Body.X.X;
            for (int32 K=0;K<1200&&Body.V.X>.05;++K)
            {
                TourContact::FResult Res;
                TourContact::Solve(Body,C,Pack,Dt,8,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                for (int32 I=0;I<4;++I)
                {
                    const auto& W=Res.Power.Wheel[I];
                    R.bWheelLocked=R.bWheelLocked||W.bWheelLocked;
                    R.MinSlide=FMath::Min(R.MinSlide,W.TireSlideScale);
                    R.MaxSlip=FMath::Max(R.MaxSlip,FMath::Abs(W.WheelSlipMeasured));
                }
                Body.Advance(Res.Force,Res.Torque,Dt);
            }
            R.Dist=Body.X.X-X0;
            return R;
        };
        const FStop AbsOn=RunStop(true);
        const FStop AbsOff=RunStop(false);
        Print(FString::Printf(TEXT("stop100 abs_on dist=%.2f lock=%d minSlide=%.3f | abs_off dist=%.2f lock=%d minSlide=%.3f"),
            AbsOn.Dist,int32(AbsOn.bWheelLocked),AbsOn.MinSlide,AbsOff.Dist,int32(AbsOff.bWheelLocked),AbsOff.MinSlide));
        TestTrue(TEXT("ABS-on production stop stays in the calibrated 25-30 m band"),
            AbsOn.Dist>25.&&AbsOn.Dist<30.&&AbsOn.MinSlide>.985);
        TestTrue(TEXT("ABS-off production stop is longer and reports emergent wheel lock/slide"),
            AbsOff.Dist>AbsOn.Dist*1.08&&AbsOff.bWheelLocked&&AbsOff.MinSlide<.95);
    }

    // 2. Production TC-off wheelspin: measured slip/spin and sliding scale rise;
    // TC-on keeps the calibrated path (slide scale stays 1).
    {
        struct FRun { double Speed=0.; double MaxSlip=0.; double MinSlide=1.; int32 SpinFrames=0; };
        auto RunAccel=[&](double TcLevel)
        {
            FVehicleState VS; VS.Reset();
            VS.AssistConfig.TcLevel=TcLevel;
            VS.AssistConfig.LaunchLevel=0.;
            TourContact::FBody Body=MakeBody(10.);
            FBattery Pack; TourContact::FControls C; C.Pedal=1.;
            FRun R;
            for (int32 K=0;K<240;++K)
            {
                TourContact::FResult Res;
                TourContact::Solve(Body,C,Pack,Dt,8,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                for (int32 I=0;I<4;++I)
                {
                    const auto& W=Res.Power.Wheel[I];
                    R.MaxSlip=FMath::Max(R.MaxSlip,W.WheelSlipMeasured);
                    R.MinSlide=FMath::Min(R.MinSlide,W.TireSlideScale);
                    if (W.bWheelSpinning) ++R.SpinFrames;
                }
                Body.Advance(Res.Force,Res.Torque,Dt);
            }
            R.Speed=Body.V.X;
            return R;
        };
        const FRun On=RunAccel(1.0);
        const FRun Off=RunAccel(0.);
        Print(FString::Printf(TEXT("tc accel on v=%.2f slip=%.3f slide=%.3f spin=%d | off v=%.2f slip=%.3f slide=%.3f spin=%d"),
            On.Speed,On.MaxSlip,On.MinSlide,On.SpinFrames,Off.Speed,Off.MaxSlip,Off.MinSlide,Off.SpinFrames));
        TestTrue(TEXT("TC-on production acceleration keeps slide scale neutral"),On.MinSlide>.985);
        TestTrue(TEXT("TC-off wheelspin is emergent in production force path"),
            Off.MinSlide<.95&&Off.MaxSlip>On.MaxSlip&&Off.SpinFrames>0);
    }

    // 3. Mixed-surface friction blend from Step 2 footprint fractions.
    {
        auto GripFor=[&](int32 Kind,double Kerb,double Grass)
        {
            FVehicleState VS; VS.Reset();
            FContact C[4];
            for (int32 I=0;I<4;++I)
            {
                C[I]=FContact{};
                C[I].LoadN=4000.; C[I].SpeedMps=30.; C[I].Asphalt=Kind==0;
                C[I].GripScale=1.; C[I].MeanGripN=-1.;
                C[I].SurfaceKind=Kind; C[I].KerbFraction=Kerb; C[I].GrassFraction=Grass;
            }
            FBattery Pack;
            const auto O=Step(C,30.,0.,0.,Pack,&VS,Dt);
            return O.Wheel[0].GripN;
        };
        const double Dry=GripFor(0,0.,0.);
        const double DryAgain=GripFor(0,0.,0.);
        const double MixedKerb=GripFor(0,.5,0.);
        const double MixedGrass=GripFor(0,0.,.5);
        const double PureGrass=GripFor(3,0.,1.);
        Print(FString::Printf(TEXT("mixed grip dry=%.1f kerb50=%.1f grass50=%.1f pureGrass=%.1f"),
            Dry,MixedKerb,MixedGrass,PureGrass));
        TestTrue(TEXT("Dry patch grip is deterministic and neutral"),Dry==DryAgain);
        TestTrue(TEXT("Mixed-surface grip blends between dry and low-mu surfaces"),
            MixedKerb<Dry&&MixedGrass<MixedKerb&&PureGrass<MixedGrass*.9);
    }

    // 4. ESC intervenes in a full-vehicle steer maneuver (production callbacks).
    {
        auto RunSteer=[&](double EscLevel,double& MaxMoment,double& MaxVector)
        {
            FVehicleState VS; VS.Reset();
            VS.AssistConfig.EscLevel=EscLevel;
            TourContact::FBody Body=MakeBody(30.);
            FBattery Pack; TourContact::FControls C; C.Pedal=.35; C.Steer=4.;
            double PeakYaw=0.;
            for (int32 K=0;K<180;++K)
            {
                TourContact::FResult Res;
                TourContact::Solve(Body,C,Pack,Dt,8,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                MaxMoment=FMath::Max(MaxMoment,FMath::Abs(Res.Power.AssistEscYawMomentNm));
                MaxVector=FMath::Max(MaxVector,FMath::Abs(Res.Power.AssistVectorYawMomentNm));
                PeakYaw=FMath::Max(PeakYaw,FMath::Abs(Body.W.Z));
                Body.Advance(Res.Force,Res.Torque,Dt);
            }
            return PeakYaw;
        };
        double MOn=0., MOff=0., VOn=0., VOff=0.;
        const double YawOn=RunSteer(.35,MOn,VOn);
        const double YawOff=RunSteer(0.,MOff,VOff);
        Print(FString::Printf(TEXT("esc steer yawOn=%.4f yawOff=%.4f momentOn=%.1f momentOff=%.1f vectorOn=%.1f"),
            YawOn,YawOff,MOn,MOff,VOn));
        TestTrue(TEXT("ESC is active and bounded in full-vehicle steering"),
            MOn>1.&&MOff==0.&&YawOn>0.&&YawOn<YawOff*1.2);
        TestTrue(TEXT("Production torque vectoring is active, bounded and off-neutral"),
            VOn>1.&&VOn<=1800.+1e-6&&VOff<=1800.+1e-6);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourDriverAssistContractTest,"UnrealTour.Drive.DriverAssistContract",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourDriverAssistContractTest::RunTest(const FString&)
{
    using namespace TourUltra;
    using namespace TourAssists;
    using namespace TourBrakeController;
    const auto Print=[](const FString& T){ UE_LOG(LogTemp,Display,TEXT("TOUR ASSISTCONTRACT %s"),*T); };
    // Settings-page ApplyPhysics compatible fields (the settings branch sets
    // these exact members; Step 3 keeps them and adds only trailing fields).
    FVehicleState VS; VS.Reset();
    VS.BrakeControllerConfig.Abs.bEnabled=false;
    VS.BrakeControllerConfig.Ebd.bEnabled=false;
    VS.AssistConfig.TcLevel=0.;
    VS.AssistConfig.EscLevel=0.;
    VS.AssistConfig.VectorLevel=0.;
    VS.AssistConfig.LaunchLevel=0.;
    FBattery Pack;
    FContact C[4];
    for (int32 I=0;I<4;++I){ C[I]=FContact{}; C[I].LoadN=4000.; C[I].SpeedMps=20.; C[I].Asphalt=true; C[I].GripScale=1.; C[I].MeanGripN=-1.; }
    const auto Off=Step(C,20.,1.,0.,Pack,&VS,1./120.);
    TestTrue(TEXT("Settings-style zero assists/ABS/EBD fields disable intervention"),
        Off.AssistDriveCut==0.&&Off.AssistVectorBias==0.&&Off.AssistLaunchScale==1.&&
        !Off.bBrakeAbsActive&&Off.AbsMode==0&&Off.Wheel[0].EbdScale==1.);
    FVehicleState VSDef; VSDef.Reset();
    const auto DefOut=Step(C,20.,0.,0.,Pack,&VSDef,1./120.);
    TestTrue(TEXT("Default ABS reports enabled mode=1 and Default level=2 for HUD/telemetry"),
        DefOut.AbsMode==1&&DefOut.AbsLevel==int32(EAbsMode::Default));
    // Preset names/order and default production map.
    const FConfig Def=FConfig::ForPreset(EPreset::Default);
    const FConfig Comfort=FConfig::ForPreset(EPreset::Comfort);
    const FConfig Sport=FConfig::ForPreset(EPreset::Sport);
    const FConfig Race=FConfig::ForPreset(EPreset::Race);
    const FConfig Wet=FConfig::ForPreset(EPreset::Wet);
    const FConfig OffP=FConfig::ForPreset(EPreset::Off);
    TestTrue(TEXT("Preset names parse"),
        ParsePreset(TEXT("race"))==EPreset::Race&&ParsePreset(TEXT("off"))==EPreset::Off&&
        FString(PresetName(EPreset::Wet))==TEXT("wet"));
    TestTrue(TEXT("Production default preserves calibrated TC/ESC/vector levels"),
        FMath::Abs(Def.TcLevel-.25)<1e-9&&FMath::Abs(Def.EscLevel-.35)<1e-9&&
        FMath::Abs(Def.VectorLevel-.30)<1e-9);
    TestTrue(TEXT("Preset launch modes/slips are configured"),
        Race.LaunchMode==2&&Sport.LaunchMode==1&&Wet.LaunchMode==0&&OffP.LaunchLevel==0.);
    TestTrue(TEXT("Preset intervention ordering is consistent"),
        Wet.TcLevel>Comfort.TcLevel&&Comfort.TcLevel>Sport.TcLevel&&Sport.TcLevel>Race.TcLevel&&Race.TcLevel>OffP.TcLevel);
    Print(FString::Printf(TEXT("presets tc=[%.2f %.2f %.2f %.2f %.2f] esc=[%.2f %.2f %.2f %.2f %.2f] launch=[%d %d %d]"),
        Wet.TcLevel,Comfort.TcLevel,Sport.TcLevel,Race.TcLevel,OffP.TcLevel,
        Wet.EscLevel,Comfort.EscLevel,Sport.EscLevel,Race.EscLevel,OffP.EscLevel,
        Race.LaunchMode,Sport.LaunchMode,Wet.LaunchMode));
    return true;
}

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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGt3Step7SuspStintLsdTest,
    "UnrealTour.Drive.GT3Step7SuspStintLsd",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::ProductFilter)
bool FTourGt3Step7SuspStintLsdTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const double Dt=1./60.;
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeGt3Body=[&](double SpeedMps)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50);
        B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector;
        B.R=FQuat::Identity;
        B.Moment=FVector(650.,2200.,2350.);
        B.Gravity=-9.81;
        B.MassKg=Gt3Prof.MassKg;
        return B;
    };
    auto Print=[](const FString& Line)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR GT3STEP7 %s"),*Line);
    };

    // 1. GT3 double-wishbone kinematics & Ohlins TTX36 4-way digressive damper curves.
    {
        const auto Gt3Geom=TourSuspension::FVehicleGeometry::MakeGT3();
        const auto Su7Geom=TourSuspension::FVehicleGeometry::MakeSU7();
        const auto GF0=Gt3Geom.Kinematics(0,0.), GF40=Gt3Geom.Kinematics(0,.04);
        const auto SF0=Su7Geom.Kinematics(0,0.), SF40=Su7Geom.Kinematics(0,.04);
        const auto GR0=Gt3Geom.Kinematics(2,0.);
        const double Gt3CamberGainDeg=FMath::RadiansToDegrees(GF40.CamberRad-GF0.CamberRad);
        const double Su7CamberGainDeg=FMath::RadiansToDegrees(SF40.CamberRad-SF0.CamberRad);
        const double Gt3CasterDeg=FMath::RadiansToDegrees(GF0.CasterRad);

        // Damper curve: low-speed rebound > bump, high-speed blow-off slope < low-speed slope.
        const double LowBump=TourVehicle::DamperForceGT3(.08);
        const double LowReb=FMath::Abs(TourVehicle::DamperForceGT3(-.08));
        const double HighBumpSlope=(TourVehicle::DamperForceGT3(.60)-TourVehicle::DamperForceGT3(.20))/.40;
        const double LowBumpSlope=LowBump/.08;

        // Live kerb strike at 120 km/h over a 50 mm raised kerb strip: absorbs cleanly,
        // ledger stays exact, zero NaN/launch.
        auto KerbGround=[](FVector P,double& Beyond)
        {
            Beyond=(P.X>=15.&&P.X<=16.5&&P.Y>0.) ? .5 : -1.;
            return (P.X>=15.&&P.X<=16.5&&P.Y>0.) ? .050 : 0.;
        };
        FVehicleState VK; VK.ApplyProfile(Gt3Prof);
        TourContact::FBody BK=MakeGt3Body(120./3.6);
        FBattery PackK;
        bool bLedgerOk=true;
        double PeakKerbLoadN=0., MinZ=1e9, MaxZ=-1e9;
        for (int32 K=0; K<60; ++K)
        {
            TourContact::FControls C; C.Pedal=.25;
            TourContact::FResult Res;
            TourContact::Solve(BK,C,PackK,Dt,16,KerbGround,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VK);
            BK.Advance(Res.Force,Res.Torque,Dt);
            bLedgerOk=bLedgerOk && Res.Ledger.Validate(1e-4);
            PeakKerbLoadN=FMath::Max(PeakKerbLoadN,Res.Tires[1].LoadN);
            MinZ=FMath::Min(MinZ,BK.X.Z);
            MaxZ=FMath::Max(MaxZ,BK.X.Z);
        }
        Print(FString::Printf(TEXT("susp_gt3 camberGain40mm=%.2fdeg (su7=%.2fdeg) caster=%.2fdeg rcF=%.3fm antiDive=%.1f%% antiSquat=%.1f%% dampLowB=%.0fN lowR=%.0fN hiSlope=%.0f/%.0f kerbPeak=%.0fN z=%.3f..%.3fm"),
            Gt3CamberGainDeg,Su7CamberGainDeg,Gt3CasterDeg,GF0.RollCenterHeightM,
            GF0.AntiDivePct,GR0.AntiSquatPct,LowBump,LowReb,HighBumpSlope,LowBumpSlope,
            PeakKerbLoadN,MinZ,MaxZ));
        TestTrue(TEXT("GT3 double-wishbone has stronger negative camber gain than SU7, realistic caster/RC/anti-dive/anti-squat"),
            Gt3CamberGainDeg<Su7CamberGainDeg && Gt3CamberGainDeg<-.4 &&
            Gt3CasterDeg>4. && Gt3CasterDeg<10. &&
            GF0.RollCenterHeightM>-.05 && GF0.RollCenterHeightM<.15 &&
            GF0.AntiDivePct>5. && GR0.AntiSquatPct>5.);
        TestTrue(TEXT("GT3 Ohlins TTX36 damper is asymmetric (rebound > bump) with high-speed blow-off and clean kerb absorption"),
            LowReb>LowBump*1.2 && HighBumpSlope<LowBumpSlope*.45 &&
            bLedgerOk && PeakKerbLoadN>3000. && PeakKerbLoadN<=TourVehicle::Gt3Susp::MaxLoadN &&
            MinZ>.35 && MaxZ<.70);
    }

    // 2. Full multi-lap GT3 tire thermal / pressure / wear stint model:
    //    cold (40 C) -> optimal window (72-102 C, hot pressure rise toward 186 kPa) -> overheat (>102 C falloff) + wear.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        const TourTire::FParams& TP=VS.Params;
        TourTire::FTireState TS;
        TourTire::InitState(TS,TP,40.);
        const double ColdTemp=TS.TreadC;
        const double ColdPress=TS.PressureKPa;
        const double ColdScale=TourTire::ThermalGripScale(TS.TreadC,TP)*TourTire::PressureGripScale(TS.PressureKPa,TP);

        // Phase A: Warm-up stint under race-pace cornering/braking load (150 s at 0.5 s steps).
        TourTire::FInputs InWarm;
        InWarm.LoadN=4800.; InWarm.ForwardSpeed=50.; InWarm.SlipRatio=.07; InWarm.SlipAngle=.11;
        InWarm.GripScale=1.; InWarm.Surface=TourTire::ESurface::DryAsphalt;
        double PeakWindowScale=ColdScale;
        double PeakWindowTemp=ColdTemp;
        double PeakWindowPress=ColdPress;
        for (int32 K=0; K<300; ++K)
        {
            const auto O=TourTire::EvaluateStateful(TS,InWarm,TP,TourTire::ECombinedMode::FrictionEllipse,.5);
            const double S=O.ThermalScale*O.PressureScale;
            if (S>PeakWindowScale)
            {
                PeakWindowScale=S;
                PeakWindowTemp=TS.TreadC;
                PeakWindowPress=TS.PressureKPa;
            }
        }
        const double MidWear=TS.Wear;
        const double MidCarcass=TS.CarcassC;

        // Phase B: Push into overheat via heavy sustained sliding (high slip angle + wheelspin).
        TourTire::FInputs InPush=InWarm;
        InPush.LoadN=5200.; InPush.ForwardSpeed=55.; InPush.SlipRatio=.22; InPush.SlipAngle=.22;
        for (int32 K=0; K<180; ++K)
            TourTire::EvaluateStateful(TS,InPush,TP,TourTire::ECombinedMode::FrictionEllipse,.5);
        const double OverheatTemp=TS.TreadC;
        const double OverheatPress=TS.PressureKPa;
        const double OverheatScale=TourTire::ThermalGripScale(TS.TreadC,TP)*TourTire::PressureGripScale(TS.PressureKPa,TP);
        const double EndWear=TS.Wear;
        const double EndWearScale=TourTire::WearGripScale(TS,TP);

        Print(FString::Printf(TEXT("tire_stint cold=%.1fC/%.1fkPa (%.3f) -> peak=%.1fC/%.1fkPa (%.3f) -> hot=%.1fC/%.1fkPa (%.3f) carcass=%.1fC wear=%.4f->%.4f (scale=%.3f)"),
            ColdTemp,ColdPress,ColdScale,PeakWindowTemp,PeakWindowPress,PeakWindowScale,
            OverheatTemp,OverheatPress,OverheatScale,MidCarcass,MidWear,EndWear,EndWearScale));
        TestTrue(TEXT("GT3 slick stint shows cold->optimal warmup, hot pressure rise, overheat grip falloff, and progressive wear"),
            PeakWindowTemp>=TP.WindowLowC && PeakWindowTemp<=TP.WindowHighC &&
            PeakWindowScale>ColdScale+.04 &&
            PeakWindowPress>ColdPress+12. &&
            OverheatTemp>TP.WindowHighC+5. &&
            OverheatScale<PeakWindowScale-.03 &&
            MidCarcass>ColdTemp+10. &&
            EndWear>MidWear && EndWearScale<1.);
    }

    // 3. GT3 Drexler mechanical LSD: preload, power ramp (RWD exit), and coast ramp (trail-brake/lift).
    {
        TourDrivetrain::FDifferentialConfig Lsd;
        Lsd.Mode=TourDrivetrain::FDifferentialConfig::EMode::Lsd;
        Lsd.PreloadNm=Gt3Prof.LsdPreloadNm;
        Lsd.PowerLock=Gt3Prof.LsdPowerLock;
        Lsd.CoastLock=Gt3Prof.LsdCoastLock;
        Lsd.LockingTorqueCapNm=1600.;
        Lsd.ViscousNmPerRadPerSec=12.;
        Lsd.LockSpeedRefRadPerSec=1.5;

        // Preload at zero axle torque with wheel speed differential (left faster than right).
        const auto Pre=TourDrivetrain::Split(Lsd,nullptr,0.,83.,80.,3000.,3000.,Gt3Prof.WheelRadiusM,0.,Gt3Prof.HalfTrackM);
        // Power lock under RWD exit (+1800 Nm) with inside left wheel spinning faster.
        const auto Pow=TourDrivetrain::Split(Lsd,nullptr,1800.,85.,80.,3000.,3000.,Gt3Prof.WheelRadiusM,0.,Gt3Prof.HalfTrackM);
        // Coast lock under trail-braking / lift (-600 Nm) vs same magnitude power (+600 Nm).
        const auto Cst=TourDrivetrain::Split(Lsd,nullptr,-600.,83.,80.,3000.,3000.,Gt3Prof.WheelRadiusM,0.,Gt3Prof.HalfTrackM);
        const auto Pow600=TourDrivetrain::Split(Lsd,nullptr,600.,83.,80.,3000.,3000.,Gt3Prof.WheelRadiusM,0.,Gt3Prof.HalfTrackM);

        Print(FString::Printf(TEXT("lsd_gt3 preload=%.1fNm power_lock=%.1fNm (TL=%.0f TR=%.0f) coast600=%.1fNm vs power600=%.1fNm"),
            Pre.LockTorqueNm,Pow.LockTorqueNm,Pow.TorqueLeftNm,Pow.TorqueRightNm,
            Cst.LockTorqueNm,Pow600.LockTorqueNm));
        TestTrue(TEXT("GT3 Drexler LSD has positive preload, transfers power torque to slower outside wheel, and engages steeper coast ramp under lift/braking"),
            Pre.LockTorqueNm>=Gt3Prof.LsdPreloadNm &&
            Pow.TorqueRightNm>Pow.TorqueLeftNm+500. &&
            Pow.LockTorqueNm>Pre.LockTorqueNm+400. &&
            Cst.LockTorqueNm>Pow600.LockTorqueNm+40.);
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGt3Step9FeelStabilityBrakingTest,
    "UnrealTour.Drive.GT3Step9FeelStabilityBraking",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::ProductFilter)
bool FTourGt3Step9FeelStabilityBrakingTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const FVehicleProfile Su7Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));
    const double Dt=1./60.;
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeBody=[&](const FVehicleProfile& Prof,double SpeedMps)
    {
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50);
        B.V=FVector(SpeedMps,0.,0.);
        B.W=FVector::ZeroVector;
        B.R=FQuat::Identity;
        B.Moment=Prof.bGT3() ? FVector(472.3,2331.3,2725.7) : FVector(950.,5200.,5700.);
        B.Gravity=-9.81;
        B.MassKg=Prof.MassKg;
        return B;
    };
    auto Print=[](const FString& Line)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR STEP9 %s"),*Line);
    };

    // 1. Measure exact fender/wheel-arch vertical clearance on SM_GT3_Shell and SM_Sable_Shell
    //    directly above each tire's footprint, then compare against heavy-braking max jounce.
    {
        auto MeasureArchAndBrakeJounce=[&](const TCHAR* Name,const TCHAR* ShellPath,
            const FTourWheelLayout& Layout,const FVehicleProfile& Prof,double BrakeStartKph)
        {
            double MinArchZFrontCm=1e9, MinArchZRearCm=1e9, MaxArchZFrontCm=-1e9;
            double CrownInZ=1e9, CrownMidZ=1e9, CrownOutZ=1e9, CrownTopZ=-1e9;
            // For each Y slice across the front tire width (inner -> center -> outer),
            // find the highest (exterior top) fender surface Z directly over the tire crown
            // so we know the exact millimeter at which a rising tire pokes out above the fender!
            double TopSkinZ[7]={-1e9,-1e9,-1e9,-1e9,-1e9,-1e9,-1e9};
            const double YOffsets[7]={-15.,-10.,-5.,0.,5.,10.,15.};
            int32 FrontVerts=0, RearVerts=0;
            if (UStaticMesh* SM=LoadObject<UStaticMesh>(nullptr,ShellPath))
            {
                if (SM->GetRenderData() && SM->GetRenderData()->LODResources.Num()>0)
                {
                    const auto& PosBuf=SM->GetRenderData()->LODResources[0].VertexBuffers.PositionVertexBuffer;
                    const uint32 NumV=PosBuf.GetNumVertices();
                    const double TireTopZ=Layout.Radius-50.+Layout.Radius; // Hub.Z + Radius = 2*Radius - 50
                    for (uint32 V=0; V<NumV; ++V)
                    {
                        const FVector3f P=PosBuf.VertexPosition(V);
                        const double AbsY=FMath::Abs(double(P.Y));
                        if (FMath::Abs(double(P.X)-Layout.Front)<=12. &&
                            FMath::Abs(AbsY-Layout.HalfTrack)<=16. &&
                            double(P.Z)>=TireTopZ-2. && double(P.Z)<=TireTopZ+25.)
                        {
                            MinArchZFrontCm=FMath::Min(MinArchZFrontCm,double(P.Z));
                            MaxArchZFrontCm=FMath::Max(MaxArchZFrontCm,double(P.Z));
                            ++FrontVerts;
                        }
                        if (FMath::Abs(double(P.X)-Layout.Front)<=6. && double(P.Z)>=TireTopZ-5. && double(P.Z)<=TireTopZ+35.)
                        {
                            if (FMath::Abs(AbsY-(Layout.HalfTrack-10.))<=3.) CrownInZ=FMath::Min(CrownInZ,double(P.Z));
                            if (FMath::Abs(AbsY-Layout.HalfTrack)<=3.) { CrownMidZ=FMath::Min(CrownMidZ,double(P.Z)); CrownTopZ=FMath::Max(CrownTopZ,double(P.Z)); }
                            if (FMath::Abs(AbsY-(Layout.HalfTrack+10.))<=3.) CrownOutZ=FMath::Min(CrownOutZ,double(P.Z));
                            for (int32 S=0; S<7; ++S)
                                if (FMath::Abs(AbsY-(Layout.HalfTrack+YOffsets[S]))<=2.5)
                                    TopSkinZ[S]=FMath::Max(TopSkinZ[S],double(P.Z));
                        }
                        if (FMath::Abs(double(P.X)+Layout.Rear)<=12. &&
                            FMath::Abs(AbsY-Layout.HalfTrack)<=16. &&
                            double(P.Z)>=TireTopZ-2. && double(P.Z)<=TireTopZ+25.)
                        {
                            MinArchZRearCm=FMath::Min(MinArchZRearCm,double(P.Z));
                            ++RearVerts;
                        }
                    }
                }
            }
            const double StaticTireTopCm=2.*Layout.Radius-50.;
            const double FrontClearanceCm=FrontVerts>0 ? (MinArchZFrontCm-StaticTireTopCm) : -1.;
            const double RearClearanceCm=RearVerts>0 ? (MinArchZRearCm-StaticTireTopCm) : -1.;
            // Also inspect the actual front wheel static mesh bounding box Y/Z extents!
            const TCHAR* WheelPath=Prof.bGT3()
                ? TEXT("/Game/Vehicle/GT3/SM_GT3_WheelFL.SM_GT3_WheelFL")
                : TEXT("/Game/Vehicle/SM_Sable_WheelL.SM_Sable_WheelL");
            FVector WheelExt=FVector::ZeroVector;
            if (UStaticMesh* WSM=LoadObject<UStaticMesh>(nullptr,WheelPath))
                WheelExt=WSM->GetBoundingBox().GetExtent();

            // Run heavy straight-line braking from BrakeStartKph -> 0 and measure max front/rear
            // suspension travel (physics TravelM AND world-vertical visual mount drop 50 - Mount.Z).
            FVehicleState VS; VS.ApplyProfile(Prof);
            if (Prof.bGT3()) { VS.Gear=5; VS.PendingGear=5; VS.ClutchEngagement=1.; VS.EngineRpm=7400.; }
            TourContact::FBody B=MakeBody(Prof,BrakeStartKph/3.6);
            FBattery Pack;
            double MaxFrontTravelCm=0., MaxRearTravelCm=0., MaxVisualDropFrontCm=0., MinPitchDeg=0., MinZCm=1e9;
            for (int32 K=0; K<360 && B.V.X>.5; ++K)
            {
                TourContact::FControls C; C.Brake=1.;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                MaxFrontTravelCm=FMath::Max(MaxFrontTravelCm,100.*FMath::Max(Res.Tires[0].TravelM,Res.Tires[1].TravelM));
                MaxRearTravelCm=FMath::Max(MaxRearTravelCm,100.*FMath::Max(Res.Tires[2].TravelM,Res.Tires[3].TravelM));
                const FVector FMount=B.X+B.R.RotateVector(FVector(Layout.Front*.01,Layout.HalfTrack*.01,0.));
                MaxVisualDropFrontCm=FMath::Max(MaxVisualDropFrontCm,50.-100.*FMount.Z);
                const double PitchDeg=FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(B.R.GetForwardVector().Z,-1.,1.)));
                MinPitchDeg=FMath::Min(MinPitchDeg,PitchDeg);
                MinZCm=FMath::Min(MinZCm,100.*B.X.Z);
            }
            Print(FString::Printf(TEXT("fender_clip car=%s wheelHalfW=%.2f R=%.2f tireTop=%.2fcm topSkinY[-15..+15]=%.1f/%.1f/%.1f/%.1f/%.1f/%.1f/%.1fcm maxPhysJounceF=%.2fcm maxVisDropF=%.2fcm maxJounceR=%.2fcm minPitch=%.2fdeg minCgZ=%.2fcm"),
                Name,WheelExt.Y,WheelExt.Z,StaticTireTopCm,
                TopSkinZ[0],TopSkinZ[1],TopSkinZ[2],TopSkinZ[3],TopSkinZ[4],TopSkinZ[5],TopSkinZ[6],
                MaxFrontTravelCm,MaxVisualDropFrontCm,MaxRearTravelCm,MinPitchDeg,MinZCm));
            const double OuterClearanceCm=Prof.bGT3()
                ? (TopSkinZ[6]-StaticTireTopCm)   // GT3 wide 305 mm tire outer shoulder at +15 cm
                : (TopSkinZ[5]-StaticTireTopCm);  // SU7 12.5 cm half-width tire outer shoulder at +10..12.5 cm
            TestTrue(FString::Printf(TEXT("%s heavy-braking front jounce stays strictly below exterior fender top clearance (zero wheel clip)"),Name),
                OuterClearanceCm>3.0 && MaxFrontTravelCm<OuterClearanceCm-.15 && MaxVisualDropFrontCm<OuterClearanceCm-.15);
        };
        MeasureArchAndBrakeJounce(TEXT("GT3"),TEXT("/Game/Vehicle/GT3/SM_GT3_Shell.SM_GT3_Shell"),GT3Layout,Gt3Prof,250.);
        MeasureArchAndBrakeJounce(TEXT("SU7"),TEXT("/Game/Vehicle/SM_Sable_Shell.SM_Sable_Shell"),SU7Layout,Su7Prof,300.);
    }

    // 2. Post-steering-release audit (coupled chassis + camera + steering) at 80 / 140 / 200 km/h
    //    across keyboard, gamepad, and wheel.
    {
        struct FInSpec { const TCHAR* Name; bool bDigital; TourSteering::FInputFilter F; };
        TourSteering::FInputFilter KbF; KbF.Deadzone=.11; KbF.QuadraticMix=.48;
        TourSteering::FInputFilter PadF; PadF.Deadzone=.11; PadF.QuadraticMix=.48;
        TourSteering::FInputFilter WhlF; WhlF.Deadzone=0.; WhlF.QuadraticMix=0.; WhlF.WheelRatePerS=18.; WhlF.ReturnRatePerS=18.;
        const FInSpec Specs[]={{TEXT("kb"),true,KbF},{TEXT("pad"),false,PadF},{TEXT("whl"),false,WhlF}};
        const double PeakAlphaDeg=FMath::RadiansToDegrees(TourTire::FParams{}.PeakSlipAngle);
        for (const auto& Sp : Specs)
        {
            for (double Kph : {80., 140., 200.})
            {
                FVehicleState VS; VS.ApplyProfile(Gt3Prof);
                VS.Gear=(Kph<100.) ? 2 : (Kph<165. ? 3 : 4);
                VS.PendingGear=VS.Gear; VS.ClutchEngagement=1.; VS.EngineRpm=6200.;
                TourContact::FBody B=MakeBody(Gt3Prof,Kph/3.6);
                FBattery Pack;
                FTourChaseCamera Cam;
                float CurNorm=0.f;
                const float Amp=(Kph>=180.) ? .50f : .75f;
                double SteerAtRel=0., YawAtRel=0., CamAimAtRel=0., CamOrbitAtRel=0.;
                double SteerRet05S=-1., YawSettle2S=-1., CamSettle05S=-1.;
                double PostYawOvershootDps=0., PostCamOvershootDeg=0., PeakSlipDeg=0., PeakYawDps=0.;
                double RelSign=1., CamSign=1.;
                for (int32 K=0; K<240; ++K)
                {
                    const double T=K*Dt;
                    const float RawCmd=(T>=.20 && T<1.20) ? Amp : 0.f;
                    const float BaseCmd=Sp.bDigital ? RawCmd : float(TourSteering::ApplyCurve(RawCmd,Sp.F));
                    const double SideslipRadNow=FMath::Atan2(B.V|B.R.GetRightVector(),FMath::Max(1.,B.V|B.R.GetForwardVector()));
                    const float Cmd=float(TourSteering::SpeedScaledDemand(BaseCmd,B.V.Size2D(),B.W.Z,SideslipRadNow));
                    const double Lim=TourSteering::PhysicalSteerLimitDeg(B.V.Size2D(),Gt3Prof.WheelbaseM,26.,PeakAlphaDeg,2.05*9.81);
                    CurNorm=TourDrive::ManualSteer(CurNorm,Cmd,float(Dt),Sp.bDigital,Sp.F);
                    const double SteerDeg=CurNorm*Lim;
                    TourContact::FControls C; C.Pedal=.42; C.Steer=SteerDeg;
                    TourContact::FResult Res;
                    TourContact::Solve(B,C,Pack,Dt,16,Flat,
                        [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                        Res,&VS);
                    B.Advance(Res.Force,Res.Torque,Dt);
                    const double HeadingDeg=B.R.Rotator().Yaw;
                    const double YawDps=FMath::RadiansToDegrees(B.W.Z);
                    const double SlipDeg=FMath::RadiansToDegrees(FMath::Atan2(B.V|B.R.GetRightVector(),FMath::Max(1.,B.V|B.R.GetForwardVector())));
                    Cam.Update(Dt,B.V,HeadingDeg,YawDps,0.);
                    const double CamOrbitDeg=FMath::RadiansToDegrees(FMath::Atan2(-Cam.Offset.Y,-Cam.Offset.X));
                    PeakYawDps=FMath::Max(PeakYawDps,FMath::Abs(YawDps));
                    PeakSlipDeg=FMath::Max(PeakSlipDeg,FMath::Abs(SlipDeg));
                    if (K==71) // T = 1.183 s, just before release at 1.20 s
                    {
                        SteerAtRel=SteerDeg; YawAtRel=YawDps;
                        CamAimAtRel=Cam.Aim.Yaw; CamOrbitAtRel=CamOrbitDeg;
                        RelSign=YawDps>=0. ? 1. : -1.;
                        CamSign=Cam.Aim.Yaw>=0. ? 1. : -1.;
                    }
                    if (T>=1.20)
                    {
                        const double DT=T-1.20;
                        if (SteerRet05S<0. && FMath::Abs(SteerDeg)<=FMath::Max(.05,FMath::Abs(SteerAtRel)*.05))
                            SteerRet05S=DT;
                        if (YawSettle2S<0. && FMath::Abs(YawDps)<2.0)
                            YawSettle2S=DT;
                        if (CamSettle05S<0. && FMath::Abs(Cam.Aim.Yaw)<.50)
                            CamSettle05S=DT;
                        PostYawOvershootDps=FMath::Max(PostYawOvershootDps,-YawDps*RelSign);
                        PostCamOvershootDeg=FMath::Max(PostCamOvershootDeg,-Cam.Aim.Yaw*CamSign);
                    }
                }
                Print(FString::Printf(TEXT("post_release in=%s %.0fkph steerRel=%.2fdeg steerRet05=%.3fs yawRel=%.1fdps yawSettle2=%.3fs yawOver=%.2fdps slipPeak=%.2fdeg camAimRel=%.2fdeg camOrbitRel=%.2fdeg camSettle05=%.3fs camOver=%.2fdeg"),
                    Sp.Name,Kph,SteerAtRel,SteerRet05S,YawAtRel,YawSettle2S,PostYawOvershootDps,PeakSlipDeg,
                    CamAimAtRel,CamOrbitAtRel,CamSettle05S,PostCamOvershootDeg));
                TestTrue(FString::Printf(TEXT("post_release %s %.0fkph crisp return, yaw settle, and tight chase cam settle with zero overshoot"),Sp.Name,Kph),
                    SteerRet05S>0. && SteerRet05S<=.185 &&
                    YawSettle2S>0. && YawSettle2S<=.52 &&
                    PostYawOvershootDps<.50 &&
                    FMath::Abs(CamOrbitAtRel)<3.5 &&
                    CamSettle05S>0. && CamSettle05S<=.46 &&
                    PostCamOvershootDeg<.10);
            }
        }
    }

    // 3. High-speed 180 / 220 / 250 km/h sweeper stability & steady-state balance audit (both 1.6 deg limit sweeper & 2.8 deg over-driven).
    {
        for (double SteerTarget : {1.6, 2.8})
        for (double Kph : {180., 220., 250.})
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.AssistConfig.TcLevel=0.; VS.AssistConfig.EscLevel=0.; // pure chassis stability
            VS.Gear=(Kph<200.) ? 4 : 5; VS.PendingGear=VS.Gear; VS.ClutchEngagement=1.; VS.EngineRpm=7000.;
            TourContact::FBody B=MakeBody(Gt3Prof,Kph/3.6);
            FBattery Pack;
            double SteadyLatG=0., SteadySlipDeg=0., FrontAlphaDeg=0., RearAlphaDeg=0.;
            double CpBehindCgM=0., AeroFrontShare=0., GripFrontShare=0., PeakSlipDeg=0.;
            for (int32 K=0; K<180; ++K)
            {
                const double T=K*Dt;
                TourContact::FControls C;
                C.Pedal=FMath::Clamp(.55+(Kph/3.6-B.V.Size2D())*.2,0.,1.);
                C.Steer=FMath::SmoothStep(0.,.4,T)*SteerTarget;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                const double SlipDeg=FMath::RadiansToDegrees(FMath::Atan2(B.V|B.R.GetRightVector(),FMath::Max(1.,B.V|B.R.GetForwardVector())));
                PeakSlipDeg=FMath::Max(PeakSlipDeg,FMath::Abs(SlipDeg));
                if (K==170)
                {
                    SteadyLatG=FMath::Abs(((B.W^B.V)|B.R.GetRightVector())/9.81);
                    SteadySlipDeg=SlipDeg;
                    FrontAlphaDeg=FMath::RadiansToDegrees(.5*(Res.Tires[0].SlipAngleRad+Res.Tires[1].SlipAngleRad));
                    RearAlphaDeg=FMath::RadiansToDegrees(.5*(Res.Tires[2].SlipAngleRad+Res.Tires[3].SlipAngleRad));
                    CpBehindCgM=Res.Power.AeroCopFromFrontM-Gt3Prof.CgFromFrontAxleM;
                    const double Af=Res.Power.AeroWheelDownN[0]+Res.Power.AeroWheelDownN[1];
                    const double Ar=Res.Power.AeroWheelDownN[2]+Res.Power.AeroWheelDownN[3];
                    AeroFrontShare=(Af+Ar)>1. ? Af/(Af+Ar) : 0.;
                    const double Gf=Res.Power.Wheel[0].GripN+Res.Power.Wheel[1].GripN;
                    const double Gr=Res.Power.Wheel[2].GripN+Res.Power.Wheel[3].GripN;
                    GripFrontShare=(Gf+Gr)>1. ? Gf/(Gf+Gr) : 0.;
                }
            }
            // Understeer indicator: |alpha_f| - |alpha_r| (> 0 = understeer / planted, < 0 = oversteer!)
            const double UsDeg=FMath::Abs(FrontAlphaDeg)-FMath::Abs(RearAlphaDeg);
            Print(FString::Printf(TEXT("hs_sweeper steer=%.1f %.0fkph latG=%.2fg slip=%.2fdeg (peak=%.2f) alphaF=%.2fdeg alphaR=%.2fdeg US=%.2fdeg cpBehindCg=%.3fm aeroF=%.3f gripF=%.3f"),
                SteerTarget,Kph,SteadyLatG,SteadySlipDeg,PeakSlipDeg,FrontAlphaDeg,RearAlphaDeg,UsDeg,CpBehindCgM,AeroFrontShare,GripFrontShare));
            const double SlipGateDeg=(SteerTarget<2.0) ? 4.5 : 10.0;
            TestTrue(FString::Printf(TEXT("hs_sweeper steer=%.1f %.0fkph weathervane-stable CoP behind CG and planted high-speed balance (no snap oversteer)"),SteerTarget,Kph),
                CpBehindCgM>.04 && UsDeg>.50 && PeakSlipDeg<SlipGateDeg);
        }
    }

    // 4. Full braking chain audit: 250->80, 200->0, 100->0 km/h (cold 40C & warm 250C pads, digital & analog).
    {
        auto RunBrakeAudit=[&](const TCHAR* Tag,double StartKph,double EndKph,double InitPadC,bool bDigital)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            VS.Gear=(StartKph>210.) ? 5 : (StartKph>150. ? 4 : 2);
            VS.PendingGear=VS.Gear; VS.ClutchEngagement=1.;
            const double WheelRadS=(StartKph/3.6)/FMath::Max(.1,Gt3Prof.WheelRadiusM);
            const double TotalRatio=Gt3Prof.GearRatios[VS.Gear-1]*Gt3Prof.FinalDrive;
            VS.EngineRpm=FMath::Clamp(WheelRadS*TotalRatio*60./(2.*UE_DOUBLE_PI),Gt3Prof.IdleRpm,Gt3Prof.RedlineRpm);
            for (int32 I=0; I<4; ++I)
            {
                VS.BrakeControllerState.Thermal[I].PadC=InitPadC;
                VS.BrakeControllerState.Thermal[I].DiscSurfaceC=InitPadC;
                VS.BrakeControllerState.Thermal[I].DiscBulkC=InitPadC;
            }
            TourContact::FBody B=MakeBody(Gt3Prof,StartKph/3.6);
            FBattery Pack;
            const double X0=B.X.X;
            double T=0., PeakG=0., TTo15G=-1., TAtPeakG=0., SumAbsDuty=0.;
            double MaxFrontBrakeN=0., MaxFrontGripAtBrakeN=0., BrakeUtilAt03S=0.;
            TArray<double> DecelTrace;
            int32 Steps=0;
            for (int32 K=0; K<600 && B.V.X>(EndKph/3.6)+.05; ++K)
            {
                const double Vx0=B.V.X;
                TourContact::FControls C; C.Brake=bDigital ? 1.0 : 0.995;
                TourContact::FResult Res;
                TourContact::Solve(B,C,Pack,Dt,16,Flat,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS);
                B.Advance(Res.Force,Res.Torque,Dt);
                T+=Dt; ++Steps;
                const double G=(Vx0-B.V.X)/(Dt*9.81);
                DecelTrace.Add(G);
                if (G>PeakG) { PeakG=G; TAtPeakG=T; }
                if (TTo15G<0. && G>=1.50) TTo15G=T;
                SumAbsDuty+=.5*(Res.Power.Wheel[0].BrakeAbsDuty+Res.Power.Wheel[1].BrakeAbsDuty);
                MaxFrontBrakeN=FMath::Max(MaxFrontBrakeN,FMath::Abs(Res.Power.Wheel[0].BrakeN));
                if (K==18) // T=0.30s
                {
                    MaxFrontGripAtBrakeN=Res.Power.Wheel[0].GripN;
                    BrakeUtilAt03S=FMath::Abs(Res.Power.Wheel[0].BrakeN)/FMath::Max(1.,Res.Power.Wheel[0].GripN);
                }
            }
            double TTo90PeakMs=-1.;
            for (int32 K=0; K<DecelTrace.Num(); ++K)
            {
                if (DecelTrace[K]>=.90*PeakG) { TTo90PeakMs=(K+1)*Dt*1000.; break; }
            }
            const double Dist=B.X.X-X0;
            const double V0=StartKph/3.6, V1=EndKph/3.6;
            const double AvgG=(V0*V0-V1*V1)/(2.*FMath::Max(.1,Dist)*9.81);
            Print(FString::Printf(TEXT("brake_chain %s %.0f->%.0f dist=%.2fm t=%.2fs avgG=%.2fg peakG=%.2fg t90ms=%.0f t15gms=%.0f absDuty=%.2f fBrakeN=%.0f fGrip03N=%.0f fUtil03=%.2f"),
                Tag,StartKph,EndKph,Dist,T,AvgG,PeakG,TTo90PeakMs,TTo15G*1000.,
                Steps>0 ? SumAbsDuty/Steps : 0.,MaxFrontBrakeN,MaxFrontGripAtBrakeN,BrakeUtilAt03S));
            if (StartKph>=240.)
                TestTrue(FString::Printf(TEXT("brake_chain %s 250->80 delivers crisp >=2.05g downforce-assisted GT3 braking (<=70ms rise, ABS active)"),Tag),
                    PeakG>=2.05 && TTo90PeakMs>0. && TTo90PeakMs<=70. && (Steps>0 ? SumAbsDuty/Steps : 0.)>=.75 && Dist<131.);
            else if (StartKph>=190.)
                TestTrue(FString::Printf(TEXT("brake_chain %s 200->0 within real FIA GT3 Pirelli DHE 95-108 m band with >=1.88g initial bite"),Tag),
                    Dist>=95. && Dist<=108. && PeakG>=1.88 && TTo90PeakMs<=70.);
            else
                TestTrue(FString::Printf(TEXT("brake_chain %s 100->0 within real FIA GT3 Pirelli DHE 26-29 m band"),Tag),
                    Dist>=26. && Dist<=29. && PeakG>=1.50 && TTo90PeakMs<=70.);
        };
        RunBrakeAudit(TEXT("cold_kb"),250.,80.,40.,true);
        RunBrakeAudit(TEXT("warm_kb"),250.,80.,250.,true);
        RunBrakeAudit(TEXT("warm_an"),250.,80.,250.,false);
        RunBrakeAudit(TEXT("cold_kb"),200.,0.,40.,true);
        RunBrakeAudit(TEXT("warm_kb"),200.,0.,250.,true);
        RunBrakeAudit(TEXT("cold_kb"),100.,0.,40.,true);
        RunBrakeAudit(TEXT("warm_kb"),100.,0.,250.,true);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGt3Step10SlickGripTest,
    "UnrealTour.Drive.GT3Step10SlickGrip",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourGt3Step10SlickGripTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const FVehicleProfile Su7Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));
    const double Dt=1./60.;
    auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
    auto MakeGt3Body=[&](double SpeedMps)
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
        UE_LOG(LogTemp,Display,TEXT("TOUR STEP10 %s"),*Line);
    };

    // 1. Strict GT3 vs SU7 compound separation & Pirelli P Zero DHE parameter integrity.
    {
        FVehicleState Gt3State, Su7State;
        Gt3State.ApplyProfile(Gt3Prof);
        Su7State.ApplyProfile(Su7Prof);
        const auto Road=TourBrakeGrip::FCompoundSpec::RoadPS4S();
        Print(FString::Printf(TEXT("compound gt3_mu=%.3f (surf=%.3f/%.3f/%.3f/%.3f/%.3f) loadSlope=%.3f clamp=[%.2f,%.2f] su7_mu=%.3f"),
            Gt3State.Compound.DryMu,Gt3State.Params.SurfaceMu[0],Gt3State.Params.SurfaceMu[1],
            Gt3State.Params.SurfaceMu[2],Gt3State.Params.SurfaceMu[3],Gt3State.Params.SurfaceMu[4],
            Gt3State.Params.LoadSlope,Gt3State.Params.LoadClampMin,Gt3State.Params.LoadClampMax,
            Su7State.Compound.DryMu));
        TestTrue(TEXT("GT3 uses Pirelli P Zero DHE dry slick in [1.58, 1.62] with staggered load refs, thermal/pressure window, and breakaway settings"),
            Gt3State.Compound.DryMu>=1.58 && Gt3State.Compound.DryMu<=1.62 &&
            FMath::IsNearlyEqual(Gt3State.Params.SurfaceMu[0],Gt3State.Compound.DryMu,1e-9) &&
            FMath::IsNearlyEqual(Gt3State.FrontLoadRefN,2915.,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.RearLoadRefN,3725.,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.Params.WindowLowC,72.,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.Params.WindowHighC,102.,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.Params.ColdPressureKPa,155.,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.Params.PressureOptimalKPa,186.,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.Params.SlideGrip,.76,1e-9) &&
            FMath::IsNearlyEqual(Gt3State.Params.SlideWidth,.65,1e-9) &&
            FMath::IsNearlyEqual(Gt3State.CombinedLateralYield,.55,1e-9));
        const auto& Brake=Gt3State.BrakeControllerConfig;
        TestTrue(TEXT("DHE load sensitivity, thermal coupling and lateral scale"),
            Gt3State.Params.LoadSlope==.104 && Gt3State.Params.LoadClampMax==1.04 &&
            Gt3State.Params.HeatFraction==.060 && Gt3State.ActiveLateralGripScale==1.);
        TestTrue(TEXT("GT3 master pressure (bar), rise time (s) and ABS map"),
            Brake.Hardware.Master.MaxLinePressureBar==112. && Brake.Hardware.Master.AttackTauS==.030 &&
            Brake.Abs.TargetSlip==.071 && Brake.Abs.LowSlip==.059 &&
            Brake.Abs.HighSlip==.108 && Brake.Abs.FeedForwardGain==.90);
        TestTrue(TEXT("GT3 dry slick surface friction stays physically ordered and wet/grass are not inflated above grooved road tires"),
            Gt3State.Compound.DryMu>Gt3State.Compound.KerbMu &&
            Gt3State.Compound.KerbMu>Gt3State.Compound.WetMu &&
            Gt3State.Compound.WetMu>Gt3State.Compound.GravelMu &&
            Gt3State.Compound.GravelMu>Gt3State.Compound.GrassMu &&
            Gt3State.Compound.WetMu<Road.WetMu &&
            Gt3State.Compound.GrassMu<=Road.GrassMu);
        TestTrue(TEXT("SU7 Ultra stays bit-identical on RaceSlickGT3 (DryMu=1.44, LoadRef=6600, LoadSlope=0.06)"),
            FMath::IsNearlyEqual(Su7State.Compound.DryMu,1.44,1e-9) &&
            FMath::IsNearlyEqual(Su7State.Params.SurfaceMu[0],1.44,1e-9) &&
            FMath::IsNearlyEqual(Su7State.Params.LoadRefN,6600.,1e-9) &&
            FMath::IsNearlyEqual(Su7State.Params.LoadSlope,.06,1e-9));
    }

    // 2. Real FIA GT3 aero-assisted high-speed cornering G across Silverstone sweepers
    //    (180 / 220 / 250 km/h): neutral-entry cornering (light maintenance throttle as
    //    in Copse / Maggotts-Becketts / Stowe) verifies real FIA GT3 1.8-2.3 g lateral
    //    capability with aero, monotonic aero gain with speed, and planted balance.
    {
        double PeakGBySpeed[3]={0.,0.,0.};
        const double SpeedsKph[3]={180.,220.,250.};
        for (int32 S=0; S<3; ++S)
        {
            const double Kph=SpeedsKph[S];
            const double TargetV=Kph/3.6;
            double BestLatG=0., UsAtBest=0., CpAtBest=0., SlipAtBest=0., MaxSlipAtBest=0.;
            double AlphaFAtBest=0., AlphaRAtBest=0., SpeedAtBestKph=0., BestSteer=0.;
            for (double SteerTarget : {2.4, 2.8, 3.2, 3.6, 4.0})
            {
                FVehicleState VS; VS.ApplyProfile(Gt3Prof);
                VS.AssistConfig.TcLevel=0.; VS.AssistConfig.EscLevel=0.;
                VS.Gear=(Kph<200.) ? 4 : 5; VS.PendingGear=VS.Gear; VS.ClutchEngagement=1.; VS.EngineRpm=7000.;
                TourContact::FBody B=MakeGt3Body((Kph+4.)/3.6);
                FBattery Pack;
                double RunPeakLatG=0., RunUs=0., RunCp=0., RunSlip=0., RunMaxSlip=0.;
                double RunAlphaF=0., RunAlphaR=0., RunSpeedKph=0.;
                for (int32 K=0; K<90; ++K)
                {
                    const double T=K*Dt;
                    TourContact::FControls C;
                    // Neutral/maintenance sweeper throttle: avoids heavy RWD squat
                    // unloading the front axle on turn-in while holding target speed.
                    C.Pedal=FMath::Clamp(.25+(TargetV-B.V.Size2D())*.15,0.,.65);
                    C.Steer=FMath::SmoothStep(0.,.45,T)*SteerTarget;
                    TourContact::FResult Res;
                    TourContact::Solve(B,C,Pack,Dt,16,Flat,
                        [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                        Res,&VS);
                    B.Advance(Res.Force,Res.Torque,Dt);
                    // Measure true physical lateral acceleration (Fy / m / g) rather
                    // than centripetal r*Vx so turn-in yaw-rate overshoot cannot bias it.
                    const double LatG=FMath::Abs((Res.Force|B.R.GetRightVector())/(Gt3Prof.MassKg*9.81));
                    const double SlipDeg=FMath::RadiansToDegrees(FMath::Atan2(
                        B.V|B.R.GetRightVector(),FMath::Max(1.,B.V|B.R.GetForwardVector())));
                    RunMaxSlip=FMath::Max(RunMaxSlip,FMath::Abs(SlipDeg));
                    if (T>=.65 && LatG>RunPeakLatG && FMath::Abs(SlipDeg)<6.5)
                    {
                        RunPeakLatG=LatG;
                        RunSlip=SlipDeg;
                        RunAlphaF=FMath::RadiansToDegrees(.5*(Res.Tires[0].SlipAngleRad+Res.Tires[1].SlipAngleRad));
                        RunAlphaR=FMath::RadiansToDegrees(.5*(Res.Tires[2].SlipAngleRad+Res.Tires[3].SlipAngleRad));
                        RunUs=FMath::Abs(RunAlphaF)-FMath::Abs(RunAlphaR);
                        RunCp=Res.Power.AeroCopFromFrontM-Gt3Prof.CgFromFrontAxleM;
                        RunSpeedKph=B.V.Size2D()*3.6;
                    }
                }
                if (RunPeakLatG>BestLatG)
                {
                    BestLatG=RunPeakLatG; UsAtBest=RunUs; CpAtBest=RunCp;
                    SlipAtBest=RunSlip; MaxSlipAtBest=RunMaxSlip;
                    AlphaFAtBest=RunAlphaF; AlphaRAtBest=RunAlphaR;
                    SpeedAtBestKph=RunSpeedKph; BestSteer=SteerTarget;
                }
            }
            PeakGBySpeed[S]=BestLatG;
            Print(FString::Printf(TEXT("sweeper_limit %.0fkph (steer=%.1f v=%.1f) peakLatG=%.2fg slip=%.2fdeg (max=%.2f) alphaF=%.2fdeg alphaR=%.2fdeg US=%.2fdeg cpBehindCg=%.3fm"),
                Kph,BestSteer,SpeedAtBestKph,BestLatG,SlipAtBest,MaxSlipAtBest,AlphaFAtBest,AlphaRAtBest,UsAtBest,CpAtBest));
            const double MinLatG=(Kph>=210.) ? 1.80 : 1.65;
            TestTrue(FString::Printf(TEXT("GT3 Pirelli DHE %.0fkph limit sweeper achieves real FIA GT3 aero cornering G (1.8-2.3 g at 220-250 kph) with planted stability"),Kph),
                BestLatG>=MinLatG && BestLatG<=2.30 && CpAtBest>.04 && UsAtBest>.50 && MaxSlipAtBest<8.0);
        }
        TestTrue(TEXT("GT3 high-speed cornering G rises monotonically with aero downforce from 180 to 250 km/h"),
            PeakGBySpeed[1]>PeakGBySpeed[0]+.08 && PeakGBySpeed[2]>PeakGBySpeed[1]+.08);
    }

    // 3. Breakaway & FrictionEllipse combined-slip consistency vs RaceSlickGT3 (1.44).
    {
        FVehicleState Gt3State, Su7State;
        Gt3State.ApplyProfile(Gt3Prof);
        Su7State.ApplyProfile(Su7Prof);
        TourTire::FParams RaceRef=Gt3State.Params;
        TourBrakeGrip::ApplyCompound(TourBrakeGrip::FCompoundSpec::RaceSlickGT3(),RaceRef);
        RaceRef.LoadRefN=Gt3State.Params.LoadRefN;
        RaceRef.LoadSlope=Gt3State.Params.LoadSlope;
        RaceRef.LoadClampMin=Gt3State.Params.LoadClampMin;
        RaceRef.LoadClampMax=Gt3State.Params.LoadClampMax;

        double PeakFyDhe=0., PeakFyOld=0., PeakDegDhe=0., Fy14=0., Fy20=0.;
        for (int32 Deg=1; Deg<=22; ++Deg)
        {
            TourTire::FInputs In;
            In.LoadN=3200.; In.ForwardSpeed=50.; In.SlipRatio=0.;
            In.SlipAngle=FMath::DegreesToRadians(double(Deg));
            In.GripScale=1.; In.Surface=TourTire::ESurface::DryAsphalt;
            const auto ODhe=TourTire::Evaluate(In,Gt3State.Params,TourTire::ECombinedMode::FrictionEllipse);
            const auto OOld=TourTire::Evaluate(In,RaceRef,TourTire::ECombinedMode::FrictionEllipse);
            const double FyAbs=FMath::Abs(ODhe.Fy);
            if (FyAbs>PeakFyDhe) { PeakFyDhe=FyAbs; PeakDegDhe=double(Deg); }
            PeakFyOld=FMath::Max(PeakFyOld,FMath::Abs(OOld.Fy));
            if (Deg==14) Fy14=FyAbs;
            if (Deg==20) Fy20=FyAbs;
        }
        TourTire::FInputs PureLat, Combined;
        PureLat.LoadN=3200.; PureLat.ForwardSpeed=50.; PureLat.SlipRatio=0.;
        PureLat.SlipAngle=FMath::DegreesToRadians(6.5); PureLat.GripScale=1.;
        PureLat.Surface=TourTire::ESurface::DryAsphalt;
        Combined=PureLat; Combined.SlipRatio=-.08;
        const auto OPure=TourTire::Evaluate(PureLat,Gt3State.Params,TourTire::ECombinedMode::FrictionEllipse);
        const auto OComb=TourTire::Evaluate(Combined,Gt3State.Params,TourTire::ECombinedMode::FrictionEllipse);
        Print(FString::Printf(TEXT("slick_breakaway peakDeg=%.1f peakFyDhe=%.1fN vs old144=%.1fN (+%.1f%%) Fy14/Peak=%.3f Fy20/Peak=%.3f combLatRatio=%.3f"),
            PeakDegDhe,PeakFyDhe,PeakFyOld,100.*(PeakFyDhe/FMath::Max(1.,PeakFyOld)-1.),
            Fy14/FMath::Max(1.,PeakFyDhe),Fy20/FMath::Max(1.,PeakFyDhe),
            FMath::Abs(OComb.Fy)/FMath::Max(1.,FMath::Abs(OPure.Fy))));
        TestTrue(TEXT("Pirelli DHE slick lifts peak Fy by ~10-12% over 1.44 while preserving 6-9 deg peak, sharp post-peak breakaway, and FrictionEllipse coupling"),
            PeakDegDhe>=6. && PeakDegDhe<=9. &&
            PeakFyDhe>PeakFyOld*1.09 && PeakFyDhe<PeakFyOld*1.14 &&
            Fy14<PeakFyDhe*.90 && Fy20<Fy14 && Fy20<PeakFyDhe*.82 &&
            FMath::Abs(OComb.Fy)<FMath::Abs(OPure.Fy)*.88 && FMath::Abs(OComb.Fx)>2000.);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGt3Step11ABugFixesTest,
    "UnrealTour.Drive.GT3Step11ABugFixes",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourGt3Step11ABugFixesTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const FVehicleProfile Gt3Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3));
    const FVehicleProfile Su7Prof=TourVehicleRegistry::MakeProfile(
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra));
    const double Dt=1./120.;
    auto Print=[](const FString& Line)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR STEP11A %s"),*Line);
    };

    // 1. P1-1: MixedSurfaceMu kerb-as-gravel partition & active compound TP.SurfaceMu[] honoring.
    {
        auto EvalSurface=[&](const FVehicleProfile& Prof,int32 Kind,double KerbFrac,double GrassFrac,
            double OffFrac,double& OutSurfScale)
        {
            FVehicleState VS; VS.ApplyProfile(Prof);
            FContact C[4];
            for (int32 I=0; I<4; ++I)
            {
                C[I]=FContact{};
                C[I].LoadN=Prof.bGT3() ? VS.FrontLoadRefN : VS.Params.LoadRefN;
                C[I].SpeedMps=40.;
                C[I].Asphalt=(Kind==0);
                C[I].GripScale=1.;
                C[I].MeanGripN=-1.;
                C[I].SurfaceKind=Kind;
                C[I].KerbFraction=KerbFrac;
                C[I].GrassFraction=GrassFrac;
                C[I].OffTrackFraction=OffFrac;
            }
            FBattery Pack;
            const FOutput O=Step(C,40.,0.,0.,Pack,&VS,Dt);
            OutSurfScale=O.Wheel[0].SurfaceMuScale;
            return O.Wheel[0].GripN;
        };

        double ScDry=0., ScKerb100=0., ScMix50A=0., ScMix50K=0., ScGrass100=0., ScGravel100=0.;
        const double Gt3Dry=EvalSurface(Gt3Prof,0,0.,0.,0.,ScDry);
        const double Gt3Kerb100=EvalSurface(Gt3Prof,2,1.,0.,1.,ScKerb100);
        const double Gt3Mix50A=EvalSurface(Gt3Prof,0,.5,0.,.5,ScMix50A);
        const double Gt3Mix50K=EvalSurface(Gt3Prof,2,.5,0.,.5,ScMix50K);
        const double Gt3Grass100=EvalSurface(Gt3Prof,3,0.,1.,1.,ScGrass100);
        const double Gt3Gravel100=EvalSurface(Gt3Prof,4,0.,0.,1.,ScGravel100);

        const double DryMuGt3=TourBrakeGrip::FCompoundSpec::PirelliDheGT3().DryMu; // 1.58
        const double MuKerb100=DryMuGt3*(Gt3Kerb100/FMath::Max(1.,Gt3Dry));
        const double MuMix50A=DryMuGt3*(Gt3Mix50A/FMath::Max(1.,Gt3Dry));
        const double MuMix50K=DryMuGt3*(Gt3Mix50K/FMath::Max(1.,Gt3Dry));
        const double MuGrass100=DryMuGt3*(Gt3Grass100/FMath::Max(1.,Gt3Dry));
        const double MuGravel100=DryMuGt3*(Gt3Gravel100/FMath::Max(1.,Gt3Dry));

        double Su7ScDry=0., Su7ScKerb=0., Su7ScMix=0., Su7ScGrass=0.;
        const double Su7Dry=EvalSurface(Su7Prof,0,0.,0.,0.,Su7ScDry);
        const double Su7Kerb=EvalSurface(Su7Prof,2,1.,0.,1.,Su7ScKerb);
        const double Su7Mix=EvalSurface(Su7Prof,0,.5,0.,.5,Su7ScMix);
        const double Su7Grass=EvalSurface(Su7Prof,3,0.,1.,1.,Su7ScGrass);

        Print(FString::Printf(TEXT("p1_1 gt3 mu: kerb100=%.4f mix50A=%.4f mix50K=%.4f grass100=%.4f gravel100=%.4f | su7 ratios: kerb=%.4f mix50=%.4f grass=%.4f"),
            MuKerb100,MuMix50A,MuMix50K,MuGrass100,MuGravel100,
            Su7Kerb/Su7Dry,Su7Mix/Su7Dry,Su7Grass/Su7Dry));
        TestTrue(TEXT("P1-1 GT3 100% kerb mu matches PirelliDheGT3 (1.30, never > dry 1.58)"),
            FMath::IsNearlyEqual(MuKerb100,1.30,1e-3) && MuKerb100<DryMuGt3 &&
            FMath::IsNearlyEqual(ScKerb100,1.30/1.58,1e-3));
        TestTrue(TEXT("P1-1 GT3 50/50 asphalt+kerb mu matches 1.44 (no gravel double-count spike to 1.817)"),
            FMath::IsNearlyEqual(MuMix50A,1.44,1e-3) && FMath::IsNearlyEqual(MuMix50K,1.44,1e-3) &&
            FMath::IsNearlyEqual(ScMix50A,1.44/1.58,1e-3) && FMath::IsNearlyEqual(ScMix50K,1.44/1.58,1e-3));
        TestTrue(TEXT("P1-1 GT3 100% grass (0.46) and gravel (0.58) honor PirelliDheGT3 TP.SurfaceMu[]"),
            FMath::IsNearlyEqual(MuGrass100,0.46,1e-3) && FMath::IsNearlyEqual(MuGravel100,0.58,1e-3));
        TestTrue(TEXT("P1-1 SU7 surface ratios remain exact (1.08/1.22 kerb, 1.15/1.22 mix50, 0.50/1.22 grass)"),
            FMath::IsNearlyEqual(Su7Kerb/Su7Dry,1.08/1.22,1e-3) &&
            FMath::IsNearlyEqual(Su7Mix/Su7Dry,1.15/1.22,1e-3) &&
            FMath::IsNearlyEqual(Su7Grass/Su7Dry,0.50/1.22,1e-3));
    }

    // 2. P1-2: Physical kerb surface classification decoupled from camera sin(pi*Across/103).
    {
        static const TourCircuit::FLayout Course;
        TestTrue(TEXT("P1-2 named kerb constants match FIA 103 cm kerb width and 0.05 envelope threshold"),
            FMath::IsNearlyEqual(TourContactSim::KerbPhysicalWidthCm,103.0,1e-9) &&
            FMath::IsNearlyEqual(TourContactSim::KerbEnvelopeThreshold,0.05,1e-9));
        const auto& Bend=Course.Bends[0];
        const double MidStation=0.5*(Bend.Entry+Bend.Exit);
        const double HalfW=TourCircuit::Edge;
        const double InsideSign=Bend.SignedAngle>=0. ? 1. : -1.;
        const int32 OnAsphalt=TourContactSim::ClassifyTrackSurface(MidStation,InsideSign*(HalfW-10.),HalfW,-10.);
        const int32 Inner4Cm=TourContactSim::ClassifyTrackSurface(MidStation,InsideSign*(HalfW+4.),HalfW,4.);
        const int32 MidKerb=TourContactSim::ClassifyTrackSurface(MidStation,InsideSign*(HalfW+51.5),HalfW,51.5);
        const int32 Outer99Cm=TourContactSim::ClassifyTrackSurface(MidStation,InsideSign*(HalfW+99.),HalfW,99.);
        const int32 Grass104Cm=TourContactSim::ClassifyTrackSurface(MidStation,InsideSign*(HalfW+104.),HalfW,104.);
        const int32 StraightGrass=TourContactSim::ClassifyTrackSurface(0.,InsideSign*(HalfW+50.),HalfW,50.);
        const double OldInnerWeight=FTourChaseCamera::KerbAt(MidStation,InsideSign*(HalfW+4.),HalfW);
        Print(FString::Printf(TEXT("p1_2 kerb classify: asphalt=%d inner4cm=%d (oldKerbAt=%.4f) mid=%d outer99cm=%d grass104cm=%d straight=%d"),
            OnAsphalt,Inner4Cm,OldInnerWeight,MidKerb,Outer99Cm,Grass104Cm,StraightGrass));
        TestTrue(TEXT("P1-2 inner 4 cm and outer 99 cm concrete kerb bevels classify as Kerb (2), >103 cm & straight as Grass (3)"),
            OnAsphalt==0 && Inner4Cm==2 && MidKerb==2 && Outer99Cm==2 &&
            Grass104Cm==3 && StraightGrass==3 && OldInnerWeight<0.25);
    }

    // 3. BUG-1: ABS 3 ms hydraulic solenoid valve dwell & accumulator model restored.
    {
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        const auto& Cfg=VS.BrakeControllerConfig;
        TourBrakeController::FControllerState S;
        TourBrakeController::ResetState(S,Cfg,110.);
        TourBrakeController::FControllerInput In;
        In.Pedal=1.; In.SpeedMps=60.; In.WheelRadiusM=Gt3Prof.WheelRadiusM;
        In.Dt=1./960.; // 1.04 ms substep (< 3 ms ValveMinDwellS)
        for (int32 I=0; I<4; ++I)
        {
            In.WheelSpeedMps[I]=60.;
            In.TireLoadN[I]=I<2 ? 5500. : 3000.;
            In.TireCapacityN[I]=I<2 ? 6000. : 3500.;
            In.SlipRatio[I]=-.16; // high slip -> trigger Dump (ValveState == 2)
            In.bAbsEnabled[I]=true;
        }
        // 1) Bring ABS scale down to ~0.42 then enter Apply (ValveState == 0) at ~0.45.
        TourBrakeController::FControllerOutput Out;
        for (int32 K=0; K<80; ++K)
        {
            Out=TourBrakeController::Step(S,Cfg,In);
            if (Out.Wheel[0].AbsScale<0.45) break;
        }
        for (int32 I=0; I<4; ++I) { In.TireCapacityN[I]=40000.; In.SlipRatio[I]=-.01; }
        for (int32 K=0; K<20; ++K)
        {
            Out=TourBrakeController::Step(S,Cfg,In);
            if (Out.Wheel[0].ValveState==0 && Out.Wheel[0].AbsScale>0.46) break;
        }
        // 2) Trigger a fresh Dump transition (0 -> 2): resets ValveDwellS = 0 and drains AccumulatorPressure.
        for (int32 I=0; I<4; ++I) { In.TireCapacityN[I]=2000.; In.SlipRatio[I]=-.16; }
        Out=TourBrakeController::Step(S,Cfg,In);
        const bool bObservedDump=(Out.Wheel[0].ValveState==2);
        const double MinAccum=Out.Wheel[0].AccumulatorPressure;
        const double ScaleBeforeHold=Out.Wheel[0].AbsScale;
        const int32 ValveBeforeHold=Out.Wheel[0].ValveState;
        // 3) Next 1.04 ms substep (< 3 ms ValveMinDwellS) requests Apply (DesiredValve == 0):
        //    3 ms solenoid dwell guard must hold ValveState == 2 and keep AbsScale steady.
        for (int32 I=0; I<4; ++I) { In.TireCapacityN[I]=40000.; In.SlipRatio[I]=-.01; }
        const auto HoldOut=TourBrakeController::Step(S,Cfg,In);
        // 4) After 12 ms (> 3 ms dwell), solenoid transitions to Apply (0) and accumulator recovers.
        TourBrakeController::FControllerOutput AfterDwellOut=HoldOut;
        for (int32 K=0; K<12; ++K) AfterDwellOut=TourBrakeController::Step(S,Cfg,In);
        Print(FString::Printf(TEXT("bug1 abs_valve: observedDump=%d valveBefore=%d valveHold=%d scaleBefore=%.4f scaleHold=%.4f minAccum=%.4f afterValve=%d afterAccum=%.4f"),
            int32(bObservedDump),ValveBeforeHold,HoldOut.Wheel[0].ValveState,ScaleBeforeHold,
            HoldOut.Wheel[0].AbsScale,MinAccum,AfterDwellOut.Wheel[0].ValveState,
            AfterDwellOut.Wheel[0].AccumulatorPressure));
        TestTrue(TEXT("BUG-1 active ABS enters Dump (ValveState==2), drains AccumulatorPressure<1.0, and holds non-zero ValveState across 3 ms dwell"),
            bObservedDump && ValveBeforeHold==2 && HoldOut.Wheel[0].ValveState==2 &&
            FMath::IsNearlyEqual(HoldOut.Wheel[0].AbsScale,ScaleBeforeHold,1e-6) &&
            MinAccum<1.0-1e-4 && AfterDwellOut.Wheel[0].ValveState==0 &&
            AfterDwellOut.Wheel[0].AccumulatorPressure>MinAccum);
    }

    // 4. BUG-2: DefaultFfbPeakTorqueNm = 18.0 Nm fixes 514x FFB saturation clip.
    {
        TestTrue(TEXT("BUG-2 DefaultFfbPeakTorqueNm equals 18.0 N*m"),
            FMath::IsNearlyEqual(TourSteering::DefaultFfbPeakTorqueNm,18.0,1e-9));
        TourSteering::FSteerGeometry Geo;
        Geo.WheelbaseM=Gt3Prof.WheelbaseM; Geo.TrackM=Gt3Prof.TrackM;
        const auto Mid=TourSteering::FeedbackFromTire(-4000.,-45.,.08,Geo);
        const auto Half=TourSteering::FeedbackFromTire(-2000.,-22.5,.04,Geo);
        // Full-vehicle moderate mid-corner check through TourContact::Solve (~0.6 g load).
        FVehicleState VS; VS.ApplyProfile(Gt3Prof);
        VS.Gear=3; VS.PendingGear=3; VS.ClutchEngagement=1.; VS.EngineRpm=5500.;
        TourContact::FBody B;
        B.X=FVector(0.,0.,.50); B.V=FVector(120./3.6,0.,0.); B.W=FVector::ZeroVector;
        B.R=FQuat::Identity; B.Moment=FVector(472.3,2331.3,2725.7);
        B.Gravity=-9.81; B.MassKg=Gt3Prof.MassKg;
        FBattery Pack;
        auto Flat=[](FVector,double& Beyond){ Beyond=-1.; return 0.; };
        TourContact::FResult Res;
        for (int32 K=0; K<30; ++K)
        {
            Res=TourContact::FResult{};
            TourContact::FControls C; C.Pedal=.20; C.Steer=.8;
            TourContact::Solve(B,C,Pack,1./60.,16,Flat,
                [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                Res,&VS);
            B.Advance(Res.Force,Res.Torque,1./60.);
        }
        Print(FString::Printf(TEXT("bug2 ffb: mid=%.4f (%.2fNm) half=%.4f (ratio=%.3f) solveFfb=%.4f (%.2fNm)"),
            Mid.FfbNormalized,Mid.SteeringWheelTorqueNm,Half.FfbNormalized,
            Mid.FfbNormalized/FMath::Max(1e-6,FMath::Abs(Half.FfbNormalized)),
            Res.Power.FfbNormalized,Res.Power.SteeringWheelTorqueNm));
        TestTrue(TEXT("BUG-2 FeedbackFromTire produces linear unsaturated mid-corner FFB (not +/-1.0 clipped)"),
            FMath::Abs(Mid.FfbNormalized)>0.5 && FMath::Abs(Mid.FfbNormalized)<0.95 &&
            FMath::IsNearlyEqual(Mid.FfbNormalized,2.*Half.FfbNormalized,1e-6) &&
            FMath::Abs(Res.Power.FfbNormalized)>0.05 && FMath::Abs(Res.Power.FfbNormalized)<0.98);
    }

    // 5. BUG-3: True measured wheel slip feeds TourBrakeSurface flat-spotting.
    {
        auto RunBraking=[&](bool bAbsOn,bool bCompat,double& OutMinSlip,double& OutFlatspot)
        {
            FVehicleState VS;
            if (bCompat) VS.ResetCompat();
            else
            {
                VS.ApplyProfile(Gt3Prof);
                VS.BrakeControllerConfig.Abs.bEnabled=bAbsOn;
                VS.BrakeControllerConfig.Abs.Mode=bAbsOn
                    ? TourBrakeController::EAbsMode::Default
                    : TourBrakeController::EAbsMode::Off;
            }
            FBattery Pack;
            OutMinSlip=0.;
            double Speed=50.;
            for (int32 K=0; K<120; ++K)
            {
                FContact C[4];
                for (int32 I=0; I<4; ++I)
                {
                    C[I]=FContact{};
                    C[I].LoadN=I<2 ? 4200. : 2400.;
                    C[I].SpeedMps=Speed;
                    C[I].Asphalt=true; C[I].GripScale=1.; C[I].MeanGripN=-1.; C[I].SurfaceKind=0;
                }
                const FOutput O=Step(C,Speed,0.,1.,Pack,&VS,Dt);
                OutMinSlip=FMath::Min(OutMinSlip,O.Wheel[0].WheelSlipMeasured);
                Speed=FMath::Max(15.,Speed-12.*Dt);
            }
            OutFlatspot=VS.BrakeSurfaceState.Flatspot[0];
        };
        double SlipOff=0., FlatOff=0., SlipOn=0., FlatOn=0., SlipCompat=0., FlatCompat=0.;
        RunBraking(false,false,SlipOff,FlatOff);
        RunBraking(true,false,SlipOn,FlatOn);
        RunBraking(false,true,SlipCompat,FlatCompat);
        Print(FString::Printf(TEXT("bug3 flatspot: absOff(minSlip=%.3f flat=%.4f) absOn(minSlip=%.3f flat=%.4f) compat(flat=%.4f)"),
            SlipOff,FlatOff,SlipOn,FlatOn,FlatCompat));
        TestTrue(TEXT("BUG-3 ABS-off heavy lockup drives |WheelSlipMeasured|>0.35 and accumulates Flatspot>0; ABS-on & compat stay 0"),
            SlipOff<-0.35 && FlatOff>0.01 && FlatOn==0. && FlatCompat==0.);
    }

    // 6. BUG-4: TourSettings::ApplyPhysics GT3 wet mode preserves CastIron Brembo hardware & zero EV regen.
    {
        TourSettings::FTourSettings WetSettings;
        TourSettings::ResetToDefaults(WetSettings);
        WetSettings.BrakeMode=TEXT("wet");

        FVehicleState Gt3Wet;
        Gt3Wet.ApplyProfile(Gt3Prof);
        TourSettings::ApplyPhysics(WetSettings,Gt3Wet);

        FVehicleState Su7Wet;
        Su7Wet.ApplyProfile(Su7Prof);
        TourSettings::ApplyPhysics(WetSettings,Su7Wet);

        Print(FString::Printf(TEXT("bug4 wet: gt3(matF=%d matR=%d rF=%.4f rR=%.4f bbw=%d wet=%d regenEn=%d regenW=%.0f launch=%d absTgt=%.3f wetMu=%.2f) su7(wet=%d regenEn=%d)"),
            int32(Gt3Wet.BrakeControllerConfig.Hardware.Front.Disc.Material),
            int32(Gt3Wet.BrakeControllerConfig.Hardware.Rear.Disc.Material),
            Gt3Wet.BrakeControllerConfig.Hardware.Front.Disc.OuterRadiusM,
            Gt3Wet.BrakeControllerConfig.Hardware.Rear.Disc.OuterRadiusM,
            int32(Gt3Wet.BrakeControllerConfig.Hardware.Master.bBrakeByWire),
            int32(Gt3Wet.BrakeControllerConfig.bWetMode),
            int32(Gt3Wet.BrakeControllerConfig.Regen.bEnabled),
            Gt3Wet.RegenSpec.PeakRegenW,
            int32(Gt3Wet.LaunchEnvelope.bEnabled),
            Gt3Wet.BrakeControllerConfig.Abs.TargetSlip,
            Gt3Wet.Compound.WetMu,
            int32(Su7Wet.BrakeControllerConfig.bWetMode),
            int32(Su7Wet.BrakeControllerConfig.Regen.bEnabled)));
        TestTrue(TEXT("BUG-4 GT3 wet mode retains CastIron 380/355 mm Brembo hardware, dual-master, disabled regen/launch, and sets wet ABS targets"),
            Gt3Wet.Profile.bGT3() &&
            Gt3Wet.BrakeControllerConfig.Hardware.Front.Disc.Material==TourBrakeHardware::EDiscMaterial::CastIron &&
            Gt3Wet.BrakeControllerConfig.Hardware.Rear.Disc.Material==TourBrakeHardware::EDiscMaterial::CastIron &&
            FMath::IsNearlyEqual(Gt3Wet.BrakeControllerConfig.Hardware.Front.Disc.OuterRadiusM,0.190,1e-6) &&
            FMath::IsNearlyEqual(Gt3Wet.BrakeControllerConfig.Hardware.Rear.Disc.OuterRadiusM,0.1775,1e-6) &&
            !Gt3Wet.BrakeControllerConfig.Hardware.Master.bBrakeByWire &&
            Gt3Wet.BrakeControllerConfig.bWetMode &&
            !Gt3Wet.BrakeControllerConfig.Regen.bEnabled &&
            Gt3Wet.RegenSpec.PeakRegenW==0. &&
            !Gt3Wet.LaunchEnvelope.bEnabled &&
            FMath::IsNearlyEqual(Gt3Wet.BrakeControllerConfig.Abs.TargetSlip,TourSettings::Gt3WetAbsTargetSlip,1e-9) &&
            FMath::IsNearlyEqual(Gt3Wet.BrakeControllerConfig.Abs.LowSlip,TourSettings::Gt3WetAbsLowSlip,1e-9) &&
            FMath::IsNearlyEqual(Gt3Wet.BrakeControllerConfig.Abs.HighSlip,TourSettings::Gt3WetAbsHighSlip,1e-9) &&
            Gt3Wet.Compound.WetMu>1.0);
        TestTrue(TEXT("BUG-4 SU7 wet mode stays unchanged (bWetMode=true, EV regen enabled)"),
            !Su7Wet.Profile.bGT3() && Su7Wet.BrakeControllerConfig.bWetMode &&
            Su7Wet.BrakeControllerConfig.Regen.bEnabled && Su7Wet.RegenSpec.PeakRegenW>0.);
    }

    // 7. P2-1: Kerb synthetic rumble suppressed on 3D FIA kerb (HeightRangeM >= 0.003 m),
    //    active & isotropic on legacy flat kerb (both E-W and N-S headings).
    {
        TestTrue(TEXT("P2-1 named kerb rumble constants match spec"),
            FMath::IsNearlyEqual(TourContact::KerbPhysicalReliefThresholdM,0.003,1e-9) &&
            FMath::IsNearlyEqual(TourContact::KerbLegacySyntheticScale,0.30,1e-9) &&
            FMath::IsNearlyEqual(TourContact::KerbRippleWaveNumberRadPerM,18.0,1e-9));
        auto RunKerbBuzz=[&](double ReliefHeightM,bool bNorthSouth)
        {
            FVehicleState VS; VS.ApplyProfile(Gt3Prof);
            TourContact::FBody B;
            B.X=FVector(0.,0.,.50);
            B.V=bNorthSouth ? FVector(0.,40.,0.) : FVector(40.,0.,0.);
            B.W=FVector::ZeroVector;
            B.R=bNorthSouth ? FQuat(FVector::UpVector,UE_DOUBLE_PI*.5) : FQuat::Identity;
            B.Moment=FVector(472.3,2331.3,2725.7);
            B.Gravity=-9.81; B.MassKg=Gt3Prof.MassKg;
            FBattery Pack;
            auto HeightFn=[](FVector,double& Beyond){ Beyond=50.; return 0.; };
            auto ClassifyFn=[](const TourContact::FPoint&){ return 2; };
            auto QueryFn=[&](const FVector& CenterM,const FVector& LongAxis,const FVector& LatAxis,
                double HalfLengthM,double HalfWidthM,TourContactGeometry::FFootprint& Out)
            {
                Out=TourContactGeometry::FFootprint();
                Out.Center=CenterM; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
                Out.HalfLengthM=HalfLengthM; Out.HalfWidthM=HalfWidthM;
                Out.CenterHeightM=0.; Out.CenterBeyond=50.; Out.CenterSurfaceKind=2;
                Out.bOverlapHit=true; Out.bFieldCoverage=true;
                for (int32 K=0; K<3; ++K)
                {
                    TourContactGeometry::FFootprintSample S;
                    const double Off=(K-1)*HalfLengthM*.5;
                    const double Hz=(K==1) ? ReliefHeightM : 0.;
                    S.Ground=CenterM+LongAxis*Off;
                    S.Ground.Z=Hz;
                    S.Normal=FVector::UpVector;
                    S.HeightM=Hz;
                    S.AlongM=Off;
                    S.LateralM=0.;
                    S.Weight=1.;
                    S.Beyond=50.;
                    S.SurfaceKind=2;
                    Out.Samples[Out.Count++]=S;
                }
                Out.MinHeightM=0.;
                Out.MaxHeightM=ReliefHeightM;
            };
            double PeakBuzzN=0.;
            for (int32 K=0; K<12; ++K)
            {
                TourContact::FControls C; C.Pedal=.1;
                TourContact::FResult Res;
                TourContact::SolveClassifiedFootprint(B,C,Pack,1./60.,8,HeightFn,
                    [](int32,double,const TourContact::FBody&,const TourContact::FPoint*,const TourContact::FResult&){},
                    Res,&VS,ClassifyFn,QueryFn);
                PeakBuzzN=FMath::Max(PeakBuzzN,FMath::Abs(Res.Ledger.Kerb.Z));
                B.Advance(Res.Force,Res.Torque,1./60.);
            }
            return PeakBuzzN;
        };
        const double Buzz3DFia=RunKerbBuzz(0.0065,false);
        const double BuzzFlatEW=RunKerbBuzz(0.0,false);
        const double BuzzFlatNS=RunKerbBuzz(0.0,true);
        Print(FString::Printf(TEXT("p2_1 kerb_buzz: 3dFia=%.4fN flatEW=%.2fN flatNS=%.2fN"),
            Buzz3DFia,BuzzFlatEW,BuzzFlatNS));
        TestTrue(TEXT("P2-1 3D FIA kerb suppresses redundant synthetic buzz while legacy flat kerb buzzes on both E-W and N-S"),
            Buzz3DFia==0. && BuzzFlatEW>5. && BuzzFlatNS>5.);
    }

    // 8. P2-2: Gt3Susp::MaxLoadN raised to 20,000 N (unclipped at 17.5+ kN, clamped above 20 kN).
    {
        TestTrue(TEXT("P2-2 Gt3Susp::MaxLoadN equals 20,000 N"),
            FMath::IsNearlyEqual(TourVehicle::Gt3Susp::MaxLoadN,20000.0,1e-9));
        const auto Strike=TourVehicle::CornerLoadGT3(3200.,0.068,1.0,true);
        const auto Extreme=TourVehicle::CornerLoadGT3(3200.,0.095,2.0,true);
        Print(FString::Printf(TEXT("p2_2 maxload: strike=%.1fN (unclipped>16k) extreme=%.1fN (clamped@20k)"),
            Strike.Load,Extreme.Load));
        TestTrue(TEXT("P2-2 loaded corner kerb strike (~18.2 kN) is not clipped at 16 kN while extreme >20 kN clamps at 20 kN"),
            Strike.Load>17500. && Strike.Load<20000. &&
            FMath::IsNearlyEqual(Extreme.Load,20000.0,1e-6));
    }

    return true;
}
#endif
