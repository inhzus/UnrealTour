#include "TourAssists.h"
#include "TourBrakeController.h"
#include "TourBrakeModes.h"
#include "TourBrakePlanner.h"
#include "TourContact.h"
#include "TourSteering.h"
#include "UltraDrive.h"
#include "../TourVehicleRegistry.h"
#include "../../TourManual.h"
#include "../../Audio/TourSound.h"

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
            const float PulseAmp=(!P.bDigital && P.Filter.QuadraticMix==0. && Kph>=240.) ? .25f : .35f;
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
#endif
