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
            FMath::IsNearlyEqual(Gt3State.Params.WindowLowC,TourTireMF62::Constants::Gt3OptimalLowC,1e-6) &&
            FMath::IsNearlyEqual(Gt3State.Params.WindowHighC,TourTireMF62::Constants::Gt3OptimalHighC,1e-6) &&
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
#endif
