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
