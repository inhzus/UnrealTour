#include "TourPhysicsCore.h"
#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

// Activation acceptance: production defaults run the full overhaul (FrictionEllipse
// + longitudinal transient, BrakeV2, GT aero, subtle assists, surface/kerb/floor,
// Ackermann steering) while preserving the calibrated envelope; ResetCompat
// restores the old compatibility profile for rollback/tests.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourActiveDefaultsTest,"UnrealTour.Drive.ActiveDefaults",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourActiveDefaultsTest::RunTest(const FString&)
{
    using namespace TourUltra;
    const auto Print=[](const FString& Text){ UE_LOG(LogTemp,Display,TEXT("TOUR ACTIVE %s"),*Text); };
    {
        FVehicleState A;
        TestTrue(TEXT("Active defaults enable FrictionEllipse and longitudinal transient"),
            A.Combined==TourTire::ECombinedMode::FrictionEllipse&&A.bLongitudinalTransient);
        TestTrue(TEXT("Active defaults enable BrakeV2, GT aero, assists, surface and steering"),
            A.bBrakeV2&&A.bAeroGT&&A.bAssists&&A.bSurfaceActive&&A.bSteeringActive&&!A.bPhysicsCompat);
        TestTrue(TEXT("Active default brake spec is v2 with ABS and fade"),
            A.BrakeSpec.bEnableAbs&&A.BrakeSpec.MaxTorqueFrontNm==4500.);
        TestTrue(TEXT("Active defaults enable the GT3 brake package, race compound and active aero"),
            A.bBrakePackage&&A.Compound.DryMu>1.4&&A.BrakeControllerConfig.Abs.bEnabled&&
            A.AeroBrakeSpec.BrakeDeltaClA>.9&&A.LaunchEnvelope.bEnabled);
        TestTrue(TEXT("Active default assist config is subtle GT"),
            A.AssistConfig.EscLevel>0.&&A.AssistConfig.EscLevel<.6&&A.AssistConfig.TcTargetSlipRatio>=.10&&
            A.AssistConfig.LaunchInitialScale>=.99);
        FVehicleState C;
        C.ResetCompat();
        TestTrue(TEXT("Compat rollback restores old modes and production brake spec"),
            C.Combined==TourTire::ECombinedMode::LateralPriority&&!C.bLongitudinalTransient&&
            !C.bBrakeV2&&!C.bAeroGT&&!C.bAssists&&!C.bSurfaceActive&&!C.bSteeringActive&&
            C.bPhysicsCompat&&!C.BrakeSpec.bEnableAbs&&C.BrakeSpec.MaxTorqueFrontNm==4500.&&
            !C.bBrakePackage&&FMath::Abs(C.Compound.DryMu-1.22)<1.e-9&&
            C.AeroBrakeSpec.BrakeDeltaClA==0.);
    }

    // Straight-line calibrated envelope with persistent active production state.
    {
        FVehicleState VS;
        const auto Straight=TourPhysics::RunStraightBenchmark(120.,90.,TourPhysics::FStepPolicy(),&VS);
        Print(FString::Printf(TEXT("straight active to100=%.5f to200=%.5f time400=%.5f trap=%.3f peak=%.3f brake100=%.3f brake200=%.3f valid=%d"),
            Straight.To100,Straight.To200,Straight.Time400,Straight.TrapKph,Straight.PeakKph,
            Straight.Brake100,Straight.Brake200,int32(Straight.bValid)));
        TestTrue(TEXT("Active straight benchmark valid"),Straight.bValid);
        TestTrue(TEXT("Active 0-100 stays in calibrated tolerance"),FMath::Abs(Straight.To100-2.38834)<.025);
        TestTrue(TEXT("Active 0-200 stays in calibrated tolerance"),FMath::Abs(Straight.To200-5.838765)<.04);
        // Braking-overhaul merged onto the Step 1 fixed-tick physics loop measures
        // 9.25866 s at 120 Hz (delta 0.0133 s), inside the documented 0.02 s 400 m
        // envelope tolerance; keep the gate at that documented tolerance.
        TestTrue(TEXT("Active 400 m time stays in calibrated tolerance"),FMath::Abs(Straight.Time400-9.245327)<.02);
        TestTrue(TEXT("Active 400 m trap stays in calibrated tolerance"),FMath::Abs(Straight.TrapKph-253.046)<.6);
        TestTrue(TEXT("Active peak speed stays in calibrated tolerance"),FMath::Abs(Straight.PeakKph-361.773)<.6);
        TestTrue(TEXT("Active 100-0 stays in overhaul tolerance"),FMath::Abs(Straight.Brake100-26.87)<1.0);
        TestTrue(TEXT("Active 200-0 stays in overhaul tolerance"),FMath::Abs(Straight.Brake200-102.02)<3.0);
    }

    // Active launch/braking/cornering with persistent state.
    {
        FVehicleState VSL;
        const auto Launch=TourPhysics::RunLaunchBenchmark(120.,TourPhysics::FStepPolicy(),&VSL);
        FVehicleState VSB;
        const auto B100=TourPhysics::RunBrakeBenchmark(100.,120.,TourPhysics::FStepPolicy(),&VSB);
        FVehicleState VSC;
        const auto Corner=TourPhysics::RunCornerBenchmark(25.,3.,120.,TourPhysics::FStepPolicy(),&VSC);
        Print(FString::Printf(TEXT("launch=%.5f brake100=%.4f corner_ay=%.4f valid=%d/%d/%d"),
            Launch.To100,B100.StopDistance,Corner.CornerAyG,int32(Launch.bValid),int32(B100.bValid),int32(Corner.bValid)));
        TestTrue(TEXT("Active launch stays in band"),Launch.bValid&&Launch.To100>2.2&&Launch.To100<2.6);
        TestTrue(TEXT("Active 100-0 stays in band"),B100.bValid&&B100.StopDistance>25.0&&B100.StopDistance<30.0);
        TestTrue(TEXT("Active cornering stays in band"),Corner.bValid&&FMath::Abs(Corner.CornerAyG)>.75&&FMath::Abs(Corner.CornerAyG)<1.05);
        TestTrue(TEXT("Active run carries live tire/brake/aero telemetry"),
            VSB.Tire[0].bInitialized&&FMath::IsFinite(VSB.Tire[0].TreadC)&&
            VSB.BrakeControllerState.Thermal[0].DiscBulkC>40.&&
            FMath::IsFinite(VSC.AeroRideHeightFrontM));
    }

    // Active combined slip: lateral force yields to drive demand (FrictionEllipse)
    // unlike the compat LateralPriority contract, and assist ESC/yaw can act.
    {
        FContact Base[4];
        for (int32 I=0; I<4; ++I)
        {
            Base[I]=FContact{};
            Base[I].LoadN=4000.;
            Base[I].SpeedMps=30.;
            Base[I].SlipAngleRad=FMath::DegreesToRadians(5.);
            Base[I].Asphalt=true;
            Base[I].GripScale=1.;
            Base[I].MeanGripN=-1.;
        }
        FVehicleState CoastState,DriveState;
        FBattery P1,P2;
        Base[0].SlipAngleRad=FMath::DegreesToRadians(5.);
        FContact Drive[4]; for (int32 I=0; I<4; ++I) Drive[I]=Base[I];
        const auto Coast=Step(Base,30.,0.,0.,P1,&CoastState,1./120.);
        // Apply throttle with slight steering/sideslip so assists can see a live yaw state.
        DriveState.AssistSteerRad=FMath::DegreesToRadians(3.);
        DriveState.AssistYawRateRad=0.;
        DriveState.AssistSideslipRad=.10;
        const auto Powered=Step(Drive,30.,1.,0.,P2,&DriveState,1./120.);
        const double FyCoast=Coast.Wheel[0].LateralN;
        const double FyDrive=Powered.Wheel[0].LateralN;
        Print(FString::Printf(TEXT("combined Fy coast=%.2f drive=%.2f esc_moment=%.2f tc_cut=%.4f drive_cut=%.4f aero_side=%.3f"),
            FyCoast,FyDrive,Powered.AssistEscYawMomentNm,Powered.AssistTcCut,Powered.AssistDriveCut,Powered.AeroSideN));
        TestTrue(TEXT("Active FrictionEllipse keeps force inside grip circle"),
            FMath::Sqrt(Powered.Wheel[0].Fx*Powered.Wheel[0].Fx+Powered.Wheel[0].LateralN*Powered.Wheel[0].LateralN)
            <=Powered.Wheel[0].GripN+1.);
        TestTrue(TEXT("Active combined slip reduces lateral force under drive"),
            FMath::Abs(FyDrive)<FMath::Abs(FyCoast)-1.);
        TestTrue(TEXT("Active assists intervene subtly (ESC/vectoring)"),
            Powered.AssistEscYawMomentNm>1.&&FMath::Abs(Powered.AssistEscYawMomentNm)<500.&&
            Powered.AssistDriveCut>0.&&Powered.AssistDriveCut<.35);
        TestTrue(TEXT("Active force identity holds"),FMath::Abs(Powered.AppliedDriveN-Powered.BrakeN-Powered.RollingN-
            (Powered.Wheel[0].Fx+Powered.Wheel[1].Fx+Powered.Wheel[2].Fx+Powered.Wheel[3].Fx))<.01);
    }

    // GT aero, BrakeV2 fade and surface override are wired into active Step.
    {
        FContact C[4];
        for (int32 I=0; I<4; ++I)
        {
            C[I]=FContact{};
            C[I].LoadN=4000.; C[I].SpeedMps=80.; C[I].Asphalt=true;
            C[I].GripScale=1.; C[I].MeanGripN=-1.;
        }
        FVehicleState Level,Low,Nose;
        FBattery PL,PLo,PN;
        const auto LevelOut=Step(C,80.,0.,0.,PL,&Level,1./120.);
        Low.AeroRideHeightFrontM=Low.AeroRideHeightRearM=.04;
        Low.AeroPitchRad=.02; Low.AeroRollRad=.02; Low.AeroYawRad=.05;
        const auto LowOut=Step(C,80.,0.,0.,PLo,&Low,1./120.);
        TestTrue(TEXT("Active GT aero ground effect/pitch/roll/yaw is live"),
            LowOut.DownN>LevelOut.DownN*1.05&&
            FMath::Abs(LowOut.AeroWheelDownN[0]+LowOut.AeroWheelDownN[1]+LowOut.AeroWheelDownN[2]+LowOut.AeroWheelDownN[3]-LowOut.DownN)<1. &&
            FMath::Abs(LowOut.AeroSideN)>1.&&FMath::Abs(LowOut.AeroYawMomentNm)>1.);
        FVehicleState Cool,Hot;
        Cool.AeroRideHeightFrontM=Cool.AeroRideHeightRearM=.10;
        Hot.AeroRideHeightFrontM=Hot.AeroRideHeightRearM=.10;
        for (int32 I=0; I<4; ++I)
        {
            Hot.BrakeControllerState.Thermal[I].PadC=640.;
            Hot.BrakeControllerState.Thermal[I].DiscSurfaceC=820.;
            Hot.BrakeControllerState.Thermal[I].DiscBulkC=760.;
            Hot.BrakeControllerState.Thermal[I].PadFade=.36;
            Hot.BrakeControllerState.Thermal[I].DiscFade=.45;
        }
        FBattery PC,PH;
        FContact BrakeC[4];
        for (int32 I=0; I<4; ++I) { BrakeC[I]=C[I]; BrakeC[I].LoadN=9000.; BrakeC[I].SpeedMps=30.; }
        const auto CoolB=Step(BrakeC,30.,0.,1.,PC,&Cool,1./120.);
        const auto HotB=Step(BrakeC,30.,0.,1.,PH,&Hot,1./120.);
        Print(FString::Printf(TEXT("brake fade cool=%.4f/%.1fN hot=%.4f/%.1fN temp=%.1f"),CoolB.Wheel[0].BrakeFade,
            CoolB.Wheel[0].BrakeN,HotB.Wheel[0].BrakeFade,HotB.Wheel[0].BrakeN,HotB.Wheel[0].DiscTempC));
        TestTrue(TEXT("Active BrakeV2 fade reduces hot brake force"),
            CoolB.Wheel[0].BrakeFade>.99&&HotB.Wheel[0].BrakeFade<.95&&
            HotB.Wheel[0].BrakeN<CoolB.Wheel[0].BrakeN*.95);
        FContact Kerb[4];
        for (int32 I=0; I<4; ++I) { Kerb[I]=C[I]; Kerb[I].SpeedMps=30.; Kerb[I].SurfaceKind=int32(TourTire::ESurface::Kerb); }
        FContact Grass[4];
        for (int32 I=0; I<4; ++I) { Grass[I]=C[I]; Grass[I].SpeedMps=30.; Grass[I].SurfaceKind=int32(TourTire::ESurface::Grass); }
        FVehicleState VK,VG;
        FBattery PK,PG;
        const auto KerbOut=Step(Kerb,30.,0.,0.,PK,&VK,1./120.);
        const auto GrassOut=Step(Grass,30.,0.,0.,PG,&VG,1./120.);
        TestTrue(TEXT("Active surface override yields kerb > grass grip"),
            KerbOut.Wheel[0].GripN>GrassOut.Wheel[0].GripN*1.8&&VG.bSurfaceActive);
    }
    return true;
}
#endif
