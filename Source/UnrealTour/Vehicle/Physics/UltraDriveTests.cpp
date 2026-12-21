#include "UltraDrive.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourUltraTest,"UnrealTour.Drive.ProductionUltra",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourUltraTest::RunTest(const FString&)
{
    using namespace TourUltra;
    TestTrue(TEXT("Production peak"),FrontMotor.PeakW+2.*RearMotor.PeakW==1138000.);
    TestTrue(TEXT("Stall and redline"),RearMotor.TorqueNm(0.)==635. && FrontMotor.TorqueNm(21000.)==0.
        && RearMotor.TorqueNm(27201.)==0.);
    for (const FMotor& Motor : {FrontMotor,RearMotor})
    {
        const double Base=Motor.PeakW/Motor.StallNm;
        const double BaseRpm=Base*30./UE_DOUBLE_PI;
        TestTrue(TEXT("Knee reaches the rated peak"),
            FMath::Abs(Motor.TorqueNm(BaseRpm)*Base-Motor.PeakW)<.01);
        TestTrue(TEXT("Output at twice base speed"),
            FMath::Abs(Motor.TorqueNm(2.*BaseRpm)*2.*Base-Motor.PeakW/1.2)<.01);
        double Previous=Motor.PeakW;
        for (double Rpm=BaseRpm; Rpm<=Motor.MaxRpm; Rpm+=100.)
        {
            const double Power=Motor.TorqueNm(Rpm)*Rpm*UE_DOUBLE_PI/30.;
            TestTrue(TEXT("Non-increasing power beyond base speed"),Power>=0. && Power<=Previous+.01);
            Previous=Power;
        }
    }
    TestTrue(TEXT("Resistance budget at 300"),FMath::Abs(Drag(300./3.6)-3062.5)<.01);
    TestTrue(TEXT("Straight envelope"),FullDriveN(300./3.6,600000.)>6000. && FullDriveN(110.,1330000.)==0.);
    FBattery Battery;
    Battery.Advance(FSpec::PeakW,15.);
    TestTrue(TEXT("Excess-energy bucket limits sustained output"),Battery.AvailableW(.01)==FSpec::RatedW);
    Battery={};
    Battery.Soc=.20;
    TestTrue(TEXT("20 percent pack limit"),Battery.AvailableW(.01)==800000.);
    for (double V : {0.,1.,15.,45.,83.333,97.222,110.})
    for (double Slip : {-.12,0.,.05})
    for (double SOC : {0.,.1,.96,1.})
    for (bool bBraking : {false,true})
    {
        FContact C[4]={{3500.,V,Slip,true},{6000.,V,Slip,false},{8500.,V,Slip,true},{5500.,V,Slip,true}};
        FBattery Pack;
        Pack.Soc=SOC;
        const FOutput A=Step(C,V,1.,bBraking ? 1. : 0.,Pack,.01);
        TestTrue(TEXT("Battery and brake priority"),A.DCWatts<=A.LimitW+.01 && A.RegenW<=400000.01
            && A.RegenN<=A.BrakeN+.01 && (!bBraking || A.DriveN==0.)
            && (SOC<1. || A.RegenN==0.) && (SOC>0. || A.DriveN==0.));
        for (int32 M=0; M<3; ++M)
        {
            const auto& Motor=M==0 ? FrontMotor : RearMotor;
            TestTrue(TEXT("Shaft map"),FMath::Abs(A.TorqueNm[M])<=Motor.TorqueNm(A.Rpm[M])+.001);
        }
        for (const auto& W : A.Wheel)
            TestTrue(TEXT("Combined force"),FVector2D(W.LongitudinalN(),W.LateralN).Size()<=W.GripN+.001);
    }
    FContact Mixed[4]={{0.,40.,0.,true},{6000.,40.,0.,true},{6000.,40.,0.,true},{0.,40.,0.,true}};
    const auto Split=Step(Mixed,40.,1.,0.,Battery,.01);
    TestTrue(TEXT("Unloaded wheel and open differential"),Split.Wheel[0].DriveN==0. && Split.Wheel[1].DriveN==0.
        && Split.Wheel[2].DriveN>0. && Split.Wheel[3].DriveN==0.);
    return true;
}
#endif
