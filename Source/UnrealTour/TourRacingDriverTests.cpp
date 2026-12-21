#if WITH_DEV_AUTOMATION_TESTS
#include "TourRacingDriver.h"
#include "Track/CircuitLayout.h"
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRacingChecks,"UnrealTour.Drive.RacingPlan",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)

bool FTourRacingChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute Road;
    Road.Init(Samples,ATourTrack::HalfWidth);
    FRacingDriver Racer;
    FVehicleEnvelope Vehicle;
    Racer.Plan(Road,Vehicle,0.);
    double Top=0., LargestOffset=0.;
    for (int32 I=0; I<Samples.Num(); ++I)
    {
        const double Offset=(Racer.Line.Points[I]-Road.Points[I]).Size()*.01;
        const double Clearance=TourCircuit::FLayout::Width(I)*.01-Offset-Vehicle.HalfWidth;
        const double V=Racer.Speed[I];
        if (Clearance<1.79 || !FMath::IsFinite(V) || V<5. || V*V*Racer.Curvature[I]>Vehicle.Grip*9.81)
        {
            AddError(FString::Printf(TEXT("Invalid line or speed at sample %d"),I));
            return false;
        }
        LargestOffset=FMath::Max(Offset,LargestOffset);
        Top=FMath::Max(Top,V);
    }
    TestTrue(TEXT("Planner uses available width"),LargestOffset>3.);
    TestTrue(TEXT("Uncapped straight"),Top*3.6>200.);
    TestTrue(TEXT("Line wraps at finish"),Racer.Line.At(0.).Equals(Racer.Line.At(Racer.Line.Length),.01));

    float Steering=0,Throttle=0,Brake=0;
    double Target=0.;
    auto Step=[&](double Slip)
    {
        Racer.Drive(1./60.,0,Racer.Line.At(0.),FVector2D(1,0),FVector2D(20.,0),0.,Slip,
                    145.,300.,10.,Steering,Throttle,Brake,Target);
    };
    Step(0.);
    TestTrue(TEXT("Target at the stripe"),FMath::IsNearlyEqual(Target,Racer.Speed[0]*3.6,.001));
    const double Dry=Target;
    const float DryPedal=Throttle;
    Step(.14);
    TestTrue(TEXT("Slip reduces goal and pedal"),Target<Dry && Throttle<DryPedal);
    const double Sliding=Target;
    Step(0.);
    TestTrue(TEXT("Progressive return to pace"),Target>Sliding && Target<Dry);

    Racer.Plan(Road,Vehicle,120.);
    for (double V : Racer.Speed)
        if (V*3.6>120.001) { AddError(TEXT("Exceeded explicit cap")); return false; }

    // A lower grip estimate changes both the apex and the approach.
    Vehicle.Grip*=.8;
    Racer.Plan(Road,Vehicle,0.);
    double ReducedTop=0.;
    for (double V : Racer.Speed) ReducedTop=FMath::Max(ReducedTop,V);
    TestTrue(TEXT("Reduced grip lowers reachable speed"),ReducedTop<Top);

    // Synthetic high power envelope. No change to the gameplay car.
    Vehicle=FVehicleEnvelope();
    Vehicle.DriveForce*=3.;
    Vehicle.Power*=3.;
    Vehicle.DrivenGripFraction=.95;
    Vehicle.RedlineMps=95.;
    Racer.Plan(Road,Vehicle,0.);
    double FastTop=0.;
    for (double V : Racer.Speed) FastTop=FMath::Max(FastTop,V);
    TestTrue(TEXT("Power and redline govern straight speed"),FastTop*3.6>300. && FastTop<=95.);
    return true;
}
#endif
