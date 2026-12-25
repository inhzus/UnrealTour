#include "TourDisplay.h"

#include "TourMode.h"
#include "Engine/Engine.h"
#include "GameFramework/HUDHitBox.h"
#include "GameFramework/PlayerController.h"

void FTourTelemetry::FTire::Update(double Dt, double LoadRatio, double GripUsed, double SlipRadians)
{
    Load+=(FMath::Clamp(LoadRatio,0.,2.)-Load)*(1.-FMath::Exp(-Dt*14.));
    const double Scrub=GripUsed*.72+FMath::Abs(SlipRadians)*4.;
    const double Target=FMath::Clamp(Scrub*LoadRatio,0.,1.);
    Heat+=(Target-Heat)*(1.-FMath::Exp(-Dt*(Target>Heat ? 1.6 : .33)));
}

void FTourTelemetry::UpdateGear(double SignedKph, float Throttle)
{
    // Nominal road speeds at the limiter. Downshift hysteresis prevents
    // flicker if the car holds a speed very close to a change point.
    // Shared presentation tach for the dash and audio. The EV uses no ratios.
    constexpr double Limit[]={61.,101.,143.,184.,226.,275.,365.};
    constexpr int32 TopGear=UE_ARRAY_COUNT(Limit);
    const double Kph=FMath::Abs(SignedKph);
    if (Kph<.8 && Throttle<.04f) Gear=0;
    else if (SignedKph<-.8) Gear=-1;
    else
    {
        Gear=FMath::Max(1,Gear);
        while (Gear<TopGear && Kph>=Limit[Gear-1]) ++Gear;
        while (Gear>1 && Kph<(Gear==TopGear ? 245. : Limit[Gear-2]*.89)) --Gear;
    }
    const double Ratio=Gear>0 ? Kph/Limit[Gear-1] : Gear<0 ? Kph/58. : 0.;
    Rpm=FMath::Clamp(Ratio*Redline,950.+1400.*Throttle,Redline);
}

void FTourTelemetry::ResetRun()
{
    Recorded=0;
    PreviousTime=PreviousBin=0.;
    Sector=1;
    Delta.Reset();
    Gear=0;
    Rpm=950.;
    LongitudinalG=LateralG=0.;
    for (auto& Tire : Tires) Tire=FTire();
}

void FTourTelemetry::UpdateSplit(const TourDrive::FLap& Lap, double Length)
{
    auto Sample=[&](double Bin, double Elapsed)
    {
        while (Recorded+1<=Bin && Recorded<Bins)
        {
            ++Recorded;
            Current[Recorded]=FMath::Lerp(PreviousTime,Elapsed,(Recorded-PreviousBin)/(Bin-PreviousBin));
        }
        PreviousBin=Bin;
        PreviousTime=Elapsed;
    };
    Delta.Reset();
    if (Completed!=Lap.Count)
    {
        if (Lap.Last==Lap.Best)
        {
            Sample(Bins,Lap.Last);
            Current[Bins]=Lap.Last;
            FMemory::Memcpy(Reference,Current,sizeof(Current));
        }
        Completed=Lap.Count;
        Recorded=0;
        PreviousTime=PreviousBin=0.;
    }
    if (!Lap.bValid || Lap.Elapsed<PreviousTime)
    {
        Recorded=0;
        PreviousTime=PreviousBin=0.;
        if (!Lap.bValid) return;
    }
    const double Bin=FMath::Clamp(Lap.Progress/Length*Bins,0.,double(Bins));
    Sample(Bin,Lap.Elapsed);
    const int32 Index=FMath::Min(int32(Bin),Bins-1);
    Sector=Index<SplitOne ? 1 : Index<SplitTwo ? 2 : 3;
    const int32 Start=Sector==1 ? 0 : Sector==2 ? SplitOne : SplitTwo;
    if (Reference[Bins]>0.)
    {
        const double Target=FMath::Lerp(Reference[Index],Reference[Index+1],Bin-Index);
        Delta=(Lap.Elapsed-Current[Start])-(Target-Reference[Start]);
    }
}

namespace
{
    const FName ExitButton(TEXT("ExitAutoDrive"));

}

void ATourDisplay::NotifyHitBoxClick(FName BoxName)
{
    Super::NotifyHitBoxClick(BoxName);
    if (HandleMenuHitBox(BoxName)) return;
    if (auto* Car=Cast<ATourDriver>(GetOwningPawn()))
    {
        if (Car->IsSpectatorSession() && (BoxName=="PrevCar" || BoxName=="NextCar"))
        {
            Car->CycleFocusCar(BoxName=="PrevCar"?-1:1);
            return;
        }
        if (BoxName==ExitButton)
        {
            Car->ExitAutoDrive(TEXT("button"));
            return;
        }
        const FString NameStr=BoxName.ToString();
        if (NameStr.StartsWith(TEXT("SpectateCar")) && Car->IsSpectatorSession())
        {
            const int32 TargetIdx=FCString::Atoi(*NameStr.Mid(11));
            Car->SetFocusCar(TargetIdx);
        }
    }
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourInstrumentChecks,"UnrealTour.Display.Telemetry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourInstrumentChecks::RunTest(const FString&)
{
    FTourTelemetry Data;
    Data.UpdateGear(-10.,0.f);
    TestEqual(TEXT("Reverse"),Data.Gear,-1);
    Data.UpdateGear(0.,0.f);
    TestEqual(TEXT("Neutral"),Data.Gear,0);
    Data.UpdateGear(240.,1.f);
    TestEqual(TEXT("Sixth gear"),Data.Gear,6);
    Data.UpdateGear(225.,0.f);
    TestEqual(TEXT("Hysteresis holds gear"),Data.Gear,6);
    Data.UpdateGear(274.99,1.f);
    TestEqual(TEXT("Below final upshift"),Data.Gear,6);
    Data.UpdateGear(275.,1.f);
    TestEqual(TEXT("Seventh begins at 275"),Data.Gear,7);
    Data.UpdateGear(350.,1.f);
    TestTrue(TEXT("Tach still below limiter at 350"),Data.Gear==7 && FMath::IsNearlyEqual(Data.Rpm,7863.,1.));
    Data.UpdateGear(245.,0.f);
    TestEqual(TEXT("Holds seventh at 245"),Data.Gear,7);
    Data.UpdateGear(244.99,0.f);
    TestEqual(TEXT("Returns to sixth below 245"),Data.Gear,6);
    TourDrive::FLap Lap;
    for (int I=1; I<=600; ++I)
    {
        Lap.Advance(.1,(I%600)*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
        if (I==599) TestFalse(TEXT("No reference until finish"),Data.Delta.IsSet());
    }
    for (int I=1; I<=250; ++I)
    {
        Lap.Advance(.095,I*500.,300000.,true);
        Data.UpdateSplit(Lap,300000.);
    }
    TestEqual(TEXT("Second sector"),Data.Sector,2);
    TestTrue(TEXT("Delta resets at sector boundaries"),FMath::IsNearlyEqual(Data.Delta.Get(0.),-.36,.001));
    Lap.Advance(.1,125500.,300000.,false);
    Data.UpdateSplit(Lap,300000.);
    TestFalse(TEXT("Invalid lap suppresses split"),Data.Delta.IsSet());
    return true;
}
#endif
