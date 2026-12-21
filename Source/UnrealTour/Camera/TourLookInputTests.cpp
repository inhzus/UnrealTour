#include "../TourMode.h"
#include "../Track/CircuitLayout.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Camera/PlayerCameraManager.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "Misc/AutomationTest.h"

namespace
{
// Exercise the actual driving input path in a standalone game. No camera
// transforms are injected. Optional shots use the same HUD as manual play.
class FLookSequence : public IAutomationLatentCommand
{
public:
    explicit FLookSequence(FAutomationTestBase* InTest) : Test(InTest) {}

    virtual bool Update() override
    {
        APlayerController* PC=nullptr;
        for (const FWorldContext& Context : GEngine->GetWorldContexts())
            if (Context.WorldType==EWorldType::Game && Context.World())
                PC=Context.World()->GetFirstPlayerController();
        auto* Driver=PC ? Cast<ATourDriver>(PC->GetPawn()) : nullptr;
        if (!Driver || !Driver->IsManualDrive() || !PC->PlayerCameraManager)
        {
            Test->AddError(TEXT("Run Camera.LookInput in a standalone manual game"));
            return true;
        }
        const auto Device=IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
        auto Key=[&](FKey Button,bool Down)
        {
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,Button,Down?IE_Pressed:IE_Released,
                                            Down?1.f:0.f,false,FPlatformTime::Cycles64()));
        };
        auto Axis=[&](FKey Button,float Delta)
        {
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,Button,Delta,PC->GetWorld()->GetDeltaSeconds(),
                                            1,FPlatformTime::Cycles64()));
        };
        const double Yaw=FRotator::NormalizeAxis(PC->PlayerCameraManager->GetCameraRotation().Yaw-Driver->GetActorRotation().Yaw);
        const FVector Position=PC->PlayerCameraManager->GetCameraLocation()-Driver->GetActorLocation();
        auto Check=[&](const TCHAR* Name,bool Ok)
        {
            UE_LOG(LogTemp,Display,TEXT("TOUR LOOK %s yaw=%.2f offset=%s"),Name,Yaw,*Position.ToString());
            Test->TestTrue(Name,Ok);
            if (FParse::Param(FCommandLine::Get(),TEXT("TourLookShots"))) PC->ConsoleCommand(TEXT("Shot"));
        };
        ++Frame;
        switch (Frame)
        {
        case 1: Key(EKeys::RightMouseButton,true); break;
        case 5: Axis(EKeys::MouseX,300); Axis(EKeys::MouseY,65); break;
        case 35: Check(TEXT("Orbit"),Yaw>55 && Yaw<75 && Position.Z>250); break;
        case 38: Key(EKeys::RightMouseButton,false); break;
        case 105: Check(TEXT("Recenter"),FMath::Abs(Yaw)<1. && Position.X<-800); break;
        case 110: Key(EKeys::C,true); break;
        case 140: Check(TEXT("LookBack"),FMath::Abs(Yaw)>179. && Position.X>800); break;
        case 145: Key(EKeys::C,false); Key(EKeys::Q,true); break;
        case 174: Check(TEXT("Left"),Yaw<-89. && Position.Y>800); break;
        case 180: Key(EKeys::Q,false); Key(EKeys::E,true); break;
        case 210: Check(TEXT("Right"),Yaw>89. && Position.Y<-800); break;
        case 215: Key(EKeys::E,false); Key(EKeys::V,true); break;
        case 218: Key(EKeys::V,false); break;
        case 249:
            // A quarter orbit on Hamilton Straight retracts the far boom to
            // the surveyed pit wall with 90 cm clearance.
            Check(TEXT("FarStick"),FMath::Abs(Yaw+90.)<5. && Position.Z>200. &&
                FMath::Abs(TourCircuit::FLayout::Wall(0,1)-Position.Y-90.)<5.);
            break;
        case 250: Axis(EKeys::Gamepad_RightX,0); break;
        case 320: Check(TEXT("FarReturn"),FMath::Abs(Yaw)<1. && Position.X<-1000); break;
        case 325: Key(EKeys::V,true); break;
        case 328: Key(EKeys::V,false); break;
        case 332: Key(EKeys::Gamepad_RightThumbstick,true); break;
        case 361:
            // The SU7 roof sensor obstructs a turn in place at hood height.
            Check(TEXT("HoodRear"),FMath::Abs(Yaw)>179. && Position.X>75. && Position.X<95. &&
                (FParse::Param(FCommandLine::Get(),TEXT("TourKestrel")) || Position.Z>150.));
            break;
        case 365: Key(EKeys::Gamepad_RightThumbstick,false); break;
        case 394:
            Check(TEXT("HoodReturn"),FMath::Abs(Yaw)<1. && Position.X>75. && Position.X<95. &&
                Position.Z>70. && Position.Z<90.);
            break;
        case 400: Key(EKeys::V,true); break;
        case 403: Key(EKeys::V,false); break;
        case 411:
            Test->TestTrue(TEXT("Cycle restores close chase"),Position.X<-800 && Position.X>-1000);
            return true;
        }
        if (Frame>=220 && Frame<250) Axis(EKeys::Gamepad_RightX,-1);
        return false;
    }

private:
    FAutomationTestBase* Test;
    int32 Frame=0;
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourLookInputChecks,"UnrealTour.Camera.LookInput",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourLookInputChecks::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FLookSequence(this));
    return true;
}
#endif
