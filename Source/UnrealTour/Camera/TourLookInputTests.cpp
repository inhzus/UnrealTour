#include "../TourMode.h"
#include "../Track/CircuitLayout.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Camera/PlayerCameraManager.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "Slate/SceneViewport.h"
#include "Widgets/SWindow.h"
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

// Exercise Slate capture and relative movement, including the first click
// after capture loss. Requires a real game window rather than -RenderOffscreen.
class FPointerOrbit : public IAutomationLatentCommand
{
public:
    explicit FPointerOrbit(FAutomationTestBase* InTest) : Test(InTest) {}

    virtual bool Update() override
    {
        auto* Client=GEngine->GameViewport.Get();
        auto* Viewport=Client ? Client->GetGameViewport() : nullptr;
        auto* PC=Client ? Client->GetWorld()->GetFirstPlayerController() : nullptr;
        auto* Driver=PC ? Cast<ATourDriver>(PC->GetPawn()) : nullptr;
        if (!Viewport || !Driver || !PC->PlayerCameraManager || !Client->GetWindow())
        {
            Test->AddError(TEXT("Run PointerDrag in a standalone game window"));
            return true;
        }
        auto& Slate=FSlateApplication::Get();
        const auto& Geometry=Viewport->GetCachedGeometry();
        const FVector2D Centre=Geometry.LocalToAbsolute(Geometry.GetLocalSize()*.5f);
        const int32 Phase=Frame%135;
        const int32 Direction=Frame<135 ? 1 : -1;
        const double Yaw=PC->PlayerCameraManager->GetCameraRotation().Yaw-Driver->GetActorRotation().Yaw;
        if (Phase==0)
        {
            Slate.ReleaseAllPointerCapture();
            Travel=0.;
            Start=Driver->GetActorLocation();
            if (Driver->bAutoDrive) Test->TestTrue(TEXT("Unlimited AI"),Driver->IsInteractiveAutoDrive());
        }
        if (Phase==3) Slate.OnMouseDown(Client->GetWindow()->GetNativeWindow(),EMouseButtons::Right,Centre);
        if (Phase==7)
        {
            Test->TestTrue(TEXT("Drag has viewport focus and mouse capture"),Viewport->HasFocus() && Viewport->HasMouseCapture());
            Test->TestTrue(TEXT("First press reached player input"),PC->IsInputKeyDown(EKeys::RightMouseButton));
        }
        if (Phase>=8 && Phase<48) Slate.OnRawMouseMove(50*Direction,0);
        if ((Phase==17 || Phase==25 || Phase==120) && FParse::Param(FCommandLine::Get(),TEXT("TourLookShots")))
            PC->ConsoleCommand(TEXT("Shot"));
        if (Phase>=8 && Phase<=53) Travel+=FRotator::NormalizeAxis(Yaw-PreviousYaw);
        if (Phase==53)
        {
            UE_LOG(LogTemp,Display,TEXT("TOUR DRAG view=%s travel=%.2f yaw=%.2f"),Direction>0?TEXT("close"):TEXT("far"),Travel,Yaw);
            Test->TestTrue(TEXT("Full orbit plus 80 degrees"),FMath::Abs(Travel*Direction-440.)<20.);
            Slate.OnMouseUp(EMouseButtons::Right,Centre);
        }
        if (Phase==120)
        {
            Test->TestFalse(TEXT("Button released"),PC->IsInputKeyDown(EKeys::RightMouseButton));
            Test->TestTrue(TEXT("Camera returned behind driver"),FMath::Abs(FRotator::NormalizeAxis(Yaw))<10.);
            const double Distance=FVector::Dist(Driver->GetActorLocation(),Start)*.01;
            const double Boom=(PC->PlayerCameraManager->GetCameraLocation()-Driver->GetActorLocation()).Size2D();
            UE_LOG(LogTemp,Display,TEXT("TOUR RETURN boom=%.1f cm yaw=%.2f speed=%.1f km/h travel=%.1f m captured=%d"),
                Boom,FRotator::NormalizeAxis(Yaw),Driver->Speed,Distance,Viewport->HasMouseCapture());
            Test->TestTrue(TEXT("Selected chase view"),Direction>0 ? Boom<960. && Boom>760. : Boom>990.);
            if (Driver->bAutoDrive)
            {
                Test->TestFalse(TEXT("Free AI cursor"),Viewport->HasMouseCapture());
                Test->TestTrue(TEXT("Driving continued"),Driver->Speed>1. && Distance>1. && !Driver->bRecovering && Driver->Lap.bValid);
            }
        }
        if (Phase==123 || Phase==126)
        {
            const auto Device=IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,EKeys::V,Phase==123?IE_Pressed:IE_Released,
                Phase==123?1.f:0.f,false,FPlatformTime::Cycles64()));
        }
        PreviousYaw=Yaw;
        return ++Frame==270;
    }
private:
    FAutomationTestBase* Test;
    int32 Frame=0;
    double Travel=0., PreviousYaw=0.;
    FVector Start=FVector::ZeroVector;
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourLookInputChecks,"UnrealTour.Camera.LookInput",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourLookInputChecks::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FLookSequence(this));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPointerOrbitChecks,"UnrealTour.Camera.PointerDrag",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourPointerOrbitChecks::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FPointerOrbit(this));
    return true;
}
#endif
