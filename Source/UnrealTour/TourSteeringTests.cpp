#include "TourMode.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/Engine.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "Misc/AutomationTest.h"
#include "UnrealClient.h"
#include "Slate/SceneViewport.h"

namespace
{
// Opt-in standalone regression. A short turn into the edge envelope followed
// by a full brake on Hamilton Straight, using the normal manual controller.
struct FManualTurn final : IAutomationLatentCommand
{
    FAutomationTestBase* Test;
    double Start=-1.,MaxYaw=0.,Peak=0.,MaxOffset=0.;
    int32 Stage=0;
    explicit FManualTurn(FAutomationTestBase* In) : Test(In) {}
    virtual bool Update() override
    {
        auto* World=GEngine->GameViewport ? GEngine->GameViewport->GetWorld() : nullptr;
        auto* PC=World ? World->GetFirstPlayerController() : nullptr;
        auto* Driver=PC ? Cast<ATourDriver>(PC->GetPawn()) : nullptr;
        if (!Driver || !Driver->IsManualDrive() || Driver->bStraight || !Driver->bUltra)
        {
            Test->AddError(TEXT("Requires manual SU7 on the circuit"));
            return true;
        }
        auto Key=[PC](FKey K,bool Down)
        {
            auto Device=IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,K,Down?IE_Pressed:IE_Released,Down?1.f:0.f,false,FPlatformTime::Cycles64()));
        };
        const bool Left=FParse::Param(FCommandLine::Get(),TEXT("TourTurnLeft"));
        const FKey Turn=Left ? EKeys::A : EKeys::D;
        if (!Stage) { Key(EKeys::W,true); Start=World->GetTimeSeconds(); ++Stage; }
        const double T=World->GetTimeSeconds()-Start;
        const auto* Body=CastChecked<UBoxComponent>(Driver->GetRootComponent());
        const double Yaw=Body->GetPhysicsAngularVelocityInDegrees().Z*(Left?-1.:1.);
        MaxYaw=FMath::Max(MaxYaw,Yaw);
        Peak=FMath::Max(Peak,Driver->Speed);
        MaxOffset=FMath::Max(MaxOffset,Driver->Route.Project(FVector2D(Driver->GetActorLocation())).Distance*.01);
        if (Stage==1 && T>=2.7) { Key(EKeys::W,false); Key(Turn,true); ++Stage; }
        // Exercise the contact transition despite the slower progressive ramp.
        // The separate replay pulse remains identical to the baseline.
        if (Stage==2 && T>=2.95) { Key(Turn,false); Key(EKeys::S,true); ++Stage; }
        if (T<7.) return false;
        Key(EKeys::S,false);
        UE_LOG(LogTemp,Display,TEXT("TOUR manual left=%d peak=%.3f yaw=%.3f offset=%.3f stop=%.3f"),int32(Left),Peak,MaxYaw,MaxOffset,Driver->Speed);
        Test->TestTrue(TEXT("Steered into the edge envelope and stopped"),Peak>90. && MaxYaw>1. && MaxOffset>4. && MaxOffset<7. && Driver->Speed<1.);
        return true;
    }
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourManualTurnTest,"UnrealTour.Contact.ManualTurn",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourManualTurnTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FManualTurn(this));
    return true;
}

// Exercise the standalone manual controller. This deliberately bypasses OS
// input and never activates the desktop. Inspect the recorded HUD separately.
class FTourAdviceInput : public IAutomationLatentCommand
{
    FAutomationTestBase* Test;
    int32 Frame=0,Step=0,Preview=0;
    double Start=0.,Warning=0.;
public:
    explicit FTourAdviceInput(FAutomationTestBase* In) : Test(In) {}
    virtual bool Update() override
    {
        auto* Client=GEngine->GameViewport.Get();
        auto* PC=Client ? Client->GetWorld()->GetFirstPlayerController() : nullptr;
        auto* Car=PC ? Cast<ATourDriver>(PC->GetPawn()) : nullptr;
        if (!Car || !Car->IsManualDrive() || Car->bStraight || !Client->GetGameViewport())
        {
            Test->AddError(TEXT("Use a manual circuit window")); return true;
        }
        const auto Device=IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
        auto Key=[&](FKey K,bool Down)
        {
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,K,Down?IE_Pressed:IE_Released,
                Down?1.f:0.f,K.IsGamepadKey(),FPlatformTime::Cycles64()));
        };
        const double T=Car->GetWorld()->GetTimeSeconds();
        const auto Shot=[&](const TCHAR* Label)
        {
            UE_LOG(LogTemp,Display,TEXT("TOUR advice %s turn=%d show=%d warning=%d speed=%.2f target=%.2f brake=%.3f app=%d viewport=%d"),
                Label,Car->Cue.Turn,int32(Car->bShowCue),int32(Car->Cue.bBrake),Car->Speed,Car->Cue.TargetKph,Car->BrakeInput,
                int32(FApp::HasFocus()),int32(Client->GetGameViewport()->HasFocus()));
            if (FParse::Param(FCommandLine::Get(),TEXT("TourLookShots"))) FScreenshotRequest::RequestScreenshot(false);
        };
        ++Frame;
        if (Frame==1) Key(EKeys::Gamepad_FaceButton_Right,true);
        if (Frame==3)
        {
            Test->TestTrue(TEXT("Controller B retains inspection"),Car->bInspect && Car->bShowCue);
            Key(EKeys::Gamepad_FaceButton_Right,false);
            Key(EKeys::I,true);
        }
        if (Frame==5)
        {
            Test->TestFalse(TEXT("I releases inspection"),Car->bInspect);
            Key(EKeys::I,false);
        }
        if (Frame>=6 && Frame<=13)
            PC->InputKey(FInputKeyEventArgs(nullptr,Device,EKeys::Gamepad_LeftX,Frame<=10?.20f:0.f,
                PC->GetWorld()->GetDeltaSeconds(),1,FPlatformTime::Cycles64()));
        if (Frame==10)
        {
            UE_LOG(LogTemp,Display,TEXT("TOUR stick input=.20 demand=%.6f"),Car->SteeringInput);
            Test->TestTrue(TEXT("One steering dead zone"),Car->SteeringInput>.05 && Car->SteeringInput<.06);
        }
        if (Frame==14) Key(EKeys::R,true);
        if (Frame==16) {Key(EKeys::R,false); Key(EKeys::W,true); Start=T;}
        if (Frame<17) return false;
        if (Step<5) Test->TestEqual(TEXT("No automatic brake"),Car->BrakeInput,0.f);
        if (Step==0 && Car->Cue.Turn && !Car->Cue.bBrake && Car->Speed>Car->Cue.TargetKph)
        {
            Shot(TEXT("preview")); Preview=Frame; ++Step;
        }
        else if (Step==1 && Frame==Preview+3) Key(EKeys::B,true);
        else if (Step==1 && !Car->bShowCue)
        {
            Shot(TEXT("hidden")); Key(EKeys::B,false); ++Step;
        }
        else if (Step==2) { Key(EKeys::B,true); ++Step; }
        else if (Step==3 && Car->bShowCue) {Key(EKeys::B,false); ++Step;}
        else if (Step==4 && Car->Cue.bBrake)
        {
            Test->TestTrue(TEXT("Abbey warning and W still driving"),Car->Cue.Turn==1 && Car->ThrottleInput==1.f && Car->Powertrain.DriveN>0.);
            Shot(TEXT("warning")); Warning=T; ++Step;
        }
        else if (Step==5 && T-Warning>=.5)
        {
            Test->TestEqual(TEXT("Warning remains advisory"),Car->BrakeInput,0.f);
            Key(EKeys::W,false); Key(EKeys::S,true); ++Step;
        }
        else if (Step==6 && T-Warning>=1.)
        {
            Test->TestTrue(TEXT("Requested braking"),Car->BrakeInput==1.f && Car->Powertrain.BrakeN>0.);
            Shot(TEXT("braking")); Key(EKeys::S,false); ++Step;
        }
        else if (Step==7 && T-Warning>=1.2) { Key(EKeys::R,true); ++Step; }
        else if (Step==8 && T-Warning>=1.3)
        {
            Test->TestTrue(TEXT("Manual reset clears advice"),!Car->Cue.Turn && Car->Speed<1.);
            Key(EKeys::R,false); return true;
        }
        if (T-Start>9.) { Test->AddError(FString::Printf(TEXT("Cue sequence stalled at %d"),Step)); return true; }
        return false;
    }
};
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAdviceInputTest,"UnrealTour.Contact.AdviceInput",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)
bool FTourAdviceInputTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FTourAdviceInput(this));
    return true;
}
#endif
