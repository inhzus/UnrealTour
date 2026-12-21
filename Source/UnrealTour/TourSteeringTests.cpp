#include "TourMode.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/Engine.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "Misc/AutomationTest.h"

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
        if (Stage==2 && T>=2.90) { Key(Turn,false); Key(EKeys::S,true); ++Stage; }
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
#endif
