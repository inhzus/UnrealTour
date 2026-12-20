#include "TourMode.h"
#include "Track/TourTrack.h"
#include "Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/AutomationTest.h"

namespace
{
    const FVector Grid(0,-ATourTrack::Radius, 51.);
    constexpr double Mass = 1300.;
}

ATourMode::ATourMode()
{
    DefaultPawnClass=ATourDriver::StaticClass();
    HUDClass=ATourDisplay::StaticClass();
}

void ATourMode::InitGame(const FString& Map, const FString& Options, FString& Error)
{
    Super::InitGame(Map,Options,Error);
    GetWorld()->SpawnActor<ATourTrack>();
}

void ATourMode::RestartPlayer(AController* Player)
{
    RestartPlayerAtTransform(Player, FTransform(Grid));
}

ATourDriver::ATourDriver()
{
    PrimaryActorTick.bCanEverTick=true;
    PrimaryActorTick.TickGroup=TG_PrePhysics;
    Chassis=CreateDefaultSubobject<UBoxComponent>(TEXT("Chassis"));
    SetRootComponent(Chassis);
    Chassis->InitBoxExtent(FVector(218,96,33));
    Chassis->SetCollisionProfileName(TEXT("PhysicsActor"));
    Chassis->SetSimulatePhysics(true);
    Chassis->SetAngularDamping(.68f);
    Chassis->SetLinearDamping(.008f);
    Chassis->SetUseCCD(true);
    Camera=CreateDefaultSubobject<UCameraComponent>(TEXT("Follow"));
    Camera->SetupAttachment(Chassis);
    Camera->SetAbsolute(false,true,false);
    Camera->SetFieldOfView(80.f);
    Camera->SetRelativeLocation(FVector(-660,0,220));
    Camera->SetWorldRotation(FRotator(-12,0,0));
    Camera->PostProcessSettings.bOverride_AutoExposureMethod=true;
    Camera->PostProcessSettings.AutoExposureMethod=AEM_Manual;
    Camera->PostProcessSettings.bOverride_AutoExposureApplyPhysicalCameraExposure=true;
    Camera->PostProcessSettings.AutoExposureApplyPhysicalCameraExposure=false;
    Camera->PostProcessSettings.bOverride_AutoExposureBias=true;
    Camera->PostProcessSettings.AutoExposureBias=0.f;
}

void ATourDriver::BeginPlay()
{
    Super::BeginPlay();
    Chassis->SetMassOverrideInKg(NAME_None, Mass);
    Body=GetWorld()->SpawnActor<ATourCarBody>(GetActorLocation(),GetActorRotation());
    if (Body) Body->AttachToActor(this, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
    bTest=FParse::Param(FCommandLine::Get(),TEXT("TourSmoke"));
    UE_LOG(LogTemp,Display,TEXT("TOUR ready, body=%d mass=%.1f"), IsValid(Body.Get()),Chassis->GetMass());
}

void ATourDriver::ReturnToGrid()
{
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    SetActorLocationAndRotation(Grid,FRotator::ZeroRotator,false,nullptr,ETeleportType::TeleportPhysics);
    Steer=0;
    bRunning=false;
    Lap.Elapsed=Lap.Travel=Lap.Previous=0;
    Lap.bValid=true;
}

void ATourDriver::Tick(float Dt)
{
    Super::Tick(Dt);
    APlayerController* PC=Cast<APlayerController>(GetController());
    if (!PC || !Body || Dt<=0.f) return;
    const auto Down=[PC](FKey Key){ return PC->IsInputKeyDown(Key)?1.f:0.f; };
    const auto Axis=[PC](FKey Key){ return PC->GetInputAnalogKeyState(Key); };
    const auto Press=[PC](FKey Key){ return PC->WasInputKeyJustPressed(Key); };
    const auto Stick=[](float X){ return FMath::Sign(X)*FMath::Max(0.f,(FMath::Abs(X)-.11f)/.89f); };
    if (Press(EKeys::R) || Press(EKeys::Gamepad_FaceButton_Top) || GetActorLocation().Z < -300.)
        ReturnToGrid();
    if (Press(EKeys::C) || Press(EKeys::Gamepad_FaceButton_Right))
    {
        bInspect=!bInspect;
        Azimuth=0;
        Elevation=14;
        Distance=660;
    }
    if (Press(EKeys::Escape)) PC->ConsoleCommand(TEXT("quit"));
    Time+=Dt;
    if (FParse::Param(FCommandLine::Get(),TEXT("TourPhoto")))
    {
        static int Stage=0;
        if (Time>2 && Stage==0) { Stage++; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>3 && Stage==1) { Stage++; bInspect=true; Azimuth=132; Elevation=11; Distance=530; }
        if (Time>4 && Stage==2) { Stage++; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>5) FPlatformMisc::RequestExit(false);
    }
    const FTransform T=GetActorTransform();
    const FVector Position=T.GetLocation(), Forward=GetActorForwardVector();
    const FVector Velocity=Chassis->GetPhysicsLinearVelocity()*.01;
    const double V=Velocity.Dot(Forward);
    Speed=Velocity.Size2D()*3.6;
    const float Pedal=bTest ? (Time<2.5f ? .60f : 0.f) : FMath::Max(Down(EKeys::W),Axis(EKeys::Gamepad_RightTriggerAxis));
    const float Brake=bTest ? (Time>2.5f ? 1.f : 0.f) : FMath::Max(Down(EKeys::S),Axis(EKeys::Gamepad_LeftTriggerAxis));
    const float X=Stick(Axis(EKeys::Gamepad_LeftX));
    const float Input=bTest ? .055f : FMath::Clamp(Down(EKeys::D)-Down(EKeys::A)+X*(.52f+.48f*FMath::Abs(X)),-1.f,1.f);
    const float Limit=FMath::Clamp(33.0/(1.f+.00053f*Speed*Speed),3.0,33.0);
    Steer=FMath::FInterpTo(Steer,Input*Limit,Dt,7.f);
    double Phase;
    const bool OnRoad=ATourTrack::ProjectOnCircuit(Position,Phase);
    bRunning |= Pedal>.05f || Speed>1.;
    if (bRunning) Lap.Advance(Dt,Phase,OnRoad);

    // Springs supply vertical load. Tire forces act at the contact patch so
    // braking and cornering transfer weight through the rigid body.
    FCollisionQueryParams Q(SCENE_QUERY_STAT(TourSuspension),false,this);
    Q.AddIgnoredActor(Body);
    int32 Contacts=0;
    Body->SetBrakeLights(Brake>.04f);
    for (int32 I=0; I<4; ++I)
    {
        const bool Front=I<2;
        const FVector Hub=T.TransformPosition(FVector(Front?140:-130,(I%2)?82:-82,0));
        const float Angle=Front?Steer:0.f;
        FHitResult Hit;
        float Offset=-12.f;
        if (GetWorld()->LineTraceSingleByChannel(Hit,Hub,Hub-FVector(0,0,64),ECC_Visibility,Q))
        {
            ++Contacts;
            Offset=FMath::Clamp(50.f-Hit.Distance,-12.f,12.f);
            const FVector Contact=Hit.ImpactPoint;
            const FVector At=Chassis->GetPhysicsLinearVelocityAtPoint(Contact)*.01;
            const double Static=Mass*9.81*(Front?130.:140.)/540.;
            const double Load=FMath::Clamp(Static+Offset*510.-At.Z*4400.,0.,14000.);
            const FVector Long=Forward.RotateAngleAxis(Angle,FVector::UpVector).GetSafeNormal2D();
            const FVector Lat=FVector::CrossProduct(FVector::UpVector,Long);
            const double SpeedX=At.Dot(Long);
            const double Slip=FMath::Atan2(At.Dot(Lat),FMath::Max(9.,FMath::Abs(SpeedX)));
            const double Power=Front ? 0. : Pedal*FMath::Min(4400.,175000./FMath::Max(1.,FMath::Abs(SpeedX)));
            const double Retard=(Brake*(Front?5500.:4100.)+60.)*FMath::Clamp(SpeedX*1.7,-1.,1.);
            const FVector2D Force=TourDrive::ContactForce(Load,Power-Retard,Slip,OnRoad);
            Chassis->AddForceAtLocation((Long*Force.X+Lat*Force.Y+FVector::UpVector*Load)*100.,Contact);
            Spin[I]=FMath::Fmod(Spin[I]+FMath::RadiansToDegrees(SpeedX*Dt/.34),360.);
        }
        Body->SetWheelPose(I,Angle,Spin[I],Offset);
    }
    Chassis->AddForce(-Velocity*Velocity.Size()*46.);
    if (bInspect)
    {
        Azimuth+=Dt*100*(Stick(Axis(EKeys::Gamepad_RightX))+Down(EKeys::Right)-Down(EKeys::Left));
        Elevation=FMath::Clamp(Elevation+Dt*48*(Stick(Axis(EKeys::Gamepad_RightY))+Down(EKeys::Up)-Down(EKeys::Down)),3.f,78.f);
        Distance=FMath::Clamp(Distance+Dt*380*(Down(EKeys::PageDown)-Down(EKeys::PageUp)),395.f,1700.f);
    }
    const FRotator Aim(-Elevation,GetActorRotation().Yaw+Azimuth,0);
    Camera->SetWorldLocationAndRotation(Position+FVector(0,0,50)-Aim.Vector()*Distance,Aim);
    if (bTest && Time>4.5f)
    {
        const bool Ok=Contacts==4 && Position.X>1000. && Speed<10. && FMath::Abs(Position.Z-50.)<5.;
        UE_LOG(LogTemp,Display,TEXT("TOUR SMOKE %s contacts=%d pos=%s speed=%.2f"),Ok?TEXT("PASS"):TEXT("FAIL"),Contacts,*Position.ToString(),Speed);
        FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);
    }
}

void ATourDisplay::DrawHUD()
{
    Super::DrawHUD();
    auto* Car=Cast<ATourDriver>(GetOwningPawn());
    if (!Car || !Canvas || Car->bInspect) return;
    const auto& Lap=Car->Lap;
    const float Scale=FMath::Clamp(Canvas->SizeX/1500.f,.64f,1.6f);
    const float Y=Canvas->SizeY-94*Scale;
    const FLinearColor Gold(1,.39f,.066f), White(.94f,.97f,1.f), Muted(.57f,.65f,.74f);
    auto Label=[&](const FString& S, float X, float Offset, FLinearColor Ink, float Ratio=1.f)
    {
        DrawText(S,Ink,X*Scale,Y+Offset*Scale,GEngine->GetMediumFont(),Ratio*Scale);
    };
    DrawRect(FLinearColor(.008f,.015f,.022f,.88f),32*Scale,Y,440*Scale,66*Scale);
    DrawRect(Gold,32*Scale,Y,4*Scale,66*Scale);
    Label(FString::Printf(TEXT("%03d"),FMath::RoundToInt32(Car->Speed)),50,12,White,2.f);
    Label(TEXT("KM/H"),129,30,Gold,.84f);
    Label(Lap.bValid ? TEXT("CURRENT") : TEXT("INVALID"),197,8,Lap.bValid?Muted:Gold,.78f);
    Label(FString::Printf(TEXT("%.3f"), Lap.Elapsed),197,27,White,1.28f);
    Label(TEXT("BEST LAP"),342,8,Muted,.78f);
    Label(Lap.Best>0 ? FString::Printf(TEXT("%.3f"),Lap.Best) : TEXT("--.---"),342,27,White,1.28f);
}

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourChecks,"UnrealTour.Drive.GripAndTiming",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    TestTrue(TEXT("Airborne tires have no grip"),ContactForce(0,500,1,true).IsZero());
    const auto Mixed=ContactForce(3200,4500,.1,true);
    TestTrue(TEXT("Combined forces stay within grip"), Mixed.Size()<=4288.001 && Mixed.Y<0);
    TestTrue(TEXT("Grass reduces grip"),ContactForce(3200,5000,0,false).Size()<Mixed.Size());
    FLap L;
    for (int I=1; I<=640; ++I)
        L.Advance(.01,I*.01,I!=300);
    TestEqual(TEXT("Off-track lap rejected"),L.Count,0);
    for (int I=641; I<=1280; ++I) L.Advance(.01,I*.01,true);
    TestEqual(TEXT("One good lap"),L.Count,1);
    TestTrue(TEXT("Lap time"),FMath::IsNearlyEqual(L.Best,6.28,.02));
    TArray<FVector> Line;
    ATourTrack::BuildCenterline(Line);
    FLap Circuit;
    for (int32 Pass=0; Pass<2; ++Pass)
    {
        for (int32 I=1; I<=Line.Num(); ++I)
        {
            FVector P=Line[I%Line.Num()]+FVector(0,0,51);
            if (Pass==0 && I==40) P.Y+=ATourTrack::HalfWidth+10;
            double Phase;
            const bool OnRoad=ATourTrack::ProjectOnCircuit(P,Phase);
            Circuit.Advance(.05,Phase,OnRoad);
        }
        TestEqual(TEXT("Only the clean circuit counts"),Circuit.Count,Pass);
    }
    TestTrue(TEXT("Finish at grid"),FMath::IsNearlyEqual(Circuit.Best,Line.Num()*.05,.001));
    return true;
}
#endif
