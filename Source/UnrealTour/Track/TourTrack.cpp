#include "TourTrack.h"
#include "../Rendering/TourLookDev.h"
#include "Engine/World.h"
#include "TimerManager.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/Pawn.h"
#include "Components/BoxComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/ConstructorHelpers.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#endif

#include "CircuitMesh.h"
#include "CircuitScenery.h"
#include "Materials/MaterialInstanceDynamic.h"

void UTourBarrierMesh::GetMeshId(FString& OutMeshId)
{
    uint32 Key=0;
    for (int32 I=0; I<GetNumSections(); ++I)
    {
        const auto* Section=GetProcMeshSection(I);
        if (!Section || !Section->bEnableCollision) continue;
        for (const auto& V : Section->ProcVertexBuffer)
            Key=FCrc::MemCrc32(&V.Position,sizeof(V.Position),Key);
        const auto& Indices=Section->ProcIndexBuffer;
        Key=FCrc::MemCrc32(Indices.GetData(),Indices.Num()*sizeof(uint32),Key);
    }
    OutMeshId=FString::Printf(TEXT("TourBarrier_%08x"),Key);
}

ATourTrack::ATourTrack()
{
    PrimaryActorTick.bCanEverTick = false;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Origin"));
    RootComponent->SetMobility(EComponentMobility::Static);

    // One analytic contact plane for the entire track and runoff. Wheel traces
    // never hit the seams between individual render triangles or painted layers.
    Ground = CreateDefaultSubobject<UBoxComponent>(TEXT("ContactSurface"));
    Ground->SetupAttachment(RootComponent);
    Ground->SetMobility(EComponentMobility::Static);
    Ground->InitBoxExtent(FVector(180000,180000,100));
    Ground->SetRelativeLocation(FVector(0,0,-100));
    if (FParse::Param(FCommandLine::Get(),TEXT("TourStraight")))
    {
        Ground->InitBoxExtent(FVector(510000.,2000.,100.));
        Ground->SetRelativeLocation(FVector(490000.,TourCircuit::GridY,-100.));
    }
    Ground->SetCollisionProfileName(TEXT("BlockAll"));
    Ground->SetGenerateOverlapEvents(false);

    LandscapeMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Circuit"));
    LandscapeMesh->SetupAttachment(RootComponent);
    LandscapeMesh->SetMobility(EComponentMobility::Static);
    LandscapeMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Guardrails = CreateDefaultSubobject<UTourBarrierMesh>(TEXT("Armco"));
    Guardrails->SetupAttachment(RootComponent);
    Guardrails->SetMobility(EComponentMobility::Static);
    Guardrails->SetCollisionProfileName(TEXT("BlockAll"));
    Guardrails->SetGenerateOverlapEvents(false);
    Guardrails->bUseComplexAsSimpleCollision = true;
    Guardrails->bUseAsyncCooking = false;

    auto* Sun = CreateDefaultSubobject<UDirectionalLightComponent>(TEXT("AfternoonSun"));
    Sun->SetupAttachment(RootComponent);
    auto* Air = CreateDefaultSubobject<USkyAtmosphereComponent>(TEXT("Atmosphere"));
    Air->SetupAttachment(RootComponent);
    auto* Sky = CreateDefaultSubobject<USkyLightComponent>(TEXT("Ambient"));
    Sky->SetupAttachment(RootComponent);
    auto* Fog = CreateDefaultSubobject<UExponentialHeightFogComponent>(TEXT("ValleyHaze"));
    Fog->SetupAttachment(RootComponent);
    auto* Clouds = CreateDefaultSubobject<UVolumetricCloudComponent>(TEXT("Clouds"));
    Clouds->SetupAttachment(RootComponent);
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> CloudMaterial(
        TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst.m_SimpleVolumetricCloud_Inst"));
    if (CloudMaterial.Succeeded()) Clouds->SetMaterial(CloudMaterial.Object);

    FTourLookDev::ConfigureWorldAtmosphere(GetWorld(), {Sun, Air, Sky, Fog, Clouds});
}

void ATourTrack::PostInitializeComponents()
{
    Super::PostInitializeComponents();
    using namespace TourCircuit;
    const FLayout Course;
    int32 Sample=0;
    if (FParse::Param(FCommandLine::Get(),TEXT("TourPhoto")) &&
        FParse::Value(FCommandLine::Get(),TEXT("Sample="),Sample) && Course.Line.IsValidIndex(Sample))
    {
        const FVector Position=Course.At(Sample)+FVector(0,0,51);
        const FRotator Heading=Course.Along(Sample).Rotation();
        FTimerHandle ReviewTimer;
        GetWorld()->GetTimerManager().SetTimer(ReviewTimer, FTimerDelegate::CreateWeakLambda(this,[this,Position,Heading]()
        {
            APlayerController* PC=GetWorld()->GetFirstPlayerController();
            if (PC && PC->GetPawn())
                PC->GetPawn()->SetActorLocationAndRotation(Position,Heading,false,nullptr,ETeleportType::TeleportPhysics);
        }),.5f,false);
    }
    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    LandscapeMesh->SetMaterial(0,Surface);
    Guardrails->SetMaterial(0,Surface);

    FBatch Road, Trim, Windows, Groves, Verge;
    // Optional level runway. Reuse the normal static ground, sky and material.
    if (FParse::Param(FCommandLine::Get(),TEXT("TourStraight")))
    {
        for (int32 I=-2; I<100; ++I)
        {
            const double X=I*10000.;
            Road.Quad({X,GridY-2000.,0},{X,GridY+2000.,0},{X+10000.,GridY+2000.,0},
                      {X+10000.,GridY-2000.,0},FLinearColor(.09f,.09f,.09f));
            for (double Side : {-1.,1.})
            {
                const double Y=GridY+Side*1800.;
                Road.Quad({X,Y,.2},{X,Y+20.,.2},{X+10000.,Y+20.,.2},{X+10000.,Y,.2},Chalk);
            }
        }
        Road.Publish(LandscapeMesh,false);
        return;
    }
    TArray<FVector> TreeSites;
    Pave(Course,Road,Trim);
    if (!LoadVenue(LandscapeMesh,Guardrails,Windows,TreeSites))
        UE_LOG(LogTemp,Error,TEXT("Cannot load Silverstone venue"));
    Countryside(LandscapeMesh,TreeSites,Verge,Groves);
    Road.Publish(LandscapeMesh,false,4);
    auto* Asphalt=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Circuit.M_Circuit"));
    LandscapeMesh->SetMaterial(4,Asphalt ? Asphalt : Surface);
    Verge.Publish(LandscapeMesh,false,6);
    auto* Grass=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Verge.M_Verge"));
    LandscapeMesh->SetMaterial(6,Grass ? Grass : Surface);
    Trim.Publish(LandscapeMesh,false,1);
    Windows.Publish(LandscapeMesh,false,2);
    LandscapeMesh->SetMaterial(1,Surface);
    LandscapeMesh->SetMaterial(2,Surface);
    if (auto* Foliage=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Grove.M_Grove")))
    {
        Groves.Publish(LandscapeMesh,false,3);
        LandscapeMesh->SetMaterial(3,Foliage);
    }
    if (auto* Finish=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Car.M_Car")))
    {
        for (int32 I : {1,2})
        {
            auto* MID=UMaterialInstanceDynamic::Create(Finish,this);
            MID->SetScalarParameterValue(TEXT("VertexTint"),1.f);
            MID->SetScalarParameterValue(TEXT("Roughness"),I==1 ? .52f : .05f);
            MID->SetScalarParameterValue(TEXT("Metallic"),I==1 ? .08f : .14f);
            MID->SetScalarParameterValue(TEXT("Specular"),I==1 ? .48f : .68f);
            MID->SetScalarParameterValue(TEXT("ClearCoat"),I==1 ? .08f : 1.f);
            MID->SetScalarParameterValue(TEXT("CoatRoughness"),I==1 ? .18f : .03f);
            LandscapeMesh->SetMaterial(I,MID);
        }
    }
}

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitTest, "UnrealTour.Track.Circuit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    const FLayout Course;
    TArray<FVector> Points;
    ATourTrack::BuildCenterline(Points);
    TestEqual(TEXT("Uniform samples"),Points.Num(),Samples);
    TestTrue(TEXT("Grid position"),Points[0].Equals(FVector(0,-10000,0)));
    TestTrue(TEXT("Hamilton Straight heading"),Course.Along(0).X>.99999);
    TestEqual(TEXT("GP corners"),Course.Bends.Num(),18);
    double Length=0;
    for (int32 I=0; I<Samples; ++I)
    {
        const double Step=(Course.At(I)-Course.At(I+1)).Size();
        Length+=Step;
        if (FMath::Abs(Step-Course.Spacing)>.5 || Course.Width(I)<600 || Course.Width(I)>875)
        {
            AddError(FString::Printf(TEXT("Unexpected spacing or width at %d"),I));
            return false;
        }
        if (I%30==0)
        {
            double Phase=0;
            TestTrue(TEXT("Inside surveyed edge"),ATourTrack::ProjectOnCircuit(Course.Offset(I,Course.Width(I)-20),Phase));
            TestFalse(TEXT("Beyond surveyed edge"),ATourTrack::ProjectOnCircuit(Course.Offset(I,Course.Width(I)+20),Phase));
        }
    }
    TestTrue(TEXT("5891 metre GP loop"),FMath::Abs(Length-589100.)<100.);
    FBatch Road,Trim,Windows;
    Pave(Course,Road,Trim);
    TestEqual(TEXT("Road UVs"),Road.UVs.Num(),Road.Points.Num());
    TestEqual(TEXT("Racing line"),Road.UV1.Num(),Road.Points.Num());
    TestTrue(TEXT("Two complete shader periods"),FMath::IsNearlyEqual(Road.UVs[Road.UVs.Num()-2].X,0.));
    for (int32 K=0; K<Road.Points.Num(); ++K)
    {
        const FVector& N=Road.Normals[K];
        if (!N.IsNormalized() || N.Z<.90 || FMath::Abs(N | Road.Tangents[K].TangentX)>.001)
        {
            AddError(FString::Printf(TEXT("Bad road normal or tangent at %d"),K));
            return false;
        }
    }
    TArray<FVector> TreeSites;
    TestTrue(TEXT("Venue, barrier layers and texture assets"),LoadVenue(nullptr,nullptr,Windows,TreeSites));
    TestTrue(TEXT("Hotel and bridge glazing"),Windows.Indices.Num()>2000);
    TestTrue(TEXT("Tree belts"),TreeSites.Num()>2000);
    return true;
}
#endif
