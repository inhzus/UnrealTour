#include "TourTrack.h"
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
#include "Materials/MaterialInstanceDynamic.h"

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
    Ground->InitBoxExtent(FVector(63000,63000,100));
    Ground->SetRelativeLocation(FVector(0,0,-100));
    Ground->SetCollisionProfileName(TEXT("BlockAll"));
    Ground->SetGenerateOverlapEvents(false);

    LandscapeMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Circuit"));
    LandscapeMesh->SetupAttachment(RootComponent);
    LandscapeMesh->SetMobility(EComponentMobility::Static);
    LandscapeMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Guardrails = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Armco"));
    Guardrails->SetupAttachment(RootComponent);
    Guardrails->SetMobility(EComponentMobility::Static);
    Guardrails->SetCollisionProfileName(TEXT("BlockAll"));
    Guardrails->SetGenerateOverlapEvents(false);
    Guardrails->bUseComplexAsSimpleCollision = true;
    Guardrails->bUseAsyncCooking = false;

    auto* Sun = CreateDefaultSubobject<UDirectionalLightComponent>(TEXT("AfternoonSun"));
    Sun->SetupAttachment(RootComponent);
    Sun->SetMobility(EComponentMobility::Movable);
    Sun->SetRelativeRotation(FRotator(-31,-48,0));
    Sun->SetAtmosphereSunLight(true);
    Sun->SetLightColor(FLinearColor(1.f,.891f,.732f));
    Sun->SetIntensity(9.8f);
    Sun->SetDynamicShadowDistanceMovableLight(17000.f);
    Sun->SetDynamicShadowCascades(4);
    // Screen-space contact shadows ground the car and kerbs; light shafts read
    // through the haze when the camera faces the sun.
    Sun->ContactShadowLength=.06f;
    Sun->bEnableLightShaftBloom=true;
    Sun->BloomScale=.08f;
    Sun->bCastCloudShadows=true;

    auto* Air = CreateDefaultSubobject<USkyAtmosphereComponent>(TEXT("Atmosphere"));
    Air->SetupAttachment(RootComponent);
    auto* Sky = CreateDefaultSubobject<USkyLightComponent>(TEXT("Ambient"));
    Sky->SetupAttachment(RootComponent);
    Sky->SetMobility(EComponentMobility::Movable);
    Sky->SetRealTimeCapture(true);
    Sky->SetIntensity(1.5f);
    Sky->SetLowerHemisphereColor(FLinearColor(.053f,.061f,.049f));
    auto* Fog = CreateDefaultSubobject<UExponentialHeightFogComponent>(TEXT("ValleyHaze"));
    Fog->SetupAttachment(RootComponent);
    Fog->SetFogDensity(.013f);
    Fog->SetStartDistance(8000);
    Fog->SetFogInscatteringColor(FLinearColor(.31f,.45f,.62f));
    Fog->SetVolumetricFog(true);
    Fog->SetVolumetricFogScatteringDistribution(.6f);

    // Real clouds give the clear coat and glass a sky with structure to reflect,
    // and the realtime sky capture feeds them into ambient light.
    auto* Clouds = CreateDefaultSubobject<UVolumetricCloudComponent>(TEXT("Clouds"));
    Clouds->SetupAttachment(RootComponent);
    Clouds->SetLayerBottomAltitude(2.2f);
    Clouds->SetLayerHeight(6.f);
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> CloudMaterial(
        TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst.m_SimpleVolumetricCloud_Inst"));
    if (CloudMaterial.Succeeded()) Clouds->SetMaterial(CloudMaterial.Object);
}

void ATourTrack::PostInitializeComponents()
{
    Super::PostInitializeComponents();
    using namespace TourCircuit;
    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    LandscapeMesh->SetMaterial(0,Surface);
    Guardrails->SetMaterial(0,Surface);

    const FLayout Course;
    FBatch Road, Rails, Trim, Windows;
    Pave(Course,Road,Rails,Trim);
    Venue(Trim,Windows);
    Road.Quad({-150000,150000,-5},{150000,150000,-5},{150000,-150000,-5},{-150000,-150000,-5},Turf);
    Scenery(Course,Road);
    Road.Publish(LandscapeMesh,false);
    Rails.Publish(Guardrails,true);
    Trim.Publish(LandscapeMesh,false,1);
    Windows.Publish(LandscapeMesh,false,2);
    LandscapeMesh->SetMaterial(1,Surface);
    LandscapeMesh->SetMaterial(2,Surface);
    if (auto* Finish=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Car.M_Car")))
    {
        for (int32 I : {1,2})
        {
            auto* MID=UMaterialInstanceDynamic::Create(Finish,this);
            MID->SetScalarParameterValue(TEXT("VertexTint"),1.f);
            MID->SetScalarParameterValue(TEXT("Roughness"),I==1 ? .58f : .15f);
            MID->SetScalarParameterValue(TEXT("Metallic"),I==1 ? .06f : .41f);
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
    TestTrue(TEXT("Grid heading"),Course.Along(0).Equals(FVector::ForwardVector));
    TestEqual(TEXT("Twelve bends"),Course.Bends.Num(),12);
    for (int32 I=0; I<Samples; ++I)
    {
        const double Step = (Points[I]-Points[(I+1)%Samples]).Size();
        if (FMath::Abs(Step-200.)>.15 || Points[I].Z!=0)
        {
            AddError(FString::Printf(TEXT("Unexpected sample spacing or height at %d"),I));
            return false;
        }
    }
    FBatch Road, Rails, Trim;
    Pave(Course,Road,Rails,Trim);
    // Each side uses one track-facing panel and one cap per interval.
    TestEqual(TEXT("Two complete barriers"),Rails.Points.Num(),Samples*2*2*4);
    for (int32 Side : {0,1})
        for (int32 I=0; I<Samples; ++I)
        {
            const int32 Here=(I*2+Side)*8;
            const int32 Next=(((I+1)%Samples)*2+Side)*8;
            const FVector End=Rails.Points[Here+1-Side];
            const FVector Start=Rails.Points[Next+Side];
            const FVector ToRoad=Course.At(I+1)-End;
            if (!End.Equals(Start) || ToRoad.Size2D()<=Edge || (ToRoad | Rails.Normals[Here])<=0)
            {
                AddError(FString::Printf(TEXT("Invalid guardrail joint on side %d at %d"),Side,I));
                return false;
            }
        }
    return true;
}
#endif
