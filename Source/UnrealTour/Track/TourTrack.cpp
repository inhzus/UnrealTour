#include "TourTrack.h"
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
#include "CircuitExchange.h"
#endif

#include "CircuitMesh.h"
#include "CircuitScenery.h"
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
    Sun->SetLightColor(FLinearColor(1.f,.94f,.855f));
    Sun->SetIntensity(12.5f);
    Sun->SetLightSourceAngle(.85f);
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
    Air->SetRayleighScatteringScale(.038f);
    Air->SetMieScatteringScale(.0052f);
    Air->SetAerialPespectiveViewDistanceScale(.85f);
    // Luminous HDR sky dome provides strong sky-to-scenery contrast in clear coat and glass reflections.
    Air->SetSkyLuminanceFactor(FLinearColor(1.65f,1.85f,2.25f));
    auto* Sky = CreateDefaultSubobject<USkyLightComponent>(TEXT("Ambient"));
    Sky->SetupAttachment(RootComponent);
    Sky->SetMobility(EComponentMobility::Movable);
    Sky->SetRealTimeCapture(true);
    Sky->SetIntensity(1.1f);
    Sky->SetLowerHemisphereColor(FLinearColor(.038f,.041f,.045f));
    Sky->bCloudAmbientOcclusion=true;
    auto* Fog = CreateDefaultSubobject<UExponentialHeightFogComponent>(TEXT("ValleyHaze"));
    Fog->SetupAttachment(RootComponent);
    Fog->SetFogDensity(.0085f);
    Fog->SetStartDistance(12000);
    Fog->SetFogInscatteringColor(FLinearColor(.38f,.54f,.76f));
    Fog->SetVolumetricFog(true);
    Fog->SetVolumetricFogScatteringDistribution(.6f);

    // Real clouds give the clear coat and glass a sky with structure to reflect,
    // and the realtime sky capture feeds them into ambient light.
    auto* Clouds = CreateDefaultSubobject<UVolumetricCloudComponent>(TEXT("Clouds"));
    Clouds->SetupAttachment(RootComponent);
    Clouds->SetLayerBottomAltitude(2.4f);
    Clouds->SetLayerHeight(6.5f);
    Clouds->SetbUsePerSampleAtmosphericLightTransmittance(true);
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> CloudMaterial(
        TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst.m_SimpleVolumetricCloud_Inst"));
    if (CloudMaterial.Succeeded()) Clouds->SetMaterial(CloudMaterial.Object);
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

    FBatch Road, Rails, Trim, Windows, Lights, Land, Fence, Verge;
    Pave(Course,Road,Rails,Trim,Verge,Fence);
    Venue(Trim,Windows,&Lights);
    FBatch Groves;
    Scenery(Course,Land,Groves);
    Alpine(Course,LandscapeMesh,Groves,Trim,Lights);
    Land.Publish(LandscapeMesh,false);
    if (auto* Highlands=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Highlands.M_Highlands")))
        LandscapeMesh->SetMaterial(0,Highlands);
    Road.Publish(LandscapeMesh,false,4);
    auto* Asphalt=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Circuit.M_Circuit"));
    LandscapeMesh->SetMaterial(4,Asphalt ? Asphalt : Surface);
    Verge.Publish(LandscapeMesh,false,6);
    auto* Grass=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Verge.M_Verge"));
    LandscapeMesh->SetMaterial(6,Grass ? Grass : Surface);
    if (auto* Mesh=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_DebrisFence.M_DebrisFence")))
    {
        Fence.Publish(LandscapeMesh,false,5);
        LandscapeMesh->SetMaterial(5,Mesh);
    }
    Rails.Publish(Guardrails,true);
    Trim.Publish(LandscapeMesh,false,1);
    Windows.Publish(LandscapeMesh,false,2);
    Lights.Publish(LandscapeMesh,false,7);
    LandscapeMesh->SetMaterial(1,Surface);
    LandscapeMesh->SetMaterial(2,Surface);
    LandscapeMesh->SetMaterial(7,Surface);
    if (auto* Foliage=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Grove.M_Grove")))
    {
        Groves.Publish(LandscapeMesh,false,3);
        LandscapeMesh->SetMaterial(3,Foliage);
    }
    if (auto* Finish=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Car.M_Car")))
    {
        for (int32 I : {1,2,7})
        {
            auto* MID=UMaterialInstanceDynamic::Create(Finish,this);
            MID->SetScalarParameterValue(TEXT("VertexTint"),1.f);
            MID->SetScalarParameterValue(TEXT("Roughness"),I==1 ? .52f : (I==2 ? .05f : .14f));
            MID->SetScalarParameterValue(TEXT("Metallic"),I==1 ? .08f : (I==2 ? .14f : .05f));
            MID->SetScalarParameterValue(TEXT("Specular"),I==1 ? .48f : (I==2 ? .68f : .40f));
            MID->SetScalarParameterValue(TEXT("ClearCoat"),I==1 ? .08f : (I==2 ? 1.f : 0.f));
            MID->SetScalarParameterValue(TEXT("CoatRoughness"),I==1 ? .18f : .03f);
            if (I==7) MID->SetScalarParameterValue(TEXT("Glow"),6.5f);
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
    FBatch Road, Rails, Trim, Land, Fence;
    Pave(Course,Road,Rails,Trim,Land,Fence);
    TestEqual(TEXT("Road texture coordinates"),Road.UVs.Num(),Road.Points.Num());
    TestEqual(TEXT("Racing line coordinates"),Road.UV1.Num(),Road.Points.Num());
    TestEqual(TEXT("Fence texture coordinates"),Fence.UVs.Num(),Fence.Points.Num());
    TestEqual(TEXT("Verge texture coordinates"),Land.UVs.Num(),Land.Points.Num());
    TestTrue(TEXT("Grid seam wraps after 3000 metres"),
        FMath::IsNearlyEqual(Road.UVs[Road.UVs.Num()-2].X,3000.));
    for (int32 K=0; K<Road.Points.Num(); ++K)
    {
        const FVector& N=Road.Normals[K];
        if (!N.IsNormalized() || N.Z<.90 || FMath::Abs(N | Road.Tangents[K].TangentX)>.001)
        {
            AddError(FString::Printf(TEXT("Bad road normal or tangent at %d"),K));
            return false;
        }
    }
    FBatch Terrain, Trees;
    Scenery(Course,Terrain,Trees);
    if (FParse::Param(FCommandLine::Get(),TEXT("ExportCircuit")))
    {
        FBatch Stands, Glazing;
        Venue(Stands,Glazing);
        TestTrue(TEXT("Export circuit geometry"), ExportCircuit({&Road,&Rails,&Trim,&Land,&Fence,&Stands,&Glazing,&Terrain,&Trees},Course.Line));
    }
    if (FParse::Param(FCommandLine::Get(),TEXT("ImportTower")))
        TestTrue(TEXT("Import race control from Blender"),ImportModel(TEXT("Tower.bin"),TEXT("ControlTower"),1450.));
    if (FParse::Param(FCommandLine::Get(),TEXT("ImportAirfield")))
        TestTrue(TEXT("Import airfield from Blender"),ImportModel(TEXT("Airfield.bin"),TEXT("Airfield"),61000.));
    if (!FParse::Param(FCommandLine::Get(),TEXT("ExportCircuit")))
    {
        const auto* Model=LoadObject<UCircuitModel>(nullptr,TEXT("/Game/Track/Airfield.Airfield"));
        if (!TestNotNull(TEXT("Blender airfield loaded"),Model)) return false;
        TestTrue(TEXT("Airfield mesh has opaque and glazed triangles"),Model->GlassStart>0 &&
            Model->GlassStart<Model->Positions.Num() && Model->GlassStart%3==0 && Model->Positions.Num()%3==0);
        TestEqual(TEXT("Airfield vertex colours"),Model->Colors.Num(),Model->Positions.Num());
        for (int32 K=0; K<Model->Positions.Num(); K+=3)
        {
            const FVector P(Model->Positions[K]);
            for (int32 I=0; I<Samples; I+=4)
                if (FVector::DistSquared2D(P,Points[I])<FMath::Square(1450.))
                {
                    AddError(FString::Printf(TEXT("Airfield obstruction near sample %d"),I));
                    return false;
                }
        }
    }
    TestEqual(TEXT("Terrain texture coordinates"),Terrain.UVs.Num(),Terrain.Points.Num());
    TestEqual(TEXT("Elevation and slope"),Terrain.UV1.Num(),Terrain.Points.Num());
    TestEqual(TEXT("Tree atlas coordinates"),Trees.UVs.Num(),Trees.Points.Num());
    for (int32 K=0; K<Terrain.Points.Num(); ++K)
    {
        const FVector& N=Terrain.Normals[K];
        if (!N.IsNormalized() || FMath::Abs(N | Terrain.Tangents[K].TangentX)>.001 ||
            (Terrain.Points[K].Z>2000 && N.Z<=0))
        {
            AddError(FString::Printf(TEXT("Bad terrain normal or tangent at %d"),K));
            return false;
        }
    }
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
            if (!End.Equals(Start) || ToRoad.Size2D()<=Edge || (ToRoad | Rails.Normals[Here])<=0 ||
                !Rails.Normals[Here+1-Side].Equals(Rails.Normals[Next+Side]))
            {
                AddError(FString::Printf(TEXT("Invalid guardrail joint on side %d at %d"),Side,I));
                return false;
            }
        }
    return true;
}
#endif
