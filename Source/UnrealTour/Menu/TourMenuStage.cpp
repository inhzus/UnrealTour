#include "TourMenuStage.h"
#include "TourMenuModel.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Rendering/TourLookDev.h"
#include "ProceduralMeshComponent.h"
#include "Components/DecalComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Components/SceneComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "ContentStreaming.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Algo/BinarySearch.h"

namespace
{
    void UploadSection(UProceduralMeshComponent* Component, int32 Section, const TourMenu::FMeshSection& Mesh)
    {
        if (!Component || Mesh.Positions.IsEmpty() || Mesh.Indices.IsEmpty()) return;
        TArray<FColor> Colors;
        Colors.Reserve(Mesh.Colors.Num());
        for (const FLinearColor& C : Mesh.Colors) Colors.Add(C.ToFColor(false));
        Component->CreateMeshSection(Section, Mesh.Positions, Mesh.Indices, Mesh.Normals, Mesh.UVs, Colors,
            Mesh.Tangents, false);
    }

    // Disc with normalized [0..1] radial UV coordinates centered at (0.5, 0.5)
    // so M_ShowroomFloor smoothly fades reflections into infinite studio darkness.
    void AddStudioFloorDisc(TourMenu::FMeshSection& Mesh, double Radius, double CenterZ, int32 Rings, int32 Sides)
    {
        const FLinearColor White(1.f, 1.f, 1.f, 1.f);
        auto AddPt = [&](double X, double Y)
        {
            const int32 Idx = Mesh.Positions.Add(FVector(X, Y, CenterZ));
            Mesh.Normals.Add(FVector::UpVector);
            Mesh.Colors.Add(White);
            Mesh.UVs.Add(FVector2D(0.5 + X / (2. * Radius), 0.5 + Y / (2. * Radius)));
            Mesh.Tangents.Emplace(FVector(1., 0., 0.), false);
            return Idx;
        };
        const int32 Center = AddPt(0., 0.);
        TArray<TArray<int32>> RingIdx;
        RingIdx.SetNum(Rings);
        for (int32 R = 0; R < Rings; ++R)
        {
            const double Frac = double(R + 1) / Rings;
            const double Rad = Radius * (Frac * Frac * 0.65 + Frac * 0.35);
            RingIdx[R].Reserve(Sides);
            for (int32 S = 0; S < Sides; ++S)
            {
                const double A = 2. * UE_DOUBLE_PI * S / Sides;
                RingIdx[R].Add(AddPt(FMath::Cos(A) * Rad, FMath::Sin(A) * Rad));
            }
        }
        for (int32 S = 0; S < Sides; ++S)
            Mesh.TriFacing(Center, RingIdx[0][S], RingIdx[0][(S + 1) % Sides], FVector::UpVector);
        for (int32 R = 1; R < Rings; ++R)
        {
            for (int32 S = 0; S < Sides; ++S)
            {
                const int32 Next = (S + 1) % Sides;
                Mesh.QuadFacing(RingIdx[R - 1][S], RingIdx[R][S], RingIdx[R][Next], RingIdx[R - 1][Next], FVector::UpVector);
            }
        }
    }

    // Enclosed matte-black infinity cyclorama dome (walls + solid roof cap) with
    // azimuthal UV0.x in [0..1] and elevation UV0.y in [0..1] so M_ShowroomDome keeps
    // the background behind the car velvety black while wrapping soft studio reflection
    // cards behind the camera and overhead for metallic & clear-coat finishes.
    void AddStudioDome(TourMenu::FMeshSection& Mesh, double Radius, double ZLow, double ZHigh, int32 Sides)
    {
        const FLinearColor White(1.f, 1.f, 1.f, 1.f);
        auto AddDomeVert = [&](const FVector& Pos, const FVector& Normal, double U, double V)
        {
            const int32 Idx = Mesh.Positions.Add(Pos);
            Mesh.Normals.Add(Normal);
            Mesh.Colors.Add(White);
            Mesh.UVs.Add(FVector2D(U, V));
            Mesh.Tangents.Emplace(FVector(1., 0., 0.), false);
            return Idx;
        };
        constexpr int32 Rings = 10;
        TArray<TArray<int32>> Grid;
        Grid.SetNum(Rings + 1);
        for (int32 R = 0; R <= Rings; ++R)
        {
            const double V = double(R) / Rings;
            const double Z = FMath::Lerp(ZLow, ZHigh, V);
            Grid[R].Reserve(Sides + 1);
            for (int32 I = 0; I <= Sides; ++I)
            {
                const double U = double(I) / Sides;
                const double A = 2. * UE_DOUBLE_PI * U;
                const FVector Inward(-FMath::Cos(A), -FMath::Sin(A), 0.);
                Grid[R].Add(AddDomeVert(FVector(FMath::Cos(A) * Radius, FMath::Sin(A) * Radius, Z), Inward, U, V * 0.85));
            }
        }
        for (int32 R = 0; R < Rings; ++R)
        {
            for (int32 I = 0; I < Sides; ++I)
            {
                const double Am = 2. * UE_DOUBLE_PI * (I + 0.5) / Sides;
                const FVector Inward(-FMath::Cos(Am), -FMath::Sin(Am), 0.);
                Mesh.QuadFacing(Grid[R][I], Grid[R][I + 1], Grid[R + 1][I + 1], Grid[R + 1][I], Inward);
            }
        }
        // Solid roof cap at ZHigh (UV.y = 0.85..1.0)
        const int32 CapCenter = AddDomeVert(FVector(0., 0., ZHigh), -FVector::UpVector, 0.5, 1.0);
        for (int32 I = 0; I < Sides; ++I)
            Mesh.TriFacing(CapCenter, Grid[Rings][I], Grid[Rings][I + 1], -FVector::UpVector);
    }

    // Clean feathered studio softbox diffuser panel with UV0 in [0..1]^2.
    void AddSoftboxQuad(TourMenu::FMeshSection& Mesh, const FVector& Center, const FVector& RightAxis,
                        const FVector& UpAxis, double HalfW, double HalfH, const FVector& Normal)
    {
        const FLinearColor White(1.f, 1.f, 1.f, 1.f);
        auto AddCorner = [&](const FVector& Pos, double U, double V)
        {
            const int32 Idx = Mesh.Positions.Add(Pos);
            Mesh.Normals.Add(Normal);
            Mesh.Colors.Add(White);
            Mesh.UVs.Add(FVector2D(U, V));
            Mesh.Tangents.Emplace(RightAxis, false);
            return Idx;
        };
        const int32 A = AddCorner(Center - RightAxis * HalfW - UpAxis * HalfH, 0., 0.);
        const int32 B = AddCorner(Center + RightAxis * HalfW - UpAxis * HalfH, 1., 0.);
        const int32 C = AddCorner(Center + RightAxis * HalfW + UpAxis * HalfH, 1., 1.);
        const int32 D = AddCorner(Center - RightAxis * HalfW + UpAxis * HalfH, 0., 1.);
        Mesh.QuadFacing(A, B, C, D, Normal);
    }

    void SetStudioChannelOnly(UPrimitiveComponent* Prim)
    {
        if (!Prim) return;
        Prim->LightingChannels.bChannel0 = false;
        Prim->LightingChannels.bChannel1 = true;
        Prim->LightingChannels.bChannel2 = false;
        Prim->MarkRenderStateDirty();
    }

    void ApplyStudioChannelToActor(AActor* Actor)
    {
        if (!Actor) return;
        TInlineComponentArray<UPrimitiveComponent*> Prims;
        Actor->GetComponents<UPrimitiveComponent>(Prims);
        for (UPrimitiveComponent* P : Prims) SetStudioChannelOnly(P);
        TArray<AActor*> Children;
        Actor->GetAttachedActors(Children, true, true);
        for (AActor* Child : Children)
        {
            if (!Child) continue;
            TInlineComponentArray<UPrimitiveComponent*> ChildPrims;
            Child->GetComponents<UPrimitiveComponent>(ChildPrims);
            for (UPrimitiveComponent* P : ChildPrims) SetStudioChannelOnly(P);
        }
    }
}

ATourMenuStage::ATourMenuStage()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    SetRootComponent(Root);

    auto MakeProcMesh = [this](const TCHAR* Name)
    {
        UProceduralMeshComponent* Mesh = CreateDefaultSubobject<UProceduralMeshComponent>(Name);
        Mesh->SetupAttachment(Root);
        Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetGenerateOverlapEvents(false);
        Mesh->SetCanEverAffectNavigation(false);
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->bUseAsyncCooking = false;
        return Mesh;
    };
    MapComp = MakeProcMesh(TEXT("TrackRelief"));
    PulseComp = MakeProcMesh(TEXT("LapPulse"));
    ShowroomComp = MakeProcMesh(TEXT("Showroom"));
    ShowroomComp->SetRelativeLocation(FVector(0, ShowroomOffsetY, 0));
    SetStudioChannelOnly(ShowroomComp);

    SoftboxComp = MakeProcMesh(TEXT("ShowroomSoftboxes"));
    SoftboxComp->SetupAttachment(Root);
    SoftboxComp->SetRelativeLocation(FVector(0, ShowroomOffsetY, 0));
    SoftboxComp->SetCastShadow(false);
    SetStudioChannelOnly(SoftboxComp);

    auto MakeStudioLight = [this](const TCHAR* Name)
    {
        URectLightComponent* Light = CreateDefaultSubobject<URectLightComponent>(Name);
        Light->SetupAttachment(Root);
        Light->SetMobility(EComponentMobility::Movable);
        Light->SetIntensityUnits(ELightUnits::Candelas);
        Light->SetAttenuationRadius(2400.f);
        Light->LightingChannels.bChannel0 = false;
        Light->LightingChannels.bChannel1 = true;
        Light->LightingChannels.bChannel2 = false;
        return Light;
    };
    StudioOverhead = MakeStudioLight(TEXT("StudioOverheadBank"));
    StudioKey = MakeStudioLight(TEXT("StudioKeySoftbox"));
    StudioRim = MakeStudioLight(TEXT("StudioCoolRimStrip"));
    StudioWheelFill = MakeStudioLight(TEXT("StudioWheelFill"));
    StudioCounterRim = MakeStudioLight(TEXT("StudioCounterRim"));
    StudioFlankBank = MakeStudioLight(TEXT("StudioFlankBank"));
    ConfigureStudioLights();

    Capture = CreateDefaultSubobject<USceneCaptureComponent2D>(TEXT("ShowroomCapture"));
    Capture->SetupAttachment(Root);
    Capture->bCaptureEveryFrame = false;
    Capture->bCaptureOnMovement = false;
    Capture->bAlwaysPersistRenderingState = true;
    Capture->CaptureSource = ESceneCaptureSource::SCS_FinalColorLDR;
    Capture->FOVAngle = 30.f;
    // Isolate the showroom studio from outdoor sky/atmosphere/fog while enabling
    // full Lumen GI & reflections so paint clear-coat, glass, carbon, calipers, and
    // the seamless dark studio floor gleam with crisp automotive softbox reflections.
    Capture->ShowFlags.SetAtmosphere(false);
    Capture->ShowFlags.SetFog(false);
    Capture->ShowFlags.SetVolumetricFog(false);
    Capture->ShowFlags.SetCloud(false);
    Capture->ShowFlags.SetSkyLighting(false);
    Capture->ShowFlags.SetLumenGlobalIllumination(true);
    Capture->ShowFlags.SetLumenReflections(true);
}

void ATourMenuStage::ConfigureStudioLights()
{
    auto AimAt = [](USceneComponent* Comp, const FVector& Pos, const FVector& Target)
    {
        Comp->SetRelativeLocation(Pos);
        Comp->SetRelativeRotation(FRotationMatrix::MakeFromX(Target - Pos).Rotator());
    };
    const FVector CarMid(0., ShowroomOffsetY, 56.);

    // 1) Overhead primary automotive softbox bank: paints a crisp longitudinal
    //    highlight ribbon across roof, bonnet, glazing, and fender shoulders.
    if (StudioOverhead)
    {
        StudioOverhead->SetRelativeLocation(FVector(10., ShowroomOffsetY, 440.));
        StudioOverhead->SetRelativeRotation(FRotator(-90.f, 0.f, 0.f));
        StudioOverhead->SetSourceWidth(620.f);
        StudioOverhead->SetSourceHeight(140.f);
        StudioOverhead->SetBarnDoorAngle(52.f);
        StudioOverhead->SetBarnDoorLength(44.f);
        StudioOverhead->SetLightColor(FLinearColor(1.0f, 0.985f, 0.96f));
        StudioOverhead->SetIntensity(34.f);
        StudioOverhead->SetSpecularScale(0.75f);
        StudioOverhead->SetCastShadows(true);
        StudioOverhead->ShadowBias = 0.25f;
        StudioOverhead->ContactShadowLengthInWS = true;
        StudioOverhead->ContactShadowLength = 14.f;
    }

    // 2) Front-left hero key softbox: sculpts nose, front fenders, headlamps,
    //    doors, and brings clean definition to rims, discs, and calipers.
    if (StudioKey)
    {
        AimAt(StudioKey, FVector(560., ShowroomOffsetY - 490., 280.), CarMid + FVector(15., 0., 12.));
        StudioKey->SetSourceWidth(420.f);
        StudioKey->SetSourceHeight(180.f);
        StudioKey->SetBarnDoorAngle(50.f);
        StudioKey->SetLightColor(FLinearColor(1.0f, 0.975f, 0.935f));
        StudioKey->SetIntensity(50.f);
        StudioKey->SetSpecularScale(0.85f);
        StudioKey->SetCastShadows(true);
        StudioKey->ShadowBias = 0.30f;
    }

    // 3) Elevated rear-right sculpting cool rim strip: positioned high & steep so its
    //    floor reflection falls off-camera while carving a razor-sharp cool highlight
    //    along roofline, rear wing, C-pillar, and haunches against the dark void.
    if (StudioRim)
    {
        AimAt(StudioRim, FVector(-360., ShowroomOffsetY + 340., 430.), CarMid + FVector(-20., 0., 22.));
        StudioRim->SetSourceWidth(540.f);
        StudioRim->SetSourceHeight(95.f);
        StudioRim->SetBarnDoorAngle(40.f);
        StudioRim->SetBarnDoorLength(45.f);
        StudioRim->SetLightColor(FLinearColor(0.74f, 0.87f, 1.0f));
        StudioRim->SetIntensity(76.f);
        StudioRim->SetSpecularScale(0.95f);
        StudioRim->SetCastShadows(false);
    }

    // 4) Low-height wheel, caliper & lower aero kicker: lifts dark forged rims,
    //    carbon splitters, and brake hardware cleanly without floor hotspot glare.
    if (StudioWheelFill)
    {
        AimAt(StudioWheelFill, FVector(310., ShowroomOffsetY - 520., 76.), FVector(0., ShowroomOffsetY, 52.));
        StudioWheelFill->SetSourceWidth(480.f);
        StudioWheelFill->SetSourceHeight(90.f);
        StudioWheelFill->SetBarnDoorAngle(58.f);
        StudioWheelFill->SetLightColor(FLinearColor(0.95f, 0.97f, 1.0f));
        StudioWheelFill->SetIntensity(28.f);
        StudioWheelFill->SetSpecularScale(0.28f);
        StudioWheelFill->SetCastShadows(false);
    }

    // 5) Rear-left cool counter-rim: keeps rear wing endplates, C-pillar, diffuser,
    //    and rear flank sculptural throughout the turntable rotation.
    if (StudioCounterRim)
    {
        AimAt(StudioCounterRim, FVector(-460., ShowroomOffsetY - 410., 240.), CarMid + FVector(-110., 0., 18.));
        StudioCounterRim->SetSourceWidth(520.f);
        StudioCounterRim->SetSourceHeight(165.f);
        StudioCounterRim->SetBarnDoorAngle(56.f);
        StudioCounterRim->SetLightColor(FLinearColor(0.84f, 0.91f, 1.0f));
        StudioCounterRim->SetIntensity(44.f);
        StudioCounterRim->SetSpecularScale(1.15f);
        StudioCounterRim->SetCastShadows(false);
    }

    // 6) Broad analytical flank softbox scrim (evaluated directly on metallic PBR
    //    coachwork so high-metallic Space Silver & Obsidian Black pick up silky
    //    continuous automotive studio gradients along doors, haunches, and hood).
    if (StudioFlankBank)
    {
        AimAt(StudioFlankBank, FVector(120., ShowroomOffsetY - 640., 210.), CarMid + FVector(0., 0., 16.));
        StudioFlankBank->SetSourceWidth(840.f);
        StudioFlankBank->SetSourceHeight(260.f);
        StudioFlankBank->SetBarnDoorAngle(76.f);
        StudioFlankBank->SetLightColor(FLinearColor(0.91f, 0.95f, 1.0f));
        StudioFlankBank->SetIntensity(26.f);
        StudioFlankBank->SetSpecularScale(1.65f);
        StudioFlankBank->SetCastShadows(false);
    }
}

void ATourMenuStage::EndPlay(const EEndPlayReason::Type Reason)
{
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
    }
    Super::EndPlay(Reason);
}

UMaterialInstanceDynamic* ATourMenuStage::MakeCarMaterial(const FLinearColor& Color, float Roughness, float Metallic,
                                                          float Specular, float ClearCoat, float CoatRoughness, float Glow)
{
    UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Car.M_Car"));
    if (!Base) Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    if (!Base) return nullptr;
    UMaterialInstanceDynamic* Mid = UMaterialInstanceDynamic::Create(Base, this);
    Mid->SetVectorParameterValue(TEXT("Color"), Color);
    Mid->SetScalarParameterValue(TEXT("VertexTint"), 1.f);
    Mid->SetScalarParameterValue(TEXT("Roughness"), Roughness);
    Mid->SetScalarParameterValue(TEXT("Metallic"), Metallic);
    Mid->SetScalarParameterValue(TEXT("Specular"), Specular);
    Mid->SetScalarParameterValue(TEXT("ClearCoat"), ClearCoat);
    Mid->SetScalarParameterValue(TEXT("CoatRoughness"), CoatRoughness);
    Mid->SetScalarParameterValue(TEXT("Glow"), Glow);
    return Mid;
}

bool ATourMenuStage::EnsureInitialized()
{
    if (bInitialized) return true;
    UWorld* World = GetWorld();
    if (!World) return false;
    bInitialized = true;
    const FLinearColor White(1.f, 1.f, 1.f, 1.f);
    MatGround = MakeCarMaterial(White, 0.92f, 0.02f, 0.16f, 0.0f, 0.10f, 0.0f);
    MatRoad = MakeCarMaterial(White, 0.28f, 0.25f, 0.58f, 0.50f, 0.05f, 0.0f);
    MatKerbs = MakeCarMaterial(White, 0.34f, 0.05f, 0.48f, 0.30f, 0.07f, 0.22f);
    MatLines = MakeCarMaterial(White, 0.26f, 0.08f, 0.60f, 0.35f, 0.06f, 2.8f);
    MatAccents = MakeCarMaterial(White, 0.22f, 0.88f, 0.64f, 0.50f, 0.05f, 0.20f);
    MatPulse = MakeCarMaterial(White, 0.18f, 0.08f, 0.60f, 0.40f, 0.05f, 10.5f);

    if (UMaterialInterface* FloorBase = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_ShowroomFloor.M_ShowroomFloor")))
        MatShowroomFloor = UMaterialInstanceDynamic::Create(FloorBase, this);
    else
        MatShowroomFloor = MakeCarMaterial(White, 0.18f, 0.04f, 0.50f, 0.55f, 0.06f, 0.0f);

    if (UMaterialInterface* DomeBase = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_ShowroomDome.M_ShowroomDome")))
        MatShowroomDome = UMaterialInstanceDynamic::Create(DomeBase, this);
    else
        MatShowroomDome = MakeCarMaterial(White, 1.0f, 0.0f, 0.0f, 0.0f, 0.10f, 0.0f);

    if (UMaterialInterface* SoftBase = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_ShowroomSoftbox.M_ShowroomSoftbox")))
    {
        MatShowroomSoftbox = UMaterialInstanceDynamic::Create(SoftBase, this);
        MatShowroomSoftbox->SetVectorParameterValue(TEXT("SoftboxColor"), FLinearColor(1.0f, 0.985f, 0.96f, 1.f));
        MatShowroomSoftbox->SetScalarParameterValue(TEXT("Intensity"), 2.8f);
    }
    else
    {
        MatShowroomSoftbox = MakeCarMaterial(FLinearColor(1.f, 0.985f, 0.96f, 1.f), 0.4f, 0.f, 0.2f, 0.f, 0.1f, 8.f);
    }

    BuildShowroom();

    PreviewTarget = NewObject<UTextureRenderTarget2D>(this, TEXT("MenuShowroomRT"));
    PreviewTarget->RenderTargetFormat = RTF_RGBA8;
    PreviewTarget->ClearColor = FLinearColor(0.001f, 0.0012f, 0.002f, 1.f);
    PreviewTarget->bAutoGenerateMips = false;
    PreviewTarget->InitAutoFormat(PreviewWidth, PreviewHeight);
    PreviewTarget->UpdateResourceImmediate(true);
    Capture->TextureTarget = PreviewTarget;
    FTourLookDev::ConfigureShowroomPostProcess(Capture->PostProcessSettings);
    Capture->PostProcessBlendWeight = 1.f;

    // Flagship 70mm telephoto front-left three-quarter automotive framing.
    const FVector CarTargetLocal(10., ShowroomOffsetY, 54.);
    const FVector CamLocal(710., ShowroomOffsetY - 600., 146.);
    const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
    Capture->SetRelativeLocationAndRotation(CamLocal, Look);
    PreviewLocation = GetActorLocation() + FVector(0, ShowroomOffsetY, 50.5);

    return true;
}

void ATourMenuStage::BuildShowroom()
{
    ShowroomComp->ClearAllMeshSections();
    SoftboxComp->ClearAllMeshSections();

    TourMenu::FMeshSection Floor, Dome, Softboxes;
    // Seamless dark obsidian studio floor (fades smoothly to void with zero horizon line).
    AddStudioFloorDisc(Floor, 2400., 0., 18, 96);
    // Enclosed matte-black infinity dome that shields the studio from outdoor light.
    AddStudioDome(Dome, 2500., -20., 1350., 64);

    // Overhead studio softbox reflection panels positioned strictly ABOVE the 30-deg
    // telephoto camera frustum (high enough that floor specular stays dark & moody).
    AddSoftboxQuad(Softboxes, FVector(10., 0., 455.), FVector(1., 0., 0.), FVector(0., 1., 0.),
                   310., 85., -FVector::UpVector);
    // High far-side shoulder accent strip for crisp roofline/haunch contour.
    const FVector SideNorm = FVector(0., -0.50, -0.866).GetSafeNormal();
    const FVector SideUp = (FVector(1., 0., 0.) ^ SideNorm).GetSafeNormal();
    AddSoftboxQuad(Softboxes, FVector(-20., 310., 420.), FVector(1., 0., 0.), SideUp,
                   300., 38., SideNorm);

    UploadSection(ShowroomComp, 0, Floor);
    UploadSection(ShowroomComp, 1, Dome);
    ShowroomComp->SetMaterial(0, MatShowroomFloor);
    ShowroomComp->SetMaterial(1, MatShowroomDome);
    SetStudioChannelOnly(ShowroomComp);

    UploadSection(SoftboxComp, 0, Softboxes);
    SoftboxComp->SetMaterial(0, MatShowroomSoftbox);
    SoftboxComp->SetCastShadow(false);
    SetStudioChannelOnly(SoftboxComp);
}

void ATourMenuStage::UploadMap()
{
    MapComp->ClearAllMeshSections();
    UploadSection(MapComp, 0, MapMesh.Ground);
    UploadSection(MapComp, 1, MapMesh.Road);
    UploadSection(MapComp, 2, MapMesh.Kerbs);
    UploadSection(MapComp, 3, MapMesh.Lines);
    UploadSection(MapComp, 4, MapMesh.Accents);
    MapComp->SetMaterial(0, MatGround);
    MapComp->SetMaterial(1, MatRoad);
    MapComp->SetMaterial(2, MatKerbs);
    MapComp->SetMaterial(3, MatLines);
    MapComp->SetMaterial(4, MatAccents);
    PulseComp->ClearAllMeshSections();
    bPulseCreated = false;
}

void ATourMenuStage::EnsurePreviewCar(const TourMenu::FVehicleEntry& Vehicle)
{
    if (!GetWorld()) return;
    if (PreviewCar && PreviewVehicleId == Vehicle.Id) return;
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
        PreviewVehicleId.Reset();
    }
    const TourVehicleRegistry::FVehicleEntry* RegEntry = TourVehicleRegistry::Find(Vehicle.RegistryId);
    // Classic 41-degree automotive front-left three-quarter hero pose.
    PreviewYaw = 6.f;
    const FTransform SpawnTx(FRotator(0, PreviewYaw, 0), PreviewLocation);
    PreviewCar = GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SpawnTx,
        this, nullptr, ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (!PreviewCar) return;
    PreviewCar->SetRequestedVehicle(RegEntry);
    PreviewCar->FinishSpawning(SpawnTx);
    PreviewVehicleId = Vehicle.Id;
    const FTourWheelLayout& Layout = PreviewCar->Layout();
    for (int32 I = 0; I < 4; ++I)
        PreviewCar->SetWheelPose(I, I < 2 ? 16.f : 0.f, 0.f, Layout.Hub(I));
    PreviewCar->SetBrakeIntensity(0.20f);
    PreviewCar->PrestreamTextures(30.f, true);
    if (Capture && PreviewCar->IsGT3())
    {
        IStreamingManager::Get().AddViewInformation(Capture->GetComponentLocation(), PreviewWidth,
            PreviewWidth / FMath::Tan(FMath::DegreesToRadians(Capture->FOVAngle * .5f)),
            1.f, false, 0.f, PreviewCar, GetWorld());
        IStreamingManager::Get().StreamAllResources(0.4f);
    }
    ApplyStudioChannelToActor(PreviewCar);
    if (UDecalComponent* Shadow = FTourLookDev::AttachCarGroundingShadow(PreviewCar))
    {
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * 0.5 - 3. * Stretch, 0., -50.));
    }
    if (Capture)
    {
        const auto& Loaded = PreviewCar->Vehicle();
        const double Scale = Loaded.CameraScale > 0. ? Loaded.CameraScale : 1.;
        const FVector CarTargetLocal(Loaded.BodyCentreCm * 0.25, ShowroomOffsetY, 54. * Scale);
        const FVector CamLocal(785. * Scale, ShowroomOffsetY - 620. * Scale, 134. * Scale);
        const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
        Capture->SetRelativeLocationAndRotation(CamLocal, Look);
    }
    bForceCapture = true;
}

void ATourMenuStage::ApplyPaint(const TourMenu::FPaintVariant& Paint)
{
    if (PreviewCar)
        PreviewCar->SetPaintVariant(Paint.Color, Paint.Metallic, Paint.Roughness, Paint.Coat, Paint.CoatRoughness);
}

void ATourMenuStage::ApplyState(const TourMenu::FMenuState& State)
{
    if (!EnsureInitialized()) return;
    View = State.MapView;

    const TourMenu::FTrackEntry& TrackEntry = TourMenu::GetTrack(State);
    if (BuiltTrackId != TrackEntry.Id || BuiltVariation != State.Variation)
    {
        TourMenu::FTrackVisualData Visual;
        if (TourMenu::BuildTrackVisualData(TrackEntry, Visual))
        {
            MapMesh = TourMenu::BuildTrackMapMesh(Visual);
            UploadMap();
            BuiltTrackId = TrackEntry.Id;
            BuiltVariation = State.Variation;
            ++RebuildCount;
            bCameraInit = false;
        }
    }

    const TourMenu::FVehicleEntry& Vehicle = TourMenu::GetVehicle(State);
    const TourMenu::FPaintVariant& Paint = TourMenu::GetPaint(State);
    EnsurePreviewCar(Vehicle);
    if (AppliedVehicle != State.Vehicle || AppliedPaint != State.Paint || AppliedPaintId != Paint.Id)
    {
        ApplyPaint(Paint);
        bForceCapture = true;
        AppliedVehicle = State.Vehicle;
        AppliedPaint = State.Paint;
        AppliedPaintId = Paint.Id;
    }
}

void ATourMenuStage::TickCamera(float Dt)
{
    // Home architectural relief camera presets.
    float TargetPitch = -66.f, TargetYaw = 0.f, TargetZoom = 1.02f;
    switch (View)
    {
        case TourMenu::EMapView::TopDown:
            TargetPitch = -84.f;
            TargetYaw = 18.f * FMath::Sin(float(StageClock) * 0.16f);
            TargetZoom = 1.03f + 0.012f * FMath::Sin(float(StageClock) * 0.45f);
            break;
        case TourMenu::EMapView::Cinematic:
            TargetPitch = -53.f;
            TargetYaw = -34.f + 34.f * FMath::Sin(float(StageClock) * 0.20f);
            TargetZoom = 0.88f + 0.018f * FMath::Sin(float(StageClock) * 0.37f);
            break;
        default:
            TargetPitch = -66.f;
            TargetYaw = FMath::Fmod(float(StageClock) * 3.8f, 360.f);
            TargetZoom = 1.02f + 0.020f * FMath::Sin(float(StageClock) * 0.33f);
            break;
    }

    // Circuit Select live perspective hero camera over the real upgraded Silverstone venue.
    FVector TargetCircuitLoc;
    FRotator TargetCircuitRot;
    float TargetCircuitFov = 48.f;
    const double T = StageClock;
    switch (View)
    {
        case TourMenu::EMapView::TopDown:
        {
            // Elevated helicopter showcase over the entire Silverstone venue, filled
            // central infield, 3D woodlands, and rolling Northamptonshire horizon.
            const FVector Target(34000., 14000., 0.);
            const double Az = FMath::DegreesToRadians(-132. + 14. * FMath::Sin(T * 0.14));
            const double Dist = 104000.;
            const double Alt = 60000.;
            TargetCircuitLoc = Target + FVector(FMath::Cos(Az) * Dist, FMath::Sin(Az) * Dist, Alt);
            const FVector Forward = (Target - TargetCircuitLoc).GetSafeNormal();
            const FVector Right = (FVector::UpVector ^ Forward).GetSafeNormal();
            const FVector FramedTarget = Target - Right * 16500. + FVector(0., 0., -1500.);
            TargetCircuitRot = FRotationMatrix::MakeFromX(FramedTarget - TargetCircuitLoc).Rotator();
            TargetCircuitFov = 50.f;
            break;
        }
        case TourMenu::EMapView::Cinematic:
        {
            // Low-angle telephoto trackside sweep through Maggotts, Becketts, and Chapel
            // looking across the filled infield & Stowe grandstands toward wooded hills.
            const FVector Target(76000., 31500., 550.);
            const double Az = FMath::DegreesToRadians(32. + 22. * FMath::Sin(T * 0.18));
            const double Dist = 24500.;
            const double Alt = 4600. + 600. * FMath::Sin(T * 0.25);
            TargetCircuitLoc = Target + FVector(FMath::Cos(Az) * Dist, FMath::Sin(Az) * Dist, Alt);
            const FVector Forward = (Target - TargetCircuitLoc).GetSafeNormal();
            const FVector Right = (FVector::UpVector ^ Forward).GetSafeNormal();
            const FVector FramedTarget = Target - Right * 4400. + FVector(0., 0., 250.);
            TargetCircuitRot = FRotationMatrix::MakeFromX(FramedTarget - TargetCircuitLoc).Rotator();
            TargetCircuitFov = 42.f;
            break;
        }
        default: // Orbit: Hero Wing, Hamilton Straight & International Paddock showcase
        {
            const FVector Target(7500., -3500., 900.);
            const double Az = FMath::DegreesToRadians(-146. + 20. * FMath::Sin(T * 0.16));
            const double Dist = 29500.;
            const double Alt = 7800. + 800. * FMath::Sin(T * 0.22);
            TargetCircuitLoc = Target + FVector(FMath::Cos(Az) * Dist, FMath::Sin(Az) * Dist, Alt);
            const FVector Forward = (Target - TargetCircuitLoc).GetSafeNormal();
            const FVector Right = (FVector::UpVector ^ Forward).GetSafeNormal();
            const FVector FramedTarget = Target - Right * 5600. + FVector(0., 0., 400.);
            TargetCircuitRot = FRotationMatrix::MakeFromX(FramedTarget - TargetCircuitLoc).Rotator();
            TargetCircuitFov = 46.f;
            break;
        }
    }

    const bool bSnap = !bCameraInit || GIsAutomationTesting || FParse::Param(FCommandLine::Get(), TEXT("TourMenuCapture"));
    if (bSnap)
    {
        CurYaw = FRotator::NormalizeAxis(TargetYaw);
        CurPitch = TargetPitch;
        CurZoom = TargetZoom;
        bCameraInit = true;
    }
    else
    {
        const float Blend = 1.f - FMath::Exp(-Dt * 2.6f);
        CurPitch = FMath::Lerp(CurPitch, TargetPitch, Blend);
        CurZoom = FMath::Lerp(CurZoom, TargetZoom, Blend);
        const float Delta = FMath::FindDeltaAngleDegrees(CurYaw, TargetYaw);
        CurYaw = FRotator::NormalizeAxis(CurYaw + Delta * Blend);
    }

    if (!bCircuitCameraInit || bSnap)
    {
        CurCircuitLoc = TargetCircuitLoc;
        CurCircuitRot = TargetCircuitRot;
        CurCircuitFov = TargetCircuitFov;
        bCircuitCameraInit = true;
    }
    else
    {
        const float Blend = 1.f - FMath::Exp(-Dt * 3.0f);
        CurCircuitLoc = FMath::Lerp(CurCircuitLoc, TargetCircuitLoc, Blend);
        CurCircuitRot = FMath::RInterpTo(CurCircuitRot, TargetCircuitRot, Dt, 3.2f);
        CurCircuitFov = FMath::Lerp(CurCircuitFov, TargetCircuitFov, Blend);
    }
}

void ATourMenuStage::UpdatePulse()
{
    if (!PulseComp || !MatPulse || MapMesh.PulsePath.Num() < 3) return;
    constexpr int32 Quads = 28;
    constexpr int32 Stride = Quads + 1;
    TArray<FVector> Verts; Verts.SetNumUninitialized(Stride * 2);
    TArray<FVector> Normals; Normals.SetNumUninitialized(Stride * 2);
    TArray<FVector2D> UVs; UVs.SetNumUninitialized(Stride * 2);
    TArray<FColor> Colors; Colors.SetNumUninitialized(Stride * 2);
    TArray<FProcMeshTangent> Tangents; Tangents.SetNumUninitialized(Stride * 2);
    const TArray<float>& Arc = MapMesh.PulseArc;
    const float TotalArc = Arc.Last();
    if (TotalArc <= 0.f) return;
    const float Phase = FMath::Fmod(float(StageClock) * TotalArc / 16.f, TotalArc);
    const float Length = MapMesh.PulseLength;
    const int32 PathN = MapMesh.PulsePath.Num() - 1;
    for (int32 J = 0; J < Stride; ++J)
    {
        const float U = float(J) / Quads;
        const float A = FMath::Fmod(Phase + Length * U, TotalArc);
        int32 Seg = Algo::UpperBound(Arc, A) - 1;
        Seg = FMath::Clamp(Seg, 0, PathN - 1);
        const float Span = FMath::Max(1.e-4f, Arc[Seg + 1] - Arc[Seg]);
        const float T = FMath::Clamp((A - Arc[Seg]) / Span, 0.f, 1.f);
        const FVector P = FMath::Lerp(MapMesh.PulsePath[Seg], MapMesh.PulsePath[Seg + 1], double(T));
        const float BaseWidth = FMath::Lerp(MapMesh.PulseWidths[Seg], MapMesh.PulseWidths[Seg + 1], T);
        FVector Along = (MapMesh.PulsePath[Seg + 1] - MapMesh.PulsePath[Seg]).GetSafeNormal2D();
        if (Along.IsNearlyZero()) Along = FVector(1, 0, 0);
        const FVector Side(-Along.Y, Along.X, 0.);
        const float Envelope = FMath::Pow(FMath::Max(0.f, FMath::Sin(UE_DOUBLE_PI * U)), 0.55f);
        const float Brightness = FMath::Pow(FMath::Max(0.f, FMath::Sin(UE_DOUBLE_PI * U)), 1.2f);
        const FVector Center = P + FVector(0, 0, 1.4);
        const float HalfWidth = BaseWidth * Envelope;
        const FLinearColor Linear(1.0f * Brightness, 0.86f * Brightness, 0.55f * Brightness, 1.f);
        const FColor Color = Linear.ToFColor(false);
        for (int32 K = 0; K < 2; ++K)
        {
            const int32 Index = J * 2 + K;
            Verts[Index] = Center + Side * (K == 0 ? -HalfWidth : HalfWidth);
            Normals[Index] = FVector::UpVector;
            UVs[Index] = FVector2D(U, float(K));
            Colors[Index] = Color;
            Tangents[Index] = FProcMeshTangent(Along, false);
        }
    }
    if (!bPulseCreated)
    {
        PulseIndices.Reset();
        for (int32 J = 0; J < Quads; ++J)
        {
            const int32 A = J * 2, B = J * 2 + 1, C = (J + 1) * 2 + 1, D = (J + 1) * 2;
            PulseIndices.Append({A, B, C, A, C, D});
        }
        PulseComp->CreateMeshSection(0, Verts, PulseIndices, Normals, UVs, Colors, Tangents, false);
        PulseComp->SetMaterial(0, MatPulse);
        bPulseCreated = true;
    }
    else
    {
        PulseComp->UpdateMeshSection(0, Verts, Normals, UVs, Colors, Tangents);
    }
}

void ATourMenuStage::Tick(float Dt)
{
    Super::Tick(Dt);
    if (!EnsureInitialized()) return;
    StageClock += Dt;
    const bool bSnap = GIsAutomationTesting || FParse::Param(FCommandLine::Get(), TEXT("TourMenuCapture"));
    if (PreviewCar)
    {
        if (!bSnap)
            PreviewYaw = FMath::Fmod(PreviewYaw + Dt * 7.5f, 360.f);
        else
            PreviewYaw = 6.f;
        PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
    }
    TickCamera(Dt);
    UpdatePulse();
    // Skip showroom render-target work when on the Circuit Select page.
    // On Home/Vehicle, refresh at 30 Hz during smooth rotation or immediately on state change.
    if (Capture && PreviewTarget && bCaptureEnabled && (bShowroomVisible || bForceCapture))
    {
        if (PreviewCar && PreviewCar->IsGT3())
            IStreamingManager::Get().AddViewInformation(Capture->GetComponentLocation(), PreviewWidth,
                PreviewWidth / FMath::Tan(FMath::DegreesToRadians(Capture->FOVAngle * .5f)),
                1.f, false, 0.f, PreviewCar, GetWorld());
        if (bForceCapture || (CaptureFrame % 2) == 0)
        {
            Capture->CaptureScene();
            bForceCapture = false;
        }
    }
    ++CaptureFrame;
}

void ATourMenuStage::GetCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                                   float& OutOrthoWidth, float& OutNear, float& OutFar, bool bTrackPage) const
{
    const float Aspect = FMath::Max(0.5f, AspectRatio);
    OutRotation = FRotator(CurPitch, CurYaw + (bTrackPage ? 90.f : 0.f), 0.f);
    const FRotationMatrix Frame(OutRotation);
    const FVector Right = Frame.GetUnitAxis(EAxis::Y), Up = Frame.GetUnitAxis(EAxis::Z);
    FBox2D Bounds(ForceInit);
    for (const FVector& P : MapMesh.PulsePath)
        Bounds += FVector2D(P | Right, P | Up);
    if (!Bounds.bIsValid) Bounds = FBox2D(FVector2D(-900, -750), FVector2D(900, 750));
    const FVector2D Center = Bounds.GetCenter(), Size = Bounds.GetSize();
    const float LogicalW = FMath::Max(1600.f, 900.f * Aspect);
    const float Width = bTrackPage ? 1034.f : 660.f, Height = bTrackPage ? 470.f : 610.f;
    const float Zoom = FMath::Clamp(CurZoom, 0.86f, 1.06f);
    const double Units = FMath::Max(Size.X / Width, Size.Y / Height) * 1.29 / Zoom;
    OutOrthoWidth = LogicalW * Units;
    const FVector Target = GetActorLocation() + Right * (Center.X - (bTrackPage ? 223. : 0.) * Units)
        + Up * (Center.Y - (bTrackPage ? 53. : 0.) * Units);
    OutLocation = Target - OutRotation.Vector() * 3200.f;
    OutNear = 1.f;
    OutFar = 12000.f;
}

void ATourMenuStage::GetCircuitCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                                          float& OutFov) const
{
    OutLocation = CurCircuitLoc;
    OutRotation = CurCircuitRot;
    OutFov = CurCircuitFov;
}

FString ATourMenuStage::GetCircuitCameraCaption() const
{
    switch (View)
    {
        case TourMenu::EMapView::TopDown:   return TEXT("HELICOPTER OVERVIEW  /  SILVERSTONE GP VENUE");
        case TourMenu::EMapView::Cinematic: return TEXT("TRACKSIDE SWEEP  /  MAGGOTTS & BECKETTS");
        default:                            return TEXT("HERO AERIAL  /  HAMILTON STRAIGHT & THE WING");
    }
}
