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
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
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

    // Rotate the entire showroom rig (car, 70mm telephoto camera & studio lights) around
    // the pavilion center so the world's golden afternoon sun (+134 deg azimuth, 31 deg
    // elevation) rakes at a 48-degree sculptural cross-light angle across the car's hero
    // front-left 3/4 flank AND warmly sunlit-washes the pale limestone gallery colonnade
    // behind the car against a serene azure sky (zero harsh backlit silhouette!).
    constexpr double ShowroomRigYawDeg = 220.0;
    constexpr float ShowroomCarHeroYaw = float(6.0 + ShowroomRigYawDeg);

    FVector RotateShowroomOffset(const FVector& LocalOffset)
    {
        return FRotator(0.0, ShowroomRigYawDeg, 0.0).RotateVector(LocalOffset);
    }

    // Enable BOTH Channel 0 (daylight Sun & Sky) and Channel 1 (studio softbox RectLights)
    // on the showroom car and gallery so natural HDR daylight + precision automotive studio
    // light banks sculpt the car together while studio lights stay isolated from the track.
    void EnableShowroomLightingChannels(UPrimitiveComponent* Prim)
    {
        if (!Prim) return;
        Prim->LightingChannels.bChannel0 = true;
        Prim->LightingChannels.bChannel1 = true;
        Prim->LightingChannels.bChannel2 = false;
        Prim->MarkRenderStateDirty();
    }

    void ApplyShowroomChannelsToActor(AActor* Actor)
    {
        if (!Actor) return;
        TInlineComponentArray<UPrimitiveComponent*> Prims;
        Actor->GetComponents<UPrimitiveComponent>(Prims);
        for (UPrimitiveComponent* P : Prims) EnableShowroomLightingChannels(P);
        TArray<AActor*> Children;
        Actor->GetAttachedActors(Children, true, true);
        for (AActor* Child : Children)
        {
            if (!Child) continue;
            TInlineComponentArray<UPrimitiveComponent*> ChildPrims;
            Child->GetComponents<UPrimitiveComponent>(ChildPrims);
            for (UPrimitiveComponent* P : ChildPrims) EnableShowroomLightingChannels(P);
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

    ShowroomGalleryComp = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("ShowroomGallery"));
    ShowroomGalleryComp->SetupAttachment(Root);
    ShowroomGalleryComp->SetRelativeLocation(FVector(0, ShowroomOffsetY, 0));
    ShowroomGalleryComp->SetMobility(EComponentMobility::Movable);
    ShowroomGalleryComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ShowroomGalleryComp->SetGenerateOverlapEvents(false);
    ShowroomGalleryComp->SetCanEverAffectNavigation(false);
    EnableShowroomLightingChannels(ShowroomGalleryComp);

    auto MakeStudioLight = [this](const TCHAR* Name)
    {
        URectLightComponent* Light = CreateDefaultSubobject<URectLightComponent>(Name);
        Light->SetupAttachment(Root);
        Light->SetMobility(EComponentMobility::Movable);
        Light->SetIntensityUnits(ELightUnits::Candelas);
        Light->SetAttenuationRadius(2600.f);
        // Channel 1 only so studio fill/rim softboxes never spill onto the diorama or track.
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
    // Full sunlit GT7 Brand Central glass-atrium environment: real SkyAtmosphere,
    // Volumetric Clouds, 512px real-time SkyLight, and Lumen GI/Reflections so every
    // paint finish reflects luminous sky, clouds, gallery architecture & linear light banks.
    Capture->ShowFlags.SetAtmosphere(true);
    Capture->ShowFlags.SetFog(true);
    Capture->ShowFlags.SetVolumetricFog(false);
    Capture->ShowFlags.SetCloud(true);
    Capture->ShowFlags.SetSkyLighting(true);
    Capture->ShowFlags.SetLumenGlobalIllumination(true);
    Capture->ShowFlags.SetLumenReflections(true);
}

void ATourMenuStage::ConfigureStudioLights()
{
    const FVector Origin(0., ShowroomOffsetY, 0.);
    auto ToStage = [&Origin](const FVector& Offset)
    {
        return Origin + RotateShowroomOffset(Offset);
    };
    auto AimAt = [](USceneComponent* Comp, const FVector& Pos, const FVector& Target)
    {
        Comp->SetRelativeLocation(Pos);
        Comp->SetRelativeRotation(FRotationMatrix::MakeFromX(Target - Pos).Rotator());
    };
    const FVector CarMid(0., ShowroomOffsetY, 56.);

    // Layered cleanly on top of the glass-atrium natural daylight (Sun + SkyLight):
    // 1) Overhead linear studio softbox bank: paints crisp elongated GT7 light-bar
    //    highlights down the hood, roof, windscreen, and fenders.
    if (StudioOverhead)
    {
        StudioOverhead->SetRelativeLocation(FVector(0., ShowroomOffsetY, 475.));
        StudioOverhead->SetRelativeRotation(FRotator(-90.f, float(ShowroomRigYawDeg), 0.f));
        StudioOverhead->SetSourceWidth(780.f);
        StudioOverhead->SetSourceHeight(190.f);
        StudioOverhead->SetBarnDoorAngle(60.f);
        StudioOverhead->SetBarnDoorLength(36.f);
        StudioOverhead->SetLightColor(FLinearColor(1.0f, 0.99f, 0.97f));
        StudioOverhead->SetIntensity(36.f);
        StudioOverhead->SetSpecularScale(1.30f);
        StudioOverhead->SetCastShadows(false);
    }

    // 2) Front-left hero key softbox: models nose creases, splitter, headlamps, and cabin.
    if (StudioKey)
    {
        AimAt(StudioKey, ToStage(FVector(580., -510., 265.)), CarMid + RotateShowroomOffset(FVector(20., 0., 10.)));
        StudioKey->SetSourceWidth(440.f);
        StudioKey->SetSourceHeight(180.f);
        StudioKey->SetBarnDoorAngle(54.f);
        StudioKey->SetLightColor(FLinearColor(1.0f, 0.98f, 0.95f));
        StudioKey->SetIntensity(44.f);
        StudioKey->SetSpecularScale(1.05f);
        StudioKey->SetCastShadows(false);
    }

    // 3) Elevated rear-right sculpting rim strip: crisp specular edge highlight along
    //    roofline, rear wing, C-pillar, and haunches.
    if (StudioRim)
    {
        AimAt(StudioRim, ToStage(FVector(-410., 370., 390.)), CarMid + RotateShowroomOffset(FVector(-20., 0., 22.)));
        StudioRim->SetSourceWidth(560.f);
        StudioRim->SetSourceHeight(110.f);
        StudioRim->SetBarnDoorAngle(46.f);
        StudioRim->SetLightColor(FLinearColor(0.88f, 0.94f, 1.0f));
        StudioRim->SetIntensity(48.f);
        StudioRim->SetSpecularScale(1.30f);
        StudioRim->SetCastShadows(false);
    }

    // 4) Low wheel, caliper & carbon splitter fill: lifts dark forged rims, rotors,
    //    and yellow/red calipers out of wheel-arch shadow cleanly.
    if (StudioWheelFill)
    {
        AimAt(StudioWheelFill, ToStage(FVector(310., -540., 74.)), FVector(0., ShowroomOffsetY, 48.));
        StudioWheelFill->SetSourceWidth(520.f);
        StudioWheelFill->SetSourceHeight(95.f);
        StudioWheelFill->SetBarnDoorAngle(62.f);
        StudioWheelFill->SetLightColor(FLinearColor(0.96f, 0.98f, 1.0f));
        StudioWheelFill->SetIntensity(28.f);
        StudioWheelFill->SetSpecularScale(0.45f);
        StudioWheelFill->SetCastShadows(false);
    }

    // 5) Rear-left counter-rim for continuous rear-quarter definition.
    if (StudioCounterRim)
    {
        AimAt(StudioCounterRim, ToStage(FVector(-460., -410., 230.)), CarMid + RotateShowroomOffset(FVector(-110., 0., 16.)));
        StudioCounterRim->SetSourceWidth(480.f);
        StudioCounterRim->SetSourceHeight(150.f);
        StudioCounterRim->SetBarnDoorAngle(56.f);
        StudioCounterRim->SetLightColor(FLinearColor(0.90f, 0.94f, 1.0f));
        StudioCounterRim->SetIntensity(22.f);
        StudioCounterRim->SetSpecularScale(0.95f);
        StudioCounterRim->SetCastShadows(false);
    }

    // 6) Broad flank linear softbox scrim: draws a silky horizontal automotive highlight
    //    streak across curved metallic doors and fender haunches.
    if (StudioFlankBank)
    {
        AimAt(StudioFlankBank, ToStage(FVector(120., -650., 210.)), CarMid + RotateShowroomOffset(FVector(0., 0., 16.)));
        StudioFlankBank->SetSourceWidth(840.f);
        StudioFlankBank->SetSourceHeight(210.f);
        StudioFlankBank->SetBarnDoorAngle(72.f);
        StudioFlankBank->SetLightColor(FLinearColor(0.97f, 0.985f, 1.0f));
        StudioFlankBank->SetIntensity(20.f);
        StudioFlankBank->SetSpecularScale(1.45f);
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

    BuildShowroom();

    PreviewTarget = NewObject<UTextureRenderTarget2D>(this, TEXT("MenuShowroomRT"));
    PreviewTarget->RenderTargetFormat = RTF_RGBA8;
    PreviewTarget->ClearColor = FLinearColor(0.22f, 0.25f, 0.30f, 1.f);
    PreviewTarget->AddressX = TA_Clamp;
    PreviewTarget->AddressY = TA_Clamp;
    PreviewTarget->bAutoGenerateMips = false;
    PreviewTarget->InitAutoFormat(PreviewWidth, PreviewHeight);
    PreviewTarget->UpdateResourceImmediate(true);
    Capture->TextureTarget = PreviewTarget;
    FTourLookDev::ConfigureShowroomPostProcess(Capture->PostProcessSettings);
    Capture->PostProcessBlendWeight = 1.f;

    // Flagship 70mm telephoto front-left three-quarter automotive framing (sun-lit orientation).
    const FVector Origin(0., ShowroomOffsetY, 0.);
    const FVector CarTargetLocal = Origin + RotateShowroomOffset(FVector(10., 0., 56.));
    const FVector CamLocal = Origin + RotateShowroomOffset(FVector(785., -620., 134.));
    const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
    Capture->SetRelativeLocationAndRotation(CamLocal, Look);
    Capture->PostProcessSettings.DepthOfFieldFocalDistance = float(FVector::Dist(CamLocal, CarTargetLocal));
    PreviewLocation = GetActorLocation() + FVector(0, ShowroomOffsetY, 50.5);

    return true;
}

void ATourMenuStage::BuildShowroom()
{
    if (ShowroomGalleryComp)
    {
        if (UStaticMesh* GalleryMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Surface/SM_ShowroomGallery.SM_ShowroomGallery")))
        {
            ShowroomGalleryComp->SetStaticMesh(GalleryMesh);
            ShowroomGalleryComp->SetRelativeRotation(FRotator(0.f, float(ShowroomRigYawDeg), 0.f));
            EnableShowroomLightingChannels(ShowroomGalleryComp);
        }
    }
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
    // Classic 41-degree automotive front-left three-quarter hero pose (aligned with sun-lit rig).
    PreviewYaw = ShowroomCarHeroYaw;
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
    ApplyShowroomChannelsToActor(PreviewCar);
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
        const FVector Origin(0., ShowroomOffsetY, 0.);
        const FVector CarTargetLocal = Origin + RotateShowroomOffset(FVector(Loaded.BodyCentreCm * 0.25, 0., 56. * Scale));
        const FVector CamLocal = Origin + RotateShowroomOffset(FVector(785. * Scale, -620. * Scale, 134. * Scale));
        const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
        Capture->SetRelativeLocationAndRotation(CamLocal, Look);
        Capture->PostProcessSettings.DepthOfFieldFocalDistance = float(FVector::Dist(CamLocal, CarTargetLocal));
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
            PreviewYaw = ShowroomCarHeroYaw;
        PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
    }
    TickCamera(Dt);
    UpdatePulse();
    // Skip showroom render-target work when on the Circuit Select page.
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
