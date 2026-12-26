#include "TourMenuStage.h"
#include "TourMenuModel.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Rendering/TourLookDev.h"
#include "Components/DecalComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"

namespace TourMenuStageInternal
{
    // Rotate the entire showroom rig (car, telephoto camera & studio lights) around the
    // pavilion center so the world's afternoon sun (+134 deg azimuth, 31 deg elevation)
    // rakes at a dramatic 56-degree front-right 3/4 cross-light angle across the hood,
    // fender crowns, roof, and rear wing while sculpting the camera-facing left flank in
    // velvety mid-shadow and casting a crisp grounding shadow onto the foreground floor.
    constexpr double ShowroomRigYawDeg = 72.0;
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

    ShowroomGalleryComp = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("ShowroomGallery"));
    ShowroomGalleryComp->SetupAttachment(Root);
    ShowroomGalleryComp->SetRelativeLocation(FVector(0, ShowroomOffsetY, 0));
    ShowroomGalleryComp->SetMobility(EComponentMobility::Movable);
    ShowroomGalleryComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ShowroomGalleryComp->SetGenerateOverlapEvents(false);
    ShowroomGalleryComp->SetCanEverAffectNavigation(false);
    ShowroomGalleryComp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    TourMenuStageInternal::EnableShowroomLightingChannels(ShowroomGalleryComp);

    auto MakeStudioLight = [this](const TCHAR* Name)
    {
        URectLightComponent* Light = CreateDefaultSubobject<URectLightComponent>(Name);
        Light->SetupAttachment(Root);
        Light->SetMobility(EComponentMobility::Movable);
        Light->SetIntensityUnits(ELightUnits::Candelas);
        Light->SetAttenuationRadius(1800.f);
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
}

void ATourMenuStage::ConfigureStudioLights()
{
    const FVector Origin(0., ShowroomOffsetY, 0.);
    auto ToStage = [&Origin](const FVector& Offset)
    {
        return Origin + TourMenuStageInternal::RotateShowroomOffset(Offset);
    };
    auto AimAt = [](USceneComponent* Comp, const FVector& Pos, const FVector& Target)
    {
        Comp->SetRelativeLocation(Pos);
        Comp->SetRelativeRotation(FRotationMatrix::MakeFromX(Target - Pos).Rotator());
    };
    const FVector CarMid(0., ShowroomOffsetY, 56.);

    // Precision GT7-grade automotive studio rig layered cleanly with raking afternoon sun:
    // 1 shadow-casting overhead key softbox anchors the car to the basalt floor and protects
    // interior/wheel-arch shadow depth, while 2 non-shadow-casting wide fill/rim banks sculpt
    // continuous specular clearcoat highlights without redundant 4K local-light overlap.

    // 1) Primary overhead continuous softbox (SINGLE SHADOW-CASTING KEY): paints a silky
    //    linear highlight down the hood, roof, windscreen, and haunches while casting soft
    //    under-chassis grounding occlusion beneath the car.
    if (StudioOverhead)
    {
        StudioOverhead->SetRelativeLocation(FVector(0., ShowroomOffsetY, 455.));
        StudioOverhead->SetRelativeRotation(FRotator(-90.f, float(TourMenuStageInternal::ShowroomRigYawDeg), 0.f));
        StudioOverhead->SetAttenuationRadius(1000.f);
        StudioOverhead->SetSourceWidth(620.f);
        StudioOverhead->SetSourceHeight(200.f);
        StudioOverhead->SetBarnDoorAngle(52.f);
        StudioOverhead->SetBarnDoorLength(40.f);
        StudioOverhead->SetLightColor(FLinearColor(0.99f, 0.99f, 1.0f));
        StudioOverhead->SetIntensity(24.f);
        StudioOverhead->SetSpecularScale(1.30f);
        StudioOverhead->SetCastShadows(true);
        StudioOverhead->ShadowResolutionScale = 0.5f;
        StudioOverhead->SetCastVolumetricShadow(false);
    }

    // 2) Wide elevated front-left sculpting soft fill + flank ribbon (non-shadow-casting):
    //    lifts the cross-lit camera-facing flank, doors, forged spokes, and brake calipers
    //    with one continuous reflection ribbon while preserving deep wheel-arch & cabin contrast.
    if (StudioKey)
    {
        AimAt(StudioKey, ToStage(FVector(460., -580., 230.)), CarMid + TourMenuStageInternal::RotateShowroomOffset(FVector(15., 0., 8.)));
        StudioKey->SetAttenuationRadius(1150.f);
        StudioKey->SetSourceWidth(580.f);
        StudioKey->SetSourceHeight(180.f);
        StudioKey->SetBarnDoorAngle(54.f);
        StudioKey->SetLightColor(FLinearColor(0.98f, 0.988f, 1.0f));
        StudioKey->SetIntensity(17.5f);
        StudioKey->SetSpecularScale(1.55f);
        StudioKey->SetCastShadows(false);
        StudioKey->SetCastVolumetricShadow(false);
        StudioKey->bAffectTranslucentLighting = false;
    }

    // 3) Elevated rear-right cool rim strip (non-shadow-casting): crisp specular edge highlight
    //    separating the roofline, rear wing, C-pillar, and haunches cleanly from the gallery wall.
    if (StudioRim)
    {
        AimAt(StudioRim, ToStage(FVector(-430., 390., 385.)), CarMid + TourMenuStageInternal::RotateShowroomOffset(FVector(-20., 0., 22.)));
        StudioRim->SetAttenuationRadius(1150.f);
        StudioRim->SetSourceWidth(540.f);
        StudioRim->SetSourceHeight(105.f);
        StudioRim->SetBarnDoorAngle(44.f);
        StudioRim->SetLightColor(FLinearColor(0.86f, 0.93f, 1.0f));
        StudioRim->SetIntensity(22.f);
        StudioRim->SetSpecularScale(1.55f);
        StudioRim->SetIndirectLightingIntensity(0.f);
        StudioRim->SetCastShadows(false);
        StudioRim->SetCastVolumetricShadow(false);
        StudioRim->bAffectTranslucentLighting = false;
    }

    // 4) Disable shadowless low wheel flooder so vulcanized tire rubber and wheel-arch
    //    cavities retain rich deep contrast matching on-track Silverstone lighting.
    if (StudioWheelFill)
    {
        StudioWheelFill->SetIntensity(0.f);
        StudioWheelFill->SetVisibility(false);
        StudioWheelFill->SetCastShadows(false);
    }

    // 5) Disable shadowless rear-left counter-rim to prevent interior/rollcage bleed.
    if (StudioCounterRim)
    {
        StudioCounterRim->SetIntensity(0.f);
        StudioCounterRim->SetVisibility(false);
        StudioCounterRim->SetCastShadows(false);
    }

    // 6) Folded into wide StudioKey flank ribbon to eliminate redundant 4K LTC + HitLighting pass.
    if (StudioFlankBank)
    {
        StudioFlankBank->SetIntensity(0.f);
        StudioFlankBank->SetVisibility(false);
        StudioFlankBank->SetCastShadows(false);
        StudioFlankBank->SetCastVolumetricShadow(false);
        StudioFlankBank->bAffectTranslucentLighting = false;
    }
}

void ATourMenuStage::ApplyShowroomWorldCloudShadows(bool bEnableCloudShadows)
{
    UWorld* World = GetWorld();
    if (!World) return;
    for (TActorIterator<AActor> It(World); It; ++It)
    {
        AActor* Actor = *It;
        if (!Actor) continue;
        if (USkyLightComponent* SkyLight = Actor->FindComponentByClass<USkyLightComponent>())
        {
            const uint32 Target = bEnableCloudShadows ? 1u : 0u;
            if (SkyLight->bCloudAmbientOcclusion != Target)
            {
                SkyLight->bCloudAmbientOcclusion = Target;
                SkyLight->MarkRenderStateDirty();
            }
        }
        if (UDirectionalLightComponent* Sun = Actor->FindComponentByClass<UDirectionalLightComponent>())
        {
            const uint32 Target = bEnableCloudShadows ? 1u : 0u;
            if (Sun->bCastCloudShadows != Target)
            {
                Sun->bCastCloudShadows = Target;
                Sun->MarkRenderStateDirty();
            }
        }
    }
    bCloudShadowsDisabledForShowroom = !bEnableCloudShadows;
}

void ATourMenuStage::DestroyPreviewCarLodProxies()
{
    for (UStaticMeshComponent* Proxy : PreviewCarProxies)
    {
        if (IsValid(Proxy))
        {
            Proxy->DestroyComponent();
        }
    }
    PreviewCarProxies.Reset();
}

void ATourMenuStage::BuildPreviewCarLodProxies()
{
    DestroyPreviewCarLodProxies();
    if (!PreviewCar) return;

    TInlineComponentArray<UStaticMeshComponent*> SourceMeshes;
    PreviewCar->GetComponents<UStaticMeshComponent>(SourceMeshes);
    for (UStaticMeshComponent* Src : SourceMeshes)
    {
        if (!Src || !Src->IsVisible()) continue;
        UStaticMesh* Mesh = Src->GetStaticMesh();
        if (!Mesh || Mesh->GetNumLODs() <= 1) continue;

        // Keep 100% lossless LOD0 visual mesh in the main raster pass while delegating
        // shadow depths and HWRT/Lumen scene representation to a locked LOD1 sibling proxy.
        Src->bOverrideMinLOD = false;
        Src->SetForcedLodModel(1); // 1-based -> LOD0
        Src->SetCastShadow(false);
        Src->bCastDynamicShadow = false;
        Src->bCastHiddenShadow = false;
        Src->bVisibleInRayTracing = false;
        Src->bAffectDistanceFieldLighting = false;
        Src->bAffectDynamicIndirectLighting = false;
        Src->bAffectIndirectLightingWhileHidden = false;
        Src->bCastContactShadow = true;
        Src->MarkRenderStateDirty();

        const FName ProxyName = MakeUniqueObjectName(PreviewCar, UStaticMeshComponent::StaticClass(), TEXT("ShowroomLod1Proxy"));
        UStaticMeshComponent* Proxy = NewObject<UStaticMeshComponent>(PreviewCar, ProxyName);
        if (!Proxy) continue;

        Proxy->SetStaticMesh(Mesh);
        const int32 NumMats = Src->GetNumMaterials();
        for (int32 M = 0; M < NumMats; ++M)
        {
            if (UMaterialInterface* Mat = Src->GetMaterial(M))
            {
                Proxy->SetMaterial(M, Mat);
            }
        }
        Proxy->SetMobility(EComponentMobility::Movable);
        Proxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Proxy->SetGenerateOverlapEvents(false);
        Proxy->SetCanEverAffectNavigation(false);
        Proxy->bOverrideMinLOD = true;
        Proxy->MinLOD = 1;
        Proxy->SetForcedLodModel(2); // 1-based -> LOD1
        Proxy->bRenderInMainPass = true;
        Proxy->SetHiddenInGame(true, false);
        Proxy->SetVisibility(bShowroomVisible, false);
        Proxy->SetCastShadow(bShowroomVisible);
        Proxy->bCastDynamicShadow = true;
        Proxy->bCastHiddenShadow = bShowroomVisible;
        Proxy->bCastContactShadow = false;
        Proxy->bVisibleInRayTracing = bShowroomVisible;
        Proxy->bAffectDistanceFieldLighting = bShowroomVisible;
        Proxy->bAffectDynamicIndirectLighting = bShowroomVisible;
        Proxy->bAffectIndirectLightingWhileHidden = bShowroomVisible;
        TourMenuStageInternal::EnableShowroomLightingChannels(Proxy);
        Proxy->SetupAttachment(Src);
        Proxy->SetRelativeTransform(FTransform::Identity);
        Proxy->RegisterComponent();
        PreviewCarProxies.Add(Proxy);
    }
}

void ATourMenuStage::ApplyShowroomVisibility()
{
    if (ShowroomGalleryComp)
    {
        ShowroomGalleryComp->SetVisibility(bShowroomVisible, true);
        ShowroomGalleryComp->SetHiddenInGame(!bShowroomVisible, true);
        ShowroomGalleryComp->SetCastShadow(bShowroomVisible);
        ShowroomGalleryComp->bVisibleInRayTracing = bShowroomVisible;
        ShowroomGalleryComp->bAffectDistanceFieldLighting = bShowroomVisible;
        ShowroomGalleryComp->MarkRenderStateDirty();
    }

    if (PreviewCar)
    {
        PreviewCar->SetActorHiddenInGame(!bShowroomVisible);

        TSet<const USceneComponent*> ProxiedSources;
        for (const UStaticMeshComponent* Proxy : PreviewCarProxies)
        {
            if (IsValid(Proxy) && Proxy->GetAttachParent())
            {
                ProxiedSources.Add(Proxy->GetAttachParent());
            }
        }

        auto UpdateActorPrimitives = [&](AActor* Actor)
        {
            if (!Actor) return;
            TInlineComponentArray<UPrimitiveComponent*> Prims;
            Actor->GetComponents<UPrimitiveComponent>(Prims);
            for (UPrimitiveComponent* Prim : Prims)
            {
                if (!Prim) continue;
                if (UStaticMeshComponent* SM = Cast<UStaticMeshComponent>(Prim))
                {
                    if (PreviewCarProxies.Contains(SM))
                    {
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(true, false);
                        SM->SetCastShadow(bShowroomVisible);
                        SM->bCastHiddenShadow = bShowroomVisible;
                        SM->bVisibleInRayTracing = bShowroomVisible;
                        SM->bAffectDistanceFieldLighting = bShowroomVisible;
                        SM->bAffectDynamicIndirectLighting = bShowroomVisible;
                        SM->bAffectIndirectLightingWhileHidden = bShowroomVisible;
                        SM->MarkRenderStateDirty();
                        continue;
                    }
                    if (ProxiedSources.Contains(SM))
                    {
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(!bShowroomVisible, false);
                        SM->SetCastShadow(false);
                        SM->bCastHiddenShadow = false;
                        SM->bVisibleInRayTracing = false;
                        SM->bAffectDistanceFieldLighting = false;
                        SM->bAffectDynamicIndirectLighting = false;
                        SM->bAffectIndirectLightingWhileHidden = false;
                        SM->MarkRenderStateDirty();
                        continue;
                    }
                    if (SM->GetStaticMesh())
                    {
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(!bShowroomVisible, false);
                        SM->SetCastShadow(bShowroomVisible);
                        SM->bVisibleInRayTracing = bShowroomVisible;
                        SM->bAffectDistanceFieldLighting = bShowroomVisible;
                        SM->MarkRenderStateDirty();
                        continue;
                    }
                }
                Prim->SetVisibility(bShowroomVisible, false);
                Prim->SetHiddenInGame(!bShowroomVisible, false);
                Prim->MarkRenderStateDirty();
            }
            TInlineComponentArray<UDecalComponent*> Decals;
            Actor->GetComponents<UDecalComponent>(Decals);
            for (UDecalComponent* Decal : Decals)
            {
                if (!Decal) continue;
                Decal->SetVisibility(bShowroomVisible, false);
                Decal->SetHiddenInGame(!bShowroomVisible, false);
            }
        };

        UpdateActorPrimitives(PreviewCar);
        TArray<AActor*> AttachedChildren;
        PreviewCar->GetAttachedActors(AttachedChildren, true, true);
        for (AActor* Child : AttachedChildren)
        {
            if (!Child) continue;
            Child->SetActorHiddenInGame(!bShowroomVisible);
            UpdateActorPrimitives(Child);
        }
    }

    if (StudioOverhead)
    {
        StudioOverhead->SetVisibility(bShowroomVisible);
        StudioOverhead->SetCastShadows(bShowroomVisible);
    }
    for (URectLightComponent* FillLight : {StudioKey.Get(), StudioRim.Get()})
    {
        if (FillLight)
        {
            FillLight->SetVisibility(bShowroomVisible);
            FillLight->SetCastShadows(false);
        }
    }
    for (URectLightComponent* DisabledLight : {StudioWheelFill.Get(), StudioCounterRim.Get(), StudioFlankBank.Get()})
    {
        if (DisabledLight)
        {
            DisabledLight->SetVisibility(false);
            DisabledLight->SetCastShadows(false);
        }
    }

    // Eliminate leaked VolumetricCloudShadow / SkyLight CloudAO while inside the covered
    // Showroom (track hidden), and cleanly re-enable on CIRCUIT showcase & on-track driving.
    ApplyShowroomWorldCloudShadows(!bShowroomVisible);
}

void ATourMenuStage::SetShowroomVisible(bool bVisible)
{
    if (bShowroomVisibilityApplied && bShowroomVisible == bVisible)
    {
        return;
    }
    bShowroomVisible = bVisible;
    bShowroomVisibilityApplied = true;
    ApplyShowroomVisibility();
}

void ATourMenuStage::EndPlay(const EEndPlayReason::Type Reason)
{
    if (bCloudShadowsDisabledForShowroom)
    {
        ApplyShowroomWorldCloudShadows(true);
    }
    DestroyPreviewCarLodProxies();
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
    }
    Super::EndPlay(Reason);
}

bool ATourMenuStage::EnsureInitialized()
{
    if (bInitialized) return true;
    UWorld* World = GetWorld();
    if (!World) return false;
    bInitialized = true;
    BuildShowroom();

    // Plant tires flush on the Z=0 showroom floor (both SU7 & GT3 tire bottoms sit at Z_local=-50.0).
    PreviewLocation = GetActorLocation() + FVector(0, ShowroomOffsetY, 50.0);

    bShowroomVisibilityApplied = true;
    ApplyShowroomVisibility();

    return true;
}

void ATourMenuStage::BuildShowroom()
{
    if (ShowroomGalleryComp)
    {
        if (UStaticMesh* GalleryMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Surface/SM_ShowroomGallery.SM_ShowroomGallery")))
        {
            ShowroomGalleryComp->SetStaticMesh(GalleryMesh);
            ShowroomGalleryComp->SetRelativeRotation(FRotator(0.f, float(TourMenuStageInternal::ShowroomRigYawDeg), 0.f));
            TourMenuStageInternal::EnableShowroomLightingChannels(ShowroomGalleryComp);
        }
    }
}

void ATourMenuStage::EnsurePreviewCar(const TourMenu::FVehicleEntry& Vehicle)
{
    if (!GetWorld()) return;
    if (PreviewCar && PreviewVehicleId == Vehicle.Id) return;
    DestroyPreviewCarLodProxies();
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
        PreviewVehicleId.Reset();
    }
    const TourVehicleRegistry::FVehicleEntry* RegEntry = TourVehicleRegistry::Find(Vehicle.RegistryId);
    // Classic 41-degree automotive front-left three-quarter hero pose (aligned with sun-lit rig).
    PreviewYaw = TourMenuStageInternal::ShowroomCarHeroYaw;
    ManualOrbitHoldUntil = 0.;
    const FTransform SpawnTx(FRotator(0, PreviewYaw, 0), PreviewLocation);
    PreviewCar = GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SpawnTx,
        this, nullptr, ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (!PreviewCar) return;
    PreviewCar->SetRequestedVehicle(RegEntry);
    PreviewCar->SetShowroomHeroLOD(true);
    PreviewCar->FinishSpawning(SpawnTx);
    PreviewVehicleId = Vehicle.Id;
    const FTourWheelLayout& Layout = PreviewCar->Layout();
    for (int32 I = 0; I < 4; ++I)
        PreviewCar->SetWheelPose(I, I < 2 ? 16.f : 0.f, 0.f, Layout.Hub(I));
    PreviewCar->SetBrakeIntensity(ShowroomIdleBrakeIntensity);
    PreviewCar->PrestreamTextures(30.f, true);
    TourMenuStageInternal::ApplyShowroomChannelsToActor(PreviewCar);
    if (UDecalComponent* Shadow = FTourLookDev::AttachCarGroundingShadow(PreviewCar))
    {
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * 0.5 - 3. * Stretch, 0., -50.));
    }
    BuildPreviewCarLodProxies();
    ApplyShowroomVisibility();
    {
        const auto& Loaded = PreviewCar->Vehicle();
        const double Scale = Loaded.CameraScale > 0. ? Loaded.CameraScale : 1.;
        const FVector Origin(0., ShowroomOffsetY, 0.);
        const FVector CarTargetLocal = Origin + TourMenuStageInternal::RotateShowroomOffset(FVector(Loaded.BodyCentreCm * 0.25, 0., 56. * Scale));
        const FVector CamLocal = Origin + TourMenuStageInternal::RotateShowroomOffset(FVector(785. * Scale, -620. * Scale, 134. * Scale));
        const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
        ShowroomView = FTransform(Look, GetActorLocation() + CamLocal);
        // Disable Showroom CircleDOF at 4K for sharper car & gallery detail.
        ShowroomFocalDistance = 0.f;
    }
}

void ATourMenuStage::ApplyPaint(const TourMenu::FPaintVariant& Paint)
{
    if (PreviewCar)
        PreviewCar->SetPaintVariant(Paint.Color, Paint.Metallic, Paint.Roughness, Paint.Coat, Paint.CoatRoughness);
}

void ATourMenuStage::ApplyState(const TourMenu::FMenuState& State)
{
    if (!EnsureInitialized()) return;
    const bool bViewChanged = (View != State.MapView);
    View = State.MapView;

    const TourMenu::FTrackEntry& TrackEntry = TourMenu::GetTrack(State);
    const bool bCircuitChanged = (ActiveCircuitId != TrackEntry.CircuitId);
    ActiveCircuitId = TrackEntry.CircuitId;
    if (BuiltTrackId != TrackEntry.Id || BuiltVariation != State.Variation)
    {
        BuiltTrackId = TrackEntry.Id;
        BuiltVariation = State.Variation;
        ++RebuildCount;
        bCircuitCameraInit = false;
    }
    if (bCircuitChanged || bViewChanged || !bCircuitCameraInit)
    {
        bCircuitCameraInit = false;
        bCameraCutRequested = true;
        TickCamera(0.f);
    }

    const TourMenu::FVehicleEntry& Vehicle = TourMenu::GetVehicle(State);
    const TourMenu::FPaintVariant& Paint = TourMenu::GetPaint(State);
    EnsurePreviewCar(Vehicle);
    if (AppliedVehicle != State.Vehicle || AppliedPaint != State.Paint || AppliedPaintId != Paint.Id)
    {
        ApplyPaint(Paint);
        AppliedVehicle = State.Vehicle;
        AppliedPaint = State.Paint;
        AppliedPaintId = Paint.Id;
    }
}

void ATourMenuStage::TickCamera(float Dt)
{
    // Circuit Select live perspective hero camera driven by the active circuit descriptor.
    const int32 ViewIdx = TourMenu::WrapIndex(int32(View), int32(TourMenu::EMapView::Count));
    const TourTrackRegistry::FShowcaseCameraPreset& Cam =
        TourTrackRegistry::ById(ActiveCircuitId).ShowcaseCameras[ViewIdx];
    const double T = StageClock;
    const FVector Target = Cam.TargetCm;
    const double Az = FMath::DegreesToRadians(Cam.AzimuthBaseDeg + Cam.AzimuthSwingDeg * FMath::Sin(T * Cam.AzimuthFreqRadS));
    const double Alt = Cam.AltitudeCm + Cam.AltitudeSwingCm * FMath::Sin(T * Cam.AltitudeFreqRadS);
    const FVector TargetCircuitLoc = Target + FVector(FMath::Cos(Az) * Cam.DistanceCm, FMath::Sin(Az) * Cam.DistanceCm, Alt);
    const FVector Forward = (Target - TargetCircuitLoc).GetSafeNormal();
    const FVector Right = (FVector::UpVector ^ Forward).GetSafeNormal();
    const FVector FramedTarget = Target - Right * Cam.RightFrameBiasCm + FVector(0., 0., Cam.TargetZBiasCm);
    const FRotator TargetCircuitRot = FRotationMatrix::MakeFromX(FramedTarget - TargetCircuitLoc).Rotator();
    const float TargetCircuitFov = Cam.FovDeg;

    const bool bSnap = GIsAutomationTesting || FParse::Param(FCommandLine::Get(), TEXT("TourMenuCapture"));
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

void ATourMenuStage::AddShowroomYawOrbit(float NormalizedInput, float Dt)
{
    if (!PreviewCar || !bShowroomVisible || Dt <= 0.f || !FMath::IsFinite(NormalizedInput)) return;
    constexpr float Deadzone = 0.15f;
    const float AbsIn = FMath::Abs(NormalizedInput);
    if (AbsIn <= Deadzone) return;
    const float Scaled = FMath::Sign(NormalizedInput) * ((AbsIn - Deadzone) / (1.f - Deadzone));
    PreviewYaw = FMath::Fmod(PreviewYaw + Scaled * Dt * 115.f + 360.f, 360.f);
    ManualOrbitHoldUntil = StageClock + 1.25;
    PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
}

void ATourMenuStage::Tick(float Dt)
{
    Super::Tick(Dt);
    if (!EnsureInitialized()) return;
    StageClock += Dt;
    const bool bSnap = GIsAutomationTesting || FParse::Param(FCommandLine::Get(), TEXT("TourMenuCapture"));
    if (PreviewCar && bShowroomVisible)
    {
        if (!bSnap)
        {
            if (StageClock >= ManualOrbitHoldUntil)
                PreviewYaw = FMath::Fmod(PreviewYaw + Dt * 7.5f, 360.f);
        }
        else if (ManualOrbitHoldUntil <= 0.)
        {
            PreviewYaw = TourMenuStageInternal::ShowroomCarHeroYaw;
        }
        PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
    }
    TickCamera(Dt);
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
    const int32 ViewIdx = TourMenu::WrapIndex(int32(View), int32(TourMenu::EMapView::Count));
    const TCHAR* Caption = TourTrackRegistry::ById(ActiveCircuitId).ShowcaseCameras[ViewIdx].Caption;
    return (Caption && *Caption) ? FString(Caption) : FString();
}

bool ATourMenuStage::ConsumeCameraCutRequest()
{
    const bool bCut = bCameraCutRequested;
    bCameraCutRequested = false;
    return bCut;
}
