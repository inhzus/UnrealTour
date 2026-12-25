#include "TourMenuStage.h"
#include "TourMenuModel.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Rendering/TourLookDev.h"
#include "Components/DecalComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"

namespace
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

    // Precision GT7-grade automotive studio rig layered cleanly with raking afternoon sun:
    // Shadow-casting overhead & hero-key banks sculpt form and anchor the car to the dark
    // basalt floor without ever bleeding shadowless light into wheel arches or the GT3 cockpit.

    // 1) Primary overhead continuous softbox (CASTS SHADOWS): paints a silky linear
    //    highlight down the hood, roof, windscreen, and haunches while casting soft
    //    under-chassis grounding occlusion beneath the car.
    if (StudioOverhead)
    {
        StudioOverhead->SetRelativeLocation(FVector(0., ShowroomOffsetY, 455.));
        StudioOverhead->SetRelativeRotation(FRotator(-90.f, float(ShowroomRigYawDeg), 0.f));
        StudioOverhead->SetSourceWidth(740.f);
        StudioOverhead->SetSourceHeight(240.f);
        StudioOverhead->SetBarnDoorAngle(52.f);
        StudioOverhead->SetBarnDoorLength(40.f);
        StudioOverhead->SetLightColor(FLinearColor(0.99f, 0.99f, 1.0f));
        StudioOverhead->SetIntensity(24.f);
        StudioOverhead->SetSpecularScale(1.30f);
        StudioOverhead->SetCastShadows(true);
    }

    // 2) Elevated front-left sculpting fill/key (CASTS SHADOWS): lifts the cross-lit
    //    camera-facing flank, forged spokes, and brake calipers while preserving deep
    //    wheel-arch, splitter, and cabin shadow contrast.
    if (StudioKey)
    {
        AimAt(StudioKey, ToStage(FVector(560., -520., 250.)), CarMid + RotateShowroomOffset(FVector(20., 0., 4.)));
        StudioKey->SetSourceWidth(440.f);
        StudioKey->SetSourceHeight(200.f);
        StudioKey->SetBarnDoorAngle(52.f);
        StudioKey->SetLightColor(FLinearColor(0.985f, 0.99f, 1.0f));
        StudioKey->SetIntensity(22.f);
        StudioKey->SetSpecularScale(1.05f);
        StudioKey->SetCastShadows(true);
    }

    // 3) Elevated rear-right cool rim strip: crisp specular edge highlight separating
    //    the roofline, rear wing, C-pillar, and haunches cleanly from the gallery wall.
    if (StudioRim)
    {
        AimAt(StudioRim, ToStage(FVector(-430., 390., 385.)), CarMid + RotateShowroomOffset(FVector(-20., 0., 22.)));
        StudioRim->SetSourceWidth(540.f);
        StudioRim->SetSourceHeight(105.f);
        StudioRim->SetBarnDoorAngle(44.f);
        StudioRim->SetLightColor(FLinearColor(0.86f, 0.93f, 1.0f));
        StudioRim->SetIntensity(22.f);
        StudioRim->SetSpecularScale(1.55f);
        StudioRim->SetCastShadows(false);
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

    // 6) Subtle low-diffuse, high-specular flank ribbon: adds a clean horizontal reflection
    //    sheen across curved metallic doors without washing out shadows or dark paints.
    if (StudioFlankBank)
    {
        AimAt(StudioFlankBank, ToStage(FVector(160., -680., 195.)), CarMid + RotateShowroomOffset(FVector(0., 0., 14.)));
        StudioFlankBank->SetSourceWidth(760.f);
        StudioFlankBank->SetSourceHeight(150.f);
        StudioFlankBank->SetBarnDoorAngle(60.f);
        StudioFlankBank->SetLightColor(FLinearColor(0.95f, 0.975f, 1.0f));
        StudioFlankBank->SetIntensity(8.5f);
        StudioFlankBank->SetSpecularScale(1.85f);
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

bool ATourMenuStage::EnsureInitialized()
{
    if (bInitialized) return true;
    UWorld* World = GetWorld();
    if (!World) return false;
    bInitialized = true;
    BuildShowroom();

    // Plant tires flush on the Z=0 showroom floor (both SU7 & GT3 tire bottoms sit at Z_local=-50.0).
    PreviewLocation = GetActorLocation() + FVector(0, ShowroomOffsetY, 50.0);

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
    PreviewCar->SetShowroomHeroLOD(true);
    PreviewCar->FinishSpawning(SpawnTx);
    PreviewVehicleId = Vehicle.Id;
    const FTourWheelLayout& Layout = PreviewCar->Layout();
    for (int32 I = 0; I < 4; ++I)
        PreviewCar->SetWheelPose(I, I < 2 ? 16.f : 0.f, 0.f, Layout.Hub(I));
    PreviewCar->SetBrakeIntensity(0.20f);
    PreviewCar->PrestreamTextures(30.f, true);
    ApplyShowroomChannelsToActor(PreviewCar);
    if (UDecalComponent* Shadow = FTourLookDev::AttachCarGroundingShadow(PreviewCar))
    {
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * 0.5 - 3. * Stretch, 0., -50.));
    }
    {
        const auto& Loaded = PreviewCar->Vehicle();
        const double Scale = Loaded.CameraScale > 0. ? Loaded.CameraScale : 1.;
        const FVector Origin(0., ShowroomOffsetY, 0.);
        const FVector CarTargetLocal = Origin + RotateShowroomOffset(FVector(Loaded.BodyCentreCm * 0.25, 0., 56. * Scale));
        const FVector CamLocal = Origin + RotateShowroomOffset(FVector(785. * Scale, -620. * Scale, 134. * Scale));
        const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
        ShowroomView = FTransform(Look, GetActorLocation() + CamLocal);
        ShowroomFocalDistance = float(FVector::Dist(CamLocal, CarTargetLocal));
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
    View = State.MapView;

    const TourMenu::FTrackEntry& TrackEntry = TourMenu::GetTrack(State);
    if (BuiltTrackId != TrackEntry.Id || BuiltVariation != State.Variation)
    {
        TourMenu::FTrackVisualData Visual;
        if (TourMenu::BuildTrackVisualData(TrackEntry, Visual))
        {
            MapMesh = TourMenu::BuildTrackMapMesh(Visual);
            BuiltTrackId = TrackEntry.Id;
            BuiltVariation = State.Variation;
            ++RebuildCount;
            bCircuitCameraInit = false;
        }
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

void ATourMenuStage::Tick(float Dt)
{
    Super::Tick(Dt);
    if (!EnsureInitialized()) return;
    StageClock += Dt;
    const bool bSnap = GIsAutomationTesting || FParse::Param(FCommandLine::Get(), TEXT("TourMenuCapture"));
    if (PreviewCar && bShowroomVisible)
    {
        if (!bSnap)
            PreviewYaw = FMath::Fmod(PreviewYaw + Dt * 7.5f, 360.f);
        else
            PreviewYaw = ShowroomCarHeroYaw;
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
    switch (View)
    {
        case TourMenu::EMapView::TopDown:   return TEXT("HELICOPTER OVERVIEW  /  SILVERSTONE GP VENUE");
        case TourMenu::EMapView::Cinematic: return TEXT("TRACKSIDE SWEEP  /  MAGGOTTS & BECKETTS");
        default:                            return TEXT("HERO AERIAL  /  HAMILTON STRAIGHT & THE WING");
    }
}
