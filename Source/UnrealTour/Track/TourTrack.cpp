#include "TourTrack.h"
#include "TourTrackCache.h"
#include "TourTrackFiaMarkings.h"
#include "TourTrackSceneryCommon.h"
#include "TourTrackWetness.h"
#include "../Rendering/TourLookDev.h"
#include "../Rendering/TourVramBudget.h"
#include "../Rendering/TourWeatherSubsystem.h"
#include "Async/Async.h"
#include "Engine/World.h"
#include "TimerManager.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/Pawn.h"
#include "Components/BoxComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/ConstructorHelpers.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#endif

#include "CircuitMesh.h"
#include "CircuitElevation.h"
#include "CircuitScenery.h"
#include "CircuitCollisions.h"
#include "CircuitVerge.h"
#include "CircuitWeathering.h"
#include "SpaCircuitBuilder.h"
#include "SpaScenery.h"
#include "SpaWeathering.h"
#include "SuzukaCircuitBuilder.h"
#include "SuzukaScenery.h"
#include "SuzukaWeathering.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaScenery.h"
#include "MonzaWeathering.h"
#include "TourStartGantryLights.h"
#include "Camera/PlayerCameraManager.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

namespace TourTrackPerf10
{
    // P1.0-C1: 1 cm disable distance locks static Nanite tiles & ISMs onto UE's 100% fixed-function
    // Nanite raster path (zero programmable WPO evaluation or WPO velocity writes) across all 4 circuits.
    constexpr int32 FixedFunctionNaniteWpoDisableDistanceCm = 1;

    // P1.0-C4 + Track 2.0-C Wave 1: Suzuka Hero Ferris Wheel rotation & distance/frustum update-throttling constants.
    // Real Suzuka Circuit Wheel rotates gracefully (~7 min/rev, 0.015 rad/s -> 0.375 m/s rim speed); combined with
    // thickened spokes and calmer WhiteSteel contrast, this eliminates 1-px bright-sky TSR shimmer while preserving
    // P1.0-C4's 400 m 15 Hz SceneCulling throttling unchanged.
    constexpr double FerrisOmegaRadPerSec = 0.015;                   // rad/s (~419 s/rev, authentic Ferris wheel speed)
    constexpr float FerrisMaxTickDeltaSec = 0.10f;                   // s, clamp hitch delta
    constexpr double FerrisRimRadiusCm = 2500.0;                     // cm (25.0 m wheel rim radius)
    constexpr int32 FerrisGondolaCount = 28;                         // 28 upright suspended cabins
    constexpr int32 FerrisAppearanceBucketCount = 5;                 // 5 ISM buckets (White/Silver/Crimson/Slate/Champagne)
    constexpr int32 FerrisMaxGondolasPerBucket = 12;                 // inline stack capacity (>= max 11 gondolas in bucket 0)
    constexpr int32 FerrisColorPatternLength = 10;
    constexpr int32 FerrisColorPattern[FerrisColorPatternLength] = { 0, 1, 0, 2, 0, 1, 3, 0, 4, 1 };

    // Track 3.2A: Consistent VRAM-tier GroundMask resolution query (eliminates hardcoded TexSize == 2048 checks).
    int32 ResolveActiveGroundMaskTargetResolution()
    {
        return TourVramBudget::ResolveGroundMaskMaxResolution(TourVramBudget::GetActiveProfile().ResolvedTier);
    }

    bool IsCachedGroundMaskResolutionCompatible(const TourTrackCache::FCachedGroundMaskBundle& Bundle)
    {
        const int32 TargetRes = ResolveActiveGroundMaskTargetResolution();
        return Bundle.TexSize >= TargetRes
            && Bundle.TexSize > 0
            && Bundle.TexPixels.Num() == Bundle.TexSize * Bundle.TexSize;
    }

    int32 InferSquarePixelDim(const TArray<FColor>& Pixels)
    {
        const int32 Dim = FMath::RoundToInt(FMath::Sqrt(double(Pixels.Num())));
        return (Dim > 0 && Dim * Dim == Pixels.Num()) ? Dim : 0;
    }

    // Track 3.2A: Publish batched zero-collision FIA painted tarmac markings (M_TrackFiaMarkings + TrackWetnessField UV2).
    void PublishFiaTarmacMarkingsComponent(
        AActor& Owner,
        USceneComponent* Parent,
        const TCHAR* ComponentName,
        const TourCircuit::FTourCircuitSurvey& Survey,
        TourCircuit::FBatch& MarkingsBatch,
        UTexture2D* WetnessFieldTexture)
    {
        if (!Parent || MarkingsBatch.Indices.IsEmpty()) return;
        TourWetness::PopulateBatchFrenetUV2(Survey, MarkingsBatch);
        auto* Comp = NewObject<UProceduralMeshComponent>(&Owner, ComponentName);
        Comp->SetMobility(EComponentMobility::Static);
        Comp->SetupAttachment(Parent);
        Comp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Comp->SetGenerateOverlapEvents(false);
        Comp->SetCanEverAffectNavigation(false);
        Comp->SetCastShadow(false);
        Comp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        Comp->bVisibleInRayTracing = false;
        Comp->bAffectDistanceFieldLighting = false;
        Comp->SetCachedMaxDrawDistance(110000.0f);
        MarkingsBatch.Publish(Comp, false, 0);
        if (auto* BaseMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackFiaMarkings.M_TrackFiaMarkings")))
        {
            if (WetnessFieldTexture)
            {
                auto* MID = UMaterialInstanceDynamic::Create(BaseMat, &Owner);
                MID->SetTextureParameterValue(TEXT("TrackWetnessField"), WetnessFieldTexture);
                Comp->SetMaterial(0, MID);
            }
            else
            {
                Comp->SetMaterial(0, BaseMat);
            }
        }
        Comp->RegisterComponent();
        UE_LOG(LogTemp, Display, TEXT("TOUR %s built: tris=%d"), ComponentName, MarkingsBatch.Indices.Num() / 3);
    }
    // Perf 2.4 (Item 621): 30 Hz near-range Suzuka Ferris Wheel cadence (<= 400 m).
    // At FerrisOmegaRadPerSec = 0.015 rad/s on 25 m radius (0.375 m/s rim speed), a 30 Hz step moves
    // each gondola 1.25 cm (0.0286 deg), which is < 0.1-0.3 px at 100-400 m on 4K -> zero visual hitching
    // while cutting Suzuka's SceneCulling/NumUpdatedInstances churn by ~55-78% at 65-144 FPS.
    constexpr double FerrisNearUpdateIntervalSec = 1.0 / 30.0;       // s (30 Hz within 400 m)
    constexpr double FerrisFullRateMaxDistCm = 40000.0;              // <= 400 m: 30 Hz near cadence
    constexpr double FerrisThrottledMaxDistCm = 90000.0;             // 400..900 m: 15 Hz throttled update; >900 m paused
    constexpr double FerrisThrottledUpdateIntervalSec = 1.0 / 15.0;  // s (15 Hz beyond 400 m)
    constexpr double FerrisFrustumCullMinDistCm = 10000.0;           // 100 m minimum distance before behind-camera pause
    constexpr double FerrisBehindCameraDotThreshold = -0.25;         // cos(104.5 deg): generous margin for wide FOV + 25 m wheel radius

    struct FFerrisThrottleState
    {
        double AccumTimeSinceUpdateSec = 0.0;
        bool bWasPaused = false;
        bool bHasUpdatedOnce = false;
    };

    TMap<const ATourTrack*, FFerrisThrottleState>& FerrisThrottleStates()
    {
        static TMap<const ATourTrack*, FFerrisThrottleState> Map;
        return Map;
    }

    void ApplyFixedFunctionNaniteWpoToTrackComponents(ATourTrack* Track)
    {
        if (!Track) return;
        TInlineComponentArray<UStaticMeshComponent*> StaticMeshComps;
        Track->GetComponents<UStaticMeshComponent>(StaticMeshComps);
        for (UStaticMeshComponent* Comp : StaticMeshComps)
        {
            if (!Comp) continue;
            Comp->bEvaluateWorldPositionOffset = false;
            Comp->bWorldPositionOffsetWritesVelocity = false;
            Comp->bEvaluateWorldPositionOffsetInRayTracing = false;
            Comp->WorldPositionOffsetDisableDistance = FixedFunctionNaniteWpoDisableDistanceCm;
            Comp->UpdateInitialEvaluateWorldPositionOffset();
            Comp->MarkRenderStateDirty();
        }
    }
} // namespace TourTrackPerf10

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
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bStartWithTickEnabled = false;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Origin"));
    RootComponent->SetMobility(EComponentMobility::Static);

    // The continuous field sits underneath the paved strips and venue layers.
    // On 3D elevated circuits, Section 5 TerrainCollision owns off-track driving
    // collision; keep Ground as a deep safety net below the lowest basin (or exact
    // flat surface in -TourStraight mode).
    Ground = CreateDefaultSubobject<UBoxComponent>(TEXT("ContactSurface"));
    Ground->SetupAttachment(RootComponent);
    Ground->SetMobility(EComponentMobility::Static);
    Ground->InitBoxExtent(FVector(201600,160000,100));
    Ground->SetRelativeLocation(FVector(48000,0,-5000.));
    if (FParse::Param(FCommandLine::Get(),TEXT("TourStraight")))
    {
        Ground->InitBoxExtent(FVector(510000.,2000.,100.));
        Ground->SetRelativeLocation(FVector(490000.,TourCircuit::GridY,-100.));
    }
    Ground->SetCollisionProfileName(TEXT("BlockAll"));
    Ground->SetGenerateOverlapEvents(false);

    LandscapeMesh = CreateDefaultSubobject<UTourBarrierMesh>(TEXT("Circuit"));
    LandscapeMesh->SetupAttachment(RootComponent);
    LandscapeMesh->SetMobility(EComponentMobility::Static);
    LandscapeMesh->SetCollisionProfileName(TEXT("BlockAll"));
    LandscapeMesh->SetGenerateOverlapEvents(false);
    LandscapeMesh->bUseComplexAsSimpleCollision=true;
    LandscapeMesh->bUseAsyncCooking=false;
    // Flat road, runoff, verge terrain and infield paving do not need to cast
    // shadows; excluding them eliminates VSM non-Nanite queue bloat.
    LandscapeMesh->SetCastShadow(false);

    VenueStructures = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("VenueStructures"));
    VenueStructures->SetupAttachment(RootComponent);
    VenueStructures->SetMobility(EComponentMobility::Static);
    VenueStructures->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    VenueStructures->SetGenerateOverlapEvents(false);
    VenueStructures->SetCanEverAffectNavigation(false);
    VenueStructures->bUseAsyncCooking = false;
    VenueStructures->SetCastShadow(true);
    VenueStructures->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;

    Guardrails = CreateDefaultSubobject<UTourBarrierMesh>(TEXT("Armco"));
    Guardrails->SetupAttachment(RootComponent);
    Guardrails->SetMobility(EComponentMobility::Static);
    Guardrails->SetCollisionProfileName(TEXT("BlockAll"));
    Guardrails->SetGenerateOverlapEvents(false);
    Guardrails->bUseComplexAsSimpleCollision = true;
    Guardrails->bUseAsyncCooking = false;
    Guardrails->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    Guardrails->ComponentTags.Add(TourTrackCollision::TagBarrier);

    TyreBarriers = CreateDefaultSubobject<UTourBarrierMesh>(TEXT("TyreBarriers"));
    TyreBarriers->SetupAttachment(RootComponent);
    TyreBarriers->SetMobility(EComponentMobility::Static);
    TyreBarriers->SetCollisionProfileName(TEXT("BlockAll"));
    TyreBarriers->SetGenerateOverlapEvents(false);
    TyreBarriers->bUseComplexAsSimpleCollision = true;
    TyreBarriers->bUseAsyncCooking = false;
    TyreBarriers->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    TyreBarriers->ComponentTags.Add(TourTrackCollision::TagBarrier);
    TyreBarriers->ComponentTags.Add(TourTrackCollision::TagTyreBarrier);

    TyreStackCollision = CreateDefaultSubobject<UTourBarrierMesh>(TEXT("TyreStackCollision"));
    TyreStackCollision->SetupAttachment(RootComponent);
    TyreStackCollision->SetMobility(EComponentMobility::Static);
    TyreStackCollision->SetCollisionProfileName(TEXT("BlockAll"));
    TyreStackCollision->SetGenerateOverlapEvents(false);
    TyreStackCollision->SetVisibility(false);
    TyreStackCollision->SetHiddenInGame(true);
    TyreStackCollision->SetCastShadow(false);
    TyreStackCollision->bUseComplexAsSimpleCollision = true;
    TyreStackCollision->bUseAsyncCooking = false;
    TyreStackCollision->ComponentTags.Add(TourTrackCollision::TagBarrier);
    TyreStackCollision->ComponentTags.Add(TourTrackCollision::TagTyreBarrier);

    TrackStructures = CreateDefaultSubobject<UTourBarrierMesh>(TEXT("TrackStructures"));
    TrackStructures->SetupAttachment(RootComponent);
    TrackStructures->SetMobility(EComponentMobility::Static);
    TrackStructures->SetCollisionProfileName(TEXT("BlockAll"));
    TrackStructures->SetGenerateOverlapEvents(false);
    TrackStructures->SetVisibility(false);
    TrackStructures->SetHiddenInGame(true);
    TrackStructures->SetCastShadow(false);
    TrackStructures->bUseComplexAsSimpleCollision = true;
    TrackStructures->bUseAsyncCooking = false;
    TrackStructures->ComponentTags.Add(TourTrackCollision::TagBarrier);
    TrackStructures->ComponentTags.Add(TourTrackCollision::TagConcreteBarrier);

    StartGantryLights = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("StartGantryLights"));
    StartGantryLights->SetupAttachment(RootComponent);
    StartGantryLights->SetMobility(EComponentMobility::Static);
    StartGantryLights->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    StartGantryLights->SetGenerateOverlapEvents(false);
    StartGantryLights->SetCanEverAffectNavigation(false);
    StartGantryLights->bUseAsyncCooking = false;
    StartGantryLights->SetCastShadow(true);
    StartGantryLights->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;

    SunLight = CreateDefaultSubobject<UDirectionalLightComponent>(TEXT("AfternoonSun"));
    SunLight->SetupAttachment(RootComponent);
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

    // P0-2B Tier 2: Lightweight IsSky upper-hemisphere Cirrus dome (0 MB RT pool, ~0.04 ms 4K GPU)
    // so VolumetricCloud stays in a compact 2.6 km cumulus slab instead of stretching across 7.6 km.
    SkyCirrusDome = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("SkyCirrusDome"));
    SkyCirrusDome->SetupAttachment(RootComponent);
    SkyCirrusDome->SetMobility(EComponentMobility::Static);
    SkyCirrusDome->SetRelativeScale3D(FVector(5000.0));
    SkyCirrusDome->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SkyCirrusDome->SetGenerateOverlapEvents(false);
    SkyCirrusDome->SetCanEverAffectNavigation(false);
    SkyCirrusDome->SetCastShadow(false);
    SkyCirrusDome->bCastDynamicShadow = false;
    SkyCirrusDome->bCastStaticShadow = false;
    SkyCirrusDome->bVisibleInRayTracing = false;
    SkyCirrusDome->bAffectDistanceFieldLighting = false;
    SkyCirrusDome->bAffectDynamicIndirectLighting = false;
    SkyCirrusDome->SetReceivesDecals(false);
    SkyCirrusDome->ComponentTags.Add(FName(TEXT("TourSkyCirrusDome")));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> SkySphereMesh(
        TEXT("/Engine/EngineSky/SM_SkySphere.SM_SkySphere"));
    if (SkySphereMesh.Succeeded())
    {
        SkyCirrusDome->SetStaticMesh(SkySphereMesh.Object);
    }
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> CirrusSkyMat(
        TEXT("/Game/Rendering/Clouds/M_TourSkyCirrus.M_TourSkyCirrus"));
    if (CirrusSkyMat.Succeeded())
    {
        SkyCirrusDome->SetMaterial(0, CirrusSkyMat.Object);
    }

    FTourLookDev::ConfigureWorldAtmosphere(GetWorld(), {SunLight, Air, Sky, Fog, Clouds});
}

ATourTrack::~ATourTrack()
{
    TourTrackPerf10::FerrisThrottleStates().Remove(this);
}

TSharedPtr<const TourWetness::FTourWetnessSnapshot> ATourTrack::GetWetnessSnapshot() const
{
    return WetnessSim ? WetnessSim->GetSnapshot() : nullptr;
}

TSharedPtr<const TourWetness::FTrackDrainageStaticField> ATourTrack::GetStaticDrainageField() const
{
    return WetnessSim ? WetnessSim->GetStaticField() : nullptr;
}

void ATourTrack::StepWetnessSim(
    float DeltaSeconds,
    const TourWetness::FWeatherEnvState& Env,
    TArrayView<const TourWetness::FWheelTrackPass> WheelPasses)
{
    if (WetnessSim)
    {
        WetnessSim->Tick(DeltaSeconds, Env, WheelPasses);
    }
}

void ATourTrack::ResetWetnessSim()
{
    if (WetnessSim)
    {
        WetnessSim->ResetToDry();
    }
}

void ATourTrack::SetTrackRenderingVisible(bool bVisible)
{
    if (bTrackRenderingVisible == bVisible) return;
    bTrackRenderingVisible = bVisible;
    if (LandscapeMesh) LandscapeMesh->SetVisibility(bVisible, true);
    if (VenueStructures) VenueStructures->SetVisibility(bVisible, true);
    if (StartGantryLights) StartGantryLights->SetVisibility(bVisible, true);
    if (!bGuardrailsUsingNanite && Guardrails) Guardrails->SetVisibility(bVisible, true);
    if (!bTyreBarriersUsingNanite && TyreBarriers) TyreBarriers->SetVisibility(bVisible, true);
    for (UPrimitiveComponent* Prop : KnockableProps)
        if (Prop) Prop->SetVisibility(bVisible, true);
    if (SuzukaFerrisRotor)
    {
        SetActorTickEnabled(bVisible);
    }
    if (SunLight)
    {
        UVolumetricCloudComponent* Clouds = FindComponentByClass<UVolumetricCloudComponent>();
        const bool bWantCloudShadows = bVisible && (!Clouds || Clouds->IsVisible());
        SunLight->bCastCloudShadows = bWantCloudShadows;
        SunLight->MarkRenderStateDirty();
    }
}

void ATourTrack::RegisterSuzukaFerrisWheel(
    UStaticMeshComponent* InRotor,
    const FTransform& InHubWorldTransform,
    TArray<UStaticMeshComponent*>&& InGondolas)
{
    SuzukaFerrisRotor = InRotor;
    SuzukaFerrisHubTransform = InHubWorldTransform;
    SuzukaFerrisGondolas.Reset(InGondolas.Num());
    for (UStaticMeshComponent* Gondola : InGondolas)
    {
        SuzukaFerrisGondolas.Add(Gondola);
    }
    SuzukaFerrisAngleRad = 0.0;
    TourTrackPerf10::FerrisThrottleStates().Remove(this);
    if (SuzukaFerrisRotor)
    {
        PrimaryActorTick.bCanEverTick = true;
        PrimaryActorTick.bStartWithTickEnabled = bTrackRenderingVisible;
        SetActorTickEnabled(bTrackRenderingVisible);
    }
}

void ATourTrack::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!SuzukaFerrisRotor || !bTrackRenderingVisible || DeltaSeconds <= 0.0f) return;

    const double ClampedDt = double(FMath::Min(DeltaSeconds, TourTrackPerf10::FerrisMaxTickDeltaSec));
    SuzukaFerrisAngleRad = FMath::Fmod(
        SuzukaFerrisAngleRad + TourTrackPerf10::FerrisOmegaRadPerSec * ClampedDt, UE_DOUBLE_TWO_PI);

    const FQuat HubRot = SuzukaFerrisHubTransform.GetRotation();
    const FVector HubLoc = SuzukaFerrisHubTransform.GetLocation();

    // P1.0-C4: Distance & camera-frustum throttling keeps Suzuka SceneCulling parity with Silverstone/Spa/Monza.
    TourTrackPerf10::FFerrisThrottleState& Throttle = TourTrackPerf10::FerrisThrottleStates().FindOrAdd(this);
    Throttle.AccumTimeSinceUpdateSec += ClampedDt;

    bool bShouldPause = false;
    bool bShouldThrottle = false;
    if (const UWorld* World = GetWorld())
    {
        if (const APlayerController* PC = World->GetFirstPlayerController())
        {
            if (const APlayerCameraManager* CamMgr = PC->PlayerCameraManager)
            {
                const FVector CamLoc = CamMgr->GetCameraLocation();
                const FVector CamFwd = CamMgr->GetCameraRotation().Vector();
                const FVector ToHub = HubLoc - CamLoc;
                const double DistCm = ToHub.Size();
                if (DistCm > TourTrackPerf10::FerrisThrottledMaxDistCm)
                {
                    bShouldPause = true;
                }
                else if (DistCm > TourTrackPerf10::FerrisFrustumCullMinDistCm)
                {
                    const double ForwardDot = FVector::DotProduct(CamFwd, ToHub / DistCm);
                    if (ForwardDot < TourTrackPerf10::FerrisBehindCameraDotThreshold)
                    {
                        bShouldPause = true;
                    }
                    else if (DistCm > TourTrackPerf10::FerrisFullRateMaxDistCm)
                    {
                        bShouldThrottle = true;
                    }
                }
            }
        }
    }

    if (bShouldPause)
    {
        Throttle.bWasPaused = true;
        return;
    }
    const double TargetUpdateIntervalSec = bShouldThrottle
        ? TourTrackPerf10::FerrisThrottledUpdateIntervalSec
        : TourTrackPerf10::FerrisNearUpdateIntervalSec;
    if (Throttle.bHasUpdatedOnce && Throttle.AccumTimeSinceUpdateSec < TargetUpdateIntervalSec)
    {
        return;
    }

    const bool bTeleportAfterResume = Throttle.bWasPaused;
    Throttle.AccumTimeSinceUpdateSec = 0.0;
    Throttle.bWasPaused = false;
    Throttle.bHasUpdatedOnce = true;

    const ETeleportType TeleportMode = bTeleportAfterResume ? ETeleportType::TeleportPhysics : ETeleportType::None;
    const FQuat SpinLocal(FRotator(FMath::RadiansToDegrees(SuzukaFerrisAngleRad), 0.0, 0.0));
    SuzukaFerrisRotor->SetWorldLocationAndRotation(HubLoc, HubRot * SpinLocal, false, nullptr, TeleportMode);

    // Check if gondolas are batched into 5 appearance UInstancedStaticMeshComponents (P1.0-C4) or legacy individual components.
    bool bAnyBucketISM = false;
    for (UStaticMeshComponent* Comp : SuzukaFerrisGondolas)
    {
        if (Cast<UInstancedStaticMeshComponent>(Comp) != nullptr)
        {
            bAnyBucketISM = true;
            break;
        }
    }

    if (bAnyBucketISM && SuzukaFerrisGondolas.Num() == TourTrackPerf10::FerrisAppearanceBucketCount)
    {
        TArray<FTransform, TInlineAllocator<TourTrackPerf10::FerrisMaxGondolasPerBucket>>
            BucketTransforms[TourTrackPerf10::FerrisAppearanceBucketCount];
        for (int32 SlotIdx = 0; SlotIdx < TourTrackPerf10::FerrisGondolaCount; ++SlotIdx)
        {
            const int32 BucketIdx = TourTrackPerf10::FerrisColorPattern[SlotIdx % TourTrackPerf10::FerrisColorPatternLength];
            const double AngleRad =
                UE_DOUBLE_TWO_PI * double(SlotIdx) / double(TourTrackPerf10::FerrisGondolaCount) + SuzukaFerrisAngleRad;
            const FVector LocalPin(
                FMath::Cos(AngleRad) * TourTrackPerf10::FerrisRimRadiusCm,
                0.0,
                FMath::Sin(AngleRad) * TourTrackPerf10::FerrisRimRadiusCm);
            const FVector WorldPin = HubLoc + HubRot.RotateVector(LocalPin);
            BucketTransforms[BucketIdx].Emplace(HubRot, WorldPin, FVector::OneVector);
        }
        for (int32 BucketIdx = 0; BucketIdx < TourTrackPerf10::FerrisAppearanceBucketCount; ++BucketIdx)
        {
            if (UInstancedStaticMeshComponent* BucketISM = Cast<UInstancedStaticMeshComponent>(SuzukaFerrisGondolas[BucketIdx]))
            {
                if (!BucketTransforms[BucketIdx].IsEmpty()
                    && BucketISM->GetInstanceCount() == BucketTransforms[BucketIdx].Num())
                {
                    // P1.1-D: Incremental GPU Scene instance transform update (bMarkRenderStateDirty=false +
                    // MarkRenderInstancesDirty()) avoids destroying/rebuilding all 5 ISM scene proxies (28 removed instances/frame).
                    BucketISM->BatchUpdateInstancesTransforms(
                        0, MakeArrayView(BucketTransforms[BucketIdx]), /*bWorldSpace=*/true,
                        /*bMarkRenderStateDirty=*/false, /*bTeleport=*/bTeleportAfterResume);
                    BucketISM->MarkRenderInstancesDirty();
                }
            }
        }
        return;
    }

    // Legacy fallback: individual gondola components
    const int32 NumGondolas = SuzukaFerrisGondolas.Num();
    for (int32 SlotIdx = 0; SlotIdx < NumGondolas; ++SlotIdx)
    {
        UStaticMeshComponent* Gondola = SuzukaFerrisGondolas[SlotIdx];
        if (!Gondola) continue;
        const double AngleRad = UE_DOUBLE_TWO_PI * double(SlotIdx) / double(NumGondolas) + SuzukaFerrisAngleRad;
        const FVector LocalPin(
            FMath::Cos(AngleRad) * TourTrackPerf10::FerrisRimRadiusCm,
            0.0,
            FMath::Sin(AngleRad) * TourTrackPerf10::FerrisRimRadiusCm);
        const FVector WorldPin = HubLoc + HubRot.RotateVector(LocalPin);
        Gondola->SetWorldLocation(WorldPin, false, nullptr, TeleportMode);
    }
}

void ATourTrack::SetTrackId(TourTrackRegistry::ETourCircuitId InId)
{
    TrackId = InId;
    bTrackIdExplicit = true;
}

void ATourTrack::BuildStartGantryLights(const FTransform& GantryWorldTransform)
{
    if (!StartGantryLights) return;
    StartGantryLights->SetMobility(EComponentMobility::Movable);
    StartGantryLights->SetWorldTransform(GantryWorldTransform);
    StartGantryLights->SetMobility(EComponentMobility::Static);

    TourStartGantry::BuildStartGantryMeshAndMaterials(
        this, StartGantryLights, StartLightHousingMID, StartLightRedMIDs, StartLightGreenMID);

    CachedStartLightState = TourStartGantry::FStartGantryLightState{};
    bStartLightStateApplied = true;
    StartLightUpdateCount = 0;
}

void ATourTrack::SetStartLightsState(int32 LitRedPods, bool bGreenLit)
{
    TourStartGantry::FStartGantryLightState Next;
    Next.LitRedPods = FMath::Clamp(LitRedPods, 0, TourStartGantry::FConfig::PodCount);
    Next.bGreenLit = bGreenLit;
    SetStartLightsState(Next);
}

void ATourTrack::SetStartLightsState(const TourStartGantry::FStartGantryLightState& NewState)
{
    TourStartGantry::FStartGantryLightState Clamped = NewState;
    Clamped.LitRedPods = FMath::Clamp(Clamped.LitRedPods, 0, TourStartGantry::FConfig::PodCount);

    if (bStartLightStateApplied && CachedStartLightState == Clamped)
    {
        return;
    }

    CachedStartLightState = Clamped;
    bStartLightStateApplied = true;

    if (StartLightRedMIDs.IsEmpty() && !StartLightGreenMID)
    {
        return;
    }

    TourStartGantry::ApplyGantryStateToMaterials(CachedStartLightState, StartLightRedMIDs, StartLightGreenMID);
    ++StartLightUpdateCount;
}

void ATourTrack::SyncStartLights(
    const TourStart::FTourStartSequenceState& StartSeq,
    bool bInMenuShowcase,
    bool bAllowInstantGreenPulse)
{
    SetStartLightsState(TourStartGantry::EvaluateGantryState(StartSeq, bInMenuShowcase, bAllowInstantGreenPulse));
}

void ATourTrack::ResetStartLights()
{
    SetStartLightsState(TourStartGantry::FStartGantryLightState{});
}

void ATourTrack::RegisterLiveMarshalPanels(
    UInstancedStaticMeshComponent* InPanelsISM,
    TArray<TourTrackLiveSignals::FMarshalPanelMetadata>&& InPanelMeta)
{
    LiveMarshalPanelsISM = InPanelsISM;
    LiveSignalRuntime.PanelMeta = MoveTemp(InPanelMeta);
    LiveSignalRuntime.AppliedPanelStates.Reset();
    LiveSignalRuntime.bPanelsInitialized = false;
    LiveSignalRuntime.PanelUploadCount = 0;
    LiveSignalRuntime.PanelInstanceWriteCount = 0;
}

void ATourTrack::RegisterLiveWindsocks(
    UInstancedStaticMeshComponent* InMastsISM,
    UInstancedStaticMeshComponent* InConesISM,
    TArray<TourTrackLiveSignals::FWindsockMount>&& InMounts)
{
    LiveWindsockMastsISM = InMastsISM;
    LiveWindsockConesISM = InConesISM;
    LiveSignalRuntime.WindsockMounts = MoveTemp(InMounts);
    LiveSignalRuntime.ScratchConeTransforms.SetNum(LiveSignalRuntime.WindsockMounts.Num());
    LiveSignalRuntime.bWindsocksInitialized = false;
    LiveSignalRuntime.LastWindsockUpdateTimeSec = -1.0;
    LiveSignalRuntime.WindsockUpdateCount = 0;
}

void ATourTrack::RegisterLivePitExitLights(UInstancedStaticMeshComponent* InPitExitLightsISM)
{
    LivePitExitLightsISM = InPitExitLightsISM;
    LiveSignalRuntime.bPitExitInitialized = false;
    LiveSignalRuntime.PitExitUploadCount = 0;
}

void ATourTrack::RegisterLiveTimingTowers(UInstancedStaticMeshComponent* InTimingTowersISM)
{
    LiveTimingTowersISM = InTimingTowersISM;
    LiveSignalRuntime.bTimingTowerInitialized = false;
    LiveSignalRuntime.LastTimingTowerUpdateTimeSec = -1.0;
    LiveSignalRuntime.TimingTowerUploadCount = 0;
}

bool ATourTrack::SyncVenueDuskLighting(
    ETourResolvedTimeOfDay TimeOfDay,
    ETourResolvedWeatherState WeatherState)
{
    return TourTrackLiveSignals::SyncVenueDuskLighting(GetWorld(), LiveSignalRuntime, TimeOfDay, WeatherState);
}

static ETourResolvedWeatherState ResolveActiveWeatherStateForVenue(UWorld* World)
{
    if (World)
    {
        if (const UTourWeatherSubsystem* Wx = World->GetSubsystem<UTourWeatherSubsystem>())
        {
            return Wx->GetVisualState().CurrentState;
        }
    }
    return TourAtmosphere::ResolveInitialWeatherState(
        FTourLookDev::GetActiveAtmosphere().Weather,
        TourAtmosphere::DefaultWeatherSeed);
}

void ATourTrack::SyncLiveCircuitSignals(const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot)
{
    CachedLiveCircuitSignals = Snapshot;
    ++LiveCircuitSignalSyncCount;

    // 1. Synchronize overhead FIA start gantry lights through the dirty-checked MID path.
    TourStartGantry::FStartGantryLightState GantryState;
    if (!Snapshot.bInMenuShowcase)
    {
        GantryState.LitRedPods = FMath::Clamp(int32(Snapshot.LitRedPods), 0, TourStartGantry::FConfig::PodCount);
        GantryState.bGreenLit = Snapshot.bGantryGreenLit;
    }
    SetStartLightsState(GantryState);

    // 2. Synchronize ToD + Weather static emissive venue lighting MPC (0 dynamic lights, dirty-checked).
    SyncVenueDuskLighting(
        FTourLookDev::GetActiveAtmosphere().TimeOfDay,
        ResolveActiveWeatherStateForVenue(GetWorld()));

    // 3. Synchronize 3D trackside FIA marshal LED panels, windsocks, pit-exit lights & 1 Hz timing tower.
    const double NowSec = LiveSignalRuntime.bHasTimeOverride
        ? LiveSignalRuntime.TimeOverrideSec
        : (GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0);
    TourTrackLiveSignals::SyncTrackLiveSignals(
        LiveSignalRuntime,
        LiveMarshalPanelsISM,
        LiveWindsockConesISM,
        Snapshot,
        NowSec,
        LivePitExitLightsISM,
        LiveTimingTowersISM);
}

const TourTrackRegistry::FTourTrackDescriptor& ATourTrack::GetDescriptor() const
{
    return TourTrackRegistry::ById(TrackId);
}

TSharedRef<const TourCircuit::FTourCircuitSurvey> ATourTrack::GetSurvey() const
{
    return TourTrackRegistry::GetSurvey(TrackId);
}

FTransform ATourTrack::GetStartGridTransform(double NormalUpCm) const
{
    return GetSurvey()->TransformAtStationCm(0.0, 0.0, NormalUpCm);
}

bool ATourTrack::TraceGround(FHitResult& Hit,const FVector& Start,double Length) const
{
    const FVector End=Start-FVector(0,0,Length);
    const FCollisionQueryParams Query(SCENE_QUERY_STAT(TourSuspension),true);
    // Restrict suspension to driveable components. Armco still blocks the chassis.
    if (LandscapeMesh->LineTraceComponent(Hit,Start,End,Query) ||
        (bFlatFallbackGroundEnabled && Ground && Ground->LineTraceComponent(Hit,Start,End,Query)))
        return !Hit.bStartPenetrating && Hit.ImpactNormal.Z>.7;
    return false;
}

void ATourTrack::PostInitializeComponents()
{
    Super::PostInitializeComponents();
    if (!bTrackIdExplicit)
        TrackId = TourTrackRegistry::SelectedFromCommandLine().CircuitId;
    const TourTrackRegistry::FTourTrackDescriptor& Desc = GetDescriptor();
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = GetSurvey();

    const bool bStraightMode = FParse::Param(FCommandLine::Get(), TEXT("TourStraight"));
    bFlatFallbackGroundEnabled = bStraightMode || Survey->bHasFlatFallbackGround;
    if (Ground)
    {
        if (!bStraightMode)
        {
            if (bFlatFallbackGroundEnabled && Survey->GroundFallbackBoundsCm.bIsValid)
            {
                const FVector2D Center = Survey->GroundFallbackBoundsCm.GetCenter();
                const FVector2D Extent = Survey->GroundFallbackBoundsCm.GetExtent();
                const FVector TargetExtent(Extent.X, Extent.Y, 100.0);
                const FVector TargetLoc(Center.X, Center.Y, Survey->FieldHeightCm - 100.0);
                if (!Ground->GetUnscaledBoxExtent().Equals(TargetExtent, 1.0) ||
                    !Ground->GetRelativeLocation().Equals(TargetLoc, 1.0))
                {
                    Ground->SetMobility(EComponentMobility::Movable);
                    Ground->SetBoxExtent(TargetExtent, false);
                    Ground->SetRelativeLocation(TargetLoc);
                    Ground->SetMobility(EComponentMobility::Static);
                }
                Ground->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
            }
            else if (!bFlatFallbackGroundEnabled)
            {
                // 3D undulating circuits (e.g. Spa) rely on full-coverage 3D LandscapeMesh collision.
                Ground->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            }
        }
    }

    int32 Sample=0;
    if (FParse::Param(FCommandLine::Get(),TEXT("TourPhoto")) &&
        FParse::Value(FCommandLine::Get(),TEXT("Sample="),Sample) && Survey->Line.IsValidIndex(Sample))
    {
        const FVector Position=Survey->Offset(Sample, 0.0, 51.0);
        const FRotator Heading=Survey->Along(Sample).Rotation();
        FTimerHandle ReviewTimer;
        GetWorld()->GetTimerManager().SetTimer(ReviewTimer, FTimerDelegate::CreateWeakLambda(this,[this,Position,Heading]()
        {
            APlayerController* PC=GetWorld()->GetFirstPlayerController();
            if (PC && PC->GetPawn())
                PC->GetPawn()->SetActorLocationAndRotation(Position,Heading,false,nullptr,ETeleportType::TeleportPhysics);
        }),.5f,false);
    }

    if (bDeferGeometryBuild)
    {
        return;
    }
    EnsureGeometryBuilt();
}

void ATourTrack::EnsureGeometryBuilt()
{
    if (bGeometryBuilt) return;
    bGeometryBuilt = true;
    const TourTrackRegistry::FTourTrackDescriptor& Desc = GetDescriptor();
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = GetSurvey();

    // Initialize static drainage field & 20 Hz dynamic dry-line wetness simulator (0 B/s GPU while dry).
    WetnessSim = MakeShared<TourWetness::FTourTrackWetnessSim>();
    WetnessSim->Initialize(TrackId, *Survey, this);
    WetnessFieldTexture = WetnessSim->GetWetnessTexture();

    if (Desc.BuildWorldTrack)
        Desc.BuildWorldTrack(*this, *Survey);
    else
        BuildSilverstoneWorld(*Survey);

    // Synchronize Track-owned MPC_TrackVenueLighting to active TimeOfDay + Weather immediately on track build.
    SyncVenueDuskLighting(
        FTourLookDev::GetActiveAtmosphere().TimeOfDay,
        ResolveActiveWeatherStateForVenue(GetWorld()));

    if (!bTrackRenderingVisible)
    {
        bTrackRenderingVisible = true;
        SetTrackRenderingVisible(false);
    }

#if WITH_DEV_AUTOMATION_TESTS
    TourTrackLiveSignals::MaybeInstallLiveSignalsPhotoCapture(*this);
    TourTrackLiveSignals::MaybeInstallWave2VenuePhotoCapture(*this);
#endif
}

void ATourTrack::BuildSilverstoneWorld(const TourCircuit::FTourCircuitSurvey& Survey)
{
    using namespace TourCircuit;
    // Track 3.0 Wave 0 parity: apply active 3x3 atmosphere recipe identically to Spa/Suzuka/Monza.
    UVolumetricCloudComponent* SilvClouds = FindComponentByClass<UVolumetricCloudComponent>();
    const bool bSilvCloudsVis = !SilvClouds || SilvClouds->IsVisible();
    FTourLookDev::ApplyTrackAtmosphere(GetWorld(), TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        FTourLookDev::GetActiveAtmosphere(), bSilvCloudsVis, {
            SunLight,
            FindComponentByClass<USkyAtmosphereComponent>(),
            FindComponentByClass<USkyLightComponent>(),
            FindComponentByClass<UExponentialHeightFogComponent>(),
            SilvClouds
        });

    const FLayout Course;
    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    LandscapeMesh->SetMaterial(0,Surface);
    Guardrails->SetMaterial(0,Surface);
    TyreBarriers->SetMaterial(0,Surface);

    ArmcoPhysMat = TourTrackCollision::CreateArmcoPhysMat(this);
    ConcreteWallPhysMat = TourTrackCollision::CreateConcreteWallPhysMat(this);
    TyreBarrierPhysMat = TourTrackCollision::CreateTyreBarrierPhysMat(this);
    KnockablePropPhysMat = TourTrackCollision::CreateKnockablePropPhysMat(this);
    Guardrails->SetPhysMaterialOverride(ArmcoPhysMat);
    TrackStructures->SetPhysMaterialOverride(ConcreteWallPhysMat);
    TyreBarriers->SetPhysMaterialOverride(TyreBarrierPhysMat);
    TyreStackCollision->SetPhysMaterialOverride(TyreBarrierPhysMat);

    FBatch Road, Trim, Windows, InfieldPaving, Verge;
    // Optional level runway. Reuse the normal static ground, sky and material.
    if (FParse::Param(FCommandLine::Get(),TEXT("TourStraight")))
    {
        for (int32 I=-2; I<100; ++I)
        {
            const double X=I*10000.;
            Road.Quad({X,GridY-2000.,0},{X,GridY+2000.,0},{X+10000.,GridY+2000.,0},
                      {X+10000.,GridY-2000.,0},TrackPalette::AsphaltGridStraight);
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
    TArray<int32> GroundSections;
    FVenueGroundMask GroundMask;
    const uint64 MaskHash = TourTrackCache::ComputeSilverstoneGroundMaskHash();
    bool bLoadedGroundMaskFromCache = false;
    TSharedPtr<const TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> CachedMaskBundle;

    if (!TourTrackCache::IsCacheDisabled())
    {
        CachedMaskBundle = TourTrackCache::FindInMemoryGroundMaskBundle(
            TourTrackRegistry::ETourCircuitId::SilverstoneGP, MaskHash);
        if (!CachedMaskBundle.IsValid())
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> DiskBundle =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            if (TourTrackCache::LoadGroundMaskBundle(TourTrackRegistry::ETourCircuitId::SilverstoneGP, MaskHash, *DiskBundle))
            {
                TourTrackCache::StoreInMemoryGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::SilverstoneGP, MaskHash, DiskBundle);
                CachedMaskBundle = DiskBundle;
            }
        }
        if (CachedMaskBundle.IsValid()
            && CachedMaskBundle->NX == FVenueGroundMask::NX
            && CachedMaskBundle->NY == FVenueGroundMask::NY
            && CachedMaskBundle->Flags.Num() == FVenueGroundMask::NX * FVenueGroundMask::NY)
        {
            GroundMask.Flags = CachedMaskBundle->Flags;
            GroundMask.DistNonGrass = CachedMaskBundle->DistNonGrass;
            GroundMask.DistBorder = CachedMaskBundle->DistBorder;
            GroundMask.DistBarrier = CachedMaskBundle->DistBarrier;
            GroundMask.DistRoadCenter = CachedMaskBundle->DistRoadCenter;
            GroundMask.DistGravel = CachedMaskBundle->DistGravel;
            GroundMask.DistGrass = CachedMaskBundle->DistGrass;
            GroundMask.bBuilt = true;
            bLoadedGroundMaskFromCache = true;
        }
    }
    if (!bLoadedGroundMaskFromCache)
    {
        GroundMask.Initialize();
    }
    FVenueCollisionSink VenueCollision{TyreBarriers, TrackStructures, KnockablePropPhysMat, &KnockableProps};
    FVenueNaniteResult NaniteResult;
    if (!LoadVenue(LandscapeMesh,Guardrails,Windows,TreeSites,&GroundSections,VenueStructures,&VenueCollision,&GroundMask,&NaniteResult,&Survey))
        UE_LOG(LogTemp,Error,TEXT("Cannot load Silverstone venue"));
    VenueGlass = NaniteResult.GlassComponent;
    bGuardrailsUsingNanite = NaniteResult.bLoadedGuardrails;
    bTyreBarriersUsingNanite = NaniteResult.bLoadedTyreWalls;
    if (!bLoadedGroundMaskFromCache)
    {
        GroundMask.MarkRoad(Course);
    }
    FSceneryCollisionSink SceneryCollision{TyreStackCollision, KnockablePropPhysMat, &KnockableProps};
    FBatch TerrainCollision;
    Countryside(Course,LandscapeMesh,TreeSites,Verge,InfieldPaving,&SceneryCollision,&GroundMask,
                NaniteResult.bLoadedNearTerrain,&TerrainCollision);
    if (bLoadedGroundMaskFromCache && CachedMaskBundle.IsValid()
        && TourTrackPerf10::IsCachedGroundMaskResolutionCompatible(*CachedMaskBundle))
    {
        GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
            this, TEXT("T_SilverstoneGroundMask"), CachedMaskBundle->TexSize, CachedMaskBundle->TexPixels);
        GroundSurfaceGrid = MakeShared<FGroundSurfaceGrid>(CachedMaskBundle->SurfaceGrid);
        UE_LOG(LogTemp, Display, TEXT("TOUR GroundMask distance texture (cache hit) src=%dx%d active=%dx%d BGRA8"),
            CachedMaskBundle->TexSize, CachedMaskBundle->TexSize,
            GroundMaskTexture ? GroundMaskTexture->GetSizeX() : 0,
            GroundMaskTexture ? GroundMaskTexture->GetSizeY() : 0);
    }
    else
    {
        TArray<FColor> MaskPixels;
        GroundMask.BuildDistanceTexturePixels(MaskPixels);
        const int32 BuiltMaskDim = TourTrackPerf10::InferSquarePixelDim(MaskPixels);
        GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
            this, TEXT("T_SilverstoneGroundMask"), BuiltMaskDim, MaskPixels);
        if (GroundMaskTexture)
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR GroundMask distance texture built %dx%d BGRA8 (target=%d)"),
                GroundMaskTexture->GetSizeX(), GroundMaskTexture->GetSizeY(),
                TourTrackPerf10::ResolveActiveGroundMaskTargetResolution());
        }
        GroundSurfaceGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            FVenueGroundMask::MinX, FVenueGroundMask::MinY, FVenueGroundMask::CellCm,
            FVenueGroundMask::NX, FVenueGroundMask::NY, GroundMask.Flags,
            FVenueGroundMask::FlagPaved, FVenueGroundMask::FlagGravel);

        if (!TourTrackCache::IsCacheDisabled() && GroundMask.bBuilt && BuiltMaskDim > 0)
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> SaveBundle =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            SaveBundle->MinX = FVenueGroundMask::MinX;
            SaveBundle->MinY = FVenueGroundMask::MinY;
            SaveBundle->MaxX = FVenueGroundMask::MaxX;
            SaveBundle->MaxY = FVenueGroundMask::MaxY;
            SaveBundle->NX = FVenueGroundMask::NX;
            SaveBundle->NY = FVenueGroundMask::NY;
            SaveBundle->Flags = GroundMask.Flags;
            SaveBundle->DistNonGrass = GroundMask.DistNonGrass;
            SaveBundle->DistBorder = GroundMask.DistBorder;
            SaveBundle->DistBarrier = GroundMask.DistBarrier;
            SaveBundle->DistRoadCenter = GroundMask.DistRoadCenter;
            SaveBundle->DistGravel = GroundMask.DistGravel;
            SaveBundle->DistGrass = GroundMask.DistGrass;
            if (GroundSurfaceGrid.IsValid()) SaveBundle->SurfaceGrid = *GroundSurfaceGrid;
            SaveBundle->TexSize = BuiltMaskDim;
            SaveBundle->TexPixels = MoveTemp(MaskPixels);
            TourTrackCache::StoreInMemoryGroundMaskBundle(
                TourTrackRegistry::ETourCircuitId::SilverstoneGP, MaskHash, SaveBundle);
            Async(EAsyncExecution::ThreadPool, [SaveBundle, MaskHash]()
            {
                TourTrackCache::SaveGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::SilverstoneGP, MaskHash, *SaveBundle);
            });
        }
    }
    const FLinearColor MaskBounds = FVenueGroundMask::DistanceTextureBounds();
    GroundMaskBounds = MaskBounds;
    auto BindGroundMask = [&](UMaterialInterface* BaseMat, UObject* Outer) -> UMaterialInterface*
    {
        if (!BaseMat || !GroundMaskTexture) return BaseMat;
        auto* MID = UMaterialInstanceDynamic::Create(BaseMat, Outer);
        MID->SetTextureParameterValue(TEXT("GroundMask"), GroundMaskTexture);
        MID->SetVectorParameterValue(TEXT("GroundMaskBounds"), MaskBounds);
        return MID;
    };
    if (GroundMaskTexture)
    {
        for (UMaterialInstanceDynamic* MID : NaniteResult.GroundMaskMIDs)
        {
            if (MID)
            {
                MID->SetTextureParameterValue(TEXT("GroundMask"), GroundMaskTexture);
                MID->SetVectorParameterValue(TEXT("GroundMaskBounds"), MaskBounds);
                if (WetnessFieldTexture)
                {
                    MID->SetTextureParameterValue(TEXT("TrackWetnessField"), WetnessFieldTexture);
                }
            }
        }
    }
    auto* Asphalt=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Circuit.M_Circuit"));
    LandscapeMesh->SetMaterial(4,Asphalt ? Asphalt : Surface);
    Verge.Publish(LandscapeMesh,false,6);
    auto* Grass=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_Verge.M_Verge"));
    UMaterialInterface* GrassMat = Grass ? BindGroundMask(Grass, this) : Surface;
    LandscapeMesh->SetMaterial(6,GrassMat);
    for (UStaticMeshComponent* NearComp : NaniteResult.NearTerrainComponents)
    {
        if (NearComp) NearComp->SetMaterial(0, GrassMat);
    }
    // P1.0-C1: Enforce fixed-function Nanite WPO disable across all static Silverstone Nanite tiles & ISMs.
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);
    FBatch VergeSkirt;
    BuildVergeApronSkirt(Course,GroundMask,VergeSkirt);
    if (!VergeSkirt.Indices.IsEmpty())
    {
        VergeSkirt.Publish(LandscapeMesh,false,7);
        LandscapeMesh->SetMaterial(7,GrassMat);
    }
    // Wave 1: Feathered 42-55 cm vertex-alpha transition skirts along Silverstone L32 gravel & L55 runoff edges
    // Published onto a dedicated zero-collision visual component so LandscapeMesh GroundSections (>= 8) stay untouched!
    FBatch EdgeTransitionSkirts;
    BuildVenueEdgeTransitionSkirts(LandscapeMesh, NaniteResult.GravelL32Section, NaniteResult.RunoffL55Section,
                                   GroundMask, EdgeTransitionSkirts);
    if (!EdgeTransitionSkirts.Indices.IsEmpty())
    {
        auto* SkirtComp = NewObject<UProceduralMeshComponent>(this, TEXT("VergeTransitionSkirts"));
        SkirtComp->SetMobility(EComponentMobility::Static);
        SkirtComp->SetupAttachment(LandscapeMesh);
        SkirtComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        SkirtComp->SetGenerateOverlapEvents(false);
        SkirtComp->SetCanEverAffectNavigation(false);
        SkirtComp->SetCastShadow(false);
        SkirtComp->bVisibleInRayTracing = false;
        SkirtComp->bAffectDistanceFieldLighting = false;
        EdgeTransitionSkirts.Publish(SkirtComp, false, 0);
        auto* SkirtMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_VergeSkirt.M_VergeSkirt"));
        SkirtComp->SetMaterial(0, SkirtMat ? SkirtMat : GrassMat);
        SkirtComp->RegisterComponent();
        UE_LOG(LogTemp, Display, TEXT("TOUR Silverstone L32/L55 feathered transition skirts built: tris=%d"),
               EdgeTransitionSkirts.Indices.Num() / 3);
    }
    UE_LOG(LogTemp,Display,TEXT("TOUR terrain points=%d uv1=%d indices=%d sections=%d nearNanite=%d material=%s"),
           Verge.Points.Num(),Verge.UV1.Num(),Verge.Indices.Num(),LandscapeMesh->GetNumSections(),
           NaniteResult.NearTerrainMeshCount,*GetNameSafe(LandscapeMesh->GetMaterial(6)));
    Trim.Publish(LandscapeMesh,false,1);
    UMaterialInterface* GridPaintMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackGridPaint.M_TrackGridPaint"));
    LandscapeMesh->SetMaterial(1, GridPaintMat ? GridPaintMat : Surface);
    int32 WindowSection = INDEX_NONE;
    if (VenueGlass)
    {
        VenueGlass->SetMaterial(0, Surface);
    }
    else
    {
        WindowSection = VenueStructures->GetNumSections();
        Windows.Publish(VenueStructures,false,WindowSection);
        VenueStructures->SetMaterial(WindowSection,Surface);
    }
    if (!InfieldPaving.Indices.IsEmpty())
    {
        InfieldPaving.Publish(LandscapeMesh,false,3);
        auto* PavingMat=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/M_InfieldPaving.M_InfieldPaving"));
        LandscapeMesh->SetMaterial(3,PavingMat ? BindGroundMask(PavingMat, this) : Surface);
    }
    // Track 3.2A Silverstone Parity: Pure-visual NoCollision +/-4.5 km outer Northamptonshire farmland
    // horizon terrain skirt stitched watertight onto Terrain()'s outer perimeter (0 shadow, 0 RT/DF).
    {
        FBatch SilvHorizonSkirt;
        BuildSilverstoneHorizonTerrainSkirt(Course, &GroundMask, SilvHorizonSkirt);
        if (!SilvHorizonSkirt.Indices.IsEmpty())
        {
            auto* HorizonComp = NewObject<UProceduralMeshComponent>(this, TEXT("SilverstoneHorizonTerrainSkirt"));
            HorizonComp->SetMobility(EComponentMobility::Static);
            HorizonComp->SetupAttachment(LandscapeMesh);
            HorizonComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            HorizonComp->SetGenerateOverlapEvents(false);
            HorizonComp->SetCanEverAffectNavigation(false);
            HorizonComp->SetCastShadow(false);
            HorizonComp->bVisibleInRayTracing = false;
            HorizonComp->bAffectDistanceFieldLighting = false;
            SilvHorizonSkirt.Publish(HorizonComp, false, 0);
            HorizonComp->SetMaterial(0, GrassMat);
            HorizonComp->RegisterComponent();
            UE_LOG(LogTemp, Display, TEXT("TOUR Silverstone horizon terrain skirt built: tris=%d"),
                   SilvHorizonSkirt.Indices.Num() / 3);
        }
    }
    // P1.1: Publish batched zero-collision surface weathering & FIA runoff decals to Section 2.
    // (TourGroundCheck inspects Sections 4, 6, and >= 8 only, so Section 2 has zero physics overhead.)
    FBatch Weathering;
    BuildTrackWeathering(Course, GroundMask, Weathering);
    if (!Weathering.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, Weathering);
        Weathering.Publish(LandscapeMesh, false, 2);
        auto* WeatherMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering"));
        LandscapeMesh->SetMaterial(2, WeatherMat ? WeatherMat : Surface);
    }
    // Track 3.2A: Batched zero-collision FIA painted tarmac markings (DRS, SC, pit blend, track-limit & Wing pit boxes).
    {
        FBatch SilverstoneMarkings;
        BuildSilverstoneFiaMarkings(Course, SilverstoneMarkings);
        TourTrackPerf10::PublishFiaTarmacMarkingsComponent(
            *this, LandscapeMesh, TEXT("SilverstoneFiaTarmacMarkings"), Survey, SilverstoneMarkings, WetnessFieldTexture);
    }
    // P2.1/P2.2: Hidden off-track 3D terrain collision mesh in Section 5 so Chaos,
    // TraceGround, and 960 Hz FTourTiles feel exact 3D elevation & ditches off-track
    // with zero visual draw cost or Z-fighting against Nanite NearTerrain tiles.
    if (!TerrainCollision.Indices.IsEmpty())
    {
        TerrainCollision.Publish(LandscapeMesh, false, 5);
        LandscapeMesh->SetMeshSectionVisible(5, false);
        GroundSections.Add(5);
    }
    // CreateMeshSection rebuilds the entire body. Enable the imported sections
    // immediately before the final publish to cook all driving surfaces once.
    for (int32 Section : GroundSections)
        LandscapeMesh->GetProcMeshSection(Section)->bEnableCollision=true;
    Road.Publish(LandscapeMesh,true,4);
    // Keep section 1 (start/finish grid & chequered timing line) on M_Track so
    // painted markings inherit world-space asphalt aggregate wear and matte roughness.
    // Track 1.0 Wave 2: Upgrade Silverstone VenueGlass (Hilton L25/L26 + The Wing L21/L29/L37)
    // to distance-gated Single Ray-Box Interior Parallax glazing (MI_Silverstone_GlassParallax),
    // falling back to M_Car only if the Wave 2 material asset is absent.
    if (auto* ParallaxGlass = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/ArchKit/Materials/MI_Silverstone_GlassParallax.MI_Silverstone_GlassParallax")))
    {
        if (VenueGlass) VenueGlass->SetMaterial(0, ParallaxGlass);
        else VenueStructures->SetMaterial(WindowSection, ParallaxGlass);
    }
    else if (auto* Finish=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Car.M_Car")))
    {
        auto* MID=UMaterialInstanceDynamic::Create(Finish,this);
        MID->SetScalarParameterValue(TEXT("VertexTint"),1.f);
        MID->SetScalarParameterValue(TEXT("Roughness"),.055f);
        MID->SetScalarParameterValue(TEXT("Metallic"),.12f);
        MID->SetScalarParameterValue(TEXT("Specular"),.72f);
        MID->SetScalarParameterValue(TEXT("ClearCoat"),1.f);
        MID->SetScalarParameterValue(TEXT("CoatRoughness"),.03f);
        MID->SetScalarParameterValue(TEXT("GlassMullions"),1.f);
        if (VenueGlass) VenueGlass->SetMaterial(0,MID);
        else VenueStructures->SetMaterial(WindowSection,MID);
    }

    // Build dynamic 3D FIA 5-pod red/green start gantry light bar snapped onto Silverstone Hamilton Straight gantry (L41).
    {
        const FElevationSampler& Elev = GetSilverstoneElevation();
        const FVector GantryPos(
            TourStartGantry::FConfig::SilverstoneAnchorXCm,
            TourStartGantry::FConfig::SilverstoneAnchorYCm,
            Elev.GroundElevationCm(
                TourStartGantry::FConfig::SilverstoneAnchorXCm,
                TourStartGantry::FConfig::SilverstoneAnchorYCm)
                + TourStartGantry::FConfig::SilverstoneAnchorHeightCm);
        BuildStartGantryLights(FTransform(FRotator::ZeroRotator, GantryPos, FVector::OneVector));
    }
}

void ATourTrack::BuildSpaWorld(const TourCircuit::FTourCircuitSurvey& Survey)
{
    using namespace TourCircuit;
    // Unify Spa-Francorchamps onto the active 3x3 atmosphere recipe (respects Morning/Noon/Dusk & weather).
    UVolumetricCloudComponent* SpaClouds = FindComponentByClass<UVolumetricCloudComponent>();
    const bool bSpaCloudsVis = !SpaClouds || SpaClouds->IsVisible();
    FTourLookDev::ApplyTrackAtmosphere(GetWorld(), TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        FTourLookDev::GetActiveAtmosphere(), bSpaCloudsVis, {
            SunLight,
            FindComponentByClass<USkyAtmosphereComponent>(),
            FindComponentByClass<USkyLightComponent>(),
            FindComponentByClass<UExponentialHeightFogComponent>(),
            SpaClouds
        });

    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    UMaterialInterface* SpaAsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"));
    if (!SpaAsphaltMat)
        SpaAsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_Circuit.M_Circuit"));
    UMaterialInterface* SpaKerbMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"));
    if (!SpaKerbMat)
        SpaKerbMat = SpaAsphaltMat;
    UMaterialInterface* SpaRunoffMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaRunoff.M_SpaRunoff"));
    UMaterialInterface* SpaGravelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaGravel.M_SpaGravel"));
    UMaterialInterface* SpaTerrainMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain"));
    UMaterialInterface* SpaArmcoMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco"));
    UMaterialInterface* SpaTyreMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaTyreWall.M_SpaTyreWall"));
    UMaterialInterface* SpaStructMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaStructure.M_SpaStructure"));
    UMaterialInterface* SpaCoreMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaCore.M_SpaCore"));

    LandscapeMesh->SetMaterial(0, Surface);
    Guardrails->SetMaterial(0, SpaArmcoMat ? SpaArmcoMat : (SpaCoreMat ? SpaCoreMat : Surface));
    TyreBarriers->SetMaterial(0, SpaTyreMat ? SpaTyreMat : (SpaCoreMat ? SpaCoreMat : Surface));

    ArmcoPhysMat = TourTrackCollision::CreateArmcoPhysMat(this);
    ConcreteWallPhysMat = TourTrackCollision::CreateConcreteWallPhysMat(this);
    TyreBarrierPhysMat = TourTrackCollision::CreateTyreBarrierPhysMat(this);
    KnockablePropPhysMat = TourTrackCollision::CreateKnockablePropPhysMat(this);
    Guardrails->SetPhysMaterialOverride(ArmcoPhysMat);
    TrackStructures->SetPhysMaterialOverride(ConcreteWallPhysMat);
    TyreBarriers->SetPhysMaterialOverride(TyreBarrierPhysMat);
    TyreStackCollision->SetPhysMaterialOverride(TyreBarrierPhysMat);

    // Load offline-cooked Nanite assets first so we can skip building redundant procedural
    // visual terrain meshes whenever both FarTerrain and P2 2.67 m NearTerrain Nanite tiles exist.
    FSpaNaniteLoadResult NaniteRes;
    LoadSpaNaniteAssets(*this, VenueStructures, LandscapeMesh, NaniteRes);
    bGuardrailsUsingNanite = NaniteRes.bLoadedGuardrails;
    bTyreBarriersUsingNanite = NaniteRes.bLoadedTyreWalls;

    FSpaBuildGeometry Geo;
    FSpaGroundMask SpaMask;
    FSpaTerrainEvaluator TerrainEval;
    const bool bNeedVisualFallback = !(NaniteRes.bLoadedTerrain && NaniteRes.bLoadedNearTerrain);
    const uint64 SpaMaskHash = TourTrackCache::ComputeSpaGroundMaskHash(Survey);
    const uint64 SpaGeoHash = TourTrackCache::ComputeSpaGeometryBuilderHash(Survey);
    bool bLoadedSpaFromCache = false;
    TSharedPtr<const TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> CachedSpaMask;

    if (!bNeedVisualFallback && !TourTrackCache::IsCacheDisabled())
    {
        CachedSpaMask = TourTrackCache::FindInMemoryGroundMaskBundle(
            TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, SpaMaskHash);
        if (!CachedSpaMask.IsValid())
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> DiskMask =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            if (TourTrackCache::LoadGroundMaskBundle(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, SpaMaskHash, *DiskMask))
            {
                TourTrackCache::StoreInMemoryGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, SpaMaskHash, DiskMask);
                CachedSpaMask = DiskMask;
            }
        }
        TourTrackCache::FCachedSpaGeometryBundle CachedGeo;
        if (CachedSpaMask.IsValid()
            && TourTrackPerf10::IsCachedGroundMaskResolutionCompatible(*CachedSpaMask)
            && TourTrackCache::LoadSpaGeometryBundle(SpaGeoHash, CachedGeo)
            && !CachedGeo.Road.Indices.IsEmpty())
        {
            Geo.Road = MoveTemp(CachedGeo.Road);
            Geo.Kerbs = MoveTemp(CachedGeo.Kerbs);
            Geo.Trim = MoveTemp(CachedGeo.Trim);
            Geo.RunoffAsphalt = MoveTemp(CachedGeo.RunoffAsphalt);
            Geo.RunoffGravel = MoveTemp(CachedGeo.RunoffGravel);
            Geo.Guardrails = MoveTemp(CachedGeo.Guardrails);
            Geo.TyreBarriers = MoveTemp(CachedGeo.TyreBarriers);
            Geo.TerrainCollision = MoveTemp(CachedGeo.TerrainCollision);
            Geo.Structures = MoveTemp(CachedGeo.Structures);

            SpaMask.MinX = CachedSpaMask->MinX;
            SpaMask.MinY = CachedSpaMask->MinY;
            SpaMask.MaxX = CachedSpaMask->MaxX;
            SpaMask.MaxY = CachedSpaMask->MaxY;
            SpaMask.NX = CachedSpaMask->NX;
            SpaMask.NY = CachedSpaMask->NY;
            SpaMask.Flags = CachedSpaMask->Flags;
            SpaMask.DistBorder = CachedSpaMask->DistBorder;
            SpaMask.DistBarrier = CachedSpaMask->DistBarrier;
            SpaMask.DistGravel = CachedSpaMask->DistGravel;
            SpaMask.DistGrass = CachedSpaMask->DistGrass;
            SpaMask.bBuilt = true;
            TerrainEval.Initialize(Survey, &SpaMask);
            GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
                this, TEXT("T_SpaGroundMask"), CachedSpaMask->TexSize, CachedSpaMask->TexPixels);
            GroundSurfaceGrid = MakeShared<FGroundSurfaceGrid>(CachedSpaMask->SurfaceGrid);
            bLoadedSpaFromCache = true;
            UE_LOG(LogTemp, Display, TEXT("TOUR Spa geometry + GroundMask (cache hit) %dx%d BGRA8"),
                CachedSpaMask->TexSize, CachedSpaMask->TexSize);
        }
    }

    if (!bLoadedSpaFromCache)
    {
        BuildSpaGeometry(Survey, Geo, &SpaMask, &TerrainEval, bNeedVisualFallback);
        TArray<FColor> SpaPixels;
        SpaMask.BuildDistanceTexturePixels(SpaPixels);
        const int32 BuiltSpaMaskDim = TourTrackPerf10::InferSquarePixelDim(SpaPixels);
        GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
            this, TEXT("T_SpaGroundMask"), BuiltSpaMaskDim, SpaPixels);
        if (GroundMaskTexture)
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR Spa GroundMask distance texture built %dx%d BGRA8 (grid=%dx%d)"),
                GroundMaskTexture->GetSizeX(), GroundMaskTexture->GetSizeY(), SpaMask.NX, SpaMask.NY);
        }
        GroundSurfaceGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            SpaMask.MinX, SpaMask.MinY, FSpaGroundMask::CellCm,
            SpaMask.NX, SpaMask.NY, SpaMask.Flags,
            FSpaGroundMask::FlagPaved, FSpaGroundMask::FlagGravel);

        if (!bNeedVisualFallback && !TourTrackCache::IsCacheDisabled() && SpaMask.bBuilt && BuiltSpaMaskDim > 0)
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> SaveMask =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            SaveMask->MinX = SpaMask.MinX;
            SaveMask->MinY = SpaMask.MinY;
            SaveMask->MaxX = SpaMask.MaxX;
            SaveMask->MaxY = SpaMask.MaxY;
            SaveMask->NX = SpaMask.NX;
            SaveMask->NY = SpaMask.NY;
            SaveMask->Flags = SpaMask.Flags;
            SaveMask->DistBorder = SpaMask.DistBorder;
            SaveMask->DistBarrier = SpaMask.DistBarrier;
            SaveMask->DistGravel = SpaMask.DistGravel;
            SaveMask->DistGrass = SpaMask.DistGrass;
            if (GroundSurfaceGrid.IsValid()) SaveMask->SurfaceGrid = *GroundSurfaceGrid;
            SaveMask->TexSize = BuiltSpaMaskDim;
            SaveMask->TexPixels = MoveTemp(SpaPixels);
            TourTrackCache::StoreInMemoryGroundMaskBundle(
                TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, SpaMaskHash, SaveMask);

            TSharedRef<TourTrackCache::FCachedSpaGeometryBundle, ESPMode::ThreadSafe> SaveGeo =
                MakeShared<TourTrackCache::FCachedSpaGeometryBundle, ESPMode::ThreadSafe>();
            SaveGeo->Road = Geo.Road;
            SaveGeo->Kerbs = Geo.Kerbs;
            SaveGeo->Trim = Geo.Trim;
            SaveGeo->RunoffAsphalt = Geo.RunoffAsphalt;
            SaveGeo->RunoffGravel = Geo.RunoffGravel;
            SaveGeo->Guardrails = Geo.Guardrails;
            SaveGeo->TyreBarriers = Geo.TyreBarriers;
            SaveGeo->TerrainCollision = Geo.TerrainCollision;
            if (!NaniteRes.bLoadedStructures) SaveGeo->Structures = Geo.Structures;

            Async(EAsyncExecution::ThreadPool, [SaveMask, SaveGeo, SpaMaskHash, SpaGeoHash]()
            {
                TourTrackCache::SaveGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, SpaMaskHash, *SaveMask);
                TourTrackCache::SaveSpaGeometryBundle(SpaGeoHash, *SaveGeo);
            });
        }
    }
    const FLinearColor MaskBounds = SpaMask.DistanceTextureBounds();
    GroundMaskBounds = MaskBounds;
    auto BindSpaGroundMask = [&](UMaterialInterface* BaseMat) -> UMaterialInterface*
    {
        if (!BaseMat || !GroundMaskTexture) return BaseMat;
        auto* MID = UMaterialInstanceDynamic::Create(BaseMat, this);
        MID->SetTextureParameterValue(TEXT("GroundMask"), GroundMaskTexture);
        MID->SetVectorParameterValue(TEXT("GroundMaskBounds"), MaskBounds);
        if (WetnessFieldTexture)
        {
            MID->SetTextureParameterValue(TEXT("TrackWetnessField"), WetnessFieldTexture);
        }
        return MID;
    };

    UMaterialInterface* TerrainBoundMat = SpaTerrainMat ? BindSpaGroundMask(SpaTerrainMat) : Surface;
    UMaterialInterface* RunoffBoundMat = SpaRunoffMat ? BindSpaGroundMask(SpaRunoffMat) : Surface;
    UMaterialInterface* GravelBoundMat = SpaGravelMat ? BindSpaGroundMask(SpaGravelMat) : Surface;

    // Bind live 2048x2048 GroundMask Height-Lerp MID onto every cooked Nanite far & near terrain tile,
    // and ensure biplanar P0 materials are applied across all Spa Nanite barrier/venue tiles.
    for (UStaticMeshComponent* Comp : NaniteRes.TerrainComponents)
    {
        if (Comp && TerrainBoundMat) Comp->SetMaterial(0, TerrainBoundMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.NearTerrainComponents)
    {
        if (Comp && TerrainBoundMat) Comp->SetMaterial(0, TerrainBoundMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.GuardrailComponents)
    {
        if (Comp && SpaArmcoMat) Comp->SetMaterial(0, SpaArmcoMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.TyreWallComponents)
    {
        if (Comp && SpaTyreMat) Comp->SetMaterial(0, SpaTyreMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.StructureComponents)
    {
        if (Comp && SpaStructMat) Comp->SetMaterial(0, SpaStructMat);
    }
    // P1.0-C1: Enforce fixed-function Nanite WPO disable across all baked Spa Nanite tiles & scenery ISMs.
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);

    // Publish watertight Chaos barrier collision meshes; hide procedural visuals when Nanite tiles replace them.
    if (!Geo.Guardrails.Indices.IsEmpty())
    {
        Geo.Guardrails.Publish(Guardrails, true, 0);
        Guardrails->SetMaterial(0, SpaArmcoMat ? SpaArmcoMat : (SpaCoreMat ? SpaCoreMat : Surface));
        if (bGuardrailsUsingNanite)
        {
            Guardrails->SetVisibility(false, false);
            Guardrails->SetCastShadow(false);
        }
    }
    if (!Geo.TyreBarriers.Indices.IsEmpty())
    {
        Geo.TyreBarriers.Publish(TyreBarriers, true, 0);
        TyreBarriers->SetMaterial(0, SpaTyreMat ? SpaTyreMat : (SpaCoreMat ? SpaCoreMat : Surface));
        if (bTyreBarriersUsingNanite)
        {
            TyreBarriers->SetVisibility(false, false);
            TyreBarriers->SetCastShadow(false);
        }
    }
    if (!NaniteRes.bLoadedStructures && !Geo.Structures.Indices.IsEmpty())
    {
        Geo.Structures.Publish(VenueStructures, false, 0);
        VenueStructures->SetMaterial(0, SpaStructMat ? SpaStructMat : (SpaCoreMat ? SpaCoreMat : Surface));
    }

    // Visual-only S/F chequered line & 3D slope-conforming grid boxes in Section 1.
    if (!Geo.Trim.Indices.IsEmpty())
    {
        Geo.Trim.Publish(LandscapeMesh, false, 1);
        UMaterialInterface* GridPaintMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackGridPaint.M_TrackGridPaint"));
        LandscapeMesh->SetMaterial(1, GridPaintMat ? GridPaintMat : Surface);
    }

    // Spa P1.1: Batched zero-collision weathering & FIA runoff decals in Section 2 (M_SpaWeathering).
    FBatch SpaWeathering;
    BuildSpaWeathering(Survey, SpaWeathering);
    if (!SpaWeathering.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, SpaWeathering);
        SpaWeathering.Publish(LandscapeMesh, false, 2);
        UMaterialInterface* SpaWeatherMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaWeathering.M_SpaWeathering"));
        LandscapeMesh->SetMaterial(2, SpaWeatherMat ? SpaWeatherMat : Surface);
    }
    // Track 3.2A: Batched zero-collision FIA painted tarmac markings (DRS, SC, pit blend, track-limit & F1 pit boxes).
    {
        FBatch SpaMarkings;
        BuildSpaFiaMarkings(Survey, SpaMarkings);
        TourTrackPerf10::PublishFiaTarmacMarkingsComponent(
            *this, LandscapeMesh, TEXT("SpaFiaTarmacMarkings"), Survey, SpaMarkings, WetnessFieldTexture);
    }

    // Spa P1.2 & P1.3 (+ P2 terrain seating): Knockable FIA brake boards, Nanite ISM micro-furniture,
    // iconic Belgian Spa landmarks & lush Ardennes 3D conifer forest belts seated onto sculpted P2 terrain.
    FSpaSceneryStats SceneryStats;
    BuildSpaScenery(*this, Survey, SpaMask, TerrainEval, VenueStructures, KnockablePropPhysMat, KnockableProps, SceneryStats);
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);

    // Off-track sculpted Ardennes 3D terrain collision (Section 5, hidden) + visual fallback if no Nanite.
    TArray<int32> GroundSections;
    const FBatch& CollisionTerrain = !Geo.TerrainCollision.Indices.IsEmpty() ? Geo.TerrainCollision : Geo.Terrain;
    if (!CollisionTerrain.Indices.IsEmpty())
    {
        CollisionTerrain.Publish(LandscapeMesh, false, 5);
        LandscapeMesh->SetMeshSectionVisible(5, false);
        GroundSections.Add(5);
        if (!NaniteRes.bLoadedTerrain && !Geo.Terrain.Indices.IsEmpty())
        {
            Geo.Terrain.Publish(LandscapeMesh, false, 6);
            LandscapeMesh->SetMaterial(6, TerrainBoundMat);
        }
        if (!NaniteRes.bLoadedNearTerrain && !Geo.NearTerrain.Indices.IsEmpty())
        {
            Geo.NearTerrain.Publish(LandscapeMesh, false, 7);
            LandscapeMesh->SetMaterial(7, TerrainBoundMat);
        }
    }

    // Continuous 3D asphalt & raked Ardennes gravel runoff zones (Sections 8 & 9, zero seam from road edge).
    // Track 3.1 Wave 1: Populate Frenet UV2 on RunoffAsphalt so M_SpaRunoff inner band blends TrackWetnessField seamlessly.
    if (!Geo.RunoffAsphalt.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, Geo.RunoffAsphalt);
        Geo.RunoffAsphalt.Publish(LandscapeMesh, false, 8);
        LandscapeMesh->SetMaterial(8, RunoffBoundMat);
        GroundSections.Add(8);
    }
    if (!Geo.RunoffGravel.Indices.IsEmpty())
    {
        Geo.RunoffGravel.Publish(LandscapeMesh, false, 9);
        LandscapeMesh->SetMaterial(9, GravelBoundMat);
        GroundSections.Add(9);
    }

    // Track 3.1 Wave 1: Pure-visual NoCollision outer stretched horizon terrain skirt (+/-4.5 km) stitched
    // watertight to Spa/TerrainFallback.bin perimeter (eliminates aerial rectangular cutoff edge; TerrainFallback.bin untouched!).
    {
        FElevationFallbackGrid SpaGrid;
        if (LoadCircuitTerrainFallbackBin(FPaths::ProjectContentDir() / TEXT("Spa/TerrainFallback.bin"), SpaGrid))
        {
            FHorizonTerrainSkirtConfig SkirtCfg;
            SkirtCfg.OuterHalfExtentCm = 450000.0;
            SkirtCfg.RadialRings = 10;
            SkirtCfg.RidgeAmpCm = 3800.0;
            SkirtCfg.EastSlopeCm = 2200.0;
            SkirtCfg.WestSlopeCm = 1800.0;
            SkirtCfg.NorthSlopeCm = 2600.0;
            SkirtCfg.SouthSlopeCm = 1600.0;
            SkirtCfg.OuterColor = TrackPalette::SpaTerrainDeepForest;
            FBatch HorizonSkirt;
            BuildHorizonTerrainSkirt(SpaGrid, SkirtCfg, HorizonSkirt);
            if (!HorizonSkirt.Indices.IsEmpty())
            {
                auto* HorizonComp = NewObject<UProceduralMeshComponent>(this, TEXT("SpaHorizonTerrainSkirt"));
                HorizonComp->SetMobility(EComponentMobility::Static);
                HorizonComp->SetupAttachment(LandscapeMesh);
                HorizonComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                HorizonComp->SetGenerateOverlapEvents(false);
                HorizonComp->SetCanEverAffectNavigation(false);
                HorizonComp->SetCastShadow(false);
                HorizonComp->bVisibleInRayTracing = false;
                HorizonComp->bAffectDistanceFieldLighting = false;
                HorizonSkirt.Publish(HorizonComp, false, 0);
                HorizonComp->SetMaterial(0, TerrainBoundMat);
                HorizonComp->RegisterComponent();
                UE_LOG(LogTemp, Display, TEXT("TOUR Spa horizon terrain skirt built: tris=%d"), HorizonSkirt.Indices.Num() / 3);
            }
        }
    }

    // Track 3.1 Wave 1: Feathered M_VergeSkirt transition strips along Spa runoff/gravel-to-grass seams (NoCollision).
    {
        FBatch VergeSkirt;
        auto EvalSpaZ = [&](double X, double Y) -> double { return TerrainEval.EvalZCm(X, Y); };
        BuildBatchEdgeTransitionSkirts(Geo.RunoffAsphalt, false, SpaMask, EvalSpaZ, VergeSkirt);
        BuildBatchEdgeTransitionSkirts(Geo.RunoffGravel, true, SpaMask, EvalSpaZ, VergeSkirt);
        if (!VergeSkirt.Indices.IsEmpty())
        {
            auto* SkirtComp = NewObject<UProceduralMeshComponent>(this, TEXT("SpaVergeTransitionSkirts"));
            SkirtComp->SetMobility(EComponentMobility::Static);
            SkirtComp->SetupAttachment(LandscapeMesh);
            SkirtComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            SkirtComp->SetGenerateOverlapEvents(false);
            SkirtComp->SetCanEverAffectNavigation(false);
            SkirtComp->SetCastShadow(false);
            SkirtComp->bVisibleInRayTracing = false;
            SkirtComp->bAffectDistanceFieldLighting = false;
            VergeSkirt.Publish(SkirtComp, false, 0);
            UMaterialInterface* SkirtMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_VergeSkirt.M_VergeSkirt"));
            SkirtComp->SetMaterial(0, SkirtMat ? SkirtMat : TerrainBoundMat);
            SkirtComp->RegisterComponent();
            UE_LOG(LogTemp, Display, TEXT("TOUR Spa feathered verge transition skirts built: tris=%d"), VergeSkirt.Indices.Num() / 3);
        }
    }
    // Iconic classic Spa red-yellow 3D corrugated FIA kerbs (Section 10, collision enabled, M_SpaKerb).
    if (!Geo.Kerbs.Indices.IsEmpty())
    {
        Geo.Kerbs.Publish(LandscapeMesh, false, 10);
        LandscapeMesh->SetMaterial(10, SpaKerbMat ? SpaKerbMat : Surface);
        GroundSections.Add(10);
    }

    // Enable collision on all runoff, kerb & terrain sections right before final Road publish so Chaos cooks once.
    for (int32 Sec : GroundSections)
    {
        if (FProcMeshSection* Part = LandscapeMesh->GetProcMeshSection(Sec))
            Part->bEnableCollision = true;
    }

    Geo.Road.Publish(LandscapeMesh, true, 4);
    LandscapeMesh->SetMaterial(4, SpaAsphaltMat ? SpaAsphaltMat : Surface);

    // Build dynamic 3D FIA 5-pod red/green start gantry light bar suspended cleanly beneath SM_SpaStartGantry.
    if (Survey.NumSamples() > 0)
    {
        const int32 Row0 = 0;
        const FVector Forward2D = Survey.Along2D(Row0);
        const double Yaw0 = Forward2D.Rotation().Yaw;
        const FVector PodPos =
            SpaRoadOffsetSurface(Survey, Row0, 0.0, TourStartGantry::FConfig::SpaAnchorHeightCm)
            + Forward2D * TourStartGantry::FConfig::SpaAnchorForwardOffsetCm;
        BuildStartGantryLights(FTransform(FRotator(0.0, Yaw0, 0.0), PodPos, FVector::OneVector));
    }

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Spa P2 world built: length=%.1f m relief=%.1f m roadVerts=%d kerbVerts=%d runoffAsph=%d runoffGrav=%d armcoTris=%d tyreTris=%d nanite=(G:%d T:%d S:%d FarTer:%d NearTer:%d[%d tris]) groundMask=%dx%d"),
           Survey.LengthCm * 0.01, (Survey.MaxZCm - Survey.MinZCm) * 0.01,
           Geo.Road.Points.Num(), Geo.Kerbs.Points.Num(),
           Geo.RunoffAsphalt.Indices.Num() / 3, Geo.RunoffGravel.Indices.Num() / 3,
           Geo.Guardrails.Indices.Num() / 3, Geo.TyreBarriers.Indices.Num() / 3,
           NaniteRes.GuardrailTileCount, NaniteRes.TyreWallTileCount,
           NaniteRes.StructureTileCount, NaniteRes.TerrainTileCount,
           NaniteRes.NearTerrainTileCount, NaniteRes.NearTerrainTriCount,
           GroundMaskTexture ? GroundMaskTexture->GetSizeX() : 0,
           GroundMaskTexture ? GroundMaskTexture->GetSizeY() : 0);
}

void ATourTrack::BuildSuzukaWorld(const TourCircuit::FTourCircuitSurvey& Survey)
{
    using namespace TourCircuit;
    // Unify Suzuka onto the active 3x3 atmosphere recipe (respects Morning/Noon/Dusk & weather).
    UVolumetricCloudComponent* SuzukaClouds = FindComponentByClass<UVolumetricCloudComponent>();
    const bool bSuzukaCloudsVis = !SuzukaClouds || SuzukaClouds->IsVisible();
    FTourLookDev::ApplyTrackAtmosphere(GetWorld(), TourTrackRegistry::ETourCircuitId::SuzukaGP,
        FTourLookDev::GetActiveAtmosphere(), bSuzukaCloudsVis, {
            SunLight,
            FindComponentByClass<USkyAtmosphereComponent>(),
            FindComponentByClass<USkyLightComponent>(),
            FindComponentByClass<UExponentialHeightFogComponent>(),
            SuzukaClouds
        });

    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    UMaterialInterface* AsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt"));
    if (!AsphaltMat)
        AsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"));
    if (!AsphaltMat)
        AsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_Circuit.M_Circuit"));
    UMaterialInterface* KerbMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaKerb.M_SuzukaKerb"));
    if (!KerbMat)
        KerbMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"));
    if (!KerbMat)
        KerbMat = AsphaltMat;
    UMaterialInterface* RunoffMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaRunoff.M_SuzukaRunoff"));
    if (!RunoffMat)
        RunoffMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaRunoff.M_SpaRunoff"));
    UMaterialInterface* GravelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaGravel.M_SuzukaGravel"));
    if (!GravelMat)
        GravelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaGravel.M_SpaGravel"));
    UMaterialInterface* TerrainMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTerrain.M_SuzukaTerrain"));
    if (!TerrainMat)
        TerrainMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain"));
    UMaterialInterface* ArmcoMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaArmco.M_SuzukaArmco"));
    if (!ArmcoMat)
        ArmcoMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco"));
    UMaterialInterface* TyreMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTyreWall.M_SuzukaTyreWall"));
    if (!TyreMat)
        TyreMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaTyreWall.M_SpaTyreWall"));
    UMaterialInterface* StructMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaStructure.M_SuzukaStructure"));
    if (!StructMat)
        StructMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaStructure.M_SpaStructure"));

    LandscapeMesh->SetMaterial(0, Surface);
    Guardrails->SetMaterial(0, ArmcoMat ? ArmcoMat : Surface);
    TyreBarriers->SetMaterial(0, TyreMat ? TyreMat : Surface);

    ArmcoPhysMat = TourTrackCollision::CreateArmcoPhysMat(this);
    ConcreteWallPhysMat = TourTrackCollision::CreateConcreteWallPhysMat(this);
    TyreBarrierPhysMat = TourTrackCollision::CreateTyreBarrierPhysMat(this);
    KnockablePropPhysMat = TourTrackCollision::CreateKnockablePropPhysMat(this);
    Guardrails->SetPhysMaterialOverride(ArmcoPhysMat);
    TrackStructures->SetPhysMaterialOverride(ConcreteWallPhysMat);
    TyreBarriers->SetPhysMaterialOverride(TyreBarrierPhysMat);
    TyreStackCollision->SetPhysMaterialOverride(TyreBarrierPhysMat);

    // Load offline-cooked Suzuka Nanite tiles FIRST so we skip building redundant procedural
    // visual terrain/barrier/structure meshes whenever Nanite tiles are cooked & present!
    FSuzukaNaniteLoadResult NaniteRes;
    LoadSuzukaNaniteAssets(*this, VenueStructures, LandscapeMesh, NaniteRes);
    bGuardrailsUsingNanite = NaniteRes.bLoadedGuardrails;
    bTyreBarriersUsingNanite = NaniteRes.bLoadedTyreWalls;

    FSuzukaBuildGeometry Geo;
    FSuzukaGroundMask SuzukaMask;
    FSuzukaTerrainEvaluator TerrainEval;
    const bool bNeedVisualFallback = !(NaniteRes.bLoadedTerrain && NaniteRes.bLoadedNearTerrain);
    const FString FallbackRel(TEXT("Suzuka/TerrainFallback.bin"));
    const uint64 MaskHash = TourTrackCache::ComputeCircuitGroundMaskHash(
        TourTrackRegistry::ETourCircuitId::SuzukaGP, Survey, FallbackRel);
    const uint64 GeoHash = TourTrackCache::ComputeCircuitGeometryBuilderHash(
        TourTrackRegistry::ETourCircuitId::SuzukaGP, Survey, FallbackRel);
    bool bLoadedFromCache = false;
    TSharedPtr<const TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> CachedMask;

    if (!bNeedVisualFallback && !TourTrackCache::IsCacheDisabled())
    {
        CachedMask = TourTrackCache::FindInMemoryGroundMaskBundle(
            TourTrackRegistry::ETourCircuitId::SuzukaGP, MaskHash);
        if (!CachedMask.IsValid())
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> DiskMask =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            if (TourTrackCache::LoadGroundMaskBundle(TourTrackRegistry::ETourCircuitId::SuzukaGP, MaskHash, *DiskMask))
            {
                TourTrackCache::StoreInMemoryGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::SuzukaGP, MaskHash, DiskMask);
                CachedMask = DiskMask;
            }
        }
        TourTrackCache::FCachedCircuitGeometryBundle CachedGeo;
        if (CachedMask.IsValid()
            && TourTrackPerf10::IsCachedGroundMaskResolutionCompatible(*CachedMask)
            && TourTrackCache::LoadCircuitGeometryBundle(TourTrackRegistry::ETourCircuitId::SuzukaGP, GeoHash, CachedGeo)
            && !CachedGeo.Road.Indices.IsEmpty())
        {
            Geo.Road = MoveTemp(CachedGeo.Road);
            Geo.Kerbs = MoveTemp(CachedGeo.Kerbs);
            Geo.Trim = MoveTemp(CachedGeo.Trim);
            Geo.RunoffAsphalt = MoveTemp(CachedGeo.RunoffAsphalt);
            Geo.RunoffGravel = MoveTemp(CachedGeo.RunoffGravel);
            Geo.Guardrails = MoveTemp(CachedGeo.Guardrails);
            Geo.TyreBarriers = MoveTemp(CachedGeo.TyreBarriers);
            Geo.TerrainCollision = MoveTemp(CachedGeo.TerrainCollision);
            Geo.Structures = MoveTemp(CachedGeo.Structures);

            SuzukaMask.MinX = CachedMask->MinX;
            SuzukaMask.MinY = CachedMask->MinY;
            SuzukaMask.MaxX = CachedMask->MaxX;
            SuzukaMask.MaxY = CachedMask->MaxY;
            SuzukaMask.NX = CachedMask->NX;
            SuzukaMask.NY = CachedMask->NY;
            SuzukaMask.Flags = CachedMask->Flags;
            SuzukaMask.DistBorder = CachedMask->DistBorder;
            SuzukaMask.DistBarrier = CachedMask->DistBarrier;
            SuzukaMask.DistGravel = CachedMask->DistGravel;
            SuzukaMask.DistGrass = CachedMask->DistGrass;
            SuzukaMask.bBuilt = true;
            TerrainEval.Initialize(Survey, &SuzukaMask);
            GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
                this, TEXT("T_SuzukaGroundMask"), CachedMask->TexSize, CachedMask->TexPixels);
            GroundSurfaceGrid = MakeShared<FGroundSurfaceGrid>(CachedMask->SurfaceGrid);
            bLoadedFromCache = true;
            UE_LOG(LogTemp, Display, TEXT("TOUR Suzuka geometry + GroundMask (cache hit) %dx%d BGRA8"),
                CachedMask->TexSize, CachedMask->TexSize);
        }
    }

    if (!bLoadedFromCache)
    {
        BuildSuzukaGeometry(Survey, Geo, &SuzukaMask, &TerrainEval, bNeedVisualFallback);
        TArray<FColor> MaskPixels;
        SuzukaMask.BuildDistanceTexturePixels(MaskPixels);
        const int32 BuiltSuzMaskDim = TourTrackPerf10::InferSquarePixelDim(MaskPixels);
        GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
            this, TEXT("T_SuzukaGroundMask"), BuiltSuzMaskDim, MaskPixels);
        GroundSurfaceGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            SuzukaMask.MinX, SuzukaMask.MinY, FSuzukaGroundMask::CellCm,
            SuzukaMask.NX, SuzukaMask.NY, SuzukaMask.Flags,
            FSuzukaGroundMask::FlagPaved, FSuzukaGroundMask::FlagGravel);

        if (!bNeedVisualFallback && !TourTrackCache::IsCacheDisabled() && SuzukaMask.bBuilt && BuiltSuzMaskDim > 0)
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> SaveMask =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            SaveMask->MinX = SuzukaMask.MinX;
            SaveMask->MinY = SuzukaMask.MinY;
            SaveMask->MaxX = SuzukaMask.MaxX;
            SaveMask->MaxY = SuzukaMask.MaxY;
            SaveMask->NX = SuzukaMask.NX;
            SaveMask->NY = SuzukaMask.NY;
            SaveMask->Flags = SuzukaMask.Flags;
            SaveMask->DistBorder = SuzukaMask.DistBorder;
            SaveMask->DistBarrier = SuzukaMask.DistBarrier;
            SaveMask->DistGravel = SuzukaMask.DistGravel;
            SaveMask->DistGrass = SuzukaMask.DistGrass;
            if (GroundSurfaceGrid.IsValid()) SaveMask->SurfaceGrid = *GroundSurfaceGrid;
            SaveMask->TexSize = BuiltSuzMaskDim;
            SaveMask->TexPixels = MoveTemp(MaskPixels);
            TourTrackCache::StoreInMemoryGroundMaskBundle(
                TourTrackRegistry::ETourCircuitId::SuzukaGP, MaskHash, SaveMask);

            TSharedRef<TourTrackCache::FCachedCircuitGeometryBundle, ESPMode::ThreadSafe> SaveGeo =
                MakeShared<TourTrackCache::FCachedCircuitGeometryBundle, ESPMode::ThreadSafe>();
            SaveGeo->Road = Geo.Road;
            SaveGeo->Kerbs = Geo.Kerbs;
            SaveGeo->Trim = Geo.Trim;
            SaveGeo->RunoffAsphalt = Geo.RunoffAsphalt;
            SaveGeo->RunoffGravel = Geo.RunoffGravel;
            SaveGeo->Guardrails = Geo.Guardrails;
            SaveGeo->TyreBarriers = Geo.TyreBarriers;
            SaveGeo->TerrainCollision = Geo.TerrainCollision;
            if (!NaniteRes.bLoadedStructures) SaveGeo->Structures = Geo.Structures;

            Async(EAsyncExecution::ThreadPool, [SaveMask, SaveGeo, MaskHash, GeoHash]()
            {
                TourTrackCache::SaveGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::SuzukaGP, MaskHash, *SaveMask);
                TourTrackCache::SaveCircuitGeometryBundle(
                    TourTrackRegistry::ETourCircuitId::SuzukaGP, GeoHash, *SaveGeo);
            });
        }
    }

    const FLinearColor MaskBounds = SuzukaMask.DistanceTextureBounds();
    GroundMaskBounds = MaskBounds;
    auto BindSuzukaGroundMask = [&](UMaterialInterface* BaseMat) -> UMaterialInterface*
    {
        if (!BaseMat || !GroundMaskTexture) return BaseMat;
        auto* MID = UMaterialInstanceDynamic::Create(BaseMat, this);
        MID->SetTextureParameterValue(TEXT("GroundMask"), GroundMaskTexture);
        MID->SetVectorParameterValue(TEXT("GroundMaskBounds"), MaskBounds);
        if (WetnessFieldTexture)
        {
            MID->SetTextureParameterValue(TEXT("TrackWetnessField"), WetnessFieldTexture);
        }
        return MID;
    };
    UMaterialInterface* TerrainBoundMat = TerrainMat ? BindSuzukaGroundMask(TerrainMat) : Surface;
    UMaterialInterface* RunoffBoundMat = RunoffMat ? BindSuzukaGroundMask(RunoffMat) : Surface;
    UMaterialInterface* GravelBoundMat = GravelMat ? BindSuzukaGroundMask(GravelMat) : Surface;

    // Bind live 2048x2048 GroundMask Height-Lerp MID onto every cooked Suzuka Nanite far & near terrain tile,
    // and ensure Suzuka PBR materials are applied across all Nanite barrier & crossover bridge tiles.
    for (UStaticMeshComponent* Comp : NaniteRes.TerrainComponents)
    {
        if (Comp && TerrainBoundMat) Comp->SetMaterial(0, TerrainBoundMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.NearTerrainComponents)
    {
        if (Comp && TerrainBoundMat) Comp->SetMaterial(0, TerrainBoundMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.GuardrailComponents)
    {
        if (Comp && ArmcoMat) Comp->SetMaterial(0, ArmcoMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.TyreWallComponents)
    {
        if (Comp && TyreMat) Comp->SetMaterial(0, TyreMat);
    }
    for (UStaticMeshComponent* Comp : NaniteRes.StructureComponents)
    {
        if (Comp && StructMat) Comp->SetMaterial(0, StructMat);
    }
    // P1.0-C1: Enforce fixed-function Nanite WPO disable across all baked Suzuka Nanite tiles & scenery ISMs.
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);

    // Publish watertight Chaos barrier collision meshes; hide procedural visuals when Nanite tiles replace them.
    if (!Geo.Guardrails.Indices.IsEmpty())
    {
        Geo.Guardrails.Publish(Guardrails, true, 0);
        Guardrails->SetMaterial(0, ArmcoMat ? ArmcoMat : Surface);
        if (bGuardrailsUsingNanite)
        {
            Guardrails->SetVisibility(false, false);
            Guardrails->SetCastShadow(false);
        }
    }
    if (!Geo.TyreBarriers.Indices.IsEmpty())
    {
        Geo.TyreBarriers.Publish(TyreBarriers, true, 0);
        TyreBarriers->SetMaterial(0, TyreMat ? TyreMat : Surface);
        if (bTyreBarriersUsingNanite)
        {
            TyreBarriers->SetVisibility(false, false);
            TyreBarriers->SetCastShadow(false);
        }
    }
    // Publish shadow-casting 3D Crossover Bridge box-girder, abutments & retaining walls when not using Nanite
    if (!NaniteRes.bLoadedStructures && !Geo.Structures.Indices.IsEmpty())
    {
        Geo.Structures.Publish(VenueStructures, false, 0);
        VenueStructures->SetMaterial(0, StructMat ? StructMat : Surface);
    }

    // Visual-only downhill S/F chequered line & 20 FIA starting grid boxes (Section 1)
    if (!Geo.Trim.Indices.IsEmpty())
    {
        Geo.Trim.Publish(LandscapeMesh, false, 1);
        UMaterialInterface* GridPaintMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackGridPaint.M_TrackGridPaint"));
        LandscapeMesh->SetMaterial(1, GridPaintMat ? GridPaintMat : Surface);
    }

    // Suzuka Wave 2: Batched zero-collision surface weathering & FIA runoff decals in Section 2 (M_SuzukaWeathering)
    FBatch SuzukaWeathering;
    BuildSuzukaWeathering(Survey, SuzukaWeathering);
    if (!SuzukaWeathering.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, SuzukaWeathering);
        SuzukaWeathering.Publish(LandscapeMesh, false, 2);
        UMaterialInterface* WeatherMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaWeathering.M_SuzukaWeathering"));
        LandscapeMesh->SetMaterial(2, WeatherMat ? WeatherMat : Surface);
    }
    // Track 3.2A: Batched zero-collision FIA painted tarmac markings (DRS, SC, pit blend, track-limit & pit boxes).
    {
        FBatch SuzukaMarkings;
        BuildSuzukaFiaMarkings(Survey, SuzukaMarkings);
        TourTrackPerf10::PublishFiaTarmacMarkingsComponent(
            *this, LandscapeMesh, TEXT("SuzukaFiaTarmacMarkings"), Survey, SuzukaMarkings, WetnessFieldTexture);
    }

    // Suzuka Wave 2: Hero Static Nanite Ferris Wheel, FIA Pit Building, Race Control Tower,
    // Main/Casio/Hairpin/Spoon Grandstands, Crossover Bridge Sponsor Arch & Catch Fence,
    // knockable brake boards & <= 7,500 Japanese Autumn Afternoon Cedars/Pines/Maples!
    FSuzukaSceneryStats SceneryStats;
    BuildSuzukaScenery(*this, Survey, SuzukaMask, TerrainEval, VenueStructures, KnockablePropPhysMat, KnockableProps, SceneryStats);
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);

    // Off-track overpass-excluded sculpted terrain (Section 5 hidden collision; Sections 6 & 7 visual fallback if no Nanite)
    TArray<int32> GroundSections;
    const FBatch& CollisionTerrain = !Geo.TerrainCollision.Indices.IsEmpty() ? Geo.TerrainCollision : Geo.Terrain;
    if (!CollisionTerrain.Indices.IsEmpty())
    {
        CollisionTerrain.Publish(LandscapeMesh, false, 5);
        LandscapeMesh->SetMeshSectionVisible(5, false);
        GroundSections.Add(5);
        if (!NaniteRes.bLoadedTerrain && !Geo.Terrain.Indices.IsEmpty())
        {
            Geo.Terrain.Publish(LandscapeMesh, false, 6);
            LandscapeMesh->SetMaterial(6, TerrainBoundMat);
        }
        if (!NaniteRes.bLoadedNearTerrain && !Geo.NearTerrain.Indices.IsEmpty())
        {
            Geo.NearTerrain.Publish(LandscapeMesh, false, 7);
            LandscapeMesh->SetMaterial(7, TerrainBoundMat);
        }
    }

    // Continuous 3D paved FIA runoff aprons (Sec 8) & 14 gravel traps (Sec 9)
    // Track 3.1 Wave 1: Populate Frenet UV2 on RunoffAsphalt so M_SuzukaRunoff inner band blends TrackWetnessField seamlessly.
    if (!Geo.RunoffAsphalt.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, Geo.RunoffAsphalt);
        Geo.RunoffAsphalt.Publish(LandscapeMesh, false, 8);
        LandscapeMesh->SetMaterial(8, RunoffBoundMat);
        GroundSections.Add(8);
    }
    if (!Geo.RunoffGravel.Indices.IsEmpty())
    {
        Geo.RunoffGravel.Publish(LandscapeMesh, false, 9);
        LandscapeMesh->SetMaterial(9, GravelBoundMat);
        GroundSections.Add(9);
    }

    // Track 3.1 Wave 1: Pure-visual NoCollision outer stretched horizon terrain skirt (+/-4.5 km) stitched
    // watertight to Suzuka/TerrainFallback.bin perimeter (eliminates aerial rectangular cutoff edge; TerrainFallback.bin untouched!).
    {
        FElevationFallbackGrid SuzukaGrid;
        if (LoadCircuitTerrainFallbackBin(FPaths::ProjectContentDir() / TEXT("Suzuka/TerrainFallback.bin"), SuzukaGrid))
        {
            FHorizonTerrainSkirtConfig SkirtCfg;
            SkirtCfg.OuterHalfExtentCm = 450000.0;
            SkirtCfg.RadialRings = 10;
            SkirtCfg.RidgeAmpCm = 2400.0;
            SkirtCfg.EastSlopeCm = -1200.0; // Gentle slope toward Ise Bay east
            SkirtCfg.WestSlopeCm = 4200.0;  // Rising Mie hills / Suzuka Mountains west
            SkirtCfg.NorthSlopeCm = 1400.0;
            SkirtCfg.SouthSlopeCm = 600.0;
            SkirtCfg.OuterColor = TrackPalette::SuzukaTerrainHillside;
            FBatch HorizonSkirt;
            BuildHorizonTerrainSkirt(SuzukaGrid, SkirtCfg, HorizonSkirt);
            if (!HorizonSkirt.Indices.IsEmpty())
            {
                auto* HorizonComp = NewObject<UProceduralMeshComponent>(this, TEXT("SuzukaHorizonTerrainSkirt"));
                HorizonComp->SetMobility(EComponentMobility::Static);
                HorizonComp->SetupAttachment(LandscapeMesh);
                HorizonComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                HorizonComp->SetGenerateOverlapEvents(false);
                HorizonComp->SetCanEverAffectNavigation(false);
                HorizonComp->SetCastShadow(false);
                HorizonComp->bVisibleInRayTracing = false;
                HorizonComp->bAffectDistanceFieldLighting = false;
                HorizonSkirt.Publish(HorizonComp, false, 0);
                HorizonComp->SetMaterial(0, TerrainBoundMat);
                HorizonComp->RegisterComponent();
                UE_LOG(LogTemp, Display, TEXT("TOUR Suzuka horizon terrain skirt built: tris=%d"), HorizonSkirt.Indices.Num() / 3);
            }
        }
    }

    // Track 3.1 Wave 1: Feathered M_VergeSkirt transition strips along Suzuka runoff/gravel-to-grass seams (NoCollision).
    {
        FBatch VergeSkirt;
        auto EvalSuzZ = [&](double X, double Y) -> double { return TerrainEval.EvalZCm(X, Y); };
        BuildBatchEdgeTransitionSkirts(Geo.RunoffAsphalt, false, SuzukaMask, EvalSuzZ, VergeSkirt);
        BuildBatchEdgeTransitionSkirts(Geo.RunoffGravel, true, SuzukaMask, EvalSuzZ, VergeSkirt);
        if (!VergeSkirt.Indices.IsEmpty())
        {
            auto* SkirtComp = NewObject<UProceduralMeshComponent>(this, TEXT("SuzukaVergeTransitionSkirts"));
            SkirtComp->SetMobility(EComponentMobility::Static);
            SkirtComp->SetupAttachment(LandscapeMesh);
            SkirtComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            SkirtComp->SetGenerateOverlapEvents(false);
            SkirtComp->SetCanEverAffectNavigation(false);
            SkirtComp->SetCastShadow(false);
            SkirtComp->bVisibleInRayTracing = false;
            SkirtComp->bAffectDistanceFieldLighting = false;
            VergeSkirt.Publish(SkirtComp, false, 0);
            UMaterialInterface* SkirtMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_VergeSkirt.M_VergeSkirt"));
            SkirtComp->SetMaterial(0, SkirtMat ? SkirtMat : TerrainBoundMat);
            SkirtComp->RegisterComponent();
            UE_LOG(LogTemp, Display, TEXT("TOUR Suzuka feathered verge transition skirts built: tris=%d"), VergeSkirt.Indices.Num() / 3);
        }
    }
    // Suzuka crimson-red & off-white 3D corrugated FIA kerbs (Sec 10, PeakHeight <= 4.95 cm)
    if (!Geo.Kerbs.Indices.IsEmpty())
    {
        Geo.Kerbs.Publish(LandscapeMesh, false, 10);
        LandscapeMesh->SetMaterial(10, KerbMat ? KerbMat : Surface);
        GroundSections.Add(10);
    }

    // Enable collision on all off-road, runoff, gravel & kerb sections before final Road publish (1 Chaos cook!)
    for (int32 Sec : GroundSections)
    {
        if (FProcMeshSection* Part = LandscapeMesh->GetProcMeshSection(Sec))
            Part->bEnableCollision = true;
    }

    Geo.Road.Publish(LandscapeMesh, true, 4);
    LandscapeMesh->SetMaterial(4, AsphaltMat ? AsphaltMat : Surface);

    // Build dynamic 3D FIA 5-pod red/green start gantry lights mounted beneath SM_SuzukaStartGantry
    if (Survey.NumSamples() > 0)
    {
        const int32 Row0 = 0;
        const FVector Forward2D = Survey.Along2D(Row0);
        const double Yaw0 = Forward2D.Rotation().Yaw;
        const FVector PodPos =
            SuzukaRoadOffsetSurface(Survey, Row0, 0.0, TourStartGantry::FConfig::SuzukaAnchorHeightCm)
            + Forward2D * TourStartGantry::FConfig::SuzukaAnchorForwardOffsetCm;
        BuildStartGantryLights(FTransform(FRotator(0.0, Yaw0, 0.0), PodPos, FVector::OneVector));
    }

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Suzuka Wave 2 world built: length=%.1f m relief=%.1f m roadVerts=%d kerbVerts=%d runoffAsph=%d runoffGrav=%d armcoTris=%d tyreTris=%d nanite=(G:%d T:%d S:%d FarTer:%d NearTer:%d[%d tris]) landmarks=%d ferris=%d trees=%d groundMask=%dx%d cacheHit=%d"),
           Survey.LengthCm * 0.01, (Survey.MaxZCm - Survey.MinZCm) * 0.01,
           Geo.Road.Points.Num(), Geo.Kerbs.Points.Num(),
           Geo.RunoffAsphalt.Indices.Num() / 3, Geo.RunoffGravel.Indices.Num() / 3,
           Geo.Guardrails.Indices.Num() / 3, Geo.TyreBarriers.Indices.Num() / 3,
           NaniteRes.GuardrailTileCount, NaniteRes.TyreWallTileCount,
           NaniteRes.StructureTileCount, NaniteRes.TerrainTileCount,
           NaniteRes.NearTerrainTileCount, NaniteRes.NearTerrainTriCount,
           SceneryStats.Landmarks, SceneryStats.FerrisWheels, SceneryStats.TotalTrees(),
           GroundMaskTexture ? GroundMaskTexture->GetSizeX() : 0,
           GroundMaskTexture ? GroundMaskTexture->GetSizeY() : 0,
           bLoadedFromCache ? 1 : 0);
}

void ATourTrack::BuildMonzaWorld(const TourCircuit::FTourCircuitSurvey& Survey)
{
    using namespace TourCircuit;
    UVolumetricCloudComponent* MonzaClouds = FindComponentByClass<UVolumetricCloudComponent>();
    const bool bMonzaCloudsVis = !MonzaClouds || MonzaClouds->IsVisible();
    FTourLookDev::ApplyTrackAtmosphere(GetWorld(), TourTrackRegistry::ETourCircuitId::MonzaGP,
        FTourLookDev::GetActiveAtmosphere(), bMonzaCloudsVis, {
            SunLight,
            FindComponentByClass<USkyAtmosphereComponent>(),
            FindComponentByClass<USkyLightComponent>(),
            FindComponentByClass<UExponentialHeightFogComponent>(),
            MonzaClouds
        });

    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    UMaterialInterface* AsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt"));
    if (!AsphaltMat)
        AsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"));
    if (!AsphaltMat)
        AsphaltMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_Circuit.M_Circuit"));
    UMaterialInterface* KerbMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaKerb.M_MonzaKerb"));
    if (!KerbMat)
        KerbMat = AsphaltMat;
    UMaterialInterface* RunoffMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaRunoff.M_MonzaRunoff"));
    if (!RunoffMat)
        RunoffMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaRunoff.M_SpaRunoff"));
    UMaterialInterface* GravelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaGravel.M_MonzaGravel"));
    if (!GravelMat)
        GravelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaGravel.M_SpaGravel"));
    UMaterialInterface* TerrainMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaTerrain.M_MonzaTerrain"));
    if (!TerrainMat)
        TerrainMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain"));
    UMaterialInterface* ArmcoMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaArmco.M_MonzaArmco"));
    if (!ArmcoMat)
        ArmcoMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco"));
    UMaterialInterface* TyreMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaTyreWall.M_MonzaTyreWall"));
    if (!TyreMat)
        TyreMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaTyreWall.M_SpaTyreWall"));
    UMaterialInterface* StructMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaStructure.M_MonzaStructure"));
    if (!StructMat)
        StructMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaStructure.M_SpaStructure"));

    LandscapeMesh->SetMaterial(0, Surface);
    Guardrails->SetMaterial(0, ArmcoMat ? ArmcoMat : Surface);
    TyreBarriers->SetMaterial(0, TyreMat ? TyreMat : Surface);

    ArmcoPhysMat = TourTrackCollision::CreateArmcoPhysMat(this);
    ConcreteWallPhysMat = TourTrackCollision::CreateConcreteWallPhysMat(this);
    TyreBarrierPhysMat = TourTrackCollision::CreateTyreBarrierPhysMat(this);
    KnockablePropPhysMat = TourTrackCollision::CreateKnockablePropPhysMat(this);
    Guardrails->SetPhysMaterialOverride(ArmcoPhysMat);
    TrackStructures->SetPhysMaterialOverride(ConcreteWallPhysMat);
    TrackStructures->ComponentTags.AddUnique(TourTrackCollision::TagConcreteBarrier);
    TyreBarriers->SetPhysMaterialOverride(TyreBarrierPhysMat);
    TyreBarriers->ComponentTags.AddUnique(TourTrackCollision::TagTyreBarrier);
    TyreStackCollision->SetPhysMaterialOverride(TyreBarrierPhysMat);

    FMonzaNaniteLoadResult NaniteRes;
    LoadMonzaNaniteAssets(*this, VenueStructures, LandscapeMesh, NaniteRes);
    bGuardrailsUsingNanite = NaniteRes.bLoadedGuardrails;
    bTyreBarriersUsingNanite = NaniteRes.bLoadedTyreWalls;

    FMonzaBuildGeometry Geo;
    FMonzaGroundMask MonzaMask;
    FMonzaTerrainEvaluator TerrainEval;
    const bool bNeedVisualFallback = !(NaniteRes.bLoadedTerrain && NaniteRes.bLoadedNearTerrain);
    const FString FallbackRel(TEXT("Monza/TerrainFallback.bin"));
    const uint64 MaskHash = TourTrackCache::ComputeCircuitGroundMaskHash(
        TourTrackRegistry::ETourCircuitId::MonzaGP, Survey, FallbackRel);
    const uint64 GeoHash = TourTrackCache::ComputeCircuitGeometryBuilderHash(
        TourTrackRegistry::ETourCircuitId::MonzaGP, Survey, FallbackRel);
    bool bLoadedFromCache = false;
    TSharedPtr<const TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> CachedMask;

    if (!bNeedVisualFallback && !TourTrackCache::IsCacheDisabled())
    {
        CachedMask = TourTrackCache::FindInMemoryGroundMaskBundle(
            TourTrackRegistry::ETourCircuitId::MonzaGP, MaskHash);
        if (!CachedMask.IsValid())
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> DiskMask =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            if (TourTrackCache::LoadGroundMaskBundle(TourTrackRegistry::ETourCircuitId::MonzaGP, MaskHash, *DiskMask))
            {
                TourTrackCache::StoreInMemoryGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::MonzaGP, MaskHash, DiskMask);
                CachedMask = DiskMask;
            }
        }
        TourTrackCache::FCachedCircuitGeometryBundle CachedGeo;
        if (CachedMask.IsValid()
            && TourTrackPerf10::IsCachedGroundMaskResolutionCompatible(*CachedMask)
            && TourTrackCache::LoadCircuitGeometryBundle(TourTrackRegistry::ETourCircuitId::MonzaGP, GeoHash, CachedGeo)
            && !CachedGeo.Road.Indices.IsEmpty())
        {
            Geo.Road = MoveTemp(CachedGeo.Road);
            Geo.Kerbs = MoveTemp(CachedGeo.Kerbs);
            Geo.Trim = MoveTemp(CachedGeo.Trim);
            Geo.RunoffAsphalt = MoveTemp(CachedGeo.RunoffAsphalt);
            Geo.RunoffGravel = MoveTemp(CachedGeo.RunoffGravel);
            Geo.Guardrails = MoveTemp(CachedGeo.Guardrails);
            Geo.TyreBarriers = MoveTemp(CachedGeo.TyreBarriers);
            Geo.TerrainCollision = MoveTemp(CachedGeo.TerrainCollision);
            Geo.Structures = MoveTemp(CachedGeo.Structures);

            MonzaMask.MinX = CachedMask->MinX;
            MonzaMask.MinY = CachedMask->MinY;
            MonzaMask.MaxX = CachedMask->MaxX;
            MonzaMask.MaxY = CachedMask->MaxY;
            MonzaMask.NX = CachedMask->NX;
            MonzaMask.NY = CachedMask->NY;
            MonzaMask.Flags = CachedMask->Flags;
            MonzaMask.DistBorder = CachedMask->DistBorder;
            MonzaMask.DistBarrier = CachedMask->DistBarrier;
            MonzaMask.DistGravel = CachedMask->DistGravel;
            MonzaMask.DistGrass = CachedMask->DistGrass;
            MonzaMask.bBuilt = true;
            TerrainEval.Initialize(Survey, &MonzaMask);
            GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
                this, TEXT("T_MonzaGroundMask"), CachedMask->TexSize, CachedMask->TexPixels);
            GroundSurfaceGrid = MakeShared<FGroundSurfaceGrid>(CachedMask->SurfaceGrid);
            bLoadedFromCache = true;
            UE_LOG(LogTemp, Display, TEXT("TOUR Monza geometry + GroundMask (cache hit) %dx%d BGRA8"),
                CachedMask->TexSize, CachedMask->TexSize);
        }
    }

    if (!bLoadedFromCache)
    {
        BuildMonzaGeometry(Survey, Geo, &MonzaMask, &TerrainEval, bNeedVisualFallback);
        TArray<FColor> MaskPixels;
        MonzaMask.BuildDistanceTexturePixels(MaskPixels);
        const int32 BuiltMonzaMaskDim = TourTrackPerf10::InferSquarePixelDim(MaskPixels);
        GroundMaskTexture = TourTrackCache::CreateGroundMaskTextureFromPixels(
            this, TEXT("T_MonzaGroundMask"), BuiltMonzaMaskDim, MaskPixels);
        GroundSurfaceGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            MonzaMask.MinX, MonzaMask.MinY, FMonzaGroundMask::CellCm,
            MonzaMask.NX, MonzaMask.NY, MonzaMask.Flags,
            FMonzaGroundMask::FlagPaved, FMonzaGroundMask::FlagGravel);

        if (!bNeedVisualFallback && !TourTrackCache::IsCacheDisabled() && MonzaMask.bBuilt && BuiltMonzaMaskDim > 0)
        {
            TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> SaveMask =
                MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
            SaveMask->MinX = MonzaMask.MinX;
            SaveMask->MinY = MonzaMask.MinY;
            SaveMask->MaxX = MonzaMask.MaxX;
            SaveMask->MaxY = MonzaMask.MaxY;
            SaveMask->NX = MonzaMask.NX;
            SaveMask->NY = MonzaMask.NY;
            SaveMask->Flags = MonzaMask.Flags;
            SaveMask->DistBorder = MonzaMask.DistBorder;
            SaveMask->DistBarrier = MonzaMask.DistBarrier;
            SaveMask->DistGravel = MonzaMask.DistGravel;
            SaveMask->DistGrass = MonzaMask.DistGrass;
            if (GroundSurfaceGrid.IsValid()) SaveMask->SurfaceGrid = *GroundSurfaceGrid;
            SaveMask->TexSize = BuiltMonzaMaskDim;
            SaveMask->TexPixels = MoveTemp(MaskPixels);
            TourTrackCache::StoreInMemoryGroundMaskBundle(
                TourTrackRegistry::ETourCircuitId::MonzaGP, MaskHash, SaveMask);

            TSharedRef<TourTrackCache::FCachedCircuitGeometryBundle, ESPMode::ThreadSafe> SaveGeo =
                MakeShared<TourTrackCache::FCachedCircuitGeometryBundle, ESPMode::ThreadSafe>();
            SaveGeo->Road = Geo.Road;
            SaveGeo->Kerbs = Geo.Kerbs;
            SaveGeo->Trim = Geo.Trim;
            SaveGeo->RunoffAsphalt = Geo.RunoffAsphalt;
            SaveGeo->RunoffGravel = Geo.RunoffGravel;
            SaveGeo->Guardrails = Geo.Guardrails;
            SaveGeo->TyreBarriers = Geo.TyreBarriers;
            SaveGeo->TerrainCollision = Geo.TerrainCollision;
            if (!NaniteRes.bLoadedStructures) SaveGeo->Structures = Geo.Structures;

            Async(EAsyncExecution::ThreadPool, [SaveMask, SaveGeo, MaskHash, GeoHash]()
            {
                TourTrackCache::SaveGroundMaskBundle(
                    TourTrackRegistry::ETourCircuitId::MonzaGP, MaskHash, *SaveMask);
                TourTrackCache::SaveCircuitGeometryBundle(
                    TourTrackRegistry::ETourCircuitId::MonzaGP, GeoHash, *SaveGeo);
            });
        }
    }

    // Strictly <= 3 runtime MIDs (Terrain, Runoff, Gravel)
    const FLinearColor MaskBounds = MonzaMask.DistanceTextureBounds();
    GroundMaskBounds = MaskBounds;
    auto BindMonzaGroundMask = [&](UMaterialInterface* BaseMat) -> UMaterialInterface*
    {
        if (!BaseMat || !GroundMaskTexture) return BaseMat;
        auto* MID = UMaterialInstanceDynamic::Create(BaseMat, this);
        MID->SetTextureParameterValue(TEXT("GroundMask"), GroundMaskTexture);
        MID->SetVectorParameterValue(TEXT("GroundMaskBounds"), MaskBounds);
        if (WetnessFieldTexture)
        {
            MID->SetTextureParameterValue(TEXT("TrackWetnessField"), WetnessFieldTexture);
        }
        return MID;
    };
    UMaterialInterface* TerrainBoundMat = TerrainMat ? BindMonzaGroundMask(TerrainMat) : Surface;
    UMaterialInterface* RunoffBoundMat  = RunoffMat  ? BindMonzaGroundMask(RunoffMat)  : Surface;
    UMaterialInterface* GravelBoundMat  = GravelMat  ? BindMonzaGroundMask(GravelMat)  : Surface;

    for (UStaticMeshComponent* Comp : NaniteRes.TerrainComponents)
        if (Comp && TerrainBoundMat) Comp->SetMaterial(0, TerrainBoundMat);
    for (UStaticMeshComponent* Comp : NaniteRes.NearTerrainComponents)
        if (Comp && TerrainBoundMat) Comp->SetMaterial(0, TerrainBoundMat);
    for (UStaticMeshComponent* Comp : NaniteRes.GuardrailComponents)
        if (Comp && ArmcoMat) Comp->SetMaterial(0, ArmcoMat);
    for (UStaticMeshComponent* Comp : NaniteRes.TyreWallComponents)
        if (Comp && TyreMat) Comp->SetMaterial(0, TyreMat);
    for (UStaticMeshComponent* Comp : NaniteRes.StructureComponents)
        if (Comp && StructMat) Comp->SetMaterial(0, StructMat);
    // P1.0-C1: Enforce fixed-function Nanite WPO disable across all baked Monza Nanite tiles & scenery ISMs.
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);

    // Publish watertight Chaos collision meshes (Armco, TyreBarriers, Concrete pit/viaduct walls)
    if (!Geo.Guardrails.Indices.IsEmpty())
    {
        Geo.Guardrails.Publish(Guardrails, true, 0);
        Guardrails->SetMaterial(0, ArmcoMat ? ArmcoMat : Surface);
        if (bGuardrailsUsingNanite)
        {
            Guardrails->SetVisibility(false, false);
            Guardrails->SetCastShadow(false);
        }
    }
    if (!Geo.TyreBarriers.Indices.IsEmpty())
    {
        Geo.TyreBarriers.Publish(TyreBarriers, true, 0);
        TyreBarriers->SetMaterial(0, TyreMat ? TyreMat : Surface);
        if (bTyreBarriersUsingNanite)
        {
            TyreBarriers->SetVisibility(false, false);
            TyreBarriers->SetCastShadow(false);
        }
    }
    if (!Geo.Structures.Indices.IsEmpty())
    {
        Geo.Structures.Publish(TrackStructures, true, 0);
        TrackStructures->SetMaterial(0, StructMat ? StructMat : Surface);
        if (NaniteRes.bLoadedStructures)
        {
            TrackStructures->SetVisibility(false, false);
            TrackStructures->SetCastShadow(false);
        }
    }

    if (!Geo.Trim.Indices.IsEmpty())
    {
        Geo.Trim.Publish(LandscapeMesh, false, 1);
        UMaterialInterface* GridPaintMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackGridPaint.M_TrackGridPaint"));
        LandscapeMesh->SetMaterial(1, GridPaintMat ? GridPaintMat : Surface);
    }

    FBatch MonzaWeathering;
    BuildMonzaWeathering(Survey, MonzaWeathering);
    if (!MonzaWeathering.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, MonzaWeathering);
        MonzaWeathering.Publish(LandscapeMesh, false, 2);
        UMaterialInterface* WeatherMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaWeathering.M_MonzaWeathering"));
        LandscapeMesh->SetMaterial(2, WeatherMat ? WeatherMat : Surface);
    }
    // Track 3.2A: Batched zero-collision FIA painted tarmac markings (DRS, SC, pit blend, T1 slalom & pit boxes).
    {
        FBatch MonzaMarkings;
        BuildMonzaFiaMarkings(Survey, MonzaMarkings);
        TourTrackPerf10::PublishFiaTarmacMarkingsComponent(
            *this, LandscapeMesh, TEXT("MonzaFiaTarmacMarkings"), Survey, MonzaMarkings, WetnessFieldTexture);
    }

    FMonzaSceneryStats SceneryStats;
    BuildMonzaScenery(*this, Survey, MonzaMask, TerrainEval, VenueStructures, KnockablePropPhysMat, KnockableProps, SceneryStats);
    TourTrackPerf10::ApplyFixedFunctionNaniteWpoToTrackComponents(this);

    TArray<int32> GroundSections;
    const FBatch& CollisionTerrain = !Geo.TerrainCollision.Indices.IsEmpty() ? Geo.TerrainCollision : Geo.Terrain;
    if (!CollisionTerrain.Indices.IsEmpty())
    {
        CollisionTerrain.Publish(LandscapeMesh, false, 5);
        LandscapeMesh->SetMeshSectionVisible(5, false);
        GroundSections.Add(5);
        if (!NaniteRes.bLoadedTerrain && !Geo.Terrain.Indices.IsEmpty())
        {
            Geo.Terrain.Publish(LandscapeMesh, false, 6);
            LandscapeMesh->SetMaterial(6, TerrainBoundMat);
        }
        if (!NaniteRes.bLoadedNearTerrain && !Geo.NearTerrain.Indices.IsEmpty())
        {
            Geo.NearTerrain.Publish(LandscapeMesh, false, 7);
            LandscapeMesh->SetMaterial(7, TerrainBoundMat);
        }
    }

    // Track 3.1 Wave 1: Populate Frenet UV2 on RunoffAsphalt so M_MonzaRunoff inner band blends TrackWetnessField seamlessly.
    if (!Geo.RunoffAsphalt.Indices.IsEmpty())
    {
        TourWetness::PopulateBatchFrenetUV2(Survey, Geo.RunoffAsphalt);
        Geo.RunoffAsphalt.Publish(LandscapeMesh, false, 8);
        LandscapeMesh->SetMaterial(8, RunoffBoundMat);
        GroundSections.Add(8);
    }
    if (!Geo.RunoffGravel.Indices.IsEmpty())
    {
        Geo.RunoffGravel.Publish(LandscapeMesh, false, 9);
        LandscapeMesh->SetMaterial(9, GravelBoundMat);
        GroundSections.Add(9);
    }

    // Track 3.2A Monza Parity: Pure-visual NoCollision outer stretched horizon terrain skirt (+/-4.5 km) stitched
    // watertight to Monza/TerrainFallback.bin perimeter (eliminates square outer aerial cutoff; TerrainFallback.bin untouched!).
    {
        FElevationFallbackGrid MonzaGrid;
        if (LoadCircuitTerrainFallbackBin(FPaths::ProjectContentDir() / TEXT("Monza/TerrainFallback.bin"), MonzaGrid))
        {
            FHorizonTerrainSkirtConfig SkirtCfg;
            SkirtCfg.OuterHalfExtentCm = TrackSceneryMetrics::HorizonSkirtHalfExtentCm;
            SkirtCfg.RadialRings = TrackSceneryMetrics::HorizonSkirtRadialRings;
            SkirtCfg.RidgeAmpCm = 1150.0;   // Gentle Lombardy plain rolling woodland undulation
            SkirtCfg.EastSlopeCm = 420.0;
            SkirtCfg.WestSlopeCm = 380.0;
            SkirtCfg.NorthSlopeCm = 1850.0; // Subtle rise toward Brianza foothills north of Monza
            SkirtCfg.SouthSlopeCm = -240.0; // Flat Po Valley plain south toward Milan
            SkirtCfg.OuterColor = TrackPalette::MonzaTerrainWoodland;
            FBatch HorizonSkirt;
            BuildHorizonTerrainSkirt(MonzaGrid, SkirtCfg, HorizonSkirt);
            if (!HorizonSkirt.Indices.IsEmpty())
            {
                auto* HorizonComp = NewObject<UProceduralMeshComponent>(this, TEXT("MonzaHorizonTerrainSkirt"));
                HorizonComp->SetMobility(EComponentMobility::Static);
                HorizonComp->SetupAttachment(LandscapeMesh);
                HorizonComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                HorizonComp->SetGenerateOverlapEvents(false);
                HorizonComp->SetCanEverAffectNavigation(false);
                HorizonComp->SetCastShadow(false);
                HorizonComp->bVisibleInRayTracing = false;
                HorizonComp->bAffectDistanceFieldLighting = false;
                HorizonSkirt.Publish(HorizonComp, false, 0);
                HorizonComp->SetMaterial(0, TerrainBoundMat);
                HorizonComp->RegisterComponent();
                UE_LOG(LogTemp, Display, TEXT("TOUR Monza horizon terrain skirt built: tris=%d"), HorizonSkirt.Indices.Num() / 3);
            }
        }
    }

    // Track 3.1 Wave 1: Feathered M_VergeSkirt transition strips along Monza runoff/gravel-to-grass seams (NoCollision).
    {
        FBatch VergeSkirt;
        auto EvalMonzaZ = [&](double X, double Y) -> double { return TerrainEval.EvalZCm(X, Y); };
        BuildBatchEdgeTransitionSkirts(Geo.RunoffAsphalt, false, MonzaMask, EvalMonzaZ, VergeSkirt);
        BuildBatchEdgeTransitionSkirts(Geo.RunoffGravel, true, MonzaMask, EvalMonzaZ, VergeSkirt);
        if (!VergeSkirt.Indices.IsEmpty())
        {
            auto* SkirtComp = NewObject<UProceduralMeshComponent>(this, TEXT("MonzaVergeTransitionSkirts"));
            SkirtComp->SetMobility(EComponentMobility::Static);
            SkirtComp->SetupAttachment(LandscapeMesh);
            SkirtComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            SkirtComp->SetGenerateOverlapEvents(false);
            SkirtComp->SetCanEverAffectNavigation(false);
            SkirtComp->SetCastShadow(false);
            SkirtComp->bVisibleInRayTracing = false;
            SkirtComp->bAffectDistanceFieldLighting = false;
            VergeSkirt.Publish(SkirtComp, false, 0);
            UMaterialInterface* SkirtMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_VergeSkirt.M_VergeSkirt"));
            SkirtComp->SetMaterial(0, SkirtMat ? SkirtMat : TerrainBoundMat);
            SkirtComp->RegisterComponent();
            UE_LOG(LogTemp, Display, TEXT("TOUR Monza feathered verge transition skirts built: tris=%d"), VergeSkirt.Indices.Num() / 3);
        }
    }
    if (!Geo.Kerbs.Indices.IsEmpty())
    {
        Geo.Kerbs.Publish(LandscapeMesh, false, 10);
        LandscapeMesh->SetMaterial(10, KerbMat ? KerbMat : Surface);
        GroundSections.Add(10);
    }

    for (int32 Sec : GroundSections)
    {
        if (FProcMeshSection* Part = LandscapeMesh->GetProcMeshSection(Sec))
            Part->bEnableCollision = true;
    }

    Geo.Road.Publish(LandscapeMesh, true, 4);
    LandscapeMesh->SetMaterial(4, AsphaltMat ? AsphaltMat : Surface);

    if (Survey.NumSamples() > 0)
    {
        const FVector Forward2D = Survey.Along2D(0);
        const double Yaw0 = Forward2D.Rotation().Yaw;
        const FVector PodPos =
            MonzaRoadOffsetSurface(Survey, 0, 0.0, TourStartGantry::FConfig::MonzaAnchorHeightCm)
            + Forward2D * TourStartGantry::FConfig::MonzaAnchorForwardOffsetCm;
        BuildStartGantryLights(FTransform(FRotator(0.0, Yaw0, 0.0), PodPos, FVector::OneVector));
    }

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Monza Wave 1 world built: length=%.1f m relief=%.1f m roadVerts=%d kerbVerts=%d nanite=(G:%d T:%d S:%d FarTer:%d NearTer:%d) bridge=%d trees=%d groundMask=%dx%d cacheHit=%d"),
           Survey.LengthCm * 0.01, (Survey.MaxZCm - Survey.MinZCm) * 0.01,
           Geo.Road.Points.Num(), Geo.Kerbs.Points.Num(),
           NaniteRes.GuardrailTileCount, NaniteRes.TyreWallTileCount,
           NaniteRes.StructureTileCount, NaniteRes.TerrainTileCount,
           NaniteRes.NearTerrainTileCount, SceneryStats.SopraelevataBridges,
           SceneryStats.TotalTrees(),
           GroundMaskTexture ? GroundMaskTexture->GetSizeX() : 0,
           GroundMaskTexture ? GroundMaskTexture->GetSizeY() : 0,
           bLoadedFromCache ? 1 : 0);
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
    // Guard FIA-aligned high-speed corner radii (Abbey, Copse, Maggotts, Becketts) against regression.
    auto MinRadius4M = [&](double StartM, double EndM)
    {
        double MaxK = 0.;
        for (int32 I = Course.Sample(StartM * 100.); I <= Course.Sample(EndM * 100.); ++I)
        {
            const FVector A = Course.At(I) - Course.At(I - 4);
            const FVector B = Course.At(I + 4) - Course.At(I);
            const double Denom = A.Size2D() * B.Size2D() * (A + B).Size2D();
            if (Denom > 1e-6)
                MaxK = FMath::Max(MaxK, 200. * FMath::Abs(A.X * B.Y - A.Y * B.X) / Denom);
        }
        return MaxK > 1e-6 ? 1. / MaxK : 9999.;
    };
    TestTrue(TEXT("Abbey Min R4 >= 88 m"),    MinRadius4M(225., 345.) >= 88.);
    TestTrue(TEXT("Copse Min R4 >= 88 m"),    MinRadius4M(2850., 3080.) >= 88.);
    TestTrue(TEXT("Maggotts Min R4 >= 88 m"), MinRadius4M(3410., 3650.) >= 88.);
    TestTrue(TEXT("Becketts Min R4 >= 75 m"), MinRadius4M(3680., 3980.) >= 75.);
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
