#include "TourTrackLiveSignals.h"
#include "TourTrack.h"
#include "TourTrackSceneryCommon.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"
#endif

namespace TourTrackLiveSignals
{

bool FlagStateUsesBlink(TourCircuitSignals::EFiaFlagState State)
{
    using TourCircuitSignals::EFiaFlagState;
    return State == EFiaFlagState::Yellow
        || State == EFiaFlagState::DoubleYellow
        || State == EFiaFlagState::Blue;
}

float ResolveEffectivePanelBlink(
    TourCircuitSignals::EFiaFlagState FlagState,
    float SnapshotBlinkPhase01)
{
    if (!FlagStateUsesBlink(FlagState))
    {
        return 1.0f;
    }
    const float Clean = FMath::IsFinite(SnapshotBlinkPhase01) ? SnapshotBlinkPhase01 : 1.0f;
    return FMath::Clamp(Clean, 0.0f, 1.0f);
}

void TagStartStraightPanels(
    TArray<FMarshalPanelMetadata>& InOutPanels,
    float TrackLengthM)
{
    for (FMarshalPanelMetadata& Meta : InOutPanels)
    {
        Meta.bStartStraightPanel = false;
    }
    if (InOutPanels.IsEmpty() || TrackLengthM <= 1.0f)
    {
        return;
    }

    struct FCandidate
    {
        int32 Index = INDEX_NONE;
        float AbsDistM = 0.f;
    };
    TArray<FCandidate> Candidates;
    Candidates.Reserve(InOutPanels.Num());
    for (int32 I = 0; I < InOutPanels.Num(); ++I)
    {
        const float DistM = FMath::Abs(
            TourCircuitSignals::WrapSignedDeltaM(0.f, InOutPanels[I].StationM, TrackLengthM));
        if (DistM <= FConfig::StartStraightMaxDistM)
        {
            Candidates.Add({ I, DistM });
        }
    }
    Candidates.Sort([](const FCandidate& A, const FCandidate& B)
    {
        if (!FMath::IsNearlyEqual(A.AbsDistM, B.AbsDistM, 1.e-3f))
        {
            return A.AbsDistM < B.AbsDistM;
        }
        return A.Index < B.Index;
    });

    const int32 MarkCount = FMath::Min(FConfig::StartStraightPanelMaxCount, Candidates.Num());
    for (int32 K = 0; K < MarkCount; ++K)
    {
        InOutPanels[Candidates[K].Index].bStartStraightPanel = true;
    }
}

bool ShouldUpdateWindsocks(
    bool bInitialized,
    float AppliedYawDeg,
    float AppliedDroopDeg,
    double LastUpdateTimeSec,
    double CurrentTimeSec,
    float TargetYawDeg,
    float TargetDroopDeg,
    bool bRenderStabilityFreeze)
{
    if (bRenderStabilityFreeze)
    {
        return false;
    }
    if (!FMath::IsFinite(TargetYawDeg) || !FMath::IsFinite(TargetDroopDeg))
    {
        return false;
    }
    if (!bInitialized)
    {
        return true;
    }

    const float YawDeltaDeg = FMath::Abs(FMath::FindDeltaAngleDegrees(AppliedYawDeg, TargetYawDeg));
    const bool bDroopChanged = !FMath::IsNearlyEqual(
        AppliedDroopDeg, TargetDroopDeg, FConfig::WindsockDroopToleranceDeg);

    if (YawDeltaDeg < FConfig::WindsockYawDeadzoneDeg && !bDroopChanged)
    {
        return false;
    }

    // Enforce <= 2 Hz update throttle (if clock rewound across level reset, allow update).
    if (LastUpdateTimeSec >= 0.0 && CurrentTimeSec >= LastUpdateTimeSec)
    {
        const double ElapsedSec = CurrentTimeSec - LastUpdateTimeSec;
        if (ElapsedSec < FConfig::WindsockMinUpdateIntervalSec - 1.e-6)
        {
            return false;
        }
    }
    return true;
}

FTransform ComputeWindsockConeWorldTransform(
    const FWindsockMount& Mount,
    float WindYawDeg,
    float DroopPitchDeg)
{
    const float SafeYaw = FMath::IsFinite(WindYawDeg) ? WindYawDeg : Mount.InitialYawDeg;
    const float SafePitch = FMath::IsFinite(DroopPitchDeg)
        ? DroopPitchDeg
        : FConfig::DefaultInitialWindsockDroopDeg;
    // In UE left-handed coordinates (+X forward, +Z up), negative Pitch tilts local +X downward.
    return FTransform(
        FRotator(double(SafePitch), double(SafeYaw), 0.0),
        Mount.SwivelWorldPos,
        Mount.Scale3D);
}

float ResolveVenueEmissiveWeight(
    ETourResolvedTimeOfDay TimeOfDay,
    ETourResolvedWeatherState WeatherState)
{
    float ToDWeight = FConfig::DuskWeightNoon;
    switch (TimeOfDay)
    {
        case ETourResolvedTimeOfDay::Dusk:    ToDWeight = FConfig::DuskWeightDusk; break;
        case ETourResolvedTimeOfDay::Morning: ToDWeight = FConfig::DuskWeightMorning; break;
        case ETourResolvedTimeOfDay::Noon:
        default:                              ToDWeight = FConfig::DuskWeightNoon; break;
    }

    float WeatherWeight = FConfig::WeatherWeightClear;
    switch (WeatherState)
    {
        case ETourResolvedWeatherState::HeavyRain: WeatherWeight = FConfig::WeatherWeightHeavyRain; break;
        case ETourResolvedWeatherState::LightRain: WeatherWeight = FConfig::WeatherWeightLightRain; break;
        case ETourResolvedWeatherState::Overcast:  WeatherWeight = FConfig::WeatherWeightOvercast; break;
        case ETourResolvedWeatherState::Cloudy:    WeatherWeight = FConfig::WeatherWeightCloudy; break;
        case ETourResolvedWeatherState::Clear:
        default:                                   WeatherWeight = FConfig::WeatherWeightClear; break;
    }

    return FMath::Max(ToDWeight, WeatherWeight);
}

float ResolveVenueDuskEmissiveWeight(ETourResolvedTimeOfDay TimeOfDay)
{
    return ResolveVenueEmissiveWeight(TimeOfDay, ETourResolvedWeatherState::Clear);
}

float ResolveEffectivePitExitBlink(
    TourCircuitSignals::EPitExitLightState State,
    float SnapshotBlinkPhase01)
{
    // Only Red pit-exit closure pulses; Green and Off stay strictly steady (0 steady-state uploads).
    if (State != TourCircuitSignals::EPitExitLightState::Red)
    {
        return 1.0f;
    }
    const float Clean = FMath::IsFinite(SnapshotBlinkPhase01) ? SnapshotBlinkPhase01 : 1.0f;
    return FMath::Clamp(Clean, 0.0f, 1.0f);
}

FTimingTowerVisualState BuildTimingTowerVisualState(
    const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot)
{
    FTimingTowerVisualState Out;
    if (!Snapshot.bValid || Snapshot.bInMenuShowcase)
    {
        return Out;
    }
    for (int32 K = 0; K < TourCircuitSignals::FConfig::TimingTowerPodiumSlots; ++K)
    {
        Out.LeaderCarNumbers[K] = Snapshot.LeaderCarNumbers[K];
    }
    Out.CurrentLap = Snapshot.CurrentLap;
    Out.FlagState = Snapshot.GlobalFlag;
    return Out;
}

bool ShouldUpdateTimingTower(
    bool bInitialized,
    const FTimingTowerVisualState& AppliedState,
    double LastUpdateTimeSec,
    double CurrentTimeSec,
    const FTimingTowerVisualState& TargetState,
    bool bRenderStabilityFreeze)
{
    if (bRenderStabilityFreeze)
    {
        return false;
    }
    if (!bInitialized)
    {
        return true;
    }
    if (AppliedState == TargetState)
    {
        return false;
    }
    // Enforce <= 1 Hz update cadence (allow immediately if clock rewound across level reset).
    if (LastUpdateTimeSec >= 0.0 && CurrentTimeSec >= LastUpdateTimeSec)
    {
        const double ElapsedSec = CurrentTimeSec - LastUpdateTimeSec;
        if (ElapsedSec < FConfig::TimingTowerMinUpdateIntervalSec - 1.e-6)
        {
            return false;
        }
    }
    return true;
}

UInstancedStaticMeshComponent* PublishDynamicMarshalPanelsISM(
    ATourTrack& Track,
    USceneComponent* Parent,
    const TCHAR* MeshAssetPath,
    const TArray<FTransform>& Transforms,
    const TArray<float>& PanelStationsM,
    int32 StartCullCm,
    int32 EndCullCm,
    const TCHAR* LogContext)
{
    if (!Parent || Transforms.IsEmpty() || !MeshAssetPath)
    {
        return nullptr;
    }

    UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, MeshAssetPath);
    if (!Mesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing marshal LED panel mesh %s"),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), MeshAssetPath);
        return nullptr;
    }

    UMaterialInterface* DynamicLedMat = LoadObject<UMaterialInterface>(
        nullptr, FConfig::DynamicMarshalLedMatPath);
    if (!DynamicLedMat)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing dynamic LED material %s"),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), FConfig::DynamicMarshalLedMatPath);
    }

    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Track, TEXT("LiveMarshalLEDPanelsISM"));
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    ISM->SetCastShadow(true);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = false;
    ISM->bAffectDistanceFieldLighting = false;
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = FConfig::FixedFunctionWpoDisableDistCm;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    if (FConfig::bDisallowNaniteOnDynamicPanels)
    {
        ISM->bDisallowNanite = true;
    }
    if (EndCullCm > 0)
    {
        ISM->SetCullDistances(StartCullCm, EndCullCm);
    }
    ISM->SetStaticMesh(Mesh);

    if (DynamicLedMat)
    {
        const TArray<FStaticMaterial>& Slots = Mesh->GetStaticMaterials();
        bool bBoundSlot = false;
        for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
        {
            if (Slots[SlotIdx].MaterialSlotName.ToString().Equals(
                    FConfig::MarshalLedMaterialSlotName, ESearchCase::IgnoreCase))
            {
                ISM->SetMaterial(SlotIdx, DynamicLedMat);
                bBoundSlot = true;
                break;
            }
        }
        if (!bBoundSlot)
        {
            UE_LOG(LogTemp, Warning, TEXT("%s: Material slot '%s' not found on %s"),
                LogContext ? LogContext : TEXT("TrackLiveSignals"),
                FConfig::MarshalLedMaterialSlotName, MeshAssetPath);
        }
    }

    ISM->NumCustomDataFloats = FConfig::PanelCustomDataFloats;
    ISM->AddInstances(Transforms, false, false, false);

    // Seed initial pre-sync custom data (Green steady) so standalone/editor inspection looks natural;
    // first SyncLiveCircuitSignals() will unconditionally synchronize against authoritative snapshot.
    const float InitFlagCode = float(uint8(TourCircuitSignals::EFiaFlagState::Green));
    for (int32 I = 0; I < Transforms.Num(); ++I)
    {
        ISM->SetCustomDataValue(I, FConfig::FlagCodeCustomDataIndex, InitFlagCode, false);
        ISM->SetCustomDataValue(I, FConfig::BlinkPhaseCustomDataIndex, 1.0f, false);
    }
    ISM->MarkRenderStateDirty();
    ISM->RegisterComponent();

    const TourTrackRegistry::FTourTrackDescriptor& Desc = Track.GetDescriptor();
    const float TrackLengthM = float(FMath::Max(1.0, Desc.LengthM));
    const float SectorFracs[2] = {
        float(Desc.SectorFractions[0]),
        float(Desc.SectorFractions[1])
    };

    TArray<FMarshalPanelMetadata> PanelMeta;
    PanelMeta.Reserve(Transforms.Num());
    for (int32 I = 0; I < Transforms.Num(); ++I)
    {
        const float RawStationM = PanelStationsM.IsValidIndex(I) ? PanelStationsM[I] : 0.f;
        const float WrappedM = TourCircuitSignals::WrapStationM(RawStationM, TrackLengthM);
        FMarshalPanelMetadata Meta;
        Meta.StationM = WrappedM;
        Meta.SectorIndex = TourCircuitSignals::ResolveSectorIndex(WrappedM, TrackLengthM, SectorFracs);
        Meta.bStartStraightPanel = false;
        PanelMeta.Add(Meta);
    }
    TagStartStraightPanels(PanelMeta, TrackLengthM);

    Track.RegisterLiveMarshalPanels(ISM, MoveTemp(PanelMeta));

    UE_LOG(LogTemp, Display, TEXT("%s: Registered %d dynamic FIA marshal LED panels (CustomData=%d, DisallowNanite=%d)"),
        LogContext ? LogContext : TEXT("TrackLiveSignals"),
        Transforms.Num(), ISM->NumCustomDataFloats, FConfig::bDisallowNaniteOnDynamicPanels ? 1 : 0);
    return ISM;
}

void PublishDynamicWindsocks(
    ATourTrack& Track,
    USceneComponent* Parent,
    const TArray<FTransform>& MastTransforms,
    int32 StartCullCm,
    int32 EndCullCm,
    const TCHAR* LogContext)
{
    if (!Parent || MastTransforms.IsEmpty())
    {
        return;
    }

    UStaticMesh* MastMesh = LoadObject<UStaticMesh>(nullptr, FConfig::WindsockMastMeshPath);
    UStaticMesh* ConeMesh = LoadObject<UStaticMesh>(nullptr, FConfig::WindsockConeMeshPath);
    if (!MastMesh || !ConeMesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing split windsock assets (Mast=%d Cone=%d); falling back to static windsock."),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), MastMesh ? 1 : 0, ConeMesh ? 1 : 0);
        TourCircuit::FStaticISMOptions Opts;
        Opts.bCastShadow = true;
        Opts.StartCullCm = StartCullCm;
        Opts.EndCullCm = EndCullCm;
        Opts.WpoDisableDistanceCm = FConfig::FixedFunctionWpoDisableDistCm;
        Opts.LogContext = LogContext ? LogContext : TEXT("TrackLiveSignals");
        TourCircuit::PublishStaticNaniteISM(
            Track, Parent,
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_Windsock.SM_ArchKit_FIA_Windsock"),
            MastTransforms, Opts);
        return;
    }

    // 1. Static shadow-casting windsock mast ISM (concrete footing + 5.4 m pole, NoCollision, Static VSM)
    auto* MastISM = NewObject<UInstancedStaticMeshComponent>(&Track, TEXT("LiveWindsockMastsISM"));
    MastISM->SetMobility(EComponentMobility::Static);
    MastISM->SetupAttachment(Parent);
    MastISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    MastISM->SetGenerateOverlapEvents(false);
    MastISM->SetCanEverAffectNavigation(false);
    MastISM->SetCastShadow(true);
    MastISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    MastISM->bVisibleInRayTracing = false;
    MastISM->bAffectDistanceFieldLighting = false;
    MastISM->bEvaluateWorldPositionOffset = false;
    MastISM->bWorldPositionOffsetWritesVelocity = false;
    MastISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    MastISM->WorldPositionOffsetDisableDistance = FConfig::FixedFunctionWpoDisableDistCm;
    MastISM->UpdateInitialEvaluateWorldPositionOffset();
    if (EndCullCm > 0)
    {
        MastISM->SetCullDistances(StartCullCm, EndCullCm);
    }
    MastISM->SetStaticMesh(MastMesh);
    MastISM->AddInstances(MastTransforms, false, false, false);
    MastISM->RegisterComponent();

    // 2. Independent shadowless fabric cone ISM (pivot at (0,0,554 cm), local +X downwind, zero WPO, zero VSM churn)
    const FTransform ParentWorldXf = Parent->GetComponentTransform();
    TArray<FWindsockMount> Mounts;
    TArray<FTransform> InitialConeWorldXforms;
    Mounts.Reserve(MastTransforms.Num());
    InitialConeWorldXforms.Reserve(MastTransforms.Num());

    for (const FTransform& MastRelXf : MastTransforms)
    {
        const FTransform MastWorldXf = MastRelXf * ParentWorldXf;
        FWindsockMount Mount;
        Mount.SwivelWorldPos = MastWorldXf.TransformPosition(FVector(0.0, 0.0, FConfig::WindsockSwivelHeightCm));
        Mount.Scale3D = MastWorldXf.GetScale3D();
        Mount.InitialYawDeg = float(MastWorldXf.Rotator().Yaw);
        Mounts.Add(Mount);
        InitialConeWorldXforms.Add(
            ComputeWindsockConeWorldTransform(Mount, Mount.InitialYawDeg, FConfig::DefaultInitialWindsockDroopDeg));
    }

    auto* ConeISM = NewObject<UInstancedStaticMeshComponent>(&Track, TEXT("LiveWindsockConesISM"));
    ConeISM->SetMobility(EComponentMobility::Movable);
    ConeISM->SetupAttachment(Parent);
    ConeISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ConeISM->SetGenerateOverlapEvents(false);
    ConeISM->SetCanEverAffectNavigation(false);
    ConeISM->SetCastShadow(false); // Strictly shadowless: zero VSM invalidation on yaw/droop updates!
    ConeISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ConeISM->bVisibleInRayTracing = false;
    ConeISM->bAffectDistanceFieldLighting = false;
    ConeISM->bEvaluateWorldPositionOffset = false;
    ConeISM->bWorldPositionOffsetWritesVelocity = false;
    ConeISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ConeISM->WorldPositionOffsetDisableDistance = FConfig::FixedFunctionWpoDisableDistCm;
    ConeISM->UpdateInitialEvaluateWorldPositionOffset();
    if (EndCullCm > 0)
    {
        ConeISM->SetCullDistances(StartCullCm, EndCullCm);
    }
    ConeISM->SetStaticMesh(ConeMesh);
    ConeISM->AddInstances(InitialConeWorldXforms, false, /*bWorldSpace=*/true, false);
    ConeISM->RegisterComponent();

    Track.RegisterLiveWindsocks(MastISM, ConeISM, MoveTemp(Mounts));

    UE_LOG(LogTemp, Display, TEXT("%s: Registered %d split FIA windsocks (Mast bCastShadow=1, Cone bCastShadow=0, WpoDisable=%d)"),
        LogContext ? LogContext : TEXT("TrackLiveSignals"),
        MastTransforms.Num(), ConeISM->WorldPositionOffsetDisableDistance);
}

UInstancedStaticMeshComponent* PublishDynamicPitExitLightsISM(
    ATourTrack& Track,
    USceneComponent* Parent,
    const TArray<FTransform>& Transforms,
    int32 StartCullCm,
    int32 EndCullCm,
    const TCHAR* LogContext)
{
    if (!Parent || Transforms.IsEmpty())
    {
        return nullptr;
    }

    UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, FConfig::PitExitLightMeshPath);
    if (!Mesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing pit-exit light mesh %s"),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), FConfig::PitExitLightMeshPath);
        return nullptr;
    }

    UMaterialInterface* DynamicMat = LoadObject<UMaterialInterface>(nullptr, FConfig::DynamicPitExitMatPath);
    if (!DynamicMat)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing dynamic pit-exit material %s"),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), FConfig::DynamicPitExitMatPath);
    }

    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Track, TEXT("LivePitExitLightsISM"));
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    ISM->SetCastShadow(true);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = false;
    ISM->bAffectDistanceFieldLighting = false;
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = FConfig::FixedFunctionWpoDisableDistCm;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    if (EndCullCm > 0)
    {
        ISM->SetCullDistances(StartCullCm, EndCullCm);
    }
    ISM->SetStaticMesh(Mesh);

    if (DynamicMat)
    {
        const TArray<FStaticMaterial>& Slots = Mesh->GetStaticMaterials();
        for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
        {
            if (Slots[SlotIdx].MaterialSlotName.ToString().Equals(
                    FConfig::PitExitMaterialSlotName, ESearchCase::IgnoreCase))
            {
                ISM->SetMaterial(SlotIdx, DynamicMat);
                break;
            }
        }
    }

    ISM->NumCustomDataFloats = FConfig::PitExitCustomDataFloats;
    ISM->AddInstances(Transforms, false, false, false);
    const float InitState = float(uint8(TourCircuitSignals::EPitExitLightState::Green));
    for (int32 I = 0; I < Transforms.Num(); ++I)
    {
        ISM->SetCustomDataValue(I, FConfig::PitExitStateCustomDataIndex, InitState, false);
        ISM->SetCustomDataValue(I, FConfig::PitExitBlinkCustomDataIndex, 1.0f, false);
    }
    ISM->MarkRenderStateDirty();
    ISM->RegisterComponent();

    Track.RegisterLivePitExitLights(ISM);
    UE_LOG(LogTemp, Display, TEXT("%s: Registered %d dynamic FIA pit-exit lights (CustomData=%d, WpoDisable=%d)"),
        LogContext ? LogContext : TEXT("TrackLiveSignals"),
        Transforms.Num(), ISM->NumCustomDataFloats, ISM->WorldPositionOffsetDisableDistance);
    return ISM;
}

UInstancedStaticMeshComponent* PublishDynamicTimingTowersISM(
    ATourTrack& Track,
    USceneComponent* Parent,
    const TArray<FTransform>& Transforms,
    int32 StartCullCm,
    int32 EndCullCm,
    const TCHAR* LogContext)
{
    if (!Parent || Transforms.IsEmpty())
    {
        return nullptr;
    }

    UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, FConfig::TimingTowerMeshPath);
    if (!Mesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing FIA timing tower mesh %s"),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), FConfig::TimingTowerMeshPath);
        return nullptr;
    }

    UMaterialInterface* DynamicMat = LoadObject<UMaterialInterface>(nullptr, FConfig::DynamicTimingTowerMatPath);
    if (!DynamicMat)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing dynamic FIA timing tower material %s"),
            LogContext ? LogContext : TEXT("TrackLiveSignals"), FConfig::DynamicTimingTowerMatPath);
    }

    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Track, TEXT("LiveTimingTowersISM"));
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    ISM->SetCastShadow(true);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = false;
    ISM->bAffectDistanceFieldLighting = false;
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = FConfig::FixedFunctionWpoDisableDistCm;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    if (EndCullCm > 0)
    {
        ISM->SetCullDistances(StartCullCm, EndCullCm);
    }
    ISM->SetStaticMesh(Mesh);

    if (DynamicMat)
    {
        const TArray<FStaticMaterial>& Slots = Mesh->GetStaticMaterials();
        for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
        {
            if (Slots[SlotIdx].MaterialSlotName.ToString().Equals(
                    FConfig::TimingTowerMaterialSlotName, ESearchCase::IgnoreCase))
            {
                ISM->SetMaterial(SlotIdx, DynamicMat);
                break;
            }
        }
    }

    ISM->NumCustomDataFloats = FConfig::TimingTowerCustomDataFloats;
    ISM->AddInstances(Transforms, false, false, false);
    for (int32 I = 0; I < Transforms.Num(); ++I)
    {
        ISM->SetCustomDataValue(I, 0, 1.0f, false);
        ISM->SetCustomDataValue(I, 1, 2.0f, false);
        ISM->SetCustomDataValue(I, 2, 3.0f, false);
        ISM->SetCustomDataValue(I, 3, 1.0f, false);
        ISM->SetCustomDataValue(I, 4, float(uint8(TourCircuitSignals::EFiaFlagState::Green)), false);
    }
    ISM->MarkRenderStateDirty();
    ISM->RegisterComponent();

    Track.RegisterLiveTimingTowers(ISM);
    UE_LOG(LogTemp, Display, TEXT("%s: Registered %d dynamic 1 Hz FIA timing towers (CustomData=%d, WpoDisable=%d)"),
        LogContext ? LogContext : TEXT("TrackLiveSignals"),
        Transforms.Num(), ISM->NumCustomDataFloats, ISM->WorldPositionOffsetDisableDistance);
    return ISM;
}

bool SyncVenueDuskLighting(
    UWorld* World,
    FRuntimeState& Runtime,
    ETourResolvedTimeOfDay TimeOfDay,
    ETourResolvedWeatherState WeatherState)
{
    const float TargetWeight = ResolveVenueEmissiveWeight(TimeOfDay, WeatherState);
    if (Runtime.AppliedVenueDuskWeight >= 0.0f
        && FMath::IsNearlyEqual(Runtime.AppliedVenueDuskWeight, TargetWeight, FConfig::DuskWeightTolerance))
    {
        return false;
    }

    if (World)
    {
        if (UMaterialParameterCollection* Mpc = LoadObject<UMaterialParameterCollection>(
                nullptr, FConfig::VenueLightingMpcPath))
        {
            if (UMaterialParameterCollectionInstance* MpcInst = World->GetParameterCollectionInstance(Mpc))
            {
                MpcInst->SetScalarParameterValue(FName(FConfig::DuskEmissiveWeightParamName), TargetWeight);
            }
        }
    }

    Runtime.AppliedVenueDuskWeight = TargetWeight;
    ++Runtime.VenueDuskWriteCount;
    return true;
}

void SyncTrackLiveSignals(
    FRuntimeState& Runtime,
    UInstancedStaticMeshComponent* PanelsISM,
    UInstancedStaticMeshComponent* WindsockConesISM,
    const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot,
    double CurrentTimeSec,
    UInstancedStaticMeshComponent* PitExitLightsISM,
    UInstancedStaticMeshComponent* TimingTowersISM)
{
    // 1. FIA Trackside Marshal LED Panels (strict dirty check -> 0 GPU uploads in steady state).
    if (PanelsISM && !Runtime.PanelMeta.IsEmpty())
    {
        const int32 PanelCount = FMath::Min(Runtime.PanelMeta.Num(), PanelsISM->GetInstanceCount());
        if (Runtime.AppliedPanelStates.Num() != PanelCount)
        {
            Runtime.AppliedPanelStates.SetNum(PanelCount);
            Runtime.bPanelsInitialized = false;
        }

        bool bAnyPanelDirty = false;
        for (int32 I = 0; I < PanelCount; ++I)
        {
            const FMarshalPanelMetadata& Meta = Runtime.PanelMeta[I];
            const TourCircuitSignals::EFiaFlagState NextFlag = TourCircuitSignals::ResolvePanelFlag(
                Snapshot, Meta.StationM, Meta.SectorIndex, Meta.bStartStraightPanel);
            const float NextBlink = ResolveEffectivePanelBlink(NextFlag, Snapshot.BlinkPhase01);

            FMarshalPanelVisualState& Applied = Runtime.AppliedPanelStates[I];
            if (!Runtime.bPanelsInitialized
                || Applied.FlagState != NextFlag
                || !FMath::IsNearlyEqual(Applied.BlinkPhase, NextBlink, FConfig::BlinkPhaseTolerance))
            {
                PanelsISM->SetCustomDataValue(
                    I, FConfig::FlagCodeCustomDataIndex, float(uint8(NextFlag)), /*bMarkRenderStateDirty=*/false);
                PanelsISM->SetCustomDataValue(
                    I, FConfig::BlinkPhaseCustomDataIndex, NextBlink, /*bMarkRenderStateDirty=*/false);
                Applied.FlagState = NextFlag;
                Applied.BlinkPhase = NextBlink;
                bAnyPanelDirty = true;
                ++Runtime.PanelInstanceWriteCount;
            }
        }

        Runtime.bPanelsInitialized = true;
        if (bAnyPanelDirty)
        {
            PanelsISM->MarkRenderInstancesDirty();
            ++Runtime.PanelUploadCount;
        }
    }

    // 2. Split FIA Windsock Cones (5 deg yaw deadzone, <= 2 Hz throttle, 0 updates when RenderStabilityFreeze).
    if (WindsockConesISM && !Runtime.WindsockMounts.IsEmpty())
    {
        const int32 SockCount = FMath::Min(Runtime.WindsockMounts.Num(), WindsockConesISM->GetInstanceCount());
        if (SockCount > 0)
        {
            const float TargetYawDeg = Snapshot.WindYawDeg;
            const float TargetDroopDeg = TourCircuitSignals::GetWindsockDroopPitchDeg(Snapshot.WindTier);

            if (ShouldUpdateWindsocks(
                    Runtime.bWindsocksInitialized,
                    Runtime.AppliedWindYawDeg,
                    Runtime.AppliedDroopPitchDeg,
                    Runtime.LastWindsockUpdateTimeSec,
                    CurrentTimeSec,
                    TargetYawDeg,
                    TargetDroopDeg,
                    Snapshot.bRenderStabilityFreeze))
            {
                if (Runtime.ScratchConeTransforms.Num() != SockCount)
                {
                    Runtime.ScratchConeTransforms.SetNum(SockCount);
                }
                for (int32 I = 0; I < SockCount; ++I)
                {
                    Runtime.ScratchConeTransforms[I] = ComputeWindsockConeWorldTransform(
                        Runtime.WindsockMounts[I], TargetYawDeg, TargetDroopDeg);
                }
                // P1.1-D incremental GPU Scene transform upload (zero scene proxy rebuilds, zero VSM churn).
                WindsockConesISM->BatchUpdateInstancesTransforms(
                    0, MakeArrayView(Runtime.ScratchConeTransforms),
                    /*bWorldSpace=*/true, /*bMarkRenderStateDirty=*/false, /*bTeleport=*/false);
                WindsockConesISM->MarkRenderInstancesDirty();

                Runtime.AppliedWindYawDeg = TargetYawDeg;
                Runtime.AppliedDroopPitchDeg = TargetDroopDeg;
                Runtime.LastWindsockUpdateTimeSec = CurrentTimeSec;
                Runtime.bWindsocksInitialized = true;
                ++Runtime.WindsockUpdateCount;
            }
        }
    }

    // 3. FIA Pit-Exit Status Lights (PerInstanceCustomData[0..1], dirty-checked -> 0 steady-state GPU uploads).
    if (PitExitLightsISM && PitExitLightsISM->GetInstanceCount() > 0)
    {
        const TourCircuitSignals::EPitExitLightState NextState = Snapshot.bValid
            ? Snapshot.PitExitLight
            : TourCircuitSignals::EPitExitLightState::Off;
        const float NextBlink = ResolveEffectivePitExitBlink(NextState, Snapshot.BlinkPhase01);
        if (!Runtime.bPitExitInitialized
            || Runtime.AppliedPitExitState != NextState
            || !FMath::IsNearlyEqual(Runtime.AppliedPitExitBlink, NextBlink, FConfig::BlinkPhaseTolerance))
        {
            const int32 LightCount = PitExitLightsISM->GetInstanceCount();
            const float StateFloat = float(uint8(NextState));
            for (int32 I = 0; I < LightCount; ++I)
            {
                PitExitLightsISM->SetCustomDataValue(
                    I, FConfig::PitExitStateCustomDataIndex, StateFloat, /*bMarkRenderStateDirty=*/false);
                PitExitLightsISM->SetCustomDataValue(
                    I, FConfig::PitExitBlinkCustomDataIndex, NextBlink, /*bMarkRenderStateDirty=*/false);
            }
            PitExitLightsISM->MarkRenderInstancesDirty();
            Runtime.AppliedPitExitState = NextState;
            Runtime.AppliedPitExitBlink = NextBlink;
            Runtime.bPitExitInitialized = true;
            ++Runtime.PitExitUploadCount;
        }
    }

    // 4. 1 Hz FIA Timing Tower (PerInstanceCustomData[0..4], <= 1 Hz throttle, 0 updates when RenderStabilityFreeze).
    if (TimingTowersISM && TimingTowersISM->GetInstanceCount() > 0)
    {
        const FTimingTowerVisualState NextTower = BuildTimingTowerVisualState(Snapshot);
        if (ShouldUpdateTimingTower(
                Runtime.bTimingTowerInitialized,
                Runtime.AppliedTimingTowerState,
                Runtime.LastTimingTowerUpdateTimeSec,
                CurrentTimeSec,
                NextTower,
                Snapshot.bRenderStabilityFreeze))
        {
            const int32 TowerCount = TimingTowersISM->GetInstanceCount();
            const float P1 = float(NextTower.LeaderCarNumbers[0]);
            const float P2 = float(NextTower.LeaderCarNumbers[1]);
            const float P3 = float(NextTower.LeaderCarNumbers[2]);
            const float Lap = float(NextTower.CurrentLap);
            const float Flag = float(uint8(NextTower.FlagState));
            for (int32 I = 0; I < TowerCount; ++I)
            {
                TimingTowersISM->SetCustomDataValue(I, 0, P1, false);
                TimingTowersISM->SetCustomDataValue(I, 1, P2, false);
                TimingTowersISM->SetCustomDataValue(I, 2, P3, false);
                TimingTowersISM->SetCustomDataValue(I, 3, Lap, false);
                TimingTowersISM->SetCustomDataValue(I, 4, Flag, false);
            }
            TimingTowersISM->MarkRenderInstancesDirty();
            Runtime.AppliedTimingTowerState = NextTower;
            Runtime.LastTimingTowerUpdateTimeSec = CurrentTimeSec;
            Runtime.bTimingTowerInitialized = true;
            ++Runtime.TimingTowerUploadCount;
        }
    }
}

#if WITH_DEV_AUTOMATION_TESTS
void MaybeInstallLiveSignalsPhotoCapture(ATourTrack& Track)
{
    if (!FParse::Param(FCommandLine::Get(), TEXT("TourLiveSignalsPhoto")))
    {
        return;
    }
    UWorld* World = Track.GetWorld();
    if (!World || World->WorldType != EWorldType::Game)
    {
        return;
    }

    FString OutDir = FPaths::ProjectSavedDir() / TEXT("LiveSignalShots");
    FParse::Value(FCommandLine::Get(), TEXT("TourOutput="), OutDir, false);
    IFileManager::Get().MakeDirectory(*OutDir, true);

    TWeakObjectPtr<ATourTrack> WeakTrack(&Track);
    TWeakObjectPtr<ACameraActor> WeakCam;
    int32 Frame = 0;

    FWorldDelegates::OnWorldPostActorTick.AddLambda(
        [WeakTrack, WeakCam, OutDir, Frame](UWorld* TickWorld, ELevelTick, float) mutable
        {
            ATourTrack* LiveTrack = WeakTrack.Get();
            if (!LiveTrack || LiveTrack->GetWorld() != TickWorld)
            {
                return;
            }
            APlayerController* PC = TickWorld->GetFirstPlayerController();
            if (!PC)
            {
                return;
            }
            UInstancedStaticMeshComponent* PanelsISM = LiveTrack->GetLiveMarshalPanelsISM();
            const FRuntimeState& RT = LiveTrack->GetLiveSignalRuntime();
            if (!PanelsISM || PanelsISM->GetInstanceCount() <= 0 || RT.WindsockMounts.IsEmpty())
            {
                return;
            }

            if (!WeakCam.IsValid())
            {
                ACameraActor* Cam = TickWorld->SpawnActor<ACameraActor>();
                if (Cam && Cam->GetCameraComponent())
                {
                    Cam->GetCameraComponent()->bConstrainAspectRatio = false;
                    PC->SetViewTarget(Cam);
                    WeakCam = Cam;
                }
            }
            ACameraActor* Cam = WeakCam.Get();
            if (!Cam)
            {
                return;
            }

            ++Frame;
            FRuntimeState& MutableRT = LiveTrack->GetMutableLiveSignalRuntime();
            MutableRT.bHasTimeOverride = true;
            MutableRT.TimeOverrideSec = double(Frame);

            const float TrackLenM = float(LiveTrack->GetDescriptor().LengthM);
            TourCircuitSignals::FLiveCircuitSignalSnapshot Snap;
            Snap.bValid = true;
            Snap.TrackLengthM = TrackLenM;
            Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::Green;
            for (int32 S = 0; S < TourCircuitSignals::SectorCount; ++S)
            {
                Snap.SectorFlags[S] = TourCircuitSignals::EFiaFlagState::Green;
            }
            Snap.BlinkPhase01 = 1.0f;
            Snap.bRenderStabilityFreeze = false;
            Snap.bInMenuShowcase = false;

            const bool bWindsockPhase = (Frame >= 96);
            if (!bWindsockPhase)
            {
                FTransform PanelXf;
                PanelsISM->GetInstanceTransform(0, PanelXf, /*bWorldSpace=*/true);
                const FVector FrontDir = PanelXf.GetRotation().RotateVector(FVector(-1.0, 0.0, 0.0));
                const FVector RightDir = PanelXf.GetRotation().RotateVector(FVector(0.0, 1.0, 0.0));
                const FVector PanelCenter = PanelXf.TransformPosition(FVector(-10.0, 0.0, 232.0));
                const FVector CamPos = PanelCenter + FrontDir * 240.0 + RightDir * 35.0 + FVector(0.0, 0.0, -8.0);
                Cam->SetActorLocationAndRotation(CamPos, (PanelCenter - CamPos).Rotation());
                if (Cam->GetCameraComponent())
                {
                    Cam->GetCameraComponent()->SetFieldOfView(42.0f);
                }

                if (Frame < 36)
                {
                    // Green steady
                }
                else if (Frame < 56)
                {
                    // Local Yellow hazard 100 m ahead of Panel 0
                    const float PanelM = RT.PanelMeta[0].StationM;
                    Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::Yellow;
                    Snap.SectorFlags[RT.PanelMeta[0].SectorIndex] = TourCircuitSignals::EFiaFlagState::Yellow;
                    Snap.ActiveHazardCount = 1;
                    Snap.Hazards[0] = {
                        TourCircuitSignals::WrapStationM(PanelM + 100.f, TrackLenM),
                        350.f, 35.f,
                        RT.PanelMeta[0].SectorIndex,
                        TourCircuitSignals::EFiaFlagState::Yellow,
                        1
                    };
                }
                else if (Frame < 76)
                {
                    // SurfaceSlippery (5 FIA Red/Yellow vertical stripes)
                    Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::SurfaceSlippery;
                    Snap.bTrackSoaked = true;
                }
                else
                {
                    // Checkered (6x4 black/white checker)
                    Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::Checkered;
                }
            }
            else
            {
                const FVector SwivelPos = RT.WindsockMounts[0].SwivelWorldPos;
                const FVector CamPos = SwivelPos + FVector(-550.0, -400.0, -140.0);
                const FVector LookAt = SwivelPos + FVector(0.0, 0.0, -90.0);
                Cam->SetActorLocationAndRotation(CamPos, (LookAt - CamPos).Rotation());
                if (Cam->GetCameraComponent())
                {
                    Cam->GetCameraComponent()->SetFieldOfView(46.0f);
                }

                if (Frame < 126)
                {
                    // Calm (-32 deg droop) pointing right across frame (+126 deg)
                    Snap.WindYawDeg = 126.0f;
                    Snap.WindSpeedMps = 1.2f;
                    Snap.WindTier = TourCircuitSignals::EWindSpeedTier::Calm;
                }
                else
                {
                    // Gale (0 deg horizontal) pointing left across frame (-54 deg)
                    Snap.WindYawDeg = -54.0f;
                    Snap.WindSpeedMps = 12.5f;
                    Snap.WindTier = TourCircuitSignals::EWindSpeedTier::Gale;
                }
            }

            LiveTrack->SyncLiveCircuitSignals(Snap);

            const TCHAR* ShotName = nullptr;
            if (Frame == 35)       ShotName = TEXT("01_panel_green.png");
            else if (Frame == 55)  ShotName = TEXT("02_panel_yellow.png");
            else if (Frame == 75)  ShotName = TEXT("03_panel_slippery.png");
            else if (Frame == 95)  ShotName = TEXT("04_panel_checkered.png");
            else if (Frame == 125) ShotName = TEXT("05_windsock_calm.png");
            else if (Frame == 155) ShotName = TEXT("06_windsock_gale.png");

            if (ShotName)
            {
                const FString Path = OutDir / ShotName;
                FScreenshotRequest::RequestScreenshot(Path, false, false);
                UE_LOG(LogTemp, Display, TEXT("TOUR LIVESIGNALS SHOT frame=%d path=%s panelUploads=%d windsockUpdates=%d"),
                    Frame, *Path, RT.PanelUploadCount, RT.WindsockUpdateCount);
            }
            if (Frame >= 165)
            {
                FPlatformMisc::RequestExit(false);
            }
        });
}

void MaybeInstallWave2VenuePhotoCapture(ATourTrack& Track)
{
    if (!FParse::Param(FCommandLine::Get(), TEXT("TourWave2VenuePhoto")))
    {
        return;
    }
    UWorld* World = Track.GetWorld();
    if (!World || World->WorldType != EWorldType::Game)
    {
        return;
    }

    FString OutDir = FPaths::ProjectSavedDir() / TEXT("Wave2VenueShots");
    FParse::Value(FCommandLine::Get(), TEXT("TourOutput="), OutDir, false);
    IFileManager::Get().MakeDirectory(*OutDir, true);

    TWeakObjectPtr<ATourTrack> WeakTrack(&Track);
    TWeakObjectPtr<ACameraActor> WeakCam;
    int32 Frame = 0;

    FWorldDelegates::OnWorldPostActorTick.AddLambda(
        [WeakTrack, WeakCam, OutDir, Frame](UWorld* TickWorld, ELevelTick, float) mutable
        {
            ATourTrack* LiveTrack = WeakTrack.Get();
            if (!LiveTrack || LiveTrack->GetWorld() != TickWorld)
            {
                return;
            }
            APlayerController* PC = TickWorld->GetFirstPlayerController();
            if (!PC)
            {
                return;
            }
            UInstancedStaticMeshComponent* PitISM = LiveTrack->GetLivePitExitLightsISM();
            UInstancedStaticMeshComponent* TowerISM = LiveTrack->GetLiveTimingTowersISM();
            if (!PitISM || PitISM->GetInstanceCount() <= 0 || !TowerISM || TowerISM->GetInstanceCount() <= 0)
            {
                return;
            }

            if (!WeakCam.IsValid())
            {
                ACameraActor* Cam = TickWorld->SpawnActor<ACameraActor>();
                if (Cam && Cam->GetCameraComponent())
                {
                    Cam->GetCameraComponent()->bConstrainAspectRatio = false;
                    PC->SetViewTarget(Cam);
                    WeakCam = Cam;
                }
            }
            ACameraActor* Cam = WeakCam.Get();
            if (!Cam)
            {
                return;
            }

            ++Frame;
            FRuntimeState& MutableRT = LiveTrack->GetMutableLiveSignalRuntime();
            MutableRT.bHasTimeOverride = true;
            // Advance synthetic clock by 2.0 s per phase so 1 Hz timing tower accepts updates cleanly.
            MutableRT.TimeOverrideSec = double(Frame) * 0.25;

            const float TrackLenM = float(LiveTrack->GetDescriptor().LengthM);
            TourCircuitSignals::FLiveCircuitSignalSnapshot Snap;
            Snap.bValid = true;
            Snap.TrackLengthM = TrackLenM;
            Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::Green;
            for (int32 S = 0; S < TourCircuitSignals::SectorCount; ++S)
            {
                Snap.SectorFlags[S] = TourCircuitSignals::EFiaFlagState::Green;
            }
            Snap.BlinkPhase01 = 1.0f;
            Snap.bRenderStabilityFreeze = false;
            Snap.bInMenuShowcase = false;
            Snap.PitExitLight = TourCircuitSignals::EPitExitLightState::Green;
            Snap.LeaderCarNumbers[0] = 4;
            Snap.LeaderCarNumbers[1] = 16;
            Snap.LeaderCarNumbers[2] = 1;
            Snap.CurrentLap = 7;
            Snap.bHasLiveTimingOrder = true;

            if (Frame < 50)
            {
                // Shot 1 (frame 35): Pit-exit light Green; Shot 2 (frame 48): Pit-exit light Red.
                FTransform PitXf;
                PitISM->GetInstanceTransform(0, PitXf, /*bWorldSpace=*/true);
                const FVector FrontDir = PitXf.GetRotation().RotateVector(FVector(-1.0, 0.0, 0.0));
                const FVector RightDir = PitXf.GetRotation().RotateVector(FVector(0.0, 1.0, 0.0));
                const FVector Target = PitXf.TransformPosition(FVector(-30.0, 0.0, 290.0));
                const FVector CamPos = Target + FrontDir * 360.0 + RightDir * 85.0 + FVector(0.0, 0.0, -35.0);
                Cam->SetActorLocationAndRotation(CamPos, (Target - CamPos).Rotation());
                if (Cam->GetCameraComponent()) Cam->GetCameraComponent()->SetFieldOfView(42.0f);
                if (Frame >= 38)
                {
                    Snap.PitExitLight = TourCircuitSignals::EPitExitLightState::Red;
                }
            }
            else if (Frame < 100)
            {
                // Shot 3 (frame 72): 1 Hz Timing Tower (P1=4, P2=16, P3=1, LAP 7, Green).
                // Shot 4 (frame 92): 1 Hz Timing Tower updated (P1=16, P2=4, P3=12, LAP 8, Yellow).
                FTransform TowerXf;
                TowerISM->GetInstanceTransform(0, TowerXf, /*bWorldSpace=*/true);
                const FVector FrontDir = TowerXf.GetRotation().RotateVector(FVector(-1.0, 0.0, 0.0));
                const FVector RightDir = TowerXf.GetRotation().RotateVector(FVector(0.0, 1.0, 0.0));
                const FVector Target = TowerXf.TransformPosition(FVector(-55.0, 0.0, 740.0));
                const FVector CamPos = Target + FrontDir * 2150.0 + RightDir * 520.0 + FVector(0.0, 0.0, -260.0);
                Cam->SetActorLocationAndRotation(CamPos, (Target - CamPos).Rotation());
                if (Cam->GetCameraComponent()) Cam->GetCameraComponent()->SetFieldOfView(46.0f);
                if (Frame >= 76)
                {
                    Snap.LeaderCarNumbers[0] = 16;
                    Snap.LeaderCarNumbers[1] = 4;
                    Snap.LeaderCarNumbers[2] = 12;
                    Snap.CurrentLap = 8;
                    Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::Yellow;
                }
            }
            else
            {
                // Shot 5 (frame 125): Wide venue shot of main straight pit buildings / race control tower & timing tower.
                const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = LiveTrack->GetSurvey();
                const TourTrackRegistry::ETourCircuitId Cid = LiveTrack->GetTrackId();
                FVector CamPos = FVector::ZeroVector;
                FVector LookAt = FVector::ZeroVector;
                if (Cid == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
                {
                    // View across Hamilton Straight toward The Wing & Silverstone pit-building glass + timing tower
                    CamPos = FVector(-14000.0, -11600.0, 950.0);
                    LookAt = FVector(4500.0, -6800.0, 720.0);
                }
                else
                {
                    // View from main straight slightly behind S/F looking toward right-side pit building & race control tower
                    const int32 RowCam = Survey->SampleIndex(Survey->LengthCm - 12000.0);
                    const int32 RowLook = Survey->SampleIndex(6500.0);
                    CamPos = Survey->Offset(RowCam, -650.0, 820.0);
                    LookAt = Survey->Offset(RowLook, +2600.0, 680.0);
                }
                Cam->SetActorLocationAndRotation(CamPos, (LookAt - CamPos).Rotation());
                if (Cam->GetCameraComponent()) Cam->GetCameraComponent()->SetFieldOfView(50.0f);
            }

            LiveTrack->SyncLiveCircuitSignals(Snap);

            const TCHAR* ShotName = nullptr;
            if (Frame == 35)       ShotName = TEXT("01_pit_exit_green.png");
            else if (Frame == 48)  ShotName = TEXT("02_pit_exit_red.png");
            else if (Frame == 72)  ShotName = TEXT("03_timing_tower_green.png");
            else if (Frame == 92)  ShotName = TEXT("04_timing_tower_yellow.png");
            else if (Frame == 125) ShotName = TEXT("05_venue_pit_buildings.png");

            if (ShotName)
            {
                const FString Path = OutDir / ShotName;
                FScreenshotRequest::RequestScreenshot(Path, false, false);
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR WAVE2 SHOT frame=%d path=%s pitUploads=%d towerUploads=%d duskWeight=%.2f"),
                    Frame, *Path, MutableRT.PitExitUploadCount, MutableRT.TimingTowerUploadCount,
                    MutableRT.AppliedVenueDuskWeight);
            }
            if (Frame >= 136)
            {
                FPlatformMisc::RequestExit(false);
            }
        });
}
#endif

} // namespace TourTrackLiveSignals
