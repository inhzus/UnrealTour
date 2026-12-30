#include "TourMenuPrewarmer.h"
#include "TourModeInternal.h"
#include "../Audio/TourAudioBank.h"
#include "../TourRacingDriver.h"
#include "../TourRoute.h"
#include "../Track/SpaCircuitBuilder.h"
#include "../Track/SuzukaCircuitBuilder.h"
#include "../Track/MonzaCircuitBuilder.h"
#include "../Track/TourTrackCache.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include "Async/Async.h"
#include "Engine/StaticMesh.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "LocalVertexFactory.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "PSOPrecacheMaterial.h"
#include "UObject/UObjectGlobals.h"

FTourMenuPrewarmer::FTourMenuPrewarmer()
    : AsyncGuard(MakeShared<FAsyncGuardState, ESPMode::ThreadSafe>())
{
}

FTourMenuPrewarmer::~FTourMenuPrewarmer()
{
    AsyncGuard->bAlive.Store(false);
    Reset();
}

void FTourMenuPrewarmer::Reset()
{
    ++Generation;
    ++AsyncGuard->StreamGeneration;

    for (FInFlightBatch& Batch : InFlightBatches)
    {
        if (Batch.Handle.IsValid())
        {
            Batch.Handle->CancelHandle();
        }
    }
    InFlightBatches.Reset();
    InFlightAssetCount = 0;

    for (TSharedPtr<FStreamableHandle>& Handle : CompletedHandles)
    {
        if (Handle.IsValid())
        {
            Handle->ReleaseHandle();
        }
    }
    CompletedHandles.Reset();

    if (CpuPrepFuture.IsValid())
    {
        CpuPrepFuture.Wait();
        CpuPrepFuture = TFuture<void>();
    }
    bHasActiveKey = false;
    bCpuPrepDone.Store(false);
    AssetQueue.Reset();
    AssetCursor = 0;
    PostLoadCooldownRemainingFrames = 0;
    QueuedAssetSet.Reset();
    PrewarmedObjectSet.Reset();
    PrewarmedAssets.Reset();
    ReleasePrecachedPsos();
    RestoreUncookedAsyncTimeLimits();
}

void FTourMenuPrewarmer::ApplyUncookedAsyncTimeLimits()
{
    if (bUncookedTimeLimitApplied) return;
    IConsoleManager& Console = IConsoleManager::Get();
    IConsoleVariable* TimeLimitVar = Console.FindConsoleVariable(TEXT("s.AsyncLoadingTimeLimit"));
    IConsoleVariable* PriorityExtraVar = Console.FindConsoleVariable(TEXT("s.PriorityAsyncLoadingExtraTime"));
    if (TimeLimitVar && ((TimeLimitVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode))
    {
        SavedAsyncLoadingTimeLimitMs = TimeLimitVar->GetFloat();
        TimeLimitVar->Set(UncookedAsyncLoadingTimeLimitMs, ECVF_SetByCode);
    }
    if (PriorityExtraVar && ((PriorityExtraVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode))
    {
        SavedPriorityAsyncExtraTimeMs = PriorityExtraVar->GetFloat();
        PriorityExtraVar->Set(UncookedPriorityAsyncExtraTimeMs, ECVF_SetByCode);
    }
    bUncookedTimeLimitApplied = true;
}

void FTourMenuPrewarmer::RestoreUncookedAsyncTimeLimits()
{
    if (!bUncookedTimeLimitApplied) return;
    IConsoleManager& Console = IConsoleManager::Get();
    IConsoleVariable* TimeLimitVar = Console.FindConsoleVariable(TEXT("s.AsyncLoadingTimeLimit"));
    IConsoleVariable* PriorityExtraVar = Console.FindConsoleVariable(TEXT("s.PriorityAsyncLoadingExtraTime"));
    if (TimeLimitVar && ((TimeLimitVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode) && SavedAsyncLoadingTimeLimitMs > 0.0f)
    {
        TimeLimitVar->Set(SavedAsyncLoadingTimeLimitMs, ECVF_SetByCode);
    }
    if (PriorityExtraVar && ((PriorityExtraVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode))
    {
        PriorityExtraVar->Set(SavedPriorityAsyncExtraTimeMs, ECVF_SetByCode);
    }
    bUncookedTimeLimitApplied = false;
}

FTourMenuPrewarmer::FSelectionKey FTourMenuPrewarmer::MakeKey(
    const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings)
{
    FSelectionKey K;
    K.CircuitId = TourMenu::GetTrack(Menu).CircuitId;
    K.Difficulty = Settings.AiDifficulty;
    K.PhysicsMode = Settings.PhysicsMode;
    K.BrakeMode = Settings.BrakeMode;
    K.GripScale = Settings.GripScale;
    K.AiSpeedCapKph = Settings.AiSpeedCapKph;
    K.ResolvedTireCompound = TourMenu::EffectiveStartingTireCompound(Menu);
    K.bWetWeatherPreset = TourAtmosphere::IsDynamicWeatherPreset(Menu.Weather)
        || TourAtmosphere::IsRainWeatherState(TourMenu::EffectiveResolvedWeatherState(Menu));
    return K;
}

bool FTourMenuPrewarmer::IsReadyForSelection(
    const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings) const
{
    if (!bHasActiveKey) return false;
    if (MakeKey(Menu, Settings) != ActiveKey) return false;
    return TourSound::FSampleBank::IsPrewarmReady()
        && bCpuPrepDone.Load()
        && (AssetCursor >= AssetQueue.Num())
        && InFlightBatches.IsEmpty();
}

void FTourMenuPrewarmer::TryPrecacheMaterialPsosAsync(UMaterialInterface* Mat)
{
    if (!Mat || PrewarmedPsoMaterialSet.Contains(Mat)) return;
    PrewarmedPsoMaterialSet.Add(Mat);
    if (!IsComponentPSOPrecachingEnabled()) return;

    FPSOPrecacheParams PrecacheParams;
    PrecacheParams.bDefaultMaterial = false;
    PrecacheParams.bCastShadow = true;
    const FVertexFactoryType* LocalVf = &FLocalVertexFactory::StaticType;
    const int32 PrevNum = PrewarmedPsoRequestIDs.Num();
    Mat->PrecachePSOs(MakeArrayView(&LocalVf, 1), PrecacheParams, EPSOPrecachePriority::Low, PrewarmedPsoRequestIDs);
    const int32 Added = PrewarmedPsoRequestIDs.Num() - PrevNum;
    PrewarmedPsoRequestCount += (Added > 0) ? Added : 1;
}

void FTourMenuPrewarmer::ReleasePrecachedPsos()
{
    if (!PrewarmedPsoRequestIDs.IsEmpty())
    {
        ReleasePSOPrecacheData(PrewarmedPsoRequestIDs);
        PrewarmedPsoRequestIDs.Reset();
    }
    PrewarmedPsoMaterialSet.Reset();
    PrewarmedPsoRequestCount = 0;
}

void FTourMenuPrewarmer::TrackPrewarmedObject(UObject* Obj)
{
    if (!Obj) return;
    if (!PrewarmedObjectSet.Contains(Obj))
    {
        PrewarmedObjectSet.Add(Obj);
        PrewarmedAssets.Emplace(Obj);
        if (UMaterialInterface* Mat = Cast<UMaterialInterface>(Obj))
        {
            TryPrecacheMaterialPsosAsync(Mat);
        }
        else if (UStaticMesh* Mesh = Cast<UStaticMesh>(Obj))
        {
            for (const FStaticMaterial& Slot : Mesh->GetStaticMaterials())
            {
                if (Slot.MaterialInterface)
                {
                    TryPrecacheMaterialPsosAsync(Slot.MaterialInterface);
                }
            }
        }
    }
}

int32 FTourMenuPrewarmer::HarvestCompletedHandles()
{
    int32 CompletedCount = 0;
    for (int32 Idx = InFlightBatches.Num() - 1; Idx >= 0; --Idx)
    {
        FInFlightBatch& Batch = InFlightBatches[Idx];
        if (!Batch.Handle.IsValid())
        {
            InFlightAssetCount = FMath::Max(0, InFlightAssetCount - Batch.RequestedCount);
            InFlightBatches.RemoveAtSwap(Idx);
            continue;
        }
        if (Batch.Handle->HasLoadCompleted() || Batch.Handle->WasCanceled())
        {
            if (Batch.Handle->HasLoadCompleted())
            {
                TArray<UObject*> Loaded;
                Batch.Handle->GetLoadedAssets(Loaded);
                for (UObject* Obj : Loaded)
                {
                    TrackPrewarmedObject(Obj);
                }
                CompletedHandles.Add(MoveTemp(Batch.Handle));
                ++CompletedCount;
            }
            InFlightAssetCount = FMath::Max(0, InFlightAssetCount - Batch.RequestedCount);
            InFlightBatches.RemoveAtSwap(Idx);
        }
    }
    return CompletedCount;
}

void FTourMenuPrewarmer::BuildAssetQueue(TourTrackRegistry::ETourCircuitId CircuitId)
{
    auto Enqueue = [this](const FString& Path)
    {
        if (Path.IsEmpty() || QueuedAssetSet.Contains(Path)) return;
        QueuedAssetSet.Add(Path);
        AssetQueue.Add(Path);
    };

    // 1. Rival GT3 & SU7 static meshes + brake light materials so 8-car grid spawn pays 0 disk I/O.
    for (const TourVehicleRegistry::FVehicleEntry& Veh : TourVehicleRegistry::All())
    {
        if (Veh.bUsesSplitStaticPackage)
        {
            Enqueue(Veh.AssetPath(TEXT("SM"), TEXT("Shell")));
            Enqueue(Veh.AssetPath(TEXT("SM"), TEXT("ShadowProxy")));
            for (int32 C = 0; C < 4; ++C)
            {
                Enqueue(Veh.AssetPath(TEXT("SM"), TEXT("Wheel"), C));
                Enqueue(Veh.AssetPath(TEXT("SM"), TEXT("Brake"), C));
            }
            Enqueue(Veh.AssetPath(TEXT("MI"), Veh.BrakeLightMaterialPart));
        }
    }
    Enqueue(TEXT("/Game/Vehicle/SM_Sable_Shell.SM_Sable_Shell"));
    Enqueue(TEXT("/Game/Vehicle/SM_Sable_WheelL.SM_Sable_WheelL"));
    Enqueue(TEXT("/Game/Vehicle/SM_Sable_WheelR.SM_Sable_WheelR"));
    Enqueue(TEXT("/Game/Vehicle/SM_Sable_BrakeL.SM_Sable_BrakeL"));
    Enqueue(TEXT("/Game/Vehicle/SM_Sable_BrakeR.SM_Sable_BrakeR"));
    Enqueue(TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"));

    // 2. Core track, VFX, Rain v2.1 / Perf 1.3 shared materials & LUTs + offline-cooked Nanite tiles (N-track).
    Enqueue(TEXT("/Game/Surface/M_Track.M_Track"));
    Enqueue(TEXT("/Game/Surface/M_Car.M_Car"));
    Enqueue(TEXT("/Game/Surface/M_Glazing.M_Glazing"));
    Enqueue(TEXT("/Game/Surface/M_ContactAO.M_ContactAO"));
    Enqueue(TEXT("/Game/Surface/M_DynamicSkidmark.M_DynamicSkidmark"));
    Enqueue(TEXT("/Game/Surface/M_TireSmokePlume.M_TireSmokePlume"));
    Enqueue(TEXT("/Game/Surface/M_ExhaustBackfire.M_ExhaustBackfire"));
    Enqueue(TEXT("/Game/Surface/M_HeadlightHalo.M_HeadlightHalo"));
    Enqueue(TEXT("/Game/Surface/M_TourRainStreaks.M_TourRainStreaks"));
    Enqueue(TEXT("/Game/Rendering/MPC_TourWeather.MPC_TourWeather"));
    Enqueue(TEXT("/Game/Rendering/T_TrackWetness_Default.T_TrackWetness_Default"));
    Enqueue(TEXT("/Game/Rendering/T_IES_GT3_Endurance.T_IES_GT3_Endurance"));
    Enqueue(TEXT("/Game/Rendering/T_TireWetSpray_NoiseLUT.T_TireWetSpray_NoiseLUT"));
    Enqueue(TEXT("/Game/Rendering/T_RainLens_VoronoiLUT.T_RainLens_VoronoiLUT"));
    Enqueue(TEXT("/Game/Rendering/M_TourRainVolume.M_TourRainVolume"));
    Enqueue(TEXT("/Game/Rendering/M_TireWetSpray.M_TireWetSpray"));
    Enqueue(TEXT("/Game/Rendering/M_PP_RainLens.M_PP_RainLens"));
    Enqueue(TEXT("/Game/UnrealTour/VFX/NS_TourRainGPU.NS_TourRainGPU"));
    Enqueue(TEXT("/Game/UnrealTour/VFX/M_TourRainDropParticle.M_TourRainDropParticle"));
    Enqueue(TEXT("/Game/UnrealTour/VFX/M_TourRainBokehParticle.M_TourRainBokehParticle"));
    Enqueue(TEXT("/Game/UnrealTour/VFX/M_TourRainMicroSplash.M_TourRainMicroSplash"));
    Enqueue(TEXT("/Game/UnrealTour/VFX/T_RainRipple_4Ch.T_RainRipple_4Ch"));
    Enqueue(TEXT("/Game/Track/MI_CatchFenceWire.MI_CatchFenceWire"));
    // Perf 1.4-A4: Live Circuit Wave 1A dynamic FIA marshal LED & split windsock assets.
    Enqueue(TEXT("/Game/Track/ArchKit/Materials/M_MarshalLED_Dynamic.M_MarshalLED_Dynamic"));
    Enqueue(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_WindsockCone.SM_ArchKit_FIA_WindsockCone"));
    Enqueue(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_WindsockMast.SM_ArchKit_FIA_WindsockMast"));
    // Perf 2.2 Wave 2.2A (A2): Track 2.0-C Wave 2 Dusk emissive/live-signal & Perf 1.4B wet-road LUT assets.
    Enqueue(TEXT("/Game/Track/ArchKit/Materials/MPC_TrackVenueLighting.MPC_TrackVenueLighting"));
    Enqueue(TEXT("/Game/Track/ArchKit/Materials/M_PitExitLight_Dynamic.M_PitExitLight_Dynamic"));
    Enqueue(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitExitLight.SM_ArchKit_FIA_PitExitLight"));
    Enqueue(TEXT("/Game/Track/ArchKit/Materials/M_TimingTowerLED_Dynamic.M_TimingTowerLED_Dynamic"));
    Enqueue(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingTower.SM_ArchKit_FIA_TimingTower"));
    Enqueue(TEXT("/Game/Rendering/T_WetRoad_PuddleCapillaryLUT.T_WetRoad_PuddleCapillaryLUT"));
    // Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Prewarm Track 3.0 & Visuals 3.0 W1-W4 shaders, atlases & shared blur mesh.
    Enqueue(TEXT("/Game/Vehicle/M_WheelRadialBlur.M_WheelRadialBlur"));
    Enqueue(TEXT("/Game/Vehicle/SM_WheelRadialBlurDisc.SM_WheelRadialBlurDisc"));
    Enqueue(TEXT("/Game/Vehicle/Shared/T_MicroFlakeNormal_256.T_MicroFlakeNormal_256"));
    Enqueue(TEXT("/Game/Vehicle/Shared/T_VehicleRainDroplets_Packed.T_VehicleRainDroplets_Packed"));
    Enqueue(TEXT("/Game/Rendering/Clouds/M_TourVolumetricClouds.M_TourVolumetricClouds"));
    Enqueue(TEXT("/Game/Rendering/Clouds/T_CloudWeatherMap_512.T_CloudWeatherMap_512"));
    Enqueue(TEXT("/Game/Rendering/Clouds/T_CloudDetail_256.T_CloudDetail_256"));
    Enqueue(TEXT("/Game/Track/M_TrackGridPaint.M_TrackGridPaint"));
    Enqueue(TEXT("/Game/Track/ArchKit/Materials/M_TrackArchTrimSheet.M_TrackArchTrimSheet"));
    Enqueue(TEXT("/Game/Track/PBR/T_PBR_TrackWeatheringAtlas_Base.T_PBR_TrackWeatheringAtlas_Base"));
    Enqueue(TEXT("/Game/Track/PBR/T_PBR_TrackWeatheringAtlas_Normal.T_PBR_TrackWeatheringAtlas_Normal"));
    Enqueue(TEXT("/Game/Track/PBR/T_PBR_TrackWeatheringAtlas_ORM.T_PBR_TrackWeatheringAtlas_ORM"));
    if (CircuitId == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
    {
        Enqueue(TEXT("/Game/Track/MI_GrassTuft_Silverstone.MI_GrassTuft_Silverstone"));
    }
    else if (CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
    {
        Enqueue(TEXT("/Game/Track/MI_GrassTuft_Spa.MI_GrassTuft_Spa"));
    }
    else if (CircuitId == TourTrackRegistry::ETourCircuitId::SuzukaGP)
    {
        Enqueue(TEXT("/Game/Track/MI_GrassTuft_Suzuka.MI_GrassTuft_Suzuka"));
    }
    else if (CircuitId == TourTrackRegistry::ETourCircuitId::MonzaGP)
    {
        Enqueue(TEXT("/Game/Track/Monza/Materials/MI_MonzaGrassTuft.MI_MonzaGrassTuft"));
    }
    const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(CircuitId);
    for (const FString& MatPath : Desc.PrewarmMaterials)
    {
        Enqueue(MatPath);
    }
    if (Desc.NaniteManifestRelPath && *Desc.NaniteManifestRelPath
        && Desc.NaniteAssetRoot && *Desc.NaniteAssetRoot)
    {
        FString ManifestText;
        if (FFileHelper::LoadFileToString(ManifestText, *(FPaths::ProjectContentDir() / Desc.NaniteManifestRelPath)))
        {
            TArray<FString> Lines;
            ManifestText.ParseIntoArrayLines(Lines, true);
            for (const FString& Raw : Lines)
            {
                const FString Line = Raw.TrimStartAndEnd();
                if (Line.IsEmpty() || Line.StartsWith(TEXT("#")) || Line.StartsWith(TEXT("VERSION"))) continue;
                TArray<FString> Parts;
                Line.ParseIntoArrayWS(Parts);
                if (Parts.Num() >= 2)
                {
                    Enqueue(FString::Printf(TEXT("%s/%s.%s"), Desc.NaniteAssetRoot, *Parts[1], *Parts[1]));
                }
            }
        }
    }
}

void FTourMenuPrewarmer::StartForSelection(const FSelectionKey& Key, const TourSettings::FTourSettings& Settings)
{
    ActiveKey = Key;
    bHasActiveKey = true;
    const uint32 MyGen = ++Generation;
    bCpuPrepDone.Store(false);

    // 1. Kick off 61-WAV audio sample bank pre-load on thread pool (idempotent, 0 ms GT).
    TourSound::FSampleBank::StartAsyncPrewarm();

    // 2. Append any unqueued assets for this circuit to the GT frame-budgeted streaming queue.
    BuildAssetQueue(Key.CircuitId);

    // 3. Kick off pure-CPU selected-circuit prep (GroundMask disk/memory warm, SpaGeometry warm,
    //    and AI TUMFTM QP + TourAICircuitTopology pre-solve for all grid vehicles & personalities).
    const TourSettings::FTourSettings SettingsCopy = Settings;
    const TourTrackRegistry::ETourCircuitId TargetCircuit = Key.CircuitId;
    CpuPrepFuture = Async(EAsyncExecution::ThreadPool, [this, MyGen, TargetCircuit, SettingsCopy]()
    {
        if (Generation.Load() != MyGen) return;

        // 3a. Warm survey + route.
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(TargetCircuit);
        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);
        if (Generation.Load() != MyGen) return;

        // 3b. Warm GroundMask bundle (load from disk into in-memory cache; for Spa also warm
        //     SpaGeometry + GroundMask if cold on disk!).
        if (!TourTrackCache::IsCacheDisabled())
        {
            if (TargetCircuit == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
            {
                const uint64 MaskHash = TourTrackCache::ComputeSilverstoneGroundMaskHash();
                if (!TourTrackCache::FindInMemoryGroundMaskBundle(TargetCircuit, MaskHash).IsValid())
                {
                    TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle =
                        MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
                    if (TourTrackCache::LoadGroundMaskBundle(TargetCircuit, MaskHash, *Bundle))
                    {
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                    }
                }
            }
            else if (TargetCircuit == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
            {
                const uint64 MaskHash = TourTrackCache::ComputeSpaGroundMaskHash(*Survey);
                const uint64 GeoHash = TourTrackCache::ComputeSpaGeometryBuilderHash(*Survey);
                if (!TourTrackCache::FindInMemoryGroundMaskBundle(TargetCircuit, MaskHash).IsValid())
                {
                    TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle =
                        MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
                    if (TourTrackCache::LoadGroundMaskBundle(TargetCircuit, MaskHash, *Bundle))
                    {
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                    }
                    else
                    {
                        // Cold Spa disk cache: build pure-CPU Spa geometry + GroundMask + 2K pixels off GT!
                        TourCircuit::FSpaBuildGeometry Geo;
                        TourCircuit::FSpaGroundMask SpaMask;
                        TourCircuit::BuildSpaGeometry(*Survey, Geo, &SpaMask, nullptr, /*bBuildVisualTerrain=*/false);
                        if (Generation.Load() != MyGen) return;

                        TArray<FColor> Pixels;
                        SpaMask.BuildDistanceTexturePixels(Pixels);
                        TSharedRef<TourCircuit::FGroundSurfaceGrid> SurfGrid =
                            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
                                SpaMask.MinX, SpaMask.MinY, TourCircuit::FSpaGroundMask::CellCm,
                                SpaMask.NX, SpaMask.NY, SpaMask.Flags,
                                TourCircuit::FSpaGroundMask::FlagPaved, TourCircuit::FSpaGroundMask::FlagGravel);

                        Bundle->MinX = SpaMask.MinX;
                        Bundle->MinY = SpaMask.MinY;
                        Bundle->MaxX = SpaMask.MaxX;
                        Bundle->MaxY = SpaMask.MaxY;
                        Bundle->NX = SpaMask.NX;
                        Bundle->NY = SpaMask.NY;
                        Bundle->Flags = MoveTemp(SpaMask.Flags);
                        Bundle->DistBorder = MoveTemp(SpaMask.DistBorder);
                        Bundle->DistBarrier = MoveTemp(SpaMask.DistBarrier);
                        Bundle->DistGravel = MoveTemp(SpaMask.DistGravel);
                        Bundle->DistGrass = MoveTemp(SpaMask.DistGrass);
                        Bundle->SurfaceGrid = *SurfGrid;
                        Bundle->TexSize = 2048;
                        Bundle->TexPixels = MoveTemp(Pixels);
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                        TourTrackCache::SaveGroundMaskBundle(TargetCircuit, MaskHash, *Bundle);

                        TourTrackCache::FCachedSpaGeometryBundle GeoBundle;
                        GeoBundle.Road = MoveTemp(Geo.Road);
                        GeoBundle.Kerbs = MoveTemp(Geo.Kerbs);
                        GeoBundle.Trim = MoveTemp(Geo.Trim);
                        GeoBundle.RunoffAsphalt = MoveTemp(Geo.RunoffAsphalt);
                        GeoBundle.RunoffGravel = MoveTemp(Geo.RunoffGravel);
                        GeoBundle.Guardrails = MoveTemp(Geo.Guardrails);
                        GeoBundle.TyreBarriers = MoveTemp(Geo.TyreBarriers);
                        GeoBundle.TerrainCollision = MoveTemp(Geo.TerrainCollision);
                        TourTrackCache::SaveSpaGeometryBundle(GeoHash, GeoBundle);
                    }
                }
            }
            else if (TargetCircuit == TourTrackRegistry::ETourCircuitId::SuzukaGP)
            {
                const FString FallbackRel(TEXT("Suzuka/TerrainFallback.bin"));
                const uint64 MaskHash = TourTrackCache::ComputeCircuitGroundMaskHash(TargetCircuit, *Survey, FallbackRel);
                const uint64 GeoHash = TourTrackCache::ComputeCircuitGeometryBuilderHash(TargetCircuit, *Survey, FallbackRel);
                if (!TourTrackCache::FindInMemoryGroundMaskBundle(TargetCircuit, MaskHash).IsValid())
                {
                    TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle =
                        MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
                    if (TourTrackCache::LoadGroundMaskBundle(TargetCircuit, MaskHash, *Bundle))
                    {
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                    }
                    else
                    {
                        TourCircuit::FSuzukaBuildGeometry Geo;
                        TourCircuit::FSuzukaGroundMask SuzukaMask;
                        const bool bHasSuzukaNanite = IFileManager::Get().FileExists(
                            *(FPaths::ProjectContentDir() / TEXT("Suzuka/VenueNanite.manifest")));
                        TourCircuit::BuildSuzukaGeometry(*Survey, Geo, &SuzukaMask, nullptr, /*bBuildVisualTerrain=*/!bHasSuzukaNanite);
                        if (Generation.Load() != MyGen) return;

                        TArray<FColor> Pixels;
                        SuzukaMask.BuildDistanceTexturePixels(Pixels);
                        TSharedRef<TourCircuit::FGroundSurfaceGrid> SurfGrid =
                            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
                                SuzukaMask.MinX, SuzukaMask.MinY, TourCircuit::FSuzukaGroundMask::CellCm,
                                SuzukaMask.NX, SuzukaMask.NY, SuzukaMask.Flags,
                                TourCircuit::FSuzukaGroundMask::FlagPaved, TourCircuit::FSuzukaGroundMask::FlagGravel);

                        Bundle->MinX = SuzukaMask.MinX;
                        Bundle->MinY = SuzukaMask.MinY;
                        Bundle->MaxX = SuzukaMask.MaxX;
                        Bundle->MaxY = SuzukaMask.MaxY;
                        Bundle->NX = SuzukaMask.NX;
                        Bundle->NY = SuzukaMask.NY;
                        Bundle->Flags = MoveTemp(SuzukaMask.Flags);
                        Bundle->DistBorder = MoveTemp(SuzukaMask.DistBorder);
                        Bundle->DistBarrier = MoveTemp(SuzukaMask.DistBarrier);
                        Bundle->DistGravel = MoveTemp(SuzukaMask.DistGravel);
                        Bundle->DistGrass = MoveTemp(SuzukaMask.DistGrass);
                        Bundle->SurfaceGrid = *SurfGrid;
                        Bundle->TexSize = 2048;
                        Bundle->TexPixels = MoveTemp(Pixels);
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                        TourTrackCache::SaveGroundMaskBundle(TargetCircuit, MaskHash, *Bundle);

                        TourTrackCache::FCachedCircuitGeometryBundle GeoBundle;
                        GeoBundle.Road = MoveTemp(Geo.Road);
                        GeoBundle.Kerbs = MoveTemp(Geo.Kerbs);
                        GeoBundle.Trim = MoveTemp(Geo.Trim);
                        GeoBundle.RunoffAsphalt = MoveTemp(Geo.RunoffAsphalt);
                        GeoBundle.RunoffGravel = MoveTemp(Geo.RunoffGravel);
                        GeoBundle.Guardrails = MoveTemp(Geo.Guardrails);
                        GeoBundle.TyreBarriers = MoveTemp(Geo.TyreBarriers);
                        GeoBundle.TerrainCollision = MoveTemp(Geo.TerrainCollision);
                        if (!bHasSuzukaNanite)
                        {
                            GeoBundle.Structures = MoveTemp(Geo.Structures);
                            GeoBundle.Terrain = MoveTemp(Geo.Terrain);
                            GeoBundle.NearTerrain = MoveTemp(Geo.NearTerrain);
                        }
                        TourTrackCache::SaveCircuitGeometryBundle(TargetCircuit, GeoHash, GeoBundle);
                    }
                }
            }
            else if (TargetCircuit == TourTrackRegistry::ETourCircuitId::MonzaGP)
            {
                const FString FallbackRel(TEXT("Monza/TerrainFallback.bin"));
                const uint64 MaskHash = TourTrackCache::ComputeCircuitGroundMaskHash(TargetCircuit, *Survey, FallbackRel);
                const uint64 GeoHash = TourTrackCache::ComputeCircuitGeometryBuilderHash(TargetCircuit, *Survey, FallbackRel);
                if (!TourTrackCache::FindInMemoryGroundMaskBundle(TargetCircuit, MaskHash).IsValid())
                {
                    TSharedRef<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle =
                        MakeShared<TourTrackCache::FCachedGroundMaskBundle, ESPMode::ThreadSafe>();
                    if (TourTrackCache::LoadGroundMaskBundle(TargetCircuit, MaskHash, *Bundle))
                    {
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                    }
                    else
                    {
                        TourCircuit::FMonzaBuildGeometry Geo;
                        TourCircuit::FMonzaGroundMask MonzaMask;
                        const bool bHasMonzaNanite = IFileManager::Get().FileExists(
                            *(FPaths::ProjectContentDir() / TEXT("Monza/VenueNanite.manifest")));
                        TourCircuit::BuildMonzaGeometry(*Survey, Geo, &MonzaMask, nullptr, /*bBuildVisualTerrain=*/!bHasMonzaNanite);
                        if (Generation.Load() != MyGen) return;

                        TArray<FColor> Pixels;
                        MonzaMask.BuildDistanceTexturePixels(Pixels);
                        TSharedRef<TourCircuit::FGroundSurfaceGrid> SurfGrid =
                            TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
                                MonzaMask.MinX, MonzaMask.MinY, TourCircuit::FMonzaGroundMask::CellCm,
                                MonzaMask.NX, MonzaMask.NY, MonzaMask.Flags,
                                TourCircuit::FMonzaGroundMask::FlagPaved, TourCircuit::FMonzaGroundMask::FlagGravel);

                        Bundle->MinX = MonzaMask.MinX;
                        Bundle->MinY = MonzaMask.MinY;
                        Bundle->MaxX = MonzaMask.MaxX;
                        Bundle->MaxY = MonzaMask.MaxY;
                        Bundle->NX = MonzaMask.NX;
                        Bundle->NY = MonzaMask.NY;
                        Bundle->Flags = MoveTemp(MonzaMask.Flags);
                        Bundle->DistBorder = MoveTemp(MonzaMask.DistBorder);
                        Bundle->DistBarrier = MoveTemp(MonzaMask.DistBarrier);
                        Bundle->DistGravel = MoveTemp(MonzaMask.DistGravel);
                        Bundle->DistGrass = MoveTemp(MonzaMask.DistGrass);
                        Bundle->SurfaceGrid = *SurfGrid;
                        Bundle->TexSize = 2048;
                        Bundle->TexPixels = MoveTemp(Pixels);
                        TourTrackCache::StoreInMemoryGroundMaskBundle(TargetCircuit, MaskHash, Bundle);
                        TourTrackCache::SaveGroundMaskBundle(TargetCircuit, MaskHash, *Bundle);

                        TourTrackCache::FCachedCircuitGeometryBundle GeoBundle;
                        GeoBundle.Road = MoveTemp(Geo.Road);
                        GeoBundle.Kerbs = MoveTemp(Geo.Kerbs);
                        GeoBundle.Trim = MoveTemp(Geo.Trim);
                        GeoBundle.RunoffAsphalt = MoveTemp(Geo.RunoffAsphalt);
                        GeoBundle.RunoffGravel = MoveTemp(Geo.RunoffGravel);
                        GeoBundle.Guardrails = MoveTemp(Geo.Guardrails);
                        GeoBundle.TyreBarriers = MoveTemp(Geo.TyreBarriers);
                        GeoBundle.TerrainCollision = MoveTemp(Geo.TerrainCollision);
                        GeoBundle.Structures = MoveTemp(Geo.Structures);
                        if (!bHasMonzaNanite)
                        {
                            GeoBundle.Terrain = MoveTemp(Geo.Terrain);
                            GeoBundle.NearTerrain = MoveTemp(Geo.NearTerrain);
                        }
                        TourTrackCache::SaveCircuitGeometryBundle(TargetCircuit, GeoHash, GeoBundle);
                    }
                }
            }
        }
        if (Generation.Load() != MyGen) return;

        // 3c. Pre-solve SharedHighBrakePlan + all 3 AI personalities for every registered vehicle.
        const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(SettingsCopy.AiDifficulty);
        const int32 AiCap = SettingsCopy.AiSpeedCapKph > 0 ? FMath::Clamp(SettingsCopy.AiSpeedCapKph, 100, 173) : 0;
        TArray<TourDrive::FRacingDriver::FPlanBatchRequest> Batch;
        for (const TourVehicleRegistry::FVehicleEntry& Veh : TourVehicleRegistry::All())
        {
            if (Generation.Load() != MyGen) return;
            TourUltra::FVehicleState TempState;
            TourSettings::FTourSettings EffSettings = SettingsCopy;
            const bool bGt3 = Veh.bGT3();
            if (bGt3)
            {
                EffSettings.PhysicsMode = TourSettings::EPhysicsMode::Overhaul;
                TempState.Profile = TourVehicleRegistry::MakeProfile(Veh);
            }
            TourSettings::ApplyPhysics(EffSettings, TempState);
            const bool bCompat = (SettingsCopy.PhysicsMode == TourSettings::EPhysicsMode::Compat) && !bGt3;

            TourDrive::FVehicleEnvelope Env;
            if (bGt3) Env.UseGT3(SettingsCopy.GripScale, TempState);
            else Env.UseUltra(SettingsCopy.GripScale, bCompat, *SettingsCopy.BrakeMode);
            const FVector CollExt = !Veh.CollisionExtentCm.IsZero()
                ? Veh.CollisionExtentCm : TourVehicleRegistry::DefaultSU7CollisionExtentCm;
            Env.HalfWidth = FMath::Max(Env.HalfWidth, 0.01 * CollExt.Y);

            TourDrive::FRacingDriver::BuildSharedHighPlan(Route, Env, 0.0);

            for (uint8 P = 0; P < uint8(TourDrive::EAIPersonality::Count); ++P)
            {
                TourDrive::FRacingDriver::FPlanBatchRequest Req;
                Req.Vehicle = Env;
                Req.SpeedCapKph = double(AiCap);
                Req.Difficulty = Diff;
                Req.Personality = static_cast<TourDrive::EAIPersonality>(P);
                Batch.Add(Req);
            }
        }
        if (Generation.Load() != MyGen) return;
        TourDrive::FRacingDriver::PrewarmPlansBatch(Route, Batch);

        if (Generation.Load() == MyGen)
        {
            bCpuPrepDone.Store(true);
        }
    });
}

void FTourMenuPrewarmer::Tick(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings,
    float LastFrameDt, double BudgetMs)
{
    (void)BudgetMs;
    const FEffectiveThrottleConfig Throttle = ResolveThrottleConfig(IsAsyncLoadingMultithreaded());
    const int32 Harvested = HarvestCompletedHandles();
    if (Harvested > 0 && Throttle.PostLoadCooldownFrames > 0)
    {
        PostLoadCooldownRemainingFrames = FMath::Max(PostLoadCooldownRemainingFrames, Throttle.PostLoadCooldownFrames);
    }

    const FSelectionKey Key = MakeKey(Menu, Settings);
    if (!bHasActiveKey || Key != ActiveKey)
    {
        StartForSelection(Key, Settings);
        return; // Give the newly spawned background thread a frame before async asset streaming
    }

    if (AssetCursor >= AssetQueue.Num())
    {
        if (InFlightBatches.IsEmpty())
        {
            RestoreUncookedAsyncTimeLimits();
        }
        return;
    }

    // P1.2-D1: In uncooked single-threaded AsyncLoading2 mode, defer initial GT async load until
    // Menu.Clock clears the opening reveal/settle window (0.35 s) and honor post-load cooldown frames.
    if (Throttle.bSingleThreadedThrottle && Menu.Clock < Throttle.StartDelaySec)
    {
        return;
    }

    if (PostLoadCooldownRemainingFrames > 0)
    {
        --PostLoadCooldownRemainingFrames;
        return;
    }

    // Bound concurrent in-flight async batches (8x2 cooked multithreaded; 1x1 uncooked single-threaded).
    if (InFlightBatches.Num() >= Throttle.MaxInFlightBatches)
    {
        return;
    }

    // Protect Menu 64+ FPS 1% Low target: defer new async submissions if previous frame exceeded guard dt.
    if (LastFrameDt > Throttle.FrameDtGuardSec)
    {
        return;
    }

    if (Throttle.bSingleThreadedThrottle)
    {
        ApplyUncookedAsyncTimeLimits();
    }

    TArray<FSoftObjectPath> BatchPaths;
    BatchPaths.Reserve(Throttle.BatchSize);
    int32 ResidentHits = 0;

    while (AssetCursor < AssetQueue.Num()
        && BatchPaths.Num() < Throttle.BatchSize
        && ResidentHits < PrewarmMaxResidentScanPerFrame)
    {
        const FString& Path = AssetQueue[AssetCursor++];
        // Zero-I/O fast path when asset is already resident in memory (never triggers FlushAsyncLoading).
        if (UObject* AlreadyLoaded = FindObject<UObject>(nullptr, *Path))
        {
            TrackPrewarmedObject(AlreadyLoaded);
            ++ResidentHits;
            continue;
        }
        FSoftObjectPath SoftPath(Path);
        if (SoftPath.IsValid())
        {
            BatchPaths.Add(MoveTemp(SoftPath));
        }
    }

    if (BatchPaths.IsEmpty())
    {
        return;
    }

    const int32 BatchCount = BatchPaths.Num();
    const uint32 StreamGen = AsyncGuard->StreamGeneration.Load();
    TSharedRef<FAsyncGuardState, ESPMode::ThreadSafe> GuardRef = AsyncGuard;
    const int32 CooldownOnComplete = Throttle.PostLoadCooldownFrames;
    FStreamableDelegate OnComplete = FStreamableDelegate::CreateLambda([this, GuardRef, StreamGen, CooldownOnComplete]()
    {
        if (!GuardRef->bAlive.Load() || GuardRef->StreamGeneration.Load() != StreamGen)
        {
            return;
        }
        if (HarvestCompletedHandles() > 0 && CooldownOnComplete > 0)
        {
            PostLoadCooldownRemainingFrames = FMath::Max(PostLoadCooldownRemainingFrames, CooldownOnComplete);
        }
    });

    TSharedPtr<FStreamableHandle> Handle = StreamableManager.RequestAsyncLoad(
        MoveTemp(BatchPaths),
        MoveTemp(OnComplete),
        FStreamableManager::DefaultAsyncLoadPriority,
        /*bManageActiveHandle=*/false,
        /*bStartStalled=*/false,
        TEXT("TourMenuPrewarmer"));

    if (Handle.IsValid())
    {
        ++AsyncBatchSubmitCount;
        InFlightBatches.Add(FInFlightBatch{Handle, BatchCount});
        InFlightAssetCount += BatchCount;
        if (Handle->HasLoadCompleted())
        {
            if (HarvestCompletedHandles() > 0 && CooldownOnComplete > 0)
            {
                PostLoadCooldownRemainingFrames = FMath::Max(PostLoadCooldownRemainingFrames, CooldownOnComplete);
            }
        }
    }
}
