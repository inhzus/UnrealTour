#include "TourMenuPrewarmer.h"
#include "TourModeInternal.h"
#include "../Audio/TourAudioBank.h"
#include "../TourRacingDriver.h"
#include "../TourRoute.h"
#include "../Track/SpaCircuitBuilder.h"
#include "../Track/TourTrackCache.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/UltraDrive.h"
#include "Async/Async.h"
#include "Engine/StaticMesh.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

FTourMenuPrewarmer::~FTourMenuPrewarmer()
{
    Reset();
}

void FTourMenuPrewarmer::Reset()
{
    ++Generation;
    if (CpuPrepFuture.IsValid())
    {
        CpuPrepFuture.Wait();
        CpuPrepFuture = TFuture<void>();
    }
    bHasActiveKey = false;
    bCpuPrepDone.Store(false);
    AssetQueue.Reset();
    AssetCursor = 0;
    QueuedAssetSet.Reset();
    PrewarmedAssets.Reset();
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
    return K;
}

bool FTourMenuPrewarmer::IsReadyForSelection(
    const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings) const
{
    if (!bHasActiveKey) return false;
    if (MakeKey(Menu, Settings) != ActiveKey) return false;
    return TourSound::FSampleBank::IsPrewarmReady()
        && bCpuPrepDone.Load()
        && (AssetCursor >= AssetQueue.Num());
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

    // 2. Core track materials + offline-cooked Nanite tiles for the selected circuit.
    Enqueue(TEXT("/Game/Surface/M_Track.M_Track"));
    if (CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
    {
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaRunoff.M_SpaRunoff"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaGravel.M_SpaGravel"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaTyreWall.M_SpaTyreWall"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaStructure.M_SpaStructure"));
        Enqueue(TEXT("/Game/Track/Spa/Materials/M_SpaWeathering.M_SpaWeathering"));

        FString ManifestText;
        if (FFileHelper::LoadFileToString(ManifestText, *(FPaths::ProjectContentDir() / TEXT("Spa/VenueNanite.manifest"))))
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
                    Enqueue(FString::Printf(TEXT("/Game/Track/Spa/Nanite/%s.%s"), *Parts[1], *Parts[1]));
                }
            }
        }
    }
    else
    {
        Enqueue(TEXT("/Game/Track/M_Circuit.M_Circuit"));
        Enqueue(TEXT("/Game/Track/M_Verge.M_Verge"));
        Enqueue(TEXT("/Game/Track/M_InfieldPaving.M_InfieldPaving"));
        Enqueue(TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering"));
        Enqueue(TEXT("/Game/Track/Silverstone/M_Venue.M_Venue"));
        Enqueue(TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"));
        Enqueue(TEXT("/Game/Track/Silverstone/M_SilverstoneRunoff.M_SilverstoneRunoff"));
        Enqueue(TEXT("/Game/Track/Silverstone/M_SilverstoneGravel.M_SilverstoneGravel"));

        FString ManifestText;
        if (FFileHelper::LoadFileToString(ManifestText, *(FPaths::ProjectContentDir() / TEXT("Silverstone/VenueNanite.manifest"))))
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
                    Enqueue(FString::Printf(TEXT("/Game/Track/Silverstone/Nanite/%s.%s"), *Parts[1], *Parts[1]));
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
    const FSelectionKey Key = MakeKey(Menu, Settings);
    if (!bHasActiveKey || Key != ActiveKey)
    {
        StartForSelection(Key, Settings);
        return; // Give the newly spawned background thread a frame before GT asset streaming
    }

    if (AssetCursor >= AssetQueue.Num())
    {
        return;
    }

    // Protect Menu 55+ FPS target: skip GT asset slice if previous frame exceeded 19 ms.
    if (LastFrameDt > 0.019f)
    {
        return;
    }

    const double StartSec = FPlatformTime::Seconds();
    const double BudgetSec = FMath::Clamp(BudgetMs, 0.2, 2.0) * 0.001;
    int32 LoadedThisFrame = 0;
    constexpr int32 MaxAssetsPerFrame = 2;

    while (AssetCursor < AssetQueue.Num() && LoadedThisFrame < MaxAssetsPerFrame)
    {
        const FString& Path = AssetQueue[AssetCursor++];
        if (UObject* Obj = StaticLoadObject(UObject::StaticClass(), nullptr, *Path))
        {
            PrewarmedAssets.Emplace(Obj);
        }
        ++LoadedThisFrame;
        if ((FPlatformTime::Seconds() - StartSec) >= BudgetSec)
        {
            break;
        }
    }
}
