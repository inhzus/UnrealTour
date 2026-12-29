#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "Engine/StreamableManager.h"
#include "PSOPrecache.h"
#include "Templates/Atomic.h"
#include "UObject/StrongObjectPtr.h"
#include "../Menu/TourMenuModel.h"
#include "../TourSettings.h"
#include "../Track/TourTrackRegistry.h"

// Strictly asynchronous, zero-FlushAsyncLoading Main Menu pre-warmer (P1.1-B).
// Incrementally pre-warms while the player browses HOME / GARAGE / CIRCUIT:
//   1. 61-WAV TourSound::FSampleBank on worker thread (0 ms GT)
//   2. Selected circuit CPU prep (GroundMask / SurfaceGrid / SpaGeometry disk/memory cache
//      + AI TUMFTM QP + TourAICircuitTopology plans for the selected grid/difficulty) on worker thread
//   3. Rival GT3 static meshes/materials + selected circuit Nanite tiles via FStreamableManager::RequestAsyncLoad
//      in bounded batches (0 synchronous StaticLoadObject / 0 FlushAsyncLoading stalls on GT)
// Preserves Menu Wave B-1 invariants (62+ FPS 1% Low, zero hitching, zero ATourTrack actor swaps on HOME).
class FTourMenuPrewarmer
{
public:
    // P1.1-B: Named asynchronous streaming constants for cooked/multithreaded builds (zero magic numbers).
    static constexpr int32 PrewarmAsyncBatchSize = 8;               // assets per pipelined RequestAsyncLoad batch
    static constexpr int32 PrewarmMaxInFlightBatches = 2;           // <= 2 in-flight batches keeps AsyncLoadingThread saturated
    static constexpr int32 PrewarmMaxResidentScanPerFrame = 16;     // max already-resident FindObject hits drained per tick
    static constexpr float PrewarmFrameDtGuardSec = 0.019f;         // s, defer async submission if prior frame > 19 ms
    static constexpr double PrewarmStartDelaySec = 0.05;            // s, start async IO immediately during 0.19 s menu reveal
    static constexpr double PrewarmDefaultBudgetMs = 1.6;           // ms, default Tick budget parameter

    // P1.2-D1: Conservative single-batch staggered throttling when UE runs single-threaded
    // AsyncLoading2 on Game Thread (uncooked Editor-Cmd / development builds), eliminating
    // 5-19.6 ms GT bursts and 29.5 ms UStaticMesh::InitResources() RT sync stalls during the
    // Menu opening settle window while preserving full 8x2 pipelining on cooked builds and
    // immediate background worker-thread CPU prewarm (Audio/GroundMask/AI QP) on all builds.
    static constexpr int32 UncookedPrewarmAsyncBatchSize = 1;            // asset per staggered GT async batch
    static constexpr int32 UncookedPrewarmMaxInFlightBatches = 1;        // <= 1 in-flight batch prevents GT burst stacking
    static constexpr double UncookedPrewarmStartDelaySec = 10.0;         // s, clears opening reveal & idle settle window before uncooked GT mesh loads
    static constexpr int32 UncookedPrewarmPostLoadCooldownFrames = 2;    // frames, cooldown gap after each completed uncooked batch
    static constexpr float UncookedPrewarmFrameDtGuardSec = 0.016f;      // s, tighter 60+ FPS frame-dt guard for uncooked GT loading
    static constexpr float UncookedAsyncLoadingTimeLimitMs = 1.5f;       // ms, cap GT single-threaded AsyncLoading2 slice during menu prewarm
    static constexpr float UncookedPriorityAsyncExtraTimeMs = 0.0f;      // ms, disable extra priority burst on GT during menu prewarm

    struct FEffectiveThrottleConfig
    {
        int32 BatchSize = PrewarmAsyncBatchSize;
        int32 MaxInFlightBatches = PrewarmMaxInFlightBatches;
        double StartDelaySec = PrewarmStartDelaySec;
        int32 PostLoadCooldownFrames = 0;
        float FrameDtGuardSec = PrewarmFrameDtGuardSec;
        bool bSingleThreadedThrottle = false;
    };

    // Pure deterministic throttle resolver shared by Tick() and Perf12 guardrail tests.
    static constexpr FEffectiveThrottleConfig ResolveThrottleConfig(bool bMultithreadedAsyncLoading)
    {
        if (bMultithreadedAsyncLoading)
        {
            return FEffectiveThrottleConfig{
                PrewarmAsyncBatchSize,
                PrewarmMaxInFlightBatches,
                PrewarmStartDelaySec,
                0,
                PrewarmFrameDtGuardSec,
                false
            };
        }
        return FEffectiveThrottleConfig{
            UncookedPrewarmAsyncBatchSize,
            UncookedPrewarmMaxInFlightBatches,
            UncookedPrewarmStartDelaySec,
            UncookedPrewarmPostLoadCooldownFrames,
            UncookedPrewarmFrameDtGuardSec,
            true
        };
    }

    FTourMenuPrewarmer();
    ~FTourMenuPrewarmer();

    // Update target selection and advance at most one asynchronous streaming slice (zero FlushAsyncLoading).
    // Skips new async batch submissions if LastFrameDt > effective FrameDtGuardSec to protect smooth 1% Low.
    void Tick(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings,
        float LastFrameDt, double BudgetMs = PrewarmDefaultBudgetMs);

    // True when Audio sample bank, CPU circuit/AI prep, and all async GT asset streaming handles
    // for the currently selected circuit + difficulty are complete.
    bool IsReadyForSelection(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings) const;

    // Cancel any in-flight async handles and release temporary strong asset references when leaving menu or shutting down.
    void Reset();

    int32 GetPrewarmedAssetCount() const { return PrewarmedAssets.Num(); }
    int32 GetPrewarmedPsoRequestCount() const { return PrewarmedPsoRequestCount; }
    int32 GetQueuedAssetCount() const { return AssetQueue.Num(); }
    bool IsAssetQueuedForTest(const FString& Path) const { return QueuedAssetSet.Contains(Path); }
    int32 GetRemainingAssetCount() const { return FMath::Max(0, AssetQueue.Num() - AssetCursor) + InFlightAssetCount; }
    int32 GetInFlightBatchCount() const { return InFlightBatches.Num(); }
    int32 GetAsyncBatchSubmitCount() const { return AsyncBatchSubmitCount; }
    int32 GetRemainingCooldownFrames() const { return PostLoadCooldownRemainingFrames; }
    bool IsCpuPrepComplete() const { return bCpuPrepDone.Load(); }

private:
    struct FSelectionKey
    {
        TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        TourSettings::EAIDifficulty Difficulty = TourSettings::EAIDifficulty::Medium;
        TourSettings::EPhysicsMode PhysicsMode = TourSettings::EPhysicsMode::Overhaul;
        FString BrakeMode;
        double GripScale = 1.0;
        int32 AiSpeedCapKph = 0;
        ETourTireCompound ResolvedTireCompound = ETourTireCompound::Slick;
        bool bWetWeatherPreset = false;

        bool operator==(const FSelectionKey& O) const
        {
            return CircuitId == O.CircuitId
                && Difficulty == O.Difficulty
                && PhysicsMode == O.PhysicsMode
                && BrakeMode == O.BrakeMode
                && FMath::IsNearlyEqual(GripScale, O.GripScale, 1.e-6)
                && AiSpeedCapKph == O.AiSpeedCapKph
                && ResolvedTireCompound == O.ResolvedTireCompound
                && bWetWeatherPreset == O.bWetWeatherPreset;
        }
        bool operator!=(const FSelectionKey& O) const { return !(*this == O); }
    };

    struct FAsyncGuardState
    {
        TAtomic<uint32> StreamGeneration{0};
        TAtomic<bool> bAlive{true};
    };

    struct FInFlightBatch
    {
        TSharedPtr<FStreamableHandle> Handle;
        int32 RequestedCount = 0;
    };

    static FSelectionKey MakeKey(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings);
    void StartForSelection(const FSelectionKey& Key, const TourSettings::FTourSettings& Settings);
    void BuildAssetQueue(TourTrackRegistry::ETourCircuitId CircuitId);
    int32 HarvestCompletedHandles();
    void TrackPrewarmedObject(UObject* Obj);
    void TryPrecacheMaterialPsosAsync(UMaterialInterface* Mat);
    void ReleasePrecachedPsos();
    void ApplyUncookedAsyncTimeLimits();
    void RestoreUncookedAsyncTimeLimits();

    FSelectionKey ActiveKey;
    bool bHasActiveKey = false;
    TAtomic<uint32> Generation{0};
    TAtomic<bool> bCpuPrepDone{false};
    TFuture<void> CpuPrepFuture;

    TSharedRef<FAsyncGuardState, ESPMode::ThreadSafe> AsyncGuard;
    FStreamableManager StreamableManager;
    TArray<FInFlightBatch> InFlightBatches;
    TArray<TSharedPtr<FStreamableHandle>> CompletedHandles;
    int32 InFlightAssetCount = 0;
    int32 AsyncBatchSubmitCount = 0;
    int32 PostLoadCooldownRemainingFrames = 0;
    bool bUncookedTimeLimitApplied = false;
    float SavedAsyncLoadingTimeLimitMs = 0.0f;
    float SavedPriorityAsyncExtraTimeMs = 0.0f;

    TArray<FString> AssetQueue;
    int32 AssetCursor = 0;
    TSet<FString> QueuedAssetSet;
    TSet<const UObject*> PrewarmedObjectSet;
    TArray<TStrongObjectPtr<UObject>> PrewarmedAssets;
    // P1.3-B2: Non-blocking background PSO precache tracking for prewarmed materials & meshes.
    TSet<const UMaterialInterface*> PrewarmedPsoMaterialSet;
    TArray<FMaterialPSOPrecacheRequestID> PrewarmedPsoRequestIDs;
    int32 PrewarmedPsoRequestCount = 0;
};
