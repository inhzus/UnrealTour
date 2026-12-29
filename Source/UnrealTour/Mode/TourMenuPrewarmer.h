#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "Engine/StreamableManager.h"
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
    // P1.1-B: Named asynchronous streaming constants (zero magic numbers).
    static constexpr int32 PrewarmAsyncBatchSize = 8;               // assets per pipelined RequestAsyncLoad batch
    static constexpr int32 PrewarmMaxInFlightBatches = 2;           // <= 2 in-flight batches keeps AsyncLoadingThread saturated
    static constexpr int32 PrewarmMaxResidentScanPerFrame = 16;     // max already-resident FindObject hits drained per tick
    static constexpr float PrewarmFrameDtGuardSec = 0.019f;         // s, defer async submission if prior frame > 19 ms
    static constexpr double PrewarmStartDelaySec = 0.05;            // s, start async IO immediately during 0.19 s menu reveal
    static constexpr double PrewarmDefaultBudgetMs = 1.6;           // ms, default Tick budget parameter

    FTourMenuPrewarmer();
    ~FTourMenuPrewarmer();

    // Update target selection and advance at most one asynchronous streaming slice (zero FlushAsyncLoading).
    // Skips new async batch submissions if LastFrameDt > PrewarmFrameDtGuardSec to protect smooth 1% Low.
    void Tick(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings,
        float LastFrameDt, double BudgetMs = PrewarmDefaultBudgetMs);

    // True when Audio sample bank, CPU circuit/AI prep, and all async GT asset streaming handles
    // for the currently selected circuit + difficulty are complete.
    bool IsReadyForSelection(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings) const;

    // Cancel any in-flight async handles and release temporary strong asset references when leaving menu or shutting down.
    void Reset();

    int32 GetPrewarmedAssetCount() const { return PrewarmedAssets.Num(); }
    int32 GetRemainingAssetCount() const { return FMath::Max(0, AssetQueue.Num() - AssetCursor) + InFlightAssetCount; }
    int32 GetInFlightBatchCount() const { return InFlightBatches.Num(); }
    int32 GetAsyncBatchSubmitCount() const { return AsyncBatchSubmitCount; }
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
    void HarvestCompletedHandles();
    void TrackPrewarmedObject(UObject* Obj);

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

    TArray<FString> AssetQueue;
    int32 AssetCursor = 0;
    TSet<FString> QueuedAssetSet;
    TSet<const UObject*> PrewarmedObjectSet;
    TArray<TStrongObjectPtr<UObject>> PrewarmedAssets;
};
