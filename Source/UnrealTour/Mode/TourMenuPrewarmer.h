#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "Templates/Atomic.h"
#include "UObject/StrongObjectPtr.h"
#include "../Menu/TourMenuModel.h"
#include "../TourSettings.h"
#include "../Track/TourTrackRegistry.h"

// Strictly frame-budgeted (<= 2.0 ms/frame GT) background Main Menu pre-warmer (P2).
// Incrementally pre-warms while the player browses HOME / GARAGE / CIRCUIT:
//   1. 61-WAV TourSound::FSampleBank on worker thread (0 ms GT)
//   2. Selected circuit CPU prep (GroundMask / SurfaceGrid / SpaGeometry disk/memory cache
//      + AI TUMFTM QP + TourAICircuitTopology plans for the selected grid/difficulty) on worker thread
//   3. Rival GT3 static meshes/materials + selected circuit Nanite tiles on GT in <= 1.6 ms slices
// Preserves Menu Wave B-1 invariants (55+ FPS, zero hitching, zero ATourTrack actor swaps on HOME).
class FTourMenuPrewarmer
{
public:
    FTourMenuPrewarmer() = default;
    ~FTourMenuPrewarmer();

    // Update target selection and advance at most one <= BudgetMs GT slice.
    // Skips GT asset loads if LastFrameDt > 0.019 s to protect 55+ FPS smoothness.
    void Tick(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings,
        float LastFrameDt, double BudgetMs = 1.6);

    // True when Audio sample bank, CPU circuit/AI prep, and GT asset streaming for the
    // currently selected circuit + difficulty are all complete.
    bool IsReadyForSelection(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings) const;

    // Release temporary strong asset references when leaving the menu or shutting down.
    void Reset();

    int32 GetPrewarmedAssetCount() const { return PrewarmedAssets.Num(); }
    int32 GetRemainingAssetCount() const { return FMath::Max(0, AssetQueue.Num() - AssetCursor); }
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

    static FSelectionKey MakeKey(const TourMenu::FMenuState& Menu, const TourSettings::FTourSettings& Settings);
    void StartForSelection(const FSelectionKey& Key, const TourSettings::FTourSettings& Settings);
    void BuildAssetQueue(TourTrackRegistry::ETourCircuitId CircuitId);

    FSelectionKey ActiveKey;
    bool bHasActiveKey = false;
    TAtomic<uint32> Generation{0};
    TAtomic<bool> bCpuPrepDone{false};
    TFuture<void> CpuPrepFuture;

    TArray<FString> AssetQueue;
    int32 AssetCursor = 0;
    TSet<FString> QueuedAssetSet;
    TArray<TStrongObjectPtr<UObject>> PrewarmedAssets;
};
