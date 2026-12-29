#pragma once

#include "CoreMinimal.h"
#include "Async/Future.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"
#include "TourTrackRegistry.h"
#include "TourTrackWetnessTypes.h"
#include "RHI.h"
#include <atomic>

class UObject;
class UTexture2D;

namespace TourWetness
{
    // Deterministically bake the 2048x64 (512 KB) static terrain drainage, basin capacity,
    // 3D overhead rain exposure (Suzuka Crossover / Monza Sopraelevata), canopy evaporation
    // shade, and racing-line rubber deposit field from any circuit's FTourCircuitSurvey.
    UNREALTOUR_API void BakeStaticDrainageField(
        const TourCircuit::FTourCircuitSurvey& Survey,
        FTrackDrainageStaticField& OutField);

    // Load the cached 2048x64 static drainage field from TourTrackCache (memory -> disk -> bake),
    // saving asynchronously on a cache miss so warm starts stay well below 500 ms.
    UNREALTOUR_API TSharedRef<const FTrackDrainageStaticField> GetOrBakeStaticDrainageField(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourCircuit::FTourCircuitSurvey& Survey,
        bool* bOutCacheHit = nullptr);

    // Populate monotonic Frenet UV2 (StationNorm, LateralNorm) for every vertex of a geometry
    // batch (e.g. Trim / Weathering) using 3D Z-weighted projection onto Survey, unwrapping
    // any start/finish seam-straddling triangle cleanly so zero UV smear occurs at S/F.
    UNREALTOUR_API void PopulateBatchFrenetUV2(
        const TourCircuit::FTourCircuitSurvey& Survey,
        TourCircuit::FBatch& Batch);

    // Game-thread single-writer 20 Hz deterministic mass-conserving Dynamic Dry-Line PDE solver.
    // Owns the 2048x64 static field, triple-buffered immutable FTourWetnessSnapshot ring
    // (zero steady-state heap allocations), triple-buffered preallocated 512 KB GPU upload ring
    // with 16x16 L1 cache-tiled transpose, and transient PF_B8G8R8A8 GPU texture T_TrackWetnessField
    // uploaded strictly when bWetActive != 0 (0 B/s when dry).
    class UNREALTOUR_API FTourTrackWetnessSim
    {
    public:
        static constexpr float FixedStepS = 0.05f; // s, 20 Hz deterministic PDE step interval
        static constexpr int32 WetnessPdeChunkCount = 8; // chunks, matches 8-core topology (256 rows/chunk)
        static constexpr int32 WetnessPdeRowsPerChunk = NumStations / WetnessPdeChunkCount; // rows/chunk (256)
        static constexpr int32 UploadRingSlotCount = 3; // slots, triple-buffered 512 KB RT upload ring (zero 20 Hz Malloc)
        static constexpr int32 UploadTransposeTileDim = 16; // texels, 16x16 FColor tile = 1024 B (16 x 64 B L1d lines)
        static constexpr int32 MaxAsyncPendingSubsteps = 2; // substeps, caps single-flight async accumulator backlog

        static_assert(NumStations % WetnessPdeChunkCount == 0,
            "NumStations must divide evenly by WetnessPdeChunkCount.");
        static_assert(WetnessPdeRowsPerChunk % UploadTransposeTileDim == 0,
            "WetnessPdeRowsPerChunk must divide evenly by UploadTransposeTileDim.");
        static_assert(NumLateral % UploadTransposeTileDim == 0,
            "NumLateral must divide evenly by UploadTransposeTileDim.");

        FTourTrackWetnessSim() = default;
        ~FTourTrackWetnessSim();
        FTourTrackWetnessSim(const FTourTrackWetnessSim&) = delete;
        FTourTrackWetnessSim& operator=(const FTourTrackWetnessSim&) = delete;
        FTourTrackWetnessSim(FTourTrackWetnessSim&&) = delete;
        FTourTrackWetnessSim& operator=(FTourTrackWetnessSim&&) = delete;

        void Initialize(
            TourTrackRegistry::ETourCircuitId InCircuitId,
            const TourCircuit::FTourCircuitSurvey& Survey,
            UObject* TextureOuter = nullptr);

        void ResetToDry();

        // Seed an initial uniform wetness & standing-water film (e.g. RainToDry / DryingTrack),
        // respecting RainExposure (underpass bridge decks remain dry) and BasinCapacityMm.
        void SeedUniformWetness(
            float SurfaceWetness01,
            float BaseWaterDepthMm,
            const FWeatherEnvState& Env);

        // Item 446 Option A: seed terrain-aware rain wetness & organic puddle distribution across the
        // entire lap from t = 0 s (combining BaseWaterDepthMm + BasinFillFrac * StaticBasinMm +
        // deterministic multi-frequency organic depression patches, strictly respecting RainExposure).
        void SeedRealisticRainWetness(
            float SurfaceWetness01,
            float BaseWaterDepthMm,
            float BasinFillFrac,
            float OrganicPatchAmpMm,
            const FWeatherEnvState& Env);

        // Advance simulation by DeltaSeconds using fixed 20 Hz (0.05 s) substeps.
        void Tick(
            float DeltaSeconds,
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});

        // P1.2-B3: Returns true iff adding DeltaSeconds will trigger a 20 Hz PDE step (enables
        // skipping redundant per-frame Route.Project3D tire projections on non-step frames).
        bool WillStepOnDelta(float DeltaSeconds) const;
        bool WillStepOnDelta(float DeltaSeconds, const FWeatherEnvState& Env) const;

        // P1.2-B3: Single-flight asynchronous background PDE step + 16x16 tiled GPU transpose.
        // Produces 100% byte-exact deterministic output identical to synchronous StepFixed20Hz.
        bool TryBeginAsyncStepFixed20Hz(
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});
        bool HarvestAsyncStep(bool bBlockUntilComplete = false);
        void FlushAsyncStep();
        void TickAsync(
            float DeltaSeconds,
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});

        bool IsAsyncStepInFlight() const { return bAsyncStepInFlight; }
        uint64 GetAsyncStepCount() const { return AsyncStepCount; }

        // Execute exactly one deterministic 20 Hz (0.05 s) 8-chunk parallel PDE + swept-tire step.
        void StepFixed20Hz(
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});

        // Execute one single-threaded reference 20 Hz step (legacy powf Manning exponent) for
        // golden parallel-vs-serial bit-exact regression verification.
        void StepFixed20HzSerialReference(
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});

        // 16x16 L1 cache-tiled transpose from CPU row-major [S * NumLateral + L] to GPU column-major
        // [L * NumStations + S], eliminating 8 KB power-of-two L1d stride conflict thrashing.
        static void TransposeSnapshotTiled(
            const FColor* RESTRICT SrcRowMajor,
            FColor* RESTRICT DstColMajor,
            bool bParallel = true);

        bool IsInitialized() const { return bInitialized; }
        bool IsWetActive() const { return bHasAnyMoisture || CurrentEnv.bWetActive != 0; }
        double GetTrackLengthM() const { return TrackLengthM; }
        double GetNominalHalfWidthM() const { return NominalHalfWidthM; }
        uint64 GetGeneration() const { return Generation; }
        uint64 GetGpuUploadCount() const { return GpuUploadCount; }
        uint64 GetGpuUploadBytes() const { return GpuUploadBytes; }
        uint64 GetUploadRingOverflowAllocCount() const { return UploadRingOverflowAllocCount; }
        float GetMeanSurfaceWetness() const { return MeanSurfaceWetness; }
        float GetMeanWaterDepthMm() const { return MeanWaterDepthMm; }
        float GetPeakWaterDepthMm() const { return PeakWaterDepthMm; }
        double GetTotalWaterVolumeMmCells() const;
        TArrayView<const float> GetWaterDepthMmView() const { return WaterDepthMm; }
        TArrayView<const FColor> GetLastUploadedGpuBufferView() const;

        TSharedPtr<const FTourWetnessSnapshot> GetSnapshot() const { return ActiveSnapshot; }
        TSharedPtr<const FTrackDrainageStaticField> GetStaticField() const { return StaticField; }
        UTexture2D* GetWetnessTexture() const { return WetnessTexture.Get(); }

        FTrackWetnessFieldView MakeAiView(double GlobalRainIntensity = 0.0) const;

    private:
        static constexpr int32 SnapshotPoolSize = 3; // slots, triple-buffered immutable CPU snapshot ring
        static constexpr double DefaultNominalHalfWidthM = 7.5; // m, fallback carriageway half-width prior to Initialize

        struct FUploadRingSlot
        {
            TArray<FColor> TransposedPixels; // GridTexelCount (131,072) FColor entries = 512 KB persistent buffer
            FUpdateTextureRegion2D Region = FUpdateTextureRegion2D(0, 0, 0, 0, NumStations, NumLateral);
            std::atomic<bool> bInFlightOnRenderThread{ false };
        };

        struct FPdeStepResult
        {
            float MeanWet = 0.0f;
            float MeanDepth = 0.0f;
            float PeakDepth = 0.0f;
            bool bHasMoisture = false;
            FWeatherEnvState ResolvedEnv;
        };

        struct FAsyncStepCompletion
        {
            TSharedPtr<FTourWetnessSnapshot> TargetSnapshot;
            TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> TransposedSlot;
            FPdeStepResult StepResult;
            bool bTransposedValid = false;
        };

        template <bool bUseFastCbrt>
        FPdeStepResult ExecutePdeStepIntoSnapshot(
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses,
            FColor* RESTRICT DstPacked,
            bool bParallel);

        template <bool bUseFastCbrt>
        void StepFixed20HzImpl(
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses,
            bool bParallel);

        void PrecomputePerCellStaticTables(const TourCircuit::FTourCircuitSurvey& Survey);
        void CreateTransientWetnessTexture(UObject* TextureOuter);
        void InitializeUploadRingPool();
        TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> AcquireUploadRingSlot();
        void SubmitTransposedSlotToGpuTexture(
            const TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe>& SelectedSlot,
            const FWeatherEnvState& Env);
        void ApplySweptTirePasses(const FWeatherEnvState& Env, TArrayView<const FWheelTrackPass> WheelPasses);
        TSharedPtr<FTourWetnessSnapshot> AcquireSnapshotSlot();
        void CommitSnapshot(
            const TSharedPtr<FTourWetnessSnapshot>& Target,
            const FWeatherEnvState& Env,
            bool bUploadTexture,
            bool bParallelTranspose);
        void PublishSnapshot(const FWeatherEnvState& Env, bool bUploadTexture);
        void UploadSnapshotToGpuTexture(const FTourWetnessSnapshot& Snap, bool bParallelTranspose = true);

        bool bInitialized = false;
        bool bHasAnyMoisture = false;
        TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        double TrackLengthM = 0.0;
        double NominalHalfWidthM = DefaultNominalHalfWidthM;
        float StepAccumulatorS = 0.0f;
        uint64 Generation = 0;
        uint64 LastUploadedGeneration = 0;
        uint64 GpuUploadCount = 0;
        uint64 GpuUploadBytes = 0;
        uint64 UploadRingOverflowAllocCount = 0;
        uint64 AsyncStepCount = 0;
        float MeanSurfaceWetness = 0.0f;
        float MeanWaterDepthMm = 0.0f;
        float PeakWaterDepthMm = 0.0f;
        FWeatherEnvState CurrentEnv;

        // P1.2-B3 single-flight async background PDE state (strictly one active worker at a time).
        bool bAsyncStepInFlight = false;
        std::atomic<bool> bAsyncStepReady{ false };
        TFuture<void> AsyncStepFuture;
        FAsyncStepCompletion PendingAsyncCompletion;
        TArray<FWheelTrackPass> AsyncPassesCopy;

        TSharedPtr<const FTrackDrainageStaticField> StaticField;
        TSharedPtr<FTourWetnessSnapshot> SnapshotPool[SnapshotPoolSize];
        int32 NextPoolSlot = 0;
        TSharedPtr<const FTourWetnessSnapshot> ActiveSnapshot;
        TWeakObjectPtr<UTexture2D> WetnessTexture;

        // Preallocated 3-slot 512 KB GPU upload ring (thread-safe shared ptr keeps RT upload memory valid across destruction).
        TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> UploadRingPool[UploadRingSlotCount];
        TSharedPtr<FUploadRingSlot, ESPMode::ThreadSafe> LastUploadedRingSlot;
        int32 NextUploadRingSlot = 0;

        // Pre-unpacked per-cell static physical parameters (zero bitfield decode in 20 Hz loop).
        TArray<float> StaticDrainRate;   // [0..1]
        TArray<float> StaticBasinMm;     // [0..12] mm
        TArray<float> StaticRainExp;     // [0..1]
        TArray<float> StaticCanopyEvap;  // [0..1]
        TArray<float> StaticDownslopeR;  // -dZ/dy (+ means right edge lower, water flows +L)
        TArray<float> StaticFlowBias;    // [0..1] baked A-channel sheet-flow visualization bias

        // Continuous float PDE state (zero 8-bit quantization stall at 20 Hz).
        TArray<float> WaterDepthMm;      // [0..12] mm
        TArray<float> MicroWetness;      // [0..1] capillary asphalt dampness
        TArray<float> DryLineClear;      // [0..1] vehicle-carved racing-groove clearance

        // Reusable scratch buffers (zero heap allocation per 20 Hz tick).
        TArray<FWheelTrackPass> SortedPassesScratch;
    };
}
