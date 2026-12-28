#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"
#include "TourTrackRegistry.h"
#include "TourTrackWetnessTypes.h"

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
    // Owns the 2048x64 static field, double/triple-buffered immutable FTourWetnessSnapshot ring
    // (zero steady-state heap allocations), and transient PF_B8G8R8A8 GPU texture T_TrackWetnessField
    // uploaded strictly when bWetActive != 0 (0 B/s when dry).
    class UNREALTOUR_API FTourTrackWetnessSim
    {
    public:
        static constexpr float FixedStepS = 0.05f; // 20 Hz deterministic step

        FTourTrackWetnessSim() = default;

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

        // Advance simulation by DeltaSeconds using fixed 20 Hz (0.05 s) substeps.
        void Tick(
            float DeltaSeconds,
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});

        // Execute exactly one deterministic 20 Hz (0.05 s) PDE + swept-tire step.
        void StepFixed20Hz(
            const FWeatherEnvState& Env,
            TArrayView<const FWheelTrackPass> WheelPasses = {});

        bool IsInitialized() const { return bInitialized; }
        bool IsWetActive() const { return bHasAnyMoisture || CurrentEnv.bWetActive != 0; }
        double GetTrackLengthM() const { return TrackLengthM; }
        double GetNominalHalfWidthM() const { return NominalHalfWidthM; }
        uint64 GetGeneration() const { return Generation; }
        uint64 GetGpuUploadCount() const { return GpuUploadCount; }
        uint64 GetGpuUploadBytes() const { return GpuUploadBytes; }
        float GetMeanSurfaceWetness() const { return MeanSurfaceWetness; }
        float GetMeanWaterDepthMm() const { return MeanWaterDepthMm; }
        float GetPeakWaterDepthMm() const { return PeakWaterDepthMm; }
        double GetTotalWaterVolumeMmCells() const;

        TSharedPtr<const FTourWetnessSnapshot> GetSnapshot() const { return ActiveSnapshot; }
        TSharedPtr<const FTrackDrainageStaticField> GetStaticField() const { return StaticField; }
        UTexture2D* GetWetnessTexture() const { return WetnessTexture.Get(); }

        FTrackWetnessFieldView MakeAiView(double GlobalRainIntensity = 0.0) const;

    private:
        static constexpr int32 SnapshotPoolSize = 3;

        void PrecomputePerCellStaticTables(const TourCircuit::FTourCircuitSurvey& Survey);
        void CreateTransientWetnessTexture(UObject* TextureOuter);
        void ApplySweptTirePasses(const FWeatherEnvState& Env, TArrayView<const FWheelTrackPass> WheelPasses);
        void PublishSnapshot(const FWeatherEnvState& Env, bool bUploadTexture);
        void UploadSnapshotToGpuTexture(const FTourWetnessSnapshot& Snap);

        bool bInitialized = false;
        bool bHasAnyMoisture = false;
        TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        double TrackLengthM = 0.0;
        double NominalHalfWidthM = 7.5;
        float StepAccumulatorS = 0.0f;
        uint64 Generation = 0;
        uint64 LastUploadedGeneration = 0;
        uint64 GpuUploadCount = 0;
        uint64 GpuUploadBytes = 0;
        float MeanSurfaceWetness = 0.0f;
        float MeanWaterDepthMm = 0.0f;
        float PeakWaterDepthMm = 0.0f;
        FWeatherEnvState CurrentEnv;

        TSharedPtr<const FTrackDrainageStaticField> StaticField;
        TSharedPtr<FTourWetnessSnapshot> SnapshotPool[SnapshotPoolSize];
        int32 NextPoolSlot = 0;
        TSharedPtr<const FTourWetnessSnapshot> ActiveSnapshot;
        TWeakObjectPtr<UTexture2D> WetnessTexture;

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
