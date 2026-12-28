#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourGroundSurfaceGrid.h"
#include "TourTrackRegistry.h"
#include "TourTrackWetnessTypes.h"

class UTexture2D;

namespace TourTrackCache
{
    inline constexpr uint32 CacheMagic = 0x54434143u; // 'TCAC'
    inline constexpr uint32 CacheFormatVersion = 2u;

    enum class ECacheKind : uint32
    {
        GroundMask = 1u,
        TourTiles = 2u,
        VenueCollision = 3u,
        SpaGeometry = 4u,
        AiPlan = 5u,
        CircuitGeometry = 6u,
        DrainageField = 7u
    };

    // Deterministic FNV-1a 64-bit hashing helpers (zero platform variance).
    UNREALTOUR_API uint64 HashBytes64(const void* Data, int64 SizeBytes, uint64 Seed = 14695981039346656037ull);
    UNREALTOUR_API uint64 HashString64(const FString& Str, uint64 Seed = 14695981039346656037ull);
    UNREALTOUR_API uint64 HashFileMetadata64(const FString& FilePath, uint64 Seed = 14695981039346656037ull);

    // Cache directory under Saved/TrackCache/ (overridable for isolated unit tests).
    UNREALTOUR_API FString GetCacheDirectory();
    UNREALTOUR_API void SetCacheDirectoryOverrideForTest(const FString& OverrideDir);
    UNREALTOUR_API void SetCacheDisabledForTest(bool bDisabled);
    UNREALTOUR_API bool IsCacheDisabled();

    // Atomic version+hash+CRC32+LZ4 binary cache read/write.
    // On any magic/version/hash/CRC/size/corruption mismatch, LoadCacheBlob deletes or ignores
    // the invalid file and returns false cleanly without crashing.
    UNREALTOUR_API bool SaveCacheBlob(const FString& FileName, ECacheKind Kind, uint64 BuilderHash,
        const TArray<uint8>& RawPayload);
    UNREALTOUR_API bool LoadCacheBlob(const FString& FileName, ECacheKind Kind, uint64 ExpectedBuilderHash,
        TArray<uint8>& OutRawPayload);

    // Binary serialization helpers for FBatch & FGroundSurfaceGrid.
    UNREALTOUR_API void WriteBatch(FArchive& Ar, const TourCircuit::FBatch& Batch);
    UNREALTOUR_API bool ReadBatch(FArchive& Ar, TourCircuit::FBatch& OutBatch);
    UNREALTOUR_API void WriteSurfaceGrid(FArchive& Ar, const TourCircuit::FGroundSurfaceGrid& Grid);
    UNREALTOUR_API bool ReadSurfaceGrid(FArchive& Ar, TourCircuit::FGroundSurfaceGrid& OutGrid);

    // Create a transient linear BGRA8 UTexture2D from precomputed 2048x2048 pixel data (GT only).
    UNREALTOUR_API UTexture2D* CreateGroundMaskTextureFromPixels(UObject* Outer, const TCHAR* Name,
        int32 Size, const TArray<FColor>& Pixels);

    // Cached Silverstone Venue.bin pre-extracted collision/ground/wall/board/tree bundle
    // (used when offline-cooked Nanite assets replace all visual VenueStructures/Walls/Glass).
    struct FCachedVenueLayer
    {
        int32 Id = 0;
        int32 Style = 0;
        uint8 Role = 0; // 0=Ground, 1=HardWall, 2=TyreWall, 3=KnockableBoard
        TourCircuit::FBatch Batch;
    };

    struct FCachedVenueNaniteMat
    {
        int32 Id = 0;
        int32 Style = 0;
    };

    struct FCachedSilverstoneVenueData
    {
        TArray<FCachedVenueLayer> Layers;
        TArray<FCachedVenueNaniteMat> NaniteLayerMats;
        TourCircuit::FBatch StructureCollision;
        int32 StructureCollisionTris = 0;
        TArray<FVector> TreeSites;
    };

    UNREALTOUR_API uint64 ComputeSilverstoneVenueBuilderHash();
    UNREALTOUR_API bool SaveSilverstoneVenueCache(uint64 BuilderHash, const FCachedSilverstoneVenueData& Data);
    UNREALTOUR_API bool LoadSilverstoneVenueCache(uint64 BuilderHash, FCachedSilverstoneVenueData& OutData);

    // Cached GroundMask + Distance Fields + SurfaceGrid + 2048x2048 BGRA8 Texture Pixels
    // (shared by Silverstone FVenueGroundMask and Spa FSpaGroundMask, and P2 background prewarm).
    struct FCachedGroundMaskBundle
    {
        double MinX = 0.0;
        double MinY = 0.0;
        double MaxX = 0.0;
        double MaxY = 0.0;
        int32 NX = 0;
        int32 NY = 0;
        TArray<uint8> Flags;
        TArray<uint8> DistNonGrass;
        TArray<uint8> DistBorder;
        TArray<uint8> DistBarrier;
        TArray<uint8> DistRoadCenter;
        TArray<uint8> DistGravel;
        TArray<uint8> DistGrass;
        TourCircuit::FGroundSurfaceGrid SurfaceGrid;
        int32 TexSize = 0;
        TArray<FColor> TexPixels; // 2048x2048 BGRA8
    };

    UNREALTOUR_API uint64 ComputeSilverstoneGroundMaskHash();
    UNREALTOUR_API uint64 ComputeCircuitGroundMaskHash(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourCircuit::FTourCircuitSurvey& Survey,
        const FString& TerrainFallbackRelPath);
    UNREALTOUR_API uint64 ComputeSpaGroundMaskHash(const TourCircuit::FTourCircuitSurvey& Survey);
    UNREALTOUR_API bool SaveGroundMaskBundle(TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash,
        const FCachedGroundMaskBundle& Bundle);
    UNREALTOUR_API bool LoadGroundMaskBundle(TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash,
        FCachedGroundMaskBundle& OutBundle);

    // Thread-safe in-memory prewarm cache so P2 background thread can hand off pre-loaded
    // GroundMask bundles to GT without re-reading disk.
    UNREALTOUR_API void StoreInMemoryGroundMaskBundle(TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash,
        TSharedRef<const FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle);
    UNREALTOUR_API TSharedPtr<const FCachedGroundMaskBundle, ESPMode::ThreadSafe> FindInMemoryGroundMaskBundle(
        TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash);
    UNREALTOUR_API void ClearInMemoryCaches();

    // Cached procedural circuit geometry bundle (caches runtime procedural batches: Road, Kerbs,
    // Trim, RunoffAsphalt, RunoffGravel, Guardrails, TyreBarriers, TerrainCollision, plus optional
    // Structures, Terrain, NearTerrain for Wave 1B procedural 3D circuits like Suzuka).
    struct FCachedCircuitGeometryBundle
    {
        TourCircuit::FBatch Road;
        TourCircuit::FBatch Kerbs;
        TourCircuit::FBatch Trim;
        TourCircuit::FBatch RunoffAsphalt;
        TourCircuit::FBatch RunoffGravel;
        TourCircuit::FBatch Guardrails;
        TourCircuit::FBatch TyreBarriers;
        TourCircuit::FBatch TerrainCollision;
        TourCircuit::FBatch Structures;
        TourCircuit::FBatch Terrain;
        TourCircuit::FBatch NearTerrain;
    };
    using FCachedSpaGeometryBundle = FCachedCircuitGeometryBundle;

    UNREALTOUR_API uint64 ComputeCircuitGeometryBuilderHash(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourCircuit::FTourCircuitSurvey& Survey,
        const FString& TerrainFallbackRelPath);
    UNREALTOUR_API bool SaveCircuitGeometryBundle(
        TourTrackRegistry::ETourCircuitId CircuitId,
        uint64 BuilderHash,
        const FCachedCircuitGeometryBundle& Bundle);
    UNREALTOUR_API bool LoadCircuitGeometryBundle(
        TourTrackRegistry::ETourCircuitId CircuitId,
        uint64 BuilderHash,
        FCachedCircuitGeometryBundle& OutBundle);

    UNREALTOUR_API uint64 ComputeSpaGeometryBuilderHash(const TourCircuit::FTourCircuitSurvey& Survey);
    UNREALTOUR_API bool SaveSpaGeometryBundle(uint64 BuilderHash, const FCachedSpaGeometryBundle& Bundle);
    UNREALTOUR_API bool LoadSpaGeometryBundle(uint64 BuilderHash, FCachedSpaGeometryBundle& OutBundle);

    // Cached 2048x64 static terrain drainage & overhead rain-exposure field (ECacheKind::DrainageField = 7u).
    UNREALTOUR_API uint64 ComputeDrainageFieldBuilderHash(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourCircuit::FTourCircuitSurvey& Survey);
    UNREALTOUR_API bool SaveDrainageField(
        TourTrackRegistry::ETourCircuitId CircuitId,
        uint64 BuilderHash,
        const TourWetness::FTrackDrainageStaticField& Field);
    UNREALTOUR_API bool LoadDrainageField(
        TourTrackRegistry::ETourCircuitId CircuitId,
        uint64 BuilderHash,
        TourWetness::FTrackDrainageStaticField& OutField);
    UNREALTOUR_API void StoreInMemoryDrainageField(
        TourTrackRegistry::ETourCircuitId CircuitId,
        uint64 BuilderHash,
        TSharedRef<const TourWetness::FTrackDrainageStaticField> Field);
    UNREALTOUR_API TSharedPtr<const TourWetness::FTrackDrainageStaticField> FindInMemoryDrainageField(
        TourTrackRegistry::ETourCircuitId CircuitId,
        uint64 BuilderHash);
}
