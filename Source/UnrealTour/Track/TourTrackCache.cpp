#include "TourTrackCache.h"
#include "Engine/Texture2D.h"
#include "HAL/CriticalSection.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTLS.h"
#include "Misc/Compression.h"
#include "Misc/Crc.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/ScopeLock.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "TextureResource.h"

namespace TourTrackCache
{
namespace
{
    constexpr uint32 FlagCompressedLZ4 = 1u << 0;

    // Bump builder version constants whenever any procedural generator formula changes.
    constexpr uint32 SilverstoneVenueBuilderVer = 1u;
    constexpr uint32 SilverstoneGroundMaskBuilderVer = 1u;
    constexpr uint32 SpaGroundMaskBuilderVer = 2u;       // Wave 1: 75 cm GroundMask pitch
    constexpr uint32 SpaGeometryBuilderVer = 1u;
    constexpr uint32 CircuitGroundMaskBuilderVer = 3u;   // Wave 1: 75 cm GroundMask pitch
    constexpr uint32 CircuitGeometryBuilderVer = 6u;     // Wave 1: Suzuka 2-pass 3x3 binomial FineZ smoothing

    struct FCacheFileHeader
    {
        uint32 Magic = CacheMagic;
        uint32 FormatVersion = CacheFormatVersion;
        uint32 Kind = 0u;
        uint32 Flags = 0u;
        uint64 BuilderHash = 0ull;
        uint64 UncompressedBytes = 0ull;
        uint64 PayloadBytes = 0ull;
        uint32 PayloadCrc32 = 0u;
        uint32 HeaderCrc32 = 0u;
    };
    static_assert(sizeof(FCacheFileHeader) == 48, "FCacheFileHeader must remain packed at 48 bytes");

    uint32 ComputeHeaderCrc(const FCacheFileHeader& H)
    {
        return FCrc::MemCrc32(&H, offsetof(FCacheFileHeader, HeaderCrc32));
    }

    FCriticalSection GCacheConfigLock;
    FString GCacheDirOverride;
    bool GCacheDisabled = false;

    FCriticalSection GMemMaskLock;
    struct FMemMaskEntry
    {
        uint64 Hash = 0ull;
        TSharedPtr<const FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle;
    };
    TMap<uint8, FMemMaskEntry> GMemMaskCache;

    void WriteRawArray(FArchive& Ar, const void* Data, int32 Count, int32 ElemSize)
    {
        int32 N = Count;
        Ar << N;
        if (N > 0)
        {
            Ar.Serialize(const_cast<void*>(Data), int64(N) * int64(ElemSize));
        }
    }

    template <typename T>
    bool ReadPodArray(FArchive& Ar, TArray<T>& Out, int32 MaxCount)
    {
        int32 N = 0;
        Ar << N;
        if (Ar.IsError() || N < 0 || N > MaxCount)
        {
            return false;
        }
        const int64 Bytes = int64(N) * int64(sizeof(T));
        if (Ar.TotalSize() - Ar.Tell() < Bytes)
        {
            return false;
        }
        Out.SetNumUninitialized(N);
        if (N > 0)
        {
            Ar.Serialize(Out.GetData(), Bytes);
        }
        return !Ar.IsError();
    }

    void WriteBatchInternal(FArchive& Ar, const TourCircuit::FBatch& Batch)
    {
        WriteRawArray(Ar, Batch.Points.GetData(), Batch.Points.Num(), sizeof(FVector));
        WriteRawArray(Ar, Batch.Normals.GetData(), Batch.Normals.Num(), sizeof(FVector));
        WriteRawArray(Ar, Batch.Tangents.GetData(), Batch.Tangents.Num(), sizeof(FProcMeshTangent));
        WriteRawArray(Ar, Batch.Colors.GetData(), Batch.Colors.Num(), sizeof(FColor));
        WriteRawArray(Ar, Batch.UVs.GetData(), Batch.UVs.Num(), sizeof(FVector2D));
        WriteRawArray(Ar, Batch.UV1.GetData(), Batch.UV1.Num(), sizeof(FVector2D));
        WriteRawArray(Ar, Batch.Indices.GetData(), Batch.Indices.Num(), sizeof(int32));
    }

    bool ReadBatchInternal(FArchive& Ar, TourCircuit::FBatch& Out)
    {
        constexpr int32 MaxVerts = 4000000;
        constexpr int32 MaxIndices = 12000000;
        return ReadPodArray(Ar, Out.Points, MaxVerts)
            && ReadPodArray(Ar, Out.Normals, MaxVerts)
            && ReadPodArray(Ar, Out.Tangents, MaxVerts)
            && ReadPodArray(Ar, Out.Colors, MaxVerts)
            && ReadPodArray(Ar, Out.UVs, MaxVerts)
            && ReadPodArray(Ar, Out.UV1, MaxVerts)
            && ReadPodArray(Ar, Out.Indices, MaxIndices);
    }
}

uint64 HashBytes64(const void* Data, int64 SizeBytes, uint64 Seed)
{
    uint64 H = Seed;
    const uint8* P = static_cast<const uint8*>(Data);
    for (int64 I = 0; I < SizeBytes; ++I)
    {
        H ^= uint64(P[I]);
        H *= 1099511628211ull;
    }
    return H;
}

uint64 HashString64(const FString& Str, uint64 Seed)
{
    return HashBytes64(*Str, int64(Str.Len()) * int64(sizeof(TCHAR)), Seed);
}

uint64 HashFileMetadata64(const FString& FilePath, uint64 Seed)
{
    uint64 H = HashString64(FilePath, Seed);
    IFileManager& FM = IFileManager::Get();
    const int64 FileSize = FM.FileSize(*FilePath);
    const int64 ModTicks = FM.GetTimeStamp(*FilePath).GetTicks();
    H = HashBytes64(&FileSize, sizeof(FileSize), H);
    H = HashBytes64(&ModTicks, sizeof(ModTicks), H);
    return H;
}

FString GetCacheDirectory()
{
    FScopeLock Lock(&GCacheConfigLock);
    if (!GCacheDirOverride.IsEmpty())
    {
        return GCacheDirOverride;
    }
    return FPaths::ProjectSavedDir() / TEXT("TrackCache");
}

void SetCacheDirectoryOverrideForTest(const FString& OverrideDir)
{
    FScopeLock Lock(&GCacheConfigLock);
    GCacheDirOverride = OverrideDir;
}

void SetCacheDisabledForTest(bool bDisabled)
{
    FScopeLock Lock(&GCacheConfigLock);
    GCacheDisabled = bDisabled;
}

bool IsCacheDisabled()
{
    FScopeLock Lock(&GCacheConfigLock);
    return GCacheDisabled;
}

bool SaveCacheBlob(const FString& FileName, ECacheKind Kind, uint64 BuilderHash, const TArray<uint8>& RawPayload)
{
    if (IsCacheDisabled() || FileName.IsEmpty() || RawPayload.IsEmpty())
    {
        return false;
    }

    const FString Dir = GetCacheDirectory();
    IFileManager::Get().MakeDirectory(*Dir, true);
    const FString FinalPath = Dir / FileName;
    const FString TempPath = FString::Printf(TEXT("%s.tmp.%u.%u"),
        *FinalPath, FPlatformProcess::GetCurrentProcessId(), FPlatformTLS::GetCurrentThreadId());

    TArray<uint8> CompressedBuf;
    const uint8* PayloadPtr = RawPayload.GetData();
    int64 PayloadSize = RawPayload.Num();
    uint32 Flags = 0u;

    // Fast LZ4 compression cuts 16-40 MB distance/mesh blobs by 5-12x and decompresses at >2 GB/s.
    if (RawPayload.Num() >= 1024)
    {
        const int32 Bound = FCompression::CompressMemoryBound(NAME_LZ4, RawPayload.Num());
        if (Bound > 0)
        {
            CompressedBuf.SetNumUninitialized(Bound);
            int32 CompSize = Bound;
            if (FCompression::CompressMemory(NAME_LZ4, CompressedBuf.GetData(), CompSize,
                RawPayload.GetData(), RawPayload.Num()) && CompSize > 0 && CompSize < RawPayload.Num())
            {
                CompressedBuf.SetNum(CompSize, EAllowShrinking::No);
                PayloadPtr = CompressedBuf.GetData();
                PayloadSize = CompSize;
                Flags |= FlagCompressedLZ4;
            }
        }
    }

    FCacheFileHeader Header;
    Header.Magic = CacheMagic;
    Header.FormatVersion = CacheFormatVersion;
    Header.Kind = static_cast<uint32>(Kind);
    Header.Flags = Flags;
    Header.BuilderHash = BuilderHash;
    Header.UncompressedBytes = uint64(RawPayload.Num());
    Header.PayloadBytes = uint64(PayloadSize);
    Header.PayloadCrc32 = FCrc::MemCrc32(PayloadPtr, int32(PayloadSize));
    Header.HeaderCrc32 = ComputeHeaderCrc(Header);

    TUniquePtr<FArchive> Out(IFileManager::Get().CreateFileWriter(*TempPath, FILEWRITE_NoFail));
    if (!Out)
    {
        return false;
    }
    Out->Serialize(&Header, sizeof(Header));
    Out->Serialize(const_cast<uint8*>(PayloadPtr), PayloadSize);
    const bool bClosed = Out->Close();
    Out.Reset();
    if (!bClosed)
    {
        IFileManager::Get().Delete(*TempPath, false, true, true);
        return false;
    }

    if (!IFileManager::Get().Move(*FinalPath, *TempPath, true, true, false, true))
    {
        IFileManager::Get().Delete(*TempPath, false, true, true);
        return false;
    }
    return true;
}

bool LoadCacheBlob(const FString& FileName, ECacheKind Kind, uint64 ExpectedBuilderHash, TArray<uint8>& OutRawPayload)
{
    OutRawPayload.Reset();
    if (IsCacheDisabled() || FileName.IsEmpty())
    {
        return false;
    }

    const FString Path = GetCacheDirectory() / FileName;
    if (!IFileManager::Get().FileExists(*Path))
    {
        return false;
    }

    auto Invalidate = [&Path]()
    {
        IFileManager::Get().Delete(*Path, false, true, true);
    };

    TArray<uint8> FileBytes;
    if (!FFileHelper::LoadFileToArray(FileBytes, *Path) || FileBytes.Num() < int32(sizeof(FCacheFileHeader)))
    {
        Invalidate();
        return false;
    }

    FCacheFileHeader Header;
    FMemory::Memcpy(&Header, FileBytes.GetData(), sizeof(Header));

    if (Header.Magic != CacheMagic
        || Header.FormatVersion != CacheFormatVersion
        || Header.Kind != static_cast<uint32>(Kind)
        || Header.HeaderCrc32 != ComputeHeaderCrc(Header)
        || Header.BuilderHash != ExpectedBuilderHash
        || Header.UncompressedBytes == 0ull
        || Header.UncompressedBytes > 256ull * 1024ull * 1024ull
        || uint64(FileBytes.Num()) != uint64(sizeof(FCacheFileHeader)) + Header.PayloadBytes)
    {
        Invalidate();
        return false;
    }

    const uint8* PayloadPtr = FileBytes.GetData() + sizeof(FCacheFileHeader);
    const uint32 ActualCrc = FCrc::MemCrc32(PayloadPtr, int32(Header.PayloadBytes));
    if (ActualCrc != Header.PayloadCrc32)
    {
        Invalidate();
        return false;
    }

    if ((Header.Flags & FlagCompressedLZ4) != 0u)
    {
        OutRawPayload.SetNumUninitialized(int32(Header.UncompressedBytes));
        if (!FCompression::UncompressMemory(NAME_LZ4, OutRawPayload.GetData(), int32(Header.UncompressedBytes),
            PayloadPtr, int32(Header.PayloadBytes)))
        {
            OutRawPayload.Reset();
            Invalidate();
            return false;
        }
    }
    else
    {
        if (Header.PayloadBytes != Header.UncompressedBytes)
        {
            Invalidate();
            return false;
        }
        OutRawPayload.SetNumUninitialized(int32(Header.PayloadBytes));
        FMemory::Memcpy(OutRawPayload.GetData(), PayloadPtr, int64(Header.PayloadBytes));
    }

    return true;
}

void WriteBatch(FArchive& Ar, const TourCircuit::FBatch& Batch)
{
    WriteBatchInternal(Ar, Batch);
}

bool ReadBatch(FArchive& Ar, TourCircuit::FBatch& OutBatch)
{
    return ReadBatchInternal(Ar, OutBatch);
}

void WriteSurfaceGrid(FArchive& Ar, const TourCircuit::FGroundSurfaceGrid& Grid)
{
    int32 NX = Grid.NX, NY = Grid.NY;
    double MinX = Grid.MinXCm, MinY = Grid.MinYCm, Cell = Grid.CellCm;
    Ar << NX << NY << MinX << MinY << Cell;
    WriteRawArray(Ar, Grid.Packed2Bit.GetData(), Grid.Packed2Bit.Num(), sizeof(uint8));
}

bool ReadSurfaceGrid(FArchive& Ar, TourCircuit::FGroundSurfaceGrid& OutGrid)
{
    Ar << OutGrid.NX << OutGrid.NY << OutGrid.MinXCm << OutGrid.MinYCm << OutGrid.CellCm;
    if (Ar.IsError() || OutGrid.NX < 0 || OutGrid.NY < 0 || !(OutGrid.CellCm > 0.0))
    {
        return false;
    }
    OutGrid.InvCellCm = 1.0 / OutGrid.CellCm;
    return ReadPodArray(Ar, OutGrid.Packed2Bit, 16 * 1024 * 1024);
}

UTexture2D* CreateGroundMaskTextureFromPixels(UObject* Outer, const TCHAR* Name, int32 Size, const TArray<FColor>& Pixels)
{
    if (Size <= 0 || Pixels.Num() != Size * Size)
    {
        return nullptr;
    }
    UTexture2D* Tex = UTexture2D::CreateTransient(Size, Size, PF_B8G8R8A8, Name);
    if (!Tex) return nullptr;
    if (Outer && Tex->GetOuter() != Outer)
    {
        Tex->Rename(nullptr, Outer, REN_DontCreateRedirectors | REN_NonTransactional);
    }
    Tex->SRGB = false;
    Tex->CompressionSettings = TC_VectorDisplacementmap;
    Tex->Filter = TF_Bilinear;
    Tex->AddressX = TA_Clamp;
    Tex->AddressY = TA_Clamp;
    Tex->MipGenSettings = TMGS_NoMipmaps;
    Tex->NeverStream = true;
    Tex->LODGroup = TEXTUREGROUP_Pixels2D;

    FTexturePlatformData* PlatformData = Tex->GetPlatformData();
    if (!PlatformData || PlatformData->Mips.IsEmpty()) return nullptr;
    FTexture2DMipMap& Mip = PlatformData->Mips[0];
    void* Dst = Mip.BulkData.Lock(LOCK_READ_WRITE);
    if (!Dst) return nullptr;
    FMemory::Memcpy(Dst, Pixels.GetData(), int64(Pixels.Num()) * int64(sizeof(FColor)));
    Mip.BulkData.Unlock();
    Tex->UpdateResource();
    return Tex;
}

uint64 ComputeSilverstoneVenueBuilderHash()
{
    uint64 H = HashBytes64(&SilverstoneVenueBuilderVer, sizeof(SilverstoneVenueBuilderVer));
    H = HashFileMetadata64(FPaths::ProjectContentDir() / TEXT("Silverstone/Venue.bin"), H);
    H = HashFileMetadata64(FPaths::ProjectContentDir() / TEXT("Silverstone/VenueNanite.manifest"), H);
    H = HashFileMetadata64(FPaths::ProjectContentDir() / TEXT("Silverstone/Elevation.bin"), H);
    return H;
}

bool SaveSilverstoneVenueCache(uint64 BuilderHash, const FCachedSilverstoneVenueData& Data)
{
    TArray<uint8> Bytes;
    Bytes.Reserve(8 * 1024 * 1024);
    FMemoryWriter Ar(Bytes);

    int32 NumLayers = Data.Layers.Num();
    Ar << NumLayers;
    for (const FCachedVenueLayer& L : Data.Layers)
    {
        int32 Id = L.Id, Style = L.Style;
        uint8 Role = L.Role;
        Ar << Id << Style << Role;
        WriteBatchInternal(Ar, L.Batch);
    }
    int32 NumMats = Data.NaniteLayerMats.Num();
    Ar << NumMats;
    for (const FCachedVenueNaniteMat& M : Data.NaniteLayerMats)
    {
        int32 Id = M.Id, Style = M.Style;
        Ar << Id << Style;
    }
    WriteBatchInternal(Ar, Data.StructureCollision);
    int32 StructTris = Data.StructureCollisionTris;
    Ar << StructTris;
    WriteRawArray(Ar, Data.TreeSites.GetData(), Data.TreeSites.Num(), sizeof(FVector));

    const FString FileName = FString::Printf(TEXT("VenueCollision_Silverstone_%016llx.tcache"), BuilderHash);
    return SaveCacheBlob(FileName, ECacheKind::VenueCollision, BuilderHash, Bytes);
}

bool LoadSilverstoneVenueCache(uint64 BuilderHash, FCachedSilverstoneVenueData& OutData)
{
    OutData = {};
    const FString FileName = FString::Printf(TEXT("VenueCollision_Silverstone_%016llx.tcache"), BuilderHash);
    TArray<uint8> Bytes;
    if (!LoadCacheBlob(FileName, ECacheKind::VenueCollision, BuilderHash, Bytes))
    {
        return false;
    }

    FMemoryReader Ar(Bytes);
    int32 NumLayers = 0;
    Ar << NumLayers;
    if (Ar.IsError() || NumLayers < 0 || NumLayers > 256) return false;
    OutData.Layers.SetNum(NumLayers);
    for (int32 I = 0; I < NumLayers; ++I)
    {
        Ar << OutData.Layers[I].Id << OutData.Layers[I].Style << OutData.Layers[I].Role;
        if (!ReadBatchInternal(Ar, OutData.Layers[I].Batch)) return false;
    }
    int32 NumMats = 0;
    Ar << NumMats;
    if (Ar.IsError() || NumMats < 0 || NumMats > 256) return false;
    OutData.NaniteLayerMats.SetNum(NumMats);
    for (int32 I = 0; I < NumMats; ++I)
    {
        Ar << OutData.NaniteLayerMats[I].Id << OutData.NaniteLayerMats[I].Style;
    }
    if (!ReadBatchInternal(Ar, OutData.StructureCollision)) return false;
    Ar << OutData.StructureCollisionTris;
    if (!ReadPodArray(Ar, OutData.TreeSites, 100000)) return false;
    return !Ar.IsError();
}

uint64 ComputeSilverstoneGroundMaskHash()
{
    uint64 H = HashBytes64(&SilverstoneGroundMaskBuilderVer, sizeof(SilverstoneGroundMaskBuilderVer));
    H = HashFileMetadata64(FPaths::ProjectContentDir() / TEXT("Silverstone/Venue.bin"), H);
    H = HashFileMetadata64(FPaths::ProjectContentDir() / TEXT("Silverstone/Elevation.bin"), H);
    return H;
}

uint64 ComputeCircuitGroundMaskHash(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TourCircuit::FTourCircuitSurvey& Survey,
    const FString& TerrainFallbackRelPath)
{
    uint64 H = HashBytes64(&CircuitGroundMaskBuilderVer, sizeof(CircuitGroundMaskBuilderVer));
    const uint32 IdVal = uint32(CircuitId);
    H = HashBytes64(&IdVal, sizeof(IdVal), H);
    const int32 N = Survey.NumSamples();
    H = HashBytes64(&N, sizeof(N), H);
    H = HashBytes64(&Survey.LengthCm, sizeof(Survey.LengthCm), H);
    H = HashBytes64(&Survey.BoundsCm, sizeof(Survey.BoundsCm), H);
    if (!Survey.Line.IsEmpty())
    {
        H = HashBytes64(Survey.Line.GetData(), int64(Survey.Line.Num()) * int64(sizeof(FVector)), H);
    }
    if (!TerrainFallbackRelPath.IsEmpty())
    {
        H = HashFileMetadata64(FPaths::ProjectContentDir() / TerrainFallbackRelPath, H);
    }
    return H;
}

uint64 ComputeSpaGroundMaskHash(const TourCircuit::FTourCircuitSurvey& Survey)
{
    uint64 H = HashBytes64(&SpaGroundMaskBuilderVer, sizeof(SpaGroundMaskBuilderVer));
    const int32 N = Survey.NumSamples();
    H = HashBytes64(&N, sizeof(N), H);
    H = HashBytes64(&Survey.LengthCm, sizeof(Survey.LengthCm), H);
    H = HashBytes64(&Survey.BoundsCm, sizeof(Survey.BoundsCm), H);
    if (!Survey.Line.IsEmpty())
    {
        H = HashBytes64(Survey.Line.GetData(), int64(Survey.Line.Num()) * int64(sizeof(FVector)), H);
    }
    H = HashFileMetadata64(FPaths::ProjectContentDir() / TEXT("Spa/TerrainFallback.bin"), H);
    return H;
}

bool SaveGroundMaskBundle(TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash,
    const FCachedGroundMaskBundle& Bundle)
{
    TArray<uint8> Bytes;
    Bytes.Reserve(32 * 1024 * 1024);
    FMemoryWriter Ar(Bytes);

    double MinX = Bundle.MinX, MinY = Bundle.MinY, MaxX = Bundle.MaxX, MaxY = Bundle.MaxY;
    int32 NX = Bundle.NX, NY = Bundle.NY, TexSize = Bundle.TexSize;
    Ar << MinX << MinY << MaxX << MaxY << NX << NY;
    WriteRawArray(Ar, Bundle.Flags.GetData(), Bundle.Flags.Num(), sizeof(uint8));
    WriteRawArray(Ar, Bundle.DistNonGrass.GetData(), Bundle.DistNonGrass.Num(), sizeof(uint8));
    WriteRawArray(Ar, Bundle.DistBorder.GetData(), Bundle.DistBorder.Num(), sizeof(uint8));
    WriteRawArray(Ar, Bundle.DistBarrier.GetData(), Bundle.DistBarrier.Num(), sizeof(uint8));
    WriteRawArray(Ar, Bundle.DistRoadCenter.GetData(), Bundle.DistRoadCenter.Num(), sizeof(uint8));
    WriteRawArray(Ar, Bundle.DistGravel.GetData(), Bundle.DistGravel.Num(), sizeof(uint8));
    WriteRawArray(Ar, Bundle.DistGrass.GetData(), Bundle.DistGrass.Num(), sizeof(uint8));
    WriteSurfaceGrid(Ar, Bundle.SurfaceGrid);
    Ar << TexSize;
    WriteRawArray(Ar, Bundle.TexPixels.GetData(), Bundle.TexPixels.Num(), sizeof(FColor));

    const FString FileName = FString::Printf(TEXT("GroundMask_%u_%016llx.tcache"), uint32(CircuitId), BuilderHash);
    return SaveCacheBlob(FileName, ECacheKind::GroundMask, BuilderHash, Bytes);
}

bool LoadGroundMaskBundle(TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash,
    FCachedGroundMaskBundle& OutBundle)
{
    OutBundle = {};
    const FString FileName = FString::Printf(TEXT("GroundMask_%u_%016llx.tcache"), uint32(CircuitId), BuilderHash);
    TArray<uint8> Bytes;
    if (!LoadCacheBlob(FileName, ECacheKind::GroundMask, BuilderHash, Bytes))
    {
        return false;
    }

    FMemoryReader Ar(Bytes);
    Ar << OutBundle.MinX << OutBundle.MinY << OutBundle.MaxX << OutBundle.MaxY << OutBundle.NX << OutBundle.NY;
    if (Ar.IsError() || OutBundle.NX <= 0 || OutBundle.NY <= 0 || OutBundle.NX > 8192 || OutBundle.NY > 8192)
    {
        return false;
    }
    const int32 MaxCells = OutBundle.NX * OutBundle.NY;
    if (!ReadPodArray(Ar, OutBundle.Flags, MaxCells)
        || !ReadPodArray(Ar, OutBundle.DistNonGrass, MaxCells)
        || !ReadPodArray(Ar, OutBundle.DistBorder, MaxCells)
        || !ReadPodArray(Ar, OutBundle.DistBarrier, MaxCells)
        || !ReadPodArray(Ar, OutBundle.DistRoadCenter, MaxCells)
        || !ReadPodArray(Ar, OutBundle.DistGravel, MaxCells)
        || !ReadPodArray(Ar, OutBundle.DistGrass, MaxCells)
        || !ReadSurfaceGrid(Ar, OutBundle.SurfaceGrid))
    {
        return false;
    }
    Ar << OutBundle.TexSize;
    if (Ar.IsError() || OutBundle.TexSize < 0 || OutBundle.TexSize > 4096)
    {
        return false;
    }
    if (!ReadPodArray(Ar, OutBundle.TexPixels, 4096 * 4096))
    {
        return false;
    }
    return !Ar.IsError() && (OutBundle.TexSize == 0 || OutBundle.TexPixels.Num() == OutBundle.TexSize * OutBundle.TexSize);
}

void StoreInMemoryGroundMaskBundle(TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash,
    TSharedRef<const FCachedGroundMaskBundle, ESPMode::ThreadSafe> Bundle)
{
    FScopeLock Lock(&GMemMaskLock);
    FMemMaskEntry& Entry = GMemMaskCache.FindOrAdd(uint8(CircuitId));
    Entry.Hash = BuilderHash;
    Entry.Bundle = Bundle;
}

TSharedPtr<const FCachedGroundMaskBundle, ESPMode::ThreadSafe> FindInMemoryGroundMaskBundle(
    TourTrackRegistry::ETourCircuitId CircuitId, uint64 BuilderHash)
{
    FScopeLock Lock(&GMemMaskLock);
    if (const FMemMaskEntry* Found = GMemMaskCache.Find(uint8(CircuitId)))
    {
        if (Found->Hash == BuilderHash && Found->Bundle.IsValid())
        {
            return Found->Bundle;
        }
    }
    return nullptr;
}

void ClearInMemoryCaches()
{
    FScopeLock Lock(&GMemMaskLock);
    GMemMaskCache.Reset();
}

uint64 ComputeCircuitGeometryBuilderHash(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TourCircuit::FTourCircuitSurvey& Survey,
    const FString& TerrainFallbackRelPath)
{
    uint64 H = ComputeCircuitGroundMaskHash(CircuitId, Survey, TerrainFallbackRelPath);
    H = HashBytes64(&CircuitGeometryBuilderVer, sizeof(CircuitGeometryBuilderVer), H);
    if (!Survey.HalfWidthsCm.IsEmpty())
    {
        H = HashBytes64(Survey.HalfWidthsCm.GetData(), int64(Survey.HalfWidthsCm.Num()) * int64(sizeof(double)), H);
    }
    if (!Survey.CamberRad.IsEmpty())
    {
        H = HashBytes64(Survey.CamberRad.GetData(), int64(Survey.CamberRad.Num()) * int64(sizeof(double)), H);
    }
    return H;
}

bool SaveCircuitGeometryBundle(
    TourTrackRegistry::ETourCircuitId CircuitId,
    uint64 BuilderHash,
    const FCachedCircuitGeometryBundle& Bundle)
{
    TArray<uint8> Bytes;
    Bytes.Reserve(32 * 1024 * 1024);
    FMemoryWriter Ar(Bytes);
    WriteBatchInternal(Ar, Bundle.Road);
    WriteBatchInternal(Ar, Bundle.Kerbs);
    WriteBatchInternal(Ar, Bundle.Trim);
    WriteBatchInternal(Ar, Bundle.RunoffAsphalt);
    WriteBatchInternal(Ar, Bundle.RunoffGravel);
    WriteBatchInternal(Ar, Bundle.Guardrails);
    WriteBatchInternal(Ar, Bundle.TyreBarriers);
    WriteBatchInternal(Ar, Bundle.TerrainCollision);
    WriteBatchInternal(Ar, Bundle.Structures);
    WriteBatchInternal(Ar, Bundle.Terrain);
    WriteBatchInternal(Ar, Bundle.NearTerrain);

    const FString FileName = FString::Printf(TEXT("CircuitGeometry_%u_%016llx.tcache"), uint32(CircuitId), BuilderHash);
    return SaveCacheBlob(FileName, ECacheKind::CircuitGeometry, BuilderHash, Bytes);
}

bool LoadCircuitGeometryBundle(
    TourTrackRegistry::ETourCircuitId CircuitId,
    uint64 BuilderHash,
    FCachedCircuitGeometryBundle& OutBundle)
{
    OutBundle = {};
    const FString FileName = FString::Printf(TEXT("CircuitGeometry_%u_%016llx.tcache"), uint32(CircuitId), BuilderHash);
    TArray<uint8> Bytes;
    if (!LoadCacheBlob(FileName, ECacheKind::CircuitGeometry, BuilderHash, Bytes))
    {
        return false;
    }

    FMemoryReader Ar(Bytes);
    return ReadBatchInternal(Ar, OutBundle.Road)
        && ReadBatchInternal(Ar, OutBundle.Kerbs)
        && ReadBatchInternal(Ar, OutBundle.Trim)
        && ReadBatchInternal(Ar, OutBundle.RunoffAsphalt)
        && ReadBatchInternal(Ar, OutBundle.RunoffGravel)
        && ReadBatchInternal(Ar, OutBundle.Guardrails)
        && ReadBatchInternal(Ar, OutBundle.TyreBarriers)
        && ReadBatchInternal(Ar, OutBundle.TerrainCollision)
        && ReadBatchInternal(Ar, OutBundle.Structures)
        && ReadBatchInternal(Ar, OutBundle.Terrain)
        && ReadBatchInternal(Ar, OutBundle.NearTerrain)
        && !Ar.IsError();
}

uint64 ComputeSpaGeometryBuilderHash(const TourCircuit::FTourCircuitSurvey& Survey)
{
    uint64 H = HashBytes64(&SpaGeometryBuilderVer, sizeof(SpaGeometryBuilderVer));
    H = ComputeSpaGroundMaskHash(Survey);
    H = HashBytes64(&SpaGeometryBuilderVer, sizeof(SpaGeometryBuilderVer), H);
    if (!Survey.HalfWidthsCm.IsEmpty())
    {
        H = HashBytes64(Survey.HalfWidthsCm.GetData(), int64(Survey.HalfWidthsCm.Num()) * int64(sizeof(double)), H);
    }
    if (!Survey.CamberRad.IsEmpty())
    {
        H = HashBytes64(Survey.CamberRad.GetData(), int64(Survey.CamberRad.Num()) * int64(sizeof(double)), H);
    }
    return H;
}

bool SaveSpaGeometryBundle(uint64 BuilderHash, const FCachedSpaGeometryBundle& Bundle)
{
    TArray<uint8> Bytes;
    Bytes.Reserve(32 * 1024 * 1024);
    FMemoryWriter Ar(Bytes);
    WriteBatchInternal(Ar, Bundle.Road);
    WriteBatchInternal(Ar, Bundle.Kerbs);
    WriteBatchInternal(Ar, Bundle.Trim);
    WriteBatchInternal(Ar, Bundle.RunoffAsphalt);
    WriteBatchInternal(Ar, Bundle.RunoffGravel);
    WriteBatchInternal(Ar, Bundle.Guardrails);
    WriteBatchInternal(Ar, Bundle.TyreBarriers);
    WriteBatchInternal(Ar, Bundle.TerrainCollision);

    const FString FileName = FString::Printf(TEXT("SpaGeometry_%016llx.tcache"), BuilderHash);
    return SaveCacheBlob(FileName, ECacheKind::SpaGeometry, BuilderHash, Bytes);
}

bool LoadSpaGeometryBundle(uint64 BuilderHash, FCachedSpaGeometryBundle& OutBundle)
{
    OutBundle = {};
    const FString FileName = FString::Printf(TEXT("SpaGeometry_%016llx.tcache"), BuilderHash);
    TArray<uint8> Bytes;
    if (!LoadCacheBlob(FileName, ECacheKind::SpaGeometry, BuilderHash, Bytes))
    {
        return false;
    }

    FMemoryReader Ar(Bytes);
    return ReadBatchInternal(Ar, OutBundle.Road)
        && ReadBatchInternal(Ar, OutBundle.Kerbs)
        && ReadBatchInternal(Ar, OutBundle.Trim)
        && ReadBatchInternal(Ar, OutBundle.RunoffAsphalt)
        && ReadBatchInternal(Ar, OutBundle.RunoffGravel)
        && ReadBatchInternal(Ar, OutBundle.Guardrails)
        && ReadBatchInternal(Ar, OutBundle.TyreBarriers)
        && ReadBatchInternal(Ar, OutBundle.TerrainCollision)
        && ReadBatchInternal(Ar, OutBundle.Structures)
        && ReadBatchInternal(Ar, OutBundle.Terrain)
        && ReadBatchInternal(Ar, OutBundle.NearTerrain)
        && !Ar.IsError();
}
}
