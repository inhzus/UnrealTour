#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"

class UMaterialInterface;

#if WITH_EDITOR
namespace TourCircuit
{
struct FCircuitNaniteBatchSpec
{
	const FBatch* Batch = nullptr;
	const TCHAR* CategoryTag = nullptr;
	const TCHAR* AssetPrefix = nullptr;
	double TileSizeCm = 65000.0;
	bool bIsTerrain = false;
	UMaterialInterface* Material = nullptr;
};

struct FCircuitNaniteCookConfig
{
	FString LogPrefix;
	FName MaterialSlotName;
	FString DestPackageRoot;
	FString DiskNaniteDir;
	FString ManifestPath;
	FString ManifestHeaderComment;
	TArray<FCircuitNaniteBatchSpec> Batches;
};

UMaterialInterface* LoadOrBuildCircuitNaniteMaterial(
	const TCHAR* LogPrefix,
	const FString& PackagePath,
	const FString& AssetName,
	float RoughnessVal,
	float SpecularVal);

FString MakeCircuitTileName(const TCHAR* Prefix, FIntPoint Key);

bool CookCircuitBatchTiles(
	const FBatch& Batch,
	const TCHAR* LogPrefix,
	FName MaterialSlotName,
	const TCHAR* CategoryTag,
	const TCHAR* AssetPrefix,
	double TileSizeCm,
	bool bIsTerrain,
	UMaterialInterface* Mat,
	const FString& DestRoot,
	TArray<FString>& OutManifestLines,
	int32& OutTileCount,
	int32& OutTriCount);

bool CookCircuitNanite(const FCircuitNaniteCookConfig& Config);
} // namespace TourCircuit
#endif
