#include "CookCircuitNanite.h"

#if WITH_EDITOR
#include "AssetRegistry/AssetRegistryModule.h"
#include "Engine/StaticMesh.h"
#include "HAL/FileManager.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionConstant.h"
#include "Materials/MaterialExpressionVertexColor.h"
#include "Materials/MaterialInterface.h"
#include "MeshDescription.h"
#include "Misc/FileHelper.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "PhysicsEngine/BodySetup.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"

namespace TourCircuit
{
UMaterialInterface* LoadOrBuildCircuitNaniteMaterial(
	const TCHAR* LogPrefix,
	const FString& PackagePath,
	const FString& AssetName,
	float RoughnessVal,
	float SpecularVal)
{
	const TCHAR* Prefix = LogPrefix ? LogPrefix : TEXT("CookCircuitNanite");
	const FString ObjectPath = FString::Printf(TEXT("%s.%s"), *PackagePath, *AssetName);
	if (UMaterialInterface* ExistingAuthored = LoadObject<UMaterialInterface>(nullptr, *ObjectPath))
	{
		UE_LOG(LogTemp, Display, TEXT("%s: Using authored Nanite material %s"), Prefix, *ObjectPath);
		return ExistingAuthored;
	}

	UPackage* Pkg = CreatePackage(*PackagePath);
	Pkg->FullyLoad();

	if (UObject* Existing = StaticFindObjectFast(UMaterial::StaticClass(), Pkg, *AssetName))
	{
		Existing->ClearFlags(RF_Public | RF_Standalone);
		Existing->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors | REN_NonTransactional);
	}

	UMaterial* Mat = NewObject<UMaterial>(Pkg, *AssetName, RF_Public | RF_Standalone);
	Mat->SetMaterialUsage(MATUSAGE_Nanite);
	Mat->SetShadingModel(MSM_DefaultLit);

	auto* VC = NewObject<UMaterialExpressionVertexColor>(Mat);
	auto* Rough = NewObject<UMaterialExpressionConstant>(Mat);
	Rough->R = RoughnessVal;
	auto* Spec = NewObject<UMaterialExpressionConstant>(Mat);
	Spec->R = SpecularVal;

	UMaterialEditorOnlyData* Ed = Mat->GetEditorOnlyData();
	Ed->ExpressionCollection.Expressions.Add(VC);
	Ed->ExpressionCollection.Expressions.Add(Rough);
	Ed->ExpressionCollection.Expressions.Add(Spec);
	Ed->BaseColor.Connect(0, VC);
	Ed->Roughness.Connect(0, Rough);
	Ed->Specular.Connect(0, Spec);

	Mat->PreEditChange(nullptr);
	Mat->PostEditChange();

	FAssetRegistryModule::AssetCreated(Mat);
	Pkg->MarkPackageDirty();
	const FString Filename = FPackageName::LongPackageNameToFilename(
		PackagePath, FPackageName::GetAssetPackageExtension());
	IFileManager::Get().MakeDirectory(*FPaths::GetPath(Filename), true);

	FSavePackageArgs SaveArgs;
	SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
	SaveArgs.SaveFlags = SAVE_NoError;
	if (!UPackage::SavePackage(Pkg, Mat, *Filename, SaveArgs))
	{
		UE_LOG(LogTemp, Error, TEXT("%s: Failed to save material %s"), Prefix, *Filename);
		return nullptr;
	}
	UE_LOG(LogTemp, Display, TEXT("%s: Saved fallback Nanite material %s"), Prefix, *PackagePath);
	return Mat;
}

FString MakeCircuitTileName(const TCHAR* Prefix, FIntPoint Key)
{
	auto AxisStr = [](int32 V) -> FString
	{
		return V < 0 ? FString::Printf(TEXT("N%d"), -V) : FString::Printf(TEXT("P%d"), V);
	};
	return FString::Printf(TEXT("%s_%s_%s"), Prefix, *AxisStr(Key.X), *AxisStr(Key.Y));
}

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
	int32& OutTriCount)
{
	const TCHAR* Prefix = LogPrefix ? LogPrefix : TEXT("CookCircuitNanite");
	OutTileCount = 0;
	OutTriCount = 0;
	if (Batch.Indices.Num() < 3)
	{
		return true;
	}

	// Partition triangles spatially into TileSizeCm x TileSizeCm buckets by centroid.
	TMap<FIntPoint, TArray<int32>> Buckets;
	for (int32 T = 0; T + 2 < Batch.Indices.Num(); T += 3)
	{
		const int32 I0 = Batch.Indices[T];
		const int32 I1 = Batch.Indices[T + 1];
		const int32 I2 = Batch.Indices[T + 2];
		if (I0 == I1 || I1 == I2 || I0 == I2)
		{
			continue;
		}
		const FVector C = (Batch.Points[I0] + Batch.Points[I1] + Batch.Points[I2]) * (1.0 / 3.0);
		const FIntPoint Key(FMath::FloorToInt32(C.X / TileSizeCm), FMath::FloorToInt32(C.Y / TileSizeCm));
		TArray<int32>& List = Buckets.FindOrAdd(Key);
		List.Add(I0);
		List.Add(I1);
		List.Add(I2);
	}

	TArray<FIntPoint> Keys;
	Buckets.GetKeys(Keys);
	Keys.Sort([](const FIntPoint& A, const FIntPoint& B)
	{
		return A.X != B.X ? A.X < B.X : A.Y < B.Y;
	});

	for (const FIntPoint& Key : Keys)
	{
		const TArray<int32>& Tris = Buckets[Key];
		if (Tris.Num() < 3)
		{
			continue;
		}

		FBox Bounds(ForceInit);
		for (int32 VIdx : Tris)
		{
			Bounds += Batch.Points[VIdx];
		}
		if (!Bounds.IsValid)
		{
			continue;
		}

		const FVector Origin = Bounds.GetCenter();
		const FVector3f Origin3f(Origin);
		const FString AssetName = MakeCircuitTileName(AssetPrefix, Key);
		const FString PackageName = DestRoot / AssetName;

		UPackage* Package = CreatePackage(*PackageName);
		Package->FullyLoad();
		if (UObject* Existing = StaticFindObjectFast(UStaticMesh::StaticClass(), Package, *AssetName))
		{
			Existing->ClearFlags(RF_Public | RF_Standalone);
			Existing->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors | REN_NonTransactional);
		}

		UStaticMesh* StaticMesh = NewObject<UStaticMesh>(Package, *AssetName, RF_Public | RF_Standalone);
		StaticMesh->InitResources();
		StaticMesh->SetNumSourceModels(1);

		FStaticMeshSourceModel& SrcModel = StaticMesh->GetSourceModel(0);
		SrcModel.BuildSettings.bRecomputeNormals = false;
		SrcModel.BuildSettings.bRecomputeTangents = false;
		SrcModel.BuildSettings.bUseMikkTSpace = false;
		SrcModel.BuildSettings.bRemoveDegenerates = true;
		SrcModel.BuildSettings.bBuildReversedIndexBuffer = false;
		SrcModel.BuildSettings.bGenerateLightmapUVs = false;
		SrcModel.BuildSettings.bUseFullPrecisionUVs = true;
		SrcModel.BuildSettings.bGenerateDistanceFieldAsIfTwoSided = !bIsTerrain;
		SrcModel.BuildSettings.DistanceFieldResolutionScale = bIsTerrain ? 0.0f : 1.0f;
		SrcModel.BuildSettings.MaxLumenMeshCards = bIsTerrain ? 0 : 12;

		FMeshNaniteSettings Nanite = StaticMesh->GetNaniteSettings();
		Nanite.bEnabled = true;
		Nanite.PositionPrecision = MIN_int32;
		Nanite.FallbackTarget = ENaniteFallbackTarget::Auto;
		Nanite.FallbackRelativeError = 1.0f;
		StaticMesh->SetNaniteSettings(Nanite);

		StaticMesh->bGenerateMeshDistanceField = !bIsTerrain;
		StaticMesh->bSupportRayTracing = !bIsTerrain;
		StaticMesh->SetLightingGuid();

		FMeshDescription* MD = StaticMesh->CreateMeshDescription(0);
		FStaticMeshAttributes Attrs(*MD);
		Attrs.Register();

		TVertexAttributesRef<FVector3f> Positions = Attrs.GetVertexPositions();
		TVertexInstanceAttributesRef<FVector3f> Normals = Attrs.GetVertexInstanceNormals();
		TVertexInstanceAttributesRef<FVector3f> Tangents = Attrs.GetVertexInstanceTangents();
		TVertexInstanceAttributesRef<float> BinormalSigns = Attrs.GetVertexInstanceBinormalSigns();
		TVertexInstanceAttributesRef<FVector4f> Colors = Attrs.GetVertexInstanceColors();
		TVertexInstanceAttributesRef<FVector2f> UVs = Attrs.GetVertexInstanceUVs();
		UVs.SetNumChannels(1);
		TPolygonGroupAttributesRef<FName> PolyGroupMatNames = Attrs.GetPolygonGroupMaterialSlotNames();

		const FPolygonGroupID PolyGroupID = MD->CreatePolygonGroup();
		PolyGroupMatNames[PolyGroupID] = MaterialSlotName;
		StaticMesh->GetStaticMaterials().Reset();
		StaticMesh->GetStaticMaterials().Add(FStaticMaterial(Mat, MaterialSlotName, MaterialSlotName));

		FMeshSectionInfo SecInfo(0);
		SecInfo.bCastShadow = !bIsTerrain;
		SecInfo.bEnableCollision = false;
		StaticMesh->GetSectionInfoMap().Set(0, 0, SecInfo);

		TMap<int32, FVertexInstanceID> InstRemap;
		InstRemap.Reserve(Tris.Num() / 2);

		auto GetOrAdd = [&](int32 SrcIdx) -> FVertexInstanceID
		{
			if (const FVertexInstanceID* Found = InstRemap.Find(SrcIdx))
			{
				return *Found;
			}
			const FVertexID VID = MD->CreateVertex();
			Positions[VID] = FVector3f(Batch.Points[SrcIdx]) - Origin3f;
			const FVertexInstanceID VIID = MD->CreateVertexInstance(VID);
			const FVector3f Nrm = Batch.Normals.IsValidIndex(SrcIdx)
				? FVector3f(Batch.Normals[SrcIdx]) : FVector3f::UpVector;
			const FVector3f Tng = Batch.Tangents.IsValidIndex(SrcIdx)
				? FVector3f(Batch.Tangents[SrcIdx].TangentX) : FVector3f::ForwardVector;
			Normals[VIID] = Nrm;
			Tangents[VIID] = Tng;
			BinormalSigns[VIID] = 1.0f;
			const FVector2f UV = Batch.UVs.IsValidIndex(SrcIdx)
				? FVector2f(Batch.UVs[SrcIdx]) : FVector2f::ZeroVector;
			UVs.Set(VIID, 0, UV);
			const FColor Col = Batch.Colors.IsValidIndex(SrcIdx) ? Batch.Colors[SrcIdx] : FColor::White;
			Colors[VIID] = FVector4f(FLinearColor(Col));
			InstRemap.Add(SrcIdx, VIID);
			return VIID;
		};

		int32 BuiltTris = 0;
		for (int32 T = 0; T + 2 < Tris.Num(); T += 3)
		{
			const int32 I0 = Tris[T];
			const int32 I1 = Tris[T + 1];
			const int32 I2 = Tris[T + 2];
			const FVector3f P0(Batch.Points[I0]), P1(Batch.Points[I1]), P2(Batch.Points[I2]);
			if (((P1 - P0) ^ (P2 - P0)).SizeSquared() < 1e-4f)
			{
				continue;
			}

			const FVertexInstanceID VI0 = GetOrAdd(I0);
			const FVertexInstanceID VI1 = GetOrAdd(I1);
			const FVertexInstanceID VI2 = GetOrAdd(I2);
			if (VI0 == VI1 || VI1 == VI2 || VI0 == VI2)
			{
				continue;
			}

			MD->CreateTriangle(PolyGroupID, TArrayView<const FVertexInstanceID>({VI0, VI1, VI2}));
			++BuiltTris;
		}
		if (BuiltTris == 0)
		{
			continue;
		}

		StaticMesh->GetOriginalSectionInfoMap().CopyFrom(StaticMesh->GetSectionInfoMap());
		StaticMesh->CommitMeshDescription(0);

		StaticMesh->CreateBodySetup();
		if (UBodySetup* Body = StaticMesh->GetBodySetup())
		{
			Body->RemoveSimpleCollision();
			Body->CollisionTraceFlag = CTF_UseDefault;
		}

		StaticMesh->Build(false);
		StaticMesh->PostEditChange();

		if (!StaticMesh->HasValidNaniteData())
		{
			UE_LOG(LogTemp, Error, TEXT("%s: %s built WITHOUT valid Nanite data!"), Prefix, *AssetName);
			return false;
		}

		FAssetRegistryModule::AssetCreated(StaticMesh);
		Package->MarkPackageDirty();
		const FString Filename = FPackageName::LongPackageNameToFilename(
			PackageName, FPackageName::GetAssetPackageExtension());
		IFileManager::Get().MakeDirectory(*FPaths::GetPath(Filename), true);

		FSavePackageArgs SaveArgs;
		SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
		SaveArgs.SaveFlags = SAVE_NoError;
		if (!UPackage::SavePackage(Package, StaticMesh, *Filename, SaveArgs))
		{
			UE_LOG(LogTemp, Error, TEXT("%s: Failed to save %s"), Prefix, *Filename);
			return false;
		}

		OutManifestLines.Add(FString::Printf(
			TEXT("%s %s %.3f %.3f %.3f %d"),
			CategoryTag, *AssetName, Origin.X, Origin.Y, Origin.Z, BuiltTris));
		++OutTileCount;
		OutTriCount += BuiltTris;
		UE_LOG(LogTemp, Display, TEXT("%s: Saved %-30s cat=%-11s tris=%7d"),
			Prefix, *AssetName, CategoryTag, BuiltTris);
	}
	return true;
}

bool CookCircuitNanite(const FCircuitNaniteCookConfig& Config)
{
	const TCHAR* Prefix = Config.LogPrefix.IsEmpty() ? TEXT("CookCircuitNanite") : *Config.LogPrefix;

	IFileManager::Get().DeleteDirectory(*Config.DiskNaniteDir, false, true);
	IFileManager::Get().MakeDirectory(*Config.DiskNaniteDir, true);

	TArray<FString> ManifestLines;
	ManifestLines.Add(Config.ManifestHeaderComment);
	ManifestLines.Add(TEXT("VERSION 1"));

	FString SummaryParts;
	for (const FCircuitNaniteBatchSpec& Spec : Config.Batches)
	{
		if (!Spec.Batch || !Spec.Material)
		{
			UE_LOG(LogTemp, Error, TEXT("%s: Null batch or material for category %s"),
				Prefix, Spec.CategoryTag ? Spec.CategoryTag : TEXT("Unknown"));
			return false;
		}
		int32 TileCount = 0;
		int32 TriCount = 0;
		if (!CookCircuitBatchTiles(
				*Spec.Batch,
				Prefix,
				Config.MaterialSlotName,
				Spec.CategoryTag,
				Spec.AssetPrefix,
				Spec.TileSizeCm,
				Spec.bIsTerrain,
				Spec.Material,
				Config.DestPackageRoot,
				ManifestLines,
				TileCount,
				TriCount))
		{
			return false;
		}
		if (!SummaryParts.IsEmpty())
		{
			SummaryParts += TEXT(" ");
		}
		SummaryParts += FString::Printf(TEXT("%s=%d(%d tris)"), Spec.CategoryTag, TileCount, TriCount);
	}

	IFileManager::Get().MakeDirectory(*FPaths::GetPath(Config.ManifestPath), true);
	const FString ManifestText = FString::Join(ManifestLines, TEXT("\n")) + TEXT("\n");
	if (!FFileHelper::SaveStringToFile(ManifestText, *Config.ManifestPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		UE_LOG(LogTemp, Error, TEXT("%s: Failed to write %s"), Prefix, *Config.ManifestPath);
		return false;
	}

	UE_LOG(LogTemp, Display, TEXT("%s: Complete! %s"), Prefix, *SummaryParts);
	return true;
}
} // namespace TourCircuit
#endif
