#include "CookSuzukaNanite.h"

#if WITH_EDITOR
#include "SuzukaCircuitBuilder.h"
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

namespace
{
UMaterialInterface* LoadOrBuildSuzukaNaniteMaterial(const FString& PackagePath, const FString& AssetName,
                                                    float RoughnessVal, float SpecularVal)
{
	const FString ObjectPath = FString::Printf(TEXT("%s.%s"), *PackagePath, *AssetName);
	if (UMaterialInterface* ExistingAuthored = LoadObject<UMaterialInterface>(nullptr, *ObjectPath))
	{
		UE_LOG(LogTemp, Display, TEXT("CookSuzukaNanite: Using authored Nanite material %s"), *ObjectPath);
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
		UE_LOG(LogTemp, Error, TEXT("CookSuzukaNanite: Failed to save material %s"), *Filename);
		return nullptr;
	}
	UE_LOG(LogTemp, Display, TEXT("CookSuzukaNanite: Saved fallback Nanite material %s"), *PackagePath);
	return Mat;
}

FString SuzukaTileName(const TCHAR* Prefix, FIntPoint Key)
{
	auto AxisStr = [](int32 V) -> FString
	{
		return V < 0 ? FString::Printf(TEXT("N%d"), -V) : FString::Printf(TEXT("P%d"), V);
	};
	return FString::Printf(TEXT("%s_%s_%s"), Prefix, *AxisStr(Key.X), *AxisStr(Key.Y));
}

bool CookSuzukaBatchTiles(const TourCircuit::FBatch& Batch, const TCHAR* CategoryTag, const TCHAR* AssetPrefix,
                          double TileSizeCm, bool bIsTerrain, UMaterialInterface* Mat,
                          const FString& DestRoot, TArray<FString>& OutManifestLines, int32& OutTileCount, int32& OutTriCount)
{
	OutTileCount = 0;
	OutTriCount = 0;
	if (Batch.Indices.Num() < 3) return true;

	TMap<FIntPoint, TArray<int32>> Buckets;
	for (int32 T = 0; T + 2 < Batch.Indices.Num(); T += 3)
	{
		const int32 I0 = Batch.Indices[T];
		const int32 I1 = Batch.Indices[T + 1];
		const int32 I2 = Batch.Indices[T + 2];
		if (I0 == I1 || I1 == I2 || I0 == I2) continue;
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
		if (Tris.Num() < 3) continue;

		FBox Bounds(ForceInit);
		for (int32 VIdx : Tris) Bounds += Batch.Points[VIdx];
		if (!Bounds.IsValid) continue;

		const FVector Origin = Bounds.GetCenter();
		const FVector3f Origin3f(Origin);
		const FString AssetName = SuzukaTileName(AssetPrefix, Key);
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

		const FName SlotName(TEXT("SuzukaCore"));
		const FPolygonGroupID PolyGroupID = MD->CreatePolygonGroup();
		PolyGroupMatNames[PolyGroupID] = SlotName;
		StaticMesh->GetStaticMaterials().Reset();
		StaticMesh->GetStaticMaterials().Add(FStaticMaterial(Mat, SlotName, SlotName));

		FMeshSectionInfo SecInfo(0);
		SecInfo.bCastShadow = !bIsTerrain;
		SecInfo.bEnableCollision = false;
		StaticMesh->GetSectionInfoMap().Set(0, 0, SecInfo);

		TMap<int32, FVertexInstanceID> InstRemap;
		InstRemap.Reserve(Tris.Num() / 2);

		auto GetOrAdd = [&](int32 SrcIdx) -> FVertexInstanceID
		{
			if (const FVertexInstanceID* Found = InstRemap.Find(SrcIdx))
				return *Found;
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
			if (((P1 - P0) ^ (P2 - P0)).SizeSquared() < 1e-4f) continue;

			const FVertexInstanceID VI0 = GetOrAdd(I0);
			const FVertexInstanceID VI1 = GetOrAdd(I1);
			const FVertexInstanceID VI2 = GetOrAdd(I2);
			if (VI0 == VI1 || VI1 == VI2 || VI0 == VI2) continue;

			MD->CreateTriangle(PolyGroupID, TArrayView<const FVertexInstanceID>({VI0, VI1, VI2}));
			++BuiltTris;
		}
		if (BuiltTris == 0) continue;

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
			UE_LOG(LogTemp, Error, TEXT("CookSuzukaNanite: %s built WITHOUT valid Nanite data!"), *AssetName);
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
			UE_LOG(LogTemp, Error, TEXT("CookSuzukaNanite: Failed to save %s"), *Filename);
			return false;
		}

		OutManifestLines.Add(FString::Printf(
			TEXT("%s %s %.3f %.3f %.3f %d"),
			CategoryTag, *AssetName, Origin.X, Origin.Y, Origin.Z, BuiltTris));
		++OutTileCount;
		OutTriCount += BuiltTris;
		UE_LOG(LogTemp, Display, TEXT("CookSuzukaNanite: Saved %-30s cat=%-11s tris=%7d"),
			*AssetName, CategoryTag, BuiltTris);
	}
	return true;
}
} // namespace

UCookSuzukaNaniteCommandlet::UCookSuzukaNaniteCommandlet()
{
	IsClient = false;
	IsEditor = true;
	IsServer = false;
	LogToConsole = true;
}

int32 UCookSuzukaNaniteCommandlet::Main(const FString& Params)
{
	UE_LOG(LogTemp, Display, TEXT("CookSuzukaNanite: Starting offline Nanite cook for Suzuka Circuit Wave 2 (2.67 m NearTerrain + 3D Crossover Bridge)"));

	UMaterialInterface* MatArmco = LoadOrBuildSuzukaNaniteMaterial(
		TEXT("/Game/Track/Suzuka/Materials/M_SuzukaArmco"), TEXT("M_SuzukaArmco"), 0.42f, 0.52f);
	UMaterialInterface* MatTyre = LoadOrBuildSuzukaNaniteMaterial(
		TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTyreWall"), TEXT("M_SuzukaTyreWall"), 0.88f, 0.28f);
	UMaterialInterface* MatStruct = LoadOrBuildSuzukaNaniteMaterial(
		TEXT("/Game/Track/Suzuka/Materials/M_SuzukaStructure"), TEXT("M_SuzukaStructure"), 0.80f, 0.36f);
	UMaterialInterface* MatTerrain = LoadOrBuildSuzukaNaniteMaterial(
		TEXT("/Game/Track/Suzuka/Materials/M_SuzukaTerrain"), TEXT("M_SuzukaTerrain"), 0.88f, 0.18f);
	if (!MatArmco || !MatTyre || !MatStruct || !MatTerrain)
		return 1;

	const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourCircuit::BuildSuzukaSurvey();
	TourCircuit::FSuzukaBuildGeometry Geo;
	TourCircuit::BuildSuzukaGeometry(*Survey, Geo, nullptr, nullptr, true);

	const FString DestRoot = TEXT("/Game/Track/Suzuka/Nanite");
	const FString NaniteDir = FPaths::ProjectContentDir() / TEXT("Track") / TEXT("Suzuka") / TEXT("Nanite");
	IFileManager::Get().DeleteDirectory(*NaniteDir, false, true);
	IFileManager::Get().MakeDirectory(*NaniteDir, true);

	TArray<FString> ManifestLines;
	ManifestLines.Add(TEXT("# Generated by UCookSuzukaNaniteCommandlet — Suzuka Circuit Wave 2 Nanite tiles (2.67 m NearTerrain + 8 m FarTerrain)"));
	ManifestLines.Add(TEXT("VERSION 1"));

	int32 GCount = 0, GTris = 0;
	int32 TCount = 0, TTris = 0;
	int32 SCount = 0, STris = 0;
	int32 TerCount = 0, TerTris = 0;
	int32 NearTerCount = 0, NearTerTris = 0;

	if (!CookSuzukaBatchTiles(Geo.Guardrails, TEXT("Guardrail"), TEXT("SM_SuzukaGuardrail"), 65000.0, false, MatArmco, DestRoot, ManifestLines, GCount, GTris))
		return 1;
	if (!CookSuzukaBatchTiles(Geo.TyreBarriers, TEXT("TyreWall"), TEXT("SM_SuzukaTyreWall"), 65000.0, false, MatTyre, DestRoot, ManifestLines, TCount, TTris))
		return 1;
	if (!CookSuzukaBatchTiles(Geo.Structures, TEXT("Structure"), TEXT("SM_SuzukaVenue"), 80000.0, false, MatStruct, DestRoot, ManifestLines, SCount, STris))
		return 1;
	if (!CookSuzukaBatchTiles(Geo.Terrain, TEXT("Terrain"), TEXT("SM_SuzukaTerrain"), 75000.0, true, MatTerrain, DestRoot, ManifestLines, TerCount, TerTris))
		return 1;
	if (!CookSuzukaBatchTiles(Geo.NearTerrain, TEXT("NearTerrain"), TEXT("SM_SuzukaNearTerrain"), 45000.0, true, MatTerrain, DestRoot, ManifestLines, NearTerCount, NearTerTris))
		return 1;

	const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Suzuka") / TEXT("VenueNanite.manifest");
	IFileManager::Get().MakeDirectory(*FPaths::GetPath(ManifestPath), true);
	const FString ManifestText = FString::Join(ManifestLines, TEXT("\n")) + TEXT("\n");
	if (!FFileHelper::SaveStringToFile(ManifestText, *ManifestPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		UE_LOG(LogTemp, Error, TEXT("CookSuzukaNanite: Failed to write %s"), *ManifestPath);
		return 1;
	}

	UE_LOG(LogTemp, Display,
		TEXT("CookSuzukaNanite: Complete! guardrails=%d(%d tris) tyres=%d(%d tris) structs=%d(%d tris) farTerrain=%d(%d tris) nearTerrain=%d(%d tris)"),
		GCount, GTris, TCount, TTris, SCount, STris, TerCount, TerTris, NearTerCount, NearTerTris);
	return 0;
}

#else

UCookSuzukaNaniteCommandlet::UCookSuzukaNaniteCommandlet() {}
int32 UCookSuzukaNaniteCommandlet::Main(const FString&) { return 1; }

#endif
