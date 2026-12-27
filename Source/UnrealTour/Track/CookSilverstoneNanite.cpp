#include "CookSilverstoneNanite.h"

#if WITH_EDITOR
#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "CircuitMesh.h"
#include "CircuitScenery.h"
#include "CircuitVerge.h"
#include "AssetRegistry/AssetRegistryModule.h"
#include "Engine/StaticMesh.h"
#include "HAL/FileManager.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "MaterialShared.h"
#include "MeshDescription.h"
#include "Misc/FileHelper.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "PhysicsEngine/BodySetup.h"
#include "Serialization/MemoryReader.h"
#include "StaticMeshAttributes.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"

namespace
{
constexpr bool IsWireStyle(int32 Style)
{
	// Matches CircuitVenue.cpp Styles[] bWire flags (styles 7, 8, 11, 12, 13).
	return Style == 7 || Style == 8 || Style == 11 || Style == 12 || Style == 13;
}

FLinearColor VenueLayerTint(int32 Id)
{
	// Exact match to CircuitVenue.cpp LayerTint(Id).
	switch (Id)
	{
	case 55: return FLinearColor(.42f, .44f, .46f);
	case 32: return FLinearColor(.46f, .44f, .41f);
	case 35: case 3: case 31: case 0: return TourCircuit::Silver * .84f;
	case 1: case 34: return FLinearColor(.18f, .20f, .22f);
	case 59: return FLinearColor(.36f, .33f, .28f);
	case 7: case 48: case 62: case 63: case 64: case 65:
		return FLinearColor(.84f, .84f, .84f);
	case 47: return FLinearColor(.78f, .78f, .78f);
	default: return FLinearColor(.72f, .72f, .72f);
	}
}

enum class ECookCategory : uint8
{
	StructOpaque,
	StructWire,
	Guardrail,
	TyreWall,
	Glass,
	NearTerrain
};

const TCHAR* CategoryTag(ECookCategory Cat)
{
	switch (Cat)
	{
	case ECookCategory::StructOpaque: return TEXT("StructOpaque");
	case ECookCategory::StructWire:   return TEXT("StructWire");
	case ECookCategory::Guardrail:    return TEXT("Guardrail");
	case ECookCategory::TyreWall:     return TEXT("TyreWall");
	case ECookCategory::Glass:        return TEXT("Glass");
	case ECookCategory::NearTerrain:  return TEXT("NearTerrain");
	default:                          return TEXT("Unknown");
	}
}

struct FCookVertex
{
	FVector3f Pos;
	FVector3f Normal;
	FVector3f Tangent;
	FVector2f UV;
	FVector2f UV1 = FVector2f::ZeroVector;
	FColor Color;
};

struct FCookLayerData
{
	int32 LayerId = 0;
	int32 Style = 0;
	bool bWire = false;
	bool bGlass = false;
	bool bHasUV1 = false;
	TArray<FCookVertex> Verts;
	TArray<int32> Indices;
};

struct FCookTileBucket
{
	ECookCategory Category = ECookCategory::StructOpaque;
	FString AssetName;
	// Map from LayerId (or -1 for Glass / -2 for NearTerrain) -> triangle index triples referencing LayerData
	TMap<int32, TArray<int32>> LayerTriIndices;
	TMap<int32, const FCookLayerData*> LayerSources;
};

FString TileAssetName(ECookCategory Cat, FIntPoint Key)
{
	auto AxisStr = [](int32 V) -> FString
	{
		return V < 0 ? FString::Printf(TEXT("N%d"), -V) : FString::Printf(TEXT("P%d"), V);
	};
	switch (Cat)
	{
	case ECookCategory::StructOpaque:
		return FString::Printf(TEXT("SM_VenueStruct_%s_%s"), *AxisStr(Key.X), *AxisStr(Key.Y));
	case ECookCategory::StructWire:
		return FString::Printf(TEXT("SM_VenueWire_%s_%s"), *AxisStr(Key.X), *AxisStr(Key.Y));
	case ECookCategory::Guardrail:
		return FString::Printf(TEXT("SM_Guardrail_%s_%s"), *AxisStr(Key.X), *AxisStr(Key.Y));
	case ECookCategory::TyreWall:
		return FString::Printf(TEXT("SM_TyreWall_%s_%s"), *AxisStr(Key.X), *AxisStr(Key.Y));
	case ECookCategory::Glass:
		return TEXT("SM_VenueGlass");
	case ECookCategory::NearTerrain:
		return FString::Printf(TEXT("SM_NearTerrain_%s_%s"), *AxisStr(Key.X), *AxisStr(Key.Y));
	default:
		return TEXT("SM_VenueUnknown");
	}
}

bool EnsureNaniteUsageOnMaterial(const TCHAR* AssetPath)
{
	UMaterial* Mat = LoadObject<UMaterial>(nullptr, AssetPath);
	if (!Mat)
	{
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Failed to load material %s"), AssetPath);
		return false;
	}
	const bool bAlreadyUsed = Mat->GetUsageByFlag(MATUSAGE_Nanite);
	Mat->SetMaterialUsage(MATUSAGE_Nanite);
	const bool bChanged = !bAlreadyUsed;
	if (bChanged)
	{
		Mat->PreEditChange(nullptr);
		Mat->PostEditChange();
	}
	UPackage* Pkg = Mat->GetOutermost();
	Pkg->MarkPackageDirty();
	const FString Filename = FPackageName::LongPackageNameToFilename(Pkg->GetName(), FPackageName::GetAssetPackageExtension());
	FSavePackageArgs SaveArgs;
	SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
	SaveArgs.SaveFlags = SAVE_NoError;
	const bool bSaved = UPackage::SavePackage(Pkg, Mat, *Filename, SaveArgs);
	UE_LOG(LogTemp, Display, TEXT("CookSilverstoneNanite: Material %s MATUSAGE_Nanite enabled (changed=%d saved=%d)"),
		AssetPath, int32(bChanged), int32(bSaved));
	return bSaved;
}

bool CookBucketToStaticMesh(const FCookTileBucket& Bucket, const FString& DestRoot,
                            UMaterialInterface* MatOpaque, UMaterialInterface* MatWire,
                            UMaterialInterface* MatGlass, UMaterialInterface* MatVerge,
                            FVector& OutOrigin, int32& OutTris)
{
	OutOrigin = FVector::ZeroVector;
	OutTris = 0;

	// Compute tight world bounds across all triangles in this bucket so we can
	// recenter local vertices at (0,0,0) for optimal Nanite quantization and
	// tight Lumen Surface Cache / Mesh Distance Field bounds.
	FBox WorldBounds(ForceInit);
	TArray<int32> SortedLayerKeys;
	Bucket.LayerTriIndices.GetKeys(SortedLayerKeys);
	SortedLayerKeys.Sort();

	int32 TotalTrisRaw = 0;
	for (int32 Key : SortedLayerKeys)
	{
		const FCookLayerData* Src = Bucket.LayerSources[Key];
		const TArray<int32>& Tris = Bucket.LayerTriIndices[Key];
		TotalTrisRaw += Tris.Num() / 3;
		for (int32 VIdx : Tris)
		{
			WorldBounds += FVector(Src->Verts[VIdx].Pos);
		}
	}
	if (!WorldBounds.IsValid || TotalTrisRaw == 0)
	{
		return false;
	}

	OutOrigin = WorldBounds.GetCenter();
	const FVector3f Origin3f(OutOrigin);

	const FString PackageName = DestRoot / Bucket.AssetName;
	UPackage* Package = CreatePackage(*PackageName);
	Package->FullyLoad();

	// Replace any existing object in this package cleanly.
	if (UObject* Existing = StaticFindObjectFast(UStaticMesh::StaticClass(), Package, *Bucket.AssetName))
	{
		Existing->ClearFlags(RF_Public | RF_Standalone);
		Existing->Rename(nullptr, GetTransientPackage(), REN_DontCreateRedirectors | REN_NonTransactional);
	}

	UStaticMesh* StaticMesh = NewObject<UStaticMesh>(Package, *Bucket.AssetName, RF_Public | RF_Standalone);
	StaticMesh->InitResources();
	StaticMesh->SetNumSourceModels(1);

	const bool bIsWire = (Bucket.Category == ECookCategory::StructWire);
	const bool bIsOpaqueStruct = (Bucket.Category == ECookCategory::StructOpaque);
	const bool bIsNearTerrain = (Bucket.Category == ECookCategory::NearTerrain);

	FStaticMeshSourceModel& SrcModel = StaticMesh->GetSourceModel(0);
	SrcModel.BuildSettings.bRecomputeNormals = false;
	SrcModel.BuildSettings.bRecomputeTangents = false;
	SrcModel.BuildSettings.bUseMikkTSpace = false;
	SrcModel.BuildSettings.bRemoveDegenerates = true;
	SrcModel.BuildSettings.bBuildReversedIndexBuffer = false;
	SrcModel.BuildSettings.bGenerateLightmapUVs = false;
	SrcModel.BuildSettings.bUseFullPrecisionUVs = true;
	SrcModel.BuildSettings.bGenerateDistanceFieldAsIfTwoSided = !bIsWire && !bIsNearTerrain;
	SrcModel.BuildSettings.DistanceFieldResolutionScale = (bIsWire || bIsNearTerrain) ? 0.0f : 1.0f;
	SrcModel.BuildSettings.MaxLumenMeshCards = bIsOpaqueStruct ? 24 : ((bIsWire || bIsNearTerrain) ? 0 : 12);

	FMeshNaniteSettings Nanite = StaticMesh->GetNaniteSettings();
	Nanite.bEnabled = true;
	Nanite.PositionPrecision = MIN_int32; // Auto precision (sub-mm within +-200..300m local bounds)
	Nanite.FallbackTarget = ENaniteFallbackTarget::Auto;
	Nanite.FallbackRelativeError = 1.0f;
	Nanite.ShapePreservation = bIsWire ? ENaniteShapePreservation::PreserveArea : ENaniteShapePreservation::None;
	StaticMesh->SetNaniteSettings(Nanite);

	StaticMesh->bGenerateMeshDistanceField = !bIsWire && !bIsNearTerrain;
	StaticMesh->bSupportRayTracing = !bIsNearTerrain;
	StaticMesh->SetLightingGuid();

	FMeshDescription* MD = StaticMesh->CreateMeshDescription(0);
	FStaticMeshAttributes Attrs(*MD);
	Attrs.Register();

	TVertexAttributesRef<FVector3f> VertexPositions = Attrs.GetVertexPositions();
	TVertexInstanceAttributesRef<FVector3f> Normals = Attrs.GetVertexInstanceNormals();
	TVertexInstanceAttributesRef<FVector3f> Tangents = Attrs.GetVertexInstanceTangents();
	TVertexInstanceAttributesRef<float> BinormalSigns = Attrs.GetVertexInstanceBinormalSigns();
	TVertexInstanceAttributesRef<FVector4f> Colors = Attrs.GetVertexInstanceColors();
	TVertexInstanceAttributesRef<FVector2f> UVs = Attrs.GetVertexInstanceUVs();
	UVs.SetNumChannels(2);
	TPolygonGroupAttributesRef<FName> PolyGroupMatNames = Attrs.GetPolygonGroupMaterialSlotNames();

	TArray<FStaticMaterial>& StaticMaterials = StaticMesh->GetStaticMaterials();
	StaticMaterials.Reset();

	int32 BuiltTris = 0;
	int32 SlotIndex = 0;

	for (int32 Key : SortedLayerKeys)
	{
		const FCookLayerData* Src = Bucket.LayerSources[Key];
		const TArray<int32>& Tris = Bucket.LayerTriIndices[Key];
		if (Tris.Num() < 3) continue;

		const FName SlotName = (Bucket.Category == ECookCategory::Glass)
			? FName(TEXT("Glass"))
			: (bIsNearTerrain ? FName(TEXT("Verge")) : FName(*FString::Printf(TEXT("L%d"), Key)));
		UMaterialInterface* DefaultMat = (Bucket.Category == ECookCategory::Glass)
			? MatGlass
			: (bIsNearTerrain ? MatVerge : (Src->bWire ? MatWire : MatOpaque));

		const FPolygonGroupID PolyGroupID = MD->CreatePolygonGroup();
		PolyGroupMatNames[PolyGroupID] = SlotName;
		StaticMaterials.Add(FStaticMaterial(DefaultMat, SlotName, SlotName));

		FMeshSectionInfo SecInfo(SlotIndex);
		SecInfo.bCastShadow = !bIsNearTerrain;
		SecInfo.bEnableCollision = false;
		StaticMesh->GetSectionInfoMap().Set(0, SlotIndex, SecInfo);
		++SlotIndex;

		// Deduplicate source vertices within this layer slot to keep Nanite clusters compact.
		TMap<int32, FVertexID> VertRemap;
		TMap<int32, FVertexInstanceID> InstRemap;
		VertRemap.Reserve(Tris.Num() / 2);
		InstRemap.Reserve(Tris.Num() / 2);

		auto GetOrAddVertexInstance = [&](int32 SrcIdx) -> FVertexInstanceID
		{
			if (const FVertexInstanceID* Found = InstRemap.Find(SrcIdx))
			{
				return *Found;
			}
			const FCookVertex& V = Src->Verts[SrcIdx];
			const FVertexID VID = MD->CreateVertex();
			VertexPositions[VID] = V.Pos - Origin3f;
			VertRemap.Add(SrcIdx, VID);

			const FVertexInstanceID VIID = MD->CreateVertexInstance(VID);
			Normals[VIID] = V.Normal;
			Tangents[VIID] = V.Tangent;
			BinormalSigns[VIID] = 1.0f;
			UVs.Set(VIID, 0, V.UV);
			UVs.Set(VIID, 1, V.UV1);
			// StaticMeshBuilder encodes VertexInstanceColors via FLinearColor::ToFColor(true) (sRGB).
			// FLinearColor(FColor) applies the exact inverse (sRGB -> Linear) so the cooked
			// GPU FColorVertexBuffer / Nanite vertex colors match ProceduralMesh's Tint.ToFColor(false)
			// bit-for-bit.
			Colors[VIID] = FVector4f(FLinearColor(V.Color));
			InstRemap.Add(SrcIdx, VIID);
			return VIID;
		};

		for (int32 T = 0; T + 2 < Tris.Num(); T += 3)
		{
			const int32 I0 = Tris[T];
			const int32 I1 = Tris[T + 1];
			const int32 I2 = Tris[T + 2];
			if (I0 == I1 || I1 == I2 || I0 == I2) continue;

			const FVector3f& P0 = Src->Verts[I0].Pos;
			const FVector3f& P1 = Src->Verts[I1].Pos;
			const FVector3f& P2 = Src->Verts[I2].Pos;
			if (((P1 - P0) ^ (P2 - P0)).SizeSquared() < 1e-4f) continue;

			const FVertexInstanceID VI0 = GetOrAddVertexInstance(I0);
			const FVertexInstanceID VI1 = GetOrAddVertexInstance(I1);
			const FVertexInstanceID VI2 = GetOrAddVertexInstance(I2);
			// Guard against identical vertex IDs on coincident endpoints.
			if (VI0 == VI1 || VI1 == VI2 || VI0 == VI2) continue;

			MD->CreateTriangle(PolyGroupID, TArrayView<const FVertexInstanceID>({VI0, VI1, VI2}));
			++BuiltTris;
		}
	}

	if (BuiltTris == 0)
	{
		return false;
	}

	StaticMesh->GetOriginalSectionInfoMap().CopyFrom(StaticMesh->GetSectionInfoMap());
	StaticMesh->CommitMeshDescription(0);

	// Ensure zero auto-generated physics collision data on purely visual Nanite assets.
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
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: %s built WITHOUT valid Nanite data!"), *Bucket.AssetName);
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
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Failed to save %s"), *Filename);
		return false;
	}

	OutTris = BuiltTris;
	const FVector Size = WorldBounds.GetSize();
	UE_LOG(LogTemp, Display,
		TEXT("CookSilverstoneNanite: Saved %-24s cat=%-12s slots=%2d tris=%7d size=(%.0f,%.0f,%.0f)cm nanite=%d df=%d cards=%d"),
		*Bucket.AssetName, CategoryTag(Bucket.Category), StaticMaterials.Num(), BuiltTris,
		Size.X, Size.Y, Size.Z, int32(StaticMesh->HasValidNaniteData()),
		int32(StaticMesh->bGenerateMeshDistanceField), SrcModel.BuildSettings.MaxLumenMeshCards);
	return true;
}
} // namespace

UCookSilverstoneNaniteCommandlet::UCookSilverstoneNaniteCommandlet()
{
	IsClient = false;
	IsEditor = true;
	IsServer = false;
	LogToConsole = true;
}

int32 UCookSilverstoneNaniteCommandlet::Main(const FString& Params)
{
	UE_LOG(LogTemp, Display, TEXT("CookSilverstoneNanite: Starting offline Nanite cook from Content/Silverstone/Venue.bin"));

	// 1. Ensure shared venue/glass/verge master materials have MATUSAGE_Nanite enabled & saved.
	if (!EnsureNaniteUsageOnMaterial(TEXT("/Game/Track/Silverstone/M_Venue.M_Venue")) ||
		!EnsureNaniteUsageOnMaterial(TEXT("/Game/Track/Silverstone/M_Wire.M_Wire")) ||
		!EnsureNaniteUsageOnMaterial(TEXT("/Game/Surface/M_Car.M_Car")) ||
		!EnsureNaniteUsageOnMaterial(TEXT("/Game/Track/M_Verge.M_Verge")))
	{
		return 1;
	}

	UMaterialInterface* MatOpaque = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Silverstone/M_Venue.M_Venue"));
	UMaterialInterface* MatWire   = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"));
	UMaterialInterface* MatGlass  = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Car.M_Car"));
	UMaterialInterface* MatVerge  = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_Verge.M_Verge"));
	if (!MatOpaque || !MatWire || !MatGlass || !MatVerge)
	{
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Missing master material(s)"));
		return 1;
	}

	// 2. Read Venue.bin with the exact same layout as CircuitVenue.cpp and shift
	//    every vertex by Silverstone's single-source-of-truth 3D elevation + road camber.
	const TourCircuit::FLayout Course;
	const TourCircuit::FElevationSampler& Elev = TourCircuit::GetSilverstoneElevation();
	TourCircuit::FVenueGroundMask GroundMask;
	GroundMask.Initialize();

	TArray<uint8> Data;
	const FString VenuePath = FPaths::ProjectContentDir() / TEXT("Silverstone/Venue.bin");
	if (!FFileHelper::LoadFileToArray(Data, *VenuePath))
	{
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Cannot read %s"), *VenuePath);
		return 1;
	}

	FMemoryReader Input(Data);
	int32 Version = 0, Count = 0;
	Input << Version << Count;
	if (Version != 2025 || Count < 41 || Count > 128)
	{
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Unexpected Venue.bin header version=%d count=%d"), Version, Count);
		return 1;
	}

	TArray<FCookLayerData> ParsedLayers;
	ParsedLayers.Reserve(Count);

	for (int32 Layer = 0; Layer < Count; ++Layer)
	{
		int32 Id = 0, N = 0, M = 0, Style = 0;
		Input << Id << N << M << Style;
		if (N <= 0 || N > 500000 || M <= 0 || M > 1000000 || M % 3 ||
			Style < 0 || Style >= 14 ||
			Input.TotalSize() - Input.Tell() < 23LL * N + 4LL * M)
		{
			UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Corrupt layer %d (id=%d)"), Layer, Id);
			return 1;
		}

		const bool bGlass = (Id == 21 || Id == 25 || Id == 26 || Id == 29 || Id == 37);
		const TourTrackCollision::EVenueLayerRole Role = TourTrackCollision::ClassifyVenueLayer(Id);

		FCookLayerData& LD = ParsedLayers.AddDefaulted_GetRef();
		LD.LayerId = Id;
		LD.Style = Style;
		LD.bWire = IsWireStyle(Style);
		LD.bGlass = bGlass;
		LD.Verts.SetNumUninitialized(N);

		const FLinearColor Tint = bGlass ? TourCircuit::Glass : VenueLayerTint(Id);
		const FColor ByteColor = Tint.ToFColor(false);

		TourCircuit::FBatch MaskBatch;
		if (!bGlass) MaskBatch.Points.Reserve(N);

		for (int32 I = 0; I < N; ++I)
		{
			float V[5];
			Input.Serialize(V, sizeof(V));
			const float ShiftedZ = float(double(V[2]) + Elev.GroundElevationCm(V[0], V[1]));
			LD.Verts[I].Pos = FVector3f(V[0], V[1], ShiftedZ);
			LD.Verts[I].UV = (Id == 55) ? FVector2f(V[0] / 1200.f, V[1] / 1200.f) : FVector2f(V[3], V[4]);
			LD.Verts[I].UV1 = FVector2f(V[2], 0.0f);
			LD.Verts[I].Color = ByteColor;
			if (!bGlass) MaskBatch.Points.Emplace(V[0], V[1], ShiftedZ); // Matches CircuitVenue.cpp shifted Z for GroundMask
		}
		for (int32 I = 0; I < N; ++I)
		{
			int8 V[3];
			Input.Serialize(V, sizeof(V));
			const FVector3f Normal = FVector3f(V[0], V[1], V[2]).GetSafeNormal();
			const FVector3f Axis = FMath::Abs(Normal.Z) > 0.9f ? FVector3f::RightVector : FVector3f::UpVector;
			LD.Verts[I].Normal = Normal;
			LD.Verts[I].Tangent = (Axis ^ Normal).GetSafeNormal();
		}
		LD.Indices.SetNumUninitialized(M);
		Input.Serialize(LD.Indices.GetData(), M * sizeof(int32));
		for (int32 I = 0; I < M; ++I)
		{
			if (uint32(LD.Indices[I]) >= uint32(N))
			{
				UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Out-of-range index in layer %d"), Id);
				return 1;
			}
		}
		if (!bGlass)
		{
			MaskBatch.Indices = LD.Indices;
			GroundMask.MarkVenueLayer(Id, MaskBatch);
		}

		// Skip layers that stay procedural (ground surfaces on LandscapeMesh + dynamic knockable boards),
		// AND retire legacy blocky toy vehicle layers (L11 TV_Stuff trucks, L12 tractor cranes, L43 Sprinter vans)
		// replaced in Wave 2B by curated Sketchfab CC-BY Nanite recovery cranes, flatbeds & FIA medical vans!
		if (Role == TourTrackCollision::EVenueLayerRole::Ground ||
			Role == TourTrackCollision::EVenueLayerRole::KnockableBoard ||
			Id == 11 || Id == 12 || Id == 43)
		{
			ParsedLayers.Pop(EAllowShrinking::No);
		}
	}

	// Finalize exact bit-identical GroundMask (Venue + Road + InfieldPaving + InfieldArchitecture)
	// before generating the P2.1 2.5 m Near-Field Nanite Terrain mesh.
	GroundMask.MarkRoad(Course);
	TourCircuit::MarkSilverstoneSceneryInGroundMask(Course, GroundMask);
	GroundMask.Finalize();

	// 3. Spatially partition each category into tight tiles:
	//    - StructOpaque: 400m tiles (crisp Lumen Surface Cache cards + tight SDFs on Wing/Hilton/stands)
	//    - StructWire, Guardrail, TyreWall: 600m tiles
	//    - Glass: single dedicated asset SM_VenueGlass (dedicated Glass slot for GlassMullions MID)
	constexpr double OpaqueStructTileCm = 40000.0;
	constexpr double WideTileCm = 60000.0;

	TMap<FString, FCookTileBucket> Buckets;

	for (const FCookLayerData& LD : ParsedLayers)
	{
		const TourTrackCollision::EVenueLayerRole Role = TourTrackCollision::ClassifyVenueLayer(LD.LayerId);
		ECookCategory Cat = ECookCategory::StructOpaque;
		double TileSize = OpaqueStructTileCm;

		if (LD.bGlass)
		{
			Cat = ECookCategory::Glass;
			TileSize = 0.0;
		}
		else if (Role == TourTrackCollision::EVenueLayerRole::HardWall)
		{
			Cat = ECookCategory::Guardrail;
			TileSize = WideTileCm;
		}
		else if (Role == TourTrackCollision::EVenueLayerRole::TyreWall)
		{
			Cat = ECookCategory::TyreWall;
			TileSize = WideTileCm;
		}
		else if (LD.bWire)
		{
			Cat = ECookCategory::StructWire;
			TileSize = WideTileCm;
		}

		if (Cat == ECookCategory::Glass)
		{
			const FString Name = TileAssetName(Cat, FIntPoint::ZeroValue);
			FCookTileBucket& B = Buckets.FindOrAdd(Name);
			B.Category = Cat;
			B.AssetName = Name;
			// Merge all 5 glazing layers under a single unified Glass bucket & slot.
			// Store each source layer's indices in its own sub-entry, then merge below.
			B.LayerTriIndices.FindOrAdd(LD.LayerId).Append(LD.Indices);
			B.LayerSources.Add(LD.LayerId, &LD);
			continue;
		}

		for (int32 T = 0; T + 2 < LD.Indices.Num(); T += 3)
		{
			const int32 I0 = LD.Indices[T];
			const int32 I1 = LD.Indices[T + 1];
			const int32 I2 = LD.Indices[T + 2];
			const FVector3f C = (LD.Verts[I0].Pos + LD.Verts[I1].Pos + LD.Verts[I2].Pos) * (1.0f / 3.0f);
			const FIntPoint Key(FMath::FloorToInt(double(C.X) / TileSize),
			                    FMath::FloorToInt(double(C.Y) / TileSize));
			const FString Name = TileAssetName(Cat, Key);
			FCookTileBucket& B = Buckets.FindOrAdd(Name);
			B.Category = Cat;
			B.AssetName = Name;
			B.LayerSources.Add(LD.LayerId, &LD);
			B.LayerTriIndices.FindOrAdd(LD.LayerId).Append({I0, I1, I2});
		}
	}

	// Merge the 5 glazing source layers into a single contiguous FCookLayerData so
	// SM_VenueGlass has exactly ONE dedicated material slot ("Glass", slot 0).
	FCookLayerData MergedGlass;
	if (FCookTileBucket* GlassBucket = Buckets.Find(TEXT("SM_VenueGlass")))
	{
		MergedGlass.LayerId = -1;
		MergedGlass.bGlass = true;
		TArray<int32> GlassLayerIds;
		GlassBucket->LayerTriIndices.GetKeys(GlassLayerIds);
		GlassLayerIds.Sort();
		for (int32 GLid : GlassLayerIds)
		{
			const FCookLayerData* Src = GlassBucket->LayerSources[GLid];
			const int32 Base = MergedGlass.Verts.Num();
			MergedGlass.Verts.Append(Src->Verts);
			for (int32 Idx : GlassBucket->LayerTriIndices[GLid])
			{
				MergedGlass.Indices.Add(Base + Idx);
			}
		}
		GlassBucket->LayerTriIndices.Reset();
		GlassBucket->LayerSources.Reset();
		GlassBucket->LayerTriIndices.Add(-1, MergedGlass.Indices);
		GlassBucket->LayerSources.Add(-1, &MergedGlass);
	}

	// 3b. P2.1: Generate 2.4 m x 2.3 m Near-Field Nanite Terrain tiles covering every
	//     coarse cell within NearTerrainCorridorCm (135 m) of the Silverstone corridor,
	//     with watertight linear Z-stitching along outer FarTerrain boundaries.
	FCookLayerData NearTerrainData;
	NearTerrainData.LayerId = -2;
	NearTerrainData.bHasUV1 = true;
	{
		constexpr int32 NX = TourCircuit::TerrainGridNX;
		constexpr int32 NY = TourCircuit::TerrainGridNY;
		constexpr int32 Sub = 8; // 8x8 subdivision of ~19.5 m x 18.5 m cells -> 2.44 m x 2.31 m!

		TArray<double> XS, YS;
		XS.SetNumUninitialized(NX + 1);
		YS.SetNumUninitialized(NY + 1);
		for (int32 Ix = 0; Ix <= NX; ++Ix)
			XS[Ix] = TourCircuit::TerrainStretchCoord(2. * Ix / NX - 1.,
				TourCircuit::SilverstoneTerrainCenterXCm,
				TourCircuit::SilverstoneTerrainInnerHalfXCm,
				TourCircuit::SilverstoneTerrainOuterHalfXCm);
		for (int32 Iy = 0; Iy <= NY; ++Iy)
			YS[Iy] = TourCircuit::TerrainStretchCoord(2. * Iy / NY - 1.,
				TourCircuit::SilverstoneTerrainCenterYCm,
				TourCircuit::SilverstoneTerrainInnerHalfYCm,
				TourCircuit::SilverstoneTerrainOuterHalfYCm);

		FBox2D CourseBounds(ForceInit);
		for (const FVector& P : Course.Line) CourseBounds += FVector2D(P.X, P.Y);
		auto InsideCourse = [&Course, &CourseBounds](double X, double Y) -> bool
		{
			if (!CourseBounds.IsInside(FVector2D(X, Y))) return false;
			bool bIn = false;
			for (int32 I = 0, J = TourCircuit::Samples - 1; I < TourCircuit::Samples; J = I++)
			{
				const FVector& A = Course.Line[I];
				const FVector& B = Course.Line[J];
				if ((A.Y > Y) != (B.Y > Y) && X < (B.X - A.X) * (Y - A.Y) / (B.Y - A.Y) + A.X) bIn = !bIn;
			}
			return bIn;
		};
		auto DistCourse = [&Course](double X, double Y) -> double
		{
			double Best = TNumericLimits<double>::Max();
			for (int32 I = 0; I < TourCircuit::Samples; I += 4)
			{
				const double DX = X - Course.Line[I].X, DY = Y - Course.Line[I].Y;
				Best = FMath::Min(Best, DX * DX + DY * DY);
			}
			return FMath::Sqrt(Best);
		};

		TArray<uint8> IsNearCell;
		IsNearCell.SetNumZeroed(NX * NY);
		int32 MinIx = NX, MaxIx = -1, MinIy = NY, MaxIy = -1;
		for (int32 Iy = 0; Iy < NY; ++Iy)
		{
			const double Cy = 0.5 * (YS[Iy] + YS[Iy + 1]);
			for (int32 Ix = 0; Ix < NX; ++Ix)
			{
				const double Cx = 0.5 * (XS[Ix] + XS[Ix + 1]);
				if (DistCourse(Cx, Cy) <= TourCircuit::NearTerrainCorridorCm)
				{
					IsNearCell[Iy * NX + Ix] = 1u;
					MinIx = FMath::Min(MinIx, Ix);
					MaxIx = FMath::Max(MaxIx, Ix);
					MinIy = FMath::Min(MinIy, Iy);
					MaxIy = FMath::Max(MaxIy, Iy);
				}
			}
		}

		// Precompute exact coarse FarTerrain corner Zs for watertight boundary stitching.
		TArray<double> CoarseZ;
		CoarseZ.SetNumZeroed((NX + 1) * (NY + 1));
		for (int32 Iy = FMath::Max(0, MinIy); Iy <= FMath::Min(NY, MaxIy + 1); ++Iy)
		{
			for (int32 Ix = FMath::Max(0, MinIx); Ix <= FMath::Min(NX, MaxIx + 1); ++Ix)
			{
				const double X = XS[Ix], Y = YS[Iy];
				const bool bIn = InsideCourse(X, Y);
				const double D = DistCourse(X, Y);
				CoarseZ[Iy * (NX + 1) + Ix] = TourCircuit::TerrainSurfaceZCm(X, Y, &GroundMask, D, bIn);
			}
		}

		// Build one shared high-res vertex lattice across [MinIx..MaxIx+1] x [MinIy..MaxIy+1]
		// so adjacent cells share vertices cleanly with exact smooth finite-difference normals.
		if (MinIx <= MaxIx && MinIy <= MaxIy)
		{
			const int32 FineNX = (MaxIx - MinIx + 1) * Sub;
			const int32 FineNY = (MaxIy - MinIy + 1) * Sub;
			const int32 FineW = FineNX + 1;
			const int32 FineH = FineNY + 1;

			TArray<double> FineX, FineY;
			FineX.SetNumUninitialized(FineW);
			FineY.SetNumUninitialized(FineH);
			for (int32 Fx = 0; Fx < FineW; ++Fx)
			{
				const int32 CIx = MinIx + FMath::Min(Fx / Sub, MaxIx - MinIx);
				const double T = double(Fx - (CIx - MinIx) * Sub) / double(Sub);
				FineX[Fx] = FMath::Lerp(XS[CIx], XS[CIx + 1], T);
			}
			for (int32 Fy = 0; Fy < FineH; ++Fy)
			{
				const int32 CIy = MinIy + FMath::Min(Fy / Sub, MaxIy - MinIy);
				const double T = double(Fy - (CIy - MinIy) * Sub) / double(Sub);
				FineY[Fy] = FMath::Lerp(YS[CIy], YS[CIy + 1], T);
			}

			// Mark which fine vertices belong to at least one active near-field cell.
			TArray<uint8> ActiveFineVert;
			ActiveFineVert.SetNumZeroed(FineW * FineH);
			for (int32 Iy = MinIy; Iy <= MaxIy; ++Iy)
			{
				for (int32 Ix = MinIx; Ix <= MaxIx; ++Ix)
				{
					if (!IsNearCell[Iy * NX + Ix]) continue;
					const int32 Fx0 = (Ix - MinIx) * Sub;
					const int32 Fy0 = (Iy - MinIy) * Sub;
					for (int32 Dy = 0; Dy <= Sub; ++Dy)
						for (int32 Dx = 0; Dx <= Sub; ++Dx)
							ActiveFineVert[(Fy0 + Dy) * FineW + (Fx0 + Dx)] = 1u;
				}
			}

			TArray<double> FineZ;
			FineZ.SetNumZeroed(FineW * FineH);
			TArray<int32> FineVertIndex;
			FineVertIndex.Init(INDEX_NONE, FineW * FineH);

			// Evaluate height on all active fine vertices (plus 1-ring for crisp normals).
			for (int32 Fy = 0; Fy < FineH; ++Fy)
			{
				for (int32 Fx = 0; Fx < FineW; ++Fx)
				{
					if (!ActiveFineVert[Fy * FineW + Fx]) continue;
					const double X = FineX[Fx], Y = FineY[Fy];
					const bool bIn = InsideCourse(X, Y);
					const double D = DistCourse(X, Y);
					FineZ[Fy * FineW + Fx] = TourCircuit::TerrainSurfaceZCm(X, Y, &GroundMask, D, bIn);
				}
			}

			// Watertight boundary stitching: along any coarse cell edge bordering an inactive
			// FarTerrain cell, linearly interpolate fine Z between the two coarse corner Zs.
			for (int32 Iy = MinIy; Iy <= MaxIy; ++Iy)
			{
				for (int32 Ix = MinIx; Ix <= MaxIx; ++Ix)
				{
					if (!IsNearCell[Iy * NX + Ix]) continue;
					const int32 Fx0 = (Ix - MinIx) * Sub;
					const int32 Fy0 = (Iy - MinIy) * Sub;
					const double Z00 = CoarseZ[Iy * (NX + 1) + Ix];
					const double Z10 = CoarseZ[Iy * (NX + 1) + (Ix + 1)];
					const double Z01 = CoarseZ[(Iy + 1) * (NX + 1) + Ix];
					const double Z11 = CoarseZ[(Iy + 1) * (NX + 1) + (Ix + 1)];

					if (Iy == 0 || !IsNearCell[(Iy - 1) * NX + Ix])
						for (int32 Dx = 0; Dx <= Sub; ++Dx)
							FineZ[Fy0 * FineW + (Fx0 + Dx)] = FMath::Lerp(Z00, Z10, double(Dx) / double(Sub));
					if (Iy + 1 >= NY || !IsNearCell[(Iy + 1) * NX + Ix])
						for (int32 Dx = 0; Dx <= Sub; ++Dx)
							FineZ[(Fy0 + Sub) * FineW + (Fx0 + Dx)] = FMath::Lerp(Z01, Z11, double(Dx) / double(Sub));
					if (Ix == 0 || !IsNearCell[Iy * NX + (Ix - 1)])
						for (int32 Dy = 0; Dy <= Sub; ++Dy)
							FineZ[(Fy0 + Dy) * FineW + Fx0] = FMath::Lerp(Z00, Z01, double(Dy) / double(Sub));
					if (Ix + 1 >= NX || !IsNearCell[Iy * NX + (Ix + 1)])
						for (int32 Dy = 0; Dy <= Sub; ++Dy)
							FineZ[(Fy0 + Dy) * FineW + (Fx0 + Sub)] = FMath::Lerp(Z10, Z11, double(Dy) / double(Sub));
				}
			}

			// Populate FCookVertex buffer with exact normals, UV0, UV1, and VertexColor matching M_Verge.
			for (int32 Fy = 0; Fy < FineH; ++Fy)
			{
				for (int32 Fx = 0; Fx < FineW; ++Fx)
				{
					const int32 K = Fy * FineW + Fx;
					if (!ActiveFineVert[K]) continue;
					const double X = FineX[Fx], Y = FineY[Fy], Z = FineZ[K];
					const int32 FxL = (Fx > 0 && ActiveFineVert[Fy * FineW + (Fx - 1)]) ? (Fx - 1) : Fx;
					const int32 FxR = (Fx + 1 < FineW && ActiveFineVert[Fy * FineW + (Fx + 1)]) ? (Fx + 1) : Fx;
					const int32 FyD = (Fy > 0 && ActiveFineVert[(Fy - 1) * FineW + Fx]) ? (Fy - 1) : Fy;
					const int32 FyU = (Fy + 1 < FineH && ActiveFineVert[(Fy + 1) * FineW + Fx]) ? (Fy + 1) : Fy;
					const double DX = FMath::Max(1.0, FineX[FxR] - FineX[FxL]);
					const double DY = FMath::Max(1.0, FineY[FyU] - FineY[FyD]);
					const double DzDx = (FxR > FxL) ? (FineZ[Fy * FineW + FxR] - FineZ[Fy * FineW + FxL]) / DX : 0.0;
					const double DzDy = (FyU > FyD) ? (FineZ[FyU * FineW + Fx] - FineZ[FyD * FineW + Fx]) / DY : 0.0;
					const FVector3f N = FVector3f(float(-DzDx), float(-DzDy), 1.0f).GetSafeNormal();
					const FVector3f T = (FVector3f::ForwardVector - N * (FVector3f::ForwardVector | N)).GetSafeNormal();

					const bool bIn = InsideCourse(X, Y);
					const double Dist = DistCourse(X, Y);
					const double H = TourCircuit::CountrysideRiseCm(X, Y, Dist, bIn);
					const double TurfMask = bIn ? 1.0 : (1.0 - FMath::SmoothStep(16000.0, 29000.0, Dist));
					const double Dirt = (H < 1.0) ? GroundMask.EdgeDirtFactor(X, Y) : 0.0;
					const double Hill = bIn ? 0.0 : FMath::SmoothStep(1800.0, 6500.0, H);
					const FVector2D XY(X, Y);
					const double Tone = 1.0 + 0.08 * FMath::PerlinNoise2D(XY / 9100.0)
					                        + 0.04 * FMath::PerlinNoise2D(XY / 2900.0 + 5.3);

					FCookVertex V;
					V.Pos = FVector3f(float(X), float(Y), float(Z));
					V.Normal = N;
					V.Tangent = T.IsNearlyZero() ? FVector3f::ForwardVector : T;
					V.UV = FVector2f(float(X * 0.01), float(Y * 0.01));
					V.UV1 = FVector2f(float(TurfMask), float(Dirt - Hill));
					V.Color = (TourCircuit::Turf * float(Tone)).ToFColor(false);
					FineVertIndex[K] = NearTerrainData.Verts.Add(V);
				}
			}

			// Partition active 2.4 m quads into 400 m spatial Nanite terrain buckets.
			for (int32 Iy = MinIy; Iy <= MaxIy; ++Iy)
			{
				for (int32 Ix = MinIx; Ix <= MaxIx; ++Ix)
				{
					if (!IsNearCell[Iy * NX + Ix]) continue;
					const int32 Fx0 = (Ix - MinIx) * Sub;
					const int32 Fy0 = (Iy - MinIy) * Sub;
					const double Cx = 0.5 * (XS[Ix] + XS[Ix + 1]);
					const double Cy = 0.5 * (YS[Iy] + YS[Iy + 1]);
					const FIntPoint TileKey(FMath::FloorToInt(Cx / OpaqueStructTileCm),
					                        FMath::FloorToInt(Cy / OpaqueStructTileCm));
					const FString Name = TileAssetName(ECookCategory::NearTerrain, TileKey);
					FCookTileBucket& B = Buckets.FindOrAdd(Name);
					B.Category = ECookCategory::NearTerrain;
					B.AssetName = Name;
					B.LayerSources.Add(-2, &NearTerrainData);
					TArray<int32>& Dest = B.LayerTriIndices.FindOrAdd(-2);
					for (int32 Dy = 0; Dy < Sub; ++Dy)
					{
						for (int32 Dx = 0; Dx < Sub; ++Dx)
						{
							const int32 A = FineVertIndex[(Fy0 + Dy) * FineW + (Fx0 + Dx)];
							const int32 Bv = FineVertIndex[(Fy0 + Dy) * FineW + (Fx0 + Dx + 1)];
							const int32 C = FineVertIndex[(Fy0 + Dy + 1) * FineW + (Fx0 + Dx + 1)];
							const int32 D = FineVertIndex[(Fy0 + Dy + 1) * FineW + (Fx0 + Dx)];
							if (A != INDEX_NONE && Bv != INDEX_NONE && C != INDEX_NONE && D != INDEX_NONE)
							{
								Dest.Append({A, C, Bv, A, D, C});
							}
						}
					}
				}
			}
			UE_LOG(LogTemp, Display, TEXT("CookSilverstoneNanite: Built NearTerrain 2.4m mesh verts=%d"),
				NearTerrainData.Verts.Num());
		}
	}

	// 4. Clean stale .uasset files in Content/Track/Silverstone/Nanite before saving.
	const FString DestRoot = TEXT("/Game/Track/Silverstone/Nanite");
	const FString DestDiskDir = FPaths::ProjectContentDir() / TEXT("Track/Silverstone/Nanite");
	IFileManager::Get().MakeDirectory(*DestDiskDir, true);
	TArray<FString> ExistingFiles;
	IFileManager::Get().FindFiles(ExistingFiles, *(DestDiskDir / TEXT("*.uasset")), true, false);
	for (const FString& File : ExistingFiles)
	{
		if (!Buckets.Contains(FPaths::GetBaseFilename(File)))
		{
			IFileManager::Get().Delete(*(DestDiskDir / File));
		}
	}

	// 5. Cook every tile bucket to a Nanite UStaticMesh and write deterministic manifest.
	TArray<FString> SortedNames;
	Buckets.GetKeys(SortedNames);
	SortedNames.Sort();

	FString Manifest;
	Manifest += TEXT("# Auto-generated by CookSilverstoneNaniteCommandlet from Content/Silverstone/Venue.bin\n");
	Manifest += TEXT("# Format: Category AssetName OriginX OriginY OriginZ Tris\n");
	Manifest += TEXT("VERSION 1\n");

	int32 TotalAssets = 0;
	int32 TotalTris = 0;
	for (const FString& Name : SortedNames)
	{
		FVector Origin = FVector::ZeroVector;
		int32 Tris = 0;
		if (!CookBucketToStaticMesh(Buckets[Name], DestRoot, MatOpaque, MatWire, MatGlass, MatVerge, Origin, Tris))
		{
			UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Failed cooking %s"), *Name);
			return 1;
		}
		Manifest += FString::Printf(TEXT("%s %s %.6f %.6f %.6f %d\n"),
			CategoryTag(Buckets[Name].Category), *Name, Origin.X, Origin.Y, Origin.Z, Tris);
		++TotalAssets;
		TotalTris += Tris;
	}

	const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Silverstone/VenueNanite.manifest");
	if (!FFileHelper::SaveStringToFile(Manifest, *ManifestPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		UE_LOG(LogTemp, Error, TEXT("CookSilverstoneNanite: Failed writing %s"), *ManifestPath);
		return 1;
	}

	UE_LOG(LogTemp, Display, TEXT("CookSilverstoneNanite: SUCCESS assets=%d totalTris=%d manifest=%s"),
		TotalAssets, TotalTris, *ManifestPath);
	return 0;
}
#else
UCookSilverstoneNaniteCommandlet::UCookSilverstoneNaniteCommandlet() {}
int32 UCookSilverstoneNaniteCommandlet::Main(const FString&) { return 0; }
#endif
