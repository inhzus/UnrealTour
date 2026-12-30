#include "CircuitScenery.h"
#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "CircuitVerge.h"
#include "TourTrackCache.h"
#include "TourTrackSceneryCommon.h"
#include "TourTrackWetness.h"
#include "Async/Async.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/MemoryReader.h"

namespace
{
struct FVenueStyle
{
    float Roughness, Metallic, Specular, Emissive;
    float NormalStrength, GroundAO, SatScale;
    bool bWire;
};

// Indexed by the style integer stored for every layer in Venue.bin
// (Tools/Track/BuildSilverstoneVenue.py STYLE).
constexpr FVenueStyle Styles[]={
    {.76f, .00f, .46f, .00f, .16f, .24f, .86f, false}, // 0  printed/painted props & stands (tame neon blue)
    {.42f, .72f, .62f, .00f, .14f, .22f, .95f, false}, // 1  galvanised steel
    {.92f, .00f, .24f, .00f, .30f, .32f, .95f, false}, // 2  tyre rubber
    {.84f, .00f, .40f, .00f, .32f, .34f, .92f, false}, // 3  concrete and painted barriers
    {.94f, .00f, .18f, .00f, .52f, .00f, .92f, false}, // 4  gravel and sand (raked micro-relief)
    {.78f, .00f, .44f, .00f, .28f, .00f, .96f, false}, // 5  asphalt runoff and pit lane
    {.66f, .00f, .46f, .00f, .22f, .00f, .92f, false}, // 6  painted kerbs
    {.55f, .25f, .55f, .00f, .00f, .12f, .95f, true},  // 7  wire catch fence (masked)
    {.76f, .00f, .48f, .00f, .00f, .18f, .90f, true},  // 8  masked structures
    {.05f, .14f, .68f, .00f, .00f, .00f, 1.0f, false}, // 9  glazing (Surface glass material)
    {.82f, .00f, .35f, .02f, .10f, .14f, .90f, false}, // 10 cloth flags and tents
    {.88f, .00f, .25f, .10f, .00f, .10f, .92f, true},  // 11 foliage (masked)
    {.88f, .00f, .32f, .00f, .00f, .00f, 1.0f, true},  // 12 rubber skid marks (masked)
    {.70f, .00f, .45f, .00f, .00f, .14f, .92f, true},  // 13 masked printed signage
};

FLinearColor LayerTint(int32 Id)
{
    return TourCircuit::EvalSilverstoneVenueLayerTint(Id);
}

enum class EVenueNaniteCat : uint8
{
    StructOpaque,
    StructWire,
    Guardrail,
    TyreWall,
    Glass,
    NearTerrain
};

struct FVenueNaniteEntry
{
    EVenueNaniteCat Category = EVenueNaniteCat::StructOpaque;
    FString AssetName;
    FVector Origin = FVector::ZeroVector;
    int32 Tris = 0;
    UStaticMesh* Mesh = nullptr;
};

bool LoadVenueNaniteManifest(TArray<FVenueNaniteEntry>& OutEntries,
                             bool& bOutHasStructures, bool& bOutHasGuardrails,
                             bool& bOutHasTyreWalls, bool& bOutHasGlass,
                             bool& bOutHasNearTerrain)
{
    OutEntries.Reset();
    bOutHasStructures = bOutHasGuardrails = bOutHasTyreWalls = bOutHasGlass = bOutHasNearTerrain = false;

    FString Text;
    const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Silverstone/VenueNanite.manifest");
    if (!FFileHelper::LoadFileToString(Text, *ManifestPath))
    {
        return false;
    }

    int32 StructOpaqueCount = 0, StructWireCount = 0, GuardrailCount = 0, TyreWallCount = 0, GlassCount = 0, NearTerrainCount = 0;
    bool bStructFailed = false, bGuardrailFailed = false, bTyreFailed = false, bGlassFailed = false, bNearTerrainFailed = false;
    bool bVersionOk = false;

    TArray<FString> Lines;
    Text.ParseIntoArrayLines(Lines, true);
    for (const FString& RawLine : Lines)
    {
        const FString Line = RawLine.TrimStartAndEnd();
        if (Line.IsEmpty() || Line.StartsWith(TEXT("#"))) continue;
        if (Line == TEXT("VERSION 1"))
        {
            bVersionOk = true;
            continue;
        }
        TArray<FString> Tokens;
        Line.ParseIntoArrayWS(Tokens);
        if (Tokens.Num() < 6) continue;

        FVenueNaniteEntry Entry;
        if (Tokens[0] == TEXT("StructOpaque")) Entry.Category = EVenueNaniteCat::StructOpaque;
        else if (Tokens[0] == TEXT("StructWire")) Entry.Category = EVenueNaniteCat::StructWire;
        else if (Tokens[0] == TEXT("Guardrail")) Entry.Category = EVenueNaniteCat::Guardrail;
        else if (Tokens[0] == TEXT("TyreWall")) Entry.Category = EVenueNaniteCat::TyreWall;
        else if (Tokens[0] == TEXT("Glass")) Entry.Category = EVenueNaniteCat::Glass;
        else if (Tokens[0] == TEXT("NearTerrain")) Entry.Category = EVenueNaniteCat::NearTerrain;
        else continue;

        Entry.AssetName = Tokens[1];
        Entry.Origin = FVector(FCString::Atod(*Tokens[2]), FCString::Atod(*Tokens[3]), FCString::Atod(*Tokens[4]));
        Entry.Tris = FCString::Atoi(*Tokens[5]);

        const FString AssetPath = FString::Printf(TEXT("/Game/Track/Silverstone/Nanite/%s.%s"),
            *Entry.AssetName, *Entry.AssetName);
        Entry.Mesh = LoadObject<UStaticMesh>(nullptr, *AssetPath);
        if (!Entry.Mesh)
        {
            UE_LOG(LogTemp, Warning, TEXT("TOUR Nanite venue asset missing: %s"), *AssetPath);
            if (Entry.Category == EVenueNaniteCat::StructOpaque || Entry.Category == EVenueNaniteCat::StructWire)
                bStructFailed = true;
            else if (Entry.Category == EVenueNaniteCat::Guardrail) bGuardrailFailed = true;
            else if (Entry.Category == EVenueNaniteCat::TyreWall) bTyreFailed = true;
            else if (Entry.Category == EVenueNaniteCat::Glass) bGlassFailed = true;
            else if (Entry.Category == EVenueNaniteCat::NearTerrain) bNearTerrainFailed = true;
            continue;
        }

        switch (Entry.Category)
        {
        case EVenueNaniteCat::StructOpaque: ++StructOpaqueCount; break;
        case EVenueNaniteCat::StructWire:   ++StructWireCount; break;
        case EVenueNaniteCat::Guardrail:    ++GuardrailCount; break;
        case EVenueNaniteCat::TyreWall:     ++TyreWallCount; break;
        case EVenueNaniteCat::Glass:        ++GlassCount; break;
        case EVenueNaniteCat::NearTerrain:  ++NearTerrainCount; break;
        }
        OutEntries.Add(MoveTemp(Entry));
    }

    if (!bVersionOk) return false;
    bOutHasStructures = !bStructFailed && StructOpaqueCount > 0 && StructWireCount > 0;
    bOutHasGuardrails = !bGuardrailFailed && GuardrailCount > 0;
    bOutHasTyreWalls  = !bTyreFailed && TyreWallCount > 0;
    bOutHasGlass      = !bGlassFailed && GlassCount > 0;
    bOutHasNearTerrain = !bNearTerrainFailed && NearTerrainCount > 0;
    return bOutHasStructures || bOutHasGuardrails || bOutHasTyreWalls || bOutHasGlass || bOutHasNearTerrain;
}
}

namespace TourCircuit
{
bool LoadVenue(UProceduralMeshComponent* Scene,UProceduralMeshComponent* Walls,
               FBatch& GlassBatch, TArray<FVector>& TreeSites, TArray<int32>* GroundSections,
               UProceduralMeshComponent* Structures, const FVenueCollisionSink* CollisionSink,
               FVenueGroundMask* GroundMask, FVenueNaniteResult* NaniteResult,
               const FTourCircuitSurvey* Survey)
{
    if (NaniteResult) *NaniteResult = FVenueNaniteResult{};

    auto* Opaque=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_Venue.M_Venue"));
    auto* Wire=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"));
    if (!Opaque || !Wire) return false;
    auto* RunoffMat=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_SilverstoneRunoff.M_SilverstoneRunoff"));
    auto* GravelMat=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_SilverstoneGravel.M_SilverstoneGravel"));
    auto* HiltonFacadeMat=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/ArchKit/Materials/MI_Silverstone_HiltonFacade.MI_Silverstone_HiltonFacade"));
    auto* SteelNorm=LoadObject<UTexture2D>(nullptr,TEXT("/Game/Track/PBR/T_PBR_GalvanizedSteel_Normal.T_PBR_GalvanizedSteel_Normal"));
    auto* SteelORM=LoadObject<UTexture2D>(nullptr,TEXT("/Game/Track/PBR/T_PBR_GalvanizedSteel_ORM.T_PBR_GalvanizedSteel_ORM"));
    auto* RubberNorm=LoadObject<UTexture2D>(nullptr,TEXT("/Game/Track/PBR/T_PBR_RubberTread_Normal.T_PBR_RubberTread_Normal"));
    auto* RubberORM=LoadObject<UTexture2D>(nullptr,TEXT("/Game/Track/PBR/T_PBR_RubberTread_ORM.T_PBR_RubberTread_ORM"));

    // Load offline-cooked Nanite StaticMesh assets when spawning the visual track.
    // Every category loaded via Nanite skips procedural visual publishing so zero
    // duplicate geometry is ever uploaded to the GPU.
    TArray<FVenueNaniteEntry> NaniteEntries;
    bool bUseNaniteStructures = false;
    bool bUseNaniteGuardrails = false;
    bool bUseNaniteTyreWalls  = false;
    bool bUseNaniteGlass      = false;
    bool bUseNaniteNearTerrain = false;
    if (Structures)
    {
        LoadVenueNaniteManifest(NaniteEntries, bUseNaniteStructures, bUseNaniteGuardrails,
                                bUseNaniteTyreWalls, bUseNaniteGlass, bUseNaniteNearTerrain);
    }
    const FElevationSampler& Elev = GetSilverstoneElevation();

    // Shared layer MID builder (single hook point for M_Venue/M_Wire/Runoff/Gravel
    // parameters including NormalStrength / GroundAO / SatScale / DetailKind).
    auto CreateLayerMat = [&](int32 Id, int32 Style, UTexture2D* Texture, UObject* Outer) -> UMaterialInstanceDynamic*
    {
        // Track 1.0 Wave 2: Fix Silverstone L23 Hilton Garden Inn dead-black UV=0 wall faces!
        // 53.3% of L23 surface area in Venue.bin has degenerate constant UV; routing L23 to
        // world-space biplanar MI_Silverstone_HiltonFacade eliminates every dead-black wall.
        if (Id == 23 && HiltonFacadeMat)
        {
            return UMaterialInstanceDynamic::Create(HiltonFacadeMat, Outer);
        }
        const bool bMask = Styles[Style].bWire;
        UMaterialInterface* Base = bMask ? Wire : Opaque;
        bool bReceivesGroundMask = false;
        if (!bMask)
        {
            if ((Id == 32 || Id == 59) && GravelMat)
            {
                Base = GravelMat;
                bReceivesGroundMask = true;
            }
            else if ((Id == 44 || Id == 52 || Id == 55 || Id == 56) && RunoffMat)
            {
                Base = RunoffMat;
                bReceivesGroundMask = true;
            }
        }
        auto* Mat = UMaterialInstanceDynamic::Create(Base, Outer);
        Mat->SetTextureParameterValue(TEXT("Artwork"), Texture);
        Mat->SetScalarParameterValue(TEXT("Roughness"), Styles[Style].Roughness);
        Mat->SetScalarParameterValue(TEXT("Metallic"), Styles[Style].Metallic);
        Mat->SetScalarParameterValue(TEXT("Specular"), Styles[Style].Specular);
        Mat->SetScalarParameterValue(TEXT("Emissive"), Styles[Style].Emissive);
        Mat->SetScalarParameterValue(TEXT("NormalStrength"), Styles[Style].NormalStrength);
        Mat->SetScalarParameterValue(TEXT("GroundAO"), Styles[Style].GroundAO);
        Mat->SetScalarParameterValue(TEXT("SatScale"), Styles[Style].SatScale);
        if (Base == Opaque)
        {
            // P0.4 style-aware world-space biplanar 2K detail overlay bound per-MID
            // (single DetailNormal + DetailORM pair per pixel -> 50% lower Nanite texture bandwidth!).
            if (Style == 1 && SteelNorm && SteelORM)
            {
                Mat->SetTextureParameterValue(TEXT("DetailNormal"), SteelNorm);
                Mat->SetTextureParameterValue(TEXT("DetailORM"), SteelORM);
                Mat->SetScalarParameterValue(TEXT("DetailTileM"), 1.40f);
                Mat->SetScalarParameterValue(TEXT("DetailRoughBase"), 0.44f);
            }
            else if (Style == 2 && RubberNorm && RubberORM)
            {
                Mat->SetTextureParameterValue(TEXT("DetailNormal"), RubberNorm);
                Mat->SetTextureParameterValue(TEXT("DetailORM"), RubberORM);
                Mat->SetScalarParameterValue(TEXT("DetailTileM"), 0.85f);
                Mat->SetScalarParameterValue(TEXT("DetailRoughBase"), 0.90f);
            }
            else
            {
                Mat->SetScalarParameterValue(TEXT("DetailTileM"), 2.60f);
                Mat->SetScalarParameterValue(TEXT("DetailRoughBase"), 0.80f);
            }
        }
        else if (Base == RunoffMat)
        {
            // L55 raw asphalt runoff drops the 128x512 blurred fan texture for pure 2K world-aligned PBR;
            // L44/L52/L56 keep Silverstone painted markings/pit stripes layered over 2K asphalt PBR.
            Mat->SetScalarParameterValue(TEXT("UseArtwork"), (Id == 55) ? 0.0f : 1.0f);
        }
        if (bReceivesGroundMask && NaniteResult)
        {
            NaniteResult->GroundMaskMIDs.Add(Mat);
        }
        return Mat;
    };

    TMap<int32, UMaterialInstanceDynamic*> NaniteLayerMaterials;
    int32 Solid=0,HardSolid=0,TyreSolid=0,Decor=8;
    FBatch StructureCollision;
    int32 StructureCollisionTris=0, KnockableBoards=0;

    // Defer Chaos collision cooks on Armco (4 sections) and TyreBarriers (2 sections) so
    // each component cooks ONCE instead of quadratically (1+2+3+4 = 10x / 1+2 = 3x).
    TArray<int32> HardWallSections;
    TArray<int32> TyreWallSections;
    FBatch LastHardWallBatch, LastTyreWallBatch;
    int32 LastHardWallSection = INDEX_NONE, LastTyreWallSection = INDEX_NONE;
    auto QueueWallPublish = [&](UProceduralMeshComponent* TargetMesh, bool bIsTyre, int32 SecIdx, FBatch&& WallBatch)
    {
        if (!TargetMesh) return;
        if (bIsTyre)
        {
            if (LastTyreWallSection != INDEX_NONE)
            {
                LastTyreWallBatch.Publish(TargetMesh, false, LastTyreWallSection);
                TyreWallSections.Add(LastTyreWallSection);
            }
            LastTyreWallBatch = MoveTemp(WallBatch);
            LastTyreWallSection = SecIdx;
        }
        else
        {
            if (LastHardWallSection != INDEX_NONE)
            {
                LastHardWallBatch.Publish(TargetMesh, false, LastHardWallSection);
                HardWallSections.Add(LastHardWallSection);
            }
            LastHardWallBatch = MoveTemp(WallBatch);
            LastHardWallSection = SecIdx;
        }
    };
    auto FlushWallCollisionCooks = [&]()
    {
        if (Walls && LastHardWallSection != INDEX_NONE)
        {
            for (int32 Sec : HardWallSections)
            {
                if (FProcMeshSection* Part = Walls->GetProcMeshSection(Sec))
                    Part->bEnableCollision = true;
            }
            LastHardWallBatch.Publish(Walls, true, LastHardWallSection);
        }
        if (CollisionSink && CollisionSink->TyreWalls && LastTyreWallSection != INDEX_NONE)
        {
            for (int32 Sec : TyreWallSections)
            {
                if (FProcMeshSection* Part = CollisionSink->TyreWalls->GetProcMeshSection(Sec))
                    Part->bEnableCollision = true;
            }
            LastTyreWallBatch.Publish(CollisionSink->TyreWalls, true, LastTyreWallSection);
        }
    };

    const bool bFullNaniteRuntime = (Structures != nullptr)
        && bUseNaniteStructures && bUseNaniteGuardrails && bUseNaniteTyreWalls && bUseNaniteGlass;
    const bool bNeedGroundMaskMarking = (GroundMask != nullptr && !GroundMask->bBuilt);
    const uint64 VenueCacheHash = bFullNaniteRuntime ? TourTrackCache::ComputeSilverstoneVenueBuilderHash() : 0ull;
    bool bLoadedFromVenueCache = false;

    if (bFullNaniteRuntime && !bNeedGroundMaskMarking && !TourTrackCache::IsCacheDisabled())
    {
        TourTrackCache::FCachedSilverstoneVenueData CachedVenue;
        if (TourTrackCache::LoadSilverstoneVenueCache(VenueCacheHash, CachedVenue))
        {
            bLoadedFromVenueCache = true;
            for (const TourTrackCache::FCachedVenueNaniteMat& M : CachedVenue.NaniteLayerMats)
            {
                const FString Path = FString::Printf(TEXT("/Game/Track/Silverstone/T_SS_%d.T_SS_%d"), M.Id, M.Id);
                if (auto* Texture = LoadObject<UTexture2D>(nullptr, *Path))
                {
                    NaniteLayerMaterials.Add(M.Id, CreateLayerMat(M.Id, M.Style, Texture, Structures));
                }
            }
            for (TourTrackCache::FCachedVenueLayer& L : CachedVenue.Layers)
            {
                const FString Path = FString::Printf(TEXT("/Game/Track/Silverstone/T_SS_%d.T_SS_%d"), L.Id, L.Id);
                auto* Texture = LoadObject<UTexture2D>(nullptr, *Path);
                if (!Texture) { bLoadedFromVenueCache = false; break; }
                if (L.Role == 3u) // KnockableBoard
                {
                    if (Scene && CollisionSink && CollisionSink->KnockableProps)
                    {
                        auto* Mat = CreateLayerMat(L.Id, L.Style, Texture, Scene->GetOwner());
                        KnockableBoards += TourTrackCollision::SpawnKnockableMeshProps(
                            Scene->GetOwner(), Scene->GetAttachParent(), L.Batch, Mat,
                            CollisionSink->KnockablePhysMat, 4.5f, *CollisionSink->KnockableProps);
                    }
                }
                else if (L.Role == 2u) // TyreWall
                {
                    if (CollisionSink && CollisionSink->TyreWalls)
                    {
                        const int32 Sec = TyreSolid++;
                        ++Solid;
                        QueueWallPublish(CollisionSink->TyreWalls, true, Sec, MoveTemp(L.Batch));
                    }
                    else if (Walls)
                    {
                        const int32 Sec = HardSolid++;
                        ++Solid;
                        QueueWallPublish(Walls, false, Sec, MoveTemp(L.Batch));
                    }
                }
                else if (L.Role == 1u) // HardWall
                {
                    if (Walls)
                    {
                        const int32 Sec = HardSolid++;
                        ++Solid;
                        QueueWallPublish(Walls, false, Sec, MoveTemp(L.Batch));
                    }
                }
                else // Ground
                {
                    if (Scene)
                    {
                        const int32 Sec = Decor++;
                        L.Batch.Publish(Scene, false, Sec);
                        if (GroundSections) GroundSections->Add(Sec);
                        if (NaniteResult)
                        {
                            if (L.Id == 32) NaniteResult->GravelL32Section = Sec;
                            else if (L.Id == 55) NaniteResult->RunoffL55Section = Sec;
                        }
                        auto* Mat = CreateLayerMat(L.Id, L.Style, Texture, Scene);
                        Scene->SetMaterial(Sec, Mat);
                    }
                }
            }
            if (bLoadedFromVenueCache)
            {
                StructureCollision = MoveTemp(CachedVenue.StructureCollision);
                StructureCollisionTris = CachedVenue.StructureCollisionTris;
                TreeSites = MoveTemp(CachedVenue.TreeSites);
                FlushWallCollisionCooks();
                UE_LOG(LogTemp, Display, TEXT("TOUR venue collision cache hit (layers=%d trees=%d structTris=%d)"),
                    CachedVenue.Layers.Num(), TreeSites.Num(), StructureCollisionTris);
            }
            else
            {
                NaniteLayerMaterials.Reset();
                Solid = HardSolid = TyreSolid = 0;
                Decor = 8;
                HardWallSections.Reset();
                TyreWallSections.Reset();
                LastHardWallBatch = {};
                LastTyreWallBatch = {};
                LastHardWallSection = LastTyreWallSection = INDEX_NONE;
                StructureCollision = {};
                StructureCollisionTris = 0;
                KnockableBoards = 0;
                TreeSites.Reset();
            }
        }
    }

    TSharedPtr<TourTrackCache::FCachedSilverstoneVenueData, ESPMode::ThreadSafe> VenueCacheRecord;
    if (bFullNaniteRuntime && !bLoadedFromVenueCache && !TourTrackCache::IsCacheDisabled())
    {
        VenueCacheRecord = MakeShared<TourTrackCache::FCachedSilverstoneVenueData, ESPMode::ThreadSafe>();
    }

    // Procedural fallback tiling (only populated if offline-cooked Nanite assets are absent).
    constexpr double TileSizeCm = 60000.0;
    TMap<FIntPoint, UProceduralMeshComponent*> VenueTiles;
    TMap<FIntPoint, int32> TileSections;
    auto GetVenueTile = [&](FIntPoint Key) -> UProceduralMeshComponent*
    {
        if (UProceduralMeshComponent** Found = VenueTiles.Find(Key)) return *Found;
        auto* Comp = NewObject<UProceduralMeshComponent>(Structures->GetOwner());
        Comp->SetMobility(EComponentMobility::Static);
        Comp->SetupAttachment(Structures);
        Comp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Comp->SetGenerateOverlapEvents(false);
        Comp->SetCanEverAffectNavigation(false);
        Comp->bUseAsyncCooking = false;
        Comp->SetCastShadow(true);
        Comp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        Comp->RegisterComponent();
        VenueTiles.Add(Key, Comp);
        TileSections.Add(Key, 0);
        return Comp;
    };

    TArray<uint8> Data;
    int32 Version = 0, Count = 0;
    if (!bLoadedFromVenueCache)
    {
        if (!FFileHelper::LoadFileToArray(Data, *(FPaths::ProjectContentDir() / TEXT("Silverstone/Venue.bin")))) return false;
    }
    FMemoryReader Input(Data);
    if (!bLoadedFromVenueCache)
    {
        Input << Version << Count;
        if (Version != 2025 || Count < 41 || Count > 128) return false;
    }

    for (int32 Layer=0; !bLoadedFromVenueCache && Layer<Count; ++Layer)
    {
        int32 Id=0,N=0,M=0,Style=0;
        Input << Id << N << M << Style;
        if (N<=0 || N>500000 || M<=0 || M>1000000 || M%3 ||
            Style<0 || Style>=UE_ARRAY_COUNT(Styles) ||
            Input.TotalSize()-Input.Tell()<23LL*N+4LL*M) return false;
        const bool bGlass=Id==21 || Id==25 || Id==26 || Id==29 || Id==37;
        const TourTrackCollision::EVenueLayerRole Role=TourTrackCollision::ClassifyVenueLayer(Id);
        const bool bHardWall=Role==TourTrackCollision::EVenueLayerRole::HardWall;
        const bool bTyreWall=Role==TourTrackCollision::EVenueLayerRole::TyreWall;
        const bool bWall=bHardWall || bTyreWall;
        FBatch Local;
        FBatch& Batch=bGlass ? GlassBatch : Local;
        const int32 Start=Batch.Points.Num();
        const FLinearColor Tint=bGlass ? Glass : LayerTint(Id);
        const FColor Color=Tint.ToFColor(false);
        // Tighten flat venue ground Z-offsets while preserving strict layer ordering
        // (L59 < L55 < L32 < L52 < L44 < L56 < 0 cm road) and >= 2.5 mm Z separation
        // above InfieldPaving (-3.2..-2.3 cm) so L44/L52/L55 cliff steps shrink cleanly
        // and TourGroundCheck flat-section assertions stay 100% satisfied.
        auto GroundLayerZ = [](int32 LayerId, double SrcZ) -> double
        {
            switch (LayerId)
            {
            case 59: return -2.05;
            case 55: return -1.80;
            case 32: return -1.50;
            case 52: return -1.15;
            case 44: return -0.80;
            case 56: return -0.55;
            default: return SrcZ;
            }
        };
        for (int32 I=0; I<N; ++I)
        {
            float V[5];
            Input.Serialize(V,sizeof(V));
            const double LocalZ = (Role == TourTrackCollision::EVenueLayerRole::Ground) ? GroundLayerZ(Id, V[2]) : double(V[2]);
            const double Z = LocalZ + Elev.GroundElevationCm(V[0], V[1]);
            Batch.Points.Emplace(V[0],V[1],Z);
            // The original shared runoff UVs stretch across fan triangles.
            if (Id==55) Batch.UVs.Emplace(V[0]/1200.,V[1]/1200.);
            else Batch.UVs.Emplace(V[3],V[4]);
            Batch.UV1.Emplace(LocalZ, 0.0);
            Batch.Colors.Add(Color);
        }
        for (int32 I=0; I<N; ++I)
        {
            int8 V[3];
            Input.Serialize(V,sizeof(V));
            const FVector Normal=FVector(V[0],V[1],V[2]).GetSafeNormal();
            const FVector Axis=FMath::Abs(Normal.Z)>.9 ? FVector::RightVector : FVector::UpVector;
            Batch.Normals.Add(Normal);
            Batch.Tangents.Emplace((Axis^Normal).GetSafeNormal(),false);
        }
        const int32 First=Batch.Indices.AddUninitialized(M);
        Input.Serialize(Batch.Indices.GetData()+First,M*sizeof(int32));
        for (int32 I=First; I<First+M; ++I)
        {
            if (uint32(Batch.Indices[I])>=uint32(N)) return false;
            Batch.Indices[I]+=Start;
        }
        if (bGlass) continue;
        if (GroundMask && !GroundMask->bBuilt) GroundMask->MarkVenueLayer(Id, Batch);
        // Exactly the flat driving surfaces in BuildSilverstoneVenue.py (sand,
        // kerbs, pit lane, paved runoff and sand borders). No walls or props.
        const bool bGround=Role==TourTrackCollision::EVenueLayerRole::Ground;
        const FString Path=FString::Printf(TEXT("/Game/Track/Silverstone/T_SS_%d.T_SS_%d"),Id,Id);
        auto* Texture=LoadObject<UTexture2D>(nullptr,*Path);
        if (!Texture) return false;

        // Lightweight trackside braking marker boards become dynamic knockable props.
        if (Role==TourTrackCollision::EVenueLayerRole::KnockableBoard &&
            Scene && CollisionSink && CollisionSink->KnockableProps)
        {
            if (VenueCacheRecord)
            {
                TourTrackCache::FCachedVenueLayer Rec;
                Rec.Id = Id; Rec.Style = Style; Rec.Role = 3u; Rec.Batch = Batch;
                VenueCacheRecord->Layers.Add(MoveTemp(Rec));
            }
            auto* Mat = CreateLayerMat(Id, Style, Texture, Scene->GetOwner());
            KnockableBoards+=TourTrackCollision::SpawnKnockableMeshProps(
                Scene->GetOwner(),Scene->GetAttachParent(),Batch,Mat,
                CollisionSink->KnockablePhysMat,4.5f,*CollisionSink->KnockableProps);
            continue;
        }

        if (!bWall && !bGround && Structures)
        {
            auto* Mat = CreateLayerMat(Id, Style, Texture, Structures);
            if (bUseNaniteStructures)
            {
                NaniteLayerMaterials.Add(Id, Mat);
                if (VenueCacheRecord) VenueCacheRecord->NaniteLayerMats.Add({Id, Style});
            }
            else
            {
                TMap<FIntPoint, TArray<int32>> CellTris;
                for (int32 T = 0; T < Batch.Indices.Num(); T += 3)
                {
                    const int32 I0 = Batch.Indices[T], I1 = Batch.Indices[T+1], I2 = Batch.Indices[T+2];
                    const FVector Centroid = (Batch.Points[I0] + Batch.Points[I1] + Batch.Points[I2]) * (1.0 / 3.0);
                    const FIntPoint Key(FMath::FloorToInt(Centroid.X / TileSizeCm), FMath::FloorToInt(Centroid.Y / TileSizeCm));
                    TArray<int32>& Dest = CellTris.FindOrAdd(Key);
                    Dest.Append({I0, I1, I2});
                }
                for (const TPair<FIntPoint, TArray<int32>>& Pair : CellTris)
                {
                    UProceduralMeshComponent* TileComp = GetVenueTile(Pair.Key);
                    int32& SecIdx = TileSections[Pair.Key];
                    FBatch CellBatch;
                    TMap<int32, int32> Remap;
                    const TArray<int32>& SrcIdx = Pair.Value;
                    CellBatch.Indices.Reserve(SrcIdx.Num());
                    for (int32 VIdx : SrcIdx)
                    {
                        int32* Mapped = Remap.Find(VIdx);
                        if (!Mapped)
                        {
                            const int32 NewIdx = CellBatch.Points.Add(Batch.Points[VIdx]);
                            CellBatch.Normals.Add(Batch.Normals[VIdx]);
                            CellBatch.Tangents.Add(Batch.Tangents[VIdx]);
                            CellBatch.Colors.Add(Batch.Colors[VIdx]);
                            CellBatch.UVs.Add(Batch.UVs[VIdx]);
                            Remap.Add(VIdx, NewIdx);
                            CellBatch.Indices.Add(NewIdx);
                        }
                        else
                        {
                            CellBatch.Indices.Add(*Mapped);
                        }
                    }
                    CellBatch.Publish(TileComp, false, SecIdx);
                    TileComp->SetMaterial(SecIdx, Mat);
                    ++SecIdx;
                }
            }
        }
        else
        {
            // Route rubber tyre walls to the dedicated TyreBarriers component when present,
            // keeping HardWalls on Armco (section 0 stays L0 for TourGroundCheck).
            UProceduralMeshComponent* Mesh=nullptr;
            int32 Section=0;
            bool bIsTyreMesh = false;
            if (bTyreWall && CollisionSink && CollisionSink->TyreWalls)
            {
                Mesh=CollisionSink->TyreWalls;
                Section=TyreSolid++;
                bIsTyreMesh = true;
                ++Solid;
            }
            else if (bWall)
            {
                Mesh=Walls;
                Section=HardSolid++;
                ++Solid;
            }
            else
            {
                Mesh=Scene;
                Section=Decor++;
            }

            if (Structures && ((bHardWall && bUseNaniteGuardrails) || (bTyreWall && bUseNaniteTyreWalls)))
            {
                NaniteLayerMaterials.Add(Id, CreateLayerMat(Id, Style, Texture, Structures));
                if (VenueCacheRecord) VenueCacheRecord->NaniteLayerMats.Add({Id, Style});
            }

            if (bGround && Survey != nullptr && (Id == 44 || Id == 52 || Id == 55 || Id == 56))
            {
                // Track 3.2A Silverstone parity: populate Frenet UV2 on runoff & pit apron layers
                // so M_SilverstoneRunoff samples live TrackWetnessField seamlessly across road borders.
                TourWetness::PopulateBatchFrenetUV2(*Survey, Batch);
            }

            if (VenueCacheRecord)
            {
                TourTrackCache::FCachedVenueLayer Rec;
                Rec.Id = Id;
                Rec.Style = Style;
                Rec.Role = bTyreWall ? 2u : (bHardWall ? 1u : 0u);
                Rec.Batch = Batch;
                VenueCacheRecord->Layers.Add(MoveTemp(Rec));
            }

            if (Mesh)
            {
                const bool bCollisionOnlyWall =
                    (bHardWall && bUseNaniteGuardrails) || (bTyreWall && bUseNaniteTyreWalls);
                if (bWall)
                {
                    QueueWallPublish(Mesh, bIsTyreMesh, Section, MoveTemp(Batch));
                }
                else
                {
                    Batch.Publish(Mesh, false, Section);
                }
                if (bGround && GroundSections) GroundSections->Add(Section);
                if (bGround && NaniteResult)
                {
                    if (Id == 32) NaniteResult->GravelL32Section = Section;
                    else if (Id == 55) NaniteResult->RunoffL55Section = Section;
                }
                if (!bCollisionOnlyWall)
                {
                    auto* Mat = CreateLayerMat(Id, Style, Texture, Mesh);
                    Mesh->SetMaterial(Section,Mat);
                }
            }
        }
        if (Role==TourTrackCollision::EVenueLayerRole::SolidStructure &&
            CollisionSink && CollisionSink->Structures)
        {
            StructureCollisionTris+=TourTrackCollision::AppendStructureCollision(StructureCollision,Id,Batch);
        }
    }
    if (!bLoadedFromVenueCache)
    {
        FlushWallCollisionCooks();
    }

    // Spawn offline-cooked Nanite StaticMesh components for VenueStructures,
    // Guardrails, TyreWalls, Glass, and NearTerrain (P2.1 2.5 m sculpted corridor).
    if (Structures && !NaniteEntries.IsEmpty())
    {
        int32 SpawnedMeshes = 0;
        int32 SpawnedTris = 0;
        int32 NearTerrainMeshes = 0;
        int32 NearTerrainTris = 0;
        UStaticMeshComponent* GlassComp = nullptr;

        for (const FVenueNaniteEntry& Entry : NaniteEntries)
        {
            const bool bIsNearTerrain = (Entry.Category == EVenueNaniteCat::NearTerrain);
            const bool bActive =
                ((Entry.Category == EVenueNaniteCat::StructOpaque || Entry.Category == EVenueNaniteCat::StructWire) && bUseNaniteStructures) ||
                (Entry.Category == EVenueNaniteCat::Guardrail && bUseNaniteGuardrails) ||
                (Entry.Category == EVenueNaniteCat::TyreWall && bUseNaniteTyreWalls) ||
                (Entry.Category == EVenueNaniteCat::Glass && bUseNaniteGlass) ||
                (bIsNearTerrain && bUseNaniteNearTerrain && Scene != nullptr);
            if (!bActive || !Entry.Mesh) continue;

            const bool bIsWire = (Entry.Category == EVenueNaniteCat::StructWire);
            static constexpr float SilverstoneWireMaxDrawDistanceCm = 110000.0f; // 1100 m, aligned with Spa/Suzuka/Monza catch fencing
            auto* Comp = NewObject<UStaticMeshComponent>(Structures->GetOwner(), *Entry.AssetName);
            Comp->SetMobility(EComponentMobility::Static);
            // Attach NearTerrain to LandscapeMesh (non-shadow-casting ground) and venue/barriers to VenueStructures.
            Comp->SetupAttachment(bIsNearTerrain ? Scene : Structures);
            Comp->SetRelativeLocation(Entry.Origin);
            Comp->SetStaticMesh(Entry.Mesh);
            Comp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Comp->SetGenerateOverlapEvents(false);
            Comp->SetCanEverAffectNavigation(false);
            // P1.3-A2: Align Silverstone SM_VenueWire_* (10 non-Nanite masked catch-fence tiles)
            // with Spa/Suzuka/Monza catch-fence convention: disable VSM shadows and cull at 1100 m.
            Comp->SetCastShadow(!bIsNearTerrain && !bIsWire);
            if (bIsWire)
            {
                Comp->SetCachedMaxDrawDistance(SilverstoneWireMaxDrawDistanceCm);
            }
            // Solid buildings, guardrails, tyre walls, and glazing contribute to
            // Lumen Surface Cache / Mesh Distance Fields for real GI bounce.
            // Masked catch-fencing (M_Wire) bypasses Nanite programmable masked
            // rasterization and skips SDF/HWRT/VSM overhead.
            Comp->bDisallowNanite = bIsWire;
            Comp->bAffectDistanceFieldLighting = !bIsWire && !bIsNearTerrain;
            Comp->bAffectDynamicIndirectLighting = true;
            Comp->bVisibleInRayTracing = !bIsNearTerrain && !bIsWire;
            Comp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;

            if (bIsNearTerrain)
            {
                Comp->RegisterComponent();
                ++NearTerrainMeshes;
                NearTerrainTris += Entry.Tris;
                if (NaniteResult) NaniteResult->NearTerrainComponents.Add(Comp);
                continue;
            }

            if (Entry.Category == EVenueNaniteCat::Glass)
            {
                GlassComp = Comp;
            }
            else
            {
                const TArray<FStaticMaterial>& Slots = Entry.Mesh->GetStaticMaterials();
                for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
                {
                    const FString SlotName = Slots[SlotIdx].MaterialSlotName.ToString();
                    if (SlotName.StartsWith(TEXT("L")))
                    {
                        const int32 LayerId = FCString::Atoi(*SlotName.Mid(1));
                        if (UMaterialInstanceDynamic** FoundMID = NaniteLayerMaterials.Find(LayerId))
                        {
                            Comp->SetMaterial(SlotIdx, *FoundMID);
                        }
                    }
                }
            }
            Comp->RegisterComponent();
            ++SpawnedMeshes;
            SpawnedTris += Entry.Tris;
        }

        // Convert collision-only barrier procedural meshes to invisible non-shadow-casters
        // so VSM never marks a 5.89 km non-Nanite barrier into shadow pages.
        if (bUseNaniteGuardrails && Walls)
        {
            Walls->SetVisibility(false);
            Walls->SetHiddenInGame(true);
            Walls->SetCastShadow(false);
        }
        if (bUseNaniteTyreWalls && CollisionSink && CollisionSink->TyreWalls)
        {
            CollisionSink->TyreWalls->SetVisibility(false);
            CollisionSink->TyreWalls->SetHiddenInGame(true);
            CollisionSink->TyreWalls->SetCastShadow(false);
        }

        if (NaniteResult)
        {
            NaniteResult->GlassComponent = GlassComp;
            NaniteResult->bLoadedStructures = bUseNaniteStructures;
            NaniteResult->bLoadedGuardrails = bUseNaniteGuardrails;
            NaniteResult->bLoadedTyreWalls = bUseNaniteTyreWalls;
            NaniteResult->bLoadedNearTerrain = bUseNaniteNearTerrain && NearTerrainMeshes > 0;
            NaniteResult->MeshCount = SpawnedMeshes;
            NaniteResult->TotalTris = SpawnedTris;
            NaniteResult->NearTerrainMeshCount = NearTerrainMeshes;
            NaniteResult->NearTerrainTris = NearTerrainTris;
        }

        UE_LOG(LogTemp, Display,
            TEXT("TOUR venue Nanite loaded meshes=%d tris=%d nearTerrain=%d (%d tris) structs=%d guardrails=%d tyrewalls=%d glass=%d"),
            SpawnedMeshes, SpawnedTris, NearTerrainMeshes, NearTerrainTris, int32(bUseNaniteStructures),
            int32(bUseNaniteGuardrails), int32(bUseNaniteTyreWalls), int32(GlassComp != nullptr));
    }

    if (CollisionSink && CollisionSink->Structures && !StructureCollision.Indices.IsEmpty())
    {
        StructureCollision.Publish(CollisionSink->Structures,true,0);
        UE_LOG(LogTemp,Display,TEXT("TOUR venue structure collision tris=%d knockableBoards=%d"),
               StructureCollisionTris,KnockableBoards);
    }
    if (!bLoadedFromVenueCache)
    {
        int32 Trees=0;
        Input << Trees;
        if (Trees<1 || Trees>10000 || Input.TotalSize()-Input.Tell()!=8LL*Trees) return false;
        for (int32 I=0; I<Trees; ++I)
        {
            float X=0,Y=0;
            Input << X << Y;
            TreeSites.Emplace(X,Y,-10.);
        }
        if (VenueCacheRecord && !Input.IsError() && Solid == 6)
        {
            VenueCacheRecord->StructureCollision = StructureCollision;
            VenueCacheRecord->StructureCollisionTris = StructureCollisionTris;
            VenueCacheRecord->TreeSites = TreeSites;
            Async(EAsyncExecution::ThreadPool, [VenueCacheRecord, VenueCacheHash]()
            {
                TourTrackCache::SaveSilverstoneVenueCache(VenueCacheHash, *VenueCacheRecord);
            });
        }
        return !Input.IsError() && Solid==6;
    }
    return Solid==6;
}
}
