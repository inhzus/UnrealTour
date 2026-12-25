#include "CircuitScenery.h"
#include "CircuitCollisions.h"
#include "CircuitVerge.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Serialization/MemoryReader.h"

namespace
{
struct FVenueStyle
{
    float Roughness, Metallic, Specular, Emissive;
    bool bWire;
};

// Indexed by the style integer stored for every layer in Venue.bin
// (Tools/Track/BuildSilverstoneVenue.py STYLE).
constexpr FVenueStyle Styles[]={
    {.76f, .00f, .50f, .00f, false}, // 0  printed and painted props
    {.42f, .72f, .62f, .00f, false}, // 1  galvanised steel
    {.94f, .00f, .22f, .00f, false}, // 2  tyre rubber
    {.86f, .00f, .38f, .00f, false}, // 3  concrete and painted barriers
    {.96f, .00f, .14f, .00f, false}, // 4  gravel and sand
    {.84f, .00f, .34f, .00f, false}, // 5  asphalt runoff and pit lane
    {.66f, .00f, .44f, .00f, false}, // 6  painted kerbs
    {.55f, .25f, .55f, .00f, true},  // 7  wire catch fence (masked)
    {.76f, .00f, .50f, .00f, true},  // 8  masked structures
    {.05f, .14f, .68f, .00f, false}, // 9  glazing (Surface glass material)
    {.82f, .00f, .35f, .04f, false}, // 10 cloth flags and tents
    {.88f, .00f, .25f, .16f, true},  // 11 foliage (masked)
    {.90f, .00f, .28f, .00f, true},  // 12 rubber skid marks (masked)
    {.70f, .00f, .45f, .00f, true},  // 13 masked printed signage
};

FLinearColor LayerTint(int32 Id)
{
    switch (Id)
    {
    case 55: return FLinearColor(.56f,.59f,.61f);
    case 35: case 3: case 31: case 0: return TourCircuit::Silver*.84f;
    case 1: case 34: return FLinearColor(.18f,.20f,.22f);
    case 59: return FLinearColor(.33f,.29f,.23f);
    case 7: case 48: case 62: case 63: case 64: case 65:
        return FLinearColor(.86f,.86f,.86f);
    case 47: return FLinearColor(.80f,.80f,.80f);
    default: return FLinearColor(.74f,.74f,.74f);
    }
}
}

namespace TourCircuit
{
bool LoadVenue(UProceduralMeshComponent* Scene,UProceduralMeshComponent* Walls,
               FBatch& GlassBatch, TArray<FVector>& TreeSites, TArray<int32>* GroundSections,
               UProceduralMeshComponent* Structures, const FVenueCollisionSink* CollisionSink,
               FVenueGroundMask* GroundMask)
{
    TArray<uint8> Data;
    if (!FFileHelper::LoadFileToArray(Data,*(FPaths::ProjectContentDir()/TEXT("Silverstone/Venue.bin")))) return false;
    FMemoryReader Input(Data);
    int32 Version=0,Count=0;
    Input << Version << Count;
    if (Version!=2025 || Count<41 || Count>128) return false;
    auto* Opaque=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_Venue.M_Venue"));
    auto* Wire=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"));
    if (!Opaque || !Wire) return false;
    int32 Solid=0,HardSolid=0,TyreSolid=0,Decor=8;
    FBatch StructureCollision;
    int32 StructureCollisionTris=0, KnockableBoards=0;
    // Spatially partition vertical non-collision venue structures into 600 m tiles
    // so camera frustum culling and VSM shadow-page marking only touch nearby
    // buildings instead of rasterizing all 1.07M venue triangles into every page.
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
    for (int32 Layer=0; Layer<Count; ++Layer)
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
        const bool bMask=Styles[Style].bWire;
        FBatch Local;
        FBatch& Batch=bGlass ? GlassBatch : Local;
        const int32 Start=Batch.Points.Num();
        const FLinearColor Tint=bGlass ? Glass : LayerTint(Id);
        const FColor Color=Tint.ToFColor(false);
        for (int32 I=0; I<N; ++I)
        {
            float V[5];
            Input.Serialize(V,sizeof(V));
            Batch.Points.Emplace(V[0],V[1],V[2]);
            // The original shared runoff UVs stretch across fan triangles.
            if (Id==55) Batch.UVs.Emplace(V[0]/1200.,V[1]/1200.);
            else Batch.UVs.Emplace(V[3],V[4]);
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
        if (GroundMask) GroundMask->MarkVenueLayer(Id, Batch);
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
            auto* Mat=UMaterialInstanceDynamic::Create(bMask ? Wire : Opaque,Scene->GetOwner());
            Mat->SetTextureParameterValue(TEXT("Artwork"),Texture);
            Mat->SetScalarParameterValue(TEXT("Roughness"),Styles[Style].Roughness);
            Mat->SetScalarParameterValue(TEXT("Metallic"),Styles[Style].Metallic);
            Mat->SetScalarParameterValue(TEXT("Specular"),Styles[Style].Specular);
            Mat->SetScalarParameterValue(TEXT("Emissive"),Styles[Style].Emissive);
            KnockableBoards+=TourTrackCollision::SpawnKnockableMeshProps(
                Scene->GetOwner(),Scene->GetAttachParent(),Batch,Mat,
                CollisionSink->KnockablePhysMat,4.5f,*CollisionSink->KnockableProps);
            continue;
        }

        if (!bWall && !bGround && Structures)
        {
            auto* Mat=UMaterialInstanceDynamic::Create(bMask ? Wire : Opaque,Structures);
            Mat->SetTextureParameterValue(TEXT("Artwork"),Texture);
            Mat->SetScalarParameterValue(TEXT("Roughness"),Styles[Style].Roughness);
            Mat->SetScalarParameterValue(TEXT("Metallic"),Styles[Style].Metallic);
            Mat->SetScalarParameterValue(TEXT("Specular"),Styles[Style].Specular);
            Mat->SetScalarParameterValue(TEXT("Emissive"),Styles[Style].Emissive);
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
        else
        {
            // Route rubber tyre walls to the dedicated TyreBarriers component when present,
            // keeping HardWalls on Armco (section 0 stays L0 for TourGroundCheck).
            UProceduralMeshComponent* Mesh=nullptr;
            int32 Section=0;
            if (bTyreWall && CollisionSink && CollisionSink->TyreWalls)
            {
                Mesh=CollisionSink->TyreWalls;
                Section=TyreSolid++;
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
            if (Mesh)
            {
                auto* Mat=UMaterialInstanceDynamic::Create(bMask ? Wire : Opaque,Mesh);
                Mat->SetTextureParameterValue(TEXT("Artwork"),Texture);
                Mat->SetScalarParameterValue(TEXT("Roughness"),Styles[Style].Roughness);
                Mat->SetScalarParameterValue(TEXT("Metallic"),Styles[Style].Metallic);
                Mat->SetScalarParameterValue(TEXT("Specular"),Styles[Style].Specular);
                Mat->SetScalarParameterValue(TEXT("Emissive"),Styles[Style].Emissive);
                Batch.Publish(Mesh,bWall,Section);
                if (bGround && GroundSections) GroundSections->Add(Section);
                Mesh->SetMaterial(Section,Mat);
            }
        }
        if (Role==TourTrackCollision::EVenueLayerRole::SolidStructure &&
            CollisionSink && CollisionSink->Structures)
        {
            StructureCollisionTris+=TourTrackCollision::AppendStructureCollision(StructureCollision,Id,Batch);
        }
    }
    if (CollisionSink && CollisionSink->Structures && !StructureCollision.Indices.IsEmpty())
    {
        StructureCollision.Publish(CollisionSink->Structures,true,0);
        UE_LOG(LogTemp,Display,TEXT("TOUR venue structure collision tris=%d knockableBoards=%d"),
               StructureCollisionTris,KnockableBoards);
    }
    int32 Trees=0;
    Input << Trees;
    if (Trees<1 || Trees>10000 || Input.TotalSize()-Input.Tell()!=8LL*Trees) return false;
    for (int32 I=0; I<Trees; ++I)
    {
        float X=0,Y=0;
        Input << X << Y;
        TreeSites.Emplace(X,Y,-10.);
    }
    return !Input.IsError() && Solid==6;
}
}
