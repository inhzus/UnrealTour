#include "CircuitScenery.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Serialization/MemoryReader.h"

namespace TourCircuit
{
bool LoadVenue(UProceduralMeshComponent* Scene,UProceduralMeshComponent* Walls,
               FBatch& GlassBatch, TArray<FVector>& TreeSites, TArray<int32>* GroundSections)
{
    TArray<uint8> Data;
    if (!FFileHelper::LoadFileToArray(Data,*(FPaths::ProjectContentDir()/TEXT("Silverstone/Venue.bin")))) return false;
    FMemoryReader Input(Data);
    int32 Version=0,Count=0;
    Input << Version << Count;
    if (Version!=2024 || Count!=41) return false;
    auto* Opaque=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_Venue.M_Venue"));
    auto* Wire=LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"));
    if (!Opaque || !Wire) return false;
    int32 Solid=0,Decor=8;
    for (int32 Layer=0; Layer<Count; ++Layer)
    {
        int32 Id=0,N=0,M=0;
        Input << Id << N << M;
        if (N<=0 || N>500000 || M<=0 || M>1000000 || M%3 ||
            Input.TotalSize()-Input.Tell()<23LL*N+4LL*M) return false;
        const bool bGlass=Id==21 || Id==25 || Id==26 || Id==29 || Id==37;
        const bool bWall=Id==0 || Id==1 || Id==2 || Id==13 || Id==31 || Id==34;
        const bool bMask=Id==8 || Id==17 || Id==67 || Id==68;
        FBatch Local;
        FBatch& Batch=bGlass ? GlassBatch : Local;
        const int32 Start=Batch.Points.Num();
        FLinearColor Tint=bGlass ? Glass : FLinearColor(.74f,.74f,.74f);
        if (Id==55) Tint=FLinearColor(.56f,.59f,.61f);
        if (Id==35 || Id==3 || Id==31 || Id==0) Tint=Silver*.84f;
        if (Id==1 || Id==34) Tint=FLinearColor(.18f,.20f,.22f);
        if (Id==59) Tint=FLinearColor(.33f,.29f,.23f);
        Tint.A=1;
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
        // Reuse actual wall triangles in Chaos, including the pit lane gaps.
        auto* Mesh=bWall ? Walls : Scene;
        const int32 Section=bWall ? Solid++ : Decor++;
        // Exactly the flat driving surfaces in BuildSilverstone.py (sand,
        // kerbs, pit lane, paved runoff and sand borders). No walls or props.
        const bool bGround=Id==32 || Id==44 || Id==52 || Id==55 || Id==56 || Id==59;
        const FString Path=FString::Printf(TEXT("/Game/Track/Silverstone/T_SS_%d.T_SS_%d"),Id,Id);
        auto* Texture=LoadObject<UTexture2D>(nullptr,*Path);
        if (!Texture) return false;
        if (Mesh)
        {
            auto* Mat=UMaterialInstanceDynamic::Create(bMask ? Wire : Opaque,Mesh);
            Mat->SetTextureParameterValue(TEXT("Artwork"),Texture);
            Batch.Publish(Mesh,bWall,Section);
            if (bGround && GroundSections) GroundSections->Add(Section);
            Mesh->SetMaterial(Section,Mat);
        }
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
