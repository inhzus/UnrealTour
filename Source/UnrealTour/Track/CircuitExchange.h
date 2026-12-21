#pragma once
#include "CircuitMesh.h"
#include "CircuitModel.h"
#include "UObject/SavePackage.h"

namespace TourCircuit
{
// Exchange files live under Saved. Arrays are packed little-endian Win64 data.
// Blender flips Y and converts centimetres to metres when reading the scene.
inline bool ExportCircuit(TArray<const FBatch*> Layers, const TArray<FVector>& Line)
{
    TUniquePtr<FArchive> Out(IFileManager::Get().CreateFileWriter(*(FPaths::ProjectSavedDir()/TEXT("Circuit.bin"))));
    if (!Out) return false;
    auto Write=[&](const auto& Values)
    {
        int32 Count=Values.Num();
        *Out << Count;
        if (Count) Out->Serialize((void*)Values.GetData(), Count*sizeof(Values[0]));
    };
    Write(Line);
    for (const FBatch* Batch : Layers)
    {
        Write(Batch->Points);
        Write(Batch->Indices);
        Write(Batch->Colors);
        Write(Batch->UVs);
        Write(Batch->UV1);
    }
    return Out->Close();
}

inline bool ImportModel(const FString& Filename, const FString& Asset, double Extent)
{
#if WITH_EDITOR
    TUniquePtr<FArchive> In(IFileManager::Get().CreateFileReader(*(FPaths::ProjectSavedDir()/Filename)));
    if (!In) return false;
    int32 Count=0, Split=0;
    *In << Count << Split;
    if (Count<3 || Count>500000 || Split<3 || Split>=Count || Split%3 || Count%3 ||
        In->TotalSize()!=8+Count*16) return false;
    const FString Name=TEXT("/Game/Track/")+Asset;
    UPackage* Package=CreatePackage(*Name);
    Package->FullyLoad();
    UCircuitModel* Model=NewObject<UCircuitModel>(Package,FName(*Asset),RF_Public|RF_Standalone);
    Model->GlassStart=Split;
    Model->Positions.SetNumUninitialized(Count);
    Model->Colors.SetNumUninitialized(Count);
    In->Serialize(Model->Positions.GetData(),Count*12);
    In->Serialize(Model->Colors.GetData(),Count*4);
    for (int32 K=0; K<Count; ++K)
    {
        const FVector3f& P=Model->Positions[K];
        if (P.ContainsNaN() || FMath::Abs(P.X)>Extent || FMath::Abs(P.Y)>Extent || P.Z < -100 || P.Z>7000)
            return false;
    }
    if (!In->Close()) return false;
    FSavePackageArgs Args;
    Args.TopLevelFlags=RF_Public|RF_Standalone;
    return UPackage::SavePackage(Package,Model,*(FPaths::ProjectContentDir()/TEXT("Track")/(Asset+TEXT(".uasset"))),Args);
#else
    return false;
#endif
}
}
