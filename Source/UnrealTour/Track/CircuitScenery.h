#pragma once
#include "CircuitMesh.h"

namespace TourCircuit
{
bool LoadVenue(UProceduralMeshComponent* Scene,UProceduralMeshComponent* Walls,
               FBatch& Glass, TArray<FVector>& TreeSites);
void Countryside(UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& Groves);
}
