#pragma once
#include "CircuitMesh.h"

namespace TourCircuit
{
bool LoadVenue(UProceduralMeshComponent* Scene,UProceduralMeshComponent* Walls,
               FBatch& Glass, TArray<FVector>& TreeSites, TArray<int32>* GroundSections=nullptr);
constexpr double FieldHeight=-5.;
void Countryside(const FLayout& Course, UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& Groves);
}
