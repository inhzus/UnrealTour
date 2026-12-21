#pragma once
#include "CircuitMesh.h"

namespace TourCircuit
{
// The profile is sampled by both the safety barrier and the landscape cut.
struct FBarrier
{
    double Width;
    double Runoff;
};

FBarrier BarrierAt(const FLayout& Course, int32 I, int32 Side);
void Armco(const FLayout& Course, FBatch& Metal);
void Alpine(const FLayout& Course, UProceduralMeshComponent* Mesh,
            FBatch& Groves, FBatch& Trim, FBatch& Lights);
}
