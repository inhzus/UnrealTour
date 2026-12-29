#pragma once
#include "CircuitLayout.h"
#include "ProceduralMeshComponent.h"

namespace TourCircuit
{
const FLinearColor Blue(.011f,.067f,.162f);
const FLinearColor Turf(.112f,.183f,.055f);
const FLinearColor Gold(.95f,.415f,.016f);
constexpr double GridY = -ATourTrack::Radius;
const FLinearColor Chalk(0.85f,0.85f,0.79f);
const FLinearColor Red(0.74f,0.025f,0.018f);
const FLinearColor Glass(0.025f,0.068f,0.084f);
const FLinearColor Ink(0.015f,0.022f,0.031f);
const FLinearColor Silver(0.4f,0.45f,0.49f);
const FLinearColor Jade(0.019f,0.277f,0.22f);

inline FVector Out(double Angle)
{
    return FVector(FMath::Sin(Angle), -FMath::Cos(Angle), 0);
}

// Batch each physical surface in one section. In particular, no actor per kerb or tree.
struct FBatch
{
    TArray<FVector> Points, Normals;
    TArray<FVector2D> UVs, UV1, UV2, UV3;
    TArray<FColor> Colors;
    TArray<int32> Indices;
    TArray<FProcMeshTangent> Tangents;

    void Quad(FVector A, FVector B, FVector C, FVector D, FLinearColor Color)
    {
        const int32 First = Points.Num();
        const FVector N = ((D - A) ^ (B - A)).GetSafeNormal();
        const FProcMeshTangent T((B - A).GetSafeNormal(), false);
        Points.Append({A, B, C, D});
        Indices.Append({First, First+1, First+2, First, First+2, First+3});
        Color.A = 1;
        const FColor Tint = Color.ToFColor(false);
        for (int32 I = 0; I < 4; ++I)
        {
            Normals.Add(N);
            Tangents.Add(T);
            Colors.Add(Tint);
        }
    }

    void Box(FVector Center, FVector Size, FLinearColor Color, double Heading = 0)
    {
        const FVector Y = Out(Heading) * (Size.Y * 0.5);
        const FVector X(-Y.Y * Size.X / Size.Y, Y.X * Size.X / Size.Y, 0);
        const FVector Z(0,0,Size.Z * 0.5);
        const FVector A = Center - X - Y;
        const FVector B = Center + X - Y;
        const FVector C = Center + X + Y;
        const FVector D = Center - X + Y;
        Quad(A+Z,B+Z,C+Z,D+Z,Color);
        Quad(D-Z,C-Z,B-Z,A-Z,Color);
        Quad(A-Z,B-Z,B+Z,A+Z,Color);
        Quad(B-Z,C-Z,C+Z,B+Z,Color);
        Quad(C-Z,D-Z,D+Z,C+Z,Color);
        Quad(D-Z,A-Z,A+Z,D+Z,Color);
    }

    // 3D oriented box in an arbitrary local frame (e.g. slope/camber-conforming grid markings),
    // with outward-facing normals matching Box() (+Z top, -Z bottom, +/-X, +/-Y).
    void TransformedBox(const FTransform& Frame, const FVector& LocalCenter, const FVector& Size, const FLinearColor& Color)
    {
        const FVector H = Size * 0.5;
        auto P = [&](double X, double Y, double Z)
        {
            return Frame.TransformPosition(LocalCenter + FVector(X, Y, Z));
        };
        const FVector A = P(-H.X, -H.Y, -H.Z);
        const FVector B = P(+H.X, -H.Y, -H.Z);
        const FVector C = P(+H.X, +H.Y, -H.Z);
        const FVector D = P(-H.X, +H.Y, -H.Z);
        const FVector E = P(-H.X, -H.Y, +H.Z);
        const FVector F = P(+H.X, -H.Y, +H.Z);
        const FVector G = P(+H.X, +H.Y, +H.Z);
        const FVector K = P(-H.X, +H.Y, +H.Z);
        Quad(K, G, F, E, Color); // +Z top
        Quad(A, B, C, D, Color); // -Z bottom
        Quad(D, C, G, K, Color); // +Y
        Quad(C, B, F, G, Color); // +X
        Quad(B, A, E, F, Color); // -Y
        Quad(A, D, K, E, Color); // -X
    }

    // Beam caps terminate inside support piers and can be omitted.
    void Beam(FVector A, FVector B, double Width, FLinearColor Color)
    {
        const FVector Axis = (B-A).GetSafeNormal();
        const FVector X = ((FMath::Abs(Axis.Z) < .99 ? FVector::UpVector : FVector::RightVector) ^ Axis).GetSafeNormal() * (Width*.5);
        const FVector Y = Axis ^ X;
        Quad(A+X+Y,B+X+Y,B+X-Y,A+X-Y,Color);
        Quad(A+X-Y,B+X-Y,B-X-Y,A-X-Y,Color);
        Quad(A-X-Y,B-X-Y,B-X+Y,A-X+Y,Color);
        Quad(A-X+Y,B-X+Y,B+X+Y,A+X+Y,Color);
    }

    void Publish(UProceduralMeshComponent* Mesh, bool bCollision, int32 Section = 0) const
    {
        check(UVs.IsEmpty() || UVs.Num()==Points.Num());
        check(UV1.IsEmpty() || UV1.Num()==Points.Num());
        check(UV2.IsEmpty() || UV2.Num()==Points.Num());
        check(UV3.IsEmpty() || UV3.Num()==Points.Num());
        Mesh->CreateMeshSection(Section,Points,Indices,Normals,UVs,UV1,UV2,UV3,Colors,Tangents,bCollision);
    }
};

void Pave(const FLayout& Course, FBatch& Road, FBatch& Trim);
}
