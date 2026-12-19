#include "CircuitMesh.h"

namespace TourCircuit
{
namespace
{
const FVector Valley(0,15200,0);

// A shared height field keeps both the peak silhouette and the shading continuous.
// Three ridgelines are visible as the car travels from one end of the valley to the other.
void Hills(FBatch& Land)
{
    constexpr int32 Slices=640;
    constexpr int32 Rings=45;
    const int32 Base=Land.Points.Num();
    for (int32 I=0; I<Rings; ++I)
    {
        const double D=53100+I*1450.+I*I*69.;
        for (int32 J=0; J<Slices; ++J)
        {
            const FVector XY=Out(J*Tau/Slices)*D;
            const FVector2D V(XY.X,XY.Y);
            auto Noise=[V](double Scale){ return FMath::PerlinNoise2D(V/Scale); };
            const double Fold=Noise(19000)*.54+Noise(8400)*.22+Noise(2900)*.12+Noise(1200)*.045;
            const double A=(D-81200)/19500;
            const double B=(D-130000)/26000;
            const double C=(D-216000)/45000;
            const double Height=(FMath::Exp(-A*A)*8500+FMath::Exp(-B*B)*21200+FMath::Exp(-C*C)*40100)
                * (1+Fold) * FMath::SmoothStep(53100.,70000.,D) - 74;
            const int32 K=Land.Points.Add(Valley+XY+FVector(0,0,Height));
            const double Forest=FMath::SmoothStep(11000.,28000.,Height+Fold*5600);
            FLinearColor Color=FMath::Lerp(FLinearColor(.054f,.124f,.066f),FLinearColor(.19f,.215f,.249f),Forest);
            if (Height>42000)
                Color=FMath::Lerp(Color,Chalk,FMath::SmoothStep(42000.,59000.,Height));
            Land.Colors.Add((Color*(1+Noise(2900)*.33f)).ToFColor(false));
            Land.Normals.Add(FVector::ZeroVector);
            Land.Tangents.Emplace(FVector::ForwardVector,false);
            if (I>0)
            {
                const int32 L=Base+I*Slices+(J+1)%Slices;
                Land.Indices.Append({K-Slices,L-Slices,L,K-Slices,L,K});
            }
        }
    }
    for (int32 I=0; I<Rings; ++I)
    {
        for (int32 J=0; J<Slices; ++J)
        {
            const int32 K=Base+I*Slices+J;
            const FVector Lat=Land.Points[Base+I*Slices+(J+1)%Slices] - Land.Points[Base+I*Slices+(J+Slices-1)%Slices];
            const FVector Rad=Land.Points[I==Rings-1 ? K : K+Slices] - Land.Points[I==0 ? K : K-Slices];
            Land.Normals[K]=(Rad^Lat).GetSafeNormal();
            Land.Tangents[K]=FProcMeshTangent(Lat.GetSafeNormal(),false);
        }
    }
}


void Tree(FBatch& Land, FRandomStream& Seed, FVector Foot, double Height, bool bPine)
{
    const FVector Z=FVector::UpVector*Height;
    const FVector Shift=Out(Seed.FRand()*Tau)*Height*.045;
    const FVector Stem=Foot+Shift+Z*.44;
    Land.Beam(Foot,Stem,Height*.029,FLinearColor(.062f,.039f,.022f));
    FLinearColor Tint=FMath::Lerp(FLinearColor(.031f,.067f,.033f),
        bPine ? FLinearColor(.062f,.136f,.079f) : FLinearColor(.147f,.228f,.047f),Seed.FRand());

    constexpr int32 N=9;
    constexpr double Conifer[][2]={{.13,.04},{.17,.20},{.39,.104},{.35,.173},{.60,.08},{.56,.123},{.8,.061},{1,.003}};
    constexpr double Maple[][2]={{.24,.028},{.33,.215},{.57,.295},{.77,.258},{.95,.133},{.98,.04}};
    const int32 Count=bPine ? UE_ARRAY_COUNT(Conifer) : UE_ARRAY_COUNT(Maple);
    const int32 Base=Land.Points.Num();
    const double Heading=Seed.FRand()*Tau;
    for (int32 K=0; K<Count; ++K)
    {
        const double Elevation=bPine ? Conifer[K][0] : Maple[K][0];
        const double Radius=bPine ? Conifer[K][1] : Maple[K][1];
        for (int32 J=0; J<N; ++J)
        {
            const FVector U=Out(Heading+J*Tau/N+K*.31);
            const FVector Radial=U*Height*Radius*Seed.FRandRange(.68f,1.21f);
            const FVector A=Foot+Shift+Radial+Z*(Elevation+Seed.FRandRange(-.052f,.052f));
            const int32 I=Land.Points.Add(A);
            Land.Normals.Add((U+FVector::UpVector*((Elevation-.32)*1.7)).GetSafeNormal());
            Land.Tangents.Emplace(FVector::UpVector^U,false);
            Land.Colors.Add((Tint*Seed.FRandRange(.66f,1.19f)*float(.27+Elevation*.9)).ToFColor(false));
            if (K==0) continue;
            const int32 Next=Base+K*N+(J+1)%N;
            Land.Indices.Append({I-N,I,Next,Next,Next-N,I-N});
        }
    }
}

bool ClearOfRoad(const FLayout& Course, const FVector& P)
{
    // Reserve entire paddock, stadium and bridge area. This is construction-only.
    if (FMath::Abs(P.X)<20500 && FMath::Abs(P.Y-GridY)<6800) return false;
    if (FMath::Abs(P.X+32100)<4450 && FMath::Abs(P.Y-GridY+4390)<2200) return false;
    if (FMath::Abs(P.X-15300)<4660 && FMath::Abs(P.Y-GridY-54400)<2350) return false;
    for (int32 I=0; I<Samples; I+=5)
        if (FVector::DistSquared2D(P,Course.Line[I])<FMath::Square(4870.)) return false;
    return true;
}
}

void Scenery(const FLayout& Course, FBatch& Land)
{
    Hills(Land);
    FRandomStream Seed(19427);
    // Staggered copses. Vary both the canopy and the species with the grove.
    for (int32 Group=0; Group<156; ++Group)
    {
        const double D=Seed.FRandRange(47700,59600);
        const FVector Root=Group<118 ? Valley+Out(Group*Tau/118.)*D :
            Valley+FVector(Seed.FRandRange(-38200,38200), Seed.FRandRange(-23000,23000),0);
        const bool bConifers=Seed.FRand()<.52;
        const double Canopy=Seed.FRandRange(1200,2300);
        for (int32 I=0; I<13; ++I)
        {
            const double Angle=Seed.FRand()*Tau;
            const FVector Place=Root+Out(Angle)*Seed.FRandRange(40,2640)+FVector(0,0,-18);
            if (ClearOfRoad(Course,Place))
                Tree(Land,Seed,Place,Canopy*Seed.FRandRange(.54f,1.1f),bConifers);
        }
    }
}
}
