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
    constexpr int32 Slices=832;
    constexpr int32 Rings=89;
    const int32 Base=Land.Points.Num();
    for (int32 I=0; I<Rings; ++I)
    {
        const double Ring=I*.5;
        const double D=53100+Ring*1450.+Ring*Ring*69.;
        for (int32 J=0; J<Slices; ++J)
        {
            const FVector XY=Out(J*Tau/Slices)*D;
            const FVector2D V(XY.X,XY.Y);
            auto Noise=[V](double Scale){ return FMath::PerlinNoise2D(V/Scale); };
            const double Ridge=1.-FMath::Abs(Noise(12300));
            const double Fold=Noise(29500)*.53+(Ridge-.76)*.36+Noise(5900)*.11+Noise(2500)*.046;
            const double A=(D-81200)/19500;
            const double B=(D-130000)/26000;
            const double C=(D-216000)/45000;
            const double Height=(FMath::Exp(-A*A)*5030+FMath::Exp(-B*B)*13300+FMath::Exp(-C*C)*25700)
                * (1+Fold) * FMath::SmoothStep(53100.,70000.,D) - 74;
            const int32 K=Land.Points.Add(Valley+XY+FVector(0,0,Height));
            const double Forest=FMath::SmoothStep(6900.,16000.,Height+Fold*5600);
            FLinearColor Color=FMath::Lerp(FLinearColor(.054f,.124f,.066f),FLinearColor(.19f,.215f,.249f),Forest);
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


// Three crossed layers per canopy. Their normals bend outward and up so the
// crowns keep a round volume as the driver circles the grove.
void Tree(FBatch& Leaves, FBatch& Land, FRandomStream& Seed, FVector Foot,
          double Height, bool bPine, bool bDistant=false)
{
    const FVector Z=FVector::UpVector*Height;
    const double Heading=Seed.FRand()*Tau;
    const FVector Shift=Out(Heading)*Height*Seed.FRandRange(-.058f,.058f);
    const double Width=Height*(bPine ? Seed.FRandRange(.39f,.75f) : Seed.FRandRange(.76f,1.19f));
    if (!bDistant)
        Land.Beam(Foot,Foot+Shift*.39+Z*.39,Height*.02,FLinearColor(.047f,.031f,.016f));
    const float Tone=Seed.FRandRange(.69f,.99f);
    const bool GoldLeaf=!bPine && Seed.FRand()<.085;
    const FLinearColor Tint(Tone*(GoldLeaf ? 1.58f : Seed.FRandRange(.68f,1.f)),
        Tone*(GoldLeaf ? .76f : 1.f),Tone*Seed.FRandRange(.58f,.95f));
    const int32 Cards=bDistant ? 2 : 3;
    for (int32 J=0; J<Cards; ++J)
    {
        const FVector X=Out(Heading+J*UE_DOUBLE_PI/Cards);
        const FVector Half=X*Width*Seed.FRandRange(.42f,.58f);
        const FVector Crown=Shift+Z*(J==0 ? 1. : Seed.FRandRange(.8f,.99f));
        const FVector Base=Foot-Z*.04;
        const int32 Start=Leaves.Points.Num();
        Leaves.Quad(Base-Half, Base+Half, Base+Half+Crown, Base-Half+Crown, Tint);
        const double U=Seed.FRand()<.5 ? .004 : .504;
        const double V=bPine ? .004 : .504;
        const double L=U+(J%2 ? .492 : 0.);
        const double R=U+(J%2 ? 0. : .492);
        Leaves.UVs.Append({FVector2D(L,V+.492),FVector2D(R,V+.492),FVector2D(R,V),FVector2D(L,V)});
        const FVector Front=Leaves.Normals[Start];
        for (int32 K=0; K<4; ++K)
        {
            const double Sign=K==1 || K==2 ? 1. : -1.;
            Leaves.Normals[Start+K]=(Front*.57+X*(Sign*.82)+FVector::UpVector*(K<2 ? .04 : .92)).GetSafeNormal();
            if (K<2) Leaves.Colors[Start+K]=(Tint*.49f).ToFColor(false);
        }
    }
}

// Cut turf at the venue gives way to patches of meadow around the wooded slopes.
void Meadow(FBatch& Land)
{
    constexpr int32 Count=150;
    const int32 Base=Land.Points.Num();
    for (int32 I=0; I<=Count; ++I)
    {
        for (int32 J=0; J<=Count; ++J)
        {
            const FVector Position=Valley+FVector((J-Count/2)*900.,(I-Count/2)*900.,-5.);
            const FVector2D XY(Position.X,Position.Y);
            const double Swale=FMath::PerlinNoise2D(XY/5350.);
            const double Patch=FMath::PerlinNoise2D(XY/1375.);
            const FLinearColor Tone=Turf*float(.927+Swale*.145+Patch*.096);
            Land.Colors.Add(Tone.ToFColor(false));
            const int32 K=Land.Points.Add(Position);
            Land.Normals.Add(FVector::UpVector);
            Land.Tangents.Emplace(FVector::ForwardVector,false);
            if (I>0 && J>0)
                Land.Indices.Append({K-Count-2,K-1,K,K-Count-2,K,K-Count-1});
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

void Scenery(const FLayout& Course, FBatch& Land, FBatch& Leaves)
{
    const int32 TerrainStart=Land.Points.Num();
    Hills(Land);
    FRandomStream Seed(19427);
    // These samples lie on the height field itself. Distant treelines break up
    // its silhouette and conceal the transition from the meadow to the hills.
    const int32 TerrainPoints=Land.Points.Num();
    for (int32 Index=TerrainStart; Index<TerrainPoints; ++Index)
    {
        const FVector Point=Land.Points[Index];
        if (Point.Z<0 || Point.Z>8200 || Seed.FRand()>.38f) continue;
        const FVector2D XY(Point.X,Point.Y);
        if (FMath::PerlinNoise2D(XY/6250.)<-.16) continue;
        const FVector N=Land.Normals[Index];
        const FVector Jitter=FVector::VectorPlaneProject(Out(Seed.FRand()*Tau)*285,N);
        Tree(Leaves,Land,Seed,Point+Jitter-FVector(0,0,120),Seed.FRandRange(690,1690),true,true);
        if (Seed.FRand()<.58)
        {
            // Follow the hill tangent instead of placing the companion tree
            // at the same elevation on a steep slope.
            const FVector Shift=FVector::VectorPlaneProject(Out(Seed.FRand()*Tau)*613,N);
            Tree(Leaves,Land,Seed,Point+Shift-FVector(0,0,170),Seed.FRandRange(570,1220),true,true);
        }
    }
    Meadow(Land);
    // Staggered copses. Vary both the canopy and the species with the grove.
    for (int32 Group=0; Group<298; ++Group)
    {
        const double D=Seed.FRandRange(46900,55600);
        const FVector Root=Group<184 ? Valley+Out(Group*Tau/184.)*D :
            Valley+FVector(Seed.FRandRange(-40500,40500), Seed.FRandRange(-24800,24800),0);
        const bool bConifers=Seed.FRand()<.57;
        const double Canopy=Seed.FRandRange(890,1710);
        for (int32 I=0; I<16; ++I)
        {
            const double Angle=Seed.FRand()*Tau;
            const FVector Place=Root+Out(Angle)*Seed.FRandRange(40,2780)+FVector(0,0,-8);
            if (!ClearOfRoad(Course,Place)) continue;
            const double Height=Canopy*Seed.FRandRange(.52f,1.13f);
            Tree(Leaves,Land,Seed,Place,Height,bConifers);
            if (Seed.FRand()<.67)
                Tree(Leaves,Land,Seed,Place+Out(Angle)*233,Height*Seed.FRandRange(.18f,.39f),false,true);
        }
    }

    // The whole valley shares a metre-scale projection. Interpolate elevation
    // and the vertical component of the smooth normal for snow and rock cover.
    Land.UVs.Reserve(Land.Points.Num());
    Land.UV1.Reserve(Land.Points.Num());
    for (int32 K=0; K<Land.Points.Num(); ++K)
    {
        const FVector& P=Land.Points[K];
        Land.UVs.Emplace(P.X*.01,P.Y*.01);
        Land.UV1.Emplace(P.Z*.01,Land.Normals[K].Z);
    }
}
}
