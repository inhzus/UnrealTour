#include "CircuitMesh.h"
#include "TourTrackSceneryCommon.h"

namespace TourCircuit
{
namespace
{
const FVector AerodromeCentre(0,15200,0);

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
        Land.Beam(Foot,Foot+Shift*.39+Z*.39,Height*.02,TrackPalette::BarkTrunkBrown);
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

// One continuous field. Keep the apron flat, with a shallow rise beyond the perimeter.
void Meadow(FBatch& Land)
{
    constexpr int32 Count=144;
    const int32 Base=Land.Points.Num();
    for (int32 I=0; I<=Count; ++I)
    {
        for (int32 J=0; J<=Count; ++J)
        {
            FVector Position=AerodromeCentre+FVector((J-Count/2)*1750.,(I-Count/2)*1750.,-5.);
            const FVector2D XY(Position.X,Position.Y);
            const double Swale=FMath::PerlinNoise2D(XY/5350.);
            const double Patch=FMath::PerlinNoise2D(XY/1375.);
            const double Rise=FMath::SmoothStep(56200.,108000.,FVector::Distance(Position,AerodromeCentre));
            Position.Z+=Rise*(1750.+1700.*FMath::PerlinNoise2D(XY/28600.));
            const FLinearColor Tone=Turf*float(.94+Swale*.145+Patch*.096+Rise*.12);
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
    // Blender hangars and visitor areas, including a canopy-width buffer.
    if (P.X < -46400 && FMath::Abs(P.Y)<8600) return false;
    if (P.X > 48000 && P.Y>30200 && P.Y<46400) return false;
    if (FMath::Abs(P.X-40500)<2100 && FMath::Abs(P.Y+4300)<3700) return false;
    if (FMath::Abs(P.X+7500)<5800 && FMath::Abs(P.Y-47100)<2200) return false;
    if (FMath::Abs(P.X+32700)<4400 && FMath::Abs(P.Y-24500)<2200) return false;
    for (int32 I=0; I<Samples; I+=5)
        if (FVector::DistSquared2D(P,Course.Line[I])<FMath::Square(4870.)) return false;
    return true;
}
}

void Scenery(const FLayout& Course, FBatch& Land, FBatch& Leaves)
{
    Meadow(Land);
    FRandomStream Seed(19427);
    // Shelterbelts around the outside of the aerodrome. Leave long views
    // across the infield and gaps for the hangars at both ends.
    for (int32 Row=0; Row<36; ++Row)
    {
        const double Angle=Row*Tau/36.;
        const FVector Axis=Out(Angle);
        const FVector Root=AerodromeCentre+Axis*Seed.FRandRange(50900,54400);
        const int32 Count=Seed.RandRange(14,46);
        const float Height=Seed.FRandRange(740,1470);
        for (int32 J=0; J<Count; ++J)
        {
            const FVector P=Root+(Axis^FVector::UpVector)*((J-Count*.5)*200.)
                +Axis*Seed.FRandRange(-670,670)-FVector(0,0,12);
            if (!ClearOfRoad(Course,P)) continue;
            Tree(Leaves,Land,Seed,P,Height*Seed.FRandRange(.55f,1.17f),Row%9==0,true);
        }
    }
    // Low hedgerows with occasional mature broadleaf trees.
    for (int32 Row=0; Row<12; ++Row)
    {
        const FVector Axis=Out(Row*Tau/12.);
        const FVector Root=AerodromeCentre+Axis*Seed.FRandRange(36000,45200);
        for (int32 J=-36; J<=36; ++J)
        {
            const FVector P=Root+(Axis^FVector::UpVector)*(J*204.)+Axis*Seed.FRandRange(-120,120)-FVector(0,0,10);
            if (!ClearOfRoad(Course,P)) continue;
            const bool Tall=Seed.FRand()<.1;
            Tree(Leaves,Land,Seed,P,Tall ? Seed.FRandRange(765,1280) : Seed.FRandRange(285,540),false,!Tall);
        }
    }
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
