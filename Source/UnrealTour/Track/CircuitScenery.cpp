#include "CircuitScenery.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"

namespace TourCircuit
{
namespace
{
const FVector Vertical(0,0,1);
struct FRoadside
{
    TArray<FTransform> Firs, Beeches, Oaks, OldOaks, Shrubs, Ledges, Folds;
    FRandomStream Variation{8349};

    // Species: 0 beech, 1 English oak (young spreading crown), 2 old oak.
    void Plant(const FVector& Root, double Height, bool Pine, int32 Species = 0)
    {
        const bool Bush=Height<350.;
        const double Scale=Height/1000.;
        const double Width=Scale*Variation.FRandRange(.78,1.17);
        const FRotator Rotation(0,Variation.FRandRange(-180.,180.),0);
        if (Bush) Shrubs.Emplace(Rotation,Root,FVector(Width,Width,Scale));
        else if (Pine) Firs.Emplace(Rotation,Root,FVector(Width,Width,Scale));
        else
        {
            auto& Broadleaf=Species==1 ? Oaks : Species==2 ? OldOaks : Beeches;
            Broadleaf.Emplace(Rotation,Root,FVector(Width,Width,Scale));
        }
    }

    void Publish(UProceduralMeshComponent* Parent) const
    {
        auto Batch=[Parent](const TCHAR* Path,const TArray<FTransform>& Transforms)
        {
            UStaticMesh* Asset=LoadObject<UStaticMesh>(nullptr,Path);
            if (!ensure(Asset) || Transforms.IsEmpty()) return;
            auto* Component=NewObject<UInstancedStaticMeshComponent>(Parent->GetOwner());
            Component->SetMobility(EComponentMobility::Static);
            Component->SetupAttachment(Parent);
            Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Component->SetGenerateOverlapEvents(false);
            Component->SetCanEverAffectNavigation(false);
            Component->SetStaticMesh(Asset);
            Component->AddInstances(Transforms,false,false,false);
            Component->RegisterComponent();
        };
        Batch(TEXT("/Game/Track/SM_AlpineFir.SM_AlpineFir"),Firs);
        Batch(TEXT("/Game/Track/SM_EnglishBeech.SM_EnglishBeech"),Beeches);
        Batch(TEXT("/Game/Track/SM_EnglishOak.SM_EnglishOak"),Oaks);
        Batch(TEXT("/Game/Track/SM_OldOak.SM_OldOak"),OldOaks);
        Batch(TEXT("/Game/Track/SM_VergeShrub.SM_VergeShrub"),Shrubs);
        Batch(TEXT("/Game/Track/SM_SchistLedge.SM_SchistLedge"),Ledges);
        Batch(TEXT("/Game/Track/SM_SchistFold.SM_SchistFold"),Folds);
        UE_LOG(LogTemp,Display,TEXT("TOUR schist ledges=%d folds=%d"),Ledges.Num(),Folds.Num());
        UE_LOG(LogTemp,Display,TEXT("TOUR roadside fir=%d beech=%d oak=%d oldOak=%d shrub=%d"),
               Firs.Num(),Beeches.Num(),Oaks.Num(),OldOaks.Num(),Shrubs.Num());
    }
};

// Crossed atlas silhouettes for the distant forest only.
void Canopy(FBatch& Leaves, FRandomStream& Rand, FVector Root, double Height, bool Pine)
{
    const double Yaw=Rand.FRand()*Tau;
    const double Width=Height*(Pine ? Rand.FRandRange(.43,.71) : Rand.FRandRange(.78,1.12));
    const FVector Lean=Out(Yaw)*Height*Rand.FRandRange(-.045,.045);
    const float Shade=Rand.FRandRange(.69f,1.f);
    const FLinearColor Tone=FLinearColor(Rand.FRandRange(.64f,1.f),1.f,Rand.FRandRange(.72f,1.f))*Shade;
    constexpr int32 Cards=2;
    for (int32 J=0; J<Cards; ++J)
    {
        const FVector Axis=Out(Yaw+J*UE_DOUBLE_PI/Cards);
        const FVector Half=Axis*Width*Rand.FRandRange(.43,.55);
        const FVector Crown=Vertical*(Height*(J ? Rand.FRandRange(.77f,.97f) : 1.))+Lean;
        const FVector P=Root-Vertical*(Height*.047);
        const int32 K=Leaves.Points.Num();
        Leaves.Quad(P-Half,P+Half,P+Half+Crown,P-Half+Crown,Tone);
        double U=Rand.FRand()<.5f ? .004 : .504;
        double R=U+.492;
        if (J%2) Swap(U,R);
        const double V=Pine ? .004 : .504;
        Leaves.UVs.Append({{U,V+.492},{R,V+.492},{R,V},{U,V}});
        const FVector Face=Leaves.Normals[K];
        for (int32 L=0; L<4; ++L)
        {
            const double Side=L==1 || L==2 ? 1. : -1.;
            Leaves.Normals[K+L]=(Face*.38+Axis*(.63*Side)+Vertical*(L<2 ? .24 : 1.)).GetSafeNormal();
            if (L<2) Leaves.Colors[K+L]=(Tone*.46f).ToFColor(false);
        }
    }
}

// English lowland parkland around the circuit that opens onto a patchwork of
// hedged fields and gentle clay-ridge swells. All heights stay at the flat
// physics plane within 300 m of the centreline so venue props and the
// drivable corridor are untouched.
struct FCountryside
{
    const FLayout& Course;
    FBox2D Bounds;
    explicit FCountryside(const FLayout& In) : Course(In)
    {
        FVector2D Lo(TNumericLimits<double>::Max(),TNumericLimits<double>::Max());
        FVector2D Hi(-TNumericLimits<double>::Max(),-TNumericLimits<double>::Max());
        for (const FVector& P : Course.Line)
        {
            Lo=FVector2D::Min(Lo,FVector2D(P.X,P.Y));
            Hi=FVector2D::Max(Hi,FVector2D(P.X,P.Y));
        }
        Bounds=FBox2D(Lo,Hi);
    }

    bool Inside(double X,double Y) const
    {
        if (!Bounds.IsInside(FVector2D(X,Y))) return false;
        bool bIn=false;
        for (int32 I=0,J=Samples-1; I<Samples; J=I++)
        {
            const FVector& A=Course.Line[I];
            const FVector& B=Course.Line[J];
            if ((A.Y>Y)!=(B.Y>Y) && X<(B.X-A.X)*(Y-A.Y)/(B.Y-A.Y)+A.X) bIn=!bIn;
        }
        return bIn;
    }

    double Distance(double X,double Y) const
    {
        double Best=TNumericLimits<double>::Max();
        for (int32 I=0; I<Samples; I+=4)
        {
            const double DX=X-Course.Line[I].X,DY=Y-Course.Line[I].Y;
            Best=FMath::Min(Best,DX*DX+DY*DY);
        }
        return FMath::Sqrt(Best);
    }

    // 1 = mown racecourse turf, 0 = hedged farmland.
    double TurfFactor(double X,double Y,double Dist,bool bInside) const
    {
        if (bInside) return 1.;
        return 1.-FMath::SmoothStep(14500.,25000.,Dist);
    }

    // Height above the flat physics plane (cm).
    double Rise(double X,double Y,double Dist,bool bInside) const
    {
        if (bInside || Dist<30000.) return 0.;
        const double Far=FMath::SmoothStep(30000.,120000.,Dist);
        const double Swell=FMath::PerlinNoise2D(FVector2D(X/47000.,Y/47000.));
        const double Detail=FMath::PerlinNoise2D(FVector2D(X/17000.+3.1,Y/17000.+7.7));
        const double Long=FMath::PerlinNoise2D(FVector2D(X/33000.+11.3,Y/33000.+5.9));
        const double H=Far*(620.+560.*Swell+300.*Detail)
            +FMath::SmoothStep(55000.,150000.,Dist)*(240.*Long+180.);
        return FMath::Max(0.,H);
    }
};

void Terrain(const FCountryside& Land, FBatch& Fields)
{
    constexpr double X0=-160000.,X1=250000.,Y0=-160000.,Y1=160000.;
    constexpr double Cell=2000.;
    constexpr int32 NX=int32((X1-X0)/Cell);
    constexpr int32 NY=int32((Y1-Y0)/Cell);
    TArray<double> Z,Mask;
    Z.SetNumUninitialized((NX+1)*(NY+1));
    Mask.SetNumUninitialized((NX+1)*(NY+1));
    for (int32 Iy=0; Iy<=NY; ++Iy)
    {
        for (int32 Ix=0; Ix<=NX; ++Ix)
        {
            const double X=X0+Ix*Cell,Y=Y0+Iy*Cell;
            const bool bIn=Land.Inside(X,Y);
            const double Dist=bIn ? 0. : Land.Distance(X,Y);
            const int32 K=Iy*(NX+1)+Ix;
            Z[K]=FieldHeight+Land.Rise(X,Y,Dist,bIn);
            Mask[K]=Land.TurfFactor(X,Y,Dist,bIn);
        }
    }
    const int32 Base=Fields.Points.Num();
    Fields.Points.Reserve(Base+(NX+1)*(NY+1));
    Fields.Normals.Reserve(Base+(NX+1)*(NY+1));
    Fields.Tangents.Reserve(Base+(NX+1)*(NY+1));
    Fields.Colors.Reserve(Base+(NX+1)*(NY+1));
    Fields.UVs.Reserve(Base+(NX+1)*(NY+1));
    Fields.UV1.Reserve(Base+(NX+1)*(NY+1));
    for (int32 Iy=0; Iy<=NY; ++Iy)
    {
        for (int32 Ix=0; Ix<=NX; ++Ix)
        {
            const int32 K=Iy*(NX+1)+Ix;
            const double X=X0+Ix*Cell,Y=Y0+Iy*Cell;
            const double XL=Z[Iy*(NX+1)+FMath::Max(Ix-1,0)],XR=Z[Iy*(NX+1)+FMath::Min(Ix+1,NX)];
            const double YD=Z[FMath::Max(Iy-1,0)*(NX+1)+Ix],YU=Z[FMath::Min(Iy+1,NY)*(NX+1)+Ix];
            const FVector N=FVector(-(XR-XL)/(2.*Cell),-(YU-YD)/(2.*Cell),1.).GetSafeNormal();
            // Soft organic brightness variation in the mown parkland turf; the
            // material supplies the field palette and hedgerows from world UVs.
            const FVector2D XY(X,Y);
            const double Tone=1.+.07*FMath::PerlinNoise2D(XY/9100.)+.035*FMath::PerlinNoise2D(XY/2900.+5.3);
            Fields.Points.Emplace(X,Y,Z[K]);
            Fields.Normals.Add(N);
            Fields.Tangents.Emplace(FVector::ForwardVector,false);
            Fields.Colors.Add((Turf*float(Tone)).ToFColor(false));
            Fields.UVs.Emplace(X*.01,Y*.01);
            Fields.UV1.Emplace(Mask[K],0.);
            if (Ix>0 && Iy>0)
            {
                const int32 A=K-(NX+1)-1,B=K-(NX+1),C=K,D=K-1;
                // Clockwise from above (UE front face) so the single-sided
                // M_Verge terrain is visible from the air and the road.
                Fields.Indices.Append({A,C,B,A,D,C});
            }
        }
    }
}
}

void Countryside(const FLayout& Course, UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& Groves)
{
    const FCountryside Land(Course);
    Terrain(Land,Fields);
    FRoadside Plants;
    FRandomStream Random(2024);
    for (const FVector& Site : TreeSites)
    {
        const bool bIn=Land.Inside(Site.X,Site.Y);
        const double Dist=bIn ? 0. : Land.Distance(Site.X,Site.Y);
        const FVector Root(Site.X,Site.Y,FieldHeight+Land.Rise(Site.X,Site.Y,Dist,bIn)-5.);
        const double Height=Random.FRandRange(610,1540);
        if (Random.FRand()<.24)
        {
            const bool bPine=Random.FRand()<.08;
            // English parkland mix: beech hedgerow trees, spreading oaks and a
            // few dense old oaks; the high-poly oak is kept to ~10% of sites.
            int32 Species=0;
            if (!bPine)
            {
                const double Pick=Random.FRand();
                Species=Pick<.10 ? 1 : Pick<.50 ? 2 : 0;
            }
            Plants.Plant(Root,Height,bPine,Species);
            for (int32 I=-2; I<=2; ++I)
                Plants.Plant(Root+FVector(I*166,Random.FRandRange(-90,90),0),Random.FRandRange(115,265),false);
            if (Random.FRand()<.12)
                Plants.Ledges.Emplace(FRotator(0,Random.FRand()*360.,0),Root-FVector(0,0,62),FVector(.24,.28,.12));
        }
        else Canopy(Groves,Random,Root,Height,false);
    }
    Plants.Publish(Scene);
}
}
