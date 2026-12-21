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
    TArray<FTransform> Firs, Maples, Shrubs, Ledges, Folds;
    FRandomStream Variation{8349};

    void Plant(const FVector& Root, double Height, bool Pine)
    {
        const bool Bush=Height<350.;
        const double Scale=Height/1000.;
        const double Width=Scale*Variation.FRandRange(.78,1.17);
        const FRotator Rotation(0,Variation.FRandRange(-180.,180.),0);
        auto& Instances=Bush ? Shrubs : Pine ? Firs : Maples;
        Instances.Emplace(Rotation,Root,FVector(Width,Width,Scale));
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
        Batch(TEXT("/Game/Track/SM_ValleyMaple.SM_ValleyMaple"),Maples);
        Batch(TEXT("/Game/Track/SM_VergeShrub.SM_VergeShrub"),Shrubs);
        Batch(TEXT("/Game/Track/SM_SchistLedge.SM_SchistLedge"),Ledges);
        Batch(TEXT("/Game/Track/SM_SchistFold.SM_SchistFold"),Folds);
        UE_LOG(LogTemp,Display,TEXT("TOUR schist ledges=%d folds=%d"),Ledges.Num(),Folds.Num());
        UE_LOG(LogTemp,Display,TEXT("TOUR roadside fir=%d maple=%d shrub=%d"),Firs.Num(),Maples.Num(),Shrubs.Num());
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

}

void Countryside(UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& Groves)
{
    FRoadside Plants;
    FRandomStream Random(2024);
    for (const FVector& Root : TreeSites)
    {
        const double Height=Random.FRandRange(610,1540);
        if (Random.FRand()<.24)
        {
            Plants.Plant(Root,Height,Random.FRand()<.08);
            for (int32 I=-2; I<=2; ++I)
                Plants.Plant(Root+FVector(I*166,Random.FRandRange(-90,90),0),Random.FRandRange(115,265),false);
            if (Random.FRand()<.12)
                Plants.Ledges.Emplace(FRotator(0,Random.FRand()*360.,0),Root-FVector(0,0,62),FVector(.24,.28,.12));
        }
        else Canopy(Groves,Random,Root,Height,false);
    }
    // Alternating crops outside the airfield, shorter mown passes inside.
    for (int32 I=-84; I<84; ++I)
        for (int32 J=-200; J<200; ++J)
        {
            const double X=48000+I*2400.,Y=J*800.;
            const bool Infield=FMath::Abs(X-48000.)<91000. && FMath::Abs(Y)<68000.;
            const float Shade=Infield ? (J%2 ? .97f : 1.04f) : .76f+.1f*FMath::Abs((I/6+J/14)%6);
            const FLinearColor Crop=Infield ? FLinearColor(.091f,.144f,.046f) : Turf;
            Fields.Quad({X,Y,FieldHeight},{X,Y+800,FieldHeight},
                        {X+2400,Y+800,FieldHeight},{X+2400,Y,FieldHeight},Crop*Shade);
        }
    for (const auto& Point : Fields.Points) Fields.UVs.Emplace(Point.X*.01,Point.Y*.01);
    Plants.Publish(Scene);
}
}
