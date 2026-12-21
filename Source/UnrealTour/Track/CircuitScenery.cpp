#include "CircuitScenery.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"

namespace TourCircuit
{
namespace
{
constexpr int32 Portal=806;
constexpr int32 ExitPortal=862;
const FVector Vertical(0,0,1);
const FLinearColor Limestone(.31f,.295f,.257f);
const FLinearColor Slate(.092f,.090f,.087f);

struct FCut
{
    int32 Start, End, Side;
    double Height;
};

constexpr FCut Cuts[]={
    {105,173,0,1920},
    {249,329,0,2580},
    {359,463,0,2710},
    {666,742,0,1980},
    {780,891,0,2490},
    {946,1027,1,1740},
    {1125,1203,1,1580},
};

// Fixed installation footprints in centimetres. Leave the service apron,
// access to the hangars, visitor marquees and control tower unobstructed.
double FacilityGap(const FVector& P)
{
    double Gap=10000.;
    auto Rect=[&](double X,double Y,double W,double H)
    {
        Gap=FMath::Min(Gap,FMath::Max(FMath::Abs(P.X-X)-W,FMath::Abs(P.Y-Y)-H));
    };
    Rect(0,-9600,17700,6400); Rect(-32100,-14500,4470,2250);
    Rect(15300,44900,4650,2300); Rect(7040,40400,1100,3600);
    Rect(-50800,0,4160,8400); Rect(52700,38250,4120,7870);
    Rect(40500,-4300,1840,2820); Rect(-7500,47100,5700,1750);
    Rect(-32700,24500,4050,1780); Rect(20500,-2400,5300,1780);
    Rect(0,42800,1270,1080);
    Rect(21100,13700,2560,14100);
    return Gap;
}

bool Reserved(const FVector& P) { return FacilityGap(P)<0; }

// One Nanite instance batch per species. All transforms are relative to the
// render mesh. No vegetation participates in collision or suspension traces.
struct FRoadside
{
    TArray<FTransform> Firs, Maples, Shrubs;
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

// A 5 m grid through the valley, stepping out to 22 m beyond the paddock.
// Stamp the signed clearance to the nearest arm of the circuit just once.
struct FValley
{
    static constexpr int32 Inner=130;
    static constexpr int32 Extent=196;
    static constexpr int32 Size=2*Extent+1;
    TArray<float> Clearance;
    TArray<bool> Bedrock;
    FBatch Hills;

    static int32 Index(int32 X,int32 Y) { return X+Extent+(Y+Extent)*Size; }
    static double Axis(int32 I)
    {
        return I*500.+FMath::Sign(I)*FMath::Max(0,FMath::Abs(I)-Inner)*1700.;
    }

    void Stamp(const FLayout& Course)
    {
        Clearance.Init(8000,Size*Size);
        Bedrock.Init(false,Size*Size);
        for (int32 I=0; I<Samples; ++I)
        {
            const FVector P=Course.At(I), Right=Course.Right(I);
            const double LeftW=BarrierAt(Course,I,0).Width, RightW=BarrierAt(Course,I,1).Width;
            int32 RockSide=0;
            for (const FCut& Cut : Cuts)
                if (I>=Cut.Start && I<=Cut.End) RockSide=Cut.Side*2-1;
            const int32 CentreX=FMath::RoundToInt(P.X/500.);
            const int32 CentreY=FMath::RoundToInt((P.Y-15000)/500.);
            for (int32 Y=CentreY-25; Y<=CentreY+25; ++Y)
                for (int32 X=CentreX-25; X<=CentreX+25; ++X)
                {
                    const FVector D=FVector(X*500.,Y*500.+15000.,0)-P;
                    const float Gap=float(D.Size()-((D|Right)>0 ? RightW : LeftW));
                    float& Nearest=Clearance[Index(X,Y)];
                    Nearest=FMath::Min(Nearest,Gap);
                    if (Gap<3450 && RockSide*(D|Right)>0.) Bedrock[Index(X,Y)]=true;
                }
        }
    }

    void Build(const FLayout& Course, FBatch& Trees, FRoadside& Wood)
    {
        Stamp(Course);
        // The original shelterbelts are crossed atlas quads. Keep the belts
        // outside the cuttings, omit cards now buried in exposed rock.
        int32 Write=0;
        for (int32 K=0; K<Trees.Indices.Num(); K+=6)
        {
            const int32 Base=Trees.Indices[K];
            const FVector P=(Trees.Points[Base]+Trees.Points[Base+1])*.5;
            if (Bedrock[Index(FMath::RoundToInt(P.X/500.),FMath::RoundToInt((P.Y-15000.)/500.))]) continue;
            for (int32 N=0; N<6; ++N) Trees.Indices[Write++]=Trees.Indices[K+N];
        }
        Trees.Indices.SetNum(Write);
        FRandomStream Rand(71043);
        for (int32 Y=-Extent; Y<=Extent; ++Y)
        for (int32 X=-Extent; X<=Extent; ++X)
        {
            const int32 K=Index(X,Y);
            const FVector2D XY(Axis(X),Axis(Y));
            FVector P(XY.X,XY.Y+15000,0);
            auto Noise=[&](double Scale) { return FMath::PerlinNoise2D(XY/Scale); };
            const double Rock=Noise(3160), Fold=Noise(10300);
            const double Gap=Clearance[K];
            const double Ramp=FMath::SmoothStep(840.,6600.,Gap);
            const double Valley=Ramp*(2320+Fold*1470+Rock*630+Noise(920)*217);
            // Two offset ridgelines with gullies and sharp crests. The near one
            // stays below the tree line, leaving the distant granite exposed.
            const double R=XY.Size();
            const double Near=FMath::SmoothStep(57800.,94100.,R)*(1.-FMath::SmoothStep(94100.,127000.,R));
            const double Far=FMath::SmoothStep(94700.,155000.,R)*(1.-FMath::SmoothStep(155000.,208000.,R));
            const double Crest=1.-FMath::Abs(Noise(17500));
            const double Peak=Near*(12600+Fold*6200+Noise(22700)*11900+Rock*2300)
                            + Far*(23100+Crest*19200+Noise(33900)*28400+Fold*9800+Rock*4820);
            const double Shoulder=FMath::SmoothStep(0.,3540.,FacilityGap(P));
            P.Z=Shoulder*(Valley+.74*Peak)-35;
            Hills.Points.Add(P);
            Hills.UVs.Emplace(P.X*.01,P.Y*.01);
            if (X==-Extent || Y==-Extent) continue;
            const FVector A=Hills.Points[K-Size-1], B=Hills.Points[K-1], C=Hills.Points[K-Size];
            if (FMath::Max(FMath::Max(A.Z,B.Z),FMath::Max(P.Z,C.Z))<-5.) continue;
            Hills.Indices.Append({K-Size-1,K-1,K,K-Size-1,K,K-Size});
            if (Bedrock[K] || Gap<1320 || R>100000 || P.Z>13000) continue;
            const bool Distant=Gap>4800;
            const double Density=R>65000 ? .88 : Distant ? .19 : .31;
            if (Rand.FRand()>Density+.26*Rock+.18*Fold) continue;
            const double U=Rand.FRandRange(.05,.95), V=Rand.FRandRange(.05,.95);
            // Follow exactly the same diagonal as the rendered triangle.
            FVector Root=A+(P-A)*FMath::Min(U,V)+(U>V ? C-A : B-A)*FMath::Abs(U-V);
            if (Reserved(Root)) continue;
            // Keep a shaft of open sky above the gallery's sunward clerestory.
            const FVector Local=Root-Course.At(Portal);
            if ((Local|Course.Along(Portal))>-2200 && (Local|Course.Along(Portal))<11700 &&
                (Local|Course.Right(Portal))>0 && (Local|Course.Right(Portal))<5500) continue;
            Root.Z=FMath::Max(Root.Z,-5.);
            const bool Pine=Rand.FRand()<.68+Fold*.26;
            const double H=Rand.FRandRange(1040,2550)*(Pine ? 1. : .69);
            // Continue the bend-three clearing up the sunward side of the hill.
            const FVector GapToBend=Root-Course.At(285);
            const FVector TowardsSun(-.695,.719,0);
            if ((GapToBend|TowardsSun)>0 && (GapToBend|TowardsSun)<5900 &&
                FMath::Abs((GapToBend^TowardsSun).Z)<1450) continue;
            if (Distant) Canopy(Trees,Rand,Root,H,Pine);
            else Wood.Plant(Root,H,Pine);
        }
        for (int32 Y=-Extent; Y<=Extent; ++Y)
        for (int32 X=-Extent; X<=Extent; ++X)
        {
            const int32 K=Index(X,Y);
            const FVector P=Hills.Points[K];
            const FVector DX=Hills.Points[K+(X<Extent)]-Hills.Points[K-(X>-Extent)];
            const FVector DY=Hills.Points[K+Size*(Y<Extent)]-Hills.Points[K-Size*(Y>-Extent)];
            const FVector N=(DX^DY).GetSafeNormal();
            const double High=FMath::SmoothStep(9500.,23100.,P.Z);
            const double Steep=1.-FMath::SmoothStep(.46,.88,N.Z);
            const FLinearColor Skirt=FMath::Lerp(FLinearColor(.079f,.117f,.035f),
                FLinearColor(.025f,.062f,.037f),float(FMath::SmoothStep(800.,5800.,P.Z)));
            const FLinearColor Stone=FMath::Lerp(Slate,FLinearColor(.26f,.254f,.249f),float(High));
            const FLinearColor Tint=FMath::Lerp(Skirt,Stone,float(FMath::Max(High,Steep)));
            Hills.Colors.Add((Tint*Rand.FRandRange(.78f,1.13f)).ToFColor(false));
            Hills.Normals.Add(N);
            Hills.Tangents.Emplace(DX.GetSafeNormal(),false);
        }
    }
};

// Lenses of fractured rock break up the regular lines of the bedding.
// Their back halves are embedded in the continuous wall.
void Outcrop(FBatch& Rock, FRandomStream& Rand, FVector Centre, double Scale, FVector Along)
{
    constexpr int32 Corners=8;
    FVector Rim[Corners], Next[Corners];
    const double Tilt=Rand.FRandRange(-.29,.29);
    const double Yaw=Rand.FRandRange(0,6);
    const FLinearColor Tone=Slate*Rand.FRandRange(.74f,1.38f);
    constexpr double Radii[]={.12,1.,.82,.12};
    constexpr double Lifts[]={-.47,-.16,.19,.42};
    for (int32 Layer=0; Layer<UE_ARRAY_COUNT(Radii); ++Layer)
    {
        for (int32 K=0; K<Corners; ++K)
        {
            const FVector V=Out(Yaw+Tau*K/Corners+.08*Layer)*Radii[Layer]*Rand.FRandRange(.83f,1.09f);
            // Elongate fractures along the bedding, keeping most of the
            // cross-section buried in the wall rather than standing proud.
            Next[K]=Centre+(V*.63+Along*(V|Along)*.86+
                Vertical*(Lifts[Layer]+Tilt*V.X+Rand.FRandRange(-.08,.08)))*Scale;
        }
        if (Layer==0 || Layer==UE_ARRAY_COUNT(Radii)-1)
        {
            for (int32 K=1; K<Corners-1; ++K)
            {
                const int32 A=Layer==0 ? K : K+1;
                const int32 B=Layer==0 ? K+1 : K;
                Rock.Quad(Next[0],Next[A],(Next[A]+Next[B])*.5,Next[B],Tone);
            }
        }
        if (Layer>0)
            for (int32 K=0; K<Corners; ++K)
            {
                const int32 J=(K+1)%Corners;
                Rock.Quad(Rim[J],Rim[K],Next[K],Next[J],Tone*(.57f+.18f*Layer));
            }
        for (int32 K=0; K<Corners; ++K) Rim[K]=Next[K];
    }
}

// Each profile doubles back into the slope. Both the strata and their
// recessed bedding planes share their exact endpoints with the next span.
void Cutting(const FLayout& Course, FBatch& Rock, FBatch& Concrete,
             int32 Start, int32 End, int32 Side, double SummitHeight)
{
    constexpr int32 Lifts=12;
    FRandomStream Rand(2635+Start);
    const int32 Sign=Side*2-1;
    FVector Prev[2*Lifts+3], Row[2*Lifts+3];
    for (int32 I=Start; I<=End; ++I)
    {
        const double Fade=FMath::SmoothStep(0.,10.,double(FMath::Min(I-Start,End-I)));
        const double Width=BarrierAt(Course,I,Side).Width;
        const double W=Width+800+100*FMath::Sin(.34*I);
        const double H=SummitHeight*Fade*(.90+.13*FMath::Sin(.21*I)+.19*FMath::Cos(.092*I));
        auto At=[&](double Depth,double Z)
        {
            return Course.Offset(I,Sign*(W+Depth),Z-55);
        };
        Row[0]=At(0,0);
        for (int32 K=0; K<Lifts; ++K)
        {
            const double T=(K+1.)/Lifts;
            const double Crack=FMath::PerlinNoise2D({I*.33,K*.52});
            const double D=H*(.29*T+.108*Crack)+39*FMath::Sin(I*.43+K);
            const double Z=H*(T+.042*Crack+.063*FMath::Sin(.115*I+.51*K)+.019*FMath::Sin(.63*I+.2*K));
            Row[2*K+1]=At(D,Z-H*.016);
            Row[2*K+2]=At(D+26+19*Crack,Z);
        }
        if (Fade>.48 && I%3!=0)
        {
            const int32 Level=2*Rand.RandRange(2,Lifts-1);
            Outcrop(Rock,Rand,Row[Level],FMath::Min(.18*H,double(Rand.FRandRange(145,375))),Course.Along(I));
        }
        Row[2*Lifts+1]=At(.43*H+260,H*.91);
        Row[2*Lifts+2]=At(.48*H+940,0);
        if (I>Start)
        {
            for (int32 K=0; K<2*Lifts+2; ++K)
            {
                const float Exposure=float(.9+.14*FMath::Sin(K*2.52)+.09*FMath::Cos(I*.4+K));
                const FLinearColor Tone=K>2*Lifts ? Turf*.61f : Slate*(Exposure*(K%2 ? .76f : 1.f));
                if (Side==0) Rock.Quad(Prev[K],Row[K],Row[K+1],Prev[K+1],Tone);
                else Rock.Quad(Row[K],Prev[K],Prev[K+1],Row[K+1],Tone);
            }
        }
        for (int32 K=0; K<2*Lifts+3; ++K) Prev[K]=Row[K];
        if (I==End || Fade<.35 || (I>=Portal && I<ExitPortal)) continue;
        if (I%2==0) Outcrop(Rock,Rand,At(-102,70),Rand.FRandRange(185,392),Course.Along(I));
        const FVector P=Course.Offset(I,Sign*(Width+265));
        const FVector Q=Course.Offset(I+1,Sign*(BarrierAt(Course,I+1,Side).Width+265));
        const FVector X=Q-P;
        const double Angle=FMath::Atan2(X.Y,X.X);
        const double Rise=FMath::Min(320.,.24*H);
        Concrete.Box((P+Q)*.5+Vertical*(Rise*.5-10),{X.Size()+3,86,Rise+30},Limestone*.71f,Angle);
        Concrete.Box((P+Q)*.5+Vertical*(Rise+15),{X.Size()+2,104,19},Limestone,Angle);
    }
}


void Gallery(const FLayout& Course, FBatch& Concrete, FBatch& Metal, FBatch& Paint, FBatch& Lamps)
{
    const FVector X=Course.Along(Portal), Y=Course.Right(Portal);
    const double Angle=FMath::Atan2(X.Y,X.X);
    const double Length=(ExitPortal-Portal)*Course.Spacing;
    auto Part=[&](FBatch& M,double U,double V,double H,FVector Size,FLinearColor Color)
    {
        M.Box(Course.At(Portal)+X*U+Y*V+Vertical*H,Size,Color,Angle);
    };
    // The original barriers and runoff remain intact. Portal clear width is
    // 40 m, soffit 8.4 m. Roof slots continue the daylight through the bend.
    Part(Concrete,Length*.5,-2130,498,{Length,205,1040},Limestone*.78f);
    Part(Concrete,Length*.5,-1610,1007,{Length,1130,108},Limestone);
    Part(Concrete,Length*.5,2030,946,{Length,297,140},Limestone*.89f);
    Part(Concrete,Length*.5,-2090,1089,{Length,310,85},Limestone);
    // The conduits run only along the solid wall.
    for (int32 H : {174,218,635})
        Part(Metal,Length*.5,-2012,H,{Length,27,24},Silver*.72f);
    for (int32 Side : {-1,1})
    {
        Part(Metal,Length*.5,Side*1920,1017,{Length,18,26},Silver);
        Part(Metal,Length*.5,Side*1840,861,{Length,28,32},Ink);
        Part(Paint,Length*.5,Side*1994,137,{Length,23,26},Gold);
    }
    for (int32 Bay=0; Bay<=18; ++Bay)
    {
        const double U=Length*Bay/18.;
        const bool End=Bay==0 || Bay==18;
        Part(Concrete,U,0,922,{End ? 274. : 163.,4480,149},Limestone);
        Part(Concrete,U,-2010,424,{113,114,852},Limestone*.86f);
        Part(Concrete,U,2110,431,{137,214,912},Limestone);
        Part(Concrete,U,2110,68,{164,250,165},Limestone*.67f);
        for (int32 S : {-1,1})
        {
            const FVector A=Course.At(Portal)+X*U+Y*(S*2040)+Vertical*598;
            Concrete.Beam(A,A-Y*(S*362)+Vertical*312,124,Limestone);
            Part(Paint,U,S*1996,238,{146,30,126},Ink);
            Part(Paint,U,S*1994,238,{149,34,79},Gold);
            Part(Lamps,U-72,S*1977,244,{12,24,35},FLinearColor(1.f,.42f,.07f));
            if (Bay%2==0)
                Part(Lamps,U,S*968,841,{47,209,13},FLinearColor(.89f,.87f,.74f));
        }
        if (End)
        {
            Part(Concrete,U,0,1098,{292,4550,220},Limestone*.82f);
            for (int32 S : {-1,1})
            {
                Part(Metal,U,S*1390,1209,{304,1720,32},Silver);
                for (int32 K=0; K<8; ++K)
                    Part(Paint,U,S*(2020-K*82),1068,{296,73,105},K%2 ? Ink : Gold);
            }
        }
    }
}

void Verges(const FLayout& Course, FRoadside& Wood)
{
    FRandomStream Rand(51735);
    for (int32 Side : {0,1})
    for (int32 I=87; I<Samples-93; ++I)
    {
        const int32 S=2*Side-1;
        const auto Barrier=BarrierAt(Course,I,Side);
        if (Barrier.Runoff>.03 || (I>=Portal-3 && I<=ExitPortal+4)) continue;
        const FVector P=Course.Offset(I,S*Barrier.Width,-8);
        if (Reserved(P)) continue;
        const double Grove=FMath::Sin(I*.093+Side*5)+.66*FMath::Cos(I*.18+Side);
        const FVector Away=Course.Right(I)*S;
        bool InCut=false;
        for (const FCut& Cut : Cuts)
            InCut|=Cut.Side==Side && I>=Cut.Start && I<=Cut.End;
        // Open a break in the tall trees opposite the cut on bend three.
        const bool Clearing=Side==1 && I>=268 && I<=294;
        if (!InCut && !Clearing && I%3==0 && Grove>-.54)
        {
            const FVector Root=P+Away*Rand.FRandRange(453,740);
            if (!Reserved(Root))
            {
                const bool Pine=Rand.FRand()<.63;
                Wood.Plant(Root,Rand.FRandRange(1450,2420)*(Pine ? 1. : .70),Pine);
            }
        }
        if (Grove<-.75 || InCut) continue;
        const FVector Foot=P+Away*Rand.FRandRange(230,435)+Course.Along(I)*Rand.FRandRange(-92,92);
        Wood.Plant(Foot,Rand.FRandRange(115,260),false);
    }
}

// Metre-scale box projection keeps aggregate consistent across horizontal
// slab tops, upright faces and the rolled steel section.
void SurfaceUV(FBatch& M)
{
    M.UVs.Reserve(M.Points.Num());
    for (int32 K=0; K<M.Points.Num(); ++K)
    {
        const FVector P=M.Points[K]*.01;
        const FVector N=M.Normals[K].GetAbs();
        M.UVs.Add(N.Z>.78 ? FVector2D(P.X,P.Y) : FVector2D(N.X>N.Y ? P.Y : P.X,P.Z));
    }
}

// The quads need independent UVs across projection seams. Blend their
// coincident corners without welding the charts or flattening ledges.
void WeatherRock(FBatch& Rock)
{
    struct FCorner
    {
        FVector Normal=FVector::ZeroVector;
        FLinearColor Tint=FLinearColor::Transparent;
        int32 Count=0;
    };
    SurfaceUV(Rock);
    TMap<FVector,FCorner> Corners;
    for (int32 K=0; K<Rock.Points.Num(); ++K)
    {
        FCorner& C=Corners.FindOrAdd(Rock.Points[K]);
        C.Normal+=Rock.Normals[K];
        C.Tint+=Rock.Colors[K].ReinterpretAsLinear();
        ++C.Count;
    }
    for (int32 K=0; K<Rock.Points.Num(); ++K)
    {
        const FCorner& C=Corners.FindChecked(Rock.Points[K]);
        FVector& N=Rock.Normals[K];
        N=FMath::Lerp(N,C.Normal.GetSafeNormal(),.74).GetSafeNormal();
        FVector& T=Rock.Tangents[K].TangentX;
        T=(T-N*(T|N)).GetSafeNormal();
        Rock.Colors[K]=FMath::Lerp(Rock.Colors[K].ReinterpretAsLinear(),C.Tint/C.Count,.84f).ToFColor(false);
    }
}
}

void Alpine(const FLayout& Course, UProceduralMeshComponent* Mesh, FBatch& Groves,
            FBatch& Trim, FBatch& Lights)
{
    auto Publish=[&](FBatch& Batch,int32 Section,const TCHAR* Path)
    {
        if (Batch.UVs.IsEmpty()) SurfaceUV(Batch);
        Batch.Publish(Mesh,false,Section);
        Mesh->SetMaterial(Section,LoadObject<UMaterialInterface>(nullptr,Path));
    };

    FBatch Rock, Concrete, Metal;
    FRoadside Wood;
    {
        FValley Valley;
        Valley.Build(Course,Groves,Wood);
        Publish(Valley.Hills,8,TEXT("/Game/Track/M_Highlands.M_Highlands"));
    }
    Verges(Course,Wood);
    Wood.Publish(Mesh);
    Armco(Course,Metal);
    for (const FCut& Cut : Cuts)
        Cutting(Course,Rock,Concrete,Cut.Start,Cut.End,Cut.Side,Cut.Height);
    Gallery(Course,Concrete,Metal,Trim,Lights);
    WeatherRock(Rock);
    Publish(Rock,9,TEXT("/Game/Track/M_Schist.M_Schist"));
    Publish(Concrete,10,TEXT("/Game/Track/M_Formwork.M_Formwork"));
    Publish(Metal,11,TEXT("/Game/Track/M_Armco.M_Armco"));
}
}
