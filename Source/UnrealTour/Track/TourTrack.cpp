#include "TourTrack.h"
#include "Components/BoxComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#endif

namespace TourCircuit
{
constexpr double R = ATourTrack::Radius;
constexpr double Edge = ATourTrack::HalfWidth;
constexpr double Wall = 1750;
constexpr int32 Segments = 480;
constexpr double Tau = 2 * UE_DOUBLE_PI;

const FLinearColor Chalk(0.85f,0.85f,0.79f);
const FLinearColor Red(0.69f,0.034f,0.018f);
const FLinearColor Glass(0.025f,0.068f,0.084f);
const FLinearColor Ink(0.015f,0.022f,0.031f);
const FLinearColor Silver(0.4f,0.45f,0.49f);
const FLinearColor Jade(0.01f,0.33f,0.27f);

FVector Out(double Angle)
{
    return FVector(FMath::Sin(Angle), -FMath::Cos(Angle), 0);
}

// Batch each physical surface in one section. In particular, no actor per kerb or tree.
struct FBatch
{
    TArray<FVector> Points, Normals;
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

    void Publish(UProceduralMeshComponent* Mesh, bool bCollision) const
    {
        Mesh->CreateMeshSection(0,Points,Indices,Normals,{},Colors,Tangents,bCollision);
    }
};

void Pave(FBatch& Scene, FBatch& Rails)
{
    FRandomStream RNG(74631);
    for (int32 I = 0; I < Segments; ++I)
    {
        const FVector A = Out(I * Tau / Segments);
        const FVector B = Out(((I + 1) % Segments) * Tau / Segments);
        auto Band = [&](double L, double H, FLinearColor Color)
        {
            Scene.Quad(A*L,B*L,B*H,A*H,Color);
        };
        // A little rubber laid down in the two wheel paths.
        const FLinearColor Asphalt(0.104f,0.108f,0.114f);
        Band(R-65,R+65,Asphalt);
        for (int32 Side : {-1, 1})
        {
            auto Strip = [&](double From, double To, FLinearColor C)
            {
                const double L = R + Side*From;
                const double H = R + Side*To;
                Band(FMath::Min(L,H),FMath::Max(L,H),C);
            };
            Strip(65,99,Asphalt * RNG.FRandRange(.77f,.86f));
            Strip(99,Edge-16,Asphalt);
            Strip(Edge-16,Edge,Chalk);
            Strip(Edge,Edge+90,(I % 4 < 2) ? Red : Chalk);
            Strip(Edge+90,Edge+180,Jade);
            Strip(Edge+180,1320,FLinearColor(.155f,.16f,.16f));
            Strip(1320,Wall+25,FLinearColor(.119f,.198f,.058f) * ((I/4)%2 ? 1.f : .92f));

            // The camera can see the full bend over the inside wall.
            const double Rad = R + Side*Wall;
            const FVector P = (Side == 1 ? A : B) * Rad;
            const FVector Q = (Side == 1 ? B : A) * Rad;
            const FVector Up(0,0,Side == 1 ? 115 : 78);
            const FVector Depth = (A+B) * (Side*15.);
            const FLinearColor C = (I/8)%4 == 0 ? Jade : Silver;
            Rails.Quad(P-Up*.1,Q-Up*.1,Q+Up,P+Up,C);
            Rails.Quad(P+Up,Q+Up,Q+Up+Depth,P+Up+Depth,Chalk);
            Rails.Quad(Q+Depth,P+Depth,P+Depth+Up,Q+Depth+Up,C);
        }
    }

    // Paint only, never feed markings back to the suspension.
    for (int32 I = -15; I < 15; ++I)
    {
        for (int32 J = -1; J < 1; ++J)
        {
            Scene.Box({J*50.+25.,-R+I*50.+25.,.35},{50,50,.5},(I+J)%2 ? Chalk : Ink);
        }
    }

    // Two staggered rows of grid slots leading up to the timing line.
    for (int32 I = 1; I <= 12; ++I)
    {
        const double Angle = -I * 400. / R;
        const FVector Radial = Out(Angle);
        const FVector Lateral(-Radial.Y,Radial.X,0);
        const FVector Mark = Radial*(R+(I%2 ? 310 : -310)) + FVector(0,0,.4);
        Scene.Box(Mark,{12,260,.6},Chalk,Angle);
        for (int32 S : {-1,1})
            Scene.Box(Mark + Radial*(S*124) - Lateral*40,{80,12,.6},Chalk,Angle);
    }
}

void CircuitFurniture(FBatch& Scene)
{
    // Timing gantry, coloured start lamps and repeating black/white flag.
    for (int32 S : {-1,1})
    {
        Scene.Box({0,-R+S*(Wall+80),365},{130,110,730},Ink);
        Scene.Box({0,-R+S*(Wall+80),200},{146,125,380},Jade);
    }
    Scene.Box({0,-R,660},{122,3820,170},Ink);
    Scene.Box({0,-R,748},{132,3820,15},Jade);
    for (int32 I = -2; I <= 2; ++I)
    {
        Scene.Box({-66,-R+I*86,662},{12,75,100},Glass);
        Scene.Box({-75,-R+I*86,662},{9,51,50},FLinearColor(.09f,.95f,.30f));
    }
    for (int32 S : {-1,1})
        for (int32 I = 0; I < 20; ++I)
            Scene.Box({-64,-R+S*(525.+I*60),I%2 ? 628. : 688.},{8,60,60},Chalk);

    // Six braking references every 100 m, facing the approaching car.
    for (int32 I = 1; I <= 6; ++I)
    {
        const double A = I*10000. / R;
        const FVector Y = Out(A);
        const FVector X(-Y.Y,Y.X,0);
        const FVector P = Y*(R+Wall+34);
        Scene.Box(P+FVector(0,0,135),{12,12,270},Silver,A);
        Scene.Box(P+FVector(0,0,267),{16,260,127},Chalk,A);
        static constexpr uint8 Digits[] = {0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d};
        static constexpr int8 Offset[7][2] = {{0,44},{24,22},{24,-22},{0,-44},{-24,-22},{-24,22},{0,0}};
        for (int32 J = 0; J < 3; ++J)
            for (int32 K = 0; K < 7; ++K)
            {
                if (!(Digits[J == 0 ? I : 0] & (1 << K))) continue;
                const FVector Center = P - X*11 + Y*((1-J)*76 - Offset[K][0]) + FVector(0,0,267+Offset[K][1]);
                Scene.Box(Center,Offset[K][0] == 0 ? FVector(6,58,10) : FVector(6,10,44),Ink,A);
            }
    }

    // Glazed paddock with recessed garages, a shade canopy and balcony rails.
    auto Paddock = [&](double X,double Y,double Z,double W,double D,double H,FLinearColor C)
    {
        Scene.Box({X,-R-3000+Y,Z},{W,D,H},C);
    };
    Paddock(0,0,410,9000,1190,820,Glass);
    Paddock(0,0,245,9040,1210,490,Silver);
    for (int32 I = -7; I <= 7; ++I)
    {
        const int32 X = I*590;
        Paddock(X,620,199,490,38,394,Ink);
        Paddock(X,649,450,490,12,38,(I%2) ? Jade : Red);
        Paddock(X,612,665,18,37,320,Ink);
        Paddock(X,793,560,12,12,116,Silver);
    }
    Paddock(0,0,511,9180,1610,42,Chalk);
    Paddock(0,800,613,9180,12,12,Silver);
    Paddock(0,0,836,9280,1710,44,Chalk);
    Paddock(0,0,866,9290,1720,18,Jade);

    // A roofed grandstand opposite the paddock.
    for (int32 Row = 0; Row < 16; ++Row)
    {
        const double H = 95 + 39*Row;
        Scene.Box({0,R+2300+Row*84,H*.5},{7200,86,H},Silver);
        for (int32 Seat = 0; Seat < 108; ++Seat)
        {
            if ((Seat%18) < 2) continue;
            Scene.Box({-3440.+Seat*64,R+2315.+Row*84,H+23},{57,31,46},((Row+Seat/3)%8<5) ? Jade : Chalk);
        }
    }
    for (int32 I = -4; I <= 4; ++I)
        Scene.Box({I*865.,R+3720,540},{57,57,1080},Ink);
    Scene.Box({0,R+3000,1090},{7480,1780,65},Chalk);
    Scene.Box({0,R+2100,1090},{7480,27,55},Red);
}

void Landscape(FBatch& Scene)
{
    FRandomStream RNG(82347);
    Scene.Quad({-150000,150000,-2},{150000,150000,-2},{150000,-150000,-2},{-150000,-150000,-2},
        FLinearColor(.119f,.198f,.058f));

    // Distant rocky skyline with a second forested foothill layer.
    for (int32 Layer = 0; Layer < 2; ++Layer)
    {
        constexpr int32 Resolution = 384;
        const double Distance = Layer ? 94000 : 38000;
        auto Peak = [&](int32 I)
        {
            const double A = (I % Resolution)*Tau / Resolution;
            const FVector D = Out(A);
            const float Detail = FMath::PerlinNoise2D(FVector2D(D.X,D.Y)*35.);
            const double Scale = .79 + .25*FMath::Sin(A*5+Layer) + .13*FMath::Cos(A*12) + .33*Detail;
            return D*Distance + FVector(0,0,(Layer ? 28300. : 7200.)*Scale);
        };
        for (int32 I = 0; I < Resolution; ++I)
        {
            FVector A = Peak(I), B = Peak(I+1);
            const FVector BaseA(A.X*.63,A.Y*.63,-120);
            const FVector BaseB(B.X*.63,B.Y*.63,-120);
            const FVector MidA = FMath::Lerp(BaseA,A,.81);
            const FVector MidB = FMath::Lerp(BaseB,B,.81);
            const FLinearColor Rock = Layer ? FLinearColor(.24f,.26f,.27f) : FLinearColor(.049f,.105f,.066f);
            Scene.Quad(BaseA,BaseB,MidB,MidA,Rock);
            Scene.Quad(MidA,MidB,B,A,Layer && A.Z>23500 ? Chalk : Rock);
        }
    }

    // Reproducible clusters of conifers with layered crowns.
    for (int32 I = 0; I < 675; ++I)
    {
        const double Angle = RNG.FRandRange(0.f,float(Tau));
        const FVector Origin = Out(Angle)*RNG.FRandRange(16400.f,26000.f);
        const float Height = RNG.FRandRange(650.f,1950.f);
        Scene.Box(Origin+FVector(0,0,.16*Height),{38,38,.34*Height},FLinearColor(.078f,.054f,.031f));
        const FLinearColor Pine = FLinearColor(.032f,.092f,.043f)*RNG.FRandRange(.65f,1.49f);
        for (int32 Tier = 0; Tier < 3; ++Tier)
        {
            const FVector Foot = Origin + FVector(0,0,(.18 + Tier*.21)*Height);
            const FVector Crown = Foot + FVector(0,0,.42*Height);
            const double Width = (.23 - Tier*.045)*Height;
            for (int32 Face = 0; Face < 7; ++Face)
            {
                const FVector L = Out(Face*Tau/7 + Tier)*Width;
                const FVector H = Out((Face+1)*Tau/7 + Tier)*Width;
                Scene.Quad(Foot+H,Foot+L,Crown+L*.03,Crown+H*.03,Pine);
            }
        }
    }
}
} // namespace TourCircuit

ATourTrack::ATourTrack()
{
    PrimaryActorTick.bCanEverTick = false;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Origin"));
    RootComponent->SetMobility(EComponentMobility::Static);

    // One analytic contact plane for the entire track and runoff. Wheel traces
    // never hit the seams between individual render triangles or painted layers.
    Ground = CreateDefaultSubobject<UBoxComponent>(TEXT("ContactSurface"));
    Ground->SetupAttachment(RootComponent);
    Ground->SetMobility(EComponentMobility::Static);
    Ground->InitBoxExtent(FVector(16000,16000,100));
    Ground->SetRelativeLocation(FVector(0,0,-100));
    Ground->SetCollisionProfileName(TEXT("BlockAll"));
    Ground->SetGenerateOverlapEvents(false);

    LandscapeMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Circuit"));
    LandscapeMesh->SetupAttachment(RootComponent);
    LandscapeMesh->SetMobility(EComponentMobility::Static);
    LandscapeMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Guardrails = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Armco"));
    Guardrails->SetupAttachment(RootComponent);
    Guardrails->SetMobility(EComponentMobility::Static);
    Guardrails->SetCollisionProfileName(TEXT("BlockAll"));
    Guardrails->SetGenerateOverlapEvents(false);
    Guardrails->bUseComplexAsSimpleCollision = true;
    Guardrails->bUseAsyncCooking = false;

    auto* Sun = CreateDefaultSubobject<UDirectionalLightComponent>(TEXT("AfternoonSun"));
    Sun->SetupAttachment(RootComponent);
    Sun->SetMobility(EComponentMobility::Movable);
    Sun->SetRelativeRotation(FRotator(-31,-48,0));
    Sun->SetAtmosphereSunLight(true);
    Sun->SetLightColor(FLinearColor(1.f,.891f,.732f));
    Sun->SetIntensity(9.8f);
    Sun->SetDynamicShadowDistanceMovableLight(17000.f);
    Sun->SetDynamicShadowCascades(4);

    auto* Air = CreateDefaultSubobject<USkyAtmosphereComponent>(TEXT("Atmosphere"));
    Air->SetupAttachment(RootComponent);
    auto* Sky = CreateDefaultSubobject<USkyLightComponent>(TEXT("Ambient"));
    Sky->SetupAttachment(RootComponent);
    Sky->SetMobility(EComponentMobility::Movable);
    Sky->SetRealTimeCapture(true);
    Sky->SetIntensity(1.5f);
    Sky->SetLowerHemisphereColor(FLinearColor(.053f,.061f,.049f));
    auto* Fog = CreateDefaultSubobject<UExponentialHeightFogComponent>(TEXT("ValleyHaze"));
    Fog->SetupAttachment(RootComponent);
    Fog->SetFogDensity(.013f);
    Fog->SetStartDistance(8000);
    Fog->SetFogInscatteringColor(FLinearColor(.31f,.45f,.62f));
}

void ATourTrack::PostInitializeComponents()
{
    Super::PostInitializeComponents();
    using namespace TourCircuit;
    UMaterialInterface* Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Track.M_Track"));
    if (!Surface)
        Surface = LoadObject<UMaterialInterface>(nullptr,TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    LandscapeMesh->SetMaterial(0,Surface);
    Guardrails->SetMaterial(0,Surface);

    FBatch Scene, Rails;
    Pave(Scene,Rails);
    CircuitFurniture(Scene);
    Landscape(Scene);
    Scene.Publish(LandscapeMesh,false);
    Rails.Publish(Guardrails,true);
}

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCircuitTest, "UnrealTour.Track.Skidpad",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCircuitTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    FBatch Road, Rails;
    Pave(Road,Rails);

    TestTrue(TEXT("Grid is on negative Y"),(Out(0)*R).Equals(FVector(0,-10000,0)));
    TestTrue(TEXT("First turn is toward positive X"),Out(Tau/Segments).X > 0);
    TestEqual(TEXT("Both barriers span the full circle"),Rails.Points.Num(),Segments*2*3*4);
    for (int32 Side = 0; Side < 2; ++Side)
    {
        // Verify the track-facing panels form a closed loop with inward normals.
        const int32 Sign = Side ? 1 : -1;
        for (int32 I = 0; I < Segments; ++I)
        {
            const int32 Index = (2*I + Side)*12;
            const int32 Next = (2*((I+1)%Segments) + Side)*12;
            const FVector End = Rails.Points[Index+Side];
            const FVector Start = Rails.Points[Next+1-Side];
            if (!End.Equals(Start) || (End | Rails.Normals[Index])*Sign >= 0 ||
                !FMath::IsNearlyEqual(End.Size2D(),R+Wall*Sign,.01))
            {
                AddError(FString::Printf(TEXT("Invalid panel on side %d segment %d"),Sign,I));
                return false;
            }
        }
    }
    return true;
}
#endif
