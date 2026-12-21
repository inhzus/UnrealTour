#include "CircuitLayout.h"

namespace TourCircuit
{
struct FSurveyRow { double X,Y,HalfWidth,LeftWall,RightWall; };
static constexpr FSurveyRow Survey[] = {
#include "Silverstone.inl"
};
static_assert(UE_ARRAY_COUNT(Survey)==Samples);

double FLayout::Width(int32 I) { return Survey[(I+Samples)%Samples].HalfWidth; }
double FLayout::Wall(int32 I,int32 Side)
{
    const auto& Row=Survey[(I+Samples)%Samples];
    return Side ? Row.RightWall : Row.LeftWall;
}

FLayout::FLayout()
{
    Spacing=589100./Samples;
    Line.Reserve(Samples);
    for (const auto& Row : Survey) Line.Emplace(Row.X,Row.Y,0);
    // Measured approach and release windows in metres. The tightest
    // local radius governs braking even on compound, changing-radius turns.
    auto Turn=[this](double Start,double End,int32 Sign)
    {
        double Curvature=0;
        for (int32 I=Sample(Start*100); I<=Sample(End*100); ++I)
        {
            const double K=(Along(I+4)-Along(I-4)).Size()/(8*Spacing);
            Curvature=FMath::Max(Curvature,K);
        }
        Bends.Add({Start*100,End*100,Sign*Curvature*(End-Start)*100});
    };
    Turn(225,345,1);    // Abbey
    Turn(410,580,-1);   // Farm
    Turn(720,822,1);    // Village
    Turn(865,975,-1);   // The Loop
    Turn(1030,1180,-1); // Aintree
    Turn(1760,1940,-1); // Brooklands
    Turn(1975,2205,1);  // Luffield
    Turn(2210,2530,1);  // Woodcote
    Turn(2850,3080,1);  // Copse
    Turn(3410,3530,-1); // Maggotts
    Turn(3535,3650,1);
    Turn(3680,3820,-1); // Becketts
    Turn(3830,3980,1);
    Turn(4000,4150,-1); // Chapel
    Turn(4800,5060,1);  // Stowe
    Turn(5355,5425,-1); // Vale
    Turn(5430,5510,1);  // Club
    Turn(5515,5725,1);
}
}

void ATourTrack::BuildCenterline(TArray<FVector>& OutPoints)
{
    OutPoints = TourCircuit::FLayout().Line;
}

bool ATourTrack::ProjectOnCircuit(const FVector& Position, double& Phase)
{
    using namespace TourCircuit;
    static const FLayout Course;
    const FVector GroundPoint(Position.X,Position.Y,0);
    // Find the closest sample globally so resets and photo spawns need no
    // tracking state. Project onto both adjoining segments for sub-sample timing.
    int32 Closest=0;
    double Best=FVector::DistSquared(GroundPoint,Course.Line[0]);
    for (int32 I=1; I<Samples; ++I)
    {
        const double D=FVector::DistSquared(GroundPoint,Course.Line[I]);
        if (D<Best)
        {
            Closest=I;
            Best=D;
        }
    }
    double Sample=Closest;
    for (int32 I : {Closest-1,Closest})
    {
        const FVector Delta=GroundPoint-Course.At(I);
        const FVector Segment=Course.At(I+1)-Course.At(I);
        const double T=FMath::Clamp((Delta | Segment)/Segment.SizeSquared(),0.,1.);
        const double D=(Delta-Segment*T).SizeSquared();
        if (D<Best)
        {
            Best=D;
            Sample=I+T;
        }
    }
    Phase=Sample*Tau/Samples;
    return Best<FMath::Square(Course.Width(Closest));
}
