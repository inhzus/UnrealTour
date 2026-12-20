#include "CircuitLayout.h"

namespace TourCircuit
{
// Intersections of extended tangent lines, in metres relative to the grid.
// Entry and exit tangent points are derived from each bend's design radius.
struct FCorner
{
    double X, Y, Radius;
    FVector Position() const { return FVector(X*100, Y*100-ATourTrack::Radius, 0); }
};

constexpr FCorner Plan[] = {
    {0,0,0},
    {365,0,74}, {302,181,90}, {471,272,82}, {377,504,123},   // Opening esses and sweeper
    {-162,504,48}, {-260,357,50},                             // Back straight and double right
    {77,310,43}, {119,183,50},                                // Infield lefts
    {-88,203,99}, {-226,113,108}, {-400,166,57}, {-434,0,65}, // Fast bend pair, stadium and exit
    {0,0,0}
};

FLayout::FLayout()
{
    struct FSpan
    {
        FVector Start, Direction, Centre;
        double From, To, Angle;
    };
    TArray<FSpan> Spans;
    double Length = 0;
    FVector Last = Plan[0].Position();
    auto Straight = [&](FVector End)
    {
        const double Next = Length + (End-Last).Size();
        Spans.Add({Last,(End-Last).GetSafeNormal(),FVector::ZeroVector,Length,Next,0});
        Length = Next;
    };
    for (int32 I = 1; I+1 < UE_ARRAY_COUNT(Plan); ++I)
    {
        const FVector P = Plan[I].Position();
        const FVector In = (P - Plan[I-1].Position()).GetSafeNormal();
        const FVector Out = (Plan[I+1].Position() - P).GetSafeNormal();
        const double Angle = FMath::Atan2((In ^ Out).Z, In | Out);
        const double Radius = Plan[I].Radius*100;
        const double Trim = Radius*FMath::Tan(.5*FMath::Abs(Angle));
        const FVector Entry = P-In*Trim;
        const FVector Centre = Entry + (FVector::UpVector ^ In)*(FMath::Sign(Angle)*Radius);
        Straight(Entry);
        const double Exit = Length + FMath::Abs(Angle)*Radius;
        Bends.Add({Length,Exit,Angle});
        Spans.Add({Entry,In,Centre,Length,Exit,Angle});
        Length = Exit;
        Last = P+Out*Trim;
    }
    Straight(Plan[0].Position());
    Spacing = Length / Samples;
    Line.Reserve(Samples);
    int32 K = 0;
    for (int32 I = 0; I < Samples; ++I)
    {
        const double Distance = I*Spacing;
        while (Distance > Spans[K].To) ++K;
        const FSpan& Span = Spans[K];
        const double T = Distance-Span.From;
        if (Span.Angle == 0)
            Line.Add(Span.Start + Span.Direction*T);
        else
        {
            const double A = Span.Angle*T/(Span.To-Span.From);
            const FVector V = Span.Start-Span.Centre;
            Line.Add(Span.Centre+V*FMath::Cos(A)+(FVector::UpVector ^ V)*FMath::Sin(A));
        }
    }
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
    return Best<FMath::Square(HalfWidth);
}
