#include "CircuitMesh.h"

namespace TourCircuit
{
namespace
{
struct FSection
{
    double Runoff[2] = {};
    double Width[2] = {};
    double Kerb[2] = {};
    double Rubber = 0;
};

double Envelope(double D, double Start, double End, double Blend)
{
    return FMath::SmoothStep(Start-Blend,Start,D) * (1-FMath::SmoothStep(End,End+Blend,D));
}

FSection Section(const FLayout& Course, int32 I)
{
    const double D = I*Course.Spacing;
    FSection S;
    for (const FBend& B : Course.Bends)
    {
        const int32 Inner = B.SignedAngle > 0 ? 1 : 0;
        const int32 Outer = 1-Inner;
        const double Apex = (B.Entry+B.Exit)*.5;
        // Catch the tangent of cars missing the turn, open the wall on the outside.
        S.Runoff[Outer] = FMath::Max(S.Runoff[Outer],Envelope(D,B.Entry,Apex,7600));
        S.Kerb[Inner] = FMath::Max(S.Kerb[Inner],Envelope(D,B.Entry+600,B.Exit-600,650));
        S.Kerb[Outer] = FMath::Max(S.Kerb[Outer],Envelope(D,Apex+500,B.Exit+1650,800));
        S.Rubber += (Inner*2-1)*(430*Envelope(D,Apex-950,Apex+950,3800)
            -220*Envelope(D,B.Entry-3400,B.Entry-800,3100)
            -180*Envelope(D,B.Exit+200,B.Exit+1500,2700));
    }
    const double Grid = D > Course.Spacing*Samples*.5 ? D-Course.Spacing*Samples : D;
    for (int32 Side = 0; Side < 2; ++Side)
    {
        S.Width[Side] = FMath::Lerp(1920.,Side == 0 ? 1330. : 1080.,
            Envelope(Grid,-17500,16500,7200)) + 2170*S.Runoff[Side];
    }
    return S;
}

void Board(FBatch& Detail, const FLayout& Course, int32 I, int32 Sign, int32 Metres)
{
    const FVector Right = Course.Right(I);
    const FVector X = Course.Along(I);
    const double Angle = FMath::Atan2(X.Y,X.X);
    const FVector P = Course.Offset(I,Sign*977);
    Detail.Box(P+FVector(0,0,73),{11,12,146},Silver,Angle);
    Detail.Box(P+FVector(0,0,160),{13,184,99},Ink,Angle);
    Detail.Box(P-X*7+FVector(0,0,160),{3,177,91},Chalk,Angle);
    constexpr uint8 Digits[] = {0x3f,0x06,0x5b,0x4f,0x66,0x6d};
    constexpr int8 Offset[7][2] = {{0,32},{16,16},{16,-16},{0,-32},{-16,-16},{-16,16},{0,0}};
    const int32 N = Metres < 100 ? 2 : 3;
    for (int32 J = 0; J < N; ++J, Metres/=10)
    {
        for (int32 K = 0; K < 7; ++K)
        {
            if (!(Digits[Metres%10] & (1 << K))) continue;
            const FVector Center = P-X*10 + Right*((N-1-2*J)*25+Offset[K][0]) + FVector(0,0,160+Offset[K][1]);
            Detail.Box(Center,Offset[K][0] == 0 ? FVector(3,40,9) : FVector(3,9,32),Ink,Angle);
        }
    }
}
}

void Pave(const FLayout& Course, FBatch& Road, FBatch& Rails, FBatch& Trim)
{
    TArray<FSection> Profile;
    for (int32 I=0; I<Samples; ++I) Profile.Add(Section(Course,I));
    for (int32 I=0; I<Samples; ++I)
    {
        const int32 J = (I+1)%Samples;
        const FSection& A = Profile[I];
        const FSection& B = Profile[J];
        auto Strip = [&](double LA,double LB,double RA,double RB,FLinearColor Color)
        {
            Road.Quad(Course.Offset(I,RA),Course.Offset(J,RB),Course.Offset(J,LB),Course.Offset(I,LA),Color);
        };

        // Soft longitudinal darkening and rubber deposits following the racing line.
        const FLinearColor Asphalt(.082f,.087f,.097f);
        const double L = FMath::Clamp(A.Rubber,-475.,475.);
        const double M = FMath::Clamp(B.Rubber,-475.,475.);
        Strip(-Edge+16,-Edge+16,L-182,M-182,Asphalt*1.1f);
        Strip(L+182,M+182,Edge-16,Edge-16,Asphalt*1.1f);
        constexpr double Offsets[] = {-182,-108,-72,-52,54,76,110,182};
        constexpr float Wear[] = {1,.85f,.92f,1,.92f,.85f,1};
        for (int32 Lane = 0; Lane<7; ++Lane)
            Strip(L+Offsets[Lane],M+Offsets[Lane],L+Offsets[Lane+1],M+Offsets[Lane+1],Asphalt*Wear[Lane]);

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const int32 S = Side*2-1;
            auto Band = [&](double Start, double End, FLinearColor C)
            {
                if (S>0) Strip(Start,Start,End,End,C);
                else Strip(-End,-End,-Start,-Start,C);
            };
            const double W = A.Width[Side], V = B.Width[Side];
            const bool Corner = A.Kerb[Side] > .2;
            const bool Pit = (I<84 || I>Samples-89);
            Band(Edge-16,Edge,Chalk);
            Band(Edge,Edge+103,Corner ? ((I%2) ? Red : Chalk) : Asphalt*.88f);
            Band(Edge+103,Edge+207,Corner ? Jade : Asphalt);
            const double Apron = Edge+207;
            // Alternating mower passes are perpendicular to the main driving line.
            const float Stripe=((I/3+Side)%2) ? 1.02f : .905f;
            const float Variation=.985f+.022f*FMath::Sin(float(I)*.81f);
            const FLinearColor Verge=Turf*(Stripe*Variation);
            if (S>0) Strip(Apron,Apron,W+1,V+1,Verge);
            else Strip(-W-1,-V-1,-Apron,-Apron,Verge);
            const FVector P = Course.Offset(I,S*W);
            const FVector Q = Course.Offset(J,S*V);
            auto WallStrip = [&](double Bottom,double Top,double Offset,FLinearColor C,FBatch& Batch)
            {
                const FVector PA=P-Course.Right(I)*(S*Offset)+FVector(0,0,Bottom);
                const FVector PB=Q-Course.Right(J)*(S*Offset)+FVector(0,0,Bottom);
                const FVector Lift(0,0,Top-Bottom);
                if (S<0) Batch.Quad(PA,PB,PB+Lift,PA+Lift,C);
                else Batch.Quad(PB,PA,PA+Lift,PB+Lift,C);
            };
            const double H = Pit ? 108 : 94;
            WallStrip(-5,H,0,Pit ? Silver : Ink,Rails);
            const FVector Up(0,0,H);
            const FVector Thickness = Course.Right(I)*(S*27);
            if (S < 0) Rails.Quad(P+Up,Q+Up,Q+Up+Thickness,P+Up+Thickness,Silver);
            else Rails.Quad(Q+Up,P+Up,P+Up+Thickness,Q+Up+Thickness,Silver);
            if (Pit)
            {
                WallStrip(0,13,2,Ink,Trim);
                WallStrip(22,85,2,(I/10)%2 ? Blue : Red,Trim);
                WallStrip(85,94,2,Chalk,Trim);
            }
            else if (A.Runoff[Side]>.43)
            {
                WallStrip(0,H,2,(I/6)%2 ? Red : Chalk,Trim);
                WallStrip(36,40,3,Ink,Trim);
                WallStrip(70,74,3,Ink,Trim);
            }
            else
            {
                for (int32 Rail=0; Rail<3; ++Rail)
                    WallStrip(9+Rail*28,32+Rail*28,3,Silver*(.77f+.10f*Rail),Trim);
            }
            if (Pit || A.Runoff[Side]>.5)
            {
                if (I%2 == 0)
                {
                    Trim.Beam(P+Up,P+FVector(0,0,335),8,Ink);
                    Trim.Beam(P+FVector(0,0,335),P+FVector(0,0,375)-Course.Right(I)*(S*42),7,Ink);
                }
                for (double Z : {165.,255.,335.}) WallStrip(Z,Z+2,1,Ink,Trim);
            }

            if (A.Runoff[Side] > .02 || B.Runoff[Side] > .02)
            {
                const FVector Z(0,0,.55);
                const FVector D = Course.Offset(I,S*Apron)+Z;
                const FVector E = Course.Offset(J,S*Apron)+Z;
                const FVector U = Course.Offset(I,S*(Apron+A.Runoff[Side]*(W-Apron-175)))+Z;
                const FVector T = Course.Offset(J,S*(Apron+B.Runoff[Side]*(V-Apron-175)))+Z;
                const FLinearColor Gravel(.322f,.251f,.175f);
                if (S<0) Road.Quad(D,E,T,U,Gravel);
                else Road.Quad(E,D,U,T,Gravel);
            }
        }
    }

    double PreviousExit = 0;
    for (const FBend& Bend : Course.Bends)
    {
        for (int32 D : {150,100,50})
        {
            if (Bend.Entry-PreviousExit > D*100+800)
                Board(Trim,Course,Course.Sample(Bend.Entry-D*100),Bend.SignedAngle>0 ? -1 : 1,D);
        }
        PreviousExit = Bend.Exit;
    }
}
}
