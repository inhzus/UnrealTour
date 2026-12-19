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
    double Load = 0;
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
        S.Load = FMath::Max(S.Load,Envelope(D,B.Entry-3200,B.Exit,3100));
        S.Rubber += (Inner*2-1)*(516*Envelope(D,Apex-950,Apex+950,3800)
            -220*Envelope(D,B.Entry-3400,B.Entry-800,3100)
            -180*Envelope(D,B.Exit+200,B.Exit+1500,2700));
    }
    const double Grid = D > Course.Spacing*Samples*.5 ? D-Course.Spacing*Samples : D;
    for (int32 Side = 0; Side < 2; ++Side)
    {
        S.Width[Side] = FMath::Lerp(1920.,Side == 0 ? 1330. : 1080.,
            Envelope(Grid,-17500,16500,7200)) + 2170*S.Runoff[Side];
    }
    S.Rubber=FMath::Clamp(S.Rubber,-545.,545.);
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

void Pave(const FLayout& Course, FBatch& Road, FBatch& Rails, FBatch& Trim, FBatch& Land, FBatch& Fence)
{
    TArray<FSection> Profile;
    for (int32 I=0; I<Samples; ++I) Profile.Add(Section(Course,I));
    for (int32 I=0; I<Samples; ++I)
    {
        const int32 J = (I+1)%Samples;
        const FSection& A = Profile[I];
        const FSection& B = Profile[J];
        // UV0 measures distance along the layout and signed lateral distance
        // in metres. Keep the last row at 3000 m, even though J wraps to zero.
        auto Strip = [&](double Left, double Right, FLinearColor Color)
        {
            const int32 First=Road.Points.Num();
            Road.Quad(Course.Offset(I,Right),Course.Offset(J,Right),
                      Course.Offset(J,Left),Course.Offset(I,Left),Color);
            for (int32 K=0; K<4; ++K)
            {
                const int32 Row=I+(K==1 || K==2);
                const FSection& Slice=Profile[Row%Samples];
                const double Y=K<2 ? Right : Left;
                Road.UVs.Emplace(Row*2.,Y*.01);
                Road.UV1.Emplace((Y-Slice.Rubber)*.01,Slice.Load);
                // A smooth raised kerb fades to flat at both ends and edges.
                const int32 Side=Y>0 ? 1 : 0;
                const double T=FMath::Clamp((FMath::Abs(Y)-Edge)/103.,0.,1.);
                const double H=Slice.Kerb[Side]*2.2;
                Road.Points[First+K].Z+=H*(1.-FMath::Cos(Tau*T));
                const double Slope=FMath::Sign(Y)*H*Tau/103.*FMath::Sin(Tau*T);
                const FVector X=Course.Along(Row);
                Road.Normals[First+K]=(FVector::UpVector-Course.Right(Row)*Slope).GetSafeNormal();
                Road.Tangents[First+K]=FProcMeshTangent(X,false);
            }
        };
        const FLinearColor Asphalt(.079f,.083f,.091f);
        Strip(-Edge+16,Edge-16,Asphalt);

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const int32 S = Side*2-1;
            auto Band = [&](double Start, double End, FLinearColor C)
            {
                if (S>0) Strip(Start,End,C);
                else Strip(-End,-Start,C);
            };
            const double W = A.Width[Side], V = B.Width[Side];
            const bool Corner = A.Kerb[Side] > .2;
            const bool Pit = (I<84 || I>Samples-89);
            Band(Edge-16,Edge,Chalk);
            const FLinearColor Paint=Corner ? ((I%2) ? Red : Chalk) : Asphalt*.88f;
            if (A.Kerb[Side]>0 || B.Kerb[Side]>0)
            {
                constexpr double Cuts[]={0,15,34,60,84,103};
                for (int32 K=1; K<UE_ARRAY_COUNT(Cuts); ++K)
                    Band(Edge+Cuts[K-1],Edge+Cuts[K],Paint);
            }
            else Band(Edge,Edge+103,Paint);
            Band(Edge+103,Edge+207,Corner ? Jade : Asphalt);
            const double Apron = Edge+207;
            // Alternating mower passes are perpendicular to the main driving line.
            const float Stripe=((I/3+Side)%2) ? 1.02f : .905f;
            const float Variation=.985f+.022f*FMath::Sin(float(I)*.81f);
            const FLinearColor Verge=Turf*(Stripe*Variation);
            const FVector P = Course.Offset(I,S*W);
            const FVector Q = Course.Offset(J,S*V);
            const FVector U0=Course.Offset(I,S*Apron);
            const FVector U1=Course.Offset(J,S*Apron);
            if (S>0) Land.Quad(P,Q,U1,U0,Verge);
            else Land.Quad(U0,U1,Q,P,Verge);

            // Smooth along the actual barrier path, including the widening
            // runoff. Keep the horizontal cap a hard edge at the top.
            auto Inward = [&](int32 K)
            {
                const int32 L=(K+Samples-1)%Samples, R=(K+1)%Samples;
                const FVector Delta=Course.Offset(R,S*Profile[R].Width[Side])
                    -Course.Offset(L,S*Profile[L].Width[Side]);
                return (Delta^FVector::UpVector).GetSafeNormal()*S;
            };
            const FVector N0=Inward(I), N1=Inward(J);
            auto WallStrip = [&](double Bottom,double Top,double Offset,FLinearColor C,FBatch& Batch)
            {
                const FVector PA=P+N0*Offset+FVector(0,0,Bottom);
                const FVector PB=Q+N1*Offset+FVector(0,0,Bottom);
                const FVector Lift(0,0,Top-Bottom);
                const int32 First=Batch.Points.Num();
                if (S<0) Batch.Quad(PA,PB,PB+Lift,PA+Lift,C);
                else Batch.Quad(PB,PA,PA+Lift,PB+Lift,C);
                for (int32 K=0; K<4; ++K)
                {
                    const FVector N=((K==0 || K==3)==(S<0)) ? N0 : N1;
                    Batch.Normals[First+K]=N;
                    Batch.Tangents[First+K]=FProcMeshTangent(N^FVector::UpVector,false);
                }
            };
            constexpr double H=108;
            WallStrip(-5,H,0,Pit ? Silver : Ink,Rails);
            const FVector Up(0,0,H);
            if (S < 0) Rails.Quad(P+Up,Q+Up,Q+Up-N1*27,P+Up-N0*27,Silver);
            else Rails.Quad(Q+Up,P+Up,P+Up-N0*27,Q+Up-N1*27,Silver);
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
            if (Pit || A.Runoff[Side]>.12 || (I>462 && I<670))
            {
                const FVector Head=P+FVector(0,0,346);
                const FVector Next=Q+FVector(0,0,346);
                const FVector Lip=Head+N0*48+FVector(0,0,46);
                const FVector NextLip=Next+N1*48+FVector(0,0,46);
                const FLinearColor Wire(.064f,.073f,.081f);
                if (I%2==0)
                {
                    Trim.Beam(P+Up,Head,8,Wire);
                    Trim.Beam(Head,Lip,7,Wire);
                    Trim.Box(P+Up,{16,16,14},Silver);
                }
                for (double Z : {174.,260.,344.}) WallStrip(Z,Z+2.6,1,Wire,Trim);
                Trim.Beam(Lip,NextLip,3,Wire);
                auto Net = [&](FVector A0,FVector A1,FVector B1,FVector B0,double Low,double High)
                {
                    Fence.Quad(A0,A1,B1,B0,Wire);
                    const double X=I*2.;
                    Fence.UVs.Append({{X,Low},{X+2,Low},{X+2,High},{X,High}});
                };
                Net(P+Up,Q+Up,Next,Head,0,2.38);
                Net(Head,Next,NextLip,Lip,2.38,3.05);
            }

            if (A.Runoff[Side] > .02 || B.Runoff[Side] > .02)
            {
                const FVector Z(0,0,.55);
                const FVector D = Course.Offset(I,S*Apron)+Z;
                const FVector E = Course.Offset(J,S*Apron)+Z;
                const FVector U = Course.Offset(I,S*(Apron+A.Runoff[Side]*(W-Apron-175)))+Z;
                const FVector T = Course.Offset(J,S*(Apron+B.Runoff[Side]*(V-Apron-175)))+Z;
                const FLinearColor Gravel(.322f,.251f,.175f);
                if (S<0) Land.Quad(D,E,T,U,Gravel);
                else Land.Quad(E,D,U,T,Gravel);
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
