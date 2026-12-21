#include "CircuitScenery.h"

namespace TourCircuit
{
namespace
{
struct FSection
{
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
        S.Kerb[Inner] = FMath::Max(S.Kerb[Inner],Envelope(D,B.Entry+600,B.Exit-600,650));
        S.Kerb[Outer] = FMath::Max(S.Kerb[Outer],Envelope(D,Apex+500,B.Exit+1650,800));
        // UV1.y above one encodes extra deposited rubber from braking.
        const double Radius=(B.Exit-B.Entry)/FMath::Abs(B.SignedAngle);
        const double Severity=1.-FMath::SmoothStep(4300.,11000.,Radius);
        const double Lockup=Envelope(D,B.Entry-4500,B.Entry+350,3550);
        S.Load = FMath::Max(S.Load,Envelope(D,B.Entry-4800,B.Exit,3500)+Severity*Lockup);
        S.Rubber += (Inner*2-1)*(516*Envelope(D,Apex-950,Apex+950,3800)
            -220*Envelope(D,B.Entry-3400,B.Entry-800,3100)
            -180*Envelope(D,B.Exit+200,B.Exit+1500,2700));
    }
    S.Rubber=FMath::Clamp(S.Rubber,-Course.Width(I)+185.,Course.Width(I)-185.);
    return S;
}
}

void Pave(const FLayout& Course, FBatch& Road, FBatch& Trim)
{
    TArray<FSection> Profile;
    for (int32 I=0; I<Samples; ++I) Profile.Add(Section(Course,I));
    for (int32 I=0; I<Samples; ++I)
    {
        const int32 J = (I+1)%Samples;
        const FSection& A = Profile[I];
        // Adapt geometry to the survey, keeping paint and kerb UVs in
        // M_Circuit's nominal 15 m cross-section. Two 3 km shader periods.
        auto Across=[&](int32 Row,double Y)
        {
            return Y+FMath::Sign(Y)*(Course.Width(Row)-Edge);
        };
        auto Strip = [&](double Left, double Right, FLinearColor Color)
        {
            const int32 First=Road.Points.Num();
            Road.Quad(Course.Offset(I,Across(I,Right)),Course.Offset(J,Across(J,Right)),
                      Course.Offset(J,Across(J,Left)),Course.Offset(I,Across(I,Left)),Color);
            for (int32 K=0; K<4; ++K)
            {
                const int32 Row=I+(K==1 || K==2);
                const FSection& Slice=Profile[Row%Samples];
                const double Y=K<2 ? Right : Left;
                Road.UVs.Emplace(Row*(6000./Samples)-3000.*((I+Samples/4)/(Samples/2)),Y*.01);
                Road.UV1.Emplace((Across(Row,Y)-Slice.Rubber)*.01,Slice.Load);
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
        const FLinearColor Asphalt(.081f,.080f,.079f);
        Strip(-Edge+16,Edge-16,Asphalt);

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const int32 S = Side*2-1;
            auto Band = [&](double Start, double End, FLinearColor C)
            {
                if (S>0) Strip(Start,End,C);
                else Strip(-End,-Start,C);
            };
            const bool Corner = A.Kerb[Side] > .2;
            Band(Edge-16,Edge,Chalk*.95f);
            const FLinearColor KerbRed(.60f,.024f,.018f);
            const FLinearColor KerbWhite=Chalk*.93f;
            const FLinearColor Paint=Corner ? ((I%2) ? KerbRed : KerbWhite) : Asphalt*.86f;
            // Keep the same edge vertices as raised kerbs fade to flat. T-junctions
            // here leave cracks in the float collision mesh at survey row seams.
            constexpr double Cuts[]={0,15,34,60,84,103};
            for (int32 K=1; K<UE_ARRAY_COUNT(Cuts); ++K)
                Band(Edge+Cuts[K-1],Edge+Cuts[K],Paint);
            // Black reveal and muted Silverstone-style painted anti-cut strip.
            if (Corner)
            {
                Band(Edge+103,Edge+117,Ink);
                Band(Edge+117,Edge+191,FLinearColor(.026f,.138f,.076f));
                Band(Edge+191,Edge+196,FLinearColor(.026f,.138f,.076f));
                Band(Edge+196,Edge+207,Chalk*.84f);
            }
            else
            {
                Band(Edge+103,Edge+117,Asphalt*.82f);
                Band(Edge+117,Edge+191,Asphalt*.82f);
                // Concrete kerb-side drainage apron between asphalt and turf.
                Band(Edge+191,Edge+196,FLinearColor(.155f,.162f,.158f));
                Band(Edge+196,Edge+207,FLinearColor(.155f,.162f,.158f));
            }
        }
    }
    // Hamilton Straight grid boxes and chequered timing line.
    for (int32 X=0; X<2; ++X)
        for (int32 Y=-20; Y<20; ++Y)
            Trim.Box({X*35.-17.5,GridY+Y*35.+17.5,.45},{35,35,.6},(X+Y)%2 ? Chalk : Ink);
    for (int32 I=0; I<20; ++I)
    {
        const int32 K=Samples-6-I*4;
        const int32 Side=I%2 ? 1 : -1;
        const FVector Centre=Course.Offset(K,Side*347.,.45);
        const double Yaw=FMath::Atan2(Course.Along(K).Y,Course.Along(K).X);
        Trim.Box(Centre,{12,268,.5},Chalk,Yaw);
        for (int32 Sign : {-1,1})
            Trim.Box(Centre-Course.Along(K)*61+Course.Right(K)*(Sign*128),{122,12,.5},Chalk,Yaw);
    }
}
}
