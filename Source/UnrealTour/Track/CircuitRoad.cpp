#include "CircuitScenery.h"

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
        // UV1.y above one encodes extra deposited rubber from braking.
        const double Radius=(B.Exit-B.Entry)/FMath::Abs(B.SignedAngle);
        const double Severity=1.-FMath::SmoothStep(4300.,11000.,Radius);
        const double Lockup=Envelope(D,B.Entry-4500,B.Entry+350,3550);
        S.Load = FMath::Max(S.Load,Envelope(D,B.Entry-4800,B.Exit,3500)+Severity*Lockup);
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

// Only the track-facing half of each bound stack is exposed. Recess the
// remainder into the backing panel to keep the collision face close to the tread.
void Tyres(FBatch& Mesh, FVector A, FVector B, FVector In, FLinearColor Tint)
{
    const double Length=(B-A).Size();
    const int32 Count=FMath::Max(1,FMath::RoundToInt(Length/66.));
    const double Radius=Length/(2*Count);
    const FVector Z=FVector::UpVector;
    const FVector X=In^Z;
    if (((B-A) | X)<0) Swap(A,B);
    for (int32 J=0; J<Count; ++J)
    {
        const FVector Foot=A+X*((2*J+1)*Radius)+In*4;
        auto Radial=[&](int32 K)
        {
            const double Angle=UE_DOUBLE_PI*(K/4.-.5);
            return X*FMath::Sin(Angle)+In*FMath::Cos(Angle);
        };
        for (int32 K=0; K<4; ++K)
        {
            const FVector L=Radial(K), R=Radial(K+1);
            const FVector P=Foot+L*Radius, Q=Foot+R*Radius;
            for (int32 Row=0; Row<4; ++Row)
            {
                const FVector Bottom=Z*(Row*27+1);
                const FVector Top=Bottom+Z*25;
                const int32 Index=Mesh.Points.Num();
                Mesh.Quad(P+Bottom,Q+Bottom,Q+Top,P+Top,Tint*(.71f+.083f*Row));
                for (int32 V=0; V<4; ++V)
                {
                    const FVector N=(V==1 || V==2) ? R : L;
                    Mesh.Normals[Index+V]=(N+Z*(V<2 ? -.36 : .36)).GetSafeNormal();
                    Mesh.Tangents[Index+V]=FProcMeshTangent(N^Z,false);
                }
            }
            // Webbing follows the tyre instead of bridging the gaps between stacks.
            if (J==1)
            {
                for (double H : {29.,83.})
                {
                    const FVector U=Foot+L*(Radius+1.)+Z*H, V=Foot+R*(Radius+1.)+Z*H;
                    Mesh.Quad(U,V,V+Z*6,U+Z*6,Ink);
                }
            }
            const FVector Cap=Foot+Z*107;
            Mesh.Quad(Cap+L*Radius,Cap+R*Radius,Cap+R*17,Cap+L*17,Tint);
        }
    }
}

// Small clumps near the apron give the edge a silhouette. Use three triangles
// per tuft with upward normals to blend the roots into the mown verge.
void Grass(FBatch& Mesh, FVector A, FVector B, FVector Outside, FRandomStream& Seed, int32 Count = 9)
{
    const FVector X=(B-A).GetSafeNormal();
    for (int32 J=0; J<Count; ++J)
    {
        const double Depth=Seed.FRandRange(3,340);
        const FVector Base=FMath::Lerp(A,B,Seed.FRand())+Outside*Depth;
        const double Height=Seed.FRandRange(3.5,9.5)+Depth*.024;
        const FLinearColor Tint=FMath::Lerp(Turf*.92f,FLinearColor(.205f,.218f,.058f),Seed.FRand());
        for (int32 K=-1; K<=1; ++K)
        {
            const FVector Root=Base+X*(K*3.)+Outside*Seed.FRandRange(-2.5,2.5);
            const FVector Tip=Root+X*(K*4.2)+Outside*3.2+FVector(0,0,Height*Seed.FRandRange(.55f,1.22f));
            const int32 First=Mesh.Points.Num();
            const FVector Half=(FVector::UpVector^X)*1.7+X*(K*1.35);
            Mesh.Points.Append({Root-Half,Root+Half,Tip});
            Mesh.Indices.Append({First,First+1,First+2});
            for (int32 V=0; V<3; ++V)
            {
                Mesh.Normals.Add(FVector::UpVector);
                Mesh.Tangents.Emplace(FVector::ForwardVector,false);
                Mesh.Colors.Add((Tint*(V==2 ? 1.65f : .56f)).ToFColor(false));
            }
        }
    }
}

// Rolled steel has three pressed ribs. Share each row between adjacent faces
// and use the slope of the profile for smooth highlights across the crests.
void Steel(FBatch& Mesh, FVector A, FVector B, FVector NA, FVector NB, int32 I)
{
    const FVector Z=FVector::UpVector;
    constexpr int32 Steps=18;
    for (int32 Row=0; Row<=Steps; ++Row)
    {
        const double Angle=Row*Tau/6.;
        const double Depth=7.-4.5*FMath::Cos(Angle);
        const double Slope=4.5*Tau/30.*FMath::Sin(Angle);
        const int32 K=Mesh.Points.Num();
        const FColor Color=(Silver*float(.64+.014*Row-.19*FMath::Cos(Angle))).ToFColor(false);
        for (int32 End : {0,1})
        {
            const FVector In=End ? NB : NA;
            Mesh.Points.Add((End ? B : A)+In*Depth+Z*(9+Row*5));
            Mesh.Normals.Add((In-Z*Slope).GetSafeNormal());
            Mesh.Tangents.Emplace(In^Z,false);
            Mesh.Colors.Add(Color);
        }
        if (Row>0) Mesh.Indices.Append({K-2,K-1,K+1,K-2,K+1,K});
    }
    if (I%2==0)
    {
        const FVector X=NA^Z;
        // Channel posts stand behind the barrier cap and extend below grade.
        const double Heading=FMath::Atan2(X.Y,X.X);
        Mesh.Box(A-NA*34+Z*49,{13,16,116},Silver*.65f,Heading);
        Mesh.Box(A-NA*19+Z*111,{14,45,7},Silver,Heading);
        for (int32 H : {24,54,84})
        {
            const FVector C=A+X*5+NA*12.1+Z*H;
            Mesh.Quad(C-X*2,C-Z*2,C+X*2,C+Z*2,Ink);
        }
        if (I%10==0)
        {
            const FVector C=A+NA*2+Z*100;
            Mesh.Quad(C-X*16-Z*4,C+X*16-Z*4,C+X*16+Z*4,C-X*16+Z*4,Gold);
        }
    }
}

void Board(FBatch& Detail, const FLayout& Course, int32 I, int32 Sign, int32 Metres)
{
    const FVector Right = Course.Right(I);
    const FVector X = Course.Along(I);
    const double Angle = FMath::Atan2(X.Y,X.X);
    const FVector P = Course.Offset(I,Sign*985);
    // FIA-style twin-post braking marker with high-contrast red/ink top bar.
    for (int32 Post : {-1, 1})
    {
        Detail.Box(P+Right*(Post*66)+FVector(0,0,76),{10,10,152},Silver,Angle);
        Detail.Box(P+Right*(Post*66)+FVector(0,0,8),{24,24,16},Ink,Angle);
    }
    Detail.Box(P+FVector(0,0,174),{15,212,118},Ink,Angle);
    Detail.Box(P-X*7.5+FVector(0,0,166),{3,200,90},Chalk,Angle);
    // Bold red/chalk top header band for immediate braking-zone readability.
    Detail.Box(P-X*7.8+FVector(0,0,221),{3,200,20},Red,Angle);
    for (int32 S = -2; S <= 2; ++S)
        Detail.Box(P-X*8.4+Right*(S*38)+FVector(0,0,221),{2,16,20},S%2 ? Ink : Chalk,Angle);
    constexpr uint8 Digits[] = {0x3f,0x06,0x5b,0x4f,0x66,0x6d};
    constexpr int8 Offset[7][2] = {{0,34},{17,17},{17,-17},{0,-34},{-17,-17},{-17,17},{0,0}};
    const int32 N = Metres < 100 ? 2 : 3;
    for (int32 J = 0; J < N; ++J, Metres/=10)
    {
        for (int32 K = 0; K < 7; ++K)
        {
            if (!(Digits[Metres%10] & (1 << K))) continue;
            const FVector Center = P-X*10.2 + Right*((N-1-2*J)*28+Offset[K][0]) + FVector(0,0,165+Offset[K][1]);
            Detail.Box(Center,Offset[K][0] == 0 ? FVector(3,42,10) : FVector(3,10,34),Ink,Angle);
        }
    }
}

// Flexible FIA apex marker bollard placed safely outside the kerb face.
void ApexBollard(FBatch& Detail, const FLayout& Course, int32 I, int32 Sign)
{
    const FVector X = Course.Along(I);
    const double Angle = FMath::Atan2(X.Y, X.X);
    const FVector P = Course.Offset(I, Sign*(Edge+145));
    const FLinearColor Orange(.92f,.21f,.015f);
    Detail.Box(P+FVector(0,0,6),{22,22,12},Ink,Angle);
    Detail.Box(P+FVector(0,0,38),{12,12,56},Orange,Angle);
    Detail.Box(P+FVector(0,0,46),{13,13,12},Chalk,Angle);
    Detail.Box(P+FVector(0,0,69),{12,12,14},Orange,Angle);
}

// Trackside perimeter hoarding behind the barrier for scale and clean car reflections.
void Hoarding(FBatch& Detail, const FLayout& Course, int32 Start, int32 Count, int32 Side,
              const TArray<FSection>& Profile, FLinearColor Brand)
{
    const int32 S = Side*2-1;
    for (int32 K = 0; K < Count; ++K)
    {
        const int32 I = (Start + K) % Samples;
        const int32 J = (I + 1) % Samples;
        const FVector A = Course.Offset(I, S*(Profile[I].Width[Side] + 185));
        const FVector B = Course.Offset(J, S*(Profile[J].Width[Side] + 185));
        const FVector Dir = (B - A).GetSafeNormal();
        const FVector In = (Dir ^ FVector::UpVector).GetSafeNormal() * S;
        const FVector Lift(0, 0, 148);
        const FVector Base(0, 0, 22);
        const FLinearColor Panel = ((K/3)%2) ? Brand : Chalk * .92f;
        if (S < 0)
        {
            Detail.Quad(A+Base, B+Base, B+Base+Lift, A+Base+Lift, Panel);
            Detail.Quad(A+Base+Lift, B+Base+Lift, B+Base+Lift+FVector(0,0,18), A+Base+Lift+FVector(0,0,18), Red);
        }
        else
        {
            Detail.Quad(B+Base, A+Base, A+Base+Lift, B+Base+Lift, Panel);
            Detail.Quad(B+Base+Lift, A+Base+Lift, A+Base+Lift+FVector(0,0,18), B+Base+Lift+FVector(0,0,18), Red);
        }
        if (K%2 == 0)
            Detail.Beam(A - In*18, A - In*18 + FVector(0, 0, 186), 8, Ink);
    }
}
}

FBarrier BarrierAt(const FLayout& Course, int32 I, int32 Side)
{
    const FSection Profile=Section(Course,I);
    return {Profile.Width[Side],Profile.Runoff[Side]};
}

// Separate the steel finish from the opaque backing used by wheel collision.
void Armco(const FLayout& Course, FBatch& Metal)
{
    for (int32 Side : {0,1})
    {
        const int32 S=2*Side-1;
        auto Rail=[&](int32 K) { return Course.Offset(K,S*BarrierAt(Course,K,Side).Width); };
        auto Inward=[&](int32 K)
        {
            return ((Rail(K+1)-Rail(K-1))^FVector::UpVector).GetSafeNormal()*S;
        };
        for (int32 I=84; I<=Samples-89; ++I)
        {
            if (BarrierAt(Course,I,Side).Runoff>.43) continue;
            const int32 A=I+Side, B=I+1-Side;
            Steel(Metal,Rail(A),Rail(B),Inward(A),Inward(B),A);
        }
    }
}

void Pave(const FLayout& Course, FBatch& Road, FBatch& Rails, FBatch& Trim, FBatch& Land, FBatch& Fence)
{
    TArray<FSection> Profile;
    FRandomStream Seed(47315);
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
            const double W = A.Width[Side], V = B.Width[Side];
            const bool Corner = A.Kerb[Side] > .2;
            const bool Pit = (I<84 || I>Samples-89);
            Band(Edge-16,Edge,Chalk*.95f);
            const FLinearColor KerbRed(.60f,.024f,.018f);
            const FLinearColor KerbWhite=Chalk*.93f;
            const FLinearColor Paint=Corner ? ((I%2) ? KerbRed : KerbWhite) : Asphalt*.86f;
            if (A.Kerb[Side]>0 || B.Kerb[Side]>0)
            {
                constexpr double Cuts[]={0,15,34,60,84,103};
                for (int32 K=1; K<UE_ARRAY_COUNT(Cuts); ++K)
                    Band(Edge+Cuts[K-1],Edge+Cuts[K],Paint);
            }
            else Band(Edge,Edge+103,Paint);
            // Black reveal and muted Silverstone-style painted anti-cut strip.
            if (Corner)
            {
                Band(Edge+103,Edge+117,Ink);
                Band(Edge+117,Edge+196,FLinearColor(.026f,.138f,.076f));
                Band(Edge+196,Edge+207,Chalk*.84f);
            }
            else
            {
                Band(Edge+103,Edge+191,Asphalt*.82f);
                // Concrete kerb-side drainage apron between asphalt and turf.
                Band(Edge+191,Edge+207,FLinearColor(.155f,.162f,.158f));
            }
            const double Apron = Edge+207;
            // Alternating mower passes are perpendicular to the main driving line.
            const float Stripe=((I/3+Side)%2) ? 1.01f : .975f;
            const float Variation=.98f+.028f*FMath::Sin(float(I)*.73f);
            const FLinearColor Verge=FLinearColor(.084f,.127f,.042f)*(Stripe*Variation);
            const FVector P = Course.Offset(I,S*W);
            const FVector Q = Course.Offset(J,S*V);
            const FVector U0=Course.Offset(I,S*Apron);
            const FVector U1=Course.Offset(J,S*Apron);
            const FVector G0=FMath::Lerp(U0,P,A.Runoff[Side]*(1.-175./(W-Apron)));
            const FVector G1=FMath::Lerp(U1,Q,B.Runoff[Side]*(1.-175./(V-Apron)));
            // Feather a wider dry earth/worn-grass lip into the turf beyond the hard surface.
            const FVector E0=G0+(P-G0).GetSafeNormal()*96.;
            const FVector E1=G1+(Q-G1).GetSafeNormal()*96.;
            const FLinearColor Dry(.17f,.141f,.064f);
            if (S>0)
            {
                Land.Quad(P,Q,E1,E0,Verge);
                Land.Quad(E0,E1,G1,G0,Verge);
            }
            else
            {
                Land.Quad(E0,E1,Q,P,Verge);
                Land.Quad(G0,G1,E1,E0,Verge);
            }
            const int32 LipIndex=Land.Colors.Num()-(S>0 ? 2 : 4);
            Land.Colors[LipIndex]=Land.Colors[LipIndex+1]=Dry.ToFColor(false);
            if (!Pit && A.Runoff[Side]==0 && B.Runoff[Side]==0)
                Grass(Land,U0,U1,Course.Right(I)*S,Seed,9);
            else if (!Pit && (A.Runoff[Side]>0 || B.Runoff[Side]>0))
                Grass(Land,G0,G1,Course.Right(I)*S,Seed,4);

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
            else if (A.Runoff[Side]>.995 && I%23<10)
            {
                Tyres(Trim,P,Q,(N0+N1).GetSafeNormal(),(I/3)%2 ? Red*.63f : Chalk*.58f);
            }
            else if (A.Runoff[Side]>.43)
            {
                for (int32 Panel=0; Panel<3; ++Panel)
                    WallStrip(Panel*36,Panel*36+34,3,(I/6)%2 ? Red*.72f : Chalk*.77f,Trim);
            }
            // Ribbed yellow and black foam at each transition to rigid panels.
            if (!Pit && ((A.Runoff[Side]>.43)!=(B.Runoff[Side]>.43) || I==84 || I==Samples-89))
            {
                const FVector Centre=(P+Q)*.5;
                const double Heading=FMath::Atan2(Q.Y-P.Y,Q.X-P.X);
                const FVector In=(N0+N1).GetSafeNormal();
                for (int32 Pad=0; Pad<5; ++Pad)
                {
                    const FVector Base=Centre+(Q-P)*((Pad-2)*.18)+In*32;
                    const FLinearColor Foam=Pad%2 ? Ink : FLinearColor(.98f,.66f,.012f);
                    Trim.Box(Base+FVector(0,0,61),{(Q-P).Size()*.175,54,122},Foam,Heading);
                    for (int32 Strap : {27,94})
                        Trim.Box(Base+FVector(0,0,Strap),{(Q-P).Size()*.179,57,5},Ink,Heading);
                }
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
                    if (I%8==0 && (Pit || A.Runoff[Side]>.43))
                    {
                        const FVector Anchor=Course.Offset((I+2)%Samples,S*Profile[(I+2)%Samples].Width[Side]);
                        Trim.Beam(Head-FVector(0,0,17),Anchor+Up,5,Wire);
                        Trim.Beam(P+Up,Anchor+FVector(0,0,329),5,Wire);
                    }
                }
                for (double Z : {174.,218.,262.,344.}) WallStrip(Z,Z+2.8,1,Wire,Trim);
                Trim.Beam(Lip,NextLip,3.5,Wire);
                auto Net = [&](FVector A0,FVector A1,FVector B1,FVector B0,double Low,double High)
                {
                    Fence.Quad(A0,A1,B1,B0,Wire);
                    const double X=I*2.;
                    Fence.UVs.Append({{X,Low},{X+2,Low},{X+2,High},{X,High}});
                };
                Net(P+Up,Q+Up,Next,Head,0,2.38);
                Net(Head,Next,NextLip,Lip,2.38,3.05);
            }

            if (A.Runoff[Side]>0 || B.Runoff[Side]>0)
            {
                // Taper the painted escape road with the gravel trap. Use the road UV
                // space for chevrons, keeping all painted surfaces in one section.
                const FVector R0=FMath::Lerp(U0,G0,.35);
                const FVector R1=FMath::Lerp(U1,G1,.35);
                const int32 First=Road.Points.Num();
                const FLinearColor Escape(.031f,.115f,.072f);
                if (S<0) Road.Quad(U0,U1,R1,R0,Escape);
                else Road.Quad(R0,R1,U1,U0,Escape);
                for (int32 K=0; K<4; ++K)
                {
                    const int32 Row=I+(K==1 || K==2);
                    const double Y=S*FVector::Distance(Course.At(Row),Road.Points[First+K])*.01;
                    Road.UVs.Emplace(Row*2.,Y);
                    Road.UV1.Emplace(Y,0.);
                    Road.Normals[First+K]=FVector::UpVector;
                    Road.Tangents[First+K]=FProcMeshTangent(Course.Along(Row),false);
                }
                const FLinearColor Gravel(.227f,.199f,.162f);
                if (S<0) Land.Quad(R0,R1,G1,G0,Gravel);
                else Land.Quad(G0,G1,R1,R0,Gravel);
            }
        }
    }

    // Planar mapping across all cuts, including the narrowing gravel wedges.
    Land.UVs.Reserve(Land.Points.Num());
    for (int32 K=0; K<Land.Points.Num(); ++K)
    {
        Land.UVs.Emplace(Land.Points[K].X*.01,Land.Points[K].Y*.01);
        Land.Normals[K]=FVector::UpVector;
        Land.Tangents[K]=FProcMeshTangent(FVector::ForwardVector,false);
    }
    double PreviousExit = 0;
    int32 Turn=0;
    for (const FBend& Bend : Course.Bends)
    {
        const int32 Direction=Bend.SignedAngle>0 ? 1 : -1;
        const int32 Index=Course.Sample((Bend.Entry+Bend.Exit)*.5);
        const double Width=Profile[Index].Width[Direction>0 ? 0 : 1];
        const FVector Facing=Course.Right(Index)*Direction;
        TurnFurniture(Trim,Course.At(Index)-Facing*(Width+440),Facing,++Turn,Direction);
        ApexBollard(Trim,Course,Index,Direction);
        for (int32 D : {200,150,100,50})
        {
            if (Bend.Entry-PreviousExit > D*100+800)
                Board(Trim,Course,Course.Sample(Bend.Entry-D*100),Bend.SignedAngle>0 ? -1 : 1,D);
        }
        // Perimeter hoardings outside key braking zones and exits for reflection cues.
        const int32 HoardSide = Direction > 0 ? 0 : 1;
        if (Turn == 1 || Turn == 3 || Turn == 5 || Turn == 10)
            Hoarding(Trim, Course, (Index + Samples - 18) % Samples, 28, HoardSide, Profile, Turn%2 ? Blue : Jade);
        PreviousExit = Bend.Exit;
    }
    // Straight-line perimeter hoardings along Hangar/back straight and pit approach.
    Hoarding(Trim, Course, 495, 36, 0, Profile, Blue);
    Hoarding(Trim, Course, 1105, 28, 1, Profile, Jade);
}
}
