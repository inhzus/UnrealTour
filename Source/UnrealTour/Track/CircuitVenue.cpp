#include "CircuitMesh.h"
#include "CircuitModel.h"

namespace TourCircuit
{
namespace
{
const FVector Up(0,0,1);
const FVector Across(0,1,0);
const FVector Along(1,0,0);

// Custom condensed italic wordmark. Coordinates in units of 1/10 cap height.
void Summit(FBatch& Mesh, FVector Centre, FVector Baseline, double Height)
{
    const double Unit = Height/10;
    const FVector Origin = Centre - Baseline*(30*Unit) - Up*(5*Unit);
    auto Point = [&](double X, double Y)
    {
        return Origin + Baseline*((X+Y*.16)*Unit) + Up*(Y*Unit);
    };
    auto Stroke = [&](double Start, double End, double Y0, double Y1)
    {
        Mesh.Quad(Point(Start,Y0),Point(End,Y0),Point(End,Y1),Point(Start,Y1),Chalk);
    };
    Stroke(0,8,0,2); Stroke(6,8,2,4); Stroke(0,8,4,6); Stroke(0,2,6,8); Stroke(0,8,8,10);
    Stroke(10,12,2,10); Stroke(10,18,0,2); Stroke(16,18,2,10);
    for (int32 X : {20,33})
    {
        Stroke(X,X+2,0,10); Stroke(X+9,X+11,0,10);
        Mesh.Quad(Point(X+2,7),Point(X+5.5,2),Point(X+5.5,6),Point(X+2,10),Chalk);
        Mesh.Quad(Point(X+5.5,2),Point(X+9,7),Point(X+9,10),Point(X+5.5,6),Chalk);
    }
    Stroke(46,48,0,10); Stroke(53,55,0,8); Stroke(50,58,8,10);
    for (int32 I=0; I<3; ++I)
    {
        const double A = -15+4*I;
        Mesh.Quad(Point(A,0),Point(A+3,0),Point(A+6,10),Point(A+3,10),I==2 ? Gold : Red);
    }
}

void Grid(FBatch& Mesh, FBatch* Lights)
{
    for (int32 I=-15; I<15; ++I)
        for (int32 J=-1; J<1; ++J)
            Mesh.Box({J*50.+25,GridY+I*50.+25,.36},{50,50,.6},(I+J)%2 ? Chalk : Ink);
    for (int32 I=1; I<=24; ++I)
    {
        const FVector P(-800.*I,GridY+(I%2 ? -330 : 330),.42);
        Mesh.Box(P,{14,277,.5},Chalk);
        Mesh.Box(P+Along*38,{9,52,.4},Gold);
        for (int32 S : {-1,1})
            Mesh.Box(P-Along*46+Across*(S*132),{88,13,.5},Chalk);
    }

    // Longitudinal seams and diagonal identity marks on alternating pit wall panels.
    for (int32 Sign : {-1,1})
    {
        for (int32 I=-8; I<=7; ++I)
        {
            const FVector Centre(I*2000.+1000,GridY+Sign*(Sign<0 ? 1323 : 1073),54);
            const FVector X=Along*(-Sign);
            if (I%2!=0)
            {
                Summit(Mesh,Centre-X*444,X,36);
                Summit(Mesh,Centre+X*444,X,36);
            }
            for (int32 J=-2; J<=2; ++J)
            {
                const FVector A=Centre+X*(J*58-34)-Up*30;
                Mesh.Quad(A,A+X*34,A+X*78+Up*60,A+X*44+Up*60,J==2 ? Gold : Chalk);
            }
            Mesh.Box(Centre-X*984,{3,4,97},Ink);
        }
    }
    // Lights hang downtrack so the driver can see them from pole.
    const FVector Origin(2390,GridY,0);
    for (int32 Side : {-1,1})
    {
        const FVector Base = Origin + Across*(Side<0 ? -1440 : 1190);
        Mesh.Box(Base+Up*93,{152,138,186},Silver);
        for (int32 S : {-1,1})
            Mesh.Box(Base+Along*(S*50)+Up*418,{29,81,514},Ink);
        for (int32 I=0; I<6; ++I)
        {
            const int32 Sign=I%2 ? -1 : 1;
            Mesh.Beam(Base+Along*(Sign*50)+Up*(174+I*80),Base-Along*(Sign*50)+Up*(254+I*80),11,Silver);
        }
    }
    Mesh.Box(Origin-Across*125+Up*693,{153,2770,178},Blue);
    Mesh.Box(Origin-Across*125+Up*785,{162,2776,12},Red);
    Mesh.Box(Origin-Across*125+Up*597,{163,2776,13},Silver);
    if (Lights)
    {
        // Crisp underside LED light bar casts a clean overhead reflection sweep across the car.
        Lights->Box(Origin-Across*125+Up*588,{28,2420,8},FLinearColor(1.f,.97f,.90f));
    }
    Summit(Mesh,Origin-Along*80+Across*79+Up*695,Across,115);
    Summit(Mesh,Origin+Along*80+Up*695,-Across,115);
    for (int32 Side : {-1,1})
    {
        for (int32 I=0; I<9; ++I)
        {
            const FVector P=Origin-Along*80+Across*(Side*(620+I*63)-58)+Up*605;
            Mesh.Quad(P,P+Across*43,P+Across*133+Up*175,P+Across*90+Up*175,I<5 ? Red : Chalk);
        }
    }
    Mesh.Box(Origin+Up*562,{55,482,62},Ink);
    FBatch& LampBatch = Lights ? *Lights : Mesh;
    for (int32 I=-2; I<=2; ++I)
    {
        const FVector Bulb=Origin-Along*31+Across*(I*94)+Up*561;
        Mesh.Box(Bulb,{15,78,58},Glass);
        for (int32 K=0; K<12; ++K)
        {
            auto Radial = [](double A){ return Across*FMath::Sin(A)+Up*FMath::Cos(A); };
            const FVector U=Radial(Tau*K/12), V=Radial(Tau*(K+1)/12);
            const FVector P=Bulb-Along*10;
            LampBatch.Quad(P+U*20,P+V*20,P+V*.1,P+U*.1,FLinearColor(.08f,.98f,.26f));
        }
    }
}

void PanelNumber(FBatch& Mesh, FVector Centre, int32 Number, FVector Axis=-Along, double Scale=1.)
{
    constexpr uint8 Digits[]={0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f};
    constexpr int8 Offset[7][2]={{0,20},{10,10},{10,-10},{0,-20},{-10,-10},{-10,10},{0,0}};
    for (int32 J=0; J<2; ++J, Number/=10)
    {
        for (int32 K=0; K<7; ++K)
        {
            if (!(Digits[Number%10] & (1<<K))) continue;
            const FVector C=Centre+(Axis*((1-2*J)*17+Offset[K][0])+Up*Offset[K][1])*Scale;
            const FVector H=Up*((Offset[K][0]==0 ? 3:10)*Scale);
            const FVector W=Axis*((Offset[K][0]==0 ? 13:3)*Scale);
            Mesh.Quad(C-W-H,C+W-H,C+W+H,C-W+H,Chalk);
        }
    }
}

void Paddock(FBatch& Mesh, FBatch& Windows, FBatch* Lights)
{
    const FVector G(0,GridY,0);
    // Access apron, fast lane, pit boxes, garage roller doors and working deck.
    Mesh.Box(G+Across*2420-Up*9,{33800,2680,14},FLinearColor(.148f,.153f,.161f));
    for (int32 Offset : {1370,1870,2180})
        Mesh.Box(G+Across*Offset-Up,{33400,16,.9},Offset==1870 ? Gold : Chalk);
    Mesh.Box(G+Across*3500+Up*239,{21500,1520,478},Silver);
    Mesh.Box(G+Across*3450+Up*487,{21800,1860,42},Chalk);
    Windows.Box(G+Across*3460+Up*706,{21490,1350,393},Glass);
    Mesh.Box(G+Across*3450+Up*916,{21700,1830,47},Silver);
    Mesh.Box(G+Across*3450+Up*954,{21900,2030,41},Chalk);
    Mesh.Box(G+Across*2432+Up*952,{21910,15,23},Red);
    if (Lights)
    {
        // Continuous architectural soffit strip lifts the shadowed pit apron and
        // gives the car clear-coat a crisp horizontal reflection bar down the straight.
        Lights->Box(G+Across*2555+Up*466,{21300,24,10},FLinearColor(1.f,.95f,.86f));
        Lights->Box(G+Across*2465+Up*928,{21500,16,8},FLinearColor(.92f,.96f,1.f));
    }
    for (int32 I=-16; I<=16; ++I)
    {
        const FVector X=G+Along*(I*645);
        Mesh.Box(X+Across*2720+Up*192,{539,48,383},Ink);
        Mesh.Box(X+Across*2710+Up*432,{627,85,63},I%3==0 ? Blue : Red);
        PanelNumber(Mesh,X+Across*2665+Up*432-Along*244,I+17);
        Summit(Mesh,X+Across*2665+Up*431,-Along,31);
        Mesh.Box(X+Across*2380+Along*299-Up,{11,570,1},Chalk);
        // Painted pit-stop wheel marks inside each pit box.
        Mesh.Box(X+Across*2260-Up,{210,18,1},I%2 ? Gold : Red);
        // Reinforced jambs with high-visibility guards and separate kick plates.
        Mesh.Box(X+Across*2689+Along*301+Up*201,{38,102,402},Chalk);
        Mesh.Box(X+Across*2689+Along*301+Up*48,{43,106,96},Ink);
        Mesh.Box(X+Across*2689+Along*301+Up*101,{43,106,14},Gold);
        Mesh.Box(X+Across*2590+Up*561,{17,18,113},Ink);
        for (int32 J : {-1,0,1})
            Mesh.Box(X+Along*(J*215)+Across*2786+Up*701,{10,46,388},Silver);
        if (I%3!=0)
            for (int32 J=0; J<10; ++J)
                Mesh.Box(X+Across*2685+Up*(J*37+21),{506,12,32},Silver*.62f);
        else
        {
            // Open working garage bay: light backwall, workbench/cabinets, overhead LED strip
            // and cantilevered pit-stop overhead gantry boom.
            Mesh.Box(X+Across*2692+Up*185,{495,10,360},Silver*.82f);
            Mesh.Box(X+Across*2678+Up*52,{420,38,104},I%2 ? Red : Blue);
            Mesh.Box(X+Across*2678+Up*108,{430,42,8},Chalk);
            // Cantilevered overhead pit gantry boom over the pit box.
            Mesh.Box(X+Across*2360+Up*404,{38,610,22},Ink);
            Mesh.Box(X+Across*2065+Up*404,{64,54,30},I%2 ? Red : Blue);
            Mesh.Beam(X+Across*2675+Up*470,X+Across*2120+Up*412,10,Silver);
            if (Lights)
            {
                Lights->Box(X+Across*2665+Up*356,{440,26,12},FLinearColor(1.f,.93f,.78f));
                Lights->Box(X+Across*2290+Up*390,{26,410,8},FLinearColor(1.f,.96f,.88f));
            }
        }
        // Pit perch with low canopy and illuminated timing screens directly behind the wall.
        if (I%2==0)
        {
            Mesh.Box(X+Across*1220+Up*54,{345,156,100},Blue);
            Mesh.Box(X+Across*1220+Up*239,{381,184,13},Chalk);
            Mesh.Box(X+Across*1195+Up*239,{384,18,16},Red);
            for (int32 S : {-1,1})
                Mesh.Box(X+Along*(S*166)+Across*1204+Up*158,{9,11,151},Ink);
            // Trackside telemetry monitor hood + glowing timing display.
            Mesh.Box(X+Across*1190+Up*142,{160,18,54},Ink);
            if (Lights)
            {
                Lights->Box(X+Across*1179+Up*142,{144,4,42},FLinearColor(.24f,.72f,1.f));
                Lights->Box(X+Across*1220+Up*228,{310,16,6},FLinearColor(1.f,.95f,.86f));
            }
        }
    }
    for (int32 H : {565,617})
        Mesh.Box(G+Across*2590+Up*H,{21400,11,9},Silver);

    // Silverstone-inspired vertical race timing pylon near pit exit.
    const FVector Pylon = G + Along*14900 + Across*1680;
    Mesh.Box(Pylon+Up*920,{170,210,1840},Ink);
    Mesh.Box(Pylon+Up*1855,{190,235,34},Red);
    Mesh.Box(Pylon+Up*1740,{178,220,90},Blue);
    if (Lights)
    {
        for (int32 Row = 0; Row < 8; ++Row)
        {
            const FLinearColor Tone = (Row == 0) ? Gold : (Row < 3 ? FLinearColor(1.f,.98f,.92f) : FLinearColor(.30f,.82f,1.f));
            Lights->Box(Pylon-Along*89+Up*(480+Row*152),{8,168,36},Tone);
            Lights->Box(Pylon+Across*108+Up*(480+Row*152),{118,8,36},Tone);
        }
    }
}

// Blender separates glazing and cladding. Append to the same two sections as
// the grandstands, keeping all imported architecture out of the collision mesh.
void AppendModel(FBatch& Mesh, FBatch& Windows, const UCircuitModel* Model, FVector Anchor)
{
    if (!ensure(Model && Model->Positions.Num()==Model->Colors.Num() && Model->Positions.Num()%3==0)) return;
    for (int32 I=0; I<Model->Positions.Num(); I+=3)
    {
        FBatch& Batch=I<Model->GlassStart ? Mesh : Windows;
        const FVector A(Model->Positions[I]), B(Model->Positions[I+1]), C(Model->Positions[I+2]);
        const FVector Normal=((C-A)^(B-A)).GetSafeNormal();
        const FProcMeshTangent Tangent((B-A).GetSafeNormal(),false);
        for (int32 K=I; K<I+3; ++K)
        {
            Batch.Indices.Add(Batch.Points.Num());
            Batch.Points.Add(Anchor+FVector(Model->Positions[K]));
            Batch.Colors.Add(Model->Colors[K]);
            Batch.Normals.Add(Normal);
            Batch.Tangents.Add(Tangent);
        }
    }
}

void Stand(FBatch& Mesh, FVector Front, int32 Direction)
{
    const FVector Face=Across*Direction;
    const FVector X=Along*Direction;
    FRandomStream Seats(319);
    for (int32 Row=0; Row<16; ++Row)
    {
        const double Height=187+39*Row;
        const FVector Base=Front-Face*(Row*82);
        Mesh.Box(Base+Up*(Height*.5),{6960,82,Height},Silver*.73f);
        for (int32 Seat=0; Seat<116; ++Seat)
        {
            if (Seat%23<3) continue;
            const FVector C=Base+X*(Seat*60-3450)+Up*(Height+24);
            FLinearColor Tint=Seats.FRand()>.16f ? Blue : FLinearColor(.05f,.159f,.295f);
            if ((Row-Seat/2+64)%16 < 3) Tint=Chalk;
            if (Row<2) Tint=Red;
            // Fold-up seats with bevelled backs.
            Mesh.Quad(C-X*27-Up*21,C-X*24+Up*21,C+X*24+Up*21,C+X*27-Up*21,Tint);
        }
    }
    Mesh.Box(Front-Face*1420+Up*395,{6950,90,790},Ink);
    Mesh.Box(Front+Face*39+Up*119,{6940,32,86},Blue);
    for (int32 I=-5; I<=5; ++I)
    {
        const FVector Foot=Front+X*(I*681);
        const FVector Spine=Foot-Face*1510;
        Mesh.Box(Spine+Up*695,{38,46,1390},Ink);
        Mesh.Beam(Spine+Up*1375,Foot+Face*282+Up*1146,28,Silver);
        Mesh.Beam(Spine+Up*1183,Foot+Face*282+Up*1146,22,Ink);
        Mesh.Beam(Spine+Up*1375,Spine-Face*680,13,Silver);
        Mesh.Box(Foot+Face*72+Up*173,{8,8,237},Silver);
    }
    Mesh.Box(Front+Face*72+Up*292,{6940,7,9},Silver);
    Mesh.Box(Front-Face*699+Up*1125,{7160,2020,42},Silver);
    Mesh.Box(Front+Face*308+Up*1100,{7160,64,103},Chalk);
    Mesh.Box(Front+Face*345+Up*1112,{7160,18,49},Red);
    for (int32 Bay : {-1,0,1})
    {
        const FVector Flag=Front+X*(Bay*2120)-Face*1500+Up*1350;
        Mesh.Box(Flag+Up*206,{10,10,433},Ink);
        for (int32 J=0; J<9; ++J)
        {
            auto Wave = [&](int32 K)
            {
                return Flag+Up*(410-K*4)+X*(K*32)+Face*(FMath::Sin(K*.86)*18);
            };
            const FVector A=Wave(J), B=Wave(J+1);
            Mesh.Quad(A,B,B-Up*141,A-Up*141,J<5 ? Red : Chalk);
        }
    }
}

// Medical response van in the service pocket beyond the back-straight
// barrier. The high rear doors and roof beacons read over the catch fence.
void ResponseBay(FBatch& Mesh, FBatch& Windows, FBatch* Lights)
{
    const FVector Centre(0,42800,0);
    const double Angle=-2.73;
    const FVector X(FMath::Cos(Angle),FMath::Sin(Angle),0), Y=Up^X;
    const FLinearColor Yellow(.91f,.86f,.014f), Signal(.009f,.16f,.97f);
    auto Part=[&](double A,double B,double H,FVector Size,FLinearColor Color)
    {
        Mesh.Box(Centre+X*A+Y*B+Up*H,Size,Color,Angle);
    };
    Mesh.Box(Centre-Up*6,{1740,785,10},Silver*.39f);
    for (int32 S : {-1,1})
        Mesh.Box(Centre+Along*(S*744),{12,699,1},Chalk);
    Part(0,0,48,{586,202,47},Ink);
    Part(-72,0,169,{453,232,232},Chalk);
    Part(-74,0,287,{463,237,12},Chalk*.82f);
    Part(214,0,95,{162,215,76},Chalk);
    Part(179,0,171,{89,217,129},Chalk);
    Windows.Box(Centre+X*187+Up*184,{92,222,77},Glass,Angle);
    Part(192,0,232,{126,223,21},Chalk);
    Part(170,0,247,{43,192,13},Ink);
    Part(-302,0,132,{11,214,29},Red);
    Part(-304,0,169,{11,214,24},Yellow);
    Part(-301,0,166,{8,4,215},Ink);
    Part(-294,0,40,{45,235,19},Ink);
    for (int32 S : {-1,1})
    {
        Windows.Box(Centre-X*301+Y*(S*51)+Up*223,{7,84,64},Glass,Angle);
        Part(-305,S*104,81,{12,20,57},Red);
        Part(-305,S*104,254,{12,20,29},Gold);
        Part(174,S*66,261,{48,59,18},Signal);
        Part(-263,S*86,300,{52,46,15},Signal);
        if (Lights)
            Lights->Box(Centre-X*291+Y*(S*86)+Up*299,{6,37,8},Signal,Angle);
        Part(-72,S*117,140,{451,5,26},Red);
        Part(-72,S*117,179,{451,5,47},Yellow);
        Part(-102,S*119,231,{71,5,22},Jade);
        Part(-102,S*119,231,{22,6,71},Jade);
        for (int32 K=0; K<5; ++K)
            Part(-271+K*90,S*121,179,{45,5,47},Jade);
        for (int32 Axle : {-187,205})
        {
            const FVector Hub=Centre+X*Axle+Y*(S*119)+Up*37;
            for (int32 K=0; K<16; ++K)
            {
                auto Rim=[&](int32 J) { return X*FMath::Cos(J*Tau/16)+Up*FMath::Sin(J*Tau/16); };
                const FVector A=Rim(K), B=Rim(K+1);
                Mesh.Quad(Hub+A*38,Hub+B*38,Hub+B*19,Hub+A*19,Ink);
                Mesh.Quad(Hub+A*19,Hub+B*19,Hub+B*.1,Hub+A*.1,Silver);
                Mesh.Quad(Hub+B*38,Hub+A*38,Hub+A*38-Y*(S*28),Hub+B*38-Y*(S*28),Ink);
            }
        }
    }
}

void Floodlight(FBatch& Mesh,FVector Origin)
{
    const FVector Mast=Origin+Up*1350;
    Mesh.Box(Mast,{27,27,2700},Silver);
    const FVector Rack=Origin+Up*2690;
    Mesh.Box(Rack,{69,526,208},Ink);
    for (int32 J=-1; J<=1; ++J)
        for (int32 I=-4; I<=4; ++I)
        {
            const FVector C=Rack+Across*(I*57)+Up*(J*65);
            Mesh.Box(C,{79,51,56},Silver);
            Mesh.Box(C,{84,40,44},Chalk);
        }
    for (int32 S : {-1,1})
        Mesh.Beam(Rack-Up*382,Rack+Across*(S*229)-Up*93,14,Ink);
}
}

void TurnFurniture(FBatch& Mesh, FVector Centre, FVector Facing, int32 Turn, int32 Direction)
{
    const FVector X=Facing^Up;
    const double Angle=FMath::Atan2(X.Y,X.X);
    const FLinearColor Orange(.93f,.153f,.008f);
    auto Block=[&](double U,double V,double Z,FVector Size,FLinearColor Color)
    {
        Mesh.Box(Centre+X*U+Facing*V+Up*Z,Size,Color,Angle);
    };

    // Elevated flag station with a protected deck, radio aerial and
    // double-sided number board visible over the debris fence.
    for (int32 S : {-1,1})
    {
        for (int32 T : {-1,1})
            Block(S*182,T*115,283,{14,14,577},Silver);
        const FVector P=Centre+Facing*(S*115);
        Mesh.Beam(P-X*179,P+X*179+Up*254,10,Ink);
        Mesh.Beam(P+X*179,P-X*179+Up*254,10,Ink);
        Block(S*182,0,325,{14,239,114},Orange);
    }
    Block(0,0,257,{413,283,26},Ink);
    Block(0,-115,410,{360,13,290},Glass);
    Block(0,119,325,{382,16,114},Orange);
    Block(0,127,376,{402,22,14},Silver);
    Block(0,0,569,{486,331,27},Chalk);
    Block(0,0,590,{492,338,17},Orange);
    Block(133,-86,681,{5,5,178},Ink);
    Block(-167,90,692,{6,6,284},Silver);
    const FVector Flag=Centre-X*167+Facing*90+Up*822;
    for (int32 J=0; J<7; ++J)
    {
        auto Tip=[&](int32 K) { return Flag-X*(K*24)-Up*(K*3)+Facing*(18*FMath::Sin(K*.78)); };
        const FVector A=Tip(J), B=Tip(J+1);
        Mesh.Quad(A,B,B-Up*87,A-Up*87,J<2 ? Gold : Blue);
        Mesh.Quad(B,A,A-Up*87,B-Up*87,J<2 ? Gold : Blue);
    }
    Block(0,0,684,{224,28,172},Blue);
    for (int32 S : {-1,1})
        PanelNumber(Mesh,Centre+Facing*(S*16)+Up*690,Turn,X*S,2.55);

    // Trackside identity panel with a high contrast directional chevron.
    const double Offset=Direction*852.;
    for (int32 S : {-1,1})
        Block(Offset+S*364,0,205,{23,28,423},Silver);
    Block(Offset,0,477,{1032,32,204},Ink);
    Block(Offset,18,477,{1012,8,184},Turn%2 ? Blue : Jade);
    Block(Offset,24,393,{1014,5,12},Gold);
    Summit(Mesh,Centre+X*(Offset-Direction*44)+Facing*26+Up*485,X,104);
    const FVector Arrow=Centre+X*(Offset+Direction*358)+Facing*28+Up*482;
    const FVector Step=X*(Direction*54);
    for (int32 S : {-1,1})
    {
        const FVector Tip=Arrow+Up*(S*66);
        Mesh.Quad(Tip-Step,Tip,Arrow+Step,Arrow,Gold);
    }
}

void Venue(FBatch& Details, FBatch& Glazing, FBatch* Lights)
{
    const int32 FirstVenue=Details.Points.Num();
    Grid(Details,Lights);
    ResponseBay(Details,Glazing,Lights);
    Paddock(Details,Glazing,Lights);
    if (!FParse::Param(FCommandLine::Get(),TEXT("ExportCircuit")))
    {
        AppendModel(Details,Glazing,LoadObject<UCircuitModel>(nullptr,TEXT("/Game/Track/ControlTower.ControlTower")),
            FVector(12140,GridY+3300,0));
        AppendModel(Details,Glazing,LoadObject<UCircuitModel>(nullptr,TEXT("/Game/Track/Airfield.Airfield")),
            FVector::ZeroVector);
    }
    for (int32 I=-1; I<=1; ++I)
        Stand(Details,FVector(I*7390.,GridY-2150,0),1);
    Stand(Details,FVector(15300,GridY+53700,0),-1);
    Stand(Details,FVector(-32100,GridY-3700,0),1);
    for (int32 I=-2; I<=2; ++I)
    {
        Floodlight(Details,FVector(I*7440.+3550,GridY-1820,0));
        Floodlight(Details,FVector(I*7440.-2900,GridY+5030,0));
    }

    // Overhead sector / pit-entry timing gantry on the main straight approach.
    {
        const FVector Gate(-15500,GridY,0);
        for (int32 Side : {-1,1})
        {
            const FVector Base = Gate + Across*(Side<0 ? -1440 : 1190);
            Details.Box(Base+Up*330,{84,84,660},Ink);
            Details.Box(Base+Up*55,{120,120,110},Silver);
        }
        Details.Box(Gate-Across*125+Up*660,{96,2740,124},Chalk);
        Details.Box(Gate-Across*125+Up*726,{104,2748,14},Blue);
        Details.Box(Gate-Across*125+Up*594,{104,2748,12},Red);
        Summit(Details,Gate-Along*52+Across*60+Up*660,Across,82);
        if (Lights)
            Lights->Box(Gate-Across*125+Up*584,{22,2320,8},FLinearColor(1.f,.96f,.88f));
    }

    // A pedestrian bridge on the back straight acts as a braking landmark and
    // reflects cleanly across the car's clear coat and windshield.
    const FVector Crossing(7040,GridY+50400,0);
    for (int32 S : {-1,1})
    {
        const FVector Anchor=Crossing+Across*(S*2410);
        Details.Box(Anchor+Up*526,{349,243,1052},Silver);
        Details.Box(Anchor+Up*454,{354,250,148},Red);
        Details.Box(Anchor+Up*1181,{24,24,421},Ink);
        Details.Beam(Anchor+Up*1384,Anchor-Across*(S*1780)+Up*903,14,Ink);
    }
    Details.Box(Crossing+Up*739,{333,5120,282},Blue);
    Details.Box(Crossing+Up*893,{384,5230,43},Chalk);
    Details.Box(Crossing+Up*587,{356,5150,25},Red);
    Glazing.Box(Crossing+Up*745,{344,4420,126},Glass);
    for (int32 Bay = -8; Bay <= 8; ++Bay)
        Details.Box(Crossing+Across*(Bay*270)+Up*745,{352,18,136},Silver);
    Summit(Details,Crossing+Along*170+Up*742,-Across,185);
    if (Lights)
        Lights->Box(Crossing+Up*570,{36,4200,10},FLinearColor(1.f,.97f,.90f));

    // Road spray along the plinths and sun-bleaching on exposed roof skins.
    // Keep painted grid marks, glazing and luminous strips clean.
    for (int32 K=FirstVenue; K<Details.Points.Num(); ++K)
    {
        const FVector P=Details.Points[K];
        if (FMath::Abs(P.Z)<2) continue;
        const float Wash=FMath::PerlinNoise2D(FVector2D(P.X,P.Y)/340.);
        const float Foot=float(1.-FMath::SmoothStep(0.,195.,P.Z));
        const float Sky=float(FMath::Max(0.,Details.Normals[K].Z));
        const FLinearColor Paint=Details.Colors[K].ReinterpretAsLinear();
        const FLinearColor Fade=FMath::Lerp(Paint,Silver,.045f*Sky);
        Details.Colors[K]=(Fade*(.96f+.086f*Wash-.27f*Foot)).ToFColor(false);
    }
}
}
