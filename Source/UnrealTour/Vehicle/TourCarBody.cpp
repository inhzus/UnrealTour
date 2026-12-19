#include "TourCarBody.h"
#include "ProceduralMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace TourCoachwork
{
using V = FVector;
constexpr double Pi = UE_DOUBLE_PI;
const V Up(0,0,1), X(1,0,0), Y(0,1,0);

enum EFinish
{
	Paint, Carbon, Inlet, Glass, Ivory, Alloy, Rubber, Red, WhiteLED, Bronze,
	Decal, Smoked, TailLens, Gunmetal, Flame, Mesh, Caliper, NumFinishes
};

struct FFinish
{
	FLinearColor Color;
	float Metallic, Roughness, Glow, Coat;
};
const FFinish Finishes[] = {
	{{.87f,.049f,.009f}, .43f,.18f,0,.67f},     // pearl vermilion
	{{.012f,.017f,.023f},.38f,.34f,0,.11f},
	{{.002f,.003f,.004f},0,.72f,0,0},
	{{.007f,.016f,.024f},.55f,.095f,0,1.05f},
	{{.90f,.88f,.80f},.16f,.24f,0,.36f},
	{{.51f,.56f,.61f},.86f,.21f,0,.88f},
	{{.023f,.024f,.026f},0,.63f,0,.05f},
	{{1.f,.004f,.001f},.12f,.19f,3.8f,0},
	{{.76f,.90f,1.f},.1f,.16f,7,0},
	{{.53f,.34f,.15f},.79f,.23f,0,.41f},
	{{.008f,.023f,.041f},.52f,.24f,0,.29f},    // deep blue
	{{.009f,.009f,.012f},.22f,.15f,0,.30f},
	{{.26f,.002f,.004f},.24f,.16f,.13f,.26f},
	{{.09f,.105f,.13f},.74f,.3f,0,.23f},
	{{1.f,.32f,.01f},.14f,.28f,.22f,.26f},
	{{.032f,.041f,.048f},.52f,.41f,0,.05f},
	{{.97f,.236f,.008f},.25f,.25f,.07f,.32f}
};
static_assert(UE_ARRAY_COUNT(Finishes)==NumFinishes);

// Batch all surfaces of a given finish into one section per moving part.
struct FPanel
{
	TArray<V> Points, Normals;
	TArray<int32> Faces;
	TArray<FVector2D> UV;
	TArray<FProcMeshTangent> Tangents;
	using FSurface = TFunctionRef<V(double,double)>;

	void Grid(int32 Nu, int32 Nv, V Outside, FSurface Surface)
	{
		const int32 Base = Points.Num();
		const int32 Row = Nu+1;
		for (int32 J=0; J<=Nv; ++J)
		{
			for (int32 I=0; I<=Nu; ++I)
			{
				const FVector2D Coord(double(I)/Nu, double(J)/Nv);
				UV.Add(Coord);
				Points.Add(Surface(Coord.X,Coord.Y));
			}
		}

		auto NormalAt = [&](int32 I, int32 J, V& Tangent)
		{
			const int32 P = Base + J*Row + I;
			Tangent = (Points[P+(I<Nu)] - Points[P-(I>0)]).GetSafeNormal();
			return (Tangent ^ (Points[P+(J<Nv ? Row : 0)] - Points[P-(J>0 ? Row : 0)])).GetSafeNormal();
		};
		V Axis;
		const bool bFlip = (NormalAt(Nu/2,Nv/2,Axis) | Outside) < 0;
		for (int32 J=0; J<=Nv; ++J)
		{
			for (int32 I=0; I<=Nu; ++I)
			{
				const V N = NormalAt(I,J,Axis);
				Normals.Add(bFlip ? -N : N);
				Tangents.Emplace(Axis,bFlip);
				if (I<Nu && J<Nv)
				{
					const int32 A = Base+J*Row+I;
					const int32 B = A+(bFlip ? 1 : Row);
					const int32 C = A+(bFlip ? Row : 1);
					Faces.Append({A,B,C,B,A+Row+1,C});
				}
			}
		}
	}

	void Quad(V A,V B,V C,V D,V Outside)
	{
		Grid(1,1,Outside,[&](double U,double W)
		{
			return FMath::Lerp(FMath::Lerp(A,B,U),FMath::Lerp(D,C,U),W);
		});
	}

	// A, B and C are oriented half extents.
	void Block(V P,V A,V B,V C)
	{
		for (double S : {-1.,1.})
		{
			V O = P+A*S;
			Quad(O-B-C,O+B-C,O+B+C,O-B+C,A*S);
			O = P+B*S;
			Quad(O-A-C,O+A-C,O+A+C,O-A+C,B*S);
			O = P+C*S;
			Quad(O-A-B,O+A-B,O+A+B,O-A+B,C*S);
		}
	}

	void Box(V P,double A,double B,double C) { Block(P,X*A,Y*B,Up*C); }

	// Sweep a profile segment around the wheel's Y axis or the exhaust's X axis.
	void Turn(V P,V Axis,V Radial,double Start,double R0,double End,double R1,V Outside,int32 Count=56)
	{
		Grid(Count,1,Outside,[&](double U,double W)
		{
			const double T = (U-.5)*2*Pi;
			return P + Axis*FMath::Lerp(Start,End,W)
				+ (Radial*cos(T)+Up*sin(T))*FMath::Lerp(R0,R1,W);
		});
	}
};

struct FModel
{
	FPanel Part[NumFinishes];
	void Submit(UProceduralMeshComponent* Mesh,UMaterialInstanceDynamic* const* Materials)
	{
		int32 Slot = 0;
		for (int32 I=0; I<NumFinishes; ++I)
		{
			FPanel& P = Part[I];
			if (P.Faces.IsEmpty()) continue;
			Mesh->CreateMeshSection(Slot,P.Points,P.Faces,P.Normals,P.UV,TArray<FColor>(),P.Tangents,false);
			if (Materials[I]) Mesh->SetMaterial(Slot,Materials[I]);
			++Slot;
		}
	}
};


// Parametric fairing details. Local coordinates of the face are in cm.
using FPatch = FPanel::FSurface;
void Oval(FPanel& P, V Center, V A, V B, V C)
{
	P.Grid(32,14,A,[&](double U,double W)
	{
		const double T=(U-.5)*2*Pi, Latitude=(W-.5)*(Pi-.01);
		return Center+(A*cos(T)+B*sin(T))*cos(Latitude)+C*sin(Latitude);
	});
}

void Rod(FPanel& P, V A, V B, double R, int32 Count=10)
{
	const V Axis = (B-A).GetSafeNormal();
	const V N = ((FMath::Abs(Axis.Z)<.9 ? Up : X)^Axis).GetSafeNormal();
	const V T = Axis^N;
	P.Grid(Count,1,N,[&](double U,double W)
	{
		const double Angle=(U-.5)*2*Pi;
		return FMath::Lerp(A,B,W)+R*(cos(Angle)*N+sin(Angle)*T);
	});
}

// The racing type is drawn on the actual compound surfaces, without decal projection.
void Marking(FPanel& P, V Outside, const TCHAR* Text, double Width, double Height, FPatch Point)
{
	const int32 Count=FCString::Strlen(Text);
	const double Step=Width/Count;
	for (int32 I=0;I<Count;++I)
	{
		// Each pair of digits is one pen point on a 6 x 9 grid.
		const TCHAR* Stroke=TEXT("");
		switch (Text[I])
		{
		case 'K': Stroke=TEXT("0009 0469 2560"); break;
		case 'E': Stroke=TEXT("69090060 0454"); break;
		case 'S': Stroke=TEXT("691908051464615000"); break;
		case 'T': Stroke=TEXT("0969 3930"); break;
		case 'R': Stroke=TEXT("00095968655404 2460"); break;
		case 'L': Stroke=TEXT("090060"); break;
		case 'G': Stroke=TEXT("6919080110606434"); break;
		case '0': Stroke=TEXT("100108195968615010"); break;
		case '7': Stroke=TEXT("096920"); break;
		case 'A': Stroke=TEXT("003960 1454"); break;
		case 'M': Stroke=TEXT("0009346960"); break;
		case 'O': Stroke=TEXT("100108195968615010"); break;
		case 'P': Stroke=TEXT("00095968655404"); break;
		case 'I': Stroke=TEXT("3039"); break;
		case 'N': Stroke=TEXT("00096069"); break;
		case 'C': Stroke=TEXT("691908011060"); break;
		case 'V': Stroke=TEXT("093069"); break;
		case 'X': Stroke=TEXT("0069 0960"); break;
		case '1': Stroke=TEXT("073930"); break;
		}
		auto Vertex = [&](const TCHAR* T)
		{
			const double H=(T[1]-'0')/9.;
			return FVector2D((I-.5*Count+.06+(T[0]-'0')*.111+H*.14)*Step,(H-.5)*Height);
		};
		while (*Stroke)
		{
			if (*Stroke==' ') {++Stroke; continue;}
			const FVector2D A=Vertex(Stroke);
			Stroke+=2;
			if (!*Stroke || *Stroke==' ') continue;
			const FVector2D B=Vertex(Stroke);
			const FVector2D Dir=(B-A).GetSafeNormal();
			const FVector2D N(-Dir.Y,Dir.X);
			const double Weight=.096*FMath::Min(Step,Height);
			P.Grid(4,1,Outside,[&](double U,double W)
			{
				const FVector2D Q=FMath::Lerp(A,B,U)+Weight*(N*(2*W-1)+Dir*(1.55*U-.775));
				return Point(Q.X,Q.Y);
			});
		}
	}
}

// Follow the curvature of the main panel with a chamfered edge.
void Inset(FPanel& P,V Normal,FPatch Face, double L,double R,double Bottom,double Top,
	double Radius,double Rake=0.,double Taper=0.)
{
	P.Grid(FMath::Max(6,int32((R-L)/2)),12,Normal,[&](double U,double W)
	{
		const double Edge=FMath::Abs(W-.5)*2;
		const double In=Radius*(1-FMath::Sqrt(1-FMath::Pow(Edge,6.)))+Taper*W;
		return Face(FMath::Lerp(L+In,R-In,U)+Rake*W,FMath::Lerp(Bottom,Top,W));
	});
}

void MeshScreen(FPanel& P,V Outside, FPatch Point,double HalfWidth,double HalfHeight,double Spacing)
{
	for (double S : {-1.,1.})
	{
		for (double X0=-HalfWidth-HalfHeight+1;X0<HalfWidth+HalfHeight-1;X0+=Spacing)
		{
			const double L=FMath::Max(-HalfHeight,-HalfWidth-X0);
			const double R=FMath::Min(HalfHeight,HalfWidth-X0);
			P.Grid(7,1,Outside,[&](double U,double W)
			{
				const double D=FMath::Lerp(L,R,U);
				return Point(X0+D+.32*W,S*D);
			});
		}
	}
}


// Longitudinal stations define crown, shoulder height and half-width in cm.
struct FStation { double At, Crown, Shoulder, Width; };
constexpr FStation Stations[] = {
	{-226, 24, 22, 90}, {-222, 30, 28, 94}, {-214, 31, 30, 97},
	{-199, 28, 32, 99}, {-173, 29, 36, 101}, {-140, 35, 39, 104},
	{-116, 45, 38, 103}, {-92, 56, 34, 99}, {-58, 69, 29, 94},
	{-31, 73, 26, 91}, {-3, 72, 25, 91}, {17, 67, 24, 92},
	{40, 53, 24, 94}, {73, 33, 25, 96}, {91, 25, 27, 97},
	{119, 21, 33, 100}, {144, 17, 35, 102}, {170, 13, 31, 101},
	{191, 9, 23, 98}, {212, 5, 15, 96}, {224, 2, 9, 92},
	{230,-3, 4, 86}
};
FStation Section(double At)
{
	int32 I = 0;
	constexpr int32 Last = UE_ARRAY_COUNT(Stations)-1;
	while (I<Last-1 && At>Stations[I+1].At) ++I;
	const auto &A=Stations[FMath::Max(0,I-1)], &B=Stations[I], &C=Stations[I+1], &D=Stations[FMath::Min(Last,I+2)];
	const double Step = C.At-B.At;
	auto Eval = [&](double FStation::*Field)
	{
		return FMath::CubicInterp(B.*Field,Step*(C.*Field-A.*Field)/(C.At-A.At),
			C.*Field,Step*(D.*Field-B.*Field)/(D.At-B.At),(At-B.At)/Step);
	};
	return {At,Eval(&FStation::Crown),Eval(&FStation::Shoulder),Eval(&FStation::Width)};
}

// Loft roof, A/C pillars and the fender crown with a continuous return into the side.
V Skin(double At,double Across)
{
	const auto S = Section(At);
	const double U = FMath::Abs(Across);
	const double Side = Across<0 ? -1. : 1.;
	const double Canopy = FMath::SmoothStep(2.,26.,S.Crown-S.Shoulder);
	const double Hood = FMath::SmoothStep(65.,125.,At)*FMath::SmoothStep(-230.,-188.,-At);
	double Width = U*S.Width;
	double Height = S.Crown-(1.8+2.3*Canopy)*FMath::Square(U/.55);
	Height += Hood*1.6*FMath::Exp(-FMath::Square((U-.49)*17.));
	if (U>.55 && U<.84)
	{
		const double T = (U-.55)/.29;
		const double Ease = T*T*(3.-2.*T);
		const double Rail = S.Crown-1.8-2.3*Canopy+.565*Hood;
		Height=FMath::Lerp(Rail,S.Shoulder,Ease+.34*Canopy*(T-Ease));
		Height-=3.6*Canopy*sin(Pi*T)*T;
	}
	if (U>=.84)
	{
		const double A = (U-.84)*Pi/.32;
		Width = (.84+.16*sin(A))*S.Width;
		Height = S.Shoulder-(8+2*Canopy)*(1.-cos(A));
	}
	const double Sweep = At<0 ? 20*FMath::Square(FMath::Max(0.,-At-178)/48.) :
		-27*FMath::Square(FMath::Max(0.,At-181)/49.);
	return {At+Sweep*FMath::Pow(Width/S.Width,3.),Side*Width,Height};
}

// The character line kicks up into the rear arch while the sill tucks under it.
V Flank(double At,double Side,double H)
{
	const V Edge=Skin(At,Side);
	const double L=FMath::Clamp((Edge.Z-H)/(Edge.Z+40.),0.,1.);
	const double Door=FMath::SmoothStep(-96.,-47.,At)*FMath::SmoothStep(-105.,-65.,-At);
	const double Arc=FMath::Min(FMath::Abs(At-140),FMath::Abs(At+130));
	const double Return=FMath::SmoothStep(38.,62.,Arc);
	const double Scallop=Door*FMath::Square(sin(Pi*L))*2.53;
	const double Tumble=FMath::Square(L)*(3.4+1.18*Return);
	const double Shoulder=1.07*FMath::Exp(-FMath::Square((L-.18)*9))*Return;
	const double Lip=FMath::SmoothStep(31.,39.,Arc)*FMath::SmoothStep(-49.,-39.,-Arc)*.4;
	const double Bend=FMath::SmoothStep(184.,222.,FMath::Abs(At));
	return Edge+V(FMath::Sign(At)*Bend*(-Tumble+2*sin(2*Pi*L)),
		Side*(Shoulder-Scallop-Tumble+Lip*L),H-Edge.Z);
}

// Fascias and splitters share the same plan view as the top loft.
V Nose(bool Rear,double Lateral,double H)
{
	const double At=Rear ? -226. : 230.;
	const double Norm=FMath::Abs(Lateral)/(Rear ? 90. : 86.);
	const double S=Lateral<0 ? -1. : 1.;
	const double U=Norm<=.84 ? Norm : .84+.32/Pi*asin(FMath::Clamp((Norm-.84)/.16,0.,1.));
	const V Cap=Skin(At,S*U);
	const V Edge=Skin(At,S);
	const V Lip=Flank(At,S,H);
	const double T=FMath::SmoothStep(0.,16.,Cap.Z-H);
	const double In=FMath::SmoothStep(.0,1.,Norm);
	const double Contour=Rear ? 2.7*sin(H*.17)-1.4 : 2*cos(H*.22)-2.;
	const double Recess=Rear ? 6.*FMath::SmoothStep(0.,22.,-H) : 4.*FMath::SmoothStep(3.,14.,-H);
	return {Cap.X+(Lip.X-Edge.X)*In+(Rear ? -1. : 1.)*T*(1-In)*(Contour-Recess),
		Cap.Y+(Lip.Y-Edge.Y)*Norm,H};
}

void Glazing(FPanel* Part,double S)
{
	for (bool Front : {false,true})
	{
		auto Wind = [&](double U,double W)
		{
			const double Edge=W*W;
			const double At=Front ? FMath::Lerp(14.-5*Edge,85.-10*Edge,U) :
				FMath::Lerp(-159.+12*Edge,-59.-4*Edge,U);
			return Skin(At,S*W*(.538+.065*(Front?U:1-U)));
		};
		Part[Smoked].Grid(68,40,Up,[&](double U,double W){return Wind(U,W)+Up*.32;});
		Part[Glass].Grid(68,40,Up,[&](double U,double W){return Wind(.028+.944*U,.967*W)+Up*.53;});
		if (!Front)
		{
			// Faint demister and laminated-glass edge.
			for (int32 I=0; I<9; ++I)
				Part[Mesh].Grid(1,18,Up,[&](double U,double W)
				{return Wind(.09+.095*I+.0028*U,.933*W)+Up*.95;});
			Part[Carbon].Grid(36,3,Up,[&](double U,double W)
			{return Wind(.01+.96*U,.936+.015*W)+Up*.75;});
		}
	}
	// Rounded quarter lights and the sculpted main window sit inside a continuous seal.
	auto SideWindow = [&](double U,double W)
	{
		const double At=-108.+177.*U;
		const double Height=FMath::Clamp(FMath::Min((At+114.)/63.,(77-At)/56.),.02,1.);
		const double Rounding=1.-.075*FMath::Pow(FMath::Abs(2*W-1),6.);
		const double Corner=(U-.5)*2*FMath::Pow(FMath::Abs(2*W-1),5.);
		return Skin(At-5*Corner,S*(.778-.170*Height*Rounding*(1.-W)-.019*U));
	};
	const V Out=Y*S;
	Part[Smoked].Grid(90,18,Out,[&](double U,double W){return SideWindow(U,W)+Out*.42;});
	for (const auto& Span : {FVector2D(.035,.331),FVector2D(.361,.972)})
		Part[Glass].Grid(60,18,Out,[&](double U,double W)
		{return SideWindow(FMath::Lerp(Span.X,Span.Y,U)+.02*W,.065+.859*W)+Out*.70;});

	// The streamlined carbon mirror casing and its reflective inset pivot on a tapered arm.
	const V Mirror(48,S*103,35);
	Rod(Part[Carbon],{57,S*79,27},Mirror-7*Out,1.55);
	Rod(Part[Carbon],{43,S*78,27},Mirror-7*Out,1.1);
	Oval(Part[Carbon],Mirror,X*6.5,Out*10,Up*4.5);
	Oval(Part[Paint],Mirror+Up*.75+X*.7,X*6,Out*10.1,Up*4.35);
	Oval(Part[Gunmetal],Mirror-X*5.,X*2.2,Out*8.3,Up*3.7);
	Oval(Part[Alloy],Mirror-X*5.35,X*2.1,Out*7.8,Up*3.3);

	// Tail and windscreen sun strips.
	auto Banner = [&](double U,double W)
	{
		const double At=14.-5*W*W+U*(71.-5*W*W);
		return Skin(At,W*(.538+.065*U));
	};
	if (S>0)
	{
		Part[Decal].Grid(8,60,Up,[&](double U,double W)
		{return Banner(.01+.127*U,1.94*W-.97)+Up*.79;});
		Marking(Part[Ivory],Up,TEXT("KESTREL"),64.,6.,[&](double U,double W)
		{return Banner(.07-W/70.,-U/51.)+Up*1.0;});

		// Single center-lock race wiper.
		auto Wiper = [&](double T)
		{
			return Banner(.93-.80*T,-.16+.25*T)+Up*1.28;
		};
		for (int32 K=0; K<18; ++K) Rod(Part[Carbon],Wiper(K/18.),Wiper((K+1)/18.),.63,6);
		Rod(Part[Carbon],Banner(.98,-.44)+Up*1.8,Wiper(.38)+Up*1.3,.85);
	}
}

void Livery(FPanel* Part,double Side)
{
	const V Out=Side*Y;
	auto Door = [&](double At,double H,double D)
	{
		return Flank(At,Side,H)+D*Out;
	};
	// Door cutline and recessed flush release.
	const V Points[]={{-43,0,22},{-51,0,-24},{-47,0,-32},{59,0,-32},{66,0,-23},{67,0,18}};
	for (int32 K=0; K<5; ++K)
		Part[Carbon].Grid(54,1,Out,[&](double U,double W)
		{
			const V D=Points[K+1]-Points[K];
			const V P=Points[K]+D*U+(D^Y).GetSafeNormal()*W*.5;
			return Door(P.X,P.Z,.19);
		});
	Inset(Part[Smoked],Out,[&](double X0,double H){return Door(X0,H,.35);},-40,-26,8,11,1.7,1.);
	Inset(Part[Gunmetal],Out,[&](double X0,double H){return Door(X0,H,.55);},-39,-29,9,10,.5,1.);
	// Lower sill, diagonal strobe and side extraction slot.
	for (const auto& Region : {FVector2D(-221,-171),FVector2D(-89,99),FVector2D(181,228)})
	{
		Part[Decal].Grid(90,6,Out,[&](double U,double W)
		{
			const double At=FMath::Lerp(Region.X,Region.Y,U);
			return Door(At,-39.8+(9+7*sin(Pi*U))*W,.32);
		});
	}
	for (int32 K=0; K<3; ++K)
		Part[K==2 ? Flame : Ivory].Grid(4,42,Out,[&](double U,double W)
		{
			const double At=-89.+9*K+(K==2 ? 3:7)*U+53*W;
			return Door(At,-38+51*W,.53);
		});
	Inset(Part[Carbon],Out,[&](double A,double H){return Door(A,H,.66);},-85,-60,-32,4,5.,4.,2.);
	Inset(Part[Inlet],Out,[&](double A,double H){return Door(A,H,.88);},-84,-62,-30,2,4.,4.,2.);
	for (int32 I=0; I<5; ++I)
		Inset(Part[Gunmetal],Out,[&](double A,double H){return Door(A,H,1.17);},-81+I*.9,-64,-27+I*6,-26+I*6,.3);
	// Both sides read left to right.
	auto Bib = [&](double A,double H,double D){return Door(11.+Side*A,H-2,D);};
	Inset(Part[Decal],Out,[&](double A,double H){return Bib(A,H,.25);},-25,25,-20,20,2.5);
	Inset(Part[Ivory],Out,[&](double A,double H){return Bib(A,H,.46);},-24,24,-19,13,2.);
	Marking(Part[Ivory],Out,TEXT("KESTREL"),36,4.,[&](double A,double H){return Bib(A,H+16.5,.55);});
	Marking(Part[Inlet],Out,TEXT("07"),41,24.,[&](double A,double H){return Bib(A,H-3,.7);});
	Marking(Part[Ivory],Out,TEXT("GT"),17,8.,[&](double A,double H){return Door(48+Side*A,H-13,.47);});
	Marking(Part[Ivory],Out,TEXT("MOTORSPORT"),63,4.,[&](double A,double H){return Door(7+Side*A,H-30,.73);});

	// Multi-element side blades and end fences.
	Part[Carbon].Box({5,90*Side,-40},94,9,2.6);
	Part[Flame].Box({5,99.2*Side,-40},94,.3,.6);
	Part[Carbon].Block({-69,99*Side,-36},V(17,0,-4),Out,X*1.5+Up*2.);
	for (double Axle : {-130.,140.})
		Part[Inlet].Box({Axle,62*Side,-13},40,1,21);
}

void BuildShell(FPanel* Part)
{
	for (double Side : {-1.,1.})
	{
		const V Out=Y*Side;
		auto Stripe = [&](EFinish Finish,double L,double R,int32 Div)
		{
			Part[Finish].Grid(228,Div,Up+Side*Y,[&](double U,double W)
			{
				return Skin(-226+456*U,Side*FMath::Lerp(L,R,W));
			});
		};
		// A broad central spine, dark blue inner rails and fine warm pinstripes.
		Stripe(Decal,0,.105,5);
		Stripe(Paint,.105,.132,2);
		Stripe(Ivory,.132,.192,3);
		Stripe(Paint,.192,.55,19);
		Stripe(Paint,.55,.84,23);
		Stripe(Paint,.84,1.,16);
		Glazing(Part,Side);
		Livery(Part,Side);

		// Separate the hood and luggage hatch from the front and rear quarters.
		for (const auto& Length : {FVector2D(-220,-128),FVector2D(77,219)})
			Part[Carbon].Grid(81,1,Up,[&](double U,double W)
			{
				const double At=FMath::Lerp(Length.X,Length.Y,U);
				return Skin(At,Side*(.607+.006*W-.12*FMath::Pow(U,4.)))+Up*.24;
			});
		Part[Carbon].Grid(3,12,Up,[&](double U,double W){return Skin(219+U*.55,Side*W*.487)+Up*.21;});
		Part[Carbon].Grid(3,12,Up,[&](double U,double W){return Skin(-220+U*.55,Side*W*.607)+Up*.21;});

		// Recessed cooling louver pair following the curvature of the hood.
		auto Vent = [&](double U,double W)
		{
			return Skin(118+58*U+W*11,Side*(.255+W*(.24-.084*U)));
		};
		Part[Carbon].Grid(36,16,Up,[&](double U,double W){return Vent(U,W)+Up*.21;});
		Part[Inlet].Grid(36,16,Up,[&](double U,double W){return Vent(.028+.936*U,.05+.9*W)+Up*.38;});
		for (int32 K=0; K<6; ++K)
		{
			Part[Gunmetal].Grid(3,12,Up,[&](double U,double W)
			{return Vent(.084+.144*K+.10*U,.051+.905*W)+Up*(.48+U*1.9);});
			Part[Carbon].Grid(3,12,Up,[&](double U,double W)
			{return Skin(115+K*7+U*4+W*4,Side*(.776+.119*W))+Up*.32;});
		}

		for (auto Span : {FVector2D(-226,-169),FVector2D(-91,101),FVector2D(179,230)})
		{
			Part[Paint].Grid(int32(Span.Y-Span.X),24,Out,[&](double U,double W)
			{
				const double At=FMath::Lerp(Span.X,Span.Y,U);
				return Flank(At,Side,FMath::Lerp(Skin(At,Side).Z,-40.,W));
			});
		}

		// Return the rolled wheel openings inwards to form black wheel wells.
		for (double Axle : {-130.,140.})
		{
			auto Rim = [&](double T, double Extension=0.)
			{
				const double Radius=39.+Extension;
				return Flank(Axle-Radius*cos(Pi*T),Side,-16+Radius*sin(Pi*T));
			};
			Part[Paint].Grid(104,11,Out,[&](double U,double W)
			{
				const V Edge=Rim(U);
				return Flank(Edge.X,Side,FMath::Lerp(Edge.Z,Skin(Edge.X,Side).Z,W));
			});
			Part[Paint].Grid(104,8,Out,[&](double U,double W)
			{
				return Rim(U,2.4*W)+Out*(.18+1.4*sin(Pi*W));
			});
			Part[Carbon].Grid(104,3,Out,[&](double U,double W){return Rim(U,W*.85)+Out*.77;});
			Part[Inlet].Grid(104,1,-Up,[&](double U,double W){return Rim(U)-Out*W*45;});
			for (double T : {0.,1.})
				Part[Inlet].Grid(1,1,X*(1.-2*T),[&](double U,double W){return Rim(T)-Out*W*45-Up*U*24;});
		}

		auto FrontLight = [&](double U,double W)
		{
			const double D=FMath::Pow(FMath::Abs(W*2-1),4.);
			const double At=FMath::Lerp(218.-10.*W-3*D,197.-9*W+4*D,U);
			return Skin(At,Side*(.611+.312*W+.021*U));
		};
		Part[Smoked].Grid(24,38,Up,[&](double U,double W){return FrontLight(U,W)+Up*.36;});
		Part[Gunmetal].Grid(8,38,Up,[&](double U,double W){return FrontLight(.1+.78*U,.04+.92*W)+Up*.57;});
		for (int32 K=0;K<3;++K)
		{
			auto Eye = [&](double U,double W){return FrontLight(.24+.56*U,.087+.28*K+.25*W);};
			Part[Inlet].Grid(10,12,Up,[&](double U,double W){return Eye(U,W)+Up*.89;});
			Part[Alloy].Grid(8,10,Up,[&](double U,double W){return Eye(.11+.78*U,.12+.76*W)+Up*1.13;});
			Part[Glass].Grid(6,8,Up,[&](double U,double W){return Eye(.23+.54*U,.23+.54*W)+Up*1.31;});
			Part[WhiteLED].Grid(4,7,Up,[&](double U,double W){return Eye(.33+.24*U,.21+.58*W)+Up*1.58;});
		}
		Part[WhiteLED].Grid(3,36,Up,[&](double U,double W)
		{return FrontLight(.083+.077*U,.05+.87*W)+Up*1.24;});
		Part[WhiteLED].Grid(12,3,Up,[&](double U,double W)
		{return FrontLight(.10+.79*U,.90+.034*W)+Up*1.24;});
	}
	// Flush roof vent, pit antenna, and upper windshield molding.
	Oval(Part[Decal],V(-16,0,72.3),X*25,Y*14.4,Up*4.9);
	Oval(Part[Carbon],V(1,0,74.),X*5.,Y*9.6,Up*2.42);
	Oval(Part[Inlet],V(3.1,0,74.),X*3.,Y*8.8,Up*1.97);
	Oval(Part[Carbon],V(-46,0,71.3),X*5.4,Y*2.8,Up*1.18);
	Rod(Part[Carbon],V(-46,0,71.8),V(-51.,0,86.),.28);
	Part[Carbon].Box({0,0,-40},204,56,1.5);
}

void RearFascia(FPanel* Part)
{
	auto Deck = [](double U,double H,double D=0.)
	{
		return Nose(true,U,H)-X*D;
	};

	// Continuous upper lamp panel, separate red lenses, light bars and swept direction indicators.
	Inset(Part[Smoked],-X,[&](double A,double H){return Deck(A,H,.63);},-86,86,1,19,4.,0.,-1.7);
	Inset(Part[Decal],-X,[&](double A,double H){return Deck(A,H,.93);},-34,34,2.5,17,3.,0.,-3.);
	Marking(Part[Alloy],-X,TEXT("KESTREL"),53,5.6,[&](double A,double H){return Deck(A,H+9.1,1.48);});
	for (double S : {-1.,1.})
	{
		auto Lens = [&](double A,double H,double D)
		{
			const double Rise=4.5*FMath::SmoothStep(28.,82.,A);
			return Deck(S*A,H+Rise,D);
		};
		Inset(Part[TailLens],-X,[&](double A,double H){return Lens(A,H,1.26);},34,82,3.4,13,3.,-2.,-4.);
		// The light pipe curves around the rear quarter rather than stopping on a flat panel.
		auto Beam = [&](double U,double W)
		{
			const double A=30+52*U+1.7*W;
			const double H=10.3+2.*W+1.3*sin(Pi*U);
			return Lens(A,H,1.82+.64*sin(Pi*W));
		};
		Part[Red].Grid(54,6,-X,[&](double U,double W){return Beam(U,W);});
		Part[Alloy].Grid(54,2,-X,[&](double U,double W)
		{return Lens(28+54*U,13.26+W*.53+1.12*sin(Pi*U),1.51);});
		Part[Red].Grid(44,4,-X,[&](double U,double W)
		{return Lens(39+41*U+1.1*W,4.8+1.4*W-.82*sin(Pi*U),1.81+.43*sin(Pi*W));});
		for (int32 I=0;I<13;++I)
			Part[Red].Grid(2,4,-X,[&](double U,double W)
			{return Lens(41+3.*I+1.13*U+2.*W,6.94+W*2.48,1.69);});
		Part[Red].Grid(6,4,-X,[&](double U,double W)
		{return Lens(78.9+1.64*U+4*W,4.9+7.15*W,1.78);});

		// Deep corner scallops with nested cooling blades.
		Inset(Part[Carbon],-X,[&](double A,double H){return Deck(S*A,H,.53);},60,85,-37,-5,3.,2.5,1.);
		Inset(Part[Inlet],-X,[&](double A,double H){return Deck(S*A,H,.86);},63,83,-35,-8,3.,2.5,1.);
		for (int32 I=0;I<4;++I)
			Part[Alloy].Grid(14,3,-X,[&](double U,double W)
			{return Deck(S*(64+I*.68+17*U),-30+I*6-2.7*U+1.18*W,1.4+3.*W);});
		Part[TailLens].Grid(14,3,-X,[&](double U,double W)
		{return Deck(S*(67+15*U),-4.-1.4*U+1.8*W,.96);});

		// Riveted lower canard stretching from lamp to side.
		for (int32 I=0;I<2;++I)
		{
			auto Fin = [&](double U,double W)
			{
				const double A=53+33*U;
				return Deck(S*A,-33+6*I+2*U+3*W,1.3+(4+5*U)*W);
			};
			Part[Carbon].Grid(31,4,Up,[&](double U,double W){return Fin(U,W);});
			Part[Flame].Grid(31,1,-X,[&](double U,double W){return Fin(U,1.)-.52*Up*W;});
		}
	}

	// Under-bumper cutout and diamond expanded-metal grille.
	Inset(Part[Carbon],-X,[&](double A,double H){return Deck(A,H,.66);},-66,66,-40,-6,4.,0,10.);
	Inset(Part[Inlet],-X,[&](double A,double H){return Deck(A,H,1.13);},-60,60,-33,-8,3.,0,7.);
	MeshScreen(Part[Mesh],-X,[&](double A,double H){return Deck(A,H-20,1.75);},51,10.7,3.);
	for (double S : {-1.,1.})
	{
		// Titanium exhausts. Bored double walls, carbon surrounds and ceramic liners.
		const V P(-215,S*22.,-18.);
		Part[Carbon].Turn(P,-X,Y,-1,11.8,12,11.8,Y);
		Part[Carbon].Turn(P,-X,Y,12,11.8,13,9.6,-X);
		Part[Inlet].Turn(P,-X,Y,13,9.6,10,8.,-X);
		Part[Gunmetal].Turn(P,-X,Y,7,8.5,17,8.2,Y);
		Part[Bronze].Turn(P,-X,Y,14,8.64,16,8.48,Y);
		Part[Alloy].Turn(P,-X,Y,16,8.5,17.5,8.1,-X);
		Part[Alloy].Turn(P,-X,Y,17.5,8.1,17.5,7.6,-X);
		Part[Gunmetal].Turn(P,-X,Y,17.5,7.6,15,7.6,-Y);
		Part[Inlet].Turn(P,-X,Y,15,7.6,9,7.4,-Y);
		Part[Inlet].Turn(P,-X,Y,10,7.5,10,.005,-X);

		for (int32 I=0;I<10;++I)
		{
			const double Angle=2*Pi*I/10.;
			Oval(Part[Gunmetal],P-X*12.9+10.6*(cos(Angle)*Y+sin(Angle)*Up),X*.3,Y*.41,Up*.41);
		}

		// Carbon diffuser tunnel outer wall plus side strakes. The upper bumper tucks over the ramp.
		Part[Carbon].Grid(40,18,-X+Up,[&](double U,double W)
		{
			const double A=U*84;
			const double Lift=13.*FMath::Square(U);
			return V(-232+8*U*U+10*W,S*A,-40+W*(9.+Lift));
		});
		for (double D : {12.,32.,51.,69.})
		{
			const double End=-236+.0012*D*D;
			const double Lift=12.*D*D/(84*84);
			Part[Carbon].Block({End+9.,D*S,-37.+Lift*.5},X*9.,Y*1.23,V(3,0,7+Lift*.5));
			Part[Gunmetal].Block({End-.18,D*S,-37.+Lift*.5},X*.26,Y*1.24,V(3,0,7+Lift*.5));
		}
		Part[Carbon].Grid(24,5,-X,[&](double U,double W)
		{return V(-232+8*U*U-2*W,84*U*S,-40-1.8*W);});
	}

	// FIA-style central rain light and tiny LED matrix.
	Part[Carbon].Box({-229,0,-30},4,7.5,4.2);
	Part[TailLens].Box({-233.1,0,-30},.35,6.1,3.2);
	for (int32 R=-1;R<=1;++R)
		for (int32 C=-2;C<=2;++C)
			Part[Red].Box({-233.6,C*2.24,-30+R*1.93},.17,.68,.55);

	// Ducktail lip, deck fasteners and asymmetric series plaque.
	for (double S : {-1.,1.})
	{
		Part[Carbon].Grid(64,7,Up,[&](double U,double W)
		{
			const V P=Skin(-222+6*W,S*.965*U);
			return P+V(-3.1*(1-W),0,(1-W)*2.8+.38);
		});
		for (double At : {-193.,-149.})
		{
			const V P=Skin(At,S*.576);
			Oval(Part[Smoked],P,X*3.5,Y*2.4,Up*.61);
			Oval(Part[Alloy],P+Up*.51,X*2.2,Y*1.56,Up*.37);
			Rod(Part[Carbon],P-X*1.7+Up*.86,P+X*1.7+Up*.86,.31);
		}
	}
	Marking(Part[Ivory],-X,TEXT("GT"),10,3.45,[&](double A,double H){return Deck(48+A,-3.+H,.97);});
}

void BuildEnds(FPanel* Part)
{
	for (bool Rear : {false,true})
	{
		const double Width=Rear ? 90. : 86.;
		const V Dir=Rear ? -X : X;
		const double At=Rear ? -226. : 230.;
		Part[Paint].Grid(148,32,Dir,[&](double U,double W)
		{
			const V Edge=Skin(At,2*U-1.);
			return Nose(Rear,Edge.Y,FMath::Lerp(-40.,Edge.Z,W));
		});
		for (double H : {-39.7,-43.})
			Part[Carbon].Grid(120,1,H>-40 ? Up : -Up,[&](double U,double W)
			{
				V P=Nose(Rear,Width*(2*U-1.),H);
				P.Y*=1.05;
				P.X=FMath::Lerp(P.X+Dir.X*(Rear ? 7. : 13.),Dir.X*184,W);
				return P;
			});
		for (int32 I=0;I<2;++I)
			Part[I ? Flame : Carbon].Grid(120,1,Dir,[&](double U,double W)
			{
				V P=Nose(Rear,Width*(2*U-1.),I ? -40.5-W*.7 : -39.7-W*3.3);
				P.Y*=1.05;
				return P+Dir*((Rear ? 7. : 13.)+I*.29);
			});
	}
	RearFascia(Part);

	// Wide front brake ducts flank the central radiator and lower blade.
	auto Grille=[](double A,double H,double D){return Nose(false,A,H)+X*D;};
	Inset(Part[Carbon],X,[&](double A,double H){return Grille(A,H,.55);},-53,53,-39,-10,4.,0.,9.);
	Inset(Part[Inlet],X,[&](double A,double H){return Grille(A,H,1.2);},-50,50,-37,-12,3.,0.,9.);
	MeshScreen(Part[Mesh],X,[&](double A,double H){return Grille(A,H-24,1.87);},41.,10.7,2.5);
	for (double S : {-1.,1.})
	{
		Inset(Part[Carbon],X,[&](double A,double H){return Grille(S*A,H,.7);},55,81,-39,-8,4.,-2.,-1.);
		Inset(Part[Inlet],X,[&](double A,double H){return Grille(S*A,H,1.17);},57,79,-37,-10,4.,-2.,-1.);
		MeshScreen(Part[Mesh],X,[&](double A,double H){return Grille(S*(67+A),H-24,1.55);},9,10.6,2.4);
		for (int32 I=0;I<3;++I)
		{
			Part[Carbon].Grid(22,3,X+Up,[&](double U,double W)
			{
				return Grille(S*(53+29*U),-34+I*8+4*U+1.55*W,1.8+W*4.3);
			});
			Part[Gunmetal].Grid(20,1,X,[&](double U,double W)
			{return Grille(S*(53+29*U),-33+I*8+4*U+W*.6,6.27);});
		}
		Part[WhiteLED].Grid(34,3,X,[&](double U,double W)
		{return Grille(S*(56+25*U),-5+1.5*U+1.1*W,1.14);});
		Rod(Part[Alloy],Grille(S*44,-35.,-.4),Grille(S*44,-41.,10.),.47);
		Part[Carbon].Box(Grille(S*44,-40.,10.),1.,1.1,1.);
	}
	Marking(Part[Alloy],X,TEXT("KESTREL"),34.,3.9,[&](double A,double H){return Grille(-A,-6.7+H,1.15);});
}

// Lift the lower body corners into the end of each wheel opening. The swept
// section is deliberately confined to the vertical return under the bumper.
void CutAwayCorners(FModel& Body)
{
	for (FPanel& Panel : Body.Part)
	{
		for (V& P : Panel.Points)
		{
			const double End=FMath::SmoothStep(150.,184.,FMath::Abs(P.X));
			const double Corner=FMath::SmoothStep(52.,93.,FMath::Abs(P.Y));
			const double Lower=FMath::SmoothStep(8.,42.,-P.Z);
			P.Z+=End*Corner*Lower*(P.X<0 ? 11. : 4.);
		}
	}
}

void BuildWing(FPanel* Part)
{
	// Swept, inverted aerofoil with a rolled leading edge and a Gurney flap.
	auto Blade=[](double U,double W,double Depth=0.)
	{
		const double Sweep=W*W;
		const double Camber=6.8*(1-U)-2.35*sin(Pi*U);
		const double Thickness=.52+3.6*FMath::Sqrt(FMath::Max(0.,sin(Pi*U)))*(.4+.6*U);
		return V(-226.+37*U-Sweep*6,W*97.,58+Camber+Sweep*4.-Depth*Thickness);
	};
	for (double Depth : {0.,1.})
		Part[Carbon].Grid(32,64,Depth==0 ? Up : -Up,[&](double U,double W){return Blade(U,2*W-1,Depth);});
	for (double U : {0.,1.})
		Part[Carbon].Grid(64,1,U==0 ? -X : X,[&](double T,double W){return Blade(U,2*T-1.,W);});
	Part[Gunmetal].Grid(64,2,-X,[&](double U,double W){return Blade(0.,2*U-1.)-Up*W*1.78;});
	Part[Paint].Grid(2,64,Up,[&](double U,double W){return Blade(.038*U,W*2-1.)+Up*.15;});
	Marking(Part[Ivory],Up,TEXT("KESTREL"),103.,22.,[&](double U,double W)
	{return Blade(.48+W/37.,U/97.)+Up*.24;});

	for (double S : {-1.,1.})
	{
		const V Out=Y*S;
		// Forked aluminum uprights and their bolt heads.
		const V Foot(-196,S*47,30);
		Part[Carbon].Box(Foot,16,3.3,1.42);
		Part[Gunmetal].Block(Foot+V(-7,0,14),V(-10,0,14),Out*1.15,X*3.42);
		Part[Carbon].Block(Foot+V(-10,0,14),V(-10,0,14),Out*1.39,X*1.68);
		Part[Carbon].Block(Foot+V(-13,0,14),V(-1,0,14),Out*1.25,X*2.57);
		Part[Carbon].Box({-207,S*47,56},11.5,1.54,2.3);
		for (double At : {-209.,-196.,-183.})
			Oval(Part[Alloy],V(At,47*S,31.4),X*.86,Y*.86,Up*.43);

		// Rounded blade endplates with return flanges, miniature fasteners and race numbers.
		auto Fence = [&](double U,double W,double D)
		{
			const double Front=-197.+3.1*W;
			const double Back=-229.-7*W;
			const double Round=FMath::Pow(FMath::Abs(2*W-1.),8.)*2.8;
			return V(FMath::Lerp(Back+Round,Front-Round,U),S*(97+D),
				48.+5.*U+W*(23.-9*U)+1.3*sin(U*Pi));
		};
		for (double D : {-.85,.85})
			Part[Decal].Grid(18,18,Y*S*D,[&](double U,double W){return Fence(U,W,D);});
		for (double End : {0.,1.})
		{
			Part[Gunmetal].Grid(18,1,Up*(2*End-1),[&](double U,double W){return Fence(U,End,1.7*W-.85);});
			Part[Carbon].Grid(18,1,X*(2*End-1),[&](double U,double W){return Fence(End,U,1.7*W-.85);});
		}
		Part[Paint].Grid(18,4,Out,[&](double U,double W){return Fence(U,.83+.17*W,1.);});
		Part[Flame].Grid(16,2,Out,[&](double U,double W){return Fence(U,.756+.038*W,1.);});
		Marking(Part[Ivory],Out,TEXT("07"),17,9,[&](double A,double H)
		{return V(-215+A*S,98.29*S,57.7+H);});
		for (double U : {.10,.89})
		{
			const V P=Fence(U,.65,1.04);
			Oval(Part[Alloy],P,X*.76,Out*.4,Up*.76);
			Oval(Part[Carbon],P+Out*.36,X*.31,Out*.18,Up*.31);
		}
		for (int32 K=0; K<4; ++K)
		{
			Part[K==0 ? Flame : (K==3 ? Paint : Ivory)].Grid(22,3,Up,[&](double U,double W)
			{
				const double T=S*(.61+.066*K+.092*U+(K==3 ? .075 : .041)*W);
				return Blade(.11+.84*U,T)+Up*.20;
			});
		}
	}
}

// Forged split spokes, cross-drilled rotor, center lock and molded racing slick.
void BuildWheel(FPanel* Part,double Side)
{
	const V Out = Y*Side;
	auto Ring = [&](EFinish Finish,double D0,double R0,double D1,double R1,V Normal)
	{
		Part[Finish].Turn(V::ZeroVector,Out,X,D0,R0,D1,R1,Normal,80);
	};
	Ring(Rubber,-12,34,12,34,X);
	for (double S : {-1.,1.})
	{
		Part[Rubber].Grid(80,9,X,[&](double U,double W)
		{
			const double T=Pi*(2*U-1), A=Pi*.5*W;
			return (X*cos(T)+Up*sin(T))*(31+3*cos(A))+Out*S*(12+3*sin(A));
		});
		Ring(Rubber,15*S,31,15*S,25,S*Out);
		Ring(Carbon,15*S,25,15*S,23,S*Out);
	}
	Ring(Carbon,-15,23,15,23,-X);
	Ring(Inlet,-8,23,-8,.02,-Out);
	Ring(Carbon,15.1,30.45,15.1,30.1,Out);
	Ring(Carbon,15.1,26.1,15.1,25.75,Out);
	for (double S : {-1.,1.})
	{
		Marking(Part[Ivory],Out,TEXT("VECTOR"),27,2.45,[&](double U,double W)
		{
			const double T=U/28.;
			return (Side*X*sin(T)+Up*cos(T))*(S*(28.3+W))+Out*15.16;
		});
		const V Mark=S*28.3*X;
		Part[Flame].Block(Mark+Out*15.15,Out*.11,Up*1.8,X*.77);
	}
	// Rim bead rolls around a recessed race rotor.
	Ring(Bronze,15.1,24.8,15.45,23.82,Out);
	Ring(Alloy,15.45,23.82,15.48,23.4,Out);
	Ring(Bronze,15.48,23.4,14,22.16,Out);
	Ring(Gunmetal,14,22.16,9,22.,-X);
	Ring(Alloy,5.5,20,5.5,.02,Out);
	Ring(Gunmetal,5.6,20,5.6,19.6,Out);
	Ring(Gunmetal,5.6,10.5,5.6,9.9,Out);
	Ring(Carbon,5.6,9.9,5.6,.02,Out);
	Ring(Bronze,11.5,7.8,12.7,5.6,Out);
	Ring(Carbon,12.7,5.6,12.7,.1,Out);
	Ring(Alloy,13.5,4.6,13.9,4.,Out);
	Part[Bronze].Turn(V::ZeroVector,Out,X,13.,3.7,15.16,3.7,X,6);
	Part[Paint].Turn(V::ZeroVector,Out,X,15.16,3.7,15.16,.02,Out,6);
	Ring(Inlet,15.24,2.5,15.24,.02,Out);

	for (int32 K=0; K<40; ++K)
	{
		const double Angle = K*Pi/20;
		const V Radius = X*cos(Angle)+Up*sin(Angle);
		const V Cross = X*sin(Angle)-Up*cos(Angle);
		Part[Gunmetal].Block(Radius*15.6+Out*5.68,Radius*3.3+Cross*1.67,Cross*.11,Out*.05);
		for (double R : {12.,16.,18.})
			Part[Inlet].Block(Radius*R+Out*5.74,Radius*.36,Cross*.4,Out*.06);
		if (K%8!=0) continue;
		Part[Alloy].Turn(Radius*5.,Out,X,12.7,.5,13.4,.5,X,8);
		for (double Arm : {-1.,1.})
		{
			auto Spoke = [&](double U,double W,double D)
			{
				const double Distance=FMath::Lerp(5.7,23.1,U);
				const double Sweep=Arm*(1.+5.74*U*U)+(W*2-1)*(1.25-.5*U);
				return Radius*Distance+Cross*Sweep+Out*(11.9+U*2.32+D);
			};
			Part[Bronze].Grid(14,4,Out,[&](double U,double W)
			{return Spoke(U,W,.55*sin(Pi*W));});
			for (double Edge : {0.,1.})
				Part[Bronze].Grid(14,1,Cross*(2*Edge-1),[&](double U,double W)
				{return Spoke(U,Edge,-2.27*W);});
		}
	}
}

void BuildCaliper(FPanel* Part,double S)
{
	// Caliper travels with the upright but does not rotate with the brake disc.
	const V Out=Y*S;
	const V Center=-X*16.4+Out*7.83;
	Part[Caliper].Box(Center,3.22,1.67,7.38);
	for (double Tip : {-1.,1.})
		Part[Caliper].Block(Center+X*1.28+Up*Tip*7.,X*3.38+Up*(Tip*1.33),Out*1.72,Up*1.55-X*Tip*.77);
	for (double H : {-4.,4.})
		Part[Gunmetal].Turn(Center+Up*H,Out,X,1.8,.93,1.8,.01,Out,10);
	Part[Carbon].Block(Center+Out*1.83,X*.73,Out*.21,Up*2.8);
}

V Hub(int32 I) {return V(I<2 ? 140 : -130,I%2 ? 82 : -82,-16);}
}

ATourCarBody::ATourCarBody()
{
	PrimaryActorTick.bCanEverTick = false;
	auto MakePart = [&](FName Label)
	{
		auto* Mesh = CreateDefaultSubobject<UProceduralMeshComponent>(Label);
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Mesh->SetGenerateOverlapEvents(false);
		Mesh->SetCanEverAffectNavigation(false);
		return Mesh;
	};
	Shell = MakePart(TEXT("Coachwork"));
	SetRootComponent(Shell);
	for (int32 I=0; I<4; ++I)
	{
		Wheels[I] = MakePart(*FString::Printf(TEXT("Wheel%d"),I));
		Wheels[I]->SetupAttachment(Shell);
		Wheels[I]->SetRelativeLocation(TourCoachwork::Hub(I));
		Calipers[I] = MakePart(*FString::Printf(TEXT("Caliper%d"),I));
		Calipers[I]->SetupAttachment(Shell);
		Calipers[I]->SetRelativeLocation(TourCoachwork::Hub(I));
	}
}

void ATourCarBody::BeginPlay()
{
	Super::BeginPlay();
	using namespace TourCoachwork;
	UMaterialInstanceDynamic* Materials[NumFinishes] = {};
	if (auto* Base = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork")))
	{
		for (int32 I=0; I<NumFinishes; ++I)
		{
			auto* M = UMaterialInstanceDynamic::Create(Base,this);
			M->SetScalarParameterValue(TEXT("Lacquer"),Finishes[I].Coat);
			M->SetVectorParameterValue(TEXT("Color"),Finishes[I].Color);
			M->SetScalarParameterValue(TEXT("Metallic"),Finishes[I].Metallic);
			M->SetScalarParameterValue(TEXT("Roughness"),Finishes[I].Roughness);
			M->SetScalarParameterValue(TEXT("Glow"),Finishes[I].Glow);
			Materials[I] = M;
		}
		TailLights = Materials[Red];
	}
	FModel Body;
	BuildShell(Body.Part);
	BuildEnds(Body.Part);
	BuildWing(Body.Part);
	CutAwayCorners(Body);
	Body.Submit(Shell,Materials);
	for (int32 I=0; I<2; ++I)
	{
		FModel Wheel;
		BuildWheel(Wheel.Part,I ? 1 : -1);
		Wheel.Submit(Wheels[I],Materials);
		Wheel.Submit(Wheels[I+2],Materials);
		FModel Brakes;
		BuildCaliper(Brakes.Part,I ? 1 : -1);
		Brakes.Submit(Calipers[I],Materials);
		Brakes.Submit(Calipers[I+2],Materials);
	}
}

void ATourCarBody::SetWheelPose(int32 Index,float SteerDegrees,float SpinDegrees,float VerticalOffsetCm)
{
	if (Index<0 || Index>=4) return;
	Wheels[Index]->SetRelativeLocationAndRotation(
		TourCoachwork::Hub(Index)+FVector::UpVector*VerticalOffsetCm,
		FRotator(-SpinDegrees,SteerDegrees,0).Quaternion());
	Calipers[Index]->SetRelativeLocationAndRotation(
		Wheels[Index]->GetRelativeLocation(), FRotator(0.,SteerDegrees,0.).Quaternion());
}

void ATourCarBody::SetBrakeLights(bool bActive)
{
	if (!TailLights || bBraking==bActive) return;
	bBraking = bActive;
	TailLights->SetScalarParameterValue(TEXT("Glow"),bActive ? 16.f : TourCoachwork::Finishes[TourCoachwork::Red].Glow);
}


#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCarGeometryTest, "UnrealTour.Vehicle.Geometry",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCarGeometryTest::RunTest(const FString& Parameters)
{
	using namespace TourCoachwork;
	auto Validate = [this](const FModel& Model)
	{
		for (const FPanel& Panel : Model.Part)
		{
			const int32 Count = Panel.Points.Num();
			if (Count!=Panel.Normals.Num() || Count!=Panel.UV.Num() || Count!=Panel.Tangents.Num() || Panel.Faces.Num()%3)
			{
				AddError(TEXT("Invalid vertex stream lengths"));
				return;
			}
			for (int32 I=0; I<Count; ++I)
			{
				if (Panel.Points[I].ContainsNaN() || !Panel.Normals[I].IsNormalized())
				{
					AddError(TEXT("Invalid vertex position or normal"));
					return;
				}
			}
			for (int32 Index : Panel.Faces)
				if (!Panel.Points.IsValidIndex(Index))
				{
					AddError(TEXT("Triangle references missing vertex"));
					return;
				}
		}
	};
	FModel Body;
	BuildShell(Body.Part);
	BuildEnds(Body.Part);
	BuildWing(Body.Part);
	CutAwayCorners(Body);
	Validate(Body);
	TestTrue(TEXT("Painted shell and tail lamps"), !Body.Part[Paint].Faces.IsEmpty() && !Body.Part[Red].Faces.IsEmpty());
	for (int32 I=0; I<4; ++I)
	{
		FModel Wheel;
		BuildWheel(Wheel.Part,I%2 ? 1 : -1);
		Validate(Wheel);
		FModel Brakes;
		BuildCaliper(Brakes.Part,I%2 ? 1 : -1);
		Validate(Brakes);
		double Radius = 0;
		for (const V& P : Wheel.Part[Rubber].Points)
			Radius = FMath::Max(Radius,FMath::Sqrt(P.X*P.X+P.Z*P.Z));
		TestTrue(TEXT("Tire radius matches contact model"),FMath::IsNearlyEqual(Radius,34.,1.e-4));
		TestTrue(TEXT("Tire touches ground at neutral travel"),FMath::IsNearlyEqual(Hub(I).Z-Radius,-50.,1.e-4));
	}
	TestTrue(TEXT("Wheelbase and track in cm"),Hub(0).X-Hub(2).X==270 && Hub(1).Y-Hub(0).Y==164);
	return !HasAnyErrors();
}
#endif
