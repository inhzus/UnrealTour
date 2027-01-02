#include "TourCarBody.h"
#include "VehicleModel.h"
#include "TourVehicleRegistry.h"
#include "../Rendering/TourCameraOptics.h"
#include "../Rendering/TourExhaustBackfire.h"
#include "../Rendering/TourLookDev.h"
#include "../Rendering/TourVfxQuadMeshComponent.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/DecalComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "UnrealClient.h"
#include "ProceduralMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture.h"
#include "Engine/Texture2D.h"
#include "Engine/TextureLightProfile.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "UObject/ConstructorHelpers.h"

namespace TourCoachwork
{
using V = FVector;
constexpr double Pi = UE_DOUBLE_PI;
const V Up(0,0,1), X(1,0,0), Y(0,1,0);

enum EFinish
{
	Paint, Carbon, Inlet, Glass, Ivory, Alloy, Rubber, Red, WhiteLED, Bronze,
	Decal, Smoked, TailLens, Gunmetal, Flame, Mesh, Caliper, TailBrake, Ceramic, Stripe, NumFinishes
};

static const TCHAR* FinishNames[] = {
	TEXT("Paint"), TEXT("Carbon"), TEXT("Inlet"), TEXT("Glass"), TEXT("Ivory"),
	TEXT("Alloy"), TEXT("Rubber"), TEXT("Red"), TEXT("WhiteLED"), TEXT("Bronze"),
	TEXT("Decal"), TEXT("Smoked"), TEXT("TailLens"), TEXT("Gunmetal"), TEXT("Flame"),
	TEXT("Mesh"), TEXT("Caliper"), TEXT("TailBrake"), TEXT("Ceramic"), TEXT("Stripe")
};
static_assert(UE_ARRAY_COUNT(FinishNames)==NumFinishes);

struct FFinish
{
	FLinearColor Color;
	float Metallic, Roughness, Glow, Coat;
	float CoatRoughness, Flake, CarbonWeave, BrushedMetal, RubberGrain;
};
const FFinish Finishes[] = {
	// Color                     Metal  Rough  Glow   Coat   CoatR  Flake  Carb   Brush  Rubb
	{{1.f,.44f,.003f},           .36f,  .16f,  0.f,   TourVehiclePbr::GlossCoatWeight, TourVehiclePbr::GlossCoatRoughness, .62f,  0.f,   0.f,   0.f},   // Paint: vivid SU7 Ultra Lightning Yellow
	{{.014f,.016f,.020f},        TourVehiclePbr::AutoclaveCarbonMetallic, TourVehiclePbr::AutoclaveCarbonRoughness, 0.f, TourVehiclePbr::AutoclaveCarbonClearCoat, TourVehiclePbr::AutoclaveCarbonRoughness, 0.f, 1.0f, 0.f, 0.f}, // Carbon: autoclave satin 2x2 twill weave (> Epic 0.36)
	{{.002f,.0025f,.003f},       0.f,   .88f,  0.f,   0.f,   .18f,  0.f,   0.f,   0.f,   0.f},   // Inlet: deep matte cavity & shutlines
	{{.028f,.054f,.084f,.96f},    0.f,   0.f,   0.f,   0.f,   .04f,  0.f,   0.f,   0.f,   0.f},   // Glass: glazing tint & opacity
	{{.92f,.90f,.85f},           .08f,  .26f,  0.f,   .35f,  .06f,  0.f,   0.f,   0.f,   0.f},   // Ivory: crisp plate & livery lettering
	{{.70f,.73f,.77f},           .94f,  .17f,  0.f,   .20f,  .05f,  0.f,   0.f,   1.0f,  0.f},   // Alloy: CNC machined / brushed metal
	{{.020f,.021f,.023f},        0.f,   .72f,  0.f,   0.f,   .20f,  0.f,   0.f,   0.f,   1.0f},  // Rubber: vulcanized satin tire rubber
	{{1.f,.003f,.016f},          .05f,  .14f,  TourVehicleRegistry::Su7TailLightIdleGlow, .45f, .04f, 0.f, 0.f, 0.f, 0.f}, // Red: ACES-safe crimson LED running light blades
	{{.82f,.93f,1.f},            .05f,  .12f,  8.5f,  .30f,  .04f,  0.f,   0.f,   0.f,   0.f},   // WhiteLED: headlamp DRL & projectors
	{{.55f,.36f,.16f},           .84f,  .24f,  0.f,   .35f,  .05f,  0.f,   0.f,   .70f,  0.f},   // Bronze: forged bronze hardware
	{{.008f,.023f,.041f},        .52f,  .24f,  0.f,   .40f,  .05f,  0.f,   0.f,   0.f,   0.f},   // Decal: deep gloss racing blue
	{{.006f,.007f,.010f},        .08f,  .11f,  0.f,   .82f,  .035f, 0.f,   0.f,   0.f,   0.f},   // Smoked: piano-black trim & weatherstrip
	{{.28f,.004f,.008f},         .35f,  .13f,  TourVehicleRegistry::Su7TailLensReflectorGlow, .70f, .04f, 0.f, 0.f, 0.f, 0.f}, // TailLens: passive lower-bumper ruby reflector (0 self-glow)
	{{.045f,.050f,.060f},        .90f,  .27f,  0.f,   .25f,  .06f,  0.f,   0.f,   .65f,  0.f},   // Gunmetal: dark satin forged wheel metal
	{{1.f,.32f,.01f},            .14f,  .22f,  .65f,  .40f,  .05f,  0.f,   0.f,   0.f,   0.f},   // Flame: motorsport amber side marker
	{{.030f,.036f,.042f},        .60f,  .42f,  0.f,   0.f,   .18f,  0.f,   0.f,   0.f,   0.f},   // Mesh: dark metallic grille mesh
	{{1.f,.47f,.016f},           .30f,  .23f,  0.f,  .60f,  .05f,  0.f,   0.f,   .25f,  0.f},   // Caliper: yellow Akebono-style painted caliper
	{{.16f,.003f,.006f},         .05f,  .14f,  TourVehicleRegistry::Su7TailBrakeIdleGlow, .50f, .04f, 0.f, 0.f, 0.f, 0.f}, // TailBrake: darkened smoked-ruby unlit 3rd brake & chambers
	{{.095f,.102f,.115f},        .64f,  .36f,  0.f,   .08f,  .14f,  0.f,   0.f,   .58f,  0.f},   // Ceramic: carbon-ceramic brake rotor friction face
	{{.125f,.130f,.140f},        .28f,  .33f,  0.f,  .55f,  .09f,  0.f,   0.f,   0.f,   0.f}    // Stripe: satin anthracite Classic livery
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
		// Differentiate the patch at the vertex itself. Using the chord between
		// neighboring vertices biases the normal on unevenly spaced lofts and
		// produces different highlights on either side of a material boundary.
		const double Du=.001/Nu, Dv=.001/Nv;
		auto NormalAt = [&](double U, double W, V& Tangent)
		{
			const V A=Surface(FMath::Min(1.,U+Du),W)-Surface(FMath::Max(0.,U-Du),W);
			const V B=Surface(U,FMath::Min(1.,W+Dv))-Surface(U,FMath::Max(0.,W-Dv));
			Tangent=A.GetSafeNormal(1.e-24);
			return (Tangent ^ B).GetSafeNormal(1.e-24);
		};
		V Axis;
		const bool bFlip = (NormalAt(.5,.5,Axis) | Outside) < 0;
		for (int32 J=0; J<=Nv; ++J)
		{
			for (int32 I=0; I<=Nu; ++I)
			{
				const double U=double(I)/Nu, W=double(J)/Nv;
				UV.Emplace(U,W);
				Points.Add(Surface(U,W));
				const V N = NormalAt(U,W,Axis);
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
	// Reserve the full latitude count for seats and large fairings.
	const double Size=FMath::Max3(A.SizeSquared(),B.SizeSquared(),C.SizeSquared());
	const int32 Segments=Size<9. ? 12 : Size<144. ? 24 : 32;
	P.Grid(Segments,Segments/2-1,A,[&](double U,double W)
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
		// Match the roof derivative at the rail and flatten into the fender.
		const double Ridge=Hood*1.6*FMath::Exp(-FMath::Square(.06*17.));
		const double Rail=S.Crown-1.8-2.3*Canopy+Ridge;
		const double Slope=-2*(1.8+2.3*Canopy)/.55-2*.06*17*17*Ridge;
		Height=FMath::CubicInterp(Rail,.29*Slope,S.Shoulder,0.,T);
		Height-=Canopy*2.2*FMath::Square(sin(Pi*T));
		// Carry the front haunch farther inboard over the inner tyre shoulder.
		Height+=Hood*3.6*FMath::Square(sin(Pi*T));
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
	const double Shoulder=1.07*FMath::Exp(-FMath::Square((L-.18)*9))*Return*FMath::SmoothStep(0.,.12,L);
	const double Lip=FMath::SmoothStep(31.,39.,Arc)*FMath::SmoothStep(-49.,-39.,-Arc)*.4;
	const double Bend=FMath::SmoothStep(184.,222.,FMath::Abs(At));
	return Edge+V(FMath::Sign(At)*Bend*(-Tumble+2*sin(2*Pi*L)*FMath::SmoothStep(0.,.17,L)),
		Side*(Shoulder-Scallop-Tumble+Lip*L*L),H-Edge.Z);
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

// Limits in loft space are shared by the glass, its seal and the painted openings.
FVector2D ScreenLimits(bool Front,double W)
{
	const double Edge=W*W;
	return Front ? FVector2D(14-5*Edge,85-10*Edge) : FVector2D(-159+12*Edge,-59-4*Edge);
}

V Screen(bool Front,double U,double W)
{
	const FVector2D Span=ScreenLimits(Front,W);
	return Skin(FMath::Lerp(Span.X,Span.Y,U),.55*W);
}

FVector2D WindowLimits(double At)
{
	const double Height=FMath::Min(FMath::SmoothStep(-118.,-41.,At),FMath::SmoothStep(-78.,-14.,-At));
	const double Belt=.775-.018*(At+106)/172.;
	return {Belt-.015-.147*Height,Belt};
}

void Glazing(FPanel* Part,double S)
{
	for (bool Front : {false,true})
	{
		auto Wind=[&](double U,double W){return Screen(Front,U,S*W);};
		Part[Glass].Grid(48,28,Up,Wind);
		for (double End : {0.,1.})
			Part[Smoked].Grid(3,28,Up,[&](double U,double W)
			{return Wind(End+.032*(U-End),W)+Up*.14;});
		Part[Smoked].Grid(48,3,Up,[&](double U,double W)
		{return Wind(U,.958+.042*W)+Up*.14;});
		if (!Front)
		{
			for (int32 I=0; I<9; ++I)
				Part[Mesh].Grid(1,18,Up,[&](double U,double W)
				{return Wind(.09+.095*I+.0015*U,.958*W)+Up*.17;});
		}
	}

	const V Out=Y*S;
	auto Window=[&](double U,double W)
	{
		const double At=-106.+172.*U;
		const FVector2D Limits=WindowLimits(At);
		return Skin(At,S*FMath::Lerp(Limits.X,Limits.Y,W));
	};
	Part[Glass].Grid(86,20,Out,Window);
	for (double End : {0.,1.})
	{
		Part[Smoked].Grid(86,2,Out,[&](double U,double W)
		{return Window(U,End+.064*(W-End))+Out*.16;});
		Part[Smoked].Grid(3,20,Out,[&](double U,double W)
		{return Window(End+.026*(U-End),W)+Out*.16;});
	}
	Part[Carbon].Grid(4,20,Out,[&](double U,double W)
	{return Window(.323+.028*U+.033*W,W)+Out*.32;});

	// Polycarbonate vent slider. Both tracks and the latch follow the
	// curved side window, leaving the viewing area over the dash clear.
	auto Slider=[&](double U,double W)
	{
		return Window(.392+.168*U+.012*W,.23+.55*W)+Out*.34;
	};
	for (double End : {0.,1.})
	{
		Part[Gunmetal].Grid(24,2,Out,[&](double U,double W)
		{return Slider(1.32*U,End+.056*(W-End));});
		Part[Mesh].Grid(2,16,Out,[&](double U,double W)
		{return Slider(End+.016*(U-End),W);});
		for (double A : {.025,1.29})
			Oval(Part[Alloy],Slider(A,.03+.94*End),X*.46,Y*.46,Up*.46);
	}
	Rod(Part[Carbon],Slider(.95,.29),Slider(.95,.68),.85);
	Oval(Part[Flame],Slider(.95,.48)+Out*.8,X*.61,Y*.46,Up*.91);

	// The streamlined carbon mirror casing and its reflective inset pivot on a tapered arm.
	const V Mirror(48,S*103,35);
	const V Base=Skin(49,.84*S);
	Oval(Part[Carbon],Base,X*9,Out*3,Up*1.9);
	Rod(Part[Carbon],Base+X*6,Mirror-7*Out,1.55);
	Rod(Part[Carbon],Base-X*6,Mirror-7*Out,1.1);
	Oval(Part[Carbon],Mirror,X*6.5,Out*10,Up*4.5);
	Oval(Part[Paint],Mirror+Up*.75+X*.7,X*6,Out*10.1,Up*4.35);
	// Shallow convex mirror set into a rolled surround.
	auto MirrorFace=[&](double U,double R)
	{
		const double A=2*Pi*U;
		return Mirror+Out*(8.5*R*cos(A))+Up*(3.8*R*sin(A))-X*(7.45-.75*R*R);
	};
	Part[Alloy].Grid(40,6,-X,[&](double U,double W){return MirrorFace(U,.001+.914*W);});
	Part[Gunmetal].Grid(40,5,-X,[&](double U,double W)
	{return MirrorFace(U,.915+.085*W)-X*(.22*sin(Pi*W));});
	Part[Carbon].Grid(40,6,-Out,[&](double U,double W)
	{return MirrorFace(U,1.+.084*W)+X*(6.7*W);});

	auto Banner=[](double U,double W){return Screen(true,U,W);};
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
		Part[Rubber].Grid(48,8,Up,[&](double U,double W)
		{
			const double A=2*Pi*(W-.5);
			return Wiper(U)+Y*(.72*sin(A))+Up*(.58*cos(A));
		});
		for (double Edge : {-1.,1.})
			Part[Carbon].Grid(48,1,Y*Edge,[&](double U,double W)
			{return Wiper(U)-Up*(.34+.93*W)+Y*(Edge*.11);});
		const V Pivot=Banner(.987,-.44)+Up*1.1, Joint=Wiper(.38)+Up*1.3;
		Oval(Part[Gunmetal],Pivot,X*2.2,Y*2.2,Up*1.7);
		Rod(Part[Carbon],Pivot,Joint,.85);
		for (double T : {.17,.63})
			Rod(Part[Gunmetal],Joint,Wiper(T),.54);
		Oval(Part[Carbon],Joint,X*1.7,Y*1.2,Up*1.25);
	}
}

void BuildCockpit(FPanel* Part)
{
	// Rear bulkhead, parcel shelf, transmission tunnel and padded dash.
	Part[Inlet].Box({-79,0,-4},2,66,30);
	Part[Carbon].Box({-119,0,24},40,62,2);
	Part[Inlet].Box({0,0,-33},80,68,3);
	Part[Carbon].Box({8,0,-16},65,10,15);
	Part[Inlet].Box({69,0,-4},3,66,29);
	Part[Rubber].Grid(40,18,Up,[&](double U,double W)
	{
		const double A=2*U-1;
		return V(29.+45*W+6*A*A,63*A,25.+4*sin(Pi*W)-4*A*A);
	});
	Part[Carbon].Box({41,0,12},10,60,12);
	// Instrument binnacle, anti-glare visor and shift lamps.
	Oval(Part[Carbon],{38,-30,26},X*11,Y*20,Up*8);
	Part[Carbon].Box({29,-30,27},2,14,5.4);
	Part[Smoked].Box({26.8,-30,27},.27,13,4.6);
	Part[Rubber].Grid(20,4,Up,[&](double U,double W)
	{
		return V(23+13*W,-30+30*(U-.5),32.85-3.8*FMath::Pow(2*U-1,6)-W);
	});
	for (int32 I=0; I<9; ++I)
		Part[I<6 ? Flame : TailLens].Box({26.46,-38+2.*I,30},.2,.67,.32);
	for (double D : {-49.,-10.,32.,49.})
	{
		const V Vent(41,D,28);
		Oval(Part[Inlet],Vent,X*4,Y*5,Up*1.25);
		for (int32 K=-1; K<=1; ++K)
			Rod(Part[Mesh],Vent+V(K*1.64,-4,1.24),Vent+V(K*1.64,4,1.24),.24,8);
	}

	// Main hoop, diagonal rear stays, roof bars and door protection.
	Rod(Part[Ivory],{-49,-45,60},{-49,45,60},2.15,16);
	Rod(Part[Ivory],{12,-46,58},{12,46,58},1.9,16);
	Rod(Part[Gunmetal],{-49,-56,28},{-49,56,28},2.);
	for (double S : {-1.,1.})
	{
		const V Knee(-49,S*54,51), Top(-49,S*45,60), Front(12,S*46,58);
		Rod(Part[Ivory],{-49,S*64,-31},Knee,2.15,16);
		Rod(Part[Ivory],Knee,Top,2.15,16);
		Rod(Part[Ivory],Top,Front,1.9,16);
		Rod(Part[Ivory],Front,{64,S*54,21},1.9,16);
		Rod(Part[Ivory],{64,S*54,21},{64,S*62,-31},1.9);
		Rod(Part[Ivory],Top,{-118,S*48,24},2.);
		Rod(Part[Ivory],Top,{-110,-S*46,24},1.65);
		Rod(Part[Gunmetal],{-49,S*60,14},{64,S*61,-24},2.);
		Rod(Part[Gunmetal],{-49,S*61,-24},{64,S*60,14},2.);
		for (V Joint : {Knee,Top,Front})
			Oval(Part[Ivory],Joint,X*2.17,Y*2.17,Up*2.17);
		// Wrapped impact padding and retaining straps on the roof bars.
		Rod(Part[Rubber],Top+X*8,Front-X*9,2.72,16);
		for (double T : {.19,.76})
			Rod(Part[Mesh],FMath::Lerp(Top,Front,T),FMath::Lerp(Top,Front,T+.019),2.81,16);
		Part[Inlet].Box({0,S*68,-4},73,2,26);
		Part[Rubber].Grid(56,3,Up,[&](double U,double W)
		{
			const double At=-74+144*U;
			return FMath::Lerp(V(At,S*65,21),Skin(At,S*WindowLimits(At).Y)-Up*.4,W);
		});

		// Sculpted bucket, shoulder wings, head pad and twin harness straps.
		const V Seat(-19,30*S,11), Back(-.21,0,.978);
		Oval(Part[Carbon],Seat,X*8,Y*20,Back*36);
		Oval(Part[Rubber],Seat+Back*34,X*6,Y*12,Back*12);
		Oval(Part[Rubber],Seat+V(17,0,-31),X*24,Y*20,Up*6);
		for (double Edge : {-1.,1.})
		{
			Oval(Part[Carbon],Seat+V(5,Edge*17,6),X*9,Y*5,Back*20);
			// The head restraint wraps forward, with a padded inboard face
			// and a hard outer shell secured by a pair of countersunk bolts.
			const V Side=Y*Edge, Pad=Seat+V(-2,Edge*12,33);
			auto Wing=[&](double U,double W,double D)
			{
				const double H=2*W-1;
				return Pad+X*(FMath::Lerp(-10.,10.,U)-3.*U*FMath::Pow(H,4))
					+Back*(H*(8.-2.9*U)-1.5*U)+Side*(1.45*U*U+D);
			};
			Part[Mesh].Grid(12,12,Side,[&](double U,double W){return Wing(U,W,2.2);});
			Part[Rubber].Grid(12,12,-Side,[&](double U,double W){return Wing(U,W,-2.4);});
			for (double End : {0.,1.})
			{
				Part[Carbon].Grid(12,3,Up*(2*End-1),[&](double U,double W){return Wing(U,End,2.2-4.6*W);});
				Part[Carbon].Grid(12,3,X*(2*End-1),[&](double U,double W){return Wing(End,U,2.2-4.6*W);});
				const V Fastener=Wing(.15+.63*End,.29,2.28);
				Part[Gunmetal].Turn(Fastener,Side,X,0,.59,.11,.02,Side,12);
				Part[Inlet].Turn(Fastener,Side,X,.13,.26,.13,.02,Side,6);
			}
			Marking(Part[Ivory],Side,TEXT("GT"),8.,3.1,[&](double A,double H)
			{return Wing(.48+A*Edge/20.,.62+H/13.,2.35);});
			Part[Flame].Grid(20,3,X,[&](double U,double W)
			{
				return Seat+Back*(26-51*U)+Y*Edge*(5+4.5*W+3*U)+X*(6.3+4*sin(Pi*U)+14*U*U*U);
			});
			Part[Gunmetal].Box(Seat+V(9,7.9*Edge,8),1,2.6,2.4);
		}
		Marking(Part[Ivory],X,TEXT("GT"),10,4,[&](double A,double H)
		{return Seat+Back*(34+H)+X*6.25-Y*A;});
	}

	// Tilt the suede wheel toward the driver's shoulders. Yellow index at noon.
	const V HubCenter(13,-30,28), Vertical(-.28,0,.96), Axis=Y^Vertical;
	const V Column(35,-30,19);
	Rod(Part[Gunmetal],HubCenter,Column,2.25,16);
	Rod(Part[Bronze],HubCenter,HubCenter+Axis*2.5,3.3,16);
	auto Grip=[&](double T,double W)
	{
		const V Radial=Vertical*cos(T)+Y*sin(T);
		return HubCenter+Radial*(15+1.65*cos(W))+Axis*1.65*sin(W);
	};
	Part[Rubber].Grid(64,12,Vertical,[&](double U,double W){return Grip((U-.5)*2*Pi,2*Pi*(W-.5));});
	Part[Flame].Grid(4,12,Vertical,[&](double U,double W){return Grip(.24*(U-.5),2*Pi*(W-.5))+Vertical*.14;});
	Part[Gunmetal].Block(HubCenter,Y*14,Vertical*1.85,Axis*.7);
	Part[Gunmetal].Block(HubCenter-Vertical*7,Y*1.6,Vertical*7,Axis*.7);
	Part[Carbon].Block(HubCenter,Y*5,Vertical*4,Axis*1.7);
	for (double S : {-1.,1.})
	{
		Part[Gunmetal].Block(HubCenter+Y*(S*10)+Axis*3.6,Y*2.4,Vertical*5.3,Axis*.27);
		Part[Carbon].Block(HubCenter+Y*(S*7)+Axis*3.6,Y*2.,Vertical*.75,Axis*.5);
		for (int32 I=0; I<2; ++I)
			Oval(Part[I ? TailLens : Flame],HubCenter+Y*(S*(7+2.8*I))-Axis,X*.8,Y*.9,Up*.9);
	}
}

void Livery(FPanel* Part,double Side)
{
	const V Out=Side*Y;
	auto Door = [&](double At,double H,double D)
	{
		return Flank(At,Side,H)+D*Out;
	};
	// Carry a constant-width reveal over the shoulder, around both corners
	// and along the rocker. Keep the lower edge above the sill graphics.
	for (double End : {-1.,1.})
	{
		const double At=End<0 ? -44. : 67.;
		const double Corner=End<0 ? -43. : 58.;
		Part[Inlet].Grid(2,32,Out,[&](double U,double W)
		{
			const double A=FMath::Lerp(At,Corner+End*8.,W*W*(3.-2.*W))+.68*(U-.5);
			return Door(A,FMath::Lerp(Skin(A,Side).Z,-24.,W),.34+.47*FMath::SmoothStep(0.,.42,W));
		});
		Part[Inlet].Grid(2,14,Out,[&](double U,double W)
		{
			const double R=8.+.68*(U-.5);
			return Door(Corner+End*R*cos(.5*Pi*W),-24.-R*sin(.5*Pi*W),.81);
		});
		Part[Inlet].Grid(2,24,Out+Up,[&](double U,double W)
		{
			const double A=At+.68*(U-.5);
			const double T=FMath::Lerp(1.,WindowLimits(At).Y,W);
			const double Angle=FMath::Max(0.,T-.84)*Pi/.32;
			return Skin(A,Side*T)+.34*(Out*sin(Angle)+Up*cos(Angle));
		});
	}
	Part[Inlet].Grid(54,1,Out,[&](double U,double W){return Door(-43.+101.*U,-32.+.68*(W-.5),.81);});
	Inset(Part[Smoked],Out,[&](double X0,double H){return Door(X0,H,.71);},-40,-26,8,11,1.7,1.);
	Inset(Part[Gunmetal],Out,[&](double X0,double H){return Door(X0,H,.94);},-39,-29,9,10,.5,1.);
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

// The forward hood sits below the top of the arch. Taper the liner down
// towards the inboard wall so it stays inside the haunch at full crown.
V WheelLiner(V Lip,double Side,double W)
{
	const double InnerY=62.;
	const double Drop=7.*FMath::SmoothStep(0.,22.,Lip.Z)*FMath::SmoothStep(.65,1.,W);
	return V(Lip.X,FMath::Lerp(Lip.Y,InnerY*Side,W),Lip.Z-Drop);
}

void BuildShell(FPanel* Part)
{
	for (double Side : {-1.,1.})
	{
		const V Out=Y*Side;
		// Terminate the longitudinal paint bands at the actual window openings.
		auto Stripe = [&](EFinish Finish,double L,double R,int32 Div)
		{
			for (int32 Zone=0; Zone<3; ++Zone)
				Part[Finish].Grid(Zone==2 ? 80 : 40,Div,Up,[&](double U,double W)
				{
					const double Across=FMath::Lerp(L,R,W);
					const auto Back=ScreenLimits(false,Across/.55), Front=ScreenLimits(true,Across/.55);
					const double Start=Zone==0 ? -226. : Zone==1 ? Back.Y : Front.Y;
					const double End=Zone==0 ? Back.X : Zone==1 ? Front.X : 230.;
					return Skin(FMath::Lerp(Start,End,U),Side*Across);
				});
		};
		Stripe(Decal,0,.105,5);
		Stripe(Paint,.105,.132,2);
		Stripe(Ivory,.132,.192,3);
		Stripe(Paint,.192,.55,24);

		for (const auto& Span : {FVector2D(-226,-106),FVector2D(66,230)})
			Part[Paint].Grid(int32(Span.Y-Span.X)/2,28,Up+Out,[&](double U,double W)
			{return Skin(FMath::Lerp(Span.X,Span.Y,U),Side*(.55+.29*W));});
		for (bool Upper : {false,true})
			Part[Paint].Grid(86,17,Up+Out,[&](double U,double W)
			{
				const double At=-106.+172.*U;
				const FVector2D Limits=WindowLimits(At);
				return Skin(At,Side*(Upper ? FMath::Lerp(.55,Limits.X,W) : FMath::Lerp(Limits.Y,.84,W)));
			});
		Part[Paint].Grid(228,20,Out,[&](double U,double W){return Skin(-226+456*U,Side*(.84+.16*W));});
		Glazing(Part,Side);
		Livery(Part,Side);

		// Separate the hood and luggage hatch from the front and rear quarters.
		for (const auto& Length : {FVector2D(-220,-144),FVector2D(75,219)})
			Part[Inlet].Grid(81,1,Up,[&](double U,double W)
			{
				const double At=FMath::Lerp(Length.X,Length.Y,U);
				const double Taper=At<0 ? .06*FMath::Pow(U,6.) :
					.12*FMath::Pow(U,4.)+.06*FMath::Pow(1-U,8.);
				return Skin(At,Side*(.607+.006*W-Taper))+Up*.24;
			});
		Part[Inlet].Grid(2,36,Up,[&](double U,double W){return Skin(219+U*.55,Side*W*.493)+Up*.24;});
		Part[Inlet].Grid(2,36,Up,[&](double U,double W){return Skin(-220+U*.55,Side*W*.613)+Up*.24;});
		// Captive quick-release pins on the leading corners of the hood.
		const V Pin=Skin(199,Side*.435);
		Oval(Part[Smoked],Pin,X*3.7,Y*2.5,Up*.88);
		Oval(Part[Alloy],Pin+Up*.59,X*2.35,Y*1.55,Up*.53);
		Rod(Part[Carbon],Pin-X*1.6+Up*1.16,Pin+X*1.6+Up*1.16,.32);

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
			Part[Inlet].Grid(104,6,-Up,[&](double U,double W){return WheelLiner(Rim(U),Side,W);});
			for (double T : {0.,1.})
				Part[Inlet].Grid(1,1,X*(1.-2*T),[&](double U,double W){return WheelLiner(Rim(T),Side,W)-Up*U*24;});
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
			Part[Smoked].Grid(6,8,Up,[&](double U,double W){return Eye(.23+.54*U,.23+.54*W)+Up*1.31;});
			Part[WhiteLED].Grid(4,7,Up,[&](double U,double W){return Eye(.33+.24*U,.21+.58*W)+Up*1.58;});
		}
		Part[WhiteLED].Grid(3,36,Up,[&](double U,double W)
		{return FrontLight(.083+.077*U,.05+.87*W)+Up*1.24;});
		Part[WhiteLED].Grid(12,3,Up,[&](double U,double W)
		{return FrontLight(.10+.79*U,.90+.034*W)+Up*1.24;});
	}
	BuildCockpit(Part);
	// Flush roof vent and pit antenna.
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
		Part[Alloy].Turn(P,-X,Y,16,8.5,17.18,8.26,-X);
		Part[Alloy].Grid(64,6,-X,[&](double U,double W)
		{
			const double T=2*Pi*U;
			return P-X*(17.18+.39*sin(Pi*W))+(Y*cos(T)+Up*sin(T))*(7.93+.33*cos(Pi*W));
		});
		Part[Gunmetal].Turn(P,-X,Y,17.18,7.6,15,7.6,-Y);
		Part[Inlet].Turn(P,-X,Y,15,7.6,9,7.4,-Y);
		Part[Inlet].Turn(P,-X,Y,10,7.5,10,.005,-X);

		for (int32 I=0;I<10;++I)
		{
			const double Angle=2*Pi*I/10.;
			const V Stud=P-X*12.9+10.6*(cos(Angle)*Y+sin(Angle)*Up);
			Oval(Part[Alloy],Stud,X*.32,Y*.42,Up*.42);
			Part[Inlet].Turn(Stud,-X,Y,.33,.19,.33,.01,-X,6);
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
			// Sweep each strake inward beneath the floor. Roll the exposed
			// trailing edge around the blade instead of a square butt end.
			auto Edge=[&](double W)
			{
				return V(End+6*W+2.8*W*W,D*S,-44.+(14.+Lift)*W);
			};
			for (double Face : {-1.,1.})
				Part[Carbon].Grid(4,12,Y*Face,[&](double U,double W)
				{return Edge(W)+Y*(Face*.84)+V(28*U,-S*3*U,-(9+Lift)*U*W);});
			Part[Gunmetal].Grid(8,12,-X,[&](double U,double W)
			{return Edge(W)+.84*(Y*cos(Pi*U)-X*sin(Pi*U));});
			Part[Flame].Grid(8,1,-X,[&](double U,double W)
			{return Edge(.085+.045*W)+.91*(Y*cos(Pi*U)-X*sin(Pi*U));});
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
		for (int32 I=0; I<Panel.Points.Num(); ++I)
		{
			V& P=Panel.Points[I];
			if (FMath::Abs(P.X)<=150 || FMath::Abs(P.Y)<=52 || P.Z>=-8) continue;
			auto Lift=[](V Q)
			{
				const double End=FMath::SmoothStep(150.,184.,FMath::Abs(Q.X));
				const double Corner=FMath::SmoothStep(52.,93.,FMath::Abs(Q.Y));
				const double Lower=FMath::SmoothStep(8.,42.,-Q.Z);
				return End*Corner*Lower*(Q.X<0 ? 11. : 4.);
			};
			// Transport the tangent and inverse-transpose the normal through
			// the same vertical displacement as the bumper and its details.
			auto Slope=[&](V D){return (Lift(P+.01*D)-Lift(P-.01*D))/.02;};
			const V Gradient(Slope(X),Slope(Y),Slope(Up));
			V& N=Panel.Normals[I];
			N=(N-Gradient*(N.Z/(1.+Gradient.Z))).GetSafeNormal();
			V& T=Panel.Tangents[I].TangentX;
			T=(T+Up*(T|Gradient)).GetSafeNormal();
			P.Z+=Lift(P);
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
	Marking(Part[Ivory],Up,TEXT("KESTREL"),103.,17.,[&](double U,double W)
	{return Blade(.65+W/37.,U/97.)+Up*.24;});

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
	auto Sidewall=[](double R){return 15.+.62*FMath::Square(sin(Pi*(R-25.)/6.));};
	for (double S : {-1.,1.})
	{
		Part[Rubber].Grid(80,7,X,[&](double U,double W)
		{
			const double T=Pi*(2*U-1), A=Pi*.5*W;
			return (X*cos(T)+Up*sin(T))*(31+3*cos(A))+Out*S*(12+3*sin(A));
		});
		Part[Rubber].Grid(80,12,S*Out,[&](double U,double W)
		{
			const double T=Pi*(2*U-1), R=31.-6*W;
			return (X*cos(T)+Up*sin(T))*R+Out*S*Sidewall(R);
		});
		Ring(Carbon,15*S,25,15*S,23,S*Out);
	}
	Ring(Carbon,-15,23,15,23,-X);
	Ring(Inlet,-8,23,-8,.02,-Out);
	for (double R : {25.75,26.17,30.1,30.52})
		Ring(Carbon,Sidewall(R)+.09,R,Sidewall(R+.18)+.09,R+.18,Out);
	for (double S : {-1.,1.})
	{
		Marking(Part[Ivory],Out,TEXT("VECTOR"),27,2.45,[&](double U,double W)
		{
			const double T=U/28.;
			return (Side*X*sin(T)+Up*cos(T))*(S*(28.3+W))+Out*(Sidewall(28.3+W)+.14);
		});
		// Compound indicator and directional chevrons molded into the sidewall.
		for (int32 K=-2; K<=2; ++K)
		{
			Part[K==0 ? Flame : Gunmetal].Grid(4,3,Out,[&](double U,double W)
			{
				const double R=27.35+1.9*W;
				const double T=.10*K+(U-.5)*(K==0 ? .127 : .021)+.04*W*Side;
				return (X*cos(T)+Up*sin(T))*S*R+Out*(Sidewall(R)+.11);
			});
		}
	}
	// Rim bead rolls around a recessed race rotor.
	Ring(Bronze,15.1,24.8,15.45,23.82,Out);
	Ring(Alloy,15.45,23.82,15.48,23.4,Out);
	Ring(Bronze,15.48,23.4,14,22.16,Out);
	Ring(Gunmetal,14,22.16,9,22.,-X);
	Ring(Alloy,5.5,20,5.5,9.5,Out);
	Ring(Gunmetal,4.7,20,5.5,20,X);
	Ring(Inlet,3.3,19.2,4.7,19.2,X);
	Ring(Gunmetal,2.5,20,3.3,20,X);
	Ring(Gunmetal,2.5,20,2.5,9.5,-Out);
	Ring(Gunmetal,5.6,20,5.6,19.6,Out);
	Ring(Gunmetal,5.6,10.5,5.6,9.9,Out);
	Ring(Carbon,5.6,9.9,5.6,.02,Out);
	Ring(Gunmetal,5.6,8.1,11.5,7.8,X);
	Ring(Bronze,11.5,7.8,12.7,5.6,Out);
	Ring(Carbon,12.7,5.6,12.7,.1,Out);
	Ring(Alloy,12.7,4.6,13.5,4.6,X);
	Ring(Alloy,13.5,4.6,13.9,4.,Out);
	Ring(Gunmetal,13.9,4.,13.9,3.,Out);
	Part[Bronze].Turn(V::ZeroVector,Out,X,13.,3.7,15.16,3.7,X,6);
	Part[Paint].Turn(V::ZeroVector,Out,X,15.16,3.7,15.38,3.39,Out,6);
	Part[Paint].Turn(V::ZeroVector,Out,X,15.38,3.39,15.38,.02,Out,6);
	Ring(Alloy,15.39,2.5,15.54,2.24,Out);
	Ring(Inlet,15.54,2.24,15.54,.02,Out);
	Marking(Part[Ivory],Out,TEXT("K"),2.55,2.55,[&](double A,double H)
	{return X*(Side*A)+Up*H+Out*15.65;});

	// Recessed valve stem and collar in the barrel between spoke pairs.
	const V Stem=X*(-21.8)+Out*12.;
	Rod(Part[Gunmetal],Stem-X*.65,Stem+X*1.1,.63,12);
	Rod(Part[Alloy],Stem+X*1.1,Stem+X*1.65,.42,12);
	Oval(Part[Rubber],Stem+X*1.81,X*.49,Y*.49,Up*.49);

	for (int32 K=0; K<40; ++K)
	{
		const double Angle = K*Pi/20;
		const V Radius = X*cos(Angle)+Up*sin(Angle);
		const V Cross = X*sin(Angle)-Up*cos(Angle);
		Part[Gunmetal].Block(Radius*19.5+Out*4.,Radius*.46+Cross*.23,Cross*.32,Out*.72);
		// Stagger the bores in swept rows, with a machined chamfer at each mouth.
		for (int32 J=0; J<3; ++J)
		{
			const V Bore=Radius*(12.4+J*2.95)+Cross*(J-1)*.85;
			Part[Gunmetal].Turn(Bore,Out,X,5.59,.49,5.64,.37,Out,8);
			Part[Inlet].Turn(Bore,Out,X,5.64,.37,5.64,.005,Out,8);
		}
		if (K%8!=0) continue;
		for (double Offset : {-.23,.23})
		{
			const V Bobbin=Radius*(9.68*cos(Offset))+Cross*(9.68*sin(Offset));
			Part[Bronze].Turn(Bobbin,Out,X,5.67,.79,5.91,.52,Out,10);
			Part[Inlet].Turn(Bobbin,Out,X,5.91,.52,5.91,.01,Out,10);
		}
		Part[Alloy].Turn(Radius*5.,Out,X,12.7,.5,13.4,.5,X,8);
		Part[Gunmetal].Turn(Radius*5.,Out,X,13.4,.5,13.4,.005,Out,8);
		for (double Arm : {-1.,1.})
		{
			auto Spoke = [&](double U,double W,double D)
			{
				const double Distance=FMath::Lerp(5.5,23.1,U);
				const double Sweep=Arm*(1.17+5.57*U*U)+(W*2-1)*(1.15-.51*U+.68*FMath::Pow(U,8.));
				return Radius*Distance+Cross*Sweep+Out*(11.87+U*2.5-.52*sin(Pi*U)+D);
			};
			Part[Bronze].Grid(14,6,Out,[&](double U,double W)
			{return Spoke(U,W,.58*sin(Pi*W)-.24*FMath::Square(sin(2*Pi*W)));});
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
	// Curved casting with radiused corners, scalloped around the piston housings.
	auto Casting=[&](double U,double W,double D)
	{
		const double T=2*U-1, Edge=2*W-1;
		const double Angle=T*(.535-.078*FMath::Pow(Edge,6));
		const double Radius=16.62+Edge*(3.67+.36*cos(2*Pi*T));
		const double Crown=.47*FMath::Pow(T,8)+.46*FMath::Pow(Edge,6);
		return (-X*cos(Angle)+Up*sin(Angle))*Radius+Out*(9.44-Crown-D);
	};
	Part[Caliper].Grid(26,12,Out,[&](double U,double W){return Casting(U,W,0.);});
	for (double Edge : {0.,1.})
	{
		Part[Caliper].Grid(26,1,X*(1-2*Edge),[&](double U,double W){return Casting(U,Edge,3.*W);});
		Part[Caliper].Grid(12,1,Up*(2*Edge-1),[&](double U,double W){return Casting(Edge,U,3.*W);});
		const V Bolt=Casting(.15+.70*Edge,.5,-.05);
		Part[Carbon].Turn(Bolt,Out,X,0,.92,.09,.7,Out,14);
		Part[Gunmetal].Turn(Bolt,Out,X,.09,.7,.09,.02,Out,14);
		Part[Carbon].Turn(Bolt,Out,X,.11,.37,.11,.02,Out,6);
	}
	Marking(Part[Carbon],Out,TEXT("KESTREL"),9.,1.68,[&](double A,double H)
	{return -X*(16.55+H)+Out*9.55+Up*(S*A);});
}
}

ATourCarBody::ATourCarBody()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickInterval = CarBodyTickIntervalSec; // 10 Hz lightweight distance-tier check for distant rival HWRT/glazing LOD
	// Keep a hard reference for cooking. The stock white pass-through
	// surface gives the Glass section a single layer of translucent tint.
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Pane(
		TEXT("/Engine/EngineMaterials/Widget3DPassThrough_Translucent_OneSided.Widget3DPassThrough_Translucent_OneSided"));
	WindowMaterial=Pane.Object;
	auto MakePart = [&](FName Label)
	{
		auto* Mesh = CreateDefaultSubobject<UProceduralMeshComponent>(Label);
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Mesh->SetGenerateOverlapEvents(false);
		Mesh->SetCanEverAffectNavigation(false);
		return Mesh;
	};
	auto MakeStaticPart = [&](FName Label)
	{
		auto* Mesh = CreateDefaultSubobject<UStaticMeshComponent>(Label);
		Mesh->SetMobility(EComponentMobility::Movable);
		Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Mesh->SetGenerateOverlapEvents(false);
		Mesh->SetCanEverAffectNavigation(false);
		return Mesh;
	};
	auto ConfigureInactiveShadowProxy = [](UStaticMeshComponent* Proxy)
	{
		Proxy->SetRenderInMainPass(false);
		Proxy->SetRenderInDepthPass(false);
		Proxy->bUseAsOccluder = false;
		Proxy->SetReceivesDecals(false);
		Proxy->bEvaluateWorldPositionOffset = false;
		Proxy->bWorldPositionOffsetWritesVelocity = false;
		Proxy->SetHiddenInGame(true, false);
		Proxy->SetVisibility(false, false);
		Proxy->SetCastShadow(false);
		Proxy->bCastDynamicShadow = false;
		Proxy->bCastHiddenShadow = false;
		Proxy->bCastContactShadow = false;
		Proxy->bVisibleInRayTracing = false;
		Proxy->bAffectDistanceFieldLighting = false;
		Proxy->bAffectDynamicIndirectLighting = false;
		Proxy->bAffectIndirectLightingWhileHidden = false;
	};
	Shell = MakePart(TEXT("Coachwork"));
	SetRootComponent(Shell);
	StaticShell = MakeStaticPart(TEXT("StaticCoachwork"));
	StaticShell->SetupAttachment(Shell);
	StaticShellShadowProxy = MakeStaticPart(TEXT("StaticShellShadowProxy"));
	StaticShellShadowProxy->SetupAttachment(StaticShell);
	ConfigureInactiveShadowProxy(StaticShellShadowProxy);
	for (int32 I=0; I<4; ++I)
	{
		Wheels[I] = MakePart(*FString::Printf(TEXT("Wheel%d"),I));
		Wheels[I]->SetupAttachment(Shell);
		Wheels[I]->SetRelativeLocation(Layout().Hub(I));
		Calipers[I] = MakePart(*FString::Printf(TEXT("Caliper%d"),I));
		Calipers[I]->SetupAttachment(Shell);
		Calipers[I]->SetRelativeLocation(Layout().Hub(I));
		StaticWheels[I] = MakeStaticPart(*FString::Printf(TEXT("StaticWheel%d"),I));
		StaticWheels[I]->SetupAttachment(Shell);
		StaticWheels[I]->SetRelativeLocation(Layout().Hub(I));
		StaticCalipers[I] = MakeStaticPart(*FString::Printf(TEXT("StaticCaliper%d"),I));
		StaticCalipers[I]->SetupAttachment(Shell);
		StaticCalipers[I]->SetRelativeLocation(Layout().Hub(I));
		StaticCalipers[I]->SetCastShadow(false);
		StaticCalipers[I]->bUseAsOccluder = false;
		StaticCalipers[I]->bTreatAsBackgroundForOcclusion = true;
		// Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Shared static-mesh wheel blur disc attached to StaticShell
		// with bUseAttachParentBound=true + occlusion bypass (eliminates 32 ProcMesh VBs & 32 occlusion queries).
		WheelBlurDiscs[I] = MakeStaticPart(*FString::Printf(TEXT("WheelBlurDisc%d"), I));
		WheelBlurDiscs[I]->SetupAttachment(StaticShell);
		WheelBlurDiscs[I]->SetRelativeLocation(Layout().Hub(I));
		WheelBlurDiscs[I]->SetCastShadow(false);
		WheelBlurDiscs[I]->bCastContactShadow = false;
		WheelBlurDiscs[I]->bVisibleInRayTracing = false;
		WheelBlurDiscs[I]->bAffectDistanceFieldLighting = false;
		WheelBlurDiscs[I]->bAffectDynamicIndirectLighting = false;
		WheelBlurDiscs[I]->bAffectIndirectLightingWhileHidden = false;
		WheelBlurDiscs[I]->SetReceivesDecals(false);
		WheelBlurDiscs[I]->bRenderInDepthPass = false;
		WheelBlurDiscs[I]->bUseAttachParentBound = true;
		WheelBlurDiscs[I]->bUseAsOccluder = false;
		WheelBlurDiscs[I]->bTreatAsBackgroundForOcclusion = true;
		WheelBlurDiscs[I]->SetVisibility(false, false);
	}
}

UMaterialInterface* ATourCarBody::ResolveOpaqueShadowOnlyMaterial()
{
	if (UMaterialInterface* OpaqueMat = LoadObject<UMaterialInterface>(nullptr, OpaqueShadowOnlyMaterialPath))
	{
		return OpaqueMat;
	}
	return UMaterial::GetDefaultMaterial(MD_Surface);
}

bool ATourCarBody::HasAnyMaskedMaterialSlot(const UStaticMeshComponent* Source)
{
	if (!Source)
	{
		return false;
	}
	const int32 NumSlots = Source->GetNumMaterials();
	for (int32 SlotIdx = 0; SlotIdx < NumSlots; ++SlotIdx)
	{
		if (const UMaterialInterface* Mat = Source->GetMaterial(SlotIdx))
		{
			if (Mat->GetBlendMode() == BLEND_Masked)
			{
				return true;
			}
		}
	}
	return false;
}

void ATourCarBody::ApplyOpaqueShadowOnlyMaterials(UStaticMeshComponent* Proxy, const UStaticMeshComponent* Source)
{
	if (!Proxy)
	{
		return;
	}
	UMaterialInterface* OpaqueMat = ResolveOpaqueShadowOnlyMaterial();
	const int32 NumSlots = Proxy->GetNumMaterials();
	for (int32 SlotIdx = 0; SlotIdx < NumSlots; ++SlotIdx)
	{
		UMaterialInterface* SrcMat = Source ? Source->GetMaterial(SlotIdx) : Proxy->GetMaterial(SlotIdx);
		// Preserve translucent glass/brakelight slots so UE skips them in ShadowDepths (0 shadow DCs)
		// and overhead/sun light continues entering the cockpit identically to the main mesh.
		if (SrcMat && IsTranslucentBlendMode(SrcMat->GetBlendMode()))
		{
			Proxy->SetMaterial(SlotIdx, SrcMat);
		}
		else if (OpaqueMat)
		{
			Proxy->SetMaterial(SlotIdx, OpaqueMat);
		}
	}
}

const FTourWheelLayout& ATourCarBody::Layout() const
{
	return bKestrel ? KestrelLayout : Vehicle().WheelLayout;
}

bool ATourCarBody::IsGT3() const
{
	return Vehicle().bGT3();
}

double ATourCarBody::RearSightlineLift() const
{
	return bKestrel ? 0. : Vehicle().RearSightlineLiftCm;
}

const TourVehicleRegistry::FVehicleEntry& ATourCarBody::Vehicle() const
{
	return LoadedEntry ? *LoadedEntry : TourVehicleRegistry::All()[0];
}

void ATourCarBody::BeginPlay()
{
	Super::BeginPlay();
	using namespace TourCoachwork;
	UMaterialInstanceDynamic* Materials[NumFinishes] = {};
	UMaterialInstanceDynamic* WheelMaterials[4][NumFinishes] = {};
	WheelSpinMaterials.Reset();
	WheelSpinMaterialCorners.Reset();
	for (float& SpeedRad : WheelSpinSpeedRad)
	{
		SpeedRad = -1.f;
	}
	for (float& DiscNorm : BrakeDiscTempNorm)
	{
		DiscNorm = -1.f;
	}
	auto ConfigureCoachworkMID = [](UMaterialInstanceDynamic* M, const FFinish& F)
	{
		M->SetScalarParameterValue(TEXT("Lacquer"), F.Coat);
		M->SetVectorParameterValue(TEXT("Color"), F.Color);
		M->SetScalarParameterValue(TEXT("Metallic"), F.Metallic);
		M->SetScalarParameterValue(TEXT("Roughness"), F.Roughness);
		M->SetScalarParameterValue(TEXT("CoatRoughness"), F.CoatRoughness);
		M->SetScalarParameterValue(TEXT("Glow"), F.Glow);
		M->SetScalarParameterValue(TEXT("FlakeStrength"), F.Flake);
		M->SetScalarParameterValue(TEXT("CarbonWeave"), F.CarbonWeave);
		M->SetScalarParameterValue(TEXT("BrushedMetal"), F.BrushedMetal);
		M->SetScalarParameterValue(TEXT("RubberGrain"), F.RubberGrain);
		M->SetScalarParameterValue(TEXT("SpinSpeed"), 0.f);
		M->SetScalarParameterValue(TEXT("BrakeDiscTempNorm"), 0.f);
		M->SetScalarParameterValue(TEXT("BrakeDiscGlowEnable"), 0.f);
	};
	auto CreateDistantGlassMID = [&](UMaterialInterface* Base)
	{
		if (!Base) return;
		// Opaque glossy dark tinted glazing for distant AI rivals (> 35 m): bypasses
		// FrontLayerTranslucency Lumen reflection traces while avoiding milky sky washout.
		DistantGlassMaterial = UMaterialInstanceDynamic::Create(Base, this);
		if (DistantGlassMaterial)
		{
			FFinish DistantGlass = Finishes[Smoked];
			DistantGlass.Color = FLinearColor(0.008f, 0.014f, 0.022f, 1.0f);
			DistantGlass.Metallic = 0.12f;
			DistantGlass.Roughness = 0.08f;
			DistantGlass.Coat = 0.75f;
			DistantGlass.CoatRoughness = 0.018f;
			ConfigureCoachworkMID(DistantGlassMaterial, DistantGlass);
		}
	};

	const TourVehicleRegistry::FVehicleEntry& CarEntry =
		RequestedEntry ? *RequestedEntry : TourVehicleRegistry::Selected();
	if (CarEntry.bUsesSplitStaticPackage)
	{
		// Split-package FIA GT3 vehicles (Huracan GT3, Porsche 911 GT3 R 992, ...):
		// 9 textured static meshes (shell + 4 wheels + 4 calipers) with baked MI_<Prefix>_* materials.
		// Skip constructing the 32 unused SU7 M_Coachwork MIDs (256 MIDs saved on an 8-car GT3 grid!).
		auto LoadCarMesh = [&CarEntry](const TCHAR* Part, int32 Corner = INDEX_NONE)
		{
			return LoadObject<UStaticMesh>(nullptr, *CarEntry.AssetPath(TEXT("SM"), Part, Corner));
		};
		UStaticMesh* GT3Shell = LoadCarMesh(TEXT("Shell"));
		UStaticMesh* WheelMeshes[4] = {};
		UStaticMesh* BrakeMeshes[4] = {};
		bool bComplete = GT3Shell != nullptr;
		for (int32 I = 0; I < 4; ++I)
		{
			WheelMeshes[I] = LoadCarMesh(TEXT("Wheel"), I);
			BrakeMeshes[I] = LoadCarMesh(TEXT("Brake"), I);
			bComplete = bComplete && WheelMeshes[I] && BrakeMeshes[I];
		}
		if (bComplete)
		{
			if (auto* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork")))
			{
				CreateDistantGlassMID(Base);
			}
			StaticShell->SetStaticMesh(GT3Shell);
			if (bShowroomHeroLOD)
			{
				// Showroom 70mm telephoto hero: pin lossless LOD0.
				StaticShell->bOverrideMinLOD = false;
				StaticShell->MinLOD = 0;
				StaticShell->SetForcedLodModel(ShowroomHeroForcedLodModel);
				StaticShell->MarkRenderStateDirty();
			}
			else if (GT3Shell->GetNumLODs() > 1)
			{
				// Track racing (1-8 cars): lock HeroClose rasterization and HWRT BLAS to identical
				// LOD1 geometry (eliminating 2.17-11.34 mm LOD1-vs-LOD0 grazing self-intersection);
				// ApplyDetailTier steps distant rivals down cleanly to LOD2/LOD3.
				StaticShell->bOverrideMinLOD = true;
				StaticShell->MinLOD = TrackShellHeroCloseMinLodIndex;
				StaticShell->SetForcedLodModel(TrackShellHeroCloseForcedLodModel);
				// Perf 2.2 Wave 2.2A (A1): r.Lumen.TraceMeshSDFs=0 globally; initialize track shell
				// DF flag false once at spawn so crossing 30/35 m never triggers useless proxy rebuilds.
				StaticShell->bAffectDistanceFieldLighting = false;
				StaticShell->MarkRenderStateDirty();
			}
			const int32 BodySlot = StaticShell->GetMaterialIndex(TEXT("BODY"));
			PaintMaterial = BodySlot == INDEX_NONE ? nullptr : StaticShell->CreateDynamicMaterialInstance(BodySlot);
			const int32 GrilleSlot = StaticShell->GetMaterialIndex(TEXT("GRILLE_MASKED"));
			GrilleMaskedMaterial = GrilleSlot == INDEX_NONE ? nullptr : StaticShell->CreateDynamicMaterialInstance(GrilleSlot);
			DefaultBodyBaseColorTex = nullptr;
			if (PaintMaterial)
			{
				UTexture* DefaultBodyTex = nullptr;
				if (PaintMaterial->GetTextureParameterValue(FMaterialParameterInfo(TEXT("BaseColorTex")), DefaultBodyTex))
				{
					DefaultBodyBaseColorTex = DefaultBodyTex;
				}
			}
			GlassSlotIndex = StaticShell->GetMaterialIndex(TEXT("GLASS"));
			CloseGlassMaterial = (GlassSlotIndex != INDEX_NONE) ? StaticShell->GetMaterial(GlassSlotIndex) : nullptr;
			CloseGlassMID = nullptr;
			DefaultGlassBaseColorTex = nullptr;
			if (CloseGlassMaterial)
			{
				UTexture* DefaultGlassTex = nullptr;
				if (CloseGlassMaterial->GetTextureParameterValue(FMaterialParameterInfo(TEXT("BaseColorTex")), DefaultGlassTex))
				{
					DefaultGlassBaseColorTex = DefaultGlassTex;
				}
			}
			StripeMaterial = nullptr;
			CaliperMaterial = nullptr;
			// Apply per-vehicle static shell vertical lift (e.g. +11.1 mm on Huracan GT3, 0.0 mm on baked Porsche 992 GT3 R).
			StaticShellLiftOffsetCm = FVector(0., 0., CarEntry.StaticShellLiftM * MetersToCentimeters);
			StaticShell->SetRelativeLocation(StaticShellLiftOffsetCm);
			if (auto* BrakeBase = LoadObject<UMaterialInterface>(nullptr, *CarEntry.AssetPath(TEXT("MI"), CarEntry.BrakeLightMaterialPart)))
			{
				auto* BrakeMID = UMaterialInstanceDynamic::Create(BrakeBase, this);
				StaticShell->SetMaterialByName(FName(TEXT("BRAKELIGHT")), BrakeMID);
				TailBrakeLights = BrakeMID;
			}
			// P1.0-A + Wave 2.2B (B2): Decoupled opaque Depth-Only shadow proxy on track GT3 shells.
			// Prefer the dedicated watertight ~10-15k-tri single-slot SM_<Prefix>_ShadowProxy (zero BLAS,
			// 1 VSM draw call, 8-12x fewer shadow tris than LOD1 visual shell) and fall back cleanly to
			// LOD-matched GT3Shell if the dedicated proxy asset is absent. Preserves StaticShell LOD1/2/3,
			// painted MID, HWRT BLAS, ContactShadow, and M_Gt3Mirror 100% untouched.
			UStaticMesh* DedicatedShadowProxy = !bShowroomHeroLOD
				? LoadObject<UStaticMesh>(nullptr, *CarEntry.AssetPath(TEXT("SM"), TEXT("ShadowProxy")))
				: nullptr;
			const bool bActivateTrackShadowProxies = !bShowroomHeroLOD && ((DedicatedShadowProxy != nullptr) || (GT3Shell->GetNumLODs() > 1));
			bUsingTrackShadowProxies = bActivateTrackShadowProxies;
			bUsingDedicatedShadowProxyMesh = (bActivateTrackShadowProxies && DedicatedShadowProxy != nullptr);
			if (bActivateTrackShadowProxies && StaticShellShadowProxy)
			{
				StaticShell->SetCastShadow(false);
				StaticShell->bCastDynamicShadow = false;
				StaticShell->bCastHiddenShadow = false;
				StaticShell->bCastContactShadow = true;
				StaticShell->MarkRenderStateDirty();

				if (bUsingDedicatedShadowProxyMesh)
				{
					StaticShellShadowProxy->SetStaticMesh(DedicatedShadowProxy);
					StaticShellShadowProxy->SetRelativeTransform(FTransform::Identity);
					StaticShellShadowProxy->bOverrideMinLOD = false;
					StaticShellShadowProxy->MinLOD = 0;
					StaticShellShadowProxy->SetForcedLodModel(1);
					ApplyOpaqueShadowOnlyMaterials(StaticShellShadowProxy, StaticShellShadowProxy);
				}
				else
				{
					const int32 ShellProxyLodIdx = FMath::Min(TrackShellShadowProxyMinLodIndex, GT3Shell->GetNumLODs() - 1);
					StaticShellShadowProxy->SetStaticMesh(GT3Shell);
					StaticShellShadowProxy->SetRelativeTransform(FTransform::Identity);
					StaticShellShadowProxy->bOverrideMinLOD = true;
					StaticShellShadowProxy->MinLOD = ShellProxyLodIdx;
					StaticShellShadowProxy->SetForcedLodModel(ShellProxyLodIdx + 1);
					ApplyOpaqueShadowOnlyMaterials(StaticShellShadowProxy, StaticShell);
				}
				StaticShellShadowProxy->SetRenderInMainPass(false);
				StaticShellShadowProxy->SetRenderInDepthPass(false);
				StaticShellShadowProxy->bUseAsOccluder = false;
				StaticShellShadowProxy->SetReceivesDecals(false);
				StaticShellShadowProxy->bEvaluateWorldPositionOffset = false;
				StaticShellShadowProxy->bWorldPositionOffsetWritesVelocity = false;
				StaticShellShadowProxy->SetHiddenInGame(true, false);
				StaticShellShadowProxy->SetVisibility(true, false);
				StaticShellShadowProxy->SetCastShadow(true);
				StaticShellShadowProxy->bCastDynamicShadow = true;
				StaticShellShadowProxy->bCastHiddenShadow = true;
				StaticShellShadowProxy->bCastContactShadow = false;
				StaticShellShadowProxy->bVisibleInRayTracing = false;
				StaticShellShadowProxy->bAffectDistanceFieldLighting = false;
				StaticShellShadowProxy->bAffectDynamicIndirectLighting = false;
				StaticShellShadowProxy->bAffectIndirectLightingWhileHidden = false;
				StaticShellShadowProxy->MarkRenderStateDirty();
			}
			// Split-package GT3 materials are self-contained MI_<Prefix>_* assets assigned at import;
			// clear the SU7 finish pointers so braking only boosts BRAKELIGHT, and register any
			// per-corner wheel material slots that expose a SpinSpeed scalar parameter.
			TailLights = nullptr;
			TailLensMaterial = nullptr;
			WheelSpinMaterials.Reset();
			WheelSpinMaterialCorners.Reset();
			for (int32 I = 0; I < 4; ++I)
			{
				StaticWheels[I]->SetStaticMesh(WheelMeshes[I]);
				StaticWheels[I]->SetRelativeLocation(CarEntry.WheelLayout.Hub(I));
				StaticWheels[I]->SetForcedLodModel(bShowroomHeroLOD ? ShowroomHeroForcedLodModel : TrackWheelAutoLodModel);
				if (!bShowroomHeroLOD)
				{
					StaticWheels[I]->bAffectDistanceFieldLighting = false;
				}
				const int32 NumWheelSlots = StaticWheels[I]->GetNumMaterials();
				for (int32 SlotIdx = 0; SlotIdx < NumWheelSlots; ++SlotIdx)
				{
					float DummyScalar = 0.f;
					UMaterialInterface* SlotMat = StaticWheels[I]->GetMaterial(SlotIdx);
					const bool bHasSpin = SlotMat && SlotMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("SpinSpeed")), DummyScalar);
					const bool bHasDiscGlow = SlotMat && SlotMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BrakeDiscTempNorm")), DummyScalar);
					if (bHasSpin || bHasDiscGlow)
					{
						if (UMaterialInstanceDynamic* WheelMID = StaticWheels[I]->CreateDynamicMaterialInstance(SlotIdx, SlotMat))
						{
							WheelSpinMaterials.Add(WheelMID);
							WheelSpinMaterialCorners.Add(I);
						}
					}
				}
				StaticCalipers[I]->SetStaticMesh(BrakeMeshes[I]);
				StaticCalipers[I]->SetRelativeLocation(CarEntry.WheelLayout.Hub(I));
				StaticCalipers[I]->SetForcedLodModel(bShowroomHeroLOD ? ShowroomHeroForcedLodModel : TrackWheelAutoLodModel);
				Wheels[I]->SetVisibility(false, false);
				Calipers[I]->SetVisibility(false, false);
			}
			Shell->SetVisibility(false, false);
			LoadedEntry = &CarEntry;
			bUsingStaticMeshes = true;
			DetailTier = ERivalDetailTier::HeroClose;
			SetActorTickEnabled(!bShowroomHeroLOD);
			SetBrakeIntensity(0.f);
			InitializeWheelBlurDiscs();
			InitializeWindshieldWiper();
			InitializeOnboardCowlBaffle();
			ResetStintWear();
			SetWheelSpinSpeed(0.f);
			const float ColdDiscs[4] = {0.f, 0.f, 0.f, 0.f};
			SetBrakeDiscTempsC(ColdDiscs);
			if (CarEntry.bHasCombustionExhaust && !bShowroomHeroLOD)
			{
				ExhaustBackfire = NewObject<UTourExhaustBackfireComponent>(this, TEXT("ExhaustBackfire"));
				ExhaustBackfire->SetupAttachment(GetRootComponent());
				ExhaustBackfire->RegisterComponent();
				ExhaustBackfire->InitializeForVehicle(CarEntry.Model, GetUniqueID());
			}
			return;
		}
		UE_LOG(LogTemp, Error, TEXT("TOUR static mesh assets for %s are missing under %s; falling back to SU7 visuals."),
			CarEntry.Id, CarEntry.AssetRoot);
	}

	if (auto* Base = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork")))
	{
		UMaterialInterface* Glazing = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Glazing.M_Glazing"));
		if (!Glazing) Glazing = WindowMaterial;
		for (int32 I=0; I<NumFinishes; ++I)
		{
			if (I==Glass && Glazing)
			{
				Materials[I]=UMaterialInstanceDynamic::Create(Glazing,this);
				Materials[I]->SetVectorParameterValue(TEXT("TintColorAndOpacity"),Finishes[I].Color);
				Materials[I]->SetScalarParameterValue(TEXT("Roughness"),.012f);
				Materials[I]->SetScalarParameterValue(TEXT("Specular"),1.f);
				for (int32 Corner = 0; Corner < 4; ++Corner)
				{
					WheelMaterials[Corner][I] = Materials[I];
				}
				continue;
			}
			auto* M = UMaterialInstanceDynamic::Create(Base,this);
			ConfigureCoachworkMID(M, Finishes[I]);
			Materials[I] = M;
			// Give each corner's rotating wheel surfaces (including SU7 Ceramic brake rotors) dedicated MIDs
			// so SetWheelSpinSpeeds and SetBrakeDiscTempsC drive all 4 corners independently.
			if (I==Rubber || I==Alloy || I==Gunmetal || I==Ceramic)
			{
				for (int32 Corner = 0; Corner < 4; ++Corner)
				{
					auto* WM = UMaterialInstanceDynamic::Create(Base, this);
					ConfigureCoachworkMID(WM, Finishes[I]);
					if (I == Ceramic)
					{
						WM->SetScalarParameterValue(TEXT("BrakeDiscGlowEnable"), 1.f);
					}
					WheelMaterials[Corner][I] = WM;
					WheelSpinMaterials.Add(WM);
					WheelSpinMaterialCorners.Add(Corner);
				}
			}
			else
			{
				for (int32 Corner = 0; Corner < 4; ++Corner)
				{
					WheelMaterials[Corner][I] = M;
				}
			}
		}
		TailLights = Materials[Red];
		TailBrakeLights = Materials[TailBrake];
		TailLensMaterial = Materials[TailLens];
		Su7HeadlightMaterial = Materials[WhiteLED];
		Su7GlazingMaterial = Materials[Glass];
		PaintMaterial = Materials[Paint];
		StripeMaterial = Materials[Stripe];
		CaliperMaterial = Materials[Caliper];
		CreateDistantGlassMID(Base);
	}
	const bool bUseKestrel = FParse::Param(FCommandLine::Get(),TEXT("TourKestrel")) && !CarEntry.bGT3();
	// Prefer pre-built UStaticMesh assets for optimal Lumen HWRT & Virtual Shadow Map frame rate!
	if (!bUseKestrel)
	{
		UStaticMesh* SMShell  = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Vehicle/SM_Sable_Shell.SM_Sable_Shell"));
		UStaticMesh* SMWheelL = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Vehicle/SM_Sable_WheelL.SM_Sable_WheelL"));
		UStaticMesh* SMWheelR = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Vehicle/SM_Sable_WheelR.SM_Sable_WheelR"));
		UStaticMesh* SMBrakeL = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Vehicle/SM_Sable_BrakeL.SM_Sable_BrakeL"));
		UStaticMesh* SMBrakeR = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Vehicle/SM_Sable_BrakeR.SM_Sable_BrakeR"));
		if (SMShell && SMWheelL && SMWheelR && SMBrakeL && SMBrakeR)
		{
			auto AssignStatic = [&](UStaticMeshComponent* Comp, UStaticMesh* SM, UMaterialInstanceDynamic* const* Mats)
			{
				Comp->SetStaticMesh(SM);
				const TArray<FStaticMaterial>& Slots = SM->GetStaticMaterials();
				for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
				{
					const FString SlotStr = Slots[SlotIdx].MaterialSlotName.ToString();
					for (int32 FIdx = 0; FIdx < NumFinishes; ++FIdx)
					{
						if (SlotStr.Equals(FinishNames[FIdx], ESearchCase::IgnoreCase) && Mats[FIdx])
						{
							Comp->SetMaterial(SlotIdx, Mats[FIdx]);
							break;
						}
					}
				}
			};
			AssignStatic(StaticShell, SMShell, Materials);
			GlassSlotIndex = StaticShell->GetMaterialIndex(TEXT("Glass"));
			CloseGlassMaterial = (GlassSlotIndex != INDEX_NONE) ? StaticShell->GetMaterial(GlassSlotIndex) : nullptr;
			for (int32 I=0; I<4; ++I)
			{
				const bool bRight = (I % 2) != 0;
				AssignStatic(StaticWheels[I], bRight ? SMWheelR : SMWheelL, WheelMaterials[I]);
				AssignStatic(StaticCalipers[I], bRight ? SMBrakeR : SMBrakeL, Materials);
				Wheels[I]->SetVisibility(false, false);
				Calipers[I]->SetVisibility(false, false);
			}
			Shell->SetVisibility(false, false);
			bUsingStaticMeshes = true;
			DetailTier = ERivalDetailTier::HeroClose;
			SetActorTickEnabled(!bShowroomHeroLOD);
			SetBrakeIntensity(0.f);
			InitializeWheelBlurDiscs();
			InitializeWindshieldWiper();
			InitializeOnboardCowlBaffle();
			ResetStintWear();
			SetWheelSpinSpeed(0.f);
			const float ColdDiscs[4] = {0.f, 0.f, 0.f, 0.f};
			SetBrakeDiscTempsC(ColdDiscs);
			if (CarEntry.bHasCombustionExhaust && !bShowroomHeroLOD)
			{
				ExhaustBackfire = NewObject<UTourExhaustBackfireComponent>(this, TEXT("ExhaustBackfire"));
				ExhaustBackfire->SetupAttachment(GetRootComponent());
				ExhaustBackfire->RegisterComponent();
				ExhaustBackfire->InitializeForVehicle(CarEntry.Model, GetUniqueID());
			}
			return;
		}
	}
	const UVehicleModel* Imported = bUseKestrel
		? nullptr : LoadObject<UVehicleModel>(nullptr,TEXT("/Game/Vehicle/Sable.Sable"));
	if (Imported && !Imported->Sections.IsEmpty())
	{
		FModel Models[9];
		for (const FVehicleMeshSection& Sec : Imported->Sections)
		{
			if (Sec.Group<0 || Sec.Group>=9 || Sec.Finish<0 || Sec.Finish>=NumFinishes) continue;
			FPanel& Panel = Models[Sec.Group].Part[Sec.Finish];
			const int32 BaseIdx = Panel.Points.Num();
			const int32 N = Sec.Positions.Num();
			Panel.Points.Reserve(BaseIdx + N);
			Panel.Normals.Reserve(BaseIdx + N);
			Panel.UV.Reserve(BaseIdx + N);
			Panel.Tangents.Reserve(BaseIdx + N);
			for (int32 K=0; K<N; ++K)
			{
				const V P(Sec.Positions[K]);
				const V Normal = V(Sec.Normals[K]).GetSafeNormal(1.e-12, Up);
				const V Axis = FMath::Abs(Normal.Z) < .99 ? Up : X;
				const V Tangent = (Axis ^ Normal).GetSafeNormal();
				Panel.Points.Add(P);
				Panel.Normals.Add(Normal);
				Panel.UV.Emplace(P.X * .01, P.Y * .01);
				Panel.Tangents.Emplace(Tangent, false);
			}
			Panel.Faces.Reserve(Panel.Faces.Num() + Sec.Indices.Num());
			for (int32 Idx : Sec.Indices) Panel.Faces.Add(BaseIdx + Idx);
		}
		Models[0].Submit(Shell, Materials);
		for (int32 I=0; I<4; ++I)
		{
			Models[1+I].Submit(Wheels[I], WheelMaterials[I]);
			Models[5+I].Submit(Calipers[I], Materials);
		}
		SetActorTickEnabled(false);
		SetBrakeIntensity(0.f);
		SetWheelSpinSpeed(0.f);
		return;
	}
	bKestrel = true;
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
		Wheel.Submit(Wheels[I],WheelMaterials[I]);
		Wheel.Submit(Wheels[I+2],WheelMaterials[I+2]);
		FModel Brakes;
		BuildCaliper(Brakes.Part,I ? 1 : -1);
		Brakes.Submit(Calipers[I],Materials);
		Brakes.Submit(Calipers[I+2],Materials);
	}
	SetActorTickEnabled(false);
	SetBrakeIntensity(0.f);
	SetWheelSpinSpeed(0.f);
}

ATourCarBody::ERivalDetailTier ATourCarBody::ComputeDetailTier(
	double CameraDistanceCm, ERivalDetailTier CurrentTier, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(CameraDistanceCm) || CameraDistanceCm < 0.0)
	{
		return ERivalDetailTier::HeroClose;
	}
	// Hysteresis bands prevent rapid LOD/material flapping across thresholds while keeping
	// close-chasing/drafting rivals (15-34 m) in HeroClose with zero proxy rebuilds mid-draft:
	//   HeroClose  <-> DistantMid: enter > 35.0 m, exit < 30.0 m
	//   DistantMid <-> DistantFar: enter > 65.0 m, exit < 58.0 m
	switch (CurrentTier)
	{
	case ERivalDetailTier::HeroClose:
		if (CameraDistanceCm > RivalDetailEnterFarDistCm) return ERivalDetailTier::DistantFar;
		if (CameraDistanceCm > RivalDetailEnterMidDistCm) return ERivalDetailTier::DistantMid;
		return ERivalDetailTier::HeroClose;
	case ERivalDetailTier::DistantMid:
		if (CameraDistanceCm < RivalDetailExitMidDistCm)  return ERivalDetailTier::HeroClose;
		if (CameraDistanceCm > RivalDetailEnterFarDistCm) return ERivalDetailTier::DistantFar;
		return ERivalDetailTier::DistantMid;
	case ERivalDetailTier::DistantFar:
		if (CameraDistanceCm < RivalDetailExitMidDistCm)  return ERivalDetailTier::HeroClose;
		if (CameraDistanceCm < RivalDetailExitFarDistCm)  return ERivalDetailTier::DistantMid;
		return ERivalDetailTier::DistantFar;
	}
	return ERivalDetailTier::HeroClose;
}

bool ATourCarBody::ComputeWheelRayTracingEnabled(double CameraDistanceCm, bool bCurrentEnabled, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(CameraDistanceCm) || CameraDistanceCm < 0.0)
	{
		return true;
	}
	// Disable rotating wheel/caliper HWRT proxies beyond 18 m; re-enable below 15 m.
	return bCurrentEnabled ? (CameraDistanceCm <= RivalWheelHWRTDisableDistCm) : (CameraDistanceCm < RivalWheelHWRTEnableDistCm);
}

double ATourCarBody::ComputeFovScaledDistanceCm(double RawDistCm, float CameraHorizontalFovDeg)
{
	if (!FMath::IsFinite(RawDistCm) || RawDistCm <= 0.0)
	{
		return RawDistCm;
	}
	const double SafeFovDeg = FMath::IsFinite(CameraHorizontalFovDeg)
		? FMath::Clamp(double(CameraHorizontalFovDeg), double(MinDetailFovDeg), double(MaxDetailFovDeg))
		: double(ReferenceChaseHorizontalFovDeg);
	const double RefTanHalf = FMath::Tan(FMath::DegreesToRadians(double(ReferenceChaseHorizontalFovDeg) * 0.5));
	const double CamTanHalf = FMath::Tan(FMath::DegreesToRadians(SafeFovDeg * 0.5));
	const double FovScale = FMath::Clamp(CamTanHalf / RefTanHalf, MinDetailFovDistScale, MaxDetailFovDistScale);
	return RawDistCm * FovScale;
}

bool ATourCarBody::ComputeShellRayTracingEnabled(double RawCameraDistanceCm, bool bCurrentEnabled, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(RawCameraDistanceCm) || RawCameraDistanceCm < 0.0)
	{
		return true;
	}
	// Keep shell HWRT TLAS culling strictly gated on raw world distance (>65 m off, <58 m on).
	return bCurrentEnabled
		? (RawCameraDistanceCm <= RivalDetailEnterFarDistCm)
		: (RawCameraDistanceCm < RivalDetailExitFarDistCm);
}

bool ATourCarBody::ComputeCaliperVisible(double CameraDistanceCm, bool bCurrentVisible, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(CameraDistanceCm) || CameraDistanceCm < 0.0)
	{
		return true;
	}
	// Hide sub-pixel brake calipers beyond 30 m; restore below 26 m.
	return bCurrentVisible ? (CameraDistanceCm <= RivalCaliperHideDistCm) : (CameraDistanceCm < RivalCaliperShowDistCm);
}

bool ATourCarBody::ComputeRivalWheelLod1Active(double CameraDistanceCm, bool bCurrentLod1Active, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(CameraDistanceCm) || CameraDistanceCm < 0.0)
	{
		return false;
	}
	// P1.1-C1: Step non-focus rival wheels to LOD1 beyond 15 m; restore auto LOD0 below 12 m.
	return bCurrentLod1Active ? (CameraDistanceCm >= RivalWheelLod1ExitDistCm) : (CameraDistanceCm > RivalWheelLod1DistCm);
}

bool ATourCarBody::ComputeWheelShadowEnabled(double CameraDistanceCm, bool bCurrentEnabled, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(CameraDistanceCm) || CameraDistanceCm < 0.0)
	{
		return true;
	}
	// Wave 2.2B (B2): Disable distant non-focus rival wheel VSM shadows beyond 30 m where the
	// watertight shell shadow proxy + ContactAO cover the wheelwell; restore cleanly below 26 m.
	return bCurrentEnabled ? (CameraDistanceCm <= RivalWheelShadowDisableDistCm) : (CameraDistanceCm < RivalWheelShadowEnableDistCm);
}

int32 ATourCarBody::ResolveTrackWheelForcedLod(ERivalDetailTier Tier, bool bRivalLod1Active, int32 NumWheelLODs)
{
	if (NumWheelLODs <= 1)
	{
		return TrackWheelAutoLodModel;
	}
	if (Tier == ERivalDetailTier::DistantFar)
	{
		return FMath::Min(TrackWheelDistantFarForcedLodModel, NumWheelLODs);
	}
	if (Tier == ERivalDetailTier::DistantMid || bRivalLod1Active)
	{
		return FMath::Min(TrackWheelDistantMidForcedLodModel, NumWheelLODs);
	}
	return TrackWheelAutoLodModel;
}

float ATourCarBody::ComputeContactAOStrength(double CameraDistanceCm, double SpeedMps, bool bForceHero)
{
	if (bForceHero || !FMath::IsFinite(CameraDistanceCm) || CameraDistanceCm <= ContactAOFadeStartDistCm
		|| !FMath::IsFinite(SpeedMps) || SpeedMps <= ContactAOFadeMinSpeedMps)
	{
		return 1.0f;
	}
	// Item 274: Fade moving M_ContactAO decal smoothly from 1.0 -> 0.0 across 15..35 m and
	// 4..25 m/s so fast distant rivals emit zero un-vectored dark asphalt decal pixels for
	// DLSS-G optical flow while Showroom, grid launch, and the player car stay at 1.0.
	const float DistT = FMath::Clamp(float((CameraDistanceCm - ContactAOFadeStartDistCm) / ContactAOFadeSpanDistCm), 0.f, 1.f);
	const float SpeedT = FMath::Clamp(float((SpeedMps - ContactAOFadeMinSpeedMps) / ContactAOFadeSpanSpeedMps), 0.f, 1.f);
	return FMath::Lerp(1.0f, 0.0f, DistT * SpeedT);
}

void ATourCarBody::UpdateContactAOStrength(double CameraDistanceCm, float DeltaSeconds)
{
	const FVector CurLoc = GetActorLocation();
	double SpeedMps = 0.0;
	if (bHasPrevContactAOLoc && DeltaSeconds > 1.e-3f)
	{
		SpeedMps = FVector::Dist(CurLoc, PrevContactAOActorLoc) / (double(DeltaSeconds) * 100.0);
	}
	PrevContactAOActorLoc = CurLoc;
	bHasPrevContactAOLoc = true;

	UMaterialInstanceDynamic* MID = ContactAOMID.Get();
	if (!MID)
	{
		if (UDecalComponent* Decal = FindComponentByClass<UDecalComponent>())
		{
			MID = Cast<UMaterialInstanceDynamic>(Decal->GetDecalMaterial());
			if (!MID)
			{
				if (UMaterialInterface* BaseMat = Decal->GetDecalMaterial())
				{
					MID = UMaterialInstanceDynamic::Create(BaseMat, Decal);
					if (MID)
					{
						Decal->SetDecalMaterial(MID);
					}
				}
			}
			ContactAOMID = MID;
			if (!bContactFootprintSynced && MID)
			{
				const TourVehicleRegistry::FTourContactFootprintSpec& Fp = Vehicle().ContactFootprint;
				MID->SetVectorParameterValue(TEXT("ChassisCoreBounds"), FLinearColor(
					Fp.CoreCenterXCm, Fp.CoreHalfLengthCm, Fp.CoreHalfWidthCm, Fp.CoreCornerRadiusCm));
				MID->SetVectorParameterValue(TEXT("AxleLayout"), FLinearColor(
					Fp.FrontAxleXCm, Fp.RearAxleXCm, Fp.HalfTrackCm, Fp.TirePatchHalfLengthCm));
				MID->SetVectorParameterValue(TEXT("TireAndSkirt"), FLinearColor(
					Fp.TirePatchHalfWidthCm, Fp.SkirtPaddingCm, Fp.WetSpecularDamp, Fp.WetCoreOpacityBoost));
				bContactFootprintSynced = true;
			}
		}
	}
	if (!MID)
	{
		return;
	}

	const float BaseStrength = ComputeContactAOStrength(CameraDistanceCm, SpeedMps, bShowroomHeroLOD);
	// Hybrid P0-1 (Contender B): Soften dry-Dusk ContactAO peak opacity so underbody/diffuser shadows never crush to p5 <= 3.
	const float DuskScale = bShowroomHeroLOD
		? 1.0f
		: TourRadiometry::ComputeDryDuskContactAOScale(FTourLookDev::GetActiveSolarElevationDeg(), AppliedGlobalWetness);
	const float TargetStrength = BaseStrength * DuskScale;
	const bool bHitEndpoint = (TargetStrength <= 0.f && LastContactAOStrength > 0.f)
		|| (TargetStrength >= 1.f && LastContactAOStrength < 1.f);
	if (LastContactAOStrength < 0.f || bHitEndpoint || !FMath::IsNearlyEqual(LastContactAOStrength, TargetStrength, 0.02f))
	{
		MID->SetScalarParameterValue(TEXT("AOStrength"), TargetStrength);
		LastContactAOStrength = TargetStrength;
	}
}

const FLinearColor ATourCarBody::Su7TailLightCrimsonColor(1.00f, 0.003f, 0.016f, 1.0f);
const FLinearColor ATourCarBody::Su7TailBrakeUnlitColor(0.16f, 0.003f, 0.006f, 1.0f);
const FLinearColor ATourCarBody::Su7TailBrakeLitColor(1.00f, 0.002f, 0.016f, 1.0f);
const FLinearColor ATourCarBody::Su7TailLensReflectorColor(0.28f, 0.004f, 0.008f, 1.0f);

bool ATourCarBody::ShouldSwapGlassForDistantTier(const TourVehicleRegistry::FVehicleEntry& Spec)
{
	// Split-package GT3 vehicles isolate rear taillights, brake clusters, and rear lamp covers
	// into the dedicated BRAKELIGHT slot, so swapping cabin GLASS to opaque DistantGlassMaterial
	// at distant tiers saves Lumen translucency without hiding rear lights. SU7 Ultra's Glass slot
	// sits directly outside Red and TailBrake, so it must stay translucent at all distances.
	return Spec.bUsesSplitStaticPackage;
}

bool ATourCarBody::ShouldUseDistantOpaqueGlass(ERivalDetailTier Tier, bool bHeadlightsBoosted)
{
	// Wave 2A fix for >35 m DistantGlassMaterial headlight blackout:
	// In rain/wet/overcast/dusk (bHeadlightsBoosted == true), keep CloseGlassMaterial (with its HDR
	// EmissiveTex headlights) active through DistantMid (35-65 m) so chasing cars keep bright headlights
	// in rain spray and inside M_Gt3Mirror. Only swap at DistantFar (>65 m). In dry daylight, preserve >35 m.
	if (bHeadlightsBoosted)
	{
		return Tier == ERivalDetailTier::DistantFar;
	}
	return Tier != ERivalDetailTier::HeroClose;
}

void ATourCarBody::RefreshGlassSlotMaterial()
{
	if (!StaticShell || GlassSlotIndex == INDEX_NONE || !CloseGlassMaterial || !DistantGlassMaterial)
	{
		return;
	}
	if (!ShouldSwapGlassForDistantTier(Vehicle()))
	{
		return;
	}
	// Perf 2.2 Wave 2.2A (A1): Never assign foreign M_Coachwork DistantGlassMaterial while
	// StaticShell is still in the HWRT TLAS (bShellRayTracingEnabled == true); otherwise crossing
	// the glass swap threshold mid-race introduces a brand-new RT shader and triggers a 20-50 ms
	// synchronous 36-shader DX12 RTPSO compile+link stall. Once >65 m (!bShellRayTracingEnabled),
	// opaque DistantGlassMaterial swaps cleanly with zero HWRT/RTPSO involvement.
	const bool bUseOpaque = ShouldUseDistantOpaqueGlass(DetailTier, bHeadlightsBoostedForRain)
		&& !bShellRayTracingEnabled;
	UMaterialInterface* TargetGlass = bUseOpaque
		? static_cast<UMaterialInterface*>(DistantGlassMaterial.Get())
		: CloseGlassMaterial.Get();
	if (StaticShell->GetMaterial(GlassSlotIndex) != TargetGlass)
	{
		StaticShell->SetMaterial(GlassSlotIndex, TargetGlass);
	}
}

void ATourCarBody::EnsureFocusHeadlightSpots()
{
	if (HeadlightSpotL && HeadlightSpotR)
	{
		return;
	}
	const FVector MountCm = Vehicle().HeadlightLocalOffsetCm;
	UTextureLightProfile* EnduranceIES = LoadObject<UTextureLightProfile>(
		nullptr, TEXT("/Game/Rendering/T_IES_GT3_Endurance.T_IES_GT3_Endurance"));

	auto MakeSpot = [&](const TCHAR* Name, double SideSign) -> USpotLightComponent*
	{
		USpotLightComponent* Spot = NewObject<USpotLightComponent>(this, Name);
		Spot->SetupAttachment(GetRootComponent());
		Spot->SetMobility(EComponentMobility::Movable);
		// Data-driven real headlamp lens mounting height (replaces legacy Z=+52 cm flashlight mount).
		Spot->SetRelativeLocation(FVector(MountCm.X, SideSign * MountCm.Y, MountCm.Z));
		// Item 553 Option 2A: Grounded -4.2 deg low-beam dip + physical inverse-squared candelas
		// with soft 8/36 deg penumbra eliminates flat chalk-white cartoon triangle edges on asphalt.
		Spot->SetRelativeRotation(FRotator(FocusHeadlightDipPitchDeg, static_cast<float>(SideSign * 1.0), 0.0f));
		Spot->bUseInverseSquaredFalloff = true;
		Spot->SetIntensityUnits(ELightUnits::Candelas);
		Spot->SetIntensity(0.0f);
		// Crisp 5800K FIA GT3 endurance xenon/LED white.
		Spot->SetLightColor(FLinearColor(0.92f, 0.965f, 1.0f), true);
		Spot->SetAttenuationRadius(FocusHeadlightDryRadiusCm);
		Spot->SetInnerConeAngle(FocusHeadlightInnerConeDeg);
		Spot->SetOuterConeAngle(FocusHeadlightOuterConeDeg);
		Spot->SetSourceRadius(FocusHeadlightSourceRadiusCm);
		Spot->SetSpecularScale(FocusHeadlightDrySpecularScale);
		if (EnduranceIES)
		{
			Spot->SetIESTexture(EnduranceIES);
			Spot->SetUseIESBrightness(false);
		}
		// Unshadowed for 4K GPU budget; SetAffectReflection is dynamically gated strictly to
		// wet/rain surfaces inside SetWeatherLightingState (false in dry dusk -> zero pit-wall blasts).
		Spot->SetCastShadows(false);
		Spot->SetCastVolumetricShadow(false);
		Spot->SetAffectGlobalIllumination(false);
		Spot->SetAffectReflection(false);
		Spot->SetVolumetricScatteringIntensity(0.0f);
		Spot->SetVisibility(false, false);
		if (GetWorld())
		{
			Spot->RegisterComponent();
		}
		return Spot;
	};
	if (!HeadlightSpotL) HeadlightSpotL = MakeSpot(TEXT("FocusHeadlightSpotL"), -1.0);
	if (!HeadlightSpotR) HeadlightSpotR = MakeSpot(TEXT("FocusHeadlightSpotR"), +1.0);
}

void ATourCarBody::EnsureRivalHeadlightSpot()
{
	if (RivalHeadlightSpot)
	{
		return;
	}
	const FVector MountCm = Vehicle().HeadlightLocalOffsetCm;
	UTextureLightProfile* EnduranceIES = LoadObject<UTextureLightProfile>(
		nullptr, TEXT("/Game/Rendering/T_IES_GT3_Endurance.T_IES_GT3_Endurance"));
	USpotLightComponent* Spot = NewObject<USpotLightComponent>(this, TEXT("CloseRivalHeadlightSpot"));
	Spot->SetupAttachment(GetRootComponent());
	Spot->SetMobility(EComponentMobility::Movable);
	Spot->SetRelativeLocation(FVector(MountCm.X, 0.0, MountCm.Z));
	Spot->SetRelativeRotation(FRotator(FocusHeadlightDipPitchDeg - 0.8f, 0.0f, 0.0f));
	Spot->bUseInverseSquaredFalloff = true;
	Spot->SetIntensityUnits(ELightUnits::Candelas);
	Spot->SetIntensity(0.0f);
	Spot->SetLightColor(FLinearColor(0.92f, 0.965f, 1.0f), true);
	Spot->SetAttenuationRadius(RivalHeadlightRadiusCm);
	Spot->SetInnerConeAngle(10.0f);
	Spot->SetOuterConeAngle(38.0f);
	Spot->SetSourceRadius(14.0f);
	Spot->SetSpecularScale(FocusHeadlightDrySpecularScale);
	if (EnduranceIES)
	{
		Spot->SetIESTexture(EnduranceIES);
		Spot->SetUseIESBrightness(false);
	}
	Spot->SetCastShadows(false);
	Spot->SetCastVolumetricShadow(false);
	Spot->SetAffectGlobalIllumination(false);
	Spot->SetAffectReflection(false);
	Spot->SetVolumetricScatteringIntensity(0.0f);
	Spot->SetVisibility(false, false);
	if (GetWorld())
	{
		Spot->RegisterComponent();
	}
	RivalHeadlightSpot = Spot;
}

ATourCarBody::FTourRearTaillightRectSpec ATourCarBody::ResolveRearTaillightRectSpec(ETourVehicleId Model)
{
	FTourRearTaillightRectSpec Spec;
	switch (Model)
	{
	case ETourVehicleId::Su7Ultra:
		Spec.bDualBars = false;
		Spec.LocalOffsetCm = FVector(-257.0, 0.0, 38.0);
		Spec.SourceWidthCm = 132.0f;
		Spec.SourceHeightCm = 4.0f;
		Spec.PitchDeg = -2.4f;
		Spec.SpecularScale = 1.00f;
		Spec.DiffuseScale = 0.018f;
		break;

	case ETourVehicleId::Porsche992Gt3R:
		Spec.bDualBars = false;
		Spec.LocalOffsetCm = FVector(-208.0, 0.0, 32.0);
		Spec.FiaRainLightLocalOffsetCm = FVector(-211.0, 0.0, -6.0);
		Spec.SourceWidthCm = 132.0f;
		Spec.SourceHeightCm = 4.0f;
		Spec.PitchDeg = -2.4f;
		Spec.SpecularScale = 1.00f;
		Spec.DiffuseScale = 0.018f;
		break;

	case ETourVehicleId::HuracanGt3:
		Spec.bDualBars = true;
		Spec.LocalOffsetCm = FVector(-202.0, 56.0, 28.0);
		Spec.FiaRainLightLocalOffsetCm = FVector(-205.0, 0.0, -4.0);
		Spec.SourceWidthCm = 42.0f;
		Spec.SourceHeightCm = 4.0f;
		Spec.PitchDeg = -2.6f;
		Spec.SpecularScale = 1.00f;
		Spec.DiffuseScale = 0.018f;
		break;

	case ETourVehicleId::MercedesAmgGt3Evo:
		Spec.bDualBars = true;
		Spec.LocalOffsetCm = FVector(-240.0, 58.0, 31.0);
		// Exact AMG GT3 Evo diffuser FIA LED pod height (0.340 m above ground -> -16.0 cm in RootComponent CG space)
		Spec.FiaRainLightLocalOffsetCm = FVector(-237.5, 0.0, -16.0);
		Spec.SourceWidthCm = 44.0f;
		Spec.SourceHeightCm = 4.0f;
		Spec.PitchDeg = -2.6f;
		Spec.SpecularScale = 1.00f;
		Spec.DiffuseScale = 0.018f;
		break;

	case ETourVehicleId::BmwM4Gt3:
		Spec.bDualBars = true;
		Spec.LocalOffsetCm = FVector(-257.0, 58.0, 35.0);
		// Exact BMW M4 GT3 diffuser FIA LED pod height (0.422 m above ground -> -7.8 cm in RootComponent CG space)
		Spec.FiaRainLightLocalOffsetCm = FVector(-257.0, 0.0, -7.8);
		Spec.SourceWidthCm = 44.0f;
		Spec.SourceHeightCm = 4.0f;
		Spec.PitchDeg = -2.6f;
		Spec.SpecularScale = 1.00f;
		Spec.DiffuseScale = 0.018f;
		break;

	case ETourVehicleId::McLaren720SGt3:
		Spec.bDualBars = true;
		Spec.LocalOffsetCm = FVector(-193.0, 56.0, 30.0);
		Spec.FiaRainLightLocalOffsetCm = FVector(-196.0, 0.0, -10.0);
		Spec.SourceWidthCm = 42.0f;
		Spec.SourceHeightCm = 4.0f;
		Spec.PitchDeg = -2.6f;
		Spec.SpecularScale = 1.00f;
		Spec.DiffuseScale = 0.018f;
		break;

	default:
		break;
	}
	return Spec;
}

float ATourCarBody::ComputeRearTaillightRectIntensityCandelas(
	float BrakeIntensity,
	float /*RainStrobePulse*/,
	bool /*bIsGT3*/,
	bool bIsFocusCar,
	bool bDualBars,
	bool bWetRoad)
{
	const float SafeBrake = FMath::IsFinite(BrakeIntensity) ? FMath::Clamp(BrakeIntensity, 0.0f, 1.0f) : 0.0f;

	// Route B Bug Fix: Strictly decouple outer RearTaillightRectLightL/R from the central 4 Hz FIA
	// rain-light strobe! Mixing RainStrobePulse into outer +/-58 cm brake bars caused non-braking rivals
	// to flash twin giant red rectangles ON/OFF on wet asphalt every 250 ms. The central 4 Hz FIA rain
	// light now pulses strictly via its emissive LED pod, its aligned RainLightHaloMesh, and diffuser
	// mist volumetric scatter, while outer RectLights reflect steady braking only.
	const float BrakePeakCd = bWetRoad ? RearRectBrakePeakCandelas : RearRectDryDuskBrakePeakCandelas;
	const float TotalCd = (SafeBrake > 0.04f) ? (SafeBrake * BrakePeakCd) : 0.0f;
	if (TotalCd <= RearRectActiveThresholdCd)
	{
		return 0.0f;
	}
	const float RoleScale = bIsFocusCar ? 1.0f : RearRectRivalRoleScale;
	const float BarScale = bDualBars ? RearRectDualBarSplit : 1.0f;
	return TotalCd * RoleScale * BarScale;
}

void ATourCarBody::EnsureRearTaillightRectLights()
{
	const FTourRearTaillightRectSpec Spec = ResolveRearTaillightRectSpec(Vehicle().Model);
	const bool bNeedSecond = Spec.bDualBars;
	if (RearTaillightRectLightL && (!bNeedSecond || RearTaillightRectLightR))
	{
		return;
	}

	// Item 484 Q2: Physical horizontal URectLightComponent taillight reflection bar(s).
	// Low grazing rear pitch (~-3..-4 deg), narrow 4-5 cm height, physical inverse-squared
	// falloff (Candelas), high SpecularScale + restrained DiffuseScale (0.08) so braking and
	// 4 Hz FIA rain-light flashes cast realistic elongated crimson specular reflection columns
	// along wet asphalt & puddles with ZERO circular red ground disc.
	auto MakeRectBar = [&](const TCHAR* Name, double YOffsetCm) -> URectLightComponent*
	{
		URectLightComponent* Rect = NewObject<URectLightComponent>(this, Name);
		Rect->SetupAttachment(GetRootComponent());
		Rect->SetMobility(EComponentMobility::Movable);
		Rect->SetRelativeLocation(FVector(Spec.LocalOffsetCm.X, YOffsetCm, Spec.LocalOffsetCm.Z));
		Rect->SetRelativeRotation(FRotator(Spec.PitchDeg, 180.0f, 0.0f));
		// URectLightComponent natively evaluates physical inverse-squared area-light falloff in Candelas.
		Rect->SetIntensityUnits(ELightUnits::Candelas);
		Rect->SetIntensity(0.0f);
		// Route B: ACES-safe deep saturated ruby crimson (eliminates washed-out salmon/orange ground tint)
		Rect->SetLightColor(FLinearColor(1.0f, 0.003f, 0.008f), true);
		Rect->SetSourceWidth(Spec.SourceWidthCm);
		Rect->SetSourceHeight(Spec.SourceHeightCm);
		Rect->SetBarnDoorAngle(Spec.BarnDoorAngleDeg);
		Rect->SetBarnDoorLength(Spec.BarnDoorLengthCm);
		Rect->SetAttenuationRadius(Spec.AttenuationRadiusCm);
		Rect->SetSpecularScale(Spec.SpecularScale);
		Rect->SetDiffuseScale(Spec.DiffuseScale);
		Rect->SetVolumetricScatteringIntensity(0.0f);
		Rect->SetCastShadows(false);
		Rect->SetCastVolumetricShadow(false);
		Rect->SetAffectGlobalIllumination(false);
		Rect->SetAffectReflection(true);
		Rect->SetVisibility(false, false);
		if (GetWorld())
		{
			Rect->RegisterComponent();
		}
		return Rect;
	};

	if (!RearTaillightRectLightL)
	{
		const double LeftY = bNeedSecond ? -FMath::Abs(Spec.LocalOffsetCm.Y) : 0.0;
		RearTaillightRectLightL = MakeRectBar(
			bNeedSecond ? TEXT("RearTaillightRectLightL") : TEXT("RearTaillightRectLightBar"),
			LeftY);
	}
	if (bNeedSecond && !RearTaillightRectLightR)
	{
		RearTaillightRectLightR = MakeRectBar(TEXT("RearTaillightRectLightR"), FMath::Abs(Spec.LocalOffsetCm.Y));
	}
}

void ATourCarBody::EnsureRivalHeadlightHalos()
{
	if (HeadlightHaloMesh)
	{
		return;
	}
	// P1.2-B2 + Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Zero-RT UTourVfxQuadMeshComponent attached to
	// StaticShell (when static meshes active) with bUseAttachParentBound=true + occlusion query skip.
	HeadlightHaloMesh = NewObject<UTourVfxQuadMeshComponent>(this, TEXT("RivalHeadlightHalos"));
	USceneComponent* HaloParent = (bUsingStaticMeshes && StaticShell) ? static_cast<USceneComponent*>(StaticShell.Get()) : GetRootComponent();
	HeadlightHaloMesh->SetupAttachment(HaloParent);
	if (bUsingStaticMeshes && StaticShell)
	{
		HeadlightHaloMesh->SetRelativeLocation(-StaticShellLiftOffsetCm);
		HeadlightHaloMesh->bUseAttachParentBound = true;
	}
	HeadlightHaloMesh->SetMobility(EComponentMobility::Movable);
	HeadlightHaloMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	HeadlightHaloMesh->SetGenerateOverlapEvents(false);
	HeadlightHaloMesh->SetCastShadow(false);
	HeadlightHaloMesh->bCastContactShadow = false;
	HeadlightHaloMesh->bAffectDistanceFieldLighting = false;
	HeadlightHaloMesh->bAffectDynamicIndirectLighting = false;
	HeadlightHaloMesh->bVisibleInRayTracing = false;
	HeadlightHaloMesh->bRenderInDepthPass = false;
	HeadlightHaloMesh->bUseAsOccluder = false;
	HeadlightHaloMesh->bTreatAsBackgroundForOcclusion = true;
	HeadlightHaloMesh->SetReceivesDecals(false);
	HeadlightHaloMesh->TranslucencySortPriority = 1;
	HeadlightHaloMesh->SetUnlitCompactVertexUpdate(false);

	// Item 446 Option A: replace legacy 2.72 m side-visible crossed triangle cones with:
	//   1) 2 camera-facing directional headlamp glare cards anchored at real headlamp lenses
	//      (VC.a = 1.0; expanded in M_HeadlightHalo WPO & gated by Fresnel view-angle dot(Fwd, ToCam)^3.5)
	//   2) 2 low-profile wet ground light pools hovering ~2 cm above asphalt ahead of the nose
	//      (VC.a = 0.0; soft Gaussian ellipse modulated by MPC_TourWeather.GlobalWetness & DepthFade)
	TArray<FVector> Verts;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> EmptyUV1;
	TArray<FLinearColor> Colors;

	const FVector MountCm = Vehicle().HeadlightLocalOffsetCm;
	const FLinearColor GlareTint(0.92f, 0.965f, 1.0f, 1.0f); // A = 1.0 -> directional lens glare card
	const FLinearColor PoolTint(0.86f, 0.93f, 1.0f, 0.0f);   // A = 0.0 -> wet asphalt ground light pool

	for (const double SideSign : { -1.0, 1.0 })
	{
		// 1. Directional lens glare card (4 identical center vertices expanded camera-facing in shader WPO).
		const FVector LensCenter(MountCm.X + 4.0, SideSign * MountCm.Y, MountCm.Z);
		const int32 BaseG = Verts.Num();
		Verts.Append({ LensCenter, LensCenter, LensCenter, LensCenter });
		Normals.Append({ FVector::ForwardVector, FVector::ForwardVector, FVector::ForwardVector, FVector::ForwardVector });
		UV0.Append({ FVector2D(0.0, 0.0), FVector2D(1.0, 0.0), FVector2D(1.0, 1.0), FVector2D(0.0, 1.0) });
		Colors.Append({ GlareTint, GlareTint, GlareTint, GlareTint });
		Indices.Append({ BaseG + 0, BaseG + 1, BaseG + 2, BaseG + 0, BaseG + 2, BaseG + 3 });

		// 2. Contender A P1-4: Elongated grazing Fresnel wet-road headlight reflection ribbon (~17.5 m)
		const double PoolZ = -47.5;
		const double StartX = MountCm.X + 36.0;
		const double EndX = MountCm.X + 1780.0;
		const double CenterY = SideSign * (MountCm.Y * 0.88);
		const double HalfNearY = 38.0;
		const double HalfFarY = 148.0;
		const int32 BaseP = Verts.Num();
		Verts.Add(FVector(StartX, CenterY - HalfNearY, PoolZ));
		Verts.Add(FVector(StartX, CenterY + HalfNearY, PoolZ));
		Verts.Add(FVector(EndX,   CenterY + HalfFarY,  PoolZ));
		Verts.Add(FVector(EndX,   CenterY - HalfFarY,  PoolZ));
		Normals.Append({ FVector::ForwardVector, FVector::ForwardVector, FVector::ForwardVector, FVector::ForwardVector });
		UV0.Append({ FVector2D(0.0, 0.0), FVector2D(0.0, 1.0), FVector2D(1.0, 1.0), FVector2D(1.0, 0.0) });
		Colors.Append({ PoolTint, PoolTint, PoolTint, PoolTint });
		Indices.Append({ BaseP + 0, BaseP + 1, BaseP + 2, BaseP + 0, BaseP + 2, BaseP + 3 });
	}

	HeadlightHaloMesh->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, EmptyUV1, Colors, false);
	if (UMaterialInterface* HaloMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_HeadlightHalo.M_HeadlightHalo")))
	{
		HeadlightHaloMID = UMaterialInstanceDynamic::Create(HaloMat, this);
		if (HeadlightHaloMID)
		{
			HeadlightHaloMID->SetScalarParameterValue(TEXT("HaloIntensity"), 0.55f);
			AppliedHaloIntensity = 0.55f;
			++HaloMidParamWriteCount;
			HeadlightHaloMesh->SetMaterial(0, HeadlightHaloMID);
		}
	}
	HeadlightHaloMesh->SetVisibility(false, false);
	if (GetWorld())
	{
		HeadlightHaloMesh->RegisterComponent();
	}
	bHeadlightHalosVisible = false;
}

void ATourCarBody::EnsureHeadlightVolumetricCones()
{
	if (HeadlightVolumetricConeMesh)
	{
		return;
	}
	// Route B-v3: Dedicated 1-DC 3D Fresnel-faded twin volumetric LED beam cones (+0 MB RT Pool)
	// with exact pixel-shader LeadClipDistCm plane so Dusk pack headlights carve unmistakable Tyndall
	// shafts through rain right up to the lead car's wake without blowing out its rear bumper!
	HeadlightVolumetricConeMesh = NewObject<UTourVfxQuadMeshComponent>(this, TEXT("HeadlightVolumetricCones"));
	USceneComponent* ConeParent = (bUsingStaticMeshes && StaticShell) ? static_cast<USceneComponent*>(StaticShell.Get()) : GetRootComponent();
	HeadlightVolumetricConeMesh->SetupAttachment(ConeParent);
	if (bUsingStaticMeshes && StaticShell)
	{
		HeadlightVolumetricConeMesh->SetRelativeLocation(-StaticShellLiftOffsetCm);
		HeadlightVolumetricConeMesh->bUseAttachParentBound = true;
	}
	HeadlightVolumetricConeMesh->SetMobility(EComponentMobility::Movable);
	HeadlightVolumetricConeMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	HeadlightVolumetricConeMesh->SetGenerateOverlapEvents(false);
	HeadlightVolumetricConeMesh->SetCastShadow(false);
	HeadlightVolumetricConeMesh->bCastContactShadow = false;
	HeadlightVolumetricConeMesh->bAffectDistanceFieldLighting = false;
	HeadlightVolumetricConeMesh->bAffectDynamicIndirectLighting = false;
	HeadlightVolumetricConeMesh->bVisibleInRayTracing = false;
	HeadlightVolumetricConeMesh->bRenderInDepthPass = false;
	HeadlightVolumetricConeMesh->bUseAsOccluder = false;
	HeadlightVolumetricConeMesh->bTreatAsBackgroundForOcclusion = true;
	HeadlightVolumetricConeMesh->SetReceivesDecals(false);
	HeadlightVolumetricConeMesh->TranslucencySortPriority = 1;
	HeadlightVolumetricConeMesh->SetUnlitCompactVertexUpdate(false);

	TArray<FVector> Verts;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;

	const FVector MountCm = Vehicle().HeadlightLocalOffsetCm;
	constexpr int32 Sides = 12;
	constexpr double ConeLenCm = 2400.0;
	constexpr double NearRadCm = 11.0;
	constexpr double FarRadYCm = 265.0;
	constexpr double FarRadZCm = 155.0;
	constexpr double DipTan = -0.068; // ~-3.9 deg grounded dip
	const FLinearColor ConeTint(0.92f, 0.965f, 1.0f, 1.0f);

	for (const double SideSign : { -1.0, 1.0 })
	{
		const FVector Origin(MountCm.X + 8.0, SideSign * MountCm.Y, MountCm.Z);
		const FVector EndCenter(Origin.X + ConeLenCm, Origin.Y + SideSign * 55.0, Origin.Z + ConeLenCm * DipTan);
		for (int32 S = 0; S < Sides; ++S)
		{
			const double A0 = (double(S) / double(Sides)) * UE_TWO_PI;
			const double A1 = (double(S + 1) / double(Sides)) * UE_TWO_PI;
			const double C0 = FMath::Cos(A0), S0 = FMath::Sin(A0);
			const double C1 = FMath::Cos(A1), S1 = FMath::Sin(A1);

			const FVector P00 = Origin    + FVector(0.0, C0 * NearRadCm, S0 * NearRadCm);
			const FVector P01 = Origin    + FVector(0.0, C1 * NearRadCm, S1 * NearRadCm);
			const FVector P11 = EndCenter + FVector(0.0, C1 * FarRadYCm, S1 * FarRadZCm);
			const FVector P10 = EndCenter + FVector(0.0, C0 * FarRadYCm, S0 * FarRadZCm);
			const FVector N0 = FVector(-0.10, C0, S0).GetSafeNormal();
			const FVector N1 = FVector(-0.10, C1, S1).GetSafeNormal();

			const int32 Base = Verts.Num();
			Verts.Append({ P00, P01, P11, P10 });
			Normals.Append({ N0, N1, N1, N0 });
			// UV0.x = axial fraction [0..1], UV0.y = radial wrap; UV1.x = exact axial cm from headlamp for LeadClipDistCm
			UV0.Append({ FVector2D(0.0, double(S) / Sides), FVector2D(0.0, double(S + 1) / Sides),
			             FVector2D(1.0, double(S + 1) / Sides), FVector2D(1.0, double(S) / Sides) });
			UV1.Append({ FVector2D(0.0, 0.0), FVector2D(0.0, 0.0), FVector2D(ConeLenCm, 0.0), FVector2D(ConeLenCm, 0.0) });
			Colors.Append({ ConeTint, ConeTint, ConeTint, ConeTint });
			Indices.Append({ Base + 0, Base + 1, Base + 2, Base + 0, Base + 2, Base + 3 });
		}
	}

	HeadlightVolumetricConeMesh->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, UV1, Colors, false);
	if (UMaterialInterface* ConeMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Rendering/M_HeadlightVolumetricCone.M_HeadlightVolumetricCone")))
	{
		HeadlightVolumetricConeMID = UMaterialInstanceDynamic::Create(ConeMat, this);
		if (HeadlightVolumetricConeMID)
		{
			HeadlightVolumetricConeMID->SetScalarParameterValue(TEXT("ConeIntensity"), 0.0f);
			HeadlightVolumetricConeMID->SetScalarParameterValue(TEXT("LeadClipDistCm"), 3000.0f);
			HeadlightVolumetricConeMesh->SetMaterial(0, HeadlightVolumetricConeMID);
		}
	}
	HeadlightVolumetricConeMesh->SetVisibility(false, false);
	if (GetWorld())
	{
		HeadlightVolumetricConeMesh->RegisterComponent();
	}
	bHeadlightVolumetricConesVisible = false;
}

void ATourCarBody::EnsureRainLightWetHalos()
{
	if (RainLightHaloMesh)
	{
		return;
	}
	// Route B-v3: Dedicated 1-DC additive wet-air radial halo quads at FIA rain light & rear tail bars
	// synced to 4 Hz FIA strobe & braking (+0 MB RT Pool, strictly hidden when dry/Showroom).
	RainLightHaloMesh = NewObject<UTourVfxQuadMeshComponent>(this, TEXT("RainLightWetHalos"));
	USceneComponent* HaloParent = (bUsingStaticMeshes && StaticShell) ? static_cast<USceneComponent*>(StaticShell.Get()) : GetRootComponent();
	RainLightHaloMesh->SetupAttachment(HaloParent);
	if (bUsingStaticMeshes && StaticShell)
	{
		RainLightHaloMesh->SetRelativeLocation(-StaticShellLiftOffsetCm);
		RainLightHaloMesh->bUseAttachParentBound = true;
	}
	RainLightHaloMesh->SetMobility(EComponentMobility::Movable);
	RainLightHaloMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	RainLightHaloMesh->SetGenerateOverlapEvents(false);
	RainLightHaloMesh->SetCastShadow(false);
	RainLightHaloMesh->bCastContactShadow = false;
	RainLightHaloMesh->bAffectDistanceFieldLighting = false;
	RainLightHaloMesh->bAffectDynamicIndirectLighting = false;
	RainLightHaloMesh->bVisibleInRayTracing = false;
	RainLightHaloMesh->bRenderInDepthPass = false;
	RainLightHaloMesh->bUseAsOccluder = false;
	RainLightHaloMesh->bTreatAsBackgroundForOcclusion = true;
	RainLightHaloMesh->SetReceivesDecals(false);
	RainLightHaloMesh->TranslucencySortPriority = 2;
	RainLightHaloMesh->SetUnlitCompactVertexUpdate(false);

	const FTourRearTaillightRectSpec TailSpec = ResolveRearTaillightRectSpec(Vehicle().Model);
	TArray<FVector> Verts;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;

	auto AddHaloQuad = [&](const FVector& Center, float HalfSizeCm, float IsFiaRainLamp)
	{
		const int32 Base = Verts.Num();
		Verts.Append({ Center, Center, Center, Center });
		Normals.Append({ -FVector::ForwardVector, -FVector::ForwardVector, -FVector::ForwardVector, -FVector::ForwardVector });
		UV0.Append({ FVector2D(0.0, 0.0), FVector2D(1.0, 0.0), FVector2D(1.0, 1.0), FVector2D(0.0, 1.0) });
		UV1.Append({ FVector2D(HalfSizeCm, IsFiaRainLamp), FVector2D(HalfSizeCm, IsFiaRainLamp),
		             FVector2D(HalfSizeCm, IsFiaRainLamp), FVector2D(HalfSizeCm, IsFiaRainLamp) });
		const FLinearColor Col(1.0f, 0.0f, 0.025f, IsFiaRainLamp);
		Colors.Append({ Col, Col, Col, Col });
		Indices.Append({ Base + 0, Base + 1, Base + 2, Base + 0, Base + 2, Base + 3 });
	};

	if (IsGT3())
	{
		// Central FIA 4 Hz rain light anchored directly on per-model diffuser LED pod coordinates
		AddHaloQuad(TailSpec.FiaRainLightLocalOffsetCm, 11.5f, 1.0f);
	}
	if (TailSpec.bDualBars)
	{
		AddHaloQuad(FVector(TailSpec.LocalOffsetCm.X - 2.0, -FMath::Abs(TailSpec.LocalOffsetCm.Y), TailSpec.LocalOffsetCm.Z), 16.0f, 0.0f);
		AddHaloQuad(FVector(TailSpec.LocalOffsetCm.X - 2.0,  FMath::Abs(TailSpec.LocalOffsetCm.Y), TailSpec.LocalOffsetCm.Z), 16.0f, 0.0f);
	}
	else
	{
		AddHaloQuad(FVector(TailSpec.LocalOffsetCm.X - 2.0, -34.0, TailSpec.LocalOffsetCm.Z), 18.0f, 0.0f);
		AddHaloQuad(FVector(TailSpec.LocalOffsetCm.X - 2.0,  34.0, TailSpec.LocalOffsetCm.Z), 18.0f, 0.0f);
	}

	RainLightHaloMesh->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, UV1, Colors, false);
	if (UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Rendering/M_RainLightWetHalo.M_RainLightWetHalo")))
	{
		RainLightHaloMID = UMaterialInstanceDynamic::Create(Mat, this);
		if (RainLightHaloMID)
		{
			RainLightHaloMID->SetScalarParameterValue(TEXT("BrakeDrive"), 0.0f);
			RainLightHaloMID->SetScalarParameterValue(TEXT("StrobeDrive"), 0.0f);
			RainLightHaloMesh->SetMaterial(0, RainLightHaloMID);
		}
	}
	RainLightHaloMesh->SetVisibility(false, false);
	if (GetWorld())
	{
		RainLightHaloMesh->RegisterComponent();
	}
	bRainLightHalosVisible = false;
}

void ATourCarBody::SetWeatherLightingState(
	int32 InCarIndex,
	bool bInIsFocusCar,
	float InRainLightActive,
	float InHeadlightBoost,
	bool bInShowroomSuppressed,
	float InLeadCarDistCm,
	float InCarSpeedMps,
	bool bInAllowRearCrimsonBounce,
	float InRearRedBounceDrive,
	bool bInEnableVolumetricHeadlights,
	float InBrakeDrive,
	float InRainStrobeDrive,
	bool bInUseExternalBatchedHalos,
	float InGlobalWetness,
	bool bInAllowRivalHeadlightSpot)
{
	const bool bBecameFocusCar = (!bLastReportedFocusCar && bInIsFocusCar);
	bLastReportedFocusCar = bInIsFocusCar;
	if (bBecameFocusCar && (bWheelPoseDeferredInDistantFar || bWheelMidDeferredInDistantFar))
	{
		FlushDeferredWheelVisualState();
	}
	const bool bSuppressed = bInShowroomSuppressed || bShowroomHeroLOD;
	const float EffBoost = bSuppressed ? 1.0f : FMath::Clamp(InHeadlightBoost, 1.0f, 3.0f);
	const float EffRainLight = bSuppressed ? 0.0f : FMath::Clamp(InRainLightActive, 0.0f, 1.0f);
	// Resolve wet vs dry road state cleanly (backward-compatible when InGlobalWetness < 0).
	const bool bWetRoad = !bSuppressed && ((InGlobalWetness >= 0.0f)
		? (InGlobalWetness >= FocusHeadlightWetReflectThresh || EffRainLight > 0.5f)
		: (EffRainLight > 0.5f || EffBoost >= 1.80f));
	AppliedGlobalWetness = bSuppressed ? 0.0f : FMath::Clamp(InGlobalWetness >= 0.0f ? InGlobalWetness : (bWetRoad ? 0.8f : 0.0f), 0.0f, 1.0f);
	if (!bSuppressed && InCarSpeedMps >= 0.0f)
	{
		AppliedCarSpeedMps = FMath::Clamp(InCarSpeedMps, 0.0f, 120.0f);
	}

	// 0. Item 458 M2 + Visuals 3.1A fix: Push live per-car CarSpeedMps onto Paint & Glass MIDs when
	//    wet/raining so side panels and windows stream diagonal airflow rivulets at each car's true
	//    physical speed (tracks AppliedWetMidCarSpeedMps separately from AppliedCarSpeedMps so the
	//    dirty check is never defeated by the stint-wear speed cache above; 0 change when dry).
	if (!bSuppressed && InCarSpeedMps >= 0.0f && (bWetRoad || EffRainLight > 0.1f || EffBoost > 1.05f)
		&& !ShouldSkipDistantWheelMidWrite(DetailTier, bLastReportedFocusCar, bShowroomHeroLOD))
	{
		const float SafeSpeed = FMath::Clamp(InCarSpeedMps, 0.0f, 120.0f);
		if (!FMath::IsNearlyEqual(AppliedWetMidCarSpeedMps, SafeSpeed, 0.35f))
		{
			AppliedWetMidCarSpeedMps = SafeSpeed;
			++CarSpeedMidParamWriteCount;
			if (PaintMaterial)
			{
				PaintMaterial->SetScalarParameterValue(TEXT("CarSpeedMps"), SafeSpeed);
			}
			if (Su7GlazingMaterial)
			{
				Su7GlazingMaterial->SetScalarParameterValue(TEXT("CarSpeedMps"), SafeSpeed);
			}
			if (Vehicle().bUsesSplitStaticPackage && StaticShell && GlassSlotIndex != INDEX_NONE && !CloseGlassMID && CloseGlassMaterial)
			{
				CloseGlassMID = UMaterialInstanceDynamic::Create(CloseGlassMaterial, this);
				if (CloseGlassMID)
				{
					CloseGlassMaterial = CloseGlassMID;
					RefreshGlassSlotMaterial();
				}
			}
			if (CloseGlassMID)
			{
				CloseGlassMID->SetScalarParameterValue(TEXT("CarSpeedMps"), SafeSpeed);
			}
		}
	}

	// 1. Staggered per-car FIA 4 Hz rain light phase offset (CarIndex * 0.19 s) on GT3 BRAKELIGHT MID.
	const float PhaseOffset = static_cast<float>(FMath::Abs(InCarIndex) % 8) * 0.19f;
	if (!FMath::IsNearlyEqual(AppliedRainLightPhaseOffset, PhaseOffset, 1.e-4f))
	{
		AppliedRainLightPhaseOffset = PhaseOffset;
		if (Vehicle().bUsesSplitStaticPackage && TailBrakeLights)
		{
			TailBrakeLights->SetScalarParameterValue(TEXT("RainLightPhaseOffset"), PhaseOffset);
		}
	}

	// 2. Boost Xiaomi SU7 Ultra WhiteLED headlamps in rain (no FIA rear rain light strobe on road EV).
	if (!Vehicle().bUsesSplitStaticPackage && Su7HeadlightMaterial)
	{
		if (!FMath::IsNearlyEqual(AppliedSu7HeadlightBoost, EffBoost, 0.02f))
		{
			Su7HeadlightMaterial->SetScalarParameterValue(TEXT("Glow"), 8.5f * EffBoost);
			AppliedSu7HeadlightBoost = EffBoost;
		}
	}

	// 3. Preserve >35 m chasing headlights in rain and inside M_Gt3Mirror.
	const bool bBoosted = !bSuppressed && (EffBoost > 1.05f || EffRainLight > 0.5f);
	if (bHeadlightsBoostedForRain != bBoosted)
	{
		bHeadlightsBoostedForRain = bBoosted;
		RefreshGlassSlotMaterial();
	}

	// 4. Focus-car-only 2 non-shadow physical inverse-squared IES endurance SpotLights
	//    (Item 553 Option 2A: dry dusk uses subtle grounded low-beam candelas with SetAffectReflection(false)
	//    to eliminate cartoon triangles & pit-wall/rear-wing blasts; rain enables wet specular columns).
	const float DrySolarAtten = bWetRoad
		? 1.0f
		: TourRadiometry::ComputeDryHeadlightSolarAtten(FTourLookDev::GetActiveSolarElevationDeg());

	const bool bWantFocusSpots = bInIsFocusCar && !bSuppressed && (EffBoost > 1.05f);
	if (bWantFocusSpots)
	{
		EnsureFocusHeadlightSpots();
		const float LeadSpanCm = FMath::Max(1.0f, FocusHeadlightLeadFarDistCm - FocusHeadlightLeadCloseDistCm);
		const float LeadAtten = (InLeadCarDistCm > 0.0f && InLeadCarDistCm < FocusHeadlightLeadFarDistCm)
			? FMath::Lerp(FocusHeadlightLeadMinAtten, 1.0f,
				FMath::Clamp((InLeadCarDistCm - FocusHeadlightLeadCloseDistCm) / LeadSpanCm, 0.0f, 1.0f))
			: 1.0f;
		const float TargetRadiusCm = bWetRoad
			? FocusHeadlightWetRadiusCm
			: (FocusHeadlightDryRadiusCm * FMath::Lerp(0.45f, 1.0f, DrySolarAtten));
		const float TargetSpecScale = bWetRoad
			? FocusHeadlightWetSpecularScale
			: (FocusHeadlightDrySpecularScale * DrySolarAtten);
		const float BaseCandelas = bWetRoad
			? FMath::Lerp(FocusHeadlightWetMinCandelas, FocusHeadlightWetMaxCandelas,
				FMath::Clamp((EffBoost - 1.50f) / 1.10f, 0.0f, 1.0f))
			: (FMath::Lerp(FocusHeadlightDryMinCandelas, FocusHeadlightDryMaxCandelas,
				FMath::Clamp((EffBoost - 1.35f) / 0.35f, 0.0f, 1.0f)) * DrySolarAtten);
		const float TargetIntensity = BaseCandelas * LeadAtten;
		const float RainBoost01 = FMath::Clamp((EffBoost - 1.0f) / 1.6f, 0.0f, 1.0f);
		// Route B-v3: Steeper road-grazing dip when drafting closely (-4.2 -> -6.2 deg) keeps wet-road
		// headlight reflections bright beneath/beside the lead car without blasting its rear bumper!
		const float CloseFollow01 = (InLeadCarDistCm > 0.0f && InLeadCarDistCm < FocusHeadlightLeadFarDistCm)
			? (1.0f - FMath::Clamp((InLeadCarDistCm - FocusHeadlightLeadCloseDistCm) / LeadSpanCm, 0.0f, 1.0f))
			: 0.0f;
		const float TargetDipPitchDeg = FMath::Lerp(FocusHeadlightDipPitchDeg, -6.2f, CloseFollow01);
		const float TargetVolScatter = bInEnableVolumetricHeadlights ? FMath::Lerp(12.0f, 20.0f, RainBoost01) : 0.0f;
		for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
		{
			USpotLightComponent* Spot = (SideIdx == 0) ? HeadlightSpotL.Get() : HeadlightSpotR.Get();
			if (!Spot) continue;
			if (!Spot->IsVisible()) Spot->SetVisibility(true, false);
			const float TargetYaw = (SideIdx == 0) ? -1.0f : 1.0f;
			if (!FMath::IsNearlyEqual(Spot->GetRelativeRotation().Pitch, TargetDipPitchDeg, 0.08f))
			{
				Spot->SetRelativeRotation(FRotator(TargetDipPitchDeg, TargetYaw, 0.0f));
			}
			// Visuals 3.0 Wave 2: Physical TourRadiometry low-beam candelas + restrained dry SpecularScale (0.25)
			// allow subtle asphalt/barrier reflection on Dry Dusk without Item 553 pit-wall blowout.
			if (!Spot->bAffectReflection)
			{
				Spot->SetAffectReflection(true);
			}
			if (!FMath::IsNearlyEqual(Spot->SpecularScale, TargetSpecScale, 1.e-3f))
			{
				Spot->SetSpecularScale(TargetSpecScale);
			}
			if (!FMath::IsNearlyEqual(Spot->AttenuationRadius, TargetRadiusCm, 10.0f))
			{
				Spot->SetAttenuationRadius(TargetRadiusCm);
			}
			if (!FMath::IsNearlyEqual(Spot->Intensity, TargetIntensity, 0.5f))
			{
				Spot->SetIntensity(TargetIntensity);
			}
			if (!FMath::IsNearlyEqual(Spot->VolumetricScatteringIntensity, TargetVolScatter, 0.1f))
			{
				Spot->SetVolumetricScatteringIntensity(TargetVolScatter);
			}
		}

		// Route B-v3: Dedicated 3D Fresnel-faded twin volumetric LED beam cones with exact pixel-shader LeadClipDistCm
		const bool bWantVolCones = bWetRoad && bInEnableVolumetricHeadlights;
		if (bWantVolCones)
		{
			EnsureHeadlightVolumetricCones();
			if (HeadlightVolumetricConeMesh)
			{
				if (!bHeadlightVolumetricConesVisible)
				{
					HeadlightVolumetricConeMesh->SetVisibility(true, false);
					bHeadlightVolumetricConesVisible = true;
				}
				if (HeadlightVolumetricConeMID)
				{
					const float TargetConeInt = FMath::Lerp(0.45f, 1.0f, RainBoost01);
					const float TargetLeadClip = (InLeadCarDistCm > 180.0f) ? FMath::Clamp(InLeadCarDistCm - 180.0f, 320.0f, 2600.0f) : 2600.0f;
					if (!FMath::IsNearlyEqual(AppliedConeIntensity, TargetConeInt, 0.01f))
					{
						HeadlightVolumetricConeMID->SetScalarParameterValue(TEXT("ConeIntensity"), TargetConeInt);
						AppliedConeIntensity = TargetConeInt;
					}
					if (!FMath::IsNearlyEqual(AppliedConeLeadClipCm, TargetLeadClip, 15.0f))
					{
						HeadlightVolumetricConeMID->SetScalarParameterValue(TEXT("LeadClipDistCm"), TargetLeadClip);
						AppliedConeLeadClipCm = TargetLeadClip;
					}
				}
			}
		}
		else if (HeadlightVolumetricConeMesh && bHeadlightVolumetricConesVisible)
		{
			HeadlightVolumetricConeMesh->SetVisibility(false, false);
			bHeadlightVolumetricConesVisible = false;
		}
	}
	else
	{
		for (USpotLightComponent* Spot : { HeadlightSpotL.Get(), HeadlightSpotR.Get() })
		{
			if (!Spot) continue;
			if (Spot->IsVisible())
			{
				Spot->SetIntensity(0.0f);
				Spot->SetVolumetricScatteringIntensity(0.0f);
				Spot->SetVisibility(false, false);
			}
		}
		if (HeadlightVolumetricConeMesh && bHeadlightVolumetricConesVisible)
		{
			HeadlightVolumetricConeMesh->SetVisibility(false, false);
			bHeadlightVolumetricConesVisible = false;
		}
	}

	// 4a. Visuals 3.0 Wave 2: Single lightweight centered low-beam SpotLight on nearest 2-3 close rivals (<35 m)
	//     during Dusk/Overcast/Rain so nearby rivals cast realistic headlight pools ahead on asphalt & in mirrors.
	const bool bWantRivalSpot = !bInIsFocusCar && bInAllowRivalHeadlightSpot && !bSuppressed && (EffBoost > 1.25f) && (bWetRoad || DrySolarAtten > 0.20f);
	if (bWantRivalSpot)
	{
		EnsureRivalHeadlightSpot();
		if (USpotLightComponent* RSpot = RivalHeadlightSpot.Get())
		{
			const float TargetRivalCd = bWetRoad
				? RivalHeadlightWetCandelas
				: (RivalHeadlightDryDuskCandelas * DrySolarAtten);
			const float TargetRivalSpec = bWetRoad
				? (FocusHeadlightWetSpecularScale * 0.80f)
				: (FocusHeadlightDrySpecularScale * 0.80f * DrySolarAtten);
			const float TargetRivalVol = bInEnableVolumetricHeadlights ? 14.0f : 0.0f;
			if (!RSpot->IsVisible()) RSpot->SetVisibility(true, false);
			if (bool(RSpot->bAffectReflection) != bWetRoad) RSpot->SetAffectReflection(bWetRoad);
			if (!FMath::IsNearlyEqual(RSpot->SpecularScale, TargetRivalSpec, 1.e-3f)) RSpot->SetSpecularScale(TargetRivalSpec);
			if (!FMath::IsNearlyEqual(RSpot->Intensity, TargetRivalCd, 0.5f)) RSpot->SetIntensity(TargetRivalCd);
			if (!FMath::IsNearlyEqual(RSpot->VolumetricScatteringIntensity, TargetRivalVol, 0.1f)) RSpot->SetVolumetricScatteringIntensity(TargetRivalVol);
		}
	}
	else if (RivalHeadlightSpot && RivalHeadlightSpot->IsVisible())
	{
		RivalHeadlightSpot->SetIntensity(0.0f);
		RivalHeadlightSpot->SetVolumetricScatteringIntensity(0.0f);
		RivalHeadlightSpot->SetVisibility(false, false);
	}

	// 4b. Item 484 Q2 + Visuals 3.0 Wave 2: Physical horizontal URectLightComponent taillight reflection bar(s)
	//     active on both Wet roads AND Dry Dusk/Overcast braking (strictly 0 when unbraked/no rain strobe).
	const FTourRearTaillightRectSpec TailSpec = ResolveRearTaillightRectSpec(Vehicle().Model);
	float ResolvedBrake = InBrakeDrive;
	float ResolvedStrobe = InRainStrobeDrive;
	if (ResolvedBrake < 0.0f && ResolvedStrobe < 0.0f)
	{
		// Backward-compatible mapping for callers passing aggregate InRearRedBounceDrive only.
		ResolvedBrake = FMath::Clamp(InRearRedBounceDrive * 0.65f, 0.0f, 1.0f);
		ResolvedStrobe = 0.0f;
	}
	const float TargetRectCd = (!bSuppressed && bInAllowRearCrimsonBounce)
		? ComputeRearTaillightRectIntensityCandelas(
			ResolvedBrake, ResolvedStrobe, IsGT3(), bInIsFocusCar, TailSpec.bDualBars, bWetRoad)
		: 0.0f;
	if (TargetRectCd > RearRectActiveThresholdCd)
	{
		EnsureRearTaillightRectLights();
		const float VolDrive = FMath::Clamp(FMath::Max(ResolvedBrake, ResolvedStrobe * 0.45f), 0.0f, 1.0f);
		const float TargetVolInt = bInEnableVolumetricHeadlights
			? (RearRectVolumetricScatterPeak * VolDrive * (bInIsFocusCar ? 1.0f : RearRectRivalRoleScale))
			: 0.0f;
		// Subtle dry-dusk diffuse bounce (0.10) vs crisp wet specular ribbon (0.01) prevents dry-tarmac blackout.
		const float TargetDiffuseScale = bWetRoad ? TailSpec.DiffuseScale : 0.10f;
		for (URectLightComponent* Rect : { RearTaillightRectLightL.Get(), RearTaillightRectLightR.Get() })
		{
			if (!Rect) continue;
			if (!Rect->IsVisible())
			{
				Rect->SetVisibility(true, false);
			}
			if (!FMath::IsNearlyEqual(Rect->DiffuseScale, TargetDiffuseScale, 1.e-3f))
			{
				Rect->SetDiffuseScale(TargetDiffuseScale);
			}
			if (!FMath::IsNearlyEqual(Rect->Intensity, TargetRectCd, 0.08f))
			{
				Rect->SetIntensity(TargetRectCd);
			}
			if (!FMath::IsNearlyEqual(Rect->VolumetricScatteringIntensity, TargetVolInt, 0.08f))
			{
				Rect->SetVolumetricScatteringIntensity(TargetVolInt);
			}
		}
	}
	else
	{
		for (URectLightComponent* Rect : { RearTaillightRectLightL.Get(), RearTaillightRectLightR.Get() })
		{
			if (!Rect || !Rect->IsVisible()) continue;
			Rect->SetIntensity(0.0f);
			Rect->SetVolumetricScatteringIntensity(0.0f);
			Rect->SetVisibility(false, false);
		}
	}

	// 4c. Route B-v3: Dedicated additive wet-air radial halo quads on FIA rain light & rear tail bars
	//     (strictly gated on active rain outdoors; 0 cost & hidden when dry or Showroom).
	const bool bWantRainLightHalos = !bSuppressed && bWetRoad && (EffRainLight > 0.5f);
	if (bWantRainLightHalos)
	{
		EnsureRainLightWetHalos();
		if (RainLightHaloMesh)
		{
			if (!bRainLightHalosVisible)
			{
				RainLightHaloMesh->SetVisibility(true, false);
				bRainLightHalosVisible = true;
			}
			if (RainLightHaloMID)
			{
				const float SafeB = FMath::Clamp(ResolvedBrake, 0.0f, 1.0f);
				const float SafeS = FMath::Clamp(ResolvedStrobe, 0.0f, 1.0f);
				if (!FMath::IsNearlyEqual(AppliedRainHaloBrake, SafeB, 0.01f))
				{
					RainLightHaloMID->SetScalarParameterValue(TEXT("BrakeDrive"), SafeB);
					AppliedRainHaloBrake = SafeB;
				}
				if (!FMath::IsNearlyEqual(AppliedRainHaloStrobe, SafeS, 0.01f))
				{
					RainLightHaloMID->SetScalarParameterValue(TEXT("StrobeDrive"), SafeS);
					AppliedRainHaloStrobe = SafeS;
				}
			}
		}
	}
	else if (RainLightHaloMesh && bRainLightHalosVisible)
	{
		RainLightHaloMesh->SetVisibility(false, false);
		bRainLightHalosVisible = false;
	}

	// 5. Directional lens glare cards + subtle wet ground pools on non-focus rivals in rain (0 dynamic lights).
	// P1.2-B2: When UTourWeatherSubsystem batches all rival halos onto ATourRainVolumeActor::RivalHaloBatchMesh
	// (bInUseExternalBatchedHalos == true), skip per-car mesh creation/rendering (-6 translucent draw calls);
	// otherwise use per-car zero-RT UTourVfxQuadMeshComponent with HaloIntensityDirtyEps MID dirty-checking.
	const bool bWantRivalHalos = !bInIsFocusCar && !bSuppressed && (EffBoost > 1.25f);
	if (bWantRivalHalos && bInUseExternalBatchedHalos)
	{
		bExternalBatchedHalosActive = true;
		if (HeadlightHaloMesh && bHeadlightHalosVisible)
		{
			HeadlightHaloMesh->SetVisibility(false, false);
			bHeadlightHalosVisible = false;
		}
	}
	else if (bWantRivalHalos)
	{
		bExternalBatchedHalosActive = false;
		EnsureRivalHeadlightHalos();
		if (HeadlightHaloMesh)
		{
			if (!bHeadlightHalosVisible)
			{
				HeadlightHaloMesh->SetVisibility(true, false);
				bHeadlightHalosVisible = true;
			}
			if (HeadlightHaloMID)
			{
				const float HaloInt = bWetRoad
					? FMath::Lerp(0.32f, 0.72f, FMath::Clamp((EffBoost - 1.25f) / 1.35f, 0.0f, 1.0f))
					: FMath::Lerp(0.15f, 0.22f, FMath::Clamp((EffBoost - 1.25f) / 0.45f, 0.0f, 1.0f));
				if (!FMath::IsNearlyEqual(AppliedHaloIntensity, HaloInt, HaloIntensityDirtyEps))
				{
					HeadlightHaloMID->SetScalarParameterValue(TEXT("HaloIntensity"), HaloInt);
					AppliedHaloIntensity = HaloInt;
					++HaloMidParamWriteCount;
				}
			}
		}
	}
	else
	{
		bExternalBatchedHalosActive = false;
		if (HeadlightHaloMesh && bHeadlightHalosVisible)
		{
			HeadlightHaloMesh->SetVisibility(false, false);
			bHeadlightHalosVisible = false;
		}
	}
}

int32 ATourCarBody::GetActiveHeadlightSpotCount() const
{
	int32 Count = 0;
	if (HeadlightSpotL && HeadlightSpotL->IsVisible() && HeadlightSpotL->Intensity > 0.01f) ++Count;
	if (HeadlightSpotR && HeadlightSpotR->IsVisible() && HeadlightSpotR->Intensity > 0.01f) ++Count;
	if (RivalHeadlightSpot && RivalHeadlightSpot->IsVisible() && RivalHeadlightSpot->Intensity > 0.01f) ++Count;
	return Count;
}

bool ATourCarBody::IsRearCrimsonBounceActive() const
{
	return (RearTaillightRectLightL != nullptr && RearTaillightRectLightL->IsVisible() && RearTaillightRectLightL->Intensity > RearRectActiveThresholdCd)
		|| (RearTaillightRectLightR != nullptr && RearTaillightRectLightR->IsVisible() && RearTaillightRectLightR->Intensity > RearRectActiveThresholdCd);
}

int32 ATourCarBody::GetRearTaillightRectLightCount() const
{
	int32 Count = 0;
	if (RearTaillightRectLightL != nullptr) ++Count;
	if (RearTaillightRectLightR != nullptr) ++Count;
	return Count;
}

URectLightComponent* ATourCarBody::GetRearTaillightRectLight(int32 Index) const
{
	if (Index == 0) return RearTaillightRectLightL.Get();
	if (Index == 1) return RearTaillightRectLightR.Get();
	return nullptr;
}

float ATourCarBody::GetHeadlightVolumetricScatteringIntensity() const
{
	if (HeadlightSpotL && HeadlightSpotL->IsVisible()) return HeadlightSpotL->VolumetricScatteringIntensity;
	if (HeadlightSpotR && HeadlightSpotR->IsVisible()) return HeadlightSpotR->VolumetricScatteringIntensity;
	return 0.0f;
}

bool ATourCarBody::AreHeadlightHalosVisible() const
{
	return bExternalBatchedHalosActive || (HeadlightHaloMesh != nullptr && bHeadlightHalosVisible);
}

FVector ATourCarBody::GetHeadlightSpotRelativeLocation(int32 SideIndex) const
{
	const USpotLightComponent* Spot = (SideIndex == 0) ? HeadlightSpotL.Get() : HeadlightSpotR.Get();
	return Spot ? Spot->GetRelativeLocation() : FVector::ZeroVector;
}

float ATourCarBody::GetHeadlightSpotOuterConeAngleDeg() const
{
	const USpotLightComponent* Spot = HeadlightSpotL ? HeadlightSpotL.Get() : HeadlightSpotR.Get();
	return Spot ? Spot->OuterConeAngle : 0.0f;
}

bool ATourCarBody::DoesHeadlightSpotAffectReflection() const
{
	return (HeadlightSpotL && HeadlightSpotL->bAffectReflection)
		|| (HeadlightSpotR && HeadlightSpotR->bAffectReflection);
}

bool ATourCarBody::DoesHeadlightSpotUseInverseSquaredFalloff() const
{
	const USpotLightComponent* Spot = HeadlightSpotL ? HeadlightSpotL.Get() : HeadlightSpotR.Get();
	return Spot ? (Spot->bUseInverseSquaredFalloff != 0) : false;
}

void ATourCarBody::ApplyDetailTier(ERivalDetailTier NewTier)
{
	if (bShowroomHeroLOD || !bUsingStaticMeshes || DetailTier == NewTier)
	{
		return;
	}
	DetailTier = NewTier;
	const bool bFar = (NewTier == ERivalDetailTier::DistantFar);

	if (StaticShell && StaticShell->GetStaticMesh())
	{
		bool bProxyDirty = false;
		const int32 NumShellLODs = StaticShell->GetStaticMesh()->GetNumLODs();
		if (NumShellLODs > 1)
		{
			// ForcedLodModel is 1-based (2 = LOD1, 3 = LOD2, 4 = LOD3), keeping raster & HWRT BLAS aligned.
			const int32 TargetForcedLod = (NewTier == ERivalDetailTier::HeroClose)
				? FMath::Min(TrackShellHeroCloseForcedLodModel, NumShellLODs)
				: (NewTier == ERivalDetailTier::DistantMid
					? FMath::Min(TrackShellDistantMidForcedLodModel, NumShellLODs)
					: FMath::Min(TrackShellDistantFarForcedLodModel, NumShellLODs));
			if (StaticShell->ForcedLodModel != TargetForcedLod)
			{
				StaticShell->SetForcedLodModel(TargetForcedLod);
				bProxyDirty = true;
			}
			// Keep fallback shell shadow proxy locked to StaticShell LOD; dedicated 1-LOD watertight
			// shadow proxy (~12.5k tris) stays fixed on LOD0 with zero mid-race proxy rebuilds.
			if (bUsingTrackShadowProxies && !bUsingDedicatedShadowProxyMesh && StaticShellShadowProxy && StaticShellShadowProxy->ForcedLodModel != TargetForcedLod)
			{
				StaticShellShadowProxy->SetForcedLodModel(TargetForcedLod);
			}
		}
		bool bFlagsChanged = false;
		if (bool(StaticShell->bCastContactShadow) != !bFar)
		{
			StaticShell->bCastContactShadow = !bFar;
			bFlagsChanged = true;
		}
		RefreshGlassSlotMaterial();
		if (bFlagsChanged && !bProxyDirty)
		{
			StaticShell->MarkRenderStateDirty();
		}
	}

	for (int32 I = 0; I < 4; ++I)
	{
		if (StaticWheels[I] && StaticWheels[I]->GetStaticMesh())
		{
			bool bWheelDirty = false;
			const int32 NumWheelLODs = StaticWheels[I]->GetStaticMesh()->GetNumLODs();
			if (NumWheelLODs > 1)
			{
				const int32 WheelForcedLod = ResolveTrackWheelForcedLod(NewTier, bRivalWheelLod1Active, NumWheelLODs);
				if (StaticWheels[I]->ForcedLodModel != WheelForcedLod)
				{
					StaticWheels[I]->SetForcedLodModel(WheelForcedLod);
					bWheelDirty = true;
				}
			}
			bool bWheelFlagsChanged = false;
			if (bool(StaticWheels[I]->bCastContactShadow) != !bFar)
			{
				StaticWheels[I]->bCastContactShadow = !bFar;
				bWheelFlagsChanged = true;
			}
			if (bWheelFlagsChanged && !bWheelDirty)
			{
				StaticWheels[I]->MarkRenderStateDirty();
			}
		}
		if (bCalipersVisible && StaticCalipers[I] && StaticCalipers[I]->GetStaticMesh())
		{
			const int32 NumBrakeLODs = StaticCalipers[I]->GetStaticMesh()->GetNumLODs();
			if (NumBrakeLODs > 1)
			{
				const int32 BrakeForcedLod = (NewTier == ERivalDetailTier::HeroClose) ? 0 : NumBrakeLODs;
				if (StaticCalipers[I]->ForcedLodModel != BrakeForcedLod)
				{
					StaticCalipers[I]->SetForcedLodModel(BrakeForcedLod);
				}
			}
		}
		RefreshWheelBlurDiscVisibility(I);
	}
	if (!bFar && (bWheelPoseDeferredInDistantFar || bWheelMidDeferredInDistantFar))
	{
		FlushDeferredWheelVisualState();
	}
	if (WindshieldWiperMesh)
	{
		const bool bWantWiperVis = !bShowroomHeroLOD && Vehicle().WiperSpec.bHasWiper && (DetailTier == ERivalDetailTier::HeroClose);
		if (WindshieldWiperMesh->IsVisible() != bWantWiperVis)
		{
			WindshieldWiperMesh->SetVisibility(bWantWiperVis, false);
		}
	}
	if (OnboardCowlBaffleMesh)
	{
		const bool bWantBaffleVis = !bShowroomHeroLOD && (DetailTier == ERivalDetailTier::HeroClose);
		if (OnboardCowlBaffleMesh->IsVisible() != bWantBaffleVis)
		{
			OnboardCowlBaffleMesh->SetVisibility(bWantBaffleVis, false);
		}
	}
}

void ATourCarBody::ApplyWheelAndCaliperHygiene(bool bEnableWheelRT, bool bShowCalipers, bool bEnableRivalWheelLod1, bool bEnableWheelShadows)
{
	if (bShowroomHeroLOD || !bUsingStaticMeshes)
	{
		return;
	}
	if (bWheelRayTracingEnabled == bEnableWheelRT
		&& bCalipersVisible == bShowCalipers
		&& bRivalWheelLod1Active == bEnableRivalWheelLod1
		&& bWheelShadowsEnabled == bEnableWheelShadows)
	{
		return;
	}
	const bool bRestoringCalipers = (!bCalipersVisible && bShowCalipers);
	bWheelRayTracingEnabled = bEnableWheelRT;
	bCalipersVisible = bShowCalipers;
	bRivalWheelLod1Active = bEnableRivalWheelLod1;
	bWheelShadowsEnabled = bEnableWheelShadows;

	for (int32 I = 0; I < 4; ++I)
	{
		if (StaticWheels[I] && StaticWheels[I]->GetStaticMesh())
		{
			bool bWheelProxyDirty = false;
			const int32 NumWheelLODs = StaticWheels[I]->GetStaticMesh()->GetNumLODs();
			if (NumWheelLODs > 1)
			{
				const int32 WheelForcedLod = ResolveTrackWheelForcedLod(DetailTier, bRivalWheelLod1Active, NumWheelLODs);
				if (StaticWheels[I]->ForcedLodModel != WheelForcedLod)
				{
					StaticWheels[I]->SetForcedLodModel(WheelForcedLod);
					bWheelProxyDirty = true;
				}
			}
			bool bWheelStateChanged = false;
			if (bool(StaticWheels[I]->bVisibleInRayTracing) != bEnableWheelRT)
			{
				StaticWheels[I]->bVisibleInRayTracing = bEnableWheelRT;
				bWheelStateChanged = true;
			}
			if (bool(StaticWheels[I]->CastShadow) != bEnableWheelShadows)
			{
				StaticWheels[I]->CastShadow = bEnableWheelShadows;
				StaticWheels[I]->bCastDynamicShadow = bEnableWheelShadows;
				bWheelStateChanged = true;
			}
			if (bWheelStateChanged && !bWheelProxyDirty)
			{
				StaticWheels[I]->MarkRenderStateDirty();
			}
		}
		if (StaticCalipers[I] && StaticCalipers[I]->GetStaticMesh())
		{
			if (bRestoringCalipers && bHasCachedWheelPose[I])
			{
				// Sync restored caliper immediately to the latest hub/upright pose (zero stale-frame pop).
				StaticCalipers[I]->SetRelativeLocationAndRotation(CachedWheelHubPos[I], CachedCaliperRot[I]);
			}
			const bool bRayFlagChanged = (bool(StaticCalipers[I]->bVisibleInRayTracing) != bEnableWheelRT);
			if (bRayFlagChanged)
			{
				StaticCalipers[I]->bVisibleInRayTracing = bEnableWheelRT;
			}
			if (StaticCalipers[I]->IsVisible() != bShowCalipers)
			{
				StaticCalipers[I]->SetVisibility(bShowCalipers, false);
			}
			if (bRayFlagChanged)
			{
				StaticCalipers[I]->MarkRenderStateDirty();
			}
		}
	}
}

void ATourCarBody::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (bShowroomHeroLOD || !bUsingStaticMeshes)
	{
		return;
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}
	const APlayerController* PC = World->GetFirstPlayerController();
	if (!PC || !PC->PlayerCameraManager)
	{
		return;
	}
	const double DistCm = FVector::Dist(GetActorLocation(), PC->PlayerCameraManager->GetCameraLocation());
	const double EffectiveDistCm = ComputeFovScaledDistanceCm(DistCm, PC->PlayerCameraManager->GetFOVAngle());
	const ERivalDetailTier NextTier = ComputeDetailTier(EffectiveDistCm, DetailTier, bShowroomHeroLOD);
	// Keep shell & wheel HWRT TLAS culling strictly gated on raw world distance (zero TV telephoto TLAS bloat).
	// Evaluate bNextShellRT BEFORE ApplyDetailTier so RefreshGlassSlotMaterial sees the up-to-date
	// bShellRayTracingEnabled state and never pushes DistantGlassMaterial into an active HWRT TLAS.
	const bool bNextShellRT = ComputeShellRayTracingEnabled(DistCm, bShellRayTracingEnabled, bShowroomHeroLOD);
	const bool bShellRTChanged = (bNextShellRT != bShellRayTracingEnabled);
	const bool bTierChanged = (NextTier != DetailTier);
	if (bShellRTChanged)
	{
		bShellRayTracingEnabled = bNextShellRT;
		if (StaticShell && bool(StaticShell->bVisibleInRayTracing) != bShellRayTracingEnabled)
		{
			StaticShell->bVisibleInRayTracing = bShellRayTracingEnabled;
			if (!bTierChanged)
			{
				StaticShell->MarkRenderStateDirty();
			}
		}
	}
	if (bTierChanged)
	{
		ApplyDetailTier(NextTier);
	}
	else if (bShellRTChanged)
	{
		RefreshGlassSlotMaterial();
	}
	const bool bIsFocusCar = bLastReportedFocusCar
		|| (GetAttachParentActor() != nullptr && (GetAttachParentActor() == PC->GetPawn() || GetAttachParentActor() == PC->GetViewTarget()));
	const bool bNextWheelRT = ComputeWheelRayTracingEnabled(DistCm, bWheelRayTracingEnabled, bShowroomHeroLOD);
	const bool bNextCalipersVis = ComputeCaliperVisible(EffectiveDistCm, bCalipersVisible, bShowroomHeroLOD);
	const bool bNextWheelLod1 = ComputeRivalWheelLod1Active(EffectiveDistCm, bRivalWheelLod1Active, bShowroomHeroLOD || bIsFocusCar);
	const bool bNextWheelShadows = ComputeWheelShadowEnabled(EffectiveDistCm, bWheelShadowsEnabled, bShowroomHeroLOD || bIsFocusCar);
	if (bNextWheelRT != bWheelRayTracingEnabled
		|| bNextCalipersVis != bCalipersVisible
		|| bNextWheelLod1 != bRivalWheelLod1Active
		|| bNextWheelShadows != bWheelShadowsEnabled)
	{
		ApplyWheelAndCaliperHygiene(bNextWheelRT, bNextCalipersVis, bNextWheelLod1, bNextWheelShadows);
	}
	UpdateContactAOStrength(DistCm, DeltaSeconds);
	UpdateStintWear(DeltaSeconds);

#if WITH_DEV_AUTOMATION_TESTS
	if (!GIsEditor && GetAttachParentActor() == PC->GetPawn())
	{
		FString MirrorShotPath;
		if (FParse::Value(FCommandLine::Get(), TEXT("TourMirrorShot="), MirrorShotPath, false) && !MirrorShotPath.IsEmpty())
		{
			static int32 MirrorStage = 0;
			static double MirrorElapsed = 0.0;
			static TWeakObjectPtr<ACameraActor> MirrorCam;
			static TWeakObjectPtr<ATourCarBody> MirrorRival;
			MirrorElapsed += double(DeltaSeconds);

			if (StaticShell && StaticShell->GetStaticMesh())
			{
				// True measured left side-mirror glass centroid & outward geometric normal (shell-local cm).
				// Strictly obeys physical law of reflection R = I - 2(I.N)N with ZERO normal hacks.
				FVector MirrorLocal(36.5, -96.0, 48.8);
				FVector NormalLocal(-0.883, 0.469, 0.002);
				double InboardOffsetCm = 17.5;
				switch (Vehicle().Model)
				{
				case ETourVehicleId::HuracanGt3:
					MirrorLocal = FVector(84.6, -100.7, 28.1);
					NormalLocal = FVector(-0.948, 0.316, 0.043);
					InboardOffsetCm = 18.0;
					break;
				case ETourVehicleId::Porsche992Gt3R:
					MirrorLocal = FVector(56.4, -91.3, 34.8);
					NormalLocal = FVector(-0.937, 0.341, 0.070);
					InboardOffsetCm = 16.0;
					break;
				case ETourVehicleId::MercedesAmgGt3Evo:
					MirrorLocal = FVector(-8.6, -93.3, 41.7);
					NormalLocal = FVector(-0.895, 0.445, 0.007);
					InboardOffsetCm = 15.0;
					break;
				case ETourVehicleId::McLaren720SGt3:
					MirrorLocal = FVector(84.8, -97.1, 36.6);
					NormalLocal = FVector(-0.890, 0.415, -0.187);
					InboardOffsetCm = 20.0;
					break;
				case ETourVehicleId::BmwM4Gt3:
				default:
					break;
				}
				NormalLocal = NormalLocal.GetSafeNormal();

				// Desired rearward reflected ray clearing the rear fender on the left pursuing lane.
				const FVector RDesiredLocal = FVector(-0.994, -0.105, 0.015).GetSafeNormal();
				const FVector DCamLocal = (2.0 * FVector::DotProduct(RDesiredLocal, NormalLocal) * NormalLocal - RDesiredLocal).GetSafeNormal();
				const double CamDistCm = InboardOffsetCm / FMath::Max(0.25, FMath::Abs(DCamLocal.Y));
				const FVector CamLocal = MirrorLocal + DCamLocal * CamDistCm;

				const FTransform ShellXf = StaticShell->GetComponentTransform();
				const FVector MirrorWorld = ShellXf.TransformPosition(MirrorLocal);
				const FVector NormalWorld = ShellXf.TransformVectorNoScale(NormalLocal).GetSafeNormal();
				const FVector CamWorld = ShellXf.TransformPosition(CamLocal);
				const FVector IWorld = (MirrorWorld - CamWorld).GetSafeNormal();
				const FVector RWorld = (IWorld - 2.0 * FVector::DotProduct(IWorld, NormalWorld) * NormalWorld).GetSafeNormal();

				if (!MirrorCam.IsValid())
				{
					FActorSpawnParameters SP;
					SP.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
					ACameraActor* Cam = World->SpawnActor<ACameraActor>(CamWorld, (MirrorWorld - CamWorld).Rotation(), SP);
					if (Cam && Cam->GetCameraComponent())
					{
						Cam->GetCameraComponent()->SetFieldOfView(58.0f);
						Cam->GetCameraComponent()->bConstrainAspectRatio = false;
						if (const AActor* Pawn = PC->GetPawn())
						{
							if (const UCameraComponent* PawnCam = Pawn->FindComponentByClass<UCameraComponent>())
							{
								Cam->GetCameraComponent()->PostProcessBlendWeight = PawnCam->PostProcessBlendWeight;
								Cam->GetCameraComponent()->PostProcessSettings = PawnCam->PostProcessSettings;
							}
						}
						const_cast<APlayerController*>(PC)->SetViewTarget(Cam);
						MirrorCam = Cam;
					}
				}
				if (MirrorCam.IsValid())
				{
					MirrorCam->SetActorLocationAndRotation(CamWorld, (MirrorWorld - CamWorld).Rotation());
				}

				if (!MirrorRival.IsValid())
				{
					// Spawn a brightly painted Solarbeam Yellow GT3 rival right on the exact reflected ray
					// (~6.5 m nose-to-mirror behind on the left pursuing lane) using track LOD1 + HWRT BLAS.
					const FVector RivalTarget = MirrorWorld + RWorld * 840.0;
					const FVector RivalPos(RivalTarget.X, RivalTarget.Y, GetActorLocation().Z);
					const FRotator RivalRot = GetActorRotation();
					FActorSpawnParameters SP;
					SP.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
					if (ATourCarBody* Rival = World->SpawnActorDeferred<ATourCarBody>(
						ATourCarBody::StaticClass(), FTransform(RivalRot, RivalPos), nullptr, nullptr,
						ESpawnActorCollisionHandlingMethod::AlwaysSpawn))
					{
						const TourVehicleRegistry::FVehicleEntry* RivalSpec =
							TourVehicleRegistry::Find(TEXT("MercedesAmgGT3Evo"));
						Rival->SetRequestedVehicle(RivalSpec);
						Rival->SetShowroomHeroLOD(false);
						Rival->FinishSpawning(FTransform(RivalRot, RivalPos));
						// Apply vivid Solarbeam Yellow factory paint so the pursuing car pops unmistakably.
						if (RivalSpec)
						{
							for (const auto& P : RivalSpec->Paints)
							{
								if (FString(P.Id).Contains(TEXT("yellow")) || P.HueBucket == 3)
								{
									Rival->SetPaintVariant(P);
									break;
								}
							}
						}
						MirrorRival = Rival;
					}
				}

				if (MirrorStage == 0 && MirrorElapsed >= 2.2)
				{
					const FString FullPath = FPaths::IsRelative(MirrorShotPath)
						? (FPaths::ProjectDir() / MirrorShotPath)
						: MirrorShotPath;
					IFileManager::Get().MakeDirectory(*FPaths::GetPath(FullPath), true);
					FScreenshotRequest::RequestScreenshot(FullPath, false, false);
					UE_LOG(LogTemp, Display,
						TEXT("TOUR MIRROR SHOT %s car=%s cam=(%.1f,%.1f,%.1f) mirror=(%.1f,%.1f,%.1f) R=(%.3f,%.3f,%.3f)"),
						*FullPath, Vehicle().Id,
						CamLocal.X, CamLocal.Y, CamLocal.Z,
						MirrorLocal.X, MirrorLocal.Y, MirrorLocal.Z,
						RWorld.X, RWorld.Y, RWorld.Z);
					MirrorStage = 1;
					MirrorElapsed = 0.0;
				}
				else if (MirrorStage == 1 && MirrorElapsed >= 0.7)
				{
					FPlatformMisc::RequestExit(false);
				}
			}
		}
	}
#endif
}

void ATourCarBody::ComputeWheelAndCaliperRotation(int32 Index, float SteerDegrees, float SpinDegrees,
	float CamberDegrees, FQuat& OutWheelRot, FQuat& OutCaliperRot)
{
	// UE left-handed (+X fwd, +Y right, +Z up): positive Roll moves +Z toward +Y.
	// Negative camber leans the top of the wheel INBOARD toward Y=0:
	//   Left wheels  (Index 0,2 at -Y): inboard is +Y -> RollDeg = -CamberDeg (>0)
	//   Right wheels (Index 1,3 at +Y): inboard is -Y -> RollDeg = +CamberDeg (<0)
	const float SideSign = (Index % 2) ? 1.f : -1.f;
	const float SafeCamberDeg = FMath::IsFinite(CamberDegrees)
		? FMath::Clamp(CamberDegrees, -MaxWheelCamberClampDeg, MaxWheelCamberClampDeg)
		: 0.f;
	const float RollDeg = SideSign * SafeCamberDeg;
	const FQuat SteerQ = FRotator(0.f, SteerDegrees, 0.f).Quaternion();
	const FQuat CamberQ = FRotator(0.f, 0.f, RollDeg).Quaternion();
	const FQuat SpinQ = FRotator(-SpinDegrees, 0.f, 0.f).Quaternion();
	OutCaliperRot = SteerQ * CamberQ;
	OutWheelRot = OutCaliperRot * SpinQ;
}

void ATourCarBody::SetWheelPose(int32 Index, float SteerDegrees, float SpinDegrees, const FVector& Pos, float CamberDegrees)
{
	if (Index<0 || Index>=4) return;
	float ResolvedCamberDeg = CamberDegrees;
	if (!FMath::IsFinite(ResolvedCamberDeg) || FMath::Abs(ResolvedCamberDeg) > StaticCamberOverrideThresholdDeg)
	{
		const auto& Spec = Vehicle();
		ResolvedCamberDeg = float(Index < 2 ? Spec.StaticFrontCamberDeg : Spec.StaticRearCamberDeg);
	}
	FQuat WheelRot, CaliperRot;
	float EffectiveSpinDeg = SpinDegrees;
	const float CurrentOmega = (WheelSpinSpeedRad[Index] > 0.f) ? WheelSpinSpeedRad[Index] : 0.f;
	const bool bAllowAntiSmear = !bShowroomHeroLOD && (CurrentOmega > TourCameraOptics::WheelBlurSpinClampStartOmega);
	if (bAllowAntiSmear && bHasVisualSpinState[Index])
	{
		const float RawDeltaDeg = FMath::FindDeltaAngleDegrees(LastRawSpinDegrees[Index], SpinDegrees);
		VisualSpinDegrees[Index] += TourCameraOptics::ComputeAntiSmearWheelSpinStepDeg(RawDeltaDeg, CurrentOmega, true);
		EffectiveSpinDeg = VisualSpinDegrees[Index];
	}
	else
	{
		VisualSpinDegrees[Index] = SpinDegrees;
		bHasVisualSpinState[Index] = true;
	}
	LastRawSpinDegrees[Index] = SpinDegrees;

	ComputeWheelAndCaliperRotation(Index, SteerDegrees, EffectiveSpinDeg, ResolvedCamberDeg, WheelRot, CaliperRot);
	CachedWheelHubPos[Index] = Pos;
	CachedWheelRot[Index] = WheelRot;
	CachedCaliperRot[Index] = CaliperRot;
	bHasCachedWheelPose[Index] = true;
	if (bUsingStaticMeshes)
	{
		if (ShouldSkipDistantWheelPoseWrite(DetailTier, bLastReportedFocusCar, bShowroomHeroLOD))
		{
			bWheelPoseDeferredInDistantFar = true;
			++SkippedDistantWheelPoseWrites;
		}
		else
		{
			StaticWheels[Index]->SetRelativeLocationAndRotation(Pos, WheelRot);
		}
		if (bCalipersVisible)
		{
			StaticCalipers[Index]->SetRelativeLocationAndRotation(Pos, CaliperRot);
		}
		else
		{
			// P1.0-A: Skip redundant component transform writes on hidden (>30 m) brake calipers.
			++SkippedHiddenCaliperPoseWrites;
		}
		if (WheelBlurDiscs[Index] && WheelBlurDiscs[Index]->IsVisible())
		{
			UpdateWheelBlurDiscTransform(Index, Pos, CaliperRot);
		}
	}
	else
	{
		Wheels[Index]->SetRelativeLocationAndRotation(Pos, WheelRot);
		Calipers[Index]->SetRelativeLocationAndRotation(Pos, CaliperRot);
	}
}

void ATourCarBody::SetBrakeLights(bool bActive)
{
	if (bBraking==bActive && BrakeIntensity>=0.f) return;
	bBraking = bActive;
	SetBrakeIntensity(bActive ? 1.f : 0.f);
}

void ATourCarBody::UpdateExhaustBackfire(
	const TourExhaustBackfire::FTourExhaustBackfireTelemetry& Telemetry,
	float DeltaSeconds,
	float DistanceToCameraCm,
	const FVector* CameraLocalPosCm)
{
	if (ExhaustBackfire)
	{
		ExhaustBackfire->UpdateTelemetry(Telemetry, DeltaSeconds, DistanceToCameraCm, CameraLocalPosCm);
	}
}

void ATourCarBody::ResetExhaustBackfire()
{
	if (ExhaustBackfire)
	{
		ExhaustBackfire->ResetBackfire();
	}
}

void ATourCarBody::SetBrakeIntensity(float Intensity)
{
	const float Clamped = FMath::Clamp(Intensity, 0.f, 1.f);
	if (FMath::IsNearlyEqual(BrakeIntensity, Clamped, 1.e-3f)) return;
	BrakeIntensity = Clamped;
	bBraking = Clamped > 0.04f;
	const auto& Spec = Vehicle();
	const bool bSplitPackage = Spec.bUsesSplitStaticPackage;
	if (TailBrakeLights)
	{
		if (bSplitPackage)
		{
			TailBrakeLights->SetScalarParameterValue(Spec.BrakeLightEmissiveParam,
				FMath::Lerp(Spec.BrakeLightIdleEmissive, Spec.BrakeLightPeakEmissive, Clamped));
		}
		else
		{
			// Dark smoked-ruby housing when Brake=0; transitions swiftly to ACES-safe crimson
			// once braking begins so the 3rd brake light and inner chambers never look lit at idle
			// and never blow out to orange-peach under full braking.
			const float ColorBlend = FMath::Clamp(Clamped * 4.0f, 0.f, 1.f);
			const FLinearColor BrakeColor = FMath::Lerp(Su7TailBrakeUnlitColor, Su7TailBrakeLitColor, ColorBlend);
			TailBrakeLights->SetVectorParameterValue(TEXT("Color"), BrakeColor);
			TailBrakeLights->SetScalarParameterValue(TEXT("Glow"),
				FMath::Lerp(TourVehicleRegistry::Su7TailBrakeIdleGlow, TourVehicleRegistry::Su7TailBrakePeakGlow, Clamped));
		}
	}
	if (TailLights && !bSplitPackage)
	{
		TailLights->SetScalarParameterValue(TEXT("Glow"),
			FMath::Lerp(TourVehicleRegistry::Su7TailLightIdleGlow, TourVehicleRegistry::Su7TailLightPeakGlow, Clamped));
	}
	if (TailLensMaterial && !bSplitPackage)
	{
		// Passive lower-bumper reflectors (Sable Sec 9): strictly 0.0 self-glow on idle & brake.
		TailLensMaterial->SetScalarParameterValue(TEXT("Glow"), TourVehicleRegistry::Su7TailLensReflectorGlow);
	}
}

bool ATourCarBody::ComputeWheelBlurDiscVisible(float BlurAlpha, ERivalDetailTier Tier, bool bShowroomHero)
{
	return !bShowroomHero
		&& FMath::IsFinite(BlurAlpha)
		&& (BlurAlpha > WheelBlurDiscMinVisibleAlpha)
		&& (Tier == ERivalDetailTier::HeroClose);
}

bool ATourCarBody::ShouldSkipDistantWheelPoseWrite(ERivalDetailTier Tier, bool bIsFocusCar, bool bShowroomHero)
{
	return !bShowroomHero && !bIsFocusCar && (Tier == ERivalDetailTier::DistantFar);
}

bool ATourCarBody::ShouldSkipDistantWheelMidWrite(ERivalDetailTier Tier, bool bIsFocusCar, bool bShowroomHero)
{
	return !bShowroomHero && !bIsFocusCar && (Tier == ERivalDetailTier::DistantFar);
}

void ATourCarBody::SyncWheelBlurDiscMidParams(int32 Corner)
{
	if (Corner < 0 || Corner >= 4 || !WheelBlurDiscMIDs[Corner]) return;
	const float AbsRad = FMath::Max(0.f, WheelSpinSpeedRad[Corner]);
	const float Norm = FMath::Clamp(AbsRad / TourCameraOptics::WheelBlurFullMotionNormRadS, 0.f, 1.f);
	const float Blur = bShowroomHeroLOD ? 0.f : WheelBlurAlpha[Corner];
	const float DiscNorm = FMath::Max(0.f, BrakeDiscTempNorm[Corner]);
	WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("BlurAlpha"), Blur);
	WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("SpinSpeed"), Norm);
	WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("BrakeDiscTempNorm"), DiscNorm);
	WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("BrakeDust01"), BrakeDust01);
}

void ATourCarBody::FlushDeferredWheelVisualState()
{
	if (bWheelPoseDeferredInDistantFar && bUsingStaticMeshes)
	{
		for (int32 Corner = 0; Corner < 4; ++Corner)
		{
			if (bHasCachedWheelPose[Corner] && StaticWheels[Corner])
			{
				StaticWheels[Corner]->SetRelativeLocationAndRotation(CachedWheelHubPos[Corner], CachedWheelRot[Corner]);
			}
		}
		bWheelPoseDeferredInDistantFar = false;
	}
	if (bWheelMidDeferredInDistantFar)
	{
		const int32 Count = FMath::Min(WheelSpinMaterials.Num(), WheelSpinMaterialCorners.Num());
		for (int32 Idx = 0; Idx < Count; ++Idx)
		{
			const int32 Corner = WheelSpinMaterialCorners[Idx];
			if (Corner >= 0 && Corner < 4 && WheelSpinMaterials[Idx])
			{
				const float AbsRad = FMath::Max(0.f, WheelSpinSpeedRad[Corner]);
				const float Norm = FMath::Clamp(AbsRad / TourCameraOptics::WheelBlurFullMotionNormRadS, 0.f, 1.f);
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("SpinSpeed"), Norm);
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("BlurAlpha"), WheelBlurAlpha[Corner]);
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("BrakeDiscTempNorm"), FMath::Max(0.f, BrakeDiscTempNorm[Corner]));
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("BrakeDust01"), BrakeDust01);
			}
		}
		bWheelMidDeferredInDistantFar = false;
	}
}

void ATourCarBody::UpdateWheelBlurDiscTransform(int32 Corner, const FVector& HubPos, const FQuat& CaliperRot)
{
	if (Corner < 0 || Corner >= 4) return;
	UStaticMeshComponent* Disc = WheelBlurDiscs[Corner].Get();
	if (!Disc) return;
	const bool bLeftWheel = ((Corner % 2) == 0);
	const FVector OutboardOffset = CaliperRot.RotateVector(FVector(0.0, double(WheelBlurDiscOutboardYCm[Corner]), 0.0));
	const FVector LocalPos = HubPos - StaticShellLiftOffsetCm + OutboardOffset;
	// Canonical SM_WheelRadialBlurDisc faces +Y (Right side); rotate +180 deg Z on Left wheels
	// so scale remains strictly positive while flipping outward normal to -Y and dish inward toward hub.
	static const FQuat LeftSideFlipQ = FQuat(FVector::UpVector, UE_PI);
	const FQuat LocalRot = bLeftWheel ? (CaliperRot * LeftSideFlipQ) : CaliperRot;
	Disc->SetRelativeLocationAndRotation(LocalPos, LocalRot);
}

void ATourCarBody::RefreshWheelBlurDiscVisibility(int32 Corner)
{
	if (Corner < 0 || Corner >= 4) return;
	UStaticMeshComponent* Disc = WheelBlurDiscs[Corner].Get();
	if (!Disc) return;
	const bool bShowDisc = ComputeWheelBlurDiscVisible(WheelBlurAlpha[Corner], DetailTier, bShowroomHeroLOD)
		&& (Disc->GetStaticMesh() != nullptr);
	if (Disc->IsVisible() != bShowDisc)
	{
		Disc->SetVisibility(bShowDisc, false);
		if (bShowDisc)
		{
			if (bHasCachedWheelPose[Corner])
			{
				UpdateWheelBlurDiscTransform(Corner, CachedWheelHubPos[Corner], CachedCaliperRot[Corner]);
			}
			SyncWheelBlurDiscMidParams(Corner);
		}
	}
}

void ATourCarBody::ComputeWiperSweepState(
	float RainIntensity,
	float GlobalWetness,
	float WeatherTimeS,
	float PhaseOffsetS,
	bool bShowroomOrStability,
	const TourVehicleRegistry::FTourWiperSpec& Spec,
	float& OutAngleDeg,
	float& OutActive01)
{
	OutAngleDeg = Spec.ParkAngleDeg;
	OutActive01 = 0.0f;
	if (!Spec.bHasWiper || bShowroomOrStability)
	{
		return;
	}
	const float SafeRain = FMath::IsFinite(RainIntensity) ? FMath::Clamp(RainIntensity, 0.0f, 1.0f) : 0.0f;
	const float SafeWet = FMath::IsFinite(GlobalWetness) ? FMath::Clamp(GlobalWetness, 0.0f, 1.0f) : 0.0f;
	const float RainDrive = FMath::Max(SafeRain, SafeWet * 0.55f);
	if (SafeRain <= 0.02f && SafeWet <= 0.08f)
	{
		return;
	}

	OutActive01 = FMath::SmoothStep(0.02f, 0.22f, RainDrive);
	const float SafeTime = FMath::IsFinite(WeatherTimeS) ? WeatherTimeS : 0.0f;
	const float SafePhase = FMath::IsFinite(PhaseOffsetS) ? PhaseOffsetS : 0.0f;
	// Authentic FIA GT3 wiper sweep cadence: ~0.75 Hz in LightRain -> ~1.35 Hz in HeavyRain.
	const float CyclesPerSec = FMath::Lerp(0.75f, 1.35f, SafeRain);
	const float SweepWave = 0.5f - 0.5f * FMath::Cos(2.0f * UE_PI * (SafeTime * CyclesPerSec + SafePhase));
	const float SweptAngle = FMath::Lerp(Spec.SweepMinDeg, Spec.SweepMaxDeg, SweepWave);
	OutAngleDeg = FMath::Lerp(Spec.ParkAngleDeg, SweptAngle, OutActive01);
}

void ATourCarBody::InitializeWindshieldWiper()
{
	const TourVehicleRegistry::FTourWiperSpec& Spec = Vehicle().WiperSpec;
	// Contender A P0-5: Skip spawning a duplicate procedural blade on vehicles whose SM_*_Shell already
	// contains a baked static wiper (Huracan GT3), eliminating the double-wiper artifact while keeping
	// dynamic glass cleared-arc wetness active inside UpdateWindshieldWiper!
	if (!Spec.bHasWiper || Spec.bHasBakedStaticWiper || bShowroomHeroLOD || !bUsingStaticMeshes || !StaticShell)
	{
		return;
	}
	if (WindshieldWiperMesh)
	{
		return;
	}

	WindshieldWiperMesh = NewObject<UProceduralMeshComponent>(this, TEXT("WindshieldWiper"));
	WindshieldWiperMesh->SetupAttachment(StaticShell);
	WindshieldWiperMesh->SetRelativeLocation(Spec.PivotLocalCm - StaticShellLiftOffsetCm);
	WindshieldWiperMesh->SetMobility(EComponentMobility::Movable);
	WindshieldWiperMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	WindshieldWiperMesh->SetGenerateOverlapEvents(false);
	WindshieldWiperMesh->SetCastShadow(false);
	WindshieldWiperMesh->bCastContactShadow = false;
	WindshieldWiperMesh->bAffectDistanceFieldLighting = false;
	WindshieldWiperMesh->bAffectDynamicIndirectLighting = false;
	WindshieldWiperMesh->bVisibleInRayTracing = false;
	WindshieldWiperMesh->bUseAsOccluder = false;
	WindshieldWiperMesh->bUseAttachParentBound = true;
	WindshieldWiperMesh->SetCullDistance(4500.0f);
	WindshieldWiperMesh->SetReceivesDecals(false);

	// Contender A P1-3: Slim, tapered, multi-segment curved FIA GT3 aero mono-wiper blade
	// conforming closely to windscreen curvature (eliminates thick motion-blurred grey block in Onboard!).
	// Local frame: +X = outward glass normal, +Y = sweep tangent, +Z = along blade length from pivot (0..Len).
	TArray<FVector> Verts;
	TArray<int32> Tris;
	TArray<FVector> Norms;
	TArray<FVector2D> UVs;
	TArray<FLinearColor> Colors;
	auto AddQuadPrism = [&](const FVector& A0, const FVector& A1, const FVector& B0, const FVector& B1, float HalfThickY, const FLinearColor& Col)
	{
		const FVector P[8] = {
			A0 + FVector(0, -HalfThickY, 0), A1 + FVector(0, -HalfThickY, 0), A1 + FVector(0, HalfThickY, 0), A0 + FVector(0, HalfThickY, 0),
			B0 + FVector(0, -HalfThickY, 0), B1 + FVector(0, -HalfThickY, 0), B1 + FVector(0, HalfThickY, 0), B0 + FVector(0, HalfThickY, 0)
		};
		const int32 Faces[6][4] = {
			{1, 2, 6, 5}, {0, 4, 7, 3}, {2, 3, 7, 6}, {0, 1, 5, 4}, {4, 5, 6, 7}, {0, 3, 2, 1}
		};
		const FVector FaceN[6] = {
			{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}
		};
		for (int32 F = 0; F < 6; ++F)
		{
			const int32 Base = Verts.Num();
			for (int32 K = 0; K < 4; ++K)
			{
				Verts.Add(P[Faces[F][K]]);
				Norms.Add(FaceN[F]);
				UVs.Add(FVector2D(K == 1 || K == 2 ? 1.f : 0.f, K >= 2 ? 1.f : 0.f));
				Colors.Add(Col);
			}
			Tris.Append({ Base + 0, Base + 1, Base + 2, Base + 0, Base + 2, Base + 3 });
		}
	};

	const float Len = FMath::Max(36.0f, Spec.BladeLengthCm);
	const float Start = FMath::Clamp(Spec.BladeStartCm, 4.0f, Len * 0.45f);
	const FLinearColor CarbonCol(0.018f, 0.019f, 0.022f, 1.0f);
	const FLinearColor RubberCol(0.012f, 0.012f, 0.014f, 1.0f);

	// Low-profile pivot hub cap
	AddQuadPrism(FVector(-0.3, 0, -1.2), FVector(1.5, 0, -1.2), FVector(-0.3, 0, 1.8), FVector(1.4, 0, 1.8), 1.15f, CarbonCol);
	// Slim tapered carbon pantograph arm hugging glass (+X = 0.6..1.3 cm)
	AddQuadPrism(FVector(0.5, 0, 1.2), FVector(1.3, 0, 1.2), FVector(0.45, 0, Len * 0.56f), FVector(1.05, 0, Len * 0.56f), 0.48f, CarbonCol);

	// 5-segment curved aero wiper blade + thin rubber squeegee lip conforming gently along parabolic glass curve
	constexpr int32 BladeSegs = 5;
	for (int32 S = 0; S < BladeSegs; ++S)
	{
		const float T0 = float(S) / float(BladeSegs);
		const float T1 = float(S + 1) / float(BladeSegs);
		const float Z0 = FMath::Lerp(Start, Len, T0);
		const float Z1 = FMath::Lerp(Start, Len, T1);
		// Gentle inward glass-hugging curvature (-1.4 cm max bow at tip)
		const float Curve0 = -1.35f * T0 * T0;
		const float Curve1 = -1.35f * T1 * T1;
		const float HalfW = FMath::Lerp(0.52f, 0.34f, 0.5f * (T0 + T1));
		// Thin squeegee + low aero spine (total depth ~1.1 cm vs legacy 2.1 cm slab)
		AddQuadPrism(
			FVector(-0.45f + Curve0, 0.f, Z0), FVector(0.68f + Curve0, 0.f, Z0),
			FVector(-0.45f + Curve1, 0.f, Z1), FVector(0.62f + Curve1, 0.f, Z1),
			HalfW, RubberCol);
	}

	WindshieldWiperMesh->CreateMeshSection_LinearColor(0, Verts, Tris, Norms, UVs, Colors, {}, false);
	if (UMaterialInterface* DarkMat = ResolveOpaqueShadowOnlyMaterial())
	{
		WindshieldWiperMID = UMaterialInstanceDynamic::Create(DarkMat, this);
		if (WindshieldWiperMID)
		{
			WindshieldWiperMID->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(0.014f, 0.015f, 0.018f, 1.0f));
			WindshieldWiperMID->SetScalarParameterValue(TEXT("Roughness"), 0.62f);
			WindshieldWiperMID->SetScalarParameterValue(TEXT("Metallic"), 0.08f);
			WindshieldWiperMesh->SetMaterial(0, WindshieldWiperMID);
		}
		else
		{
			WindshieldWiperMesh->SetMaterial(0, DarkMat);
		}
	}

	const FVector N = Spec.GlassNormalLocal.GetSafeNormal();
	const FVector Up0 = (Spec.GlassUpLocal - N * FVector::DotProduct(Spec.GlassUpLocal, N)).GetSafeNormal();
	const FVector Right0 = FVector::CrossProduct(Up0, N).GetSafeNormal();
	const float ParkRad = FMath::DegreesToRadians(Spec.ParkAngleDeg);
	const FVector BladeUp = (Up0 * FMath::Cos(ParkRad) + Right0 * FMath::Sin(ParkRad)).GetSafeNormal();
	const FVector BladeRight = FVector::CrossProduct(BladeUp, N).GetSafeNormal();
	const FMatrix Basis(N, BladeRight, BladeUp, FVector::ZeroVector);
	WindshieldWiperMesh->SetRelativeRotation(Basis.ToQuat());
	WindshieldWiperMesh->SetVisibility(DetailTier == ERivalDetailTier::HeroClose, false);
	if (GetWorld())
	{
		WindshieldWiperMesh->RegisterComponent();
	}
	AppliedWiperAngleDeg = Spec.ParkAngleDeg;
	AppliedWiperActive01 = 0.0f;
	bWiperGlassStaticParamsPushed = false;
}

void ATourCarBody::InitializeOnboardCowlBaffle()
{
	// Contender A P1-3: Lightweight 4-tri opaque matte-black firewall/cowl light-baffle plate
	// mounted strictly inside the lower dash cowl behind the windscreen base to seal the
	// firewall light-leak gaps visible in GT3 Onboard view (e.g. BMW M4 cowl corners).
	// Zero collision, zero shadows, zero HWRT BLAS, zero RT Pool cost.
	const TourVehicleRegistry::FTourWiperSpec& Spec = Vehicle().WiperSpec;
	if (!Spec.bHasWiper || bShowroomHeroLOD || !bUsingStaticMeshes || !StaticShell || OnboardCowlBaffleMesh)
	{
		return;
	}

	OnboardCowlBaffleMesh = NewObject<UProceduralMeshComponent>(this, TEXT("OnboardCowlBaffle"));
	OnboardCowlBaffleMesh->SetupAttachment(StaticShell);
	const FVector BaffleAnchor = Spec.PivotLocalCm - StaticShellLiftOffsetCm;
	OnboardCowlBaffleMesh->SetRelativeLocation(BaffleAnchor);
	OnboardCowlBaffleMesh->SetMobility(EComponentMobility::Movable);
	OnboardCowlBaffleMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	OnboardCowlBaffleMesh->SetGenerateOverlapEvents(false);
	OnboardCowlBaffleMesh->SetCastShadow(false);
	OnboardCowlBaffleMesh->bCastContactShadow = false;
	OnboardCowlBaffleMesh->bAffectDistanceFieldLighting = false;
	OnboardCowlBaffleMesh->bAffectDynamicIndirectLighting = false;
	OnboardCowlBaffleMesh->bVisibleInRayTracing = false;
	OnboardCowlBaffleMesh->bUseAsOccluder = false;
	OnboardCowlBaffleMesh->bUseAttachParentBound = true;
	OnboardCowlBaffleMesh->SetCullDistance(2500.0f);
	OnboardCowlBaffleMesh->SetReceivesDecals(false);

	// L-shaped matte charcoal interior cowl shelf + wide firewall curtain sealing ALL left/right cowl seams
	const TArray<FVector> Verts = {
		// Horizontal inner cowl shelf just below glass base lip (X in [-44..+8], Y in [-105..+105], Z = -1.2)
		FVector(-44.0, -105.0, -1.2), FVector(8.0, -105.0, -1.2), FVector(8.0,  105.0, -1.2), FVector(-44.0, 105.0, -1.2),
		// Vertical firewall curtain closing the lower cowl gap (X = +6.0, Y in [-105..+105], Z in [-32..-1.2])
		FVector(6.0, -105.0, -32.0), FVector(6.0, 105.0, -32.0), FVector(6.0, 105.0, -1.2), FVector(6.0, -105.0, -1.2),
	};
	const TArray<int32> Tris = {
		0, 2, 1, 0, 3, 2,
		4, 5, 6, 4, 6, 7,
		// Back faces for watertight cabin viewing
		0, 1, 2, 0, 2, 3,
		4, 6, 5, 4, 7, 6,
	};
	const TArray<FVector> Norms = {
		FVector::UpVector, FVector::UpVector, FVector::UpVector, FVector::UpVector,
		FVector(-1, 0, 0), FVector(-1, 0, 0), FVector(-1, 0, 0), FVector(-1, 0, 0),
	};
	const TArray<FVector2D> UVs = {
		{0,0}, {1,0}, {1,1}, {0,1}, {0,0}, {1,0}, {1,1}, {0,1}
	};
	const FLinearColor DarkCowl(0.010f, 0.011f, 0.013f, 1.0f);
	const TArray<FLinearColor> Colors = { DarkCowl, DarkCowl, DarkCowl, DarkCowl, DarkCowl, DarkCowl, DarkCowl, DarkCowl };

	OnboardCowlBaffleMesh->CreateMeshSection_LinearColor(0, Verts, Tris, Norms, UVs, Colors, {}, false);
	if (UMaterialInterface* DarkMat = ResolveOpaqueShadowOnlyMaterial())
	{
		if (UMaterialInstanceDynamic* BaffleMID = UMaterialInstanceDynamic::Create(DarkMat, this))
		{
			BaffleMID->SetVectorParameterValue(TEXT("BaseColor"), DarkCowl);
			BaffleMID->SetScalarParameterValue(TEXT("Roughness"), 0.90f);
			BaffleMID->SetScalarParameterValue(TEXT("Metallic"), 0.0f);
			OnboardCowlBaffleMesh->SetMaterial(0, BaffleMID);
		}
		else
		{
			OnboardCowlBaffleMesh->SetMaterial(0, DarkMat);
		}
	}
	OnboardCowlBaffleMesh->SetVisibility(DetailTier == ERivalDetailTier::HeroClose, false);
	if (GetWorld())
	{
		OnboardCowlBaffleMesh->RegisterComponent();
	}
}

void ATourCarBody::UpdateWindshieldWiper(
	float RainIntensity,
	float GlobalWetness,
	float WeatherTimeS,
	int32 CarIndex,
	bool bShowroomOrStability)
{
	const TourVehicleRegistry::FTourWiperSpec& Spec = Vehicle().WiperSpec;
	if (!Spec.bHasWiper)
	{
		return;
	}

	const float PhaseOffsetS = static_cast<float>(FMath::Abs(CarIndex) % 8) * 0.17f;
	float TargetAngleDeg = Spec.ParkAngleDeg;
	float TargetActive01 = 0.0f;
	ComputeWiperSweepState(
		RainIntensity, GlobalWetness, WeatherTimeS, PhaseOffsetS,
		bShowroomOrStability || bShowroomHeroLOD, Spec, TargetAngleDeg, TargetActive01);

	const bool bAngleChanged = !FMath::IsNearlyEqual(AppliedWiperAngleDeg, TargetAngleDeg, 0.05f);
	const bool bActiveChanged = !FMath::IsNearlyEqual(AppliedWiperActive01, TargetActive01, 0.005f);
	if (!bAngleChanged && !bActiveChanged)
	{
		return;
	}

	AppliedWiperAngleDeg = TargetAngleDeg;
	AppliedWiperActive01 = TargetActive01;

	const FVector N = Spec.GlassNormalLocal.GetSafeNormal();
	const FVector Up0 = (Spec.GlassUpLocal - N * FVector::DotProduct(Spec.GlassUpLocal, N)).GetSafeNormal();
	const FVector Right0 = FVector::CrossProduct(Up0, N).GetSafeNormal();
	const float Rad = FMath::DegreesToRadians(TargetAngleDeg);

	if (WindshieldWiperMesh)
	{
		const FVector BladeUp = (Up0 * FMath::Cos(Rad) + Right0 * FMath::Sin(Rad)).GetSafeNormal();
		const FVector BladeRight = FVector::CrossProduct(BladeUp, N).GetSafeNormal();
		const FMatrix Basis(N, BladeRight, BladeUp, FVector::ZeroVector);
		WindshieldWiperMesh->SetRelativeRotation(Basis.ToQuat());
	}

	if (TargetActive01 > 0.005f || CloseGlassMID)
	{
		if (Vehicle().bUsesSplitStaticPackage && StaticShell && GlassSlotIndex != INDEX_NONE && !CloseGlassMID && CloseGlassMaterial)
		{
			CloseGlassMID = UMaterialInstanceDynamic::Create(CloseGlassMaterial, this);
			if (CloseGlassMID)
			{
				CloseGlassMaterial = CloseGlassMID;
				RefreshGlassSlotMaterial();
			}
		}
		if (CloseGlassMID)
		{
			if (!bWiperGlassStaticParamsPushed)
			{
				const FVector ShellPivot = Spec.PivotLocalCm - StaticShellLiftOffsetCm;
				CloseGlassMID->SetVectorParameterValue(TEXT("WiperPivotAndRadius"),
					FLinearColor(float(ShellPivot.X), float(ShellPivot.Y), float(ShellPivot.Z), Spec.ClearedArcOuterCm));
				CloseGlassMID->SetVectorParameterValue(TEXT("WiperFrameAndArc"),
					FLinearColor(float(N.X), float(N.Y), float(N.Z), Spec.ClearedArcInnerCm));
				bWiperGlassStaticParamsPushed = true;
			}
			CloseGlassMID->SetVectorParameterValue(TEXT("WiperUpAndState"),
				FLinearColor(float(Up0.X), float(Up0.Y), float(Up0.Z), Rad));
			CloseGlassMID->SetScalarParameterValue(TEXT("WiperActive"), TargetActive01);
		}
	}
}

void ATourCarBody::InitializeWheelBlurDiscs()
{
	// Visuals 3.0 Wave 3 + Perf 2.3 Wave 2.3A (Pillar 2.3-A2):
	// Bind all 4 corners to one shared 72-tri UStaticMesh (SM_WheelRadialBlurDisc) scaled to each
	// car's exact FTourWheelLayout radius & track offset (0 per-car dynamic ProcMesh buffers).
	UStaticMesh* SharedBlurMesh = LoadObject<UStaticMesh>(nullptr, WheelRadialBlurDiscMeshPath);
	UMaterialInterface* BlurMat = LoadObject<UMaterialInterface>(nullptr, TourCameraOptics::WheelRadialBlurMatPath);
	const FTourWheelLayout& WheelLayout = Layout();

	for (int32 Corner = 0; Corner < 4; ++Corner)
	{
		UStaticMeshComponent* Disc = WheelBlurDiscs[Corner].Get();
		if (!Disc) continue;
		Disc->SetVisibility(false, false);

		const float SideSign = (Corner % 2) ? 1.0f : -1.0f;
		const float WheelR = float(WheelLayout.RadiusFor(Corner));
		const float WheelW = float(WheelLayout.TireWidthForCorner(Corner) * MetersToCentimeters);
		const float OuterR = FMath::Max(WheelBlurDiscMinOuterRadiusCm, WheelR * WheelBlurDiscOuterRadiusRatio);
		const float ScaleXZ = OuterR / WheelBlurDiscBaseRadiusCm;
		WheelBlurDiscOutboardYCm[Corner] = SideSign * (WheelW * WheelBlurDiscOutboardWidthRatio);

		if (SharedBlurMesh)
		{
			Disc->SetStaticMesh(SharedBlurMesh);
			Disc->SetRelativeScale3D(FVector(double(ScaleXZ), 1.0, double(ScaleXZ)));
		}
		UpdateWheelBlurDiscTransform(Corner, WheelLayout.Hub(Corner), FQuat::Identity);

		if (BlurMat)
		{
			UMaterialInstanceDynamic* MID = UMaterialInstanceDynamic::Create(BlurMat, this);
			if (MID)
			{
				const TourCameraOptics::FWheelBlurProfile BlurProfile =
					TourCameraOptics::ResolveWheelBlurProfile(Vehicle().Model);
				MID->SetScalarParameterValue(TEXT("BlurAlpha"), 0.0f);
				MID->SetScalarParameterValue(TEXT("SpinSpeed"), 0.0f);
				MID->SetScalarParameterValue(TEXT("BrakeDiscTempNorm"), 0.0f);
				MID->SetScalarParameterValue(TEXT("BrakeDust01"), 0.0f);
				MID->SetVectorParameterValue(TEXT("RimTint"), BlurProfile.RimTint);
				MID->SetScalarParameterValue(TEXT("SpokeCount"), BlurProfile.SpokeCount);
				MID->SetScalarParameterValue(TEXT("RimLipHighlight"), BlurProfile.RimLipHighlight);
				MID->SetScalarParameterValue(TEXT("SpokeDensity"), BlurProfile.SpokeDensity);
				Disc->SetMaterial(0, MID);
				WheelBlurDiscMIDs[Corner] = MID;
			}
		}
	}
}

void ATourCarBody::SetWheelSpinSpeed(int32 Corner, float RadiansPerSecond)
{
	if (Corner < 0 || Corner >= 4) return;
	const float AbsRad = FMath::IsFinite(RadiansPerSecond) ? FMath::Abs(RadiansPerSecond) : 0.f;
	const float PrevRad = WheelSpinSpeedRad[Corner];
	const bool bCrossedZero = (PrevRad < 0.f) || ((AbsRad <= 0.01f) != (PrevRad <= 0.01f));
	if (!bCrossedZero && FMath::IsNearlyEqual(PrevRad, AbsRad, WheelSpinMidDirtyEpsRadS)) return;
	WheelSpinSpeedRad[Corner] = AbsRad;
	const float Norm = FMath::Clamp(AbsRad / TourCameraOptics::WheelBlurFullMotionNormRadS, 0.f, 1.f);
	const float Blur = bShowroomHeroLOD ? 0.f : TourCameraOptics::ComputeWheelBlurAlpha(AbsRad);
	WheelBlurAlpha[Corner] = Blur;
	if (ShouldSkipDistantWheelMidWrite(DetailTier, bLastReportedFocusCar, bShowroomHeroLOD))
	{
		bWheelMidDeferredInDistantFar = true;
		++SkippedHiddenOrDistantWheelMidWrites;
	}
	else
	{
		const int32 Count = FMath::Min(WheelSpinMaterials.Num(), WheelSpinMaterialCorners.Num());
		for (int32 Idx = 0; Idx < Count; ++Idx)
		{
			if (WheelSpinMaterialCorners[Idx] == Corner && WheelSpinMaterials[Idx])
			{
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("SpinSpeed"), Norm);
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("BlurAlpha"), Blur);
			}
		}
	}
	RefreshWheelBlurDiscVisibility(Corner);
	if (WheelBlurDiscMIDs[Corner])
	{
		if (WheelBlurDiscs[Corner] && WheelBlurDiscs[Corner]->IsVisible())
		{
			WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("BlurAlpha"), Blur);
			WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("SpinSpeed"), Norm);
		}
		else
		{
			++SkippedHiddenOrDistantWheelMidWrites;
		}
	}
}

float ATourCarBody::GetWheelBlurAlpha(int32 Corner) const
{
	if (Corner < 0 || Corner >= 4) return 0.f;
	return WheelBlurAlpha[Corner];
}

void ATourCarBody::SetWheelSpinSpeeds(const float (&RadiansPerSecond)[4])
{
	for (int32 Corner = 0; Corner < 4; ++Corner)
	{
		SetWheelSpinSpeed(Corner, RadiansPerSecond[Corner]);
	}
}

void ATourCarBody::SetWheelSpinSpeed(float RadiansPerSecond)
{
	for (int32 Corner = 0; Corner < 4; ++Corner)
	{
		SetWheelSpinSpeed(Corner, RadiansPerSecond);
	}
}

float ATourCarBody::GetWheelSpinSpeed(int32 Corner) const
{
	if (Corner < 0 || Corner >= 4 || WheelSpinSpeedRad[Corner] < 0.f)
	{
		return 0.f;
	}
	return WheelSpinSpeedRad[Corner];
}

float ATourCarBody::ComputeBrakeDiscTempNorm(float TempC)
{
	if (!FMath::IsFinite(TempC) || TempC <= BrakeDiscGlowStartTempC)
	{
		return 0.0f;
	}
	return FMath::Clamp((TempC - BrakeDiscGlowStartTempC) / BrakeDiscGlowSpanTempC, 0.0f, 1.0f);
}

void ATourCarBody::SetBrakeDiscTempC(int32 Corner, float TempC)
{
	if (Corner < 0 || Corner >= 4)
	{
		return;
	}
	const float Norm = ComputeBrakeDiscTempNorm(TempC);
	const float Prev = BrakeDiscTempNorm[Corner];
	const bool bHitEndpoint = (Norm <= 0.f && Prev > 0.f) || (Norm >= 1.f && Prev < 1.f);
	if (Prev >= 0.f && !bHitEndpoint && FMath::IsNearlyEqual(Prev, Norm, BrakeDiscTempDirtyEps))
	{
		return;
	}
	BrakeDiscTempNorm[Corner] = Norm;
	if (ShouldSkipDistantWheelMidWrite(DetailTier, bLastReportedFocusCar, bShowroomHeroLOD))
	{
		bWheelMidDeferredInDistantFar = true;
		++SkippedHiddenOrDistantWheelMidWrites;
	}
	else
	{
		const int32 Count = FMath::Min(WheelSpinMaterials.Num(), WheelSpinMaterialCorners.Num());
		for (int32 Idx = 0; Idx < Count; ++Idx)
		{
			if (WheelSpinMaterialCorners[Idx] == Corner && WheelSpinMaterials[Idx])
			{
				WheelSpinMaterials[Idx]->SetScalarParameterValue(TEXT("BrakeDiscTempNorm"), Norm);
			}
		}
	}
	if (WheelBlurDiscMIDs[Corner])
	{
		if (WheelBlurDiscs[Corner] && WheelBlurDiscs[Corner]->IsVisible())
		{
			WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("BrakeDiscTempNorm"), Norm);
		}
		else
		{
			++SkippedHiddenOrDistantWheelMidWrites;
		}
	}
}

void ATourCarBody::SetStintGrime01(float Grime)
{
	const float Clamped = bShowroomHeroLOD ? 0.0f : FMath::Clamp(FMath::IsFinite(Grime) ? Grime : 0.0f, 0.0f, TourCameraOptics::StintGrimeMaxLevel);
	StintGrime01 = Clamped;
	if (AppliedStintGrime01 >= 0.f && FMath::IsNearlyEqual(AppliedStintGrime01, Clamped, TourCameraOptics::StintWearDirtyEps))
	{
		return;
	}
	AppliedStintGrime01 = Clamped;
	if (PaintMaterial)
	{
		PaintMaterial->SetScalarParameterValue(TEXT("StintGrime01"), Clamped);
	}
}

void ATourCarBody::SetBrakeDust01(float Dust)
{
	const float Clamped = bShowroomHeroLOD ? 0.0f : FMath::Clamp(FMath::IsFinite(Dust) ? Dust : 0.0f, 0.0f, TourCameraOptics::BrakeDustMaxLevel);
	BrakeDust01 = Clamped;
	if (AppliedBrakeDust01 >= 0.f && FMath::IsNearlyEqual(AppliedBrakeDust01, Clamped, TourCameraOptics::StintWearDirtyEps))
	{
		return;
	}
	AppliedBrakeDust01 = Clamped;
	if (ShouldSkipDistantWheelMidWrite(DetailTier, bLastReportedFocusCar, bShowroomHeroLOD))
	{
		bWheelMidDeferredInDistantFar = true;
		++SkippedHiddenOrDistantWheelMidWrites;
	}
	else
	{
		for (UMaterialInstanceDynamic* WheelMID : WheelSpinMaterials)
		{
			if (WheelMID)
			{
				WheelMID->SetScalarParameterValue(TEXT("BrakeDust01"), Clamped);
			}
		}
	}
	for (int32 Corner = 0; Corner < 4; ++Corner)
	{
		if (WheelBlurDiscMIDs[Corner])
		{
			if (WheelBlurDiscs[Corner] && WheelBlurDiscs[Corner]->IsVisible())
			{
				WheelBlurDiscMIDs[Corner]->SetScalarParameterValue(TEXT("BrakeDust01"), Clamped);
			}
			else
			{
				++SkippedHiddenOrDistantWheelMidWrites;
			}
		}
	}
}

void ATourCarBody::ResetStintWear()
{
	AppliedStintGrime01 = -1.f;
	AppliedBrakeDust01 = -1.f;
	SetStintGrime01(0.0f);
	SetBrakeDust01(0.0f);
}

void ATourCarBody::UpdateStintWear(float DeltaSeconds)
{
	const TCHAR* CmdLine = FCommandLine::Get();
	const bool bFrozen = bShowroomHeroLOD
		|| (CmdLine && (FParse::Param(CmdLine, TEXT("TourStability")) || FParse::Param(CmdLine, TEXT("TourSequence"))));
	if (bFrozen)
	{
		if (StintGrime01 > 0.f || BrakeDust01 > 0.f)
		{
			ResetStintWear();
		}
		return;
	}
	float PeakDisc = 0.0f;
	for (int32 Corner = 0; Corner < 4; ++Corner)
	{
		PeakDisc = FMath::Max(PeakDisc, GetBrakeDiscTempNorm(Corner));
	}
	float NextGrime = StintGrime01;
	float NextDust = BrakeDust01;
	TourCameraOptics::AccumulateStintWear(
		DeltaSeconds,
		FMath::Max(0.0f, AppliedCarSpeedMps),
		AppliedGlobalWetness,
		PeakDisc,
		false,
		NextGrime,
		NextDust);
	SetStintGrime01(NextGrime);
	SetBrakeDust01(NextDust);
}

void ATourCarBody::SetBrakeDiscTempsC(const float (&TempC)[4])
{
	for (int32 Corner = 0; Corner < 4; ++Corner)
	{
		SetBrakeDiscTempC(Corner, TempC[Corner]);
	}
}

float ATourCarBody::GetBrakeDiscTempNorm(int32 Corner) const
{
	if (Corner < 0 || Corner >= 4 || BrakeDiscTempNorm[Corner] < 0.f)
	{
		return 0.f;
	}
	return BrakeDiscTempNorm[Corner];
}

void ATourCarBody::SetPaintVariant(const TourVehicleRegistry::FVehiclePaintDescriptor& Paint)
{
	if (!PaintMaterial) return;
	if (Vehicle().bUsesSplitStaticPackage)
	{
		const bool bIsRaceLivery = (Paint.Kind == ELiveryKind::RaceLivery);
		PaintMaterial->SetScalarParameterValue(TEXT("Repaint"), bIsRaceLivery ? 0.f : 1.f);
		PaintMaterial->SetVectorParameterValue(TEXT("Color"), Paint.Color);
		PaintMaterial->SetVectorParameterValue(TEXT("AccentColor"), Paint.AccentColor);
		PaintMaterial->SetScalarParameterValue(TEXT("AccentStrength"), (!bIsRaceLivery && Paint.bShowStripe) ? 1.f : 0.f);
		PaintMaterial->SetScalarParameterValue(TEXT("Metallic"), Paint.Metallic);
		PaintMaterial->SetScalarParameterValue(TEXT("Roughness"), Paint.Roughness);
		PaintMaterial->SetScalarParameterValue(TEXT("FlakeStrength"), FMath::Max(0.f, Paint.FlakeStrength));

		if (bIsRaceLivery)
		{
			PaintMaterial->SetScalarParameterValue(TEXT("ClearCoat"), Paint.Coat > 0.f ? Paint.Coat : TourVehiclePbr::RaceVinylCoatWeight);
			PaintMaterial->SetScalarParameterValue(TEXT("CoatRoughness"), Paint.CoatRoughness > 0.f ? Paint.CoatRoughness : TourVehiclePbr::RaceVinylCoatRoughness);
		}
		else
		{
			PaintMaterial->SetScalarParameterValue(TEXT("PaintCoat"), Paint.Coat);
			PaintMaterial->SetScalarParameterValue(TEXT("PaintCoatRoughness"), Paint.CoatRoughness);
		}

		// Optional bespoke RaceLivery body BaseColor override (or restore default hero livery texture).
		if (Paint.BodyBaseColorPath && *Paint.BodyBaseColorPath)
		{
			if (UTexture2D* OverrideTex = LoadObject<UTexture2D>(nullptr, Paint.BodyBaseColorPath))
			{
				PaintMaterial->SetTextureParameterValue(TEXT("BaseColorTex"), OverrideTex);
				if (bShowroomHeroLOD) OverrideTex->SetForceMipLevelsToBeResident(30.f);
			}
		}
		else if (DefaultBodyBaseColorTex)
		{
			PaintMaterial->SetTextureParameterValue(TEXT("BaseColorTex"), DefaultBodyBaseColorTex.Get());
		}

		// Hybrid P0-3 (Contender B): Mirror active paint parameters onto GRILLE_MASKED slot (cures Porsche 992 GT3 R
		// Rexy emerald-green bleed on rear deck vent & front bumper grille when repainted to FactoryPaint / MinimalistStripe!).
		if (GrilleMaskedMaterial)
		{
			GrilleMaskedMaterial->SetScalarParameterValue(TEXT("Repaint"), bIsRaceLivery ? 0.f : 1.f);
			GrilleMaskedMaterial->SetVectorParameterValue(TEXT("Color"), Paint.Color);
			GrilleMaskedMaterial->SetVectorParameterValue(TEXT("AccentColor"), Paint.AccentColor);
			GrilleMaskedMaterial->SetScalarParameterValue(TEXT("AccentStrength"), (!bIsRaceLivery && Paint.bShowStripe) ? 1.f : 0.f);
			if (Paint.BodyBaseColorPath && *Paint.BodyBaseColorPath)
			{
				if (UTexture2D* OverrideTex = LoadObject<UTexture2D>(nullptr, Paint.BodyBaseColorPath))
				{
					GrilleMaskedMaterial->SetTextureParameterValue(TEXT("BaseColorTex"), OverrideTex);
				}
			}
			else if (DefaultBodyBaseColorTex)
			{
				GrilleMaskedMaterial->SetTextureParameterValue(TEXT("BaseColorTex"), DefaultBodyBaseColorTex.Get());
			}
		}

		// Optional clean OEM windshield sunstrip swap (e.g. McLaren 720S GT3 replacing team 'inception' banner).
		if (StaticShell && GlassSlotIndex != INDEX_NONE)
		{
			const bool bWantsOverrideGlass = (Paint.GlassBaseColorPath && *Paint.GlassBaseColorPath);
			if (bWantsOverrideGlass || CloseGlassMID)
			{
				if (!CloseGlassMID && CloseGlassMaterial)
				{
					CloseGlassMID = UMaterialInstanceDynamic::Create(CloseGlassMaterial.Get(), this);
					if (CloseGlassMID)
					{
						CloseGlassMaterial = CloseGlassMID;
						if (DetailTier == ERivalDetailTier::HeroClose || !ShouldSwapGlassForDistantTier(Vehicle()))
						{
							StaticShell->SetMaterial(GlassSlotIndex, CloseGlassMID);
						}
					}
				}
				if (CloseGlassMID)
				{
					if (bWantsOverrideGlass)
					{
						if (UTexture2D* CleanGlass = LoadObject<UTexture2D>(nullptr, Paint.GlassBaseColorPath))
						{
							CloseGlassMID->SetTextureParameterValue(TEXT("BaseColorTex"), CleanGlass);
							if (bShowroomHeroLOD) CleanGlass->SetForceMipLevelsToBeResident(30.f);
						}
					}
					else if (DefaultGlassBaseColorTex)
					{
						CloseGlassMID->SetTextureParameterValue(TEXT("BaseColorTex"), DefaultGlassBaseColorTex.Get());
					}
				}
			}
		}
		return;
	}

	// Xiaomi SU7 Ultra (M_Coachwork): 0-byte clean stripe-delete, custom stripe color, and curated calipers.
	const auto& BasePaint = TourCoachwork::Finishes[TourCoachwork::Paint];
	const float ResolvedCoat = Paint.Coat > 0.f ? Paint.Coat : BasePaint.Coat;
	const float ResolvedCoatRough = Paint.Coat > 0.f ? Paint.CoatRoughness : BasePaint.CoatRoughness;
	const float ResolvedFlake = FMath::Max(0.f, Paint.FlakeStrength);

	PaintMaterial->SetVectorParameterValue(TEXT("Color"), Paint.Color);
	PaintMaterial->SetScalarParameterValue(TEXT("Metallic"), Paint.Metallic);
	PaintMaterial->SetScalarParameterValue(TEXT("Roughness"), Paint.Roughness);
	PaintMaterial->SetScalarParameterValue(TEXT("Lacquer"), ResolvedCoat);
	PaintMaterial->SetScalarParameterValue(TEXT("CoatRoughness"), ResolvedCoatRough);
	PaintMaterial->SetScalarParameterValue(TEXT("FlakeStrength"), ResolvedFlake);

	if (StripeMaterial)
	{
		if (Paint.bShowStripe)
		{
			// Curated satin/metallic motorsport stripe (e.g. anthracite, champagne gold, carbon black).
			const float StripeLuma = 0.299f * Paint.AccentColor.R + 0.587f * Paint.AccentColor.G + 0.114f * Paint.AccentColor.B;
			const float StripeMetal = StripeLuma > 0.20f ? 0.62f : 0.28f;
			StripeMaterial->SetVectorParameterValue(TEXT("Color"), Paint.AccentColor);
			StripeMaterial->SetScalarParameterValue(TEXT("Metallic"), StripeMetal);
			StripeMaterial->SetScalarParameterValue(TEXT("Roughness"), 0.28f);
			StripeMaterial->SetScalarParameterValue(TEXT("Lacquer"), 0.55f);
			StripeMaterial->SetScalarParameterValue(TEXT("CoatRoughness"), 0.085f);
			StripeMaterial->SetScalarParameterValue(TEXT("FlakeStrength"), 0.25f);
		}
		else
		{
			// Clean stripe-delete: Stripe slot adopts exact body Paint parameters seamlessly!
			StripeMaterial->SetVectorParameterValue(TEXT("Color"), Paint.Color);
			StripeMaterial->SetScalarParameterValue(TEXT("Metallic"), Paint.Metallic);
			StripeMaterial->SetScalarParameterValue(TEXT("Roughness"), Paint.Roughness);
			StripeMaterial->SetScalarParameterValue(TEXT("Lacquer"), ResolvedCoat);
			StripeMaterial->SetScalarParameterValue(TEXT("CoatRoughness"), ResolvedCoatRough);
			StripeMaterial->SetScalarParameterValue(TEXT("FlakeStrength"), ResolvedFlake);
		}
	}

	if (CaliperMaterial)
	{
		const auto& BaseCaliper = TourCoachwork::Finishes[TourCoachwork::Caliper];
		const FLinearColor CalCol = (Paint.CaliperColor.A > 0.5f) ? Paint.CaliperColor : BaseCaliper.Color;
		CaliperMaterial->SetVectorParameterValue(TEXT("Color"), CalCol);
	}
}

void ATourCarBody::SetPaintVariant(const FLinearColor& Color, float Metallic, float Roughness, float Coat, float CoatRoughness)
{
	TourVehicleRegistry::FVehiclePaintDescriptor Desc;
	Desc.Kind = (Vehicle().bUsesSplitStaticPackage && Coat <= 0.f)
		? ELiveryKind::RaceLivery
		: ELiveryKind::FactoryPaint;
	Desc.Color = Color;
	Desc.Metallic = Metallic;
	Desc.Roughness = Roughness;
	Desc.Coat = Coat > 0.f ? Coat : (Vehicle().bUsesSplitStaticPackage ? TourVehiclePbr::GlossCoatWeight : TourCoachwork::Finishes[TourCoachwork::Paint].Coat);
	Desc.CoatRoughness = Coat > 0.f ? CoatRoughness : (Vehicle().bUsesSplitStaticPackage ? TourVehiclePbr::GlossCoatRoughness : TourCoachwork::Finishes[TourCoachwork::Paint].CoatRoughness);
	Desc.FlakeStrength = Vehicle().bUsesSplitStaticPackage ? 0.35f : TourCoachwork::Finishes[TourCoachwork::Paint].Flake;
	Desc.bShowStripe = !Vehicle().bUsesSplitStaticPackage;
	if (!Vehicle().bUsesSplitStaticPackage)
	{
		Desc.AccentColor = TourCoachwork::Finishes[TourCoachwork::Stripe].Color;
	}
	SetPaintVariant(Desc);
}


#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "UObject/SavePackage.h"

static bool ImportSableAsset()
{
#if WITH_EDITOR
	TUniquePtr<FArchive> In(IFileManager::Get().CreateFileReader(*(FPaths::ProjectSavedDir()/TEXT("Sable.bin"))));
	if (!In) return false;
	uint32 Magic=0, SectionCount=0;
	*In << Magic << SectionCount;
	if (Magic!=0x5341424Cu || SectionCount==0 || SectionCount>512) return false;
	const FString PackageName = TEXT("/Game/Vehicle/Sable");
	UPackage* Package = CreatePackage(*PackageName);
	Package->FullyLoad();
	UVehicleModel* Model = NewObject<UVehicleModel>(Package, FName(TEXT("Sable")), RF_Public|RF_Standalone);
	Model->Sections.SetNum(SectionCount);
	for (uint32 S=0; S<SectionCount; ++S)
	{
		FVehicleMeshSection& Sec = Model->Sections[S];
		int32 NV=0, NI=0;
		*In << Sec.Group << Sec.Finish << NV << NI;
		if (Sec.Group<0 || Sec.Group>=9 || Sec.Finish<0 || Sec.Finish>=TourCoachwork::NumFinishes ||
			NV<=0 || NV>250000 || NI<=0 || NI%3!=0 || NI>1500000) return false;
		Sec.Positions.SetNumUninitialized(NV);
		Sec.Normals.SetNumUninitialized(NV);
		Sec.Indices.SetNumUninitialized(NI);
		In->Serialize(Sec.Positions.GetData(), NV*sizeof(FVector3f));
		In->Serialize(Sec.Normals.GetData(), NV*sizeof(FVector3f));
		In->Serialize(Sec.Indices.GetData(), NI*sizeof(int32));
		for (int32 K=0; K<NV; ++K)
		{
			if (Sec.Positions[K].ContainsNaN() || Sec.Normals[K].ContainsNaN()) return false;
		}
	}
	if (!In->Close()) return false;
	FSavePackageArgs Args;
	Args.TopLevelFlags = RF_Public|RF_Standalone;
	return UPackage::SavePackage(Package, Model, *(FPaths::ProjectContentDir()/TEXT("Vehicle")/TEXT("Sable.uasset")), Args);
#else
	return false;
#endif
}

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
				const V& T=Panel.Tangents[I].TangentX;
				if (Panel.Points[I].ContainsNaN() || !Panel.Normals[I].IsNormalized() ||
					!T.IsNormalized() || FMath::Abs(T|Panel.Normals[I])>1.e-5)
				{
					AddError(TEXT("Invalid vertex position or tangent frame"));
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
	TestFalse(TEXT("Glazed window openings"),Body.Part[Glass].Faces.IsEmpty());
	double Clearance=DBL_MAX;
	for (double Axle : {-130.,140.})
	{
		for (int32 I=0; I<=104; ++I)
		{
			const double T=Pi*I/104.;
			const V Lip=Flank(Axle-39*cos(T),1.,-16+39*sin(T));
			for (int32 J=1; J<=6; ++J)
			{
				const V Liner=WheelLiner(Lip,1.,J/6.);
				const double Across=Liner.Y/Section(Lip.X).Width;
				if (Across<=.84)
					Clearance=FMath::Min(Clearance,Skin(Lip.X,Across).Z-Liner.Z);
			}
		}
	}
	TestTrue(TEXT("Wheel liners stay beneath the hood and rear deck"),Clearance>.5);
	// Swept profiles duplicate their UV seam. Both sides should reflect
	// light in the same direction even at coarse tessellation.
	FPanel Profile;
	Profile.Turn(V::ZeroVector,Y,X,-1,4,1,4,X,16);
	TestTrue(TEXT("Smooth normals around a closed profile"),Profile.Normals[0].Equals(Profile.Normals[16],.001));
	// The hood ridge and front quarter meet at the rail with independent UVs.
	FPanel Rail;
	Rail.Grid(8,4,Up,[](double U,double W){return Skin(110.+72.*U,.45+.10*W);});
	Rail.Grid(8,7,Up,[](double U,double W){return Skin(110.+72.*U,.55+.29*W);});
	for (int32 I=0; I<=8; ++I)
		TestTrue(TEXT("Hood and fender share the same normal"),(Rail.Normals[36+I]|Rail.Normals[45+I])>.99999);
	int32 Triangles=0;
	for (const FPanel& Panel : Body.Part) Triangles+=Panel.Faces.Num()/3;
	TestTrue(TEXT("Painted shell and tail lamps"), !Body.Part[Paint].Faces.IsEmpty() && !Body.Part[Red].Faces.IsEmpty());
	for (int32 I=0; I<4; ++I)
	{
		FModel Wheel;
		BuildWheel(Wheel.Part,I%2 ? 1 : -1);
		Validate(Wheel);
		FModel Brakes;
		BuildCaliper(Brakes.Part,I%2 ? 1 : -1);
		Validate(Brakes);
		for (const FPanel& Panel : Wheel.Part) Triangles+=Panel.Faces.Num()/3;
		for (const FPanel& Panel : Brakes.Part) Triangles+=Panel.Faces.Num()/3;
		double Radius = 0;
		for (const V& P : Wheel.Part[Rubber].Points)
			Radius = FMath::Max(Radius,FMath::Sqrt(P.X*P.X+P.Z*P.Z));
		TestTrue(TEXT("Tire radius matches contact model"),FMath::IsNearlyEqual(Radius,34.,1.e-4));
		TestTrue(TEXT("Tire touches ground at neutral travel"),FMath::IsNearlyEqual(KestrelLayout.Hub(I).Z-Radius,-50.,1.e-4));
	}
	TestTrue(TEXT("Wheelbase and track in cm"),SU7Layout.Base()==300 && SU7Layout.HalfTrack*2==170);
	// Exercise the meshes that BeginPlay actually selects, including the FBX
	// slot names that drive the dynamic brake and wheel materials.
	for (const TCHAR* Part : {TEXT("Shell"), TEXT("WheelL"), TEXT("WheelR"), TEXT("BrakeL"), TEXT("BrakeR")})
	{
		const FString Path = FString::Printf(TEXT("/Game/Vehicle/SM_Sable_%s.SM_Sable_%s"), Part, Part);
		const auto* SM = LoadObject<UStaticMesh>(nullptr,*Path);
		if (!TestNotNull(*Path, SM)) continue;
		const FBox Box = SM->GetBoundingBox();
		if (*Part == 'S')
		{
			TestTrue(TEXT("SU7 Ultra shell dimensions"), FMath::IsNearlyEqual(Box.GetSize().X,511.2,2.5) &&
				FMath::IsNearlyEqual(Box.Max.Z+50.,146.7,1.5));
			for (int32 Slot : {Paint,Carbon,Glass,WhiteLED,Red,TailBrake,TailLens})
				TestTrue(FinishNames[Slot], SM->GetMaterialIndex(FName(FinishNames[Slot])) != INDEX_NONE);
		}
		else if (*Part == 'W')
		{
			TestTrue(TEXT("SU7 wheel pivot is at the hub"), Box.GetCenter().IsNearlyZero(.25));
			TestTrue(TEXT("SU7 rolling radius"), FMath::IsNearlyEqual(Box.GetExtent().Z, SU7Layout.Radius, .25));
			TestTrue(TEXT("Rubber slot"), SM->GetMaterialIndex(TEXT("Rubber")) != INDEX_NONE);
		}
		else
		{
			TestTrue(TEXT("Caliper is outboard"), Part[5]=='L' ? Box.Max.Y<0. : Box.Min.Y>0.);
			TestTrue(TEXT("Caliper slot"), SM->GetMaterialIndex(TEXT("Caliper")) != INDEX_NONE);
		}
	}
	if (FParse::Param(FCommandLine::Get(),TEXT("ImportSable")))
		TestTrue(TEXT("Import Sable vehicle model from Blender"), ImportSableAsset());
	const UVehicleModel* Sable = LoadObject<UVehicleModel>(nullptr,TEXT("/Game/Vehicle/Sable.Sable"));
	if (TestNotNull(TEXT("SU7 fallback mesh"), Sable))
	{
		bool HasHead=false, HasPaint=false, HasGlass=false, HasRed=false, HasTail=false, HasTailBrake=false, HasWing=false;
		bool HasWheel[4]={}, HasBrake[4]={};
		int32 SableTris=0;
		for (const FVehicleMeshSection& Sec : Sable->Sections)
		{
			TestTrue(TEXT("Sable valid section indices"), Sec.Indices.Num()>0 && Sec.Indices.Num()%3==0);
			SableTris += Sec.Indices.Num()/3;
			if (Sec.Group==0)
			{
				if (Sec.Finish==WhiteLED) HasHead=true;
				if (Sec.Finish==Paint) HasPaint=true;
				if (Sec.Finish==Glass) HasGlass=true;
				if (Sec.Finish==Red) HasRed=true;
				if (Sec.Finish==TailLens) HasTail=true;
				if (Sec.Finish==TailBrake) HasTailBrake=true;
				if (Sec.Finish==Carbon)
				{
					for (const FVector3f& P : Sec.Positions)
						if (P.X < -150.f && P.Z > 45.f) { HasWing=true; break; }
				}
			}
			else if (Sec.Group>=1 && Sec.Group<=4)
			{
				HasWheel[Sec.Group-1]=true;
				if (Sec.Finish==Rubber)
				{
					double R=0;
					for (const FVector3f& P : Sec.Positions)
						R = FMath::Max(R, FMath::Sqrt(double(P.X)*P.X + double(P.Z)*P.Z));
					TestTrue(TEXT("SU7 tire radius matches contact model"), FMath::IsNearlyEqual(R, SU7Layout.Radius, .25));
					TestTrue(TEXT("SU7 tire touches road"), FMath::IsNearlyEqual(SU7Layout.Hub(Sec.Group-1).Z-R, -50., .25));
				}
			}
			else if (Sec.Group>=5 && Sec.Group<=8) HasBrake[Sec.Group-5]=true;
		}
		TestTrue(TEXT("Sable shell has paint, glazing, lamps, brake chambers and raised rear wing"),
			HasHead && HasPaint && HasGlass && HasRed && HasTail && HasTailBrake && HasWing);
		TestTrue(TEXT("Sable has all four wheels and brakes"),
			HasWheel[0] && HasWheel[1] && HasWheel[2] && HasWheel[3] &&
			HasBrake[0] && HasBrake[1] && HasBrake[2] && HasBrake[3]);
		AddInfo(FString::Printf(TEXT("Sable imported vehicle model: %d sections, %d triangles"),
			Sable->Sections.Num(), SableTris));
	}
	AddInfo(FString::Printf(TEXT("Legacy Kestrel including wheels and calipers: %d triangles"),Triangles));
	return !HasAnyErrors();
}
#endif
