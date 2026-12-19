#include "TourCarBody.h"
#include "ProceduralMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace TourCoachwork
{
using V = FVector;
constexpr double Pi = UE_DOUBLE_PI;
const V Up(0,0,1), X(1,0,0), Y(0,1,0);

enum EFinish { Paint, Carbon, Inlet, Glass, Ivory, Alloy, Rubber, Red, WhiteLED, Bronze, NumFinishes };
struct FFinish
{
	FLinearColor Color;
	float Metallic, Roughness, Glow;
};
const FFinish Finishes[] = {
	{{1.f,.153f,.012f}, .49f,.2f,0},
	{{.018f,.023f,.031f},.45f,.31f,0},
	{{.005f,.006f,.008f},0,.62f,0},
	{{.012f,.031f,.048f},.54f,.095f,0},
	{{.93f,.88f,.72f},.18f,.27f,0},
	{{.49f,.53f,.58f},.87f,.24f,0},
	{{.021f,.022f,.025f},0,.72f,0},
	{{1.f,.006f,.002f},.1f,.2f,3},
	{{.74f,.88f,1.f},.1f,.16f,5},
	{{.51f,.29f,.116f},.82f,.26f,0}
};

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

// Longitudinal stations define crown, shoulder height and half-width in cm.
struct FStation { double At, Crown, Shoulder, Width; };
constexpr FStation Stations[] = {
	{-226, 24, 21, 93}, {-213, 29, 26, 98}, {-185, 31, 30, 100},
	{-151, 36, 34, 102}, {-124, 46, 35, 102}, {-89, 63, 32, 98},
	{-58, 73, 28, 93}, {-20, 75, 25, 91}, {12, 71, 23, 91},
	{35, 59, 23, 92}, {72, 34, 24, 94}, {97, 25, 27, 97},
	{141, 20, 32, 101}, {170, 16, 29, 100}, {201, 9, 19, 97},
	{222, 3, 8, 92}, {230,-4, 0, 87}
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

// Roll over the roof rail, sweep down to the beltline and round out the wheel blister.
V Skin(double At,double Across)
{
	const auto S = Section(At);
	const double U = FMath::Abs(Across);
	const double Side = Across<0 ? -1. : 1.;
	double Width = U*S.Width;
	double Height = S.Crown - 3*FMath::Square(U/.61);
	if (U>.61 && U<.85)
	{
		const double T = (U-.61)/.24;
		const double Ease = T*T*(3.-2.*T);
		Height = FMath::Lerp(S.Crown-3,S.Shoulder,.48*T+.52*Ease);
	}
	if (U>=.85)
	{
		const double A = (U-.85)*Pi/.30;
		Width = (.85+.15*sin(A))*S.Width;
		Height = S.Shoulder-7*(1.-cos(A));
	}
	const double Sweep = At<0 ? 14*FMath::Square(FMath::Max(0.,-At-185)/41.) :
		-25*FMath::Square(FMath::Max(0.,At-185)/45.);
	return {At+Sweep*FMath::Square(Width/S.Width),Side*Width,Height};
}

void BuildShell(FPanel* Part)
{
	for (double Side : {-1.,1.})
	{
		auto Stripe = [&](EFinish Finish, double L, double R, int32 Div, V Outside)
		{
			Part[Finish].Grid(152,Div,Outside,[&](double U,double W)
			{
				return Skin(-226+456*U,Side*FMath::Lerp(L,R,W));
			});
		};
		Stripe(Carbon,0,.125,4,Up);
		Stripe(Ivory,.125,.15,1,Up);
		Stripe(Paint,.15,.61,10,Up);
		Stripe(Paint,.61,.85,10,Up);
		Stripe(Paint,.85,1.,10,Up+Side*Y);

		// The windows are inlaid over the loft, leaving separate roof rails and pillars.
		for (const auto& Span : {FVector2D(-156,-68),FVector2D(15,86)})
		{
			Part[Glass].Grid(44,18,Up,[&](double U,double W)
			{
				const double At = FMath::Lerp(Span.X,Span.Y,U) + (Span.X<0 ? 1 : -1)*W*W*8;
				return Skin(At,W*Side*(.56+.033*sin(Pi*U))) + Up*.4;
			});
		}
		for (const auto& Span : {FVector2D(-116,-44),FVector2D(-41,74)})
		{
			Part[Glass].Grid(36,12,Y*Side,[&](double U,double W)
			{
				const double At = FMath::Lerp(Span.X,Span.Y,U);
				const double Depth = FMath::Clamp(FMath::Min((At+120)/57.,(78-At)/57.),.06,1.);
				return Skin(At,Side*(.809-.174*Depth*(1-W))) + Y*Side*.5;
			});
		}
		// Split the side at the wheel wells. The inner returns conceal the body cavity.
		auto Flank = [&](double At,double H)
		{
			const V Edge = Skin(At,Side);
			return V(Edge.X,Edge.Y-Side*3*FMath::Square((Edge.Z-H)/65.),H);
		};
		for (const auto& Span : {FVector2D(-226,-170),FVector2D(-90,100),FVector2D(180,230)})
		{
			Part[Paint].Grid(int32(Span.Y-Span.X),8,Y*Side,[&](double U,double W)
			{
				const double At = FMath::Lerp(Span.X,Span.Y,U);
				return Flank(At,FMath::Lerp(Skin(At,Side).Z,-39.,W));
			});
		}
		// Side intakes and a swept accent line follow the curvature of the door.
		Part[Inlet].Grid(18,6,Y*Side,[&](double U,double W)
		{
			return Flank(-85+U*(23+15*W)+5*W,-33+38*W-13*U*W)+Y*Side*.25;
		});
		Part[Ivory].Grid(54,2,Y*Side,[&](double U,double W)
		{
			return Flank(-80+U*166,-31+U*6+(1.5+U*2)*W)+Y*Side*.48;
		});
		Part[Carbon].Grid(36,2,Y*Side,[&](double U,double W)
		{
			return Flank(-60+U*150,-34+U*6+2*W)+Y*Side*.5;
		});
		Part[Carbon].Grid(10,2,Y*Side,[&](double U,double W)
		{
			return Flank(-39+U*15,12+W*2.8)+Y*Side*.35;
		});
		// Hood extractor ducts and over-wheel cooling louvers.
		Part[Inlet].Grid(25,10,Up,[&](double U,double W)
		{
			return Skin(115+55*U+W*7,Side*(.245+W*(.28-.10*U)))+Up*.24;
		});
		for (int32 K=0; K<4; ++K)
		{
			Part[Carbon].Grid(3,12,Up,[&](double U,double W)
			{
				return Skin(117+K*12+6*U+W*7,Side*(.245+W*(.26-.02*K)))+Up*(.4+U*1.5);
			});
			Part[Inlet].Grid(3,12,Up,[&](double U,double W)
			{
				return Skin(121+K*8+U*4+W*4,Side*(.78+.115*W))+Up*.36;
			});
		}
		for (double Axle : {-130.,140.})
		{
			auto Rim = [&](double T)
			{
				return Flank(Axle-40*cos(Pi*T),-16+40*sin(Pi*T));
			};
			Part[Paint].Grid(80,6,Y*Side,[&](double U,double W)
			{
				const V Edge = Rim(U);
				return Flank(Edge.X,FMath::Lerp(Edge.Z,Skin(Edge.X,Side).Z,W));
			});
			Part[Inlet].Grid(80,1,-Up,[&](double U,double W) {return Rim(U)-Side*Y*W*45;});
			for (double T : {0.,1.})
				Part[Inlet].Grid(1,1,X*(1.-2*T),[&](double U,double W) {return Rim(T)-Side*Y*W*45-Up*U*23;});
		}
		Part[Carbon].Box({5,89*Side,-39},93,8,3);
		Part[Ivory].Box({5,97.25*Side,-39},91,.3,.6);
		Part[Inlet].Box({0,54*Side,-8},195,1,28);
		Part[Carbon].Block({55,Side*90,31},V(-4,Side*9,4),X*1.5,Up*1.5);
		Part[Carbon].Box({51,Side*103,35},6,9,3);
		Part[Paint].Box({51,Side*103,38},6,9,1);
	}
	Part[Carbon].Box({0,0,-39},204,56,1.5);
}

// Wrap the nose and tail around the same cross-sections used for the shell.
void BuildEnds(FPanel* Part)
{
	for (double End : {-1.,1.})
	{
		const bool Rear = End<0;
		const double Edge = Rear ? -226 : 230;
		const double Width = Rear ? 93 : 87;
		auto Face = [&](double U,double H)
		{
			const V P = Skin(Edge,U);
			return V(P.X,P.Y-3*U*FMath::Square((P.Z-H)/65.),H);
		};
		Part[Paint].Grid(120,10,X*End,[&](double U,double W)
		{
			const double N = U*2-1;
			return Face(N,FMath::Lerp(-39.,Skin(Edge,N).Z,W));
		});
		// The aerodynamic floor follows the full outline of the bumper.
		for (double H : {-39.,-42.})
		{
			Part[Carbon].Grid(120,1,H==-39 ? Up : -Up,[&](double U,double W)
			{
				V P = Face(U*2-1,H);
				P.Y *= 1.05;
				P.X = FMath::Lerp(P.X+End*5,End*185,W);
				return P;
			});
		}
		Part[Carbon].Grid(120,1,X*End,[&](double U,double W)
		{
			V P = Face(U*2-1,-39.-W*3.);
			P.Y *= 1.05;
			return P + End*5*X;
		});
		auto Band = [&](EFinish Finish,double Start,double Stop,double Low,double High,double Rise,double Offset,double Rake=0.)
		{
			Part[Finish].Grid(FMath::Max(2,int32(FMath::Abs(Stop-Start))),2,X*End,[&](double U,double W)
			{
				const double N = (FMath::Lerp(Start,Stop,U)+Rake*W)/Width;
				const double H = FMath::Lerp(Low,High,W)+Rise*U*U;
				return Face(N,H) + X*End*Offset;
			});
		};

		if (Rear)
		{
			Band(Carbon,-79,79,1,18,0,.5);
			Band(Inlet,-68,68,-35,-13,0,.6);
			Band(Red,-46,46,10,11.4,0,1.);
			Band(Carbon,-15,15,18,24,0,.7);
			Band(Ivory,-9,9,-30,-21,0,1);
			Band(Carbon,-8,8,-29,-22,0,1.35);
			// Two banks of vertical louvers and a segmented high central stop lamp.
			for (int32 K=-23; K<=23; ++K)
			{
				if (FMath::Abs(K)<5 || FMath::Abs(K)>18) continue;
				Band(Carbon,K*3,K*3+.85,-34,-15,0,1.1,2.);
			}
			for (int32 K=-2; K<=2; ++K)
				Band(Red,K*2.5-1,K*2.5+1,-36,-32,0,1.5);
		}
		else
		{
			Band(Inlet,-48,48,-38,-12,0,.6);
			for (int32 K=-14; K<=14; ++K)
				Band(Carbon,K*3,K*3+.8,-37,-13,0,1.2);
		}

		for (double S : {-1.,1.})
		{
			if (Rear)
			{
				Band(Carbon,78*S,88*S,1,18,-4,.55);
				Band(Red,45*S,85*S,10,13.2,-3,1.1);
				Band(Red,51*S,83*S,5.3,7.1,-3,1.15,2*S);
				Band(Ivory,2*S,8*S,5.5,7.5,0,1.3,4*S);
				Band(Carbon,70*S,84*S,-37,-15,4,.6,3*S);
				Band(Red,74*S,82*S,-14,-13,1,1.1,1*S);
				for (double D : {14.,34.,50.,79.})
				{
					Part[Carbon].Block({-215,D*S,-37},X*17,Y*1,Up*7);
					Part[Paint].Box({-232.1,D*S,-37},.2,1,6.6);
				}
				// Exhaust barrels with rolled alloy lips and recessed black centers.
				const V Center(-218,S*61,-24);
				Part[Alloy].Turn(Center,-X,Y,0,6.1,12,6.1,Y);
				Part[Alloy].Turn(Center,-X,Y,12,6.1,12,5,-X);
				Part[Inlet].Turn(Center,-X,Y,12,5,10,5,-Y);
				Part[Inlet].Turn(Center,-X,Y,10,5,10,.02,-X);
			}
			else
			{
				Band(Carbon,42*S,82*S,-15,-5,3,.7,1.5*S);
				Band(WhiteLED,45*S,82*S,-9,-7,3,1.2,1*S);
				Band(WhiteLED,66*S,79*S,-13,-11.6,3,1.25,1*S);
				Band(Inlet,53*S,79*S,-37,-17,0,.7,3*S);
				for (int32 K=0; K<3; ++K)
					Band(Carbon,54*S,80*S,-34+K*6,-32+K*6,0,1.1);
			}
		}
	}
}

void BuildWing(FPanel* Part)
{
	auto Blade = [](double U,double W)
	{
		const double D = W*2-1;
		return V(-228+31*U-6*D*D,D*98,66-4*U-2*sin(Pi*U)+3*D*D);
	};
	for (double Height : {0.,-2.})
		Part[Carbon].Grid(20,40,Height==0 ? Up : -Up,[&](double U,double W){return Blade(U,W)+Up*Height;});

	for (double U : {0.,1.})
		Part[Carbon].Grid(40,1,U==0 ? -X : X,[&](double T,double W){return Blade(U,T)-Up*W*2;});

	Part[Paint].Grid(2,40,Up,[&](double U,double W){return Blade(.05*U,W)+Up*.2;});
	Part[Ivory].Grid(2,40,Up,[&](double U,double W){return Blade(.065+.025*U,W)+Up*.2;});

	for (double S : {-1.,1.})
	{
		Part[Carbon].Block({-201,S*45,44},V(-13,0,18),Y*1.25,X*5);
		Part[Carbon].Block({-214,S*45,46},V(-3,0,17),Y*1.25,X*2);
		Part[Carbon].Box({-195,S*45,30},16,3,2);
		const V P(-218,S*98,63);
		Part[Carbon].Block(P,V(19,0,-3),Y*.9,V(2,0,11));
		Part[Paint].Block(P+Up*9.5,V(19,0,-3),Y*1.,V(.3,0,1.5));
		Part[Ivory].Block(P+Y*S,V(-4,0,7),Y*.15,X*1.6);

		// Triangular motorsport slashes on each blade tip.
		for (int32 K=0; K<3; ++K)
		{
			Part[K==2 ? Paint : Ivory].Grid(18,2,Up,[&](double U,double W)
			{
				const double T = .5+S*(.32+.028*K+.04*U+.013*W);
				return Blade(.16+.72*U,T)+Up*.26;
			});
		}
	}

	// Italic race number 07 on top of the wing, legible from behind.
	auto Mark = [&](double A,double B,double L,double R)
	{
		Part[Ivory].Grid(16,2,Up,[&](double U,double W)
		{
			const double T = FMath::Lerp(A,B,U);
			return Blade(T,.5+(FMath::Lerp(L,R,W)+T*3.)/196.)+Up*.2;
		});
	};
	Mark(.18,.88,-17,-14);
	Mark(.18,.88,-7,-4);
	Mark(.18,.28,-14,-7);
	Mark(.78,.88,-14,-7);
	Mark(.78,.88,1,14);
	Part[Ivory].Grid(16,2,Up,[&](double U,double W)
	{
		return Blade(.18+.60*U,.5+(1.5+11.5*U+3*W)/196.)+Up*.2;
	});
}

void BuildWheel(FPanel* Part,double Side)
{
	const V Out = Y*Side;
	auto Ring = [&](EFinish Finish,double D0,double R0,double D1,double R1,V Normal)
	{
		Part[Finish].Turn(V::ZeroVector,Out,X,D0,R0,D1,R1,Normal);
	};
	// Crown and rounded shoulders of the racing slick.
	Ring(Rubber,-12,34,12,34,X);
	for (double S : {-1.,1.})
	{
		Ring(Rubber,12*S,34,14*S,33,X);
		Ring(Rubber,14*S,33,15*S,31,S*Out);
		Ring(Rubber,15*S,31,15*S,25,S*Out);
		Ring(Carbon,15*S,25,15*S,23,S*Out);
	}
	Ring(Carbon,-15,23,15,23,-X);
	Ring(Inlet,-8,23,-8,.02,-Out);
	Ring(Ivory,15.06,29.6,15.06,29.95,Out);
	Ring(Bronze,15.2,24.5,15.2,22.8,Out);
	Ring(Alloy,7,20,7,.02,Out);
	Ring(Carbon,7.2,17.5,7.2,17,Out);
	Ring(Carbon,7.2,9,7.2,.02,Out);
	Ring(Bronze,13,6.7,14,5.4,Out);
	Ring(Bronze,14,5.4,14,.1,Out);
	Ring(Alloy,14.1,4.3,14.1,2.8,Out);
	Ring(Paint,14.3,2.8,14.3,.02,Out);

	for (int32 K=0; K<10; ++K)
	{
		const double Angle = K*2*Pi/10;
		const V Radius = X*cos(Angle)+Up*sin(Angle);
		const V Cross = X*sin(Angle)-Up*cos(Angle);
		Part[Bronze].Block(Radius*14+Out*12.4,Radius*9.6+Out*1.4+Cross*(K%2==0 ? -1.4 : 1.4),Cross*.92,Out*1.1);
		Part[Inlet].Box(Radius*18+Out*7.15,.48,.16,.48);
	}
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
	}
}

void ATourCarBody::BeginPlay()
{
	Super::BeginPlay();
	using namespace TourCoachwork;
	UMaterialInstanceDynamic* Materials[NumFinishes] = {};
	if (auto* Base = LoadObject<UMaterialInterface>(nullptr,TEXT("/Game/Surface/M_Car.M_Car")))
	{
		for (int32 I=0; I<NumFinishes; ++I)
		{
			auto* M = UMaterialInstanceDynamic::Create(Base,this);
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
	Body.Submit(Shell,Materials);
	for (int32 I=0; I<2; ++I)
	{
		FModel Wheel;
		BuildWheel(Wheel.Part,I ? 1 : -1);
		Wheel.Submit(Wheels[I],Materials);
		Wheel.Submit(Wheels[I+2],Materials);
	}
}

void ATourCarBody::SetWheelPose(int32 Index,float SteerDegrees,float SpinDegrees,float VerticalOffsetCm)
{
	if (Index<0 || Index>=4) return;
	Wheels[Index]->SetRelativeLocationAndRotation(
		TourCoachwork::Hub(Index)+FVector::UpVector*VerticalOffsetCm,
		FRotator(-SpinDegrees,SteerDegrees,0).Quaternion());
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
	Validate(Body);
	TestTrue(TEXT("Painted shell and tail lamps"), !Body.Part[Paint].Faces.IsEmpty() && !Body.Part[Red].Faces.IsEmpty());
	for (int32 I=0; I<4; ++I)
	{
		FModel Wheel;
		BuildWheel(Wheel.Part,I%2 ? 1 : -1);
		Validate(Wheel);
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
