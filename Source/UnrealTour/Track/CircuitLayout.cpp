#include "CircuitLayout.h"
#include "CircuitScenery.h"
#include "TourTrackRegistry.h"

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
    HalfWidths.Reserve(Samples);
    LeftWalls.Reserve(Samples);
    RightWalls.Reserve(Samples);
    CamberRad.Init(0.,Samples);
    for (const auto& Row : Survey)
    {
        const FVector P(Row.X,Row.Y,0);
        Line.Add(P);
        HalfWidths.Add(Row.HalfWidth);
        LeftWalls.Add(Row.LeftWall);
        RightWalls.Add(Row.RightWall);
        Bounds+=P;
    }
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

FLayout::FLayout(const FTourCircuitSurvey& InSurvey)
{
    Line = InSurvey.Line;
    HalfWidths = InSurvey.HalfWidthsCm;
    LeftWalls = InSurvey.LeftWallsCm;
    RightWalls = InSurvey.RightWallsCm;
    CamberRad = InSurvey.CamberRad;
    Bounds = InSurvey.BoundsCm;
    Spacing = InSurvey.SpacingCm;
    Bends.Reserve(InSurvey.Bends.Num());
    for (const FBendSpec& B : InSurvey.Bends)
        Bends.Add({B.EntryCm, B.ExitCm, B.SignedAngleRad});
}

TSharedRef<const FTourCircuitSurvey> BuildSilverstoneSurvey()
{
    const FLayout Course;
    TSharedRef<FTourCircuitSurvey> Out = MakeShared<FTourCircuitSurvey>();
    TArray<FSurveyRow3D> Rows;
    Rows.Reserve(Samples);
    for (const auto& Row : Survey)
    {
        Rows.Add({Row.X, Row.Y, 0.0, Row.HalfWidth, Row.LeftWall, Row.RightWall, 0.0});
    }
    static const TCHAR* BendNames[] = {
        TEXT("Abbey"), TEXT("Farm"), TEXT("Village"), TEXT("TheLoop"), TEXT("Aintree"),
        TEXT("Brooklands"), TEXT("Luffield"), TEXT("Woodcote"), TEXT("Copse"), TEXT("Maggotts1"),
        TEXT("Maggotts2"), TEXT("Becketts1"), TEXT("Becketts2"), TEXT("Chapel"), TEXT("Stowe"),
        TEXT("Vale"), TEXT("Club1"), TEXT("Club2")
    };
    TArray<FBendSpec> BendSpecs;
    BendSpecs.Reserve(Course.Bends.Num());
    for (int32 I = 0; I < Course.Bends.Num(); ++I)
    {
        FBendSpec Spec;
        Spec.Name = (I < UE_ARRAY_COUNT(BendNames)) ? FName(BendNames[I]) : NAME_None;
        Spec.EntryCm = Course.Bends[I].Entry;
        Spec.ExitCm = Course.Bends[I].Exit;
        Spec.SignedAngleRad = Course.Bends[I].SignedAngle;
        BendSpecs.Add(Spec);
    }
    Out->BuildFromRows(Rows, BendSpecs);
    Out->NominalHalfWidthCm = ATourTrack::HalfWidth;
    Out->FieldHeightCm = FieldHeight;
    Out->bHasFlatFallbackGround = true;
    Out->GroundFallbackBoundsCm = FBox2D(
        FVector2D(48000.0 - 201600.0, -160000.0),
        FVector2D(48000.0 + 201600.0, 160000.0));
    Out->OutOfWorldDropMarginCm = 300.0;
    Out->StartLineTransform = FTransform(FRotator::ZeroRotator, FVector(0.0, -ATourTrack::Radius, 0.0));
    return Out;
}
}

void ATourTrack::BuildCenterline(TArray<FVector>& OutPoints)
{
    BuildCenterline(OutPoints, TourTrackRegistry::ETourCircuitId::SilverstoneGP);
}

void ATourTrack::BuildCenterline(TArray<FVector>& OutPoints, TourTrackRegistry::ETourCircuitId Id)
{
    OutPoints = TourTrackRegistry::GetSurvey(Id)->Line;
}

bool ATourTrack::ProjectOnCircuit(const FVector& Position, double& Phase)
{
    return ProjectOnCircuit(Position, Phase, TourTrackRegistry::ETourCircuitId::SilverstoneGP);
}

bool ATourTrack::ProjectOnCircuit(const FVector& Position, double& Phase, TourTrackRegistry::ETourCircuitId Id)
{
    return TourTrackRegistry::GetSurvey(Id)->ProjectOnCircuit(Position, Phase);
}
