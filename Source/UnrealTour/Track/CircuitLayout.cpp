#include "CircuitLayout.h"
#include "CircuitElevation.h"
#include "CircuitScenery.h"
#include "TourTrackRegistry.h"

namespace TourCircuit
{
struct FSurveyRow { double X,Y,HalfWidth,LeftWall,RightWall,Z,CamberRad; };
static constexpr FSurveyRow SilverstoneSurveyRows[] = {
#include "Silverstone.inl"
};
static_assert(UE_ARRAY_COUNT(SilverstoneSurveyRows)==Samples);

double FLayout::Width(int32 I) { return SilverstoneSurveyRows[(I+Samples)%Samples].HalfWidth; }
double FLayout::Wall(int32 I,int32 Side)
{
    const auto& Row=SilverstoneSurveyRows[(I+Samples)%Samples];
    return Side ? Row.RightWall : Row.LeftWall;
}
double FLayout::Camber(int32 I) { return SilverstoneSurveyRows[(I+Samples)%Samples].CamberRad; }

double FLayout::SurfaceZ(int32 I, double Y) const
{
    const auto& Row = SilverstoneSurveyRows[(I + Samples) % Samples];
    const double ClampedY = FMath::Clamp(Y, -(Row.HalfWidth + 215.0), Row.HalfWidth + 215.0);
    const double BankZ = -ClampedY * FMath::Tan(Row.CamberRad);
    const double Norm = Row.HalfWidth > 1e-3 ? FMath::Abs(Y) / Row.HalfWidth : 1.0;
    const double CrownZ = RoadCrownCm(Norm, Row.CamberRad);
    return Row.Z + BankZ + CrownZ;
}

FLayout::FLayout()
{
    Spacing=589100./Samples;
    Line.Reserve(Samples);
    HalfWidths.Reserve(Samples);
    LeftWalls.Reserve(Samples);
    RightWalls.Reserve(Samples);
    CamberRad.Reserve(Samples);
    for (const auto& Row : SilverstoneSurveyRows)
    {
        const FVector P(Row.X,Row.Y,Row.Z);
        Line.Add(P);
        HalfWidths.Add(Row.HalfWidth);
        LeftWalls.Add(Row.LeftWall);
        RightWalls.Add(Row.RightWall);
        CamberRad.Add(Row.CamberRad);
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
    for (const auto& Row : SilverstoneSurveyRows)
    {
        Rows.Add({Row.X, Row.Y, Row.Z, Row.HalfWidth, Row.LeftWall, Row.RightWall, Row.CamberRad});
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
    Out->bHasFlatFallbackGround = false;
    Out->GroundFallbackBoundsCm = FBox2D(
        FVector2D(48000.0 - 201600.0, -160000.0),
        FVector2D(48000.0 + 201600.0, 160000.0));
    Out->OutOfWorldDropMarginCm = 600.0;
    // Populate lock-free 3D elevation fallback grid for 960 Hz Chaos FTourTiles
    // using the exact same single-source-of-truth Silverstone 3D elevation field.
    {
        FElevationFallbackGrid& Grid = Out->ElevationFallback;
        Grid.BoundsCm = Out->GroundFallbackBoundsCm;
        Grid.CellCm = 1600.0;
        const FVector2D Size = Grid.BoundsCm.GetSize();
        Grid.NX = FMath::CeilToInt(Size.X / Grid.CellCm) + 1;
        Grid.NY = FMath::CeilToInt(Size.Y / Grid.CellCm) + 1;
        Grid.HeightsCm.SetNumUninitialized(Grid.NX * Grid.NY);
        for (int32 Iy = 0; Iy < Grid.NY; ++Iy)
        {
            const double Y = Grid.BoundsCm.Min.Y + Iy * Grid.CellCm;
            for (int32 Ix = 0; Ix < Grid.NX; ++Ix)
            {
                const double X = Grid.BoundsCm.Min.X + Ix * Grid.CellCm;
                Grid.HeightsCm[Iy * Grid.NX + Ix] = static_cast<float>(FallbackGroundHeightCm(X, Y));
            }
        }
    }
    Out->StartLineTransform = FTransform(FRotator::ZeroRotator, FVector(0.0, -ATourTrack::Radius, 0.0));
    // Authoritative Silverstone GP FIA standing-start painted grid box specification
    // (shared 1:1 by CircuitRoad painted markings and TourRaceSession / ATourDriver spawns).
    Out->StartingGrid.MaxBoxes = 20;
    Out->StartingGrid.FirstBoxStationCm = -1200.0;
    Out->StartingGrid.LongitudinalStepCm = 800.0;
    Out->StartingGrid.LateralOffsetCm = 347.0;
    Out->StartingGrid.PoleSide = -1;
    Out->StartingGrid.BoxWidthCm = 268.0;
    Out->StartingGrid.LineThicknessCm = 12.0;
    Out->StartingGrid.SideArmLengthCm = 180.0;
    Out->StartingGrid.FrontClearanceCm = 14.0;

    // Authoritative FIA Silverstone GP data-driven drainage & pooling zones (flat airfield profile):
    // Brooklands (lowest basin Z=-1.53 m), Vale/Club basin (Z=-0.32 m), Hangar flat sheet-flow,
    // Abbey braking/apex film, and Stowe downhill right-banked inner gutter.
    Out->DrainageZones = {
        {  225.0,  345.0, 0.35f, 0.85f, 0.72f, 4.4f, 1.00f }, // Abbey
        { 1760.0, 1940.0, 0.15f, 0.85f, 0.50f, 7.6f, 0.95f }, // Brooklands lowest basin
        { 4150.0, 4800.0, 0.12f, 0.88f, 0.76f, 4.0f, 1.00f }, // Hangar Straight flat
        { 4800.0, 5060.0, 0.45f, 0.92f, 0.56f, 6.8f, 0.96f }, // Stowe downhill braking/inner gutter
        { 5355.0, 5725.0, 0.15f, 0.85f, 0.58f, 6.4f, 0.95f }, // Vale / Club basin
    };

    // Audio 1.3 read-only 1D AcousticZones: Silverstone Wing pit wall & covered grandstands (zero geometry changes).
    Out->AcousticZones = {
        { 5620.0, 5891.0, EAcousticZoneKind::ConcretePitWall, +1, 0.12f, 10.0f, 2.8f, 0.050f, 0.120f }, // Hamilton Straight South / Wing pit wall
        {    0.0,  260.0, EAcousticZoneKind::ConcretePitWall, +1, 0.12f, 10.0f, 2.8f, 0.050f, 0.120f }, // Hamilton Straight North / Wing pit wall
        {  260.0,  460.0, EAcousticZoneKind::Grandstand,      -1, 0.10f,  9.0f, 0.0f, 0.060f, 0.130f }, // Abbey grandstands
        { 2460.0, 2920.0, EAcousticZoneKind::Grandstand,      -1, 0.11f,  9.5f, 0.0f, 0.060f, 0.130f }, // Luffield / Woodcote grandstands
        { 2940.0, 3240.0, EAcousticZoneKind::Grandstand,      -1, 0.10f,  9.0f, 0.0f, 0.060f, 0.130f }, // Copse grandstands
        { 5380.0, 5620.0, EAcousticZoneKind::Grandstand,      -1, 0.11f,  9.5f, 0.0f, 0.060f, 0.130f }, // Club corner covered grandstands
    };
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
