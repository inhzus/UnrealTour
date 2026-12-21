#include "TourGroundCheck.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "TourMode.h"
#include "Camera/CameraComponent.h"
#include "Track/CircuitLayout.h"
#include "Vehicle/TourCarBody.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "UnrealClient.h"

namespace
{
struct FGroundRun
{
    const TCHAR* Name;
    int32 Row, Side;
    double Across, Yaw=0, Kph=0, Drop=0;
};
// Across is measured from the painted edge. Positive means outward.
constexpr FGroundRun Runs[]={
    {TEXT("kerb1L"),250,-1,-80,18}, {TEXT("kerb1R"),150,1,-80,18},
    {TEXT("kerb2L"),250,-1,-34}, {TEXT("kerb2R"),150,1,-34},
    {TEXT("grassL"),690,-1,460}, {TEXT("grassR"),690,1,460},
    {TEXT("runoffL"),160,-1,550}, {TEXT("runoffR"),250,1,900},
    {TEXT("gravelL"),1050,-1,600}, {TEXT("gravelR"),1870,1,650},
    {TEXT("slowL"),690,-1,-130,36,18}, {TEXT("slowR"),690,1,-130,36,18},
    {TEXT("fastL"),250,-1,-255,12,130}, {TEXT("fastR"),150,1,-255,12,130},
    {TEXT("rejoinL"),690,-1,490,-25,70}, {TEXT("rejoinR"),690,1,490,-25,70},
    {TEXT("drop"),690,1,460,0,0,65}
};
FIntPoint Cell(FVector P) { return {FMath::FloorToInt32(P.X/500),FMath::FloorToInt32(P.Y/500)}; }
}

FTourGroundCheck::FTourGroundCheck(ATourDriver& InCar) : Car(InCar)
{
    Car.bInspect=true;
    Directory=FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir()/TEXT("Ground"));
    FParse::Value(FCommandLine::Get(),TEXT("TourOutput="),Directory,false);
    IFileManager::Get().MakeDirectory(*Directory,true);
    Csv.Reset(IFileManager::Get().CreateFileWriter(*(Directory/TEXT("wheels.csv"))));
    if (!Csv) { FPlatformMisc::RequestExitWithStatus(false,1); return; }
    static ANSICHAR Header[]="run,s,wheel,kmh,brake,steer,off,visible_cm,hit_cm,load_N,travel_cm,post_ground_cm,hub_cm,radius_cm,gap_cm,shadow,ao_depth_cm\n";
    Csv->Serialize(Header,sizeof(Header)-1);
    for (TActorIterator<ATourTrack> Track(Car.GetWorld()); Track; ++Track)
    {
        TInlineComponentArray<UProceduralMeshComponent*> Meshes(*Track);
        for (auto* Mesh : Meshes)
        {
            if (Mesh->GetFName()!=TEXT("Circuit")) continue;
            for (int32 S=0; S<Mesh->GetNumSections(); ++S)
            {
                auto* Part=Mesh->GetProcMeshSection(S);
                if (!Part || Part->ProcVertexBuffer.IsEmpty()) continue;
                // Paved strips, meadow and the six flat imported ground layers.
                if (S!=4 && S!=6 && !(S>=8 && Part->SectionLocalBox.Max.Z<0 &&
                    Part->SectionLocalBox.GetSize().Z<.001)) continue;
                const auto& Id=Part->ProcIndexBuffer;
                auto P=[&](int32 K){ return Part->ProcVertexBuffer[Id[K]].Position; };
                for (int32 K=0; K<Id.Num(); K+=3)
                {
                    FFace Face{P(K),P(K+1),P(K+2)};
                    FBox Box(ForceInit);
                    Box+=Face.A; Box+=Face.B; Box+=Face.C;
                    const FIntPoint Lo=Cell(Box.Min),Hi=Cell(Box.Max);
                    for (int32 X=Lo.X; X<=Hi.X; ++X)
                        for (int32 Y=Lo.Y; Y<=Hi.Y; ++Y) Cells.FindOrAdd({X,Y}).Add(Face);
                }
            }
        }
    }
}

double FTourGroundCheck::Height(FVector Point) const
{
    double Top=-999.;
    const auto* Faces=Cells.Find(Cell(Point));
    if (!Faces) return Top;
    for (const auto& F : *Faces)
    {
        const FVector AB=F.B-F.A, AC=F.C-F.A, AP=Point-F.A;
        const double D=(AB^AC).Z;
        if (FMath::Abs(D)<1.e-8) continue;
        const double U=(AP^AC).Z/D,V=(AB^AP).Z/D;
        if (U>=-1.e-7 && V>=-1.e-7 && U+V<=1.0000001)
            Top=FMath::Max(Top,F.A.Z+U*AB.Z+V*AC.Z);
    }
    return Top;
}

bool FTourGroundCheck::PositionCar(float Dt)
{
    if (!Csv) return false;
    static const TourCircuit::FLayout Track;
    if (Index<0 || Seconds>=1.5-1.e-5)
    {
        if (++Index>=UE_ARRAY_COUNT(Runs))
        {
            Csv->Close();
            Csv.Reset();
            UE_LOG(LogTemp,Display,TEXT("TOUR GROUND %s frames=%d errors=%d"),Errors?TEXT("FAIL"):TEXT("PASS"),Frame,Errors);
            FPlatformMisc::RequestExitWithStatus(false,Errors?1:0);
            return false;
        }
        Seconds=0;
        bShot=false;
        const auto& R=Runs[Index];
        const auto Start=Track.Offset(R.Row,R.Side*(Track.Width(R.Row)+R.Across),50.+R.Drop);
        const FRotator Heading=Track.Along(R.Row).Rotation()+FRotator(0,R.Side*R.Yaw,0);
        Car.Chase.Reset();
        Car.Steer=0;
        for (float& Spin : Car.Spin) Spin=0;
        Car.SetActorLocationAndRotation(Start,Heading,false,nullptr,ETeleportType::TeleportPhysics);
        Car.Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        Car.Chassis->SetPhysicsLinearVelocity(Heading.Vector()*(R.Kph/.036));
        Car.Azimuth=-90*R.Side;
        Car.Elevation=3.f;
        Car.Distance=900;
        Car.Camera->SetFieldOfView(38.f);
    }
    for (auto& Sample : Wheels) Sample=FSample{};
    Seconds+=Dt;
    ++Frame;
    return true;
}

void FTourGroundCheck::Drive(float& Input,float& Pedal,float& Brake) const
{
    const auto& R=Runs[Index];
    Input=R.Kph && Seconds>.23 ? -.25f*R.Side : 0;
    Pedal=R.Kph && Seconds<.25 ? .12f : 0;
    Brake=R.Kph && Seconds>.6 ? .55f : 0;
}

void FTourGroundCheck::Support(int32 I,FVector Point,double Load,double Travel)
{
    Wheels[I]={Point.Z,Load,Travel,Height(Point)};
}

void FTourGroundCheck::Measure(UWorld* World,ELevelTick,float)
{
    if (!Csv || Index<0 || Car.GetWorld()!=World) return;
    const auto& R=Runs[Index];
    if (!bShot && Seconds>=(R.Kph ? .52 : 1.36) && FApp::CanEverRender())
    {
        FScreenshotRequest::RequestScreenshot(Directory/(FString(R.Name)+TEXT(".png")),false,false);
        bShot=true;
    }
    const auto* AO=Car.Body->FindComponentByClass<UDecalComponent>();
    for (int32 I=0; I<4; ++I)
    {
        const auto& W=Wheels[I];
        const auto* Wheel=FindObject<UStaticMeshComponent>(Car.Body,*FString::Printf(TEXT("StaticWheel%d"),I));
        if (!Wheel || !Wheel->GetStaticMesh()) { ++Errors; continue; }
        const auto Hub=Wheel->GetComponentLocation();
        const double Radius=Wheel->GetStaticMesh()->GetBoundingBox().GetExtent().Z;
        const double Ground=Height(Hub),Gap=Hub.Z-Radius-Ground;
        const auto Patch=Car.Route.Project(FVector2D(Hub));
        const bool Off=Patch.Distance>TourCircuit::FLayout::Width(Patch.Edge);
        const double Depth=AO ? AO->GetComponentTransform().InverseTransformPosition({Hub.X,Hub.Y,Ground}).X : -999;
        const FString Row=FString::Printf(TEXT("%s,%.4f,%d,%.3f,%.2f,%.2f,%d,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.3f\n"),
            R.Name,Seconds,I,Car.Speed,Car.BrakeInput,Car.Steer,int32(Off),W.Visible,W.Ground,W.Load,W.Travel,Ground,
            Hub.Z,Radius,Gap,int32(Wheel->CastShadow),Depth);
        FTCHARToUTF8 Bytes(*Row);
        Csv->Serialize((void*)Bytes.Get(),Bytes.Length());
        if ((W.Ground!=-999 && FMath::Abs(W.Visible-W.Ground)>.05) ||
            (Seconds>1.25 && !R.Kph && (FMath::Abs(Gap)>.3 || W.Load<1000)) ||
            (R.Drop && Seconds<.2 && (W.Ground!=-999 || W.Load!=0 || Gap<10))) ++Errors;
    }
}
#endif
