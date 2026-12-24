#include "TourGroundCheck.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "TourMode.h"
#include "Camera/CameraComponent.h"
#include "Track/CircuitLayout.h"
#include "Vehicle/TourCarBody.h"
#include "Vehicle/TourSuspension.h"
#include "Vehicle/Physics/TourContact.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "UnrealClient.h"

namespace
{
struct FGroundRun
{
    const TCHAR* Name;
    int32 Row, Side;
    double Across, Yaw=0, Kph=0, Drop=0, Duration=1.5;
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
    {TEXT("pavedRejoinL"),160,-1,620,-25,75}, {TEXT("pavedRejoinR"),250,1,870,-27,75},
    {TEXT("sandRejoinL"),1050,-1,640,-28,70}, {TEXT("sandRejoinR"),1870,1,640,-28,70},
    {TEXT("cross300L"),250,-1,-400,90,300,0,.2}, {TEXT("cross300R"),150,1,-400,90,300,0,.2},
    {TEXT("cross350L"),250,-1,-400,90,350,0,.2}, {TEXT("cross350R"),150,1,-400,90,350,0,.2},
    {TEXT("drop"),690,1,460,0,0,65}
};
FIntPoint Cell(FVector P) { return {FMath::FloorToInt32(P.X/500),FMath::FloorToInt32(P.Y/500)}; }

struct FDropReference
{
    double Landing[4]={},Impulse[4]={};
    FDropReference(double Gravity,FVector Inertia,int32 Hz)
    {
        const double H=1./Hz;
        TourContact::FBody State{{0.,0.,1.15},FVector::ZeroVector,FVector::ZeroVector,FQuat::Identity,Inertia,Gravity};
        TourUltra::FBattery Pack;
        for (int32 J=0; J<Hz/2; ++J)
        {
            TourContact::FResult R;
            TourContact::Solve(State,{},Pack,H,1,[](FVector,double& Beyond){Beyond=460.; return -.05;},
                [](int32,double,const auto&,const auto&,const auto&){},R);
            for (int32 I=0; I<4; ++I)
            {
                const double N=R.Tires[I].LoadN;
                const double T=(J+.5)*H;
                if (N>0. && !Landing[I]) Landing[I]=T;
                if (Landing[I] && T-Landing[I]<.05-1.e-7) Impulse[I]+=N*H;
            }
            State.Advance(R.Force,R.Torque,H);
        }
    }
};
}

FTourGroundCheck::FTourGroundCheck(ATourDriver& InCar) : Car(InCar)
{
    Car.bInspect=true;
    Directory=FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir()/TEXT("Ground"));
    FParse::Value(FCommandLine::Get(),TEXT("TourOutput="),Directory,false);
    IFileManager::Get().MakeDirectory(*Directory,true);
    Csv.Reset(IFileManager::Get().CreateFileWriter(*(Directory/TEXT("wheels.csv"))));
    if (!Csv) { FPlatformMisc::RequestExitWithStatus(false,1); return; }
    static ANSICHAR Header[]="run,s,wheel,kmh,brake,steer,off,visible_cm,hit_cm,load_N,travel_cm,post_ground_cm,hub_cm,radius_cm,gap_cm,shadow,ao_depth_cm,rays,fraction,peak_cm,pose_cm\n";
    Csv->Serialize(Header,sizeof(Header)-1);
    if (Car.Circuit)
    {
        TInlineComponentArray<UProceduralMeshComponent*> Meshes(Car.Circuit.Get());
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
        CheckSampling();
    }
    else ++Errors;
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

void FTourGroundCheck::CheckSampling()
{
    const TourCircuit::FLayout Track;
    int32 Samples=0, Mismatches=0;
    auto Check=[&](FVector P)
    {
        FHitResult Hit;
        ++Samples;
        const double Z=Height(P);
        if (!Car.Circuit->TraceGround(Hit,P,62.) || FMath::Abs(Hit.ImpactPoint.Z-Z)>.05)
        {
            if (++Mismatches<=3)
                UE_LOG(LogTemp,Warning,TEXT("TOUR surface mismatch at %s visible %.4f hit %.4f"),*P.ToString(),Z,Hit.ImpactPoint.Z);
        }
        return Hit.ImpactPoint.Z;
    };
    // Shared row and triangle edges, including the start/finish wrap.
    for (int32 I=0; I<TourCircuit::Samples; ++I)
    {
        Check(Track.Offset(I,0,50));
        for (int32 S : {-1,1})
            for (double Across : {0.,15.,34.,60.,84.,103.,117.,191.,196.,206.9,207.1})
                Check(Track.Offset(I,S*(Track.Width(I)+Across),50));
    }
    // Sweep the identical path with 32 frame phases on each side. Compare
    // excess vertical impulse above static load against independent 5 mm steps.
    for (int32 Kph : {300,350})
        for (int32 Hz : {30,60,120})
            for (double Angle : {15.,90.})
            {
                const double Step=Kph/(.036*Hz);
                int32 Skips=0, Frames=0, Rays=0;
                double MaxImpulseError=0., MaxTravelError=0., Cost=0.;
                for (int32 S : {-1,1})
                {
                    const int32 I=S<0 ? 250 : 150;
                    const auto Origin=Track.Offset(I,S*(Track.Width(I)+51.),50);
                    const auto Direction=Track.Along(I).RotateAngleAxis(S*Angle,FVector::UpVector);
                    const double Extent=145./FMath::Sin(FMath::DegreesToRadians(Angle));
                    const double Speed=Kph/.036;
                    double Reference=0., Crest=0.;
                    for (double D=-Extent; D<Extent; D+=.5)
                    {
                        const double Dx=FMath::Min(.5,Extent-D);
                        const double Z=Check(Origin+(D+Dx*.5)*Direction);
                        Reference+=Z*510.*Dx/Speed;
                        Crest=FMath::Max(Crest,Z);
                    }
                    if (Reference<=0 || Crest<3.9) { ++Errors; continue; }
                    const double Start=FPlatformTime::Seconds();
                    for (int32 Phase=0; Phase<32; ++Phase)
                    {
                        double Peak=0.,Impulse=0.;
                        for (double D=-Extent-Step*Phase/32.; D<Extent; D+=Step)
                        {
                            const double From=FMath::Max(D,-Extent);
                            const double Dx=FMath::Min(D+Step,Extent)-From;
                            TourDrive::FWheelStep Wheel;
                            Wheel.Integrate(Car.Circuit,Origin+From*Direction,Dx*Direction,3200.,0.,
                                [&](FVector,float Travel,double)
                                {
                                    Peak=FMath::Max(Peak,double(Travel));
                                    return FVector2D(100.,-50.);
                                });
                            if (!FMath::IsNearlyEqual(Wheel.Fraction,1.) ||
                                !FVector2D(Wheel.Force).Equals({100.,-50.},.001)) ++Errors;
                            Impulse+=(Wheel.Force.Z-3200.)*Dx/Speed;
                            ++Frames;
                            Rays+=Wheel.Count;
                        }
                        MaxImpulseError=FMath::Max(MaxImpulseError,FMath::Abs(Impulse/Reference-1.));
                        MaxTravelError=FMath::Max(MaxTravelError,FMath::Abs(Peak-Crest));
                        if (Peak<.01) ++Skips;
                    }
                    Cost+=FPlatformTime::Seconds()-Start;
                    // Even over the crest, a mount 70 cm up has no support.
                    TourDrive::FWheelStep Air;
                    Air.Integrate(Car.Circuit,Origin+FVector(0,0,20)-Direction*Step*.5,Step*Direction,3200.,0.,
                        [](FVector,float,double){return FVector2D(100.,-50.);});
                    if (Air.Fraction!=0. || !Air.Force.IsZero()) ++Errors;
                }
                if (Skips || MaxImpulseError>.02 || MaxTravelError>.25) ++Errors;
                UE_LOG(LogTemp,Display,TEXT("TOUR sampling kph=%d hz=%d angle=%.0f skipped=%d/64 impulseErrorPct=%.3f crestErrorCm=%.3f raysPerWheel=%.1f usPerWheel=%.3f"),
                    Kph,Hz,Angle,Skips,MaxImpulseError*100.,MaxTravelError,double(Rays)/Frames,Cost*1.e6/Frames);
            }
    // Separate diagnostic, using the production sweep and real collision.
    // Hold one mount fixed vertically to isolate sampling from body motion.
    // Keep the full stall interval even if both ends lie outside the kerb.
    if (FParse::Param(FCommandLine::Get(),TEXT("TourC4")))
    {
        FString Report=TEXT("kph,angle,side,hz,stall_ms,phase,rays,hit,peak_cm,ref_cm,positive_Ns,ref_Ns\n");
        int32 Cases=0, Misses=0, Outside=0;
        for (int32 Speed : {300,350})
        for (int32 Angle : {15,90})
        for (int32 Side : {-1,1})
        {
            const int32 Row=Side<0 ? 250 : 150;
            const FVector Edge=Track.Offset(Row,Side*Track.Width(Row),50);
            const FVector Dir=Track.Along(Row).RotateAngleAxis(Side*Angle,FVector::UpVector);
            const double V=Speed/.036, End=145./(V*FMath::Sin(FMath::DegreesToRadians(double(Angle))));
            const double Scale=TourContact::Ratio;
            const double Static=TourUltra::FSpec::Mass*9.81*.25;
            double Ref=0., Crest=0.;
            for (double T=-.005; T<End; T+=.5/V)
            {
                const double Z=FMath::Max(0.,Height(Edge+Dir*(T*V+.25)));
                Ref+=Z*510.*Scale*.5/V;
                Crest=FMath::Max(Crest,Z);
            }
            for (int32 Hz : {30,60,120})
            for (int32 Stall : {0,50,100,200})
            for (int32 Phase=0; Phase<32; ++Phase)
            {
                double Peak=0., Positive=0.;
                int32 Rays=0;
                const double Shift=Phase/3840.;
                const double Start=-Stall*.0005;
                double T=Start-1./Hz;
                for (int32 TickIndex=0; T<End+Shift; ++TickIndex)
                {
                    const double Dt=TickIndex==1 && Stall ? Stall*.001 : 1./Hz;
                    // A stationary vertical mount over the real collision mesh.
                    // Preserve the entire frame. Split it as Chaos now does.
                    const int32 Steps=FMath::CeilToInt32(Dt*120.-1.e-8);
                    for (int32 K=0; K<Steps; ++K)
                    {
                        TourContact::FBody Rig{(Edge+Dir*((T-Shift+K*Dt/Steps)*V))*.01,
                            Dir*(V*.01),FVector::ZeroVector,FQuat::Identity,FVector::OneVector,0.};
                        const double H=Dt/(Steps*TourContact::Intervals);
                        for (int32 J=0; J<TourContact::Intervals; ++J)
                        {
                            FHitResult Hit;
                            float Travel;
                            if (!TourDrive::SampleWheel(Car.Circuit,100.*(Rig.X+Rig.V*((J+.5)*H)),Hit,Travel)) continue;
                            Peak=FMath::Max(Peak,double(Travel));
                            Positive+=FMath::Max(0.,TourContact::LoadN(Static,Travel*.01,0.)-Static)*H;
                        }
                    }
                    Rays=FMath::Max(Rays,TourContact::Intervals);
                    T+=Dt;
                }
                ++Cases;
                if (Peak<.01) ++Misses;
                if (FMath::Abs(Peak-Crest)>.5 || FMath::Abs(Positive-Ref)>FMath::Max(5.,.05*Ref)) ++Outside;
                Report+=FString::Printf(TEXT("%d,%d,%d,%d,%d,%d,%d,%d,%.5f,%.5f,%.5f,%.5f\n"),
                    Speed,Angle,Side,Hz,Stall,Phase,Rays,int32(Peak>=.01),Peak,Crest,Positive,Ref);
            }
        }
        const bool Saved=FFileHelper::SaveStringToFile(Report,*(Directory/TEXT("sweep.csv")),
            FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        if (!Saved || Cases!=3072 || Misses || Outside) ++Errors;
        UE_LOG(LogTemp,Display,TEXT("TOUR C4 fixed mount cases=%d misses=%d outsideTolerance=%d"),Cases,Misses,Outside);
    }
    // Half this 160 cm step is over the apron. The field is beyond droop.
    // Neither the spring nor tire demand may be applied for the full frame.
    TourDrive::FWheelStep Half;
    Half.Integrate(Car.Circuit,Track.Offset(690,Track.Width(690)+127.,60.),Track.Right(690)*160.,5600.,0.,
        [](FVector,float,double){return FVector2D(100.,-50.);});
    if (Half.Fraction!=.5 || !Half.Force.Equals(FVector(50.,-25.,250.),.01)) ++Errors;
    // Find a real barrier cap which does block a normal chassis ray. A wheel
    // above it must remain unsupported when the road is beyond full extension.
    auto* Wall=FindObject<UProceduralMeshComponent>(Car.Circuit,TEXT("Armco"));
    bool bRejected=false;
    if (Wall)
    {
        auto* Part=Wall->GetProcMeshSection(0);
        if (Part)
            for (int32 I=0; I<Part->ProcIndexBuffer.Num() && !bRejected; I+=3)
            {
                FVector P=FVector::ZeroVector;
                for (int32 J=0; J<3; ++J) P+=Part->ProcVertexBuffer[Part->ProcIndexBuffer[I+J]].Position/3.;
                if (P.Z<55.) continue;
                FHitResult Hit;
                P.Z+=40.;
                float Travel;
                if (Wall->LineTraceComponent(Hit,P,P-FVector(0,0,62),FCollisionQueryParams::DefaultQueryParam))
                    bRejected=!TourDrive::SampleWheel(Car.Circuit,P,Hit,Travel) && Travel==-12;
            }
    }
    FHitResult Hit;
    float Travel;
    if (!bRejected || TourDrive::SampleWheel(Car.Circuit,Track.Offset(0,0,63),Hit,Travel) || Travel!=-12) ++Errors;
    UE_LOG(LogTemp,Display,TEXT("TOUR seams and crossings samples=%d mismatches=%d wallRejected=%d"),Samples,Mismatches,int32(bRejected));
    Errors+=Mismatches;
}

bool FTourGroundCheck::PositionCar(float Dt)
{
    if (!Csv) return false;
    static const TourCircuit::FLayout Track;
    if (Index<0 || Seconds>=Runs[Index].Duration-1.e-5)
    {
        if (Index>=0 && Runs[Index].Kph>=300 && Crossed!=15)
        {
            UE_LOG(LogTemp,Warning,TEXT("TOUR ground kerb crossing missing run=%s kph=%.0f crossed=%d"),
                Runs[Index].Name,Runs[Index].Kph,Crossed);
            ++Errors;
        }
        Crossed=0;
        if (++Index>=UE_ARRAY_COUNT(Runs))
        {
            double Worst=0.,Window=0.;
            for (int32 I=0; I<Times.Num(); ++I)
            {
                Window+=Times[I];
                if (I>=8) Window-=Times[I-8];
                Worst=FMath::Max(Worst,Window);
            }
            Times.Sort();
            if (!Times.IsEmpty())
            {
                const double P99=Times[FMath::CeilToInt32(.99*Times.Num())-1];
                UE_LOG(LogTemp,Display,TEXT("TOUR contact cost steps=%d evaluations=%d p99_us=%.3f max_us=%.3f worst8_us=%.3f"),
                    Times.Num(),4*TourContact::Intervals,P99,Times.Last(),Worst);
                if (P99>750. || Worst>6000.) ++Errors;
            }
            else ++Errors;
            // Independent ballistic descent to the droop stop. The grass is
            // 5 cm below the road. Integrate the first 50 ms after recontact.
            const double Expected=FMath::Sqrt(2.*.58/(-Car.GetWorld()->GetGravityZ()*.01));
            const FVector Inertia=Car.Chassis->GetInertiaTensor()*.0001;
            const FDropReference Low(Car.GetWorld()->GetGravityZ()*.01,Inertia,7680);
            const FDropReference Fine(Car.GetWorld()->GetGravityZ()*.01,Inertia,15360);
            for (int32 I=0; I<4; ++I)
            {
                UE_LOG(LogTemp,Display,TEXT("TOUR drop tire=%d impact=%.7f ballistic=%.7f ref=%.7f first50_Ns=%.4f ref_Ns=%.4f coarse_Ns=%.4f"),
                    I,Land[I],Expected,Fine.Landing[I],Ns[I],Fine.Impulse[I],Low.Impulse[I]);
                if (FMath::Abs(Land[I]-Expected)>1./120. || FMath::Abs(Land[I]-Fine.Landing[I])>1./120. ||
                    FMath::Abs(Ns[I]-Fine.Impulse[I])>.10*Fine.Impulse[I] || Ns[I]<=0. ||
                    FMath::Abs(Low.Impulse[I]-Fine.Impulse[I])>=.01*Fine.Impulse[I]) ++Errors;
            }
            if (!Csv->Close()) ++Errors;
            Csv.Reset();
            UE_LOG(LogTemp,Display,TEXT("TOUR GROUND %s frames=%d errors=%d"),Errors?TEXT("FAIL"):TEXT("PASS"),Frame,Errors);
            FPlatformMisc::RequestExitWithStatus(false,Errors?1:0);
            return false;
        }
        Seconds=0;
        Clock=0.;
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

void FTourGroundCheck::Support(int32 I,FVector Point,double Travel)
{
    auto& W=Wheels[I];
    W.Ground=Point.Z;
    W.Visible=Height(Point);
    W.Travel=Travel;
    W.Peak=FMath::Max(W.Peak,Travel);
    if (Point.Z>3.) Crossed|=1<<I;
    if (FMath::Abs(W.Visible-W.Ground)>.05 || FMath::Abs(Travel)>12.001)
    {
        UE_LOG(LogTemp,Warning,TEXT("TOUR ground support error run=%s wheel=%d visible=%.4f ground=%.4f travel=%.4f t=%.3f point=%s"),
            Index>=0?Runs[Index].Name:TEXT("?"),I,W.Visible,W.Ground,Travel,Seconds,*Point.ToString());
        ++Errors;
    }
}

void FTourGroundCheck::StepResult(int32 I,int32 Count,double Fraction,double Load)
{
    auto& W=Wheels[I];
    W.Count=Count;
    W.Fraction=Fraction;
    W.Load=Load;
}

void FTourGroundCheck::Outer(double Dt,double Us,bool Invalid,int32 Substeps,const double* Normal)
{
    if (Invalid || Dt>1./120.+1.e-7)
    {
        UE_LOG(LogTemp,Warning,TEXT("TOUR ground outer error run=%s invalid=%d dt=%.6f"),
            Index>=0?Runs[Index].Name:TEXT("?"),int32(Invalid),Dt);
        ++Errors;
    }
    Times.Add(Us);
    const int32 Steps=FMath::Clamp(Substeps,1,TourContact::MaxSubsteps);
    const double H=Dt/Steps;
    if (Runs[Index].Drop)
        for (int32 J=0; J<Steps; ++J)
            for (int32 I=0; I<4; ++I)
            {
                const double N=Normal[J*4+I];
                const double T=Clock+(J+.5)*H;
                if (N>0. && !Land[I]) Land[I]=T;
                if (Land[I] && T-Land[I]<.05-1.e-7) Ns[I]+=N*H;
            }
    Clock+=Dt;
}

void FTourGroundCheck::Measure(UWorld* World,ELevelTick,float)
{
    if (!Csv || Index<0 || Car.GetWorld()!=World) return;
    const auto& R=Runs[Index];
    if (!bShot && Seconds>=(R.Kph>=300 ? .05 : R.Kph ? .52 : 1.36) && FApp::CanEverRender())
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
        const double PoseTravel=Hub.Z-Car.GetActorTransform().TransformPosition(Car.Body->Layout().Axle(I)).Z+50.-Car.Body->Layout().Radius;
        const FString Row=FString::Printf(TEXT("%s,%.4f,%d,%.3f,%.2f,%.2f,%d,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.3f,%d,%.4f,%.4f,%.4f\n"),
            R.Name,Seconds,I,Car.Speed,Car.BrakeInput,Car.Steer,int32(Off),W.Visible,W.Ground,W.Load,W.Travel,Ground,
            Hub.Z,Radius,Gap,int32(Wheel->CastShadow),Depth,W.Count,W.Fraction,W.Peak,PoseTravel);
        FTCHARToUTF8 Bytes(*Row);
        Csv->Serialize((void*)Bytes.Get(),Bytes.Length());
        if (W.Count<1 || W.Count>40 || FMath::Abs(PoseTravel)>12.001 || Gap<-.3 ||
            (!R.Drop && (W.Ground==-999 || FMath::Abs(Gap)>.3)) ||
            (Seconds>1.25 && !R.Kph && (FMath::Abs(Gap)>.3 || W.Load<1000)) ||
            (R.Drop && Seconds<.2 && (W.Ground!=-999 || W.Load!=0 || Gap<10 || PoseTravel> -11.9))) ++Errors;
    }
}
#endif
