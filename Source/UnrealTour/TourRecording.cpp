#include "TourMode.h"
#include "Components/BoxComponent.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "UnrealClient.h"

void ATourDriver::NotifyHit(UPrimitiveComponent* MyComp, AActor* Other, UPrimitiveComponent* OtherComp,
    bool bSelfMoved, FVector Location, FVector Normal, FVector Impulse, const FHitResult& Hit)
{
    Super::NotifyHit(MyComp,Other,OtherComp,bSelfMoved,Location,Normal,Impulse,Hit);
    if (ManualLog.File && MyComp==Chassis && OtherComp && OtherComp->GetFName()==TEXT("Armco"))
    {
        // Collapse a continuous scrape into one incident.
        if (Time-ManualLog.LastContact>.25)
        {
            ++ManualLog.Hits;
            ManualLog.Impact=Hit.ImpactPoint;
            RecordManual(TEXT("wall"));
        }
        ManualLog.LastContact=Time;
    }
    if (bAutoDrive && MyComp==Chassis)
    {
        ++Collisions;
        UE_LOG(LogTemp,Warning,TEXT("TOUR AI chassis hit %s at %.3f s"),*GetNameSafe(OtherComp),Time);
    }
}

void ATourDriver::StartRecording()
{
    Chassis->SetNotifyRigidBodyCollision(true);
    const TCHAR* Args=FCommandLine::Get();
    if (!FParse::Value(Args,TEXT("TourOutput="),AutoOutput,false)) return;
    FPaths::NormalizeDirectoryName(AutoOutput);
    FString Stations;
    if (FParse::Value(Args,TEXT("TourShots="),Stations,false))
    {
        TArray<FString> Parts;
        Stations.ParseIntoArray(Parts,TEXT(","));
        for (const auto& Part : Parts) CaptureStations.Add(FCString::Atoi(*Part));
        CaptureStations.Sort();
    }

    Telemetry.Reset(IFileManager::Get().CreateFileWriter(*(AutoOutput/TEXT("telemetry.csv")),FILEWRITE_AllowRead));
    if (!Telemetry)
    {
        UE_LOG(LogTemp,Error,TEXT("TOUR AI FAIL cannot create telemetry in %s"),*AutoOutput);
        FPlatformMisc::RequestExitWithStatus(false,1);
        return;
    }
    static ANSICHAR Header[]="time_s,dt_ms,wall_ms,lap,station_m,offset_m,x_m,y_m,yaw_deg,yaw_rate_deg_s,"
        "target_kph,speed_kph,throttle,brake,steer,front_deg,contacts,peak_abs_slip_deg,"
        "lap_valid,completed,last_lap_s,max_error_m,max_kph,contact_loss_frames,chassis_hits,recovery_required,capture_m\n";
    Telemetry->Serialize(Header,sizeof(Header)-1);
}

void ATourDriver::RecordFrame(float Dt, const TourDrive::FProjection& Road, int32 Contacts, double MaxSlip, bool NeedsReset)
{
    const double Now=FPlatformTime::Seconds();
    const double WallMs=PreviousWallTime ? (Now-PreviousWallTime)*1000. : 0.;
    PreviousWallTime=Now;
    int32 Capture=-1;
    if (Lap.Count==0 && !CaptureStations.IsEmpty() && Road.Along>=100.*CaptureStations[0])
    {
        Capture=CaptureStations[0];
        CaptureStations.RemoveAt(0);
        FScreenshotRequest::RequestScreenshot(AutoOutput/FString::Printf(TEXT("station-%04dm.png"),Capture),false,false);
    }
    const FVector P=GetActorLocation();
    const double Offset=FVector2D::CrossProduct(Road.Tangent,FVector2D(P)-Road.Point);
    // State at the beginning of the step, followed by the controls driving that step.
    const FString Row=FString::Printf(TEXT("%.6f,%.4f,%.4f,%d,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,")
        TEXT("%.3f,%.3f,%.5f,%.5f,%.5f,%.4f,%d,%.4f,%d,%d,%.5f,%.4f,%.3f,%d,%d,%d,%d\n"),
        Time-Dt,Dt*1000.,WallMs,Lap.Count+1,Road.Along*.01,Offset*.01,P.X*.01,P.Y*.01,
        GetActorRotation().Yaw,Chassis->GetPhysicsAngularVelocityInDegrees().Z,TargetSpeed,Speed,
        ThrottleInput,BrakeInput,SteeringInput,Steer,Contacts,FMath::RadiansToDegrees(MaxSlip),
        int32(Lap.bValid),Lap.Count,Lap.Last,MaxDeviation*.01,PeakSpeed,LostContactFrames,Collisions,int32(NeedsReset),Capture);
    FTCHARToUTF8 Bytes(*Row);
    Telemetry->Serialize((void*)Bytes.Get(),Bytes.Length());
    if (++Ticks%60==0) Telemetry->Flush();
}
