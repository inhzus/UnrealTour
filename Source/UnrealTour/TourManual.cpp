#include "TourManual.h"
#include "TourMode.h"
#include "Vehicle/Physics/TourBrakePlanner.h"
#include "Components/BoxComponent.h"
#include "Track/CircuitLayout.h"
#include "HAL/FileManager.h"
#include "Misc/App.h"

namespace TourDrive
{
static const TArray<TourCircuit::FBend>& Turns()
{
    static const TourCircuit::FLayout Track;
    return Track.Bends;
}

void FBrakeCue::Update(double Station,double Length,double OffsetM,double V,double Grip,double Accel,
    const TourBrakePlanner::FBrakeEnvelope* VehicleEnv,const FBrakeCueConfig& Config,
    const TourBrakePlanner::FRouteBrakePlan* SharedPlan,
    const TArray<TourBrakePlanner::FBendWindow>* CircuitBends)
{
    const int32 Previous=bBrake ? Turn : 0;
    *this={};
    if (V<3. || Grip<1.) return;
    if (SharedPlan && SharedPlan->IsValid() && Config.RacingLineHalfWidthM > 0.)
    {
        // Pillar 1: use circuit-agnostic active bends stored in SharedPlan->Bends (or explicit CircuitBends).
        const TArray<TourBrakePlanner::FBendWindow>& ActiveBends =
            (CircuitBends && !CircuitBends->IsEmpty()) ? *CircuitBends : SharedPlan->Bends;
        if (ActiveBends.IsEmpty()) return;
        const double PlanMu = FMath::Max(.1, SharedPlan->Envelope.Mu);
        const double LiveMu = FMath::Clamp(Grip / 9.81, .35, 1.85);
        const double LiveGripScale = FMath::Clamp(LiveMu / PlanMu, .35, 1.25);
        const TourBrakePlanner::FBrakeCueQuery Q = TourBrakePlanner::EvaluateRouteBrakeCue(
            *SharedPlan, Station * .01, OffsetM, V, Accel, Config.ReactionTimeS,
            LiveGripScale, Config.LateralUse, Config.BrakeUse, ActiveBends, Previous);
        Turn = Q.Turn;
        bRight = Q.bRight;
        bBrake = Q.bBrake;
        TargetKph = Q.TargetKph;
        MarginM = Q.MarginM;
        DistanceToCornerM = Q.DistanceToCornerM;
        BrakePointStationM = Q.BrakePointStationM;
        ApexStationM = Q.ApexStationM;
        PrepareHorizonM = Q.PrepareHorizonM;
        bSharedPlanActive = true;
        return;
    }
    const double ReactionS=VehicleEnv ? Config.ReactionTimeS : Config.LegacyReactionTimeS;
    const double Approach=V+ReactionS*FMath::Max(0.,Accel);
    TourBrakePlanner::FBrakeEnvelope Env=VehicleEnv ? *VehicleEnv : TourBrakePlanner::FBrakeEnvelope::GT3Race();
    Env.Mu=FMath::Clamp(Grip/9.81,.5,1.65);
    Env.LateralUse=VehicleEnv ? Config.LateralUse : Config.LegacyLateralUse;
    Env.BrakeUse=VehicleEnv ? Config.BrakeUse : Config.LegacyBrakeUse;
    Env.ReactionTimeS=ReactionS;
    if (!VehicleEnv)
    {
        // Legacy stateless callers without vehicle aero keep conservative zero-aero fallback.
        Env.BaseClA=0.; Env.BrakeDeltaClA=0.; Env.BaseCdA=0.; Env.BrakeDeltaCdA=0.;
    }
    const double HorizonM = VehicleEnv
        ? FMath::Clamp(TourBrakePlanner::BrakeCueCalibration::PrepareTimeHorizonS * V,
            TourBrakePlanner::BrakeCueCalibration::PrepareHorizonMinM,
            TourBrakePlanner::BrakeCueCalibration::PrepareHorizonMaxM)
        : FMath::Max(90., 3. * V);
    const bool bUseExplicitBends = CircuitBends && !CircuitBends->IsEmpty();
    const int32 BendCount = bUseExplicitBends ? CircuitBends->Num() : Turns().Num();
    double Best=TNumericLimits<double>::Max();
    for (int32 I=0; I<BendCount; ++I)
    {
        const double EntryCm = bUseExplicitBends ? ((*CircuitBends)[I].EntryM * 100.) : Turns()[I].Entry;
        const double ExitCm = bUseExplicitBends ? ((*CircuitBends)[I].ExitM * 100.) : Turns()[I].Exit;
        const double SignedAngle = bUseExplicitBends ? (*CircuitBends)[I].SignedAngleRad : Turns()[I].SignedAngle;
        const double Ahead=(EntryCm-Station+(Station>ExitCm ? Length : 0.))*.01;
        const double ArcRad=FMath::Max(1.e-3, FMath::Abs(SignedAngle));
        const double Radius=(ExitCm-EntryCm)*.01/ArcRad;
        const double Inside=FMath::Clamp(OffsetM*FMath::Sign(SignedAngle),0.,7.);
        // Outside-inside-outside racing line widening for live vehicle cue
        // (legacy stateless callers without VehicleEnv keep centerline radius).
        const double LineGain=VehicleEnv
            ? FMath::Min(Radius*Config.MaxRacingLineRadiusGain,
                Config.RacingLineHalfWidthM/FMath::Max(.12,1.-FMath::Cos(.5*FMath::Min(ArcRad,UE_DOUBLE_PI))))
            : 0.;
        const double EffRadius=FMath::Max(5.,Radius+LineGain-Inside);
        const double Goal=TourBrakePlanner::CornerSpeedMps(Env,EffRadius);
        const double Stop=TourBrakePlanner::StopDistanceM(Env,Approach,Goal);
        const double Margin=FMath::Max(0.,Ahead)-TourBrakePlanner::ReactionDistanceM(Env,Approach)-Stop;
        if (Margin>HorizonM) continue;
        const bool Brake=V>Goal+TourBrakePlanner::BrakeCueCalibration::BrakeSpeedExcessMps &&
            (Margin<=0. || (Previous==I+1 && Margin<=TourBrakePlanner::BrakeCueCalibration::BrakeReleaseHysteresisM));
        // Prefer an active warning to an already satisfied entry target.
        const double Score=Brake ? FMath::Min(0.,Margin)-1000. : FMath::Max(0.,Margin);
        if (Score>=Best) continue;
        Best=Score;
        Turn=I+1;
        bRight=SignedAngle>0.;
        bBrake=Brake;
        MarginM=Margin;
        DistanceToCornerM=FMath::Max(0.,Ahead);
        TargetKph=Goal*3.6;
        PrepareHorizonM=HorizonM;
    }
}

void FManualLog::Open(bool Replay)
{
    bReplay=Replay;
    auto& Files=IFileManager::Get();
    const FString Dir=FPaths::ProjectSavedDir()/TEXT("Manual");
    Files.MakeDirectory(*Dir,true);
    int32 Id=0;
    if (Replay) FParse::Value(FCommandLine::Get(),TEXT("TourManualId="),Id);
    const FString Path=Dir/(Replay ? FString::Printf(TEXT("replay%d.csv"),Id) : FString(TEXT("drive.csv")));
    File.Reset();
    if (!Replay && Files.FileExists(*Path))
        Files.Move(*(Dir/TEXT("previous.csv")),*Path,true);
    File.Reset(Files.CreateFileWriter(*Path,FILEWRITE_AllowRead));
    if (!File)
    {
        UE_LOG(LogTemp,Warning,TEXT("Cannot create manual drive log %s"),*Path);
        return;
    }
    Write(TEXT("scenario,event,time_s,dt_ms,active,turn,station_m,offset_m,edge_gap_m,speed_kph,throttle,brake,command,limit_deg,front_deg,yaw_dps,slip_deg,contacts,drive_n,brake_n,grip,laps,valid,hits,resets,x_m,y_m,yaw_deg,cue_turn,target_kph,margin_m,warning,impact_x_m,impact_y_m,impact_z_m\n"),true);
}

void FManualLog::Write(const FString& Line,bool Flush)
{
    if (!File) return;
    if (!bReplay && File->Tell()>=4*1024*1024) Open(false);
    if (!File) return;
    FTCHARToUTF8 Data(*Line);
    File->Serialize((void*)Data.Get(),Data.Length());
    if (Flush) File->Flush();
}

#if WITH_DEV_AUTOMATION_TESTS
// Device-level test driver. No actor transforms or tire forces. Aim along
// the middle of the road, hold each decision for 100 ms and quantize keys.
void FManualReplay::Read(ATourDriver& Car,const FProjection& Road,double Time,float Limit,FManualInput& Input)
{
    static const TCHAR* Names[]={TEXT("keys"),TEXT("pad"),TEXT("recover"),TEXT("late"),TEXT("wall"),TEXT("pulse"),TEXT("advice")};
    auto& Log=Car.ManualLog;
    Log.Scenario=Names[Test];
    const double T=Time-Start;
    const bool Complete=Test<2 ? Car.Lap.Count-StartLap>=2 || T>720. || !Car.Lap.bValid :
        Test==6 ? T>=20. : Test==2 ? T>=16. : Test==5 ? T>=7. : T>=14. || Log.LastContact>=Start;
    if (Complete)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR MANUAL %s laps=%d valid=%d elapsed=%.2f hits=%d"),
            Names[Test],Car.Lap.Count-StartLap,int32(Car.Lap.bValid),T,Log.Hits);
        StartLap=Car.Lap.Count;
        Car.ReturnToGrid();
        Start=Next=Time;
        Held={};
        if (++Test==UE_ARRAY_COUNT(Names))
        {
            Log.File.Reset();
            FPlatformMisc::RequestExit(false);
        }
        return;
    }

    const double S=Road.Along*.01;
    if (Test==5)
    {
        Input.Throttle=T<2.5 ? 1.f : 0.f;
        Input.Brake=T>=5. ? 1.f : 0.f;
        Input.Keys=T<2.5 ? 0.f : T<2.6 ? 1.f : T<3. ? 0.f : T<3.30 ? 1.f : T<3.60 ? -1.f : 0.f;
        return;
    }
    if (Test==3 || Test==4)
    {
        Input.Throttle=1.f;
        Input.Brake=Test==3 && S>=210. ? 1.f : 0.f;
        // The GT3-grip overhaul turns tighter at Abbey, so the scripted
        // "late brake + steer" crash event applies lock slightly later
        // (255 m instead of 225 m) to keep exercising the same wall-contact
        // and off-road logging path. TestManual.py gates are unchanged.
        Input.Keys=Test==3 && S>=255. ? 1.f : 0.f;
        return;
    }
    if (Time+1.e-5>=Next)
    {
        Next+=.10;
        const double V=Car.Speed/3.6;
        const double Look=FMath::Clamp(.74*V,9.,32.);
        const FVector2D F(Car.GetActorForwardVector());
        const FVector2D D=Car.Route.At(Road.Along+100.*Look)-FVector2D(Car.GetActorLocation())+145.*F;
        const double Angle=FMath::RadiansToDegrees(FMath::Atan2(600.*FVector2D::CrossProduct(F,D),D.SizeSquared()));
        const double Want=FMath::Clamp(Angle/Limit,-1.,1.);
        Held={};
        if (Test==0)
        {
            // Pulse when the steering error exceeds a fraction of lock.
            const double Error=Want-.72*Car.Steer/Limit;
            Held.Keys=FMath::Abs(Error)>.105 ? FMath::Sign(Error) : 0.;
        }
        else Held.Stick=FMath::Sign(Want)*FMath::Sqrt(FMath::Abs(Want));
        if (Test==2 && T>2. && T<2.3) Held.Stick=.78f;

        double Pace=Test==0 ? 36. : 42.;
        for (const auto& Turn : Turns())
        {
            const double Distance=(Turn.Entry-Road.Along+(Road.Along>Turn.Exit ? Car.Route.Length : 0.))*.01;
            const double Radius=(Turn.Exit-Turn.Entry)*.01/FMath::Abs(Turn.SignedAngle);
            const double Goal=FMath::Sqrt(Car.GripScale*((Test==0 ? 5. : 6.)*Radius+10.*FMath::Max(0.,Distance-10.)));
            Pace=FMath::Min(Pace,Goal);
        }
        if (Test==6 && S<345.)
        {
            // Mimic a driver reacting half a second after the first warning.
            if (Warned<0. && Car.Cue.bBrake)
            {
                Warned=T;
                GoalKph=Car.Cue.TargetKph;
            }
            if (Warned<0. || T<Warned+.5)
            {
                Held.Throttle=1.f;
                Input=Held;
                return;
            }
            Pace=GoalKph/3.6;
        }
        const double Error=Pace-V;
        if (Test==0)
        {
            Held.Throttle=Error>.35;
            Held.Brake=Error<-.6;
        }
        else
        {
            Held.Throttle=FMath::Clamp(.14+.4*Error,0.,1.);
            Held.Brake=Held.Throttle>0.f ? 0.f : FMath::Clamp(-.24*Error,0.,1.);
        }
    }
    Input=Held;
}
#endif
}

void ATourDriver::RecordManual(const TCHAR* Event,float Dt,int32 Contacts,double Slip)
{
    if (!ManualLog.File) return;
    const bool Sample=Dt>0;
    if (Sample && !ManualLog.bReplay && Time<ManualLog.Next) return;
    if (Sample) ManualLog.Next=Time+.0999;
    const bool Deferred=Sample && ManualLog.Pending>0.f;
    const FTransform Pose=Deferred ? ManualLog.At : GetActorTransform();
    const FVector Pos3D = Pose.GetLocation();
    const FVector2D Pos(Pos3D);
    const auto Road=Route.Project3D(Pos3D, LastRoadEdge);
    int32 TurnCount = 1;
    int32 Index = 0;
    if (Route.Survey.IsValid() && !Route.Survey->Bends.IsEmpty())
    {
        TurnCount = Route.Survey->Bends.Num();
        while (Index < TurnCount && Road.Along > Route.Survey->Bends[Index].ExitCm) ++Index;
    }
    else
    {
        const auto& Turns=TourDrive::Turns();
        TurnCount = FMath::Max(1, Turns.Num());
        while (Index<Turns.Num() && Road.Along>Turns[Index].Exit) ++Index;
    }
    const double Across=FVector2D::CrossProduct(Road.Tangent,Pos-Road.Point);
    double Gap=1.e6;
    for (double X : {-244.,244.})
        for (double Y : {-98.,98.})
        {
            const auto Corner=Route.Project3D(Pose.TransformPosition(FVector(X,Y,0)),Road.Edge);
            Gap=FMath::Min(Gap,Route.HalfWidthAtEdge(Corner.Edge)-Corner.Distance);
        }
    ManualLog.Write(FString::Printf(TEXT("%s,%s,%.5f,%.3f,%d,%d,%.3f,%.3f,%.3f,%.2f,%.7f,%.7f,%.4f,%.4f,%.4f,%.3f,%.3f,%d,%.1f,%.1f,%.3f,%d,%d,%d,%d,%.3f,%.3f,%.3f,%d,%.2f,%.2f,%d,%.3f,%.3f,%.3f\n"),
        *ManualLog.Scenario,Event,Time,Dt*1000.,int32(FApp::HasFocus()),Index%TurnCount+1,Road.Along*.01,
        Across*.01,Gap*.01,Speed,ThrottleInput,BrakeInput,SteeringInput,ManualLimit,Steer,
        Deferred ? ManualLog.YawRate : Chassis->GetPhysicsAngularVelocityInDegrees().Z,FMath::RadiansToDegrees(Slip),Contacts,
        Powertrain.DriveN,Powertrain.BrakeN,GripScale,Lap.Count,int32(Lap.bValid),ManualLog.Hits,ManualLog.Resets,
        Pos.X*.01,Pos.Y*.01,Pose.Rotator().Yaw,Cue.Turn,Cue.TargetKph,Cue.MarginM,int32(Cue.bBrake),
        ManualLog.Impact.X*.01,ManualLog.Impact.Y*.01,ManualLog.Impact.Z*.01),!Sample);
    ManualLog.Impact=FVector::ZeroVector;
}

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourManualChecks,"UnrealTour.Drive.Manual",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourManualChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    FManualInput Axis;
    Axis.Stick=.10f;
    TestEqual(TEXT("Neutral drift"),Axis.Demand(),0.f);
    Axis.Stick=.20f;
    TestTrue(TEXT("Fine steering"),Axis.Demand()>.05f && Axis.Demand()<.08f);
    Axis.Stick=-1.f;
    TestEqual(TEXT("Full analog lock"),Axis.Demand(),-1.f);
    for (int32 Hz : {30,60,120})
    {
        auto Hold=[Hz](float Current,float Target,int32 Frames)
        {
            for (int32 I=0; I<Frames; ++I) Current=ManualSteer(Current,Target,1.f/Hz,true);
            return Current;
        };
        const float Tap=Hold(0,1,Hz/10);
        TestTrue(TEXT("100ms tap"),Tap>.40 && Tap<.42);
        TestTrue(TEXT("Release by 200ms"),Hold(Tap,0,Hz/5)<.05);
        TestTrue(TEXT("Full hold"),Hold(0,1,Hz)>.99);
        TestTrue(TEXT("Reversal by 100ms"),Hold(1,-1,Hz/10)<-.21);
    }
    FBrakeCue Dry,Low;
    Dry.Update(16000.,589030.,0.,50.,12.,0.);
    Low.Update(16000.,589030.,2.,50.,9.,0.);
    TestTrue(TEXT("Grippy straight still needs braking"),Dry.bBrake && Dry.Turn==1);
    TestTrue(TEXT("Less grip needs more distance"),Low.MarginM<Dry.MarginM && Low.TargetKph<Dry.TargetKph);
    Dry.Update(588000.,589030.,0.,72.,12.,0.);
    TestTrue(TEXT("Look through finish"),Dry.Turn==1 && Dry.bBrake);
    return true;
}
#endif
