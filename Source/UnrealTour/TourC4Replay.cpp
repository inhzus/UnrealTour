#include "TourC4Replay.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "TourMode.h"
#include "Vehicle/Physics/TourParticle.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Components/BoxComponent.h"
#include "Misc/FileHelper.h"
#include "Misc/App.h"
#include "GameFramework/WorldSettings.h"

namespace TourC4
{
using namespace TourContact;
constexpr int32 Outer=120, Length=108; // -.1 through +.8 seconds
constexpr double MinTime=-.05;
struct FSeed
{
    FBody Start;
    TourUltra::FBattery Pack;
    double Distance=0.;
    double Spin[4]={};
};

// Capture the last 100 ms of a real powered approach. Battery in the log
// follows the debit, so restore it and the rolling angles from the prior row.
bool Seeds(const FString& Path,FSeed (&Out)[2])
{
    TArray<FString> Rows;
    if (!FFileHelper::LoadFileToStringArray(Rows,*Path) || Rows.Num()<20) return false;
    TArray<FString> Keys;
    Rows[0].ParseIntoArray(Keys,TEXT(","));
    int32 Found=0;
    for (int32 I=14; I<Rows.Num() && Found<2; ++I)
    {
        TArray<FString> Entry,Start,Prev;
        Rows[I].ParseIntoArray(Entry,TEXT(","));
        auto Get=[&](const TArray<FString>& Data,const TCHAR* Key)
        {
            return FCString::Atod(*Data[Keys.IndexOfByKey(Key)]);
        };
        if (Entry.Num()!=Keys.Num() || !Keys.Contains(TEXT("rr_deg"))) return false;
        if (Get(Entry,TEXT("vx_mps"))*3.6 < 300+50*Found) continue;
        Rows[I-12].ParseIntoArray(Start,TEXT(","));
        Rows[I-13].ParseIntoArray(Prev,TEXT(","));
        if (FMath::Abs(Get(Entry,TEXT("time_s"))-Get(Start,TEXT("time_s"))-.1)>1.e-5 ||
            Get(Start,TEXT("contacts"))!=4. || Get(Start,TEXT("throttle"))!=1.) return false;
        auto& S=Out[Found++];
        S.Distance=Get(Entry,TEXT("x_m"))-Get(Start,TEXT("x_m"));
        S.Pack={Get(Prev,TEXT("soc")),Get(Prev,TEXT("burst_MJ"))*1.e6};
        S.Start.X={0.,0.,Get(Start,TEXT("z_m"))};
        S.Start.V={Get(Start,TEXT("vx_mps")),Get(Start,TEXT("vy_mps")),Get(Start,TEXT("vz_mps"))};
        S.Start.W={Get(Start,TEXT("wx_rad")),Get(Start,TEXT("wy_rad")),FMath::DegreesToRadians(Get(Start,TEXT("yaw_rate_dps")))};
        S.Start.R=FRotator(Get(Start,TEXT("pitch_deg")),Get(Start,TEXT("yaw_deg")),Get(Start,TEXT("roll_deg"))).Quaternion();
        int32 K=0;
        for (auto Key : {TEXT("fl_deg"),TEXT("fr_deg"),TEXT("rl_deg"),TEXT("rr_deg")})
            S.Spin[K++]=FMath::DegreesToRadians(Get(Prev,Key));
    }
    return Found==2;
}

struct FStrip
{
    FVector Normal;
    double Edge;
    double D(FVector Point) const { return (Point|Normal)-Edge; }
    double Height(FVector Point,bool Raised,double& Beyond) const
    {
        const double X=D(Point);
        Beyond=(X>=0. && X<1.03)?1.:-1.;
        if (!Raised || Beyond<0.) return 0.;
        static constexpr double Cuts[]={0.,.15,.34,.60,.84,1.03};
        auto Z=[](double Y) { return .022*(1.-FMath::Cos(2.*UE_DOUBLE_PI*Y/1.03)); };
        for (int32 I=1; I<6; ++I)
            if (X<=Cuts[I]) return FMath::Lerp(Z(Cuts[I-1]),Z(Cuts[I]),(X-Cuts[I-1])/(Cuts[I]-Cuts[I-1]));
        return 0.;
    }
};

struct FWheelLog
{
    double Positive=0.,Negative=0.,Load=0.,Travel=-.12,Last=-100.,LastTime=-1.;
    double Entry=-1.,Exit=-1.,Air=0.,MaxAir=0.,Lift=-1.,Landing=-1.,LandingNs=0.,MinLoad=1.e9;
    int32 Crossings=0,FalseSupport=0,Unloads=0;
    bool Raised=false;
    void Add(double Time,double Dt,double D,const FPoint& Point,const FResult& Result,int32 I,double Flat)
    {
        // Bracket both authored boundaries independently of tire load. A
        // segment spanning the whole strip must still have a height sample.
        auto At=[&](double X){return FMath::Lerp(LastTime,Time,(X-Last)/(D-Last));};
        if (D>=0. && Last<0.) { Entry=At(0.); ++Crossings; }
        if (D>=1.03 && Last<1.03) Exit=At(1.03);
        Raised|=Point.Ground.Z>.001;
        Last=D;
        LastTime=Time;
        const double N=Result.Tires[I].LoadN;
        const auto& Wheel=Result.Power.Wheel[I];
        if (!Point.Supported && (N!=0. || Wheel.LongitudinalN()!=0. || Wheel.LateralN!=0.)) ++FalseSupport;
        if (Time<MinTime) return;
        if (N==0.)
        {
            if (Air==0.) { ++Unloads; Lift=Time; }
            Air+=Dt;
            MaxAir=FMath::Max(MaxAir,Air);
        }
        else if (Air>0.) { Landing=Time; Air=0.; }
        if (Landing>0. && Time-Landing<.05) LandingNs+=Dt*N;
        if (Exit>0. && Time>Exit+.5 && !Air && Time>Landing+.05) return;
        Load=FMath::Max(Load,N);
        MinLoad=FMath::Min(MinLoad,N);
        Travel=FMath::Max(Travel,Point.Travel);
        Positive+=FMath::Max(0.,N-Flat)*Dt;
        Negative+=FMath::Min(0.,N-Flat)*Dt;
    }
};

struct FStats
{
    FWheelLog Wheel[4];
    double Vz[Length]={},Kph=0.;
};
struct FPair
{
    TourUltra::FBattery Packs[2];
    FStats Stats;
    double Spins[4];
    void Reset(const FSeed& Seed)
    {
        Packs[0]=Packs[1]=Seed.Pack;
        Stats={};
        for (int32 I=0; I<4; ++I) Spins[I]=Seed.Spin[I];
    }
    void Step(const FStrip& Strip,FBody (&B)[2],FResult (&Out)[2],double T,double Dt,int32 N)
    {
        double Base[Intervals][4];
        for (int32 K=0; K<2; ++K)
        {
            Solve(B[K],{1.,0.,0.,1.},Packs[K],Dt,N,
                [&](FVector P,double& Beyond){return Strip.Height(P,K!=0,Beyond);},
                [&](int32 J,double H,const FBody& Body,const FPoint* Points,const FResult& R)
                {
                    for (int32 I=0; I<4; ++I)
                    {
                        if (K==0) { Base[J][I]=R.Tires[I].LoadN; continue; }
                        auto& W=Stats.Wheel[I];
                        W.Add(T+(J+.5)*H,H,Strip.D(Points[I].Ground),Points[I],R,I,Base[J][I]);
                        if (!Stats.Kph && W.Crossings) Stats.Kph=Body.V.Size2D()*3.6;
                    }
                },Out[K]);
        }
        for (int32 I=0; I<4; ++I) Spins[I]+=Out[1].Rotation[I];
    }
};

struct FCase
{
    int32 Kph,Angle,Side,Phase;
    FSeed Seed;
    FStrip Strip;
    FStats Ref;
    int32 Rate=0;
    double Change=0.;
    FPair Pair;
    UBoxComponent* Boxes[2];
    Chaos::FSingleParticlePhysicsProxy* Proxies[2];

    FStats Fine(int32 Hz) const
    {
        FPair Sim;
        Sim.Reset(Seed);
        FBody B[]={Seed.Start,Seed.Start};
        const double Dt=1./Hz;
        for (int32 J=0; J<Length*(Hz/Outer); ++J)
        {
            if (J%(Hz/Outer)==0) Sim.Stats.Vz[J/(Hz/Outer)]=B[1].V.Z;
            FResult Out[2];
            Sim.Step(Strip,B,Out,-.1+J*Dt,Dt,1);
            for (int32 K=0; K<2; ++K) B[K].Advance(Out[K].Force,Out[K].Torque,Dt);
        }
        return Sim.Stats;
    }
    void Converge()
    {
        Rate=3840;
        Ref=Fine(Rate);
        do
        {
            Rate*=2;
            const FStats Next=Fine(Rate);
            Change=0.;
            auto Check=[&](double A,double B){ Change=FMath::Max(Change,FMath::Abs(A-B)/FMath::Max(1.e-8,FMath::Abs(B))); };
            for (int32 I=0; I<4; ++I)
            {
                const auto& A=Ref.Wheel[I];
                const auto& B=Next.Wheel[I];
                Check(A.Positive,B.Positive); Check(A.Negative,B.Negative); Check(A.Travel,B.Travel);
            }
            Ref=Next;
        } while (Change>=.01 && Rate<61440);
    }
};

// Synchronous game physics only. Fill the batch before StartPhysics and
// inspect it on the next GT tick, after EndPhysics joins the solver.
struct FBatch
{
    TArray<FCase> Runs;
    int32 Steps=0;
    bool Error=false;
};
struct FCommand : Chaos::FSimCallbackInput
{
    TSharedPtr<FBatch> Batch;
    void Reset() { Batch.Reset(); }
};
class FReplayCallback final : public Chaos::TSimCallbackObject<FCommand>
{
    virtual FName GetFNameForStatId() const override { return TEXT("TourC4"); }
    virtual void OnPreSimulate_Internal() override
    {
        const auto* Input=GetConsumerInput_Internal();
        const double Dt=GetDeltaTime_Internal();
        if (!Input || !Input->Batch || Dt<=0.) return;
        FBatch& Batch=*Input->Batch;
        const int32 Tick=Batch.Steps++;
        if (FMath::Abs(Dt*Outer-1.)>1.e-5 || Tick>=Length) { Batch.Error=true; return; }
        const double T=Tick/double(Outer)-.1;
        int32 Slot=0;
        for (auto& Trial : Batch.Runs)
        {
            FBody B[2];
            FResult Out[2];
            for (int32 K=0; K<2; ++K)
            {
                auto* Handle=Trial.Proxies[K]->GetPhysicsThreadAPI();
                if (!Handle) { Batch.Error=true; return; }
                B[K]=Read(*Handle,Trial.Seed.Start.Gravity);
                B[K].X.Y-=8.*Slot++;
            }
            Trial.Pair.Stats.Vz[Tick]=B[1].V.Z;
            Trial.Pair.Step(Trial.Strip,B,Out,T,Dt,Intervals);
            for (int32 K=0; K<2; ++K)
                Commit(*Trial.Proxies[K]->GetPhysicsThreadAPI(),Out[K],Dt);
        }
    }
};

struct FRunner : FTourC4Replay
{
    TSharedPtr<FBatch> Batch=MakeShared<FBatch>();
    FReplayCallback* Callback=nullptr;
    ATourDriver& Car;
    int32 Round=0,Expected=0,Total=0,Failures=0,Retries=0;
    FString Path,Rows=TEXT("kph,angle,side,phase,hz,stall_ms,wheel,entry_kph,entry_s,exit_s,ref_entry_s,ref_exit_s,crossings,pos_Ns,ref_pos_Ns,neg_Ns,ref_neg_Ns,peak_mm,ref_mm,peak_N,ref_N,min_N,ref_min_N,max_dvz,unloads,ref_unloads,air_s,ref_air_s,lift_s,land_s,landing_Ns,false_support,reference_hz,relative_change,pass\n");
    FRunner(ATourDriver& Driver) : Car(Driver) {}
    int32 Hz() const { return 30<<(Round/4); }
    int32 Stall() const { return Round%4 ? 50<<((Round%4)-1) : 0; }
    bool Init(const FString& Log)
    {
        FSeed Capture[2];
        if (!Seeds(Log,Capture) || !FParse::Value(FCommandLine::Get(),TEXT("TourOutput="),Path,false)) return false;
        for (int32 V : {0,1})
        for (int32 A : {15,90})
        for (int32 S : {-1,1})
        for (int32 J=0; J<32; ++J)
        {
            auto& Trial=Batch->Runs.AddDefaulted_GetRef();
            Trial.Seed=Capture[V];
            Trial.Kph=300+50*V;
            Trial.Angle=A; Trial.Side=S; Trial.Phase=J;
            const double Rad=FMath::DegreesToRadians(double(A));
            const FVector Normal(FMath::Sin(Rad),S*FMath::Cos(Rad),0.);
            const double Lead=Trial.Seed.Distance+Trial.Kph/3.6*J/3840.;
            Trial.Strip={Normal,(Lead+1.55)*Normal.X+.85*FMath::Abs(Normal.Y)};
            for (int32 K=0; K<2; ++K)
            {
                auto* Box=NewObject<UBoxComponent>(&Car);
                Car.AddInstanceComponent(Box);
                Box->InitBoxExtent({244,98,33});
                Box->SetCollisionEnabled(ECollisionEnabled::PhysicsOnly);
                Box->SetCollisionResponseToAllChannels(ECR_Ignore);
                Box->SetGenerateOverlapEvents(false);
                Box->SetAngularDamping(float(TourContact::DefaultAngularDampingPerS));
                Box->SetLinearDamping(0.f);
                Box->SetSimulatePhysics(true);
                Box->RegisterComponent();
                Box->SetMassOverrideInKg(NAME_None,Mass);
                Trial.Boxes[K]=Box;
                Trial.Proxies[K]=Box->GetBodyInstance()->GetPhysicsActor();
                if (!Trial.Proxies[K]) return false;
            }
            Trial.Seed.Start.Gravity=Car.GetWorld()->GetGravityZ()*.01;
            Trial.Seed.Start.Moment=Trial.Boxes[0]->GetInertiaTensor()*.0001;
        }
        UE_LOG(LogTemp,Display,TEXT("TOUR C4 reference inertia=%s"),*Batch->Runs[0].Seed.Start.Moment.ToString());
        ParallelFor(Batch->Runs.Num(),[this](int32 I){ Batch->Runs[I].Converge(); });
        Callback=Car.GetWorld()->GetPhysicsScene()->GetSolver()->CreateAndRegisterSimCallbackObject_External<FReplayCallback>();
        return true;
    }
    void Reset()
    {
        int32 Slot=0;
        for (auto& Trial : Batch->Runs)
        {
            Trial.Pair.Reset(Trial.Seed);
            const auto& Start=Trial.Seed.Start;
            for (auto* Box : Trial.Boxes)
            {
                Box->SetWorldLocationAndRotation(Start.X*100.+FVector(0.,800.*Slot++,0.),Start.R,false,nullptr,ETeleportType::TeleportPhysics);
                Box->SetPhysicsLinearVelocity(Start.V*100.);
                Box->SetPhysicsAngularVelocityInRadians(Start.W);
            }
        }
        Batch->Steps=0;
    }
    void Compare()
    {
        for (const auto& Trial : Batch->Runs)
        {
            const auto& A=Trial.Pair.Stats;
            const auto& B=Trial.Ref;
            double Dv=0.;
            for (int32 I=6; I<Length; ++I) Dv=FMath::Max(Dv,FMath::Abs(A.Vz[I]-B.Vz[I]));
            bool Passed=true;
            for (int32 I=0; I<4; ++I)
            {
                const auto& P=A.Wheel[I];
                const auto& Q=B.Wheel[I];
                auto Impulse=[](double X,double Y){return FMath::Abs(X-Y)<=FMath::Max(5.,.05*FMath::Abs(Y));};
                const bool Flight=Q.MaxAir<2./Outer ||
                    (P.Unloads==Q.Unloads && FMath::Abs(P.Lift-Q.Lift)<=1./Outer &&
                    FMath::Abs(P.Landing-Q.Landing)<=1./Outer && FMath::Abs(P.LandingNs-Q.LandingNs)<=.1*Q.LandingNs);
                const bool Ok=Trial.Change<.01 && FMath::Abs(A.Kph-Trial.Kph)<=.5 && Dv<=.10 &&
                    P.Crossings==1 && Q.Crossings==1 && P.Raised && Q.Raised && P.Exit>P.Entry && Q.Exit>Q.Entry &&
                    FMath::Abs(P.Entry-Q.Entry)<=1./Outer && FMath::Abs(P.Exit-Q.Exit)<=1./Outer &&
                    Impulse(P.Positive,Q.Positive) && Impulse(P.Negative,Q.Negative) &&
                    FMath::Abs(P.Travel-Q.Travel)<=.005 && FMath::Abs(P.Load-Q.Load)<=.10*Q.Load &&
                    !P.FalseSupport && Flight && !(P.MaxAir>=2./Outer && !Q.Unloads);
                Passed&=Ok;
                Rows+=FString::Printf(TEXT("%d,%d,%d,%d,%d,%d,%d,%.7f,%.8f,%.8f,%.8f,%.8f,%d,%.8f,%.8f,%.8f,%.8f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.7f,%d,%d,%.7f,%.7f,%.7f,%.7f,%.6f,%d,%d,%.8f,%d\n"),
                    Trial.Kph,Trial.Angle,Trial.Side,Trial.Phase,Hz(),Stall(),I,A.Kph,
                    P.Entry,P.Exit,Q.Entry,Q.Exit,P.Crossings,P.Positive,Q.Positive,P.Negative,Q.Negative,
                    P.Travel*1000.,Q.Travel*1000.,P.Load,Q.Load,P.MinLoad,Q.MinLoad,Dv,
                    P.Unloads,Q.Unloads,P.MaxAir,Q.MaxAir,P.Lift,P.Landing,P.LandingNs,P.FalseSupport,
                    Trial.Rate,Trial.Change,int32(Ok));
            }
            ++Total;
            if (!Passed) ++Failures;
        }
        UE_LOG(LogTemp,Display,TEXT("TOUR C4 Chaos hz=%d stall=%d steps=%d cases=%d failures=%d"),Hz(),Stall(),Batch->Steps,Total,Failures);
    }

    int32 Size(int32 Step) const
    {
        if (Step==(Stall()==200 ? 0 : 8) && Stall()) return Stall()*Outer/1000;
        return FMath::Min(Length-Step,Outer/Hz());
    }
    virtual void Tick(double Dt) override
    {
        if (!Callback) return;
        auto* Cmd=Callback->GetProducerInputData_External();
        Cmd->Batch.Reset();
        if (Batch->Error || Batch->Steps!=Expected)
        {
            UE_LOG(LogTemp,Error,TEXT("TOUR C4 invalid clock round=%d step=%d expected=%d dt=%g"),Round,Batch->Steps,Expected,Dt);
            FPlatformMisc::RequestExitWithStatus(false,1); return;
        }
        if (Expected==Length)
        {
            Compare();
            if (++Round==12)
            {
                const bool Ok=FFileHelper::SaveStringToFile(Rows,*(Path/TEXT("coupled.csv")),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)
                    && Total==3072 && Failures==0;
                UE_LOG(LogTemp,Display,TEXT("TOUR C4 replay %s cases=%d failures=%d"),Ok?TEXT("PASS"):TEXT("FAIL"),Total,Failures);
                FPlatformMisc::RequestExitWithStatus(false,Ok?0:1); return;
            }
            Expected=0;
            Batch->Steps=0;
        }
        const double Next=Size(Expected)/double(Outer);
        if (FMath::Abs(Dt-Next)>1.e-6)
        {
            Car.GetWorld()->GetWorldSettings()->SetTimeDilation(Next/FApp::GetFixedDeltaTime());
            if (++Retries>3)
            {
                UE_LOG(LogTemp,Error,TEXT("TOUR C4 frame mismatch round=%d expected=%d desired=%g got=%g"),Round,Expected,Next,Dt);
                FPlatformMisc::RequestExitWithStatus(false,1);
            }
            return;
        }
        Retries=0;
        if (!Expected) Reset();
        Cmd->Batch=Batch;
        Expected+=Size(Expected);
        const double Upcoming=Expected==Length ? 1./Hz() : Size(Expected)/double(Outer);
        Car.GetWorld()->GetWorldSettings()->SetTimeDilation(Upcoming/FApp::GetFixedDeltaTime());
    }
    virtual void Stop() override
    {
        if (Callback) Car.GetWorld()->GetPhysicsScene()->GetSolver()->UnregisterAndFreeSimCallbackObject_External(Callback);
        Callback=nullptr;
    }
};
}
TSharedPtr<FTourC4Replay> FTourC4Replay::Create(ATourDriver& Driver,const FString& Log)
{
    auto Runner=MakeShared<TourC4::FRunner>(Driver);
    if (!Runner->Init(Log))
    {
        UE_LOG(LogTemp,Error,TEXT("TourC4Replay needs a 120 Hz powered runway log and TourOutput"));
        FPlatformMisc::RequestExitWithStatus(false,1);
    }
    return Runner;
}
#endif
