#include "TourContactSim.h"
#include "TourParticle.h"
#include "../../TourMode.h"
#include "../../TourGroundCheck.h"
#include "../../Track/CircuitScenery.h"
#include "Components/BoxComponent.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Misc/CommandLine.h"

// Immutable copy of driveable triangles. Build once on GT. No UObject calls,
// allocators, guard rails or world locks in the physics callback.
struct FTourTiles
{
    struct FTriangle { FVector A,AB,AC; double Inv; };
    TArray<FTriangle> Faces;
    TMap<FIntPoint,TArray<int32>> Cells;
    TourDrive::FRoute Route;
    static FIntPoint Key(FVector P) { return {FMath::FloorToInt32(P.X/500.),FMath::FloorToInt32(P.Y/500.)}; }

    FTourTiles(ATourTrack* Track,const TourDrive::FRoute& InRoute) : Route(InRoute)
    {
        auto* Mesh=FindObject<UProceduralMeshComponent>(Track,TEXT("Circuit"));
        for (int32 I=0; Mesh && I<Mesh->GetNumSections(); ++I)
        {
            const auto* Part=Mesh->GetProcMeshSection(I);
            if (!Part || !Part->bEnableCollision) continue;
            auto Vertex=[&](int32 K){return Part->ProcVertexBuffer[Part->ProcIndexBuffer[K]].Position;};
            for (int32 K=0; K<Part->ProcIndexBuffer.Num(); K+=3)
            {
                const FVector A=Vertex(K),B=Vertex(K+1),C=Vertex(K+2);
                const double D=((B-A)^(C-A)).Z;
                if (FMath::Abs(D)<1.e-8) continue;
                const int32 Index=Faces.Add({A,B-A,C-A,1./D});
                FBox Bounds(ForceInit);
                Bounds+=A; Bounds+=B; Bounds+=C;
                const auto Lo=Key(Bounds.Min),Hi=Key(Bounds.Max);
                for (int32 X=Lo.X; X<=Hi.X; ++X)
                    for (int32 Y=Lo.Y; Y<=Hi.Y; ++Y)
                        Cells.FindOrAdd({X,Y}).Add(Index);
            }
        }
        int64 Bytes=Cells.GetAllocatedSize()+Faces.GetAllocatedSize();
        for (const auto& Pair : Cells) Bytes+=Pair.Value.GetAllocatedSize();
        UE_LOG(LogTemp,Display,TEXT("TOUR ground cache triangles=%d cells=%d bytes=%lld"),Faces.Num(),Cells.Num(),Bytes);
    }

    double Sample(FVector P,int32 Edge,double& Beyond) const
    {
        P*=100.;
        const auto Patch=Route.Project(FVector2D(P),Edge);
        Beyond=Patch.Distance-TourCircuit::FLayout::Width(Patch.Edge);
        double Z=FMath::Abs(P.X-48000.)<=201600. && FMath::Abs(P.Y)<=160000. ? TourCircuit::FieldHeight : -1.e6;
        if (const auto* Candidates=Cells.Find(Key(P)))
            for (int32 Index : *Candidates)
            {
                const auto& F=Faces[Index];
                const FVector D=P-F.A;
                const double U=(D^F.AC).Z*F.Inv;
                if (U< -1.e-8 || U>1.00000001) continue;
                const double V=(F.AB^D).Z*F.Inv;
                if (V>=-1.e-8 && U+V<=1.00000001)
                    Z=FMath::Max(Z,F.A.Z+U*F.AB.Z+V*F.AC.Z);
            }
        return Z*.01;
    }

    // Active-overhaul surface classification matching the game-thread path:
    // 0 dry asphalt, 2 kerb, 3 grass (TourTire ESurface indices).
    int32 Classify(FVector Point,int32 Edge,double Beyond) const
    {
        if (Beyond<=1.e-6) return 0;
        const FVector2D Cm(Point.X*100.,Point.Y*100.);
        const auto Patch=Route.Project(Cm,Edge);
        const double Across=FVector2D::CrossProduct(Patch.Tangent,Cm-Patch.Point);
        const double Amount=FTourChaseCamera::KerbAt(Patch.Along,Across,
            TourCircuit::FLayout::Width(Patch.Edge));
        return Amount>.25 ? 2 : 3;
    }
};

namespace TourContact
{
struct FInput : Chaos::FSimCallbackInput
{
    Chaos::FSingleParticlePhysicsProxy* Proxy=nullptr;
    TSharedPtr<const FTourTiles> Tiles;
    uint64 Serial=0;
    int32 Edge=0;
    FControls Controls;
    TourUltra::FBattery Battery;
    TourUltra::FVehicleState Vehicle;
    TourPhysics::FStepPolicy Policy;
    uint64 Epoch=0;
    double Gravity=0.;
    void Reset() { Proxy=nullptr; Tiles.Reset(); }
};
struct FFeedback : Chaos::FSimCallbackOutput
{
    FResult Result;
    TourUltra::FBattery Battery;
    TourUltra::FVehicleState Vehicle;
    FPoint Samples[MaxSubsteps][4];
    double Loads[4]={};
    double Seconds=0.;
    double SubstepH=0.;
    int32 Substeps=0;
    bool bClamped=false;
    uint64 Epoch=0;
#if WITH_DEV_AUTOMATION_TESTS
    double Us=0.,Normal[MaxSubsteps*4];
    bool Invalid=false;
#endif
    void Reset() { Result={}; for (double& Load : Loads) Load=0.; Substeps=0; }
};
}

class FTourContactCallback final : public Chaos::TSimCallbackObject<TourContact::FInput,TourContact::FFeedback>
{
    uint64 Serial=0;
    TourUltra::FBattery Battery;
    TourUltra::FVehicleState Vehicle;
    virtual FName GetFNameForStatId() const override { return TEXT("TourContact"); }
    virtual void OnPreSimulate_Internal() override
    {
        using namespace TourContact;
        const auto* Cmd=GetConsumerInput_Internal();
        const double Dt=GetDeltaTime_Internal();
        if (!Cmd || !Cmd->Proxy || Dt<=0.) return;
        auto* Body=Cmd->Proxy->GetPhysicsThreadAPI();
        if (!Body) return;
        if (Serial!=Cmd->Serial) { Serial=Cmd->Serial; Battery=Cmd->Battery; Vehicle=Cmd->Vehicle; }
#if WITH_DEV_AUTOMATION_TESTS
        const double Start=FPlatformTime::Seconds();
#endif
        auto& Out=GetProducerOutputData_Internal();
#if WITH_DEV_AUTOMATION_TESTS
        Out.Invalid=false;
#endif
        Out.Seconds=Dt;
        // Stage 1 fixed-step policy: keep the inner integration step bounded
        // at 1/960 s by choosing substeps from the actual callback frame time.
        const TourPhysics::FSubstepPlan Plan=TourPhysics::PlanSubsteps(Dt,Cmd->Policy);
        if (Plan.Substeps<=0) return;
        Out.Substeps=Plan.Substeps;
        Out.SubstepH=Plan.SubstepDt;
        Out.bClamped=Plan.bClamped;
        Out.Epoch=Cmd->Epoch;
        SolveClassified(Read(*Body,Cmd->Gravity,Cmd->Vehicle.Profile.MassKg),Cmd->Controls,Battery,Dt,Plan.Substeps,
            [&](FVector Point,double& Beyond){ return Cmd->Tiles->Sample(Point,Cmd->Edge,Beyond); },
            [&](int32 J,double,const FBody&,const FPoint* Points,const FResult& Step)
            {
                for (int32 I=0; I<4; ++I)
                {
                    Out.Samples[J][I]=Points[I];
                    Out.Loads[I]+=Step.Tires[I].LoadN/Plan.Substeps;
#if WITH_DEV_AUTOMATION_TESTS
                    Out.Normal[J*4+I]=Step.Tires[I].LoadN;
                    const auto& Tire=Step.Power.Wheel[I];
                    if (!Points[I].Supported && (Step.Tires[I].LoadN || Tire.LongitudinalN() || Tire.LateralN))
                        Out.Invalid=true;
#endif
                }
            },Out.Result,&Vehicle,
            [&](const FPoint& P){ return Cmd->Tiles->Classify(P.Ground,Cmd->Edge,P.Beyond); });
        Out.Battery=Battery;
        Out.Vehicle=Vehicle;
        Commit(*Body,Out.Result,Dt);
#if WITH_DEV_AUTOMATION_TESTS
        Out.Us=(FPlatformTime::Seconds()-Start)*1.e6;
#endif
    }
};

FTourContactSim::FTourContactSim(ATourDriver& Driver) : Car(Driver)
{
    // Optional inner-rate override for loop benchmarks (default 1/960 s).
    int32 InnerHz=960;
    if (FParse::Value(FCommandLine::Get(),TEXT("TourPhysicsInnerHz="),InnerHz))
        SolverInnerHz=FMath::Clamp(InnerHz,120,1920);
    Policy.MaxSubstep=1./double(SolverInnerHz);
    Policy.MaxSubsteps=TourContact::MaxSubsteps;
    Tiles=MakeShared<FTourTiles>(Car.Circuit,Car.Route);
    Callback=Car.GetWorld()->GetPhysicsScene()->GetSolver()->CreateAndRegisterSimCallbackObject_External<FTourContactCallback>();
}
void FTourContactSim::Stop()
{
    if (Callback && Car.GetWorld()->GetPhysicsScene())
        Car.GetWorld()->GetPhysicsScene()->GetSolver()->UnregisterAndFreeSimCallbackObject_External(Callback);
    Callback=nullptr;
}

bool FTourContactSim::Begin(bool Active,int32 Edge,const TourContact::FControls& Controls)
{
    if (!Callback) return false;
    auto* Input=Callback->GetProducerInputData_External();
    Input->Proxy=nullptr;
    bActive=Active;
    if (!Active) return false;
    Car.Chassis->WakeRigidBody();
    Input->Proxy=Car.Chassis->GetBodyInstance()->GetPhysicsActor();
    Input->Tiles=Tiles;
    Input->Edge=Edge;
    Input->Controls=Controls;
    Input->Battery=Car.Battery;
    Input->Vehicle=Car.TireState;
    Input->Policy=Policy;
    Input->Epoch=Epoch;
    Input->Gravity=Car.GetWorld()->GetGravityZ()*.01;
    Input->Serial=++Serial;
    return true;
}

void FTourContactSim::Finish(double Dt)
{
    if (!bActive) return;
    bActive=false;
    using namespace TourContact;
    int32 Count=0, Hits[4]={};
    double Loads[4]={},Radians[4]={},Time=0.;
    double LedgerWeight=0.;
    Kerb=Slip=0.;
    bool Lost[4]={};
    Ledger.Reset();
    SubstepsFrame=0;
    CallbacksLast=0;
    CallbackDtMs=0.;
    int32 SkippedStale=0;
    while (auto Frame=Callback->PopFutureOutputData_External())
    {
        if (Frame->Epoch!=Epoch)
        {
            ++SkippedStale;
            continue;
        }
        const int32 Steps=FMath::Clamp(Frame->Substeps,0,MaxSubsteps);
        if (Steps<=0) continue;
        SubstepsLast=Steps;
        SubstepsFrame+=Steps;
        ++CallbacksLast;
        CallbackDtMs=Frame->Seconds*1000.;
        Count+=Steps;
        Time+=Frame->Seconds;
        Car.Powertrain=Frame->Result.Power;
        Car.Battery=Frame->Battery;
        Car.TireState=Frame->Vehicle;
        Car.SolverSubsteps=Steps;
        InnerStepMs=Frame->SubstepH*1000.;
        bSolverClamped=Frame->bClamped;
        if (Frame->bClamped)
        {
            ++ClampedFrames;
            if (ClampedFrames<=5 || ClampedFrames%600==0)
                UE_LOG(LogTemp,Warning,TEXT("TOUR contact substep clamp frame=%.5f substeps=%d h_ms=%.4f inner_hz=%d clamped=%d"),
                    Frame->Seconds,Steps,InnerStepMs,SolverInnerHz,ClampedFrames);
        }
        if (Frame->Seconds>0.)
        {
            Ledger.Add(Frame->Result.Ledger,Frame->Seconds);
            LedgerWeight+=Frame->Seconds;
        }
#if WITH_DEV_AUTOMATION_TESTS
        if (Car.GroundCheck)
            Car.GroundCheck->Outer(Frame->Seconds,Frame->Us,Frame->Invalid,Steps,Frame->Normal);
#endif
        for (int32 I=0; I<4; ++I)
        {
            Patches[I]=Frame->Result.Tires[I];
            Loads[I]+=Frame->Loads[I]*Frame->Seconds;
            Radians[I]+=Frame->Result.Rotation[I];
            for (int32 J=0; J<Steps; ++J)
            {
                const auto& P=Frame->Samples[J][I];
                if (!P.Supported) { Lost[I]=true; continue; }
                ++Hits[I];
#if WITH_DEV_AUTOMATION_TESTS
                if (Car.GroundCheck) Car.GroundCheck->Support(I,100.*P.Ground,100.*P.Travel);
#endif
            }
            const auto& P=Frame->Samples[Steps-1][I];
            Beyond[I]=P.Beyond;
            Amount[I]=0.;
            if (P.Supported && P.Beyond>0. && Patches[I].LoadN>0.)
            {
                const FVector2D Point(P.Ground*100.);
                const auto Patch=Car.Route.Project(Point);
                const double Across=FVector2D::CrossProduct(Patch.Tangent,Point-Patch.Point);
                Amount[I]=FTourChaseCamera::KerbAt(Patch.Along,Across,TourCircuit::FLayout::Width(Patch.Edge));
                Kerb=FMath::Max(Kerb,Amount[I]);
            }
        }
    }
    if (LedgerWeight>0.) Ledger.Scale(1./LedgerWeight);
    if (!Count || FMath::Abs(Time-Dt)>1.e-5)
    {
        if (!Count && SkippedStale>0) return;
        UE_LOG(LogTemp,Warning,TEXT("TOUR contact time mismatch step=%.6f frame=%.6f samples=%d"),Time,Dt,Count);
        Car.Lap.bValid=false;
        if (!Count) return;
    }
    Contacts=0;
    double Rate=0.;
    for (int32 I=0; I<4; ++I)
    {
        if (!Lost[I]) ++Contacts;
        Slip=FMath::Max(Slip,FMath::Abs(Patches[I].SlipAngleRad));
        Car.Spin[I]=FMath::Fmod(Car.Spin[I]+FMath::RadiansToDegrees(Radians[I]),360.);
        Rate+=FMath::Abs(Radians[I])/Time;
#if WITH_DEV_AUTOMATION_TESTS
        if (Car.GroundCheck) Car.GroundCheck->StepResult(I,Count,double(Hits[I])/Count,Loads[I]/Time);
#endif
    }
    Car.Body->SetWheelSpinSpeed(Rate*.25);
}

void FTourContactSim::Invalidate()
{
    ++Epoch;
    Contacts=4;
    Slip=Kerb=0.;
    for (int32 I=0; I<4; ++I) { Beyond[I]=0.; Amount[I]=0.; Patches[I]=TourUltra::FContact{}; }
    SubstepsLast=0;
    SubstepsFrame=0;
    CallbacksLast=0;
    CallbackDtMs=0.;
    InnerStepMs=0.;
    bSolverClamped=false;
    Ledger.Reset();
}
