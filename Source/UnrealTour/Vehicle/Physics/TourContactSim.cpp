#include "TourContactSim.h"
#include "TourParticle.h"
#include "../../TourMode.h"
#include "../../TourGroundCheck.h"
#include "../../Track/CircuitScenery.h"
#include "../../Track/TourTrackRegistry.h"
#include "Components/BoxComponent.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Misc/CommandLine.h"
#include "../../Camera/TourChaseCamera.h"

namespace TourContactSim
{
int32 ClassifyTrackSurface(const TourCircuit::FTourCircuitSurvey& Survey,
    double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm)
{
    if (BeyondCm <= 1.e-6) return 0;
    const double KerbW = Survey.KerbStyle.WidthCm > 0. ? Survey.KerbStyle.WidthCm : KerbPhysicalWidthCm;
    if (BeyondCm < KerbW)
    {
        const double MidProbe = (AcrossCm >= 0. ? 1. : -1.) * (HalfWidthCm + 0.5 * KerbW);
        if (Survey.KerbRumbleAt(AlongCm, MidProbe, HalfWidthCm) > KerbEnvelopeThreshold)
            return 2;
    }
    return 3;
}

int32 ClassifyTrackSurface(double AlongCm, double AcrossCm, double HalfWidthCm, double BeyondCm)
{
    static const TSharedRef<const TourCircuit::FTourCircuitSurvey> DefaultSurvey =
        TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    return ClassifyTrackSurface(*DefaultSurvey, AlongCm, AcrossCm, HalfWidthCm, BeyondCm);
}
}

// Immutable copy of driveable triangles & immutable 3D circuit survey. Build once on GT.
// No UObject calls, allocators, guard rails or world locks in the 960 Hz physics callback.
struct FTourTiles
{
    TourContactGeometry::FTriangleField Field;
    TourDrive::FRoute Route;
    TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey;

    FTourTiles(ATourTrack* Track,const TourDrive::FRoute& InRoute)
        : Route(InRoute)
        , Survey(Track ? Track->GetSurvey()
            : (InRoute.Survey.IsValid() ? InRoute.Survey.ToSharedRef()
                : TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP)))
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
                Field.AddTriangleCm(A,B,C);
            }
        }
        Field.BuildCells();
        UE_LOG(LogTemp,Display,TEXT("TOUR ground cache triangles=%d cells=%d bytes=%lld"),
            Field.Faces.Num(),Field.Cells.Num(),Field.AllocatedBytes());
    }

    double Sample(FVector P,int32 Edge,double& Beyond) const
    {
        P*=100.;
        const auto Patch=Route.Project(FVector2D(P),Edge);
        Beyond=Patch.Distance-Survey->Width(Patch.Edge);
        bool bField=false;
        const double FallbackM=Survey->FallbackHeightM(P.X,P.Y,bField);
        bool bHit=false;
        return Field.SamplePointM(P*.01,FallbackM,bHit);
    }

    // Active-overhaul surface classification matching the physical 3D concrete
    // kerb envelope (decoupled from camera sin(pi*Across/103) rumble weight):
    // 0 dry asphalt, 2 kerb, 3 grass (TourTire ESurface indices).
    int32 Classify(FVector Point,int32 Edge,double Beyond) const
    {
        if (Beyond<=1.e-6) return 0;
        const FVector2D Cm(Point.X*100.,Point.Y*100.);
        const auto Patch=Route.Project(Cm,Edge);
        const double Across=FVector2D::CrossProduct(Patch.Tangent,Cm-Patch.Point);
        const double Width=Survey->Width(Patch.Edge);
        return TourContactSim::ClassifyTrackSurface(*Survey,Patch.Along,Across,Width,Beyond);
    }

    // Fast local classification using a cached route projection at the wheel
    // center (avoids one Route::Project per footprint sample).
    int32 ClassifyLocal(const FVector& PointM,const TourDrive::FProjection& Patch,int32 Edge,double& OutBeyond) const
    {
        const double Cx=PointM.X*100.,Cy=PointM.Y*100.;
        const double Dx=Cx-Patch.Point.X,Dy=Cy-Patch.Point.Y;
        const double Along=Patch.Along+Dx*Patch.Tangent.X+Dy*Patch.Tangent.Y;
        const double Across=FVector2D::CrossProduct(Patch.Tangent,FVector2D(Dx,Dy));
        const double Width=Survey->Width(Patch.Edge);
        OutBeyond=FMath::Abs(Across)-Width;
        return TourContactSim::ClassifyTrackSurface(*Survey,Along,Across,Width,OutBeyond);
    }

    void QueryFootprint(const FVector& CenterM,const FVector& LongAxis,const FVector& LatAxis,
        double HalfLengthM,double HalfWidthM,int32 Edge,TourContactGeometry::FFootprint& Out) const
    {
        Out=TourContactGeometry::FFootprint();
        Out.Center=CenterM; Out.LongAxis=LongAxis; Out.LatAxis=LatAxis;
        Out.HalfLengthM=HalfLengthM; Out.HalfWidthM=HalfWidthM;
        const FVector Ccm(CenterM.X*100.,CenterM.Y*100.,0.);
        const auto CenterPatch=Route.Project(FVector2D(Ccm),Edge);
        Out.CenterBeyond=CenterPatch.Distance-Survey->Width(CenterPatch.Edge);
        bool bField=false;
        const double DefaultM=Survey->FallbackHeightM(Ccm.X,Ccm.Y,bField);
        bool bHit=false;
        Out.CenterHeightM=Field.SamplePointM(CenterM,DefaultM,bHit,true);
        double CenterBeyondSample=0.;
        Out.CenterSurfaceKind=ClassifyLocal(CenterM,CenterPatch,CenterPatch.Edge,CenterBeyondSample);
        TourContactGeometry::FTriangleField::FRectResult RR;
        Field.QueryRectangle(CenterM,LongAxis,LatAxis,HalfLengthM,HalfWidthM,DefaultM,bField,RR);
        Out.bOverlapHit=RR.bSweptHit;
        Out.bFieldCoverage=bField;
        Out.TrianglesTested=RR.TrianglesTested;
        double MinH=1.e9,MaxH=-1.e9;
        for (int32 K=0; K<RR.Count && Out.Count<TourContactGeometry::MaxFootprintSamples; ++K)
        {
            TourContactGeometry::FFootprintSample S=RR.Samples[K];
            double Beyond=0.;
            S.SurfaceKind=ClassifyLocal(S.Ground,CenterPatch,CenterPatch.Edge,Beyond);
            S.Beyond=Beyond;
            Out.Samples[Out.Count++]=S;
            MinH=FMath::Min(MinH,S.HeightM);
            MaxH=FMath::Max(MaxH,S.HeightM);
        }
        Out.MinHeightM=Out.Count>0 ? MinH : RR.MinHeightM;
        Out.MaxHeightM=Out.Count>0 ? MaxH : RR.MaxHeightM;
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
    TSharedPtr<FTourFfbChannel> FfbChannel;
    float FfbGain=TourFfbConstants::DefaultFfbGain;
    float FfbDamping=TourFfbConstants::DefaultFfbDamping;
    bool bFfbActive=false;
    bool bFfbInvert=false;
    void Reset() { Proxy=nullptr; Tiles.Reset(); FfbChannel.Reset(); bFfbActive=false; }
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
        SolveClassifiedFootprint(Read(*Body,Cmd->Gravity,Cmd->Vehicle.Profile.MassKg),Cmd->Controls,Battery,Dt,Plan.Substeps,
            [&](FVector Point,double& Beyond){ return Cmd->Tiles->Sample(Point,Cmd->Edge,Beyond); },
            [&](int32 J,double,const FBody& BodyStep,const FPoint* Points,const FResult& Step)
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
                // Step 11B-2: wait-free 960 Hz lock-free FFB snapshot publish (<15 ns, zero allocs).
                if (Cmd->FfbChannel)
                {
                    FTourFfbSnapshot Snap{};
                    const double NowS=FPlatformTime::Seconds();
                    Snap.TimestampS=NowS;
                    Snap.FfbPeakTorqueNm=TourSteering::DefaultFfbPeakTorqueNm;
                    Snap.Gain=Cmd->FfbGain;
                    Snap.Damping=Cmd->FfbDamping;
                    Snap.bActive=Cmd->bFfbActive ? 1 : 0;
                    Snap.bInvert=Cmd->bFfbInvert ? 1 : 0;
                    if (Cmd->bFfbActive)
                    {
                        Snap.SteeringWheelTorqueNm=Step.Power.SteeringWheelTorqueNm;
                        Snap.SpeedMps=BodyStep.V.Size2D();
                        const double KerbDiffM=Step.Patch[1].HeightRangeM-Step.Patch[0].HeightRangeM;
                        Snap.KerbImpulseNm=FMath::Clamp(KerbDiffM*TourContactSim::FfbKerbImpulseNmPerM,
                            -TourContactSim::FfbKerbImpulseMaxNm,TourContactSim::FfbKerbImpulseMaxNm);
                        if (Step.Power.bBrakeAbsActive || Step.Power.WheelLockedCount>.5)
                        {
                            const double Duty=FMath::Clamp(.25*(Step.Power.Wheel[0].BrakeAbsDuty+
                                Step.Power.Wheel[1].BrakeAbsDuty+Step.Power.Wheel[2].BrakeAbsDuty+
                                Step.Power.Wheel[3].BrakeAbsDuty),.15,1.);
                            const double Hz=TourContactSim::FfbAbsBaseHz+TourContactSim::FfbAbsSpanHz*Duty;
                            Snap.AbsPulseNm=TourContactSim::FfbAbsPulseMaxNm*Duty*FMath::Sin(NowS*2.*UE_DOUBLE_PI*Hz);
                        }
                    }
                    Cmd->FfbChannel->Publish(Snap);
                }
            },Out.Result,&Vehicle,
            [&](const FPoint& P){ return Cmd->Tiles->Classify(P.Ground,Cmd->Edge,P.Beyond); },
            [&](const FVector& Center,const FVector& LongAxis,const FVector& LatAxis,
                double HalfLengthM,double HalfWidthM,TourContactGeometry::FFootprint& PatchOut)
            {
                Cmd->Tiles->QueryFootprint(Center,LongAxis,LatAxis,HalfLengthM,HalfWidthM,Cmd->Edge,PatchOut);
            });
        Out.Battery=Battery;
        Out.Vehicle=Vehicle;
        Commit(*Body,Out.Result,Dt);
#if WITH_DEV_AUTOMATION_TESTS
        Out.Us=(FPlatformTime::Seconds()-Start)*1.e6;
#endif
    }
};

FTourContactSim::FTourContactSim(ATourDriver& Driver, TSharedPtr<const FTourTiles> SharedTiles)
    : Car(Driver), FfbChannel(MakeShared<FTourFfbChannel>())
{
    // Optional inner-rate override for loop benchmarks (default 1/960 s).
    int32 InnerHz=960;
    if (FParse::Value(FCommandLine::Get(),TEXT("TourPhysicsInnerHz="),InnerHz))
        SolverInnerHz=FMath::Clamp(InnerHz,120,1920);
    Policy.MaxSubstep=1./double(SolverInnerHz);
    Policy.MaxSubsteps=TourContact::MaxSubsteps;
    Tiles=SharedTiles ? MoveTemp(SharedTiles) : MakeShared<FTourTiles>(Car.Circuit,Car.Route);
    Callback=Car.GetWorld()->GetPhysicsScene()->GetSolver()->CreateAndRegisterSimCallbackObject_External<FTourContactCallback>();
}
void FTourContactSim::Stop()
{
    FfbChannel->Reset();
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
    Input->FfbChannel=FfbChannel;
    Input->FfbGain=FfbGain;
    Input->FfbDamping=FfbDamping;
    Input->bFfbActive=bFfbActive;
    Input->bFfbInvert=bFfbInvert;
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
    for (int32 I=0; I<4; ++I) PatchInfo[I].Reset();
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
            for (int32 I=0; I<4; ++I) PatchInfo[I].Add(Frame->Result.Patch[I],Frame->Seconds);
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
                const double HalfW=Tiles->Survey->Width(Patch.Edge);
                Amount[I]=Tiles->Survey->KerbRumbleAt(Patch.Along,Across,HalfW);
                Kerb=FMath::Max(Kerb,Amount[I]);
            }
        }
    }
    if (LedgerWeight>0.)
    {
        Ledger.Scale(1./LedgerWeight);
        for (int32 I=0; I<4; ++I) PatchInfo[I].Scale(1./LedgerWeight);
    }
    if (!Count || FMath::Abs(Time-Dt)>1.e-5)
    {
        if (!Count && SkippedStale>0) return;
        UE_LOG(LogTemp,Warning,TEXT("TOUR contact time mismatch step=%.6f frame=%.6f samples=%d"),Time,Dt,Count);
        // Only invalidate in deterministic fixed-step benchmarks; real-time GPU/UI
        // frame hitches cap Chaos substep time < Dt and must never falsely flag LAP INVALID.
        if (Car.bRunning && (Car.bLapTest || Car.AutoLapGoal>0))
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
        if (Car.Spin[I]<0.f) Car.Spin[I]+=360.f;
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
    FfbChannel->Reset();
    Car.TireState.bStartHoldAnchorValid=false;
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
    for (int32 I=0; I<4; ++I) PatchInfo[I].Reset();
}
