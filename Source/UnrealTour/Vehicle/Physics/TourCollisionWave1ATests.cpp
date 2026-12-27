#include "TourCollisionModel.h"
#include "TourContactSim.h"
#include "TourPhysicsCore.h"
#include "../../TourMode.h"
#include "../../Track/CircuitCollisions.h"
#include "../../Track/TourTrack.h"
#include "../../Track/TourTrackRegistry.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/AutomationTest.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PhysicsEngine/PhysicsSettings.h"

namespace TourCollisionWave1ATestInternal
{
struct FScopedHeadlessCollisionWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;
    TourDrive::FRoute Route;
    TSharedPtr<const FTourTiles> SharedTiles;

    explicit FScopedHeadlessCollisionWorld(const TCHAR* WorldName)
    {
        UWorld::InitializationValues IVS;
        IVS.InitializeScenes(true)
           .AllowAudioPlayback(false)
           .RequiresHitProxies(false)
           .CreatePhysicsScene(true)
           .CreateNavigation(false)
           .CreateAISystem(false)
           .ShouldSimulatePhysics(true)
           .EnableTraceCollision(true);

        World = UWorld::CreateWorld(EWorldType::Game, false, FName(WorldName),
            nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World) return;
        FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
        Context.SetCurrentWorld(World);

        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->bShouldSimulatePhysics = true;
        World->BeginPlay();

        Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
        if (Track)
        {
            Track->SetTrackId(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
            Track->FinishSpawning(FTransform::Identity);
            Route.InitFromSurvey(Track->GetSurvey());
            SharedTiles = TourContactSim::GetOrBuildTrackTiles(Track, Route);
        }
    }

    ~FScopedHeadlessCollisionWorld()
    {
        SharedTiles.Reset();
        if (World)
        {
            if (Track && !Track->IsActorBeingDestroyed())
            {
                Track->Destroy();
                Track = nullptr;
            }
            GEngine->DestroyWorldContext(World);
            World->DestroyWorld(false);
            World = nullptr;
        }
    }

    void StepWorld(float Dt = 1.f / 120.f) const
    {
        if (!World) return;
        ++GFrameCounter;
        World->Tick(LEVELTICK_All, Dt);
    }
};

struct FTestCarRig
{
    ATourDriver* Driver = nullptr;
    TSharedPtr<FTourContactSim> Sim;
    int32 LastEdge = 0;

    bool Spawn(FScopedHeadlessCollisionWorld& Env, ETourVehicleId VehicleId,
               const FTransform& SlotTx, const FVector& InitialVelCm)
    {
        Driver = FTourContactSim::SpawnCollisionTestDriverForTest(
            Env.World, Env.Track, Env.Route, VehicleId, SlotTx, InitialVelCm);
        if (!Driver) return false;
        LastEdge = Env.Route.Project(FVector2D(SlotTx.GetLocation())).Edge;
        Sim = MakeShared<FTourContactSim>(*Driver, Env.SharedTiles);
        return Sim.IsValid();
    }

    void BeginStep(const FScopedHeadlessCollisionWorld& Env, const TourContact::FControls& Ctrl)
    {
        if (!Driver || !Sim) return;
        const FVector Pos = Driver->GetActorLocation();
        LastEdge = Env.Route.Project(FVector2D(Pos), LastEdge).Edge;
        Sim->Begin(true, LastEdge, Ctrl);
    }

    void FinishStep(float Dt)
    {
        if (Sim) Sim->Finish(Dt);
    }

    void Destroy()
    {
        if (Sim) { Sim->Stop(); Sim.Reset(); }
        if (Driver) { FTourContactSim::DestroyTestDriverForTest(Driver); Driver = nullptr; }
    }

    ~FTestCarRig()
    {
        Destroy();
    }
};

struct FScopedTestWall
{
    UWorld* World = nullptr;
    AActor* Actor = nullptr;
    UBoxComponent* Box = nullptr;

    bool Spawn(UWorld* InWorld, const FVector& CenterCm, const FRotator& Rot,
               const FVector& HalfExtentCm, UPhysicalMaterial* PhysMat, bool bConcrete)
    {
        World = InWorld;
        if (!World) return false;
        FActorSpawnParameters Params;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        Actor = World->SpawnActor<AActor>(AActor::StaticClass(), CenterCm, Rot, Params);
        if (!Actor) return false;
        Box = NewObject<UBoxComponent>(Actor, bConcrete ? TEXT("TestConcreteParapet") : TEXT("TestArmcoWall"));
        Box->SetMobility(EComponentMobility::Static);
        Box->InitBoxExtent(HalfExtentCm);
        Box->SetCollisionProfileName(TEXT("BlockAll"));
        Box->SetGenerateOverlapEvents(false);
        Box->ComponentTags.Add(TourTrackCollision::TagBarrier);
        if (bConcrete) Box->ComponentTags.Add(TourTrackCollision::TagConcreteBarrier);
        if (PhysMat) Box->SetPhysMaterialOverride(PhysMat);
        Actor->SetRootComponent(Box);
        Box->SetWorldLocationAndRotation(CenterCm, Rot);
        Box->RegisterComponent();
        FTourContactSim::RegisterTestBarrierComponentForTest(World, Box);
        return true;
    }

    void Destroy()
    {
        if (World && Box)
        {
            FTourContactSim::UnregisterTestBarrierComponentForTest(World, Box);
        }
        if (Actor && !Actor->IsActorBeingDestroyed())
        {
            Actor->Destroy();
        }
        Actor = nullptr;
        Box = nullptr;
        World = nullptr;
    }

    ~FScopedTestWall()
    {
        Destroy();
    }
};
} // namespace TourCollisionWave1ATestInternal

// ============================================================================
// 1. Pure Unit Tests for TourCollisionModel.h Constants, Curves & POD Contract
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionModelUnitTest, "UnrealTour.Physics.Collision.ModelUnit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionModelUnitTest::RunTest(const FString&)
{
    using namespace TourCollisionModel;

    // 1. Verify named SI/cm constants & provenance invariants.
    TestTrue(TEXT("CarChassis friction realistic (0.18)"), FMath::IsNearlyEqual(CarChassisFriction, 0.18f, 1e-5f));
    TestTrue(TEXT("CarChassis static friction (0.22)"), FMath::IsNearlyEqual(CarChassisStaticFriction, 0.22f, 1e-5f));
    TestTrue(TEXT("CarChassis restitution (0.06)"), FMath::IsNearlyEqual(CarChassisRestitution, 0.06f, 1e-5f));
    TestTrue(TEXT("Armco PhysMat friction preserves TourBarrierTests (0.30)"),
             FMath::IsNearlyEqual(ArmcoPhysMatFriction, 0.30f, 1e-5f));
    TestTrue(TEXT("ConcreteWall friction (0.42)"), FMath::IsNearlyEqual(ConcreteWallFriction, 0.42f, 1e-5f));
    TestTrue(TEXT("TyreBarrier PhysMat friction >= 0.80"), TyreBarrierPhysMatFriction >= 0.80f);
    TestTrue(TEXT("Per-car depenetration cap 150 cm/s"), FMath::IsNearlyEqual(CarMaxDepenetrationVelCmS, 150.0f, 1e-5f));
    TestTrue(TEXT("Solver depenetration cap 250 cm/s"), FMath::IsNearlyEqual(SolverMaxDepenetrationVelCmS, 250.0f, 1e-5f));
    TestTrue(TEXT("InvMassScale strictly 1.0 (exact Newtonian momentum)"),
             FMath::IsNearlyEqual(ContactInvMassScale, 1.0, 1e-9));

    // Verify DefaultEngine.ini PhysicsSettings loaded properly.
    if (const UPhysicsSettings* PhysSettings = UPhysicsSettings::Get())
    {
        TestTrue(TEXT("Project BounceThresholdVelocity == 150 cm/s"),
                 FMath::IsNearlyEqual(PhysSettings->BounceThresholdVelocity, SolverBounceThresholdVelCmS, 1.0f));
        TestTrue(TEXT("Project MaxDepenetrationVelocity == 250 cm/s"),
                 FMath::IsNearlyEqual(PhysSettings->MaxDepenetrationVelocity, SolverMaxDepenetrationVelCmS, 1.0f));
        TestEqual(TEXT("Project SolverOptions PositionIterations == 8"),
                  PhysSettings->SolverOptions.PositionIterations, SolverPositionIterations);
        TestEqual(TEXT("Project SolverOptions VelocityIterations == 3"),
                  PhysSettings->SolverOptions.VelocityIterations, SolverVelocityIterations);
        TestEqual(TEXT("Project SolverOptions ProjectionIterations == 2"),
                  PhysSettings->SolverOptions.ProjectionIterations, SolverProjectionIterations);
        TestTrue(TEXT("Project CollisionMaxPushOutVelocity == 250 cm/s"),
                 FMath::IsNearlyEqual(PhysSettings->SolverOptions.CollisionMaxPushOutVelocity, SolverMaxDepenetrationVelCmS, 1.0f));
        TestTrue(TEXT("Project CollisionInitialOverlapDepenetrationVelocity == 150 cm/s"),
                 FMath::IsNearlyEqual(PhysSettings->SolverOptions.CollisionInitialOverlapDepenetrationVelocity,
                                      SolverInitialOverlapDepenetrationCmS, 1.0f));
    }

    // 2. Verify ComputeCarCarRestitution(ClosingVnMps).
    TestEqual(TEXT("Restitution zero at 0 m/s"), ComputeCarCarRestitution(0.0), 0.0);
    TestEqual(TEXT("Restitution zero at 0.8 m/s (light door rub)"), ComputeCarCarRestitution(0.8), 0.0);
    TestEqual(TEXT("Restitution zero at 1.2 m/s threshold"), ComputeCarCarRestitution(1.2), 0.0);
    const double E25 = ComputeCarCarRestitution(2.5);
    TestTrue(TEXT("Restitution ramps smoothly at 2.5 m/s (0 < e < 0.06)"), E25 > 0.01 && E25 < 0.055);
    TestTrue(TEXT("Restitution reaches nominal 0.06 at 4.0 m/s"),
             FMath::IsNearlyEqual(ComputeCarCarRestitution(4.0), 0.06, 1e-6));
    TestTrue(TEXT("Restitution holds 0.06 at 6.0 m/s (rear tap)"),
             FMath::IsNearlyEqual(ComputeCarCarRestitution(6.0), 0.06, 1e-6));
    const double E14 = ComputeCarCarRestitution(14.0);
    TestTrue(TEXT("Restitution tapers under carbon crush at 14 m/s (0.04 < e < 0.06)"), E14 > 0.04 && E14 < 0.06);
    TestTrue(TEXT("Restitution settles to 0.04 at 20 m/s severe crash"),
             FMath::IsNearlyEqual(ComputeCarCarRestitution(20.0), 0.04, 1e-6));
    TestEqual(TEXT("Restitution finite on negative/NaN input"), ComputeCarCarRestitution(-5.0), 0.0);

    // 3. Verify ClampHorizontalNormal(Normal).
    {
        bool bClamped = false;
        const FVector WedgedPos = ClampHorizontalNormal(FVector(0.0, 0.90, 0.43589).GetSafeNormal(), bClamped);
        TestTrue(TEXT("Side wedge normal (+0.436 Z) gets clamped"), bClamped);
        TestTrue(TEXT("Clamped normal is unit length"), FMath::IsNearlyEqual(WedgedPos.Size(), 1.0, 1e-6));
        TestTrue(TEXT("Clamped normal Z == +0.08 exactly"), FMath::IsNearlyEqual(WedgedPos.Z, 0.08, 1e-6));

        const FVector WedgedNeg = ClampHorizontalNormal(FVector(0.85, 0.25, -0.46).GetSafeNormal(), bClamped);
        TestTrue(TEXT("Negative wedge normal (-0.46 Z) gets clamped"), bClamped);
        TestTrue(TEXT("Negative clamped normal is unit length"), FMath::IsNearlyEqual(WedgedNeg.Size(), 1.0, 1e-6));
        TestTrue(TEXT("Negative clamped normal Z == -0.08 exactly"), FMath::IsNearlyEqual(WedgedNeg.Z, -0.08, 1e-6));

        const FVector AlreadyFlat = ClampHorizontalNormal(FVector(0.0, 0.99875, 0.05).GetSafeNormal(), bClamped);
        TestFalse(TEXT("Already flat normal (0.05 Z) untouched"), bClamped);
        TestTrue(TEXT("Flat normal Z preserved"), FMath::IsNearlyEqual(AlreadyFlat.Z, 0.05, 1e-4));

        const FVector GroundNormal = ClampHorizontalNormal(FVector(0.0, 0.05, 0.99875).GetSafeNormal(), bClamped);
        TestFalse(TEXT("Ground normal (0.999 Z >= 0.55) strictly untouched"), bClamped);
        TestTrue(TEXT("Ground normal Z preserved"), GroundNormal.Z > 0.99);
    }

    // 4. Verify CG pull offset & contact height alignment.
    TestTrue(TEXT("Huracan GT3 (0.42 m) CG offset == -8.0 cm"),
             FMath::IsNearlyEqual(ComputePhysicalCgOffsetCm(0.42), -8.0, 1e-6));
    TestTrue(TEXT("Porsche 992 (0.41 m) CG offset == -9.0 cm"),
             FMath::IsNearlyEqual(ComputePhysicalCgOffsetCm(0.41), -9.0, 1e-6));
    TestTrue(TEXT("Invalid CG height falls back to -8.5 cm"),
             FMath::IsNearlyEqual(ComputePhysicalCgOffsetCm(0.0), -8.5, 1e-6));
    TestTrue(TEXT("Contact pull blend 0.65 pulls 80 cm toward 41.5 cm by -25.025 cm"),
             FMath::IsNearlyEqual(ComputeContactHeightPullDeltaZCm(80.0, 41.5), -25.025, 1e-4));

    // 5. Verify SelectContactInvInertiaScale & SelectContactMaterialParams.
    TestTrue(TEXT("Car-Car mild rub InvInertiaScale == 0.58"),
             FMath::IsNearlyEqual(SelectContactInvInertiaScale(ECollisionSurface::CarChassis, 1.5), 0.58, 1e-6));
    TestTrue(TEXT("Car-Car severe shunt InvInertiaScale == 0.65"),
             FMath::IsNearlyEqual(SelectContactInvInertiaScale(ECollisionSurface::CarChassis, 10.0), 0.65, 1e-6));
    TestTrue(TEXT("Armco InvInertiaScale == 0.65"),
             FMath::IsNearlyEqual(SelectContactInvInertiaScale(ECollisionSurface::ArmcoBarrier, 8.0), 0.65, 1e-6));
    TestTrue(TEXT("Concrete InvInertiaScale == 0.65"),
             FMath::IsNearlyEqual(SelectContactInvInertiaScale(ECollisionSurface::ConcreteWall, 8.0), 0.65, 1e-6));
    TestTrue(TEXT("TyreWall InvInertiaScale == 0.45"),
             FMath::IsNearlyEqual(SelectContactInvInertiaScale(ECollisionSurface::TyreBarrier, 15.0), 0.45, 1e-6));

    const FContactMaterialParams ArmcoMat = SelectContactMaterialParams(ECollisionSurface::ArmcoBarrier, 10.0);
    const FContactMaterialParams ConcMat = SelectContactMaterialParams(ECollisionSurface::ConcreteWall, 10.0);
    const FContactMaterialParams TyreMat = SelectContactMaterialParams(ECollisionSurface::TyreBarrier, 10.0);
    TestTrue(TEXT("Concrete friction > Armco friction"), ConcMat.DynamicFriction > ArmcoMat.DynamicFriction);
    TestTrue(TEXT("TyreWall friction > Concrete friction"), TyreMat.DynamicFriction > ConcMat.DynamicFriction);
    TestTrue(TEXT("TyreWall restitution lowest (0.02)"), FMath::IsNearlyEqual(TyreMat.Restitution, 0.02, 1e-6));

    // 6. Verify PT post-solve stability envelope preserves horizontal velocity & local yaw while bounding Vz & roll/pitch.
    {
        const FQuat Rot = FRotator(0.0, 37.0, 0.0).Quaternion();
        FVector VelCmS(4000.0, -500.0, 420.0); // 4.2 m/s upward launch
        const FVector OrigLocalW(3.5, -2.8, 1.9); // huge roll/pitch + 1.9 rad/s yaw
        FVector AngVel = Rot.RotateVector(OrigLocalW);
        const bool bMod = ApplyPostSolveStabilityEnvelope(VelCmS, AngVel, Rot, /*bHasBarrierContact=*/true);
        TestTrue(TEXT("Barrier stability envelope triggers on excessive Vz & roll/pitch"), bMod);
        TestTrue(TEXT("Horizontal Vel.X untouched"), FMath::IsNearlyEqual(VelCmS.X, 4000.0, 1e-6));
        TestTrue(TEXT("Horizontal Vel.Y untouched"), FMath::IsNearlyEqual(VelCmS.Y, -500.0, 1e-6));
        TestTrue(TEXT("Post-envelope Vz <= 120 cm/s (1.2 m/s)"), VelCmS.Z <= 120.0001 && VelCmS.Z > 90.0);
        const FVector PostLocalW = Rot.UnrotateVector(AngVel);
        TestTrue(TEXT("Post-envelope local roll <= 1.2 rad/s"), FMath::Abs(PostLocalW.X) <= 1.2001);
        TestTrue(TEXT("Post-envelope local pitch <= 1.2 rad/s"), FMath::Abs(PostLocalW.Y) <= 1.2001);
        TestTrue(TEXT("Chassis-local yaw rate strictly untouched (1.9 rad/s)"),
                 FMath::IsNearlyEqual(PostLocalW.Z, 1.9, 1e-5));

        // Mild motion inside 75% knee is strictly unmodified.
        FVector MildV(3000.0, 0.0, 45.0);
        FVector MildW = Rot.RotateVector(FVector(0.3, -0.2, 0.8));
        TestFalse(TEXT("Mild motion inside knee strictly untouched"),
                  ApplyPostSolveStabilityEnvelope(MildV, MildW, Rot, false));
    }

    // 7. Verify FTourCollisionEvent POD merge semantics.
    {
        FTourCollisionEvent A;
        A.LocalDeltaVMps = FVector(-1.0, 2.0, 0.0);
        A.LocalPointM = FVector(1.5, 0.9, 0.0);
        A.ClosingVnMps = 2.0;
        A.TangentialVtMps = 10.0;
        A.OtherMassKg = 1300.0;
        A.Material = static_cast<uint8>(ECollisionSurface::CarChassis);
        A.bValid = true;

        FTourCollisionEvent B;
        B.LocalDeltaVMps = FVector(-0.5, 3.0, 0.0);
        B.LocalPointM = FVector(0.5, 1.0, 0.0);
        B.ClosingVnMps = 4.5;
        B.TangentialVtMps = 8.0;
        B.OtherMassKg = 2435.0;
        B.Material = static_cast<uint8>(ECollisionSurface::CarChassis);
        B.bValid = true;

        A.MergeSubstep(B);
        TestTrue(TEXT("Merged LocalDeltaVMps sums across substeps"),
                 A.LocalDeltaVMps.Equals(FVector(-1.5, 5.0, 0.0), 1e-6));
        TestTrue(TEXT("Merged ClosingVnMps takes peak"), FMath::IsNearlyEqual(A.ClosingVnMps, 4.5, 1e-6));
        TestTrue(TEXT("Merged TangentialVtMps takes peak"), FMath::IsNearlyEqual(A.TangentialVtMps, 10.0, 1e-6));
        TestTrue(TEXT("Merged stronger contact metadata wins"), FMath::IsNearlyEqual(A.OtherMassKg, 2435.0, 1e-6));
    }

    return !HasAnyErrors();
}

// ============================================================================
// 2. Live Headless Chaos Scenario 1: Side-by-Side Door Rub (150 km/h)
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionSideDoorRubTest, "UnrealTour.Physics.Collision.SideDoorRub",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionSideDoorRubTest::RunTest(const FString&)
{
    using namespace TourCollisionWave1ATestInternal;
    FScopedHeadlessCollisionWorld Env(TEXT("CollisionSideDoorRubWorld"));
    if (!TestNotNull(TEXT("World created"), Env.World) || !TestNotNull(TEXT("Track created"), Env.Track))
    {
        return false;
    }

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
    constexpr double ForwardSpeedMps = 150.0 / 3.6; // 41.67 m/s
    constexpr float Dt = 1.f / 120.f;

    // Place two real Huracan GT3s parallel on Hamilton Straight (st=80m), 2.15 m center-to-center
    // (car width = 2.05 m -> 10 cm initial door gap), then gently squeeze them together with
    // symmetric inward steering until door-to-door rub occurs at ~1.2-2.5 m/s closing speed.
    const FTransform TxA = Survey->TransformAtStationCm(8000.0, -107.5, 51.0);
    const FTransform TxB = Survey->TransformAtStationCm(8000.0, +107.5, 51.0);
    const FVector Fwd = TxA.GetRotation().GetForwardVector();
    const FVector Right = TxA.GetRotation().GetRightVector();

    FTestCarRig CarA, CarB;
    const FVector InitVelA = (Fwd * ForwardSpeedMps + Right * 0.9) * 100.0;
    const FVector InitVelB = (Fwd * ForwardSpeedMps - Right * 0.9) * 100.0;
    if (!TestTrue(TEXT("Spawn GT3 CarA"), CarA.Spawn(Env, ETourVehicleId::HuracanGt3, TxA, InitVelA)) ||
        !TestTrue(TEXT("Spawn GT3 CarB"), CarB.Spawn(Env, ETourVehicleId::HuracanGt3, TxB, InitVelB)))
    {
        return false;
    }

    // Verify PM_CarChassis is bound to both Chassis and welded ChassisCollider.
    const UPhysicalMaterial* PM = CarA.Driver->GetChassisPhysMat();
    if (TestNotNull(TEXT("PM_CarChassis created on ATourDriver"), PM))
    {
        TestTrue(TEXT("PM_CarChassis Friction == 0.18"), FMath::IsNearlyEqual(PM->Friction, 0.18f, 1e-4f));
        TestTrue(TEXT("PM_CarChassis Restitution == 0.06"), FMath::IsNearlyEqual(PM->Restitution, 0.06f, 1e-4f));
    }

    const double BaseZCm = TxA.GetLocation().Z;
    double PreContactClosingMps = 0.0;
    double MaxZLiftM = 0.0;
    double PeakYawRateDegS = 0.0;
    double MaxSepVelMps = 0.0;
    bool bSawCollisionEvent = false;
    int32 ContactStep = -1;
    int32 CleanSeparationStep = -1;
    FTourCollisionEvent BestEvent;

    for (int32 Step = 0; Step < 95; ++Step)
    {
        FVector PAPre, VAPre, WAPre, PBPre, VBPre, WBPre;
        FQuat RAPre, RBPre;
        FTourContactSim::GetTestDriverMotionForTest(CarA.Driver, PAPre, VAPre, WAPre, RAPre);
        FTourContactSim::GetTestDriverMotionForTest(CarB.Driver, PBPre, VBPre, WBPre, RBPre);

        // Approach cleanly via initial lateral closing velocity until door contact occurs,
        // hold neutral coast during the immediate 2-step impact restitution window, then
        // apply gentle 0.5 deg steer away to verify clean separation (< 0.35 s, zero magnetic sticking).
        TourContact::FControls CtrlA, CtrlB;
        CtrlA.Grip = 1.0;
        CtrlB.Grip = 1.0;
        if (bSawCollisionEvent && Step > ContactStep + 2)
        {
            CtrlA.Steer = -0.5; // 0.5 deg steer away
            CtrlB.Steer = +0.5;
        }

        CarA.BeginStep(Env, CtrlA);
        CarB.BeginStep(Env, CtrlB);
        Env.StepWorld(Dt);
        CarA.FinishStep(Dt);
        CarB.FinishStep(Dt);

        if (CarA.Driver->GetLastCollisionEvent().bValid)
        {
            if (!bSawCollisionEvent)
            {
                ContactStep = Step;
                PreContactClosingMps = FMath::Max(
                    CarA.Driver->GetLastCollisionEvent().ClosingVnMps,
                    ((VAPre - VBPre) | Right) * 0.01);
            }
            bSawCollisionEvent = true;
            if (CarA.Driver->GetLastCollisionEvent().SeverityScore() > BestEvent.SeverityScore())
            {
                BestEvent = CarA.Driver->GetLastCollisionEvent();
            }
        }

        FVector PA, VA, WA, PB, VB, WB;
        FQuat RA, RB;
        FTourContactSim::GetTestDriverMotionForTest(CarA.Driver, PA, VA, WA, RA);
        FTourContactSim::GetTestDriverMotionForTest(CarB.Driver, PB, VB, WB, RB);

        MaxZLiftM = FMath::Max(MaxZLiftM, (FMath::Max(PA.Z, PB.Z) - BaseZCm) * 0.01);
        if (!bSawCollisionEvent || Step <= ContactStep + 12)
        {
            PeakYawRateDegS = FMath::Max(PeakYawRateDegS,
                FMath::Max(FMath::Abs(FMath::RadiansToDegrees(WA.Z)), FMath::Abs(FMath::RadiansToDegrees(WB.Z))));
        }

        // Measure immediate post-collision lateral rebound over the 2-step impact window
        // before 0.5 deg steer-away begins separating the cars.
        if (bSawCollisionEvent && Step <= ContactStep + 2)
        {
            const double SepVelMps = ((VB - VA) | Right) * 0.01;
            MaxSepVelMps = FMath::Max(MaxSepVelMps, SepVelMps);
        }

        if (bSawCollisionEvent && Step > ContactStep + 2 && CleanSeparationStep < 0)
        {
            const double LatDistM = ((PB - PA) | Right) * 0.01;
            if (LatDistM >= 2.055 && !CarA.Driver->GetLastCollisionEvent().bValid)
            {
                CleanSeparationStep = Step;
            }
        }
    }

    const double EffRestitution = MaxSepVelMps / FMath::Max(0.1, PreContactClosingMps);
    const double SepTimeS = (CleanSeparationStep >= 0 && ContactStep >= 0)
        ? double(CleanSeparationStep - (ContactStep + 2)) * double(Dt)
        : 99.0;
    AddInfo(FString::Printf(
        TEXT("SideDoorRub (150 km/h, Vn=%.2f m/s): event=%d e_eff=%.4f maxSep=%.3f m/s maxZLift=%.4f m peakYaw=%.2f deg/s sepT=%.3f s otherMass=%.0f kg"),
        PreContactClosingMps, bSawCollisionEvent ? 1 : 0, EffRestitution, MaxSepVelMps,
        MaxZLiftM, PeakYawRateDegS, SepTimeS, BestEvent.OtherMassKg));

    TestTrue(TEXT("SideDoorRub triggered PT->GT FTourCollisionEvent"), bSawCollisionEvent);
    TestEqual(TEXT("SideDoorRub event material is CarChassis"),
              BestEvent.Material, static_cast<uint8>(TourCollisionModel::ECollisionSurface::CarChassis));
    TestTrue(TEXT("SideDoorRub event reports other car mass (~1300 kg)"),
             FMath::IsNearlyEqual(BestEvent.OtherMassKg, 1300.0, 25.0));
    TestTrue(FString::Printf(TEXT("SideDoorRub inelastic e_eff <= 0.08 (got %.4f)"), EffRestitution),
             EffRestitution <= 0.08);
    TestTrue(FString::Printf(TEXT("SideDoorRub MaxZLiftM <= 0.06 m (got %.4f)"), MaxZLiftM),
             MaxZLiftM <= 0.06);
    TestTrue(FString::Printf(TEXT("SideDoorRub bounded yaw rate <= 18 deg/s (got %.2f)"), PeakYawRateDegS),
             PeakYawRateDegS <= 18.0);
    TestTrue(FString::Printf(TEXT("SideDoorRub clean separation < 0.35 s under 0.5 deg steer (got %.3f s)"), SepTimeS),
             SepTimeS < 0.35);

    // Light 0.8 m/s door rub pass: verify zero elastic pop (e_eff <= 0.03) below 1.2 m/s threshold.
    CarA.Destroy();
    CarB.Destroy();
    {
        const FTransform LightTxA = Survey->TransformAtStationCm(8000.0, -104.5, 51.0);
        const FTransform LightTxB = Survey->TransformAtStationCm(8000.0, +104.5, 51.0);
        FTestCarRig LightA, LightB;
        if (TestTrue(TEXT("Spawn LightRub CarA"), LightA.Spawn(Env, ETourVehicleId::HuracanGt3, LightTxA,
                (Fwd * ForwardSpeedMps + Right * 0.40) * 100.0)) &&
            TestTrue(TEXT("Spawn LightRub CarB"), LightB.Spawn(Env, ETourVehicleId::HuracanGt3, LightTxB,
                (Fwd * ForwardSpeedMps - Right * 0.40) * 100.0)))
        {
            bool bLightHit = false;
            int32 LightHitStep = -1;
            double LightClosingMps = 0.80;
            double LightMaxSepMps = 0.0;
            double LightMaxZLiftM = 0.0;
            for (int32 Step = 0; Step < 40; ++Step)
            {
                FVector PAP, VAP, WAP, PBP, VBP, WBP;
                FQuat RAP, RBP;
                FTourContactSim::GetTestDriverMotionForTest(LightA.Driver, PAP, VAP, WAP, RAP);
                FTourContactSim::GetTestDriverMotionForTest(LightB.Driver, PBP, VBP, WBP, RBP);

                TourContact::FControls CA, CB;
                CA.Grip = 1.0; CB.Grip = 1.0;
                if (!bLightHit) { CA.Steer = +0.03; CB.Steer = -0.03; }
                LightA.BeginStep(Env, CA);
                LightB.BeginStep(Env, CB);
                Env.StepWorld(Dt);
                LightA.FinishStep(Dt);
                LightB.FinishStep(Dt);

                if (LightA.Driver->GetLastCollisionEvent().bValid)
                {
                    if (!bLightHit)
                    {
                        bLightHit = true;
                        LightHitStep = Step;
                        LightClosingMps = FMath::Max(0.4, ((VAP - VBP) | Right) * 0.01);
                    }
                }
                FVector PA, VA, WA, PB, VB, WB;
                FQuat RA, RB;
                FTourContactSim::GetTestDriverMotionForTest(LightA.Driver, PA, VA, WA, RA);
                FTourContactSim::GetTestDriverMotionForTest(LightB.Driver, PB, VB, WB, RB);
                LightMaxZLiftM = FMath::Max(LightMaxZLiftM, (FMath::Max(PA.Z, PB.Z) - BaseZCm) * 0.01);
                if (bLightHit && Step <= LightHitStep + 3)
                {
                    LightMaxSepMps = FMath::Max(LightMaxSepMps, ((VB - VA) | Right) * 0.01);
                }
            }
            const double LightEffE = LightMaxSepMps / FMath::Max(0.1, LightClosingMps);
            AddInfo(FString::Printf(
                TEXT("SideDoorRub Light (Vn=%.2f m/s): hit=%d e_eff=%.4f maxSep=%.3f m/s maxZLift=%.4f m"),
                LightClosingMps, bLightHit ? 1 : 0, LightEffE, LightMaxSepMps, LightMaxZLiftM));
            TestTrue(TEXT("Light 0.8 m/s door rub made contact"), bLightHit);
            TestTrue(FString::Printf(TEXT("Light 0.8 m/s rub zero elastic pop e_eff <= 0.03 (got %.4f)"), LightEffE),
                     LightEffE <= 0.03);
            TestTrue(FString::Printf(TEXT("Light 0.8 m/s rub MaxZLiftM <= 0.06 m (got %.4f)"), LightMaxZLiftM),
                     LightMaxZLiftM <= 0.06);
        }
    }

    return !HasAnyErrors();
}

// ============================================================================
// 3. Live Headless Chaos Scenario 2: Rear Tap & Exact SU7 vs GT3 Mass Ratio
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionRearTapMassRatioTest, "UnrealTour.Physics.Collision.RearTapAndMassRatio",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionRearTapMassRatioTest::RunTest(const FString&)
{
    using namespace TourCollisionWave1ATestInternal;
    FScopedHeadlessCollisionWorld Env(TEXT("CollisionRearTapWorld"));
    if (!TestNotNull(TEXT("World created"), Env.World) || !TestNotNull(TEXT("Track created"), Env.Track))
    {
        return false;
    }

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
    constexpr double LeadSpeedMps = 30.0;  // 108 km/h GT3 (1,300 kg)
    constexpr double TrailSpeedMps = 36.0; // 129.6 km/h SU7 Ultra (2,435 kg), DeltaV = 6.0 m/s
    constexpr float Dt = 1.f / 120.f;

    // SU7 half-length = 2.44 m; GT3 rear overhang from CG = 1.99 m (offset +0.35 m, half-length 2.34 m).
    // Placing centers 5.05 m apart leaves ~0.62 m clear bumper gap -> impacts cleanly after ~100 ms.
    const FTransform TxSu7 = Survey->TransformAtStationCm(7000.0, 0.0, 51.0);
    const FTransform TxGt3 = Survey->TransformAtStationCm(7505.0, 0.0, 51.0);
    const FVector Fwd = TxSu7.GetRotation().GetForwardVector();

    FTestCarRig Su7Rig, Gt3Rig;
    if (!TestTrue(TEXT("Spawn SU7 Ultra (2435 kg)"),
                  Su7Rig.Spawn(Env, ETourVehicleId::Su7Ultra, TxSu7, Fwd * (TrailSpeedMps * 100.0))) ||
        !TestTrue(TEXT("Spawn Huracan GT3 (1300 kg)"),
                  Gt3Rig.Spawn(Env, ETourVehicleId::HuracanGt3, TxGt3, Fwd * (LeadSpeedMps * 100.0))))
    {
        return false;
    }

    const double MassSu7 = Su7Rig.Driver->TireState.Profile.MassKg;
    const double MassGt3 = Gt3Rig.Driver->TireState.Profile.MassKg;
    TestTrue(TEXT("SU7 mass == 2435 kg"), FMath::IsNearlyEqual(MassSu7, 2435.0, 1.0));
    TestTrue(TEXT("GT3 mass == 1300 kg"), FMath::IsNearlyEqual(MassGt3, 1300.0, 1.0));

    TourContact::FControls Coast;
    Coast.Grip = 1.0;

    bool bImpactStarted = false;
    int32 ImpactFrame = -1;
    double PreVSu7Mps = TrailSpeedMps;
    double PreVGt3Mps = LeadSpeedMps;
    double PostVSu7Mps = 0.0;
    double PostVGt3Mps = 0.0;
    double BaseZCm = 51.0;
    double MaxZLiftM = 0.0;
    double PeakPitchDeg = 0.0;
    bool bSu7EventValid = false;
    bool bGt3EventValid = false;
    double Su7SeenOtherMass = 0.0;
    double Gt3SeenOtherMass = 0.0;

    for (int32 Step = 0; Step < 60; ++Step)
    {
        FVector PSu7Pre, VSu7Pre, WSu7Pre, PGt3Pre, VGt3Pre, WGt3Pre;
        FQuat RSu7Pre, RGt3Pre;
        FTourContactSim::GetTestDriverMotionForTest(Su7Rig.Driver, PSu7Pre, VSu7Pre, WSu7Pre, RSu7Pre);
        FTourContactSim::GetTestDriverMotionForTest(Gt3Rig.Driver, PGt3Pre, VGt3Pre, WGt3Pre, RGt3Pre);

        if (Step == 4)
        {
            BaseZCm = 0.5 * (PSu7Pre.Z + PGt3Pre.Z);
        }

        Su7Rig.BeginStep(Env, Coast);
        Gt3Rig.BeginStep(Env, Coast);
        Env.StepWorld(Dt);
        Su7Rig.FinishStep(Dt);
        Gt3Rig.FinishStep(Dt);

        FVector PSu7, VSu7, WSu7, PGt3, VGt3, WGt3;
        FQuat RSu7, RGt3;
        FTourContactSim::GetTestDriverMotionForTest(Su7Rig.Driver, PSu7, VSu7, WSu7, RSu7);
        FTourContactSim::GetTestDriverMotionForTest(Gt3Rig.Driver, PGt3, VGt3, WGt3, RGt3);

        const FTourCollisionEvent& EvSu7 = Su7Rig.Driver->GetLastCollisionEvent();
        const FTourCollisionEvent& EvGt3 = Gt3Rig.Driver->GetLastCollisionEvent();
        if (EvSu7.bValid)
        {
            bSu7EventValid = true;
            Su7SeenOtherMass = EvSu7.OtherMassKg;
        }
        if (EvGt3.bValid)
        {
            bGt3EventValid = true;
            Gt3SeenOtherMass = EvGt3.OtherMassKg;
        }

        if (!bImpactStarted && (EvSu7.bValid || EvGt3.bValid))
        {
            bImpactStarted = true;
            ImpactFrame = Step;
            PreVSu7Mps = (VSu7Pre | Fwd) * 0.01;
            PreVGt3Mps = (VGt3Pre | Fwd) * 0.01;
        }

        if (Step >= 4)
        {
            MaxZLiftM = FMath::Max(MaxZLiftM, (FMath::Max(PSu7.Z, PGt3.Z) - BaseZCm) * 0.01);
            PeakPitchDeg = FMath::Max(PeakPitchDeg,
                FMath::Max(FMath::Abs(RSu7.Rotator().Pitch), FMath::Abs(RGt3.Rotator().Pitch)));
        }

        // Sample post-impact velocities 1 step (8.3 ms) after real contact onset so impulse finishes
        // before differential aero/rolling drag between 1300 kg GT3 and 2435 kg SU7 erodes separation.
        if (bImpactStarted && Step == ImpactFrame + 1)
        {
            PostVSu7Mps = (VSu7 | Fwd) * 0.01;
            PostVGt3Mps = (VGt3 | Fwd) * 0.01;
        }
    }

    const double PreMomentum = MassSu7 * PreVSu7Mps + MassGt3 * PreVGt3Mps;
    const double PostMomentum = MassSu7 * PostVSu7Mps + MassGt3 * PostVGt3Mps;
    const double MomentumErrorPct = FMath::Abs(PostMomentum - PreMomentum) / FMath::Max(1.0, PreMomentum) * 100.0;
    const double DeltaVSu7 = FMath::Abs(PostVSu7Mps - PreVSu7Mps);
    const double DeltaVGt3 = FMath::Abs(PostVGt3Mps - PreVGt3Mps);
    const double MassDeltaVRatio = DeltaVSu7 > 0.05 ? (DeltaVGt3 / DeltaVSu7) : 0.0;
    const double PreClosing = FMath::Max(0.1, PreVSu7Mps - PreVGt3Mps);
    const double PostSep = FMath::Max(0.0, PostVGt3Mps - PostVSu7Mps);
    const double EffRestitution = PostSep / PreClosing;

    AddInfo(FString::Printf(
        TEXT("RearTap SU7(2435kg)->GT3(1300kg): pre=(%.2f,%.2f) post=(%.2f,%.2f) dV_GT3/dV_SU7=%.3f (theory 1.873) momErr=%.2f%% e_eff=%.4f maxZLift=%.4f m peakPitch=%.2f deg"),
        PreVSu7Mps, PreVGt3Mps, PostVSu7Mps, PostVGt3Mps, MassDeltaVRatio, MomentumErrorPct, EffRestitution, MaxZLiftM, PeakPitchDeg));

    TestTrue(TEXT("RearTap collision occurred with valid PT->GT events"), bImpactStarted && bSu7EventValid && bGt3EventValid);
    TestTrue(TEXT("SU7 event reports GT3 mass (~1300 kg)"), FMath::IsNearlyEqual(Su7SeenOtherMass, 1300.0, 25.0));
    TestTrue(TEXT("GT3 event reports SU7 mass (~2435 kg)"), FMath::IsNearlyEqual(Gt3SeenOtherMass, 2435.0, 25.0));
    TestTrue(FString::Printf(TEXT("Linear momentum conserved <= 3%% (got %.2f%%)"), MomentumErrorPct),
             MomentumErrorPct <= 3.0);
    TestTrue(FString::Printf(TEXT("Exact mass-ratio dV_GT3/dV_SU7 in [1.65, 2.10] (got %.3f)"), MassDeltaVRatio),
             MassDeltaVRatio >= 1.65 && MassDeltaVRatio <= 2.10);
    TestTrue(FString::Printf(TEXT("Inelastic rear tap e_eff in [0.04, 0.12] (got %.4f)"), EffRestitution),
             EffRestitution >= 0.04 && EffRestitution <= 0.12);
    TestTrue(FString::Printf(TEXT("RearTap MaxZLiftM <= 0.08 m (got %.4f)"), MaxZLiftM),
             MaxZLiftM <= 0.08);
    TestTrue(FString::Printf(TEXT("RearTap PeakPitchDeg <= 4.0 deg (got %.2f)"), PeakPitchDeg),
             PeakPitchDeg <= 4.0);

    return !HasAnyErrors();
}

// ============================================================================
// 4. Live Headless Chaos Scenario 3: Oblique Armco & Concrete Scrape (All 3 Cars)
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionObliqueBarrierTest, "UnrealTour.Physics.Collision.ObliqueBarrierScrape",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionObliqueBarrierTest::RunTest(const FString&)
{
    using namespace TourCollisionWave1ATestInternal;
    FScopedHeadlessCollisionWorld Env(TEXT("CollisionObliqueBarrierWorld"));
    if (!TestNotNull(TEXT("World created"), Env.World) || !TestNotNull(TEXT("Track created"), Env.Track))
    {
        return false;
    }

    // Verify TrackStructures concrete tagging & PM_ConcreteWall wiring.
    TestTrue(TEXT("TrackStructures tagged TourConcreteBarrier"),
             TourTrackCollision::IsConcreteBarrier(Env.Track->GetTrackStructures()));
    const UPhysicalMaterial* ConcretePM = Env.Track->GetConcreteWallPhysMat();
    if (TestNotNull(TEXT("ATourTrack::GetConcreteWallPhysMat valid"), ConcretePM))
    {
        TestTrue(TEXT("PM_ConcreteWall Friction == 0.42"), FMath::IsNearlyEqual(ConcretePM->Friction, 0.42f, 1e-4f));
        TestTrue(TEXT("PM_ConcreteWall Restitution == 0.07"), FMath::IsNearlyEqual(ConcretePM->Restitution, 0.07f, 1e-4f));
    }

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
    constexpr double SpeedMps = 160.0 / 3.6; // 44.44 m/s
    constexpr double AngleDeg = 20.0;
    constexpr float Dt = 1.f / 120.f;

    const FTransform StraightTx = Survey->TransformAtStationCm(10000.0, 0.0, 51.0);
    const FVector WallFwd = StraightTx.GetRotation().GetForwardVector();
    const FVector WallRight = StraightTx.GetRotation().GetRightVector();

    const ETourVehicleId Vehicles[3] = {
        ETourVehicleId::Su7Ultra,
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R
    };

    for (bool bConcrete : {false, true})
    {
        for (ETourVehicleId VehId : Vehicles)
        {
            const TCHAR* VehName = TourVehicleRegistry::ByKind(VehId).Id;
            const TCHAR* WallName = bConcrete ? TEXT("Concrete") : TEXT("Armco");

            const double AngleRad = FMath::DegreesToRadians(AngleDeg);
            const FVector ApproachDir = (WallFwd * FMath::Cos(AngleRad) + WallRight * FMath::Sin(AngleRad)).GetSafeNormal();
            const FTransform CarTx(ApproachDir.Rotation(), StraightTx.GetLocation() - WallRight * 260.0);

            FTestCarRig Rig;
            if (!TestTrue(FString::Printf(TEXT("Spawn %s for %s oblique scrape"), VehName, WallName),
                          Rig.Spawn(Env, VehId, CarTx, ApproachDir * (SpeedMps * 100.0))))
            {
                continue;
            }

            // Place a clean continuous barrier wall parallel to Hamilton Straight on the right side
            // (registered with FTourContactSimManager just like Track Guardrails / TrackStructures).
            FScopedTestWall Wall;
            const FVector WallCenter = StraightTx.GetLocation() + WallFwd * 2500.0 + WallRight * 340.0 + FVector(0.0, 0.0, 45.0);
            UPhysicalMaterial* WallPM = bConcrete ? Env.Track->GetConcreteWallPhysMat() : Env.Track->GetArmcoPhysMat();
            if (!TestTrue(FString::Printf(TEXT("Spawn %s test wall for %s"), WallName, VehName),
                          Wall.Spawn(Env.World, WallCenter, WallFwd.Rotation(), FVector(5000.0, 30.0, 120.0), WallPM, bConcrete)))
            {
                continue;
            }

            const double BaseZCm = CarTx.GetLocation().Z;
            const double InwardClosingMps = SpeedMps * FMath::Sin(AngleRad); // ~15.2 m/s
            double MaxZLiftM = 0.0;
            double MaxReboundInwardMps = 0.0;
            bool bSawEvent = false;
            FTourCollisionEvent BestEv;
            int32 ContactStep = -1;
            double PostFwdMps = 0.0;

            TourContact::FControls Coast;
            Coast.Grip = 1.0;

            for (int32 Step = 0; Step < 90; ++Step)
            {
                Rig.BeginStep(Env, Coast);
                Env.StepWorld(Dt);
                Rig.FinishStep(Dt);

                FVector P, V, W;
                FQuat R;
                FTourContactSim::GetTestDriverMotionForTest(Rig.Driver, P, V, W, R);
                MaxZLiftM = FMath::Max(MaxZLiftM, (P.Z - BaseZCm) * 0.01);

                const FTourCollisionEvent& Ev = Rig.Driver->GetLastCollisionEvent();
                if (Ev.bValid)
                {
                    if (!bSawEvent) ContactStep = Step;
                    bSawEvent = true;
                    if (Ev.SeverityScore() > BestEv.SeverityScore()) BestEv = Ev;
                }

                if (bSawEvent)
                {
                    // Rebound away from wall is along -WallRight.
                    const double ReboundMps = FMath::Max(0.0, -(V | WallRight) * 0.01);
                    MaxReboundInwardMps = FMath::Max(MaxReboundInwardMps, ReboundMps);
                    if (Step == ContactStep + 20)
                    {
                        PostFwdMps = (V | WallFwd) * 0.01;
                    }
                }
            }

            if (PostFwdMps <= 0.0)
            {
                FVector P, V, W; FQuat R;
                FTourContactSim::GetTestDriverMotionForTest(Rig.Driver, P, V, W, R);
                PostFwdMps = (V | WallFwd) * 0.01;
            }

            const double EffRestitution = MaxReboundInwardMps / FMath::Max(0.1, InwardClosingMps);
            const double FwdRetainPct = (PostFwdMps / (SpeedMps * FMath::Cos(AngleRad))) * 100.0;
            const uint8 ExpectedMat = static_cast<uint8>(bConcrete
                ? TourCollisionModel::ECollisionSurface::ConcreteWall
                : TourCollisionModel::ECollisionSurface::ArmcoBarrier);

            AddInfo(FString::Printf(
                TEXT("ObliqueBarrier [%s vs %s @ 20deg 160km/h]: event=%d mat=%u e_eff=%.4f rebound=%.2f m/s fwdRetain=%.1f%% maxZLift=%.4f m"),
                VehName, WallName, bSawEvent ? 1 : 0, BestEv.Material, EffRestitution,
                MaxReboundInwardMps, FwdRetainPct, MaxZLiftM));

            TestTrue(FString::Printf(TEXT("%s vs %s emitted PT->GT FTourCollisionEvent"), VehName, WallName), bSawEvent);
            TestEqual(FString::Printf(TEXT("%s vs %s material tagged accurately"), VehName, WallName),
                      BestEv.Material, ExpectedMat);
            TestEqual(FString::Printf(TEXT("%s vs %s static barrier OtherMassKg == 0"), VehName, WallName),
                      BestEv.OtherMassKg, 0.0);
            TestTrue(FString::Printf(TEXT("%s vs %s e_eff <= 0.10 (got %.4f)"), VehName, WallName, EffRestitution),
                     EffRestitution <= 0.10);
            TestTrue(FString::Printf(TEXT("%s vs %s MaxZLiftM <= 0.12 m, zero parapet vault (got %.4f)"),
                                     VehName, WallName, MaxZLiftM),
                     MaxZLiftM <= 0.12);
            TestTrue(FString::Printf(TEXT("%s vs %s clean tangential deflection (fwdRetain >= 50%%, got %.1f%%)"),
                                     VehName, WallName, FwdRetainPct),
                     FwdRetainPct >= 50.0);
        }
    }

    return !HasAnyErrors();
}

// ============================================================================
// 5. Non-Collision 960 Hz Determinism & Zero-Regression Invariants
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionCleanDeterminismTest, "UnrealTour.Physics.Collision.CleanDeterminismParity",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionCleanDeterminismTest::RunTest(const FString&)
{
    using namespace TourCollisionWave1ATestInternal;
    FScopedHeadlessCollisionWorld Env(TEXT("CollisionCleanDeterminismWorld"));
    if (!TestNotNull(TEXT("World created"), Env.World) || !TestNotNull(TEXT("Track created"), Env.Track))
    {
        return false;
    }

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
    const FTransform StartTx = Survey->TransformAtStationCm(6000.0, 0.0, 51.0);
    const FVector InitVelCm = StartTx.GetRotation().GetForwardVector() * 4000.0; // 40 m/s
    constexpr float Dt = 1.f / 60.f;

    auto RunCleanPass = [&](uint64& OutDigest, int32& OutCollisionEvents, FVector& OutPos, FVector& OutVel) -> bool
    {
        FTestCarRig Rig;
        if (!Rig.Spawn(Env, ETourVehicleId::HuracanGt3, StartTx, InitVelCm)) return false;

        // Verify strict zero-regression invariants on Chassis during clean driving.
        TestTrue(TEXT("GT3 Chassis MassKg unchanged (1300 kg)"),
                 FMath::IsNearlyEqual(Rig.Driver->TireState.Profile.MassKg, 1300.0, 1e-3));
        TestTrue(TEXT("GT3 Chassis AngularDamping == 0.0"),
                 FMath::IsNearlyEqual(Rig.Driver->GetRootComponent()
                     ? Cast<UBoxComponent>(Rig.Driver->GetRootComponent())->GetAngularDamping() : -1.f, 0.0f, 1e-6f));
        if (const UBoxComponent* Box = Cast<UBoxComponent>(Rig.Driver->GetRootComponent()))
        {
            TestTrue(TEXT("GT3 Chassis GetScaledBoxExtent unchanged"),
                     Box->GetScaledBoxExtent().Equals(TourVehicleRegistry::Gt3CollisionExtentCm, 1e-3));
        }

        uint64 Digest = 14695981039346656037ULL;
        OutCollisionEvents = 0;

        for (int32 Frame = 0; Frame < 60; ++Frame)
        {
            TourContact::FControls Ctrl;
            Ctrl.Pedal = Frame < 35 ? 0.72 : 0.0;
            Ctrl.Brake = Frame >= 40 ? 0.45 : 0.0;
            Ctrl.Steer = 0.25 * FMath::Sin(double(Frame) * 0.12);
            Ctrl.Grip = 1.0;

            Rig.BeginStep(Env, Ctrl);
            Env.StepWorld(Dt);
            Rig.FinishStep(Dt);

            if (Rig.Driver->GetLastCollisionEvent().bValid)
            {
                ++OutCollisionEvents;
            }

            FVector P, V, W; FQuat R;
            FTourContactSim::GetTestDriverMotionForTest(Rig.Driver, P, V, W, R);
            const uint64 H = TourPhysics::HashBody(double(Frame) * Dt, P * 0.01, V * 0.01, R, Ctrl.Steer);
            Digest ^= H;
            Digest *= 1099511628211ULL;
            OutPos = P;
            OutVel = V;
        }

        OutDigest = Digest;
        return true;
    };

    uint64 DigestA = 0, DigestB = 0;
    int32 EventsA = -1, EventsB = -1;
    FVector PosA, VelA, PosB, VelB;
    TestTrue(TEXT("Clean pass A succeeded"), RunCleanPass(DigestA, EventsA, PosA, VelA));
    TestTrue(TEXT("Clean pass B succeeded"), RunCleanPass(DigestB, EventsB, PosB, VelB));
    TestEqual(TEXT("Clean pass A executed 0 collision events"), EventsA, 0);
    TestEqual(TEXT("Clean pass B executed 0 collision events"), EventsB, 0);
    TestEqual(TEXT("Clean non-collision 960 Hz digest bit-identical across runs"), DigestA, DigestB);
    TestTrue(TEXT("Final position bit-identical"), PosA == PosB);
    TestTrue(TEXT("Final velocity bit-identical"), VelA == VelB);

    return !HasAnyErrors();
}
#endif
