#include "TourCollisionModel.h"
#include "TourContactSim.h"
#include "TourPhysicsCore.h"
#include "TourSurface.h"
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
#include "PhysicsEngine/BodySetup.h"
#include "ProceduralMeshComponent.h"

namespace TourCollisionWave1BTestInternal
{
struct FScopedTrackCollisionWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;
    TourDrive::FRoute Route;
    TSharedPtr<const FTourTiles> SharedTiles;

    FScopedTrackCollisionWorld(const TCHAR* WorldName, TourTrackRegistry::ETourCircuitId CircuitId)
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
            Track->SetTrackId(CircuitId);
            Track->FinishSpawning(FTransform::Identity);
            Route.InitFromSurvey(Track->GetSurvey());
            SharedTiles = TourContactSim::GetOrBuildTrackTiles(Track, Route);
        }
    }

    ~FScopedTrackCollisionWorld()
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

struct FCarRig
{
    ATourDriver* Driver = nullptr;
    TSharedPtr<FTourContactSim> Sim;
    int32 LastEdge = 0;

    bool Spawn(FScopedTrackCollisionWorld& Env, ETourVehicleId VehicleId,
               const FTransform& SlotTx, const FVector& InitialVelCm)
    {
        Driver = FTourContactSim::SpawnCollisionTestDriverForTest(
            Env.World, Env.Track, Env.Route, VehicleId, SlotTx, InitialVelCm);
        if (!Driver) return false;
        LastEdge = Env.Route.Project3D(SlotTx.GetLocation()).Edge;
        Sim = MakeShared<FTourContactSim>(*Driver, Env.SharedTiles);
        return Sim.IsValid();
    }

    void BeginStep(const FScopedTrackCollisionWorld& Env, const TourContact::FControls& Ctrl)
    {
        if (!Driver || !Sim) return;
        const FVector Pos = Driver->GetActorLocation();
        LastEdge = Env.Route.Project3D(Pos, LastEdge).Edge;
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

    ~FCarRig()
    {
        Destroy();
    }
};
} // namespace TourCollisionWave1BTestInternal

// ============================================================================
// 1. Wave 1B Pure Unit Tests & 3-Car Chamfered Hull / Ribbon / Floor / Damping
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionWave1BUnitTest, "UnrealTour.Physics.Collision.Wave1BModelUnit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionWave1BUnitTest::RunTest(const FString&)
{
    using namespace TourCollisionModel;

    // 1. Verify 16-vertex boat-tapered chamfered convex hull geometry for all 3 vehicles.
    const ETourVehicleId Vehicles[3] = {
        ETourVehicleId::Su7Ultra,
        ETourVehicleId::HuracanGt3,
        ETourVehicleId::Porsche992Gt3R
    };
    for (ETourVehicleId VehId : Vehicles)
    {
        const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::ByKind(VehId);
        const TArray<FVector> Verts = BuildChamferedHullVertices(Spec.ChamferedHullSpec);
        TestEqual(FString::Printf(TEXT("%s chamfered hull has exact 16 vertices"), Spec.Id),
                  Verts.Num(), ChamferedHullVertexCount);

        FBox HullBox(ForceInit);
        double MaxYAtFrontNose = 0.0;
        double MaxYAtRearTail = 0.0;
        double MaxYAtUpperTier = 0.0;
        for (const FVector& V : Verts)
        {
            HullBox += V;
            if (FMath::IsNearlyEqual(V.X, Spec.ChamferedHullSpec.FrontNoseXCm, 0.1))
                MaxYAtFrontNose = FMath::Max(MaxYAtFrontNose, FMath::Abs(V.Y));
            if (FMath::IsNearlyEqual(V.X, Spec.ChamferedHullSpec.RearTailXCm, 0.1))
                MaxYAtRearTail = FMath::Max(MaxYAtRearTail, FMath::Abs(V.Y));
            if (FMath::IsNearlyEqual(V.Z, HullUpperShoulderZCm, 0.1))
                MaxYAtUpperTier = FMath::Max(MaxYAtUpperTier, FMath::Abs(V.Y));
        }

        const double NoseTaperCm = Spec.ChamferedHullSpec.MidHalfWidthCm - MaxYAtFrontNose;
        const double RearTaperCm = Spec.ChamferedHullSpec.MidHalfWidthCm - MaxYAtRearTail;
        TestTrue(FString::Printf(TEXT("%s front nose tapers inward 24..32 cm/side (got %.1f cm)"), Spec.Id, NoseTaperCm),
                 NoseTaperCm >= 24.0 && NoseTaperCm <= 32.0);
        TestTrue(FString::Printf(TEXT("%s rear diffuser tapers inward 16..22 cm/side (got %.1f cm)"), Spec.Id, RearTaperCm),
                 RearTaperCm >= 16.0 && RearTaperCm <= 22.0);
        TestTrue(FString::Printf(TEXT("%s flat belly at Z=-32 cm (18 cm above ground)"), Spec.Id),
                 FMath::IsNearlyEqual(HullBox.Min.Z, -32.0, 0.01));
        TestTrue(FString::Printf(TEXT("%s upper shoulder at Z=+32 cm with -8 cm side inset"), Spec.Id),
                 FMath::IsNearlyEqual(HullBox.Max.Z, +32.0, 0.01) &&
                 FMath::IsNearlyEqual(MaxYAtUpperTier, Spec.ChamferedHullSpec.MidHalfWidthCm - 8.0, 0.01));
        if (VehId == ETourVehicleId::Su7Ultra)
        {
            TestTrue(TEXT("SU7 chamfered hull nose extends cleanly to +256 cm (eliminates 16 cm splitter clip)"),
                     FMath::IsNearlyEqual(HullBox.Max.X, +256.0, 0.1));
        }
    }

    // 2. Verify EvaluateTyreCrushForceN unilateral Kelvin-Voigt law & constants.
    TestTrue(TEXT("TyreCrush depth D_crush == 0.65 m"), FMath::IsNearlyEqual(TyreCrushDepthM, 0.65, 1e-6));
    TestTrue(TEXT("TyreCrush k1 == 90 kN/m"), FMath::IsNearlyEqual(TyreCrushStiffnessK1NPerM, 90000.0, 1e-3));
    TestTrue(TEXT("TyreCrush k2 == 280 kN/m^2"), FMath::IsNearlyEqual(TyreCrushStiffnessK2NPerM2, 280000.0, 1e-3));
    TestTrue(TEXT("TyreCrush c_crush == 38 kN*s/m"), FMath::IsNearlyEqual(TyreCrushDampingCNsPerM, 38000.0, 1e-3));
    TestTrue(TEXT("TyreCrush nominal separation offset == 0.55 m"),
             FMath::IsNearlyEqual(TyreCrushMaxSeparationOffsetM, 0.55, 1e-6));
    TestTrue(TEXT("TyreCrush friction mu == 0.72"), FMath::IsNearlyEqual(TyreCrushFrictionMu, 0.72, 1e-6));
    {
        const double ExpectedF = 90000.0 * 0.4 + 280000.0 * 0.16 + 38000.0 * 10.0;
        TestTrue(TEXT("Kelvin-Voigt formula matches k1*x + k2*x^2 + c*x_dot exactly"),
                 FMath::IsNearlyEqual(EvaluateTyreCrushForceN(0.4, 10.0), ExpectedF, 1e-3));
        TestEqual(TEXT("Kelvin-Voigt unilateral clamp >= 0 on rapid rebound (zero spring-back)"),
                  EvaluateTyreCrushForceN(0.2, -10.0), 0.0);
        TestTrue(TEXT("Controlled separation offset == 0.55 m at moderate speed (15 m/s)"),
                 FMath::IsNearlyEqual(ComputeTyreCrushAllowedOffsetM(15.0), 0.55, 1e-6));
        TestTrue(TEXT("Controlled separation offset bounded <= 1.05 m at severe speed"),
                 ComputeTyreCrushAllowedOffsetM(50.0) <= TyreCrushHardCoreOffsetM + 1e-6);
    }

    // 3. Verify EvaluateFloor asymmetric rebound damping (FloorReboundDampRatio = 0.45):
    //    strictly bit-identical for Pen <= 0 and Vz <= 0; attenuated strictly for Pen > 0 && Vz > 0.
    {
        TestTrue(TEXT("FloorReboundDampRatio == 0.45"), FMath::IsNearlyEqual(FloorReboundDampRatio, 0.45, 1e-6));
        TourSurface::FFloorConfig C;
        const auto NoContactUp = TourSurface::EvaluateFloor(0.10, 0.0, 0.0, +2.0, 40.0, C);
        TestTrue(TEXT("EvaluateFloor non-bottoming strictly untouched during upward Vz"),
                 !NoContactUp.bTouching && NoContactUp.NormalForceN == 0.0);

        const auto StaticPen = TourSurface::EvaluateFloor(0.015, 0.0, 0.0, 0.0, 20.0, C);
        const auto CompressPen = TourSurface::EvaluateFloor(0.015, 0.0, 0.0, -0.5, 20.0, C);
        const auto ReboundPen = TourSurface::EvaluateFloor(0.015, 0.0, 0.0, +0.2, 20.0, C);
        const auto FastReboundPen = TourSurface::EvaluateFloor(0.015, 0.0, 0.0, +5.0, 20.0, C);
        const double ExpectedReboundPerAxle = FMath::Max(0.0, C.StiffnessNPerM * 0.010 - 0.45 * C.DamperNsPerM * 0.2);
        TestTrue(TEXT("EvaluateFloor compression adds full downward damping"),
                 CompressPen.NormalForceN > StaticPen.NormalForceN);
        TestTrue(TEXT("EvaluateFloor upward rebound attenuated by 0.45 * Damp * Vz"),
                 FMath::IsNearlyEqual(ReboundPen.FrontForceN, ExpectedReboundPerAxle, 1e-4) &&
                 ReboundPen.NormalForceN < StaticPen.NormalForceN);
        TestEqual(TEXT("EvaluateFloor fast upward rebound clamps unilaterally at 0 N (never pulls down)"),
                  FastReboundPen.NormalForceN, 0.0);
    }

    // 4. Verify transient post-impact structural damping (strictly 0 in clean driving, decays over Tau=0.22 s).
    {
        FPostImpactDampingState St;
        TestFalse(TEXT("Clean driving below 0.6 m/s never triggers post-impact damping"),
                  TriggerPostImpactDamping(St, 0.55));
        TestFalse(TEXT("Post-impact damping stays inactive"), St.IsActive());
        FVector LinImp, DelW;
        TestFalse(TEXT("ComputePostImpactDampingStep returns false with 0 ops when inactive"),
                  ComputePostImpactDampingStep(St, FVector(30.0, 0.0, 2.0), FVector(1.0, 1.0, 1.0),
                                               FQuat::Identity, 1300.0, 1.0 / 120.0, LinImp, DelW));

        TestTrue(TEXT("Collision DeltaV = 4.5 m/s triggers full Env = 1.0"),
                 TriggerPostImpactDamping(St, 4.5));
        TestTrue(TEXT("Full Env == 1.0"), FMath::IsNearlyEqual(St.Envelope, 1.0, 1e-6));
        TestTrue(TEXT("Active damping damps vertical Vz and roll/pitch > yaw"),
                 ComputePostImpactDampingStep(St, FVector(30.0, 0.0, 1.5), FVector(2.0, -2.0, 2.0),
                                              FQuat::Identity, 1300.0, 1.0 / 120.0, LinImp, DelW));
        TestTrue(TEXT("Damping opposes upward Vz without altering horizontal velocity"),
                 LinImp.Z < -10.0 && LinImp.X == 0.0 && LinImp.Y == 0.0);
        TestTrue(TEXT("Roll/pitch angular damping stronger than yaw damping (4.0 vs 1.2 s^-1)"),
                 FMath::Abs(DelW.X) > FMath::Abs(DelW.Z) * 2.5 &&
                 FMath::Abs(DelW.Y) > FMath::Abs(DelW.Z) * 2.5);

        DecayPostImpactDamping(St, PostImpactDampTauS);
        TestTrue(TEXT("Envelope decays by 1/e after Tau=0.22 s"),
                 FMath::IsNearlyEqual(St.Envelope, FMath::Exp(-1.0), 1e-4));
        for (int32 I = 0; I < 20; ++I) DecayPostImpactDamping(St, 0.15);
        TestEqual(TEXT("Envelope returns cleanly to exact 0.0"), St.Envelope, 0.0);
    }

    // 5. Live Chaos verification: all 3 cars own welded 16-vert bContributeToMass=false convex hull
    //    while preserving exact Chassis MassKg, COM (<0.1 mm), box inertia, and GetScaledBoxExtent().
    //    Also verify Silverstone belt-wrapped TyreStackCollision ribbon smoothness (no +/-18 deg scalloping).
    {
        using namespace TourCollisionWave1BTestInternal;
        FScopedTrackCollisionWorld Env(TEXT("Wave1BHullAndRibbonUnitWorld"), TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        if (TestNotNull(TEXT("Silverstone unit world created"), Env.World) &&
            TestNotNull(TEXT("Silverstone track created"), Env.Track))
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
            const FTransform SpawnTx = Survey->TransformAtStationCm(6000.0, 0.0, 51.0);

            for (ETourVehicleId VehId : Vehicles)
            {
                const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::ByKind(VehId);
                FCarRig Rig;
                if (!TestTrue(FString::Printf(TEXT("Spawn %s for hull/inertia invariance check"), Spec.Id),
                              Rig.Spawn(Env, VehId, SpawnTx, FVector::ZeroVector)))
                {
                    continue;
                }
                const UBoxComponent* RootBox = Cast<UBoxComponent>(Rig.Driver->GetRootComponent());
                const UProceduralMeshComponent* HullComp = Rig.Driver->GetChassisCollider();
                if (TestNotNull(FString::Printf(TEXT("%s RootBox valid"), Spec.Id), RootBox) &&
                    TestNotNull(FString::Printf(TEXT("%s ChassisCollider valid"), Spec.Id), HullComp))
                {
                    const FVector ExpectedExtent = !Spec.CollisionExtentCm.IsZero()
                        ? Spec.CollisionExtentCm
                        : TourVehicleRegistry::DefaultSU7CollisionExtentCm;
                    TestTrue(FString::Printf(TEXT("%s Chassis GetScaledBoxExtent 100%% unchanged"), Spec.Id),
                             RootBox->GetScaledBoxExtent().Equals(ExpectedExtent, 1e-3));
                    TestTrue(FString::Printf(TEXT("%s Chassis MassKg 100%% unchanged (%.1f kg)"), Spec.Id, Spec.MassKg),
                             FMath::IsNearlyEqual(double(RootBox->GetMass()), Spec.MassKg, 0.5));
                    TestTrue(FString::Printf(TEXT("%s Chassis AngularDamping == 0.0"), Spec.Id),
                             FMath::IsNearlyEqual(RootBox->GetAngularDamping(), 0.0f, 1e-6f));
                    const double ComShiftMm = FVector::Dist(RootBox->GetCenterOfMass(), SpawnTx.GetLocation()) * 10.0;
                    TestTrue(FString::Printf(TEXT("%s Chassis COM anchored at CG (< 0.1 mm, got %.4f mm)"), Spec.Id, ComShiftMm),
                             ComShiftMm < 0.1);

                    TestFalse(FString::Printf(TEXT("%s ChassisCollider uses simple convex (not complex)"), Spec.Id),
                              HullComp->bUseComplexAsSimpleCollision);
                    const UBodySetup* Setup = const_cast<UProceduralMeshComponent*>(HullComp)->GetBodySetup();
                    if (TestNotNull(FString::Printf(TEXT("%s ChassisCollider BodySetup cooked"), Spec.Id), Setup))
                    {
                        TestEqual(FString::Printf(TEXT("%s ChassisCollider owns 1 convex hull"), Spec.Id),
                                  Setup->AggGeom.ConvexElems.Num(), 1);
                        if (Setup->AggGeom.ConvexElems.Num() == 1)
                        {
                            const FKConvexElem& Elem = Setup->AggGeom.ConvexElems[0];
                            TestEqual(FString::Printf(TEXT("%s convex hull has 16 vertices"), Spec.Id),
                                      Elem.VertexData.Num(), 16);
                            TestFalse(FString::Printf(TEXT("%s convex hull has bContributeToMass == false"), Spec.Id),
                                      Elem.GetContributeToMass());
                        }
                    }
                }
            }

            // Verify Silverstone TyreStackCollision belt-wrapped ribbon smoothness (zero +/-18 deg scalloped jumps).
            if (UProceduralMeshComponent* TyreRibbon = Env.Track->GetTyreStackCollision())
            {
                const FProcMeshSection* Sec = TyreRibbon->GetProcMeshSection(0);
                if (TestNotNull(TEXT("Silverstone TyreStackCollision ribbon section exists"), Sec))
                {
                    const int32 NumTris = Sec->ProcIndexBuffer.Num() / 3;
                    // 6 tyre walls (~550 stacks): continuous smooth ribbon emits ~5k tris vs old 10-gon cylinders ~22k tris.
                    TestTrue(FString::Printf(TEXT("Belt-wrapped tyre ribbon builds smooth low-poly quads (%d tris)"), NumTris),
                             NumTris > 200 && NumTris < 15000);

                    // Sample 5 parallel rays spaced 25 cm apart along Abbey T1 tyre wall:
                    // consecutive hit normals must vary smoothly (< 6 deg vs old +/-18 deg 10-gon scalloping!).
                    const FCollisionQueryParams Params(SCENE_QUERY_STAT(RibbonSmoothnessCheck), true);
                    const int32 AbbeyK = Survey->SampleIndex(29200.0);
                    const double WallDist = Survey->Wall(AbbeyK, 0);
                    const FVector Along = Survey->Along(AbbeyK);
                    const FVector OutDir = -Survey->Right(AbbeyK);
                    FVector PrevN = FVector::ZeroVector;
                    double MaxNormalJumpDeg = 0.0;
                    int32 Hits = 0;
                    for (int32 S = -2; S <= 2; ++S)
                    {
                        const FVector Start = Survey->Offset(AbbeyK, -(WallDist - 250.0), 55.0) + Along * (S * 25.0);
                        FHitResult Hit;
                        if (TyreRibbon->LineTraceComponent(Hit, Start, Start + OutDir * 600.0, Params))
                        {
                            const FVector N = FVector(Hit.ImpactNormal.X, Hit.ImpactNormal.Y, 0.0).GetSafeNormal();
                            if (Hits > 0 && !PrevN.IsNearlyZero() && !N.IsNearlyZero())
                            {
                                const double JumpDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(PrevN | N, -1.0, 1.0)));
                                MaxNormalJumpDeg = FMath::Max(MaxNormalJumpDeg, JumpDeg);
                            }
                            PrevN = N;
                            ++Hits;
                        }
                    }
                    AddInfo(FString::Printf(TEXT("Silverstone Abbey belt-wrapped tyre ribbon: hits=%d/5 maxNormalJump=%.2f deg"),
                                            Hits, MaxNormalJumpDeg));
                    TestEqual(TEXT("All 5 Abbey belt-wrapped ribbon rays hit continuously"), Hits, 5);
                    TestTrue(FString::Printf(TEXT("Belt-wrapped ribbon normal jump < 6 deg (no +/-18 deg scalloping, got %.2f deg)"), MaxNormalJumpDeg),
                             MaxNormalJumpDeg < 6.0);
                }
            }
        }
    }

    return !HasAnyErrors();
}

// ============================================================================
// 2. Live Headless Chaos Scenario 4: Progressive Viscoelastic Tyre-Wall Crush
//    (Silverstone Abbey & Spa Tyre Walls @ 90 deg & 45 deg, 120-180 km/h)
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionTyreWallCrushTest, "UnrealTour.Physics.Collision.TyreWallCrush",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionTyreWallCrushTest::RunTest(const FString&)
{
    using namespace TourCollisionWave1BTestInternal;
    constexpr float Dt = 1.f / 120.f;

    auto RunTyreWallCase = [&](FScopedTrackCollisionWorld& Env, const TCHAR* VenueName,
                               UProceduralMeshComponent* TyreComp,
                               const FVector& WallPointCm, const FVector& WallOutNormal,
                               ETourVehicleId VehId, double SpeedKph, double ImpactAngleDeg)
    {
        const TCHAR* VehName = TourVehicleRegistry::ByKind(VehId).Id;
        const FVector N = FVector(WallOutNormal.X, WallOutNormal.Y, 0.0).GetSafeNormal();
        const FVector T(-N.Y, N.X, 0.0);
        const double AngleRad = FMath::DegreesToRadians(ImpactAngleDeg);
        // ApproachDir points INTO the wall (-N) with angle relative to wall tangent T.
        const FVector ApproachDir = (-N * FMath::Sin(AngleRad) + T * FMath::Cos(AngleRad)).GetSafeNormal();
        const double SpeedMps = SpeedKph / 3.6;

        // Place car 7.5 m back along ApproachDir from WallPointCm, snapped cleanly onto local 3D road/runoff surface.
        FVector LaunchXY = WallPointCm - ApproachDir * 750.0;
        double GroundZCm = WallPointCm.Z - 50.0;
        FHitResult GroundHit;
        if (Env.Track->TraceGround(GroundHit, FVector(LaunchXY.X, LaunchXY.Y, WallPointCm.Z + 300.0), 800.0))
        {
            GroundZCm = GroundHit.ImpactPoint.Z;
        }
        const FVector LaunchPos(LaunchXY.X, LaunchXY.Y, GroundZCm + 51.0);
        const FTransform CarTx(ApproachDir.Rotation(), LaunchPos);

        FCarRig Rig;
        if (!TestTrue(FString::Printf(TEXT("Spawn %s for %s tyre crush (%.0f km/h @ %.0f deg)"),
                                      VehName, VenueName, SpeedKph, ImpactAngleDeg),
                      Rig.Spawn(Env, VehId, CarTx, ApproachDir * (SpeedMps * 100.0))))
        {
            return;
        }

        const auto& HullSpec = TourVehicleRegistry::ByKind(VehId).ChamferedHullSpec;
        const double NoseAheadCm = HullSpec.FrontNoseXCm;
        const double NoseHalfYCm = HullSpec.FrontNoseHalfWidthCm();
        const double InwardStartVnMps = SpeedMps * FMath::Sin(AngleRad);
        const double BaseZCm = LaunchPos.Z;

        bool bSawTyreEvent = false;
        int32 FirstCrushStep = -1;
        int32 EndCrushStep = -1;
        double PeakDecelG = 0.0;
        double MaxReboundMps = 0.0;
        double MaxZLiftM = 0.0;
        double PeakRollDeg = 0.0;
        double PeakPitchDeg = 0.0;
        double MaxNosePastWallCm = -1e9;
        double FinalSpeedMps = SpeedMps;

        TourContact::FControls Coast;
        Coast.Grip = 1.0;

        FVector PrevVelMps = ApproachDir * SpeedMps;
        for (int32 Step = 0; Step < 90; ++Step)
        {
            Rig.BeginStep(Env, Coast);
            Env.StepWorld(Dt);
            Rig.FinishStep(Dt);

            FVector P, V, W;
            FQuat R;
            FTourContactSim::GetTestDriverMotionForTest(Rig.Driver, P, V, W, R);
            const FVector CurVelMps = V * 0.01;
            const double StepDecelG = (CurVelMps - PrevVelMps).Size() / double(Dt) / 9.81;

            const FTourCollisionEvent& Ev = Rig.Driver->GetLastCollisionEvent();
            if (Ev.bValid && Ev.Material == static_cast<uint8>(TourCollisionModel::ECollisionSurface::TyreBarrier))
            {
                if (!bSawTyreEvent)
                {
                    bSawTyreEvent = true;
                    FirstCrushStep = Step;
                }
            }

            if (bSawTyreEvent)
            {
                PeakDecelG = FMath::Max(PeakDecelG, StepDecelG);
                const double InwardVn = -(CurVelMps | N);
                if (EndCrushStep < 0 && InwardVn <= 0.15 * InwardStartVnMps)
                {
                    EndCrushStep = Step;
                }
                const double ReboundMps = FMath::Max(0.0, (CurVelMps | N));
                MaxReboundMps = FMath::Max(MaxReboundMps, ReboundMps);
            }

            for (double SideY : {0.0, -NoseHalfYCm, +NoseHalfYCm})
            {
                const FVector NoseWorldCm = P + R.RotateVector(FVector(NoseAheadCm, SideY, 0.0));
                const double NosePastCm = -((NoseWorldCm - WallPointCm) | N);
                MaxNosePastWallCm = FMath::Max(MaxNosePastWallCm, NosePastCm);
            }
            MaxZLiftM = FMath::Max(MaxZLiftM, (P.Z - BaseZCm) * 0.01);
            const FRotator Euler = R.Rotator();
            PeakRollDeg = FMath::Max(PeakRollDeg, FMath::Abs(Euler.Roll));
            PeakPitchDeg = FMath::Max(PeakPitchDeg, FMath::Abs(Euler.Pitch));

            PrevVelMps = CurVelMps;
            FinalSpeedMps = CurVelMps.Size2D();
            if (bSawTyreEvent && Step >= FirstCrushStep + 30)
            {
                break;
            }
        }

        const double EffRestitution = MaxReboundMps / FMath::Max(0.1, InwardStartVnMps);
        const double EnergyAbsorbedPct = FMath::Clamp(
            (1.0 - FMath::Square(FinalSpeedMps / FMath::Max(0.1, SpeedMps))) * 100.0, 0.0, 100.0);
        const double CrushDurationMs = (FirstCrushStep >= 0 && EndCrushStep >= FirstCrushStep)
            ? double(EndCrushStep - FirstCrushStep + 1) * double(Dt) * 1000.0
            : 0.0;

        AddInfo(FString::Printf(
            TEXT("TyreWallCrush [%s %s %.0fkm/h @%.0fdeg]: hit=%d e_eff=%.4f KE_abs=%.1f%% dur=%.1fms peakG=%.1f maxZLift=%.4fm roll=%.1f pitch=%.1f maxPast=%.1fcm"),
            VenueName, VehName, SpeedKph, ImpactAngleDeg, bSawTyreEvent ? 1 : 0,
            EffRestitution, EnergyAbsorbedPct, CrushDurationMs, PeakDecelG,
            MaxZLiftM, PeakRollDeg, PeakPitchDeg, MaxNosePastWallCm));

        TestTrue(FString::Printf(TEXT("%s %s tyre crush emitted TyreBarrier event"), VenueName, VehName), bSawTyreEvent);
        TestTrue(FString::Printf(TEXT("%s %s e_eff <= 0.10 (got %.4f)"), VenueName, VehName, EffRestitution),
                 EffRestitution <= 0.10);
        TestTrue(FString::Printf(TEXT("%s %s EnergyAbsorbedPct >= 95%% (got %.1f%%)"), VenueName, VehName, EnergyAbsorbedPct),
                 EnergyAbsorbedPct >= 95.0);
        TestTrue(FString::Printf(TEXT("%s %s CrushDurationMs >= 35 ms (got %.1f ms)"), VenueName, VehName, CrushDurationMs),
                 CrushDurationMs >= 35.0);
        TestTrue(FString::Printf(TEXT("%s %s PeakDecelG <= 70.0 G (got %.1f G)"), VenueName, VehName, PeakDecelG),
                 PeakDecelG <= 70.0);
        TestTrue(FString::Printf(TEXT("%s %s MaxZLiftM <= 0.15 m (got %.4f m)"), VenueName, VehName, MaxZLiftM),
                 MaxZLiftM <= 0.15);
        TestTrue(FString::Printf(TEXT("%s %s PeakRollDeg <= 12.0 deg (got %.1f deg)"), VenueName, VehName, PeakRollDeg),
                 PeakRollDeg <= 12.0);
        TestTrue(FString::Printf(TEXT("%s %s PeakPitchDeg <= 12.0 deg (got %.1f deg)"), VenueName, VehName, PeakPitchDeg),
                 PeakPitchDeg <= 12.0);
        TestTrue(FString::Printf(TEXT("%s %s zero pass-through (maxPast=%.1f cm < 145 cm)"), VenueName, VehName, MaxNosePastWallCm),
                 MaxNosePastWallCm < 145.0);
    };

    // Part A: Silverstone Abbey belt-wrapped tyre wall (90 deg @ 120 km/h for Huracan & SU7, 45 deg @ 180 km/h for Huracan).
    {
        FScopedTrackCollisionWorld SilverEnv(TEXT("TyreWallCrushSilverstone"), TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        if (TestNotNull(TEXT("Silverstone world created"), SilverEnv.World) &&
            TestNotNull(TEXT("Silverstone track created"), SilverEnv.Track))
        {
            UProceduralMeshComponent* TyreStacks = SilverEnv.Track->GetTyreStackCollision();
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = SilverEnv.Track->GetSurvey();
            const int32 AbbeyK = Survey->SampleIndex(29200.0);
            const double WallDist = Survey->Wall(AbbeyK, 0);
            const FVector RayDir = -Survey->Right(AbbeyK);
            const FVector RayStart = Survey->Offset(AbbeyK, -(WallDist - 600.0), 55.0);
            FHitResult Hit;
            const FCollisionQueryParams Params(SCENE_QUERY_STAT(SilverstoneAbbeyTyreLocate), true);
            if (TestTrue(TEXT("Located Silverstone Abbey belt-wrapped tyre wall"),
                         TyreStacks && TyreStacks->LineTraceComponent(Hit, RayStart, RayStart + RayDir * 1200.0, Params)))
            {
                RunTyreWallCase(SilverEnv, TEXT("SilverstoneAbbey"), TyreStacks,
                                Hit.ImpactPoint, Hit.ImpactNormal, ETourVehicleId::HuracanGt3, 120.0, 90.0);
                RunTyreWallCase(SilverEnv, TEXT("SilverstoneAbbey"), TyreStacks,
                                Hit.ImpactPoint, Hit.ImpactNormal, ETourVehicleId::Su7Ultra, 120.0, 90.0);
                RunTyreWallCase(SilverEnv, TEXT("SilverstoneAbbey"), TyreStacks,
                                Hit.ImpactPoint, Hit.ImpactNormal, ETourVehicleId::HuracanGt3, 180.0, 45.0);
            }
        }
    }

    // Part B: Spa-Francorchamps La Source tyre wall (90 deg @ 120 km/h for Huracan & 45 deg @ 120 km/h for SU7).
    {
        FScopedTrackCollisionWorld SpaEnv(TEXT("TyreWallCrushSpa"), TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
        if (TestNotNull(TEXT("Spa world created"), SpaEnv.World) &&
            TestNotNull(TEXT("Spa track created"), SpaEnv.Track))
        {
            UProceduralMeshComponent* SpaTyres = SpaEnv.Track->GetTyreBarriers();
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = SpaEnv.Track->GetSurvey();
            const int32 LaSourceK = Survey->SampleIndex(30000.0); // T1 La Source outer left tyre wall (225..375 m)
            const double WallDist = Survey->Wall(LaSourceK, 0);
            const FVector RayDir = -Survey->Right(LaSourceK);
            const FVector RayStart = Survey->Offset(LaSourceK, -(WallDist - 800.0), 55.0);
            FHitResult Hit;
            const FCollisionQueryParams Params(SCENE_QUERY_STAT(SpaLaSourceTyreLocate), true);
            if (TestTrue(TEXT("Located Spa La Source tyre wall"),
                         SpaTyres && SpaTyres->LineTraceComponent(Hit, RayStart, RayStart + RayDir * 1500.0, Params)))
            {
                RunTyreWallCase(SpaEnv, TEXT("SpaLaSource"), SpaTyres,
                                Hit.ImpactPoint, Hit.ImpactNormal, ETourVehicleId::HuracanGt3, 120.0, 90.0);
                RunTyreWallCase(SpaEnv, TEXT("SpaLaSource"), SpaTyres,
                                Hit.ImpactPoint, Hit.ImpactNormal, ETourVehicleId::Su7Ultra, 120.0, 45.0);
            }
        }
    }

    return !HasAnyErrors();
}

// ============================================================================
// 3. Live Headless Chaos Scenario 5: Corner-on-Corner Chamfer Glance,
//    5 cm FIA Kerb Clearance @ 220 km/h & Non-Collision Determinism Digest
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCollisionCornerAndKerbTest, "UnrealTour.Physics.Collision.CornerSnagAndKerbClearance",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCollisionCornerAndKerbTest::RunTest(const FString&)
{
    using namespace TourCollisionWave1BTestInternal;
    FScopedTrackCollisionWorld Env(TEXT("CollisionCornerKerbWorld"), TourTrackRegistry::ETourCircuitId::SilverstoneGP);
    if (!TestNotNull(TEXT("World created"), Env.World) || !TestNotNull(TEXT("Track created"), Env.Track))
    {
        return false;
    }

    const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
    constexpr float Dt = 1.f / 120.f;

    // ------------------------------------------------------------------ 5a. 0.30 m lateral-overlap corner clip @ DeltaV = 5 m/s
    {
        // Two Huracan GT3s (half-width 1.025 m, full width 2.05 m): lateral center offset = 1.75 m -> 0.30 m overlap!
        // Trailing car runs 5.0 m/s faster than lead car, clipping its rear-right corner with chamfered front-left nose.
        const FTransform LeadTx = Survey->TransformAtStationCm(8520.0, -87.5, 51.0);
        const FTransform TrailTx = Survey->TransformAtStationCm(8000.0, +87.5, 51.0);
        const FVector Fwd = LeadTx.GetRotation().GetForwardVector();

        FCarRig LeadRig, TrailRig;
        if (TestTrue(TEXT("Spawn Lead GT3 for corner clip"),
                     LeadRig.Spawn(Env, ETourVehicleId::HuracanGt3, LeadTx, Fwd * 3500.0)) &&
            TestTrue(TEXT("Spawn Trail GT3 for corner clip (+5 m/s)"),
                     TrailRig.Spawn(Env, ETourVehicleId::HuracanGt3, TrailTx, Fwd * 4000.0)))
        {
            const double BaseZCm = LeadTx.GetLocation().Z;
            bool bSawClip = false;
            double MaxZLiftM = 0.0;
            double PeakRollDeg = 0.0;
            double PeakYawRateDegS = 0.0;
            double FinalFwdRelMps = 0.0;
            int32 ContactTicks = 0;

            TourContact::FControls Coast;
            Coast.Grip = 1.0;

            for (int32 Step = 0; Step < 90; ++Step)
            {
                LeadRig.BeginStep(Env, Coast);
                TrailRig.BeginStep(Env, Coast);
                Env.StepWorld(Dt);
                LeadRig.FinishStep(Dt);
                TrailRig.FinishStep(Dt);

                if (LeadRig.Driver->GetLastCollisionEvent().bValid || TrailRig.Driver->GetLastCollisionEvent().bValid)
                {
                    bSawClip = true;
                    ++ContactTicks;
                }

                FVector PL, VL, WL, PT, VT, WT;
                FQuat RL, RT;
                FTourContactSim::GetTestDriverMotionForTest(LeadRig.Driver, PL, VL, WL, RL);
                FTourContactSim::GetTestDriverMotionForTest(TrailRig.Driver, PT, VT, WT, RT);

                MaxZLiftM = FMath::Max(MaxZLiftM, (FMath::Max(PL.Z, PT.Z) - BaseZCm) * 0.01);
                PeakRollDeg = FMath::Max(PeakRollDeg,
                    FMath::Max(FMath::Abs(RL.Rotator().Roll), FMath::Abs(RT.Rotator().Roll)));
                PeakYawRateDegS = FMath::Max(PeakYawRateDegS,
                    FMath::Max(FMath::Abs(FMath::RadiansToDegrees(WL.Z)), FMath::Abs(FMath::RadiansToDegrees(WT.Z))));
                FinalFwdRelMps = ((VT - VL) | Fwd) * 0.01;
            }

            AddInfo(FString::Printf(
                TEXT("CornerClip (0.30m overlap @ 5 m/s): clip=%d ticks=%d maxZLift=%.4f m peakRoll=%.2f deg peakYaw=%.2f deg/s finalFwdRel=%.2f m/s"),
                bSawClip ? 1 : 0, ContactTicks, MaxZLiftM, PeakRollDeg, PeakYawRateDegS, FinalFwdRelMps));

            TestTrue(TEXT("Corner-on-corner clip made contact cleanly"), bSawClip);
            TestTrue(FString::Printf(TEXT("Chamfered corner glance MaxZLiftM <= 0.10 m (got %.4f m)"), MaxZLiftM),
                     MaxZLiftM <= 0.10);
            TestTrue(FString::Printf(TEXT("Chamfered corner glance PeakRollDeg <= 10.0 deg (got %.2f deg)"), PeakRollDeg),
                     PeakRollDeg <= 10.0);
            TestTrue(FString::Printf(TEXT("Chamfered corner glance zero spin/lock (peakYaw=%.2f <= 35 deg/s, trailing car passes cleanly rel=%.2f > 1.5 m/s)"),
                                     PeakYawRateDegS, FinalFwdRelMps),
                     PeakYawRateDegS <= 35.0 && FinalFwdRelMps > 1.5);
        }
    }

    // ------------------------------------------------------------------ 5b. 5 cm FIA kerb traversal @ 220 km/h -> 0 chassis hits
    {
        // Locate a genuine Silverstone FIA kerb station (where KerbRumbleAt > 0.5) and run Huracan GT3
        // directly across the kerb crest at 220 km/h (61.11 m/s).
        int32 KerbStationIdx = INDEX_NONE;
        int32 KerbSide = 1;
        for (int32 I = 40; I < Survey->NumSamples() - 40; ++I)
        {
            const double AlongCm = Survey->StationsCm[I];
            const double HalfW = Survey->Width(I);
            if (Survey->KerbRumbleAt(AlongCm, HalfW + 50.0, HalfW) > 0.5)
            {
                KerbStationIdx = I;
                KerbSide = +1;
                break;
            }
            if (Survey->KerbRumbleAt(AlongCm, -(HalfW + 50.0), HalfW) > 0.5)
            {
                KerbStationIdx = I;
                KerbSide = -1;
                break;
            }
        }
        if (TestTrue(TEXT("Found Silverstone FIA 5 cm kerb station"), KerbStationIdx != INDEX_NONE))
        {
            const double HalfW = Survey->Width(KerbStationIdx);
            // Place car with outside wheels directly astride the FIA kerb strip (+HalfW - 40 cm).
            const double StartAlongCm = FMath::Max(0.0, Survey->StationsCm[KerbStationIdx] - 1200.0);
            const FTransform KerbTx = Survey->TransformAtStationCm(StartAlongCm, double(KerbSide) * (HalfW - 35.0), 51.0);
            const FVector Fwd = KerbTx.GetRotation().GetForwardVector();
            const double SpeedMps = 220.0 / 3.6;

            FCarRig KerbRig;
            if (TestTrue(TEXT("Spawn GT3 for 220 km/h FIA kerb traversal"),
                         KerbRig.Spawn(Env, ETourVehicleId::HuracanGt3, KerbTx, Fwd * (SpeedMps * 100.0))))
            {
                int32 ChassisHitEvents = 0;
                double MaxKerbSample = 0.0;
                TourContact::FControls HoldStraight;
                HoldStraight.Pedal = 0.25;
                HoldStraight.Grip = 1.0;

                for (int32 Step = 0; Step < 45; ++Step)
                {
                    KerbRig.BeginStep(Env, HoldStraight);
                    Env.StepWorld(Dt);
                    KerbRig.FinishStep(Dt);

                    if (KerbRig.Driver->GetLastCollisionEvent().bValid)
                    {
                        ++ChassisHitEvents;
                    }
                    MaxKerbSample = FMath::Max(MaxKerbSample, KerbRig.Sim->Kerb);
                }

                AddInfo(FString::Printf(
                    TEXT("KerbClearance (220 km/h over 5 cm FIA kerb): chassisHits=%d peakKerb=%.3f"),
                    ChassisHitEvents, MaxKerbSample));
                TestEqual(TEXT("220 km/h 5 cm FIA kerb traversal causes 0 chassis collision hits"),
                          ChassisHitEvents, 0);
            }
        }
    }

    // ------------------------------------------------------------------ 5c. Non-collision 960 Hz determinism parity (all 3 cars)
    {
        const FTransform CleanTx = Survey->TransformAtStationCm(6000.0, 0.0, 51.0);
        const FVector InitVelCm = CleanTx.GetRotation().GetForwardVector() * 4200.0;
        constexpr float CleanDt = 1.f / 60.f;

        auto ComputeCleanDigest = [&](ETourVehicleId VehId, uint64& OutDigest, int32& OutHits) -> bool
        {
            FCarRig Rig;
            if (!Rig.Spawn(Env, VehId, CleanTx, InitVelCm)) return false;
            OutDigest = 14695981039346656037ULL;
            OutHits = 0;
            for (int32 Frame = 0; Frame < 45; ++Frame)
            {
                TourContact::FControls Ctrl;
                Ctrl.Pedal = Frame < 25 ? 0.65 : 0.0;
                Ctrl.Brake = Frame >= 30 ? 0.40 : 0.0;
                Ctrl.Steer = 0.20 * FMath::Sin(double(Frame) * 0.14);
                Ctrl.Grip = 1.0;

                Rig.BeginStep(Env, Ctrl);
                Env.StepWorld(CleanDt);
                Rig.FinishStep(CleanDt);

                if (Rig.Driver->GetLastCollisionEvent().bValid) ++OutHits;

                FVector P, V, W; FQuat R;
                FTourContactSim::GetTestDriverMotionForTest(Rig.Driver, P, V, W, R);
                const uint64 H = TourPhysics::HashBody(double(Frame) * CleanDt, P * 0.01, V * 0.01, R, Ctrl.Steer);
                OutDigest ^= H;
                OutDigest *= 1099511628211ULL;
            }
            return true;
        };

        for (ETourVehicleId VehId : {ETourVehicleId::Su7Ultra, ETourVehicleId::HuracanGt3, ETourVehicleId::Porsche992Gt3R})
        {
            uint64 DigestA = 0, DigestB = 0;
            int32 HitsA = -1, HitsB = -1;
            const TCHAR* Name = TourVehicleRegistry::ByKind(VehId).Id;
            TestTrue(FString::Printf(TEXT("%s clean determinism pass A"), Name), ComputeCleanDigest(VehId, DigestA, HitsA));
            TestTrue(FString::Printf(TEXT("%s clean determinism pass B"), Name), ComputeCleanDigest(VehId, DigestB, HitsB));
            TestEqual(FString::Printf(TEXT("%s clean run has 0 collision events"), Name), HitsA + HitsB, 0);
            TestEqual(FString::Printf(TEXT("%s 960 Hz non-collision digest 100%% bit-identical"), Name), DigestA, DigestB);
        }
    }

    return !HasAnyErrors();
}
#endif
