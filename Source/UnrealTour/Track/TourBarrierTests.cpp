#include "TourTrack.h"
#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "CircuitLayout.h"
#include "TourTrackSceneryCommon.h"
#include "../Vehicle/Physics/TourSurface.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/OverlapResult.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/AutomationTest.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

namespace
{
struct FScopedTrackWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;

    FScopedTrackWorld()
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

        World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("TrackBarrierTestWorld"),
                                    nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World) return;
        FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
        Context.SetCurrentWorld(World);

        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->bShouldSimulatePhysics = true;
        World->BeginPlay();

        FActorSpawnParameters Params;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        Track = World->SpawnActor<ATourTrack>(FVector::ZeroVector, FRotator::ZeroRotator, Params);
    }

    void Step(int32 Frames, float Dt = 1.f / 120.f) const
    {
        if (!World) return;
        for (int32 I = 0; I < Frames; ++I)
        {
            ++GFrameCounter;
            World->Tick(LEVELTICK_All, Dt);
        }
    }

    ~FScopedTrackWorld()
    {
        if (World)
        {
            if (Track)
            {
                Track->Destroy();
                Track = nullptr;
            }
            GEngine->DestroyWorldContext(World);
            World->DestroyWorld(false);
            World = nullptr;
        }
    }
};

// Lightweight dynamic car-mass probe mirroring ATourDriver::Chassis in Chaos.
struct FDynamicProbe
{
    AActor* Actor = nullptr;
    UBoxComponent* Box = nullptr;

    bool Spawn(UWorld* World, const FVector& Location, const FRotator& Rotation,
               const FVector& HalfExtentCm, double MassKg, const FVector& VelocityCmS)
    {
        FActorSpawnParameters Params;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        Actor = World->SpawnActor<AActor>(AActor::StaticClass(), Location, Rotation, Params);
        if (!Actor) return false;
        Box = NewObject<UBoxComponent>(Actor, TEXT("ProbeChassis"));
        Box->SetMobility(EComponentMobility::Movable);
        Box->InitBoxExtent(HalfExtentCm);
        Box->SetCollisionProfileName(TEXT("PhysicsActor"));
        Box->SetNotifyRigidBodyCollision(true);
        Box->SetUseCCD(true);
        Box->SetLinearDamping(0.01f);
        Box->SetAngularDamping(0.68f);
        Box->SetMassOverrideInKg(NAME_None, float(MassKg), true);
        Box->SetEnableGravity(false); // isolate horizontal barrier impact dynamics
        Box->BodyInstance.SleepFamily = ESleepFamily::Custom;
        Box->BodyInstance.CustomSleepThresholdMultiplier = 0.f;
        Box->SetSimulatePhysics(true);
        Actor->SetRootComponent(Box);
        Box->SetWorldLocationAndRotation(Location, Rotation);
        Box->RegisterComponent();
        Box->WakeRigidBody();
        Box->SetPhysicsLinearVelocity(VelocityCmS);
        Box->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        return true;
    }

    void Destroy()
    {
        if (Actor)
        {
            Actor->Destroy();
            Actor = nullptr;
            Box = nullptr;
        }
    }
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourBarrierCollisionTest, "UnrealTour.Track.BarrierCollisions",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourBarrierCollisionTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    FScopedTrackWorld Env;
    if (!TestNotNull(TEXT("Temporary track world created"), Env.World) ||
        !TestNotNull(TEXT("ATourTrack spawned"), Env.Track))
    {
        return false;
    }

    ATourTrack* Track = Env.Track;
    UWorld* World = Env.World;
    const FLayout Course;

    // ------------------------------------------------------------------ 1. Component & material audit
    auto* Armco = Track->GetGuardrails();
    auto* TyreWalls = Track->GetTyreBarriers();
    auto* TyreStacks = Track->GetTyreStackCollision();
    auto* Structures = Track->GetTrackStructures();
    if (!TestNotNull(TEXT("Guardrails component"), Armco) ||
        !TestNotNull(TEXT("TyreBarriers component"), TyreWalls) ||
        !TestNotNull(TEXT("TyreStackCollision component"), TyreStacks) ||
        !TestNotNull(TEXT("TrackStructures component"), Structures))
    {
        return false;
    }

    for (UProceduralMeshComponent* Comp : {Armco, TyreWalls, TyreStacks, Structures})
    {
        TestEqual(FString::Printf(TEXT("%s QueryAndPhysics enabled"), *Comp->GetName()),
                  Comp->GetCollisionEnabled(), ECollisionEnabled::QueryAndPhysics);
        TestTrue(FString::Printf(TEXT("%s tagged TourBarrier"), *Comp->GetName()),
                 TourTrackCollision::IsSolidBarrier(Comp));
        TestTrue(FString::Printf(TEXT("%s has cooked collision section"), *Comp->GetName()),
                 Comp->GetNumSections() > 0 && Comp->GetProcMeshSection(0) != nullptr &&
                 Comp->GetProcMeshSection(0)->bEnableCollision);
    }
    TestTrue(TEXT("TyreBarriers tagged TourTyreBarrier"), TourTrackCollision::IsTyreBarrier(TyreWalls));
    TestTrue(TEXT("TyreStackCollision tagged TourTyreBarrier"), TourTrackCollision::IsTyreBarrier(TyreStacks));
    TestFalse(TEXT("Guardrails not tagged TourTyreBarrier"), TourTrackCollision::IsTyreBarrier(Armco));

    // Verify offline-cooked Nanite StaticMeshes replace procedural VenueStructures & Guardrails visuals
    // with zero duplicate procedural geometry left on VenueStructures and Lumen SDF enabled on solid tiles.
    if (auto* VenueRoot = Track->GetVenueStructures())
    {
        TestEqual(TEXT("VenueStructures has zero duplicate procedural sections"), VenueRoot->GetNumSections(), 0);
        TestFalse(TEXT("Collision-only Guardrails hidden from VSM shadow pass"), Armco->CastShadow);
        TestFalse(TEXT("Collision-only TyreBarriers hidden from VSM shadow pass"), TyreWalls->CastShadow);

        TArray<UStaticMeshComponent*> VenueMeshes;
        Track->GetComponents(VenueMeshes);
        int32 NaniteStructCount = 0, NaniteWireCount = 0, NaniteGuardrailCount = 0, NaniteTyreCount = 0, NaniteGlassCount = 0;
        for (const UStaticMeshComponent* SMC : VenueMeshes)
        {
            if (!SMC || SMC->GetAttachParent() != VenueRoot) continue;
            const UStaticMesh* SM = SMC->GetStaticMesh();
            if (!TestNotNull(FString::Printf(TEXT("%s has StaticMesh"), *SMC->GetName()), SM)) continue;
            TestTrue(FString::Printf(TEXT("%s Nanite enabled"), *SMC->GetName()), SM->GetNaniteSettings().bEnabled);
            TestEqual(FString::Printf(TEXT("%s visual-only NoCollision"), *SMC->GetName()),
                      SMC->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
            const FString Name = SMC->GetName();
            if (Name.StartsWith(TEXT("SM_VenueWire_")))
            {
                ++NaniteWireCount;
                TestFalse(FString::Printf(TEXT("%s P1.3-A2 wire fence skips VSM shadow"), *Name),
                          SMC->CastShadow != 0);
                TestTrue(FString::Printf(TEXT("%s P1.3-A2 wire fence 1100 m max draw distance"), *Name),
                         FMath::IsNearlyEqual(SMC->CachedMaxDrawDistance, 110000.0f, 1.0f));
                TestFalse(FString::Printf(TEXT("%s wire fence skips SDF"), *Name),
                          SMC->bAffectDistanceFieldLighting);
            }
            else
            {
                TestTrue(FString::Printf(TEXT("%s CastShadow enabled"), *Name), SMC->CastShadow);
                if (Name.StartsWith(TEXT("SM_VenueStruct_")))
                {
                    ++NaniteStructCount;
                    TestTrue(FString::Printf(TEXT("%s AffectDistanceFieldLighting for Lumen GI"), *Name),
                             SMC->bAffectDistanceFieldLighting);
                }
                else if (Name.StartsWith(TEXT("SM_Guardrail_")))
                {
                    ++NaniteGuardrailCount;
                    TestTrue(FString::Printf(TEXT("%s AffectDistanceFieldLighting"), *Name),
                             SMC->bAffectDistanceFieldLighting);
                }
                else if (Name.StartsWith(TEXT("SM_TyreWall_")))
                {
                    ++NaniteTyreCount;
                }
                else if (Name == TEXT("SM_VenueGlass"))
                {
                    ++NaniteGlassCount;
                    TestTrue(TEXT("SM_VenueGlass AffectDistanceFieldLighting"), SMC->bAffectDistanceFieldLighting);
                }
            }
        }
        TestTrue(TEXT("Nanite opaque venue structure tiles loaded (>=15)"), NaniteStructCount >= 15);
        TestTrue(TEXT("Nanite wire structure tiles loaded (>=8)"), NaniteWireCount >= 8);
        TestTrue(TEXT("Nanite guardrail tiles loaded (>=8)"), NaniteGuardrailCount >= 8);
        TestTrue(TEXT("Nanite tyre wall tiles loaded (>=8)"), NaniteTyreCount >= 8);
        TestEqual(TEXT("Nanite dedicated VenueGlass mesh loaded"), NaniteGlassCount, 1);
        TestNotNull(TEXT("ATourTrack::GetVenueGlass bound"), Track->GetVenueGlass());
    }

    const UPhysicalMaterial* TyrePM = Track->GetTyreBarrierPhysMat();
    const UPhysicalMaterial* ArmcoPM = Track->GetArmcoPhysMat();
    if (TestNotNull(TEXT("TyreBarrierPhysMat"), TyrePM) && TestNotNull(TEXT("ArmcoPhysMat"), ArmcoPM))
    {
        TestTrue(TEXT("TyreBarrier low restitution (<=0.05)"), TyrePM->Restitution <= 0.05f);
        TestTrue(TEXT("TyreBarrier high friction (>=0.80)"), TyrePM->Friction >= 0.80f);
        TestTrue(TEXT("Armco low restitution (<=0.10)"), ArmcoPM->Restitution <= 0.10f);
        TestTrue(TEXT("Armco sliding friction (0.30..0.45)"), ArmcoPM->Friction >= 0.30f && ArmcoPM->Friction <= 0.45f);
    }

    // Verify deterministic rubber vs Armco impact coupling curves.
    {
        const auto TyreHeadOn = TourSurface::ReflectBarrier(
            FVector(30., 0., 0.), FVector(-1., 0., 0.), 1300.,
            TourTrackCollision::TyreImpactSpec.Restitution, TourTrackCollision::TyreImpactSpec.Friction);
        const double TyreAbsorbed = TyreHeadOn.EnergyLossJ / (0.5 * 1300. * 900.) * 100.;
        TestTrue(TEXT("TyreImpactSpec absorbs >99% head-on KE with minimal rebound"),
                 TyreAbsorbed > 99.0 && TyreHeadOn.Velocity.Size() < 1.5);

        const auto ArmcoGlance = TourSurface::ReflectBarrier(
            FVector(33., 12., 0.), FVector(0., -1., 0.), 1300.,
            TourTrackCollision::HardWallImpactSpec.Restitution, TourTrackCollision::HardWallImpactSpec.Friction);
        TestTrue(TEXT("HardWallImpactSpec scrubs tangentially with low bounce"),
                 ArmcoGlance.Velocity.X > 25. && ArmcoGlance.Velocity.X < 33. &&
                 FMath::Abs(ArmcoGlance.Velocity.Y) < 2.0);
    }

    const auto& Knockables = Track->GetKnockableProps();
    TestTrue(TEXT("Knockable trackside props spawned (>=20: 2 boards + 12 cones + 6 extinguishers)"),
             Knockables.Num() >= 20);
    int32 BoardCount = 0, ConeCount = 0, ExtCount = 0;
    for (UPrimitiveComponent* Prop : Knockables)
    {
        if (!TestNotNull(TEXT("Knockable prop valid"), Prop)) continue;
        TestTrue(FString::Printf(TEXT("%s tagged TourKnockableProp"), *Prop->GetName()),
                 TourTrackCollision::IsKnockableProp(Prop));
        TestTrue(FString::Printf(TEXT("%s simulates physics"), *Prop->GetName()), Prop->IsSimulatingPhysics());
        const float MassKg = Prop->GetMass();
        TestTrue(FString::Printf(TEXT("%s lightweight mass (%.1f kg in [1,12])"), *Prop->GetName(), MassKg),
                 MassKg >= 1.f && MassKg <= 12.f);
        const FString Name = Prop->GetName();
        if (Name.StartsWith(TEXT("KnockableBoard"))) ++BoardCount;
        else if (Name.StartsWith(TEXT("KnockableCone"))) ++ConeCount;
        else if (Name.StartsWith(TEXT("KnockableExtinguisher"))) ++ExtCount;
    }
    TestEqual(TEXT("Braking distance boards spawned"), BoardCount, 2);
    TestEqual(TEXT("Traffic cones spawned"), ConeCount, 12);
    TestEqual(TEXT("Fire extinguishers spawned"), ExtCount, 6);

    // ------------------------------------------------------------------ 2. Turn 1 Abbey & all 6 tyre-wall raycasts
    const FCollisionQueryParams RayParams(SCENE_QUERY_STAT(TourBarrierAudit), true);
    const int32 AbbeyApproach = Course.Sample(20000.0); // st=200m
    const FVector Fwd200 = Course.Along(AbbeyApproach);
    const FVector Right200 = Course.Right(AbbeyApproach);
    for (double LatM : {-4.0, 0.0, 4.0})
    {
        const FVector Start = Course.At(AbbeyApproach) + Right200 * (LatM * 100.0) + FVector(0, 0, 50.0);
        const FVector End = Start + Fwd200 * 16000.0;
        FHitResult Hit;
        const bool bBlocked = World->LineTraceSingleByChannel(Hit, Start, End, ECC_WorldStatic, RayParams);
        TestTrue(FString::Printf(TEXT("Turn 1 Abbey straight-ahead ray (lat=%.0fm) blocked"), LatM), bBlocked);
        if (bBlocked)
        {
            TestTrue(FString::Printf(TEXT("Turn 1 ray (lat=%.0fm) hits TyreStackCollision at %.1fm"), LatM, Hit.Distance * 0.01),
                     Hit.GetComponent() == TyreStacks && Hit.Distance > 12000.0 && Hit.Distance < 14500.0);
        }
    }

    // Verify the Abbey gap behind SM_TyreStack is ALSO sealed by TrackStructures (L35 metals1.003).
    {
        FCollisionQueryParams IgnoreTyres(SCENE_QUERY_STAT(TourBarrierAuditGap), true);
        IgnoreTyres.AddIgnoredComponent(TyreStacks);
        const FVector Start = Course.At(AbbeyApproach) + FVector(0, 0, 50.0);
        const FVector End = Start + Fwd200 * 25000.0;
        FHitResult Hit;
        const bool bSealed = World->LineTraceSingleByChannel(Hit, Start, End, ECC_WorldStatic, IgnoreTyres);
        TestTrue(TEXT("Turn 1 Abbey outer steel barrier behind tyre wall blocks pass-through"),
                 bSealed && TourTrackCollision::IsSolidBarrier(Hit.GetComponent()) && Hit.Distance < 21000.0);
    }

    // Verify all 6 braking-corner SM_TyreStack walls have active blocking collision at visual radius.
    struct FCornerCheck { const TCHAR* Name; double StationM; int32 Side; };
    const FCornerCheck CornerWalls[] = {
        {TEXT("Abbey T1"),      292.0, -1},
        {TEXT("Brooklands T6"), 1850.0, 1},
        {TEXT("Copse T9"),      2965.0, -1},
        {TEXT("Stowe T15"),     4935.0, -1},
        {TEXT("Vale T16"),      5392.0, 1},
        {TEXT("Club T17-18"),   5580.0, -1},
    };
    for (const FCornerCheck& C : CornerWalls)
    {
        const int32 K = Course.Sample(C.StationM * 100.0);
        const double WallDist = Course.Wall(K, C.Side > 0 ? 1 : 0);
        const FVector Dir = Course.Right(K) * C.Side;
        const FVector Start = Course.Offset(K, C.Side * (WallDist - 250.0), 50.0);
        const FVector End = Start + Dir * 600.0;
        FHitResult Hit;
        const bool bHit = TyreStacks->LineTraceComponent(Hit, Start, End, RayParams);
        TestTrue(FString::Printf(TEXT("%s tyre stack blocks radial ray"), C.Name), bHit);
        if (bHit)
        {
            TestTrue(FString::Printf(TEXT("%s tyre hit aligns tightly with visual mesh (d=%.1f cm)"), C.Name, Hit.Distance),
                     Hit.Distance >= 240.0 && Hit.Distance <= 360.0);
        }
    }

    // Verify representative TrackStructures (The Loop L9 enclosure, National Straight L33).
    {
        // L9 (serraglio.001) sits at world (595.5 m, 317.6 m, local Z=4..120 cm) at The Loop.
        const double LoopElev = GetSilverstoneElevation().GroundElevationCm(59550.0, 31760.0);
        const FVector LoopStart(59550.0, 31200.0, LoopElev + 65.0);
        const FVector LoopEnd(59550.0, 32300.0, LoopElev + 65.0);
        FHitResult LoopHit;
        TestTrue(TEXT("The Loop L9 enclosure blocks TrackStructures ray"),
                 Structures->LineTraceComponent(LoopHit, LoopStart, LoopEnd, RayParams));

        const int32 NatK = Course.Sample(267500.0);
        const FVector NatStart = Course.Offset(NatK, 400.0, 60.0);
        const FVector NatEnd = Course.Offset(NatK, 900.0, 60.0);
        FHitResult NatHit;
        TestTrue(TEXT("National Pit Straight L33 concrete wall blocks TrackStructures ray"),
                 Structures->LineTraceComponent(NatHit, NatStart, NatEnd, RayParams));
    }

    // Verify suspension ground trace still ignores all new barrier components.
    {
        const int32 K = Course.Sample(29200.0);
        const double WallDist = Course.Wall(K, 0);
        const FVector OverTyre = Course.Offset(K, -(WallDist + 95.0), 180.0);
        FHitResult GroundHit;
        const bool bGround = Track->TraceGround(GroundHit, OverTyre, 65.0);
        TestFalse(TEXT("Suspension TraceGround ignores TyreStackCollision cap"), bGround);
    }

    // ------------------------------------------------------------------ 3. Zero racing-line intrusion sweep
    int32 IntrusionHits = 0;
    FString FirstIntrusion;
    const FVector CarHalfExtent(244.0, 98.0, 33.0);
    FCollisionQueryParams SweepParams(SCENE_QUERY_STAT(TourRacingLineSweep), false);
    SweepParams.AddIgnoredComponent(Track->FindComponentByClass<UBoxComponent>());
    for (int32 I = 0; I < Samples; I += 2)
    {
        const FQuat Rot = Course.Along(I).Rotation().Quaternion();
        const double MaxLat = FMath::Max(0.0, Course.Width(I) - 105.0);
        for (double Lat : {0.0, -MaxLat, MaxLat})
        {
            const FVector Pos = Course.Offset(I, Lat, 52.0);
            TArray<FOverlapResult> Overlaps;
            if (World->OverlapMultiByChannel(Overlaps, Pos, Rot, ECC_WorldStatic,
                    FCollisionShape::MakeBox(CarHalfExtent), SweepParams))
            {
                for (const FOverlapResult& Ov : Overlaps)
                {
                    const UPrimitiveComponent* Comp = Ov.GetComponent();
                    if (TourTrackCollision::IsSolidBarrier(Comp) || TourTrackCollision::IsKnockableProp(Comp))
                    {
                        ++IntrusionHits;
                        if (FirstIntrusion.IsEmpty())
                        {
                            FirstIntrusion = FString::Printf(TEXT("station=%.1fm lat=%.2fm comp=%s"),
                                I * Course.Spacing * 0.01, Lat * 0.01, *GetNameSafe(Comp));
                        }
                    }
                }
            }
        }
    }
    TestEqual(FString::Printf(TEXT("Zero racing-line barrier/prop intrusions (%s)"), *FirstIntrusion),
              IntrusionHits, 0);

    // Item 669: Automated horizontal OBB footprint clearance regression test across all Silverstone foliage & skyline ISMs.
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = Track->GetSurvey();
        const FFoliageClearanceAuditResult FoliageAudit = AuditTrackFoliageClearance(*Track, *Survey, 0.0);
        AddInfo(FString::Printf(
            TEXT("Silverstone foliage/skyline OBB clearance audit: comps=%d instances=%d worstClear=%.2f m (%s) violations=%d"),
            FoliageAudit.ComponentsChecked, FoliageAudit.InstancesChecked,
            FoliageAudit.WorstClearanceCm * 0.01, *FoliageAudit.WorstMeshName, FoliageAudit.ViolationCount));
        TestTrue(TEXT("Silverstone foliage clearance audit inspected >= 5 ISM components"), FoliageAudit.ComponentsChecked >= 5);
        TestTrue(TEXT("Silverstone foliage clearance audit inspected >= 500 instances"), FoliageAudit.InstancesChecked >= 500);
        TestEqual(FString::Printf(TEXT("Silverstone ZERO foliage/skyline OBB intrusions inside Survey.Wall (first: %s#%d @ s=%.1fm clear=%.2fm)"),
            *FoliageAudit.FirstViolation.MeshName, FoliageAudit.FirstViolation.InstanceIndex,
            FoliageAudit.FirstViolation.NearestStationM, FoliageAudit.FirstViolation.MinClearanceCm * 0.01),
            FoliageAudit.ViolationCount, 0);
    }

    // ------------------------------------------------------------------ 4. Turn 1 Abbey pure Chaos tyre-barrier crash test
    {
        const FVector Start = Course.At(AbbeyApproach) + FVector(0, 0, 52.0);
        FHitResult RefHit;
        const bool bFoundWall = TyreStacks->LineTraceComponent(
            RefHit, Start, Start + Fwd200 * 16000.0, RayParams);
        TestTrue(TEXT("Located Turn 1 tyre barrier for dynamic crash test"), bFoundWall);
        if (bFoundWall)
        {
            const FVector WallPoint = RefHit.ImpactPoint;
            // Measure true perpendicular penetration past the curved belt-wrapped barrier face
            // (so clean deflection sliding along Abbey's curved 23 deg tyre ribbon is not miscounted as pass-through).
            FVector WallInto = -FVector(RefHit.ImpactNormal.X, RefHit.ImpactNormal.Y, 0.0).GetSafeNormal();
            if (WallInto.IsNearlyZero() || (WallInto | Fwd200) <= 0.1) WallInto = Fwd200;
            const FVector LaunchPos = WallPoint - Fwd200 * 1200.0; // 12 m ahead of tyre wall
            const double LaunchSpeedMps = 30.0; // 108 km/h
            FDynamicProbe Probe;
            if (TestTrue(TEXT("Spawn Turn 1 crash probe"),
                    Probe.Spawn(World, LaunchPos, Fwd200.Rotation(), FVector(227.0, 99.0, 33.0),
                                1300.0, Fwd200 * (LaunchSpeedMps * 100.0))))
            {
                double MaxAlongPastWallCm = -1e9;
                double MaxZCm = -1e9, MinZCm = 1e9;
                double MinForwardMps = LaunchSpeedMps;
                bool bFinite = true;
                for (int32 Step = 0; Step < 140; ++Step)
                {
                    Env.Step(1, 1.f / 120.f);
                    const FVector P = Probe.Box->GetComponentLocation();
                    const FVector V = Probe.Box->GetPhysicsLinearVelocity();
                    if (!FMath::IsFinite(P.X) || !FMath::IsFinite(P.Y) || !FMath::IsFinite(P.Z) ||
                        !FMath::IsFinite(V.X) || !FMath::IsFinite(V.Y) || !FMath::IsFinite(V.Z))
                    {
                        bFinite = false;
                        break;
                    }
                    const double FrontPastCm = ((P - WallPoint) | WallInto) + 227.0 * FMath::Abs(Fwd200 | WallInto);
                    MaxAlongPastWallCm = FMath::Max(MaxAlongPastWallCm, FrontPastCm);
                    MaxZCm = FMath::Max(MaxZCm, P.Z);
                    MinZCm = FMath::Min(MinZCm, P.Z);
                    MinForwardMps = FMath::Min(MinForwardMps, (V | Fwd200) * 0.01);
                }
                const double FinalSpeedMps = Probe.Box->GetPhysicsLinearVelocity().Size2D() * 0.01;
                const double ReboundSpeedMps = FMath::Max(0.0, -(Probe.Box->GetPhysicsLinearVelocity() | Fwd200) * 0.01);
                const double EnergyAbsorbedPct = (1.0 - FMath::Square(FinalSpeedMps / LaunchSpeedMps)) * 100.0;
                AddInfo(FString::Printf(
                    TEXT("Turn 1 Abbey Chaos tyre impact: launch=%.1f km/h final=%.1f km/h rebound=%.1f km/h minFwd=%.1f km/h absorbed=%.1f%% maxPastWall=%.1f cm Z=[%.1f..%.1f] cm"),
                    LaunchSpeedMps * 3.6, FinalSpeedMps * 3.6, ReboundSpeedMps * 3.6,
                    MinForwardMps * 3.6, EnergyAbsorbedPct, MaxAlongPastWallCm, MinZCm, MaxZCm));

                TestTrue(TEXT("Turn 1 probe state finite"), bFinite);
                TestTrue(TEXT("Turn 1 probe reached and collided with TyreStackCollision"),
                         MaxAlongPastWallCm > -100.0 && MinForwardMps < 10.0);
                TestTrue(TEXT("Turn 1 zero pass-through (front stays within 150 cm of barrier face)"),
                         MaxAlongPastWallCm < 150.0);
                TestTrue(TEXT("Turn 1 high energy absorption (>80% KE absorbed, no pinball bounce)"),
                         EnergyAbsorbedPct > 80.0 && ReboundSpeedMps < 8.0);
                const double RefBaseZ = LaunchPos.Z - 52.0;
                TestTrue(TEXT("Turn 1 car stays vertically bounded"),
                         MinZCm > RefBaseZ + 5.0 && MaxZCm < RefBaseZ + 140.0);
                Probe.Destroy();
            }
        }
    }

    // ------------------------------------------------------------------ 5. Armco oblique scrape test
    {
        const int32 StraightK = Course.Sample(10000.0); // st=100m on Hamilton Straight
        const FVector Fwd = Course.Along(StraightK);
        const FVector Right = Course.Right(StraightK);
        const FVector WallRayStart = Course.Offset(StraightK, 0.0, 52.0);
        FHitResult ArmcoHit;
        const bool bFoundArmco = World->LineTraceSingleByChannel(
            ArmcoHit, WallRayStart, WallRayStart + Right * 2000.0, ECC_WorldStatic, RayParams);
        TestTrue(TEXT("Located Hamilton Straight right Armco barrier"), bFoundArmco);
        if (bFoundArmco)
        {
            const FVector ApproachDir = (Fwd * FMath::Cos(FMath::DegreesToRadians(20.0)) +
                                         Right * FMath::Sin(FMath::DegreesToRadians(20.0))).GetSafeNormal();
            const FVector LaunchPos = ArmcoHit.ImpactPoint - ApproachDir * 1000.0;
            const double LaunchSpeedMps = 35.0; // 126 km/h
            FDynamicProbe Probe;
            if (TestTrue(TEXT("Spawn Armco scrape probe"),
                    Probe.Spawn(World, LaunchPos, ApproachDir.Rotation(), FVector(227.0, 99.0, 33.0),
                                1300.0, ApproachDir * (LaunchSpeedMps * 100.0))))
            {
                double MaxPastArmcoCm = -1e9;
                double MaxZCm = -1e9;
                for (int32 Step = 0; Step < 100; ++Step)
                {
                    Env.Step(1, 1.f / 120.f);
                    const FVector P = Probe.Box->GetComponentLocation();
                    const double PastCm = (P - ArmcoHit.ImpactPoint) | Right;
                    MaxPastArmcoCm = FMath::Max(MaxPastArmcoCm, PastCm);
                    MaxZCm = FMath::Max(MaxZCm, P.Z);
                }
                const double FinalSpeedMps = Probe.Box->GetPhysicsLinearVelocity().Size2D() * 0.01;
                const double FinalFwdMps = (Probe.Box->GetPhysicsLinearVelocity() | Fwd) * 0.01;
                const double FinalOutMps = (Probe.Box->GetPhysicsLinearVelocity() | Right) * 0.01;
                AddInfo(FString::Printf(
                    TEXT("Hamilton Straight Armco Chaos scrape: launch=%.1f km/h final=%.1f km/h fwd=%.1f km/h out=%.1f km/h maxPastWall=%.1f cm maxZ=%.1f cm"),
                    LaunchSpeedMps * 3.6, FinalSpeedMps * 3.6, FinalFwdMps * 3.6, FinalOutMps * 3.6,
                    MaxPastArmcoCm, MaxZCm));
                TestTrue(TEXT("Armco zero pass-through"), MaxPastArmcoCm < 120.0 && MaxPastArmcoCm > -250.0);
                TestTrue(TEXT("Armco deflects outward velocity and scrubs cleanly"),
                         FinalOutMps < 5.0 && FinalFwdMps > 12.0 && FinalSpeedMps < LaunchSpeedMps);
                const double ArmcoBaseZ = LaunchPos.Z - 52.0;
                TestTrue(TEXT("Armco scrape stays vertically bounded"), MaxZCm < ArmcoBaseZ + 140.0);
                Probe.Destroy();
            }
        }
    }

    // ------------------------------------------------------------------ 6. Dynamic knockable props (board + cone)
    auto TestKnockable = [&](const TCHAR* Prefix, const TCHAR* Label, const FVector* ClearTestSpot)
    {
        UPrimitiveComponent* Target = nullptr;
        for (UPrimitiveComponent* Prop : Knockables)
        {
            if (Prop && Prop->GetName().StartsWith(Prefix))
            {
                Target = Prop;
                break;
            }
        }
        if (!TestNotNull(FString::Printf(TEXT("Find %s knockable prop"), Label), Target)) return;

        if (ClearTestSpot)
        {
            const FVector CurrentPos = Target->GetComponentLocation();
            const double OldGroundZ = GetSilverstoneElevation().GroundElevationCm(CurrentPos.X, CurrentPos.Y);
            const double NewGroundZ = GetSilverstoneElevation().GroundElevationCm(ClearTestSpot->X, ClearTestSpot->Y);
            const double HeightAboveGround = FMath::Max(25.0, CurrentPos.Z - OldGroundZ);
            Target->SetWorldLocation(FVector(ClearTestSpot->X, ClearTestSpot->Y, NewGroundZ + HeightAboveGround),
                                     false, nullptr, ETeleportType::TeleportPhysics);
            Target->SetPhysicsLinearVelocity(FVector::ZeroVector);
            Target->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
            Target->PutRigidBodyToSleep();
            Env.Step(2, 1.f / 120.f);
        }

        const FVector InitialPos = Target->GetComponentLocation();
        const FVector DriveDir = FVector::ForwardVector;
        const double PropGroundZ = GetSilverstoneElevation().GroundElevationCm(InitialPos.X, InitialPos.Y);
        const FVector LaunchPos = FVector(InitialPos.X, InitialPos.Y, PropGroundZ + 52.0) - DriveDir * 550.0;
        const double LaunchSpeedMps = 25.0; // 90 km/h
        FDynamicProbe Probe;
        if (!TestTrue(FString::Printf(TEXT("Spawn %s impact probe"), Label),
                Probe.Spawn(World, LaunchPos, DriveDir.Rotation(), FVector(227.0, 99.0, 33.0),
                            1300.0, DriveDir * (LaunchSpeedMps * 100.0))))
        {
            return;
        }
        double PeakPropSpeedMps = 0.0;
        double MaxCarDzCm = 0.0;
        for (int32 Step = 0; Step < 60; ++Step)
        {
            Env.Step(1, 1.f / 120.f);
            PeakPropSpeedMps = FMath::Max(PeakPropSpeedMps, Target->GetPhysicsLinearVelocity().Size() * 0.01);
            MaxCarDzCm = FMath::Max(MaxCarDzCm, FMath::Abs(Probe.Box->GetComponentLocation().Z - LaunchPos.Z));
        }
        const double DispM = FVector::Dist(InitialPos, Target->GetComponentLocation()) * 0.01;
        const double CarFinalMps = Probe.Box->GetPhysicsLinearVelocity().Size2D() * 0.01;
        AddInfo(FString::Printf(
            TEXT("Knockable %s Chaos impact: disp=%.2f m peakProp=%.1f m/s carSpeed=%.1f->%.1f m/s maxCarDz=%.2f cm"),
            Label, DispM, PeakPropSpeedMps, LaunchSpeedMps, CarFinalMps, MaxCarDzCm));
        TestTrue(FString::Printf(TEXT("%s displaces on impact (>1.0 m)"), Label), DispM > 1.0);
        TestTrue(FString::Printf(TEXT("%s velocity bounded (<80 m/s)"), Label),
                 FMath::IsFinite(PeakPropSpeedMps) && PeakPropSpeedMps < 80.0);
        TestTrue(FString::Printf(TEXT("%s does not destabilize car (<5%% speed loss, <20cm Z)"), Label),
                 CarFinalMps > LaunchSpeedMps * 0.95 && MaxCarDzCm < 20.0);
        Probe.Destroy();
    };
    // BrakingBoard sits directly in the open trackside verge; test in-place.
    TestKnockable(TEXT("KnockableBoard"), TEXT("BrakingBoard"), nullptr);
    // TrafficCone lives inside a narrow marshal cache between tyre wall and catch fence;
    // stage the real cone body on an unobstructed straight section to isolate its impact.
    const FVector OpenSpot = Course.At(Course.Sample(10000.0));
    TestKnockable(TEXT("KnockableCone"), TEXT("TrafficCone"), &OpenSpot);

    return !HasAnyErrors();
}

// ===========================================================================
// Track 1.1 Wave 1 Contract Test: Outer-Arc Tecpro Zero-Intrusion Envelope,
// Tight-Corner 1.20 m Single Modules, Continuous Gravel Lip Height <= 5.0 cm,
// and Strictly Zero-Collision / Zero-WPO / Zero-Shadow Guardrails on New Visuals!
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrack11Wave1ContractTest, "UnrealTour.Track.Track11Wave1Contract",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrack11Wave1ContractTest::RunTest(const FString&)
{
    using namespace TourCircuit;

    // 1. Tight corner (R = 26 m, matching Suzuka Hairpin) -> must select 1.20 m single red/white blocks with 0.0 cm intrusion!
    {
        FWave3TrackDetails Details;
        constexpr double CenterR = 2600.0;   // 26 m centerline radius
        constexpr double SafeFront = 1400.0; // 14 m outer offset -> outer arc R = 40 m (< 60 m!)
        AppendOuterArcTecproRun(
            Details, 0.0, 42.0, -1,
            [&](double StM, FVector& OutCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm) -> bool
            {
                const double Theta = (StM * 100.0) / CenterR;
                // Right-hand turn: center of circle at (0, +CenterR), start at (0, 0) moving +X
                OutCenter = FVector(FMath::Sin(Theta) * CenterR, CenterR - FMath::Cos(Theta) * CenterR, 0.0);
                const FVector Fwd(FMath::Cos(Theta), FMath::Sin(Theta), 0.0);
                OutRight2D = FVector(-Fwd.Y, Fwd.X, 0.0);
                OutSafeFrontCm = SafeFront;
                OutGroundZCm = 0.0;
                return true;
            });

        TestTrue(FString::Printf(TEXT("Tight R=26m corner uses 1.20m single red blocks (%d)"), Details.TecproSingleRed.Num()),
                 Details.TecproSingleRed.Num() >= 15);
        TestTrue(FString::Printf(TEXT("Tight R=26m corner uses 1.20m single white blocks (%d)"), Details.TecproSingleWhite.Num()),
                 Details.TecproSingleWhite.Num() >= 15);
        TestEqual(TEXT("Tight R=26m corner zero inward intrusion (0.0 cm)"), Details.MaxTecproIntrusionCm, 0.0, 1e-4);
    }

    // 2. Sweeping corner (R = 95 m) -> uses 2.40 m paired blocks with 0.0 cm intrusion!
    {
        FWave3TrackDetails Details;
        constexpr double CenterR = 9500.0;
        constexpr double SafeFront = 1500.0;
        AppendOuterArcTecproRun(
            Details, 0.0, 60.0, +1,
            [&](double StM, FVector& OutCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm) -> bool
            {
                const double Theta = (StM * 100.0) / CenterR;
                OutCenter = FVector(FMath::Sin(Theta) * CenterR, -CenterR + FMath::Cos(Theta) * CenterR, 0.0);
                const FVector Fwd(FMath::Cos(Theta), -FMath::Sin(Theta), 0.0);
                OutRight2D = FVector(-Fwd.Y, Fwd.X, 0.0);
                OutSafeFrontCm = SafeFront;
                OutGroundZCm = 0.0;
                return true;
            });

        TestTrue(FString::Printf(TEXT("Sweeping R=95m corner uses 2.40m paired blocks (%d)"), Details.TecproBarriers.Num()),
                 Details.TecproBarriers.Num() >= 20);
        TestEqual(TEXT("Sweeping R=95m corner zero inward intrusion (0.0 cm)"), Details.MaxTecproIntrusionCm, 0.0, 1e-4);
    }

    // 3. Continuous Gravel Retaining Lip profile bounds: exposed <= 5.0 cm, buried == -4.0 cm
    {
        FBatch LipBatch;
        TArray<FVector> Pts;
        for (int32 i = 0; i <= 20; ++i)
        {
            const double A = double(i) * 0.05;
            Pts.Emplace(FMath::Sin(A) * 4000.0, FMath::Cos(A) * 4000.0, 0.0);
        }
        AppendContinuousGravelRetainingLip(LipBatch, Pts);
        TestTrue(TEXT("Continuous gravel lip emits triangles"), LipBatch.Indices.Num() >= 300);
        double MaxZ = -1e9, MinZ = 1e9;
        for (const FVector& P : LipBatch.Points)
        {
            MaxZ = FMath::Max(MaxZ, P.Z);
            MinZ = FMath::Min(MinZ, P.Z);
        }
        TestTrue(FString::Printf(TEXT("Continuous gravel lip exposed height <= 5.0 cm (got %.2f cm)"), MaxZ),
                 MaxZ > 3.5 && MaxZ <= 5.0);
        TestTrue(FString::Printf(TEXT("Continuous gravel lip buried >= 3.5 cm (got %.2f cm)"), MinZ),
                 MinZ <= -3.5 && MinZ >= -4.5);
    }

    // 4. Live Silverstone world audit of all Track 1.1 Wave 1 visual components
    {
        FScopedTrackWorld Env;
        if (!TestNotNull(TEXT("Track11 contract world created"), Env.World) ||
            !TestNotNull(TEXT("Track11 contract ATourTrack spawned"), Env.Track))
        {
            return false;
        }
        TArray<UInstancedStaticMeshComponent*> ISMs;
        Env.Track->GetComponents(ISMs);
        int32 LegacyGravelLips = 0;
        int32 LegacyFarCrowns = 0;
        int32 LegacyBroadleafWalls = 0;
        int32 HybridTrees = 0;
        int32 ZeroShadowSecStands = 0;
        int32 UnderstoryClusters = 0;
        int32 SkylineCount = 0;
        int32 PaddockHospCount = 0;
        for (const UInstancedStaticMeshComponent* ISM : ISMs)
        {
            if (!ISM || !ISM->GetStaticMesh()) continue;
            const FString MeshName = ISM->GetStaticMesh()->GetName();
            const int32 Cnt = ISM->GetInstanceCount();
            if (MeshName == TEXT("SM_ArchKit_FIA_GravelRetainingLip"))
            {
                LegacyGravelLips += Cnt;
            }
            if (MeshName.StartsWith(TEXT("SM_FarCrown_")))
            {
                LegacyFarCrowns += Cnt;
            }
            if (MeshName == TEXT("SM_ArchKit_Skyline_BroadleafTreeWall"))
            {
                LegacyBroadleafWalls += Cnt;
            }
            if (MeshName.StartsWith(TEXT("SM_HybridSkyline_")))
            {
                SkylineCount += Cnt;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero shadow"), *MeshName), ISM->CastShadow);
                TestFalse(FString::Printf(TEXT("%s zero RT"), *MeshName), ISM->bVisibleInRayTracing);
                TestFalse(FString::Printf(TEXT("%s zero DF"), *MeshName), ISM->bAffectDistanceFieldLighting);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                TestFalse(FString::Printf(TEXT("%s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
                TestTrue(TEXT("Silverstone HybridSkyline StartCullCm configured (>0)"),
                         ISM->InstanceStartCullDistance > 0);
                TestTrue(TEXT("Silverstone HybridSkyline EndCullCm configured (>StartCullCm and <=280000)"),
                         ISM->InstanceEndCullDistance > ISM->InstanceStartCullDistance && ISM->InstanceEndCullDistance <= 280000);
            }
            else if (MeshName.StartsWith(TEXT("SM_Hybrid")))
            {
                HybridTrees += Cnt;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                TestFalse(FString::Printf(TEXT("%s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
                if (MeshName.Contains(TEXT("Sapling")))
                {
                    TestFalse(FString::Printf(TEXT("%s zero shadow"), *MeshName), ISM->CastShadow);
                    TestTrue(TEXT("Silverstone EdgeSapling EndCullCm <= 32000"),
                             ISM->InstanceEndCullDistance > 0 && ISM->InstanceEndCullDistance <= 32000);
                }
            }
            if (MeshName.StartsWith(TEXT("SM_ArchKit_Skyline_")))
            {
                SkylineCount += Cnt;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero shadow"), *MeshName), ISM->CastShadow);
                TestFalse(FString::Printf(TEXT("%s zero RT"), *MeshName), ISM->bVisibleInRayTracing);
                TestFalse(FString::Printf(TEXT("%s zero DF"), *MeshName), ISM->bAffectDistanceFieldLighting);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                if (MeshName == TEXT("SM_ArchKit_Skyline_FarTreeWall"))
                {
                    TestTrue(TEXT("Silverstone SkylineFarTreeWall StartCullCm configured (>0)"),
                             ISM->InstanceStartCullDistance > 0);
                    TestTrue(TEXT("Silverstone SkylineFarTreeWall EndCullCm configured (>StartCullCm and <=280000)"),
                             ISM->InstanceEndCullDistance > ISM->InstanceStartCullDistance && ISM->InstanceEndCullDistance <= 280000);
                }
            }
            else if (MeshName.StartsWith(TEXT("SM_ArchKit_Understory_Cluster")) || MeshName == TEXT("SM_ArchKit_Understory_SlopeSkirt"))
            {
                UnderstoryClusters += Cnt;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero shadow"), *MeshName), ISM->CastShadow);
                TestFalse(FString::Printf(TEXT("%s zero RT"), *MeshName), ISM->bVisibleInRayTracing);
                TestFalse(FString::Printf(TEXT("%s zero DF"), *MeshName), ISM->bAffectDistanceFieldLighting);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
            }
            else if (MeshName.StartsWith(TEXT("SM_ArchKit_Paddock_Hospitality")))
            {
                PaddockHospCount += Cnt;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
            }
            else if (MeshName == TEXT("SM_ArchKit_Silverstone_GrandstandBay") && !ISM->CastShadow)
            {
                ZeroShadowSecStands += Cnt;
                TestEqual(TEXT("Secondary GrandstandBay NoCollision"), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(TEXT("Secondary GrandstandBay zero RT"), ISM->bVisibleInRayTracing);
                TestFalse(TEXT("Secondary GrandstandBay zero DF"), ISM->bAffectDistanceFieldLighting);
                TestFalse(TEXT("Secondary GrandstandBay zero WPO"), ISM->bEvaluateWorldPositionOffset);
            }
        }
        TestEqual(TEXT("Zero legacy discrete GravelRetainingLip ISM instances on Silverstone"), LegacyGravelLips, 0);
        TestEqual(TEXT("Zero legacy SM_FarCrown_* icosahedron blobs on Silverstone"), LegacyFarCrowns, 0);
        TestEqual(TEXT("Zero legacy origami SM_ArchKit_Skyline_BroadleafTreeWall on Silverstone"), LegacyBroadleafWalls, 0);
        TestTrue(FString::Printf(TEXT("Silverstone Hybrid C+B foliage deployed (%d)"), HybridTrees), HybridTrees >= 500);
        TestTrue(FString::Printf(TEXT("Silverstone 4 secondary grandstands deployed (%d bays, zero shadow)"), ZeroShadowSecStands), ZeroShadowSecStands >= 30);
        TestTrue(FString::Printf(TEXT("Silverstone composite understory clusters deployed (%d)"), UnderstoryClusters), UnderstoryClusters > 0);
        TestTrue(FString::Printf(TEXT("Silverstone skyline silhouettes deployed (%d)"), SkylineCount), SkylineCount >= 20);
        TestTrue(FString::Printf(TEXT("Silverstone paddock hospitality units deployed (%d)"), PaddockHospCount), PaddockHospCount >= 4);
    }

    return !HasAnyErrors();
}
#endif
