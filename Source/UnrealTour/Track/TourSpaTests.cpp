#include "TourTrack.h"
#include "CircuitCollisions.h"
#include "SpaCircuitBuilder.h"
#include "TourCircuitSurvey.h"
#include "TourTrackRegistry.h"
#include "TourTrackSceneryCommon.h"
#include "../Menu/TourCircuitDiagram.h"
#include "../TourRoute.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/TourContact.h"
#include "../Vehicle/Physics/TourContactGeometry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/OverlapResult.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/AutomationTest.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

namespace
{
struct FScopedSpaWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;

    FScopedSpaWorld()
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

        World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("SpaTrackTestWorld"),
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
            Track->SetTrackId(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
            Track->FinishSpawning(FTransform::Identity);
        }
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

    ~FScopedSpaWorld()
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

struct FSpaDynamicProbe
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
        Box = NewObject<UBoxComponent>(Actor, TEXT("SpaProbeChassis"));
        Box->SetMobility(EComponentMobility::Movable);
        Box->InitBoxExtent(HalfExtentCm);
        Box->SetCollisionProfileName(TEXT("PhysicsActor"));
        Box->SetNotifyRigidBodyCollision(true);
        Box->SetUseCCD(true);
        Box->SetLinearDamping(0.01f);
        Box->SetAngularDamping(0.68f);
        Box->SetMassOverrideInKg(NAME_None, float(MassKg), true);
        Box->SetEnableGravity(false);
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

void BuildSpaTriangleField(ATourTrack* Track, TourContactGeometry::FTriangleField& OutField)
{
    OutField.Reset();
    auto* Mesh = FindObject<UProceduralMeshComponent>(Track, TEXT("Circuit"));
    for (int32 S = 0; Mesh && S < Mesh->GetNumSections(); ++S)
    {
        const auto* Part = Mesh->GetProcMeshSection(S);
        if (!Part || !Part->bEnableCollision) continue;
        auto Vertex = [&](int32 K) { return Part->ProcVertexBuffer[Part->ProcIndexBuffer[K]].Position; };
        for (int32 K = 0; K + 2 < Part->ProcIndexBuffer.Num(); K += 3)
            OutField.AddTriangleCm(Vertex(K), Vertex(K + 1), Vertex(K + 2));
    }
    OutField.BuildCells();
}
} // namespace

// ===========================================================================
// 1. Spa 7.004 km 3D Survey, 19 Corners, 102.2 m Relief & Eau Rouge Curvature
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSpaCircuitTest, "UnrealTour.Track.SpaCircuit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSpaCircuitTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    const FTourTrackDescriptor* ByExact = FTourTrackRegistry::Find(TEXT("spa-francorchamps-gp"));
    const FTourTrackDescriptor* ByShort = FTourTrackRegistry::Find(TEXT("Spa"));
    const FTourTrackDescriptor* ByAlias = FTourTrackRegistry::Find(TEXT("spa-gp"));
    TestNotNull(TEXT("Spa registered by exact ID"), ByExact);
    TestEqual(TEXT("Spa alias matches exact"), ByShort, ByExact);
    TestEqual(TEXT("spa-gp alias matches exact"), ByAlias, ByExact);
    TestEqual(TEXT("ById(SpaFrancorchamps)"), &FTourTrackRegistry::ById(ETourCircuitId::SpaFrancorchamps), ByExact);

    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::SpaFrancorchamps);
    TestEqual(TEXT("Spa uniform 2 m samples"), Survey->NumSamples(), SpaSamples);
    TestEqual(TEXT("Spa 19 FIA corners"), Survey->Bends.Num(), 19);
    TestTrue(TEXT("Spa 7004 m GP loop (+/- 5 m)"), FMath::Abs(Survey->LengthCm - 700400.0) < 500.0);

    const double ReliefM = (Survey->MaxZCm - Survey->MinZCm) * 0.01;
    TestTrue(FString::Printf(TEXT("Spa 102.2 m vertical relief (%.2f m)"), ReliefM),
             ReliefM >= 100.5 && ReliefM <= 104.0);
    TestTrue(TEXT("Spa Eau Rouge valley normalized to Z ~= 0 m"), FMath::Abs(Survey->MinZCm) < 15.0);
    TestFalse(TEXT("Spa disables flat fallback plane"), Survey->bHasFlatFallbackGround);
    TestTrue(TEXT("Spa 3D elevation fallback grid loaded"), Survey->ElevationFallback.IsValid());
    TestTrue(TEXT("Spa fall-out floor is MinZ - 600 cm"),
             FMath::IsNearlyEqual(Survey->FallOutFloorZCm(), Survey->MinZCm - 600.0, 1e-3));

    // Verify Eau Rouge / Raidillon vertical curvature safety & smooth 2 m grades
    double MaxKvPos = 0.0, MaxKvNeg = 0.0, MaxDGrade = 0.0, MinNormalZ = 1.0;
    for (int32 I = 0; I < Survey->NumSamples(); ++I)
    {
        const double Kv = Survey->VerticalCurvAt(I);
        MaxKvPos = FMath::Max(MaxKvPos, Kv);
        MaxKvNeg = FMath::Max(MaxKvNeg, -Kv);
        const double DG = FMath::Abs(Survey->GradeAt(I + 1) - Survey->GradeAt(I));
        MaxDGrade = FMath::Max(MaxDGrade, DG);
        MinNormalZ = FMath::Min(MinNormalZ, Survey->RoadUp(I).Z);

        if (I % 35 == 0)
        {
            double Phase = 0.0;
            const double W = Survey->Width(I);
            TestTrue(TEXT("Inside Spa surveyed edge"),
                     Survey->ProjectOnCircuit(Survey->Offset(I, W - 25.0), Phase));
            TestFalse(TEXT("Beyond Spa surveyed edge"),
                      Survey->ProjectOnCircuit(Survey->Offset(I, W + 25.0), Phase));
        }
    }
    const double RvValley = 1.0 / FMath::Max(MaxKvPos, 1e-9);
    const double RvCrest = 1.0 / FMath::Max(MaxKvNeg, 1e-9);
    AddInfo(FString::Printf(
        TEXT("Spa 3D audit: len=%.2f m relief=%.2f m Rv_valley=%.1f m Rv_crest=%.1f m maxDGrade=%.5f minNz=%.4f"),
        Survey->LengthCm * 0.01, ReliefM, RvValley, RvCrest, MaxDGrade, MinNormalZ));
    TestTrue(FString::Printf(TEXT("Eau Rouge concave Rv >= 280 m (%.1f m)"), RvValley), RvValley >= 280.0);
    TestTrue(FString::Printf(TEXT("Raidillon convex Rv >= 320 m (%.1f m)"), RvCrest), RvCrest >= 320.0);
    TestTrue(FString::Printf(TEXT("Max 2 m |dGrade| <= 0.006 (%.5f)"), MaxDGrade), MaxDGrade <= 0.006);
    TestTrue(FString::Printf(TEXT("All 3D road normals N.Z >= 0.96 (%.4f)"), MinNormalZ), MinNormalZ >= 0.96);

    // High-speed corner radii guards (Eau Rouge, Raidillon, Pouhon, Blanchimont)
    auto MinRadius4M = [&](double StartM, double EndM)
    {
        double MaxK = 0.0;
        for (int32 I = Survey->SampleIndex(StartM * 100.0); I <= Survey->SampleIndex(EndM * 100.0); ++I)
        {
            const FVector A = Survey->At(I) - Survey->At(I - 4);
            const FVector B = Survey->At(I + 4) - Survey->At(I);
            const double Denom = A.Size2D() * B.Size2D() * (A + B).Size2D();
            if (Denom > 1e-6)
                MaxK = FMath::Max(MaxK, 200.0 * FMath::Abs(A.X * B.Y - A.Y * B.X) / Denom);
        }
        return MaxK > 1e-6 ? 1.0 / MaxK : 9999.0;
    };
    TestTrue(TEXT("Eau Rouge MinR4 >= 85 m"), MinRadius4M(782.0, 848.0) >= 85.0);
    TestTrue(TEXT("Raidillon MinR4 >= 90 m"), MinRadius4M(852.0, 962.0) >= 90.0);
    TestTrue(TEXT("Pouhon 1 MinR4 >= 85 m"), MinRadius4M(3605.0, 3740.0) >= 85.0);
    TestTrue(TEXT("Pouhon 2 MinR4 >= 85 m"), MinRadius4M(3750.0, 3895.0) >= 85.0);
    TestTrue(TEXT("Blanchimont 1 MinR4 >= 180 m"), MinRadius4M(5688.0, 5862.0) >= 180.0);
    TestTrue(TEXT("Blanchimont 2 MinR4 >= 160 m"), MinRadius4M(5948.0, 6160.0) >= 160.0);

    // Fallback grid coverage at Eau Rouge (0 m), Les Combes (102 m), and S/F (36 m)
    for (double CheckStationM : {0.0, 815.0, 2360.0, 3750.0, 5950.0})
    {
        const FVector P = Survey->At(Survey->SampleIndex(CheckStationM * 100.0));
        bool bCov = false;
        const double H = Survey->FallbackHeightM(P.X, P.Y, bCov);
        TestTrue(FString::Printf(TEXT("Fallback covered at st=%.0f m (H=%.1f vs Z=%.1f m)"),
                                 CheckStationM, H, P.Z * 0.01),
                 bCov && FMath::Abs(H - P.Z * 0.01) < 2.5);
    }

    // Minimap diagram & landmarks populated
    const TArray<FVector2D>& Diag = TourMenu::DiagramPoints(ETourCircuitId::SpaFrancorchamps);
    const TArray<TourMenu::FDiagramLandmark>& Landmarks = TourMenu::DiagramLandmarks(ETourCircuitId::SpaFrancorchamps);
    TestTrue(TEXT("Spa minimap diagram high-res (>1000 pts)"), Diag.Num() > 1000);
    TestTrue(TEXT("Spa minimap landmarks populated (>=8)"), Landmarks.Num() >= 8);

    // Verify BuildSpaGeometry normals/tangents, classic red-yellow FIA kerbs & P2 2.67 m NearTerrain
    FSpaBuildGeometry Geo;
    FSpaGroundMask SpaMask;
    FSpaTerrainEvaluator TerrainEval;
    BuildSpaGeometry(*Survey, Geo, &SpaMask, &TerrainEval, true);
    TestTrue(TEXT("Spa road mesh built"), Geo.Road.Points.Num() > 100000);
    TestTrue(TEXT("Spa dedicated kerb mesh built"), Geo.Kerbs.Points.Num() > 15000);
    TestEqual(TEXT("Spa road UV count"), Geo.Road.UVs.Num(), Geo.Road.Points.Num());
    TestEqual(TEXT("Spa road UV1 count"), Geo.Road.UV1.Num(), Geo.Road.Points.Num());
    TestEqual(TEXT("Spa kerb UV count"), Geo.Kerbs.UVs.Num(), Geo.Kerbs.Points.Num());
    TestEqual(TEXT("Spa kerb UV1 count"), Geo.Kerbs.UV1.Num(), Geo.Kerbs.Points.Num());
    for (int32 K = 0; K < Geo.Road.Points.Num(); ++K)
    {
        const FVector& N = Geo.Road.Normals[K];
        if (!N.IsNormalized() || N.Z < 0.88 || FMath::Abs(N | Geo.Road.Tangents[K].TangentX) > 0.002)
        {
            AddError(FString::Printf(TEXT("Bad Spa road normal/tangent at %d (N=%s)"), K, *N.ToString()));
            return false;
        }
    }
    int32 RedKerbVerts = 0, YellowKerbVerts = 0;
    for (int32 K = 0; K < Geo.Kerbs.Points.Num(); ++K)
    {
        const FVector& N = Geo.Kerbs.Normals[K];
        if (!N.IsNormalized() || N.Z < 0.88 || FMath::Abs(N | Geo.Kerbs.Tangents[K].TangentX) > 0.002)
        {
            AddError(FString::Printf(TEXT("Bad Spa kerb normal/tangent at %d (N=%s)"), K, *N.ToString()));
            return false;
        }
        const FColor C = Geo.Kerbs.Colors[K];
        if (C.R > 120 && C.G < 45 && C.B < 45) ++RedKerbVerts;
        if (C.R > 170 && C.G > 110 && C.B < 45) ++YellowKerbVerts;
    }
    TestTrue(TEXT("Spa iconic red kerb vertices present"), RedKerbVerts > 5000);
    TestTrue(TEXT("Spa iconic yellow kerb vertices present"), YellowKerbVerts > 5000);
    TestTrue(TEXT("Spa asphalt & gravel runoff meshes built"),
             Geo.RunoffAsphalt.Indices.Num() > 10000 && Geo.RunoffGravel.Indices.Num() > 3000);
    TestTrue(TEXT("Spa watertight Armco & Tyre barrier meshes built"),
             Geo.Guardrails.Indices.Num() > 50000 && Geo.TyreBarriers.Indices.Num() > 5000);
    TestTrue(TEXT("Spa P2 2.67 m NearTerrain, 8 m FarTerrain & 4 m/16 m Collision built"),
             Geo.NearTerrain.Indices.Num() > 600000 && Geo.Terrain.Indices.Num() > 100000 &&
             Geo.TerrainCollision.Indices.Num() > 40000);

    // Spa P2 terrain audit: zero poke-through under tarmac/kerbs/runoff/gravel & sculpted Ardennes topography!
    {
        int32 PokeThroughCount = 0;
        for (int32 I = 0; I < Survey->NumSamples(); I += 5)
        {
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const double Sign = (SideIdx == 0) ? -1.0 : +1.0;
                const double Wall = Survey->Wall(I, SideIdx);
                for (double Frac : {0.0, 0.5, 0.92})
                {
                    const double Lat = Sign * Wall * Frac;
                    const FVector Pt = SpaRoadOffsetSurface(*Survey, I, Lat, 0.0);
                    const double TerZ = TerrainEval.EvalZCm(Pt.X, Pt.Y);
                    if (TerZ > Pt.Z - 18.0) ++PokeThroughCount;
                }
            }
        }
        TestEqual(TEXT("Spa P2 zero terrain poke-through beneath road/kerbs/runoff/gravel"), PokeThroughCount, 0);

        auto SampleOffWallDeltaM = [&](double StationM, int32 SideSign, double BackFromWallM) -> double
        {
            const int32 Row = Survey->SampleIndex(StationM * 100.0);
            const double Wall = Survey->Wall(Row, SideSign > 0 ? 1 : 0);
            const FVector Pt = SpaRoadOffsetSurface(*Survey, Row, double(SideSign) * (Wall + BackFromWallM * 100.0), 0.0);
            bool bCov = false;
            const double BaseM = Survey->FallbackHeightM(Pt.X, Pt.Y, bCov);
            const double TerM = TerrainEval.EvalZCm(Pt.X, Pt.Y) * 0.01;
            return TerM - BaseM;
        };

        const double RaidillonCutM = SampleOffWallDeltaM(920.0, +1, 26.0);
        const double PouhonBankM   = SampleOffWallDeltaM(3740.0, +1, 44.0);
        const double KemmelGorgeM  = SampleOffWallDeltaM(1580.0, -1, 30.0);
        const double BlanchGorgeM  = SampleOffWallDeltaM(6000.0, +1, 28.0);
        const double BusStopBankM  = SampleOffWallDeltaM(6660.0, -1, 36.0);
        const double KemmelSwaleM  = SampleOffWallDeltaM(1580.0, -1, 4.5);
        AddInfo(FString::Printf(
            TEXT("Spa P2 topography deltas: RaidillonCut=%+.2fm PouhonBank=%+.2fm KemmelGorge=%+.2fm BlanchGorge=%+.2fm BusStopBank=%+.2fm KemmelSwale=%+.2fm"),
            RaidillonCutM, PouhonBankM, KemmelGorgeM, BlanchGorgeM, BusStopBankM, KemmelSwaleM));
        TestTrue(TEXT("Spa P2 Eau Rouge/Raidillon steep hillside cutting (>= +8 m)"), RaidillonCutM >= 8.0);
        TestTrue(TEXT("Spa P2 Pouhon tiered spectator amphitheater (>= +7 m)"), PouhonBankM >= 7.0);
        TestTrue(TEXT("Spa P2 Kemmel Straight gorge cutting (>= +5 m)"), KemmelGorgeM >= 5.0);
        TestTrue(TEXT("Spa P2 Blanchimont forest gorge cutting (>= +5 m)"), BlanchGorgeM >= 5.0);
        TestTrue(TEXT("Spa P2 Bus Stop spectator embankment (>= +4 m)"), BusStopBankM >= 4.0);
        TestTrue(TEXT("Spa P2 Kemmel roadside drainage swale depressed (<= -0.30 m)"), KemmelSwaleM <= -0.30);
    }

    // Verify all Spa Stage 3 P0 materials exist cleanly under /Game/Track/Spa/Materials/
    for (const TCHAR* MatPath : {
        TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"),
        TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"),
        TEXT("/Game/Track/Spa/Materials/M_SpaRunoff.M_SpaRunoff"),
        TEXT("/Game/Track/Spa/Materials/M_SpaGravel.M_SpaGravel"),
        TEXT("/Game/Track/Spa/Materials/M_SpaTerrain.M_SpaTerrain"),
        TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco"),
        TEXT("/Game/Track/Spa/Materials/M_SpaTyreWall.M_SpaTyreWall"),
        TEXT("/Game/Track/Spa/Materials/M_SpaStructure.M_SpaStructure"),
        TEXT("/Game/Track/Spa/Materials/M_SpaWeathering.M_SpaWeathering"),
        TEXT("/Game/Track/Spa/Foliage/M_SpaArdennesFoliage.M_SpaArdennesFoliage"),
    })
    {
        TestNotNull(FString::Printf(TEXT("Spa P0/P1 material loaded: %s"), MatPath),
                    LoadObject<UMaterialInterface>(nullptr, MatPath));
    }
    return !HasAnyErrors();
}

// ===========================================================================
// 2. Spa Watertight Chaos Barriers, Zero Intrusion & Nanite Verification
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSpaBarrierCollisionTest, "UnrealTour.Track.SpaBarrierCollisions",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSpaBarrierCollisionTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    FScopedSpaWorld Env;
    if (!TestNotNull(TEXT("Spa world created"), Env.World) ||
        !TestNotNull(TEXT("Spa ATourTrack spawned"), Env.Track))
        return false;

    ATourTrack* Track = Env.Track;
    UWorld* World = Env.World;
    const TSharedRef<const FTourCircuitSurvey> Survey = Track->GetSurvey();

    auto* Armco = Track->GetGuardrails();
    auto* TyreWalls = Track->GetTyreBarriers();
    if (!TestNotNull(TEXT("Spa Guardrails component"), Armco) ||
        !TestNotNull(TEXT("Spa TyreBarriers component"), TyreWalls))
        return false;

    for (UProceduralMeshComponent* Comp : {Armco, TyreWalls})
    {
        TestEqual(FString::Printf(TEXT("Spa %s QueryAndPhysics enabled"), *Comp->GetName()),
                  Comp->GetCollisionEnabled(), ECollisionEnabled::QueryAndPhysics);
        TestTrue(FString::Printf(TEXT("Spa %s tagged TourBarrier"), *Comp->GetName()),
                 TourTrackCollision::IsSolidBarrier(Comp));
        TestTrue(FString::Printf(TEXT("Spa %s cooked collision section"), *Comp->GetName()),
                 Comp->GetNumSections() > 0 && Comp->GetProcMeshSection(0) != nullptr &&
                 Comp->GetProcMeshSection(0)->bEnableCollision);
    }
    TestTrue(TEXT("Spa TyreBarriers tagged TourTyreBarrier"), TourTrackCollision::IsTyreBarrier(TyreWalls));
    TestFalse(TEXT("Spa Guardrails not tagged TourTyreBarrier"), TourTrackCollision::IsTyreBarrier(Armco));

    // Verify offline-cooked Nanite StaticMeshes loaded under /Game/Track/Spa/Nanite (incl. P2 NearTerrain)
    {
        TArray<UStaticMeshComponent*> SMCs;
        Track->GetComponents(SMCs);
        int32 NaniteGuardrail = 0, NaniteTyre = 0, NaniteVenue = 0, NaniteTerrain = 0, NaniteNearTerrain = 0;
        for (const UStaticMeshComponent* SMC : SMCs)
        {
            if (!SMC || !SMC->GetStaticMesh()) continue;
            const FString Name = SMC->GetName();
            if (!Name.StartsWith(TEXT("SM_Spa"))) continue;
            TestTrue(FString::Printf(TEXT("%s Nanite enabled"), *Name),
                     SMC->GetStaticMesh()->GetNaniteSettings().bEnabled);
            TestEqual(FString::Printf(TEXT("%s visual-only NoCollision"), *Name),
                      SMC->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
            if (Name.StartsWith(TEXT("SM_SpaGuardrail_"))) ++NaniteGuardrail;
            else if (Name.StartsWith(TEXT("SM_SpaTyreWall_"))) ++NaniteTyre;
            else if (Name.StartsWith(TEXT("SM_SpaVenue_"))) ++NaniteVenue;
            else if (Name.StartsWith(TEXT("SM_SpaNearTerrain_"))) ++NaniteNearTerrain;
            else if (Name.StartsWith(TEXT("SM_SpaTerrain_"))) ++NaniteTerrain;
        }
        AddInfo(FString::Printf(
            TEXT("Spa Nanite tiles: guardrail=%d tyre=%d venue=%d farTerrain=%d nearTerrain=%d"),
            NaniteGuardrail, NaniteTyre, NaniteVenue, NaniteTerrain, NaniteNearTerrain));
        TestTrue(TEXT("Spa Nanite guardrail tiles loaded (>=6)"), NaniteGuardrail >= 6);
        TestTrue(TEXT("Spa Nanite tyre wall tiles loaded (>=4)"), NaniteTyre >= 4);
        TestTrue(TEXT("Spa Nanite venue tiles loaded (>=1)"), NaniteVenue >= 1);
        TestTrue(TEXT("Spa Nanite far terrain tiles loaded (>=8)"), NaniteTerrain >= 8);
        TestTrue(TEXT("Spa P2 2.67 m NearTerrain Nanite tiles loaded (>=16)"), NaniteNearTerrain >= 16);
    }

    // Verify Spa Stage 4/5 knockable brake boards, Nanite ISM furniture, landmarks & 8,504 conifers seated cleanly on P2 terrain
    {
        FSpaBuildGeometry GeoRef;
        FSpaGroundMask MaskRef;
        FSpaTerrainEvaluator EvalRef;
        BuildSpaGeometry(*Survey, GeoRef, &MaskRef, &EvalRef, false);

        int32 KnockableBrakeBoards = 0;
        for (UPrimitiveComponent* Prop : Track->GetKnockableProps())
        {
            if (Prop && TourTrackCollision::IsKnockableProp(Prop))
                ++KnockableBrakeBoards;
        }
        TestTrue(FString::Printf(TEXT("Spa knockable FIA brake boards spawned (>=12, got %d)"), KnockableBrakeBoards),
                 KnockableBrakeBoards >= 12);

        TArray<UInstancedStaticMeshComponent*> ISMs;
        Track->GetComponents(ISMs);
        int32 ConiferInstances = 0, FurnitureInstances = 0, LandmarkInstances = 0;
        int32 FloatingTrees = 0, FloatingScreens = 0;
        bool bHasEauRougeStand = false, bHasEndurancePits = false, bHasBigScreen = false;
        for (const UInstancedStaticMeshComponent* ISM : ISMs)
        {
            if (!ISM || !ISM->GetStaticMesh()) continue;
            const FString MeshName = ISM->GetStaticMesh()->GetName();
            const int32 Count = ISM->GetInstanceCount();
            TestEqual(FString::Printf(TEXT("Spa P1 ISM %s NoCollision"), *MeshName),
                      ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
            if (MeshName == TEXT("SM_SpaArdennesSpruce") || MeshName == TEXT("SM_SpaArdennesPine") ||
                MeshName == TEXT("SM_BotanicalSpruce") || MeshName == TEXT("SM_BotanicalScotsPine") ||
                MeshName == TEXT("SM_BotanicalSilverBirch") ||
                MeshName == TEXT("SM_BotanicalConiferCluster_Ardennes") ||
                MeshName.StartsWith(TEXT("SM_HybridSpruce_")) || MeshName.StartsWith(TEXT("SM_HybridPine_")) ||
                MeshName.StartsWith(TEXT("SM_HybridBirch_")) ||
                MeshName == TEXT("SM_HybridGrove_Spruce") || MeshName == TEXT("SM_HybridGrove_Pine"))
            {
                TestFalse(FString::Printf(TEXT("Spa %s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                TestFalse(FString::Printf(TEXT("Spa %s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
                if (MeshName == TEXT("SM_BotanicalConiferCluster_Ardennes"))
                {
                    TestEqual(TEXT("Spa retired legacy masked SM_BotanicalConiferCluster_Ardennes"), Count, 0);
                }
                const bool bIsGrove = (MeshName == TEXT("SM_BotanicalConiferCluster_Ardennes") ||
                                       MeshName == TEXT("SM_HybridGrove_Spruce") ||
                                       MeshName == TEXT("SM_HybridGrove_Pine"));
                ConiferInstances += bIsGrove ? (Count * 4) : Count;
                for (int32 K = 0; K < Count; ++K)
                {
                    FTransform Tx;
                    if (ISM->GetInstanceTransform(K, Tx, true))
                    {
                        const FVector P = Tx.GetLocation();
                        const double TerZ = EvalRef.EvalZCm(P.X, P.Y);
                        if (P.Z > TerZ - 10.0 || P.Z < TerZ - 180.0) ++FloatingTrees;
                    }
                }
            }
            else if (MeshName.Contains(TEXT("Sapling")))
            {
                TestFalse(FString::Printf(TEXT("Spa %s zero shadow"), *MeshName), ISM->CastShadow);
                TestFalse(FString::Printf(TEXT("Spa %s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                TestFalse(FString::Printf(TEXT("Spa %s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
            }
            else if (MeshName.StartsWith(TEXT("SM_SpaEauRouge")) || MeshName.StartsWith(TEXT("SM_SpaMain")) ||
                     MeshName.StartsWith(TEXT("SM_SpaF1Pit")) || MeshName.StartsWith(TEXT("SM_SpaRaceControl")) ||
                     MeshName.StartsWith(TEXT("SM_SpaEndurance")) || MeshName.StartsWith(TEXT("SM_SpaStartGantry")))
            {
                LandmarkInstances += Count;
                if (MeshName == TEXT("SM_SpaEauRougeStand") && Count >= 1) bHasEauRougeStand = true;
                if (MeshName == TEXT("SM_SpaEndurancePits") && Count >= 1) bHasEndurancePits = true;
            }
            else if (MeshName.StartsWith(TEXT("SM_Spa")))
            {
                FurnitureInstances += Count;
                if (MeshName == TEXT("SM_SpaBigScreen") && Count >= 4)
                {
                    bHasBigScreen = true;
                    for (int32 K = 0; K < Count; ++K)
                    {
                        FTransform Tx;
                        if (ISM->GetInstanceTransform(K, Tx, true))
                        {
                            const FVector P = Tx.GetLocation();
                            const double TerZ = EvalRef.EvalZCm(P.X, P.Y);
                            if (FMath::Abs(P.Z - (TerZ - 28.0)) > 25.0) ++FloatingScreens;
                        }
                    }
                }
            }
            else if (MeshName == TEXT("SM_ArchKit_Skyline_FarTreeWall"))
            {
                TestEqual(TEXT("Spa retired legacy origami SM_ArchKit_Skyline_FarTreeWall"), Count, 0);
            }
            else if (MeshName == TEXT("SM_HybridSkyline_ConiferWall"))
            {
                TestTrue(TEXT("Spa HybridSkyline_ConiferWall StartCullCm configured (>0)"),
                         ISM->InstanceStartCullDistance > 0);
                TestTrue(TEXT("Spa HybridSkyline_ConiferWall EndCullCm configured (>0 and <=180000)"),
                         ISM->InstanceEndCullDistance > ISM->InstanceStartCullDistance && ISM->InstanceEndCullDistance <= 180000);
                TestFalse(TEXT("Spa HybridSkyline_ConiferWall zero shadow"), ISM->CastShadow);
                TestFalse(TEXT("Spa HybridSkyline_ConiferWall zero WPO"), ISM->bEvaluateWorldPositionOffset);
                TestFalse(TEXT("Spa HybridSkyline_ConiferWall zero WPO velocity"), ISM->bWorldPositionOffsetWritesVelocity);
            }
        }
        AddInfo(FString::Printf(
            TEXT("Spa P2 scenery seating audit: brakeBoards=%d furniture=%d landmarks=%d conifers=%d floatingTrees=%d floatingScreens=%d"),
            KnockableBrakeBoards, FurnitureInstances, LandmarkInstances, ConiferInstances, FloatingTrees, FloatingScreens));
        TestTrue(TEXT("Spa P1 Eau Rouge hillside Grandstand spawned"), bHasEauRougeStand);
        TestTrue(TEXT("Spa P1 classic red-roofed Endurance Pits spawned"), bHasEndurancePits);
        TestTrue(TEXT("Spa P1 SpaBigScreen jumbotrons spawned (>=4)"), bHasBigScreen);
        TestTrue(TEXT("Spa P1 FIA micro-furniture instanced (>=1000)"), FurnitureInstances >= 1000);
        TestTrue(TEXT("Spa P1 iconic architectural landmarks instanced (>=8)"), LandmarkInstances >= 8);
        TestTrue(TEXT("Spa P1 Ardennes 3D conifer forest instanced (>=2000)"), ConiferInstances >= 2000);
        TestEqual(TEXT("Spa P2 ZERO floating Ardennes conifers on sculpted terrain"), FloatingTrees, 0);
        TestEqual(TEXT("Spa P2 ZERO floating Spa BigScreens on sculpted terrain"), FloatingScreens, 0);

        // Item 669: Automated horizontal OBB footprint clearance regression test across all Spa foliage & skyline ISMs
        // plus direct verification of IsFootprintClearOfCircuitCorridor against the historical T9 foldback failure modes.
        {
            const FFoliageClearanceAuditResult FoliageAudit = AuditTrackFoliageClearance(*Track, *Survey, 0.0);
            AddInfo(FString::Printf(
                TEXT("Spa foliage/skyline OBB clearance audit: comps=%d instances=%d worstClear=%.2f m (%s) violations=%d"),
                FoliageAudit.ComponentsChecked, FoliageAudit.InstancesChecked,
                FoliageAudit.WorstClearanceCm * 0.01, *FoliageAudit.WorstMeshName, FoliageAudit.ViolationCount));
            TestTrue(TEXT("Spa foliage clearance audit inspected >= 5 ISM components"), FoliageAudit.ComponentsChecked >= 5);
            TestTrue(TEXT("Spa foliage clearance audit inspected >= 2000 instances"), FoliageAudit.InstancesChecked >= 2000);
            TestEqual(FString::Printf(TEXT("Spa ZERO foliage/skyline OBB intrusions inside Survey.Wall (first: %s#%d @ s=%.1fm clear=%.2fm)"),
                *FoliageAudit.FirstViolation.MeshName, FoliageAudit.FirstViolation.InstanceIndex,
                FoliageAudit.FirstViolation.NearestStationM, FoliageAudit.FirstViolation.MinClearanceCm * 0.01),
                FoliageAudit.ViolationCount, 0);

            // Prove general helper catches both direct center intrusion (src_s=2336, 2440) and rotated OBB tip
            // intrusion where center is +16..29 m outside T9's wall (src_s=2492, 2544) on Malmedy -> Speaker's Corner.
            const double TestWallHalfLenCm = TrackSceneryMetrics::HybridConiferSkylineWallHalfLenCm * 1.30;
            const double TestWallHalfDepthCm = TrackSceneryMetrics::HybridConiferSkylineWallHalfDepthCm * 1.15;
            for (double SrcStationM : {2336.0, 2440.0, 2492.0, 2544.0})
            {
                const int32 SrcRow = Survey->SampleIndex(SrcStationM * 100.0);
                const FVector Fwd = Survey->Along2D(SrcRow);
                const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                const double WOffCm = Survey->Wall(SrcRow, 1) + 15500.0 + 5500.0;
                const FVector WPos = Survey->Line[SrcRow] + Right * WOffCm;
                TestFalse(FString::Printf(TEXT("IsFootprintClearOfCircuitCorridor rejects T9 foldback wall from src_s=%.0fm"), SrcStationM),
                    IsFootprintClearOfCircuitCorridor(
                        *Survey, FVector2D(WPos.X, WPos.Y), Fwd.Rotation().Yaw,
                        TestWallHalfLenCm, TestWallHalfDepthCm,
                        TrackSceneryMetrics::SpaSkylineWallMinWallClearanceCm, &MaskRef));
            }

            // Prove immunity to FCircuitGroundMask's 60 m Chamfer saturation and 160 m grid cutoff:
            // a Band 1 horizon point >= 270 m outside track clears a 100 m (> 60 m) requirement cleanly.
            const FVector2D Ctr(Survey->BoundsCm.GetCenter().X, Survey->BoundsCm.GetCenter().Y);
            const FVector2D FarPt = TourHorizonLayout::ResolveClearedHorizonPointCm(
                *Survey, Ctr, 0.0, TourHorizonLayout::TreelineFrontClearanceCm,
                TourHorizonLayout::DefaultConiferWallHalfDepthCm);
            TestTrue(TEXT("IsFootprintClearOfCircuitCorridor clears Band 1 horizon point at 100 m req (>60 m Chamfer cap, >160 m grid cutoff)"),
                IsFootprintClearOfCircuitCorridor(
                    *Survey, FarPt, 90.0, TestWallHalfLenCm, TestWallHalfDepthCm, 10000.0, &MaskRef));
        }
    }

    // Verify Spa Stage 3 P0 materials & 2048x2048 GroundMask bindings on live runtime components
    {
        auto* CircuitMesh = FindObject<UProceduralMeshComponent>(Track, TEXT("Circuit"));
        TestNotNull(TEXT("Spa Circuit procedural mesh"), CircuitMesh);
        if (CircuitMesh)
        {
            auto MatBaseName = [](UMaterialInterface* M) -> FString
            {
                return M && M->GetMaterial() ? M->GetMaterial()->GetName() : FString();
            };
            TestEqual(TEXT("Spa Section 2 uses M_SpaWeathering"), MatBaseName(CircuitMesh->GetMaterial(2)), FString(TEXT("M_SpaWeathering")));
            TestTrue(TEXT("Spa Section 2 weathering decals zero-collision"),
                     CircuitMesh->GetProcMeshSection(2) != nullptr &&
                     !CircuitMesh->GetProcMeshSection(2)->bEnableCollision &&
                     CircuitMesh->GetProcMeshSection(2)->ProcIndexBuffer.Num() > 1000);
            TestEqual(TEXT("Spa Section 4 uses M_SpaAsphalt"), MatBaseName(CircuitMesh->GetMaterial(4)), FString(TEXT("M_SpaAsphalt")));
            TestEqual(TEXT("Spa Section 8 uses M_SpaRunoff"), MatBaseName(CircuitMesh->GetMaterial(8)), FString(TEXT("M_SpaRunoff")));
            TestEqual(TEXT("Spa Section 9 uses M_SpaGravel"), MatBaseName(CircuitMesh->GetMaterial(9)), FString(TEXT("M_SpaGravel")));
            TestEqual(TEXT("Spa Section 10 uses M_SpaKerb"), MatBaseName(CircuitMesh->GetMaterial(10)), FString(TEXT("M_SpaKerb")));
            if (UMaterialInstanceDynamic* RunoffMID = Cast<UMaterialInstanceDynamic>(CircuitMesh->GetMaterial(8)))
            {
                UTexture* GMTex = nullptr;
                TestTrue(TEXT("Spa Runoff GroundMask texture parameter bound"),
                         RunoffMID->GetTextureParameterValue(TEXT("GroundMask"), GMTex) && GMTex != nullptr);
                if (UTexture2D* GM2D = Cast<UTexture2D>(GMTex))
                {
                    TestEqual(TEXT("Spa GroundMask width == 2048"), GM2D->GetSizeX(), 2048);
                    TestEqual(TEXT("Spa GroundMask height == 2048"), GM2D->GetSizeY(), 2048);
                }
            }
            else
            {
                AddError(TEXT("Spa Section 8 Runoff material is not a GroundMask MID"));
            }
        }
    }

    // Full 7.004 km zero racing-line barrier intrusion sweep
    int32 IntrusionHits = 0;
    FString FirstIntrusion;
    const FVector CarHalfExtent(244.0, 98.0, 33.0);
    FCollisionQueryParams SweepParams(SCENE_QUERY_STAT(SpaRacingLineSweep), false);
    for (int32 I = 0; I < Survey->NumSamples(); I += 2)
    {
        const double MaxLat = FMath::Max(0.0, Survey->Width(I) - 105.0);
        for (double Lat : {0.0, -MaxLat, MaxLat})
        {
            const FTransform Tx = Survey->TransformAtStationCm(Survey->StationsCm[I], Lat, 52.0);
            TArray<FOverlapResult> Overlaps;
            if (World->OverlapMultiByChannel(Overlaps, Tx.GetLocation(), Tx.GetRotation(),
                    ECC_WorldStatic, FCollisionShape::MakeBox(CarHalfExtent), SweepParams))
            {
                for (const FOverlapResult& Ov : Overlaps)
                {
                    if (TourTrackCollision::IsSolidBarrier(Ov.GetComponent()))
                    {
                        ++IntrusionHits;
                        if (FirstIntrusion.IsEmpty())
                        {
                            FirstIntrusion = FString::Printf(TEXT("st=%.1fm lat=%.2fm comp=%s"),
                                Survey->StationsCm[I] * 0.01, Lat * 0.01, *GetNameSafe(Ov.GetComponent()));
                        }
                    }
                }
            }
        }
    }
    TestEqual(FString::Printf(TEXT("Spa zero racing-line barrier intrusions (%s)"), *FirstIntrusion),
              IntrusionHits, 0);

    // Verify outer tyre barriers block radial rays at all iconic Spa corners
    const FCollisionQueryParams RayParams(SCENE_QUERY_STAT(SpaBarrierRay), true);
    struct FSpaCornerRay { const TCHAR* Name; double StationM; int32 Side; };
    const FSpaCornerRay CornerRays[] = {
        {TEXT("La Source outer"),       295.0, -1},
        {TEXT("Eau Rouge outer"),       815.0, +1},
        {TEXT("Raidillon outer"),       930.0, -1},
        {TEXT("Les Combes outer"),     2230.0, -1},
        {TEXT("Bruxelles outer"),      2880.0, -1},
        {TEXT("Pouhon outer"),         3740.0, +1},
        {TEXT("Campus/Stavelot outer"),4840.0, -1},
        {TEXT("Blanchimont outer"),    6020.0, +1},
        {TEXT("Bus Stop outer"),       6655.0, -1},
    };
    for (const FSpaCornerRay& C : CornerRays)
    {
        const int32 Row = Survey->SampleIndex(C.StationM * 100.0);
        const double WallDist = Survey->Wall(Row, C.Side > 0 ? 1 : 0);
        const FVector Start = SpaRoadOffsetSurface(*Survey, Row, 0.0, 60.0);
        const FVector End = SpaRoadOffsetSurface(*Survey, Row, double(C.Side) * (WallDist + 600.0), 60.0);
        FHitResult Hit;
        const bool bTyreHit = TyreWalls->LineTraceComponent(Hit, Start, End, RayParams);
        TestTrue(FString::Printf(TEXT("Spa %s TyreBarrier blocks radial ray"), C.Name), bTyreHit);
        FHitResult ArmcoHit;
        const bool bArmcoHit = Armco->LineTraceComponent(ArmcoHit, Start, End, RayParams);
        TestTrue(FString::Printf(TEXT("Spa %s Armco behind tyre wall blocks radial ray"), C.Name), bArmcoHit);
    }

    // Dynamic 1300 kg GT3 head-on crash into La Source outer TyreBarriers (108 km/h)
    {
        const int32 Row = Survey->SampleIndex(29500.0);
        const FVector Start = SpaRoadOffsetSurface(*Survey, Row, 0.0, 58.0);
        const FVector OutDir = -Survey->Right(Row); // Left = outer wall at La Source right hairpin
        FHitResult RefHit;
        const bool bFound = TyreWalls->LineTraceComponent(RefHit, Start, Start + OutDir * 5000.0, RayParams);
        TestTrue(TEXT("Located Spa La Source outer tyre wall"), bFound);
        if (bFound)
        {
            const FVector WallPt = RefHit.ImpactPoint;
            const FVector LaunchPos = WallPt - OutDir * 1200.0;
            const double LaunchMps = 30.0; // 108 km/h
            FSpaDynamicProbe Probe;
            if (TestTrue(TEXT("Spawn Spa La Source tyre crash probe"),
                    Probe.Spawn(World, LaunchPos, OutDir.Rotation(), FVector(227.0, 99.0, 33.0),
                                1300.0, OutDir * (LaunchMps * 100.0))))
            {
                double MaxPastCm = -1e9;
                double MinFwdMps = LaunchMps;
                bool bFinite = true;
                for (int32 S = 0; S < 140; ++S)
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
                    MaxPastCm = FMath::Max(MaxPastCm, ((P - WallPt) | OutDir) + 227.0);
                    MinFwdMps = FMath::Min(MinFwdMps, (V | OutDir) * 0.01);
                }
                const double FinalMps = Probe.Box->GetPhysicsLinearVelocity().Size2D() * 0.01;
                const double ReboundMps = FMath::Max(0.0, -(Probe.Box->GetPhysicsLinearVelocity() | OutDir) * 0.01);
                const double AbsorbedPct = (1.0 - FMath::Square(FinalMps / LaunchMps)) * 100.0;
                AddInfo(FString::Printf(
                    TEXT("Spa La Source tyre impact: final=%.1f km/h rebound=%.1f km/h absorbed=%.1f%% maxPast=%.1f cm"),
                    FinalMps * 3.6, ReboundMps * 3.6, AbsorbedPct, MaxPastCm));
                TestTrue(TEXT("Spa tyre crash finite"), bFinite);
                TestTrue(TEXT("Spa tyre crash collided cleanly"), MaxPastCm > -100.0 && MinFwdMps < 10.0);
                TestTrue(TEXT("Spa tyre crash zero pass-through (<150 cm)"), MaxPastCm < 150.0);
                TestTrue(TEXT("Spa tyre crash high energy absorption (>80%)"), AbsorbedPct > 80.0 && ReboundMps < 8.0);
                Probe.Destroy();
            }
        }
    }

    // Dynamic 1300 kg GT3 oblique 126 km/h scrape along Kemmel Straight Armco
    {
        const int32 Row = Survey->SampleIndex(155000.0); // Kemmel Straight
        const FVector Fwd = Survey->Along2D(Row);
        const FVector Right = FVector(-Fwd.Y, Fwd.X, 0.0);
        const FVector Start = SpaRoadOffsetSurface(*Survey, Row, 0.0, 58.0);
        FHitResult ArmcoHit;
        const bool bFound = Armco->LineTraceComponent(ArmcoHit, Start, Start + Right * 3000.0, RayParams);
        TestTrue(TEXT("Located Spa Kemmel Straight right Armco"), bFound);
        if (bFound)
        {
            const FVector Approach = (Fwd * FMath::Cos(FMath::DegreesToRadians(20.0)) +
                                      Right * FMath::Sin(FMath::DegreesToRadians(20.0))).GetSafeNormal();
            const FVector LaunchPos = ArmcoHit.ImpactPoint - Approach * 1000.0;
            const double LaunchMps = 35.0; // 126 km/h
            FSpaDynamicProbe Probe;
            if (TestTrue(TEXT("Spawn Spa Kemmel Armco scrape probe"),
                    Probe.Spawn(World, LaunchPos, Approach.Rotation(), FVector(227.0, 99.0, 33.0),
                                1300.0, Approach * (LaunchMps * 100.0))))
            {
                double MaxPastCm = -1e9;
                for (int32 S = 0; S < 100; ++S)
                {
                    Env.Step(1, 1.f / 120.f);
                    MaxPastCm = FMath::Max(MaxPastCm, (Probe.Box->GetComponentLocation() - ArmcoHit.ImpactPoint) | Right);
                }
                const double FinalFwdMps = (Probe.Box->GetPhysicsLinearVelocity() | Fwd) * 0.01;
                const double FinalOutMps = (Probe.Box->GetPhysicsLinearVelocity() | Right) * 0.01;
                AddInfo(FString::Printf(
                    TEXT("Spa Kemmel Armco scrape: fwd=%.1f km/h out=%.1f km/h maxPast=%.1f cm"),
                    FinalFwdMps * 3.6, FinalOutMps * 3.6, MaxPastCm));
                TestTrue(TEXT("Spa Armco zero pass-through"), MaxPastCm < 120.0 && MaxPastCm > -250.0);
                TestTrue(TEXT("Spa Armco deflects outward velocity cleanly"), FinalOutMps < 5.0 && FinalFwdMps > 12.0);
                Probe.Destroy();
            }
        }
    }
    return !HasAnyErrors();
}

// ===========================================================================
// 3. Spa Red-Yellow Kerbs & 245+ km/h Eau Rouge / Raidillon Compression Ride
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSpaKerbsAndEauRougeTest, "UnrealTour.Track.SpaKerbsAndGrass",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSpaKerbsAndEauRougeTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    FScopedSpaWorld Env;
    if (!TestNotNull(TEXT("Spa world created"), Env.World) ||
        !TestNotNull(TEXT("Spa ATourTrack spawned"), Env.Track))
        return false;

    ATourTrack* Track = Env.Track;
    const TSharedRef<const FTourCircuitSurvey> Survey = Track->GetSurvey();

    // 1. Physical 3D red-yellow FIA kerb profile checks
    struct FSpaKerbProbe { const TCHAR* Name; double StationM; int32 Side; double MinPeakCm; double MaxPeakCm; };
    const FSpaKerbProbe Probes[] = {
        {TEXT("La Source inner"),  290.0, +1, 4.0, 5.5},
        {TEXT("Eau Rouge safety"), 815.0, -1, 2.2, 3.6},
        {TEXT("Les Combes inner"),2215.0, +1, 4.0, 5.5},
        {TEXT("Pouhon 1 inner"),  3670.0, -1, 4.0, 5.5},
        {TEXT("Bus Stop 1 inner"),6652.0, +1, 4.0, 5.5},
    };
    for (const FSpaKerbProbe& P : Probes)
    {
        const int32 Row = Survey->SampleIndex(P.StationM * 100.0);
        const double W = Survey->Width(Row);
        double MinRelZ = 1e9, MaxRelZ = -1e9, MinNormalZ = 1.0;
        const FVector S0 = SpaRoadOffsetSurface(*Survey, Row, double(P.Side) * (W + 84.0), 50.0);
        const FVector S1 = SpaRoadOffsetSurface(*Survey, Row + 1, double(P.Side) * (Survey->Width(Row + 1) + 84.0), 50.0);
        const double B0 = SpaRoadSurfaceZCm(*Survey, Row, double(P.Side) * (W + 84.0));
        const double B1 = SpaRoadSurfaceZCm(*Survey, Row + 1, double(P.Side) * (Survey->Width(Row + 1) + 84.0));
        for (int32 Step = 0; Step <= 40; ++Step)
        {
            const double Frac = double(Step) / 40.0;
            FHitResult Hit;
            if (Track->TraceGround(Hit, FMath::Lerp(S0, S1, Frac), 75.0))
            {
                const double RelZ = Hit.ImpactPoint.Z - FMath::Lerp(B0, B1, Frac);
                MinRelZ = FMath::Min(MinRelZ, RelZ);
                MaxRelZ = FMath::Max(MaxRelZ, RelZ);
                MinNormalZ = FMath::Min(MinNormalZ, Hit.ImpactNormal.Z);
            }
        }
        AddInfo(FString::Printf(TEXT("Spa kerb %s: crest=[%.2f..%.2f] cm ribDelta=%.2f cm minNz=%.3f"),
                                P.Name, MinRelZ, MaxRelZ, MaxRelZ - MinRelZ, MinNormalZ));
        TestTrue(FString::Printf(TEXT("Spa %s kerb height in [%.1f..%.1f] cm (%.2f cm)"),
                                 P.Name, P.MinPeakCm, P.MaxPeakCm, MaxRelZ),
                 MaxRelZ >= P.MinPeakCm && MaxRelZ <= P.MaxPeakCm);
        TestTrue(FString::Printf(TEXT("Spa %s kerb normals safe (%.3f >= 0.92)"), P.Name, MinNormalZ),
                 MinNormalZ >= 0.92);
    }

    // 2. 960 Hz Eau Rouge -> Raidillon flat-out 245 km/h compression ride (GT3 & SU7!)
    TourContactGeometry::FTriangleField Field;
    BuildSpaTriangleField(Track, Field);
    TestTrue(TEXT("Spa cooked collision field populated"), Field.Faces.Num() > 200000);

    TourDrive::FRoute Route;
    Route.InitFromSurvey(Survey);

    auto RunEauRougeCompression = [&](const TCHAR* Label, bool bGT3, double SpeedKph)
    {
        // Start on the downhill approach to Eau Rouge (Station 740 m) and drive flat-out
        // through the 0.0 m valley bottom (815 m) and up Raidillon (+16.8% climb) past 980 m!
        const double StartStationM = 740.0;
        const FTransform StartTx = Survey->TransformAtStationCm(StartStationM * 100.0, 0.0, 50.0);
        const FVector Fwd = StartTx.GetRotation().GetForwardVector();
        const double SpeedMps = SpeedKph / 3.6;

        TourUltra::FVehicleState VS;
        if (bGT3)
        {
            VS.ApplyProfile(TourVehicleRegistry::MakeProfile(
                TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3)));
        }
        const double MassKg = bGT3 ? VS.Profile.MassKg : TourUltra::FSpec::Mass;

        TourContact::FBody Body;
        Body.X = StartTx.GetLocation() * 0.01;
        Body.V = Fwd * SpeedMps;
        Body.W = FVector::ZeroVector;
        Body.R = StartTx.GetRotation();
        Body.Moment = FVector(MassKg * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
                              MassKg * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
                              MassKg * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        Body.Gravity = -9.81;
        Body.MassKg = MassKg;
        TourUltra::FBattery Battery;

        int32 LostContacts = 0;
        int32 HardBottomFrames = 0;
        double MinGroundZ = 1e9, MaxGroundZ = -1e9;
        double PeakTravelCm = -100.0;
        double PeakSpeedKph = 0.0;
        bool bFinite = true;

        int32 HintEdge = Survey->SampleIndex(StartStationM * 100.0);
        auto QueryFP = [&](const FVector& CenterM, const FVector& LongAxis, const FVector& LatAxis,
                           double HalfLengthM, double HalfWidthM, TourContactGeometry::FFootprint& Out)
        {
            Out = TourContactGeometry::FFootprint();
            Out.Center = CenterM; Out.LongAxis = LongAxis; Out.LatAxis = LatAxis;
            Out.HalfLengthM = HalfLengthM; Out.HalfWidthM = HalfWidthM;
            const FVector Ccm = CenterM * 100.0;
            const auto Patch = Route.Project(FVector2D(Ccm), HintEdge);
            const double HalfW = Survey->Width(Patch.Edge);
            Out.CenterBeyond = Patch.Distance - HalfW;
            bool bField = false;
            const double DefaultM = Survey->FallbackHeightM(Ccm.X, Ccm.Y, bField);
            bool bHit = false;
            Out.CenterHeightM = Field.SamplePointM(CenterM, DefaultM, bHit, true);
            Out.CenterSurfaceKind = Out.CenterBeyond <= 1e-6 ? 0 : 2;
            TourContactGeometry::FTriangleField::FRectResult RR;
            Field.QueryRectangle(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, DefaultM, bField, RR);
            Out.bOverlapHit = RR.bSweptHit;
            Out.bFieldCoverage = bField;
            Out.TrianglesTested = RR.TrianglesTested;
            double MinH = 1e9, MaxH = -1e9;
            for (int32 K = 0; K < RR.Count && Out.Count < TourContactGeometry::MaxFootprintSamples; ++K)
            {
                auto S = RR.Samples[K];
                S.Beyond = Out.CenterBeyond;
                S.SurfaceKind = Out.CenterSurfaceKind;
                Out.Samples[Out.Count++] = S;
                MinH = FMath::Min(MinH, S.HeightM);
                MaxH = FMath::Max(MaxH, S.HeightM);
            }
            Out.MinHeightM = Out.Count > 0 ? MinH : RR.MinHeightM;
            Out.MaxHeightM = Out.Count > 0 ? MaxH : RR.MaxHeightM;
        };

        // 3.6 s at ~68 m/s = ~245 m -> drives cleanly from Station 740 m through 815 m valley up to ~985 m!
        // Follow the authentic Eau Rouge -> Raidillon racing line (straight-lining across the 13 m road
        // width: left apex -3.8 m at 815 m, right apex +3.8 m at 910 m, left exit -2.8 m at 1015 m).
        constexpr double OuterDt = 1.0 / 120.0;
        constexpr int32 OuterFrames = 432;
        auto EauRougeLineOffsetCm = [](double StationM) -> double
        {
            const double E1 = FMath::Exp(-FMath::Square((StationM - 815.0) / 38.0));
            const double E2 = FMath::Exp(-FMath::Square((StationM - 912.0) / 46.0));
            const double E3 = FMath::Exp(-FMath::Square((StationM - 1015.0) / 48.0));
            return (-380.0 * E1) + (380.0 * E2) + (-260.0 * E3);
        };
        for (int32 F = 0; F < OuterFrames; ++F)
        {
            const auto Proj = Route.Project(FVector2D(Body.X.X * 100.0, Body.X.Y * 100.0), HintEdge);
            HintEdge = Proj.Edge;
            const double AimStCm = Proj.Along + 2800.0;
            const FVector2D AimC = Route.At(AimStCm);
            const FVector2D AimT = (Route.At(AimStCm + 200.0) - Route.At(AimStCm - 200.0)).GetSafeNormal();
            const FVector2D AimR(-AimT.Y, AimT.X);
            const FVector2D AimPt = AimC + AimR * EauRougeLineOffsetCm(AimStCm * 0.01);
            const FVector2D ToAim = (AimPt - FVector2D(Body.X.X * 100.0, Body.X.Y * 100.0)).GetSafeNormal();
            const FVector FwdCur = Body.R.GetForwardVector();
            const FVector2D Fwd2 = FVector2D(FwdCur.X, FwdCur.Y).GetSafeNormal();
            const double Cross = Fwd2.X * ToAim.Y - Fwd2.Y * ToAim.X;
            const double Dot = Fwd2.X * ToAim.X + Fwd2.Y * ToAim.Y;
            // Regulate cruise speed to target SpeedMps (prevents 1,548 hp SU7 from exceeding 330 km/h mid-corner)
            const double CurSpeedMps = Body.V.Size2D();
            PeakSpeedKph = FMath::Max(PeakSpeedKph, CurSpeedMps * 3.6);
            const double SpeedErr = SpeedMps - CurSpeedMps;
            const double MaxSteerDeg = bGT3 ? 6.0 : 3.2;
            const double SteerDeg = FMath::Clamp(
                FMath::RadiansToDegrees(FMath::Atan2(Cross, FMath::Max(0.1, Dot))) * 0.75,
                -MaxSteerDeg, MaxSteerDeg);

            TourContact::FControls Controls;
            Controls.Pedal = FMath::Clamp(0.35 + SpeedErr * 0.15, 0.0, 1.0);
            Controls.Brake = FMath::Clamp((-SpeedErr - 2.0) * 0.08, 0.0, 0.4);
            Controls.Steer = SteerDeg;

            TourContact::FResult Res;
            TourContact::SolveClassifiedFootprint(
                Body, Controls, Battery, OuterDt, 8,
                [&](FVector P, double& Beyond)
                {
                    const auto Patch = Route.Project(FVector2D(P.X * 100.0, P.Y * 100.0), HintEdge);
                    Beyond = Patch.Distance - Survey->Width(Patch.Edge);
                    bool bCov = false;
                    const double DefM = Survey->FallbackHeightM(P.X * 100.0, P.Y * 100.0, bCov);
                    bool bHit = false;
                    return Field.SamplePointM(P, DefM, bHit, true);
                },
                [&](int32, double, const TourContact::FBody&, const TourContact::FPoint* Pts, const TourContact::FResult&)
                {
                    bool bAnyBottom = false;
                    for (int32 I = 0; I < 4; ++I)
                    {
                        if (!Pts[I].Supported) ++LostContacts;
                        MinGroundZ = FMath::Min(MinGroundZ, Pts[I].Ground.Z);
                        MaxGroundZ = FMath::Max(MaxGroundZ, Pts[I].Ground.Z);
                        PeakTravelCm = FMath::Max(PeakTravelCm, Pts[I].Travel * 100.0);
                        if (Pts[I].Travel > 0.118) bAnyBottom = true;
                    }
                    if (bAnyBottom) ++HardBottomFrames;
                },
                Res, &VS,
                [&](const TourContact::FPoint&) { return 0; },
                QueryFP);

            Body.Advance(Res.Force, Res.Torque, OuterDt);
            if (Body.X.ContainsNaN() || Body.V.ContainsNaN() || Body.W.ContainsNaN())
            {
                bFinite = false;
                break;
            }
        }

        const double ClimbM = MaxGroundZ - MinGroundZ;
        AddInfo(FString::Printf(
            TEXT("Spa EauRouge->Raidillon %s @%.0f km/h (peak=%.1f km/h): Z=[%.2f..%.2f] m climb=%.1f m peakTravel=%.2f cm bottomSubsteps=%d lostContacts=%d"),
            Label, SpeedKph, PeakSpeedKph, MinGroundZ, MaxGroundZ, ClimbM, PeakTravelCm, HardBottomFrames, LostContacts));

        TestTrue(FString::Printf(TEXT("Spa EauRouge %s state finite"), Label), bFinite);
        TestTrue(FString::Printf(TEXT("Spa EauRouge %s climbed Raidillon >= 12 m (%.1f m)"), Label, ClimbM), ClimbM >= 12.0);
        TestEqual(FString::Printf(TEXT("Spa EauRouge %s ZERO contact loss at 245 km/h"), Label), LostContacts, 0);
        TestEqual(FString::Printf(TEXT("Spa EauRouge %s ZERO suspension bottoming-out"), Label), HardBottomFrames, 0);
    };

    RunEauRougeCompression(TEXT("GT3"), true, 245.0);
    RunEauRougeCompression(TEXT("SU7"), false, 245.0);

    return !HasAnyErrors();
}
#endif
