#include "CircuitCollisions.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaScenery.h"
#include "MonzaSurveyMeta.h"
#include "MonzaWeathering.h"
#include "TourTrack.h"
#include "TourTrackCache.h"
#include "TourTrackRegistry.h"
#include "TourTrackSceneryCommon.h"
#include "../TourRaceRules.h"
#include "../TourRoute.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/TourContact.h"
#include "../Vehicle/Physics/TourContactGeometry.h"
#include "../Vehicle/Physics/TourContactSim.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/OverlapResult.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "ProceduralMeshComponent.h"

namespace
{
struct FScopedMonzaWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;

    FScopedMonzaWorld()
    {
        UWorld::InitializationValues IVS;
        IVS.InitializeScenes(true)
           .AllowAudioPlayback(false)
           .RequiresHitProxies(false)
           .CreatePhysicsScene(true)
           .CreateNavigation(false)
           .CreateAISystem(false)
           .ShouldSimulatePhysics(false)
           .EnableTraceCollision(true);

        World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("MonzaTrackTestWorld"),
                                    nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World) return;
        FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
        Context.SetCurrentWorld(World);
        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->BeginPlay();

        Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
        if (Track)
        {
            Track->SetTrackId(TourTrackRegistry::ETourCircuitId::MonzaGP);
            Track->FinishSpawning(FTransform::Identity);
        }
    }

    ~FScopedMonzaWorld()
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

void BuildMonzaTriangleFieldFromTrack(ATourTrack* Track, TourContactGeometry::FTriangleField& OutField)
{
    OutField.Reset();
    auto* Mesh = FindObject<UProceduralMeshComponent>(Track, TEXT("Circuit"));
    for (int32 S = 0; Mesh && S < Mesh->GetNumSections(); ++S)
    {
        const auto* Part = Mesh->GetProcMeshSection(S);
        if (!Part || !Part->bEnableCollision) continue;
        auto Vertex = [&](int32 K) { return Part->ProcVertexBuffer[Part->ProcIndexBuffer[K]].Position; };
        for (int32 K = 0; K + 2 < Part->ProcIndexBuffer.Num(); K += 3)
        {
            OutField.AddTriangleCm(Vertex(K), Vertex(K + 1), Vertex(K + 2));
        }
    }
    OutField.BuildCells();
}
} // namespace

// ===========================================================================
// 1. Monza GP Wave 1 Complete Survey, Geometry, Italian Tricolore Kerbs,
//    Zero Bow-Tie, Sopraelevata Isolation, 6.8 km Terrain, Parkland Budgets,
//    Barriers, Vehicle Box Sweep & Warm Cache (< 500 ms) Verification
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMonzaCircuitTest, "UnrealTour.Track.MonzaCircuit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMonzaCircuitTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::MonzaGP);
    const int32 N = Survey->NumSamples();
    TestEqual(TEXT("Monza 2897 uniform 2 m samples"), N, MonzaSamples);
    TestEqual(TEXT("Monza 11 FIA corners"), Survey->Bends.Num(), 11);
    TestTrue(FString::Printf(TEXT("Monza 5793 m GP loop (+/- 1 m, got %.2f m)"), Survey->LengthCm * 0.01),
             FMath::Abs(Survey->LengthCm - 579300.0) <= 100.0);

    const double ReliefM = (Survey->MaxZCm - Survey->MinZCm) * 0.01;
    TestTrue(FString::Printf(TEXT("Monza 12.8 +/- 1.0 m vertical relief (got %.2f m)"), ReliefM),
             ReliefM >= 11.8 && ReliefM <= 13.8);
    TestFalse(TEXT("Monza disables flat fallback plane"), Survey->bHasFlatFallbackGround);
    TestTrue(TEXT("Monza 6.8+ km elevation fallback grid loaded"), Survey->ElevationFallback.IsValid());
    if (Survey->ElevationFallback.IsValid())
    {
        const FVector2D SpanM = Survey->ElevationFallback.BoundsCm.GetSize() * 0.01;
        TestTrue(FString::Printf(TEXT("Monza terrain fallback >= 6.8 km x 6.8 km (got %.0f x %.0f m)"), SpanM.X, SpanM.Y),
                 SpanM.X >= 6800.0 && SpanM.Y >= 6800.0);
    }

    // Sopraelevata isolation: NEVER activate Figure-8 crossover!
    TestFalse(TEXT("Monza Crossover.bActive == false (Sopraelevata isolated from Suzuka Figure-8)"),
              Survey->Crossover.bActive);
    TestEqual(TEXT("Monza populates 1 OverheadStructureZone (Sopraelevata)"), Survey->OverheadStructures.Num(), 1);
    if (Survey->OverheadStructures.Num() == 1)
    {
        const FOverheadStructureZone& Ov = Survey->OverheadStructures[0];
        const double SoffitClearanceCm = Ov.SoffitZCm - MonzaMeta::SopraelevataRoadZCm;
        TestTrue(FString::Printf(TEXT("Sopraelevata soffit clearance >= 650 cm (got %.1f cm)"), SoffitClearanceCm),
                 SoffitClearanceCm >= 650.0);
        TestTrue(FString::Printf(TEXT("Sopraelevata deck thickness >= 60 cm (got %.1f cm)"), Ov.DeckThicknessCm),
                 Ov.DeckThicknessCm >= 60.0);
        TestTrue(FString::Printf(TEXT("Sopraelevata pier clearance >= 350 cm (got %.1f cm)"), Ov.PierClearanceCm),
                 Ov.PierClearanceCm >= 350.0);
    }
    TestEqual(TEXT("Monza populates 3 AcousticZones (Sopraelevata underpass + 2 pit wall halves)"),
              Survey->AcousticZones.Num(), 3);

    // 4 forest-free infield crane pockets (R >= 35 m)
    TestEqual(TEXT("Monza exports 4 forest-free crane pockets"), int32(UE_ARRAY_COUNT(MonzaMeta::CranePockets)), 4);
    for (const MonzaMeta::FMonzaCranePocket& Pocket : MonzaMeta::CranePockets)
    {
        TestTrue(FString::Printf(TEXT("Crane pocket %s R >= 35 m (got %.1f m)"), Pocket.Id, Pocket.RadiusCm * 0.01),
                 Pocket.RadiusCm >= 3500.0);
    }

    // Strict FIA Geometry, AI Curvature Union & Zero Bow-Tie Invariant
    {
        const double DsM = Survey->SpacingCm * 0.01;
        double MaxGrade = 0.0;
        double MaxDGrade = 0.0;
        double MaxDKappaDs = 0.0;
        double MaxWallOverR = 0.0;
        double PrevGrade = 0.0;
        double PrevKappa = 0.0;

        for (int32 I = 0; I < N; ++I)
        {
            const FVector P0 = Survey->At(I);
            const FVector P1 = Survey->At(I + 1);
            const double Grade = (P1.Z - P0.Z) / Survey->SpacingCm;
            MaxGrade = FMath::Max(MaxGrade, FMath::Abs(Grade));
            if (I > 0) MaxDGrade = FMath::Max(MaxDGrade, FMath::Abs(Grade - PrevGrade));
            PrevGrade = Grade;

            const FVector2D Tm(Survey->Along2D(I - 1));
            const FVector2D Tp(Survey->Along2D(I + 1));
            const double SignedK = (Tm.X * Tp.Y - Tm.Y * Tp.X) / (2.0 * DsM);
            if (I > 0) MaxDKappaDs = FMath::Max(MaxDKappaDs, FMath::Abs(SignedK - PrevKappa) / DsM);
            PrevKappa = SignedK;

            if (FMath::Abs(SignedK) > 1e-4)
            {
                const double RLocalM = 1.0 / FMath::Abs(SignedK);
                const int32 InnerIdx = (SignedK > 0.0) ? 1 : 0;
                const double WInnerM = Survey->Wall(I, InnerIdx) * 0.01;
                MaxWallOverR = FMath::Max(MaxWallOverR, WInnerM / RLocalM);
            }
        }
        TestTrue(FString::Printf(TEXT("Monza max grade <= 2.5%% (got %.3f%%)"), MaxGrade * 100.0), MaxGrade <= 0.025);
        TestTrue(FString::Printf(TEXT("Monza max |dGrade| <= 0.005 (got %.5f)"), MaxDGrade), MaxDGrade <= 0.005);
        TestTrue(FString::Printf(TEXT("Monza max |dKappa/ds| <= 0.008 m^-2 (got %.5f)"), MaxDKappaDs), MaxDKappaDs <= 0.008);
        TestTrue(FString::Printf(TEXT("Monza zero bow-tie W_wall_inner <= 0.72 * R_local (got %.4f)"), MaxWallOverR),
                 MaxWallOverR <= 0.72);

        // AI Curvature Union radii per corner
        TestTrue(TEXT("T1 Rettifilo R >= 16 m"), MonzaMeta::CornerDefs[0].MinRadiusM >= 16.0);
        TestTrue(TEXT("T2 Rettifilo R >= 16 m"), MonzaMeta::CornerDefs[1].MinRadiusM >= 16.0);
        TestTrue(TEXT("T3 Curva Grande R >= 250 m (no false AI dirty-air lift)"), MonzaMeta::CornerDefs[2].MinRadiusM >= 250.0);
        TestTrue(TEXT("T4 Roggia R >= 22 m"), MonzaMeta::CornerDefs[3].MinRadiusM >= 22.0);
        TestTrue(TEXT("T5 Roggia R >= 22 m"), MonzaMeta::CornerDefs[4].MinRadiusM >= 22.0);
        TestTrue(TEXT("T8 Ascari R >= 70 m"), MonzaMeta::CornerDefs[7].MinRadiusM >= 70.0);
        TestTrue(TEXT("T9 Ascari R >= 70 m"), MonzaMeta::CornerDefs[8].MinRadiusM >= 70.0);
        TestTrue(TEXT("T10 Ascari R >= 70 m"), MonzaMeta::CornerDefs[9].MinRadiusM >= 70.0);
        for (const MonzaMeta::FMonzaCornerMeta& C : MonzaMeta::CornerDefs)
        {
            TestTrue(FString::Printf(TEXT("Bend %s arc length >= 22 m (got %.1f m)"), C.Id, C.ExitM - C.EntryM),
                     (C.ExitM - C.EntryM) >= 22.0);
        }
        TestTrue(TEXT("S/F to T1 Rettifilo apex in 490..530 m"),
                 MonzaMeta::CornerDefs[0].ApexM >= 490.0 && MonzaMeta::CornerDefs[0].ApexM <= 530.0);
    }

    // Build procedural geometry & verify every Wave 1 structural invariant
    FMonzaBuildGeometry Geo;
    FMonzaGroundMask Mask;
    FMonzaTerrainEvaluator Eval;
    BuildMonzaGeometry(*Survey, Geo, &Mask, &Eval, true);

    TestTrue(TEXT("Monza road mesh built"), Geo.Road.Points.Num() > 80000);
    TestTrue(TEXT("Monza Tricolore FIA kerb mesh built"), Geo.Kerbs.Points.Num() > 10000);
    TestTrue(TEXT("Monza paved runoff & 7 gravel traps built"),
             Geo.RunoffAsphalt.Indices.Num() > 8000 && Geo.RunoffGravel.Indices.Num() > 2500);
    TestTrue(TEXT("Monza continuous Armco & tyre barriers built"),
             Geo.Guardrails.Indices.Num() > 40000 && Geo.TyreBarriers.Indices.Num() > 4000);
    TestTrue(TEXT("Monza concrete pit wall & structures built"), Geo.Structures.Indices.Num() > 500);
    TestTrue(TEXT("Monza visual terrain & Chaos collision terrain built"),
             Geo.Terrain.Indices.Num() > 50000 && Geo.TerrainCollision.Indices.Num() > 20000);

    // Zero inverted/self-intersecting quads on road, kerbs, runoff & gravel!
    auto CheckUpwardTriBatch = [&](const TCHAR* Label, const FBatch& B, double MinNormalZ)
    {
        int32 InvertedCount = 0;
        for (int32 K = 0; K + 2 < B.Indices.Num(); K += 3)
        {
            const FVector& A = B.Points[B.Indices[K]];
            const FVector& Bv = B.Points[B.Indices[K + 1]];
            const FVector& C = B.Points[B.Indices[K + 2]];
            const FVector Cross = (C - A) ^ (Bv - A);
            const double Len = Cross.Size();
            if (Len < 1e-3 || (Cross.Z / Len) < MinNormalZ) ++InvertedCount;
        }
        TestEqual(FString::Printf(TEXT("Zero inverted/degenerate triangles on %s"), Label), InvertedCount, 0);
    };
    CheckUpwardTriBatch(TEXT("Road"), Geo.Road, 0.90);
    CheckUpwardTriBatch(TEXT("Kerbs"), Geo.Kerbs, 0.94);
    CheckUpwardTriBatch(TEXT("RunoffAsphalt"), Geo.RunoffAsphalt, 0.90);
    CheckUpwardTriBatch(TEXT("RunoffGravel"), Geo.RunoffGravel, 0.90);

    // Italian Tricolore kerb vertex colors (Verde + Bianco + Rosso) + kerb peak <= 4.95 cm
    {
        int32 VerdeVerts = 0, BiancoVerts = 0, RossoVerts = 0;
        for (int32 K = 0; K < Geo.Kerbs.Points.Num(); ++K)
        {
            const FVector& Nrm = Geo.Kerbs.Normals[K];
            if (!Nrm.IsNormalized() || Nrm.Z < 0.94 || FMath::Abs(Nrm | Geo.Kerbs.Tangents[K].TangentX) > 0.002)
            {
                AddError(FString::Printf(TEXT("Bad Monza kerb normal/tangent at %d (N.Z=%.3f)"), K, Nrm.Z));
                return false;
            }
            const FColor C = Geo.Kerbs.Colors[K];
            // FBatch stores linear FLinearColor::ToFColor(false), so Verde (0.015, 0.215, 0.055) -> ~(4, 55, 14).
            if (C.G > 38 && C.G > C.R * 2 && C.G > C.B * 2) ++VerdeVerts;
            if (C.R > 170 && C.G > 170 && C.B > 160) ++BiancoVerts;
            if (C.R > 130 && C.G < 40 && C.B < 40) ++RossoVerts;
        }
        TestTrue(FString::Printf(TEXT("Monza Tricolore Verde kerb vertices present (%d)"), VerdeVerts), VerdeVerts > 2000);
        TestTrue(FString::Printf(TEXT("Monza Tricolore Bianco kerb vertices present (%d)"), BiancoVerts), BiancoVerts > 2000);
        TestTrue(FString::Printf(TEXT("Monza Tricolore Rosso kerb vertices present (%d)"), RossoVerts), RossoVerts > 2000);
    }

    // Zero terrain poke-through beneath road, runoff, and gravel!
    {
        int32 PokeThroughHits = 0;
        for (int32 I = 0; I < N; I += 5)
        {
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const double Sign = (SideIdx == 0) ? -1.0 : +1.0;
                const double Lat = Sign * Survey->Wall(I, SideIdx) * 0.85;
                const FVector Pt = MonzaRoadOffsetSurface(*Survey, I, Lat, 0.0);
                if (Eval.EvalZCm(Pt.X, Pt.Y) > Pt.Z - 18.0) ++PokeThroughHits;
            }
        }
        TestEqual(TEXT("Zero terrain poke-through beneath Monza road/runoff/gravel"), PokeThroughHits, 0);
    }

    // Sopraelevata MUST NOT write FlagStructure onto Serraglio tarmac!
    {
        int32 StructureFlagsOnSerraglio = 0;
        const int32 S0 = Survey->SampleIndex(MonzaMeta::SopraelevataStartM * 100.0);
        const int32 S1 = Survey->SampleIndex(MonzaMeta::SopraelevataEndM * 100.0);
        for (int32 I = S0; I <= S1; ++I)
        {
            const FVector Pt = Survey->At(I);
            const uint8 Flags = Mask.SampleFlags(Pt.X, Pt.Y);
            if ((Flags & FMonzaGroundMask::FlagStructure) != 0u) ++StructureFlagsOnSerraglio;
        }
        TestEqual(TEXT("Sopraelevata bridge does NOT write FlagStructure onto Serraglio tarmac"),
                  StructureFlagsOnSerraglio, 0);
    }

    // Weathering decals built cleanly
    {
        FBatch Weathering;
        BuildMonzaWeathering(*Survey, Weathering);
        TestTrue(TEXT("Monza Wave 1 weathering decals built"), Weathering.Indices.Num() > 2500);
    }

    // Live ATourTrack::BuildMonzaWorld audit:
    // GroundMask, SurfaceGrid, VenueNanite.manifest, MultiDeckCells == 0,
    // Barrier tags/PhysMats, 16 Brake Boards (MaxDrawDistanceCm = 85000),
    // Parkland ISM budgets, Vehicle Box Sweep IntrusionHits == 0 & Warm Cache < 500 ms!
    {
        FScopedMonzaWorld Env;
        if (!TestNotNull(TEXT("Monza headless world created"), Env.World) ||
            !TestNotNull(TEXT("Monza ATourTrack spawned"), Env.Track))
            return false;

        ATourTrack* Track = Env.Track;
        UWorld* World = Env.World;

        TestNotNull(TEXT("Monza GroundMaskTexture created"), Track->GetGroundMaskTexture());
        TestTrue(TEXT("Monza GroundMaskBounds populated"),
                 Track->GetGroundMaskBounds().B > 0.f && Track->GetGroundMaskBounds().A > 0.f);
        TestTrue(TEXT("Monza GroundSurfaceGrid valid"),
                 Track->GetGroundSurfaceGrid().IsValid() && Track->GetGroundSurfaceGrid()->IsValid());

        const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Monza") / TEXT("VenueNanite.manifest");
        TestTrue(TEXT("Content/Monza/VenueNanite.manifest exists"), IFileManager::Get().FileExists(*ManifestPath));

        // Barrier tags & physical materials
        if (auto* Structures = Track->GetTrackStructures())
        {
            TestTrue(TEXT("Monza TrackStructures tagged TourConcreteBarrier"),
                     TourTrackCollision::IsConcreteBarrier(Structures));
            TestTrue(TEXT("Monza TrackStructures tagged TourBarrier"),
                     TourTrackCollision::IsSolidBarrier(Structures));
        }
        if (auto* TyreWalls = Track->GetTyreBarriers())
        {
            TestTrue(TEXT("Monza TyreBarriers tagged TourTyreBarrier"),
                     TourTrackCollision::IsTyreBarrier(TyreWalls));
        }
        TestNotNull(TEXT("Monza ConcreteWallPhysMat created"), Track->GetConcreteWallPhysMat());
        TestNotNull(TEXT("Monza TyreBarrierPhysMat created"), Track->GetTyreBarrierPhysMat());

        // FTourTiles MultiDeckCells == 0 (strictly non-crossover!)
        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);
        TSharedPtr<const FTourTiles> Tiles = TourContactSim::GetOrBuildTrackTiles(Track, Route);
        if (TestTrue(TEXT("Monza FTourTiles built from live ATourTrack"), Tiles.IsValid()))
        {
            const int32 MultiDeckCells = TourContactSim::GetTilesMultiDeckCellCountForTest(*Tiles);
            TestEqual(TEXT("Monza FTourTiles MultiDeckCells == 0"), MultiDeckCells, 0);
        }

        // Knockable brake boards (16 boards, MaxDrawDistanceCm == 85000) & bollards
        int32 BrakeBoardCount = 0;
        int32 BollardCount = 0;
        for (const TObjectPtr<UPrimitiveComponent>& Prop : Track->GetKnockableProps())
        {
            if (!Prop) continue;
            TestTrue(TEXT("Knockable prop tagged TourKnockableProp"), TourTrackCollision::IsKnockableProp(Prop));
            const FString PropName = Prop->GetName();
            if (PropName.Contains(TEXT("MonzaBrake")))
            {
                ++BrakeBoardCount;
                TArray<USceneComponent*> Kids;
                Prop->GetChildrenComponents(false, Kids);
                for (USceneComponent* Kid : Kids)
                {
                    if (auto* SMC = Cast<UStaticMeshComponent>(Kid))
                    {
                        TestTrue(FString::Printf(TEXT("Brake board %s MaxDrawDistanceCm >= 85000 (got %.0f)"),
                                 *PropName, SMC->LDMaxDrawDistance),
                                 SMC->LDMaxDrawDistance >= 84999.0f);
                    }
                }
            }
            else if (PropName.Contains(TEXT("MonzaBollard")))
            {
                ++BollardCount;
            }
        }
        TestEqual(TEXT("Monza spawns 16 knockable FIA brake boards"), BrakeBoardCount, 16);
        TestTrue(FString::Printf(TEXT("Monza spawns T1 escape-road knockable bollards (%d)"), BollardCount),
                 BollardCount >= 6);

        // Lombardy broadleaf parkland & reflection proxy ISM budget audit
        TArray<UInstancedStaticMeshComponent*> ISMs;
        Track->GetComponents(ISMs);
        int32 TotalTrees = 0;
        int32 CloseShadowTrees = 0;
        int32 TotalGrass = 0;
        int32 ReflProxies = 0;
        bool bHasSolidOvalBridge = false;
        for (const UInstancedStaticMeshComponent* ISM : ISMs)
        {
            if (!ISM || !ISM->GetStaticMesh()) continue;
            const FString MeshName = ISM->GetStaticMesh()->GetName();
            const int32 Count = ISM->GetInstanceCount();
            if (MeshName == TEXT("SM_MonzaOvalBridge"))
            {
                bHasSolidOvalBridge = (Count >= 1);
                TestEqual(TEXT("SM_MonzaOvalBridge NoCollision"), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestTrue(TEXT("SM_MonzaOvalBridge bVisibleInRayTracing"), ISM->bVisibleInRayTracing);
                TestTrue(TEXT("SM_MonzaOvalBridge bAffectDistanceFieldLighting"), ISM->bAffectDistanceFieldLighting);
            }
            else if (MeshName == TEXT("SM_MonzaCanopyReflProxy"))
            {
                ReflProxies += Count;
                TestTrue(TEXT("SM_MonzaCanopyReflProxy bVisibleInRayTracing"), ISM->bVisibleInRayTracing);
            }
            else if (MeshName.Contains(TEXT("Oak")) || MeshName.Contains(TEXT("Beech")) || MeshName.Contains(TEXT("Birch")) || MeshName.Contains(TEXT("Poplar")))
            {
                TotalTrees += Count;
                if (ISM->CastShadow) CloseShadowTrees += Count;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                TestFalse(FString::Printf(TEXT("%s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
            }
            else if (MeshName.Contains(TEXT("Sapling")))
            {
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                TestFalse(FString::Printf(TEXT("%s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
                TestFalse(FString::Printf(TEXT("%s zero shadow"), *MeshName), ISM->CastShadow);
            }
            else if (MeshName == TEXT("SM_ArchKit_Skyline_BroadleafTreeWall"))
            {
                TestEqual(TEXT("Monza retired legacy origami SM_ArchKit_Skyline_BroadleafTreeWall"), Count, 0);
            }
            else if (MeshName.Contains(TEXT("Grass")) || MeshName.Contains(TEXT("Tussock")) || MeshName.Contains(TEXT("Clover")))
            {
                TotalGrass += Count;
                TestEqual(FString::Printf(TEXT("%s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
            }
            else if (MeshName == TEXT("SM_ArchKit_Skyline_FarTreeWall"))
            {
                TestTrue(TEXT("Monza SkylineFarTreeWall StartCullCm configured (>0)"),
                         ISM->InstanceStartCullDistance > 0);
                TestTrue(TEXT("Monza SkylineFarTreeWall EndCullCm configured (>StartCullCm and <=190000)"),
                         ISM->InstanceEndCullDistance > ISM->InstanceStartCullDistance && ISM->InstanceEndCullDistance <= 190000);
                TestFalse(TEXT("Monza SkylineFarTreeWall zero shadow"), ISM->CastShadow);
                TestFalse(TEXT("Monza SkylineFarTreeWall zero WPO"), ISM->bEvaluateWorldPositionOffset);
            }
        }
        AddInfo(FString::Printf(TEXT("Monza ISM counts: TotalTrees=%d CloseShadow=%d Grass=%d ReflProxies=%d"),
            TotalTrees, CloseShadowTrees, TotalGrass, ReflProxies));
        TestTrue(TEXT("Closed solid Nanite SM_MonzaOvalBridge spawned"), bHasSolidOvalBridge);
        TestTrue(FString::Printf(TEXT("Monza TotalTrees in (0..7200] (got %d)"), TotalTrees), TotalTrees > 0 && TotalTrees <= 7200);
        TestTrue(FString::Printf(TEXT("Monza CloseShadowTrees <= 2200 (got %d)"), CloseShadowTrees), CloseShadowTrees <= 2200);
        TestTrue(FString::Printf(TEXT("Monza TotalGrass <= 50000 (got %d)"), TotalGrass), TotalGrass <= 50000);
        TestTrue(FString::Printf(TEXT("Monza CanopyReflProxies in (0..60] (got %d)"), ReflProxies), ReflProxies > 0 && ReflProxies <= 60);

        // Item 669: Automated horizontal OBB footprint clearance regression test across all Monza foliage & skyline ISMs.
        {
            const FFoliageClearanceAuditResult FoliageAudit = AuditTrackFoliageClearance(*Track, *Survey, 0.0);
            AddInfo(FString::Printf(
                TEXT("Monza foliage/skyline OBB clearance audit: comps=%d instances=%d worstClear=%.2f m (%s) violations=%d"),
                FoliageAudit.ComponentsChecked, FoliageAudit.InstancesChecked,
                FoliageAudit.WorstClearanceCm * 0.01, *FoliageAudit.WorstMeshName, FoliageAudit.ViolationCount));
            TestTrue(TEXT("Monza foliage clearance audit inspected >= 5 ISM components"), FoliageAudit.ComponentsChecked >= 5);
            TestTrue(TEXT("Monza foliage clearance audit inspected >= 500 instances"), FoliageAudit.InstancesChecked >= 500);
            TestEqual(FString::Printf(TEXT("Monza ZERO foliage/skyline OBB intrusions inside Survey.Wall (first: %s#%d @ s=%.1fm clear=%.2fm)"),
                *FoliageAudit.FirstViolation.MeshName, FoliageAudit.FirstViolation.InstanceIndex,
                FoliageAudit.FirstViolation.NearestStationM, FoliageAudit.FirstViolation.MinClearanceCm * 0.01),
                FoliageAudit.ViolationCount, 0);
        }

        // Full-lap Vehicle Box Sweep (IntrusionHits == 0)
        {
            int32 IntrusionHits = 0;
            const FCollisionShape CarBox = FCollisionShape::MakeBox(FVector(240.0f, 98.0f, 55.0f));
            FCollisionObjectQueryParams ObjParams;
            ObjParams.AddObjectTypesToQuery(ECC_WorldStatic);
            ObjParams.AddObjectTypesToQuery(ECC_WorldDynamic);

            for (int32 I = 0; I < N; I += 3)
            {
                const FVector Fwd = Survey->Along2D(I);
                const FQuat Rot = Fwd.Rotation().Quaternion();
                const FVector Center = MonzaRoadOffsetSurface(*Survey, I, 0.0, 95.0);
                TArray<FOverlapResult> Overlaps;
                if (World->OverlapMultiByObjectType(Overlaps, Center, Rot, ObjParams, CarBox))
                {
                    for (const FOverlapResult& Ov : Overlaps)
                    {
                        const UPrimitiveComponent* Comp = Ov.Component.Get();
                        if (Comp && TourTrackCollision::IsSolidBarrier(Comp))
                        {
                            ++IntrusionHits;
                            break;
                        }
                    }
                }
            }
            TestEqual(TEXT("Monza full-lap vehicle box sweep IntrusionHits == 0"), IntrusionHits, 0);
        }

        // Warm disk cache round-trip latency gate (< 500 ms!)
        {
            const FString FallbackRel = TEXT("Monza/TerrainFallback.bin");
            const uint64 GeoHash = TourTrackCache::ComputeCircuitGeometryBuilderHash(
                ETourCircuitId::MonzaGP, *Survey, FallbackRel);
            const uint64 MaskHash = TourTrackCache::ComputeCircuitGroundMaskHash(
                ETourCircuitId::MonzaGP, *Survey, FallbackRel);
            TourTrackCache::FCachedCircuitGeometryBundle LoadedGeo;
            TourTrackCache::FCachedGroundMaskBundle LoadedMask;
            // Wait up to 3 s for the async background cache write triggered by BuildMonzaWorld to flush to disk.
            bool bReady = false;
            for (int32 Try = 0; Try < 60 && !bReady; ++Try)
            {
                TourTrackCache::FCachedCircuitGeometryBundle ProbeGeo;
                if (TourTrackCache::LoadCircuitGeometryBundle(ETourCircuitId::MonzaGP, GeoHash, ProbeGeo))
                {
                    bReady = true;
                    break;
                }
                FPlatformProcess::Sleep(0.05f);
            }
            const double T0 = FPlatformTime::Seconds();
            const bool bGeoLoaded = TourTrackCache::LoadCircuitGeometryBundle(ETourCircuitId::MonzaGP, GeoHash, LoadedGeo);
            const bool bMaskLoaded = TourTrackCache::LoadGroundMaskBundle(ETourCircuitId::MonzaGP, MaskHash, LoadedMask);
            const double LoadMs = (FPlatformTime::Seconds() - T0) * 1000.0;
            AddInfo(FString::Printf(TEXT("Monza warm disk cache load: geo=%d mask=%d elapsed=%.1f ms"),
                int32(bGeoLoaded), int32(bMaskLoaded), LoadMs));
            TestTrue(TEXT("Monza warm disk geometry & groundmask caches load cleanly"), bGeoLoaded && bMaskLoaded);
            TestTrue(FString::Printf(TEXT("Monza warm disk cache < 500 ms (got %.1f ms)"), LoadMs), LoadMs < 500.0);
        }
    }

    return !HasAnyErrors();
}

// ===========================================================================
// 2. Monza 3D Tricolore Kerb & Sausage Physics Ride Audit:
//    Rettifilo (65 kph), Roggia (85 kph), Ascari (175 kph) ->
//    Peak <= 4.95 cm, LostContacts == 0, MaxChassisRelZCm < 72 cm!
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMonzaKerbPhysicsTest, "UnrealTour.Track.MonzaKerbPhysics",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMonzaKerbPhysicsTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    FScopedMonzaWorld Env;
    if (!TestNotNull(TEXT("Monza kerb physics world created"), Env.World) ||
        !TestNotNull(TEXT("Monza ATourTrack spawned"), Env.Track))
        return false;

    ATourTrack* Track = Env.Track;
    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::MonzaGP);

    // Measure physical 3D kerb & sausage peak heights (<= 4.95 cm, N.Z >= 0.94)
    struct FMonzaKerbProbe { const TCHAR* Label; double StationM; int32 Side; bool bCheckSausage; };
    const FMonzaKerbProbe Probes[] = {
        {TEXT("Rettifilo T1 inner"), 505.0, +1, true },
        {TEXT("Roggia T4 inner"),   1720.0, -1, true },
        {TEXT("Ascari T8 inner"),   3510.0, -1, false},
    };
    for (const FMonzaKerbProbe& P : Probes)
    {
        const int32 Row = Survey->SampleIndex(P.StationM * 100.0);
        const double W = Survey->Width(Row);
        double MaxKerbRelZ = -1e9, MinNormZ = 1.0;
        for (double LatOff = 10.0; LatOff <= 104.0; LatOff += 12.0)
        {
            const double Lat = double(P.Side) * (W + LatOff);
            const FVector ProbePt = MonzaRoadOffsetSurface(*Survey, Row, Lat, 50.0);
            const double BaseZ = MonzaRoadSurfaceZCm(*Survey, Row, Lat);
            FHitResult Hit;
            if (Track->TraceGround(Hit, ProbePt, 65.0))
            {
                MaxKerbRelZ = FMath::Max(MaxKerbRelZ, Hit.ImpactPoint.Z - BaseZ);
                MinNormZ = FMath::Min(MinNormZ, Hit.ImpactNormal.Z);
            }
        }
        TestTrue(FString::Printf(TEXT("%s kerb height in [3.2..4.95] cm (got %.2f cm)"), P.Label, MaxKerbRelZ),
                 MaxKerbRelZ >= 3.2 && MaxKerbRelZ <= 4.95);
        TestTrue(FString::Printf(TEXT("%s kerb normal N.Z >= 0.94 (got %.3f)"), P.Label, MinNormZ),
                 MinNormZ >= 0.94);

        if (P.bCheckSausage)
        {
            // Sausage kerb must sit >= 140 cm outside white line and peak <= 4.95 cm
            const double SausageLat = double(P.Side) * (W + 170.0);
            const FVector ProbePt = MonzaRoadOffsetSurface(*Survey, Row, SausageLat, 50.0);
            const double BaseZ = MonzaRoadSurfaceZCm(*Survey, Row, SausageLat);
            FHitResult Hit;
            if (TestTrue(FString::Printf(TEXT("%s sausage trace hits"), P.Label), Track->TraceGround(Hit, ProbePt, 65.0)))
            {
                const double RelZ = Hit.ImpactPoint.Z - BaseZ;
                TestTrue(FString::Printf(TEXT("%s sausage peak <= 4.95 cm (got %.2f cm)"), P.Label, RelZ),
                         RelZ >= 2.0 && RelZ <= 4.95);
                TestTrue(FString::Printf(TEXT("%s sausage N.Z >= 0.94 (got %.3f)"), P.Label, Hit.ImpactNormal.Z),
                         Hit.ImpactNormal.Z >= 0.94);
            }
        }
    }

    // 3D Kerb Physics Ride via TourContact::SolveClassifiedFootprint
    TourContactGeometry::FTriangleField Field;
    BuildMonzaTriangleFieldFromTrack(Track, Field);
    TestTrue(TEXT("Monza collision triangle field populated"), Field.Faces.Num() > 150000);

    TourDrive::FRoute Route;
    Route.InitFromSurvey(Survey);

    auto RunMonzaKerbRide = [&](const TCHAR* Label, double StationM, int32 Side, double SpeedKph)
    {
        const int32 Row = Survey->SampleIndex(StationM * 100.0);
        const double W = Survey->Width(Row);
        const FVector Along = Survey->Along2D(Row);
        const double SpeedMps = SpeedKph / 3.6;

        // Place car so inner wheels legally ride the Tricolore kerb inside the white-line envelope
        const double CarLatCm = double(Side) * (W - 44.0);
        const FVector StartCm = MonzaRoadOffsetSurface(*Survey, Row, CarLatCm, 50.0);
        FHitResult StartHit;
        const FVector RoadN = (Track->TraceGround(StartHit, StartCm, 65.0) && StartHit.ImpactNormal.Z > 0.9)
            ? StartHit.ImpactNormal.GetSafeNormal() : FVector::UpVector;
        const FVector Fwd = (Along - RoadN * (Along | RoadN)).GetSafeNormal();
        const FQuat StartQuat = FRotationMatrix::MakeFromXZ(Fwd, RoadN).ToQuat();

        TourUltra::FVehicleState VS;
        VS.ApplyProfile(TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3)));
        const double MassKg = VS.Profile.MassKg;

        TourContact::FBody Body;
        Body.X = StartCm * 0.01;
        Body.V = Fwd * SpeedMps;
        Body.W = FVector::ZeroVector;
        Body.R = StartQuat;
        Body.Moment = FVector(MassKg * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
                              MassKg * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
                              MassKg * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        Body.Gravity = -9.81;
        Body.MassKg = MassKg;
        TourUltra::FBattery Battery;
        TourContact::FControls Controls;
        Controls.Pedal = 0.22;

        auto QueryFP = [&](const FVector& CenterM, const FVector& LongAxis, const FVector& LatAxis,
                           double HalfLengthM, double HalfWidthM, TourContactGeometry::FFootprint& Out)
        {
            Out = TourContactGeometry::FFootprint();
            Out.Center = CenterM; Out.LongAxis = LongAxis; Out.LatAxis = LatAxis;
            Out.HalfLengthM = HalfLengthM; Out.HalfWidthM = HalfWidthM;
            const FVector Ccm = CenterM * 100.0;
            const auto Patch = Route.Project(FVector2D(Ccm), Row);
            const double HalfW = Route.HalfWidthAtEdge(Patch.Edge);
            Out.CenterBeyond = Patch.Distance - HalfW;
            bool bHit = false;
            const double DefaultM = Route.ElevationAt(Patch.Along) * 0.01;
            Out.CenterHeightM = Field.SamplePointM(CenterM, DefaultM, bHit, true);
            Out.CenterSurfaceKind = Out.CenterBeyond <= 1e-6 ? 0 : 2;
            TourContactGeometry::FTriangleField::FRectResult RR;
            Field.QueryRectangle(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, DefaultM, true, RR);
            Out.bOverlapHit = RR.bSweptHit;
            Out.bFieldCoverage = true;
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

        double MaxChassisRelZCm = 0.0;
        double PeakRollDeg = 0.0;
        int32 LostContacts = 0;
        bool bFinite = true;

        constexpr double OuterDt = 1.0 / 120.0;
        constexpr int32 OuterFrames = 48;
        for (int32 F = 0; F < OuterFrames; ++F)
        {
            TourContact::FResult Res;
            TourContact::SolveClassifiedFootprint(
                Body, Controls, Battery, OuterDt, 8,
                [&](FVector P, double& Beyond)
                {
                    const auto Patch = Route.Project(FVector2D(P.X * 100.0, P.Y * 100.0), Row);
                    Beyond = Patch.Distance - Route.HalfWidthAtEdge(Patch.Edge);
                    bool bHit = false;
                    return Field.SamplePointM(P, Route.ElevationAt(Patch.Along) * 0.01, bHit, true);
                },
                [&](int32, double, const TourContact::FBody&, const TourContact::FPoint* Pts, const TourContact::FResult&)
                {
                    for (int32 I = 0; I < 4; ++I)
                    {
                        if (!Pts[I].Supported) ++LostContacts;
                    }
                },
                Res, &VS,
                [&](const TourContact::FPoint&) { return 0; },
                QueryFP);

            Body.Advance(Res.Force, Res.Torque, OuterDt);
            if (!Body.X.ContainsNaN() && !Body.V.ContainsNaN() && !Body.W.ContainsNaN())
            {
                const FRotator Rot = Body.R.Rotator();
                PeakRollDeg = FMath::Max(PeakRollDeg, FMath::Abs(double(Rot.Roll)));
                const auto Patch = Route.Project(FVector2D(Body.X.X * 100.0, Body.X.Y * 100.0), Row);
                const double LocalRoadZ = Route.ElevationAt(Patch.Along);
                MaxChassisRelZCm = FMath::Max(MaxChassisRelZCm, Body.X.Z * 100.0 - LocalRoadZ);
            }
            else
            {
                bFinite = false;
                break;
            }
        }

        AddInfo(FString::Printf(TEXT("Monza KerbRide %s @%.0f kph: maxChassisRelZ=%.1f cm peakRoll=%.2f deg lostContacts=%d"),
            Label, SpeedKph, MaxChassisRelZCm, PeakRollDeg, LostContacts));
        TestTrue(FString::Printf(TEXT("%s kerb ride finite"), Label), bFinite);
        TestEqual(FString::Printf(TEXT("%s LostContacts == 0"), Label), LostContacts, 0);
        TestTrue(FString::Printf(TEXT("%s MaxChassisRelZCm < 72 cm (got %.1f cm)"), Label, MaxChassisRelZCm),
                 MaxChassisRelZCm < 72.0);
        TestTrue(FString::Printf(TEXT("%s PeakRollDeg < 8 deg (got %.2f deg)"), Label, PeakRollDeg),
                 PeakRollDeg < 8.0);
    };

    RunMonzaKerbRide(TEXT("GT3-Rettifilo"), 500.0, +1,  65.0);
    RunMonzaKerbRide(TEXT("GT3-Roggia"),   1715.0, -1,  85.0);
    RunMonzaKerbRide(TEXT("GT3-Ascari"),   3505.0, -1, 175.0);

    return !HasAnyErrors();
}

// ===========================================================================
// 3. FIA T1-T2 Rettifilo Blatant Chicane Cut vs Slow-Yield Bollard Slalom:
//    - Straight-lining Rettifilo at unbraked speed saves >= 18 m -> +5.0 s!
//    - Slow-yield escape road slalom draws 0.0 s penalty!
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourMonzaRettifiloShortcutTest, "UnrealTour.Track.MonzaRettifiloShortcut",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourMonzaRettifiloShortcutTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourRaceRules;

    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::MonzaGP);
    TourDrive::FRoute Route;
    Route.InitFromSurvey(Survey);

    constexpr double EntryM = 472.0;
    constexpr double ExitM  = 590.0;
    const FVector EntryPt = Survey->At(Survey->SampleIndex(EntryM * 100.0));
    const FVector ExitPt  = Survey->At(Survey->SampleIndex(ExitM * 100.0));

    const double TrackArcM = ExitM - EntryM;
    const double StraightChordM = FVector::Dist2D(EntryPt, ExitPt) * 0.01;
    const double GeometricSavingsM = TrackArcM - StraightChordM;
    AddInfo(FString::Printf(TEXT("Monza Rettifilo T1-T2 shortcut geometry: arc=%.2f m chord=%.2f m savings=%.2f m"),
        TrackArcM, StraightChordM, GeometricSavingsM));
    TestTrue(FString::Printf(TEXT("Straight-lining Rettifilo saves >= 18.0 m (got %.2f m)"), GeometricSavingsM),
             GeometricSavingsM >= SevereCutChordM);

    auto SimulatePath = [&](const TArray<FVector2D>& Waypoints, double EntrySpeedMps, double ExitSpeedMps,
                            double TrackPreviewSpeedMps, double& OutReportedSavingsM) -> FTrackLimitSteward
    {
        FTrackLimitSteward Steward;
        Steward.Reset(EStewardRuleSet::RaceFiaA1);
        OutReportedSavingsM = 0.0;

        double TotalPathM = 0.0;
        TArray<double> CumM;
        CumM.Add(0.0);
        for (int32 W = 1; W < Waypoints.Num(); ++W)
        {
            TotalPathM += FVector2D::Distance(Waypoints[W - 1], Waypoints[W]) * 0.01;
            CumM.Add(TotalPathM);
        }
        auto SamplePath = [&](double DistM) -> FVector2D
        {
            if (DistM <= 0.0) return Waypoints[0];
            if (DistM >= TotalPathM)
            {
                const FVector2D RejoinT = FVector2D(Survey->Along2D(Survey->SampleIndex(ExitM * 100.0)));
                return Waypoints.Last() + RejoinT * ((DistM - TotalPathM) * 100.0);
            }
            for (int32 W = 1; W < Waypoints.Num(); ++W)
            {
                if (DistM <= CumM[W])
                {
                    const double Seg = FMath::Max(1e-6, CumM[W] - CumM[W - 1]);
                    const double Alpha = (DistM - CumM[W - 1]) / Seg;
                    return FMath::Lerp(Waypoints[W - 1], Waypoints[W], Alpha);
                }
            }
            return Waypoints.Last();
        };

        constexpr double Dt = 1.0 / 60.0;
        int32 LastEdge = Route.SampleIndex(EntryM * 100.0);
        FVector2D PrevPos = Waypoints[0];
        double TraveledM = 0.0;
        double ElapsedS = 10.0;
        double OffTrackTimeS = 0.0;
        bool bHasLeftTrack = false;
        int32 PostRejoinTicks = 0;

        for (int32 Step = 1; Step <= 1200 && PostRejoinTicks < 45; ++Step)
        {
            ElapsedS += Dt;
            const double Frac = FMath::Clamp(TraveledM / FMath::Max(1.0, TotalPathM), 0.0, 1.0);
            const double BrakeRamp = bHasLeftTrack ? FMath::Clamp(OffTrackTimeS / 0.35, 0.0, 1.0) : 0.0;
            const double CurSpeedMps = FMath::Lerp(EntrySpeedMps, ExitSpeedMps, BrakeRamp);
            TraveledM += CurSpeedMps * Dt;
            if (TraveledM > TotalPathM) ++PostRejoinTicks;

            const FVector2D CurPos = SamplePath(TraveledM);
            const double Step2DM = FVector2D::Distance(PrevPos, CurPos) * 0.01;
            PrevPos = CurPos;

            const double ApproxZ = FMath::Lerp(EntryPt.Z, ExitPt.Z, Frac);
            const TourDrive::FProjection Proj = Route.Project3D(FVector(CurPos.X, CurPos.Y, ApproxZ), LastEdge);
            LastEdge = Proj.Edge;

            const double HalfW = Route.HalfWidthAtEdge(Proj.Edge);
            const FVector2D Right2D(-Proj.Tangent.Y, Proj.Tangent.X);
            const double SignedLatM = ((CurPos - Proj.Point) | Right2D) * 0.01;
            const bool bOutside = (Proj.Distance > (HalfW + TourDrive::FTrackLimits::TireTreadHalfCm));
            if (bOutside)
            {
                bHasLeftTrack = true;
                OffTrackTimeS += Dt;
            }

            const FVector2D PrevT = FVector2D(Survey->Along2D(Proj.Edge - 4));
            const FVector2D NextT = FVector2D(Survey->Along2D(Proj.Edge + 4));
            const double Cross = PrevT.X * NextT.Y - PrevT.Y * NextT.X;
            const double SignedCurvInvM = Cross / (8.0 * Survey->SpacingCm * 0.01);

            FStewardTickInput In;
            In.Dt = Dt;
            In.RaceElapsedS = ElapsedS;
            In.TrackLengthM = Survey->LengthCm * 0.01;
            In.StationM = Proj.Along * 0.01;
            In.LateralOffsetM = SignedLatM;
            In.SpeedMps = CurSpeedMps;
            In.TrackPreviewSpeedMps = TrackPreviewSpeedMps;
            In.SignedCurvatureInvM = SignedCurvInvM;
            In.DrivenStep2DM = Step2DM;
            In.MinWheelExcessM = bOutside ? FMath::Max(0.2, (Proj.Distance - HalfW) * 0.01) : -1.0;
            In.WheelsOutsideCount = bOutside ? 4 : 0;
            In.PeakGravelFraction = 0.0;
            In.bFourWheelsOut = bOutside;
            In.bActive = true;

            const FStewardEvent Ev = Steward.Tick(In);
            if (Ev.Verdict == EStewardVerdict::SevereCutPenalty5s)
            {
                OutReportedSavingsM = Ev.ChordSavingsM;
            }
        }
        return Steward;
    };

    const FVector2D P0(EntryPt.X, EntryPt.Y);
    const FVector2D P1(ExitPt.X, ExitPt.Y);

    // Case A: Blatant unbraked straight-line chicane cut (~216 km/h = 60 m/s) -> immediate +5.0 s penalty!
    double FastSavingsM = 0.0;
    const FTrackLimitSteward FastSteward = SimulatePath({P0, P1}, 60.0, 58.0, 22.0, FastSavingsM);
    TestTrue(FString::Printf(TEXT("Rettifilo blatant cut reported savings >= 18 m (got %.2f m)"), FastSavingsM),
             FastSavingsM >= SevereCutChordM);
    TestEqual(TEXT("Rettifilo blatant cut assesses immediate +5.0 s penalty"),
              FastSteward.GetLedger().TotalPenaltyS, 5.0, 1e-6);
    TestEqual(TEXT("Rettifilo blatant cut increments SevereCutCount to 1"),
              FastSteward.GetLedger().SevereCutCount, 1);

    // Case B: Slow-yield T1 escape-road bollard slalom (overshoots left of T1 into escape apron, yields to 10 m/s) -> 0.0 s!
    const int32 T1Row = Survey->SampleIndex(508.0 * 100.0);
    const FVector T1EscapeWp3 = MonzaRoadOffsetSurface(*Survey, T1Row, -1800.0, 0.0);
    const FVector2D T1EscapeWp(T1EscapeWp3.X, T1EscapeWp3.Y);
    double SlowSavingsM = 0.0;
    const FTrackLimitSteward SlowSteward = SimulatePath({P0, T1EscapeWp, P1}, 34.0, 10.0, 24.0, SlowSavingsM);
    TestEqual(TEXT("Rettifilo slow-yield escape road draws 0.0 s penalty"),
              SlowSteward.GetLedger().TotalPenaltyS, 0.0, 1e-6);
    TestEqual(TEXT("Rettifilo slow-yield escape road does not trigger SevereCut"),
              SlowSteward.GetLedger().SevereCutCount, 0);

    return !HasAnyErrors();
}
#endif
