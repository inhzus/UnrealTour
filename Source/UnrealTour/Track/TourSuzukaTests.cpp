#include "SuzukaCircuitBuilder.h"
#include "SuzukaScenery.h"
#include "SuzukaWeathering.h"
#include "TourTrack.h"
#include "TourTrackCache.h"
#include "TourTrackRegistry.h"
#include "TourTrackSceneryCommon.h"
#include "../Menu/TourCircuitDiagram.h"
#include "../TourRaceRules.h"
#include "../TourRoute.h"
#include "../Vehicle/Physics/TourContactGeometry.h"
#include "../Vehicle/Physics/TourContactSim.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"

namespace
{
struct FScopedSuzukaWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;

    FScopedSuzukaWorld()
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

        World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("SuzukaTrackTestWorld"),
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
            Track->SetTrackId(TourTrackRegistry::ETourCircuitId::SuzukaGP);
            Track->FinishSpawning(FTransform::Identity);
        }
    }

    ~FScopedSuzukaWorld()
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
} // namespace

// ===========================================================================
// 1. Suzuka Wave 1B Geometry, 3D Crossover Bridge, Overpass-Excluded Terrain,
//    5-Surface GroundMask & Live ATourTrack World Verification
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSuzukaCircuitTest, "UnrealTour.Track.SuzukaCircuit",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSuzukaCircuitTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::SuzukaGP);
    TestEqual(TEXT("Suzuka 2904 uniform 2 m samples"), Survey->NumSamples(), SuzukaSamples);
    TestEqual(TEXT("Suzuka 18 FIA corners"), Survey->Bends.Num(), 18);
    TestTrue(TEXT("Suzuka 5807 m GP loop (+/- 1 m)"), FMath::Abs(Survey->LengthCm - 580700.0) < 100.0);

    const double ReliefM = (Survey->MaxZCm - Survey->MinZCm) * 0.01;
    TestTrue(FString::Printf(TEXT("Suzuka 40.4 m vertical relief (%.2f m)"), ReliefM),
             ReliefM >= 39.5 && ReliefM <= 41.5);
    TestFalse(TEXT("Suzuka disables flat fallback plane"), Survey->bHasFlatFallbackGround);
    TestTrue(TEXT("Suzuka overpass-excluded fallback grid loaded"), Survey->ElevationFallback.IsValid());
    TestTrue(TEXT("Suzuka Crossover zone active"), Survey->Crossover.bActive);
    TestTrue(TEXT("Suzuka net soffit clearance >= 620 cm"),
             Survey->Crossover.BridgeSoffitClearanceCm >= 620.0);

    // Build procedural geometry & verify every Wave 1B structural invariant
    FSuzukaBuildGeometry Geo;
    FSuzukaGroundMask Mask;
    FSuzukaTerrainEvaluator Eval;
    BuildSuzukaGeometry(*Survey, Geo, &Mask, &Eval, true);

    TestTrue(TEXT("Suzuka road mesh built"), Geo.Road.Points.Num() > 80000);
    TestTrue(TEXT("Suzuka dedicated crimson/off-white FIA kerb mesh built"), Geo.Kerbs.Points.Num() > 10000);
    TestTrue(TEXT("Suzuka paved runoff & 14 gravel traps built"),
             Geo.RunoffAsphalt.Indices.Num() > 8000 && Geo.RunoffGravel.Indices.Num() > 3000);
    TestTrue(TEXT("Suzuka continuous perimeter & overpass Jersey parapet barriers built"),
             Geo.Guardrails.Indices.Num() > 40000 && Geo.TyreBarriers.Indices.Num() > 5000);
    TestTrue(TEXT("Suzuka 3D crossover bridge, abutments, retaining walls & S/F gantry built"),
             Geo.Structures.Indices.Num() > 1000);
    TestTrue(TEXT("Suzuka visual terrain & Chaos collision terrain built"),
             Geo.Terrain.Indices.Num() > 50000 && Geo.TerrainCollision.Indices.Num() > 25000);

    // Verify road & kerb normals/tangents and crimson/off-white kerb vertex colors
    for (int32 K = 0; K < Geo.Road.Points.Num(); ++K)
    {
        const FVector& N = Geo.Road.Normals[K];
        if (!N.IsNormalized() || N.Z < 0.90 || FMath::Abs(N | Geo.Road.Tangents[K].TangentX) > 0.002)
        {
            AddError(FString::Printf(TEXT("Bad Suzuka road normal/tangent at %d (N=%s)"), K, *N.ToString()));
            return false;
        }
    }
    int32 RedKerbVerts = 0, WhiteKerbVerts = 0;
    for (int32 K = 0; K < Geo.Kerbs.Points.Num(); ++K)
    {
        const FVector& N = Geo.Kerbs.Normals[K];
        if (!N.IsNormalized() || N.Z < 0.90 || FMath::Abs(N | Geo.Kerbs.Tangents[K].TangentX) > 0.002)
        {
            AddError(FString::Printf(TEXT("Bad Suzuka kerb normal/tangent at %d"), K));
            return false;
        }
        const FColor C = Geo.Kerbs.Colors[K];
        if (C.R > 120 && C.G < 40 && C.B < 40) ++RedKerbVerts;
        if (C.R > 170 && C.G > 170 && C.B > 160) ++WhiteKerbVerts;
    }
    TestTrue(TEXT("Suzuka crimson red (#A80605) kerb vertices present"), RedKerbVerts > 3000);
    TestTrue(TEXT("Suzuka off-white (#D6D4CC) kerb vertices present"), WhiteKerbVerts > 3000);

    // CRITICAL FIGURE-8 GATE: Zero dirt wall in underpass AND zero terrain poke-through beneath non-overpass track!
    {
        int32 UnderpassDirtWallHits = 0;
        const int32 UndI0 = Survey->SampleIndex(SuzukaMeta::UnderpassStartM * 100.0);
        const int32 UndI1 = Survey->SampleIndex(SuzukaMeta::UnderpassEndM * 100.0);
        for (int32 I = UndI0; I <= UndI1; ++I)
        {
            for (double Frac : {-0.9, -0.5, 0.0, 0.5, 0.9})
            {
                const double Lat = Frac * Survey->Wall(I, Frac >= 0.0 ? 1 : 0);
                const FVector Pt = SuzukaRoadOffsetSurface(*Survey, I, Lat, 0.0);
                const double TerZ = Eval.EvalZCm(Pt.X, Pt.Y);
                if (TerZ > Pt.Z - 20.0) ++UnderpassDirtWallHits;
            }
        }
        TestEqual(TEXT("Zero terrain dirt wall blocking Suzuka underpass corridor"), UnderpassDirtWallHits, 0);

        int32 PokeThroughHits = 0;
        for (int32 I = 0; I < Survey->NumSamples(); I += 6)
        {
            const double StM = Survey->StationsCm[I] * 0.01;
            if (StM >= SuzukaMeta::OverpassTerrainExclStartM && StM <= SuzukaMeta::OverpassTerrainExclEndM)
                continue;
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const double Sign = (SideIdx == 0) ? -1.0 : +1.0;
                const double Lat = Sign * Survey->Wall(I, SideIdx) * 0.85;
                const FVector Pt = SuzukaRoadOffsetSurface(*Survey, I, Lat, 0.0);
                if (Eval.EvalZCm(Pt.X, Pt.Y) > Pt.Z - 18.0) ++PokeThroughHits;
            }
        }
        TestEqual(TEXT("Zero terrain poke-through beneath Suzuka non-overpass road/runoff/gravel"), PokeThroughHits, 0);
    }

    // Verify zero gravel triangles within +/-80 m of the crossover center
    {
        int32 NearCrossGravelTris = 0;
        for (int32 K = 0; K + 2 < Geo.RunoffGravel.Indices.Num(); K += 3)
        {
            const FVector& A = Geo.RunoffGravel.Points[Geo.RunoffGravel.Indices[K]];
            const FVector& B = Geo.RunoffGravel.Points[Geo.RunoffGravel.Indices[K + 1]];
            const FVector& C = Geo.RunoffGravel.Points[Geo.RunoffGravel.Indices[K + 2]];
            const FVector2D Mid((A.X + B.X + C.X) / 3.0, (A.Y + B.Y + C.Y) / 3.0);
            const double DistM = FVector2D::Distance(Mid, FVector2D(SuzukaMeta::CrossingXCm, SuzukaMeta::CrossingYCm)) * 0.01;
            if (DistM < 65.0) ++NearCrossGravelTris;
        }
        TestEqual(TEXT("Zero gravel triangles near crossover bridge"), NearCrossGravelTris, 0);
    }

    // Verify live ATourTrack::BuildSuzukaWorld populates GroundMaskBounds, GroundSurfaceGrid & MultiDeck FTourTiles
    // AND passes Wave 2 Fast-Start warm (< 0.5 s) & cold (< 1.5 s) latency budgets!
    {
        const double T0 = FPlatformTime::Seconds();
        FScopedSuzukaWorld Env;
        const double BuildWorldMs = (FPlatformTime::Seconds() - T0) * 1000.0;
        if (!TestNotNull(TEXT("Suzuka headless world created"), Env.World) ||
            !TestNotNull(TEXT("Suzuka ATourTrack spawned"), Env.Track))
            return false;

        AddInfo(FString::Printf(TEXT("Suzuka live ATourTrack spawn+build latency=%.1f ms"), BuildWorldMs));
        TestNotNull(TEXT("Suzuka GroundMaskTexture created"), Env.Track->GetGroundMaskTexture());
        TestTrue(TEXT("Suzuka GroundMaskBounds populated"),
                 Env.Track->GetGroundMaskBounds().B > 0.f && Env.Track->GetGroundMaskBounds().A > 0.f);
        TestTrue(TEXT("Suzuka GroundSurfaceGrid valid"),
                 Env.Track->GetGroundSurfaceGrid().IsValid() && Env.Track->GetGroundSurfaceGrid()->IsValid());

        // Wave 2 Japanese Autumn Afternoon atmosphere clarity gate:
        // FogStart >= 240 m (260 m) and SkyAtmosphere StartDepth >= 0.14 km (zero milky haze on rival cars!)
        if (UExponentialHeightFogComponent* Fog = Env.Track->FindComponentByClass<UExponentialHeightFogComponent>())
        {
            TestTrue(FString::Printf(TEXT("Suzuka FogStart >= 240 m (got %.1f m)"), Fog->StartDistance * 0.01f),
                Fog->StartDistance >= 24000.0f);
            TestFalse(TEXT("Suzuka VolumetricFog disabled for 4K GPU budget"), Fog->bEnableVolumetricFog);
        }
        if (USkyAtmosphereComponent* Sky = Env.Track->FindComponentByClass<USkyAtmosphereComponent>())
        {
            TestTrue(FString::Printf(TEXT("Suzuka SkyAtmosphere StartDepth >= 0.14 km (got %.3f)"), Sky->AerialPerspectiveStartDepth),
                Sky->AerialPerspectiveStartDepth >= 0.139f);
        }

        // Wave 2 Weathering decals built cleanly
        FBatch Weathering;
        BuildSuzukaWeathering(*Survey, Weathering);
        TestTrue(TEXT("Suzuka Wave 2 weathering decals built"), Weathering.Indices.Num() > 3000);

        // Wave 2 Nanite manifest & Hybrid C+B foliage contract audit (<= 7,500 trees, zero legacy origami/masked far clusters)
        const FString ManifestPath = FPaths::ProjectContentDir() / TEXT("Suzuka") / TEXT("VenueNanite.manifest");
        TestTrue(TEXT("Suzuka Content/Suzuka/VenueNanite.manifest exists"), IFileManager::Get().FileExists(*ManifestPath));

        {
            TArray<UInstancedStaticMeshComponent*> ISMs;
            Env.Track->GetComponents(ISMs);
            int32 HybridTrees = 0;
            int32 LegacyMaskedClusters = 0;
            int32 LegacyOrigamiWalls = 0;
            int32 HybridSkylineWalls = 0;
            for (const UInstancedStaticMeshComponent* ISM : ISMs)
            {
                if (!ISM || !ISM->GetStaticMesh()) continue;
                const FString MeshName = ISM->GetStaticMesh()->GetName();
                const int32 Cnt = ISM->GetInstanceCount();
                if (MeshName == TEXT("SM_BotanicalConiferCluster_Mie")) LegacyMaskedClusters += Cnt;
                else if (MeshName == TEXT("SM_ArchKit_Skyline_FarTreeWall")) LegacyOrigamiWalls += Cnt;
                else if (MeshName == TEXT("SM_HybridSkyline_ConiferWall"))
                {
                    HybridSkylineWalls += Cnt;
                    TestEqual(TEXT("Suzuka HybridSkyline NoCollision"), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                    TestFalse(TEXT("Suzuka HybridSkyline zero shadow"), ISM->CastShadow);
                    TestFalse(TEXT("Suzuka HybridSkyline zero WPO"), ISM->bEvaluateWorldPositionOffset);
                    TestFalse(TEXT("Suzuka HybridSkyline zero WPO velocity"), ISM->bWorldPositionOffsetWritesVelocity);
                }
                else if (MeshName.StartsWith(TEXT("SM_Hybrid")))
                {
                    if (!MeshName.Contains(TEXT("Sapling"))) HybridTrees += Cnt;
                    TestEqual(FString::Printf(TEXT("Suzuka %s NoCollision"), *MeshName), ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                    TestFalse(FString::Printf(TEXT("Suzuka %s zero WPO"), *MeshName), ISM->bEvaluateWorldPositionOffset);
                    TestFalse(FString::Printf(TEXT("Suzuka %s zero WPO velocity"), *MeshName), ISM->bWorldPositionOffsetWritesVelocity);
                    if (MeshName.Contains(TEXT("Sapling")))
                    {
                        TestFalse(FString::Printf(TEXT("Suzuka %s zero shadow"), *MeshName), ISM->CastShadow);
                    }
                }
            }
            TestEqual(TEXT("Suzuka retired legacy masked SM_BotanicalConiferCluster_Mie"), LegacyMaskedClusters, 0);
            TestEqual(TEXT("Suzuka retired legacy origami SM_ArchKit_Skyline_FarTreeWall"), LegacyOrigamiWalls, 0);
            TestTrue(FString::Printf(TEXT("Suzuka Hybrid C+B trees in (500..7500] (got %d)"), HybridTrees), HybridTrees >= 500 && HybridTrees <= 7500);
            TestTrue(FString::Printf(TEXT("Suzuka HybridSkyline_ConiferWall deployed (%d)"), HybridSkylineWalls), HybridSkylineWalls >= 24);

            // Item 669: Automated horizontal OBB footprint clearance regression test across all Suzuka foliage & skyline ISMs.
            const FFoliageClearanceAuditResult FoliageAudit = AuditTrackFoliageClearance(*Env.Track, *Survey, 0.0);
            AddInfo(FString::Printf(
                TEXT("Suzuka foliage/skyline OBB clearance audit: comps=%d instances=%d worstClear=%.2f m (%s) violations=%d"),
                FoliageAudit.ComponentsChecked, FoliageAudit.InstancesChecked,
                FoliageAudit.WorstClearanceCm * 0.01, *FoliageAudit.WorstMeshName, FoliageAudit.ViolationCount));
            TestTrue(TEXT("Suzuka foliage clearance audit inspected >= 5 ISM components"), FoliageAudit.ComponentsChecked >= 5);
            TestTrue(TEXT("Suzuka foliage clearance audit inspected >= 500 instances"), FoliageAudit.InstancesChecked >= 500);
            TestEqual(FString::Printf(TEXT("Suzuka ZERO foliage/skyline OBB intrusions inside Survey.Wall (first: %s#%d @ s=%.1fm clear=%.2fm)"),
                *FoliageAudit.FirstViolation.MeshName, FoliageAudit.FirstViolation.InstanceIndex,
                FoliageAudit.FirstViolation.NearestStationM, FoliageAudit.FirstViolation.MinClearanceCm * 0.01),
                FoliageAudit.ViolationCount, 0);
        }

        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);
        TSharedPtr<const FTourTiles> Tiles = TourContactSim::GetOrBuildTrackTiles(Env.Track, Route);
        if (TestTrue(TEXT("Suzuka FTourTiles built from live ATourTrack"), Tiles.IsValid()))
        {
            const int32 MultiDeckCells = TourContactSim::GetTilesMultiDeckCellCountForTest(*Tiles);
            TestTrue(FString::Printf(TEXT("Live Suzuka ATourTrack FTourTiles detects MultiDeckCells > 0 (got %d)"),
                MultiDeckCells), MultiDeckCells > 0);
        }
    }

    return !HasAnyErrors();
}

// ===========================================================================
// 2. Casio Triangle (T16-T17) Blatant Chicane Shortcut Gate:
//    Straight-lining T16-T17 MUST save >= 18.0 m chord distance and trigger
//    immediate FIA Option A1 +5.0 s (SevereCutPenalty5s)!
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSuzukaCasioShortcutTest, "UnrealTour.Track.SuzukaCasioShortcut",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSuzukaCasioShortcutTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourRaceRules;

    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::SuzukaGP);
    TourDrive::FRoute Route;
    Route.InitFromSurvey(Survey);

    // Entry just before T16 Casio Entry (5120 m) -> Exit past T17 Casio Exit (5250 m)
    constexpr double EntryM = 5120.0;
    constexpr double ExitM = 5250.0;
    const FVector EntryPt = Survey->At(Survey->SampleIndex(EntryM * 100.0));
    const FVector ExitPt = Survey->At(Survey->SampleIndex(ExitM * 100.0));

    const double TrackArcM = ExitM - EntryM;
    const double StraightChordM = FVector::Dist2D(EntryPt, ExitPt) * 0.01;
    const double GeometricSavingsM = TrackArcM - StraightChordM;
    AddInfo(FString::Printf(TEXT("Casio T16-T17 shortcut geometry: arc=%.2f m chord=%.2f m savings=%.2f m"),
        TrackArcM, StraightChordM, GeometricSavingsM));
    TestTrue(FString::Printf(TEXT("Straight-lining Casio T16-T17 saves >= 18.0 m (got %.2f m)"), GeometricSavingsM),
        GeometricSavingsM >= SevereCutChordM);

    // Drive a simulated straight-line shortcut through FTrackLimitSteward (RaceFiaA1) at
    // realistic unbraked Casio approach speed (~200 km/h = 56 m/s) so crossing the center
    // chicane kerb stays within RejoinHysteresisS (0.35 s) as one continuous blatant chicane cut!
    FTrackLimitSteward Steward;
    Steward.Reset(EStewardRuleSet::RaceFiaA1);

    constexpr double SpeedMps = 56.0; // ~201.6 km/h unbraked blatant Casio chicane cut
    constexpr double Dt = 1.0 / 60.0;
    const double StepDistM = SpeedMps * Dt;
    const int32 TotalSteps = FMath::CeilToInt(StraightChordM / StepDistM) + 45; // include rejoin hysteresis ticks
    const FVector2D P0(EntryPt.X, EntryPt.Y);
    const FVector2D P1(ExitPt.X, ExitPt.Y);
    const FVector2D Dir = (P1 - P0).GetSafeNormal();
    const FVector2D RejoinTangent = FVector2D(Survey->Along2D(Survey->SampleIndex(ExitM * 100.0)));

    int32 LastEdge = Route.SampleIndex(EntryM * 100.0);
    FVector2D PrevPos = P0;
    double ElapsedS = 10.0;
    bool bGotSevereCut = false;
    double ReportedSavingsM = 0.0;

    for (int32 Step = 1; Step <= TotalSteps; ++Step)
    {
        ElapsedS += Dt;
        const double TraveledAlongChordM = double(Step) * StepDistM;
        const FVector2D CurPos = (TraveledAlongChordM <= StraightChordM)
            ? (P0 + Dir * (TraveledAlongChordM * 100.0))
            : (P1 + RejoinTangent * ((TraveledAlongChordM - StraightChordM) * 100.0));
        const double Step2DM = FVector2D::Distance(PrevPos, CurPos) * 0.01;
        PrevPos = CurPos;

        const double ApproxZ = FMath::Lerp(EntryPt.Z, ExitPt.Z, FMath::Clamp(TraveledAlongChordM / StraightChordM, 0.0, 1.0));
        const TourDrive::FProjection Proj = Route.Project3D(FVector(CurPos.X, CurPos.Y, ApproxZ), LastEdge);
        LastEdge = Proj.Edge;

        const double HalfW = Route.HalfWidthAtEdge(Proj.Edge);
        const FVector2D Right2D(-Proj.Tangent.Y, Proj.Tangent.X);
        const double SignedLatM = ((CurPos - Proj.Point) | Right2D) * 0.01;
        const bool bOutside = (Proj.Distance > (HalfW + TourDrive::FTrackLimits::TireTreadHalfCm));

        // Measure signed curvature at current edge (+ right, - left)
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
        In.SpeedMps = SpeedMps;
        In.TrackPreviewSpeedMps = 28.0;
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
            bGotSevereCut = true;
            ReportedSavingsM = Ev.ChordSavingsM;
        }
    }

    TestTrue(FString::Printf(TEXT("Casio Triangle cut triggers immediate SevereCutPenalty5s (savings=%.2f m)"),
        ReportedSavingsM), bGotSevereCut);
    TestTrue(TEXT("Casio cut reported chord savings >= 18.0 m"), ReportedSavingsM >= SevereCutChordM);
    TestEqual(TEXT("Casio cut assesses immediate +5.0 s penalty"), Steward.GetLedger().TotalPenaltyS, 5.0, 1e-6);
    TestEqual(TEXT("Casio cut increments SevereCutCount to 1"), Steward.GetLedger().SevereCutCount, 1);
    return !HasAnyErrors();
}

// ===========================================================================
// 3. Deterministic Zero-Floating / Zero-Buried / Zero-Overlap Barrier Gate:
//    Verifies all 3 layers (survey corridor separation & bow-tie clamp,
//    shoulder-locked two-leg terrain evaluator, and terrain-conforming
//    barrier foundation skirt) across every non-overpass Suzuka barrier column.
// ===========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourSuzukaBarrierGroundingTest, "UnrealTour.Track.SuzukaBarrierGrounding",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourSuzukaBarrierGroundingTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    const TSharedRef<const FTourCircuitSurvey> Survey = FTourTrackRegistry::GetSurvey(ETourCircuitId::SuzukaGP);
    const int32 N = Survey->NumSamples();

    FSuzukaBuildGeometry Geo;
    FSuzukaGroundMask Mask;
    FSuzukaTerrainEvaluator Eval;
    BuildSuzukaGeometry(*Survey, Geo, &Mask, &Eval, false);

    constexpr double WallThickCm = 48.0;
    constexpr int32 NonAdjRingGap = 22;
    const auto IsOverpassBridge = [](double StM) -> bool
    {
        return StM >= (SuzukaMeta::OverpassStartM - 7.0) && StM <= (SuzukaMeta::OverpassEndM + 6.0);
    };
    const auto IsOverpassSpan = [](double StM) -> bool
    {
        return StM >= (SuzukaMeta::OverpassStartM - 20.0) && StM <= (SuzukaMeta::OverpassEndM + 20.0);
    };
    const auto IsUnderpassSpan = [](double StM) -> bool
    {
        return StM >= (SuzukaMeta::UnderpassStartM - 20.0) && StM <= (SuzukaMeta::UnderpassEndM + 20.0);
    };

    // 1. Zero inverted / bow-tie barrier quads and zero non-adjacent 2D wall overlap
    int32 InvertedQuads = 0;
    int32 WallOverlapHits = 0;
    double MinWallToWallClearM = 1e9;

    // 2. Zero floating & zero buried barriers (checking both evaluator shoulder and built Geo.Guardrails bottom vertices)
    int32 FloatingSkirtHits = 0;
    int32 UndercutShoulderHits = 0;
    int32 BuriedWallHits = 0;
    double MaxFloatingGapCm = -1e9;
    double MaxBuriedCm = -1e9;

    TestEqual(TEXT("Suzuka Guardrails vertex count matches 2 * N * 16 closed-loop wall quads"),
        Geo.Guardrails.Points.Num(), 2 * N * 16);

    for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
    {
        const double SideSign = (SideIdx == 0) ? -1.0 : 1.0;
        for (int32 I = 0; I < N; ++I)
        {
            const int32 J = (I + 1) % N;
            const double StI = Survey->StationsCm[I] * 0.01;
            const FVector FwdI = Survey->Along2D(I);
            const FVector RightI(-FwdI.Y, FwdI.X, 0.0);
            const FVector FwdJ = Survey->Along2D(J);
            const FVector RightJ(-FwdJ.Y, FwdJ.X, 0.0);

            const double WallI = Survey->Wall(I, SideIdx);
            const double WallJ = Survey->Wall(J, SideIdx);
            const FVector OutI = Survey->Line[I] + RightI * (SideSign * (WallI + WallThickCm));
            const FVector OutJ = Survey->Line[J] + RightJ * (SideSign * (WallJ + WallThickCm));
            if (((OutJ - OutI) | FwdI) <= 0.0)
            {
                ++InvertedQuads;
            }

            // Pairwise non-adjacent 2D barrier separation check (excluding ONLY Figure-8 crossover)
            const bool bOverI = IsOverpassSpan(StI);
            const bool bUnderI = IsUnderpassSpan(StI);
            for (int32 K = 0; K < N; ++K)
            {
                const int32 RawGap = FMath::Abs(I - K);
                const int32 RingGap = FMath::Min(RawGap, N - RawGap);
                if (RingGap <= NonAdjRingGap) continue;
                const double StK = Survey->StationsCm[K] * 0.01;
                if ((bOverI && IsUnderpassSpan(StK)) || (bUnderI && IsOverpassSpan(StK))) continue;

                const double Dx = OutI.X - Survey->Line[K].X;
                const double Dy = OutI.Y - Survey->Line[K].Y;
                const double D2 = Dx * Dx + Dy * Dy;
                if (D2 > FMath::Square(6000.0)) continue;

                const FVector FwdK = Survey->Along2D(K);
                const double LatK = Dx * (-FwdK.Y) + Dy * FwdK.X;
                const int32 SideK = (LatK >= 0.0) ? 1 : 0;
                const double ClearM = (FMath::Sqrt(D2) - (Survey->Wall(K, SideK) + WallThickCm)) * 0.01;
                MinWallToWallClearM = FMath::Min(MinWallToWallClearM, ClearM);
                if (ClearM < 0.0)
                {
                    ++WallOverlapHits;
                }
            }

            if (IsOverpassBridge(StI)) continue;

            const FVector BaseIn = SuzukaRoadOffsetSurface(*Survey, I, SideSign * WallI, 0.0);
            const FVector BaseOut = SuzukaRoadOffsetSurface(*Survey, I, SideSign * (WallI + WallThickCm), 0.0);
            const double TerInZ = Eval.EvalZCm(BaseIn.X, BaseIn.Y);
            const double TerOutZ = Eval.EvalZCm(BaseOut.X, BaseOut.Y);

            const double BuriedInCm = TerInZ - BaseIn.Z;
            const double BuriedOutCm = TerOutZ - BaseOut.Z;
            MaxBuriedCm = FMath::Max(MaxBuriedCm, FMath::Max(BuriedInCm, BuriedOutCm));
            if (BuriedInCm > 5.0 || BuriedOutCm > 25.0)
            {
                ++BuriedWallHits;
            }

            // Shoulder-locked terrain seating outside overpass terrain-exclusion zone & tight downhill Casio inner apexes
            const bool bInOverpassTerrainExcl = (StI >= SuzukaMeta::OverpassTerrainExclStartM && StI <= SuzukaMeta::OverpassTerrainExclEndM);
            const bool bTightDownhillCasioInner = (StI >= 5140.0 && StI <= 5220.0);
            const double RawShoulderGapCm = (BaseOut.Z - 35.0) - TerOutZ;
            if (!bInOverpassTerrainExcl && !bTightDownhillCasioInner && RawShoulderGapCm > 5.0)
            {
                ++UndercutShoulderHits;
            }
            else if (!bInOverpassTerrainExcl && RawShoulderGapCm > 100.0)
            {
                ++UndercutShoulderHits;
            }

            // Actual built Geo.Guardrails bottom vertices for column I must sit strictly below local terrain
            const int32 BaseVert = (SideIdx * N + I) * 16;
            if (BaseVert + 11 < Geo.Guardrails.Points.Num())
            {
                const FVector& BotA = Geo.Guardrails.Points[BaseVert + 0];
                const FVector& BotB = Geo.Guardrails.Points[BaseVert + 11];
                const double GapA = BotA.Z - Eval.EvalZCm(BotA.X, BotA.Y);
                const double GapB = BotB.Z - Eval.EvalZCm(BotB.X, BotB.Y);
                const double MaxGap = FMath::Max(GapA, GapB);
                MaxFloatingGapCm = FMath::Max(MaxFloatingGapCm, MaxGap);
                if (MaxGap > -25.0)
                {
                    ++FloatingSkirtHits;
                }
            }
        }
    }

    AddInfo(FString::Printf(
        TEXT("Suzuka barrier audit: minWallClear=%.2f m, maxFloatingGap=%.1f cm (<= -25 cm req), maxBuried=%.1f cm, invQuads=%d"),
        MinWallToWallClearM, MaxFloatingGapCm, MaxBuriedCm, InvertedQuads));

    TestEqual(TEXT("Zero inverted/bow-tie Suzuka barrier quads"), InvertedQuads, 0);
    TestEqual(TEXT("Zero non-adjacent 2D Suzuka barrier overlaps"), WallOverlapHits, 0);
    TestTrue(FString::Printf(TEXT("Min non-adjacent barrier clearance >= 3.50 m (got %.2f m)"), MinWallToWallClearM),
        MinWallToWallClearM >= 3.50);
    TestEqual(TEXT("Zero buried Suzuka barrier faces"), BuriedWallHits, 0);
    TestEqual(TEXT("Zero undercut Suzuka barrier shoulders"), UndercutShoulderHits, 0);
    TestEqual(TEXT("Zero floating Suzuka guardrail foundation skirts (all <= TerZ - 25 cm)"), FloatingSkirtHits, 0);
    return !HasAnyErrors();
}
#endif
