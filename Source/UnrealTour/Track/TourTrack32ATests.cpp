#include "TourTrackFiaMarkings.h"
#include "CircuitScenery.h"
#include "SpaWeathering.h"
#include "TourCircuitBuilderCommon.h"
#include "TourTrackRegistry.h"
#include "TourTrackSceneryCommon.h"
#include "../Rendering/TourVramBudget.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"

namespace
{
    bool ValidateUpwardMarkingBatch(
        FAutomationTestBase& Test,
        const TCHAR* CircuitLabel,
        const TourCircuit::FBatch& Batch,
        int32 MinExpectedTris)
    {
        const int32 NumTris = Batch.Indices.Num() / 3;
        bool bOk = true;
        bOk &= Test.TestTrue(
            FString::Printf(TEXT("%s: FIA markings triangle count (%d >= %d)"), CircuitLabel, NumTris, MinExpectedTris),
            NumTris >= MinExpectedTris);
        bOk &= Test.TestEqual(
            FString::Printf(TEXT("%s: UV array matches Points"), CircuitLabel),
            Batch.UVs.Num(), Batch.Points.Num());

        int32 BadNormals = 0;
        int32 BadUVs = 0;
        int32 NonFinite = 0;
        for (int32 i = 0; i < Batch.Points.Num(); ++i)
        {
            const FVector& P = Batch.Points[i];
            if (!FMath::IsFinite(P.X) || !FMath::IsFinite(P.Y) || !FMath::IsFinite(P.Z)) ++NonFinite;
            if (Batch.Normals.IsValidIndex(i) && Batch.Normals[i].Z <= 0.5) ++BadNormals;
            if (Batch.UVs.IsValidIndex(i))
            {
                const FVector2D& UV = Batch.UVs[i];
                if (UV.X < -1e-3 || UV.X > 1.001 || UV.Y < -1e-3 || UV.Y > 1.001) ++BadUVs;
            }
        }
        int32 BackFacingTris = 0;
        for (int32 T = 0; T + 2 < Batch.Indices.Num(); T += 3)
        {
            const FVector& A = Batch.Points[Batch.Indices[T]];
            const FVector& B = Batch.Points[Batch.Indices[T + 1]];
            const FVector& C = Batch.Points[Batch.Indices[T + 2]];
            // UE left-handed front-facing upward (+Z) requires ((B - A) ^ (C - A)).Z <= 0.0
            if (((B - A) ^ (C - A)).Z > 1e-2) ++BackFacingTris;
        }
        bOk &= Test.TestEqual(FString::Printf(TEXT("%s: 0 non-finite vertices"), CircuitLabel), NonFinite, 0);
        bOk &= Test.TestEqual(FString::Printf(TEXT("%s: 0 downward normals"), CircuitLabel), BadNormals, 0);
        bOk &= Test.TestEqual(FString::Printf(TEXT("%s: 0 back-facing upward triangles"), CircuitLabel), BackFacingTris, 0);
        bOk &= Test.TestEqual(FString::Printf(TEXT("%s: 0 out-of-atlas UVs"), CircuitLabel), BadUVs, 0);
        return bOk;
    }
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
    FTourTrack32AFiaMarkingsAndParityTest,
    "UnrealTour.Track.Track32A.FiaMarkingsAndParity",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::CommandletContext | EAutomationTestFlags::ProductFilter)

bool FTourTrack32AFiaMarkingsAndParityTest::RunTest(const FString& Parameters)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    // 1. FIA Painted Tarmac Markings across all 4 circuits (upward normals, valid [0..1] atlas UVs, finite geometry)
    {
        const FLayout SilvCourse;
        FBatch SilvMarkings;
        BuildSilverstoneFiaMarkings(SilvCourse, SilvMarkings);
        ValidateUpwardMarkingBatch(*this, TEXT("Silverstone"), SilvMarkings, 120);
    }
    {
        const TSharedRef<const FTourCircuitSurvey> SpaSurvey = ById(ETourCircuitId::SpaFrancorchamps).BuildSurvey();
        FBatch SpaMarkings;
        BuildSpaFiaMarkings(*SpaSurvey, SpaMarkings);
        ValidateUpwardMarkingBatch(*this, TEXT("Spa"), SpaMarkings, 120);

        // Spa corner-exit traction rubber parity check
        FBatch SpaWeathering;
        BuildSpaWeathering(*SpaSurvey, SpaWeathering);
        TestTrue(TEXT("Spa weathering includes corner-exit traction rubber (> 2000 tris)"),
                 SpaWeathering.Indices.Num() / 3 > 2000);
    }
    {
        const TSharedRef<const FTourCircuitSurvey> SuzukaSurvey = ById(ETourCircuitId::SuzukaGP).BuildSurvey();
        FBatch SuzukaMarkings;
        BuildSuzukaFiaMarkings(*SuzukaSurvey, SuzukaMarkings);
        ValidateUpwardMarkingBatch(*this, TEXT("Suzuka"), SuzukaMarkings, 120);
    }
    {
        const TSharedRef<const FTourCircuitSurvey> MonzaSurvey = ById(ETourCircuitId::MonzaGP).BuildSurvey();
        FBatch MonzaMarkings;
        BuildMonzaFiaMarkings(*MonzaSurvey, MonzaMarkings);
        ValidateUpwardMarkingBatch(*this, TEXT("Monza"), MonzaMarkings, 140);
    }

    // 2. Pure-visual +/-4.5 km horizon terrain skirts on Silverstone & Monza
    {
        const FLayout SilvCourse;
        FBatch SilvHorizon;
        BuildSilverstoneHorizonTerrainSkirt(SilvCourse, nullptr, SilvHorizon);
        TestTrue(TEXT("Silverstone horizon skirt non-empty"), SilvHorizon.Indices.Num() / 3 >= 2000);
        FBox2D Bounds(ForceInit);
        int32 Downward = 0;
        for (int32 i = 0; i < SilvHorizon.Points.Num(); ++i)
        {
            Bounds += FVector2D(SilvHorizon.Points[i].X, SilvHorizon.Points[i].Y);
            if (SilvHorizon.Normals[i].Z <= 0.5) ++Downward;
        }
        TestEqual(TEXT("Silverstone horizon skirt 0 downward normals"), Downward, 0);
        TestTrue(TEXT("Silverstone horizon skirt extends >= 9.0 km half-span"), Bounds.GetExtent().X >= 900000.0);
    }
    {
        FElevationFallbackGrid MonzaGrid;
        const bool bLoaded = LoadCircuitTerrainFallbackBin(
            FPaths::ProjectContentDir() / TEXT("Monza/TerrainFallback.bin"), MonzaGrid);
        TestTrue(TEXT("Monza TerrainFallback.bin loaded for horizon skirt"), bLoaded);
        if (bLoaded)
        {
            FHorizonTerrainSkirtConfig Cfg;
            Cfg.OuterHalfExtentCm = TrackSceneryMetrics::HorizonSkirtHalfExtentCm;
            Cfg.RadialRings = TrackSceneryMetrics::HorizonSkirtRadialRings;
            Cfg.OuterColor = TrackPalette::MonzaTerrainWoodland;
            FBatch MonzaHorizon;
            BuildHorizonTerrainSkirt(MonzaGrid, Cfg, MonzaHorizon);
            TestTrue(TEXT("Monza horizon skirt non-empty"), MonzaHorizon.Indices.Num() / 3 >= 2000);
            int32 Downward = 0;
            FBox2D Bounds(ForceInit);
            for (int32 i = 0; i < MonzaHorizon.Points.Num(); ++i)
            {
                Bounds += FVector2D(MonzaHorizon.Points[i].X, MonzaHorizon.Points[i].Y);
                if (MonzaHorizon.Normals[i].Z <= 0.5) ++Downward;
            }
            TestEqual(TEXT("Monza horizon skirt 0 downward normals"), Downward, 0);
            TestTrue(TEXT("Monza horizon skirt extends >= 4.5 km half-span"), Bounds.GetExtent().X >= 450000.0);
        }
    }

    // 3. Multi-livery pit crew & engineer PerInstanceCustomData palette wrapping + 2nd-stance separation
    {
        FWave3TrackDetails Details;
        for (int32 i = 0; i < 16; ++i)
        {
            Details.AddPitCrew(FTransform::Identity, i, (i % 2) == 1);
            Details.AddPitEngineer(FTransform::Identity, i, (i % 2) == 0);
        }
        TestEqual(TEXT("PitCrews A count == 8"), Details.PitCrews.Num(), 8);
        TestEqual(TEXT("PitCrews B count == 8"), Details.PitCrewsB.Num(), 8);
        TestEqual(TEXT("PitCrew A livery array matches transforms"), Details.PitCrewLiveryIndices.Num(), 8);
        TestEqual(TEXT("PitCrew B livery array matches transforms"), Details.PitCrewBLiveryIndices.Num(), 8);
        TestEqual(TEXT("PitEngineers A count == 8"), Details.PitEngineers.Num(), 8);
        TestEqual(TEXT("PitEngineers B count == 8"), Details.PitEngineersB.Num(), 8);
        for (float L : Details.PitCrewLiveryIndices)
        {
            TestTrue(TEXT("PitCrew livery index within [0..7]"),
                     L >= 0.0f && L < float(TrackSceneryMetrics::NumTeamLiveryPalettes));
        }
    }

    // 4. GroundMask VRAM tier resolution consistency
    TestEqual(TEXT("GroundMask Constrained8GB == 1024"),
              TourVramBudget::ResolveGroundMaskMaxResolution(TourVramBudget::ETourVramTier::Constrained8GB), 1024);
    TestEqual(TEXT("GroundMask Standard12GB == 2048"),
              TourVramBudget::ResolveGroundMaskMaxResolution(TourVramBudget::ETourVramTier::Standard12GB), 2048);
    TestEqual(TEXT("GroundMask High16GBPlus == 2048"),
              TourVramBudget::ResolveGroundMaskMaxResolution(TourVramBudget::ETourVramTier::High16GBPlus), 2048);

    // 5. Track 3.2A Content asset contracts (<= 1024 px BC7 atlas, Nanite meshes, materials present)
    {
        UTexture2D* AtlasTex = LoadObject<UTexture2D>(nullptr, TEXT("/Game/Track/PBR/T_PBR_FiaTarmacMarkings.T_PBR_FiaTarmacMarkings"));
        TestNotNull(TEXT("T_PBR_FiaTarmacMarkings asset loaded"), AtlasTex);
        if (AtlasTex)
        {
            TestTrue(TEXT("T_PBR_FiaTarmacMarkings width <= 1024"), AtlasTex->GetSizeX() <= 1024);
            TestTrue(TEXT("T_PBR_FiaTarmacMarkings height <= 1024"), AtlasTex->GetSizeY() <= 1024);
        }
        TestNotNull(TEXT("M_TrackFiaMarkings material loaded"),
                    LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackFiaMarkings.M_TrackFiaMarkings")));
        TestNotNull(TEXT("M_TrackTeamLivery material loaded"),
                    LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/ArchKit/Materials/M_TrackTeamLivery.M_TrackTeamLivery")));

        static const TCHAR* NewMeshes[] = {
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_FlagMarshal_B.SM_ArchKit_FIA_FlagMarshal_B"),
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_Photographer_B.SM_ArchKit_FIA_Photographer_B"),
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitEngineer_B.SM_ArchKit_FIA_PitEngineer_B"),
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitCrew_B.SM_ArchKit_FIA_PitCrew_B"),
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitGantryBoom.SM_ArchKit_FIA_PitGantryBoom"),
        };
        for (const TCHAR* MeshPath : NewMeshes)
        {
            UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, MeshPath);
            TestNotNull(FString::Printf(TEXT("Track 3.2A mesh loaded: %s"), MeshPath), Mesh);
            if (Mesh)
            {
                TestTrue(FString::Printf(TEXT("Track 3.2A mesh Nanite enabled: %s"), MeshPath),
                         Mesh->GetNaniteSettings().bEnabled);
            }
        }
    }

    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
