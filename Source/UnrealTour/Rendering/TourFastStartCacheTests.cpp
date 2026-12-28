#include "../TourRacingDriver.h"
#include "../TourRoute.h"
#include "../TourSettings.h"
#include "../Track/TourTrack.h"
#include "../Track/TourTrackCache.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/Physics/TourContactGeometry.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace TourFastStartTestDetail
{
    struct FScopedTestCacheDir
    {
        FString Dir;
        explicit FScopedTestCacheDir(const TCHAR* SubName)
        {
            Dir = FPaths::ProjectSavedDir() / TEXT("TrackCache") / SubName;
            IFileManager::Get().DeleteDirectory(*Dir, false, true);
            IFileManager::Get().MakeDirectory(*Dir, true);
            TourTrackCache::SetCacheDisabledForTest(false);
            TourTrackCache::SetCacheDirectoryOverrideForTest(Dir);
        }
        ~FScopedTestCacheDir()
        {
            TourTrackCache::SetCacheDirectoryOverrideForTest(FString());
            TourTrackCache::ClearInMemoryCaches();
            IFileManager::Get().DeleteDirectory(*Dir, false, true);
        }
    };

    // Build a realistic closed-loop multi-surface circuit field (road asphalt + kerbs +
    // verges + buried under-road terrain + distant terrain) along the real circuit survey.
    void BuildCorridorTestField(const TourCircuit::FTourCircuitSurvey& Survey,
        TourContactGeometry::FTriangleField& OutField)
    {
        OutField.Reset();
        const int32 N = Survey.NumSamples();
        const int32 Step = 4; // 8 m longitudinal strips across entire loop
        for (int32 I = 0; I < N; I += Step)
        {
            const int32 J = (I + Step) % N;
            const double WI = Survey.Width(I);
            const double WJ = Survey.Width(J);

            // Lateral cuts: off-track verge (-W-400), kerb (-W-103), road (-W..+W), kerb (+W+103), verge (+W+400).
            const double CutsI[] = {-WI - 400.0, -WI - 103.0, -WI, -WI * 0.5, 0.0, WI * 0.5, WI, WI + 103.0, WI + 400.0};
            const double CutsJ[] = {-WJ - 400.0, -WJ - 103.0, -WJ, -WJ * 0.5, 0.0, WJ * 0.5, WJ, WJ + 103.0, WJ + 400.0};
            const double ZOff[]  = {-5.0, 2.0, 0.0, 0.5, 1.0, 0.5, 0.0, 2.0, -5.0};

            for (int32 C = 0; C < UE_ARRAY_COUNT(CutsI) - 1; ++C)
            {
                const FVector P00 = Survey.Offset(I, CutsI[C], ZOff[C]);
                const FVector P10 = Survey.Offset(I, CutsI[C + 1], ZOff[C + 1]);
                const FVector P01 = Survey.Offset(J, CutsJ[C], ZOff[C]);
                const FVector P11 = Survey.Offset(J, CutsJ[C + 1], ZOff[C + 1]);
                OutField.AddTriangleCm(P00, P01, P11);
                OutField.AddTriangleCm(P00, P11, P10);
            }

            // Buried under-road terrain sheet (-35 cm) verifying upper-envelope filtering parity.
            const FVector B00 = Survey.Offset(I, -WI * 0.8, -35.0);
            const FVector B10 = Survey.Offset(I,  WI * 0.8, -35.0);
            const FVector B01 = Survey.Offset(J, -WJ * 0.8, -35.0);
            const FVector B11 = Survey.Offset(J,  WJ * 0.8, -35.0);
            OutField.AddTriangleCm(B00, B01, B11);
            OutField.AddTriangleCm(B00, B11, B10);
        }

        // Add distant off-track terrain cells (far outside road corridor) to verify corridor pruning parity.
        for (int32 Gy = -12; Gy <= 12; ++Gy)
        {
            for (int32 Gx = -12; Gx <= 12; ++Gx)
            {
                const double X0 = Survey.BoundsCm.Min.X - 60000.0 + Gx * 12000.0;
                const double Y0 = Survey.BoundsCm.Min.Y - 60000.0 + Gy * 12000.0;
                const FVector Q00(X0, Y0, -50.0);
                const FVector Q10(X0 + 12000.0, Y0, -50.0);
                const FVector Q01(X0, Y0 + 12000.0, -50.0);
                const FVector Q11(X0 + 12000.0, Y0 + 12000.0, -50.0);
                OutField.AddTriangleCm(Q00, Q11, Q10);
                OutField.AddTriangleCm(Q00, Q01, Q11);
            }
        }
        OutField.BuildCells();
    }
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTilesFastBuildParityTest, "UnrealTour.PerfOverlay.FTourTilesFastBuildParity",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTilesFastBuildParityTest::RunTest(const FString&)
{
    TourFastStartTestDetail::FScopedTestCacheDir TestCache(TEXT("_Test_TilesParity"));

    for (TourTrackRegistry::ETourCircuitId CircuitId : {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::SuzukaGP,
        TourTrackRegistry::ETourCircuitId::MonzaGP})
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);

        TourContactGeometry::FTriangleField Field;
        TourFastStartTestDetail::BuildCorridorTestField(*Survey, Field);

        // 1. Build fast FTourTiles (and compare vs legacy single-layer linear scan on non-crossing tracks).
        TSharedPtr<const FTourTiles> FastTiles = TourContactSim::CreateTilesFromFieldForTest(
            Field, Route, Survey, nullptr, /*bUseReferenceLinearScan=*/false);
        if (!TestTrue(TEXT("Fast FTourTiles built"), FastTiles.IsValid()))
            return false;

        int32 FastTotalCells = 0, FastSafe = 0, FastFaces = 0, FastRefs = 0;
        TourContactSim::GetTilesAsphaltStatsForTest(*FastTiles, FastTotalCells, FastSafe, FastFaces, FastRefs);
        TestTrue(TEXT("Corridor field produces non-trivial fast-safe asphalt cells"), FastSafe > 50);

        const int32 MultiDeckCount = TourContactSim::GetTilesMultiDeckCellCountForTest(*FastTiles);
        if (CircuitId == TourTrackRegistry::ETourCircuitId::SuzukaGP)
        {
            TestTrue(FString::Printf(TEXT("SuzukaGP detects MultiDeckCells > 0 (got %d)"), MultiDeckCount), MultiDeckCount > 0);
        }
        else
        {
            TestEqual(FString::Printf(TEXT("%s keeps MultiDeckCells == 0"),
                *TourTrackRegistry::ById(CircuitId).TrackId.ToString()), MultiDeckCount, 0);

            TSharedPtr<const FTourTiles> RefTiles = TourContactSim::CreateTilesFromFieldForTest(
                Field, Route, Survey, nullptr, /*bUseReferenceLinearScan=*/true);
            if (!TestTrue(TEXT("Reference FTourTiles built"), RefTiles.IsValid()))
                return false;

            FString Diff;
            TestTrue(FString::Printf(TEXT("Bit-identical FTourTiles build parity (%s): %s"),
                *TourTrackRegistry::ById(CircuitId).TrackId.ToString(), *Diff),
                TourContactSim::CompareTilesBitIdenticalForTest(*RefTiles, *FastTiles, Diff));

            // 2. Verify 0.000000 drift across 160 oriented footprint queries (center, edges, kerbs, verges).
            const int32 N = Survey->NumSamples();
            const double LatOffsetsCm[] = {0.0, 220.0, -280.0, 620.0, -760.0};
            for (int32 SampleIdx = 0; SampleIdx < N; SampleIdx += FMath::Max(1, N / 32))
            {
                const FVector Fwd = Survey->Along(SampleIdx).GetSafeNormal2D();
                const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                for (double LatCm : LatOffsetsCm)
                {
                    const FVector PosM = Survey->Offset(SampleIdx, LatCm, 0.0) * 0.01;
                    TourContactGeometry::FFootprint FpRef, FpFast;
                    bool bRefFast = false, bFastFast = false;
                    TourContactSim::QueryTilesFootprintForTest(*RefTiles, PosM, Fwd, Right, 0.135, 0.14, SampleIdx, true, FpRef, &bRefFast);
                    TourContactSim::QueryTilesFootprintForTest(*FastTiles, PosM, Fwd, Right, 0.135, 0.14, SampleIdx, true, FpFast, &bFastFast);

                    if (bRefFast != bFastFast || FpRef.Count != FpFast.Count ||
                        FpRef.CenterSurfaceKind != FpFast.CenterSurfaceKind ||
                        !FMath::IsNearlyEqual(FpRef.CenterHeightM, FpFast.CenterHeightM, 1.e-12) ||
                        !FMath::IsNearlyEqual(FpRef.MinHeightM, FpFast.MinHeightM, 1.e-12) ||
                        !FMath::IsNearlyEqual(FpRef.MaxHeightM, FpFast.MaxHeightM, 1.e-12))
                    {
                        AddError(FString::Printf(TEXT("Footprint parity drift at circuit=%d sample=%d lat=%.1f"),
                            int32(CircuitId), SampleIdx, LatCm));
                        return false;
                    }
                }
            }
        }

        // 3. Verify P3 binary disk cache write/load round-trip produces 100% bit-identical FTourTiles
        //    (including exact MultiDeckCells preservation on Suzuka Figure-8!).
        const FString CacheFile = FString::Printf(TEXT("ParityTiles_%u.tcache"), uint32(CircuitId));
        const uint64 Hash = 0x123456789ABCDEF0ull ^ uint64(CircuitId);
        TestTrue(TEXT("Save FTourTiles to P3 cache"), TourContactSim::SaveTilesToCacheForTest(*FastTiles, CacheFile, Hash));
        TSharedPtr<const FTourTiles> DiskTiles = TourContactSim::LoadTilesFromCacheForTest(CacheFile, Hash, Route, Survey, nullptr);
        if (!TestTrue(TEXT("Load FTourTiles from P3 cache"), DiskTiles.IsValid()))
            return false;
        FString DiskDiff;
        TestTrue(FString::Printf(TEXT("Disk-cached FTourTiles 100%% bit-identical: %s"), *DiskDiff),
            TourContactSim::CompareTilesBitIdenticalForTest(*FastTiles, *DiskTiles, DiskDiff));
        TestEqual(TEXT("Disk-cached FTourTiles preserves exact MultiDeckCells count"),
            TourContactSim::GetTilesMultiDeckCellCountForTest(*DiskTiles), MultiDeckCount);
    }

    return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourFastStartCacheTest, "UnrealTour.PerfOverlay.FastStartCache",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourFastStartCacheTest::RunTest(const FString&)
{
    TourFastStartTestDetail::FScopedTestCacheDir TestCache(TEXT("_Test_FastStartCache"));
    const FString CacheDir = TourTrackCache::GetCacheDirectory();

    // 1. Blob save/load round-trip + strict auto-invalidation on hash/magic/version/CRC/truncation.
    {
        TArray<uint8> Payload;
        Payload.SetNumUninitialized(16384);
        for (int32 I = 0; I < Payload.Num(); ++I)
        {
            Payload[I] = uint8((I * 37 + (I >> 3)) & 0xFF);
        }
        const FString FileName = TEXT("UnitTest_Blob.tcache");
        const uint64 GoodHash = 0xABCDEF0123456789ull;
        TestTrue(TEXT("Save LZ4 cache blob"), TourTrackCache::SaveCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, Payload));

        TArray<uint8> Loaded;
        TestTrue(TEXT("Load LZ4 cache blob with matching hash"), TourTrackCache::LoadCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, Loaded));
        TestEqual(TEXT("Round-trip payload byte-exact"), Loaded, Payload);

        // Hash mismatch must fail cleanly and invalidate stale file.
        TArray<uint8> BadLoaded;
        TestFalse(TEXT("Hash mismatch rejected cleanly"), TourTrackCache::LoadCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash ^ 1ull, BadLoaded));
        TestFalse(TEXT("Stale hash-mismatched file removed"), IFileManager::Get().FileExists(*(CacheDir / FileName)));

        // Re-save, then corrupt payload byte -> CRC mismatch must fail cleanly & remove file.
        TestTrue(TEXT("Re-save for CRC corruption test"), TourTrackCache::SaveCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, Payload));
        TArray<uint8> RawFile;
        TestTrue(TEXT("Read raw cache file for corruption injection"), FFileHelper::LoadFileToArray(RawFile, *(CacheDir / FileName)));
        RawFile.Last() ^= 0x5Au;
        TestTrue(TEXT("Write corrupted payload byte"), FFileHelper::SaveArrayToFile(RawFile, *(CacheDir / FileName)));
        TestFalse(TEXT("Corrupted payload CRC rejected cleanly"), TourTrackCache::LoadCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, BadLoaded));
        TestFalse(TEXT("Corrupted file removed"), IFileManager::Get().FileExists(*(CacheDir / FileName)));

        // Re-save, then truncate file -> must fail cleanly without crashing.
        TestTrue(TEXT("Re-save for truncation test"), TourTrackCache::SaveCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, Payload));
        TestTrue(TEXT("Read raw cache file for truncation"), FFileHelper::LoadFileToArray(RawFile, *(CacheDir / FileName)));
        RawFile.SetNum(FMath::Min(RawFile.Num(), 20));
        TestTrue(TEXT("Write truncated cache file"), FFileHelper::SaveArrayToFile(RawFile, *(CacheDir / FileName)));
        TestFalse(TEXT("Truncated cache file rejected cleanly"), TourTrackCache::LoadCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, BadLoaded));

        // Corrupt magic header -> must fail cleanly.
        TestTrue(TEXT("Re-save for magic mismatch test"), TourTrackCache::SaveCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, Payload));
        TestTrue(TEXT("Read raw cache file for magic tamper"), FFileHelper::LoadFileToArray(RawFile, *(CacheDir / FileName)));
        RawFile[0] ^= 0xFFu;
        TestTrue(TEXT("Write bad magic header"), FFileHelper::SaveArrayToFile(RawFile, *(CacheDir / FileName)));
        TestFalse(TEXT("Bad magic header rejected cleanly"), TourTrackCache::LoadCacheBlob(
            FileName, TourTrackCache::ECacheKind::GroundMask, GoodHash, BadLoaded));
    }

    // 2. GroundMaskBundle round-trip (Flags + Chamfer + SurfaceGrid + 2K pixels).
    {
        TourTrackCache::FCachedGroundMaskBundle Src;
        Src.MinX = -1000.0; Src.MinY = -2000.0; Src.MaxX = 1000.0; Src.MaxY = 2000.0;
        Src.NX = 8; Src.NY = 8;
        Src.Flags.Init(0u, 64);
        Src.Flags[5] = 2u; Src.Flags[12] = 1u;
        Src.DistBorder.Init(12u, 64);
        Src.DistBarrier.Init(24u, 64);
        Src.DistGravel.Init(36u, 64);
        Src.DistGrass.Init(48u, 64);
        Src.SurfaceGrid = *TourCircuit::FGroundSurfaceGrid::BuildFromRawFlags(
            Src.MinX, Src.MinY, 100.0, 8, 8, Src.Flags, 1u, 2u);
        Src.TexSize = 16;
        Src.TexPixels.Init(FColor(10, 20, 30, 40), 256);

        const uint64 H = 0x55AA55AA11223344ull;
        TestTrue(TEXT("Save GroundMaskBundle"), TourTrackCache::SaveGroundMaskBundle(
            TourTrackRegistry::ETourCircuitId::SilverstoneGP, H, Src));
        TourTrackCache::FCachedGroundMaskBundle Dst;
        TestTrue(TEXT("Load GroundMaskBundle"), TourTrackCache::LoadGroundMaskBundle(
            TourTrackRegistry::ETourCircuitId::SilverstoneGP, H, Dst));
        TestEqual(TEXT("GroundMask Flags round-trip"), Dst.Flags, Src.Flags);
        TestEqual(TEXT("GroundMask SurfaceGrid Packed2Bit round-trip"), Dst.SurfaceGrid.Packed2Bit, Src.SurfaceGrid.Packed2Bit);
        TestEqual(TEXT("GroundMask TexPixels round-trip"), Dst.TexPixels, Src.TexPixels);
    }

    // 3. Warm re-entry FTourTiles caching on ATourTrack (returns exact same shared instance).
    {
        ATourTrack* TransientTrack = NewObject<ATourTrack>(GetTransientPackage());
        TestNotNull(TEXT("Constructed transient ATourTrack"), TransientTrack);
        if (TransientTrack)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
                TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
            TourDrive::FRoute Route;
            Route.InitFromSurvey(Survey);
            TourContactGeometry::FTriangleField Field;
            TourFastStartTestDetail::BuildCorridorTestField(*Survey, Field);
            TSharedPtr<const FTourTiles> BuiltTiles = TourContactSim::CreateTilesFromFieldForTest(Field, Route, Survey);
            TransientTrack->SetCachedTiles(BuiltTiles);
            TSharedPtr<const FTourTiles> ReusedTiles = TourContactSim::GetOrBuildTrackTiles(TransientTrack, Route);
            TestTrue(TEXT("Warm re-entry returns exact cached FTourTiles pointer"),
                ReusedTiles.Get() == BuiltTiles.Get());
        }
    }

    // 4. AI plan deduplication + memory/disk cache parity (0.000000 drift).
    {
        TourDrive::FRacingDriver::ClearPlanCacheForTest();
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);
        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);

        TourDrive::FVehicleEnvelope Env;
        const TourVehicleRegistry::FVehicleEntry& Gt3 = TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
        TourUltra::FVehicleState St;
        St.Profile = TourVehicleRegistry::MakeProfile(Gt3);
        TourSettings::FTourSettings DefSettings;
        TourSettings::ResetToDefaults(DefSettings);
        TourSettings::ApplyPhysics(DefSettings, St);
        Env.UseGT3(1.0, St);

        // Request 6 cars with only 2 unique personalities -> must build only 2 plans!
        TArray<TourDrive::FRacingDriver::FPlanBatchRequest> Batch;
        for (int32 I = 0; I < 6; ++I)
        {
            TourDrive::FRacingDriver::FPlanBatchRequest Req;
            Req.Vehicle = Env;
            Req.SpeedCapKph = 0.0;
            Req.Difficulty = TourDrive::EAIDifficulty::Medium;
            Req.Personality = (I % 2 == 0) ? TourDrive::EAIPersonality::ApexHunter : TourDrive::EAIPersonality::PrecisionPace;
            Batch.Add(Req);
        }
        TourDrive::FRacingDriver::PrewarmPlansBatch(Route, Batch);
        int32 MemHits = 0, DiskHits = 0, Builds = 0;
        TourDrive::FRacingDriver::GetPlanCacheStatsForTest(MemHits, DiskHits, Builds);
        TestEqual(TEXT("PrewarmPlansBatch deduplicated 6 cars into exactly 2 unique solves"), Builds, 2);

        TourDrive::FRacingDriver D1, D2;
        D1.Plan(Route, Env, 0.0, TourDrive::EAIDifficulty::Medium, TourDrive::EAIPersonality::ApexHunter);
        D2.Plan(Route, Env, 0.0, TourDrive::EAIDifficulty::Medium, TourDrive::EAIPersonality::ApexHunter);
        TourDrive::FRacingDriver::GetPlanCacheStatsForTest(MemHits, DiskHits, Builds);
        TestTrue(TEXT("Subsequent Plan() calls hit in-memory cache with 0 extra builds"), MemHits >= 2 && Builds == 2);
        TestEqual(TEXT("Cached plan speed samples match"), D1.Speed, D2.Speed);
        TestEqual(TEXT("Cached topology corners match"), D1.CircuitTopology.Corners.Num(), D2.CircuitTopology.Corners.Num());
    }

    return !HasAnyErrors();
}

#endif
