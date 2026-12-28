#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "TourCircuitSurvey.h"
#include "TourTrackCache.h"
#include "TourTrackRegistry.h"
#include "../Audio/TourSound.h"
#include "../Camera/TourChaseCamera.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourMenuModel.h"
#include "../TourRoute.h"
#include "../Vehicle/Physics/TourContactGeometry.h"
#include "../Vehicle/Physics/TourContactSim.h"

namespace TourCrossoverTestDetail
{
    // Analytical closed-loop Figure-8 (Gerono lemniscate) crossing orthogonally at (0, 0):
    //   x(t) = A * cos(t), y(t) = A * cos(t) * sin(t), Z(t) = MidZ - HalfDeltaZ * sin(t)
    //   t = 0      : outer east apex (+A, 0), Z = 15.10 m (Start/Finish, non-crossing fast path)
    //   t = pi/2   : Underpass at (0, 0), Z = 11.50 m
    //   t = 3*pi/2 : Overpass  at (0, 0), Z = 18.70 m (DeltaZ = +7.20 m, soffit = 17.70 m, clearance = 6.20 m)
    constexpr int32  Fig8Samples              = 1200;
    constexpr double Fig8RadiusCm             = 50000.0; // [Tuned] cm (500 m lobe radius -> ~3048 m closed loop)
    constexpr double Fig8HalfWidthCm          = 650.0;   // [Real] cm (13.0 m carriageway width matching Suzuka bridge)
    constexpr double Fig8UnderpassZCm         = 1150.0;  // [Real] cm (+11.50 m Suzuka T10 underpass tarmac)
    constexpr double Fig8OverpassZCm          = 1870.0;  // [Real] cm (+18.70 m Suzuka Back Straight overpass tarmac)
    constexpr double Fig8BridgeDeckThickCm    = 100.0;   // [Real] cm (1.00 m concrete box-girder deck thickness)
    constexpr double Fig8SoffitZCm            = Fig8OverpassZCm - Fig8BridgeDeckThickCm; // 1770.0 cm
    constexpr double Fig8SoffitClearanceCm    = Fig8SoffitZCm - Fig8UnderpassZCm;        // 620.0 cm
    constexpr double Fig8CrossAabbHalfCm      = 2500.0;  // [Tuned] cm (+/-25 m XY footprint around (0,0) crossing)
    constexpr double Fig8MaxHeightErrM        = 0.002;   // [Real] m (2 mm vertical contact accuracy gate)

    TSharedRef<TourCircuit::FTourCircuitSurvey> BuildSyntheticFigure8Survey(
        double& OutUnderpassStationM,
        double& OutOverpassStationM)
    {
        TArray<TourCircuit::FSurveyRow3D> Rows;
        Rows.Reserve(Fig8Samples);
        const double MidZCm = 0.5 * (Fig8UnderpassZCm + Fig8OverpassZCm);
        const double HalfDeltaZCm = 0.5 * (Fig8OverpassZCm - Fig8UnderpassZCm);

        for (int32 I = 0; I < Fig8Samples; ++I)
        {
            const double T = (2.0 * UE_DOUBLE_PI * double(I)) / double(Fig8Samples);
            const double C = FMath::Cos(T);
            const double S = FMath::Sin(T);
            TourCircuit::FSurveyRow3D R;
            R.X = Fig8RadiusCm * C;
            R.Y = Fig8RadiusCm * C * S;
            R.Z = MidZCm - HalfDeltaZCm * S;
            R.HalfWidth = Fig8HalfWidthCm;
            R.LeftWall = Fig8HalfWidthCm + 500.0;
            R.RightWall = Fig8HalfWidthCm + 500.0;
            R.CamberRad = 0.0;
            Rows.Add(R);
        }

        TSharedRef<TourCircuit::FTourCircuitSurvey> Survey = MakeShared<TourCircuit::FTourCircuitSurvey>();
        Survey->BuildFromRows(Rows, {});
        Survey->bHasFlatFallbackGround = false;
        Survey->OutOfWorldDropMarginCm = 600.0;

        const int32 UnderIdx = Fig8Samples / 4;       // t = pi/2
        const int32 OverIdx = (3 * Fig8Samples) / 4;  // t = 3*pi/2
        OutUnderpassStationM = Survey->StationsCm[UnderIdx] * 0.01;
        OutOverpassStationM = Survey->StationsCm[OverIdx] * 0.01;

        Survey->Crossover.bActive = true;
        Survey->Crossover.UnderpassStartM = OutUnderpassStationM - 60.0;
        Survey->Crossover.UnderpassEndM = OutUnderpassStationM + 60.0;
        Survey->Crossover.OverpassStartM = OutOverpassStationM - 60.0;
        Survey->Crossover.OverpassEndM = OutOverpassStationM + 60.0;
        Survey->Crossover.BridgeSoffitClearanceCm = Fig8SoffitClearanceCm;
        Survey->Crossover.OverpassSoffitZCm = Fig8SoffitZCm;
        Survey->Crossover.AabbCm = FBox2D(
            FVector2D(-Fig8CrossAabbHalfCm, -Fig8CrossAabbHalfCm),
            FVector2D(Fig8CrossAabbHalfCm, Fig8CrossAabbHalfCm));
        return Survey;
    }

    void BuildCorridorTriangleField(
        const TourCircuit::FTourCircuitSurvey& Survey,
        TourContactGeometry::FTriangleField& OutField,
        int32 StepSamples = 2)
    {
        OutField.Reset();
        const int32 N = Survey.NumSamples();
        for (int32 I = 0; I < N; I += StepSamples)
        {
            const int32 J = (I + StepSamples) % N;
            const double WI = Survey.Width(I);
            const double WJ = Survey.Width(J);
            const double CutsI[] = {-WI - 250.0, -WI, -WI * 0.5, 0.0, WI * 0.5, WI, WI + 250.0};
            const double CutsJ[] = {-WJ - 250.0, -WJ, -WJ * 0.5, 0.0, WJ * 0.5, WJ, WJ + 250.0};
            const double ZOff[]  = {-4.0, 0.0, 0.0, 0.0, 0.0, 0.0, -4.0};

            for (int32 C = 0; C < UE_ARRAY_COUNT(CutsI) - 1; ++C)
            {
                const FVector P00 = Survey.Offset(I, CutsI[C], ZOff[C]);
                const FVector P10 = Survey.Offset(I, CutsI[C + 1], ZOff[C + 1]);
                const FVector P01 = Survey.Offset(J, CutsJ[C], ZOff[C]);
                const FVector P11 = Survey.Offset(J, CutsJ[C + 1], ZOff[C + 1]);
                OutField.AddTriangleCm(P00, P01, P11);
                OutField.AddTriangleCm(P00, P11, P10);
            }
        }
        OutField.BuildCells();
    }

    struct FScopedTempCacheDir
    {
        FString Dir;
        explicit FScopedTempCacheDir(const TCHAR* SubName)
        {
            Dir = FPaths::ProjectSavedDir() / TEXT("TrackCache") / SubName;
            IFileManager::Get().DeleteDirectory(*Dir, false, true);
            IFileManager::Get().MakeDirectory(*Dir, true);
            TourTrackCache::SetCacheDisabledForTest(false);
            TourTrackCache::SetCacheDirectoryOverrideForTest(Dir);
        }
        ~FScopedTempCacheDir()
        {
            TourTrackCache::SetCacheDirectoryOverrideForTest(FString());
            TourTrackCache::ClearInMemoryCaches();
            IFileManager::Get().DeleteDirectory(*Dir, false, true);
        }
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourCrossover3DTest, "UnrealTour.Track.Crossover3D",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourCrossover3DTest::RunTest(const FString&)
{
    using namespace TourCrossoverTestDetail;

    double UnderpassM = 0.0;
    double OverpassM = 0.0;
    TSharedRef<TourCircuit::FTourCircuitSurvey> Fig8Survey =
        BuildSyntheticFigure8Survey(UnderpassM, OverpassM);

    TourDrive::FRoute Fig8Route;
    Fig8Route.InitFromSurvey(Fig8Survey);

    TestTrue(TEXT("Figure-8 survey has 3D elevation variation"), Fig8Survey->HasElevationVariation());
    TestTrue(TEXT("Figure-8 crossover active with 6.20 m soffit clearance"),
        Fig8Survey->Crossover.bActive &&
        FMath::IsNearlyEqual(Fig8Survey->Crossover.BridgeSoffitClearanceCm, 620.0, 1.e-3));

    const int32 UnderIdx = Fig8Samples / 4;
    const int32 OverIdx = (3 * Fig8Samples) / 4;
    TestTrue(TEXT("Underpass centerline passes through (0, 0, 1150 cm)"),
        Fig8Survey->At(UnderIdx).Equals(FVector(0.0, 0.0, Fig8UnderpassZCm), 1.e-3));
    TestTrue(TEXT("Overpass centerline passes through (0, 0, 1870 cm)"),
        Fig8Survey->At(OverIdx).Equals(FVector(0.0, 0.0, Fig8OverpassZCm), 1.e-3));

    // =========================================================================
    // 1. Project3D & ProjectOnCircuit: Continuous Full-Lap Sweep + Cold Spawn
    //    + Monotonic FLap::Advance() + FTrackLimits on Both Decks
    // =========================================================================
    {
        TourDrive::FLap Lap;
        Lap.ResetRun(0.0);
        TourDrive::FTrackLimits Limits;
        Limits.Reset();

        int32 LastEdge = INDEX_NONE;
        double PrevAlongCm = 0.0;
        int32 DeckSnaps = 0;
        int32 OffTrackSamples = 0;
        constexpr double StepDt = 1.0 / 30.0;

        // Sweep full loop (plus 5 samples past S/F to trigger Lap 1 completion).
        for (int32 Step = 0; Step <= Fig8Samples + 5; ++Step)
        {
            const int32 I = Step % Fig8Samples;
            // Chassis sits +51 cm above tarmac, +100 cm laterally inside the 650 cm carriageway.
            const FVector ChassisPos = Fig8Survey->Offset(I, 100.0, 51.0);
            const TourDrive::FProjection Proj = Fig8Route.Project3D(ChassisPos, LastEdge);
            LastEdge = Proj.Edge;

            const double ExpectedAlongCm = Fig8Survey->StationsCm[I];
            double StationErrCm = FMath::Abs(Proj.Along - ExpectedAlongCm);
            StationErrCm = FMath::Min(StationErrCm, Fig8Route.Length - StationErrCm);
            if (StationErrCm > 500.0)
            {
                ++DeckSnaps;
            }

            if (Step > 0)
            {
                double DeltaCm = Proj.Along - PrevAlongCm;
                if (DeltaCm < -0.5 * Fig8Route.Length) DeltaCm += Fig8Route.Length;
                else if (DeltaCm > 0.5 * Fig8Route.Length) DeltaCm -= Fig8Route.Length;
                if (DeltaCm <= 0.0 || DeltaCm > 1000.0)
                {
                    ++DeckSnaps;
                }
            }
            PrevAlongCm = Proj.Along;

            // Validate 4-wheel FTrackLimits projection on both decks using Project3D.
            const FVector Fwd = Fig8Survey->Along(I);
            const FVector Right = Fig8Survey->Right(I);
            const double LongOff[4] = {145.0, 145.0, -145.0, -145.0};
            const double LatOff[4]  = {-85.0,  85.0,  -85.0,   85.0};
            double WheelExcess[4] = {};
            for (int32 W = 0; W < 4; ++W)
            {
                const FVector WPos = ChassisPos + Fwd * LongOff[W] + Right * LatOff[W];
                const TourDrive::FProjection WP = Fig8Route.Project3D(WPos, Proj.Edge);
                WheelExcess[W] = WP.Distance - (Fig8Route.HalfWidthAtEdge(WP.Edge) + TourDrive::FTrackLimits::TireTreadHalfCm);
            }
            const bool bOnTrack = Limits.Update(StepDt, WheelExcess);
            if (!bOnTrack) ++OffTrackSamples;

            Lap.Advance(StepDt, Proj.Along, Fig8Route.Length, bOnTrack, /*bRaceCountingMode=*/false);
        }

        TestEqual(TEXT("Zero deck snaps sweeping continuously across both Figure-8 decks"), DeckSnaps, 0);
        TestEqual(TEXT("Zero false FTrackLimits violations across both decks"), OffTrackSamples, 0);
        TestEqual(TEXT("Monotonic FLap::Advance credits exactly 1 lap"), Lap.Count, 1);
        TestTrue(TEXT("Full Figure-8 lap remains FIA valid"), Lap.bValid);

        // Cold spawns (Near = INDEX_NONE) directly at (0, 0, Z_under) and (0, 0, Z_over).
        const TourDrive::FProjection ColdUnder = Fig8Route.Project3D(FVector(0.0, 0.0, Fig8UnderpassZCm + 51.0));
        const TourDrive::FProjection ColdOver = Fig8Route.Project3D(FVector(0.0, 0.0, Fig8OverpassZCm + 51.0));
        TestTrue(TEXT("Cold spawn at (0,0,Z_under) lands on underpass station (< 1 m error)"),
            FMath::Abs(ColdUnder.Along * 0.01 - UnderpassM) < 1.0 && ColdUnder.Distance < 5.0);
        TestTrue(TEXT("Cold spawn at (0,0,Z_over) lands on overpass station (< 1 m error)"),
            FMath::Abs(ColdOver.Along * 0.01 - OverpassM) < 1.0 && ColdOver.Distance < 5.0);
        TestTrue(TEXT("Cold spawn underpass vs overpass separated by ~half loop"),
            FMath::Abs(ColdOver.Along - ColdUnder.Along) > 0.35 * Fig8Route.Length);

        // FTourCircuitSurvey::ProjectOnCircuit 3D disambiguation.
        double PhaseUnder = 0.0, StationUnderCm = 0.0;
        double PhaseOver = 0.0, StationOverCm = 0.0;
        TestTrue(TEXT("ProjectOnCircuit underpass inside road"),
            Fig8Survey->ProjectOnCircuit(FVector(0.0, 0.0, Fig8UnderpassZCm + 51.0), PhaseUnder, &StationUnderCm));
        TestTrue(TEXT("ProjectOnCircuit overpass inside road"),
            Fig8Survey->ProjectOnCircuit(FVector(0.0, 0.0, Fig8OverpassZCm + 51.0), PhaseOver, &StationOverCm));
        TestTrue(TEXT("ProjectOnCircuit resolves underpass station (< 2 m)"),
            FMath::Abs(StationUnderCm * 0.01 - UnderpassM) < 2.0);
        TestTrue(TEXT("ProjectOnCircuit resolves overpass station (< 2 m)"),
            FMath::Abs(StationOverCm * 0.01 - OverpassM) < 2.0);

        // 240 km/h lookahead (45 m ahead) via Route.SampleIndex stays coherent across crossover.
        const int32 LookUnderIdx = Fig8Route.SampleIndex((UnderpassM + 45.0) * 100.0);
        const int32 LookOverIdx = Fig8Route.SampleIndex((OverpassM + 45.0) * 100.0);
        TestTrue(TEXT("240 km/h lookahead past underpass stays on underpass deck"),
            FMath::Abs(Fig8Route.Stations[LookUnderIdx] * 0.01 - (UnderpassM + 45.0)) < 5.0);
        TestTrue(TEXT("240 km/h lookahead past overpass stays on overpass deck"),
            FMath::Abs(Fig8Route.Stations[LookOverIdx] * 0.01 - (OverpassM + 45.0)) < 5.0);
    }

    // =========================================================================
    // 2. Lock-Free 960 Hz Multi-Deck FTourTiles & FTriangleField Z-Windowed Queries
    // =========================================================================
    {
        FScopedTempCacheDir TempCache(TEXT("_Test_CrossoverTiles"));
        TourContactGeometry::FTriangleField Fig8Field;
        BuildCorridorTriangleField(*Fig8Survey, Fig8Field, /*StepSamples=*/1);

        TSharedPtr<const FTourTiles> Fig8Tiles = TourContactSim::CreateTilesFromFieldForTest(
            Fig8Field, Fig8Route, Fig8Survey, nullptr, /*bUseReferenceLinearScan=*/false);
        if (!TestTrue(TEXT("Figure-8 FTourTiles built"), Fig8Tiles.IsValid()))
            return false;

        const int32 MultiDeckCount = TourContactSim::GetTilesMultiDeckCellCountForTest(*Fig8Tiles);
        TestTrue(FString::Printf(TEXT("Figure-8 detects MultiDeckCells > 0 (got %d)"), MultiDeckCount),
            MultiDeckCount > 0);

        // Directly at (0, 0) crossing on Underpass vs Overpass: |Z_err| < 2 mm, 0 vertical launches.
        auto TestCrossingFootprint = [&](int32 SampleIdx, double ExpectedRoadZM, const TCHAR* Label)
        {
            const FVector Fwd = Fig8Survey->Along(SampleIdx).GetSafeNormal2D();
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector WheelCenterM = (Fig8Survey->At(SampleIdx) + FVector(0.0, 0.0, 34.0)) * 0.01;
            TourContactGeometry::FFootprint FP;
            bool bUsedFast = true;
            TourContactSim::QueryTilesFootprintForTest(
                *Fig8Tiles, WheelCenterM, Fwd, Right, 0.135, 0.14, SampleIdx, true, FP, &bUsedFast);

            const double CenterErrM = FMath::Abs(FP.CenterHeightM - ExpectedRoadZM);
            const double MaxErrM = FMath::Abs(FP.MaxHeightM - ExpectedRoadZM);
            const double MinErrM = FMath::Abs(FP.MinHeightM - ExpectedRoadZM);
            TestFalse(FString::Printf(TEXT("%s bypasses single-layer fast path in MultiDeck cell"), Label), bUsedFast);
            TestTrue(FString::Printf(TEXT("%s overlap hit & samples > 0"), Label), FP.bOverlapHit && FP.Count > 0);
            TestTrue(FString::Printf(TEXT("%s CenterHeightM within 2 mm (err=%.4f m, got=%.4f m, exp=%.4f m)"),
                Label, CenterErrM, FP.CenterHeightM, ExpectedRoadZM), CenterErrM < Fig8MaxHeightErrM);
            TestTrue(FString::Printf(TEXT("%s Min/MaxHeightM within 2 mm (maxErr=%.4f m, minErr=%.4f m)"),
                Label, MaxErrM, MinErrM), MaxErrM < Fig8MaxHeightErrM && MinErrM < Fig8MaxHeightErrM);
        };

        TestCrossingFootprint(UnderIdx, Fig8UnderpassZCm * 0.01, TEXT("Underpass@(0,0)"));
        TestCrossingFootprint(OverIdx,  Fig8OverpassZCm * 0.01,  TEXT("Overpass@(0,0)"));

        // Sweep +/-30 m through the underpass and verify ZERO vertical launches toward the +18.7 m bridge!
        double WorstUnderErrM = 0.0;
        double PeakUnderSampleM = -1.e9;
        for (int32 Delta = -12; Delta <= 12; ++Delta)
        {
            const int32 Idx = Fig8Survey->WrapIndex(UnderIdx + Delta);
            const FVector RoadPt = Fig8Survey->At(Idx);
            const double ExpZM = RoadPt.Z * 0.01;
            const FVector Fwd = Fig8Survey->Along(Idx).GetSafeNormal2D();
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            TourContactGeometry::FFootprint FP;
            TourContactSim::QueryTilesFootprintForTest(
                *Fig8Tiles, (RoadPt + FVector(0.0, 0.0, 34.0)) * 0.01, Fwd, Right, 0.135, 0.14, Idx, true, FP);
            WorstUnderErrM = FMath::Max(WorstUnderErrM, FMath::Abs(FP.CenterHeightM - ExpZM));
            PeakUnderSampleM = FMath::Max(PeakUnderSampleM, FP.MaxHeightM);
        }
        TestTrue(FString::Printf(TEXT("Underpass corridor sweep |Z_err| < 2 mm (worst=%.4f m)"), WorstUnderErrM),
            WorstUnderErrM < Fig8MaxHeightErrM);
        TestTrue(FString::Printf(TEXT("Zero underpass vertical launches toward +18.7 m overpass (peak=%.3f m)"),
            PeakUnderSampleM), PeakUnderSampleM < 13.0);

        // Non-crossing outer straight (Sample 0) must still execute single-layer Fast Path!
        {
            const FVector Fwd = Fig8Survey->Along(0).GetSafeNormal2D();
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector WheelCenterM = (Fig8Survey->At(0) + FVector(0.0, 0.0, 34.0)) * 0.01;
            TourContactGeometry::FFootprint FP;
            bool bUsedFast = false;
            TourContactSim::QueryTilesFootprintForTest(
                *Fig8Tiles, WheelCenterM, Fwd, Right, 0.135, 0.14, 0, true, FP, &bUsedFast);
            TestTrue(TEXT("Non-crossing Figure-8 outer straight retains Fast Path"), bUsedFast);
        }

        // P3 disk cache round-trip preserves MultiDeckCells + FTriangle::MinZCm bit-identically.
        const FString CacheFile = TEXT("Fig8_Crossover_Tiles.tcache");
        const uint64 CacheHash = 0xF168000012345678ull;
        TestTrue(TEXT("Save Figure-8 FTourTiles v2 cache"),
            TourContactSim::SaveTilesToCacheForTest(*Fig8Tiles, CacheFile, CacheHash));
        TSharedPtr<const FTourTiles> LoadedTiles = TourContactSim::LoadTilesFromCacheForTest(
            CacheFile, CacheHash, Fig8Route, Fig8Survey, nullptr);
        if (TestTrue(TEXT("Load Figure-8 FTourTiles v2 cache"), LoadedTiles.IsValid()))
        {
            FString Diff;
            TestTrue(FString::Printf(TEXT("Figure-8 FTourTiles v2 cache bit-identical: %s"), *Diff),
                TourContactSim::CompareTilesBitIdenticalForTest(*Fig8Tiles, *LoadedTiles, Diff));
            TestEqual(TEXT("Loaded Figure-8 cache preserves exact MultiDeckCells count"),
                TourContactSim::GetTilesMultiDeckCellCountForTest(*LoadedTiles), MultiDeckCount);
        }
    }

    // =========================================================================
    // 3. Camera Underpass Soffit Ceiling Clamp
    // =========================================================================
    {
        const TourCircuit::FCrossoverZone& Cross = Fig8Survey->Crossover;
        const double ExpectedCeilingCm = Fig8SoffitZCm - FTourChaseCamera::UnderpassSoffitMarginCm; // 1725.0 cm

        // Extreme free-orbit camera inside underpass AABB -> clamped to SoffitZ - 45 cm.
        FVector HighUnderCam(100.0, -150.0, 1890.0);
        TestTrue(TEXT("Extreme camera height inside underpass AABB is clamped"),
            FTourChaseCamera::ClampBridgeSoffitCeiling(Cross, UnderpassM, HighUnderCam));
        TestTrue(TEXT("Clamped camera Z equals OverpassSoffitZCm - 45 cm"),
            FMath::IsNearlyEqual(HighUnderCam.Z, ExpectedCeilingCm, 1.e-6));

        // Normal Far Chase camera inside underpass (Z_gnd = 3.55 m -> 1505 cm < 1725 cm) -> untouched.
        FVector NormalUnderCam(0.0, 0.0, Fig8UnderpassZCm + 355.0);
        const double OrigNormalZ = NormalUnderCam.Z;
        TestFalse(TEXT("Normal chase camera inside underpass is untouched"),
            FTourChaseCamera::ClampBridgeSoffitCeiling(Cross, UnderpassM, NormalUnderCam));
        TestEqual(TEXT("Normal underpass camera Z unchanged"), NormalUnderCam.Z, OrigNormalZ);

        // Overpass car camera (Z = 1870 + 355 = 2225 cm) -> untouched!
        FVector OverpassCam(0.0, 0.0, Fig8OverpassZCm + 355.0);
        const double OrigOverZ = OverpassCam.Z;
        TestFalse(TEXT("Overpass camera is never clamped by underpass ceiling"),
            FTourChaseCamera::ClampBridgeSoffitCeiling(Cross, OverpassM, OverpassCam));
        TestEqual(TEXT("Overpass camera Z unchanged"), OverpassCam.Z, OrigOverZ);

        // Camera outside crossover XY AABB -> untouched!
        FVector OutsideAabbCam(Fig8CrossAabbHalfCm + 500.0, 0.0, 2200.0);
        const double OrigOutZ = OutsideAabbCam.Z;
        TestFalse(TEXT("Camera outside crossover AABB is untouched"),
            FTourChaseCamera::ClampBridgeSoffitCeiling(Cross, UnderpassM, OutsideAabbCam));
        TestEqual(TEXT("Outside-AABB camera Z unchanged"), OutsideAabbCam.Z, OrigOutZ);
    }

    // =========================================================================
    // 4. Audio Underpass Reverb Boost Hook & Figure-8 zh-CN Localization
    // =========================================================================
    {
        TourSound::FVoice Voice(48000.f);
        TourSound::FFrame Frame;
        Frame.Profile = TourSound::EVehicleProfile::GT3_V10;
        Frame.Rpm = 5200.f;
        Frame.SpeedKph = 180.f;
        Frame.Throttle = 0.8f;
        Frame.Gear = 4;
        Frame.Master = 1.f;
        Frame.Engine = 1.f;
        Frame.Ambience = 1.f;
        Frame.UnderpassReverbBoost = 0.f;

        TArray<float> Stereo;
        Stereo.SetNumZeroed(4800 * 2); // 0.1 s blocks
        Voice.Render(Frame, Stereo.GetData(), 4800);
        const float BaselineWet = Voice.GetReflectWet();

        Frame.UnderpassReverbBoost = TourSound::UnderpassReverbBoostMax;
        for (int32 Block = 0; Block < 10; ++Block) // 1.0 s >> 0.15 s tau -> converges to +0.25
        {
            Voice.Render(Frame, Stereo.GetData(), 4800);
        }
        const float BoostedWet = Voice.GetReflectWet();
        TestTrue(FString::Printf(TEXT("Underpass reverb hook adds +0.25 wet (base=%.3f, boosted=%.3f)"),
            BaselineWet, BoostedWet),
            FMath::IsNearlyEqual(BoostedWet - BaselineWet, TourSound::UnderpassReverbBoostMax, 0.01f));

        const ETourLanguage PrevLang = TourLoc::GetLanguage();
        TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
        TourMenu::FTrackEntry Fig8TrackEntry;
        Fig8TrackEntry.Direction = TEXT("Figure-8");
        TestEqual(TEXT("Figure-8 direction localizes to zh-CN 8字形"),
            TourMenu::LocalizedTrackDirection(Fig8TrackEntry), FString(TEXT("8\u5B57\u5F62")));
        TourLoc::SetLanguage(PrevLang);
    }

    // =========================================================================
    // 5. Silverstone GP & Spa-Francorchamps Zero-Regression Invariant:
    //    MultiDeckCells.Num() == 0 AND 100% Bit-Identical Parity vs Linear Scan
    // =========================================================================
    for (TourTrackRegistry::ETourCircuitId CircuitId : {
        TourTrackRegistry::ETourCircuitId::SilverstoneGP,
        TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
        TourTrackRegistry::ETourCircuitId::MonzaGP})
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        TestFalse(FString::Printf(TEXT("%s has Crossover.bActive == false"),
            *TourTrackRegistry::ById(CircuitId).TrackId.ToString()), Survey->Crossover.bActive);

        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);
        TourContactGeometry::FTriangleField Field;
        BuildCorridorTriangleField(*Survey, Field, /*StepSamples=*/4);

        TSharedPtr<const FTourTiles> FastTiles = TourContactSim::CreateTilesFromFieldForTest(
            Field, Route, Survey, nullptr, /*bUseReferenceLinearScan=*/false);
        TSharedPtr<const FTourTiles> RefTiles = TourContactSim::CreateTilesFromFieldForTest(
            Field, Route, Survey, nullptr, /*bUseReferenceLinearScan=*/true);

        if (TestTrue(TEXT("Existing track FTourTiles built"), FastTiles.IsValid() && RefTiles.IsValid()))
        {
            const int32 ExistingMultiDeck = TourContactSim::GetTilesMultiDeckCellCountForTest(*FastTiles);
            TestEqual(FString::Printf(TEXT("%s has 0 MultiDeckCells"),
                *TourTrackRegistry::ById(CircuitId).TrackId.ToString()), ExistingMultiDeck, 0);

            FString Diff;
            TestTrue(FString::Printf(TEXT("%s FTourTiles 100%% bit-identical regression check: %s"),
                *TourTrackRegistry::ById(CircuitId).TrackId.ToString(), *Diff),
                TourContactSim::CompareTilesBitIdenticalForTest(*RefTiles, *FastTiles, Diff));
        }
    }

    return !HasAnyErrors();
}
#endif
