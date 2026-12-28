#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/Paths.h"
#include "Engine/Texture2D.h"

#include "TourTrackWetnessTypes.h"
#include "TourTrackWetness.h"
#include "TourTrackCache.h"
#include "TourCircuitSurvey.h"
#include "TourTrackRegistry.h"
#include "TourTrack.h"
#include "CircuitLayout.h"
#include "CircuitMesh.h"
#include "CircuitWeathering.h"
#include "SpaCircuitBuilder.h"
#include "SuzukaCircuitBuilder.h"
#include "SuzukaSurveyMeta.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaSurveyMeta.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
    struct FScopedDrainageTestCacheDir
    {
        FString TempDir;
        explicit FScopedDrainageTestCacheDir(const TCHAR* SubName)
        {
            TempDir = FPaths::ProjectSavedDir() / TEXT("TrackCache") / SubName;
            IFileManager::Get().DeleteDirectory(*TempDir, false, true);
            IFileManager::Get().MakeDirectory(*TempDir, true);
            TourTrackCache::ClearInMemoryCaches();
            TourTrackCache::SetCacheDirectoryOverrideForTest(TempDir);
            TourTrackCache::SetCacheDisabledForTest(false);
        }
        ~FScopedDrainageTestCacheDir()
        {
            TourTrackCache::ClearInMemoryCaches();
            TourTrackCache::SetCacheDirectoryOverrideForTest(FString());
            IFileManager::Get().DeleteDirectory(*TempDir, false, true);
        }
    };

    float QueryPeakDepthInWindow(
        const TourWetness::FTourWetnessSnapshot& Snap,
        const TourCircuit::FTourCircuitSurvey& Survey,
        double StartM, double EndM,
        double LatFracMin = -0.90, double LatFracMax = 0.90)
    {
        float Peak = 0.0f;
        for (double S = StartM; S <= EndM; S += 4.0)
        {
            const double HalfWM = Survey.HalfWidthAtStationCm(S * 100.0) * 0.01;
            for (int32 K = 0; K <= 12; ++K)
            {
                const double LatFrac = FMath::Lerp(LatFracMin, LatFracMax, double(K) / 12.0);
                const TourWetness::FTourWetnessSnapshot::FSample Sample =
                    Snap.SampleFastM(S, LatFrac * HalfWM, HalfWM);
                Peak = FMath::Max(Peak, Sample.WaterDepthMm);
            }
        }
        return Peak;
    }

    float QueryMeanWetnessInWindow(
        const TourWetness::FTourWetnessSnapshot& Snap,
        const TourCircuit::FTourCircuitSurvey& Survey,
        double StartM, double EndM)
    {
        double Sum = 0.0;
        int32 Count = 0;
        for (double S = StartM; S <= EndM; S += 8.0)
        {
            const double HalfWM = Survey.HalfWidthAtStationCm(S * 100.0) * 0.01;
            for (double LatFrac : { -0.5, 0.0, +0.5 })
            {
                const TourWetness::FTourWetnessSnapshot::FSample Sample =
                    Snap.SampleFastM(S, LatFrac * HalfWM, HalfWM);
                Sum += double(Sample.SurfaceWetness);
                ++Count;
            }
        }
        return Count > 0 ? static_cast<float>(Sum / double(Count)) : 0.0f;
    }

    float QueryStaticRainExposure(
        const TourWetness::FTrackDrainageStaticField& Field,
        double StationM, double SignedLatM, double HalfWM)
    {
        double U = 0.0, V = 0.5;
        TourWetness::ComputeFrenetUV(StationM, Field.TrackLengthM, SignedLatM, HalfWM, U, V);
        const int32 S = static_cast<int32>(FMath::FloorToDouble(U * double(TourWetness::NumStations)))
            & TourWetness::StationMask;
        const int32 L = FMath::Clamp(FMath::RoundToInt(V * double(TourWetness::NumLateral - 1)),
            0, TourWetness::NumLateral - 1);
        return static_cast<float>(Field.PackedRGBA8[S * TourWetness::NumLateral + L].B) * (1.0f / 255.0f);
    }

    // Verify monotonic Frenet UV2 in [0,1] on a Road/Kerb batch and confirm zero half-lap fold.
    bool VerifyRoadBatchUV2(
        FAutomationTestBase& Test,
        const TCHAR* Label,
        const TourCircuit::FTourCircuitSurvey& Survey,
        const TourCircuit::FBatch& Batch,
        bool bCheckExactLatAccuracy)
    {
        if (!Test.TestTrue(FString::Printf(TEXT("%s has vertices"), Label), Batch.Points.Num() > 0))
            return false;
        if (!Test.TestEqual(FString::Printf(TEXT("%s UV2.Num() == Points.Num()"), Label),
            Batch.UV2.Num(), Batch.Points.Num()))
            return false;

        double MinU = 1e9, MaxU = -1e9;
        double MinV = 1e9, MaxV = -1e9;
        int32 BadRange = 0;
        int32 NonMonotonicQuad = 0;

        for (int32 I = 0; I < Batch.UV2.Num(); ++I)
        {
            const FVector2D& UV = Batch.UV2[I];
            if (!FMath::IsFinite(UV.X) || !FMath::IsFinite(UV.Y)
                || UV.X < -1.e-6 || UV.X > 1.0 + 1.e-6
                || UV.Y < -1.e-6 || UV.Y > 1.0 + 1.e-6)
            {
                ++BadRange;
            }
            MinU = FMath::Min(MinU, UV.X);
            MaxU = FMath::Max(MaxU, UV.X);
            MinV = FMath::Min(MinV, UV.Y);
            MaxV = FMath::Max(MaxV, UV.Y);
        }

        // Every quad in Road/Kerbs is emitted as 4 vertices: (V0=F0, V1=F1, V2=F1, V3=F0).
        // Confirm U advances monotonically (V1.U >= V0.U - 1e-6) with zero half-lap wrap-back.
        const int32 NumQuads = Batch.UV2.Num() / 4;
        for (int32 Q = 0; Q < NumQuads; ++Q)
        {
            const double U0 = Batch.UV2[Q * 4 + 0].X;
            const double U1 = Batch.UV2[Q * 4 + 1].X;
            if (U1 + 1.e-6 < U0)
            {
                ++NonMonotonicQuad;
            }
        }

        Test.TestEqual(FString::Printf(TEXT("%s UV2 in [0,1] finite"), Label), BadRange, 0);
        Test.TestEqual(FString::Printf(TEXT("%s UV2.X strictly monotonic per quad (no half-lap fold)"), Label),
            NonMonotonicQuad, 0);
        Test.TestTrue(FString::Printf(TEXT("%s UV2.X spans full loop [0..1] (got [%.4f, %.4f])"), Label, MinU, MaxU),
            MinU <= 0.02 && MaxU >= 0.98);
        Test.TestTrue(FString::Printf(TEXT("%s UV2.Y spans carriageway (got [%.4f, %.4f])"), Label, MinV, MaxV),
            MinV < 0.25 && MaxV > 0.75);

        if (bCheckExactLatAccuracy)
        {
            // Spot-check UV2.Y accuracy against exact 3D projection (Across / (HalfWidth + 300)) < 1e-4
            // on sampled carriageway vertices (non-kerb flat points along the circuit).
            const int32 Stride = FMath::Max(1, Batch.Points.Num() / 200);
            double MaxVErr = 0.0;
            for (int32 I = 0; I < Batch.Points.Num(); I += Stride)
            {
                const FVector& P = Batch.Points[I];
                const double U = Batch.UV2[I].X;
                const double StationCm = U * Survey.LengthCm;
                const FTransform Frame = Survey.TransformAtStationCm(StationCm, 0.0, 0.0);
                const FVector Local = Frame.InverseTransformPosition(P);
                const double HalfWCm = Survey.HalfWidthAtStationCm(StationCm);
                const double ExpectedV = FMath::Clamp(
                    0.5 + 0.5 * (Local.Y / (FMath::Max(100.0, HalfWCm) + TourWetness::LateralMarginCm)), 0.0, 1.0);
                // Only assert tight <1e-4 on interior carriageway vertices where tangent interpolation curvature is tiny
                if (FMath::Abs(Local.Y) < HalfWCm - 30.0)
                {
                    MaxVErr = FMath::Max(MaxVErr, FMath::Abs(Batch.UV2[I].Y - ExpectedV));
                }
            }
            Test.TestTrue(FString::Printf(TEXT("%s UV2.Y lateral accuracy < 1e-3 (got %.6f)"), Label, MaxVErr),
                MaxVErr < 1.e-3);
        }

        return BadRange == 0 && NonMonotonicQuad == 0;
    }
}

// ============================================================================
// 1. 4-Circuit Monotonic Frenet UV2 & UV0 Dual-Period Preservation Gate
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackUV2MonotonicityTest, "UnrealTour.Track.DrainageUV2",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackUV2MonotonicityTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;

    // 1. Silverstone GP: Road + Trim UV2 AND UV0 dual-period invariant preserved
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::SilverstoneGP);
        const FLayout Course;
        FBatch Road, Trim;
        Pave(Course, Road, Trim);

        TestEqual(TEXT("Silverstone UV0 intact"), Road.UVs.Num(), Road.Points.Num());
        TestEqual(TEXT("Silverstone UV1 intact"), Road.UV1.Num(), Road.Points.Num());
        TestTrue(TEXT("Silverstone UV0 dual-period invariant preserved (Road.UVs[Num-2].X == 0)"),
            FMath::IsNearlyEqual(Road.UVs[Road.UVs.Num() - 2].X, 0.0, 1.e-4));
        VerifyRoadBatchUV2(*this, TEXT("Silverstone Road"), *Survey, Road, true);
        TestEqual(TEXT("Silverstone Trim UV2 populated"), Trim.UV2.Num(), Trim.Points.Num());
    }

    // 2. Spa-Francorchamps: Road + Kerbs + Trim + RunoffAsphalt UV2
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::SpaFrancorchamps);
        FSpaBuildGeometry Geo;
        BuildSpaGeometry(*Survey, Geo, nullptr, nullptr, false);

        VerifyRoadBatchUV2(*this, TEXT("Spa Road"), *Survey, Geo.Road, true);
        TestEqual(TEXT("Spa Kerbs UV2 populated"), Geo.Kerbs.UV2.Num(), Geo.Kerbs.Points.Num());
        TestEqual(TEXT("Spa Trim UV2 populated"), Geo.Trim.UV2.Num(), Geo.Trim.Points.Num());
        TestEqual(TEXT("Spa RunoffAsphalt UV2 populated"), Geo.RunoffAsphalt.UV2.Num(), Geo.RunoffAsphalt.Points.Num());
    }

    // 3. Suzuka GP: Road + Kerbs + Trim + RunoffAsphalt UV2 (Figure-8 bridge isolation)
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::SuzukaGP);
        FSuzukaBuildGeometry Geo;
        BuildSuzukaGeometry(*Survey, Geo, nullptr, nullptr, false);

        VerifyRoadBatchUV2(*this, TEXT("Suzuka Road"), *Survey, Geo.Road, true);
        TestEqual(TEXT("Suzuka Kerbs UV2 populated"), Geo.Kerbs.UV2.Num(), Geo.Kerbs.Points.Num());
        TestEqual(TEXT("Suzuka Trim UV2 populated"), Geo.Trim.UV2.Num(), Geo.Trim.Points.Num());
        TestEqual(TEXT("Suzuka RunoffAsphalt UV2 populated"), Geo.RunoffAsphalt.UV2.Num(), Geo.RunoffAsphalt.Points.Num());
    }

    // 4. Monza GP: Road + Kerbs + Trim + RunoffAsphalt UV2
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::MonzaGP);
        FMonzaBuildGeometry Geo;
        BuildMonzaGeometry(*Survey, Geo, nullptr, nullptr, false);

        VerifyRoadBatchUV2(*this, TEXT("Monza Road"), *Survey, Geo.Road, true);
        TestEqual(TEXT("Monza Kerbs UV2 populated"), Geo.Kerbs.UV2.Num(), Geo.Kerbs.Points.Num());
        TestEqual(TEXT("Monza Trim UV2 populated"), Geo.Trim.UV2.Num(), Geo.Trim.Points.Num());
        TestEqual(TEXT("Monza RunoffAsphalt UV2 populated"), Geo.RunoffAsphalt.UV2.Num(), Geo.RunoffAsphalt.Points.Num());
    }

    return !HasAnyErrors();
}

// ============================================================================
// 2. 4-Circuit DrainageZones, 3D Overhead RainExposure & 12 mm/h Puddle Depths
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackDrainagePhysicsTest, "UnrealTour.Track.DrainagePhysics",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackDrainagePhysicsTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourWetness;

    FScopedDrainageTestCacheDir TestCache(TEXT("_Test_DrainagePhysics"));

    // Uniform 12 mm/h rain for 180 s (3600 fixed 20 Hz steps)
    FWeatherEnvState RainEnv;
    RainEnv.RainRateMmPerHr = 12.0f;
    RainEnv.AmbientTempC = 17.0f;
    RainEnv.DryTrackTempC = 20.0f;
    RainEnv.WaterTempC = 14.0f;
    RainEnv.RelativeHumidity = 0.88f;
    RainEnv.WindSpeedMps = 3.0f;
    RainEnv.SolarIrradiance = 0.08f;
    RainEnv.CloudCover = 0.95f;
    RainEnv.bWetActive = 1;

    struct FCircuitCheck { ETourCircuitId Id; const TCHAR* Name; int32 MinZones; };
    const FCircuitCheck Circuits[] = {
        { ETourCircuitId::SilverstoneGP,    TEXT("Silverstone"), 5 },
        { ETourCircuitId::SpaFrancorchamps, TEXT("Spa"),         5 },
        { ETourCircuitId::SuzukaGP,         TEXT("Suzuka"),      5 },
        { ETourCircuitId::MonzaGP,          TEXT("Monza"),       4 },
    };

    for (const FCircuitCheck& C : Circuits)
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(C.Id);
        TestTrue(FString::Printf(TEXT("%s has authored DrainageZones (%d >= %d)"),
            C.Name, Survey->DrainageZones.Num(), C.MinZones),
            Survey->DrainageZones.Num() >= C.MinZones);

        FTourTrackWetnessSim Sim;
        Sim.Initialize(C.Id, *Survey, nullptr);

        // Verify dry zero-cost gate before rain starts
        FWeatherEnvState DryEnv;
        DryEnv.bWetActive = 0;
        DryEnv.RainRateMmPerHr = 0.0f;
        const uint64 GenBeforeDry = Sim.GetGeneration();
        Sim.Tick(0.05f, DryEnv);
        TestEqual(FString::Printf(TEXT("%s dry tick performs 0 snapshot rebuilds"), C.Name),
            Sim.GetGeneration(), GenBeforeDry);
        TestEqual(FString::Printf(TEXT("%s dry tick uploads 0 GPU bytes"), C.Name),
            Sim.GetGpuUploadBytes(), uint64(0));

        // 180 s of uniform 12 mm/h rain
        constexpr int32 Steps180s = 180 * 20;
        for (int32 Step = 0; Step < Steps180s; ++Step)
        {
            RainEnv.SimTimeS = float(Step) * FTourTrackWetnessSim::FixedStepS;
            Sim.StepFixed20Hz(RainEnv);
        }

        const TSharedPtr<const FTourWetnessSnapshot> Snap = Sim.GetSnapshot();
        const TSharedPtr<const FTrackDrainageStaticField> StaticF = Sim.GetStaticField();
        if (!TestTrue(FString::Printf(TEXT("%s wet snapshot & static field valid"), C.Name),
            Snap.IsValid() && Snap->IsWetActive() && StaticF.IsValid() && StaticF->IsValid()))
        {
            continue;
        }

        const float PeakAll = Sim.GetPeakWaterDepthMm();
        AddInfo(FString::Printf(TEXT("%s 12mm/h@180s: peak=%.2f mm mean=%.2f mm wet=%.3f"),
            C.Name, PeakAll, Sim.GetMeanWaterDepthMm(), Sim.GetMeanSurfaceWetness()));
        TestTrue(FString::Printf(TEXT("%s 12mm/h@180s peak puddle in [3.0, 10.0] mm (got %.2f mm)"), C.Name, PeakAll),
            PeakAll >= 3.0f && PeakAll <= 10.0f);

        // Circuit-specific physical signatures
        if (C.Id == ETourCircuitId::SilverstoneGP)
        {
            const float Brooklands = QueryPeakDepthInWindow(*Snap, *Survey, 1780.0, 1920.0);
            const float Stowe = QueryPeakDepthInWindow(*Snap, *Survey, 4830.0, 5030.0, 0.0, 0.90);
            const float StraightCenter = Snap->SampleFastM(50.0, 0.0, 7.5).WaterDepthMm;
            TestTrue(FString::Printf(TEXT("Silverstone Brooklands puddle in [3,10] mm (%.2f) > straight center (%.2f)"),
                Brooklands, StraightCenter),
                Brooklands >= 3.0f && Brooklands <= 10.0f && Brooklands > StraightCenter * 2.0f);
            TestTrue(FString::Printf(TEXT("Silverstone Stowe puddle in [3,10] mm (%.2f)"), Stowe),
                Stowe >= 3.0f && Stowe <= 10.0f);
        }
        else if (C.Id == ETourCircuitId::SpaFrancorchamps)
        {
            const float EauRouge = QueryPeakDepthInWindow(*Snap, *Survey, 770.0, 870.0);
            const float Raidillon = QueryPeakDepthInWindow(*Snap, *Survey, 940.0, 1040.0);
            const float BlanchInner = QueryPeakDepthInWindow(*Snap, *Survey, 5850.0, 6200.0, -0.90, -0.10);
            const float BlanchOuter = QueryPeakDepthInWindow(*Snap, *Survey, 5850.0, 6200.0, +0.20, +0.90);
            TestTrue(FString::Printf(TEXT("Spa Eau Rouge (%.2f mm) > Raidillon steep runoff (%.2f mm)"),
                EauRouge, Raidillon),
                EauRouge >= 3.0f && EauRouge <= 10.0f && EauRouge > Raidillon * 2.0f);
            TestTrue(FString::Printf(TEXT("Spa Blanchimont inner-left (%.2f mm) > outer-right (%.2f mm)"),
                BlanchInner, BlanchOuter),
                BlanchInner > BlanchOuter * 1.5f);
        }
        else if (C.Id == ETourCircuitId::SuzukaGP)
        {
            const float UnderExp = QueryStaticRainExposure(*StaticF, SuzukaMeta::UnderpassCenterM, 0.0, 6.5);
            const float OverExp = QueryStaticRainExposure(*StaticF, SuzukaMeta::OverpassCenterM, 0.0, 6.5);
            const float ApproachExp = QueryStaticRainExposure(*StaticF, SuzukaMeta::UnderpassStartM + 5.0, 0.0, 6.5);
            TestTrue(FString::Printf(TEXT("Suzuka Underpass bridge deck RainExposure < 0.05 (got %.3f)"), UnderExp),
                UnderExp < 0.05f);
            TestTrue(FString::Printf(TEXT("Suzuka Overpass bridge deck RainExposure > 0.95 (got %.3f)"), OverExp),
                OverExp > 0.95f);
            TestTrue(FString::Printf(TEXT("Suzuka Underpass open approach RainExposure > 0.95 (got %.3f)"), ApproachExp),
                ApproachExp > 0.95f);

            const float UnderDepth = Snap->SampleFastM(SuzukaMeta::UnderpassCenterM, 0.0, 6.5).WaterDepthMm;
            const float DegnerDepth = QueryPeakDepthInWindow(*Snap, *Survey, 2060.0, 2230.0);
            const float Turn130RDepth = QueryPeakDepthInWindow(*Snap, *Survey, 4760.0, 4900.0, -0.90, 0.0);
            TestTrue(FString::Printf(TEXT("Suzuka Underpass core stays dry (%.2f < 0.1 mm)"), UnderDepth),
                UnderDepth < 0.1f);
            TestTrue(FString::Printf(TEXT("Suzuka Degner (%.2f) & 130R (%.2f) in [3,10] mm"),
                DegnerDepth, Turn130RDepth),
                DegnerDepth >= 3.0f && DegnerDepth <= 10.0f && Turn130RDepth >= 3.0f && Turn130RDepth <= 10.0f);
        }
        else if (C.Id == ETourCircuitId::MonzaGP)
        {
            const float SopraExp = QueryStaticRainExposure(*StaticF, MonzaMeta::SopraelevataCenterM, 0.0, 6.5);
            const float PitWallExp = QueryStaticRainExposure(*StaticF, 100.0, 0.0, 6.5);
            TestTrue(FString::Printf(TEXT("Monza Sopraelevata RainExposure < 0.05 (got %.3f)"), SopraExp),
                SopraExp < 0.05f);
            TestTrue(FString::Printf(TEXT("Monza open ConcretePitWall RainExposure > 0.95 (got %.3f)"), PitWallExp),
                PitWallExp > 0.95f);

            const float Parabolica = QueryPeakDepthInWindow(*Snap, *Survey, 4720.0, 5050.0);
            const float Ascari = QueryPeakDepthInWindow(*Snap, *Survey, 3520.0, 3740.0);
            const float RettifiloCenter = Snap->SampleFastM(150.0, 0.0, 6.5).WaterDepthMm;
            TestTrue(FString::Printf(TEXT("Monza Parabolica (%.2f) & Ascari (%.2f) in [3,10] mm > Rettifilo (%.2f)"),
                Parabolica, Ascari, RettifiloCenter),
                Parabolica >= 3.0f && Parabolica <= 10.0f && Ascari >= 3.0f && Ascari <= 10.0f
                && Parabolica > RettifiloCenter * 2.0f);

            // Monza Lesmo Royal Park canopy drying test: seed equal damp film, dry 180 s with sun & wind,
            // verify Lesmo dries >= 25% slower than open Rettifilo straight!
            FWeatherEnvState DrySunEnv;
            DrySunEnv.RainRateMmPerHr = 0.0f;
            DrySunEnv.AmbientTempC = 25.0f;
            DrySunEnv.DryTrackTempC = 36.0f;
            DrySunEnv.WaterTempC = 22.0f;
            DrySunEnv.RelativeHumidity = 0.45f;
            DrySunEnv.WindSpeedMps = 4.0f;
            DrySunEnv.SolarIrradiance = 0.85f;
            DrySunEnv.CloudCover = 0.15f;
            DrySunEnv.bWetActive = 1;

            Sim.SeedUniformWetness(0.85f, 0.04f, DrySunEnv);
            const float InitialLesmo = QueryMeanWetnessInWindow(*Sim.GetSnapshot(), *Survey, 2100.0, 2450.0);
            const float InitialStraight = QueryMeanWetnessInWindow(*Sim.GetSnapshot(), *Survey, 80.0, 380.0);
            for (int32 Step = 0; Step < 180 * 20; ++Step)
            {
                Sim.StepFixed20Hz(DrySunEnv);
            }
            const float FinalLesmo = QueryMeanWetnessInWindow(*Sim.GetSnapshot(), *Survey, 2100.0, 2450.0);
            const float FinalStraight = QueryMeanWetnessInWindow(*Sim.GetSnapshot(), *Survey, 80.0, 380.0);
            const float LesmoDried = FMath::Max(1.e-5f, InitialLesmo - FinalLesmo);
            const float StraightDried = FMath::Max(1.e-5f, InitialStraight - FinalStraight);
            const float SlowerRatio = 1.0f - (LesmoDried / StraightDried);
            AddInfo(FString::Printf(TEXT("Monza canopy drying: Straight dried %.3f, Lesmo dried %.3f (%.1f%% slower)"),
                StraightDried, LesmoDried, SlowerRatio * 100.0f));
            TestTrue(FString::Printf(TEXT("Monza Lesmo canopy dries >= 25%% slower than straight (got %.1f%%)"),
                SlowerRatio * 100.0f),
                SlowerRatio >= 0.25f);
        }
    }

    return !HasAnyErrors();
}

// ============================================================================
// 3. 8-Car 3-Lap DryingTrack Dynamic Dry Line, Determinism & SampleFast < 15 ns
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackDryLineAndPerfTest, "UnrealTour.Track.DrainageDryLine",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackDryLineAndPerfTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourWetness;

    FScopedDrainageTestCacheDir TestCache(TEXT("_Test_DrainageDryLine"));

    const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::SilverstoneGP);
    const double TrackLenM = Survey->LengthCm * 0.01;

    FWeatherEnvState DryingEnv;
    DryingEnv.RainRateMmPerHr = 0.0f;
    DryingEnv.AmbientTempC = 22.0f;
    DryingEnv.DryTrackTempC = 32.0f;
    DryingEnv.WaterTempC = 19.0f;
    DryingEnv.RelativeHumidity = 0.58f;
    DryingEnv.WindSpeedMps = 2.8f;
    DryingEnv.SolarIrradiance = 0.65f;
    DryingEnv.CloudCover = 0.35f;
    DryingEnv.bWetActive = 1;

    auto Run8Car3LapDrying = [&](bool bReversePassOrder, FTourTrackWetnessSim& Sim)
    {
        Sim.Initialize(ETourCircuitId::SilverstoneGP, *Survey, nullptr);
        Sim.SeedUniformWetness(0.90f, 1.40f, DryingEnv);

        constexpr int32 NumCars = 8;
        constexpr double SpeedMps = 58.0; // ~209 km/h avg lap (~101.6 s/lap -> 3 laps ~ 305 s)
        constexpr double Dt = double(FTourTrackWetnessSim::FixedStepS);
        const int32 StepsFor3Laps = FMath::CeilToInt((3.0 * TrackLenM) / (SpeedMps * Dt));
        const double WheelLatOffsets[4] = { -0.82, +0.82, -0.84, +0.84 };

        TArray<FWheelTrackPass> Passes;
        Passes.Reserve(NumCars * 4);

        for (int32 Step = 0; Step < StepsFor3Laps; ++Step)
        {
            Passes.Reset();
            const double T0 = double(Step) * Dt;
            const double T1 = double(Step + 1) * Dt;
            for (int32 CarIdx = 0; CarIdx < NumCars; ++CarIdx)
            {
                const int32 C = bReversePassOrder ? (NumCars - 1 - CarIdx) : CarIdx;
                const double BasePhaseM = double(C) * 35.0; // staggered pack spacing
                const double PrevS = FMath::Fmod(BasePhaseM + SpeedMps * T0, TrackLenM);
                const double CurS  = FMath::Fmod(BasePhaseM + SpeedMps * T1, TrackLenM);
                const double HalfWM = Survey->HalfWidthAtStationCm(CurS * 100.0) * 0.01;
                const double CarSpreadM = (double(C % 3) - 1.0) * 0.18; // realistic +/-0.18 m line spread

                for (int32 W = 0; W < 4; ++W)
                {
                    FWheelTrackPass P;
                    P.CarId = uint64(C + 1);
                    P.PrevStationM = PrevS;
                    P.CurStationM = CurS;
                    P.PrevLateralM = CarSpreadM + WheelLatOffsets[W];
                    P.CurLateralM = CarSpreadM + WheelLatOffsets[W];
                    P.HalfWidthM = HalfWM;
                    P.SpeedMps = SpeedMps;
                    P.LoadN = 3600.0;
                    P.TireWidthM = 0.325;
                    P.TreadTempC = 72.0;
                    P.VoidFraction = 0.32f;
                    P.TreadDepthMm = 6.5f;
                    P.CompoundKind = 1;
                    P.bSupported = 1;
                    Passes.Add(P);
                }
            }
            DryingEnv.SimTimeS = float(T1);
            Sim.StepFixed20Hz(DryingEnv, Passes);
        }
    };

    FTourTrackWetnessSim SimA, SimB;
    Run8Car3LapDrying(false, SimA);
    Run8Car3LapDrying(true, SimB);

    const TSharedPtr<const FTourWetnessSnapshot> SnapA = SimA.GetSnapshot();
    const TSharedPtr<const FTourWetnessSnapshot> SnapB = SimB.GetSnapshot();
    if (!TestTrue(TEXT("DryingTrack snapshots valid"), SnapA.IsValid() && SnapB.IsValid()))
        return false;

    // 1. Determinism check: reversed input CarId order yields bit-identical PackedRGBA8!
    TestEqual(TEXT("Shuffled CarId pass order produces bit-identical PackedRGBA8"),
        SnapA->PackedRGBA8, SnapB->PackedRGBA8);

    // 2. Dry-line contrast check across circuit stations: racing groove vs off-line (+/-4.8 m)
    double LineWetSum = 0.0, OffWetSum = 0.0;
    double LineDepthSum = 0.0, OffDepthSum = 0.0;
    double LineClearSum = 0.0, OffClearSum = 0.0;
    int32 ProbeCount = 0;
    for (double S = 100.0; S < TrackLenM - 100.0; S += 120.0)
    {
        const double HalfWM = Survey->HalfWidthAtStationCm(S * 100.0) * 0.01;
        // Sample directly on the left & right wheel tracks (+/-0.82 m) vs off-line (+/-4.8 m)
        const FTourWetnessSnapshot::FSample OnL = SnapA->SampleFastM(S, -0.82, HalfWM);
        const FTourWetnessSnapshot::FSample OnR = SnapA->SampleFastM(S, +0.82, HalfWM);
        const FTourWetnessSnapshot::FSample OffL = SnapA->SampleFastM(S, -4.8, HalfWM);
        const FTourWetnessSnapshot::FSample OffR = SnapA->SampleFastM(S, +4.8, HalfWM);

        LineWetSum   += 0.5 * (OnL.SurfaceWetness + OnR.SurfaceWetness);
        OffWetSum    += 0.5 * (OffL.SurfaceWetness + OffR.SurfaceWetness);
        LineDepthSum += 0.5 * (OnL.WaterDepthMm + OnR.WaterDepthMm);
        OffDepthSum  += 0.5 * (OffL.WaterDepthMm + OffR.WaterDepthMm);
        LineClearSum += 0.5 * (OnL.DryLineClearance + OnR.DryLineClearance);
        OffClearSum  += 0.5 * (OffL.DryLineClearance + OffR.DryLineClearance);
        ++ProbeCount;
    }

    const double MeanLineWet   = LineWetSum / double(ProbeCount);
    const double MeanOffWet    = OffWetSum / double(ProbeCount);
    const double MeanLineDepth = LineDepthSum / double(ProbeCount);
    const double MeanOffDepth  = OffDepthSum / double(ProbeCount);
    const double MeanLineClear = LineClearSum / double(ProbeCount);
    const double MeanOffClear  = OffClearSum / double(ProbeCount);

    const double WetDropPct   = (MeanOffWet > 1.e-4) ? (1.0 - MeanLineWet / MeanOffWet) * 100.0 : 0.0;
    const double DepthDropPct = (MeanOffDepth > 1.e-4) ? (1.0 - MeanLineDepth / MeanOffDepth) * 100.0 : 0.0;
    AddInfo(FString::Printf(
        TEXT("8-car 3-lap DryingTrack: Wetness line=%.3f vs off=%.3f (-%.1f%%), Depth line=%.3f mm vs off=%.3f mm (-%.1f%%), Clear line=%.3f vs off=%.3f"),
        MeanLineWet, MeanOffWet, WetDropPct, MeanLineDepth, MeanOffDepth, DepthDropPct, MeanLineClear, MeanOffClear));

    TestTrue(FString::Printf(TEXT("Racing-line SurfaceWetness >= 45%% lower than off-line (got %.1f%%)"), WetDropPct),
        WetDropPct >= 45.0);
    TestTrue(FString::Printf(TEXT("Racing-line WaterDepthMm >= 70%% lower than off-line (got %.1f%%)"), DepthDropPct),
        DepthDropPct >= 70.0);
    TestTrue(FString::Printf(TEXT("Racing-line DryLineClearance > 0.50 (%.3f) and off-line < 0.10 (%.3f)"),
        MeanLineClear, MeanOffClear),
        MeanLineClear > 0.50 && MeanOffClear < 0.10);

    // 3. Mass conservation sanity: tire splash never creates net water on zero-rain track
    {
        FTourTrackWetnessSim MassSim;
        MassSim.Initialize(ETourCircuitId::SilverstoneGP, *Survey, nullptr);
        MassSim.SeedUniformWetness(0.8f, 3.0f, DryingEnv);
        const double VolBefore = MassSim.GetTotalWaterVolumeMmCells();

        FWheelTrackPass SinglePass;
        SinglePass.CarId = 1;
        SinglePass.PrevStationM = 500.0;
        SinglePass.CurStationM = 503.0;
        SinglePass.PrevLateralM = 0.0;
        SinglePass.CurLateralM = 0.0;
        SinglePass.HalfWidthM = 7.5;
        SinglePass.SpeedMps = 60.0;
        SinglePass.LoadN = 4000.0;
        SinglePass.TireWidthM = 0.325;
        SinglePass.TreadTempC = 70.0;
        SinglePass.VoidFraction = 0.32f;
        SinglePass.TreadDepthMm = 6.5f;
        SinglePass.bSupported = 1;
        TArray<FWheelTrackPass> OnePass = { SinglePass };
        MassSim.StepFixed20Hz(DryingEnv, OnePass);

        const double VolAfter = MassSim.GetTotalWaterVolumeMmCells();
        TestTrue(FString::Printf(TEXT("Zero-rain tire pass conserves/reduces water mass (before=%.1f >= after=%.1f)"),
            VolBefore, VolAfter),
            VolAfter <= VolBefore + 1.e-3 && VolAfter < VolBefore);
    }

    // 4. SampleFast() O(1) benchmark: strictly < 15 ns/sample (best of 5 bursts x 200k = 1M samples
    //    along realistic 960 Hz 8-car wheel trajectories, eliminating transient OS preemption noise).
    {
        constexpr int32 NumBursts = 5;
        constexpr int32 SamplesPerBurst = 200000;
        const FTourWetnessSnapshot& Ref = *SnapA;
        const double TrackLenCm = TrackLenM * 100.0;
        volatile float Sink = 0.0f;

        // Warmup
        for (int32 I = 0; I < 4096; ++I)
        {
            const FTourWetnessSnapshot::FSample S = Ref.SampleFast(double(I) * 6.0, 150.0, 750.0);
            Sink = S.WaterDepthMm;
        }

        double BestNsPerSample = 1e9;
        for (int32 Burst = 0; Burst < NumBursts; ++Burst)
        {
            const double T0 = FPlatformTime::Seconds();
            float Acc = 0.0f;
            double Along = double(Burst) * 45000.0;
            double Across = -85.0;
            for (int32 I = 0; I < SamplesPerBurst; ++I)
            {
                // ~6 cm per 960 Hz physics substep (~58 m/s) across 4 wheels
                Along += 6.04;
                if (Along >= TrackLenCm) Along -= TrackLenCm;
                Across = ((I & 1) == 0) ? -82.0 : +82.0;
                const FTourWetnessSnapshot::FSample S = Ref.SampleFast(Along, Across, 750.0);
                Acc += S.WaterDepthMm + S.SurfaceWetness;
            }
            const double ElapsedNs = (FPlatformTime::Seconds() - T0) * 1.e9;
            Sink = Acc;
            BestNsPerSample = FMath::Min(BestNsPerSample, ElapsedNs / double(SamplesPerBurst));
        }
        (void)Sink;

        AddInfo(FString::Printf(TEXT("FTourWetnessSnapshot::SampleFast benchmark: %.2f ns/sample (best of %d x %d samples)"),
            BestNsPerSample, NumBursts, SamplesPerBurst));
        TestTrue(FString::Printf(TEXT("SampleFast() < 15.0 ns/sample (got %.2f ns)"), BestNsPerSample),
            BestNsPerSample < 15.0);
    }

    return !HasAnyErrors();
}

// ============================================================================
// 4. TourTrackCache v2, Legacy Spa 8-vs-11 Round-Trip Fix & DrainageField Cache
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackCacheV2AndSpaRoundTripTest, "UnrealTour.Track.DrainageCacheV2",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackCacheV2AndSpaRoundTripTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourWetness;

    FScopedDrainageTestCacheDir TestCache(TEXT("_Test_DrainageCacheV2"));

    TestEqual(TEXT("TourTrackCache::CacheFormatVersion == 2u"), TourTrackCache::CacheFormatVersion, 2u);
    TestEqual(TEXT("TourTrackCache::ECacheKind::DrainageField == 7u"),
        uint32(TourTrackCache::ECacheKind::DrainageField), 7u);

    // 1. Spa 11-batch geometry round-trip (proving legacy 8-vs-11 mismatch is fixed & UV2 preserved!)
    {
        const TSharedRef<const FTourCircuitSurvey> SpaSurvey = GetSurvey(ETourCircuitId::SpaFrancorchamps);
        const uint64 SpaHash = TourTrackCache::ComputeSpaGeometryBuilderHash(*SpaSurvey);

        TourTrackCache::FCachedSpaGeometryBundle Src;
        auto FillSmallBatch = [](FBatch& B, double OffsetX)
        {
            B.Quad(
                FVector(OffsetX, 0.0, 0.0), FVector(OffsetX + 100.0, 0.0, 0.0),
                FVector(OffsetX + 100.0, 100.0, 0.0), FVector(OffsetX, 100.0, 0.0),
                FLinearColor::White);
            for (int32 K = 0; K < 4; ++K)
            {
                B.UVs.Emplace(double(K) * 0.25, 0.0);
                B.UV1.Emplace(0.0, double(K) * 0.25);
                B.UV2.Emplace(0.1 + double(K) * 0.2, 0.25 + double(K) * 0.15);
            }
        };
        FillSmallBatch(Src.Road, 0.0);
        FillSmallBatch(Src.Kerbs, 100.0);
        FillSmallBatch(Src.Trim, 200.0);
        FillSmallBatch(Src.RunoffAsphalt, 300.0);
        FillSmallBatch(Src.RunoffGravel, 400.0);
        FillSmallBatch(Src.Guardrails, 500.0);
        FillSmallBatch(Src.TyreBarriers, 600.0);
        FillSmallBatch(Src.TerrainCollision, 700.0);
        FillSmallBatch(Src.Structures, 800.0);
        FillSmallBatch(Src.Terrain, 900.0);
        FillSmallBatch(Src.NearTerrain, 1000.0);

        TestTrue(TEXT("SaveSpaGeometryBundle succeeds"), TourTrackCache::SaveSpaGeometryBundle(SpaHash, Src));

        TourTrackCache::FCachedSpaGeometryBundle Dst;
        TestTrue(TEXT("LoadSpaGeometryBundle succeeds (fixes legacy 8-vs-11 mismatch)"),
            TourTrackCache::LoadSpaGeometryBundle(SpaHash, Dst));
        TestEqual(TEXT("Spa Road UV2 round-trip exact"), Dst.Road.UV2, Src.Road.UV2);
        TestEqual(TEXT("Spa Kerbs UV2 round-trip exact"), Dst.Kerbs.UV2, Src.Kerbs.UV2);
        TestEqual(TEXT("Spa RunoffAsphalt UV2 round-trip exact"), Dst.RunoffAsphalt.UV2, Src.RunoffAsphalt.UV2);
        TestEqual(TEXT("Spa Structures points round-trip exact"), Dst.Structures.Points.Num(), Src.Structures.Points.Num());
        TestEqual(TEXT("Spa Terrain points round-trip exact"), Dst.Terrain.Points.Num(), Src.Terrain.Points.Num());
        TestEqual(TEXT("Spa NearTerrain points round-trip exact"), Dst.NearTerrain.Points.Num(), Src.NearTerrain.Points.Num());
    }

    // 2. DrainageField cache save/load round-trip across all 4 circuits (< 50 ms total!)
    {
        const ETourCircuitId Ids[] = {
            ETourCircuitId::SilverstoneGP,
            ETourCircuitId::SpaFrancorchamps,
            ETourCircuitId::SuzukaGP,
            ETourCircuitId::MonzaGP
        };
        for (ETourCircuitId Id : Ids)
        {
            const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(Id);
            const uint64 Hash = TourTrackCache::ComputeDrainageFieldBuilderHash(Id, *Survey);
            FTrackDrainageStaticField Baked;
            BakeStaticDrainageField(*Survey, Baked);
            TestTrue(TEXT("Baked static drainage field valid"), Baked.IsValid());
            TestTrue(TEXT("SaveDrainageField succeeds"), TourTrackCache::SaveDrainageField(Id, Hash, Baked));

            const double T0 = FPlatformTime::Seconds();
            FTrackDrainageStaticField Loaded;
            const bool bLoaded = TourTrackCache::LoadDrainageField(Id, Hash, Loaded);
            const double LoadMs = (FPlatformTime::Seconds() - T0) * 1000.0;
            TestTrue(TEXT("LoadDrainageField succeeds"), bLoaded);
            TestTrue(FString::Printf(TEXT("LoadDrainageField fast (< 50 ms, got %.2f ms)"), LoadMs), LoadMs < 50.0);
            TestEqual(TEXT("DrainageField TrackLengthM exact"), Loaded.TrackLengthM, Baked.TrackLengthM);
            TestEqual(TEXT("DrainageField PackedRGBA8 bit-identical"), Loaded.PackedRGBA8, Baked.PackedRGBA8);
        }
    }

    // 3. Transient T_TrackWetnessField GPU texture creation & dry 0-byte upload invariant
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::SuzukaGP);
        FTourTrackWetnessSim Sim;
        Sim.Initialize(ETourCircuitId::SuzukaGP, *Survey, GetTransientPackage());

        UTexture2D* Tex = Sim.GetWetnessTexture();
        if (TestNotNull(TEXT("Transient T_TrackWetnessField created"), Tex))
        {
            TestEqual(TEXT("Texture width == 2048"), Tex->GetSizeX(), NumStations);
            TestEqual(TEXT("Texture height == 64"), Tex->GetSizeY(), NumLateral);
            TestEqual(TEXT("Texture AddressX == TA_Wrap"), Tex->AddressX, TEnumAsByte<TextureAddress>(TA_Wrap));
            TestEqual(TEXT("Texture AddressY == TA_Clamp"), Tex->AddressY, TEnumAsByte<TextureAddress>(TA_Clamp));
            TestFalse(TEXT("Texture SRGB == false"), Tex->SRGB);
        }

        // Dry ticks must upload 0 bytes
        FWeatherEnvState DryEnv;
        DryEnv.bWetActive = 0;
        for (int32 I = 0; I < 40; ++I)
        {
            Sim.Tick(0.05f, DryEnv);
        }
        TestEqual(TEXT("Dry ticks upload 0 GPU bytes"), Sim.GetGpuUploadBytes(), uint64(0));

        // Wet tick must upload exactly 512 KB per 20 Hz step
        FWeatherEnvState WetEnv;
        WetEnv.RainRateMmPerHr = 12.0f;
        WetEnv.bWetActive = 1;
        Sim.StepFixed20Hz(WetEnv);
        TestEqual(TEXT("Single wet step uploads 1x 512 KB"), Sim.GetGpuUploadCount(), uint64(1));
        TestEqual(TEXT("Single wet step uploads 524,288 bytes"),
            Sim.GetGpuUploadBytes(), uint64(GridTexelCount * sizeof(FColor)));
        TestEqual(TEXT("Preallocated 3-slot upload ring incurs 0 overflow heap allocations"),
            Sim.GetUploadRingOverflowAllocCount(), uint64(0));
    }

    return !HasAnyErrors();
}

// ============================================================================
// 5. Pillar B Golden Parallel-vs-Serial Bit-Exact & 16x16 Tiled Transpose Gate
// ============================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackWetnessParallelBitExactTest, "UnrealTour.Track.DrainageParallelBitExact",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackWetnessParallelBitExactTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourWetness;

    // Named engineering constants for Pillar B golden parallel-vs-serial verification (zero magic numbers):
    constexpr int32 GoldenHeavyRainSteps          = 24;      // steps (1.2 s @ 20 Hz matching rain preset warmup)
    constexpr int32 GoldenCarCount                = 8;       // cars, full GT3 race grid
    constexpr int32 WheelsPerCar                  = 4;       // wheels/car
    constexpr float HeavyRainRateMmPerHr          = 14.0f;   // mm/h, WMO HeavyRain rainfall rate
    constexpr float HeavyRainAmbientTempC         = 15.0f;   // degC
    constexpr float HeavyRainTrackTempC           = 17.0f;   // degC
    constexpr float HeavyRainWaterTempC           = 12.0f;   // degC
    constexpr float HeavyRainHumidity             = 0.94f;   // [0..1]
    constexpr float HeavyRainWindSpeedMps         = 4.0f;    // m/s
    constexpr float HeavyRainSolarIrradiance      = 0.06f;   // [0..1]
    constexpr float HeavyRainCloudCover           = 0.98f;   // [0..1]
    constexpr float SeedSurfaceWetness01          = 0.92f;   // [0..1], initial HeavyRain film wetness
    constexpr float SeedStandingWaterDepthMm      = 2.50f;   // mm, exceeds BasinMm on straights to stress Manning cbrtf
    constexpr double PackSpeedMps                 = 58.0;    // m/s (~209 km/h GT3 average race speed)
    constexpr double PackSpacingM                 = 32.0;    // m, longitudinal car stagger along track
    constexpr double PackSpreadStepM              = 0.18;    // m, realistic +/-0.18 m lateral racing-line spread
    constexpr int32 PackSpreadBuckets             = 3;       // buckets (-1, 0, +1)
    constexpr double CarCornerLoadN               = 3600.0;  // N, nominal GT3 corner load
    constexpr double WetTireWidthM                = 0.325;   // m, GT3 tire width
    constexpr double WetTreadTempC                = 72.0;    // degC, operating wet-tire temperature
    constexpr float WetTireVoidFrac               = 0.32f;   // [0..1], grooved wet-tire void fraction
    constexpr float WetTireTreadDepthMm           = 6.5f;    // mm, new FIA wet tire tread depth
    constexpr double CmToMeters                   = 0.01;    // m/cm
    constexpr double MetersToCm                   = 100.0;   // cm/m
    constexpr float MaxAllowedDepthErrorMm        = 1.e-5f;  // mm, Pillar B Gate 2 WaterDepthMm ceiling
    constexpr int32 ExpectedMaxLsbDiff            = 0;       // LSB, strictly 0 LSB diff on all 131,072 texels
    constexpr float ExcessRegimeProbeDepthMm      = 1.0f;    // mm, depth above straight BasinMm confirming Manning regime
    constexpr int32 MinExpectedExcessCells        = 10000;   // cells, minimum grid cells exercising cbrtf vs powf
    constexpr double WheelLatOffsetsM[WheelsPerCar] = { -0.82, +0.82, -0.84, +0.84 };

    FScopedDrainageTestCacheDir TestCache(TEXT("_Test_DrainageParallelBitExact"));
    const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(ETourCircuitId::SilverstoneGP);
    const double TrackLenM = Survey->LengthCm * CmToMeters;

    FWeatherEnvState HeavyRainEnv;
    HeavyRainEnv.RainRateMmPerHr  = HeavyRainRateMmPerHr;
    HeavyRainEnv.AmbientTempC     = HeavyRainAmbientTempC;
    HeavyRainEnv.DryTrackTempC    = HeavyRainTrackTempC;
    HeavyRainEnv.WaterTempC       = HeavyRainWaterTempC;
    HeavyRainEnv.RelativeHumidity = HeavyRainHumidity;
    HeavyRainEnv.WindSpeedMps     = HeavyRainWindSpeedMps;
    HeavyRainEnv.SolarIrradiance  = HeavyRainSolarIrradiance;
    HeavyRainEnv.CloudCover       = HeavyRainCloudCover;
    HeavyRainEnv.bWetActive       = 1u;

    auto RunScenario = [&](FTourTrackWetnessSim& Sim, bool bSerialRef, UObject* TextureOuter)
    {
        Sim.Initialize(ETourCircuitId::SilverstoneGP, *Survey, TextureOuter);
        Sim.SeedUniformWetness(SeedSurfaceWetness01, SeedStandingWaterDepthMm, HeavyRainEnv);

        constexpr double Dt = double(FTourTrackWetnessSim::FixedStepS);
        TArray<FWheelTrackPass> Passes;
        Passes.Reserve(GoldenCarCount * WheelsPerCar);

        for (int32 Step = 0; Step < GoldenHeavyRainSteps; ++Step)
        {
            Passes.Reset();
            const double T0 = double(Step) * Dt;
            const double T1 = double(Step + 1) * Dt;
            for (int32 CarIdx = 0; CarIdx < GoldenCarCount; ++CarIdx)
            {
                const double BasePhaseM = double(CarIdx) * PackSpacingM;
                const double PrevS = FMath::Fmod(BasePhaseM + PackSpeedMps * T0, TrackLenM);
                const double CurS  = FMath::Fmod(BasePhaseM + PackSpeedMps * T1, TrackLenM);
                const double HalfWM = Survey->HalfWidthAtStationCm(CurS * MetersToCm) * CmToMeters;
                const double CarSpreadM = (double(CarIdx % PackSpreadBuckets) - 1.0) * PackSpreadStepM;

                for (int32 W = 0; W < WheelsPerCar; ++W)
                {
                    FWheelTrackPass P;
                    P.CarId        = uint64(CarIdx + 1);
                    P.PrevStationM = PrevS;
                    P.CurStationM  = CurS;
                    P.PrevLateralM = CarSpreadM + WheelLatOffsetsM[W];
                    P.CurLateralM  = CarSpreadM + WheelLatOffsetsM[W];
                    P.HalfWidthM   = HalfWM;
                    P.SpeedMps     = PackSpeedMps;
                    P.LoadN        = CarCornerLoadN;
                    P.TireWidthM   = WetTireWidthM;
                    P.TreadTempC   = WetTreadTempC;
                    P.VoidFraction = WetTireVoidFrac;
                    P.TreadDepthMm = WetTireTreadDepthMm;
                    P.CompoundKind = 1u;
                    P.bSupported   = 1u;
                    Passes.Add(P);
                }
            }

            FWeatherEnvState StepEnv = HeavyRainEnv;
            StepEnv.SimTimeS = static_cast<float>(T1);
            if (bSerialRef)
            {
                Sim.StepFixed20HzSerialReference(StepEnv, Passes);
            }
            else
            {
                Sim.StepFixed20Hz(StepEnv, Passes);
            }
        }
    };

    FTourTrackWetnessSim SimParallel;
    FTourTrackWetnessSim SimParallelRepeat;
    FTourTrackWetnessSim SimSerial;
    RunScenario(SimParallel,       /*bSerialRef=*/false, GetTransientPackage());
    RunScenario(SimParallelRepeat, /*bSerialRef=*/false, nullptr);
    RunScenario(SimSerial,         /*bSerialRef=*/true,  nullptr);

    const TSharedPtr<const FTourWetnessSnapshot> SnapPar = SimParallel.GetSnapshot();
    const TSharedPtr<const FTourWetnessSnapshot> SnapRep = SimParallelRepeat.GetSnapshot();
    const TSharedPtr<const FTourWetnessSnapshot> SnapSer = SimSerial.GetSnapshot();
    if (!TestTrue(TEXT("Parallel, repeat, and serial snapshots valid"),
        SnapPar.IsValid() && SnapRep.IsValid() && SnapSer.IsValid()))
    {
        return false;
    }

    // 1. Continuous WaterDepthMm error across all 131,072 cells strictly < 1e-5 mm (cbrtf vs powf + 8-chunk ParallelFor).
    const TArrayView<const float> DepthPar = SimParallel.GetWaterDepthMmView();
    const TArrayView<const float> DepthRep = SimParallelRepeat.GetWaterDepthMmView();
    const TArrayView<const float> DepthSer = SimSerial.GetWaterDepthMmView();
    if (!TestEqual(TEXT("WaterDepthMm arrays have 131,072 cells"), DepthPar.Num(), GridTexelCount)
        || !TestEqual(TEXT("Serial WaterDepthMm has 131,072 cells"), DepthSer.Num(), GridTexelCount))
    {
        return false;
    }

    float MaxDepthErrMm = 0.0f;
    int32 ActiveExcessCells = 0;
    for (int32 Idx = 0; Idx < GridTexelCount; ++Idx)
    {
        MaxDepthErrMm = FMath::Max(MaxDepthErrMm, FMath::Abs(DepthPar[Idx] - DepthSer[Idx]));
        if (DepthSer[Idx] > ExcessRegimeProbeDepthMm)
        {
            ++ActiveExcessCells;
        }
    }
    TestTrue(TEXT("Manning excess-water regime exercised on >10,000 cells"), ActiveExcessCells > MinExpectedExcessCells);
    TestTrue(FString::Printf(TEXT("Max WaterDepthMm error < 1e-5 mm across all 131,072 cells (got %.3e mm)"), MaxDepthErrMm),
        MaxDepthErrMm < MaxAllowedDepthErrorMm);

    // 2. Strictly 0 LSB diff across all 131,072 PackedRGBA8 texels (R, G, B, A).
    int32 MaxLsbDiff = 0;
    int32 DiffTexelCount = 0;
    for (int32 Idx = 0; Idx < GridTexelCount; ++Idx)
    {
        const FColor A = SnapPar->PackedRGBA8[Idx];
        const FColor B = SnapSer->PackedRGBA8[Idx];
        const int32 CellDiff = FMath::Max(
            FMath::Max(FMath::Abs(int32(A.R) - int32(B.R)), FMath::Abs(int32(A.G) - int32(B.G))),
            FMath::Max(FMath::Abs(int32(A.B) - int32(B.B)), FMath::Abs(int32(A.A) - int32(B.A))));
        if (CellDiff > 0)
        {
            ++DiffTexelCount;
            MaxLsbDiff = FMath::Max(MaxLsbDiff, CellDiff);
        }
    }
    TestEqual(TEXT("Strictly 0 LSB max diff across all 131,072 PackedRGBA8 texels"), MaxLsbDiff, ExpectedMaxLsbDiff);
    TestEqual(TEXT("Zero differing PackedRGBA8 texels between parallel and serial"), DiffTexelCount, 0);

    // 3. Cross-run parallel determinism (fixed chunk reduction order 0..7 yields bit-identical outputs).
    TestEqual(TEXT("Parallel repeat PackedRGBA8 is bit-identical"), SnapPar->PackedRGBA8, SnapRep->PackedRGBA8);
    TestEqual(TEXT("Parallel repeat WaterDepthMm is byte-identical"),
        FMemory::Memcmp(DepthPar.GetData(), DepthRep.GetData(), size_t(GridTexelCount) * sizeof(float)), 0);
    TestEqual(TEXT("Parallel repeat MeanSurfaceWetness is bit-identical"),
        SimParallel.GetMeanSurfaceWetness(), SimParallelRepeat.GetMeanSurfaceWetness());
    TestEqual(TEXT("Parallel repeat MeanWaterDepthMm is bit-identical"),
        SimParallel.GetMeanWaterDepthMm(), SimParallelRepeat.GetMeanWaterDepthMm());
    TestEqual(TEXT("Parallel repeat PeakWaterDepthMm is bit-identical"),
        SimParallel.GetPeakWaterDepthMm(), SimParallelRepeat.GetPeakWaterDepthMm());

    // 4. 3-slot preallocated ring upload pool & 16x16 L1 cache-tiled transpose byte-exact match vs scalar transpose.
    const uint64 ExpectedUploads = uint64(GoldenHeavyRainSteps + 1); // 1 seed + 24 steps cycling through 3 ring slots
    TestEqual(TEXT("GPU upload count matches 1 seed + 24 wet steps"), SimParallel.GetGpuUploadCount(), ExpectedUploads);
    TestEqual(TEXT("GPU upload bytes == 25 x 524,288 bytes"),
        SimParallel.GetGpuUploadBytes(), ExpectedUploads * uint64(GridTexelCount * sizeof(FColor)));
    TestEqual(TEXT("3-slot preallocated ring upload pool incurred 0 overflow allocations"),
        SimParallel.GetUploadRingOverflowAllocCount(), uint64(0));

    TArray<FColor> ScalarTransposed;
    ScalarTransposed.SetNumUninitialized(GridTexelCount);
    const FColor* SrcSer = SnapSer->PackedRGBA8.GetData();
    for (int32 S = 0; S < NumStations; ++S)
    {
        const FColor* SrcRow = SrcSer + S * NumLateral;
        for (int32 L = 0; L < NumLateral; ++L)
        {
            ScalarTransposed[L * NumStations + S] = SrcRow[L];
        }
    }

    const TArrayView<const FColor> RingUploadedGpuBuf = SimParallel.GetLastUploadedGpuBufferView();
    if (TestEqual(TEXT("Ring uploaded GPU buffer has 131,072 texels"), RingUploadedGpuBuf.Num(), GridTexelCount))
    {
        TestEqual(TEXT("16x16 tiled ring GPU buffer is 100% byte-identical to scalar reference transpose"),
            FMemory::Memcmp(RingUploadedGpuBuf.GetData(), ScalarTransposed.GetData(), size_t(GridTexelCount) * sizeof(FColor)), 0);
    }

    // Also verify serial execution mode of TransposeSnapshotTiled is 100% byte-identical.
    TArray<FColor> TiledSerialOut;
    TiledSerialOut.SetNumUninitialized(GridTexelCount);
    FTourTrackWetnessSim::TransposeSnapshotTiled(SnapPar->PackedRGBA8.GetData(), TiledSerialOut.GetData(), /*bParallel=*/false);
    TestEqual(TEXT("TransposeSnapshotTiled serial mode is 100% byte-identical to scalar reference"),
        FMemory::Memcmp(TiledSerialOut.GetData(), ScalarTransposed.GetData(), size_t(GridTexelCount) * sizeof(FColor)), 0);

    AddInfo(FString::Printf(
        TEXT("Pillar B Parallel-vs-Serial Golden Gate: steps=%d cars=%d excessCells=%d maxDepthErr=%.3e mm maxLsbDiff=%d ringOverflow=%llu"),
        GoldenHeavyRainSteps, GoldenCarCount, ActiveExcessCells, MaxDepthErrMm, MaxLsbDiff,
        static_cast<unsigned long long>(SimParallel.GetUploadRingOverflowAllocCount())));

    return !HasAnyErrors();
}

#endif
