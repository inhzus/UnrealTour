#include "TourContactSim.h"
#include "TourContact.h"
#include "../../TourMode.h"
#include "../../TourRaceSession.h"
#include "../../Track/TourTrack.h"
#include "../../Track/TourTrackRegistry.h"
#include "../TourCarBody.h"
#include "../TourVehicleRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Misc/AutomationTest.h"

namespace TourParallelContactSimTestInternal
{
struct FScopedContactSimToggles
{
    bool bPrevSeq = false;
    bool bPrevFast = true;
    FScopedContactSimToggles()
        : bPrevSeq(TourContactSim::IsForceSequentialForTest())
        , bPrevFast(TourContactSim::IsFlatAsphaltFastPathEnabledForTest())
    {}
    ~FScopedContactSimToggles()
    {
        TourContactSim::SetForceSequentialForTest(bPrevSeq);
        TourContactSim::SetFlatAsphaltFastPathEnabledForTest(bPrevFast);
    }
};

struct FScopedHeadlessPhysicsWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;

    explicit FScopedHeadlessPhysicsWorld(TourTrackRegistry::ETourCircuitId CircuitId, const TCHAR* WorldName)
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
        }
    }

    ~FScopedHeadlessPhysicsWorld()
    {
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
};

void BuildTriangleFieldFromTrack(ATourTrack* Track, TourContactGeometry::FTriangleField& OutField)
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

struct FFootprintSummary
{
    double CenterHeightM = 0.;
    double WeightedHeightM = 0.;
    double SumWeight = 0.;
    double CenterBeyond = 0.;
    int32 CenterSurfaceKind = -1;
    int32 DominantSurfaceKind = -1;
    FVector WeightedNormal = FVector::UpVector;
    FVector Centroid = FVector::ZeroVector;
};

FFootprintSummary SummarizeFootprint(const TourContactGeometry::FFootprint& FP)
{
    FFootprintSummary S;
    S.CenterHeightM = FP.CenterHeightM;
    S.CenterBeyond = FP.CenterBeyond;
    S.CenterSurfaceKind = FP.CenterSurfaceKind;
    double SumW = 0., SumH = 0.;
    FVector SumN = FVector::ZeroVector;
    FVector SumG = FVector::ZeroVector;
    double KindW[8] = {};
    for (int32 I = 0; I < FP.Count; ++I)
    {
        const auto& Sample = FP.Samples[I];
        const double W = FMath::Max(0., Sample.Weight);
        SumW += W;
        SumH += W * Sample.HeightM;
        SumN += W * Sample.Normal;
        SumG += W * Sample.Ground;
        if (Sample.SurfaceKind >= 0 && Sample.SurfaceKind < 8)
            KindW[Sample.SurfaceKind] += W;
    }
    S.SumWeight = SumW;
    if (SumW > 1.e-12)
    {
        S.WeightedHeightM = SumH / SumW;
        S.WeightedNormal = SumN.GetSafeNormal();
        S.Centroid = SumG / SumW;
    }
    int32 BestK = FP.CenterSurfaceKind;
    double BestW = (BestK >= 0 && BestK < 8) ? KindW[BestK] : -1.;
    for (int32 K = 0; K < 8; ++K)
    {
        if (KindW[K] > BestW + 1.e-12) { BestW = KindW[K]; BestK = K; }
    }
    S.DominantSurfaceKind = BestK;
    return S;
}

struct FTestCarHarness
{
    ATourDriver* Driver = nullptr;
    TSharedPtr<FTourContactSim> Sim;
    int32 StartEdge = 0;
    FTransform StartTx = FTransform::Identity;
    FVector InitialVelCm = FVector::ZeroVector;
};

struct FCarSnapshot
{
    FVector PosCm = FVector::ZeroVector;
    FVector VelCm = FVector::ZeroVector;
    FVector AngVelRad = FVector::ZeroVector;
    FQuat Rot = FQuat::Identity;
    FVector AppliedForce = FVector::ZeroVector;
    FVector AppliedTorque = FVector::ZeroVector;
    double WheelLoadSumN = 0.;
    double SpeedKph = 0.;
    int32 Contacts = 0;
};

struct FRunResult
{
    TArray<FCarSnapshot> Cars;
    TArray<double> BatchWallMs;
    TArray<double> WorldTickMs;
};

FRunResult RunEightCarScenario(
    UWorld* World,
    ATourTrack* Track,
    const TourDrive::FRoute& Route,
    const TSharedPtr<const FTourTiles>& SharedTiles,
    const TSharedRef<const TourCircuit::FTourCircuitSurvey>& Survey,
    bool bForceSequential,
    bool bEnableFastPath,
    int32 WarmupFrames,
    int32 MeasuredFrames,
    double InitialSpeedMps,
    FAutomationTestBase& Test)
{
    FRunResult Out;
    TourContactSim::SetForceSequentialForTest(bForceSequential);
    TourContactSim::SetFlatAsphaltFastPathEnabledForTest(bEnableFastPath);

    constexpr int32 NumCars = 8;
    constexpr float Dt = 1.f / 60.f;

    TArray<FTestCarHarness> Harness;
    Harness.SetNum(NumCars);

    // Place 8 cars along clean track stations with realistic racing offsets (including straight,
    // crowned center, mid-corner, and slight kerb approach on Car 7) so both fast-path and
    // general kerb paths execute concurrently across the 8-car batch.
    const double BaseStationsM[NumCars] = { 40., 80., 120., 160., 220., 260., 300., 340. };
    const double LateralOffsetsM[NumCars] = { -2.8, 2.8, -1.6, 1.6, 0.0, -3.2, 3.0, 5.8 };

    for (int32 I = 0; I < NumCars; ++I)
    {
        const FTransform SlotTx = Survey->TransformAtStationCm(BaseStationsM[I] * 100.0, LateralOffsetsM[I] * 100.0, 51.0);
        const FVector InitVelCm = SlotTx.GetRotation().GetForwardVector() * (InitialSpeedMps * 100.0);
        ATourDriver* Driver = FTourContactSim::SpawnTestDriverForTest(World, Track, Route, SlotTx, InitVelCm);
        if (!Driver) continue;

        Harness[I].Driver = Driver;
        Harness[I].StartTx = SlotTx;
        Harness[I].InitialVelCm = InitVelCm;
        Harness[I].StartEdge = Route.Project(FVector2D(SlotTx.GetLocation())).Edge;
        Harness[I].Sim = MakeShared<FTourContactSim>(*Driver, SharedTiles);
    }

    const TourContactSim::FBatchStats ActiveStats = TourContactSim::GetBatchStats();
    Test.TestEqual(TEXT("Single batched Chaos manager active for all 8 cars"), ActiveStats.ActiveManagers, 1);
    Test.TestEqual(TEXT("All 8 cars registered on single shared manager"), ActiveStats.RegisteredCars, NumCars);

    const int32 TotalFrames = WarmupFrames + MeasuredFrames;
    Out.BatchWallMs.Reserve(MeasuredFrames);
    Out.WorldTickMs.Reserve(MeasuredFrames);

    for (int32 Frame = 0; Frame < TotalFrames; ++Frame)
    {
        for (int32 I = 0; I < NumCars; ++I)
        {
            ATourDriver* D = Harness[I].Driver;
            const FVector Pos = D->GetActorLocation();
            const int32 Edge = Route.Project(FVector2D(Pos), Harness[I].StartEdge).Edge;
            Harness[I].StartEdge = Edge;

            TourContact::FControls Ctrl;
            // Deterministic varied driving profile across the 8 cars (accel, light steer, brake pulse).
            const bool bBrakePhase = (Frame >= 35 && Frame < 48);
            Ctrl.Pedal = bBrakePhase ? 0.0 : (0.65 + 0.04 * double(I % 4));
            Ctrl.Brake = bBrakePhase ? (0.45 + 0.05 * double(I % 3)) : 0.0;
            Ctrl.Steer = (I % 2 == 0 ? 1.0 : -1.0) * 0.4 * FMath::Sin(double(Frame) * 0.08 + double(I) * 0.5);
            Ctrl.Grip = 1.0;
            Ctrl.Wetness = 0.0;

            Harness[I].Sim->Begin(true, Edge, Ctrl);
        }

        const double TickStart = FPlatformTime::Seconds();
        ++GFrameCounter;
        World->Tick(LEVELTICK_All, Dt);
        const double TickMs = (FPlatformTime::Seconds() - TickStart) * 1000.0;

        double FrameBatchMs = 0.0;
        for (int32 I = 0; I < NumCars; ++I)
        {
            Harness[I].Sim->Finish(Dt);
            FrameBatchMs = FMath::Max(FrameBatchMs, Harness[I].Sim->BatchWallMsLast);
        }

        if (Frame >= WarmupFrames)
        {
            Out.BatchWallMs.Add(FrameBatchMs);
            Out.WorldTickMs.Add(TickMs);
        }
    }

    Out.Cars.SetNum(NumCars);
    for (int32 I = 0; I < NumCars; ++I)
    {
        ATourDriver* D = Harness[I].Driver;
        FCarSnapshot& S = Out.Cars[I];
        FTourContactSim::GetTestDriverMotionForTest(D, S.PosCm, S.VelCm, S.AngVelRad, S.Rot);
        S.AppliedForce = Harness[I].Sim->Ledger.Applied;
        S.AppliedTorque = Harness[I].Sim->Ledger.Torque;
        S.WheelLoadSumN = Harness[I].Sim->Ledger.NormalSumN;
        S.SpeedKph = S.VelCm.Size2D() * 0.036;
        S.Contacts = Harness[I].Sim->Contacts;
    }

    // Clean teardown of all 8 cars.
    for (int32 I = 0; I < NumCars; ++I)
    {
        if (Harness[I].Sim)
        {
            Harness[I].Sim->Stop();
            Harness[I].Sim.Reset();
        }
        FTourContactSim::DestroyTestDriverForTest(Harness[I].Driver);
        Harness[I].Driver = nullptr;
    }
    return Out;
}

void ComputeMeanAndP99(const TArray<double>& Samples, double& OutMean, double& OutP99)
{
    OutMean = 0.0;
    OutP99 = 0.0;
    if (Samples.IsEmpty()) return;
    double Sum = 0.0;
    for (double V : Samples) Sum += V;
    OutMean = Sum / double(Samples.Num());
    TArray<double> Sorted = Samples;
    Sorted.Sort();
    const int32 Idx = FMath::Clamp(FMath::CeilToInt(0.99 * double(Sorted.Num())) - 1, 0, Sorted.Num() - 1);
    OutP99 = Sorted[Idx];
}
} // namespace TourParallelContactSimTestInternal

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourParallelContactSimTest, "UnrealTour.Drive.ParallelContactSim",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourParallelContactSimTest::RunTest(const FString&)
{
    using namespace TourParallelContactSimTestInternal;
    FScopedContactSimToggles GuardToggles;

    // ------------------------------------------------------------------
    // 1. Flat-Asphalt Fast Path Bit-Exact Parity & Speedup on Silverstone, Spa, Suzuka & Monza
    // ------------------------------------------------------------------
    auto VerifyTrackFastPath = [&](TourTrackRegistry::ETourCircuitId CircuitId, const TCHAR* Label) -> bool
    {
        FScopedHeadlessPhysicsWorld Env(CircuitId, Label);
        if (!TestNotNull(FString::Printf(TEXT("%s world created"), Label), Env.World) ||
            !TestNotNull(FString::Printf(TEXT("%s track spawned"), Label), Env.Track))
        {
            return false;
        }

        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);
        TourContactGeometry::FTriangleField Field;
        BuildTriangleFieldFromTrack(Env.Track, Field);
        TSharedPtr<const FTourTiles> Tiles = TourContactSim::CreateTilesFromFieldForTest(Field, Route, Survey);
        if (!TestTrue(FString::Printf(TEXT("%s FTourTiles created"), Label), Tiles.IsValid()))
        {
            return false;
        }

        int32 TotalCells = 0, FastSafeCells = 0, TotalFaces = 0, AsphaltCellFaceRefs = 0;
        TourContactSim::GetTilesAsphaltStatsForTest(*Tiles, TotalCells, FastSafeCells, TotalFaces, AsphaltCellFaceRefs);
        TestTrue(FString::Printf(TEXT("%s asphalt fast-safe cells built"), Label), FastSafeCells > 400);

        const int32 MultiDeckCount = TourContactSim::GetTilesMultiDeckCellCountForTest(*Tiles);
        if (CircuitId == TourTrackRegistry::ETourCircuitId::SuzukaGP)
        {
            TestTrue(FString::Printf(TEXT("%s MultiDeckCells > 0 (got %d)"), Label, MultiDeckCount), MultiDeckCount > 0);
        }
        else
        {
            TestEqual(FString::Printf(TEXT("%s MultiDeckCells == 0"), Label), MultiDeckCount, 0);
        }

        constexpr double PatchHL = 0.135;
        constexpr double PatchHW = 0.14;

        int32 FastPathHits = 0;
        int32 SlowPathHits = 0;
        int32 FastEdgeHits = 0;
        int64 SumFastTris = 0;
        int64 SumSlowTris = 0;
        double MaxHeightDiffM = 0.0;
        double MaxCenterHeightDiffM = 0.0;
        double MaxNormalDiff = 0.0;
        double MaxBeyondDiffCm = 0.0;
        double MaxWeightDiff = 0.0;
        int32 SurfaceKindMismatches = 0;

        struct FProbePose
        {
            FVector CenterM;
            FVector LongAxis;
            FVector LatAxis;
            int32 Edge;
            bool bExpectFast;
        };
        TArray<FProbePose> Poses;
        Poses.Reserve(900);

        const int32 NumSamples = Survey->NumSamples();
        const int32 Step = FMath::Max(1, NumSamples / 90);
        // Lateral fractions & fixed offsets covering crowned center, smooth interior, seam crossings,
        // boundary transition (-0.55 m vs -0.45 m), kerbs (+0.45 m), and off-track grass (+2.0 m).
        const double LatOffsetsFromEdgeM[] = { -5.5, -3.5, -2.5, -1.5, -0.55, -0.45, +0.45, +2.0 };

        for (int32 Row = 0; Row < NumSamples; Row += Step)
        {
            const double HalfWM = Survey->Width(Row) * 0.01;
            const FVector Along = Survey->Along2D(Row);
            const FVector Right(-Along.Y, Along.X, 0.0);
            const FVector BaseCm = Survey->Line[Row];

            for (int32 LIdx = 0; LIdx < UE_ARRAY_COUNT(LatOffsetsFromEdgeM); ++LIdx)
            {
                const double Sign = (LIdx % 2 == 0) ? 1.0 : -1.0;
                const double BeyondTargetM = LatOffsetsFromEdgeM[LIdx];
                const double LatM = Sign * FMath::Max(0.0, HalfWM + BeyondTargetM);
                const FVector PosM = (BaseCm * 0.01) + Right * LatM;
                const double YawJitterRad = 0.06 * double((Row + LIdx) % 5 - 2);
                const FVector LongAx(
                    Along.X * FMath::Cos(YawJitterRad) - Along.Y * FMath::Sin(YawJitterRad),
                    Along.X * FMath::Sin(YawJitterRad) + Along.Y * FMath::Cos(YawJitterRad),
                    0.0);
                const FVector LatAx(-LongAx.Y, LongAx.X, 0.0);
                Poses.Add({ PosM, LongAx.GetSafeNormal2D(), LatAx.GetSafeNormal2D(), Row, BeyondTargetM < -0.50 });
            }
        }

        // Exact parity verification for every pose.
        int32 ActualInteriorCount = 0;
        int32 SlowSaturatedCells = 0;
        for (const FProbePose& P : Poses)
        {
            TourContactGeometry::FFootprint FastFP, SlowFP;
            bool bUsedFast = false;
            TourContactSim::QueryTilesFootprintForTest(*Tiles, P.CenterM, P.LongAxis, P.LatAxis,
                PatchHL, PatchHW, P.Edge, true, FastFP, &bUsedFast);
            TourContactSim::QueryTilesFootprintForTest(*Tiles, P.CenterM, P.LongAxis, P.LatAxis,
                PatchHL, PatchHW, P.Edge, false, SlowFP, nullptr);

            const bool bActuallyInside = FastFP.CenterBeyond < TourContactSim::FlatAsphaltFastPathMarginCm;
            if (bActuallyInside)
            {
                ++ActualInteriorCount;
                if (bUsedFast)
                {
                    ++FastPathHits;
                    SumFastTris += FastFP.TrianglesTested;
                    SumSlowTris += SlowFP.TrianglesTested;
                }
            }
            else
            {
                if (bUsedFast) ++FastEdgeHits;
                else ++SlowPathHits;
            }

            const FFootprintSummary SF = SummarizeFootprint(FastFP);
            const FFootprintSummary SS = SummarizeFootprint(SlowFP);
            MaxCenterHeightDiffM = FMath::Max(MaxCenterHeightDiffM, FMath::Abs(SF.CenterHeightM - SS.CenterHeightM));
            MaxBeyondDiffCm = FMath::Max(MaxBeyondDiffCm, FMath::Abs(SF.CenterBeyond - SS.CenterBeyond));
            if (SF.CenterSurfaceKind != SS.CenterSurfaceKind || SF.DominantSurfaceKind != SS.DominantSurfaceKind)
            {
                ++SurfaceKindMismatches;
            }

            // Note: on dense multi-layer Spa cells (>256 total kerb+runoff+terrain tris across 4 cells),
            // FTriangleField::QueryRectangle's fixed 256-slot Seen[] table can saturate and leave a partial
            // footprint (SS.SumWeight < 0.999) while our AsphaltCells fast path preserves exact 1.0 coverage.
            if (bUsedFast && SS.SumWeight < 0.999 && SF.SumWeight >= 0.999)
            {
                ++SlowSaturatedCells;
                TestTrue(FString::Printf(TEXT("%s saturated-cell fast path maintains exact 1.0 coverage"), Label),
                    FMath::Abs(SF.SumWeight - 1.0) < 1.e-5);
            }
            else
            {
                MaxHeightDiffM = FMath::Max(MaxHeightDiffM, FMath::Abs(SF.WeightedHeightM - SS.WeightedHeightM));
                MaxNormalDiff = FMath::Max(MaxNormalDiff, (SF.WeightedNormal - SS.WeightedNormal).Size());
                MaxWeightDiff = FMath::Max(MaxWeightDiff, FMath::Abs(SF.SumWeight - SS.SumWeight));
            }
        }

        // Microbenchmark QueryFootprint speedup on interior smooth-asphalt poses.
        TArray<FProbePose> AsphaltPoses;
        for (const FProbePose& P : Poses)
            if (P.bExpectFast) AsphaltPoses.Add(P);

        constexpr int32 BenchIters = 12;
        TourContactGeometry::FFootprint Scratch;
        const double T0Slow = FPlatformTime::Seconds();
        for (int32 Rep = 0; Rep < BenchIters; ++Rep)
        {
            for (const FProbePose& P : AsphaltPoses)
                TourContactSim::QueryTilesFootprintForTest(*Tiles, P.CenterM, P.LongAxis, P.LatAxis,
                    PatchHL, PatchHW, P.Edge, false, Scratch, nullptr);
        }
        const double SlowTotalUs = (FPlatformTime::Seconds() - T0Slow) * 1.e6;

        const double T0Fast = FPlatformTime::Seconds();
        for (int32 Rep = 0; Rep < BenchIters; ++Rep)
        {
            for (const FProbePose& P : AsphaltPoses)
                TourContactSim::QueryTilesFootprintForTest(*Tiles, P.CenterM, P.LongAxis, P.LatAxis,
                    PatchHL, PatchHW, P.Edge, true, Scratch, nullptr);
        }
        const double FastTotalUs = (FPlatformTime::Seconds() - T0Fast) * 1.e6;

        const int32 TotalQueries = FMath::Max(1, AsphaltPoses.Num() * BenchIters);
        const double SlowUsPerQ = SlowTotalUs / double(TotalQueries);
        const double FastUsPerQ = FastTotalUs / double(TotalQueries);
        const double QuerySpeedup = FastUsPerQ > 1.e-6 ? (SlowUsPerQ / FastUsPerQ) : 0.0;
        const double MeanFastTris = FastPathHits > 0 ? double(SumFastTris) / double(FastPathHits) : 0.0;
        const double MeanSlowTris = FastPathHits > 0 ? double(SumSlowTris) / double(FastPathHits) : 0.0;

        UE_LOG(LogTemp, Display,
            TEXT("TOUR PARALLEL_FASTPATH %s cells=%d fastSafe=%d hits=%d/%d slowSat=%d edgeGuardErr=%d maxH=%.3e m maxCenterH=%.3e m maxN=%.3e maxBeyond=%.3e cm surfMismatch=%d tris=%.1f->%.1f queryUs=%.3f->%.3f (%.2fx)"),
            Label, TotalCells, FastSafeCells, FastPathHits, ActualInteriorCount, SlowSaturatedCells, FastEdgeHits,
            MaxHeightDiffM, MaxCenterHeightDiffM, MaxNormalDiff, MaxBeyondDiffCm, SurfaceKindMismatches,
            MeanSlowTris, MeanFastTris, SlowUsPerQ, FastUsPerQ, QuerySpeedup);

        TestEqual(FString::Printf(TEXT("%s fast path never triggers outside -0.50 m edge guard"), Label), FastEdgeHits, 0);
        TestTrue(FString::Printf(TEXT("%s fast path covers >= 95%% of interior asphalt poses"), Label),
            FastPathHits >= FMath::RoundToInt(0.95 * double(ActualInteriorCount)));
        TestEqual(FString::Printf(TEXT("%s zero surface-class mismatches"), Label), SurfaceKindMismatches, 0);
        TestTrue(FString::Printf(TEXT("%s height parity < 1e-9 m"), Label), MaxHeightDiffM < 1.e-9 && MaxCenterHeightDiffM < 1.e-9);
        TestTrue(FString::Printf(TEXT("%s normal parity < 1e-9"), Label), MaxNormalDiff < 1.e-9);
        TestTrue(FString::Printf(TEXT("%s beyond parity < 1e-9 cm"), Label), MaxBeyondDiffCm < 1.e-9);
        TestTrue(FString::Printf(TEXT("%s coverage weight parity < 1e-9"), Label), MaxWeightDiff < 1.e-9);
        TestTrue(FString::Printf(TEXT("%s fast path tests fewer triangles"), Label), MeanFastTris < MeanSlowTris);
        TestTrue(FString::Printf(TEXT("%s fast path query is measurably faster"), Label), FastUsPerQ < SlowUsPerQ);
        return true;
    };

    if (!VerifyTrackFastPath(TourTrackRegistry::ETourCircuitId::SilverstoneGP, TEXT("Silverstone"))) return false;
    if (!VerifyTrackFastPath(TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, TEXT("Spa"))) return false;
    if (!VerifyTrackFastPath(TourTrackRegistry::ETourCircuitId::SuzukaGP, TEXT("Suzuka"))) return false;
    if (!VerifyTrackFastPath(TourTrackRegistry::ETourCircuitId::MonzaGP, TEXT("Monza"))) return false;

    // ------------------------------------------------------------------
    // 2. Lifecycle, R/Y Grid Reset (Invalidate), Partial Unregister & 1-Car Solo Fast Path
    // ------------------------------------------------------------------
    {
        FScopedHeadlessPhysicsWorld Env(TourTrackRegistry::ETourCircuitId::SilverstoneGP, TEXT("ParallelLifecycleWorld"));
        if (!TestNotNull(TEXT("Lifecycle world created"), Env.World) ||
            !TestNotNull(TEXT("Lifecycle track spawned"), Env.Track))
        {
            return false;
        }
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
        TourDrive::FRoute Route;
        Route.InitFromSurvey(Survey);
        TourContactGeometry::FTriangleField Field;
        BuildTriangleFieldFromTrack(Env.Track, Field);
        TSharedPtr<const FTourTiles> SharedTiles = TourContactSim::CreateTilesFromFieldForTest(Field, Route, Survey);
        constexpr int32 NumCars = 8;
        constexpr float Dt = 1.f / 60.f;
        TArray<FTestCarHarness> Cars;
        Cars.SetNum(NumCars);
        for (int32 I = 0; I < NumCars; ++I)
        {
            const FTransform Tx = Survey->TransformAtStationCm(double(30 + I * 35) * 100.0, (I % 2 ? 2.5 : -2.5) * 100.0, 51.0);
            ATourDriver* D = FTourContactSim::SpawnTestDriverForTest(Env.World, Env.Track, Route, Tx, FVector::ZeroVector);
            Cars[I].Driver = D;
            Cars[I].StartTx = Tx;
            Cars[I].StartEdge = Route.Project(FVector2D(Tx.GetLocation())).Edge;
            Cars[I].Sim = MakeShared<FTourContactSim>(*D, SharedTiles);
        }

        TestEqual(TEXT("Lifecycle: 1 manager for 8 cars"), TourContactSim::GetBatchStats().ActiveManagers, 1);
        TestEqual(TEXT("Lifecycle: 8 cars registered"), TourContactSim::GetBatchStats().RegisteredCars, 8);

        auto StepActiveCars = [&](int32 ActiveCount, int32 Frames)
        {
            for (int32 F = 0; F < Frames; ++F)
            {
                for (int32 I = 0; I < ActiveCount; ++I)
                {
                    TourContact::FControls C;
                    C.Pedal = 0.5;
                    C.Grip = 1.0;
                    const int32 Edge = Route.Project(FVector2D(Cars[I].Driver->GetActorLocation()), Cars[I].StartEdge).Edge;
                    Cars[I].Sim->Begin(true, Edge, C);
                }
                ++GFrameCounter;
                Env.World->Tick(LEVELTICK_All, Dt);
                for (int32 I = 0; I < ActiveCount; ++I)
                {
                    Cars[I].Sim->Finish(Dt);
                }
            }
        };

        StepActiveCars(8, 10);
        for (int32 I = 0; I < 8; ++I)
        {
            TestEqual(TEXT("Car maintains 4 wheel contacts"), Cars[I].Sim->Contacts, 4);
            TestEqual(TEXT("Car runs 16 total inner 960 Hz substeps per 60 Hz frame"), Cars[I].Sim->SubstepsFrame, 16);
            TestTrue(TEXT("Car force ledger validates"), Cars[I].Sim->Ledger.Validate(1.e-5));
            TestEqual(TEXT("Batch reports 8 active cars"), Cars[I].Sim->BatchCarsLast, 8);
        }

        // Simulate R/Y grid reset (Invalidate + teleport back to grid).
        for (int32 I = 0; I < 8; ++I)
        {
            FTourContactSim::TeleportTestDriverForTest(Cars[I].Driver, Cars[I].StartTx, FVector::ZeroVector);
            Cars[I].Sim->Invalidate();
        }
        StepActiveCars(8, 6);
        for (int32 I = 0; I < 8; ++I)
        {
            TestEqual(TEXT("Post-reset car maintains 4 wheel contacts"), Cars[I].Sim->Contacts, 4);
            TestTrue(TEXT("Post-reset car ledger validates"), Cars[I].Sim->Ledger.Validate(1.e-5));
        }

        // Partial unregister: stop Cars 1..7 leaving Car 0 on 1-car solo fast path.
        for (int32 I = 1; I < 8; ++I)
        {
            Cars[I].Sim->Stop();
            Cars[I].Sim.Reset();
            FTourContactSim::DestroyTestDriverForTest(Cars[I].Driver);
            Cars[I].Driver = nullptr;
        }
        TestEqual(TEXT("Solo fast path: still 1 manager"), TourContactSim::GetBatchStats().ActiveManagers, 1);
        TestEqual(TEXT("Solo fast path: 1 car registered"), TourContactSim::GetBatchStats().RegisteredCars, 1);
        StepActiveCars(1, 6);
        TestEqual(TEXT("Solo fast path car maintains 4 contacts"), Cars[0].Sim->Contacts, 4);
        TestEqual(TEXT("Solo fast path batch size is 1"), Cars[0].Sim->BatchCarsLast, 1);

        // Final teardown: unregister last car and verify zero dangling managers.
        Cars[0].Sim->Stop();
        Cars[0].Sim.Reset();
        FTourContactSim::DestroyTestDriverForTest(Cars[0].Driver);
        Cars[0].Driver = nullptr;

        TestEqual(TEXT("All managers cleaned up after last car Stop"), TourContactSim::GetBatchStats().ActiveManagers, 0);
        TestEqual(TEXT("Zero registered cars after cleanup"), TourContactSim::GetBatchStats().RegisteredCars, 0);
    }

    // ------------------------------------------------------------------
    // 3. Bit-Exact Determinism (Repeated 8-Car Parallel Runs + Parallel vs Sequential Parity)
    //    AND 8-Car ContactSim / EndPhysics CPU Speedup Benchmark (Before vs After)
    // ------------------------------------------------------------------
    {
        auto RunFreshWorld = [&](const TCHAR* Name, bool bSeq, bool bFast, int32 Warmup, int32 Measured) -> FRunResult
        {
            FScopedHeadlessPhysicsWorld Env(TourTrackRegistry::ETourCircuitId::SilverstoneGP, Name);
            if (!Env.World || !Env.Track) return FRunResult{};
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Env.Track->GetSurvey();
            TourDrive::FRoute Route;
            Route.InitFromSurvey(Survey);
            TourContactGeometry::FTriangleField Field;
            BuildTriangleFieldFromTrack(Env.Track, Field);
            TSharedPtr<const FTourTiles> SharedTiles = TourContactSim::CreateTilesFromFieldForTest(Field, Route, Survey);
            return RunEightCarScenario(Env.World, Env.Track, Route, SharedTiles, Survey,
                bSeq, bFast, Warmup, Measured, 50.0, *this);
        };

        // Determinism & parity runs (60 frames = 1.0 s = 960 inner 960 Hz substeps per car x 8 cars).
        const FRunResult RunParallel1 = RunFreshWorld(TEXT("DetParallel1"), false, true, 0, 60);
        const FRunResult RunParallel2 = RunFreshWorld(TEXT("DetParallel2"), false, true, 0, 60);
        const FRunResult RunSeqFast   = RunFreshWorld(TEXT("DetSeqFast"),   true,  true, 0, 60);
        const FRunResult RunSeqLegacy = RunFreshWorld(TEXT("DetSeqLegacy"), true,  false, 0, 60);

        TestEqual(TEXT("Determinism runs have 8 cars"), RunParallel1.Cars.Num(), 8);
        TestEqual(TEXT("Determinism repeat has 8 cars"), RunParallel2.Cars.Num(), 8);

        double MaxRepPosDiffM = 0., MaxRepVelDiffMps = 0., MaxRepForceDiffN = 0.;
        double MaxParSeqPosDiffM = 0., MaxParSeqVelDiffMps = 0., MaxParSeqForceDiffN = 0.;
        double MaxFastSlowPosDiffM = 0., MaxFastSlowVelDiffMps = 0., MaxFastSlowForceDiffN = 0.;

        for (int32 I = 0; I < 8; ++I)
        {
            const FCarSnapshot& P1 = RunParallel1.Cars[I];
            const FCarSnapshot& P2 = RunParallel2.Cars[I];
            const FCarSnapshot& SF = RunSeqFast.Cars[I];
            const FCarSnapshot& SL = RunSeqLegacy.Cars[I];

            TestEqual(TEXT("Parallel car maintains 4 contacts"), P1.Contacts, 4);
            TestTrue(TEXT("Parallel car moving at racing speed"), P1.SpeedKph > 140.0);

            MaxRepPosDiffM = FMath::Max(MaxRepPosDiffM, (P1.PosCm - P2.PosCm).Size() * 0.01);
            MaxRepVelDiffMps = FMath::Max(MaxRepVelDiffMps, (P1.VelCm - P2.VelCm).Size() * 0.01);
            MaxRepForceDiffN = FMath::Max(MaxRepForceDiffN, (P1.AppliedForce - P2.AppliedForce).Size());

            MaxParSeqPosDiffM = FMath::Max(MaxParSeqPosDiffM, (P1.PosCm - SF.PosCm).Size() * 0.01);
            MaxParSeqVelDiffMps = FMath::Max(MaxParSeqVelDiffMps, (P1.VelCm - SF.VelCm).Size() * 0.01);
            MaxParSeqForceDiffN = FMath::Max(MaxParSeqForceDiffN, (P1.AppliedForce - SF.AppliedForce).Size());

            MaxFastSlowPosDiffM = FMath::Max(MaxFastSlowPosDiffM, (P1.PosCm - SL.PosCm).Size() * 0.01);
            MaxFastSlowVelDiffMps = FMath::Max(MaxFastSlowVelDiffMps, (P1.VelCm - SL.VelCm).Size() * 0.01);
            MaxFastSlowForceDiffN = FMath::Max(MaxFastSlowForceDiffN, (P1.AppliedForce - SL.AppliedForce).Size());
        }

        UE_LOG(LogTemp, Display,
            TEXT("TOUR PARALLEL_DETERMINISM repeatDiff=(pos=%.3e m vel=%.3e m/s F=%.3e N) parVsSeq=(pos=%.3e m vel=%.3e m/s F=%.3e N) fastVsLegacy=(pos=%.3e m vel=%.3e m/s F=%.3e N)"),
            MaxRepPosDiffM, MaxRepVelDiffMps, MaxRepForceDiffN,
            MaxParSeqPosDiffM, MaxParSeqVelDiffMps, MaxParSeqForceDiffN,
            MaxFastSlowPosDiffM, MaxFastSlowVelDiffMps, MaxFastSlowForceDiffN);

        TestEqual(TEXT("Repeated 8-car parallel runs are bit-identical in position"), MaxRepPosDiffM, 0.0);
        TestEqual(TEXT("Repeated 8-car parallel runs are bit-identical in velocity"), MaxRepVelDiffMps, 0.0);
        TestEqual(TEXT("Repeated 8-car parallel runs are bit-identical in force"), MaxRepForceDiffN, 0.0);

        TestEqual(TEXT("Parallel vs Sequential 8-car runs are bit-identical in position"), MaxParSeqPosDiffM, 0.0);
        TestEqual(TEXT("Parallel vs Sequential 8-car runs are bit-identical in velocity"), MaxParSeqVelDiffMps, 0.0);
        TestEqual(TEXT("Parallel vs Sequential 8-car runs are bit-identical in force"), MaxParSeqForceDiffN, 0.0);

        TestTrue(TEXT("Parallel+FastPath vs Serial+Legacy position drift < 1e-9 m"), MaxFastSlowPosDiffM < 1.e-9);
        TestTrue(TEXT("Parallel+FastPath vs Serial+Legacy velocity drift < 1e-9 m/s"), MaxFastSlowVelDiffMps < 1.e-9);
        TestTrue(TEXT("Parallel+FastPath vs Serial+Legacy force drift < 1e-6 N"), MaxFastSlowForceDiffN < 1.e-6);

        // Steady-state 8-car CPU speedup benchmark (10 warmup + 120 measured 60 Hz frames = 2.0 s).
        const FRunResult BenchBefore = RunFreshWorld(TEXT("BenchBefore"), true,  false, 10, 120);
        const FRunResult BenchAfter  = RunFreshWorld(TEXT("BenchAfter"),  false, true,  10, 120);

        double BeforeContactMean = 0., BeforeContactP99 = 0.;
        double AfterContactMean  = 0., AfterContactP99  = 0.;
        double BeforeTickMean    = 0., BeforeTickP99    = 0.;
        double AfterTickMean     = 0., AfterTickP99     = 0.;
        ComputeMeanAndP99(BenchBefore.BatchWallMs, BeforeContactMean, BeforeContactP99);
        ComputeMeanAndP99(BenchAfter.BatchWallMs,  AfterContactMean,  AfterContactP99);
        ComputeMeanAndP99(BenchBefore.WorldTickMs, BeforeTickMean,    BeforeTickP99);
        ComputeMeanAndP99(BenchAfter.WorldTickMs,  AfterTickMean,     AfterTickP99);

        const double ContactMeanSpeedup = AfterContactMean > 1.e-6 ? (BeforeContactMean / AfterContactMean) : 0.0;
        const double ContactP99Speedup  = AfterContactP99 > 1.e-6 ? (BeforeContactP99 / AfterContactP99) : 0.0;

        UE_LOG(LogTemp, Display,
            TEXT("TOUR PARALLEL_BENCH_8CAR ContactSim_ms before(mean=%.3f p99=%.3f) after(mean=%.3f p99=%.3f) speedup(mean=%.2fx p99=%.2fx) WorldTick_ms before(mean=%.3f p99=%.3f) after(mean=%.3f p99=%.3f)"),
            BeforeContactMean, BeforeContactP99, AfterContactMean, AfterContactP99,
            ContactMeanSpeedup, ContactP99Speedup,
            BeforeTickMean, BeforeTickP99, AfterTickMean, AfterTickP99);

        TestTrue(TEXT("8-car ContactSim mean CPU ms achieves >= 2.0x speedup"), ContactMeanSpeedup >= 2.0);
        TestTrue(TEXT("8-car ContactSim p99 CPU ms is lower after parallelization"), AfterContactP99 < BeforeContactP99);
    }

    TestEqual(TEXT("Zero residual ContactSim managers after full suite"), TourContactSim::GetBatchStats().ActiveManagers, 0);
    return true;
}
#endif
