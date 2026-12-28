#include "TourStartGantryLights.h"
#include "TourTrack.h"
#include "TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/AutomationTest.h"
#include "ProceduralMeshComponent.h"

namespace
{
    struct FScopedGantryTestWorld
    {
        UWorld* World = nullptr;

        FScopedGantryTestWorld()
        {
            UWorld::InitializationValues IVS;
            IVS.InitializeScenes(true)
               .AllowAudioPlayback(false)
               .RequiresHitProxies(false)
               .CreatePhysicsScene(true)
               .CreateNavigation(false)
               .CreateAISystem(false)
               .ShouldSimulatePhysics(false)
               .EnableTraceCollision(false);

            World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("StartGantryLightsTestWorld"),
                                        nullptr, false, ERHIFeatureLevel::Num, &IVS);
            if (!World) return;
            FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
            Context.SetCurrentWorld(World);
            FURL URL;
            World->InitializeActorsForPlay(URL);
            World->BeginPlay();
        }

        ATourTrack* SpawnCircuit(TourTrackRegistry::ETourCircuitId Id) const
        {
            if (!World) return nullptr;
            ATourTrack* Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
            if (Track)
            {
                Track->SetTrackId(Id);
                Track->FinishSpawning(FTransform::Identity);
            }
            return Track;
        }

        ~FScopedGantryTestWorld()
        {
            if (World)
            {
                GEngine->DestroyWorldContext(World);
                World->DestroyWorld(false);
                World = nullptr;
            }
        }
    };

    float ReadScalar(const UMaterialInstanceDynamic* MID, FName ParamName)
    {
        float Val = -1.f;
        if (MID) MID->GetScalarParameterValue(ParamName, Val);
        return Val;
    }

    FLinearColor ReadColor(const UMaterialInstanceDynamic* MID, FName ParamName)
    {
        FLinearColor Val = FLinearColor::Black;
        if (MID) MID->GetVectorParameterValue(ParamName, Val);
        return Val;
    }
} // namespace

// Deterministic pure-C++ state machine verification across Race, Spectate, Solo Qualifying,
// Pause freeze, Menu Showcase, Restart (ReturnToGrid), and ACES-safe named constants.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStartGantryLightsStateMachineTest,
    "UnrealTour.Track.StartGantryLightsStateMachine",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStartGantryLightsStateMachineTest::RunTest(const FString&)
{
    using namespace TourStart;
    using namespace TourStartGantry;

    // 1. Named optical & timing constants sanity (ACES-safe crimson & emerald, FIA spacing)
    TestEqual(TEXT("FIA gantry pod count is 5"), FConfig::PodCount, 5);
    TestTrue(TEXT("Green GO hold duration is 3.0 s"), FMath::IsNearlyEqual(FConfig::GreenGoHoldDurationS, 3.0, 1e-6));
    TestTrue(TEXT("ACES-safe crimson red keeps G very low and B > G to avoid orange shift"),
        FConfig::RedLitColor.R >= 0.95f && FConfig::RedLitColor.G <= 0.015f && FConfig::RedLitColor.B > FConfig::RedLitColor.G);
    TestTrue(TEXT("ACES-safe emerald green has strong G and low R"),
        FConfig::GreenLitColor.G >= 0.90f && FConfig::GreenLitColor.R <= 0.05f && FConfig::GreenLitColor.B >= 0.10f);
    TestTrue(TEXT("Unlit smoked glass has zero glow and dark base reflectance"),
        FConfig::OffGlow == 0.0f && FConfig::RedOffColor.R < 0.05f && FConfig::GreenOffColor.G < 0.05f);
    TestTrue(TEXT("Active glows are strongly emissive for bright daylight legibility"),
        FConfig::RedLitGlow >= 8.0f && FConfig::GreenLitGlow >= 8.0f);

    // 2. Full standing-start sequence (Race / Spectate): 0 -> 1 -> 2 -> 3 -> 4 -> 5 red -> 0 red + green (3.0 s) -> 0 all off
    FTourStartSequenceState Seq;
    Seq.Reset(true);

    TArray<FStartGantryLightState> ObservedTransitions;
    FStartGantryLightState Prev = EvaluateGantryState(Seq, false);
    ObservedTransitions.Add(Prev);
    TestEqual(TEXT("Staging T=0 starts with 0 red pods"), Prev.LitRedPods, 0);
    TestFalse(TEXT("Staging T=0 starts with green OFF"), Prev.bGreenLit);

    constexpr double Dt = 1.0 / 60.0;
    double FirstRedTime[FConfig::PodCount] = {-1.0, -1.0, -1.0, -1.0, -1.0};
    double GreenOnTime = -1.0;
    double GreenOffTime = -1.0;

    for (int32 Step = 1; Step <= 900; ++Step) // 15.0 s total
    {
        Seq.Advance(Dt, false);
        const FStartGantryLightState Cur = EvaluateGantryState(Seq, false);

        // Red and green must NEVER be illuminated simultaneously
        TestFalse(TEXT("Red pods and green GO are mutually exclusive"),
            Cur.LitRedPods > 0 && Cur.bGreenLit);

        if (Cur != Prev)
        {
            ObservedTransitions.Add(Cur);
            Prev = Cur;
        }
        if (Cur.LitRedPods >= 1 && Cur.LitRedPods <= FConfig::PodCount && FirstRedTime[Cur.LitRedPods - 1] < 0.0)
        {
            FirstRedTime[Cur.LitRedPods - 1] = Seq.ElapsedS;
        }
        if (Cur.bGreenLit && GreenOnTime < 0.0)
        {
            GreenOnTime = Seq.ElapsedS;
        }
        if (!Cur.bGreenLit && GreenOnTime >= 0.0 && GreenOffTime < 0.0)
        {
            GreenOffTime = Seq.ElapsedS;
        }

        // Verify Menu Showcase ALWAYS forces all pods OFF even mid-countdown / mid-GO
        const FStartGantryLightState MenuState = EvaluateGantryState(Seq, /*bInMenuShowcase=*/true);
        TestEqual(TEXT("Menu showcase forces 0 red pods"), MenuState.LitRedPods, 0);
        TestFalse(TEXT("Menu showcase forces green OFF"), MenuState.bGreenLit);
    }

    // Verify exact transition sequence: {0,F} -> {1,F} -> {2,F} -> {3,F} -> {4,F} -> {5,F} -> {0,T} -> {0,F}
    const FStartGantryLightState Expected[] = {
        {0, false}, {1, false}, {2, false}, {3, false}, {4, false}, {5, false}, {0, true}, {0, false}
    };
    TestEqual(TEXT("Standing start produces exact 8 gantry state transitions"),
        ObservedTransitions.Num(), int32(UE_ARRAY_COUNT(Expected)));
    for (int32 I = 0; I < FMath::Min(ObservedTransitions.Num(), int32(UE_ARRAY_COUNT(Expected))); ++I)
    {
        TestTrue(FString::Printf(TEXT("Transition[%d] matches expected (red=%d green=%d)"),
            I, Expected[I].LitRedPods, Expected[I].bGreenLit ? 1 : 0),
            ObservedTransitions[I] == Expected[I]);
    }

    // Verify exact 1 Hz red cadence (5, 6, 7, 8, 9 s), instant lights-out + green at 10.0 s, green off at 13.0 s
    for (int32 I = 0; I < FConfig::PodCount; ++I)
    {
        const double TargetS = 5.0 + double(I);
        TestTrue(FString::Printf(TEXT("Red pod %d illuminates at T=%.1f s (actual=%.3f s)"), I + 1, TargetS, FirstRedTime[I]),
            FMath::Abs(FirstRedTime[I] - TargetS) <= Dt + 1e-4);
    }
    TestTrue(TEXT("Green GO illuminates instantaneously at lights-out T=10.0 s"),
        FMath::Abs(GreenOnTime - 10.0) <= Dt + 1e-4);
    TestTrue(TEXT("Green GO extinguishes cleanly at T=13.0 s (after 3.0 s hold)"),
        FMath::Abs(GreenOffTime - (10.0 + FConfig::GreenGoHoldDurationS)) <= Dt + 1e-4);

    // 3. Pause freeze at Red 3 preserves exact state until resumed
    Seq.Reset(true);
    Seq.Advance(7.2, false);
    TestTrue(TEXT("Paused check starts at Red 3"), EvaluateGantryState(Seq) == FStartGantryLightState{3, false});
    Seq.Advance(3.0, /*bPaused=*/true);
    TestTrue(TEXT("While paused, gantry stays frozen at Red 3"), EvaluateGantryState(Seq) == FStartGantryLightState{3, false});
    Seq.Advance(2.0, /*bPaused=*/false); // ElapsedS = 9.2 -> All 5 Red
    TestTrue(TEXT("Resuming advances cleanly to All 5 Red"), EvaluateGantryState(Seq) == FStartGantryLightState{5, false});

    // 4. Restart Race (ReturnToGrid) from mid-GO and Active resets cleanly to 0 and repeats full cycle
    Seq.Advance(1.0, false); // ElapsedS = 10.2 -> Green GO
    TestTrue(TEXT("Before ReturnToGrid, green GO is lit"), EvaluateGantryState(Seq) == FStartGantryLightState{0, true});
    Seq.Reset(true); // ReturnToGrid()
    TestTrue(TEXT("ReturnToGrid resets immediately to all pods OFF"), EvaluateGantryState(Seq) == FStartGantryLightState{0, false});
    Seq.Advance(5.1, false);
    TestTrue(TEXT("Fresh cycle after ReturnToGrid lights Red 1"), EvaluateGantryState(Seq) == FStartGantryLightState{1, false});

    // 5. Solo Qualifying (Instant Green): red strictly OFF, green GO briefly on launch for 3.0 s, then all OFF
    FTourStartSequenceState Quali;
    Quali.Reset(false); // SkipImmediate -> RaceElapsedS = 0.0
    TestTrue(TEXT("Solo Qualifying launch illuminates green GO with 0 red"),
        EvaluateGantryState(Quali, false, true) == FStartGantryLightState{0, true});
    TestTrue(TEXT("Solo Qualifying with instant-green pulse disabled stays all OFF"),
        EvaluateGantryState(Quali, false, false) == FStartGantryLightState{0, false});
    Quali.Advance(2.9, false);
    TestTrue(TEXT("Solo Qualifying keeps green GO through 2.9 s"),
        EvaluateGantryState(Quali, false, true) == FStartGantryLightState{0, true});
    Quali.Advance(0.2, false); // RaceElapsedS = 3.1 s
    TestTrue(TEXT("Solo Qualifying extinguishes green GO after 3.0 s for normal laps"),
        EvaluateGantryState(Quali, false, true) == FStartGantryLightState{0, false});

    // 6. NaN / negative RaceElapsedS safety
    FTourStartSequenceState BadSeq;
    BadSeq.SkipImmediate();
    BadSeq.RaceElapsedS = NAN;
    TestTrue(TEXT("NaN RaceElapsedS safely resolves to all pods OFF"),
        EvaluateGantryState(BadSeq, false, true) == FStartGantryLightState{0, false});
    BadSeq.RaceElapsedS = -1.0;
    TestTrue(TEXT("Negative RaceElapsedS safely resolves to all pods OFF"),
        EvaluateGantryState(BadSeq, false, true) == FStartGantryLightState{0, false});

    return true;
}

// Live ATourTrack verification on BOTH Silverstone GP and Spa-Francorchamps:
// validates 7-section 3D FIA gantry mesh, outward -X lens normals, left-to-right pod order,
// valid zero-null MIDs, real-time MID parameter sync, dirty-checking, visibility toggle, and reset.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourStartGantryLightsCircuitsTest,
    "UnrealTour.Track.StartGantryLightsCircuits",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourStartGantryLightsCircuitsTest::RunTest(const FString&)
{
    using namespace TourStart;
    using namespace TourStartGantry;
    using TourTrackRegistry::ETourCircuitId;

    FScopedGantryTestWorld Env;
    if (!TestNotNull(TEXT("Scoped headless test world created"), Env.World))
    {
        return false;
    }

    struct FCircuitCase
    {
        ETourCircuitId Id;
        const TCHAR* Label;
        double MinClearanceCm;
    };
    const FCircuitCase Cases[] = {
        {ETourCircuitId::SilverstoneGP,    TEXT("Silverstone GP"),    550.0},
        {ETourCircuitId::SpaFrancorchamps, TEXT("Spa-Francorchamps"), 550.0},
        {ETourCircuitId::SuzukaGP,         TEXT("Suzuka Circuit"),    550.0},
        {ETourCircuitId::MonzaGP,          TEXT("Monza GP"),          550.0},
    };

    for (const FCircuitCase& C : Cases)
    {
        ATourTrack* Track = Env.SpawnCircuit(C.Id);
        if (!TestNotNull(FString::Printf(TEXT("%s ATourTrack spawned"), C.Label), Track))
        {
            continue;
        }

        UProceduralMeshComponent* GantryMesh = Track->GetStartGantryLights();
        TestNotNull(FString::Printf(TEXT("%s StartGantryLights component exists"), C.Label), GantryMesh);
        if (!GantryMesh)
        {
            Track->Destroy();
            continue;
        }

        // 1. Mesh geometry, collision, clearance & left-to-right pod layout
        TestEqual(FString::Printf(TEXT("%s StartGantryLights has NoCollision"), C.Label),
            GantryMesh->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
        TestEqual(FString::Printf(TEXT("%s StartGantryLights has all 7 sections (1 housing + 5 red + 1 green)"), C.Label),
            GantryMesh->GetNumSections(), FConfig::TotalSectionCount);

        double PrevPodMeanY = -1e9;
        for (int32 Sec = 0; Sec < FConfig::TotalSectionCount; ++Sec)
        {
            const FProcMeshSection* S = GantryMesh->GetProcMeshSection(Sec);
            TestNotNull(FString::Printf(TEXT("%s section %d exists"), C.Label, Sec), S);
            if (!S) continue;
            TestTrue(FString::Printf(TEXT("%s section %d has triangles"), C.Label, Sec), S->ProcIndexBuffer.Num() >= 12);
            TestFalse(FString::Printf(TEXT("%s section %d collision disabled"), C.Label, Sec), S->bEnableCollision);

            if (Sec >= FConfig::RedPodSectionBase && Sec < FConfig::RedPodSectionBase + FConfig::PodCount)
            {
                double SumY = 0.0;
                double MaxNormalX = -2.0;
                for (const FProcMeshVertex& V : S->ProcVertexBuffer)
                {
                    SumY += V.Position.Y;
                    MaxNormalX = FMath::Max(MaxNormalX, double(V.Normal.X));
                }
                const double MeanY = SumY / double(FMath::Max(1, S->ProcVertexBuffer.Num()));
                TestTrue(FString::Printf(TEXT("%s red pod %d ordered left-to-right (Y=%.1f > prev=%.1f)"),
                    C.Label, Sec - FConfig::RedPodSectionBase + 1, MeanY, PrevPodMeanY), MeanY > PrevPodMeanY + 50.0);
                TestTrue(FString::Printf(TEXT("%s red pod %d normals face -X toward grid (maxNx=%.3f < -0.7)"),
                    C.Label, Sec - FConfig::RedPodSectionBase + 1, MaxNormalX), MaxNormalX < -0.7);
                PrevPodMeanY = MeanY;
            }
        }

        // Verify FIA overhead clearance above Station 0 tarmac >= 5.5 m
        const double RoadZCm = Track->GetStartGridTransform(0.0).GetLocation().Z;
        const double PodLowestWorldZCm = GantryMesh->GetComponentLocation().Z + (FConfig::PodCenterZCm - 0.5 * FConfig::PodHeightCm);
        const double ClearanceCm = PodLowestWorldZCm - RoadZCm;
        TestTrue(FString::Printf(TEXT("%s gantry pod clearance %.1f cm >= %.1f cm FIA minimum"),
            C.Label, ClearanceCm, C.MinClearanceCm), ClearanceCm >= C.MinClearanceCm);

        // 2. Zero-null cached MIDs
        TestNotNull(FString::Printf(TEXT("%s housing MID non-null"), C.Label), Track->GetStartLightHousingMID());
        TestNotNull(FString::Printf(TEXT("%s green GO MID non-null"), C.Label), Track->GetStartLightGreenMID());
        const auto& RedMIDs = Track->GetStartLightRedMIDs();
        TestEqual(FString::Printf(TEXT("%s caches exactly 5 red pod MIDs"), C.Label), RedMIDs.Num(), FConfig::PodCount);
        for (int32 I = 0; I < RedMIDs.Num(); ++I)
        {
            TestNotNull(FString::Printf(TEXT("%s red pod %d MID non-null"), C.Label, I + 1), RedMIDs[I].Get());
        }

        // 3. Initial state is cleanly OFF with 0 updates
        TestTrue(TEXT("Initial gantry state is all OFF"), Track->GetStartLightsState() == FStartGantryLightState{0, false});
        TestEqual(TEXT("Initial update count is 0"), Track->GetStartLightUpdateCount(), 0);
        for (int32 I = 0; I < RedMIDs.Num(); ++I)
        {
            TestTrue(TEXT("Initial red MID glow is 0"), FMath::IsNearlyEqual(ReadScalar(RedMIDs[I], TEXT("Glow")), 0.0f, 1e-4f));
        }
        TestTrue(TEXT("Initial green MID glow is 0"), FMath::IsNearlyEqual(ReadScalar(Track->GetStartLightGreenMID(), TEXT("Glow")), 0.0f, 1e-4f));

        // 4. Real-time sequence sync + dirty-checking verification
        FTourStartSequenceState Seq;
        Seq.Reset(true);
        Track->SyncStartLights(Seq, false); // still {0, false} -> dirty check skips update!
        TestEqual(FString::Printf(TEXT("%s staging sync skips redundant MID writes"), C.Label),
            Track->GetStartLightUpdateCount(), 0);

        // Step sequentially through Red 1 -> Red 5
        int32 ExpectedUpdates = 0;
        for (int32 TargetRed = 1; TargetRed <= FConfig::PodCount; ++TargetRed)
        {
            Seq.Reset(true);
            Seq.Advance(4.5 + double(TargetRed), false); // 5.5, 6.5, 7.5, 8.5, 9.5 s
            Track->SyncStartLights(Seq, false);
            ++ExpectedUpdates;
            TestEqual(FString::Printf(TEXT("%s Red %d updates MIDs once"), C.Label, TargetRed),
                Track->GetStartLightUpdateCount(), ExpectedUpdates);

            // Second tick in same state must NOT rewrite MIDs
            Track->SyncStartLights(Seq, false);
            TestEqual(FString::Printf(TEXT("%s Red %d duplicate tick performs 0 MID writes"), C.Label, TargetRed),
                Track->GetStartLightUpdateCount(), ExpectedUpdates);

            for (int32 I = 0; I < RedMIDs.Num(); ++I)
            {
                const float ExpectedGlow = (I < TargetRed) ? FConfig::RedLitGlow : FConfig::OffGlow;
                const FLinearColor ExpectedColor = (I < TargetRed) ? FConfig::RedLitColor : FConfig::RedOffColor;
                TestTrue(FString::Printf(TEXT("%s Red %d pod %d Glow=%.1f"), C.Label, TargetRed, I + 1, ExpectedGlow),
                    FMath::IsNearlyEqual(ReadScalar(RedMIDs[I], TEXT("Glow")), ExpectedGlow, 1e-3f));
                TestTrue(FString::Printf(TEXT("%s Red %d pod %d Color matches"), C.Label, TargetRed, I + 1),
                    ReadColor(RedMIDs[I], TEXT("Color")).Equals(ExpectedColor, 1e-3f));
            }
            TestTrue(FString::Printf(TEXT("%s Red %d keeps green OFF"), C.Label, TargetRed),
                FMath::IsNearlyEqual(ReadScalar(Track->GetStartLightGreenMID(), TEXT("Glow")), 0.0f, 1e-4f));
        }

        // Lights Out -> Green GO!
        Seq.Advance(0.7, false); // 10.2 s
        Track->SyncStartLights(Seq, false);
        ++ExpectedUpdates;
        TestEqual(FString::Printf(TEXT("%s Green GO updates MIDs once"), C.Label),
            Track->GetStartLightUpdateCount(), ExpectedUpdates);
        for (int32 I = 0; I < RedMIDs.Num(); ++I)
        {
            TestTrue(FString::Printf(TEXT("%s Green GO snaps red pod %d OFF"), C.Label, I + 1),
                FMath::IsNearlyEqual(ReadScalar(RedMIDs[I], TEXT("Glow")), 0.0f, 1e-4f));
        }
        TestTrue(FString::Printf(TEXT("%s Green GO lights green MID"), C.Label),
            FMath::IsNearlyEqual(ReadScalar(Track->GetStartLightGreenMID(), TEXT("Glow")), FConfig::GreenLitGlow, 1e-3f));
        TestTrue(FString::Printf(TEXT("%s Green GO sets emerald color"), C.Label),
            ReadColor(Track->GetStartLightGreenMID(), TEXT("Color")).Equals(FConfig::GreenLitColor, 1e-3f));

        // After 3.0 s racing -> all OFF
        Seq.Advance(3.0, false); // 13.2 s
        Track->SyncStartLights(Seq, false);
        ++ExpectedUpdates;
        TestTrue(FString::Printf(TEXT("%s post-GO active racing turns green OFF"), C.Label),
            FMath::IsNearlyEqual(ReadScalar(Track->GetStartLightGreenMID(), TEXT("Glow")), 0.0f, 1e-4f));

        // Clean ResetStartLights from Red 5 -> all OFF
        Track->SetStartLightsState(5, false);
        TestEqual(FString::Printf(TEXT("%s SetStartLightsState(5, false) active"), C.Label),
            Track->GetStartLightsState().LitRedPods, 5);
        Track->ResetStartLights();
        TestTrue(FString::Printf(TEXT("%s ResetStartLights turns all pods OFF"), C.Label),
            Track->GetStartLightsState() == FStartGantryLightState{0, false});
        for (int32 I = 0; I < RedMIDs.Num(); ++I)
        {
            TestTrue(FString::Printf(TEXT("%s post-reset red pod %d Glow=0"), C.Label, I + 1),
                FMath::IsNearlyEqual(ReadScalar(RedMIDs[I], TEXT("Glow")), 0.0f, 1e-4f));
        }
        TestTrue(FString::Printf(TEXT("%s post-reset green Glow=0"), C.Label),
            FMath::IsNearlyEqual(ReadScalar(Track->GetStartLightGreenMID(), TEXT("Glow")), 0.0f, 1e-4f));

        // Track rendering visibility toggle includes StartGantryLights
        Track->SetTrackRenderingVisible(false);
        TestFalse(FString::Printf(TEXT("%s SetTrackRenderingVisible(false) hides StartGantryLights"), C.Label),
            GantryMesh->IsVisible());
        Track->SetTrackRenderingVisible(true);
        TestTrue(FString::Printf(TEXT("%s SetTrackRenderingVisible(true) restores StartGantryLights"), C.Label),
            GantryMesh->IsVisible());

        Track->Destroy();
    }

    return true;
}
#endif
