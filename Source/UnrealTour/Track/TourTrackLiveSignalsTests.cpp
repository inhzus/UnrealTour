#include "TourTrackLiveSignals.h"
#include "TourTrack.h"
#include "TourTrackRegistry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"

namespace
{
    TourCircuitSignals::FLiveCircuitSignalSnapshot MakeGreenSnapshot(float TrackLengthM)
    {
        TourCircuitSignals::FLiveCircuitSignalSnapshot Snap;
        Snap.bValid = true;
        Snap.TrackLengthM = TrackLengthM;
        Snap.GlobalFlag = TourCircuitSignals::EFiaFlagState::Green;
        for (int32 S = 0; S < TourCircuitSignals::SectorCount; ++S)
        {
            Snap.SectorFlags[S] = TourCircuitSignals::EFiaFlagState::Green;
        }
        Snap.WindWorldMps = FVector2f(4.0f, 0.0f);
        Snap.WindSpeedMps = 4.0f;
        Snap.WindYawDeg = 0.0f;
        Snap.WindTier = TourCircuitSignals::EWindSpeedTier::Moderate;
        Snap.BlinkPhase01 = 1.0f;
        Snap.bRenderStabilityFreeze = false;
        Snap.bInMenuShowcase = false;
        return Snap;
    }

    UWorld* CreateLiveSignalsTestWorld(const TCHAR* Name, FWorldContext*& OutContext)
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

        UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, FName(Name),
                                            nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World)
        {
            return nullptr;
        }
        OutContext = &GEngine->CreateNewWorldContext(EWorldType::Game);
        OutContext->SetCurrentWorld(World);
        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->BeginPlay();
        return World;
    }

    void DestroyLiveSignalsTestWorld(UWorld* World)
    {
        if (World)
        {
            GEngine->DestroyWorldContext(World);
            World->DestroyWorld(false);
        }
    }
} // namespace

// 1. Pure Track Live Signals logic: blink gating, start-straight tagging, 5-deg deadzone, 2 Hz throttle, freeze lock, swivel math.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackLiveSignalsPureLogicTest,
    "UnrealTour.Track.LiveSignals.PureLogicAndThrottle",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackLiveSignalsPureLogicTest::RunTest(const FString&)
{
    using namespace TourTrackLiveSignals;
    using namespace TourCircuitSignals;

    // Blink gating: only Yellow, DoubleYellow, and Blue blink; steady flags always resolve Blink = 1.0f (0 steady-state uploads).
    TestFalse(TEXT("Off does not blink"), FlagStateUsesBlink(EFiaFlagState::Off));
    TestFalse(TEXT("Green does not blink"), FlagStateUsesBlink(EFiaFlagState::Green));
    TestTrue(TEXT("Yellow blinks"), FlagStateUsesBlink(EFiaFlagState::Yellow));
    TestTrue(TEXT("DoubleYellow blinks"), FlagStateUsesBlink(EFiaFlagState::DoubleYellow));
    TestFalse(TEXT("SurfaceSlippery does not blink"), FlagStateUsesBlink(EFiaFlagState::SurfaceSlippery));
    TestTrue(TEXT("Blue blinks"), FlagStateUsesBlink(EFiaFlagState::Blue));
    TestFalse(TEXT("Checkered does not blink"), FlagStateUsesBlink(EFiaFlagState::Checkered));
    TestFalse(TEXT("White does not blink"), FlagStateUsesBlink(EFiaFlagState::White));

    TestEqual(TEXT("Green effective blink locked 1.0 when snapshot blink low"),
        ResolveEffectivePanelBlink(EFiaFlagState::Green, 0.25f), 1.0f);
    TestEqual(TEXT("Yellow effective blink tracks 0.25"),
        ResolveEffectivePanelBlink(EFiaFlagState::Yellow, 0.25f), 0.25f);
    TestEqual(TEXT("DoubleYellow effective blink tracks 1.0"),
        ResolveEffectivePanelBlink(EFiaFlagState::DoubleYellow, 1.0f), 1.0f);

    // Start-straight panel tagging selects at most 2 panels closest to Station 0 across wrap-around.
    TArray<FMarshalPanelMetadata> Panels;
    Panels.Add({ 260.f,  0, false });
    Panels.Add({ 1400.f, 0, false });
    Panels.Add({ 3200.f, 1, false });
    Panels.Add({ 5680.f, 2, false }); // -211 m from S/F on 5891 m loop
    Panels.Add({ 5400.f, 2, false }); // -491 m from S/F
    TagStartStraightPanels(Panels, 5891.f);
    TestTrue(TEXT("Panel 0 (+260 m) tagged start straight"), Panels[0].bStartStraightPanel);
    TestFalse(TEXT("Panel 1 (+1400 m) not start straight"), Panels[1].bStartStraightPanel);
    TestFalse(TEXT("Panel 2 (+3200 m) not start straight"), Panels[2].bStartStraightPanel);
    TestTrue(TEXT("Panel 3 (5680 m / -211 m) tagged start straight"), Panels[3].bStartStraightPanel);
    TestFalse(TEXT("Panel 4 (5400 m / -491 m) capped beyond 2 nearest"), Panels[4].bStartStraightPanel);

    // Windsock 5-deg deadzone, 2 Hz throttle, and RenderStabilityFreeze 0-update guard.
    TestFalse(TEXT("RenderStabilityFreeze blocks uninitialized windsock update"),
        ShouldUpdateWindsocks(false, 0.f, -18.f, -1.0, 10.0, 90.f, 0.f, true));
    TestFalse(TEXT("RenderStabilityFreeze blocks huge wind change"),
        ShouldUpdateWindsocks(true, 0.f, -18.f, 1.0, 10.0, 180.f, 0.f, true));
    TestTrue(TEXT("Uninitialized unfrozen windsock updates immediately"),
        ShouldUpdateWindsocks(false, 0.f, -18.f, -1.0, 0.0, 45.f, -6.f, false));
    TestFalse(TEXT("4.9 deg yaw delta rejected by 5 deg deadzone"),
        ShouldUpdateWindsocks(true, 45.f, -6.f, 1.0, 2.0, 49.9f, -6.f, false));
    TestFalse(TEXT("Wrap-around 3.0 deg delta (+179 -> -178) rejected by deadzone"),
        ShouldUpdateWindsocks(true, 179.f, -6.f, 1.0, 2.0, -178.f, -6.f, false));
    TestFalse(TEXT("10 deg yaw delta throttled at 0.30 s (< 0.50 s / 2 Hz)"),
        ShouldUpdateWindsocks(true, 45.f, -6.f, 1.0, 1.30, 55.f, -6.f, false));
    TestTrue(TEXT("5.1 deg yaw delta allowed after >= 0.50 s"),
        ShouldUpdateWindsocks(true, 45.f, -6.f, 1.0, 1.51, 50.1f, -6.f, false));
    TestTrue(TEXT("Droop tier change allowed after >= 0.50 s even with 0 deg yaw delta"),
        ShouldUpdateWindsocks(true, 45.f, -18.f, 1.0, 1.55, 45.f, -6.f, false));

    // Cone world transform orientation: local +X points downwind with downward droop for negative pitch.
    FWindsockMount Mount;
    Mount.SwivelWorldPos = FVector(1000.0, 2000.0, 554.0);
    Mount.Scale3D = FVector::OneVector;

    const FTransform CalmXf = ComputeWindsockConeWorldTransform(Mount, 90.0f, GetWindsockDroopPitchDeg(EWindSpeedTier::Calm));
    const FVector CalmDir = CalmXf.GetRotation().RotateVector(FVector::ForwardVector);
    TestTrue(TEXT("Calm cone pivot stays at swivel Z=554 cm"), CalmXf.GetLocation().Equals(Mount.SwivelWorldPos, 1.e-3));
    TestTrue(TEXT("Calm cone yaw=90 deg points along +Y downwind"), CalmDir.Y > 0.80 && FMath::Abs(CalmDir.X) < 1.e-3);
    TestTrue(TEXT("Calm cone droop=-32 deg pitches local +X downward (Z < -0.5)"), CalmDir.Z < -0.50);

    const FTransform GaleXf = ComputeWindsockConeWorldTransform(Mount, 0.0f, GetWindsockDroopPitchDeg(EWindSpeedTier::Gale));
    const FVector GaleDir = GaleXf.GetRotation().RotateVector(FVector::ForwardVector);
    TestTrue(TEXT("Gale cone yaw=0 deg droop=0 deg flies horizontal along +X"),
        GaleDir.X > 0.999 && FMath::Abs(GaleDir.Z) < 1.e-3);

    return true;
}

// 2. Full 4-circuit registration, material/collision/WPO/shadow guardrails, steady-state 0 uploads & freeze 0 updates.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackLiveSignalsFourCircuitsTest,
    "UnrealTour.Track.LiveSignals.AllFourCircuitsContracts",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTrackLiveSignalsFourCircuitsTest::RunTest(const FString&)
{
    using namespace TourTrackLiveSignals;
    using namespace TourCircuitSignals;

    // Verify the 3 new Wave 1A assets exist and load cleanly.
    TestNotNull(TEXT("M_MarshalLED_Dynamic asset loads"),
        LoadObject<UMaterialInterface>(nullptr, TourTrackLiveSignals::FConfig::DynamicMarshalLedMatPath));
    TestNotNull(TEXT("SM_ArchKit_FIA_WindsockMast asset loads"),
        LoadObject<UStaticMesh>(nullptr, TourTrackLiveSignals::FConfig::WindsockMastMeshPath));
    TestNotNull(TEXT("SM_ArchKit_FIA_WindsockCone asset loads"),
        LoadObject<UStaticMesh>(nullptr, TourTrackLiveSignals::FConfig::WindsockConeMeshPath));

    struct FCircuitExpectation
    {
        TourTrackRegistry::ETourCircuitId Id;
        const TCHAR* Label;
        int32 ExpectedPanels;
        int32 ExpectedWindsocks;
    };
    static constexpr FCircuitExpectation Circuits[] = {
        { TourTrackRegistry::ETourCircuitId::SilverstoneGP,    TEXT("Silverstone"), 18, 5 },
        { TourTrackRegistry::ETourCircuitId::SpaFrancorchamps, TEXT("Spa"),         25, 5 },
        { TourTrackRegistry::ETourCircuitId::SuzukaGP,         TEXT("Suzuka"),      23, 4 }, // 18 bends + 5 extra; 1 of 5 windsock specs masked by SuzukaMask
        { TourTrackRegistry::ETourCircuitId::MonzaGP,          TEXT("Monza"),       24, 5 },
    };

    int32 TotalPanels = 0;
    int32 TotalWindsocks = 0;

    for (const FCircuitExpectation& Spec : Circuits)
    {
        FWorldContext* Context = nullptr;
        UWorld* World = CreateLiveSignalsTestWorld(*FString::Printf(TEXT("LiveSignals_%s"), Spec.Label), Context);
        if (!TestNotNull(FString::Printf(TEXT("%s: Test world created"), Spec.Label), World))
        {
            return false;
        }

        ATourTrack* Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
        if (Track)
        {
            Track->SetTrackId(Spec.Id);
            Track->FinishSpawning(FTransform::Identity);
        }

        if (!TestNotNull(FString::Printf(TEXT("%s: ATourTrack spawned"), Spec.Label), Track))
        {
            DestroyLiveSignalsTestWorld(World);
            return false;
        }

        UInstancedStaticMeshComponent* PanelsISM = Track->GetLiveMarshalPanelsISM();
        UInstancedStaticMeshComponent* MastsISM  = Track->GetLiveWindsockMastsISM();
        UInstancedStaticMeshComponent* ConesISM  = Track->GetLiveWindsockConesISM();
        const FRuntimeState& Runtime = Track->GetLiveSignalRuntime();

        const bool bHasComps =
            TestNotNull(FString::Printf(TEXT("%s: LiveMarshalPanelsISM registered"), Spec.Label), PanelsISM) &&
            TestNotNull(FString::Printf(TEXT("%s: LiveWindsockMastsISM registered"), Spec.Label), MastsISM) &&
            TestNotNull(FString::Printf(TEXT("%s: LiveWindsockConesISM registered"), Spec.Label), ConesISM);

        if (bHasComps)
        {
            // Registration counts.
            TestEqual(FString::Printf(TEXT("%s: Marshal LED panel count"), Spec.Label),
                PanelsISM->GetInstanceCount(), Spec.ExpectedPanels);
            TestEqual(FString::Printf(TEXT("%s: Marshal panel metadata count"), Spec.Label),
                Runtime.PanelMeta.Num(), Spec.ExpectedPanels);
            TestEqual(FString::Printf(TEXT("%s: Windsock mast count"), Spec.Label),
                MastsISM->GetInstanceCount(), Spec.ExpectedWindsocks);
            TestEqual(FString::Printf(TEXT("%s: Windsock cone count"), Spec.Label),
                ConesISM->GetInstanceCount(), Spec.ExpectedWindsocks);
            TestEqual(FString::Printf(TEXT("%s: Windsock mount metadata count"), Spec.Label),
                Runtime.WindsockMounts.Num(), Spec.ExpectedWindsocks);

            TotalPanels += PanelsISM->GetInstanceCount();
            TotalWindsocks += ConesISM->GetInstanceCount();

            // Zero collision, WpoDisableDistanceCm == 1, Static VSM, Cone bCastShadow == false.
            TestEqual(FString::Printf(TEXT("%s: Panels NoCollision"), Spec.Label),
                PanelsISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
            TestEqual(FString::Printf(TEXT("%s: Panels WpoDisableDistance == 1"), Spec.Label),
                PanelsISM->WorldPositionOffsetDisableDistance, 1);
            TestFalse(FString::Printf(TEXT("%s: Panels zero WPO evaluation"), Spec.Label),
                PanelsISM->bEvaluateWorldPositionOffset);
            TestEqual(FString::Printf(TEXT("%s: Panels Static VSM"), Spec.Label),
                PanelsISM->ShadowCacheInvalidationBehavior, EShadowCacheInvalidationBehavior::Static);
            TestEqual(FString::Printf(TEXT("%s: Panels NumCustomDataFloats == 2"), Spec.Label),
                PanelsISM->NumCustomDataFloats, 2);

            // Verify M_MarshalLED_Dynamic bound to "MarshalLED" slot.
            bool bDynamicMatBound = false;
            if (UStaticMesh* PanelMesh = PanelsISM->GetStaticMesh())
            {
                const TArray<FStaticMaterial>& Slots = PanelMesh->GetStaticMaterials();
                for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
                {
                    if (Slots[SlotIdx].MaterialSlotName.ToString().Equals(
                            TourTrackLiveSignals::FConfig::MarshalLedMaterialSlotName, ESearchCase::IgnoreCase))
                    {
                        UMaterialInterface* BoundMat = PanelsISM->GetMaterial(SlotIdx);
                        bDynamicMatBound = BoundMat && BoundMat->GetName().Contains(TEXT("M_MarshalLED_Dynamic"));
                        break;
                    }
                }
            }
            TestTrue(FString::Printf(TEXT("%s: M_MarshalLED_Dynamic bound on MarshalLED slot"), Spec.Label),
                bDynamicMatBound);

            TestEqual(FString::Printf(TEXT("%s: WindsockMast NoCollision"), Spec.Label),
                MastsISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
            TestEqual(FString::Printf(TEXT("%s: WindsockMast WpoDisableDistance == 1"), Spec.Label),
                MastsISM->WorldPositionOffsetDisableDistance, 1);
            TestTrue(FString::Printf(TEXT("%s: WindsockMast bCastShadow == true"), Spec.Label),
                bool(MastsISM->CastShadow));

            TestEqual(FString::Printf(TEXT("%s: WindsockCone NoCollision"), Spec.Label),
                ConesISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
            TestEqual(FString::Printf(TEXT("%s: WindsockCone WpoDisableDistance == 1"), Spec.Label),
                ConesISM->WorldPositionOffsetDisableDistance, 1);
            TestFalse(FString::Printf(TEXT("%s: WindsockCone zero WPO evaluation"), Spec.Label),
                ConesISM->bEvaluateWorldPositionOffset);
            TestFalse(FString::Printf(TEXT("%s: WindsockCone bCastShadow == false"), Spec.Label),
                bool(ConesISM->CastShadow));

            // Runtime dirty-checking, steady-state 0 uploads & RenderStabilityFreeze 0 updates (tested on every track!).
            FRuntimeState& MutableRT = Track->GetMutableLiveSignalRuntime();
            MutableRT.bHasTimeOverride = true;
            MutableRT.TimeOverrideSec = 10.0;

            const float TrackLenM = float(Track->GetDescriptor().LengthM);
            FLiveCircuitSignalSnapshot Snap = MakeGreenSnapshot(TrackLenM);

            // A. RenderStabilityFreeze == true from frame 0 -> strictly 0 windsock updates even under wild wind changes!
            Snap.bRenderStabilityFreeze = true;
            Snap.WindYawDeg = 123.0f;
            Snap.WindTier = EWindSpeedTier::Gale;
            Track->SyncLiveCircuitSignals(Snap);
            const int32 InitialPanelUploads = Runtime.PanelUploadCount;
            TestEqual(TEXT("Initial panel sync writes once"), InitialPanelUploads, 1);
            TestEqual(FString::Printf(TEXT("%s: RenderStabilityFreeze windsock updates == 0"), Spec.Label),
                Runtime.WindsockUpdateCount, 0);

            for (int32 K = 1; K <= 6; ++K)
            {
                MutableRT.TimeOverrideSec = 10.0 + double(K) * 1.0;
                Snap.WindYawDeg = float(K * 45);
                Snap.WindTier = (K % 2 == 0) ? EWindSpeedTier::Calm : EWindSpeedTier::Gale;
                Track->SyncLiveCircuitSignals(Snap);
            }
            TestEqual(FString::Printf(TEXT("%s: RenderStabilityFreeze keeps windsock updates strictly 0"), Spec.Label),
                Runtime.WindsockUpdateCount, 0);
            TestEqual(FString::Printf(TEXT("%s: Steady frozen Green keeps panel uploads strictly 0 additional"), Spec.Label),
                Runtime.PanelUploadCount, InitialPanelUploads);

            // B. Unfreeze -> steady Green racing with 2 Hz BlinkPhase oscillation must cause 0 additional panel uploads!
            Snap.bRenderStabilityFreeze = false;
            Snap.WindYawDeg = 30.0f;
            Snap.WindTier = EWindSpeedTier::Moderate;
            MutableRT.TimeOverrideSec = 20.0;
            Track->SyncLiveCircuitSignals(Snap);
            TestEqual(FString::Printf(TEXT("%s: First unfrozen sync updates windsocks once"), Spec.Label),
                Runtime.WindsockUpdateCount, 1);
            TestEqual(FString::Printf(TEXT("%s: Steady Green does not re-upload panels"), Spec.Label),
                Runtime.PanelUploadCount, InitialPanelUploads);

            for (int32 K = 1; K <= 8; ++K)
            {
                MutableRT.TimeOverrideSec = 20.0 + double(K) * 0.6;
                Snap.BlinkPhase01 = (K % 2 == 0) ? 1.0f : 0.25f;
                Snap.WindYawDeg = 30.0f + float((K % 3) - 1) * 2.0f; // +-2 deg inside 5 deg deadzone
                Track->SyncLiveCircuitSignals(Snap);
            }
            TestEqual(FString::Printf(TEXT("%s: Steady Green + BlinkPhase oscillation causes 0 panel uploads"), Spec.Label),
                Runtime.PanelUploadCount, InitialPanelUploads);
            TestEqual(FString::Printf(TEXT("%s: Wind jitter inside 5 deg deadzone causes 0 windsock updates"), Spec.Label),
                Runtime.WindsockUpdateCount, 1);

            // C. Local Yellow hazard triggers selective panel upload & blink update; wind >= 5 deg after >= 0.5 s updates cones.
            const float TargetPanelM = Runtime.PanelMeta[0].StationM;
            Snap.GlobalFlag = EFiaFlagState::Yellow;
            Snap.SectorFlags[Runtime.PanelMeta[0].SectorIndex] = EFiaFlagState::Yellow;
            Snap.ActiveHazardCount = 1;
            Snap.Hazards[0] = {
                WrapStationM(TargetPanelM + 100.f, TrackLenM),
                350.f, 35.f,
                Runtime.PanelMeta[0].SectorIndex,
                EFiaFlagState::Yellow,
                1
            };
            Snap.BlinkPhase01 = 1.0f;
            Snap.WindYawDeg = 95.0f;
            Snap.WindTier = EWindSpeedTier::Strong;
            MutableRT.TimeOverrideSec = 30.0;
            Track->SyncLiveCircuitSignals(Snap);

            TestEqual(FString::Printf(TEXT("%s: Hazard activates panel upload"), Spec.Label),
                Runtime.PanelUploadCount, InitialPanelUploads + 1);
            TestEqual(FString::Printf(TEXT("%s: Wind >= 5 deg after >= 0.5 s updates windsocks"), Spec.Label),
                Runtime.WindsockUpdateCount, 2);
            TestTrue(FString::Printf(TEXT("%s: Panel 0 CustomData[0] == Yellow (2.0)"), Spec.Label),
                PanelsISM->PerInstanceSMCustomData.Num() >= 2
                && FMath::IsNearlyEqual(PanelsISM->PerInstanceSMCustomData[0], float(uint8(EFiaFlagState::Yellow)), 1.e-3f));

            // 2 Hz throttle: immediate +60 deg swing at +0.2 s must be throttled!
            Snap.WindYawDeg = 155.0f;
            MutableRT.TimeOverrideSec = 30.2;
            Track->SyncLiveCircuitSignals(Snap);
            TestEqual(FString::Printf(TEXT("%s: Windsock throttled below 0.5 s"), Spec.Label),
                Runtime.WindsockUpdateCount, 2);

            // BlinkPhase drop updates blinking Yellow panel CustomData[1] to 0.25f.
            Snap.BlinkPhase01 = 0.25f;
            MutableRT.TimeOverrideSec = 30.8;
            Track->SyncLiveCircuitSignals(Snap);
            TestEqual(FString::Printf(TEXT("%s: Windsock updates once throttle elapsed"), Spec.Label),
                Runtime.WindsockUpdateCount, 3);
            TestTrue(FString::Printf(TEXT("%s: Blinking Yellow panel CustomData[1] == 0.25"), Spec.Label),
                PanelsISM->PerInstanceSMCustomData.Num() >= 2
                && FMath::IsNearlyEqual(PanelsISM->PerInstanceSMCustomData[1], 0.25f, 1.e-3f));

            // Checkered finish sets all panels to Checkered (6.0).
            Snap.GlobalFlag = EFiaFlagState::Checkered;
            Snap.ActiveHazardCount = 0;
            MutableRT.TimeOverrideSec = 32.0;
            Track->SyncLiveCircuitSignals(Snap);
            TestTrue(FString::Printf(TEXT("%s: Panel 0 CustomData[0] == Checkered (6.0)"), Spec.Label),
                PanelsISM->PerInstanceSMCustomData.Num() >= 2
                && FMath::IsNearlyEqual(PanelsISM->PerInstanceSMCustomData[0], float(uint8(EFiaFlagState::Checkered)), 1.e-3f));
        }

        DestroyLiveSignalsTestWorld(World);
    }

    TestEqual(TEXT("Total FIA marshal LED panels across 4 circuits == 90"), TotalPanels, 90);
    TestEqual(TEXT("Total split FIA windsocks across 4 circuits == 19"), TotalWindsocks, 19);
    return true;
}

#endif
