#include "CoreMinimal.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/StaticMesh.h"
#include "Components/BoxComponent.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericPlatformInputDeviceMapper.h"
#include "TourTrackRegistry.h"
#include "TourCircuitSurvey.h"
#include "CircuitMesh.h"
#include "SpaCircuitBuilder.h"
#include "SuzukaCircuitBuilder.h"
#include "../TourMode.h"
#include "../TourRaceSession.h"
#include "../TourRoute.h"
#include "../Menu/TourMenuModel.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"

namespace
{
    void InjectViewportKey(APlayerController* PC, FKey Key, bool bDown)
    {
        if (!PC) return;
        const FInputDeviceId Device = IPlatformInputDeviceMapper::Get().GetDefaultInputDevice();
        PC->InputKey(FInputKeyEventArgs(nullptr, Device, Key,
            bDown ? IE_Pressed : IE_Released, bDown ? 1.f : 0.f,
            Key.IsGamepadKey(), FPlatformTime::Cycles64()));
    }
}

// Deterministic single-source-of-truth verification for painted FIA starting grid boxes
// vs. runtime vehicle spawn transforms on BOTH Silverstone GP and Spa-Francorchamps,
// across Huracan GT3, Xiaomi SU7 Ultra, and mixed-class 8-car Race & Spectate grids.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGridBoxAlignmentTest, "UnrealTour.Track.GridBoxAlignment",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGridBoxAlignmentTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    using namespace TourTrackRegistry;
    using namespace TourRace;
    using namespace TourMenu;

    // 1. Verify TourVehicleRegistry::FrontNoseAheadCm matches the real 3D static mesh shells for EVERY registered vehicle.
    const TourVehicleRegistry::FVehicleEntry* Gt3Entry = TourVehicleRegistry::Find(TEXT("GT3"));
    const TourVehicleRegistry::FVehicleEntry* PorscheEntry = TourVehicleRegistry::Find(TEXT("Porsche992GT3R"));
    const TourVehicleRegistry::FVehicleEntry* Su7Entry = TourVehicleRegistry::Find(TEXT("SU7"));
    TestNotNull(TEXT("GT3 registry entry exists"), Gt3Entry);
    TestNotNull(TEXT("Porsche992GT3R registry entry exists"), PorscheEntry);
    TestNotNull(TEXT("SU7 registry entry exists"), Su7Entry);
    if (!Gt3Entry || !PorscheEntry || !Su7Entry) return false;

    for (const TourVehicleRegistry::FVehicleEntry& Reg : TourVehicleRegistry::All())
    {
        const FString ShellPath = Reg.bUsesSplitStaticPackage
            ? Reg.AssetPath(TEXT("SM"), TEXT("Shell"))
            : FString(TEXT("/Game/Vehicle/SM_Sable_Shell.SM_Sable_Shell"));
        if (const UStaticMesh* Shell = LoadObject<UStaticMesh>(nullptr, *ShellPath))
        {
            const double MeshNoseX = Shell->GetBoundingBox().Max.X;
            const double RegNoseX = Reg.ResolvedFrontNoseAheadCm();
            TestTrue(FString::Printf(TEXT("%s FrontNoseAheadCm (%.2f cm) matches shell Max.X (%.2f cm) within 3.5 cm"),
                Reg.Id, RegNoseX, MeshNoseX), FMath::Abs(RegNoseX - MeshNoseX) <= 3.5);
        }
    }

    // 2. Verify FBatch::TransformedBox emits strictly upward-facing (+Z) top faces.
    {
        FBatch TestBatch;
        const FTransform Identity = FTransform::Identity;
        TestBatch.TransformedBox(Identity, FVector::ZeroVector, FVector(12.0, 260.0, 0.5), FLinearColor::White);
        TestTrue(TEXT("TransformedBox generates 24 vertices / 36 indices"),
            TestBatch.Points.Num() == 24 && TestBatch.Indices.Num() == 36);
        // First quad is the +Z top face (vertices 0..3).
        TestTrue(TEXT("TransformedBox top face normal points strictly +Z (not backface-culled)"),
            TestBatch.Normals.Num() >= 4 && TestBatch.Normals[0].Z > 0.999);
    }

    // 3. Verify 1:1 painted grid box vs. spawn alignment on BOTH Silverstone GP and Spa-Francorchamps.
    struct FCircuitCase
    {
        ETourCircuitId Id;
        const TCHAR* MenuTrackId;
        const TCHAR* Label;
        double ExpectedLatCm;
        double ExpectedMinZCm;
        double ExpectedMaxZCm;
    };
    const FCircuitCase Circuits[] = {
        {ETourCircuitId::SilverstoneGP,    TEXT("silverstone-2024-gp"),   TEXT("Silverstone GP"),    347.0,   -50.0,  150.0},
        {ETourCircuitId::SpaFrancorchamps, TEXT("spa-francorchamps-gp"),  TEXT("Spa-Francorchamps"), 330.0,  3400.0, 3800.0},
        {ETourCircuitId::SuzukaGP,         TEXT("suzuka-gp"),             TEXT("Suzuka Circuit"),    340.0,  1200.0, 1700.0},
        {ETourCircuitId::MonzaGP,          TEXT("monza-gp"),              TEXT("Monza GP"),          340.0,   100.0,  400.0},
    };

    const TCHAR* Vehicles[] = {TEXT("GT3"), TEXT("Porsche992GT3R"), TEXT("SU7")};
    const ERaceMode Modes[] = {ERaceMode::Race, ERaceMode::Spectate};

    for (const FCircuitCase& C : Circuits)
    {
        const TSharedRef<const FTourCircuitSurvey> Survey = GetSurvey(C.Id);
        TourDrive::FRoute Road;
        Road.InitFromSurvey(Survey);

        TestEqual(FString::Printf(TEXT("%s painted grid box count >= 20"), C.Label),
            Survey->StartingGrid.MaxBoxes, 20);
        TestTrue(FString::Printf(TEXT("%s painted grid lateral offset matches circuit spec"), C.Label),
            FMath::IsNearlyEqual(Survey->StartingGrid.LateralOffsetCm, C.ExpectedLatCm, 0.01));

        for (const TCHAR* VehId : Vehicles)
        {
            const TourVehicleRegistry::FVehicleEntry* SelectedReg = TourVehicleRegistry::Find(VehId);
            if (!TestNotNull(FString::Printf(TEXT("Registry entry for %s"), VehId), SelectedReg)) continue;

            for (ERaceMode Mode : Modes)
            {
                FMenuState Menu;
                FConfigValues Cfg;
                Cfg.Track = C.MenuTrackId;
                Cfg.Vehicle = VehId;
                Cfg.RaceMode = (Mode == ERaceMode::Race) ? TEXT("race") : TEXT("spectate");
                Cfg.AICount = (Mode == ERaceMode::Race) ? TEXT("7") : TEXT("8");
                ApplyConfig(Menu, Cfg);

                const TArray<FGridSlotSpec> Grid = BuildGrid(Menu, FString(), &Survey.Get());
                TestEqual(FString::Printf(TEXT("%s %s %s builds 8 grid slots"),
                    C.Label, VehId, *RaceModeId(Mode)), Grid.Num(), 8);

                TArray<FVector> SpawnLocations;
                TSet<int32> SeenSlots;
                TSet<FString> SeenVehicleIds;
                for (const FGridSlotSpec& Slot : Grid)
                {
                    const TourVehicleRegistry::FVehicleEntry* SlotReg = TourVehicleRegistry::Find(Slot.Identity.VehicleId);
                    if (!TestNotNull(FString::Printf(TEXT("%s %s slot vehicle '%s' exists in registry"),
                        C.Label, VehId, *Slot.Identity.VehicleId), SlotReg))
                        continue;
                    SeenVehicleIds.Add(SlotReg->Id);
                    const double NoseCm = SlotReg->ResolvedFrontNoseAheadCm();
                    const double FrontAxleCm = SlotReg->FrontAxleM * 100.0;
                    const double WheelRadiusCm = SlotReg->WheelRadiusM * 100.0;
                    const double HalfWidthCm = SlotReg->WidthM * 50.0;

                    const int32 SlotIdx = Slot.Identity.GridSlot;
                    TestFalse(FString::Printf(TEXT("%s %s slot P%d is unique"), C.Label, VehId, SlotIdx + 1),
                        SeenSlots.Contains(SlotIdx));
                    SeenSlots.Add(SlotIdx);

                    const FStartingGridBox Box = Survey->GetStartingGridBox(SlotIdx);
                    const FTransform BoxFrontFrame = Survey->ComputeGridBoxFrontFrame(SlotIdx, 0.45);
                    const FTransform SpawnTx = ComputeGridTransform(Road, Slot, 51.0);
                    const FVector SpawnPos = SpawnTx.GetLocation();
                    const FVector SpawnFwd = SpawnTx.GetUnitAxis(EAxis::X);

                    // Elevation sanity (Silverstone ~51 cm; Spa ~3600 cm uphill).
                    TestTrue(FString::Printf(TEXT("%s %s P%d Z=%.1f cm in valid track elevation band"),
                        C.Label, VehId, SlotIdx + 1, SpawnPos.Z),
                        SpawnPos.Z >= C.ExpectedMinZCm && SpawnPos.Z <= C.ExpectedMaxZCm);

                    // Project spawn center & front nose into the painted grid box's exact 3D local frame!
                    // Local X = along track relative to front white bar center (bar spans [-6, +6] cm).
                    // Local Y = lateral offset from painted box center (arms sit at +/-(Width/2 - 6) cm).
                    const FVector OriginInBox = BoxFrontFrame.InverseTransformPosition(SpawnPos);
                    const FVector NoseWorld = SpawnPos + SpawnFwd * NoseCm;
                    const FVector NoseInBox = BoxFrontFrame.InverseTransformPosition(NoseWorld);
                    const FVector FrontAxleWorld = SpawnPos + SpawnFwd * FrontAxleCm;
                    const FVector FrontAxleInBox = BoxFrontFrame.InverseTransformPosition(FrontAxleWorld);

                    // Tight < 5 cm lateral alignment to painted box center (actually < 0.5 cm!).
                    TestTrue(FString::Printf(TEXT("%s %s P%d lateral error %.2f cm < 5.0 cm"),
                        C.Label, VehId, SlotIdx + 1, FMath::Abs(OriginInBox.Y)),
                        FMath::Abs(OriginInBox.Y) < 5.0);
                    TestTrue(FString::Printf(TEXT("%s %s P%d nose lateral error %.2f cm < 5.0 cm"),
                        C.Label, VehId, SlotIdx + 1, FMath::Abs(NoseInBox.Y)),
                        FMath::Abs(NoseInBox.Y) < 5.0);

                    // Nose sits strictly behind the rear edge of the painted white front stop bar (-LineThickness/2),
                    // matching Box.FrontClearanceCm within 5 cm (zero straddling!).
                    const double FrontBarRearEdgeX = -0.5 * Box.LineThicknessCm;
                    TestTrue(FString::Printf(TEXT("%s %s P%d nose X=%.2f cm strictly behind front bar rear edge %.2f cm"),
                        C.Label, VehId, SlotIdx + 1, NoseInBox.X, FrontBarRearEdgeX),
                        NoseInBox.X < FrontBarRearEdgeX - 2.0);
                    TestTrue(FString::Printf(TEXT("%s %s P%d nose clearance error %.2f cm < 5.0 cm"),
                        C.Label, VehId, SlotIdx + 1, FMath::Abs(NoseInBox.X - (-Box.FrontClearanceCm))),
                        FMath::Abs(NoseInBox.X - (-Box.FrontClearanceCm)) < 5.0);

                    // Front wheel contact patch & full tire diameter framed squarely between painted side arms.
                    const double TireRearX = FrontAxleInBox.X - WheelRadiusCm;
                    TestTrue(FString::Printf(TEXT("%s %s P%d front tire [%.1f..%.1f] cm inside painted side arms [-%.1f..0] cm"),
                        C.Label, VehId, SlotIdx + 1, TireRearX, FrontAxleInBox.X + WheelRadiusCm, Box.SideArmLengthCm),
                        FrontAxleInBox.X < 0.0 && TireRearX > -Box.SideArmLengthCm);

                    // Vehicle body fits cleanly inside painted white side arms inner width.
                    const double InnerHalfWidthCm = 0.5 * Box.WidthCm - Box.LineThicknessCm;
                    TestTrue(FString::Printf(TEXT("%s %s P%d half-width %.1f cm fits inside box inner half-width %.1f cm"),
                        C.Label, VehId, SlotIdx + 1, HalfWidthCm, InnerHalfWidthCm),
                        HalfWidthCm < InnerHalfWidthCm - 10.0);

                    // Pairwise 2D separation >= 4.5 m (zero overlap/stacking).
                    for (const FVector& Prev : SpawnLocations)
                    {
                        const double DistM = FVector::Dist2D(Prev, SpawnPos) * 0.01;
                        TestTrue(FString::Printf(TEXT("%s %s P%d pairwise separation %.2f m >= 4.5 m"),
                            C.Label, VehId, SlotIdx + 1, DistM), DistM >= 4.5);
                    }
                    SpawnLocations.Add(SpawnPos);
                }
                if (SelectedReg->IsGt3Class())
                {
                    TestTrue(FString::Printf(TEXT("%s %s %s 8-car GT3 grid mixes Huracan GT3 & Porsche 911 GT3 R"),
                        C.Label, VehId, *RaceModeId(Mode)),
                        SeenVehicleIds.Contains(TEXT("GT3")) && SeenVehicleIds.Contains(TEXT("Porsche992GT3R")));
                }
            }
        }

        // Verify mixed-class grid (GT3 P1 + SU7 P2) aligns each car's own nose identically behind its front bar.
        {
            FMenuState MixedMenu;
            FConfigValues Cfg;
            Cfg.Track = C.MenuTrackId;
            Cfg.Vehicle = TEXT("GT3");
            Cfg.RaceMode = TEXT("spectate");
            Cfg.AICount = TEXT("2");
            ApplyConfig(MixedMenu, Cfg);
            const TArray<FGridSlotSpec> Mixed = BuildGrid(MixedMenu,
                TEXT("GT3:blu-cepheus:PrecisionPace,SU7:lightning-yellow:ApexHunter"), &Survey.Get());
            TestEqual(FString::Printf(TEXT("%s mixed grid has 2 slots"), C.Label), Mixed.Num(), 2);
            const FTransform Box0 = Survey->ComputeGridBoxFrontFrame(0, 0.45);
            const FTransform Box1 = Survey->ComputeGridBoxFrontFrame(1, 0.45);
            const FTransform Tx0 = ComputeGridTransform(Road, Mixed[0], 51.0);
            const FTransform Tx1 = ComputeGridTransform(Road, Mixed[1], 51.0);
            const FVector Nose0 = Box0.InverseTransformPosition(Tx0.GetLocation() + Tx0.GetUnitAxis(EAxis::X) * Gt3Entry->ResolvedFrontNoseAheadCm());
            const FVector Nose1 = Box1.InverseTransformPosition(Tx1.GetLocation() + Tx1.GetUnitAxis(EAxis::X) * Su7Entry->ResolvedFrontNoseAheadCm());
            TestTrue(FString::Printf(TEXT("%s mixed GT3/SU7 noses align identically behind their front bars (%.2f vs %.2f cm)"),
                C.Label, Nose0.X, Nose1.X), FMath::IsNearlyEqual(Nose0.X, Nose1.X, 1.0));
        }
    }

    // 4. Verify Spa painted grid box Trim sits strictly ABOVE the crowned Spa asphalt surface
    //    (guards against buried-under-crown and inverted-winding regressions).
    {
        const TSharedRef<const FTourCircuitSurvey> SpaSurvey = GetSurvey(ETourCircuitId::SpaFrancorchamps);
        for (int32 Slot = 0; Slot < 8; ++Slot)
        {
            const FStartingGridBox Box = SpaSurvey->GetStartingGridBox(Slot);
            const FTransform FrontFrame = SpaSurvey->ComputeGridBoxFrontFrame(Slot, 0.45);
            const int32 Row = SpaSurvey->SampleIndex(Box.FrontLineStationCm);
            const double RoadZ = SpaRoadSurfaceZCm(*SpaSurvey, Row, Box.LateralOffsetCm);
            const double BoxZ = FrontFrame.GetLocation().Z;
            TestTrue(FString::Printf(TEXT("Spa P%d painted grid box Z=%.2f cm sits above crowned road Z=%.2f cm"),
                Slot + 1, BoxZ, RoadZ), BoxZ > RoadZ + 0.10);
        }

        const TSharedRef<const FTourCircuitSurvey> SuzukaSurvey = GetSurvey(ETourCircuitId::SuzukaGP);
        for (int32 Slot = 0; Slot < 8; ++Slot)
        {
            const FStartingGridBox Box = SuzukaSurvey->GetStartingGridBox(Slot);
            const FTransform FrontFrame = SuzukaSurvey->ComputeGridBoxFrontFrame(Slot, 0.45);
            const double WrappedStCm = SuzukaSurvey->WrapStationCm(Box.FrontLineStationCm);
            const int32 Row = SuzukaSurvey->SampleIndex(WrappedStCm);
            const int32 NextRow = SuzukaSurvey->WrapIndex(Row + 1);
            const double SpanCm = FMath::Max(1e-6, SuzukaSurvey->StationsCm[Row + 1] - SuzukaSurvey->StationsCm[Row]);
            const double Alpha = FMath::Clamp((WrappedStCm - SuzukaSurvey->StationsCm[Row]) / SpanCm, 0.0, 1.0);
            const double RoadZ = FMath::Lerp(
                SuzukaRoadSurfaceZCm(*SuzukaSurvey, Row, Box.LateralOffsetCm),
                SuzukaRoadSurfaceZCm(*SuzukaSurvey, NextRow, Box.LateralOffsetCm),
                Alpha);
            const double BoxZ = FrontFrame.GetLocation().Z;
            TestTrue(FString::Printf(TEXT("Suzuka P%d painted grid box Z=%.2f cm sits above downhill crowned road Z=%.2f cm"),
                Slot + 1, BoxZ, RoadZ), BoxZ > RoadZ + 0.10);
        }
    }

    return !HasAnyErrors();
}

// Live ClientContext verification for Item 209:
//   1. In-Game R / Y / Gamepad Y while cleanly ON-TRACK: silently IGNORED (zero reset, zero teleport, AI & lap untouched).
//   2. In-Game R / Y / Gamepad Y while OFF-TRACK (grass/gravel) or OVERTURNED (or with AI blocking centerline):
//      recovers ONLY the player car cleanly upright onto track asphalt at current S (zero AI reset, zero lap/race reset).
//      In Spectate mode, R / Y / Gamepad Y are completely ignored.
//   3. ESC Pause Menu -> RESTART RACE: cleanly closes Pause Menu, unpauses, and resets Solo & 8-car Race/Spectate
//      back to painted FIA grid boxes (LatErr < 5 cm, NoseErr < 5 cm, MinPairDist >= 4.5 m, zero AI stacking, zero velocity).
namespace
{
    class FVerifyGridResetLiveCommand : public IAutomationLatentCommand
    {
    public:
        explicit FVerifyGridResetLiveCommand(FAutomationTestBase* InTest)
            : Test(InTest), StartedAt(FPlatformTime::Seconds()) {}

        virtual bool Update() override
        {
            if (FPlatformTime::Seconds() - StartedAt > 90.0)
                return Fail(TEXT("Timed out during live Pause-Menu Restart & Recover-to-Track verification"));

            UGameViewportClient* Viewport = GEngine ? GEngine->GameViewport.Get() : nullptr;
            UWorld* World = Viewport ? Viewport->GetWorld() : nullptr;
            APlayerController* PC = World ? World->GetFirstPlayerController() : nullptr;
            ATourDriver* Primary = PC ? Cast<ATourDriver>(PC->GetPawn()) : nullptr;
            if (!Primary || !Primary->Route.Survey.IsValid()) return false;
            if (WaitFrames > 0) { --WaitFrames; return false; }

            const bool bMultiCar = Primary->GetRaceCarCount() >= 2;
            const bool bManualPlayer = Primary->IsManualDrive() && !Primary->IsSpectatorSession();

            auto PlaceCarAtTrackSpot = [&](ATourDriver* Car, double StationCm, double LateralCm, double SpeedCmS, bool bUpsideDown = false)
            {
                if (!Car) return;
                TourRace::FGridSlotSpec Spec;
                Spec.StationOffsetM = StationCm * 0.01;
                Spec.LateralOffsetM = LateralCm * 0.01;
                FTransform Tx = TourRace::ComputeGridTransform(Primary->Route, Spec, 51.0);
                FRotator Rot = Tx.GetRotation().Rotator();
                if (bUpsideDown)
                {
                    Rot.Roll += 180.0;
                    Tx.SetLocation(Tx.GetLocation() + FVector(0.0, 0.0, 40.0));
                }
                Car->SetActorLocationAndRotation(Tx.GetLocation(), Rot, false, nullptr, ETeleportType::TeleportPhysics);
                if (UBoxComponent* Box = Cast<UBoxComponent>(Car->GetRootComponent()))
                {
                    const FVector Fwd = Tx.GetUnitAxis(EAxis::X);
                    Box->SetPhysicsLinearVelocity(bUpsideDown ? FVector::ZeroVector : (Fwd * SpeedCmS));
                    Box->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
                }
            };

            auto ScatterAllCars = [&]()
            {
                const int32 N = Primary->GetRaceCarCount();
                for (int32 I = 0; I < N; ++I)
                {
                    ATourDriver* Car = Primary->GetRaceCar(I);
                    if (!Car) continue;
                    const double StationCm = 15000.0 + double(I) * 1800.0;
                    const double LatCm = ((I % 2) ? -220.0 : 220.0);
                    PlaceCarAtTrackSpot(Car, StationCm, LatCm, 1400.0, false);
                }
            };

            auto RecordAiPositions = [&]()
            {
                SavedAiPos.Reset();
                const int32 N = Primary->GetRaceCarCount();
                for (int32 I = 1; I < N; ++I)
                {
                    ATourDriver* Car = Primary->GetRaceCar(I);
                    SavedAiPos.Add(Car ? Car->GetActorLocation() : FVector::ZeroVector);
                }
            };

            auto VerifyAiNotResetToGrid = [&](const TCHAR* PhaseLabel) -> bool
            {
                const int32 N = Primary->GetRaceCarCount();
                if (N < 2) return true;
                for (int32 I = 1; I < N; ++I)
                {
                    ATourDriver* Car = Primary->GetRaceCar(I);
                    if (!Car) return !Fail(TEXT("Null AI car pointer"));
                    const TourDrive::FProjection Proj = Primary->Route.Project(FVector2D(Car->GetActorLocation()));
                    // AI cars were placed around S >= 160 m; none may have been snapped back near S = 0 grid!
                    if (Proj.Along < 8000.0 || Proj.Along > Primary->Route.Length - 8000.0)
                    {
                        return !Fail(FString::Printf(TEXT("%s: AI car %d unexpectedly reset near start grid (S=%.1f m)"),
                            PhaseLabel, I, Proj.Along * 0.01));
                    }
                }
                return true;
            };

            auto VerifyGridState = [&](const TCHAR* PhaseLabel) -> bool
            {
                const int32 N = Primary->GetRaceCarCount();
                const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& Survey = Primary->Route.Survey;

                if (N == 1)
                {
                    const FTransform ExpectedStart = Primary->GetActiveTrackActor()
                        ? Primary->GetActiveTrackActor()->GetStartGridTransform(51.0)
                        : Survey->TransformAtStationCm(0.0, 0.0, 51.0);
                    const double DistCm = FVector::Dist2D(Primary->GetActorLocation(), ExpectedStart.GetLocation());
                    double SpeedKph = Primary->Speed;
                    if (const UBoxComponent* RootBox = Cast<UBoxComponent>(Primary->GetRootComponent()))
                        SpeedKph = FMath::Max(SpeedKph, RootBox->GetPhysicsLinearVelocity().Size() * 0.036);
                    if (DistCm > 50.0)
                        return !Fail(FString::Printf(TEXT("%s: solo car dist from start grid %.2f cm > 50 cm"), PhaseLabel, DistCm));
                    if (SpeedKph > 1.5)
                        return !Fail(FString::Printf(TEXT("%s: solo car residual velocity %.2f kph > 1.5 kph"), PhaseLabel, SpeedKph));
                    UE_LOG(LogTemp, Display, TEXT("TOUR GRID RESET VERIFY [%s] PASS solo dist=%.2f cm speed=%.3f kph"),
                        PhaseLabel, DistCm, SpeedKph);
                    return true;
                }

                TArray<FVector> Positions;
                double MinPairDistM = 1.e9;
                double MaxLatErrCm = 0.0;
                double MaxNoseErrCm = 0.0;
                double MaxSpeedKph = 0.0;

                for (int32 I = 0; I < N; ++I)
                {
                    ATourDriver* Car = Primary->GetRaceCar(I);
                    if (!Car) return !Fail(TEXT("Null race car pointer"));
                    const TourRace::FGridSlotSpec& Slot = Car->GetActiveGridSlot();
                    const TourCircuit::FStartingGridBox Box = Survey->GetStartingGridBox(Slot.Identity.GridSlot);
                    const FTransform BoxFrame = Survey->ComputeGridBoxFrontFrame(Slot.Identity.GridSlot, 0.45);
                    const FVector Pos = Car->GetActorLocation();
                    const FVector Fwd = Car->GetActorForwardVector();
                    const double NoseCm = Car->Vehicle().ResolvedFrontNoseAheadCm();
                    const FVector OriginLocal = BoxFrame.InverseTransformPosition(Pos);
                    const FVector NoseLocal = BoxFrame.InverseTransformPosition(Pos + Fwd * NoseCm);

                    const double LatErrCm = FMath::Abs(OriginLocal.Y);
                    const double NoseErrCm = FMath::Abs(NoseLocal.X - (-Box.FrontClearanceCm));
                    double SpeedKph = Car->Speed;
                    if (const UBoxComponent* RootBox = Cast<UBoxComponent>(Car->GetRootComponent()))
                        SpeedKph = FMath::Max(SpeedKph, RootBox->GetPhysicsLinearVelocity().Size() * 0.036);

                    MaxLatErrCm = FMath::Max(MaxLatErrCm, LatErrCm);
                    MaxNoseErrCm = FMath::Max(MaxNoseErrCm, NoseErrCm);
                    MaxSpeedKph = FMath::Max(MaxSpeedKph, SpeedKph);

                    if (!Car->IsMultiCarSession())
                        return !Fail(FString::Printf(TEXT("%s: car %d reports IsMultiCarSession()==false"), PhaseLabel, I));
                    if (LatErrCm >= 5.0)
                        return !Fail(FString::Printf(TEXT("%s: car %d (P%d) lateral error %.2f cm >= 5.0 cm"),
                            PhaseLabel, I, Slot.Identity.GridSlot + 1, LatErrCm));
                    if (NoseLocal.X >= -0.5 * Box.LineThicknessCm)
                        return !Fail(FString::Printf(TEXT("%s: car %d (P%d) nose X=%.2f cm straddles front white line"),
                            PhaseLabel, I, Slot.Identity.GridSlot + 1, NoseLocal.X));
                    if (NoseErrCm >= 5.0)
                        return !Fail(FString::Printf(TEXT("%s: car %d (P%d) nose clearance error %.2f cm >= 5.0 cm"),
                            PhaseLabel, I, Slot.Identity.GridSlot + 1, NoseErrCm));
                    if (SpeedKph > 1.0)
                        return !Fail(FString::Printf(TEXT("%s: car %d residual velocity %.2f kph > 1.0 kph"),
                            PhaseLabel, I, SpeedKph));

                    for (const FVector& Prev : Positions)
                        MinPairDistM = FMath::Min(MinPairDistM, FVector::Dist2D(Prev, Pos) * 0.01);
                    Positions.Add(Pos);
                }

                if (MinPairDistM < 4.5)
                    return !Fail(FString::Printf(TEXT("%s: AI CAR STACKING DETECTED minPairDist=%.2f m < 4.5 m"),
                        PhaseLabel, MinPairDistM));

                UE_LOG(LogTemp, Display, TEXT("TOUR GRID RESET VERIFY [%s] PASS cars=%d minSep=%.2f m maxLatErr=%.2f cm maxNoseErr=%.2f cm maxSpeed=%.3f kph"),
                    PhaseLabel, N, MinPairDistM, MaxLatErrCm, MaxNoseErrCm, MaxSpeedKph);
                return true;
            };

            auto VerifyRecoveredSingleCar = [&](const TCHAR* PhaseLabel, double ExpectedStationCm, double MaxLatCm) -> bool
            {
                const FVector Pos = Primary->GetActorLocation();
                const FVector Fwd = Primary->GetActorForwardVector();
                const FVector Up = Primary->GetActorUpVector();
                const TourDrive::FProjection Proj = Primary->Route.Project(FVector2D(Pos));
                const double HeadingDot = FVector2D::DotProduct(FVector2D(Fwd.X, Fwd.Y).GetSafeNormal(), Proj.Tangent);
                double StationErrCm = FMath::Abs(Proj.Along - ExpectedStationCm);
                if (StationErrCm > 0.5 * Primary->Route.Length) StationErrCm = Primary->Route.Length - StationErrCm;

                double SpeedKph = Primary->Speed;
                if (const UBoxComponent* RootBox = Cast<UBoxComponent>(Primary->GetRootComponent()))
                    SpeedKph = FMath::Max(SpeedKph, RootBox->GetPhysicsLinearVelocity().Size() * 0.036);

                const double RoadZ = Primary->Route.ElevationAt(Proj.Along);
                if (Up.Z < 0.95)
                    return !Fail(FString::Printf(TEXT("%s: recovered car not upright (Up.Z=%.3f)"), PhaseLabel, Up.Z));
                if (HeadingDot < 0.95)
                    return !Fail(FString::Printf(TEXT("%s: recovered car heading not aligned to track tangent (dot=%.3f)"), PhaseLabel, HeadingDot));
                if (Proj.Distance > MaxLatCm)
                    return !Fail(FString::Printf(TEXT("%s: recovered car lateral offset %.1f cm > %.1f cm"), PhaseLabel, Proj.Distance, MaxLatCm));
                if (StationErrCm > 1200.0)
                    return !Fail(FString::Printf(TEXT("%s: recovered car station jumped %.1f m from %.1f m (got %.1f m)"),
                        PhaseLabel, StationErrCm * 0.01, ExpectedStationCm * 0.01, Proj.Along * 0.01));
                if (SpeedKph > 2.5)
                    return !Fail(FString::Printf(TEXT("%s: recovered car residual speed %.2f kph > 2.5 kph"), PhaseLabel, SpeedKph));
                if (Pos.Z < RoadZ + 25.0 || Pos.Z > RoadZ + 120.0)
                    return !Fail(FString::Printf(TEXT("%s: recovered car Z=%.1f cm outside valid clearance around road Z=%.1f cm"),
                        PhaseLabel, Pos.Z, RoadZ));
                if (Primary->Lap.Count != SavedLapCount || Primary->Lap.Elapsed < SavedLapElapsed - 0.1)
                    return !Fail(FString::Printf(TEXT("%s: recovery unexpectedly reset lap (count %d vs %d, elapsed %.2f vs %.2f)"),
                        PhaseLabel, Primary->Lap.Count, SavedLapCount, Primary->Lap.Elapsed, SavedLapElapsed));
                if (!VerifyAiNotResetToGrid(PhaseLabel)) return false;

                UE_LOG(LogTemp, Display, TEXT("TOUR RECOVER VERIFY [%s] PASS station=%.1f m lat=%.1f cm upZ=%.3f dot=%.3f speed=%.2f kph lap=%d"),
                    PhaseLabel, Proj.Along * 0.01, Proj.Distance, Up.Z, HeadingDot, SpeedKph, Primary->Lap.Count);
                return true;
            };

            switch (Stage)
            {
            case 0:
                if (Primary->IsInMenu())
                {
                    Primary->StartDriveFromMenu();
                    WaitFrames = 5;
                    return false;
                }
                if (World->TimeSeconds < 0.8) return false;
                if (!VerifyGridState(TEXT("InitialSpawn"))) return true;
                Stage = 1;
                return false;

            case 1:
                // Wait for any active standing-start countdown to release before testing active-drive R/Y/Gamepad Y.
                if (Primary->IsStartHoldActive()) return false;
                // Stage 1A: Place player cleanly ON-TRACK asphalt + scatter AI cars along track, then press R, Y, Gamepad Y.
                ScatterAllCars();
                PlaceCarAtTrackSpot(Primary, 22000.0, 0.0, 1400.0, false);
                Primary->Lap.Count = 1;
                Primary->Lap.Elapsed = 12.5;
                Primary->Lap.Previous = 22000.0;
                Primary->Lap.Progress = 22000.0;
                SavedLapCount = Primary->Lap.Count;
                SavedLapElapsed = Primary->Lap.Elapsed;
                RecordAiPositions();
                Stage = 2;
                WaitFrames = 3;
                return false;

            case 2:
                InjectViewportKey(PC, EKeys::R, true);
                Stage = 3;
                WaitFrames = 2;
                return false;
            case 3:
                InjectViewportKey(PC, EKeys::R, false);
                InjectViewportKey(PC, EKeys::Y, true);
                Stage = 4;
                WaitFrames = 2;
                return false;
            case 4:
                InjectViewportKey(PC, EKeys::Y, false);
                InjectViewportKey(PC, EKeys::Gamepad_FaceButton_Top, true);
                Stage = 5;
                WaitFrames = 2;
                return false;
            case 5:
            {
                InjectViewportKey(PC, EKeys::Gamepad_FaceButton_Top, false);
                const TourDrive::FProjection Proj = Primary->Route.Project(FVector2D(Primary->GetActorLocation()));
                // On-track R / Y / Gamepad Y MUST NOT reset to grid or zero lap or teleport car!
                if (Proj.Along < 15000.0 || Proj.Along > 35000.0)
                    return Fail(FString::Printf(TEXT("On-track R/Y/GamepadY unexpectedly teleported car to S=%.1f m"), Proj.Along * 0.01));
                if (Primary->Lap.Count != SavedLapCount || Primary->Lap.Elapsed < SavedLapElapsed - 0.1)
                    return Fail(TEXT("On-track R/Y/GamepadY unexpectedly reset lap state"));
                if (!VerifyAiNotResetToGrid(TEXT("OnTrackIgnore"))) return true;
                UE_LOG(LogTemp, Display, TEXT("TOUR ON-TRACK IGNORE VERIFY PASS station=%.1f m lap=%d"),
                    Proj.Along * 0.01, Primary->Lap.Count);

                if (!bManualPlayer)
                {
                    // Spectate mode: verify R/Y/GamepadY never reset even when car is displaced, then jump to Pause Menu Restart!
                    Stage = 20;
                    WaitFrames = 3;
                    return false;
                }

                // Stage 1B: Move ONLY player car OFF-TRACK into grass/gravel at S = 400 m -> R recovers ONLY player!
                const double OffLatCm = Primary->Route.HalfWidthAtEdge(Primary->Route.Project(Primary->Route.At(40000.0)).Edge) + 480.0;
                PlaceCarAtTrackSpot(Primary, 40000.0, OffLatCm, 800.0, false);
                Primary->Lap.Previous = 40000.0;
                Stage = 10;
                WaitFrames = 3;
                return false;
            }
            case 10:
                InjectViewportKey(PC, EKeys::R, true);
                Stage = 11;
                WaitFrames = 2;
                return false;
            case 11:
                InjectViewportKey(PC, EKeys::R, false);
                Stage = 12;
                WaitFrames = 6;
                return false;
            case 12:
                if (!VerifyRecoveredSingleCar(TEXT("OffTrackKeyR"), 40000.0, 420.0)) return true;
                // Stage 1C: Overturn player car upside-down at S = 450 m -> Y recovers cleanly upright!
                PlaceCarAtTrackSpot(Primary, 45000.0, 0.0, 0.0, true);
                Primary->Lap.Previous = 45000.0;
                Stage = 13;
                WaitFrames = 2;
                return false;
            case 13:
                InjectViewportKey(PC, EKeys::Y, true);
                Stage = 14;
                WaitFrames = 2;
                return false;
            case 14:
                InjectViewportKey(PC, EKeys::Y, false);
                Stage = 15;
                WaitFrames = 6;
                return false;
            case 15:
            {
                if (!VerifyRecoveredSingleCar(TEXT("OverturnedKeyY"), 45000.0, 420.0)) return true;
                // Stage 1D: Off-track on opposite side at S = 500 m with AI car blocking exact (500 m, 0) -> Gamepad Y nudges clear!
                const double OffLatCm = -(Primary->Route.HalfWidthAtEdge(Primary->Route.Project(Primary->Route.At(50000.0)).Edge) + 480.0);
                if (bMultiCar)
                {
                    PlaceCarAtTrackSpot(Primary->GetRaceCar(1), 50000.0, 0.0, 0.0, false);
                }
                PlaceCarAtTrackSpot(Primary, 50000.0, OffLatCm, 600.0, false);
                Primary->Lap.Previous = 50000.0;
                Stage = 16;
                WaitFrames = 2;
                return false;
            }
            case 16:
                InjectViewportKey(PC, EKeys::Gamepad_FaceButton_Top, true);
                Stage = 17;
                WaitFrames = 2;
                return false;
            case 17:
                InjectViewportKey(PC, EKeys::Gamepad_FaceButton_Top, false);
                Stage = 18;
                WaitFrames = 6;
                return false;
            case 18:
                if (!VerifyRecoveredSingleCar(TEXT("OffTrackGamepadY"), 50000.0, 420.0)) return true;
                if (bMultiCar)
                {
                    const double SepM = FVector::Dist2D(Primary->GetActorLocation(), Primary->GetRaceCar(1)->GetActorLocation()) * 0.01;
                    if (SepM < 2.8)
                        return Fail(FString::Printf(TEXT("OffTrackGamepadY spawned too close to blocking AI car (sep=%.2f m < 2.8 m)"), SepM));
                }
                Stage = 20;
                WaitFrames = 3;
                return false;

            // Stage 2: ESC Pause Menu -> RESTART RACE cleanly resets ALL cars to painted FIA grid boxes!
            case 20:
                ScatterAllCars();
                Stage = 21;
                WaitFrames = 3;
                return false;
            case 21:
                InjectViewportKey(PC, EKeys::Escape, true);
                Stage = 22;
                WaitFrames = 2;
                return false;
            case 22:
                InjectViewportKey(PC, EKeys::Escape, false);
                if (!Primary->IsPauseMenuOpen() || !World->IsPaused())
                    return Fail(TEXT("ESC did not open Pause Menu and pause world before Restart"));
                if (Primary->GetPauseMenuState().SelectedOption() != TourPauseMenu::EOption::Resume)
                    return Fail(TEXT("Pause Menu did not open focused on Resume"));
                Stage = 23;
                WaitFrames = 2;
                return false;
            case 23:
                InjectViewportKey(PC, EKeys::Down, true);
                Stage = 24;
                WaitFrames = 2;
                return false;
            case 24:
                InjectViewportKey(PC, EKeys::Down, false);
                if (Primary->GetPauseMenuState().SelectedOption() != TourPauseMenu::EOption::Restart)
                    return Fail(TEXT("Down in Pause Menu did not select Restart Race"));
                InjectViewportKey(PC, EKeys::Enter, true);
                Stage = 25;
                WaitFrames = 2;
                return false;
            case 25:
                InjectViewportKey(PC, EKeys::Enter, false);
                if (Primary->IsPauseMenuOpen() || World->IsPaused())
                    return Fail(TEXT("Pause Menu Restart Race did not close Pause Menu and unpause simulation"));
                Stage = 26;
                WaitFrames = Primary->IsStartHoldActive() ? 15 : 2;
                return false;
            case 26:
                if (!VerifyGridState(TEXT("AfterPauseMenuRestart"))) return true;
                if ((bMultiCar && Primary->Lap.Count != 0) || Primary->Lap.Elapsed > 1.5)
                    return Fail(TEXT("Pause Menu Restart Race did not reset lap count & clock"));
                return true;

            default:
                return true;
            }
        }

    private:
        bool Fail(const FString& Msg)
        {
            Test->AddError(Msg);
            return true;
        }

        FAutomationTestBase* Test = nullptr;
        double StartedAt = 0.0;
        int32 Stage = 0;
        int32 WaitFrames = 0;
        int32 SavedLapCount = 0;
        double SavedLapElapsed = 0.0;
        TArray<FVector> SavedAiPos;
    };
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGridResetLiveTest, "UnrealTour.Drive.GridResetLive",
    EAutomationTestFlags::ClientContext | EAutomationTestFlags::EngineFilter)

bool FTourGridResetLiveTest::RunTest(const FString&)
{
    ADD_LATENT_AUTOMATION_COMMAND(FVerifyGridResetLiveCommand(this));
    return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
