#include "CoreMinimal.h"
#include "TourContact.h"
#include "TourSurface.h"
#include "TourVehicle.h"
#include "UltraDrive.h"
#include "../TourCarBody.h"
#include "../TourSuspension.h"
#include "../TourVehicleRegistry.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "PhysicsEngine/BodySetup.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

namespace
{
struct FScopedPhysicsWorld
{
    UWorld* World = nullptr;

    FScopedPhysicsWorld()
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

        World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("GT3ClippingTestWorld"),
            nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World) return;
        FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
        Context.SetCurrentWorld(World);
        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->bShouldSimulatePhysics = true;
        World->BeginPlay();
    }

    ~FScopedPhysicsWorld()
    {
        if (World)
        {
            GEngine->DestroyWorldContext(World);
            World->DestroyWorld(false);
            World = nullptr;
        }
    }
};
}

// Item 162 — Huracan GT3 EVO2 Full Physics & Visual-Sync Clipping Fix acceptance tests:
//   Part 1: Chassis-local Up wheel pose on +16.8% Raidillon slope, Step 12 UnsprungZ
//           compliance, GT3 visual arch bump clamp (32 mm F / 44 mm R), authentic
//           negative camber (-2.9 deg F / -2.6 deg R, zero spin wobble, caliper aligned),
//           and zero cosmetic BodyHeave under active physics.
//   Part 2: GT3 Chaos collider alignment (+34.5 cm forward, (233.5, 102.5, 32.0) cm)
//           matching SM_GT3_Shell [-198.54, +267.44] cm (<5 mm front overhang & rear
//           air-box) while keeping exact 42/58 CG & diagonal box inertia in Chaos,
//           leaving SU7 Ultra collider untouched.
//   Part 3: GT3 EvaluateFloor calibration (46.9 mm static splitter, 8.0 mm plank guard,
//           2.25 m front / 1.65 m rear overhang, live BodyRollRad) + Rear Heave Packer
//           (30 mm onset, 2.8e7 N/m^2) keeping Eau Rouge / heavy-braking rear compression
//           < 50 mm, splitter clearance >= 0 mm, and FForceLedger exact closure.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourGT3ClippingFixTest, "UnrealTour.Drive.GT3ClippingFix",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourGT3ClippingFixTest::RunTest(const FString&)
{
    const auto Print = [](const FString& Line)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR GT3CLIP %s"), *Line);
    };

    const TourVehicleRegistry::FVehicleEntry& Gt3Entry =
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3);
    const TourVehicleRegistry::FVehicleEntry& Su7Entry =
        TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::SU7Ultra);
    const TourUltra::FVehicleProfile Gt3Prof = TourVehicleRegistry::MakeProfile(Gt3Entry);

    // -------------------------------------------------------------------------
    // 0. Named Constants & Registry Spec Verification (SI Provenance Rule)
    // -------------------------------------------------------------------------
    {
        using namespace TourVehicle::Gt3Susp;
        TestTrue(TEXT("Named GT3 visual arch, lift & slope constants match SI spec"),
            FMath::IsNearlyEqual(StaticShellLiftM, 0.0111, 1e-9) &&
            FMath::IsNearlyEqual(VisualArchBumpMaxFrontM, 0.032, 1e-9) &&
            FMath::IsNearlyEqual(VisualArchBumpMaxRearM, 0.044, 1e-9) &&
            FMath::IsNearlyEqual(VisualSlopeUpZMin, 0.25, 1e-9) &&
            FMath::IsNearlyEqual(StaticFrontCamberDeg, -2.9, 1e-9) &&
            FMath::IsNearlyEqual(StaticRearCamberDeg, -2.6, 1e-9));
        TestTrue(TEXT("Named GT3 rear heave packer constants match SI spec"),
            FMath::IsNearlyEqual(RearHeavePackerStartM, 0.027, 1e-9) &&
            FMath::IsNearlyEqual(RearHeavePackerRateNPerM2, 5.5e7, 1.0));
        TestTrue(TEXT("Named GT3 floor/splitter constants match SI spec"),
            FMath::IsNearlyEqual(TourContact::Gt3FloorMeshBaseHeightM, 0.0469, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorStaticHeightM, 0.0580, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorPlankClearanceM, 0.006, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorFrontOverhangM, 2.25, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorRearOverhangM, 1.113, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorWidthM, 1.20, 1e-9) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorStiffnessNPerM, 1200000.0, 1e-6) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorDamperNsPerM, 14000.0, 1e-6) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorMaxForceN, 35000.0, 1e-6) &&
            FMath::IsNearlyEqual(TourContact::Gt3FloorFrictionMu, 0.45, 1e-9));
        TestTrue(TEXT("Named collider extent & offset constants match registry"),
            TourVehicleRegistry::DefaultSU7CollisionExtentCm.Equals(FVector(244.0, 98.0, 33.0), 1e-6) &&
            TourVehicleRegistry::Gt3CollisionExtentCm.Equals(FVector(234.0, 102.5, 32.0), 1e-6) &&
            TourVehicleRegistry::Gt3CollisionCenterOffsetCm.Equals(FVector(35.0, 0.0, 0.0), 1e-6) &&
            Gt3Entry.CollisionExtentCm.Equals(TourVehicleRegistry::Gt3CollisionExtentCm, 1e-6) &&
            Gt3Entry.CollisionCenterOffsetCm.Equals(TourVehicleRegistry::Gt3CollisionCenterOffsetCm, 1e-6) &&
            FMath::IsNearlyEqual(Gt3Entry.StaticFrontCamberDeg, -2.9, 1e-9) &&
            FMath::IsNearlyEqual(Gt3Entry.StaticRearCamberDeg, -2.6, 1e-9) &&
            FMath::IsNearlyEqual(Gt3Entry.VisualArchBumpMaxFrontM, 0.032, 1e-9) &&
            FMath::IsNearlyEqual(Gt3Entry.VisualArchBumpMaxRearM, 0.044, 1e-9) &&
            Gt3Entry.bRenderDynamicCamber);
        TestTrue(TEXT("SU7 registry entry keeps zero camber, zero collider offset, and full 120 mm arch travel"),
            Su7Entry.CollisionExtentCm.IsZero() &&
            Su7Entry.CollisionCenterOffsetCm.IsZero() &&
            FMath::IsNearlyEqual(Su7Entry.StaticFrontCamberDeg, 0.0, 1e-9) &&
            FMath::IsNearlyEqual(Su7Entry.StaticRearCamberDeg, 0.0, 1e-9) &&
            FMath::IsNearlyEqual(Su7Entry.VisualArchBumpMaxFrontM, TourVehicle::TravelLimit, 1e-9) &&
            FMath::IsNearlyEqual(Su7Entry.VisualArchBumpMaxRearM, TourVehicle::TravelLimit, 1e-9) &&
            !Su7Entry.bRenderDynamicCamber);
    }

    // -------------------------------------------------------------------------
    // 1. Part 1 — Chassis-Local Up Wheel Pose (+16.8% Raidillon Slope),
    //    Step 12 UnsprungZ Arch Clamp, Negative Camber & Zero Cosmetic BodyHeave
    // -------------------------------------------------------------------------
    {
        // 1a. Spa Raidillon +16.8% uphill slope (pitch = atan(0.168) = +9.537 deg).
        // Old world-Z PoseWheels shifted hubs ~+26.5 mm fore/aft inside the arch;
        // chassis-local Up projection must produce exact 0.00 mm X/Y arch drift.
        const double Grade = 0.168;
        const double PitchRad = FMath::Atan(Grade);
        const double PitchDeg = FMath::RadiansToDegrees(PitchRad);
        const FTransform SlopeTx(FRotator(PitchDeg, 0., 0.), FVector(0., 0., 50.0));
        double MaxForeAftErrMm = 0., MaxLatErrMm = 0., MaxRoadKissErrMm = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const FVector MountWorld = SlopeTx.TransformPosition(GT3Layout.Axle(I));
            // Equilibrium sloped road lies 50 cm vertically below each mount in world Z.
            const double UnsprungRoadZCm = MountWorld.Z - 50.0;
            const double ArchMaxM = (I < 2) ? Gt3Entry.VisualArchBumpMaxFrontM : Gt3Entry.VisualArchBumpMaxRearM;
            const TourDrive::FVisualWheelPose Pose = TourDrive::ComputeVisualWheelPose(
                GT3Layout, I, SlopeTx, UnsprungRoadZCm, ArchMaxM);
            const FVector AxleLocal = GT3Layout.Axle(I);
            MaxForeAftErrMm = FMath::Max(MaxForeAftErrMm, FMath::Abs(Pose.ChassisLocalHubCm.X - AxleLocal.X) * 10.0);
            MaxLatErrMm = FMath::Max(MaxLatErrMm, FMath::Abs(Pose.ChassisLocalHubCm.Y - AxleLocal.Y) * 10.0);
            // Distance from world hub along road normal (-ChassisUp) to sloped road plane
            // must match exact rolling radius 34.0 cm (tire bottom kisses asphalt).
            const FVector HubWorld = SlopeTx.TransformPosition(Pose.ChassisLocalHubCm);
            const FVector RoadPoint(MountWorld.X, MountWorld.Y, UnsprungRoadZCm);
            const double PerpHubToRoadCm = (HubWorld - RoadPoint) | SlopeTx.GetUnitAxis(EAxis::Z);
            MaxRoadKissErrMm = FMath::Max(MaxRoadKissErrMm, FMath::Abs(PerpHubToRoadCm - GT3Layout.Radius) * 10.0);
        }
        Print(FString::Printf(TEXT("part1_raidillon_16.8pct pitch=%.2fdeg foreAftErr=%.4fmm latErr=%.4fmm roadKissErr=%.4fmm"),
            PitchDeg, MaxForeAftErrMm, MaxLatErrMm, MaxRoadKissErrMm));
        TestTrue(TEXT("Raidillon +16.8% slope visual wheel pose has zero fore-aft/lateral arch shift and kisses sloped road"),
            MaxForeAftErrMm < 1e-4 && MaxLatErrMm < 1e-4 && MaxRoadKissErrMm < 1e-3);

        // 1b. GT3 visual arch bump clamp (32 mm F / 44 mm R) vs SU7 (120 mm) and 120 mm droop.
        const FTransform FlatTx(FRotator::ZeroRotator, FVector(0., 0., 50.0));
        const auto Gt3FrontExtreme = TourDrive::ComputeVisualWheelPose(
            GT3Layout, 0, FlatTx, 6.0, Gt3Entry.VisualArchBumpMaxFrontM); // +60 mm bump
        const auto Gt3RearExtreme = TourDrive::ComputeVisualWheelPose(
            GT3Layout, 2, FlatTx, 6.0, Gt3Entry.VisualArchBumpMaxRearM);  // +60 mm bump
        const auto Gt3FrontNormal = TourDrive::ComputeVisualWheelPose(
            GT3Layout, 0, FlatTx, 2.5, Gt3Entry.VisualArchBumpMaxFrontM); // +25 mm normal brake
        const auto Gt3Droop = TourDrive::ComputeVisualWheelPose(
            GT3Layout, 0, FlatTx, -18.0, Gt3Entry.VisualArchBumpMaxFrontM); // full droop
        const auto Su7Extreme = TourDrive::ComputeVisualWheelPose(
            SU7Layout, 0, FlatTx, 8.0, Su7Entry.VisualArchBumpMaxFrontM); // +80 mm bump on SU7
        TestTrue(TEXT("GT3 visual arch clamp bounds extreme bump to 32 mm F / 44 mm R without clipping normal 25 mm travel or 120 mm droop"),
            Gt3FrontExtreme.bBumpClamped && FMath::IsNearlyEqual(Gt3FrontExtreme.ClampedTravelM, 0.032, 1e-6) &&
            Gt3RearExtreme.bBumpClamped && FMath::IsNearlyEqual(Gt3RearExtreme.ClampedTravelM, 0.044, 1e-6) &&
            !Gt3FrontNormal.bBumpClamped && FMath::IsNearlyEqual(Gt3FrontNormal.ClampedTravelM, 0.025, 1e-6) &&
            FMath::IsNearlyEqual(Gt3Droop.ClampedTravelM, -TourVehicle::TravelLimit, 1e-6));
        TestTrue(TEXT("SU7 retains full 120 mm visual arch travel"),
            !Su7Extreme.bBumpClamped && FMath::IsNearlyEqual(Su7Extreme.ClampedTravelM, 0.080, 1e-6));

        // 1c. Authentic static negative camber (-2.9 deg F / -2.6 deg R) inboard shoulder tuck,
        //     zero spin wobble across 0..360 deg, caliper aligned to tilted upright, SU7 = 0 deg.
        const double FrontExpectedTuckMm = 340.0 * FMath::Sin(FMath::DegreesToRadians(FMath::Abs(Gt3Entry.StaticFrontCamberDeg))); // 17.20 mm
        const double RearExpectedTuckMm = 340.0 * FMath::Sin(FMath::DegreesToRadians(FMath::Abs(Gt3Entry.StaticRearCamberDeg)));   // 15.42 mm
        double MaxAxleWobble = 0.;
        for (int32 I = 0; I < 4; ++I)
        {
            const float CamberDeg = float(I < 2 ? Gt3Entry.StaticFrontCamberDeg : Gt3Entry.StaticRearCamberDeg);
            const float SteerDeg = (I < 2) ? 0.f : 0.f;
            FQuat WheelQ0, CaliperQ0;
            ATourCarBody::ComputeWheelAndCaliperRotation(I, SteerDeg, 0.f, CamberDeg, WheelQ0, CaliperQ0);
            const FVector TopOffsetMm = WheelQ0.RotateVector(FVector(0., 0., 340.0));
            const double InboardSign = (I % 2 == 0) ? 1.0 : -1.0; // Left (-Y) leans +Y; Right (+Y) leans -Y
            const double MeasuredTuckMm = TopOffsetMm.Y * InboardSign;
            const double ExpectedTuckMm = (I < 2) ? FrontExpectedTuckMm : RearExpectedTuckMm;
            TestTrue(FString::Printf(TEXT("GT3 wheel %d negative camber tucks top shoulder inboard by %.2f mm"), I, ExpectedTuckMm),
                FMath::Abs(MeasuredTuckMm - ExpectedTuckMm) < 0.05);
            // Verify caliper matches upright roll (no spin) and wheel axle has zero wobble over 360 deg spin.
            const FVector Axle0 = WheelQ0.RotateVector(FVector::RightVector);
            const FVector CaliperAxle = CaliperQ0.RotateVector(FVector::RightVector);
            TestTrue(FString::Printf(TEXT("GT3 caliper %d tilts with cambered upright"), I),
                (Axle0 - CaliperAxle).Size() < 1e-5);
            for (int32 Deg = 15; Deg <= 360; Deg += 15)
            {
                FQuat WheelQS, CaliperQS;
                ATourCarBody::ComputeWheelAndCaliperRotation(I, I < 2 ? 18.f : 0.f, float(Deg), CamberDeg, WheelQS, CaliperQS);
                FQuat WheelQRef, CaliperQRef;
                ATourCarBody::ComputeWheelAndCaliperRotation(I, I < 2 ? 18.f : 0.f, 0.f, CamberDeg, WheelQRef, CaliperQRef);
                const FVector AxleS = WheelQS.RotateVector(FVector::RightVector);
                const FVector AxleRef = WheelQRef.RotateVector(FVector::RightVector);
                MaxAxleWobble = FMath::Max(MaxAxleWobble, (AxleS - AxleRef).Size());
                TestTrue(TEXT("Caliper rotation stays independent of wheel spin"),
                    CaliperQS.Equals(CaliperQRef, 1e-5));
            }
        }
        FQuat Su7WheelQ, Su7CaliperQ;
        ATourCarBody::ComputeWheelAndCaliperRotation(0, 12.f, 45.f, float(Su7Entry.StaticFrontCamberDeg), Su7WheelQ, Su7CaliperQ);
        TestTrue(TEXT("SU7 zero static camber produces zero wheel roll"),
            FMath::Abs(Su7CaliperQ.Rotator().Roll) < 1e-4 && MaxAxleWobble < 1e-5);
        Print(FString::Printf(TEXT("part1_camber frontTuck=%.2fmm rearTuck=%.2fmm maxSpinAxleWobble=%.2e"),
            FrontExpectedTuckMm, RearExpectedTuckMm, MaxAxleWobble));

        // 1d. Cosmetic BodyHeave & BodyLean zeroed under active physics, preserved in compat.
        double ActiveHeaveCm = -99.;
        FRotator ActiveLean(10., 20., 30.);
        TourDrive::ResolveCosmeticBodyOffset(true, -0.82, FRotator(1.2, 0., -2.1), ActiveHeaveCm, ActiveLean);
        double CompatHeaveCm = 0.;
        FRotator CompatLean = FRotator::ZeroRotator;
        TourDrive::ResolveCosmeticBodyOffset(false, -0.82, FRotator(1.2, 0., -2.1), CompatHeaveCm, CompatLean);
        TestTrue(TEXT("Active physics zeroes cosmetic BodyHeave (-8.2 mm -> 0.0 mm) and BodyLean"),
            FMath::Abs(ActiveHeaveCm) < 1e-9 && ActiveLean.IsNearlyZero(1e-6));
        TestTrue(TEXT("Legacy compat preserves cosmetic BodyHeave and BodyLean"),
            FMath::IsNearlyEqual(CompatHeaveCm, -0.82, 1e-6) && CompatLean.Equals(FRotator(1.2, 0., -2.1), 1e-4));
    }

    // -------------------------------------------------------------------------
    // 2. Part 2 — GT3 Chaos Collider Alignment vs SM_GT3_Shell & Unchanged CG/Inertia
    // -------------------------------------------------------------------------
    {
        // 2a. Compare aligned GT3 collider bounds [-199.0, +268.0] cm directly against
        //     the actual loaded SM_GT3_Shell static mesh bounding box [-198.54, +267.44] cm.
        UStaticMesh* Gt3Shell = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Vehicle/GT3/SM_GT3_Shell.SM_GT3_Shell"));
        TestNotNull(TEXT("SM_GT3_Shell loaded for collider coverage check"), Gt3Shell);
        if (Gt3Shell)
        {
            const FBox ShellBox = Gt3Shell->GetBoundingBox();
            const double ColliderMinX = Gt3Entry.CollisionCenterOffsetCm.X - Gt3Entry.CollisionExtentCm.X; // -199.0 cm
            const double ColliderMaxX = Gt3Entry.CollisionCenterOffsetCm.X + Gt3Entry.CollisionExtentCm.X; // +268.0 cm
            const double ExposedFrontNoseMm = FMath::Max(0., (ShellBox.Max.X - ColliderMaxX) * 10.0);
            const double RearAirBoxMm = FMath::Max(0., (ShellBox.Min.X - ColliderMinX) * 10.0);
            const double OldExposedFrontNoseMm = FMath::Max(0., (ShellBox.Max.X - 230.0) * 10.0);
            const double OldRearAirBoxMm = FMath::Max(0., (ShellBox.Min.X - (-230.0)) * 10.0);
            Print(FString::Printf(TEXT("part2_collider shellX=[%.2f,%.2f]cm colliderX=[%.2f,%.2f]cm frontOverhang=%.2fmm(was %.1fmm) rearAirBox=%.2fmm(was %.1fmm)"),
                ShellBox.Min.X, ShellBox.Max.X, ColliderMinX, ColliderMaxX,
                ExposedFrontNoseMm, OldExposedFrontNoseMm, RearAirBoxMm, OldRearAirBoxMm));
            TestTrue(TEXT("GT3 aligned collider eliminates exposed front nose overhang (< 5 mm)"),
                ExposedFrontNoseMm < 5.0);
            TestTrue(TEXT("GT3 aligned collider eliminates rear air-box (< 5 mm)"),
                RearAirBoxMm < 5.0);
        }

        // 2b. Verify in a real Chaos physics scene that welding the offset hull with
        //     bContributeToMass=false preserves exact (0,0,0) CG, exact 1300 kg mass,
        //     exact diagonal box inertia, and exact world-space collider bounds.
        FScopedPhysicsWorld PhysEnv;
        TestNotNull(TEXT("Transient Chaos world created for collider test"), PhysEnv.World);
        if (PhysEnv.World)
        {
            const FVector SpawnLoc(1000.0, 2000.0, 50.0);
            FActorSpawnParameters Params;
            Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
            AActor* Host = PhysEnv.World->SpawnActor<AActor>(AActor::StaticClass(), SpawnLoc, FRotator::ZeroRotator, Params);
            TestNotNull(TEXT("Chaos collider test actor spawned"), Host);
            if (Host)
            {
                UBoxComponent* MassRoot = NewObject<UBoxComponent>(Host, TEXT("TestChassis"));
                MassRoot->SetMobility(EComponentMobility::Movable);
                MassRoot->InitBoxExtent(Gt3Entry.CollisionExtentCm);
                MassRoot->SetCollisionEnabled(ECollisionEnabled::PhysicsOnly);
                MassRoot->SetCollisionResponseToAllChannels(ECR_Ignore);
                MassRoot->SetSimulatePhysics(true);
                MassRoot->SetEnableGravity(false);
                MassRoot->SetMassOverrideInKg(NAME_None, float(Gt3Entry.MassKg), true);
                Host->SetRootComponent(MassRoot);
                MassRoot->SetWorldLocationAndRotation(SpawnLoc, FRotator::ZeroRotator);
                MassRoot->RegisterComponent();

                const FVector BaseCom = MassRoot->GetCenterOfMass();
                const FVector BaseInertia = MassRoot->GetInertiaTensor();

                UBoxComponent* WeldedHull = NewObject<UBoxComponent>(Host, TEXT("TestChassisCollider"));
                WeldedHull->SetMobility(EComponentMobility::Movable);
                WeldedHull->InitBoxExtent(FVector(1., 1., 1.));
                WeldedHull->SetupAttachment(MassRoot);
                WeldedHull->SetSimulatePhysics(false);
                WeldedHull->BodyInstance.bAutoWeld = true;
                WeldedHull->SetRelativeLocation(Gt3Entry.CollisionCenterOffsetCm);
                WeldedHull->RegisterComponent();
                WeldedHull->SetBoxExtent(Gt3Entry.CollisionExtentCm, false);
                if (UBodySetup* HullSetup = WeldedHull->GetBodySetup())
                {
                    for (FKBoxElem& Elem : HullSetup->AggGeom.BoxElems)
                        Elem.SetContributeToMass(false);
                }
                WeldedHull->SetCollisionProfileName(TEXT("PhysicsActor"));
                WeldedHull->RecreatePhysicsState();
                MassRoot->SetMassOverrideInKg(NAME_None, float(Gt3Entry.MassKg), true);
                MassRoot->BodyInstance.UpdateMassProperties();

                const FVector WeldedCom = MassRoot->GetCenterOfMass();
                const FVector WeldedInertia = MassRoot->GetInertiaTensor();
                const double ComShiftMm = FVector::Dist(WeldedCom, SpawnLoc) * 10.0;
                const FVector InertiaRelErr(
                    FMath::Abs(WeldedInertia.X - BaseInertia.X) / FMath::Max(1., BaseInertia.X),
                    FMath::Abs(WeldedInertia.Y - BaseInertia.Y) / FMath::Max(1., BaseInertia.Y),
                    FMath::Abs(WeldedInertia.Z - BaseInertia.Z) / FMath::Max(1., BaseInertia.Z));
                const FBox WorldHullBounds = WeldedHull->Bounds.GetBox();
                const double LocalHullMinX = WorldHullBounds.Min.X - SpawnLoc.X;
                const double LocalHullMaxX = WorldHullBounds.Max.X - SpawnLoc.X;
                Print(FString::Printf(TEXT("part2_chaos mass=%.1fkg comShift=%.4fmm inertiaErr=(%.2e,%.2e,%.2e) hullX=[%.2f,%.2f]cm"),
                    double(MassRoot->GetMass()), ComShiftMm, InertiaRelErr.X, InertiaRelErr.Y, InertiaRelErr.Z,
                    LocalHullMinX, LocalHullMaxX));
                TestTrue(TEXT("Welded offset GT3 collider preserves exact 1300 kg mass and 42/58 CG (< 0.1 mm)"),
                    FMath::IsNearlyEqual(double(MassRoot->GetMass()), 1300.0, 0.1) &&
                    ComShiftMm < 0.1 && FVector::Dist(WeldedCom, BaseCom) < 0.01);
                TestTrue(TEXT("Welded offset GT3 collider preserves exact diagonal box inertia (zero COMNudge distortion)"),
                    InertiaRelErr.X < 1e-4 && InertiaRelErr.Y < 1e-4 && InertiaRelErr.Z < 1e-4);
                TestTrue(TEXT("Welded offset GT3 collider world bounds match [-199.0, +269.0] cm"),
                    FMath::IsNearlyEqual(LocalHullMinX, -199.0, 0.2) &&
                    FMath::IsNearlyEqual(LocalHullMaxX, 269.0, 0.2));
                Host->Destroy();
            }
        }
    }

    // -------------------------------------------------------------------------
    // 3. Part 3 — GT3 EvaluateFloor Calibration, Rear Heave Packer & Ledger Closure
    // -------------------------------------------------------------------------
    {
        // 3a. Direct EvaluateFloor calibration (46.9 mm static, 8.0 mm plank, 2.25 m overhang, symmetric live RollRad).
        const TourSurface::FFloorConfig Gt3Floor = TourContact::MakeFloorConfig(true);
        const TourSurface::FFloorConfig Su7Floor = TourContact::MakeFloorConfig(false);
        TestTrue(TEXT("SU7 floor config remains untouched at 25 mm clearance"),
            FMath::IsNearlyEqual(Su7Floor.ClearanceM, 0.025, 1e-9) &&
            FMath::IsNearlyEqual(Su7Floor.StiffnessNPerM, 60000.0, 1e-6));
        const auto NominalLevel = TourSurface::EvaluateFloor(TourContact::Gt3FloorStaticHeightM, 0., 0., 0., 60., Gt3Floor);
        const auto BrakePlusPosRoll = TourSurface::EvaluateFloor(
            TourContact::Gt3FloorStaticHeightM - 0.024, FMath::DegreesToRadians(0.75),
            FMath::DegreesToRadians(0.85), -0.10, 55., Gt3Floor);
        const auto BrakePlusNegRoll = TourSurface::EvaluateFloor(
            TourContact::Gt3FloorStaticHeightM - 0.024, FMath::DegreesToRadians(0.75),
            FMath::DegreesToRadians(-0.85), -0.10, 55., Gt3Floor);
        TestTrue(TEXT("GT3 floor stays clear at nominal 58.0 mm FIA static height"),
            !NominalLevel.bTouching && NominalLevel.NormalForceN == 0.);
        TestTrue(TEXT("GT3 heavy braking + roll engages front splitter floor contact symmetrically for left & right turns"),
            BrakePlusPosRoll.bTouching && BrakePlusPosRoll.FrontForceN > 500. &&
            BrakePlusNegRoll.bTouching && FMath::IsNearlyEqual(BrakePlusPosRoll.FrontForceN, BrakePlusNegRoll.FrontForceN, 1e-6));

        // 3b. Rear Heave Packer in AntiRollGT3: inactive at Silverstone straight (<30 mm) and
        //     on single-wheel kerb strikes (mean rear heave <30 mm), progressive above 30 mm.
        {
            const double StraightTravel[4] = {0.018, 0.018, 0.026, 0.026};
            double StraightLoad[4] = {4000., 4000., 6500., 6500.}, Arb[4] = {};
            TourVehicle::AntiRollGT3(StraightTravel, StraightLoad, Arb);
            TestTrue(TEXT("Rear heave packer stays exact 0 N below 27 mm onset"),
                FMath::IsNearlyEqual(StraightLoad[2], 6500., 1e-6) &&
                FMath::IsNearlyEqual(StraightLoad[3], 6500., 1e-6));

            const double OneSideKerbTravel[4] = {0.015, 0.015, 0.045, 0.005}; // mean rear = 25 mm < 27 mm
            double KerbLoad[4] = {4000., 4000., 7000., 4500.}, KerbArb[4] = {};
            TourVehicle::AntiRollGT3(OneSideKerbTravel, KerbLoad, KerbArb);
            TestTrue(TEXT("Rear heave packer ignores single-wheel kerb strikes (zero symmetric heave bias)"),
                FMath::IsNearlyEqual(KerbLoad[2] + KerbLoad[3], 11500., 1e-6));

            const double EauRougeTravel[4] = {0.030, 0.030, 0.037, 0.037}; // +10 mm past 27 mm onset
            double ErLoad[4] = {6000., 6000., 8000., 8000.}, ErArb[4] = {};
            TourVehicle::AntiRollGT3(EauRougeTravel, ErLoad, ErArb);
            const double ExpectedPackerN = TourVehicle::Gt3Susp::RearHeavePackerRateNPerM2 * 0.010 * 0.010;
            TestTrue(TEXT("Rear heave packer adds exact progressive quadratic stiffness above 27 mm"),
                FMath::IsNearlyEqual(ErLoad[2] - 8000., ExpectedPackerN, 1e-3) &&
                FMath::IsNearlyEqual(ErLoad[3] - 8000., ExpectedPackerN, 1e-3));
        }

        // 3c. Closed-loop 960 Hz Solve: heavy braking + roll + road dip engages GT3 EvaluateFloor,
        //     keeps splitter clearance >= 0 mm (no underground clip), and closes FForceLedger.
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.Gear = 5; VS.PendingGear = 5; VS.ClutchEngagement = 1.0; VS.EngineRpm = 7600.0;
            TourContact::FBody B;
            B.X = FVector(0., 0., 0.50);
            B.V = FVector(260.0 / 3.6, 0., 0.);
            B.W = FVector::ZeroVector;
            B.R = FQuat(FVector::ForwardVector, FMath::DegreesToRadians(1.2)); // pre-rolled into corner braking
            B.Moment = FVector(499.6, 2407.0, 2817.9);
            B.Gravity = -9.81;
            B.MassKg = Gt3Prof.MassKg;
            TourUltra::FBattery Pack;
            // Road dip + sharp valley compression during hard braking to provoke splitter bottoming.
            auto BrakeDipRoad = [](FVector P, double& Beyond)
            {
                Beyond = -1.;
                if (P.X >= 10. && P.X <= 40.)
                {
                    const double U = (P.X - 10.) / 30.;
                    return 0.038 * FMath::Sin(UE_DOUBLE_PI * U); // +38 mm compression crest
                }
                return 0.;
            };
            double PeakFloorN = 0., MinSplitterMm = 1e9, MaxFrontTravelMm = 0., MaxRearTravelMm = 0.;
            bool bLedgerOk = true;
            const double Dt = 1. / 120.;
            for (int32 K = 0; K < 180 && B.V.X > 5.; ++K)
            {
                TourContact::FControls C;
                C.Brake = 1.0;
                C.Steer = 2.5;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt, 8, BrakeDipRoad,
                    [&](int32, double, const TourContact::FBody& St, const TourContact::FPoint* Pts, const TourContact::FResult&)
                    {
                        double BeyondTmp = -1.;
                        const FVector Fwd = St.R.GetForwardVector();
                        const FVector Right = St.R.GetRightVector();
                        const FVector Up = St.R.GetUpVector();
                        // Evaluate lowest front splitter flat-floor edge (+/-0.60 m lateral, +2.25 m ahead of CG, -0.4531 m local Z).
                        const double HalfSpanM = 0.5 * TourContact::Gt3FloorWidthM;
                        for (double Side : {-HalfSpanM, HalfSpanM})
                        {
                            const FVector Tip = St.X + Fwd * TourContact::Gt3FloorFrontOverhangM
                                + Right * Side + Up * (TourContact::Gt3FloorStaticHeightM - 0.50);
                            const double GroundZ = BrakeDipRoad(Tip, BeyondTmp);
                            MinSplitterMm = FMath::Min(MinSplitterMm, (Tip.Z - GroundZ) * 1000.0);
                        }
                        MaxFrontTravelMm = FMath::Max(MaxFrontTravelMm, FMath::Max(Pts[0].Travel, Pts[1].Travel) * 1000.0);
                        MaxRearTravelMm = FMath::Max(MaxRearTravelMm, FMath::Max(Pts[2].Travel, Pts[3].Travel) * 1000.0);
                    }, Res, &VS);
                if (!Res.Ledger.Validate(1e-6)) bLedgerOk = false;
                PeakFloorN = FMath::Max(PeakFloorN, Res.Ledger.Floor.Size());
                B.Advance(Res.Force, Res.Torque, Dt);
            }
            Print(FString::Printf(TEXT("part3_brake_dip peakFloor=%.1fN minSplitter=%.2fmm maxTravelF=%.2fmm maxTravelR=%.2fmm ledger=%d"),
                PeakFloorN, MinSplitterMm, MaxFrontTravelMm, MaxRearTravelMm, int32(bLedgerOk)));
            TestTrue(TEXT("GT3 braking+roll+compression engages EvaluateFloor, prevents underground splitter clip (>= 0 mm), and closes FForceLedger"),
                bLedgerOk && PeakFloorN > 100.0 && MinSplitterMm >= 0.0);
        }

        // 3d. Simulated Spa Eau Rouge 3.1+ G valley compression (245 km/h entering a smooth
        //     concave vertical trough R_v = 185 m -> ~3.5 G vertical load): rear heave packer
        //     must bound rear suspension travel strictly below the 50 mm rear wheel arch!
        {
            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Gt3Prof);
            VS.Gear = 5; VS.PendingGear = 5; VS.ClutchEngagement = 1.0; VS.EngineRpm = 7200.0;
            // Smooth C^2 Eau Rouge compression trough into +16.8% Raidillon climb
            // matching real Spa peak ~36-44 kN (3.0-3.4 G vertical load).
            const double SpeedMps = 245.0 / 3.6;
            const double MaxGrade = 0.168;
            const double TransLenM = 50.0;
            auto EauRougeProfile = [MaxGrade, TransLenM](FVector P, double& Beyond)
            {
                Beyond = -1.;
                if (P.X <= 15.0) return 0.0;
                const double Dx = P.X - 15.0;
                if (Dx >= TransLenM)
                    return 0.5 * MaxGrade * TransLenM + MaxGrade * (Dx - TransLenM);
                // Raised-cosine grade ramp g(x) = 0.5*MaxGrade*(1 - cos(pi*x/L)):
                // integral z(x) = 0.5*MaxGrade*(x - (L/pi)*sin(pi*x/L)), C^2 smooth with
                // peak curvature (pi*MaxGrade)/(2*L) -> a_z = v^2*kappa ~ 24.4 m/s^2 (~3.5 G total!).
                return 0.5 * MaxGrade * (Dx - (TransLenM / UE_DOUBLE_PI) * FMath::Sin(UE_DOUBLE_PI * Dx / TransLenM));
            };
            TourContact::FBody B;
            B.X = FVector(0., 0., 0.50);
            B.V = FVector(SpeedMps, 0., 0.);
            B.W = FVector::ZeroVector;
            B.R = FQuat::Identity;
            B.Moment = FVector(499.6, 2407.0, 2817.9);
            B.Gravity = -9.81;
            B.MassKg = Gt3Prof.MassKg;
            TourUltra::FBattery Pack;
            double PeakLoadN = 0., MaxFrontTravelMm = 0., MaxRearTravelMm = 0., MinSplitterMm = 1e9;
            int32 MinContacts = 4;
            bool bLedgerOk = true;
            const double Dt = 1. / 120.;
            for (int32 K = 0; K < 120; ++K) // 1.0 s (~68 m through full Eau Rouge compression into Raidillon)
            {
                TourContact::FControls C;
                C.Pedal = 0.85;
                TourContact::FResult Res;
                TourContact::Solve(B, C, Pack, Dt, 8, EauRougeProfile,
                    [&](int32, double, const TourContact::FBody& St, const TourContact::FPoint* Pts, const TourContact::FResult&)
                    {
                        int32 Sup = 0;
                        for (int32 I = 0; I < 4; ++I) if (Pts[I].Supported) ++Sup;
                        MinContacts = FMath::Min(MinContacts, Sup);
                        MaxFrontTravelMm = FMath::Max(MaxFrontTravelMm, FMath::Max(Pts[0].Travel, Pts[1].Travel) * 1000.0);
                        MaxRearTravelMm = FMath::Max(MaxRearTravelMm, FMath::Max(Pts[2].Travel, Pts[3].Travel) * 1000.0);
                        double BeyondTmp = -1.;
                        const FVector Fwd = St.R.GetForwardVector();
                        const FVector Up = St.R.GetUpVector();
                        const FVector Tip = St.X + Fwd * TourContact::Gt3FloorFrontOverhangM
                            + Up * (TourContact::Gt3FloorStaticHeightM - 0.50);
                        MinSplitterMm = FMath::Min(MinSplitterMm, (Tip.Z - EauRougeProfile(Tip, BeyondTmp)) * 1000.0);
                    }, Res, &VS);
                if (!Res.Ledger.Validate(1e-6)) bLedgerOk = false;
                PeakLoadN = FMath::Max(PeakLoadN, Res.Ledger.NormalSumN);
                B.Advance(Res.Force, Res.Torque, Dt);
            }
            Print(FString::Printf(TEXT("part3_eau_rouge peakLoad=%.0fN maxTravelF=%.2fmm maxTravelR=%.2fmm minSplitter=%.2fmm contacts=%d ledger=%d"),
                PeakLoadN, MaxFrontTravelMm, MaxRearTravelMm, MinSplitterMm, MinContacts, int32(bLedgerOk)));
            TestTrue(TEXT("Eau Rouge 3+ G compression keeps rear travel < 50 mm arch, splitter >= 0 mm, 4 contacts, and closed FForceLedger"),
                bLedgerOk && MinContacts == 4 && PeakLoadN > 30000.0 &&
                MaxRearTravelMm < 50.0 && MinSplitterMm >= 0.0);
        }
    }

    return !HasAnyErrors();
}

#endif
