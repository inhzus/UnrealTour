#include "TourTrack.h"
#include "CircuitElevation.h"
#include "CircuitLayout.h"
#include "CircuitScenery.h"
#include "CircuitVerge.h"
#include "../Camera/TourChaseCamera.h"
#include "../TourRoute.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/TourContact.h"
#include "../Vehicle/Physics/TourContactGeometry.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"

namespace
{
struct FScopedKerbWorld
{
    UWorld* World = nullptr;
    ATourTrack* Track = nullptr;

    FScopedKerbWorld()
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

        World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("TrackKerbTestWorld"),
                                    nullptr, false, ERHIFeatureLevel::Num, &IVS);
        if (!World) return;
        FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
        Context.SetCurrentWorld(World);

        FURL URL;
        World->InitializeActorsForPlay(URL);
        World->bShouldSimulatePhysics = true;
        World->BeginPlay();

        FActorSpawnParameters Params;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        Track = World->SpawnActor<ATourTrack>(FVector::ZeroVector, FRotator::ZeroRotator, Params);
    }

    ~FScopedKerbWorld()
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
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourKerbsAndGrassTest, "UnrealTour.Track.KerbsAndGrass",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourKerbsAndGrassTest::RunTest(const FString&)
{
    using namespace TourCircuit;
    FScopedKerbWorld Env;
    if (!TestNotNull(TEXT("Temporary track world created"), Env.World) ||
        !TestNotNull(TEXT("ATourTrack spawned"), Env.Track))
    {
        return false;
    }

    ATourTrack* Track = Env.Track;
    const FLayout Course;

    // ------------------------------------------------------------------ 1. Physical 3D kerb height & sawtooth rib profile
    struct FKerbProbe { const TCHAR* Name; double StationM; int32 Side; };
    const FKerbProbe Probes[] = {
        {TEXT("Abbey T1 inner"),    285.0, +1},
        {TEXT("Becketts T12 inner"),3745.0, -1},
        {TEXT("Stowe T15 inner"),   4930.0, +1},
        {TEXT("Club T18 inner"),    5580.0, +1},
    };

    for (const FKerbProbe& P : Probes)
    {
        const int32 Row = Course.Sample(P.StationM * 100.0);
        const double W = Course.Width(Row);
        const FVector Along = Course.Along(Row);

        // Adjacent asphalt must sit cleanly at surveyed 3D road surface Z (including crown & camber).
        FHitResult AsphaltHit;
        const double AsphaltLat = P.Side * (W - 60.0);
        const FVector AsphaltStart = Course.OffsetSurface(Row, AsphaltLat, 50.0);
        const double ExpectedAsphaltZ = Course.SurfaceZ(Row, AsphaltLat);
        TestTrue(FString::Printf(TEXT("%s asphalt trace hits"), P.Name),
                 Track->TraceGround(AsphaltHit, AsphaltStart, 65.0));
        TestTrue(FString::Printf(TEXT("%s asphalt Z matches surveyed surface (err=%.3f cm)"), P.Name, AsphaltHit.ImpactPoint.Z - ExpectedAsphaltZ),
                 FMath::Abs(AsphaltHit.ImpactPoint.Z - ExpectedAsphaltZ) < 0.08);

        // Leading beveled lip at +14 cm beyond edge must already stand proud (>= 3.2 cm above local road edge).
        FHitResult LipHit;
        const double LipLat = P.Side * (W + 14.0);
        const FVector LipStart = Course.OffsetSurface(Row, LipLat, 50.0);
        const double LipBaseZ = Course.SurfaceZ(Row, LipLat);
        TestTrue(FString::Printf(TEXT("%s kerb bevel lip trace hits"), P.Name),
                 Track->TraceGround(LipHit, LipStart, 65.0));
        const double LipRelZ = LipHit.ImpactPoint.Z - LipBaseZ;
        TestTrue(FString::Printf(TEXT("%s raised bevel lip height >= 3.2 cm (%.2f cm)"), P.Name, LipRelZ),
                 LipRelZ >= 3.2 && LipRelZ <= 4.6);
        TestTrue(FString::Printf(TEXT("%s bevel lip normal safe (N.Z=%.3f >= 0.94)"), P.Name, LipHit.ImpactNormal.Z),
                 LipHit.ImpactNormal.Z >= 0.94);

        // Longitudinal sweep along 2.0 m block at +84 cm crest to measure peak & sawtooth rib modulation.
        double MinCrestRelZ = 1e9, MaxCrestRelZ = -1e9, MinNormalZ = 1.0;
        const double CrestLat = P.Side * (W + 84.0);
        const FVector CrestStart0 = Course.OffsetSurface(Row, CrestLat, 50.0);
        const FVector CrestStart1 = Course.OffsetSurface(Row + 1, P.Side * (Course.Width(Row + 1) + 84.0), 50.0);
        const double CrestBase0 = Course.SurfaceZ(Row, CrestLat);
        const double CrestBase1 = Course.SurfaceZ(Row + 1, P.Side * (Course.Width(Row + 1) + 84.0));
        for (int32 Step = 0; Step <= 40; ++Step)
        {
            const double Frac = double(Step) / 40.0;
            const FVector ProbePt = FMath::Lerp(CrestStart0, CrestStart1, Frac);
            const double BaseZ = FMath::Lerp(CrestBase0, CrestBase1, Frac);
            FHitResult Hit;
            if (Track->TraceGround(Hit, ProbePt, 65.0))
            {
                const double RelZ = Hit.ImpactPoint.Z - BaseZ;
                MinCrestRelZ = FMath::Min(MinCrestRelZ, RelZ);
                MaxCrestRelZ = FMath::Max(MaxCrestRelZ, RelZ);
                MinNormalZ = FMath::Min(MinNormalZ, Hit.ImpactNormal.Z);
            }
        }
        const double RibDeltaCm = MaxCrestRelZ - MinCrestRelZ;
        AddInfo(FString::Printf(
            TEXT("Kerb %s: lip=%.2f cm crest=[%.2f..%.2f] cm ribDelta=%.2f cm minNormalZ=%.3f"),
            P.Name, LipRelZ, MinCrestRelZ, MaxCrestRelZ, RibDeltaCm, MinNormalZ));
        TestTrue(FString::Printf(TEXT("%s peak height in FIA 4.0-5.5 cm range (%.2f cm)"), P.Name, MaxCrestRelZ),
                 MaxCrestRelZ >= 4.0 && MaxCrestRelZ <= 5.5);
        TestTrue(FString::Printf(TEXT("%s measurable 3D sawtooth rib modulation >= 0.45 cm (%.2f cm)"), P.Name, RibDeltaCm),
                 RibDeltaCm >= 0.45);
        TestTrue(FString::Printf(TEXT("%s all kerb normals >= 0.94 (min=%.3f)"), P.Name, MinNormalZ),
                 MinNormalZ >= 0.94);

        // Outer edge at +103.5 cm returns cleanly to local cambered reveal Z.
        FHitResult OuterHit;
        const double OuterLat = P.Side * (W + 104.0);
        const FVector OuterStart = Course.OffsetSurface(Row, OuterLat, 50.0);
        const double OuterBaseZ = Course.SurfaceZ(Row, OuterLat);
        TestTrue(FString::Printf(TEXT("%s outer reveal returns to road plane (err=%.2f cm)"), P.Name, OuterHit.ImpactPoint.Z - OuterBaseZ),
                 Track->TraceGround(OuterHit, OuterStart, 65.0) && FMath::Abs(OuterHit.ImpactPoint.Z - OuterBaseZ) < 0.15);
    }

    // Hamilton Straight shoulder (no corner kerb) must stay flat at 0 cm.
    {
        FHitResult StraightHit;
        const FVector StraightPt = Course.OffsetSurface(0, Course.Width(0) + 50.0, 50.0);
        TestTrue(TEXT("Hamilton Straight shoulder stays flat at 0 cm"),
                 Track->TraceGround(StraightHit, StraightPt, 65.0) && FMath::Abs(StraightHit.ImpactPoint.Z) < 0.05);
    }

    // ------------------------------------------------------------------ 2. High-speed wheel response on 3D kerb (210 km/h, SU7 + GT3)
    TourContactGeometry::FTriangleField Field;
    BuildTriangleFieldFromTrack(Track, Field);
    TestTrue(TEXT("Cooked collision field populated"), Field.Faces.Num() > 250000);

    TArray<FVector> Centerline;
    ATourTrack::BuildCenterline(Centerline);
    TourDrive::FRoute Route;
    Route.Init(Centerline, ATourTrack::HalfWidth);

    auto RunKerbRide = [&](const TCHAR* CarLabel, bool bGT3, double StationM, int32 Side, double SpeedKph, double YawOffsetDeg)
    {
        const int32 Row = Course.Sample(StationM * 100.0);
        const double W = Course.Width(Row);
        const FVector Along = Course.Along(Row);
        const FVector Right = Course.Right(Row);
        const FRotator YawHeading(0.0, Along.Rotation().Yaw + Side * YawOffsetDeg, 0.0);
        const double SpeedMps = SpeedKph / 3.6;

        // Place car so inner-side wheels (Right for Side=+1, Left for Side=-1) ride over the 3D kerb,
        // aligned flush to the local 3D sloped & cambered road surface plane.
        const double CarLatCm = Side * (W - 42.0);
        const FVector StartCm = Course.OffsetSurface(Row, CarLatCm, 50.0);
        FHitResult StartHit;
        const FVector RoadN = (Track->TraceGround(StartHit, StartCm, 65.0) && StartHit.ImpactNormal.Z > 0.9)
            ? StartHit.ImpactNormal.GetSafeNormal() : FVector::UpVector;
        const FVector Fwd2D = YawHeading.Vector();
        const FVector Fwd = (Fwd2D - RoadN * (Fwd2D | RoadN)).GetSafeNormal();
        const FQuat StartQuat = FRotationMatrix::MakeFromXZ(Fwd, RoadN).ToQuat();
        const FElevationSampler& Elev = GetSilverstoneElevation();

        TourUltra::FVehicleState VS;
        if (bGT3) VS.ApplyProfile(TourVehicleRegistry::MakeProfile(
            TourVehicleRegistry::ByKind(TourVehicleRegistry::EKind::HuracanGT3)));
        const double MassKg = bGT3 ? VS.Profile.MassKg : TourUltra::FSpec::Mass;

        TourContact::FBody Body;
        Body.X = StartCm * 0.01;
        Body.V = Fwd * SpeedMps;
        Body.W = FVector::ZeroVector;
        Body.R = StartQuat;
        Body.Moment = FVector(MassKg * (1.96 * 1.96 + 0.66 * 0.66) / 12.0,
                              MassKg * (4.88 * 4.88 + 0.66 * 0.66) / 12.0,
                              MassKg * (4.88 * 4.88 + 1.96 * 1.96) / 12.0);
        Body.Gravity = -9.81;
        Body.MassKg = MassKg;
        TourUltra::FBattery Battery;
        TourContact::FControls Controls;
        Controls.Pedal = 0.25;

        auto QueryFP = [&](const FVector& CenterM, const FVector& LongAxis, const FVector& LatAxis,
                           double HalfLengthM, double HalfWidthM, TourContactGeometry::FFootprint& Out)
        {
            Out = TourContactGeometry::FFootprint();
            Out.Center = CenterM; Out.LongAxis = LongAxis; Out.LatAxis = LatAxis;
            Out.HalfLengthM = HalfLengthM; Out.HalfWidthM = HalfWidthM;
            const FVector Ccm = CenterM * 100.0;
            const auto Patch = Route.Project(FVector2D(Ccm), Row);
            const double HalfW = FLayout::Width(Patch.Edge);
            Out.CenterBeyond = Patch.Distance - HalfW;
            bool bHit = false;
            const double DefaultM = FallbackGroundHeightCm(Ccm.X, Ccm.Y) * 0.01;
            Out.CenterHeightM = Field.SamplePointM(CenterM, DefaultM, bHit, true);
            const double Across = FVector2D::CrossProduct(Patch.Tangent, FVector2D(Ccm) - Patch.Point);
            Out.CenterSurfaceKind = Out.CenterBeyond <= 1e-6 ? 0 :
                (FTourChaseCamera::KerbAt(Patch.Along, Across, HalfW) > 0.25 ? 2 : 3);
            TourContactGeometry::FTriangleField::FRectResult RR;
            Field.QueryRectangle(CenterM, LongAxis, LatAxis, HalfLengthM, HalfWidthM, DefaultM, true, RR);
            Out.bOverlapHit = RR.bSweptHit;
            Out.bFieldCoverage = true;
            Out.TrianglesTested = RR.TrianglesTested;
            double MinH = 1e9, MaxH = -1e9;
            for (int32 K = 0; K < RR.Count && Out.Count < TourContactGeometry::MaxFootprintSamples; ++K)
            {
                auto S = RR.Samples[K];
                const FVector2D Scm(S.Ground.X * 100.0, S.Ground.Y * 100.0);
                const double Dx = Scm.X - Patch.Point.X, Dy = Scm.Y - Patch.Point.Y;
                const double AlongS = Patch.Along + Dx * Patch.Tangent.X + Dy * Patch.Tangent.Y;
                const double AcrossS = FVector2D::CrossProduct(Patch.Tangent, FVector2D(Dx, Dy));
                S.Beyond = FMath::Abs(AcrossS) - HalfW;
                S.SurfaceKind = S.Beyond <= 1e-6 ? 0 :
                    (FTourChaseCamera::KerbAt(AlongS, AcrossS, HalfW) > 0.25 ? 2 : 3);
                Out.Samples[Out.Count++] = S;
                MinH = FMath::Min(MinH, S.HeightM);
                MaxH = FMath::Max(MaxH, S.HeightM);
            }
            Out.MinHeightM = Out.Count > 0 ? MinH : RR.MinHeightM;
            Out.MaxHeightM = Out.Count > 0 ? MaxH : RR.MaxHeightM;
        };

        const int32 KerbWheelIdx = (Side > 0) ? 1 : 0; // FR for right kerb, FL for left kerb
        double PeakKerbRelCm = 0.0;
        double PeakKerbTravelCm = -100.0, PeakRollDeg = 0.0, PeakYawRateDegS = 0.0, MaxChassisRelZCm = 0.0;
        int32 LostContacts = 0;
        bool bFinite = true;

        constexpr double OuterDt = 1.0 / 120.0;
        constexpr int32 OuterFrames = 54; // 0.45 s (~26 m at 210 km/h across ~38 sawtooth ribs)
        for (int32 F = 0; F < OuterFrames; ++F)
        {
            TourContact::FResult Res;
            TourContact::SolveClassifiedFootprint(
                Body, Controls, Battery, OuterDt, 8,
                [&](FVector P, double& Beyond)
                {
                    const auto Patch = Route.Project(FVector2D(P.X * 100.0, P.Y * 100.0), Row);
                    Beyond = Patch.Distance - FLayout::Width(Patch.Edge);
                    bool bHit = false;
                    return Field.SamplePointM(P, FallbackGroundHeightCm(P.X * 100.0, P.Y * 100.0) * 0.01, bHit, true);
                },
                [&](int32, double, const TourContact::FBody&, const TourContact::FPoint* Pts, const TourContact::FResult&)
                {
                    for (int32 I = 0; I < 4; ++I)
                    {
                        if (!Pts[I].Supported) ++LostContacts;
                    }
                    const FVector GP = Pts[KerbWheelIdx].Ground * 100.0;
                    const double RelCm = GP.Z - Elev.GroundElevationCm(GP.X, GP.Y);
                    PeakKerbRelCm = FMath::Max(PeakKerbRelCm, RelCm);
                    PeakKerbTravelCm = FMath::Max(PeakKerbTravelCm, Pts[KerbWheelIdx].Travel * 100.0);
                },
                Res, &VS,
                [&](const TourContact::FPoint&) { return 0; },
                QueryFP);

            Body.Advance(Res.Force, Res.Torque, OuterDt);
            if (!Body.X.ContainsNaN() && !Body.V.ContainsNaN() && !Body.W.ContainsNaN())
            {
                const FRotator Rot = Body.R.Rotator();
                PeakRollDeg = FMath::Max(PeakRollDeg, FMath::Abs(double(Rot.Roll)));
                PeakYawRateDegS = FMath::Max(PeakYawRateDegS, FMath::RadiansToDegrees(FMath::Abs(Body.W.Z)));
                const double LocalRoadZ = Elev.GroundElevationCm(Body.X.X * 100.0, Body.X.Y * 100.0);
                MaxChassisRelZCm = FMath::Max(MaxChassisRelZCm, Body.X.Z * 100.0 - LocalRoadZ);
            }
            else
            {
                bFinite = false;
                break;
            }
        }

        AddInfo(FString::Printf(
            TEXT("KerbRide %s @%.0f km/h (yaw=%.0f deg): peakKerbRelZ=%.2f cm peakTravel=%.2f cm maxChassisRelZ=%.1f cm peakRoll=%.2f deg peakYawRate=%.1f deg/s lostContacts=%d"),
            CarLabel, SpeedKph, YawOffsetDeg, PeakKerbRelCm, PeakKerbTravelCm,
            MaxChassisRelZCm, PeakRollDeg, PeakYawRateDegS, LostContacts));

        TestTrue(FString::Printf(TEXT("%s kerb ride finite"), CarLabel), bFinite);
        TestTrue(FString::Printf(TEXT("%s wheel sees real raised 3D kerb >= 3.5 cm (%.2f cm)"), CarLabel, PeakKerbRelCm),
                 PeakKerbRelCm >= 3.5 && PeakKerbRelCm <= 5.6);
        TestTrue(FString::Printf(TEXT("%s suspension compresses on kerb >= 1.5 cm (%.2f cm)"), CarLabel, PeakKerbTravelCm),
                 PeakKerbTravelCm >= 1.5 && PeakKerbTravelCm <= 11.5);
        TestEqual(FString::Printf(TEXT("%s zero wheel contact loss on 3D kerb"), CarLabel), LostContacts, 0);
        TestTrue(FString::Printf(TEXT("%s no airborne launch (maxRelZ=%.1f cm < 72 cm)"), CarLabel, MaxChassisRelZCm),
                 MaxChassisRelZCm < 72.0);
        TestTrue(FString::Printf(TEXT("%s stable chassis (roll=%.2f deg < 8, yawRate=%.1f deg/s < 18)"),
                                 CarLabel, PeakRollDeg, PeakYawRateDegS),
                 PeakRollDeg < 8.0 && PeakYawRateDegS < 18.0);
    };

    // Ride straight along Club apex kerb at 210 km/h (SU7 & GT3) + oblique 220 km/h Abbey crossing.
    RunKerbRide(TEXT("SU7-Club"), false, 5560.0, +1, 210.0, 0.0);
    RunKerbRide(TEXT("GT3-Club"), true,  5560.0, +1, 210.0, 0.0);
    RunKerbRide(TEXT("GT3-AbbeyCross"), true, 275.0, +1, 220.0, 8.0);

    // ------------------------------------------------------------------ 3. Grass tufts, verge skirt & micro-topography audit
    auto* CircuitMesh = FindObject<UProceduralMeshComponent>(Track, TEXT("Circuit"));
    if (TestNotNull(TEXT("Circuit procedural mesh present"), CircuitMesh))
    {
        const auto* SkirtSec = CircuitMesh->GetProcMeshSection(7);
        TestTrue(TEXT("Non-colliding VergeApronSkirt built in Section 7"),
                 SkirtSec != nullptr && SkirtSec->ProcIndexBuffer.Num() > 1000 && !SkirtSec->bEnableCollision);
    }

    TArray<UInstancedStaticMeshComponent*> GrassISMs;
    Track->GetComponents(GrassISMs);
    int32 TotalGrassTufts = 0;
    int32 OnTrackGrassTufts = 0;
    for (const auto* ISM : GrassISMs)
    {
        if (!ISM || !ISM->GetStaticMesh()) continue;
        const FString MeshName = ISM->GetStaticMesh()->GetName();
        if (!MeshName.Contains(TEXT("Grass")) && !MeshName.Contains(TEXT("Clover")) && !MeshName.Contains(TEXT("Tussock"))) continue;

        const int32 Count = ISM->GetInstanceCount();
        TotalGrassTufts += Count;
        TestEqual(FString::Printf(TEXT("%s collision disabled"), *MeshName),
                  ISM->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
        TestTrue(FString::Printf(TEXT("%s distance culling enabled"), *MeshName),
                 ISM->InstanceEndCullDistance > 0);

        // Spot-check every 17th instance to ensure zero grass tufts intrude onto the drivable road.
        for (int32 I = 0; I < Count; I += 17)
        {
            FTransform Tx;
            if (ISM->GetInstanceTransform(I, Tx, true))
            {
                const FVector P = Tx.GetLocation();
                const auto Proj = Route.Project(FVector2D(P.X, P.Y));
                if (Proj.Distance < FLayout::Width(Proj.Edge) + 200.0)
                {
                    ++OnTrackGrassTufts;
                }
            }
        }
    }
    AddInfo(FString::Printf(TEXT("3D Grass ISM audit: totalTufts=%d onTrackViolations=%d"),
                            TotalGrassTufts, OnTrackGrassTufts));
    TestTrue(TEXT("Substantial 3D trackside grass tufts scattered (>15000)"), TotalGrassTufts > 15000);
    TestEqual(TEXT("Zero 3D grass tufts intruding on road/kerb/apron"), OnTrackGrassTufts, 0);

    // Verify InfieldPaving coexistence: zero terrain micro-relief protrusion over Wing/Central/National
    // paving pads (all Section 6 terrain vertices overlapping paving stay strictly at FieldHeight = -5 cm),
    // and zero 3D grass tufts sprout through InfieldPaving or MarshalPosts/BigScreens.
    if (CircuitMesh)
    {
        const auto* PavingSec = CircuitMesh->GetProcMeshSection(3);
        const auto* TerrainSec = CircuitMesh->GetProcMeshSection(6);
        TestTrue(TEXT("InfieldPaving section 3 preserved"), PavingSec != nullptr && PavingSec->ProcIndexBuffer.Num() > 100);
        if (PavingSec && TerrainSec)
        {
            // Check Wing Paddock, Central Village pad, and National Paddock AABBs.
            const FBox2D PadChecks[] = {
                FBox2D(FVector2D(-14500., 800.), FVector2D(19500., 8200.)),
                FBox2D(FVector2D(-2500., 18000.), FVector2D(13500., 27000.)),
                FBox2D(FVector2D(90250., -26250.), FVector2D(106750., -1750.)),
            };
            const FElevationSampler& ElevCheck = GetSilverstoneElevation();
            int32 ProtrudingTerrainVerts = 0;
            for (const auto& V : TerrainSec->ProcVertexBuffer)
            {
                const FVector2D P(V.Position.X, V.Position.Y);
                for (const FBox2D& Box : PadChecks)
                {
                    const double ExpectedBase = ElevCheck.GroundElevationCm(P.X, P.Y) + FieldHeight;
                    if (Box.IsInside(P) && V.Position.Z > ExpectedBase + 0.5)
                        ++ProtrudingTerrainVerts;
                }
            }
            TestEqual(TEXT("Zero terrain vertices protruding above FieldHeight inside InfieldPaving pads"),
                      ProtrudingTerrainVerts, 0);

            int32 GrassOnPaving = 0;
            for (const auto* ISM : GrassISMs)
            {
                if (!ISM || !ISM->GetStaticMesh()) continue;
                const FString MeshName = ISM->GetStaticMesh()->GetName();
                if (!MeshName.Contains(TEXT("Grass")) && !MeshName.Contains(TEXT("Clover")) && !MeshName.Contains(TEXT("Tussock"))) continue;
                const int32 Count = ISM->GetInstanceCount();
                for (int32 I = 0; I < Count; ++I)
                {
                    FTransform Tx;
                    if (ISM->GetInstanceTransform(I, Tx, true))
                    {
                        const FVector2D P(Tx.GetLocation().X, Tx.GetLocation().Y);
                        for (const FBox2D& Box : PadChecks)
                        {
                            if (Box.IsInside(P)) ++GrassOnPaving;
                        }
                    }
                }
            }
            TestEqual(TEXT("Zero 3D grass tufts sprouting inside InfieldPaving pads"), GrassOnPaving, 0);
        }
    }

    // Verify off-track recovery shoulder at Row 690 stays at exact 3D FieldHeight (-5 cm) for TourGroundCheck.
    {
        FHitResult ShoulderHit;
        const FVector ShoulderBase = Course.Offset(690, Course.Width(690) + 460.0, 0.0);
        const double ExpectedZ = GetSilverstoneElevation().GroundElevationCm(ShoulderBase.X, ShoulderBase.Y) + FieldHeight;
        const FVector ShoulderPt(ShoulderBase.X, ShoulderBase.Y, ExpectedZ + 55.0);
        TestTrue(FString::Printf(TEXT("Row 690 grass shoulder collision stays at local FieldHeight (err=%.3f cm)"),
                                 ShoulderHit.ImpactPoint.Z - ExpectedZ),
                 Track->TraceGround(ShoulderHit, ShoulderPt, 65.0) &&
                 FMath::IsNearlyEqual(ShoulderHit.ImpactPoint.Z, ExpectedZ, 0.20));
    }

    // ------------------------------------------------------------------ 4. P0 Anti-Smearing Assets & 2K GroundMask Verification
    {
        UTexture2D* MaskTex = Track->GetGroundMaskTexture();
        TestNotNull(TEXT("2K GroundMask distance-field texture created"), MaskTex);
        if (MaskTex)
        {
            TestEqual(TEXT("GroundMask width is 2048"), MaskTex->GetSizeX(), 2048);
            TestEqual(TEXT("GroundMask height is 2048"), MaskTex->GetSizeY(), 2048);
        }
        TestNotNull(TEXT("M_SilverstoneRunoff loaded"),
                    LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Silverstone/M_SilverstoneRunoff.M_SilverstoneRunoff")));
        TestNotNull(TEXT("M_SilverstoneGravel loaded"),
                    LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Silverstone/M_SilverstoneGravel.M_SilverstoneGravel")));
        const TCHAR* PbrTextures[] = {
            TEXT("/Game/Track/PBR/T_PBR_AsphaltRace_Base.T_PBR_AsphaltRace_Base"),
            TEXT("/Game/Track/PBR/T_PBR_AsphaltRunoff_Base.T_PBR_AsphaltRunoff_Base"),
            TEXT("/Game/Track/PBR/T_PBR_GravelSilverstone_Base.T_PBR_GravelSilverstone_Base"),
            TEXT("/Game/Track/PBR/T_PBR_GrassParkland_Base.T_PBR_GrassParkland_Base"),
            TEXT("/Game/Track/PBR/T_PBR_SoilVerge_Base.T_PBR_SoilVerge_Base"),
            TEXT("/Game/Track/PBR/T_PBR_Astroturf_Base.T_PBR_Astroturf_Base"),
            TEXT("/Game/Track/PBR/T_PBR_ConcreteFormwork_Base.T_PBR_ConcreteFormwork_Base"),
            TEXT("/Game/Track/PBR/T_PBR_RubberTread_Normal.T_PBR_RubberTread_Normal"),
            TEXT("/Game/Track/PBR/T_PBR_GalvanizedSteel_Normal.T_PBR_GalvanizedSteel_Normal"),
        };
        for (const TCHAR* Path : PbrTextures)
        {
            TestNotNull(FString::Printf(TEXT("PBR texture loaded: %s"), Path),
                        LoadObject<UTexture2D>(nullptr, Path));
        }
    }

    // ------------------------------------------------------------------ 5. P1 Weathering, FIA Furniture & 3D Hedgerows Verification
    {
        if (CircuitMesh)
        {
            const auto* WeatherSec = CircuitMesh->GetProcMeshSection(2);
            TestTrue(TEXT("P1.1 zero-collision TrackWeathering built in Section 2"),
                     WeatherSec != nullptr && WeatherSec->ProcIndexBuffer.Num() > 300 && !WeatherSec->bEnableCollision);
        }
        TestNotNull(TEXT("M_TrackWeathering loaded"),
                    LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering")));
        TestNotNull(TEXT("M_SilverstoneBigScreen loaded"),
                    LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Infield/M_SilverstoneBigScreen.M_SilverstoneBigScreen")));
        const TCHAR* P1Meshes[] = {
            TEXT("/Game/Track/Furniture/SM_BrakeBoard_150.SM_BrakeBoard_150"),
            TEXT("/Game/Track/Furniture/SM_BrakeBoard_100.SM_BrakeBoard_100"),
            TEXT("/Game/Track/Furniture/SM_BrakeBoard_50.SM_BrakeBoard_50"),
            TEXT("/Game/Track/Furniture/SM_TyreConveyorBelt.SM_TyreConveyorBelt"),
            TEXT("/Game/Track/Furniture/SM_MarshalLEDPanel.SM_MarshalLEDPanel"),
            TEXT("/Game/Track/Furniture/SM_PitWallStand.SM_PitWallStand"),
            TEXT("/Game/Track/Furniture/SM_PitSpeedSign_80.SM_PitSpeedSign_80"),
            TEXT("/Game/Track/Furniture/SM_StartLightPod.SM_StartLightPod"),
            TEXT("/Game/Track/Furniture/SM_ArmcoPostReflector.SM_ArmcoPostReflector"),
            TEXT("/Game/Track/Furniture/SM_DrainageGrate.SM_DrainageGrate"),
            TEXT("/Game/Track/Furniture/SM_HedgerowStrip.SM_HedgerowStrip"),
        };
        for (const TCHAR* Path : P1Meshes)
        {
            TestNotNull(FString::Printf(TEXT("P1 mesh loaded: %s"), Path),
                        LoadObject<UStaticMesh>(nullptr, Path));
        }
        int32 FiaBrakeBoards = 0;
        for (const auto& Prop : Track->GetKnockableProps())
        {
            if (Prop && Prop->GetName().StartsWith(TEXT("KnockableBrake")))
                ++FiaBrakeBoards;
        }
        TestEqual(TEXT("Six complete brake board sets plus two Maggotts boards"), FiaBrakeBoards, 20);
    }

    // ------------------------------------------------------------------ 6. P2 Near-Field Nanite Terrain & FIA Silverstone Elevation/Camber
    {
        // Verify authentic FIA Silverstone ~11-15 m elevation relief and smooth grades.
        double MinZCm = 1e9, MaxZCm = -1e9, MaxGrade = 0.0;
        for (int32 I = 0; I < Samples; ++I)
        {
            const double Z = Course.At(I).Z;
            MinZCm = FMath::Min(MinZCm, Z);
            MaxZCm = FMath::Max(MaxZCm, Z);
            const double G = FMath::Abs(Course.At(I + 1).Z - Course.At(I - 1).Z) / (2.0 * Course.Spacing);
            MaxGrade = FMath::Max(MaxGrade, G);
        }
        const double ReliefM = (MaxZCm - MinZCm) * 0.01;
        AddInfo(FString::Printf(TEXT("P2.2 Silverstone elevation: Z=[%.2f..%.2f] m relief=%.2f m maxGrade=%.2f%%"),
                                MinZCm * 0.01, MaxZCm * 0.01, ReliefM, MaxGrade * 100.0));
        TestTrue(TEXT("P2.2 FIA Silverstone vertical relief in 11-15 m range"), ReliefM >= 11.0 && ReliefM <= 15.0);
        TestTrue(TEXT("P2.2 Silverstone min Z safely above -3.0 m"), MinZCm > -250.0);
        TestTrue(TEXT("P2.2 Silverstone max longitudinal grade <= 2.0%"), MaxGrade <= 0.020);

        // Verify FIA drainage road crown (+1.2 cm centerline vs edge) on Hamilton Straight & inward corner camber at Stowe.
        FHitResult CenterHit, EdgeHit;
        TestTrue(TEXT("Hamilton Straight centerline trace hits"),
                 Track->TraceGround(CenterHit, Course.OffsetSurface(0, 0.0, 50.0), 65.0));
        TestTrue(TEXT("Hamilton Straight edge trace hits"),
                 Track->TraceGround(EdgeHit, Course.OffsetSurface(0, Course.Width(0) - 20.0, 50.0), 65.0));
        TestTrue(FString::Printf(TEXT("P2.2 Road crown proud by ~1.2 cm at centerline (delta=%.2f cm)"),
                                 CenterHit.ImpactPoint.Z - EdgeHit.ImpactPoint.Z),
                 (CenterHit.ImpactPoint.Z - EdgeHit.ImpactPoint.Z) >= 0.8 &&
                 (CenterHit.ImpactPoint.Z - EdgeHit.ImpactPoint.Z) <= 1.6);

        const int32 StoweRow = Course.Sample(493000.0);
        FHitResult StoweInHit, StoweOutHit;
        const double StoweW = Course.Width(StoweRow);
        TestTrue(TEXT("Stowe inner edge trace hits"),
                 Track->TraceGround(StoweInHit, Course.OffsetSurface(StoweRow, +(StoweW - 30.0), 50.0), 65.0));
        TestTrue(TEXT("Stowe outer edge trace hits"),
                 Track->TraceGround(StoweOutHit, Course.OffsetSurface(StoweRow, -(StoweW - 30.0), 50.0), 65.0));
        const double StoweBankCm = StoweOutHit.ImpactPoint.Z - StoweInHit.ImpactPoint.Z;
        TestTrue(FString::Printf(TEXT("P2.2 Stowe right-hander banked inward (outer-inner=%.2f cm in [4..10])"), StoweBankCm),
                 StoweBankCm >= 4.0 && StoweBankCm <= 10.0);

        // Verify P2.1 offline-cooked 2.4 m Near-Field Nanite Terrain tiles loaded cleanly on LandscapeMesh.
        TArray<UStaticMeshComponent*> AllSMCs;
        Track->GetComponents(AllSMCs);
        int32 NearTerrainTiles = 0;
        for (const UStaticMeshComponent* SMC : AllSMCs)
        {
            if (!SMC || !SMC->GetName().StartsWith(TEXT("SM_NearTerrain_"))) continue;
            const UStaticMesh* SM = SMC->GetStaticMesh();
            if (TestNotNull(FString::Printf(TEXT("%s StaticMesh"), *SMC->GetName()), SM))
            {
                TestTrue(FString::Printf(TEXT("%s Nanite enabled"), *SMC->GetName()), SM->GetNaniteSettings().bEnabled);
                TestEqual(FString::Printf(TEXT("%s visual-only NoCollision"), *SMC->GetName()),
                          SMC->GetCollisionEnabled(), ECollisionEnabled::NoCollision);
                TestFalse(FString::Printf(TEXT("%s skips VSM shadow casting"), *SMC->GetName()), SMC->CastShadow);
                ++NearTerrainTiles;
            }
        }
        AddInfo(FString::Printf(TEXT("P2.1 NearTerrain Nanite tiles loaded=%d"), NearTerrainTiles));
        TestTrue(TEXT("P2.1 NearTerrain Nanite tiles loaded (>= 10)"), NearTerrainTiles >= 10);
    }

    return !HasAnyErrors();
}
#endif
