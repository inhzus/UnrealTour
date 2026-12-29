#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "TourAero.h"
#include "TourCollisionModel.h"
#include "TourContact.h"
#include "TourContactGeometry.h"
#include "TourContactSim.h"
#include "TourSteering.h"
#include "../TourVehicleRegistry.h"
#include "../../AI/TourAIRacecraftTypes.h"
#include "../../AI/TourAISpatialField.h"
#include "../../Track/SuzukaCircuitBuilder.h"
#include "../../Track/TourGroundSurfaceGrid.h"
#include "../../Track/TourTrackRegistry.h"
#include "../../TourRaceSession.h"

#if WITH_DEV_AUTOMATION_TESTS

// Bot Item 309 (physics-2): Deterministic unit test suite proving all 7 Wave A-2 P0/P1 fixes:
//   P0-1  FTriangleField::QueryRectangle pre-filtering & >300-triangle stress test (0 dropped)
//   P1-4  Suzuka elevated overpass bridge shoulder & paved non-kerb shoulders != Grass
//   P1-5  Asymmetric FrontOverhangM / RearOverhangM in multi-car AI racecraft gap math
//   P1-8  3D 18% slope & 10-deg banking World-Z projection isolation in TourContact.h
//   P1-10 Flush 16-vertex chamfered hull rear overhangs & 5-GT3 hull-vs-shell bounding check
//   P1-11 Curved tyre-barrier WallOutNormal slerp tracking & vertical top-cap separation guard
//   P1-12 Per-vehicle CarSpec.SteeringRatio wired into 960 Hz DirectInput8 FFB rim torque
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPhysicsWaveA2Test, "UnrealTour.Physics.WaveA2AuditFixes",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPhysicsWaveA2Test::RunTest(const FString&)
{
    // =========================================================================
    // 1. [P0-1] FTriangleField::QueryRectangle Pre-Filter & >300-Tri Stress Test
    // =========================================================================
    {
        using namespace TourContactGeometry;

        // 1a. Pre-filter test: 400 steep / upper-deck / XY-disjoint triangles inside the same
        //     5 m x 5 m cell BEFORE 2 valid road triangles must never drop the road triangles.
        FTriangleField PreFilterField;
        constexpr int32 DistractorCount = 400;      // count, exceeds old 256-slot table
        constexpr double UpperDeckZCm = 700.0;      // cm, simulated Suzuka overpass deck Z
        constexpr double LowerDeckMaxZCm = 200.0;   // cm, Z-ceiling excluding upper deck
        constexpr double RoadZCm = 12.0;            // cm, valid drivable lower-deck road height

        for (int32 K = 0; K < DistractorCount; ++K)
        {
            if (K % 3 == 0)
            {
                // Upper-deck horizontal triangle overlapping footprint XY but above MaxSurfaceZCm
                PreFilterField.AddTriangleCm(
                    FVector(100.0, 100.0, UpperDeckZCm),
                    FVector(200.0, 100.0, UpperDeckZCm),
                    FVector(150.0, 200.0, UpperDeckZCm));
            }
            else if (K % 3 == 1)
            {
                // Steep vertical parapet triangle (N.Z < 0.5) inside the same cell
                PreFilterField.AddTriangleCm(
                    FVector(140.0, 140.0, 0.0),
                    FVector(160.0, 140.0, 0.0),
                    FVector(150.0, 142.0, 150.0));
            }
            else
            {
                // Horizontal triangle in the same 5 m cell [0..500 cm] but XY-disjoint from footprint
                const double Off = 320.0 + double(K % 50);
                PreFilterField.AddTriangleCm(
                    FVector(Off, Off, 0.0),
                    FVector(Off + 10.0, Off, 0.0),
                    FVector(Off, Off + 10.0, 0.0));
            }
        }
        // Append the 2 valid road triangles AFTER all 400 distractors (indices 400 and 401).
        PreFilterField.AddTriangleCm(
            FVector(100.0, 100.0, RoadZCm),
            FVector(200.0, 100.0, RoadZCm),
            FVector(200.0, 200.0, RoadZCm));
        PreFilterField.AddTriangleCm(
            FVector(100.0, 100.0, RoadZCm),
            FVector(200.0, 200.0, RoadZCm),
            FVector(100.0, 200.0, RoadZCm));
        PreFilterField.BuildCells();

        FTriangleField::FRectResult PreRes;
        PreFilterField.QueryRectangle(
            FVector(1.50, 1.50, 0.0), FVector::ForwardVector, FVector::RightVector,
            0.14, 0.14, -1.0, false, PreRes, LowerDeckMaxZCm);

        TestTrue(TEXT("P0-1a: 400 steep/upper-deck/disjoint distractors pre-filtered; 2 road tris hit with 100% coverage"),
            PreRes.bAny && PreRes.Count == 2 &&
            FMath::IsNearlyEqual(PreRes.CoveredArea, 1.0, 1e-4) &&
            FMath::IsNearlyEqual(PreRes.MaxHeightM, RoadZCm * 0.01, 1e-4));

        // 1b. >300 overlapping-triangle stress test (320 unique non-steep triangles tiling a
        //     single tire footprint + 1 elevated marker triangle at index 320 -> 321 total,
        //     straddling the 500 cm spatial-cell boundary to also stress cross-cell deduplication).
        FTriangleField DenseField;
        constexpr int32 GridCols = 16;              // count
        constexpr int32 GridRows = 10;              // count (16 * 10 * 2 = 320 unique triangles > 256!)
        constexpr double PatchMinXCm = 484.0;       // cm, straddles 500 cm cell boundary
        constexpr double PatchMinYCm = 486.0;       // cm, straddles 500 cm cell boundary
        constexpr double PatchSpanXCm = 32.0;       // cm (0.32 m)
        constexpr double PatchSpanYCm = 28.0;       // cm (0.28 m)
        constexpr double BaseTileZCm = 5.0;         // cm
        constexpr double MarkerTileZCm = 9.0;       // cm, placed AFTER index 320 to prove 0 dropped

        const double CellDx = PatchSpanXCm / double(GridCols);
        const double CellDy = PatchSpanYCm / double(GridRows);
        for (int32 R = 0; R < GridRows; ++R)
        {
            for (int32 C = 0; C < GridCols; ++C)
            {
                const double X0 = PatchMinXCm + double(C) * CellDx;
                const double X1 = X0 + CellDx;
                const double Y0 = PatchMinYCm + double(R) * CellDy;
                const double Y1 = Y0 + CellDy;
                DenseField.AddTriangleCm(FVector(X0, Y0, BaseTileZCm), FVector(X1, Y0, BaseTileZCm), FVector(X1, Y1, BaseTileZCm));
                DenseField.AddTriangleCm(FVector(X0, Y0, BaseTileZCm), FVector(X1, Y1, BaseTileZCm), FVector(X0, Y1, BaseTileZCm));
            }
        }
        // Index 320 (> 256!): small raised marker triangle overlapping center of footprint.
        DenseField.AddTriangleCm(
            FVector(499.0, 499.0, MarkerTileZCm),
            FVector(501.0, 499.0, MarkerTileZCm),
            FVector(500.0, 501.0, MarkerTileZCm));
        DenseField.BuildCells();

        FTriangleField::FRectResult DenseRes;
        DenseField.QueryRectangle(
            FVector(5.00, 5.00, 0.0), FVector::ForwardVector, FVector::RightVector,
            0.16, 0.14, -1.0, false, DenseRes);

        TestTrue(FString::Printf(TEXT("P0-1b: 321 unique cross-cell triangles processed with 0 drops (inspected=%d, maxH=%.4f m, cov=%.3f)"),
            DenseRes.TrianglesTested, DenseRes.MaxHeightM, DenseRes.CoveredArea),
            DenseRes.bAny && DenseRes.TrianglesTested >= 321 &&
            FMath::IsNearlyEqual(DenseRes.MaxHeightM, MarkerTileZCm * 0.01, 1e-4) &&
            DenseRes.CoveredArea >= 0.99);
    }

    // =========================================================================
    // 2. [P1-4] Suzuka Elevated Overpass Shoulder & Paved Non-Kerb Shoulders != Grass
    // =========================================================================
    {
        using namespace TourCircuit;

        const TSharedRef<const FTourCircuitSurvey> SuzukaSurvey =
            TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SuzukaGP);
        FSuzukaBuildGeometry SuzukaGeo;
        FSuzukaGroundMask SuzukaMask;
        FSuzukaTerrainEvaluator SuzukaTerrain;
        BuildSuzukaGeometry(*SuzukaSurvey, SuzukaGeo, &SuzukaMask, &SuzukaTerrain, false);

        const TSharedRef<FGroundSurfaceGrid> SuzukaGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            SuzukaMask.MinX, SuzukaMask.MinY, FSuzukaGroundMask::CellCm,
            SuzukaMask.NX, SuzukaMask.NY, SuzukaMask.Flags,
            FSuzukaGroundMask::FlagPaved, FSuzukaGroundMask::FlagGravel);

        // 2a. Synthesize an all-Grass 2D SurfaceGrid (worst-case lower-deck grass directly under
        //     the elevated overpass bridge!) and prove bridge-deck shoulders STILL classify as
        //     PavedRunoff (never Grass) across the entire overpass span.
        TArray<uint8> AllGrassFlags;
        constexpr int32 SyntheticN = 16;
        AllGrassFlags.Init(0u, SyntheticN * SyntheticN);
        const TSharedRef<FGroundSurfaceGrid> AllGrassGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            -1000000.0, -1000000.0, 200000.0, SyntheticN, SyntheticN, AllGrassFlags, 1u, 2u);

        const double MidBridgeStationCm = 0.5 * (SuzukaSurvey->Crossover.OverpassStartM + SuzukaSurvey->Crossover.OverpassEndM) * 100.0;
        const int32 BridgeRow = SuzukaSurvey->SampleIndex(MidBridgeStationCm);
        const double BridgeHalfW = SuzukaSurvey->Width(BridgeRow);
        const FVector BridgeRightShoulder = SuzukaRoadOffsetSurface(*SuzukaSurvey, BridgeRow, BridgeHalfW + 85.0);
        const FVector BridgeLeftShoulder = SuzukaRoadOffsetSurface(*SuzukaSurvey, BridgeRow, -(BridgeHalfW + 85.0));

        const int32 BridgeRightAllGrass = TourContactSim::ClassifyTrackSurface(
            *SuzukaSurvey, &AllGrassGrid.Get(), BridgeRightShoulder.X, BridgeRightShoulder.Y,
            MidBridgeStationCm, BridgeHalfW + 85.0, BridgeHalfW, 85.0);
        const int32 BridgeLeftSuzuka = TourContactSim::ClassifyTrackSurface(
            *SuzukaSurvey, &SuzukaGrid.Get(), BridgeLeftShoulder.X, BridgeLeftShoulder.Y,
            MidBridgeStationCm, -(BridgeHalfW + 85.0), BridgeHalfW, 85.0);
        const int32 BridgeCenterAsphalt = TourContactSim::ClassifyTrackSurface(
            *SuzukaSurvey, &SuzukaGrid.Get(), BridgeRightShoulder.X, BridgeRightShoulder.Y,
            MidBridgeStationCm, 0.0, BridgeHalfW, -BridgeHalfW);

        TestEqual(TEXT("P1-4a: Suzuka overpass right shoulder classifies as PavedRunoff even over all-Grass 2D grid"),
            BridgeRightAllGrass, int32(TourTire::ESurface::PavedRunoff));
        TestEqual(TEXT("P1-4a: Suzuka overpass left shoulder classifies as PavedRunoff on real SuzukaGrid"),
            BridgeLeftSuzuka, int32(TourTire::ESurface::PavedRunoff));
        TestEqual(TEXT("P1-4a: Suzuka overpass carriageway stays DryAsphalt"),
            BridgeCenterAsphalt, int32(TourTire::ESurface::DryAsphalt));

        // 2b. Non-overpass, non-kerb straightaway paved shoulder on Suzuka S/F straight (station 0 m):
        //     real SuzukaGrid must classify paved shoulder strip outside Edge as PavedRunoff (not Grass).
        const int32 SfRow = SuzukaSurvey->SampleIndex(0.0);
        const double SfHalfW = SuzukaSurvey->Width(SfRow);
        const FVector SfShoulderPt = SuzukaRoadOffsetSurface(*SuzukaSurvey, SfRow, SfHalfW + 90.0);
        const int32 SfShoulderSurf = TourContactSim::ClassifyTrackSurface(
            *SuzukaSurvey, &SuzukaGrid.Get(), SfShoulderPt.X, SfShoulderPt.Y,
            0.0, SfHalfW + 90.0, SfHalfW, 90.0);
        TestEqual(TEXT("P1-4b: Suzuka S/F non-kerb paved shoulder classifies as PavedRunoff (never Grass)"),
            SfShoulderSurf, int32(TourTire::ESurface::PavedRunoff));

        // 2c. FGroundSurfaceGrid FlagPavedShoulder bit maps to CodePavedRunoff while FlagGravel takes precedence.
        constexpr uint8 BitPaved = 1u << 0;
        constexpr uint8 BitGravel = 1u << 1;
        constexpr uint8 BitShoulder = 1u << 4;
        TArray<uint8> FlagTest;
        FlagTest.Init(0u, 16);
        FlagTest[1] = BitShoulder;
        FlagTest[2] = uint8(BitShoulder | BitGravel);
        const TSharedRef<FGroundSurfaceGrid> ShoulderGrid = FGroundSurfaceGrid::BuildFromRawFlags(
            0.0, 0.0, 100.0, 4, 4, FlagTest, BitPaved, BitGravel, BitShoulder);
        uint8 Code0 = 255u, Code1 = 255u, Code2 = 255u;
        ShoulderGrid->SampleCodeCm(50.0, 50.0, Code0);
        ShoulderGrid->SampleCodeCm(150.0, 50.0, Code1);
        ShoulderGrid->SampleCodeCm(250.0, 50.0, Code2);
        TestTrue(TEXT("P1-4c: FGroundSurfaceGrid maps FlagPavedShoulder -> CodePavedRunoff and keeps FlagGravel priority"),
            Code0 == FGroundSurfaceGrid::CodeGrass &&
            Code1 == FGroundSurfaceGrid::CodePavedRunoff &&
            Code2 == FGroundSurfaceGrid::CodeGravel);
    }

    // =========================================================================
    // 3. [P1-5] Asymmetric FrontOverhangM & RearOverhangM in Multi-Car AI Racecraft
    // =========================================================================
    {
        using namespace TourVehicleRegistry;
        using namespace TourAI;

        const FVehicleEntry& MacSpec = GetVehicleSpec(ETourVehicleId::McLaren720SGt3);
        const FVehicleEntry& BmwSpec = GetVehicleSpec(ETourVehicleId::BmwM4Gt3);

        constexpr double StationGapCenterM = 10.0; // m, center-to-center CG separation
        constexpr double TrackLenM = 5800.0;       // m

        auto MakeKinFromSpec = [](int32 Idx, double StationM, const FVehicleEntry& Spec) -> FCarKinematicInput
        {
            FCarKinematicInput K;
            K.CarIndex = Idx;
            K.StationM = StationM;
            K.LateralM = 0.0;
            K.SpeedMps = 55.0;
            K.HalfWidthM = Spec.ChamferedHullSpec.MidHalfWidthCm * 0.01;
            K.FrontOverhangM = Spec.ChamferedHullSpec.FrontNoseXCm * 0.01;
            K.RearOverhangM = -Spec.ChamferedHullSpec.RearTailXCm * 0.01;
            K.HalfLengthM = 0.5 * (K.FrontOverhangM + K.RearOverhangM);
            return K;
        };

        FTrackPreviewView Preview;
        Preview.TrackLengthM = TrackLenM;
        Preview.FallbackHalfWidthM = 7.0;
        Preview.FallbackSpeedMps = 55.0;

        // 3a. Mid-engine McLaren 720S (long nose 2.6917 m) chasing front-engine BMW M4 (long tail 2.6693 m):
        //     Exact bumper clearance = 10.0 - (2.6917 + 2.6693) = 4.6390 m.
        const FCarKinematicInput MacBehind = MakeKinFromSpec(0, 100.0, MacSpec);
        const FCarKinematicInput BmwAhead = MakeKinFromSpec(1, 100.0 + StationGapCenterM, BmwSpec);
        const FCarKinematicInput PairA[2] = { MacBehind, BmwAhead };
        FSpatialField FieldA;
        FTourAISpatialField::BuildSpatialField(MacBehind, PairA, 2, Preview, FieldA);

        const double ExpectedGapMacBehindBmw = StationGapCenterM
            - (TourCollisionModel::McLaren720SHullFrontNoseXCm * 0.01)
            - (-TourCollisionModel::BmwM4HullRearTailXCm * 0.01);
        TestTrue(FString::Printf(TEXT("P1-5a: 720S behind M4 exact asymmetric bumper gap=%.4f m (expected %.4f m)"),
            FieldA.NumNeighbors > 0 ? FieldA.Neighbors[0].InitialBumperGapM : -1.0, ExpectedGapMacBehindBmw),
            FieldA.NumNeighbors == 1 &&
            FMath::IsNearlyEqual(FieldA.Neighbors[0].InitialBumperGapM, ExpectedGapMacBehindBmw, 1e-4));

        // 3b. Reversed order: BMW M4 (nose 2.3703 m) chasing McLaren 720S (short tail 2.0214 m):
        //     Exact bumper clearance = 10.0 - (2.3703 + 2.0214) = 5.6083 m (0.9693 m larger than reverse!).
        const FCarKinematicInput BmwBehind = MakeKinFromSpec(1, 100.0, BmwSpec);
        const FCarKinematicInput MacAhead = MakeKinFromSpec(0, 100.0 + StationGapCenterM, MacSpec);
        const FCarKinematicInput PairB[2] = { BmwBehind, MacAhead };
        FSpatialField FieldB;
        FTourAISpatialField::BuildSpatialField(BmwBehind, PairB, 2, Preview, FieldB);

        const double ExpectedGapBmwBehindMac = StationGapCenterM
            - (TourCollisionModel::BmwM4HullFrontNoseXCm * 0.01)
            - (-TourCollisionModel::McLaren720SHullRearTailXCm * 0.01);
        TestTrue(FString::Printf(TEXT("P1-5b: M4 behind 720S exact asymmetric bumper gap=%.4f m (expected %.4f m)"),
            FieldB.NumNeighbors > 0 ? FieldB.Neighbors[0].InitialBumperGapM : -1.0, ExpectedGapBmwBehindMac),
            FieldB.NumNeighbors == 1 &&
            FMath::IsNearlyEqual(FieldB.Neighbors[0].InitialBumperGapM, ExpectedGapBmwBehindMac, 1e-4) &&
            (FieldB.Neighbors[0].InitialBumperGapM - FieldA.Neighbors[0].InitialBumperGapM) > 0.90);

        // 3c. Backwards compatibility: unset FrontOverhangM/RearOverhangM (0.0) falls back to HalfLengthM.
        TourRace::FCarTrackState LegacyState;
        LegacyState.HalfLengthM = 2.25;
        TestTrue(TEXT("P1-5c: Backwards-compatible fallback to HalfLengthM when overhangs are 0"),
            FMath::IsNearlyEqual(LegacyState.EffectiveFrontOverhangM(), 2.25, 1e-9) &&
            FMath::IsNearlyEqual(LegacyState.EffectiveRearOverhangM(), 2.25, 1e-9));
    }

    // =========================================================================
    // 4. [P1-8] 3D 18% Slope & 10-deg Banking World-Z Projection Isolation
    // =========================================================================
    {
        using namespace TourVehicleRegistry;
        const FVehicleEntry& HurSpec = GetVehicleSpec(ETourVehicleId::HuracanGt3);
        const TourUltra::FVehicleProfile HurProf = MakeProfile(HurSpec);

        // 4a. 18% uphill slope (Spa Eau Rouge-Raidillon: theta = atan(0.18) = 10.204 deg).
        //     Pitch car cleanly onto the road plane (R = pitch nose up by theta) with pure
        //     pitch + roll angular velocities (W_road_normal == 0) and 3D speed 60 m/s uphill.
        constexpr double Grade18Pct = 0.18; // dimensionless (18% uphill slope)
        const double PitchRad = FMath::Atan(Grade18Pct);
        const FVector SlopeNormal(-FMath::Sin(PitchRad), 0.0, FMath::Cos(PitchRad));
        const FVector SlopeForward(FMath::Cos(PitchRad), 0.0, FMath::Sin(PitchRad));
        const FVector SlopeRight(0.0, 1.0, 0.0);
        const FQuat SlopeRot = FRotationMatrix::MakeFromXZ(SlopeForward, SlopeNormal).ToQuat();

        constexpr double AirSpeed3DMps = 60.0;       // m/s
        constexpr double PurePitchRateRadS = 0.40;   // rad/s about Right (0 road-normal yaw)
        constexpr double PureRollRateRadS = 0.35;    // rad/s about Forward (0 road-normal yaw)
        constexpr double SubDt = 1.0 / 960.0;        // s

        TourContact::FBody SlopeBody;
        SlopeBody.X = SlopeNormal * 0.50;
        SlopeBody.V = SlopeForward * AirSpeed3DMps + SlopeRight * 2.0; // slight sideslip -> nonzero AeroYawMomentNm
        SlopeBody.W = SlopeRight * PurePitchRateRadS + SlopeForward * PureRollRateRadS;
        SlopeBody.R = SlopeRot;
        SlopeBody.MassKg = HurProf.MassKg;
        SlopeBody.Moment = FVector(450.0, 1800.0, 2100.0);
        SlopeBody.Gravity = -9.81;

        TourUltra::FVehicleState VS;
        VS.ApplyProfile(HurProf);
        VS.bUnsprungDynamics = false;
        VS.bRoadRoughnessActive = false;
        TourUltra::FBattery Bat;
        TourContact::FControls Ctrl;
        Ctrl.Grip = 1.0;

        auto QuerySlopeFootprint = [&](const FVector& CenterM, const FVector& LongA, const FVector& LatA,
            double HL, double HW, TourContactGeometry::FFootprint& Out)
        {
            Out.Reset();
            Out.Center = CenterM;
            Out.LongAxis = LongA;
            Out.LatAxis = LatA;
            Out.HalfLengthM = HL;
            Out.HalfWidthM = HW;
            const double GroundZ = (CenterM.X * Grade18Pct);
            Out.CenterHeightM = GroundZ;
            Out.CenterBeyond = -1.0;
            Out.MinHeightM = GroundZ;
            Out.MaxHeightM = GroundZ;
            Out.CenterSurfaceKind = int32(TourTire::ESurface::DryAsphalt);
            Out.bOverlapHit = true;
            Out.bFieldCoverage = true;
            TourContactGeometry::FFootprintSample S;
            S.Ground = FVector(CenterM.X, CenterM.Y, GroundZ);
            S.HeightM = GroundZ;
            S.Weight = 1.0;
            S.SurfaceKind = int32(TourTire::ESurface::DryAsphalt);
            S.Beyond = -1.0;
            S.Normal = SlopeNormal;
            Out.AddSample(S);
        };

        TourContact::FResult SlopeRes;
        double Sub0AssistYawRateRad = 999.0;
        double Sub0AssistRollRad = 999.0;
        // Run 2 substeps so AssistYawAccelRadS2 exercises the initialized finite-difference path,
        // while capturing substep 0 (before lateral tire slip integrates a real physical yaw step).
        TourContact::SolveClassifiedFootprint(
            SlopeBody, Ctrl, Bat, SubDt * 2.0, 2,
            [&](const FVector& P, double& Beyond) { Beyond = -1.0; return P.X * Grade18Pct; },
            [&](int32 SubIdx, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&)
            {
                if (SubIdx == 0)
                {
                    Sub0AssistYawRateRad = VS.AssistYawRateRad;
                    Sub0AssistRollRad = VS.AssistRollRad;
                }
            },
            SlopeRes, &VS,
            [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); },
            QuerySlopeFootprint);

        // Verify road-relative AssistRollRad and AssistYawRateRad / AssistYawAccelRadS2 isolation:
        // Note State.W.Z == PureRollRateRadS * sin(10.2 deg) = +0.062 rad/s (old World-Z bug!),
        // whereas State.W | RoadUp == 0.0 rad/s!
        const double OldWorldWZ = SlopeBody.W.Z;
        TestTrue(FString::Printf(TEXT("P1-8a: 18%% slope isolates sub0 AssistYawRateRad=%.5f (vs contaminated W.Z=%.5f) & AssistRollRad=%.5f"),
            Sub0AssistYawRateRad, OldWorldWZ, Sub0AssistRollRad),
            FMath::Abs(OldWorldWZ) > 0.05 &&
            FMath::Abs(Sub0AssistYawRateRad) < 1e-4 &&
            FMath::Abs(Sub0AssistRollRad) < 1e-4 &&
            FMath::Abs(VS.AssistRollRad) < 0.005);

        // Verify 3D aerodynamic drag aligns with -State.V.GetSafeNormal() (nonzero vertical drag component on 18% climb!)
        // and uses 3D airspeed |V| > |V_xy|, and TorqueAero has zero spurious roll projection along SlopeForward
        // (old FVector(0,0,AeroYawMomentNm) injected sin(10.2 deg) * AeroYawMomentNm along SlopeForward!).
        const FVector ExpectedDragDir = -SlopeBody.V.GetSafeNormal();
        const FVector ActualDragDir = SlopeRes.Ledger.AeroDrag.GetSafeNormal();
        const double DragDirDot = ActualDragDir | ExpectedDragDir;
        const double ExpectedDrag3DN = TourAero::Evaluate(
            TourAero::LevelState(SlopeBody.V.Size(), TourAero::FAeroMap::ForVehicle(HurProf)),
            TourAero::FAeroMap::ForVehicle(HurProf)).DragN;
        const double OldDrag2DN = TourAero::Evaluate(
            TourAero::LevelState(SlopeBody.V.Size2D(), TourAero::FAeroMap::ForVehicle(HurProf)),
            TourAero::FAeroMap::ForVehicle(HurProf)).DragN;
        const double SpuriousAeroRollNm = FMath::Abs(SlopeRes.Ledger.TorqueAero | SlopeForward);
        const double OldSpuriousAeroRollNm = FMath::Abs(SlopeRes.Power.AeroYawMomentNm * FMath::Sin(PitchRad));
        TestTrue(FString::Printf(TEXT("P1-8b: 3D aero drag matches -V/|V| (dot=%.6f, dragZ=%.1f N, DragN=%.1f > 2D %.1f N, aeroRoll=%.2f Nm vs old %.2f Nm)"),
            DragDirDot, SlopeRes.Ledger.AeroDrag.Z, SlopeRes.Ledger.DragN, OldDrag2DN, SpuriousAeroRollNm, OldSpuriousAeroRollNm),
            DragDirDot > 0.999 &&
            SlopeRes.Ledger.AeroDrag.Z < -150.0 &&
            SlopeRes.Ledger.DragN > OldDrag2DN + 30.0 &&
            FMath::Abs(SlopeRes.Ledger.DragN - ExpectedDrag3DN) < 250.0 &&
            FMath::Abs(SlopeRes.Power.AeroYawMomentNm) > 10.0 &&
            SpuriousAeroRollNm < OldSpuriousAeroRollNm * 0.25);

        // 4b. 10-degree banked corner: car flat on banking (Up == RoadUp) MUST report ~0.0 AssistRollRad
        //     (whereas old World-Z Atan2(-Right.Z, Up.Z) falsely reported ~10 deg = 0.1745 rad!).
        const double BankRad = FMath::DegreesToRadians(10.0);
        const FVector BankNormal(0.0, FMath::Sin(BankRad), FMath::Cos(BankRad));
        const FVector BankForward(1.0, 0.0, 0.0);
        const FQuat BankRot = FRotationMatrix::MakeFromXZ(BankForward, BankNormal).ToQuat();
        const double BankSlopeY = -FMath::Tan(BankRad);

        TourContact::FBody BankBody;
        BankBody.X = BankNormal * 0.50;
        BankBody.V = FVector(45.0, 0.0, 0.0);
        BankBody.W = FVector::ZeroVector;
        BankBody.R = BankRot;
        BankBody.MassKg = HurProf.MassKg;
        BankBody.Moment = FVector(450.0, 1800.0, 2100.0);
        BankBody.Gravity = -9.81;

        TourUltra::FVehicleState BankVS;
        BankVS.ApplyProfile(HurProf);
        BankVS.bUnsprungDynamics = false;
        BankVS.bRoadRoughnessActive = false;
        TourContact::FResult BankRes;
        TourContact::SolveClassifiedFootprint(
            BankBody, Ctrl, Bat, SubDt, 1,
            [&](const FVector& P, double& Beyond) { Beyond = -1.0; return P.Y * BankSlopeY; },
            [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
            BankRes, &BankVS,
            [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); },
            [&](const FVector& CenterM, const FVector& LongA, const FVector& LatA,
                double HL, double HW, TourContactGeometry::FFootprint& Out)
            {
                Out.Reset();
                Out.Center = CenterM; Out.LongAxis = LongA; Out.LatAxis = LatA;
                Out.HalfLengthM = HL; Out.HalfWidthM = HW;
                const double Gz = CenterM.Y * BankSlopeY;
                Out.CenterHeightM = Gz; Out.CenterBeyond = -1.0;
                Out.MinHeightM = Gz; Out.MaxHeightM = Gz;
                Out.CenterSurfaceKind = int32(TourTire::ESurface::DryAsphalt);
                Out.bOverlapHit = true; Out.bFieldCoverage = true;
                TourContactGeometry::FFootprintSample S;
                S.Ground = FVector(CenterM.X, CenterM.Y, Gz); S.HeightM = Gz; S.Weight = 1.0;
                S.SurfaceKind = int32(TourTire::ESurface::DryAsphalt); S.Beyond = -1.0;
                S.Normal = BankNormal;
                Out.AddSample(S);
            });

        const double OldWorldBankRollRad = FMath::Atan2(-BankRot.GetRightVector().Z, FMath::Max(0.1, BankRot.GetUpVector().Z));
        TestTrue(FString::Printf(TEXT("P1-8c: 10-deg banking isolates AssistRollRad=%.5f rad (vs old World-Z %.5f rad)"),
            BankVS.AssistRollRad, OldWorldBankRollRad),
            FMath::Abs(OldWorldBankRollRad) > 0.15 &&
            FMath::Abs(BankVS.AssistRollRad) < 0.005);
    }

    // =========================================================================
    // 5. [P1-10] Flush 16-Vertex Chamfered Hull Rear Overhangs & 5-GT3 Shell Check
    // =========================================================================
    {
        using namespace TourCollisionModel;
        using namespace TourVehicleRegistry;

        TestEqual(TEXT("P1-10: BMW M4 RearTailXCm flush to -266.93 cm"), BmwM4HullRearTailXCm, -266.93, 1e-6);
        TestEqual(TEXT("P1-10: BMW M4 MidHalfWidthCm flush to 103.91 cm"), BmwM4HullMidHalfWidthCm, 103.91, 1e-6);
        TestEqual(TEXT("P1-10: McLaren 720S RearTailXCm flush to -202.14 cm"), McLaren720SHullRearTailXCm, -202.14, 1e-6);

        struct FShellBoundsRef
        {
            ETourVehicleId Id;
            const TCHAR* Name;
            double ShellMinXCm;
            double ShellMaxXCm;
            double ShellMaxYCm;
            double RearTolCm;
        };
        const FShellBoundsRef Refs[5] = {
            { ETourVehicleId::HuracanGt3,        TEXT("Huracan"), -198.82, +269.16, 102.50, 2.0 },
            { ETourVehicleId::Porsche992Gt3R,    TEXT("992"),     -214.99, +261.79, 102.46, 10.5 },
            { ETourVehicleId::MercedesAmgGt3Evo, TEXT("AMG"),     -237.37, +225.71, 102.42, 0.5 },
            { ETourVehicleId::BmwM4Gt3,          TEXT("BMW M4"),  -266.93, +237.03, 104.12, 0.5 },
            { ETourVehicleId::McLaren720SGt3,    TEXT("720S"),    -202.14, +269.17, 104.77, 0.5 },
        };
        for (const FShellBoundsRef& R : Refs)
        {
            const TArray<FVector> Verts = BuildChamferedHullVertices(GetVehicleSpec(R.Id).ChamferedHullSpec);
            double MinX = 1e9, MaxX = -1e9, MaxAbsY = 0.0;
            for (const FVector& V : Verts)
            {
                MinX = FMath::Min(MinX, V.X);
                MaxX = FMath::Max(MaxX, V.X);
                MaxAbsY = FMath::Max(MaxAbsY, FMath::Abs(V.Y));
            }
            TestTrue(FString::Printf(TEXT("P1-10: %s 16-vert hull [%.2f, %.2f] W=%.2f within shell bounds"),
                R.Name, MinX, MaxX, MaxAbsY),
                Verts.Num() == ChamferedHullVertexCount &&
                FMath::Abs(MinX - R.ShellMinXCm) <= R.RearTolCm &&
                FMath::Abs(MaxX - R.ShellMaxXCm) <= 1.5 &&
                FMath::Abs(MaxAbsY - R.ShellMaxYCm) <= 0.5);
        }
    }

    // =========================================================================
    // 6. [P1-11] Curved Tyre-Barrier WallOutNormal Slerp & Vertical Contact Guard
    // =========================================================================
    {
        using namespace TourCollisionModel;

        // 6a. Curved barrier arc: rotate outward normal smoothly from 0 deg to 60 deg over 0.30 s.
        FVector TrackedN(1.0, 0.0, 0.0);
        constexpr int32 ArcSteps = 36;              // steps at 120 Hz (0.30 s total)
        constexpr double ArcStepDt = 1.0 / 120.0;   // s
        constexpr double FinalArcDeg = 60.0;        // deg
        for (int32 K = 1; K <= ArcSteps; ++K)
        {
            const double AngleRad = FMath::DegreesToRadians(FinalArcDeg * double(K) / double(ArcSteps));
            const FVector LocalWallN(FMath::Cos(AngleRad), FMath::Sin(AngleRad), 0.0);
            const bool bUpdated = UpdateTyreCrushWallOutNormal(TrackedN, LocalWallN, ArcStepDt);
            TestTrue(TEXT("P1-11a: Front-facing curved barrier normal slerp updates each step"), bUpdated);
        }
        const FVector EndWallN(FMath::Cos(FMath::DegreesToRadians(FinalArcDeg)),
            FMath::Sin(FMath::DegreesToRadians(FinalArcDeg)), 0.0);
        const double TrackingAngleErrDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(TrackedN | EndWallN, -1.0, 1.0)));
        TestTrue(FString::Printf(TEXT("P1-11a: Curved 60-deg tyre arc tracked smoothly (err=%.2f deg < 10 deg, unit len=%.6f)"),
            TrackingAngleErrDeg, TrackedN.Size()),
            TrackingAngleErrDeg < 10.0 && FMath::IsNearlyEqual(TrackedN.Size(), 1.0, 1e-6));

        // 6b. Opposite back-face normal (dot < -0.30, also <= 0.35) MUST be rejected and never flip TrackedN!
        const FVector SavedN = TrackedN;
        const FVector BackFaceN = -TrackedN;
        const bool bBackUpdated = UpdateTyreCrushWallOutNormal(TrackedN, BackFaceN, ArcStepDt);
        TestTrue(TEXT("P1-11b: Back-face normal rejected; WallOutNormal unchanged"),
            !bBackUpdated && TrackedN.Equals(SavedN, 1e-9));

        // 6c. Vertical contact guard strictly blocks top-cap contacts (|N.Z| >= HorizontalContactMaxAbsNz = 0.55).
        TestTrue(TEXT("P1-11c: Horizontal wall contacts permitted; vertical top-cap contacts blocked"),
            ShouldApplyTyreCrushTargetSeparation(FVector(1.0, 0.0, 0.0)) &&
            ShouldApplyTyreCrushTargetSeparation(FVector(0.85, 0.0, 0.52)) &&
            !ShouldApplyTyreCrushTargetSeparation(FVector(0.0, 0.0, 1.0)) &&
            !ShouldApplyTyreCrushTargetSeparation(FVector(0.80, 0.0, 0.60)) &&
            !ShouldApplyTyreCrushTargetSeparation(FVector(0.0, 0.0, -0.75)));
    }

    // =========================================================================
    // 7. [P1-12] Per-Vehicle CarSpec.SteeringRatio Wired into 960 Hz FFB
    // =========================================================================
    {
        using namespace TourVehicleRegistry;

        TestEqual(TEXT("P1-12: SU7 SteeringRatio == 13.5"), GetVehicleSpec(ETourVehicleId::Su7Ultra).SteeringRatio, 13.5, 1e-6);
        TestEqual(TEXT("P1-12: Huracan SteeringRatio == 11.5"), GetVehicleSpec(ETourVehicleId::HuracanGt3).SteeringRatio, 11.5, 1e-6);
        TestEqual(TEXT("P1-12: Porsche 992 SteeringRatio == 11.5"), GetVehicleSpec(ETourVehicleId::Porsche992Gt3R).SteeringRatio, 11.5, 1e-6);
        TestEqual(TEXT("P1-12: AMG SteeringRatio == 11.8"), GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo).SteeringRatio, 11.8, 1e-6);
        TestEqual(TEXT("P1-12: BMW M4 SteeringRatio == 12.0"), GetVehicleSpec(ETourVehicleId::BmwM4Gt3).SteeringRatio, 12.0, 1e-6);
        TestEqual(TEXT("P1-12: McLaren 720S SteeringRatio == 11.2"), GetVehicleSpec(ETourVehicleId::McLaren720SGt3).SteeringRatio, 11.2, 1e-6);

        // Verify live TourContact::SolveClassified produces exact per-car SteeringRatio scaling
        // on McLaren 720S (11.2:1) vs BMW M4 (12.0:1) vs legacy SU7 default (13.5:1) by comparing
        // live Power.SteeringWheelTorqueNm against TourSteering::FeedbackFromFrontAxle using
        // the exact vehicle SteeringRatio!
        auto MeasureLiveFfbRatioMatch = [&](ETourVehicleId Id, double& OutLiveRimNm, double& OutExpectedSpecRimNm, double& OutOldSu7RimNm)
        {
            const FVehicleEntry& Spec = GetVehicleSpec(Id);
            const TourUltra::FVehicleProfile Prof = MakeProfile(Spec);
            TourContact::FBody Body;
            Body.X = FVector(0.0, 0.0, 0.50);
            Body.V = FVector(42.0, 0.0, 0.0);
            Body.W = FVector::ZeroVector;
            Body.R = FQuat::Identity;
            Body.MassKg = Prof.MassKg;
            Body.Moment = FVector(450.0, 1800.0, 2100.0);
            Body.Gravity = -9.81;

            TourUltra::FVehicleState VS;
            VS.ApplyProfile(Prof);
            VS.bSteeringActive = true;
            VS.bPhysicsCompat = false;
            VS.bUnsprungDynamics = false;
            VS.bRoadRoughnessActive = false;
            TourUltra::FBattery Bat;
            TourContact::FControls Ctrl;
            Ctrl.Steer = 4.5; // deg road wheel angle -> strong lateral Fy & aligning torque
            Ctrl.Grip = 1.0;

            TourContact::FResult Res;
            TourContact::SolveClassified(
                Body, Ctrl, Bat, 1.0 / 960.0, 1,
                [](const FVector&, double& Beyond) { Beyond = -1.0; return 0.0; },
                [](int32, double, const TourContact::FBody&, const TourContact::FPoint[4], const TourContact::FResult&) {},
                Res, &VS,
                [](const TourContact::FPoint&) { return int32(TourTire::ESurface::DryAsphalt); });

            OutLiveRimNm = Res.Power.SteeringWheelTorqueNm;

            const auto& SuspLut = TourContact::GetSuspensionLutForVehicle(Id);
            TourSteering::FAxleSteerForces Axle;
            Axle.LeftFxN = Res.Power.Wheel[0].LongitudinalN();
            Axle.LeftFyN = Res.Power.Wheel[0].LateralN;
            Axle.LeftAlignTorqueNm = Res.Power.Wheel[0].AlignTorqueNm;
            Axle.RightFxN = Res.Power.Wheel[1].LongitudinalN();
            Axle.RightFyN = Res.Power.Wheel[1].LateralN;
            Axle.RightAlignTorqueNm = Res.Power.Wheel[1].AlignTorqueNm;
            Axle.MeanSlipAngleRad = 0.5 * (Res.Tires[0].SlipAngleRad + Res.Tires[1].SlipAngleRad);

            TourSteering::FSteerGeometry SpecGeo;
            SpecGeo.WheelbaseM = Prof.WheelbaseM;
            SpecGeo.TrackM = Prof.TrackM;
            SpecGeo.SteeringRatio = Spec.SteeringRatio;
            SpecGeo.MechanicalTrailM = 0.5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
            SpecGeo.ScrubRadiusM = 0.5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);

            TourSteering::FSteerGeometry OldGeo = SpecGeo;
            OldGeo.SteeringRatio = TourSteering::DefaultSteeringRatio;

            const TourSteering::FEpsParams Eps = TourSteering::FEpsParams::ForVehicle(Id);
            OutExpectedSpecRimNm = TourSteering::FeedbackFromFrontAxle(Axle, SpecGeo, Body.V.Size2D(), Eps).SteeringWheelTorqueNm;
            OutOldSu7RimNm = TourSteering::FeedbackFromFrontAxle(Axle, OldGeo, Body.V.Size2D(), Eps).SteeringWheelTorqueNm;
        };

        double MacLive = 0., MacSpecRim = 0., MacOldRim = 0.;
        MeasureLiveFfbRatioMatch(ETourVehicleId::McLaren720SGt3, MacLive, MacSpecRim, MacOldRim);
        const double MacGainRatio = FMath::Abs(MacLive) / FMath::Max(1e-6, FMath::Abs(MacOldRim));
        TestTrue(FString::Printf(TEXT("P1-12: McLaren 720S live FFB=%.3f Nm matches 11.2:1 spec (%.3f Nm, +%.1f%% vs old 13.5:1 %.3f Nm)"),
            MacLive, MacSpecRim, (MacGainRatio - 1.0) * 100.0, MacOldRim),
            FMath::Abs(MacLive) > 1.0 &&
            FMath::IsNearlyEqual(MacLive, MacSpecRim, 1e-4) &&
            MacGainRatio > 1.18);

        double BmwLive = 0., BmwSpecRim = 0., BmwOldRim = 0.;
        MeasureLiveFfbRatioMatch(ETourVehicleId::BmwM4Gt3, BmwLive, BmwSpecRim, BmwOldRim);
        const double BmwGainRatio = FMath::Abs(BmwLive) / FMath::Max(1e-6, FMath::Abs(BmwOldRim));
        TestTrue(FString::Printf(TEXT("P1-12: BMW M4 live FFB=%.3f Nm matches 12.0:1 spec (%.3f Nm, +%.1f%% vs old 13.5:1 %.3f Nm)"),
            BmwLive, BmwSpecRim, (BmwGainRatio - 1.0) * 100.0, BmwOldRim),
            FMath::Abs(BmwLive) > 1.0 &&
            FMath::IsNearlyEqual(BmwLive, BmwSpecRim, 1e-4) &&
            BmwGainRatio > 1.10 &&
            MacGainRatio > BmwGainRatio);
    }

    return !HasAnyErrors();
}

#endif
