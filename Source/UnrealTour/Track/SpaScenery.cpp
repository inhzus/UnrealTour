#include "SpaScenery.h"
#include "CircuitCollisions.h"
#include "SpaCircuitBuilder.h"
#include "TourTrack.h"
#include "TourTrackLiveSignals.h"
#include "TourTrackSceneryCommon.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "ProceduralMeshComponent.h"

namespace TourCircuit
{
namespace
{
struct FSpaExclusionBox
{
    FVector2D CenterCm;
    double RadiusCm;
};

// P1.0-C1: 1 cm disable distance locks static Nanite meshes onto the 100% fixed-function raster path
// (zero programmable WPO evaluation or WPO velocity writes), matching Silverstone & Monza parity.
constexpr int32 SpaFixedFunctionNaniteWpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;

void PublishSpaNaniteISM(ATourTrack& Track, USceneComponent* Parent, const TCHAR* AssetPath,
                         const TArray<FTransform>& Transforms, bool bCastShadow,
                         int32 StartCullCm = 0, int32 EndCullCm = 0,
                         bool bRayTracing = false, bool bAffectDF = false,
                         UMaterialInterface* CoreMatOverride = nullptr,
                         UMaterialInterface* LeafMatOverride = nullptr)
{
    FStaticISMOptions Opts;
    Opts.bCastShadow = bCastShadow;
    Opts.StartCullCm = StartCullCm;
    Opts.EndCullCm = EndCullCm;
    Opts.bRayTracing = bRayTracing;
    Opts.bAffectDF = bAffectDF;
    Opts.CoreMatOverride = CoreMatOverride;
    Opts.LeafMatOverride = LeafMatOverride;
    Opts.WpoDisableDistanceCm = SpaFixedFunctionNaniteWpoDisableDistanceCm;
    Opts.LogContext = TEXT("SpaScenery");
    PublishStaticNaniteISM(Track, Parent, AssetPath, Transforms, Opts);
}

double EvalTerrainZCm(const FTourCircuitSurvey& Survey, const FSpaTerrainEvaluator& TerrainEval,
                      double X, double Y, double FallbackZCm)
{
    if (TerrainEval.IsValid())
        return TerrainEval.EvalZCm(X, Y);
    bool bCov = false;
    const double H = Survey.FallbackHeightM(X, Y, bCov);
    return bCov ? (H * 100.0) : FallbackZCm;
}

double SpaGrassHash21(int32 X, int32 Y, uint32 Seed)
{
    return TrackGrassHash21(X, Y, Seed);
}

int32 SpaPublishGrassISM(ATourTrack& Track, USceneComponent* Parent, UStaticMesh* Mesh,
                         UMaterialInterface* MatOverride, const TArray<FTransform>& Transforms,
                         int32 StartCullCm, int32 EndCullCm)
{
    return PublishStaticGrassISM(Track, Parent, Mesh, MatOverride, Transforms, StartCullCm, EndCullCm,
                                 SpaFixedFunctionNaniteWpoDisableDistanceCm);
}

// Wave 2A / Track 1.0: Delegate continuous spline-aligned FIA wire catch fencing to TourTrackSceneryCommon.
void SpaAppendSplineCatchFence(
    FBatch& WireBatch,
    FBatch& SteelBatch,
    const FTourCircuitSurvey& Survey,
    double StartM,
    double EndM,
    int32 SideIdx,
    double BaseZOffsetCm,
    double VerticalHeightCm,
    double OverhangInCm,
    double OverhangUpCm)
{
    FSplineCatchFenceSpec Spec;
    Spec.StartM = StartM;
    Spec.EndM = EndM;
    Spec.SideIdx = SideIdx;
    Spec.WallOffsetCm = 22.0;
    Spec.BaseZOffsetCm = BaseZOffsetCm;
    Spec.VerticalHeightCm = VerticalHeightCm;
    Spec.OverhangInCm = OverhangInCm;
    Spec.OverhangUpCm = OverhangUpCm;
    Spec.PostEmbedCm = 20.0;
    Spec.bIncludeHorizontalCables = true;
    Spec.bFullFourSidedPosts = true;
    AppendSplineCatchFence(WireBatch, SteelBatch, Survey, Spec,
        [&Survey](int32 Row, double LatCm, double ZOffCm)
        {
            return SpaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm);
        });
}
} // namespace

void BuildSpaScenery(
    ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    const FSpaGroundMask& SpaMask,
    const FSpaTerrainEvaluator& TerrainEval,
    UProceduralMeshComponent* VisualRoot,
    UPhysicalMaterial* KnockablePhysMat,
    TArray<TObjectPtr<UPrimitiveComponent>>& OutKnockableProps,
    FSpaSceneryStats& OutStats)
{
    OutStats = FSpaSceneryStats{};
    const int32 N = Survey.NumSamples();
    if (N < 3 || !VisualRoot) return;

    TArray<FTransform> Brake150, Brake100, Brake50;
    TArray<FTransform> TyreBelts, MarshalLEDs, PitWallStands, PitSpeedSigns, PitExitLights, FiaTimingTowers, StartPods;
    TArray<float> MarshalLEDStationsM;
    TArray<FTransform> ArmcoPosts, DrainageGrates, BigScreens;
    TArray<FTransform> EauRougeStands, MainStands, F1Pits, ControlTowers, EndurancePits, StartGantries;
    TArray<FTransform> NearSpruce, NearSpruceBroad, NearPine, NearBirch;
    TArray<FTransform> MidSpruce, MidSpruceBroad, MidPine, MidBirch;
    TArray<FTransform> FarClusters, FarPineClusters, HybridConiferSkylineWalls, EdgeSaplings, Shrubs;
    TArray<FTransform> SponsorUnrealTour, SponsorGPSeries, SponsorChrono, SponsorSpa;
    // Wave 2B Curated Sketchfab CC-BY recovery vehicles, marshal huts, paddock tents, transporters & tyre racks
    TArray<FTransform> RecoveryTelehandlers, RecoveryFlatbeds, MedicalVans, MarshalHuts;
    TArray<FTransform> HospitalityTents, RaceTransporters, TyreRacks;
    // Track 1.0 Wave 2 / Track 1.1 Wave 1 TrackArchKit Spa upgrades: Eau Rouge 3D shale cliffs, left slope retaining wall, gabion walls, drain stairs & zero-shadow spectators
    TArray<FTransform> ShaleCliffsA, ShaleCliffsB, ShaleOutcrops, LeftSlopeWalls, GabionWalls, SlopeDrainStairs, SpaSpectators, SpaArmcoWBeams;
    // Track 1.0 Wave 3 FIA safety/broadcast/micro-geometry kit & zero-WPO Ardennes forest understory (NoCollision)
    FWave3TrackDetails Wave3;
    TArray<FSpaExclusionBox> ForestExclusions;

    auto WrapStationCm = [&](double StationM) -> double
    {
        const double LenM = Survey.LengthCm * 0.01;
        double M = FMath::Fmod(StationM, LenM);
        if (M < 0.0) M += LenM;
        return M * 100.0;
    };

    // -----------------------------------------------------------------------
    // 1. Knockable FIA 150 m / 100 m / 50 m Brake Distance Marker Boards
    //    Before La Source, Les Combes (Kemmel Straight), Bruxelles, Bus Stop,
    //    plus 100/50 m before Fagnes & Campus. Strictly >= 3.4 m clear of edge
    //    and >= 1.8 m clear of outer walls (ZERO barrier/racing-line intrusions!).
    // -----------------------------------------------------------------------
    struct FSpaBrakeZone { double TurnInM; int32 Side; bool bHas150; };
    static constexpr FSpaBrakeZone BrakeZones[] = {
        { 238.0, -1, true  }, // T1 La Source hairpin
        {2175.0, -1, true  }, // T5 Les Combes (end of Kemmel Straight)
        {2790.0, -1, true  }, // T8 Bruxelles / Rivage
        {4290.0, -1, false }, // T12 Fagnes
        {4758.0, -1, false }, // T14 Campus / Stavelot entry
        {6620.0, -1, true  }, // T18 Bus Stop Chicane
    };
    for (const FSpaBrakeZone& BZ : BrakeZones)
    {
        auto PlaceBoard = [&](double DistM, TArray<FTransform>& Dest)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BZ.TurnInM - DistM));
            const int32 SideIdx = (BZ.Side > 0) ? 1 : 0;
            const double HalfW = Survey.Width(Row);
            const double Wall = Survey.Wall(Row, SideIdx);
            const double Lat = FMath::Min(HalfW + 460.0, Wall - 180.0);
            if (Lat < HalfW + 340.0) return;
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(BZ.Side) * Lat, 1.5);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            Dest.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        };
        if (BZ.bHas150) PlaceBoard(150.0, Brake150);
        PlaceBoard(100.0, Brake100);
        PlaceBoard( 50.0, Brake50);
    }

    // -----------------------------------------------------------------------
    // 2. Black Rubber FIA Tyre-Wall Conveyor Belts Wrapping Exposed Outer Stacks
    //    (Skip heavy-braking corner spans upgraded to Track 1.0 Wave 3 red/white Tecpro barriers!)
    {
        struct FSpaTecproMask { double StartM, EndM; int32 Side; };
        static constexpr FSpaTecproMask TecproMasks[] = {
            { 245.0,  345.0, -1 }, { 875.0,  965.0, -1 }, {2175.0, 2270.0, -1 },
            {2795.0, 2905.0, -1 }, {3640.0, 3810.0, +1 }, {4840.0, 4960.0, -1 },
            {6620.0, 6705.0, -1 },
        };
        auto IsTecproCovered = [&](double StM, int32 Side) -> bool
        {
            for (const FSpaTecproMask& M : TecproMasks)
                if (M.Side == Side && StM >= M.StartM - 1.5 && StM <= M.EndM + 1.5) return true;
            return false;
        };
        constexpr double TyreDepthCm = 115.0;
        const TArrayView<const FSpaTyreZoneDef> TyreZones = GetSpaTyreZones();
        for (const FSpaTyreZoneDef& Z : TyreZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            const int32 I0 = FMath::Clamp(Survey.SampleIndex(Z.StartM * 100.0), 0, N - 1);
            const int32 I1 = FMath::Clamp(Survey.SampleIndex(Z.EndM * 100.0), 0, N - 1);
            // Each belt mesh is 200 cm along X -> step 1 sample (= 2.0 m) for continuous wrap!
            for (int32 Row = I0; Row <= I1; ++Row)
            {
                if (IsTecproCovered(Survey.StationsCm[Row] * 0.01, Z.Side)) continue;
                const double WallDist = Survey.Wall(Row, SideIdx);
                const double SafeFront = FMath::Max(Survey.Width(Row) + 420.0, WallDist - TyreDepthCm - 8.0);
                // Hug 8 cm cleanly in front of the tyre wall face (zero Z-overlap, still >= 4.12 m clear of track edge)
                const FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(Z.Side) * (SafeFront - 8.0), -6.0);
                const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
                TyreBelts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 3. FIA Glowing Green LED Marshal Flag Panels Around the 7.004 km Circuit
    // -----------------------------------------------------------------------
    {
        // All 19 corners (behind outer barrier) + key straight marshal posts
        for (const FBendSpec& B : Survey.Bends)
        {
            const int32 OuterSide = B.SignedAngleRad > 0.0 ? -1 : +1;
            const int32 SideIdx = (OuterSide > 0) ? 1 : 0;
            const double PanelM = (B.EntryCm * 0.62 + B.ExitCm * 0.38) * 0.01;
            const int32 Row = Survey.SampleIndex(WrapStationCm(PanelM));
            const double Wall = Survey.Wall(Row, SideIdx);
            FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(OuterSide) * (Wall + 115.0), -12.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            Pos.Z = FMath::Max(Pos.Z, TerZ - 12.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + double(OuterSide) * 14.0;
            MarshalLEDs.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            MarshalLEDStationsM.Add(float(PanelM));
        }
        static constexpr double ExtraMarshalPosts[][2] = {
            { 560.0, -1.0}, // Endurance descent
            {1380.0, -1.0}, // Kemmel Straight lower
            {1780.0, +1.0}, // Kemmel Straight upper
            {3410.0, +1.0}, // Approach to Pouhon
            {5420.0, -1.0}, // Paul Frere / Blanchimont approach
            {6380.0, -1.0}, // Bus Stop braking approach
        };
        for (const auto& P : ExtraMarshalPosts)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(P[0]));
            const int32 Side = int32(P[1]);
            const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
            FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(Side) * (Wall + 115.0), -12.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            Pos.Z = FMath::Max(Pos.Z, TerZ - 12.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + double(Side) * 14.0;
            MarshalLEDs.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            MarshalLEDStationsM.Add(float(P[0]));
        }
    }

    // -----------------------------------------------------------------------
    // 4. Start Gantry, 5-Red-Light Start Housing, Pit Speed Signs & Pit Wall Stands
    // -----------------------------------------------------------------------
    {
        const int32 Row0 = 0;
        const double Yaw0 = Survey.Along2D(Row0).Rotation().Yaw;
        const double LeftWall0 = Survey.Wall(Row0, 0);
        const double RightWall0 = Survey.Wall(Row0, 1);
        const double LeftPillar = -(LeftWall0 + 135.0);
        const double RightPillar = +(RightWall0 + 135.0);
        const double SpanY = RightPillar - LeftPillar;
        const double MidY = 0.5 * (LeftPillar + RightPillar);
        const FVector GantryBase = SpaRoadOffsetSurface(Survey, Row0, MidY, 0.0);
        const double ScaleY = FMath::Max(1.0, SpanY / 2680.0);
        StartGantries.Emplace(FRotator(0.0, Yaw0, 0.0), GantryBase, FVector(1.0, ScaleY, 1.0));

        // Dynamic FIA 5-pod red/green start light bar is now owned & synchronized in real time by ATourTrack::StartGantryLights
        // (replacing static permanently-red SM_SpaStartLightPod ISM beneath SM_SpaStartGantry).

        // Pit-Lane 80 km/h Speed Limit Signs (F1 Pit Entry/Exit + Endurance Pit Entry/Exit)
        for (double SpeedStationM : {6795.0, 195.0, 388.0, 720.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(SpeedStationM));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, Wall + 82.0, -10.0);
            PitSpeedSigns.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }

        // Track 2.0-C Wave 2: FIA Pit-Exit Status Lights (F1 Pit Exit + Endurance Pit Exit) & 1 Hz FIA Timing Tower
        for (double PitExitStM : {192.0, 716.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(PitExitStM));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, Wall + 88.0, -10.0);
            PitExitLights.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }
        {
            // Track 3.0 Wave 0: offset clear of PitWallStands (100 m, Wall+335) & PitExitLight (192 m, Wall+88)
            // so La Source TV broadcast cameras have an unobstructed view of all LED ranking rows.
            const int32 Row = Survey.SampleIndex(WrapStationCm(138.0));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, Wall + 540.0, 8.0);
            FiaTimingTowers.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }

        // Track 3.1 / 3.2A: Beveled ArchKit Pit Wall Command Shelters + 2-stance multi-livery engineers,
        // pit crews, overhead air-hose gantry booms, tyre trolleys, nitrogen carts & pit-box numbers 01-20!
        constexpr double SpaShelterWallOffCm = 335.0;
        constexpr double SpaApronWallOffCm   = 1280.0;
        constexpr double SpaFirstBoxStationM = 6835.0;
        constexpr double SpaBoxPitchM        = 14.5;
        static constexpr double PitStandStationsM[] = {6845.0, 6885.0, 6925.0, 6965.0, 4.0, 52.0, 100.0};
        for (int32 Si = 0; Si < UE_ARRAY_COUNT(PitStandStationsM); ++Si)
        {
            const double StM = PitStandStationsM[Si];
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, Wall + SpaShelterWallOffCm, -8.0);
            Wave3.PitWallShelters.Emplace(FRotator(0.0, Yaw + 180.0, 0.0), Pos, FVector::OneVector);
            const FVector Fwd = Survey.Along2D(Row);
            const int32 TeamIdx = Si % TrackSceneryMetrics::NumTeamLiveryPalettes;
            Wave3.AddPitEngineer(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), Pos + Fwd * TrackSceneryMetrics::PitEngineerPairOffsetCm + FVector(0.0, 0.0, 8.0), FVector::OneVector),
                TeamIdx, (Si % 2) == 1);
            Wave3.AddPitEngineer(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), Pos - Fwd * TrackSceneryMetrics::PitEngineerPairOffsetCm + FVector(0.0, 0.0, 8.0), FVector::OneVector),
                TeamIdx, (Si % 2) == 0);
        }
        for (int32 Box = 1; Box <= TrackSceneryMetrics::StandardPitBoxCount; ++Box)
        {
            const double StM = SpaFirstBoxStationM + double(Box - 1) * SpaBoxPitchM;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FVector ApronPos = SpaRoadOffsetSurface(Survey, Row, Wall + SpaApronWallOffCm, 0.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, ApronPos.X, ApronPos.Y, ApronPos.Z);
            const FVector GroundPos(ApronPos.X, ApronPos.Y, FMath::Max(ApronPos.Z, TerZ));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const int32 TeamIdx = (Box - 1) % TrackSceneryMetrics::NumTeamLiveryPalettes;
            Wave3.AddPitNumberBoard(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos + FVector(0.0, 0.0, TrackSceneryMetrics::PitNumberBoardHeightCm), FVector::OneVector),
                Box);
            // Track 3.2A: Overhead FIA twin-hose pit gantry boom strictly along physical F1Pits facade (6852..32 m)
            const double WrappedBoxM = WrapStationCm(StM) * 0.01;
            if (WrappedBoxM >= 6852.0 || WrappedBoxM <= 32.0)
            {
                Wave3.PitGantryBooms.Emplace(
                    FRotator(0.0, Yaw + 180.0, 0.0),
                    GroundPos + Right * TrackSceneryMetrics::PitGantryBoomBackOffsetCm,
                    FVector::OneVector);
            }
            if ((Box % 2) == 1)
            {
                Wave3.AddPitCrew(
                    FTransform(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos - Fwd * TrackSceneryMetrics::PitCrewAlongOffsetCm, FVector::OneVector),
                    TeamIdx, false);
                Wave3.AddPitCrew(
                    FTransform(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos - Fwd * TrackSceneryMetrics::PitCrewSecondaryOffsetCm - Right * 24.0, FVector::OneVector),
                    TeamIdx, true);
                Wave3.TyreTrolleys.Emplace(FRotator(0.0, Yaw + 90.0, 0.0), GroundPos + Fwd * TrackSceneryMetrics::PitTyreTrolleyOffsetCm, FVector::OneVector);
            }
            else
            {
                Wave3.AddPitCrew(
                    FTransform(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos - Fwd * TrackSceneryMetrics::PitCrewSecondaryOffsetCm - Right * 16.0, FVector::OneVector),
                    TeamIdx, true);
                Wave3.NitrogenCarts.Emplace(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos + Fwd * TrackSceneryMetrics::PitNitrogenCartOffsetCm, FVector::OneVector);
            }
        }

        // Track 3.1 / 3.2A: Flag marshals (2 stances), telephoto photographers (2 stances),
        // straight-line stormwater catch basins at drainage low points & Ardennes bracken/fallen-log breakup!
        for (int32 Bi = 0; Bi < Survey.Bends.Num(); ++Bi)
        {
            const FBendSpec& B = Survey.Bends[Bi];
            const int32 OuterSide = B.SignedAngleRad > 0.0 ? -1 : +1;
            const double MidM = 0.5 * (B.EntryCm + B.ExitCm) * 0.01;
            const int32 Row = Survey.SampleIndex(WrapStationCm(MidM));
            const double Wall = Survey.Wall(Row, OuterSide > 0 ? 1 : 0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const double FaceTrackYaw = Yaw + (OuterSide > 0 ? 180.0 : 0.0);
            const double BackOffCm = ((Bi % 2) == 0)
                ? TrackSceneryMetrics::MarshalBackWallOffsetCm
                : TrackSceneryMetrics::PhotographerBackWallOffsetCm;
            FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(OuterSide) * (Wall + BackOffCm), 0.0);
            Pos.Z = FMath::Max(Pos.Z, EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z));
            if ((Bi % 2) == 0)
            {
                const FTransform MXf(FRotator(0.0, FaceTrackYaw, 0.0), Pos, FVector::OneVector);
                if (((Bi / 2) % 2) == 0) Wave3.FlagMarshals.Add(MXf);
                else Wave3.FlagMarshalsB.Add(MXf);
            }
            else
            {
                const FTransform PXf(FRotator(0.0, FaceTrackYaw + double(OuterSide) * 16.0, 0.0), Pos, FVector::OneVector);
                if (((Bi / 2) % 2) == 0) Wave3.Photographers.Add(PXf);
                else Wave3.PhotographersB.Add(PXf);
            }
        }
        for (double BasinStM : { 740.0, 1420.0, 1940.0, 2680.0, 3480.0, 4120.0, 5240.0, 6180.0, 6820.0 })
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BasinStM));
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            for (int32 SideSign : {-1, +1})
            {
                const FVector BPos = SpaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Width(Row) + 114.0), -0.45);
                Wave3.StormCatchBasins.Emplace(FRotator(0.0, Yaw, 0.0), BPos, FVector::OneVector);
            }
        }
        // Ardennes fallen mossy spruce logs + bracken fern breakup along woodland verge corridors
        FRandomStream BrackenRng(700431);
        for (double StM = 760.0; StM <= 6480.0; StM += 52.0)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const double BackCm = Survey.Wall(Row, SideIdx) + BrackenRng.FRandRange(650.0, 1650.0);
                FVector Pt = SpaRoadOffsetSurface(Survey, Row, double(SideSign) * BackCm, 0.0);
                if (SpaMask.bBuilt && SpaMask.SampleFlags(Pt.X, Pt.Y) != 0u) continue;
                Pt.Z = EvalTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, Pt.Z) - 6.0;
                const double Sc = BrackenRng.FRandRange(0.85, 1.32);
                Wave3.SpaArdennesBracken.Emplace(FRotator(0.0, BrackenRng.FRandRange(0.0, 360.0), 0.0), Pt, FVector(Sc, Sc, Sc));
            }
        }
    }

    // -----------------------------------------------------------------------
    // 5. Galvanized Armco H-Posts + Reflectors & Flush 3D Kerb Drainage Grates
    // -----------------------------------------------------------------------
    for (int32 Row = 0; Row < N; Row += 6) // every 12 m around the 7.004 km circuit
    {
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
        for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
        {
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            const double Wall = Survey.Wall(Row, SideIdx);
            // Seat post right along the Armco rail center (+24 cm into the 48 cm Armco wall)
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(SideSign) * (Wall + 24.0), -10.0);
            ArmcoPosts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
    }

    // 5b. Track 1.0 Wave 3: 3D Recessed Slotted Cast-Iron Drainage Grates strictly in non-driving
    //     outer kerb gutter (HalfW + 114 cm, outside 103 cm FIA kerb, NoCollision, bCastShadow=false).
    for (const FBendSpec& B : Survey.Bends)
    {
        const int32 S0 = Survey.SampleIndex(B.EntryCm);
        const int32 S1 = Survey.SampleIndex(B.ExitCm);
        const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
        const int32 OuterSide = -InnerSide;
        for (int32 Row = S0; Row <= S1; Row += 3) // 6.0 m pitch along inner apex gutter
        {
            const int32 W = Survey.WrapIndex(Row);
            const double Yaw = Survey.Along2D(W).Rotation().Yaw;
            const FVector Pos = SpaRoadOffsetSurface(Survey, W, double(InnerSide) * (Survey.Width(W) + 114.0), -0.45);
            Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
        for (int32 Row = (S0 + S1) / 2; Row <= S1 + 8; Row += 4)
        {
            const int32 W = Survey.WrapIndex(Row);
            const double Yaw = Survey.Along2D(W).Rotation().Yaw;
            const FVector Pos = SpaRoadOffsetSurface(Survey, W, double(OuterSide) * (Survey.Width(W) + 114.0), -0.45);
            Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
    }

    // 5c. Track 1.0 Wave 3 FIA Safety & Broadcast Suite, Timing Loops & Concrete Gravel Retaining Lips
    {
        // Track 1.1 Wave 1: Outer-Arc-Length Segmented Tecpro High-Energy Barriers
        // True 2D outer arc-length stepping, outer-curve tangent alignment, 1.20 m single blocks on R < 60 m,
        // and analytical 0.0 cm inward intrusion clamping against Chaos tyre-wall faces!
        struct FSpaTecpro { double StartM, EndM; int32 Side; };
        static constexpr FSpaTecpro TecproRuns[] = {
            { 245.0,  345.0, -1 }, // T1 La Source outer
            { 875.0,  965.0, -1 }, // T3 Raidillon outer crest
            {2175.0, 2270.0, -1 }, // T5 Les Combes outer
            {2795.0, 2905.0, -1 }, // T8 Bruxelles / Rivage outer
            {3640.0, 3810.0, +1 }, // T10-T11 Pouhon high-speed outer
            {4840.0, 4960.0, -1 }, // T14-T15 Stavelot outer
            {6620.0, 6705.0, -1 }, // T18 Bus Stop chicane outer
        };
        for (const FSpaTecpro& T : TecproRuns)
        {
            const int32 SideIdx = (T.Side > 0) ? 1 : 0;
            AppendOuterArcTecproRun(
                Wave3, T.StartM, T.EndM, T.Side,
                [&](double StM, FVector& OutCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm) -> bool
                {
                    const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                    const double WallDist = Survey.Wall(Row, SideIdx);
                    const double SafeFront = FMath::Max(Survey.Width(Row) + 420.0, WallDist - 123.0);
                    const FVector Fwd = Survey.Along2D(Row);
                    OutCenter = Survey.Line[Row];
                    OutRight2D = FVector(-Fwd.Y, Fwd.X, 0.0);
                    OutSafeFrontCm = SafeFront;
                    const FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(T.Side) * (SafeFront + 40.0), -4.0);
                    OutGroundZCm = Pos.Z;
                    return true;
                });
        }

        // Upgraded FIA Marshal Posts & Broadcast TV Camera Towers behind outer barriers
        struct FSpaPostSpec { double StM; int32 Side; double BackCm; };
        static constexpr FSpaPostSpec MarshalSpecs[] = {
            { 285.0, -1, 360.0 }, { 795.0, +1, 340.0 }, {1520.0, -1, 360.0 },
            {2220.0, -1, 360.0 }, {2850.0, -1, 360.0 }, {3720.0, +1, 380.0 },
            {4340.0, -1, 360.0 }, {4920.0, -1, 360.0 }, {5980.0, +1, 380.0 },
            {6670.0, -1, 360.0 },
        };
        for (const FSpaPostSpec& M : MarshalSpecs)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(M.StM));
            const double Wall = Survey.Wall(Row, M.Side > 0 ? 1 : 0);
            FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(M.Side) * (Wall + M.BackCm), 0.0);
            Pos.Z = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 10.0;
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (M.Side > 0 ? 180.0 : 0.0);
            Wave3.FiaMarshalPosts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 950.0});
        }

        static constexpr FSpaPostSpec TvTowerSpecs[] = {
            {  95.0, -1, 640.0 }, // Main Straight / La Source TV tower
            { 835.0, +1, 620.0 }, // Eau Rouge / Raidillon iconic low-valley TV crane tower
            {2245.0, -1, 640.0 }, // Les Combes end of Kemmel Straight
            {2920.0, -1, 640.0 }, // Bruxelles / Rivage
            {3790.0, +1, 680.0 }, // Pouhon amphitheater
            {5020.0, -1, 640.0 }, // Stavelot sweep
            {6645.0, -1, 620.0 }, // Bus Stop chicane
        };
        for (const FSpaPostSpec& T : TvTowerSpecs)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(T.StM));
            const double Wall = Survey.Wall(Row, T.Side > 0 ? 1 : 0);
            FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(T.Side) * (Wall + T.BackCm), 0.0);
            Pos.Z = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 14.0;
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (T.Side > 0 ? 180.0 : 0.0);
            Wave3.TVCameraTowers.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1100.0});
        }

        // Low-angle Apex Camera Boxes + FIA Numbered Corner Signs (T1..T19)
        for (int32 Bi = 0; Bi < Survey.Bends.Num(); ++Bi)
        {
            const FBendSpec& B = Survey.Bends[Bi];
            const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
            const int32 OuterSide = -InnerSide;
            const int32 ApexRow = Survey.SampleIndex(WrapStationCm(0.5 * (B.EntryCm + B.ExitCm) * 0.01));
            const FVector CamPos = SpaRoadOffsetSurface(Survey, ApexRow, double(InnerSide) * (Survey.Width(ApexRow) + 245.0), -1.0);
            const double CamYaw = Survey.Along2D(ApexRow).Rotation().Yaw + (InnerSide > 0 ? 180.0 : 0.0);
            Wave3.ApexCamBoxes.Emplace(FRotator(0.0, CamYaw, 0.0), CamPos, FVector::OneVector);

            const int32 EntryRow = Survey.SampleIndex(WrapStationCm(B.EntryCm * 0.01));
            const double Wall = Survey.Wall(EntryRow, OuterSide > 0 ? 1 : 0);
            FVector SignPos = SpaRoadOffsetSurface(Survey, EntryRow, double(OuterSide) * (Wall + 165.0), -8.0);
            SignPos.Z = FMath::Max(SignPos.Z, EvalTerrainZCm(Survey, TerrainEval, SignPos.X, SignPos.Y, SignPos.Z) - 8.0);
            const double SignYaw = Survey.Along2D(EntryRow).Rotation().Yaw + (OuterSide < 0 ? 42.0 : 138.0);
            Wave3.AddCornerSign(FTransform(FRotator(0.0, SignYaw, 0.0), SignPos, FVector::OneVector), Bi + 1);
        }

        // Static / Zero-Ghosting Windsocks at exposed Ardennes ridge & valley points
        static constexpr FSpaPostSpec Windsocks[] = {
            { 110.0, -1, 520.0 }, { 995.0, -1, 560.0 }, {1640.0, -1, 540.0 },
            {3720.0, +1, 560.0 }, {5860.0, +1, 540.0 },
        };
        for (const FSpaPostSpec& W : Windsocks)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(W.StM));
            const double Wall = Survey.Wall(Row, W.Side > 0 ? 1 : 0);
            FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(W.Side) * (Wall + W.BackCm), 0.0);
            Pos.Z = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 10.0;
            Wave3.Windsocks.Emplace(FRotator(0.0, 215.0, 0.0), Pos, FVector::OneVector);
        }

        // Flexible FIA Pit Entry & Pit Exit Delineator Bollards (Bus Stop pit entry + La Source pit exit)
        for (int32 i = 0; i < 6; ++i)
        {
            const int32 RIn = Survey.SampleIndex(WrapStationCm(6755.0 + double(i) * 5.0));
            const FVector PIn = SpaRoadOffsetSurface(Survey, RIn, Survey.Width(RIn) + 175.0 + double(i) * 18.0, 0.0);
            Wave3.PitBollards.Emplace(FRotator::ZeroRotator, PIn, FVector::OneVector);
            const int32 ROut = Survey.SampleIndex(WrapStationCm(365.0 + double(i) * 5.0));
            const FVector POut = SpaRoadOffsetSurface(Survey, ROut, Survey.Width(ROut) + 245.0 - double(i) * 16.0, 0.0);
            Wave3.PitBollards.Emplace(FRotator::ZeroRotator, POut, FVector::OneVector);
        }

        // Flush FIA Timing-Loop Tar Cuts + Verge Junction Boxes (S/F, S1 Kemmel, S2 Stavelot, Speed Trap, Pit-In)
        for (double StM : { 0.0, 1065.0, 2040.0, 5045.0, 6780.0 })
        {
            AppendSurveyTimingLoop(Wave3, Survey, StM, -1,
                [&Survey](int32 Row, double LatCm, double ZOffCm) { return SpaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm); });
        }

        // Track 1.1 Wave 1 + Track 3.0 Wave 0 SSOT: Continuous Pure-Visual Spline-Extruded Concrete Gravel Retaining Lips
        // Uses shared EvalSpaGravelSplitCm (+42 cm wall tuck) so Bruxelles & Pouhon lips match SpaCircuitBuilder 1:1!
        const TArrayView<const FSpaTyreZoneDef> TyreZones = GetSpaTyreZones();
        for (const FSpaTyreZoneDef& Z : TyreZones)
        {
            if (!Z.bGravel) continue;
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            TArray<FVector> LipPts;
            for (double StM = Z.StartM + 3.0; StM <= Z.EndM - 3.0; StM += 2.0)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                double InnerEdge = 0.0, GravelEdge = 0.0, WallSpan = 0.0;
                if (!EvalSpaGravelSplitCm(Survey.Width(Row), Survey.Wall(Row, SideIdx), true, InnerEdge, GravelEdge, WallSpan))
                {
                    if (LipPts.Num() >= 2) AppendContinuousGravelRetainingLip(Wave3.ContinuousGravelLips, LipPts);
                    LipPts.Reset();
                    continue;
                }
                LipPts.Add(SpaRoadOffsetSurface(Survey, Row, double(Z.Side) * GravelEdge, -1.5));
            }
            if (LipPts.Num() >= 2) AppendContinuousGravelRetainingLip(Wave3.ContinuousGravelLips, LipPts);
        }
    }

    // -----------------------------------------------------------------------
    // 6. Spa Race-Day Giant LED BigScreens (SM_SpaBigScreen)
    // -----------------------------------------------------------------------
    struct FSpaScreenSpec { double StationM; int32 Side; double BackFromWallCm; double YawBiasDeg; };
    static constexpr FSpaScreenSpec ScreenSpecs[] = {
        { 325.0, -1, 580.0, -24.0}, // La Source hairpin spectator view
        { 985.0, +1, 620.0, +28.0}, // Raidillon crest opposite Eau Rouge stand
        {2210.0, -1, 640.0, -22.0}, // Les Combes end of Kemmel Straight
        {2895.0, -1, 660.0, -26.0}, // Bruxelles / Rivage hairpin
        {3765.0, +1, 720.0, +26.0}, // Pouhon double-apex outer amphitheater
        {4885.0, -1, 640.0, -22.0}, // Campus / Stavelot sweep
        {6050.0, +1, 680.0, +24.0}, // Blanchimont high-speed exit
        {6690.0, -1, 560.0, -22.0}, // Bus Stop Chicane stadium view
    };
    for (const FSpaScreenSpec& S : ScreenSpecs)
    {
        const int32 Row = Survey.SampleIndex(WrapStationCm(S.StationM));
        const double Wall = Survey.Wall(Row, S.Side > 0 ? 1 : 0);
        FVector Pos = SpaRoadOffsetSurface(Survey, Row, double(S.Side) * (Wall + S.BackFromWallCm), -20.0);
        // Seat concrete pedestal flush into the sculpted P2 Ardennes embankment / swale rim
        Pos.Z = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 28.0;
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw + S.YawBiasDeg;
        BigScreens.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1400.0});
    }

    // -----------------------------------------------------------------------
    // 7. Iconic Spa-Francorchamps Architectural Landmarks (Strictly Behind Barriers!)
    //    Mesh convention: FRONT faces +Y in UE!
    //      - Left side (-1): Yaw = TrackYaw (so +Y faces right, toward track)
    //      - Right side (+1): Yaw = TrackYaw + 180 (so +Y faces left, toward track)
    // -----------------------------------------------------------------------
    auto PlaceLandmark = [&](double StationM, int32 Side, double BackFromWallCm, double ExtraYawDeg,
                             double ZOffsetCm, double ExclRadiusCm, TArray<FTransform>& Dest,
                             FVector Scale = FVector::OneVector)
    {
        const int32 Row = Survey.SampleIndex(WrapStationCm(StationM));
        const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
        const FVector Base = SpaRoadOffsetSurface(Survey, Row, double(Side) * (Wall + BackFromWallCm), 0.0);
        const double TerrainZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
        // Anchor seamlessly to the higher of road-projected Z or actual P2 Ardennes hillside Z
        const double AnchorZ = FMath::Max(Base.Z, TerrainZ) + ZOffsetCm;
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (Side > 0 ? 180.0 : 0.0) + ExtraYawDeg;
        Dest.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, AnchorZ), Scale);
        ForestExclusions.Add({FVector2D(Base.X, Base.Y), ExclRadiusCm});
    };

    // (a) Iconic Eau Rouge / Raidillon Steep Hillside Grandstand overlooking the valley climb!
    PlaceLandmark( 925.0, -1, 1850.0,  -4.0,  -45.0, 7200.0, EauRougeStands, FVector(1.05, 1.0, 1.05));
    // (b) Main Straight Covered Grandstands opposite F1 Pits (left of S/F straight)
    PlaceLandmark(6905.0, -1, 1420.0,   0.0,  -30.0, 5600.0, MainStands);
    PlaceLandmark(6990.0, -1, 1420.0,   0.0,  -30.0, 5600.0, MainStands);
    // (c) La Source Outer Hairpin Covered Grandstand
    PlaceLandmark( 285.0, -1, 1580.0, -10.0,  -35.0, 5400.0, MainStands, FVector(1.05, 1.0, 1.0));
    // (d) Modern F1 Pit Complex & Paddock Buildings (right side of S/F straight)
    PlaceLandmark(6895.0, +1, 2250.0,   0.0,  -30.0, 6200.0, F1Pits);
    PlaceLandmark(6992.0, +1, 2250.0,   0.0,  -30.0, 6200.0, F1Pits);
    // (e) Iconic Spa Race Control & Timing Tower beside Start/Finish line
    PlaceLandmark(  48.0, +1, 2050.0,   0.0,  -30.0, 3200.0, ControlTowers);
    // (f) Classic Red-Roofed Historic Belgian Endurance Pit Complex (descending La Source -> Eau Rouge)
    PlaceLandmark( 488.0, +1, 2080.0,   0.0,  -55.0, 5600.0, EndurancePits);
    PlaceLandmark( 602.0, +1, 2080.0,   0.0,  -55.0, 5600.0, EndurancePits);

    // Track 3.0 Wave 2: Iconic Spa Ardennes Chalets, Paddock/Uniroyal Towers, Hillside Grandstands,
    // FIA Pedestrian Footbridges (>= 620 cm clearance) & Dusk Stadium Floodlight Masts!
    PlaceLandmark(1045.0, -1, 2180.0,  -8.0,  -45.0, 3200.0, Wave3.SpaEauRougeChalets);
    PlaceLandmark( 640.0, -1, 2150.0,  +6.0,  -45.0, 3200.0, Wave3.SpaEauRougeChalets);
    PlaceLandmark(6940.0, +1, 3300.0,   0.0,  -30.0, 2600.0, Wave3.SpaPaddockTowers);
    PlaceLandmark( 955.0, +1, 2650.0,   0.0,  -45.0, 2600.0, Wave3.SpaPaddockTowers);
    // Additional Spa spectator hillside grandstands at Kemmel, Pouhon amphitheater & Bus Stop
    PlaceLandmark(1460.0, -1, 1780.0,   0.0,  -45.0, 5400.0, MainStands);
    PlaceLandmark(3810.0, +1, 1980.0,  +8.0,  -55.0, 5400.0, MainStands);
    PlaceLandmark(6640.0, -1, 1680.0,  -6.0,  -40.0, 5400.0, MainStands);
    // 3 FIA Truss Pedestrian Footbridges across Kemmel, Bruxelles-Pouhon & Blanchimont (Z_soffit=665 cm)
    for (double BrStM : {1620.0, 3360.0, 5640.0})
    {
        const int32 Row = Survey.SampleIndex(WrapStationCm(BrStM));
        const double WallL = Survey.Wall(Row, 0);
        const double WallR = Survey.Wall(Row, 1);
        const double MidLat = 0.5 * (WallR - WallL);
        const double ScaleY = FMath::Max(1.0, (WallL + WallR + 380.0) / 3160.0);
        const FVector Base = SpaRoadOffsetSurface(Survey, Row, MidLat, 0.0);
        Wave3.PedestrianBridges.Emplace(
            FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0),
            Base, FVector(1.0, ScaleY, 1.0));
        ForestExclusions.Add({FVector2D(Base.X, Base.Y), 2400.0});
    }
    // Dusk-reactive stadium LED floodlight masts (0 dynamic UE lights; driven by MPC_TrackVenueLighting)
    // Placed along F1/Endurance pits & Bus Stop (keeps iconic Eau Rouge valley sightline unobstructed!)
    for (const TPair<double, int32>& FM : TArray<TPair<double, int32>>{
        {6860.0, +1}, {6940.0, +1}, {40.0, +1}, {460.0, +1}, {580.0, +1}, {6660.0, -1}})
    {
        PlaceLandmark(FM.Key, FM.Value, 920.0, 0.0, -25.0, 1200.0, Wave3.FloodlightMasts);
    }

    // -----------------------------------------------------------------------
    // 7a. Track 1.0 Wave 2: Eau Rouge / Raidillon 3D Stratified Ardennes Shale Cliff,
    //     Slope-Foot Gabion Stone Retaining Wall, Hillside Drainage Stairs & Seated Spectators!
    //     (Pure visual Nanite ISMs strictly behind barriers -> zero physics/AI impact!)
    // -----------------------------------------------------------------------
    {
        // 1. Eau Rouge / Raidillon Right-Side (+1) Steep Ardennes Devonian Shale Cliff & Gabion Wall (St=675..1125 m)
        FRandomStream CliffRng(700488);
        // Slope-foot galvanized wire-mesh gabion stone retaining wall hugging base of the Raidillon cut
        for (double StM = 695.0; StM <= 1095.0; StM += 5.95)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, +(Wall + 295.0), 0.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + 180.0;
            GabionWalls.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Pos.X, Pos.Y, FMath::Min(Pos.Z, TerZ) - 18.0), FVector::OneVector);
        }

        // Layered 3D Nanite Devonian shale rock cliff walls rising behind the gabion wall (eliminates 'play-doh slope'!)
        int32 CliffSeq = 0;
        for (double StM = 682.0; StM <= 1122.0; StM += 15.5)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + 180.0 + CliffRng.FRandRange(-8.0, 8.0);
            // Lower prominent rock outcrop tier directly above gabion wall
            {
                const FVector Base = SpaRoadOffsetSurface(Survey, Row, +(Wall + 560.0 + CliffRng.FRandRange(-45.0, 55.0)), 0.0);
                const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
                const double Sc = CliffRng.FRandRange(0.92, 1.18);
                ShaleOutcrops.Emplace(FRotator(CliffRng.FRandRange(-4.0, 4.0), Yaw, CliffRng.FRandRange(-3.0, 3.0)),
                                      FVector(Base.X, Base.Y, TerZ - 140.0), FVector(Sc, Sc, Sc * CliffRng.FRandRange(0.90, 1.15)));
            }
            // Towering main stratified cliff face climbing the 16 m Raidillon cutting
            {
                const FVector Base = SpaRoadOffsetSurface(Survey, Row, +(Wall + 820.0 + CliffRng.FRandRange(-70.0, 90.0)), 0.0);
                const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
                const double ScXY = CliffRng.FRandRange(1.04, 1.28);
                const double ScZ = CliffRng.FRandRange(0.98, 1.22);
                const FTransform Xf(FRotator(CliffRng.FRandRange(-2.5, 2.5), Yaw, CliffRng.FRandRange(-2.5, 2.5)),
                                    FVector(Base.X, Base.Y, TerZ - 110.0), FVector(ScXY, ScXY, ScZ));
                if ((CliffSeq++ % 2) == 0) ShaleCliffsA.Add(Xf);
                else ShaleCliffsB.Add(Xf);
            }
        }
        // Left-side (-1) Raidillon crest exit rock outcrops framing the brow past Eau Rouge stand (St=1015..1145 m)
        for (double StM = 1015.0; StM <= 1145.0; StM += 17.0)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 0);
            const FVector Base = SpaRoadOffsetSurface(Survey, Row, -(Wall + 680.0), 0.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + CliffRng.FRandRange(-10.0, 10.0);
            ShaleOutcrops.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, TerZ - 140.0), FVector(1.08, 1.05, 1.05));
        }

        // Track 3.0 Wave 2: Extend 3D Ardennes Devonian Shale rock outcrops strictly along steep
        // hillside cuttings (verified slope > 18% so outcrops hug natural cuts with zero flat-ground rock fins!)
        struct FSpaRockRun { double StartM, EndM; int32 Side; double BackCm; double StepM; };
        static constexpr FSpaRockRun ExtraRockRuns[] = {
            {1220.0, 1480.0, +1, 860.0, 24.0 }, // Kemmel right cutting
            {2800.0, 3040.0, -1, 840.0, 24.0 }, // Bruxelles outer rock bank
            {3280.0, 3440.0, +1, 780.0, 22.0 }, // Speaker's Corner / No Name cutting
        };
        for (const FSpaRockRun& RR : ExtraRockRuns)
        {
            const int32 SideIdx = (RR.Side > 0) ? 1 : 0;
            for (double StM = RR.StartM; StM <= RR.EndM; StM += RR.StepM)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const double Wall = Survey.Wall(Row, SideIdx);
                const FVector Base = SpaRoadOffsetSurface(Survey, Row, double(RR.Side) * (Wall + RR.BackCm), 0.0);
                if (SpaMask.SampleFlags(Base.X, Base.Y) != 0u) continue;
                const FVector BackProbe = SpaRoadOffsetSurface(Survey, Row, double(RR.Side) * (Wall + RR.BackCm + 500.0), 0.0);
                const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
                const double BackZ = EvalTerrainZCm(Survey, TerrainEval, BackProbe.X, BackProbe.Y, BackProbe.Z);
                if (BackZ - TerZ < 95.0) continue; // Only seat rock outcrops where hillside rises steeply behind!
                const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (RR.Side > 0 ? 180.0 : 0.0) + CliffRng.FRandRange(-9.0, 9.0);
                const double Sc = CliffRng.FRandRange(0.90, 1.12);
                ShaleOutcrops.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, TerZ - 160.0), FVector(Sc, Sc, Sc * 0.85));
            }
        }

        // Track 1.1 Wave 1: Eau Rouge / Raidillon Seam Closure —
        // (1) Right shale cliff top-rim & flank heather/bracken/shrub transition skirts pressing down the rock-to-meadow seam!
        for (double StM = 678.0; StM <= 1128.0; StM += 5.2)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + 180.0 + CliffRng.FRandRange(-14.0, 14.0);
            // Upper cliff rim transition skirt (covers where smooth shale cliff meets bright green meadow crest!)
            const FVector RimPos = SpaRoadOffsetSurface(Survey, Row, +(Wall + 1260.0 + CliffRng.FRandRange(-120.0, 140.0)), 0.0);
            const double RimZ = EvalTerrainZCm(Survey, TerrainEval, RimPos.X, RimPos.Y, RimPos.Z);
            const double RimS = CliffRng.FRandRange(1.05, 1.38);
            Wave3.UnderstorySlopeSkirt.Emplace(
                FRotator(CliffRng.FRandRange(-8.0, 8.0), Yaw, CliffRng.FRandRange(-8.0, 8.0)),
                FVector(RimPos.X, RimPos.Y, RimZ - 14.0),
                FVector(RimS, RimS * 1.15, CliffRng.FRandRange(0.95, 1.32)));
            // Second staggered upper meadow brush band
            if (CliffRng.FRand() < 0.72f)
            {
                const FVector UpperPos = SpaRoadOffsetSurface(Survey, Row, +(Wall + 1620.0 + CliffRng.FRandRange(-140.0, 160.0)), 0.0);
                const double UpperZ = EvalTerrainZCm(Survey, TerrainEval, UpperPos.X, UpperPos.Y, UpperPos.Z);
                Wave3.UnderstoryClusterB.Emplace(
                    FRotator(0.0, CliffRng.FRandRange(0.0, 360.0), 0.0),
                    FVector(UpperPos.X, UpperPos.Y, UpperZ - 10.0),
                    FVector(CliffRng.FRandRange(1.05, 1.42)));
            }
        }
        // Right cliff lower flanks (entry St=668..700 m & crest exit St=1100..1150 m)
        for (double StM : {668.0, 678.0, 688.0, 698.0, 1104.0, 1116.0, 1128.0, 1140.0, 1152.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            for (double ExtraLat : {520.0, 880.0})
            {
                const FVector P = SpaRoadOffsetSurface(Survey, Row, +(Wall + ExtraLat), 0.0);
                const double Z = EvalTerrainZCm(Survey, TerrainEval, P.X, P.Y, P.Z);
                Wave3.UnderstorySlopeSkirt.Emplace(
                    FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw + 180.0, 0.0),
                    FVector(P.X, P.Y, Z - 10.0), FVector(1.18, 1.15, 1.12));
            }
        }

        // (2) Left-side (-1) Eau Rouge low stepped retaining wall, podium base shrubs & bare-slope brush transition!
        for (double StM = 772.0; StM <= 858.0; StM += 7.9)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 0);
            const FVector Base = SpaRoadOffsetSurface(Survey, Row, -(Wall + 340.0), 0.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            LeftSlopeWalls.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, TerZ - 26.0), FVector::OneVector);
        }
        for (double StM = 986.0; StM <= 1068.0; StM += 7.9)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 0);
            const FVector Base = SpaRoadOffsetSurface(Survey, Row, -(Wall + 380.0), 0.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            LeftSlopeWalls.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, TerZ - 26.0), FVector::OneVector);
        }
        // Shrub & bracken transition along foot of the 98 m Eau Rouge stand podium + left green hillside!
        for (double StM = 765.0; StM <= 1085.0; StM += 5.4)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + CliffRng.FRandRange(-15.0, 15.0);
            const bool bStandFront = (StM >= 862.0 && StM <= 988.0);
            const double FootLat = bStandFront ? (Wall + 820.0) : (Wall + 680.0);
            const FVector P = SpaRoadOffsetSurface(Survey, Row, -FootLat, 0.0);
            const double Z = EvalTerrainZCm(Survey, TerrainEval, P.X, P.Y, P.Z);
            Wave3.UnderstorySlopeSkirt.Emplace(FRotator(0.0, Yaw, 0.0), FVector(P.X, P.Y, Z - 12.0), FVector(1.15, 1.10, 1.18));
            if (!bStandFront)
            {
                const FVector P2 = SpaRoadOffsetSurface(Survey, Row, -(Wall + 1280.0 + CliffRng.FRandRange(-120.0, 160.0)), 0.0);
                const double Z2 = EvalTerrainZCm(Survey, TerrainEval, P2.X, P2.Y, P2.Z);
                Wave3.UnderstoryClusterB.Emplace(FRotator(0.0, CliffRng.FRandRange(0.0, 360.0), 0.0),
                    FVector(P2.X, P2.Y, Z2 - 10.0), FVector(CliffRng.FRandRange(1.05, 1.38)));
            }
        }
        // Left-side upper Raidillon hilltop conifers framing behind Eau Rouge stand (properly seated on TerZ - 55
        // and gated through general footprint-aware corridor clearance so zero tree passes bypass clearance checks).
        {
            const UStaticMesh* HilltopSpruceMesh = LoadObject<UStaticMesh>(
                nullptr, TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Tall.SM_HybridSpruce_Tall"));
            double HilltopSpruceHalfXCm = TrackSceneryMetrics::HybridConiferFallbackHalfRadiusCm;
            double HilltopSpruceHalfYCm = TrackSceneryMetrics::HybridConiferFallbackHalfRadiusCm;
            if (HilltopSpruceMesh)
            {
                const FBox B = ComputeExactStaticMeshLocalBounds(HilltopSpruceMesh);
                HilltopSpruceHalfXCm = FMath::Max(FMath::Abs(B.Min.X), FMath::Abs(B.Max.X));
                HilltopSpruceHalfYCm = FMath::Max(FMath::Abs(B.Min.Y), FMath::Abs(B.Max.Y));
            }
            for (double StM = 785.0; StM <= 1055.0; StM += 18.0)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const double Wall = Survey.Wall(Row, 0);
                for (double OffBack : {3400.0, 4400.0})
                {
                    const FVector P = SpaRoadOffsetSurface(Survey, Row, -(Wall + OffBack + CliffRng.FRandRange(-240.0, 240.0)), 0.0);
                    const double Z = EvalTerrainZCm(Survey, TerrainEval, P.X, P.Y, P.Z);
                    const double ScZ = CliffRng.FRandRange(1.25, 1.85);
                    const double ScXY = ScZ * 1.08;
                    const double TreeYaw = CliffRng.FRandRange(0.0, 360.0);
                    if (!IsFootprintClearOfCircuitCorridor(
                            Survey, FVector2D(P.X, P.Y), TreeYaw,
                            HilltopSpruceHalfXCm * ScXY, HilltopSpruceHalfYCm * ScXY,
                            TrackSceneryMetrics::SpaHilltopConiferMinWallClearanceCm, &SpaMask))
                    {
                        continue;
                    }
                    MidSpruce.Emplace(FRotator(0.0, TreeYaw, 0.0),
                        FVector(P.X, P.Y, Z - 55.0), FVector(ScXY, ScXY, ScZ));
                }
            }
        }

        // 3 Hillside stormwater cascade drainage channels & maintenance inspection staircases climbing Raidillon face!
        for (double StM : {765.0, 895.0, 1025.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Base = SpaRoadOffsetSurface(Survey, Row, +(Wall + 335.0), 0.0);
            const double TerZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + 180.0;
            SlopeDrainStairs.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, FMath::Min(Base.Z, TerZ) - 10.0), FVector::OneVector);
        }

        // Track 3.0 Wave 2: 3D W-Beam Armco guardrails along signature Spa bends (Eau Rouge, Kemmel,
        // Les Combes, Pouhon, Sector 2 Campus/Stavelot & Bus Stop) seated flush proud of backing wall!
        struct FSpaArmcoSpan { double StartM, EndM; int32 SideMask; };
        static constexpr FSpaArmcoSpan ArmcoSpans[] = {
            { 720.0, 1080.0, 3 }, // Eau Rouge / Raidillon both sides
            {1120.0, 1980.0, 3 }, // Kemmel Straight
            {2140.0, 2480.0, 3 }, // Les Combes
            {3540.0, 3920.0, 3 }, // Pouhon
            {4420.0, 5120.0, 3 }, // Sector 2 Fagnes -> Campus -> Stavelot (replaces bare flat Armco back!)
            {6540.0, 6780.0, 3 }, // Bus Stop Chicane
        };
        for (const FSpaArmcoSpan& Sp : ArmcoSpans)
        {
            for (double StM = Sp.StartM; StM <= Sp.EndM; StM += 4.0)
            {
                const int32 R0 = Survey.SampleIndex(WrapStationCm(StM - 2.0));
                const int32 R1 = Survey.SampleIndex(WrapStationCm(StM + 2.0));
                const int32 RM = Survey.SampleIndex(WrapStationCm(StM));
                for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
                {
                    if ((Sp.SideMask & (1 << SideIdx)) == 0) continue;
                    const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                    const double Lat = double(SideSign) * (Survey.Wall(RM, SideIdx) + 6.5);
                    const FVector P0 = SpaRoadOffsetSurface(Survey, R0, Lat, 0.0);
                    const FVector P1 = SpaRoadOffsetSurface(Survey, R1, Lat, 0.0);
                    const FVector Mid = 0.5 * (P0 + P1);
                    const FRotator DirRot = (P1 - P0).GetSafeNormal().Rotation();
                    const double Yaw = DirRot.Yaw + (SideSign > 0 ? 180.0 : 0.0);
                    const double Pitch = (SideSign > 0) ? -DirRot.Pitch : DirRot.Pitch;
                    SpaArmcoWBeams.Emplace(FRotator(FMath::Clamp(Pitch, -14.0, 14.0), Yaw, 0.0), Mid, FVector::OneVector);
                }
            }
        }

        // 2. Low-Overhead Seated Belgian Spectator Clusters (bCastShadow=false) across Eau Rouge, Main & La Source Stands!
        auto PopulateSpaStandCrowd = [&](const TArray<FTransform>& Stands,
                                         const TArray<TPair<double, double>>& Bays,
                                         int32 NumRows, double ObjY0, double ObjRowDy,
                                         double Z0, double RowDz)
        {
            for (const FTransform& SXf : Stands)
            {
                for (int32 r = 0; r < NumRows; ++r)
                {
                    // UE OBJ import flips Y -> local UE Y = -(ObjY)
                    const double LocalUeY = -(ObjY0 + double(r) * ObjRowDy);
                    const double LocalZ = Z0 + double(r) * RowDz + 16.0;
                    for (const TPair<double, double>& Bay : Bays)
                    {
                        for (double lx = Bay.Key + 290.0; lx <= Bay.Value - 290.0; lx += 540.0)
                        {
                            const FVector WorldPos = SXf.TransformPosition(FVector(lx, LocalUeY, LocalZ));
                            SpaSpectators.Emplace(SXf.GetRotation(), WorldPos, FVector::OneVector);
                        }
                    }
                }
            }
        };
        PopulateSpaStandCrowd(
            EauRougeStands,
            { {-4740.0, -3910.0}, {-3690.0, -2010.0}, {-1790.0, -110.0}, {+110.0, +1790.0}, {+2010.0, +3690.0}, {+3910.0, +4740.0} },
            14, -680.0, 112.0, 330.0, 62.0);
        PopulateSpaStandCrowd(
            MainStands,
            { {-3640.0, -2500.0}, {-2300.0, -900.0}, {-700.0, +700.0}, {+900.0, +2300.0}, {+2500.0, +3640.0} },
            11, -610.0, 108.0, 240.0, 52.0);
    }

    // -----------------------------------------------------------------------
    // 7b. Wave 2B FIA-Authentic Trackside Recovery Bays, Marshal Huts & Paddock Props!
    //     Strictly outside racing/runoff barriers (NoCollision Nanite ISMs + ForestExclusions).
    // -----------------------------------------------------------------------
    {
        auto PlaceSpaOperational = [&](double StationM, int32 Side, double BackFromWallCm, double ExtraYawDeg,
                                       double ExclRadiusCm, TArray<FTransform>& Dest)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StationM));
            const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
            const FVector Base = SpaRoadOffsetSurface(Survey, Row, double(Side) * (Wall + BackFromWallCm), 0.0);
            if (SpaMask.SampleFlags(Base.X, Base.Y) != 0u) return;
            const double TerrainZ = EvalTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + ExtraYawDeg;
            Dest.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, TerrainZ - 12.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), ExclRadiusCm});
        };

        // FIA Recovery Bays (0 = Telehandler Crane, 1 = Flatbed Recovery Truck, 2 = Medical Intervention Van)
        struct FSpaRecoverySpec { double StationM; int32 Side; double BackCm; double YawDeg; int32 Kind; };
        static constexpr FSpaRecoverySpec SpaRecoveryBays[] = {
            { 155.0, +1, 1350.0,  172.0, 2 }, // F1 Pit Exit FIA medical intervention van
            { 334.0, -1, 1040.0,   18.0, 0 }, // La Source outer recovery telehandler crane (clear of La Source grandstand)
            { 308.0, -1, 1020.0,   -8.0, 1 }, // La Source outer flatbed recovery truck
            { 765.0, +1, 1180.0,  165.0, 2 }, // Eau Rouge bottom FIA medical intervention van
            { 890.0, +1, 1150.0,  155.0, 0 }, // Raidillon right recovery telehandler crane
            {2205.0, -1, 1120.0,   20.0, 0 }, // Les Combes end-of-Kemmel recovery crane
            {2238.0, -1, 1160.0,   -6.0, 1 }, // Les Combes flatbed recovery truck
            {2845.0, -1, 1120.0,   15.0, 0 }, // Bruxelles / Rivage hairpin recovery crane
            {3695.0, +1, 1180.0,  160.0, 0 }, // Pouhon outer amphitheater recovery crane
            {3735.0, +1, 1200.0,  175.0, 1 }, // Pouhon flatbed recovery truck
            {3772.0, +1, 1200.0,  168.0, 2 }, // Pouhon FIA medical intervention van
            {4865.0, -1, 1140.0,   22.0, 0 }, // Stavelot recovery telehandler crane
            {5980.0, +1, 1180.0,  170.0, 1 }, // Blanchimont flatbed recovery truck
            {6655.0, -1, 1060.0,   18.0, 0 }, // Bus Stop chicane recovery crane
            {6688.0, -1, 1100.0,   -6.0, 1 }, // Bus Stop flatbed recovery truck
            {6722.0, -1, 1100.0,   10.0, 2 }, // Bus Stop FIA medical van
        };
        for (const FSpaRecoverySpec& R : SpaRecoveryBays)
        {
            if (R.Kind == 0) PlaceSpaOperational(R.StationM, R.Side, R.BackCm, R.YawDeg, 1300.0, RecoveryTelehandlers);
            else if (R.Kind == 1) PlaceSpaOperational(R.StationM, R.Side, R.BackCm, R.YawDeg, 1200.0, RecoveryFlatbeds);
            else PlaceSpaOperational(R.StationM, R.Side, R.BackCm, R.YawDeg, 1200.0, MedicalVans);
        }

        // 8 Realistic Corrugated/Glass-Mullioned FIA Marshal Huts behind Spa outer barriers
        // (Track 3.0 Wave 0: removed duplicate 4340 m & 4920 m entries that collided 1 m from Wave3.FiaMarshalPosts!)
        struct FSpaMarshalHutSpec { double StationM; int32 Side; };
        static constexpr FSpaMarshalHutSpec SpaHuts[] = {
            { 255.0, -1 }, { 960.0, +1 }, {1620.0, -1 }, {2165.0, -1 }, {2560.0, +1 },
            {2890.0, -1 }, {3640.0, +1 }, {6615.0, -1 },
        };
        for (const FSpaMarshalHutSpec& H : SpaHuts)
        {
            PlaceSpaOperational(H.StationM, H.Side, 460.0, H.Side > 0 ? 180.0 : 0.0, 900.0, MarshalHuts);
        }

        // F1 & Endurance Paddock Race Transporters, Creased Hospitality Tents, Stacked Tyre Racks
        // & Track 1.1 Wave 1 Modular 2-Story FIA Team Hospitality Units!
        for (double StM : {6848.0, 6878.0, 6908.0, 6938.0, 6968.0, 6998.0, 28.0, 62.0})
        {
            PlaceSpaOperational(StM, +1, 3780.0, 90.0, 1500.0, RaceTransporters);
            PlaceSpaOperational(StM + 8.0, +1, 3180.0, 0.0, 500.0, TyreRacks);
        }
        for (double StM : {6862.0, 6916.0, 6970.0, 18.0, 88.0, 488.0, 565.0})
        {
            PlaceSpaOperational(StM, +1, 4650.0, 0.0, 1400.0, HospitalityTents);
        }
        // Modular 2-story Team Hospitality / Logistics units adding authentic GP paddock skyline depth!
        int32 HospSeq = 0;
        for (double StM : {6860.0, 6896.0, 6932.0, 6968.0, 10.0, 48.0, 485.0, 545.0, 595.0})
        {
            if ((HospSeq++ % 2) == 0) PlaceSpaOperational(StM, +1, 5650.0, 180.0, 1600.0, Wave3.PaddockHospitalityA);
            else PlaceSpaOperational(StM, +1, 5650.0, 180.0, 1600.0, Wave3.PaddockHospitalityB);
        }
        for (double StM : {465.0, 515.0, 565.0, 615.0})
        {
            PlaceSpaOperational(StM, +1, 3450.0, 90.0, 1400.0, RaceTransporters);
        }
    }

    // Keep Eau Rouge / Raidillon valley sightline & Main Straight / F1 Paddock plaza cleanly OPEN!
    for (double OpenM : {760.0, 815.0, 870.0, 925.0, 980.0})
    {
        const int32 R = Survey.SampleIndex(WrapStationCm(OpenM));
        const FVector P = Survey.Line[R];
        ForestExclusions.Add({FVector2D(P.X, P.Y), 5800.0});
    }
    for (double PaddockM : {6760.0, 6820.0, 6880.0, 6940.0, 0.0, 60.0, 120.0})
    {
        const int32 R = Survey.SampleIndex(WrapStationCm(PaddockM));
        const FVector P = Survey.Line[R];
        ForestExclusions.Add({FVector2D(P.X, P.Y), 6400.0});
    }

    // -----------------------------------------------------------------------
    // 8. Wave 2C Dense Ardennes 3D Conifer Forest Belts, Wide Spreading Understory
    //    & 4-Tree Fused Outer Hillside Canopy Clusters (ZERO legacy opaque procedural trees!)
    //    Respects authentic Spa sightlines:
    //      - Open valley at Eau Rouge / Raidillon & paddock complexes
    //      - Thick, dark, continuous Norway Spruce & Scots Pine walls along Kemmel Straight,
    //        Les Combes, Malmedy, Bruxelles, Pouhon hillside, Fagnes, Stavelot & Blanchimont!
    // -----------------------------------------------------------------------
    {
        FRandomStream Rng(70042026);
        constexpr double CellCm = 860.0;        // 8.6 m spatial thinning for dense trackside conifer walls
        constexpr double ClusterCellCm = 1650.0; // 16.5 m spatial thinning for 4-tree fused outer hillside clusters
        TSet<FIntPoint> Occupied;
        TSet<FIntPoint> OccupiedClusters;
        Occupied.Reserve(7000);
        OccupiedClusters.Reserve(3500);

        auto IsClearForTree = [&](double X, double Y, double MinBorderM, double MinBarrierM) -> bool
        {
            const uint8 F = SpaMask.SampleFlags(X, Y);
            if (F != 0u) return false;
            if (SpaMask.BorderDistM(X, Y) < MinBorderM) return false;
            if (SpaMask.BarrierDistM(X, Y) < MinBarrierM) return false;
            for (const FSpaExclusionBox& E : ForestExclusions)
            {
                const double D2 = FMath::Square(X - E.CenterCm.X) + FMath::Square(Y - E.CenterCm.Y);
                if (D2 < FMath::Square(E.RadiusCm)) return false;
            }
            return true;
        };

        auto TryPlantConifer = [&](double X, double Y, double HeightCm, bool bCastShadow, bool bTryShrub)
        {
            bool bCov = false;
            const double FallbackM = Survey.FallbackHeightM(X, Y, bCov);
            if (!bCov) return;
            const double BorderM = SpaMask.BorderDistM(X, Y);
            // Wave 2 Hybrid C+B tiering: Near (<= 75 m shadow) & Mid (75..135 m shadowless) use Dual-Layer
            // Hybrid Hero Conifers/Birches; Far (> 135 m) uses 100%-opaque 4-tree fused Ardennes Far Groves!
            const bool bUseSingleTree = bCastShadow || (BorderM < 135.0);
            if (bUseSingleTree)
            {
                const FIntPoint Key(FMath::FloorToInt32(X / CellCm), FMath::FloorToInt32(Y / CellCm));
                if (Occupied.Contains(Key)) return;
                Occupied.Add(Key);
            }
            else
            {
                const FIntPoint CKey(FMath::FloorToInt32(X / ClusterCellCm), FMath::FloorToInt32(Y / ClusterCellCm));
                if (OccupiedClusters.Contains(CKey)) return;
                OccupiedClusters.Add(CKey);
            }
            const double GroundCm = EvalTerrainZCm(Survey, TerrainEval, X, Y, FallbackM * 100.0);

            const double ScaleZ = HeightCm / 1000.0;
            const double ScaleXY = ScaleZ * Rng.FRandRange(0.92, 1.20);
            const FRotator Rot(Rng.FRandRange(-2.2, 2.2), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.2, 2.2));
            // Embed root 55 cm into sculpted P2 Ardennes hillsides so steep 40+ deg cuttings never show floating trunks
            const FVector Loc(X, Y, GroundCm - 55.0);
            const float SpeciesRoll = Rng.FRand();
            if (bCastShadow)
            {
                if (SpeciesRoll < 0.12f) NearBirch.Emplace(Rot, Loc, FVector(ScaleXY * 0.90, ScaleXY * 0.90, ScaleZ * 0.92));
                else if (SpeciesRoll < 0.36f) NearPine.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                else if (SpeciesRoll < 0.68f) NearSpruce.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                else NearSpruceBroad.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
            }
            else if (bUseSingleTree)
            {
                if (SpeciesRoll < 0.10f) MidBirch.Emplace(Rot, Loc, FVector(ScaleXY * 0.90, ScaleXY * 0.90, ScaleZ * 0.92));
                else if (SpeciesRoll < 0.34f) MidPine.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                else if (SpeciesRoll < 0.68f) MidSpruce.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                else MidSpruceBroad.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
            }
            else
            {
                // Wave 2 Distant (> 135 m) 4-tree fused 100%-OPAQUE Ardennes Conifer Far Groves
                // (replaces legacy masked SM_BotanicalConiferCluster_Ardennes -> major NaniteVisBuffer win!)
                const double CScaleZ = HeightCm / 1200.0;
                const double CScaleXY = CScaleZ * Rng.FRandRange(0.94, 1.18);
                const FTransform GroveXf(FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0), Loc, FVector(CScaleXY, CScaleXY, CScaleZ));
                if (SpeciesRoll < 0.26f) FarPineClusters.Add(GroveXf);
                else FarClusters.Add(GroveXf);
            }

            // Wave 2 Multi-story woodland-edge Hybrid EdgeSapling understory along near-track conifer corridors
            // (<= 60 m, bCastShadow=false, tightened 180..280 m cull)
            if (bTryShrub && BorderM < 60.0 && EdgeSaplings.Num() < 850 && Rng.FRand() < 0.56f)
            {
                const double Ang = Rng.FRandRange(0.0, UE_DOUBLE_TWO_PI);
                const double Dist = Rng.FRandRange(160.0, 390.0);
                const double SX = X + FMath::Cos(Ang) * Dist;
                const double SY = Y + FMath::Sin(Ang) * Dist;
                if (IsClearForTree(SX, SY, 7.5, 5.5))
                {
                    bool bSCov = false;
                    const double SM = Survey.FallbackHeightM(SX, SY, bSCov);
                    if (bSCov)
                    {
                        const double SGroundCm = EvalTerrainZCm(Survey, TerrainEval, SX, SY, SM * 100.0);
                        const double ScZ = Rng.FRandRange(0.70, 1.16);
                        const double ScXY = ScZ * Rng.FRandRange(0.92, 1.18);
                        EdgeSaplings.Emplace(
                            FRotator(Rng.FRandRange(-2.5, 2.5), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.5, 2.5)),
                            FVector(SX, SY, SGroundCm - 24.0),
                            FVector(ScXY, ScXY, ScZ));
                    }
                }
            }

            // Cluster wide spreading woodland bushes + Track 1.0 Wave 3 zero-WPO 3D Ardennes forest understory
            // (ferns, low undergrowth shrubs & pine-needle leaf-litter duff) around near-track conifer bases!
            if (bTryShrub && Rng.FRand() < 0.72)
            {
                const int32 BushCount = (Rng.FRand() < 0.45) ? 2 : 1;
                for (int32 Bi = 0; Bi < BushCount; ++Bi)
                {
                    const double Ang = Rng.FRandRange(0.0, UE_DOUBLE_TWO_PI);
                    const double Dist = Rng.FRandRange(110.0, 310.0);
                    const double SX = X + FMath::Cos(Ang) * Dist;
                    const double SY = Y + FMath::Sin(Ang) * Dist;
                    if (IsClearForTree(SX, SY, 6.2, 4.5))
                    {
                        bool bSCov = false;
                        const double SM = Survey.FallbackHeightM(SX, SY, bSCov);
                        if (bSCov)
                        {
                            const double SGroundCm = EvalTerrainZCm(Survey, TerrainEval, SX, SY, SM * 100.0);
                            const double SS = Rng.FRandRange(0.85, 1.38);
                            Shrubs.Emplace(FRotator(Rng.FRandRange(-3.0, 3.0), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-3.0, 3.0)),
                                           FVector(SX, SY, SGroundCm - 18.0),
                                           FVector(SS, SS, SS * Rng.FRandRange(0.82, 1.18)));
                        }
                    }
                }
            }
            // Track 1.1 Wave 1: Offline-merged 4-5 m composite woodland-edge clusters (~65% fewer instances!)
            // Placed strictly at exposed near-track conifer bases (BorderM < 64 m) -> recovers NaniteVisBuffer!
            if (bUseSingleTree && BorderM < 64.0)
            {
                const int32 TotalClusters = Wave3.UnderstoryClusterA.Num()
                    + Wave3.UnderstoryClusterB.Num() + Wave3.UnderstoryClusterC.Num();
                if (TotalClusters < 3100 && Rng.FRand() < 0.78f)
                {
                    const double CS = Rng.FRandRange(0.92, 1.32);
                    const FTransform CXf(
                        FRotator(Rng.FRandRange(-3.5, 3.5), Rng.FRandRange(0.0, 360.0), Rng.FRandRange(-3.5, 3.5)),
                        FVector(X, Y, GroundCm - 5.0),
                        FVector(CS, CS, Rng.FRandRange(0.86, 1.18)));
                    const float PickC = Rng.FRand();
                    if (PickC < 0.36f) Wave3.UnderstoryClusterA.Add(CXf);
                    else if (PickC < 0.68f) Wave3.UnderstoryClusterB.Add(CXf);
                    else Wave3.UnderstoryClusterC.Add(CXf);
                }
            }
        };

        // Pass A: Trackside Forest Belts along Spa's iconic forested sections!
        // Station ranges & depth profiles (StartM, EndM, SideMask: 1=L, 2=R, 3=Both, NearDepthM, FarDepthM, Density)
        struct FSpaForestCorridor
        {
            double StartM, EndM;
            int32 SideMask; // 1 = left (-1), 2 = right (+1), 3 = both
            double NearMinM, NearMaxM;
            double FarMaxM;
            int32 StepRows;
        };
        static constexpr FSpaForestCorridor Corridors[] = {
            // Kemmel Straight: Iconic dense Ardennes conifer wall flanking BOTH sides!
            {1090.0, 2140.0, 3, 10.5, 58.0, 205.0, 4},
            // Les Combes & Malmedy plateau woodland
            {2140.0, 2720.0, 3, 13.0, 62.0, 215.0, 5},
            // Bruxelles & Speaker's Corner descending woodland slopes
            {2720.0, 3480.0, 3, 13.0, 62.0, 205.0, 5},
            // Pouhon amphitheater hillside conifer forest (especially lush outer right hillside!)
            {3480.0, 4240.0, 3, 12.5, 68.0, 235.0, 5},
            // Fagnes, Campus & Stavelot Ardennes valley forest
            {4240.0, 5340.0, 3, 12.5, 64.0, 220.0, 5},
            // Blanchimont 1 & 2: Iconic dense towering Ardennes forest wall flanking BOTH sides!
            {5340.0, 6470.0, 3, 10.5, 62.0, 225.0, 4},
            // Track 1.0 Wave 2: Dense distant Ardennes forest ridges crowning Start/Finish & La Source horizon!
            {6720.0, 7003.0, 3, 52.0, 96.0, 255.0, 5},
            {   0.0,  560.0, 3, 54.0, 98.0, 260.0, 5},
            {6500.0, 6720.0, 3, 40.0, 82.0, 235.0, 6},
        };

        for (const FSpaForestCorridor& C : Corridors)
        {
            const int32 R0 = Survey.SampleIndex(WrapStationCm(C.StartM));
            const int32 R1 = Survey.SampleIndex(WrapStationCm(C.EndM));
            for (int32 Row = R0; Row <= R1; Row += C.StepRows)
            {
                const int32 W = Survey.WrapIndex(Row);
                const FVector Fwd = Survey.Along2D(W);
                const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                const FVector Center = Survey.Line[W];

                for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
                {
                    if ((C.SideMask & (1 << SideIdx)) == 0) continue;
                    const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                    const double WallM = Survey.Wall(W, SideIdx) * 0.01;

                    // Near/Mid shadow-casting treeline wall (2 staggered rows for rich solid edge)
                    for (int32 Tier = 0; Tier < 2; ++Tier)
                    {
                        const double OffM = WallM + FMath::Lerp(C.NearMinM, C.NearMaxM, (Tier + Rng.FRand()) * 0.5);
                        const double AlongJitCm = Rng.FRandRange(-450.0, 450.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 9.0, 7.5))
                        {
                            const double HeightCm = Rng.FRandRange(1150.0, 1950.0);
                            TryPlantConifer(Pt.X, Pt.Y, HeightCm, true, Tier == 0);
                        }
                    }

                    // Far shadowless Ardennes hillside canopy belts (3 deep rows)
                    for (int32 Tier = 0; Tier < 3; ++Tier)
                    {
                        const double T = (Tier + Rng.FRand()) / 3.0;
                        const double OffM = WallM + FMath::Lerp(C.NearMaxM + 6.0, C.FarMaxM, T);
                        const double AlongJitCm = Rng.FRandRange(-650.0, 650.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 14.0, 12.0))
                        {
                            const double HeightCm = Rng.FRandRange(1250.0, 2150.0);
                            TryPlantConifer(Pt.X, Pt.Y, HeightCm, false, false);
                        }
                    }
                }
            }
        }

        // Pass B: Broad Ardennes Valley & Infield Wooded Hillside Patches (shadowless 4-tree Nanite canopy clusters!)
        // Multiplies apparent forest coverage ~3-4x across distant ridges while keeping ISM instance counts flat/lower.
        const FBox Bounds = Survey.BoundsCm;
        constexpr double GridStepCm = 2700.0; // 27 m grid with 13.7 m 4-tree fused canopy clusters -> unbroken Ardennes blanket!
        for (double Y = Bounds.Min.Y - 22000.0; Y <= Bounds.Max.Y + 22000.0; Y += GridStepCm)
        {
            for (double X = Bounds.Min.X - 22000.0; X <= Bounds.Max.X + 22000.0; X += GridStepCm)
            {
                // Organic Ardennes clearing noise so forest forms natural glades & dense ridges
                const double NVal = FMath::PerlinNoise2D(FVector2D(X, Y) / 28000.0);
                if (NVal < -0.22) continue;
                const double PX = X + Rng.FRandRange(-1050.0, 1050.0);
                const double PY = Y + Rng.FRandRange(-1050.0, 1050.0);
                if (!IsClearForTree(PX, PY, 22.0, 18.0)) continue;
                TryPlantConifer(PX, PY, Rng.FRandRange(1250.0, 2100.0), false, false);
            }
        }

        // Track 1.1 Wave 1: Kemmel Crest, Les Combes & Blanchimont Skyline Horizon Sealing
        // Adds zero-shadow FarClusters (seated strictly on TerZ - 55 so FloatingTrees == 0) + footprint-gated ridge walls!
        {
            const UStaticMesh* SkylineWallMesh = LoadObject<UStaticMesh>(
                nullptr, TEXT("/Game/Track/HybridFoliage/SM_HybridSkyline_ConiferWall.SM_HybridSkyline_ConiferWall"));
            double SkylineWallHalfXCm = TrackSceneryMetrics::HybridConiferSkylineWallHalfLenCm;
            double SkylineWallHalfYCm = TrackSceneryMetrics::HybridConiferSkylineWallHalfDepthCm;
            if (SkylineWallMesh)
            {
                const FBox B = ComputeExactStaticMeshLocalBounds(SkylineWallMesh);
                SkylineWallHalfXCm = FMath::Max(FMath::Abs(B.Min.X), FMath::Abs(B.Max.X));
                SkylineWallHalfYCm = FMath::Max(FMath::Abs(B.Min.Y), FMath::Abs(B.Max.Y));
            }

            const UStaticMesh* FarGroveMesh = LoadObject<UStaticMesh>(
                nullptr, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Spruce.SM_HybridGrove_Spruce"));
            double FarGroveHalfXCm = TrackSceneryMetrics::HybridGroveFallbackHalfRadiusCm;
            double FarGroveHalfYCm = TrackSceneryMetrics::HybridGroveFallbackHalfRadiusCm;
            if (FarGroveMesh)
            {
                const FBox B = ComputeExactStaticMeshLocalBounds(FarGroveMesh);
                FarGroveHalfXCm = FMath::Max(FMath::Abs(B.Min.X), FMath::Abs(B.Max.X));
                FarGroveHalfYCm = FMath::Max(FMath::Abs(B.Min.Y), FMath::Abs(B.Max.Y));
            }

            constexpr double SkyWallScaleX = 1.30;
            constexpr double SkyWallScaleY = 1.15;
            constexpr double SkyWallScaleZ = 1.32;
            const double ScaledSkyWallHalfXCm = SkylineWallHalfXCm * SkyWallScaleX;
            const double ScaledSkyWallHalfYCm = SkylineWallHalfYCm * SkyWallScaleY;

            struct FSpaSkylineSpan { double StartM, EndM; int32 Side; double OffM; };
            static constexpr FSpaSkylineSpan SkySpans[] = {
                {1780.0, 2480.0, -1, 145.0}, // Kemmel crest & Les Combes outer left horizon
                {1920.0, 2560.0, +1, 155.0}, // Kemmel / Les Combes right ridge
                {2120.0, 2320.0, -1,  92.0}, // Les Combes direct backdrop behind BigScreen
                {5750.0, 6480.0, +1, 140.0}, // Blanchimont outer ridge horizon
                {5850.0, 6420.0, -1, 145.0}, // Blanchimont left horizon
            };
            for (const FSpaSkylineSpan& S : SkySpans)
            {
                const int32 SideIdx = (S.Side > 0) ? 1 : 0;
                int32 WallStepIdx = 0;
                for (double StM = S.StartM; StM <= S.EndM; StM += 26.0, ++WallStepIdx)
                {
                    const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                    const FVector Fwd = Survey.Along2D(Row);
                    const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                    const double OffCm = Survey.Wall(Row, SideIdx) + S.OffM * 100.0;
                    const FVector P = Survey.Line[Row] + Right * (double(S.Side) * OffCm);
                    if (!IsClearForTree(P.X, P.Y, 18.0, 14.0)) continue;
                    const double TerZ = EvalTerrainZCm(Survey, TerrainEval, P.X, P.Y, P.Z);
                    // Dense 4-tree Ardennes conifer cluster on ridge (strictly TerZ - 55.0), footprint-gated across all track legs.
                    const double Sc = Rng.FRandRange(1.45, 1.95);
                    const double ClusterScXY = Sc * 1.15;
                    const double ClusterYaw = Rng.FRandRange(0.0, 360.0);
                    if (IsFootprintClearOfCircuitCorridor(
                            Survey, FVector2D(P.X, P.Y), ClusterYaw,
                            FarGroveHalfXCm * ClusterScXY, FarGroveHalfYCm * ClusterScXY,
                            TrackSceneryMetrics::SpaSkylineWallMinWallClearanceCm, &SpaMask))
                    {
                        FarClusters.Emplace(FRotator(0.0, ClusterYaw, 0.0),
                            FVector(P.X, P.Y, TerZ - 55.0), FVector(ClusterScXY, ClusterScXY, Sc));
                    }
                    // Track 1.2 + Item 669: Gate EVERY retained SM_HybridSkyline_ConiferWall through exact OBB
                    // footprint clearance across the entire closed-loop circuit (preventing non-adjacent leg
                    // foldback intrusions such as Malmedy -> Speaker's Corner T9) and ForestExclusions.
                    if ((WallStepIdx % 2) == 0 || StM + 26.0 > S.EndM)
                    {
                        const FVector WPos = Survey.Line[Row] + Right * (double(S.Side) * (OffCm + 5500.0));
                        const double WallYaw = Fwd.Rotation().Yaw;
                        bool bWallExcluded = false;
                        for (const FSpaExclusionBox& E : ForestExclusions)
                        {
                            const double D2 = FMath::Square(WPos.X - E.CenterCm.X) + FMath::Square(WPos.Y - E.CenterCm.Y);
                            if (D2 < FMath::Square(E.RadiusCm + ScaledSkyWallHalfYCm))
                            {
                                bWallExcluded = true;
                                break;
                            }
                        }
                        if (!bWallExcluded && IsFootprintClearOfCircuitCorridor(
                                Survey, FVector2D(WPos.X, WPos.Y), WallYaw,
                                ScaledSkyWallHalfXCm, ScaledSkyWallHalfYCm,
                                TrackSceneryMetrics::SpaSkylineWallMinWallClearanceCm, &SpaMask))
                        {
                            const double WZ = EvalTerrainZCm(Survey, TerrainEval, WPos.X, WPos.Y, TerZ);
                            HybridConiferSkylineWalls.Emplace(FRotator(0.0, WallYaw, 0.0),
                                FVector(WPos.X, WPos.Y, WZ - 110.0), FVector(SkyWallScaleX, SkyWallScaleY, SkyWallScaleZ));
                        }
                    }
                }
            }
            // Contender A: Continuous 360-deg Ardennes Polar Vista Amphitheater (Front >= 927 m, completely curing
            // La Source ~10 m ArdennesRidge[11] intrusion!) + Track-SDF Segregated Village & Perimeter Treeline Bands!
            const FBox SB = Survey.BoundsCm;
            const FVector2D SCtr(SB.GetCenter().X, SB.GetCenter().Y);

            Wave3.SkylineVistaRingAssetPath =
                TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_VistaRing_Spa.SM_ArchKit_Skyline_VistaRing_Spa");

            // Band 2: Francorchamps Belgian chalet village silhouettes cleanly seated at >= 440 m from track
            constexpr int32 NumVillageClusters = 10;
            for (int32 Vi = 0; Vi < NumVillageClusters; ++Vi)
            {
                const double Ang = double(Vi) * (UE_DOUBLE_TWO_PI / double(NumVillageClusters)) + 0.14;
                const FVector2D Pt = TourHorizonLayout::ResolveClearedHorizonPointCm(
                    Survey, SCtr, Ang,
                    TourHorizonLayout::ValleyVillageFrontClearanceCm + double(Vi % 2) * 5000.0,
                    TourHorizonLayout::BelgianChaletHalfDepthCm);
                const double VZ = EvalTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, 0.0) - 40.0;
                Wave3.SkylineBelgianChalets.Emplace(
                    FRotator(0.0, FMath::RadiansToDegrees(Ang) + 108.0, 0.0),
                    FVector(Pt.X, Pt.Y, VZ), FVector(1.05));
            }

            // Band 1: Complete 360-deg perimeter Ardennes conifer treeline strictly cleared >= 270 m from track
            constexpr int32 NumRingWalls = 56;
            for (int32 Wi = 0; Wi < NumRingWalls; ++Wi)
            {
                const double Ang = double(Wi) * (UE_DOUBLE_TWO_PI / double(NumRingWalls));
                const FVector2D Pt = TourHorizonLayout::ResolveClearedHorizonPointCm(
                    Survey, SCtr, Ang,
                    TourHorizonLayout::TreelineFrontClearanceCm + double(Wi % 2) * TourHorizonLayout::TreelineStaggerCm,
                    TourHorizonLayout::DefaultConiferWallHalfDepthCm);
                const double WZ = EvalTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, 0.0) - 160.0;
                HybridConiferSkylineWalls.Emplace(
                    FRotator(0.0, FMath::RadiansToDegrees(Ang) + 90.0, 0.0),
                    FVector(Pt.X, Pt.Y, WZ), FVector(1.48, 1.22, 1.42));
            }
            // Keep SkylineFarTreeWall cull within TourSpaTests <=180000 cm gate while uncapped
            // VistaRing_Spa & SkylineBelgianChalets seal the full 360-deg distant Ardennes horizon!
            Wave3.SkylineFarTreeWallStartCullCm = 120000;
            Wave3.SkylineFarTreeWallEndCullCm = 160000;
        }
    }

    // -----------------------------------------------------------------------
    // 9. Spawn Knockable Brake Boards & Publish Batched Nanite ISMs
    // -----------------------------------------------------------------------
    auto SpawnSpaBrakeBoards = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms, const TCHAR* Prefix)
    {
        if (Xforms.IsEmpty()) return;
        if (UStaticMesh* BoardAsset = LoadObject<UStaticMesh>(nullptr, AssetPath))
        {
            OutStats.BrakeBoards += TourTrackCollision::SpawnKnockableStaticProps(
                &Track, Track.GetRootComponent(), BoardAsset, Xforms,
                KnockablePhysMat, 3.8f, Prefix, OutKnockableProps, true);
        }
    };
    SpawnSpaBrakeBoards(TEXT("/Game/Track/Spa/Furniture/SM_SpaBrakeBoard_150.SM_SpaBrakeBoard_150"), Brake150, TEXT("SpaKnockableBrake150"));
    SpawnSpaBrakeBoards(TEXT("/Game/Track/Spa/Furniture/SM_SpaBrakeBoard_100.SM_SpaBrakeBoard_100"), Brake100, TEXT("SpaKnockableBrake100"));
    SpawnSpaBrakeBoards(TEXT("/Game/Track/Spa/Furniture/SM_SpaBrakeBoard_50.SM_SpaBrakeBoard_50"),   Brake50,  TEXT("SpaKnockableBrake50"));

    // P1.2 FIA Micro-Furniture (Nanite ISM, zero Chaos collision overhead)
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaTyreConveyorBelt.SM_SpaTyreConveyorBelt"), TyreBelts, true, 90000, 130000, false, false);
    TourTrackLiveSignals::PublishDynamicMarshalPanelsISM(
        Track, VisualRoot,
        TEXT("/Game/Track/Spa/Furniture/SM_SpaMarshalLEDPanel.SM_SpaMarshalLEDPanel"),
        MarshalLEDs, MarshalLEDStationsM, 95000, 135000, TEXT("SpaScenery"));
    TourTrackLiveSignals::PublishDynamicPitExitLightsISM(
        Track, VisualRoot, PitExitLights, 90000, 130000, TEXT("SpaScenery"));
    TourTrackLiveSignals::PublishDynamicTimingTowersISM(
        Track, VisualRoot, FiaTimingTowers, 0, 0, TEXT("SpaScenery"));
    // Track 3.1 Wave 2: Legacy SM_SpaPitWallStand retired in favor of beveled ArchKit Wave3.PitWallShelters!
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaPitSpeedSign_80.SM_SpaPitSpeedSign_80"),   PitSpeedSigns, true, 75000, 105000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaStartLightPod.SM_SpaStartLightPod"),       StartPods, true, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaArmcoPostReflector.SM_SpaArmcoPostReflector"), ArmcoPosts, false, 45000, 70000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaDrainageGrate.SM_SpaDrainageGrate"),       DrainageGrates, false, 24000, 40000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaBigScreen.SM_SpaBigScreen"),               BigScreens, true, 0, 0, false, false);

    // P1.2 Iconic Spa Architectural Landmarks (Nanite ISM, Static VSM shadow cache)
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaEauRougeStand.SM_SpaEauRougeStand"),       EauRougeStands, true, 0, 0, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaMainGrandstand.SM_SpaMainGrandstand"),     MainStands,     true, 0, 0, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaF1PitBuilding.SM_SpaF1PitBuilding"),       F1Pits,         true, 0, 0, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaRaceControlTower.SM_SpaRaceControlTower"), ControlTowers,  true, 0, 0, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaEndurancePits.SM_SpaEndurancePits"),       EndurancePits,  true, 0, 0, false, true);
    // Item 630 Pillar 2: Overhead track-spanning Start Gantry must occlude HWRT sky reflections (bRayTracing = true).
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaStartGantry.SM_SpaStartGantry"),           StartGantries,  true, 0, 0, true, false);

    // Track 1.0 Wave 2 + Track 3.0 Wave 0: Raised ShaleCliff cull distance (950..1300 m) so Eau Rouge/Raidillon
    // cliffs never pop out from La Source descent or Kemmel broadcast cameras!
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_ShaleCliffA.SM_ArchKit_Spa_ShaleCliffA"),             ShaleCliffsA,     true,  95000, 130000, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_ShaleCliffB.SM_ArchKit_Spa_ShaleCliffB"),             ShaleCliffsB,     true,  95000, 130000, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_ShaleOutcrop.SM_ArchKit_Spa_ShaleOutcrop"),           ShaleOutcrops,    true,  95000, 130000, false, true);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_LeftSlopeWall.SM_ArchKit_Spa_LeftSlopeWall"),         LeftSlopeWalls,   false, 95000, 140000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_GabionWall.SM_ArchKit_Spa_GabionWall"),               GabionWalls,      true,  90000, 130000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_SlopeDrainStairs.SM_ArchKit_Spa_SlopeDrainStairs"),   SlopeDrainStairs, true,  75000, 110000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_SpectatorCluster.SM_ArchKit_Spa_SpectatorCluster"),   SpaSpectators,    false, 55000, 88000,  false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_ArmcoWBeam.SM_ArchKit_Monza_ArmcoWBeam"),           SpaArmcoWBeams,   false, 95000, 135000, false, false);

    // Wave 2A: Continuous Gap-Free FIA Grade 1 Wire Catch Fencing along Main Straight, La Source,
    // Eau Rouge/Raidillon & Bus Stop (M_Wire mesh + tension cables + galvanized stanchions!)
    {
        FBatch WireBatch, SteelBatch;
        struct FSpaFenceSpan { double StartM; double EndM; int32 SideIdx; };
        static constexpr FSpaFenceSpan FenceSpans[] = {
            {6805.0, 7003.0, 0}, // Main Straight left grandstand side (pre-S/F)
            {   0.0,  225.0, 0}, // Main Straight left grandstand side (post-S/F)
            {6815.0, 7003.0, 1}, // Main Straight right F1 pit wall (pre-S/F)
            {   0.0,  185.0, 1}, // Main Straight right F1 pit wall (post-S/F)
            { 225.0,  385.0, 0}, // La Source Hairpin outer grandstand
            { 735.0, 1075.0, 0}, // Eau Rouge / Raidillon left iconic hillside grandstand & wall
            { 745.0, 1035.0, 1}, // Eau Rouge / Raidillon right valley climb
            {6565.0, 6795.0, 0}, // Bus Stop Chicane left stadium
            {6565.0, 6785.0, 1}, // Bus Stop Chicane right stadium
        };
        for (const FSpaFenceSpan& Sp : FenceSpans)
        {
            SpaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, Sp.StartM, Sp.EndM, Sp.SideIdx, 112.0, 260.0, 48.0, 48.0);
        }
        if (!WireBatch.Indices.IsEmpty() || !SteelBatch.Indices.IsEmpty())
        {
            auto* FenceComp = NewObject<UProceduralMeshComponent>(&Track, TEXT("SpaCatchFenceMesh"));
            FenceComp->SetMobility(EComponentMobility::Static);
            FenceComp->SetupAttachment(VisualRoot);
            FenceComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            FenceComp->SetGenerateOverlapEvents(false);
            FenceComp->SetCanEverAffectNavigation(false);
            FenceComp->SetCastShadow(false);
            FenceComp->bVisibleInRayTracing = false;
            FenceComp->bAffectDistanceFieldLighting = false;
            FenceComp->SetCachedMaxDrawDistance(110000.0f);
            if (!WireBatch.Indices.IsEmpty())
            {
                WireBatch.Publish(FenceComp, false, 0);
                if (auto* WireMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/MI_CatchFenceWire.MI_CatchFenceWire")))
                    FenceComp->SetMaterial(0, WireMat);
            }
            if (!SteelBatch.Indices.IsEmpty())
            {
                SteelBatch.Publish(FenceComp, false, 1);
                if (auto* SteelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Spa/Materials/M_SpaArmco.M_SpaArmco")))
                    FenceComp->SetMaterial(1, SteelMat);
            }
            FenceComp->RegisterComponent();
        }
    }

    // Wave 2A: Continuous FIA-Style Non-Trademarked Trackside Armco Sponsor Boards along Spa Straights & Corners
    // Placed flush on the track-facing concrete wall face (Wall - 5.5 cm, zero collision, zero tyre-zone overlap!)
    {
        struct FSpaSponsorRun { double StartM; double EndM; int32 SideIdx; };
        static constexpr FSpaSponsorRun SponsorRuns[] = {
            {6820.0, 6996.0, 0}, // Main Straight left
            {  12.0,  192.0, 0}, // Main Straight post-S/F left
            { 370.0,  640.0, 0}, // La Source exit -> Endurance descent left
            { 735.0, 1030.0, 0}, // Eau Rouge / Raidillon left wall
            { 865.0, 1025.0, 1}, // Raidillon right wall (past tyre barrier)
            {1120.0, 2060.0, 0}, // Kemmel Straight left
            {1150.0, 2040.0, 1}, // Kemmel Straight right
            {3560.0, 3810.0, 0}, // Pouhon inner concrete wall
            {6180.0, 6540.0, 0}, // Blanchimont -> Bus Stop braking zone left
        };
        int32 BoardSeq = 0;
        for (const FSpaSponsorRun& Run : SponsorRuns)
        {
            const int32 SideSign = (Run.SideIdx == 0) ? -1 : +1;
            for (double StM = Run.StartM; StM <= Run.EndM; StM += 6.15)
            {
                const int32 R0 = Survey.SampleIndex(WrapStationCm(StM));
                const int32 R1 = Survey.SampleIndex(WrapStationCm(StM + 6.0));
                const double Lat0 = double(SideSign) * FMath::Max(Survey.Width(R0) + 250.0, Survey.Wall(R0, Run.SideIdx) - 5.5);
                const double Lat1 = double(SideSign) * FMath::Max(Survey.Width(R1) + 250.0, Survey.Wall(R1, Run.SideIdx) - 5.5);
                const FVector P0 = SpaRoadOffsetSurface(Survey, R0, Lat0, 5.0);
                const FVector P1 = SpaRoadOffsetSurface(Survey, R1, Lat1, 5.0);
                const FVector Mid = 0.5 * (P0 + P1);
                const FRotator Rot = (P1 - P0).GetSafeNormal().Rotation();
                const FTransform Xf(FRotator(FMath::Clamp(Rot.Pitch, -14.0, 14.0), Rot.Yaw, 0.0), Mid, FVector::OneVector);
                switch (BoardSeq++ % 4)
                {
                case 0: SponsorSpa.Add(Xf);        break;
                case 1: SponsorUnrealTour.Add(Xf); break;
                case 2: SponsorGPSeries.Add(Xf);   break;
                default: SponsorChrono.Add(Xf);    break;
                }
            }
        }
    }

    // Wave 2 Hybrid C+B Ardennes Conifer Forest:
    //   - Near (<= 75 m, shadow) & Mid (75..135 m, shadowless): Dual-Layer Hybrid Norway Spruce, Scots Pine & Birch
    //   - Far (> 135 m): 100%-opaque 4-tree fused Ardennes Conifer Far Groves (replaces masked FarClusters!)
    //   - Horizon Skyline: 100%-opaque jagged SM_HybridSkyline_ConiferWall (retires origami SM_ArchKit_Skyline_FarTreeWall!)
    //   - Understory (<= 60 m): SM_HybridEdgeSapling (bCastShadow=false, 180..280 m cull) + SM_BotanicalShrub
    UMaterialInterface* SpaSapLeaf = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Spa_HybridUnderstory_Leaf.MI_Spa_HybridUnderstory_Leaf"));
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Tall.SM_HybridSpruce_Tall"),     NearSpruce,      true,  0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Broad.SM_HybridSpruce_Broad"),   NearSpruceBroad, true,  0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridPine_Tall.SM_HybridPine_Tall"),         NearPine,        true,  0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Tall.SM_HybridBirch_Tall"),       NearBirch,       true,  0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Tall.SM_HybridSpruce_Tall"),     MidSpruce,       false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Broad.SM_HybridSpruce_Broad"),   MidSpruceBroad,  false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridPine_Tall.SM_HybridPine_Tall"),         MidPine,         false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Tall.SM_HybridBirch_Tall"),       MidBirch,        false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Spruce.SM_HybridGrove_Spruce"),   FarClusters,     false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Pine.SM_HybridGrove_Pine"),       FarPineClusters, false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSkyline_ConiferWall.SM_HybridSkyline_ConiferWall"),
                        HybridConiferSkylineWalls, false, 120000, 160000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridEdgeSapling.SM_HybridEdgeSapling"),     EdgeSaplings,    false, 18000, 28000, false, false, nullptr, SpaSapLeaf);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/SM_BotanicalShrub.SM_BotanicalShrub"),                         Shrubs,          false, 55000, 82000, false, false);

    // Wave 2A FIA Trackside Armco Sponsor Boards (Nanite ISM, zero collision)
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_UnrealTour.SM_SponsorBoard_UnrealTour"), SponsorUnrealTour, true, 95000, 140000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_GPSeries.SM_SponsorBoard_GPSeries"),     SponsorGPSeries,   true, 95000, 140000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Chrono.SM_SponsorBoard_Chrono"),         SponsorChrono,     true, 95000, 140000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Spa.SM_SponsorBoard_Spa"),               SponsorSpa,        true, 95000, 140000, false, false);

    // Wave 2B Curated Sketchfab CC-BY Recovery Vehicles, Marshal Huts & Paddock Props (Nanite ISM, NoCollision)
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryTelehandler.SM_RecoveryTelehandler"), RecoveryTelehandlers, true,  65000,  95000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryFlatbed.SM_RecoveryFlatbed"),         RecoveryFlatbeds,     true,  65000,  95000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_MedicalVan.SM_MedicalVan"),                   MedicalVans,          true,  65000,  95000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_MarshalHut.SM_MarshalHut"),                   MarshalHuts,          true,  75000, 110000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_HospitalityTent.SM_HospitalityTent"),         HospitalityTents,     true,  80000, 115000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RaceTransporter.SM_RaceTransporter"),         RaceTransporters,     true,  85000, 125000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_TyreRack.SM_TyreRack"),                       TyreRacks,            false, 42000,  65000, false, false);

    // Wave 1: Dense Static Zero-Shimmer 3D Near-Track Nanite Grass & Verge Tufts (35k-55k instances)
    // Concentrated strictly in the 0.3-14 m verge corridor & 0.15-2.1 m barrier/kerb/gravel-foot seam!
    if (SpaMask.bBuilt && TerrainEval.IsValid())
    {
        UStaticMesh* SwardMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_GrassSwardDense.SM_GrassSwardDense"));
        UStaticMesh* TussockMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_VergeTussockWild.SM_VergeTussockWild"));
        UStaticMesh* CloverMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_WeedCloverCluster.SM_WeedCloverCluster"));
        UMaterialInterface* SpaGrassMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Game/Track/MI_GrassTuft_Spa.MI_GrassTuft_Spa"));
        if (SwardMesh && TussockMesh && CloverMesh)
        {
            TArray<FTransform> SwardXforms, TussockXforms, CloverXforms;
            SwardXforms.Reserve(26000);
            TussockXforms.Reserve(18000);
            CloverXforms.Reserve(10000);

            auto SpaSurfaceRot = [&](double X, double Y, double YawDeg) -> FRotator
            {
                const double Hc = TerrainEval.EvalZCm(X, Y);
                const double Hx = TerrainEval.EvalZCm(X + 120.0, Y);
                const double Hy = TerrainEval.EvalZCm(X, Y + 120.0);
                const FVector N = FVector(-(Hx - Hc) / 120.0, -(Hy - Hc) / 120.0, 1.0).GetSafeNormal();
                const FQuat Tilt = FQuat::FindBetweenNormals(FVector::UpVector, N);
                const FQuat Spin(FVector::UpVector, FMath::DegreesToRadians(YawDeg));
                return (Tilt * Spin).Rotator();
            };

            constexpr int32 SpaMaxGrassTufts = 50000;
            // Walk the 0.75 m SpaMask grid with stride 2 (1.50 m cells)
            for (int32 Iy = 2; Iy < SpaMask.NY - 2; Iy += 2)
            {
                if (SwardXforms.Num() + TussockXforms.Num() + CloverXforms.Num() >= SpaMaxGrassTufts) break;
                const double BaseY = SpaMask.MinY + (Iy + 0.5) * FSpaGroundMask::CellCm;
                const int32 RowOff = Iy * SpaMask.NX;
                for (int32 Ix = 2; Ix < SpaMask.NX - 2; Ix += 2)
                {
                    const int32 Idx = RowOff + Ix;
                    if (SpaMask.Flags[Idx] != 0u) continue;

                    const double BorderM = double(SpaMask.DistBorder[Idx]) * FSpaGroundMask::DistUnitM;
                    const double BarrM = double(SpaMask.DistBarrier[Idx]) * FSpaGroundMask::DistUnitM;
                    const double GravelM = double(SpaMask.DistGravel[Idx]) * FSpaGroundMask::DistUnitM;

                    const bool bBarrierSeam = (BarrM >= 0.15 && BarrM <= 2.45);
                    const bool bGravelSeam = (GravelM >= 0.15 && GravelM <= 1.75);
                    const bool bBorderSeam = (BorderM >= 0.30 && BorderM <= 1.85);
                    const bool bInCorridor = (BorderM >= 0.30 && BorderM <= 14.0);
                    if (!bBarrierSeam && !bGravelSeam && !bInCorridor) continue;

                    const double H0 = SpaGrassHash21(Ix, Iy, 17u);
                    double KeepProb = 0.0;
                    if (bBarrierSeam || bGravelSeam) KeepProb = 0.88;
                    else if (bBorderSeam) KeepProb = 0.78;
                    else KeepProb = (BorderM <= 6.5) ? 0.66 : 0.36;
                    if (H0 > KeepProb) continue;

                    const double BaseX = SpaMask.MinX + (Ix + 0.5) * FSpaGroundMask::CellCm;
                    const double H1 = SpaGrassHash21(Ix, Iy, 37u);
                    const double H2 = SpaGrassHash21(Ix, Iy, 59u);
                    const double H3 = SpaGrassHash21(Ix, Iy, 83u);
                    const double Px = BaseX + (H1 - 0.5) * 125.0;
                    const double Py = BaseY + (H2 - 0.5) * 125.0;
                    if (SpaMask.SampleFlags(Px, Py) != 0u) continue;
                    if (TerrainEval.LandmarkClearMask(Px, Py) < 0.55) continue;

                    double AbsDistCm = 1e6;
                    double ClearWallM = 1e4;
                    const double TerZ = TerrainEval.EvalZCm(Px, Py, &AbsDistCm, &ClearWallM);
                    // Only place where terrain has cleared beneath the wall/road depression
                    if (ClearWallM < 0.75) continue;

                    const double Sxy = 0.92 + 0.40 * H3;
                    const double Sz = (bBarrierSeam || bGravelSeam)
                        ? (0.88 + 0.34 * SpaGrassHash21(Ix, Iy, 109u))
                        : (0.82 + 0.28 * SpaGrassHash21(Ix, Iy, 109u));
                    const FTransform Tx(SpaSurfaceRot(Px, Py, H1 * 360.0), FVector(Px, Py, TerZ - 1.2), FVector(Sxy, Sxy, Sz));

                    if (bBarrierSeam || bGravelSeam)
                    {
                        if (H0 < KeepProb * 0.66) TussockXforms.Add(Tx);
                        else if (H0 < KeepProb * 0.88) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                    else if (bBorderSeam)
                    {
                        if (H0 < KeepProb * 0.30) TussockXforms.Add(Tx);
                        else if (H0 < KeepProb * 0.50) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                    else
                    {
                        if (H0 < KeepProb * 0.18) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                }
            }

            const int32 NSward = SpaPublishGrassISM(Track, VisualRoot, SwardMesh, SpaGrassMat, SwardXforms, 4800, 7600);
            const int32 NTussock = SpaPublishGrassISM(Track, VisualRoot, TussockMesh, SpaGrassMat, TussockXforms, 5400, 8500);
            const int32 NClover = SpaPublishGrassISM(Track, VisualRoot, CloverMesh, SpaGrassMat, CloverXforms, 4500, 6800);
            OutStats.GrassTufts = NSward + NTussock + NClover;
            UE_LOG(LogTemp, Display, TEXT("TOUR Spa Wave 1 grass tufts sward=%d tussock=%d clover=%d total=%d"),
                   NSward, NTussock, NClover, OutStats.GrassTufts);
        }
    }

    // Track 1.1 Wave 1: Blind barrier-behind understory loop removed (wall-behind instances were invisible from track
    // while inflating NaniteVisBuffer); visible tree-root composite 4-5 m clusters + Eau Rouge slope skirts replace them!

    // Track 1.0 Wave 3 / Track 1.1 Wave 1 FIA Safety/Broadcast Kit, Continuous Gravel Lips, Clustered Understory, Paddock & Skyline!
    PublishWave3TrackDetails(Track, VisualRoot, Wave3,
        TEXT("/Game/Track/ArchKit/Materials/MI_Understory_Spa.MI_Understory_Spa"),
        TEXT("SpaScenery"));

    OutStats.TyreConveyorBelts = TyreBelts.Num();
    OutStats.MarshalLEDPanels = MarshalLEDs.Num();
    OutStats.PitWallStands = PitWallStands.Num();
    OutStats.PitSpeedSigns = PitSpeedSigns.Num();
    OutStats.StartLightPods = StartPods.Num();
    OutStats.ArmcoPosts = ArmcoPosts.Num();
    OutStats.DrainageGrates = DrainageGrates.Num() + Wave3.RecessedDrainGrates.Num();
    OutStats.BigScreens = BigScreens.Num();
    OutStats.Landmarks = EauRougeStands.Num() + MainStands.Num() + F1Pits.Num() + ControlTowers.Num() + EndurancePits.Num() + StartGantries.Num();
    OutStats.NearConifers = NearSpruce.Num() + NearSpruceBroad.Num() + NearPine.Num() + NearBirch.Num();
    OutStats.FarConifers = MidSpruce.Num() + MidSpruceBroad.Num() + MidPine.Num() + MidBirch.Num() + FarClusters.Num() + FarPineClusters.Num();
    OutStats.Shrubs = Shrubs.Num();

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Spa P1.2/P1.3 scenery built: brakeBoards=%d belts=%d ledPanels=%d pitStands=%d speedSigns=%d startPods=%d armcoPosts=%d grates=%d bigScreens=%d landmarks=%d conifers=%d(near=%d far=%d) shrubs=%d"),
           OutStats.BrakeBoards, OutStats.TyreConveyorBelts, OutStats.MarshalLEDPanels,
           OutStats.PitWallStands, OutStats.PitSpeedSigns, OutStats.StartLightPods,
           OutStats.ArmcoPosts, OutStats.DrainageGrates, OutStats.BigScreens,
           OutStats.Landmarks, OutStats.NearConifers + OutStats.FarConifers,
           OutStats.NearConifers, OutStats.FarConifers, OutStats.Shrubs);
}
} // namespace TourCircuit
