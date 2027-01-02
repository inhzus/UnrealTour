#include "SuzukaScenery.h"
#include "CircuitCollisions.h"
#include "SuzukaCircuitBuilder.h"
#include "SuzukaSurveyMeta.h"
#include "TourCircuitBuilderCommon.h"
#include "TourTrack.h"
#include "TourTrackLiveSignals.h"
#include "TourTrackSceneryCommon.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "ProceduralMeshComponent.h"

namespace TourCircuit
{
namespace
{
constexpr int32 SuzukaMaxAutumnTrees = 7200; // Strictly <= 7,500 budget for 4K >= 60 FPS!
// P1.0-C1: 1 cm disable distance locks static Nanite meshes onto the 100% fixed-function raster path
// (zero programmable WPO evaluation or WPO velocity writes), matching Silverstone & Monza parity.
constexpr int32 SuzukaFixedFunctionNaniteWpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
// P1.0-C4: Suzuka Hero Ferris Wheel physical dimensions & ISM appearance-bucket parameters.
constexpr double FerrisWheelHubHeightCm = 4100.0; // 41.0 m above wheel base
constexpr double FerrisWheelRimRadiusCm = 2500.0; // 25.0 m rim radius
constexpr int32 FerrisWheelGondolaCount = 28;     // 28 suspended upright capsule cabins
constexpr int32 FerrisWheelAppearanceBucketCount = 5;
constexpr int32 FerrisWheelColorPatternLength = 10;

struct FSuzukaExclusionCircle
{
    FVector2D CenterCm;
    double RadiusCm;
};

void PublishSuzukaNaniteISM(ATourTrack& Track, USceneComponent* Parent, const TCHAR* AssetPath,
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
    Opts.WpoDisableDistanceCm = SuzukaFixedFunctionNaniteWpoDisableDistanceCm;
    Opts.LogContext = TEXT("SuzukaScenery");
    PublishStaticNaniteISM(Track, Parent, AssetPath, Transforms, Opts);
}

double EvalSuzukaTerrainZCm(const FTourCircuitSurvey& Survey, const FSuzukaTerrainEvaluator& TerrainEval,
                            double X, double Y, double FallbackZCm)
{
    if (TerrainEval.IsValid())
        return TerrainEval.EvalZCm(X, Y);
    bool bCov = false;
    const double H = Survey.FallbackHeightM(X, Y, bCov);
    return bCov ? (H * 100.0) : FallbackZCm;
}

double SuzukaGrassHash21(int32 X, int32 Y, uint32 Seed)
{
    return TrackGrassHash21(X, Y, Seed);
}

int32 SuzukaPublishGrassISM(ATourTrack& Track, USceneComponent* Parent, UStaticMesh* Mesh,
                            UMaterialInterface* MatOverride, const TArray<FTransform>& Transforms,
                            int32 StartCullCm, int32 EndCullCm)
{
    return PublishStaticGrassISM(Track, Parent, Mesh, MatOverride, Transforms, StartCullCm, EndCullCm,
                                 SuzukaFixedFunctionNaniteWpoDisableDistanceCm);
}

// Wave 2A / Track 1.0: Delegate spline-aligned wire catch fencing to TourTrackSceneryCommon.
int32 SuzukaAppendSplineCatchFence(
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
    Spec.WallOffsetCm = 24.0;
    Spec.BaseZOffsetCm = BaseZOffsetCm;
    Spec.VerticalHeightCm = VerticalHeightCm;
    Spec.OverhangInCm = OverhangInCm;
    Spec.OverhangUpCm = OverhangUpCm;
    Spec.PostEmbedCm = 18.0;
    // Track 2.0-C Wave 1: Align with Monza anti-shimmer catch-fence spec (omit 1.6 cm sub-pixel
    // horizontal steel ribbons over mip-anti-aliased MI_CatchFenceWire to eliminate Main Straight TSR shimmer).
    Spec.bIncludeHorizontalCables = false;
    Spec.bFullFourSidedPosts = true;
    return AppendSplineCatchFence(WireBatch, SteelBatch, Survey, Spec,
        [&Survey](int32 Row, double LatCm, double ZOffCm)
        {
            return SuzukaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm);
        });
}
} // namespace

void BuildSuzukaScenery(
    ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    const FSuzukaGroundMask& SuzukaMask,
    const FSuzukaTerrainEvaluator& TerrainEval,
    UProceduralMeshComponent* VisualRoot,
    UPhysicalMaterial* KnockablePhysMat,
    TArray<TObjectPtr<UPrimitiveComponent>>& OutKnockableProps,
    FSuzukaSceneryStats& OutStats)
{
    OutStats = FSuzukaSceneryStats{};
    const int32 N = Survey.NumSamples();
    if (N < 3 || !VisualRoot) return;

    const double LenM = Survey.LengthCm * 0.01;
    auto WrapStationCm = [&](double StationM) -> double
    {
        double M = FMath::Fmod(StationM, LenM);
        if (M < 0.0) M += LenM;
        return M * 100.0;
    };

    TArray<FTransform> Brake150, Brake100, Brake50;
    TArray<FTransform> PitExitLights, FiaTimingTowers;
    TArray<FTransform> TyreBelts, MarshalLEDs, MarshalHuts, PitWallStands, PitSpeedSigns;
    TArray<float> MarshalLEDStationsM;
    TArray<FTransform> ArmcoPosts, DrainageGrates, BigScreens, CatchFences;
    // Track 3.1 Wave 2: Suzuka 3D corrugated W-Beam Armco guardrail runs hugging Chaos walls (NoCollision)
    TArray<FTransform> SuzukaArmcoWBeams;
    TArray<FTransform> FerrisWheels, PitBuildings, ControlTowers, MainStands, BankStands;
    TArray<FTransform> StartGantries, BridgeArches;
    TArray<FTransform> NearCedar, NearPine, NearMaple, NearMapleTall, NearBirch;
    TArray<FTransform> MidCedar, MidPine, MidMaple, MidMapleTall, MidBirch;
    TArray<FTransform> FarClusters, FarPineClusters, FarMaple, HybridConiferSkylineWalls, EdgeSaplings, Shrubs;
    TArray<FTransform> SponsorUnrealTour, SponsorGPSeries, SponsorChrono, SponsorSuzuka;
    // Wave 2B Curated Sketchfab CC-BY recovery vehicles & paddock hero props
    TArray<FTransform> RecoveryTelehandlers, RecoveryFlatbeds, MedicalVans;
    TArray<FTransform> HospitalityTents, RaceTransporters, TyreRacks;
    // Track 1.0 Wave 2 TrackArchKit Suzuka Crossover Bridge architectural finish & zero-shadow spectators
    TArray<FTransform> BridgeGirderTrims, BridgeBearingPiers, UnderpassCrashPads, UnderpassLightStrips, SlopeRetainingWings, SuzukaSpectators;
    // Track 1.0 Wave 3 FIA safety/broadcast/micro-geometry kit & zero-WPO Mie forest understory (NoCollision)
    FWave3TrackDetails Wave3;
    TArray<FSuzukaExclusionCircle> ForestExclusions;
    int32 SplineCatchFencePanels = 0;

    // -----------------------------------------------------------------------
    // 1. Knockable FIA 150 / 100 / 50 m Brake Distance Marker Boards
    //    Approaching T1 First Curve, T8 Degner 1, T11 Hairpin, T13 Spoon, and T16 Casio Triangle.
    //    Strictly >= 3.4 m clear of edge and >= 1.8 m clear of outer walls.
    // -----------------------------------------------------------------------
    struct FSuzukaBrakeZone { double TurnInM; int32 Side; bool bHas150; };
    static constexpr FSuzukaBrakeZone BrakeZones[] = {
        { 405.0, -1, true  }, // T1 First Curve (end of Main Straight)
        {2035.0, -1, true  }, // T8 Degner 1
        {2635.0, +1, true  }, // T11 Hairpin (left-hander -> outer right side!)
        {3530.0, +1, true  }, // T13 Spoon Curve (left-hander -> outer right side!)
        {5130.0, -1, true  }, // T16 Casio Triangle (heavy braking after 130R!)
    };
    for (const FSuzukaBrakeZone& BZ : BrakeZones)
    {
        auto PlaceBoard = [&](double DistM, TArray<FTransform>& Dest)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BZ.TurnInM - DistM));
            const int32 SideIdx = (BZ.Side > 0) ? 1 : 0;
            const double HalfW = Survey.Width(Row);
            const double Wall = Survey.Wall(Row, SideIdx);
            const double Lat = FMath::Min(HalfW + 460.0, Wall - 180.0);
            if (Lat < HalfW + 340.0) return;
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(BZ.Side) * Lat, 1.5);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            Dest.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        };
        if (BZ.bHas150) PlaceBoard(150.0, Brake150);
        PlaceBoard(100.0, Brake100);
        PlaceBoard( 50.0, Brake50);
    }

    // -----------------------------------------------------------------------
    // 2. FIA Tyre-Wall Conveyor Belts with Red/White Safety Stripes
    //    (Skip heavy-braking corner spans upgraded to Track 1.0 Wave 3 red/white Tecpro barriers!)
    {
        struct FSuzukaTecproMask { double StartM, EndM; int32 Side; };
        static constexpr FSuzukaTecproMask TecproMasks[] = {
            { 425.0,  570.0, -1 }, {2035.0, 2105.0, -1 }, {2180.0, 2230.0, -1 },
            {2635.0, 2745.0, +1 }, {3540.0, 3695.0, +1 }, {4810.0, 4920.0, +1 },
            {5125.0, 5190.0, -1 },
        };
        auto IsTecproCovered = [&](double StM, int32 Side) -> bool
        {
            for (const FSuzukaTecproMask& M : TecproMasks)
                if (M.Side == Side && StM >= M.StartM - 1.5 && StM <= M.EndM + 1.5) return true;
            return false;
        };
        constexpr double TyreDepthCm = 115.0;
        for (const SuzukaMeta::FSuzukaGravelZoneMeta& Z : SuzukaMeta::GravelZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            const int32 I0 = FMath::Clamp(Survey.SampleIndex(Z.StartM * 100.0), 0, N - 1);
            const int32 I1 = FMath::Clamp(Survey.SampleIndex(Z.EndM * 100.0), 0, N - 1);
            for (int32 Row = I0; Row <= I1; ++Row)
            {
                if (IsTecproCovered(Survey.StationsCm[Row] * 0.01, Z.Side)) continue;
                const double WallDist = Survey.Wall(Row, SideIdx);
                const double SafeFront = FMath::Max(Survey.Width(Row) + 420.0, WallDist - TyreDepthCm - 8.0);
                const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(Z.Side) * (SafeFront - 8.0), -6.0);
                const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
                TyreBelts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 3. FIA Green LED Marshal Panels & Trackside Marshal Huts
    // -----------------------------------------------------------------------
    {
        for (int32 Bi = 0; Bi < Survey.Bends.Num(); ++Bi)
        {
            const FBendSpec& B = Survey.Bends[Bi];
            const int32 OuterSide = B.SignedAngleRad > 0.0 ? -1 : +1;
            const int32 SideIdx = (OuterSide > 0) ? 1 : 0;
            const double PanelM = (B.EntryCm * 0.62 + B.ExitCm * 0.38) * 0.01;
            if (FMath::Abs(PanelM - SuzukaMeta::UnderpassCenterM) < 70.0 ||
                FMath::Abs(PanelM - SuzukaMeta::OverpassCenterM) < 70.0)
            {
                continue;
            }
            const int32 Row = Survey.SampleIndex(WrapStationCm(PanelM));
            const double Wall = Survey.Wall(Row, SideIdx);
            FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(OuterSide) * (Wall + 115.0), -12.0);
            const double TerZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            Pos.Z = FMath::Max(Pos.Z, TerZ - 12.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + double(OuterSide) * 14.0;
            MarshalLEDs.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            MarshalLEDStationsM.Add(float(PanelM));

            // Place a trackside FIA Marshal Shelter Hut at staggered corners clear of Wave3.FiaMarshalPosts
            if ((Bi % 3) == 1)
            {
                FVector HutPos = SuzukaRoadOffsetSurface(Survey, Row, double(OuterSide) * (Wall + 380.0), 0.0);
                if (SuzukaMask.SampleFlags(HutPos.X, HutPos.Y) == 0u)
                {
                    HutPos.Z = EvalSuzukaTerrainZCm(Survey, TerrainEval, HutPos.X, HutPos.Y, HutPos.Z) - 10.0;
                    const double HutYaw = Survey.Along2D(Row).Rotation().Yaw + (OuterSide > 0 ? 180.0 : 0.0);
                    MarshalHuts.Emplace(FRotator(0.0, HutYaw, 0.0), HutPos, FVector::OneVector);
                    ForestExclusions.Add({FVector2D(HutPos.X, HutPos.Y), 900.0});
                }
            }
        }
        static constexpr double ExtraMarshalPosts[][2] = {
            { 210.0, -1.0}, // Main Straight braking approach
            {1890.0, +1.0}, // Dunlop exit toward Degner
            {3220.0, +1.0}, // 200R sweep toward Spoon
            {4220.0, -1.0}, // Back Straight descent toward Crossover Bridge
            {4980.0, -1.0}, // 130R exit toward Casio Triangle
        };
        for (const auto& P : ExtraMarshalPosts)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(P[0]));
            const int32 Side = int32(P[1]);
            const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
            FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(Side) * (Wall + 115.0), -12.0);
            const double TerZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            Pos.Z = FMath::Max(Pos.Z, TerZ - 12.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + double(Side) * 14.0;
            MarshalLEDs.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            MarshalLEDStationsM.Add(float(P[0]));
        }
    }

    // -----------------------------------------------------------------------
    // 4. Start/Finish Gantry, Crossover Bridge Sponsor Arch & Safety Catch-Fencing,
    //    Pit Speed 80 Signs & Multi-Team Pit Wall Timing Stands
    // -----------------------------------------------------------------------
    {
        // 4a. Architectural S/F Gantry Bridge at Station 0 (mounts dynamic StartGantryLights at Z=755 cm!)
        const int32 Row0 = 0;
        const double Yaw0 = Survey.Along2D(Row0).Rotation().Yaw;
        const double LeftPillar = -(Survey.Wall(Row0, 0) + 175.0);
        const double RightPillar = +(Survey.Wall(Row0, 1) + 175.0);
        const double SpanY = RightPillar - LeftPillar;
        const double MidY = 0.5 * (LeftPillar + RightPillar);
        const FVector GantryBase = SuzukaRoadOffsetSurface(Survey, Row0, MidY, 0.0);
        const double ScaleY = FMath::Max(1.0, SpanY / 2900.0);
        StartGantries.Emplace(FRotator(0.0, Yaw0, 0.0), GantryBase, FVector(1.0, ScaleY, 1.0));

        // 4b. Iconic Crossover Bridge Overhead Sponsor Arch at OverpassCenterM (4691.523 m)
        {
            const int32 BrgRow = Survey.SampleIndex(SuzukaMeta::OverpassCenterM * 100.0);
            const double BrgYaw = Survey.Along2D(BrgRow).Rotation().Yaw;
            const double BrgSpan = Survey.Wall(BrgRow, 0) + Survey.Wall(BrgRow, 1) + 96.0;
            const double BrgMidY = 0.5 * (Survey.Wall(BrgRow, 1) - Survey.Wall(BrgRow, 0));
            const FVector ArchBase = SuzukaRoadOffsetSurface(Survey, BrgRow, BrgMidY, 0.0);
            const double ArchScaleY = FMath::Max(0.95, BrgSpan / 1660.0);
            BridgeArches.Emplace(FRotator(0.0, BrgYaw, 0.0), ArchBase, FVector(1.0, ArchScaleY, 1.0));
        }

        // 4c. Wave 2A: Continuous Gap-Free Spline-Aligned Curved Wire Catch-Fencing (M_Wire + tension cables)
        //     atop BOTH 1.35 m Crossover Bridge concrete parapet walls AND Main Straight / Casio spectator barriers!
        {
            FBatch WireBatch, SteelBatch;
            // Crossover Bridge (BOTH parapet walls, zero gaps across curved/sloped bridge deck!)
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(
                WireBatch, SteelBatch, Survey,
                SuzukaMeta::OverpassStartM - 10.0, SuzukaMeta::OverpassEndM + 10.0,
                0, 134.0, 245.0, 46.0, 46.0);
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(
                WireBatch, SteelBatch, Survey,
                SuzukaMeta::OverpassStartM - 10.0, SuzukaMeta::OverpassEndM + 10.0,
                1, 134.0, 245.0, 46.0, 46.0);

            // Main Straight & Casio/T1 spectator FIA Grade 1 catch fencing (atop 112 cm Armco/pit wall)
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 5530.0, 5806.0, 0, 112.0, 255.0, 46.0, 46.0);
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(WireBatch, SteelBatch, Survey,    0.0,  390.0, 0, 112.0, 255.0, 46.0, 46.0);
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 5545.0, 5806.0, 1, 112.0, 255.0, 46.0, 46.0);
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(WireBatch, SteelBatch, Survey,    0.0,  225.0, 1, 112.0, 255.0, 46.0, 46.0);
            SplineCatchFencePanels += SuzukaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 5160.0, 5480.0, 0, 112.0, 255.0, 46.0, 46.0);

            if (!WireBatch.Indices.IsEmpty() || !SteelBatch.Indices.IsEmpty())
            {
                auto* FenceComp = NewObject<UProceduralMeshComponent>(&Track, TEXT("SuzukaCatchFenceMesh"));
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
                    if (auto* SteelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Suzuka/Materials/M_SuzukaArmco.M_SuzukaArmco")))
                        FenceComp->SetMaterial(1, SteelMat);
                }
                FenceComp->RegisterComponent();
            }
        }

        // 4c-2. Wave 2A: Continuous FIA-Style Non-Trademarked Trackside Armco Sponsor Boards along Suzuka!
        // Placed flush on the track-facing concrete wall face (Wall - 5.5 cm, zero collision, zero tyre-zone overlap!)
        {
            struct FSuzukaSponsorRun { double StartM; double EndM; int32 SideIdx; };
            static constexpr FSuzukaSponsorRun SponsorRuns[] = {
                {5540.0, 5798.0, 0}, // Main Straight left
                {  14.0,  375.0, 0}, // Main Straight post-S/F left
                { 820.0, 1480.0, 0}, // S-Curves left inner/outer concrete wall
                {1540.0, 1980.0, 0}, // Dunlop -> Degner left concrete wall
                {2920.0, 3440.0, 1}, // 200R -> Spoon approach right
                {4080.0, 4560.0, 0}, // Back Straight left approaching Crossover Bridge
                {4120.0, 4560.0, 1}, // Back Straight right approaching Crossover Bridge
                {4820.0, 5140.0, 0}, // 130R -> Casio Triangle left
            };
            int32 BoardSeq = 0;
            for (const FSuzukaSponsorRun& Run : SponsorRuns)
            {
                const int32 SideSign = (Run.SideIdx == 0) ? -1 : +1;
                for (double StM = Run.StartM; StM <= Run.EndM; StM += 6.15)
                {
                    const int32 R0 = Survey.SampleIndex(WrapStationCm(StM));
                    const int32 R1 = Survey.SampleIndex(WrapStationCm(StM + 6.0));
                    const double Lat0 = double(SideSign) * FMath::Max(Survey.Width(R0) + 250.0, Survey.Wall(R0, Run.SideIdx) - 5.5);
                    const double Lat1 = double(SideSign) * FMath::Max(Survey.Width(R1) + 250.0, Survey.Wall(R1, Run.SideIdx) - 5.5);
                    const FVector P0 = SuzukaRoadOffsetSurface(Survey, R0, Lat0, 5.0);
                    const FVector P1 = SuzukaRoadOffsetSurface(Survey, R1, Lat1, 5.0);
                    const FVector Mid = 0.5 * (P0 + P1);
                    const FRotator Rot = (P1 - P0).GetSafeNormal().Rotation();
                    const FTransform Xf(FRotator(FMath::Clamp(Rot.Pitch, -14.0, 14.0), Rot.Yaw, 0.0), Mid, FVector::OneVector);
                    switch (BoardSeq++ % 4)
                    {
                    case 0: SponsorSuzuka.Add(Xf);     break;
                    case 1: SponsorUnrealTour.Add(Xf); break;
                    case 2: SponsorGPSeries.Add(Xf);   break;
                    default: SponsorChrono.Add(Xf);    break;
                    }
                }
            }
        }

        // 4d. Pit-Lane 80 km/h Speed Limit Signs (Pit Entry & Pit Exit), Pit-Exit Light & 1 Hz FIA Timing Tower
        for (double SpeedStationM : {5535.0, 235.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(SpeedStationM));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, Wall + 82.0, -10.0);
            PitSpeedSigns.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(232.0));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, Wall + 88.0, -10.0);
            PitExitLights.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(188.0));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, Wall + 340.0, -12.0);
            FiaTimingTowers.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }

        // 4e. Track 3.1 / 3.2A: Beveled ArchKit Pit Wall Command Shelters + 2-stance multi-livery engineers,
        //     pit crews, overhead air-hose gantry booms, tyre trolleys, nitrogen carts & pit-box numbers 01-20!
        constexpr double SuzukaShelterWallOffCm = 325.0;
        constexpr double SuzukaApronWallOffCm   = 1320.0;
        constexpr double SuzukaFirstBoxStationM = 5605.0;
        constexpr double SuzukaBoxPitchM        = 18.0;
        static constexpr double PitStandStationsM[] = {5615.0, 5665.0, 5715.0, 5765.0, 12.0, 62.0, 112.0, 162.0};
        for (int32 Si = 0; Si < UE_ARRAY_COUNT(PitStandStationsM); ++Si)
        {
            const double StM = PitStandStationsM[Si];
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, Wall + SuzukaShelterWallOffCm, -8.0);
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
            const double StM = SuzukaFirstBoxStationM + double(Box - 1) * SuzukaBoxPitchM;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FVector ApronPos = SuzukaRoadOffsetSurface(Survey, Row, Wall + SuzukaApronWallOffCm, 0.0);
            const double TerZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, ApronPos.X, ApronPos.Y, ApronPos.Z);
            const FVector GroundPos(ApronPos.X, ApronPos.Y, FMath::Max(ApronPos.Z, TerZ));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const int32 TeamIdx = (Box - 1) % TrackSceneryMetrics::NumTeamLiveryPalettes;
            Wave3.AddPitNumberBoard(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos + FVector(0.0, 0.0, TrackSceneryMetrics::PitNumberBoardHeightCm), FVector::OneVector),
                Box);
            // Track 3.2A: Overhead FIA twin-hose pit gantry boom strictly along physical PitBuildings facades
            // (skipping the Race Control Tower gap at 5762..88 m so zero booms cantilever off thin air!)
            const double WrappedBoxM = WrapStationCm(StM) * 0.01;
            if ((WrappedBoxM >= 5580.0 && WrappedBoxM <= 5762.0) || (WrappedBoxM >= 88.0 && WrappedBoxM <= 168.0))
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

        // Track 3.1 / 3.2A: Flag marshals (2 stances), telephoto photographers (2 stances) & catch basins!
        for (int32 Bi = 0; Bi < Survey.Bends.Num(); ++Bi)
        {
            const FBendSpec& B = Survey.Bends[Bi];
            const double MidM = 0.5 * (B.EntryCm + B.ExitCm) * 0.01;
            if (FMath::Abs(MidM - SuzukaMeta::UnderpassCenterM) < 75.0 ||
                FMath::Abs(MidM - SuzukaMeta::OverpassCenterM) < 75.0)
                continue;
            const int32 OuterSide = B.SignedAngleRad > 0.0 ? -1 : +1;
            const int32 Row = Survey.SampleIndex(WrapStationCm(MidM));
            const double Wall = Survey.Wall(Row, OuterSide > 0 ? 1 : 0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const double FaceTrackYaw = Yaw + (OuterSide > 0 ? 180.0 : 0.0);
            const double BackOffCm = ((Bi % 2) == 0)
                ? TrackSceneryMetrics::MarshalBackWallOffsetCm
                : TrackSceneryMetrics::PhotographerBackWallOffsetCm;
            FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(OuterSide) * (Wall + BackOffCm), 0.0);
            Pos.Z = FMath::Max(Pos.Z, EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z));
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
        for (double BasinStM : { 240.0, 1260.0, 1820.0, 2420.0, 3140.0, 4120.0, 4480.0, 5040.0, 5580.0 })
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BasinStM));
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            for (int32 SideSign : {-1, +1})
            {
                const FVector BPos = SuzukaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Width(Row) + 114.0), -0.45);
                Wave3.StormCatchBasins.Emplace(FRotator(0.0, Yaw, 0.0), BPos, FVector::OneVector);
            }
        }

        // Track 3.1 Wave 2: 3D Corrugated W-Beam Armco runs along Suzuka straights & bends
        // (hugging Chaos walls at Wall + 6.5 cm, strictly skipping Crossover Bridge parapets & pit wall!).
        for (int32 Row = 0; Row < N; Row += 2)
        {
            const int32 RowNext = (Row + 2) % N;
            const double StM = Survey.StationsCm[Row] * 0.01;
            const bool bOnBridge = (StM >= SuzukaMeta::OverpassStartM - 14.0 && StM <= SuzukaMeta::OverpassEndM + 14.0)
                                || (StM >= SuzukaMeta::UnderpassStartM - 14.0 && StM <= SuzukaMeta::UnderpassEndM + 14.0);
            if (bOnBridge) continue;
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const bool bPitWall = (SideIdx == 1) && (StM >= 5540.0 || StM <= 245.0);
                if (bPitWall) continue;
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const double Lat0 = double(SideSign) * (Survey.Wall(Row, SideIdx) + 6.5);
                const double Lat1 = double(SideSign) * (Survey.Wall(RowNext, SideIdx) + 6.5);
                const FVector P0 = SuzukaRoadOffsetSurface(Survey, Row, Lat0, 0.0);
                const FVector P1 = SuzukaRoadOffsetSurface(Survey, RowNext, Lat1, 0.0);
                const FVector Mid = 0.5 * (P0 + P1);
                const FRotator DirRot = (P1 - P0).GetSafeNormal().Rotation();
                const double Yaw = DirRot.Yaw + (SideSign > 0 ? 180.0 : 0.0);
                const double Pitch = (SideSign > 0) ? -DirRot.Pitch : DirRot.Pitch;
                SuzukaArmcoWBeams.Emplace(FRotator(FMath::Clamp(Pitch, -8.0, 8.0), Yaw, 0.0), Mid, FVector::OneVector);
            }
        }
    }

    // -----------------------------------------------------------------------
    // 5. Galvanized Armco H-Posts + Reflectors (skipping concrete overpass parapets!)
    //    & Flush 3D Kerb Drainage Grates
    // -----------------------------------------------------------------------
    for (int32 Row = 0; Row < N; Row += 6)
    {
        const double StM = Survey.StationsCm[Row] * 0.01;
        if (StM >= SuzukaMeta::OverpassStartM - 10.0 && StM <= SuzukaMeta::OverpassEndM + 10.0)
            continue;
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
        for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
        {
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            const double Wall = Survey.Wall(Row, SideIdx);
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(SideSign) * (Wall + 24.0), -10.0);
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
        for (int32 Row = S0; Row <= S1; Row += 3)
        {
            const int32 W = Survey.WrapIndex(Row);
            const double Yaw = Survey.Along2D(W).Rotation().Yaw;
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, W, double(InnerSide) * (Survey.Width(W) + 114.0), -0.45);
            Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
        for (int32 Row = (S0 + S1) / 2; Row <= S1 + 8; Row += 4)
        {
            const int32 W = Survey.WrapIndex(Row);
            const double Yaw = Survey.Along2D(W).Rotation().Yaw;
            const FVector Pos = SuzukaRoadOffsetSurface(Survey, W, double(OuterSide) * (Survey.Width(W) + 114.0), -0.45);
            Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
    }

    // 5c. Track 1.0 Wave 3 FIA Safety & Broadcast Suite, Timing Loops & Concrete Gravel Retaining Lips
    {
        // Track 1.1 Wave 1: Outer-Arc-Length Segmented Tecpro High-Energy Barriers
        // True 2D outer arc-length stepping, outer-curve tangent alignment, 1.20 m single blocks on R < 60 m
        // (Hairpin R ~= 26 m, Casio Triangle), and analytical 0.0 cm inward intrusion clamping!
        struct FSuzukaTecpro { double StartM, EndM; int32 Side; };
        static constexpr FSuzukaTecpro TecproRuns[] = {
            { 425.0,  570.0, -1 }, // T1-T2 First Curve outer
            {2035.0, 2105.0, -1 }, // T8 Degner 1 outer
            {2180.0, 2230.0, -1 }, // T9 Degner 2 outer
            {2635.0, 2745.0, +1 }, // T11 Hairpin outer
            {3540.0, 3695.0, +1 }, // T13-T14 Spoon entry outer
            {4810.0, 4920.0, +1 }, // T15 130R high-speed outer
            {5125.0, 5190.0, -1 }, // T16 Casio Triangle heavy braking outer
        };
        for (const FSuzukaTecpro& T : TecproRuns)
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
                    const FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(T.Side) * (SafeFront + 40.0), -4.0);
                    OutGroundZCm = Pos.Z;
                    return true;
                });
        }

        // Upgraded Fully-Equipped FIA Marshal Posts & Broadcast TV Camera Towers (avoiding Crossover Bridge!)
        struct FSuzukaPostSpec { double StM; int32 Side; double BackCm; };
        static constexpr FSuzukaPostSpec MarshalSpecs[] = {
            { 465.0, -1, 360.0 }, { 995.0, +1, 360.0 }, {1590.0, +1, 360.0 },
            {2065.0, -1, 360.0 }, {2690.0, +1, 360.0 }, {3620.0, +1, 380.0 },
            {4380.0, -1, 360.0 }, {4860.0, +1, 380.0 }, {5165.0, -1, 360.0 },
        };
        for (const FSuzukaPostSpec& M : MarshalSpecs)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(M.StM));
            const double Wall = Survey.Wall(Row, M.Side > 0 ? 1 : 0);
            FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(M.Side) * (Wall + M.BackCm), 0.0);
            if (SuzukaMask.SampleFlags(Pos.X, Pos.Y) != 0u) continue;
            Pos.Z = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 10.0;
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (M.Side > 0 ? 180.0 : 0.0);
            Wave3.FiaMarshalPosts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 950.0});
        }

        static constexpr FSuzukaPostSpec TvTowerSpecs[] = {
            { 165.0, -1, 620.0 }, // Main Straight / T1 approach TV tower
            {1120.0, +1, 620.0 }, // S-Curves Esses hillside broadcast tower
            {1720.0, +1, 640.0 }, // Dunlop curve TV tower
            {2730.0, +1, 640.0 }, // Hairpin amphitheater TV tower
            {3740.0, +1, 660.0 }, // Spoon exit TV tower
            {4920.0, +1, 640.0 }, // 130R / Casio approach TV tower
            {5285.0, -1, 620.0 }, // Casio Triangle / Last Curve TV tower
        };
        for (const FSuzukaPostSpec& T : TvTowerSpecs)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(T.StM));
            const double Wall = Survey.Wall(Row, T.Side > 0 ? 1 : 0);
            FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(T.Side) * (Wall + T.BackCm), 0.0);
            if (SuzukaMask.SampleFlags(Pos.X, Pos.Y) != 0u) continue;
            Pos.Z = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 14.0;
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (T.Side > 0 ? 180.0 : 0.0);
            Wave3.TVCameraTowers.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1100.0});
        }

        // Low-Angle Apex Armored Camera Boxes + FIA Numbered Corner Signs (T1..T18)
        for (int32 Bi = 0; Bi < Survey.Bends.Num(); ++Bi)
        {
            const FBendSpec& B = Survey.Bends[Bi];
            const double ApexM = 0.5 * (B.EntryCm + B.ExitCm) * 0.01;
            const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
            const int32 OuterSide = -InnerSide;
            if (FMath::Abs(ApexM - SuzukaMeta::UnderpassCenterM) > 65.0 &&
                FMath::Abs(ApexM - SuzukaMeta::OverpassCenterM) > 65.0)
            {
                const int32 ApexRow = Survey.SampleIndex(WrapStationCm(ApexM));
                const FVector CamPos = SuzukaRoadOffsetSurface(Survey, ApexRow, double(InnerSide) * (Survey.Width(ApexRow) + 245.0), -1.0);
                const double CamYaw = Survey.Along2D(ApexRow).Rotation().Yaw + (InnerSide > 0 ? 180.0 : 0.0);
                Wave3.ApexCamBoxes.Emplace(FRotator(0.0, CamYaw, 0.0), CamPos, FVector::OneVector);

                const int32 EntryRow = Survey.SampleIndex(WrapStationCm(B.EntryCm * 0.01));
                const double Wall = Survey.Wall(EntryRow, OuterSide > 0 ? 1 : 0);
                FVector SignPos = SuzukaRoadOffsetSurface(Survey, EntryRow, double(OuterSide) * (Wall + 165.0), -8.0);
                SignPos.Z = FMath::Max(SignPos.Z, EvalSuzukaTerrainZCm(Survey, TerrainEval, SignPos.X, SignPos.Y, SignPos.Z) - 8.0);
                const double SignYaw = Survey.Along2D(EntryRow).Rotation().Yaw + (OuterSide < 0 ? 42.0 : 138.0);
                Wave3.AddCornerSign(FTransform(FRotator(0.0, SignYaw, 0.0), SignPos, FVector::OneVector), Bi + 1);
            }
        }

        // Static / Zero-Ghosting Windsocks at exposed high-speed zones
        static constexpr FSuzukaPostSpec Windsocks[] = {
            { 195.0, -1, 520.0 }, {1820.0, +1, 520.0 }, {3320.0, +1, 540.0 },
            {4420.0, -1, 520.0 }, {4960.0, +1, 540.0 },
        };
        for (const FSuzukaPostSpec& W : Windsocks)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(W.StM));
            const double Wall = Survey.Wall(Row, W.Side > 0 ? 1 : 0);
            FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(W.Side) * (Wall + W.BackCm), 0.0);
            if (SuzukaMask.SampleFlags(Pos.X, Pos.Y) != 0u) continue;
            Pos.Z = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 10.0;
            Wave3.Windsocks.Emplace(FRotator(0.0, 145.0, 0.0), Pos, FVector::OneVector);
        }

        // Flexible FIA Pit Entry & Pit Exit Delineator Bollards (Casio exit pit entry + T1 pit exit)
        for (int32 i = 0; i < 6; ++i)
        {
            const int32 RIn = Survey.SampleIndex(WrapStationCm(5330.0 + double(i) * 5.0));
            const FVector PIn = SuzukaRoadOffsetSurface(Survey, RIn, Survey.Width(RIn) + 170.0 + double(i) * 18.0, 0.0);
            Wave3.PitBollards.Emplace(FRotator::ZeroRotator, PIn, FVector::OneVector);
            const int32 ROut = Survey.SampleIndex(WrapStationCm(235.0 + double(i) * 5.0));
            const FVector POut = SuzukaRoadOffsetSurface(Survey, ROut, Survey.Width(ROut) + 235.0 - double(i) * 16.0, 0.0);
            Wave3.PitBollards.Emplace(FRotator::ZeroRotator, POut, FVector::OneVector);
        }

        // Flush FIA Timing-Loop Tar Cuts + Verge Junction Boxes (S/F, S1, S2, Back Straight Speed Trap, Pit-In)
        for (double StM : { 0.0, SuzukaMeta::Sector1EndM, SuzukaMeta::Sector2EndM, 4520.0, 5480.0 })
        {
            AppendSurveyTimingLoop(Wave3, Survey, StM, -1,
                [&Survey](int32 Row, double LatCm, double ZOffCm) { return SuzukaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm); });
        }

        // Track 1.1 Wave 1: Continuous Pure-Visual Spline-Extruded Concrete Gravel Retaining Lips
        // Exposed <= 5.0 cm, buried 4.0 cm, per-vertex elevation conformance, ZERO corner gaps, NoCollision!
        for (const SuzukaMeta::FSuzukaGravelZoneMeta& Z : SuzukaMeta::GravelZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            const double ApronFrac = Z.bDeepGravel ? 0.34 : 0.44;
            TArray<FVector> LipPts;
            for (double StM = Z.StartM + 3.0; StM <= Z.EndM - 3.0; StM += 2.0)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const double InnerEdge = Survey.Width(Row) + 207.0;
                const double WallSpan = Survey.Wall(Row, SideIdx) - InnerEdge;
                if (WallSpan <= 650.0)
                {
                    if (LipPts.Num() >= 2) AppendContinuousGravelRetainingLip(Wave3.ContinuousGravelLips, LipPts);
                    LipPts.Reset();
                    continue;
                }
                const double LipLat = InnerEdge + WallSpan * ApronFrac;
                LipPts.Add(SuzukaRoadOffsetSurface(Survey, Row, double(Z.Side) * LipLat, -1.5));
            }
            if (LipPts.Num() >= 2) AppendContinuousGravelRetainingLip(Wave3.ContinuousGravelLips, LipPts);
        }
    }

    // -----------------------------------------------------------------------
    // 6. Suzuka Race-Day Giant LED BigScreens (SM_SuzukaBigScreen)
    // -----------------------------------------------------------------------
    struct FSuzukaScreenSpec { double StationM; int32 Side; double BackFromWallCm; double YawBiasDeg; };
    static constexpr FSuzukaScreenSpec ScreenSpecs[] = {
        { 495.0, -1, 580.0, -24.0}, // T1-T2 First Curve bowl
        {1140.0, +1, 620.0, +26.0}, // S-Curves hillside amphitheater
        {1620.0, +1, 640.0, +24.0}, // Dunlop Curve
        {2685.0, +1, 620.0, +26.0}, // T11 Hairpin spectator bowl
        {3680.0, +1, 680.0, +24.0}, // T13-T14 Spoon Curve
        {5090.0, -1, 580.0, -22.0}, // T16 Casio Triangle entry (keeps Casio -> Ferris Wheel sightline 100% open!)
    };
    for (const FSuzukaScreenSpec& S : ScreenSpecs)
    {
        const int32 Row = Survey.SampleIndex(WrapStationCm(S.StationM));
        const double Wall = Survey.Wall(Row, S.Side > 0 ? 1 : 0);
        FVector Pos = SuzukaRoadOffsetSurface(Survey, Row, double(S.Side) * (Wall + S.BackFromWallCm), -20.0);
        if (SuzukaMask.SampleFlags(Pos.X, Pos.Y) != 0u) continue;
        Pos.Z = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 24.0;
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw + S.YawBiasDeg;
        BigScreens.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1400.0});
    }

    // -----------------------------------------------------------------------
    // 7. Iconic Suzuka Architectural Landmarks & Hero Static Nanite Ferris Wheel!
    //    Convention: Front faces +Y in UE (-Y in OBJ).
    //      - Left side (-1): Yaw = TrackYaw (so +Y faces right, toward track)
    //      - Right side (+1): Yaw = TrackYaw + 180 (so +Y faces left, toward track)
    // -----------------------------------------------------------------------
    auto PlaceLandmark = [&](double StationM, int32 Side, double BackFromWallCm, double ExtraYawDeg,
                             double ZOffsetCm, double ExclRadiusCm, TArray<FTransform>& Dest,
                             FVector Scale = FVector::OneVector)
    {
        const int32 Row = Survey.SampleIndex(WrapStationCm(StationM));
        const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
        const FVector Base = SuzukaRoadOffsetSurface(Survey, Row, double(Side) * (Wall + BackFromWallCm), 0.0);
        const double TerrainZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
        // Seat solidly into terrain (buildings have -380..-600 cm deep concrete foundations!)
        const double AnchorZ = FMath::Max(Base.Z, TerrainZ) + ZOffsetCm;
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (Side > 0 ? 180.0 : 0.0) + ExtraYawDeg;
        Dest.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, AnchorZ), Scale);
        ForestExclusions.Add({FVector2D(Base.X, Base.Y), ExclRadiusCm});
    };

    // (a) HERO ICONIC SUZUKA FERRIS WHEEL (Wave 2C Photorealistic Split Static Base + Slowly Rotating Wheel!)
    //     Positioned cleanly on the NE skyline past the Main Grandstand / Casio-Paddock park at
    //     (X = +925 m, Y = +175 m), 89 m clear of every track edge, oriented Yaw = +66 deg so the
    //     full circular spoked wheel & 28 chamfered weathered capsules read unmistakably in open sky
    //     from the Starting Grid, Main Grandstand, Casio Triangle AND Hero Showcase Camera 0!
    {
        constexpr double WheelX = 92500.0;
        constexpr double WheelY = 17500.0;
        const double WheelTerZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, WheelX, WheelY, 1100.0);
        FerrisWheels.Emplace(FRotator(0.0, 66.0, 0.0), FVector(WheelX, WheelY, WheelTerZ - 35.0), FVector::OneVector);
        ForestExclusions.Add({FVector2D(WheelX, WheelY), 7000.0});
    }

    // (b) Authentic Multi-Tier Suzuka FIA Pit Complex & Garages (Right side of Main Straight, s=-250..+200 m)
    PlaceLandmark(5618.0, +1, 2050.0, 0.0, -35.0, 6000.0, PitBuildings);
    PlaceLandmark(5722.0, +1, 2050.0, 0.0, -35.0, 6000.0, PitBuildings);
    PlaceLandmark( 128.0, +1, 2050.0, 0.0, -35.0, 6000.0, PitBuildings);

    // (c) Suzuka Race Control & Vertical LED Timing Tower overlooking Start/Finish
    PlaceLandmark(  28.0, +1, 1980.0, 0.0, -35.0, 3400.0, ControlTowers);

    // (d) Tiered Covered Main Straight Grandstands (Left side of Main Straight, V1/V2; open sky window beyond +60 m for Ferris Wheel!)
    PlaceLandmark(5612.0, -1, 1540.0, 0.0, -35.0, 5600.0, MainStands);
    PlaceLandmark(5708.0, -1, 1540.0, 0.0, -35.0, 5600.0, MainStands);
    PlaceLandmark(  14.0, -1, 1540.0, 0.0, -35.0, 5600.0, MainStands);

    // (e) Authentic Suzuka Spectator Bank Grandstands (T1 First Curve, Esses-Dunlop-Degner, Hairpin, Spoon, Casio!)
    // Track 3.0 Wave 2: Fill the 2.17 km Esses-to-Dunlop grandstand gap (472..2642 m) with 5 terraced stands!
    PlaceLandmark( 472.0, -1, 1480.0, -6.0, -45.0, 4800.0, BankStands); // T1 First Curve outer stand
    PlaceLandmark( 690.0, -1, 1620.0, -4.0, -45.0, 4800.0, BankStands); // T2 exit terraced stand
    PlaceLandmark(1010.0, +1, 1680.0, +6.0, -50.0, 4800.0, BankStands); // T3-T4 Esses hillside stand
    PlaceLandmark(1280.0, -1, 1640.0, -6.0, -50.0, 4800.0, BankStands); // T5 Esses outer stand
    PlaceLandmark(1560.0, +1, 1680.0, +4.0, -50.0, 4800.0, BankStands); // T7 Dunlop terraced stand
    PlaceLandmark(2010.0, -1, 1640.0, -4.0, -50.0, 4800.0, BankStands); // T8 Degner 1 hillside stand
    PlaceLandmark(2642.0, +1, 1520.0, +4.0, -45.0, 4800.0, BankStands); // T11 Hairpin entry stand
    PlaceLandmark(2722.0, +1, 1520.0, -6.0, -45.0, 4800.0, BankStands); // T11 Hairpin exit stand
    PlaceLandmark(3645.0, +1, 1580.0, +4.0, -45.0, 4800.0, BankStands); // T13-T14 Spoon viewing stand
    PlaceLandmark(5215.0, -1, 1480.0, -6.0, -45.0, 4800.0, BankStands); // T16-T17 Casio Triangle outer stand
    PlaceLandmark(5365.0, -1, 1500.0, -4.0, -45.0, 4800.0, BankStands); // T18 Last Curve outer stand

    // Track 3.0 Wave 2: Iconic Suzuka Dunlop Tyre Arch, 2 FIA Pedestrian Footbridges, Motopia Coaster & Dusk Floodlights!
    {
        // Dunlop Tyre Arch spanning Dunlop crest (St=1710 m, Z_soffit=670 cm >= 620 cm!)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(1710.0));
            const double WallL = Survey.Wall(Row, 0);
            const double WallR = Survey.Wall(Row, 1);
            const double MidLat = 0.5 * (WallR - WallL);
            const double ScaleY = FMath::Max(1.0, (WallL + WallR + 360.0) / 2800.0);
            const FVector Base = SuzukaRoadOffsetSurface(Survey, Row, MidLat, 0.0);
            Wave3.SuzukaDunlopArches.Emplace(
                FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0),
                Base, FVector(1.0, ScaleY, 1.0));
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), 2400.0});
        }
        // 2 FIA Pedestrian Footbridges at T1 approach (280 m) & Casio exit (5380 m)
        for (double BrStM : {280.0, 5380.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BrStM));
            const double WallL = Survey.Wall(Row, 0);
            const double WallR = Survey.Wall(Row, 1);
            const double MidLat = 0.5 * (WallR - WallL);
            const double ScaleY = FMath::Max(1.0, (WallL + WallR + 380.0) / 3160.0);
            const FVector Base = SuzukaRoadOffsetSurface(Survey, Row, MidLat, 0.0);
            Wave3.PedestrianBridges.Emplace(
                FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0),
                Base, FVector(1.0, ScaleY, 1.0));
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), 2200.0});
        }
        // Suzuka Motopia Amusement Park Coaster & Hotel silhouette flanking the Ferris Wheel
        {
            const double CX = 97500.0, CY = 12800.0;
            const double CZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, CX, CY, 1050.0) - 40.0;
            Wave3.SuzukaMotopiaCoasters.Emplace(FRotator(0.0, -138.0, 0.0), FVector(CX, CY, CZ), FVector(1.05));
            ForestExclusions.Add({FVector2D(CX, CY), 4200.0});
        }
        // Dusk-reactive stadium LED floodlight masts (0 dynamic UE lights; driven by MPC_TrackVenueLighting)
        for (const TPair<double, int32>& FM : TArray<TPair<double, int32>>{
            {5600.0, +1}, {5700.0, +1}, {40.0, +1}, {140.0, +1}, {2660.0, +1}, {5180.0, -1}})
        {
            PlaceLandmark(FM.Key, FM.Value, 920.0, 0.0, -25.0, 1200.0, Wave3.FloodlightMasts);
        }
    }

    // -----------------------------------------------------------------------
    // 7a. Track 1.0 Wave 2: Figure-8 Crossover Bridge Precision Architectural Finish
    //     (Box-girder fascia trims + bolted splice plates + downspouts, chamfered elastomeric
    //      bearing piers strictly clear of underpass walls, tunnel crash pads, recessed soffit LED
    //      light strips & stepped embankment wing walls) + Low-Overhead Seated Spectators!
    // -----------------------------------------------------------------------
    {
        // 1. Overpass Box-Girder Architectural Fascia Trim, Bolted Splice Plates & Downspouts (both bridge sides!)
        for (double StM = SuzukaMeta::OverpassStartM - 4.0; StM <= SuzukaMeta::OverpassEndM + 4.0; StM += 12.0)
        {
            const int32 R0 = Survey.SampleIndex(WrapStationCm(StM - 6.0));
            const int32 R1 = Survey.SampleIndex(WrapStationCm(StM + 6.0));
            const int32 RM = Survey.SampleIndex(WrapStationCm(StM));
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                // Track 3.0 Wave 0: seat girder fascia cleanly outside Out.Structures cornice rib (Wall+70)
                // to eliminate intersecting/Z-fighting bridge fascia geometry.
                const double Lat = double(SideSign) * (Survey.Wall(RM, SideIdx) + 68.0);
                const FVector P0 = SuzukaRoadOffsetSurface(Survey, R0, Lat, -4.0);
                const FVector P1 = SuzukaRoadOffsetSurface(Survey, R1, Lat, -4.0);
                const FVector Mid = 0.5 * (P0 + P1);
                const FRotator DirRot = (P1 - P0).GetSafeNormal().Rotation();
                // Front fascia faces -Y in OBJ = +Y in UE: SideSign<0 (left outer faces -Right -> Yaw+180), SideSign>0 (right outer faces +Right -> Yaw)
                const double Yaw = DirRot.Yaw + (SideSign < 0 ? 180.0 : 0.0);
                const double Pitch = (SideSign < 0) ? -DirRot.Pitch : DirRot.Pitch;
                BridgeGirderTrims.Emplace(FRotator(FMath::Clamp(Pitch, -10.0, 10.0), Yaw, 0.0), Mid, FVector::OneVector);
            }
        }

        // 2. 4 Chamfered Concrete Bridge Abutment Bearing Piers with Elastomeric Bearings & Downspouts
        //    Placed flanking the underpass retaining walls (strictly >= 12.0 m from underpass CL -> zero intrusion!)
        //    Track 3.0 Wave 0: scale Z to exact (SoffitZ - BaseZ) / 648.0 cm so elastomeric bearings seat
        //    flush against the overpass box-girder soffit (closes the 20-24 cm vertical air gap!).
        for (double PierStM : {SuzukaMeta::OverpassCenterM - 16.5, SuzukaMeta::OverpassCenterM + 16.5})
        {
            const int32 PRow = Survey.SampleIndex(WrapStationCm(PierStM));
            const double PYaw = Survey.Along2D(PRow).Rotation().Yaw;
            for (int32 SideSign : {-1, +1})
            {
                const double Lat = double(SideSign) * (Survey.Wall(PRow, SideSign > 0 ? 1 : 0) - 210.0);
                const FVector P = SuzukaRoadOffsetSurface(Survey, PRow, Lat, 0.0);
                const double LocalSoffitZCm = P.Z - SuzukaMeta::BridgeDeckThicknessCm + 2.0;
                const double BaseZCm = SuzukaMeta::UnderpassZCm - 2.0;
                const double PierScaleZ = FMath::Clamp((LocalSoffitZCm - BaseZCm) / 648.0, 0.96, 1.12);
                BridgeBearingPiers.Emplace(FRotator(0.0, PYaw, 0.0),
                    FVector(P.X, P.Y, BaseZCm), FVector(1.0, 1.0, PierScaleZ));
            }
        }

        // 3. Underpass Bridge-Tunnel Crash Cushion Pads (strictly behind underpass barrier face at Wall + 32 cm!)
        for (double StM = 2296.0; StM <= 2328.0; StM += 4.2)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const FVector P = SuzukaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 32.0), 0.0);
                UnderpassCrashPads.Emplace(FRotator(0.0, Yaw + (SideSign > 0 ? 180.0 : 0.0), 0.0), P, FVector::OneVector);
            }
        }

        // 4. Recessed Under-Bridge Linear LED Tunnel Light Troughs tucked flush under the soffit!
        //    Track 3.0 Wave 0: clip analytically to physical 60.07 deg skewed bridge soffit footprint
        //    with 235 cm end margin (>= 200 cm half-strip length) so ZERO fixtures ever float in open air!
        {
            const int32 OverRow = Survey.SampleIndex(WrapStationCm(SuzukaMeta::OverpassCenterM));
            const double OverSoffitHalfW = 0.5 * (Survey.Wall(OverRow, 0) + Survey.Wall(OverRow, 1)) + 48.0;
            for (double Lat : {-420.0, +420.0})
            {
                double MinStM = 0.0, MaxStM = 0.0;
                EvalCrossoverSoffitSpanM(
                    SuzukaMeta::UnderpassCenterM,
                    SuzukaMeta::CrossingAngleDeg,
                    OverSoffitHalfW,
                    Lat,
                    235.0,
                    MinStM,
                    MaxStM);
                if (MaxStM < MinStM) continue;
                const int32 NumFixtures = FMath::Max(1, FMath::FloorToInt((MaxStM - MinStM) / 4.4) + 1);
                for (int32 Fi = 0; Fi < NumFixtures; ++Fi)
                {
                    const double Alpha = (NumFixtures > 1) ? (double(Fi) / double(NumFixtures - 1)) : 0.5;
                    const double StM = FMath::Lerp(MinStM, MaxStM, Alpha);
                    const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                    const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
                    const FVector P = SuzukaRoadOffsetSurface(Survey, Row, Lat, 0.0);
                    UnderpassLightStrips.Emplace(FRotator(0.0, Yaw, 0.0),
                        FVector(P.X, P.Y, SuzukaMeta::OverpassSoffitZCm + 2.0), FVector::OneVector);
                }
            }
        }

        // 5. Stepped Concrete Wing-Wall Embankment Buttresses smoothly blending portal ends into Mie hillsides!
        for (double EndStM : {2282.0, 2342.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(EndStM));
            const double BaseYaw = Survey.Along2D(Row).Rotation().Yaw + ((EndStM < 2312.0) ? 180.0 : 0.0);
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const FVector P = SuzukaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 125.0), 0.0);
                SlopeRetainingWings.Emplace(FRotator(0.0, BaseYaw, 0.0), P, FVector::OneVector);
            }
        }

        // 6. Low-Overhead Seated Japanese Spectator Clusters (bCastShadow=false) on Main & Bank Grandstands!
        auto PopulateSuzukaStandCrowd = [&](const TArray<FTransform>& Stands,
                                            const TArray<TPair<double, double>>& Bays,
                                            int32 NumRows, double ObjY0, double ObjRowDy,
                                            double Z0, double RowDz)
        {
            for (const FTransform& SXf : Stands)
            {
                for (int32 r = 0; r < NumRows; ++r)
                {
                    const double LocalUeY = -(ObjY0 + double(r) * ObjRowDy);
                    const double LocalZ = Z0 + double(r) * RowDz + 16.0;
                    for (const TPair<double, double>& Bay : Bays)
                    {
                        for (double lx = Bay.Key + 290.0; lx <= Bay.Value - 290.0; lx += 540.0)
                        {
                            const FVector WorldPos = SXf.TransformPosition(FVector(lx, LocalUeY, LocalZ));
                            SuzukaSpectators.Emplace(SXf.GetRotation(), WorldPos, FVector::OneVector);
                        }
                    }
                }
            }
        };
        PopulateSuzukaStandCrowd(
            MainStands,
            { {-4240.0, -3310.0}, {-3090.0, -1710.0}, {-1490.0, -110.0}, {+110.0, +1490.0}, {+1710.0, +3090.0}, {+3310.0, +4240.0} },
            13, -680.0, 116.0, 290.0, 56.0);
        PopulateSuzukaStandCrowd(
            BankStands,
            { {-3140.0, -1700.0}, {-1500.0, -100.0}, {+100.0, +1500.0}, {+1700.0, +3140.0} },
            10, -590.0, 110.0, 235.0, 54.0);
    }

    // -----------------------------------------------------------------------
    // 7b. Wave 2B FIA-Authentic Trackside Recovery Bays & Bustling Rear Paddock!
    //     Strictly outside barriers & crossover corridor (NoCollision Nanite ISMs).
    // -----------------------------------------------------------------------
    {
        auto PlaceSuzukaOperational = [&](double StationM, int32 Side, double BackFromWallCm, double ExtraYawDeg,
                                          double ExclRadiusCm, TArray<FTransform>& Dest)
        {
            if (FMath::Abs(StationM - SuzukaMeta::UnderpassCenterM) < 85.0 ||
                FMath::Abs(StationM - SuzukaMeta::OverpassCenterM) < 85.0)
            {
                return;
            }
            const int32 Row = Survey.SampleIndex(WrapStationCm(StationM));
            const double Wall = Survey.Wall(Row, Side > 0 ? 1 : 0);
            const FVector Base = SuzukaRoadOffsetSurface(Survey, Row, double(Side) * (Wall + BackFromWallCm), 0.0);
            if (SuzukaMask.SampleFlags(Base.X, Base.Y) != 0u) return;
            const double TerrainZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + ExtraYawDeg;
            Dest.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, TerrainZ - 12.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), ExclRadiusCm});
        };

        // FIA Recovery Bays (0 = Telehandler Crane, 1 = Flatbed Recovery Truck, 2 = Medical Intervention Van)
        struct FSuzukaRecoverySpec { double StationM; int32 Side; double BackCm; double YawDeg; int32 Kind; };
        static constexpr FSuzukaRecoverySpec SuzukaRecoveryBays[] = {
            { 205.0, +1, 1280.0,  170.0, 2 }, // Pit Exit FIA medical intervention van
            { 445.0, -1, 1080.0,   18.0, 0 }, // T1 First Curve recovery telehandler crane
            { 482.0, -1, 1120.0,   -8.0, 1 }, // T1 First Curve flatbed recovery truck
            {1120.0, +1, 1120.0,  160.0, 0 }, // S-Curves recovery telehandler crane
            {1650.0, +1, 1140.0,  172.0, 2 }, // Dunlop FIA medical intervention van
            {2065.0, -1, 1120.0,   20.0, 0 }, // Degner 1 recovery telehandler crane
            {2102.0, -1, 1160.0,   -6.0, 1 }, // Degner 1 flatbed recovery truck
            {2665.0, +1, 1120.0,  158.0, 0 }, // T11 Hairpin recovery crane
            {2702.0, +1, 1150.0,  176.0, 1 }, // T11 Hairpin flatbed recovery truck
            {2738.0, +1, 1150.0,  166.0, 2 }, // T11 Hairpin FIA medical van
            {3620.0, +1, 1180.0,  160.0, 0 }, // T13 Spoon Curve recovery crane
            {3662.0, +1, 1200.0,  174.0, 1 }, // T13 Spoon Curve flatbed recovery truck
            {5180.0, -1, 1080.0,   18.0, 0 }, // T16 Casio Triangle recovery crane
            {5222.0, -1, 1120.0,   -8.0, 1 }, // T16 Casio Triangle flatbed recovery truck
            {5262.0, -1, 1120.0,    8.0, 2 }, // T16 Casio Triangle FIA medical van
        };
        for (const FSuzukaRecoverySpec& R : SuzukaRecoveryBays)
        {
            if (R.Kind == 0) PlaceSuzukaOperational(R.StationM, R.Side, R.BackCm, R.YawDeg, 1300.0, RecoveryTelehandlers);
            else if (R.Kind == 1) PlaceSuzukaOperational(R.StationM, R.Side, R.BackCm, R.YawDeg, 1200.0, RecoveryFlatbeds);
            else PlaceSuzukaOperational(R.StationM, R.Side, R.BackCm, R.YawDeg, 1200.0, MedicalVans);
        }

        // Suzuka Rear Paddock behind the multi-story SM_SuzukaPitBuilding & Race Control Tower!
        // Track 1.1 Wave 1: Fill the empty green meadow behind Race Control Tower with paved GP paddock
        // apron + modular 2-story FIA Team Hospitality units, extra team transporters & tyre racks!
        for (double StM : {5550.0, 5586.0, 5616.0, 5646.0, 5676.0, 5706.0, 5736.0, 5766.0, 22.0, 56.0, 88.0, 122.0, 156.0, 188.0})
        {
            PlaceSuzukaOperational(StM, +1, 3850.0, 90.0, 1500.0, RaceTransporters);
            PlaceSuzukaOperational(StM + 6.0, +1, 3260.0, 0.0, 500.0, TyreRacks);
        }
        for (double StM : {5570.0, 5608.0, 5652.0, 5704.0, 5756.0, 32.0, 98.0, 148.0})
        {
            PlaceSuzukaOperational(StM, +1, 4780.0, 0.0, 1400.0, HospitalityTents);
        }
        int32 HospSeq = 0;
        for (double StM : {5565.0, 5605.0, 5645.0, 5685.0, 5725.0, 5765.0, 18.0, 62.0, 108.0, 155.0})
        {
            if ((HospSeq++ % 2) == 0) PlaceSuzukaOperational(StM, +1, 5650.0, 180.0, 1600.0, Wave3.PaddockHospitalityA);
            else PlaceSuzukaOperational(StM, +1, 5650.0, 180.0, 1600.0, Wave3.PaddockHospitalityB);
        }
        PlaceSuzukaOperational(5782.0, +1, 3420.0, 180.0, 1200.0, MedicalVans);

        // Track 1.1 Wave 1: Pure-visual NoCollision Paddock Tarmac Apron behind Pit Building & Race Control Tower
        {
            FBatch PaddockApron;
            const FLinearColor ApronCol(0.072f, 0.075f, 0.080f, 1.0f);
            // Track 3.0 Wave 0/3: subdivide Suzuka paddock apron into 6 m x 6 m terrain-conforming patches
            // (eliminates floating/clipping single 36.5 m wide quads on undulating Mie slope!).
            auto EmitConformingApron = [&](double StartStM, double EndStM)
            {
                constexpr double AlongStepM = 6.0;
                constexpr int32 LatSteps = 6;
                for (double StM = StartStM; StM < EndStM; StM += AlongStepM)
                {
                    const double StNext = FMath::Min(EndStM, StM + AlongStepM);
                    const int32 R0 = Survey.SampleIndex(WrapStationCm(StM));
                    const int32 R1 = Survey.SampleIndex(WrapStationCm(StNext));
                    auto Pt = [&](int32 R, double Lat) -> FVector
                    {
                        FVector P = SuzukaRoadOffsetSurface(Survey, R, Lat, 0.0);
                        P.Z = EvalSuzukaTerrainZCm(Survey, TerrainEval, P.X, P.Y, P.Z) + 4.5;
                        return P;
                    };
                    const double L0 = Survey.Wall(R0, 1) + 2750.0, L1 = Survey.Wall(R0, 1) + 6400.0;
                    const double M0 = Survey.Wall(R1, 1) + 2750.0, M1 = Survey.Wall(R1, 1) + 6400.0;
                    for (int32 K = 0; K < LatSteps; ++K)
                    {
                        const double T0 = double(K) / double(LatSteps);
                        const double T1 = double(K + 1) / double(LatSteps);
                        const double La = FMath::Lerp(L0, L1, T0), Lb = FMath::Lerp(L0, L1, T1);
                        const double Ma = FMath::Lerp(M0, M1, T0), Mb = FMath::Lerp(M0, M1, T1);
                        PaddockApron.Quad(Pt(R0, Lb), Pt(R1, Mb), Pt(R1, Ma), Pt(R0, La), ApronCol);
                        PaddockApron.UVs.Append({FVector2D(0, T1), FVector2D(1, T1), FVector2D(1, T0), FVector2D(0, T0)});
                    }
                }
            };
            EmitConformingApron(5535.0, 5805.0);
            EmitConformingApron(0.0, 210.0);
            if (!PaddockApron.Indices.IsEmpty())
            {
                auto* ApronComp = NewObject<UProceduralMeshComponent>(&Track, TEXT("SuzukaPaddockApronVisual"));
                ApronComp->SetMobility(EComponentMobility::Static);
                ApronComp->SetupAttachment(VisualRoot);
                ApronComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                ApronComp->SetGenerateOverlapEvents(false);
                ApronComp->SetCanEverAffectNavigation(false);
                ApronComp->SetCastShadow(false);
                ApronComp->bVisibleInRayTracing = false;
                ApronComp->bAffectDistanceFieldLighting = false;
                PaddockApron.Publish(ApronComp, false, 0);
                if (auto* Mat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/ArchKit/Materials/MI_Arch_Concrete.MI_Arch_Concrete")))
                {
                    ApronComp->SetMaterial(0, Mat);
                }
                ApronComp->RegisterComponent();
            }
        }

        // Contender A: Continuous 360-deg Polar Vista Amphitheater + Track-SDF Segregated Coastal Skyline!
        // Retires corner-pinched discrete MieHill / SuzukaMountain cards (which pinched T1 at 154 m and Spoon
        // at 107 m with 3-layer city/treeline interpenetration) in favor of:
        //   - Band 1 (Front >= 270 m): 360-deg perimeter conifer treeline collar (zero hill overlap)
        //   - Band 2 (Front >= 560 m, East coastal sector): Rebuilt low-rise 5-20 m coastal Suzuka City
        //   - Band 3 (East): Wide shimmering Ise Bay coastal ocean horizon
        //   - Band 4 (Front >= 958 m, West/NW/SW): Single welded 360-deg VistaRing_Suzuka Nanite amphitheater
        //     with 2048x512 eroded DEM atlas & live 8-step pixel-shader heightfield shadow raymarching!
        {
            const FBox B = Survey.BoundsCm;
            const FVector2D Ctr = FVector2D(B.GetCenter().X, B.GetCenter().Y);
            const double HalfX = 0.5 * (B.Max.X - B.Min.X);

            // Single continuous 360-deg welded Nanite Vista Amphitheater (1 draw call, zero VSM/WPO/RT/DF)
            Wave3.SkylineVistaRingAssetPath =
                TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_VistaRing_Suzuka.SM_ArchKit_Skyline_VistaRing_Suzuka");

            // Motopia amusement park low-poly pavilion silhouettes framing the Suzuka Ferris Wheel at (92500, 17500)
            struct FParkSpec { double X, Y, Yaw, Scale; };
            static constexpr FParkSpec ParkSpecs[] = {
                { 97200.0, 15200.0, -145.0, 1.05 },
                { 95800.0, 21800.0, -120.0, 0.95 },
                { 88600.0, 22400.0,  -95.0, 1.00 },
                {100500.0, 18900.0, -160.0, 1.10 },
            };
            for (const FParkSpec& P : ParkSpecs)
            {
                const double PZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, P.X, P.Y, 0.0) - 40.0;
                Wave3.SkylineParkPavilions.Emplace(FRotator(0.0, P.Yaw, 0.0), FVector(P.X, P.Y, PZ), FVector(P.Scale));
            }

            // Band 2: Low-rise coastal Suzuka City along East/NE/SE coastal plain (strictly cleared >= 560 m from track!)
            constexpr int32 NumCoastalTownClusters = 7;
            for (int32 Ci = 0; Ci < NumCoastalTownClusters; ++Ci)
            {
                const double Ang = FMath::DegreesToRadians(-54.0 + double(Ci) * 18.0);
                const FVector2D Pt = TourHorizonLayout::ResolveClearedHorizonPointCm(
                    Survey, Ctr, Ang,
                    TourHorizonLayout::CoastalTownFrontClearanceCm + double(Ci % 2) * 5500.0,
                    TourHorizonLayout::SuzukaCityHalfDepthCm);
                const double UZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, 0.0) - 220.0;
                Wave3.SkylineSuzukaCities.Emplace(
                    FRotator(0.0, FMath::RadiansToDegrees(Ang) + 90.0, 0.0),
                    FVector(Pt.X, Pt.Y, UZ), FVector(1.0, 1.0, 1.0));
            }

            // Band 3: Wide Ise Bay coastal water horizon east of Turn 1 & Main Straight (extending out to Chita headland)
            Wave3.SkylineIseBayWaters.Emplace(
                FRotator(0.0, 90.0, 0.0),
                FVector(Ctr.X + HalfX + 155000.0, Ctr.Y, -780.0),
                FVector(1.65, 1.85, 1.0));

            // Band 1: Complete 360-deg Mie hillside perimeter treeline collar strictly cleared >= 270 m from track!
            constexpr int32 NumSuzWalls = 52;
            for (int32 Wi = 0; Wi < NumSuzWalls; ++Wi)
            {
                const double Ang = double(Wi) * (UE_DOUBLE_TWO_PI / double(NumSuzWalls));
                const FVector2D Pt = TourHorizonLayout::ResolveClearedHorizonPointCm(
                    Survey, Ctr, Ang,
                    TourHorizonLayout::TreelineFrontClearanceCm + double(Wi % 2) * TourHorizonLayout::TreelineStaggerCm,
                    TourHorizonLayout::DefaultConiferWallHalfDepthCm);
                const double WZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, 0.0) - 140.0;
                HybridConiferSkylineWalls.Emplace(
                    FRotator(0.0, FMath::RadiansToDegrees(Ang) + 90.0, 0.0),
                    FVector(Pt.X, Pt.Y, WZ), FVector(1.42, 1.18, 1.32));
            }
            Wave3.SkylineFarTreeWallStartCullCm = 200000;
            Wave3.SkylineFarTreeWallEndCullCm = 265000;
        }
    }

    // Keep Crossover Bridge corridor & Main Straight / Paddock / Ferris Wheel sightline cleanly OPEN!
    ForestExclusions.Add({FVector2D(SuzukaMeta::CrossingXCm, SuzukaMeta::CrossingYCm), 7200.0});
    for (double PaddockM : {5540.0, 5600.0, 5660.0, 5720.0, 5780.0, 30.0, 90.0, 150.0, 210.0})
    {
        const int32 R = Survey.SampleIndex(WrapStationCm(PaddockM));
        const FVector P = Survey.Line[R];
        ForestExclusions.Add({FVector2D(P.X, P.Y), 6400.0});
    }
    // Sightline cone between Starting Grid / Main Grandstand and Ferris Wheel at (92500, 17500)
    ForestExclusions.Add({FVector2D(84500.0, 14500.0), 6800.0});

    // -----------------------------------------------------------------------
    // 8. Wave 2C Japanese Autumn Afternoon Foliage (<= 7,200 instances, 100% CC-BY Botanical
    //    + 4-Tree Fused Mie Canopy Clusters — ZERO legacy opaque procedural trees!)
    //    Dense Japanese Sugi Cedars & Pines with tasteful ~14% desaturated autumn Momiji
    //    Maple accents framing Esses, Dunlop, Degner, Hairpin, 200R, Spoon & Main Grandstand hills!
    // -----------------------------------------------------------------------
    {
        FRandomStream Rng(58072026);
        constexpr double CellCm = 880.0;        // 8.8 m spatial thinning for dense near/mid hillside walls
        constexpr double ClusterCellCm = 1650.0; // 16.5 m spatial thinning for 4-tree fused Mie hillside clusters
        TSet<FIntPoint> Occupied;
        TSet<FIntPoint> OccupiedClusters;
        Occupied.Reserve(7600);
        OccupiedClusters.Reserve(3200);
        int32 TotalTreeCount = 0;

        auto IsClearForTree = [&](double X, double Y, double MinBorderM, double MinBarrierM) -> bool
        {
            if (SuzukaMask.SampleFlags(X, Y) != 0u) return false;
            if (SuzukaMask.BorderDistM(X, Y) < MinBorderM) return false;
            if (SuzukaMask.BarrierDistM(X, Y) < MinBarrierM) return false;
            for (const FSuzukaExclusionCircle& E : ForestExclusions)
            {
                const double D2 = FMath::Square(X - E.CenterCm.X) + FMath::Square(Y - E.CenterCm.Y);
                if (D2 < FMath::Square(E.RadiusCm)) return false;
            }
            return true;
        };

        constexpr double BroadBeechFallbackHalfExtentCm = 520.0;
        constexpr double BroadBeechMinWallClearCm = 50.0;
        const UStaticMesh* BroadBeechMesh = LoadObject<UStaticMesh>(
            nullptr, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"));
        double BroadBeechHalfXCm = BroadBeechFallbackHalfExtentCm;
        double BroadBeechHalfYCm = BroadBeechFallbackHalfExtentCm;
        if (BroadBeechMesh)
        {
            const FBox B = ComputeExactStaticMeshLocalBounds(BroadBeechMesh);
            BroadBeechHalfXCm = FMath::Max(FMath::Abs(B.Min.X), FMath::Abs(B.Max.X));
            BroadBeechHalfYCm = FMath::Max(FMath::Abs(B.Min.Y), FMath::Abs(B.Max.Y));
        }

        auto TryPlantTree = [&](double X, double Y, double HeightCm, bool bCastShadow, bool bTryShrub)
        {
            if (TotalTreeCount >= SuzukaMaxAutumnTrees) return;
            bool bCov = false;
            const double FallbackM = Survey.FallbackHeightM(X, Y, bCov);
            if (!bCov) return;
            const double BorderM = SuzukaMask.BorderDistM(X, Y);
            // Wave 2 Hybrid C+B tiering: Near (<= 75 m shadow) & Mid (75..135 m shadowless) use Dual-Layer
            // Hybrid Sugi Cedar, Scots Pine, Momiji Autumn Maple (0 extra broadleaf textures!) & Birch;
            // Far (> 135 m) uses 100%-opaque 4-tree fused Mie Conifer & Momiji Far Groves!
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
            const double GroundCm = EvalSuzukaTerrainZCm(Survey, TerrainEval, X, Y, FallbackM * 100.0);
            ++TotalTreeCount;

            const double ScaleZ = HeightCm / 1000.0;
            const double ScaleXY = ScaleZ * Rng.FRandRange(0.92, 1.20);
            const FRotator Rot(Rng.FRandRange(-2.0, 2.0), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.0, 2.0));
            // Embed root -65 cm into Mie hillside terrain so zero trunks ever float on slopes
            const FVector Loc(X, Y, GroundCm - 65.0);

            const float SpeciesRoll = Rng.FRand();
            if (bUseSingleTree)
            {
                if (SpeciesRoll < 0.16f)
                {
                    const double MapleScaleXY = ScaleXY * 0.96;
                    const FTransform Xf(Rot, Loc, FVector(MapleScaleXY, MapleScaleXY, ScaleZ * 0.90));
                    const bool bTall = (SpeciesRoll >= 0.08f);
                    // Gate wide-crowned Momiji maples near track corridors so canopies never overhang Survey.Wall.
                    if (!bTall && BorderM < 25.0 && !IsFootprintClearOfCircuitCorridor(
                            Survey, FVector2D(X, Y), Rot.Yaw,
                            BroadBeechHalfXCm * MapleScaleXY, BroadBeechHalfYCm * MapleScaleXY,
                            BroadBeechMinWallClearCm, &SuzukaMask))
                    {
                        --TotalTreeCount;
                        return;
                    }
                    if (bCastShadow) (bTall ? NearMapleTall : NearMaple).Add(Xf);
                    else (bTall ? MidMapleTall : MidMaple).Add(Xf);
                    ++OutStats.AutumnMaples;
                }
                else if (SpeciesRoll < 0.22f)
                {
                    const FTransform Xf(Rot, Loc, FVector(ScaleXY * 0.90, ScaleXY * 0.90, ScaleZ * 0.90));
                    if (bCastShadow) NearBirch.Add(Xf);
                    else MidBirch.Add(Xf);
                }
                else if (SpeciesRoll < 0.44f)
                {
                    const FTransform Xf(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                    if (bCastShadow) NearPine.Add(Xf);
                    else MidPine.Add(Xf);
                }
                else
                {
                    const FTransform Xf(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                    if (bCastShadow) NearCedar.Add(Xf);
                    else MidCedar.Add(Xf);
                }
            }
            else
            {
                // Wave 2 Distant (> 135 m) 100%-OPAQUE 4-tree fused Mie Sugi Cedar, Scots Pine & Momiji Far Groves
                // (retires legacy masked SM_BotanicalConiferCluster_Mie & distant masked SM_BotanicalAutumnMaple!)
                const double CScaleZ = HeightCm / 1180.0;
                const double CScaleXY = CScaleZ * Rng.FRandRange(0.94, 1.18);
                const FTransform GroveXf(FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0), Loc, FVector(CScaleXY, CScaleXY, CScaleZ));
                if (SpeciesRoll < 0.16f)
                {
                    FarMaple.Add(GroveXf);
                    ++OutStats.AutumnMaples;
                }
                else if (SpeciesRoll < 0.36f)
                {
                    FarPineClusters.Add(GroveXf);
                }
                else
                {
                    FarClusters.Add(GroveXf);
                }
            }

            // Wave 2 Multi-story Mie autumn woodland-edge Hybrid EdgeSapling understory (<= 60 m, bCastShadow=false, 180..280 m cull)
            if (bTryShrub && BorderM < 60.0 && EdgeSaplings.Num() < 850 && Rng.FRand() < 0.58f)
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
                        const double SGroundCm = EvalSuzukaTerrainZCm(Survey, TerrainEval, SX, SY, SM * 100.0);
                        const double ScZ = Rng.FRandRange(0.70, 1.16);
                        const double ScXY = ScZ * Rng.FRandRange(0.92, 1.18);
                        EdgeSaplings.Emplace(
                            FRotator(Rng.FRandRange(-2.5, 2.5), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.5, 2.5)),
                            FVector(SX, SY, SGroundCm - 24.0),
                            FVector(ScXY, ScXY, ScZ));
                    }
                }
            }

            // Cluster wide spreading woodland bushes + Track 1.0 Wave 3 zero-WPO 3D Mie forest understory!
            if (bTryShrub && Shrubs.Num() < 1400 && Rng.FRand() < 0.72)
            {
                const int32 BushCount = (Rng.FRand() < 0.45) ? 2 : 1;
                for (int32 Bi = 0; Bi < BushCount && Shrubs.Num() < 1400; ++Bi)
                {
                    const double Ang = Rng.FRandRange(0.0, UE_DOUBLE_TWO_PI);
                    const double Dist = Rng.FRandRange(110.0, 310.0);
                    const double SX = X + FMath::Cos(Ang) * Dist;
                    const double SY = Y + FMath::Sin(Ang) * Dist;
                    if (IsClearForTree(SX, SY, 7.2, 5.2))
                    {
                        bool bSCov = false;
                        const double SM = Survey.FallbackHeightM(SX, SY, bSCov);
                        if (bSCov)
                        {
                            const double SGroundCm = EvalSuzukaTerrainZCm(Survey, TerrainEval, SX, SY, SM * 100.0);
                            const double SS = Rng.FRandRange(0.85, 1.38);
                            Shrubs.Emplace(FRotator(Rng.FRandRange(-3.0, 3.0), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-3.0, 3.0)),
                                           FVector(SX, SY, SGroundCm - 18.0),
                                           FVector(SS, SS, SS * Rng.FRandRange(0.82, 1.18)));
                        }
                    }
                }
            }
            // Track 1.1 Wave 1: Offline-merged 4-5 m composite woodland-edge clusters (~65% fewer instances than Wave 3!)
            // Placed strictly at exposed near-track tree roots (BorderM < 62 m) -> directly recovers Suzuka NaniteVisBuffer!
            if (bUseSingleTree && BorderM < 62.0)
            {
                const int32 TotalClusters = Wave3.UnderstoryClusterA.Num()
                    + Wave3.UnderstoryClusterB.Num() + Wave3.UnderstoryClusterC.Num();
                if (TotalClusters < 2900 && Rng.FRand() < 0.78f)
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

        // Pass A: Trackside Japanese Cedar, Pine & Autumn Maple Hillside Corridors
        struct FSuzukaForestCorridor
        {
            double StartM, EndM;
            int32 SideMask; // 1 = left (-1), 2 = right (+1), 3 = both
            double NearMinM, NearMaxM;
            double FarMaxM;
            int32 StepRows;
        };
        static constexpr FSuzukaForestCorridor Corridors[] = {
            // Distant forested hillside backdrop behind Main Grandstands (keeps Ferris Wheel sightline open via exclusions!)
            {5460.0, 5806.0, 1, 58.0, 92.0, 235.0, 6},
            {   0.0,  420.0, 1, 58.0, 92.0, 235.0, 6},
            // T1-T2 outer hillside backdrop
            { 420.0,  760.0, 1, 24.0, 62.0, 200.0, 5},
            // T3-T6 S-Curves & T7 Dunlop: Iconic lush Japanese forested hillsides framing the Esses!
            { 760.0, 1920.0, 3, 12.0, 58.0, 210.0, 4},
            // T8-T9 Degner 1 & 2 wooded cutting (stops before Underpass exclusion circle!)
            {1920.0, 2245.0, 3, 12.0, 56.0, 200.0, 5},
            // T10-T11 Hairpin wooded hillside bowl (after Underpass)
            {2385.0, 2820.0, 3, 14.0, 62.0, 205.0, 5},
            // T12 200R & T13-T14 Spoon Curve: Deep Mie Prefecture cedar/pine & autumn maple hills!
            {2820.0, 3960.0, 3, 12.0, 64.0, 225.0, 5},
            // Back Straight wooded corridor approaching Crossover Bridge (stops before Bridge exclusion!)
            {3960.0, 4590.0, 3, 12.0, 60.0, 210.0, 5},
            // T15 130R outer & Casio distant hill backdrop
            {4790.0, 5110.0, 3, 18.0, 64.0, 200.0, 5},
        };

        for (const FSuzukaForestCorridor& C : Corridors)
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

                    // Near shadow-casting treeline (2 staggered tiers -> crisp hillside silhouette)
                    for (int32 Tier = 0; Tier < 2; ++Tier)
                    {
                        const double OffM = WallM + FMath::Lerp(C.NearMinM, C.NearMaxM, (Tier + Rng.FRand()) * 0.5);
                        const double AlongJitCm = Rng.FRandRange(-420.0, 420.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 10.5, 8.5))
                        {
                            TryPlantTree(Pt.X, Pt.Y, Rng.FRandRange(1100.0, 1850.0), true, Tier == 0);
                        }
                    }
                    // Far shadowless Mie hillside canopy belts (3 deep tiers)
                    for (int32 Tier = 0; Tier < 3; ++Tier)
                    {
                        const double T = (Tier + Rng.FRand()) / 3.0;
                        const double OffM = WallM + FMath::Lerp(C.NearMaxM + 6.0, C.FarMaxM, T);
                        const double AlongJitCm = Rng.FRandRange(-620.0, 620.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 15.0, 12.5))
                        {
                            TryPlantTree(Pt.X, Pt.Y, Rng.FRandRange(1200.0, 2050.0), false, false);
                        }
                    }
                }
            }
        }

        // Pass B: Broad Mie Prefecture Rolling Hillside Wooded Patches (shadowless 4-tree Nanite canopy clusters!)
        const FBox Bounds = Survey.BoundsCm;
        constexpr double GridStepCm = 3300.0; // 33 m grid with 13.0 m 4-tree Sugi clusters -> lush unbroken Mie hills at <=14 ms GPU!
        for (double Y = Bounds.Min.Y - 20000.0; Y <= Bounds.Max.Y + 20000.0 && TotalTreeCount < SuzukaMaxAutumnTrees; Y += GridStepCm)
        {
            for (double X = Bounds.Min.X - 20000.0; X <= Bounds.Max.X + 20000.0 && TotalTreeCount < SuzukaMaxAutumnTrees; X += GridStepCm)
            {
                const double NVal = FMath::PerlinNoise2D(FVector2D(X, Y) / 26000.0);
                if (NVal < -0.20) continue;
                const double PX = X + Rng.FRandRange(-1050.0, 1050.0);
                const double PY = Y + Rng.FRandRange(-1050.0, 1050.0);
                if (!IsClearForTree(PX, PY, 22.0, 18.0)) continue;
                TryPlantTree(PX, PY, Rng.FRandRange(1200.0, 2050.0), false, false);
            }
        }

        // Track 3.0 Wave 2: Japanese Moso Bamboo Groves along Degner, Hairpin & Spoon hillsides!
        // Strictly opaque Nanite, Zero-WPO, bCastShadow=false (replaces uniform conifer-only slopes!)
        struct FBambooBand { double StartM, EndM; int32 Side; double OffMinM, OffMaxM; double StepM; };
        static constexpr FBambooBand BambooBands[] = {
            {1960.0, 2220.0, +1, 14.0, 34.0, 11.0}, // Degner 1-2 inner slope
            {2480.0, 2790.0, -1, 16.0, 38.0, 12.0}, // Hairpin hillside bowl
            {3480.0, 3920.0, -1, 15.0, 38.0, 12.0}, // Spoon outer Mie hillside
            {3540.0, 3860.0, +1, 22.0, 44.0, 14.0}, // Spoon inner slope
        };
        for (const FBambooBand& BB : BambooBands)
        {
            const int32 SideIdx = (BB.Side > 0) ? 1 : 0;
            for (double StM = BB.StartM; StM <= BB.EndM; StM += BB.StepM)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const FVector Fwd = Survey.Along2D(Row);
                const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                const double OffM = Survey.Wall(Row, SideIdx) * 0.01 + Rng.FRandRange(BB.OffMinM, BB.OffMaxM);
                const FVector Pt = Survey.Line[Row] + Right * (double(BB.Side) * OffM * 100.0) + Fwd * Rng.FRandRange(-320.0, 320.0);
                if (!IsClearForTree(Pt.X, Pt.Y, 11.0, 9.0)) continue;
                const double GZ = EvalSuzukaTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, Pt.Z);
                const double Sc = Rng.FRandRange(0.92, 1.38);
                Wave3.SuzukaBambooGroves.Emplace(
                    FRotator(0.0, Rng.FRandRange(0.0, 360.0), 0.0),
                    FVector(Pt.X, Pt.Y, GZ - 22.0), FVector(Sc, Sc, Sc * Rng.FRandRange(0.95, 1.25)));
            }
        }
    }

    // -----------------------------------------------------------------------
    // 9. Spawn Knockable Brake Boards & Publish Batched Static Nanite ISMs
    // -----------------------------------------------------------------------
    auto SpawnSuzukaBrakeBoards = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms, const TCHAR* Prefix)
    {
        if (Xforms.IsEmpty()) return;
        if (UStaticMesh* BoardAsset = LoadObject<UStaticMesh>(nullptr, AssetPath))
        {
            OutStats.BrakeBoards += TourTrackCollision::SpawnKnockableStaticProps(
                &Track, Track.GetRootComponent(), BoardAsset, Xforms,
                KnockablePhysMat, 3.8f, Prefix, OutKnockableProps, true);
        }
    };
    SpawnSuzukaBrakeBoards(TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaBrakeBoard_150.SM_SuzukaBrakeBoard_150"), Brake150, TEXT("SuzukaKnockableBrake150"));
    SpawnSuzukaBrakeBoards(TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaBrakeBoard_100.SM_SuzukaBrakeBoard_100"), Brake100, TEXT("SuzukaKnockableBrake100"));
    SpawnSuzukaBrakeBoards(TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaBrakeBoard_50.SM_SuzukaBrakeBoard_50"),   Brake50,  TEXT("SuzukaKnockableBrake50"));

    // Trackside FIA Micro-Furniture (Static Nanite ISM, zero Chaos collision cost)
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaTyreConveyorBelt.SM_SuzukaTyreConveyorBelt"),       TyreBelts,      true,  90000, 130000, false, false);
    TourTrackLiveSignals::PublishDynamicMarshalPanelsISM(
        Track, VisualRoot,
        TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaMarshalLEDPanel.SM_SuzukaMarshalLEDPanel"),
        MarshalLEDs, MarshalLEDStationsM, 95000, 135000, TEXT("SuzukaScenery"));
    TourTrackLiveSignals::PublishDynamicPitExitLightsISM(
        Track, VisualRoot, PitExitLights, 90000, 130000, TEXT("SuzukaScenery"));
    TourTrackLiveSignals::PublishDynamicTimingTowersISM(
        Track, VisualRoot, FiaTimingTowers, 0, 0, TEXT("SuzukaScenery"));
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaMarshalHut.SM_SuzukaMarshalHut"),                   MarshalHuts,    true, 110000, 150000, false, false);
    // Track 3.1 Wave 2: Legacy SM_SuzukaPitWallStand retired in favor of beveled ArchKit Wave3.PitWallShelters!
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_ArmcoWBeam.SM_ArchKit_Monza_ArmcoWBeam"), SuzukaArmcoWBeams, false, TrackCullBounds::ArmcoWBeamStartCm, TrackCullBounds::ArmcoWBeamEndCm, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaPitSpeedSign_80.SM_SuzukaPitSpeedSign_80"),         PitSpeedSigns,  true,  75000, 105000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaArmcoPostReflector.SM_SuzukaArmcoPostReflector"),   ArmcoPosts,     false, 45000,  70000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaDrainageGrate.SM_SuzukaDrainageGrate"),             DrainageGrates, false, 24000,  40000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Furniture/SM_SuzukaBigScreen.SM_SuzukaBigScreen"),                     BigScreens,     true,      0,      0, false, false);

    // Wave 2C + P1.0-C4 Hero Suzuka Ferris Wheel: Static Nanite Base + Slowly Rotating Nanite Rotor
    // + 28 Upright Capsule Gondolas batched into 5 appearance ISM buckets (down from 28 individual components).
    // (Zero WPO shimmer, zero VSM shadow invalidation on moving rotor/gondolas -> RenderStability <= 1.40 preserved!)
    if (!FerrisWheels.IsEmpty())
    {
        UStaticMesh* BaseMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Base.SM_SuzukaFerrisWheel_Base"));
        UStaticMesh* RotorMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Rotor.SM_SuzukaFerrisWheel_Rotor"));
        if (BaseMesh && RotorMesh)
        {
            PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Base.SM_SuzukaFerrisWheel_Base"), FerrisWheels, true, 0, 0, false, true);

            const FTransform& WheelXf = FerrisWheels[0];
            const FTransform HubWorldXf(WheelXf.GetRotation(), WheelXf.GetLocation() + FVector(0.0, 0.0, FerrisWheelHubHeightCm), FVector::OneVector);

            auto* RotorComp = NewObject<UStaticMeshComponent>(&Track, TEXT("SuzukaFerrisRotor"));
            RotorComp->SetMobility(EComponentMobility::Movable);
            RotorComp->SetupAttachment(VisualRoot);
            RotorComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            RotorComp->SetGenerateOverlapEvents(false);
            RotorComp->SetCanEverAffectNavigation(false);
            RotorComp->SetCastShadow(false); // Static Base casts VSM shadow; rotor stays zero-VSM-invalidation!
            RotorComp->bVisibleInRayTracing = false;
            RotorComp->bAffectDistanceFieldLighting = false;
            RotorComp->bEvaluateWorldPositionOffset = false;
            RotorComp->bWorldPositionOffsetWritesVelocity = false;
            RotorComp->bEvaluateWorldPositionOffsetInRayTracing = false;
            RotorComp->WorldPositionOffsetDisableDistance = SuzukaFixedFunctionNaniteWpoDisableDistanceCm;
            RotorComp->UpdateInitialEvaluateWorldPositionOffset();
            RotorComp->SetStaticMesh(RotorMesh);
            RotorComp->SetWorldTransform(HubWorldXf);
            RotorComp->RegisterComponent();

            // Predominantly weathered white/silver cabins with subtle muted crimson/slate/champagne accent bands
            static const TCHAR* GondolaAssets[FerrisWheelAppearanceBucketCount] = {
                TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Gondola_White.SM_SuzukaFerrisWheel_Gondola_White"),
                TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Gondola_Silver.SM_SuzukaFerrisWheel_Gondola_Silver"),
                TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Gondola_Crimson.SM_SuzukaFerrisWheel_Gondola_Crimson"),
                TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Gondola_Slate.SM_SuzukaFerrisWheel_Gondola_Slate"),
                TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel_Gondola_Champagne.SM_SuzukaFerrisWheel_Gondola_Champagne"),
            };
            static constexpr int32 Pattern[FerrisWheelColorPatternLength] = { 0, 1, 0, 2, 0, 1, 3, 0, 4, 1 };

            TArray<FTransform> BucketTransforms[FerrisWheelAppearanceBucketCount];
            const FQuat HubRot = HubWorldXf.GetRotation();
            const FVector HubLoc = HubWorldXf.GetLocation();
            for (int32 SlotIdx = 0; SlotIdx < FerrisWheelGondolaCount; ++SlotIdx)
            {
                const int32 BucketIdx = Pattern[SlotIdx % FerrisWheelColorPatternLength];
                const double AngleRad = UE_DOUBLE_TWO_PI * double(SlotIdx) / double(FerrisWheelGondolaCount);
                const FVector WorldPin = HubLoc + HubRot.RotateVector(
                    FVector(FMath::Cos(AngleRad) * FerrisWheelRimRadiusCm, 0.0, FMath::Sin(AngleRad) * FerrisWheelRimRadiusCm));
                BucketTransforms[BucketIdx].Emplace(HubRot, WorldPin, FVector::OneVector);
            }

            // P1.0-C4: Batch all 28 gondolas into 5 appearance UInstancedStaticMeshComponents (subclasses of UStaticMeshComponent).
            TArray<UStaticMeshComponent*> GondolaBucketComps;
            GondolaBucketComps.Reserve(FerrisWheelAppearanceBucketCount);
            for (int32 BucketIdx = 0; BucketIdx < FerrisWheelAppearanceBucketCount; ++BucketIdx)
            {
                UStaticMesh* GMesh = LoadObject<UStaticMesh>(nullptr, GondolaAssets[BucketIdx]);
                if (!GMesh || BucketTransforms[BucketIdx].IsEmpty())
                {
                    GondolaBucketComps.Add(nullptr);
                    continue;
                }
                auto* BucketISM = NewObject<UInstancedStaticMeshComponent>(
                    &Track, *FString::Printf(TEXT("SuzukaFerrisGondolaBucket_%d"), BucketIdx));
                BucketISM->SetMobility(EComponentMobility::Movable);
                BucketISM->SetupAttachment(VisualRoot);
                BucketISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                BucketISM->SetGenerateOverlapEvents(false);
                BucketISM->SetCanEverAffectNavigation(false);
                BucketISM->SetCastShadow(false);
                BucketISM->bVisibleInRayTracing = false;
                BucketISM->bAffectDistanceFieldLighting = false;
                BucketISM->bEvaluateWorldPositionOffset = false;
                BucketISM->bWorldPositionOffsetWritesVelocity = false;
                BucketISM->bEvaluateWorldPositionOffsetInRayTracing = false;
                BucketISM->WorldPositionOffsetDisableDistance = SuzukaFixedFunctionNaniteWpoDisableDistanceCm;
                BucketISM->UpdateInitialEvaluateWorldPositionOffset();
                BucketISM->SetStaticMesh(GMesh);
                BucketISM->AddInstances(BucketTransforms[BucketIdx], false, /*bWorldSpace=*/true, false);
                BucketISM->RegisterComponent();
                GondolaBucketComps.Add(BucketISM);
            }
            Track.RegisterSuzukaFerrisWheel(RotorComp, HubWorldXf, MoveTemp(GondolaBucketComps));
        }
        else
        {
            PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaFerrisWheel.SM_SuzukaFerrisWheel"), FerrisWheels, true, 0, 0, false, true);
        }
    }
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaPitBuilding.SM_SuzukaPitBuilding"),                 PitBuildings,   true, 0, 0, false, true);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaRaceControlTower.SM_SuzukaRaceControlTower"),       ControlTowers,  true, 0, 0, false, true);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaMainGrandstand.SM_SuzukaMainGrandstand"),           MainStands,     true, 0, 0, false, true);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaBankGrandstand.SM_SuzukaBankGrandstand"),           BankStands,     true, 0, 0, false, true);
    // Item 630 Pillar 2: Overhead track-spanning Start Gantry & Crossover Sponsor Arch must occlude HWRT sky reflections.
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaStartGantry.SM_SuzukaStartGantry"),                 StartGantries,  true, 0, 0, true, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaBridgeSponsorArch.SM_SuzukaBridgeSponsorArch"),     BridgeArches,   true, 0, 0, true, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Suzuka/Landmarks/SM_SuzukaCatchFence.SM_SuzukaCatchFence"),                   CatchFences,    false, 65000, 95000, false, false);

    // Track 1.0 Wave 2: Crossover Bridge Architectural Finish & Zero-Shadow Japanese Spectators (NoCollision Nanite ISMs!)
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_BridgeGirderTrim.SM_ArchKit_Suzuka_BridgeGirderTrim"),       BridgeGirderTrims,    true,  0,     0,      false, true);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_BridgeBearingPier.SM_ArchKit_Suzuka_BridgeBearingPier"),     BridgeBearingPiers,   true,  0,     0,      false, true);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_UnderpassCrashPad.SM_ArchKit_Suzuka_UnderpassCrashPad"),     UnderpassCrashPads,   true,  80000, 115000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_UnderpassLightStrip.SM_ArchKit_Suzuka_UnderpassLightStrip"), UnderpassLightStrips, false, 65000, 95000,  false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_SlopeRetainingWing.SM_ArchKit_Suzuka_SlopeRetainingWing"),   SlopeRetainingWings,  true,  95000, 135000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_SpectatorCluster.SM_ArchKit_Suzuka_SpectatorCluster"),     SuzukaSpectators,     false, 55000, 88000,  false, false);

    // Wave 2 Hybrid C+B Mie Prefecture Conifer & Autumn Momiji Foliage:
    //   - Near (<= 75 m, shadow) & Mid (75..135 m, shadowless): Hybrid Sugi Cedar, Scots Pine,
    //     Momiji Autumn Maple (reusing SM_HybridBeech_* with MI_Suzuka_Momiji_* -> 0 extra broadleaf textures!) & Birch
    //   - Far (> 135 m): 100%-opaque 4-tree fused Mie Sugi, Pine & Momiji Far Groves (retires masked FarClusters!)
    //   - Horizon Skyline: 100%-opaque jagged SM_HybridSkyline_ConiferWall (retires origami SM_ArchKit_Skyline_FarTreeWall!)
    //   - Understory (<= 60 m): SM_HybridEdgeSapling (bCastShadow=false, 180..280 m cull) + SM_BotanicalShrub
    UMaterialInterface* MomijiCore = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Suzuka_Momiji_Core.MI_Suzuka_Momiji_Core"));
    UMaterialInterface* MomijiLeaf = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Suzuka_Momiji_Leaf.MI_Suzuka_Momiji_Leaf"));
    UMaterialInterface* MomijiFar  = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Suzuka_Momiji_FarGrove.MI_Suzuka_Momiji_FarGrove"));
    UMaterialInterface* SuzBirchC  = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Suzuka_HybridBirch_Core.MI_Suzuka_HybridBirch_Core"));
    UMaterialInterface* SuzBirchL  = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Suzuka_HybridBirch_Leaf.MI_Suzuka_HybridBirch_Leaf"));
    UMaterialInterface* SuzSapLeaf = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Suzuka_HybridUnderstory_Leaf.MI_Suzuka_HybridUnderstory_Leaf"));
    UMaterialInterface* SugiFarMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_HybridSugi_FarGrove.MI_HybridSugi_FarGrove"));

    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSugi_Tall.SM_HybridSugi_Tall"),       NearCedar,     true,  0, 0, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridPine_Tall.SM_HybridPine_Tall"),       NearPine,      true,  0, 0, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"),   NearMaple,     true,  0, 0, false, false, MomijiCore, MomijiLeaf);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Tall.SM_HybridBeech_Tall"),     NearMapleTall, true,  0, 0, false, false, MomijiCore, MomijiLeaf);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Tall.SM_HybridBirch_Tall"),     NearBirch,     true,  0, 0, false, false, SuzBirchC,  SuzBirchL);

    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSugi_Tall.SM_HybridSugi_Tall"),       MidCedar,      false, 0, 0, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridPine_Tall.SM_HybridPine_Tall"),       MidPine,       false, 0, 0, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"),   MidMaple,      false, 0, 0, false, false, MomijiCore, MomijiLeaf);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Tall.SM_HybridBeech_Tall"),     MidMapleTall,  false, 0, 0, false, false, MomijiCore, MomijiLeaf);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Tall.SM_HybridBirch_Tall"),     MidBirch,      false, 0, 0, false, false, SuzBirchC,  SuzBirchL);

    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Sugi.SM_HybridGrove_Sugi"),     FarClusters,     false, 0, 0, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Pine.SM_HybridGrove_Pine"),     FarPineClusters, false, 0, 0, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Beech.SM_HybridGrove_Beech"),   FarMaple,        false, 0, 0, false, false, MomijiFar);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSkyline_ConiferWall.SM_HybridSkyline_ConiferWall"),
                           HybridConiferSkylineWalls, false, 200000, 265000, false, false, SugiFarMat);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridEdgeSapling.SM_HybridEdgeSapling"),   EdgeSaplings,    false, 18000, 28000, false, false, nullptr, SuzSapLeaf);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/SM_BotanicalShrub.SM_BotanicalShrub"),                       Shrubs,          false, 55000, 82000, false, false);

    // Wave 2A FIA Trackside Non-Trademarked Armco Sponsor Boards (Nanite ISM, zero collision)
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_UnrealTour.SM_SponsorBoard_UnrealTour"), SponsorUnrealTour, true, 95000, 140000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_GPSeries.SM_SponsorBoard_GPSeries"),     SponsorGPSeries,   true, 95000, 140000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Chrono.SM_SponsorBoard_Chrono"),         SponsorChrono,     true, 95000, 140000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Suzuka.SM_SponsorBoard_Suzuka"),         SponsorSuzuka,     true, 95000, 140000, false, false);

    // Wave 2B Curated Sketchfab CC-BY Recovery Vehicles & Rear Paddock Hero Props (Nanite ISM, NoCollision)
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryTelehandler.SM_RecoveryTelehandler"), RecoveryTelehandlers, true,  65000,  95000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryFlatbed.SM_RecoveryFlatbed"),         RecoveryFlatbeds,     true,  65000,  95000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_MedicalVan.SM_MedicalVan"),                   MedicalVans,          true,  65000,  95000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_HospitalityTent.SM_HospitalityTent"),         HospitalityTents,     true,  80000, 115000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RaceTransporter.SM_RaceTransporter"),         RaceTransporters,     true,  85000, 125000, false, false);
    PublishSuzukaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_TyreRack.SM_TyreRack"),                       TyreRacks,            false, 42000,  65000, false, false);

    // Wave 1: Dense Static Zero-Shimmer 3D Near-Track Nanite Grass & Verge Tufts (35k-55k instances)
    // Concentrated strictly in the 0.3-14 m verge corridor & 0.15-2.1 m barrier/kerb/gravel-foot seam,
    // strictly excluding the Crossover Bridge/Underpass corridor & non-grass cells!
    if (SuzukaMask.bBuilt && TerrainEval.IsValid())
    {
        UStaticMesh* SwardMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_GrassSwardDense.SM_GrassSwardDense"));
        UStaticMesh* TussockMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_VergeTussockWild.SM_VergeTussockWild"));
        UStaticMesh* CloverMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_WeedCloverCluster.SM_WeedCloverCluster"));
        UMaterialInterface* SuzukaGrassMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Game/Track/MI_GrassTuft_Suzuka.MI_GrassTuft_Suzuka"));
        if (SwardMesh && TussockMesh && CloverMesh)
        {
            TArray<FTransform> SwardXforms, TussockXforms, CloverXforms;
            SwardXforms.Reserve(26000);
            TussockXforms.Reserve(18000);
            CloverXforms.Reserve(10000);

            auto SuzukaSurfaceRot = [&](double X, double Y, double YawDeg) -> FRotator
            {
                const double Hc = TerrainEval.EvalZCm(X, Y);
                const double Hx = TerrainEval.EvalZCm(X + 120.0, Y);
                const double Hy = TerrainEval.EvalZCm(X, Y + 120.0);
                const FVector N = FVector(-(Hx - Hc) / 120.0, -(Hy - Hc) / 120.0, 1.0).GetSafeNormal();
                const FQuat Tilt = FQuat::FindBetweenNormals(FVector::UpVector, N);
                const FQuat Spin(FVector::UpVector, FMath::DegreesToRadians(YawDeg));
                return (Tilt * Spin).Rotator();
            };

            constexpr int32 SuzukaMaxGrassTufts = 50000;
            for (int32 Iy = 2; Iy < SuzukaMask.NY - 2; Iy += 2)
            {
                if (SwardXforms.Num() + TussockXforms.Num() + CloverXforms.Num() >= SuzukaMaxGrassTufts) break;
                const double BaseY = SuzukaMask.MinY + (Iy + 0.5) * FSuzukaGroundMask::CellCm;
                const int32 RowOff = Iy * SuzukaMask.NX;
                for (int32 Ix = 2; Ix < SuzukaMask.NX - 2; Ix += 2)
                {
                    const int32 Idx = RowOff + Ix;
                    if (SuzukaMask.Flags[Idx] != 0u) continue;

                    const double BorderM = double(SuzukaMask.DistBorder[Idx]) * FSuzukaGroundMask::DistUnitM;
                    const double BarrM = double(SuzukaMask.DistBarrier[Idx]) * FSuzukaGroundMask::DistUnitM;
                    const double GravelM = double(SuzukaMask.DistGravel[Idx]) * FSuzukaGroundMask::DistUnitM;

                    const bool bBarrierSeam = (BarrM >= 0.15 && BarrM <= 2.45);
                    const bool bGravelSeam = (GravelM >= 0.15 && GravelM <= 1.75);
                    const bool bBorderSeam = (BorderM >= 0.30 && BorderM <= 1.85);
                    const bool bInCorridor = (BorderM >= 0.30 && BorderM <= 14.0);
                    if (!bBarrierSeam && !bGravelSeam && !bInCorridor) continue;

                    const double H0 = SuzukaGrassHash21(Ix, Iy, 23u);
                    double KeepProb = 0.0;
                    if (bBarrierSeam || bGravelSeam) KeepProb = 0.92;
                    else if (bBorderSeam) KeepProb = 0.84;
                    else KeepProb = (BorderM <= 6.5) ? 0.78 : 0.48;
                    if (H0 > KeepProb) continue;

                    const double BaseX = SuzukaMask.MinX + (Ix + 0.5) * FSuzukaGroundMask::CellCm;
                    const double H1 = SuzukaGrassHash21(Ix, Iy, 43u);
                    const double H2 = SuzukaGrassHash21(Ix, Iy, 67u);
                    const double H3 = SuzukaGrassHash21(Ix, Iy, 89u);
                    const double Px = BaseX + (H1 - 0.5) * 125.0;
                    const double Py = BaseY + (H2 - 0.5) * 125.0;
                    if (SuzukaMask.SampleFlags(Px, Py) != 0u) continue;

                    // Strictly clear the Figure-8 Crossover Bridge/Underpass abutments & deck shadow corridor
                    const double CrossDistSq = FMath::Square(Px - SuzukaMeta::CrossingXCm) + FMath::Square(Py - SuzukaMeta::CrossingYCm);
                    if (CrossDistSq < FMath::Square(4200.0)) continue;

                    double AbsDistCm = 1e6;
                    double ClearWallM = 1e4;
                    const double TerZ = TerrainEval.EvalZCm(Px, Py, &AbsDistCm, &ClearWallM);
                    if (ClearWallM < 0.75) continue;

                    const double Sxy = 0.92 + 0.40 * H3;
                    const double Sz = (bBarrierSeam || bGravelSeam)
                        ? (0.88 + 0.34 * SuzukaGrassHash21(Ix, Iy, 113u))
                        : (0.82 + 0.28 * SuzukaGrassHash21(Ix, Iy, 113u));
                    const FTransform Tx(SuzukaSurfaceRot(Px, Py, H1 * 360.0), FVector(Px, Py, TerZ - 1.2), FVector(Sxy, Sxy, Sz));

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

            const int32 NSward = SuzukaPublishGrassISM(Track, VisualRoot, SwardMesh, SuzukaGrassMat, SwardXforms, 4800, 7600);
            const int32 NTussock = SuzukaPublishGrassISM(Track, VisualRoot, TussockMesh, SuzukaGrassMat, TussockXforms, 5400, 8500);
            const int32 NClover = SuzukaPublishGrassISM(Track, VisualRoot, CloverMesh, SuzukaGrassMat, CloverXforms, 4500, 6800);
            OutStats.GrassTufts = NSward + NTussock + NClover;
            UE_LOG(LogTemp, Display, TEXT("TOUR Suzuka Wave 1 grass tufts sward=%d tussock=%d clover=%d total=%d"),
                   NSward, NTussock, NClover, OutStats.GrassTufts);
        }
    }

    // Track 1.1 Wave 1: Blind wall-behind understory loop removed (eliminates hidden instances behind solid walls
    // that inflated Suzuka NaniteVisBuffer to 0.846 ms; replaced by 4-5 m composite clusters at exposed tree roots!).

    // Track 1.0 Wave 3 / Track 1.1 Wave 1 FIA Safety/Broadcast Kit, Continuous Gravel Lips, Clustered Understory, Paddock & Skyline!
    PublishWave3TrackDetails(Track, VisualRoot, Wave3,
        TEXT("/Game/Track/ArchKit/Materials/MI_Understory_Suzuka.MI_Understory_Suzuka"),
        TEXT("SuzukaScenery"));

    OutStats.TyreConveyorBelts = TyreBelts.Num();
    OutStats.MarshalLEDPanels = MarshalLEDs.Num();
    OutStats.MarshalHuts = MarshalHuts.Num() + Wave3.FiaMarshalPosts.Num();
    OutStats.PitWallStands = PitWallStands.Num();
    OutStats.PitSpeedSigns = PitSpeedSigns.Num();
    OutStats.ArmcoPosts = ArmcoPosts.Num();
    OutStats.DrainageGrates = DrainageGrates.Num() + Wave3.RecessedDrainGrates.Num();
    OutStats.BigScreens = BigScreens.Num();
    OutStats.BridgeCatchFences = CatchFences.Num() + SplineCatchFencePanels;
    OutStats.FerrisWheels = FerrisWheels.Num();
    OutStats.Landmarks = FerrisWheels.Num() + PitBuildings.Num() + ControlTowers.Num()
        + MainStands.Num() + BankStands.Num() + StartGantries.Num() + BridgeArches.Num();
    OutStats.NearTrees = NearCedar.Num() + NearPine.Num() + NearMaple.Num() + NearMapleTall.Num() + NearBirch.Num();
    OutStats.FarTrees = MidCedar.Num() + MidPine.Num() + MidMaple.Num() + MidMapleTall.Num() + MidBirch.Num() + FarClusters.Num() + FarPineClusters.Num() + FarMaple.Num();
    OutStats.Shrubs = Shrubs.Num();

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Suzuka Wave 2 scenery built: ferrisWheels=%d landmarks=%d bridgeCatchFences=%d brakeBoards=%d belts=%d ledPanels=%d huts=%d pitStands=%d bigScreens=%d trees=%d(near=%d far=%d maples=%d) shrubs=%d"),
           OutStats.FerrisWheels, OutStats.Landmarks, OutStats.BridgeCatchFences,
           OutStats.BrakeBoards, OutStats.TyreConveyorBelts, OutStats.MarshalLEDPanels,
           OutStats.MarshalHuts, OutStats.PitWallStands, OutStats.BigScreens,
           OutStats.TotalTrees(), OutStats.NearTrees, OutStats.FarTrees,
           OutStats.AutumnMaples, OutStats.Shrubs);
}
} // namespace TourCircuit
