#include "SpaScenery.h"
#include "CircuitCollisions.h"
#include "SpaCircuitBuilder.h"
#include "TourTrack.h"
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

void PublishSpaNaniteISM(ATourTrack& Track, USceneComponent* Parent, const TCHAR* AssetPath,
                         const TArray<FTransform>& Transforms, bool bCastShadow,
                         int32 StartCullCm = 0, int32 EndCullCm = 0,
                         bool bRayTracing = false, bool bAffectDF = false)
{
    if (Transforms.IsEmpty()) return;
    UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, AssetPath);
    if (!Asset)
    {
        UE_LOG(LogTemp, Warning, TEXT("SpaScenery: Missing Nanite asset %s"), AssetPath);
        return;
    }
    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Track);
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    ISM->SetCastShadow(bCastShadow);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = bRayTracing;
    ISM->bAffectDistanceFieldLighting = bAffectDF;
    if (EndCullCm > 0) ISM->SetCullDistances(StartCullCm, EndCullCm);
    ISM->SetStaticMesh(Asset);
    ISM->AddInstances(Transforms, false, false, false);
    ISM->RegisterComponent();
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
    uint32 H = uint32(X) * 374761393u + uint32(Y) * 668265263u + Seed * 2246822519u;
    H = (H ^ (H >> 13)) * 1274126177u;
    return double((H ^ (H >> 16)) & 0xFFFFFFu) / 16777215.0;
}

int32 SpaPublishGrassISM(ATourTrack& Track, USceneComponent* Parent, UStaticMesh* Mesh,
                         UMaterialInterface* MatOverride, const TArray<FTransform>& Transforms,
                         int32 StartCullCm, int32 EndCullCm)
{
    if (!Mesh || Transforms.IsEmpty()) return 0;
    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Track);
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    ISM->SetCastShadow(false);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = false;
    ISM->bAffectDistanceFieldLighting = false;
    ISM->SetCullDistances(StartCullCm, EndCullCm);
    ISM->SetStaticMesh(Mesh);
    if (MatOverride) ISM->SetMaterial(0, MatOverride);
    ISM->AddInstances(Transforms, false, false, false);
    ISM->RegisterComponent();
    return Transforms.Num();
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
    TArray<FTransform> TyreBelts, MarshalLEDs, PitWallStands, PitSpeedSigns, StartPods;
    TArray<FTransform> ArmcoPosts, DrainageGrates, BigScreens;
    TArray<FTransform> EauRougeStands, MainStands, F1Pits, ControlTowers, EndurancePits, StartGantries;
    TArray<FTransform> NearSpruce, NearPine, FarSpruce, FarPine, Shrubs;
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
    // -----------------------------------------------------------------------
    {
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

        // 7 Multi-Team F1 Pit Wall Timing Stands along right side of Start/Finish straight
        static constexpr double PitStandStationsM[] = {6845.0, 6885.0, 6925.0, 6965.0, 4.0, 52.0, 100.0};
        for (double StM : PitStandStationsM)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const FVector Pos = SpaRoadOffsetSurface(Survey, Row, Wall + 335.0, -14.0);
            PitWallStands.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector(1.0, 1.0, 1.12));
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

    for (const FBendSpec& B : Survey.Bends)
    {
        const int32 S0 = Survey.SampleIndex(B.EntryCm);
        const int32 S1 = Survey.SampleIndex(B.ExitCm);
        const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
        for (int32 Row = S0; Row <= S1; Row += 8) // every 16 m along inner kerb gutter
        {
            const int32 W = Survey.WrapIndex(Row);
            const double Yaw = Survey.Along2D(W).Rotation().Yaw;
            const FVector Pos = SpaRoadOffsetSurface(Survey, W, double(InnerSide) * (Survey.Width(W) + 110.0), -0.65);
            DrainageGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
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
    // 8. P1.3 Lush Ardennes 3D Conifer Pine Forest Belts & Trackside Foliage
    //    Respects authentic Spa sightlines:
    //      - Open valley at Eau Rouge / Raidillon & paddock complexes
    //      - Dense towering Norway Spruce & Scots Pine walls along Kemmel Straight,
    //        Les Combes, Malmedy, Bruxelles, Pouhon hillside, Fagnes, Stavelot & Blanchimont!
    // -----------------------------------------------------------------------
    {
        FRandomStream Rng(70042026);
        constexpr double CellCm = 920.0; // 9.2 m spatial thinning for crisp lush forest density
        TSet<FIntPoint> Occupied;
        Occupied.Reserve(7000);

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
            const FIntPoint Key(FMath::FloorToInt32(X / CellCm), FMath::FloorToInt32(Y / CellCm));
            if (Occupied.Contains(Key)) return;
            bool bCov = false;
            const double FallbackM = Survey.FallbackHeightM(X, Y, bCov);
            if (!bCov) return;
            const double GroundCm = EvalTerrainZCm(Survey, TerrainEval, X, Y, FallbackM * 100.0);
            Occupied.Add(Key);

            const double ScaleZ = HeightCm / 1200.0;
            const double ScaleXY = ScaleZ * Rng.FRandRange(0.84, 1.18);
            const FRotator Rot(Rng.FRandRange(-2.2, 2.2), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.2, 2.2));
            // Embed root 55 cm into sculpted P2 Ardennes hillsides so steep 40+ deg cuttings never show floating trunks
            const FVector Loc(X, Y, GroundCm - 55.0);
            const bool bPine = Rng.FRand() < 0.28; // 72% tall conical Norway Spruce, 28% Scots Pine
            if (bCastShadow)
            {
                if (bPine) NearPine.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                else NearSpruce.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
            }
            else
            {
                if (bPine) FarPine.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
                else FarSpruce.Emplace(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
            }

            if (bTryShrub && Rng.FRand() < 0.36)
            {
                const double SX = X + Rng.FRandRange(-360.0, 360.0);
                const double SY = Y + Rng.FRandRange(-360.0, 360.0);
                if (IsClearForTree(SX, SY, 6.5, 4.8))
                {
                    bool bSCov = false;
                    const double SM = Survey.FallbackHeightM(SX, SY, bSCov);
                    if (bSCov)
                    {
                        const double SGroundCm = EvalTerrainZCm(Survey, TerrainEval, SX, SY, SM * 100.0);
                        const double SS = Rng.FRandRange(0.75, 1.45);
                        Shrubs.Emplace(FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0),
                                       FVector(SX, SY, SGroundCm - 22.0),
                                       FVector(SS, SS, SS * Rng.FRandRange(0.8, 1.2)));
                    }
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
            // Distant forest backdrop behind La Source & Bus Stop stadium hills
            { 160.0,  420.0, 1, 56.0, 88.0, 210.0, 8},
            {6500.0, 6720.0, 3, 44.0, 78.0, 195.0, 8},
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

        // Pass B: Broad Ardennes Valley & Infield Wooded Hillside Patches (shadowless Nanite ISM)
        // Gives the 7.004 km aerial overview & hillside vistas authentic Belgian pine forest coverage
        // while keeping total instance count well inside our 65+ FPS 4K Epic GPU budget.
        const FBox Bounds = Survey.BoundsCm;
        constexpr double GridStepCm = 3400.0; // 34 m macro forest clusters
        for (double Y = Bounds.Min.Y - 22000.0; Y <= Bounds.Max.Y + 22000.0; Y += GridStepCm)
        {
            for (double X = Bounds.Min.X - 22000.0; X <= Bounds.Max.X + 22000.0; X += GridStepCm)
            {
                // Organic Ardennes clearing noise so forest forms natural glades & ridges
                const double NVal = FMath::PerlinNoise2D(FVector2D(X, Y) / 28000.0);
                if (NVal < -0.18) continue;
                const double PX = X + Rng.FRandRange(-1300.0, 1300.0);
                const double PY = Y + Rng.FRandRange(-1300.0, 1300.0);
                if (!IsClearForTree(PX, PY, 22.0, 18.0)) continue;
                TryPlantConifer(PX, PY, Rng.FRandRange(1200.0, 2100.0), false, false);
            }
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
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaMarshalLEDPanel.SM_SpaMarshalLEDPanel"),   MarshalLEDs, true, 95000, 135000, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Furniture/SM_SpaPitWallStand.SM_SpaPitWallStand"),         PitWallStands, true, 0, 0, false, false);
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
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Landmarks/SM_SpaStartGantry.SM_SpaStartGantry"),           StartGantries,  true, 0, 0, false, true);

    // P1.3 Ardennes 3D Conifer Pine Forest Belts (100% Solid Opaque Nanite ISM, zero alpha-mask cost!)
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Foliage/SM_SpaArdennesSpruce.SM_SpaArdennesSpruce"), NearSpruce, true,  0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Foliage/SM_SpaArdennesPine.SM_SpaArdennesPine"),     NearPine,   true,  0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Foliage/SM_SpaArdennesSpruce.SM_SpaArdennesSpruce"), FarSpruce,  false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Foliage/SM_SpaArdennesPine.SM_SpaArdennesPine"),     FarPine,    false, 0, 0, false, false);
    PublishSpaNaniteISM(Track, VisualRoot, TEXT("/Game/Track/Spa/Foliage/SM_SpaArdennesShrub.SM_SpaArdennesShrub"),   Shrubs,     false, 55000, 82000, false, false);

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

            const int32 NSward = SpaPublishGrassISM(Track, VisualRoot, SwardMesh, SpaGrassMat, SwardXforms, 5200, 8400);
            const int32 NTussock = SpaPublishGrassISM(Track, VisualRoot, TussockMesh, SpaGrassMat, TussockXforms, 6000, 9500);
            const int32 NClover = SpaPublishGrassISM(Track, VisualRoot, CloverMesh, SpaGrassMat, CloverXforms, 4800, 8200);
            OutStats.GrassTufts = NSward + NTussock + NClover;
            UE_LOG(LogTemp, Display, TEXT("TOUR Spa Wave 1 grass tufts sward=%d tussock=%d clover=%d total=%d"),
                   NSward, NTussock, NClover, OutStats.GrassTufts);
        }
    }

    OutStats.TyreConveyorBelts = TyreBelts.Num();
    OutStats.MarshalLEDPanels = MarshalLEDs.Num();
    OutStats.PitWallStands = PitWallStands.Num();
    OutStats.PitSpeedSigns = PitSpeedSigns.Num();
    OutStats.StartLightPods = StartPods.Num();
    OutStats.ArmcoPosts = ArmcoPosts.Num();
    OutStats.DrainageGrates = DrainageGrates.Num();
    OutStats.BigScreens = BigScreens.Num();
    OutStats.Landmarks = EauRougeStands.Num() + MainStands.Num() + F1Pits.Num() + ControlTowers.Num() + EndurancePits.Num() + StartGantries.Num();
    OutStats.NearConifers = NearSpruce.Num() + NearPine.Num();
    OutStats.FarConifers = FarSpruce.Num() + FarPine.Num();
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
