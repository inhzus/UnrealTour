#include "MonzaScenery.h"
#include "CircuitCollisions.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaSurveyMeta.h"
#include "TourTrack.h"
#include "TourTrackLiveSignals.h"
#include "TourTrackSceneryCommon.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

namespace TourCircuit
{
namespace
{
constexpr int32 MonzaMaxTrees            = 7200; // Hard cross-team total tree ISM budget <= 7,200
constexpr int32 MonzaMaxCloseShadowTrees = 2200; // Hard cross-team close (<= 60 m) shadow-casting masked <= 2,200
constexpr int32 MonzaMaxReflProxies      = 60;   // Hard cross-team <= 60 opaque canopy reflection proxy strips
constexpr int32 MonzaMaxGrassTufts       = 50000;// Hard cross-team <= 50,000 zero-WPO grass tufts

struct FMonzaExclusionCircle
{
    FVector2D CenterCm;
    double RadiusCm;
};

void PublishMonzaISM(ATourTrack& Track, USceneComponent* Parent, const TCHAR* AssetPath,
                     const TArray<FTransform>& Transforms, bool bCastShadow,
                     int32 StartCullCm = 0, int32 EndCullCm = 0,
                     bool bRayTracing = false, bool bAffectDF = false,
                     UMaterialInterface* LeafMatOverride = nullptr,
                     UMaterialInterface* Slot0MatOverride = nullptr,
                     bool bRayTracingOnly = false)
{
    FStaticISMOptions Opts;
    Opts.bCastShadow = bCastShadow;
    Opts.StartCullCm = StartCullCm;
    Opts.EndCullCm = EndCullCm;
    Opts.bRayTracing = bRayTracing;
    Opts.bAffectDF = bAffectDF;
    Opts.LeafMatOverride = LeafMatOverride;
    Opts.Slot0MatOverride = Slot0MatOverride;
    Opts.bRayTracingOnly = bRayTracingOnly;
    Opts.LogContext = TEXT("MonzaScenery");
    PublishStaticNaniteISM(Track, Parent, AssetPath, Transforms, Opts);
}

double EvalMonzaTerrainZCm(const FTourCircuitSurvey& Survey, const FMonzaTerrainEvaluator& TerrainEval,
                           double X, double Y, double FallbackZCm)
{
    if (TerrainEval.IsValid())
        return TerrainEval.EvalZCm(X, Y);
    bool bCov = false;
    const double H = Survey.FallbackHeightM(X, Y, bCov);
    return bCov ? (H * 100.0) : FallbackZCm;
}

double MonzaGrassHash21(int32 X, int32 Y, uint32 Seed)
{
    return TrackGrassHash21(X, Y, Seed);
}

int32 MonzaPublishGrassISM(ATourTrack& Track, USceneComponent* Parent, UStaticMesh* Mesh,
                           UMaterialInterface* MatOverride, const TArray<FTransform>& Transforms,
                           int32 StartCullCm, int32 EndCullCm)
{
    return PublishStaticGrassISM(Track, Parent, Mesh, MatOverride, Transforms, StartCullCm, EndCullCm);
}

int32 MonzaAppendSplineCatchFence(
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
    Spec.bIncludeHorizontalCables = true;
    Spec.bFullFourSidedPosts = true;
    return AppendSplineCatchFence(WireBatch, SteelBatch, Survey, Spec,
        [&Survey](int32 Row, double LatCm, double ZOffCm)
        {
            return MonzaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm);
        });
}
} // namespace

void BuildMonzaScenery(
    ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    const FMonzaGroundMask& MonzaMask,
    const FMonzaTerrainEvaluator& TerrainEval,
    UProceduralMeshComponent* VisualRoot,
    UPhysicalMaterial* KnockablePhysMat,
    TArray<TObjectPtr<UPrimitiveComponent>>& OutKnockableProps,
    FMonzaSceneryStats& OutStats)
{
    OutStats = FMonzaSceneryStats{};
    const int32 N = Survey.NumSamples();
    if (N < 3 || !VisualRoot) return;

    const double LenM = Survey.LengthCm * 0.01;
    auto WrapStationCm = [&](double StationM) -> double
    {
        double M = FMath::Fmod(StationM, LenM);
        if (M < 0.0) M += LenM;
        return M * 100.0;
    };

    TArray<FTransform> Brake200, Brake150, Brake100, Brake50, ChicaneBollards;
    TArray<FTransform> TyreBelts, MarshalLEDs, MarshalHuts, PitWallStands, PitSpeedSigns, PitExitLights, FiaTimingTowers;
    TArray<float> MarshalLEDStationsM;
    TArray<FTransform> ArmcoPosts, DrainageGrates, BigScreens;
    TArray<FTransform> OvalBridges, OvalBankings, PitBuildings, ControlTowers, MainStands, BankStands, StartGantries;
    TArray<FTransform> CanopyProxies;
    TArray<FTransform> CloseOakSpread, CloseOakTall, CloseOakVeteran, CloseBeechBroad, CloseBeechTall, ClosePoplar;
    TArray<FTransform> MidOakSpread, MidOakTall, MidOakVeteran, MidBeechBroad, MidBeechTall, MidPoplar;
    TArray<FTransform> FarGroveOak, FarGroveBeech, HybridSkylineWalls, EdgeSaplings, Shrubs;
    TArray<FTransform> SponsorUnrealTour, SponsorGPSeries, SponsorChrono, SponsorMonza;
    TArray<FTransform> RecoveryTelehandlers, RecoveryFlatbeds, MedicalVans;
    TArray<FTransform> HospitalityTents, RaceTransporters, TyreRacks;
    // Track 1.0 Wave 2: Monza full-circuit 3D W-Beam Armco, beveled Jersey walls & Tifosi spectators (NoCollision!)
    TArray<FTransform> ArmcoWBeams, JerseyWalls, MonzaSpectators;
    // Track 1.0 Wave 3 FIA safety/broadcast/micro-geometry kit & zero-WPO Lombardy parkland understory (NoCollision)
    FWave3TrackDetails Wave3;
    TArray<FMonzaExclusionCircle> ForestExclusions;

    // Seed exclusions with ALL 4 verified forest-free infield crane pockets (R >= 45 m!)
    for (const MonzaMeta::FMonzaCranePocket& Pocket : MonzaMeta::CranePockets)
    {
        ForestExclusions.Add({FVector2D(Pocket.XCm, Pocket.YCm), Pocket.RadiusCm + 600.0});
    }

    // -----------------------------------------------------------------------
    // 1. 16 Knockable FIA 200 / 150 / 100 / 50 m Brake Boards (3.8 kg, MaxDrawDistanceCm = 85000)
    //    at Rettifilo (T1), Roggia (T4), Ascari (T8), and Parabolica (T11)!
    // -----------------------------------------------------------------------
    struct FMonzaBrakeZone { double TurnInM; int32 Side; };
    static constexpr FMonzaBrakeZone BrakeZones[] = {
        { 482.0, -1 }, // T1 Rettifilo (340+ kph braking zone -> outer left)
        {1700.0, +1 }, // T4 Roggia (left turn -> outer right)
        {3492.0, +1 }, // T8 Ascari (left turn -> outer right)
        {4695.0, -1 }, // T11 Parabolica (right turn -> outer left)
    };
    for (const FMonzaBrakeZone& Z : BrakeZones)
    {
        const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
        for (int32 DistM : {200, 150, 100, 50})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(Z.TurnInM - double(DistM)));
            const double EdgeM = Survey.Width(Row) * 0.01;
            const double WallM = Survey.Wall(Row, SideIdx) * 0.01;
            const double PlaceM = FMath::Clamp(EdgeM + 4.2, EdgeM + 3.4, FMath::Max(EdgeM + 3.5, WallM - 1.8));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(Z.Side) * PlaceM * 100.0, 0.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FTransform Xf(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            if (DistM == 200) Brake200.Add(Xf);
            else if (DistM == 150) Brake150.Add(Xf);
            else if (DistM == 100) Brake100.Add(Xf);
            else Brake50.Add(Xf);
        }
    }

    // T1 Escape-Road Lightweight Polystyrene Chicane Bollards (6 boards, 3.8 kg, TagKnockableProp)
    for (int32 B = 0; B < 6; ++B)
    {
        const double StM = 492.0 + double(B) * 7.5;
        const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
        const double LatCm = -(Survey.Width(Row) + 460.0 + double(B % 2) * 320.0);
        const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, LatCm, 0.0);
        const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
        ChicaneBollards.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
    }

    // -----------------------------------------------------------------------
    // 2. Closed Solid Nanite Historic Sopraelevata Bridge over Serraglio
    //    (NoCollision, bVisibleInRayTracing = true, bAffectDistanceFieldLighting = true!)
    // -----------------------------------------------------------------------
    {
        const FVector BridgeLoc(MonzaMeta::SopraelevataXCm, MonzaMeta::SopraelevataYCm, MonzaMeta::SopraelevataRoadZCm);
        OvalBridges.Emplace(FRotator(0.0, MonzaMeta::SopraelevataYawDeg, 0.0), BridgeLoc, FVector::OneVector);
        ForestExclusions.Add({FVector2D(MonzaMeta::SopraelevataXCm, MonzaMeta::SopraelevataYCm), 5200.0});

        // Historic Parallel Banked Oval Remnant east of Main Straight (pure visual heritage!)
        for (double BankStM : {5480.0, 5620.0, 140.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BankStM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Base = Survey.Line[Row] + Right * 7600.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            OvalBankings.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Base.X, Base.Y, GZ - 20.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), 4600.0});
        }
    }

    // -----------------------------------------------------------------------
    // 3. Monza Architectural Landmarks (Pit Building, Control Tower, Grandstands, S/F Gantry)
    // -----------------------------------------------------------------------
    {
        // Overhead FIA Start/Finish Gantry Bridge at Station 0.0 m
        const int32 R0 = 0;
        const FVector Fwd0 = Survey.Along2D(R0);
        const FVector GantryPos = MonzaRoadOffsetSurface(Survey, R0, 0.0, 0.0);
        StartGantries.Emplace(FRotator(0.0, Fwd0.Rotation().Yaw, 0.0), GantryPos, FVector::OneVector);

        // Twin 145 m FIA Pit Building modules along East (+1) side of Main Straight (~290 m total!)
        for (double PitStM : {5680.0, 50.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(PitStM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * 3200.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            // Front facade (-Y in OBJ -> +Y in UE): on Side=+1 (Right), Yaw=Fwd.Yaw+180 faces -Right (toward track!)
            PitBuildings.Emplace(FRotator(0.0, Fwd.Rotation().Yaw + 180.0, 0.0), FVector(Pos.X, Pos.Y, GZ - 12.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 7600.0});
        }

        // Race Control & Iconic Timing Tower at S/F right
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(5765.0));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * 2400.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            ControlTowers.Emplace(FRotator(0.0, Fwd.Rotation().Yaw + 180.0, 0.0), FVector(Pos.X, Pos.Y, GZ - 12.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 3200.0});
        }

        // Tribuna Centrale Main Grandstands (3 x 78 m modules along West -1 side of Main Straight!)
        for (double StM : {5580.0, 5710.0, 65.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] - Right * 4200.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            // Front seating (-Y in OBJ -> +Y in UE): on Left (-1) side, Yaw=Fwd.Yaw faces +Right (toward track!)
            MainStands.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X, Pos.Y, GZ - 12.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 5200.0});
        }

        // Corner Bank Grandstands: Rettifilo approach, Curva Grande, Ascari, Parabolica & Main Straight South
        struct FStandPlacement { double StM; int32 Side; double OffCm; };
        static constexpr FStandPlacement CornerStands[] = {
            { 340.0, -1, 4600.0 }, // Rettifilo braking outer stand (clear of T1 escape apron)
            { 690.0, -1, 4800.0 }, // Curva Grande entry outer stand
            {3560.0, +1, 4800.0 }, // Ascari outer stand 1
            {3685.0, +1, 4800.0 }, // Ascari outer stand 2
            {4780.0, -1, 5800.0 }, // Parabolica (Alboreto) outer stand 1
            {4925.0, -1, 5800.0 }, // Parabolica (Alboreto) outer stand 2
            {5280.0, -1, 4400.0 }, // Main straight south grandstand
        };
        auto IsStandClearOfTrack = [&](const FVector2D& PtCm, double MinClearCm) -> bool
        {
            const double MinD2 = FMath::Square(MinClearCm);
            for (int32 K = 0; K < N; K += 4)
            {
                const FVector& C = Survey.Line[K];
                const double D2 = FMath::Square(PtCm.X - C.X) + FMath::Square(PtCm.Y - C.Y);
                if (D2 < MinD2) return false;
            }
            return true;
        };
        for (const FStandPlacement& S : CornerStands)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(S.StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const double Yaw = (S.Side < 0) ? Fwd.Rotation().Yaw : (Fwd.Rotation().Yaw + 180.0);
            const FVector Pos = Survey.Line[Row] + Right * (double(S.Side) * S.OffCm);
            if (!IsStandClearOfTrack(FVector2D(Pos.X, Pos.Y), 3200.0)) continue;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            BankStands.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Pos.X, Pos.Y, GZ - 12.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 4200.0});
        }

        // Track 1.0 Wave 2: Packed Tifosi Seated Spectators (bCastShadow=false) on Tribuna Centrale & Corner Stands!
        auto PopulateMonzaStandCrowd = [&](const TArray<FTransform>& Stands,
                                           const TArray<TPair<double, double>>& Bays,
                                           int32 NumRows, double ObjY0, double ObjRowDy,
                                           double Z0, double RowDz)
        {
            for (const FTransform& SXf : Stands)
            {
                for (int32 r = 0; r < NumRows; ++r)
                {
                    const double LocalUeY = -(ObjY0 + double(r) * ObjRowDy + ObjRowDy * 0.52);
                    const double LocalZ = Z0 + double(r) * RowDz + 16.0;
                    for (const TPair<double, double>& Bay : Bays)
                    {
                        for (double lx = Bay.Key + 280.0; lx <= Bay.Value - 280.0; lx += 540.0)
                        {
                            const FVector WorldPos = SXf.TransformPosition(FVector(lx, LocalUeY, LocalZ));
                            MonzaSpectators.Emplace(SXf.GetRotation(), WorldPos, FVector::OneVector);
                        }
                    }
                }
            }
        };
        PopulateMonzaStandCrowd(
            MainStands,
            { {-3760.0, -2500.0}, {-2300.0, -900.0}, {-700.0, +700.0}, {+900.0, +2300.0}, {+2500.0, +3760.0} },
            12, -420.0, 122.0, 175.0, 66.0);
        PopulateMonzaStandCrowd(
            BankStands,
            { {-2480.0, -1300.0}, {-1100.0, -100.0}, {+100.0, +1100.0}, {+1300.0, +2480.0} },
            9, -420.0, 122.0, 175.0, 66.0);

        // Track 1.0 Wave 2: Full-Circuit 3D W-Beam Armco Guardrails & Beveled Jersey Concrete Walls
        // (Pure visual Nanite ISM hugging existing Chaos collision walls -> ZERO physics/box-sweep impact!)
        for (int32 Row = 0; Row < N; Row += 2) // 4.0 m spacing matching 4.0 m W-Beam & Jersey modules
        {
            const int32 RowNext = (Row + 2) % N;
            const double StM = Survey.StationsCm[Row] * 0.01;
            const bool bViaductWall = (StM >= MonzaMeta::SopraelevataStartM - 12.0 && StM <= MonzaMeta::SopraelevataEndM + 12.0);

            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const bool bPitWall = (SideIdx == 1) && (StM >= MonzaMeta::PitWallStartM || StM <= MonzaMeta::PitWallEndM);
                const bool bJersey = bPitWall || bViaductWall;

                // Track 3.0 Wave 0: seat corrugated W-beam front rail flush proud of the flat backing box wall
                // (SM_ArchKit_Monza_ArmcoWBeam front rail is at OBJ Y=-8.5 -> UE +8.5 cm toward track, so center
                // at Wall + 6.5 cm places the corrugated beam 2.0 cm clear in front of SM_MonzaGuardrail_* with
                // zero box-wall intersection and zero collision change!).
                const double LatOff = double(SideSign) * (Survey.Wall(Row, SideIdx) + (bJersey ? 22.0 : 6.5));
                const double LatNext = double(SideSign) * (Survey.Wall(RowNext, SideIdx) + (bJersey ? 22.0 : 6.5));
                const FVector P0 = MonzaRoadOffsetSurface(Survey, Row, LatOff, 0.0);
                const FVector P1 = MonzaRoadOffsetSurface(Survey, RowNext, LatNext, 0.0);
                const FVector Mid = 0.5 * (P0 + P1);
                const FRotator DirRot = (P1 - P0).GetSafeNormal().Rotation();
                // Front face is -Y in OBJ = +Y in UE: SideSign<0 (Left) uses Yaw -> +Y faces Right (track); SideSign>0 uses Yaw+180
                const double Yaw = DirRot.Yaw + (SideSign > 0 ? 180.0 : 0.0);
                const double Pitch = (SideSign > 0) ? -DirRot.Pitch : DirRot.Pitch;
                const FTransform BarrierXf(FRotator(FMath::Clamp(Pitch, -8.0, 8.0), Yaw, 0.0), Mid, FVector::OneVector);
                if (bJersey) JerseyWalls.Add(BarrierXf);
                else ArmcoWBeams.Add(BarrierXf);
            }
        }

        // Trackside BigScreens (front faces -X in OBJ -> Yaw ~= Fwd.Yaw faces oncoming drivers!)
        for (const FStandPlacement& BS : {
            FStandPlacement{5750.0, +1, 1450.0},
            FStandPlacement{ 495.0, +1, 2100.0},
            FStandPlacement{3640.0, -1, 2800.0},
            FStandPlacement{4860.0, +1, 2800.0},
        })
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BS.StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * (double(BS.Side) * BS.OffCm);
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            BigScreens.Emplace(FRotator(0.0, Fwd.Rotation().Yaw + (BS.Side > 0 ? -22.0 : +22.0), 0.0),
                               FVector(Pos.X, Pos.Y, GZ - 10.0), FVector::OneVector);
        }

        // Track 1.1 Wave 1: Full-Density Monza Rear Paddock (matches Silverstone GP paddock richness!)
        // Upgrades original 4 transporters + 4 tents to 12 transporters + 8 tents + 7 modular 2-story Hospitality units!
        for (int32 K = 0; K < 12; ++K)
        {
            const double StM = 5525.0 + double(K) * 34.0;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector TPos = Survey.Line[Row] + Right * 5050.0;
            const double TGZ = EvalMonzaTerrainZCm(Survey, TerrainEval, TPos.X, TPos.Y, TPos.Z);
            RaceTransporters.Emplace(FRotator(0.0, Fwd.Rotation().Yaw + 90.0, 0.0), FVector(TPos.X, TPos.Y, TGZ), FVector::OneVector);
            TyreRacks.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(TPos.X - Right.X * 620.0, TPos.Y - Right.Y * 620.0, TGZ), FVector::OneVector);
            ForestExclusions.Add({FVector2D(TPos.X, TPos.Y), 1400.0});
        }
        for (int32 K = 0; K < 8; ++K)
        {
            const double StM = 5545.0 + double(K) * 48.0;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * 6050.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            HospitalityTents.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X, Pos.Y, GZ), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1300.0});
        }
        int32 MonzaHospSeq = 0;
        for (double StM : {5560.0, 5615.0, 5670.0, 5725.0, 5780.0, 42.0, 98.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * 6850.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            const FTransform HXf(FRotator(0.0, Fwd.Rotation().Yaw + 180.0, 0.0), FVector(Pos.X, Pos.Y, GZ - 10.0), FVector::OneVector);
            if ((MonzaHospSeq++ % 2) == 0) Wave3.PaddockHospitalityA.Add(HXf);
            else Wave3.PaddockHospitalityB.Add(HXf);
            ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1600.0});
        }
        for (double RecStM : {530.0, 1755.0, 2220.0, 3680.0, 4880.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(RecStM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * (Survey.Wall(Row, 1) + 520.0);
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            RecoveryTelehandlers.Emplace(FRotator(0.0, Fwd.Rotation().Yaw + 180.0, 0.0), FVector(Pos.X, Pos.Y, GZ), FVector::OneVector);
        }
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(320.0));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * (Survey.Wall(Row, 1) + 460.0);
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            MedicalVans.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X, Pos.Y, GZ), FVector::OneVector);
            RecoveryFlatbeds.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X + Fwd.X * 900.0, Pos.Y + Fwd.Y * 900.0, GZ), FVector::OneVector);
        }
    }

    // -----------------------------------------------------------------------
    // 4. FIA Micro-Furniture & High-Speed Straight Catch Fencing (EndCullCm >= 135000!)
    // -----------------------------------------------------------------------
    {
        // Track 3.1 / 3.2A: Beveled ArchKit Pit Wall Command Shelters + 2-stance multi-livery engineers,
        // pit crews, overhead air-hose gantry booms, tyre trolleys, nitrogen carts & pit-box numbers 01-20!
        constexpr double MonzaShelterWallOffCm = 280.0;
        constexpr double MonzaApronWallOffCm   = 1320.0;
        constexpr double MonzaFirstBoxStationM = 5580.0;
        constexpr double MonzaBoxPitchM        = 18.0;
        constexpr double MonzaShelterPitchM    = 44.0;
        int32 MonzaShelterSeq = 0;
        auto AddMonzaPitShelter = [&](double StM)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + MonzaShelterWallOffCm, 0.0);
            Wave3.PitWallShelters.Emplace(FRotator(0.0, Yaw + 180.0, 0.0), Pos, FVector::OneVector);
            const FVector Fwd = Survey.Along2D(Row);
            const int32 TeamIdx = MonzaShelterSeq % TrackSceneryMetrics::NumTeamLiveryPalettes;
            Wave3.AddPitEngineer(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), Pos + Fwd * TrackSceneryMetrics::PitEngineerPairOffsetCm, FVector::OneVector),
                TeamIdx, (MonzaShelterSeq % 2) == 1);
            Wave3.AddPitEngineer(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), Pos - Fwd * TrackSceneryMetrics::PitEngineerPairOffsetCm, FVector::OneVector),
                TeamIdx, (MonzaShelterSeq % 2) == 0);
            ++MonzaShelterSeq;
        };
        for (double StM = 5560.0; StM <= 5780.0; StM += MonzaShelterPitchM) AddMonzaPitShelter(StM);
        for (double StM = 20.0; StM <= 180.0; StM += MonzaShelterPitchM) AddMonzaPitShelter(StM);

        for (int32 Box = 1; Box <= TrackSceneryMetrics::StandardPitBoxCount; ++Box)
        {
            const double StM = MonzaFirstBoxStationM + double(Box - 1) * MonzaBoxPitchM;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const double Wall = Survey.Wall(Row, 1);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            const FVector ApronPos = MonzaRoadOffsetSurface(Survey, Row, Wall + MonzaApronWallOffCm, 0.0);
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, ApronPos.X, ApronPos.Y, ApronPos.Z);
            const FVector GroundPos(ApronPos.X, ApronPos.Y, FMath::Max(ApronPos.Z, GZ));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const int32 TeamIdx = (Box - 1) % TrackSceneryMetrics::NumTeamLiveryPalettes;
            Wave3.AddPitNumberBoard(
                FTransform(FRotator(0.0, Yaw + 180.0, 0.0), GroundPos + FVector(0.0, 0.0, TrackSceneryMetrics::PitNumberBoardHeightCm), FVector::OneVector),
                Box);
            // Track 3.2A: Overhead FIA twin-hose pit gantry boom strictly along twin Monza PitBuilding facades
            // (skipping open pit-entry apron < 5614 m and Race Control Tower gap 5746..5780 m!)
            const double WrappedBoxM = WrapStationCm(StM) * 0.01;
            if ((WrappedBoxM >= 5614.0 && WrappedBoxM <= 5746.0) || (WrappedBoxM >= 5780.0 || WrappedBoxM <= 116.0))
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
        // stormwater catch basins, Parco di Monza railings & Lombardy brick estate archways!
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
            FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(OuterSide) * (Wall + BackOffCm), 0.0);
            Pos.Z = FMath::Max(Pos.Z, EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z));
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
        for (double BasinStM : { 180.0, 1140.0, 1520.0, 2720.0, 3120.0, 4120.0, 4480.0, 5240.0, 5620.0 })
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BasinStM));
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            for (int32 SideSign : {-1, +1})
            {
                const FVector BPos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Width(Row) + 114.0), -0.45);
                Wave3.StormCatchBasins.Emplace(FRotator(0.0, Yaw, 0.0), BPos, FVector::OneVector);
            }
        }
        // Parco di Monza wrought-iron estate railings & autumn leaf-litter mounds along visible parkland edges
        struct FMonzaRailSpan { double StartM, EndM; int32 SideIdx; double BackCm; };
        static constexpr FMonzaRailSpan RailSpans[] = {
            { 740.0, 1340.0, 0, 1450.0 }, // Curva Grande outer parkland
            {1920.0, 2380.0, 1, 1350.0 }, // Lesmo woodland boundary
            {2680.0, 3260.0, 0, 1420.0 }, // Serraglio park edge
            {4960.0, 5340.0, 0, 1580.0 }, // Parabolica exit parkland
        };
        for (const FMonzaRailSpan& RS : RailSpans)
        {
            const int32 SideSign = (RS.SideIdx == 0) ? -1 : +1;
            for (double StM = RS.StartM; StM <= RS.EndM; StM += 12.8)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                FVector Pt = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, RS.SideIdx) + RS.BackCm), 0.0);
                if (MonzaMask.bBuilt && MonzaMask.SampleFlags(Pt.X, Pt.Y) != 0u) continue;
                Pt.Z = EvalMonzaTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, Pt.Z) - 4.0;
                const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (SideSign > 0 ? 180.0 : 0.0);
                Wave3.MonzaParkRailings.Emplace(FRotator(0.0, Yaw, 0.0), Pt, FVector::OneVector);
            }
        }
        // Historic Lombardy brick estate archways framing Paddock entrance & Ascari parkland approach
        for (const TPair<double, int32>& Arch : TArray<TPair<double, int32>>{{5495.0, +1}, {3545.0, -1}, {5220.0, -1}})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(Arch.Key));
            const int32 SideIdx = Arch.Value > 0 ? 1 : 0;
            FVector Pt = MonzaRoadOffsetSurface(Survey, Row, double(Arch.Value) * (Survey.Wall(Row, SideIdx) + 2150.0), 0.0);
            Pt.Z = EvalMonzaTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, Pt.Z) - 8.0;
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (Arch.Value > 0 ? 180.0 : 0.0);
            Wave3.MonzaEstateArches.Emplace(FRotator(0.0, Yaw, 0.0), Pt, FVector::OneVector);
            ForestExclusions.Add({FVector2D(Pt.X, Pt.Y), 1400.0});
        }
        for (double SignStM : {5320.0, 340.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(SignStM));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + 85.0, 0.0);
            PitSpeedSigns.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }

        // Track 2.0-C Wave 2: FIA Pit-Exit Status Light & 1 Hz FIA Timing Tower on Main Straight
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(336.0));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + 88.0, 0.0);
            PitExitLights.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(208.0));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + 290.0, 0.0);
            FiaTimingTowers.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }

        // Track 3.0 Wave 2: Iconic Cantilevered Monza Main Straight Podium, 3 FIA Pedestrian Footbridges,
        // Historic Parco di Monza Brick Perimeter Wall & Dusk Stadium Floodlight Masts!
        {
            // Cantilevered F1 Podium anchored strictly behind pit wall (+1), hovering at Z=688 cm over pit wall!
            const int32 PRow = Survey.SampleIndex(WrapStationCm(5770.0));
            const FVector PPos = MonzaRoadOffsetSurface(Survey, PRow, Survey.Wall(PRow, 1) + 280.0, 0.0);
            Wave3.MonzaPodiums.Emplace(
                FRotator(0.0, Survey.Along2D(PRow).Rotation().Yaw + 180.0, 0.0),
                PPos, FVector::OneVector);
        }
        // 3 FIA Pedestrian / Sponsor Footbridges (Main Straight, Curva Grande -> Roggia, Back Straight)
        for (double BrStM : {320.0, 1420.0, 4380.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(BrStM));
            const double WallL = Survey.Wall(Row, 0);
            const double WallR = Survey.Wall(Row, 1);
            const double MidLat = 0.5 * (WallR - WallL);
            const double ScaleY = FMath::Max(1.0, (WallL + WallR + 380.0) / 3160.0);
            const FVector Base = MonzaRoadOffsetSurface(Survey, Row, MidLat, 0.0);
            Wave3.PedestrianBridges.Emplace(
                FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0),
                Base, FVector(1.0, ScaleY, 1.0));
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), 2200.0});
        }
        // Historic Parco di Monza Lombardy Brick Estate Perimeter Wall along outer parkland edges
        for (const TPair<double, double>& WallSpan : TArray<TPair<double, double>>{{5260.0, 5580.0}, {4700.0, 5020.0}})
        {
            for (double StM = WallSpan.Key; StM <= WallSpan.Value; StM += 16.0)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const FVector Base = MonzaRoadOffsetSurface(Survey, Row, -(Survey.Wall(Row, 0) + 2450.0), 0.0);
                if (MonzaMask.bBuilt && MonzaMask.SampleFlags(Base.X, Base.Y) != 0u) continue;
                const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
                Wave3.MonzaParkWalls.Emplace(
                    FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0),
                    FVector(Base.X, Base.Y, GZ - 10.0), FVector::OneVector);
            }
        }
        // Dusk-reactive stadium LED floodlight masts (0 dynamic UE lights; driven by MPC_TrackVenueLighting)
        for (const TPair<double, int32>& FM : TArray<TPair<double, int32>>{
            {5620.0, +1}, {5740.0, +1}, {80.0, +1}, {220.0, +1}, {3640.0, +1}, {4880.0, -1}})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(FM.Key));
            const double Wall = Survey.Wall(Row, FM.Value > 0 ? 1 : 0);
            const FVector Base = MonzaRoadOffsetSurface(Survey, Row, double(FM.Value) * (Wall + 960.0), 0.0);
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Base.X, Base.Y, Base.Z);
            Wave3.FloodlightMasts.Emplace(
                FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw + (FM.Value > 0 ? 180.0 : 0.0), 0.0),
                FVector(Base.X, Base.Y, GZ - 20.0), FVector::OneVector);
            ForestExclusions.Add({FVector2D(Base.X, Base.Y), 1200.0});
        }

        // Marshal LED Panels & Track 1.0 Wave 3 Upgraded FIA Marshal Posts every ~240 m around the 5.793 km loop
        for (int32 K = 0; K < 24; ++K)
        {
            const double StM = double(K) * 240.0 + 95.0;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const int32 SideIdx = (K % 2 == 0) ? 0 : 1;
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 115.0), 0.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            MarshalLEDs.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            MarshalLEDStationsM.Add(float(StM));
            if (K % 2 == 0)
            {
                FVector HutPos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 360.0), 0.0);
                HutPos.Z = EvalMonzaTerrainZCm(Survey, TerrainEval, HutPos.X, HutPos.Y, HutPos.Z) - 6.0;
                Wave3.FiaMarshalPosts.Emplace(FRotator(0.0, Yaw + (SideSign > 0 ? 180.0 : 0.0), 0.0), HutPos, FVector::OneVector);
                ForestExclusions.Add({FVector2D(HutPos.X, HutPos.Y), 950.0});
            }
        }

        // Track 3.1 Wave 1: Continuous 6.15 m flush Monza sponsor board runs along key straights & corners
        // (replaces sparse 96 m Wall+32 cm gaps; flush at Wall-5.5 cm matching Spa/Suzuka + 4-brand Monza rotation!).
        struct FMonzaSponsorRun { double StartM; double EndM; int32 SideIdx; };
        static constexpr FMonzaSponsorRun SponsorRuns[] = {
            { 5380.0, 5780.0, 0 }, // Main straight West wall
            {   20.0,  420.0, 0 }, // Main straight to Rettifilo braking West wall
            {  620.0,  940.0, 1 }, // Curva Grande inside barrier
            { 1180.0, 1620.0, 0 }, // Curva Grande -> Roggia approach
            { 2580.0, 3140.0, 0 }, // Serraglio straight West
            { 3920.0, 4560.0, 1 }, // Back straight to Parabolica braking
            { 5040.0, 5320.0, 1 }, // Parabolica exit
        };
        int32 BoardSeq = 0;
        for (const FMonzaSponsorRun& Run : SponsorRuns)
        {
            const int32 SideSign = (Run.SideIdx == 0) ? -1 : +1;
            for (double StM = Run.StartM; StM + 6.15 <= Run.EndM; StM += 6.15)
            {
                const int32 R0 = Survey.SampleIndex(WrapStationCm(StM));
                const int32 R1 = Survey.SampleIndex(WrapStationCm(StM + 6.0));
                const double Lat0 = double(SideSign) * FMath::Max(Survey.Width(R0) + 250.0, Survey.Wall(R0, Run.SideIdx) - 5.5);
                const double Lat1 = double(SideSign) * FMath::Max(Survey.Width(R1) + 250.0, Survey.Wall(R1, Run.SideIdx) - 5.5);
                const FVector P0 = MonzaRoadOffsetSurface(Survey, R0, Lat0, 5.0);
                const FVector P1 = MonzaRoadOffsetSurface(Survey, R1, Lat1, 5.0);
                const FVector Mid = 0.5 * (P0 + P1);
                const FRotator Rot = (P1 - P0).GetSafeNormal().Rotation();
                const FTransform SpXf(FRotator(FMath::Clamp(Rot.Pitch, -10.0, 10.0), Rot.Yaw + (SideSign > 0 ? 180.0 : 0.0), 0.0), Mid, FVector::OneVector);
                switch (BoardSeq++ % 4)
                {
                case 0:  SponsorMonza.Add(SpXf);      break;
                case 1:  SponsorUnrealTour.Add(SpXf); break;
                case 2:  SponsorGPSeries.Add(SpXf);   break;
                default: SponsorChrono.Add(SpXf);     break;
                }
            }
        }

        // Track 1.0 Wave 3: 3D Recessed Slotted Cast-Iron Drainage Grates strictly in non-driving
        // outer kerb gutter (HalfW + 114 cm, outside 103 cm FIA kerb, NoCollision, bCastShadow=false).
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
                const FVector Pos = MonzaRoadOffsetSurface(Survey, W, double(InnerSide) * (Survey.Width(W) + 114.0), -0.45);
                Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            }
            for (int32 Row = (S0 + S1) / 2; Row <= S1 + 8; Row += 4)
            {
                const int32 W = Survey.WrapIndex(Row);
                const double Yaw = Survey.Along2D(W).Rotation().Yaw;
                const FVector Pos = MonzaRoadOffsetSurface(Survey, W, double(OuterSide) * (Survey.Width(W) + 114.0), -0.45);
                Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            }
        }

        // Track 1.1 Wave 1: FIA Safety & Broadcast Suite, Outer-Arc Tecpro, Continuous Gravel Lips & Monza IsTecproCovered!
        struct FMonzaTecpro { double StartM, EndM; int32 Side; };
        static constexpr FMonzaTecpro TecproRuns[] = {
            { 475.0,  555.0, -1 }, // T1-T2 Rettifilo outer
            {1705.0, 1795.0, +1 }, // T4-T5 Roggia outer
            {2065.0, 2210.0, -1 }, // T6 Lesmo 1 outer
            {2420.0, 2505.0, -1 }, // T7 Lesmo 2 outer
            {3490.0, 3575.0, +1 }, // T8 Ascari entry outer
            {3695.0, 3785.0, +1 }, // T10 Ascari exit outer
            {4695.0, 4920.0, -1 }, // T11 Parabolica (Curva Alboreto) outer
        };
        auto IsTecproCovered = [&](double StM, int32 Side) -> bool
        {
            for (const FMonzaTecpro& M : TecproRuns)
            {
                if (M.Side == Side && StM >= M.StartM - 2.0 && StM <= M.EndM + 2.0) return true;
            }
            return false;
        };
        {
            // Outer-Arc-Length Segmented Tecpro (1.20 m single blocks on R < 60 m, 0.0 cm inward intrusion!)
            for (const FMonzaTecpro& T : TecproRuns)
            {
                const int32 SideIdx = (T.Side > 0) ? 1 : 0;
                AppendOuterArcTecproRun(
                    Wave3, T.StartM, T.EndM, T.Side,
                    [&](double StM, FVector& OutCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm) -> bool
                    {
                        const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                        const double WallDist = Survey.Wall(Row, SideIdx);
                        const double SafeFront = FMath::Max(Survey.Width(Row) + 410.0, WallDist - 118.0);
                        const FVector Fwd = Survey.Along2D(Row);
                        OutCenter = Survey.Line[Row];
                        OutRight2D = FVector(-Fwd.Y, Fwd.X, 0.0);
                        OutSafeFrontCm = SafeFront;
                        const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(T.Side) * (SafeFront + 40.0), -4.0);
                        OutGroundZCm = Pos.Z;
                        return true;
                    });
            }

            // High-Altitude Cantilever Broadcast TV Camera Towers (verified clear of Sopraelevata & stands)
            struct FMonzaPostSpec { double StM; int32 Side; double BackCm; };
            static constexpr FMonzaPostSpec TvTowers[] = {
                { 210.0, -1, 620.0 }, // Main Straight / Rettifilo approach
                { 545.0, -1, 640.0 }, // Variante del Rettifilo chicane
                {1745.0, +1, 640.0 }, // Variante della Roggia
                {2175.0, -1, 640.0 }, // Lesmo 1
                {3620.0, +1, 660.0 }, // Variante Ascari
                {4850.0, -1, 680.0 }, // Parabolica (Curva Alboreto)
            };
            for (const FMonzaPostSpec& T : TvTowers)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(T.StM));
                const double Wall = Survey.Wall(Row, T.Side > 0 ? 1 : 0);
                FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(T.Side) * (Wall + T.BackCm), 0.0);
                if (MonzaMask.bBuilt && MonzaMask.SampleFlags(Pos.X, Pos.Y) != 0u) continue;
                Pos.Z = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 10.0;
                const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (T.Side > 0 ? 180.0 : 0.0);
                Wave3.TVCameraTowers.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
                ForestExclusions.Add({FVector2D(Pos.X, Pos.Y), 1100.0});
            }

            // Low-Angle Apex Armored Camera Boxes + FIA Numbered Corner Signs (T1..T11)
            for (int32 Bi = 0; Bi < Survey.Bends.Num(); ++Bi)
            {
                const FBendSpec& B = Survey.Bends[Bi];
                const int32 InnerSide = B.SignedAngleRad > 0.0 ? +1 : -1;
                const int32 OuterSide = -InnerSide;
                const int32 ApexRow = Survey.SampleIndex(WrapStationCm(0.5 * (B.EntryCm + B.ExitCm) * 0.01));
                const FVector CamPos = MonzaRoadOffsetSurface(Survey, ApexRow, double(InnerSide) * (Survey.Width(ApexRow) + 245.0), -1.0);
                const double CamYaw = Survey.Along2D(ApexRow).Rotation().Yaw + (InnerSide > 0 ? 180.0 : 0.0);
                Wave3.ApexCamBoxes.Emplace(FRotator(0.0, CamYaw, 0.0), CamPos, FVector::OneVector);

                const int32 EntryRow = Survey.SampleIndex(WrapStationCm(B.EntryCm * 0.01));
                const double Wall = Survey.Wall(EntryRow, OuterSide > 0 ? 1 : 0);
                FVector SignPos = MonzaRoadOffsetSurface(Survey, EntryRow, double(OuterSide) * (Wall + 165.0), -6.0);
                SignPos.Z = FMath::Max(SignPos.Z, EvalMonzaTerrainZCm(Survey, TerrainEval, SignPos.X, SignPos.Y, SignPos.Z) - 6.0);
                const double SignYaw = Survey.Along2D(EntryRow).Rotation().Yaw + (OuterSide < 0 ? 42.0 : 138.0);
                Wave3.AddCornerSign(FTransform(FRotator(0.0, SignYaw, 0.0), SignPos, FVector::OneVector), Bi + 1);
            }

            // Static / Zero-Ghosting Windsocks at exposed high-speed straights
            static constexpr FMonzaPostSpec Windsocks[] = {
                { 165.0, -1, 520.0 }, {1120.0, -1, 520.0 }, {2980.0, -1, 520.0 },
                {4220.0, +1, 540.0 }, {5140.0, -1, 520.0 },
            };
            for (const FMonzaPostSpec& W : Windsocks)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(W.StM));
                const double Wall = Survey.Wall(Row, W.Side > 0 ? 1 : 0);
                FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(W.Side) * (Wall + W.BackCm), 0.0);
                if (MonzaMask.bBuilt && MonzaMask.SampleFlags(Pos.X, Pos.Y) != 0u) continue;
                Pos.Z = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z) - 8.0;
                Wave3.Windsocks.Emplace(FRotator(0.0, 200.0, 0.0), Pos, FVector::OneVector);
            }

            // Flexible FIA Pit Entry & Pit Exit Delineator Bollards along Main Straight pit-lane splitter
            for (int32 i = 0; i < 6; ++i)
            {
                const int32 RIn = Survey.SampleIndex(WrapStationCm(5240.0 + double(i) * 5.0));
                const FVector PIn = MonzaRoadOffsetSurface(Survey, RIn, Survey.Width(RIn) + 160.0 + double(i) * 16.0, 0.0);
                Wave3.PitBollards.Emplace(FRotator::ZeroRotator, PIn, FVector::OneVector);
                const int32 ROut = Survey.SampleIndex(WrapStationCm(315.0 + double(i) * 5.0));
                const FVector POut = MonzaRoadOffsetSurface(Survey, ROut, Survey.Width(ROut) + 230.0 - double(i) * 16.0, 0.0);
                Wave3.PitBollards.Emplace(FRotator::ZeroRotator, POut, FVector::OneVector);
            }

            // Flush FIA Timing-Loop Tar Cuts + Verge Junction Boxes (S/F, S1, S2, Back Straight Speed Trap, Pit-In)
            for (double StM : { 0.0, MonzaMeta::Sector1EndM, MonzaMeta::Sector2EndM, 4420.0, 5360.0 })
            {
                AppendSurveyTimingLoop(Wave3, Survey, StM, -1,
                    [&Survey](int32 Row, double LatCm, double ZOffCm) { return MonzaRoadOffsetSurface(Survey, Row, LatCm, ZOffCm); });
            }

            // Track 1.1 Wave 1 + Track 3.0 Wave 0 SSOT: Continuous Pure-Visual Spline-Extruded Concrete Gravel Retaining Lips
            // Uses shared EvalMonzaGravelSplitCm matching MonzaCircuitBuilder 1:1 (fixes 5.3..8.3 m asphalt-apron misplacement!).
            for (const MonzaMeta::FMonzaGravelZoneMeta& Z : MonzaMeta::GravelZones)
            {
                const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
                TArray<FVector> LipPts;
                for (double StM = Z.StartM + 3.0; StM <= Z.EndM - 3.0; StM += 2.0)
                {
                    const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                    double InnerEdge = 0.0, GravelEdge = 0.0, WallSpan = 0.0;
                    if (!EvalMonzaGravelSplitCm(Survey.Width(Row), Survey.Wall(Row, SideIdx), Z.bDeepGravel, Z.MinPavedMarginCm, InnerEdge, GravelEdge, WallSpan)
                        || GravelEdge >= Survey.Wall(Row, SideIdx) - 160.0)
                    {
                        if (LipPts.Num() >= 2) AppendContinuousGravelRetainingLip(Wave3.ContinuousGravelLips, LipPts);
                        LipPts.Reset();
                        continue;
                    }
                    LipPts.Add(MonzaRoadOffsetSurface(Survey, Row, double(Z.Side) * GravelEdge, -1.5));
                }
                if (LipPts.Num() >= 2) AppendContinuousGravelRetainingLip(Wave3.ContinuousGravelLips, LipPts);
            }
        }

        // Tyre Conveyor Belts along gravel traps (Track 3.1 Wave 1 FIX: step every 4.2 m matching 420 cm belt width
        // for continuous wrap instead of 16.0 m gaps, while still filtering via IsTecproCovered!).
        for (const MonzaMeta::FMonzaGravelZoneMeta& Z : MonzaMeta::GravelZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            for (double StM = Z.StartM + 4.0; StM < Z.EndM - 4.0; StM += 4.2)
            {
                if (IsTecproCovered(StM, Z.Side)) continue;
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const double Front = FMath::Max(Survey.Width(Row) + 410.0, Survey.Wall(Row, SideIdx) - 110.0);
                const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(Z.Side) * Front, 0.0);
                TyreBelts.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw + (Z.Side > 0 ? 90.0 : -90.0), 0.0), Pos, FVector::OneVector);
            }
        }

        // Continuous Spline Catch Fencing along Main Straight, Rettifilo, Ascari & Parabolica
        // (Published with EndCullCm = 145000 >= 135000 so ZERO pop-in on 1.12 km straight!)
        FBatch WireBatch, SteelBatch;
        int32 Panels = 0;
        Panels += MonzaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 5180.0, 5793.0, 0, 128.0, 295.0, 65.0, 48.0);
        Panels += MonzaAppendSplineCatchFence(WireBatch, SteelBatch, Survey,    0.0,  475.0, 0, 128.0, 295.0, 65.0, 48.0);
        Panels += MonzaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 5240.0, 5793.0, 1, 128.0, 265.0, 55.0, 42.0);
        Panels += MonzaAppendSplineCatchFence(WireBatch, SteelBatch, Survey,    0.0,  420.0, 1, 128.0, 265.0, 55.0, 42.0);
        Panels += MonzaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 3490.0, 3780.0, 1, 128.0, 275.0, 55.0, 42.0);
        Panels += MonzaAppendSplineCatchFence(WireBatch, SteelBatch, Survey, 4680.0, 5080.0, 0, 128.0, 275.0, 55.0, 42.0);
        OutStats.CatchFencePanels = Panels;

        if (!WireBatch.Indices.IsEmpty() || !SteelBatch.Indices.IsEmpty())
        {
            auto* FenceMesh = NewObject<UProceduralMeshComponent>(&Track, TEXT("MonzaCatchFence"));
            FenceMesh->SetMobility(EComponentMobility::Static);
            FenceMesh->SetupAttachment(VisualRoot);
            FenceMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            FenceMesh->SetGenerateOverlapEvents(false);
            FenceMesh->SetCanEverAffectNavigation(false);
            FenceMesh->SetCastShadow(false);
            FenceMesh->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
            FenceMesh->LDMaxDrawDistance = 145000.0f; // >= 135000 cm for 1.12 km straight!
            if (!WireBatch.Indices.IsEmpty())
            {
                WireBatch.Publish(FenceMesh, false, 0);
                UMaterialInterface* WireMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/MI_CatchFenceWire.MI_CatchFenceWire"));
                if (!WireMat) WireMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Silverstone/M_Wire.M_Wire"));
                if (WireMat) FenceMesh->SetMaterial(0, WireMat);
            }
            if (!SteelBatch.Indices.IsEmpty())
            {
                SteelBatch.Publish(FenceMesh, false, 1);
                UMaterialInterface* SteelMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Furniture/MI_MonzaFurn_GalvSteel.MI_MonzaFurn_GalvSteel"));
                if (SteelMat) FenceMesh->SetMaterial(1, SteelMat);
            }
            FenceMesh->RegisterComponent();
        }
    }

    // -----------------------------------------------------------------------
    // 5. <= 60 Low-Poly Opaque Canopy Reflection Proxy Strips along Forest Corridors
    //    (Curva Grande, Roggia, Lesmo 1/2, Serraglio; bVisibleInRayTracing = true!)
    // -----------------------------------------------------------------------
    {
        struct FProxyCorridor { double StartM, EndM; int32 SideMask; double StepM; };
        static constexpr FProxyCorridor ProxyRuns[] = {
            { 680.0, 1580.0, 3, 125.0 }, // Curva Grande
            {1840.0, 2600.0, 3, 125.0 }, // Lesmo 1 & 2
            {2680.0, 3240.0, 3, 140.0 }, // Serraglio
        };
        for (const FProxyCorridor& C : ProxyRuns)
        {
            for (double StM = C.StartM; StM <= C.EndM && CanopyProxies.Num() < MonzaMaxReflProxies; StM += C.StepM)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const FVector Fwd = Survey.Along2D(Row);
                const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                for (int32 SideIdx = 0; SideIdx < 2 && CanopyProxies.Num() < MonzaMaxReflProxies; ++SideIdx)
                {
                    if ((C.SideMask & (1 << SideIdx)) == 0) continue;
                    const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                    // Tucked behind the first treeline (Wall + 19 m -> clear of >= 8-10 m open sky corridor!)
                    const double OffCm = Survey.Wall(Row, SideIdx) + 1900.0;
                    const FVector Pos = Survey.Line[Row] + Right * (double(SideSign) * OffCm);
                    const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
                    CanopyProxies.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X, Pos.Y, GZ), FVector::OneVector);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // 6. Anti-Shimmer Lombardy Broadleaf Parkland (Parco di Monza: Oak / OldOak / Beech)
    //    - Total ISM <= 7,200; Close (<= 60 m) shadow-casting masked <= 2,200 (MI_MonzaLeaf_*)
    //    - Mid (60-115 m) non-shadow; Far (> 115 m & stand/pit backdrop) 100% opaque Nanite crowns!
    //    - >= 8-10 m open sky corridor above asphalt in Curva Grande/Roggia/Lesmo/Serraglio
    //    - All 4 infield crane pockets (R >= 45 m) strictly forest-free!
    // -----------------------------------------------------------------------
    {
        FRandomStream Rng(45619);
        int32 TotalTreeCount = 0;
        int32 CloseShadowCount = 0;

        auto IsClearForTree = [&](double X, double Y, double MinBorderM, double MinBarrierM) -> bool
        {
            if (MonzaMask.bBuilt)
            {
                if (MonzaMask.SampleFlags(X, Y) != 0u) return false;
                if (MonzaMask.BorderDistM(X, Y) < MinBorderM) return false;
                if (MonzaMask.BarrierDistM(X, Y) < MinBarrierM) return false;
            }
            const FVector2D Pt(X, Y);
            for (const FMonzaExclusionCircle& Ex : ForestExclusions)
            {
                if (FVector2D::DistSquared(Pt, Ex.CenterCm) < FMath::Square(Ex.RadiusCm))
                    return false;
            }
            return true;
        };

        auto ExactTrackDistM = [&](double X, double Y) -> double
        {
            double MinD2 = 1e18;
            for (int32 K = 0; K < N; K += 8)
            {
                const FVector& C = Survey.Line[K];
                const double D2 = FMath::Square(X - C.X) + FMath::Square(Y - C.Y);
                if (D2 < MinD2) MinD2 = D2;
            }
            return FMath::Sqrt(MinD2) * 0.01;
        };

        auto TryPlantBroadleaf = [&](double X, double Y, double HeightCm, double DistFromTrackM,
                                     bool bForceOpaqueFar, bool bTryShrub)
        {
            if (TotalTreeCount >= MonzaMaxTrees) return;
            bool bCov = false;
            const double FallM = Survey.FallbackHeightM(X, Y, bCov);
            if (!bCov) return;

            const double TrueTrackDistM = FMath::Min(DistFromTrackM, ExactTrackDistM(X, Y));
            const double GroundCm = EvalMonzaTerrainZCm(Survey, TerrainEval, X, Y, FallM * 100.0);
            const FVector Loc(X, Y, GroundCm - 45.0);
            const FRotator Rot(Rng.FRandRange(-2.0, 2.0), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.0, 2.0));
            const float Species = Rng.FRand();
            const bool bIsPoplar = (Species >= 0.85f);
            const double ScaleZ = (HeightCm / 1000.0) * (bIsPoplar ? Rng.FRandRange(1.18, 1.38) : 1.0);
            const double ScaleXY = ScaleZ * (bIsPoplar ? Rng.FRandRange(0.92, 1.08) : Rng.FRandRange(0.90, 1.18));
            const FTransform Xf(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));

            // Contender C Wave 1 strict distance-tier contract:
            //   - Close (<= 75 m): Dual-Layer Hybrid Nanite Hero Trees + Lombardy Poplars (shadow-casting)
            //   - Mid (75..135 m): Dual-Layer Hybrid Nanite Hero Trees + Lombardy Poplars (shadowless; baked 3D Cavity AO)
            //   - Far (STRICTLY > 135 m): 4-Tree Fused Leaf-Textured Opaque Nanite Groves (Dusk-aligned backlit SSS!)
            const bool bUseOpaqueFar = (TrueTrackDistM > 135.0) || (bForceOpaqueFar && TrueTrackDistM > 125.0);
            if (bUseOpaqueFar)
            {
                const double GroveScaleZ = HeightCm / 1150.0;
                const double GroveScaleXY = GroveScaleZ * Rng.FRandRange(0.92, 1.16);
                const FTransform GroveXf(
                    FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0),
                    FVector(X, Y, GroundCm - 55.0),
                    FVector(GroveScaleXY, GroveScaleXY, GroveScaleZ));
                if (Species < 0.56f) FarGroveOak.Add(GroveXf);
                else FarGroveBeech.Add(GroveXf);
                ++OutStats.FarOpaqueTrees;
                ++TotalTreeCount;
                return;
            }

            if (TrueTrackDistM <= 75.0 && CloseShadowCount < MonzaMaxCloseShadowTrees)
            {
                if (Species < 0.22f) CloseOakSpread.Add(Xf);
                else if (Species < 0.38f) CloseOakTall.Add(Xf);
                else if (Species < 0.50f) CloseOakVeteran.Add(Xf);
                else if (Species < 0.68f) CloseBeechBroad.Add(Xf);
                else if (Species < 0.85f) CloseBeechTall.Add(Xf);
                else ClosePoplar.Add(Xf);
                ++CloseShadowCount;
                ++OutStats.CloseShadowTrees;
                ++TotalTreeCount;
            }
            else
            {
                if (Species < 0.22f) MidOakSpread.Add(Xf);
                else if (Species < 0.38f) MidOakTall.Add(Xf);
                else if (Species < 0.50f) MidOakVeteran.Add(Xf);
                else if (Species < 0.68f) MidBeechBroad.Add(Xf);
                else if (Species < 0.85f) MidBeechTall.Add(Xf);
                else MidPoplar.Add(Xf);
                ++OutStats.MidTrees;
                ++TotalTreeCount;
            }

            // Wave 1 Multi-Story Roadside Understory: photorealistic botanical EdgeSapling clusters (2.8-5.0 m)
            // grounding front-row wooded corridor trunks (Lesmo, Serraglio, Curva Grande, Rettifilo, Ascari)
            // to eliminate bare flat-grass sightlines beneath tall canopies (0 extra leaf textures!).
            if (bTryShrub && TrueTrackDistM <= 64.0 && EdgeSaplings.Num() < 1100 && Rng.FRand() < 0.84f)
            {
                const int32 SapCount = (Rng.FRand() < 0.48f) ? 2 : 1;
                for (int32 Si = 0; Si < SapCount && EdgeSaplings.Num() < 1100; ++Si)
                {
                    const double Ang = Rng.FRandRange(0.0, UE_DOUBLE_TWO_PI);
                    const double Dist = Rng.FRandRange(175.0, 450.0);
                    const double SX = X + FMath::Cos(Ang) * Dist;
                    const double SY = Y + FMath::Sin(Ang) * Dist;
                    if (IsClearForTree(SX, SY, 9.5, 7.5))
                    {
                        const double SGround = EvalMonzaTerrainZCm(Survey, TerrainEval, SX, SY, GroundCm);
                        const double ScZ = Rng.FRandRange(0.72, 1.24);
                        const double ScXY = ScZ * Rng.FRandRange(0.92, 1.22);
                        EdgeSaplings.Emplace(
                            FRotator(Rng.FRandRange(-2.5, 2.5), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.5, 2.5)),
                            FVector(SX, SY, SGround - 18.0),
                            FVector(ScXY, ScXY, ScZ));
                    }
                }
            }

            if (bTryShrub && Shrubs.Num() < 950 && Rng.FRand() < 0.55f)
            {
                const double Ang = Rng.FRandRange(0.0, UE_DOUBLE_TWO_PI);
                const double Dist = Rng.FRandRange(140.0, 360.0);
                const double SX = X + FMath::Cos(Ang) * Dist;
                const double SY = Y + FMath::Sin(Ang) * Dist;
                if (IsClearForTree(SX, SY, 9.0, 7.0))
                {
                    const double SGround = EvalMonzaTerrainZCm(Survey, TerrainEval, SX, SY, GroundCm);
                    const double SS = Rng.FRandRange(0.95, 1.48);
                    Shrubs.Emplace(FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0),
                                   FVector(SX, SY, SGround - 16.0), FVector(SS, SS, SS));
                }
            }
            // Track 1.1 Wave 1: Offline-merged 4-5 m composite woodland-edge clusters (~64% fewer instances!)
            // Concentrated strictly at exposed Parco di Monza tree roots (TrueTrackDistM <= 68 m) -> recovers NaniteVB!
            if (TrueTrackDistM <= 68.0)
            {
                const int32 TotalClusters = Wave3.UnderstoryClusterA.Num()
                    + Wave3.UnderstoryClusterB.Num() + Wave3.UnderstoryClusterC.Num();
                if (TotalClusters < 2400 && Rng.FRand() < 0.82f)
                {
                    const double CS = Rng.FRandRange(0.96, 1.38);
                    const FTransform CXf(
                        FRotator(Rng.FRandRange(-3.0, 3.0), Rng.FRandRange(0.0, 360.0), Rng.FRandRange(-3.0, 3.0)),
                        FVector(X, Y, GroundCm - 5.0),
                        FVector(CS, CS, Rng.FRandRange(0.88, 1.22)));
                    const float PickC = Rng.FRand();
                    if (PickC < 0.36f) Wave3.UnderstoryClusterA.Add(CXf);
                    else if (PickC < 0.68f) Wave3.UnderstoryClusterB.Add(CXf);
                    else Wave3.UnderstoryClusterC.Add(CXf);
                }
            }
        };

        // Pass A: Trackside Parco di Monza Lombardy Broadleaf Corridors
        // Strictly maintains >= 8-10 m open sky corridor directly above asphalt (Wall + >= 12 m trunk setback!)
        struct FMonzaForestCorridor
        {
            double StartM, EndM;
            int32 SideMask; // 1 = left (-1), 2 = right (+1), 3 = both
            double NearMinM, NearMaxM;
            double FarMaxM;
            int32 StepRows;
            bool bBackdropOpaqueOnly;
        };
        static constexpr FMonzaForestCorridor Corridors[] = {
            // Track 1.0 Wave 2 FIX: Main Straight & Paddock foreground (52..135 m) now plants high-detail
            // Italian Oaks & Beeches (bBackdropOpaqueOnly=false!); FarOpaque strictly > 135 m!
            {5160.0, 5792.0, 3, 52.0, 128.0, 290.0, 6, false },
            {   0.0,  465.0, 3, 52.0, 128.0, 290.0, 6, false },
            // Curva Grande (T3): Iconic Lombardy parkland broadleaf corridor with >= 10 m open sky above road!
            { 600.0, 1650.0, 3, 12.5,  64.0, 265.0, 4, false },
            // Variante della Roggia (T4-T5) & Lesmo 1 / Lesmo 2 (T6-T7) dense royal park woodland!
            {1650.0, 2620.0, 3, 12.5,  64.0, 270.0, 4, false },
            // Serraglio straight (T7 -> Sopraelevata -> Ascari) classic tree-lined Italian avenue!
            {2620.0, 3460.0, 3, 12.5,  64.0, 265.0, 4, false },
            // Variante Ascari & Back Straight broadleaf parkland belts
            {3460.0, 4660.0, 3, 14.0,  68.0, 265.0, 5, false },
            // Parabolica (Curva Alboreto) outer parkland frame (high-detail <= 135 m, FarOpaque > 135 m!)
            {4660.0, 5160.0, 3, 28.0, 118.0, 275.0, 6, false },
        };

        for (const FMonzaForestCorridor& C : Corridors)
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

                    // Near/Mid tiers
                    for (int32 Tier = 0; Tier < 2; ++Tier)
                    {
                        const double OffFromWallM = FMath::Lerp(C.NearMinM, C.NearMaxM, (Tier + Rng.FRand()) * 0.5);
                        const double OffM = WallM + OffFromWallM;
                        const double AlongJitCm = Rng.FRandRange(-420.0, 420.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 13.5, 11.5))
                        {
                            TryPlantBroadleaf(Pt.X, Pt.Y, Rng.FRandRange(1250.0, 1950.0), OffM,
                                              C.bBackdropOpaqueOnly, !C.bBackdropOpaqueOnly && Tier == 0);
                        }
                    }
                    // Far opaque 4-tree parkland canopy groves (strictly > 135 m, ~19 m footprint -> stride 2!)
                    if (((Row / FMath::Max(1, C.StepRows)) % 2) == 0)
                    {
                        const double T = Rng.FRand();
                        const double OffM = WallM + FMath::Lerp(FMath::Max(C.NearMaxM + 20.0, 145.0), C.FarMaxM, T);
                        const double AlongJitCm = Rng.FRandRange(-720.0, 720.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 18.0, 15.0) && ExactTrackDistM(Pt.X, Pt.Y) > 135.0)
                        {
                            TryPlantBroadleaf(Pt.X, Pt.Y, Rng.FRandRange(1400.0, 2150.0), OffM, true, false);
                        }
                    }
                }
            }
        }

        // Pass B: Broad Parco di Monza Lombardy Parkland Woodland Groves
        // ExactTrackDistM guarantees foreground trees (<= 135 m) ALWAYS get Hero Dual-Layer Trees,
        // while distant woodland (> 135 m) uses 4-tree fused opaque leaf-textured groves on a 54 m grid
        // so the 305 m aerial infield canopy stays richly filled with zero origami prism strips!
        const FBox Bounds = Survey.BoundsCm;
        constexpr double GridStepCm = 5400.0;
        for (double Y = Bounds.Min.Y - 45000.0; Y <= Bounds.Max.Y + 45000.0 && TotalTreeCount < MonzaMaxTrees; Y += GridStepCm)
        {
            for (double X = Bounds.Min.X - 45000.0; X <= Bounds.Max.X + 45000.0 && TotalTreeCount < MonzaMaxTrees; X += GridStepCm)
            {
                const double NVal = FMath::PerlinNoise2D(FVector2D(X, Y) / 32000.0);
                if (NVal < -0.18) continue;
                const double PX = X + Rng.FRandRange(-1600.0, 1600.0);
                const double PY = Y + Rng.FRandRange(-1600.0, 1600.0);
                if (!IsClearForTree(PX, PY, 28.0, 22.0)) continue;
                const double RealTrackM = ExactTrackDistM(PX, PY);
                const bool bIsFar = (RealTrackM > 135.0);
                TryPlantBroadleaf(PX, PY, Rng.FRandRange(1350.0, 2150.0), RealTrackM, bIsFar, !bIsFar);
            }
        }

        // Contender C: Parco di Monza Outer Layered Broadleaf Skyline Ribbons (185-235 m staggered perimeter ring)
        // Replaces 7-sided faceted cones with leaf-textured opaque multi-tier broadleaf forest walls!
        {
            int32 WallIdx = 0;
            for (double StM = 0.0; StM < LenM; StM += 58.0, ++WallIdx)
            {
                const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
                const FVector Fwd = Survey.Along2D(Row);
                const FVector Right(-Fwd.Y, Fwd.X, 0.0);
                for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
                {
                    const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                    const double ExtraM = ((WallIdx + SideIdx) % 2 == 0) ? 185.0 : 230.0;
                    const double OffCm = Survey.Wall(Row, SideIdx) + ExtraM * 100.0;
                    const FVector Pt = Survey.Line[Row] + Right * (double(SideSign) * OffCm);
                    if (!IsClearForTree(Pt.X, Pt.Y, 32.0, 26.0) || ExactTrackDistM(Pt.X, Pt.Y) < 140.0) continue;
                    const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pt.X, Pt.Y, Pt.Z);
                    const double ScXY = Rng.FRandRange(1.02, 1.24);
                    const double ScZ  = Rng.FRandRange(1.00, 1.28);
                    HybridSkylineWalls.Emplace(
                        FRotator(0.0, Fwd.Rotation().Yaw + Rng.FRandRange(-12.0, 12.0), 0.0),
                        FVector(Pt.X, Pt.Y, GZ - 70.0),
                        FVector(ScXY, 1.05, ScZ));
                }
            }
            // Track 3.0 Wave 3: Distant Brianza / Lombardy Prealps foothills silhouette north of Parco di Monza
            {
                const FVector2D MCtr(Bounds.GetCenter().X, Bounds.GetCenter().Y);
                const double HalfX = 0.5 * (Bounds.Max.X - Bounds.Min.X);
                const double HalfY = 0.5 * (Bounds.Max.Y - Bounds.Min.Y);
                for (int32 Bi = 0; Bi < 9; ++Bi)
                {
                    const double Ang = FMath::DegreesToRadians(20.0 + double(Bi) * 17.5);
                    const double BX = MCtr.X + FMath::Cos(Ang) * (HalfX + 78000.0);
                    const double BY = MCtr.Y + FMath::Sin(Ang) * (HalfY + 78000.0);
                    const double BZ = EvalMonzaTerrainZCm(Survey, TerrainEval, BX, BY, 0.0) - 420.0;
                    Wave3.SkylineBrianzaRidges.Emplace(
                        FRotator(0.0, FMath::RadiansToDegrees(Ang) + 90.0, 0.0),
                        FVector(BX, BY, BZ), FVector(1.25, 1.15, 0.95 + 0.25 * double(Bi % 3)));
                }
            }
            // Track 2.0-C Wave 1: Calibrated far-distance culling for Monza SkylineFarTreeWalls
            // (keeps full 1.12 km Main Straight, Curva Grande, Serraglio & Parabolica horizons 100% solid
            // while culling opposite-end woodland walls beyond 1.35-1.75 km).
            Wave3.SkylineFarTreeWallStartCullCm = 135000;
            Wave3.SkylineFarTreeWallEndCullCm = 175000;
            // Add low ivy/undergrowth clusters hugging the 1955 Sopraelevata concrete bridge pier roots
            const double BrYawRad = FMath::DegreesToRadians(MonzaMeta::SopraelevataYawDeg);
            const FVector BrAlong(FMath::Cos(BrYawRad), FMath::Sin(BrYawRad), 0.0);
            const FVector BrSide(-BrAlong.Y, BrAlong.X, 0.0);
            for (double SideSgn : {-1.0, +1.0})
            {
                for (double OffAlong : {-1500.0, -1100.0, +1100.0, +1500.0})
                {
                    const FVector P = FVector(MonzaMeta::SopraelevataXCm, MonzaMeta::SopraelevataYCm, 0.0)
                        + BrAlong * OffAlong + BrSide * (SideSgn * 620.0);
                    const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, P.X, P.Y, MonzaMeta::SopraelevataRoadZCm);
                    Wave3.UnderstorySlopeSkirt.Emplace(
                        FRotator(0.0, MonzaMeta::SopraelevataYawDeg + (SideSgn > 0 ? 0.0 : 180.0), 0.0),
                        FVector(P.X, P.Y, GZ - 8.0), FVector(1.05, 1.0, 1.05));
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // 7. Spawn Knockable Brake Boards (MaxDrawDistanceCm = 85000!) & Bollards
    // -----------------------------------------------------------------------
    auto SpawnMonzaKnockable = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms,
                                   const TCHAR* Prefix, float MaxDrawCm) -> int32
    {
        if (Xforms.IsEmpty()) return 0;
        if (UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, AssetPath))
        {
            return TourTrackCollision::SpawnKnockableStaticProps(
                &Track, Track.GetRootComponent(), Asset, Xforms,
                KnockablePhysMat, 3.8f, Prefix, OutKnockableProps, true, MaxDrawCm);
        }
        return 0;
    };
    OutStats.BrakeBoards += SpawnMonzaKnockable(TEXT("/Game/Track/Monza/Furniture/SM_MonzaBrakeBoard_200.SM_MonzaBrakeBoard_200"), Brake200, TEXT("MonzaBrake200"), 85000.0f);
    OutStats.BrakeBoards += SpawnMonzaKnockable(TEXT("/Game/Track/Monza/Furniture/SM_MonzaBrakeBoard_150.SM_MonzaBrakeBoard_150"), Brake150, TEXT("MonzaBrake150"), 85000.0f);
    OutStats.BrakeBoards += SpawnMonzaKnockable(TEXT("/Game/Track/Monza/Furniture/SM_MonzaBrakeBoard_100.SM_MonzaBrakeBoard_100"), Brake100, TEXT("MonzaBrake100"), 85000.0f);
    OutStats.BrakeBoards += SpawnMonzaKnockable(TEXT("/Game/Track/Monza/Furniture/SM_MonzaBrakeBoard_50.SM_MonzaBrakeBoard_50"),   Brake50,  TEXT("MonzaBrake50"),  85000.0f);
    OutStats.ChicaneBollards = SpawnMonzaKnockable(TEXT("/Game/Track/Monza/Furniture/SM_MonzaChicaneBollard.SM_MonzaChicaneBollard"), ChicaneBollards, TEXT("MonzaBollard"), 65000.0f);

    // -----------------------------------------------------------------------
    // 8. Publish Closed Solid Sopraelevata Bridge, Landmarks, Furniture & Reflection Proxies
    // -----------------------------------------------------------------------
    // Closed solid Nanite Sopraelevata Bridge: NoCollision, bVisibleInRayTracing = true, bAffectDistanceFieldLighting = true!
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaOvalBridge.SM_MonzaOvalBridge"), OvalBridges, true, 0, 0, true, true);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaOvalBanking.SM_MonzaOvalBanking"), OvalBankings, true, 0, 0, false, true);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaPitBuilding.SM_MonzaPitBuilding"), PitBuildings, true, 0, 0, false, true);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaRaceControlTower.SM_MonzaRaceControlTower"), ControlTowers, true, 0, 0, false, true);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaMainGrandstand.SM_MonzaMainGrandstand"), MainStands, true, 0, 0, false, true);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaBankGrandstand.SM_MonzaBankGrandstand"), BankStands, true, 0, 0, false, true);
    // Item 630 Pillar 2: Overhead track-spanning Start Gantry must occlude HWRT sky reflections (bRayTracing = true).
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaStartGantry.SM_MonzaStartGantry"), StartGantries, true, 0, 0, true, false);

    // Track 1.0 Wave 2: Full-Circuit 3D W-Beam Armco Guardrails, Beveled Jersey Walls & Zero-Shadow Tifosi Spectators!
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_ArmcoWBeam.SM_ArchKit_Monza_ArmcoWBeam"),           ArmcoWBeams,     false, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_JerseyWall.SM_ArchKit_Monza_JerseyWall"),           JerseyWalls,     false, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_SpectatorCluster.SM_ArchKit_Monza_SpectatorCluster"), MonzaSpectators, false,  55000,  88000, false, false);

    // Low-Poly Opaque Canopy Reflection Proxies (<= 60 strips, ray-tracing-only so zero visual proxy domes!)
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaCanopyReflProxy.SM_MonzaCanopyReflProxy"), CanopyProxies, false, 0, 0, true, false, nullptr, nullptr, true);

    // Trackside FIA Furniture (EndCullCm >= 135000 on high-speed straights!)
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaTyreConveyorBelt.SM_MonzaTyreConveyorBelt"),     TyreBelts,     true,  95000, 140000, false, false);
    TourTrackLiveSignals::PublishDynamicMarshalPanelsISM(
        Track, VisualRoot,
        TEXT("/Game/Track/Monza/Furniture/SM_MonzaMarshalLEDPanel.SM_MonzaMarshalLEDPanel"),
        MarshalLEDs, MarshalLEDStationsM, 100000, 145000, TEXT("MonzaScenery"));
    TourTrackLiveSignals::PublishDynamicPitExitLightsISM(
        Track, VisualRoot, PitExitLights, 95000, 140000, TEXT("MonzaScenery"));
    TourTrackLiveSignals::PublishDynamicTimingTowersISM(
        Track, VisualRoot, FiaTimingTowers, 0, 0, TEXT("MonzaScenery"));
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaMarshalHut.SM_MonzaMarshalHut"),                 MarshalHuts,   true, 110000, 150000, false, false);
    // Track 3.1 Wave 2: Legacy SM_MonzaPitWallStand retired in favor of beveled ArchKit Wave3.PitWallShelters!
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaPitSpeedSign_80.SM_MonzaPitSpeedSign_80"),       PitSpeedSigns, true,  95000, 140000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaArmcoPostReflector.SM_MonzaArmcoPostReflector"), ArmcoPosts,    false, 95000, 140000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaDrainageGrate.SM_MonzaDrainageGrate"),           DrainageGrates,false, 28000,  46000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaBigScreen.SM_MonzaBigScreen"),                   BigScreens,    true,      0,      0, false, false);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_UnrealTour.SM_SponsorBoard_UnrealTour"), SponsorUnrealTour, true, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_GPSeries.SM_SponsorBoard_GPSeries"),     SponsorGPSeries,   true, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Chrono.SM_SponsorBoard_Chrono"),         SponsorChrono,     true, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Monza.SM_SponsorBoard_Monza"),           SponsorMonza,      true, 105000, 145000, false, false);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryTelehandler.SM_RecoveryTelehandler"), RecoveryTelehandlers, true, 65000,  95000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryFlatbed.SM_RecoveryFlatbed"),         RecoveryFlatbeds,     true, 65000,  95000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_MedicalVan.SM_MedicalVan"),                   MedicalVans,          true, 65000,  95000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_HospitalityTent.SM_HospitalityTent"),         HospitalityTents,     true, 85000, 125000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RaceTransporter.SM_RaceTransporter"),         RaceTransporters,     true, 90000, 135000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_TyreRack.SM_TyreRack"),                       TyreRacks,            false, 45000, 70000, false, false);

    // -----------------------------------------------------------------------
    // 9. Contender C: Dual-Layer Hybrid Nanite Broadleaf Parkland (Opaque Early-Z Core +
    //    Tight-Cutout Outer Sprigs + Offline-Baked 3D Volumetric Canopy Lightfield) +
    //    Leaf-Textured Opaque 4-Tree Far Groves (> 135 m) & Layered Broadleaf Skyline Ribbons!
    // -----------------------------------------------------------------------
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Spread.SM_HybridOak_Spread"),   CloseOakSpread,  true,  0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Tall.SM_HybridOak_Tall"),       CloseOakTall,    true,  0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Veteran.SM_HybridOak_Veteran"), CloseOakVeteran, true,  0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"), CloseBeechBroad, true,  0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Tall.SM_HybridBeech_Tall"),   CloseBeechTall,  true,  0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridPoplar_Tall.SM_HybridPoplar_Tall"), ClosePoplar,     true,  0, 0, false, false);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Spread.SM_HybridOak_Spread"),   MidOakSpread,    false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Tall.SM_HybridOak_Tall"),       MidOakTall,      false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Veteran.SM_HybridOak_Veteran"), MidOakVeteran,   false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"), MidBeechBroad,   false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Tall.SM_HybridBeech_Tall"),   MidBeechTall,    false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridPoplar_Tall.SM_HybridPoplar_Tall"), MidPoplar,       false, 0, 0, false, false);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Oak.SM_HybridGrove_Oak"),     FarGroveOak,     false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Beech.SM_HybridGrove_Beech"), FarGroveBeech,   false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridSkyline_BroadleafWall.SM_HybridSkyline_BroadleafWall"),
                    HybridSkylineWalls, false, 135000, 175000, false, false);
    // Wave 2 VSM & Understory Cull Discipline: tighten EdgeSapling cull to 180..280 m (bCastShadow=false)
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/HybridFoliage/SM_HybridEdgeSapling.SM_HybridEdgeSapling"), EdgeSaplings,    false, 18000, 28000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_BotanicalShrub.SM_BotanicalShrub"),                     Shrubs,          false, 55000, 82000, false, false);

    // -----------------------------------------------------------------------
    // 10. <= 50,000 Zero-WPO Static Nanite Grass Tufts (NoCollision, Static VSM Cache)
    // -----------------------------------------------------------------------
    if (MonzaMask.bBuilt && TerrainEval.IsValid())
    {
        UStaticMesh* SwardMesh   = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_GrassSwardDense.SM_GrassSwardDense"));
        UStaticMesh* TussockMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_VergeTussockWild.SM_VergeTussockWild"));
        UStaticMesh* CloverMesh  = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_WeedCloverCluster.SM_WeedCloverCluster"));
        UMaterialInterface* MonzaGrassMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Game/Track/Monza/Materials/MI_MonzaGrassTuft.MI_MonzaGrassTuft"));
        if (!MonzaGrassMat)
            MonzaGrassMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/MI_GrassTuft_Silverstone.MI_GrassTuft_Silverstone"));

        if (SwardMesh && TussockMesh && CloverMesh)
        {
            TArray<FTransform> SwardXforms, TussockXforms, CloverXforms;
            SwardXforms.Reserve(26000);
            TussockXforms.Reserve(16000);
            CloverXforms.Reserve(8000);

            auto MonzaSurfaceRot = [&](double X, double Y, double YawDeg) -> FRotator
            {
                const double Hc = TerrainEval.EvalZCm(X, Y);
                const double Hx = TerrainEval.EvalZCm(X + 120.0, Y);
                const double Hy = TerrainEval.EvalZCm(X, Y + 120.0);
                const FVector Nrm = FVector(-(Hx - Hc) / 120.0, -(Hy - Hc) / 120.0, 1.0).GetSafeNormal();
                const FQuat Tilt = FQuat::FindBetweenNormals(FVector::UpVector, Nrm);
                const FQuat Spin(FVector::UpVector, FMath::DegreesToRadians(YawDeg));
                return (Tilt * Spin).Rotator();
            };

            for (int32 Iy = 2; Iy < MonzaMask.NY - 2; Iy += 2)
            {
                if (SwardXforms.Num() + TussockXforms.Num() + CloverXforms.Num() >= MonzaMaxGrassTufts) break;
                const double BaseY = MonzaMask.MinY + (Iy + 0.5) * FMonzaGroundMask::CellCm;
                const int32 RowOff = Iy * MonzaMask.NX;
                for (int32 Ix = 2; Ix < MonzaMask.NX - 2; Ix += 2)
                {
                    if (SwardXforms.Num() + TussockXforms.Num() + CloverXforms.Num() >= MonzaMaxGrassTufts) break;
                    const int32 Idx = RowOff + Ix;
                    if (MonzaMask.Flags[Idx] != 0u) continue;

                    const double BorderM = double(MonzaMask.DistBorder[Idx]) * FMonzaGroundMask::DistUnitM;
                    const double BarrM   = double(MonzaMask.DistBarrier[Idx]) * FMonzaGroundMask::DistUnitM;
                    const double GravelM = double(MonzaMask.DistGravel[Idx]) * FMonzaGroundMask::DistUnitM;

                    const bool bBarrierSeam = (BarrM >= 0.15 && BarrM <= 2.45);
                    const bool bGravelSeam  = (GravelM >= 0.15 && GravelM <= 1.75);
                    const bool bBorderSeam  = (BorderM >= 0.30 && BorderM <= 1.85);
                    const bool bInCorridor  = (BorderM >= 0.30 && BorderM <= 13.5);
                    if (!bBarrierSeam && !bGravelSeam && !bInCorridor) continue;

                    const double H0 = MonzaGrassHash21(Ix, Iy, 29u);
                    double KeepProb = 0.0;
                    if (bBarrierSeam || bGravelSeam) KeepProb = 0.88;
                    else if (bBorderSeam) KeepProb = 0.78;
                    else KeepProb = (BorderM <= 6.5) ? 0.72 : 0.42;
                    if (H0 > KeepProb) continue;

                    const double BaseX = MonzaMask.MinX + (Ix + 0.5) * FMonzaGroundMask::CellCm;
                    const double H1 = MonzaGrassHash21(Ix, Iy, 47u);
                    const double H2 = MonzaGrassHash21(Ix, Iy, 71u);
                    const double H3 = MonzaGrassHash21(Ix, Iy, 97u);
                    const double Px = BaseX + (H1 - 0.5) * 125.0;
                    const double Py = BaseY + (H2 - 0.5) * 125.0;
                    if (MonzaMask.SampleFlags(Px, Py) != 0u) continue;

                    double AbsDistCm = 1e6;
                    double ClearWallM = 1e4;
                    const double TerZ = TerrainEval.EvalZCm(Px, Py, &AbsDistCm, &ClearWallM);
                    if (ClearWallM < 0.75) continue;

                    const double Sxy = 0.90 + 0.38 * H3;
                    const double Sz = (bBarrierSeam || bGravelSeam)
                        ? (0.86 + 0.32 * MonzaGrassHash21(Ix, Iy, 127u))
                        : (0.80 + 0.26 * MonzaGrassHash21(Ix, Iy, 127u));
                    const FTransform Tx(MonzaSurfaceRot(Px, Py, H1 * 360.0), FVector(Px, Py, TerZ - 1.2), FVector(Sxy, Sxy, Sz));

                    if (bBarrierSeam || bGravelSeam)
                    {
                        if (H0 < KeepProb * 0.65) TussockXforms.Add(Tx);
                        else if (H0 < KeepProb * 0.88) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                    else if (bBorderSeam)
                    {
                        if (H0 < KeepProb * 0.28) TussockXforms.Add(Tx);
                        else if (H0 < KeepProb * 0.48) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                    else
                    {
                        if (H0 < KeepProb * 0.16) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                }
            }

            const int32 NSward   = MonzaPublishGrassISM(Track, VisualRoot, SwardMesh,   MonzaGrassMat, SwardXforms,   4800, 7600);
            const int32 NTussock = MonzaPublishGrassISM(Track, VisualRoot, TussockMesh, MonzaGrassMat, TussockXforms, 5400, 8500);
            const int32 NClover  = MonzaPublishGrassISM(Track, VisualRoot, CloverMesh,  MonzaGrassMat, CloverXforms,  4500, 6800);
            OutStats.GrassTufts = NSward + NTussock + NClover;
        }
    }

    // Track 1.1 Wave 1: Blind wall-behind understory loop removed (hidden behind solid Armco/Jersey walls);
    // replaced by 4-5 m composite clusters concentrated at visible Parco di Monza tree bases & Sopraelevata piers!

    // Track 1.0 Wave 3 / Track 1.1 Wave 1 FIA Safety/Broadcast Kit, Continuous Gravel Lips, Clustered Understory, Paddock & Skyline!
    PublishWave3TrackDetails(Track, VisualRoot, Wave3,
        TEXT("/Game/Track/ArchKit/Materials/MI_Understory_Monza.MI_Understory_Monza"),
        TEXT("MonzaScenery"));

    OutStats.TyreConveyorBelts   = TyreBelts.Num();
    OutStats.MarshalLEDPanels    = MarshalLEDs.Num();
    OutStats.MarshalHuts         = MarshalHuts.Num() + Wave3.FiaMarshalPosts.Num();
    OutStats.PitWallStands       = PitWallStands.Num();
    OutStats.PitSpeedSigns       = PitSpeedSigns.Num();
    OutStats.ArmcoPosts          = ArmcoPosts.Num();
    OutStats.DrainageGrates      = DrainageGrates.Num() + Wave3.RecessedDrainGrates.Num();
    OutStats.BigScreens          = BigScreens.Num();
    OutStats.SopraelevataBridges = OvalBridges.Num();
    OutStats.CanopyReflProxies   = CanopyProxies.Num();
    OutStats.Shrubs              = Shrubs.Num();
    OutStats.Landmarks           = OvalBridges.Num() + OvalBankings.Num() + PitBuildings.Num()
                                   + ControlTowers.Num() + MainStands.Num() + BankStands.Num() + StartGantries.Num();

    UE_LOG(LogTemp, Display,
           TEXT("TOUR Monza Wave 1 scenery built: brakeBoards=%d bollards=%d bridge=%d landmarks=%d reflProxies=%d trees=(close:%d mid:%d far:%d total:%d) grass=%d"),
           OutStats.BrakeBoards, OutStats.ChicaneBollards, OutStats.SopraelevataBridges, OutStats.Landmarks,
           OutStats.CanopyReflProxies, OutStats.CloseShadowTrees, OutStats.MidTrees, OutStats.FarOpaqueTrees,
           OutStats.TotalTrees(), OutStats.GrassTufts);
}
} // namespace TourCircuit
