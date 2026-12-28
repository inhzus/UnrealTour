#include "MonzaScenery.h"
#include "CircuitCollisions.h"
#include "MonzaCircuitBuilder.h"
#include "MonzaSurveyMeta.h"
#include "TourTrack.h"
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
    if (Transforms.IsEmpty()) return;
    UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, AssetPath);
    if (!Asset)
    {
        UE_LOG(LogTemp, Warning, TEXT("MonzaScenery: Missing static mesh asset %s"), AssetPath);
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
    if (bRayTracingOnly)
    {
        ISM->SetRenderInMainPass(false);
        ISM->SetRenderInDepthPass(false);
    }
    // Zero WPO evaluation / velocity writes across ALL foliage & props!
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = 1;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    if (EndCullCm > 0) ISM->SetCullDistances(StartCullCm, EndCullCm);
    ISM->SetStaticMesh(Asset);
    if (Slot0MatOverride) ISM->SetMaterial(0, Slot0MatOverride);
    if (LeafMatOverride)
    {
        const TArray<FStaticMaterial>& Slots = Asset->GetStaticMaterials();
        bool bApplied = false;
        for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
        {
            const FString SlotName = Slots[SlotIdx].MaterialSlotName.ToString();
            const FString MatName = Slots[SlotIdx].MaterialInterface ? Slots[SlotIdx].MaterialInterface->GetName() : FString();
            if (SlotName.Contains(TEXT("Leaf"), ESearchCase::IgnoreCase) ||
                SlotName.Contains(TEXT("Foliage"), ESearchCase::IgnoreCase) ||
                MatName.Contains(TEXT("Leaf"), ESearchCase::IgnoreCase) ||
                (!SlotName.Contains(TEXT("Bark"), ESearchCase::IgnoreCase) &&
                 !MatName.Contains(TEXT("Bark"), ESearchCase::IgnoreCase)))
            {
                ISM->SetMaterial(SlotIdx, LeafMatOverride);
                bApplied = true;
            }
        }
        if (!bApplied && Slots.Num() > 1)
        {
            ISM->SetMaterial(1, LeafMatOverride);
        }
    }
    ISM->AddInstances(Transforms, false, false, false);
    ISM->RegisterComponent();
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
    uint32 H = uint32(X) * 374761393u + uint32(Y) * 668265263u + Seed * 2246822519u;
    H = (H ^ (H >> 13)) * 1274126177u;
    return double((H ^ (H >> 16)) & 0xFFFFFFu) / 16777215.0;
}

int32 MonzaPublishGrassISM(ATourTrack& Track, USceneComponent* Parent, UStaticMesh* Mesh,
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
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = 1;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    ISM->SetCullDistances(StartCullCm, EndCullCm);
    ISM->SetStaticMesh(Mesh);
    if (MatOverride) ISM->SetMaterial(0, MatOverride);
    ISM->AddInstances(Transforms, false, false, false);
    ISM->RegisterComponent();
    return Transforms.Num();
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
    const double LenM = Survey.LengthCm * 0.01;
    auto WrapRow = [&](double StM) -> int32
    {
        double M = FMath::Fmod(StM, LenM);
        if (M < 0.0) M += LenM;
        return Survey.SampleIndex(M * 100.0);
    };
    const int32 SideSign = (SideIdx == 0) ? -1 : +1;
    const FLinearColor WireTint(0.54f, 0.56f, 0.58f);
    const FLinearColor SteelTint(0.46f, 0.48f, 0.50f);

    auto AddUVQuad = [](FBatch& B, const FVector& P0, const FVector& P1, const FVector& P2, const FVector& P3,
                        const FLinearColor& Col, double U0, double U1, double V0, double V1)
    {
        B.Quad(P0, P1, P2, P3, Col);
        B.UVs.Emplace(U0, V0);
        B.UVs.Emplace(U1, V0);
        B.UVs.Emplace(U1, V1);
        B.UVs.Emplace(U0, V1);
        B.UV1.Emplace(V0 * 100.0, 0.0);
        B.UV1.Emplace(V0 * 100.0, 0.0);
        B.UV1.Emplace(V1 * 100.0, 0.0);
        B.UV1.Emplace(V1 * 100.0, 0.0);
    };

    const int32 Steps = FMath::Max(1, FMath::CeilToInt((EndM - StartM) / 2.0));
    double UAccum = 0.0;
    int32 Panels = 0;
    for (int32 S = 0; S < Steps; ++S)
    {
        const double M0 = StartM + double(S) * 2.0;
        const double M1 = FMath::Min(EndM, M0 + 2.0);
        if (M1 <= M0 + 0.1) continue;
        const int32 R0 = WrapRow(M0);
        const int32 R1 = WrapRow(M1);
        const double Lat0 = double(SideSign) * (Survey.Wall(R0, SideIdx) + 24.0);
        const double Lat1 = double(SideSign) * (Survey.Wall(R1, SideIdx) + 24.0);
        const double InLat0 = double(SideSign) * (Survey.Wall(R0, SideIdx) + 24.0 - OverhangInCm);
        const double InLat1 = double(SideSign) * (Survey.Wall(R1, SideIdx) + 24.0 - OverhangInCm);

        const FVector B0 = MonzaRoadOffsetSurface(Survey, R0, Lat0, BaseZOffsetCm);
        const FVector B1 = MonzaRoadOffsetSurface(Survey, R1, Lat1, BaseZOffsetCm);
        const FVector T0 = B0 + FVector(0.0, 0.0, VerticalHeightCm);
        const FVector T1 = B1 + FVector(0.0, 0.0, VerticalHeightCm);
        const FVector O0 = MonzaRoadOffsetSurface(Survey, R0, InLat0, BaseZOffsetCm + VerticalHeightCm + OverhangUpCm);
        const FVector O1 = MonzaRoadOffsetSurface(Survey, R1, InLat1, BaseZOffsetCm + VerticalHeightCm + OverhangUpCm);

        const double SegLenM = FVector::Dist2D(B0, B1) * 0.01;
        const double U0 = UAccum;
        const double U1 = UAccum + SegLenM * 0.85;
        UAccum = U1;
        ++Panels;

        AddUVQuad(WireBatch, B0, B1, T1, T0, WireTint, U0, U1, 0.0, VerticalHeightCm * 0.0085);
        AddUVQuad(WireBatch, T0, T1, O1, O0, WireTint, U0, U1, 0.0, 0.65);

        if ((S % 2) == 0 || S == Steps - 1)
        {
            const FVector Fwd = (B1 - B0).GetSafeNormal2D();
            const FVector PostHalf = Fwd * 4.5;
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector DepthHalf = Right * 5.0;
            const FVector PBase = B0 - FVector(0.0, 0.0, 18.0);
            AddUVQuad(SteelBatch, PBase - PostHalf + DepthHalf, PBase + PostHalf + DepthHalf, T0 + PostHalf + DepthHalf, T0 - PostHalf + DepthHalf, SteelTint, 0, 1, 0, 1);
            AddUVQuad(SteelBatch, PBase + PostHalf - DepthHalf, PBase - PostHalf - DepthHalf, T0 - PostHalf - DepthHalf, T0 + PostHalf - DepthHalf, SteelTint, 0, 1, 0, 1);
            AddUVQuad(SteelBatch, T0 - PostHalf, T0 + PostHalf, O0 + PostHalf, O0 - PostHalf, SteelTint, 0, 1, 0, 1);
        }
    }
    return Panels;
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
    TArray<FTransform> TyreBelts, MarshalLEDs, MarshalHuts, PitWallStands, PitSpeedSigns;
    TArray<FTransform> ArmcoPosts, DrainageGrates, BigScreens;
    TArray<FTransform> OvalBridges, OvalBankings, PitBuildings, ControlTowers, MainStands, BankStands, StartGantries;
    TArray<FTransform> CanopyProxies;
    TArray<FTransform> CloseOak, CloseOldOak, CloseBeech;
    TArray<FTransform> MidOak, MidOldOak, MidBeech;
    TArray<FTransform> FarBeech, FarOldOak, FarBirch, Shrubs;
    TArray<FTransform> SponsorUnrealTour, SponsorGPSeries, SponsorChrono;
    TArray<FTransform> RecoveryTelehandlers, RecoveryFlatbeds, MedicalVans;
    TArray<FTransform> HospitalityTents, RaceTransporters, TyreRacks;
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

        // Rear Paddock Hospitality Tents, Race Transporters, Tyre Racks & Recovery Vehicles
        for (int32 K = 0; K < 8; ++K)
        {
            const double StM = 5560.0 + double(K) * 42.0;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Fwd = Survey.Along2D(Row);
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector Pos = Survey.Line[Row] + Right * 5400.0;
            const double GZ = EvalMonzaTerrainZCm(Survey, TerrainEval, Pos.X, Pos.Y, Pos.Z);
            if (K % 2 == 0)
                RaceTransporters.Emplace(FRotator(0.0, Fwd.Rotation().Yaw + 90.0, 0.0), FVector(Pos.X, Pos.Y, GZ), FVector::OneVector);
            else
                HospitalityTents.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X, Pos.Y, GZ), FVector::OneVector);
            TyreRacks.Emplace(FRotator(0.0, Fwd.Rotation().Yaw, 0.0), FVector(Pos.X - Right.X * 600.0, Pos.Y - Right.Y * 600.0, GZ), FVector::OneVector);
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
        // Pit Wall Timing Stands & 80 km/h Pit Speed Signs along 1.12 km Main Straight
        for (double StM = 5560.0; StM <= 5780.0; StM += 28.0)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + 180.0, 0.0);
            PitWallStands.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw + 90.0, 0.0), Pos, FVector::OneVector);
        }
        for (double StM = 20.0; StM <= 180.0; StM += 28.0)
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + 180.0, 0.0);
            PitWallStands.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw + 90.0, 0.0), Pos, FVector::OneVector);
        }
        for (double SignStM : {5320.0, 340.0})
        {
            const int32 Row = Survey.SampleIndex(WrapStationCm(SignStM));
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, Survey.Wall(Row, 1) + 85.0, 0.0);
            PitSpeedSigns.Emplace(FRotator(0.0, Survey.Along2D(Row).Rotation().Yaw, 0.0), Pos, FVector::OneVector);
        }

        // Marshal LED Panels & Huts every ~240 m around the 5.793 km loop
        for (int32 K = 0; K < 24; ++K)
        {
            const double StM = double(K) * 240.0 + 95.0;
            const int32 Row = Survey.SampleIndex(WrapStationCm(StM));
            const int32 SideIdx = (K % 2 == 0) ? 0 : 1;
            const int32 SideSign = (SideIdx == 0) ? -1 : +1;
            const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 115.0), 0.0);
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            MarshalLEDs.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            if (K % 2 == 0)
            {
                const FVector HutPos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 360.0), 0.0);
                MarshalHuts.Emplace(FRotator(0.0, Yaw + (SideSign > 0 ? 180.0 : 0.0), 0.0), HutPos, FVector::OneVector);
            }
        }

        // Armco Reflector Posts & Trackside Sponsor Boards (high-speed straight cull >= 135000 cm!)
        for (int32 Row = 0; Row < N; Row += 16)
        {
            const double Yaw = Survey.Along2D(Row).Rotation().Yaw;
            for (int32 SideIdx = 0; SideIdx < 2; ++SideIdx)
            {
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const FVector Pos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 26.0), 0.0);
                ArmcoPosts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
            }
            if ((Row % 64) == 0)
            {
                const FVector GratePos = MonzaRoadOffsetSurface(Survey, Row, -(Survey.Width(Row) + 110.0), 0.0);
                DrainageGrates.Emplace(FRotator(0.0, Yaw, 0.0), GratePos, FVector::OneVector);
            }
            if ((Row % 48) == 0)
            {
                const int32 SideIdx = ((Row / 48) % 2);
                const int32 SideSign = (SideIdx == 0) ? -1 : +1;
                const FVector SpPos = MonzaRoadOffsetSurface(Survey, Row, double(SideSign) * (Survey.Wall(Row, SideIdx) + 32.0), 0.0);
                const FTransform SpXf(FRotator(0.0, Yaw + (SideSign > 0 ? 180.0 : 0.0), 0.0), SpPos, FVector::OneVector);
                const int32 Brand = (Row / 48) % 3;
                if (Brand == 0) SponsorUnrealTour.Add(SpXf);
                else if (Brand == 1) SponsorGPSeries.Add(SpXf);
                else SponsorChrono.Add(SpXf);
            }
        }

        // Tyre Conveyor Belts along gravel traps (4.2 m belt runs along local Y -> +90 deg aligns flush with wall!)
        for (const MonzaMeta::FMonzaGravelZoneMeta& Z : MonzaMeta::GravelZones)
        {
            const int32 SideIdx = (Z.Side > 0) ? 1 : 0;
            for (double StM = Z.StartM + 8.0; StM < Z.EndM - 8.0; StM += 16.0)
            {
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

        auto TryPlantBroadleaf = [&](double X, double Y, double HeightCm, double DistFromTrackM,
                                     bool bForceOpaqueFar, bool bTryShrub)
        {
            if (TotalTreeCount >= MonzaMaxTrees) return;
            bool bCov = false;
            const double FallM = Survey.FallbackHeightM(X, Y, bCov);
            if (!bCov) return;

            const double GroundCm = EvalMonzaTerrainZCm(Survey, TerrainEval, X, Y, FallM * 100.0);
            const FVector Loc(X, Y, GroundCm - 55.0);
            const FRotator Rot(Rng.FRandRange(-2.0, 2.0), Rng.FRandRange(-180.0, 180.0), Rng.FRandRange(-2.0, 2.0));
            const double ScaleZ = HeightCm / 1000.0;
            const double ScaleXY = ScaleZ * Rng.FRandRange(0.88, 1.20);
            const FTransform Xf(Rot, Loc, FVector(ScaleXY, ScaleXY, ScaleZ));
            const float Species = Rng.FRand();

            const bool bUseOpaqueFar = bForceOpaqueFar || (DistFromTrackM > 115.0);
            if (bUseOpaqueFar)
            {
                // 100% BLEND_OPAQUE single-sided Nanite far crowns (> 115 m & grandstand/pit backdrop!)
                if (Species < 0.48f) FarBeech.Add(Xf);
                else if (Species < 0.86f) FarOldOak.Add(Xf);
                else FarBirch.Add(Xf);
                ++OutStats.FarOpaqueTrees;
                ++TotalTreeCount;
                return;
            }

            if (DistFromTrackM <= 60.0 && CloseShadowCount < MonzaMaxCloseShadowTrees)
            {
                // Close (<= 60 m) shadow-casting broadleaf with MI_MonzaLeaf_* (Roughness>=0.80, Spec<=0.16, AlphaBoost>=1.50)
                if (Species < 0.42f) CloseOak.Add(Xf);
                else if (Species < 0.72f) CloseOldOak.Add(Xf);
                else CloseBeech.Add(Xf);
                ++CloseShadowCount;
                ++OutStats.CloseShadowTrees;
                ++TotalTreeCount;
            }
            else
            {
                // Mid (60-115 m) non-shadow broadleaf
                if (Species < 0.42f) MidOak.Add(Xf);
                else if (Species < 0.72f) MidOldOak.Add(Xf);
                else MidBeech.Add(Xf);
                ++OutStats.MidTrees;
                ++TotalTreeCount;
            }

            if (bTryShrub && Shrubs.Num() < 1100 && Rng.FRand() < 0.65f)
            {
                const double Ang = Rng.FRandRange(0.0, UE_DOUBLE_TWO_PI);
                const double Dist = Rng.FRandRange(130.0, 320.0);
                const double SX = X + FMath::Cos(Ang) * Dist;
                const double SY = Y + FMath::Sin(Ang) * Dist;
                if (IsClearForTree(SX, SY, 9.0, 7.0))
                {
                    const double SGround = EvalMonzaTerrainZCm(Survey, TerrainEval, SX, SY, GroundCm);
                    const double SS = Rng.FRandRange(0.85, 1.32);
                    Shrubs.Emplace(FRotator(0.0, Rng.FRandRange(-180.0, 180.0), 0.0),
                                   FVector(SX, SY, SGround - 16.0), FVector(SS, SS, SS));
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
            // Grandstand & Pit backdrop: 100% BLEND_OPAQUE far Nanite crowns behind structures (zero shimmer!)
            {5160.0, 5792.0, 3, 62.0, 115.0, 290.0, 7, true  },
            {   0.0,  465.0, 3, 62.0, 115.0, 290.0, 7, true  },
            // Curva Grande (T3): Iconic Lombardy parkland broadleaf corridor with >= 10 m open sky above road!
            { 600.0, 1650.0, 3, 12.5,  54.0, 260.0, 4, false },
            // Variante della Roggia (T4-T5) & Lesmo 1 / Lesmo 2 (T6-T7) dense royal park woodland!
            {1650.0, 2620.0, 3, 12.5,  54.0, 265.0, 4, false },
            // Serraglio straight (T7 -> Sopraelevata -> Ascari) classic tree-lined Italian avenue!
            {2620.0, 3460.0, 3, 12.5,  54.0, 260.0, 4, false },
            // Variante Ascari & Back Straight broadleaf parkland belts
            {3460.0, 4660.0, 3, 14.0,  58.0, 260.0, 5, false },
            // Parabolica (Curva Alboreto) outer parkland frame (behind stands)
            {4660.0, 5160.0, 3, 28.0,  75.0, 270.0, 6, true  },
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
                    // Far opaque parkland canopy belts (> 115 m)
                    for (int32 Tier = 0; Tier < 2; ++Tier)
                    {
                        const double T = (Tier + Rng.FRand()) * 0.5;
                        const double OffM = WallM + FMath::Lerp(FMath::Max(C.NearMaxM + 10.0, 108.0), C.FarMaxM, T);
                        const double AlongJitCm = Rng.FRandRange(-640.0, 640.0);
                        const FVector Pt = Center + Right * (double(SideSign) * OffM * 100.0) + Fwd * AlongJitCm;
                        if (IsClearForTree(Pt.X, Pt.Y, 18.0, 15.0))
                        {
                            TryPlantBroadleaf(Pt.X, Pt.Y, Rng.FRandRange(1400.0, 2200.0), OffM, true, false);
                        }
                    }
                }
            }
        }

        // Pass B: Broad Parco di Monza Lombardy Parkland Woodland Groves (100% opaque FarCrown Nanite!)
        const FBox Bounds = Survey.BoundsCm;
        constexpr double GridStepCm = 4600.0;
        for (double Y = Bounds.Min.Y - 45000.0; Y <= Bounds.Max.Y + 45000.0 && TotalTreeCount < MonzaMaxTrees; Y += GridStepCm)
        {
            for (double X = Bounds.Min.X - 45000.0; X <= Bounds.Max.X + 45000.0 && TotalTreeCount < MonzaMaxTrees; X += GridStepCm)
            {
                const double NVal = FMath::PerlinNoise2D(FVector2D(X, Y) / 32000.0);
                if (NVal < -0.15) continue;
                const double PX = X + Rng.FRandRange(-1400.0, 1400.0);
                const double PY = Y + Rng.FRandRange(-1400.0, 1400.0);
                if (!IsClearForTree(PX, PY, 26.0, 22.0)) continue;
                TryPlantBroadleaf(PX, PY, Rng.FRandRange(1450.0, 2300.0), 150.0, true, false);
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
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaStartGantry.SM_MonzaStartGantry"), StartGantries, true, 0, 0, false, false);

    // Low-Poly Opaque Canopy Reflection Proxies (<= 60 strips, ray-tracing-only so zero visual proxy domes!)
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Landmarks/SM_MonzaCanopyReflProxy.SM_MonzaCanopyReflProxy"), CanopyProxies, false, 0, 0, true, false, nullptr, nullptr, true);

    // Trackside FIA Furniture (EndCullCm >= 135000 on high-speed straights!)
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaTyreConveyorBelt.SM_MonzaTyreConveyorBelt"),     TyreBelts,     true,  95000, 140000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaMarshalLEDPanel.SM_MonzaMarshalLEDPanel"),       MarshalLEDs,   true, 100000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaMarshalHut.SM_MonzaMarshalHut"),                 MarshalHuts,   true, 110000, 150000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaPitWallStand.SM_MonzaPitWallStand"),             PitWallStands, true,      0,      0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaPitSpeedSign_80.SM_MonzaPitSpeedSign_80"),       PitSpeedSigns, true,  95000, 140000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaArmcoPostReflector.SM_MonzaArmcoPostReflector"), ArmcoPosts,    false, 95000, 140000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaDrainageGrate.SM_MonzaDrainageGrate"),           DrainageGrates,false, 28000,  46000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Monza/Furniture/SM_MonzaBigScreen.SM_MonzaBigScreen"),                   BigScreens,    true,      0,      0, false, false);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_UnrealTour.SM_SponsorBoard_UnrealTour"), SponsorUnrealTour, true, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_GPSeries.SM_SponsorBoard_GPSeries"),     SponsorGPSeries,   true, 105000, 145000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Furniture/SM_SponsorBoard_Chrono.SM_SponsorBoard_Chrono"),         SponsorChrono,     true, 105000, 145000, false, false);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryTelehandler.SM_RecoveryTelehandler"), RecoveryTelehandlers, true, 65000,  95000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RecoveryFlatbed.SM_RecoveryFlatbed"),         RecoveryFlatbeds,     true, 65000,  95000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_MedicalVan.SM_MedicalVan"),                   MedicalVans,          true, 65000,  95000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_HospitalityTent.SM_HospitalityTent"),         HospitalityTents,     true, 85000, 125000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_RaceTransporter.SM_RaceTransporter"),         RaceTransporters,     true, 90000, 135000, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/Props/SM_TyreRack.SM_TyreRack"),                       TyreRacks,            false, 45000, 70000, false, false);

    // -----------------------------------------------------------------------
    // 9. Publish Anti-Shimmer Lombardy Broadleaf Trees (Oak / OldOak / Beech — ZERO cedar/spruce!)
    //    Close/Mid leaf material overridden to MI_MonzaLeaf_* (Roughness>=0.80, Spec<=0.16, AlphaBoost>=1.50)
    //    Far (> 115 m & stand/pit backdrop) uses 100% BLEND_OPAQUE single-sided Nanite crowns!
    // -----------------------------------------------------------------------
    UMaterialInterface* LeafOak   = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/MI_MonzaLeaf_EnglishOak.MI_MonzaLeaf_EnglishOak"));
    UMaterialInterface* LeafOld   = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/MI_MonzaLeaf_OldOak.MI_MonzaLeaf_OldOak"));
    UMaterialInterface* LeafBeech = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/Monza/Materials/MI_MonzaLeaf_EnglishBeech.MI_MonzaLeaf_EnglishBeech"));

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_EnglishOak.SM_EnglishOak"),         CloseOak,    true,  0, 0, false, false, LeafOak);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_OldOak.SM_OldOak"),                 CloseOldOak, true,  0, 0, false, false, LeafOld);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_EnglishBeech.SM_EnglishBeech"),     CloseBeech,  true,  0, 0, false, false, LeafBeech);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_EnglishOak.SM_EnglishOak"),         MidOak,      false, 0, 0, false, false, LeafOak);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_OldOak.SM_OldOak"),                 MidOldOak,   false, 0, 0, false, false, LeafOld);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_EnglishBeech.SM_EnglishBeech"),     MidBeech,    false, 0, 0, false, false, LeafBeech);

    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_FarCrown_EnglishBeech.SM_FarCrown_EnglishBeech"), FarBeech,  false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_FarCrown_OldOak.SM_FarCrown_OldOak"),             FarOldOak, false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_FarCrown_SilverBirch.SM_FarCrown_SilverBirch"),   FarBirch,  false, 0, 0, false, false);
    PublishMonzaISM(Track, VisualRoot, TEXT("/Game/Track/SM_BotanicalShrub.SM_BotanicalShrub"),               Shrubs,    false, 55000, 82000, false, false);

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

    OutStats.TyreConveyorBelts   = TyreBelts.Num();
    OutStats.MarshalLEDPanels    = MarshalLEDs.Num();
    OutStats.MarshalHuts         = MarshalHuts.Num();
    OutStats.PitWallStands       = PitWallStands.Num();
    OutStats.PitSpeedSigns       = PitSpeedSigns.Num();
    OutStats.ArmcoPosts          = ArmcoPosts.Num();
    OutStats.DrainageGrates      = DrainageGrates.Num();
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
