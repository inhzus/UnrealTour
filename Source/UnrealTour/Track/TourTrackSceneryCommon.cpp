#include "TourTrackSceneryCommon.h"
#include "TourCircuitBuilderCommon.h"
#include "TourTrack.h"
#include "TourTrackLiveSignals.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "StaticMeshResources.h"

namespace TourCircuit
{

FLinearColor EvalSilverstoneVenueLayerTint(int32 LayerId)
{
    switch (LayerId)
    {
    case 55: return TrackPalette::VenueRunoffTint;
    case 32: return TrackPalette::VenueGravelTint;
    case 35: case 3: case 31: case 0: return Silver * 0.84f;
    case 1: case 34: return TrackPalette::VenueAsphaltDarkTint;
    case 59: return TrackPalette::VenueSandBorderTint;
    case 7: case 48: case 62: case 63: case 64: case 65:
        return TrackPalette::VenueBrightFacadeTint;
    case 47: return TrackPalette::VenueMidFacadeTint;
    default: return TrackPalette::VenueDefaultTint;
    }
}

FVector2D ComputeRoadVertexArcUV3(
    double RowIndex,
    double RowLenM,
    double SubFrac,
    double NominalYCm,
    double ActualLatCm,
    double NominalEdgeCm,
    double KerbEnv,
    double HeightScale)
{
    const double AbsNomY = FMath::Abs(NominalYCm);
    const double DistOutCm = AbsNomY - NominalEdgeCm;

    // 1. Longitudinal 3D arc length along sawtooth kerb ribs (seam-continuous at SubFrac 0 and 1).
    double ArcAlongM = (RowIndex + SubFrac) * RowLenM;
    if (KerbEnv > 1e-4 && DistOutCm > 0.0 && DistOutCm < FiaKerbWidthCm)
    {
        const double ClampedF = FMath::Clamp(SubFrac, 0.0, 1.0);
        const double RibPitchM = RowLenM / 3.0;
        constexpr double RiseFrac = 0.33;
        const double RiseLenM = RiseFrac * RibPitchM;
        const double FallLenM = (1.0 - RiseFrac) * RibPitchM;
        const double RibDzM = (HeightScale * KerbEnv * EvalFiaKerbRibAmpCm(DistOutCm)) * 0.01;
        const double RiseHypM = FMath::Sqrt(RiseLenM * RiseLenM + RibDzM * RibDzM);
        const double FallHypM = FMath::Sqrt(FallLenM * FallLenM + RibDzM * RibDzM);
        const double RibTotalHypM = RiseHypM + FallHypM;

        const double ScaledRib = ClampedF * 3.0;
        const double RibIdx = FMath::FloorToDouble(FMath::Min(ScaledRib, 2.999999));
        const double Phase = ScaledRib - RibIdx;
        double LocalHypM = 0.0;
        if (Phase <= RiseFrac)
        {
            LocalHypM = (Phase / RiseFrac) * RiseHypM;
        }
        else
        {
            LocalHypM = RiseHypM + ((Phase - RiseFrac) / (1.0 - RiseFrac)) * FallHypM;
        }
        // Normalize within each 2 m row to preserve exact continuity at SubFrac = 0 & 1 while
        // redistributing texels proportionally across the steeper 22 cm leading rib ramp.
        const double NormSub = (RibIdx * RibTotalHypM + LocalHypM) / FMath::Max(1e-6, 3.0 * RibTotalHypM);
        ArcAlongM = (RowIndex + NormSub) * RowLenM;
    }

    // 2. Lateral 3D surface arc length across inner chamfer, crown & outer drop.
    //    Use true lateral ActualLatCm on flat carriageway and exact piecewise-linear 3D arc length
    //    on raised kerbs so sloped inner/outer bevels never stretch concrete textures!
    double ArcAcrossM = ActualLatCm * 0.01;
    if (KerbEnv > 1e-4 && DistOutCm > 0.0)
    {
        const double SignY = (NominalYCm >= 0.0) ? 1.0 : -1.0;
        const double EdgeActualCm = FMath::Abs(ActualLatCm) - DistOutCm;
        const double ClampedDist = FMath::Min(DistOutCm, FiaKerbWidthCm);

        double ArcKerbCm = 0.0;
        double PrevX = 0.0;
        double PrevH = 0.0;
        for (int32 Seg = 1; Seg < UE_ARRAY_COUNT(FiaKerbCrossSectionCutsCm); ++Seg)
        {
            const double NextX = FiaKerbCrossSectionCutsCm[Seg];
            const double EndX = FMath::Min(ClampedDist, NextX);
            if (EndX > PrevX)
            {
                const double EndH = EvalFiaKerbHeightCm(EndX, KerbEnv, SubFrac, HeightScale);
                const double DX = EndX - PrevX;
                const double DH = EndH - PrevH;
                ArcKerbCm += FMath::Sqrt(DX * DX + DH * DH);
                PrevX = EndX;
                PrevH = EndH;
            }
            if (ClampedDist <= NextX) break;
        }
        if (DistOutCm > FiaKerbWidthCm)
        {
            ArcKerbCm += (DistOutCm - FiaKerbWidthCm);
        }
        ArcAcrossM = SignY * (EdgeActualCm + ArcKerbCm) * 0.01;
    }

    return FVector2D(ArcAlongM, ArcAcrossM);
}

UStaticMesh* PublishStaticNaniteISM(
    AActor& Owner,
    USceneComponent* Parent,
    const TCHAR* AssetPath,
    const TArray<FTransform>& Transforms,
    const FStaticISMOptions& Options)
{
    if (Transforms.IsEmpty() || !Parent)
    {
        return nullptr;
    }
    UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, AssetPath);
    if (!Asset)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing static mesh asset %s"), Options.LogContext, AssetPath);
        return nullptr;
    }

    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Owner);
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    const bool bIsOverheadOccluder = (Options.RayTracingRole == ETrackStructureRayTracingRole::OverheadTrackOccluder);
    ISM->SetCastShadow(Options.bCastShadow || bIsOverheadOccluder);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = Options.bRayTracing || bIsOverheadOccluder;
    ISM->bAffectDistanceFieldLighting = Options.bAffectDF;
    if (Options.bRayTracingOnly)
    {
        ISM->SetRenderInMainPass(false);
        ISM->SetRenderInDepthPass(false);
    }
    // Lock static Nanite meshes onto UE's 100% fixed-function raster path (zero WPO evaluation/velocity writes).
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = Options.WpoDisableDistanceCm;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    if (Options.EndCullCm > 0)
    {
        ISM->SetCullDistances(Options.StartCullCm, Options.EndCullCm);
    }
    ISM->SetStaticMesh(Asset);
    if (Options.Slot0MatOverride)
    {
        ISM->SetMaterial(0, Options.Slot0MatOverride);
    }
    if (Options.CoreMatOverride || Options.LeafMatOverride)
    {
        const TArray<FStaticMaterial>& Slots = Asset->GetStaticMaterials();
        bool bAppliedLeaf = false;
        for (int32 SlotIdx = 0; SlotIdx < Slots.Num(); ++SlotIdx)
        {
            const FString SlotName = Slots[SlotIdx].MaterialSlotName.ToString();
            const FString MatName = Slots[SlotIdx].MaterialInterface ? Slots[SlotIdx].MaterialInterface->GetName() : FString();
            const bool bIsBark = SlotName.Contains(TEXT("Bark"), ESearchCase::IgnoreCase) ||
                                 MatName.Contains(TEXT("Bark"), ESearchCase::IgnoreCase);
            const bool bIsCore = SlotName.Contains(TEXT("Core"), ESearchCase::IgnoreCase) ||
                                 MatName.Contains(TEXT("Core"), ESearchCase::IgnoreCase) ||
                                 MatName.Contains(TEXT("FarGrove"), ESearchCase::IgnoreCase);
            if (Options.CoreMatOverride && bIsCore)
            {
                ISM->SetMaterial(SlotIdx, Options.CoreMatOverride);
                continue;
            }
            if (Options.LeafMatOverride && !bIsBark && !bIsCore)
            {
                ISM->SetMaterial(SlotIdx, Options.LeafMatOverride);
                bAppliedLeaf = true;
            }
        }
        if (Options.LeafMatOverride && !bAppliedLeaf && Slots.Num() > 1)
        {
            ISM->SetMaterial(Slots.Num() - 1, Options.LeafMatOverride);
        }
    }
    ISM->AddInstances(Transforms, false, false, false);
    ISM->RegisterComponent();
    return Asset;
}

int32 PublishStaticGrassISM(
    AActor& Owner,
    USceneComponent* Parent,
    UStaticMesh* Mesh,
    UMaterialInterface* MatOverride,
    const TArray<FTransform>& Transforms,
    int32 StartCullCm,
    int32 EndCullCm,
    int32 WpoDisableDistanceCm)
{
    if (!Mesh || Transforms.IsEmpty() || !Parent)
    {
        return 0;
    }
    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Owner);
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
    ISM->WorldPositionOffsetDisableDistance = WpoDisableDistanceCm;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    ISM->SetCullDistances(StartCullCm, EndCullCm);
    ISM->SetStaticMesh(Mesh);
    if (MatOverride)
    {
        ISM->SetMaterial(0, MatOverride);
    }
    ISM->AddInstances(Transforms, false, false, false);
    ISM->RegisterComponent();
    return Transforms.Num();
}

int32 AppendSplineCatchFence(
    FBatch& WireBatch,
    FBatch& SteelBatch,
    const FTourCircuitSurvey& Survey,
    const FSplineCatchFenceSpec& Spec,
    TFunctionRef<FVector(int32 Row, double LatCm, double ZOffCm)> EvalSurface)
{
    const double LenM = Survey.LengthCm * 0.01;
    auto WrapRow = [&](double StM) -> int32
    {
        double M = FMath::Fmod(StM, LenM);
        if (M < 0.0) M += LenM;
        return Survey.SampleIndex(M * 100.0);
    };
    const int32 SideSign = (Spec.SideIdx == 0) ? -1 : +1;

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

    auto AddCableRibbon = [&](const FVector& A, const FVector& B, double HalfThickCm)
    {
        const FVector ZOff(0.0, 0.0, HalfThickCm);
        AddUVQuad(SteelBatch, A - ZOff, B - ZOff, B + ZOff, A + ZOff, TrackPalette::CatchFenceSteel, 0.0, 1.0, 0.4, 0.6);
        AddUVQuad(SteelBatch, B - ZOff, A - ZOff, A + ZOff, B + ZOff, TrackPalette::CatchFenceSteel, 0.0, 1.0, 0.4, 0.6);
    };

    const int32 Steps = FMath::Max(1, FMath::CeilToInt((Spec.EndM - Spec.StartM) / 2.0));
    double UAccum = 0.0;
    int32 Panels = 0;

    for (int32 S = 0; S < Steps; ++S)
    {
        const double M0 = Spec.StartM + double(S) * 2.0;
        const double M1 = FMath::Min(Spec.EndM, M0 + 2.0);
        if (M1 <= M0 + 0.1) continue;
        const int32 R0 = WrapRow(M0);
        const int32 R1 = WrapRow(M1);
        const double Lat0 = double(SideSign) * (Survey.Wall(R0, Spec.SideIdx) + Spec.WallOffsetCm);
        const double Lat1 = double(SideSign) * (Survey.Wall(R1, Spec.SideIdx) + Spec.WallOffsetCm);
        const double InLat0 = double(SideSign) * (Survey.Wall(R0, Spec.SideIdx) + Spec.WallOffsetCm - Spec.OverhangInCm);
        const double InLat1 = double(SideSign) * (Survey.Wall(R1, Spec.SideIdx) + Spec.WallOffsetCm - Spec.OverhangInCm);

        const FVector B0 = EvalSurface(R0, Lat0, Spec.BaseZOffsetCm);
        const FVector B1 = EvalSurface(R1, Lat1, Spec.BaseZOffsetCm);
        const FVector T0 = B0 + FVector(0.0, 0.0, Spec.VerticalHeightCm);
        const FVector T1 = B1 + FVector(0.0, 0.0, Spec.VerticalHeightCm);
        const FVector O0 = EvalSurface(R0, InLat0, Spec.BaseZOffsetCm + Spec.VerticalHeightCm + Spec.OverhangUpCm);
        const FVector O1 = EvalSurface(R1, InLat1, Spec.BaseZOffsetCm + Spec.VerticalHeightCm + Spec.OverhangUpCm);

        const double SegLenM = FVector::Dist2D(B0, B1) * 0.01;
        const double U0 = UAccum;
        const double U1 = UAccum + SegLenM * 0.85;
        UAccum = U1;
        ++Panels;

        AddUVQuad(WireBatch, B0, B1, T1, T0, TrackPalette::CatchFenceWire, U0, U1, 0.0, Spec.VerticalHeightCm * 0.0085);
        AddUVQuad(WireBatch, T0, T1, O1, O0, TrackPalette::CatchFenceWire, U0, U1, 0.0, 0.65);

        if (Spec.bIncludeHorizontalCables)
        {
            for (int32 C = 0; C <= 7; ++C)
            {
                const double Frac = double(C) / 7.0;
                const double Thick = (C == 0 || C == 7) ? 3.2 : 1.6;
                AddCableRibbon(FMath::Lerp(B0, T0, Frac), FMath::Lerp(B1, T1, Frac), Thick);
            }
            AddCableRibbon(FMath::Lerp(T0, O0, 0.5), FMath::Lerp(T1, O1, 0.5), 1.6);
            AddCableRibbon(O0, O1, 2.6);
        }

        if ((S % 2) == 0 || S == Steps - 1)
        {
            const FVector Fwd = (B1 - B0).GetSafeNormal2D();
            const FVector PostHalf = Fwd * 4.5;
            const FVector Right(-Fwd.Y, Fwd.X, 0.0);
            const FVector DepthHalf = Right * 5.0;
            const FVector PBase = B0 - FVector(0.0, 0.0, Spec.PostEmbedCm);
            AddUVQuad(SteelBatch, PBase - PostHalf + DepthHalf, PBase + PostHalf + DepthHalf, T0 + PostHalf + DepthHalf, T0 - PostHalf + DepthHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
            AddUVQuad(SteelBatch, PBase + PostHalf - DepthHalf, PBase - PostHalf - DepthHalf, T0 - PostHalf - DepthHalf, T0 + PostHalf - DepthHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
            if (Spec.bFullFourSidedPosts)
            {
                AddUVQuad(SteelBatch, PBase - PostHalf - DepthHalf, PBase - PostHalf + DepthHalf, T0 - PostHalf + DepthHalf, T0 - PostHalf - DepthHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
                AddUVQuad(SteelBatch, PBase + PostHalf + DepthHalf, PBase + PostHalf - DepthHalf, T0 + PostHalf - DepthHalf, T0 + PostHalf + DepthHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
                AddUVQuad(SteelBatch, T0 - PostHalf, T0 + PostHalf, O0 + PostHalf, O0 - PostHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
                AddUVQuad(SteelBatch, T0 + PostHalf, T0 - PostHalf, O0 - PostHalf, O0 + PostHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
            }
            else
            {
                AddUVQuad(SteelBatch, T0 - PostHalf, T0 + PostHalf, O0 + PostHalf, O0 - PostHalf, TrackPalette::CatchFenceSteel, 0, 1, 0, 1);
            }
        }
    }
    return Panels;
}

UStaticMesh* PublishStaticCustomDataNaniteISM(
    AActor& Owner,
    USceneComponent* Parent,
    const TCHAR* AssetPath,
    const TArray<FTransform>& Transforms,
    const TArray<float>& CustomData0,
    const FStaticISMOptions& Options)
{
    if (Transforms.IsEmpty() || !Parent)
    {
        return nullptr;
    }
    UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, AssetPath);
    if (!Asset)
    {
        UE_LOG(LogTemp, Warning, TEXT("%s: Missing static mesh asset %s"), Options.LogContext, AssetPath);
        return nullptr;
    }

    auto* ISM = NewObject<UInstancedStaticMeshComponent>(&Owner);
    ISM->SetMobility(EComponentMobility::Static);
    ISM->SetupAttachment(Parent);
    ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ISM->SetGenerateOverlapEvents(false);
    ISM->SetCanEverAffectNavigation(false);
    const bool bIsOverheadOccluder = (Options.RayTracingRole == ETrackStructureRayTracingRole::OverheadTrackOccluder);
    ISM->SetCastShadow(Options.bCastShadow || bIsOverheadOccluder);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = Options.bRayTracing || bIsOverheadOccluder;
    ISM->bAffectDistanceFieldLighting = Options.bAffectDF;
    ISM->bEvaluateWorldPositionOffset = false;
    ISM->bWorldPositionOffsetWritesVelocity = false;
    ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
    ISM->WorldPositionOffsetDisableDistance = Options.WpoDisableDistanceCm;
    ISM->UpdateInitialEvaluateWorldPositionOffset();
    if (Options.EndCullCm > 0)
    {
        ISM->SetCullDistances(Options.StartCullCm, Options.EndCullCm);
    }
    ISM->SetStaticMesh(Asset);
    ISM->NumCustomDataFloats = 1;
    ISM->AddInstances(Transforms, false, false, false);
    const int32 NData = FMath::Min(Transforms.Num(), CustomData0.Num());
    for (int32 i = 0; i < NData; ++i)
    {
        ISM->SetCustomDataValue(i, 0, CustomData0[i], false);
    }
    ISM->MarkRenderStateDirty();
    ISM->RegisterComponent();
    return Asset;
}

void AppendContinuousGravelRetainingLip(
    FBatch& OutBatch,
    const TArray<FVector>& PolylinePts)
{
    const int32 NumPts = PolylinePts.Num();
    if (NumPts < 2) return;

    // 6-vertex beveled precast concrete cross-section (cm): (LatOffsetFromCenter, ZOffsetFromGround)
    // Exposed crown height = +4.8 cm (strictly <= 5.0 cm!), embedded base = -4.0 cm (zero float/clip!).
    // Ordered Right-bottom -> Right-shoulder -> Right-crown -> Left-crown -> Left-shoulder -> Left-bottom
    // so Quad(P0+Prof[k], P1+Prof[k], P1+Prof[k+1], P0+Prof[k+1]) produces outward normals (+Right, +Up, -Right).
    struct FProfPt { double LatCm; double ZCm; double V; };
    static constexpr FProfPt Profile[] = {
        { +14.0, -4.0, 0.00 }, // Right buried base
        { +14.0, +3.0, 0.18 }, // Right vertical side
        { +11.2, +4.8, 0.28 }, // Right chamfer shoulder -> flat crown (<= 5.0 cm!)
        { -11.2, +4.8, 0.72 }, // Left chamfer shoulder
        { -14.0, +3.0, 0.82 }, // Left vertical side
        { -14.0, -4.0, 1.00 }, // Left buried base
    };
    constexpr int32 NProf = UE_ARRAY_COUNT(Profile);

    // Precompute smooth unit 2D right vectors at every vertex so curved lips miter cleanly with zero seams!
    TArray<FVector> Rights;
    Rights.SetNum(NumPts);
    for (int32 i = 0; i < NumPts; ++i)
    {
        const FVector Prev = PolylinePts[FMath::Max(0, i - 1)];
        const FVector Next = PolylinePts[FMath::Min(NumPts - 1, i + 1)];
        FVector Fwd = (Next - Prev).GetSafeNormal2D();
        if (Fwd.IsNearlyZero()) Fwd = FVector::ForwardVector;
        Rights[i] = FVector(-Fwd.Y, Fwd.X, 0.0);
    }

    const FLinearColor LipCol(0.86f, 0.85f, 0.82f, 1.0f);
    double UAccumM = 0.0;

    auto EmitQuadWithUV = [&](const FVector& A, const FVector& B, const FVector& C, const FVector& D,
                              double U0, double U1, double V0, double V1)
    {
        OutBatch.Quad(A, B, C, D, LipCol);
        OutBatch.UVs.Emplace(U0, V0);
        OutBatch.UVs.Emplace(U1, V0);
        OutBatch.UVs.Emplace(U1, V1);
        OutBatch.UVs.Emplace(U0, V1);
        // UV1.x = height above ground (cm) for MI_Arch_Concrete ground-splash AO compatibility
        OutBatch.UV1.Emplace(FMath::Max(0.0, A.Z), 0.0);
        OutBatch.UV1.Emplace(FMath::Max(0.0, B.Z), 0.0);
        OutBatch.UV1.Emplace(FMath::Max(0.0, C.Z), 0.0);
        OutBatch.UV1.Emplace(FMath::Max(0.0, D.Z), 0.0);
    };

    for (int32 i = 0; i + 1 < NumPts; ++i)
    {
        const FVector& P0 = PolylinePts[i];
        const FVector& P1 = PolylinePts[i + 1];
        const double SegLenM = FVector::Dist2D(P0, P1) * 0.01;
        if (SegLenM < 0.05 || SegLenM > 12.0) continue; // Guard against accidental zone jump

        const double U0 = UAccumM;
        const double U1 = UAccumM + SegLenM;
        UAccumM = U1;

        for (int32 k = 0; k + 1 < NProf; ++k)
        {
            const FVector A = P0 + Rights[i] * Profile[k].LatCm     + FVector(0.0, 0.0, Profile[k].ZCm);
            const FVector B = P1 + Rights[i + 1] * Profile[k].LatCm + FVector(0.0, 0.0, Profile[k].ZCm);
            const FVector C = P1 + Rights[i + 1] * Profile[k + 1].LatCm + FVector(0.0, 0.0, Profile[k + 1].ZCm);
            const FVector D = P0 + Rights[i] * Profile[k + 1].LatCm + FVector(0.0, 0.0, Profile[k + 1].ZCm);
            EmitQuadWithUV(A, B, C, D, U0, U1, Profile[k].V, Profile[k + 1].V);
        }
    }

    // End caps so start and end of each gravel lip terminate as crisp solid beveled blocks
    auto EmitCap = [&](int32 Idx, bool bFlip)
    {
        const FVector& P = PolylinePts[Idx];
        const FVector& R = Rights[Idx];
        const FVector P0 = P + R * Profile[0].LatCm + FVector(0.0, 0.0, Profile[0].ZCm);
        const FVector P1 = P + R * Profile[2].LatCm + FVector(0.0, 0.0, Profile[2].ZCm);
        const FVector P2 = P + R * Profile[3].LatCm + FVector(0.0, 0.0, Profile[3].ZCm);
        const FVector P3 = P + R * Profile[5].LatCm + FVector(0.0, 0.0, Profile[5].ZCm);
        if (!bFlip) EmitQuadWithUV(P0, P1, P2, P3, 0.0, 0.3, 0.0, 1.0);
        else        EmitQuadWithUV(P3, P2, P1, P0, 0.0, 0.3, 0.0, 1.0);
    };
    EmitCap(0, false);
    EmitCap(NumPts - 1, true);
}

void AppendOuterArcTecproRun(
    FWave3TrackDetails& Details,
    double StartM,
    double EndM,
    int32 SideSign,
    TFunctionRef<bool(double StationM, FVector& OutRoadCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm)> EvalStation)
{
    if (EndM <= StartM + 1.0) return;

    // 1. Sample outer offset curve at fine 0.5 m centerline intervals and accumulate TRUE 2D outer arc length!
    constexpr double TecproHalfDepthCm = 40.0; // 76 cm block + 1.8 cm front energy rib + 0.2 cm margin
    struct FCurveSample
    {
        double ArcM = 0.0;
        FVector RoadCenter = FVector::ZeroVector;
        FVector Right2D = FVector::RightVector;
        double SafeFrontCm = 0.0;
        FVector NominalPos = FVector::ZeroVector; // Center of Tecpro block along outer curve
    };

    TArray<FCurveSample> CurveSamples;
    const int32 EstCount = FMath::CeilToInt((EndM - StartM) / 0.5) + 2;
    CurveSamples.Reserve(EstCount);

    for (double StM = StartM; StM <= EndM + 0.01; StM += 0.5)
    {
        const double ClampedSt = FMath::Min(StM, EndM);
        FVector Center, Right2D;
        double SafeFrontCm = 0.0, GroundZCm = 0.0;
        if (!EvalStation(ClampedSt, Center, Right2D, SafeFrontCm, GroundZCm))
        {
            continue;
        }
        Right2D = Right2D.GetSafeNormal2D();
        const FVector NomXY = Center + Right2D * (double(SideSign) * (SafeFrontCm + TecproHalfDepthCm));
        FCurveSample S;
        S.RoadCenter = Center;
        S.Right2D = Right2D;
        S.SafeFrontCm = SafeFrontCm;
        S.NominalPos = FVector(NomXY.X, NomXY.Y, GroundZCm);
        if (!CurveSamples.IsEmpty())
        {
            const double SegM = FVector::Dist2D(CurveSamples.Last().NominalPos, S.NominalPos) * 0.01;
            if (SegM > 8.0) continue; // Ignore discontinuous jump
            S.ArcM = CurveSamples.Last().ArcM + SegM;
        }
        CurveSamples.Add(S);
        if (ClampedSt >= EndM) break;
    }

    if (CurveSamples.Num() < 3) return;
    const double TotalArcM = CurveSamples.Last().ArcM;
    if (TotalArcM < 1.2) return;

    auto EvalAtArc = [&](double TargetArcM) -> FCurveSample
    {
        const double A = FMath::Clamp(TargetArcM, 0.0, TotalArcM);
        int32 Lo = 0, Hi = CurveSamples.Num() - 1;
        while (Lo + 1 < Hi)
        {
            const int32 Mid = (Lo + Hi) / 2;
            if (CurveSamples[Mid].ArcM <= A) Lo = Mid;
            else Hi = Mid;
        }
        const FCurveSample& S0 = CurveSamples[Lo];
        const FCurveSample& S1 = CurveSamples[Hi];
        const double Den = FMath::Max(1e-6, S1.ArcM - S0.ArcM);
        const double Alpha = FMath::Clamp((A - S0.ArcM) / Den, 0.0, 1.0);
        FCurveSample Out;
        Out.ArcM = A;
        Out.RoadCenter = FMath::Lerp(S0.RoadCenter, S1.RoadCenter, Alpha);
        Out.Right2D = FMath::Lerp(S0.Right2D, S1.Right2D, Alpha).GetSafeNormal2D();
        Out.SafeFrontCm = FMath::Lerp(S0.SafeFrontCm, S1.SafeFrontCm, Alpha);
        Out.NominalPos = FMath::Lerp(S0.NominalPos, S1.NominalPos, Alpha);
        return Out;
    };

    auto TangentAtArc = [&](double TargetArcM) -> FVector
    {
        const FCurveSample Sm = EvalAtArc(TargetArcM - 1.5);
        const FCurveSample Sp = EvalAtArc(TargetArcM + 1.5);
        return (Sp.NominalPos - Sm.NominalPos).GetSafeNormal2D();
    };

    // 2. Walk along true 2D outer arc length, selecting 1.20 m single blocks on tight corners (R < 60 m)
    //    and 2.40 m paired blocks on sweepers/straights, with analytical 0.0 cm inward intrusion clamp!
    double CurArcM = 0.0;
    int32 SingleColorSeq = 0;

    while (CurArcM + 0.60 <= TotalArcM)
    {
        const FVector Tm = TangentAtArc(CurArcM - 2.5);
        const FVector Tp = TangentAtArc(CurArcM + 2.5);
        const double CosA = FMath::Clamp(FVector::DotProduct(Tm, Tp), -1.0, 1.0);
        const double DeltaRad = FMath::Acos(CosA);
        const double CurvSpanM = FMath::Max(1.0, FMath::Min(TotalArcM, CurArcM + 2.5) - FMath::Max(0.0, CurArcM - 2.5));
        const double RadiusM = (DeltaRad > 1e-4) ? (CurvSpanM / DeltaRad) : 10000.0;

        const bool bTightCorner = (RadiusM < 60.0) || (TotalArcM - CurArcM < 2.20);
        const double StepM = bTightCorner ? 1.21 : 2.42;
        const double HalfLenCm = bTightCorner ? 60.0 : 120.0;
        const double MidArcM = CurArcM + (bTightCorner ? 0.60 : 1.20);
        if (MidArcM > TotalArcM) break;

        const FCurveSample Mid = EvalAtArc(MidArcM);
        const FVector OuterTan = TangentAtArc(MidArcM);
        if (OuterTan.IsNearlyZero())
        {
            CurArcM += StepM;
            continue;
        }

        // Front ribbed face is -Y in OBJ = +Y in UE:
        // Left side (SideSign < 0) -> Yaw = OuterTan.Yaw (+Y points right, toward track)
        // Right side (SideSign > 0) -> Yaw = OuterTan.Yaw + 180 (+Y points left, toward track)
        const double YawDeg = OuterTan.Rotation().Yaw + (SideSign > 0 ? 180.0 : 0.0);
        const FQuat BlockRot = FRotator(0.0, YawDeg, 0.0).Quaternion();
        const FVector BlockX = BlockRot.RotateVector(FVector::ForwardVector);
        const FVector BlockFrontY = BlockRot.RotateVector(FVector::RightVector); // Points toward track!
        const FVector OutDir = Mid.Right2D * double(SideSign);                   // Points away from track!

        // Check both track-facing inner corners against local SafeFrontCm at each end of the block
        const FCurveSample EndA = EvalAtArc(MidArcM - HalfLenCm * 0.01);
        const FCurveSample EndB = EvalAtArc(MidArcM + HalfLenCm * 0.01);

        FVector BlockPos = Mid.NominalPos;
        double WorstIntrusionCm = 0.0;
        for (double EndSign : {-1.0, +1.0})
        {
            const FVector Corner = BlockPos + BlockX * (EndSign * HalfLenCm) + BlockFrontY * TecproHalfDepthCm;
            // Match corner to its nearest end sample (note: on Right side BlockX points opposite OuterTan!)
            const double AlongSign = (FVector::DotProduct(BlockX, OuterTan) >= 0.0) ? EndSign : -EndSign;
            const FCurveSample& Ref = (AlongSign < 0.0) ? EndA : EndB;
            const FVector RefOut = Ref.Right2D * double(SideSign);
            const double CornerDistCm = FVector::DotProduct(
                FVector(Corner.X - Ref.RoadCenter.X, Corner.Y - Ref.RoadCenter.Y, 0.0), RefOut);
            const double IntrusionCm = Ref.SafeFrontCm - CornerDistCm;
            if (IntrusionCm > WorstIntrusionCm)
            {
                WorstIntrusionCm = IntrusionCm;
            }
        }
        // Strictly enforce 0.0 cm inward intrusion!
        if (WorstIntrusionCm > 0.0)
        {
            BlockPos += OutDir * (WorstIntrusionCm + 0.5);
        }

        // Re-verify post-clamp residual intrusion for diagnostic telemetry
        for (double EndSign : {-1.0, +1.0})
        {
            const FVector Corner = BlockPos + BlockX * (EndSign * HalfLenCm) + BlockFrontY * TecproHalfDepthCm;
            const double AlongSign = (FVector::DotProduct(BlockX, OuterTan) >= 0.0) ? EndSign : -EndSign;
            const FCurveSample& Ref = (AlongSign < 0.0) ? EndA : EndB;
            const FVector RefOut = Ref.Right2D * double(SideSign);
            const double CornerDistCm = FVector::DotProduct(
                FVector(Corner.X - Ref.RoadCenter.X, Corner.Y - Ref.RoadCenter.Y, 0.0), RefOut);
            const double PostIntrusion = FMath::Max(0.0, Ref.SafeFrontCm - CornerDistCm);
            Details.MaxTecproIntrusionCm = FMath::Max(Details.MaxTecproIntrusionCm, PostIntrusion);
        }

        const FTransform Xf(BlockRot, BlockPos, FVector::OneVector);
        if (bTightCorner)
        {
            if ((SingleColorSeq++ % 2) == 0) Details.TecproSingleRed.Add(Xf);
            else Details.TecproSingleWhite.Add(Xf);
        }
        else
        {
            Details.TecproBarriers.Add(Xf);
        }

        CurArcM += StepM;
    }
}

void PublishWave3TrackDetails(
    AActor& Owner,
    USceneComponent* Parent,
    const FWave3TrackDetails& Details,
    const TCHAR* UnderstoryMatPath,
    const TCHAR* LogContext)
{
    if (!Parent) return;

    auto Pub = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms,
                   bool bShadow, int32 StartCull, int32 EndCull, UMaterialInterface* Slot0Mat = nullptr,
                   ETrackStructureRayTracingRole Role = ETrackStructureRayTracingRole::GroundOrTracksideProp)
    {
        FStaticISMOptions Opts;
        Opts.bCastShadow = bShadow;
        Opts.StartCullCm = StartCull;
        Opts.EndCullCm = EndCull;
        Opts.bRayTracing = false;
        Opts.bAffectDF = false;
        Opts.RayTracingRole = Role;
        Opts.Slot0MatOverride = Slot0Mat;
        Opts.WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
        Opts.LogContext = LogContext;
        PublishStaticNaniteISM(Owner, Parent, AssetPath, Xforms, Opts);
    };

    auto PubOverhead = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms,
                           int32 StartCull, int32 EndCull)
    {
        Pub(AssetPath, Xforms, true, StartCull, EndCull, nullptr,
            ETrackStructureRayTracingRole::OverheadTrackOccluder);
    };

    // 1. FIA Safety & Broadcast Kit (NoCollision, Static VSM cache, Zero WPO)
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TecproBarrier.SM_ArchKit_FIA_TecproBarrier"),
        Details.TecproBarriers, true, 95000, 138000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TecproSingleRed.SM_ArchKit_FIA_TecproSingleRed"),
        Details.TecproSingleRed, true, 95000, 138000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TecproSingleWhite.SM_ArchKit_FIA_TecproSingleWhite"),
        Details.TecproSingleWhite, true, 95000, 138000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_MarshalPost.SM_ArchKit_FIA_MarshalPost"),
        Details.FiaMarshalPosts, true, 100000, 142000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TVCameraTower.SM_ArchKit_FIA_TVCameraTower"),
        Details.TVCameraTowers, true, 115000, 160000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_ApexCamBox.SM_ArchKit_FIA_ApexCamBox"),
        Details.ApexCamBoxes, false, 38000, 62000);
    if (ATourTrack* TrackOwner = Cast<ATourTrack>(&Owner))
    {
        TourTrackLiveSignals::PublishDynamicWindsocks(
            *TrackOwner, Parent, Details.Windsocks, 95000, 135000, LogContext);
    }
    else
    {
        Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_Windsock.SM_ArchKit_FIA_Windsock"),
            Details.Windsocks, true, 95000, 135000);
    }
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitBollard.SM_ArchKit_FIA_PitBollard"),
        Details.PitBollards, false, 45000, 75000);

    if (!Details.CornerSignXforms.IsEmpty())
    {
        FStaticISMOptions SignOpts;
        SignOpts.bCastShadow = false;
        SignOpts.StartCullCm = 80000;
        SignOpts.EndCullCm = 115000;
        SignOpts.WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
        SignOpts.LogContext = LogContext;
        PublishStaticCustomDataNaniteISM(
            Owner, Parent,
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_CornerSign.SM_ArchKit_FIA_CornerSign"),
            Details.CornerSignXforms, Details.CornerSignIndices, SignOpts);
    }

    // 2. Micro-geometry: 3D recessed slotted cast-iron grates, timing-loop tar cuts & continuous gravel lips
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_DrainageGrate.SM_ArchKit_FIA_DrainageGrate"),
        Details.RecessedDrainGrates, false, 30000, 50000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingLoopCut.SM_ArchKit_FIA_TimingLoopCut"),
        Details.TimingLoopCuts, false, 38000, 62000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingJunctionBox.SM_ArchKit_FIA_TimingJunctionBox"),
        Details.TimingJunctionBoxes, false, 45000, 72000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_GravelRetainingLip.SM_ArchKit_FIA_GravelRetainingLip"),
        Details.GravelRetainingLips, false, 52000, 82000);

    if (!Details.ContinuousGravelLips.Indices.IsEmpty())
    {
        auto* LipComp = NewObject<UProceduralMeshComponent>(&Owner, *FString::Printf(TEXT("%s_ContinuousGravelLips"), LogContext));
        LipComp->SetMobility(EComponentMobility::Static);
        LipComp->SetupAttachment(Parent);
        LipComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        LipComp->SetGenerateOverlapEvents(false);
        LipComp->SetCanEverAffectNavigation(false);
        LipComp->SetCastShadow(false);
        LipComp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        LipComp->bVisibleInRayTracing = false;
        LipComp->bAffectDistanceFieldLighting = false;
        LipComp->SetCachedMaxDrawDistance(95000.0f);
        Details.ContinuousGravelLips.Publish(LipComp, false, 0);
        if (auto* ConcreteMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/ArchKit/Materials/MI_Arch_Concrete.MI_Arch_Concrete")))
        {
            LipComp->SetMaterial(0, ConcreteMat);
        }
        LipComp->RegisterComponent();
    }

    // 3. 3D Opaque Nanite Forest Understory (strictly Zero-WPO, bCastShadow=false, zero RT/DF!)
    UMaterialInterface* UnderMat = UnderstoryMatPath
        ? LoadObject<UMaterialInterface>(nullptr, UnderstoryMatPath)
        : nullptr;
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_FernClump.SM_ArchKit_Understory_FernClump"),
        Details.UnderstoryFerns, false, 4200, 7800, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_LowShrub.SM_ArchKit_Understory_LowShrub"),
        Details.UnderstoryShrubs, false, 5200, 8800, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_LeafLitterPad.SM_ArchKit_Understory_LeafLitterPad"),
        Details.UnderstoryLeafLitter, false, 4200, 7400, UnderMat);
    // Track 1.1 Wave 1: Offline-merged 4-5 m composite clusters (55-65% fewer instances -> recovers NaniteVisBuffer!)
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_ClusterA.SM_ArchKit_Understory_ClusterA"),
        Details.UnderstoryClusterA, false, 3600, 6800, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_ClusterB.SM_ArchKit_Understory_ClusterB"),
        Details.UnderstoryClusterB, false, 3800, 7000, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_ClusterC.SM_ArchKit_Understory_ClusterC"),
        Details.UnderstoryClusterC, false, 3600, 6800, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_SlopeSkirt.SM_ArchKit_Understory_SlopeSkirt"),
        Details.UnderstorySlopeSkirt, false, 7500, 12500, UnderMat);

    // 4. Track 1.1 Wave 1: Shared Modular 2-Story Paddock Hospitality & Logistics Units (Static VSM, zero RT/DF)
    // Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Conservative far-sector cull bounds prevent cross-circuit VSM traversal.
    constexpr int32 TrackPaddockUnitStartCullCm = 120000; // 1200 m
    constexpr int32 TrackPaddockUnitEndCullCm   = 145000; // 1450 m
    constexpr int32 TrackHeroLandmarkStartCullCm = 135000; // 1350 m
    constexpr int32 TrackHeroLandmarkEndCullCm   = 160000; // 1600 m
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Paddock_HospitalityA.SM_ArchKit_Paddock_HospitalityA"),
        Details.PaddockHospitalityA, true, TrackPaddockUnitStartCullCm, TrackPaddockUnitEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Paddock_HospitalityB.SM_ArchKit_Paddock_HospitalityB"),
        Details.PaddockHospitalityB, true, TrackPaddockUnitStartCullCm, TrackPaddockUnitEndCullCm);

    // 5. Track 1.1 Wave 1 / Track 1.2: Low-Poly Opaque Skyline Silhouettes (strictly bCastShadow=false, zero RT/DF!)
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_FarTreeWall.SM_ArchKit_Skyline_FarTreeWall"),
        Details.SkylineFarTreeWalls, false,
        Details.SkylineFarTreeWallStartCullCm, Details.SkylineFarTreeWallEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_MieHill.SM_ArchKit_Skyline_MieHill"),
        Details.SkylineMieHills, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_ParkPavilion.SM_ArchKit_Skyline_ParkPavilion"),
        Details.SkylineParkPavilions, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_AirfieldHangar.SM_ArchKit_Skyline_AirfieldHangar"),
        Details.SkylineAirfieldHangars, false, 0, 0);

    // 6. Track 3.0 Wave 2: FIA Dusk Floodlights (0 dynamic lights!), Pedestrian Bridges & Hero Landmarks
    // Item 630 Pillar 2: Track-spanning/cantilevered overhead occluders route through OverheadTrackOccluder (bCastShadow=true, bRayTracing=true).
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_FloodlightMast.SM_ArchKit_FIA_FloodlightMast"),
        Details.FloodlightMasts, true, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    PubOverhead(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PedestrianBridge.SM_ArchKit_FIA_PedestrianBridge"),
        Details.PedestrianBridges, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_BRDCClubhouse.SM_ArchKit_Silverstone_BRDCClubhouse"),
        Details.SilverstoneBRDCClubhouse, true, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_MaggottsStand.SM_ArchKit_Silverstone_MaggottsStand"),
        Details.SilverstoneMaggottsStands, true, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_EauRougeChalet.SM_ArchKit_Spa_EauRougeChalet"),
        Details.SpaEauRougeChalets, true, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_PaddockTower.SM_ArchKit_Spa_PaddockTower"),
        Details.SpaPaddockTowers, true, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    PubOverhead(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_DunlopArch.SM_ArchKit_Suzuka_DunlopArch"),
        Details.SuzukaDunlopArches, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_MotopiaCoaster.SM_ArchKit_Suzuka_MotopiaCoaster"),
        Details.SuzukaMotopiaCoasters, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Suzuka_BambooCluster.SM_ArchKit_Suzuka_BambooCluster"),
        Details.SuzukaBambooGroves, false, 75000, 115000);
    PubOverhead(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_Podium.SM_ArchKit_Monza_Podium"),
        Details.MonzaPodiums, TrackHeroLandmarkStartCullCm, TrackHeroLandmarkEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_ParkWall.SM_ArchKit_Monza_ParkWall"),
        Details.MonzaParkWalls, false, 95000, 135000);

    // 7. Track 3.0 Wave 3: Biome-Correct Horizon Enclosure (strictly bCastShadow=false, zero RT/DF, zero WPO!)
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_BroadleafTreeWall.SM_ArchKit_Skyline_BroadleafTreeWall"),
        Details.SkylineBroadleafTreeWalls, false,
        Details.SkylineFarTreeWallStartCullCm, Details.SkylineFarTreeWallEndCullCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_ArdennesRidge.SM_ArchKit_Skyline_ArdennesRidge"),
        Details.SkylineArdennesRidges, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_BelgianChalet.SM_ArchKit_Skyline_BelgianChalet"),
        Details.SkylineBelgianChalets, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_SuzukaMountain.SM_ArchKit_Skyline_SuzukaMountain"),
        Details.SkylineSuzukaMountains, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_IseBayWater.SM_ArchKit_Skyline_IseBayWater"),
        Details.SkylineIseBayWaters, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_SuzukaCity.SM_ArchKit_Skyline_SuzukaCity"),
        Details.SkylineSuzukaCities, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_TechPark.SM_ArchKit_Skyline_TechPark"),
        Details.SkylineTechParks, false, 0, 0);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_BrianzaRidge.SM_ArchKit_Skyline_BrianzaRidge"),
        Details.SkylineBrianzaRidges, false, 0, 0);
    if (Details.SkylineVistaRingAssetPath && *Details.SkylineVistaRingAssetPath)
    {
        TArray<FTransform> VistaRingXform;
        VistaRingXform.Add(FTransform::Identity);
        Pub(Details.SkylineVistaRingAssetPath, VistaRingXform, false, 0, 0);
    }

    // 8. Track 3.1 / 3.2A: Operational Human Figures (2 static stances + 8-team PerInstanceCustomData liveries),
    //    Overhead Pit Gantry Booms, Pit Equipment, Shelters, Catch Basins & Hero Overlays
    //    (all fixed-function zero-WPO Nanite ISMs, NoCollision, named far-sector cull bounds!)
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_FlagMarshal.SM_ArchKit_FIA_FlagMarshal"),
        Details.FlagMarshals, false, TrackCullBounds::OperationalFigureStartCm, TrackCullBounds::OperationalFigureEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_FlagMarshal_B.SM_ArchKit_FIA_FlagMarshal_B"),
        Details.FlagMarshalsB, false, TrackCullBounds::OperationalFigureStartCm, TrackCullBounds::OperationalFigureEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_Photographer.SM_ArchKit_FIA_Photographer"),
        Details.Photographers, false, TrackCullBounds::OperationalFigureStartCm, TrackCullBounds::OperationalFigureEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_Photographer_B.SM_ArchKit_FIA_Photographer_B"),
        Details.PhotographersB, false, TrackCullBounds::OperationalFigureStartCm, TrackCullBounds::OperationalFigureEndCm);

    auto PubLiveryFigure = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms, const TArray<float>& LiveryIdx)
    {
        if (Xforms.IsEmpty()) return;
        FStaticISMOptions FigOpts;
        FigOpts.bCastShadow = false;
        FigOpts.StartCullCm = TrackCullBounds::OperationalFigureStartCm;
        FigOpts.EndCullCm = TrackCullBounds::OperationalFigureEndCm;
        FigOpts.bRayTracing = false;
        FigOpts.bAffectDF = false;
        FigOpts.WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
        FigOpts.LogContext = LogContext;
        if (LiveryIdx.Num() == Xforms.Num())
        {
            PublishStaticCustomDataNaniteISM(Owner, Parent, AssetPath, Xforms, LiveryIdx, FigOpts);
        }
        else
        {
            TArray<float> FallbackLivery;
            FallbackLivery.SetNumUninitialized(Xforms.Num());
            for (int32 i = 0; i < Xforms.Num(); ++i)
            {
                FallbackLivery[i] = float(i % TrackSceneryMetrics::NumTeamLiveryPalettes);
            }
            PublishStaticCustomDataNaniteISM(Owner, Parent, AssetPath, Xforms, FallbackLivery, FigOpts);
        }
    };
    PubLiveryFigure(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitEngineer.SM_ArchKit_FIA_PitEngineer"),
        Details.PitEngineers, Details.PitEngineerLiveryIndices);
    PubLiveryFigure(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitEngineer_B.SM_ArchKit_FIA_PitEngineer_B"),
        Details.PitEngineersB, Details.PitEngineerBLiveryIndices);
    PubLiveryFigure(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitCrew.SM_ArchKit_FIA_PitCrew"),
        Details.PitCrews, Details.PitCrewLiveryIndices);
    PubLiveryFigure(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitCrew_B.SM_ArchKit_FIA_PitCrew_B"),
        Details.PitCrewsB, Details.PitCrewBLiveryIndices);

    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitGantryBoom.SM_ArchKit_FIA_PitGantryBoom"),
        Details.PitGantryBooms, false, TrackCullBounds::PitGantryBoomStartCm, TrackCullBounds::PitGantryBoomEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TyreTrolley.SM_ArchKit_FIA_TyreTrolley"),
        Details.TyreTrolleys, false, TrackCullBounds::PitMicroPropStartCm, TrackCullBounds::PitMicroPropEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_NitrogenCart.SM_ArchKit_FIA_NitrogenCart"),
        Details.NitrogenCarts, false, TrackCullBounds::PitMicroPropStartCm, TrackCullBounds::PitMicroPropEndCm);
    if (!Details.PitNumberBoardXforms.IsEmpty())
    {
        FStaticISMOptions PitNumOpts;
        PitNumOpts.bCastShadow = false;
        PitNumOpts.StartCullCm = TrackCullBounds::PitNumberBoardStartCm;
        PitNumOpts.EndCullCm = TrackCullBounds::PitNumberBoardEndCm;
        PitNumOpts.WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
        PitNumOpts.LogContext = LogContext;
        PublishStaticCustomDataNaniteISM(
            Owner, Parent,
            TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitNumberBoard.SM_ArchKit_FIA_PitNumberBoard"),
            Details.PitNumberBoardXforms, Details.PitNumberBoardIndices, PitNumOpts);
    }
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitWallShelter.SM_ArchKit_FIA_PitWallShelter"),
        Details.PitWallShelters, true, TrackCullBounds::PitShelterStartCm, TrackCullBounds::PitShelterEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_CatchBasin.SM_ArchKit_FIA_CatchBasin"),
        Details.StormCatchBasins, false, TrackCullBounds::CatchBasinStartCm, TrackCullBounds::CatchBasinEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Spa_ArdennesBracken.SM_ArchKit_Spa_ArdennesBracken"),
        Details.SpaArdennesBracken, false, TrackCullBounds::BiomeMicroPropStartCm, TrackCullBounds::BiomeMicroPropEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_ParkRailing.SM_ArchKit_Monza_ParkRailing"),
        Details.MonzaParkRailings, false, TrackCullBounds::BiomeMicroPropStartCm, TrackCullBounds::BiomeMicroPropEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_EstateArch.SM_ArchKit_Monza_EstateArch"),
        Details.MonzaEstateArches, true, TrackCullBounds::HeroLandmarkStartCm, TrackCullBounds::HeroLandmarkEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_WingOverlay.SM_ArchKit_Silverstone_WingOverlay"),
        Details.SilverstoneWingOverlays, false, TrackCullBounds::HeroLandmarkStartCm, TrackCullBounds::HeroLandmarkEndCm);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_HamiltonGantryOverlay.SM_ArchKit_Silverstone_HamiltonGantryOverlay"),
        Details.SilverstoneGantryOverlays, false, TrackCullBounds::HeroLandmarkStartCm, TrackCullBounds::HeroLandmarkEndCm);

    const int32 TotalUnderstory = Details.UnderstoryFerns.Num() + Details.UnderstoryShrubs.Num()
        + Details.UnderstoryLeafLitter.Num() + Details.UnderstoryClusterA.Num()
        + Details.UnderstoryClusterB.Num() + Details.UnderstoryClusterC.Num()
        + Details.UnderstorySlopeSkirt.Num();
    UE_LOG(LogTemp, Display,
           TEXT("%s Track1.1 details: tecpro(pair=%d singleR=%d singleW=%d maxIntr=%.2fcm) marshalPosts=%d tvTowers=%d apexCams=%d windsocks=%d cornerSigns=%d pitBollards=%d grates3D=%d timingCuts=%d gravelLipTris=%d(legacyISM=%d) understory=%d(cA=%d cB=%d cC=%d skirt=%d) paddockHosp=%d skyline=%d"),
           LogContext,
           Details.TecproBarriers.Num(), Details.TecproSingleRed.Num(), Details.TecproSingleWhite.Num(),
           Details.MaxTecproIntrusionCm,
           Details.FiaMarshalPosts.Num(), Details.TVCameraTowers.Num(),
           Details.ApexCamBoxes.Num(), Details.Windsocks.Num(), Details.CornerSignXforms.Num(),
           Details.PitBollards.Num(), Details.RecessedDrainGrates.Num(), Details.TimingLoopCuts.Num(),
           Details.ContinuousGravelLips.Indices.Num() / 3, Details.GravelRetainingLips.Num(),
           TotalUnderstory, Details.UnderstoryClusterA.Num(), Details.UnderstoryClusterB.Num(),
           Details.UnderstoryClusterC.Num(), Details.UnderstorySlopeSkirt.Num(),
           Details.PaddockHospitalityA.Num() + Details.PaddockHospitalityB.Num(),
           Details.SkylineFarTreeWalls.Num() + Details.SkylineMieHills.Num()
               + Details.SkylineParkPavilions.Num() + Details.SkylineAirfieldHangars.Num());
}

void AppendSurveyTimingLoop(
    FWave3TrackDetails& Details,
    const FTourCircuitSurvey& Survey,
    double StationM,
    int32 JunctionSide,
    TFunctionRef<FVector(int32 Row, double LatCm, double ZOffCm)> EvalRoad)
{
    const double LenM = Survey.LengthCm * 0.01;
    double M = FMath::Fmod(StationM, LenM);
    if (M < 0.0) M += LenM;
    const int32 Row = Survey.SampleIndex(M * 100.0);
    const int32 RowNext = Survey.WrapIndex(Row + 1);
    const double HalfW = Survey.Width(Row);

    // Tile 2.0 m lateral modules across carriageway [-HalfW+30 .. +HalfW-30] conforming to camber & grade
    constexpr double SegW = 200.0;
    const int32 Count = FMath::Max(1, FMath::FloorToInt((HalfW * 2.0 - 40.0) / SegW));
    const double TotalSpan = double(Count) * SegW;
    const double StartLat = -0.5 * TotalSpan + 0.5 * SegW;

    for (int32 i = 0; i < Count; ++i)
    {
        const double Lat = StartLat + double(i) * SegW;
        const FVector C = EvalRoad(Row, Lat, 0.34);
        const FVector FwdPt = EvalRoad(RowNext, Lat, 0.34);
        const FVector LeftPt = EvalRoad(Row, Lat - 90.0, 0.34);
        const FVector RightPt = EvalRoad(Row, Lat + 90.0, 0.34);
        const FVector XAxis = (FwdPt - C).GetSafeNormal();
        const FVector YAxis = (RightPt - LeftPt).GetSafeNormal();
        const FVector ZAxis = (XAxis ^ YAxis).GetSafeNormal();
        const FMatrix Frame = FRotationMatrix::MakeFromXZ(XAxis, ZAxis.Z >= 0.0 ? ZAxis : -ZAxis);
        Details.TimingLoopCuts.Emplace(Frame.ToQuat(), C, FVector::OneVector);
    }

    // Verge-side FIA Timing Decoder Junction Box behind outer barrier/verge edge
    const int32 SideSign = (JunctionSide >= 0) ? +1 : -1;
    const int32 SideIdx = (SideSign > 0) ? 1 : 0;
    const double BoxLat = double(SideSign) * (Survey.Wall(Row, SideIdx) + 88.0);
    const FVector BoxPos = EvalRoad(Row, BoxLat, -6.0);
    const double Yaw = Survey.Along2D(Row).Rotation().Yaw + (SideSign > 0 ? 180.0 : 0.0);
    Details.TimingJunctionBoxes.Emplace(FRotator(0.0, Yaw, 0.0), BoxPos, FVector::OneVector);
}

namespace TourHorizonLayout
{

double ComputeMinTrackDistance2DCm(const FTourCircuitSurvey& Survey, const FVector2D& PtCm)
{
    const int32 N = Survey.Line.Num();
    if (N <= 0)
    {
        return 0.0;
    }
    double BestD2 = TNumericLimits<double>::Max();
    // Stride 2 (~4 m along survey) keeps worst-case chord error < 10 cm while evaluating in < 5 us.
    const int32 Step = (N > 256) ? 2 : 1;
    for (int32 I = 0; I < N; I += Step)
    {
        const FVector& P = Survey.Line[I];
        const double Dx = PtCm.X - P.X;
        const double Dy = PtCm.Y - P.Y;
        const double D2 = Dx * Dx + Dy * Dy;
        if (D2 < BestD2)
        {
            BestD2 = D2;
        }
    }
    return FMath::Sqrt(BestD2);
}

FVector2D ResolveClearedHorizonPointCm(
    const FTourCircuitSurvey& Survey,
    const FVector2D& OriginCm,
    double AzimuthRad,
    double MinFrontClearanceCm,
    double AssetHalfDepthCm)
{
    const FVector2D Dir(FMath::Cos(AzimuthRad), FMath::Sin(AzimuthRad));
    const double TargetCenterClearCm = FMath::Max(0.0, MinFrontClearanceCm) + FMath::Max(0.0, AssetHalfDepthCm);
    const double MaxTrackRadiusCm = Survey.BoundsCm.GetExtent().Size2D();
    double Lo = 0.0;
    double Hi = MaxTrackRadiusCm + TargetCenterClearCm + 120000.0;

    // Expand upper bracket if necessary so Hi always strictly satisfies clearance
    while (ComputeMinTrackDistance2DCm(Survey, OriginCm + Dir * Hi) < TargetCenterClearCm && Hi < 440000.0)
    {
        Hi += 40000.0;
    }

    // 22 binary-search iterations resolve exact clearance boundary to < 0.1 m along the ray
    for (int32 Iter = 0; Iter < 22; ++Iter)
    {
        const double Mid = 0.5 * (Lo + Hi);
        if (ComputeMinTrackDistance2DCm(Survey, OriginCm + Dir * Mid) >= TargetCenterClearCm)
        {
            Hi = Mid;
        }
        else
        {
            Lo = Mid;
        }
    }
    return OriginCm + Dir * Hi;
}

} // namespace TourHorizonLayout

// ============================================================================
// General Footprint-Aware Circuit Corridor Clearance & 4-Circuit Foliage Audit
// ============================================================================
namespace
{
double PointToAabbDistSq2D(const FVector2D& P, double Hx, double Hy)
{
    const double Dx = FMath::Max(0.0, FMath::Abs(P.X) - Hx);
    const double Dy = FMath::Max(0.0, FMath::Abs(P.Y) - Hy);
    return Dx * Dx + Dy * Dy;
}

double PointToSegDistSq2D(const FVector2D& P, const FVector2D& A, const FVector2D& B)
{
    const FVector2D D = B - A;
    const double LenSq = D.SizeSquared();
    if (LenSq <= 1e-12)
    {
        return (P - A).SizeSquared();
    }
    const double T = FMath::Clamp(FVector2D::DotProduct(P - A, D) / LenSq, 0.0, 1.0);
    return (P - (A + D * T)).SizeSquared();
}

double SegmentToAabbDistSq2D(
    const FVector2D& A,
    const FVector2D& B,
    double Hx,
    double Hy,
    bool& bOutIntersects,
    double& OutT0,
    double& OutT1)
{
    const FVector2D D = B - A;
    double TMin = 0.0;
    double TMax = 1.0;

    auto ClipAxis = [&](double Orig, double Dir, double HalfExt) -> bool
    {
        if (FMath::Abs(Dir) <= 1e-12)
        {
            return (Orig >= -HalfExt && Orig <= HalfExt);
        }
        double T0 = (-HalfExt - Orig) / Dir;
        double T1 = ( HalfExt - Orig) / Dir;
        if (T0 > T1)
        {
            Swap(T0, T1);
        }
        TMin = FMath::Max(TMin, T0);
        TMax = FMath::Min(TMax, T1);
        return TMin <= TMax;
    };

    if (ClipAxis(A.X, D.X, Hx) && ClipAxis(A.Y, D.Y, Hy))
    {
        bOutIntersects = true;
        OutT0 = TMin;
        OutT1 = TMax;
        return 0.0;
    }

    bOutIntersects = false;
    OutT0 = 0.0;
    OutT1 = 0.0;

    double BestD2 = FMath::Min(PointToAabbDistSq2D(A, Hx, Hy), PointToAabbDistSq2D(B, Hx, Hy));
    BestD2 = FMath::Min(BestD2, PointToSegDistSq2D(FVector2D(-Hx, -Hy), A, B));
    BestD2 = FMath::Min(BestD2, PointToSegDistSq2D(FVector2D( Hx, -Hy), A, B));
    BestD2 = FMath::Min(BestD2, PointToSegDistSq2D(FVector2D( Hx,  Hy), A, B));
    BestD2 = FMath::Min(BestD2, PointToSegDistSq2D(FVector2D(-Hx,  Hy), A, B));
    return BestD2;
}

bool PointInTriangle2D(const FVector2D& P, const FVector2D& A, const FVector2D& B, const FVector2D& C)
{
    auto Cross2D = [](const FVector2D& U, const FVector2D& V) -> double
    {
        return U.X * V.Y - U.Y * V.X;
    };
    const double Area2 = Cross2D(B - A, C - A);
    if (FMath::Abs(Area2) <= 1e-3)
    {
        return false;
    }
    const double C0 = Cross2D(B - A, P - A);
    const double C1 = Cross2D(C - B, P - B);
    const double C2 = Cross2D(A - C, P - C);
    const bool bHasNeg = (C0 < 0.0) || (C1 < 0.0) || (C2 < 0.0);
    const bool bHasPos = (C0 > 0.0) || (C1 > 0.0) || (C2 > 0.0);
    return !(bHasNeg && bHasPos);
}

void EvaluateCorridorQuadClearanceCm(
    int32 RowI,
    const FVector2D& PtI,
    const FVector2D& PtJ,
    const FVector2D& RightI,
    const FVector2D& RightJ,
    double WallLI,
    double WallRI,
    double WallLJ,
    double WallRJ,
    const FVector2D& AI,
    const FVector2D& BI,
    const FVector2D& AJ,
    const FVector2D& BJ,
    const FVector2D& CenterCm,
    const FVector2D& AxisU,
    const FVector2D& AxisV,
    double Hx,
    double Hy,
    const FVector2D (&WorldCorners)[4],
    double& InOutBestClearanceCm,
    int32& InOutBestRow)
{
    auto ToLocal = [&](const FVector2D& Pt) -> FVector2D
    {
        const FVector2D Rel = Pt - CenterCm;
        return FVector2D(FVector2D::DotProduct(Rel, AxisU), FVector2D::DotProduct(Rel, AxisV));
    };

    const FVector2D aI = ToLocal(AI);
    const FVector2D bI = ToLocal(BI);
    const FVector2D aJ = ToLocal(AJ);
    const FVector2D bJ = ToLocal(BJ);

    bool bCrossHit = false, bLeftHit = false, bRightHit = false;
    double CrossT0 = 0.0, CrossT1 = 0.0;
    double LeftT0 = 0.0, LeftT1 = 0.0;
    double RightT0 = 0.0, RightT1 = 0.0;

    const double CrossD2 = SegmentToAabbDistSq2D(aI, bI, Hx, Hy, bCrossHit, CrossT0, CrossT1);
    const double LeftD2  = SegmentToAabbDistSq2D(aI, aJ, Hx, Hy, bLeftHit,  LeftT0,  LeftT1);
    const double RightD2 = SegmentToAabbDistSq2D(bI, bJ, Hx, Hy, bRightHit, RightT0, RightT1);

    if (bCrossHit)
    {
        const double TDeep = FMath::Clamp(0.5, CrossT0, CrossT1);
        const double Depth = -FMath::Min(TDeep, 1.0 - TDeep) * (WallLI + WallRI);
        if (Depth < InOutBestClearanceCm)
        {
            InOutBestClearanceCm = Depth;
            InOutBestRow = RowI;
        }
    }
    if (bLeftHit && bRightHit)
    {
        const double MidDepth = -0.5 * FMath::Min(WallLI + WallRI, WallLJ + WallRJ);
        if (MidDepth < InOutBestClearanceCm)
        {
            InOutBestClearanceCm = MidDepth;
            InOutBestRow = RowI;
        }
    }
    else if (bLeftHit || bRightHit)
    {
        if (0.0 < InOutBestClearanceCm)
        {
            InOutBestClearanceCm = 0.0;
            InOutBestRow = RowI;
        }
    }

    // Check whether OBB center or any of its 4 corners lies inside the corridor quad (AI, BI, BJ, AJ).
    const FVector2D Seg = PtJ - PtI;
    const double SegLenSq = Seg.SizeSquared();
    auto TestPointInsideQuad = [&](const FVector2D& Q)
    {
        if (PointInTriangle2D(Q, AI, BI, BJ) || PointInTriangle2D(Q, AI, BJ, AJ))
        {
            const double Alpha = (SegLenSq > 1e-6)
                ? FMath::Clamp(FVector2D::DotProduct(Q - PtI, Seg) / SegLenSq, 0.0, 1.0)
                : 0.0;
            const FVector2D PMid = FMath::Lerp(PtI, PtJ, Alpha);
            FVector2D RMid = FMath::Lerp(RightI, RightJ, Alpha);
            const double RLen = RMid.Size();
            RMid = (RLen > 1e-6) ? (RMid / RLen) : RightI;
            const double Lat = FVector2D::DotProduct(Q - PMid, RMid);
            const double WL = FMath::Lerp(WallLI, WallLJ, Alpha);
            const double WR = FMath::Lerp(WallRI, WallRJ, Alpha);
            const double Depth = FMath::Min(0.0, (Lat >= 0.0) ? (Lat - WR) : ((-Lat) - WL));
            if (Depth < InOutBestClearanceCm)
            {
                InOutBestClearanceCm = Depth;
                InOutBestRow = RowI;
            }
        }
    };
    TestPointInsideQuad(CenterCm);
    for (int32 K = 0; K < 4; ++K)
    {
        TestPointInsideQuad(WorldCorners[K]);
    }

    if (InOutBestClearanceCm > 0.0)
    {
        const double MinEdgeD2 = FMath::Min3(CrossD2, LeftD2, RightD2);
        const double EdgeDist = FMath::Sqrt(MinEdgeD2);
        if (EdgeDist < InOutBestClearanceCm)
        {
            InOutBestClearanceCm = EdgeDist;
            InOutBestRow = RowI;
        }
    }
}

struct FCircuitCorridorAuditIndex
{
    static constexpr int32 ChunkSize = 32;

    int32 N = 0;
    TArray<FVector2D> Line2D;
    TArray<FVector2D> Right2D;
    TArray<double> WallL;
    TArray<double> WallR;
    TArray<FVector2D> LeftPt;
    TArray<FVector2D> RightPt;
    TArray<FBox2D> ChunkBounds;

    void Build(const FTourCircuitSurvey& Survey, double BarrierWallThickCm)
    {
        N = Survey.NumSamples();
        if (N < 3) return;
        Line2D.SetNumUninitialized(N);
        Right2D.SetNumUninitialized(N);
        WallL.SetNumUninitialized(N);
        WallR.SetNumUninitialized(N);
        LeftPt.SetNumUninitialized(N);
        RightPt.SetNumUninitialized(N);

        for (int32 I = 0; I < N; ++I)
        {
            const FVector& P = Survey.Line[I];
            const FVector Fwd = Survey.Along2D(I);
            const FVector2D R(-Fwd.Y, Fwd.X);
            const double WL = Survey.Wall(I, 0) + BarrierWallThickCm;
            const double WR = Survey.Wall(I, 1) + BarrierWallThickCm;
            Line2D[I] = FVector2D(P.X, P.Y);
            Right2D[I] = R;
            WallL[I] = WL;
            WallR[I] = WR;
            LeftPt[I] = Line2D[I] - R * WL;
            RightPt[I] = Line2D[I] + R * WR;
        }

        const int32 NumChunks = (N + ChunkSize - 1) / ChunkSize;
        ChunkBounds.SetNum(NumChunks);
        for (int32 C = 0; C < NumChunks; ++C)
        {
            FBox2D Box(ForceInit);
            const int32 Start = C * ChunkSize;
            const int32 End = FMath::Min(N, Start + ChunkSize);
            for (int32 I = Start; I < End; ++I)
            {
                const int32 J = (I + 1) % N;
                Box += LeftPt[I];
                Box += RightPt[I];
                Box += LeftPt[J];
                Box += RightPt[J];
            }
            ChunkBounds[C] = Box;
        }
    }

    double QueryClearanceCm(
        const FVector2D& CenterCm,
        const FVector2D& AxisU,
        const FVector2D& AxisV,
        double Hx,
        double Hy,
        int32* OutNearestRow) const
    {
        if (N < 3)
        {
            if (OutNearestRow) *OutNearestRow = INDEX_NONE;
            return TNumericLimits<double>::Max();
        }

        const FVector2D WorldCorners[4] = {
            CenterCm + AxisU * Hx + AxisV * Hy,
            CenterCm - AxisU * Hx + AxisV * Hy,
            CenterCm - AxisU * Hx - AxisV * Hy,
            CenterCm + AxisU * Hx - AxisV * Hy,
        };

        FBox2D ObbBox(ForceInit);
        for (int32 K = 0; K < 4; ++K)
        {
            ObbBox += WorldCorners[K];
        }

        double BestClearanceCm = TNumericLimits<double>::Max();
        int32 BestRow = INDEX_NONE;

        auto BoxToBoxMinDistCm = [](const FBox2D& A, const FBox2D& B) -> double
        {
            const double Dx = FMath::Max(0.0, FMath::Max(A.Min.X - B.Max.X, B.Min.X - A.Max.X));
            const double Dy = FMath::Max(0.0, FMath::Max(A.Min.Y - B.Max.Y, B.Min.Y - A.Max.Y));
            return FMath::Sqrt(Dx * Dx + Dy * Dy);
        };

        const int32 NumChunks = ChunkBounds.Num();
        for (int32 C = 0; C < NumChunks; ++C)
        {
            const double ChunkDist = BoxToBoxMinDistCm(ObbBox, ChunkBounds[C]);
            if (BestClearanceCm >= 0.0 && ChunkDist > BestClearanceCm)
            {
                continue;
            }
            if (BestClearanceCm < 0.0 && ChunkDist > 0.0)
            {
                // Already found an intrusion; only chunks overlapping ObbBox can deepen it.
                continue;
            }

            const int32 Start = C * ChunkSize;
            const int32 End = FMath::Min(N, Start + ChunkSize);
            for (int32 I = Start; I < End; ++I)
            {
                const int32 J = (I + 1) % N;
                EvaluateCorridorQuadClearanceCm(
                    I,
                    Line2D[I], Line2D[J],
                    Right2D[I], Right2D[J],
                    WallL[I], WallR[I], WallL[J], WallR[J],
                    LeftPt[I], RightPt[I], LeftPt[J], RightPt[J],
                    CenterCm, AxisU, AxisV, Hx, Hy, WorldCorners,
                    BestClearanceCm, BestRow);
            }
        }

        if (OutNearestRow)
        {
            *OutNearestRow = BestRow;
        }
        return BestClearanceCm;
    }
};
} // namespace

FBox ComputeExactStaticMeshLocalBounds(const UStaticMesh* Asset)
{
    if (!Asset)
    {
        return FBox(FVector(-150.0, -150.0, 0.0), FVector(150.0, 150.0, 300.0));
    }
    if (const FStaticMeshRenderData* RenderData = Asset->GetRenderData())
    {
        if (!RenderData->LODResources.IsEmpty())
        {
            const FPositionVertexBuffer& PosVB = RenderData->LODResources[0].VertexBuffers.PositionVertexBuffer;
            const uint32 NumVerts = PosVB.GetNumVertices();
            if (NumVerts > 0)
            {
                FBox TightBounds(ForceInit);
                for (uint32 V = 0; V < NumVerts; ++V)
                {
                    TightBounds += FVector(PosVB.VertexPosition(V));
                }
                if (TightBounds.IsValid)
                {
                    return TightBounds;
                }
            }
        }
    }
    return Asset->GetBoundingBox();
}

double ComputeFootprintCorridorClearanceCm(
    const FTourCircuitSurvey& Survey,
    const FVector2D& CenterCm,
    double YawDeg,
    double HalfLenCm,
    double HalfDepthCm,
    double BarrierWallThickCm,
    int32* OutNearestRow)
{
    const int32 N = Survey.NumSamples();
    if (N < 3)
    {
        if (OutNearestRow) *OutNearestRow = INDEX_NONE;
        return TNumericLimits<double>::Max();
    }

    const double Hx = FMath::Max(0.0, HalfLenCm);
    const double Hy = FMath::Max(0.0, HalfDepthCm);
    const double ObbRadius = FMath::Sqrt(Hx * Hx + Hy * Hy);
    const double YawRad = FMath::DegreesToRadians(YawDeg);
    const FVector2D AxisU(FMath::Cos(YawRad), FMath::Sin(YawRad));
    const FVector2D AxisV(-AxisU.Y, AxisU.X);
    const FVector2D WorldCorners[4] = {
        CenterCm + AxisU * Hx + AxisV * Hy,
        CenterCm - AxisU * Hx + AxisV * Hy,
        CenterCm - AxisU * Hx - AxisV * Hy,
        CenterCm + AxisU * Hx - AxisV * Hy,
    };

    const double SpacingMargin = FMath::Max(Survey.SpacingCm * 1.5, 400.0);
    double BestClearanceCm = TNumericLimits<double>::Max();
    int32 BestRow = INDEX_NONE;

    for (int32 I = 0; I < N; ++I)
    {
        const int32 J = (I + 1) % N;
        const FVector2D PtI(Survey.Line[I].X, Survey.Line[I].Y);
        const double MaxWall = FMath::Max(
            FMath::Max(Survey.Wall(I, 0), Survey.Wall(I, 1)),
            FMath::Max(Survey.Wall(J, 0), Survey.Wall(J, 1))) + BarrierWallThickCm;

        if (BestClearanceCm < 1.0e8)
        {
            const double SearchLimit = MaxWall + SpacingMargin + ObbRadius + FMath::Max(0.0, BestClearanceCm);
            const double Dx = PtI.X - CenterCm.X;
            const double Dy = PtI.Y - CenterCm.Y;
            if (Dx * Dx + Dy * Dy > SearchLimit * SearchLimit)
            {
                continue;
            }
        }

        const FVector2D PtJ(Survey.Line[J].X, Survey.Line[J].Y);
        const FVector FwdI = Survey.Along2D(I);
        const FVector FwdJ = Survey.Along2D(J);
        const FVector2D RightI(-FwdI.Y, FwdI.X);
        const FVector2D RightJ(-FwdJ.Y, FwdJ.X);

        const double WallLI = Survey.Wall(I, 0) + BarrierWallThickCm;
        const double WallRI = Survey.Wall(I, 1) + BarrierWallThickCm;
        const double WallLJ = Survey.Wall(J, 0) + BarrierWallThickCm;
        const double WallRJ = Survey.Wall(J, 1) + BarrierWallThickCm;

        const FVector2D AI = PtI - RightI * WallLI;
        const FVector2D BI = PtI + RightI * WallRI;
        const FVector2D AJ = PtJ - RightJ * WallLJ;
        const FVector2D BJ = PtJ + RightJ * WallRJ;

        EvaluateCorridorQuadClearanceCm(
            I, PtI, PtJ, RightI, RightJ,
            WallLI, WallRI, WallLJ, WallRJ,
            AI, BI, AJ, BJ,
            CenterCm, AxisU, AxisV, Hx, Hy, WorldCorners,
            BestClearanceCm, BestRow);
    }

    if (OutNearestRow)
    {
        *OutNearestRow = BestRow;
    }
    return BestClearanceCm;
}

bool IsFootprintClearOfCircuitCorridor(
    const FTourCircuitSurvey& Survey,
    const FVector2D& CenterCm,
    double YawDeg,
    double HalfLenCm,
    double HalfDepthCm,
    double MinClearOutsideWallCm,
    const FCircuitGroundMask* OptionalMask)
{
    const double ClearReqCm = FMath::Max(0.0, MinClearOutsideWallCm);
    const double ClearanceCm = ComputeFootprintCorridorClearanceCm(
        Survey, CenterCm, YawDeg, HalfLenCm, HalfDepthCm,
        TrackSceneryMetrics::BarrierWallThicknessCm, nullptr);
    if (ClearanceCm < ClearReqCm)
    {
        return false;
    }

    if (OptionalMask && OptionalMask->bBuilt)
    {
        const double Hx = FMath::Max(0.0, HalfLenCm);
        const double Hy = FMath::Max(0.0, HalfDepthCm);
        const double YawRad = FMath::DegreesToRadians(YawDeg);
        const FVector2D AxisU(FMath::Cos(YawRad), FMath::Sin(YawRad));
        const FVector2D AxisV(-AxisU.Y, AxisU.X);

        constexpr double SamplePitchCm = 400.0;
        const int32 Nx = (Hx > 1.0) ? FMath::Max(2, FMath::CeilToInt((2.0 * Hx) / SamplePitchCm) + 1) : 1;
        const int32 Ny = (Hy > 1.0) ? FMath::Max(2, FMath::CeilToInt((2.0 * Hy) / SamplePitchCm) + 1) : 1;
        // Guard against FCircuitGroundMask's 60 m Chamfer saturation cap (55 m conservative ceiling).
        const double MaskBarrierReqM = FMath::Min(ClearReqCm * 0.01, 55.0);

        for (int32 Iy = 0; Iy < Ny; ++Iy)
        {
            const double Ly = (Ny == 1) ? 0.0 : FMath::Lerp(-Hy, Hy, double(Iy) / double(Ny - 1));
            for (int32 Ix = 0; Ix < Nx; ++Ix)
            {
                const double Lx = (Nx == 1) ? 0.0 : FMath::Lerp(-Hx, Hx, double(Ix) / double(Nx - 1));
                const FVector2D Pt = CenterCm + AxisU * Lx + AxisV * Ly;
                if (Pt.X < OptionalMask->MinX || Pt.X > OptionalMask->MaxX ||
                    Pt.Y < OptionalMask->MinY || Pt.Y > OptionalMask->MaxY)
                {
                    continue;
                }
                if (OptionalMask->SampleFlags(Pt.X, Pt.Y) != 0u)
                {
                    return false;
                }
                if (MaskBarrierReqM > 0.0 && double(OptionalMask->BarrierDistM(Pt.X, Pt.Y)) < MaskBarrierReqM)
                {
                    return false;
                }
            }
        }
    }

    return true;
}

bool IsFoliageOrSkylineWallMeshName(const FString& MeshName)
{
    if (MeshName.IsEmpty())
    {
        return false;
    }
    // Exclude 360-deg hollow horizon amphitheater rings (world-centered) and RT-only canopy reflection proxies.
    if (MeshName.Contains(TEXT("VistaRing"), ESearchCase::IgnoreCase) ||
        MeshName.Contains(TEXT("ReflProxy"), ESearchCase::IgnoreCase))
    {
        return false;
    }
    if (MeshName.StartsWith(TEXT("SM_Hybrid")) ||
        MeshName.StartsWith(TEXT("SM_Botanical")) ||
        MeshName.StartsWith(TEXT("SM_FarCrown_")) ||
        MeshName == TEXT("SM_SpaArdennesSpruce") ||
        MeshName == TEXT("SM_SpaArdennesPine") ||
        MeshName == TEXT("SM_ArchKit_Suzuka_BambooCluster") ||
        MeshName == TEXT("SM_ArchKit_Skyline_FarTreeWall") ||
        MeshName == TEXT("SM_ArchKit_Skyline_BroadleafTreeWall") ||
        MeshName == TEXT("SM_HedgerowStrip"))
    {
        return true;
    }
    return false;
}

FFoliageClearanceAuditResult AuditTrackFoliageClearance(
    const ATourTrack& Track,
    const FTourCircuitSurvey& Survey,
    double MinRequiredClearCm)
{
    FFoliageClearanceAuditResult Result;
    FCircuitCorridorAuditIndex Corridor;
    // Audit against exact Survey.Wall (0 cm barrier-thickness pad) so any intrusion onto carriageway,
    // runoff, or inside the barrier line immediately registers as < 0 cm.
    Corridor.Build(Survey, 0.0);
    if (Corridor.N < 3)
    {
        return Result;
    }

    TArray<UInstancedStaticMeshComponent*> ISMs;
    Track.GetComponents(ISMs);

    for (const UInstancedStaticMeshComponent* ISM : ISMs)
    {
        if (!ISM || !ISM->GetStaticMesh() || !ISM->bRenderInMainPass)
        {
            continue;
        }
        const UStaticMesh* Mesh = ISM->GetStaticMesh();
        const FString MeshName = Mesh->GetName();
        if (!IsFoliageOrSkylineWallMeshName(MeshName))
        {
            continue;
        }

        const int32 Count = ISM->GetInstanceCount();
        if (Count <= 0)
        {
            continue;
        }

        ++Result.ComponentsChecked;
        const FBox LocalBox = ComputeExactStaticMeshLocalBounds(Mesh);
        const FVector LocalCenterXY(
            0.5 * (LocalBox.Min.X + LocalBox.Max.X),
            0.5 * (LocalBox.Min.Y + LocalBox.Max.Y),
            0.0);
        const double LocalHalfX = 0.5 * (LocalBox.Max.X - LocalBox.Min.X);
        const double LocalHalfY = 0.5 * (LocalBox.Max.Y - LocalBox.Min.Y);

        for (int32 K = 0; K < Count; ++K)
        {
            FTransform Tx;
            if (!ISM->GetInstanceTransform(K, Tx, true))
            {
                continue;
            }
            ++Result.InstancesChecked;

            const FVector WorldCenter3D = Tx.TransformPosition(LocalCenterXY);
            const FVector2D WorldCenter2D(WorldCenter3D.X, WorldCenter3D.Y);
            const FVector AxisX3 = Tx.TransformVector(FVector::ForwardVector);
            const FVector AxisY3 = Tx.TransformVector(FVector::RightVector);
            const FVector2D AxisX2(AxisX3.X, AxisX3.Y);
            const FVector2D AxisY2(AxisY3.X, AxisY3.Y);
            const double ScaleX = AxisX2.Size();
            const double ScaleY = AxisY2.Size();
            const FVector2D UnitU = (ScaleX > 1e-6) ? (AxisX2 / ScaleX) : FVector2D(1.0, 0.0);
            const FVector2D UnitV(-UnitU.Y, UnitU.X);
            const double Hx = ScaleX * LocalHalfX;
            const double Hy = ScaleY * LocalHalfY;

            int32 NearestRow = INDEX_NONE;
            const double ClearanceCm = Corridor.QueryClearanceCm(WorldCenter2D, UnitU, UnitV, Hx, Hy, &NearestRow);
            if (ClearanceCm < Result.WorstClearanceCm)
            {
                Result.WorstClearanceCm = ClearanceCm;
                Result.WorstMeshName = MeshName;
            }
            if (ClearanceCm < MinRequiredClearCm)
            {
                ++Result.ViolationCount;
                if (Result.FirstViolation.InstanceIndex == INDEX_NONE)
                {
                    Result.FirstViolation.MeshName = MeshName;
                    Result.FirstViolation.InstanceIndex = K;
                    Result.FirstViolation.WorldCenterCm = WorldCenter3D;
                    Result.FirstViolation.MinClearanceCm = ClearanceCm;
                    Result.FirstViolation.NearestRow = NearestRow;
                    Result.FirstViolation.NearestStationM =
                        (NearestRow >= 0 && NearestRow < Survey.StationsCm.Num())
                        ? (Survey.StationsCm[NearestRow] * 0.01)
                        : 0.0;
                }
            }
        }
    }

    return Result;
}

} // namespace TourCircuit
