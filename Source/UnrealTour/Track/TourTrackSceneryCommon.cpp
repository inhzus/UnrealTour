#include "TourTrackSceneryCommon.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"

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
    ISM->SetCastShadow(Options.bCastShadow);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = Options.bRayTracing;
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
    if (Options.LeafMatOverride)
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
                ISM->SetMaterial(SlotIdx, Options.LeafMatOverride);
                bApplied = true;
            }
        }
        if (!bApplied && Slots.Num() > 1)
        {
            ISM->SetMaterial(1, Options.LeafMatOverride);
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

} // namespace TourCircuit
