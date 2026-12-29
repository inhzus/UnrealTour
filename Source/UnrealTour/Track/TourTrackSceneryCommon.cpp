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
    ISM->SetCastShadow(Options.bCastShadow);
    ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    ISM->bVisibleInRayTracing = Options.bRayTracing;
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

void PublishWave3TrackDetails(
    AActor& Owner,
    USceneComponent* Parent,
    const FWave3TrackDetails& Details,
    const TCHAR* UnderstoryMatPath,
    const TCHAR* LogContext)
{
    if (!Parent) return;

    auto Pub = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms,
                   bool bShadow, int32 StartCull, int32 EndCull, UMaterialInterface* Slot0Mat = nullptr)
    {
        FStaticISMOptions Opts;
        Opts.bCastShadow = bShadow;
        Opts.StartCullCm = StartCull;
        Opts.EndCullCm = EndCull;
        Opts.bRayTracing = false;
        Opts.bAffectDF = false;
        Opts.Slot0MatOverride = Slot0Mat;
        Opts.WpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;
        Opts.LogContext = LogContext;
        PublishStaticNaniteISM(Owner, Parent, AssetPath, Xforms, Opts);
    };

    // 1. FIA Safety & Broadcast Kit (NoCollision, Static VSM cache, Zero WPO)
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TecproBarrier.SM_ArchKit_FIA_TecproBarrier"),
        Details.TecproBarriers, true, 95000, 138000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_MarshalPost.SM_ArchKit_FIA_MarshalPost"),
        Details.FiaMarshalPosts, true, 100000, 142000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TVCameraTower.SM_ArchKit_FIA_TVCameraTower"),
        Details.TVCameraTowers, true, 115000, 160000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_ApexCamBox.SM_ArchKit_FIA_ApexCamBox"),
        Details.ApexCamBoxes, false, 38000, 62000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_Windsock.SM_ArchKit_FIA_Windsock"),
        Details.Windsocks, true, 95000, 135000);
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

    // 2. Micro-geometry: 3D recessed slotted cast-iron grates, timing-loop tar cuts & gravel retaining lips
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_DrainageGrate.SM_ArchKit_FIA_DrainageGrate"),
        Details.RecessedDrainGrates, false, 30000, 50000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingLoopCut.SM_ArchKit_FIA_TimingLoopCut"),
        Details.TimingLoopCuts, false, 38000, 62000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingJunctionBox.SM_ArchKit_FIA_TimingJunctionBox"),
        Details.TimingJunctionBoxes, false, 45000, 72000);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_GravelRetainingLip.SM_ArchKit_FIA_GravelRetainingLip"),
        Details.GravelRetainingLips, false, 52000, 82000);

    // 3. 3D Opaque Nanite Forest Understory (strictly Zero-WPO, bCastShadow=false, 45-95 m smooth cull!)
    UMaterialInterface* UnderMat = UnderstoryMatPath
        ? LoadObject<UMaterialInterface>(nullptr, UnderstoryMatPath)
        : nullptr;
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_FernClump.SM_ArchKit_Understory_FernClump"),
        Details.UnderstoryFerns, false, 4500, 8200, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_LowShrub.SM_ArchKit_Understory_LowShrub"),
        Details.UnderstoryShrubs, false, 5500, 9500, UnderMat);
    Pub(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Understory_LeafLitterPad.SM_ArchKit_Understory_LeafLitterPad"),
        Details.UnderstoryLeafLitter, false, 4500, 7800, UnderMat);

    UE_LOG(LogTemp, Display,
           TEXT("%s Wave 3 details: tecpro=%d marshalPosts=%d tvTowers=%d apexCams=%d windsocks=%d cornerSigns=%d pitBollards=%d grates3D=%d timingCuts=%d gravelLips=%d understory(fern=%d shrub=%d litter=%d)"),
           LogContext,
           Details.TecproBarriers.Num(), Details.FiaMarshalPosts.Num(), Details.TVCameraTowers.Num(),
           Details.ApexCamBoxes.Num(), Details.Windsocks.Num(), Details.CornerSignXforms.Num(),
           Details.PitBollards.Num(), Details.RecessedDrainGrates.Num(), Details.TimingLoopCuts.Num(),
           Details.GravelRetainingLips.Num(), Details.UnderstoryFerns.Num(), Details.UnderstoryShrubs.Num(),
           Details.UnderstoryLeafLitter.Num());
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

} // namespace TourCircuit
