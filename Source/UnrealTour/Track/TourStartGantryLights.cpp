#include "TourStartGantryLights.h"
#include "CircuitMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"

namespace TourStartGantry
{
namespace
{
    // Append a subtle convex 2-ring optical lens dome facing -X (toward starting grid cars).
    // Outward winding matches FBatch::TransformedBox (-X normal: (C - A) ^ (B - A) points strictly -X).
    void AppendLensDomeNegX(
        TourCircuit::FBatch& Batch,
        double BaseX,
        double CenterY,
        double CenterZ,
        double Radius,
        double BulgeCm,
        int32 Segments,
        const FLinearColor& VertexTint)
    {
        const int32 Segs = FMath::Max(8, Segments);
        const double MidR = Radius * 0.62;
        const double MidX = BaseX - BulgeCm * 0.64;
        const double TipX = BaseX - BulgeCm;

        const FColor Color = VertexTint.ToFColor(false);
        const int32 CenterIdx = Batch.Points.Num();

        auto PushVert = [&](const FVector& Pos, const FVector& Normal, const FVector2D& UV)
        {
            const FVector N = Normal.GetSafeNormal();
            FVector T = FVector(0.0, 1.0, 0.0);
            T = (T - N * (T | N)).GetSafeNormal();
            if (T.IsNearlyZero()) T = FVector(0.0, 0.0, 1.0);
            Batch.Points.Add(Pos);
            Batch.Normals.Add(N);
            Batch.Tangents.Add(FProcMeshTangent(T, false));
            Batch.UVs.Add(UV);
            Batch.Colors.Add(Color);
        };

        // Apex vertex
        PushVert(FVector(TipX, CenterY, CenterZ), FVector(-1.0, 0.0, 0.0), FVector2D(0.5, 0.5));

        const int32 MidRingStart = Batch.Points.Num();
        for (int32 K = 0; K < Segs; ++K)
        {
            const double Angle = (2.0 * UE_PI * double(K)) / double(Segs);
            const double C = FMath::Cos(Angle);
            const double S = FMath::Sin(Angle);
            const FVector Pos(MidX, CenterY + MidR * C, CenterZ + MidR * S);
            // Smooth parabolic dome slope: dX/dr = -2 * Bulge * r / R^2 -> normal ~ (-1, slope*C, slope*S)
            const double Slope = 2.0 * BulgeCm * (MidR / (Radius * Radius));
            const FVector N(-1.0, Slope * C, Slope * S);
            PushVert(Pos, N, FVector2D(0.5 + 0.31 * C, 0.5 + 0.31 * S));
        }

        const int32 OuterRingStart = Batch.Points.Num();
        for (int32 K = 0; K < Segs; ++K)
        {
            const double Angle = (2.0 * UE_PI * double(K)) / double(Segs);
            const double C = FMath::Cos(Angle);
            const double S = FMath::Sin(Angle);
            const FVector Pos(BaseX, CenterY + Radius * C, CenterZ + Radius * S);
            const double Slope = 2.0 * BulgeCm / Radius;
            const FVector N(-1.0, Slope * C, Slope * S);
            PushVert(Pos, N, FVector2D(0.5 + 0.5 * C, 0.5 + 0.5 * S));
        }

        // Inner fan triangles (Center, Mid[k], Mid[k+1]) -> outward normal (-1, 0, 0)
        for (int32 K = 0; K < Segs; ++K)
        {
            const int32 Next = (K + 1) % Segs;
            Batch.Indices.Add(CenterIdx);
            Batch.Indices.Add(MidRingStart + K);
            Batch.Indices.Add(MidRingStart + Next);
        }

        // Outer ring quads split into 2 outward-facing triangles each
        for (int32 K = 0; K < Segs; ++K)
        {
            const int32 Next = (K + 1) % Segs;
            const int32 M0 = MidRingStart + K;
            const int32 M1 = MidRingStart + Next;
            const int32 O0 = OuterRingStart + K;
            const int32 O1 = OuterRingStart + Next;
            Batch.Indices.Add(M0);
            Batch.Indices.Add(O0);
            Batch.Indices.Add(O1);
            Batch.Indices.Add(M0);
            Batch.Indices.Add(O1);
            Batch.Indices.Add(M1);
        }
    }

    UMaterialInstanceDynamic* CreateGantryMID(
        UMaterialInterface* BaseMat,
        UObject* Outer,
        const FLinearColor& Color,
        float Glow,
        float Roughness,
        float Metallic,
        float Specular,
        float ClearCoat,
        float CoatRoughness)
    {
        if (!BaseMat || !Outer) return nullptr;
        UMaterialInstanceDynamic* MID = UMaterialInstanceDynamic::Create(BaseMat, Outer);
        if (!MID) return nullptr;
        MID->SetScalarParameterValue(TEXT("VertexTint"), 0.0f);
        MID->SetScalarParameterValue(TEXT("GlassMullions"), 0.0f);
        MID->SetVectorParameterValue(TEXT("Color"), Color);
        MID->SetScalarParameterValue(TEXT("Glow"), Glow);
        MID->SetScalarParameterValue(TEXT("Roughness"), Roughness);
        MID->SetScalarParameterValue(TEXT("Metallic"), Metallic);
        MID->SetScalarParameterValue(TEXT("Specular"), Specular);
        MID->SetScalarParameterValue(TEXT("ClearCoat"), ClearCoat);
        MID->SetScalarParameterValue(TEXT("CoatRoughness"), CoatRoughness);
        return MID;
    }
} // namespace

void BuildStartGantryMeshAndMaterials(
    UObject* Outer,
    UProceduralMeshComponent* TargetMesh,
    TObjectPtr<UMaterialInstanceDynamic>& OutHousingMID,
    TArray<TObjectPtr<UMaterialInstanceDynamic>>& OutRedMIDs,
    TObjectPtr<UMaterialInstanceDynamic>& OutGreenMID)
{
    OutHousingMID = nullptr;
    OutRedMIDs.Reset();
    OutGreenMID = nullptr;

    if (!Outer || !TargetMesh) return;

    TargetMesh->ClearAllMeshSections();

    const FTransform Identity = FTransform::Identity;
    TourCircuit::FBatch Housing;
    TourCircuit::FBatch RedPods[FConfig::PodCount];
    TourCircuit::FBatch GreenPods;

    // 1. Overhead structural steel crossbar + twin gantry hanger brackets
    Housing.TransformedBox(
        Identity,
        FVector(0.0, 0.0, FConfig::BarCenterZCm),
        FVector(FConfig::BarDepthCm, FConfig::BarWidthCm, FConfig::BarHeightCm),
        FConfig::HousingColor);

    const double HangerHeight = FConfig::HangerTopZCm - FConfig::BarCenterZCm;
    const double HangerCenterZ = FConfig::BarCenterZCm + 0.5 * HangerHeight;
    for (double Side : {-1.0, 1.0})
    {
        Housing.TransformedBox(
            Identity,
            FVector(0.0, Side * FConfig::HangerYOffsetCm, HangerCenterZ),
            FVector(18.0, 14.0, HangerHeight),
            FConfig::HousingColor);
    }

    // 2. Five distinct FIA start-light pod columns (left-to-right from starting grid: Y = -230, -115, 0, +115, +230 cm)
    const double FrontFaceX = FConfig::PodCenterXCm - 0.5 * FConfig::PodDepthCm;
    const double HoodCenterX = FrontFaceX - 0.5 * FConfig::SunHoodDepthCm;
    const double LensHeights[3] = {
        FConfig::UpperRedLensZCm,
        FConfig::LowerRedLensZCm,
        FConfig::GreenLensZCm
    };
    const double HoodWidthY = 2.0 * FConfig::LensRadiusCm + 12.0; // 50 cm glare shield spanning 38 cm lens
    const double HoodCheekOffsetY = 0.5 * HoodWidthY - 0.5 * FConfig::SunHoodThicknessCm;
    const double HoodTopOffsetZ = FConfig::LensRadiusCm + 2.4;

    for (int32 PodIdx = 0; PodIdx < FConfig::PodCount; ++PodIdx)
    {
        const double PodY = (double(PodIdx) - 2.0) * FConfig::PodSpacingCm;

        // Vertical steel mounting neck connecting crossbar down into pod cabinet
        Housing.TransformedBox(
            Identity,
            FVector(FConfig::PodCenterXCm * 0.5, PodY, 22.0),
            FVector(16.0, 22.0, 16.0),
            FConfig::HousingColor);

        // Main FIA pod cabinet housing
        Housing.TransformedBox(
            Identity,
            FVector(FConfig::PodCenterXCm, PodY, FConfig::PodCenterZCm),
            FVector(FConfig::PodDepthCm, FConfig::PodWidthCm, FConfig::PodHeightCm),
            FConfig::HousingColor);

        // Horizontal baffle shelf clearly separating twin-red countdown section from lower green GO section
        Housing.TransformedBox(
            Identity,
            FVector(FrontFaceX - 6.0, PodY, -71.0),
            FVector(12.0, FConfig::PodWidthCm + 2.0, 3.6),
            FConfig::HousingColor);

        // Deep three-sided sun visor glare shields around all 3 lenses per pod
        for (double LensZ : LensHeights)
        {
            // Top sun visor hood
            Housing.TransformedBox(
                Identity,
                FVector(HoodCenterX, PodY, LensZ + HoodTopOffsetZ),
                FVector(FConfig::SunHoodDepthCm, HoodWidthY, FConfig::SunHoodThicknessCm),
                FConfig::HousingColor);
            // Left & right side glare cheek baffles
            for (double CheekSide : {-1.0, 1.0})
            {
                Housing.TransformedBox(
                    Identity,
                    FVector(FrontFaceX - 0.42 * FConfig::SunHoodDepthCm, PodY + CheekSide * HoodCheekOffsetY, LensZ + 2.0),
                    FVector(0.84 * FConfig::SunHoodDepthCm, FConfig::SunHoodThicknessCm, 2.0 * FConfig::LensRadiusCm + 2.0),
                    FConfig::HousingColor);
            }
        }

        // Upper & Lower FIA Red LED lenses (both belong to RedPods[PodIdx], illuminating together)
        AppendLensDomeNegX(
            RedPods[PodIdx],
            FConfig::LensFrontBaseXCm, PodY, FConfig::UpperRedLensZCm,
            FConfig::LensRadiusCm, FConfig::LensDomeBulgeCm, FConfig::LensSegments,
            FLinearColor::White);
        AppendLensDomeNegX(
            RedPods[PodIdx],
            FConfig::LensFrontBaseXCm, PodY, FConfig::LowerRedLensZCm,
            FConfig::LensRadiusCm, FConfig::LensDomeBulgeCm, FConfig::LensSegments,
            FLinearColor::White);

        // Dedicated bottom FIA Green GO LED lens
        AppendLensDomeNegX(
            GreenPods,
            FConfig::LensFrontBaseXCm, PodY, FConfig::GreenLensZCm,
            FConfig::LensRadiusCm, FConfig::LensDomeBulgeCm, FConfig::LensSegments,
            FLinearColor::White);
    }

    // Publish all 7 zero-collision sections
    Housing.Publish(TargetMesh, false, FConfig::HousingSectionIndex);
    for (int32 PodIdx = 0; PodIdx < FConfig::PodCount; ++PodIdx)
    {
        RedPods[PodIdx].Publish(TargetMesh, false, FConfig::RedPodSectionBase + PodIdx);
    }
    GreenPods.Publish(TargetMesh, false, FConfig::GreenPodsSectionIndex);

    // Create and cache zero-allocation runtime MIDs using M_Car (with safe engine fallback for NullRHI).
    UMaterialInterface* BaseMat = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Surface/M_Car.M_Car"));
    if (!BaseMat)
    {
        BaseMat = LoadObject<UMaterialInterface>(
            nullptr, TEXT("/Engine/EngineDebugMaterials/VertexColorMaterial.VertexColorMaterial"));
    }

    OutHousingMID = CreateGantryMID(
        BaseMat, Outer,
        FConfig::HousingColor, FConfig::OffGlow,
        FConfig::HousingRoughness, FConfig::HousingMetallic, FConfig::HousingSpecular,
        0.0f, 0.10f);
    if (OutHousingMID)
    {
        TargetMesh->SetMaterial(FConfig::HousingSectionIndex, OutHousingMID);
    }

    OutRedMIDs.Reserve(FConfig::PodCount);
    for (int32 PodIdx = 0; PodIdx < FConfig::PodCount; ++PodIdx)
    {
        UMaterialInstanceDynamic* RedMID = CreateGantryMID(
            BaseMat, Outer,
            FConfig::RedOffColor, FConfig::OffGlow,
            FConfig::LensRoughness, FConfig::LensMetallic, FConfig::LensSpecular,
            FConfig::LensClearCoat, FConfig::LensCoatRoughness);
        OutRedMIDs.Add(RedMID);
        if (RedMID)
        {
            TargetMesh->SetMaterial(FConfig::RedPodSectionBase + PodIdx, RedMID);
        }
    }

    OutGreenMID = CreateGantryMID(
        BaseMat, Outer,
        FConfig::GreenOffColor, FConfig::OffGlow,
        FConfig::LensRoughness, FConfig::LensMetallic, FConfig::LensSpecular,
        FConfig::LensClearCoat, FConfig::LensCoatRoughness);
    if (OutGreenMID)
    {
        TargetMesh->SetMaterial(FConfig::GreenPodsSectionIndex, OutGreenMID);
    }
}

void ApplyGantryStateToMaterials(
    const FStartGantryLightState& State,
    const TArray<TObjectPtr<UMaterialInstanceDynamic>>& RedMIDs,
    UMaterialInstanceDynamic* GreenMID)
{
    const int32 ClampedRed = FMath::Clamp(State.LitRedPods, 0, FConfig::PodCount);
    for (int32 PodIdx = 0; PodIdx < RedMIDs.Num(); ++PodIdx)
    {
        UMaterialInstanceDynamic* MID = RedMIDs[PodIdx].Get();
        if (!MID) continue;
        const bool bLit = (PodIdx < ClampedRed);
        MID->SetVectorParameterValue(TEXT("Color"), bLit ? FConfig::RedLitColor : FConfig::RedOffColor);
        MID->SetScalarParameterValue(TEXT("Glow"), bLit ? FConfig::RedLitGlow : FConfig::OffGlow);
    }

    if (GreenMID)
    {
        GreenMID->SetVectorParameterValue(TEXT("Color"), State.bGreenLit ? FConfig::GreenLitColor : FConfig::GreenOffColor);
        GreenMID->SetScalarParameterValue(TEXT("Glow"), State.bGreenLit ? FConfig::GreenLitGlow : FConfig::OffGlow);
    }
}
} // namespace TourStartGantry
