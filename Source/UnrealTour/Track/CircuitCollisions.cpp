#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "../Vehicle/Physics/TourCollisionModel.h"
#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/Actor.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "ProceduralMeshComponent.h"

namespace TourTrackCollision
{
EVenueLayerRole ClassifyVenueLayer(int32 LayerId)
{
    switch (LayerId)
    {
    // Flat driveable ground surfaces (sand, kerbs, pit lane, runoff, gravel borders).
    case 32: case 44: case 52: case 55: case 56: case 59:
        return EVenueLayerRole::Ground;

    // Primary Armco & concrete Jersey barriers.
    case 0: case 2: case 13: case 31:
        return EVenueLayerRole::HardWall;

    // Venue rubber tyre barriers (tyreswall.001, tyreswall.002).
    case 1: case 34:
        return EVenueLayerRole::TyreWall;

    // Lightweight trackside braking distance marker boards (distanz.001).
    case 10:
        return EVenueLayerRole::KnockableBoard;

    // Solid trackside barriers, steel guardrails, catch fences, pit walls,
    // enclosures, marshal posts, bridge piers, grandstands, buildings & vehicles.
    case 3:  // metals1.001 (steel barrier / rails)
    case 7:  // marshall.001 (marshal posts)
    case 8:  // fences1.001 (catch fencing)
    case 9:  // serraglio.001 (trackside enclosure at The Loop)
    case 11: // TV_Stuff.001 (broadcast rigs/cranes)
    case 12: // tractor.001 (recovery tractors)
    case 14: // Gazebo_Tent.001 (paddock tents/frames)
    case 15: // cameraman.001 (camera platforms)
    case 16: // gstands1.001 (grandstands)
    case 17: // structures.001 (grandstand steelwork)
    case 18: // NewBridge.structure.001 (bridge abutments/steel)
    case 19: // NewBridge.concrete.001 (bridge concrete piers)
    case 23: // Hotel.001 (Hilton base walls)
    case 33: // walls2.001 (National Pit Straight concrete wall)
    case 35: // metals1.003 (Armco rails, gantry pillars, Abbey gap steelwork)
    case 36: // box1_multimap.001 (Wing / pit garages)
    case 38: // stone.001 (stone wall structures)
    case 39: // box2.001 (old pit building / wall)
    case 40: // tile1.001 (building bases)
    case 41: // misc.001 (gantry posts / trackside structures)
    case 42: // tile1B.001 (building bases)
    case 43: // MB_Sprinter_2014.001 (rescue vans)
    case 46: // gstands1.003 (grandstands)
    case 47: // objects1.001 (trackside equipment/containers)
    case 48: // marshall.003 (marshal huts/posts)
    case 49: // bridges.001 (footbridge piers)
    case 50: // box1.001 (Hamilton Straight pit wall & Wing complex)
    case 67: // fences1.003 (catch fencing)
    case 68: // structures.003 (grandstand/venue steel structures)
    case 69: // miscalpha.001 (trackside signage panels)
        return EVenueLayerRole::SolidStructure;

    // High-altitude roofs/logos/glazing/rooftop flags/cloth banners.
    default:
        return EVenueLayerRole::VisualOnly;
    }
}

bool IsSolidBarrier(const UPrimitiveComponent* Component)
{
    if (!Component) return false;
    return Component->ComponentHasTag(TagBarrier) || Component->GetFName() == TEXT("Armco");
}

bool IsTyreBarrier(const UPrimitiveComponent* Component)
{
    return Component && Component->ComponentHasTag(TagTyreBarrier);
}

bool IsConcreteBarrier(const UPrimitiveComponent* Component)
{
    return Component && Component->ComponentHasTag(TagConcreteBarrier);
}

bool IsKnockableProp(const UPrimitiveComponent* Component)
{
    return Component && Component->ComponentHasTag(TagKnockableProp);
}

UPhysicalMaterial* CreateCarChassisPhysMat(UObject* Outer)
{
    UPhysicalMaterial* Mat = NewObject<UPhysicalMaterial>(Outer, TEXT("PM_CarChassis"));
    Mat->Friction = TourCollisionModel::CarChassisFriction;
    Mat->StaticFriction = TourCollisionModel::CarChassisStaticFriction;
    Mat->Restitution = TourCollisionModel::CarChassisRestitution;
    Mat->FrictionCombineMode = EFrictionCombineMode::Average;
    Mat->RestitutionCombineMode = EFrictionCombineMode::Min;
    Mat->bOverrideFrictionCombineMode = true;
    Mat->bOverrideRestitutionCombineMode = true;
    return Mat;
}

UPhysicalMaterial* CreateTyreBarrierPhysMat(UObject* Outer)
{
    UPhysicalMaterial* Mat = NewObject<UPhysicalMaterial>(Outer, TEXT("PM_TyreBarrier"));
    Mat->Friction = TourCollisionModel::TyreBarrierPhysMatFriction;
    Mat->StaticFriction = TourCollisionModel::TyreBarrierPhysMatStaticFriction;
    Mat->Restitution = TourCollisionModel::TyreBarrierPhysMatRestitution;
    Mat->FrictionCombineMode = EFrictionCombineMode::Max;
    Mat->RestitutionCombineMode = EFrictionCombineMode::Min;
    Mat->bOverrideFrictionCombineMode = true;
    Mat->bOverrideRestitutionCombineMode = true;
    return Mat;
}

UPhysicalMaterial* CreateArmcoPhysMat(UObject* Outer)
{
    UPhysicalMaterial* Mat = NewObject<UPhysicalMaterial>(Outer, TEXT("PM_ArmcoBarrier"));
    Mat->Friction = TourCollisionModel::ArmcoPhysMatFriction;
    Mat->StaticFriction = TourCollisionModel::ArmcoPhysMatStaticFriction;
    Mat->Restitution = TourCollisionModel::ArmcoPhysMatRestitution;
    Mat->FrictionCombineMode = EFrictionCombineMode::Average;
    Mat->RestitutionCombineMode = EFrictionCombineMode::Min;
    Mat->bOverrideFrictionCombineMode = true;
    Mat->bOverrideRestitutionCombineMode = true;
    return Mat;
}

UPhysicalMaterial* CreateConcreteWallPhysMat(UObject* Outer)
{
    UPhysicalMaterial* Mat = NewObject<UPhysicalMaterial>(Outer, TEXT("PM_ConcreteWall"));
    Mat->Friction = TourCollisionModel::ConcreteWallFriction;
    Mat->StaticFriction = TourCollisionModel::ConcreteWallStaticFriction;
    Mat->Restitution = TourCollisionModel::ConcreteWallRestitution;
    Mat->FrictionCombineMode = EFrictionCombineMode::Max;
    Mat->RestitutionCombineMode = EFrictionCombineMode::Min;
    Mat->bOverrideFrictionCombineMode = true;
    Mat->bOverrideRestitutionCombineMode = true;
    return Mat;
}

UPhysicalMaterial* CreateKnockablePropPhysMat(UObject* Outer)
{
    UPhysicalMaterial* Mat = NewObject<UPhysicalMaterial>(Outer, TEXT("PM_KnockableProp"));
    Mat->Friction = 0.52f;
    Mat->StaticFriction = 0.58f;
    Mat->Restitution = 0.14f;
    Mat->FrictionCombineMode = EFrictionCombineMode::Average;
    Mat->RestitutionCombineMode = EFrictionCombineMode::Min;
    Mat->bOverrideFrictionCombineMode = true;
    Mat->bOverrideRestitutionCombineMode = true;
    return Mat;
}

void AppendTyreStackCollision(TourCircuit::FBatch& OutBatch, const TArray<FTransform>& Transforms,
                              const FBox& LocalBounds)
{
    if (Transforms.IsEmpty() || !LocalBounds.IsValid) return;

    const FVector LocalCenter = LocalBounds.GetCenter();
    const FVector LocalExtent = LocalBounds.GetExtent();
    // Tight radial envelope matching visual SM_TyreStack (never protruding past rendered tyres,
    // >= 48 cm minimum so the belt-wrapped ribbon aligns cleanly with the visual conveyor belt).
    const double BaseRadius = FMath::Max(0.5 * (LocalExtent.X + LocalExtent.Y), TourCollisionModel::TyreRibbonMinRadiusCm);
    const double LocalZMin = LocalBounds.Min.Z;
    const double LocalZMax = FMath::Max(LocalBounds.Max.Z, LocalZMin + TourCollisionModel::TyreRibbonMinHeightCm);

    struct FStackNode
    {
        FVector CenterXY = FVector::ZeroVector;
        double BotZ = 0.0;
        double TopZ = 0.0;
        double Radius = 48.0;
    };

    TArray<FStackNode> Nodes;
    Nodes.Reserve(Transforms.Num());
    for (const FTransform& Tx : Transforms)
    {
        const FVector Scale = Tx.GetScale3D();
        const double AvgXYScale = 0.5 * (FMath::Abs(Scale.X) + FMath::Abs(Scale.Y));
        const FVector BotWorld = Tx.TransformPosition(FVector(LocalCenter.X, LocalCenter.Y, LocalZMin));
        const FVector TopWorld = Tx.TransformPosition(FVector(LocalCenter.X, LocalCenter.Y, LocalZMax));

        FStackNode& Node = Nodes.AddDefaulted_GetRef();
        Node.CenterXY = FVector(BotWorld.X, BotWorld.Y, 0.0);
        Node.BotZ = BotWorld.Z - TourCollisionModel::TyreRibbonGroundEmbedCm;
        Node.TopZ = FMath::Max(TopWorld.Z, BotWorld.Z + TourCollisionModel::TyreRibbonMinHeightCm);
        // Uniform taut FIA conveyor-belt radius (eliminates random per-stack +/-4% visual scale jitter).
        Node.Radius = BaseRadius;
    }

    const FColor RubberColor(30, 30, 30, 255);
    auto AddRibbonQuad = [&](const FVector& A, const FVector& B, const FVector& C, const FVector& D,
                             const FVector& Normal, bool bFlipDiag = false)
    {
        const FVector UnitN = Normal.GetSafeNormal();
        const FProcMeshTangent Tang(FVector::UpVector ^ UnitN, false);
        const int32 Base = OutBatch.Points.Num();
        OutBatch.Points.Append({A, B, C, D});
        OutBatch.Normals.Append({UnitN, UnitN, UnitN, UnitN});
        OutBatch.Tangents.Append({Tang, Tang, Tang, Tang});
        OutBatch.Colors.Append({RubberColor, RubberColor, RubberColor, RubberColor});
        // Match FBatch::Quad winding (N = (D-A)^(B-A)) so Chaos trimesh (bFlipNormals=true)
        // faces strictly outward. Alternating diagonal triangulation (bFlipDiag) eliminates
        // directional sawtooth upward/downward edge bias along curved belt faces.
        if (!bFlipDiag)
        {
            OutBatch.Indices.Append({Base, Base + 1, Base + 2, Base, Base + 2, Base + 3});
        }
        else
        {
            OutBatch.Indices.Append({Base, Base + 1, Base + 3, Base + 1, Base + 2, Base + 3});
        }
    };

    // Split ordered tyre stacks into contiguous corner chains (gap <= TyreRibbonChainGapMaxCm)
    // and extrude a continuous smooth FIA conveyor-belt ribbon tangent to each row's front/back arc,
    // eliminating the +/-18 deg per-meter scalloping snags of discrete 10-sided cylinders.
    const double MaxGapSq = TourCollisionModel::TyreRibbonChainGapMaxCm * TourCollisionModel::TyreRibbonChainGapMaxCm;
    int32 ChainStart = 0;
    while (ChainStart < Nodes.Num())
    {
        int32 ChainEnd = ChainStart;
        while (ChainEnd + 1 < Nodes.Num())
        {
            const FVector Delta = Nodes[ChainEnd + 1].CenterXY - Nodes[ChainEnd].CenterXY;
            if (Delta.SizeSquared2D() > MaxGapSq) break;
            ++ChainEnd;
        }

        const int32 ChainLen = ChainEnd - ChainStart + 1;
        if (ChainLen == 1)
        {
            // Fallback closed box prism for a single isolated stack.
            const FStackNode& N = Nodes[ChainStart];
            const double R = N.Radius;
            const FVector P00B(N.CenterXY.X - R, N.CenterXY.Y - R, N.BotZ);
            const FVector P10B(N.CenterXY.X + R, N.CenterXY.Y - R, N.BotZ);
            const FVector P11B(N.CenterXY.X + R, N.CenterXY.Y + R, N.BotZ);
            const FVector P01B(N.CenterXY.X - R, N.CenterXY.Y + R, N.BotZ);
            const FVector P00T(N.CenterXY.X - R, N.CenterXY.Y - R, N.TopZ);
            const FVector P10T(N.CenterXY.X + R, N.CenterXY.Y - R, N.TopZ);
            const FVector P11T(N.CenterXY.X + R, N.CenterXY.Y + R, N.TopZ);
            const FVector P01T(N.CenterXY.X - R, N.CenterXY.Y + R, N.TopZ);
            AddRibbonQuad(P00B, P10B, P10T, P00T, FVector(0.0, -1.0, 0.0));
            AddRibbonQuad(P10B, P11B, P11T, P10T, FVector(1.0, 0.0, 0.0));
            AddRibbonQuad(P11B, P01B, P01T, P11T, FVector(0.0, 1.0, 0.0));
            AddRibbonQuad(P01B, P00B, P00T, P01T, FVector(-1.0, 0.0, 0.0));
            AddRibbonQuad(P00T, P10T, P11T, P01T, FVector::UpVector);
            AddRibbonQuad(P01B, P11B, P10B, P00B, -FVector::UpVector);
            ChainStart = ChainEnd + 1;
            continue;
        }

        // Smooth centerline XY with 3 passes of interior Laplacian filtering so paired stacks
        // placed at Centre +/- A*50 form a razor-smooth C2 FIA conveyor-belt curve (zero +/-18 deg scalloping).
        TArray<FVector> SmoothXY;
        SmoothXY.SetNum(ChainLen);
        for (int32 K = 0; K < ChainLen; ++K)
        {
            SmoothXY[K] = Nodes[ChainStart + K].CenterXY;
        }
        TArray<FVector> TempXY = SmoothXY;
        for (int32 Pass = 0; Pass < 3; ++Pass)
        {
            for (int32 K = 1; K + 1 < ChainLen; ++K)
            {
                TempXY[K] = 0.25 * SmoothXY[K - 1] + 0.50 * SmoothXY[K] + 0.25 * SmoothXY[K + 1];
            }
            SmoothXY = TempXY;
        }

        // Compute C1-smooth 2D unit tangents along the smoothed chain with 1-pass Laplacian smoothing.
        TArray<FVector> RawTangents;
        RawTangents.SetNum(ChainLen);
        for (int32 K = 0; K < ChainLen; ++K)
        {
            FVector T = FVector::ZeroVector;
            if (K > 0)
            {
                T += (SmoothXY[K] - SmoothXY[K - 1]).GetSafeNormal2D();
            }
            if (K + 1 < ChainLen)
            {
                T += (SmoothXY[K + 1] - SmoothXY[K]).GetSafeNormal2D();
            }
            RawTangents[K] = T.GetSafeNormal2D();
            if (RawTangents[K].IsNearlyZero())
            {
                RawTangents[K] = FVector::ForwardVector;
            }
        }

        TArray<FVector> SmoothTangents = RawTangents;
        for (int32 K = 1; K + 1 < ChainLen; ++K)
        {
            const FVector Blended = (0.25 * RawTangents[K - 1] + 0.50 * RawTangents[K] + 0.25 * RawTangents[K + 1]).GetSafeNormal2D();
            if (!Blended.IsNearlyZero())
            {
                SmoothTangents[K] = Blended;
            }
        }

        // Build ribbon cross-section points with a mid-height FIA belt seam (BotZ -> MidZ -> TopZ,
        // strictly coplanar vertical faces with 0.00 deg normal jump) and checkerboard alternating
        // diagonals so Chaos generates balanced bumper-height manifold contacts with zero vertical bias.
        const int32 ProfileCount = ChainLen + 2;
        TArray<FVector> LeftBot, LeftMid, LeftTop, RightBot, RightMid, RightTop, LatNorms;
        LeftBot.SetNum(ProfileCount);
        LeftMid.SetNum(ProfileCount);
        LeftTop.SetNum(ProfileCount);
        RightBot.SetNum(ProfileCount);
        RightMid.SetNum(ProfileCount);
        RightTop.SetNum(ProfileCount);
        LatNorms.SetNum(ProfileCount);

        auto FillProfile = [&](int32 OutIdx, const FVector& PosXY, double BotZ, double TopZ,
                               double Radius, const FVector& Tangent)
        {
            const FVector NLat(-Tangent.Y, Tangent.X, 0.0);
            LatNorms[OutIdx] = NLat;
            const FVector LXY = PosXY - NLat * Radius;
            const FVector RXY = PosXY + NLat * Radius;
            const double MidZ = 0.5 * (BotZ + TopZ);
            LeftBot[OutIdx]  = FVector(LXY.X, LXY.Y, BotZ);
            LeftMid[OutIdx]  = FVector(LXY.X, LXY.Y, MidZ);
            LeftTop[OutIdx]  = FVector(LXY.X, LXY.Y, TopZ);
            RightBot[OutIdx] = FVector(RXY.X, RXY.Y, BotZ);
            RightMid[OutIdx] = FVector(RXY.X, RXY.Y, MidZ);
            RightTop[OutIdx] = FVector(RXY.X, RXY.Y, TopZ);
        };

        const FStackNode& FirstNode = Nodes[ChainStart];
        const FStackNode& LastNode = Nodes[ChainEnd];
        FillProfile(0, SmoothXY[0] - SmoothTangents[0] * FirstNode.Radius,
                    FirstNode.BotZ, FirstNode.TopZ, FirstNode.Radius, SmoothTangents[0]);
        for (int32 K = 0; K < ChainLen; ++K)
        {
            const FStackNode& Node = Nodes[ChainStart + K];
            FillProfile(K + 1, SmoothXY[K], Node.BotZ, Node.TopZ, Node.Radius, SmoothTangents[K]);
        }
        FillProfile(ProfileCount - 1, SmoothXY[ChainLen - 1] + SmoothTangents[ChainLen - 1] * LastNode.Radius,
                    LastNode.BotZ, LastNode.TopZ, LastNode.Radius, SmoothTangents[ChainLen - 1]);

        OutBatch.Points.Reserve(OutBatch.Points.Num() + ProfileCount * 24 + 8);
        OutBatch.Normals.Reserve(OutBatch.Normals.Num() + ProfileCount * 24 + 8);
        OutBatch.Tangents.Reserve(OutBatch.Tangents.Num() + ProfileCount * 24 + 8);
        OutBatch.Colors.Reserve(OutBatch.Colors.Num() + ProfileCount * 24 + 8);
        OutBatch.Indices.Reserve(OutBatch.Indices.Num() + ProfileCount * 36 + 12);

        for (int32 K = 0; K + 1 < ProfileCount; ++K)
        {
            const FVector AvgLat = (LatNorms[K] + LatNorms[K + 1]).GetSafeNormal2D();
            // Smooth continuous 2-band Left belt face (-AvgLat) and Right belt face (+AvgLat)
            // with checkerboard alternating diagonals across lower/upper bands and adjacent
            // segments (cancels trimesh diagonal edge bias in Chaos contact manifolds).
            const bool bFlipDiag = (K & 1) != 0;
            AddRibbonQuad(LeftBot[K + 1], LeftBot[K], LeftMid[K], LeftMid[K + 1], -AvgLat, bFlipDiag);
            AddRibbonQuad(LeftMid[K + 1], LeftMid[K], LeftTop[K], LeftTop[K + 1], -AvgLat, !bFlipDiag);
            AddRibbonQuad(RightBot[K], RightBot[K + 1], RightMid[K + 1], RightMid[K], AvgLat, bFlipDiag);
            AddRibbonQuad(RightMid[K], RightMid[K + 1], RightTop[K + 1], RightTop[K], AvgLat, !bFlipDiag);
            // Continuous closed top & bottom ribbon caps.
            AddRibbonQuad(LeftTop[K], RightTop[K], RightTop[K + 1], LeftTop[K + 1], FVector::UpVector, false);
            AddRibbonQuad(RightBot[K], LeftBot[K], LeftBot[K + 1], RightBot[K + 1], -FVector::UpVector, false);
        }

        // Closed start & end barrier caps.
        AddRibbonQuad(LeftBot[0], RightBot[0], RightTop[0], LeftTop[0], -SmoothTangents[0]);
        AddRibbonQuad(RightBot[ProfileCount - 1], LeftBot[ProfileCount - 1],
                      LeftTop[ProfileCount - 1], RightTop[ProfileCount - 1], SmoothTangents[ChainLen - 1]);

        ChainStart = ChainEnd + 1;
    }
}

int32 AppendStructureCollision(TourCircuit::FBatch& OutBatch, int32 LayerId,
                               const TourCircuit::FBatch& SourceBatch)
{
    const int32 NumIdx = SourceBatch.Indices.Num();
    if (NumIdx < 3) return 0;

    // Exclude ground-level skirt triangles below chassis clearance (18 cm) and
    // high overhead canopies above 360 cm. For L50 (box1.001), also skip the
    // handful of sloped road-apron skirt triangles whose lowest vertex sits
    // below 14 cm at the Hamilton Straight white line.
    constexpr double MinCarHeightCm = 18.0;
    constexpr double MaxCarHeightCm = 360.0;
    const bool bFilterLowSkirt = (LayerId == 50);

    const TourCircuit::FElevationSampler& Elev = TourCircuit::GetSilverstoneElevation();
    TMap<int32, int32> Remap;
    int32 AddedTris = 0;
    const FColor NeutralColor(128, 128, 128, 255);

    for (int32 I = 0; I + 2 < NumIdx; I += 3)
    {
        const int32 I0 = SourceBatch.Indices[I];
        const int32 I1 = SourceBatch.Indices[I + 1];
        const int32 I2 = SourceBatch.Indices[I + 2];
        const FVector& P0 = SourceBatch.Points[I0];
        const FVector& P1 = SourceBatch.Points[I1];
        const FVector& P2 = SourceBatch.Points[I2];

        // Evaluate height relative to Silverstone's 3D ground elevation at the triangle centroid
        // so barriers/enclosures on elevated corners (+5..+9.7 m) stay properly collidable.
        const double Cx = (P0.X + P1.X + P2.X) * (1.0 / 3.0);
        const double Cy = (P0.Y + P1.Y + P2.Y) * (1.0 / 3.0);
        const double GroundZ = Elev.GroundElevationCm(Cx, Cy);
        const double ZMin = FMath::Min3(P0.Z, P1.Z, P2.Z) - GroundZ;
        const double ZMax = FMath::Max3(P0.Z, P1.Z, P2.Z) - GroundZ;
        if (ZMax < MinCarHeightCm || ZMin > MaxCarHeightCm) continue;
        if (bFilterLowSkirt && ZMin < 14.0) continue;

        // Skip degenerate sliver triangles that can confuse trimesh cooking.
        if (((P1 - P0) ^ (P2 - P0)).SizeSquared() < 1.0) continue;

        for (int32 OrigIdx : {I0, I1, I2})
        {
            int32* Mapped = Remap.Find(OrigIdx);
            if (!Mapped)
            {
                const int32 NewIdx = OutBatch.Points.Num();
                OutBatch.Points.Add(SourceBatch.Points[OrigIdx]);
                OutBatch.Normals.Add(SourceBatch.Normals.IsValidIndex(OrigIdx)
                    ? SourceBatch.Normals[OrigIdx] : FVector::UpVector);
                OutBatch.Tangents.Add(SourceBatch.Tangents.IsValidIndex(OrigIdx)
                    ? SourceBatch.Tangents[OrigIdx] : FProcMeshTangent(FVector::ForwardVector, false));
                OutBatch.Colors.Add(NeutralColor);
                Remap.Add(OrigIdx, NewIdx);
                OutBatch.Indices.Add(NewIdx);
            }
            else
            {
                OutBatch.Indices.Add(*Mapped);
            }
        }
        ++AddedTris;
    }
    return AddedTris;
}

int32 SpawnKnockableMeshProps(AActor* Owner, USceneComponent* Parent, const TourCircuit::FBatch& SourceBatch,
                              UMaterialInterface* Material, UPhysicalMaterial* PhysMat,
                              float MassKg, TArray<TObjectPtr<UPrimitiveComponent>>& OutProps)
{
    if (!Owner || !Parent || SourceBatch.Indices.Num() < 3) return 0;

    // Group triangles into spatially separated prop clusters (within 300 cm).
    struct FCluster
    {
        FBox Bounds{ForceInit};
        TArray<int32> TriStarts;
    };
    TArray<FCluster> Clusters;
    constexpr double MergeRadiusCm = 300.0;

    for (int32 I = 0; I + 2 < SourceBatch.Indices.Num(); I += 3)
    {
        const FVector& A = SourceBatch.Points[SourceBatch.Indices[I]];
        const FVector& B = SourceBatch.Points[SourceBatch.Indices[I + 1]];
        const FVector& C = SourceBatch.Points[SourceBatch.Indices[I + 2]];
        const FVector Centroid = (A + B + C) / 3.0;

        int32 Target = INDEX_NONE;
        for (int32 K = 0; K < Clusters.Num(); ++K)
        {
            if (Clusters[K].Bounds.ExpandBy(MergeRadiusCm).IsInsideOrOn(Centroid))
            {
                Target = K;
                break;
            }
        }
        if (Target == INDEX_NONE)
        {
            Target = Clusters.AddDefaulted();
        }
        Clusters[Target].Bounds += A;
        Clusters[Target].Bounds += B;
        Clusters[Target].Bounds += C;
        Clusters[Target].TriStarts.Add(I);
    }

    int32 Spawned = 0;
    for (int32 CIdx = 0; CIdx < Clusters.Num(); ++CIdx)
    {
        const FCluster& Cluster = Clusters[CIdx];
        if (!Cluster.Bounds.IsValid || Cluster.TriStarts.IsEmpty()) continue;

        FVector WorldCenter = Cluster.Bounds.GetCenter();
        const FVector LocalExtent = FVector::Max(Cluster.Bounds.GetExtent(), FVector(8.0, 8.0, 8.0));
        // Ensure the resting hull sits cleanly above the local 3D ground plane.
        const double GroundTopCm = TourCircuit::GetSilverstoneElevation().GroundElevationCm(WorldCenter.X, WorldCenter.Y) - 5.0;
        const double MinCenterZ = GroundTopCm + 0.5 + LocalExtent.Z;
        const double LiftZ = FMath::Max(0.0, MinCenterZ - WorldCenter.Z);
        WorldCenter.Z += LiftZ;

        // Build local-space visual mesh centered at WorldCenter.
        TourCircuit::FBatch Local;
        TMap<int32, int32> Remap;
        for (int32 TriStart : Cluster.TriStarts)
        {
            for (int32 J = 0; J < 3; ++J)
            {
                const int32 Orig = SourceBatch.Indices[TriStart + J];
                int32* Mapped = Remap.Find(Orig);
                if (!Mapped)
                {
                    const int32 NewIdx = Local.Points.Num();
                    Local.Points.Add(SourceBatch.Points[Orig] - WorldCenter);
                    Local.Normals.Add(SourceBatch.Normals.IsValidIndex(Orig)
                        ? SourceBatch.Normals[Orig] : FVector::UpVector);
                    Local.Tangents.Add(SourceBatch.Tangents.IsValidIndex(Orig)
                        ? SourceBatch.Tangents[Orig] : FProcMeshTangent(FVector::ForwardVector, false));
                    Local.Colors.Add(SourceBatch.Colors.IsValidIndex(Orig)
                        ? SourceBatch.Colors[Orig] : FColor::White);
                    if (SourceBatch.UVs.IsValidIndex(Orig)) Local.UVs.Add(SourceBatch.UVs[Orig]);
                    Remap.Add(Orig, NewIdx);
                    Local.Indices.Add(NewIdx);
                }
                else
                {
                    Local.Indices.Add(*Mapped);
                }
            }
        }

        const FName CompName(*FString::Printf(TEXT("KnockableBoard_%d"), CIdx));
        UProceduralMeshComponent* Mesh = NewObject<UProceduralMeshComponent>(Owner, CompName);
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->SetupAttachment(Parent);
        Mesh->SetWorldLocation(WorldCenter);
        Mesh->bUseComplexAsSimpleCollision = false;
        Mesh->bUseAsyncCooking = false;
        Mesh->SetCollisionProfileName(TEXT("PhysicsActor"));
        Mesh->SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore);
        Mesh->SetGenerateOverlapEvents(false);
        Mesh->SetCanEverAffectNavigation(false);
        // Item 295 (T1.5): Keep movable knockable boards out of dynamic VSM/HWRT/SDF caches
        // and cull at 450 m (matching static BatchProp hygiene) without altering physics.
        Mesh->SetCastShadow(false);
        Mesh->bVisibleInRayTracing = false;
        Mesh->bAffectDistanceFieldLighting = false;
        Mesh->LDMaxDrawDistance = 45000.0f;
        Mesh->SetCachedMaxDrawDistance(45000.0f);
        Mesh->ComponentTags.Add(TagKnockableProp);

        Local.Publish(Mesh, false, 0);
        if (Material) Mesh->SetMaterial(0, Material);
        if (PhysMat) Mesh->SetPhysMaterialOverride(PhysMat);

        // Add tight 8-corner convex hull so Chaos simulates the board cleanly.
        TArray<FVector> Hull;
        Hull.Reserve(8);
        for (double SX : {-1.0, 1.0})
            for (double SY : {-1.0, 1.0})
                for (double SZ : {-1.0, 1.0})
                    Hull.Emplace(SX * LocalExtent.X, SY * LocalExtent.Y, SZ * LocalExtent.Z);
        Mesh->AddCollisionConvexMesh(Hull);

        Mesh->SetMassOverrideInKg(NAME_None, MassKg, true);
        Mesh->SetLinearDamping(0.45f);
        Mesh->SetAngularDamping(0.55f);
        Mesh->BodyInstance.SetMaxDepenetrationVelocity(200.f);
        Mesh->SetSimulatePhysics(true);
        Mesh->RegisterComponent();
        Mesh->PutRigidBodyToSleep();

        OutProps.Add(Mesh);
        ++Spawned;
    }
    return Spawned;
}

int32 SpawnKnockableStaticProps(AActor* Owner, USceneComponent* Parent, UStaticMesh* Asset,
                                const TArray<FTransform>& Transforms, UPhysicalMaterial* PhysMat,
                                float MassKg, const TCHAR* NamePrefix,
                                TArray<TObjectPtr<UPrimitiveComponent>>& OutProps,
                                bool bUseTransformGroundZ,
                                float MaxDrawDistanceCm)
{
    if (!Owner || !Parent || !Asset || Transforms.IsEmpty()) return 0;

    const FBox LocalBox = Asset->GetBoundingBox();
    if (!LocalBox.IsValid) return 0;
    const FVector LocalCenter = LocalBox.GetCenter();
    const FVector LocalExtent = FVector::Max(LocalBox.GetExtent(), FVector(6.0, 6.0, 6.0));

    int32 Spawned = 0;
    for (int32 I = 0; I < Transforms.Num(); ++I)
    {
        const FTransform& Tx = Transforms[I];
        const FVector Scale = Tx.GetScale3D();
        const FVector ScaledExtent(
            FMath::Max(6.0, LocalExtent.X * FMath::Abs(Scale.X)),
            FMath::Max(6.0, LocalExtent.Y * FMath::Abs(Scale.Y)),
            FMath::Max(6.0, LocalExtent.Z * FMath::Abs(Scale.Z)));
        FVector WorldCenter = Tx.TransformPosition(LocalCenter);
        const double GroundTopCm = bUseTransformGroundZ
            ? Tx.GetLocation().Z
            : (TourCircuit::GetSilverstoneElevation().GroundElevationCm(WorldCenter.X, WorldCenter.Y) - 5.0);
        const double MinCenterZ = GroundTopCm + 0.5 + ScaledExtent.Z;
        const double LiftZ = FMath::Max(0.0, MinCenterZ - WorldCenter.Z);
        WorldCenter.Z += LiftZ;

        const FName RootName(*FString::Printf(TEXT("%s_%d"), NamePrefix, I));
        UBoxComponent* Collider = NewObject<UBoxComponent>(Owner, RootName);
        Collider->SetMobility(EComponentMobility::Movable);
        Collider->SetupAttachment(Parent);
        Collider->SetWorldLocationAndRotation(WorldCenter, Tx.GetRotation());
        Collider->InitBoxExtent(ScaledExtent);
        Collider->SetCollisionProfileName(TEXT("PhysicsActor"));
        Collider->SetCollisionResponseToChannel(ECC_Camera, ECR_Ignore);
        Collider->SetGenerateOverlapEvents(false);
        Collider->SetCanEverAffectNavigation(false);
        Collider->ComponentTags.Add(TagKnockableProp);
        if (PhysMat) Collider->SetPhysMaterialOverride(PhysMat);
        Collider->SetMassOverrideInKg(NAME_None, MassKg, true);
        Collider->SetLinearDamping(0.45f);
        Collider->SetAngularDamping(0.55f);
        Collider->BodyInstance.SetMaxDepenetrationVelocity(200.f);
        Collider->SetSimulatePhysics(true);
        Collider->RegisterComponent();
        Collider->PutRigidBodyToSleep();

        const FName VisName(*FString::Printf(TEXT("%sMesh_%d"), NamePrefix, I));
        UStaticMeshComponent* Visual = NewObject<UStaticMeshComponent>(Owner, VisName);
        Visual->SetMobility(EComponentMobility::Movable);
        Visual->SetupAttachment(Collider);
        Visual->SetRelativeLocation(-LocalCenter * Scale);
        Visual->SetRelativeScale3D(Scale);
        Visual->SetStaticMesh(Asset);
        Visual->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Visual->SetGenerateOverlapEvents(false);
        Visual->SetCanEverAffectNavigation(false);
        // Item 295 (T1.5): Keep movable knockable prop visuals out of dynamic VSM/HWRT/SDF
        // caches and cull at MaxDrawDistanceCm (default 450 m; 850 m for long-straight brake boards)
        // without altering rigid-body collider physics.
        const float EffectiveMaxDrawDistanceCm = FMath::Max(0.0f, MaxDrawDistanceCm);
        Visual->SetCastShadow(false);
        Visual->bVisibleInRayTracing = false;
        Visual->bAffectDistanceFieldLighting = false;
        Visual->LDMaxDrawDistance = EffectiveMaxDrawDistanceCm;
        Visual->SetCachedMaxDrawDistance(EffectiveMaxDrawDistanceCm);
        Visual->RegisterComponent();

        OutProps.Add(Collider);
        ++Spawned;
    }
    return Spawned;
}
}
