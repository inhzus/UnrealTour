#include "CircuitScenery.h"
#include "CircuitCollisions.h"
#include "CircuitElevation.h"
#include "CircuitVerge.h"
#include "TourTrack.h"
#include "TourTrackLiveSignals.h"
#include "TourTrackSceneryCommon.h"
#include "Async/ParallelFor.h"
#include "Components/HierarchicalInstancedStaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "StaticMeshResources.h"

namespace TourCircuit
{
namespace
{
// P1.1-C2: 1 cm disable distance locks static Silverstone Nanite ISMs onto UE's 100% fixed-function raster path.
constexpr int32 SilverstoneFixedFunctionNaniteWpoDisableDistanceCm = TrackFixedFunctionNaniteWpoDisableDistanceCm;

// Compute tight vertex AABB from LOD0 PositionVertexBuffer when available so Nanite cluster
// bounding-box padding never inflates GroundMask footprints or TyreStackCollision radii (0.000 cm parity).
FBox ComputeExactStaticMeshLocalBounds(const UStaticMesh* Asset)
{
    if (!Asset)
    {
        return FBox(FVector(-150., -150., 0.), FVector(150., 150., 300.));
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

struct FRoadside
{
    // Wave 2 Hybrid C+B Silverstone UK Parkland Nanite Foliage:
    // - Near (<= 72 m, shadow-casting): Dual-Layer Hybrid Hero Oak/Beech/Birch/Spruce (MI_Silverstone_Hybrid*)
    // - Mid (72..135 m, shadowless): Dual-Layer Hybrid Hero Oak/Beech/Birch/Spruce
    // - Far (> 135 m, 100% opaque fixed-function Nanite): 4-Tree Fused Far Groves (retires SM_FarCrown_*!)
    // - Multi-Story Understory (<= 64 m, bCastShadow=false, cull 180..280 m): SM_HybridEdgeSapling
    TArray<FTransform> Firs, BeechesBroad, BeechesTall, OaksSpread, OaksTall, OaksVeteran, BirchesTall, BirchesSpread;
    TArray<FTransform> Shrubs, EdgeSaplings, Ledges, Folds;
    TArray<FTransform> MidFirs, MidBeechesBroad, MidBeechesTall, MidOaksSpread, MidOaksTall, MidOaksVeteran, MidBirchesTall, MidBirchesSpread;
    TArray<FTransform> FarGroveOak, FarGroveBeech, FarGroveSpruce, HybridSkylineWalls;
    TSet<FIntPoint> FarGroveCells;
    // Trackside props & farmland bales
    TArray<FTransform> TyreStacks, Cones, Extinguishers, HayRound, HaySquare;
    // True-3D Silverstone infield & venue architecture (Blender-crafted Nanite meshes)
    TArray<FTransform> Pavilions, TeamGarages, Transporters, Tents;
    TArray<FTransform> TimingTowers, BigScreens, Stands, MarshalPosts, LightMasts;
    // P1.2 FIA Silverstone trackside micro-furniture & P1.3 3D British hedgerows
    TArray<FTransform> BrakeBoards150, BrakeBoards100, BrakeBoards50;
    TArray<FTransform> TyreConveyorBelts, MarshalLEDPanels, PitWallStands;
    TArray<float> MarshalLEDPanelStationsM;
    TArray<FTransform> PitSpeedSigns, PitExitLights, FiaTimingTowers, StartLightPods, ArmcoPosts, DrainageGrates;
    TArray<FTransform> Hedgerows, ApexMarkers;
    // Wave 2A FIA non-trademarked trackside Armco sponsor boards (4 rotating strips)
    TArray<FTransform> SponsorUnrealTour, SponsorGPSeries, SponsorChrono, SponsorSilverstone;
    // Wave 2B Curated Sketchfab CC-BY operational recovery vehicles & paddock tyre racks
    TArray<FTransform> RecoveryTelehandlers, RecoveryFlatbeds, MedicalVans, TyreRacks;
    // Track 1.0 Wave 2 TrackArchKit Silverstone architectural & crowd upgrades (pure visual, NoCollision)
    TArray<FTransform> HiltonBalconies, WingGarageBays, PitWallShelters, ArchGrandstandBays, SpectatorClusters;
    // Track 1.1 Wave 1: Zero-shadow secondary grandstands (Stowe, Abbey Far, Brooklands, Club)
    TArray<FTransform> SecondaryGrandstandBays;
    // Track 3.2A Silverstone parity: 3D non-colliding W-Beam Armco ISMs aligned cleanly to L35 curves
    TArray<FTransform> SilverstoneArmcoWBeams;
    // Track 1.0 Wave 3 / Track 1.1 Wave 1 FIA safety/broadcast/micro-geometry kit & clustered understory (NoCollision)
    FWave3TrackDetails Wave3;
    FRandomStream Variation{8349};

    // Species: 0 beech, 1 English oak (hero spreading crown), 2 old oak, 3 silver birch.
    void Plant(const FVector& Root, double Height, bool Pine, int32 Species = 0, bool bFar = false, bool bMid = false)
    {
        const bool Bush = Height < 350.;
        const double Scale = Bush ? FMath::Clamp(Height / 175., 0.72, 1.38) : (Height / 1000.);
        const double Width = Scale * Variation.FRandRange(.88, 1.18);
        const FRotator Rotation(Variation.FRandRange(-1.8, 1.8), Variation.FRandRange(-180., 180.), Variation.FRandRange(-1.8, 1.8));
        if (Bush)
        {
            Shrubs.Emplace(Rotation, Root, FVector(Width, Width, Scale));
            return;
        }
        if (bFar)
        {
            // Thin 4-tree fused opaque Far Groves (~18 m footprint) onto 26 m cells so groves never double-stack
            const FIntPoint GCell(FMath::FloorToInt(Root.X / 2600.), FMath::FloorToInt(Root.Y / 2600.));
            if (FarGroveCells.Contains(GCell)) return;
            FarGroveCells.Add(GCell);
            const double GroveZ = Height / 1150.;
            const double GroveXY = GroveZ * Variation.FRandRange(0.92, 1.16);
            const FTransform GroveXf(FRotator(0., Variation.FRandRange(-180., 180.), 0.),
                                     Root - FVector(0., 0., 35.), FVector(GroveXY, GroveXY, GroveZ));
            if (Pine) FarGroveSpruce.Add(GroveXf);
            else if (Species == 1 || Species == 2) FarGroveOak.Add(GroveXf);
            else FarGroveBeech.Add(GroveXf);
            return;
        }
        const FTransform TreeXf(Rotation, Root - FVector(0., 0., 30.), FVector(Width, Width, Scale));
        const float VarRoll = Variation.FRand();
        if (bMid)
        {
            if (Pine) MidFirs.Add(TreeXf);
            else if (Species == 3) (VarRoll < 0.52f ? MidBirchesTall : MidBirchesSpread).Add(TreeXf);
            else if (Species == 1 || Species == 2)
            {
                if (VarRoll < 0.40f) MidOaksSpread.Add(TreeXf);
                else if (VarRoll < 0.72f) MidOaksTall.Add(TreeXf);
                else MidOaksVeteran.Add(TreeXf);
            }
            else (VarRoll < 0.54f ? MidBeechesBroad : MidBeechesTall).Add(TreeXf);
            return;
        }
        if (Pine) Firs.Add(TreeXf);
        else if (Species == 3) (VarRoll < 0.52f ? BirchesTall : BirchesSpread).Add(TreeXf);
        else if (Species == 1 || Species == 2)
        {
            if (VarRoll < 0.40f) OaksSpread.Add(TreeXf);
            else if (VarRoll < 0.72f) OaksTall.Add(TreeXf);
            else OaksVeteran.Add(TreeXf);
        }
        else (VarRoll < 0.54f ? BeechesBroad : BeechesTall).Add(TreeXf);
    }

    // Mark all infield 3D architecture and trackside tyre stacks in FVenueGroundMask
    // before finalizing so MicroReliefCm stays 0 under buildings/stands/screens/posts
    // and 3D grass tufts never sprout through marshal posts, screens or structures.
    void MarkGroundMask(FVenueGroundMask& Mask) const
    {
        auto Mark = [&Mask](const TCHAR* Path, const TArray<FTransform>& Transforms, double PadCm)
        {
            if (Transforms.IsEmpty()) return;
            UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, Path);
            const FBox Bounds = Asset ? ComputeExactStaticMeshLocalBounds(Asset)
                                      : FBox(FVector(-150., -150., 0.), FVector(150., 150., 300.));
            Mask.MarkMeshInstances(Transforms, Bounds, FVenueGroundMask::FlagStructure, PadCm);
        };
        Mark(TEXT("/Game/Track/Infield/SM_InfieldPavilion.SM_InfieldPavilion"), Pavilions, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_TeamGarage.SM_TeamGarage"), TeamGarages, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_RaceTransporter.SM_RaceTransporter"), Transporters, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_HospitalityTent.SM_HospitalityTent"), Tents, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_TimingTower.SM_TimingTower"), TimingTowers, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_BigScreen.SM_BigScreen"), BigScreens, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_SpectatorStand.SM_SpectatorStand"), Stands, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_MarshalPost.SM_MarshalPost"), MarshalPosts, 80.0);
        Mark(TEXT("/Game/Track/Infield/SM_LightMast.SM_LightMast"), LightMasts, 80.0);
        Mark(TEXT("/Game/Track/SM_TyreStack.SM_TyreStack"), TyreStacks, 25.0);
        Mark(TEXT("/Game/Track/Furniture/SM_PitWallStand.SM_PitWallStand"), PitWallStands, 40.0);
        Mark(TEXT("/Game/Track/Furniture/SM_MarshalLEDPanel.SM_MarshalLEDPanel"), MarshalLEDPanels, 35.0);
        Mark(TEXT("/Game/Track/Props/SM_RecoveryTelehandler.SM_RecoveryTelehandler"), RecoveryTelehandlers, 90.0);
        Mark(TEXT("/Game/Track/Props/SM_RecoveryFlatbed.SM_RecoveryFlatbed"), RecoveryFlatbeds, 90.0);
        Mark(TEXT("/Game/Track/Props/SM_MedicalVan.SM_MedicalVan"), MedicalVans, 90.0);
        Mark(TEXT("/Game/Track/Props/SM_TyreRack.SM_TyreRack"), TyreRacks, 35.0);
        Mark(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_BRDCClubhouse.SM_ArchKit_Silverstone_BRDCClubhouse"), Wave3.SilverstoneBRDCClubhouse, 90.0);
        Mark(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_MaggottsStand.SM_ArchKit_Silverstone_MaggottsStand"), Wave3.SilverstoneMaggottsStands, 90.0);
    }

    void Publish(UProceduralMeshComponent* Parent, const FSceneryCollisionSink* CollisionSink) const
    {
        // Plain ISM + Static VSM shadow cache for Nanite meshes (Nanite performs
        // GPU cluster culling natively); HISM for non-Nanite props for cluster
        // frustum culling without disturbing visual range or silhouette.
        auto BatchNanite = [Parent](const TCHAR* Path, const TArray<FTransform>& Transforms,
                                    bool bCastShadow = true, int32 StartCullCm = 0, int32 EndCullCm = 0,
                                    bool bRayTracing = true, bool bAffectDF = true,
                                    UMaterialInterface* CoreMat = nullptr,
                                    UMaterialInterface* LeafMat = nullptr) -> UStaticMesh*
        {
            if (Transforms.IsEmpty() || !Parent || !Parent->GetOwner()) return LoadObject<UStaticMesh>(nullptr, Path);
            FStaticISMOptions Opts;
            Opts.bCastShadow = bCastShadow;
            Opts.StartCullCm = StartCullCm;
            Opts.EndCullCm = EndCullCm;
            Opts.bRayTracing = bRayTracing;
            Opts.bAffectDF = bAffectDF;
            Opts.CoreMatOverride = CoreMat;
            Opts.LeafMatOverride = LeafMat;
            Opts.WpoDisableDistanceCm = SilverstoneFixedFunctionNaniteWpoDisableDistanceCm;
            Opts.LogContext = TEXT("CircuitScenery");
            return PublishStaticNaniteISM(*Parent->GetOwner(), Parent, Path, Transforms, Opts);
        };

        auto BatchProp = [Parent](const TCHAR* Path, const TArray<FTransform>& Transforms,
                                  bool bCastShadow = true, int32 StartCullCm = 0, int32 EndCullCm = 0,
                                  bool bRayTracing = false, bool bAffectDF = false) -> UStaticMesh*
        {
            UStaticMesh* Asset = LoadObject<UStaticMesh>(nullptr, Path);
            if (!Asset || Transforms.IsEmpty()) return Asset;
            auto* Component = NewObject<UHierarchicalInstancedStaticMeshComponent>(Parent->GetOwner());
            Component->SetMobility(EComponentMobility::Static);
            Component->SetupAttachment(Parent);
            Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            Component->SetGenerateOverlapEvents(false);
            Component->SetCanEverAffectNavigation(false);
            Component->SetCastShadow(bCastShadow);
            Component->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
            Component->bVisibleInRayTracing = bRayTracing;
            Component->bAffectDistanceFieldLighting = bAffectDF;
            Component->bEvaluateWorldPositionOffset = false;
            Component->bWorldPositionOffsetWritesVelocity = false;
            Component->bEvaluateWorldPositionOffsetInRayTracing = false;
            Component->WorldPositionOffsetDisableDistance = SilverstoneFixedFunctionNaniteWpoDisableDistanceCm;
            Component->UpdateInitialEvaluateWorldPositionOffset();
            if (EndCullCm > 0) Component->SetCullDistances(StartCullCm, EndCullCm);
            Component->SetStaticMesh(Asset);
            Component->AddInstances(Transforms, false, false, false);
            Component->RegisterComponent();
            return Asset;
        };

        // Wave 2 Hybrid C+B Silverstone UK Parkland Nanite Foliage (0 legacy SM_FarCrown_* icosahedrons!):
        //   - Near (<= 72 m): shadow-casting Dual-Layer Hybrid Hero Oak/Beech/Birch/Spruce (MI_Silverstone_Hybrid*)
        //   - Mid (72..135 m): shadowless Dual-Layer Hybrid Hero Oak/Beech/Birch/Spruce
        //   - Far (> 135 m): 100% opaque 4-tree fused Far Groves & jagged Broadleaf Skyline Ribbon
        //   - Understory (<= 64 m): SM_HybridEdgeSapling (bCastShadow=false, 180..280 m cull) + SM_BotanicalShrub
        UMaterialInterface* UkOakCore   = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridOak_Core.MI_Silverstone_HybridOak_Core"));
        UMaterialInterface* UkOakLeaf   = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridOak_Leaf.MI_Silverstone_HybridOak_Leaf"));
        UMaterialInterface* UkOakFar    = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridOak_FarGrove.MI_Silverstone_HybridOak_FarGrove"));
        UMaterialInterface* UkBeechCore = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridBeech_Core.MI_Silverstone_HybridBeech_Core"));
        UMaterialInterface* UkBeechLeaf = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridBeech_Leaf.MI_Silverstone_HybridBeech_Leaf"));
        UMaterialInterface* UkBeechFar  = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridBeech_FarGrove.MI_Silverstone_HybridBeech_FarGrove"));
        UMaterialInterface* UkSapLeaf   = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Track/HybridFoliage/Materials/MI_Silverstone_HybridUnderstory_Leaf.MI_Silverstone_HybridUnderstory_Leaf"));

        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Tall.SM_HybridSpruce_Tall"),     Firs,          true,  0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"),     BeechesBroad,  true,  0, 0, false, false, UkBeechCore, UkBeechLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Tall.SM_HybridBeech_Tall"),       BeechesTall,   true,  0, 0, false, false, UkBeechCore, UkBeechLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Spread.SM_HybridOak_Spread"),       OaksSpread,    true,  0, 0, false, false, UkOakCore,   UkOakLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Tall.SM_HybridOak_Tall"),           OaksTall,      true,  0, 0, false, false, UkOakCore,   UkOakLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Veteran.SM_HybridOak_Veteran"),     OaksVeteran,   true,  0, 0, false, false, UkOakCore,   UkOakLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Tall.SM_HybridBirch_Tall"),       BirchesTall,   true,  0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Spread.SM_HybridBirch_Spread"),   BirchesSpread, true,  0, 0, false, false);

        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridSpruce_Tall.SM_HybridSpruce_Tall"),     MidFirs,          false, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Broad.SM_HybridBeech_Broad"),     MidBeechesBroad,  false, 0, 0, false, false, UkBeechCore, UkBeechLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBeech_Tall.SM_HybridBeech_Tall"),       MidBeechesTall,   false, 0, 0, false, false, UkBeechCore, UkBeechLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Spread.SM_HybridOak_Spread"),       MidOaksSpread,    false, 0, 0, false, false, UkOakCore,   UkOakLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Tall.SM_HybridOak_Tall"),           MidOaksTall,      false, 0, 0, false, false, UkOakCore,   UkOakLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridOak_Veteran.SM_HybridOak_Veteran"),     MidOaksVeteran,   false, 0, 0, false, false, UkOakCore,   UkOakLeaf);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Tall.SM_HybridBirch_Tall"),       MidBirchesTall,   false, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridBirch_Spread.SM_HybridBirch_Spread"),   MidBirchesSpread, false, 0, 0, false, false);

        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Oak.SM_HybridGrove_Oak"),         FarGroveOak,      false, 0, 0, false, false, UkOakFar);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Beech.SM_HybridGrove_Beech"),     FarGroveBeech,    false, 0, 0, false, false, UkBeechFar);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridGrove_Spruce.SM_HybridGrove_Spruce"),   FarGroveSpruce,   false, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridSkyline_BroadleafWall.SM_HybridSkyline_BroadleafWall"),
                    HybridSkylineWalls, false, 220000, 265000, false, false, UkOakFar);
        BatchNanite(TEXT("/Game/Track/HybridFoliage/SM_HybridEdgeSapling.SM_HybridEdgeSapling"),     EdgeSaplings,     false, 18000, 28000, false, false, nullptr, UkSapLeaf);
        BatchNanite(TEXT("/Game/Track/SM_BotanicalShrub.SM_BotanicalShrub"),                         Shrubs,           false, 70000, 95000, false, false);

        // Natural stone ledges & P1.1-C2 static non-knockable trackside/farmland props (Nanite ISM)
        BatchNanite(TEXT("/Game/Track/SM_SchistLedge.SM_SchistLedge"), Ledges, true, 100000, 120000, false, false);
        BatchNanite(TEXT("/Game/Track/SM_SchistFold.SM_SchistFold"), Folds, true, 100000, 120000, false, false);
        UStaticMesh* TyreMesh = BatchNanite(TEXT("/Game/Track/SM_TyreStack.SM_TyreStack"), TyreStacks, true, 100000, 120000, false, false);
        if (TyreMesh && CollisionSink && CollisionSink->TyreStacks && !TyreStacks.IsEmpty())
        {
            FBatch TyreCollision;
            TourTrackCollision::AppendTyreStackCollision(
                TyreCollision, TyreStacks, ComputeExactStaticMeshLocalBounds(TyreMesh));
            TyreCollision.Publish(CollisionSink->TyreStacks, true, 0);
            UE_LOG(LogTemp, Display, TEXT("TOUR tyre stack collision stacks=%d tris=%d"),
                   TyreStacks.Num(), TyreCollision.Indices.Num() / 3);
        }
        if (CollisionSink && CollisionSink->KnockableProps)
        {
            int32 SpawnedCones = 0, SpawnedExtinguishers = 0, SpawnedBrakeBoards = 0;
            if (UStaticMesh* ConeAsset = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_TrafficCone.SM_TrafficCone")))
                SpawnedCones = TourTrackCollision::SpawnKnockableStaticProps(
                    Parent->GetOwner(), Parent->GetAttachParent(), ConeAsset, Cones,
                    CollisionSink->KnockablePhysMat, 3.5f, TEXT("KnockableCone"), *CollisionSink->KnockableProps);
            if (UStaticMesh* ExtAsset = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_FireExtinguisher.SM_FireExtinguisher")))
                SpawnedExtinguishers = TourTrackCollision::SpawnKnockableStaticProps(
                    Parent->GetOwner(), Parent->GetAttachParent(), ExtAsset, Extinguishers,
                    CollisionSink->KnockablePhysMat, 9.0f, TEXT("KnockableExtinguisher"), *CollisionSink->KnockableProps);
            auto SpawnBoards = [&](const TCHAR* AssetPath, const TArray<FTransform>& Xforms, const TCHAR* Prefix)
            {
                if (Xforms.IsEmpty()) return;
                if (UStaticMesh* BoardAsset = LoadObject<UStaticMesh>(nullptr, AssetPath))
                    SpawnedBrakeBoards += TourTrackCollision::SpawnKnockableStaticProps(
                        Parent->GetOwner(), Parent->GetAttachParent(), BoardAsset, Xforms,
                        CollisionSink->KnockablePhysMat, 3.8f, Prefix, *CollisionSink->KnockableProps);
            };
            SpawnBoards(TEXT("/Game/Track/Furniture/SM_BrakeBoard_150.SM_BrakeBoard_150"), BrakeBoards150, TEXT("KnockableBrake150"));
            SpawnBoards(TEXT("/Game/Track/Furniture/SM_BrakeBoard_100.SM_BrakeBoard_100"), BrakeBoards100, TEXT("KnockableBrake100"));
            SpawnBoards(TEXT("/Game/Track/Furniture/SM_BrakeBoard_50.SM_BrakeBoard_50"), BrakeBoards50, TEXT("KnockableBrake50"));
            UE_LOG(LogTemp, Display, TEXT("TOUR knockable props cones=%d extinguishers=%d fiaBrakeBoards=%d"),
                   SpawnedCones, SpawnedExtinguishers, SpawnedBrakeBoards);
        }
        else
        {
            BatchProp(TEXT("/Game/Track/SM_TrafficCone.SM_TrafficCone"), Cones, false, 45000, 60000, false, false);
            BatchProp(TEXT("/Game/Track/SM_FireExtinguisher.SM_FireExtinguisher"), Extinguishers, false, 45000, 60000, false, false);
            BatchProp(TEXT("/Game/Track/Furniture/SM_BrakeBoard_150.SM_BrakeBoard_150"), BrakeBoards150, true, 65000, 90000, false, false);
            BatchProp(TEXT("/Game/Track/Furniture/SM_BrakeBoard_100.SM_BrakeBoard_100"), BrakeBoards100, true, 65000, 90000, false, false);
            BatchProp(TEXT("/Game/Track/Furniture/SM_BrakeBoard_50.SM_BrakeBoard_50"), BrakeBoards50, true, 65000, 90000, false, false);
        }
        BatchNanite(TEXT("/Game/Track/SM_HayBaleRound.SM_HayBaleRound"), HayRound, false, 115000, 140000, false, false);
        BatchNanite(TEXT("/Game/Track/SM_HayBaleSquare.SM_HayBaleSquare"), HaySquare, false, 115000, 140000, false, false);

        // Silverstone infield & venue 3D architecture (Nanite ISM + Static shadow cache).
        // Keep hero grandstands/buildings in HWRT/DF while excluding small infield props
        // (Transporters, Tents, MarshalPosts, LightMasts, PitWallStands) matching Spa parity.
        BatchNanite(TEXT("/Game/Track/Infield/SM_InfieldPavilion.SM_InfieldPavilion"), Pavilions, true, 0, 0, true, true);
        BatchNanite(TEXT("/Game/Track/Infield/SM_TeamGarage.SM_TeamGarage"), TeamGarages, true, 0, 0, true, true);
        BatchNanite(TEXT("/Game/Track/Infield/SM_RaceTransporter.SM_RaceTransporter"), Transporters, true, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/Infield/SM_HospitalityTent.SM_HospitalityTent"), Tents, true, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/Infield/SM_TimingTower.SM_TimingTower"), TimingTowers, true, 0, 0, true, true);
        BatchNanite(TEXT("/Game/Track/Infield/SM_BigScreen.SM_BigScreen"), BigScreens, true, 0, 0, true, true);
        BatchNanite(TEXT("/Game/Track/Infield/SM_SpectatorStand.SM_SpectatorStand"), Stands, true, 0, 0, true, true);
        BatchNanite(TEXT("/Game/Track/Infield/SM_MarshalPost.SM_MarshalPost"), MarshalPosts, true, 115000, 130000, false, false);
        BatchNanite(TEXT("/Game/Track/Infield/SM_LightMast.SM_LightMast"), LightMasts, true, 0, 0, false, false);

        BatchProp(TEXT("/Game/Track/SM_TrafficCone.SM_TrafficCone"), ApexMarkers, false, 24000, 38000, false, false);
        // P1.2 FIA Silverstone micro-furniture (Nanite ISM batched, zero Chaos collision overhead)
        BatchNanite(TEXT("/Game/Track/Furniture/SM_TyreConveyorBelt.SM_TyreConveyorBelt"), TyreConveyorBelts, true, 90000, 120000, false, false);
        if (ATourTrack* TrackOwner = (Parent ? Cast<ATourTrack>(Parent->GetOwner()) : nullptr))
        {
            TourTrackLiveSignals::PublishDynamicMarshalPanelsISM(
                *TrackOwner, Parent,
                TEXT("/Game/Track/Furniture/SM_MarshalLEDPanel.SM_MarshalLEDPanel"),
                MarshalLEDPanels, MarshalLEDPanelStationsM, 90000, 120000, TEXT("SilverstoneScenery"));
            TourTrackLiveSignals::PublishDynamicPitExitLightsISM(
                *TrackOwner, Parent, PitExitLights, 85000, 120000, TEXT("SilverstoneScenery"));
            TourTrackLiveSignals::PublishDynamicTimingTowersISM(
                *TrackOwner, Parent, FiaTimingTowers, 0, 0, TEXT("SilverstoneScenery"));
        }
        else
        {
            BatchNanite(TEXT("/Game/Track/Furniture/SM_MarshalLEDPanel.SM_MarshalLEDPanel"), MarshalLEDPanels, true, 90000, 120000, false, false);
        }
        BatchNanite(TEXT("/Game/Track/Furniture/SM_PitWallStand.SM_PitWallStand"), PitWallStands, true, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_PitSpeedSign_80.SM_PitSpeedSign_80"), PitSpeedSigns, true, 70000, 95000, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_StartLightPod.SM_StartLightPod"), StartLightPods, true, 0, 0, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_ArmcoPostReflector.SM_ArmcoPostReflector"), ArmcoPosts, false, 45000, 68000, false, false);
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Monza_ArmcoWBeam.SM_ArchKit_Monza_ArmcoWBeam"),
                    SilverstoneArmcoWBeams, false, TrackCullBounds::ArmcoWBeamStartCm, TrackCullBounds::ArmcoWBeamEndCm, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_DrainageGrate.SM_DrainageGrate"), DrainageGrates, false, 24000, 38000, false, false);
        // P1.3 Outfield 3D British countryside hedgerows along Voronoi pasture borders (Nanite ISM, zero shadow cost)
        BatchNanite(TEXT("/Game/Track/Furniture/SM_HedgerowStrip.SM_HedgerowStrip"), Hedgerows, false, 160000, 240000, false, false);
        // Wave 2A FIA Trackside Non-Trademarked Armco Sponsor Boards (Nanite ISM, zero collision)
        BatchNanite(TEXT("/Game/Track/Furniture/SM_SponsorBoard_UnrealTour.SM_SponsorBoard_UnrealTour"),   SponsorUnrealTour,  true, 95000, 140000, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_SponsorBoard_GPSeries.SM_SponsorBoard_GPSeries"),       SponsorGPSeries,    true, 95000, 140000, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_SponsorBoard_Chrono.SM_SponsorBoard_Chrono"),           SponsorChrono,      true, 95000, 140000, false, false);
        BatchNanite(TEXT("/Game/Track/Furniture/SM_SponsorBoard_Silverstone.SM_SponsorBoard_Silverstone"), SponsorSilverstone, true, 95000, 140000, false, false);
        // Wave 2B Curated Sketchfab CC-BY Recovery Telehandlers, Flatbeds, FIA Medical Vans & Tyre Racks (Nanite ISM, NoCollision)
        BatchNanite(TEXT("/Game/Track/Props/SM_RecoveryTelehandler.SM_RecoveryTelehandler"), RecoveryTelehandlers, true,  65000, 95000, false, false);
        BatchNanite(TEXT("/Game/Track/Props/SM_RecoveryFlatbed.SM_RecoveryFlatbed"),         RecoveryFlatbeds,     true,  65000, 95000, false, false);
        BatchNanite(TEXT("/Game/Track/Props/SM_MedicalVan.SM_MedicalVan"),                   MedicalVans,          true,  65000, 95000, false, false);
        BatchNanite(TEXT("/Game/Track/Props/SM_TyreRack.SM_TyreRack"),                       TyreRacks,            false, 42000, 65000, false, false);

        // Track 1.0 Wave 2 TrackArchKit Silverstone upgrades: Hilton 3D balconies, The Wing open garages,
        // L50 beveled Pit Wall command shelters, L16/L46 individual-seat grandstand inserts & zero-shadow spectators!
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_HiltonBalcony.SM_ArchKit_Silverstone_HiltonBalcony"),       HiltonBalconies,    true,  0,     0,      false, true);
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_WingGarageBay.SM_ArchKit_Silverstone_WingGarageBay"),       WingGarageBays,     true,  0,     0,      false, true);
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_PitWallShelter.SM_ArchKit_Silverstone_PitWallShelter"),     PitWallShelters,    true,  0,     0,      false, false);
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_GrandstandBay.SM_ArchKit_Silverstone_GrandstandBay"),       ArchGrandstandBays, true,  0,     0,      false, true);
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_GrandstandBay.SM_ArchKit_Silverstone_GrandstandBay"),       SecondaryGrandstandBays, false, 48000, 78000,  false, false);
        BatchNanite(TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Silverstone_SpectatorCluster.SM_ArchKit_Silverstone_SpectatorCluster"), SpectatorClusters,  false, 55000, 88000,  false, false);

        // Track 1.0 Wave 3 FIA safety/broadcast kit, 3D recessed drainage grates, timing loops, gravel lips & zero-WPO understory!
        if (Parent && Parent->GetOwner())
        {
            PublishWave3TrackDetails(*Parent->GetOwner(), Parent, Wave3,
                TEXT("/Game/Track/ArchKit/Materials/MI_Understory_Silverstone.MI_Understory_Silverstone"),
                TEXT("SilverstoneScenery"));
        }

        UE_LOG(LogTemp, Display, TEXT("TOUR roadside3D hybrid spruce=%d+%d beech=%d+%d oak=%d+%d birch=%d+%d farGroves=%d(oak:%d beech:%d spruce:%d) skyline=%d edgeSaplings=%d shrub=%d hedgerows=%d sponsorBoards=%d"),
               Firs.Num(), MidFirs.Num(),
               BeechesBroad.Num() + BeechesTall.Num(), MidBeechesBroad.Num() + MidBeechesTall.Num(),
               OaksSpread.Num() + OaksTall.Num() + OaksVeteran.Num(), MidOaksSpread.Num() + MidOaksTall.Num() + MidOaksVeteran.Num(),
               BirchesTall.Num() + BirchesSpread.Num(), MidBirchesTall.Num() + MidBirchesSpread.Num(),
               FarGroveOak.Num() + FarGroveBeech.Num() + FarGroveSpruce.Num(),
               FarGroveOak.Num(), FarGroveBeech.Num(), FarGroveSpruce.Num(),
               HybridSkylineWalls.Num(), EdgeSaplings.Num(), Shrubs.Num(), Hedgerows.Num(),
               SponsorUnrealTour.Num() + SponsorGPSeries.Num() + SponsorChrono.Num() + SponsorSilverstone.Num());
        UE_LOG(LogTemp, Display, TEXT("TOUR fiaFurniture belts=%d ledPanels=%d pitStands=%d speedSigns=%d startPods=%d armcoPosts=%d grates=%d"),
               TyreConveyorBelts.Num(), MarshalLEDPanels.Num(), PitWallStands.Num(),
               PitSpeedSigns.Num(), StartLightPods.Num(), ArmcoPosts.Num(), DrainageGrates.Num());
        UE_LOG(LogTemp, Display, TEXT("TOUR infield3D pavilions=%d garages=%d transporters=%d tents=%d towers=%d screens=%d stands=%d marshals=%d masts=%d"),
               Pavilions.Num(), TeamGarages.Num(), Transporters.Num(), Tents.Num(),
               TimingTowers.Num(), BigScreens.Num(), Stands.Num(), MarshalPosts.Num(), LightMasts.Num());
    }
};

// Northamptonshire countryside + sculpted Silverstone infield parkland.
// Every point within 200 m of the surveyed track centreline stays strictly on the
// flat physics plane (FieldHeight = -5 cm) so gameplay surfaces & venue pads are untouched.
struct FCountryside
{
    const FLayout& Course;
    FBox2D Bounds;

    // 10 m (1000 cm) spatial LUTs for O(1) Inside() and Distance() across Silverstone & surrounding hills.
    static constexpr double LutStepCm = 1000.0;
    double InsideMinX = 0.0, InsideMinY = 0.0;
    int32 InsideNX = 0, InsideNY = 0;
    TArray<uint8> InsideLut; // 0=out, 1=in, 2=boundary (exact fallback)

    double DistMinX = -170000.0, DistMinY = -170000.0;
    int32 DistNX = 0, DistNY = 0;
    TArray<float> DistLutCm;

    explicit FCountryside(const FLayout& In) : Course(In)
    {
        FVector2D Lo(TNumericLimits<double>::Max(), TNumericLimits<double>::Max());
        FVector2D Hi(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
        for (const FVector& P : Course.Line)
        {
            Lo = FVector2D::Min(Lo, FVector2D(P.X, P.Y));
            Hi = FVector2D::Max(Hi, FVector2D(P.X, P.Y));
        }
        Bounds = FBox2D(Lo, Hi);

        // Build 10 m Inside LUT over circuit AABB (+20 m margin) in ParallelFor.
        InsideMinX = FMath::FloorToDouble((Lo.X - 2000.0) / LutStepCm) * LutStepCm;
        InsideMinY = FMath::FloorToDouble((Lo.Y - 2000.0) / LutStepCm) * LutStepCm;
        InsideNX = FMath::CeilToInt((Hi.X + 2000.0 - InsideMinX) / LutStepCm) + 1;
        InsideNY = FMath::CeilToInt((Hi.Y + 2000.0 - InsideMinY) / LutStepCm) + 1;
        InsideLut.SetNumUninitialized(InsideNX * InsideNY);
        ParallelFor(InsideNY, [this](int32 Iy)
        {
            const double Y0 = InsideMinY + Iy * LutStepCm;
            const double Y1 = Y0 + LutStepCm;
            for (int32 Ix = 0; Ix < InsideNX; ++Ix)
            {
                const double X0 = InsideMinX + Ix * LutStepCm;
                const double X1 = X0 + LutStepCm;
                const bool C00 = InsideExact(X0, Y0);
                const bool C10 = InsideExact(X1, Y0);
                const bool C01 = InsideExact(X0, Y1);
                const bool C11 = InsideExact(X1, Y1);
                InsideLut[Iy * InsideNX + Ix] = (C00 == C10 && C00 == C01 && C00 == C11) ? (C00 ? 1u : 0u) : 2u;
            }
        });
        for (int32 I = 0; I < Samples; ++I)
        {
            const int32 Cx = FMath::FloorToInt((Course.Line[I].X - InsideMinX) / LutStepCm);
            const int32 Cy = FMath::FloorToInt((Course.Line[I].Y - InsideMinY) / LutStepCm);
            for (int32 Dy = -1; Dy <= 1; ++Dy)
            {
                for (int32 Dx = -1; Dx <= 1; ++Dx)
                {
                    const int32 Ix = Cx + Dx, Iy = Cy + Dy;
                    if (Ix >= 0 && Ix < InsideNX && Iy >= 0 && Iy < InsideNY)
                        InsideLut[Iy * InsideNX + Ix] = 2u;
                }
            }
        }

        // Build 10 m Distance LUT over [-1700..+2600 m] x [-1700..+1700 m] in ParallelFor (~1.5 ms).
        constexpr double DistMaxX = 260000.0;
        constexpr double DistMaxY = 170000.0;
        DistNX = FMath::CeilToInt((DistMaxX - DistMinX) / LutStepCm) + 1;
        DistNY = FMath::CeilToInt((DistMaxY - DistMinY) / LutStepCm) + 1;
        DistLutCm.SetNumUninitialized(DistNX * DistNY);
        ParallelFor(DistNY, [this](int32 Iy)
        {
            const double Y = DistMinY + Iy * LutStepCm;
            float* Row = DistLutCm.GetData() + Iy * DistNX;
            for (int32 Ix = 0; Ix < DistNX; ++Ix)
            {
                const double X = DistMinX + Ix * LutStepCm;
                Row[Ix] = float(DistanceExact(X, Y));
            }
        });
    }

    bool InsideExact(double X, double Y) const
    {
        if (!Bounds.IsInside(FVector2D(X, Y))) return false;
        bool bIn = false;
        for (int32 I = 0, J = Samples - 1; I < Samples; J = I++)
        {
            const FVector& A = Course.Line[I];
            const FVector& B = Course.Line[J];
            if ((A.Y > Y) != (B.Y > Y) && X < (B.X - A.X) * (Y - A.Y) / (B.Y - A.Y) + A.X) bIn = !bIn;
        }
        return bIn;
    }

    bool Inside(double X, double Y) const
    {
        const int32 Ix = FMath::FloorToInt((X - InsideMinX) / LutStepCm);
        const int32 Iy = FMath::FloorToInt((Y - InsideMinY) / LutStepCm);
        if (Ix < 0 || Ix >= InsideNX || Iy < 0 || Iy >= InsideNY) return false;
        const uint8 State = InsideLut[Iy * InsideNX + Ix];
        return State == 2u ? InsideExact(X, Y) : (State == 1u);
    }

    double DistanceExact(double X, double Y) const
    {
        double Best = TNumericLimits<double>::Max();
        for (int32 I = 0; I < Samples; I += 4)
        {
            const double DX = X - Course.Line[I].X, DY = Y - Course.Line[I].Y;
            Best = FMath::Min(Best, DX * DX + DY * DY);
        }
        return FMath::Sqrt(Best);
    }

    double Distance(double X, double Y) const
    {
        const double Gx = (X - DistMinX) / LutStepCm;
        const double Gy = (Y - DistMinY) / LutStepCm;
        if (Gx >= 0.0 && Gx < double(DistNX - 1) && Gy >= 0.0 && Gy < double(DistNY - 1))
        {
            const int32 X0 = FMath::FloorToInt(Gx);
            const int32 Y0 = FMath::FloorToInt(Gy);
            const double Fx = Gx - X0;
            const double Fy = Gy - Y0;
            const int32 R0 = Y0 * DistNX + X0;
            const int32 R1 = R0 + DistNX;
            const double Top = double(DistLutCm[R0]) + (double(DistLutCm[R0 + 1]) - double(DistLutCm[R0])) * Fx;
            const double Bot = double(DistLutCm[R1]) + (double(DistLutCm[R1 + 1]) - double(DistLutCm[R1])) * Fx;
            return Top + (Bot - Top) * Fy;
        }
        return DistanceExact(X, Y);
    }

    // 1 = manicured Silverstone parkland turf, 0 = organic Northamptonshire countryside fields.
    double TurfFactor(double X, double Y, double Dist, bool bInside) const
    {
        if (bInside) return 1.;
        return 1. - FMath::SmoothStep(16000., 29000., Dist);
    }

    // Height above the flat physics plane (cm).
    double Rise(double X, double Y, double Dist, bool bInside) const
    {
        return CountrysideRiseCm(X, Y, Dist, bInside);
    }
};

// Non-linearly stretched coordinate mapping: dense 20 m cells across the entire
// Silverstone venue and surrounding 1.5 km, expanding smoothly to +/- 5.2 km horizon
// so the world never terminates in a flat cut-off edge while keeping triangle count lean.
double StretchCoord(double U, double Center, double InnerHalf, double OuterHalf)
{
    return TerrainStretchCoord(U, Center, InnerHalf, OuterHalf);
}

void Terrain(const FCountryside& Land, FBatch& Fields, const FVenueGroundMask* GroundMask,
             bool bHasNaniteNearTerrain, FBatch* OutTerrainCollision)
{
    constexpr int32 NX = TerrainGridNX;
    constexpr int32 NY = TerrainGridNY;
    TArray<double> XS, YS;
    XS.SetNumUninitialized(NX + 1);
    YS.SetNumUninitialized(NY + 1);
    for (int32 Ix = 0; Ix <= NX; ++Ix)
        XS[Ix] = StretchCoord(2. * Ix / NX - 1., SilverstoneTerrainCenterXCm,
                              SilverstoneTerrainInnerHalfXCm, SilverstoneTerrainOuterHalfXCm);
    for (int32 Iy = 0; Iy <= NY; ++Iy)
        YS[Iy] = StretchCoord(2. * Iy / NY - 1., SilverstoneTerrainCenterYCm,
                              SilverstoneTerrainInnerHalfYCm, SilverstoneTerrainOuterHalfYCm);

    TArray<double> Z, Mask, DetailY;
    Z.SetNumUninitialized((NX + 1) * (NY + 1));
    Mask.SetNumUninitialized((NX + 1) * (NY + 1));
    DetailY.SetNumUninitialized((NX + 1) * (NY + 1));
    ParallelFor(NY + 1, [&](int32 Iy)
    {
        for (int32 Ix = 0; Ix <= NX; ++Ix)
        {
            const double X = XS[Ix], Y = YS[Iy];
            const bool bIn = Land.Inside(X, Y);
            const double Dist = Land.Distance(X, Y);
            const int32 K = Iy * (NX + 1) + Ix;
            const double H = Land.Rise(X, Y, Dist, bIn);
            Z[K] = TerrainSurfaceZCm(X, Y, GroundMask, Dist, bIn);
            Mask[K] = Land.TurfFactor(X, Y, Dist, bIn);
            // Unified collision-free UV1.y encoding:
            //   +EdgeDirtFactor [0..+1] near trackside verges/borders (H == 0)
            //   -hillFactor     [-1..0] on distant outfield hills (Dist > 280 m, Dirt == 0)
            const double Dirt = (GroundMask && H < 1.) ? GroundMask->EdgeDirtFactor(X, Y) : 0.;
            const double Hill = bIn ? 0. : FMath::SmoothStep(1800., 6500., H);
            DetailY[K] = Dirt - Hill;
        }
    });

    // Track which coarse cells are rendered at 2.5 m by offline-cooked Nanite NearTerrain tiles
    // so FarTerrain omits those exact quads (zero overlap, zero Z-fighting).
    TArray<uint8> NearCells;
    NearCells.SetNumZeroed(NX * NY);
    if (bHasNaniteNearTerrain || OutTerrainCollision)
    {
        ParallelFor(NY, [&](int32 Iy)
        {
            const double Cy = 0.5 * (YS[Iy] + YS[Iy + 1]);
            for (int32 Ix = 0; Ix < NX; ++Ix)
            {
                const double Cx = 0.5 * (XS[Ix] + XS[Ix + 1]);
                const double D = Land.Distance(Cx, Cy);
                if (D <= NearTerrainCorridorCm)
                    NearCells[Iy * NX + Ix] = (D <= 3200.0) ? 3u : ((D <= 5600.0) ? 2u : 1u);
            }
        });
    }

    const int32 Base = Fields.Points.Num();
    const int32 Total = (NX + 1) * (NY + 1);
    Fields.Points.Reserve(Base + Total);
    Fields.Normals.Reserve(Base + Total);
    Fields.Tangents.Reserve(Base + Total);
    Fields.Colors.Reserve(Base + Total);
    Fields.UVs.Reserve(Base + Total);
    Fields.UV1.Reserve(Base + Total);
    for (int32 Iy = 0; Iy <= NY; ++Iy)
    {
        for (int32 Ix = 0; Ix <= NX; ++Ix)
        {
            const int32 K = Iy * (NX + 1) + Ix;
            const double X = XS[Ix], Y = YS[Iy];
            const int32 IxL = FMath::Max(Ix - 1, 0), IxR = FMath::Min(Ix + 1, NX);
            const int32 IyD = FMath::Max(Iy - 1, 0), IyU = FMath::Min(Iy + 1, NY);
            const double DX = FMath::Max(1., XS[IxR] - XS[IxL]);
            const double DY = FMath::Max(1., YS[IyU] - YS[IyD]);
            const double XL = Z[Iy * (NX + 1) + IxL], XR = Z[Iy * (NX + 1) + IxR];
            const double YD = Z[IyD * (NX + 1) + Ix], YU = Z[IyU * (NX + 1) + Ix];
            const FVector N = FVector(-(XR - XL) / DX, -(YU - YD) / DY, 1.).GetSafeNormal();
            const FVector2D XY(X, Y);
            const double Tone = 1. + .08 * FMath::PerlinNoise2D(XY / 9100.) + .04 * FMath::PerlinNoise2D(XY / 2900. + 5.3);
            Fields.Points.Emplace(X, Y, Z[K]);
            Fields.Normals.Add(N);
            Fields.Tangents.Emplace(FVector::ForwardVector, false);
            Fields.Colors.Add((Turf * float(Tone)).ToFColor(false));
            Fields.UVs.Emplace(X * .01, Y * .01);
            Fields.UV1.Emplace(Mask[K], DetailY[K]);
            if (Ix > 0 && Iy > 0)
            {
                if (bHasNaniteNearTerrain && NearCells[(Iy - 1) * NX + (Ix - 1)] != 0u)
                    continue;
                const int32 A = Base + K - (NX + 1) - 1;
                const int32 B = Base + K - (NX + 1);
                const int32 C = Base + K;
                const int32 D = Base + K - 1;
                Fields.Indices.Append({A, C, B, A, D, C});
            }
        }
    }

    // Build hidden off-track 3D terrain collision mesh covering the racing corridor
    // (~4.8 m resolution within 52 m of centerline for drainage ditches & verges, ~20 m out to 135 m).
    if (OutTerrainCollision)
    {
        for (int32 Iy = 0; Iy < NY; ++Iy)
        {
            const double Y0 = YS[Iy], Y1 = YS[Iy + 1];
            for (int32 Ix = 0; Ix < NX; ++Ix)
            {
                const uint8 Tier = NearCells[Iy * NX + Ix];
                if (Tier == 0u) continue;
                const double X0 = XS[Ix], X1 = XS[Ix + 1];
                const int32 Sub = (Tier == 3u) ? 6 : ((Tier == 2u) ? 3 : 1);
                const int32 ColBase = OutTerrainCollision->Points.Num();
                const int32 Stride = Sub + 1;
                for (int32 Sy = 0; Sy <= Sub; ++Sy)
                {
                    const double Fy = double(Sy) / double(Sub);
                    const double Py = FMath::Lerp(Y0, Y1, Fy);
                    for (int32 Sx = 0; Sx <= Sub; ++Sx)
                    {
                        const double Fx = double(Sx) / double(Sub);
                        const double Px = FMath::Lerp(X0, X1, Fx);
                        const bool bIn = Land.Inside(Px, Py);
                        const double Dist = Land.Distance(Px, Py);
                        const double Pz = TerrainSurfaceZCm(Px, Py, GroundMask, Dist, bIn);
                        OutTerrainCollision->Points.Emplace(Px, Py, Pz);
                        OutTerrainCollision->Normals.Add(FVector::UpVector);
                        OutTerrainCollision->Tangents.Emplace(FVector::ForwardVector, false);
                        OutTerrainCollision->Colors.Add(FColor::White);
                        OutTerrainCollision->UVs.Emplace(Px * 0.01, Py * 0.01);
                    }
                }
                for (int32 Sy = 0; Sy < Sub; ++Sy)
                {
                    for (int32 Sx = 0; Sx < Sub; ++Sx)
                    {
                        const int32 A = ColBase + Sy * Stride + Sx;
                        const int32 B = A + 1;
                        const int32 C = A + Stride + 1;
                        const int32 D = A + Stride;
                        OutTerrainCollision->Indices.Append({A, C, B, A, D, C});
                    }
                }
            }
        }
    }
}

// Helper to emit a UV-mapped visual quad onto the infield paving batch,
// automatically subdivided to <= 20 m cells so large aprons & runways drape smoothly
// over the 3D Silverstone elevation with zero floating or terrain poke-through.
void AddPavedQuad(FBatch& Batch, const FVector& Center, double Length, double Width,
                  double YawDeg, double ZOffset, const FLinearColor& Color)
{
    const FElevationSampler& Elev = GetSilverstoneElevation();
    const double Rad = FMath::DegreesToRadians(YawDeg);
    const FVector Fwd(FMath::Cos(Rad), FMath::Sin(Rad), 0.);
    const FVector Right(-Fwd.Y, Fwd.X, 0.);
    const int32 SegL = FMath::Clamp(FMath::CeilToInt(Length / 2000.0), 1, 24);
    const int32 SegW = FMath::Clamp(FMath::CeilToInt(Width / 2000.0), 1, 16);
    const FColor Tint = Color.ToFColor(false);
    const int32 First = Batch.Points.Num();
    const int32 Stride = SegW + 1;
    for (int32 Il = 0; Il <= SegL; ++Il)
    {
        const double Fl = (double(Il) / double(SegL) - 0.5) * Length;
        for (int32 Iw = 0; Iw <= SegW; ++Iw)
        {
            const double Fw = (double(Iw) / double(SegW) - 0.5) * Width;
            const FVector P = Center + Fwd * Fl + Right * Fw;
            const double Z = Elev.GroundElevationCm(P.X, P.Y) + ZOffset;
            Batch.Points.Emplace(P.X, P.Y, Z);
            Batch.Normals.Add(FVector::UpVector);
            Batch.Tangents.Emplace(Fwd, false);
            Batch.Colors.Add(Tint);
            Batch.UVs.Emplace(P.X * 0.01, P.Y * 0.01);
            Batch.UV1.Emplace(0., 0.);
        }
    }
    for (int32 Il = 0; Il < SegL; ++Il)
    {
        for (int32 Iw = 0; Iw < SegW; ++Iw)
        {
            // Clockwise from above (UE front-facing upward normal): (Il,Iw) -> (Il,Iw+1) -> (Il+1,Iw+1) -> (Il+1,Iw)
            const int32 A = First + Il * Stride + Iw;
            const int32 D = First + Il * Stride + (Iw + 1);
            const int32 C = First + (Il + 1) * Stride + (Iw + 1);
            const int32 B = First + (Il + 1) * Stride + Iw;
            Batch.Indices.Append({A, D, C, A, C, B});
        }
    }
}

// Adds a smooth paved polyline road with crisp white edge markings (visual only).
void AddServiceRoad(FBatch& Batch, const TArray<FVector2D>& Waypoints, double Width,
                    double Z, const FLinearColor& AsphaltCol, bool bEdgeLines = true)
{
    const FLinearColor LineCol(0.76f, 0.77f, 0.74f, 1.f);
    for (int32 I = 0; I + 1 < Waypoints.Num(); ++I)
    {
        const FVector2D P0 = Waypoints[I], P1 = Waypoints[I + 1];
        const FVector2D D = P1 - P0;
        const double Len = D.Size();
        if (Len < 10.) continue;
        const double Yaw = FMath::RadiansToDegrees(FMath::Atan2(D.Y, D.X));
        const FVector Mid((P0.X + P1.X) * 0.5, (P0.Y + P1.Y) * 0.5, 0.);
        // Overlap corners slightly so bends stay seamless
        AddPavedQuad(Batch, Mid, Len + Width * 0.55, Width, Yaw, Z, AsphaltCol);
        if (bEdgeLines)
        {
            const FVector2D Right(-D.Y / Len, D.X / Len);
            for (double Side : {-1., 1.})
            {
                const FVector EdgeMid = Mid + FVector(Right.X, Right.Y, 0.) * (Side * (Width * 0.45));
                AddPavedQuad(Batch, EdgeMid, Len, 18., Yaw, Z + 0.35, LineCol);
            }
        }
    }
}

// Builds Silverstone's rich paved infield ground network:
// - International Wing Paddock hardstanding with transporter bays & marked Helipad
// - Historic WWII RAF Silverstone crossed airfield runways across the central infield
// - Infield perimeter service roads connecting Wing, Central Village & National Paddock
// All strictly inside verified open infield pockets (collision disabled, zero road overlap).
void BuildInfieldPaving(FBatch& Paving)
{
    const FLinearColor PaddockTarmac(0.068f, 0.071f, 0.077f, 1.f);
    const FLinearColor ServiceAsphalt(0.082f, 0.085f, 0.090f, 1.f);
    const FLinearColor HeritageConcrete(0.21f, 0.205f, 0.192f, 1.f);
    const FLinearColor ApronConcrete(0.165f, 0.168f, 0.172f, 1.f);
    const FLinearColor MarkingWhite(0.78f, 0.79f, 0.76f, 1.f);
    const FLinearColor HeliYellow(0.86f, 0.56f, 0.05f, 1.f);

    const double ZPad = FieldHeight + 1.8;   // -3.2 cm (strictly below drivable road 0 cm)
    const double ZRoad = FieldHeight + 2.3;  // -2.7 cm
    const double ZMark = FieldHeight + 2.7;  // -2.3 cm

    // 1) International Wing Paddock hardstanding apron (behind the Wing: X = -145..+195 m, Y = +8..+82 m)
    AddPavedQuad(Paving, FVector(2500., 4500., 0.), 34000., 7400., 0., ZPad, PaddockTarmac);
    // Lighter concrete hospitality promenade strip along the center of the Wing Paddock
    AddPavedQuad(Paving, FVector(2000., 4900., 0.), 30000., 1600., 0., ZPad + 0.3, ApronConcrete);
    // Crisp transporter parking bay stall dividers in the Wing Paddock
    for (int32 I = -6; I <= 6; ++I)
    {
        const double BX = I * 2200.;
        AddPavedQuad(Paving, FVector(BX, 2300., 0.), 18., 1750., 0., ZMark, MarkingWhite);
        AddPavedQuad(Paving, FVector(BX, 7100., 0.), 18., 1550., 0., ZMark, MarkingWhite);
    }
    // Silverstone Helipad at East end of Wing Paddock (X = +165 m, Y = +52 m)
    const FVector HeliCenter(16500., 5200., 0.);
    AddPavedQuad(Paving, HeliCenter, 2600., 2600., 0., ZPad + 0.35, ApronConcrete);
    // Octagonal yellow helipad ring + crisp white 'H'
    for (int32 S = 0; S < 16; ++S)
    {
        const double A = S * Tau / 16.;
        const FVector P = HeliCenter + FVector(FMath::Cos(A) * 950., FMath::Sin(A) * 950., 0.);
        AddPavedQuad(Paving, P, 410., 68., FMath::RadiansToDegrees(A) + 90., ZMark + 0.1, HeliYellow);
    }
    AddPavedQuad(Paving, HeliCenter + FVector(-260., 0., 0.), 95., 760., 0., ZMark + 0.1, MarkingWhite);
    AddPavedQuad(Paving, HeliCenter + FVector( 260., 0., 0.), 95., 760., 0., ZMark + 0.1, MarkingWhite);
    AddPavedQuad(Paving, HeliCenter, 560., 95., 0., ZMark + 0.1, MarkingWhite);

    // 2) Historic WWII RAF Silverstone crossed airfield runways in the central infield
    // Runway 06/24 & 12/30 positioned strictly inside the clear central infield pocket.
    AddPavedQuad(Paving, FVector(5000., 25000., 0.), 31000., 2400., -24., ZPad, HeritageConcrete);
    for (int32 D = -13000; D <= 13000; D += 2400)
    {
        const double Rad = FMath::DegreesToRadians(-24.);
        const FVector P(5000. + FMath::Cos(Rad) * D, 25000. + FMath::Sin(Rad) * D, 0.);
        AddPavedQuad(Paving, P, 1050., 50., -24., ZMark, MarkingWhite * 0.72f);
    }
    AddPavedQuad(Paving, FVector(6500., 25500., 0.), 29000., 2150., 36., ZPad + 0.15, HeritageConcrete * 0.94f);
    for (int32 D = -12000; D <= 12000; D += 2400)
    {
        const double Rad = FMath::DegreesToRadians(36.);
        const FVector P(6500. + FMath::Cos(Rad) * D, 25500. + FMath::Sin(Rad) * D, 0.);
        AddPavedQuad(Paving, P, 950., 46., 36., ZMark, MarkingWhite * 0.68f);
    }
    // Central Motorsport Village hardstanding pad around the Experience / Media pavilions
    AddPavedQuad(Paving, FVector(5500., 22500., 0.), 16000., 9000., 0., ZPad + 0.25, PaddockTarmac);

    // 3) Heritage National Paddock apron (Upper-right infield: X = +900..+1070 m, Y = -265..-10 m)
    AddPavedQuad(Paving, FVector(98500., -14000., 0.), 16500., 24500., 0., ZPad, PaddockTarmac);
    AddPavedQuad(Paving, FVector(98500., -14000., 0.), 1500., 23500., 0., ZPad + 0.3, ApronConcrete);
    for (int32 I = -4; I <= 4; ++I)
    {
        const double BY = -14000. + I * 2200.;
        AddPavedQuad(Paving, FVector(93500., BY, 0.), 1800., 18., 0., ZMark, MarkingWhite);
    }

    // 4) Infield perimeter service roads connecting the Wing Paddock, Central Village & Hangar Stands
    const TArray<FVector2D> CentralLoop = {
        {-13000.,  8200.}, {-14500., 17500.}, {-15500., 30500.}, {-14500., 42500.},
        { -2000., 43000.}, { 14000., 42000.}, { 31000., 39000.}, { 38000., 26500.},
        { 27500., 15500.}, { 19500.,  8200.}
    };
    AddServiceRoad(Paving, CentralLoop, 860., ZRoad, ServiceAsphalt, true);

    const TArray<FVector2D> NorthConnector = {
        {98500., -26200.}, {98500., -39000.}, {91000., -44000.}
    };
    AddServiceRoad(Paving, NorthConnector, 820., ZRoad, ServiceAsphalt, true);

    const TArray<FVector2D> SouthNationalAccess = {
        {98500., -1800.}, {98500., 6500.}, {91000., 11500.}
    };
    AddServiceRoad(Paving, SouthNationalAccess, 820., ZRoad, ServiceAsphalt, true);
}

// Populates Silverstone's infield & key venue landmarks with cohesive Blender-crafted
// true-3D Nanite architecture (pavilions, garages, team transporters, hospitality marquees,
// timing towers, trackside big screens, covered grandstands, marshal posts, floodlight masts).
void PopulateInfieldArchitecture(FRoadside& Props, const FCountryside& Land, const FLayout& Course)
{
    const FElevationSampler& Elev = GetSilverstoneElevation();
    auto GroundZ = [&](double X, double Y)
    {
        const bool bIn = Land.Inside(X, Y);
        const double Dist = Land.Distance(X, Y);
        return Elev.GroundElevationCm(X, Y) + FieldHeight + Land.Rise(X, Y, Dist, bIn) - 2.;
    };
    auto Place = [&](TArray<FTransform>& List, double X, double Y, double YawDeg, double Scale = 1.0)
    {
        List.Emplace(FRotator(0., YawDeg, 0.), FVector(X, Y, GroundZ(X, Y)), FVector(Scale, Scale, Scale));
    };

    // --- 1. International Wing Paddock (X = -145..+195 m, Y = +8..+82 m) ---
    // Track 1.1 Wave 1: Modular 2-story FIA Team Hospitality & Logistics Units (Wing & National Paddocks)
    Place(Props.Wave3.PaddockHospitalityA,  -8500., 4600., 180., 1.0);
    Place(Props.Wave3.PaddockHospitalityB,  -2000., 4600., 180., 1.0);
    Place(Props.Wave3.PaddockHospitalityA,   5000., 4600., 180., 1.0);
    Place(Props.Wave3.PaddockHospitalityB,  11200., 4600., 180., 1.0);
    Place(Props.Wave3.PaddockHospitalityA,  98500., -18000., -90., 1.0);
    Place(Props.Wave3.PaddockHospitalityB,  98500., -10000., -90., 1.0);

    // Track 1.1 Wave 1: Perimeter British RAF Airfield Hangars & Distant Opaque Horizon Tree Belts
    // Breaks up the flat airfield horizon beyond Hamilton Straight, Abbey, Hangar Straight & Stowe
    // (strictly NoCollision, bCastShadow=false, bVisibleInRayTracing=false, bAffectDF=false!)
    Place(Props.Wave3.SkylineAirfieldHangars,  48000., -36000.,  -15., 1.15); // Beyond Hamilton / Abbey straight
    Place(Props.Wave3.SkylineAirfieldHangars,  62000., -32000.,  -28., 1.10); // Abbey-Brooklands perimeter hangar
    Place(Props.Wave3.SkylineAirfieldHangars, -62000.,  42000.,   62., 1.15); // Outer Stowe / Vale airfield hangar
    Place(Props.Wave3.SkylineAirfieldHangars,  28000.,  82000.,  172., 1.20); // South airfield perimeter hangar
    {
        // Opaque distant treeline horizon ring (R = 320..620 m outside venue perimeter, zero shadow/RT/DF)
        const FVector2D VenueCtr(45000.0, 0.0);
        constexpr int32 NumHorizonWalls = 48;
        for (int32 Hi = 0; Hi < NumHorizonWalls; ++Hi)
        {
            const double Ang = double(Hi) * (UE_DOUBLE_TWO_PI / double(NumHorizonWalls));
            const double Rad = (Hi % 2 == 0) ? 148000.0 : 172000.0;
            const double HX = VenueCtr.X + FMath::Cos(Ang) * Rad;
            const double HY = VenueCtr.Y + FMath::Sin(Ang) * Rad;
            if (Land.Inside(HX, HY) || Land.Distance(HX, HY) < 28000.0) continue;
            const double HZ = GroundZ(HX, HY) - 30.0;
            const double HYaw = FMath::RadiansToDegrees(Ang) + 90.0;
            const double HS = 1.35 + 0.35 * double(Hi % 3);
            // Wave 2 Hybrid C+B: Leaf-textured opaque broadleaf skyline ribbon (retires legacy SM_ArchKit_Skyline_BroadleafTreeWall!)
            Props.HybridSkylineWalls.Emplace(FRotator(0.0, HYaw, 0.0), FVector(HX, HY, HZ - 40.0), FVector(HS, 1.10, 1.12 + 0.14 * double(Hi % 2)));
        }
        // Track 2.0-C Wave 1: Calibrated far-distance culling for Silverstone perimeter horizon walls
        // (max slant distance from 05-overview camera is ~2.54 km and all driving sightlines <= 2.15 km,
        // so 2.20-2.65 km preserves zero overview/driving horizon holes while culling far opposite-airfield walls).
        Props.Wave3.SkylineFarTreeWallStartCullCm = 220000;
        Props.Wave3.SkylineFarTreeWallEndCullCm = 265000;

        // Track 3.0 Wave 3: Silverstone Park modern motorsport technology campus skyline clusters outside Abbey/Stowe
        Place(Props.Wave3.SkylineTechParks, -56000., -26000.,  -32., 1.15);
        Place(Props.Wave3.SkylineTechParks,  56000., -44000.,  -18., 1.10);
        Place(Props.Wave3.SkylineTechParks, -52000.,  64000.,  142., 1.15);
    }

    // Track 3.0 Wave 2: Silverstone Hero Landmarks (BRDC Clubhouse, Maggotts Curved Stands,
    // FIA Pedestrian Footbridges & Dusk Stadium Floodlight Masts — 0 dynamic lights!)
    {
        auto PlaceAlongCourse = [&](double StationM, int32 Side, double BackWallCm, double ExtraYawDeg, TArray<FTransform>& Dest)
        {
            const int32 K = Course.Sample(StationM * 100.0);
            const double Wall = Course.Wall(K, Side > 0 ? 1 : 0);
            const FVector Pos = Course.Offset(K, double(Side) * (Wall + BackWallCm), 0.0);
            const double Z = Elev.GroundElevationCm(Pos.X, Pos.Y) + FieldHeight - 10.0;
            const double Yaw = Course.Along(K).Rotation().Yaw + (Side > 0 ? 180.0 : 0.0) + ExtraYawDeg;
            Dest.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Pos.X, Pos.Y, Z), FVector::OneVector);
        };
        // Iconic BRDC Clubhouse overlooking Luffield / Woodcote complex
        PlaceAlongCourse(2290.0, +1, 2500.0, 0.0, Props.Wave3.SilverstoneBRDCClubhouse);
        // Modern curved-canopy British grandstands at Copse & Maggotts/Becketts
        PlaceAlongCourse(2940.0, -1, 2400.0, 0.0, Props.Wave3.SilverstoneMaggottsStands);
        PlaceAlongCourse(3520.0, -1, 2250.0, 0.0, Props.Wave3.SilverstoneMaggottsStands);
        // FIA Pedestrian / Sponsor Footbridges spanning Wellington & Hangar Straights (Z_soffit = 665 cm >= 620 cm!)
        for (double BrStM : {1320.0, 4320.0})
        {
            const int32 K = Course.Sample(BrStM * 100.0);
            const double WallL = Course.Wall(K, 0);
            const double WallR = Course.Wall(K, 1);
            const double MidLat = 0.5 * (WallR - WallL);
            const double SpanNeed = WallL + WallR + 380.0;
            const double ScaleY = FMath::Max(1.0, SpanNeed / 3160.0);
            const FVector Base = Course.OffsetSurface(K, MidLat, 0.0);
            Props.Wave3.PedestrianBridges.Emplace(
                FRotator(0.0, Course.Along(K).Rotation().Yaw, 0.0),
                Base, FVector(1.0, ScaleY, 1.0));
        }
        // Dusk-reactive stadium LED floodlight masts (0 dynamic UE lights; driven by MPC_TrackVenueLighting)
        for (const TPair<double, int32>& FM : TArray<TPair<double, int32>>{
            {5790.0, -1}, {80.0, -1}, {1840.0, +1}, {2900.0, -1}, {4860.0, -1}, {5580.0, -1}})
        {
            PlaceAlongCourse(FM.Key, FM.Value, 920.0, 0.0, Props.Wave3.FloodlightMasts);
        }
    }

    // Modern BRDC / Wing Hospitality Pavilions facing north toward the Wing
    Place(Props.Pavilions,  -5500., 5600., 180., 1.0);
    Place(Props.Pavilions,   1500., 5600., 180., 1.05);
    Place(Props.Pavilions,   8500., 5600., 180., 1.0);
    // Support paddock garage blocks flanking the International Paddock
    Place(Props.TeamGarages, -11800., 4400., 90., 1.0);
    Place(Props.TeamGarages,  13200., 2800., -90., 1.0);
    // Neat motorsport rows of articulated team race transporters
    for (int32 I = -5; I <= 4; ++I)
    {
        const double TX = I * 2200. + 600.;
        Place(Props.Transporters, TX, 2300., 90. + Props.Variation.FRandRange(-2.5, 2.5), 1.0);
    }
    for (int32 I = -4; I <= 2; ++I)
    {
        const double TX = I * 2200. + 1100.;
        Place(Props.Transporters, TX, 7200., -90. + Props.Variation.FRandRange(-2.5, 2.5), 1.0);
    }
    // White tension-membrane paddock hospitality marquees
    for (double X : {-9800., -8200., -2000., 5000., 11800., 13600.})
        Place(Props.Tents, X, 7000., Props.Variation.FRandRange(-8., 8.), 0.92);
    // Iconic 24 m Timing & Broadcast Towers
    Place(Props.TimingTowers, 19800., 1400., -135., 1.0);
    Place(Props.TimingTowers, -15200., 37500., 45., 0.95);
    Place(Props.TimingTowers, 92000., -21500., 180., 1.0);
    // Paddock floodlight masts along the Wing Paddock & Helipad
    for (double X : {-13500., -4500., 4500., 13500., 18500.})
    {
        Place(Props.LightMasts, X, 1100., 0., 1.0);
        Place(Props.LightMasts, X, 8100., 180., 1.0);
    }

    // --- 2. Central Infield Motorsport Village & Spectator Complex ---
    // Silverstone Experience / Media Centre Pavilions on the central pad
    Place(Props.Pavilions,   1500., 22500., 0., 1.10);
    Place(Props.Pavilions,   9500., 22500., 0., 1.0);
    Place(Props.TeamGarages,  5500., 18500., 180., 1.0);
    // Hospitality marquee village flanking the central airfield plaza
    for (double X : {-2500., -600., 13500., 15400.})
    {
        Place(Props.Tents, X, 21500., 0., 1.0);
        Place(Props.Tents, X, 23600., 0., 0.95);
    }
    // Covered infield spectator grandstands overlooking Hangar Straight, Vale/Stowe, and Abbey/Farm
    Place(Props.Stands,   1500., 45200.,   0., 1.05);  // Facing south (+Y) toward Hangar Straight
    Place(Props.Stands,   8500., 44800.,  -4., 1.05);
    Place(Props.Stands,  15500., 44000.,  -8., 1.05);
    Place(Props.Stands,  23000., 42200., -14., 1.0);
    Place(Props.Stands, -17200., 21000.,  90., 1.0);   // Facing west (-X) toward Vale/Stowe
    Place(Props.Stands, -17500., 29500.,  95., 1.0);
    Place(Props.Stands,  26500., 14500., -58., 0.95);  // Facing NE toward Farm/Village

    // --- 3. Heritage National Paddock (Upper-right infield: X = +900..+1120 m, Y = -320..+90 m) ---
    Place(Props.Pavilions,   102500., -14000., -90., 1.05);
    Place(Props.TeamGarages,  94500., -21000.,  90., 1.0);
    Place(Props.TeamGarages,  94500., -14000.,  90., 1.0);
    Place(Props.TeamGarages,  94500.,  -7000.,  90., 1.0);
    for (int32 I = -3; I <= 3; ++I)
        Place(Props.Transporters, 102000., -14000. + I * 2400., 0., 1.0);
    for (double Y : {-23500., -21500., -5500., -3500.})
        Place(Props.Tents, 103000., Y, 90., 0.92);
    // Covered stands overlooking Copse and Maggotts
    Place(Props.Stands, 110500., -19500., -75., 1.0);
    Place(Props.Stands,  99500.,   6500., -35., 1.0);
    for (double Y : {-24000., -14000., -4000.})
        Place(Props.LightMasts, 98500., Y, 90., 1.0);

    // --- 4. Mid-North Parkland Hospitality (between Abbey, Farm & Wellington) ---
    Place(Props.Stands, 58500.,  2000.,  18., 0.95);
    Place(Props.Tents,  54500., -6000.,  15., 1.0);
    Place(Props.Tents,  56800., -6500., -10., 0.95);
    Place(Props.Tents,  59200., -5800.,   5., 1.0);

    // --- 5. Giant Trackside Broadcast LED Big Screens facing key grandstand complexes ---
    struct FScreenSpec { double StationM; int32 Side; double OffsetM; double YawDelta; };
    static constexpr FScreenSpec Screens[] = {
        { 260.,  1, 34.,  180.}, // Abbey infield facing Abbey grandstand
        {1880., -1, 34.,    0.}, // Brooklands / Luffield
        {2980.,  1, 38.,  180.}, // Copse infield facing Copse grandstand
        {3720.,  1, 14.,  180.}, // Becketts infield (behind L67 fence, clear of Aintree L32 gravel)
        {4920.,  1, 38.,  180.}, // Stowe infield facing Stowe grandstands
        {5560.,  1, 34.,  180.}, // Club infield facing Club grandstands
    };
    for (const FScreenSpec& S : Screens)
    {
        const int32 K = Course.Sample(S.StationM * 100.);
        const double Wall = Course.Wall(K, S.Side > 0 ? 1 : 0);
        const FVector Pos = Course.Offset(K, S.Side * (Wall + S.OffsetM * 100.), 0.);
        const double Yaw = Course.Along(K).Rotation().Yaw + (S.Side > 0 ? 90. : -90.) + S.YawDelta;
        Place(Props.BigScreens, Pos.X, Pos.Y, Yaw, 1.05);
    }

    // --- 6. Trackside Marshal Observation Posts ---
    // Track 3.0 Wave 2: Legacy boxy SM_MarshalPost placements retired here because Wave3.FiaMarshalPosts
    // already deploys upgraded beveled FIA marshal posts across all 9 corners without overlapping duplicates.

    // --- 7. Wave 2B FIA-Authentic Trackside Recovery Bays & Paddock Tyre Racks ---
    // Strictly behind outer/infield barriers (>= 15 m behind Wall, zero racing/runoff hazard!).
    // Kind: 0 = Recovery Telehandler Crane, 1 = Flatbed Recovery Truck, 2 = FIA Medical Van.
    struct FSilverstoneRecoverySpec { double StationM; int32 Side; double OffsetM; double YawOffsetDeg; int32 Kind; };
    static constexpr FSilverstoneRecoverySpec RecoveryBays[] = {
        { 275., -1, 17.,  20., 0 }, // Abbey outer recovery crane
        { 305., -1, 18.,  -8., 1 }, // Abbey outer recovery flatbed
        { 760., -1, 19.,  15., 0 }, // Village recovery telehandler
        {1140., -1, 17.,  12., 1 }, // Aintree recovery flatbed
        {1840., -1, 18., -22., 0 }, // Brooklands recovery telehandler
        {2950., -1, 17.,  18., 0 }, // Copse recovery telehandler
        {2990., -1, 18.,  -6., 2 }, // Copse FIA medical intervention van
        {3675.,  1, 19., 165., 2 }, // Becketts infield medical van (replaces Venue.bin toy vehicles!)
        {3710.,  1, 20., 145., 0 }, // Becketts infield recovery crane
        {3755.,  1, 20., 172., 1 }, // Becketts infield recovery flatbed
        {4885., -1, 17.,  24., 0 }, // Stowe outer recovery crane
        {4930., -1, 18.,  -8., 1 }, // Stowe outer recovery flatbed
        {5400.,  1, 16., 170., 1 }, // Vale infield recovery flatbed
        {5590., -1, 17.,  20., 0 }, // Club outer recovery crane
        {5625., -1, 18.,  -5., 2 }, // Club FIA medical van
    };
    for (const FSilverstoneRecoverySpec& R : RecoveryBays)
    {
        const int32 K = Course.Sample(R.StationM * 100.);
        const double Wall = Course.Wall(K, R.Side > 0 ? 1 : 0);
        const FVector Pos = Course.Offset(K, R.Side * (Wall + R.OffsetM * 100.), 0.);
        const double Yaw = Course.Along(K).Rotation().Yaw + R.YawOffsetDeg;
        if (R.Kind == 0) Place(Props.RecoveryTelehandlers, Pos.X, Pos.Y, Yaw, 1.0);
        else if (R.Kind == 1) Place(Props.RecoveryFlatbeds, Pos.X, Pos.Y, Yaw, 1.0);
        else Place(Props.MedicalVans, Pos.X, Pos.Y, Yaw, 1.0);
    }
    // Wing Paddock & National Paddock FIA Medical Intervention standby bays + stacked Tyre Racks
    Place(Props.MedicalVans, -6200., 1850., 12., 1.0);
    Place(Props.MedicalVans, 96500., -14000., 90., 1.0);
    for (double RX : {-9200., -6400., -3600., -800., 2000., 4800., 7600., 10400.})
    {
        Place(Props.TyreRacks, RX, 1650., 0., 1.0);
        Place(Props.TyreRacks, RX + 230., 1650., 0., 1.0);
    }
    for (double RY : {-20000., -16500., -13000., -9500., -6000.})
        Place(Props.TyreRacks, 96200., RY, 90., 1.0);
}

// Tyre stacks line the outside of the barrier at the main braking corners,
// with a small marshal equipment cache (extinguisher and cones) behind the fence.
void TracksideProps(FRoadside& Plants, const FLayout& Course)
{
    const FElevationSampler& Elev = GetSilverstoneElevation();
    auto GroundAt = [&Elev](const FVector& P, double ZOff) -> FVector
    {
        return FVector(P.X, P.Y, Elev.GroundElevationCm(P.X, P.Y) + ZOff);
    };
    struct FWall { double Start, End; int32 Side; double Cache; };
    const FWall Walls[] = {
        {250., 335., -1, 292.}, {1775., 1925., 1, 1850.}, {2870., 3065., -1, 2965.},
        {4815., 5055., -1, 4935.}, {5360., 5425., 1, 5392.}, {5450., 5710., -1, 5580.}
    };
    for (const FWall& W : Walls)
    {
        const int32 First = Course.Sample(W.Start * 100.), Last = Course.Sample(W.End * 100.);
        for (int32 K = First; K <= Last; ++K)
        {
            const double Wall = Course.Wall(K, W.Side > 0 ? 1 : 0);
            const FVector A = Course.Along(K);
            const FVector Centre = Course.Offset(K, W.Side * (Wall + 95.), 0.);
            for (int32 J = 0; J < 2; ++J)
            {
                const FVector P = GroundAt(Centre + A * (J ? 50.0 : -50.0), FieldHeight - 0.6);
                const double S = Plants.Variation.FRandRange(.96, 1.04);
                Plants.TyreStacks.Emplace(FRotator(0, Plants.Variation.FRandRange(0., 360.), 0), P, FVector(S, S, S));
            }
            // P1.2: Wrap exposed corner SM_TyreStack fronts with FIA black rubber conveyor belts
            // (placed cleanly 46 cm track-side of tyre stack center, tangent-aligned, zero collision impact).
            const FVector BeltPos = GroundAt(Course.Offset(K, W.Side * (Wall + 49.), 0.), FieldHeight - 0.5);
            const double BeltYaw = A.Rotation().Yaw + (W.Side > 0 ? 0.0 : 180.0);
            Plants.TyreConveyorBelts.Emplace(FRotator(0., BeltYaw, 0.), BeltPos, FVector(1.0, 1.0, 1.0));
        }
        const int32 M = Course.Sample(W.Cache * 100.);
        const double Wall = Course.Wall(M, W.Side > 0 ? 1 : 0);
        const FVector A = Course.Along(M);
        const FVector R = Course.Right(M) * W.Side;
        const FVector Base = Course.Offset(M, W.Side * (Wall + 190.), 0.);
        Plants.Extinguishers.Emplace(FRotator(0, Plants.Variation.FRandRange(-25., 25.), 0),
                                     GroundAt(Base + R * 16., FieldHeight - 0.5), FVector(1, 1, 1));
        for (int32 J = -1; J <= 1; J += 2)
            Plants.Cones.Emplace(FRotator(0, Plants.Variation.FRandRange(0., 360.), 0),
                                 GroundAt(Base + A * (J * 78.) - R * 12., FieldHeight - 0.5), FVector(1, 1, 1));
    }

    // ------------------------------------------------------------------ P1.2 FIA Trackside Micro-Furniture
    // 1. Knockable FIA 150 / 100 / 50 m brake distance boards before all major Silverstone braking zones.
    // Strictly placed >= 3.8 m beyond track edge and >= 1.2 m clear of walls (zero BarrierCollisions intrusions).
    struct FBrakeZoneSpec { double TurnInM; int32 Side; bool bHas150; };
    static constexpr FBrakeZoneSpec BrakeZones[] = {
        { 225.0, -1, true  }, // Abbey T1
        { 720.0, -1, true  }, // Village T3
        {1760.0, +1, true  }, // Brooklands T6
        {2850.0, -1, true  }, // Copse T9
        {3410.0, +1, false }, // Maggotts T10 (100m & 50m)
        {4800.0, -1, true  }, // Stowe T15
        {5355.0, +1, true  }, // Vale T16
    };
    for (const FBrakeZoneSpec& BZ : BrakeZones)
    {
        auto PlaceBoard = [&](double DistM, TArray<FTransform>& Dest)
        {
            const int32 K = Course.Sample((BZ.TurnInM - DistM) * 100.0);
            const double HalfW = Course.Width(K);
            const double Wall = Course.Wall(K, BZ.Side > 0 ? 1 : 0);
            // Keep signs readable even where the surveyed wall recedes 40 m into runoff.
            const double Lat = FMath::Min(HalfW + 480.0, Wall - 190.0);
            if (Lat < HalfW + 380.0) return;
            const FVector Pos = GroundAt(Course.Offset(K, double(BZ.Side) * Lat, 0.0), FieldHeight + 2.0);
            const double Yaw = Course.Along(K).Rotation().Yaw;
            Dest.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector(1.0, 1.0, 1.0));
        };
        if (BZ.bHas150) PlaceBoard(150.0, Plants.BrakeBoards150);
        PlaceBoard(100.0, Plants.BrakeBoards100);
        PlaceBoard( 50.0, Plants.BrakeBoards50);
    }

    // 2. FIA Glowing Green LED Marshal Flag Panels at all 18 Silverstone GP corners (behind outer barrier)
    for (const FBend& B : Course.Bends)
    {
        const int32 OuterSide = B.SignedAngle > 0.0 ? -1 : +1;
        // Low, flexible apex markers outside the kerb and drainage channel.
        const int32 Apex = Course.Sample((B.Entry + B.Exit) * 0.5);
        Plants.ApexMarkers.Emplace(FRotator::ZeroRotator,
            Course.OffsetSurface(Apex, -OuterSide * (Course.Width(Apex) + 185.0), -0.5), FVector(0.85));
        const double PanelM = (B.Entry * 0.65 + B.Exit * 0.35) * 0.01;
        const int32 K = Course.Sample(PanelM * 100.0);
        const double Wall = Course.Wall(K, OuterSide > 0 ? 1 : 0);
        const FVector Pos = GroundAt(Course.Offset(K, double(OuterSide) * (Wall + 145.0), 0.0), FieldHeight - 1.0);
        const double Yaw = Course.Along(K).Rotation().Yaw + double(OuterSide) * 14.0;
        Plants.MarshalLEDPanels.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector(1.0, 1.0, 1.0));
        Plants.MarshalLEDPanelStationsM.Add(float(PanelM));
    }

    // 3. Track 1.0 Wave 2 / Track 3.2A Silverstone Hamilton Straight & Venue Architectural Upgrades:
    //    Declarative Wing pit-lane & command-shelter layout constants (zero inline magic numbers).
    constexpr int32  SilvShelterCount       = 8;
    constexpr double SilvShelterStartXCm    = -9600.0;
    constexpr double SilvShelterPitchCm     = 2650.0;
    constexpr double SilvShelterYCm         = -8440.0;
    constexpr double SilvEngineerYCm        = -8365.0;
    constexpr double SilvPitBoxStartXCm     = -9300.0;
    constexpr double SilvPitBoxPitchCm      = 1200.0;
    constexpr double SilvPitApronYCm        = -7845.0;
    constexpr double SilvPitBoardYCm        = -7725.0;
    constexpr double SilvPitBoardHeightCm   = 415.0;
    constexpr double SilvPitCrewOffsetXCm   = 170.0;
    constexpr double SilvTyreTrolleyOffXCm  = 185.0;
    constexpr double SilvNitrogenOffXCm     = 155.0;
    for (int32 I = 0; I < SilvShelterCount; ++I)
    {
        const double X = SilvShelterStartXCm + double(I) * SilvShelterPitchCm;
        const double GZ = Elev.GroundElevationCm(X, SilvShelterYCm);
        Plants.PitWallShelters.Emplace(FRotator(0.0, 180.0, 0.0),
            FVector(X, SilvShelterYCm, GZ - 1.4), FVector(1.0, 1.0, 1.05));
        // Track 3.2A: Multi-livery race engineers alternating Stance A (tablet) & Stance B (pointing strategy)
        const int32 TeamIdx = I % TrackSceneryMetrics::NumTeamLiveryPalettes;
        Plants.Wave3.AddPitEngineer(
            FTransform(FRotator(0.0, 180.0, 0.0),
                FVector(X - TrackSceneryMetrics::SilverstoneEngineerOffsetCm, SilvEngineerYCm, GZ),
                FVector::OneVector),
            TeamIdx, (I % 2) == 1);
        Plants.Wave3.AddPitEngineer(
            FTransform(FRotator(0.0, 180.0, 0.0),
                FVector(X + TrackSceneryMetrics::SilverstoneEngineerOffsetCm, SilvEngineerYCm, GZ),
                FVector::OneVector),
            TeamIdx, (I % 2) == 0);
    }

    // Track 3.1 / 3.2A: Multi-livery 2-stance pit-lane crews, tyre trolleys, nitrogen carts &
    // overhead illuminated pit-box number boards 01-20 along The Wing garage apron (NoCollision!).
    for (int32 Box = 1; Box <= TrackSceneryMetrics::StandardPitBoxCount; ++Box)
    {
        const double GX = SilvPitBoxStartXCm + double(Box - 1) * SilvPitBoxPitchCm;
        const double ApronY = SilvPitApronYCm;
        const double GZ = Elev.GroundElevationCm(GX, ApronY);
        const int32 TeamIdx = (Box - 1) % TrackSceneryMetrics::NumTeamLiveryPalettes;
        Plants.Wave3.AddPitNumberBoard(
            FTransform(FRotator(0.0, 180.0, 0.0),
                FVector(GX, SilvPitBoardYCm, GZ + SilvPitBoardHeightCm),
                FVector::OneVector),
            Box);
        if ((Box % 2) == 1)
        {
            Plants.Wave3.AddPitCrew(
                FTransform(FRotator(0.0, 180.0, 0.0),
                    FVector(GX - SilvPitCrewOffsetXCm, ApronY, GZ), FVector::OneVector),
                TeamIdx, false);
            Plants.Wave3.AddPitCrew(
                FTransform(FRotator(0.0, 180.0, 0.0),
                    FVector(GX - TrackSceneryMetrics::PitCrewSecondaryOffsetCm, ApronY - 22.0, GZ), FVector::OneVector),
                TeamIdx, true);
            Plants.Wave3.TyreTrolleys.Emplace(
                FRotator(0.0, 90.0, 0.0),
                FVector(GX + SilvTyreTrolleyOffXCm, ApronY + 20.0, GZ), FVector::OneVector);
        }
        else
        {
            Plants.Wave3.AddPitCrew(
                FTransform(FRotator(0.0, 180.0, 0.0),
                    FVector(GX - TrackSceneryMetrics::PitCrewSecondaryOffsetCm, ApronY - 12.0, GZ), FVector::OneVector),
                TeamIdx, true);
            Plants.Wave3.NitrogenCarts.Emplace(
                FRotator(0.0, 180.0, 0.0),
                FVector(GX + SilvNitrogenOffXCm, ApronY + 15.0, GZ), FVector::OneVector);
        }
    }

    // Track 3.1 Wave 3: Pure-visual NoCollision architectural trim overlays on The Wing & Hamilton Straight Gantry
    // (strictly preserves Silverstone Venue.bin collision unchanged!).
    for (int32 Seg = 0; Seg < 4; ++Seg)
    {
        const double WX = -7800.0 + double(Seg) * 7200.0;
        const double WY = -7715.0;
        const double GZ = Elev.GroundElevationCm(WX, WY);
        Plants.Wave3.SilverstoneWingOverlays.Emplace(FRotator(0.0, 180.0, 0.0), FVector(WX, WY, GZ), FVector::OneVector);
    }
    {
        // Align non-colliding open-lattice Hamilton Straight gantry truss flush onto Silverstone L41 gantry
        // (X = +6 cm, Y = -9820 cm, Z = local ground - 65 cm -> wraps L41 Z=667..747 cm without blocking blue banner!)
        const double GX = 6.0;
        const double GY = -9820.0;
        const double GZ = Elev.GroundElevationCm(GX, GY) - 65.0;
        Plants.Wave3.SilverstoneGantryOverlays.Emplace(FRotator::ZeroRotator, FVector(GX, GY, GZ), FVector::OneVector);
    }

    // Track 3.1 / 3.2A: Flag marshals (2 static stances) at major corners, telephoto photographers (2 stances)
    // behind outer barriers, and straight-line stormwater catch basins at drainage low points (NoCollision, bCastShadow=false).
    for (int32 Bi = 0; Bi < Course.Bends.Num(); ++Bi)
    {
        const FBend& B = Course.Bends[Bi];
        const int32 OuterSide = B.SignedAngle > 0.0 ? -1 : +1;
        const double MidM = 0.5 * (B.Entry + B.Exit) * 0.01;
        const int32 K = Course.Sample(MidM * 100.0);
        const double Wall = Course.Wall(K, OuterSide > 0 ? 1 : 0);
        const double TrackYaw = Course.Along(K).Rotation().Yaw;
        const double FaceTrackYaw = TrackYaw + (OuterSide > 0 ? 180.0 : 0.0);
        if ((Bi % 2) == 0)
        {
            const FVector MPos = GroundAt(Course.Offset(K, double(OuterSide) * (Wall + TrackSceneryMetrics::MarshalBackWallOffsetCm), 0.0), FieldHeight);
            const FTransform MXf(FRotator(0.0, FaceTrackYaw, 0.0), MPos, FVector::OneVector);
            if (((Bi / 2) % 2) == 0) Plants.Wave3.FlagMarshals.Add(MXf);
            else Plants.Wave3.FlagMarshalsB.Add(MXf);
        }
        else
        {
            const FVector PPos = GroundAt(Course.Offset(K, double(OuterSide) * (Wall + TrackSceneryMetrics::PhotographerBackWallOffsetCm), 0.0), FieldHeight);
            const FTransform PXf(FRotator(0.0, FaceTrackYaw + double(OuterSide) * 18.0, 0.0), PPos, FVector::OneVector);
            if (((Bi / 2) % 2) == 0) Plants.Wave3.Photographers.Add(PXf);
            else Plants.Wave3.PhotographersB.Add(PXf);
        }
    }
    for (double BasinStM : { 120.0, 560.0, 1280.0, 2240.0, 3120.0, 4180.0, 4620.0, 5180.0, 5640.0 })
    {
        const int32 K = Course.Sample(BasinStM * 100.0);
        const double Yaw = Course.Along(K).Rotation().Yaw;
        for (int32 SideSign : {-1, +1})
        {
            const FVector BPos = Course.OffsetSurface(K, double(SideSign) * (Course.Width(K) + 114.0), -0.40);
            Plants.Wave3.StormCatchBasins.Emplace(FRotator(0.0, Yaw, 0.0), BPos, FVector::OneVector);
        }
    }

    // Hilton Garden Inn L23 track-facing 3D balcony & glazing bays (X = -5600..+5600, 5 x 24 m bays = 120 m)
    for (int32 Bi = 0; Bi < 5; ++Bi)
    {
        const double HX = -4800.0 + double(Bi) * 2400.0;
        const double HY = -13940.0;
        Plants.HiltonBalconies.Emplace(FRotator(0.0, 0.0, 0.0),
            FVector(HX, HY, Elev.GroundElevationCm(HX, HY)), FVector::OneVector);
    }

    // The Wing open-depth FIA pit garages along pit-lane facade (X = -10200..+19800, 50 x 6.0 m bays!)
    for (int32 Gi = 0; Gi < 48; ++Gi)
    {
        const double GX = -9900.0 + double(Gi) * 600.0;
        const double GY = -7715.0;
        Plants.WingGarageBays.Emplace(FRotator(0.0, 180.0, 0.0),
            FVector(GX, GY, Elev.GroundElevationCm(GX, GY) - 2.0), FVector::OneVector);
    }

    // L16 Hamilton West/East & L46 Abbey beveled individual-seat grandstand inserts + zero-shadow spectator rows!
    auto PopulateSilverstoneCrowdOnBay = [&](double BaseX, double BaseY, double BaseZ, double YawDeg,
                                             int32 NumRows, double RowDepthCm, double RowRiseCm,
                                             double BayHalfSpanX, double StartZOff)
    {
        const FQuat Rot = FRotator(0.0, YawDeg, 0.0).Quaternion();
        const FVector RightDir = Rot.RotateVector(FVector::ForwardVector);   // Along-stand X
        const FVector BackDir  = Rot.RotateVector(FVector(0.0, -1.0, 0.0)); // Rear of stand (-Y in UE)
        for (int32 Row = 0; Row < NumRows; ++Row)
        {
            const double LocalBack = double(Row) * RowDepthCm + 42.0;
            const double LocalZ = StartZOff + double(Row) * RowRiseCm;
            for (double LX = -BayHalfSpanX + 340.0; LX <= BayHalfSpanX - 340.0; LX += 540.0)
            {
                if (FMath::Abs(LX) < 140.0) continue; // Keep central stair aisle clear!
                const FVector Pos = FVector(BaseX, BaseY, BaseZ) + RightDir * LX + BackDir * LocalBack + FVector(0.0, 0.0, LocalZ);
                Plants.SpectatorClusters.Emplace(Rot, Pos, FVector::OneVector);
            }
        }
    };

    // L16 Hamilton West (X=-13400..-10200, Y=-14550) & Hamilton East (X=+8600..+13400, Y=-13360)
    for (double GX : {-13400.0, -11800.0, -10200.0})
    {
        const double GZ = Elev.GroundElevationCm(GX, -14550.0);
        Plants.ArchGrandstandBays.Emplace(FRotator(0.0, 0.0, 0.0), FVector(GX, -14550.0, GZ), FVector::OneVector);
        PopulateSilverstoneCrowdOnBay(GX, -14550.0, GZ, 0.0, 8, 82.0, 42.0, 760.0, 214.0);
    }
    for (double GX : {8600.0, 10200.0, 11800.0, 13400.0})
    {
        const double GZ = Elev.GroundElevationCm(GX, -13360.0);
        Plants.ArchGrandstandBays.Emplace(FRotator(0.0, 0.0, 0.0), FVector(GX, -13360.0, GZ), FVector::OneVector);
        PopulateSilverstoneCrowdOnBay(GX, -13360.0, GZ, 0.0, 8, 82.0, 42.0, 760.0, 214.0);
    }
    // L46 Abbey/Hamilton East elevated grandstand crowd rows (X=+15600..+23600, Y=-13260)
    for (double GX : {15600.0, 17200.0, 18800.0, 20400.0, 22000.0, 23600.0})
    {
        const double GZ = Elev.GroundElevationCm(GX, -13260.0);
        PopulateSilverstoneCrowdOnBay(GX, -13260.0, GZ, 0.0, 6, 92.0, 52.0, 740.0, 530.0);
    }

    // Track 1.1 Wave 1: Silverstone 4 High-Exposure Outer Secondary Grandstand Complexes
    // (Stowe T15, Abbey Far T1-T2, Brooklands/Luffield T6-T7, Club T17-T18)
    // Fitted directly to Venue.bin L46 geometry with >= 10 cm normal & vertical clearance (ZERO Z-fighting!),
    // strictly bCastShadow=false, bVisibleInRayTracing=false, bAffectDistanceFieldLighting=false, NoCollision!
    {
        struct FSecStandSpec
        {
            double FrontCtrX, FrontCtrY;
            double YawDeg;
            int32 NumBays;
            double BaseZOffCm; // Elevation offset so GrandstandBay risers sit >= 10 cm proud of Venue.bin steps
        };
        static constexpr FSecStandSpec SecondaryStands[] = {
            // Stowe (T15 outer — 3 angled grandstands visible across full Stowe braking & apex!)
            { -41563.0,  51097.0,  -94.7, 5, 248.0 }, // Stowe West (blue open tier)
            { -38985.0,  57873.0, -125.8, 4, 248.0 }, // Stowe Center (angled corner tier)
            { -32202.0,  61338.0, -174.7, 5, 192.0 }, // Stowe East (covered grandstand)
            // Abbey Far (T1-T2 exit outer stand)
            {  31463.0,   4867.0, -117.0, 4, 258.0 },
            // Brooklands / Luffield (T6-T7 outer stands)
            {  82242.0, -61787.0,   -6.5, 5,  98.0 }, // Brooklands East
            {  72234.0, -60451.0,   -9.2, 5, 152.0 }, // Brooklands / Luffield West
            // Club (T17-T18 final corner grandstands)
            { -30951.0, -10537.0,  -43.2, 5, 268.0 }, // Club South
            { -34879.0,  -3209.0,  -81.5, 5, 268.0 }, // Club North
        };
        constexpr double BayPitchCm = 1600.0;
        constexpr double NormalClearanceCm = 14.0; // >= 8 cm proud of Venue.bin front fascia to guarantee zero Z-fighting!
        for (const FSecStandSpec& S : SecondaryStands)
        {
            const double Rad = FMath::DegreesToRadians(S.YawDeg);
            const FVector AlongDir(FMath::Cos(Rad), FMath::Sin(Rad), 0.0);
            const FVector FrontDir(-FMath::Sin(Rad), FMath::Cos(Rad), 0.0); // UE +Y (toward track)
            for (int32 Bi = 0; Bi < S.NumBays; ++Bi)
            {
                const double U = (double(Bi) - 0.5 * double(S.NumBays - 1)) * BayPitchCm;
                const double BX = S.FrontCtrX + AlongDir.X * U + FrontDir.X * NormalClearanceCm;
                const double BY = S.FrontCtrY + AlongDir.Y * U + FrontDir.Y * NormalClearanceCm;
                const double BZ = Elev.GroundElevationCm(BX, BY) + S.BaseZOffCm;
                Plants.SecondaryGrandstandBays.Emplace(FRotator(0.0, S.YawDeg, 0.0), FVector(BX, BY, BZ), FVector::OneVector);
                PopulateSilverstoneCrowdOnBay(BX, BY, BZ, S.YawDeg, 8, 82.0, 42.0, 760.0, 214.0);
            }
        }
    }

    // 4. FIA Pit-Lane 80 km/h Speed Limit Signs, Pit-Exit Status Light & 1 Hz FIA Timing Tower
    Plants.PitSpeedSigns.Emplace(FRotator(0.0, 0.0, 0.0),
        FVector(-15200.0, -8300.0, Elev.GroundElevationCm(-15200.0, -8300.0) - 1.4), FVector(1.0, 1.0, 1.0));
    Plants.PitSpeedSigns.Emplace(FRotator(0.0, 0.0, 0.0),
        FVector( 16800.0, -8300.0, Elev.GroundElevationCm( 16800.0, -8300.0) - 1.4), FVector(1.0, 1.0, 1.0));
    Plants.PitExitLights.Emplace(FRotator(0.0, 0.0, 0.0),
        FVector( 16600.0, -8300.0, Elev.GroundElevationCm( 16600.0, -8300.0) - 1.4), FVector::OneVector);
    Plants.FiaTimingTowers.Emplace(FRotator(0.0, 0.0, 0.0),
        FVector( 10400.0, -8440.0, Elev.GroundElevationCm( 10400.0, -8440.0) - 1.4), FVector::OneVector);

    // 5. Dynamic FIA 5-Pod Red/Green Start Light Bar is now owned & synchronized in real time by ATourTrack::StartGantryLights
    //    (replacing the static permanently-red SM_StartLightPod ISM to eliminate Z-fighting and frozen lights).

    // 6. Galvanized Armco Guardrail H-Posts & Red/White FIA Reflectors are populated AFTER GroundMask->Finalize()
    // so every single post is verified strictly adjacent to a real barrier/Armco structure (zero stray posts in open grass/runoff!).

    // 7. Track 1.0 Wave 3: 3D Recessed Slotted Cast-Iron Drainage Grates strictly in non-driving
    //    outer kerb gutter (HalfW + 114 cm, outside 103 cm FIA kerb, NoCollision, bCastShadow=false).
    for (const FBend& B : Course.Bends)
    {
        const int32 S0 = Course.Sample(B.Entry);
        const int32 S1 = Course.Sample(B.Exit);
        const int32 InnerSide = B.SignedAngle > 0.0 ? +1 : -1;
        const int32 OuterSide = -InnerSide;
        for (int32 K = S0; K <= S1; K += 3) // 6.0 m pitch along inner apex drainage strip
        {
            const double Yaw = Course.Along(K).Rotation().Yaw;
            const double HalfW = Course.Width(K);
            const FVector Pos = Course.OffsetSurface(K, double(InnerSide) * (HalfW + 114.0), -0.45);
            Plants.Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
        for (int32 K = (S0 + S1) / 2; K <= FMath::Min(Samples - 1, S1 + 10); K += 4)
        {
            const double Yaw = Course.Along(K).Rotation().Yaw;
            const double HalfW = Course.Width(K);
            const FVector Pos = Course.OffsetSurface(K, double(OuterSide) * (HalfW + 114.0), -0.45);
            Plants.Wave3.RecessedDrainGrates.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector::OneVector);
        }
    }

    // 8. Track 1.0 Wave 3 FIA Safety & Broadcast Suite (Tecpro, Marshal Posts, TV Towers,
    //    Low-Angle Apex Cams, Static Windsocks, Corner Number Signs, Pit Bollards & Timing Loops)
    {
        // 8a. Track 1.1 Wave 1: Outer-Arc-Length Segmented Tecpro High-Energy Barriers
        //     True 2D outer arc-length stepping, outer-curve tangent alignment, 1.20 m single blocks on R < 60 m,
        //     and analytical 0.0 cm inward intrusion clamping against Chaos tyre-stack faces!
        struct FTecproSpan { double StartM, EndM; int32 Side; };
        static constexpr FTecproSpan TecproRuns[] = {
            { 230.0,  310.0, -1 }, // T1 Abbey outer
            { 720.0,  795.0, -1 }, // T3 Village outer
            {1765.0, 1845.0, +1 }, // T6 Brooklands outer
            {2855.0, 2945.0, -1 }, // T9 Copse outer
            {4810.0, 4925.0, -1 }, // T15 Stowe outer (end of Hangar Straight)
            {5360.0, 5435.0, +1 }, // T16 Vale chicane outer
        };
        for (const FTecproSpan& Sp : TecproRuns)
        {
            AppendOuterArcTecproRun(
                Plants.Wave3, Sp.StartM, Sp.EndM, Sp.Side,
                [&](double StM, FVector& OutCenter, FVector& OutRight2D, double& OutSafeFrontCm, double& OutGroundZCm) -> bool
                {
                    const int32 K = Course.Sample(StM * 100.0);
                    const double Wall = Course.Wall(K, Sp.Side > 0 ? 1 : 0);
                    if (Wall < Course.Width(K) + 460.0) return false;
                    OutCenter = Course.At(K);
                    OutRight2D = Course.Right(K).GetSafeNormal2D();
                    // Align track-facing front at Wall + 42 cm (matching Wave 3 clearance outside Chaos tyre stacks)
                    OutSafeFrontCm = Wall + 42.0;
                    const FVector Probe = OutCenter + OutRight2D * (double(Sp.Side) * (OutSafeFrontCm + 40.0));
                    OutGroundZCm = Elev.GroundElevationCm(Probe.X, Probe.Y) + FieldHeight - 2.0;
                    return true;
                });
        }

        // 8b. Upgraded Fully-Equipped FIA Marshal Posts behind outer barriers
        struct FFiaPostSpec { double StM; int32 Side; double BackCm; };
        static constexpr FFiaPostSpec FiaPosts[] = {
            { 255.0, -1, 360.0 }, { 740.0, -1, 380.0 }, {1220.0, -1, 360.0 },
            {1800.0, +1, 360.0 }, {2260.0, -1, 360.0 }, {2890.0, -1, 380.0 },
            {3560.0, +1, 360.0 }, {4850.0, -1, 380.0 }, {5520.0, -1, 360.0 },
        };
        for (const FFiaPostSpec& P : FiaPosts)
        {
            const int32 K = Course.Sample(P.StM * 100.0);
            const double Wall = Course.Wall(K, P.Side > 0 ? 1 : 0);
            const FVector Base = Course.Offset(K, double(P.Side) * (Wall + P.BackCm), 0.0);
            const double Z = Elev.GroundElevationCm(Base.X, Base.Y) + FieldHeight - 2.0;
            const double Yaw = Course.Along(K).Rotation().Yaw + (P.Side > 0 ? 180.0 : 0.0);
            Plants.Wave3.FiaMarshalPosts.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, Z), FVector::OneVector);
        }

        // 8c. High-Altitude Cantilever Broadcast TV Camera Towers (clear of Hamilton Straight grandstand sightlines)
        static constexpr FFiaPostSpec TvTowers[] = {
            { 225.0, -1, 640.0 }, { 790.0, -1, 640.0 }, {1835.0, +1, 620.0 },
            {2920.0, -1, 660.0 }, {3680.0, +1, 620.0 }, {4890.0, -1, 660.0 },
            {5610.0, -1, 620.0 },
        };
        for (const FFiaPostSpec& T : TvTowers)
        {
            const int32 K = Course.Sample(T.StM * 100.0);
            const double Wall = Course.Wall(K, T.Side > 0 ? 1 : 0);
            const FVector Base = Course.Offset(K, double(T.Side) * (Wall + T.BackCm), 0.0);
            const double Z = Elev.GroundElevationCm(Base.X, Base.Y) + FieldHeight - 4.0;
            const double Yaw = Course.Along(K).Rotation().Yaw + (T.Side > 0 ? 180.0 : 0.0);
            Plants.Wave3.TVCameraTowers.Emplace(FRotator(0.0, Yaw, 0.0), FVector(Base.X, Base.Y, Z), FVector::OneVector);
        }

        // 8d. Low-Angle Apex Armored Camera Boxes + FIA Numbered Corner Signs (T1..T18)
        for (int32 Bi = 0; Bi < Course.Bends.Num(); ++Bi)
        {
            const FBend& B = Course.Bends[Bi];
            const int32 InnerSide = B.SignedAngle > 0.0 ? +1 : -1;
            const int32 OuterSide = -InnerSide;
            const int32 ApexK = Course.Sample((B.Entry + B.Exit) * 0.5);
            const double HalfW = Course.Width(ApexK);
            const FVector CamPos = Course.OffsetSurface(ApexK, double(InnerSide) * (HalfW + 245.0), -1.0);
            const double CamYaw = Course.Along(ApexK).Rotation().Yaw + (InnerSide > 0 ? 180.0 : 0.0);
            Plants.Wave3.ApexCamBoxes.Emplace(FRotator(0.0, CamYaw, 0.0), CamPos, FVector::OneVector);

            const int32 EntryK = Course.Sample(B.Entry);
            const double Wall = Course.Wall(EntryK, OuterSide > 0 ? 1 : 0);
            const FVector SignBase = Course.Offset(EntryK, double(OuterSide) * (Wall + 170.0), 0.0);
            const double SignZ = Elev.GroundElevationCm(SignBase.X, SignBase.Y) + FieldHeight - 2.0;
            const double SignYaw = Course.Along(EntryK).Rotation().Yaw + (OuterSide < 0 ? 42.0 : 138.0);
            Plants.Wave3.AddCornerSign(FTransform(FRotator(0.0, SignYaw, 0.0), FVector(SignBase.X, SignBase.Y, SignZ), FVector::OneVector), Bi + 1);
        }

        // 8e. Static / Zero-Ghosting FIA Windsocks at exposed airfield zones (clear of Hamilton grandstand sightline)
        static constexpr FFiaPostSpec WindsockSpecs[] = {
            { 265.0, +1, 520.0 }, {1360.0, -1, 520.0 }, {2840.0, -1, 540.0 },
            {4380.0, -1, 520.0 }, {5260.0, +1, 520.0 },
        };
        for (const FFiaPostSpec& W : WindsockSpecs)
        {
            const int32 K = Course.Sample(W.StM * 100.0);
            const double Wall = Course.Wall(K, W.Side > 0 ? 1 : 0);
            const FVector Base = Course.Offset(K, double(W.Side) * (Wall + W.BackCm), 0.0);
            const double Z = Elev.GroundElevationCm(Base.X, Base.Y) + FieldHeight - 3.0;
            Plants.Wave3.Windsocks.Emplace(FRotator(0.0, 235.0, 0.0), FVector(Base.X, Base.Y, Z), FVector::OneVector);
        }

        // 8f. Flexible FIA Pit Entry & Pit Exit Delineator Bollards (strictly on pit-gore divider, NoCollision)
        for (int32 i = 0; i < 6; ++i)
        {
            const double XIn = -16800.0 + double(i) * 420.0;
            const double YIn = -8720.0 + double(i) * 58.0;
            Plants.Wave3.PitBollards.Emplace(FRotator::ZeroRotator,
                FVector(XIn, YIn, Elev.GroundElevationCm(XIn, YIn) - 1.2), FVector::OneVector);
            const double XOut = 15200.0 + double(i) * 450.0;
            const double YOut = -8420.0 - double(i) * 54.0;
            Plants.Wave3.PitBollards.Emplace(FRotator::ZeroRotator,
                FVector(XOut, YOut, Elev.GroundElevationCm(XOut, YOut) - 1.2), FVector::OneVector);
        }

        // 8g. Flush FIA Timing-Loop Black Tar Cuts + Verge Junction Boxes (S/F, S1, S2, Speed Trap, Pit-In)
        static constexpr double TimingStationsM[] = { 0.0, 1785.0, 3920.0, 4640.0, 5690.0 };
        for (double StM : TimingStationsM)
        {
            const int32 K = Course.Sample(StM * 100.0);
            const int32 KNext = (K + 1) % Samples;
            const double HalfW = Course.Width(K);
            constexpr double SegW = 200.0;
            const int32 Cnt = FMath::Max(1, FMath::FloorToInt((HalfW * 2.0 - 40.0) / SegW));
            const double StartLat = -0.5 * double(Cnt) * SegW + 0.5 * SegW;
            for (int32 si = 0; si < Cnt; ++si)
            {
                const double Lat = StartLat + double(si) * SegW;
                const FVector C = Course.OffsetSurface(K, Lat, 0.32);
                const FVector FwdPt = Course.OffsetSurface(KNext, Lat, 0.32);
                const FVector LPt = Course.OffsetSurface(K, Lat - 90.0, 0.32);
                const FVector RPt = Course.OffsetSurface(K, Lat + 90.0, 0.32);
                const FVector XAx = (FwdPt - C).GetSafeNormal();
                const FVector YAx = (RPt - LPt).GetSafeNormal();
                const FVector ZAx = (XAx ^ YAx).GetSafeNormal();
                const FMatrix Frame = FRotationMatrix::MakeFromXZ(XAx, ZAx.Z >= 0.0 ? ZAx : -ZAx);
                Plants.Wave3.TimingLoopCuts.Emplace(Frame.ToQuat(), C, FVector::OneVector);
            }
            const double Wall = Course.Wall(K, 0);
            const FVector BoxBase = Course.Offset(K, -(Wall + 95.0), 0.0);
            const double BoxZ = Elev.GroundElevationCm(BoxBase.X, BoxBase.Y) + FieldHeight - 2.0;
            Plants.Wave3.TimingJunctionBoxes.Emplace(FRotator(0.0, Course.Along(K).Rotation().Yaw, 0.0),
                FVector(BoxBase.X, BoxBase.Y, BoxZ), FVector::OneVector);
        }
    }
}

void PopulateArmcoPostsOnBarriers(FRoadside& Plants, const FLayout& Course, const FVenueGroundMask& Mask)
{
    if (!Mask.bBuilt) return;
    const FElevationSampler& Elev = GetSilverstoneElevation();
    for (int32 K = 0; K < Samples; K += 7)
    {
        const double Yaw = Course.Along(K).Rotation().Yaw;
        for (int32 Side : {-1, +1})
        {
            // Skip Hamilton Straight pit-wall section on right side (L50 concrete pit wall)
            if (Side > 0 && (K < 120 || K > 2850)) continue;
            const double Wall = Course.Wall(K, Side > 0 ? 1 : 0);
            if (Wall > 3600.0) continue;
            const FVector BasePos = Course.Offset(K, double(Side) * (Wall + 26.0), 0.0);
            const FVector Pos(BasePos.X, BasePos.Y, Elev.GroundElevationCm(BasePos.X, BasePos.Y) + FieldHeight - 1.0);
            // Strictly require real barrier structure proximity (< 1.25 m) and never place inside open L55 runoff or road
            const uint8 F = Mask.SampleFlags(Pos.X, Pos.Y);
            if ((F & (FVenueGroundMask::FlagPaved | FVenueGroundMask::FlagRoad)) != 0) continue;
            if (Mask.BarrierDistM(Pos.X, Pos.Y) > 1.25) continue;
            Plants.ArmcoPosts.Emplace(FRotator(0.0, Yaw, 0.0), Pos, FVector(1.0, 1.0, 1.0));
        }
    }

    // Track 3.2A Silverstone Parity: Non-colliding 3D corrugated W-Beam Armco ISMs aligned cleanly
    // along Silverstone's surveyed L35 guardrail curves (4.0 m modules matching Spa/Suzuka/Monza,
    // strictly clear of Hamilton Straight concrete pit wall, tyre-stack / Tecpro faces & racing corridor!).
    {
        struct FBarrierExclusionSpan { double StartM, EndM; int32 Side; };
        static constexpr FBarrierExclusionSpan TyreAndTecproSpans[] = {
            { 225.0,  345.0, -1 }, // Abbey outer Tecpro / tyre stacks
            { 715.0,  805.0, -1 }, // Village outer Tecpro
            {1760.0, 1935.0, +1 }, // Brooklands outer Tecpro / tyre stacks
            {2850.0, 3075.0, -1 }, // Copse outer Tecpro / tyre stacks
            {4805.0, 5065.0, -1 }, // Stowe outer Tecpro / tyre stacks
            {5355.0, 5445.0, +1 }, // Vale outer Tecpro / tyre stacks
            {5445.0, 5720.0, -1 }, // Club outer tyre stacks
        };
        auto IsExcludedByTyreOrTecpro = [](double StM, int32 Side) -> bool
        {
            for (const FBarrierExclusionSpan& Ex : TyreAndTecproSpans)
            {
                if (Ex.Side == Side && StM >= Ex.StartM && StM <= Ex.EndM) return true;
            }
            return false;
        };

        constexpr double MaxArmcoWallDistCm = 3400.0;
        constexpr double MinArmcoClearFromEdgeCm = 380.0;
        constexpr double MaxBarrierProximityM = 1.35;
        for (int32 K = 0; K < Samples; K += 2)
        {
            const int32 KNext = (K + 2) % Samples;
            const double StM = double(K) * 2.0;
            for (int32 Side : {-1, +1})
            {
                // Skip Hamilton Straight concrete pit wall (L50) & corner tyre-stack / Tecpro faces
                if (Side > 0 && (K < 120 || K > 2850)) continue;
                if (IsExcludedByTyreOrTecpro(StM, Side)) continue;

                const int32 SideIdx = (Side > 0) ? 1 : 0;
                const double Wall0 = Course.Wall(K, SideIdx);
                const double Wall1 = Course.Wall(KNext, SideIdx);
                if (Wall0 > MaxArmcoWallDistCm || Wall0 < Course.Width(K) + MinArmcoClearFromEdgeCm) continue;
                if (Wall1 > MaxArmcoWallDistCm || Wall1 < Course.Width(KNext) + MinArmcoClearFromEdgeCm) continue;
                if (FMath::Abs(Wall1 - Wall0) > 160.0) continue; // Skip abrupt wall-recess transitions

                const FVector Base0 = Course.Offset(K, double(Side) * (Wall0 + TrackSceneryMetrics::ArmcoWBeamWallOffsetCm), 0.0);
                const FVector Base1 = Course.Offset(KNext, double(Side) * (Wall1 + TrackSceneryMetrics::ArmcoWBeamWallOffsetCm), 0.0);
                const FVector MidXY = 0.5 * (Base0 + Base1);
                const uint8 MidFlags = Mask.SampleFlags(MidXY.X, MidXY.Y);
                if ((MidFlags & (FVenueGroundMask::FlagRoad | FVenueGroundMask::FlagPaved)) != 0u) continue;
                if (Mask.BarrierDistM(MidXY.X, MidXY.Y) > MaxBarrierProximityM) continue;

                const FVector P0(Base0.X, Base0.Y, Elev.GroundElevationCm(Base0.X, Base0.Y) + FieldHeight);
                const FVector P1(Base1.X, Base1.Y, Elev.GroundElevationCm(Base1.X, Base1.Y) + FieldHeight);
                const FVector Mid = 0.5 * (P0 + P1);
                const FRotator DirRot = (P1 - P0).GetSafeNormal().Rotation();
                const double Yaw = DirRot.Yaw + (Side > 0 ? 180.0 : 0.0);
                const double Pitch = (Side > 0) ? -DirRot.Pitch : DirRot.Pitch;
                Plants.SilverstoneArmcoWBeams.Emplace(
                    FRotator(FMath::Clamp(Pitch, -TrackSceneryMetrics::ArmcoWBeamMaxPitchDeg, TrackSceneryMetrics::ArmcoWBeamMaxPitchDeg), Yaw, 0.0),
                    Mid, FVector::OneVector);
            }
        }
    }

    // Wave 2A: Continuous FIA-style non-trademarked trackside Armco sponsor boards along key Silverstone straights!
    // Placed cleanly on the track-facing side of the outer Armco/concrete wall (Wall - 14 cm, zero collision, strictly outside road/kerbs!)
    struct FSilverstoneSponsorRun { double StartM; double EndM; int32 Side; };
    static constexpr FSilverstoneSponsorRun SponsorRuns[] = {
        {   5.0,  220.0, -1 }, // Hamilton Straight left approach to Abbey
        { 980.0, 1660.0, -1 }, // Wellington Straight outer Armco
        {1020.0, 1580.0, +1 }, // Wellington Straight inner Armco
        {2540.0, 2820.0, -1 }, // National Pit Straight approaching Copse
        {3920.0, 4720.0, -1 }, // Hangar Straight left Armco
        {3960.0, 4680.0, +1 }, // Hangar Straight right Armco
        {5140.0, 5340.0, +1 }, // Stowe-to-Vale straight
        {5620.0, 5880.0, -1 }, // Club exit onto Hamilton Straight
    };
    int32 BoardSeq = 0;
    for (const FSilverstoneSponsorRun& Run : SponsorRuns)
    {
        for (double StM = Run.StartM; StM <= Run.EndM; StM += 6.15)
        {
            const int32 K = Course.Sample(StM * 100.0);
            const int32 KNext = (K + 3) % Samples;
            const double Wall = Course.Wall(K, Run.Side > 0 ? 1 : 0);
            const double HalfW = Course.Width(K);
            if (Wall > 3400.0 || Wall < HalfW + 380.0) continue;
            const double Lat0 = Wall - 14.0;
            const double Lat1 = FMath::Max(Course.Width(KNext) + 360.0, Course.Wall(KNext, Run.Side > 0 ? 1 : 0) - 14.0);
            const FVector P0 = Course.Offset(K, double(Run.Side) * Lat0, 0.0);
            const uint8 F = Mask.SampleFlags(P0.X, P0.Y);
            if ((F & FVenueGroundMask::FlagRoad) != 0) continue;
            if (Mask.BarrierDistM(P0.X, P0.Y) > 2.4) continue;
            const double Z0 = Elev.GroundElevationCm(P0.X, P0.Y) + FieldHeight + 4.0;
            const FVector P1 = Course.Offset(KNext, double(Run.Side) * Lat1, 0.0);
            const double Z1 = Elev.GroundElevationCm(P1.X, P1.Y) + FieldHeight + 4.0;
            const FRotator Rot = (FVector(P1.X, P1.Y, Z1) - FVector(P0.X, P0.Y, Z0)).GetSafeNormal().Rotation();
            const FTransform Xf(FRotator(FMath::Clamp(Rot.Pitch, -8.0, 8.0), Rot.Yaw, 0.0), FVector(P0.X, P0.Y, Z0), FVector::OneVector);
            switch (BoardSeq++ % 4)
            {
            case 0: Plants.SponsorSilverstone.Add(Xf); break;
            case 1: Plants.SponsorUnrealTour.Add(Xf);  break;
            case 2: Plants.SponsorGPSeries.Add(Xf);    break;
            default: Plants.SponsorChrono.Add(Xf);     break;
            }
        }
    }

    // Track 1.1 Wave 1: Continuous Pure-Visual Spline-Extruded Concrete Gravel Retaining Lips
    // Replaces discrete 4 m ISM blocks (eliminates 0.4-1.5 m corner gaps, exposed <= 5.0 cm, buried 4.0 cm, NoCollision!)
    {
        struct FSilvGravelEdge { double StartM, EndM; int32 Side; };
        static constexpr FSilvGravelEdge GravelZones[] = {
            { 240.0,  365.0, -1 }, {1770.0, 1920.0, +1 }, {2865.0, 3055.0, -1 },
            {3615.0, 3860.0, -1 }, {4825.0, 5060.0, -1 }, {5500.0, 5710.0, -1 },
        };
        for (const FSilvGravelEdge& G : GravelZones)
        {
            TArray<double> RawSt, RawLat;
            for (double StM = G.StartM; StM <= G.EndM; StM += 2.0)
            {
                const int32 K = Course.Sample(StM * 100.0);
                const double HalfW = Course.Width(K);
                const double Wall = Course.Wall(K, G.Side > 0 ? 1 : 0);
                double EdgeLat = -1.0;
                for (double Off = HalfW + 240.0; Off <= Wall - 180.0; Off += 35.0)
                {
                    const FVector Probe = Course.Offset(K, double(G.Side) * Off, 0.0);
                    if ((Mask.SampleFlags(Probe.X, Probe.Y) & FVenueGroundMask::FlagGravel) != 0)
                    {
                        EdgeLat = Off;
                        break;
                    }
                }
                if (EdgeLat > 0.0)
                {
                    RawSt.Add(StM);
                    RawLat.Add(EdgeLat);
                }
                else if (RawSt.Num() >= 2)
                {
                    // Flush current continuous sub-run before any gravel gap
                    TArray<FVector> LipPts;
                    LipPts.Reserve(RawSt.Num());
                    for (int32 i = 0; i < RawSt.Num(); ++i)
                    {
                        const double SmLat = (i > 0 && i + 1 < RawLat.Num())
                            ? (0.25 * RawLat[i - 1] + 0.50 * RawLat[i] + 0.25 * RawLat[i + 1])
                            : RawLat[i];
                        const int32 Ks = Course.Sample(RawSt[i] * 100.0);
                        const FVector P = Course.Offset(Ks, double(G.Side) * SmLat, 0.0);
                        LipPts.Emplace(P.X, P.Y, Elev.GroundElevationCm(P.X, P.Y) - 1.5);
                    }
                    AppendContinuousGravelRetainingLip(Plants.Wave3.ContinuousGravelLips, LipPts);
                    RawSt.Reset();
                    RawLat.Reset();
                }
            }
            if (RawSt.Num() >= 2)
            {
                TArray<FVector> LipPts;
                LipPts.Reserve(RawSt.Num());
                for (int32 i = 0; i < RawSt.Num(); ++i)
                {
                    const double SmLat = (i > 0 && i + 1 < RawLat.Num())
                        ? (0.25 * RawLat[i - 1] + 0.50 * RawLat[i] + 0.25 * RawLat[i + 1])
                        : RawLat[i];
                    const int32 Ks = Course.Sample(RawSt[i] * 100.0);
                    const FVector P = Course.Offset(Ks, double(G.Side) * SmLat, 0.0);
                    LipPts.Emplace(P.X, P.Y, Elev.GroundElevationCm(P.X, P.Y) - 1.5);
                }
                AppendContinuousGravelRetainingLip(Plants.Wave3.ContinuousGravelLips, LipPts);
            }
        }
    }

    // Track 1.1 Wave 1: Blind-zone-culled understory (wall-behind barrier loop removed; composite 4-5 m clusters
    // are placed directly at exposed parkland tree roots in Countryside() for higher visual ROI & lower NaniteVB!)
}

// P1.3: Scatter 3D Nanite British hawthorn hedgerow strips right along M_Verge's exact
// 235 m warped Voronoi outfield pasture boundaries (205..1,150 m outside the circuit)
// so elevated & aerial views read lush 3D countryside field borders with zero flat polygon edges.
void PopulateOutfieldHedgerows(FRoadside& Plants, const FCountryside& Land, const FVenueGroundMask* Mask)
{
    auto Frac = [](double V) { return V - FMath::FloorToDouble(V); };
    auto H21 = [&Frac](double Px, double Py) -> double
    {
        double X = Frac(Px * 127.1);
        double Y = Frac(Py * 311.7);
        const double Dot = X * (X + 34.7) + Y * (Y + 34.7);
        X += Dot; Y += Dot;
        return Frac(X * Y);
    };
    auto H22 = [&Frac](double Px, double Py) -> FVector2D
    {
        double Ax = Frac(Px * 123.34), Ay = Frac(Py * 234.34), Az = Frac(Px * 345.65);
        const double D = Ax * (Ax + 34.45) + Ay * (Ay + 34.45) + Az * (Az + 34.45);
        Ax += D; Ay += D; Az += D;
        return FVector2D(Frac(Ax * Ay), Frac(Ay * Az));
    };
    auto VN = [&H21](double Px, double Py) -> double
    {
        const double Ix = FMath::FloorToDouble(Px), Iy = FMath::FloorToDouble(Py);
        double Fx = Px - Ix, Fy = Py - Iy;
        Fx = Fx * Fx * (3.0 - 2.0 * Fx);
        Fy = Fy * Fy * (3.0 - 2.0 * Fy);
        const double A = H21(Ix, Iy), B = H21(Ix + 1.0, Iy);
        const double C = H21(Ix, Iy + 1.0), D = H21(Ix + 1.0, Iy + 1.0);
        return FMath::Lerp(FMath::Lerp(A, B, Fx), FMath::Lerp(C, D, Fx), Fy);
    };
    auto FBM = [&VN](double Px, double Py) -> double
    {
        return 0.55 * VN(Px, Py) + 0.28 * VN(Px * 2.03 + 13.1, Py * 2.03 + 13.1)
             + 0.17 * VN(Px * 4.07 + 5.3, Py * 4.07 + 5.3);
    };

    // Sample outfield grid at 22 m spacing across [-1500..+2400 m] x [-1600..+1600 m]
    constexpr double StepCm = 2200.0;
    for (double Y = -155000.0; Y <= 155000.0; Y += StepCm)
    {
        for (double X = -145000.0; X <= 235000.0; X += StepCm)
        {
            if (Land.Inside(X, Y)) continue;
            const double Dist = Land.Distance(X, Y);
            if (Dist < 21000.0 || Dist > 118000.0) continue;

            const double Ux = X * 0.01, Uy = Y * 0.01;
            const double Wx = (FBM(Ux * 0.0028 + 4.7, Uy * 0.0028 + 4.7) - 0.5) * 165.0;
            const double Wy = (FBM(Ux * 0.0028 + 29.3, Uy * 0.0028 + 29.3) - 0.5) * 165.0;
            const double Qx = (Ux + Wx) / 235.0;
            const double Qy = (Uy + Wy) / 235.0;
            const double Ipx = FMath::FloorToDouble(Qx), Ipy = FMath::FloorToDouble(Qy);
            const double Fpx = Qx - Ipx, Fpy = Qy - Ipy;

            double D1 = 8.0, D2 = 8.0;
            FVector2D P1(0, 0), P2(0, 0);
            for (int32 Oy = -1; Oy <= 1; ++Oy)
            {
                for (int32 Ox = -1; Ox <= 1; ++Ox)
                {
                    const FVector2D O = FVector2D(0.14, 0.14) + 0.72 * H22(Ipx + Ox, Ipy + Oy);
                    const FVector2D Diff(double(Ox) + O.X - Fpx, double(Oy) + O.Y - Fpy);
                    const double D = Diff.SizeSquared();
                    if (D < D1) { D2 = D1; P2 = P1; D1 = D; P1 = Diff; }
                    else if (D < D2) { D2 = D; P2 = Diff; }
                }
            }
            const double BorderDistM = (FMath::Sqrt(D2) - FMath::Sqrt(D1)) * 235.0;
            if (BorderDistM > 6.5) continue;

            // Slight natural gaps for farm gates (~15%) so hedgerows look genuinely organic
            const double GateHash = H21(FMath::FloorToDouble(Ux * 0.05), FMath::FloorToDouble(Uy * 0.05));
            if (GateHash < 0.16) continue;

            // Align strip tangentially along the Voronoi cell boundary (perpendicular to P2 - P1)
            const FVector2D Normal = (P2 - P1).GetSafeNormal();
            const double YawDeg = FMath::RadiansToDegrees(FMath::Atan2(-Normal.X, Normal.Y));
            const double Z = TerrainSurfaceZCm(X, Y, Mask, Dist, false) - 24.0;
            const double Jitter = H21(Ux * 0.13, Uy * 0.17);
            const double Sx = 1.85 + 0.75 * Jitter;
            const double Sy = 0.95 + 0.40 * Frac(Jitter * 7.3);
            const double Sz = 0.90 + 0.45 * Frac(Jitter * 13.7);
            Plants.Hedgerows.Emplace(FRotator(0.0, YawDeg, 0.0), FVector(X, Y, Z), FVector(Sx, Sy, Sz));
        }
    }
}

void HayBales(FRoadside& Plants, const FCountryside& Land, const FVenueGroundMask* Mask)
{
    auto Hash = [](int32 X, int32 Y, uint32 Seed)
    {
        uint32 H = uint32(X) * 374761393u + uint32(Y) * 668265263u + Seed * 2246822519u;
        H = (H ^ (H >> 13)) * 1274126177u;
        return double((H ^ (H >> 16)) & 0xFFFFFFu) / 16777215.;
    };
    for (int32 Ix = -22; Ix <= 50; ++Ix)
        for (int32 Iy = -32; Iy <= 32; ++Iy)
        {
            const double X = Ix * 3500., Y = Iy * 3500.;
            if (Land.Inside(X, Y)) continue;
            const double Dist = Land.Distance(X, Y);
            if (Dist < 20000. || Dist > 62000.) continue;
            if (Hash(Ix, Iy, 17u) > .11) continue;
            const double Z = TerrainSurfaceZCm(X, Y, Mask, Dist, false) - 12.;
            const double Yaw = Hash(Ix, Iy, 31u) * 360.;
            const double S = .85 + .3 * Hash(Ix, Iy, 53u);
            if (Hash(Ix, Iy, 71u) < .5)
                Plants.HayRound.Emplace(FRotator(0, Yaw, 0), FVector(X, Y, Z), FVector(S, S, S));
            else
            {
                const double A = Yaw * UE_DOUBLE_PI / 180.;
                const FVector Along(FMath::Cos(A), FMath::Sin(A), 0);
                Plants.HaySquare.Emplace(FRotator(0, Yaw, 0), FVector(X, Y, Z), FVector(S, S, S));
                Plants.HaySquare.Emplace(FRotator(0, Yaw + Hash(Ix, Iy, 97u) * 16. - 8., 0),
                                         FVector(X, Y, Z) + Along * (92. * S), FVector(S, S, S));
            }
        }
}

// Curated true-3D woodland groves on infield landscaped mounds & distant Northamptonshire hillcrests.
void PopulateWoodlandGroves(FRoadside& Plants, const FCountryside& Land, FRandomStream& Rand, const FVenueGroundMask* Mask)
{
    struct FCopse { double CX, CY, Rad; int32 Count; bool bFar; };
    static constexpr FCopse InfieldCopses[] = {
        // Infield viewing mounds & parkland edges (verified clear of roads, aprons & runways)
        {-8500.,   34500.,  7200., 38, false}, // West-south mound grove
        {26500.,   27500.,  7400., 42, false}, // East-south mound grove
        {57500.,   -8500.,  7800., 48, false}, // Mid-north parkland grove (between Abbey & Wellington)
        {97500.,  -36500.,  6600., 34, false}, // Upper-right knoll grove (toward Woodcote)
        {-7500.,   15500.,  4800., 22, false}, // Parkland belt south of Wing Paddock
        {30500.,    5500.,  4600., 20, false}, // Farm infield grove
        {44000.,  -18000.,  5000., 32, false}, // North parkland trees (grass clear of National link L55)
        {106500.,    2500.,  5200., 24, false}, // Heritage National south woodland belt
        { 69000.,  -18500.,  5200., 28, false}, // Brooklands approach infield woodland (grass clear of National link L55)
    };
    for (const FCopse& C : InfieldCopses)
    {
        for (int32 I = 0; I < C.Count; ++I)
        {
            const double A = Rand.FRand() * Tau;
            const double R = FMath::Sqrt(Rand.FRand()) * C.Rad;
            const double X = C.CX + FMath::Cos(A) * R;
            const double Y = C.CY + FMath::Sin(A) * R;
            const bool bIn = Land.Inside(X, Y);
            const double Dist = Land.Distance(X, Y);
            if (Dist < 5800.) continue;
            const FVector Root(X, Y, TerrainSurfaceZCm(X, Y, Mask, Dist, bIn) - 18.);
            const double Height = Rand.FRandRange(720., 1480.);
            const bool bPine = Rand.FRand() < 0.08;
            const int32 Species = Rand.FRand() < 0.06 ? 1 : (Rand.FRand() < 0.48 ? 2 : 0);
            const bool bFarTree = C.bFar || (Dist > 13500.);
            const bool bMidTree = !bFarTree && (Dist > 7200.);
            Plants.Plant(Root, Height, bPine, Species, bFarTree, bMidTree);
            if (Rand.FRand() < 0.45)
            {
                const double SX = X + Rand.FRandRange(-280., 280.);
                const double SY = Y + Rand.FRandRange(-280., 280.);
                Plants.Plant(FVector(SX, SY, TerrainSurfaceZCm(SX, SY, Mask, Dist, bIn) - 16.),
                             Rand.FRandRange(130., 260.), false, 0, false);
            }
        }
    }

    // Outfield rolling hillcrest 3D woodland copses (700 m to 2.6 km outside the circuit)
    // Gives every trackside & aerial horizon rich 3D tree silhouettes with zero 2D cards.
    const FVector2D VenueCenter(45000., 0.);
    for (int32 Ring = 0; Ring < 2; ++Ring)
    {
        const int32 Copses = Ring == 0 ? 34 : 38;
        const double MinR = Ring == 0 ? 115000. : 185000.;
        const double MaxR = Ring == 0 ? 165000. : 275000.;
        for (int32 C = 0; C < Copses; ++C)
        {
            const double BaseAng = (C + Rand.FRandRange(-0.35, 0.35)) * Tau / Copses;
            const double BaseR = Rand.FRandRange(MinR, MaxR);
            const double CX = VenueCenter.X + FMath::Cos(BaseAng) * BaseR;
            const double CY = VenueCenter.Y + FMath::Sin(BaseAng) * BaseR;
            if (Land.Inside(CX, CY) || Land.Distance(CX, CY) < 34000.) continue;
            const int32 TreesInCopse = Rand.RandRange(10, 18);
            const double Spread = Rand.FRandRange(6500., 13500.);
            for (int32 T = 0; T < TreesInCopse; ++T)
            {
                const double A = Rand.FRand() * Tau;
                const double R = FMath::Sqrt(Rand.FRand()) * Spread;
                const double X = CX + FMath::Cos(A) * R;
                const double Y = CY + FMath::Sin(A) * R;
                const double Dist = Land.Distance(X, Y);
                if (Dist < 32000.) continue;
                const FVector Root(X, Y, TerrainSurfaceZCm(X, Y, Mask, Dist, false) - 24.);
                const double Height = Rand.FRandRange(950., 1850.);
                const bool bPine = Rand.FRand() < 0.14;
                const int32 Species = Rand.FRand() < 0.45 ? 2 : 0;
                Plants.Plant(Root, Height, bPine, Species, true);
            }
        }
    }
}
}

double TerrainStretchCoord(double U, double Center, double InnerHalf, double OuterHalf)
{
    const double A = FMath::Abs(U);
    const double S = U < 0. ? -1. : 1.;
    constexpr double Split = 0.66;
    if (A <= Split)
        return Center + S * (A / Split) * InnerHalf;
    const double T = (A - Split) / (1. - Split);
    return Center + S * (InnerHalf + (OuterHalf - InnerHalf) * (0.28 * T + 0.72 * T * T));
}

void MarkSilverstoneSceneryInGroundMask(const FLayout& Course, FVenueGroundMask& InOutMask)
{
    const FCountryside Land(Course);
    FBatch InfieldPaving;
    BuildInfieldPaving(InfieldPaving);
    FRoadside Plants;
    PopulateInfieldArchitecture(Plants, Land, Course);
    TracksideProps(Plants, Course);
    InOutMask.MarkBatch(InfieldPaving, FVenueGroundMask::FlagPaved);
    Plants.MarkGroundMask(InOutMask);
}

void Countryside(const FLayout& Course, UProceduralMeshComponent* Scene, const TArray<FVector>& TreeSites,
                 FBatch& Fields, FBatch& InfieldPaving, const FSceneryCollisionSink* CollisionSink,
                 FVenueGroundMask* GroundMask, bool bHasNaniteNearTerrain, FBatch* OutTerrainCollision)
{
    const FCountryside Land(Course);
    BuildInfieldPaving(InfieldPaving);

    FRoadside Plants;
    PopulateInfieldArchitecture(Plants, Land, Course);
    TracksideProps(Plants, Course);

    if (GroundMask)
    {
        if (!GroundMask->bBuilt)
        {
            GroundMask->MarkBatch(InfieldPaving, FVenueGroundMask::FlagPaved);
            Plants.MarkGroundMask(*GroundMask);
            GroundMask->Finalize();
        }
        PopulateArmcoPostsOnBarriers(Plants, Course, *GroundMask);
    }

    HayBales(Plants, Land, GroundMask);
    Terrain(Land, Fields, GroundMask, bHasNaniteNearTerrain, OutTerrainCollision);

    // Replace 100% of Silverstone's venue tree belt sites with true-3D Nanite trees
    // (ZERO 2D billboards / crossed cards!). Use a 12 m spatial hash cell so dense
    // overlapping sites thin cleanly while preserving full continuous tree-belt silhouettes.
    FRandomStream Random(2024);
    TSet<FIntPoint> OccupiedCells;
    OccupiedCells.Reserve(TreeSites.Num());
    constexpr double CellCm = 1200.;
    for (const FVector& Site : TreeSites)
    {
        const FIntPoint Cell(FMath::FloorToInt(Site.X / CellCm), FMath::FloorToInt(Site.Y / CellCm));
        if (OccupiedCells.Contains(Cell)) continue;
        OccupiedCells.Add(Cell);

        const bool bIn = Land.Inside(Site.X, Site.Y);
        const double Dist = Land.Distance(Site.X, Site.Y);
        const FVector Root(Site.X, Site.Y, TerrainSurfaceZCm(Site.X, Site.Y, GroundMask, Dist, bIn) - 10.);
        const double Height = Random.FRandRange(700., 1580.);
        const bool bPine = Random.FRand() < 0.14;
        // Wave 2A realistic British parkland mix: beech, old oak, silver birch & botanical spruce
        int32 Species = 0;
        if (!bPine)
        {
            const double Pick = Random.FRand();
            Species = Pick < 0.05 ? 1 : (Pick < 0.27 ? 3 : (Pick < 0.64 ? 2 : 0));
        }
        // T2.6: Tighten near shadow-casting trees to <= 72 m (visible to driver), keep 72..135 m as
        // shadowless CC-BY botanical, and route > 135 m to 100% opaque Nanite far woodland crowns.
        const bool bFarSite = Dist > 13500.;
        const bool bMidSite = !bFarSite && Dist > 7200.;
        Plants.Plant(Root, Height, bPine, Species, bFarSite, bMidSite);

        // Add multi-story Hybrid EdgeSaplings (<= 64 m, bCastShadow=false, 180..280 m cull) + woodland shrubs
        if (!bFarSite && Dist <= 6400. && Plants.EdgeSaplings.Num() < 850 && Random.FRand() < 0.70)
        {
            const double Ang = Random.FRandRange(0.0, TWO_PI);
            const double Rad = Random.FRandRange(180.0, 420.0);
            const double SX = Site.X + FMath::Cos(Ang) * Rad;
            const double SY = Site.Y + FMath::Sin(Ang) * Rad;
            if (!GroundMask || GroundMask->SampleFlags(SX, SY) == 0u)
            {
                const double ScZ = Random.FRandRange(0.72, 1.18);
                const double ScXY = ScZ * Random.FRandRange(0.92, 1.20);
                Plants.EdgeSaplings.Emplace(
                    FRotator(Random.FRandRange(-2.5, 2.5), Random.FRandRange(-180.0, 180.0), Random.FRandRange(-2.5, 2.5)),
                    FVector(SX, SY, TerrainSurfaceZCm(SX, SY, GroundMask, Dist, bIn) - 18.0),
                    FVector(ScXY, ScXY, ScZ));
            }
        }
        if (!bFarSite && Random.FRand() < 0.58)
        {
            for (int32 I = -1; I <= 1; I += 2)
            {
                const double SX = Site.X + I * 190. + Random.FRandRange(-75., 75.);
                const double SY = Site.Y + Random.FRandRange(-175., 175.);
                Plants.Plant(FVector(SX, SY, TerrainSurfaceZCm(SX, SY, GroundMask, Dist, bIn) - 12.),
                             Random.FRandRange(130., 230.), false);
            }
        }
        // Track 3.1 Wave 2: Raise Silverstone understory cluster cap from 420 -> 1,600 for lush woodland edges
        if (!bFarSite && Dist < 18000. && (!GroundMask || GroundMask->SampleFlags(Site.X, Site.Y) == 0u))
        {
            for (int32 Cl = 0; Cl < 3; ++Cl)
            {
                const int32 TotalClusters = Plants.Wave3.UnderstoryClusterA.Num()
                    + Plants.Wave3.UnderstoryClusterB.Num() + Plants.Wave3.UnderstoryClusterC.Num();
                if (TotalClusters >= 1600) break;
                const double Ang = Random.FRandRange(0.0, TWO_PI);
                const double Rad = (Cl == 0) ? Random.FRandRange(40.0, 140.0) : Random.FRandRange(180.0, 460.0);
                const double CX = Site.X + FMath::Cos(Ang) * Rad;
                const double CY = Site.Y + FMath::Sin(Ang) * Rad;
                if (GroundMask && GroundMask->SampleFlags(CX, CY) != 0u) continue;
                const double CZ = TerrainSurfaceZCm(CX, CY, GroundMask, Dist, bIn) + 6.0;
                const double CS = Random.FRandRange(0.86, 1.26);
                const FTransform CXf(FRotator(0.0, Random.FRandRange(0.0, 360.0), 0.0),
                    FVector(CX, CY, CZ), FVector(CS, CS, Random.FRandRange(0.86, 1.18)));
                const float PickC = Random.FRand();
                if (PickC < 0.36f) Plants.Wave3.UnderstoryClusterA.Add(CXf);
                else if (PickC < 0.68f) Plants.Wave3.UnderstoryClusterB.Add(CXf);
                else Plants.Wave3.UnderstoryClusterC.Add(CXf);
            }
        }
        if (!bFarSite && Random.FRand() < 0.06)
            Plants.Ledges.Emplace(FRotator(0, Random.FRand() * 360., 0), Root - FVector(0, 0, 62), FVector(.24, .28, .12));
    }

    PopulateWoodlandGroves(Plants, Land, Random, GroundMask);
    PopulateOutfieldHedgerows(Plants, Land, GroundMask);
    Plants.Publish(Scene, CollisionSink);
    if (GroundMask && GroundMask->bBuilt)
        ScatterTracksideGrass(Course, Scene, *GroundMask);
}

void BuildSilverstoneHorizonTerrainSkirt(const FLayout& Course,
                                         const FVenueGroundMask* GroundMask,
                                         FBatch& OutSkirt)
{
    const FCountryside Land(Course);

    // Sample the exact outer boundary of Silverstone Terrain() so the pure-visual
    // +/-4.5 km outer farmland horizon skirt stitches watertight with 0.00 mm seam!
    constexpr int32 PerimSamplesPerSide = 48;
    const double MinX = SilverstoneTerrainCenterXCm - SilverstoneTerrainOuterHalfXCm;
    const double MaxX = SilverstoneTerrainCenterXCm + SilverstoneTerrainOuterHalfXCm;
    const double MinY = SilverstoneTerrainCenterYCm - SilverstoneTerrainOuterHalfYCm;
    const double MaxY = SilverstoneTerrainCenterYCm + SilverstoneTerrainOuterHalfYCm;

    auto EvalPerimPt = [&](double X, double Y) -> FVector
    {
        const double Dist = Land.Distance(X, Y);
        const double Z = TerrainSurfaceZCm(X, Y, GroundMask, Dist, false);
        return FVector(X, Y, Z);
    };

    TArray<FVector> Perimeter;
    Perimeter.Reserve(PerimSamplesPerSide * 4);
    for (int32 i = 0; i < PerimSamplesPerSide; ++i)
        Perimeter.Add(EvalPerimPt(FMath::Lerp(MinX, MaxX, double(i) / double(PerimSamplesPerSide)), MinY));
    for (int32 i = 0; i < PerimSamplesPerSide; ++i)
        Perimeter.Add(EvalPerimPt(MaxX, FMath::Lerp(MinY, MaxY, double(i) / double(PerimSamplesPerSide))));
    for (int32 i = 0; i < PerimSamplesPerSide; ++i)
        Perimeter.Add(EvalPerimPt(FMath::Lerp(MaxX, MinX, double(i) / double(PerimSamplesPerSide)), MaxY));
    for (int32 i = 0; i < PerimSamplesPerSide; ++i)
        Perimeter.Add(EvalPerimPt(MinX, FMath::Lerp(MaxY, MinY, double(i) / double(PerimSamplesPerSide))));

    const int32 N = Perimeter.Num();
    const FVector2D Center(SilverstoneTerrainCenterXCm, SilverstoneTerrainCenterYCm);
    const double OuterHalfX = SilverstoneTerrainOuterHalfXCm + TrackSceneryMetrics::HorizonSkirtHalfExtentCm;
    const double OuterHalfY = SilverstoneTerrainOuterHalfYCm + TrackSceneryMetrics::HorizonSkirtHalfExtentCm;
    constexpr int32 Rings = TrackSceneryMetrics::HorizonSkirtRadialRings;
    constexpr double FarmlandRidgeAmpCm = 1450.0; // Gentle Northamptonshire countryside rolling hills

    TArray<FVector2D> OuterXY;
    OuterXY.SetNumUninitialized(N);
    for (int32 i = 0; i < N; ++i)
    {
        const double Nx = (Perimeter[i].X - Center.X) / SilverstoneTerrainOuterHalfXCm;
        const double Ny = (Perimeter[i].Y - Center.Y) / SilverstoneTerrainOuterHalfYCm;
        OuterXY[i] = FVector2D(Center.X + Nx * OuterHalfX, Center.Y + Ny * OuterHalfY);
    }

    const int32 BaseVertex = OutSkirt.Points.Num();
    const int32 TotalVerts = (Rings + 1) * N;
    OutSkirt.Points.Reserve(BaseVertex + TotalVerts);
    OutSkirt.Normals.Reserve(BaseVertex + TotalVerts);
    OutSkirt.Tangents.Reserve(BaseVertex + TotalVerts);
    OutSkirt.UVs.Reserve(BaseVertex + TotalVerts);
    OutSkirt.UV1.Reserve(BaseVertex + TotalVerts);
    OutSkirt.Colors.Reserve(BaseVertex + TotalVerts);
    OutSkirt.Indices.Reserve(OutSkirt.Indices.Num() + Rings * N * 6);

    const FColor FarmlandTint = Turf.ToFColor(false);
    for (int32 R = 0; R <= Rings; ++R)
    {
        const double U = double(R) / double(Rings);
        const double T = FMath::Pow(U, 1.80);
        const double Env = T * T * (3.0 - 2.0 * T);
        for (int32 i = 0; i < N; ++i)
        {
            const FVector& P0 = Perimeter[i];
            const double X = FMath::Lerp(P0.X, OuterXY[i].X, T);
            const double Y = FMath::Lerp(P0.Y, OuterXY[i].Y, T);
            const double XKm = X * 1e-5;
            const double YKm = Y * 1e-5;
            const double Wave =
                0.55 * FMath::Sin(XKm * 1.15 + 0.45 * YKm) * FMath::Cos(YKm * 1.05 - 0.30 * XKm) +
                0.30 * FMath::Sin(XKm * 2.25 - YKm * 1.85 + 0.8) +
                0.15 * FMath::Cos(XKm * 3.60 + YKm * 3.10 - 0.5);
            const double Z = P0.Z + Env * FarmlandRidgeAmpCm * (0.25 + 0.75 * Wave);
            const double HillFactor = FMath::SmoothStep(1800.0, 6500.0, FMath::Max(0.0, Z - FieldHeight));

            OutSkirt.Points.Emplace(X, Y, Z);
            OutSkirt.Normals.Add(FVector::UpVector);
            OutSkirt.Tangents.Emplace(FVector::ForwardVector, false);
            OutSkirt.UVs.Emplace(X * 0.01, Y * 0.01);
            // UV1.x = 0.0 -> Northamptonshire farmland patchwork fields in M_Verge; UV1.y = -HillFactor
            OutSkirt.UV1.Emplace(0.0, -HillFactor);
            OutSkirt.Colors.Add(FarmlandTint);
        }
    }

    for (int32 R = 0; R < Rings; ++R)
    {
        const int32 Row0 = BaseVertex + R * N;
        const int32 Row1 = BaseVertex + (R + 1) * N;
        for (int32 i = 0; i < N; ++i)
        {
            const int32 Inext = (i + 1) % N;
            const int32 A = Row0 + i;
            const int32 B = Row0 + Inext;
            const int32 C = Row1 + Inext;
            const int32 D = Row1 + i;
            const FVector Cross = (OutSkirt.Points[B] - OutSkirt.Points[A]) ^ (OutSkirt.Points[C] - OutSkirt.Points[A]);
            if (Cross.Z <= 0.0)
            {
                OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(B); OutSkirt.Indices.Add(C);
                OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(C); OutSkirt.Indices.Add(D);
            }
            else
            {
                OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(C); OutSkirt.Indices.Add(B);
                OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(D); OutSkirt.Indices.Add(C);
            }
            const FVector TriN = (Cross.Z <= 0.0 ? -Cross : Cross).GetSafeNormal();
            if (TriN.Z > 0.1)
            {
                OutSkirt.Normals[A] += TriN;
                OutSkirt.Normals[B] += TriN;
                OutSkirt.Normals[C] += TriN;
                OutSkirt.Normals[D] += TriN;
            }
        }
    }
    for (int32 V = BaseVertex; V < OutSkirt.Normals.Num(); ++V)
    {
        OutSkirt.Normals[V] = OutSkirt.Normals[V].GetSafeNormal();
    }
}
}
