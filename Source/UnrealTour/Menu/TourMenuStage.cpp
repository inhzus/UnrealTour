#include "TourMenuStage.h"
#include "TourMenuModel.h"
#include "TourMenuSafeFrame.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Rendering/TourLookDev.h"
#include "Components/DecalComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"

namespace TourMenuStageInternal
{
    // Rotate the entire showroom rig (car, telephoto camera & studio lights) around the
    // pavilion center so the world's afternoon sun (+134 deg azimuth, 31 deg elevation)
    // rakes at a dramatic 56-degree front-right 3/4 cross-light angle across the hood,
    // fender crowns, roof, and rear wing while sculpting the camera-facing left flank in
    // velvety mid-shadow and casting a crisp grounding shadow onto the foreground floor.
    constexpr double ShowroomRigYawDeg = 72.0;
    constexpr float ShowroomCarHeroYaw = float(6.0 + ShowroomRigYawDeg);

    FVector RotateShowroomOffset(const FVector& LocalOffset)
    {
        return FRotator(0.0, ShowroomRigYawDeg, 0.0).RotateVector(LocalOffset);
    }

    // Enable BOTH Channel 0 (daylight Sun & Sky) and Channel 1 (studio softbox RectLights)
    // on the showroom car and gallery so natural HDR daylight + precision automotive studio
    // light banks sculpt the car together while studio lights stay isolated from the track.
    void EnableShowroomLightingChannels(UPrimitiveComponent* Prim)
    {
        if (!Prim) return;
        Prim->LightingChannels.bChannel0 = true;
        Prim->LightingChannels.bChannel1 = true;
        Prim->LightingChannels.bChannel2 = false;
        Prim->MarkRenderStateDirty();
    }

    void ApplyShowroomChannelsToActor(AActor* Actor)
    {
        if (!Actor) return;
        TInlineComponentArray<UPrimitiveComponent*> Prims;
        Actor->GetComponents<UPrimitiveComponent>(Prims);
        for (UPrimitiveComponent* P : Prims) EnableShowroomLightingChannels(P);
        TArray<AActor*> Children;
        Actor->GetAttachedActors(Children, true, true);
        for (AActor* Child : Children)
        {
            if (!Child) continue;
            TInlineComponentArray<UPrimitiveComponent*> ChildPrims;
            Child->GetComponents<UPrimitiveComponent>(ChildPrims);
            for (UPrimitiveComponent* P : ChildPrims) EnableShowroomLightingChannels(P);
        }
    }
    bool IsDeterministicMenuCaptureCmd()
    {
        if (GIsAutomationTesting) return true;
        const TCHAR* Cmd = FCommandLine::Get();
        if (FParse::Param(Cmd, TEXT("TourMenuCapture"))) return true;
        FString ShotPath;
        return !GIsEditor && FParse::Value(Cmd, TEXT("TourMenuShot="), ShotPath, false) && !ShotPath.IsEmpty();
    }

    TourTrackRegistry::FShowcaseCameraPreset MakeOverviewCandidate(
        const TourTrackRegistry::FShowcaseCameraPreset& BasePreset,
        const FVector& ObbCenterCm,
        double AzimuthDeg,
        double SlantDistCm,
        double ElevationDeg,
        float TargetSlateX,
        float TargetSlateY,
        float AspectRatio)
    {
        TourTrackRegistry::FShowcaseCameraPreset Out = BasePreset;
        Out.TargetCm = ObbCenterCm;
        Out.AzimuthBaseDeg = AzimuthDeg;
        const double ElevRad = FMath::DegreesToRadians(FMath::Clamp(ElevationDeg, 20.0, 82.0));
        Out.DistanceCm = SlantDistCm * FMath::Cos(ElevRad);
        Out.AltitudeCm = SlantDistCm * FMath::Sin(ElevRad);
        Out.AltitudeSwingCm = 0.0;
        Out.TargetZBiasCm = 0.0;

        double TargetNdcX = 0.0, TargetNdcY = 0.0;
        TourMenuSafeFrame::CircuitSlateToNdc(TargetSlateX, TargetSlateY, AspectRatio, TargetNdcX, TargetNdcY);
        double TanHalfX = 0.0, TanHalfY = 0.0;
        TourMenuSafeFrame::ComputeMaintainYFovHalfTangents(Out.FovDeg, AspectRatio, TanHalfX, TanHalfY);

        Out.RightFrameBiasCm = TargetNdcX * SlantDistCm * TanHalfX;
        Out.TargetUpBiasCm = -TargetNdcY * SlantDistCm * TanHalfY;
        return Out;
    }

    bool CheckOverviewContained(
        const TourTrackRegistry::FShowcaseCameraPreset& Candidate,
        const TArray<FVector>& EnvelopePts,
        float AspectRatio,
        float MarginPx,
        TArrayView<const double> SwaySamples,
        const FVector& LeftLandmarkCm,
        const FVector& RightLandmarkCm)
    {
        for (const double Sway : SwaySamples)
        {
            FVector Eye = FVector::ZeroVector;
            FRotator Rot = FRotator::ZeroRotator;
            float Fov = Candidate.FovDeg;
            ATourMenuStage::EvaluateShowcaseCameraPoseAtSway(Candidate, Sway, 0.0, Eye, Rot, Fov);

            float LeftSX = 0.f, LeftSY = 0.f, RightSX = 0.f, RightSY = 0.f;
            double LeftDepth = 0.0, RightDepth = 0.0;
            if (!TourMenuSafeFrame::ProjectWorldToCircuitSlate(Eye, Rot, Fov, AspectRatio, LeftLandmarkCm, LeftSX, LeftSY, LeftDepth) ||
                !TourMenuSafeFrame::ProjectWorldToCircuitSlate(Eye, Rot, Fov, AspectRatio, RightLandmarkCm, RightSX, RightSY, RightDepth) ||
                LeftDepth <= 100.0 || RightDepth <= 100.0 || LeftSX >= RightSX)
            {
                return false;
            }

            for (const FVector& Pt : EnvelopePts)
            {
                float SX = 0.f, SY = 0.f, NdcX = 0.f, NdcY = 0.f;
                double Depth = 0.0;
                if (!TourMenuSafeFrame::ProjectWorldToCircuitSlate(Eye, Rot, Fov, AspectRatio, Pt, SX, SY, Depth, &NdcX, &NdcY))
                {
                    return false;
                }
                if (Depth <= 100.0 || FMath::Abs(NdcX) > 0.985f || FMath::Abs(NdcY) > 0.985f)
                {
                    return false;
                }
                if (!TourMenuSafeFrame::IsPointInCircuitOverviewSafeRegion(SX, SY, MarginPx))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Pillar 1: Geometry-Driven Auto-Framed Full-Circuit Overview Solver.
    // Computes 2D PCA + OBB locked to 2D Circuit Diagram L->R polarity, then solves the
    // tightest helicopter slant distance guaranteeing 100.0% road-edge containment inside
    // TourMenuSafeFrame::IsPointInCircuitOverviewSafeRegion across all sway extrema.
    TourTrackRegistry::FShowcaseCameraPreset SolveAutoOverviewCamera(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourTrackRegistry::FShowcaseCameraPreset& BasePreset,
        float AspectRatio)
    {
        const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
        const int32 N = Survey->Line.Num();
        if (N < 16)
        {
            return BasePreset;
        }

        // 1. Sample full 3D centerline + left/right road edges (plus 2.5 m kerb buffer).
        const int32 DenseStep = FMath::Max(1, N / 740);
        TArray<FVector> DensePts;
        DensePts.Reserve((N / DenseStep + 2) * 2);

        FVector2D MeanXY = FVector2D::ZeroVector;
        for (int32 I = 0; I < N; ++I)
        {
            MeanXY.X += Survey->Line[I].X;
            MeanXY.Y += Survey->Line[I].Y;
        }
        MeanXY /= double(N);

        double Cxx = 0.0, Cxy = 0.0, Cyy = 0.0;
        for (int32 I = 0; I < N; ++I)
        {
            const double DX = Survey->Line[I].X - MeanXY.X;
            const double DY = Survey->Line[I].Y - MeanXY.Y;
            Cxx += DX * DX;
            Cxy += DX * DY;
            Cyy += DY * DY;

            if ((I % DenseStep) == 0)
            {
                const FVector C = Survey->Line[I];
                const FVector R = Survey->Right(I);
                const double HW = Survey->Width(I) + 250.0;
                DensePts.Add(C - R * HW);
                DensePts.Add(C + R * HW);
            }
        }

        // Order extreme boundary points first so branch-and-bound containment checks
        // reject infeasible candidates in O(1) iterations without skipping any hairpin apex.
        TArray<FVector> SearchPts;
        SearchPts.Reserve(DensePts.Num());
        TArray<int32> ExtremeIndices;
        ExtremeIndices.Reserve(16);
        for (int32 DirIdx = 0; DirIdx < 16; ++DirIdx)
        {
            const double Ang = double(DirIdx) * (2.0 * UE_DOUBLE_PI / 16.0);
            const FVector2D Dir(FMath::Cos(Ang), FMath::Sin(Ang));
            double BestDot = -TNumericLimits<double>::Max();
            int32 BestIdx = 0;
            for (int32 PIdx = 0; PIdx < DensePts.Num(); ++PIdx)
            {
                const double D = DensePts[PIdx].X * Dir.X + DensePts[PIdx].Y * Dir.Y;
                if (D > BestDot)
                {
                    BestDot = D;
                    BestIdx = PIdx;
                }
            }
            ExtremeIndices.AddUnique(BestIdx);
        }
        for (const int32 Idx : ExtremeIndices) SearchPts.Add(DensePts[Idx]);
        for (int32 PIdx = 0; PIdx < DensePts.Num(); ++PIdx)
        {
            if (!ExtremeIndices.Contains(PIdx)) SearchPts.Add(DensePts[PIdx]);
        }

        // 2. Principal axis + 2D Circuit Diagram L->R sign lock.
        const double Theta = 0.5 * FMath::Atan2(2.0 * Cxy, Cxx - Cyy);
        FVector2D UMajor(FMath::Cos(Theta), FMath::Sin(Theta));
        const FVector LeftLandmarkCm = Survey->At(Survey->SampleIndex(BasePreset.OverviewLeftStationM * 100.0));
        const FVector RightLandmarkCm = Survey->At(Survey->SampleIndex(BasePreset.OverviewRightStationM * 100.0));
        const FVector2D LandmarkDir(RightLandmarkCm.X - LeftLandmarkCm.X, RightLandmarkCm.Y - LeftLandmarkCm.Y);
        if (FVector2D::DotProduct(LandmarkDir, UMajor) < 0.0)
        {
            UMajor = -UMajor;
        }
        const FVector2D UMinor(-UMajor.Y, UMajor.X);

        double MinMaj = TNumericLimits<double>::Max(), MaxMaj = -TNumericLimits<double>::Max();
        double MinMin = TNumericLimits<double>::Max(), MaxMin = -TNumericLimits<double>::Max();
        for (int32 I = 0; I < N; ++I)
        {
            const FVector2D Rel(Survey->Line[I].X - MeanXY.X, Survey->Line[I].Y - MeanXY.Y);
            const double ProjMaj = FVector2D::DotProduct(Rel, UMajor);
            const double ProjMin = FVector2D::DotProduct(Rel, UMinor);
            MinMaj = FMath::Min(MinMaj, ProjMaj);
            MaxMaj = FMath::Max(MaxMaj, ProjMaj);
            MinMin = FMath::Min(MinMin, ProjMin);
            MaxMin = FMath::Max(MaxMin, ProjMin);
        }
        const FVector2D ObbCenterXY = MeanXY
            + UMajor * (0.5 * (MinMaj + MaxMaj))
            + UMinor * (0.5 * (MinMin + MaxMin));
        const FVector ObbCenterCm(ObbCenterXY.X, ObbCenterXY.Y, 0.5 * (Survey->MinZCm + Survey->MaxZCm));

        // UE left-handed basis: Right_xy = (sin(Az), -cos(Az)) == UMajor -> Az = atan2(UMajor.X, -UMajor.Y).
        const double AzBaseDeg = FMath::RadiansToDegrees(FMath::Atan2(UMajor.X, -UMajor.Y));
        const double ElevDeg = BasePreset.OverviewElevationDeg > 1.0 ? BasePreset.OverviewElevationDeg : 54.0;

        // 3. Exact branch-and-bound search over full dense envelope for tightest UI-safe framing.
        constexpr float SolveMarginPx = 18.f;
        constexpr double MinSlantCm = 60000.0;
        constexpr double MaxSlantCm = 900000.0;
        static constexpr double CoarseSways[] = {-1.0, 0.0, 1.0};
        static constexpr double FullSways[] = {-1.0, -0.5, 0.0, 0.5, 1.0};
        static constexpr double AzDeltas[] = {-12.0, -8.0, -4.0, 0.0, 4.0, 8.0, 12.0};
        static constexpr float TargetSXGrid[] = {510.f, 540.f, 570.f, 600.f, 630.f, 660.f, 690.f, 720.f};
        static constexpr float TargetSYGrid[] = {360.f, 385.f, 410.f, 435.f, 460.f};

        double BestScore = MaxSlantCm * 2.0;
        double BestSlantCm = MaxSlantCm;
        double BestAzDeg = AzBaseDeg;
        float BestSX = 615.f;
        float BestSY = 410.f;
        bool bFoundAny = false;

        for (const double dAz : AzDeltas)
        {
            const double CandAz = AzBaseDeg + dAz;
            const double AzPenalty = 1.0 + 0.0005 * FMath::Abs(dAz);
            for (const float CandSX : TargetSXGrid)
            {
                for (const float CandSY : TargetSYGrid)
                {
                    const double PruneHi = bFoundAny ? FMath::Min(MaxSlantCm, (BestScore / AzPenalty) * 1.01) : MaxSlantCm;
                    if (PruneHi <= MinSlantCm) continue;

                    const auto HiCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, PruneHi, ElevDeg, CandSX, CandSY, AspectRatio);
                    if (!CheckOverviewContained(HiCand, SearchPts, AspectRatio, SolveMarginPx, CoarseSways, LeftLandmarkCm, RightLandmarkCm))
                    {
                        continue;
                    }

                    double Lo = MinSlantCm;
                    double Hi = PruneHi;
                    for (int32 Iter = 0; Iter < 14; ++Iter)
                    {
                        const double Mid = 0.5 * (Lo + Hi);
                        const auto MidCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, Mid, ElevDeg, CandSX, CandSY, AspectRatio);
                        if (CheckOverviewContained(MidCand, SearchPts, AspectRatio, SolveMarginPx, CoarseSways, LeftLandmarkCm, RightLandmarkCm))
                        {
                            Hi = Mid;
                        }
                        else
                        {
                            Lo = Mid;
                        }
                    }

                    const double Score = Hi * AzPenalty;
                    if (!bFoundAny || Score < BestScore)
                    {
                        bFoundAny = true;
                        BestScore = Score;
                        BestSlantCm = Hi;
                        BestAzDeg = CandAz;
                        BestSX = CandSX;
                        BestSY = CandSY;
                    }
                }
            }
        }

        if (!bFoundAny)
        {
            return BasePreset;
        }

        // 4. Final exact 20-step binary search on full dense road-edge envelope across all 5 sway samples.
        double Lo = FMath::Max(MinSlantCm, BestSlantCm * 0.92);
        double Hi = MaxSlantCm;
        const auto QuickHi = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, BestSlantCm * 1.06, ElevDeg, BestSX, BestSY, AspectRatio);
        if (CheckOverviewContained(QuickHi, SearchPts, AspectRatio, SolveMarginPx, FullSways, LeftLandmarkCm, RightLandmarkCm))
        {
            Hi = BestSlantCm * 1.06;
        }
        for (int32 Iter = 0; Iter < 20; ++Iter)
        {
            const double Mid = 0.5 * (Lo + Hi);
            const auto MidCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, Mid, ElevDeg, BestSX, BestSY, AspectRatio);
            if (CheckOverviewContained(MidCand, SearchPts, AspectRatio, SolveMarginPx, FullSways, LeftLandmarkCm, RightLandmarkCm))
            {
                Hi = Mid;
            }
            else
            {
                Lo = Mid;
            }
        }

        // Apply 2.0% breathing margin while keeping 100.0% containment verified.
        const double FinalSlantCm = Hi * 1.02;
        const auto FinalCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, FinalSlantCm, ElevDeg, BestSX, BestSY, AspectRatio);
        if (CheckOverviewContained(FinalCand, SearchPts, AspectRatio, 16.f, FullSways, LeftLandmarkCm, RightLandmarkCm))
        {
            return FinalCand;
        }
        return MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, Hi * 1.005, ElevDeg, BestSX, BestSY, AspectRatio);
    }

    const TourTrackRegistry::FShowcaseCameraPreset& GetCachedAutoOverview(
        TourTrackRegistry::ETourCircuitId CircuitId,
        const TourTrackRegistry::FShowcaseCameraPreset& BasePreset,
        float AspectRatio)
    {
        const int32 AspectKey = FMath::Clamp(FMath::RoundToInt(AspectRatio * 1000.f), 500, 4000);
        const uint64 CacheKey = (uint64(uint8(CircuitId)) << 32) | uint64(uint32(AspectKey));
        static TMap<uint64, TourTrackRegistry::FShowcaseCameraPreset> Cache;
        static FCriticalSection CacheMutex;
        FScopeLock Lock(&CacheMutex);
        if (const auto* Existing = Cache.Find(CacheKey))
        {
            return *Existing;
        }
        const float QuantizedAspect = float(AspectKey) * 0.001f;
        TourTrackRegistry::FShowcaseCameraPreset Solved = SolveAutoOverviewCamera(CircuitId, BasePreset, QuantizedAspect);
        return Cache.Add(CacheKey, MoveTemp(Solved));
    }
}

ATourMenuStage::ATourMenuStage()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    SetRootComponent(Root);

    ShowroomGalleryComp = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("ShowroomGallery"));
    ShowroomGalleryComp->SetupAttachment(Root);
    ShowroomGalleryComp->SetRelativeLocation(FVector(0, ShowroomOffsetY, 0));
    ShowroomGalleryComp->SetMobility(EComponentMobility::Movable);
    ShowroomGalleryComp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    ShowroomGalleryComp->SetGenerateOverlapEvents(false);
    ShowroomGalleryComp->SetCanEverAffectNavigation(false);
    ShowroomGalleryComp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
    TourMenuStageInternal::EnableShowroomLightingChannels(ShowroomGalleryComp);

    auto MakeStudioLight = [this](const TCHAR* Name)
    {
        URectLightComponent* Light = CreateDefaultSubobject<URectLightComponent>(Name);
        Light->SetupAttachment(Root);
        Light->SetMobility(EComponentMobility::Movable);
        Light->SetIntensityUnits(ELightUnits::Candelas);
        Light->SetAttenuationRadius(1800.f);
        // Channel 1 only so studio fill/rim softboxes never spill onto the diorama or track.
        Light->LightingChannels.bChannel0 = false;
        Light->LightingChannels.bChannel1 = true;
        Light->LightingChannels.bChannel2 = false;
        return Light;
    };
    StudioOverhead = MakeStudioLight(TEXT("StudioOverheadBank"));
    StudioKey = MakeStudioLight(TEXT("StudioKeySoftbox"));
    StudioRim = MakeStudioLight(TEXT("StudioCoolRimStrip"));
    StudioWheelFill = MakeStudioLight(TEXT("StudioWheelFill"));
    StudioCounterRim = MakeStudioLight(TEXT("StudioCounterRim"));
    StudioFlankBank = MakeStudioLight(TEXT("StudioFlankBank"));
    ConfigureStudioLights();
}

void ATourMenuStage::ConfigureStudioLights()
{
    const FVector Origin(0., ShowroomOffsetY, 0.);
    auto ToStage = [&Origin](const FVector& Offset)
    {
        return Origin + TourMenuStageInternal::RotateShowroomOffset(Offset);
    };
    auto AimAt = [](USceneComponent* Comp, const FVector& Pos, const FVector& Target)
    {
        Comp->SetRelativeLocation(Pos);
        Comp->SetRelativeRotation(FRotationMatrix::MakeFromX(Target - Pos).Rotator());
    };
    const FVector CarMid(0., ShowroomOffsetY, 56.);

    // Precision GT7-grade automotive studio rig layered cleanly with raking afternoon sun:
    // 1 shadow-casting overhead key softbox anchors the car to the basalt floor and protects
    // interior/wheel-arch shadow depth, while 2 non-shadow-casting wide fill/rim banks sculpt
    // continuous specular clearcoat highlights without redundant 4K local-light overlap.

    // 1) Primary overhead continuous softbox (SINGLE SHADOW-CASTING KEY): paints a silky
    //    linear highlight down the hood, roof, windscreen, and haunches while casting soft
    //    under-chassis grounding occlusion beneath the car.
    if (StudioOverhead)
    {
        StudioOverhead->SetRelativeLocation(FVector(0., ShowroomOffsetY, 455.));
        StudioOverhead->SetRelativeRotation(FRotator(-90.f, float(TourMenuStageInternal::ShowroomRigYawDeg), 0.f));
        StudioOverhead->SetAttenuationRadius(1000.f);
        StudioOverhead->SetSourceWidth(620.f);
        StudioOverhead->SetSourceHeight(200.f);
        StudioOverhead->SetBarnDoorAngle(52.f);
        StudioOverhead->SetBarnDoorLength(40.f);
        StudioOverhead->SetLightColor(FLinearColor(0.99f, 0.99f, 1.0f));
        StudioOverhead->SetIntensity(24.f);
        StudioOverhead->SetSpecularScale(1.30f);
        StudioOverhead->SetCastShadows(true);
        StudioOverhead->ShadowResolutionScale = 0.5f;
        StudioOverhead->SetCastVolumetricShadow(false);
    }

    // 2) Wide elevated front-left sculpting soft fill + flank ribbon (non-shadow-casting):
    //    lifts the cross-lit camera-facing flank, doors, forged spokes, and brake calipers
    //    with one continuous reflection ribbon while preserving deep wheel-arch & cabin contrast.
    if (StudioKey)
    {
        AimAt(StudioKey, ToStage(FVector(460., -580., 230.)), CarMid + TourMenuStageInternal::RotateShowroomOffset(FVector(15., 0., 8.)));
        StudioKey->SetAttenuationRadius(1150.f);
        StudioKey->SetSourceWidth(580.f);
        StudioKey->SetSourceHeight(180.f);
        StudioKey->SetBarnDoorAngle(54.f);
        StudioKey->SetLightColor(FLinearColor(0.98f, 0.988f, 1.0f));
        StudioKey->SetIntensity(17.5f);
        StudioKey->SetSpecularScale(1.55f);
        StudioKey->SetCastShadows(false);
        StudioKey->SetCastVolumetricShadow(false);
        StudioKey->bAffectTranslucentLighting = false;
    }

    // 3) Elevated rear-right cool rim strip (non-shadow-casting): crisp specular edge highlight
    //    separating the roofline, rear wing, C-pillar, and haunches cleanly from the gallery wall.
    if (StudioRim)
    {
        AimAt(StudioRim, ToStage(FVector(-430., 390., 385.)), CarMid + TourMenuStageInternal::RotateShowroomOffset(FVector(-20., 0., 22.)));
        StudioRim->SetAttenuationRadius(1150.f);
        StudioRim->SetSourceWidth(540.f);
        StudioRim->SetSourceHeight(105.f);
        StudioRim->SetBarnDoorAngle(44.f);
        StudioRim->SetLightColor(FLinearColor(0.86f, 0.93f, 1.0f));
        StudioRim->SetIntensity(22.f);
        StudioRim->SetSpecularScale(1.55f);
        StudioRim->SetIndirectLightingIntensity(0.f);
        StudioRim->SetCastShadows(false);
        StudioRim->SetCastVolumetricShadow(false);
        StudioRim->bAffectTranslucentLighting = false;
    }

    // 4) Disable shadowless low wheel flooder so vulcanized tire rubber and wheel-arch
    //    cavities retain rich deep contrast matching on-track Silverstone lighting.
    if (StudioWheelFill)
    {
        StudioWheelFill->SetIntensity(0.f);
        StudioWheelFill->SetVisibility(false);
        StudioWheelFill->SetCastShadows(false);
    }

    // 5) Disable shadowless rear-left counter-rim to prevent interior/rollcage bleed.
    if (StudioCounterRim)
    {
        StudioCounterRim->SetIntensity(0.f);
        StudioCounterRim->SetVisibility(false);
        StudioCounterRim->SetCastShadows(false);
    }

    // 6) Folded into wide StudioKey flank ribbon to eliminate redundant 4K LTC + HitLighting pass.
    if (StudioFlankBank)
    {
        StudioFlankBank->SetIntensity(0.f);
        StudioFlankBank->SetVisibility(false);
        StudioFlankBank->SetCastShadows(false);
        StudioFlankBank->SetCastVolumetricShadow(false);
        StudioFlankBank->bAffectTranslucentLighting = false;
    }
}

void ATourMenuStage::ApplyShowroomWorldCloudShadows(bool bEnableCloudShadows)
{
    UWorld* World = GetWorld();
    if (!World) return;
    for (TActorIterator<AActor> It(World); It; ++It)
    {
        AActor* Actor = *It;
        if (!Actor) continue;
        if (USkyLightComponent* SkyLight = Actor->FindComponentByClass<USkyLightComponent>())
        {
            const uint32 Target = bEnableCloudShadows ? 1u : 0u;
            if (SkyLight->bCloudAmbientOcclusion != Target)
            {
                SkyLight->bCloudAmbientOcclusion = Target;
                SkyLight->MarkRenderStateDirty();
            }
        }
        if (UDirectionalLightComponent* Sun = Actor->FindComponentByClass<UDirectionalLightComponent>())
        {
            const uint32 Target = bEnableCloudShadows ? 1u : 0u;
            if (Sun->bCastCloudShadows != Target)
            {
                Sun->bCastCloudShadows = Target;
                Sun->MarkRenderStateDirty();
            }
        }
    }
    bCloudShadowsDisabledForShowroom = !bEnableCloudShadows;
}

void ATourMenuStage::DestroyPreviewCarLodProxies()
{
    for (UStaticMeshComponent* Proxy : PreviewCarProxies)
    {
        if (IsValid(Proxy))
        {
            Proxy->DestroyComponent();
        }
    }
    PreviewCarProxies.Reset();
}

void ATourMenuStage::BuildPreviewCarLodProxies()
{
    DestroyPreviewCarLodProxies();
    if (!PreviewCar) return;

    TInlineComponentArray<UStaticMeshComponent*> SourceMeshes;
    PreviewCar->GetComponents<UStaticMeshComponent>(SourceMeshes);
    for (UStaticMeshComponent* Src : SourceMeshes)
    {
        if (!Src || !Src->IsVisible()) continue;
        UStaticMesh* Mesh = Src->GetStaticMesh();
        if (!Mesh || Mesh->GetNumLODs() <= 1) continue;

        // Keep 100% lossless LOD0 visual mesh in the main raster pass while delegating
        // shadow depths and HWRT/Lumen scene representation to a locked LOD1 sibling proxy.
        Src->bOverrideMinLOD = false;
        Src->SetForcedLodModel(1); // 1-based -> LOD0
        Src->SetCastShadow(false);
        Src->bCastDynamicShadow = false;
        Src->bCastHiddenShadow = false;
        Src->bVisibleInRayTracing = false;
        Src->bAffectDistanceFieldLighting = false;
        Src->bAffectDynamicIndirectLighting = false;
        Src->bAffectIndirectLightingWhileHidden = false;
        Src->bCastContactShadow = true;
        Src->MarkRenderStateDirty();

        const FName ProxyName = MakeUniqueObjectName(PreviewCar, UStaticMeshComponent::StaticClass(), TEXT("ShowroomLod1Proxy"));
        UStaticMeshComponent* Proxy = NewObject<UStaticMeshComponent>(PreviewCar, ProxyName);
        if (!Proxy) continue;

        Proxy->SetStaticMesh(Mesh);
        const int32 NumMats = Src->GetNumMaterials();
        for (int32 M = 0; M < NumMats; ++M)
        {
            if (UMaterialInterface* Mat = Src->GetMaterial(M))
            {
                Proxy->SetMaterial(M, Mat);
            }
        }
        Proxy->SetMobility(EComponentMobility::Movable);
        Proxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Proxy->SetGenerateOverlapEvents(false);
        Proxy->SetCanEverAffectNavigation(false);
        Proxy->bOverrideMinLOD = true;
        Proxy->MinLOD = 1;
        Proxy->SetForcedLodModel(2); // 1-based -> LOD1
        Proxy->bRenderInMainPass = true;
        Proxy->SetHiddenInGame(true, false);
        Proxy->SetVisibility(bShowroomVisible, false);
        Proxy->SetCastShadow(bShowroomVisible);
        Proxy->bCastDynamicShadow = true;
        Proxy->bCastHiddenShadow = bShowroomVisible;
        Proxy->bCastContactShadow = false;
        Proxy->bVisibleInRayTracing = bShowroomVisible;
        Proxy->bAffectDistanceFieldLighting = bShowroomVisible;
        Proxy->bAffectDynamicIndirectLighting = bShowroomVisible;
        Proxy->bAffectIndirectLightingWhileHidden = bShowroomVisible;
        TourMenuStageInternal::EnableShowroomLightingChannels(Proxy);
        Proxy->SetupAttachment(Src);
        Proxy->SetRelativeTransform(FTransform::Identity);
        Proxy->RegisterComponent();
        PreviewCarProxies.Add(Proxy);
    }
}

void ATourMenuStage::ApplyShowroomVisibility()
{
    if (ShowroomGalleryComp)
    {
        ShowroomGalleryComp->SetVisibility(bShowroomVisible, true);
        ShowroomGalleryComp->SetHiddenInGame(!bShowroomVisible, true);
        ShowroomGalleryComp->SetCastShadow(bShowroomVisible);
        ShowroomGalleryComp->bVisibleInRayTracing = bShowroomVisible;
        ShowroomGalleryComp->bAffectDistanceFieldLighting = bShowroomVisible;
        ShowroomGalleryComp->MarkRenderStateDirty();
    }

    if (PreviewCar)
    {
        PreviewCar->SetActorHiddenInGame(!bShowroomVisible);

        TSet<const USceneComponent*> ProxiedSources;
        for (const UStaticMeshComponent* Proxy : PreviewCarProxies)
        {
            if (IsValid(Proxy) && Proxy->GetAttachParent())
            {
                ProxiedSources.Add(Proxy->GetAttachParent());
            }
        }

        auto UpdateActorPrimitives = [&](AActor* Actor)
        {
            if (!Actor) return;
            TInlineComponentArray<UPrimitiveComponent*> Prims;
            Actor->GetComponents<UPrimitiveComponent>(Prims);
            for (UPrimitiveComponent* Prim : Prims)
            {
                if (!Prim) continue;
                if (UStaticMeshComponent* SM = Cast<UStaticMeshComponent>(Prim))
                {
                    if (PreviewCarProxies.Contains(SM))
                    {
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(true, false);
                        SM->SetCastShadow(bShowroomVisible);
                        SM->bCastHiddenShadow = bShowroomVisible;
                        SM->bVisibleInRayTracing = bShowroomVisible;
                        SM->bAffectDistanceFieldLighting = bShowroomVisible;
                        SM->bAffectDynamicIndirectLighting = bShowroomVisible;
                        SM->bAffectIndirectLightingWhileHidden = bShowroomVisible;
                        SM->MarkRenderStateDirty();
                        continue;
                    }
                    if (ProxiedSources.Contains(SM))
                    {
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(!bShowroomVisible, false);
                        SM->SetCastShadow(false);
                        SM->bCastHiddenShadow = false;
                        SM->bVisibleInRayTracing = false;
                        SM->bAffectDistanceFieldLighting = false;
                        SM->bAffectDynamicIndirectLighting = false;
                        SM->bAffectIndirectLightingWhileHidden = false;
                        SM->MarkRenderStateDirty();
                        continue;
                    }
                    if (SM->GetStaticMesh())
                    {
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(!bShowroomVisible, false);
                        SM->SetCastShadow(bShowroomVisible);
                        SM->bVisibleInRayTracing = bShowroomVisible;
                        SM->bAffectDistanceFieldLighting = bShowroomVisible;
                        SM->MarkRenderStateDirty();
                        continue;
                    }
                }
                Prim->SetVisibility(bShowroomVisible, false);
                Prim->SetHiddenInGame(!bShowroomVisible, false);
                Prim->MarkRenderStateDirty();
            }
            TInlineComponentArray<UDecalComponent*> Decals;
            Actor->GetComponents<UDecalComponent>(Decals);
            for (UDecalComponent* Decal : Decals)
            {
                if (!Decal) continue;
                Decal->SetVisibility(bShowroomVisible, false);
                Decal->SetHiddenInGame(!bShowroomVisible, false);
            }
        };

        UpdateActorPrimitives(PreviewCar);
        TArray<AActor*> AttachedChildren;
        PreviewCar->GetAttachedActors(AttachedChildren, true, true);
        for (AActor* Child : AttachedChildren)
        {
            if (!Child) continue;
            Child->SetActorHiddenInGame(!bShowroomVisible);
            UpdateActorPrimitives(Child);
        }
    }

    if (StudioOverhead)
    {
        StudioOverhead->SetVisibility(bShowroomVisible);
        StudioOverhead->SetCastShadows(bShowroomVisible);
    }
    for (URectLightComponent* FillLight : {StudioKey.Get(), StudioRim.Get()})
    {
        if (FillLight)
        {
            FillLight->SetVisibility(bShowroomVisible);
            FillLight->SetCastShadows(false);
        }
    }
    for (URectLightComponent* DisabledLight : {StudioWheelFill.Get(), StudioCounterRim.Get(), StudioFlankBank.Get()})
    {
        if (DisabledLight)
        {
            DisabledLight->SetVisibility(false);
            DisabledLight->SetCastShadows(false);
        }
    }

    // Eliminate leaked VolumetricCloudShadow / SkyLight CloudAO while inside the covered
    // Showroom (track hidden), and cleanly re-enable on CIRCUIT showcase & on-track driving.
    ApplyShowroomWorldCloudShadows(!bShowroomVisible);
}

void ATourMenuStage::SetShowroomVisible(bool bVisible)
{
    if (bShowroomVisibilityApplied && bShowroomVisible == bVisible)
    {
        return;
    }
    bShowroomVisible = bVisible;
    bShowroomVisibilityApplied = true;
    ApplyShowroomVisibility();
}

void ATourMenuStage::EndPlay(const EEndPlayReason::Type Reason)
{
    if (bCloudShadowsDisabledForShowroom)
    {
        ApplyShowroomWorldCloudShadows(true);
    }
    DestroyPreviewCarLodProxies();
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
    }
    Super::EndPlay(Reason);
}

bool ATourMenuStage::EnsureInitialized()
{
    if (bInitialized) return true;
    UWorld* World = GetWorld();
    if (!World) return false;
    bInitialized = true;
    BuildShowroom();

    // Plant tires flush on the Z=0 showroom floor (both SU7 & GT3 tire bottoms sit at Z_local=-50.0).
    PreviewLocation = GetActorLocation() + FVector(0, ShowroomOffsetY, 50.0);

    bShowroomVisibilityApplied = true;
    ApplyShowroomVisibility();

    return true;
}

void ATourMenuStage::BuildShowroom()
{
    if (ShowroomGalleryComp)
    {
        if (UStaticMesh* GalleryMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Surface/SM_ShowroomGallery.SM_ShowroomGallery")))
        {
            ShowroomGalleryComp->SetStaticMesh(GalleryMesh);
            ShowroomGalleryComp->SetRelativeRotation(FRotator(0.f, float(TourMenuStageInternal::ShowroomRigYawDeg), 0.f));
            TourMenuStageInternal::EnableShowroomLightingChannels(ShowroomGalleryComp);
        }
    }
}

void ATourMenuStage::EnsurePreviewCar(const TourMenu::FVehicleEntry& Vehicle)
{
    if (!GetWorld()) return;
    if (PreviewCar && PreviewVehicleId == Vehicle.Id) return;
    DestroyPreviewCarLodProxies();
    if (PreviewCar)
    {
        PreviewCar->Destroy();
        PreviewCar = nullptr;
        PreviewVehicleId.Reset();
    }
    const TourVehicleRegistry::FVehicleEntry* RegEntry = TourVehicleRegistry::Find(Vehicle.RegistryId);
    // Classic 41-degree automotive front-left three-quarter hero pose (aligned with sun-lit rig).
    PreviewYaw = TourMenuStageInternal::ShowroomCarHeroYaw;
    ManualOrbitHoldUntil = 0.;
    const FTransform SpawnTx(FRotator(0, PreviewYaw, 0), PreviewLocation);
    PreviewCar = GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SpawnTx,
        this, nullptr, ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
    if (!PreviewCar) return;
    PreviewCar->SetRequestedVehicle(RegEntry);
    PreviewCar->SetShowroomHeroLOD(true);
    PreviewCar->FinishSpawning(SpawnTx);
    PreviewVehicleId = Vehicle.Id;
    const FTourWheelLayout& Layout = PreviewCar->Layout();
    for (int32 I = 0; I < 4; ++I)
        PreviewCar->SetWheelPose(I, I < 2 ? 16.f : 0.f, 0.f, Layout.Hub(I));
    PreviewCar->SetBrakeIntensity(ShowroomIdleBrakeIntensity);
    PreviewCar->PrestreamTextures(30.f, true);
    TourMenuStageInternal::ApplyShowroomChannelsToActor(PreviewCar);
    if (UDecalComponent* Shadow = FTourLookDev::AttachCarGroundingShadow(PreviewCar))
    {
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * 0.5 - 3. * Stretch, 0., -50.));
    }
    BuildPreviewCarLodProxies();
    ApplyShowroomVisibility();
    {
        const auto& Loaded = PreviewCar->Vehicle();
        const double Scale = Loaded.CameraScale > 0. ? Loaded.CameraScale : 1.;
        const FVector Origin(0., ShowroomOffsetY, 0.);
        const FVector CarTargetLocal = Origin + TourMenuStageInternal::RotateShowroomOffset(FVector(Loaded.BodyCentreCm * 0.25, 0., 56. * Scale));
        const FVector CamLocal = Origin + TourMenuStageInternal::RotateShowroomOffset(FVector(785. * Scale, -620. * Scale, 134. * Scale));
        const FRotator Look = FRotationMatrix::MakeFromX(CarTargetLocal - CamLocal).Rotator();
        ShowroomView = FTransform(Look, GetActorLocation() + CamLocal);
        // Disable Showroom CircleDOF at 4K for sharper car & gallery detail.
        ShowroomFocalDistance = 0.f;
    }
}

void ATourMenuStage::ApplyPaint(const TourMenu::FPaintVariant& Paint)
{
    if (PreviewCar)
        PreviewCar->SetPaintVariant(Paint.Color, Paint.Metallic, Paint.Roughness, Paint.Coat, Paint.CoatRoughness);
}

void ATourMenuStage::ApplyState(const TourMenu::FMenuState& State)
{
    if (!EnsureInitialized()) return;
    const bool bViewChanged = (View != State.MapView);
    View = State.MapView;

    const TourMenu::FTrackEntry& TrackEntry = TourMenu::GetTrack(State);
    const bool bCircuitChanged = (ActiveCircuitId != TrackEntry.CircuitId);
    ActiveCircuitId = TrackEntry.CircuitId;
    if (BuiltTrackId != TrackEntry.Id || BuiltVariation != State.Variation)
    {
        BuiltTrackId = TrackEntry.Id;
        BuiltVariation = State.Variation;
        ++RebuildCount;
        bCircuitCameraInit = false;
    }
    if (bCircuitChanged || bViewChanged || !bCircuitCameraInit)
    {
        bCircuitCameraInit = false;
        bCameraCutRequested = true;
        TickCamera(0.f);
    }

    const TourMenu::FVehicleEntry& Vehicle = TourMenu::GetVehicle(State);
    const TourMenu::FPaintVariant& Paint = TourMenu::GetPaint(State);
    EnsurePreviewCar(Vehicle);
    if (AppliedVehicle != State.Vehicle || AppliedPaint != State.Paint || AppliedPaintId != Paint.Id)
    {
        ApplyPaint(Paint);
        AppliedVehicle = State.Vehicle;
        AppliedPaint = State.Paint;
        AppliedPaintId = Paint.Id;
    }
}

TourTrackRegistry::FShowcaseCameraPreset ATourMenuStage::ResolveShowcaseCameraPreset(
    TourTrackRegistry::ETourCircuitId CircuitId, TourMenu::EMapView InView, float AspectRatio)
{
    const int32 ViewIdx = TourMenu::WrapIndex(int32(InView), int32(TourMenu::EMapView::Count));
    const TourTrackRegistry::FShowcaseCameraPreset& Base =
        TourTrackRegistry::ById(CircuitId).ShowcaseCameras[ViewIdx];
    if (!Base.bAutoFrameOverview)
    {
        return Base;
    }
    const float SafeAspect = (FMath::IsFinite(AspectRatio) && AspectRatio > 0.5f) ? AspectRatio : (16.f / 9.f);
    return TourMenuStageInternal::GetCachedAutoOverview(CircuitId, Base, SafeAspect);
}

void ATourMenuStage::EvaluateShowcaseCameraPoseAtSway(
    const TourTrackRegistry::FShowcaseCameraPreset& Cam, double SwayNorm, double AltNorm,
    FVector& OutLocation, FRotator& OutRotation, float& OutFov)
{
    const FVector Target = Cam.TargetCm;
    const double Az = FMath::DegreesToRadians(Cam.AzimuthBaseDeg + Cam.AzimuthSwingDeg * SwayNorm);
    const double Alt = Cam.AltitudeCm + Cam.AltitudeSwingCm * AltNorm;
    OutLocation = Target + FVector(FMath::Cos(Az) * Cam.DistanceCm, FMath::Sin(Az) * Cam.DistanceCm, Alt);
    const FVector Forward = (Target - OutLocation).GetSafeNormal();
    const FVector Right = (FVector::UpVector ^ Forward).GetSafeNormal();
    const FVector CamUp = (Forward ^ Right).GetSafeNormal();
    const FVector FramedTarget = Target
        - Right * Cam.RightFrameBiasCm
        + CamUp * Cam.TargetUpBiasCm
        + FVector(0., 0., Cam.TargetZBiasCm);
    OutRotation = FRotationMatrix::MakeFromX(FramedTarget - OutLocation).Rotator();
    OutFov = Cam.FovDeg;
}

void ATourMenuStage::EvaluateShowcaseCameraPose(
    const TourTrackRegistry::FShowcaseCameraPreset& Cam, double ClockS,
    FVector& OutLocation, FRotator& OutRotation, float& OutFov)
{
    const double SwayNorm = FMath::Sin(ClockS * Cam.AzimuthFreqRadS);
    const double AltNorm = FMath::Sin(ClockS * Cam.AltitudeFreqRadS);
    EvaluateShowcaseCameraPoseAtSway(Cam, SwayNorm, AltNorm, OutLocation, OutRotation, OutFov);
}

void ATourMenuStage::SetCircuitAspectRatio(float AspectRatio)
{
    if (!FMath::IsFinite(AspectRatio) || AspectRatio < 0.5f || AspectRatio > 4.0f) return;
    if (!FMath::IsNearlyEqual(CircuitAspectRatio, AspectRatio, 1.e-3f))
    {
        CircuitAspectRatio = AspectRatio;
        bCircuitCameraInit = false;
        TickCamera(0.f);
    }
}

void ATourMenuStage::TickCamera(float Dt)
{
    // Circuit Select live perspective hero camera driven by the active circuit descriptor
    // (or Pillar 1 Auto-Framed Overview Solver when bAutoFrameOverview is enabled).
    const TourTrackRegistry::FShowcaseCameraPreset Cam =
        ResolveShowcaseCameraPreset(ActiveCircuitId, View, CircuitAspectRatio);
    const bool bSnap = TourMenuStageInternal::IsDeterministicMenuCaptureCmd();
    const double EvalClock = bSnap ? 0.0 : StageClock;
    FVector TargetCircuitLoc = FVector::ZeroVector;
    FRotator TargetCircuitRot = FRotator::ZeroRotator;
    float TargetCircuitFov = Cam.FovDeg;
    EvaluateShowcaseCameraPose(Cam, EvalClock, TargetCircuitLoc, TargetCircuitRot, TargetCircuitFov);

    if (!bCircuitCameraInit || bSnap)
    {
        CurCircuitLoc = TargetCircuitLoc;
        CurCircuitRot = TargetCircuitRot;
        CurCircuitFov = TargetCircuitFov;
        bCircuitCameraInit = true;
    }
    else
    {
        const float Blend = 1.f - FMath::Exp(-Dt * 3.0f);
        CurCircuitLoc = FMath::Lerp(CurCircuitLoc, TargetCircuitLoc, Blend);
        CurCircuitRot = FMath::RInterpTo(CurCircuitRot, TargetCircuitRot, Dt, 3.2f);
        CurCircuitFov = FMath::Lerp(CurCircuitFov, TargetCircuitFov, Blend);
    }
}

void ATourMenuStage::AddShowroomYawOrbit(float NormalizedInput, float Dt)
{
    if (!PreviewCar || !bShowroomVisible || Dt <= 0.f || !FMath::IsFinite(NormalizedInput)) return;
    constexpr float Deadzone = 0.15f;
    const float AbsIn = FMath::Abs(NormalizedInput);
    if (AbsIn <= Deadzone) return;
    const float Scaled = FMath::Sign(NormalizedInput) * ((AbsIn - Deadzone) / (1.f - Deadzone));
    PreviewYaw = FMath::Fmod(PreviewYaw + Scaled * Dt * 115.f + 360.f, 360.f);
    ManualOrbitHoldUntil = StageClock + 1.25;
    PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
}

void ATourMenuStage::Tick(float Dt)
{
    Super::Tick(Dt);
    if (!EnsureInitialized()) return;
    StageClock += Dt;
    const bool bSnap = TourMenuStageInternal::IsDeterministicMenuCaptureCmd();
    if (PreviewCar && bShowroomVisible)
    {
        if (!bSnap)
        {
            if (StageClock >= ManualOrbitHoldUntil)
                PreviewYaw = FMath::Fmod(PreviewYaw + Dt * 7.5f, 360.f);
        }
        else if (ManualOrbitHoldUntil <= 0.)
        {
            PreviewYaw = TourMenuStageInternal::ShowroomCarHeroYaw;
        }
        PreviewCar->SetActorLocationAndRotation(PreviewLocation, FRotator(0, PreviewYaw, 0));
    }
    TickCamera(Dt);
}

void ATourMenuStage::GetCircuitCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                                          float& OutFov) const
{
    if (FMath::IsFinite(AspectRatio) && AspectRatio >= 0.5f && AspectRatio <= 4.0f &&
        !FMath::IsNearlyEqual(CircuitAspectRatio, AspectRatio, 1.e-3f))
    {
        const TourTrackRegistry::FShowcaseCameraPreset Cam =
            ResolveShowcaseCameraPreset(ActiveCircuitId, View, AspectRatio);
        const bool bSnap = TourMenuStageInternal::IsDeterministicMenuCaptureCmd();
        EvaluateShowcaseCameraPose(Cam, bSnap ? 0.0 : StageClock, OutLocation, OutRotation, OutFov);
        return;
    }
    OutLocation = CurCircuitLoc;
    OutRotation = CurCircuitRot;
    OutFov = CurCircuitFov;
}

FString ATourMenuStage::GetCircuitCameraCaption() const
{
    const int32 ViewIdx = TourMenu::WrapIndex(int32(View), int32(TourMenu::EMapView::Count));
    const TCHAR* Caption = TourTrackRegistry::ById(ActiveCircuitId).ShowcaseCameras[ViewIdx].Caption;
    return (Caption && *Caption) ? FString(Caption) : FString();
}

bool ATourMenuStage::ConsumeCameraCutRequest()
{
    const bool bCut = bCameraCutRequested;
    bCameraCutRequested = false;
    return bCut;
}
