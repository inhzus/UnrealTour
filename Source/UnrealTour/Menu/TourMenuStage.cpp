#include "TourMenuStage.h"
#include "../Rendering/TourRadiometry.h"
#include "TourMenuModel.h"
#include "TourMenuSafeFrame.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Rendering/TourLookDev.h"
#include "../Rendering/TourWeatherSubsystem.h"
#include "Components/DecalComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SceneComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "Misc/ConfigCacheIni.h"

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

    // Lock mip residency on the active Showroom preview car's textures (especially BODY livery
    // BaseColorTex and supporting GLASS/WHEEL maps) so rapid car/paint switches stay sharp on frame 1.
    void ForcePreviewCarTextureResidency(AActor* PreviewActor, float DurationSeconds = 30.f)
    {
        if (!PreviewActor) return;
        auto PinActor = [DurationSeconds](AActor* Actor)
        {
            if (!Actor) return;
            TInlineComponentArray<UPrimitiveComponent*> Prims;
            Actor->GetComponents<UPrimitiveComponent>(Prims);
            TArray<UTexture*> UsedTextures;
            for (UPrimitiveComponent* Prim : Prims)
            {
                if (!Prim) continue;
                const int32 NumMats = Prim->GetNumMaterials();
                for (int32 M = 0; M < NumMats; ++M)
                {
                    UMaterialInterface* Mat = Prim->GetMaterial(M);
                    if (!Mat) continue;
                    UTexture* BaseColorTex = nullptr;
                    if (Mat->GetTextureParameterValue(FMaterialParameterInfo(TEXT("BaseColorTex")), BaseColorTex))
                    {
                        if (UTexture2D* Tex2D = Cast<UTexture2D>(BaseColorTex))
                        {
                            Tex2D->SetForceMipLevelsToBeResident(DurationSeconds);
                        }
                    }
                    UsedTextures.Reset();
                    Mat->GetUsedTextures(UsedTextures);
                    for (UTexture* Tex : UsedTextures)
                    {
                        if (UTexture2D* Tex2D = Cast<UTexture2D>(Tex))
                        {
                            Tex2D->SetForceMipLevelsToBeResident(DurationSeconds);
                        }
                    }
                }
            }
        };
        PinActor(PreviewActor);
        TArray<AActor*> Children;
        PreviewActor->GetAttachedActors(Children, true, true);
        for (AActor* Child : Children)
        {
            PinActor(Child);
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

    struct FStageWeatherPreviewState
    {
        ETourWeather Preset = ETourWeather::Clear;
        uint32 Seed = TourAtmosphere::DefaultWeatherSeed;
    };

    TMap<const ATourMenuStage*, FStageWeatherPreviewState>& StageWeatherStateMap()
    {
        static TMap<const ATourMenuStage*, FStageWeatherPreviewState> Map;
        return Map;
    }

    UMaterialParameterCollection* LoadWeatherMpc()
    {
        static TWeakObjectPtr<UMaterialParameterCollection> CachedMpc;
        if (!CachedMpc.IsValid())
        {
            CachedMpc = LoadObject<UMaterialParameterCollection>(
                nullptr, TEXT("/Game/Rendering/MPC_TourWeather.MPC_TourWeather"));
        }
        return CachedMpc.Get();
    }

    // Menu 3D Stage weather preview & isolation guard:
    //  - Showroom (HOME/GARAGE): force ShowroomMask=0, RainIntensity=0, GlobalWetness=0, GlobalPuddleLevel=0
    //    so indoor glass-atrium floor and preview car remain 100% dry while exterior sky tint shows through.
    //  - CIRCUIT TopDown: suppress near-camera rain streaks (RainIntensity=0, CameraFovScale=0) and clamp
    //    ExponentialHeightFog haze so high-altitude overview stays sharp even under HeavyRain.
    //  - CIRCUIT Orbit/Trackside: drive deterministic representative frame for all 8 presets (t=0 locked under capture).
    void ApplyMenuStageWeatherGuards(
        UWorld* World,
        bool bInShowroom,
        TourMenu::EMapView MapView,
        ETourWeather Preset,
        uint32 WeatherSeed,
        double StageClockS,
        float CameraFovDeg,
        bool bDeterministicCapture)
    {
        if (!World) return;

        const ETourResolvedWeatherState InitialState =
            TourAtmosphere::ResolveInitialWeatherState(Preset, WeatherSeed);

        float PreviewRain = 0.f;
        float PreviewWetness = 0.f;
        float PreviewPuddle = 0.f;
        switch (Preset)
        {
            case ETourWeather::LightRain:
                PreviewRain = 0.35f; PreviewWetness = 0.55f; PreviewPuddle = 0.25f; break;
            case ETourWeather::HeavyRain:
                PreviewRain = 1.00f; PreviewWetness = 0.92f; PreviewPuddle = 0.80f; break;
            case ETourWeather::DryToRain:
                // Pre-rain gloomy/damp preview cue (starts dry, transitions into rain in-session).
                PreviewRain = 0.00f; PreviewWetness = 0.12f; PreviewPuddle = 0.00f; break;
            case ETourWeather::RainToDry:
                // Wet rainy start preview (transitions into drying dynamic dry-line in-session).
                PreviewRain = 0.35f; PreviewWetness = 0.65f; PreviewPuddle = 0.35f; break;
            case ETourWeather::Dynamic:
                if (InitialState == ETourResolvedWeatherState::HeavyRain)
                {
                    PreviewRain = 1.00f; PreviewWetness = 0.92f; PreviewPuddle = 0.80f;
                }
                else if (InitialState == ETourResolvedWeatherState::LightRain)
                {
                    PreviewRain = 0.35f; PreviewWetness = 0.55f; PreviewPuddle = 0.25f;
                }
                else
                {
                    PreviewRain = 0.00f; PreviewWetness = 0.10f; PreviewPuddle = 0.00f;
                }
                break;
            case ETourWeather::Clear:
            case ETourWeather::Cloudy:
            case ETourWeather::Overcast:
            default:
                break;
        }

        const bool bTopDown = !bInShowroom && (MapView == TourMenu::EMapView::TopDown);
        if (UMaterialParameterCollection* Mpc = LoadWeatherMpc())
        {
            if (UMaterialParameterCollectionInstance* Inst = World->GetParameterCollectionInstance(Mpc))
            {
                if (bInShowroom)
                {
                    Inst->SetScalarParameterValue(FName(TEXT("ShowroomMask")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("RainIntensity")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("GlobalWetness")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("GlobalPuddleLevel")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("RainLightActive")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("HeadlightBoost")), 1.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("WeatherTime")), 0.0f);
                }
                else if (bTopDown)
                {
                    Inst->SetScalarParameterValue(FName(TEXT("ShowroomMask")), 1.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("RainIntensity")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("GlobalWetness")), PreviewWetness);
                    Inst->SetScalarParameterValue(FName(TEXT("GlobalPuddleLevel")), PreviewPuddle);
                    Inst->SetScalarParameterValue(FName(TEXT("RainLightActive")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("HeadlightBoost")), 1.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("CameraFovScale")), 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("WeatherTime")), bDeterministicCapture ? 0.0f : float(StageClockS));
                }
                else
                {
                    const bool bRaining = PreviewRain > 0.05f;
                    Inst->SetScalarParameterValue(FName(TEXT("ShowroomMask")), 1.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("RainIntensity")), PreviewRain);
                    Inst->SetScalarParameterValue(FName(TEXT("GlobalWetness")), PreviewWetness);
                    Inst->SetScalarParameterValue(FName(TEXT("GlobalPuddleLevel")), PreviewPuddle);
                    Inst->SetScalarParameterValue(FName(TEXT("RainLightActive")), bRaining ? 1.0f : 0.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("HeadlightBoost")), bRaining ? 1.35f : 1.0f);
                    Inst->SetScalarParameterValue(FName(TEXT("CameraFovScale")), FMath::Clamp(CameraFovDeg / 60.0f, 0.25f, 1.0f));
                    Inst->SetScalarParameterValue(FName(TEXT("WeatherTime")), bDeterministicCapture ? 0.0f : float(StageClockS));
                }
            }
        }

        // TopDown high-altitude haze guard: clamp ExponentialHeightFog density & max opacity
        // so rain/overcast fog never obscures the full-circuit overview silhouette.
        if (bTopDown)
        {
            constexpr float MaxTopDownFogDensity = 0.00035f;
            constexpr float MaxTopDownFogOpacity = 0.055f;
            for (TActorIterator<AActor> It(World); It; ++It)
            {
                AActor* Actor = *It;
                if (!Actor) continue;
                if (UExponentialHeightFogComponent* Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>())
                {
                    bool bClamped = false;
                    if (Fog->FogDensity > MaxTopDownFogDensity)
                    {
                        Fog->SetFogDensity(MaxTopDownFogDensity);
                        bClamped = true;
                    }
                    if (Fog->FogMaxOpacity > MaxTopDownFogOpacity)
                    {
                        Fog->SetFogMaxOpacity(MaxTopDownFogOpacity);
                        bClamped = true;
                    }
                    if (bClamped)
                    {
                        Fog->MarkRenderStateDirty();
                    }
                }
            }
        }
    }

    void RestoreWeatherMpcAfterMenu(UWorld* World)
    {
        if (!World) return;
        if (UMaterialParameterCollection* Mpc = LoadWeatherMpc())
        {
            if (UMaterialParameterCollectionInstance* Inst = World->GetParameterCollectionInstance(Mpc))
            {
                Inst->SetScalarParameterValue(FName(TEXT("ShowroomMask")), 1.0f);
                Inst->SetScalarParameterValue(FName(TEXT("CameraFovScale")), 1.0f);
            }
        }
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

    constexpr double OverviewTerrainSafetyMarginCm = 5000.0; // 50 m inset from rendered terrain outer edge
    constexpr float OverviewFrustumOverscan = 1.01f;         // 1% overscan beyond screen corners/edges

    bool CheckCandidateFrustumInTerrain(
        const TourTrackRegistry::FShowcaseCameraPreset& Candidate,
        float AspectRatio,
        const FBox2D& TerrainBoundsCm,
        const TourCircuit::FTourCircuitSurvey& Survey,
        double SafetyMarginCm,
        TArrayView<const double> SwaySamples,
        double* OutMinEdgeMarginCm = nullptr)
    {
        double WorstMargin = TNumericLimits<double>::Max();
        for (const double Sway : SwaySamples)
        {
            FVector Eye = FVector::ZeroVector;
            FRotator Rot = FRotator::ZeroRotator;
            float Fov = Candidate.FovDeg;
            ATourMenuStage::EvaluateShowcaseCameraPoseAtSway(Candidate, Sway, 0.0, Eye, Rot, Fov);
            double SwayMargin = 0.0;
            if (!ATourMenuStage::IsCameraFrustumInsideTerrainBounds(
                    Eye, Rot, Fov, AspectRatio, TerrainBoundsCm, Survey, SafetyMarginCm, &SwayMargin, OverviewFrustumOverscan))
            {
                if (OutMinEdgeMarginCm) *OutMinEdgeMarginCm = -1.0;
                return false;
            }
            WorstMargin = FMath::Min(WorstMargin, SwayMargin);
        }
        if (OutMinEdgeMarginCm)
        {
            *OutMinEdgeMarginCm = (WorstMargin < TNumericLimits<double>::Max() * 0.5) ? WorstMargin : 0.0;
        }
        return true;
    }

    bool CheckOverviewContained(
        const TourTrackRegistry::FShowcaseCameraPreset& Candidate,
        const TArray<FVector>& EnvelopePts,
        float AspectRatio,
        float MarginPx,
        TArrayView<const double> SwaySamples,
        const FVector& LeftLandmarkCm,
        const FVector& RightLandmarkCm,
        const FBox2D& TerrainBoundsCm,
        const TourCircuit::FTourCircuitSurvey& Survey,
        double TerrainSafetyMarginCm)
    {
        for (const double Sway : SwaySamples)
        {
            FVector Eye = FVector::ZeroVector;
            FRotator Rot = FRotator::ZeroRotator;
            float Fov = Candidate.FovDeg;
            ATourMenuStage::EvaluateShowcaseCameraPoseAtSway(Candidate, Sway, 0.0, Eye, Rot, Fov);

            if (!ATourMenuStage::IsCameraFrustumInsideTerrainBounds(
                    Eye, Rot, Fov, AspectRatio, TerrainBoundsCm, Survey, TerrainSafetyMarginCm, nullptr, OverviewFrustumOverscan))
            {
                return false;
            }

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

    TourTrackRegistry::FShowcaseCameraPreset MakeTerrainClampedOverviewCandidate(
        const TourTrackRegistry::FShowcaseCameraPreset& BasePreset,
        const FVector& TargetCm,
        double AzimuthDeg,
        double SlantDistCm,
        double ElevationDeg,
        float FovDeg,
        double BoundedSwingDeg)
    {
        TourTrackRegistry::FShowcaseCameraPreset Out = BasePreset;
        Out.TargetCm = TargetCm;
        Out.AzimuthBaseDeg = AzimuthDeg;
        Out.AzimuthSwingDeg = BoundedSwingDeg;
        Out.FovDeg = FovDeg;
        const double ElevRad = FMath::DegreesToRadians(FMath::Clamp(ElevationDeg, 20.0, 82.0));
        Out.DistanceCm = SlantDistCm * FMath::Cos(ElevRad);
        Out.AltitudeCm = SlantDistCm * FMath::Sin(ElevRad);
        Out.AltitudeSwingCm = 0.0;
        Out.RightFrameBiasCm = 0.0;
        Out.TargetUpBiasCm = 0.0;
        Out.TargetZBiasCm = 0.0;
        return Out;
    }

    bool EvaluateOverviewCoverage(
        const TourTrackRegistry::FShowcaseCameraPreset& Candidate,
        const TArray<FVector>& SamplePts,
        float AspectRatio,
        TArrayView<const double> SwaySamples,
        const FVector& LeftLandmarkCm,
        const FVector& RightLandmarkCm,
        double& OutMinSafeFrac,
        double& OutMinScreenFrac)
    {
        OutMinSafeFrac = 1.0;
        OutMinScreenFrac = 1.0;
        const int32 Total = SamplePts.Num();
        if (Total <= 0) return false;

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

            int32 SafeCount = 0;
            int32 ScreenCount = 0;
            for (const FVector& Pt : SamplePts)
            {
                float SX = 0.f, SY = 0.f, NdcX = 0.f, NdcY = 0.f;
                double Depth = 0.0;
                if (TourMenuSafeFrame::ProjectWorldToCircuitSlate(Eye, Rot, Fov, AspectRatio, Pt, SX, SY, Depth, &NdcX, &NdcY) &&
                    Depth > 100.0 && FMath::Abs(NdcX) <= 0.99f && FMath::Abs(NdcY) <= 0.99f)
                {
                    ++ScreenCount;
                    if (TourMenuSafeFrame::IsPointInCircuitOverviewSafeRegion(SX, SY, 12.f))
                    {
                        ++SafeCount;
                    }
                }
            }
            OutMinSafeFrac = FMath::Min(OutMinSafeFrac, double(SafeCount) / double(Total));
            OutMinScreenFrac = FMath::Min(OutMinScreenFrac, double(ScreenCount) / double(Total));
        }
        return true;
    }

    // Pillar 1 + Item 280: Terrain-Clamped Auto-Framed Full-Circuit Overview Solver.
    // Hard Constraint #1 (NEVER VIOLATED): Every frustum boundary ray across all sway extrema
    //   must land strictly inside the circuit's rendered terrain box with safety inset so outer
    //   map/terrain edges or void are NEVER visible.
    // Goal #2: Subject to Constraint #1, first try 100% road-edge containment inside the UI-safe
    //   region (succeeds on large terrains like Silverstone). When a circuit's terrain box is
    //   tighter than full-track pull-back (Spa, Suzuka), maximize visible circuit coverage inside
    //   the UI-safe region & viewport while preserving 2D diagram L->R polarity.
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
        const FBox2D TerrainBoundsCm = TourTrackRegistry::GetRenderedTerrainBoundsCm(CircuitId);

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
        const double MidZCm = 0.5 * (Survey->MinZCm + Survey->MaxZCm);
        const FVector ObbCenterCm(ObbCenterXY.X, ObbCenterXY.Y, MidZCm);

        // UE left-handed basis: Right_xy = (sin(Az), -cos(Az)) == UMajor -> Az = atan2(UMajor.X, -UMajor.Y).
        const double AzBaseDeg = FMath::RadiansToDegrees(FMath::Atan2(UMajor.X, -UMajor.Y));
        const double ElevDeg = BasePreset.OverviewElevationDeg > 1.0 ? BasePreset.OverviewElevationDeg : 54.0;

        // 3. Phase A: Try 100% road-edge containment inside OverviewSafeRegion AND strictly inside
        //    rendered terrain bounds (succeeds cleanly on Silverstone GP's 10.4 km countryside!).
        constexpr float SolveMarginPx = 18.f;
        constexpr double MinSlantCm = 60000.0;
        constexpr double MaxSlantCm = 900000.0;
        static constexpr double CoarseSways[] = {-1.0, 0.0, 1.0};
        static constexpr double FullSways[] = {-1.0, -0.5, 0.0, 0.5, 1.0};
        static constexpr double AzDeltas[] = {-12.0, -8.0, -4.0, 0.0, 4.0, 8.0, 12.0};
        static constexpr float TargetSXGrid[] = {760.f, 800.f, 840.f, 880.f, 920.f};
        static constexpr float TargetSYGrid[] = {360.f, 385.f, 410.f, 435.f, 460.f};

        double BestScore = MaxSlantCm * 2.0;
        double BestSlantCm = MaxSlantCm;
        double BestAzDeg = AzBaseDeg;
        float BestSX = 850.f;
        float BestSY = 405.f;
        bool bFoundFullContained = false;

        for (const double dAz : AzDeltas)
        {
            const double CandAz = AzBaseDeg + dAz;
            const double AzPenalty = 1.0 + 0.0005 * FMath::Abs(dAz);
            for (const float CandSX : TargetSXGrid)
            {
                for (const float CandSY : TargetSYGrid)
                {
                    // First bracket maximum slant that stays strictly inside the rendered terrain box.
                    double TerrLo = MinSlantCm;
                    double TerrHi = bFoundFullContained
                        ? FMath::Min(MaxSlantCm, (BestScore / AzPenalty) * 1.01)
                        : MaxSlantCm;
                    if (TerrHi <= MinSlantCm) continue;

                    const auto HiTerrainCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, TerrHi, ElevDeg, CandSX, CandSY, AspectRatio);
                    if (!CheckCandidateFrustumInTerrain(HiTerrainCand, AspectRatio, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm, CoarseSways))
                    {
                        // Binary search max terrain-safe slant for this pose.
                        const auto LoTerrainCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, TerrLo, ElevDeg, CandSX, CandSY, AspectRatio);
                        if (!CheckCandidateFrustumInTerrain(LoTerrainCand, AspectRatio, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm, CoarseSways))
                        {
                            continue;
                        }
                        double BLo = TerrLo, BHi = TerrHi;
                        for (int32 Iter = 0; Iter < 12; ++Iter)
                        {
                            const double BMid = 0.5 * (BLo + BHi);
                            const auto BMidCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, BMid, ElevDeg, CandSX, CandSY, AspectRatio);
                            if (CheckCandidateFrustumInTerrain(BMidCand, AspectRatio, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm, CoarseSways))
                            {
                                BLo = BMid;
                            }
                            else
                            {
                                BHi = BMid;
                            }
                        }
                        TerrHi = BLo;
                    }

                    const auto HiCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, TerrHi, ElevDeg, CandSX, CandSY, AspectRatio);
                    if (!CheckOverviewContained(HiCand, SearchPts, AspectRatio, SolveMarginPx, CoarseSways,
                                                LeftLandmarkCm, RightLandmarkCm, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm))
                    {
                        continue;
                    }

                    double Lo = MinSlantCm;
                    double Hi = TerrHi;
                    for (int32 Iter = 0; Iter < 14; ++Iter)
                    {
                        const double Mid = 0.5 * (Lo + Hi);
                        const auto MidCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, CandAz, Mid, ElevDeg, CandSX, CandSY, AspectRatio);
                        if (CheckOverviewContained(MidCand, SearchPts, AspectRatio, SolveMarginPx, CoarseSways,
                                                   LeftLandmarkCm, RightLandmarkCm, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm))
                        {
                            Hi = Mid;
                        }
                        else
                        {
                            Lo = Mid;
                        }
                    }

                    const double Score = Hi * AzPenalty;
                    if (!bFoundFullContained || Score < BestScore)
                    {
                        bFoundFullContained = true;
                        BestScore = Score;
                        BestSlantCm = Hi;
                        BestAzDeg = CandAz;
                        BestSX = CandSX;
                        BestSY = CandSY;
                    }
                }
            }
        }

        if (bFoundFullContained)
        {
            double Lo = FMath::Max(MinSlantCm, BestSlantCm * 0.92);
            double Hi = BestSlantCm * 1.06;
            const auto QuickHi = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, Hi, ElevDeg, BestSX, BestSY, AspectRatio);
            if (!CheckOverviewContained(QuickHi, SearchPts, AspectRatio, SolveMarginPx, FullSways,
                                        LeftLandmarkCm, RightLandmarkCm, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm))
            {
                Hi = BestSlantCm;
            }
            for (int32 Iter = 0; Iter < 20; ++Iter)
            {
                const double Mid = 0.5 * (Lo + Hi);
                const auto MidCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, Mid, ElevDeg, BestSX, BestSY, AspectRatio);
                if (CheckOverviewContained(MidCand, SearchPts, AspectRatio, SolveMarginPx, FullSways,
                                           LeftLandmarkCm, RightLandmarkCm, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm))
                {
                    Hi = Mid;
                }
                else
                {
                    Lo = Mid;
                }
            }

            const auto FinalCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, Hi * 1.02, ElevDeg, BestSX, BestSY, AspectRatio);
            if (CheckOverviewContained(FinalCand, SearchPts, AspectRatio, 16.f, FullSways,
                                       LeftLandmarkCm, RightLandmarkCm, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm))
            {
                return FinalCand;
            }
            const auto TightCand = MakeOverviewCandidate(BasePreset, ObbCenterCm, BestAzDeg, Hi * 1.005, ElevDeg, BestSX, BestSY, AspectRatio);
            if (CheckOverviewContained(TightCand, SearchPts, AspectRatio, 16.f, FullSways,
                                       LeftLandmarkCm, RightLandmarkCm, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm))
            {
                return TightCand;
            }
        }

        // 4. Phase B: Terrain-Clamped Max-Coverage Overview Solver (Spa, Suzuka, or any circuit
        //    whose rendered terrain box is tighter than full-track pull-back).
        //    Strictly keeps 100% of viewport rays inside TerrainBoundsCm - 50 m across all 5 sways,
        //    maximizing visible circuit coverage in the UI-safe region & screen.
        const double BoundedSwingDeg = FMath::Min(BasePreset.AzimuthSwingDeg, 2.0);
        const FVector2D TerrainCenter = TerrainBoundsCm.GetCenter();
        const FVector2D TerrainExtent = TerrainBoundsCm.GetExtent();
        const double LandmarkLen = FMath::Max(1.0, LandmarkDir.Size());

        // Subsample centerline for fast coarse scoring (180 points -> < 2 ms total coarse search).
        const int32 CoarseStep = FMath::Max(1, N / 180);
        TArray<FVector> CoarseTrackPts;
        CoarseTrackPts.Reserve(N / CoarseStep + 2);
        for (int32 I = 0; I < N; I += CoarseStep)
        {
            CoarseTrackPts.Add(Survey->Line[I]);
        }

        // Candidate azimuths: terrain-aligned cardinal axes (maximize rectangular frustum area inside
        // axis-aligned terrain box!) + PCA azimuth, filtered to preserve 2D diagram L->R polarity.
        TArray<double> CandAzimuths;
        static constexpr double CardinalAxes[] = {-90.0, 0.0, 90.0, 180.0};
        static constexpr double CardinalOffsets[] = {-6.0, -3.0, 0.0, 3.0, 6.0};
        auto TryAddAzimuth = [&](double AzDeg)
        {
            const double Wrapped = FMath::UnwindDegrees(AzDeg);
            const double Rad = FMath::DegreesToRadians(Wrapped);
            const FVector2D RightXY(FMath::Sin(Rad), -FMath::Cos(Rad));
            if (FVector2D::DotProduct(LandmarkDir, RightXY) <= 0.25 * LandmarkLen)
            {
                return;
            }
            for (const double Existing : CandAzimuths)
            {
                if (FMath::Abs(FMath::FindDeltaAngleDegrees(Existing, Wrapped)) < 2.0)
                {
                    return;
                }
            }
            CandAzimuths.Add(Wrapped);
        };
        for (const double Axis : CardinalAxes)
        {
            for (const double Off : CardinalOffsets)
            {
                TryAddAzimuth(Axis + Off);
            }
        }
        TryAddAzimuth(AzBaseDeg);
        if (CandAzimuths.IsEmpty())
        {
            CandAzimuths.Add(AzBaseDeg);
        }

        static constexpr float CoarseFovs[] = {48.f, 54.f};
        static constexpr double CoarseElevs[] = {68.0, 72.0, 76.0, 79.0};
        static constexpr double OffsetFracs[] = {-0.28, -0.14, 0.0, 0.14, 0.28};

        auto SolveMaxTerrainSlant = [&](const FVector& TargetCm, double AzDeg, double CandElev, float CandFov,
                                        TArrayView<const double> Sways, int32 Iters, double& OutSlantCm) -> bool
        {
            double Lo = 25000.0;
            double Hi = 450000.0;
            const auto LoCand = MakeTerrainClampedOverviewCandidate(BasePreset, TargetCm, AzDeg, Lo, CandElev, CandFov, BoundedSwingDeg);
            if (!CheckCandidateFrustumInTerrain(LoCand, AspectRatio, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm, Sways))
            {
                return false;
            }
            for (int32 Iter = 0; Iter < Iters; ++Iter)
            {
                const double Mid = 0.5 * (Lo + Hi);
                const auto MidCand = MakeTerrainClampedOverviewCandidate(BasePreset, TargetCm, AzDeg, Mid, CandElev, CandFov, BoundedSwingDeg);
                if (CheckCandidateFrustumInTerrain(MidCand, AspectRatio, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm, Sways))
                {
                    Lo = Mid;
                }
                else
                {
                    Hi = Mid;
                }
            }
            OutSlantCm = Lo * 0.992;
            return true;
        };

        bool bFoundClamped = false;
        double BestClampedScore = -1.0;
        double BestClampedAz = CandAzimuths[0];
        double BestClampedElev = 74.0;
        float BestClampedFov = 48.f;
        FVector BestClampedTarget(TerrainCenter.X, TerrainCenter.Y, MidZCm);
        double BestClampedSlant = 120000.0;

        for (const float CandFov : CoarseFovs)
        {
            for (const double CandElev : CoarseElevs)
            {
                const double ElevBonus = 0.004 * (1.0 - FMath::Abs(CandElev - 74.0) / 10.0);
                for (const double CandAz : CandAzimuths)
                {
                    for (const double Fx : OffsetFracs)
                    {
                        for (const double Fy : OffsetFracs)
                        {
                            const FVector TargetCm(
                                TerrainCenter.X + Fx * TerrainExtent.X,
                                TerrainCenter.Y + Fy * TerrainExtent.Y,
                                MidZCm);
                            double MaxSlant = 0.0;
                            if (!SolveMaxTerrainSlant(TargetCm, CandAz, CandElev, CandFov, CoarseSways, 11, MaxSlant))
                            {
                                continue;
                            }
                            const auto Cand = MakeTerrainClampedOverviewCandidate(BasePreset, TargetCm, CandAz, MaxSlant, CandElev, CandFov, BoundedSwingDeg);
                            double MinSafe = 0.0, MinScreen = 0.0;
                            if (!EvaluateOverviewCoverage(Cand, CoarseTrackPts, AspectRatio, CoarseSways,
                                                          LeftLandmarkCm, RightLandmarkCm, MinSafe, MinScreen))
                            {
                                continue;
                            }
                            const double Score = MinSafe + 0.40 * MinScreen + ElevBonus;
                            if (!bFoundClamped || Score > BestClampedScore)
                            {
                                bFoundClamped = true;
                                BestClampedScore = Score;
                                BestClampedAz = CandAz;
                                BestClampedElev = CandElev;
                                BestClampedFov = CandFov;
                                BestClampedTarget = TargetCm;
                                BestClampedSlant = MaxSlant;
                            }
                        }
                    }
                }
            }
        }

        if (!bFoundClamped)
        {
            // Ultra-safe centered fallback guaranteed inside terrain bounds.
            double FallbackSlant = 120000.0;
            SolveMaxTerrainSlant(FVector(TerrainCenter.X, TerrainCenter.Y, MidZCm), AzBaseDeg, 78.0, 48.f, FullSways, 16, FallbackSlant);
            return MakeTerrainClampedOverviewCandidate(BasePreset, FVector(TerrainCenter.X, TerrainCenter.Y, MidZCm), AzBaseDeg, FallbackSlant, 78.0, 48.f, BoundedSwingDeg);
        }

        // 5. Fine local refinement around coarse winner using full 5 sway extrema and full dense envelope.
        double FineBestScore = -1.0;
        TourTrackRegistry::FShowcaseCameraPreset FineBestPreset =
            MakeTerrainClampedOverviewCandidate(BasePreset, BestClampedTarget, BestClampedAz, BestClampedSlant, BestClampedElev, BestClampedFov, BoundedSwingDeg);
        bool bHasFine = false;

        static constexpr double FineAzStep[] = {-3.0, -1.5, 0.0, 1.5, 3.0};
        static constexpr double FineElevStep[] = {-2.0, 0.0, 2.0};
        static constexpr double FinePosStepCm[] = {-6000.0, 0.0, 6000.0};

        for (const double dElev : FineElevStep)
        {
            const double CandElev = FMath::Clamp(BestClampedElev + dElev, 64.0, 80.0);
            const double ElevBonus = 0.004 * (1.0 - FMath::Abs(CandElev - 74.0) / 10.0);
            for (const double dAz : FineAzStep)
            {
                const double CandAz = BestClampedAz + dAz;
                for (const double dX : FinePosStepCm)
                {
                    for (const double dY : FinePosStepCm)
                    {
                        const FVector TargetCm(BestClampedTarget.X + dX, BestClampedTarget.Y + dY, MidZCm);
                        double MaxSlant = 0.0;
                        if (!SolveMaxTerrainSlant(TargetCm, CandAz, CandElev, BestClampedFov, FullSways, 16, MaxSlant))
                        {
                            continue;
                        }
                        const auto Cand = MakeTerrainClampedOverviewCandidate(BasePreset, TargetCm, CandAz, MaxSlant, CandElev, BestClampedFov, BoundedSwingDeg);
                        if (!CheckCandidateFrustumInTerrain(Cand, AspectRatio, TerrainBoundsCm, *Survey, OverviewTerrainSafetyMarginCm, FullSways))
                        {
                            continue;
                        }
                        double MinSafe = 0.0, MinScreen = 0.0;
                        if (!EvaluateOverviewCoverage(Cand, DensePts, AspectRatio, FullSways,
                                                      LeftLandmarkCm, RightLandmarkCm, MinSafe, MinScreen))
                        {
                            continue;
                        }
                        const double Score = MinSafe + 0.40 * MinScreen + ElevBonus;
                        if (!bHasFine || Score > FineBestScore)
                        {
                            bHasFine = true;
                            FineBestScore = Score;
                            FineBestPreset = Cand;
                        }
                    }
                }
            }
        }

        return FineBestPreset;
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
        // Perf 2.2 Wave 2.2A (A3): Tightened from 1000 -> 780 cm (car far bumper is ~519 cm from overhead
        // softbox) so outer gallery walls outside the hero floor halo skip LTC area-light evaluation.
        StudioOverhead->SetAttenuationRadius(780.f);
        StudioOverhead->SetSourceWidth(620.f);
        StudioOverhead->SetSourceHeight(200.f);
        StudioOverhead->SetBarnDoorAngle(52.f);
        StudioOverhead->SetBarnDoorLength(40.f);
        StudioOverhead->SetLightColor(FLinearColor(0.99f, 0.99f, 1.0f));
        StudioOverhead->SetIntensity(TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::ShowroomOverheadSoftboxPhysicalCd));
        StudioOverhead->SetSpecularScale(1.30f);
        StudioOverhead->SetCastShadows(true);
        StudioOverhead->ShadowResolutionScale = 0.5f;
        StudioOverhead->SetCastVolumetricShadow(false);
        StudioOverhead->bAffectTranslucentLighting = false;
    }

    // 2) Wide elevated front-left sculpting soft fill + flank ribbon (non-shadow-casting):
    //    lifts the cross-lit camera-facing flank, doors, forged spokes, and brake calipers
    //    with one continuous reflection ribbon while preserving deep wheel-arch & cabin contrast.
    if (StudioKey)
    {
        AimAt(StudioKey, ToStage(FVector(460., -580., 230.)), CarMid + TourMenuStageInternal::RotateShowroomOffset(FVector(15., 0., 8.)));
        StudioKey->SetAttenuationRadius(1020.f);
        StudioKey->SetSourceWidth(580.f);
        StudioKey->SetSourceHeight(180.f);
        StudioKey->SetBarnDoorAngle(54.f);
        StudioKey->SetLightColor(FLinearColor(0.98f, 0.988f, 1.0f));
        StudioKey->SetIntensity(TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::ShowroomKeySoftboxPhysicalCd));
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
        StudioRim->SetAttenuationRadius(920.f);
        StudioRim->SetSourceWidth(540.f);
        StudioRim->SetSourceHeight(105.f);
        StudioRim->SetBarnDoorAngle(44.f);
        StudioRim->SetLightColor(FLinearColor(0.86f, 0.93f, 1.0f));
        StudioRim->SetIntensity(TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::ShowroomRimSoftboxPhysicalCd));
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

    if (!CachedWorldClouds.IsValid() || !CachedWorldSkyLight.IsValid() || !CachedWorldSun.IsValid())
    {
        for (TActorIterator<AActor> It(World); It; ++It)
        {
            AActor* Actor = *It;
            if (!Actor) continue;
            if (!CachedWorldClouds.IsValid())   CachedWorldClouds   = Actor->FindComponentByClass<UVolumetricCloudComponent>();
            if (!CachedWorldSkyLight.IsValid()) CachedWorldSkyLight = Actor->FindComponentByClass<USkyLightComponent>();
            if (!CachedWorldSun.IsValid())      CachedWorldSun      = Actor->FindComponentByClass<UDirectionalLightComponent>();
            if (CachedWorldClouds.IsValid() && CachedWorldSkyLight.IsValid() && CachedWorldSun.IsValid()) break;
        }
    }

    // Keep outdoor UVolumetricCloudComponent visible so the Showroom's overhead glass skylight
    // retains real sky clouds, while disabling leaked SkyLight CloudAO & Sun cloud shadows indoors.
    const bool bWorldCloudsVisible = !CachedWorldClouds.IsValid() || CachedWorldClouds->IsVisible();
    const bool bEffectiveEnable = bEnableCloudShadows && bWorldCloudsVisible;
    if (USkyLightComponent* SkyLight = CachedWorldSkyLight.Get())
    {
        const uint32 Target = bEffectiveEnable ? 1u : 0u;
        if (SkyLight->bCloudAmbientOcclusion != Target)
        {
            SkyLight->bCloudAmbientOcclusion = Target;
            SkyLight->MarkRenderStateDirty();
        }
    }
    if (UDirectionalLightComponent* Sun = CachedWorldSun.Get())
    {
        const uint32 Target = bEffectiveEnable ? 1u : 0u;
        if (Sun->bCastCloudShadows != Target)
        {
            Sun->bCastCloudShadows = Target;
            Sun->MarkRenderStateDirty();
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

namespace
{
constexpr int32 ShowroomSourceHeroForcedLodModel = 1;  // 1-based -> lossless LOD0 for 70mm telephoto Showroom
constexpr int32 ShowroomHWRTProxyMinLodIndex = 1;      // 0-based -> LOD1 painted MID for Lumen HWRT reflections
constexpr int32 ShowroomHWRTProxyForcedLodModel = 2;   // 1-based -> LOD1
constexpr int32 ShowroomShadowProxyMinLodIndex = 1;    // 0-based -> LOD1 opaque Depth-Only shadow proxy (0 self-shadow acne on LOD0)
const FName ShowroomHWRTProxyTag(TEXT("TourShowroomHWRTProxy"));
const FName ShowroomHWRTNoShadowProxyTag(TEXT("TourShowroomHWRTNoShadowProxy"));
const FName ShowroomShadowProxyTag(TEXT("TourShowroomOpaqueShadowProxy"));
} // namespace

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

        const bool bSrcCastsShadow = (Src->CastShadow != 0);
        const bool bDecoupleOpaqueShadowProxy = bSrcCastsShadow && ATourCarBody::HasAnyMaskedMaterialSlot(Src);

        // Keep 100% lossless LOD0 visual mesh in the main raster pass while delegating:
        //  1) HWRT / Lumen scene representation to a locked LOD1 painted-MID proxy
        //  2) For shadow-casting masked shells (GT3 BODY/CHASSIS), VSM ShadowDepths to a single dedicated
        //     LOD1 opaque Depth-Only proxy (0 Masked/Two-Sided PS, 0 caliper shadow bloat, +1 instance only).
        Src->bOverrideMinLOD = false;
        Src->SetForcedLodModel(ShowroomSourceHeroForcedLodModel);
        Src->SetCastShadow(false);
        Src->bCastDynamicShadow = false;
        Src->bCastHiddenShadow = false;
        Src->bVisibleInRayTracing = false;
        Src->bAffectDistanceFieldLighting = false;
        Src->bAffectDynamicIndirectLighting = false;
        Src->bAffectIndirectLightingWhileHidden = false;
        Src->bCastContactShadow = true;
        Src->MarkRenderStateDirty();

        // 1) Locked LOD1 HWRT / Lumen proxy with original painted MIDs & M_Gt3Mirror 100% preserved.
        const FName HWRTProxyName = MakeUniqueObjectName(PreviewCar, UStaticMeshComponent::StaticClass(), TEXT("ShowroomLod1Proxy"));
        UStaticMeshComponent* HWRTProxy = NewObject<UStaticMeshComponent>(PreviewCar, HWRTProxyName);
        if (!HWRTProxy) continue;

        const bool bHWRTProxyCastsShadow = bSrcCastsShadow && !bDecoupleOpaqueShadowProxy;
        HWRTProxy->SetStaticMesh(Mesh);
        const int32 NumMats = Src->GetNumMaterials();
        for (int32 M = 0; M < NumMats; ++M)
        {
            if (UMaterialInterface* Mat = Src->GetMaterial(M))
            {
                HWRTProxy->SetMaterial(M, Mat);
            }
        }
        HWRTProxy->SetMobility(EComponentMobility::Movable);
        HWRTProxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        HWRTProxy->SetGenerateOverlapEvents(false);
        HWRTProxy->SetCanEverAffectNavigation(false);
        HWRTProxy->bOverrideMinLOD = true;
        HWRTProxy->MinLOD = ShowroomHWRTProxyMinLodIndex;
        HWRTProxy->SetForcedLodModel(ShowroomHWRTProxyForcedLodModel);
        HWRTProxy->bRenderInMainPass = true;
        HWRTProxy->SetHiddenInGame(true, false);
        HWRTProxy->SetVisibility(bShowroomVisible, false);
        HWRTProxy->SetCastShadow(bHWRTProxyCastsShadow && bShowroomVisible);
        HWRTProxy->bCastDynamicShadow = bHWRTProxyCastsShadow;
        HWRTProxy->bCastHiddenShadow = bHWRTProxyCastsShadow && bShowroomVisible;
        HWRTProxy->bCastContactShadow = false;
        HWRTProxy->bVisibleInRayTracing = bShowroomVisible;
        HWRTProxy->bAffectDistanceFieldLighting = bShowroomVisible;
        HWRTProxy->bAffectDynamicIndirectLighting = bShowroomVisible;
        HWRTProxy->bAffectIndirectLightingWhileHidden = bShowroomVisible;
        HWRTProxy->ComponentTags.AddUnique(bHWRTProxyCastsShadow ? ShowroomHWRTProxyTag : ShowroomHWRTNoShadowProxyTag);
        TourMenuStageInternal::EnableShowroomLightingChannels(HWRTProxy);
        HWRTProxy->SetupAttachment(Src);
        HWRTProxy->SetRelativeTransform(FTransform::Identity);
        HWRTProxy->RegisterComponent();
        PreviewCarProxies.Add(HWRTProxy);

        // 2) P1.0-A: Dedicated LOD1 opaque Depth-Only shadow proxy ONLY for masked shadow-casting shells.
        if (bDecoupleOpaqueShadowProxy)
        {
            const FName ShadowProxyName = MakeUniqueObjectName(PreviewCar, UStaticMeshComponent::StaticClass(), TEXT("ShowroomOpaqueShadowProxy"));
            if (UStaticMeshComponent* ShadowProxy = NewObject<UStaticMeshComponent>(PreviewCar, ShadowProxyName))
            {
                const int32 ShadowLodIdx = FMath::Min(ShowroomShadowProxyMinLodIndex, Mesh->GetNumLODs() - 1);
                ShadowProxy->SetStaticMesh(Mesh);
                ATourCarBody::ApplyOpaqueShadowOnlyMaterials(ShadowProxy, Src);
                ShadowProxy->SetMobility(EComponentMobility::Movable);
                ShadowProxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                ShadowProxy->SetGenerateOverlapEvents(false);
                ShadowProxy->SetCanEverAffectNavigation(false);
                ShadowProxy->bOverrideMinLOD = true;
                ShadowProxy->MinLOD = ShadowLodIdx;
                ShadowProxy->SetForcedLodModel(ShadowLodIdx + 1);
                ShadowProxy->SetRenderInMainPass(false);
                ShadowProxy->SetRenderInDepthPass(false);
                ShadowProxy->bUseAsOccluder = false;
                ShadowProxy->SetReceivesDecals(false);
                ShadowProxy->bEvaluateWorldPositionOffset = false;
                ShadowProxy->bWorldPositionOffsetWritesVelocity = false;
                ShadowProxy->SetHiddenInGame(true, false);
                ShadowProxy->SetVisibility(bShowroomVisible, false);
                ShadowProxy->SetCastShadow(bShowroomVisible);
                ShadowProxy->bCastDynamicShadow = true;
                ShadowProxy->bCastHiddenShadow = bShowroomVisible;
                ShadowProxy->bCastContactShadow = false;
                ShadowProxy->bVisibleInRayTracing = false;
                ShadowProxy->bAffectDistanceFieldLighting = false;
                ShadowProxy->bAffectDynamicIndirectLighting = false;
                ShadowProxy->bAffectIndirectLightingWhileHidden = false;
                ShadowProxy->ComponentTags.AddUnique(ShowroomShadowProxyTag);
                TourMenuStageInternal::EnableShowroomLightingChannels(ShadowProxy);
                ShadowProxy->SetupAttachment(Src);
                ShadowProxy->SetRelativeTransform(FTransform::Identity);
                ShadowProxy->RegisterComponent();
                PreviewCarProxies.Add(ShadowProxy);
            }
        }
    }
}

namespace
{
TAtomic<int32> GActiveShowroomSpgStageCount(0);
bool GShowroomSpgSinkRegistered = false;

void OnShowroomSpgScalabilitySink()
{
    if (GActiveShowroomSpgStageCount.Load() > 0)
    {
        ATourMenuStage::AlignShowroomSpgDownsampleToScalabilityTier();
    }
}

void EnsureShowroomSpgSinkRegistered()
{
    if (!GShowroomSpgSinkRegistered)
    {
        GShowroomSpgSinkRegistered = true;
        IConsoleManager::Get().RegisterConsoleVariableSink_Handle(
            FConsoleCommandDelegate::CreateStatic(&OnShowroomSpgScalabilitySink));
    }
}
} // namespace

void ATourMenuStage::AlignShowroomSpgDownsampleToScalabilityTier()
{
    static IConsoleVariable* SpgDownsample = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"));
    if (!SpgDownsample || ((SpgDownsample->GetFlags() & ECVF_SetByMask) > ECVF_SetByScalability))
    {
        return;
    }
    static const IConsoleVariable* GiAllow = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Lumen.DiffuseIndirect.Allow"));
    if (GiAllow && GiAllow->GetInt() == 0)
    {
        return;
    }
    static const IConsoleVariable* SgGi = IConsoleManager::Get().FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));
    const int32 GiLevel = SgGi ? FMath::Clamp(SgGi->GetInt(), 0, ScalabilityUltraTierIndex) : ScalabilityEpicTierIndex;
    if (GiLevel < ScalabilityMinLumenGiTierIndex)
    {
        return;
    }

    const FString GiSection = (GiLevel >= ScalabilityUltraTierIndex)
        ? FString(TEXT("GlobalIlluminationQuality@Cine"))
        : FString::Printf(TEXT("GlobalIlluminationQuality@%d"), GiLevel);

    int32 TierSpgDownsample = (GiLevel >= ScalabilityUltraTierIndex)
        ? ShowroomSpgDownsampleUltra
        : ShowroomSpgDownsampleEpic;
    if (GConfig)
    {
        GConfig->GetInt(*GiSection, TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), TierSpgDownsample, GScalabilityIni);
    }

    if (SpgDownsample->GetInt() != TierSpgDownsample)
    {
        SpgDownsample->Set(TierSpgDownsample, ECVF_SetByScalability);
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
                        const bool bIsShadowOnlyProxy = SM->ComponentTags.Contains(ShowroomShadowProxyTag);
                        const bool bIsNoShadowHWRTProxy = SM->ComponentTags.Contains(ShowroomHWRTNoShadowProxyTag);
                        SM->SetVisibility(bShowroomVisible, false);
                        SM->SetHiddenInGame(true, false);
                        if (bIsShadowOnlyProxy)
                        {
                            SM->SetRenderInMainPass(false);
                            SM->SetRenderInDepthPass(false);
                            SM->SetCastShadow(bShowroomVisible);
                            SM->bCastHiddenShadow = bShowroomVisible;
                            SM->bVisibleInRayTracing = false;
                            SM->bAffectDistanceFieldLighting = false;
                            SM->bAffectDynamicIndirectLighting = false;
                            SM->bAffectIndirectLightingWhileHidden = false;
                        }
                        else
                        {
                            const bool bCast = !bIsNoShadowHWRTProxy && bShowroomVisible;
                            SM->SetCastShadow(bCast);
                            SM->bCastHiddenShadow = bCast;
                            SM->bVisibleInRayTracing = bShowroomVisible;
                            SM->bAffectDistanceFieldLighting = bShowroomVisible;
                            SM->bAffectDynamicIndirectLighting = bShowroomVisible;
                            SM->bAffectIndirectLightingWhileHidden = bShowroomVisible;
                        }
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
                    // Empty placeholder StaticMeshComponents (e.g. inactive track shadow proxies in Showroom) stay hidden.
                    SM->SetVisibility(false, false);
                    SM->SetHiddenInGame(true, false);
                    SM->SetCastShadow(false);
                    SM->MarkRenderStateDirty();
                    continue;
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

    // Enforce Showroom dry isolation & Circuit TopDown haze/rain guard whenever visibility toggles.
    const TourMenuStageInternal::FStageWeatherPreviewState Wx =
        TourMenuStageInternal::StageWeatherStateMap().FindRef(this);
    TourMenuStageInternal::ApplyMenuStageWeatherGuards(
        GetWorld(), bShowroomVisible, View, Wx.Preset, Wx.Seed, StageClock, CurCircuitFov,
        TourMenuStageInternal::IsDeterministicMenuCaptureCmd());

    if (bShowroomVisible)
    {
        EnsureShowroomSpgSinkRegistered();
        if (!bShowroomSpgSinkActive)
        {
            ++GActiveShowroomSpgStageCount;
            bShowroomSpgSinkActive = true;
        }
        AlignShowroomSpgDownsampleToScalabilityTier();
    }
    else if (bShowroomSpgSinkActive)
    {
        --GActiveShowroomSpgStageCount;
        bShowroomSpgSinkActive = false;
    }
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
    if (bShowroomSpgSinkActive)
    {
        --GActiveShowroomSpgStageCount;
        bShowroomSpgSinkActive = false;
    }
    TourMenuStageInternal::StageWeatherStateMap().Remove(this);
    TourMenuStageInternal::RestoreWeatherMpcAfterMenu(GetWorld());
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
    TourMenuStageInternal::ForcePreviewCarTextureResidency(PreviewCar, 30.f);
    TourMenuStageInternal::ApplyShowroomChannelsToActor(PreviewCar);
    if (UDecalComponent* Shadow = FTourLookDev::AttachCarGroundingShadow(PreviewCar))
    {
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * 0.5 - 3. * Stretch, 0., -50.));
    }
    BuildPreviewCarLodProxies();
    ApplyShowroomVisibility();
    bShowroomCameraInit = false;
    TickShowroomCamera(0.f, true);
    // Disable Showroom CircleDOF at 4K for sharper car & gallery detail.
    ShowroomFocalDistance = 0.f;
}

void ATourMenuStage::ComputeShowroomPoseTargets(bool bGarage, FVector& OutCamLoc, FVector& OutTargetLoc) const
{
    double Scale = 1.0;
    double BodyCentreCm = 0.0;
    if (PreviewCar)
    {
        const auto& Loaded = PreviewCar->Vehicle();
        Scale = Loaded.CameraScale > 0. ? Loaded.CameraScale : 1.;
        BodyCentreCm = Loaded.BodyCentreCm;
    }
    const FVector Origin(0., ShowroomOffsetY, 0.);
    const FVector BaseTargetLocal = Origin + TourMenuStageInternal::RotateShowroomOffset(FVector(BodyCentreCm * 0.25, 0., 56. * Scale));
    const FVector BaseCamLocal = Origin + TourMenuStageInternal::RotateShowroomOffset(FVector(785. * Scale, -620. * Scale, 134. * Scale));
    const FVector BaseBoom = BaseCamLocal - BaseTargetLocal;
    const FVector Fwd = (BaseTargetLocal - BaseCamLocal).GetSafeNormal();
    const FVector Right = (FVector::UpVector ^ Fwd).GetSafeNormal();

    const float BoomMult = bGarage ? GarageBoomMultiplier : (HomeBoomMultiplier * 1.07f);
    // Home: right session column sits on X=1158..1555 -> nudge target right so the full car sits cleanly inside open X=109..1130 stage.
    // Garage: no right wall! Center in open X=109..1600 stage with 1.15x boom pull-back (~0.87x framing) above two-tier dock.
    const FVector TargetOffset = bGarage
        ? (-Right * (22.0 * Scale) + FVector(0., 0., -10.0 * Scale))
        : (Right * (108.0 * Scale) + FVector(0., 0., -4.0 * Scale));

    const FVector TargetLocal = BaseTargetLocal + TargetOffset;
    const FVector CamLocal = TargetLocal + BaseBoom * double(BoomMult);
    OutTargetLoc = GetActorLocation() + TargetLocal;
    OutCamLoc = GetActorLocation() + CamLocal;
}

void ATourMenuStage::SetShowroomCameraMode(bool bInGarageMode)
{
    if (bGarageCameraMode == bInGarageMode) return;
    bGarageCameraMode = bInGarageMode;
    if (TourMenuStageInternal::IsDeterministicMenuCaptureCmd())
    {
        TickShowroomCamera(0.f, true);
    }
}

void ATourMenuStage::TickShowroomCamera(float Dt, bool bSnap)
{
    FVector GoalCam = FVector::ZeroVector;
    FVector GoalTarget = FVector::ZeroVector;
    ComputeShowroomPoseTargets(bGarageCameraMode, GoalCam, GoalTarget);
    const float GoalBoom = bGarageCameraMode ? GarageBoomMultiplier : HomeBoomMultiplier;

    if (!bShowroomCameraInit || bSnap || Dt <= 0.f)
    {
        CurShowroomCamLoc = GoalCam;
        CurShowroomTargetLoc = GoalTarget;
        CurrentShowroomBoomMultiplier = GoalBoom;
        bShowroomCameraInit = true;
    }
    else
    {
        constexpr float InterpSpeed = 6.5f;
        CurShowroomCamLoc = FMath::VInterpTo(CurShowroomCamLoc, GoalCam, Dt, InterpSpeed);
        CurShowroomTargetLoc = FMath::VInterpTo(CurShowroomTargetLoc, GoalTarget, Dt, InterpSpeed);
        CurrentShowroomBoomMultiplier = FMath::FInterpTo(CurrentShowroomBoomMultiplier, GoalBoom, Dt, InterpSpeed);
    }

    const FRotator Look = FRotationMatrix::MakeFromX(CurShowroomTargetLoc - CurShowroomCamLoc).Rotator();
    ShowroomView = FTransform(Look, CurShowroomCamLoc);
}

void ATourMenuStage::ApplyPaint(const TourMenu::FPaintVariant& Paint)
{
    if (PreviewCar)
    {
        TourVehicleRegistry::FVehiclePaintDescriptor Desc;
        Desc.Id = *Paint.Id;
        Desc.Name = *Paint.Name;
        Desc.NameZh = *Paint.NameZh;
        Desc.Kind = Paint.Kind;
        Desc.Color = Paint.Color;
        Desc.AccentColor = Paint.AccentColor;
        Desc.Metallic = Paint.Metallic;
        Desc.Roughness = Paint.Roughness;
        Desc.Coat = Paint.Coat;
        Desc.CoatRoughness = Paint.CoatRoughness;
        Desc.FlakeStrength = Paint.FlakeStrength;
        Desc.bShowStripe = Paint.bShowStripe;
        Desc.bUniqueOnGrid = Paint.bUniqueOnGrid;
        Desc.HueBucket = Paint.HueBucket;
        Desc.BodyBaseColorPath = Paint.BodyBaseColorPath.IsEmpty() ? nullptr : *Paint.BodyBaseColorPath;
        Desc.GlassBaseColorPath = Paint.GlassBaseColorPath.IsEmpty() ? nullptr : *Paint.GlassBaseColorPath;
        Desc.CaliperColor = Paint.CaliperColor;
        PreviewCar->SetPaintVariant(Desc);
        PreviewCar->PrestreamTextures(30.f, true);
        TourMenuStageInternal::ForcePreviewCarTextureResidency(PreviewCar, 30.f);
    }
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

    TourMenuStageInternal::FStageWeatherPreviewState& Wx =
        TourMenuStageInternal::StageWeatherStateMap().FindOrAdd(this);
    Wx.Preset = State.Weather;
    Wx.Seed = State.WeatherSeed;
    TourMenuStageInternal::ApplyMenuStageWeatherGuards(
        GetWorld(), bShowroomVisible, View, Wx.Preset, Wx.Seed, StageClock, CurCircuitFov,
        TourMenuStageInternal::IsDeterministicMenuCaptureCmd());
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

bool ATourMenuStage::IsCameraFrustumInsideTerrainBounds(
    const FVector& Eye, const FRotator& Rot, float FovDeg, float AspectRatio,
    const FBox2D& TerrainBoundsCm, const TourCircuit::FTourCircuitSurvey& Survey,
    double SafetyMarginCm, double* OutMinEdgeMarginCm, float NdcOverscan)
{
    if (OutMinEdgeMarginCm) *OutMinEdgeMarginCm = -1.0;
    if (!TerrainBoundsCm.bIsValid) return false;

    const double Margin = FMath::Max(0.0, SafetyMarginCm);
    const FBox2D SafeBox(
        TerrainBoundsCm.Min + FVector2D(Margin, Margin),
        TerrainBoundsCm.Max - FVector2D(Margin, Margin));
    if (!SafeBox.bIsValid || SafeBox.Min.X >= SafeBox.Max.X || SafeBox.Min.Y >= SafeBox.Max.Y)
    {
        return false;
    }

    const FRotationMatrix RotMat(Rot);
    const FVector Fwd = RotMat.GetUnitAxis(EAxis::X);
    const FVector Right = RotMat.GetUnitAxis(EAxis::Y);
    const FVector Up = RotMat.GetUnitAxis(EAxis::Z);

    double TanHalfX = 0.0, TanHalfY = 0.0;
    TourMenuSafeFrame::ComputeMaintainYFovHalfTangents(FovDeg, AspectRatio, TanHalfX, TanHalfY);
    const double Scale = FMath::Max(1.0, double(NdcOverscan));
    const double MinGroundZCm = FMath::Min(Survey.MinZCm, Survey.FieldHeightCm) - 100.0;

    static constexpr double PerimeterRays[16][2] = {
        {-1.0,  1.0}, {-0.5,  1.0}, { 0.0,  1.0}, { 0.5,  1.0}, { 1.0,  1.0},
        {-1.0, -1.0}, {-0.5, -1.0}, { 0.0, -1.0}, { 0.5, -1.0}, { 1.0, -1.0},
        {-1.0, -0.5}, {-1.0,  0.0}, {-1.0,  0.5},
        { 1.0, -0.5}, { 1.0,  0.0}, { 1.0,  0.5},
    };

    double WorstEdgeMarginCm = TNumericLimits<double>::Max();
    for (const auto& RayUv : PerimeterRays)
    {
        const FVector Dir = (Fwd
            + Right * (RayUv[0] * Scale * TanHalfX)
            + Up * (RayUv[1] * Scale * TanHalfY)).GetSafeNormal();
        if (Dir.Z >= -0.05)
        {
            return false;
        }

        // Fast conservative pass: ray hits lowest global ground plane strictly inside SafeBox.
        const double TLow = (MinGroundZCm - Eye.Z) / Dir.Z;
        if (TLow <= 0.0)
        {
            return false;
        }
        const FVector2D HitLowXY(Eye.X + Dir.X * TLow, Eye.Y + Dir.Y * TLow);
        if (SafeBox.IsInside(HitLowXY))
        {
            const double EdgeM = FMath::Min(
                FMath::Min(HitLowXY.X - TerrainBoundsCm.Min.X, TerrainBoundsCm.Max.X - HitLowXY.X),
                FMath::Min(HitLowXY.Y - TerrainBoundsCm.Min.Y, TerrainBoundsCm.Max.Y - HitLowXY.Y));
            WorstEdgeMarginCm = FMath::Min(WorstEdgeMarginCm, EdgeM);
            continue;
        }

        // Exact 3D heightfield pass (for elevated outer hillsides like Spa +102 m & Suzuka +40 m).
        if (!Survey.ElevationFallback.IsValid())
        {
            return false;
        }
        double TEnter = 0.0;
        double TExit = TNumericLimits<double>::Max();
        auto ClipSlab = [&](double Origin, double Slope, double MinB, double MaxB) -> bool
        {
            if (FMath::Abs(Slope) <= 1.e-9)
            {
                return Origin >= MinB && Origin <= MaxB;
            }
            double T0 = (MinB - Origin) / Slope;
            double T1 = (MaxB - Origin) / Slope;
            if (T0 > T1) Swap(T0, T1);
            TEnter = FMath::Max(TEnter, T0);
            TExit = FMath::Min(TExit, T1);
            return TExit > TEnter;
        };
        if (!ClipSlab(Eye.X, Dir.X, SafeBox.Min.X, SafeBox.Max.X) ||
            !ClipSlab(Eye.Y, Dir.Y, SafeBox.Min.Y, SafeBox.Max.Y) ||
            TExit <= TEnter)
        {
            return false;
        }

        const FVector ExitPt = Eye + Dir * TExit;
        bool bCov = false;
        const double ExitGroundZCm = Survey.FallbackHeightM(ExitPt.X, ExitPt.Y, bCov) * 100.0;
        if (!bCov || !FMath::IsFinite(ExitGroundZCm) || ExitPt.Z > ExitGroundZCm - 200.0)
        {
            return false;
        }

        // Binary-search exact terrain hit along [TEnter, TExit] to confirm hit inside SafeBox.
        double Lo = TEnter, Hi = TExit;
        for (int32 Iter = 0; Iter < 10; ++Iter)
        {
            const double Mid = 0.5 * (Lo + Hi);
            const FVector Pt = Eye + Dir * Mid;
            bool bMidCov = false;
            const double MidGroundZCm = Survey.FallbackHeightM(Pt.X, Pt.Y, bMidCov) * 100.0;
            if (bMidCov && Pt.Z <= MidGroundZCm)
            {
                Hi = Mid;
            }
            else
            {
                Lo = Mid;
            }
        }
        const FVector HitPt = Eye + Dir * Hi;
        const FVector2D HitXY(HitPt.X, HitPt.Y);
        if (!SafeBox.IsInside(HitXY))
        {
            return false;
        }
        const double EdgeM = FMath::Min(
            FMath::Min(HitXY.X - TerrainBoundsCm.Min.X, TerrainBoundsCm.Max.X - HitXY.X),
            FMath::Min(HitXY.Y - TerrainBoundsCm.Min.Y, TerrainBoundsCm.Max.Y - HitXY.Y));
        WorstEdgeMarginCm = FMath::Min(WorstEdgeMarginCm, EdgeM);
    }

    if (OutMinEdgeMarginCm)
    {
        *OutMinEdgeMarginCm = (WorstEdgeMarginCm < TNumericLimits<double>::Max() * 0.5) ? WorstEdgeMarginCm : 0.0;
    }
    return true;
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
    TickShowroomCamera(Dt, bSnap);
    TickCamera(Dt);
    // Item 553 SSOT hygiene: when UTourWeatherSubsystem is active in the world, it is the single
    // per-tick writer of MPC_TourWeather; avoid redundant per-tick writes from ATourMenuStage::Tick.
    if (!bShowroomVisible && View != TourMenu::EMapView::TopDown)
    {
        UWorld* World = GetWorld();
        if (!World || !World->GetSubsystem<UTourWeatherSubsystem>())
        {
            const TourMenuStageInternal::FStageWeatherPreviewState Wx =
                TourMenuStageInternal::StageWeatherStateMap().FindRef(this);
            TourMenuStageInternal::ApplyMenuStageWeatherGuards(
                World, false, View, Wx.Preset, Wx.Seed, StageClock, CurCircuitFov, bSnap);
        }
    }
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
