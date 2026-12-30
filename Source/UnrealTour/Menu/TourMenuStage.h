#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TourMenuMap.h"
#include "TourMenuStage.generated.h"

class UStaticMeshComponent;
class URectLightComponent;
class ATourCarBody;

// Live 3D main-menu backdrop, circuit showcase camera rig, and automotive studio showroom.
UCLASS()
class ATourMenuStage : public AActor
{
    GENERATED_BODY()

public:
    ATourMenuStage();
    virtual void Tick(float Dt) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

    void ApplyState(const TourMenu::FMenuState& State);

    const FTransform& GetShowroomView() const { return ShowroomView; }
    float GetShowroomFocalDistance() const { return ShowroomFocalDistance; }
    // Scheme A2 Garage framing: 1.15x boom pull-back (~0.87x vehicle framing, centered in X=109..1600)
    // smoothly interpolated via VInterpTo (NEVER scales the vehicle Actor).
    void SetShowroomCameraMode(bool bInGarageMode);
    bool IsShowroomGarageMode() const { return bGarageCameraMode; }
    float GetCurrentShowroomBoomMultiplier() const { return CurrentShowroomBoomMultiplier; }
    static constexpr float HomeBoomMultiplier = 1.00f;
    static constexpr float GarageBoomMultiplier = 1.15f;

    // Perspective hero camera pose over the active 3D circuit (Circuit Select).
    void SetCircuitAspectRatio(float AspectRatio);
    void GetCircuitCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                              float& OutFov) const;

    // Pure deterministic showcase camera solver & pose evaluators (shared by runtime & unit tests).
    static TourTrackRegistry::FShowcaseCameraPreset ResolveShowcaseCameraPreset(
        TourTrackRegistry::ETourCircuitId CircuitId, TourMenu::EMapView View, float AspectRatio);
    static void EvaluateShowcaseCameraPoseAtSway(
        const TourTrackRegistry::FShowcaseCameraPreset& Cam, double SwayNorm, double AltNorm,
        FVector& OutLocation, FRotator& OutRotation, float& OutFov);
    static void EvaluateShowcaseCameraPose(
        const TourTrackRegistry::FShowcaseCameraPreset& Cam, double ClockS,
        FVector& OutLocation, FRotator& OutRotation, float& OutFov);
    // Verifies every viewport boundary ray hits rendered terrain strictly inside TerrainBoundsCm
    // inset by SafetyMarginCm (zero visible outer map edge / void across all corners & edges).
    static bool IsCameraFrustumInsideTerrainBounds(
        const FVector& Eye, const FRotator& Rot, float FovDeg, float AspectRatio,
        const FBox2D& TerrainBoundsCm, const TourCircuit::FTourCircuitSurvey& Survey,
        double SafetyMarginCm, double* OutMinEdgeMarginCm = nullptr, float NdcOverscan = 1.01f);

    // Human-readable location subtitle for the currently active Circuit Select hero camera.
    FString GetCircuitCameraCaption() const;

    // Returns true once when a circuit or showcase camera preset switch requires a hard cut.
    bool ConsumeCameraCutRequest();

    const TourMenu::FMapMesh& GetMapMesh() const { return MapMesh; }
    int32 GetRebuildCount() const { return RebuildCount; }
    FString GetBuiltTrackId() const { return BuiltTrackId; }
    bool IsInitialized() const { return bInitialized; }
    bool HasPreviewCar() const { return PreviewCar != nullptr; }
    const FString& GetPreviewVehicleId() const { return PreviewVehicleId; }
    void SetShowroomVisible(bool bVisible);
    bool IsShowroomVisible() const { return bShowroomVisible; }
    void AddShowroomYawOrbit(float NormalizedInput, float Dt);
    float GetPreviewYaw() const { return PreviewYaw; }
    int32 GetPreviewCarProxyCount() const { return PreviewCarProxies.Num(); }
    FVector GetPreviewCarLocation() const { return PreviewLocation; }
    FVector GetMapOrigin() const { return GetActorLocation(); }
    double GetStageClock() const { return StageClock; }

    // The showroom sits 6 km from the Silverstone venue in the same world.
    static constexpr double MapOriginX = 600000.;
    static constexpr double ShowroomOffsetY = 12000.;
    // Parked Showroom preview cars display clean idle/DRL taillights with zero brake flare.
    static constexpr float ShowroomIdleBrakeIntensity = 0.0f;

    // P1.1-B: Showroom Lumen ScreenProbeGather downsample alignment (Epic @3 -> 32, Ultra @Cine -> 16).
    static constexpr int32 ShowroomSpgDownsampleEpic = 32;
    static constexpr int32 ShowroomSpgDownsampleUltra = 16;
    static constexpr int32 ScalabilityUltraTierIndex = 4;
    static constexpr int32 ScalabilityEpicTierIndex = 3;
    static constexpr int32 ScalabilityMinLumenGiTierIndex = 2;

    // Aligns r.Lumen.ScreenProbeGather.DownsampleFactor in Showroom with active GlobalIlluminationQuality tier
    // (respecting higher-priority Console/Code overrides). Wave 2 will also remove the legacy 16 clamp in TourLookDev.cpp.
    static void AlignShowroomSpgDownsampleToScalabilityTier();

private:
    bool EnsureInitialized();
    void BuildShowroom();
    void ConfigureStudioLights();
    void ApplyShowroomVisibility();
    void ApplyShowroomWorldCloudShadows(bool bEnableCloudShadows);
    void BuildPreviewCarLodProxies();
    void DestroyPreviewCarLodProxies();
    void EnsurePreviewCar(const TourMenu::FVehicleEntry& Vehicle);
    void ApplyPaint(const TourMenu::FPaintVariant& Paint);
    void ComputeShowroomPoseTargets(bool bGarage, FVector& OutCamLoc, FVector& OutTargetLoc) const;
    void TickShowroomCamera(float Dt, bool bSnap);
    void TickCamera(float Dt);
    UPROPERTY() TObjectPtr<USceneComponent> Root;
    UPROPERTY() TObjectPtr<UStaticMeshComponent> ShowroomGalleryComp;
    UPROPERTY() TObjectPtr<ATourCarBody> PreviewCar;
    UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> PreviewCarProxies;
    UPROPERTY() TObjectPtr<URectLightComponent> StudioOverhead;
    UPROPERTY() TObjectPtr<URectLightComponent> StudioKey;
    UPROPERTY() TObjectPtr<URectLightComponent> StudioRim;
    UPROPERTY() TObjectPtr<URectLightComponent> StudioWheelFill;
    UPROPERTY() TObjectPtr<URectLightComponent> StudioCounterRim;
    UPROPERTY() TObjectPtr<URectLightComponent> StudioFlankBank;

    TourMenu::FMapMesh MapMesh;
    TourTrackRegistry::ETourCircuitId ActiveCircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
    FString BuiltTrackId;
    int32 BuiltVariation = -1;
    int32 RebuildCount = 0;
    int32 AppliedVehicle = -1;
    int32 AppliedPaint = -1;
    FString PreviewVehicleId;
    FString AppliedPaintId;
    TourMenu::EMapView View = TourMenu::EMapView::Orbit;
    bool bInitialized = false;
    bool bCircuitCameraInit = false;
    bool bCameraCutRequested = false;
    bool bShowroomVisible = true;
    bool bShowroomVisibilityApplied = false;
    bool bCloudShadowsDisabledForShowroom = false;
    bool bShowroomSpgSinkActive = false;
    TWeakObjectPtr<class UVolumetricCloudComponent> CachedWorldClouds;
    TWeakObjectPtr<class USkyLightComponent> CachedWorldSkyLight;
    TWeakObjectPtr<class UDirectionalLightComponent> CachedWorldSun;
    double StageClock = 0.;
    double ManualOrbitHoldUntil = 0.;
    float PreviewYaw = -26.f;
    FVector CurCircuitLoc = FVector::ZeroVector;
    FRotator CurCircuitRot = FRotator::ZeroRotator;
    float CurCircuitFov = 48.f;
    float CircuitAspectRatio = 16.f / 9.f;
    FTransform ShowroomView;
    float ShowroomFocalDistance = 0.f;
    bool bGarageCameraMode = false;
    bool bShowroomCameraInit = false;
    float CurrentShowroomBoomMultiplier = HomeBoomMultiplier;
    FVector CurShowroomCamLoc = FVector::ZeroVector;
    FVector CurShowroomTargetLoc = FVector::ZeroVector;
    FVector PreviewLocation = FVector::ZeroVector;
};
