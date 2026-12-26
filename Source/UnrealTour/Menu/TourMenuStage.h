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

    // Perspective hero camera pose over the real upgraded 3D Silverstone circuit (Circuit Select).
    void GetCircuitCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                              float& OutFov) const;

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
    double StageClock = 0.;
    double ManualOrbitHoldUntil = 0.;
    float PreviewYaw = -26.f;
    FVector CurCircuitLoc = FVector::ZeroVector;
    FRotator CurCircuitRot = FRotator::ZeroRotator;
    float CurCircuitFov = 48.f;
    FTransform ShowroomView;
    float ShowroomFocalDistance = 0.f;
    FVector PreviewLocation = FVector::ZeroVector;
};
