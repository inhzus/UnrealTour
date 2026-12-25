#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TourMenuMap.h"
#include "TourMenuStage.generated.h"

class UProceduralMeshComponent;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;
class UMaterialInstanceDynamic;
class ATourCarBody;

// Live 3D main-menu backdrop and vehicle showroom.
// - Builds a procedural 1:100 relief diorama of the selected track from the
//   surveyed circuit data (sector lines, kerbs, start gantry, corner markers,
//   animated lap pulse) and drives an orthographic camera over it.
// - Spawns the real ATourCarBody on a rotating showroom turntable and renders
//   it into a render target displayed by the menu HUD.
UCLASS()
class ATourMenuStage : public AActor
{
    GENERATED_BODY()

public:
    ATourMenuStage();
    virtual void Tick(float Dt) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

    void ApplyState(const TourMenu::FMenuState& State);

    // Orthographic camera pose for the selected map view and current clock.
    void GetCameraView(float AspectRatio, FVector& OutLocation, FRotator& OutRotation,
                       float& OutOrthoWidth, float& OutNear, float& OutFar, bool bTrackPage=false) const;

    UTextureRenderTarget2D* GetPreviewTexture() const { return PreviewTarget; }
    const TourMenu::FMapMesh& GetMapMesh() const { return MapMesh; }
    int32 GetRebuildCount() const { return RebuildCount; }
    FString GetBuiltTrackId() const { return BuiltTrackId; }
    bool IsInitialized() const { return bInitialized; }
    bool HasPreviewCar() const { return PreviewCar != nullptr; }
    void SetCaptureEnabled(bool bEnabled) { bCaptureEnabled = bEnabled; }
    FVector GetPreviewCarLocation() const { return PreviewLocation; }
    FVector GetMapOrigin() const { return GetActorLocation(); }
    double GetStageClock() const { return StageClock; }

    // Diorama and showroom sit 6 km from the Silverstone venue in the same world.
    static constexpr double MapOriginX = 600000.;
    static constexpr double ShowroomOffsetY = 12000.;
    static constexpr int32 PreviewWidth = 1152;
    static constexpr int32 PreviewHeight = 720;

private:
    bool EnsureInitialized();
    void BuildShowroom();
    void UploadMap();
    void EnsurePreviewCar(const TourMenu::FVehicleEntry& Vehicle);
    void ApplyPaint(const TourMenu::FPaintVariant& Paint);
    void TickCamera(float Dt);
    void UpdatePulse();
    UMaterialInstanceDynamic* MakeCarMaterial(const FLinearColor& Color, float Roughness, float Metallic,
                                              float Specular, float ClearCoat, float CoatRoughness, float Glow);

    UPROPERTY() TObjectPtr<USceneComponent> Root;
    UPROPERTY() TObjectPtr<UProceduralMeshComponent> MapComp;
    UPROPERTY() TObjectPtr<UProceduralMeshComponent> PulseComp;
    UPROPERTY() TObjectPtr<UProceduralMeshComponent> ShowroomComp;
    UPROPERTY() TObjectPtr<USceneCaptureComponent2D> Capture;
    UPROPERTY() TObjectPtr<UTextureRenderTarget2D> PreviewTarget;
    UPROPERTY() TObjectPtr<ATourCarBody> PreviewCar;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatGround;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatRoad;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatKerbs;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatLines;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatAccents;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatPulse;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatShowroomFloor;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatShowroomWall;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> MatShowroomGlow;

    TourMenu::FMapMesh MapMesh;
    FString BuiltTrackId;
    int32 BuiltVariation = -1;
    int32 RebuildCount = 0;
    int32 AppliedVehicle = -1;
    int32 AppliedPaint = -1;
    FString PreviewVehicleId;
    FString AppliedPaintId;
    TourMenu::EMapView View = TourMenu::EMapView::Orbit;
    bool bInitialized = false;
    bool bCameraInit = false;
    bool bPulseCreated = false;
    bool bCaptureEnabled = true;
    bool bForceCapture = true;
    uint32 CaptureFrame = 0;
    double StageClock = 0.;
    float PreviewYaw = 40.f;
    float CurYaw = -25.f, CurPitch = -66.f, CurZoom = 1.02f;
    FVector PreviewLocation = FVector::ZeroVector;
    TArray<int32> PulseIndices;
};
