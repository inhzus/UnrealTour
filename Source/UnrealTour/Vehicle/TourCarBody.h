#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TourCarBody.generated.h"

class UProceduralMeshComponent;
class UStaticMeshComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;

// Chassis-local dimensions in cm. Shared by contact rays, steering, visual hubs and AO.
struct FTourWheelLayout
{
    double Front, Rear, HalfTrack, Radius;
    double Base() const { return Front+Rear; }
    FVector Axle(int32 I) const { return FVector(I<2 ? Front : -Rear, I%2 ? HalfTrack : -HalfTrack, 0); }
    FVector Hub(int32 I) const { return Axle(I)+FVector(0,0,Radius-50.); }
};
inline constexpr FTourWheelLayout SU7Layout{155.,145.,85.,36.};
inline constexpr FTourWheelLayout KestrelLayout{140.,130.,82.,34.};

/** Cosmetic race body. The owning pawn supplies wheel pose and all physical motion. */
UCLASS()
class UNREALTOUR_API ATourCarBody : public AActor
{
	GENERATED_BODY()

public:
	ATourCarBody();
	const FTourWheelLayout& Layout() const { return bKestrel ? KestrelLayout : SU7Layout; }
	// Extra height above the forward hood mount to see past the SU7 roof and lidar.
	double RearSightlineLift() const { return bKestrel ? 0. : 95.; }

	// FL, FR, RL, RR. Positive steer turns right; positive spin rolls forward.
	void SetWheelPose(int32 Index, float SteerDegrees, float SpinDegrees, const FVector& LocalHub);
	void SetBrakeLights(bool bActive);
	// Smooth brake-light emissive intensity in [0, 1] (safe default 0).
	void SetBrakeIntensity(float Intensity);
	// Wheel angular speed in rad/s driving subtle radial motion sheen/roughness (safe default 0).
	void SetWheelSpinSpeed(float RadiansPerSecond);
	// Main-menu paint selection: recolours the shared Paint finish material.
	void SetPaintVariant(const FLinearColor& Color, float Metallic, float Roughness);

protected:
	virtual void BeginPlay() override;

private:
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Shell;
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Wheels[4];
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Calipers[4];
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticShell;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticWheels[4];
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticCalipers[4];
	UPROPERTY() TObjectPtr<UMaterialInterface> WindowMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailLights;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailBrakeLights;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailLensMaterial;
	UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> WheelSpinMaterials;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> PaintMaterial;
	bool bKestrel = false;
	bool bUsingStaticMeshes = false;
	bool bBraking = false;
	float BrakeIntensity = -1.f;
	float WheelSpinSpeedRad = -1.f;
};
