#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TourCarBody.generated.h"

namespace TourVehicleRegistry { struct FVehicleEntry; }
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
// Lamborghini Huracan GT3 (Docs/GT3Vehicle/Vehicle.md): 2,650 mm wheelbase,
// 42/58 weight split, 34 cm normalized rolling radius, 79.92 cm half track.
inline constexpr FTourWheelLayout GT3Layout{153.7,111.3,79.92,34.0};

/** Cosmetic race body. The owning pawn supplies wheel pose and all physical motion. */
UCLASS()
class UNREALTOUR_API ATourCarBody : public AActor
{
	GENERATED_BODY()

public:
	ATourCarBody();
	const FTourWheelLayout& Layout() const { return IsGT3() ? GT3Layout : (bKestrel ? KestrelLayout : SU7Layout); }
	bool IsGT3() const;
	const TourVehicleRegistry::FVehicleEntry& Vehicle() const;
	// Optional pre-BeginPlay override (e.g. from Main Menu selection/showroom).
	void SetRequestedVehicle(const TourVehicleRegistry::FVehicleEntry* Entry) { RequestedEntry = Entry; }
	// Extra height above the forward hood mount to see past the SU7 roof and lidar.
	double RearSightlineLift() const { return bKestrel ? 0. : (IsGT3() ? 15. : 95.); }

	// Pure wheel + caliper kinematic rotation helper (chassis-local):
	// Steer (Z) -> Camber (X, negative = wheel top leans inboard) -> Spin (Y).
	// Spinning last keeps the tire rotating around its cambered hub axle with zero wobble
	// while the caliper tilts with the upright so the rotor stays centered in the slot.
	static void ComputeWheelAndCaliperRotation(int32 Index, float SteerDegrees, float SpinDegrees,
		float CamberDegrees, FQuat& OutWheelRot, FQuat& OutCaliperRot);

	// Sentinel requesting the vehicle's configured static camber in SetWheelPose().
	static constexpr float UseStaticCamber = 1.e9f;

	// FL, FR, RL, RR. Positive steer turns right; positive spin rolls forward;
	// negative camber leans the wheel top inboard (UseStaticCamber uses vehicle static camber).
	void SetWheelPose(int32 Index, float SteerDegrees, float SpinDegrees, const FVector& LocalHub,
		float CamberDegrees = UseStaticCamber);
	void SetBrakeLights(bool bActive);
	// Smooth brake-light emissive intensity in [0, 1] (safe default 0).
	void SetBrakeIntensity(float Intensity);
	// Wheel angular speed in rad/s driving subtle radial motion sheen/roughness (safe default 0).
	void SetWheelSpinSpeed(float RadiansPerSecond);
	// Main-menu paint selection: recolours the shared Paint finish material.
	void SetPaintVariant(const FLinearColor& Color, float Metallic, float Roughness, float Coat, float CoatRoughness);
	// Pin Showroom preview vehicles to lossless LOD0 (730k tris); track cars use multi-LOD (LOD1+ shell).
	void SetShowroomHeroLOD(bool bHero) { bShowroomHeroLOD = bHero; }

	// Distance-based LOD, ray-tracing proxy, and translucent glazing detail tier for multi-car races.
	// Player car, Showroom hero car, and close side-by-side rivals (< ~20-23 m) stay HeroClose.
	enum class ERivalDetailTier : uint8
	{
		HeroClose = 0,
		DistantMid = 1,
		DistantFar = 2,
	};
	static ERivalDetailTier ComputeDetailTier(double CameraDistanceCm, ERivalDetailTier CurrentTier, bool bForceHero);
	ERivalDetailTier GetDetailTier() const { return DetailTier; }

protected:
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;

private:
	void ApplyDetailTier(ERivalDetailTier NewTier);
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
	UPROPERTY() TObjectPtr<UMaterialInterface> CloseGlassMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> DistantGlassMaterial;
	int32 GlassSlotIndex = INDEX_NONE;
	ERivalDetailTier DetailTier = ERivalDetailTier::HeroClose;
	bool bKestrel = false;
	const TourVehicleRegistry::FVehicleEntry* RequestedEntry = nullptr;
	const TourVehicleRegistry::FVehicleEntry* LoadedEntry = nullptr;
	bool bUsingStaticMeshes = false;
	bool bShowroomHeroLOD = false;
	bool bBraking = false;
	float BrakeIntensity = -1.f;
	float WheelSpinSpeedRad = -1.f;
};
