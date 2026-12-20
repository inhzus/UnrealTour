#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TourCarBody.generated.h"

class UProceduralMeshComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;

/** Cosmetic race body. The owning pawn supplies wheel pose and all physical motion. */
UCLASS()
class UNREALTOUR_API ATourCarBody : public AActor
{
	GENERATED_BODY()

public:
	ATourCarBody();

	// FL, FR, RL, RR. Positive steer turns right; positive spin rolls forward.
	void SetWheelPose(int32 Index, float SteerDegrees, float SpinDegrees, float VerticalOffsetCm);
	void SetBrakeLights(bool bActive);

protected:
	virtual void BeginPlay() override;

private:
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Shell;
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Wheels[4];
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Calipers[4];
	UPROPERTY() TObjectPtr<UMaterialInterface> WindowMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailLights;
	bool bBraking = false;
};
