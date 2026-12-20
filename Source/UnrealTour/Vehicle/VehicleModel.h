#pragma once
#include "CoreMinimal.h"
#include "VehicleModel.generated.h"

USTRUCT()
struct FVehicleMeshSection
{
	GENERATED_BODY()

	// 0 = Shell, 1..4 = Wheel FL/FR/RL/RR, 5..8 = Brake FL/FR/RL/RR.
	UPROPERTY() int32 Group = 0;
	UPROPERTY() int32 Finish = 0;
	UPROPERTY() TArray<FVector3f> Positions;
	UPROPERTY() TArray<FVector3f> Normals;
	UPROPERTY() TArray<int32> Indices;
};

// Imported Blender vehicle geometry (body, glazing, optics, cabin, wing, wheels and brakes).
UCLASS()
class UNREALTOUR_API UVehicleModel : public UObject
{
	GENERATED_BODY()
public:
	UPROPERTY() TArray<FVehicleMeshSection> Sections;
};
