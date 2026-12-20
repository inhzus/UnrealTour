#pragma once

#include "Engine/DataAsset.h"
#include "CircuitModel.generated.h"

// Local Blender control building, with split vertices at sharp and material seams.
UCLASS()
class UCircuitModel : public UDataAsset
{
    GENERATED_BODY()

public:
    UPROPERTY()
    TArray<FVector3f> Positions;

    UPROPERTY()
    TArray<FColor> Colors;

    UPROPERTY()
    int32 GlassStart = 0;
};
