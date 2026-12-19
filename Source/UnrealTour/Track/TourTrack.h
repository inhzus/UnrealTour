#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "TourTrack.generated.h"

class UProceduralMeshComponent;
class UBoxComponent;

// Coordinates are centimetres. Start on the -Y axis driving toward +X.
UCLASS()
class UNREALTOUR_API ATourTrack : public AActor
{
    GENERATED_BODY()

public:
    ATourTrack();
    // Uniform samples, beginning at the grid, without a duplicate endpoint.
    static void BuildCenterline(TArray<FVector>& OutPoints);
    static constexpr double Radius = 10000.0;
    static constexpr double HalfWidth = 750.0;

protected:
    virtual void PostInitializeComponents() override;

private:
    UPROPERTY()
    TObjectPtr<UBoxComponent> Ground;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> LandscapeMesh;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> Guardrails;
};
