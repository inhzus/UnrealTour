#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "ProceduralMeshComponent.h"
#include "TourTrack.generated.h"

// UE 5.9 derives the Chaos cache key from the body and provider mesh ID.
// The stock procedural mesh leaves that ID empty across different courses.
UCLASS()
class UTourBarrierMesh : public UProceduralMeshComponent
{
    GENERATED_BODY()
public:
    virtual void GetMeshId(FString& OutMeshId) override;
};
class UBoxComponent;

// Coordinates are centimetres. Start on the -Y axis driving toward +X.
UCLASS()
class UNREALTOUR_API ATourTrack : public AActor
{
    GENERATED_BODY()

public:
    ATourTrack();
    bool TraceGround(FHitResult& Hit,const FVector& Start,double Length) const;
    // Uniform samples, beginning at the grid, without a duplicate endpoint.
    static void BuildCenterline(TArray<FVector>& OutPoints);
    // Returns whether the car is between the edge lines. Phase advances by
    // two pi per lap, starting at the finish stripe, even in the infield.
    static bool ProjectOnCircuit(const FVector& Position, double& Phase);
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
