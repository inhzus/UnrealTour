#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "ProceduralMeshComponent.h"
#include "TourGroundSurfaceGrid.h"
#include "TourStartGantryLights.h"
#include "TourTrackRegistry.h"
#include "TourTrackWetnessTypes.h"
#include "TourTrackLiveSignals.h"
#include "../TourCircuitSignals.h"
#include "TourTrack.generated.h"

namespace TourWetness
{
    class FTourTrackWetnessSim;
}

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
class UDirectionalLightComponent;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UPhysicalMaterial;
class UPrimitiveComponent;
class UStaticMeshComponent;
class UTexture2D;
struct FTourTiles;

// Coordinates are centimetres. Start on the -Y axis driving toward +X.
UCLASS()
class UNREALTOUR_API ATourTrack : public AActor
{
    GENERATED_BODY()

public:
    ATourTrack();
    virtual ~ATourTrack() override;
    void SetTrackId(TourTrackRegistry::ETourCircuitId InId);
    void SetDeferGeometryBuild(bool bInDefer) { bDeferGeometryBuild = bInDefer; }
    bool IsGeometryBuilt() const { return bGeometryBuilt; }
    void EnsureGeometryBuilt();
    TourTrackRegistry::ETourCircuitId GetTrackId() const { return TrackId; }
    const TourTrackRegistry::FTourTrackDescriptor& GetDescriptor() const;
    TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey() const;
    FTransform GetStartGridTransform(double NormalUpCm = 51.0) const;
    void BuildSilverstoneWorld(const TourCircuit::FTourCircuitSurvey& Survey);
    void BuildSpaWorld(const TourCircuit::FTourCircuitSurvey& Survey);
    void BuildSuzukaWorld(const TourCircuit::FTourCircuitSurvey& Survey);
    void BuildMonzaWorld(const TourCircuit::FTourCircuitSurvey& Survey);

    bool TraceGround(FHitResult& Hit,const FVector& Start,double Length) const;
    // Toggle off-screen track mesh & cloud-shadow rendering while in the Main Menu.
    void SetTrackRenderingVisible(bool bVisible);
    // Register slowly rotating Suzuka Hero Ferris Wheel rotor + upright pendulum gondolas (zero WPO shimmer).
    void RegisterSuzukaFerrisWheel(
        UStaticMeshComponent* InRotor,
        const FTransform& InHubWorldTransform,
        TArray<UStaticMeshComponent*>&& InGondolas);
    virtual void Tick(float DeltaSeconds) override;

    // Real-time FIA 5-pod overhead start gantry light control (zero allocations, dirty-checked).
    void SetStartLightsState(int32 LitRedPods, bool bGreenLit);
    void SetStartLightsState(const TourStartGantry::FStartGantryLightState& NewState);
    void SyncStartLights(const TourStart::FTourStartSequenceState& StartSeq,
                         bool bInMenuShowcase = false,
                         bool bAllowInstantGreenPulse = true);
    void ResetStartLights();
    // Live circuit signals broadcast sink (Wave 0 contract -> Wave 1A Track dynamic panels & windsocks).
    void SyncLiveCircuitSignals(const TourCircuitSignals::FLiveCircuitSignalSnapshot& Snapshot);
    const TourCircuitSignals::FLiveCircuitSignalSnapshot& GetLastLiveCircuitSignals() const { return CachedLiveCircuitSignals; }
    int32 GetLiveCircuitSignalSyncCount() const { return LiveCircuitSignalSyncCount; }
    void RegisterLiveMarshalPanels(
        UInstancedStaticMeshComponent* InPanelsISM,
        TArray<TourTrackLiveSignals::FMarshalPanelMetadata>&& InPanelMeta);
    void RegisterLiveWindsocks(
        UInstancedStaticMeshComponent* InMastsISM,
        UInstancedStaticMeshComponent* InConesISM,
        TArray<TourTrackLiveSignals::FWindsockMount>&& InMounts);
    void RegisterLivePitExitLights(UInstancedStaticMeshComponent* InPitExitLightsISM);
    void RegisterLiveTimingTowers(UInstancedStaticMeshComponent* InTimingTowersISM);
    bool SyncVenueDuskLighting(
        ETourResolvedTimeOfDay TimeOfDay,
        ETourResolvedWeatherState WeatherState = ETourResolvedWeatherState::Clear);
    UInstancedStaticMeshComponent* GetLiveMarshalPanelsISM() const { return LiveMarshalPanelsISM; }
    UInstancedStaticMeshComponent* GetLiveWindsockMastsISM() const { return LiveWindsockMastsISM; }
    UInstancedStaticMeshComponent* GetLiveWindsockConesISM() const { return LiveWindsockConesISM; }
    UInstancedStaticMeshComponent* GetLivePitExitLightsISM() const { return LivePitExitLightsISM; }
    UInstancedStaticMeshComponent* GetLiveTimingTowersISM() const { return LiveTimingTowersISM; }
    const TourTrackLiveSignals::FRuntimeState& GetLiveSignalRuntime() const { return LiveSignalRuntime; }
    TourTrackLiveSignals::FRuntimeState& GetMutableLiveSignalRuntime() { return LiveSignalRuntime; }
    TourStartGantry::FStartGantryLightState GetStartLightsState() const { return CachedStartLightState; }
    int32 GetStartLightUpdateCount() const { return StartLightUpdateCount; }
    UProceduralMeshComponent* GetStartGantryLights() const { return StartGantryLights; }
    const TArray<TObjectPtr<UMaterialInstanceDynamic>>& GetStartLightRedMIDs() const { return StartLightRedMIDs; }
    UMaterialInstanceDynamic* GetStartLightGreenMID() const { return StartLightGreenMID; }
    UMaterialInstanceDynamic* GetStartLightHousingMID() const { return StartLightHousingMID; }
    // Uniform samples, beginning at the grid, without a duplicate endpoint.
    static void BuildCenterline(TArray<FVector>& OutPoints);
    static void BuildCenterline(TArray<FVector>& OutPoints, TourTrackRegistry::ETourCircuitId Id);
    // Returns whether the car is between the edge lines. Phase advances by
    // two pi per lap, starting at the finish stripe, even in the infield.
    static bool ProjectOnCircuit(const FVector& Position, double& Phase);
    static bool ProjectOnCircuit(const FVector& Position, double& Phase, TourTrackRegistry::ETourCircuitId Id);
    static constexpr double Radius = 10000.0;
    static constexpr double HalfWidth = 750.0;

    UProceduralMeshComponent* GetGuardrails() const { return Guardrails; }
    UProceduralMeshComponent* GetTyreBarriers() const { return TyreBarriers; }
    UProceduralMeshComponent* GetTyreStackCollision() const { return TyreStackCollision; }
    UProceduralMeshComponent* GetTrackStructures() const { return TrackStructures; }
    UProceduralMeshComponent* GetVenueStructures() const { return VenueStructures; }
    UStaticMeshComponent* GetVenueGlass() const { return VenueGlass; }
    UTexture2D* GetGroundMaskTexture() const { return GroundMaskTexture; }
    FLinearColor GetGroundMaskBounds() const { return GroundMaskBounds; }
    TSharedPtr<const TourCircuit::FGroundSurfaceGrid> GetGroundSurfaceGrid() const { return GroundSurfaceGrid; }
    TourWetness::FTourTrackWetnessSim* GetWetnessSim() const { return WetnessSim.Get(); }
    TSharedPtr<const TourWetness::FTourWetnessSnapshot> GetWetnessSnapshot() const;
    TSharedPtr<const TourWetness::FTrackDrainageStaticField> GetStaticDrainageField() const;
    UTexture2D* GetWetnessFieldTexture() const { return WetnessFieldTexture; }
    void StepWetnessSim(float DeltaSeconds, const TourWetness::FWeatherEnvState& Env,
        TArrayView<const TourWetness::FWheelTrackPass> WheelPasses = {});
    void ResetWetnessSim();
    TSharedPtr<const FTourTiles> GetCachedTiles() const { return CachedTiles; }
    void SetCachedTiles(TSharedPtr<const FTourTiles> InTiles) { CachedTiles = MoveTemp(InTiles); }
    const TArray<TObjectPtr<UPrimitiveComponent>>& GetKnockableProps() const { return KnockableProps; }
    UPhysicalMaterial* GetTyreBarrierPhysMat() const { return TyreBarrierPhysMat; }
    UPhysicalMaterial* GetArmcoPhysMat() const { return ArmcoPhysMat; }
    UPhysicalMaterial* GetConcreteWallPhysMat() const { return ConcreteWallPhysMat; }

protected:
    virtual void PostInitializeComponents() override;

private:
    TourTrackRegistry::ETourCircuitId TrackId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
    bool bTrackIdExplicit = false;
    bool bDeferGeometryBuild = false;
    bool bGeometryBuilt = false;
    bool bFlatFallbackGroundEnabled = true;

    UPROPERTY()
    TObjectPtr<UBoxComponent> Ground;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> LandscapeMesh;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> VenueStructures;

    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> VenueGlass;

    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> SkyCirrusDome;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> Guardrails;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> TyreBarriers;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> TyreStackCollision;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> TrackStructures;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> StartGantryLights;

    UPROPERTY()
    TObjectPtr<UMaterialInstanceDynamic> StartLightHousingMID;

    UPROPERTY()
    TArray<TObjectPtr<UMaterialInstanceDynamic>> StartLightRedMIDs;

    UPROPERTY()
    TObjectPtr<UMaterialInstanceDynamic> StartLightGreenMID;

    TourStartGantry::FStartGantryLightState CachedStartLightState;
    bool bStartLightStateApplied = false;
    int32 StartLightUpdateCount = 0;

    TourCircuitSignals::FLiveCircuitSignalSnapshot CachedLiveCircuitSignals;
    int32 LiveCircuitSignalSyncCount = 0;

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> LiveMarshalPanelsISM;

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> LiveWindsockMastsISM;

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> LiveWindsockConesISM;

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> LivePitExitLightsISM;

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> LiveTimingTowersISM;

    TourTrackLiveSignals::FRuntimeState LiveSignalRuntime;

    void BuildStartGantryLights(const FTransform& GantryWorldTransform);

    UPROPERTY()
    TObjectPtr<UPhysicalMaterial> TyreBarrierPhysMat;

    UPROPERTY()
    TObjectPtr<UPhysicalMaterial> ArmcoPhysMat;

    UPROPERTY()
    TObjectPtr<UPhysicalMaterial> ConcreteWallPhysMat;

    UPROPERTY()
    TObjectPtr<UPhysicalMaterial> KnockablePropPhysMat;

    UPROPERTY()
    TArray<TObjectPtr<UPrimitiveComponent>> KnockableProps;

    UPROPERTY()
    TObjectPtr<UDirectionalLightComponent> SunLight;

    UPROPERTY()
    TObjectPtr<UTexture2D> GroundMaskTexture;

    UPROPERTY()
    TObjectPtr<UTexture2D> WetnessFieldTexture;

    FLinearColor GroundMaskBounds = FLinearColor(0.f, 0.f, 0.f, 0.f);
    TSharedPtr<const TourCircuit::FGroundSurfaceGrid> GroundSurfaceGrid;
    TSharedPtr<TourWetness::FTourTrackWetnessSim> WetnessSim;
    TSharedPtr<const FTourTiles> CachedTiles;

    bool bTrackRenderingVisible = true;
    bool bGuardrailsUsingNanite = false;
    bool bTyreBarriersUsingNanite = false;

    // Suzuka Hero Ferris Wheel slow rigid-body rotation (~0.06 rad/s, 105 s/rev; zero WPO shimmer).
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> SuzukaFerrisRotor;

    UPROPERTY()
    TArray<TObjectPtr<UStaticMeshComponent>> SuzukaFerrisGondolas;

    FTransform SuzukaFerrisHubTransform = FTransform::Identity;
    double SuzukaFerrisAngleRad = 0.0;
};
