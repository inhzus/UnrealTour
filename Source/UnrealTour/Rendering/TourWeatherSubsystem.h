#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Subsystems/WorldSubsystem.h"
#include "../TourAtmosphereTypes.h"
#include "../Track/TourTrackRegistry.h"
#include "../Track/TourTrackWetnessTypes.h"
#include "TourLookDev.h"
#include "TourWeatherSubsystem.generated.h"

class ATourCarBody;
class ATourDriver;
class ATourTrack;
class UCameraComponent;
class UMaterialInstanceDynamic;
class UMaterialParameterCollection;
class UProceduralMeshComponent;

namespace TourWeather
{
	namespace Constants
	{
		// Item 446 Option A: 1-DC 3-Shell GPU Toroidal Rain Curtain geometry & shader parameters:
		inline constexpr int32 NearBoxRainStreaks     = 2000;    // Near toroidal shell quads (11 m cube)
		inline constexpr int32 MidBoxRainStreaks      = 1800;    // Mid toroidal shell quads (24 m cube)
		inline constexpr int32 FarBoxRainStreaks      = 1000;    // Far toroidal shell quads (48 m storm curtain)
		inline constexpr int32 TotalRainStreaks       = NearBoxRainStreaks + MidBoxRainStreaks + FarBoxRainStreaks; // 4,800 quads = 1 DC
		inline constexpr float NearBoxSizeCm          = 1100.0f; // cm (11 m)
		inline constexpr float MidBoxSizeCm           = 2400.0f; // cm (24 m)
		inline constexpr float FarBoxSizeCm           = 4800.0f; // cm (48 m)
		inline constexpr float RainFallSpeedCmS       = 1180.0f; // cm/s (~11.8 m/s heavy-raindrop terminal velocity)

		// Throttled static SkyLight recapture gate during dynamic weather (NEVER RealTimeCapture):
		inline constexpr float SkyRecaptureMinCloudDelta = 0.12f; // |delta CloudCoverage| threshold
		inline constexpr float SkyRecaptureMinIntervalS  = 5.0f;  // s, minimum interval between recaptures

		// FIA rain-light activation & headlight boost thresholds:
		inline constexpr float RainLightWetnessThresh = 0.25f;
		inline constexpr float RainLightRainThresh    = 0.15f;
		inline constexpr float LightRainHeadlightBoost = 1.85f;
		inline constexpr float HeavyRainHeadlightBoost = 2.60f;
		inline constexpr float OvercastHeadlightBoost  = 1.35f;

		// Camera Rain Lens PP limits (BlendWeight == 0 when dry / Showroom / CircuitShowcase / Stability):
		inline constexpr float HoodLensWeight         = 0.72f;
		inline constexpr float HoodClearRadius        = 0.55f; // Center 55% of Hood FPV kept crystal clear
		inline constexpr float ChaseLensWeight        = 0.34f;
		inline constexpr float ChaseClearRadius       = 0.65f;
		inline constexpr float TvNearLowLensWeight    = 0.45f;
		inline constexpr float TvNearLowMaxDistCm     = 1200.0f; // 12 m max range for LowKerb / RearReceding

		// Weak-pointer vehicle lineup cache & swept tire-pass bounds (zero per-frame TActorIterator / heap alloc):
		inline constexpr int32 MaxCachedVehicles             = 8;     // cars, max active grid lineup cached inline
		inline constexpr int32 WheelsPerVehicle              = 4;     // wheels, per-car contact patches tracked
		inline constexpr int32 MaxSweptWheelPasses           = MaxCachedVehicles * WheelsPerVehicle; // 32 inline passes
		inline constexpr int32 AttachedActorsScratchReserve  = 4;     // actors, reusable scratch capacity for refresh
		inline constexpr float DefaultHorizontalFovDeg       = 75.0f; // deg, nominal horizontal camera FOV baseline
		inline constexpr float InitialSkyRecaptureElapsedS   = 10.0f; // s, ensures first dynamic cloud delta can recapture
		inline constexpr float DefaultClearCloudCoverage     = 0.15f; // [0..1], baseline Clear sky cloud fraction

		// Asset paths (MPC & PP created in Wave 0; zero-seam toroidal rain material built in Wave 2A CreateSurfaces.py):
		inline constexpr const TCHAR* WeatherMpcPath       = TEXT("/Game/Rendering/MPC_TourWeather.MPC_TourWeather");
		inline constexpr const TCHAR* RainStreaksMatPath   = TEXT("/Game/Surface/M_TourRainStreaks.M_TourRainStreaks");
		inline constexpr const TCHAR* RainVolumeFallback   = TEXT("/Game/Rendering/M_TourRainVolume.M_TourRainVolume");
		inline constexpr const TCHAR* RainLensMatPath      = TEXT("/Game/Rendering/M_PP_RainLens.M_PP_RainLens");
	}

	// Read-only runtime visual weather state driven by UTourWeatherSubsystem and consumed by
	// MPC_TourWeather, ATourTireEffectsManager, ATourCarBody, and unit tests.
	struct FTourWeatherVisualState
	{
		ETourWeather Preset = ETourWeather::Clear;
		ETourResolvedWeatherState CurrentState = ETourResolvedWeatherState::Clear;
		ETourResolvedWeatherState ForecastState = ETourResolvedWeatherState::Clear;
		ETourWeatherTrend Trend = ETourWeatherTrend::Steady;

		float RainIntensity       = 0.0f;  // [0..1]
		float RainRateMmPerHr     = 0.0f;  // mm/h WMO rainfall rate
		float CloudCoverage       = 0.15f; // [0..1]
		float GlobalWetness       = 0.0f;  // [0..1]
		float GlobalPuddleLevel   = 0.0f;  // [0..1]
		float WeatherTimeS        = 0.0f;  // s, deterministic clock frozen while paused
		float RainLightActive     = 0.0f;  // 0 or 1
		float HeadlightBoost      = 1.0f;  // [1.0..2.6]
		float CameraFovScale      = 1.0f;  // saturate(FOV / 75.0)
		float ShowroomMask        = 1.0f;  // 0 = indoor Showroom isolation, 1 = outdoor track/showcase
		FVector3f WindVelocityMps = FVector3f(1.5f, -0.8f, 0.0f);
		FVector3f CamWorldVelMps  = FVector3f::ZeroVector;
		FLinearColor SunAndSkyTint = FLinearColor(0.42f, 0.50f, 0.62f, 1.0f);
		float WetSprayBrightScale = 1.0f;

		float LensPPWeight        = 0.0f;
		float LensClearRadius     = Constants::HoodClearRadius;
		float DraftSprayExposure  = 0.0f;

		float AmbientTempC        = 25.0f;
		float TrackTempC          = 35.0f;

		bool bDynamicActive       = false;
		bool bShowroomIsolated    = false;
		bool bCircuitShowcase     = false;
		bool bTopDownShowcase     = false;
	};

	struct FDynamicPhaseEval
	{
		ETourResolvedWeatherState FromState     = ETourResolvedWeatherState::Clear;
		ETourResolvedWeatherState ToState       = ETourResolvedWeatherState::Clear;
		float BlendAlpha                        = 0.0f;
		ETourResolvedWeatherState CurrentState  = ETourResolvedWeatherState::Clear;
		ETourResolvedWeatherState ForecastState = ETourResolvedWeatherState::Clear;
		ETourWeatherTrend Trend                 = ETourWeatherTrend::Steady;
		float RainIntensity                     = 0.0f;
		float RainRateMmPerHr                   = 0.0f;
		float CloudCoverage                     = 0.15f;
		float TargetWetness                     = 0.0f;
		float TargetPuddleLevel                 = 0.0f;
	};

	// Pure deterministic timeline evaluator for static & dynamic weather presets.
	UNREALTOUR_API FDynamicPhaseEval EvaluateWeatherTimeline(
		ETourWeather Preset,
		float SimTimeS,
		uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed,
		ETourWeatherRate Rate = ETourWeatherRate::Auto,
		int32 SessionLapCount = 3);

	// Pure throttled static SkyLight recapture gate (|dCloud| >= 0.12 && dt >= 5.0 s).
	UNREALTOUR_API bool ShouldRecaptureSkyThrottled(
		float CurrentCloudCoverage,
		float LastCapturedCloudCoverage,
		float ElapsedSinceRecaptureS);

	// Pure telephoto FOV attenuation scale for 1-DC GPU toroidal rain.
	UNREALTOUR_API float ComputeCameraFovScale(float HorizontalFovDeg);

	// Pure camera rain lens post-process gating (strictly 0 when dry / Showroom / Showcase / RenderStability).
	UNREALTOUR_API void ComputeRainLensBlend(
		float RainIntensity,
		float DraftSprayExposure,
		bool bInShowroom,
		bool bInCircuitShowcase,
		bool bRenderStabilityMode,
		bool bIsHoodView,
		bool bIsTvBroadcast,
		bool bTvNearLowRig,
		float& OutBlendWeight,
		float& OutLensWeight,
		float& OutClearRadius);

	// Pure live sky/sun irradiance tint derived from the active atmosphere recipe for wet spray & rain streaks.
	UNREALTOUR_API FLinearColor ComputeSunAndSkyTint(
		const TourLookDev::FTourAtmosphereRecipe& Recipe,
		float RainIntensity);

	// Pure headlight boost & FIA rain-light activation resolver.
	UNREALTOUR_API void ComputeVehicleLightingFlags(
		ETourResolvedWeatherState WeatherState,
		float RainIntensity,
		float GlobalWetness,
		bool bInShowroom,
		float& OutRainLightActive,
		float& OutHeadlightBoost);
}

/**
 * Transient 1-Draw-Call GPU Toroidal Rain Volume Actor.
 * Pre-builds 2,400 camera-wrapped velocity-stretched rain streaks in 2 nested toroidal shells
 * (zero per-frame CPU vertex updates, zero TV hard-cut gap, MSM_UNLIT, velocity disabled,
 * bVisibleInRayTracing = false).
 */
UCLASS(NotBlueprintable, Transient)
class UNREALTOUR_API ATourRainVolumeActor : public AActor
{
	GENERATED_BODY()

public:
	ATourRainVolumeActor();

	void InitializeRainMesh();
	void SetRainVisible(bool bVisible);

	UProceduralMeshComponent* GetRainMeshComponent() const { return RainMesh.Get(); }
	UMaterialInstanceDynamic* GetRainMID() const { return RainMID.Get(); }
	int32 GetStreakQuadCount() const { return StreakQuadCount; }
	int32 GetDrawCallCount() const { return (bMeshVisible && bInitialized) ? 1 : 0; }
	bool IsRainVisible() const { return bMeshVisible; }

private:
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> RainMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> RainMID;

	int32 StreakQuadCount = 0;
	bool bInitialized = false;
	bool bMeshVisible = false;
};

/**
 * Self-contained world subsystem orchestrating Wave 2A Dynamic Rain & Wet-Track visuals:
 *  - Continuous atmosphere recipe lerping + throttled static SkyLight recapture (never RealTimeCapture)
 *  - Strict Menu Showroom isolation (ShowroomMask=0, RainIntensity=0, M_PP_RainLens=0)
 *  - Live 11-parameter MPC_TourWeather synchronization
 *  - 1-DC GPU Toroidal Rain volume with telephoto CameraFovScale attenuation
 *  - 4-circuit TrackWetnessField material binding (including Silverstone M_Circuit) & 20 Hz PDE stepping
 *  - Context-aware M_PP_RainLens post-process blending
 *  - Live per-car GT3 FIA 4 Hz rain light phase stagger & focus-car-only non-shadow SpotLights
 */
UCLASS()
class UNREALTOUR_API UTourWeatherSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override;
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual bool IsTickableInEditor() const override { return false; }
	virtual TStatId GetStatId() const override;

	// Called by TourModeCamera.cpp to provide live camera FOV, view mode & cut notifications.
	void NotifyCameraFrame(
		const FVector& CamPosCm,
		float HorizontalFovDeg,
		bool bCameraCutThisFrame,
		bool bInShowroom,
		bool bInCircuitShowcase,
		bool bTopDownShowcase,
		bool bIsHoodView,
		bool bIsTvBroadcast,
		bool bTvNearLowRig);

	const TourWeather::FTourWeatherVisualState& GetVisualState() const { return VisualState; }
	ATourRainVolumeActor* GetRainVolumeActor() const { return RainVolume.Get(); }
	UMaterialInstanceDynamic* GetRainLensMID() const { return RainLensMID.Get(); }
	int32 GetSkyRecaptureCount() const { return SkyRecaptureCount; }
	int32 GetVehicleCacheRefreshCount() const { return VehicleCacheRefreshCount; }

	// Explicit state push for unit tests & direct inspection.
	void PushMpcParameters(UWorld* World, const TourWeather::FTourWeatherVisualState& State);
	void EnsureTrackWetnessMaterialsBound(ATourTrack* Track);

private:
	struct FCachedVehicleEntry
	{
		TWeakObjectPtr<ATourDriver> Driver;
		TWeakObjectPtr<ATourCarBody> CarBody;
	};

	ATourRainVolumeActor* EnsureRainVolume();
	void EnsureRainLensOnCamera(UCameraComponent* Camera, float BlendWeight, float LensWeight, float ClearRadius, float DraftSpray);
	ATourCarBody* FindAttachedCarBody(ATourDriver* Driver);
	void RefreshVehicleCacheIfNeeded(
		UWorld* World,
		ATourDriver*& OutPrimaryDriver,
		TArray<ATourDriver*, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>>& OutDrivers);
	void StepTrackWetnessFromCars(
		ATourTrack* Track,
		ATourDriver* PrimaryDriver,
		const TArray<ATourDriver*, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>>& Drivers,
		float DeltaTime);
	void UpdateCarWeatherLighting(const ATourDriver* FocusCar);

	UPROPERTY(Transient) TObjectPtr<UMaterialParameterCollection> WeatherMpc;
	UPROPERTY(Transient) TObjectPtr<ATourRainVolumeActor> RainVolume;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> RainLensMID;
	TWeakObjectPtr<UCameraComponent> BoundLensCamera;
	TWeakObjectPtr<ATourTrack> BoundWetnessTrack;
	TWeakObjectPtr<UTexture2D> BoundWetnessTex;

	// Weak-pointer vehicle & track cache refreshed only when lineup handles change (eliminates per-frame
	// TActorIterator world scans and GetAttachedActors heap allocations).
	TWeakObjectPtr<ATourDriver> CachedPrimaryDriver;
	TWeakObjectPtr<ATourTrack> CachedTrack;
	TWeakObjectPtr<UCameraComponent> CachedDriverCamera;
	TArray<FCachedVehicleEntry, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>> CachedVehicles;
	TArray<AActor*> AttachedActorsScratch;
	int32 VehicleCacheRefreshCount = 0;

	TourWeather::FTourWeatherVisualState VisualState;

	// Camera state fed by TourModeCamera.cpp (with safe fallback from PlayerCameraManager).
	FVector PrevCamPosCm = FVector::ZeroVector;
	bool bHasPrevCamPos = false;
	float LastCamFovDeg = TourWeather::Constants::DefaultHorizontalFovDeg;
	bool bCamCameraCut = false;
	bool bCamInShowroom = false;
	bool bCamInCircuitShowcase = false;
	bool bCamTopDownShowcase = false;
	bool bCamIsHoodView = false;
	bool bCamIsTvBroadcast = false;
	bool bCamTvNearLowRig = false;
	bool bHasCameraNotify = false;

	// Dynamic weather & throttled SkyLight recapture tracking.
	ETourWeather LastAppliedPreset = ETourWeather::Clear;
	TourTrackRegistry::ETourCircuitId LastAppliedCircuit = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
	bool bPresetInitialized = false;
	float LastCapturedCloudCoverage = TourWeather::Constants::DefaultClearCloudCoverage;
	float ElapsedSinceSkyRecaptureS = TourWeather::Constants::InitialSkyRecaptureElapsedS;
	int32 SkyRecaptureCount = 0;
	uint64 LastSteppedWetnessGen = 0;
	bool bRenderStabilityActive = false;
	bool bRenderStabilityChecked = false;

	// Persistent per-car previous wheel positions for swept-segment tire dry-line passes (0 heap alloc).
	struct FCarPrevWheelState
	{
		bool bValid = false;
		uint32 CarUniqueId = 0;
		double PrevStationM[TourWeather::Constants::WheelsPerVehicle] = {};
		double PrevLateralM[TourWeather::Constants::WheelsPerVehicle] = {};
	};
	FCarPrevWheelState PrevWheelStates[TourWeather::Constants::MaxCachedVehicles];

#if WITH_DEV_AUTOMATION_TESTS
	bool bVisualProofChecked = false;
	bool bVisualProofActive = false;
	bool bVisualProofPair = false;
	double VisualProofStationM = -1.0;
	FString VisualProofOutDir;
	FString VisualProofScenario;
	int32 VisualProofFrames = 0;
	bool bVisualProofShotTaken = false;
	bool bVisualProofSecondShotTaken = false;
	double VisualProofFpsStartS = 0.0;
	int32 VisualProofFpsFrames = 0;
	void TickVisualProofCapture(UWorld* World, ATourDriver* PrimaryDriver, ATourTrack* Track,
		const TArray<ATourDriver*, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>>& Drivers);
#endif
};
