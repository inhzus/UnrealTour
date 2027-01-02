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
class UNiagaraComponent;
class UNiagaraSystem;
class UProceduralMeshComponent;
class UTourVfxQuadMeshComponent;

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
		inline constexpr float RainLightWetnessThresh     = 0.25f;
		inline constexpr float RainLightRainThresh        = 0.15f;
		inline constexpr float LightRainHeadlightBoost    = 1.85f;
		inline constexpr float HeavyRainHeadlightBoost    = 2.60f;
		inline constexpr float OvercastHeadlightBoost     = 1.35f;
		inline constexpr float DuskClearHeadlightBoost    = 1.50f; // Visuals 2.2B Wave 1: Dusk dry low-beam & glare cards
		inline constexpr float DuskCloudyHeadlightBoost   = 1.55f;
		inline constexpr float DuskOvercastHeadlightBoost = 1.65f;
		inline constexpr float DynamicPostProcessBlendDirtyEps = 0.015f; // |dBlendAlpha| threshold driving live PP lerp

		// Camera Rain Lens PP limits (BlendWeight == 0 when dry / Showroom / CircuitShowcase / Stability):
		inline constexpr float HoodLensWeight         = 0.72f;
		inline constexpr float HoodClearRadius        = 0.55f; // Center 55% of Hood FPV kept crystal clear
		inline constexpr float ChaseLensWeight        = 0.38f; // Route B: restrained clear-glass outer-bezel beads in Close-Chase
		inline constexpr float ChaseClearRadius       = 0.68f; // Keeps central driving frame & upper-mid sky clean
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
		inline constexpr const TCHAR* RainLensVoronoiLutPath = TEXT("/Game/Rendering/T_RainLens_VoronoiLUT.T_RainLens_VoronoiLUT");
		inline constexpr const TCHAR* StormSquallSheetsMatPath = TEXT("/Game/Rendering/M_TourRainSquallSheets.M_TourRainSquallSheets");

		// Item 484 Q3 Ultra & Q4 Wave 1 VFX asset paths (UE 5.9 native Niagara GPU rain + Lagarde 4-ch ripples):
		inline constexpr const TCHAR* RainNiagaraSystemPath  = TEXT("/Game/UnrealTour/VFX/NS_TourRainGPU.NS_TourRainGPU");
		inline constexpr const TCHAR* RainDropMatPath        = TEXT("/Game/UnrealTour/VFX/M_TourRainDropParticle.M_TourRainDropParticle");
		inline constexpr const TCHAR* RainBokehMatPath       = TEXT("/Game/UnrealTour/VFX/M_TourRainBokehParticle.M_TourRainBokehParticle");
		inline constexpr const TCHAR* RainMicroSplashMatPath = TEXT("/Game/UnrealTour/VFX/M_TourRainMicroSplash.M_TourRainMicroSplash");
		inline constexpr const TCHAR* RainRipple4ChTexPath   = TEXT("/Game/UnrealTour/VFX/T_RainRipple_4Ch.T_RainRipple_4Ch");

		// Item 484 Q3 Ultra: 20,000 active GPU particle budget @ HeavyRain Epic:
		//   NearBokeh (2667/s * 0.60 s = 1,600) + MidRain (16500/s * 0.80 s = 13,200)
		//   + FarCurtain (3600/s * 1.00 s = 3,600) + CollisionMicroSplashes (6667/s * 0.24 s = 1,600) = 20,000
		inline constexpr float UltraSpawnRateNearPerSec      = 2667.0f;  // particles/s (near 1..6 m bokeh discs)
		inline constexpr float UltraSpawnRateMidPerSec       = 16500.0f; // particles/s (mid multi-size + wake + SceneDepth)
		inline constexpr float UltraSpawnRateFarPerSec       = 3600.0f;  // particles/s (far storm veil)
		inline constexpr float UltraSpawnRateSplashPerSec    = 6667.0f;  // particles/s (>= 1,600 active collision micro-splashes)
		inline constexpr int32 UltraTargetActiveGpuParticles = 20000;    // total Ultra active GPU particle budget
		inline constexpr int32 MinCollisionMicroSplashes     = 1200;     // minimum GPU collision micro-splash count at Ultra
		inline constexpr float AeroWakeMaxRivalDistCm        = 2800.0f;  // cm (28 m), rival aero wake tracking radius
		inline constexpr float ShelterSearchRadiusCm         = 6500.0f;  // cm (65 m), overhead bridge shelter query radius

		// Item 485 Q4 Ultra: Dynamic tire-over-puddle V-wake diffusion wave shader bridge (4 moving cars, 0 cost when dry/Showroom):
		inline constexpr int32 MaxTireWakeCars               = 4;        // cars (focus + 3 closest moving rivals)
		inline constexpr float TireWakeMinSpeedMps           = 2.0f;     // m/s, stationary/crawling cars emit 0 wake
		inline constexpr float TireWakeFullSpeedMps          = 16.0f;    // m/s (~58 km/h), full V-wake wave strength
		inline constexpr float TireWakeMaxDistCm             = 4600.0f;  // cm (46 m), matches TrackMaterialCore wake fade end
		inline constexpr float TireWakeDefaultHalfTrackM     = 0.85f;    // m, nominal GT3/SU7 half track width
		inline constexpr float TireWakeDefaultAxleOffsetM    = 1.35f;    // m, nominal half wheelbase from CG to axle

		// Item 458 M4: Max concurrent unshadowed rear crimson wet-road reflection bounce lights (Focus + 3 closest rivals <= 40 m):
		inline constexpr int32 MaxRearCrimsonBounceRivals  = 3;
		inline constexpr double RearCrimsonBounceMaxDistCm = 4000.0; // 40 m

		// Item 458 M8: Subtle distant in-cloud sheet lightning cadence (25-45 s in HeavyRain) & delayed thunder:
		inline constexpr float LightningMinRainThreshold   = 0.72f;
		inline constexpr float LightningMinIntervalS       = 25.0f;
		inline constexpr float LightningMaxIntervalS       = 45.0f;
		inline constexpr float ThunderMinDelayS            = 2.2f;
		inline constexpr float ThunderMaxDelayS            = 4.8f;

		// Performance 1.2 Wave 2 (P1.2-B2): Named MID/Niagara dirty-check epsilons & batched rival halo bounds.
		inline constexpr float RainLensParamDirtyEps       = 0.002f; // dimensionless, RainLensMID dirty epsilon
		inline constexpr float HaloIntensityDirtyEps       = 0.005f; // dimensionless, RivalHaloBatchMID dirty epsilon
		inline constexpr float TireWakePosDirtyEpsCm       = 2.0f;   // cm, tire-wake XY position dirty threshold
		inline constexpr float TireWakeSpeedDirtyEpsMps    = 0.25f;  // m/s, tire-wake speed dirty threshold
		inline constexpr float TireWakeStrengthDirtyEps    = 0.005f; // dimensionless, tire-wake strength dirty threshold
		inline constexpr float TireWakeDirDirtyEps         = 0.004f; // dimensionless, tire-wake forward vector dirty threshold
		inline constexpr float NiagaraScalarDirtyEps       = 1.e-3f; // dimensionless, Niagara scalar param dirty epsilon
		inline constexpr float NiagaraColorDirtyEps        = 1.e-3f; // dimensionless, Niagara tint dirty epsilon
		inline constexpr float NiagaraShelterDirtyEpsCm    = 1.0f;   // cm, overhead bridge shelter AABB dirty threshold
		inline constexpr int32 QuadsPerRivalHalo           = 4;      // quads/car max (2 glare cards + 2 wet ground pools)
		inline constexpr int32 GlareQuadsPerRivalHalo      = 2;      // quads/car when dry (2 LED lens glare cards only)
		inline constexpr float RivalGroundPoolMinWetness   = 0.15f;  // [0..1], Item 553 Option 2A: zero dry ground trapezoids
		inline constexpr int32 MaxBatchedRivalHalos        = MaxCachedVehicles; // max rivals batched into 1 DC
		inline constexpr const TCHAR* HeadlightHaloMatPath = TEXT("/Game/Surface/M_HeadlightHalo.M_HeadlightHalo");

		// Performance 1.3 (P1.3-A1): Hysteresis thresholds for runtime r.AnisotropicMaterials gating.
		// All MP_ANISOTROPY usage is exclusively wet-road streaking BRDF in TrackMaterialCore.py;
		// disabling on dry tracks / Showroom eliminates idle RenderAnisotropyPass (0.245-0.287 ms) + lighting overhead.
		inline constexpr float AnisoEnableWetnessThresh    = 0.015f; // [0..1], enable above this wetness
		inline constexpr float AnisoDisableWetnessThresh   = 0.005f; // [0..1], disable at or below this wetness
	}

	struct FStormLightningEval
	{
		float FlashAlpha         = 0.0f; // [0..1] subtle non-blinding in-cloud double-flash envelope
		uint32 ThunderEventId    = 0u;   // Monotonic distant thunder event ID once acoustic delay elapses
		float ThunderIntensity   = 0.0f; // [0..1]
		float ThunderPan         = 0.0f; // [-1..+1]
		float NextIntervalS      = 35.0f;
	};

	// Pure CVar query for distant storm lightning & thunder (default ON = true).
	UNREALTOUR_API bool IsStormLightningCVarEnabled();

	// Performance 1.3 (P1.3-A1) + Perf 2.3 Wave 2.3A (Pillar 2.3-A3):
	// Pure hysteresis resolver for runtime r.AnisotropicMaterials gating
	// (enable when bVramTierAllowsAniso && !Showroom && GlobalWetness > 0.015; disable on <=8GB / Showroom / dry).
	UNREALTOUR_API bool ResolveAnisotropicMaterialsGate(
		float GlobalWetness,
		bool bInShowroom,
		bool bCurrentlyEnabled,
		bool bVramTierAllowsAniso = true);

	// Pure deterministic dynamic storm wind-gust vector evaluator (drives rain slant, squalls, ripples & spray).
	UNREALTOUR_API FVector3f EvaluateWindGust(
		float WeatherTimeS,
		float RainIntensity,
		uint32 WeatherSeed,
		float& OutGustAlpha);

	// Pure deterministic distant in-cloud sheet lightning & delayed distant thunder evaluator (25-45 s cadence in HeavyRain).
	UNREALTOUR_API FStormLightningEval EvaluateStormLightning(
		float WeatherTimeS,
		float RainIntensity,
		bool bEnabled,
		bool bInShowroom,
		uint32 WeatherSeed = TourAtmosphere::DefaultWeatherSeed);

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
		// Visuals 3.0 Wave 4: Shared MPC headlight forward-scattering cone (modular for both CPU & GPU Niagara spray).
		FLinearColor FocusHeadlightPosParam = FLinearColor(0.0f, 0.0f, -50000.0f, 0.0f); // XYZ = cm, W = scatter [0..1]
		FLinearColor FocusHeadlightDirParam = FLinearColor(1.0f, 0.0f, 0.0f, 5200.0f);   // XYZ = unit dir, W = range cm
		float WetSprayBrightScale = 1.0f;

		float LensPPWeight        = 0.0f;
		float LensClearRadius     = Constants::HoodClearRadius;
		float DraftSprayExposure  = 0.0f;

		float AmbientTempC        = 25.0f;
		float TrackTempC          = 35.0f;
		// Visuals 3.1A: Live interpolated OnTrackBloomIntensity cached from LiveRecipe during dynamic weather.
		float LiveOnTrackBloomIntensity = -1.0f;

		// Item 458 M8: Dynamic wind gust & subtle distant in-cloud lightning + thunder state:
		float WindGustAlpha       = 0.0f;  // [0..1]
		float LightningFlashAlpha = 0.0f;  // [0..1] subtle cloud-diffused flash
		uint32 ThunderEventId     = 0u;    // Monotonic distant thunder audio event ID
		float ThunderIntensity    = 0.0f;  // [0..1]
		float ThunderPan          = 0.0f;  // [-1..+1]

		bool bDynamicActive       = false;
		bool bShowroomIsolated    = false;
		bool bCircuitShowcase     = false;
		bool bTopDownShowcase     = false;
		bool bRainVolumetricFogActive = false;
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

	// Pure headlight boost & FIA rain-light activation resolver (ToD-aware for Dusk dry headlamps).
	UNREALTOUR_API void ComputeVehicleLightingFlags(
		ETourResolvedWeatherState WeatherState,
		float RainIntensity,
		float GlobalWetness,
		bool bInShowroom,
		float& OutRainLightActive,
		float& OutHeadlightBoost,
		ETourResolvedTimeOfDay TimeOfDay = ETourResolvedTimeOfDay::Noon);

	// Item 484 Q3 Ultra: Pure quality & weather-scaled Niagara GPU particle spawn-rate resolver
	// (strictly 0 when dry / Clear / Showroom / TopDown -> +0.00 ms; 20,000 active particles @ Epic HeavyRain).
	struct FRainNiagaraSpawnRates
	{
		float NearPerSec   = 0.0f;
		float MidPerSec    = 0.0f;
		float FarPerSec    = 0.0f;
		float SplashPerSec = 0.0f;
		float WakeStrength = 0.0f;
	};
	UNREALTOUR_API FRainNiagaraSpawnRates ComputeRainNiagaraSpawnRates(
		float RainIntensity,
		TourSettings::EQualityPreset Quality,
		bool bInShowroom,
		bool bInCircuitShowcase,
		bool bTopDownShowcase,
		bool bRenderStabilityMode);

	// Item 485 Q4 Ultra: Pure moving-car tire-over-puddle wake diffusion wave shader parameter packer
	// (strictly 0 active wakes when dry / Clear / Showroom -> +0.00 ms).
	struct FTireWakeCarSample
	{
		FVector2D PosCm = FVector2D::ZeroVector;
		FVector2D Fwd2D = FVector2D(1.0, 0.0);
		float SpeedMps = 0.0f;
		float HalfTrackM = Constants::TireWakeDefaultHalfTrackM;
		float AxleOffsetM = Constants::TireWakeDefaultAxleOffsetM;
		bool bIsFocus = false;
		// Route B: 4-knot world-space breadcrumb polyline history (P0=PosCm, P1..P3 ~6m spacing)
		FVector2D TrailKnot1Cm = FVector2D::ZeroVector;
		FVector2D TrailKnot2Cm = FVector2D::ZeroVector;
		FVector2D TrailKnot3Cm = FVector2D::ZeroVector;
		bool bHasTrail = false;
	};
	struct FTireWakeShaderParams
	{
		FLinearColor Pos[Constants::MaxTireWakeCars] = {
			FLinearColor(0.f, 0.f, 0.f, 0.f),
			FLinearColor(0.f, 0.f, 0.f, 0.f),
			FLinearColor(0.f, 0.f, 0.f, 0.f),
			FLinearColor(0.f, 0.f, 0.f, 0.f),
		};
		FLinearColor Dir[Constants::MaxTireWakeCars] = {
			FLinearColor(1.f, 0.f, Constants::TireWakeDefaultHalfTrackM, Constants::TireWakeDefaultAxleOffsetM),
			FLinearColor(1.f, 0.f, Constants::TireWakeDefaultHalfTrackM, Constants::TireWakeDefaultAxleOffsetM),
			FLinearColor(1.f, 0.f, Constants::TireWakeDefaultHalfTrackM, Constants::TireWakeDefaultAxleOffsetM),
			FLinearColor(1.f, 0.f, Constants::TireWakeDefaultHalfTrackM, Constants::TireWakeDefaultAxleOffsetM),
		};
		// Route B: 4-knot world-space driven polyline trail for slots 0 & 1 (Focus + nearest rival)
		// TrailA = (P1.x, P1.y, P2.x, P2.y) cm; TrailB = (P3.x, P3.y, HalfTrackM, TrailActiveFlag)
		static constexpr int32 MaxPolylineCars = 2;
		FLinearColor TrailA[MaxPolylineCars] = {
			FLinearColor(0.f, 0.f, 0.f, 0.f),
			FLinearColor(0.f, 0.f, 0.f, 0.f),
		};
		FLinearColor TrailB[MaxPolylineCars] = {
			FLinearColor(0.f, 0.f, Constants::TireWakeDefaultHalfTrackM, 0.f),
			FLinearColor(0.f, 0.f, Constants::TireWakeDefaultHalfTrackM, 0.f),
		};
		int32 ActiveCount = 0;
	};
	UNREALTOUR_API FTireWakeShaderParams BuildTireWakeShaderParams(
		TArrayView<const FTireWakeCarSample> Cars,
		const FVector2D& CamPosCm,
		float GlobalWetness,
		bool bInShowroom);

	// Per-frame Niagara GPU rain parameters pushed from UTourWeatherSubsystem to ATourRainVolumeActor.
	struct FRainNiagaraFrameParams
	{
		FVector CamPosCm = FVector::ZeroVector;
		FRotator CamRot = FRotator::ZeroRotator;
		FVector3f CamVelCmS = FVector3f::ZeroVector;
		float CameraFovScale = 1.0f;
		float RainIntensity = 0.0f;
		FVector3f WindVelCmS = FVector3f::ZeroVector;
		FLinearColor SunAndSkyTint = FLinearColor(0.45f, 0.52f, 0.62f, 1.0f);
		float GroundZCm = 0.0f;
		FVector HeadlightPosCm = FVector(0.0, 0.0, -50000.0);
		FVector HeadlightDir = FVector::ForwardVector;
		float HeadlightBoost = 1.0f;
		FVector FocusCarPosCm = FVector(0.0, 0.0, -50000.0);
		FVector3f FocusCarVelCmS = FVector3f::ZeroVector;
		FVector FocusCarFwd = FVector::ForwardVector;
		FVector FocusCarRight = FVector::RightVector;
		FVector Rival0PosCm = FVector(0.0, 0.0, -50000.0);
		FVector3f Rival0VelCmS = FVector3f::ZeroVector;
		FVector Rival0Fwd = FVector::ForwardVector;
		FVector Rival1PosCm = FVector(0.0, 0.0, -50000.0);
		FVector3f Rival1VelCmS = FVector3f::ZeroVector;
		FVector Rival1Fwd = FVector::ForwardVector;
		// Perf 2.2 Wave 2.2A (A2): Use +/- 1e6 cm (10 km, lossless in FVector3f <= 2^24) as the
		// no-shelter sentinel instead of +/- 1e9 cm so UE 5.9 Niagara never emits precision warnings.
		static constexpr double NoShelterSentinelCm = 1000000.0;
		FVector ShelterMinCm = FVector(NoShelterSentinelCm, NoShelterSentinelCm, NoShelterSentinelCm);
		FVector ShelterMaxCm = FVector(-NoShelterSentinelCm, -NoShelterSentinelCm, -NoShelterSentinelCm);
		FRainNiagaraSpawnRates SpawnRates;
	};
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

	struct FRivalHaloInstance
	{
		FTransform WorldTransform = FTransform::Identity;
		FVector HeadlightLocalOffsetCm = FVector(215.0, 70.0, 20.0);
	};

	void InitializeRainMesh();
	void SetRainVisible(bool bVisible);
	void UpdateNiagaraRain(const TourWeather::FRainNiagaraFrameParams& Params, bool bWantRain);
	void UpdateBatchedRivalHalos(TArrayView<const FRivalHaloInstance> Rivals, float HaloIntensity,
		bool bIncludeWetGroundPools = true);
	void UpdateFrameEffects(
		const FVector& CamPosCm,
		const FRotator& CamRot,
		float GroundZCm,
		const FVector& FocusCarPosCm,
		const FRotator& FocusCarRot,
		bool bHasFocusCar,
		float HeadlightBeamEnable,
		float RainIntensity,
		float WeatherTimeS,
		bool bWantRain);

	UProceduralMeshComponent* GetRainMeshComponent() const { return RainMesh.Get(); }
	UNiagaraComponent* GetRainNiagaraComponent() const { return RainNiagaraComp.Get(); }
	UNiagaraSystem* GetRainNiagaraSystem() const { return RainNiagaraSystem.Get(); }
	bool IsUsingNiagaraGpuRain() const { return bNiagaraActive && RainNiagaraSystem != nullptr; }
	UTourVfxQuadMeshComponent* GetRivalHaloBatchMeshComponent() const { return RivalHaloBatchMesh.Get(); }
	UMaterialInstanceDynamic* GetRainMID() const { return RainMID.Get(); }
	UMaterialInstanceDynamic* GetRivalHaloBatchMID() const { return RivalHaloBatchMID.Get(); }
	int32 GetStreakQuadCount() const { return StreakQuadCount; }
	int32 GetBatchedRivalHaloCount() const { return BatchedRivalHaloCount; }
	int32 GetBatchedRivalHaloQuadCount() const { return BatchedRivalHaloQuadCount; }
	int32 GetRivalHaloDrawCallCount() const { return (bRivalHaloBatchVisible && bRivalHaloSectionCreated && BatchedRivalHaloCount > 0) ? 1 : 0; }
	uint64 GetRivalHaloMidParamWriteCount() const { return RivalHaloMidParamWriteCount; }
	int32 GetDrawCallCount() const { return (bMeshVisible && bInitialized) ? 1 : 0; }
	int32 GetSquallDrawCallCount() const { return 0; } // Retired squall sheets permanently removed in Visuals 2.2B Wave 2
	int32 GetSplashDrawCallCount() const { return 0; } // Retired splash billboards permanently removed in Visuals 2.2B Wave 2
	bool IsRainVisible() const { return bMeshVisible || bNiagaraActive; }

private:
	void InitializeNiagaraRain();

	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> RainMesh;
	UPROPERTY(Transient) TObjectPtr<UNiagaraComponent> RainNiagaraComp;
	UPROPERTY(Transient) TObjectPtr<UNiagaraSystem> RainNiagaraSystem;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> RivalHaloBatchMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> RainMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> RivalHaloBatchMID;

	// P1.2-B2: Pre-allocated zero-heap-alloc buffers for batched rival headlight halos (all rivals = 1 DC).
	TArray<FVector> RivalHaloVerts;
	TArray<int32> RivalHaloIndices;
	TArray<FVector> RivalHaloNormals;
	TArray<FVector2D> RivalHaloUV0;
	TArray<FVector2D> RivalHaloUV1;
	TArray<FLinearColor> RivalHaloColors;
	int32 BatchedRivalHaloCount = 0;
	int32 BatchedRivalHaloQuadCount = 0;
	float AppliedRivalHaloIntensity = -1.f;
	uint64 RivalHaloMidParamWriteCount = 0;
	bool bRivalHaloSectionCreated = false;
	bool bRivalHaloBatchVisible = false;

	// P1.2-B2: Cached slow-varying Niagara user parameters to skip redundant per-frame parameter-store writes.
	bool bHasCachedNiagaraStaticParams = false;
	float CachedNiagaraFovScale = -1.f;
	float CachedNiagaraRainIntensity = -1.f;
	float CachedNiagaraHeadlightBoost = -1.f;
	float CachedNiagaraWakeStrength = -1.f;
	FLinearColor CachedNiagaraSunSkyTint = FLinearColor(-1.f, -1.f, -1.f, -1.f);
	FVector CachedNiagaraShelterMin = FVector::ZeroVector;
	FVector CachedNiagaraShelterMax = FVector::ZeroVector;
	TourWeather::FRainNiagaraSpawnRates CachedNiagaraSpawnRates;

	int32 StreakQuadCount = 0;
	bool bInitialized = false;
	bool bNiagaraInitialized = false;
	bool bNiagaraActive = false;
	bool bMeshVisible = false;
};

/**
 * Route B: 1-DC Driveclub-Style 3-Shell Velocity-Aligned Conical Parallax Rain Continuum.
 * Retires distant vertical cylindrical wallpaper rings completely and renders 3 concentric
 * open-ended tapered conical rain-sheet shells (5 m / 14 m / 36 m) whose local +Z axis tilts
 * dynamically to exact -normalize(RelRainVel), giving silky-continuous 30/60 fps motion flow
 * with Premultiplied AlphaComposite dual-contrast optics (+0.00 MB RT Pool, bVisibleInRayTracing=false).
 */
UCLASS(Transient)
class UNREALTOUR_API ATourStormSquallRingActor : public AActor
{
	GENERATED_BODY()

public:
	ATourStormSquallRingActor();
	void InitializeRing();
	void UpdateRing(
		const FVector& CamPosCm,
		float RainIntensity,
		bool bVisible,
		const FVector3f& WindVelMps = FVector3f::ZeroVector,
		const FVector3f& CamVelMps = FVector3f::ZeroVector);

private:
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> SquallRingMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> ContinuumMID;
	FVector LastPushedConeAxis = FVector::UpVector;
	float LastPushedRelSpeedMps = -1.f;
	bool bRingInitialized = false;
	bool bRingVisible = false;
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
		bool bTvNearLowRig,
		bool bIsOnboardView = false);

	const TourWeather::FTourWeatherVisualState& GetVisualState() const { return VisualState; }
	// Visuals 3.1A: Returns live interpolated bloom intensity during active dynamic weather transitions
	// (falling back cleanly to the static recipe baseline when inactive or before first tick).
	float ResolveLiveOnTrackBloomIntensity(float StaticFallbackBloom) const
	{
		return (VisualState.bDynamicActive && VisualState.LiveOnTrackBloomIntensity >= 0.0f)
			? VisualState.LiveOnTrackBloomIntensity
			: StaticFallbackBloom;
	}
	ATourRainVolumeActor* GetRainVolumeActor() const { return RainVolume.Get(); }
	UMaterialInstanceDynamic* GetRainLensMID() const { return RainLensMID.Get(); }
	int32 GetSkyRecaptureCount() const { return SkyRecaptureCount; }
	int32 GetVehicleCacheRefreshCount() const { return VehicleCacheRefreshCount; }
	uint64 GetRainLensMidParamWriteCount() const { return RainLensMidParamWriteCount; }
	uint64 GetDynamicPostProcessApplyCount() const { return DynamicPostProcessApplyCount; }
	uint64 GetTireWakeMidParamWriteCount() const { return TireWakeMidParamWriteCount; }
	uint64 GetWetnessProjectionSkippedFrameCount() const { return WetnessProjectionSkippedFrameCount; }
	uint64 GetWetnessProjectionExecutedFrameCount() const { return WetnessProjectionExecutedFrameCount; }
	bool IsAnisotropicMaterialsGateEnabled() const { return bAppliedAnisoEnabled; }
	uint64 GetAnisoCvarWriteCount() const { return AnisoCvarWriteCount; }
	void ApplyAnisotropicMaterialsGateForTest(float GlobalWetness, bool bInShowroom)
	{
		UpdateAnisotropicMaterialsGate(GlobalWetness, bInShowroom);
	}
	void RestoreAnisotropicMaterialsGateForTest()
	{
		RestoreAnisotropicMaterialsGate();
	}
	void EnsureRainLensOnCameraForTest(UCameraComponent* Camera, float BlendWeight, float LensWeight, float ClearRadius, float DraftSpray)
	{
		EnsureRainLensOnCamera(Camera, BlendWeight, LensWeight, ClearRadius, DraftSpray);
	}
	bool UpdateDynamicPostProcessIfDirty(
		UCameraComponent* Camera,
		TourLookDev::EPostProcessContext Context,
		const TourLookDev::FTourAtmosphereRecipe& LiveRecipe,
		const TourWeather::FDynamicPhaseEval& Phase,
		TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
		TourTrackRegistry::ETourCircuitId CircuitId,
		bool bCloudsVisible);
	void PushTireWakeParametersForTest(const TourWeather::FTireWakeShaderParams& Params, TArrayView<UMaterialInstanceDynamic* const> TestMids);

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
	ATourStormSquallRingActor* EnsureStormSquallRing();
	void EnsureRainLensOnCamera(UCameraComponent* Camera, float BlendWeight, float LensWeight, float ClearRadius, float DraftSpray, bool bOnboardMode = false);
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
	void UpdateCarWeatherLighting(const ATourDriver* FocusCar, bool bEnableVolumetricHeadlights);
	void PushTireWakeParameters(const TourWeather::FTireWakeShaderParams& Params);
	void UpdateAnisotropicMaterialsGate(float GlobalWetness, bool bInShowroom);
	void RestoreAnisotropicMaterialsGate();

	UPROPERTY(Transient) TObjectPtr<UMaterialParameterCollection> WeatherMpc;
	UPROPERTY(Transient) TObjectPtr<ATourRainVolumeActor> RainVolume;
	UPROPERTY(Transient) TObjectPtr<ATourStormSquallRingActor> StormSquallRing;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> RainLensMID;
	TWeakObjectPtr<UCameraComponent> BoundLensCamera;
	TWeakObjectPtr<ATourTrack> BoundWetnessTrack;
	TWeakObjectPtr<UTexture2D> BoundWetnessTex;
	TArray<TWeakObjectPtr<UMaterialInstanceDynamic>, TInlineAllocator<8>> BoundWetRoadMIDs;
	bool bTireWakeParamsActive = false;
	// P1.2-B2: MID/MPC dirty-check caches & telemetry counters (zero steady-state redundant writes).
	bool bHasPushedTireWakeParams = false;
	TourWeather::FTireWakeShaderParams LastPushedTireWakeParams;
	uint64 TireWakeMidParamWriteCount = 0;
	float AppliedRainLensWeight = -1.f;
	float AppliedRainLensClearRadius = -1.f;
	float AppliedRainLensDraftSpray = -1.f;
	float AppliedRainLensBlendWeight = -1.f;
	float AppliedRainLensOnboardMode = 0.0f;
	uint64 RainLensMidParamWriteCount = 0;
	// Visuals 2.2B Wave 1: Dirty-checked runtime dynamic post-process interpolation state.
	bool bHasAppliedDynamicPP = false;
	float LastAppliedDynamicPPBlendAlpha = -1.f;
	ETourResolvedWeatherState LastDynamicPPFromState = ETourResolvedWeatherState::Clear;
	ETourResolvedWeatherState LastDynamicPPToState = ETourResolvedWeatherState::Clear;
	TourLookDev::EPostProcessContext LastDynamicPPContext = TourLookDev::EPostProcessContext::OnTrack;
	TourTrackRegistry::ETourCircuitId LastDynamicPPCircuit = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
	ETourResolvedTimeOfDay LastDynamicPPTimeOfDay = ETourResolvedTimeOfDay::Noon;
	bool bLastDynamicPPCloudsVisible = true;
	TWeakObjectPtr<UCameraComponent> BoundDynamicPPCamera;
	uint64 DynamicPostProcessApplyCount = 0;
	TWeakObjectPtr<UMaterialParameterCollectionInstance> LastMpcInstance;
	bool bHasCachedMpcState = false;
	float CachedMpcRain = -1.f;
	float CachedMpcWet = -1.f;
	float CachedMpcPuddle = -1.f;
	float CachedMpcTime = -1.f;
	float CachedMpcRainLight = -1.f;
	float CachedMpcHeadlight = -1.f;
	float CachedMpcFov = -1.f;
	float CachedMpcShowroom = -1.f;
	FLinearColor CachedMpcWindCam = FLinearColor(-1e6f, 0.f, 0.f, 0.f);
	FLinearColor CachedMpcCamVel = FLinearColor(-1e6f, 0.f, 0.f, 0.f);
	FLinearColor CachedMpcSunSky = FLinearColor(-1e6f, 0.f, 0.f, 0.f);
	FLinearColor CachedMpcHeadlightPos = FLinearColor(-1e6f, 0.f, 0.f, 0.f);
	FLinearColor CachedMpcHeadlightDir = FLinearColor(-1e6f, 0.f, 0.f, 0.f);
	// P1.2-B3: 20 Hz drainage projection gate counters.
	uint64 WetnessProjectionSkippedFrameCount = 0;
	uint64 WetnessProjectionExecutedFrameCount = 0;
	// P1.3-A1: Runtime r.AnisotropicMaterials hysteresis gate state & telemetry.
	bool bAnisoGateInitialized = false;
	bool bAppliedAnisoEnabled = true;
	bool bSavedAnisoValid = false;
	int32 SavedAnisoValue = 1;
	uint64 AnisoCvarWriteCount = 0;

	// Weak-pointer vehicle & track cache refreshed only when lineup handles change (eliminates per-frame
	// TActorIterator world scans and GetAttachedActors heap allocations).
	TWeakObjectPtr<ATourDriver> CachedPrimaryDriver;
	TWeakObjectPtr<ATourTrack> CachedTrack;
	TWeakObjectPtr<UCameraComponent> CachedDriverCamera;
	// Perf 2.2 Wave 2.2A (A2): Cached atmosphere component pointers eliminate per-frame whole-world
	// TActorIterator<AActor> scans in ApplyRainVolumetricFog / ApplyStormLightningFlash.
	TWeakObjectPtr<class UExponentialHeightFogComponent> CachedHeightFog;
	TWeakObjectPtr<class UDirectionalLightComponent> CachedSunLight;
	TWeakObjectPtr<class USkyLightComponent> CachedSkyLight;
	bool bWasStormLightningActive = false;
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
	bool bCamIsOnboardView = false;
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
	// Route B-v3: Asymmetric fast-attack (0.18 s) / slow-decay (1.40 s) wake-corridor spray burst envelope
	float SmoothedDraftSpray = 0.0f;
	// Visuals 3.2B: Opt-in continuous daylight-to-dusk race solar-arc drift (default 0.0 = OFF).
	bool bSolarDriftCliChecked = false;
	float SolarDriftDegPerMin = 0.0f;
	float SolarDriftElapsedS = 0.0f;
	float LastAppliedSolarDriftElevDeg = -999.0f;

	// Persistent per-car previous wheel positions for swept-segment tire dry-line passes (0 heap alloc).
	struct FCarPrevWheelState
	{
		bool bValid = false;
		uint32 CarUniqueId = 0;
		double PrevStationM[TourWeather::Constants::WheelsPerVehicle] = {};
		double PrevLateralM[TourWeather::Constants::WheelsPerVehicle] = {};
	};
	FCarPrevWheelState PrevWheelStates[TourWeather::Constants::MaxCachedVehicles];

	// Route B: Persistent per-car 4-knot world-space driven breadcrumb polyline for curved road tire wakes (0 heap alloc).
	struct FCarWakePolylineHistory
	{
		static constexpr double KnotSpacingCm = 600.0;   // 6.0 m spacing -> 18 m true curved driven S-bend history
		static constexpr double TeleportResetCm = 2500.0; // 25 m jump resets polyline cleanly
		bool bValid = false;
		uint32 CarUniqueId = 0;
		FVector2D Knot1Cm = FVector2D::ZeroVector; // ~0..6 m behind live Pos
		FVector2D Knot2Cm = FVector2D::ZeroVector; // ~6..12 m behind live Pos
		FVector2D Knot3Cm = FVector2D::ZeroVector; // ~12..18 m behind live Pos
	};
	FCarWakePolylineHistory WakePolylines[TourWeather::Constants::MaxCachedVehicles];

#if WITH_DEV_AUTOMATION_TESTS
	bool bVisualProofChecked = false;
	bool bVisualProofActive = false;
	bool bVisualProofPair = false;
	bool bVisualProofForceLightning = false;
	bool bVisualProofForceBrake = false;
	bool bVisualProofForceIdle = false;
	bool bVisualProofWheelShot = false;
	bool bVisualProofTailShot = false;
	bool bVisualProofWiperShot = false;
	float VisualProofBrakeDiscC = -1.0f;
	int32 VisualProofCaptureFrameOverride = 0;
	double VisualProofStationM = -1.0;
	TWeakObjectPtr<class ACameraActor> VisualProofCam;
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
