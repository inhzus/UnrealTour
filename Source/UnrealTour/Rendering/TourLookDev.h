#pragma once

#include "CoreMinimal.h"
#include "TourCameraOptics.h"
#include "../TourAtmosphereTypes.h"
#include "../TourSettings.h"
#include "../Track/TourTrackRegistry.h"

class AActor;
class UDecalComponent;
class UDirectionalLightComponent;
class UExponentialHeightFogComponent;
class USkyAtmosphereComponent;
class USkyLightComponent;
class UVolumetricCloudComponent;
class UWorld;
struct FPostProcessSettings;
namespace TourVehicleRegistry { struct FTourContactFootprintSpec; }

namespace TourLookDev
{
	struct FTourDynamicResConfig
	{
		bool bEnabled = false;
		int32 OperationMode = 0;           // 0 = disabled, 2 = active regardless of GameUserSettings
		float MinScreenPercentage = 75.0f; // [50..95]
		float MaxScreenPercentage = 100.0f;// [Min..100]
		float TargetFps = 90.0f;           // [30..240]
		float FrameTimeBudgetMs = 11.111f; // 1000.0 / TargetFps
		float TargetedGpuHeadroomPct = 10.0f;
		int32 MinResolutionChangePeriod = 8;
		float ChangePercentageThreshold = 2.0f;
		float IncreaseAmortizationBlend = 0.15f;
	};

	struct FTourUpscalingState
	{
		TourSettings::EUpscaler ResolvedMode = TourSettings::EUpscaler::Native;
		bool bActiveDlss = false;
		bool bDynamicResolution = false;
		float DynamicResTargetFps = 0.0f;
		bool bRayReconstruction = false;
		bool bReflex = false;
		int32 FrameGenMultiplier = 0; // 0 (off), 2, 3, or 4
		float ScreenPercentage = 100.0f;
	};

	struct FAtmosphereComponents
	{
		UDirectionalLightComponent* Sun = nullptr;
		USkyAtmosphereComponent* Atmosphere = nullptr;
		USkyLightComponent* SkyLight = nullptr;
		UExponentialHeightFogComponent* Fog = nullptr;
		UVolumetricCloudComponent* Clouds = nullptr;
	};

	enum class EPostProcessContext : uint8
	{
		OnTrack = 0,
		Showroom = 1,
		CircuitShowcase = 2
	};

	struct FTourAtmosphereRecipe
	{
		// Directional sun light
		float SunPitchDeg = -48.0f;
		float SunYawDeg = -46.0f;
		float SunIntensityLux = 11.4f;               // Engine-scaled lux = PhysicalSunIlluminanceLux * PhysicalLuxToEngineScale
		float PhysicalSunIlluminanceLux = 96000.0f;  // True SI direct solar illuminance (lx, Kasten-Young + Beer-Lambert)
		float PhysicalSkyIlluminanceLux = 17500.0f;  // True SI diffuse sky illuminance (lx)
		float PhysicalTargetEV100 = 14.85f;          // True ISO 100 incident exposure value (EV100)
		FLinearColor SunColor = FLinearColor(1.0f, 0.985f, 0.955f);
		float SunSourceAngleDeg = 2.0f;
		float CloudShadowStrength = 0.28f;

		// SkyAtmosphere scattering
		float RayleighScale = 0.0345f;
		float MieScatteringScale = 0.0018f;
		float MieAbsorptionScale = 0.00028f;
		float MieAnisotropy = 0.74f;
		float MultiScatteringFactor = 1.0f;
		FLinearColor SkyLuminanceFactor = FLinearColor(0.95f, 0.985f, 1.03f);
		float AerialStartDepthKm = 0.14f;
		float AerialViewDistanceScale = 0.95f;
		// Contender A: Optional storm-overcast SkyAtmosphere Mie diffusion LUT overrides (0 = Clear default)
		float StormSkyAtmosBlend = 0.0f;
		FLinearColor StormRayleighColor = FLinearColor(0.62f, 0.68f, 0.76f);
		FLinearColor StormMieColor = FLinearColor(0.86f, 0.89f, 0.92f);
		float StormMieExpDist = 6.0f;

		// SkyLight one-shot 512px static recapture
		float SkyLightIntensity = 1.50f;
		FLinearColor SkyLightColor = FLinearColor(0.94f, 0.99f, 1.08f);
		FLinearColor LowerHemisphereColor = FLinearColor(0.16f, 0.15f, 0.135f);
		float CloudAOStrength = 0.26f;

		// ExponentialHeightFog (Primary + Contender A native UE5 SecondFogData valley mist inversion layer)
		float FogDensity = 0.0026f;
		float FogHeightFalloff = 0.26f;
		float FogStartDistanceCm = 22000.0f;
		float FogMaxOpacity = 0.22f;
		float SecondFogDensity = 0.0f;
		float SecondFogHeightFalloff = 0.08f;
		float SecondFogHeightOffsetCm = 0.0f;

		// VolumetricCloud (Visuals 3.0 M_TourVolumetricClouds 2-layer Cumulus + Cirrus)
		float TargetSkyCoverageFrac = 0.16f;
		float CloudGlobalCoverageBias = -0.14f;
		float CloudGlobalDensity = 0.012f;
		float CloudGlobalScale = 190.0f;
		float CloudCirrusCoverage = 0.34f;
		FLinearColor CloudAlbedoColor = FLinearColor(0.99f, 0.992f, 1.0f, 0.84f);
		float CloudLayerBottomKm = 1.4f;
		float CloudLayerHeightKm = 7.6f;
		float CloudTracingMaxDistanceKm = 50.0f;

		// Post-process deltas & optical tone/bloom/LocalExposure targets relative to Noon + Clear baseline
		float OnTrackExposureBiasDelta = 0.0f;
		float ShowroomExposureBiasDelta = 0.0f;
		float ShowcaseExposureBiasDelta = 0.0f;
		float OnTrackAutoExposureMinBrightness = -0.50f;
		float OnTrackFilmToe = 0.46f;
		float OnTrackBloomThreshold = 1.90f;
		float OnTrackBloomIntensity = 0.22f;
		float OnTrackBloomSizeScale = 2.0f;
		float LocalExposureHighlightContrast = 0.84f;
		float LocalExposureShadowContrast = 0.84f;
		FLinearColor HighlightGainTint = FLinearColor(1.01f, 1.002f, 0.992f, 1.0f);
		FLinearColor ShadowGammaTint = FLinearColor(1.00f, 1.00f, 1.00f, 1.0f);
		float SaturationScale = 1.03f;
		float ContrastScale = 1.025f;

		// Phase 2 reserved read-only thermal metadata (unused by Phase 1 physics)
		float AmbientTempC = 25.0f;
		float TrackTempC = 35.0f;
	};

	// Visuals 3.2A: Per-generation atmosphere recipe cache avoiding redundant per-frame
	// FTourLookDev::BuildAtmosphereRecipe() evaluations inside ATourDriver::CalcCamera().
	struct UNREALTOUR_API FTourAtmosphereRecipeCache
	{
		bool bValid = false;
		TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
		TourAtmosphere::FTourResolvedAtmosphere Atmosphere;
		bool bCloudsVisible = true;
		uint64 BuildCount = 0;
		FTourAtmosphereRecipe CachedRecipe;

		const FTourAtmosphereRecipe& Resolve(
			TourTrackRegistry::ETourCircuitId InCircuitId,
			const TourAtmosphere::FTourResolvedAtmosphere& InAtmosphere,
			bool bInCloudsVisible);

		void Invalidate() { bValid = false; }
	};
}

/**
 * Centralized look-development, lighting, atmosphere, camera post-processing,
 * and under-chassis grounding shadow configuration for UnrealTour.
 */
class UNREALTOUR_API FTourLookDev
{
public:
	static constexpr int32 DlssPresetK = 11;
	static constexpr int32 DlssPresetM = 13;
	static constexpr int32 DlssRRPresetE = 5;
	static constexpr int32 DlssRRPresetF = 6;

	// Dynamic rain & Showroom safety ceilings (Wave 2A + Item 458 M4 + Visuals 2.2B + Item 553 P0):
	static constexpr float MaxShowroomRainExposureBiasDelta = 0.14f;
	static constexpr float MaxDuskRainOnTrackExposureBiasDelta = 0.24f;
	static constexpr float MaxDuskDryOnTrackExposureBiasDelta = 0.24f;
	static constexpr float TopDownCloudClearanceKm = 0.85f;                // km above TopDown camera
	static constexpr float RainCloudTracingMaxDistanceKm = 58.0f;          // Contender A: full horizon closure for M_TourStormStratus
	static constexpr float ClearCloudTracingMaxDistanceKm = 50.0f;
	static constexpr float MaxRainFogDensity = 0.0085f;
	static constexpr float MaxRainFogMaxOpacity = 0.55f;
	static constexpr float MinRainFogStartDistanceCm = 4500.0f;
	static constexpr float RainVolumetricFogViewDistanceCm = 5500.0f;      // 55 m cropped Epic rain frustum
	static constexpr float RainVolumetricFogUltraViewDistanceCm = 6500.0f; // 65 m cropped Ultra rain frustum
	static constexpr int32 RainVolumetricFogEpicGridPixelSize = 16;        // Epic GridPixelSize=16 (low 4K cost)
	static constexpr int32 RainVolumetricFogUltraGridPixelSize = 12;       // Ultra GridPixelSize=12
	static constexpr int32 RainVolumetricFogGridSizeZ = 64;
	// Perf 2.2 Wave 2.2A (A3): Preserve 100% HWRT glossy reflections on hero car paint/glass/wheels
	// (roughness <= 0.23) and honed concrete floor core (0.24-0.28), while routing rough outer concrete
	// (> 0.28) to Lumen Radiance Cache instead of full 4K HWRT glossy traces.
	static constexpr float ShowroomMaxRoughnessToTraceReflections = 0.28f;

	/**
	 * Item 458 M4: Pure rain-only VolumetricFog gate.
	 * Returns true strictly during LightRain/HeavyRain outdoors at High/Epic/Ultra/EngineDefault;
	 * strictly false (0.00 ms) in Clear/Cloudy/Overcast, Showroom, Low, and Medium!
	 */
	static bool ShouldEnableRainVolumetricFog(
		TourAtmosphere::ETourResolvedWeatherState WeatherState,
		bool bInShowroom,
		TourSettings::EQualityPreset Quality = TourSettings::EQualityPreset::Epic);

	/**
	 * Item 458 M4: Applies cropped rain-only VolumetricFog (Epic GridPixelSize=16, ViewDistance=55 m)
	 * so GT3 headlights cut crisp 3D atmospheric cones through rain & spray while Clear/Overcast/Low/Med
	 * keep VolumetricFog strictly OFF (+0.00 ms).
	 */
	static void ApplyRainVolumetricFog(
		UWorld* World,
		UExponentialHeightFogComponent* Fog,
		UDirectionalLightComponent* Sun,
		TourAtmosphere::ETourResolvedWeatherState WeatherState,
		bool bInShowroom,
		TourSettings::EQualityPreset Quality = TourSettings::EQualityPreset::Epic);

	/**
	 * Item 458 M8: Subtle, non-blinding distant in-cloud sheet lightning flash modulation on
	 * VolumetricCloud albedo & SkyLight intensity (zero RecaptureSky, strictly 0 in Showroom/Clear).
	 */
	static void ApplyStormLightningFlash(
		UWorld* World,
		const TourLookDev::FTourAtmosphereRecipe& BaseRecipe,
		float FlashAlpha,
		bool bCloudsVisible,
		bool bInShowroom,
		USkyLightComponent* InSkyLight = nullptr);

	static int32 ResolveDlssPresetForMode(TourSettings::EUpscaler Mode);
	static int32 ResolveDlssRRPreset(bool bRayReconstruction);
	static void ApplyDlssModeCVars(TourSettings::EUpscaler Mode);
	static bool ShouldDilateStreamlineMotionVectors(int32 FrameGenerationMultiplier);
	static TourLookDev::FTourDynamicResConfig ResolveDynamicResConfig(
		const TourSettings::FUpscaling& Options, bool bDlssActive, bool bAllowDynamicRes = true);
	static void ApplyDynamicResCVars(const TourLookDev::FTourDynamicResConfig& Config);
	static bool IsShowroomHeroRenderingActive();

	static TourSettings::FUpscalingCapabilities QueryUpscalingCapabilities();
	static TourLookDev::FTourUpscalingState GetActiveUpscalingState();
	static TourSettings::FUpscalingApplyResult ApplyUpscaling(const TourSettings::FUpscaling& Options,
		bool bRuntimeSwitch = false);
	/**
	 * Tunes directional sun, sky atmosphere, skylight, height fog, and volumetric
	 * clouds for crisp alpine-afternoon lighting, contact shadows, and aerial depth.
	 * Pass explicit components when invoking from a constructor (where World is null),
	 * or pass a valid UWorld to auto-discover atmosphere components.
	 */
	static void ConfigureWorldAtmosphere(UWorld* World, const TourLookDev::FAtmosphereComponents& Components = {});

	/**
	 * Applies crisp Japanese Autumn Afternoon look-dev for Suzuka Circuit:
	 * -32 deg sun pitch, FogStart = 260 m, SkyAtmosphere StartDepth = 140 m,
	 * and zero near-field haze on rival cars.
	 */
	static void ConfigureSuzukaAutumnAtmosphere(UWorld* World, const TourLookDev::FAtmosphereComponents& Components = {});

	/**
	 * Builds the deterministic physical atmosphere recipe for a given circuit,
	 * resolved time-of-day, instantaneous static weather state (Clear/Cloudy/Overcast/LightRain/HeavyRain),
	 * and cloud visibility state.
	 */
	static TourLookDev::FTourAtmosphereRecipe BuildAtmosphereRecipeForState(
		TourTrackRegistry::ETourCircuitId CircuitId,
		TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
		TourAtmosphere::ETourResolvedWeatherState WeatherState,
		bool bCloudsVisible = true);

	/**
	 * Smoothly interpolates every physical atmosphere parameter between two recipes
	 * for zero-hitch continuous Dry <-> Clouding <-> LightRain <-> HeavyRain transitions.
	 */
	static TourLookDev::FTourAtmosphereRecipe LerpAtmosphereRecipe(
		const TourLookDev::FTourAtmosphereRecipe& A,
		const TourLookDev::FTourAtmosphereRecipe& B,
		float Alpha);

	/**
	 * Builds the deterministic physical atmosphere recipe for a given circuit,
	 * resolved time-of-day, weather, and cloud visibility state.
	 */
	static TourLookDev::FTourAtmosphereRecipe BuildAtmosphereRecipe(
		TourTrackRegistry::ETourCircuitId CircuitId,
		const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
		bool bCloudsVisible = true);

	/**
	 * Builds a continuous-solar-elevation physical atmosphere recipe via TourRadiometry
	 * (enabling Golden Hour, Twilight, and arbitrary solar elevation/azimuth arcs).
	 */
	static TourLookDev::FTourAtmosphereRecipe BuildAtmosphereRecipeForSolarArc(
		TourTrackRegistry::ETourCircuitId CircuitId,
		float SolarElevationDeg,
		float SolarAzimuthDeg,
		TourAtmosphere::ETourResolvedWeatherState WeatherState,
		bool bCloudsVisible = true);

	/**
	 * Applies an interpolated live atmosphere recipe to world components.
	 * Static weather keeps SkyLight RealTimeCapture disabled (one-shot 512px capture);
	 * dynamic weather transitions can pass bUseTimeSlicedDynamicSky=true to use UE 5.9's
	 * amortized time-sliced SkyLight capture instead of 5 s single-frame recapture hitches.
	 */
	static void ApplyAtmosphereRecipeLive(
		UWorld* World,
		TourTrackRegistry::ETourCircuitId CircuitId,
		const TourLookDev::FTourAtmosphereRecipe& Recipe,
		bool bCloudsVisible,
		bool bRecaptureSky,
		bool bInShowroom = false,
		TourAtmosphere::ETourResolvedWeatherState WeatherStateHint = TourAtmosphere::ETourResolvedWeatherState::Clear,
		const TourLookDev::FAtmosphereComponents& Components = {},
		TourSettings::EQualityPreset Quality = TourSettings::EQualityPreset::Epic,
		bool bUseTimeSlicedDynamicSky = false);

	/**
	 * Visuals 3.2B: Resolves the compact per-circuit / ToD filmic color-grading LUT asset path
	 * (256x16 unwrapped LUT composited into UE 5.9's native 32^3 hardware tonemapping LUT at
	 * +0.00 ms GPU & +0.00 MB RT pool; returns nullptr in Showroom to preserve <= 0.05% clip).
	 */
	static const TCHAR* ResolveFilmicLutPath(
		TourTrackRegistry::ETourCircuitId CircuitId,
		TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
		TourLookDev::EPostProcessContext Context);
	static float ResolveFilmicLutIntensity(TourLookDev::EPostProcessContext Context);

	/**
	 * Configures post-processing for a live interpolated atmosphere recipe & context
	 * (enforcing Showroom rain exposure clamping <= +0.14 EV and rain anti-mud FilmToe=0.44).
	 */
	static void ApplyAtmospherePostProcessForRecipe(
		FPostProcessSettings& PP,
		TourLookDev::EPostProcessContext Context,
		const TourLookDev::FTourAtmosphereRecipe& Recipe,
		TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
		TourAtmosphere::ETourResolvedWeatherState WeatherState,
		TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP,
		bool bCloudsVisible = true);

	/**
	 * Restores the exact per-circuit world atmosphere preset for any registered
	 * circuit by forwarding to the data-driven 5-argument overload using the
	 * currently active time-of-day, weather, and cloud visibility state.
	 */
	static void ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
		const TourLookDev::FAtmosphereComponents& Components = {});

	/**
	 * Applies per-circuit world atmosphere modulated by resolved time-of-day,
	 * weather, and cloud visibility state.
	 */
	static void ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
		const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
		bool bCloudsVisible = true,
		const TourLookDev::FAtmosphereComponents& Components = {});

	/**
	 * Returns the currently active resolved atmosphere cached by FTourLookDev.
	 */
	static TourAtmosphere::FTourResolvedAtmosphere GetActiveAtmosphere();
	static float GetActiveSolarElevationDeg();

	/**
	 * Configures post-processing for the specified camera context modulated by
	 * the active resolved time-of-day and weather recipe.
	 */
	static void ApplyAtmospherePostProcess(
		FPostProcessSettings& PP,
		TourLookDev::EPostProcessContext Context,
		const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
		TourTrackRegistry::ETourCircuitId CircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP,
		bool bCloudsVisible = true);

	/**
	 * Configures GT7-inspired filmic ACES tone mapping, subtle photographic color
	 * grading, optical HDR bloom, Lumen reflection stability, and speed motion blur.
	 */
	static void ConfigureCameraPostProcess(FPostProcessSettings& PP);

	/**
	 * Visuals 3.0 Wave 3: Applies a per-camera physical optical profile (shutter speed
	 * motion blur, conservative telephoto DoF, optical vignette & highlight halation)
	 * cleanly onto FPostProcessSettings without compounding base atmosphere bloom.
	 */
	static void ApplyCameraOpticalProfile(
		FPostProcessSettings& PP,
		const TourCameraOptics::FCameraOpticalProfile& Profile,
		float BaseBloomIntensity = -1.0f);

	/**
	 * Configures calibrated ACES tone mapping, manual studio exposure, optical bloom,
	 * and high-quality Lumen GI/reflections for the glass-atrium Vehicle Showroom.
	 */
	static void ConfigureShowroomPostProcess(FPostProcessSettings& PP);

	/**
	 * Promotes Showroom Lumen hero CVars (FrontLayer glass reflections, 0.45 roughness
	 * trace clamp, 16px ScreenProbeGather) while viewing the Menu Showroom, and cleanly
	 * restores the active scalability tier CVars when entering Circuit Showcase or racing.
	 */
	static void SetShowroomHeroRendering(bool bShowroomHero);

	/**
	 * Configures zero-DOF, high-clarity daylight ACES tone mapping and subtle
	 * post-tonemapper sharpening for the live 3D Circuit Showcase menu views at 4K.
	 */
	static void ConfigureCircuitShowcasePostProcess(FPostProcessSettings& PP);

	/**
	 * Resolves the directional light dynamic shadow distance (cm) for on-track
	 * driving, close aerial circuit showcase, or high-altitude helicopter overview
	 * (covering full multi-kilometre circuit spans strictly in menu showcase without
	 * affecting in-race shadow budgets).
	 */
	static float ResolveShowcaseShadowDistanceCm(
		TourTrackRegistry::ETourCircuitId CircuitId,
		bool bAerialShowcase,
		bool bHighAltitudeOverview = false);

	/**
	 * Resolves the minimum AutoExposure brightness (EV100) for Menu Circuit Showcase
	 * so downward-looking aerial/overview views remain legible in rain, overcast, and dusk
	 * without altering Clear midday exposure.
	 */
	static float ResolveCircuitShowcaseMinBrightness(
		TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
		TourAtmosphere::ETourResolvedWeatherState WeatherState);

	/**
	 * Resolves VolumetricCloud LayerBottomAltitude (km) for Menu Circuit Showcase so
	 * high-altitude TopDown helicopter overview cameras never fly inside/above storm decks.
	 */
	static float ResolveShowcaseCloudLayerBottomKm(
		float RecipeBottomKm,
		bool bHighAltitudeOverview,
		float CameraAltitudeCm);

	/**
	 * Adjusts aerial haze, height fog start distance, volumetric cloud clearance, and
	 * directional shadow reach while viewing the elevated Menu Circuit Showcase (with a
	 * dedicated high-altitude overview tier for full-circuit TopDown views), and restores
	 * exact per-circuit on-track world atmosphere defaults when leaving it.
	 */
	static void SetCircuitShowcaseAtmosphere(UWorld* World, bool bAerialShowcase,
		bool bHighAltitudeOverview = false, float CameraAltitudeCm = -1.0f);

	/**
	 * Configures lightweight post-processing for the orthographic Main Menu map camera
	 * (preserves ACES grading/bloom while skipping unnecessary Lumen HWRT passes).
	 */
	static void ConfigureMenuCameraPostProcess(FPostProcessSettings& PP);

	/**
	 * Attaches an under-chassis contact AO and four-tire grounding decal tightly
	 * beneath the vehicle footprint, and prevents decal projection onto the car itself.
	 */
	static UDecalComponent* AttachCarGroundingShadow(AActor* CarActor);

	/**
	 * Visuals 3.2A: Configures M_ContactAO decal placement (1:1 CG-local cm) and pushes
	 * per-vehicle chassis footprint + wet-specular cavity damping parameters onto its MID.
	 */
	static void ApplyCarGroundingFootprint(
		UDecalComponent* Decal,
		const TourVehicleRegistry::FTourContactFootprintSpec& Footprint);

	/**
	 * Shows or hides every volumetric cloud component in the world.
	 * Used by the persistent Settings screen (Display > Volumetric Clouds).
	 */
	static void SetCloudsVisible(UWorld* World, bool bVisible);

	/**
	 * Triggers a one-shot recapture on every registered static-capture USkyLightComponent
	 * in the world. Call after changing sky, cloud, or atmosphere parameters.
	 */
	static void RecaptureSkyLight(UWorld* World);
};
