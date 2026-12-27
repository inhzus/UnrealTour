#pragma once

#include "CoreMinimal.h"
#include "../TourSettings.h"

class AActor;
class UDecalComponent;
class UDirectionalLightComponent;
class UExponentialHeightFogComponent;
class USkyAtmosphereComponent;
class USkyLightComponent;
class UVolumetricCloudComponent;
class UWorld;
struct FPostProcessSettings;

namespace TourTrackRegistry
{
	enum class ETourCircuitId : uint8;
}

namespace TourLookDev
{
	struct FTourUpscalingState
	{
		TourSettings::EUpscaler ResolvedMode = TourSettings::EUpscaler::Native;
		bool bActiveDlss = false;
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

	static int32 ResolveDlssPresetForMode(TourSettings::EUpscaler Mode);
	static int32 ResolveDlssRRPreset(bool bRayReconstruction);
	static void ApplyDlssModeCVars(TourSettings::EUpscaler Mode);
	static bool ShouldDilateStreamlineMotionVectors(int32 FrameGenerationMultiplier);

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
	 * Restores the exact per-circuit world atmosphere preset (Silverstone GP,
	 * Spa-Francorchamps, or Suzuka GP) cleanly when swapping circuits in-menu
	 * or entering a driving session, preventing cross-circuit atmosphere bleed.
	 */
	static void ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
		const TourLookDev::FAtmosphereComponents& Components = {});

	/**
	 * Configures GT7-inspired filmic ACES tone mapping, subtle photographic color
	 * grading, optical HDR bloom, Lumen reflection stability, and speed motion blur.
	 */
	static void ConfigureCameraPostProcess(FPostProcessSettings& PP);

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
	 * Adjusts aerial haze, height fog start distance, and directional shadow reach
	 * while viewing the elevated Menu Circuit Showcase (with a dedicated high-altitude
	 * overview tier for full-circuit TopDown views), and restores exact per-circuit
	 * on-track world atmosphere defaults when leaving it.
	 */
	static void SetCircuitShowcaseAtmosphere(UWorld* World, bool bAerialShowcase, bool bHighAltitudeOverview = false);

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
