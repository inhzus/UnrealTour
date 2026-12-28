#include "TourLookDev.h"
#include "../TourSettings.h"
#include "../Track/TourTrack.h"
#include "HAL/IConsoleManager.h"
#include "Misc/ConfigCacheIni.h"
#include "RHI.h"
#if TOUR_WITH_NVIDIA
#include "DLSSLibrary.h"
#include "StreamlineLibraryDLSSG.h"
#include "StreamlineLibraryReflex.h"
#endif

#include "Components/DecalComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/Scene.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "UObject/UnrealType.h"

namespace
{
	TWeakObjectPtr<UVolumetricCloudComponent> ConfiguredClouds;
	TourAtmosphere::FTourResolvedAtmosphere GActiveAtmosphere;

	// The stock volumetric cloud instance has very sparse cover (-0.2), so the sky
	// reads as a flat pale gradient. Re-drive its parameters at runtime on a dynamic
	// instance for a crisp, partly-cloudy Silverstone afternoon with visible cumulus
	// near the horizon and richer sky-to-ground contrast in reflections.
	void ConfigureCloudMaterial(UWorld* World)
	{
		if (!World)
		{
			return;
		}
		if (UVolumetricCloudComponent* Existing = ConfiguredClouds.Get())
		{
			if (Existing->GetWorld() == World && IsValid(Existing) && !Existing->IsBeingDestroyed())
			{
				return;
			}
		}
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			UVolumetricCloudComponent* Clouds = It->FindComponentByClass<UVolumetricCloudComponent>();
			if (!Clouds)
			{
				continue;
			}
			UMaterialInterface* Base = Clouds->GetMaterial();
			if (!Base)
			{
				Base = LoadObject<UMaterialInterface>(nullptr,
					TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst.m_SimpleVolumetricCloud_Inst"));
			}
			if (Base)
			{
				UMaterialInstanceDynamic* MID = Cast<UMaterialInstanceDynamic>(Base);
				if (!MID)
				{
					MID = UMaterialInstanceDynamic::Create(Base, Clouds);
				}
				if (MID)
				{
					MID->SetScalarParameterValue(TEXT("Cloud_GlobalCoverage"), -0.04f);
					MID->SetScalarParameterValue(TEXT("Cloud_GlobalDensity"), 0.015f);
					MID->SetScalarParameterValue(TEXT("Layout_CloudGlobalScale"), 190.0f);
					MID->SetVectorParameterValue(TEXT("Cloud_AlbedoColor"), FLinearColor(0.99f, 0.992f, 1.0f, 0.84f));
					Clouds->SetMaterial(MID);
					UE_LOG(LogTemp, Display, TEXT("TOUR clouds configured material=%s coverage=-0.04 density=0.015"),
						*GetNameSafe(Base));
				}
			}
			Clouds->SetLayerBottomAltitude(1.8f);
			Clouds->SetLayerHeight(3.6f);
			Clouds->SetbUsePerSampleAtmosphericLightTransmittance(false);
			ConfiguredClouds = Clouds;
			FTourLookDev::RecaptureSkyLight(World);
			break;
		}
	}

	void DisableDecalsRecursive(AActor* RootActor)
	{
		if (!RootActor)
		{
			return;
		}

		TInlineComponentArray<UPrimitiveComponent*> Primitives;
		RootActor->GetComponents<UPrimitiveComponent>(Primitives);
		for (UPrimitiveComponent* Prim : Primitives)
		{
			if (Prim)
			{
				Prim->SetReceivesDecals(false);
			}
		}

		TArray<AActor*> AttachedActors;
		RootActor->GetAttachedActors(AttachedActors, true, true);
		for (AActor* Child : AttachedActors)
		{
			if (!Child)
			{
				continue;
			}
			TInlineComponentArray<UPrimitiveComponent*> ChildPrims;
			Child->GetComponents<UPrimitiveComponent>(ChildPrims);
			for (UPrimitiveComponent* Prim : ChildPrims)
			{
				if (Prim)
				{
					Prim->SetReceivesDecals(false);
				}
			}
		}
	}
}

void FTourLookDev::ConfigureWorldAtmosphere(UWorld* World, const TourLookDev::FAtmosphereComponents& Components)
{
	UDirectionalLightComponent* Sun = Components.Sun;
	USkyAtmosphereComponent* Atmosphere = Components.Atmosphere;
	USkyLightComponent* SkyLight = Components.SkyLight;
	UExponentialHeightFogComponent* Fog = Components.Fog;
	UVolumetricCloudComponent* Clouds = Components.Clouds;

	if (World && (!Sun || !Atmosphere || !SkyLight || !Fog || !Clouds))
	{
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			AActor* Actor = *It;
			if (!Actor)
			{
				continue;
			}
			if (!Sun) Sun = Actor->FindComponentByClass<UDirectionalLightComponent>();
			if (!Atmosphere) Atmosphere = Actor->FindComponentByClass<USkyAtmosphereComponent>();
			if (!SkyLight) SkyLight = Actor->FindComponentByClass<USkyLightComponent>();
			if (!Fog) Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>();
			if (!Clouds) Clouds = Actor->FindComponentByClass<UVolumetricCloudComponent>();
		}
	}

	if (Sun)
	{
		Sun->SetMobility(EComponentMobility::Movable);
		// Crisp British afternoon raking angle: carves fender haunches, wing,
		// curb profiles, and asphalt grain while keeping Showroom rig alignment intact.
		Sun->SetRelativeRotation(FRotator(-31.0f, -46.0f, 0.0f));
		Sun->SetAtmosphereSunLight(true);
		Sun->SetAtmosphereSunLightIndex(0);
		Sun->SetLightColor(FLinearColor(1.0f, 0.968f, 0.915f));
		Sun->SetIntensity(11.4f);
		// Physically proportioned solar penumbra (2.0 deg) softens tall grandstand/Wing
		// shadow edges while keeping tire and kerb contact grounding crisp.
		Sun->SetLightSourceAngle(2.0f);
		Sun->SetDynamicShadowDistanceMovableLight(22000.0f);
		Sun->SetDynamicShadowCascades(4);
		Sun->CascadeDistributionExponent = 3.0f;
		Sun->ShadowBias = 0.35f;
		Sun->ShadowSlopeBias = 0.45f;
		// World-space contact shadows ground tires, splitter, curbs, and guardrails
		// without creating dark screen-space banding under diffusers.
		Sun->ContactShadowLengthInWS = true;
		Sun->ContactShadowLength = 16.0f;
		Sun->ContactShadowCastingIntensity = 1.0f;
		Sun->ContactShadowNonCastingIntensity = 0.30f;
		Sun->bEnableLightShaftBloom = false;
		Sun->BloomScale = 0.012f;
		Sun->BloomThreshold = 5.0f;
		Sun->BloomTint = FColor(255, 246, 230, 255);
		Sun->bEnableLightShaftOcclusion = false;
		Sun->OcclusionMaskDarkness = 0.08f;
		Sun->bCastCloudShadows = true;
		Sun->CloudShadowStrength = 0.30f;
	}

	if (Atmosphere)
	{
		// Earth-physical Rayleigh/Mie balance: natural azure dome without stacked zenith
		// blue shift or milky backlit horizon washout.
		Atmosphere->SetRayleighScatteringScale(0.0345f);
		Atmosphere->SetRayleighExponentialDistribution(8.0f);
		Atmosphere->SetMieScatteringScale(0.0018f);
		Atmosphere->SetMieAbsorptionScale(0.00028f);
		Atmosphere->SetMieAnisotropy(0.74f);
		Atmosphere->SetMultiScatteringFactor(1.0f);
		Atmosphere->SetAerialPespectiveViewDistanceScale(0.95f);
		Atmosphere->SetAerialPerspectiveStartDepth(0.14f);
		Atmosphere->SetGroundAlbedo(FColor(118, 112, 100, 255));
		Atmosphere->SetSkyLuminanceFactor(FLinearColor(0.95f, 0.985f, 1.03f));
	}

	if (SkyLight)
	{
		SkyLight->SetMobility(EComponentMobility::Movable);
		// Static sun & afternoon sky: disable continuous RealTimeCapture (which
		// fires 1.2-2.2 ms CaptureConvolveSkyEnvMap GPU spikes every ~8 frames)
		// and rely on crisp 512px one-shot RecaptureSky() on init / sky changes.
		SkyLight->SetRealTimeCapture(false);
		SkyLight->SourceType = SLS_CapturedScene;
		// 512px one-shot sky capture preserves crisp cumulus cloud structure in
		// Lumen hit-lighting reflections and translucent automotive glazing.
		if (FIntProperty* ResolutionProp = FindFProperty<FIntProperty>(USkyLightComponent::StaticClass(), TEXT("CubemapResolution")))
		{
			ResolutionProp->SetPropertyValue_InContainer(SkyLight, 512);
		}
		// Balanced open-sky fill paired with warm asphalt/turf lower-hemisphere bounce
		// eliminates electric-blue shadows (B/R > 6) and pitch-black roof/wheel voids
		// while leaving headroom for real Nanite Lumen Surface Cache GI bounce on buildings.
		SkyLight->SetIntensity(1.50f);
		SkyLight->SetLightColor(FLinearColor(1.035f, 1.005f, 0.955f));
		SkyLight->bLowerHemisphereIsBlack = true;
		SkyLight->SetLowerHemisphereColor(FLinearColor(0.16f, 0.15f, 0.135f));
		SkyLight->bCloudAmbientOcclusion = true;
		SkyLight->CloudAmbientOcclusionStrength = 0.26f;
	}

	if (Fog)
	{
		// Unified SkyAtmosphere-driven aerial perspective (Black inscattering lets
		// r.SupportSkyAtmosphereAffectsHeightFog drive horizon color physically).
		// VolumetricFog's 60 m frustum voxel grid adds ~2.85 ms at 4K with no local
		// lights inside its range, so keep it disabled for clear daytime racing.
		Fog->SetFogDensity(0.0026f);
		Fog->SetFogHeightFalloff(0.26f);
		Fog->SetStartDistance(22000.0f);
		Fog->SetFogMaxOpacity(0.22f);
		Fog->SetFogInscatteringColor(FLinearColor::Black);
		Fog->SetDirectionalInscatteringExponent(6.0f);
		Fog->SetDirectionalInscatteringStartDistance(24000.0f);
		Fog->SetDirectionalInscatteringColor(FLinearColor::Black);
		Fog->SetVolumetricFog(false);
	}

	if (Clouds)
	{
		Clouds->SetLayerBottomAltitude(1.8f);
		Clouds->SetLayerHeight(3.6f);
		Clouds->SetbUsePerSampleAtmosphericLightTransmittance(false);
	}

	if (World && World->HasBegunPlay())
	{
		ConfigureCloudMaterial(World);
		if (SkyLight && SkyLight->IsRegistered() && !SkyLight->IsRealTimeCaptureEnabled())
		{
			SkyLight->RecaptureSky();
		}
		else
		{
			RecaptureSkyLight(World);
		}
	}
}

void FTourLookDev::ConfigureSuzukaAutumnAtmosphere(UWorld* World, const TourLookDev::FAtmosphereComponents& Components)
{
	UDirectionalLightComponent* Sun = Components.Sun;
	USkyAtmosphereComponent* Atmosphere = Components.Atmosphere;
	USkyLightComponent* SkyLight = Components.SkyLight;
	UExponentialHeightFogComponent* Fog = Components.Fog;

	if (World && (!Sun || !Atmosphere || !SkyLight || !Fog))
	{
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			AActor* Actor = *It;
			if (!Actor) continue;
			if (!Sun) Sun = Actor->FindComponentByClass<UDirectionalLightComponent>();
			if (!Atmosphere) Atmosphere = Actor->FindComponentByClass<USkyAtmosphereComponent>();
			if (!SkyLight) SkyLight = Actor->FindComponentByClass<USkyLightComponent>();
			if (!Fog) Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>();
		}
	}

	if (Sun)
	{
		// Crisp Japanese Autumn Afternoon sunlight (-32 deg pitch, warm clear air)
		Sun->SetRelativeRotation(FRotator(-32.0f, -52.0f, 0.0f));
		Sun->SetLightColor(FLinearColor(1.0f, 0.955f, 0.895f));
		Sun->SetIntensity(11.4f);
		Sun->SetDynamicShadowDistanceMovableLight(24000.0f);
	}
	if (Atmosphere)
	{
		// Zero near-field haze on rival cars: SkyAtmosphere StartDepth = 140 m (0.14 km)
		Atmosphere->SetAerialPerspectiveStartDepth(0.14f);
		Atmosphere->SetAerialPespectiveViewDistanceScale(0.90f);
		Atmosphere->SetMieScatteringScale(0.0014f);
		Atmosphere->SetSkyLuminanceFactor(FLinearColor(0.96f, 0.99f, 1.04f));
	}
	if (Fog)
	{
		// Crisp Mie Prefecture autumn horizon: FogStart = 260 m (26000 cm), zero near haze
		Fog->SetFogDensity(0.0015f);
		Fog->SetFogHeightFalloff(0.24f);
		Fog->SetStartDistance(26000.0f);
		Fog->SetFogMaxOpacity(0.20f);
		Fog->SetVolumetricFog(false);
	}
	if (SkyLight)
	{
		SkyLight->SetIntensity(1.52f);
		SkyLight->SetLightColor(FLinearColor(1.03f, 1.00f, 0.96f));
		if (World && World->HasBegunPlay() && SkyLight->IsRegistered() && !SkyLight->IsRealTimeCaptureEnabled())
		{
			SkyLight->RecaptureSky();
		}
	}
}

TourLookDev::FTourAtmosphereRecipe FTourLookDev::BuildAtmosphereRecipe(
	TourTrackRegistry::ETourCircuitId CircuitId,
	const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
	bool bCloudsVisible)
{
	// Step 1 contract stub: returns Noon + Clear baseline recipe.
	// Step 2 (visuals) replaces this with the full 3x3 per-circuit physical recipes.
	(void)CircuitId;
	(void)ResolvedAtmos;
	(void)bCloudsVisible;
	return TourLookDev::FTourAtmosphereRecipe();
}

void FTourLookDev::ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
	const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
	bool bCloudsVisible,
	const TourLookDev::FAtmosphereComponents& Components)
{
	// Step 1 contract stub: caches active atmosphere and forwards to Noon + Clear baseline.
	// Step 2 (visuals) replaces this with full 3x3 atmosphere & cloud MID application.
	GActiveAtmosphere = ResolvedAtmos;
	ApplyTrackAtmosphere(World, CircuitId, Components);
	if (World)
	{
		SetCloudsVisible(World, bCloudsVisible);
	}
}

TourAtmosphere::FTourResolvedAtmosphere FTourLookDev::GetActiveAtmosphere()
{
	return GActiveAtmosphere;
}

void FTourLookDev::ApplyAtmospherePostProcess(
	FPostProcessSettings& PP,
	TourLookDev::EPostProcessContext Context,
	const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
	TourTrackRegistry::ETourCircuitId CircuitId,
	bool bCloudsVisible)
{
	// Step 1 contract stub: forwards to baseline Noon + Clear post-process per context.
	// Step 2 (visuals) replaces this with recipe-modulated post-process tuning.
	(void)ResolvedAtmos;
	(void)CircuitId;
	(void)bCloudsVisible;
	switch (Context)
	{
	case TourLookDev::EPostProcessContext::Showroom:
		ConfigureShowroomPostProcess(PP);
		break;
	case TourLookDev::EPostProcessContext::CircuitShowcase:
		ConfigureCircuitShowcasePostProcess(PP);
		break;
	case TourLookDev::EPostProcessContext::OnTrack:
	default:
		ConfigureCameraPostProcess(PP);
		break;
	}
}

void FTourLookDev::ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
	const TourLookDev::FAtmosphereComponents& Components)
{
	// Always reset baseline sky/sun/fog/Mie/Rayleigh parameters cleanly to Silverstone
	// defaults first so previous circuits (e.g. Suzuka autumn tint/Mie) never leak across swaps.
	ConfigureWorldAtmosphere(World, Components);

	if (CircuitId == TourTrackRegistry::ETourCircuitId::SuzukaGP)
	{
		ConfigureSuzukaAutumnAtmosphere(World, Components);
		return;
	}

	if (CircuitId == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
	{
		const TourTrackRegistry::FAtmospherePreset& Atmos = TourTrackRegistry::ById(CircuitId).Atmosphere;
		UDirectionalLightComponent* Sun = Components.Sun;
		UExponentialHeightFogComponent* Fog = Components.Fog;
		if (World && (!Sun || !Fog))
		{
			for (TActorIterator<AActor> It(World); It; ++It)
			{
				AActor* Actor = *It;
				if (!Actor) continue;
				if (!Sun) Sun = Actor->FindComponentByClass<UDirectionalLightComponent>();
				if (!Fog) Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>();
			}
		}
		if (Sun)
		{
			Sun->SetRelativeRotation(FRotator(Atmos.SunPitchDeg, Atmos.SunYawDeg, 0.0f));
			Sun->SetLightColor(Atmos.SunTint);
			Sun->SetIntensity(11.2f);
		}
		if (Fog)
		{
			Fog->SetFogDensity(Atmos.FogDensity);
			Fog->SetFogHeightFalloff(Atmos.FogHeightFalloff);
			Fog->SetStartDistance(26000.0f);
			Fog->SetFogMaxOpacity(0.24f);
		}
		if (World && World->HasBegunPlay())
		{
			RecaptureSkyLight(World);
		}
	}
}

void FTourLookDev::ConfigureCameraPostProcess(FPostProcessSettings& PP)
{
	// Tightly constrained Histogram Auto-Exposure (-0.50..+0.55 EV around crisp daylight)
	// with ExtendDefaultLuminanceRange=True so sunlit Silverstone feels vibrant while
	// backlit horizons stay controlled and shaded car rears/diffusers remain legible.
	PP.bOverride_AutoExposureMethod = true;
	PP.AutoExposureMethod = AEM_Histogram;
	PP.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
	PP.AutoExposureApplyPhysicalCameraExposure = false;
	PP.bOverride_AutoExposureBias = true;
	PP.AutoExposureBias = 0.24f;
	PP.bOverride_AutoExposureMinBrightness = true;
	PP.AutoExposureMinBrightness = -0.50f;
	PP.bOverride_AutoExposureMaxBrightness = true;
	PP.AutoExposureMaxBrightness = 0.55f;
	PP.bOverride_AutoExposureLowPercent = true;
	PP.AutoExposureLowPercent = 45.0f;
	PP.bOverride_AutoExposureHighPercent = true;
	PP.AutoExposureHighPercent = 90.0f;
	PP.bOverride_AutoExposureSpeedUp = true;
	PP.AutoExposureSpeedUp = 2.5f;
	PP.bOverride_AutoExposureSpeedDown = true;
	PP.AutoExposureSpeedDown = 1.2f;
	PP.bOverride_HistogramLogMin = true;
	PP.HistogramLogMin = -6.0f;
	PP.bOverride_HistogramLogMax = true;
	PP.HistogramLogMax = 8.0f;

	// Neutral GT7-inspired ACES filmic tone curve: balanced toe restores micro-contrast
	// on rival diffusers, grilles, and tires without crushing dark channels.
	PP.bOverride_FilmSlope = true;
	PP.FilmSlope = 0.89f;
	PP.bOverride_FilmToe = true;
	PP.FilmToe = 0.46f;
	PP.bOverride_FilmShoulder = true;
	PP.FilmShoulder = 0.30f;
	PP.bOverride_FilmBlackClip = true;
	PP.FilmBlackClip = 0.0f;
	PP.bOverride_FilmWhiteClip = true;
	PP.FilmWhiteClip = 0.04f;

	// Neutral photographic grading: eliminates artificial blue shadow cast and
	// over-baked shadow contrast while preserving vivid motorsport paint.
	PP.bOverride_ColorSaturation = true;
	PP.ColorSaturation = FVector4(1.03f, 1.03f, 1.03f, 1.0f);
	PP.bOverride_ColorContrast = true;
	PP.ColorContrast = FVector4(1.025f, 1.025f, 1.025f, 1.0f);
	PP.bOverride_ColorGamma = true;
	PP.ColorGamma = FVector4(1.00f, 1.00f, 1.00f, 1.0f);
	PP.bOverride_ColorSaturationShadows = true;
	PP.ColorSaturationShadows = FVector4(0.98f, 0.98f, 0.98f, 1.0f);
	PP.bOverride_ColorGammaShadows = true;
	PP.ColorGammaShadows = FVector4(1.00f, 1.00f, 1.00f, 1.0f);
	PP.bOverride_ColorGainHighlights = true;
	PP.ColorGainHighlights = FVector4(1.01f, 1.002f, 0.992f, 1.0f);
	PP.bOverride_ColorCorrectionShadowsMax = true;
	PP.ColorCorrectionShadowsMax = 0.16f;
	PP.bOverride_ColorCorrectionHighlightsMin = true;
	PP.ColorCorrectionHighlightsMin = 0.55f;

	// Optical HDR bloom: clean brake lamps & clear-coat sun glints without milky horizon bloom.
	PP.bOverride_BloomMethod = true;
	PP.BloomMethod = BM_SOG;
	PP.bOverride_BloomIntensity = true;
	PP.BloomIntensity = 0.22f;
	PP.bOverride_BloomThreshold = true;
	PP.BloomThreshold = 1.90f;
	PP.bOverride_BloomSizeScale = true;
	PP.BloomSizeScale = 2.0f;

	// Keep fine edges aligned across all colour channels.
	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = 0.12f;
	PP.bOverride_SceneFringeIntensity = true;
	PP.SceneFringeIntensity = 0.f;

	// Linear velocity blur drags rotating spokes across the tyre silhouette
	// and stationary calipers. Keep motion vectors for TSR and reflections.
	PP.bOverride_MotionBlurAmount = true;
	PP.MotionBlurAmount = 0.f;

	// Explicitly disable Showroom diaphragm DOF so Circuit Showcase and on-track
	// cameras never inherit the 10 m studio focal plane (which otherwise blurs
	// distant 300-1200 m circuit geometry into severe out-of-focus bokeh at 4K).
	PP.bOverride_DepthOfFieldFstop = false;
	PP.bOverride_DepthOfFieldSensorWidth = false;
	PP.bOverride_DepthOfFieldFocalDistance = true;
	PP.DepthOfFieldFocalDistance = 0.f;
	PP.bOverride_Sharpen = false;

	// Scalability-driven Lumen reflection and GI settings (Item 295 Option B):
	// avoid hardcoding FrontLayer, MaxRoughness, or HitLighting overrides on racing
	// cameras so DefaultScalability.ini controls High/Epic/Ultra cleanly while keeping
	// Showroom hero fidelity intact via ConfigureShowroomPostProcess + SetShowroomHeroRendering.
	PP.bOverride_ReflectionMethod = false;
	PP.bOverride_DynamicGlobalIlluminationMethod = false;
	PP.bOverride_AmbientOcclusionIntensity = false;
	PP.bOverride_LumenReflectionQuality = true;
	PP.LumenReflectionQuality = 1.0f;
	PP.bOverride_LumenFrontLayerTranslucencyReflections = false;
	PP.bOverride_LumenMaxReflectionBounces = true;
	PP.LumenMaxReflectionBounces = 1;
	PP.bOverride_LumenMaxRoughnessToTraceReflections = false;
	PP.bOverride_LumenRayLightingMode = false;
	PP.bOverride_LumenFinalGatherQuality = true;
	PP.LumenFinalGatherQuality = 1.0f;
	PP.bOverride_LumenFinalGatherLightingUpdateSpeed = true;
	PP.LumenFinalGatherLightingUpdateSpeed = 1.0f;
	PP.bOverride_LumenSceneLightingQuality = true;
	PP.LumenSceneLightingQuality = 1.0f;
	PP.bOverride_LumenAmbientOcclusionIntensity = true;
	PP.LumenAmbientOcclusionIntensity = 0.55f;
}

void FTourLookDev::ConfigureShowroomPostProcess(FPostProcessSettings& PP)
{
	ConfigureCameraPostProcess(PP);

	// Calibrated manual exposure matching on-track Silverstone dynamic range: eliminates
	// highlight clipping on bright paints (Lightning Yellow, Iron Dames #83, Alba Pearl,
	// Pearl White) while keeping dark basalt concrete, carbon weave, and tires rich and stable
	// across paint switches.
	PP.bOverride_AutoExposureMethod = true;
	PP.AutoExposureMethod = AEM_Manual;
	PP.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
	PP.AutoExposureApplyPhysicalCameraExposure = false;
	PP.bOverride_AutoExposureBias = true;
	PP.AutoExposureBias = -0.86f;

	// Neutral GT7-inspired ACES filmic curve matching on-track look-dev: smooth highlight
	// rolloff without neon channel clipping and relaxed toe preserving tire/carbon detail.
	PP.bOverride_FilmSlope = true;
	PP.FilmSlope = 0.89f;
	PP.bOverride_FilmToe = true;
	PP.FilmToe = 0.42f;
	PP.bOverride_FilmShoulder = true;
	PP.FilmShoulder = 0.30f;
	PP.bOverride_FilmBlackClip = true;
	PP.FilmBlackClip = 0.0f;
	PP.bOverride_FilmWhiteClip = true;
	PP.FilmWhiteClip = 0.04f;

	// Clean photographic gallery grading: neutral whites, true-to-life automotive pigment.
	PP.bOverride_ColorSaturation = true;
	PP.ColorSaturation = FVector4(1.03f, 1.03f, 1.03f, 1.0f);
	PP.bOverride_ColorContrast = true;
	PP.ColorContrast = FVector4(1.025f, 1.025f, 1.025f, 1.0f);
	PP.bOverride_ColorGammaShadows = true;
	PP.ColorGammaShadows = FVector4(1.00f, 1.00f, 1.00f, 1.0f);
	PP.bOverride_ColorGainHighlights = true;
	PP.ColorGainHighlights = FVector4(1.01f, 1.002f, 0.992f, 1.0f);

	// Subtle optical bloom on headlamps, tail lamps, and crisp clearcoat sun glints.
	PP.bOverride_BloomIntensity = true;
	PP.BloomIntensity = 0.24f;
	PP.bOverride_BloomThreshold = true;
	PP.BloomThreshold = 1.85f;
	PP.bOverride_BloomSizeScale = true;
	PP.BloomSizeScale = 2.4f;

	// Subtle framing vignette focusing the eye cleanly on the vehicle.
	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = 0.16f;

	// Keep Showroom car & gallery razor-sharp at native 4K without paying ~1.1 ms
	// for CircleDOF bokeh across the 70mm telephoto frame.
	PP.bOverride_DepthOfFieldFstop = false;
	PP.bOverride_DepthOfFieldSensorWidth = false;
	PP.bOverride_DepthOfFieldFocalDistance = true;
	PP.DepthOfFieldFocalDistance = 0.f;

	// Crisp single-bounce Lumen HitLighting reflections for clearcoat paint (0.016-0.03),
	// glazing (0.012), and satin basalt floor (0.19-0.31) with full FrontLayer glass reflections.
	PP.bOverride_LumenReflectionQuality = true;
	PP.LumenReflectionQuality = 1.0f;
	PP.bOverride_LumenFrontLayerTranslucencyReflections = true;
	PP.LumenFrontLayerTranslucencyReflections = true;
	PP.bOverride_LumenMaxRoughnessToTraceReflections = true;
	PP.LumenMaxRoughnessToTraceReflections = 0.45f;
	PP.bOverride_LumenMaxReflectionBounces = true;
	PP.LumenMaxReflectionBounces = 1;
	PP.bOverride_LumenRayLightingMode = true;
	PP.LumenRayLightingMode = ELumenRayLightingModeOverride::HitLightingForReflections;
	PP.bOverride_LumenFinalGatherLightingUpdateSpeed = true;
	PP.LumenFinalGatherLightingUpdateSpeed = 1.0f;
	PP.bOverride_LumenAmbientOcclusionIntensity = true;
	PP.LumenAmbientOcclusionIntensity = 0.68f;
}

void FTourLookDev::SetShowroomHeroRendering(bool bShowroomHero)
{
	auto CanModifyScalabilityCvar = [](const IConsoleVariable* Var) -> bool
	{
		return Var && ((Var->GetFlags() & ECVF_SetByMask) <= ECVF_SetByScalability);
	};
	auto MakeSectionName = [](const TCHAR* Group, int32 Level) -> FString
	{
		return (Level >= 4)
			? FString::Printf(TEXT("%s@Cine"), Group)
			: FString::Printf(TEXT("%s@%d"), Group, FMath::Clamp(Level, 0, 3));
	};

	IConsoleManager& Console = IConsoleManager::Get();
	IConsoleVariable* FrontLayerAllow = Console.FindConsoleVariable(TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"));
	IConsoleVariable* MaxRoughClamp = Console.FindConsoleVariable(TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"));
	IConsoleVariable* SpgDownsample = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"));
	const IConsoleVariable* ReflAllow = Console.FindConsoleVariable(TEXT("r.Lumen.Reflections.Allow"));
	const IConsoleVariable* GiAllow = Console.FindConsoleVariable(TEXT("r.Lumen.DiffuseIndirect.Allow"));
	const IConsoleVariable* SgRefl = Console.FindConsoleVariable(TEXT("sg.ReflectionQuality"));
	const IConsoleVariable* SgGi = Console.FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));

	const int32 ReflLevel = SgRefl ? FMath::Clamp(SgRefl->GetInt(), 0, 4) : 3;
	const int32 GiLevel = SgGi ? FMath::Clamp(SgGi->GetInt(), 0, 4) : 3;

	if (bShowroomHero)
	{
		const bool bLumenReflOn = !ReflAllow || ReflAllow->GetInt() != 0;
		const bool bLumenGiOn = !GiAllow || GiAllow->GetInt() != 0;
		if (bLumenReflOn && ReflLevel >= 2)
		{
			if (CanModifyScalabilityCvar(FrontLayerAllow))
			{
				FrontLayerAllow->Set(1, ECVF_SetByScalability);
			}
			if (CanModifyScalabilityCvar(MaxRoughClamp))
			{
				MaxRoughClamp->Set(FMath::Max(MaxRoughClamp->GetFloat(), 0.45f), ECVF_SetByScalability);
			}
		}
		if (bLumenGiOn && GiLevel >= 2)
		{
			if (CanModifyScalabilityCvar(SpgDownsample))
			{
				SpgDownsample->Set(FMath::Min(SpgDownsample->GetInt(), 16), ECVF_SetByScalability);
			}
		}
		return;
	}

	// Restore exact active scalability tier values when leaving Showroom.
	const FString ReflSection = MakeSectionName(TEXT("ReflectionQuality"), ReflLevel);
	const FString GiSection = MakeSectionName(TEXT("GlobalIlluminationQuality"), GiLevel);

	int32 TierFrontLayer = (ReflLevel >= 4) ? 1 : 0;
	float TierMaxRough = (ReflLevel >= 4) ? 0.45f : (ReflLevel == 3 ? 0.25f : 0.20f);
	int32 TierSpgDownsample = (GiLevel >= 4) ? 16 : 32;
	if (GConfig)
	{
		GConfig->GetInt(*ReflSection, TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"), TierFrontLayer, GScalabilityIni);
		GConfig->GetFloat(*ReflSection, TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"), TierMaxRough, GScalabilityIni);
		GConfig->GetInt(*GiSection, TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), TierSpgDownsample, GScalabilityIni);
	}
	if (CanModifyScalabilityCvar(FrontLayerAllow))
	{
		FrontLayerAllow->Set(TierFrontLayer, ECVF_SetByScalability);
	}
	if (CanModifyScalabilityCvar(MaxRoughClamp))
	{
		MaxRoughClamp->Set(TierMaxRough, ECVF_SetByScalability);
	}
	if (CanModifyScalabilityCvar(SpgDownsample))
	{
		SpgDownsample->Set(TierSpgDownsample, ECVF_SetByScalability);
	}
}

void FTourLookDev::ConfigureCircuitShowcasePostProcess(FPostProcessSettings& PP)
{
	ConfigureCameraPostProcess(PP);

	// Crisp 4K daylight exposure & micro-contrast for elevated Silverstone views:
	// keeps sunlit concrete runoff, gravel, and white Wing roofs from washing out
	// while preserving dark charcoal racing tarmac and red/white kerb separation.
	PP.bOverride_AutoExposureBias = true;
	PP.AutoExposureBias = 0.14f;
	PP.bOverride_ColorSaturation = true;
	PP.ColorSaturation = FVector4(1.05f, 1.05f, 1.05f, 1.0f);
	PP.bOverride_ColorContrast = true;
	PP.ColorContrast = FVector4(1.06f, 1.06f, 1.06f, 1.0f);
	PP.bOverride_BloomIntensity = true;
	PP.BloomIntensity = 0.20f;
	PP.bOverride_BloomThreshold = true;
	PP.BloomThreshold = 1.90f;
	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = 0.06f;
	// Subtle post-tonemapper crispness so fine kerbs, edge lines, and distant
	// grandstands stay razor-sharp on native 4K displays without edge ringing.
	PP.bOverride_Sharpen = true;
	PP.Sharpen = 0.65f;
	PP.bOverride_LumenFinalGatherLightingUpdateSpeed = true;
	PP.LumenFinalGatherLightingUpdateSpeed = 1.0f;
}

void FTourLookDev::SetCircuitShowcaseAtmosphere(UWorld* World, bool bAerialShowcase, bool bHighAltitudeOverview)
{
	if (World)
	{
		TourTrackRegistry::ETourCircuitId ActiveCircuit = TourTrackRegistry::ETourCircuitId::SilverstoneGP;
		for (TActorIterator<ATourTrack> TrackIt(World); TrackIt; ++TrackIt)
		{
			if (IsValid(*TrackIt))
			{
				ActiveCircuit = TrackIt->GetTrackId();
				break;
			}
		}
		const bool bIsSuzukaTrack = (ActiveCircuit == TourTrackRegistry::ETourCircuitId::SuzukaGP);
		const bool bIsSpaTrack = (ActiveCircuit == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps);
		const bool bOverviewTier = bAerialShowcase && bHighAltitudeOverview;

		bool bAtmosphereChanged = false;
		const float DriveShadowDist = bIsSuzukaTrack ? 24000.0f : 22000.0f;
		const float DriveViewDistScale = bIsSuzukaTrack ? 0.90f : 0.95f;
		const float DriveFogDensity = bIsSuzukaTrack ? 0.0015f : (bIsSpaTrack ? 0.0019f : 0.0026f);
		const float DriveFogStart = (bIsSuzukaTrack || bIsSpaTrack) ? 26000.0f : 22000.0f;
		const float DriveFogMaxOpacity = bIsSuzukaTrack ? 0.20f : (bIsSpaTrack ? 0.24f : 0.22f);

		const float TargetShadowDist = bAerialShowcase ? 70000.0f : DriveShadowDist;
		const float TargetStartDepth = bOverviewTier ? 2.60f : (bAerialShowcase ? 0.90f : 0.14f);
		const float TargetViewDistScale = bOverviewTier ? 0.25f : (bAerialShowcase ? 0.45f : DriveViewDistScale);
		const float TargetFogDensity = bOverviewTier ? 0.00018f : (bAerialShowcase ? 0.00045f : DriveFogDensity);
		const float TargetFogStart = bOverviewTier ? 360000.0f : (bAerialShowcase ? 140000.0f : DriveFogStart);
		const float TargetFogMaxOpacity = bOverviewTier ? 0.03f : (bAerialShowcase ? 0.08f : DriveFogMaxOpacity);

		for (TActorIterator<AActor> It(World); It; ++It)
		{
			AActor* Actor = *It;
			if (!Actor) continue;
			if (UDirectionalLightComponent* Sun = Actor->FindComponentByClass<UDirectionalLightComponent>())
			{
				if (!FMath::IsNearlyEqual(Sun->DynamicShadowDistanceMovableLight, TargetShadowDist, 1.0f))
				{
					Sun->SetDynamicShadowDistanceMovableLight(TargetShadowDist);
				}
			}
			if (USkyAtmosphereComponent* Atmosphere = Actor->FindComponentByClass<USkyAtmosphereComponent>())
			{
				if (!FMath::IsNearlyEqual(Atmosphere->AerialPerspectiveStartDepth, TargetStartDepth, 1.e-3f) ||
					!FMath::IsNearlyEqual(Atmosphere->AerialPespectiveViewDistanceScale, TargetViewDistScale, 1.e-3f))
				{
					Atmosphere->SetAerialPerspectiveStartDepth(TargetStartDepth);
					Atmosphere->SetAerialPespectiveViewDistanceScale(TargetViewDistScale);
					bAtmosphereChanged = true;
				}
			}
			if (UExponentialHeightFogComponent* Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>())
			{
				if (!FMath::IsNearlyEqual(Fog->FogDensity, TargetFogDensity, 1.e-5f) ||
					!FMath::IsNearlyEqual(Fog->StartDistance, TargetFogStart, 1.0f) ||
					!FMath::IsNearlyEqual(Fog->FogMaxOpacity, TargetFogMaxOpacity, 1.e-3f))
				{
					Fog->SetFogDensity(TargetFogDensity);
					Fog->SetStartDistance(TargetFogStart);
					Fog->SetFogMaxOpacity(TargetFogMaxOpacity);
					bAtmosphereChanged = true;
				}
			}
		}
		if (bAtmosphereChanged && World->HasBegunPlay())
		{
			RecaptureSkyLight(World);
		}
	}
}

void FTourLookDev::ConfigureMenuCameraPostProcess(FPostProcessSettings& PP)
{
	ConfigureCameraPostProcess(PP);
	// Orthographic circuit map uses directional sun + skylight specular; skip
	// full-screen Lumen HWRT & SSAO passes while the Home/Vehicle map is shown.
	PP.bOverride_ReflectionMethod = true;
	PP.ReflectionMethod = EReflectionMethod::None;
	PP.bOverride_DynamicGlobalIlluminationMethod = true;
	PP.DynamicGlobalIlluminationMethod = EDynamicGlobalIlluminationMethod::None;
	PP.bOverride_LumenFrontLayerTranslucencyReflections = true;
	PP.LumenFrontLayerTranslucencyReflections = false;
	PP.bOverride_AmbientOcclusionIntensity = true;
	PP.AmbientOcclusionIntensity = 0.0f;
}

UDecalComponent* FTourLookDev::AttachCarGroundingShadow(AActor* CarActor)
{
	if (!CarActor || !CarActor->GetRootComponent())
	{
		return nullptr;
	}

	ConfigureCloudMaterial(CarActor->GetWorld());

	// Ensure the grounding decal projects exclusively onto the road/curb/verge
	// beneath the car and never darkens the car's own lower sills, diffuser, or tires.
	DisableDecalsRecursive(CarActor);

	UMaterialInterface* ContactMat = LoadObject<UMaterialInterface>(
		nullptr, TEXT("/Game/Surface/M_ContactAO.M_ContactAO"));
	if (!ContactMat)
	{
		return nullptr;
	}

	UDecalComponent* Decal = NewObject<UDecalComponent>(CarActor, TEXT("CarContactAO"));
	if (!Decal)
	{
		return nullptr;
	}

	Decal->SetMobility(EComponentMobility::Movable);
	Decal->SetupAttachment(CarActor->GetRootComponent());
	// Center at longitudinal midpoint (+2 cm) and road contact height (-50 cm from chassis origin).
	// Pitch = -90 deg aligns decal projection (-/+X) vertically and maps UV.x -> car +X, UV.y -> car +Y.
	Decal->SetRelativeLocation(FVector(2.0f, 0.0f, -50.0f));
	Decal->SetRelativeRotation(FRotator(-90.0f, 0.0f, 0.0f));
	// Depth half-extent 18 cm covers full +/-12 cm suspension travel cleanly without reaching sill height;
	// Y = 150 cm (300 cm total width), Z = 290 cm (580 cm total length) matches M_ContactAO UV scale.
	Decal->DecalSize = FVector(18.0f, 150.0f, 290.0f);
	if (UMaterialInstanceDynamic* ContactMID = UMaterialInstanceDynamic::Create(ContactMat, Decal))
	{
		ContactMID->SetScalarParameterValue(TEXT("AOStrength"), 1.0f);
		Decal->SetDecalMaterial(ContactMID);
	}
	else
	{
		Decal->SetDecalMaterial(ContactMat);
	}
	Decal->SortOrder = 1;
	Decal->FadeScreenSize = 0.0005f;
	Decal->RegisterComponent();

	return Decal;
}

void FTourLookDev::SetCloudsVisible(UWorld* World, bool bVisible)
{
	if (!World)
	{
		return;
	}
	if (World->HasBegunPlay())
	{
		ConfigureCloudMaterial(World);
	}
	bool bVisibilityChanged = false;
	for (TActorIterator<AActor> It(World); It; ++It)
	{
		if (UVolumetricCloudComponent* Clouds = It->FindComponentByClass<UVolumetricCloudComponent>())
		{
			if (Clouds->IsVisible() != bVisible)
			{
				Clouds->SetVisibility(bVisible, true);
				bVisibilityChanged = true;
			}
		}
	}
	if (bVisibilityChanged && World->HasBegunPlay())
	{
		RecaptureSkyLight(World);
	}
}

void FTourLookDev::RecaptureSkyLight(UWorld* World)
{
	if (!World || !World->HasBegunPlay())
	{
		return;
	}
	for (TActorIterator<AActor> It(World); It; ++It)
	{
		if (USkyLightComponent* SkyLight = It->FindComponentByClass<USkyLightComponent>())
		{
			if (SkyLight->IsRegistered() && !SkyLight->IsRealTimeCaptureEnabled())
			{
				SkyLight->RecaptureSky();
			}
		}
	}
}

namespace
{
#if TOUR_WITH_NVIDIA
	FString DescribeDlssSupport(UDLSSSupport Support)
	{
		switch (Support)
		{
		case UDLSSSupport::Supported: return FString();
		case UDLSSSupport::NotSupportedIncompatibleHardware: return TEXT("Requires an NVIDIA RTX GPU");
		case UDLSSSupport::NotSupportedDriverOutOfDate: return TEXT("NVIDIA driver update required");
		case UDLSSSupport::NotSupportedOperatingSystemOutOfDate: return TEXT("Windows 10 1709+ 64-bit required");
		case UDLSSSupport::NotSupportedByPlatformAtBuildTime: return TEXT("Unsupported on this platform");
		case UDLSSSupport::NotSupportedIncompatibleAPICaptureToolActive: return TEXT("Disabled while a GPU capture tool is active");
		default: return TEXT("Not supported on this system");
		}
	}

	FString DescribeStreamlineSupport(EStreamlineFeatureSupport Support)
	{
		switch (Support)
		{
		case EStreamlineFeatureSupport::Supported: return FString();
		case EStreamlineFeatureSupport::NotSupportedIncompatibleHardware: return TEXT("Requires a supported NVIDIA RTX GPU");
		case EStreamlineFeatureSupport::NotSupportedDriverOutOfDate: return TEXT("NVIDIA driver update required");
		case EStreamlineFeatureSupport::NotSupportedOperatingSystemOutOfDate: return TEXT("Newer Windows version required");
		case EStreamlineFeatureSupport::NotSupportedHardewareSchedulingDisabled: return TEXT("Requires Windows Hardware-Accelerated GPU Scheduling (HAGS)");
		case EStreamlineFeatureSupport::NotSupportedByRHI: return TEXT("Requires DX12 RHI");
		case EStreamlineFeatureSupport::NotSupportedByPlatformAtBuildTime: return TEXT("Unsupported on this platform");
		case EStreamlineFeatureSupport::NotSupportedIncompatibleAPICaptureToolActive: return TEXT("Disabled while a GPU capture tool is active");
		default: return TEXT("Not supported on this system");
		}
	}
#endif

	bool IsRealTimePresentSession()
	{
		return !GUsingNullRHI && FApp::IsGame() &&
			!FParse::Param(FCommandLine::Get(), TEXT("RenderOffscreen")) &&
			!FApp::IsBenchmarking() && !FApp::UseFixedTimeStep();
	}

	TourLookDev::FTourUpscalingState GActiveUpscalingState;
}

int32 FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler Mode)
{
	// Item 298/299 (Option A): Use DLSS 4.5 2nd-gen Transformer Preset M (13) across all
	// DLSS modes. 60 FPS Silverstone video ablation proved Preset M cuts moving shadow-wake
	// ghosting by -38.7% to -45.1% vs Preset K while holding 111+ FPS at 4K.
	switch (Mode)
	{
	case TourSettings::EUpscaler::DlssQuality:
	case TourSettings::EUpscaler::DlssBalanced:
	case TourSettings::EUpscaler::DlssPerformance:
		return DlssPresetM;
	default:
		return 0;
	}
}

int32 FTourLookDev::ResolveDlssRRPreset(bool bRayReconstruction)
{
	// Item 298/299 (Option A): Upgrade Ray Reconstruction from legacy RR1 (Preset E = 5)
	// to RR2 (Preset F = 6) while keeping bRayReconstruction disabled by default.
	return bRayReconstruction ? DlssRRPresetF : 0;
}

void FTourLookDev::ApplyDlssModeCVars(TourSettings::EUpscaler Mode)
{
	const int32 Preset = ResolveDlssPresetForMode(Mode);
	if (Preset <= 0)
	{
		return;
	}
	if (IConsoleVariable* PresetVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.NGX.DLSS.Preset")))
	{
		PresetVar->Set(Preset, ECVF_SetByCode);
	}
	// Item 298/299 (Option A): Disable DLSS internal auto-exposure whenever DLSS is active
	// to match UnrealTour's fixed manual exposure (r.DefaultFeature.AutoExposure=False) and
	// eliminate exposure lag across bright-asphalt / dark-shadow transitions.
	if (IConsoleVariable* AutoExpVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.NGX.DLSS.AutoExposure")))
	{
		AutoExpVar->Set(0, ECVF_SetByCode);
	}
}

bool FTourLookDev::ShouldDilateStreamlineMotionVectors(int32 FrameGenerationMultiplier)
{
	return FrameGenerationMultiplier >= 2;
}

TourLookDev::FTourUpscalingState FTourLookDev::GetActiveUpscalingState()
{
	TourLookDev::FTourUpscalingState Out = GActiveUpscalingState;
	if (!Out.bActiveDlss && Out.ResolvedMode == TourSettings::EUpscaler::Native)
	{
		static const IConsoleVariable* ScreenPct = IConsoleManager::Get().FindConsoleVariable(TEXT("r.ScreenPercentage"));
		if (ScreenPct)
		{
			const float Pct = ScreenPct->GetFloat();
			if (FMath::IsFinite(Pct) && Pct > 0.0f)
			{
				Out.ScreenPercentage = Pct;
			}
		}
	}
	return Out;
}

TourSettings::FUpscalingCapabilities FTourLookDev::QueryUpscalingCapabilities()
{
	TourSettings::FUpscalingCapabilities Caps;
	Caps.bNvidiaPluginsCompiled = (TOUR_WITH_NVIDIA != 0);
	Caps.bRealTimePresent = IsRealTimePresentSession();

	if (GUsingNullRHI || !FApp::IsGame())
	{
		const FString Reason = TEXT("Unavailable in headless / null-RHI mode");
		Caps.DlssUnavailableReason = Reason;
		Caps.RayReconstructionUnavailableReason = Reason;
		Caps.ReflexUnavailableReason = Reason;
		Caps.FrameGenerationUnavailableReason = Reason;
		return Caps;
	}

#if TOUR_WITH_NVIDIA
	const UDLSSSupport DlssSupport = UDLSSLibrary::QueryDLSSSupport();
	Caps.bDlssAvailable = (DlssSupport == UDLSSSupport::Supported);
	if (Caps.bDlssAvailable)
	{
		Caps.bDlssQualitySupported = UDLSSLibrary::IsDLSSModeSupported(UDLSSMode::Quality);
		Caps.bDlssBalancedSupported = UDLSSLibrary::IsDLSSModeSupported(UDLSSMode::Balanced);
		Caps.bDlssPerformanceSupported = UDLSSLibrary::IsDLSSModeSupported(UDLSSMode::Performance);
		if (!Caps.bDlssQualitySupported && !Caps.bDlssBalancedSupported && !Caps.bDlssPerformanceSupported)
		{
			Caps.bDlssAvailable = false;
			Caps.DlssUnavailableReason = TEXT("No DLSS quality modes reported supported");
		}
	}
	else
	{
		Caps.DlssUnavailableReason = DescribeDlssSupport(DlssSupport);
	}

	if (!UDLSSLibrary::IsRayTracingAvailable())
	{
		Caps.bRayReconstructionAvailable = false;
		Caps.RayReconstructionUnavailableReason = TEXT("Requires hardware ray tracing");
	}
	else
	{
		const UDLSSSupport RrSupport = UDLSSLibrary::QueryDLSSRRSupport();
		Caps.bRayReconstructionAvailable = Caps.bDlssAvailable && (RrSupport == UDLSSSupport::Supported);
		if (!Caps.bRayReconstructionAvailable)
		{
			Caps.RayReconstructionUnavailableReason = !Caps.bDlssAvailable
				? Caps.DlssUnavailableReason
				: DescribeDlssSupport(RrSupport);
		}
	}

	if (!Caps.bRealTimePresent)
	{
		const FString Reason = TEXT("Disabled in offscreen or fixed-timestep benchmark mode");
		Caps.bReflexAvailable = false;
		Caps.ReflexUnavailableReason = Reason;
		Caps.bFrameGenerationAvailable = false;
		Caps.FrameGenerationUnavailableReason = Reason;
	}
	else
	{
		const EStreamlineFeatureSupport ReflexSupport = UStreamlineLibraryReflex::QueryReflexSupport();
		Caps.bReflexAvailable = (ReflexSupport == EStreamlineFeatureSupport::Supported);
		if (!Caps.bReflexAvailable)
		{
			Caps.ReflexUnavailableReason = DescribeStreamlineSupport(ReflexSupport);
		}

		const EStreamlineFeatureSupport FgSupport = UStreamlineLibraryDLSSG::QueryDLSSGSupport();
		if (!Caps.bReflexAvailable)
		{
			Caps.bFrameGenerationAvailable = false;
			Caps.FrameGenerationUnavailableReason = FString::Printf(TEXT("Requires NVIDIA Reflex (%s)"), *Caps.ReflexUnavailableReason);
		}
		else if (FgSupport != EStreamlineFeatureSupport::Supported)
		{
			Caps.bFrameGenerationAvailable = false;
			Caps.FrameGenerationUnavailableReason = DescribeStreamlineSupport(FgSupport);
		}
		else
		{
			Caps.bFg2xSupported = UStreamlineLibraryDLSSG::IsDLSSGModeSupported(EStreamlineDLSSGMode::On2X);
			Caps.bFg3xSupported = UStreamlineLibraryDLSSG::IsDLSSGModeSupported(EStreamlineDLSSGMode::On3X);
			Caps.bFg4xSupported = UStreamlineLibraryDLSSG::IsDLSSGModeSupported(EStreamlineDLSSGMode::On4X);
			Caps.bFrameGenerationAvailable = Caps.bFg2xSupported || Caps.bFg3xSupported || Caps.bFg4xSupported;
			if (!Caps.bFrameGenerationAvailable)
			{
				Caps.FrameGenerationUnavailableReason = TEXT("No DLSS Frame Generation multipliers supported on this GPU");
			}
		}
	}
#else
	Caps.DlssUnavailableReason = TEXT("NVIDIA DLSS plugins not installed in this build (using native TSR)");
	Caps.RayReconstructionUnavailableReason = TEXT("NVIDIA DLSS plugins not installed in this build");
	Caps.ReflexUnavailableReason = TEXT("NVIDIA Streamline Reflex plugin not installed in this build");
	Caps.FrameGenerationUnavailableReason = TEXT("NVIDIA Streamline Frame Generation plugin not installed in this build");
#endif
	return Caps;
}

TourSettings::FUpscalingApplyResult FTourLookDev::ApplyUpscaling(const TourSettings::FUpscaling& Options, bool bRuntimeSwitch)
{
	using TourSettings::EUpscaler;
	TourSettings::FUpscalingApplyResult Result;
	const bool bRequestedDlss = TourSettings::IsDlssUpscaler(Options.Mode);
	float Scale = Options.Mode == EUpscaler::TsrQuality ? 75.f
		: Options.Mode == EUpscaler::TsrBalanced ? 67.f : 100.f;

	if (GUsingNullRHI || !FApp::IsGame())
	{
		Result.AppliedMode = bRequestedDlss ? EUpscaler::Native : Options.Mode;
		Result.AppliedScreenPercentage = bRequestedDlss ? 100.f : Scale;
		Result.StatusMessage = bRequestedDlss
			? TEXT("TSR Native (100%) - DLSS unavailable in headless mode")
			: FString::Printf(TEXT("TSR (%.0f%%)"), Result.AppliedScreenPercentage);
		GActiveUpscalingState.ResolvedMode = Result.AppliedMode;
		GActiveUpscalingState.bActiveDlss = false;
		GActiveUpscalingState.bRayReconstruction = false;
		GActiveUpscalingState.bReflex = false;
		GActiveUpscalingState.FrameGenMultiplier = 0;
		GActiveUpscalingState.ScreenPercentage = Result.AppliedScreenPercentage;
		return Result;
	}

	bool bDlss = false, bRR = false, bReflex = false;
	int32 Multiplier = 0;
	int32 AppliedDlssPreset = 0;
	int32 AppliedRrPreset = 0;
#if TOUR_WITH_NVIDIA
	if (bRequestedDlss)
	{
		const UDLSSMode Mode = Options.Mode == EUpscaler::DlssPerformance ? UDLSSMode::Performance
			: Options.Mode == EUpscaler::DlssBalanced ? UDLSSMode::Balanced : UDLSSMode::Quality;
		bool bSupported = false, bFixed = false;
		float MinScale = 0.f, MaxScale = 0.f, DeprecatedSharpness = 0.f;
		// Only Auto uses the output resolution. Ask NGX for the named mode's scale.
		UDLSSLibrary::GetDLSSModeInformation(Mode, FVector2D::ZeroVector, bSupported, Scale,
			bFixed, MinScale, MaxScale, DeprecatedSharpness);
		if (bSupported && Scale > 0.f)
		{
			AppliedDlssPreset = ResolveDlssPresetForMode(Options.Mode);
			ApplyDlssModeCVars(Options.Mode);
			UDLSSLibrary::EnableDLSS(true);
			bDlss = UDLSSLibrary::IsDLSSEnabled();
			if (bDlss && Options.bRayReconstruction && UDLSSLibrary::IsRayTracingAvailable() && UDLSSLibrary::IsDLSSRRSupported())
			{
				AppliedRrPreset = ResolveDlssRRPreset(true);
				if (IConsoleVariable* RrPresetVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.NGX.DLSSRR.Preset")))
					RrPresetVar->Set(AppliedRrPreset, ECVF_SetByCode);
				UDLSSLibrary::EnableDLSSRR(true);
				bRR = UDLSSLibrary::IsDLSSRREnabled();
			}
			else
			{
				UDLSSLibrary::EnableDLSSRR(false);
			}
		}
		else
		{
			UDLSSLibrary::EnableDLSSRR(false);
			UDLSSLibrary::EnableDLSS(false);
		}
	}
	else
	{
		// Explicitly disable DLSS when switching back to native/TSR at runtime.
		UDLSSLibrary::EnableDLSSRR(false);
		UDLSSLibrary::EnableDLSS(false);
	}

	// UE bypasses Reflex's max tick rate handler with fixed time. Streamline
	// would assert eFailReflexNotDetectedAtRuntime after ~200 presents.
	const bool bPresent = IsRealTimePresentSession();
	const bool bWantReflex = bPresent && (Options.bReflex || Options.FrameGeneration > 0);
	const bool bWantFG = bPresent && Options.FrameGeneration >= 2 && Options.FrameGeneration <= 4;

	// Disable Frame Generation BEFORE disabling Reflex so Streamline never sees FG without Reflex.
	if (!bWantFG && UStreamlineLibraryDLSSG::IsDLSSGSupported())
	{
		UStreamlineLibraryDLSSG::SetDLSSGMode(EStreamlineDLSSGMode::Off);
	}

	if (UStreamlineLibraryReflex::IsReflexSupported())
	{
		if (bWantReflex)
		{
			UStreamlineLibraryReflex::SetReflexMode(EStreamlineReflexMode::Enabled);
			bReflex = UStreamlineLibraryReflex::GetReflexMode() != EStreamlineReflexMode::Off;
		}
		else
		{
			UStreamlineLibraryReflex::SetReflexMode(EStreamlineReflexMode::Off);
		}
	}

	if (bWantFG && bReflex && UStreamlineLibraryDLSSG::IsDLSSGSupported())
	{
		const auto FG = Options.FrameGeneration == 4 ? EStreamlineDLSSGMode::On4X
			: Options.FrameGeneration == 3 ? EStreamlineDLSSGMode::On3X : EStreamlineDLSSGMode::On2X;
		if (UStreamlineLibraryDLSSG::IsDLSSGModeSupported(FG))
		{
			if (ShouldDilateStreamlineMotionVectors(Options.FrameGeneration))
			{
				if (IConsoleVariable* DilateVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.Streamline.DilateMotionVectors")))
					DilateVar->Set(1, ECVF_SetByCode);
			}
			UStreamlineLibraryDLSSG::SetDLSSGMode(FG);
			if (UStreamlineLibraryDLSSG::GetDLSSGMode() == FG) Multiplier = Options.FrameGeneration;
		}
		else
		{
			UStreamlineLibraryDLSSG::SetDLSSGMode(EStreamlineDLSSGMode::Off);
		}
	}
#endif
	if (bRequestedDlss && !bDlss) Scale = 100.f;
	if (bRuntimeSwitch || Options.Mode != EUpscaler::Native || bDlss)
	{
		if (IConsoleVariable* ScreenPct = IConsoleManager::Get().FindConsoleVariable(TEXT("r.ScreenPercentage")))
			ScreenPct->Set(Scale, ECVF_SetByCode);
	}

	Result.AppliedMode = (bRequestedDlss && !bDlss) ? EUpscaler::Native : Options.Mode;
	Result.AppliedScreenPercentage = Scale;
	Result.bDlssActive = bDlss;
	Result.bRayReconstructionActive = bRR;
	Result.bReflexActive = bReflex;
	Result.AppliedFrameGeneration = Multiplier;
	Result.bRequiresRestart = false;

	GActiveUpscalingState.ResolvedMode = Result.AppliedMode;
	GActiveUpscalingState.bActiveDlss = bDlss;
	GActiveUpscalingState.bRayReconstruction = bRR;
	GActiveUpscalingState.bReflex = bReflex;
	GActiveUpscalingState.FrameGenMultiplier = Multiplier;
	GActiveUpscalingState.ScreenPercentage = Scale;

	TArray<FString> Parts;
	Parts.Add(FString::Printf(TEXT("%s (%.0f%%)"), bDlss ? TEXT("DLSS") : TEXT("TSR"), Scale));
	if (bRR) Parts.Add(TEXT("RR"));
	if (bReflex) Parts.Add(TEXT("Reflex"));
	if (Multiplier > 0) Parts.Add(FString::Printf(TEXT("FG %dx"), Multiplier));
	if (bRequestedDlss && !bDlss) Parts.Add(TEXT("DLSS fallback to TSR"));
	Result.StatusMessage = FString::Join(Parts, TEXT(" + "));

	UE_LOG(LogTemp, Display, TEXT("TOUR upscaler=%s scale=%.2f RR=%d Reflex=%d FG=%d runtime=%d preset=%d rrPreset=%d"),
		bDlss ? TEXT("DLSS") : TEXT("TSR"), Scale, bRR, bReflex, Multiplier, bRuntimeSwitch ? 1 : 0,
		AppliedDlssPreset, AppliedRrPreset);
	return Result;
}
