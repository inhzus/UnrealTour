#include "TourLookDev.h"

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
#include "Materials/MaterialInterface.h"

namespace
{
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
		// Crisp golden-afternoon raking angle: carves fender haunches, wing,
		// curb profiles, and asphalt grain while keeping cool shadow contrast.
		Sun->SetRelativeRotation(FRotator(-31.0f, -46.0f, 0.0f));
		Sun->SetAtmosphereSunLight(true);
		Sun->SetAtmosphereSunLightIndex(0);
		Sun->SetLightColor(FLinearColor(1.0f, 0.96f, 0.90f));
		Sun->SetIntensity(12.8f);
		// Realistic angular diameter (~1.55 deg) produces sharp contact shadows
		// at tires/curbs and naturally softening penumbrae at distance.
		Sun->SetLightSourceAngle(1.55f);
		Sun->SetDynamicShadowDistanceMovableLight(22000.0f);
		Sun->SetDynamicShadowCascades(4);
		Sun->CascadeDistributionExponent = 3.0f;
		Sun->ShadowBias = 0.35f;
		Sun->ShadowSlopeBias = 0.45f;
		// World-space contact shadows ground tires, splitter, curbs, and guardrails
		// consistently across chase, 3/4, and side camera distances.
		Sun->ContactShadowLengthInWS = true;
		Sun->ContactShadowLength = 22.0f;
		Sun->ContactShadowCastingIntensity = 1.0f;
		Sun->ContactShadowNonCastingIntensity = 0.45f;
		Sun->bEnableLightShaftBloom = true;
		Sun->BloomScale = 0.032f;
		Sun->BloomThreshold = 3.2f;
		Sun->BloomTint = FColor(255, 242, 220, 255);
		Sun->bEnableLightShaftOcclusion = true;
		Sun->OcclusionMaskDarkness = 0.10f;
		Sun->bCastCloudShadows = true;
		Sun->CloudShadowStrength = 0.42f;
	}

	if (Atmosphere)
	{
		// Clean alpine Rayleigh scattering with restrained Mie forward scatter so
		// distant hills/trees take on crisp blue depth without washing out backlit horizons.
		Atmosphere->SetRayleighScatteringScale(0.040f);
		Atmosphere->SetRayleighExponentialDistribution(8.5f);
		Atmosphere->SetMieScatteringScale(0.0026f);
		Atmosphere->SetMieAbsorptionScale(0.00035f);
		Atmosphere->SetMieAnisotropy(0.76f);
		Atmosphere->SetMultiScatteringFactor(1.05f);
		Atmosphere->SetAerialPespectiveViewDistanceScale(1.12f);
		Atmosphere->SetAerialPerspectiveStartDepth(0.14f);
		// Luminous azure sky dome drives crisp sky-to-ground clear-coat & glass reflections.
		Atmosphere->SetSkyLuminanceFactor(FLinearColor(1.58f, 1.80f, 2.15f));
	}

	if (SkyLight)
	{
		SkyLight->SetMobility(EComponentMobility::Movable);
		SkyLight->SetRealTimeCapture(true);
		// Balanced against the 12.8 lux sun so shaded pit/track areas read as natural
		// open-sky afternoon shade rather than crushed dark blue.
		SkyLight->SetIntensity(1.32f);
		SkyLight->SetLightColor(FLinearColor(0.97f, 0.99f, 1.03f));
		SkyLight->bLowerHemisphereIsBlack = true;
		SkyLight->SetLowerHemisphereColor(FLinearColor(0.032f, 0.035f, 0.040f));
		SkyLight->bCloudAmbientOcclusion = true;
		SkyLight->CloudAmbientOcclusionStrength = 0.45f;
	}

	if (Fog)
	{
		// Aerial perspective haze starts beyond 135 m so foreground track and car stay punchy
		// while distant grandstands, trees, and hills pick up natural alpine depth.
		Fog->SetFogDensity(0.0068f);
		Fog->SetFogHeightFalloff(0.22f);
		Fog->SetStartDistance(13500.0f);
		Fog->SetFogMaxOpacity(0.40f);
		Fog->SetFogInscatteringColor(FLinearColor(0.38f, 0.54f, 0.78f));
		Fog->SetDirectionalInscatteringExponent(7.0f);
		Fog->SetDirectionalInscatteringStartDistance(18000.0f);
		Fog->SetDirectionalInscatteringColor(FLinearColor(0.45f, 0.42f, 0.36f));
		Fog->SetVolumetricFog(true);
		Fog->SetVolumetricFogScatteringDistribution(0.55f);
		Fog->SetVolumetricFogExtinctionScale(0.75f);
	}

	if (Clouds)
	{
		Clouds->SetLayerBottomAltitude(2.8f);
		Clouds->SetLayerHeight(5.8f);
		Clouds->SetbUsePerSampleAtmosphericLightTransmittance(true);
	}
}

void FTourLookDev::ConfigureCameraPostProcess(FPostProcessSettings& PP)
{
	// Calibrated manual exposure aligned with afternoon sun/sky luminance.
	PP.bOverride_AutoExposureMethod = true;
	PP.AutoExposureMethod = AEM_Manual;
	PP.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
	PP.AutoExposureApplyPhysicalCameraExposure = false;
	PP.bOverride_AutoExposureBias = true;
	PP.AutoExposureBias = -0.26f;

	// GT7-inspired ACES filmic tone curve: grounded blacks, crisp midtone separation,
	// and smooth specular highlight rolloff on clear-coat paint and brake lamps.
	PP.bOverride_FilmSlope = true;
	PP.FilmSlope = 0.91f;
	PP.bOverride_FilmToe = true;
	PP.FilmToe = 0.54f;
	PP.bOverride_FilmShoulder = true;
	PP.FilmShoulder = 0.32f;
	PP.bOverride_FilmBlackClip = true;
	PP.FilmBlackClip = 0.0f;
	PP.bOverride_FilmWhiteClip = true;
	PP.FilmWhiteClip = 0.04f;

	// Subtle photographic grading: neutral-cool alpine shadows, natural saturation
	// (avoids neon CG turf/paint), and crisp warm afternoon highlight sheen.
	PP.bOverride_ColorSaturation = true;
	PP.ColorSaturation = FVector4(0.96f, 0.96f, 0.96f, 1.0f);
	PP.bOverride_ColorContrast = true;
	PP.ColorContrast = FVector4(1.03f, 1.03f, 1.03f, 1.0f);
	PP.bOverride_ColorGamma = true;
	PP.ColorGamma = FVector4(1.00f, 1.00f, 1.00f, 1.0f);
	PP.bOverride_ColorSaturationShadows = true;
	PP.ColorSaturationShadows = FVector4(0.96f, 0.96f, 0.96f, 1.0f);
	PP.bOverride_ColorGammaShadows = true;
	PP.ColorGammaShadows = FVector4(0.995f, 1.00f, 1.01f, 1.0f);
	PP.bOverride_ColorGainHighlights = true;
	PP.ColorGainHighlights = FVector4(1.015f, 1.005f, 0.99f, 1.0f);
	PP.bOverride_ColorCorrectionShadowsMax = true;
	PP.ColorCorrectionShadowsMax = 0.14f;
	PP.bOverride_ColorCorrectionHighlightsMin = true;
	PP.ColorCorrectionHighlightsMin = 0.55f;

	// Optical HDR bloom: bright taillights/brake lamps and clear-coat sun glints glow
	// cleanly while sunlit sky and trackside structures remain crisp.
	PP.bOverride_BloomMethod = true;
	PP.BloomMethod = BM_SOG;
	PP.bOverride_BloomIntensity = true;
	PP.BloomIntensity = 0.48f;
	PP.bOverride_BloomThreshold = true;
	PP.BloomThreshold = 1.40f;
	PP.bOverride_BloomSizeScale = true;
	PP.BloomSizeScale = 3.0f;

	// Restrained optical lens framing and micro-dispersion.
	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = 0.22f;
	PP.bOverride_SceneFringeIntensity = true;
	PP.SceneFringeIntensity = 0.12f;

	// Calibrated GT7-style velocity motion blur: streaks asphalt, curbs, barriers,
	// and spinning wheels at speed while keeping the chase-tracked car and static shots sharp.
	PP.bOverride_MotionBlurAmount = true;
	PP.MotionBlurAmount = 0.46f;
	PP.bOverride_MotionBlurMax = true;
	PP.MotionBlurMax = 4.5f;
	PP.bOverride_MotionBlurTargetFPS = true;
	PP.MotionBlurTargetFPS = 60;
	PP.bOverride_MotionBlurPerObjectSize = true;
	PP.MotionBlurPerObjectSize = 0.04f;

	// High-stability Lumen reflection and GI overrides (scalability presets clamp per tier).
	PP.bOverride_LumenReflectionQuality = true;
	PP.LumenReflectionQuality = 1.35f;
	PP.bOverride_LumenFrontLayerTranslucencyReflections = true;
	PP.LumenFrontLayerTranslucencyReflections = true;
	PP.bOverride_LumenMaxReflectionBounces = true;
	PP.LumenMaxReflectionBounces = 1;
	PP.bOverride_LumenMaxRoughnessToTraceReflections = true;
	PP.LumenMaxRoughnessToTraceReflections = 0.55f;
	PP.bOverride_LumenRayLightingMode = true;
	PP.LumenRayLightingMode = ELumenRayLightingModeOverride::HitLightingForReflections;
	PP.bOverride_LumenFinalGatherQuality = true;
	PP.LumenFinalGatherQuality = 1.25f;
	PP.bOverride_LumenSceneLightingQuality = true;
	PP.LumenSceneLightingQuality = 1.15f;
}

UDecalComponent* FTourLookDev::AttachCarGroundingShadow(AActor* CarActor)
{
	if (!CarActor || !CarActor->GetRootComponent())
	{
		return nullptr;
	}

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
	Decal->SetDecalMaterial(ContactMat);
	Decal->SortOrder = 1;
	Decal->FadeScreenSize = 0.0005f;
	Decal->RegisterComponent();

	return Decal;
}
