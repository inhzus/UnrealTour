#include "TourLookDev.h"
#include "../TourSettings.h"
#include "HAL/IConsoleManager.h"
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
	TWeakObjectPtr<UWorld> CloudWorld;

	// The stock volumetric cloud instance has very sparse cover (-0.2), so the sky
	// reads as a flat pale gradient. Re-drive its parameters at runtime on a dynamic
	// instance for a crisp, partly-cloudy Silverstone afternoon with visible cumulus
	// near the horizon and richer sky-to-ground contrast in reflections.
	void ConfigureCloudMaterial(UWorld* World)
	{
		if (!World || CloudWorld.Get() == World)
		{
			return;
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
					MID->SetScalarParameterValue(TEXT("Cloud_GlobalCoverage"), -0.10f);
					MID->SetScalarParameterValue(TEXT("Cloud_GlobalDensity"), 0.007f);
					MID->SetScalarParameterValue(TEXT("Layout_CloudGlobalScale"), 230.0f);
					MID->SetVectorParameterValue(TEXT("Cloud_AlbedoColor"), FLinearColor(0.98f, 0.985f, 1.0f, 0.6f));
					Clouds->SetMaterial(MID);
					UE_LOG(LogTemp, Display, TEXT("TOUR clouds configured material=%s coverage=-0.10 density=0.007"),
						*GetNameSafe(Base));
				}
			}
			Clouds->SetLayerBottomAltitude(1.8f);
			Clouds->SetLayerHeight(3.6f);
			Clouds->SetbUsePerSampleAtmosphericLightTransmittance(false);
			CloudWorld = World;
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
		// Crisp golden-afternoon raking angle: carves fender haunches, wing,
		// curb profiles, and asphalt grain while keeping cool shadow contrast.
		Sun->SetRelativeRotation(FRotator(-31.0f, -46.0f, 0.0f));
		Sun->SetAtmosphereSunLight(true);
		Sun->SetAtmosphereSunLightIndex(0);
		Sun->SetLightColor(FLinearColor(1.0f, 0.955f, 0.875f));
		Sun->SetIntensity(11.8f);
		// Tight solar angular diameter (1.3 deg) produces crisp contact shadows
		// at tires/curbs and naturally softening penumbrae at distance.
		Sun->SetLightSourceAngle(1.3f);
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
		Sun->CloudShadowStrength = 0.48f;
	}

	if (Atmosphere)
	{
		// Clean alpine Rayleigh scattering with restrained Mie forward scatter so
		// distant hills/trees take on crisp blue depth without washing out backlit horizons.
		Atmosphere->SetRayleighScatteringScale(0.043f);
		Atmosphere->SetRayleighExponentialDistribution(8.0f);
		Atmosphere->SetMieScatteringScale(0.0024f);
		Atmosphere->SetMieAbsorptionScale(0.00032f);
		Atmosphere->SetMieAnisotropy(0.78f);
		Atmosphere->SetMultiScatteringFactor(1.0f);
		Atmosphere->SetAerialPespectiveViewDistanceScale(1.16f);
		Atmosphere->SetAerialPerspectiveStartDepth(0.12f);
		// Rich azure dome with a luminous horizon drives clear-coat, glass and metal
		// reflections while avoiding the washed-out near-white sky of the old balance.
		Atmosphere->SetSkyLuminanceFactor(FLinearColor(0.76f, 0.88f, 1.07f));
	}

	if (SkyLight)
	{
		SkyLight->SetMobility(EComponentMobility::Movable);
		SkyLight->SetRealTimeCapture(true);
		// Default 128px real-time sky capture blurs clouds and horizon detail into
		// flat ambient. A 512px capture keeps sky/cloud/sun structure crisp in
		// Lumen hit-lighting skylight and translucent front-layer reflections.
		if (FIntProperty* ResolutionProp = FindFProperty<FIntProperty>(USkyLightComponent::StaticClass(), TEXT("CubemapResolution")))
		{
			ResolutionProp->SetPropertyValue_InContainer(SkyLight, 512);
		}
		// Stronger open-sky fill against the warm sun lifts shaded bodywork and stands
		// out of crushed black, and feeds Lumen HWRT hit-lighting skylight so paint,
		// glass and alloy pick up bright blue-sky reflections.
		SkyLight->SetIntensity(2.5f);
		SkyLight->SetLightColor(FLinearColor(0.975f, 0.99f, 1.03f));
		SkyLight->bLowerHemisphereIsBlack = true;
		SkyLight->SetLowerHemisphereColor(FLinearColor(0.065f, 0.070f, 0.080f));
		SkyLight->bCloudAmbientOcclusion = true;
		SkyLight->CloudAmbientOcclusionStrength = 0.5f;
	}

	if (Fog)
	{
		// Aerial perspective haze starts beyond 170 m via ExponentialHeightFog +
		// SkyAtmosphere; VolumetricFog's 60 m frustum voxel grid adds ~2.85 ms at 4K
		// with no local lights inside its range, so keep it disabled.
		Fog->SetFogDensity(0.0050f);
		Fog->SetFogHeightFalloff(0.20f);
		Fog->SetStartDistance(17000.0f);
		Fog->SetFogMaxOpacity(0.38f);
		Fog->SetFogInscatteringColor(FLinearColor(0.24f, 0.37f, 0.60f));
		Fog->SetDirectionalInscatteringExponent(6.0f);
		Fog->SetDirectionalInscatteringStartDistance(18000.0f);
		Fog->SetDirectionalInscatteringColor(FLinearColor(0.50f, 0.46f, 0.38f));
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
	PP.AutoExposureBias = -0.16f;

	// GT7-inspired ACES filmic tone curve: grounded blacks, crisp midtone separation,
	// and smooth specular highlight rolloff on clear-coat paint and brake lamps.
	PP.bOverride_FilmSlope = true;
	PP.FilmSlope = 0.93f;
	PP.bOverride_FilmToe = true;
	PP.FilmToe = 0.52f;
	PP.bOverride_FilmShoulder = true;
	PP.FilmShoulder = 0.33f;
	PP.bOverride_FilmBlackClip = true;
	PP.FilmBlackClip = 0.0f;
	PP.bOverride_FilmWhiteClip = true;
	PP.FilmWhiteClip = 0.05f;

	// Subtle photographic grading: neutral-cool alpine shadows, natural saturation
	// (avoids neon CG turf/paint), and crisp warm afternoon highlight sheen.
	PP.bOverride_ColorSaturation = true;
	PP.ColorSaturation = FVector4(1.05f, 1.05f, 1.05f, 1.0f);
	PP.bOverride_ColorContrast = true;
	PP.ColorContrast = FVector4(1.06f, 1.06f, 1.06f, 1.0f);
	PP.bOverride_ColorGamma = true;
	PP.ColorGamma = FVector4(1.00f, 1.00f, 1.00f, 1.0f);
	PP.bOverride_ColorSaturationShadows = true;
	PP.ColorSaturationShadows = FVector4(1.04f, 1.04f, 1.04f, 1.0f);
	PP.bOverride_ColorGammaShadows = true;
	PP.ColorGammaShadows = FVector4(0.985f, 1.00f, 1.015f, 1.0f);
	PP.bOverride_ColorGainHighlights = true;
	PP.ColorGainHighlights = FVector4(1.02f, 1.005f, 0.985f, 1.0f);
	PP.bOverride_ColorCorrectionShadowsMax = true;
	PP.ColorCorrectionShadowsMax = 0.16f;
	PP.bOverride_ColorCorrectionHighlightsMin = true;
	PP.ColorCorrectionHighlightsMin = 0.55f;

	// Optical HDR bloom: bright taillights/brake lamps and clear-coat sun glints glow
	// cleanly while sunlit sky and trackside structures remain crisp.
	PP.bOverride_BloomMethod = true;
	PP.BloomMethod = BM_SOG;
	PP.bOverride_BloomIntensity = true;
	PP.BloomIntensity = 0.55f;
	PP.bOverride_BloomThreshold = true;
	PP.BloomThreshold = 1.15f;
	PP.bOverride_BloomSizeScale = true;
	PP.BloomSizeScale = 3.2f;

	// Keep fine edges aligned across all colour channels.
	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = 0.16f;
	PP.bOverride_SceneFringeIntensity = true;
	PP.SceneFringeIntensity = 0.f;

	// Linear velocity blur drags rotating spokes across the tyre silhouette
	// and stationary calipers. Keep motion vectors for TSR and reflections.
	PP.bOverride_MotionBlurAmount = true;
	PP.MotionBlurAmount = 0.f;

	// High-stability Lumen reflection and GI overrides (scalability presets clamp per tier).
	PP.bOverride_ReflectionMethod = false;
	PP.bOverride_DynamicGlobalIlluminationMethod = false;
	PP.bOverride_AmbientOcclusionIntensity = false;
	PP.bOverride_LumenReflectionQuality = true;
	PP.LumenReflectionQuality = 1.0f;
	PP.bOverride_LumenFrontLayerTranslucencyReflections = true;
	PP.LumenFrontLayerTranslucencyReflections = true;
	PP.bOverride_LumenMaxReflectionBounces = true;
	PP.LumenMaxReflectionBounces = 1;
	PP.bOverride_LumenMaxRoughnessToTraceReflections = true;
	PP.LumenMaxRoughnessToTraceReflections = 0.45f;
	PP.bOverride_LumenRayLightingMode = true;
	PP.LumenRayLightingMode = ELumenRayLightingModeOverride::HitLightingForReflections;
	PP.bOverride_LumenFinalGatherQuality = true;
	PP.LumenFinalGatherQuality = 1.0f;
	PP.bOverride_LumenSceneLightingQuality = true;
	PP.LumenSceneLightingQuality = 1.0f;
	PP.bOverride_LumenAmbientOcclusionIntensity = true;
	PP.LumenAmbientOcclusionIntensity = 0.8f;
}

void FTourLookDev::ConfigureShowroomPostProcess(FPostProcessSettings& PP)
{
	ConfigureCameraPostProcess(PP);

	// Calibrated daylight + studio gallery exposure for the GT7-inspired glass-atrium
	// motorsport pavilion: luminous architectural concrete & sunlit sky backdrop with
	// rich clearcoat highlights, legible dark tires/carbon, and clean ACES rolloff.
	PP.bOverride_AutoExposureMethod = true;
	PP.AutoExposureMethod = AEM_Manual;
	PP.bOverride_AutoExposureApplyPhysicalCameraExposure = true;
	PP.AutoExposureApplyPhysicalCameraExposure = false;
	PP.bOverride_AutoExposureBias = true;
	PP.AutoExposureBias = -0.26f;

	// Photographic GT7-style ACES filmic curve: smooth highlight rolloff on bright
	// paints & sunlit sky while keeping deep metallic/carbon shadow tones crisp.
	PP.bOverride_FilmSlope = true;
	PP.FilmSlope = 0.92f;
	PP.bOverride_FilmToe = true;
	PP.FilmToe = 0.52f;
	PP.bOverride_FilmShoulder = true;
	PP.FilmShoulder = 0.34f;
	PP.bOverride_FilmWhiteClip = true;
	PP.FilmWhiteClip = 0.05f;

	// Clean photographic gallery grading: neutral daylight whites, vivid paint saturation.
	PP.bOverride_ColorSaturation = true;
	PP.ColorSaturation = FVector4(1.06f, 1.06f, 1.06f, 1.0f);
	PP.bOverride_ColorContrast = true;
	PP.ColorContrast = FVector4(1.05f, 1.05f, 1.05f, 1.0f);
	PP.bOverride_ColorGammaShadows = true;
	PP.ColorGammaShadows = FVector4(0.995f, 1.00f, 1.01f, 1.0f);
	PP.bOverride_ColorGainHighlights = true;
	PP.ColorGainHighlights = FVector4(1.015f, 1.005f, 0.99f, 1.0f);

	// Subtle optical bloom on linear softbox reflections, headlamps, and sunlit edges.
	PP.bOverride_BloomIntensity = true;
	PP.BloomIntensity = 0.28f;
	PP.bOverride_BloomThreshold = true;
	PP.BloomThreshold = 1.65f;
	PP.bOverride_BloomSizeScale = true;
	PP.BloomSizeScale = 2.6f;

	// Gentle photographic vignette focusing the eye cleanly on the vehicle.
	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = 0.22f;

	// Gentle 70mm telephoto Depth-of-Field: keeps the entire car tack-sharp while
	// softly melting the 16 m distant atrium colonnade & sunlit sky into creamy bokeh.
	PP.bOverride_DepthOfFieldFstop = true;
	PP.DepthOfFieldFstop = 2.8f;
	PP.bOverride_DepthOfFieldSensorWidth = true;
	PP.DepthOfFieldSensorWidth = 36.f;
	PP.bOverride_DepthOfFieldFocalDistance = true;
	PP.DepthOfFieldFocalDistance = 980.f;

	// High-precision Lumen reflections & GI for clear-coat paint, glass, and satin concrete floor.
	PP.bOverride_LumenReflectionQuality = true;
	PP.LumenReflectionQuality = 1.75f;
	PP.bOverride_LumenMaxRoughnessToTraceReflections = true;
	PP.LumenMaxRoughnessToTraceReflections = 0.65f;
	PP.bOverride_LumenMaxReflectionBounces = true;
	PP.LumenMaxReflectionBounces = 2;
	PP.bOverride_LumenRayLightingMode = true;
	PP.LumenRayLightingMode = ELumenRayLightingModeOverride::HitLightingForReflections;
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
	Decal->SetDecalMaterial(ContactMat);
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
	for (TActorIterator<AActor> It(World); It; ++It)
	{
		if (UVolumetricCloudComponent* Clouds = It->FindComponentByClass<UVolumetricCloudComponent>())
		{
			Clouds->SetVisibility(bVisible, true);
		}
	}
}

void FTourLookDev::ApplyUpscaling(const TourSettings::FUpscaling& Options)
{
	using TourSettings::EUpscaler;
	if (GUsingNullRHI || !FApp::IsGame()) return;
	const bool bRequested = Options.Mode == EUpscaler::DlssQuality || Options.Mode == EUpscaler::DlssBalanced;
	float Scale = Options.Mode == EUpscaler::TsrQuality ? 75.f : Options.Mode == EUpscaler::TsrBalanced ? 67.f : 100.f;
	bool bDlss = false, bRR = false, bReflex = false;
	int32 Multiplier = 0;
#if TOUR_WITH_NVIDIA
	const UDLSSMode Mode = Options.Mode == EUpscaler::DlssBalanced ? UDLSSMode::Balanced : UDLSSMode::Quality;
	bool bSupported = false, bFixed = false;
	float MinScale, MaxScale, DeprecatedSharpness;
	// Only Auto uses the output resolution. Ask NGX for the named mode's scale.
	if (bRequested)
		UDLSSLibrary::GetDLSSModeInformation(Mode, FVector2D::ZeroVector, bSupported, Scale,
			bFixed, MinScale, MaxScale, DeprecatedSharpness);
	if (bSupported && Scale > 0.f)
	{
		IConsoleManager::Get().FindConsoleVariable(TEXT("r.NGX.DLSS.Preset"))->Set(13, ECVF_SetByCode);
		UDLSSLibrary::EnableDLSS(true);
		bDlss = UDLSSLibrary::IsDLSSEnabled();
		if (bDlss && Options.bRayReconstruction && UDLSSLibrary::IsRayTracingAvailable() && UDLSSLibrary::IsDLSSRRSupported())
		{
			UDLSSLibrary::EnableDLSSRR(true);
			bRR = UDLSSLibrary::IsDLSSRREnabled();
		}
	}
	// UE bypasses Reflex's max tick rate handler with fixed time. Streamline
	// would assert eFailReflexNotDetectedAtRuntime after ~200 presents.
	const bool bPresent = !FParse::Param(FCommandLine::Get(), TEXT("RenderOffscreen")) &&
		!FApp::IsBenchmarking() && !FApp::UseFixedTimeStep();
	if (bPresent && (Options.bReflex || Options.FrameGeneration) && UStreamlineLibraryReflex::IsReflexSupported())
	{
		UStreamlineLibraryReflex::SetReflexMode(EStreamlineReflexMode::Enabled);
		bReflex = UStreamlineLibraryReflex::GetReflexMode() != EStreamlineReflexMode::Off;
	}
	if (bPresent && bReflex && Options.FrameGeneration && UStreamlineLibraryDLSSG::IsDLSSGSupported())
	{
		const auto FG = Options.FrameGeneration == 4 ? EStreamlineDLSSGMode::On4X :
			Options.FrameGeneration == 3 ? EStreamlineDLSSGMode::On3X : EStreamlineDLSSGMode::On2X;
		if (UStreamlineLibraryDLSSG::IsDLSSGModeSupported(FG))
		{
			UStreamlineLibraryDLSSG::SetDLSSGMode(FG);
			if (UStreamlineLibraryDLSSG::GetDLSSGMode() == FG) Multiplier = Options.FrameGeneration;
		}
	}
#endif
	if (bRequested && !bDlss) Scale = 100.f;
	if (Options.Mode != EUpscaler::Native)
		IConsoleManager::Get().FindConsoleVariable(TEXT("r.ScreenPercentage"))->Set(Scale, ECVF_SetByCode);
	UE_LOG(LogTemp, Display, TEXT("TOUR upscaler=%s scale=%.2f RR=%d Reflex=%d FG=%d"),
		bDlss ? TEXT("DLSS") : TEXT("TSR"), Scale, bRR, bReflex, Multiplier);
}
