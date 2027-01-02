#include "TourLookDev.h"
#include "TourRadiometry.h"
#include "TourVramBudget.h"
#include "../TourSettings.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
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
#include "Components/StaticMeshComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/Scene.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "UObject/UnrealType.h"

namespace
{
	TWeakObjectPtr<UVolumetricCloudComponent> ConfiguredClouds;
	TWeakObjectPtr<UMaterialInstanceDynamic> ConfiguredCloudMID;
	TWeakObjectPtr<UMaterialInstanceDynamic> ConfiguredStormCloudMID;
	bool GActiveStormStratusCloudMat = false;
	TWeakObjectPtr<UStaticMeshComponent> ConfiguredCirrusDome;
	TWeakObjectPtr<UMaterialInstanceDynamic> ConfiguredCirrusMID;
	TourAtmosphere::FTourResolvedAtmosphere GActiveAtmosphere;
	float GActiveSolarElevationDeg = 48.0f;
	bool GActiveCloudsVisible = true;
	bool GShowroomHeroRenderingActive = false;
	TourTrackRegistry::ETourCircuitId GActiveCircuitId = TourTrackRegistry::ETourCircuitId::SilverstoneGP;

	UVolumetricCloudComponent* FindWorldCloudComponent(UWorld* World)
	{
		if (!World)
		{
			return nullptr;
		}
		if (UVolumetricCloudComponent* Existing = ConfiguredClouds.Get())
		{
			if (Existing->GetWorld() == World && IsValid(Existing) && !Existing->IsBeingDestroyed())
			{
				return Existing;
			}
		}
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			if (UVolumetricCloudComponent* Clouds = It->FindComponentByClass<UVolumetricCloudComponent>())
			{
				return Clouds;
			}
		}
		return nullptr;
	}

	// Creates or reuses a cached UMaterialInstanceDynamic on Visuals 3.0 custom 2-layer
	// /Game/Rendering/Clouds/M_TourVolumetricClouds (falling back cleanly to engine stock
	// m_SimpleVolumetricCloud_Inst if absent) and drives coverage, density, cirrus veil,
	// wind advection (frozen on RenderStability), and Epic/Ultra per-sample transmittance.
	bool ApplyCloudRecipe(UWorld* World, UVolumetricCloudComponent* ExplicitClouds,
		const TourLookDev::FTourAtmosphereRecipe& Recipe, bool bCloudsVisible, bool bRecaptureSky,
		TourSettings::EQualityPreset Quality = TourSettings::EQualityPreset::Epic)
	{
		UVolumetricCloudComponent* Clouds = ExplicitClouds ? ExplicitClouds : FindWorldCloudComponent(World);
		if (!Clouds)
		{
			return false;
		}

		static const TCHAR* CustomCloudMatPath = TEXT("/Game/Rendering/Clouds/M_TourVolumetricClouds.M_TourVolumetricClouds");
		static const TCHAR* StormStratusMatPath = TEXT("/Game/Rendering/Clouds/M_TourStormStratus.M_TourStormStratus");
		static const TCHAR* FallbackCloudMatPath = TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst.m_SimpleVolumetricCloud_Inst");

		// Contender A: Swap cleanly to dedicated M_TourStormStratus for Overcast / LightRain / HeavyRain
		// while keeping M_TourVolumetricClouds & M_TourSkyCirrus 100% bit-identical for Clear & Cloudy.
		const bool bWantStormStratus = (Recipe.TargetSkyCoverageFrac >= 0.80f);
		TWeakObjectPtr<UMaterialInstanceDynamic>& TargetCache = bWantStormStratus ? ConfiguredStormCloudMID : ConfiguredCloudMID;
		const TCHAR* PrimaryPath = bWantStormStratus ? StormStratusMatPath : CustomCloudMatPath;

		UMaterialInstanceDynamic* MID = nullptr;
		if (ConfiguredClouds.Get() == Clouds && IsValid(TargetCache.Get()))
		{
			MID = TargetCache.Get();
			if (Clouds->GetMaterial() != MID)
			{
				Clouds->SetMaterial(MID);
			}
		}
		else
		{
			UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, PrimaryPath);
			if (!Base && bWantStormStratus)
			{
				Base = LoadObject<UMaterialInterface>(nullptr, CustomCloudMatPath);
			}
			if (!Base)
			{
				Base = Clouds->GetMaterial();
			}
			if (!Base)
			{
				Base = LoadObject<UMaterialInterface>(nullptr, FallbackCloudMatPath);
			}
			if (Base)
			{
				MID = Cast<UMaterialInstanceDynamic>(Base);
				if (!MID)
				{
					MID = UMaterialInstanceDynamic::Create(Base, Clouds);
				}
				if (MID)
				{
					Clouds->SetMaterial(MID);
					UE_LOG(LogTemp, Display, TEXT("TOUR clouds configured material=%s stormStratus=%d coverage=%.2f density=%.3f cirrus=%.2f"),
						*GetNameSafe(Base), bWantStormStratus ? 1 : 0, Recipe.CloudGlobalCoverageBias, Recipe.CloudGlobalDensity, Recipe.CloudCirrusCoverage);
				}
			}
			ConfiguredClouds = Clouds;
			TargetCache = MID;
		}
		GActiveStormStratusCloudMat = bWantStormStratus;

		const bool bUsingCustom2Layer = MID && MID->Parent && (
			MID->Parent->GetPathName().Contains(TEXT("M_TourVolumetricClouds"))
			|| MID->Parent->GetPathName().Contains(TEXT("M_TourStormStratus")));
		const TCHAR* CmdLine = FCommandLine::Get();
		const bool bFreezeWind = CmdLine && (FParse::Param(CmdLine, TEXT("TourStability")) || FParse::Param(CmdLine, TEXT("TourSequence")));

		if (MID)
		{
			MID->SetScalarParameterValue(TEXT("Cloud_GlobalCoverage"), Recipe.CloudGlobalCoverageBias);
			MID->SetScalarParameterValue(TEXT("Cloud_GlobalDensity"), Recipe.CloudGlobalDensity);
			MID->SetScalarParameterValue(TEXT("Layout_CloudGlobalScale"), Recipe.CloudGlobalScale);
			MID->SetVectorParameterValue(TEXT("Cloud_AlbedoColor"), Recipe.CloudAlbedoColor);
			if (bUsingCustom2Layer)
			{
				MID->SetScalarParameterValue(TEXT("CirrusCoverage"), Recipe.CloudCirrusCoverage);
				MID->SetScalarParameterValue(TEXT("WindAdvectScale"), bFreezeWind ? 0.0f : 1.0f);
			}
		}

		// P0-2B: Always run VolumetricCloud in its compact Cumulus slab (2.6 km Clear, 3.4-3.8 km Cloudy,
		// 3.8 km LightRain, 4.0 km HeavyRain) now that high-altitude Cirrus is decoupled onto M_TourSkyCirrus,
		// nearly tripling Clear-weather vertical raymarch density without increasing sample budgets.
		Clouds->SetLayerBottomAltitude(Recipe.CloudLayerBottomKm);
		Clouds->SetLayerHeight(Recipe.CloudLayerHeightKm);
		Clouds->SetTracingMaxDistance(Recipe.CloudTracingMaxDistanceKm);

		// Sync decoupled Tier-2 Cirrus Sky-Dome MID (0 coverage when clouds hidden or storm overcast).
		if (World)
		{
			UStaticMeshComponent* CirrusDome = ConfiguredCirrusDome.Get();
			if (!CirrusDome || CirrusDome->GetWorld() != World || !IsValid(CirrusDome) || CirrusDome->IsBeingDestroyed())
			{
				CirrusDome = nullptr;
				for (TActorIterator<AActor> It(World); It; ++It)
				{
					TInlineComponentArray<UStaticMeshComponent*> Meshes;
					It->GetComponents<UStaticMeshComponent>(Meshes);
					for (UStaticMeshComponent* SMC : Meshes)
					{
						if (SMC && SMC->ComponentHasTag(FName(TEXT("TourSkyCirrusDome"))))
						{
							CirrusDome = SMC;
							break;
						}
					}
					if (CirrusDome) break;
				}
				ConfiguredCirrusDome = CirrusDome;
				ConfiguredCirrusMID = nullptr;
			}
			if (CirrusDome)
			{
				UMaterialInstanceDynamic* CirrusMID = ConfiguredCirrusMID.Get();
				if (!IsValid(CirrusMID) || CirrusDome->GetMaterial(0) != CirrusMID)
				{
					UMaterialInterface* BaseCirrus = LoadObject<UMaterialInterface>(
						nullptr, TEXT("/Game/Rendering/Clouds/M_TourSkyCirrus.M_TourSkyCirrus"));
					if (!BaseCirrus) BaseCirrus = CirrusDome->GetMaterial(0);
					if (BaseCirrus)
					{
						CirrusMID = Cast<UMaterialInstanceDynamic>(BaseCirrus);
						if (!CirrusMID) CirrusMID = UMaterialInstanceDynamic::Create(BaseCirrus, CirrusDome);
						if (CirrusMID) CirrusDome->SetMaterial(0, CirrusMID);
					}
					ConfiguredCirrusMID = CirrusMID;
				}
				if (CirrusMID)
				{
					const float EffCirrus = (bCloudsVisible && !bWantStormStratus) ? Recipe.CloudCirrusCoverage : 0.0f;
					CirrusMID->SetScalarParameterValue(TEXT("CirrusCoverage"), EffCirrus);
					CirrusMID->SetScalarParameterValue(TEXT("WindAdvectScale"), bFreezeWind ? 0.0f : 1.0f);
					CirrusMID->SetVectorParameterValue(TEXT("CirrusTint"), Recipe.CloudAlbedoColor);
				}
			}
		}

		// Visuals 3.0 Wave 1: Enable per-sample atmospheric light transmittance on Epic/Ultra when
		// cloud coverage < 85% (authentic Dusk/Morning warm-rim & cool-underbelly), cleanly falling
		// back to false on Low/Medium or >=85% Overcast/HeavyRain to prevent 4K raymarch spikes.
		bool bAllowPerSampleTrans = bCloudsVisible && (Recipe.TargetSkyCoverageFrac < 0.85f);
		if (Quality == TourSettings::EQualityPreset::Low || Quality == TourSettings::EQualityPreset::Medium)
		{
			bAllowPerSampleTrans = false;
		}
		else if (Quality == TourSettings::EQualityPreset::EngineDefault)
		{
			if (const IConsoleVariable* SgEffects = IConsoleManager::Get().FindConsoleVariable(TEXT("sg.EffectsQuality")))
			{
				if (SgEffects->GetInt() < 3)
				{
					bAllowPerSampleTrans = false;
				}
			}
		}
		Clouds->SetbUsePerSampleAtmosphericLightTransmittance(bAllowPerSampleTrans);
		if (Clouds->IsVisible() != bCloudsVisible)
		{
			Clouds->SetVisibility(bCloudsVisible, true);
		}

		if (bRecaptureSky && World && World->HasBegunPlay())
		{
			FTourLookDev::RecaptureSkyLight(World);
		}
		return true;
	}

	// Legacy helper used by ConfigureWorldAtmosphere / AttachCarGroundingShadow:
	// initializes the cloud MID once from the active atmosphere recipe without overwriting
	// an already-configured live ToD/weather cloud state.
	void ConfigureCloudMaterial(UWorld* World)
	{
		if (!World)
		{
			return;
		}
		if (UVolumetricCloudComponent* Existing = ConfiguredClouds.Get())
		{
			if (Existing->GetWorld() == World && IsValid(Existing) && !Existing->IsBeingDestroyed()
				&& IsValid(ConfiguredCloudMID.Get()) && Existing->GetMaterial() == ConfiguredCloudMID.Get())
			{
				return;
			}
		}
		const TourLookDev::FTourAtmosphereRecipe Recipe =
			FTourLookDev::BuildAtmosphereRecipe(GActiveCircuitId, GActiveAtmosphere, GActiveCloudsVisible);
		ApplyCloudRecipe(World, nullptr, Recipe, GActiveCloudsVisible, /*bRecaptureSky=*/true);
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
		Sun->CloudShadowOnSurfaceStrength = 0.0f;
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
		SkyLight->SetLightColor(FLinearColor(0.94f, 0.99f, 1.08f));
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
		SkyLight->SetLightColor(FLinearColor(0.94f, 0.99f, 1.08f));
		if (World && World->HasBegunPlay() && SkyLight->IsRegistered() && !SkyLight->IsRealTimeCaptureEnabled())
		{
			SkyLight->RecaptureSky();
		}
	}
}

TourLookDev::FTourAtmosphereRecipe FTourLookDev::LerpAtmosphereRecipe(
	const TourLookDev::FTourAtmosphereRecipe& A,
	const TourLookDev::FTourAtmosphereRecipe& B,
	float Alpha)
{
	const float T = FMath::IsFinite(Alpha) ? FMath::Clamp(Alpha, 0.0f, 1.0f) : 0.0f;
	if (T <= 1.e-6f) return A;
	if (T >= 1.0f - 1.e-6f) return B;

	TourLookDev::FTourAtmosphereRecipe R;
	R.SunPitchDeg               = FMath::Lerp(A.SunPitchDeg, B.SunPitchDeg, T);
	R.SunYawDeg                 = A.SunYawDeg + FMath::FindDeltaAngleDegrees(A.SunYawDeg, B.SunYawDeg) * T;
	R.SunIntensityLux           = FMath::Lerp(A.SunIntensityLux, B.SunIntensityLux, T);
	R.PhysicalSunIlluminanceLux = FMath::Lerp(A.PhysicalSunIlluminanceLux, B.PhysicalSunIlluminanceLux, T);
	R.PhysicalSkyIlluminanceLux = FMath::Lerp(A.PhysicalSkyIlluminanceLux, B.PhysicalSkyIlluminanceLux, T);
	R.PhysicalTargetEV100       = FMath::Lerp(A.PhysicalTargetEV100, B.PhysicalTargetEV100, T);
	R.SunColor                  = FMath::Lerp(A.SunColor, B.SunColor, T);
	R.SunSourceAngleDeg         = FMath::Lerp(A.SunSourceAngleDeg, B.SunSourceAngleDeg, T);
	R.CloudShadowStrength       = FMath::Lerp(A.CloudShadowStrength, B.CloudShadowStrength, T);

	R.RayleighScale             = FMath::Lerp(A.RayleighScale, B.RayleighScale, T);
	R.MieScatteringScale        = FMath::Lerp(A.MieScatteringScale, B.MieScatteringScale, T);
	R.MieAbsorptionScale        = FMath::Lerp(A.MieAbsorptionScale, B.MieAbsorptionScale, T);
	R.MieAnisotropy             = FMath::Lerp(A.MieAnisotropy, B.MieAnisotropy, T);
	R.MultiScatteringFactor     = FMath::Lerp(A.MultiScatteringFactor, B.MultiScatteringFactor, T);
	R.SkyLuminanceFactor        = FMath::Lerp(A.SkyLuminanceFactor, B.SkyLuminanceFactor, T);
	R.AerialStartDepthKm        = FMath::Lerp(A.AerialStartDepthKm, B.AerialStartDepthKm, T);
	R.AerialViewDistanceScale   = FMath::Lerp(A.AerialViewDistanceScale, B.AerialViewDistanceScale, T);
	R.StormSkyAtmosBlend        = FMath::Lerp(A.StormSkyAtmosBlend, B.StormSkyAtmosBlend, T);
	R.StormRayleighColor        = FMath::Lerp(A.StormRayleighColor, B.StormRayleighColor, T);
	R.StormMieColor             = FMath::Lerp(A.StormMieColor, B.StormMieColor, T);
	R.StormMieExpDist           = FMath::Lerp(A.StormMieExpDist, B.StormMieExpDist, T);

	R.SkyLightIntensity         = FMath::Lerp(A.SkyLightIntensity, B.SkyLightIntensity, T);
	R.SkyLightColor             = FMath::Lerp(A.SkyLightColor, B.SkyLightColor, T);
	R.LowerHemisphereColor      = FMath::Lerp(A.LowerHemisphereColor, B.LowerHemisphereColor, T);
	R.CloudAOStrength           = FMath::Lerp(A.CloudAOStrength, B.CloudAOStrength, T);

	R.FogDensity                = FMath::Lerp(A.FogDensity, B.FogDensity, T);
	R.FogHeightFalloff          = FMath::Lerp(A.FogHeightFalloff, B.FogHeightFalloff, T);
	R.FogStartDistanceCm        = FMath::Lerp(A.FogStartDistanceCm, B.FogStartDistanceCm, T);
	R.FogMaxOpacity             = FMath::Lerp(A.FogMaxOpacity, B.FogMaxOpacity, T);
	R.SecondFogDensity          = FMath::Lerp(A.SecondFogDensity, B.SecondFogDensity, T);
	R.SecondFogHeightFalloff    = FMath::Lerp(A.SecondFogHeightFalloff, B.SecondFogHeightFalloff, T);
	R.SecondFogHeightOffsetCm   = FMath::Lerp(A.SecondFogHeightOffsetCm, B.SecondFogHeightOffsetCm, T);

	R.TargetSkyCoverageFrac     = FMath::Lerp(A.TargetSkyCoverageFrac, B.TargetSkyCoverageFrac, T);
	R.CloudGlobalCoverageBias   = FMath::Lerp(A.CloudGlobalCoverageBias, B.CloudGlobalCoverageBias, T);
	R.CloudGlobalDensity        = FMath::Lerp(A.CloudGlobalDensity, B.CloudGlobalDensity, T);
	R.CloudGlobalScale          = FMath::Lerp(A.CloudGlobalScale, B.CloudGlobalScale, T);
	R.CloudCirrusCoverage       = FMath::Lerp(A.CloudCirrusCoverage, B.CloudCirrusCoverage, T);
	R.CloudAlbedoColor          = FMath::Lerp(A.CloudAlbedoColor, B.CloudAlbedoColor, T);
	R.CloudLayerBottomKm        = FMath::Lerp(A.CloudLayerBottomKm, B.CloudLayerBottomKm, T);
	R.CloudLayerHeightKm        = FMath::Lerp(A.CloudLayerHeightKm, B.CloudLayerHeightKm, T);
	R.CloudTracingMaxDistanceKm = FMath::Lerp(A.CloudTracingMaxDistanceKm, B.CloudTracingMaxDistanceKm, T);

	R.OnTrackExposureBiasDelta  = FMath::Lerp(A.OnTrackExposureBiasDelta, B.OnTrackExposureBiasDelta, T);
	R.ShowroomExposureBiasDelta = FMath::Lerp(A.ShowroomExposureBiasDelta, B.ShowroomExposureBiasDelta, T);
	R.ShowcaseExposureBiasDelta = FMath::Lerp(A.ShowcaseExposureBiasDelta, B.ShowcaseExposureBiasDelta, T);
	R.OnTrackAutoExposureMinBrightness = FMath::Lerp(A.OnTrackAutoExposureMinBrightness, B.OnTrackAutoExposureMinBrightness, T);
	R.OnTrackFilmToe            = FMath::Lerp(A.OnTrackFilmToe, B.OnTrackFilmToe, T);
	R.OnTrackBloomThreshold     = FMath::Lerp(A.OnTrackBloomThreshold, B.OnTrackBloomThreshold, T);
	R.OnTrackBloomIntensity     = FMath::Lerp(A.OnTrackBloomIntensity, B.OnTrackBloomIntensity, T);
	R.OnTrackBloomSizeScale     = FMath::Lerp(A.OnTrackBloomSizeScale, B.OnTrackBloomSizeScale, T);
	R.LocalExposureHighlightContrast = FMath::Lerp(A.LocalExposureHighlightContrast, B.LocalExposureHighlightContrast, T);
	R.LocalExposureShadowContrast = FMath::Lerp(A.LocalExposureShadowContrast, B.LocalExposureShadowContrast, T);
	R.HighlightGainTint         = FMath::Lerp(A.HighlightGainTint, B.HighlightGainTint, T);
	R.ShadowGammaTint           = FMath::Lerp(A.ShadowGammaTint, B.ShadowGammaTint, T);
	R.SaturationScale           = FMath::Lerp(A.SaturationScale, B.SaturationScale, T);
	R.ContrastScale             = FMath::Lerp(A.ContrastScale, B.ContrastScale, T);

	R.AmbientTempC              = FMath::Lerp(A.AmbientTempC, B.AmbientTempC, T);
	R.TrackTempC                = FMath::Lerp(A.TrackTempC, B.TrackTempC, T);
	return R;
}

TourLookDev::FTourAtmosphereRecipe FTourLookDev::BuildAtmosphereRecipe(
	TourTrackRegistry::ETourCircuitId CircuitId,
	const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
	bool bCloudsVisible)
{
	const TourAtmosphere::ETourResolvedWeatherState State =
		TourAtmosphere::ResolveInitialWeatherState(ResolvedAtmos.Weather);
	if (ResolvedAtmos.bUseCustomSolarArc)
	{
		return BuildAtmosphereRecipeForSolarArc(
			CircuitId, ResolvedAtmos.SolarElevationDeg, ResolvedAtmos.SolarAzimuthDeg, State, bCloudsVisible);
	}
	return BuildAtmosphereRecipeForState(CircuitId, ResolvedAtmos.TimeOfDay, State, bCloudsVisible);
}

TourLookDev::FTourAtmosphereRecipe FTourLookDev::BuildAtmosphereRecipeForSolarArc(
	TourTrackRegistry::ETourCircuitId CircuitId,
	float SolarElevationDeg,
	float SolarAzimuthDeg,
	TourAtmosphere::ETourResolvedWeatherState WeatherState,
	bool bCloudsVisible)
{
	using TourAtmosphere::ETourResolvedTimeOfDay;
	const float Elev = FMath::Clamp(SolarElevationDeg, -4.0f, 85.0f);
	const ETourResolvedTimeOfDay AnchorTod = (Elev <= 12.5f)
		? ETourResolvedTimeOfDay::Dusk
		: ((Elev <= 26.0f) ? ETourResolvedTimeOfDay::Morning : ETourResolvedTimeOfDay::Noon);
	TourLookDev::FTourAtmosphereRecipe R = BuildAtmosphereRecipeForState(CircuitId, AnchorTod, WeatherState, bCloudsVisible);

	const TourTrackRegistry::FAtmospherePreset& P = TourTrackRegistry::ById(CircuitId).Atmosphere;
	float CloudTrans = TourRadiometry::ClearCloudTransmittance;
	switch (WeatherState)
	{
	case TourAtmosphere::ETourResolvedWeatherState::Cloudy:    CloudTrans = TourRadiometry::CloudyCloudTransmittance; break;
	case TourAtmosphere::ETourResolvedWeatherState::Overcast:  CloudTrans = TourRadiometry::OvercastCloudTransmittance; break;
	case TourAtmosphere::ETourResolvedWeatherState::LightRain: CloudTrans = TourRadiometry::LightRainCloudTransmittance; break;
	case TourAtmosphere::ETourResolvedWeatherState::HeavyRain: CloudTrans = TourRadiometry::HeavyRainCloudTransmittance; break;
	default: break;
	}
	if (!bCloudsVisible && WeatherState != TourAtmosphere::ETourResolvedWeatherState::Clear)
	{
		CloudTrans *= (WeatherState == TourAtmosphere::ETourResolvedWeatherState::Cloudy) ? 0.82f : 0.44f;
	}

	R.SunPitchDeg = -Elev;
	R.SunYawDeg = FMath::UnwindDegrees(SolarAzimuthDeg);
	R.PhysicalSunIlluminanceLux = TourRadiometry::ComputeDirectSolarIlluminanceLux(Elev, P.AtmosphericTurbidity, CloudTrans);
	R.PhysicalSkyIlluminanceLux = TourRadiometry::ComputeDiffuseSkyIlluminanceLux(Elev, R.TargetSkyCoverageFrac);
	R.PhysicalTargetEV100 = TourRadiometry::ComputeIncidentEV100(R.PhysicalSunIlluminanceLux, R.PhysicalSkyIlluminanceLux, Elev);
	R.SunIntensityLux = FMath::Max(TourRadiometry::ComputeAtmosphereSunEngineLux(Elev, P.AtmosphericTurbidity, CloudTrans), 0.15f);
	R.SunColor = TourRadiometry::ComputeSolarChromaticity(Elev, CloudTrans);
	R.LowerHemisphereColor = TourRadiometry::ComputeGroundBounceColor(P.PhysicalGroundAlbedo, Elev, R.TargetSkyCoverageFrac);
	if (Elev <= 12.5f)
	{
		R.LocalExposureShadowContrast = TourRadiometry::DuskLocalExposureShadowContrast;
	}
	return R;
}

TourLookDev::FTourAtmosphereRecipe FTourLookDev::BuildAtmosphereRecipeForState(
	TourTrackRegistry::ETourCircuitId CircuitId,
	TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
	TourAtmosphere::ETourResolvedWeatherState WeatherState,
	bool bCloudsVisible)
{
	using TourAtmosphere::ETourResolvedTimeOfDay;
	using TourAtmosphere::ETourResolvedWeatherState;

	const TourTrackRegistry::FAtmospherePreset& P = TourTrackRegistry::ById(CircuitId).Atmosphere;
	const float MieCircuitRatio = P.BaseMieScatteringScale / 0.0018f;
	const auto ScaleLowerHemisphere = [&P](const FLinearColor& NeutralTint) -> FLinearColor
	{
		if (!P.bOverrideLowerHemisphereTint)
		{
			return NeutralTint;
		}
		// Scale relative to neutral Noon lower-hemisphere baseline (0.16, 0.15, 0.135)
		// so circuits with woodland/parkland bounce overrides (e.g. Monza GP) retain
		// their warm-green fill while preserving ToD/Weather physical ratios.
		return FLinearColor(
			NeutralTint.R * (P.LowerHemisphereTint.R / 0.16f),
			NeutralTint.G * (P.LowerHemisphereTint.G / 0.15f),
			NeutralTint.B * (P.LowerHemisphereTint.B / 0.135f));
	};

	TourLookDev::FTourAtmosphereRecipe R;
	R.AerialStartDepthKm = P.BaseAerialStartDepthKm;
	R.AerialViewDistanceScale = P.BaseAerialViewDistanceScale;
	R.FogHeightFalloff = P.FogHeightFalloff;

	// --- 1. Authentic per-circuit & time-of-day solar/scattering base ---
	float BaseSunLux = P.NoonSunIntensityLux;
	const float CircuitSkyScale = P.BaseSkyLightIntensity / 1.50f;
	auto ResolveSafeSkyLightIntensity = [CircuitSkyScale](
		ETourResolvedTimeOfDay Tod,
		ETourResolvedWeatherState Wx) -> float
	{
		// Item 553 Option 3A: Physically bounded 3 TimeOfDay x 5 Weather SkyLight table.
		// Keeps Noon+Clear 100% bit-identical (1.50) while eliminating chalk-white trackside
		// walls/grandstands brighter than the sunset sky in Dusk Clear/Cloudy/Overcast and
		// hot Morning Overcast/Rain ambient washout. Strictly monotonic Clear < Cloudy < Overcast < LightRain < HeavyRain.
		float TableBase = 1.50f;
		switch (Tod)
		{
		case ETourResolvedTimeOfDay::Morning:
			switch (Wx)
			{
			case ETourResolvedWeatherState::Clear:     TableBase = 1.45f; break;
			case ETourResolvedWeatherState::Cloudy:    TableBase = 1.85f; break;
			case ETourResolvedWeatherState::Overcast:  TableBase = 1.98f; break;
			case ETourResolvedWeatherState::LightRain: TableBase = 2.12f; break;
			case ETourResolvedWeatherState::HeavyRain: TableBase = 2.28f; break;
			default:                                   TableBase = 1.45f; break;
			}
			break;

		case ETourResolvedTimeOfDay::Dusk:
			switch (Wx)
			{
			case ETourResolvedWeatherState::Clear:     TableBase = 1.42f; break;
			case ETourResolvedWeatherState::Cloudy:    TableBase = 1.65f; break;
			case ETourResolvedWeatherState::Overcast:  TableBase = 1.95f; break;
			case ETourResolvedWeatherState::LightRain: TableBase = 2.12f; break;
			case ETourResolvedWeatherState::HeavyRain: TableBase = 2.26f; break; // stays inside [2.25, 2.60] contract
			default:                                   TableBase = 1.42f; break;
			}
			break;

		case ETourResolvedTimeOfDay::Noon:
		default:
			switch (Wx)
			{
			// Hybrid P0-1 (Contender B): Lower Clear Noon SkyLight fill (1.50 -> 1.18) for GT7 sun-to-sky shadow contrast.
			case ETourResolvedWeatherState::Clear:     TableBase = 1.18f; break;
			case ETourResolvedWeatherState::Cloudy:    TableBase = 1.65f; break;
			case ETourResolvedWeatherState::Overcast:  TableBase = 1.88f; break;
			case ETourResolvedWeatherState::LightRain: TableBase = 1.96f; break;
			case ETourResolvedWeatherState::HeavyRain: TableBase = 2.02f; break; // balanced against luminous M_TourStormStratus sky for punchy sky-to-road contrast
			default:                                   TableBase = 1.18f; break;
			}
			break;
		}
		return TableBase * CircuitSkyScale;
	};
	switch (TimeOfDay)
	{
	case ETourResolvedTimeOfDay::Morning:
		R.SunPitchDeg = P.MorningSunPitchDeg;
		R.SunYawDeg = P.MorningSunYawDeg;
		BaseSunLux = TourRadiometry::ComputeAtmosphereSunEngineLux(FMath::Abs(R.SunPitchDeg), P.AtmosphericTurbidity, TourRadiometry::ClearCloudTransmittance);
		R.SunColor = P.bOverrideMorningTints ? P.MorningSunTint : FLinearColor(1.0f, 0.92f, 0.81f);
		R.LocalExposureHighlightContrast = TourRadiometry::OnTrackLocalExposureHighlightContrast;
		R.LocalExposureShadowContrast = TourRadiometry::OnTrackLocalExposureShadowContrast;
		R.RayleighScale = 0.0365f;
		R.MieScatteringScale = 0.0024f * MieCircuitRatio;
		R.MieAbsorptionScale = 0.00032f;
		R.MieAnisotropy = 0.76f;
		R.MultiScatteringFactor = 1.0f;
		R.SkyLuminanceFactor = P.bOverrideMorningTints ? P.MorningSkyLuminance : FLinearColor(0.95f, 1.00f, 1.07f);
		R.SkyLightColor = FLinearColor(0.97f, 1.00f, 1.05f);
		R.LowerHemisphereColor = ScaleLowerHemisphere(FLinearColor(0.145f, 0.142f, 0.138f));
		R.FogDensity = P.FogDensity * 1.20f;
		R.FogStartDistanceCm = FMath::Min(P.BaseFogStartDistanceCm, 18000.0f);
		R.FogMaxOpacity = FMath::Min(P.BaseFogMaxOpacity + 0.02f, 0.25f);
		R.OnTrackExposureBiasDelta = 0.08f;
		R.ShowroomExposureBiasDelta = 0.06f;
		R.ShowcaseExposureBiasDelta = 0.06f;
		R.OnTrackBloomThreshold = 1.85f;
		R.OnTrackBloomIntensity = 0.23f;
		R.HighlightGainTint = P.bOverrideMorningTints ? P.MorningHighlightTint : FLinearColor(1.02f, 0.995f, 0.96f, 1.0f);
		R.ShadowGammaTint = FLinearColor(0.985f, 0.995f, 1.015f, 1.0f);
		R.AmbientTempC = 14.0f;
		R.TrackTempC = 19.0f;
		break;

	case ETourResolvedTimeOfDay::Dusk:
		R.SunPitchDeg = P.DuskSunPitchDeg;
		R.SunYawDeg = P.DuskSunYawDeg;
		BaseSunLux = TourRadiometry::ComputeAtmosphereSunEngineLux(FMath::Abs(R.SunPitchDeg), P.AtmosphericTurbidity, TourRadiometry::ClearCloudTransmittance);
		R.SunColor = P.bOverrideDuskTints ? P.DuskSunTint : FLinearColor(1.0f, 0.74f, 0.48f);
		R.LocalExposureHighlightContrast = TourRadiometry::DuskLocalExposureHighlightContrast;
		R.LocalExposureShadowContrast = FMath::Clamp(
			TourRadiometry::DuskLocalExposureShadowContrast * P.DuskLocalExposureShadowScale, 0.62f, 1.0f);
		R.OnTrackFilmToe = 0.43f;
		R.RayleighScale = 0.0380f;
		R.MieScatteringScale = 0.0028f * MieCircuitRatio;
		R.MieAbsorptionScale = 0.00045f;
		R.MieAnisotropy = 0.78f;
		R.MultiScatteringFactor = 1.02f;
		R.SkyLuminanceFactor = P.bOverrideDuskTints ? P.DuskSkyLuminance : FLinearColor(0.84f, 0.88f, 1.04f);
		R.SkyLightColor = FLinearColor(0.93f, 0.96f, 1.08f);
		{
			const FLinearColor RawDuskBounce = ScaleLowerHemisphere(FLinearColor(0.130f, 0.125f, 0.134f));
			R.LowerHemisphereColor = FLinearColor(
				FMath::Min(RawDuskBounce.R, 0.142f),
				FMath::Min(RawDuskBounce.G, 0.142f),
				FMath::Min(RawDuskBounce.B, 0.142f));
		}
		R.FogDensity = P.FogDensity * 1.10f;
		R.FogHeightFalloff = P.FogHeightFalloff * 0.94f;
		R.FogStartDistanceCm = P.BaseFogStartDistanceCm * 0.94f;
		R.FogMaxOpacity = FMath::Min(P.BaseFogMaxOpacity + 0.03f, 0.25f);
		// Item 553 Option 3A + Visuals 3.1A: Calibrated Dusk exposure (+0.16 EV base, bounded <= 0.24 EV)
		// & bloom (1.55 threshold, 0.26 intensity) keep golden-hour sky brighter than concrete walls/stands
		// while preserving HDR taillight/headlamp optical halation without blooming white walls.
		R.OnTrackExposureBiasDelta = FMath::Min(0.16f + P.DuskExposureBiasAdjust, MaxDuskDryOnTrackExposureBiasDelta);
		R.ShowroomExposureBiasDelta = 0.10f;
		R.ShowcaseExposureBiasDelta = 0.16f;
		R.OnTrackAutoExposureMinBrightness = -1.10f;
		R.OnTrackBloomThreshold = 1.55f;
		R.OnTrackBloomIntensity = 0.26f;
		R.OnTrackBloomSizeScale = 2.4f;
		R.HighlightGainTint = P.bOverrideDuskTints ? P.DuskHighlightTint : FLinearColor(1.035f, 0.985f, 0.935f, 1.0f);
		R.ShadowGammaTint = FLinearColor(0.98f, 0.992f, 1.022f, 1.0f);
		R.AmbientTempC = 18.0f;
		R.TrackTempC = 24.0f;
		break;

	case ETourResolvedTimeOfDay::Noon:
	default:
		R.SunPitchDeg = P.NoonSunPitchDeg;
		R.SunYawDeg = P.NoonSunYawDeg;
		BaseSunLux = TourRadiometry::ComputeAtmosphereSunEngineLux(FMath::Abs(R.SunPitchDeg), P.AtmosphericTurbidity, TourRadiometry::ClearCloudTransmittance);
		R.LocalExposureHighlightContrast = TourRadiometry::OnTrackLocalExposureHighlightContrast;
		R.LocalExposureShadowContrast = TourRadiometry::OnTrackLocalExposureShadowContrast;
		{
			// Visuals 2.2B Wave 1: Cool natural azure sky-fill (0.94, 0.99, 1.08) for crisp
			// warm-sunlight vs cool-shadow separation across all 4 circuits.
			constexpr FLinearColor NoonCoolSkyLight(0.94f, 0.99f, 1.08f);
			if (P.bOverrideNoonTints)
			{
				R.SunColor = P.NoonSunTint;
				R.SkyLightColor = FLinearColor(
					FMath::Clamp(NoonCoolSkyLight.R + (P.NoonSkyLightTint.R - 1.035f) * 0.5f, 0.90f, 1.00f),
					FMath::Clamp(NoonCoolSkyLight.G + (P.NoonSkyLightTint.G - 1.005f) * 0.5f, 0.95f, 1.03f),
					FMath::Clamp(NoonCoolSkyLight.B + (P.NoonSkyLightTint.B - 0.955f) * 0.5f, 1.04f, 1.12f));
			}
			else
			{
				// Data-driven midday tint derived from per-circuit FAtmospherePreset (zero hardcoded track branches).
				R.SunColor = FMath::Lerp(FLinearColor::White, P.SunTint, 0.50f);
				R.SkyLightColor = NoonCoolSkyLight;
			}
		}
		R.RayleighScale = 0.0345f;
		R.MieScatteringScale = P.BaseMieScatteringScale;
		R.MieAbsorptionScale = 0.00028f;
		R.MieAnisotropy = 0.74f;
		R.MultiScatteringFactor = 1.0f;
		R.SkyLuminanceFactor = P.BaseSkyLuminance;
		R.LowerHemisphereColor = P.bOverrideLowerHemisphereTint
			? P.LowerHemisphereTint
			: FLinearColor(0.16f, 0.15f, 0.135f);
		R.FogDensity = P.FogDensity;
		R.FogStartDistanceCm = P.BaseFogStartDistanceCm;
		R.FogMaxOpacity = P.BaseFogMaxOpacity;
		R.OnTrackExposureBiasDelta = 0.0f;
		R.ShowroomExposureBiasDelta = 0.0f;
		R.ShowcaseExposureBiasDelta = 0.0f;
		R.HighlightGainTint = FLinearColor(1.01f, 1.002f, 0.992f, 1.0f);
		R.ShadowGammaTint = FLinearColor(1.00f, 1.00f, 1.00f, 1.0f);
		R.AmbientTempC = 25.0f;
		R.TrackTempC = 35.0f;
		break;
	}

	R.SkyLightIntensity = ResolveSafeSkyLightIntensity(TimeOfDay, WeatherState);

	// P1.0-C2: Calibrated directional sun angular diameters (degrees) for 4K VSM SMRT stability.
	// Strictly monotonic Clear < Cloudy < Overcast < LightRain < HeavyRain while eliminating
	// >12 deg VSM physical-page cache thrashing (+0.20 ms ShadowProjection regression in HeavyRain).
	constexpr float ClearSunSourceAngleDeg       =  2.0f; // deg, crisp afternoon sun disk
	constexpr float ClearDuskSunSourceAngleDeg   =  2.2f; // deg, subtle horizon atmospheric scatter
	constexpr float CloudySunSourceAngleDeg      =  4.5f; // deg, partially diffused cumulus penumbra
	constexpr float CloudyDuskSunSourceAngleDeg  =  5.0f; // deg, low-elevation cloudy penumbra
	constexpr float OvercastSunSourceAngleDeg    =  7.5f; // deg, calibrated stratus penumbra (was 14.0 deg)
	constexpr float LightRainSunSourceAngleDeg   =  9.0f; // deg, calibrated light-rain penumbra (was 20.0 deg)
	constexpr float HeavyRainSunSourceAngleDeg   = 10.5f; // deg, calibrated heavy-rain penumbra (was 26.0 deg)
	constexpr float NoCloudsOvercastSunAngleDeg  =  8.5f; // deg, bCloudsVisible=false diffuse overcast fallback
	constexpr float NoCloudsLightRainSunAngleDeg = 10.0f; // deg, bCloudsVisible=false light-rain fallback
	constexpr float NoCloudsHeavyRainSunAngleDeg = 11.5f; // deg, bCloudsVisible=false heavy-rain fallback

	// --- 2. Weather modulation layer (Clear / Cloudy / Overcast / LightRain / HeavyRain) ---
	// Clear, Cloudy, and Overcast preserve the exact 4x3x3 baseline recipes verbatim.
	switch (WeatherState)
	{
	case ETourResolvedWeatherState::Cloudy:
		R.TargetSkyCoverageFrac = 0.55f;
		R.CloudGlobalCoverageBias = 0.16f;
		R.CloudGlobalDensity = 0.022f;
		R.CloudGlobalScale = 175.0f;
		R.CloudCirrusCoverage = 0.46f;
		R.CloudLayerBottomKm = 1.7f;
		R.CloudLayerHeightKm = 3.8f;
		R.CloudTracingMaxDistanceKm = ClearCloudTracingMaxDistanceKm;
		R.SunIntensityLux = BaseSunLux * TourRadiometry::CloudyCloudTransmittance;
		R.SunSourceAngleDeg = (TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? CloudyDuskSunSourceAngleDeg : CloudySunSourceAngleDeg;
		R.CloudShadowStrength = 0.36f;
		R.CloudAOStrength = 0.34f;
		R.LowerHemisphereColor = FLinearColor(
			R.LowerHemisphereColor.R * 0.90f,
			R.LowerHemisphereColor.G * 0.92f,
			R.LowerHemisphereColor.B * 0.94f);
		R.FogDensity = FMath::Min(R.FogDensity * 1.12f, 0.0040f);
		R.MieScatteringScale *= 1.18f;
		R.SaturationScale = 1.00f;
		R.ContrastScale = 1.03f;
		if (TimeOfDay == ETourResolvedTimeOfDay::Morning)
		{
			R.CloudAlbedoColor = FLinearColor(0.98f, 0.95f, 0.92f, 0.88f);
			R.OnTrackExposureBiasDelta += 0.04f; // +0.12 EV total delta
			R.ShowroomExposureBiasDelta += 0.03f;
			R.OnTrackBloomThreshold = 1.80f;
			R.OnTrackBloomIntensity = 0.24f;
			R.AmbientTempC = 13.0f;
			R.TrackTempC = 17.0f;
		}
		else if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
		{
			R.SkyLuminanceFactor = P.bOverrideDuskTints
				? FLinearColor(P.DuskSkyLuminance.R * 0.90f, P.DuskSkyLuminance.G * 0.91f, P.DuskSkyLuminance.B * 0.92f)
				: FLinearColor(0.76f, 0.80f, 0.96f);
			R.CloudAlbedoColor = FLinearColor(0.98f, 0.79f, 0.69f, 0.88f);
			R.OnTrackExposureBiasDelta = FMath::Min(R.OnTrackExposureBiasDelta + 0.02f, MaxDuskDryOnTrackExposureBiasDelta);
			R.ShowroomExposureBiasDelta += 0.03f;
			R.OnTrackBloomThreshold = 1.50f;
			R.OnTrackBloomIntensity = 0.26f;
			R.AmbientTempC = 17.0f;
			R.TrackTempC = 21.0f;
		}
		else
		{
			R.CloudAlbedoColor = FLinearColor(0.96f, 0.97f, 0.99f, 0.88f);
			R.OnTrackExposureBiasDelta += 0.06f; // +0.06 EV total delta
			R.ShowroomExposureBiasDelta += 0.05f;
			R.AmbientTempC = 22.0f;
			R.TrackTempC = 30.0f;
		}
		R.ShowcaseExposureBiasDelta += 0.05f;
		break;

	case ETourResolvedWeatherState::Overcast:
		R.TargetSkyCoverageFrac = 0.88f;
		R.CloudGlobalCoverageBias = 0.48f;
		R.CloudGlobalDensity = 0.036f;
		R.CloudGlobalScale = 150.0f;
		R.CloudCirrusCoverage = 0.25f;
		R.CloudLayerBottomKm = 1.4f;
		R.CloudLayerHeightKm = 4.2f;
		R.CloudTracingMaxDistanceKm = RainCloudTracingMaxDistanceKm;
		R.SunIntensityLux = BaseSunLux * TourRadiometry::OvercastCloudTransmittance;
		R.SunSourceAngleDeg = OvercastSunSourceAngleDeg;
		R.CloudShadowStrength = 0.14f;
		R.CloudAOStrength = 0.48f;
		R.OnTrackAutoExposureMinBrightness = FMath::Min(R.OnTrackAutoExposureMinBrightness, -0.80f);
		R.OnTrackFilmToe = 0.45f;
		// Lowered LowerHemisphereColor prevents washed-out gray plastic sheen on dark racing asphalt.
		R.LowerHemisphereColor = ScaleLowerHemisphere(
			(TimeOfDay == ETourResolvedTimeOfDay::Dusk)
			? FLinearColor(0.100f, 0.104f, 0.118f)
			: FLinearColor(0.112f, 0.118f, 0.125f));
		R.FogDensity = FMath::Min(R.FogDensity * 1.50f, 0.0046f);
		R.FogStartDistanceCm *= 0.86f;
		R.FogMaxOpacity = 0.28f;
		R.MieScatteringScale *= 1.38f;
		// Anti-mud contrast guard: preserve crisp charcoal tarmac and red/white kerb separation.
		R.SaturationScale = 0.96f;
		R.ContrastScale = 1.035f;
		if (TimeOfDay == ETourResolvedTimeOfDay::Morning)
		{
			R.SunColor = FLinearColor(0.97f, 0.95f, 0.92f);
			R.SkyLightColor = FLinearColor(0.95f, 0.98f, 1.03f);
			R.CloudAlbedoColor = FLinearColor(0.90f, 0.92f, 0.96f, 0.94f);
			R.OnTrackExposureBiasDelta += 0.10f; // +0.18 EV total delta (replaces +0.36 EV)
			R.ShowroomExposureBiasDelta += 0.06f;
			R.OnTrackBloomThreshold = 1.65f;
			R.OnTrackBloomIntensity = 0.25f;
			R.AmbientTempC = 11.0f;
			R.TrackTempC = 14.0f;
		}
		else if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
		{
			R.SunColor = FLinearColor(0.98f, 0.81f, 0.67f);
			R.SkyLightColor = FLinearColor(0.92f, 0.945f, 1.04f);
			R.SkyLuminanceFactor = FLinearColor(0.64f, 0.68f, 0.84f);
			R.CloudAlbedoColor = FLinearColor(0.84f, 0.83f, 0.90f, 0.94f);
			R.OnTrackExposureBiasDelta = FMath::Min(R.OnTrackExposureBiasDelta + 0.06f, MaxDuskDryOnTrackExposureBiasDelta);
			R.ShowroomExposureBiasDelta += 0.08f;
			R.OnTrackBloomThreshold = 1.40f;
			R.OnTrackBloomIntensity = 0.28f;
			R.AmbientTempC = 15.0f;
			R.TrackTempC = 18.0f;
		}
		else
		{
			R.SunColor = FLinearColor(0.96f, 0.975f, 1.00f);
			R.SkyLightColor = FLinearColor(0.96f, 0.985f, 1.02f);
			R.CloudAlbedoColor = FLinearColor(0.86f, 0.89f, 0.93f, 0.94f);
			R.OnTrackExposureBiasDelta += 0.16f; // +0.16 EV total delta
			R.ShowroomExposureBiasDelta += 0.10f;
			R.OnTrackBloomThreshold = 1.75f;
			R.OnTrackBloomIntensity = 0.24f;
			R.AmbientTempC = 19.0f;
			R.TrackTempC = 24.0f;
		}
		R.ShowcaseExposureBiasDelta += 0.14f;
		break;

	case ETourResolvedWeatherState::LightRain:
		// Contender A: Dedicated M_TourStormStratus canopy (1.05 km base, 2.8 km height, 58 km horizon reach)
		// + physical SkyAtmosphere Mie diffusion + native UE5 SecondFogData valley mist layer.
		R.TargetSkyCoverageFrac = 0.94f;
		R.CloudGlobalCoverageBias = 0.64f;
		R.CloudGlobalDensity = 0.034f;
		R.CloudGlobalScale = 152.0f;
		R.CloudCirrusCoverage = 0.0f;
		R.CloudLayerBottomKm = 1.05f;
		R.CloudLayerHeightKm = 2.8f;
		R.CloudTracingMaxDistanceKm = RainCloudTracingMaxDistanceKm;
		R.SunIntensityLux = BaseSunLux * TourRadiometry::LightRainCloudTransmittance;
		R.LocalExposureShadowContrast = FMath::Min(R.LocalExposureShadowContrast, TourRadiometry::RainLocalExposureShadowContrast);
		R.SunSourceAngleDeg = LightRainSunSourceAngleDeg;
		R.CloudShadowStrength = 0.08f;
		R.CloudAOStrength = 0.34f;
		R.OnTrackAutoExposureMinBrightness = -1.50f;
		R.OnTrackFilmToe = 0.42f;
		R.OnTrackBloomThreshold = 1.05f;
		R.OnTrackBloomIntensity = 0.34f;
		R.OnTrackBloomSizeScale = 2.9f;
		R.LowerHemisphereColor = ScaleLowerHemisphere(
			(TimeOfDay == ETourResolvedTimeOfDay::Dusk)
			? FLinearColor(0.092f, 0.098f, 0.114f)
			: FLinearColor(0.118f, 0.124f, 0.132f));
		// Physical SkyAtmosphere storm air: damp navy Rayleigh blue & diffuse Mie isotropically
		R.RayleighScale = 0.0165f;
		R.MieScatteringScale = 0.0072f * MieCircuitRatio;
		R.MieAbsorptionScale = 0.00085f;
		R.MieAnisotropy = 0.36f;
		R.MultiScatteringFactor = 1.48f;
		R.StormSkyAtmosBlend = 0.88f;
		R.StormRayleighColor = FLinearColor(0.60f, 0.66f, 0.74f);
		R.StormMieColor = FLinearColor(0.86f, 0.89f, 0.92f);
		R.StormMieExpDist = 5.5f;
		R.AerialStartDepthKm = 0.155f;
		{
			const bool bValleyCircuit = (P.FogBaseHeightCm > 500.0f);
			R.AerialViewDistanceScale = bValleyCircuit
				? FMath::Clamp(R.AerialViewDistanceScale * 1.00f, 0.90f, 1.12f)
				: FMath::Clamp(R.AerialViewDistanceScale * 1.02f, 0.88f, 1.12f);
			R.FogDensity = bValleyCircuit
				? FMath::Clamp(R.FogDensity * 1.25f, 0.0022f, 0.0034f)
				: FMath::Clamp(R.FogDensity * 1.25f, 0.0028f, 0.0040f);
			R.FogStartDistanceCm = FMath::Max(MinRainFogStartDistanceCm + 4500.0f, R.FogStartDistanceCm * (bValleyCircuit ? 0.76f : 0.68f));
			R.FogMaxOpacity = bValleyCircuit ? 0.34f : 0.34f;
			// Route B: Low-lying Ardennes valley mist hugs lower pine floor without blanketing mid/far contrast
			R.SecondFogDensity = bValleyCircuit ? 0.0018f : 0.0010f;
			R.SecondFogHeightFalloff = bValleyCircuit ? 0.098f : 0.150f;
			R.SecondFogHeightOffsetCm = bValleyCircuit ? 550.0f : 0.0f;
		}
		R.SaturationScale = 0.95f;
		R.ContrastScale = 1.050f;
		R.ShadowGammaTint = FLinearColor(0.996f, 0.998f, 1.005f);
		if (TimeOfDay == ETourResolvedTimeOfDay::Morning)
		{
			R.SunColor = FLinearColor(0.94f, 0.95f, 0.97f);
			R.SkyLightColor = FLinearColor(0.94f, 0.96f, 1.00f);
			R.SkyLuminanceFactor = FLinearColor(0.82f, 0.85f, 0.89f);
			R.CloudAlbedoColor = FLinearColor(0.84f, 0.86f, 0.89f, 0.97f);
			R.OnTrackExposureBiasDelta += 0.10f;
			R.AmbientTempC = 10.5f;
			R.TrackTempC = 12.5f;
		}
		else if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
		{
			R.SunColor = FLinearColor(0.90f, 0.82f, 0.78f);
			R.SkyLightColor = FLinearColor(0.84f, 0.89f, 1.00f);
			R.SkyLuminanceFactor = FLinearColor(0.36f, 0.42f, 0.54f);
			R.CloudAlbedoColor = FLinearColor(0.56f, 0.61f, 0.70f, 0.97f);
			R.OnTrackExposureBiasDelta = 0.18f;
			R.AmbientTempC = 13.5f;
			R.TrackTempC = 15.5f;
		}
		else
		{
			R.SunColor = FLinearColor(0.95f, 0.97f, 0.99f);
			R.SkyLightColor = FLinearColor(0.95f, 0.97f, 1.00f);
			R.SkyLuminanceFactor = FLinearColor(0.86f, 0.89f, 0.93f);
			R.CloudAlbedoColor = FLinearColor(0.86f, 0.88f, 0.91f, 0.97f);
			R.OnTrackExposureBiasDelta -= 0.02f;
			R.AmbientTempC = 17.0f;
			R.TrackTempC = 19.0f;
		}
		// Showroom exposure isolation: never exceed +0.14 EV total delta in rain.
		R.ShowroomExposureBiasDelta = FMath::Min(R.ShowroomExposureBiasDelta + 0.12f, MaxShowroomRainExposureBiasDelta);
		R.ShowcaseExposureBiasDelta += 0.18f;
		break;

	case ETourResolvedWeatherState::HeavyRain:
		// Contender A: Low brooding M_TourStormStratus nimbostratus (0.85 km base, 2.6 km depth, 58 km horizon)
		// + physical SkyAtmosphere Mie diffusion (neutral cool-slate overcast, zero yellow-green horizon gap)
		// + native UE5 SecondFogData valley mist inversion layer (wraps Spa Ardennes hills cleanly).
		R.TargetSkyCoverageFrac = 0.98f;
		R.CloudGlobalCoverageBias = 0.86f;
		R.CloudGlobalDensity = 0.044f;
		R.CloudGlobalScale = 144.0f;
		R.CloudCirrusCoverage = 0.0f;
		R.CloudLayerBottomKm = 0.85f;
		R.CloudLayerHeightKm = 2.6f;
		R.CloudTracingMaxDistanceKm = RainCloudTracingMaxDistanceKm;
		R.SunIntensityLux = BaseSunLux * TourRadiometry::HeavyRainCloudTransmittance;
		// Preserve deep wet charcoal tarmac contrast at Noon (0.86) while lifting shadow floor at Dusk (0.48)
		R.LocalExposureShadowContrast = FMath::Min(
			R.LocalExposureShadowContrast,
			(TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? 0.48f : 0.86f);
		R.LocalExposureHighlightContrast = (TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? 0.88f : R.LocalExposureHighlightContrast;
		R.SunSourceAngleDeg = HeavyRainSunSourceAngleDeg;
		R.CloudShadowStrength = 0.04f;
		R.CloudAOStrength = 0.30f;
		R.OnTrackAutoExposureMinBrightness = (TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? -2.55f : -2.10f;
		R.OnTrackFilmToe = 0.40f;
		R.OnTrackBloomThreshold = 0.85f;
		R.OnTrackBloomIntensity = 0.54f;
		R.OnTrackBloomSizeScale = 4.2f;
		R.LowerHemisphereColor = ScaleLowerHemisphere(
			(TimeOfDay == ETourResolvedTimeOfDay::Dusk)
			? FLinearColor(0.112f, 0.118f, 0.136f)
			: FLinearColor(0.104f, 0.110f, 0.122f));
		// Physical SkyAtmosphere heavy storm air: kills navy Rayleigh zenith & yellow-green horizon Mie spike
		R.RayleighScale = 0.0115f;
		R.MieScatteringScale = 0.0086f * MieCircuitRatio;
		R.MieAbsorptionScale = 0.00110f;
		R.MieAnisotropy = 0.32f;
		R.MultiScatteringFactor = 1.54f;
		R.StormSkyAtmosBlend = 1.0f;
		R.StormRayleighColor = FLinearColor(0.62f, 0.67f, 0.74f);
		R.StormMieColor = FLinearColor(0.80f, 0.84f, 0.89f);
		R.StormMieExpDist = 6.2f;
		R.AerialStartDepthKm = 0.155f;
		{
			const bool bValleyCircuit = (P.FogBaseHeightCm > 500.0f);
			R.AerialViewDistanceScale = bValleyCircuit
				? FMath::Clamp(R.AerialViewDistanceScale * 1.02f, 0.94f, 1.14f)
				: FMath::Clamp(R.AerialViewDistanceScale * 1.04f, 0.92f, 1.16f);
			R.FogDensity = bValleyCircuit
				? FMath::Clamp(R.FogDensity * 1.45f, 0.0024f, 0.0036f)
				: FMath::Clamp(R.FogDensity * 1.45f, 0.0034f, 0.0046f);
			R.FogStartDistanceCm = FMath::Max(MinRainFogStartDistanceCm + 3000.0f, R.FogStartDistanceCm * (bValleyCircuit ? 0.72f : 0.62f));
			R.FogMaxOpacity = bValleyCircuit ? 0.38f : 0.38f;
			// Route B (Gap 3): End Spa bValleyCircuit grey haze washout — reshape SecondFogData into
			// crisp low-lying valley-floor mist (0.0030 vs legacy 0.0115) so Ardennes pines & storm sky stay punchy!
			R.SecondFogDensity = bValleyCircuit ? 0.0030f : 0.0014f;
			R.SecondFogHeightFalloff = bValleyCircuit ? 0.092f : 0.145f;
			R.SecondFogHeightOffsetCm = bValleyCircuit ? 600.0f : 0.0f;
		}
		R.SaturationScale = 0.96f;
		R.ContrastScale = 1.075f;
		R.ShadowGammaTint = FLinearColor(0.992f, 0.996f, 1.005f);
		if (TimeOfDay == ETourResolvedTimeOfDay::Morning)
		{
			R.SunColor = FLinearColor(0.92f, 0.94f, 0.97f);
			R.SkyLightColor = FLinearColor(0.93f, 0.95f, 0.99f);
			R.SkyLuminanceFactor = FLinearColor(0.76f, 0.79f, 0.84f);
			R.CloudAlbedoColor = FLinearColor(0.76f, 0.79f, 0.83f, 0.99f);
			R.OnTrackExposureBiasDelta += 0.00f;
			R.AmbientTempC = 9.5f;
			R.TrackTempC = 11.0f;
		}
		else if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
		{
			// Route B-v3 Shadow-Floor Twilight Grading: preserve moody blue-hour storm sky while
			// lifting wet car contours, pine ridges, and tarmac grain via Local Exposure + FilmToe + cool ShadowGamma.
			R.SunColor = FLinearColor(0.86f, 0.84f, 0.89f);
			R.SkyLightColor = FLinearColor(0.80f, 0.86f, 0.99f);
			R.SkyLuminanceFactor = FLinearColor(0.36f, 0.42f, 0.56f);
			R.StormRayleighColor = FLinearColor(0.50f, 0.58f, 0.74f);
			R.StormMieColor = FLinearColor(0.62f, 0.68f, 0.80f);
			R.FogMaxOpacity = 0.34f;
			R.SecondFogDensity = (P.FogBaseHeightCm > 500.0f) ? 0.0022f : 0.0011f;
			R.AerialViewDistanceScale = (P.FogBaseHeightCm > 500.0f) ? 1.06f : 1.02f;
			R.CloudAlbedoColor = FLinearColor(0.56f, 0.62f, 0.74f, 0.99f);
			R.ContrastScale = 1.040f;
			R.ShadowGammaTint = FLinearColor(1.075f, 1.095f, 1.135f);
			// Strictly <= MaxDuskRainOnTrackExposureBiasDelta (+0.24 EV).
			R.OnTrackExposureBiasDelta = 0.23f;
			R.AmbientTempC = 12.0f;
			R.TrackTempC = 13.5f;
		}
		else
		{
			R.SunColor = FLinearColor(0.93f, 0.95f, 0.98f);
			R.SkyLightColor = FLinearColor(0.94f, 0.96f, 0.99f);
			R.SkyLuminanceFactor = FLinearColor(0.82f, 0.85f, 0.89f);
			R.CloudAlbedoColor = FLinearColor(0.78f, 0.81f, 0.85f, 0.99f);
			R.OnTrackExposureBiasDelta -= 0.18f;
			R.AmbientTempC = 15.0f;
			R.TrackTempC = 16.0f;
		}
		// Showroom exposure isolation: never exceed +0.14 EV total delta in rain.
		R.ShowroomExposureBiasDelta = FMath::Min(R.ShowroomExposureBiasDelta + 0.12f, MaxShowroomRainExposureBiasDelta);
		// Item 553 Option 1A: Dusk+HeavyRain aerial showcase needs extra EV lift so lit venue windows
		// don't pull AutoExposure down into unreadable shadow on the surrounding circuit & grass.
		R.ShowcaseExposureBiasDelta += (TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? 0.78f : 0.24f;
		break;

	case ETourResolvedWeatherState::Clear:
	default:
		R.TargetSkyCoverageFrac = 0.18f;
		R.CloudGlobalCoverageBias = 0.02f;
		R.CloudGlobalDensity = 0.020f;
		R.CloudGlobalScale = 172.0f;
		R.CloudCirrusCoverage = 0.46f;
		R.CloudLayerBottomKm = 1.8f;
		R.CloudLayerHeightKm = 2.6f;
		R.CloudTracingMaxDistanceKm = 40.0f;
		R.SunIntensityLux = BaseSunLux * TourRadiometry::ClearCloudTransmittance;
		R.SunSourceAngleDeg = (TimeOfDay == ETourResolvedTimeOfDay::Dusk) ? ClearDuskSunSourceAngleDeg : ClearSunSourceAngleDeg;
		R.CloudShadowStrength = 0.18f;
		R.CloudAOStrength = 0.16f;
		// Keep Noon + Clear pinned to per-circuit baseline fog/Mie; crisp up Morning & Dusk Clear slightly.
		if (TimeOfDay != ETourResolvedTimeOfDay::Noon)
		{
			R.FogDensity *= 0.90f;
			R.MieScatteringScale *= 0.90f;
		}
		if (TimeOfDay == ETourResolvedTimeOfDay::Noon)
		{
			// Hybrid P0-1 (Contender B): GT7 Clear Noon dynamic-range calibration — release highlight compression
			// (p95 ~205-230, rich tarmac & cool deep shadows, zero highlight blowout) paired with 32^3 Uchimura LUTs.
			R.OnTrackFilmToe = 0.52f;
			R.OnTrackExposureBiasDelta = -0.12f;
			R.SaturationScale = 1.055f;
			R.ContrastScale = 1.065f;
			R.ShadowGammaTint = FLinearColor(0.975f, 0.990f, 1.022f, 1.0f);
			R.CloudAlbedoColor = FLinearColor(0.99f, 0.992f, 1.00f, 0.84f);
		}
		else
		{
			R.SaturationScale = 1.03f;
			R.ContrastScale = 1.025f;
			if (TimeOfDay == ETourResolvedTimeOfDay::Morning)
			{
				R.CloudAlbedoColor = FLinearColor(1.02f, 0.96f, 0.90f, 0.84f);
			}
			else if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
			{
				R.CloudAlbedoColor = FLinearColor(1.06f, 0.82f, 0.66f, 0.84f);
			}
		}
		break;
	}

	// --- 3. Graceful procedural sky dome fallback when Volumetric Clouds are disabled ---
	if (!bCloudsVisible)
	{
		R.CloudShadowStrength = 0.0f;
		R.CloudAOStrength = 0.0f;
		if (WeatherState == ETourResolvedWeatherState::Cloudy)
		{
			R.RayleighScale *= 0.80f;
			R.MieScatteringScale *= 1.80f;
			R.MultiScatteringFactor = 1.15f;
			R.SunIntensityLux *= 0.82f;
			R.SkyLuminanceFactor = FMath::Lerp(R.SkyLuminanceFactor, FLinearColor(0.86f, 0.89f, 0.93f), 0.50f);
		}
		else if (WeatherState == ETourResolvedWeatherState::Overcast)
		{
			R.RayleighScale *= 0.48f;
			R.MieScatteringScale *= 3.40f;
			R.MultiScatteringFactor = 1.40f;
			R.MieAnisotropy = 0.35f;
			// Match the optical transmittance attenuation normally provided by the hidden stratus layer
			// so bClouds=false Overcast reads as soft diffuse overcast instead of harsh direct sunlight.
			R.SunIntensityLux *= 0.44f;
			R.SunSourceAngleDeg = NoCloudsOvercastSunAngleDeg;
			if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
			{
				R.SkyLuminanceFactor = FLinearColor(0.64f, 0.67f, 0.76f);
			}
			else if (TimeOfDay == ETourResolvedTimeOfDay::Morning)
			{
				R.SkyLuminanceFactor = FLinearColor(0.73f, 0.77f, 0.83f);
			}
			else
			{
				R.SkyLuminanceFactor = FLinearColor(0.72f, 0.76f, 0.82f);
			}
		}
		else if (WeatherState == ETourResolvedWeatherState::LightRain
			|| WeatherState == ETourResolvedWeatherState::HeavyRain)
		{
			const bool bHeavy = (WeatherState == ETourResolvedWeatherState::HeavyRain);
			R.RayleighScale *= bHeavy ? 0.34f : 0.40f;
			R.MieScatteringScale *= bHeavy ? 3.80f : 3.50f;
			R.MultiScatteringFactor = bHeavy ? 1.50f : 1.45f;
			R.MieAnisotropy = 0.28f;
			R.SunIntensityLux *= bHeavy ? 0.32f : 0.38f;
			R.SunSourceAngleDeg = bHeavy ? NoCloudsHeavyRainSunAngleDeg : NoCloudsLightRainSunAngleDeg;
			R.SkyLuminanceFactor = bHeavy
				? FLinearColor(0.48f, 0.53f, 0.60f)
				: FLinearColor(0.58f, 0.63f, 0.70f);
		}
	}

	// Visuals 3.0 Wave 1: Populate physical SI radiometry & circuit ground-albedo hemisphere bounce.
	{
		const float ElevDeg = FMath::Abs(R.SunPitchDeg);
		const float CloudTrans = (BaseSunLux > 1.e-4f)
			? FMath::Clamp(R.SunIntensityLux / BaseSunLux, 0.02f, 1.0f)
			: TourRadiometry::ClearCloudTransmittance;
		R.PhysicalSunIlluminanceLux = TourRadiometry::ComputeDirectSolarIlluminanceLux(ElevDeg, P.AtmosphericTurbidity, CloudTrans);
		R.PhysicalSkyIlluminanceLux = TourRadiometry::ComputeDiffuseSkyIlluminanceLux(ElevDeg, R.TargetSkyCoverageFrac);
		R.PhysicalTargetEV100 = TourRadiometry::ComputeIncidentEV100(R.PhysicalSunIlluminanceLux, R.PhysicalSkyIlluminanceLux, ElevDeg);
		// Ground-albedo-derived lower hemisphere bounce blended with per-circuit physical reflectance
		// (preserves Monza woodland bounce and dark rain asphalt contrast cleanly).
		const FLinearColor PhysGroundBounce = TourRadiometry::ComputeGroundBounceColor(
			P.PhysicalGroundAlbedo, ElevDeg, R.TargetSkyCoverageFrac);
		R.LowerHemisphereColor = FMath::Lerp(R.LowerHemisphereColor, PhysGroundBounce, 0.65f);
		if (WeatherState == ETourResolvedWeatherState::Clear && TimeOfDay == ETourResolvedTimeOfDay::Noon)
		{
			R.LowerHemisphereColor = FLinearColor(
				R.LowerHemisphereColor.R * 0.78f,
				R.LowerHemisphereColor.G * 0.78f,
				R.LowerHemisphereColor.B * 0.82f);
		}
	}

	return R;
}

bool FTourLookDev::ShouldEnableRainVolumetricFog(
	TourAtmosphere::ETourResolvedWeatherState WeatherState,
	bool bInShowroom,
	TourSettings::EQualityPreset Quality)
{
	if (bInShowroom)
	{
		return false;
	}
	const bool bIsRain = (WeatherState == TourAtmosphere::ETourResolvedWeatherState::LightRain)
		|| (WeatherState == TourAtmosphere::ETourResolvedWeatherState::HeavyRain);
	if (!bIsRain)
	{
		return false;
	}
	if (Quality == TourSettings::EQualityPreset::Low || Quality == TourSettings::EQualityPreset::Medium)
	{
		return false;
	}
	if (Quality == TourSettings::EQualityPreset::EngineDefault)
	{
		static const IConsoleVariable* SgEffects = IConsoleManager::Get().FindConsoleVariable(TEXT("sg.EffectsQuality"));
		if (SgEffects && SgEffects->GetInt() <= 1)
		{
			return false;
		}
	}
	return true;
}

void FTourLookDev::ApplyRainVolumetricFog(
	UWorld* World,
	UExponentialHeightFogComponent* Fog,
	UDirectionalLightComponent* Sun,
	TourAtmosphere::ETourResolvedWeatherState WeatherState,
	bool bInShowroom,
	TourSettings::EQualityPreset Quality)
{
	if (World && (!Fog || !Sun))
	{
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			AActor* Actor = *It;
			if (!Actor) continue;
			if (!Fog) Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>();
			if (!Sun) Sun = Actor->FindComponentByClass<UDirectionalLightComponent>();
			if (Fog && Sun) break;
		}
	}

	const bool bEnable = ShouldEnableRainVolumetricFog(WeatherState, bInShowroom, Quality);
	if (!bEnable)
	{
		if (Fog && Fog->bEnableVolumetricFog)
		{
			Fog->SetVolumetricFog(false);
			Fog->MarkRenderStateDirty();
		}
		if (Sun && !FMath::IsNearlyEqual(Sun->VolumetricScatteringIntensity, 1.0f, 1.e-3f))
		{
			Sun->SetVolumetricScatteringIntensity(1.0f);
		}
		return;
	}

	// Configure cropped volumetric frustum CVars (Epic: GridPixelSize=16, GridSizeZ=64, TemporalReprojection=1).
	const bool bUltra = (Quality == TourSettings::EQualityPreset::Cinematic);
	const int32 TargetGridPx = bUltra ? RainVolumetricFogUltraGridPixelSize : RainVolumetricFogEpicGridPixelSize;
	const float TargetViewDistCm = bUltra ? RainVolumetricFogUltraViewDistanceCm : RainVolumetricFogViewDistanceCm;
	static IConsoleVariable* GridPxVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VolumetricFog.GridPixelSize"));
	static IConsoleVariable* GridZVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VolumetricFog.GridSizeZ"));
	static IConsoleVariable* ReprojVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VolumetricFog.TemporalReprojection"));
	if (GridPxVar && (GridPxVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode && GridPxVar->GetInt() != TargetGridPx)
	{
		GridPxVar->Set(TargetGridPx, ECVF_SetByCode);
	}
	if (GridZVar && (GridZVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode && GridZVar->GetInt() != RainVolumetricFogGridSizeZ)
	{
		GridZVar->Set(RainVolumetricFogGridSizeZ, ECVF_SetByCode);
	}
	if (ReprojVar && (ReprojVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode && ReprojVar->GetInt() != 1)
	{
		ReprojVar->Set(1, ECVF_SetByCode);
	}

	const bool bHeavy = (WeatherState == TourAtmosphere::ETourResolvedWeatherState::HeavyRain);
	if (Fog)
	{
		// Contender A P1-4: Stronger forward-anisotropic Mie Tyndall scattering (g=0.84)
		// so GT3 IES headlight cones carve vivid 3D volumetric shafts through rain mist
		// while keeping 0-55 m near-field foreground crisp without milky ambient haze.
		const float TargetExtinction = bHeavy ? 2.10f : 1.35f;
		const float TargetDistribution = 0.84f;
		const FColor TargetAlbedo(204, 214, 224, 255);
		const bool bChanged = !Fog->bEnableVolumetricFog
			|| !FMath::IsNearlyEqual(Fog->VolumetricFogDistance, TargetViewDistCm, 1.0f)
			|| !FMath::IsNearlyEqual(Fog->VolumetricFogStartDistance, 350.0f, 1.0f)
			|| !FMath::IsNearlyEqual(Fog->VolumetricFogScatteringDistribution, TargetDistribution, 0.01f)
			|| !FMath::IsNearlyEqual(Fog->VolumetricFogExtinctionScale, TargetExtinction, 0.05f)
			|| Fog->VolumetricFogAlbedo != TargetAlbedo;
		if (bChanged)
		{
			Fog->SetVolumetricFog(true);
			Fog->SetVolumetricFogDistance(TargetViewDistCm);
			Fog->SetVolumetricFogStartDistance(350.0f);
			Fog->SetVolumetricFogScatteringDistribution(TargetDistribution);
			Fog->SetVolumetricFogExtinctionScale(TargetExtinction);
			Fog->SetVolumetricFogAlbedo(TargetAlbedo);
			Fog->SetVolumetricFogEmissive(FLinearColor::Black);
			Fog->MarkRenderStateDirty();
		}
	}
	if (Sun)
	{
		// Keep directional sun scattering ultra-subtle in rain so GT3 IES headlights and rear
		// crimson rain/brake lights carve dramatic, luminous 3D Tyndall beams without grey veil washout.
		const float TargetSunVol = bHeavy ? 0.05f : 0.08f;
		if (!FMath::IsNearlyEqual(Sun->VolumetricScatteringIntensity, TargetSunVol, 1.e-3f))
		{
			Sun->SetVolumetricScatteringIntensity(TargetSunVol);
		}
	}
}

void FTourLookDev::ApplyStormLightningFlash(
	UWorld* World,
	const TourLookDev::FTourAtmosphereRecipe& BaseRecipe,
	float FlashAlpha,
	bool bCloudsVisible,
	bool bInShowroom,
	USkyLightComponent* InSkyLight)
{
	if (!World && !InSkyLight)
	{
		return;
	}
	const float EffFlash = bInShowroom ? 0.0f : FMath::Clamp(FlashAlpha, 0.0f, 1.0f);

	// 1. Subtle distant in-cloud sheet lightning glow on volumetric cloud albedo (zero blind whiteout).
	if (bCloudsVisible)
	{
		UMaterialInstanceDynamic* CloudMID = GActiveStormStratusCloudMat
			? ConfiguredStormCloudMID.Get()
			: ConfiguredCloudMID.Get();
		if (IsValid(CloudMID))
		{
			const FLinearColor FlashTint(
				FMath::Clamp(BaseRecipe.CloudAlbedoColor.R + 0.56f * EffFlash, 0.0f, 1.35f),
				FMath::Clamp(BaseRecipe.CloudAlbedoColor.G + 0.64f * EffFlash, 0.0f, 1.45f),
				FMath::Clamp(BaseRecipe.CloudAlbedoColor.B + 0.78f * EffFlash, 0.0f, 1.65f),
				BaseRecipe.CloudAlbedoColor.A);
			CloudMID->SetVectorParameterValue(TEXT("Cloud_AlbedoColor"), FlashTint);
		}
	}

	// 2. Gentle, non-blinding atmospheric SkyLight bounce lift (+28% max) — zero RecaptureSky spikes!
	USkyLightComponent* SkyLight = InSkyLight;
	if (!SkyLight && World)
	{
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			if (USkyLightComponent* Found = It->FindComponentByClass<USkyLightComponent>())
			{
				SkyLight = Found;
				break;
			}
		}
	}
	if (SkyLight)
	{
		const float TargetInt = BaseRecipe.SkyLightIntensity * (1.0f + 0.28f * EffFlash);
		if (!FMath::IsNearlyEqual(SkyLight->Intensity, TargetInt, 0.01f))
		{
			SkyLight->SetIntensity(TargetInt);
		}
		const FLinearColor TargetCol = FMath::Lerp(
			BaseRecipe.SkyLightColor,
			FLinearColor(0.84f, 0.92f, 1.14f, 1.0f),
			EffFlash * 0.45f);
		SkyLight->SetLightColor(TargetCol);
	}
}

void FTourLookDev::ApplyAtmosphereRecipeLive(
	UWorld* World,
	TourTrackRegistry::ETourCircuitId CircuitId,
	const TourLookDev::FTourAtmosphereRecipe& Recipe,
	bool bCloudsVisible,
	bool bRecaptureSky,
	bool bInShowroom,
	TourAtmosphere::ETourResolvedWeatherState WeatherStateHint,
	const TourLookDev::FAtmosphereComponents& Components,
	TourSettings::EQualityPreset Quality,
	bool bUseTimeSlicedDynamicSky)
{
	const TourTrackRegistry::FAtmospherePreset& CircuitPreset = TourTrackRegistry::ById(CircuitId).Atmosphere;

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
			if (!Actor) continue;
			if (!Sun) Sun = Actor->FindComponentByClass<UDirectionalLightComponent>();
			if (!Atmosphere) Atmosphere = Actor->FindComponentByClass<USkyAtmosphereComponent>();
			if (!SkyLight) SkyLight = Actor->FindComponentByClass<USkyLightComponent>();
			if (!Fog) Fog = Actor->FindComponentByClass<UExponentialHeightFogComponent>();
			if (!Clouds) Clouds = Actor->FindComponentByClass<UVolumetricCloudComponent>();
		}
	}

	const bool bAllowCloudShadows = bCloudsVisible && !bInShowroom;
	GActiveSolarElevationDeg = FMath::Abs(Recipe.SunPitchDeg);

	if (Sun)
	{
		Sun->SetMobility(EComponentMobility::Movable);
		Sun->SetRelativeRotation(FRotator(Recipe.SunPitchDeg, Recipe.SunYawDeg, 0.0f));
		Sun->SetAtmosphereSunLight(true);
		Sun->SetAtmosphereSunLightIndex(0);
		Sun->SetLightColor(Recipe.SunColor);
		Sun->SetIntensity(Recipe.SunIntensityLux);
		Sun->SetLightSourceAngle(Recipe.SunSourceAngleDeg);
		Sun->SetDynamicShadowDistanceMovableLight(CircuitPreset.DriveShadowDistanceCm);
		Sun->SetDynamicShadowCascades(4);
		Sun->CascadeDistributionExponent = 3.0f;
		Sun->ShadowBias = 0.35f;
		Sun->ShadowSlopeBias = 0.45f;
		Sun->ContactShadowLengthInWS = true;
		Sun->ContactShadowLength = 16.0f;
		Sun->ContactShadowCastingIntensity = 1.0f;
		Sun->ContactShadowNonCastingIntensity = 0.30f;
		// Visuals 3.0 Wave 3: Solar-elevation-gated Morning/Dusk canopy light shafts
		// (strictly OFF at Noon, Overcast/Rain, Showroom, CircuitShowcase, and RenderStability).
		const TCHAR* CmdLine = FCommandLine::Get();
		const bool bFreezeLightShafts = CmdLine && (FParse::Param(CmdLine, TEXT("TourStability")) || FParse::Param(CmdLine, TEXT("TourSequence")));
		const TourCameraOptics::FLightShaftProfile ShaftProfile = TourCameraOptics::ResolveCanopyLightShaftProfile(
			Recipe.SunPitchDeg, WeatherStateHint, bInShowroom, /*bInCircuitShowcase=*/false, bFreezeLightShafts, Quality);
		Sun->bEnableLightShaftBloom = ShaftProfile.bEnableBloom;
		Sun->BloomScale = ShaftProfile.BloomScale;
		Sun->BloomThreshold = ShaftProfile.BloomThreshold;
		Sun->BloomMaxBrightness = ShaftProfile.BloomMaxBrightness;
		Sun->BloomTint = FColor(255, 246, 230, 255);
		Sun->bEnableLightShaftOcclusion = ShaftProfile.bEnableOcclusion;
		Sun->OcclusionMaskDarkness = ShaftProfile.OcclusionMaskDarkness;
		Sun->OcclusionDepthRange = ShaftProfile.OcclusionDepthRangeCm;
		Sun->bCastCloudShadows = bAllowCloudShadows;
		Sun->CloudShadowStrength = bAllowCloudShadows ? Recipe.CloudShadowStrength : 0.0f;
		// Hybrid P0-1 + P0-2B: In Clear weather (TargetSkyCoverageFrac <= 0.24), compact 128^3
		// fair-weather cumulus (0.041/m peak extinction) must not cast opaque cloud-shadow eclipses
		// onto sunlit circuits (UE CloudShadowStrength scales optical depth before exp(-tau)).
		// Smoothly ramps 0 -> 1 across Clear -> Cloudy (0.24..0.48) so Dynamic transitions have zero
		// pop and Cloudy/Overcast/Rain surface cloud shadows remain 100% intact.
		Sun->CloudShadowOnSurfaceStrength = bAllowCloudShadows
			? FMath::SmoothStep(0.24f, 0.48f, Recipe.TargetSkyCoverageFrac)
			: 0.0f;
		Sun->MarkRenderStateDirty();
	}

	if (Atmosphere)
	{
		const USkyAtmosphereComponent* DefaultAtmos = GetDefault<USkyAtmosphereComponent>();
		FLinearColor RayleighColor = DefaultAtmos ? DefaultAtmos->RayleighScattering : FLinearColor(0.175287f, 0.409607f, 1.0f);
		FLinearColor MieColor = DefaultAtmos ? DefaultAtmos->MieScattering : FLinearColor(1.0f, 1.0f, 1.0f);
		float MieExpDist = DefaultAtmos ? DefaultAtmos->MieExponentialDistribution : 1.2f;

		if (Recipe.StormSkyAtmosBlend > 1.e-3f)
		{
			const float SB = FMath::Clamp(Recipe.StormSkyAtmosBlend, 0.0f, 1.0f);
			RayleighColor = FMath::Lerp(RayleighColor, Recipe.StormRayleighColor, SB);
			MieColor = FMath::Lerp(MieColor, Recipe.StormMieColor, SB);
			MieExpDist = FMath::Lerp(MieExpDist, Recipe.StormMieExpDist, SB);
		}
		else if (!bCloudsVisible)
		{
			if (WeatherStateHint == TourAtmosphere::ETourResolvedWeatherState::Overcast
				|| WeatherStateHint == TourAtmosphere::ETourResolvedWeatherState::LightRain
				|| WeatherStateHint == TourAtmosphere::ETourResolvedWeatherState::HeavyRain)
			{
				RayleighColor = FLinearColor(0.68f, 0.73f, 0.80f);
				MieColor = FLinearColor(0.84f, 0.87f, 0.91f);
				MieExpDist = 7.5f;
			}
			else if (WeatherStateHint == TourAtmosphere::ETourResolvedWeatherState::Cloudy)
			{
				RayleighColor = FLinearColor(0.36f, 0.54f, 0.88f);
				MieColor = FLinearColor(0.94f, 0.96f, 0.99f);
				MieExpDist = 3.2f;
			}
		}

		Atmosphere->SetRayleighScatteringScale(Recipe.RayleighScale);
		Atmosphere->SetRayleighScattering(RayleighColor);
		Atmosphere->SetRayleighExponentialDistribution(8.0f);
		Atmosphere->SetMieScatteringScale(Recipe.MieScatteringScale);
		Atmosphere->SetMieScattering(MieColor);
		Atmosphere->SetMieAbsorptionScale(Recipe.MieAbsorptionScale);
		Atmosphere->SetMieAnisotropy(Recipe.MieAnisotropy);
		Atmosphere->SetMieExponentialDistribution(MieExpDist);
		Atmosphere->SetMultiScatteringFactor(Recipe.MultiScatteringFactor);
		Atmosphere->SetAerialPespectiveViewDistanceScale(Recipe.AerialViewDistanceScale);
		Atmosphere->SetAerialPerspectiveStartDepth(Recipe.AerialStartDepthKm);
		Atmosphere->SetGroundAlbedo(FColor(118, 112, 100, 255));
		Atmosphere->SetSkyLuminanceFactor(Recipe.SkyLuminanceFactor);
		Atmosphere->MarkRenderStateDirty();
	}

	if (SkyLight)
	{
		SkyLight->SetMobility(EComponentMobility::Movable);
		// Visuals 3.0 Wave 1: Static weather keeps RealTimeCapture=false (one-shot 512px capture, 0 ms steady);
		// active Dynamic weather transitions use UE 5.9 time-sliced RealTimeCapture (eliminates 5 s single-frame hitches).
		const bool bWantTimeSliced = bUseTimeSlicedDynamicSky && !bInShowroom;
		if (bWantTimeSliced)
		{
			if (IConsoleVariable* TimeSliceVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.SkyLight.RealTimeReflectionCapture.TimeSlice")))
			{
				if ((TimeSliceVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode && TimeSliceVar->GetInt() != 1)
				{
					TimeSliceVar->Set(1, ECVF_SetByCode);
				}
			}
		}
		if (SkyLight->IsRealTimeCaptureEnabled() != bWantTimeSliced)
		{
			SkyLight->SetRealTimeCapture(bWantTimeSliced);
		}
		SkyLight->SourceType = SLS_CapturedScene;
		if (FIntProperty* ResolutionProp = FindFProperty<FIntProperty>(USkyLightComponent::StaticClass(), TEXT("CubemapResolution")))
		{
			ResolutionProp->SetPropertyValue_InContainer(SkyLight, 512);
		}
		SkyLight->SetIntensity(Recipe.SkyLightIntensity);
		SkyLight->SetLightColor(Recipe.SkyLightColor);
		SkyLight->bLowerHemisphereIsBlack = true;
		SkyLight->SetLowerHemisphereColor(Recipe.LowerHemisphereColor);
		SkyLight->bCloudAmbientOcclusion = bAllowCloudShadows;
		SkyLight->CloudAmbientOcclusionStrength = bAllowCloudShadows ? Recipe.CloudAOStrength : 0.0f;
		SkyLight->MarkRenderStateDirty();
	}

	if (Fog)
	{
		// Visuals 3.1A: Align height-fog Z anchor to per-circuit valley datum (e.g. Spa +32 m
		// across its 0..102.2 m relief) while leaving flat circuits anchored at Z = 0.
		const FVector CurFogLoc = Fog->GetRelativeLocation();
		if (!FMath::IsNearlyEqual(static_cast<float>(CurFogLoc.Z), CircuitPreset.FogBaseHeightCm, 1.0f))
		{
			Fog->SetRelativeLocation(FVector(CurFogLoc.X, CurFogLoc.Y, CircuitPreset.FogBaseHeightCm));
		}
		Fog->SetFogDensity(FMath::Min(Recipe.FogDensity, MaxRainFogDensity));
		Fog->SetFogHeightFalloff(Recipe.FogHeightFalloff);
		Fog->SetStartDistance(FMath::Max(Recipe.FogStartDistanceCm, MinRainFogStartDistanceCm));
		Fog->SetFogMaxOpacity(FMath::Min(Recipe.FogMaxOpacity, MaxRainFogMaxOpacity));
		// Contender A P1-1: Native UE5 SecondFogData valley mist inversion layer (strictly 0 in Clear/Cloudy/Overcast)
		FExponentialHeightFogData SecondData;
		SecondData.FogDensity = bInShowroom ? 0.0f : FMath::Clamp(Recipe.SecondFogDensity, 0.0f, 0.03f);
		SecondData.FogHeightFalloff = FMath::Clamp(Recipe.SecondFogHeightFalloff, 0.005f, 2.0f);
		SecondData.FogHeightOffset = Recipe.SecondFogHeightOffsetCm;
		Fog->SecondFogData = SecondData;
		Fog->SetFogInscatteringColor(FLinearColor::Black);
		Fog->SetDirectionalInscatteringExponent(6.0f);
		Fog->SetDirectionalInscatteringStartDistance(24000.0f);
		Fog->SetDirectionalInscatteringColor(FLinearColor::Black);
		// Item 458 M4: Rain-only cropped VolumetricFog (strictly OFF +0.00 ms in Clear/Cloudy/Overcast/Showroom/Low/Med).
		ApplyRainVolumetricFog(World, Fog, Sun, WeatherStateHint, bInShowroom, Quality);
		Fog->MarkRenderStateDirty();
	}

	if (Clouds || World)
	{
		ApplyCloudRecipe(World, Clouds, Recipe, bCloudsVisible, /*bRecaptureSky=*/false, Quality);
	}

	// Single static one-shot SkyLight recapture strictly when requested and time-sliced capture is not active.
	if (bRecaptureSky && !bUseTimeSlicedDynamicSky && World && World->HasBegunPlay())
	{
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

void FTourLookDev::ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
	const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
	bool bCloudsVisible,
	const TourLookDev::FAtmosphereComponents& Components)
{
	GActiveAtmosphere = ResolvedAtmos;
	GActiveCloudsVisible = bCloudsVisible;
	GActiveCircuitId = CircuitId;

	const TourAtmosphere::ETourResolvedWeatherState State =
		TourAtmosphere::ResolveInitialWeatherState(ResolvedAtmos.Weather);
	// Visuals 3.1A fix: Route through BuildAtmosphereRecipe so bUseCustomSolarArc
	// (-TourSunElevation / -TourSunAzimuth) propagates cleanly into live scene lighting.
	const TourLookDev::FTourAtmosphereRecipe Recipe =
		BuildAtmosphereRecipe(CircuitId, ResolvedAtmos, bCloudsVisible);

	ApplyAtmosphereRecipeLive(
		World, CircuitId, Recipe, bCloudsVisible,
		/*bRecaptureSky=*/true, /*bInShowroom=*/false, State, Components);
}

TourAtmosphere::FTourResolvedAtmosphere FTourLookDev::GetActiveAtmosphere()
{
	return GActiveAtmosphere;
}

float FTourLookDev::GetActiveSolarElevationDeg()
{
	return GActiveSolarElevationDeg;
}

const TCHAR* FTourLookDev::ResolveFilmicLutPath(
	TourTrackRegistry::ETourCircuitId CircuitId,
	TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
	TourLookDev::EPostProcessContext Context)
{
	if (Context == TourLookDev::EPostProcessContext::Showroom)
	{
		return nullptr;
	}
	if (TimeOfDay == TourAtmosphere::ETourResolvedTimeOfDay::Dusk)
	{
		return TEXT("/Game/Rendering/LUTs/T_LUT_Dusk_Endurance.T_LUT_Dusk_Endurance");
	}
	if (TimeOfDay == TourAtmosphere::ETourResolvedTimeOfDay::Morning)
	{
		return TEXT("/Game/Rendering/LUTs/T_LUT_Morning_Crisp.T_LUT_Morning_Crisp");
	}
	switch (CircuitId)
	{
	case TourTrackRegistry::ETourCircuitId::SpaFrancorchamps:
		return TEXT("/Game/Rendering/LUTs/T_LUT_Spa_Ardennes.T_LUT_Spa_Ardennes");
	case TourTrackRegistry::ETourCircuitId::SuzukaGP:
		return TEXT("/Game/Rendering/LUTs/T_LUT_Suzuka_Autumn.T_LUT_Suzuka_Autumn");
	case TourTrackRegistry::ETourCircuitId::MonzaGP:
		return TEXT("/Game/Rendering/LUTs/T_LUT_Monza_Parkland.T_LUT_Monza_Parkland");
	case TourTrackRegistry::ETourCircuitId::SilverstoneGP:
	default:
		return TEXT("/Game/Rendering/LUTs/T_LUT_Silverstone_Day.T_LUT_Silverstone_Day");
	}
}

float FTourLookDev::ResolveFilmicLutIntensity(TourLookDev::EPostProcessContext Context)
{
	switch (Context)
	{
	case TourLookDev::EPostProcessContext::OnTrack:         return 0.55f;
	case TourLookDev::EPostProcessContext::CircuitShowcase: return 0.45f;
	case TourLookDev::EPostProcessContext::Showroom:
	default:                                                return 0.0f;
	}
}

namespace TourLookDevLutInternal
{
	static void ApplyFilmicLutToPostProcess(
		FPostProcessSettings& PP,
		TourTrackRegistry::ETourCircuitId CircuitId,
		TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
		TourLookDev::EPostProcessContext Context)
	{
		const TCHAR* LutPath = FTourLookDev::ResolveFilmicLutPath(CircuitId, TimeOfDay, Context);
		const float Intensity = FTourLookDev::ResolveFilmicLutIntensity(Context);
		if (!LutPath || Intensity <= 1.e-4f)
		{
			PP.bOverride_ColorGradingLUT = true;
			PP.ColorGradingLUT = nullptr;
			PP.bOverride_ColorGradingIntensity = true;
			PP.ColorGradingIntensity = 0.0f;
			return;
		}
		static TMap<FString, TWeakObjectPtr<UTexture2D>> CachedLuts;
		const FString Key(LutPath);
		UTexture2D* LutTex = nullptr;
		if (TWeakObjectPtr<UTexture2D>* Found = CachedLuts.Find(Key))
		{
			LutTex = Found->Get();
		}
		if (!LutTex)
		{
			LutTex = LoadObject<UTexture2D>(nullptr, LutPath);
			if (LutTex)
			{
				CachedLuts.Add(Key, LutTex);
			}
		}
		PP.bOverride_ColorGradingLUT = true;
		PP.ColorGradingLUT = LutTex;
		PP.bOverride_ColorGradingIntensity = true;
		PP.ColorGradingIntensity = LutTex ? Intensity : 0.0f;
	}
}

void FTourLookDev::ApplyAtmospherePostProcessForRecipe(
	FPostProcessSettings& PP,
	TourLookDev::EPostProcessContext Context,
	const TourLookDev::FTourAtmosphereRecipe& Recipe,
	TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
	TourAtmosphere::ETourResolvedWeatherState WeatherState,
	TourTrackRegistry::ETourCircuitId CircuitId,
	bool bCloudsVisible)
{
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

	// Apply data-driven per-circuit OnTrack exposure tuning (e.g. Monza GP Lesmo/Serraglio
	// forest tunnel anti-pumping speeds & deeper shadow floor) strictly via FAtmospherePreset;
	// Silverstone/Spa/Suzuka defaults match ConfigureCameraPostProcess bit-for-bit.
	const TourTrackRegistry::FAtmospherePreset& CircuitPreset = TourTrackRegistry::ById(CircuitId).Atmosphere;
	if (Context == TourLookDev::EPostProcessContext::OnTrack)
	{
		PP.AutoExposureBias += CircuitPreset.OnTrackExposureBiasOffset;
		PP.AutoExposureSpeedUp = CircuitPreset.OnTrackAutoExposureSpeedUp;
		PP.AutoExposureSpeedDown = CircuitPreset.OnTrackAutoExposureSpeedDown;
		PP.AutoExposureMinBrightness = CircuitPreset.OnTrackAutoExposureMinBrightness;
		PP.AutoExposureMaxBrightness = CircuitPreset.OnTrackAutoExposureMaxBrightness;
	}

	// Preserve 100% bit-identical Noon + Clear grading baseline when unblended with volumetric clouds active,
	// while still binding the compact per-circuit/ToD filmic LUT (or clearing it strictly in Showroom).
	if (TimeOfDay == ETourResolvedTimeOfDay::Noon
		&& WeatherState == ETourResolvedWeatherState::Clear
		&& bCloudsVisible
		&& FMath::IsNearlyZero(Recipe.OnTrackExposureBiasDelta, 1.e-5f)
		&& FMath::IsNearlyEqual(Recipe.OnTrackFilmToe, 0.46f, 1.e-5f)
		&& FMath::IsNearlyEqual(Recipe.OnTrackBloomThreshold, 1.90f, 1.e-5f)
		&& FMath::IsNearlyEqual(Recipe.LocalExposureShadowContrast, TourRadiometry::OnTrackLocalExposureShadowContrast, 1.e-4f))
	{
		TourLookDevLutInternal::ApplyFilmicLutToPostProcess(PP, CircuitId, TimeOfDay, Context);
		return;
	}

	const bool bIsRain = TourAtmosphere::IsRainWeatherState(WeatherState);

	if (Context == TourLookDev::EPostProcessContext::Showroom)
	{
		// Strict Showroom exposure isolation: rain never pushes indoor exposure above +0.14 EV.
		const float ShowroomDelta = bIsRain
			? FMath::Min(Recipe.ShowroomExposureBiasDelta, MaxShowroomRainExposureBiasDelta)
			: Recipe.ShowroomExposureBiasDelta;
		PP.AutoExposureBias += ShowroomDelta;
		PP.ColorSaturation = FVector4(Recipe.SaturationScale, Recipe.SaturationScale, Recipe.SaturationScale, 1.0f);
		PP.ColorContrast = FVector4(Recipe.ContrastScale, Recipe.ContrastScale, Recipe.ContrastScale, 1.0f);
		PP.ColorGainHighlights = FVector4(
			Recipe.HighlightGainTint.R, Recipe.HighlightGainTint.G, Recipe.HighlightGainTint.B, 1.0f);
		PP.ColorGammaShadows = FVector4(
			Recipe.ShadowGammaTint.R, Recipe.ShadowGammaTint.G, Recipe.ShadowGammaTint.B, 1.0f);
		TourLookDevLutInternal::ApplyFilmicLutToPostProcess(PP, CircuitId, TimeOfDay, Context);
		return;
	}

	if (Context == TourLookDev::EPostProcessContext::CircuitShowcase)
	{
		// Item 553 Option 1A: Unlock CircuitShowcase AutoExposureMinBrightness for rain/overcast/dusk
		// so downward-looking aerial & overview views (100% darkened wet terrain, zero bright sky)
		// never stall against the -0.50 midday EV floor and collapse to midnight black.
		PP.AutoExposureBias += Recipe.ShowcaseExposureBiasDelta;
		PP.AutoExposureMinBrightness = FMath::Min(
			PP.AutoExposureMinBrightness,
			ResolveCircuitShowcaseMinBrightness(TimeOfDay, WeatherState));
		const float ShowcaseSat = FMath::Clamp(Recipe.SaturationScale * (1.05f / 1.03f), 0.90f, 1.08f);
		const float ShowcaseCon = FMath::Clamp(Recipe.ContrastScale * (1.06f / 1.025f), 1.04f, 1.09f);
		PP.ColorSaturation = FVector4(ShowcaseSat, ShowcaseSat, ShowcaseSat, 1.0f);
		PP.ColorContrast = FVector4(ShowcaseCon, ShowcaseCon, ShowcaseCon, 1.0f);
		PP.ColorGainHighlights = FVector4(
			Recipe.HighlightGainTint.R, Recipe.HighlightGainTint.G, Recipe.HighlightGainTint.B, 1.0f);
		PP.ColorGammaShadows = FVector4(
			Recipe.ShadowGammaTint.R, Recipe.ShadowGammaTint.G, Recipe.ShadowGammaTint.B, 1.0f);
		if (bIsRain)
		{
			PP.FilmToe = 0.42f;
		}
		else if (WeatherState == ETourResolvedWeatherState::Overcast)
		{
			PP.FilmToe = 0.45f;
		}
		TourLookDevLutInternal::ApplyFilmicLutToPostProcess(PP, CircuitId, TimeOfDay, Context);
		return;
	}

	// OnTrack context: smoothly driven directly from interpolated Recipe parameters so
	// Dynamic / DryToRain / RainToDry transitions have zero discrete pops at BlendAlpha == 0.5.
	PP.AutoExposureBias += Recipe.OnTrackExposureBiasDelta;
	PP.AutoExposureMinBrightness = FMath::Min(PP.AutoExposureMinBrightness, Recipe.OnTrackAutoExposureMinBrightness);
	PP.ColorSaturation = FVector4(Recipe.SaturationScale, Recipe.SaturationScale, Recipe.SaturationScale, 1.0f);
	PP.ColorContrast = FVector4(Recipe.ContrastScale, Recipe.ContrastScale, Recipe.ContrastScale, 1.0f);
	PP.ColorGainHighlights = FVector4(
		Recipe.HighlightGainTint.R, Recipe.HighlightGainTint.G, Recipe.HighlightGainTint.B, 1.0f);
	PP.ColorGammaShadows = FVector4(
		Recipe.ShadowGammaTint.R, Recipe.ShadowGammaTint.G, Recipe.ShadowGammaTint.B, 1.0f);
	PP.FilmToe = Recipe.OnTrackFilmToe;
	PP.BloomThreshold = Recipe.OnTrackBloomThreshold;
	PP.BloomIntensity = Recipe.OnTrackBloomIntensity;
	PP.BloomSizeScale = Recipe.OnTrackBloomSizeScale;
	PP.bOverride_LocalExposureHighlightContrastScale = true;
	PP.LocalExposureHighlightContrastScale = Recipe.LocalExposureHighlightContrast;
	PP.bOverride_LocalExposureShadowContrastScale = true;
	PP.LocalExposureShadowContrastScale = Recipe.LocalExposureShadowContrast;
	PP.bOverride_LocalExposureBlurredLuminanceBlend = true;
	PP.LocalExposureBlurredLuminanceBlend = (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
		? TourRadiometry::DuskLocalExposureBlurredLumaBlend
		: TourRadiometry::OnTrackLocalExposureBlurredLumaBlend;
	PP.bOverride_LocalExposureDetailStrength = true;
	PP.LocalExposureDetailStrength = TourRadiometry::OnTrackLocalExposureDetailStrength;
	TourLookDevLutInternal::ApplyFilmicLutToPostProcess(PP, CircuitId, TimeOfDay, Context);
}

void FTourLookDev::ApplyAtmospherePostProcess(
	FPostProcessSettings& PP,
	TourLookDev::EPostProcessContext Context,
	const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
	TourTrackRegistry::ETourCircuitId CircuitId,
	bool bCloudsVisible)
{
	const ETourResolvedWeatherState State =
		TourAtmosphere::ResolveInitialWeatherState(ResolvedAtmos.Weather);
	// Visuals 3.1A fix: Route through BuildAtmosphereRecipe so bUseCustomSolarArc
	// (-TourSunElevation / -TourSunAzimuth) propagates cleanly into post-process grading.
	const TourLookDev::FTourAtmosphereRecipe Recipe =
		BuildAtmosphereRecipe(CircuitId, ResolvedAtmos, bCloudsVisible);
	ApplyAtmospherePostProcessForRecipe(
		PP, Context, Recipe, ResolvedAtmos.TimeOfDay, State, CircuitId, bCloudsVisible);
}

void FTourLookDev::ApplyTrackAtmosphere(UWorld* World, TourTrackRegistry::ETourCircuitId CircuitId,
	const TourLookDev::FAtmosphereComponents& Components)
{
	// Forward legacy 2-arg calls directly to the data-driven 5-arg overload so every
	// registered circuit (including Monza GP) resolves its exact FAtmospherePreset
	// without ever silently falling back to Silverstone defaults.
	ApplyTrackAtmosphere(World, CircuitId, GActiveAtmosphere, GActiveCloudsVisible, Components);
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

	// Visuals 3.0 Wave 1: UE 5.9 Local Exposure spatial tone mapping preserves sky/horizon highlights
	// while lifting rear diffusers, wheel arches, and shaded forest/underpass corridors cleanly (~0.06 ms).
	PP.bOverride_LocalExposureHighlightContrastScale = true;
	PP.LocalExposureHighlightContrastScale = TourRadiometry::OnTrackLocalExposureHighlightContrast;
	PP.bOverride_LocalExposureShadowContrastScale = true;
	PP.LocalExposureShadowContrastScale = TourRadiometry::OnTrackLocalExposureShadowContrast;
	PP.bOverride_LocalExposureBlurredLuminanceBlend = true;
	PP.LocalExposureBlurredLuminanceBlend = TourRadiometry::OnTrackLocalExposureBlurredLumaBlend;
	PP.bOverride_LocalExposureDetailStrength = true;
	PP.LocalExposureDetailStrength = TourRadiometry::OnTrackLocalExposureDetailStrength;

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
	// Visuals 3.1A: Native UE 5.9 ACES highlight desaturation (AgX-like smooth rolloff on 820 degC
	// brake rotors, exhaust backfire cores, and tail lamps at +0.00 ms; preserves Showroom 0% clip).
	PP.bOverride_ExpandGamut = true;
	PP.ExpandGamut = TourRadiometry::FilmicExpandGamut;
	PP.bOverride_BlueCorrection = true;
	PP.BlueCorrection = TourRadiometry::FilmicBlueCorrection;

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

	// Visuals 3.0 Wave 3: Safe 0.0 baseline until ApplyCameraOpticalProfile drives physical shutter
	// speed per camera mode (Chase ~1/120 s, TV panning ~1/60 s, restrained Hood, 0 in Showroom/Stability).
	PP.bOverride_MotionBlurAmount = true;
	PP.MotionBlurAmount = 0.f;
	PP.bOverride_MotionBlurMax = true;
	PP.MotionBlurMax = TourCameraOptics::ChaseCloseMaxBlurPct;
	PP.bOverride_MotionBlurTargetFPS = true;
	PP.MotionBlurTargetFPS = FMath::RoundToInt(TourCameraOptics::MotionBlurTargetFps);
	PP.bOverride_MotionBlurPerObjectSize = true;
	PP.MotionBlurPerObjectSize = TourCameraOptics::DefaultPerObjectBlurSize;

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

void FTourLookDev::ApplyCameraOpticalProfile(
	FPostProcessSettings& PP,
	const TourCameraOptics::FCameraOpticalProfile& Profile,
	float BaseBloomIntensity)
{
	PP.bOverride_MotionBlurAmount = true;
	PP.MotionBlurAmount = FMath::Clamp(Profile.MotionBlurAmount, 0.0f, 1.0f);
	PP.bOverride_MotionBlurMax = true;
	PP.MotionBlurMax = FMath::Clamp(Profile.MotionBlurMaxPct, 0.0f, 8.0f);
	PP.bOverride_MotionBlurTargetFPS = true;
	PP.MotionBlurTargetFPS = FMath::RoundToInt(FMath::Max(1.0f, Profile.MotionBlurTargetFpsVal));
	PP.bOverride_MotionBlurPerObjectSize = true;
	PP.MotionBlurPerObjectSize = Profile.MotionBlurPerObjSize;

	// Showroom preserves its explicit framing vignette & MenuStage focal distance; only apply
	// on-track/broadcast DoF, vignette, and bloom modulation for racing / TV cameras.
	if (Profile.Mode == TourCameraOptics::ECameraOpticalMode::Showroom
		|| Profile.Mode == TourCameraOptics::ECameraOpticalMode::CircuitShowcase)
	{
		return;
	}

	PP.bOverride_VignetteIntensity = true;
	PP.VignetteIntensity = Profile.VignetteIntensity;

	if (BaseBloomIntensity >= 0.0f)
	{
		PP.bOverride_BloomIntensity = true;
		PP.BloomIntensity = FMath::Clamp(BaseBloomIntensity * Profile.BloomIntensityScale, 0.0f, 1.5f);
	}

	if (Profile.bEnableTelephotoDof && Profile.FocalDistanceCm > 0.0f)
	{
		PP.bOverride_DepthOfFieldSensorWidth = true;
		PP.DepthOfFieldSensorWidth = Profile.SensorWidthMm;
		PP.bOverride_DepthOfFieldFstop = true;
		PP.DepthOfFieldFstop = Profile.ApertureFstop;
		PP.bOverride_DepthOfFieldFocalDistance = true;
		PP.DepthOfFieldFocalDistance = Profile.FocalDistanceCm;
	}
	else
	{
		PP.bOverride_DepthOfFieldFstop = false;
		PP.bOverride_DepthOfFieldSensorWidth = false;
		PP.bOverride_DepthOfFieldFocalDistance = true;
		PP.DepthOfFieldFocalDistance = 0.0f;
	}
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

	// Visuals 3.0 Wave 1: Subtle Showroom Local Exposure preserves rich studio wheel-arch contrast
	// and guarantees 0% highlight clipping on bright GT3/SU7 paints.
	PP.bOverride_LocalExposureHighlightContrastScale = true;
	PP.LocalExposureHighlightContrastScale = TourRadiometry::ShowroomLocalExposureHighlightContrast;
	PP.bOverride_LocalExposureShadowContrastScale = true;
	PP.LocalExposureShadowContrastScale = TourRadiometry::ShowroomLocalExposureShadowContrast;
	PP.bOverride_LocalExposureBlurredLuminanceBlend = true;
	PP.LocalExposureBlurredLuminanceBlend = TourRadiometry::ShowroomLocalExposureBlurredLumaBlend;
	PP.bOverride_LocalExposureDetailStrength = true;
	PP.LocalExposureDetailStrength = TourRadiometry::ShowroomLocalExposureDetailStrength;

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
	// Visuals 3.1A: Native UE 5.9 ACES highlight desaturation (AgX-like smooth rolloff on 820 degC
	// brake rotors, exhaust backfire cores, and tail lamps at +0.00 ms; preserves Showroom 0% clip).
	PP.bOverride_ExpandGamut = true;
	PP.ExpandGamut = TourRadiometry::FilmicExpandGamut;
	PP.bOverride_BlueCorrection = true;
	PP.BlueCorrection = TourRadiometry::FilmicBlueCorrection;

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
	PP.LumenMaxRoughnessToTraceReflections = ShowroomMaxRoughnessToTraceReflections;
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
	static IConsoleVariable* FrontLayerAllow = Console.FindConsoleVariable(TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"));
	static IConsoleVariable* MaxRoughClamp = Console.FindConsoleVariable(TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"));
	static IConsoleVariable* HitLightingForceOpaque = Console.FindConsoleVariable(TEXT("r.Lumen.HardwareRayTracing.HitLighting.ForceOpaque"));
	static IConsoleVariable* SpgDownsample = Console.FindConsoleVariable(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"));
	static const IConsoleVariable* ReflAllow = Console.FindConsoleVariable(TEXT("r.Lumen.Reflections.Allow"));
	static const IConsoleVariable* GiAllow = Console.FindConsoleVariable(TEXT("r.Lumen.DiffuseIndirect.Allow"));
	static const IConsoleVariable* SgRefl = Console.FindConsoleVariable(TEXT("sg.ReflectionQuality"));
	static const IConsoleVariable* SgGi = Console.FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));

	const int32 ReflLevel = SgRefl ? FMath::Clamp(SgRefl->GetInt(), 0, 4) : 3;
	const int32 GiLevel = SgGi ? FMath::Clamp(SgGi->GetInt(), 0, 4) : 3;

	GShowroomHeroRenderingActive = bShowroomHero;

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
				MaxRoughClamp->Set(FMath::Max(MaxRoughClamp->GetFloat(), ShowroomMaxRoughnessToTraceReflections), ECVF_SetByScalability);
			}
			// Perf 2.3 Wave 2.3A (Pillar 2.3-A1): Preserve ForceOpaque=0 in Showroom so close-up
			// hero masked grilles retain exact alpha-tested HWRT reflections (on-track Epic uses 1).
			if (CanModifyScalabilityCvar(HitLightingForceOpaque))
			{
				HitLightingForceOpaque->Set(0, ECVF_SetByScalability);
			}
		}
		// P1.1-B2: Respect active GI scalability tier (Epic @3 -> 32, Ultra @Cine -> 16) rather than
		// clamping Epic down to Ultra's 16 (which overflowed Async Compute SPG by 4.52 ms -> +1.09 ms GPU).
		if (bLumenGiOn && GiLevel >= 2 && CanModifyScalabilityCvar(SpgDownsample))
		{
			constexpr int32 ShowroomScalabilityUltraTier = 4;
			constexpr int32 ShowroomSpgDownsampleEpic = 32;
			constexpr int32 ShowroomSpgDownsampleUltra = 16;
			const FString GiSection = MakeSectionName(TEXT("GlobalIlluminationQuality"), GiLevel);
			int32 TierSpgDownsample = (GiLevel >= ShowroomScalabilityUltraTier)
				? ShowroomSpgDownsampleUltra
				: ShowroomSpgDownsampleEpic;
			if (GConfig)
			{
				GConfig->GetInt(*GiSection, TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), TierSpgDownsample, GScalabilityIni);
			}
			SpgDownsample->Set(TierSpgDownsample, ECVF_SetByScalability);
		}
		// Perf 2.0 Wave 2.1: Reclaim Showroom RenderTargetPool overallocation (VSM 4096 -> 2048 &
		// TSR History 150% -> 100%) while keeping FrontLayerTranslucency glass reflections 100% intact.
		TourVramBudget::ReapplyCurrentScalabilityCaps(/*bInShowroom=*/true, GetActiveUpscalingState().bActiveDlss);
		return;
	}

	// Restore exact active scalability tier values when leaving Showroom.
	const FString ReflSection = MakeSectionName(TEXT("ReflectionQuality"), ReflLevel);
	const FString GiSection = MakeSectionName(TEXT("GlobalIlluminationQuality"), GiLevel);

	int32 TierFrontLayer = (ReflLevel >= 4) ? 1 : 0;
	float TierMaxRough = (ReflLevel >= 4) ? 0.45f : (ReflLevel == 3 ? 0.36f : 0.20f);
	int32 TierForceOpaque = (ReflLevel == 3) ? 1 : 0;
	int32 TierSpgDownsample = (GiLevel >= 4) ? 16 : 32;
	if (GConfig)
	{
		GConfig->GetInt(*ReflSection, TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"), TierFrontLayer, GScalabilityIni);
		GConfig->GetFloat(*ReflSection, TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"), TierMaxRough, GScalabilityIni);
		GConfig->GetInt(*ReflSection, TEXT("r.Lumen.HardwareRayTracing.HitLighting.ForceOpaque"), TierForceOpaque, GScalabilityIni);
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
	if (CanModifyScalabilityCvar(HitLightingForceOpaque))
	{
		HitLightingForceOpaque->Set(TierForceOpaque, ECVF_SetByScalability);
	}
	if (CanModifyScalabilityCvar(SpgDownsample))
	{
		SpgDownsample->Set(TierSpgDownsample, ECVF_SetByScalability);
	}
	TourVramBudget::ReapplyCurrentScalabilityCaps(/*bInShowroom=*/false, GetActiveUpscalingState().bActiveDlss);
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

float FTourLookDev::ResolveShowcaseShadowDistanceCm(
	TourTrackRegistry::ETourCircuitId CircuitId,
	bool bAerialShowcase,
	bool bHighAltitudeOverview)
{
	const TourTrackRegistry::FTourTrackDescriptor& Desc = TourTrackRegistry::ById(CircuitId);
	if (!bAerialShowcase)
	{
		return Desc.Atmosphere.DriveShadowDistanceCm;
	}
	if (!bHighAltitudeOverview)
	{
		return 70000.0f;
	}

	// Menu Helicopter Overview tier: extend directional shadow reach strictly in high-altitude
	// overview so full multi-kilometre circuits (e.g. Monza's 2.4 km Parabolica-to-Lesmo span)
	// receive complete shadows without ever increasing the in-race shadow budget.
	const TourTrackRegistry::FShowcaseCameraPreset& OverviewCam = Desc.ShowcaseCameras[1];
	const float OverviewSlantCm = static_cast<float>(FMath::Sqrt(
		OverviewCam.DistanceCm * OverviewCam.DistanceCm + OverviewCam.AltitudeCm * OverviewCam.AltitudeCm));
	const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(CircuitId);
	const FVector BoundsExtentCm = Survey->BoundsCm.GetExtent();
	const float TrackHalfSpanCm = static_cast<float>(FMath::Sqrt(
		BoundsExtentCm.X * BoundsExtentCm.X + BoundsExtentCm.Y * BoundsExtentCm.Y));
	return FMath::Clamp(OverviewSlantCm + TrackHalfSpanCm + 30000.0f, 260000.0f, 550000.0f);
}

float FTourLookDev::ResolveCircuitShowcaseMinBrightness(
	TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
	TourAtmosphere::ETourResolvedWeatherState WeatherState)
{
	using TourAtmosphere::ETourResolvedTimeOfDay;
	using TourAtmosphere::ETourResolvedWeatherState;
	const bool bDusk = (TimeOfDay == ETourResolvedTimeOfDay::Dusk);
	switch (WeatherState)
	{
	case ETourResolvedWeatherState::HeavyRain:
		return bDusk ? -3.10f : -2.40f;
	case ETourResolvedWeatherState::LightRain:
		return bDusk ? -2.35f : -1.85f;
	case ETourResolvedWeatherState::Overcast:
		return bDusk ? -1.45f : -1.20f;
	case ETourResolvedWeatherState::Cloudy:
	case ETourResolvedWeatherState::Clear:
	default:
		return bDusk ? -1.20f : -0.50f;
	}
}

float FTourLookDev::ResolveShowcaseCloudLayerBottomKm(
	float RecipeBottomKm,
	bool bHighAltitudeOverview,
	float CameraAltitudeCm)
{
	const float SafeBaseKm = (FMath::IsFinite(RecipeBottomKm) && RecipeBottomKm > 0.1f) ? RecipeBottomKm : 1.45f;
	if (!bHighAltitudeOverview || !FMath::IsFinite(CameraAltitudeCm) || CameraAltitudeCm <= 0.0f)
	{
		return SafeBaseKm;
	}
	const float CamAltKm = CameraAltitudeCm / 100000.0f;
	return FMath::Max(SafeBaseKm, CamAltKm + TopDownCloudClearanceKm);
}

void FTourLookDev::SetCircuitShowcaseAtmosphere(UWorld* World, bool bAerialShowcase,
	bool bHighAltitudeOverview, float CameraAltitudeCm)
{
	if (World)
	{
		TourTrackRegistry::ETourCircuitId ActiveCircuit = GActiveCircuitId;
		for (TActorIterator<ATourTrack> TrackIt(World); TrackIt; ++TrackIt)
		{
			if (IsValid(*TrackIt))
			{
				ActiveCircuit = TrackIt->GetTrackId();
				break;
			}
		}
		const TourLookDev::FTourAtmosphereRecipe Recipe =
			BuildAtmosphereRecipe(ActiveCircuit, GActiveAtmosphere, GActiveCloudsVisible);
		const bool bOverviewTier = bAerialShowcase && bHighAltitudeOverview;

		static TMap<TourTrackRegistry::ETourCircuitId, float> LastOverviewCamAltCmByCircuit;
		float ResolvedCamAltCm = CameraAltitudeCm;
		if (bOverviewTier)
		{
			if (FMath::IsFinite(ResolvedCamAltCm) && ResolvedCamAltCm > 0.0f)
			{
				LastOverviewCamAltCmByCircuit.Add(ActiveCircuit, ResolvedCamAltCm);
			}
			else
			{
				const TourTrackRegistry::FShowcaseCameraPreset& OverviewCam =
					TourTrackRegistry::ById(ActiveCircuit).ShowcaseCameras[1];
				const float PresetAltCm = static_cast<float>(OverviewCam.AltitudeCm + FMath::Max(0.0, OverviewCam.TargetCm.Z));
				const float* CachedAlt = LastOverviewCamAltCmByCircuit.Find(ActiveCircuit);
				ResolvedCamAltCm = CachedAlt ? FMath::Max(PresetAltCm, *CachedAlt) : PresetAltCm;
			}
		}
		const float TargetCloudBottomKm = ResolveShowcaseCloudLayerBottomKm(
			Recipe.CloudLayerBottomKm, bOverviewTier, ResolvedCamAltCm);

		bool bAtmosphereChanged = false;
		const float DriveStartDepth = Recipe.AerialStartDepthKm;
		const float DriveViewDistScale = Recipe.AerialViewDistanceScale;
		const float DriveFogDensity = Recipe.FogDensity;
		const float DriveFogStart = Recipe.FogStartDistanceCm;
		const float DriveFogMaxOpacity = Recipe.FogMaxOpacity;

		// Scale aerial & high-altitude overview fog proportionally from the active ToD/Weather recipe
		// rather than resetting to hardcoded sunny midday values.
		const float TargetShadowDist = ResolveShowcaseShadowDistanceCm(ActiveCircuit, bAerialShowcase, bHighAltitudeOverview);
		const float TargetStartDepth = bOverviewTier ? 2.60f : (bAerialShowcase ? 0.90f : DriveStartDepth);
		const float TargetViewDistScale = bOverviewTier
			? FMath::Clamp(DriveViewDistScale * 0.26f, 0.20f, 0.32f)
			: (bAerialShowcase ? FMath::Clamp(DriveViewDistScale * 0.48f, 0.35f, 0.55f) : DriveViewDistScale);
		const float TargetFogDensity = bOverviewTier
			? FMath::Clamp(DriveFogDensity * 0.07f, 0.00010f, 0.00035f)
			: (bAerialShowcase ? FMath::Clamp(DriveFogDensity * 0.18f, 0.00025f, 0.00090f) : DriveFogDensity);
		const float TargetFogStart = bOverviewTier
			? 360000.0f
			: (bAerialShowcase ? FMath::Max(140000.0f, DriveFogStart * 5.0f) : DriveFogStart);
		const float TargetFogMaxOpacity = bOverviewTier
			? FMath::Clamp(DriveFogMaxOpacity * 0.14f, 0.025f, 0.055f)
			: (bAerialShowcase ? FMath::Clamp(DriveFogMaxOpacity * 0.36f, 0.06f, 0.14f) : DriveFogMaxOpacity);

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
				const TCHAR* CmdLine = FCommandLine::Get();
				const bool bFreezeShafts = CmdLine && (FParse::Param(CmdLine, TEXT("TourStability")) || FParse::Param(CmdLine, TEXT("TourSequence")));
				const TourAtmosphere::ETourResolvedWeatherState State =
					TourAtmosphere::ResolveInitialWeatherState(GActiveAtmosphere.Weather);
				const TourCameraOptics::FLightShaftProfile ShaftProfile = TourCameraOptics::ResolveCanopyLightShaftProfile(
					Recipe.SunPitchDeg, State, /*bInShowroom=*/false, bAerialShowcase, bFreezeShafts);
				if (bool(Sun->bEnableLightShaftOcclusion) != ShaftProfile.bEnableOcclusion
					|| bool(Sun->bEnableLightShaftBloom) != ShaftProfile.bEnableBloom)
				{
					Sun->bEnableLightShaftOcclusion = ShaftProfile.bEnableOcclusion;
					Sun->OcclusionMaskDarkness = ShaftProfile.OcclusionMaskDarkness;
					Sun->OcclusionDepthRange = ShaftProfile.OcclusionDepthRangeCm;
					Sun->bEnableLightShaftBloom = ShaftProfile.bEnableBloom;
					Sun->BloomScale = ShaftProfile.BloomScale;
					Sun->BloomThreshold = ShaftProfile.BloomThreshold;
					Sun->BloomMaxBrightness = ShaftProfile.BloomMaxBrightness;
					Sun->MarkRenderStateDirty();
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
				const bool bDisableVolFog = bAerialShowcase && (Fog->bEnableVolumetricFog != 0);
				if (!FMath::IsNearlyEqual(Fog->FogDensity, TargetFogDensity, 1.e-5f) ||
					!FMath::IsNearlyEqual(Fog->StartDistance, TargetFogStart, 1.0f) ||
					!FMath::IsNearlyEqual(Fog->FogMaxOpacity, TargetFogMaxOpacity, 1.e-3f) ||
					bDisableVolFog)
				{
					Fog->SetFogDensity(TargetFogDensity);
					Fog->SetStartDistance(TargetFogStart);
					Fog->SetFogMaxOpacity(TargetFogMaxOpacity);
					if (bDisableVolFog)
					{
						Fog->SetVolumetricFog(false);
					}
					Fog->MarkRenderStateDirty();
					bAtmosphereChanged = true;
				}
			}
			if (UVolumetricCloudComponent* Clouds = Actor->FindComponentByClass<UVolumetricCloudComponent>())
			{
				// Item 553 Option 1A: Lift cloud deck cleanly above TopDown helicopter overview camera
				// (e.g. Spa 2.65 km -> cloud base 3.50 km) and restore exact recipe altitude when leaving.
				if (!FMath::IsNearlyEqual(Clouds->LayerBottomAltitude, TargetCloudBottomKm, 1.e-2f))
				{
					Clouds->SetLayerBottomAltitude(TargetCloudBottomKm);
					Clouds->MarkRenderStateDirty();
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

	if (const ATourCarBody* CarBody = Cast<ATourCarBody>(CarActor))
	{
		ApplyCarGroundingFootprint(Decal, CarBody->Vehicle().ContactFootprint);
	}

	return Decal;
}

void FTourLookDev::ApplyCarGroundingFootprint(
	UDecalComponent* Decal,
	const TourVehicleRegistry::FTourContactFootprintSpec& Footprint)
{
	if (!Decal)
	{
		return;
	}

	// Visuals 3.2A: Keep decal box in exact 1:1 CG-local centimeters (580 x 300 cm)
	// so every GT3 chassis (front/mid/rear-engine) aligns splitter, sills, diffuser,
	// and all 4 tire contact patches without uniform Kestrel stretch distortion.
	Decal->SetRelativeScale3D(FVector::OneVector);
	Decal->SetRelativeLocation(FVector(0.0f, 0.0f, -50.0f));
	Decal->DecalSize = FVector(18.0f, 150.0f, 290.0f);

	UMaterialInstanceDynamic* MID = Cast<UMaterialInstanceDynamic>(Decal->GetDecalMaterial());
	if (!MID)
	{
		if (UMaterialInterface* BaseMat = Decal->GetDecalMaterial())
		{
			MID = UMaterialInstanceDynamic::Create(BaseMat, Decal);
			if (MID)
			{
				Decal->SetDecalMaterial(MID);
			}
		}
	}
	if (!MID)
	{
		return;
	}

	MID->SetVectorParameterValue(TEXT("ChassisCoreBounds"), FLinearColor(
		Footprint.CoreCenterXCm,
		Footprint.CoreHalfLengthCm,
		Footprint.CoreHalfWidthCm,
		Footprint.CoreCornerRadiusCm));
	MID->SetVectorParameterValue(TEXT("AxleLayout"), FLinearColor(
		Footprint.FrontAxleXCm,
		Footprint.RearAxleXCm,
		Footprint.HalfTrackCm,
		Footprint.TirePatchHalfLengthCm));
	MID->SetVectorParameterValue(TEXT("TireAndSkirt"), FLinearColor(
		Footprint.TirePatchHalfWidthCm,
		Footprint.SkirtPaddingCm,
		Footprint.WetSpecularDamp,
		Footprint.WetCoreOpacityBoost));
}

const TourLookDev::FTourAtmosphereRecipe& TourLookDev::FTourAtmosphereRecipeCache::Resolve(
	TourTrackRegistry::ETourCircuitId InCircuitId,
	const TourAtmosphere::FTourResolvedAtmosphere& InAtmosphere,
	bool bInCloudsVisible)
{
	if (!bValid
		|| CircuitId != InCircuitId
		|| bCloudsVisible != bInCloudsVisible
		|| !Atmosphere.VisualEquals(InAtmosphere))
	{
		CircuitId = InCircuitId;
		Atmosphere = InAtmosphere;
		bCloudsVisible = bInCloudsVisible;
		CachedRecipe = FTourLookDev::BuildAtmosphereRecipe(InCircuitId, InAtmosphere, bInCloudsVisible);
		bValid = true;
		++BuildCount;
	}
	return CachedRecipe;
}

void FTourLookDev::SetCloudsVisible(UWorld* World, bool bVisible)
{
	GActiveCloudsVisible = bVisible;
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
		if (!bVisible)
		{
			if (UDirectionalLightComponent* Sun = It->FindComponentByClass<UDirectionalLightComponent>())
			{
				if (Sun->bCastCloudShadows)
				{
					Sun->bCastCloudShadows = false;
					Sun->MarkRenderStateDirty();
				}
			}
			if (USkyLightComponent* SkyLight = It->FindComponentByClass<USkyLightComponent>())
			{
				if (SkyLight->bCloudAmbientOcclusion)
				{
					SkyLight->bCloudAmbientOcclusion = false;
					SkyLight->MarkRenderStateDirty();
				}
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

bool FTourLookDev::IsShowroomHeroRenderingActive()
{
	return GShowroomHeroRenderingActive;
}

TourLookDev::FTourDynamicResConfig FTourLookDev::ResolveDynamicResConfig(
	const TourSettings::FUpscaling& Options, bool bDlssActive, bool bAllowDynamicRes)
{
	TourLookDev::FTourDynamicResConfig Out;
	const float TargetFps = float(FMath::Clamp(Options.DynamicResTargetFps, 30, 240));
	const float MinPct = FMath::IsFinite(Options.DynamicResMinScreenPercentage)
		? FMath::Clamp(Options.DynamicResMinScreenPercentage, 50.0f, 95.0f)
		: 75.0f;
	const float MaxPct = FMath::IsFinite(Options.DynamicResMaxScreenPercentage)
		? FMath::Clamp(Options.DynamicResMaxScreenPercentage, MinPct, 100.0f)
		: 100.0f;

	Out.TargetFps = TargetFps;
	Out.FrameTimeBudgetMs = 1000.0f / TargetFps;
	Out.MinScreenPercentage = MinPct;
	Out.MaxScreenPercentage = MaxPct;

	// Native TSR dynamic resolution activates only when DLSS is not active and dynamic
	// resolution is explicitly enabled for a live non-fixed-step rendering session.
	const bool bEnable = bAllowDynamicRes && !bDlssActive && Options.bDynamicResolution;
	Out.bEnabled = bEnable;
	Out.OperationMode = bEnable ? 2 : 0;
	return Out;
}

void FTourLookDev::ApplyDynamicResCVars(const TourLookDev::FTourDynamicResConfig& Config)
{
	IConsoleManager& Console = IConsoleManager::Get();
	auto SetIntCode = [&](const TCHAR* Name, int32 Val)
	{
		if (IConsoleVariable* Var = Console.FindConsoleVariable(Name))
		{
			if ((Var->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode)
			{
				Var->Set(Val, ECVF_SetByCode);
			}
		}
	};
	auto SetFloatCode = [&](const TCHAR* Name, float Val)
	{
		if (IConsoleVariable* Var = Console.FindConsoleVariable(Name))
		{
			if ((Var->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode)
			{
				Var->Set(Val, ECVF_SetByCode);
			}
		}
	};

	if (Config.bEnabled)
	{
		SetFloatCode(TEXT("r.DynamicRes.MinScreenPercentage"), Config.MinScreenPercentage);
		SetFloatCode(TEXT("r.DynamicRes.MaxScreenPercentage"), Config.MaxScreenPercentage);
		SetFloatCode(TEXT("r.DynamicRes.FrameTimeBudget"), Config.FrameTimeBudgetMs);
		SetFloatCode(TEXT("r.DynamicRes.TargetedGPUHeadRoomPercentage"), Config.TargetedGpuHeadroomPct);
		SetIntCode(TEXT("r.DynamicRes.MinResolutionChangePeriod"), Config.MinResolutionChangePeriod);
		SetFloatCode(TEXT("r.DynamicRes.ChangePercentageThreshold"), Config.ChangePercentageThreshold);
		SetFloatCode(TEXT("r.DynamicRes.IncreaseAmortizationBlendFactor"), Config.IncreaseAmortizationBlend);
		SetIntCode(TEXT("r.DynamicRes.OperationMode"), Config.OperationMode);
	}
	else
	{
		SetIntCode(TEXT("r.DynamicRes.OperationMode"), 0);
	}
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
	// Visuals 3.0 Wave 1: Disable DLSS redundant internal auto-exposure whenever DLSS is active
	// so UnrealTour's TourRadiometry post-process exposure + Local Exposure remains the single
	// authoritative exposure pipeline across TSR and DLSS with zero transition lag.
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
		Result.bDynamicResolutionActive = false;
		Result.DynamicResMinScreenPercentage = Result.AppliedScreenPercentage;
		Result.DynamicResMaxScreenPercentage = Result.AppliedScreenPercentage;
		Result.DynamicResTargetFps = 0.f;
		Result.StatusMessage = bRequestedDlss
			? TEXT("TSR Native (100%) - DLSS unavailable in headless mode")
			: FString::Printf(TEXT("TSR (%.0f%%)"), Result.AppliedScreenPercentage);
		GActiveUpscalingState.ResolvedMode = Result.AppliedMode;
		GActiveUpscalingState.bActiveDlss = false;
		GActiveUpscalingState.bDynamicResolution = false;
		GActiveUpscalingState.DynamicResTargetFps = 0.0f;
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

	// Native TSR dynamic resolution: disabled in fixed-timestep deterministic captures and when DLSS is active.
	const bool bAllowDynRes = !FApp::UseFixedTimeStep() && !FParse::Param(FCommandLine::Get(), TEXT("TourStability"));
	const TourLookDev::FTourDynamicResConfig DynResCfg = ResolveDynamicResConfig(Options, bDlss, bAllowDynRes);
	ApplyDynamicResCVars(DynResCfg);

	if (!DynResCfg.bEnabled && (bRuntimeSwitch || Options.Mode != EUpscaler::Native || bDlss))
	{
		if (IConsoleVariable* ScreenPct = IConsoleManager::Get().FindConsoleVariable(TEXT("r.ScreenPercentage")))
			ScreenPct->Set(Scale, ECVF_SetByCode);
	}

	// Keep VRAM tier & TSR history caps synchronized with active DLSS/Showroom state.
	TourVramBudget::ReapplyCurrentScalabilityCaps(IsShowroomHeroRenderingActive(), bDlss);

	Result.AppliedMode = (bRequestedDlss && !bDlss) ? EUpscaler::Native : Options.Mode;
	Result.AppliedScreenPercentage = DynResCfg.bEnabled ? DynResCfg.MaxScreenPercentage : Scale;
	Result.bDlssActive = bDlss;
	Result.bDynamicResolutionActive = DynResCfg.bEnabled;
	Result.DynamicResMinScreenPercentage = DynResCfg.bEnabled ? DynResCfg.MinScreenPercentage : Result.AppliedScreenPercentage;
	Result.DynamicResMaxScreenPercentage = DynResCfg.bEnabled ? DynResCfg.MaxScreenPercentage : Result.AppliedScreenPercentage;
	Result.DynamicResTargetFps = DynResCfg.bEnabled ? DynResCfg.TargetFps : 0.0f;
	Result.bRayReconstructionActive = bRR;
	Result.bReflexActive = bReflex;
	Result.AppliedFrameGeneration = Multiplier;
	Result.bRequiresRestart = false;

	GActiveUpscalingState.ResolvedMode = Result.AppliedMode;
	GActiveUpscalingState.bActiveDlss = bDlss;
	GActiveUpscalingState.bDynamicResolution = DynResCfg.bEnabled;
	GActiveUpscalingState.DynamicResTargetFps = DynResCfg.bEnabled ? DynResCfg.TargetFps : 0.0f;
	GActiveUpscalingState.bRayReconstruction = bRR;
	GActiveUpscalingState.bReflex = bReflex;
	GActiveUpscalingState.FrameGenMultiplier = Multiplier;
	GActiveUpscalingState.ScreenPercentage = Result.AppliedScreenPercentage;

	TArray<FString> Parts;
	if (DynResCfg.bEnabled)
	{
		Parts.Add(FString::Printf(TEXT("TSR Dynamic (%.0f-%.0f%% @ %.0f FPS)"),
			DynResCfg.MinScreenPercentage, DynResCfg.MaxScreenPercentage, DynResCfg.TargetFps));
	}
	else
	{
		Parts.Add(FString::Printf(TEXT("%s (%.0f%%)"), bDlss ? TEXT("DLSS") : TEXT("TSR"), Scale));
	}
	if (bRR) Parts.Add(TEXT("RR"));
	if (bReflex) Parts.Add(TEXT("Reflex"));
	if (Multiplier > 0) Parts.Add(FString::Printf(TEXT("FG %dx"), Multiplier));
	if (bRequestedDlss && !bDlss) Parts.Add(TEXT("DLSS fallback to TSR"));
	Result.StatusMessage = FString::Join(Parts, TEXT(" + "));

	UE_LOG(LogTemp, Display,
		TEXT("TOUR upscaler=%s scale=%.2f dynres=%d targetFps=%.0f minPct=%.0f maxPct=%.0f RR=%d Reflex=%d FG=%d runtime=%d preset=%d rrPreset=%d"),
		bDlss ? TEXT("DLSS") : (DynResCfg.bEnabled ? TEXT("TSR_DYN") : TEXT("TSR")),
		Result.AppliedScreenPercentage,
		DynResCfg.bEnabled ? 1 : 0,
		DynResCfg.bEnabled ? DynResCfg.TargetFps : 0.0f,
		DynResCfg.bEnabled ? DynResCfg.MinScreenPercentage : Result.AppliedScreenPercentage,
		DynResCfg.bEnabled ? DynResCfg.MaxScreenPercentage : Result.AppliedScreenPercentage,
		bRR, bReflex, Multiplier, bRuntimeSwitch ? 1 : 0,
		AppliedDlssPreset, AppliedRrPreset);
	return Result;
}
