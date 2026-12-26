#include "TourLookDev.h"
#include "../Vehicle/TourCarBody.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/Scene.h"
#include "Misc/AutomationTest.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/Paths.h"

#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourLookDevPerfWaveACTest, "UnrealTour.PerfOverlay.WaveACInvariants",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourLookDevPerfWaveACTest::RunTest(const FString&)
{
	// 1. Static-sun SkyLight one-shot recapture & post-process rear-ghosting preservation.
	{
		USkyLightComponent* SkyLight = NewObject<USkyLightComponent>(GetTransientPackage());
		UDirectionalLightComponent* Sun = NewObject<UDirectionalLightComponent>(GetTransientPackage());
		USkyAtmosphereComponent* Atmosphere = NewObject<USkyAtmosphereComponent>(GetTransientPackage());
		UExponentialHeightFogComponent* Fog = NewObject<UExponentialHeightFogComponent>(GetTransientPackage());
		UVolumetricCloudComponent* Clouds = NewObject<UVolumetricCloudComponent>(GetTransientPackage());

		TourLookDev::FAtmosphereComponents Comps;
		Comps.Sun = Sun;
		Comps.Atmosphere = Atmosphere;
		Comps.SkyLight = SkyLight;
		Comps.Fog = Fog;
		Comps.Clouds = Clouds;
		FTourLookDev::ConfigureWorldAtmosphere(nullptr, Comps);

		TestFalse(TEXT("SkyLight disables continuous RealTimeCapture on static sun"), SkyLight->bRealTimeCapture);
		TestEqual(TEXT("SkyLight uses SLS_CapturedScene for one-shot recapture"),
			static_cast<int32>(SkyLight->SourceType.GetValue()), static_cast<int32>(SLS_CapturedScene));
		TestEqual(TEXT("SkyLight preserves 512px cubemap resolution"), SkyLight->CubemapResolution, 512);
		TestTrue(TEXT("SkyLight preserves intensity 1.50"), FMath::IsNearlyEqual(SkyLight->Intensity, 1.50f, 1.e-3f));
		TestTrue(TEXT("SkyLight preserves cloud AO"), SkyLight->bCloudAmbientOcclusion != 0);

		FPostProcessSettings PP;
		FTourLookDev::ConfigureCameraPostProcess(PP);
		TestTrue(TEXT("1a632da rear-ghosting fix: on-track LumenFinalGatherLightingUpdateSpeed == 2.0"),
			PP.bOverride_LumenFinalGatherLightingUpdateSpeed &&
			FMath::IsNearlyEqual(PP.LumenFinalGatherLightingUpdateSpeed, 2.0f, 1.e-3f));
		TestTrue(TEXT("On-track front-layer translucency reflections remain enabled for player/close cars"),
			PP.bOverride_LumenFrontLayerTranslucencyReflections && PP.LumenFrontLayerTranslucencyReflections);
	}

	// 2. Multi-car distant rival HWRT LOD & glazing gate hysteresis.
	{
		using ETier = ATourCarBody::ERivalDetailTier;

		// Showroom hero car always stays HeroClose regardless of distance.
		TestEqual(TEXT("Showroom hero stays HeroClose at 100 m"),
			ATourCarBody::ComputeDetailTier(10000.0, ETier::HeroClose, true), ETier::HeroClose);

		// Player car & close side-by-side rivals (< 23 m) stay HeroClose.
		TestEqual(TEXT("Chase camera distance (6 m) stays HeroClose"),
			ATourCarBody::ComputeDetailTier(600.0, ETier::HeroClose, false), ETier::HeroClose);
		TestEqual(TEXT("Close rival (19 m) stays HeroClose"),
			ATourCarBody::ComputeDetailTier(1900.0, ETier::HeroClose, false), ETier::HeroClose);
		TestEqual(TEXT("Boundary rival (22 m) stays HeroClose"),
			ATourCarBody::ComputeDetailTier(2200.0, ETier::HeroClose, false), ETier::HeroClose);

		// Crossing > 23 m enters DistantMid; hysteresis keeps DistantMid at 21 m until < 19.5 m.
		TestEqual(TEXT("Rival at 24 m enters DistantMid"),
			ATourCarBody::ComputeDetailTier(2400.0, ETier::HeroClose, false), ETier::DistantMid);
		TestEqual(TEXT("Hysteresis holds DistantMid at 21 m"),
			ATourCarBody::ComputeDetailTier(2100.0, ETier::DistantMid, false), ETier::DistantMid);
		TestEqual(TEXT("Rival closing to 19 m returns to HeroClose"),
			ATourCarBody::ComputeDetailTier(1900.0, ETier::DistantMid, false), ETier::HeroClose);

		// Crossing > 48 m enters DistantFar; hysteresis holds DistantFar at 45 m until < 42 m.
		TestEqual(TEXT("Rival at 50 m enters DistantFar"),
			ATourCarBody::ComputeDetailTier(5000.0, ETier::DistantMid, false), ETier::DistantFar);
		TestEqual(TEXT("Hysteresis holds DistantFar at 45 m"),
			ATourCarBody::ComputeDetailTier(4500.0, ETier::DistantFar, false), ETier::DistantFar);
		TestEqual(TEXT("Rival closing to 40 m drops to DistantMid"),
			ATourCarBody::ComputeDetailTier(4000.0, ETier::DistantFar, false), ETier::DistantMid);
		TestEqual(TEXT("Direct jump from DistantFar to 10 m returns to HeroClose"),
			ATourCarBody::ComputeDetailTier(1000.0, ETier::DistantFar, false), ETier::HeroClose);

		// Invalid distances safely stay HeroClose.
		TestEqual(TEXT("Negative distance defaults to HeroClose"),
			ATourCarBody::ComputeDetailTier(-100.0, ETier::DistantFar, false), ETier::HeroClose);
		TestEqual(TEXT("NaN distance defaults to HeroClose"),
			ATourCarBody::ComputeDetailTier(std::numeric_limits<double>::quiet_NaN(), ETier::DistantFar, false), ETier::HeroClose);
	}

	// 3. Config invariants: Wave C tuning & 1a632da rear-ghosting fix preservation.
	{
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));
		int32 CloudShadowRes = 0, CloudViewSamples = 0, CloudShadowViewSamples = 0;
		int32 FastClamp = 0, MaxFrames = 0;
		float ShortRangeClamp = 0.f, TsrWeightClamp = 0.f;

		TestTrue(TEXT("Cloud ShadowMap.Resolution configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ShadowMap.Resolution"), CloudShadowRes));
		TestEqual(TEXT("Wave C: Cloud ShadowMap.Resolution == 32"), CloudShadowRes, 32);

		TestTrue(TEXT("Cloud ViewRaySampleMaxCount configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ViewRaySampleMaxCount"), CloudViewSamples));
		TestEqual(TEXT("Wave C: Cloud ViewRaySampleMaxCount == 48"), CloudViewSamples, 48);

		TestTrue(TEXT("Cloud Shadow.ViewRaySampleMaxCount configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.Shadow.ViewRaySampleMaxCount"), CloudShadowViewSamples));
		TestEqual(TEXT("Wave C: Cloud Shadow.ViewRaySampleMaxCount == 2"), CloudShadowViewSamples, 2);

		// 1a632da rear-ghosting fix preservation
		TestTrue(TEXT("1a632da: FastUpdateModeUseNeighborhoodClamp present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.FastUpdateModeUseNeighborhoodClamp"), FastClamp));
		TestEqual(TEXT("1a632da: FastUpdateModeUseNeighborhoodClamp == 1"), FastClamp, 1);

		TestTrue(TEXT("1a632da: MaxFramesAccumulated present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.MaxFramesAccumulated"), MaxFrames));
		TestEqual(TEXT("1a632da: MaxFramesAccumulated == 4"), MaxFrames, 4);

		TestTrue(TEXT("1a632da: ShortRangeAO.Temporal.NeighborhoodClampScale present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO.Temporal.NeighborhoodClampScale"), ShortRangeClamp));
		TestTrue(TEXT("1a632da: ShortRangeAO.Temporal.NeighborhoodClampScale == 0.25"),
			FMath::IsNearlyEqual(ShortRangeClamp, 0.25f, 1.e-4f));

		TestTrue(TEXT("1a632da: r.TSR.Velocity.WeightClampingSampleCount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.Velocity.WeightClampingSampleCount"), TsrWeightClamp));
		TestTrue(TEXT("1a632da: r.TSR.Velocity.WeightClampingSampleCount == 2.0"),
			FMath::IsNearlyEqual(TsrWeightClamp, 2.0f, 1.e-4f));

		FConfigFile ScalabilityIni;
		ScalabilityIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultScalability.ini"));
		int32 EpicDownsample = 0, CineDownsample = 0, EpicSmrt = 0, CineSmrt = 0;

		TestTrue(TEXT("Epic Reflection DownsampleFactor present"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.DownsampleFactor"), EpicDownsample));
		TestEqual(TEXT("Wave C: Epic Reflection DownsampleFactor == 2"), EpicDownsample, 2);

		TestTrue(TEXT("Cine Reflection DownsampleFactor present"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.DownsampleFactor"), CineDownsample));
		TestEqual(TEXT("Cine Reflection DownsampleFactor preserved == 1"), CineDownsample, 1);

		TestTrue(TEXT("Epic VSM SMRT SamplesPerRayDirectional present"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.SMRT.SamplesPerRayDirectional"), EpicSmrt));
		TestEqual(TEXT("Wave C: Epic VSM SMRT SamplesPerRayDirectional == 3"), EpicSmrt, 3);

		TestTrue(TEXT("Cine VSM SMRT SamplesPerRayDirectional present"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@Cine"), TEXT("r.Shadow.Virtual.SMRT.SamplesPerRayDirectional"), CineSmrt));
		TestEqual(TEXT("Cine VSM SMRT SamplesPerRayDirectional preserved == 4"), CineSmrt, 4);
	}

	return !HasAnyErrors();
}

#endif
