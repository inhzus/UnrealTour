#include "TourLookDev.h"
#include "../Menu/TourMenuStage.h"
#include "../Vehicle/TourCarBody.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/RectLightComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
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
		TestTrue(TEXT("Item 237: Sun BloomScale tightened to 0.012"),
			FMath::IsNearlyEqual(Sun->BloomScale, 0.012f, 1.e-4f));
		TestTrue(TEXT("Item 237: Sun BloomThreshold raised to 5.0"),
			FMath::IsNearlyEqual(Sun->BloomThreshold, 5.0f, 1.e-3f));
		TestTrue(TEXT("Item 237: SkyLight LowerHemisphereColor darkened to (0.16, 0.15, 0.135)"),
			FMath::IsNearlyEqual(SkyLight->LowerHemisphereColor.R, 0.16f, 1.e-3f) &&
			FMath::IsNearlyEqual(SkyLight->LowerHemisphereColor.G, 0.15f, 1.e-3f) &&
			FMath::IsNearlyEqual(SkyLight->LowerHemisphereColor.B, 0.135f, 1.e-3f));

		FPostProcessSettings PP;
		FTourLookDev::ConfigureCameraPostProcess(PP);
		TestTrue(TEXT("1a632da rear-ghosting fix: on-track LumenFinalGatherLightingUpdateSpeed == 2.0"),
			PP.bOverride_LumenFinalGatherLightingUpdateSpeed &&
			FMath::IsNearlyEqual(PP.LumenFinalGatherLightingUpdateSpeed, 2.0f, 1.e-3f));
		TestTrue(TEXT("On-track front-layer translucency reflections remain enabled for player/close cars"),
			PP.bOverride_LumenFrontLayerTranslucencyReflections && PP.LumenFrontLayerTranslucencyReflections);
		TestTrue(TEXT("Item 237: On-track BloomIntensity == 0.22"),
			PP.bOverride_BloomIntensity && FMath::IsNearlyEqual(PP.BloomIntensity, 0.22f, 1.e-3f));
		TestTrue(TEXT("Item 237: On-track BloomThreshold == 1.90"),
			PP.bOverride_BloomThreshold && FMath::IsNearlyEqual(PP.BloomThreshold, 1.90f, 1.e-3f));
		TestTrue(TEXT("Item 237: On-track BloomSizeScale == 2.0"),
			PP.bOverride_BloomSizeScale && FMath::IsNearlyEqual(PP.BloomSizeScale, 2.0f, 1.e-3f));
		TestTrue(TEXT("Item 237: On-track FilmToe == 0.46"),
			PP.bOverride_FilmToe && FMath::IsNearlyEqual(PP.FilmToe, 0.46f, 1.e-3f));
		TestTrue(TEXT("Item 237: On-track AutoExposureBias == 0.24"),
			PP.bOverride_AutoExposureBias && FMath::IsNearlyEqual(PP.AutoExposureBias, 0.24f, 1.e-3f));
	}

	// 2. Multi-car distant rival HWRT LOD & glazing gate hysteresis (Item 237: 35/30 m and 65/58 m)
	//    plus moving rival M_ContactAO speed/distance attenuation.
	{
		using ETier = ATourCarBody::ERivalDetailTier;

		// Showroom hero car always stays HeroClose regardless of distance.
		TestEqual(TEXT("Showroom hero stays HeroClose at 100 m"),
			ATourCarBody::ComputeDetailTier(10000.0, ETier::HeroClose, true), ETier::HeroClose);

		// Player car & close drafting rivals (<= 35 m) stay HeroClose with zero proxy rebuilds mid-draft.
		TestEqual(TEXT("Chase camera distance (6 m) stays HeroClose"),
			ATourCarBody::ComputeDetailTier(600.0, ETier::HeroClose, false), ETier::HeroClose);
		TestEqual(TEXT("Close rival (25 m) stays HeroClose"),
			ATourCarBody::ComputeDetailTier(2500.0, ETier::HeroClose, false), ETier::HeroClose);
		TestEqual(TEXT("Drafting boundary rival (34 m) stays HeroClose"),
			ATourCarBody::ComputeDetailTier(3400.0, ETier::HeroClose, false), ETier::HeroClose);

		// Crossing > 35 m enters DistantMid; hysteresis holds DistantMid at 32 m until < 30 m.
		TestEqual(TEXT("Rival at 36 m enters DistantMid"),
			ATourCarBody::ComputeDetailTier(3600.0, ETier::HeroClose, false), ETier::DistantMid);
		TestEqual(TEXT("Hysteresis holds DistantMid at 32 m"),
			ATourCarBody::ComputeDetailTier(3200.0, ETier::DistantMid, false), ETier::DistantMid);
		TestEqual(TEXT("Rival closing to 29 m returns to HeroClose"),
			ATourCarBody::ComputeDetailTier(2900.0, ETier::DistantMid, false), ETier::HeroClose);

		// Crossing > 65 m enters DistantFar; hysteresis holds DistantFar at 61 m until < 58 m.
		TestEqual(TEXT("Rival at 66 m enters DistantFar"),
			ATourCarBody::ComputeDetailTier(6600.0, ETier::DistantMid, false), ETier::DistantFar);
		TestEqual(TEXT("Hysteresis holds DistantFar at 61 m"),
			ATourCarBody::ComputeDetailTier(6100.0, ETier::DistantFar, false), ETier::DistantFar);
		TestEqual(TEXT("Rival closing to 55 m drops to DistantMid"),
			ATourCarBody::ComputeDetailTier(5500.0, ETier::DistantFar, false), ETier::DistantMid);
		TestEqual(TEXT("Direct jump from DistantFar to 10 m returns to HeroClose"),
			ATourCarBody::ComputeDetailTier(1000.0, ETier::DistantFar, false), ETier::HeroClose);

		// Invalid distances safely stay HeroClose.
		TestEqual(TEXT("Negative distance defaults to HeroClose"),
			ATourCarBody::ComputeDetailTier(-100.0, ETier::DistantFar, false), ETier::HeroClose);
		TestEqual(TEXT("NaN distance defaults to HeroClose"),
			ATourCarBody::ComputeDetailTier(std::numeric_limits<double>::quiet_NaN(), ETier::DistantFar, false), ETier::HeroClose);

		// Item 274: Moving rival M_ContactAO fades cleanly 1.0 -> 0.0 for fast distant non-hero rivals,
		// while preserving 1.0 in Showroom, at grid launch, and on the player/close car.
		TestTrue(TEXT("Showroom hero ContactAO stays 1.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(4000.0, 50.0, true), 1.0f, 1.e-3f));
		TestTrue(TEXT("Player/close car (6 m, 60 m/s) ContactAO stays 1.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(600.0, 60.0, false), 1.0f, 1.e-3f));
		TestTrue(TEXT("Close boundary rival (15 m, 45 m/s) ContactAO stays 1.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(1500.0, 45.0, false), 1.0f, 1.e-3f));
		TestTrue(TEXT("Stationary distant rival at grid launch (40 m, 0 m/s) ContactAO stays 1.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(4000.0, 0.0, false), 1.0f, 1.e-3f));
		TestTrue(TEXT("Slow rolling distant rival (40 m, 4 m/s) ContactAO stays 1.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(4000.0, 4.0, false), 1.0f, 1.e-3f));
		TestTrue(TEXT("Fast mid-range rival (25 m, 26 m/s) ContactAO smoothly attenuated to 0.50"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(2500.0, 26.0, false), 0.50f, 1.e-3f));
		TestTrue(TEXT("Fast distant rival (35 m, 25 m/s) ContactAO fades cleanly to 0.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(3500.0, 25.0, false), 0.0f, 1.e-3f));
		TestTrue(TEXT("Fast distant rival (40 m, 45 m/s) ContactAO fades cleanly to 0.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(4000.0, 45.0, false), 0.0f, 1.e-3f));
		TestTrue(TEXT("Non-finite distance/speed safely preserve ContactAO 1.0"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(std::numeric_limits<double>::quiet_NaN(), 40.0, false), 1.0f, 1.e-3f) &&
			FMath::IsNearlyEqual(ATourCarBody::ComputeContactAOStrength(4000.0, std::numeric_limits<double>::quiet_NaN(), false), 1.0f, 1.e-3f));

		// Item 274: NVIDIA DLSS 4.5 Preset K/M mapping, RR Preset E transformer, and DLSS-G MV dilation.
		TestEqual(TEXT("Item 274: DLSS Quality maps to Preset K (11)"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::DlssQuality), 11);
		TestEqual(TEXT("Item 274: DLSS Balanced maps to Preset K (11)"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::DlssBalanced), 11);
		TestEqual(TEXT("Item 274: DLSS Performance maps to Preset M (13)"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::DlssPerformance), 13);
		TestEqual(TEXT("Item 274: Non-DLSS modes return preset 0"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::Native) +
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::TsrQuality) +
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::TsrBalanced), 0);
		TestEqual(TEXT("Item 274: Ray Reconstruction enabled forces Preset E (5)"),
			FTourLookDev::ResolveDlssRRPreset(true), 5);
		TestEqual(TEXT("Item 274: Ray Reconstruction disabled returns preset 0"),
			FTourLookDev::ResolveDlssRRPreset(false), 0);
		TestFalse(TEXT("Item 274: Ray Reconstruction stays default OFF"),
			TourSettings::FTourSettings{}.bRayReconstruction ||
			TourSettings::FUpscaling{}.bRayReconstruction ||
			TourSettings::ReadDefaultGameUpscaling().bRayReconstruction);
		TestFalse(TEXT("Item 274: DLSS-G MV dilation off when FG disabled"),
			FTourLookDev::ShouldDilateStreamlineMotionVectors(0));
		TestFalse(TEXT("Item 274: DLSS-G MV dilation off when FG == 1"),
			FTourLookDev::ShouldDilateStreamlineMotionVectors(1));
		TestTrue(TEXT("Item 274: DLSS-G MV dilation enabled for FG 2x/3x/4x"),
			FTourLookDev::ShouldDilateStreamlineMotionVectors(2) &&
			FTourLookDev::ShouldDilateStreamlineMotionVectors(3) &&
			FTourLookDev::ShouldDilateStreamlineMotionVectors(4));
	}

	// 3. Config invariants: Wave C tuning & Item 237/274 TSR/Lumen/DLSS-G anti-ghosting calibration.
	{
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));
		int32 CloudShadowRes = 0, CloudViewSamples = 0, CloudShadowViewSamples = 0;
		int32 FastClamp = 0, MaxFrames = 0, TsrSamples = 0, ReflMaxFrames = 0, RejectNormal = 0;
		int32 ShortRangeAO = -1, DilateMV = -1, ScreenTraces = 1, TemporalFilterProbes = 1;
		float MaxFastUpdate = 0.f, FracMoving = 0.f;
		float TsrWeightClamp = 0.f, TsrPixelSpeed = 0.f, TsrShadingSamples = 0.f, ReflClamp = 0.f;

		TestTrue(TEXT("Cloud ShadowMap.Resolution configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ShadowMap.Resolution"), CloudShadowRes));
		TestEqual(TEXT("Wave C: Cloud ShadowMap.Resolution == 32"), CloudShadowRes, 32);

		TestTrue(TEXT("Cloud ViewRaySampleMaxCount configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ViewRaySampleMaxCount"), CloudViewSamples));
		TestEqual(TEXT("Wave C: Cloud ViewRaySampleMaxCount == 48"), CloudViewSamples, 48);

		TestTrue(TEXT("Cloud Shadow.ViewRaySampleMaxCount configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.Shadow.ViewRaySampleMaxCount"), CloudShadowViewSamples));
		TestEqual(TEXT("Wave C: Cloud Shadow.ViewRaySampleMaxCount == 2"), CloudShadowViewSamples, 2);

		// Item 237 TSR anti-ghosting invariants
		TestTrue(TEXT("Item 237: r.TSR.History.SampleCount present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.TSR.History.SampleCount"), TsrSamples));
		TestEqual(TEXT("Item 237: r.TSR.History.SampleCount == 16"), TsrSamples, 16);

		TestTrue(TEXT("1a632da/237: r.TSR.Velocity.WeightClampingSampleCount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.Velocity.WeightClampingSampleCount"), TsrWeightClamp));
		TestTrue(TEXT("1a632da/237: r.TSR.Velocity.WeightClampingSampleCount == 2.0"),
			FMath::IsNearlyEqual(TsrWeightClamp, 2.0f, 1.e-4f));

		TestTrue(TEXT("Item 237: r.TSR.Velocity.WeightClampingPixelSpeed present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.Velocity.WeightClampingPixelSpeed"), TsrPixelSpeed));
		TestTrue(TEXT("Item 237: r.TSR.Velocity.WeightClampingPixelSpeed == 0.35"),
			FMath::IsNearlyEqual(TsrPixelSpeed, 0.35f, 1.e-4f));

		TestTrue(TEXT("Item 237: r.TSR.ShadingRejection.SampleCount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.ShadingRejection.SampleCount"), TsrShadingSamples));
		TestTrue(TEXT("Item 237: r.TSR.ShadingRejection.SampleCount == 1.25"),
			FMath::IsNearlyEqual(TsrShadingSamples, 1.25f, 1.e-4f));

		// Item 237/274 Lumen temporal & Streamline MV anti-ghosting invariants
		TestTrue(TEXT("Item 237: Lumen Reflections MaxFramesAccumulated present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.Reflections.Temporal.MaxFramesAccumulated"), ReflMaxFrames));
		TestEqual(TEXT("Item 237: Lumen Reflections MaxFramesAccumulated == 4"), ReflMaxFrames, 4);

		TestTrue(TEXT("Item 237: Lumen Reflections NeighborhoodClampScale present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.Lumen.Reflections.Temporal.NeighborhoodClampScale"), ReflClamp));
		TestTrue(TEXT("Item 237: Lumen Reflections NeighborhoodClampScale == 0.75"),
			FMath::IsNearlyEqual(ReflClamp, 0.75f, 1.e-4f));

		TestTrue(TEXT("Item 274: r.Lumen.ScreenProbeGather.ShortRangeAO present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.ShortRangeAO"), ShortRangeAO));
		TestEqual(TEXT("Item 274: r.Lumen.ScreenProbeGather.ShortRangeAO == 0"), ShortRangeAO, 0);

		TestTrue(TEXT("Item 274: FastUpdateModeUseNeighborhoodClamp present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.FastUpdateModeUseNeighborhoodClamp"), FastClamp));
		TestEqual(TEXT("Item 274: FastUpdateModeUseNeighborhoodClamp == 1"), FastClamp, 1);

		TestTrue(TEXT("Item 274: ScreenProbeGather MaxFramesAccumulated present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.MaxFramesAccumulated"), MaxFrames));
		TestEqual(TEXT("Item 274: ScreenProbeGather MaxFramesAccumulated == 2"), MaxFrames, 2);

		TestTrue(TEXT("Item 274: ScreenProbeGather RejectBasedOnNormal present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.RejectBasedOnNormal"), RejectNormal));
		TestEqual(TEXT("Item 274: ScreenProbeGather RejectBasedOnNormal == 1"), RejectNormal, 1);

		TestTrue(TEXT("Item 274: ScreenProbeGather MaxFastUpdateModeAmount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.MaxFastUpdateModeAmount"), MaxFastUpdate));
		TestTrue(TEXT("Item 274: ScreenProbeGather MaxFastUpdateModeAmount == 1.0"),
			FMath::IsNearlyEqual(MaxFastUpdate, 1.0f, 1.e-4f));

		TestTrue(TEXT("Item 274: ScreenProbeGather FractionOfLightingMovingForFastUpdateMode present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.FractionOfLightingMovingForFastUpdateMode"), FracMoving));
		TestTrue(TEXT("Item 274: ScreenProbeGather FractionOfLightingMovingForFastUpdateMode == 0.02"),
			FMath::IsNearlyEqual(FracMoving, 0.02f, 1.e-4f));

		TestTrue(TEXT("Item 274: r.Streamline.DilateMotionVectors present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streamline.DilateMotionVectors"), DilateMV));
		TestEqual(TEXT("Item 274: r.Streamline.DilateMotionVectors == 1"), DilateMV, 1);

		// Keep ScreenTraces=1 and TemporalFilterProbes=1 intact (never forced to 0).
		if (EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), ScreenTraces))
		{
			TestEqual(TEXT("Item 274: ScreenProbeGather.ScreenTraces remains enabled (1)"), ScreenTraces, 1);
		}
		if (EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.TemporalFilterProbes"), TemporalFilterProbes))
		{
			TestEqual(TEXT("Item 274: ScreenProbeGather.TemporalFilterProbes remains enabled (1)"), TemporalFilterProbes, 1);
		}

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

		for (const TCHAR* AASection : { TEXT("AntiAliasingQuality@1"), TEXT("AntiAliasingQuality@2"), TEXT("AntiAliasingQuality@3"), TEXT("AntiAliasingQuality@Cine") })
		{
			int32 Resurrection = -1;
			TestTrue(FString::Printf(TEXT("Item 237: %s r.TSR.Resurrection present"), AASection),
				ScalabilityIni.GetInt(AASection, TEXT("r.TSR.Resurrection"), Resurrection));
			TestEqual(FString::Printf(TEXT("Item 237: %s r.TSR.Resurrection == 0"), AASection), Resurrection, 0);
		}
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourLookDevPerfWaveB1Test, "UnrealTour.PerfOverlay.WaveB1MenuInvariants",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourLookDevPerfWaveB1Test::RunTest(const FString&)
{
	// 1. Showroom post-process tuning: 1-bounce / 1.0 quality / 0.45 roughness, DOF disabled,
	//    manual exposure (-0.86 EV) preserved for 0% highlight clipping.
	{
		FPostProcessSettings PP;
		FTourLookDev::ConfigureShowroomPostProcess(PP);
		TestTrue(TEXT("Showroom LumenReflectionQuality == 1.0"),
			PP.bOverride_LumenReflectionQuality && FMath::IsNearlyEqual(PP.LumenReflectionQuality, 1.0f, 1.e-3f));
		TestTrue(TEXT("Showroom LumenMaxReflectionBounces == 1"),
			PP.bOverride_LumenMaxReflectionBounces && PP.LumenMaxReflectionBounces == 1);
		TestTrue(TEXT("Showroom LumenMaxRoughnessToTraceReflections == 0.45"),
			PP.bOverride_LumenMaxRoughnessToTraceReflections && FMath::IsNearlyEqual(PP.LumenMaxRoughnessToTraceReflections, 0.45f, 1.e-3f));
		TestTrue(TEXT("Showroom DOF disabled (FocalDistance == 0)"),
			PP.bOverride_DepthOfFieldFocalDistance && FMath::IsNearlyZero(PP.DepthOfFieldFocalDistance));
		TestFalse(TEXT("Showroom DOF f-stop override disabled"), PP.bOverride_DepthOfFieldFstop);
		TestTrue(TEXT("Showroom manual exposure -0.86 EV preserved"),
			PP.bOverride_AutoExposureBias && FMath::IsNearlyEqual(PP.AutoExposureBias, -0.86f, 1.e-3f));
	}

	// 2. TourMenuStage studio light rig (1 shadow-casting key + non-shadow fill/rim)
	//    and SetShowroomVisible(false)/(true) hiding/restoring gallery + lights cleanly.
	{
		ATourMenuStage* Stage = NewObject<ATourMenuStage>(GetTransientPackage());
		TestNotNull(TEXT("Transient ATourMenuStage constructed"), Stage);
		if (Stage)
		{
			TestTrue(TEXT("ShowroomFocalDistance defaults to 0 (DOF disabled)"),
				FMath::IsNearlyZero(Stage->GetShowroomFocalDistance()));

			TInlineComponentArray<URectLightComponent*> Lights;
			Stage->GetComponents<URectLightComponent>(Lights);
			TestEqual(TEXT("Stage has 6 studio RectLight slots"), Lights.Num(), 6);

			int32 VisibleCount = 0;
			int32 ShadowCount = 0;
			for (const URectLightComponent* L : Lights)
			{
				if (L->IsVisible()) ++VisibleCount;
				if (L->CastShadows) ++ShadowCount;
			}
			TestEqual(TEXT("Showroom default has 3 active studio RectLights"), VisibleCount, 3);
			TestEqual(TEXT("Showroom default has exactly 1 shadow-casting key RectLight"), ShadowCount, 1);

			// Hiding showroom (CIRCUIT) must hide gallery + all studio lights and disable shadows.
			Stage->SetShowroomVisible(false);
			TestFalse(TEXT("IsShowroomVisible reports false"), Stage->IsShowroomVisible());
			if (const UStaticMeshComponent* Gallery = Stage->FindComponentByClass<UStaticMeshComponent>())
			{
				TestFalse(TEXT("ShowroomGallery hidden on CIRCUIT"), Gallery->IsVisible());
				TestTrue(TEXT("ShowroomGallery HiddenInGame on CIRCUIT"), Gallery->bHiddenInGame != 0);
				TestFalse(TEXT("ShowroomGallery CastShadow disabled on CIRCUIT"), Gallery->CastShadow != 0);
				TestFalse(TEXT("ShowroomGallery RayTracing disabled on CIRCUIT"), Gallery->bVisibleInRayTracing != 0);
			}
			for (const URectLightComponent* L : Lights)
			{
				TestFalse(TEXT("All studio RectLights hidden on CIRCUIT"), L->IsVisible());
				TestFalse(TEXT("All studio RectLights shadow-disabled on CIRCUIT"), L->CastShadows != 0);
			}

			// Restoring showroom (HOME/GARAGE/SETTINGS) must restore gallery + 4 active lights (1 shadowed).
			Stage->SetShowroomVisible(true);
			TestTrue(TEXT("IsShowroomVisible reports true"), Stage->IsShowroomVisible());
			if (const UStaticMeshComponent* Gallery = Stage->FindComponentByClass<UStaticMeshComponent>())
			{
				TestTrue(TEXT("ShowroomGallery restored on HOME"), Gallery->IsVisible());
				TestFalse(TEXT("ShowroomGallery not HiddenInGame on HOME"), Gallery->bHiddenInGame != 0);
				TestTrue(TEXT("ShowroomGallery CastShadow restored on HOME"), Gallery->CastShadow != 0);
				TestTrue(TEXT("ShowroomGallery RayTracing restored on HOME"), Gallery->bVisibleInRayTracing != 0);
			}
			int32 RestoredVisible = 0;
			int32 RestoredShadow = 0;
			for (const URectLightComponent* L : Lights)
			{
				if (L->IsVisible()) ++RestoredVisible;
				if (L->CastShadows) ++RestoredShadow;
			}
			TestEqual(TEXT("Showroom restore reactivates 3 studio RectLights"), RestoredVisible, 3);
			TestEqual(TEXT("Showroom restore keeps exactly 1 shadow-casting key RectLight"), RestoredShadow, 1);
		}
	}

	return !HasAnyErrors();
}

#endif
