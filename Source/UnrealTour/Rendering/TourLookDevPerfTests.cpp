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
#include "HAL/IConsoleManager.h"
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
		TestFalse(TEXT("Item 295 (T2.4): Sun LightShaftBloom disabled"), Sun->bEnableLightShaftBloom != 0);
		TestFalse(TEXT("Item 295 (T2.4): Sun LightShaftOcclusion disabled"), Sun->bEnableLightShaftOcclusion != 0);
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
		TestTrue(TEXT("Item 295 (T2.1): on-track LumenFinalGatherLightingUpdateSpeed == 1.0"),
			PP.bOverride_LumenFinalGatherLightingUpdateSpeed &&
			FMath::IsNearlyEqual(PP.LumenFinalGatherLightingUpdateSpeed, 1.0f, 1.e-3f));
		TestFalse(TEXT("Item 295 (T2.2): On-track PP respects scalability FrontLayer translucency setting"),
			PP.bOverride_LumenFrontLayerTranslucencyReflections);
		TestFalse(TEXT("Item 295 (T2.2): On-track PP respects scalability MaxRoughnessToTrace setting"),
			PP.bOverride_LumenMaxRoughnessToTraceReflections);
		TestFalse(TEXT("Item 295 (T3.1): On-track PP respects scalability LumenRayLightingMode setting"),
			PP.bOverride_LumenRayLightingMode);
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

		// Item 295 (T1.6): Rival wheel/caliper HWRT (>18 m off, <15 m on) & caliper visibility (>30 m hidden, <26 m shown).
		TestTrue(TEXT("T1.6: Showroom hero keeps wheel/caliper HWRT enabled at 50 m"),
			ATourCarBody::ComputeWheelRayTracingEnabled(5000.0, false, true));
		TestTrue(TEXT("T1.6: Player/close rival (17 m) keeps wheel/caliper HWRT enabled"),
			ATourCarBody::ComputeWheelRayTracingEnabled(1700.0, true, false));
		TestFalse(TEXT("T1.6: Rival >18 m (19 m) disables wheel/caliper HWRT"),
			ATourCarBody::ComputeWheelRayTracingEnabled(1900.0, true, false));
		TestFalse(TEXT("T1.6: Wheel HWRT hysteresis stays disabled at 16 m"),
			ATourCarBody::ComputeWheelRayTracingEnabled(1600.0, false, false));
		TestTrue(TEXT("T1.6: Rival closing <15 m (14 m) restores wheel/caliper HWRT"),
			ATourCarBody::ComputeWheelRayTracingEnabled(1400.0, false, false));
		TestTrue(TEXT("T1.6: Showroom hero keeps brake calipers visible at 80 m"),
			ATourCarBody::ComputeCaliperVisible(8000.0, false, true));
		TestTrue(TEXT("T1.6: Rival at 29 m keeps brake calipers visible"),
			ATourCarBody::ComputeCaliperVisible(2900.0, true, false));
		TestFalse(TEXT("T1.6: Rival >30 m (31 m) hides brake calipers"),
			ATourCarBody::ComputeCaliperVisible(3100.0, true, false));
		TestFalse(TEXT("T1.6: Caliper visibility hysteresis stays hidden at 28 m"),
			ATourCarBody::ComputeCaliperVisible(2800.0, false, false));
		TestTrue(TEXT("T1.6: Rival closing <26 m (25 m) restores brake calipers"),
			ATourCarBody::ComputeCaliperVisible(2500.0, false, false));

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

		// Item 298/299 (Option A): NVIDIA DLSS 4.5 Preset M (13) across all modes, RR2 Preset F (6),
		// r.NGX.DLSS.AutoExposure = 0 when DLSS is active, and DLSS-G MV dilation.
		TestEqual(TEXT("Item 299: DLSS Quality maps to Preset M (13)"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::DlssQuality), FTourLookDev::DlssPresetM);
		TestEqual(TEXT("Item 299: DLSS Balanced maps to Preset M (13)"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::DlssBalanced), FTourLookDev::DlssPresetM);
		TestEqual(TEXT("Item 299: DLSS Performance maps to Preset M (13)"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::DlssPerformance), FTourLookDev::DlssPresetM);
		TestEqual(TEXT("Item 299: Non-DLSS modes return preset 0"),
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::Native) +
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::TsrQuality) +
			FTourLookDev::ResolveDlssPresetForMode(TourSettings::EUpscaler::TsrBalanced), 0);
		TestEqual(TEXT("Item 299: Ray Reconstruction enabled forces RR2 Preset F (6)"),
			FTourLookDev::ResolveDlssRRPreset(true), FTourLookDev::DlssRRPresetF);
		TestEqual(TEXT("Item 299: Ray Reconstruction disabled returns preset 0"),
			FTourLookDev::ResolveDlssRRPreset(false), 0);
		TestFalse(TEXT("Item 274/299: Ray Reconstruction stays default OFF"),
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

		// Verify ApplyDlssModeCVars sets r.NGX.DLSS.Preset=13 and r.NGX.DLSS.AutoExposure=0 when DLSS is active,
		// and leaves CVars untouched for non-DLSS modes (works in both -NoDLSS and -WithDLSS builds).
		{
			IConsoleManager& ConsoleMgr = IConsoleManager::Get();
			IConsoleVariable* PresetVar = ConsoleMgr.FindConsoleVariable(TEXT("r.NGX.DLSS.Preset"));
			IConsoleVariable* AutoExpVar = ConsoleMgr.FindConsoleVariable(TEXT("r.NGX.DLSS.AutoExposure"));
			const bool bCreatedPreset = (PresetVar == nullptr);
			const bool bCreatedAutoExp = (AutoExpVar == nullptr);
			const int32 PrevPreset = PresetVar ? PresetVar->GetInt() : 0;
			const int32 PrevAutoExp = AutoExpVar ? AutoExpVar->GetInt() : 1;

			if (bCreatedPreset)
			{
				PresetVar = ConsoleMgr.RegisterConsoleVariable(TEXT("r.NGX.DLSS.Preset"), FTourLookDev::DlssPresetK, TEXT("Test mock"), ECVF_Default);
			}
			if (bCreatedAutoExp)
			{
				AutoExpVar = ConsoleMgr.RegisterConsoleVariable(TEXT("r.NGX.DLSS.AutoExposure"), 1, TEXT("Test mock"), ECVF_Default);
			}

			PresetVar->Set(FTourLookDev::DlssPresetK, ECVF_SetByCode);
			AutoExpVar->Set(1, ECVF_SetByCode);
			FTourLookDev::ApplyDlssModeCVars(TourSettings::EUpscaler::Native);
			TestEqual(TEXT("Item 299: Native mode does not override r.NGX.DLSS.AutoExposure"), AutoExpVar->GetInt(), 1);

			for (const TourSettings::EUpscaler Mode : {
				TourSettings::EUpscaler::DlssQuality,
				TourSettings::EUpscaler::DlssBalanced,
				TourSettings::EUpscaler::DlssPerformance })
			{
				PresetVar->Set(FTourLookDev::DlssPresetK, ECVF_SetByCode);
				AutoExpVar->Set(1, ECVF_SetByCode);
				FTourLookDev::ApplyDlssModeCVars(Mode);
				TestEqual(TEXT("Item 299: ApplyDlssModeCVars sets r.NGX.DLSS.Preset == 13 (Preset M)"),
					PresetVar->GetInt(), FTourLookDev::DlssPresetM);
				TestEqual(TEXT("Item 299: ApplyDlssModeCVars sets r.NGX.DLSS.AutoExposure == 0"),
					AutoExpVar->GetInt(), 0);
			}

			if (bCreatedPreset)
			{
				ConsoleMgr.UnregisterConsoleObject(PresetVar, false);
			}
			else
			{
				PresetVar->Set(PrevPreset, ECVF_SetByCode);
			}
			if (bCreatedAutoExp)
			{
				ConsoleMgr.UnregisterConsoleObject(AutoExpVar, false);
			}
			else
			{
				AutoExpVar->Set(PrevAutoExp, ECVF_SetByCode);
			}
		}
	}

	// 3. Config invariants: Item 295 Option B + Item 237/274 TSR/Lumen/DLSS-G anti-ghosting calibration.
	{
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));
		int32 DeadCloudShadowRes = 0, CloudShadowMaxRes = 0, CloudSkyAOMaxRes = 0, CloudShadowSamples = 0;
		int32 CloudViewSamples = 0, CloudShadowViewSamples = 0, StreamPoolSize = 0, StreamAmortize = 0;
		int32 FastClamp = 0, MaxFrames = 0, TsrSamples = 0, TsrThinGeomAntiFlicker = -1, ReflMaxFrames = 0, RejectNormal = 0;
		int32 ShortRangeAO = -1, DilateMV = -1, ScreenTraces = 1, TemporalFilterProbes = 1;
		float MaxFastUpdate = 0.f, FracMoving = 0.f;
		float TsrWeightClamp = 0.f, TsrPixelSpeed = 0.f, TsrShadingSamples = 0.f;
		float TsrFlickerMaxParallax = 0.f, TsrFlickerPeriod = 0.f, ReflClamp = 0.f;

		TestFalse(TEXT("Item 295 (T1.1): Dead CVar ShadowMap.Resolution removed"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ShadowMap.Resolution"), DeadCloudShadowRes));
		TestTrue(TEXT("Item 295 (T1.1): Cloud ShadowMap.MaxResolution configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ShadowMap.MaxResolution"), CloudShadowMaxRes));
		TestEqual(TEXT("Item 295 (T1.1): Cloud ShadowMap.MaxResolution == 64"), CloudShadowMaxRes, 64);

		TestTrue(TEXT("Item 295 (T1.1): Cloud SkyAO.MaxResolution configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.SkyAO.MaxResolution"), CloudSkyAOMaxRes));
		TestEqual(TEXT("Item 295 (T1.1): Cloud SkyAO.MaxResolution == 64"), CloudSkyAOMaxRes, 64);

		TestTrue(TEXT("Item 295 (T1.1): Cloud ShadowMap.RaySampleMaxCount preserved"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ShadowMap.RaySampleMaxCount"), CloudShadowSamples));
		TestEqual(TEXT("Item 295 (T1.1): Cloud ShadowMap.RaySampleMaxCount == 6"), CloudShadowSamples, 6);

		TestTrue(TEXT("Cloud ViewRaySampleMaxCount configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.ViewRaySampleMaxCount"), CloudViewSamples));
		TestEqual(TEXT("P0-2B: Cloud ViewRaySampleMaxCount == 52"), CloudViewSamples, 52);

		TestTrue(TEXT("Cloud Shadow.ViewRaySampleMaxCount configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.VolumetricCloud.Shadow.ViewRaySampleMaxCount"), CloudShadowViewSamples));
		TestEqual(TEXT("P0-2B: Cloud Shadow.ViewRaySampleMaxCount == 4"), CloudShadowViewSamples, 4);

		TestTrue(TEXT("Item 295 (T1.7): r.Streaming.PoolSize configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streaming.PoolSize"), StreamPoolSize));
		TestEqual(TEXT("Item 295 (T1.7): r.Streaming.PoolSize == 2048"), StreamPoolSize, 2048);

		TestTrue(TEXT("Item 295 (T1.7): r.Streaming.AmortizeCPUToGPUCopy configured"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streaming.AmortizeCPUToGPUCopy"), StreamAmortize));
		TestEqual(TEXT("Item 295 (T1.7): r.Streaming.AmortizeCPUToGPUCopy == 1"), StreamAmortize, 1);

		// Item 298/299 (Option A) surgical TSR anti-ghosting invariants
		TestTrue(TEXT("Item 299: r.TSR.History.SampleCount present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.TSR.History.SampleCount"), TsrSamples));
		TestEqual(TEXT("Item 299: r.TSR.History.SampleCount == 10"), TsrSamples, 10);

		TestTrue(TEXT("Item 299: r.TSR.Velocity.WeightClampingSampleCount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.Velocity.WeightClampingSampleCount"), TsrWeightClamp));
		TestTrue(TEXT("Item 299: r.TSR.Velocity.WeightClampingSampleCount == 1.5"),
			FMath::IsNearlyEqual(TsrWeightClamp, 1.5f, 1.e-4f));

		TestTrue(TEXT("Item 299: r.TSR.Velocity.WeightClampingPixelSpeed present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.Velocity.WeightClampingPixelSpeed"), TsrPixelSpeed));
		TestTrue(TEXT("Item 299: r.TSR.Velocity.WeightClampingPixelSpeed == 0.15"),
			FMath::IsNearlyEqual(TsrPixelSpeed, 0.15f, 1.e-4f));

		TestTrue(TEXT("Item 299: r.TSR.ShadingRejection.SampleCount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.ShadingRejection.SampleCount"), TsrShadingSamples));
		TestTrue(TEXT("Item 299: r.TSR.ShadingRejection.SampleCount == 1.0"),
			FMath::IsNearlyEqual(TsrShadingSamples, 1.0f, 1.e-4f));

		TestTrue(TEXT("Item 299: r.TSR.ShadingRejection.Flickering.MaxParallaxVelocity present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.ShadingRejection.Flickering.MaxParallaxVelocity"), TsrFlickerMaxParallax));
		TestTrue(TEXT("Item 299: r.TSR.ShadingRejection.Flickering.MaxParallaxVelocity == 0.35"),
			FMath::IsNearlyEqual(TsrFlickerMaxParallax, 0.35f, 1.e-4f));

		TestTrue(TEXT("Item 299: r.TSR.ShadingRejection.Flickering.Period present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.TSR.ShadingRejection.Flickering.Period"), TsrFlickerPeriod));
		TestTrue(TEXT("Item 299: r.TSR.ShadingRejection.Flickering.Period == 1.5"),
			FMath::IsNearlyEqual(TsrFlickerPeriod, 1.5f, 1.e-4f));

		TestTrue(TEXT("Item 299: r.TSR.ThinGeometryDetection.AntiFlickering present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.TSR.ThinGeometryDetection.AntiFlickering"), TsrThinGeomAntiFlicker));
		TestEqual(TEXT("Item 299: r.TSR.ThinGeometryDetection.AntiFlickering == 0"), TsrThinGeomAntiFlicker, 0);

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

		TestTrue(TEXT("Item 653: FastUpdateModeUseNeighborhoodClamp present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.FastUpdateModeUseNeighborhoodClamp"), FastClamp));
		TestEqual(TEXT("Item 653: FastUpdateModeUseNeighborhoodClamp == 0"), FastClamp, 0);

		TestTrue(TEXT("Item 653: ScreenProbeGather MaxFramesAccumulated present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.MaxFramesAccumulated"), MaxFrames));
		TestEqual(TEXT("Item 653: ScreenProbeGather MaxFramesAccumulated == 8"), MaxFrames, 8);

		TestTrue(TEXT("Item 653: ScreenProbeGather RejectBasedOnNormal present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.RejectBasedOnNormal"), RejectNormal));
		TestEqual(TEXT("Item 653: ScreenProbeGather RejectBasedOnNormal == 0"), RejectNormal, 0);

		TestTrue(TEXT("Item 653: ScreenProbeGather MaxFastUpdateModeAmount present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.MaxFastUpdateModeAmount"), MaxFastUpdate));
		TestTrue(TEXT("Item 653: ScreenProbeGather MaxFastUpdateModeAmount == 0.9"),
			FMath::IsNearlyEqual(MaxFastUpdate, 0.9f, 1.e-4f));

		TestTrue(TEXT("Item 653: ScreenProbeGather FractionOfLightingMovingForFastUpdateMode present"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.Temporal.FractionOfLightingMovingForFastUpdateMode"), FracMoving));
		TestTrue(TEXT("Item 653: ScreenProbeGather FractionOfLightingMovingForFastUpdateMode == 0.1"),
			FMath::IsNearlyEqual(FracMoving, 0.1f, 1.e-4f));

		TestTrue(TEXT("Item 274: r.Streamline.DilateMotionVectors present"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streamline.DilateMotionVectors"), DilateMV));
		TestEqual(TEXT("Item 274: r.Streamline.DilateMotionVectors == 1"), DilateMV, 1);

		// Item 653: ScreenProbeGather.ScreenTraces must be tier-aware in DefaultScalability.ini,
		// not globally overridden in DefaultEngine.ini; TemporalFilterProbes remains enabled.
		TestFalse(TEXT("Item 653: DefaultEngine.ini does not hard-override ScreenProbeGather.ScreenTraces"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), ScreenTraces));
		if (EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Lumen.ScreenProbeGather.TemporalFilterProbes"), TemporalFilterProbes))
		{
			TestEqual(TEXT("Item 274: ScreenProbeGather.TemporalFilterProbes remains enabled (1)"), TemporalFilterProbes, 1);
		}

		FConfigFile ScalabilityIni;
		ScalabilityIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultScalability.ini"));
		int32 EpicDownsample = 0, CineDownsample = 0, EpicSmrtRays = 0, EpicSmrtSamples = 0, CineSmrt = 0;
		int32 EpicContactShadows = 0, EpicFrontLayer = -1, CineFrontLayer = -1;
		int32 EpicSpgDown = 0, CineSpgDown = 0, EpicRadCache = 0, EpicProbesBudget = 0;
		int32 EpicIrrFmt = -1, EpicStoch = -1, EpicFoliageBackface = -1, EpicTransVolGrid = 0, EpicTraceVol = -1;
		int32 EpicHitLight = -1, HighHitLight = -1;
		int32 MedSpgScreenTraces = -1, HighSpgScreenTraces = -1, EpicSpgScreenTraces = -1, CineSpgScreenTraces = -1;
		int32 EpicTsrR11 = -1, EpicTsrHistPct = -1, EpicTsrFlicker = -1, CineTsrHistPct = -1, CineTsrFlicker = -1;
		int32 EpicTsrUpd = -1, EpicTsrRej = -1, EpicSceneFmt = 0, EpicLightShaft = -1;
		int32 EpicTexPool = 0, EpicTexAmortize = 0;
		float EpicMaxRough = 0.f, CineMaxRough = 0.f, EpicVsmBias = -99.f, EpicVsmBiasMov = -99.f;

		// Item 295 (T2.1 + T1.4 + T3.1): GlobalIlluminationQuality@3 (Optimized Epic) & @Cine (Ultra) & @2 (High)
		TestTrue(TEXT("Item 295: Epic GI ScreenProbeGather.DownsampleFactor == 32"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), EpicSpgDown) && EpicSpgDown == 32);
		TestTrue(TEXT("Item 295: Epic GI RadianceCache.ProbeResolution == 16"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.RadianceCache.ProbeResolution"), EpicRadCache) && EpicRadCache == 16);
		TestTrue(TEXT("Item 295: Epic GI NumProbesToTraceBudget == 100"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.RadianceCache.NumProbesToTraceBudget"), EpicProbesBudget) && EpicProbesBudget == 100);
		TestTrue(TEXT("Item 295: Epic GI IrradianceFormat == 1"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.IrradianceFormat"), EpicIrrFmt) && EpicIrrFmt == 1);
		TestTrue(TEXT("Item 295: Epic GI StochasticInterpolation == 1"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.StochasticInterpolation"), EpicStoch) && EpicStoch == 1);
		TestTrue(TEXT("Item 295: Epic GI TwoSidedFoliageBackfaceDiffuse == 0"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.TwoSidedFoliageBackfaceDiffuse"), EpicFoliageBackface) && EpicFoliageBackface == 0);
		TestTrue(TEXT("Item 295: Epic GI TranslucencyVolume.GridPixelSize == 64"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.TranslucencyVolume.GridPixelSize"), EpicTransVolGrid) && EpicTransVolGrid == 64);
		TestTrue(TEXT("Item 295: Epic GI TranslucencyVolume.TraceFromVolume == 0"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.TranslucencyVolume.TraceFromVolume"), EpicTraceVol) && EpicTraceVol == 0);
		TestTrue(TEXT("Item 295: Epic keeps HitLighting.Allowed == 1 for car paint reflections"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.HardwareRayTracing.HitLighting.Allowed"), EpicHitLight) && EpicHitLight == 1);
		TestTrue(TEXT("Item 295 (T3.1): High tier differentiates HitLighting.Allowed == 0"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@2"), TEXT("r.Lumen.HardwareRayTracing.HitLighting.Allowed"), HighHitLight) && HighHitLight == 0);
		TestTrue(TEXT("Item 295 (T3.1): Ultra (@Cine) preserves ScreenProbeGather.DownsampleFactor == 16"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@Cine"), TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), CineSpgDown) && CineSpgDown == 16);
		// Item 653: Tier-aware ScreenProbeGather.ScreenTraces (0 on HWRT Epic/Ultra, 1 on non-HWRT Medium/High).
		TestTrue(TEXT("Item 653: Medium (@1) keeps ScreenProbeGather.ScreenTraces == 1 (no HWRT)"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@1"), TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), MedSpgScreenTraces) && MedSpgScreenTraces == 1);
		TestTrue(TEXT("Item 653: High (@2) keeps ScreenProbeGather.ScreenTraces == 1 (no HWRT)"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@2"), TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), HighSpgScreenTraces) && HighSpgScreenTraces == 1);
		TestTrue(TEXT("Item 653: Epic (@3) disables ScreenProbeGather.ScreenTraces == 0 (HWRT active)"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@3"), TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), EpicSpgScreenTraces) && EpicSpgScreenTraces == 0);
		TestTrue(TEXT("Item 653: Ultra (@Cine) disables ScreenProbeGather.ScreenTraces == 0 (HWRT active)"),
			ScalabilityIni.GetInt(TEXT("GlobalIlluminationQuality@Cine"), TEXT("r.Lumen.ScreenProbeGather.ScreenTraces"), CineSpgScreenTraces) && CineSpgScreenTraces == 0);

		// Item 295 (T2.2) + Visuals 3.0 Wave 2: ReflectionQuality@3 (Optimized Epic) & @Cine (Ultra)
		TestTrue(TEXT("Epic Reflection DownsampleFactor == 2"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.DownsampleFactor"), EpicDownsample) && EpicDownsample == 2);
		TestTrue(TEXT("Item 295: Epic FrontLayer.Allow == 0"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"), EpicFrontLayer) && EpicFrontLayer == 0);
		TestTrue(TEXT("Visuals 3.0 Wave 2: Epic MaxRoughnessToTraceClamp == 0.36 (closes RadianceCache cliff)"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"), EpicMaxRough) && FMath::IsNearlyEqual(EpicMaxRough, 0.36f, 1.e-4f));
		float EpicRadCacheMin = 0.f;
		TestTrue(TEXT("Perf 2.3A: Epic RadianceCache.MinRoughness == 0.18 (< MaxRoughnessToTraceClamp, >= 0.16)"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.RadianceCache.MinRoughness"), EpicRadCacheMin) && FMath::IsNearlyEqual(EpicRadCacheMin, 0.18f, 1.e-4f));
		TestTrue(TEXT("Ultra (@Cine) Reflection DownsampleFactor preserved == 1"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.DownsampleFactor"), CineDownsample) && CineDownsample == 1);
		TestTrue(TEXT("Ultra (@Cine) FrontLayer.Allow preserved == 1"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"), CineFrontLayer) && CineFrontLayer == 1);
		TestTrue(TEXT("Ultra (@Cine) MaxRoughnessToTraceClamp preserved == 0.45"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"), CineMaxRough) && FMath::IsNearlyEqual(CineMaxRough, 0.45f, 1.e-4f));

		// Item 295 (T2.3): ShadowQuality@3 (Optimized Epic) & @Cine (Ultra)
		TestTrue(TEXT("Item 295: Epic keeps ContactShadows == 1"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@3"), TEXT("r.ContactShadows"), EpicContactShadows) && EpicContactShadows == 1);
		TestTrue(TEXT("Item 295: Epic VSM ResolutionLodBiasDirectional == 0.0"),
			ScalabilityIni.GetFloat(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.ResolutionLodBiasDirectional"), EpicVsmBias) && FMath::IsNearlyZero(EpicVsmBias, 1.e-4f));
		TestTrue(TEXT("Item 295: Epic VSM ResolutionLodBiasDirectionalMoving == 0.0"),
			ScalabilityIni.GetFloat(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.ResolutionLodBiasDirectionalMoving"), EpicVsmBiasMov) && FMath::IsNearlyZero(EpicVsmBiasMov, 1.e-4f));
		TestTrue(TEXT("Item 295: Epic VSM SMRT RayCountDirectional == 2"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.SMRT.RayCountDirectional"), EpicSmrtRays) && EpicSmrtRays == 2);
		TestTrue(TEXT("Item 295: Epic VSM SMRT SamplesPerRayDirectional == 2"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.SMRT.SamplesPerRayDirectional"), EpicSmrtSamples) && EpicSmrtSamples == 2);
		TestTrue(TEXT("Ultra (@Cine) VSM SMRT SamplesPerRayDirectional preserved == 4"),
			ScalabilityIni.GetInt(TEXT("ShadowQuality@Cine"), TEXT("r.Shadow.Virtual.SMRT.SamplesPerRayDirectional"), CineSmrt) && CineSmrt == 4);

		// Item 295 (T1.3 + T2.4 + T1.7) + Item 299 (Option A TSR H150/Flickering=1): TSR, SceneColor, LightShafts, Texture Streaming Pool
		TestTrue(TEXT("Item 295: Epic TSR History.R11G11B10 == 1"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@3"), TEXT("r.TSR.History.R11G11B10"), EpicTsrR11) && EpicTsrR11 == 1);
		TestTrue(TEXT("Item 299: Epic TSR History.ScreenPercentage == 150"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@3"), TEXT("r.TSR.History.ScreenPercentage"), EpicTsrHistPct) && EpicTsrHistPct == 150);
		TestTrue(TEXT("Item 299: Epic TSR ShadingRejection.Flickering == 1"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@3"), TEXT("r.TSR.ShadingRejection.Flickering"), EpicTsrFlicker) && EpicTsrFlicker == 1);
		TestTrue(TEXT("Item 299: Ultra (@Cine) TSR History.ScreenPercentage == 150"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@Cine"), TEXT("r.TSR.History.ScreenPercentage"), CineTsrHistPct) && CineTsrHistPct == 150);
		TestTrue(TEXT("Item 299: Ultra (@Cine) TSR ShadingRejection.Flickering == 1"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@Cine"), TEXT("r.TSR.ShadingRejection.Flickering"), CineTsrFlicker) && CineTsrFlicker == 1);
		TestTrue(TEXT("Item 295: Epic TSR History.UpdateQuality == 2"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@3"), TEXT("r.TSR.History.UpdateQuality"), EpicTsrUpd) && EpicTsrUpd == 2);
		TestTrue(TEXT("Item 295: Epic TSR RejectionAntiAliasingQuality == 1"),
			ScalabilityIni.GetInt(TEXT("AntiAliasingQuality@3"), TEXT("r.TSR.RejectionAntiAliasingQuality"), EpicTsrRej) && EpicTsrRej == 1);
		TestTrue(TEXT("Item 295: Epic Effects SceneColorFormat == 3"),
			ScalabilityIni.GetInt(TEXT("EffectsQuality@3"), TEXT("r.SceneColorFormat"), EpicSceneFmt) && EpicSceneFmt == 3);
		TestTrue(TEXT("Visuals 3.0 Wave 3: Epic PostProcess LightShaftQuality == 1 (Morning/Dusk canopy shafts)"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.LightShaftQuality"), EpicLightShaft) && EpicLightShaft == 1);
		TestTrue(TEXT("Item 295: Epic TextureQuality Streaming.PoolSize == 2048"),
			ScalabilityIni.GetInt(TEXT("TextureQuality@3"), TEXT("r.Streaming.PoolSize"), EpicTexPool) && EpicTexPool == 2048);
		TestTrue(TEXT("Item 295: Epic TextureQuality AmortizeCPUToGPUCopy == 1"),
			ScalabilityIni.GetInt(TEXT("TextureQuality@3"), TEXT("r.Streaming.AmortizeCPUToGPUCopy"), EpicTexAmortize) && EpicTexAmortize == 1);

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
		TestTrue(TEXT("Showroom LumenMaxRoughnessToTraceReflections == ShowroomMaxRoughnessToTraceReflections"),
			PP.bOverride_LumenMaxRoughnessToTraceReflections
			&& FMath::IsNearlyEqual(PP.LumenMaxRoughnessToTraceReflections, FTourLookDev::ShowroomMaxRoughnessToTraceReflections, 1.e-3f));
		TestTrue(TEXT("Item 295: Showroom preserves FrontLayer translucency reflections"),
			PP.bOverride_LumenFrontLayerTranslucencyReflections && PP.LumenFrontLayerTranslucencyReflections);
		TestTrue(TEXT("Item 295: Showroom preserves HitLightingForReflections"),
			PP.bOverride_LumenRayLightingMode && PP.LumenRayLightingMode == ELumenRayLightingModeOverride::HitLightingForReflections);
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

		// Wave 2A: >35 m DistantMid headlight preservation in rain while keeping dry opaque swap.
		TestFalse(TEXT("Wave 2A: DistantMid keeps CloseGlassMaterial when headlights are boosted in rain"),
			ATourCarBody::ShouldUseDistantOpaqueGlass(ATourCarBody::ERivalDetailTier::DistantMid, true));
		TestTrue(TEXT("Wave 2A: DistantMid preserves legacy opaque glass swap in dry daylight"),
			ATourCarBody::ShouldUseDistantOpaqueGlass(ATourCarBody::ERivalDetailTier::DistantMid, false));
	}

	return !HasAnyErrors();
}

#endif
