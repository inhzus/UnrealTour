#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourWeatherSubsystem.h"
#include "TourLookDev.h"
#include "TourExhaustBackfire.h"
#include "TourTireEffects.h"
#include "TourVfxQuadMeshComponent.h"
#include "../Vehicle/TourCarBody.h"
#include "../Track/TourTrackRegistry.h"
#include "../Track/TourTrackWetness.h"
#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/TextureLightProfile.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialInstanceConstant.h"
#include "Materials/MaterialParameterCollection.h"
#include "Misc/PackageName.h"
#include "ProceduralMeshComponent.h"

namespace
{
	bool IsWeatherRecipeFinite(const TourLookDev::FTourAtmosphereRecipe& R)
	{
		return FMath::IsFinite(R.SunPitchDeg) && FMath::IsFinite(R.SunYawDeg) &&
			FMath::IsFinite(R.SunIntensityLux) && FMath::IsFinite(R.SunSourceAngleDeg) &&
			FMath::IsFinite(R.RayleighScale) && FMath::IsFinite(R.MieScatteringScale) &&
			FMath::IsFinite(R.SkyLightIntensity) && FMath::IsFinite(R.FogDensity) &&
			FMath::IsFinite(R.FogStartDistanceCm) && FMath::IsFinite(R.FogMaxOpacity) &&
			FMath::IsFinite(R.TargetSkyCoverageFrac) && FMath::IsFinite(R.OnTrackExposureBiasDelta) &&
			FMath::IsFinite(R.ShowroomExposureBiasDelta) && FMath::IsFinite(R.AmbientTempC) &&
			FMath::IsFinite(R.TrackTempC);
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWeatherAtmosphereAndTimelineTest, "UnrealTour.Visuals.Weather.AtmosphereRecipesAndTimeline",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWeatherAtmosphereAndTimelineTest::RunTest(const FString&)
{
	using namespace TourAtmosphere;
	using namespace TourLookDev;
	using namespace TourTrackRegistry;
	using namespace TourWeather;

	const ETourCircuitId Circuits[] = {
		ETourCircuitId::SilverstoneGP,
		ETourCircuitId::SpaFrancorchamps,
		ETourCircuitId::SuzukaGP,
		ETourCircuitId::MonzaGP
	};
	const ETourResolvedTimeOfDay Tods[] = {
		ETourResolvedTimeOfDay::Morning,
		ETourResolvedTimeOfDay::Noon,
		ETourResolvedTimeOfDay::Dusk
	};

	// 1. All 4 circuits x 3 ToD: LightRain & HeavyRain physical monotonicity & safety ceilings.
	for (const ETourCircuitId CircuitId : Circuits)
	{
		for (const ETourResolvedTimeOfDay Tod : Tods)
		{
			const FTourAtmosphereRecipe ClearR     = FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, Tod, ETourResolvedWeatherState::Clear, true);
			const FTourAtmosphereRecipe CloudyR    = FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, Tod, ETourResolvedWeatherState::Cloudy, true);
			const FTourAtmosphereRecipe OvercastR  = FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, Tod, ETourResolvedWeatherState::Overcast, true);
			const FTourAtmosphereRecipe LightRainR = FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, Tod, ETourResolvedWeatherState::LightRain, true);
			const FTourAtmosphereRecipe HeavyRainR = FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, Tod, ETourResolvedWeatherState::HeavyRain, true);

			TestTrue(TEXT("LightRain & HeavyRain recipes finite"),
				IsWeatherRecipeFinite(LightRainR) && IsWeatherRecipeFinite(HeavyRainR));
			TestTrue(TEXT("SunIntensity strictly monotonic Clear > Cloudy > Overcast > LightRain > HeavyRain"),
				ClearR.SunIntensityLux > CloudyR.SunIntensityLux &&
				CloudyR.SunIntensityLux > OvercastR.SunIntensityLux &&
				OvercastR.SunIntensityLux > LightRainR.SunIntensityLux &&
				LightRainR.SunIntensityLux > HeavyRainR.SunIntensityLux &&
				HeavyRainR.SunIntensityLux >= 0.8f);
			constexpr float ExpectedOvercastSunSourceAngleDeg  =  7.5f; // P1.0-C2 calibrated stratus penumbra (deg)
			constexpr float ExpectedLightRainSunSourceAngleDeg =  9.0f; // P1.0-C2 calibrated light-rain penumbra (deg)
			constexpr float ExpectedHeavyRainSunSourceAngleDeg = 10.5f; // P1.0-C2 calibrated heavy-rain penumbra (deg)
			constexpr float SunAngleToleranceDeg = 0.05f;
			TestTrue(TEXT("Sun SourceAngle widens monotonically Overcast(7.5) -> LightRain(9.0) -> HeavyRain(10.5) (P1.0-C2)"),
				FMath::IsNearlyEqual(OvercastR.SunSourceAngleDeg, ExpectedOvercastSunSourceAngleDeg, SunAngleToleranceDeg) &&
				FMath::IsNearlyEqual(LightRainR.SunSourceAngleDeg, ExpectedLightRainSunSourceAngleDeg, SunAngleToleranceDeg) &&
				FMath::IsNearlyEqual(HeavyRainR.SunSourceAngleDeg, ExpectedHeavyRainSunSourceAngleDeg, SunAngleToleranceDeg));
			TestTrue(TEXT("Rain fog density <= 0.0085, opacity <= 0.55, start >= 4500 cm"),
				LightRainR.FogDensity <= FTourLookDev::MaxRainFogDensity + 1e-5f &&
				HeavyRainR.FogDensity <= FTourLookDev::MaxRainFogDensity + 1e-5f &&
				LightRainR.FogMaxOpacity <= FTourLookDev::MaxRainFogMaxOpacity + 1e-5f &&
				HeavyRainR.FogMaxOpacity <= FTourLookDev::MaxRainFogMaxOpacity + 1e-5f &&
				LightRainR.FogStartDistanceCm >= FTourLookDev::MinRainFogStartDistanceCm - 1.0f &&
				HeavyRainR.FogStartDistanceCm >= FTourLookDev::MinRainFogStartDistanceCm - 1.0f);
			TestTrue(TEXT("Showroom exposure bias delta clamped <= +0.14 EV in rain"),
				LightRainR.ShowroomExposureBiasDelta <= FTourLookDev::MaxShowroomRainExposureBiasDelta + 1e-4f &&
				HeavyRainR.ShowroomExposureBiasDelta <= FTourLookDev::MaxShowroomRainExposureBiasDelta + 1e-4f);

			// LerpAtmosphereRecipe endpoints & midpoint monotonicity.
			const FTourAtmosphereRecipe Lerp0 = FTourLookDev::LerpAtmosphereRecipe(ClearR, HeavyRainR, 0.0f);
			const FTourAtmosphereRecipe LerpMid = FTourLookDev::LerpAtmosphereRecipe(ClearR, HeavyRainR, 0.5f);
			const FTourAtmosphereRecipe Lerp1 = FTourLookDev::LerpAtmosphereRecipe(ClearR, HeavyRainR, 1.0f);
			TestTrue(TEXT("Lerp(0) matches A sun intensity"),
				FMath::IsNearlyEqual(Lerp0.SunIntensityLux, ClearR.SunIntensityLux, 1e-4f));
			TestTrue(TEXT("Lerp(1) matches B sun intensity"),
				FMath::IsNearlyEqual(Lerp1.SunIntensityLux, HeavyRainR.SunIntensityLux, 1e-4f));
			TestTrue(TEXT("Lerp(0.5) is finite and strictly between A and B"),
				IsWeatherRecipeFinite(LerpMid) &&
				LerpMid.SunIntensityLux < ClearR.SunIntensityLux &&
				LerpMid.SunIntensityLux > HeavyRainR.SunIntensityLux &&
				LerpMid.FogDensity > ClearR.FogDensity &&
				LerpMid.FogDensity < HeavyRainR.FogDensity);
		}
	}

	// 2. ApplyAtmosphereRecipeLive never enables RealTimeCapture; M4 VolumetricFog is strictly rain-only
	//    (OFF in Clear/Cloudy/Overcast/Showroom/Low/Med, ON & cropped to 55 m in outdoor HeavyRain/LightRain @ Epic).
	{
		UDirectionalLightComponent* Sun = NewObject<UDirectionalLightComponent>(GetTransientPackage());
		USkyAtmosphereComponent* Atmos = NewObject<USkyAtmosphereComponent>(GetTransientPackage());
		USkyLightComponent* SkyLight = NewObject<USkyLightComponent>(GetTransientPackage());
		UExponentialHeightFogComponent* Fog = NewObject<UExponentialHeightFogComponent>(GetTransientPackage());
		UVolumetricCloudComponent* Clouds = NewObject<UVolumetricCloudComponent>(GetTransientPackage());
		FAtmosphereComponents Comps{ Sun, Atmos, SkyLight, Fog, Clouds };

		// M4 Pure VolumetricFog Gate checks:
		TestFalse(TEXT("M4: Clear disables VolumetricFog (+0.00 ms)"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::Clear, false, TourSettings::EQualityPreset::Epic));
		TestFalse(TEXT("M4: Cloudy disables VolumetricFog (+0.00 ms)"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::Cloudy, false, TourSettings::EQualityPreset::Epic));
		TestFalse(TEXT("M4: Overcast disables VolumetricFog (+0.00 ms)"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::Overcast, false, TourSettings::EQualityPreset::Epic));
		TestFalse(TEXT("M4: Showroom disables VolumetricFog even in HeavyRain"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::HeavyRain, true, TourSettings::EQualityPreset::Epic));
		TestFalse(TEXT("M4: Low quality disables VolumetricFog in HeavyRain"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::HeavyRain, false, TourSettings::EQualityPreset::Low));
		TestFalse(TEXT("M4: Medium quality disables VolumetricFog in HeavyRain"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::HeavyRain, false, TourSettings::EQualityPreset::Medium));
		TestTrue(TEXT("M4: Epic LightRain outdoors enables cropped VolumetricFog"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::LightRain, false, TourSettings::EQualityPreset::Epic));
		TestTrue(TEXT("M4: Epic HeavyRain outdoors enables cropped VolumetricFog"),
			FTourLookDev::ShouldEnableRainVolumetricFog(ETourResolvedWeatherState::HeavyRain, false, TourSettings::EQualityPreset::Epic));

		const FTourAtmosphereRecipe HeavyR = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SpaFrancorchamps, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::HeavyRain, true);
		FTourLookDev::ApplyAtmosphereRecipeLive(nullptr, ETourCircuitId::SpaFrancorchamps, HeavyR, true, true, false,
			ETourResolvedWeatherState::HeavyRain, Comps, TourSettings::EQualityPreset::Epic);
		TestFalse(TEXT("ApplyAtmosphereRecipeLive NEVER enables SkyLight bRealTimeCapture"), SkyLight->bRealTimeCapture);
		TestTrue(TEXT("M4: ApplyAtmosphereRecipeLive enables cropped VolumetricFog (55 m) in outdoor HeavyRain @ Epic"),
			Fog->bEnableVolumetricFog != 0 && FMath::IsNearlyEqual(Fog->VolumetricFogDistance, FTourLookDev::RainVolumetricFogViewDistanceCm, 1.0f));
		constexpr float ExpectedHeavyRainSunSourceAngleDeg = 10.5f; // P1.0-C2 calibrated heavy-rain penumbra (deg)
		constexpr float SunAngleToleranceDeg = 0.05f;
		TestTrue(TEXT("ApplyAtmosphereRecipeLive applies HeavyRain SourceAngle 10.5 deg (P1.0-C2)"),
			FMath::IsNearlyEqual(Sun->LightSourceAngle, ExpectedHeavyRainSunSourceAngleDeg, SunAngleToleranceDeg));

		// Applying Clear restores VolumetricFog strictly OFF (+0.00 ms).
		const FTourAtmosphereRecipe ClearR = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SpaFrancorchamps, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear, true);
		FTourLookDev::ApplyAtmosphereRecipeLive(nullptr, ETourCircuitId::SpaFrancorchamps, ClearR, true, false, false,
			ETourResolvedWeatherState::Clear, Comps, TourSettings::EQualityPreset::Epic);
		TestFalse(TEXT("M4: Clear weather strictly turns Fog bEnableVolumetricFog OFF"), Fog->bEnableVolumetricFog != 0);

		FPostProcessSettings BaseShowroom, RainShowroom, RainTrack;
		FTourLookDev::ConfigureShowroomPostProcess(BaseShowroom);
		FTourLookDev::ApplyAtmospherePostProcessForRecipe(RainShowroom, EPostProcessContext::Showroom, HeavyR,
			ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::HeavyRain, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Showroom HeavyRain exposure delta strictly <= +0.14 EV above baseline"),
			RainShowroom.AutoExposureBias <= BaseShowroom.AutoExposureBias + FTourLookDev::MaxShowroomRainExposureBiasDelta + 1e-4f);

		FTourLookDev::ApplyAtmospherePostProcessForRecipe(RainTrack, EPostProcessContext::OnTrack, HeavyR,
			ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::HeavyRain, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Item 446 Q4: HeavyRain OnTrack FilmToe == 0.40, BloomThreshold == 0.85, AutoExposureMinBrightness <= -2.10"),
			FMath::IsNearlyEqual(RainTrack.FilmToe, 0.40f, 1e-4f) &&
			FMath::IsNearlyEqual(RainTrack.BloomThreshold, 0.85f, 1e-4f) &&
			RainTrack.BloomIntensity >= 0.40f &&
			RainTrack.AutoExposureMinBrightness <= -2.09f);

		FPostProcessSettings LightRainTrack;
		const FTourAtmosphereRecipe LightR = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::MonzaGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::LightRain, true);
		FTourLookDev::ApplyAtmospherePostProcessForRecipe(LightRainTrack, EPostProcessContext::OnTrack, LightR,
			ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::LightRain, ETourCircuitId::MonzaGP, true);
		TestTrue(TEXT("Item 446 Q4: LightRain OnTrack FilmToe == 0.42, BloomThreshold == 1.05, AutoExposureMinBrightness <= -1.50"),
			FMath::IsNearlyEqual(LightRainTrack.FilmToe, 0.42f, 1e-4f) &&
			FMath::IsNearlyEqual(LightRainTrack.BloomThreshold, 1.05f, 1e-4f) &&
			LightRainTrack.AutoExposureMinBrightness <= -1.49f);
	}

	// 3. Throttled static SkyLight recapture gate (|dCloud| >= 0.12 && dt >= 5.0 s).
	TestFalse(TEXT("SkyRecapture blocked when |dCloud| < 0.12"), ShouldRecaptureSkyThrottled(0.25f, 0.15f, 8.0f));
	TestFalse(TEXT("SkyRecapture blocked when dt < 5.0 s"), ShouldRecaptureSkyThrottled(0.60f, 0.15f, 4.9f));
	TestTrue(TEXT("SkyRecapture allowed when |dCloud| >= 0.12 && dt >= 5.0 s"), ShouldRecaptureSkyThrottled(0.275f, 0.15f, 5.0f));

	// 4. Weather timeline determinism across static + dynamic presets.
	{
		const FDynamicPhaseEval ClearEv = EvaluateWeatherTimeline(ETourWeather::Clear, 60.0f);
		const FDynamicPhaseEval LightEv = EvaluateWeatherTimeline(ETourWeather::LightRain, 60.0f);
		const FDynamicPhaseEval HeavyEv = EvaluateWeatherTimeline(ETourWeather::HeavyRain, 60.0f);
		TestEqual(TEXT("Clear timeline RainIntensity == 0"), ClearEv.RainIntensity, 0.0f);
		TestTrue(TEXT("LightRain timeline RainIntensity in [0.30, 0.55]"), LightEv.RainIntensity >= 0.30f && LightEv.RainIntensity <= 0.55f);
		TestTrue(TEXT("HeavyRain timeline RainIntensity >= 0.90"), HeavyEv.RainIntensity >= 0.90f);

		const FDynamicPhaseEval DryToRain0 = EvaluateWeatherTimeline(ETourWeather::DryToRain, 0.0f, 42u, ETourWeatherRate::Rate4x);
		const FDynamicPhaseEval DryToRainEnd = EvaluateWeatherTimeline(ETourWeather::DryToRain, 400.0f, 42u, ETourWeatherRate::Rate4x);
		TestTrue(TEXT("DryToRain starts dry and finishes raining"),
			DryToRain0.RainIntensity < 0.05f && DryToRainEnd.RainIntensity > 0.70f);

		const FDynamicPhaseEval RainToDry0 = EvaluateWeatherTimeline(ETourWeather::RainToDry, 0.0f, 42u, ETourWeatherRate::Rate4x);
		const FDynamicPhaseEval RainToDryEnd = EvaluateWeatherTimeline(ETourWeather::RainToDry, 400.0f, 42u, ETourWeatherRate::Rate4x);
		TestTrue(TEXT("RainToDry starts raining and finishes dry"),
			RainToDry0.RainIntensity >= 0.30f && RainToDryEnd.RainIntensity < 0.05f);

		const FDynamicPhaseEval DynA = EvaluateWeatherTimeline(ETourWeather::Dynamic, 125.0f, 777u, ETourWeatherRate::Rate1x);
		const FDynamicPhaseEval DynB = EvaluateWeatherTimeline(ETourWeather::Dynamic, 125.0f, 777u, ETourWeatherRate::Rate1x);
		TestTrue(TEXT("Dynamic timeline deterministic for identical seed & time"),
			FMath::IsNearlyEqual(DynA.RainIntensity, DynB.RainIntensity, 1e-6f) &&
			FMath::IsNearlyEqual(DynA.CloudCoverage, DynB.CloudCoverage, 1e-6f) &&
			DynA.CurrentState == DynB.CurrentState);
	}

	// 5. Telephoto FOV attenuation & context-aware M_PP_RainLens gating.
	{
		TestTrue(TEXT("CameraFovScale at 75 deg == 1.0"), FMath::IsNearlyEqual(ComputeCameraFovScale(75.0f), 1.0f, 1e-3f));
		TestTrue(TEXT("CameraFovScale at 24 deg telephoto ~= 0.32"), FMath::IsNearlyEqual(ComputeCameraFovScale(24.0f), 24.0f / 75.0f, 0.02f));

		float BlendW = -1.f, LensW = -1.f, ClearR = -1.f;
		// Showroom strictly 0 even under HeavyRain + DraftSpray
		ComputeRainLensBlend(1.0f, 1.0f, true, false, false, true, false, false, BlendW, LensW, ClearR);
		TestEqual(TEXT("RainLens strictly 0 in Showroom"), BlendW, 0.0f);
		// CircuitShowcase strictly 0
		ComputeRainLensBlend(1.0f, 1.0f, false, true, false, true, false, false, BlendW, LensW, ClearR);
		TestEqual(TEXT("RainLens strictly 0 in CircuitShowcase"), BlendW, 0.0f);
		// RenderStability strictly 0
		ComputeRainLensBlend(1.0f, 1.0f, false, false, true, true, false, false, BlendW, LensW, ClearR);
		TestEqual(TEXT("RainLens strictly 0 in RenderStability"), BlendW, 0.0f);
		// Dry strictly 0
		ComputeRainLensBlend(0.0f, 0.0f, false, false, false, true, false, false, BlendW, LensW, ClearR);
		TestEqual(TEXT("RainLens strictly 0 when dry"), BlendW, 0.0f);
		// Hood view active in rain with 55% clear center
		ComputeRainLensBlend(0.85f, 0.2f, false, false, false, true, false, false, BlendW, LensW, ClearR);
		TestTrue(TEXT("Hood view activates RainLens in rain with ClearRadius == 0.55"),
			BlendW > 0.5f && FMath::IsNearlyEqual(ClearR, Constants::HoodClearRadius, 1e-3f));
		// Distant TV rig (non-LowKerb) strictly 0; near LowKerb active
		ComputeRainLensBlend(0.85f, 0.0f, false, false, false, false, true, false, BlendW, LensW, ClearR);
		TestEqual(TEXT("Long telephoto TV rig disables RainLens"), BlendW, 0.0f);
		ComputeRainLensBlend(0.85f, 0.0f, false, false, false, false, true, true, BlendW, LensW, ClearR);
		TestTrue(TEXT("Near LowKerb/RearReceding TV rig activates RainLens"), BlendW > 0.3f);
		// Item 446 Q2: HeavyRain Close Chase activates subtle refractive edge droplets keeping central 65% clear
		ComputeRainLensBlend(0.95f, 0.0f, false, false, false, false, false, false, BlendW, LensW, ClearR);
		TestTrue(TEXT("HeavyRain Close Chase enables subtle edge RainLens keeping 65% center clear"),
			BlendW > 0.5f && LensW > 0.15f && FMath::IsNearlyEqual(ClearR, Constants::ChaseClearRadius, 1e-3f));
		// LightRain clean-air Chase stays clear until drafting
		ComputeRainLensBlend(0.38f, 0.0f, false, false, false, false, false, false, BlendW, LensW, ClearR);
		TestEqual(TEXT("LightRain clean-air Close Chase disables RainLens"), BlendW, 0.0f);
	}

	// 6. Item 458 M8: Dynamic wind gusts & subtle distant in-cloud sheet lightning + thunder cadence (25-45 s).
	{
		float GustDry = -1.f, GustStormA = -1.f, GustStormB = -1.f;
		const FVector3f WindDry = EvaluateWindGust(12.0f, 0.0f, 42u, GustDry);
		const FVector3f WindStormA = EvaluateWindGust(12.0f, 1.0f, 42u, GustStormA);
		const FVector3f WindStormB = EvaluateWindGust(21.0f, 1.0f, 42u, GustStormB);
		TestTrue(TEXT("M8: Dry wind gust alpha == 0"), FMath::IsNearlyZero(GustDry, 1e-4f));
		TestTrue(TEXT("M8: HeavyRain wind speed exceeds dry wind & varies across gust cycle"),
			WindStormA.Size2D() > WindDry.Size2D() &&
			!FMath::IsNearlyEqual(WindStormA.X, WindStormB.X, 0.05f));

		// Lightning strictly OFF in Clear, LightRain, Showroom, or when toggled OFF.
		const FStormLightningEval OffDry = EvaluateStormLightning(40.0f, 0.0f, true, false, 42u);
		const FStormLightningEval OffLight = EvaluateStormLightning(40.0f, 0.45f, true, false, 42u);
		const FStormLightningEval OffShowroom = EvaluateStormLightning(40.0f, 1.0f, true, true, 42u);
		const FStormLightningEval OffToggle = EvaluateStormLightning(40.0f, 1.0f, false, false, 42u);
		TestTrue(TEXT("M8: Lightning strictly 0 in Clear/LightRain/Showroom/Disabled"),
			OffDry.FlashAlpha == 0.0f && OffDry.ThunderEventId == 0u &&
			OffLight.FlashAlpha == 0.0f && OffLight.ThunderEventId == 0u &&
			OffShowroom.FlashAlpha == 0.0f && OffShowroom.ThunderEventId == 0u &&
			OffToggle.FlashAlpha == 0.0f && OffToggle.ThunderEventId == 0u);

		// In HeavyRain across 120 s, at least 2 flashes occur with cadence strictly in [25, 45] s and delayed thunder.
		bool bSawFlash = false;
		uint32 MaxThunderId = 0u;
		bool bIntervalsValid = true;
		for (int32 Step = 0; Step < 2400; ++Step)
		{
			const float T = float(Step) * 0.05f;
			const FStormLightningEval Ev = EvaluateStormLightning(T, 1.0f, true, false, 42u);
			if (Ev.FlashAlpha > 0.4f) bSawFlash = true;
			if (Ev.ThunderEventId > MaxThunderId) MaxThunderId = Ev.ThunderEventId;
			if (Ev.NextIntervalS < Constants::LightningMinIntervalS - 1e-3f
				|| Ev.NextIntervalS > Constants::LightningMaxIntervalS + 1e-3f)
			{
				bIntervalsValid = false;
			}
		}
		TestTrue(TEXT("M8: HeavyRain triggers distant in-cloud lightning flashes over 120 s"), bSawFlash);
		TestTrue(TEXT("M8: HeavyRain fires >= 2 delayed distant thunder events over 120 s"), MaxThunderId >= 2u);
		TestTrue(TEXT("M8: Lightning intervals strictly within [25, 45] s"), bIntervalsValid);
	}

	// 7. Visuals 2.2B Wave 1: Dusk+HeavyRain SkyLight safety cap, Dusk dry headlights, runtime dynamic PP
	//    interpolation (dirty threshold + RainLensMID preservation), and LightRain dry/wet hierarchy.
	{
		// 7a. Item 553 Option 3A: Dusk + HeavyRain/Cloudy/Overcast SkyLight & exposure safety bounds across all 4 circuits.
		for (const ETourCircuitId CircuitId : Circuits)
		{
			const FTourAtmosphereRecipe DuskHeavy = FTourLookDev::BuildAtmosphereRecipeForState(
				CircuitId, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::HeavyRain, true);
			const FTourAtmosphereRecipe DuskCloudy = FTourLookDev::BuildAtmosphereRecipeForState(
				CircuitId, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::Cloudy, true);
			const FTourAtmosphereRecipe DuskOvercast = FTourLookDev::BuildAtmosphereRecipeForState(
				CircuitId, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::Overcast, true);
			TestTrue(TEXT("Item 553 3A: Dusk+HeavyRain SkyLightIntensity converged into [2.25, 2.60] (eliminates sky/ground inversion)"),
				DuskHeavy.SkyLightIntensity >= 2.25f && DuskHeavy.SkyLightIntensity <= 2.60f);
			TestTrue(TEXT("Item 553 3A: Dusk+Cloudy & Dusk+Overcast SkyLight restrained (<= 1.85 / <= 2.15) to eliminate chalk-white trackside"),
				DuskCloudy.SkyLightIntensity <= 1.85f && DuskOvercast.SkyLightIntensity <= 2.15f);
			TestTrue(TEXT("Item 553 3A: Dusk OnTrackExposureBiasDelta <= +0.24 EV across Cloudy/Overcast/HeavyRain"),
				DuskHeavy.OnTrackExposureBiasDelta <= FTourLookDev::MaxDuskRainOnTrackExposureBiasDelta + 1e-4f &&
				DuskCloudy.OnTrackExposureBiasDelta <= FTourLookDev::MaxDuskDryOnTrackExposureBiasDelta + 1e-4f &&
				DuskOvercast.OnTrackExposureBiasDelta <= FTourLookDev::MaxDuskDryOnTrackExposureBiasDelta + 1e-4f);
			TestTrue(TEXT("Visuals 2.2B: HeavyRain CloudTracingMaxDistanceKm == 32.0 km"),
				FMath::IsNearlyEqual(DuskHeavy.CloudTracingMaxDistanceKm, 32.0f, 1e-2f));
		}

		// 7b. Dusk dry ComputeVehicleLightingFlags enables headlights (1.45..1.65) without FIA rain light.
		float RainLight = -1.f, HeadBoost = -1.f;
		ComputeVehicleLightingFlags(ETourResolvedWeatherState::Clear, 0.0f, 0.0f, false, RainLight, HeadBoost, ETourResolvedTimeOfDay::Noon);
		TestTrue(TEXT("Noon+Clear keeps headlights off (1.0) and FIA rain light off (0.0)"),
			FMath::IsNearlyEqual(RainLight, 0.0f, 1e-4f) && FMath::IsNearlyEqual(HeadBoost, 1.0f, 1e-4f));

		for (const ETourResolvedWeatherState DryWx : {
			ETourResolvedWeatherState::Clear,
			ETourResolvedWeatherState::Cloudy,
			ETourResolvedWeatherState::Overcast })
		{
			ComputeVehicleLightingFlags(DryWx, 0.0f, 0.0f, false, RainLight, HeadBoost, ETourResolvedTimeOfDay::Dusk);
			TestTrue(TEXT("Visuals 2.2B: Dusk dry enables HeadlightBoost in [1.45, 1.65] while keeping FIA rain light off"),
				FMath::IsNearlyEqual(RainLight, 0.0f, 1e-4f) && HeadBoost >= 1.45f && HeadBoost <= 1.65f);
		}
		ComputeVehicleLightingFlags(ETourResolvedWeatherState::Clear, 0.0f, 0.0f, true, RainLight, HeadBoost, ETourResolvedTimeOfDay::Dusk);
		TestTrue(TEXT("Visuals 2.2B: Showroom suppresses Dusk dry HeadlightBoost to 1.0"),
			FMath::IsNearlyEqual(HeadBoost, 1.0f, 1e-4f));

		// 7c. Runtime dynamic PP interpolation dirty-check (|dBlendAlpha| >= 0.015) & RainLensMID preservation.
		UTourWeatherSubsystem* WxSub = NewObject<UTourWeatherSubsystem>(GetTransientPackage());
		UCameraComponent* Cam = NewObject<UCameraComponent>(GetTransientPackage());
		if (TestNotNull(TEXT("Transient UTourWeatherSubsystem created"), WxSub) &&
			TestNotNull(TEXT("Transient UCameraComponent created"), Cam))
		{
			// Attach RainLensMID to camera WeightedBlendables before running dynamic PP updates.
			WxSub->EnsureRainLensOnCameraForTest(Cam, 0.80f, 0.55f, 0.65f, 0.20f);
			UMaterialInstanceDynamic* LensMid = WxSub->GetRainLensMID();
			const int32 InitialBlendables = Cam->PostProcessSettings.WeightedBlendables.Array.Num();
			TestTrue(TEXT("RainLensMID attached to camera WeightedBlendables"),
				LensMid != nullptr && InitialBlendables >= 1);

			const FTourAtmosphereRecipe CloudyR = FTourLookDev::BuildAtmosphereRecipeForState(
				ETourCircuitId::MonzaGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Cloudy, true);
			const FTourAtmosphereRecipe HeavyR = FTourLookDev::BuildAtmosphereRecipeForState(
				ETourCircuitId::MonzaGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::HeavyRain, true);

			FDynamicPhaseEval Phase;
			Phase.FromState = ETourResolvedWeatherState::Cloudy;
			Phase.ToState = ETourResolvedWeatherState::HeavyRain;
			Phase.CurrentState = ETourResolvedWeatherState::Cloudy;
			Phase.BlendAlpha = 0.20f;

			const FTourAtmosphereRecipe Live20 = FTourLookDev::LerpAtmosphereRecipe(CloudyR, HeavyR, 0.20f);
			const bool bApplied1 = WxSub->UpdateDynamicPostProcessIfDirty(
				Cam, EPostProcessContext::OnTrack, Live20, Phase,
				ETourResolvedTimeOfDay::Noon, ETourCircuitId::MonzaGP, true);
			TestTrue(TEXT("Dynamic PP initial update applies cleanly"), bApplied1);
			TestEqual(TEXT("Dynamic PP apply count == 1"), int32(WxSub->GetDynamicPostProcessApplyCount()), 1);

			// Sub-threshold delta (0.008 < 0.015) must skip redundant PP write.
			Phase.BlendAlpha = 0.208f;
			const FTourAtmosphereRecipe Live208 = FTourLookDev::LerpAtmosphereRecipe(CloudyR, HeavyR, 0.208f);
			const bool bAppliedSkip = WxSub->UpdateDynamicPostProcessIfDirty(
				Cam, EPostProcessContext::OnTrack, Live208, Phase,
				ETourResolvedTimeOfDay::Noon, ETourCircuitId::MonzaGP, true);
			TestFalse(TEXT("Dynamic PP skips sub-threshold |dBlendAlpha| < 0.015"), bAppliedSkip);
			TestEqual(TEXT("Dynamic PP apply count stays 1"), int32(WxSub->GetDynamicPostProcessApplyCount()), 1);

			// Above-threshold delta (0.60 - 0.20 >= 0.015) updates exposure/toe/bloom smoothly.
			Phase.BlendAlpha = 0.60f;
			Phase.CurrentState = ETourResolvedWeatherState::HeavyRain;
			const FTourAtmosphereRecipe Live60 = FTourLookDev::LerpAtmosphereRecipe(CloudyR, HeavyR, 0.60f);
			const bool bApplied2 = WxSub->UpdateDynamicPostProcessIfDirty(
				Cam, EPostProcessContext::OnTrack, Live60, Phase,
				ETourResolvedTimeOfDay::Noon, ETourCircuitId::MonzaGP, true);
			TestTrue(TEXT("Dynamic PP updates when |dBlendAlpha| >= 0.015"), bApplied2);
			TestEqual(TEXT("Dynamic PP apply count == 2"), int32(WxSub->GetDynamicPostProcessApplyCount()), 2);
			TestTrue(TEXT("Dynamic PP smoothly interpolates BloomThreshold & FilmToe between Cloudy and HeavyRain"),
				Cam->PostProcessSettings.BloomThreshold > 0.85f && Cam->PostProcessSettings.BloomThreshold < 1.90f &&
				Cam->PostProcessSettings.FilmToe > 0.40f && Cam->PostProcessSettings.FilmToe < 0.46f &&
				Cam->PostProcessSettings.AutoExposureMinBrightness < -1.0f && Cam->PostProcessSettings.AutoExposureMinBrightness > -2.10f);

			// Verify RainLensMID & its weight in WeightedBlendables survived intact!
			bool bFoundLensMid = false;
			float FoundLensWeight = -1.f;
			for (const FWeightedBlendable& B : Cam->PostProcessSettings.WeightedBlendables.Array)
			{
				if (B.Object == LensMid)
				{
					bFoundLensMid = true;
					FoundLensWeight = B.Weight;
					break;
				}
			}
			TestTrue(TEXT("Visuals 2.2B: Dynamic PP strictly preserves RainLensMID in WeightedBlendables"),
				bFoundLensMid && FMath::IsNearlyEqual(FoundLensWeight, 0.80f, 1e-4f));
		}

		// 7d. LightRain wetness hierarchy calibration on Monza (wet ~0.68-0.76, meanMm ~0.35-0.55 mm).
		{
			const TSharedRef<const TourCircuit::FTourCircuitSurvey> Monza =
				TourTrackRegistry::GetSurvey(ETourCircuitId::MonzaGP);
			TourWetness::FTourTrackWetnessSim LightSim;
			LightSim.Initialize(ETourCircuitId::MonzaGP, *Monza, nullptr);

			TourWetness::FWeatherEnvState Env;
			Env.RainRateMmPerHr = 4.5f;
			Env.AmbientTempC = 17.0f;
			Env.DryTrackTempC = 19.0f;
			Env.WaterTempC = 14.0f;
			Env.RelativeHumidity = 0.92f;
			Env.WindSpeedMps = 2.2f;
			Env.SolarIrradiance = 0.12f;
			Env.CloudCover = 0.94f;
			Env.bWetActive = 1u;

			LightSim.SeedRealisticRainWetness(0.50f, 0.06f, 0.14f, 0.20f, Env);
			for (int32 Step = 0; Step < 12; ++Step)
			{
				LightSim.StepFixed20Hz(Env);
			}
			const float LightWet = LightSim.GetMeanSurfaceWetness();
			const float LightMeanMm = LightSim.GetMeanWaterDepthMm();
			TestTrue(FString::Printf(TEXT("Visuals 2.2B: Monza LightRain wet %.2f in [0.58, 0.78] (distinct from HeavyRain ~0.99)"), LightWet),
				LightWet >= 0.58f && LightWet <= 0.78f);
			TestTrue(FString::Printf(TEXT("Visuals 2.2B: Monza LightRain meanMm %.2f in [0.30, 0.60] mm (distinct from HeavyRain ~1.6 mm)"), LightMeanMm),
				LightMeanMm >= 0.30f && LightMeanMm <= 0.60f);
		}
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWeatherActorsLightingAndBackfireTest, "UnrealTour.Visuals.Weather.RainVolumeCarLightsAndBackfire",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWeatherActorsLightingAndBackfireTest::RunTest(const FString&)
{
	using namespace TourWeather;
	using namespace TourWeather::Constants;

	// 1. 1-DC GPU Toroidal Rain Volume Actor invariants.
	ATourRainVolumeActor* RainActor = NewObject<ATourRainVolumeActor>(GetTransientPackage());
	if (TestNotNull(TEXT("ATourRainVolumeActor constructed"), RainActor))
	{
		RainActor->InitializeRainMesh();
		TestEqual(TEXT("RainVolume builds exactly 4,800 3-shell rain streak quads"), RainActor->GetStreakQuadCount(), TotalRainStreaks);
		TestEqual(TEXT("TotalRainStreaks >= 4800"), TotalRainStreaks >= 4800, true);
		TestEqual(TEXT("RainVolume hidden initially -> 0 draw calls"), RainActor->GetDrawCallCount(), 0);
		RainActor->SetRainVisible(true);
		TestEqual(TEXT("RainVolume visible -> strictly 1 draw call"), RainActor->GetDrawCallCount(), 1);
		RainActor->SetRainVisible(false);
		TestEqual(TEXT("RainVolume hidden when dry -> 0 draw calls"), RainActor->GetDrawCallCount(), 0);

		const UProceduralMeshComponent* Mesh = RainActor->GetRainMeshComponent();
		if (TestNotNull(TEXT("RainVolume PMC exists"), Mesh))
		{
			TestFalse(TEXT("RainVolume CastShadow disabled"), Mesh->CastShadow != 0);
			TestFalse(TEXT("RainVolume bVisibleInRayTracing disabled"), Mesh->bVisibleInRayTracing != 0);
			TestFalse(TEXT("RainVolume bAffectDynamicIndirectLighting disabled"), Mesh->bAffectDynamicIndirectLighting != 0);
			TestFalse(TEXT("RainVolume bAffectDistanceFieldLighting disabled"), Mesh->bAffectDistanceFieldLighting != 0);
			TestEqual(TEXT("RainVolume TranslucencySortPriority == 3 (> Backfire 2 > WetSpray 1)"), Mesh->TranslucencySortPriority, 3);
		}

		// Visuals 2.2B Wave 2: Retired SquallMesh (M_TourRainSquallSheets) and SplashMistMesh
		// (M_TourRainSplashMist) dead components are completely removed from ATourRainVolumeActor.
		// Only BatchedRivalHeadlightHalos remains as a UTourVfxQuadMeshComponent.
		TestEqual(TEXT("Wave 2: SquallDrawCallCount strictly 0"), RainActor->GetSquallDrawCallCount(), 0);
		TestEqual(TEXT("Wave 2: SplashDrawCallCount strictly 0"), RainActor->GetSplashDrawCallCount(), 0);
		TArray<UTourVfxQuadMeshComponent*> QuadComps;
		RainActor->GetComponents<UTourVfxQuadMeshComponent>(QuadComps);
		bool bFoundDeadSquall = false;
		bool bFoundDeadSplash = false;
		for (const UTourVfxQuadMeshComponent* Comp : QuadComps)
		{
			if (!Comp) continue;
			const FString CompName = Comp->GetName();
			if (CompName.Contains(TEXT("Squall"))) bFoundDeadSquall = true;
			if (CompName.Contains(TEXT("SplashMist"))) bFoundDeadSplash = true;
		}
		TestFalse(TEXT("Wave 2: ATourRainVolumeActor no longer constructs dead SquallMesh component"), bFoundDeadSquall);
		TestFalse(TEXT("Wave 2: ATourRainVolumeActor no longer constructs dead SplashMistMesh component"), bFoundDeadSplash);
		TestEqual(TEXT("Wave 2: ATourRainVolumeActor has exactly 1 UTourVfxQuadMeshComponent (BatchedRivalHeadlightHalos)"),
			QuadComps.Num(), 1);

		const FRainNiagaraSpawnRates HeavyRates = ComputeRainNiagaraSpawnRates(
			1.0f, TourSettings::EQualityPreset::Epic, false, false, false, false);
		TestTrue(TEXT("Item 507 Plan A: NS_TourRainGPU FarStormCurtain spawn rate active in HeavyRain"),
			HeavyRates.FarPerSec >= 3000.0f);

		// Item 553 Option 1A: Menu CircuitShowcase Orbit strips foreground camera-blocking Near streaks to 0.
		const FRainNiagaraSpawnRates ShowcaseOrbitRates = ComputeRainNiagaraSpawnRates(
			1.0f, TourSettings::EQualityPreset::Epic, /*bInShowroom=*/false, /*bInCircuitShowcase=*/true,
			/*bTopDownShowcase=*/false, /*bIsTvBroadcast=*/false);
		TestTrue(TEXT("Item 553 1A: CircuitShowcase Orbit sets NearPerSec == 0.0 and preserves attenuated Mid/Far atmosphere"),
			FMath::IsNearlyZero(ShowcaseOrbitRates.NearPerSec, 1e-4f) &&
			ShowcaseOrbitRates.MidPerSec > 0.0f && ShowcaseOrbitRates.MidPerSec < HeavyRates.MidPerSec * 0.5f &&
			ShowcaseOrbitRates.FarPerSec > 0.0f && ShowcaseOrbitRates.FarPerSec < HeavyRates.FarPerSec * 0.75f &&
			FMath::IsNearlyZero(ShowcaseOrbitRates.SplashPerSec, 1e-4f));

		// Item 553 Option 2A: Batched rival headlight halos omit dry asphalt ground-pool quads (strictly 2 glare quads/car).
		TArray<ATourRainVolumeActor::FRivalHaloInstance> RivalHalos;
		RivalHalos.Add({ FTransform(FVector(1000.0, 0.0, 50.0)), FVector(215.0, 70.0, 20.0) });
		RivalHalos.Add({ FTransform(FVector(2500.0, 200.0, 50.0)), FVector(215.0, 70.0, 20.0) });
		RainActor->UpdateBatchedRivalHalos(RivalHalos, 0.18f, /*bIncludeWetGroundPools=*/false);
		TestEqual(TEXT("Item 553 2A: Dry-dusk rival halos emit strictly 2 glare quads/car (zero floating ground-pool trapezoids)"),
			RainActor->GetBatchedRivalHaloQuadCount(), 4);
		RainActor->UpdateBatchedRivalHalos(RivalHalos, 0.65f, /*bIncludeWetGroundPools=*/true);
		TestEqual(TEXT("Item 553 2A: Wet-road rival halos emit 4 quads/car (2 glare + 2 wet ground pools)"),
			RainActor->GetBatchedRivalHaloQuadCount(), 8);
		RainActor->UpdateBatchedRivalHalos({}, 0.0f, false);
		RainActor->UpdateFrameEffects(
			FVector(1000.0, 2000.0, 200.0), FRotator::ZeroRotator, 50.0f,
			FVector(1200.0, 2000.0, 100.0), FRotator::ZeroRotator, true, 1.0f,
			1.0f, 12.5f, /*bWantRain=*/true);
		TestEqual(TEXT("Wave 2: SquallDrawCallCount stays strictly 0 during active HeavyRain"),
			RainActor->GetSquallDrawCallCount(), 0);
		RainActor->SetRainVisible(false);
	}

	// 1b. Visuals 2.2B Wave 2: Physical brake-disc thermal glow normalization & per-corner MID drive.
	{
		TestTrue(TEXT("BrakeDiscTempNorm == 0.0 at cold 40 C"),
			FMath::IsNearlyZero(ATourCarBody::ComputeBrakeDiscTempNorm(40.0f), 1e-6f));
		TestTrue(TEXT("BrakeDiscTempNorm == 0.0 at threshold 380 C"),
			FMath::IsNearlyZero(ATourCarBody::ComputeBrakeDiscTempNorm(380.0f), 1e-6f));
		TestTrue(TEXT("BrakeDiscTempNorm == 0.5 at midpoint 615 C"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeBrakeDiscTempNorm(615.0f), 0.5f, 1e-4f));
		TestTrue(TEXT("BrakeDiscTempNorm == 1.0 at peak 850 C"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeBrakeDiscTempNorm(850.0f), 1.0f, 1e-4f));
		TestTrue(TEXT("BrakeDiscTempNorm clamped to 1.0 above 850 C (1100 C)"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeBrakeDiscTempNorm(1100.0f), 1.0f, 1e-4f));
		TestTrue(TEXT("BrakeDiscTempNorm guards NaN/Inf/negative to 0.0"),
			ATourCarBody::ComputeBrakeDiscTempNorm(NAN) == 0.0f &&
			ATourCarBody::ComputeBrakeDiscTempNorm(INFINITY) == 0.0f &&
			ATourCarBody::ComputeBrakeDiscTempNorm(-100.0f) == 0.0f);

		ATourCarBody* DiscBody = NewObject<ATourCarBody>(GetTransientPackage());
		if (TestNotNull(TEXT("Wave 2: ATourCarBody created for brake-disc thermal test"), DiscBody))
		{
			const float HotFrontTemps[4] = { 800.0f, 760.0f, 520.0f, 340.0f };
			DiscBody->SetBrakeDiscTempsC(HotFrontTemps);
			TestTrue(TEXT("Wave 2: FL brake disc norm matches 800 C (~0.894)"),
				FMath::IsNearlyEqual(DiscBody->GetBrakeDiscTempNorm(0), (800.0f - 380.0f) / 470.0f, 1e-3f));
			TestTrue(TEXT("Wave 2: FR brake disc norm matches 760 C (~0.809)"),
				FMath::IsNearlyEqual(DiscBody->GetBrakeDiscTempNorm(1), (760.0f - 380.0f) / 470.0f, 1e-3f));
			TestTrue(TEXT("Wave 2: RL brake disc norm matches 520 C (~0.298)"),
				FMath::IsNearlyEqual(DiscBody->GetBrakeDiscTempNorm(2), (520.0f - 380.0f) / 470.0f, 1e-3f));
			TestTrue(TEXT("Wave 2: RR cold disc (<380 C) stays strictly 0.0"),
				FMath::IsNearlyZero(DiscBody->GetBrakeDiscTempNorm(3), 1e-5f));
			const float ColdReset[4] = { 120.0f, 120.0f, 120.0f, 120.0f };
			DiscBody->SetBrakeDiscTempsC(ColdReset);
			for (int32 C = 0; C < 4; ++C)
			{
				TestTrue(FString::Printf(TEXT("Wave 2: Corner %d cools cleanly to 0.0"), C),
					FMath::IsNearlyZero(DiscBody->GetBrakeDiscTempNorm(C), 1e-5f));
			}
		}
	}

	// 2. ATourCarBody rain-light stagger, >35 m headlight fix, focus-only 2 SpotLights, M4 volumetric scattering
	//    & unshadowed rear crimson bounce light, and Showroom suppression.
	{
		TestFalse(TEXT("ShouldUseDistantOpaqueGlass keeps CloseGlass (headlights) in DistantMid when boosted"),
			ATourCarBody::ShouldUseDistantOpaqueGlass(ATourCarBody::ERivalDetailTier::DistantMid, true));
		TestTrue(TEXT("ShouldUseDistantOpaqueGlass preserves legacy opaque swap in DistantMid when dry"),
			ATourCarBody::ShouldUseDistantOpaqueGlass(ATourCarBody::ERivalDetailTier::DistantMid, false));
		TestTrue(TEXT("ShouldUseDistantOpaqueGlass still swaps in DistantFar (>65 m)"),
			ATourCarBody::ShouldUseDistantOpaqueGlass(ATourCarBody::ERivalDetailTier::DistantFar, true));

		ATourCarBody* FocusCar = NewObject<ATourCarBody>(GetTransientPackage());
		ATourCarBody* RivalCar = NewObject<ATourCarBody>(GetTransientPackage());
		if (TestNotNull(TEXT("FocusCar constructed"), FocusCar) && TestNotNull(TEXT("RivalCar constructed"), RivalCar))
		{
			// Focus car in HeavyRain -> 2 non-shadow physical inverse-squared candela IES SpotLights + M4 volumetric scattering
			FocusCar->SetWeatherLightingState(0, true, 1.0f, 2.6f, false, -1.0f, 45.0f, true, 1.25f, true, /*InGlobalWetness=*/0.92f);
			TestEqual(TEXT("Focus car enables 2 non-shadow headlight SpotLights in HeavyRain"),
				FocusCar->GetActiveHeadlightSpotCount(), 2);
			TestTrue(TEXT("Item 553 2A: Focus headlights use physical inverse-squared falloff (eliminates flat cartoon triangles)"),
				FocusCar->DoesHeadlightSpotUseInverseSquaredFalloff());
			TestTrue(TEXT("M4: Focus headlights drive VolumetricScatteringIntensity > 5.0 when rain VolumetricFog active"),
				FocusCar->GetHeadlightVolumetricScatteringIntensity() > 5.0f);
			TestTrue(TEXT("M4: Focus car enables unshadowed rear crimson wet-road reflection bounce in rain"),
				FocusCar->IsRearCrimsonBounceActive());
			TestTrue(TEXT("Item 446 Q1: Focus headlight mounted at real headlamp height (Z < 25 cm, not legacy +52 cm)"),
				FocusCar->GetHeadlightSpotRelativeLocation(0).Z < 25.0 && FocusCar->GetHeadlightSpotRelativeLocation(0).Z > 5.0);
			TestTrue(TEXT("Item 553 2A: Focus headlight OuterConeAngle uses wide soft penumbra (36 deg) with inverse-squared falloff"),
				FocusCar->GetHeadlightSpotOuterConeAngleDeg() >= 32.0f && FocusCar->GetHeadlightSpotOuterConeAngleDeg() <= 38.0f);
			TestTrue(TEXT("Item 553 2A: Focus headlight enables SetAffectReflection(true) on wet/rain roads for specular columns"),
				FocusCar->DoesHeadlightSpotAffectReflection());
			TestFalse(TEXT("Focus car disables rival headlight halos"), FocusCar->AreHeadlightHalosVisible());
			TestTrue(TEXT("CarIndex 0 phase offset == 0.0"),
				FMath::IsNearlyEqual(FocusCar->GetAppliedRainLightPhaseOffset(), 0.0f, 1e-4f));

			// Visuals 3.0 Wave 2: Physical TourRadiometry Dry Dusk low-beams keep restrained SetAffectReflection(true)
			// (SpecularScale=0.25, -4.2 deg dip) + allow Dry Dusk rear brake crimson bounce when braking.
			FocusCar->SetWeatherLightingState(0, true, 0.0f, 1.55f, false, -1.0f, 45.0f, true, 0.85f, false, 0.85f, 0.0f, false, /*InGlobalWetness=*/0.0f);
			TestEqual(TEXT("Visuals 3.0 W2: Focus car keeps 2 inverse-squared SpotLights active in dry Dusk"),
				FocusCar->GetActiveHeadlightSpotCount(), 2);
			TestTrue(TEXT("Visuals 3.0 W2: Physical Dry Dusk enables restrained SetAffectReflection(true) on focus headlights"),
				FocusCar->DoesHeadlightSpotAffectReflection());
			TestTrue(TEXT("Visuals 3.0 W2: Dry Dusk braking activates subtle rear crimson bounce on tarmac"),
				FocusCar->IsRearCrimsonBounceActive());

			// Rival car index 3 in HeavyRain without close-rival headlight slot -> 0 dynamic SpotLights;
			// with close-rival slot (nearest 3 within 35 m) -> 1 lightweight low-beam SpotLight.
			RivalCar->SetWeatherLightingState(3, false, 1.0f, 2.6f, false, -1.0f, 48.0f, true, 1.10f, true, -1.0f, -1.0f, false, 0.85f, false);
			TestEqual(TEXT("Distant rival car keeps 0 dynamic SpotLights when outside close-rival 35 m budget"),
				RivalCar->GetActiveHeadlightSpotCount(), 0);
			RivalCar->SetWeatherLightingState(3, false, 1.0f, 2.6f, false, -1.0f, 48.0f, true, 1.10f, true, -1.0f, -1.0f, false, 0.85f, true);
			TestEqual(TEXT("Visuals 3.0 W2: Close rival (<35 m) activates 1 lightweight low-beam SpotLight"),
				RivalCar->GetActiveHeadlightSpotCount(), 1);
			TestTrue(TEXT("Rival car enables cheap unlit headlight halos in rain"),
				RivalCar->AreHeadlightHalosVisible());
			TestTrue(TEXT("M4: Close rival enables unshadowed rear crimson wet-road reflection bounce in rain"),
				RivalCar->IsRearCrimsonBounceActive());
			TestTrue(TEXT("CarIndex 3 staggered RainLightPhaseOffset == 0.57 s"),
				FMath::IsNearlyEqual(RivalCar->GetAppliedRainLightPhaseOffset(), 3.0f * 0.19f, 1e-4f));

			// Showroom suppression turns off SpotLights, rival halos, AND rear crimson bounce lights
			FocusCar->SetWeatherLightingState(0, true, 0.0f, 1.0f, true, -1.0f, 0.0f, true, 1.0f, true);
			RivalCar->SetWeatherLightingState(3, false, 0.0f, 1.0f, true, -1.0f, 0.0f, true, 1.0f, true, -1.0f, -1.0f, false, 0.0f, true);
			TestEqual(TEXT("Showroom suppresses focus SpotLights"), FocusCar->GetActiveHeadlightSpotCount(), 0);
			TestEqual(TEXT("Showroom suppresses close-rival SpotLight"), RivalCar->GetActiveHeadlightSpotCount(), 0);
			TestFalse(TEXT("Showroom suppresses rival headlight halos"), RivalCar->AreHeadlightHalosVisible());
			TestFalse(TEXT("M4: Showroom suppresses focus rear crimson bounce"), FocusCar->IsRearCrimsonBounceActive());
			TestFalse(TEXT("M4: Showroom suppresses rival rear crimson bounce"), RivalCar->IsRearCrimsonBounceActive());
		}
	}

	// 3. Exhaust Backfire rain bounce damping & sort priority > WetSprayMesh.
	{
		using namespace TourAtmosphere;
		const float NoonClearScale = TourExhaustBackfire::ResolveBounceLightAtmosphereScale(
			{ ETourResolvedTimeOfDay::Noon, ETourWeather::Clear, false, false, -1 });
		const float DuskOvercastScale = TourExhaustBackfire::ResolveBounceLightAtmosphereScale(
			{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Overcast, false, false, -1 });
		const float NoonLightRainScale = TourExhaustBackfire::ResolveBounceLightAtmosphereScale(
			{ ETourResolvedTimeOfDay::Noon, ETourWeather::LightRain, false, false, -1 });
		const float NoonHeavyRainScale = TourExhaustBackfire::ResolveBounceLightAtmosphereScale(
			{ ETourResolvedTimeOfDay::Noon, ETourWeather::HeavyRain, false, false, -1 });
		const float DuskHeavyRainScale = TourExhaustBackfire::ResolveBounceLightAtmosphereScale(
			{ ETourResolvedTimeOfDay::Dusk, ETourWeather::HeavyRain, false, false, -1 });

		TestTrue(TEXT("Noon+Clear backfire bounce scale preserved at 1.0"), FMath::IsNearlyEqual(NoonClearScale, 1.0f, 1e-4f));
		TestTrue(TEXT("Dusk+Overcast backfire bounce scale preserved at 0.85"), FMath::IsNearlyEqual(DuskOvercastScale, 0.85f, 1e-4f));
		TestTrue(TEXT("Rain damps backfire bounce light strictly within [0.70, 0.85]"),
			NoonLightRainScale <= 0.85f && NoonLightRainScale >= 0.70f &&
			NoonHeavyRainScale < NoonLightRainScale &&
			DuskHeavyRainScale >= 0.70f && DuskHeavyRainScale <= NoonHeavyRainScale);
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourWeatherMaterialsAndAssetsTest, "UnrealTour.Visuals.Weather.MaterialsAndAssets",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourWeatherMaterialsAndAssetsTest::RunTest(const FString&)
{
	using namespace TourWeather::Constants;

	// 1. MPC_TourWeather exists and exposes all required parameters.
	UMaterialParameterCollection* Mpc = LoadObject<UMaterialParameterCollection>(nullptr, WeatherMpcPath);
	if (TestNotNull(TEXT("MPC_TourWeather asset loads cleanly"), Mpc))
	{
		TestTrue(TEXT("MPC_TourWeather has >= 8 scalar parameters"), Mpc->ScalarParameters.Num() >= 8);
		TestTrue(TEXT("MPC_TourWeather has >= 3 vector parameters"), Mpc->VectorParameters.Num() >= 3);
	}

	// 2. M_TourRainStreaks & M_TourRainVolume: enforce MSM_Unlit, velocity disabled, AND verify regression guard
	//    against the fatal Wave 2A VC.a HLSL compile bug & CamVel * Time wrap-jitter bug!
	auto VerifyRainMaterialShaderHygiene = [this](const TCHAR* AssetPath, const TCHAR* Label)
	{
		UMaterial* Mat = LoadObject<UMaterial>(nullptr, AssetPath);
		if (!TestNotNull(FString::Printf(TEXT("%s asset loads cleanly"), Label), Mat))
		{
			return;
		}
		TestEqual(FString::Printf(TEXT("%s uses BLEND_Translucent"), Label), int32(Mat->GetBlendMode()), int32(BLEND_Translucent));
		TestTrue(FString::Printf(TEXT("%s uses MSM_Unlit"), Label), Mat->GetShadingModels().HasShadingModel(MSM_Unlit));
		TestFalse(FString::Printf(TEXT("%s disables OutputTranslucentVelocity"), Label), Mat->bOutputTranslucentVelocity != 0);

		bool bFoundBadVca = false;
		bool bFoundBadCamVelTime = false;
		bool bFoundVcaInput = false;
		bool bVcaWiredToAlpha = false;
		for (const UMaterialExpression* Expr : Mat->GetExpressions())
		{
			if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
			{
				if (Custom->Code.Contains(TEXT("VC.a")))
				{
					bFoundBadVca = true;
				}
				if (Custom->Code.Contains(TEXT("relVel * Time")))
				{
					bFoundBadCamVelTime = true;
				}
				for (const FCustomInput& In : Custom->Inputs)
				{
					if (In.InputName == TEXT("VC_A") && In.Input.Expression != nullptr)
					{
						bFoundVcaInput = true;
						// UMaterialExpressionVertexColor OutputIndex 4 is the scalar Alpha pin (MaskA=1).
						if (In.Input.OutputIndex == 4 || In.Input.MaskA != 0)
						{
							bVcaWiredToAlpha = true;
						}
					}
				}
			}
		}
		TestFalse(FString::Printf(TEXT("%s has ZERO fatal VC.a HLSL float3 subscript bugs"), Label), bFoundBadVca);
		TestFalse(FString::Printf(TEXT("%s has ZERO CamVel*Time (relVel*Time) wrap-jitter bugs"), Label), bFoundBadCamVelTime);
		TestTrue(FString::Printf(TEXT("%s wires explicit float1 VC_A pin from VertexColor.A"), Label),
			bFoundVcaInput && bVcaWiredToAlpha);

		// When a real RHI shader platform is active (non-NullRHI), confirm non-fallback compiled resource.
		if (GMaxRHIShaderPlatform < SP_NumPlatforms)
		{
			if (const FMaterialResource* MatRes = Mat->GetMaterialResource(GMaxRHIShaderPlatform))
			{
				TestFalse(FString::Printf(TEXT("%s is NOT using fallback default material"), Label), MatRes->IsDefaultMaterial());
			}
		}
	};
	VerifyRainMaterialShaderHygiene(RainStreaksMatPath, TEXT("M_TourRainStreaks"));
	VerifyRainMaterialShaderHygiene(RainVolumeFallback, TEXT("M_TourRainVolume"));

	// 2b. Procedural FIA GT3 endurance asymmetric IES light profile loads cleanly.
	UTextureLightProfile* IesProfile = LoadObject<UTextureLightProfile>(
		nullptr, TEXT("/Game/Rendering/T_IES_GT3_Endurance.T_IES_GT3_Endurance"));
	TestNotNull(TEXT("Item 446 Q1: T_IES_GT3_Endurance UTextureLightProfile asset loads cleanly"), IesProfile);

	// 3. M_TireWetSpray (Wave 4 shadowed volumetric) & M_HeadlightHalo enforce output_translucent_velocity=false.
	UMaterial* WetSprayMat = LoadObject<UMaterial>(nullptr, TourTireEffects::Constants::WetSprayMaterialPath);
	if (TestNotNull(TEXT("M_TireWetSpray asset loads cleanly"), WetSprayMat))
	{
		TestEqual(TEXT("M_TireWetSpray uses BLEND_Translucent"), int32(WetSprayMat->GetBlendMode()), int32(BLEND_Translucent));
		TestTrue(TEXT("Visuals 3.0 Wave 4: M_TireWetSpray uses MSM_DefaultLit"), WetSprayMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
		TestEqual(TEXT("Visuals 3.0 Wave 4: M_TireWetSpray uses TLM_VolumetricPerVertexDirectional"),
			int32(WetSprayMat->TranslucencyLightingMode), int32(TLM_VolumetricPerVertexDirectional));
		TestFalse(TEXT("M_TireWetSpray disables OutputTranslucentVelocity"), WetSprayMat->bOutputTranslucentVelocity != 0);
	}

	UMaterial* HaloMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Surface/M_HeadlightHalo.M_HeadlightHalo"));
	if (TestNotNull(TEXT("M_HeadlightHalo asset loads cleanly"), HaloMat))
	{
		TestEqual(TEXT("M_HeadlightHalo uses BLEND_Additive"), int32(HaloMat->GetBlendMode()), int32(BLEND_Additive));
		TestTrue(TEXT("M_HeadlightHalo uses MSM_Unlit"), HaloMat->GetShadingModels().HasShadingModel(MSM_Unlit));
		TestFalse(TEXT("M_HeadlightHalo disables OutputTranslucentVelocity"), HaloMat->bOutputTranslucentVelocity != 0);
	}

	// 4. Huracan MI_GT3_BrakeLight exposes 3-channel DRL/Brake/RainLight parameters (preserving TourGT3Tests scalars).
	UMaterialInstanceConstant* HuracanBrake = LoadObject<UMaterialInstanceConstant>(
		nullptr, TEXT("/Game/Vehicle/GT3/MI_GT3_BrakeLight.MI_GT3_BrakeLight"));
	if (TestNotNull(TEXT("Huracan MI_GT3_BrakeLight loads cleanly"), HuracanBrake))
	{
		float UseDual = 0.f, RainIdle = 0.f, RainPeak = 0.f, PhaseOff = -1.f;
		TestTrue(TEXT("Huracan MI_GT3_BrakeLight has UseDualChannelBrake parameter"),
			HuracanBrake->GetScalarParameterValue(FMaterialParameterInfo(TEXT("UseDualChannelBrake")), UseDual));
		TestTrue(TEXT("Huracan MI_GT3_BrakeLight has RainLightIdle parameter"),
			HuracanBrake->GetScalarParameterValue(FMaterialParameterInfo(TEXT("RainLightIdle")), RainIdle));
		TestTrue(TEXT("Huracan MI_GT3_BrakeLight has RainLightPeak parameter"),
			HuracanBrake->GetScalarParameterValue(FMaterialParameterInfo(TEXT("RainLightPeak")), RainPeak));
		TestTrue(TEXT("Huracan MI_GT3_BrakeLight has RainLightPhaseOffset parameter"),
			HuracanBrake->GetScalarParameterValue(FMaterialParameterInfo(TEXT("RainLightPhaseOffset")), PhaseOff));
		TestTrue(TEXT("Huracan UseDualChannelBrake >= 0.5 & RainLightPeak > RainLightIdle * 2"),
			UseDual >= 0.5f && RainIdle >= 0.4f && RainPeak > RainIdle * 2.0f);
	}

	// 5. All 4 circuits' Road & Kerb materials expose TrackWetnessField texture parameter for UV2 Three-Zone Wet PBR.
	const TCHAR* WetRoadMaterialPaths[] = {
		TEXT("/Game/Track/M_Circuit.M_Circuit"),
		TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"),
		TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"),
		TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt"),
		TEXT("/Game/Track/Suzuka/Materials/M_SuzukaKerb.M_SuzukaKerb"),
		TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt"),
		TEXT("/Game/Track/Monza/Materials/M_MonzaKerb.M_MonzaKerb"),
	};
	for (const TCHAR* Path : WetRoadMaterialPaths)
	{
		UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, Path);
		if (TestNotNull(FString::Printf(TEXT("Track wet material loads: %s"), Path), Mat))
		{
			UTexture* WetTex = nullptr;
			const bool bHasParam = Mat->GetTextureParameterValue(FMaterialParameterInfo(TEXT("TrackWetnessField")), WetTex);
			TestTrue(FString::Printf(TEXT("%s exposes TrackWetnessField UV2 texture parameter"), Path),
				bHasParam && WetTex != nullptr);
		}
	}

	// 6. Item 458 M2: All 6 cars' Body & Glass materials expose CarSpeedMps & wire MPC_TourWeather dynamic wetness.
	const TCHAR* M2VehicleMaterials[] = {
		TEXT("/Game/Vehicle/GT3/M_GT3Body.M_GT3Body"),
		TEXT("/Game/Vehicle/GT3/M_GT3Glass.M_GT3Glass"),
		TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Body.M_Porsche992GT3R_Body"),
		TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Glass.M_Porsche992GT3R_Glass"),
		TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Body.M_MercedesAmgGT3Evo_Body"),
		TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Glass.M_MercedesAmgGT3Evo_Glass"),
		TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Body.M_BmwM4GT3_Body"),
		TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Glass.M_BmwM4GT3_Glass"),
		TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Body.M_McLaren720SGT3_Body"),
		TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Glass.M_McLaren720SGT3_Glass"),
		TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"),
		TEXT("/Game/Surface/M_Glazing.M_Glazing"),
	};
	for (const TCHAR* Path : M2VehicleMaterials)
	{
		UMaterial* Mat = LoadObject<UMaterial>(nullptr, Path);
		if (TestNotNull(FString::Printf(TEXT("M2 vehicle material loads: %s"), Path), Mat))
		{
			float DummySpeed = 0.f;
			TestTrue(FString::Printf(TEXT("M2: %s exposes CarSpeedMps parameter"), Path),
				Mat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("CarSpeedMps")), DummySpeed));
		}
	}

	// 7. Visuals 2.2B Wave 2: Retired M_TourRainSquallSheets & M_TourRainSplashMist packages are deleted,
	//    and M_TourRainStreaks still exposes world-space FocusHeadlightPos/FocusHeadlightDir.
	for (const TCHAR* RetiredPkg : {
		TEXT("/Game/Rendering/M_TourRainSquallSheets"),
		TEXT("/Game/Rendering/M_TourRainSplashMist") })
	{
		TestFalse(FString::Printf(TEXT("Wave 2: Retired rain asset package deleted: %s"), RetiredPkg),
			FPackageName::DoesPackageExist(RetiredPkg));
	}
	if (UMaterial* StreaksMat = LoadObject<UMaterial>(nullptr, RainStreaksMatPath))
	{
		FLinearColor DummyVec;
		TestTrue(TEXT("M6: M_TourRainStreaks exposes world-space FocusHeadlightPos parameter"),
			StreaksMat->GetVectorParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("FocusHeadlightPos")), DummyVec));
		TestTrue(TEXT("M6: M_TourRainStreaks exposes world-space FocusHeadlightDir parameter"),
			StreaksMat->GetVectorParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("FocusHeadlightDir")), DummyVec));
	}

	// 8. Visuals 2.2B Wave 2: All 6 cars' brake-disc thermal glow material contracts (wheel enabled, tire disabled).
	{
		const TCHAR* BrakeGlowParentMaterials[] = {
			TEXT("/Game/Vehicle/GT3/M_GT3WheelTire.M_GT3WheelTire"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_WheelTire.M_Porsche992GT3R_WheelTire"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_WheelTire.M_MercedesAmgGT3Evo_WheelTire"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Coachwork.M_BmwM4GT3_Coachwork"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_WheelTire.M_BmwM4GT3_WheelTire"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_WheelTire.M_McLaren720SGT3_WheelTire"),
			TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"),
		};
		for (const TCHAR* MatPath : BrakeGlowParentMaterials)
		{
			UMaterial* Mat = LoadObject<UMaterial>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("Wave 2: Brake glow parent loads: %s"), MatPath), Mat))
			{
				float DefNorm = -1.f, DefEnable = -1.f, DefSpin = -1.f;
				TestTrue(FString::Printf(TEXT("Wave 2: %s exposes BrakeDiscTempNorm (default 0)"), MatPath),
					Mat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BrakeDiscTempNorm")), DefNorm) &&
					FMath::IsNearlyZero(DefNorm, 1e-4f));
				TestTrue(FString::Printf(TEXT("Wave 2: %s exposes BrakeDiscGlowEnable (default 0)"), MatPath),
					Mat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BrakeDiscGlowEnable")), DefEnable) &&
					FMath::IsNearlyZero(DefEnable, 1e-4f));
				TestTrue(FString::Printf(TEXT("Wave 2: %s exposes SpinSpeed"), MatPath),
					Mat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("SpinSpeed")), DefSpin));
			}
		}

		const TCHAR* Gt3WheelInstances[] = {
			TEXT("/Game/Vehicle/GT3/MI_GT3_Wheel.MI_GT3_Wheel"),
			TEXT("/Game/Vehicle/Porsche992GT3R/MI_Porsche992GT3R_Wheel.MI_Porsche992GT3R_Wheel"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/MI_MercedesAmgGT3Evo_Wheel.MI_MercedesAmgGT3Evo_Wheel"),
			TEXT("/Game/Vehicle/BmwM4GT3/MI_BmwM4GT3_Wheel.MI_BmwM4GT3_Wheel"),
			TEXT("/Game/Vehicle/McLaren720SGT3/MI_McLaren720SGT3_Wheel.MI_McLaren720SGT3_Wheel"),
		};
		for (const TCHAR* MiPath : Gt3WheelInstances)
		{
			UMaterialInstanceConstant* MI = LoadObject<UMaterialInstanceConstant>(nullptr, MiPath);
			if (TestNotNull(FString::Printf(TEXT("Wave 2: GT3 wheel MI loads: %s"), MiPath), MI))
			{
				float GlowEn = 0.f;
				TestTrue(FString::Printf(TEXT("Wave 2: %s enables BrakeDiscGlowEnable >= 0.5"), MiPath),
					MI->GetScalarParameterValue(FMaterialParameterInfo(TEXT("BrakeDiscGlowEnable")), GlowEn) && GlowEn >= 0.5f);
			}
		}

		const TCHAR* Gt3TireInstances[] = {
			TEXT("/Game/Vehicle/GT3/MI_GT3_Tire.MI_GT3_Tire"),
			TEXT("/Game/Vehicle/Porsche992GT3R/MI_Porsche992GT3R_Tire.MI_Porsche992GT3R_Tire"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/MI_MercedesAmgGT3Evo_Tire.MI_MercedesAmgGT3Evo_Tire"),
			TEXT("/Game/Vehicle/BmwM4GT3/MI_BmwM4GT3_Tire.MI_BmwM4GT3_Tire"),
			TEXT("/Game/Vehicle/McLaren720SGT3/MI_McLaren720SGT3_Tire.MI_McLaren720SGT3_Tire"),
		};
		for (const TCHAR* MiPath : Gt3TireInstances)
		{
			UMaterialInstanceConstant* MI = LoadObject<UMaterialInstanceConstant>(nullptr, MiPath);
			if (TestNotNull(FString::Printf(TEXT("Wave 2: GT3 tire MI loads: %s"), MiPath), MI))
			{
				float GlowEn = 1.f;
				MI->GetScalarParameterValue(FMaterialParameterInfo(TEXT("BrakeDiscGlowEnable")), GlowEn);
				TestTrue(FString::Printf(TEXT("Wave 2: %s keeps BrakeDiscGlowEnable == 0.0 (rubber never glows)"), MiPath),
					GlowEn <= 0.01f);
			}
		}
	}

	// 9. Visuals 2.2B Wave 2: All 5 GT3 M_*_Glass materials implement view-dependent N.V taillight optical gradient
	//    while preserving output_translucent_velocity == true.
	{
		const TCHAR* Gt3GlassMaterials[] = {
			TEXT("/Game/Vehicle/GT3/M_GT3Glass.M_GT3Glass"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Glass.M_Porsche992GT3R_Glass"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Glass.M_MercedesAmgGT3Evo_Glass"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Glass.M_BmwM4GT3_Glass"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Glass.M_McLaren720SGT3_Glass"),
		};
		for (const TCHAR* MatPath : Gt3GlassMaterials)
		{
			UMaterial* Mat = LoadObject<UMaterial>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("Wave 2: GT3 glass loads: %s"), MatPath), Mat))
			{
				TestTrue(FString::Printf(TEXT("Wave 2: %s preserves output_translucent_velocity == true"), MatPath),
					Mat->bOutputTranslucentVelocity != 0);
				bool bFoundTaillightNdv = false;
				for (const UMaterialExpression* Expr : Mat->GetExpressions())
				{
					if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
					{
						if (Custom->Code.Contains(TEXT("UseDual")) && Custom->Code.Contains(TEXT("dot(normalize(N), normalize(V))")))
						{
							bFoundTaillightNdv = true;
							break;
						}
					}
				}
				TestTrue(FString::Printf(TEXT("Wave 2: %s wires view-dependent N.V optical gradient into taillight emissive"), MatPath),
					bFoundTaillightNdv);
			}
		}
	}

	return !HasAnyErrors();
}

#endif
