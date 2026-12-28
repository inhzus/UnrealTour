#include "TourLookDev.h"
#include "../TourAtmosphereTypes.h"
#include "../Track/TourTrackRegistry.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/Scene.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	bool IsFiniteColor(const FLinearColor& C)
	{
		return FMath::IsFinite(C.R) && FMath::IsFinite(C.G)
			&& FMath::IsFinite(C.B) && FMath::IsFinite(C.A);
	}

	bool IsRecipeFinite(const TourLookDev::FTourAtmosphereRecipe& R)
	{
		return FMath::IsFinite(R.SunPitchDeg)
			&& FMath::IsFinite(R.SunYawDeg)
			&& FMath::IsFinite(R.SunIntensityLux)
			&& IsFiniteColor(R.SunColor)
			&& FMath::IsFinite(R.SunSourceAngleDeg)
			&& FMath::IsFinite(R.CloudShadowStrength)
			&& FMath::IsFinite(R.RayleighScale)
			&& FMath::IsFinite(R.MieScatteringScale)
			&& FMath::IsFinite(R.MieAbsorptionScale)
			&& FMath::IsFinite(R.MieAnisotropy)
			&& FMath::IsFinite(R.MultiScatteringFactor)
			&& IsFiniteColor(R.SkyLuminanceFactor)
			&& FMath::IsFinite(R.AerialStartDepthKm)
			&& FMath::IsFinite(R.AerialViewDistanceScale)
			&& FMath::IsFinite(R.SkyLightIntensity)
			&& IsFiniteColor(R.SkyLightColor)
			&& IsFiniteColor(R.LowerHemisphereColor)
			&& FMath::IsFinite(R.CloudAOStrength)
			&& FMath::IsFinite(R.FogDensity)
			&& FMath::IsFinite(R.FogHeightFalloff)
			&& FMath::IsFinite(R.FogStartDistanceCm)
			&& FMath::IsFinite(R.FogMaxOpacity)
			&& FMath::IsFinite(R.TargetSkyCoverageFrac)
			&& FMath::IsFinite(R.CloudGlobalCoverageBias)
			&& FMath::IsFinite(R.CloudGlobalDensity)
			&& FMath::IsFinite(R.CloudGlobalScale)
			&& IsFiniteColor(R.CloudAlbedoColor)
			&& FMath::IsFinite(R.CloudLayerBottomKm)
			&& FMath::IsFinite(R.CloudLayerHeightKm)
			&& FMath::IsFinite(R.OnTrackExposureBiasDelta)
			&& FMath::IsFinite(R.ShowroomExposureBiasDelta)
			&& FMath::IsFinite(R.ShowcaseExposureBiasDelta)
			&& IsFiniteColor(R.HighlightGainTint)
			&& IsFiniteColor(R.ShadowGammaTint)
			&& FMath::IsFinite(R.SaturationScale)
			&& FMath::IsFinite(R.ContrastScale)
			&& FMath::IsFinite(R.AmbientTempC)
			&& FMath::IsFinite(R.TrackTempC);
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourAtmosphereContractAndRecipesTest, "UnrealTour.Rendering.Atmosphere",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourAtmosphereContractAndRecipesTest::RunTest(const FString&)
{
	using namespace TourAtmosphere;
	using namespace TourLookDev;
	using TourTrackRegistry::ETourCircuitId;

	// 1. Exhaustive 24-hour local clock mapping (0..23) + out-of-range fallback (-1, 24).
	for (int32 Hour = 0; Hour <= 23; ++Hour)
	{
		const ETourResolvedTimeOfDay Expected =
			(Hour >= 5 && Hour <= 10) ? ETourResolvedTimeOfDay::Morning
			: ((Hour >= 11 && Hour <= 15) ? ETourResolvedTimeOfDay::Noon : ETourResolvedTimeOfDay::Dusk);
		TestEqual(
			FString::Printf(TEXT("ResolveLocalHourToTimeOfDay(%d)"), Hour),
			ResolveLocalHourToTimeOfDay(Hour),
			Expected);
	}
	TestEqual(TEXT("Out-of-range Hour -1 safely falls back to Noon"),
		ResolveLocalHourToTimeOfDay(-1), ETourResolvedTimeOfDay::Noon);
	TestEqual(TEXT("Out-of-range Hour 24 safely falls back to Noon"),
		ResolveLocalHourToTimeOfDay(24), ETourResolvedTimeOfDay::Noon);
	TestEqual(TEXT("Out-of-range Hour -100 safely falls back to Noon"),
		ResolveLocalHourToTimeOfDay(-100), ETourResolvedTimeOfDay::Noon);
	TestEqual(TEXT("Out-of-range Hour 99 safely falls back to Noon"),
		ResolveLocalHourToTimeOfDay(99), ETourResolvedTimeOfDay::Noon);

	// 2. Serialization ID / parser round-trips & invalid inputs.
	{
		ETourTimeOfDaySetting ParsedTod = ETourTimeOfDaySetting::Auto;
		TestTrue(TEXT("Parse auto"), ParseTimeOfDaySetting(TEXT("auto"), ParsedTod) && ParsedTod == ETourTimeOfDaySetting::Auto);
		TestTrue(TEXT("Parse morning"), ParseTimeOfDaySetting(TEXT("Morning"), ParsedTod) && ParsedTod == ETourTimeOfDaySetting::Morning);
		TestTrue(TEXT("Parse noon"), ParseTimeOfDaySetting(TEXT("  NOON "), ParsedTod) && ParsedTod == ETourTimeOfDaySetting::Noon);
		TestTrue(TEXT("Parse dusk"), ParseTimeOfDaySetting(TEXT("dusk"), ParsedTod) && ParsedTod == ETourTimeOfDaySetting::Dusk);
		TestFalse(TEXT("Reject unknown ToD"), ParseTimeOfDaySetting(TEXT("midnight"), ParsedTod));

		ETourWeather ParsedWx = ETourWeather::Clear;
		TestTrue(TEXT("Parse clear"), ParseWeather(TEXT("clear"), ParsedWx) && ParsedWx == ETourWeather::Clear);
		TestTrue(TEXT("Parse cloudy"), ParseWeather(TEXT("Cloudy"), ParsedWx) && ParsedWx == ETourWeather::Cloudy);
		TestTrue(TEXT("Parse overcast"), ParseWeather(TEXT(" OVERCAST "), ParsedWx) && ParsedWx == ETourWeather::Overcast);
		TestFalse(TEXT("Reject unknown weather"), ParseWeather(TEXT("blizzard"), ParsedWx));
	}

	// 3. CI / automation determinism guard & explicit CLI/manual/mock-hour overrides.
	{
		for (const TCHAR* CiCmd : {
			TEXT("-TourSmoke"), TEXT("-TourAI"), TEXT("-TourProbe"),
			TEXT("-TourLapTest"), TEXT("-TourPhoto"), TEXT("-RenderOffscreen") })
		{
			TestTrue(FString::Printf(TEXT("Determinism guard active for %s"), CiCmd),
				ShouldUseDeterministicAutoFallback(CiCmd));
		}

		// Auto + bDeterministicAuto=true pins every local hour 0..23 deterministically to Noon + Clear.
		const FTourAtmosphereSelection AutoClear{ ETourTimeOfDaySetting::Auto, ETourWeather::Clear };
		for (int32 Hour = 0; Hour <= 23; ++Hour)
		{
			const FTourResolvedAtmosphere Res = ResolveAtmosphere(AutoClear, Hour, /*bDeterministicAuto=*/true);
			TestEqual(TEXT("Deterministic Auto resolves to Noon"), Res.TimeOfDay, ETourResolvedTimeOfDay::Noon);
			TestEqual(TEXT("Deterministic Auto preserves Clear"), Res.Weather, ETourWeather::Clear);
			TestTrue(TEXT("Deterministic Auto sets bResolvedFromAuto"), Res.bResolvedFromAuto);
			TestTrue(TEXT("Deterministic Auto sets bDeterministicFallback"), Res.bDeterministicFallback);
			TestEqual(TEXT("Deterministic Auto sets LocalHourUsed=-1"), Res.LocalHourUsed, -1);
		}

		// Auto + explicit weather under deterministic mode pins ToD=Noon while preserving explicit Weather.
		const FTourAtmosphereSelection AutoOvercast{ ETourTimeOfDaySetting::Auto, ETourWeather::Overcast };
		const FTourResolvedAtmosphere ResAutoWx = ResolveAtmosphere(AutoOvercast, 22, /*bDeterministicAuto=*/true);
		TestEqual(TEXT("Deterministic Auto+Overcast pins ToD=Noon"), ResAutoWx.TimeOfDay, ETourResolvedTimeOfDay::Noon);
		TestEqual(TEXT("Deterministic Auto+Overcast preserves Overcast"), ResAutoWx.Weather, ETourWeather::Overcast);

		// Explicit Manual Morning/Dusk bypasses deterministic Auto fallback.
		const FTourResolvedAtmosphere ResManualMorning = ResolveAtmosphere(
			{ ETourTimeOfDaySetting::Morning, ETourWeather::Cloudy }, 13, /*bDeterministicAuto=*/true);
		TestEqual(TEXT("Manual Morning bypasses deterministic fallback"), ResManualMorning.TimeOfDay, ETourResolvedTimeOfDay::Morning);
		TestEqual(TEXT("Manual Morning preserves Cloudy"), ResManualMorning.Weather, ETourWeather::Cloudy);
		TestFalse(TEXT("Manual Morning sets bResolvedFromAuto=false"), ResManualMorning.bResolvedFromAuto);
		TestFalse(TEXT("Manual Morning sets bDeterministicFallback=false"), ResManualMorning.bDeterministicFallback);

		const FTourResolvedAtmosphere ResManualDusk = ResolveAtmosphere(
			{ ETourTimeOfDaySetting::Dusk, ETourWeather::Overcast }, 12, /*bDeterministicAuto=*/true);
		TestEqual(TEXT("Manual Dusk bypasses deterministic fallback"), ResManualDusk.TimeOfDay, ETourResolvedTimeOfDay::Dusk);
		TestEqual(TEXT("Manual Dusk preserves Overcast"), ResManualDusk.Weather, ETourWeather::Overcast);

		// Explicit -TourMockLocalHour=<h> overrides deterministic Auto fallback deterministically.
		const FTourResolvedAtmosphere ResMock8 = ResolveAtmosphereNow(AutoClear, TEXT("-RenderOffscreen -TourMockLocalHour=8"));
		TestEqual(TEXT("-TourMockLocalHour=8 resolves Auto to Morning"), ResMock8.TimeOfDay, ETourResolvedTimeOfDay::Morning);
		TestTrue(TEXT("-TourMockLocalHour=8 keeps bResolvedFromAuto=true"), ResMock8.bResolvedFromAuto);
		TestFalse(TEXT("-TourMockLocalHour=8 clears bDeterministicFallback"), ResMock8.bDeterministicFallback);
		TestEqual(TEXT("-TourMockLocalHour=8 records LocalHourUsed=8"), ResMock8.LocalHourUsed, 8);

		const FTourResolvedAtmosphere ResMock20 = ResolveAtmosphereNow(AutoClear, TEXT("-TourSmoke -TourMockLocalHour=20"));
		TestEqual(TEXT("-TourMockLocalHour=20 resolves Auto to Dusk"), ResMock20.TimeOfDay, ETourResolvedTimeOfDay::Dusk);
		TestEqual(TEXT("-TourMockLocalHour=20 records LocalHourUsed=20"), ResMock20.LocalHourUsed, 20);

		// Non-deterministic interactive Auto maps local hour directly.
		const FTourResolvedAtmosphere ResInteractive = ResolveAtmosphere(AutoClear, 7, /*bDeterministicAuto=*/false);
		TestEqual(TEXT("Interactive Auto at 07:00 resolves to Morning"), ResInteractive.TimeOfDay, ETourResolvedTimeOfDay::Morning);
		TestFalse(TEXT("Interactive Auto clears bDeterministicFallback"), ResInteractive.bDeterministicFallback);
		TestEqual(TEXT("Interactive Auto records LocalHourUsed=7"), ResInteractive.LocalHourUsed, 7);
	}

	// 4. Exhaustive 27-recipe physical bounds & monotonicity (3 tracks x 3 ToD x 3 Weather).
	const ETourCircuitId Tracks[] = {
		ETourCircuitId::SilverstoneGP,
		ETourCircuitId::SpaFrancorchamps,
		ETourCircuitId::SuzukaGP
	};
	const ETourResolvedTimeOfDay Tods[] = {
		ETourResolvedTimeOfDay::Morning,
		ETourResolvedTimeOfDay::Noon,
		ETourResolvedTimeOfDay::Dusk
	};
	const ETourWeather Weathers[] = {
		ETourWeather::Clear,
		ETourWeather::Cloudy,
		ETourWeather::Overcast
	};

	for (const ETourCircuitId CircuitId : Tracks)
	{
		const FString TrackLabel = TourTrackRegistry::ById(CircuitId).TrackId.ToString();

		// Sun elevation bounds & monotonicity across TimeOfDay (using Clear as reference).
		const FTourAtmosphereRecipe MorningClear = FTourLookDev::BuildAtmosphereRecipe(
			CircuitId, { ETourResolvedTimeOfDay::Morning, ETourWeather::Clear, false, false, -1 }, true);
		const FTourAtmosphereRecipe NoonClear = FTourLookDev::BuildAtmosphereRecipe(
			CircuitId, { ETourResolvedTimeOfDay::Noon, ETourWeather::Clear, false, false, -1 }, true);
		const FTourAtmosphereRecipe DuskClear = FTourLookDev::BuildAtmosphereRecipe(
			CircuitId, { ETourResolvedTimeOfDay::Dusk, ETourWeather::Clear, false, false, -1 }, true);

		TestTrue(FString::Printf(TEXT("%s Dusk pitch in [-11, -7]"), *TrackLabel),
			DuskClear.SunPitchDeg <= -7.0f && DuskClear.SunPitchDeg >= -11.0f);
		TestTrue(FString::Printf(TEXT("%s Morning pitch in [-19, -14]"), *TrackLabel),
			MorningClear.SunPitchDeg <= -14.0f && MorningClear.SunPitchDeg >= -19.0f);
		TestTrue(FString::Printf(TEXT("%s Noon pitch in [-56, -46]"), *TrackLabel),
			NoonClear.SunPitchDeg <= -46.0f && NoonClear.SunPitchDeg >= -56.0f);
		TestTrue(FString::Printf(TEXT("%s sun elevation strictly monotonic |Dusk| < |Morning| < |Noon|"), *TrackLabel),
			FMath::Abs(DuskClear.SunPitchDeg) < FMath::Abs(MorningClear.SunPitchDeg) &&
			FMath::Abs(MorningClear.SunPitchDeg) < FMath::Abs(NoonClear.SunPitchDeg));

		// Distinct east -> south -> west sun azimuths across the three periods.
		TestTrue(FString::Printf(TEXT("%s Morning/Noon/Dusk sun azimuths are distinct"), *TrackLabel),
			FMath::Abs(MorningClear.SunYawDeg - NoonClear.SunYawDeg) > 45.0f &&
			FMath::Abs(NoonClear.SunYawDeg - DuskClear.SunYawDeg) > 45.0f);

		for (const ETourResolvedTimeOfDay Tod : Tods)
		{
			const FTourAtmosphereRecipe Clear = FTourLookDev::BuildAtmosphereRecipe(
				CircuitId, { Tod, ETourWeather::Clear, false, false, -1 }, true);
			const FTourAtmosphereRecipe Cloudy = FTourLookDev::BuildAtmosphereRecipe(
				CircuitId, { Tod, ETourWeather::Cloudy, false, false, -1 }, true);
			const FTourAtmosphereRecipe Overcast = FTourLookDev::BuildAtmosphereRecipe(
				CircuitId, { Tod, ETourWeather::Overcast, false, false, -1 }, true);

			const FString Prefix = FString::Printf(TEXT("%s/%s"), *TrackLabel, ResolvedTimeOfDayId(Tod));

			// Monotonic weather physical response.
			TestTrue(FString::Printf(TEXT("%s SunIntensity Clear > Cloudy > Overcast"), *Prefix),
				Clear.SunIntensityLux > Cloudy.SunIntensityLux && Cloudy.SunIntensityLux > Overcast.SunIntensityLux);
			TestTrue(FString::Printf(TEXT("%s SourceAngle Clear < Cloudy < Overcast"), *Prefix),
				Clear.SunSourceAngleDeg < Cloudy.SunSourceAngleDeg && Cloudy.SunSourceAngleDeg < Overcast.SunSourceAngleDeg);
			TestTrue(FString::Printf(TEXT("%s SkyLight Clear < Cloudy < Overcast"), *Prefix),
				Clear.SkyLightIntensity < Cloudy.SkyLightIntensity && Cloudy.SkyLightIntensity < Overcast.SkyLightIntensity);
			TestTrue(FString::Printf(TEXT("%s CloudCoverageBias Clear < Cloudy < Overcast"), *Prefix),
				Clear.CloudGlobalCoverageBias < Cloudy.CloudGlobalCoverageBias &&
				Cloudy.CloudGlobalCoverageBias < Overcast.CloudGlobalCoverageBias);
			TestTrue(FString::Printf(TEXT("%s CloudDensity Clear < Cloudy < Overcast"), *Prefix),
				Clear.CloudGlobalDensity < Cloudy.CloudGlobalDensity &&
				Cloudy.CloudGlobalDensity < Overcast.CloudGlobalDensity);

			// TargetSkyCoverageFrac physical bands.
			TestTrue(FString::Printf(TEXT("%s Clear coverage in [0.12, 0.20]"), *Prefix),
				Clear.TargetSkyCoverageFrac >= 0.12f && Clear.TargetSkyCoverageFrac <= 0.20f);
			TestTrue(FString::Printf(TEXT("%s Cloudy coverage in [0.48, 0.62]"), *Prefix),
				Cloudy.TargetSkyCoverageFrac >= 0.48f && Cloudy.TargetSkyCoverageFrac <= 0.62f);
			TestTrue(FString::Printf(TEXT("%s Overcast coverage in [0.82, 0.94]"), *Prefix),
				Overcast.TargetSkyCoverageFrac >= 0.82f && Overcast.TargetSkyCoverageFrac <= 0.94f);

			// Overcast anti-mud / anti-plastic guardrails.
			TestTrue(FString::Printf(TEXT("%s Overcast preserves crisp contrast >= 1.03"), *Prefix),
				Overcast.ContrastScale >= 1.03f);
			TestTrue(FString::Printf(TEXT("%s Overcast lowers LowerHemisphereColor below Clear"), *Prefix),
				Overcast.LowerHemisphereColor.R < Clear.LowerHemisphereColor.R);

			// Finite values & thermal metadata sanity across all 3 weathers.
			for (const ETourWeather Wx : Weathers)
			{
				const FTourAtmosphereRecipe R = FTourLookDev::BuildAtmosphereRecipe(
					CircuitId, { Tod, Wx, false, false, -1 }, true);
				const FString Cell = FString::Printf(TEXT("%s/%s"), *Prefix, WeatherId(Wx));
				TestTrue(FString::Printf(TEXT("%s all recipe floats finite"), *Cell), IsRecipeFinite(R));
				TestTrue(FString::Printf(TEXT("%s positive intensities & fog"), *Cell),
					R.SunIntensityLux > 0.0f && R.SkyLightIntensity > 0.0f && R.FogDensity > 0.0f && R.CloudLayerHeightKm > 0.0f);
				TestTrue(FString::Printf(TEXT("%s AmbientTempC < TrackTempC within [5, 65]"), *Cell),
					R.AmbientTempC >= 5.0f && R.TrackTempC <= 65.0f && R.AmbientTempC < R.TrackTempC);
			}

			// 5. bCloudsVisible == false fallback invariants.
			const FTourAtmosphereRecipe ClearNoClouds = FTourLookDev::BuildAtmosphereRecipe(
				CircuitId, { Tod, ETourWeather::Clear, false, false, -1 }, false);
			const FTourAtmosphereRecipe CloudyNoClouds = FTourLookDev::BuildAtmosphereRecipe(
				CircuitId, { Tod, ETourWeather::Cloudy, false, false, -1 }, false);
			const FTourAtmosphereRecipe OvercastNoClouds = FTourLookDev::BuildAtmosphereRecipe(
				CircuitId, { Tod, ETourWeather::Overcast, false, false, -1 }, false);

			TestTrue(FString::Printf(TEXT("%s bClouds=false Overcast Rayleigh < Clear"), *Prefix),
				OvercastNoClouds.RayleighScale < ClearNoClouds.RayleighScale);
			TestTrue(FString::Printf(TEXT("%s bClouds=false Overcast Mie > Clear"), *Prefix),
				OvercastNoClouds.MieScatteringScale > ClearNoClouds.MieScatteringScale);
			TestTrue(FString::Printf(TEXT("%s bClouds=false Overcast MultiScattering > 1.2"), *Prefix),
				OvercastNoClouds.MultiScatteringFactor > 1.2f);
			TestTrue(FString::Printf(TEXT("%s bClouds=false Cloudy Rayleigh < Clear & Mie > Clear"), *Prefix),
				CloudyNoClouds.RayleighScale < ClearNoClouds.RayleighScale &&
				CloudyNoClouds.MieScatteringScale > ClearNoClouds.MieScatteringScale);
			TestTrue(FString::Printf(TEXT("%s bClouds=false zeros CloudShadow & CloudAO"), *Prefix),
				FMath::IsNearlyZero(OvercastNoClouds.CloudShadowStrength) &&
				FMath::IsNearlyZero(OvercastNoClouds.CloudAOStrength) &&
				FMath::IsNearlyZero(CloudyNoClouds.CloudShadowStrength) &&
				FMath::IsNearlyZero(CloudyNoClouds.CloudAOStrength) &&
				FMath::IsNearlyZero(ClearNoClouds.CloudShadowStrength) &&
				FMath::IsNearlyZero(ClearNoClouds.CloudAOStrength));
		}
	}

	// 6. Component application invariants (zero null-world crash, static SkyLight, no VolumetricFog, bClouds=false sync).
	{
		const FTourResolvedAtmosphere PrevActive = FTourLookDev::GetActiveAtmosphere();

		UDirectionalLightComponent* Sun = NewObject<UDirectionalLightComponent>(GetTransientPackage());
		USkyAtmosphereComponent* Atmosphere = NewObject<USkyAtmosphereComponent>(GetTransientPackage());
		USkyLightComponent* SkyLight = NewObject<USkyLightComponent>(GetTransientPackage());
		UExponentialHeightFogComponent* Fog = NewObject<UExponentialHeightFogComponent>(GetTransientPackage());
		UVolumetricCloudComponent* Clouds = NewObject<UVolumetricCloudComponent>(GetTransientPackage());
		FAtmosphereComponents Comps{ Sun, Atmosphere, SkyLight, Fog, Clouds };

		// Apply Dusk + Overcast with clouds ON
		const FTourResolvedAtmosphere DuskOvercast{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Overcast, false, false, -1 };
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SuzukaGP, DuskOvercast, /*bCloudsVisible=*/true, Comps);
		TestEqual(TEXT("GetActiveAtmosphere reflects Dusk+Overcast"), FTourLookDev::GetActiveAtmosphere(), DuskOvercast);
		TestFalse(TEXT("SkyLight never enables bRealTimeCapture"), SkyLight->bRealTimeCapture);
		TestFalse(TEXT("Fog never enables VolumetricFog"), Fog->bEnableVolumetricFog != 0);
		TestTrue(TEXT("Sun pitch updated to Suzuka Dusk (-10.5 deg)"),
			FMath::IsNearlyEqual(static_cast<float>(Sun->GetRelativeRotation().Pitch), -10.5f, 1.e-2f));
		TestTrue(TEXT("Sun SourceAngle widened to 14.0 deg for Overcast"),
			FMath::IsNearlyEqual(Sun->LightSourceAngle, 14.0f, 1.e-2f));
		TestTrue(TEXT("Sun casts cloud shadows when bCloudsVisible=true"), Sun->bCastCloudShadows != 0);
		TestTrue(TEXT("SkyLight enables CloudAO when bCloudsVisible=true"), SkyLight->bCloudAmbientOcclusion != 0);

		// Switch to Noon + Overcast with bCloudsVisible=false
		const FTourResolvedAtmosphere NoonOvercast{ ETourResolvedTimeOfDay::Noon, ETourWeather::Overcast, false, false, -1 };
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SilverstoneGP, NoonOvercast, /*bCloudsVisible=*/false, Comps);
		TestFalse(TEXT("bClouds=false disables Sun bCastCloudShadows"), Sun->bCastCloudShadows != 0);
		TestTrue(TEXT("bClouds=false zeros Sun CloudShadowStrength"), FMath::IsNearlyZero(Sun->CloudShadowStrength));
		TestFalse(TEXT("bClouds=false disables SkyLight bCloudAmbientOcclusion"), SkyLight->bCloudAmbientOcclusion != 0);
		TestTrue(TEXT("bClouds=false zeros SkyLight CloudAmbientOcclusionStrength"),
			FMath::IsNearlyZero(SkyLight->CloudAmbientOcclusionStrength));
		TestFalse(TEXT("bClouds=false hides VolumetricCloudComponent"), Clouds->IsVisible());
		TestTrue(TEXT("bClouds=false Overcast reduces RayleighScale for cool-gray sky dome"),
			Atmosphere->RayleighScatteringScale < 0.025f);
		TestTrue(TEXT("bClouds=false Overcast raises MieScatteringScale for overcast scatter"),
			Atmosphere->MieScatteringScale > 0.005f);

		// Restore cached active atmosphere to previous state (Noon + Clear).
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SilverstoneGP, PrevActive, /*bCloudsVisible=*/true, Comps);
	}

	// 7. Post-process baseline identity on Noon+Clear & Overcast/Dusk modulation invariants.
	{
		const FTourResolvedAtmosphere NoonClear{ ETourResolvedTimeOfDay::Noon, ETourWeather::Clear, false, false, -1 };
		const FTourResolvedAtmosphere NoonOvercast{ ETourResolvedTimeOfDay::Noon, ETourWeather::Overcast, false, false, -1 };
		const FTourResolvedAtmosphere DuskClear{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Clear, false, false, -1 };

		FPostProcessSettings BaseTrack, AtmosTrack;
		FTourLookDev::ConfigureCameraPostProcess(BaseTrack);
		FTourLookDev::ApplyAtmospherePostProcess(AtmosTrack, EPostProcessContext::OnTrack, NoonClear, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Noon+Clear OnTrack AutoExposureBias bit-identical to baseline (0.24)"),
			FMath::IsNearlyEqual(AtmosTrack.AutoExposureBias, BaseTrack.AutoExposureBias, 1.e-6f));
		TestTrue(TEXT("Noon+Clear OnTrack FilmToe bit-identical to baseline (0.46)"),
			FMath::IsNearlyEqual(AtmosTrack.FilmToe, BaseTrack.FilmToe, 1.e-6f));

		FPostProcessSettings BaseShowroom, AtmosShowroom;
		FTourLookDev::ConfigureShowroomPostProcess(BaseShowroom);
		FTourLookDev::ApplyAtmospherePostProcess(AtmosShowroom, EPostProcessContext::Showroom, NoonClear, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Noon+Clear Showroom AutoExposureBias bit-identical to baseline (-0.86)"),
			FMath::IsNearlyEqual(AtmosShowroom.AutoExposureBias, BaseShowroom.AutoExposureBias, 1.e-6f));

		FPostProcessSettings OvercastTrack;
		FTourLookDev::ApplyAtmospherePostProcess(OvercastTrack, EPostProcessContext::OnTrack, NoonOvercast, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Overcast anti-mud FilmToe == 0.45"),
			FMath::IsNearlyEqual(OvercastTrack.FilmToe, 0.45f, 1.e-4f));
		TestTrue(TEXT("Overcast anti-mud ColorContrast >= 1.035"),
			OvercastTrack.ColorContrast.X >= 1.035f - 1.e-4f);
		TestTrue(TEXT("Overcast lifts exposure bias above Noon+Clear"),
			OvercastTrack.AutoExposureBias > BaseTrack.AutoExposureBias);

		FPostProcessSettings DuskTrack;
		FTourLookDev::ApplyAtmospherePostProcess(DuskTrack, EPostProcessContext::OnTrack, DuskClear, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Dusk lifts OnTrack exposure bias for unlit track readability"),
			DuskTrack.AutoExposureBias > BaseTrack.AutoExposureBias + 0.30f);
	}

	return !HasAnyErrors();
}

#endif
