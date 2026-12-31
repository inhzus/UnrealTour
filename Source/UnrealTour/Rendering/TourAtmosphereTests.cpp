#include "TourLookDev.h"
#include "../TourAtmosphereTypes.h"
#include "../Track/MonzaSurveyMeta.h"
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
			&& FMath::IsFinite(R.CloudTracingMaxDistanceKm)
			&& FMath::IsFinite(R.OnTrackExposureBiasDelta)
			&& FMath::IsFinite(R.ShowroomExposureBiasDelta)
			&& FMath::IsFinite(R.ShowcaseExposureBiasDelta)
			&& FMath::IsFinite(R.OnTrackAutoExposureMinBrightness)
			&& FMath::IsFinite(R.OnTrackFilmToe)
			&& FMath::IsFinite(R.OnTrackBloomThreshold)
			&& FMath::IsFinite(R.OnTrackBloomIntensity)
			&& FMath::IsFinite(R.OnTrackBloomSizeScale)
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

	// 4. Exhaustive dynamic N-track physical bounds & monotonicity (all registered tracks x 3 ToD x 3 Weather = 36/36+).
	const TArray<TourTrackRegistry::FTourTrackDescriptor>& AllTracks = TourTrackRegistry::All();
	TestTrue(TEXT("TourTrackRegistry::All() exposes >= 4 circuits (36+ atmosphere recipes)"), AllTracks.Num() >= 4);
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

	for (const TourTrackRegistry::FTourTrackDescriptor& TrackDesc : AllTracks)
	{
		const ETourCircuitId CircuitId = TrackDesc.CircuitId;
		const FString TrackLabel = TrackDesc.TrackId.ToString();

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

		// Distinct east -> south -> west sun azimuths across the three periods (shortest wrapped angular separation).
		TestTrue(FString::Printf(TEXT("%s Morning/Noon/Dusk sun azimuths are distinct (> 45 deg)"), *TrackLabel),
			FMath::Abs(FMath::FindDeltaAngleDegrees(MorningClear.SunYawDeg, NoonClear.SunYawDeg)) > 45.0f &&
			FMath::Abs(FMath::FindDeltaAngleDegrees(NoonClear.SunYawDeg, DuskClear.SunYawDeg)) > 45.0f);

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
		constexpr float ExpectedOvercastSunSourceAngleDeg = 7.5f; // P1.0-C2 calibrated stratus penumbra (deg)
		constexpr float SunAngleToleranceDeg = 1.e-2f;
		TestTrue(TEXT("Sun SourceAngle calibrated to 7.5 deg for Overcast (P1.0-C2)"),
			FMath::IsNearlyEqual(Sun->LightSourceAngle, ExpectedOvercastSunSourceAngleDeg, SunAngleToleranceDeg));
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

		// Legacy 2-arg ApplyTrackAtmosphere must forward to the 5-arg data-driven overload
		// so Monza GP applies its exact Lombardy recipe (never silently falling back to Silverstone).
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::MonzaGP, Comps);
		TestTrue(TEXT("Legacy 2-arg ApplyTrackAtmosphere(MonzaGP) applies Monza Noon pitch (-50.5 deg)"),
			FMath::IsNearlyEqual(static_cast<float>(Sun->GetRelativeRotation().Pitch), -50.5f, 1.e-2f));
		TestTrue(TEXT("Legacy 2-arg ApplyTrackAtmosphere(MonzaGP) applies P0-1 Monza SkyLight intensity (1.404)"),
			FMath::IsNearlyEqual(SkyLight->Intensity, 1.404f, 1.e-3f));
		TestTrue(TEXT("Legacy 2-arg ApplyTrackAtmosphere(MonzaGP) applies P0-1 warm-green LowerHemisphereTint"),
			SkyLight->LowerHemisphereColor.R >= 0.150f && SkyLight->LowerHemisphereColor.R <= 0.176f &&
			SkyLight->LowerHemisphereColor.G >= 0.148f && SkyLight->LowerHemisphereColor.G <= 0.174f &&
			SkyLight->LowerHemisphereColor.B >= 0.130f && SkyLight->LowerHemisphereColor.B <= 0.150f &&
			SkyLight->LowerHemisphereColor.R > SkyLight->LowerHemisphereColor.B &&
			SkyLight->LowerHemisphereColor.G > SkyLight->LowerHemisphereColor.B);
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SilverstoneGP, PrevActive, /*bCloudsVisible=*/true, Comps);
	}

	// 7. Post-process baseline identity on Noon+Clear & Overcast/Dusk modulation invariants.
	{
		const FTourResolvedAtmosphere NoonClear{ ETourResolvedTimeOfDay::Noon, ETourWeather::Clear, false, false, -1 };
		const FTourResolvedAtmosphere NoonOvercast{ ETourResolvedTimeOfDay::Noon, ETourWeather::Overcast, false, false, -1 };
		const FTourResolvedAtmosphere DuskClear{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Clear, false, false, -1 };
		const FTourResolvedAtmosphere DuskOvercast{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Overcast, false, false, -1 };

		FPostProcessSettings BaseTrack, AtmosTrack;
		FTourLookDev::ConfigureCameraPostProcess(BaseTrack);
		for (const ETourCircuitId Circuit : {
			ETourCircuitId::SilverstoneGP,
			ETourCircuitId::SpaFrancorchamps,
			ETourCircuitId::SuzukaGP })
		{
			FTourLookDev::ApplyAtmospherePostProcess(AtmosTrack, EPostProcessContext::OnTrack, NoonClear, Circuit, true);
			const TourTrackRegistry::FAtmospherePreset& Preset = TourTrackRegistry::ById(Circuit).Atmosphere;
			TestTrue(TEXT("Noon+Clear OnTrack P0-1 AutoExposureBias == baseline + preset + 0.06"),
				FMath::IsNearlyEqual(AtmosTrack.AutoExposureBias, BaseTrack.AutoExposureBias + Preset.OnTrackExposureBiasOffset + 0.06f, 1.e-5f));
			TestTrue(TEXT("Noon+Clear OnTrack P0-1 FilmToe == 0.475"),
				FMath::IsNearlyEqual(AtmosTrack.FilmToe, 0.475f, 1.e-5f));
			TestTrue(TEXT("Noon+Clear OnTrack SpeedUp/SpeedDown/MinBrightness match data-driven FAtmospherePreset"),
				FMath::IsNearlyEqual(AtmosTrack.AutoExposureSpeedUp, Preset.OnTrackAutoExposureSpeedUp, 1.e-6f) &&
				FMath::IsNearlyEqual(AtmosTrack.AutoExposureSpeedDown, Preset.OnTrackAutoExposureSpeedDown, 1.e-6f) &&
				FMath::IsNearlyEqual(AtmosTrack.AutoExposureMinBrightness, Preset.OnTrackAutoExposureMinBrightness, 1.e-6f));
		}
		// Silverstone remains 100% bit-identical to ConfigureCameraPostProcess baseline.
		FTourLookDev::ApplyAtmospherePostProcess(AtmosTrack, EPostProcessContext::OnTrack, NoonClear, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Silverstone Noon+Clear SpeedUp/SpeedDown/MinBrightness bit-identical to baseline"),
			FMath::IsNearlyEqual(AtmosTrack.AutoExposureSpeedUp, BaseTrack.AutoExposureSpeedUp, 1.e-6f) &&
			FMath::IsNearlyEqual(AtmosTrack.AutoExposureSpeedDown, BaseTrack.AutoExposureSpeedDown, 1.e-6f) &&
			FMath::IsNearlyEqual(AtmosTrack.AutoExposureMinBrightness, BaseTrack.AutoExposureMinBrightness, 1.e-6f));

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
		TestTrue(TEXT("Item 553 3A + P0-1: Dusk Clear uses bounded OnTrack exposure lift (+0.22 <= +0.24) and raised bloom threshold (1.55)"),
			FMath::IsNearlyEqual(DuskTrack.AutoExposureBias, BaseTrack.AutoExposureBias + 0.22f, 1.e-4f) &&
			FMath::IsNearlyEqual(DuskTrack.BloomThreshold, 1.55f, 1.e-4f) &&
			FMath::IsNearlyEqual(DuskTrack.BloomIntensity, 0.26f, 1.e-4f));

		// Visuals 2.2B Wave 1: Noon Clear cool-sky separation (warm sun vs cool azure shadow fill).
		const FTourAtmosphereRecipe SilverstoneNoon = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::SilverstoneGP, NoonClear, true);
		TestTrue(TEXT("Visuals 2.2B: Silverstone Noon Clear uses cool azure SkyLightColor (0.94, 0.99, 1.08)"),
			FMath::IsNearlyEqual(SilverstoneNoon.SkyLightColor.R, 0.94f, 1.e-3f) &&
			FMath::IsNearlyEqual(SilverstoneNoon.SkyLightColor.G, 0.99f, 1.e-3f) &&
			FMath::IsNearlyEqual(SilverstoneNoon.SkyLightColor.B, 1.08f, 1.e-3f) &&
			SilverstoneNoon.SkyLightColor.B > SilverstoneNoon.SkyLightColor.R);

		// 8. Monza GP Lombardy 45.6 deg N atmosphere, Lesmo forest anti-pumping PP & Helicopter Overview shadow reach.
		const FTourAtmosphereRecipe MonzaMorning = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::MonzaGP, { ETourResolvedTimeOfDay::Morning, ETourWeather::Clear, false, false, -1 }, true);
		const FTourAtmosphereRecipe MonzaNoon = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::MonzaGP, NoonClear, true);
		const FTourAtmosphereRecipe MonzaDusk = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::MonzaGP, DuskClear, true);

		TestTrue(TEXT("Monza Noon uses data-driven Lombardy SunColor (1.0, 0.972, 0.925)"),
			FMath::IsNearlyEqual(MonzaNoon.SunColor.R, 1.0f, 1.e-3f) &&
			FMath::IsNearlyEqual(MonzaNoon.SunColor.G, 0.972f, 1.e-3f) &&
			FMath::IsNearlyEqual(MonzaNoon.SunColor.B, 0.925f, 1.e-3f));
		TestTrue(TEXT("Visuals 2.2B: Monza Noon uses cool-calibrated Lombardy SkyLightColor (B > R)"),
			FMath::IsNearlyEqual(MonzaNoon.SkyLightColor.R, 0.9325f, 1.e-3f) &&
			FMath::IsNearlyEqual(MonzaNoon.SkyLightColor.G, 0.9925f, 1.e-3f) &&
			FMath::IsNearlyEqual(MonzaNoon.SkyLightColor.B, 1.0875f, 1.e-3f) &&
			MonzaNoon.SkyLightColor.B > MonzaNoon.SkyLightColor.R);
		TestTrue(TEXT("Monza Noon Clear P0-1 SkyLightIntensity calibrated for midday sun/sky contrast & ground bounce"),
			MonzaNoon.SkyLightIntensity >= 1.35f && MonzaNoon.SkyLightIntensity <= 1.45f &&
			MonzaNoon.LowerHemisphereColor.R >= 0.12f && MonzaNoon.LowerHemisphereColor.R <= 0.18f &&
			MonzaNoon.LowerHemisphereColor.G >= 0.12f && MonzaNoon.LowerHemisphereColor.G <= 0.18f);

		// Anti-glare verification: Morning/Noon/Dusk sun azimuths stay >= 53 deg off the N-S Rettifilo/Ascari-Parabolica axis.
		auto AxisOffDeg = [](float SunYawDeg, double AxisDeg) -> float
		{
			const float Delta = FMath::Abs(FMath::FindDeltaAngleDegrees(SunYawDeg, static_cast<float>(AxisDeg)));
			return FMath::Min(Delta, 180.0f - Delta);
		};
		const double RettifiloAxisDeg = TourCircuit::MonzaMeta::RettifiloHeadingDeg;
		TestTrue(TEXT("Monza Morning sun azimuth stays >= 60 deg off Rettifilo axis (zero head-on glare)"),
			AxisOffDeg(MonzaMorning.SunYawDeg, RettifiloAxisDeg) >= 60.0f);
		TestTrue(TEXT("Monza Noon sun azimuth stays >= 53 deg off Rettifilo axis (zero head-on glare)"),
			AxisOffDeg(MonzaNoon.SunYawDeg, RettifiloAxisDeg) >= 53.0f);
		TestTrue(TEXT("Monza Dusk sun azimuth stays >= 60 deg off Rettifilo axis (zero head-on glare)"),
			AxisOffDeg(MonzaDusk.SunYawDeg, RettifiloAxisDeg) >= 60.0f);

		// Lesmo / Serraglio forest tunnel anti-pumping OnTrack exposure tuning (scoped strictly to MonzaGP).
		FPostProcessSettings MonzaNoonPP;
		FTourLookDev::ApplyAtmospherePostProcess(MonzaNoonPP, EPostProcessContext::OnTrack, NoonClear, ETourCircuitId::MonzaGP, true);
		TestTrue(TEXT("Monza Noon+Clear OnTrack AutoExposureSpeedUp damped to 1.8"),
			FMath::IsNearlyEqual(MonzaNoonPP.AutoExposureSpeedUp, 1.8f, 1.e-4f));
		TestTrue(TEXT("Monza Noon+Clear OnTrack AutoExposureSpeedDown damped to 1.1"),
			FMath::IsNearlyEqual(MonzaNoonPP.AutoExposureSpeedDown, 1.1f, 1.e-4f));
		TestTrue(TEXT("Monza Noon+Clear OnTrack AutoExposureMinBrightness widened to -0.62"),
			FMath::IsNearlyEqual(MonzaNoonPP.AutoExposureMinBrightness, -0.62f, 1.e-4f));
		TestTrue(TEXT("Monza Noon+Clear OnTrack P0-1 uses balanced midday FilmToe == 0.475 & Bias == 0.30"),
			FMath::IsNearlyEqual(MonzaNoonPP.FilmToe, 0.475f, 1.e-4f) &&
			FMath::IsNearlyEqual(MonzaNoonPP.AutoExposureBias, 0.30f, 1.e-4f));

		FPostProcessSettings MonzaDuskOvercastPP;
		FTourLookDev::ApplyAtmospherePostProcess(MonzaDuskOvercastPP, EPostProcessContext::OnTrack, DuskOvercast, ETourCircuitId::MonzaGP, false);
		TestTrue(TEXT("Monza Dusk+Overcast keeps damped 1.8/1.1 speeds, -1.10 min brightness & 0.45 FilmToe"),
			FMath::IsNearlyEqual(MonzaDuskOvercastPP.AutoExposureSpeedUp, 1.8f, 1.e-4f) &&
			FMath::IsNearlyEqual(MonzaDuskOvercastPP.AutoExposureSpeedDown, 1.1f, 1.e-4f) &&
			FMath::IsNearlyEqual(MonzaDuskOvercastPP.AutoExposureMinBrightness, -1.10f, 1.e-4f) &&
			FMath::IsNearlyEqual(MonzaDuskOvercastPP.FilmToe, 0.45f, 1.e-4f));

		// Helicopter Overview shadow distance covers full 2.4 km Monza span without affecting in-race shadow budget.
		const float MonzaDriveShadowCm = FTourLookDev::ResolveShowcaseShadowDistanceCm(ETourCircuitId::MonzaGP, false, false);
		const float MonzaAerialShadowCm = FTourLookDev::ResolveShowcaseShadowDistanceCm(ETourCircuitId::MonzaGP, true, false);
		const float MonzaOverviewShadowCm = FTourLookDev::ResolveShowcaseShadowDistanceCm(ETourCircuitId::MonzaGP, true, true);
		TestTrue(TEXT("Monza in-race shadow distance preserves 270 m (27000 cm) budget"),
			FMath::IsNearlyEqual(MonzaDriveShadowCm, 27000.0f, 1.0f));
		TestTrue(TEXT("Monza Orbit/Cinematic aerial showcase shadow distance == 700 m"),
			FMath::IsNearlyEqual(MonzaAerialShadowCm, 70000.0f, 1.0f));
		TestTrue(TEXT("Monza Helicopter Overview shadow distance covers full 2.4 km span + slant (>= 4200 m)"),
			MonzaOverviewShadowCm >= 420000.0f && MonzaOverviewShadowCm <= 550000.0f);

		// 9. Wave 2A LightRain & HeavyRain atmosphere recipes + Showroom isolation clamp + Visuals 2.2B Wave 1 guards.
		const FTourResolvedAtmosphere NoonLightRain{ ETourResolvedTimeOfDay::Noon, ETourWeather::LightRain, false, false, -1 };
		const FTourResolvedAtmosphere NoonHeavyRain{ ETourResolvedTimeOfDay::Noon, ETourWeather::HeavyRain, false, false, -1 };
		const FTourResolvedAtmosphere DuskHeavyRain{ ETourResolvedTimeOfDay::Dusk, ETourWeather::HeavyRain, false, false, -1 };
		const FTourAtmosphereRecipe LightRainRecipe = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::SilverstoneGP, NoonLightRain, true);
		const FTourAtmosphereRecipe HeavyRainRecipe = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::SilverstoneGP, NoonHeavyRain, true);
		const FTourAtmosphereRecipe MonzaDuskHeavyRain = FTourLookDev::BuildAtmosphereRecipe(
			ETourCircuitId::MonzaGP, DuskHeavyRain, true);
		TestTrue(TEXT("Wave 2A LightRain & HeavyRain SunIntensity strictly below Overcast"),
			LightRainRecipe.SunIntensityLux < FTourLookDev::BuildAtmosphereRecipe(ETourCircuitId::SilverstoneGP, NoonOvercast, true).SunIntensityLux &&
			HeavyRainRecipe.SunIntensityLux < LightRainRecipe.SunIntensityLux);
		TestTrue(TEXT("Wave 2A Showroom rain exposure bias delta clamped <= +0.14 EV"),
			LightRainRecipe.ShowroomExposureBiasDelta <= FTourLookDev::MaxShowroomRainExposureBiasDelta + 1e-4f &&
			HeavyRainRecipe.ShowroomExposureBiasDelta <= FTourLookDev::MaxShowroomRainExposureBiasDelta + 1e-4f);
		TestTrue(TEXT("Visuals 2.2B: HeavyRain cloud recipe elevated (Bottom=1.45, Height=4.0, Density=0.046, Scale=148, TracingMaxDist=32)"),
			FMath::IsNearlyEqual(HeavyRainRecipe.CloudLayerBottomKm, 1.45f, 1e-3f) &&
			FMath::IsNearlyEqual(HeavyRainRecipe.CloudLayerHeightKm, 4.0f, 1e-3f) &&
			FMath::IsNearlyEqual(HeavyRainRecipe.CloudGlobalDensity, 0.046f, 1e-4f) &&
			FMath::IsNearlyEqual(HeavyRainRecipe.CloudGlobalScale, 148.0f, 1e-2f) &&
			FMath::IsNearlyEqual(HeavyRainRecipe.CloudTracingMaxDistanceKm, 32.0f, 1e-2f));
		TestTrue(TEXT("Visuals 2.2B: LightRain cloud recipe elevated (Bottom=1.55, Height=3.8, Density=0.036, TracingMaxDist=32)"),
			FMath::IsNearlyEqual(LightRainRecipe.CloudLayerBottomKm, 1.55f, 1e-3f) &&
			FMath::IsNearlyEqual(LightRainRecipe.CloudLayerHeightKm, 3.8f, 1e-3f) &&
			FMath::IsNearlyEqual(LightRainRecipe.CloudGlobalDensity, 0.036f, 1e-4f) &&
			FMath::IsNearlyEqual(LightRainRecipe.CloudTracingMaxDistanceKm, 32.0f, 1e-2f));
		TestTrue(TEXT("Item 553 3A: Monza Dusk+HeavyRain SkyLightIntensity converged into [2.25, 2.60] & ExposureDelta <= +0.24 EV"),
			MonzaDuskHeavyRain.SkyLightIntensity >= 2.25f && MonzaDuskHeavyRain.SkyLightIntensity <= 2.60f &&
			MonzaDuskHeavyRain.OnTrackExposureBiasDelta <= FTourLookDev::MaxDuskRainOnTrackExposureBiasDelta + 1e-4f);

		// 10. Item 553 Phase 2 Regression Contracts:
		//   (a) Full 15-cell (3 ToD x 5 Weather) x 4 circuits SkyLight & exposure-lift bounds (no Dusk Cloudy/Overcast whiteout).
		const ETourCircuitId AllCircuits[] = {
			ETourCircuitId::SilverstoneGP,
			ETourCircuitId::SpaFrancorchamps,
			ETourCircuitId::SuzukaGP,
			ETourCircuitId::MonzaGP
		};
		const ETourResolvedTimeOfDay AllTods[] = {
			ETourResolvedTimeOfDay::Morning,
			ETourResolvedTimeOfDay::Noon,
			ETourResolvedTimeOfDay::Dusk
		};
		const ETourResolvedWeatherState AllWeathers[] = {
			ETourResolvedWeatherState::Clear,
			ETourResolvedWeatherState::Cloudy,
			ETourResolvedWeatherState::Overcast,
			ETourResolvedWeatherState::LightRain,
			ETourResolvedWeatherState::HeavyRain
		};
		for (const ETourCircuitId CId : AllCircuits)
		{
			for (const ETourResolvedTimeOfDay Tod : AllTods)
			{
				for (const ETourResolvedWeatherState Wx : AllWeathers)
				{
					const FTourAtmosphereRecipe Rec = FTourLookDev::BuildAtmosphereRecipeForState(CId, Tod, Wx, true);
					const float EffectiveAmbient = Rec.SkyLightIntensity * FMath::Pow(2.0f, Rec.OnTrackExposureBiasDelta);
					TestTrue(FString::Printf(TEXT("Item 553 3A / P0-1: Circuit=%d ToD=%d Wx=%d SkyLight %.2f in [1.35, 3.15] & EffectiveAmbient %.2f <= 3.60"),
							int32(CId), int32(Tod), int32(Wx), Rec.SkyLightIntensity, EffectiveAmbient),
						Rec.SkyLightIntensity >= 1.35f && Rec.SkyLightIntensity <= 3.15f && EffectiveAmbient <= 3.60f);
					if (Tod == ETourResolvedTimeOfDay::Dusk)
					{
						TestTrue(FString::Printf(TEXT("Item 553 3A: Dusk Circuit=%d Wx=%d OnTrackExposureBiasDelta %.2f <= +0.24 EV"),
								int32(CId), int32(Wx), Rec.OnTrackExposureBiasDelta),
							Rec.OnTrackExposureBiasDelta <= FTourLookDev::MaxDuskDryOnTrackExposureBiasDelta + 1e-4f);
						TestTrue(FString::Printf(TEXT("Item 553 3A: Dusk Circuit=%d Wx=%d LowerHemisphere <= 0.145 (no chalky ground bounce)"),
								int32(CId), int32(Wx)),
							Rec.LowerHemisphereColor.R <= 0.145f && Rec.LowerHemisphereColor.G <= 0.145f && Rec.LowerHemisphereColor.B <= 0.145f);
						if (Wx == ETourResolvedWeatherState::Cloudy)
						{
							TestTrue(TEXT("Item 553 3A: Dusk+Cloudy SkyLightIntensity <= 1.85"), Rec.SkyLightIntensity <= 1.85f);
						}
						if (Wx == ETourResolvedWeatherState::Overcast)
						{
							TestTrue(TEXT("Item 553 3A: Dusk+Overcast SkyLightIntensity <= 2.15"), Rec.SkyLightIntensity <= 2.15f);
						}
					}
				}
			}
		}

		//   (b) Bug #1 Option 1A: Menu Track Tab (CircuitShowcase) unlocks AutoExposureMinBrightness for rain/dusk
		//       and lifts VolumetricCloud LayerBottomAltitude strictly above TopDown overview cameras on all 4 circuits.
		TestTrue(TEXT("Item 553 1A: CircuitShowcase Clear MinBrightness preserved at -0.50"),
			FMath::IsNearlyEqual(FTourLookDev::ResolveCircuitShowcaseMinBrightness(ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear), -0.50f, 1e-4f));
		TestTrue(TEXT("Item 553 1A: CircuitShowcase Noon LightRain MinBrightness unlocked <= -1.85"),
			FTourLookDev::ResolveCircuitShowcaseMinBrightness(ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::LightRain) <= -1.85f + 1e-4f);
		TestTrue(TEXT("Item 553 1A: CircuitShowcase Noon HeavyRain MinBrightness unlocked <= -2.40"),
			FTourLookDev::ResolveCircuitShowcaseMinBrightness(ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::HeavyRain) <= -2.40f + 1e-4f);
		TestTrue(TEXT("Item 553 1A: CircuitShowcase Dusk HeavyRain MinBrightness unlocked <= -2.65"),
			FTourLookDev::ResolveCircuitShowcaseMinBrightness(ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::HeavyRain) <= -2.65f + 1e-4f);

		FPostProcessSettings ShowcaseRainPP;
		FTourLookDev::ApplyAtmospherePostProcess(ShowcaseRainPP, EPostProcessContext::CircuitShowcase, NoonHeavyRain, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Item 553 1A: ApplyAtmospherePostProcess propagates unlocked MinBrightness <= -2.40 & FilmToe 0.42 to CircuitShowcase HeavyRain"),
			ShowcaseRainPP.AutoExposureMinBrightness <= -2.40f + 1e-4f &&
			FMath::IsNearlyEqual(ShowcaseRainPP.FilmToe, 0.42f, 1e-4f));

		for (const ETourCircuitId CId : AllCircuits)
		{
			const TourTrackRegistry::FShowcaseCameraPreset& OverviewCam = TourTrackRegistry::ById(CId).ShowcaseCameras[1];
			const float CamAltCm = static_cast<float>(OverviewCam.AltitudeCm + FMath::Max(0.0, OverviewCam.TargetCm.Z));
			const float CamAltKm = CamAltCm / 100000.0f;
			const float LiftedBottomKm = FTourLookDev::ResolveShowcaseCloudLayerBottomKm(1.45f, true, CamAltCm);
			TestTrue(FString::Printf(TEXT("Item 553 1A: Circuit=%d TopDown cloud base %.2f km clears camera %.2f km by >= 0.85 km"),
					int32(CId), LiftedBottomKm, CamAltKm),
				LiftedBottomKm >= CamAltKm + FTourLookDev::TopDownCloudClearanceKm - 1e-3f);
		}
		TestTrue(TEXT("Item 553 1A: Orbit (non-TopDown) preserves exact recipe cloud layer bottom (1.45 km)"),
			FMath::IsNearlyEqual(FTourLookDev::ResolveShowcaseCloudLayerBottomKm(1.45f, false, 265000.0f), 1.45f, 1e-4f));

		// Visuals 3.0 Wave 1: TourRadiometry physical EV100/lux solver, continuous solar arc, and UE 5.9 Local Exposure.
		const FTourAtmosphereRecipe NoonClearPhys = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SilverstoneGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear, true);
		const FTourAtmosphereRecipe GoldenHourPhys = FTourLookDev::BuildAtmosphereRecipeForSolarArc(
			ETourCircuitId::SilverstoneGP, 5.0f, -135.0f, ETourResolvedWeatherState::Clear, true);
		const FTourAtmosphereRecipe TwilightPhys = FTourLookDev::BuildAtmosphereRecipeForSolarArc(
			ETourCircuitId::SilverstoneGP, 1.0f, -142.0f, ETourResolvedWeatherState::Clear, true);
		TestTrue(TEXT("Visuals 3.0 W1: Noon Clear physical illuminance in [85000, 110000] lux & EV100 in [14.0, 15.6]"),
			NoonClearPhys.PhysicalSunIlluminanceLux >= 85000.0f && NoonClearPhys.PhysicalSunIlluminanceLux <= 110000.0f &&
			NoonClearPhys.PhysicalTargetEV100 >= 14.0f && NoonClearPhys.PhysicalTargetEV100 <= 15.6f);
		TestTrue(TEXT("Visuals 3.0 W1: Continuous solar arc monotonic Noon > GoldenHour(5 deg) > Twilight(1 deg)"),
			NoonClearPhys.PhysicalSunIlluminanceLux > GoldenHourPhys.PhysicalSunIlluminanceLux &&
			GoldenHourPhys.PhysicalSunIlluminanceLux > TwilightPhys.PhysicalSunIlluminanceLux &&
			FMath::IsNearlyEqual(GoldenHourPhys.SunPitchDeg, -5.0f, 1e-3f) &&
			FMath::IsNearlyEqual(TwilightPhys.SunPitchDeg, -1.0f, 1e-3f));
		FPostProcessSettings Wave1OnTrackPP;
		FTourLookDev::ConfigureCameraPostProcess(Wave1OnTrackPP);
		TestTrue(TEXT("Visuals 3.0 W1: OnTrack Local Exposure enabled with calibrated highlight/shadow contrast"),
			Wave1OnTrackPP.bOverride_LocalExposureHighlightContrastScale &&
			Wave1OnTrackPP.bOverride_LocalExposureShadowContrastScale &&
			Wave1OnTrackPP.LocalExposureHighlightContrastScale < 0.95f &&
			Wave1OnTrackPP.LocalExposureShadowContrastScale < 0.95f);
	}

	return !HasAnyErrors();
}

#endif
