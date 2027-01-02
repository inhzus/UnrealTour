#include "TourWeatherSubsystem.h"
#include "TourCameraOptics.h"
#include "TourVfxQuadMeshComponent.h"
#include "TourVramBudget.h"
#include "../TourMode.h"
#include "../Track/TourTrack.h"
#include "../Track/TourTrackWetness.h"
#include "../Vehicle/TourCarBody.h"

#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyLightComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialParameterCollection.h"
#include "Materials/MaterialParameterCollectionInstance.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "NiagaraComponent.h"
#include "NiagaraSystem.h"
#include "ProceduralMeshComponent.h"
#include "ShaderCompiler.h"
#include "UnrealClient.h"

namespace TourWeather
{
	static TAutoConsoleVariable<int32> CVarTourStormLightning(
		TEXT("tour.Weather.StormLightning"),
		1,
		TEXT("Item 458 M8: Enable subtle distant in-cloud lightning flashes & distant thunder in HeavyRain (0=off, 1=on, default 1)."),
		ECVF_Default);

	bool IsStormLightningCVarEnabled()
	{
		return CVarTourStormLightning.GetValueOnAnyThread() != 0;
	}

	bool ResolveAnisotropicMaterialsGate(
		float GlobalWetness,
		bool bInShowroom,
		bool bCurrentlyEnabled,
		bool bVramTierAllowsAniso)
	{
		if (!bVramTierAllowsAniso || bInShowroom || !FMath::IsFinite(GlobalWetness))
		{
			return false;
		}
		if (bCurrentlyEnabled)
		{
			return GlobalWetness > Constants::AnisoDisableWetnessThresh;
		}
		return GlobalWetness > Constants::AnisoEnableWetnessThresh;
	}

	namespace
	{
		// Named runtime constants for UTourWeatherSubsystem tick, wetness environment coupling,
		// swept tire-pass bounds, and trailing draft spray geometry (zero inline magic numbers):
		inline constexpr float WetSimMinRainRateMmPerHr          = 1.e-3f;  // mm/h, rainfall floor activating 20 Hz PDE
		inline constexpr float WetSimMinGlobalWetness            = 0.01f;   // [0..1], wetness floor keeping PDE active
		inline constexpr float WaterTempOffsetFromAmbientC       = 3.0f;    // degC, rain/puddle cooling below ambient air
		inline constexpr float EnvHumidityMin                    = 0.55f;   // [0..1], clear-sky baseline relative humidity
		inline constexpr float EnvHumidityMax                    = 0.96f;   // [0..1], heavy overcast/rain relative humidity
		inline constexpr float MinEnvWindSpeedMps                = 1.0f;    // m/s, floor for Penman-Dalton wind convection
		inline constexpr float SolarCloudAttenuation             = 0.92f;   // dimensionless, cloud attenuation of solar irradiance
		inline constexpr float MinSolarIrradiance                = 0.05f;   // [0..1], overcast irradiance floor
		inline constexpr double MinRouteLengthCm                 = 100.0;   // cm (1 m), valid Frenet route projection guard
		inline constexpr double CmToMetersScale                  = 0.01;    // m/cm
		inline constexpr float WetTireVoidFraction               = float(TourWetPhysics::Constants::Gt3WetVoidFraction); // [0..1], FIA grooved wet-tire void fraction
		inline constexpr float WetTireTreadDepthMm               = float(TourWetPhysics::Constants::Gt3WetTreadDepthMm); // mm, new FIA grooved wet-tire tread depth
		inline constexpr float MinWheelPassSpeedMps              = 2.0f;    // m/s, skip stationary/crawling wheels
		inline constexpr float MinWheelPassLoadN                 = 2500.0f; // N, fallback corner vertical load floor
		inline constexpr float MinWheelPassTireWidthM            = 0.305f;  // m, GT3 front tire width floor
		inline constexpr float MinWheelPassTreadTempC            = 55.0f;   // degC, warm tread floor for capillary drying
		inline constexpr int32 DefaultFallbackLapCount           = 3;       // laps, fallback session length without driver
		inline constexpr float WarmupPresetWetnessThreshold      = 0.05f;   // [0..1], target wetness triggering initial seeding
		inline constexpr float HeavyRainSeedAmbientTempC         = 15.0f;   // degC, HeavyRain preset seed ambient temp
		inline constexpr float LightRainSeedAmbientTempC         = 17.0f;   // degC, LightRain preset seed ambient temp
		inline constexpr float SeedTrackTempOffsetC              = 2.0f;    // degC, wet asphalt offset above ambient at seed
		inline constexpr float SeedRelativeHumidity              = 0.92f;   // [0..1], initial rain seed relative humidity
		inline constexpr float SeedWindSpeedMps                  = 2.2f;    // m/s, initial rain seed wind speed
		inline constexpr float SeedSolarIrradiance               = 0.12f;   // [0..1], initial rain seed solar irradiance
		inline constexpr float HeavyRainSeedWetness              = 0.96f;   // [0..1], initial HeavyRain saturated surface wetness
		inline constexpr float LightRainSeedWetness              = 0.50f;   // [0..1], Visuals 2.2B: calibrated LightRain wet (~0.68-0.76 steady) distinct from HeavyRain
		inline constexpr float RainToDrySeedWetness              = 0.88f;   // [0..1], initial RainToDry soaked surface for clear dry-line carving
		inline constexpr float HeavyRainSeedDepthMm              = 0.32f;   // mm, Item 485 Q1 Ultra: calibrated for 25-38% corner puddles + ~62% wet SMA asphalt
		inline constexpr float LightRainSeedDepthMm              = 0.06f;   // mm, Visuals 2.2B: thin LightRain film targeting ~0.35-0.55 mm mean depth
		inline constexpr float RainToDrySeedDepthMm              = 0.46f;   // mm, RainToDry initial standing film before drying
		inline constexpr float HeavyRainSeedBasinFillFrac        = 0.50f;   // [0..1], Item 485 Q1 Ultra: organic 25-38% basin puddles without corner saturation
		inline constexpr float LightRainSeedBasinFillFrac        = 0.14f;   // [0..1], Visuals 2.2B: restrained shallow puddles in depressions for LightRain
		inline constexpr float RainToDrySeedBasinFillFrac        = 0.48f;   // [0..1], retains outer puddles while racing line dries
		inline constexpr float HeavyRainSeedOrganicPatchMm       = 1.10f;   // mm, Item 485 Q1 Ultra: balanced organic puddle lenses across straights & corners
		inline constexpr float LightRainSeedOrganicPatchMm       = 0.20f;   // mm, Visuals 2.2B: gentle micro-puddle variation preserving dry-grain contrast
		inline constexpr float RainToDrySeedOrganicPatchMm       = 0.72f;   // mm, natural puddle breakup for RainToDry
		inline constexpr int32 RainPresetWarmupSteps             = 30;      // steps (1.5 s @ 20 Hz), HeavyRain basin relaxation warmup
		inline constexpr int32 LightRainPresetWarmupSteps        = 12;      // steps (0.6 s @ 20 Hz), Visuals 2.2B restrained LightRain warmup
		inline constexpr float HeavyRainWarmupRateMmPerHr        = 14.0f;   // mm/h, WMO HeavyRain warmup rate
		inline constexpr float LightRainWarmupRateMmPerHr        = 4.5f;    // mm/h, WMO LightRain warmup rate
		inline constexpr float MaxTickDeltaS                     = 0.1f;    // s, clamps hitches on deterministic weather clock
		inline constexpr float WindBaseXMps                      = 1.6f;    // m/s, dry baseline crosswind X
		inline constexpr float WindRainGainXMps                  = 2.4f;    // m/s, rain-coupled crosswind X gain
		inline constexpr float WindBaseYMps                      = -0.9f;   // m/s, dry baseline crosswind Y
		inline constexpr float WindRainGainYMps                  = -1.1f;   // m/s, rain-coupled crosswind Y gain
		inline constexpr float WetSprayRainBrightScale           = 0.72f;   // dimensionless, overcast spray albedo darkening
		inline constexpr float PuddleLevelNormDepthMm            = 4.5f;    // mm, peak depth mapping to GlobalPuddleLevel=1.0
		inline constexpr float MinCameraFovDeg                   = 20.0f;   // deg, NotifyCameraFrame lower FOV clamp
		inline constexpr float MaxCameraFovDeg                   = 115.0f;  // deg, NotifyCameraFrame upper FOV clamp
		inline constexpr float MinFallbackFovDeg                 = 24.0f;   // deg, PlayerCameraManager fallback lower FOV clamp
		inline constexpr float MaxFallbackFovDeg                 = 110.0f;  // deg, PlayerCameraManager fallback upper FOV clamp
		inline constexpr float MinValidCamDtS                    = 1.e-4f;  // s, minimum dt for camera velocity finite diff
		inline constexpr double MaxValidCamVelMps                = 120.0;   // m/s (432 km/h), camera-cut velocity rejection cap
		inline constexpr float DraftSprayMinWetness              = 0.15f;   // [0..1], wetness floor producing rival draft spray
		inline constexpr double DraftSprayMinDistCm              = 250.0;   // cm (2.5 m), min longitudinal distance to rival
		inline constexpr double DraftSprayMaxDistCm              = 2400.0;  // cm (24 m), max trailing spray plume reach
		inline constexpr double DraftSprayMinAheadDot            = 0.85;    // cos(~32 deg), forward cone ahead of focus car
		inline constexpr double DraftSprayNearDistCm             = 400.0;   // cm (4 m), peak spray proximity distance
		inline constexpr double DraftSprayFalloffSpanCm          = 2000.0;  // cm (20 m), linear spray falloff span
		inline constexpr float FallbackMeanWaterDepthFromPuddleMm = 2.5f;   // mm, telemetry fallback when PDE inactive
		inline constexpr float RainVolumeActiveThreshold         = 0.005f;  // [0..1], rain intensity enabling 1-DC GPU mesh

		float NextDetRand01(uint32& State)
		{
			uint32 X = State;
			X ^= X << 13;
			X ^= X >> 17;
			X ^= X << 5;
			State = (X == 0u) ? 0xA3C59AC3u : X;
			return static_cast<float>(State & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
		}

		float ResolveRateMultiplier(ETourWeatherRate Rate, int32 SessionLapCount)
		{
			switch (Rate)
			{
			case ETourWeatherRate::Rate1x: return 1.0f;
			case ETourWeatherRate::Rate2x: return 2.0f;
			case ETourWeatherRate::Rate4x: return 4.0f;
			case ETourWeatherRate::Auto:
			default:
			{
				// Scale smoothly so a 3-lap (~300 s) race experiences a full weather arc.
				const float Laps = static_cast<float>(FMath::Clamp(SessionLapCount, 1, 20));
				return FMath::Clamp(5.0f / FMath::Max(Laps, 1.5f), 0.75f, 2.5f);
			}
			}
		}

		void StateBaselineParams(
			ETourResolvedWeatherState State,
			float& OutRainIntensity,
			float& OutRainRateMmPerHr,
			float& OutCloudCoverage,
			float& OutTargetWetness,
			float& OutTargetPuddle)
		{
			switch (State)
			{
			case ETourResolvedWeatherState::Clear:
				OutRainIntensity   = 0.00f;
				OutRainRateMmPerHr = 0.00f;
				OutCloudCoverage   = 0.15f;
				OutTargetWetness   = 0.00f;
				OutTargetPuddle    = 0.00f;
				break;
			case ETourResolvedWeatherState::Cloudy:
				OutRainIntensity   = 0.00f;
				OutRainRateMmPerHr = 0.00f;
				OutCloudCoverage   = 0.55f;
				OutTargetWetness   = 0.00f;
				OutTargetPuddle    = 0.00f;
				break;
			case ETourResolvedWeatherState::Overcast:
				OutRainIntensity   = 0.00f;
				OutRainRateMmPerHr = 0.00f;
				OutCloudCoverage   = 0.88f;
				OutTargetWetness   = 0.00f;
				OutTargetPuddle    = 0.00f;
				break;
			case ETourResolvedWeatherState::LightRain:
				OutRainIntensity   = 0.38f;
				OutRainRateMmPerHr = 4.50f;
				OutCloudCoverage   = 0.94f;
				OutTargetWetness   = 0.65f;
				OutTargetPuddle    = 0.35f;
				break;
			case ETourResolvedWeatherState::HeavyRain:
				OutRainIntensity   = 1.00f;
				OutRainRateMmPerHr = 14.00f;
				OutCloudCoverage   = 0.98f;
				OutTargetWetness   = 0.96f;
				OutTargetPuddle    = 0.85f;
				break;
			default:
				OutRainIntensity   = 0.00f;
				OutRainRateMmPerHr = 0.00f;
				OutCloudCoverage   = 0.15f;
				OutTargetWetness   = 0.00f;
				OutTargetPuddle    = 0.00f;
				break;
			}
		}
	}

	FDynamicPhaseEval EvaluateWeatherTimeline(
		ETourWeather Preset,
		float SimTimeS,
		uint32 WeatherSeed,
		ETourWeatherRate Rate,
		int32 SessionLapCount)
	{
		FDynamicPhaseEval Out;
		const float SafeT = (FMath::IsFinite(SimTimeS) && SimTimeS > 0.0f) ? SimTimeS : 0.0f;

		if (!TourAtmosphere::IsDynamicWeatherPreset(Preset))
		{
			const ETourResolvedWeatherState StaticState = TourAtmosphere::ResolveInitialWeatherState(Preset, WeatherSeed);
			Out.FromState = StaticState;
			Out.ToState = StaticState;
			Out.BlendAlpha = 0.0f;
			Out.CurrentState = StaticState;
			Out.ForecastState = StaticState;
			Out.Trend = ETourWeatherTrend::Steady;
			StateBaselineParams(StaticState, Out.RainIntensity, Out.RainRateMmPerHr,
				Out.CloudCoverage, Out.TargetWetness, Out.TargetPuddleLevel);
			return Out;
		}

		const float RateScale = ResolveRateMultiplier(Rate, SessionLapCount);
		const float ScaledT = SafeT * RateScale;

		struct FKeyPoint
		{
			float TimeS;
			ETourResolvedWeatherState State;
		};

		// Deterministic multi-phase timelines (all <= 260 s scaled so 3-lap races see full transitions).
		TArray<FKeyPoint, TInlineAllocator<8>> Keys;
		if (Preset == ETourWeather::DryToRain)
		{
			Keys.Add({   0.0f, ETourResolvedWeatherState::Cloudy });
			Keys.Add({  50.0f, ETourResolvedWeatherState::Overcast });
			Keys.Add({ 110.0f, ETourResolvedWeatherState::LightRain });
			Keys.Add({ 185.0f, ETourResolvedWeatherState::HeavyRain });
			Keys.Add({ 360.0f, ETourResolvedWeatherState::HeavyRain });
		}
		else if (Preset == ETourWeather::RainToDry)
		{
			Keys.Add({   0.0f, ETourResolvedWeatherState::LightRain });
			Keys.Add({  65.0f, ETourResolvedWeatherState::Overcast });
			Keys.Add({ 140.0f, ETourResolvedWeatherState::Cloudy });
			Keys.Add({ 230.0f, ETourResolvedWeatherState::Clear });
			Keys.Add({ 360.0f, ETourResolvedWeatherState::Clear });
		}
		else // ETourWeather::Dynamic (seeded deterministic cycle)
		{
			const ETourResolvedWeatherState StartState =
				TourAtmosphere::ResolveInitialWeatherState(ETourWeather::Dynamic, WeatherSeed);
			const uint32 SafeSeed = (WeatherSeed == 0u) ? TourAtmosphere::DefaultWeatherSeed : WeatherSeed;
			const bool bHeavyPeak = ((SafeSeed % 2u) == 1u);
			Keys.Add({   0.0f, StartState });
			Keys.Add({  45.0f, ETourResolvedWeatherState::Overcast });
			Keys.Add({ 100.0f, ETourResolvedWeatherState::LightRain });
			Keys.Add({ 160.0f, bHeavyPeak ? ETourResolvedWeatherState::HeavyRain : ETourResolvedWeatherState::LightRain });
			Keys.Add({ 220.0f, ETourResolvedWeatherState::Overcast });
			Keys.Add({ 285.0f, ETourResolvedWeatherState::Cloudy });
			Keys.Add({ 360.0f, ETourResolvedWeatherState::Cloudy });
		}

		// Locate active segment along the keyframe timeline.
		int32 Seg = 0;
		const int32 LastIdx = Keys.Num() - 1;
		for (int32 I = 0; I < LastIdx; ++I)
		{
			if (ScaledT >= Keys[I].TimeS)
			{
				Seg = I;
			}
		}

		const FKeyPoint& K0 = Keys[Seg];
		const FKeyPoint& K1 = Keys[FMath::Min(Seg + 1, LastIdx)];
		const float Span = FMath::Max(1.0f, K1.TimeS - K0.TimeS);
		const float RawAlpha = FMath::Clamp((ScaledT - K0.TimeS) / Span, 0.0f, 1.0f);
		const float SmoothAlpha = RawAlpha * RawAlpha * (3.0f - 2.0f * RawAlpha);

		Out.FromState = K0.State;
		Out.ToState = K1.State;
		Out.BlendAlpha = SmoothAlpha;
		Out.CurrentState = (SmoothAlpha < 0.5f) ? K0.State : K1.State;
		Out.ForecastState = K1.State;

		if (static_cast<uint8>(K1.State) > static_cast<uint8>(K0.State))
		{
			Out.Trend = ETourWeatherTrend::Worsening;
		}
		else if (static_cast<uint8>(K1.State) < static_cast<uint8>(K0.State))
		{
			Out.Trend = ETourWeatherTrend::Clearing;
		}
		else
		{
			Out.Trend = ETourWeatherTrend::Steady;
		}

		float R0, Rate0, C0, W0, P0;
		float R1, Rate1, C1, W1, P1;
		StateBaselineParams(K0.State, R0, Rate0, C0, W0, P0);
		StateBaselineParams(K1.State, R1, Rate1, C1, W1, P1);

		Out.RainIntensity     = FMath::Lerp(R0, R1, SmoothAlpha);
		Out.RainRateMmPerHr   = FMath::Lerp(Rate0, Rate1, SmoothAlpha);
		Out.CloudCoverage     = FMath::Lerp(C0, C1, SmoothAlpha);
		Out.TargetWetness     = FMath::Lerp(W0, W1, SmoothAlpha);
		Out.TargetPuddleLevel = FMath::Lerp(P0, P1, SmoothAlpha);
		return Out;
	}

	bool ShouldRecaptureSkyThrottled(
		float CurrentCloudCoverage,
		float LastCapturedCloudCoverage,
		float ElapsedSinceRecaptureS)
	{
		if (!FMath::IsFinite(CurrentCloudCoverage) || !FMath::IsFinite(LastCapturedCloudCoverage)
			|| !FMath::IsFinite(ElapsedSinceRecaptureS))
		{
			return false;
		}
		return (FMath::Abs(CurrentCloudCoverage - LastCapturedCloudCoverage) >= Constants::SkyRecaptureMinCloudDelta)
			&& (ElapsedSinceRecaptureS >= Constants::SkyRecaptureMinIntervalS);
	}

	float ComputeCameraFovScale(float HorizontalFovDeg)
	{
		if (!FMath::IsFinite(HorizontalFovDeg) || HorizontalFovDeg <= 1.0f)
		{
			return 1.0f;
		}
		return FMath::Clamp(HorizontalFovDeg / 75.0f, 0.25f, 1.0f);
	}

	void ComputeRainLensBlend(
		float RainIntensity,
		float DraftSprayExposure,
		bool bInShowroom,
		bool bInCircuitShowcase,
		bool bRenderStabilityMode,
		bool bIsHoodView,
		bool bIsTvBroadcast,
		bool bTvNearLowRig,
		float& OutBlendWeight,
		float& OutLensWeight,
		float& OutClearRadius)
	{
		OutBlendWeight = 0.0f;
		OutLensWeight = 0.0f;
		OutClearRadius = Constants::HoodClearRadius;

		if (bInShowroom || bInCircuitShowcase || bRenderStabilityMode)
		{
			return;
		}
		const float SafeRain = FMath::IsFinite(RainIntensity) ? FMath::Clamp(RainIntensity, 0.0f, 1.0f) : 0.0f;
		const float SafeDraft = FMath::IsFinite(DraftSprayExposure) ? FMath::Clamp(DraftSprayExposure, 0.0f, 1.0f) : 0.0f;
		if (SafeRain <= 0.01f && SafeDraft <= 0.05f)
		{
			return;
		}

		if (bIsTvBroadcast)
		{
			if (!bTvNearLowRig)
			{
				return;
			}
			OutBlendWeight = 1.0f;
			OutLensWeight = Constants::TvNearLowLensWeight;
			OutClearRadius = Constants::ChaseClearRadius;
			return;
		}

		if (bIsHoodView)
		{
			OutBlendWeight = 1.0f;
			OutLensWeight = Constants::HoodLensWeight;
			OutClearRadius = Constants::HoodClearRadius;
			return;
		}

		// Route B (Gap 7): Close / Far Chase enables subtle glassy outer-bezel droplets in HeavyRain
		// (keeping central 66% driving frame 100% clean) and surges smoothly when plunging into a rival wake.
		const float HeavyRainAmbient = FMath::SmoothStep(0.55f, 0.95f, SafeRain);
		const float DraftDrive = (SafeDraft > 0.08f) ? FMath::Clamp(SafeDraft * 1.65f, 0.42f, 1.0f) : 0.0f;
		const float CombinedChase = FMath::Max(HeavyRainAmbient * 0.42f, DraftDrive);
		if (CombinedChase > 0.05f)
		{
			OutBlendWeight = 1.0f;
			OutLensWeight = Constants::ChaseLensWeight * FMath::Lerp(0.55f, 1.40f, CombinedChase);
			OutClearRadius = Constants::ChaseClearRadius;
		}
	}

	FLinearColor ComputeSunAndSkyTint(
		const TourLookDev::FTourAtmosphereRecipe& Recipe,
		float RainIntensity)
	{
		const float SafeRain = FMath::Clamp(RainIntensity, 0.0f, 1.0f);
		const float SunWeight = FMath::Clamp(Recipe.SunIntensityLux / 11.4f, 0.06f, 1.0f);
		// Contender A: Tie overcast sky tint directly to physical SkyLuminanceFactor & CloudAlbedo
		// so Noon HeavyRain reads neutral cool-slate while Dusk HeavyRain drops cleanly into dark twilight.
		const float SkyLumScale = FMath::Clamp(
			(Recipe.SkyLuminanceFactor.R * 0.25f + Recipe.SkyLuminanceFactor.G * 0.50f + Recipe.SkyLuminanceFactor.B * 0.25f),
			0.22f, 1.05f);
		const FLinearColor SkyIrrad(
			Recipe.SkyLightColor.R * FMath::Lerp(0.46f, 0.34f * SkyLumScale, SafeRain),
			Recipe.SkyLightColor.G * FMath::Lerp(0.50f, 0.36f * SkyLumScale, SafeRain),
			Recipe.SkyLightColor.B * FMath::Lerp(0.56f, 0.40f * SkyLumScale, SafeRain),
			1.0f);
		const FLinearColor SunContrib(
			Recipe.SunColor.R * (0.48f * SunWeight),
			Recipe.SunColor.G * (0.48f * SunWeight),
			Recipe.SunColor.B * (0.48f * SunWeight),
			1.0f);
		const FLinearColor Combined = SkyIrrad + SunContrib;
		return FLinearColor(
			FMath::Clamp(Combined.R, 0.08f, 0.92f),
			FMath::Clamp(Combined.G, 0.10f, 0.92f),
			FMath::Clamp(Combined.B, 0.14f, 0.96f),
			SunWeight);
	}

	FVector3f EvaluateWindGust(
		float WeatherTimeS,
		float RainIntensity,
		uint32 WeatherSeed,
		float& OutGustAlpha)
	{
		const float SafeT = (FMath::IsFinite(WeatherTimeS) && WeatherTimeS > 0.0f) ? WeatherTimeS : 0.0f;
		const float SafeRain = FMath::IsFinite(RainIntensity) ? FMath::Clamp(RainIntensity, 0.0f, 1.0f) : 0.0f;
		const float BaseX = WindBaseXMps + WindRainGainXMps * SafeRain;
		const float BaseY = WindBaseYMps + WindRainGainYMps * SafeRain;

		if (SafeRain <= 0.02f)
		{
			OutGustAlpha = 0.0f;
			return FVector3f(BaseX, BaseY, 0.0f);
		}

		// Multi-harmonic non-repeating deterministic storm gust envelope (periods ~11.3 s, 17.7 s, 29.1 s).
		const float SeedPhase = static_cast<float>(WeatherSeed & 0xFFu) * 0.071f;
		const float W1 = 0.5f + 0.5f * FMath::Sin(SafeT * (UE_TWO_PI / 11.3f) + SeedPhase);
		const float W2 = 0.5f + 0.5f * FMath::Sin(SafeT * (UE_TWO_PI / 17.7f) + SeedPhase * 1.7f + 1.3f);
		const float W3 = 0.5f + 0.5f * FMath::Cos(SafeT * (UE_TWO_PI / 29.1f) - SeedPhase * 0.9f);
		const float RawGust = FMath::Clamp(W1 * 0.45f + W2 * 0.35f + W3 * 0.20f, 0.0f, 1.0f);
		// Sharpened gust surges (calm lulls punctuated by sweeping storm gusts)
		const float GustSurge = FMath::SmoothStep(0.32f, 0.96f, RawGust) * SafeRain;
		OutGustAlpha = GustSurge;

		const float SwirlAngle = FMath::Sin(SafeT * 0.19f + SeedPhase) * 0.42f;
		const float GustMagMps = 5.8f * GustSurge;
		const float GustX = FMath::Cos(SwirlAngle) * GustMagMps;
		const float GustY = FMath::Sin(SwirlAngle) * GustMagMps - 1.2f * GustSurge;
		return FVector3f(BaseX + GustX, BaseY + GustY, 0.0f);
	}

	FStormLightningEval EvaluateStormLightning(
		float WeatherTimeS,
		float RainIntensity,
		bool bEnabled,
		bool bInShowroom,
		uint32 WeatherSeed)
	{
		FStormLightningEval Out;
		if (!bEnabled || bInShowroom || !FMath::IsFinite(WeatherTimeS) || WeatherTimeS < 0.0f
			|| !FMath::IsFinite(RainIntensity) || RainIntensity < Constants::LightningMinRainThreshold)
		{
			return Out;
		}

		// Walk deterministic 25-45 s storm flash intervals so every HeavyRain session experiences
		// tasteful, non-repetitive distant sheet lightning & delayed distant thunder rolls.
		uint32 Rng = (WeatherSeed == 0u ? TourAtmosphere::DefaultWeatherSeed : WeatherSeed) ^ 0x4C696768u;
		float EventStartS = 0.0f;
		uint32 CycleIdx = 0u;
		float ActiveIntervalS = 34.0f;
		float ActiveThunderDelayS = 3.2f;
		float ActiveThunderInt = 0.72f;
		float ActiveThunderPan = 0.0f;

		// Bounded deterministic cycle walk (supports >10 hours of continuous HeavyRain without loop risk).
		for (uint32 Step = 0u; Step < 2048u; ++Step)
		{
			const float RInt = NextDetRand01(Rng);
			const float RDelay = NextDetRand01(Rng);
			const float RStr = NextDetRand01(Rng);
			const float RPan = NextDetRand01(Rng);
			const float IntervalS = FMath::Lerp(Constants::LightningMinIntervalS, Constants::LightningMaxIntervalS, RInt);
			const float NextEventS = EventStartS + IntervalS;
			if (WeatherTimeS < NextEventS)
			{
				Out.NextIntervalS = IntervalS;
				break;
			}
			EventStartS = NextEventS;
			CycleIdx = Step + 1u;
			ActiveIntervalS = IntervalS;
			ActiveThunderDelayS = FMath::Lerp(Constants::ThunderMinDelayS, Constants::ThunderMaxDelayS, RDelay);
			ActiveThunderInt = FMath::Lerp(0.55f, 0.92f, RStr);
			ActiveThunderPan = (RPan * 2.0f - 1.0f) * 0.75f;
		}

		if (CycleIdx > 0u)
		{
			const float ElapsedSinceFlashS = WeatherTimeS - EventStartS;
			// Tasteful, non-blinding in-cloud double-flash envelope lasting ~0.42 s:
			// Pulse 1 (soft cloud illumination peaking at +0.05 s) + Pulse 2 (secondary cloud flicker at +0.19 s).
			if (ElapsedSinceFlashS >= 0.0f && ElapsedSinceFlashS < 0.55f)
			{
				const float D1 = (ElapsedSinceFlashS - 0.055f) / 0.050f;
				const float D2 = (ElapsedSinceFlashS - 0.195f) / 0.075f;
				const float Pulse1 = FMath::Exp(-D1 * D1);
				const float Pulse2 = 0.62f * FMath::Exp(-D2 * D2);
				const float RainScale = FMath::SmoothStep(Constants::LightningMinRainThreshold, 0.95f, RainIntensity);
				Out.FlashAlpha = FMath::Clamp(FMath::Max(Pulse1, Pulse2) * RainScale, 0.0f, 1.0f);
			}
			// Physical speed-of-sound delay (2.2-4.8 s -> ~0.75-1.6 km distant storm) triggers distant thunder roll.
			if (ElapsedSinceFlashS >= ActiveThunderDelayS)
			{
				Out.ThunderEventId = CycleIdx;
				Out.ThunderIntensity = ActiveThunderInt;
				Out.ThunderPan = ActiveThunderPan;
			}
			Out.NextIntervalS = ActiveIntervalS;
		}
		return Out;
	}

	void ComputeVehicleLightingFlags(
		ETourResolvedWeatherState WeatherState,
		float RainIntensity,
		float GlobalWetness,
		bool bInShowroom,
		float& OutRainLightActive,
		float& OutHeadlightBoost,
		ETourResolvedTimeOfDay TimeOfDay)
	{
		if (bInShowroom)
		{
			OutRainLightActive = 0.0f;
			OutHeadlightBoost = 1.0f;
			return;
		}

		const float SafeRain = FMath::Clamp(RainIntensity, 0.0f, 1.0f);
		const float SafeWet = FMath::Clamp(GlobalWetness, 0.0f, 1.0f);
		const bool bFiaRainLight = (SafeWet >= Constants::RainLightWetnessThresh)
			|| (SafeRain >= Constants::RainLightRainThresh)
			|| TourAtmosphere::IsRainWeatherState(WeatherState);
		OutRainLightActive = bFiaRainLight ? 1.0f : 0.0f;

		if (WeatherState == ETourResolvedWeatherState::HeavyRain || SafeRain >= 0.70f)
		{
			OutHeadlightBoost = Constants::HeavyRainHeadlightBoost;
		}
		else if (WeatherState == ETourResolvedWeatherState::LightRain || SafeRain >= 0.15f || SafeWet >= 0.25f)
		{
			OutHeadlightBoost = FMath::Lerp(Constants::LightRainHeadlightBoost, Constants::HeavyRainHeadlightBoost,
				FMath::Clamp((SafeRain - 0.35f) / 0.65f, 0.0f, 1.0f));
		}
		else if (TimeOfDay == ETourResolvedTimeOfDay::Dusk)
		{
			// Visuals 2.2B Wave 1: Dusk dry tracks activate focus low-beam IES & rival glare cards (1.50-1.65).
			if (WeatherState == ETourResolvedWeatherState::Overcast)
			{
				OutHeadlightBoost = Constants::DuskOvercastHeadlightBoost;
			}
			else if (WeatherState == ETourResolvedWeatherState::Cloudy)
			{
				OutHeadlightBoost = Constants::DuskCloudyHeadlightBoost;
			}
			else
			{
				OutHeadlightBoost = Constants::DuskClearHeadlightBoost;
			}
		}
		else if (WeatherState == ETourResolvedWeatherState::Overcast)
		{
			OutHeadlightBoost = Constants::OvercastHeadlightBoost;
		}
		else
		{
			OutHeadlightBoost = 1.0f;
		}
	}

	FRainNiagaraSpawnRates ComputeRainNiagaraSpawnRates(
		float RainIntensity,
		TourSettings::EQualityPreset Quality,
		bool bInShowroom,
		bool bInCircuitShowcase,
		bool bTopDownShowcase,
		bool bRenderStabilityMode)
	{
		FRainNiagaraSpawnRates Out;
		if (bInShowroom || bTopDownShowcase || !FMath::IsFinite(RainIntensity) || RainIntensity <= RainVolumeActiveThreshold)
		{
			// Strictly 0 when Clear / dry / Showroom / TopDown -> +0.00 ms GPU cost.
			return Out;
		}

		const float SafeRain = FMath::Clamp(RainIntensity, 0.0f, 1.0f);
		const float RainScale = FMath::Lerp(0.32f, 1.0f, SafeRain);
		float QualityScale = 1.0f;
		bool bAllowSplashes = !bInCircuitShowcase && !bRenderStabilityMode;
		float WakeScale = 1.0f;
		switch (Quality)
		{
		case TourSettings::EQualityPreset::Low:
			QualityScale = 0.25f;
			bAllowSplashes = false;
			WakeScale = 0.0f;
			break;
		case TourSettings::EQualityPreset::Medium:
			QualityScale = 0.42f;
			bAllowSplashes = false;
			WakeScale = 0.50f;
			break;
		case TourSettings::EQualityPreset::High:
			QualityScale = 0.68f;
			WakeScale = 0.85f;
			break;
		case TourSettings::EQualityPreset::Epic:
		default:
			QualityScale = 1.0f; // Option C Ultra: full 20,000 active GPU particles + wake deflection
			WakeScale = 1.0f;
			break;
		}

		const float TotalScale = RainScale * QualityScale;
		if (bInCircuitShowcase)
		{
			// Item 553 Option 1A: Aerial 200-305 m Circuit Showcase cameras must never spawn
			// 1..6 m near-lens bokeh blobs; keep clean attenuated mid/far atmospheric rainfall.
			Out.NearPerSec   = 0.0f;
			Out.MidPerSec    = Constants::UltraSpawnRateMidPerSec * TotalScale * 0.35f;
			Out.FarPerSec    = Constants::UltraSpawnRateFarPerSec * TotalScale * 0.60f;
			Out.SplashPerSec = 0.0f;
			Out.WakeStrength = 0.0f;
			return Out;
		}
		Out.NearPerSec   = Constants::UltraSpawnRateNearPerSec * TotalScale;
		Out.MidPerSec    = Constants::UltraSpawnRateMidPerSec * TotalScale;
		Out.FarPerSec    = Constants::UltraSpawnRateFarPerSec * TotalScale;
		Out.SplashPerSec = bAllowSplashes ? (Constants::UltraSpawnRateSplashPerSec * TotalScale) : 0.0f;
		Out.WakeStrength = WakeScale;
		return Out;
	}

	FTireWakeShaderParams BuildTireWakeShaderParams(
		TArrayView<const FTireWakeCarSample> Cars,
		const FVector2D& CamPosCm,
		float GlobalWetness,
		bool bInShowroom)
	{
		FTireWakeShaderParams Out;
		if (bInShowroom || !FMath::IsFinite(GlobalWetness) || GlobalWetness <= 0.02f || Cars.IsEmpty())
		{
			return Out;
		}

		struct FCandidate
		{
			int32 Index = 0;
			double SortKey = 0.0;
			float WakeStrength = 0.0f;
		};
		TArray<FCandidate, TInlineAllocator<Constants::MaxCachedVehicles>> Candidates;
		const float WetGain = FMath::Clamp(GlobalWetness * 1.15f, 0.0f, 1.0f);
		const float SpeedSpan = FMath::Max(1.0f, Constants::TireWakeFullSpeedMps - Constants::TireWakeMinSpeedMps);
		const double MaxDistSq = double(Constants::TireWakeMaxDistCm) * double(Constants::TireWakeMaxDistCm);

		for (int32 I = 0; I < Cars.Num(); ++I)
		{
			const FTireWakeCarSample& C = Cars[I];
			if (!FMath::IsFinite(C.SpeedMps) || C.SpeedMps < Constants::TireWakeMinSpeedMps)
			{
				continue;
			}
			const double DistSq = FVector2D::DistSquared(C.PosCm, CamPosCm);
			if (!C.bIsFocus && DistSq > MaxDistSq)
			{
				continue;
			}
			const float SpeedAlpha = FMath::Clamp((C.SpeedMps - Constants::TireWakeMinSpeedMps) / SpeedSpan, 0.0f, 1.0f);
			const float Strength = SpeedAlpha * WetGain;
			if (Strength <= 0.01f)
			{
				continue;
			}
			// Always prioritize focus car in slot 0, then closest moving rivals by camera distance.
			Candidates.Add({ I, C.bIsFocus ? -1.0 : DistSq, Strength });
		}

		Candidates.Sort([](const FCandidate& A, const FCandidate& B) { return A.SortKey < B.SortKey; });
		const int32 Count = FMath::Min(Candidates.Num(), Constants::MaxTireWakeCars);
		Out.ActiveCount = Count;
		for (int32 Slot = 0; Slot < Count; ++Slot)
		{
			const FTireWakeCarSample& C = Cars[Candidates[Slot].Index];
			const FVector2D Fwd = C.Fwd2D.GetSafeNormal(1e-4);
			const FVector2D SafeFwd = Fwd.IsNearlyZero() ? FVector2D(1.0, 0.0) : Fwd;
			Out.Pos[Slot] = FLinearColor(
				float(C.PosCm.X),
				float(C.PosCm.Y),
				FMath::Clamp(C.SpeedMps, 0.0f, 120.0f),
				Candidates[Slot].WakeStrength);
			Out.Dir[Slot] = FLinearColor(
				float(SafeFwd.X),
				float(SafeFwd.Y),
				FMath::Clamp(C.HalfTrackM, 0.55f, 1.15f),
				FMath::Clamp(C.AxleOffsetM, 0.90f, 2.00f));
			if (Slot < FTireWakeShaderParams::MaxPolylineCars && C.bHasTrail)
			{
				Out.TrailA[Slot] = FLinearColor(
					float(C.TrailKnot1Cm.X), float(C.TrailKnot1Cm.Y),
					float(C.TrailKnot2Cm.X), float(C.TrailKnot2Cm.Y));
				Out.TrailB[Slot] = FLinearColor(
					float(C.TrailKnot3Cm.X), float(C.TrailKnot3Cm.Y),
					FMath::Clamp(C.HalfTrackM, 0.55f, 1.15f), 1.0f);
			}
		}
		return Out;
	}
}

// ============================================================================
// ATourRainVolumeActor (1-DC GPU Toroidal Vertex-Wrapped Rain Volume)
// ============================================================================

ATourRainVolumeActor::ATourRainVolumeActor()
{
	PrimaryActorTick.bCanEverTick = false;
	SetCanBeDamaged(false);
	bRelevantForLevelBounds = false;

	RainMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("ToroidalRainVolume"));
	SetRootComponent(RainMesh);
	RainMesh->SetMobility(EComponentMobility::Movable);
	RainMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	RainMesh->SetGenerateOverlapEvents(false);
	RainMesh->SetCanEverAffectNavigation(false);
	RainMesh->SetCastShadow(false);
	RainMesh->bCastContactShadow = false;
	RainMesh->bAffectDistanceFieldLighting = false;
	RainMesh->bAffectDynamicIndirectLighting = false;
	RainMesh->bAffectIndirectLightingWhileHidden = false;
	RainMesh->SetReceivesDecals(false);
	RainMesh->bRenderInMainPass = true;
	RainMesh->bRenderInDepthPass = false;
	RainMesh->bVisibleInRayTracing = false;
	RainMesh->bVisibleInRealTimeSkyCaptures = false;
	RainMesh->TranslucencySortPriority = 3;
	RainMesh->BoundsScale = 1000.0f;
	RainMesh->SetVisibility(false, false);

	// Item 484 Q3 Ultra: Native UE 5.9 GPU Niagara particle rain (20,000 Ultra particles,
	// 3D Curl wind turbulence, aero wake deflection, SceneDepth collision + micro-splashes).
	// Strictly bVisibleInRayTracing = false (0.000 ms HWRT BLAS) and deactivated when dry/Showroom (+0.00 ms).
	RainNiagaraComp = CreateDefaultSubobject<UNiagaraComponent>(TEXT("NiagaraGpuRain"));
	RainNiagaraComp->SetupAttachment(RainMesh);
	RainNiagaraComp->SetMobility(EComponentMobility::Movable);
	RainNiagaraComp->bAutoActivate = false;
	RainNiagaraComp->SetCastShadow(false);
	RainNiagaraComp->bCastContactShadow = false;
	RainNiagaraComp->bAffectDistanceFieldLighting = false;
	RainNiagaraComp->bAffectDynamicIndirectLighting = false;
	RainNiagaraComp->bAffectIndirectLightingWhileHidden = false;
	RainNiagaraComp->SetReceivesDecals(false);
	RainNiagaraComp->bRenderInMainPass = true;
	RainNiagaraComp->bRenderInDepthPass = false;
	RainNiagaraComp->bVisibleInRayTracing = false;
	RainNiagaraComp->bVisibleInRealTimeSkyCaptures = false;
	RainNiagaraComp->TranslucencySortPriority = 3;
	RainNiagaraComp->BoundsScale = 1000.0f;
	RainNiagaraComp->SetVisibility(false, false);
	RainNiagaraComp->SetComponentTickEnabled(false);

	// P1.2-B2: Single-draw-call batched rival headlight halos (glare cards + wet ground pools for all rivals).
	// Uses zero-RT UTourVfxQuadMeshComponent with bUnlitCompactVertexUpdate=false so world-space CarFwdWS
	// encoded in VertexNormalWS updates accurately on moving/turning cars for M_HeadlightHalo's Fresnel cone.
	RivalHaloBatchMesh = CreateDefaultSubobject<UTourVfxQuadMeshComponent>(TEXT("BatchedRivalHeadlightHalos"));
	RivalHaloBatchMesh->SetupAttachment(RainMesh);
	RivalHaloBatchMesh->SetMobility(EComponentMobility::Movable);
	RivalHaloBatchMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	RivalHaloBatchMesh->SetGenerateOverlapEvents(false);
	RivalHaloBatchMesh->SetCanEverAffectNavigation(false);
	RivalHaloBatchMesh->SetCastShadow(false);
	RivalHaloBatchMesh->bCastContactShadow = false;
	RivalHaloBatchMesh->bAffectDistanceFieldLighting = false;
	RivalHaloBatchMesh->bAffectDynamicIndirectLighting = false;
	RivalHaloBatchMesh->bAffectIndirectLightingWhileHidden = false;
	RivalHaloBatchMesh->SetReceivesDecals(false);
	RivalHaloBatchMesh->bRenderInMainPass = true;
	RivalHaloBatchMesh->bRenderInDepthPass = false;
	RivalHaloBatchMesh->bVisibleInRayTracing = false;
	RivalHaloBatchMesh->bVisibleInRealTimeSkyCaptures = false;
	RivalHaloBatchMesh->TranslucencySortPriority = 1;
	RivalHaloBatchMesh->BoundsScale = 1000.0f;
	RivalHaloBatchMesh->SetUnlitCompactVertexUpdate(false);
	RivalHaloBatchMesh->SetVisibility(false, false);
}

void ATourRainVolumeActor::InitializeRainMesh()
{
	using namespace TourWeather::Constants;
	if (bInitialized || !RainMesh)
	{
		return;
	}

	const int32 NumQuads = TotalRainStreaks;
	const int32 NumVerts = NumQuads * 4;
	const int32 NumIndices = NumQuads * 6;

	TArray<FVector> Vertices;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;
	const TArray<FProcMeshTangent> EmptyTangents;

	Vertices.SetNumUninitialized(NumVerts);
	Indices.SetNumUninitialized(NumIndices);
	Normals.SetNumUninitialized(NumVerts);
	UV0.SetNumUninitialized(NumVerts);
	UV1.SetNumUninitialized(NumVerts);
	Colors.SetNumUninitialized(NumVerts);

	uint32 Rng = 0x517CC1B7u;
	for (int32 Q = 0; Q < NumQuads; ++Q)
	{
		const bool bNearLayer = (Q < NearBoxRainStreaks);
		const bool bMidLayer  = (!bNearLayer && Q < (NearBoxRainStreaks + MidBoxRainStreaks));
		const float BoxSize   = bNearLayer ? NearBoxSizeCm : (bMidLayer ? MidBoxSizeCm : FarBoxSizeCm);
		const float LayerNorm = bNearLayer ? 0.0f : (bMidLayer ? 0.5f : 1.0f);

		// Place all 4 vertices of each streak at the EXACT same quad center so GPU toroidal frac()
		// wrap moves the whole quad identically with ZERO boundary-split stretching!
		const float Rx = TourWeather::NextDetRand01(Rng) - 0.5f;
		const float Ry = TourWeather::NextDetRand01(Rng) - 0.5f;
		const float Rz = TourWeather::NextDetRand01(Rng) - 0.5f;
		const float RLen = TourWeather::NextDetRand01(Rng);
		const float ROp  = TourWeather::NextDetRand01(Rng);
		const float RSpd = TourWeather::NextDetRand01(Rng);

		const FVector Center(Rx * BoxSize, Ry * BoxSize, Rz * BoxSize);
		// Fine physically scaled raindrop needles (3-5 mm near, 6-14 mm mid/far) — never thick white bars!
		const float HalfWidthCm = bNearLayer
			? FMath::Lerp(0.16f, 0.28f, ROp)
			: (bMidLayer ? FMath::Lerp(0.28f, 0.48f, ROp) : FMath::Lerp(0.45f, 0.72f, ROp));
		const float HalfLengthCm = bNearLayer
			? FMath::Lerp(14.0f, 28.0f, RLen)
			: (bMidLayer ? FMath::Lerp(24.0f, 44.0f, RLen) : FMath::Lerp(36.0f, 62.0f, RLen));
		const float PerStreakAlpha = bNearLayer
			? FMath::Lerp(0.55f, 1.00f, ROp)
			: (bMidLayer ? FMath::Lerp(0.38f, 0.74f, ROp) : FMath::Lerp(0.22f, 0.48f, ROp));

		// Encode per-corner expansion signs in UV0 and physical streak dimensions in UV1/Normal:
		//   UV0 = (0..1, 0..1) -> corner sign = (UV0.x*2 - 1, UV0.y*2 - 1)
		//   UV1 = (HalfWidthCm, HalfLengthCm)
		//   Color = (LayerNorm, FallSpeedScale, RandPhase, PerStreakAlpha)
		const FVector2D SizeMeta(HalfWidthCm, HalfLengthCm);
		const FLinearColor MetaCol(LayerNorm, 0.85f + 0.30f * RSpd, RLen, PerStreakAlpha);

		const int32 V = Q * 4;
		Vertices[V + 0] = Center;
		Vertices[V + 1] = Center;
		Vertices[V + 2] = Center;
		Vertices[V + 3] = Center;

		Normals[V + 0] = FVector(-1.0, -1.0, LayerNorm);
		Normals[V + 1] = FVector( 1.0, -1.0, LayerNorm);
		Normals[V + 2] = FVector( 1.0,  1.0, LayerNorm);
		Normals[V + 3] = FVector(-1.0,  1.0, LayerNorm);

		UV0[V + 0] = FVector2D(0.0, 0.0);
		UV0[V + 1] = FVector2D(1.0, 0.0);
		UV0[V + 2] = FVector2D(1.0, 1.0);
		UV0[V + 3] = FVector2D(0.0, 1.0);

		UV1[V + 0] = SizeMeta;
		UV1[V + 1] = SizeMeta;
		UV1[V + 2] = SizeMeta;
		UV1[V + 3] = SizeMeta;

		Colors[V + 0] = MetaCol;
		Colors[V + 1] = MetaCol;
		Colors[V + 2] = MetaCol;
		Colors[V + 3] = MetaCol;

		const int32 I = Q * 6;
		Indices[I + 0] = V + 0;
		Indices[I + 1] = V + 1;
		Indices[I + 2] = V + 2;
		Indices[I + 3] = V + 0;
		Indices[I + 4] = V + 2;
		Indices[I + 5] = V + 3;
	}

	RainMesh->ClearAllMeshSections();
	RainMesh->CreateMeshSection_LinearColor(
		0,
		Vertices,
		Indices,
		Normals,
		UV0,
		UV1,
		TArray<FVector2D>(),
		TArray<FVector2D>(),
		Colors,
		EmptyTangents,
		false);

	UMaterialInterface* BaseMat = LoadObject<UMaterialInterface>(nullptr, RainStreaksMatPath);
	if (!BaseMat)
	{
		BaseMat = LoadObject<UMaterialInterface>(nullptr, RainVolumeFallback);
	}
	if (BaseMat)
	{
		RainMID = UMaterialInstanceDynamic::Create(BaseMat, this);
		if (RainMID)
		{
			RainMID->SetScalarParameterValue(TEXT("NearBoxSizeCm"), NearBoxSizeCm);
			RainMID->SetScalarParameterValue(TEXT("MidBoxSizeCm"), MidBoxSizeCm);
			RainMID->SetScalarParameterValue(TEXT("FarBoxSizeCm"), FarBoxSizeCm);
			RainMID->SetScalarParameterValue(TEXT("ToroidalBoxSizeCm"), NearBoxSizeCm);
			RainMID->SetScalarParameterValue(TEXT("FallSpeedCmPerSec"), RainFallSpeedCmS);
			RainMesh->SetMaterial(0, RainMID);
		}
	}

	StreakQuadCount = NumQuads;
	InitializeNiagaraRain();
	bInitialized = true;
	bMeshVisible = false;
	RainMesh->SetVisibility(false, false);
}

void ATourRainVolumeActor::InitializeNiagaraRain()
{
	using namespace TourWeather::Constants;
	if (bNiagaraInitialized || !RainNiagaraComp)
	{
		return;
	}
	bNiagaraInitialized = true;
	RainNiagaraSystem = LoadObject<UNiagaraSystem>(nullptr, RainNiagaraSystemPath);
	if (RainNiagaraSystem)
	{
		RainNiagaraComp->SetAsset(RainNiagaraSystem);
		RainNiagaraComp->bVisibleInRayTracing = false;
		RainNiagaraComp->SetCastShadow(false);
		RainNiagaraComp->SetVisibility(false, false);
		RainNiagaraComp->SetComponentTickEnabled(false);
	}
}

void ATourRainVolumeActor::UpdateNiagaraRain(const TourWeather::FRainNiagaraFrameParams& Params, bool bWantRain)
{
	if (!bInitialized)
	{
		InitializeRainMesh();
	}
	if (!bNiagaraInitialized)
	{
		InitializeNiagaraRain();
	}

	const bool bCanUseNiagara = (RainNiagaraComp != nullptr && RainNiagaraSystem != nullptr);
	const bool bActivate = bWantRain && bCanUseNiagara
		&& (Params.SpawnRates.MidPerSec > 1.0f || Params.SpawnRates.NearPerSec > 1.0f);

	if (!bActivate)
	{
		if (bNiagaraActive && RainNiagaraComp)
		{
			RainNiagaraComp->DeactivateImmediate();
			RainNiagaraComp->SetVisibility(false, false);
			RainNiagaraComp->SetComponentTickEnabled(false);
			bNiagaraActive = false;
		}
		bHasCachedNiagaraStaticParams = false;
		return;
	}

	// Keep Niagara component anchored at camera so FixedBounds never frustum-cull.
	RainNiagaraComp->SetWorldLocation(Params.CamPosCm);
	if (!bNiagaraActive)
	{
		RainNiagaraComp->SetComponentTickEnabled(true);
		RainNiagaraComp->SetVisibility(true, false);
		RainNiagaraComp->Activate(true);
		bNiagaraActive = true;
		bHasCachedNiagaraStaticParams = false;
	}

	// Retire legacy rigid straight-line PMC rain whenever Niagara GPU particle rain is active.
	if (bMeshVisible && RainMesh)
	{
		bMeshVisible = false;
		RainMesh->SetVisibility(false, false);
	}

	const FRotationMatrix CamMat(Params.CamRot);
	const FVector CamFwd   = CamMat.GetScaledAxis(EAxis::X).GetSafeNormal(1e-4, FVector::ForwardVector);
	const FVector CamRight = CamMat.GetScaledAxis(EAxis::Y).GetSafeNormal(1e-4, FVector::RightVector);
	const FVector CamUp    = CamMat.GetScaledAxis(EAxis::Z).GetSafeNormal(1e-4, FVector::UpVector);

	// Dynamic per-frame camera/wind/car kinematics:
	RainNiagaraComp->SetVariableVec3(TEXT("User.CameraPos"), Params.CamPosCm);
	RainNiagaraComp->SetVariableVec3(TEXT("User.CameraFwd"), CamFwd);
	RainNiagaraComp->SetVariableVec3(TEXT("User.CameraRight"), CamRight);
	RainNiagaraComp->SetVariableVec3(TEXT("User.CameraUp"), CamUp);
	RainNiagaraComp->SetVariableVec3(TEXT("User.CameraVel"), FVector(Params.CamVelCmS));
	RainNiagaraComp->SetVariableVec3(TEXT("User.WindVelocity"), FVector(Params.WindVelCmS));
	RainNiagaraComp->SetVariableFloat(TEXT("User.GroundZ"), Params.GroundZCm);
	RainNiagaraComp->SetVariableVec3(TEXT("User.HeadlightPos"), Params.HeadlightPosCm);
	RainNiagaraComp->SetVariableVec3(TEXT("User.HeadlightDir"), Params.HeadlightDir);
	RainNiagaraComp->SetVariableVec3(TEXT("User.FocusCarPos"), Params.FocusCarPosCm);
	RainNiagaraComp->SetVariableVec3(TEXT("User.FocusCarVel"), FVector(Params.FocusCarVelCmS));
	RainNiagaraComp->SetVariableVec3(TEXT("User.FocusCarFwd"), Params.FocusCarFwd);
	RainNiagaraComp->SetVariableVec3(TEXT("User.FocusCarRight"), Params.FocusCarRight);
	RainNiagaraComp->SetVariableVec3(TEXT("User.Rival0Pos"), Params.Rival0PosCm);
	RainNiagaraComp->SetVariableVec3(TEXT("User.Rival0Vel"), FVector(Params.Rival0VelCmS));
	RainNiagaraComp->SetVariableVec3(TEXT("User.Rival0Fwd"), Params.Rival0Fwd);
	RainNiagaraComp->SetVariableVec3(TEXT("User.Rival1Pos"), Params.Rival1PosCm);
	RainNiagaraComp->SetVariableVec3(TEXT("User.Rival1Vel"), FVector(Params.Rival1VelCmS));
	RainNiagaraComp->SetVariableVec3(TEXT("User.Rival1Fwd"), Params.Rival1Fwd);

	// P1.2-B2: Dirty-check slow-varying / steady-state Niagara user parameters (skips ~11 parameter-store writes/frame).
	using namespace TourWeather::Constants;
	const bool bFirstPush = !bHasCachedNiagaraStaticParams;
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraFovScale, Params.CameraFovScale, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.CameraFovScale"), Params.CameraFovScale);
		CachedNiagaraFovScale = Params.CameraFovScale;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraRainIntensity, Params.RainIntensity, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.RainIntensity"), Params.RainIntensity);
		CachedNiagaraRainIntensity = Params.RainIntensity;
	}
	if (bFirstPush || !CachedNiagaraSunSkyTint.Equals(Params.SunAndSkyTint, NiagaraColorDirtyEps))
	{
		RainNiagaraComp->SetVariableLinearColor(TEXT("User.SunAndSkyTint"), Params.SunAndSkyTint);
		CachedNiagaraSunSkyTint = Params.SunAndSkyTint;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraHeadlightBoost, Params.HeadlightBoost, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.HeadlightBoost"), Params.HeadlightBoost);
		CachedNiagaraHeadlightBoost = Params.HeadlightBoost;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraWakeStrength, Params.SpawnRates.WakeStrength, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.WakeStrength"), Params.SpawnRates.WakeStrength);
		CachedNiagaraWakeStrength = Params.SpawnRates.WakeStrength;
	}
	if (bFirstPush || !CachedNiagaraShelterMin.Equals(Params.ShelterMinCm, NiagaraShelterDirtyEpsCm))
	{
		RainNiagaraComp->SetVariableVec3(TEXT("User.ShelterMin"), Params.ShelterMinCm);
		CachedNiagaraShelterMin = Params.ShelterMinCm;
	}
	if (bFirstPush || !CachedNiagaraShelterMax.Equals(Params.ShelterMaxCm, NiagaraShelterDirtyEpsCm))
	{
		RainNiagaraComp->SetVariableVec3(TEXT("User.ShelterMax"), Params.ShelterMaxCm);
		CachedNiagaraShelterMax = Params.ShelterMaxCm;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraSpawnRates.NearPerSec, Params.SpawnRates.NearPerSec, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateNear"), Params.SpawnRates.NearPerSec);
		CachedNiagaraSpawnRates.NearPerSec = Params.SpawnRates.NearPerSec;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraSpawnRates.MidPerSec, Params.SpawnRates.MidPerSec, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateMid"), Params.SpawnRates.MidPerSec);
		CachedNiagaraSpawnRates.MidPerSec = Params.SpawnRates.MidPerSec;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraSpawnRates.FarPerSec, Params.SpawnRates.FarPerSec, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateFar"), Params.SpawnRates.FarPerSec);
		CachedNiagaraSpawnRates.FarPerSec = Params.SpawnRates.FarPerSec;
	}
	if (bFirstPush || !FMath::IsNearlyEqual(CachedNiagaraSpawnRates.SplashPerSec, Params.SpawnRates.SplashPerSec, NiagaraScalarDirtyEps))
	{
		RainNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateSplash"), Params.SpawnRates.SplashPerSec);
		CachedNiagaraSpawnRates.SplashPerSec = Params.SpawnRates.SplashPerSec;
	}
	bHasCachedNiagaraStaticParams = true;
}

void ATourRainVolumeActor::UpdateBatchedRivalHalos(TArrayView<const FRivalHaloInstance> Rivals, float HaloIntensity,
	bool bIncludeWetGroundPools)
{
	using namespace TourWeather::Constants;
	if (!RivalHaloBatchMesh)
	{
		return;
	}

	const int32 ActiveCars = FMath::Min(Rivals.Num(), MaxBatchedRivalHalos);
	if (ActiveCars <= 0 || HaloIntensity <= 1.e-4f)
	{
		BatchedRivalHaloCount = 0;
		BatchedRivalHaloQuadCount = 0;
		if (bRivalHaloBatchVisible)
		{
			RivalHaloBatchMesh->SetVisibility(false, false);
			bRivalHaloBatchVisible = false;
		}
		return;
	}

	constexpr int32 MaxQuads = MaxBatchedRivalHalos * QuadsPerRivalHalo;
	constexpr int32 MaxVerts = MaxQuads * 4;
	constexpr int32 MaxIndices = MaxQuads * 6;
	if (RivalHaloVerts.Num() != MaxVerts)
	{
		RivalHaloVerts.Init(FVector::ZeroVector, MaxVerts);
		RivalHaloNormals.Init(FVector::UpVector, MaxVerts);
		RivalHaloUV0.Init(FVector2D::ZeroVector, MaxVerts);
		RivalHaloUV1.Init(FVector2D::ZeroVector, MaxVerts);
		RivalHaloColors.Init(FLinearColor(0.f, 0.f, 0.f, 0.f), MaxVerts);
		RivalHaloIndices.SetNumUninitialized(MaxIndices);
		for (int32 Q = 0; Q < MaxQuads; ++Q)
		{
			const int32 V = Q * 4;
			const int32 I = Q * 6;
			RivalHaloIndices[I + 0] = V + 0;
			RivalHaloIndices[I + 1] = V + 1;
			RivalHaloIndices[I + 2] = V + 2;
			RivalHaloIndices[I + 3] = V + 0;
			RivalHaloIndices[I + 4] = V + 2;
			RivalHaloIndices[I + 5] = V + 3;
		}
	}

	const FLinearColor GlareTint(0.92f, 0.965f, 1.0f, 1.0f); // A = 1.0 -> directional lens glare card
	const FLinearColor PoolTint(0.86f, 0.93f, 1.0f, 0.0f);   // A = 0.0 -> wet asphalt ground light pool

	int32 QuadCursor = 0;
	for (int32 R = 0; R < ActiveCars; ++R)
	{
		const FTransform& Xf = Rivals[R].WorldTransform;
		const FVector MountCm = Rivals[R].HeadlightLocalOffsetCm;
		const FVector CarFwdWS = Xf.GetUnitAxis(EAxis::X).GetSafeNormal(1e-4, FVector::ForwardVector);

		for (const double SideSign : { -1.0, 1.0 })
		{
			// 1. Directional lens glare card (4 identical center verts expanded camera-facing in shader WPO).
			{
				const FVector LensCenterWS = Xf.TransformPosition(FVector(MountCm.X + 4.0, SideSign * MountCm.Y, MountCm.Z));
				const int32 V = QuadCursor * 4;
				RivalHaloVerts[V + 0] = LensCenterWS;
				RivalHaloVerts[V + 1] = LensCenterWS;
				RivalHaloVerts[V + 2] = LensCenterWS;
				RivalHaloVerts[V + 3] = LensCenterWS;
				RivalHaloNormals[V + 0] = CarFwdWS;
				RivalHaloNormals[V + 1] = CarFwdWS;
				RivalHaloNormals[V + 2] = CarFwdWS;
				RivalHaloNormals[V + 3] = CarFwdWS;
				RivalHaloUV0[V + 0] = FVector2D(0.0, 0.0);
				RivalHaloUV0[V + 1] = FVector2D(1.0, 0.0);
				RivalHaloUV0[V + 2] = FVector2D(1.0, 1.0);
				RivalHaloUV0[V + 3] = FVector2D(0.0, 1.0);
				RivalHaloColors[V + 0] = GlareTint;
				RivalHaloColors[V + 1] = GlareTint;
				RivalHaloColors[V + 2] = GlareTint;
				RivalHaloColors[V + 3] = GlareTint;
				++QuadCursor;
			}
			// 2. Contender A P1-4: Elongated grazing Fresnel wet-road headlight reflection ribbon (~17.5 m)
			//    strictly gated to wet asphalt (replaces stubby 4.2 m white bumper wedge).
			if (bIncludeWetGroundPools)
			{
				const double PoolZ = -47.5;
				const double StartX = MountCm.X + 36.0;
				const double EndX = MountCm.X + 1780.0;
				const double CenterY = SideSign * (MountCm.Y * 0.88);
				const double HalfNearY = 38.0;
				const double HalfFarY = 148.0;
				const int32 V = QuadCursor * 4;
				RivalHaloVerts[V + 0] = Xf.TransformPosition(FVector(StartX, CenterY - HalfNearY, PoolZ));
				RivalHaloVerts[V + 1] = Xf.TransformPosition(FVector(StartX, CenterY + HalfNearY, PoolZ));
				RivalHaloVerts[V + 2] = Xf.TransformPosition(FVector(EndX,   CenterY + HalfFarY,  PoolZ));
				RivalHaloVerts[V + 3] = Xf.TransformPosition(FVector(EndX,   CenterY - HalfFarY,  PoolZ));
				RivalHaloNormals[V + 0] = CarFwdWS;
				RivalHaloNormals[V + 1] = CarFwdWS;
				RivalHaloNormals[V + 2] = CarFwdWS;
				RivalHaloNormals[V + 3] = CarFwdWS;
				RivalHaloUV0[V + 0] = FVector2D(0.0, 0.0);
				RivalHaloUV0[V + 1] = FVector2D(0.0, 1.0);
				RivalHaloUV0[V + 2] = FVector2D(1.0, 1.0);
				RivalHaloUV0[V + 3] = FVector2D(1.0, 0.0);
				RivalHaloColors[V + 0] = PoolTint;
				RivalHaloColors[V + 1] = PoolTint;
				RivalHaloColors[V + 2] = PoolTint;
				RivalHaloColors[V + 3] = PoolTint;
				++QuadCursor;
			}
		}
	}

	const int32 ActiveQuads = QuadCursor;
	BatchedRivalHaloQuadCount = ActiveQuads;
	for (int32 Q = ActiveQuads; Q < MaxQuads; ++Q)
	{
		const int32 V = Q * 4;
		RivalHaloVerts[V + 0] = FVector::ZeroVector;
		RivalHaloVerts[V + 1] = FVector::ZeroVector;
		RivalHaloVerts[V + 2] = FVector::ZeroVector;
		RivalHaloVerts[V + 3] = FVector::ZeroVector;
	}

	if (!bRivalHaloSectionCreated)
	{
		RivalHaloBatchMesh->CreateMeshSection_LinearColor(
			0, RivalHaloVerts, RivalHaloIndices, RivalHaloNormals, RivalHaloUV0, RivalHaloUV1, RivalHaloColors, false);
		if (UMaterialInterface* HaloMat = LoadObject<UMaterialInterface>(nullptr, HeadlightHaloMatPath))
		{
			RivalHaloBatchMID = UMaterialInstanceDynamic::Create(HaloMat, this);
			if (RivalHaloBatchMID)
			{
				RivalHaloBatchMesh->SetMaterial(0, RivalHaloBatchMID);
			}
		}
		bRivalHaloSectionCreated = true;
	}
	else
	{
		RivalHaloBatchMesh->UpdateMeshSection_LinearColor(
			0, RivalHaloVerts, RivalHaloNormals, RivalHaloUV0, RivalHaloUV1, RivalHaloColors, false, ActiveQuads);
	}

	if (RivalHaloBatchMID && !FMath::IsNearlyEqual(AppliedRivalHaloIntensity, HaloIntensity, HaloIntensityDirtyEps))
	{
		RivalHaloBatchMID->SetScalarParameterValue(TEXT("HaloIntensity"), HaloIntensity);
		AppliedRivalHaloIntensity = HaloIntensity;
		++RivalHaloMidParamWriteCount;
	}

	BatchedRivalHaloCount = ActiveCars;
	if (!bRivalHaloBatchVisible)
	{
		RivalHaloBatchMesh->SetVisibility(true, false);
		bRivalHaloBatchVisible = true;
	}
}

void ATourRainVolumeActor::SetRainVisible(bool bVisible)
{
	if (!bInitialized)
	{
		InitializeRainMesh();
	}
	if (!bVisible && bNiagaraActive && RainNiagaraComp)
	{
		RainNiagaraComp->DeactivateImmediate();
		RainNiagaraComp->SetVisibility(false, false);
		RainNiagaraComp->SetComponentTickEnabled(false);
		bNiagaraActive = false;
	}
	if (bMeshVisible == bVisible)
	{
		return;
	}
	bMeshVisible = bVisible;
	if (RainMesh)
	{
		RainMesh->SetVisibility(bVisible, false);
	}
}

// ============================================================================
// ATourStormSquallRingActor (Route B: 1-DC Driveclub 3-Shell Velocity-Aligned Rain Continuum)
// ============================================================================

ATourStormSquallRingActor::ATourStormSquallRingActor()
{
	PrimaryActorTick.bCanEverTick = false;
	SquallRingMesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("StormSquallRingMesh"));
	RootComponent = SquallRingMesh;
	SquallRingMesh->SetMobility(EComponentMobility::Movable);
	SquallRingMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	SquallRingMesh->SetGenerateOverlapEvents(false);
	SquallRingMesh->SetCastShadow(false);
	SquallRingMesh->bCastContactShadow = false;
	SquallRingMesh->bAffectDistanceFieldLighting = false;
	SquallRingMesh->bAffectDynamicIndirectLighting = false;
	SquallRingMesh->bVisibleInRayTracing = false;
	SquallRingMesh->bRenderInDepthPass = false;
	SquallRingMesh->bUseAsOccluder = false;
	SquallRingMesh->bTreatAsBackgroundForOcclusion = true;
	SquallRingMesh->SetReceivesDecals(false);
	SquallRingMesh->TranslucencySortPriority = 2;
	SquallRingMesh->SetVisibility(false, false);
}

void ATourStormSquallRingActor::InitializeRing()
{
	if (bRingInitialized || !SquallRingMesh)
	{
		return;
	}
	bRingInitialized = true;

	// Route B: Build 3 concentric open-ended tapered conical/cylindrical shells (5 m / 14 m / 36 m)
	// in 1 single draw call. At runtime UpdateRing() tilts the actor's +Z axis dynamically along
	// -normalize(RelRainVel) so hairline rain textures scroll strictly along the true 3D motion vector
	// with zero UV-shear slant clash and zero 30 fps stroboscopic gaps.
	TArray<FVector> Verts;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;

	constexpr int32 RadialSegs = 28;
	constexpr int32 NumShells = 3;
	const double ShellRadCm[NumShells]  = {  500.0,  1400.0,  3600.0 };
	const double ShellBotZCm[NumShells] = { -600.0, -1100.0, -2000.0 };
	const double ShellTopZCm[NumShells] = {  700.0,  1500.0,  2800.0 };
	const float  ShellAlpha[NumShells]  = {  0.76f,   0.92f,   0.85f };

	for (int32 S = 0; S < NumShells; ++S)
	{
		const double RBot = ShellRadCm[S] * 0.90;
		const double RTop = ShellRadCm[S] * 1.12;
		const double Z0 = ShellBotZCm[S];
		const double Z1 = ShellTopZCm[S];
		const float RadMeters = float(ShellRadCm[S] * 0.01);
		const FLinearColor Col(1.f, 1.f, 1.f, ShellAlpha[S]);

		for (int32 Seg = 0; Seg < RadialSegs; ++Seg)
		{
			const double U0 = double(Seg) / double(RadialSegs);
			const double U1 = double(Seg + 1) / double(RadialSegs);
			const double A0 = U0 * UE_TWO_PI;
			const double A1 = U1 * UE_TWO_PI;
			const double C0 = FMath::Cos(A0), S0 = FMath::Sin(A0);
			const double C1 = FMath::Cos(A1), S1 = FMath::Sin(A1);

			const FVector P00(C0 * RBot, S0 * RBot, Z0);
			const FVector P10(C1 * RBot, S1 * RBot, Z0);
			const FVector P11(C1 * RTop, S1 * RTop, Z1);
			const FVector P01(C0 * RTop, S0 * RTop, Z1);
			const FVector N0(-C0, -S0, 0.0);
			const FVector N1(-C1, -S1, 0.0);

			const int32 Base = Verts.Num();
			Verts.Append({ P00, P10, P11, P01 });
			Normals.Append({ N0, N1, N1, N0 });
			UV0.Append({ FVector2D(U0, 0.0), FVector2D(U1, 0.0), FVector2D(U1, 1.0), FVector2D(U0, 1.0) });
			const FVector2D Meta(float(S), RadMeters);
			UV1.Append({ Meta, Meta, Meta, Meta });
			Colors.Append({ Col, Col, Col, Col });
			Indices.Append({ Base + 0, Base + 1, Base + 2, Base + 0, Base + 2, Base + 3 });
		}
	}

	SquallRingMesh->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, UV1, TArray<FVector2D>(), TArray<FVector2D>(), Colors, TArray<FProcMeshTangent>(), false);
	if (UMaterialInterface* Mat = LoadObject<UMaterialInterface>(nullptr, TourWeather::Constants::StormSquallSheetsMatPath))
	{
		ContinuumMID = UMaterialInstanceDynamic::Create(Mat, this);
		if (ContinuumMID)
		{
			SquallRingMesh->SetMaterial(0, ContinuumMID);
		}
		else
		{
			SquallRingMesh->SetMaterial(0, Mat);
		}
	}
	SquallRingMesh->SetVisibility(false, false);
	bRingVisible = false;
}

void ATourStormSquallRingActor::UpdateRing(
	const FVector& CamPosCm,
	float RainIntensity,
	bool bVisible,
	const FVector3f& WindVelMps,
	const FVector3f& CamVelMps)
{
	if (!bRingInitialized)
	{
		InitializeRing();
	}
	const bool bWant = bVisible && (RainIntensity > 0.06f);
	if (bWant)
	{
		// Unified 3D relative rain velocity field matching NS_TourRainGPU exactly:
		//   RelRainVel = (WindX, WindY, -11.0 m/s) - clampLen(0.30 * CamVel, 11.5 m/s)
		// Capping forward tilt at ~44 deg prevents the cone axis from aligning straight into CamFwd at 200 km/h!
		FVector CamVelEff(double(CamVelMps.X) * 0.30, double(CamVelMps.Y) * 0.30, double(CamVelMps.Z) * 0.30);
		const double CamEffLen = CamVelEff.Size();
		if (CamEffLen > 11.5)
		{
			CamVelEff *= (11.5 / CamEffLen);
		}
		const FVector RelRainVelMps(
			double(WindVelMps.X) - CamVelEff.X,
			double(WindVelMps.Y) - CamVelEff.Y,
			-11.0 - CamVelEff.Z);
		const double RelSpeedMps = FMath::Max(RelRainVelMps.Size(), 9.0);
		// Align local +Z upward against incoming rain streaks so V scrolls purely along streak axis.
		const FVector ConeUpWS = (-RelRainVelMps / RelSpeedMps).GetSafeNormal(1e-4, FVector::UpVector);
		const FQuat TargetRot = FRotationMatrix::MakeFromZ(ConeUpWS).ToQuat();
		SetActorLocationAndRotation(CamPosCm, TargetRot);

		if (ContinuumMID &&
			(!LastPushedConeAxis.Equals(ConeUpWS, 2.e-3) || !FMath::IsNearlyEqual(LastPushedRelSpeedMps, float(RelSpeedMps), 0.15f)))
		{
			ContinuumMID->SetVectorParameterValue(TEXT("RainConeAxisWS"),
				FLinearColor(float(ConeUpWS.X), float(ConeUpWS.Y), float(ConeUpWS.Z), float(RelSpeedMps)));
			LastPushedConeAxis = ConeUpWS;
			LastPushedRelSpeedMps = float(RelSpeedMps);
		}
	}
	if (bRingVisible != bWant && SquallRingMesh)
	{
		SquallRingMesh->SetVisibility(bWant, false);
		bRingVisible = bWant;
	}
}

void ATourRainVolumeActor::UpdateFrameEffects(
	const FVector& /*CamPosCm*/,
	const FRotator& /*CamRot*/,
	float /*GroundZCm*/,
	const FVector& FocusCarPosCm,
	const FRotator& FocusCarRot,
	bool bHasFocusCar,
	float HeadlightBeamEnable,
	float /*RainIntensity*/,
	float /*WeatherTimeS*/,
	bool bWantRain)
{
	if (!bInitialized)
	{
		InitializeRainMesh();
	}
	if (!bWantRain)
	{
		SetRainVisible(false);
		return;
	}

	// Keep legacy PMC straight-line mesh hidden whenever native GPU Niagara rain is active
	// (NEVER call SetRainVisible(false) here, as that also deactivates RainNiagaraComp!).
	const bool bUseLegacyStreaks = !bNiagaraActive;
	if (bMeshVisible != bUseLegacyStreaks)
	{
		bMeshVisible = bUseLegacyStreaks;
		if (RainMesh)
		{
			RainMesh->SetVisibility(bUseLegacyStreaks, false);
		}
	}

	// 1. Update fallback legacy streak headlight cone only if Niagara is unavailable.
	if (bUseLegacyStreaks && RainMID)
	{
		if (bHasFocusCar && HeadlightBeamEnable > 0.01f)
		{
			const FVector Fwd = FocusCarRot.Vector().GetSafeNormal(1e-4, FVector::ForwardVector);
			const FVector HeadPos = FocusCarPosCm + Fwd * 215.0 + FVector(0.0, 0.0, 14.0);
			RainMID->SetVectorParameterValue(TEXT("FocusHeadlightPos"),
				FLinearColor(float(HeadPos.X), float(HeadPos.Y), float(HeadPos.Z), FMath::Clamp(HeadlightBeamEnable, 0.f, 1.f)));
			RainMID->SetVectorParameterValue(TEXT("FocusHeadlightDir"),
				FLinearColor(float(Fwd.X), float(Fwd.Y), float(Fwd.Z), 5200.0f));
		}
		else
		{
			RainMID->SetVectorParameterValue(TEXT("FocusHeadlightPos"), FLinearColor(0.f, 0.f, -50000.f, 0.f));
		}
	}
}

// ============================================================================
// UTourWeatherSubsystem
// ============================================================================

bool UTourWeatherSubsystem::ShouldCreateSubsystem(UObject* Outer) const
{
	if (!Super::ShouldCreateSubsystem(Outer))
	{
		return false;
	}
	const UWorld* World = Cast<UWorld>(Outer);
	return World && World->IsGameWorld();
}

void UTourWeatherSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	WeatherMpc = LoadObject<UMaterialParameterCollection>(nullptr, TourWeather::Constants::WeatherMpcPath);
	VisualState = {};
	bPresetInitialized = false;
	bHasPrevCamPos = false;
	bHasCameraNotify = false;
	SkyRecaptureCount = 0;
	ElapsedSinceSkyRecaptureS = TourWeather::Constants::InitialSkyRecaptureElapsedS;
	LastSteppedWetnessGen = 0;
	CachedPrimaryDriver.Reset();
	CachedTrack.Reset();
	CachedDriverCamera.Reset();
	CachedHeightFog.Reset();
	CachedSunLight.Reset();
	CachedSkyLight.Reset();
	bWasStormLightningActive = false;
	CachedVehicles.Reset();
	AttachedActorsScratch.Reset();
	AttachedActorsScratch.Reserve(TourWeather::Constants::AttachedActorsScratchReserve);
	VehicleCacheRefreshCount = 0;
	bHasPushedTireWakeParams = false;
	LastPushedTireWakeParams = {};
	TireWakeMidParamWriteCount = 0;
	AppliedRainLensWeight = -1.f;
	AppliedRainLensClearRadius = -1.f;
	AppliedRainLensDraftSpray = -1.f;
	AppliedRainLensBlendWeight = -1.f;
	RainLensMidParamWriteCount = 0;
	bHasAppliedDynamicPP = false;
	LastAppliedDynamicPPBlendAlpha = -1.f;
	BoundDynamicPPCamera.Reset();
	DynamicPostProcessApplyCount = 0;
	LastMpcInstance.Reset();
	bHasCachedMpcState = false;
	WetnessProjectionSkippedFrameCount = 0;
	WetnessProjectionExecutedFrameCount = 0;
	bAnisoGateInitialized = false;
	bAppliedAnisoEnabled = true;
	bSavedAnisoValid = false;
	SavedAnisoValue = 1;
	AnisoCvarWriteCount = 0;
	for (FCarPrevWheelState& S : PrevWheelStates)
	{
		S = {};
	}
	for (FCarWakePolylineHistory& H : WakePolylines)
	{
		H = {};
	}
}

void UTourWeatherSubsystem::Deinitialize()
{
	if (IsValid(RainVolume))
	{
		RainVolume->Destroy();
	}
	RainVolume = nullptr;
	if (IsValid(StormSquallRing))
	{
		StormSquallRing->Destroy();
	}
	StormSquallRing = nullptr;
	RainLensMID = nullptr;
	BoundLensCamera.Reset();
	BoundWetnessTrack.Reset();
	BoundWetnessTex.Reset();
	BoundWetRoadMIDs.Reset();
	bTireWakeParamsActive = false;
	bHasPushedTireWakeParams = false;
	AppliedRainLensWeight = -1.f;
	AppliedRainLensClearRadius = -1.f;
	AppliedRainLensDraftSpray = -1.f;
	AppliedRainLensBlendWeight = -1.f;
	AppliedRainLensOnboardMode = 0.0f;
	bHasAppliedDynamicPP = false;
	LastAppliedDynamicPPBlendAlpha = -1.f;
	BoundDynamicPPCamera.Reset();
	LastMpcInstance.Reset();
	bHasCachedMpcState = false;
	CachedPrimaryDriver.Reset();
	CachedTrack.Reset();
	CachedDriverCamera.Reset();
	CachedHeightFog.Reset();
	CachedSunLight.Reset();
	CachedSkyLight.Reset();
	bWasStormLightningActive = false;
	CachedVehicles.Reset();
	AttachedActorsScratch.Reset();
	RestoreAnisotropicMaterialsGate();
	Super::Deinitialize();
}

void UTourWeatherSubsystem::UpdateAnisotropicMaterialsGate(float GlobalWetness, bool bInShowroom)
{
	const bool bCurrent = bAnisoGateInitialized ? bAppliedAnisoEnabled : false;
	const bool bDesired = TourWeather::ResolveAnisotropicMaterialsGate(
		GlobalWetness, bInShowroom, bCurrent, TourVramBudget::DoesActiveTierAllowAnisotropicMaterials());
	if (bAnisoGateInitialized && bDesired == bAppliedAnisoEnabled)
	{
		return;
	}

	bAnisoGateInitialized = true;
	bAppliedAnisoEnabled = bDesired;

	static IConsoleVariable* AnisoVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.AnisotropicMaterials"));
	if (AnisoVar)
	{
		if ((AnisoVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode)
		{
			if (!bSavedAnisoValid)
			{
				SavedAnisoValue = AnisoVar->GetInt();
				bSavedAnisoValid = true;
			}
			const int32 DesiredInt = bDesired ? 1 : 0;
			if (AnisoVar->GetInt() != DesiredInt)
			{
				AnisoVar->Set(DesiredInt, ECVF_SetByCode);
				++AnisoCvarWriteCount;
			}
		}
	}
}

void UTourWeatherSubsystem::RestoreAnisotropicMaterialsGate()
{
	if (!bSavedAnisoValid)
	{
		bAnisoGateInitialized = false;
		return;
	}
	static IConsoleVariable* AnisoVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.AnisotropicMaterials"));
	if (AnisoVar)
	{
		if ((AnisoVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode && AnisoVar->GetInt() != SavedAnisoValue)
		{
			AnisoVar->Set(SavedAnisoValue, ECVF_SetByCode);
		}
	}
	bSavedAnisoValid = false;
	bAnisoGateInitialized = false;
	bAppliedAnisoEnabled = (SavedAnisoValue != 0);
}

TStatId UTourWeatherSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UTourWeatherSubsystem, STATGROUP_Tickables);
}

void UTourWeatherSubsystem::NotifyCameraFrame(
	const FVector& CamPosCm,
	float HorizontalFovDeg,
	bool bCameraCutThisFrame,
	bool bInShowroom,
	bool bInCircuitShowcase,
	bool bTopDownShowcase,
	bool bIsHoodView,
	bool bIsTvBroadcast,
	bool bTvNearLowRig,
	bool bIsOnboardView)
{
	if (bCameraCutThisFrame || !bHasPrevCamPos)
	{
		PrevCamPosCm = CamPosCm;
		bHasPrevCamPos = true;
		VisualState.CamWorldVelMps = FVector3f::ZeroVector;
	}
	LastCamFovDeg = FMath::Clamp(HorizontalFovDeg, TourWeather::MinCameraFovDeg, TourWeather::MaxCameraFovDeg);
	bCamCameraCut = bCameraCutThisFrame;
	bCamInShowroom = bInShowroom;
	bCamInCircuitShowcase = bInCircuitShowcase;
	bCamTopDownShowcase = bTopDownShowcase;
	bCamIsHoodView = bIsHoodView;
	bCamIsOnboardView = bIsOnboardView;
	bCamIsTvBroadcast = bIsTvBroadcast;
	bCamTvNearLowRig = bTvNearLowRig;
	bHasCameraNotify = true;
}

ATourStormSquallRingActor* UTourWeatherSubsystem::EnsureStormSquallRing()
{
	if (IsValid(StormSquallRing))
	{
		return StormSquallRing.Get();
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return nullptr;
	}
	FActorSpawnParameters Params;
	Params.ObjectFlags |= RF_Transient;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	StormSquallRing = World->SpawnActor<ATourStormSquallRingActor>(ATourStormSquallRingActor::StaticClass(), FTransform::Identity, Params);
	if (StormSquallRing)
	{
		StormSquallRing->InitializeRing();
	}
	return StormSquallRing.Get();
}

ATourRainVolumeActor* UTourWeatherSubsystem::EnsureRainVolume()
{
	if (IsValid(RainVolume))
	{
		return RainVolume.Get();
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return nullptr;
	}
	FActorSpawnParameters Params;
	Params.ObjectFlags |= RF_Transient;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	RainVolume = World->SpawnActor<ATourRainVolumeActor>(ATourRainVolumeActor::StaticClass(), FTransform::Identity, Params);
	if (RainVolume)
	{
		RainVolume->InitializeRainMesh();
	}
	return RainVolume.Get();
}

void UTourWeatherSubsystem::PushMpcParameters(UWorld* World, const TourWeather::FTourWeatherVisualState& State)
{
	if (!World)
	{
		return;
	}
	if (!WeatherMpc)
	{
		WeatherMpc = LoadObject<UMaterialParameterCollection>(nullptr, TourWeather::Constants::WeatherMpcPath);
	}
	if (!WeatherMpc)
	{
		return;
	}
	UMaterialParameterCollectionInstance* Inst = World->GetParameterCollectionInstance(WeatherMpc);
	if (!Inst)
	{
		return;
	}

	const float EffMask = State.bShowroomIsolated ? 0.0f : FMath::Clamp(State.ShowroomMask, 0.0f, 1.0f);
	const float EffRain = State.bShowroomIsolated ? 0.0f : FMath::Clamp(State.RainIntensity, 0.0f, 1.0f);
	const float EffWet  = State.bShowroomIsolated ? 0.0f : FMath::Clamp(State.GlobalWetness, 0.0f, 1.0f);
	const float EffPud  = State.bShowroomIsolated ? 0.0f : FMath::Clamp(State.GlobalPuddleLevel, 0.0f, 1.0f);
	const float EffRainLight = State.bShowroomIsolated ? 0.0f : State.RainLightActive;
	const float EffHeadlight = State.bShowroomIsolated ? 1.0f : State.HeadlightBoost;
	const float CamSpeedMps = State.CamWorldVelMps.Size();
	const FLinearColor WindCamVal(State.WindVelocityMps.X, State.WindVelocityMps.Y, State.WindVelocityMps.Z, CamSpeedMps);
	const FLinearColor CamVelVal(State.CamWorldVelMps.X, State.CamWorldVelMps.Y, State.CamWorldVelMps.Z, State.WetSprayBrightScale);

	// P1.2-B2: Dirty-check MPC parameter writes keyed on collection instance (skips steady-state redundant writes).
	const bool bForceMpc = !bHasCachedMpcState || (LastMpcInstance.Get() != Inst);
	constexpr float MpcEps = 1.e-4f;
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcRain, EffRain, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("RainIntensity"), EffRain);
		CachedMpcRain = EffRain;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcWet, EffWet, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("GlobalWetness"), EffWet);
		CachedMpcWet = EffWet;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcPuddle, EffPud, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("GlobalPuddleLevel"), EffPud);
		CachedMpcPuddle = EffPud;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcTime, State.WeatherTimeS, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("WeatherTime"), State.WeatherTimeS);
		CachedMpcTime = State.WeatherTimeS;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcRainLight, EffRainLight, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("RainLightActive"), EffRainLight);
		CachedMpcRainLight = EffRainLight;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcHeadlight, EffHeadlight, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("HeadlightBoost"), EffHeadlight);
		CachedMpcHeadlight = EffHeadlight;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcFov, State.CameraFovScale, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("CameraFovScale"), State.CameraFovScale);
		CachedMpcFov = State.CameraFovScale;
	}
	if (bForceMpc || !FMath::IsNearlyEqual(CachedMpcShowroom, EffMask, MpcEps))
	{
		Inst->SetScalarParameterValue(TEXT("ShowroomMask"), EffMask);
		CachedMpcShowroom = EffMask;
	}
	if (bForceMpc || !CachedMpcWindCam.Equals(WindCamVal, MpcEps))
	{
		Inst->SetVectorParameterValue(TEXT("WindAndCamVel"), WindCamVal);
		CachedMpcWindCam = WindCamVal;
	}
	if (bForceMpc || !CachedMpcCamVel.Equals(CamVelVal, MpcEps))
	{
		Inst->SetVectorParameterValue(TEXT("CamWorldVel"), CamVelVal);
		CachedMpcCamVel = CamVelVal;
	}
	if (bForceMpc || !CachedMpcSunSky.Equals(State.SunAndSkyTint, MpcEps))
	{
		Inst->SetVectorParameterValue(TEXT("SunAndSkyTint"), State.SunAndSkyTint);
		CachedMpcSunSky = State.SunAndSkyTint;
	}
	// Visuals 3.0 Wave 4: Push shared focus-car headlight forward-scattering beam into MPC_TourWeather
	// (consumed modularly by M_TireWetSpray, M_TireSmokePlume, and Niagara rain sprites).
	const FLinearColor HeadPosVal = State.bShowroomIsolated
		? FLinearColor(0.0f, 0.0f, -50000.0f, 0.0f)
		: State.FocusHeadlightPosParam;
	const FLinearColor HeadDirVal = State.FocusHeadlightDirParam;
	if (bForceMpc || !CachedMpcHeadlightPos.Equals(HeadPosVal, 1.0e-2f))
	{
		Inst->SetVectorParameterValue(TEXT("FocusHeadlightPos"), HeadPosVal);
		CachedMpcHeadlightPos = HeadPosVal;
	}
	if (bForceMpc || !CachedMpcHeadlightDir.Equals(HeadDirVal, 1.0e-3f))
	{
		Inst->SetVectorParameterValue(TEXT("FocusHeadlightDir"), HeadDirVal);
		CachedMpcHeadlightDir = HeadDirVal;
	}
	LastMpcInstance = Inst;
	bHasCachedMpcState = true;
}

void UTourWeatherSubsystem::EnsureTrackWetnessMaterialsBound(ATourTrack* Track)
{
	if (!IsValid(Track))
	{
		return;
	}
	UTexture2D* WetTex = Track->GetWetnessFieldTexture();
	if (!WetTex)
	{
		return;
	}
	if (BoundWetnessTrack.Get() == Track && BoundWetnessTex.Get() == WetTex && !BoundWetRoadMIDs.IsEmpty())
	{
		return;
	}

	BoundWetRoadMIDs.Reset();
	bHasPushedTireWakeParams = false;
	// Scan procedural mesh components on ATourTrack (e.g. LandscapeMesh road/kerb/weathering sections)
	// and bind TrackWetnessField on any material exposing that parameter (ensuring Silverstone's
	// M_Circuit Section 4 and all 4 circuits' road/kerb MIDs are cached for Q4 Ultra tire wake updates).
	TInlineComponentArray<UProceduralMeshComponent*> ProcComps;
	Track->GetComponents<UProceduralMeshComponent>(ProcComps);
	for (UProceduralMeshComponent* Comp : ProcComps)
	{
		if (!IsValid(Comp)) continue;
		const int32 NumMats = Comp->GetNumMaterials();
		for (int32 Slot = 0; Slot < NumMats; ++Slot)
		{
			UMaterialInterface* Mat = Comp->GetMaterial(Slot);
			if (!Mat) continue;

			UTexture* DummyTex = nullptr;
			if (!Mat->GetTextureParameterValue(FHashedMaterialParameterInfo(TEXT("TrackWetnessField")), DummyTex))
			{
				continue;
			}

			UMaterialInstanceDynamic* MID = Cast<UMaterialInstanceDynamic>(Mat);
			if (!MID)
			{
				MID = UMaterialInstanceDynamic::Create(Mat, Track);
				if (MID)
				{
					Comp->SetMaterial(Slot, MID);
				}
			}
			if (MID)
			{
				if (DummyTex != WetTex)
				{
					MID->SetTextureParameterValue(TEXT("TrackWetnessField"), WetTex);
				}
				BoundWetRoadMIDs.AddUnique(MID);
			}
		}
	}

	BoundWetnessTrack = Track;
	BoundWetnessTex = WetTex;
}

void UTourWeatherSubsystem::PushTireWakeParametersForTest(
	const TourWeather::FTireWakeShaderParams& Params,
	TArrayView<UMaterialInstanceDynamic* const> TestMids)
{
	BoundWetRoadMIDs.Reset();
	for (UMaterialInstanceDynamic* Mid : TestMids)
	{
		if (IsValid(Mid))
		{
			BoundWetRoadMIDs.AddUnique(Mid);
		}
	}
	PushTireWakeParameters(Params);
}

void UTourWeatherSubsystem::PushTireWakeParameters(const TourWeather::FTireWakeShaderParams& Params)
{
	using namespace TourWeather::Constants;
	if (BoundWetRoadMIDs.IsEmpty())
	{
		return;
	}
	if (Params.ActiveCount == 0 && !bTireWakeParamsActive)
	{
		// Strictly 0 parameter updates per frame when dry / Clear / Showroom / idle (+0.00 ms).
		return;
	}

	static const FName PosNames[MaxTireWakeCars] = {
		FName(TEXT("TireWakePos0")), FName(TEXT("TireWakePos1")),
		FName(TEXT("TireWakePos2")), FName(TEXT("TireWakePos3"))
	};
	static const FName DirNames[MaxTireWakeCars] = {
		FName(TEXT("TireWakeDir0")), FName(TEXT("TireWakeDir1")),
		FName(TEXT("TireWakeDir2")), FName(TEXT("TireWakeDir3"))
	};
	static const FName TrailANames[TourWeather::FTireWakeShaderParams::MaxPolylineCars] = {
		FName(TEXT("TireWakeTrail0A")), FName(TEXT("TireWakeTrail1A"))
	};
	static const FName TrailBNames[TourWeather::FTireWakeShaderParams::MaxPolylineCars] = {
		FName(TEXT("TireWakeTrail0B")), FName(TEXT("TireWakeTrail1B"))
	};

	// P1.2-B2: Per-slot dirty flags skip redundant SetVectorParameterValue calls on unchanged/inactive slots
	// and straight-line driving where car forward heading (TireWakeDir) barely changes.
	bool bPosDirty[MaxTireWakeCars] = {};
	bool bDirDirty[MaxTireWakeCars] = {};
	bool bTrailDirty[TourWeather::FTireWakeShaderParams::MaxPolylineCars] = {};
	bool bAnyDirty = false;
	for (int32 Slot = 0; Slot < MaxTireWakeCars; ++Slot)
	{
		const FLinearColor& NewPos = Params.Pos[Slot];
		const FLinearColor& OldPos = LastPushedTireWakeParams.Pos[Slot];
		const bool bNewActive = (Slot < Params.ActiveCount && NewPos.A > 1.e-4f);
		const bool bOldActive = (bHasPushedTireWakeParams && OldPos.A > 1.e-4f);
		if (!bHasPushedTireWakeParams)
		{
			bPosDirty[Slot] = bNewActive || bTireWakeParamsActive;
		}
		else if (bNewActive || bOldActive)
		{
			bPosDirty[Slot] =
				!FMath::IsNearlyEqual(NewPos.R, OldPos.R, TireWakePosDirtyEpsCm) ||
				!FMath::IsNearlyEqual(NewPos.G, OldPos.G, TireWakePosDirtyEpsCm) ||
				!FMath::IsNearlyEqual(NewPos.B, OldPos.B, TireWakeSpeedDirtyEpsMps) ||
				!FMath::IsNearlyEqual(NewPos.A, OldPos.A, TireWakeStrengthDirtyEps);
		}
		if (bNewActive)
		{
			const FLinearColor& NewDir = Params.Dir[Slot];
			const FLinearColor& OldDir = LastPushedTireWakeParams.Dir[Slot];
			bDirDirty[Slot] = !bHasPushedTireWakeParams ||
				!FMath::IsNearlyEqual(NewDir.R, OldDir.R, TireWakeDirDirtyEps) ||
				!FMath::IsNearlyEqual(NewDir.G, OldDir.G, TireWakeDirDirtyEps) ||
				!FMath::IsNearlyEqual(NewDir.B, OldDir.B, TireWakeDirDirtyEps) ||
				!FMath::IsNearlyEqual(NewDir.A, OldDir.A, TireWakeDirDirtyEps);
		}
		if (Slot < TourWeather::FTireWakeShaderParams::MaxPolylineCars)
		{
			const FLinearColor& NewA = Params.TrailA[Slot];
			const FLinearColor& OldA = LastPushedTireWakeParams.TrailA[Slot];
			const FLinearColor& NewB = Params.TrailB[Slot];
			const FLinearColor& OldB = LastPushedTireWakeParams.TrailB[Slot];
			const bool bTrailNew = (NewB.A > 0.5f);
			const bool bTrailOld = (bHasPushedTireWakeParams && OldB.A > 0.5f);
			if (bTrailNew || bTrailOld)
			{
				bTrailDirty[Slot] = !bHasPushedTireWakeParams || (bTrailNew != bTrailOld) ||
					!FMath::IsNearlyEqual(NewA.R, OldA.R, TireWakePosDirtyEpsCm) ||
					!FMath::IsNearlyEqual(NewA.G, OldA.G, TireWakePosDirtyEpsCm) ||
					!FMath::IsNearlyEqual(NewA.B, OldA.B, TireWakePosDirtyEpsCm) ||
					!FMath::IsNearlyEqual(NewA.A, OldA.A, TireWakePosDirtyEpsCm) ||
					!FMath::IsNearlyEqual(NewB.R, OldB.R, TireWakePosDirtyEpsCm) ||
					!FMath::IsNearlyEqual(NewB.G, OldB.G, TireWakePosDirtyEpsCm);
			}
			bAnyDirty = bAnyDirty || bTrailDirty[Slot];
		}
		bAnyDirty = bAnyDirty || bPosDirty[Slot] || bDirDirty[Slot];
	}

	if (!bAnyDirty)
	{
		bTireWakeParamsActive = (Params.ActiveCount > 0);
		return;
	}

	for (const TWeakObjectPtr<UMaterialInstanceDynamic>& WeakMid : BoundWetRoadMIDs)
	{
		if (UMaterialInstanceDynamic* Mid = WeakMid.Get(); IsValid(Mid))
		{
			for (int32 Slot = 0; Slot < MaxTireWakeCars; ++Slot)
			{
				if (bPosDirty[Slot])
				{
					Mid->SetVectorParameterValue(PosNames[Slot], Params.Pos[Slot]);
					++TireWakeMidParamWriteCount;
				}
				if (bDirDirty[Slot])
				{
					Mid->SetVectorParameterValue(DirNames[Slot], Params.Dir[Slot]);
					++TireWakeMidParamWriteCount;
				}
				if (Slot < TourWeather::FTireWakeShaderParams::MaxPolylineCars && bTrailDirty[Slot])
				{
					Mid->SetVectorParameterValue(TrailANames[Slot], Params.TrailA[Slot]);
					Mid->SetVectorParameterValue(TrailBNames[Slot], Params.TrailB[Slot]);
					TireWakeMidParamWriteCount += 2;
				}
			}
		}
	}
	LastPushedTireWakeParams = Params;
	bHasPushedTireWakeParams = true;
	bTireWakeParamsActive = (Params.ActiveCount > 0);
}

void UTourWeatherSubsystem::EnsureRainLensOnCamera(
	UCameraComponent* Camera,
	float BlendWeight,
	float LensWeight,
	float ClearRadius,
	float DraftSpray,
	bool bOnboardMode)
{
	using namespace TourWeather::Constants;
	if (!IsValid(Camera))
	{
		return;
	}

	const bool bWantActive = (BlendWeight > 1.e-4f && LensWeight > 1.e-4f);
	if (!bWantActive && !RainLensMID)
	{
		// Zero allocations & zero post-process blendables when staying dry/Showroom/RenderStability.
		return;
	}

	if (!RainLensMID)
	{
		if (UMaterialInterface* BaseMat = LoadObject<UMaterialInterface>(nullptr, RainLensMatPath))
		{
			RainLensMID = UMaterialInstanceDynamic::Create(BaseMat, this);
			AppliedRainLensWeight = -1.f;
			AppliedRainLensClearRadius = -1.f;
			AppliedRainLensDraftSpray = -1.f;
			AppliedRainLensBlendWeight = -1.f;
			AppliedRainLensOnboardMode = 0.0f;
		}
	}
	if (!RainLensMID)
	{
		return;
	}

	// P1.2-B2: Dirty-check all RainLensMID scalar parameters & camera blendable weight (0 steady-state writes).
	const float TargetLensWeight = bWantActive ? LensWeight : 0.0f;
	const float TargetDraftSpray = bWantActive ? DraftSpray : 0.0f;
	const float TargetOnboard = (bWantActive && bOnboardMode) ? 1.0f : 0.0f;
	const float FinalWeight = bWantActive ? BlendWeight : 0.0f;

	if (!FMath::IsNearlyEqual(AppliedRainLensWeight, TargetLensWeight, RainLensParamDirtyEps))
	{
		RainLensMID->SetScalarParameterValue(TEXT("LensWeight"), TargetLensWeight);
		AppliedRainLensWeight = TargetLensWeight;
		++RainLensMidParamWriteCount;
	}
	if (bWantActive && !FMath::IsNearlyEqual(AppliedRainLensClearRadius, ClearRadius, RainLensParamDirtyEps))
	{
		RainLensMID->SetScalarParameterValue(TEXT("CenterClearRadius"), ClearRadius);
		AppliedRainLensClearRadius = ClearRadius;
		++RainLensMidParamWriteCount;
	}
	if (!FMath::IsNearlyEqual(AppliedRainLensDraftSpray, TargetDraftSpray, RainLensParamDirtyEps))
	{
		RainLensMID->SetScalarParameterValue(TEXT("DraftSprayExposure"), TargetDraftSpray);
		AppliedRainLensDraftSpray = TargetDraftSpray;
		++RainLensMidParamWriteCount;
	}
	if (!FMath::IsNearlyEqual(AppliedRainLensOnboardMode, TargetOnboard, RainLensParamDirtyEps))
	{
		RainLensMID->SetScalarParameterValue(TEXT("OnboardMode"), TargetOnboard);
		AppliedRainLensOnboardMode = TargetOnboard;
		++RainLensMidParamWriteCount;
	}

	const bool bCameraChanged = (BoundLensCamera.Get() != Camera);
	if (!bCameraChanged && FMath::IsNearlyEqual(AppliedRainLensBlendWeight, FinalWeight, RainLensParamDirtyEps))
	{
		return;
	}

	// Update existing WeightedBlendable entry in-place (0 reallocations) or append once.
	TArray<FWeightedBlendable>& Blendables = Camera->PostProcessSettings.WeightedBlendables.Array;
	int32 FoundIdx = INDEX_NONE;
	for (int32 I = 0; I < Blendables.Num(); ++I)
	{
		if (Blendables[I].Object == RainLensMID.Get())
		{
			FoundIdx = I;
			break;
		}
	}

	if (FoundIdx != INDEX_NONE)
	{
		Blendables[FoundIdx].Weight = FinalWeight;
	}
	else if (bWantActive)
	{
		Blendables.Add(FWeightedBlendable(FinalWeight, RainLensMID.Get()));
	}
	BoundLensCamera = Camera;
	AppliedRainLensBlendWeight = FinalWeight;
}

bool UTourWeatherSubsystem::UpdateDynamicPostProcessIfDirty(
	UCameraComponent* Camera,
	TourLookDev::EPostProcessContext Context,
	const TourLookDev::FTourAtmosphereRecipe& LiveRecipe,
	const TourWeather::FDynamicPhaseEval& Phase,
	TourAtmosphere::ETourResolvedTimeOfDay TimeOfDay,
	TourTrackRegistry::ETourCircuitId CircuitId,
	bool bCloudsVisible)
{
	using namespace TourWeather::Constants;
	if (!IsValid(Camera))
	{
		return false;
	}

	const bool bDirty = !bHasAppliedDynamicPP
		|| (BoundDynamicPPCamera.Get() != Camera)
		|| (LastDynamicPPFromState != Phase.FromState)
		|| (LastDynamicPPToState != Phase.ToState)
		|| (LastDynamicPPContext != Context)
		|| (LastDynamicPPCircuit != CircuitId)
		|| (LastDynamicPPTimeOfDay != TimeOfDay)
		|| (bLastDynamicPPCloudsVisible != bCloudsVisible)
		|| (FMath::Abs(Phase.BlendAlpha - LastAppliedDynamicPPBlendAlpha) >= DynamicPostProcessBlendDirtyEps);

	if (!bDirty)
	{
		return false;
	}

	// Preserve existing WeightedBlendables (including RainLensMID) verbatim across live PP interpolation.
	TArray<FWeightedBlendable> SavedBlendables = Camera->PostProcessSettings.WeightedBlendables.Array;
	FTourLookDev::ApplyAtmospherePostProcessForRecipe(
		Camera->PostProcessSettings,
		Context,
		LiveRecipe,
		TimeOfDay,
		Phase.CurrentState,
		CircuitId,
		bCloudsVisible);
	Camera->PostProcessSettings.WeightedBlendables.Array = MoveTemp(SavedBlendables);

	bHasAppliedDynamicPP = true;
	LastAppliedDynamicPPBlendAlpha = Phase.BlendAlpha;
	LastDynamicPPFromState = Phase.FromState;
	LastDynamicPPToState = Phase.ToState;
	LastDynamicPPContext = Context;
	LastDynamicPPCircuit = CircuitId;
	LastDynamicPPTimeOfDay = TimeOfDay;
	bLastDynamicPPCloudsVisible = bCloudsVisible;
	BoundDynamicPPCamera = Camera;
	++DynamicPostProcessApplyCount;
	return true;
}

ATourCarBody* UTourWeatherSubsystem::FindAttachedCarBody(ATourDriver* Driver)
{
	if (!IsValid(Driver))
	{
		return nullptr;
	}
	AttachedActorsScratch.Reset();
	Driver->GetAttachedActors(AttachedActorsScratch, true, false);
	for (AActor* Child : AttachedActorsScratch)
	{
		if (ATourCarBody* CarBody = Cast<ATourCarBody>(Child))
		{
			return CarBody;
		}
	}
	return nullptr;
}

void UTourWeatherSubsystem::RefreshVehicleCacheIfNeeded(
	UWorld* World,
	ATourDriver*& OutPrimaryDriver,
	TArray<ATourDriver*, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>>& OutDrivers)
{
	using namespace TourWeather::Constants;
	OutPrimaryDriver = nullptr;
	OutDrivers.Reset();

	// 1. Resolve PrimaryDriver via weak cache -> PlayerController pawn -> one-time world scan fallback.
	ATourDriver* Primary = CachedPrimaryDriver.Get();
	if (!IsValid(Primary) || Primary->IsParticipantCar())
	{
		Primary = nullptr;
		if (const APlayerController* PC = World->GetFirstPlayerController())
		{
			if (ATourDriver* PawnDriver = Cast<ATourDriver>(PC->GetPawn()))
			{
				if (IsValid(PawnDriver) && !PawnDriver->IsParticipantCar())
				{
					Primary = PawnDriver;
				}
			}
		}
		if (!Primary)
		{
			for (TActorIterator<ATourDriver> It(World); It; ++It)
			{
				ATourDriver* Candidate = *It;
				if (IsValid(Candidate) && !Candidate->IsParticipantCar())
				{
					Primary = Candidate;
					break;
				}
			}
		}
		if (Primary != CachedPrimaryDriver.Get())
		{
			CachedPrimaryDriver = Primary;
			CachedDriverCamera.Reset();
		}
	}
	OutPrimaryDriver = Primary;

	// 2. Gather active lineup handles directly from PrimaryDriver->RaceCars (zero TActorIterator on steady frames).
	if (Primary)
	{
		const int32 RaceCarCount = Primary->GetRaceCarCount();
		if (RaceCarCount > 0)
		{
			const int32 ClampedCount = FMath::Min(RaceCarCount, MaxCachedVehicles);
			for (int32 I = 0; I < ClampedCount; ++I)
			{
				if (ATourDriver* Car = Primary->GetRaceCar(I))
				{
					OutDrivers.Add(Car);
				}
			}
		}
		else
		{
			OutDrivers.Add(Primary);
		}
	}
	else
	{
		// Fallback for synthetic worlds without a non-participant primary driver: reuse cached valid drivers,
		// scanning the world only when cache is empty or contains a stale entry.
		bool bHasStaleOrEmpty = CachedVehicles.IsEmpty();
		for (const FCachedVehicleEntry& Entry : CachedVehicles)
		{
			if (ATourDriver* D = Entry.Driver.Get(); IsValid(D))
			{
				OutDrivers.Add(D);
			}
			else
			{
				bHasStaleOrEmpty = true;
			}
		}
		if (bHasStaleOrEmpty)
		{
			OutDrivers.Reset();
			for (TActorIterator<ATourDriver> It(World); It && OutDrivers.Num() < MaxCachedVehicles; ++It)
			{
				if (ATourDriver* D = *It; IsValid(D))
				{
					OutDrivers.Add(D);
				}
			}
		}
	}

	// 3. Compare live lineup handles against CachedVehicles; refresh weak CarBody pointers ONLY when
	//    lineup handles changed or a cached ATourCarBody became invalid / detached.
	bool bLineupChanged = (CachedVehicles.Num() != OutDrivers.Num());
	if (!bLineupChanged)
	{
		for (int32 I = 0; I < OutDrivers.Num(); ++I)
		{
			if (CachedVehicles[I].Driver.Get() != OutDrivers[I])
			{
				bLineupChanged = true;
				break;
			}
		}
	}

	if (bLineupChanged)
	{
		TArray<FCachedVehicleEntry, TInlineAllocator<MaxCachedVehicles>> PrevEntries = CachedVehicles;
		CachedVehicles.Reset();
		for (ATourDriver* D : OutDrivers)
		{
			FCachedVehicleEntry NewEntry;
			NewEntry.Driver = D;
			for (const FCachedVehicleEntry& Old : PrevEntries)
			{
				if (Old.Driver.Get() == D)
				{
					if (ATourCarBody* ExistingBody = Old.CarBody.Get();
						IsValid(ExistingBody) && ExistingBody->GetAttachParentActor() == D)
					{
						NewEntry.CarBody = ExistingBody;
					}
					break;
				}
			}
			if (!NewEntry.CarBody.IsValid())
			{
				NewEntry.CarBody = FindAttachedCarBody(D);
			}
			CachedVehicles.Add(NewEntry);
		}
		++VehicleCacheRefreshCount;
	}
	else
	{
		// Steady lineup: only re-query attached body for a slot if its weak CarBody was swapped/destroyed.
		for (FCachedVehicleEntry& Entry : CachedVehicles)
		{
			ATourDriver* D = Entry.Driver.Get();
			ATourCarBody* Body = Entry.CarBody.Get();
			if (IsValid(D) && (!IsValid(Body) || Body->GetAttachParentActor() != D))
			{
				if (ATourCarBody* Resolved = FindAttachedCarBody(D))
				{
					Entry.CarBody = Resolved;
					++VehicleCacheRefreshCount;
				}
			}
		}
	}
}

void UTourWeatherSubsystem::StepTrackWetnessFromCars(
	ATourTrack* Track,
	ATourDriver* PrimaryDriver,
	const TArray<ATourDriver*, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>>& Drivers,
	float DeltaTime)
{
	using namespace TourWeather;
	using namespace TourWeather::Constants;
	if (!IsValid(Track))
	{
		return;
	}
	TourWetness::FTourTrackWetnessSim* Sim = Track->GetWetnessSim();
	if (!Sim || !Sim->IsInitialized())
	{
		return;
	}

	// If another domain (e.g. Wave 2B TourModeDrive.cpp) already advanced the wetness sim this tick,
	// read back its published stats without double-stepping.
	if (Sim->GetGeneration() != LastSteppedWetnessGen && LastSteppedWetnessGen != 0)
	{
		LastSteppedWetnessGen = Sim->GetGeneration();
		return;
	}

	// P1.2-B3: Harvest any completed single-flight async background PDE step non-blockingly first.
	if (Sim->HarvestAsyncStep(/*bBlockUntilComplete=*/false))
	{
		LastSteppedWetnessGen = Sim->GetGeneration();
	}

	const bool bNeedWetSim = (VisualState.RainRateMmPerHr > WetSimMinRainRateMmPerHr)
		|| (VisualState.GlobalWetness > WetSimMinGlobalWetness)
		|| Sim->IsWetActive()
		|| VisualState.bDynamicActive;

	if (!bNeedWetSim)
	{
		return;
	}

	TourWetness::FWeatherEnvState Env;
	Env.RainRateMmPerHr  = VisualState.RainRateMmPerHr;
	Env.AmbientTempC     = VisualState.AmbientTempC;
	Env.DryTrackTempC    = VisualState.TrackTempC;
	Env.WaterTempC       = VisualState.AmbientTempC - WaterTempOffsetFromAmbientC;
	Env.RelativeHumidity = FMath::Lerp(EnvHumidityMin, EnvHumidityMax, FMath::Clamp(VisualState.CloudCoverage, 0.0f, 1.0f));
	Env.WindSpeedMps     = FMath::Max(MinEnvWindSpeedMps, VisualState.WindVelocityMps.Size2D());
	Env.SolarIrradiance  = FMath::Clamp(1.0f - VisualState.CloudCoverage * SolarCloudAttenuation, MinSolarIrradiance, 1.0f);
	Env.CloudCover       = VisualState.CloudCoverage;
	Env.SimTimeS         = VisualState.WeatherTimeS;
	Env.bWetActive       = (Env.RainRateMmPerHr > WetSimMinRainRateMmPerHr || Sim->IsWetActive()) ? 1u : 0u;

	// P1.2-B3: Gate 32-wheel Route.Project3D + HalfWidthAtStationCm strictly to 20 Hz PDE step frames
	// (skips 75% of projections @ 80 FPS and 89% @ 180 FPS) and dispatch PDE + 512 KB transpose via TickAsync.
	const bool bWillStep = !Sim->IsAsyncStepInFlight() && Sim->WillStepOnDelta(DeltaTime, Env);
	if (!bWillStep)
	{
		++WetnessProjectionSkippedFrameCount;
		Sim->TickAsync(DeltaTime, Env, {});
		LastSteppedWetnessGen = Sim->GetGeneration();
		return;
	}

	++WetnessProjectionExecutedFrameCount;
	// Build swept-segment tire water evacuation passes from live cars (zero heap alloc).
	TArray<TourWetness::FWheelTrackPass, TInlineAllocator<MaxSweptWheelPasses>> Passes;
	const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Track->GetSurvey();
	const bool bHasRoute = (PrimaryDriver != nullptr && PrimaryDriver->Route.Length > MinRouteLengthCm);

	for (int32 DIdx = 0; DIdx < Drivers.Num() && DIdx < MaxCachedVehicles; ++DIdx)
	{
		const ATourDriver* D = Drivers[DIdx];
		if (!IsValid(D)) continue;

		FCarPrevWheelState& Prev = PrevWheelStates[DIdx];
		const uint32 Uid = D->GetUniqueID();
		if (Prev.CarUniqueId != Uid)
		{
			Prev = {};
			Prev.CarUniqueId = Uid;
		}

		const bool bIsWetTire = (D->GetActiveTireCompound() == ETourTireCompound::Wet);
		const float VoidFrac = bIsWetTire ? WetTireVoidFraction : 0.0f;

		for (int32 C = 0; C < WheelsPerVehicle; ++C)
		{
			const TourSlip::FWheelSlipVfxAudioState& W = D->WheelSlipState[C];
			if (W.bSupported == 0 || W.RoadSpeedMps < MinWheelPassSpeedMps)
			{
				continue;
			}
			const FVector PosCm(W.ContactPointCm);
			if (!PosCm.ContainsNaN() && bHasRoute)
			{
				const TourDrive::FProjection Proj = PrimaryDriver->Route.Project3D(PosCm, D->LastRoadEdge);
				const FVector2D Right2D(-Proj.Tangent.Y, Proj.Tangent.X);
				const double CurStationM = Proj.Along * CmToMetersScale;
				const double CurLatM = FVector2D::DotProduct(FVector2D(PosCm.X, PosCm.Y) - Proj.Point, Right2D) * CmToMetersScale;
				const double HalfWM = Survey->HalfWidthAtStationCm(Proj.Along) * CmToMetersScale;

				TourWetness::FWheelTrackPass Pass;
				Pass.CarId        = uint64(Uid);
				Pass.PrevStationM = Prev.bValid ? Prev.PrevStationM[C] : CurStationM;
				Pass.PrevLateralM = Prev.bValid ? Prev.PrevLateralM[C] : CurLatM;
				Pass.CurStationM  = CurStationM;
				Pass.CurLateralM  = CurLatM;
				Pass.HalfWidthM   = HalfWM;
				Pass.SpeedMps     = double(W.RoadSpeedMps);
				Pass.LoadN        = double(FMath::Max(W.FzN, MinWheelPassLoadN));
				Pass.TireWidthM   = double(FMath::Max(W.TireWidthM, MinWheelPassTireWidthM));
				Pass.TreadTempC   = double(FMath::Max(W.T_bulk, MinWheelPassTreadTempC));
				Pass.VoidFraction = VoidFrac;
				Pass.TreadDepthMm = bIsWetTire ? float(D->TireState.GetEffectiveTreadDepthMm(C)) : 0.0f;
				Pass.CompoundKind = bIsWetTire ? 1u : 0u;
				Pass.bSupported   = 1u;
				Passes.Add(Pass);

				Prev.PrevStationM[C] = CurStationM;
				Prev.PrevLateralM[C] = CurLatM;
			}
		}
		Prev.bValid = true;
	}

	Sim->TickAsync(DeltaTime, Env, Passes);
	LastSteppedWetnessGen = Sim->GetGeneration();
}

void UTourWeatherSubsystem::UpdateCarWeatherLighting(const ATourDriver* FocusCar, bool bEnableVolumetricHeadlights)
{
	using namespace TourWeather::Constants;
	// 1. Compute closest rival car directly ahead of the focus car (<18 m, forward cone) for smooth
	//    close-following headlight glare attenuation, find up to 3 closest rivals within 40 m for
	//    rear crimson brake bounce (Visuals 3.0 Wave 2: active on BOTH Wet roads AND Dry Dusk braking),
	//    and find up to 3 closest rivals within 35 m for lightweight low-beam headlight illumination.
	float LeadCarDistCm = -1.0f;
	TArray<TPair<double, int32>, TInlineAllocator<MaxCachedVehicles>> CloseRivals;
	TArray<TPair<double, int32>, TInlineAllocator<MaxCachedVehicles>> CloseHeadlightRivals;
	const bool bWantWetCrimsonBounce = !VisualState.bShowroomIsolated
		&& (VisualState.GlobalWetness > 0.15f || VisualState.RainLightActive > 0.5f);
	const bool bWantDryDuskBrakeBounce = !VisualState.bShowroomIsolated
		&& !bWantWetCrimsonBounce
		&& (FTourLookDev::GetActiveAtmosphere().TimeOfDay == TourAtmosphere::ETourResolvedTimeOfDay::Dusk);
	const bool bWantAnyCrimsonBounce = bWantWetCrimsonBounce || bWantDryDuskBrakeBounce;
	const bool bWantCloseRivalHeadlights = !VisualState.bShowroomIsolated && (VisualState.HeadlightBoost > 1.25f);
	constexpr double RivalHeadlightMaxDistCm = 3500.0;
	constexpr int32 MaxCloseRivalHeadlights = 3;

	if (IsValid(FocusCar))
	{
		const FVector FocusPos = FocusCar->GetActorLocation();
		const FVector FocusFwd = FocusCar->GetActorForwardVector();
		for (int32 J = 0; J < CachedVehicles.Num(); ++J)
		{
			const ATourDriver* Other = CachedVehicles[J].Driver.Get();
			if (!IsValid(Other) || Other == FocusCar) continue;
			const FVector Delta = Other->GetActorLocation() - FocusPos;
			const double DistCm = Delta.Size();
			if (DistCm > 150.0 && DistCm < 1800.0)
			{
				const double AheadDot = FVector::DotProduct(Delta / DistCm, FocusFwd);
				if (AheadDot > 0.80)
				{
					const float DistF = static_cast<float>(DistCm);
					LeadCarDistCm = (LeadCarDistCm < 0.0f) ? DistF : FMath::Min(LeadCarDistCm, DistF);
				}
			}
			if (bWantAnyCrimsonBounce && DistCm <= RearCrimsonBounceMaxDistCm)
			{
				CloseRivals.Add(TPair<double, int32>(DistCm, J));
			}
			if (bWantCloseRivalHeadlights && DistCm <= RivalHeadlightMaxDistCm)
			{
				CloseHeadlightRivals.Add(TPair<double, int32>(DistCm, J));
			}
		}
		if (CloseRivals.Num() > MaxRearCrimsonBounceRivals)
		{
			CloseRivals.Sort([](const TPair<double, int32>& A, const TPair<double, int32>& B) { return A.Key < B.Key; });
			CloseRivals.SetNum(MaxRearCrimsonBounceRivals);
		}
		if (CloseHeadlightRivals.Num() > MaxCloseRivalHeadlights)
		{
			CloseHeadlightRivals.Sort([](const TPair<double, int32>& A, const TPair<double, int32>& B) { return A.Key < B.Key; });
			CloseHeadlightRivals.SetNum(MaxCloseRivalHeadlights);
		}
	}

	uint32 BounceSlotMask = 0u;
	for (const TPair<double, int32>& Pair : CloseRivals)
	{
		if (Pair.Value >= 0 && Pair.Value < 32)
		{
			BounceSlotMask |= (1u << uint32(Pair.Value));
		}
	}
	uint32 RivalHeadlightMask = 0u;
	for (const TPair<double, int32>& Pair : CloseHeadlightRivals)
	{
		if (Pair.Value >= 0 && Pair.Value < 32)
		{
			RivalHeadlightMask |= (1u << uint32(Pair.Value));
		}
	}

	// P1.2-B2 + Item 553 Option 2A: Batch all non-focus rivals' headlight halos onto ATourRainVolumeActor::RivalHaloBatchMesh.
	// Strictly omit ground-pool trapezoids when dry (GlobalWetness < 0.15) and damp dry-dusk lens glare to [0.15, 0.22].
	const float EffHaloBoost = VisualState.bShowroomIsolated ? 1.0f : FMath::Clamp(VisualState.HeadlightBoost, 1.0f, 3.0f);
	const bool bWantBatchedHalos = !VisualState.bShowroomIsolated && (EffHaloBoost > 1.25f);
	const bool bIncludeWetGroundPools = !VisualState.bShowroomIsolated
		&& (VisualState.GlobalWetness >= RivalGroundPoolMinWetness);
	const float BatchedHaloIntensity = bWantBatchedHalos
		? (bIncludeWetGroundPools
			? FMath::Lerp(0.32f, 0.72f, FMath::Clamp((EffHaloBoost - 1.25f) / 1.35f, 0.0f, 1.0f))
			: FMath::Lerp(0.15f, 0.22f, FMath::Clamp((EffHaloBoost - 1.25f) / 0.45f, 0.0f, 1.0f)))
		: 0.0f;
	TArray<ATourRainVolumeActor::FRivalHaloInstance, TInlineAllocator<MaxCachedVehicles>> BatchedHalos;

	// Zero heap allocation & zero GetAttachedActors on steady frames: iterate cached weak pointers directly.
	for (int32 I = 0; I < CachedVehicles.Num(); ++I)
	{
		const ATourDriver* D = CachedVehicles[I].Driver.Get();
		ATourCarBody* CarBody = CachedVehicles[I].CarBody.Get();
		if (!IsValid(D) || !IsValid(CarBody))
		{
			continue;
		}

		const bool bIsFocus = (D == FocusCar);
		const float CarSpeedMps = FMath::Clamp(float(D->Speed) * (1.0f / 3.6f), 0.0f, 120.0f);
		const bool bAllowCrimsonBounce = bWantAnyCrimsonBounce
			&& (bIsFocus || ((I < 32) && ((BounceSlotMask & (1u << uint32(I))) != 0u)));
		const bool bAllowRivalSpot = bWantCloseRivalHeadlights && !bIsFocus
			&& (I < 32) && ((RivalHeadlightMask & (1u << uint32(I))) != 0u);

		// Item 484 Q2: Strictly separate braking intensity and 4 Hz FIA rain-light strobe pulse
		// (0.0 baseline when stationary unbraked -> zero red floor wash or idle crimson disc).
		float BrakeDrive = 0.0f;
		float RainStrobeDrive = 0.0f;
		if (bAllowCrimsonBounce)
		{
			BrakeDrive = FMath::Clamp(FMath::Max(CarBody->GetBrakeIntensity(), D->BrakeInput), 0.0f, 1.0f);
			if (VisualState.RainLightActive > 0.5f && CarBody->IsGT3())
			{
				const float PhaseOff = static_cast<float>(I % 8) * 0.19f;
				const float Cyc = FMath::Frac((VisualState.WeatherTimeS + PhaseOff) * 4.0f);
				// Crisp 4 Hz FIA rain-light duty cycle (strictly 0.0 during OFF half-cycle)
				RainStrobeDrive = FMath::SmoothStep(0.0f, 0.06f, Cyc) * (1.0f - FMath::SmoothStep(0.40f, 0.48f, Cyc));
			}
		}
		const float LegacyRedAggregate = FMath::Clamp(BrakeDrive + RainStrobeDrive * 0.45f, 0.0f, 2.0f);

		const bool bBatchThisRivalHalo = bWantBatchedHalos && !bIsFocus;
		if (bBatchThisRivalHalo)
		{
			BatchedHalos.Add({ CarBody->GetActorTransform(), CarBody->Vehicle().HeadlightLocalOffsetCm });
		}

		CarBody->SetWeatherLightingState(
			I,
			bIsFocus,
			VisualState.RainLightActive,
			VisualState.HeadlightBoost,
			VisualState.bShowroomIsolated,
			bIsFocus ? LeadCarDistCm : -1.0f,
			CarSpeedMps,
			bAllowCrimsonBounce,
			LegacyRedAggregate,
			bEnableVolumetricHeadlights,
			BrakeDrive,
			RainStrobeDrive,
			/*bInUseExternalBatchedHalos=*/bBatchThisRivalHalo,
			VisualState.GlobalWetness,
			bAllowRivalSpot);
		CarBody->UpdateWindshieldWiper(
			VisualState.RainIntensity,
			VisualState.GlobalWetness,
			VisualState.WeatherTimeS,
			I,
			VisualState.bShowroomIsolated || bRenderStabilityActive);
	}

	if (!BatchedHalos.IsEmpty())
	{
		if (ATourRainVolumeActor* Rain = EnsureRainVolume())
		{
			Rain->UpdateBatchedRivalHalos(BatchedHalos, BatchedHaloIntensity, bIncludeWetGroundPools);
		}
	}
	else if (IsValid(RainVolume))
	{
		RainVolume->UpdateBatchedRivalHalos({}, 0.0f, false);
	}
}

void UTourWeatherSubsystem::Tick(float DeltaTime)
{
	using namespace TourWeather;
	using namespace TourWeather::Constants;
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	if (!bRenderStabilityChecked)
	{
		bRenderStabilityChecked = true;
		const TCHAR* Args = FCommandLine::Get();
		bRenderStabilityActive = Args && (FParse::Param(Args, TEXT("TourStability")) || FParse::Param(Args, TEXT("TourSequence")));
	}

	// Resolve primary driver, active lineup, and weak CarBody cache with zero per-frame TActorIterator
	// or GetAttachedActors heap allocations in steady state.
	TArray<ATourDriver*, TInlineAllocator<MaxCachedVehicles>> Drivers;
	ATourDriver* PrimaryDriver = nullptr;
	RefreshVehicleCacheIfNeeded(World, PrimaryDriver, Drivers);

	ATourTrack* Track = nullptr;
	if (PrimaryDriver)
	{
		Track = const_cast<ATourTrack*>(PrimaryDriver->GetActiveTrackActor());
		if (IsValid(Track))
		{
			CachedTrack = Track;
		}
	}
	if (!IsValid(Track))
	{
		Track = CachedTrack.Get();
	}
	if (!IsValid(Track))
	{
		for (TActorIterator<ATourTrack> It(World); It; ++It)
		{
			if (IsValid(*It))
			{
				Track = *It;
				CachedTrack = Track;
				break;
			}
		}
	}

	if (Track)
	{
		EnsureTrackWetnessMaterialsBound(Track);
	}

	const bool bInMenu = PrimaryDriver ? PrimaryDriver->IsInMenu() : false;
	const bool bInShowroom = bInMenu && PrimaryDriver && (PrimaryDriver->MenuPage != TourMenu::EPage::Track);
	const bool bInCircuitShowcase = bInMenu && PrimaryDriver && (PrimaryDriver->MenuPage == TourMenu::EPage::Track);
	const bool bTopDownShowcase = bInCircuitShowcase && PrimaryDriver && (PrimaryDriver->Menu.MapView == TourMenu::EMapView::TopDown);
	const bool bPaused = PrimaryDriver ? PrimaryDriver->IsPauseWorldActive() : false;

	const TourAtmosphere::FTourResolvedAtmosphere ActiveAtmos = PrimaryDriver
		? PrimaryDriver->GetResolvedAtmosphere()
		: FTourLookDev::GetActiveAtmosphere();
	const TourTrackRegistry::ETourCircuitId CircuitId = Track
		? Track->GetTrackId()
		: (PrimaryDriver ? PrimaryDriver->ActiveTrackId() : TourTrackRegistry::ETourCircuitId::SilverstoneGP);
	const bool bCloudsVisible = PrimaryDriver ? PrimaryDriver->Settings.bClouds : true;
	const uint32 Seed = PrimaryDriver ? PrimaryDriver->GetSessionWeatherSeed() : TourAtmosphere::DefaultWeatherSeed;
	const ETourWeatherRate Rate = PrimaryDriver ? PrimaryDriver->GetSessionWeatherRate() : ETourWeatherRate::Auto;
	const int32 LapCount = PrimaryDriver ? FMath::Max(1, PrimaryDriver->GetActiveLapGoal()) : DefaultFallbackLapCount;

	const bool bPresetOrCircuitChanged = !bPresetInitialized
		|| (LastAppliedPreset != ActiveAtmos.Weather)
		|| (LastAppliedCircuit != CircuitId);

	if (bPresetOrCircuitChanged)
	{
		bPresetInitialized = true;
		LastAppliedPreset = ActiveAtmos.Weather;
		LastAppliedCircuit = CircuitId;
		VisualState.WeatherTimeS = 0.0f;
		ElapsedSinceSkyRecaptureS = SkyRecaptureMinIntervalS;
		LastSteppedWetnessGen = 0;
		bHasAppliedDynamicPP = false;
		LastAppliedDynamicPPBlendAlpha = -1.f;

		const FDynamicPhaseEval InitEval =
			EvaluateWeatherTimeline(ActiveAtmos.Weather, 0.0f, Seed, Rate, LapCount);
		LastCapturedCloudCoverage = InitEval.CloudCoverage;

		// Seed or reset ATourTrack's 2048x64 wetness simulation cleanly on preset/circuit change.
		if (Track && Track->GetWetnessSim() && Track->GetWetnessSim()->IsInitialized())
		{
			TourWetness::FTourTrackWetnessSim* Sim = Track->GetWetnessSim();
			if (InitEval.TargetWetness > WarmupPresetWetnessThreshold || ActiveAtmos.Weather == ETourWeather::LightRain
				|| ActiveAtmos.Weather == ETourWeather::HeavyRain
				|| ActiveAtmos.Weather == ETourWeather::RainToDry)
			{
				TourWetness::FWeatherEnvState SeedEnv;
				SeedEnv.RainRateMmPerHr  = InitEval.RainRateMmPerHr;
				SeedEnv.AmbientTempC     = (ActiveAtmos.Weather == ETourWeather::HeavyRain)
					? HeavyRainSeedAmbientTempC : LightRainSeedAmbientTempC;
				SeedEnv.DryTrackTempC    = SeedEnv.AmbientTempC + SeedTrackTempOffsetC;
				SeedEnv.WaterTempC       = SeedEnv.AmbientTempC - WaterTempOffsetFromAmbientC;
				SeedEnv.RelativeHumidity = SeedRelativeHumidity;
				SeedEnv.WindSpeedMps     = SeedWindSpeedMps;
				SeedEnv.SolarIrradiance  = SeedSolarIrradiance;
				SeedEnv.CloudCover       = InitEval.CloudCoverage;
				SeedEnv.bWetActive       = 1u;

				// Item 446 Option A: seed terrain-aware wet film + organic puddles from t = 0 s so the entire
				// lap reads naturally wet with genuine reflections and clear LightRain / HeavyRain / RainToDry progression.
				const bool bHeavyPreset = (ActiveAtmos.Weather == ETourWeather::HeavyRain);
				const bool bRainToDryPreset = (ActiveAtmos.Weather == ETourWeather::RainToDry);
				const float InitWet = bHeavyPreset
					? HeavyRainSeedWetness : (bRainToDryPreset ? RainToDrySeedWetness : LightRainSeedWetness);
				const float InitDepthMm = bHeavyPreset
					? HeavyRainSeedDepthMm : (bRainToDryPreset ? RainToDrySeedDepthMm : LightRainSeedDepthMm);
				const float InitBasinFill = bHeavyPreset
					? HeavyRainSeedBasinFillFrac : (bRainToDryPreset ? RainToDrySeedBasinFillFrac : LightRainSeedBasinFillFrac);
				const float InitOrganicMm = bHeavyPreset
					? HeavyRainSeedOrganicPatchMm : (bRainToDryPreset ? RainToDrySeedOrganicPatchMm : LightRainSeedOrganicPatchMm);
				Sim->SeedRealisticRainWetness(InitWet, InitDepthMm, InitBasinFill, InitOrganicMm, SeedEnv);

				// Run deterministic relaxation steps under steady rain so drainage basins
				// (Eau Rouge, Parabolica, Brooklands, Degner) naturally hold deeper puddles than crowns.
				if (ActiveAtmos.Weather == ETourWeather::HeavyRain || ActiveAtmos.Weather == ETourWeather::LightRain)
				{
					TourWetness::FWeatherEnvState WarmEnv = SeedEnv;
					WarmEnv.RainRateMmPerHr = (ActiveAtmos.Weather == ETourWeather::HeavyRain)
						? HeavyRainWarmupRateMmPerHr : LightRainWarmupRateMmPerHr;
					const int32 WarmupStepCount = (ActiveAtmos.Weather == ETourWeather::HeavyRain)
						? RainPresetWarmupSteps : LightRainPresetWarmupSteps;
					for (int32 WarmStep = 0; WarmStep < WarmupStepCount; ++WarmStep)
					{
						Sim->StepFixed20Hz(WarmEnv);
					}
				}
				LastSteppedWetnessGen = Sim->GetGeneration();
			}
			else
			{
				Sim->ResetToDry();
				LastSteppedWetnessGen = Sim->GetGeneration();
			}
		}
	}

	const float SafeDt = (!bPaused && FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f)
		? FMath::Clamp(DeltaTime, 0.0f, MaxTickDeltaS)
		: 0.0f;
	const bool bAdvanceClock = !bPaused && !bInShowroom && !bRenderStabilityActive;
	if (bAdvanceClock)
	{
		VisualState.WeatherTimeS += SafeDt;
		ElapsedSinceSkyRecaptureS += SafeDt;
	}

	// Evaluate continuous weather phase (static or dynamic).
	const FDynamicPhaseEval Phase =
		EvaluateWeatherTimeline(ActiveAtmos.Weather, VisualState.WeatherTimeS, Seed, Rate, LapCount);

	VisualState.Preset = ActiveAtmos.Weather;
	VisualState.CurrentState = Phase.CurrentState;
	VisualState.ForecastState = Phase.ForecastState;
	VisualState.Trend = Phase.Trend;
	VisualState.bDynamicActive = TourAtmosphere::IsDynamicWeatherPreset(ActiveAtmos.Weather);
	VisualState.bShowroomIsolated = bInShowroom;
	VisualState.bCircuitShowcase = bInCircuitShowcase;
	VisualState.bTopDownShowcase = bTopDownShowcase;
	VisualState.ShowroomMask = bInShowroom ? 0.0f : 1.0f;
	VisualState.RainIntensity = bInShowroom ? 0.0f : Phase.RainIntensity;
	VisualState.RainRateMmPerHr = bInShowroom ? 0.0f : Phase.RainRateMmPerHr;
	VisualState.CloudCoverage = Phase.CloudCoverage;

	// Item 458 M8: Dynamic multi-harmonic storm wind gusts (drives rain slant, squall sheets, ripples, spray & audio).
	float GustAlpha = 0.0f;
	VisualState.WindVelocityMps = EvaluateWindGust(VisualState.WeatherTimeS, VisualState.RainIntensity, Seed, GustAlpha);
	VisualState.WindGustAlpha = GustAlpha;

	// Visuals 3.2B: Opt-in continuous daylight-to-dusk race solar-arc drift (default 0.0 = OFF).
	if (!bSolarDriftCliChecked)
	{
		bSolarDriftCliChecked = true;
		const TourAtmosphere::FTourAtmosphereCliOverrides DriftCli = TourAtmosphere::ParseAtmosphereCliOverrides();
		SolarDriftDegPerMin = DriftCli.bHasSolarDrift ? DriftCli.SolarDriftDegPerMin : 0.0f;
		SolarDriftElapsedS = 0.0f;
		LastAppliedSolarDriftElevDeg = -999.0f;
	}
	const bool bSolarDriftActive = (SolarDriftDegPerMin > 1.e-4f)
		&& !bInShowroom && !bInCircuitShowcase && !bRenderStabilityActive;
	if (bSolarDriftActive && bAdvanceClock)
	{
		SolarDriftElapsedS += SafeDt;
	}
	float EffectiveSolarElevDeg = ActiveAtmos.SolarElevationDeg;
	float EffectiveSolarAzDeg = ActiveAtmos.SolarAzimuthDeg;
	bool bUseSolarArcOverride = ActiveAtmos.bUseCustomSolarArc;
	if (bSolarDriftActive)
	{
		const TourLookDev::FTourAtmosphereRecipe BaseAnchor = ActiveAtmos.bUseCustomSolarArc
			? FTourLookDev::BuildAtmosphereRecipeForSolarArc(
				CircuitId, ActiveAtmos.SolarElevationDeg, ActiveAtmos.SolarAzimuthDeg, Phase.FromState, bCloudsVisible)
			: FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, ActiveAtmos.TimeOfDay, Phase.FromState, bCloudsVisible);
		const float StartElev = ActiveAtmos.bUseCustomSolarArc ? ActiveAtmos.SolarElevationDeg : FMath::Abs(BaseAnchor.SunPitchDeg);
		const float StartAz = ActiveAtmos.bUseCustomSolarArc ? ActiveAtmos.SolarAzimuthDeg : BaseAnchor.SunYawDeg;
		TourAtmosphere::EvaluateSolarArcDrift(
			StartElev, StartAz, SolarDriftElapsedS, SolarDriftDegPerMin,
			EffectiveSolarElevDeg, EffectiveSolarAzDeg);
		bUseSolarArcOverride = true;
	}

	// Interpolate atmosphere recipe continuously during dynamic weather transitions
	// (respecting custom solar arc overrides or opt-in race solar-arc drift if active).
	const TourLookDev::FTourAtmosphereRecipe RecipeA = bUseSolarArcOverride
		? FTourLookDev::BuildAtmosphereRecipeForSolarArc(
			CircuitId, EffectiveSolarElevDeg, EffectiveSolarAzDeg, Phase.FromState, bCloudsVisible)
		: FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, ActiveAtmos.TimeOfDay, Phase.FromState, bCloudsVisible);
	const TourLookDev::FTourAtmosphereRecipe RecipeB = bUseSolarArcOverride
		? FTourLookDev::BuildAtmosphereRecipeForSolarArc(
			CircuitId, EffectiveSolarElevDeg, EffectiveSolarAzDeg, Phase.ToState, bCloudsVisible)
		: FTourLookDev::BuildAtmosphereRecipeForState(CircuitId, ActiveAtmos.TimeOfDay, Phase.ToState, bCloudsVisible);
	const TourLookDev::FTourAtmosphereRecipe LiveRecipe =
		FTourLookDev::LerpAtmosphereRecipe(RecipeA, RecipeB, Phase.BlendAlpha);

	// Item 458 M8: Subtle distant in-cloud sheet lightning & delayed distant thunder (25-45 s in HeavyRain, default ON).
	const bool bLightningSettingOn = PrimaryDriver ? PrimaryDriver->Settings.bStormLightning : true;
	const bool bLightningEnabled = bLightningSettingOn && IsStormLightningCVarEnabled() && !bRenderStabilityActive;
	FStormLightningEval LightningEval = EvaluateStormLightning(
		VisualState.WeatherTimeS, VisualState.RainIntensity, bLightningEnabled, bInShowroom || bInCircuitShowcase, Seed);
#if WITH_DEV_AUTOMATION_TESTS
	if (bVisualProofForceLightning && !bInShowroom && VisualState.RainIntensity >= LightningMinRainThreshold)
	{
		LightningEval.FlashAlpha = 0.88f;
	}
#endif
	VisualState.LightningFlashAlpha = LightningEval.FlashAlpha;
	VisualState.ThunderEventId = LightningEval.ThunderEventId;
	VisualState.ThunderIntensity = LightningEval.ThunderIntensity;
	VisualState.ThunderPan = LightningEval.ThunderPan;

	VisualState.AmbientTempC = LiveRecipe.AmbientTempC;
	VisualState.TrackTempC = LiveRecipe.TrackTempC;
	VisualState.LiveOnTrackBloomIntensity = LiveRecipe.OnTrackBloomIntensity;
	VisualState.SunAndSkyTint = ComputeSunAndSkyTint(LiveRecipe, VisualState.RainIntensity);
	if (VisualState.LightningFlashAlpha > 1.e-4f)
	{
		VisualState.SunAndSkyTint = FMath::Lerp(
			VisualState.SunAndSkyTint,
			FLinearColor(0.76f, 0.86f, 1.00f, VisualState.SunAndSkyTint.A),
			VisualState.LightningFlashAlpha * 0.35f);
	}
	VisualState.WetSprayBrightScale = FMath::Lerp(1.0f, WetSprayRainBrightScale, VisualState.RainIntensity);

	const TourSettings::EQualityPreset ActiveQuality = PrimaryDriver
		? PrimaryDriver->Settings.Quality
		: TourSettings::EQualityPreset::Epic;
	const bool bWantRainVolFog = !bInCircuitShowcase && !bTopDownShowcase
		&& FTourLookDev::ShouldEnableRainVolumetricFog(Phase.CurrentState, bInShowroom, ActiveQuality);
	VisualState.bRainVolumetricFogActive = bWantRainVolFog;

	// Perf 2.2 Wave 2.2A (A2): Cache Fog/Sun/SkyLight components once per world/track so steady-state
	// ticks never execute whole-world TActorIterator<AActor> scans in ApplyRainVolumetricFog / Lightning.
	if (!CachedHeightFog.IsValid() || !CachedSunLight.IsValid() || !CachedSkyLight.IsValid())
	{
		if (Track)
		{
			if (!CachedHeightFog.IsValid()) CachedHeightFog = Track->FindComponentByClass<UExponentialHeightFogComponent>();
			if (!CachedSunLight.IsValid())  CachedSunLight  = Track->FindComponentByClass<UDirectionalLightComponent>();
			if (!CachedSkyLight.IsValid())  CachedSkyLight  = Track->FindComponentByClass<USkyLightComponent>();
		}
		if (!CachedHeightFog.IsValid() || !CachedSunLight.IsValid() || !CachedSkyLight.IsValid())
		{
			for (TActorIterator<AActor> It(World); It; ++It)
			{
				AActor* Actor = *It;
				if (!Actor) continue;
				if (!CachedHeightFog.IsValid()) CachedHeightFog = Actor->FindComponentByClass<UExponentialHeightFogComponent>();
				if (!CachedSunLight.IsValid())  CachedSunLight  = Actor->FindComponentByClass<UDirectionalLightComponent>();
				if (!CachedSkyLight.IsValid())  CachedSkyLight  = Actor->FindComponentByClass<USkyLightComponent>();
				if (CachedHeightFog.IsValid() && CachedSunLight.IsValid() && CachedSkyLight.IsValid()) break;
			}
		}
	}

	// Visuals 3.0 Wave 1 + Visuals 3.2B: Smooth dynamic atmosphere lerping & opt-in solar-arc drift
	// with hitch-free UE 5.9 time-sliced SkyLight capture (frozen cleanly during RenderStability).
	const bool bNeedSolarDriftApply = bSolarDriftActive && SafeDt > 0.0f
		&& (LastAppliedSolarDriftElevDeg < -100.0f || FMath::Abs(EffectiveSolarElevDeg - LastAppliedSolarDriftElevDeg) >= 0.15f);
	if ((VisualState.bDynamicActive || bNeedSolarDriftApply) && !bInShowroom && !bInCircuitShowcase && SafeDt > 0.0f)
	{
		if (bNeedSolarDriftApply)
		{
			LastAppliedSolarDriftElevDeg = EffectiveSolarElevDeg;
		}
		const bool bUseTimeSliced = !bRenderStabilityActive;
		const bool bDoRecapture = !bUseTimeSliced && ShouldRecaptureSkyThrottled(
			VisualState.CloudCoverage, LastCapturedCloudCoverage, ElapsedSinceSkyRecaptureS);
		if (bDoRecapture)
		{
			LastCapturedCloudCoverage = VisualState.CloudCoverage;
			ElapsedSinceSkyRecaptureS = 0.0f;
			++SkyRecaptureCount;
		}
		TourLookDev::FAtmosphereComponents CachedComps;
		CachedComps.Sun = CachedSunLight.Get();
		CachedComps.SkyLight = CachedSkyLight.Get();
		CachedComps.Fog = CachedHeightFog.Get();
		FTourLookDev::ApplyAtmosphereRecipeLive(
			World, CircuitId, LiveRecipe, bCloudsVisible,
			bDoRecapture, /*bInShowroom=*/false, Phase.CurrentState, CachedComps, ActiveQuality, bUseTimeSliced);
	}
	else
	{
		// Enforce M4 rain-only cropped VolumetricFog gate even on static presets / Showroom / Quality switches.
		FTourLookDev::ApplyRainVolumetricFog(
			World, CachedHeightFog.Get(), CachedSunLight.Get(), Phase.CurrentState,
			bInShowroom || bInCircuitShowcase || bTopDownShowcase, ActiveQuality);
	}

	// Apply subtle distant in-cloud sheet lightning modulation strictly while a flash is active or
	// on the first frame it ends (zero per-frame HeavyRain overhead between flashes).
	const bool bFlashNow = !bInShowroom && (VisualState.LightningFlashAlpha > 1.e-4f);
	if (bFlashNow || bWasStormLightningActive)
	{
		FTourLookDev::ApplyStormLightningFlash(
			World, LiveRecipe, bFlashNow ? VisualState.LightningFlashAlpha : 0.0f,
			bCloudsVisible, bInShowroom, CachedSkyLight.Get());
		bWasStormLightningActive = bFlashNow;
	}

	// Step 20 Hz track wetness PDE when on track and not paused.
	if (!bInShowroom && !bPaused && Track)
	{
		StepTrackWetnessFromCars(Track, PrimaryDriver, Drivers, SafeDt);
	}

	// Pull live mean wetness & puddle level from ATourTrack's wetness sim (fallback to phase targets).
	if (Track && Track->GetWetnessSim() && Track->GetWetnessSim()->IsWetActive())
	{
		const TourWetness::FTourTrackWetnessSim* Sim = Track->GetWetnessSim();
		VisualState.GlobalWetness = bInShowroom ? 0.0f : FMath::Clamp(Sim->GetMeanSurfaceWetness(), 0.0f, 1.0f);
		VisualState.GlobalPuddleLevel = bInShowroom ? 0.0f : FMath::Clamp(Sim->GetPeakWaterDepthMm() / PuddleLevelNormDepthMm, 0.0f, 1.0f);
	}
	else
	{
		VisualState.GlobalWetness = bInShowroom ? 0.0f : Phase.TargetWetness;
		VisualState.GlobalPuddleLevel = bInShowroom ? 0.0f : Phase.TargetPuddleLevel;
	}

	// P1.3-A1: Runtime hysteresis gate for r.AnisotropicMaterials (> 0.015 on, <= 0.005 or Showroom off).
	UpdateAnisotropicMaterialsGate(VisualState.GlobalWetness, bInShowroom);

	// Update vehicle lighting flags (FIA 4 Hz rain light & ToD-aware headlight boost).
	ComputeVehicleLightingFlags(
		Phase.CurrentState,
		VisualState.RainIntensity,
		VisualState.GlobalWetness,
		bInShowroom,
		VisualState.RainLightActive,
		VisualState.HeadlightBoost,
		ActiveAtmos.TimeOfDay);

	// Query active camera location, rotation, FOV, and world velocity for GPU toroidal rain, M6 squalls/splashes & rain lens PP.
	FVector CamPosCm = FVector::ZeroVector;
	FRotator CamRot = FRotator::ZeroRotator;
	float CamFovDeg = bHasCameraNotify ? LastCamFovDeg : DefaultHorizontalFovDeg;
	if (const APlayerController* PC = World->GetFirstPlayerController())
	{
		if (PC->PlayerCameraManager)
		{
			CamPosCm = PC->PlayerCameraManager->GetCameraLocation();
			CamRot = PC->PlayerCameraManager->GetCameraRotation();
			if (!bHasCameraNotify)
			{
				CamFovDeg = FMath::Clamp(PC->PlayerCameraManager->GetFOVAngle(), MinFallbackFovDeg, MaxFallbackFovDeg);
			}
		}
	}
	if (bHasPrevCamPos && !bCamCameraCut && SafeDt > MinValidCamDtS)
	{
		const FVector DeltaM = (CamPosCm - PrevCamPosCm) * CmToMetersScale;
		const FVector VelMps = DeltaM / double(SafeDt);
		// Reject teleport/cut spikes (> 120 m/s = 432 km/h) so rain streaks never glitch on cuts.
		if (VelMps.SizeSquared() < MaxValidCamVelMps * MaxValidCamVelMps)
		{
			VisualState.CamWorldVelMps = FVector3f(VelMps);
		}
		else
		{
			VisualState.CamWorldVelMps = FVector3f::ZeroVector;
		}
	}
	else if (bCamCameraCut)
	{
		VisualState.CamWorldVelMps = FVector3f::ZeroVector;
	}
	PrevCamPosCm = CamPosCm;
	bHasPrevCamPos = true;
	bCamCameraCut = false;
	VisualState.CameraFovScale = ComputeCameraFovScale(CamFovDeg);

	// Route B-v3: Asymmetric fast-attack (0.18 s) / slow-decay (1.40 s) wake-corridor spray burst envelope
	// sampling actual lead-car speed, per-wheel spray & local wetness/puddle exposure (0 in dry/Showroom/Stability).
	const ATourDriver* FocusCar = PrimaryDriver ? PrimaryDriver->GetFocusedCar() : (Drivers.Num() > 0 ? Drivers[0] : nullptr);
	float RawDraftSpray = 0.0f;
	if (FocusCar && !bInMenu && !bInShowroom && !bRenderStabilityActive && VisualState.GlobalWetness > DraftSprayMinWetness && Drivers.Num() > 1)
	{
		const FVector FocusPos = FocusCar->GetActorLocation();
		const FVector FocusFwd = FocusCar->GetActorForwardVector().GetSafeNormal(1e-4, FVector::ForwardVector);
		const FVector FocusRight = FocusCar->GetActorRightVector().GetSafeNormal(1e-4, FVector::RightVector);
		for (const ATourDriver* Other : Drivers)
		{
			if (!IsValid(Other) || Other == FocusCar) continue;
			const FVector ToOther = Other->GetActorLocation() - FocusPos;
			const double DistCm = ToOther.Size();
			if (DistCm > DraftSprayMinDistCm && DistCm < 3200.0)
			{
				const double AheadCm = FVector::DotProduct(ToOther, FocusFwd);
				const double LatCm = FMath::Abs(FVector::DotProduct(ToOther, FocusRight));
				// Real wake corridor expands gently behind lead car (~1.6 m at bumper -> ~3.4 m at 30 m)
				const double CorridorHalfW = 165.0 + FMath::Clamp(AheadCm / 3000.0, 0.0, 1.0) * 180.0;
				if (AheadCm > DraftSprayMinDistCm && LatCm < CorridorHalfW)
				{
					const float LeadSpeedMps = FMath::Clamp(float(FMath::Abs(Other->Speed)) * (1.0f / 3.6f), 0.0f, 100.0f);
					const float SpeedFactor = FMath::Clamp((LeadSpeedMps - 10.0f) / 34.0f, 0.0f, 1.0f);
					float RearWheelSpray = 0.0f;
					for (int32 C = 2; C < 4; ++C)
					{
						const TourSlip::FWheelSlipVfxAudioState& W = Other->WheelSlipState[C];
						if (W.bSupported != 0)
						{
							const float WSp = (W.SurfaceKind == TourSlip::ESurfaceKind::WetAsphalt)
								? FMath::Max(0.55f, W.WetSprayIntensity) : W.WetSprayIntensity;
							RearWheelSpray = FMath::Max(RearWheelSpray, WSp);
						}
					}
					const float WakeWetDrive = FMath::Max(VisualState.GlobalWetness * (0.65f + 0.55f * VisualState.GlobalPuddleLevel), RearWheelSpray);
					const float LongProx = 1.0f - FMath::Clamp(float((AheadCm - 450.0) / 2600.0), 0.0f, 1.0f);
					const float LatCenter = 1.0f - FMath::SmoothStep(float(CorridorHalfW * 0.45), float(CorridorHalfW), float(LatCm));
					RawDraftSpray = FMath::Max(RawDraftSpray, FMath::Clamp(LongProx * LatCenter * SpeedFactor * WakeWetDrive * 1.35f, 0.0f, 1.0f));
				}
			}
		}
	}
	if (bInShowroom || bRenderStabilityActive || VisualState.GlobalWetness <= DraftSprayMinWetness)
	{
		SmoothedDraftSpray = 0.0f;
	}
	else if (SafeDt > 0.0f)
	{
		const float TauS = (RawDraftSpray > SmoothedDraftSpray) ? 0.18f : 1.40f;
		const float Alpha = 1.0f - FMath::Exp(-SafeDt / TauS);
		SmoothedDraftSpray = FMath::Lerp(SmoothedDraftSpray, RawDraftSpray, Alpha);
	}
	VisualState.DraftSprayExposure = FMath::Clamp(SmoothedDraftSpray, 0.0f, 1.0f);

	// Item 446 Q3: Sync real live PDE water depth & wetness onto PrimaryDriver->Instruments.Weather for
	// BOTH static rain (LightRain / HeavyRain) and dynamic weather so HUD never shows stale hardcoded 2.6 mm.
	if (PrimaryDriver && !bInShowroom && (VisualState.bDynamicActive || VisualState.GlobalWetness > 0.01f
		|| VisualState.RainIntensity > 0.005f || (Track && Track->GetWetnessSim() && Track->GetWetnessSim()->IsWetActive())))
	{
		FTourWeatherRuntimeTelemetry& Wx = PrimaryDriver->Instruments.Weather;
		Wx.SelectedPreset = VisualState.Preset;
		Wx.CurrentState = VisualState.CurrentState;
		Wx.ForecastState = VisualState.ForecastState;
		Wx.Trend = VisualState.Trend;
		Wx.RainIntensity = VisualState.RainIntensity;
		Wx.TrackWetness = VisualState.GlobalWetness;
		Wx.WaterDepthMm = (Track && Track->GetWetnessSim() && Track->GetWetnessSim()->IsWetActive())
			? Track->GetWetnessSim()->GetMeanWaterDepthMm()
			: (VisualState.GlobalPuddleLevel * FallbackMeanWaterDepthFromPuddleMm);
		Wx.AmbientTempC = VisualState.AmbientTempC;
		Wx.TrackTempC = VisualState.TrackTempC;
		Wx.bDynamicActive = VisualState.bDynamicActive;
		const ETourTrackWetnessTier Tier = TourAtmosphere::ClassifyTrackWetness(Wx.TrackWetness, Wx.WaterDepthMm);
		Wx.bCompoundMismatch =
			(Wx.ActiveCompound == ETourTireCompound::Slick && (Tier == ETourTrackWetnessTier::Wet || Tier == ETourTrackWetnessTier::Soaked))
			|| (Wx.ActiveCompound == ETourTireCompound::Wet && Tier == ETourTrackWetnessTier::Dry);
		Wx.bValid = true;
	}

	// Visuals 3.0 Wave 4: Populate shared MPC_TourWeather headlight forward-scatter cone for
	// shadowed volumetric wet spray, tyre smoke, and Niagara rain catchlights (0 in Showroom/Clear midday).
	if (FocusCar && !bInShowroom && VisualState.HeadlightBoost > 1.05f)
	{
		const FVector FocusPos = FocusCar->GetActorLocation();
		const FVector Fwd = FocusCar->GetActorForwardVector().GetSafeNormal(1e-4, FVector::ForwardVector);
		const FVector HeadPos = FocusPos + Fwd * 215.0 + FVector(0.0, 0.0, 14.0);
		const bool bWetOrRain = (VisualState.RainIntensity > 0.05f || VisualState.GlobalWetness > 0.10f);
		const float ScatterStrength = bWetOrRain
			? FMath::Lerp(0.55f, TourCameraOptics::HeadlightScatterRainPeakScale,
				FMath::Clamp((VisualState.HeadlightBoost - 1.05f) / 1.55f, 0.0f, 1.0f))
			: TourCameraOptics::HeadlightScatterDuskDryScale;
		VisualState.FocusHeadlightPosParam = FLinearColor(
			float(HeadPos.X), float(HeadPos.Y), float(HeadPos.Z), ScatterStrength);
		VisualState.FocusHeadlightDirParam = FLinearColor(
			float(Fwd.X), float(Fwd.Y), float(Fwd.Z), TourCameraOptics::HeadlightBeamRangeCm);
	}
	else
	{
		VisualState.FocusHeadlightPosParam = FLinearColor(0.0f, 0.0f, -50000.0f, 0.0f);
		VisualState.FocusHeadlightDirParam = FLinearColor(1.0f, 0.0f, 0.0f, TourCameraOptics::HeadlightBeamRangeCm);
	}

	// Push all frozen + Wave 4 MPC_TourWeather parameters.
	PushMpcParameters(World, VisualState);

	// Item 485 Q4 Ultra: Push moving-car tire-over-puddle V-wake diffusion wave parameters to bound wet road MIDs
	// (strictly bypassed with 0 parameter writes when Clear / dry / Showroom / idle -> +0.00 ms).
	if (!bInShowroom && !bRenderStabilityActive && VisualState.GlobalWetness > 0.02f && !BoundWetRoadMIDs.IsEmpty())
	{
		TArray<FTireWakeCarSample, TInlineAllocator<MaxCachedVehicles>> WakeSamples;
		for (int32 CarIdx = 0; CarIdx < Drivers.Num(); ++CarIdx)
		{
			const ATourDriver* D = Drivers[CarIdx];
			if (!IsValid(D)) continue;
			const FVector Loc = D->GetActorLocation();
			const FVector Fwd = D->GetActorForwardVector();
			const FVector2D CurPos2D(Loc.X, Loc.Y);
			const FVector2D Fwd2D = FVector2D(Fwd.X, Fwd.Y).GetSafeNormal(1e-4);
			const FVector2D SafeFwd2D = Fwd2D.IsNearlyZero() ? FVector2D(1.0, 0.0) : Fwd2D;

			// Route B: Maintain exact 4-knot world-space driven polyline ring buffer (P0=CurPos, P1..P3 ~6m apart)
			FCarWakePolylineHistory* Hist = nullptr;
			const uint32 Uid = D->GetUniqueID();
			for (FCarWakePolylineHistory& H : WakePolylines)
			{
				if (H.bValid && H.CarUniqueId == Uid) { Hist = &H; break; }
			}
			if (!Hist)
			{
				for (FCarWakePolylineHistory& H : WakePolylines)
				{
					if (!H.bValid) { Hist = &H; break; }
				}
				if (!Hist && CarIdx < MaxCachedVehicles) { Hist = &WakePolylines[CarIdx]; }
			}
			if (Hist)
			{
				const bool bNeedInit = !Hist->bValid || Hist->CarUniqueId != Uid
					|| FVector2D::DistSquared(CurPos2D, Hist->Knot1Cm) > FMath::Square(FCarWakePolylineHistory::TeleportResetCm);
				if (bNeedInit)
				{
					Hist->bValid = true;
					Hist->CarUniqueId = Uid;
					Hist->Knot1Cm = CurPos2D - SafeFwd2D * FCarWakePolylineHistory::KnotSpacingCm;
					Hist->Knot2Cm = CurPos2D - SafeFwd2D * (FCarWakePolylineHistory::KnotSpacingCm * 2.0);
					Hist->Knot3Cm = CurPos2D - SafeFwd2D * (FCarWakePolylineHistory::KnotSpacingCm * 3.0);
				}
				else if (FVector2D::DistSquared(CurPos2D, Hist->Knot1Cm) >= FMath::Square(FCarWakePolylineHistory::KnotSpacingCm))
				{
					Hist->Knot3Cm = Hist->Knot2Cm;
					Hist->Knot2Cm = Hist->Knot1Cm;
					Hist->Knot1Cm = CurPos2D;
				}
			}

			FTireWakeCarSample Sample;
			Sample.PosCm = CurPos2D;
			Sample.Fwd2D = SafeFwd2D;
			Sample.SpeedMps = FMath::Clamp(float(D->Speed) * (1.0f / 3.6f), 0.0f, 120.0f);
			Sample.HalfTrackM = TireWakeDefaultHalfTrackM;
			Sample.AxleOffsetM = TireWakeDefaultAxleOffsetM;
			Sample.bIsFocus = (D == FocusCar);
			if (Hist && Hist->bValid)
			{
				Sample.TrailKnot1Cm = Hist->Knot1Cm;
				Sample.TrailKnot2Cm = Hist->Knot2Cm;
				Sample.TrailKnot3Cm = Hist->Knot3Cm;
				Sample.bHasTrail = true;
			}
			WakeSamples.Add(Sample);
		}
		const FTireWakeShaderParams WakeParams = BuildTireWakeShaderParams(
			MakeArrayView(WakeSamples),
			FVector2D(CamPosCm.X, CamPosCm.Y),
			VisualState.GlobalWetness,
			bInShowroom);
		PushTireWakeParameters(WakeParams);
	}
	else if (bTireWakeParamsActive)
	{
		PushTireWakeParameters(FTireWakeShaderParams{});
	}

	// Item 484 Q3 Ultra + Visuals 2.2B Wave 2: Drive UE 5.9 GPU Niagara particle rain (20,000 Ultra particles,
	// including 3,600 FarStormCurtain particles, aero wake deflection, SceneDepth collision + 1,600+ GPU
	// micro-splashes). Legacy retired SquallMesh/SplashMistMesh components have been completely removed.
	const bool bWantRainVolume = (VisualState.RainIntensity > RainVolumeActiveThreshold) && !bInShowroom && !bTopDownShowcase;
	if (bWantRainVolume)
	{
		if (ATourRainVolumeActor* Rain = EnsureRainVolume())
		{
			const bool bHasFocus = IsValid(FocusCar);
			const FVector FocusPos = bHasFocus ? FocusCar->GetActorLocation() : CamPosCm;
			const FRotator FocusRot = bHasFocus ? FocusCar->GetActorRotation() : CamRot;
			float GroundZCm = bHasFocus ? float(FocusPos.Z - 46.0) : float(CamPosCm.Z - 140.0);
			if (bHasFocus && FocusCar->WheelSlipState[2].bSupported != 0)
			{
				GroundZCm = FocusCar->WheelSlipState[2].ContactPointCm.Z;
			}
			const float HeadEnable = (bHasFocus && VisualState.HeadlightBoost > 1.05f) ? 1.0f : 0.0f;

			// Populate Niagara GPU frame parameters (camera, wind, headlight cone, aero wake & bridge shelter).
			FRainNiagaraFrameParams NParams;
			NParams.CamPosCm = CamPosCm;
			NParams.CamRot = CamRot;
			NParams.CamVelCmS = VisualState.CamWorldVelMps * 100.0f;
			NParams.CameraFovScale = VisualState.CameraFovScale;
			NParams.RainIntensity = VisualState.RainIntensity;
			NParams.WindVelCmS = VisualState.WindVelocityMps * 100.0f;
			NParams.SunAndSkyTint = VisualState.SunAndSkyTint;
			NParams.GroundZCm = GroundZCm;
			NParams.HeadlightBoost = (HeadEnable > 0.01f) ? VisualState.HeadlightBoost : 1.0f;
			NParams.SpawnRates = ComputeRainNiagaraSpawnRates(
				VisualState.RainIntensity, ActiveQuality, bInShowroom, bInCircuitShowcase, bTopDownShowcase, bRenderStabilityActive);

			if (bHasFocus)
			{
				const FVector Fwd = FocusCar->GetActorForwardVector().GetSafeNormal(1e-4, FVector::ForwardVector);
				const FVector Right = FocusCar->GetActorRightVector().GetSafeNormal(1e-4, FVector::RightVector);
				const float SpeedCmS = FMath::Clamp(float(FocusCar->Speed) * (100.0f / 3.6f), 0.0f, 12000.0f);
				NParams.HeadlightPosCm = FocusPos + Fwd * 215.0 + FVector(0.0, 0.0, 14.0);
				NParams.HeadlightDir = Fwd;
				NParams.FocusCarPosCm = FocusPos;
				NParams.FocusCarVelCmS = FVector3f(Fwd * double(SpeedCmS));
				NParams.FocusCarFwd = Fwd;
				NParams.FocusCarRight = Right;

				// Gather up to 2 nearest rivals within 28 m for multi-car Option C Ultra aero wake deflection.
				double BestD0 = double(AeroWakeMaxRivalDistCm);
				double BestD1 = double(AeroWakeMaxRivalDistCm);
				const ATourDriver* Rival0 = nullptr;
				const ATourDriver* Rival1 = nullptr;
				for (const ATourDriver* Other : Drivers)
				{
					if (!IsValid(Other) || Other == FocusCar) continue;
					const double DistCm = FVector::Dist(Other->GetActorLocation(), FocusPos);
					if (DistCm < BestD0)
					{
						BestD1 = BestD0; Rival1 = Rival0;
						BestD0 = DistCm; Rival0 = Other;
					}
					else if (DistCm < BestD1)
					{
						BestD1 = DistCm; Rival1 = Other;
					}
				}
				if (Rival0)
				{
					const FVector RFwd = Rival0->GetActorForwardVector().GetSafeNormal(1e-4, FVector::ForwardVector);
					const float RSpdCmS = FMath::Clamp(float(Rival0->Speed) * (100.0f / 3.6f), 0.0f, 12000.0f);
					NParams.Rival0PosCm = Rival0->GetActorLocation();
					NParams.Rival0VelCmS = FVector3f(RFwd * double(RSpdCmS));
					NParams.Rival0Fwd = RFwd;
				}
				if (Rival1)
				{
					const FVector RFwd = Rival1->GetActorForwardVector().GetSafeNormal(1e-4, FVector::ForwardVector);
					const float RSpdCmS = FMath::Clamp(float(Rival1->Speed) * (100.0f / 3.6f), 0.0f, 12000.0f);
					NParams.Rival1PosCm = Rival1->GetActorLocation();
					NParams.Rival1VelCmS = FVector3f(RFwd * double(RSpdCmS));
					NParams.Rival1Fwd = RFwd;
				}
			}

			// Feed nearest overhead bridge deck shelter AABB (Suzuka Crossover / Monza Sopraelevata)
			// so zero particles spawn beneath a dry bridge underpass.
			if (Track)
			{
				const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Track->GetSurvey();
				bool bFoundShelter = false;
				if (Survey->Crossover.bActive && Survey->Crossover.AabbCm.bIsValid)
				{
					const FVector2D Mid2D = Survey->Crossover.AabbCm.GetCenter();
					if (FVector2D::Distance(Mid2D, FVector2D(CamPosCm.X, CamPosCm.Y)) <= double(ShelterSearchRadiusCm))
					{
						const double SoffitZ = Survey->Crossover.OverpassSoffitZCm;
						const double FloorZ = SoffitZ - Survey->Crossover.BridgeSoffitClearanceCm - 250.0;
						NParams.ShelterMinCm = FVector(Survey->Crossover.AabbCm.Min.X, Survey->Crossover.AabbCm.Min.Y, FloorZ);
						NParams.ShelterMaxCm = FVector(Survey->Crossover.AabbCm.Max.X, Survey->Crossover.AabbCm.Max.Y, SoffitZ + 25.0);
						bFoundShelter = true;
					}
				}
				if (!bFoundShelter)
				{
					double BestShelterDist = double(ShelterSearchRadiusCm);
					for (const TourCircuit::FOverheadStructureZone& Zone : Survey->OverheadStructures)
					{
						if (!Zone.AabbCm.IsValid) continue;
						const double D = FVector::Dist2D(Zone.AabbCm.GetCenter(), CamPosCm);
						if (D < BestShelterDist)
						{
							BestShelterDist = D;
							NParams.ShelterMinCm = FVector(Zone.AabbCm.Min.X, Zone.AabbCm.Min.Y, Zone.SoffitZCm - 900.0);
							NParams.ShelterMaxCm = FVector(Zone.AabbCm.Max.X, Zone.AabbCm.Max.Y, Zone.SoffitZCm + 25.0);
						}
					}
				}
			}

			Rain->UpdateNiagaraRain(NParams, true);
			Rain->UpdateFrameEffects(
				CamPosCm, CamRot, GroundZCm, FocusPos, FocusRot, bHasFocus, HeadEnable,
				VisualState.RainIntensity, VisualState.WeatherTimeS,
				true);
		}
	}
	else if (IsValid(RainVolume))
	{
		RainVolume->SetRainVisible(false);
	}

	// Route B: Drive 1-DC 3-shell velocity-aligned conical parallax rain continuum outdoors in rain
	// (strictly hidden in Clear, Showroom, TopDown, CircuitShowcase, and RenderStability).
	const bool bWantSquallRing = bWantRainVolume && !bInCircuitShowcase && !bRenderStabilityActive && (VisualState.RainIntensity > 0.06f);
	if (bWantSquallRing)
	{
		if (ATourStormSquallRingActor* Ring = EnsureStormSquallRing())
		{
			Ring->UpdateRing(CamPosCm, VisualState.RainIntensity, true, VisualState.WindVelocityMps, VisualState.CamWorldVelMps);
		}
	}
	else if (IsValid(StormSquallRing))
	{
		StormSquallRing->UpdateRing(CamPosCm, 0.0f, false);
	}

	// Update context-aware M_PP_RainLens post-process material weight on active camera.
	float BlendWeight = 0.0f;
	float LensWeight = 0.0f;
	float ClearRadius = HoodClearRadius;
	ComputeRainLensBlend(
		VisualState.RainIntensity,
		VisualState.DraftSprayExposure,
		bInShowroom,
		bInCircuitShowcase,
		bRenderStabilityActive,
		bCamIsHoodView,
		bCamIsTvBroadcast,
		bCamTvNearLowRig,
		BlendWeight,
		LensWeight,
		ClearRadius);
	VisualState.LensPPWeight = BlendWeight * LensWeight;
	VisualState.LensClearRadius = ClearRadius;

	if (PrimaryDriver)
	{
		UCameraComponent* DriverCam = CachedDriverCamera.Get();
		if (!IsValid(DriverCam) || DriverCam->GetOwner() != PrimaryDriver)
		{
			DriverCam = PrimaryDriver->FindComponentByClass<UCameraComponent>();
			CachedDriverCamera = DriverCam;
		}
		if (DriverCam)
		{
			// Visuals 2.2B Wave 1: Drive live camera post-process interpolation during Dynamic /
			// DryToRain / RainToDry transitions (dirty-gated at |dBlendAlpha| >= 0.015, preserving RainLensMID).
			if (VisualState.bDynamicActive && !bInShowroom && !bInCircuitShowcase)
			{
				UpdateDynamicPostProcessIfDirty(
					DriverCam,
					TourLookDev::EPostProcessContext::OnTrack,
					LiveRecipe,
					Phase,
					ActiveAtmos.TimeOfDay,
					CircuitId,
					bCloudsVisible);
			}
			// Route B-v3: Pre-load M_PP_RainLens once on wet outdoor races so first slipstream wake burst
			// in LightRain never hits a 1-frame async LoadObject DefaultPostProcessMaterial border flash.
			if (!RainLensMID && !bInMenu && !bInShowroom && !bInCircuitShowcase && !bRenderStabilityActive
				&& VisualState.GlobalWetness > DraftSprayMinWetness)
			{
				if (UMaterialInterface* PreloadMat = LoadObject<UMaterialInterface>(nullptr, RainLensMatPath))
				{
					PreloadMat->EnsureIsComplete();
					RainLensMID = UMaterialInstanceDynamic::Create(PreloadMat, this);
					AppliedRainLensWeight = -1.f;
					AppliedRainLensClearRadius = -1.f;
					AppliedRainLensDraftSpray = -1.f;
					AppliedRainLensBlendWeight = -1.f;
					AppliedRainLensOnboardMode = 0.0f;
				}
			}
			EnsureRainLensOnCamera(DriverCam, BlendWeight, LensWeight, ClearRadius, VisualState.DraftSprayExposure, bCamIsOnboardView);
		}
	}

	// Update per-car GT3 FIA 4 Hz rain light stagger, M2 CarSpeedMps, M4 volumetric headlights & crimson bounce lights.
	UpdateCarWeatherLighting(FocusCar, bWantRainVolFog);

#if WITH_DEV_AUTOMATION_TESTS
	TickVisualProofCapture(World, PrimaryDriver, Track, Drivers);
#endif
}

#if WITH_DEV_AUTOMATION_TESTS
void UTourWeatherSubsystem::TickVisualProofCapture(
	UWorld* World,
	ATourDriver* PrimaryDriver,
	ATourTrack* Track,
	const TArray<ATourDriver*, TInlineAllocator<TourWeather::Constants::MaxCachedVehicles>>& Drivers)
{
	if (!bVisualProofChecked)
	{
		bVisualProofChecked = true;
		FString DirArg;
		if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourRainVisualProof="), DirArg, false) && !DirArg.IsEmpty())
		{
			bVisualProofActive = true;
			VisualProofOutDir = FPaths::IsRelative(DirArg) ? (FPaths::ProjectDir() / DirArg) : DirArg;
			IFileManager::Get().MakeDirectory(*VisualProofOutDir, true);
			if (!FParse::Value(FCommandLine::Get(), TEXT("TourRainProofScenario="), VisualProofScenario, false)
				|| VisualProofScenario.IsEmpty())
			{
				VisualProofScenario = TEXT("heavyrain");
			}
			VisualProofStationM = -1.0;
			FParse::Value(FCommandLine::Get(), TEXT("TourRainProofStationM="), VisualProofStationM);
			bVisualProofPair = FParse::Param(FCommandLine::Get(), TEXT("TourRainProofPair"));
			bVisualProofForceLightning = FParse::Param(FCommandLine::Get(), TEXT("TourRainForceLightning"));
			bVisualProofForceBrake = FParse::Param(FCommandLine::Get(), TEXT("TourRainProofBrake"));
			bVisualProofForceIdle = FParse::Param(FCommandLine::Get(), TEXT("TourRainProofIdle"));
			bVisualProofWheelShot = FParse::Param(FCommandLine::Get(), TEXT("TourRainProofWheelShot"));
			bVisualProofTailShot = FParse::Param(FCommandLine::Get(), TEXT("TourRainProofTailShot"));
			bVisualProofWiperShot = FParse::Param(FCommandLine::Get(), TEXT("TourRainProofWiperShot"));
			VisualProofBrakeDiscC = -1.0f;
			FParse::Value(FCommandLine::Get(), TEXT("TourRainProofBrakeDiscC="), VisualProofBrakeDiscC);
			VisualProofCaptureFrameOverride = 0;
			FParse::Value(FCommandLine::Get(), TEXT("TourRainProofFrame="), VisualProofCaptureFrameOverride);
			VisualProofFrames = 0;
			bVisualProofShotTaken = false;
			bVisualProofSecondShotTaken = false;
			VisualProofFpsStartS = 0.0;
			VisualProofFpsFrames = 0;
		}
	}

	if (!bVisualProofActive || !World || !PrimaryDriver)
	{
		return;
	}

	++VisualProofFrames;

	if (bVisualProofForceBrake || bVisualProofForceIdle)
	{
		const float TargetBrake = bVisualProofForceBrake ? 1.0f : 0.0f;
		for (FCachedVehicleEntry& Entry : CachedVehicles)
		{
			if (ATourDriver* D = Entry.Driver.Get(); IsValid(D))
			{
				D->BrakeInput = TargetBrake;
			}
			if (ATourCarBody* Body = Entry.CarBody.Get(); IsValid(Body))
			{
				Body->SetBrakeIntensity(TargetBrake);
			}
		}
	}

	if (VisualProofBrakeDiscC >= 0.0f)
	{
		const float FrontC = VisualProofBrakeDiscC;
		const float RearC = FrontC * 0.80f;
		const float ProofTemps[4] = { FrontC, FrontC, RearC, RearC };
		for (FCachedVehicleEntry& Entry : CachedVehicles)
		{
			if (ATourCarBody* Body = Entry.CarBody.Get(); IsValid(Body))
			{
				Body->SetBrakeDiscTempsC(ProofTemps);
			}
		}
	}

	if ((bVisualProofWheelShot || bVisualProofTailShot || bVisualProofWiperShot) && VisualProofFrames >= 20)
	{
		const ATourDriver* FocusCar = PrimaryDriver ? PrimaryDriver->GetFocusedCar() : nullptr;
		ATourCarBody* FocusBody = nullptr;
		for (const FCachedVehicleEntry& Entry : CachedVehicles)
		{
			if (Entry.Driver.Get() == FocusCar)
			{
				FocusBody = Entry.CarBody.Get();
				break;
			}
		}
		if (IsValid(FocusBody))
		{
			const FTransform BodyXf = FocusBody->GetActorTransform();
			// Frame front-3/4 brake disc, rear-3/4 taillight/exhaust heat shimmer, or front-3/4 windscreen wiper sweep.
			const FVector LocalCamPos = bVisualProofWheelShot
				? FVector(215.0, -235.0, 22.0)
				: (bVisualProofWiperShot ? FVector(310.0, 145.0, 88.0) : FVector(-330.0, -75.0, 26.0));
			const FVector LocalTarget = bVisualProofWheelShot
				? FVector(95.0, -78.0, -14.0)
				: (bVisualProofWiperShot ? FVector(122.0, 0.0, 38.0) : FVector(-185.0, 0.0, 10.0));
			const float TargetFovDeg = bVisualProofWheelShot ? 38.0f : (bVisualProofWiperShot ? 36.0f : 42.0f);
			const FVector CamWorld = BodyXf.TransformPosition(LocalCamPos);
			const FVector LookWorld = BodyXf.TransformPosition(LocalTarget);
			const FRotator CamRot = (LookWorld - CamWorld).Rotation();

			if (!VisualProofCam.IsValid())
			{
				FActorSpawnParameters SP;
				SP.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
				if (ACameraActor* Cam = World->SpawnActor<ACameraActor>(CamWorld, CamRot, SP))
				{
					if (UCameraComponent* CamComp = Cam->GetCameraComponent())
					{
						CamComp->SetFieldOfView(TargetFovDeg);
						CamComp->bConstrainAspectRatio = false;
						if (const UCameraComponent* PawnCam = PrimaryDriver->FindComponentByClass<UCameraComponent>())
						{
							CamComp->PostProcessBlendWeight = PawnCam->PostProcessBlendWeight;
							CamComp->PostProcessSettings = PawnCam->PostProcessSettings;
							if (bVisualProofWiperShot || bVisualProofTailShot)
							{
								CamComp->PostProcessSettings.WeightedBlendables.Array.Reset();
							}
						}
					}
					if (APlayerController* PC = World->GetFirstPlayerController())
					{
						PC->SetViewTarget(Cam);
					}
					VisualProofCam = Cam;
				}
			}
			else
			{
				VisualProofCam->SetActorLocationAndRotation(CamWorld, CamRot);
			}
		}
	}

	// Scenario-specific deterministic setup on frame 20 once track/cars/shaders are spawned.
	if (VisualProofFrames == 20 && Track && Track->GetWetnessSim() && Track->GetWetnessSim()->IsInitialized())
	{
		TourWetness::FTourTrackWetnessSim* Sim = Track->GetWetnessSim();
		if (VisualProofScenario.Equals(TEXT("dryline"), ESearchCase::IgnoreCase)
			|| VisualProofScenario.Contains(TEXT("raintodry"), ESearchCase::IgnoreCase))
		{
			// Advance RainToDry clock past rainfall cessation (t = 165 s -> Cloudy breaking sky, 0 mm/h)
			// so outer puddles gleam brightly while the carved center racing line stays a crisp matte dry groove.
			VisualState.WeatherTimeS = 165.0f;
			TourWetness::FWeatherEnvState DryEnv;
			DryEnv.RainRateMmPerHr  = 0.0f;
			DryEnv.AmbientTempC     = 21.0f;
			DryEnv.DryTrackTempC    = 28.0f;
			DryEnv.WaterTempC       = 17.0f;
			DryEnv.RelativeHumidity = 0.58f;
			DryEnv.WindSpeedMps     = 2.8f;
			DryEnv.SolarIrradiance  = 0.80f;
			DryEnv.CloudCover       = 0.48f;
			DryEnv.bWetActive       = 1u;
			Sim->SeedRealisticRainWetness(0.94f, 1.85f, 0.55f, 0.65f, DryEnv);

			const double TrackLenM = Sim->GetTrackLengthM();
			const double HalfWM = Sim->GetNominalHalfWidthM();
			TArray<TourWetness::FWheelTrackPass> CarvePasses;
			CarvePasses.Reserve(32);
			constexpr int32 NumSweeps = 180;
			const double StepM = TrackLenM / double(NumSweeps);
			for (int32 Lap = 0; Lap < 8; ++Lap)
			{
				for (int32 Seg = 0; Seg < NumSweeps; ++Seg)
				{
					CarvePasses.Reset();
					const double S0 = double(Seg) * StepM;
					const double S1 = S0 + StepM;
					for (int32 Car = 0; Car < 8; ++Car)
					{
						// Tight racing-line corridor [-1.5 m, +1.5 m] flanked by flooded outer puddles.
						const double CarJitterM = (double(Car) - 3.5) * 0.16;
						for (int32 Side = 0; Side < 2; ++Side)
						{
							TourWetness::FWheelTrackPass P;
							P.CarId = uint64(Car + 1);
							P.PrevStationM = S0;
							P.CurStationM  = S1;
							P.PrevLateralM = CarJitterM + (Side == 0 ? -0.78 : 0.78);
							P.CurLateralM  = P.PrevLateralM;
							P.HalfWidthM   = HalfWM;
							P.SpeedMps     = 62.0;
							P.LoadN        = 4000.0;
							P.TireWidthM   = 0.36;
							P.TreadTempC   = 86.0;
							P.VoidFraction = 0.34f;
							P.TreadDepthMm = 6.5f;
							P.CompoundKind = 1u;
							P.bSupported   = 1u;
							CarvePasses.Add(P);
						}
					}
					Sim->StepFixed20Hz(DryEnv, CarvePasses);
				}
			}
			LastSteppedWetnessGen = Sim->GetGeneration();
		}
		else if (VisualProofScenario.Equals(TEXT("suzuka_bridge"), ESearchCase::IgnoreCase))
		{
			// Position camera & focus car looking directly at Suzuka's underpass bridge portal (Station ~2195 m)
			// so wet/puddled open approach (RainExposure=1) meets crisp dry asphalt under the Crossover deck (RainExposure=0).
			const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Track->GetSurvey();
			if (Survey->Crossover.bActive)
			{
				const double PortalStationCm = (Survey->Crossover.UnderpassStartM - 18.0) * 100.0;
				const FTransform PortalXf = Survey->TransformAtStationCm(PortalStationCm, 0.0, 55.0);
				PrimaryDriver->SetActorTransform(PortalXf, false, nullptr, ETeleportType::TeleportPhysics);
			}
		}

		// Optional deterministic station teleport (-TourRainProofStationM=<m>) positioning the focus car
		// and a pack of rivals around the chosen corner (e.g. Monza Lesmo / Ascari / Parabolica).
		if (VisualProofStationM >= 0.0)
		{
			const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Track->GetSurvey();
			const double TrackLenCm = Survey->LengthCm;
			const double FocusStCm = FMath::Fmod(VisualProofStationM * 100.0, TrackLenCm);
			const FTransform FocusXf = Survey->TransformAtStationCm(FocusStCm, 0.0, 52.0);
			PrimaryDriver->SetActorTransform(FocusXf, false, nullptr, ETeleportType::TeleportPhysics);
			int32 RivalIdx = 0;
			for (ATourDriver* D : Drivers)
			{
				if (!IsValid(D) || D == PrimaryDriver) continue;
				const double AheadM = 11.0 + double(RivalIdx) * 9.5;
				const double LatCm = ((RivalIdx % 2) == 0 ? -190.0 : 185.0);
				const double RivalStCm = FMath::Fmod(FocusStCm + AheadM * 100.0, TrackLenCm);
				const FTransform RivalXf = Survey->TransformAtStationCm(RivalStCm, LatCm, 52.0);
				D->SetActorTransform(RivalXf, false, nullptr, ETeleportType::TeleportPhysics);
				++RivalIdx;
			}
			// Pre-carve a realistic 2-car tire water-wake directly ahead of the focus car so puddles & straights
			// show authentic organic tire tracks even in static corner inspections.
			if (Sim->IsWetActive())
			{
				const double HalfWM = Survey->HalfWidthAtStationCm(FocusStCm) * 0.01;
				TArray<TourWetness::FWheelTrackPass> WakePasses;
				TourWetness::FWeatherEnvState CurEnv;
				CurEnv.RainRateMmPerHr = VisualState.RainRateMmPerHr;
				CurEnv.AmbientTempC = VisualState.AmbientTempC;
				CurEnv.DryTrackTempC = VisualState.TrackTempC;
				CurEnv.WaterTempC = VisualState.AmbientTempC - 3.0f;
				CurEnv.RelativeHumidity = 0.92f;
				CurEnv.WindSpeedMps = 2.5f;
				CurEnv.SolarIrradiance = 0.12f;
				CurEnv.CloudCover = VisualState.CloudCoverage;
				CurEnv.bWetActive = 1u;
				for (int32 CarPass = 0; CarPass < 3; ++CarPass)
				{
					WakePasses.Reset();
					for (double SideM : { -0.82, 0.82 })
					{
						TourWetness::FWheelTrackPass P;
						P.CarId = uint64(CarPass + 1);
						P.PrevStationM = FMath::Fmod(VisualProofStationM - 5.0 + Sim->GetTrackLengthM(), Sim->GetTrackLengthM());
						P.CurStationM  = FMath::Fmod(VisualProofStationM + 55.0, Sim->GetTrackLengthM());
						P.PrevLateralM = -1.90 + SideM;
						P.CurLateralM  = -1.90 + SideM;
						P.HalfWidthM   = HalfWM;
						P.SpeedMps     = 52.0;
						P.LoadN        = 3800.0;
						P.TireWidthM   = 0.34;
						P.TreadTempC   = 78.0;
						P.VoidFraction = 0.32f;
						P.TreadDepthMm = 6.5f;
						P.CompoundKind = 1u;
						P.bSupported   = 1u;
						WakePasses.Add(P);
					}
					Sim->StepFixed20Hz(CurEnv, WakePasses);
				}
				LastSteppedWetnessGen = Sim->GetGeneration();
			}
		}
	}

	const bool bShadersBusy = (GShaderCompilingManager && GShaderCompilingManager->IsCompiling());
	const int32 DefaultTargetFrame = VisualProofScenario.Equals(TEXT("showroom"), ESearchCase::IgnoreCase)
		? 70
		: (VisualProofScenario.Equals(TEXT("heavyrain"), ESearchCase::IgnoreCase) ? 140 : 110);
	const int32 TargetCaptureFrame = (VisualProofCaptureFrameOverride > 20) ? VisualProofCaptureFrameOverride : DefaultTargetFrame;

	// Measure steady-state wall FPS across the 60 frames leading into capture.
	if (!bShadersBusy && VisualProofFrames >= TargetCaptureFrame - 60 && VisualProofFrames < TargetCaptureFrame)
	{
		if (VisualProofFpsFrames == 0)
		{
			VisualProofFpsStartS = FPlatformTime::Seconds();
		}
		++VisualProofFpsFrames;
	}

	if (!bVisualProofShotTaken && !bShadersBusy && VisualProofFrames >= TargetCaptureFrame)
	{
		bVisualProofShotTaken = true;
		const double ElapsedS = FMath::Max(1.e-4, FPlatformTime::Seconds() - VisualProofFpsStartS);
		const double AvgFps = (VisualProofFpsFrames > 5) ? (double(VisualProofFpsFrames) / ElapsedS) : 0.0;
		const double AvgMs = (AvgFps > 0.1) ? (1000.0 / AvgFps) : 0.0;
		const FString FileName = FString::Printf(TEXT("%s.png"), *VisualProofScenario);
		const FString ShotPath = VisualProofOutDir / FileName;
		FScreenshotRequest::RequestScreenshot(ShotPath, false, false);
		const float MeanDepthMm = (Track && Track->GetWetnessSim()) ? Track->GetWetnessSim()->GetMeanWaterDepthMm() : 0.0f;
		const float PeakDepthMm = (Track && Track->GetWetnessSim()) ? Track->GetWetnessSim()->GetPeakWaterDepthMm() : 0.0f;
		float FocusDiscNorm = 0.0f;
		for (const FCachedVehicleEntry& Entry : CachedVehicles)
		{
			if (Entry.Driver.Get() == PrimaryDriver)
			{
				if (const ATourCarBody* Body = Entry.CarBody.Get(); IsValid(Body))
				{
					FocusDiscNorm = FMath::Max(Body->GetBrakeDiscTempNorm(0), Body->GetBrakeDiscTempNorm(1));
				}
				break;
			}
		}
		UE_LOG(LogTemp, Display,
			TEXT("TOUR RAIN VISUAL PROOF [%s] path=%s rain=%.2f wet=%.2f puddle=%.2f meanMm=%.2f peakMm=%.2f hudMm=%.2f showroomMask=%.1f rainLight=%.1f headBoost=%.2f lensW=%.2f rainDC=%d niagaraGpu=%d splashDC=%d discFrontC=%.1f discNorm=%.2f avgFps=%.2f avgMs=%.2f"),
			*VisualProofScenario, *ShotPath,
			VisualState.RainIntensity, VisualState.GlobalWetness, VisualState.GlobalPuddleLevel,
			MeanDepthMm, PeakDepthMm, PrimaryDriver->Instruments.Weather.WaterDepthMm,
			VisualState.ShowroomMask, VisualState.RainLightActive, VisualState.HeadlightBoost,
			VisualState.LensPPWeight, RainVolume ? RainVolume->GetDrawCallCount() : 0,
			(RainVolume && RainVolume->IsUsingNiagaraGpuRain()) ? 1 : 0,
			RainVolume ? RainVolume->GetSplashDrawCallCount() : 0,
			PrimaryDriver->Instruments.BrakeDiscFrontC, FocusDiscNorm,
			AvgFps, AvgMs);
	}
	else if (bVisualProofPair && bVisualProofShotTaken && !bVisualProofSecondShotTaken && VisualProofFrames >= TargetCaptureFrame + 4)
	{
		bVisualProofSecondShotTaken = true;
		const FString FileName2 = FString::Printf(TEXT("%s_f2.png"), *VisualProofScenario);
		const FString ShotPath2 = VisualProofOutDir / FileName2;
		FScreenshotRequest::RequestScreenshot(ShotPath2, false, false);
	}
	else if (bVisualProofShotTaken && VisualProofFrames >= TargetCaptureFrame + 14)
	{
		FPlatformMisc::RequestExit(false);
	}
}
#endif
