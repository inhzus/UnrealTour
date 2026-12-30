// TourVisuals31Tests.cpp — Visuals 3.1A Regression Fixes, Multi-Circuit LookDev,
// Horizon Material, Filmic Highlight Rolloff, Wet Dry-Line & DLSS-G Shutter Contract Tests.

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourCameraOptics.h"
#include "TourLookDev.h"
#include "TourRadiometry.h"
#include "TourWeatherSubsystem.h"
#include "../Track/TourTrackRegistry.h"
#include "../Track/TourTrackSceneryCommon.h"
#include "../Vehicle/TourCarBody.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/Scene.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialInstanceConstant.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVisuals31ATest, "UnrealTour.Rendering.Visuals31",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVisuals31ATest::RunTest(const FString&)
{
	using namespace TourCameraOptics;
	using TourAtmosphere::ETourResolvedTimeOfDay;
	using TourAtmosphere::ETourResolvedWeatherState;
	using TourAtmosphere::ETourWeather;
	using TourAtmosphere::FTourResolvedAtmosphere;
	using TourLookDev::EPostProcessContext;
	using TourLookDev::FAtmosphereComponents;
	using TourLookDev::FTourAtmosphereRecipe;
	using TourTrackRegistry::ETourCircuitId;

	// =========================================================================
	// 1. Regression Fix #1: TourCarBody live wet CarSpeedMps MID propagation
	// =========================================================================
	{
		ATourCarBody* Body = NewObject<ATourCarBody>(GetTransientPackage());
		if (TestNotNull(TEXT("Visuals31A: Transient ATourCarBody constructed"), Body))
		{
			TestEqual(TEXT("Visuals31A: Initial CarSpeedMidParamWriteCount == 0"),
				Body->GetCarSpeedMidParamWriteCount(), uint64(0));

			// Showroom suppressed or dry must never write CarSpeedMps
			Body->SetWeatherLightingState(
				0, true, 1.0f, 1.8f, /*bInShowroomSuppressed=*/true,
				-1.0f, 52.0f, false, 0.0f, false, 0.0f, 0.0f, false, 0.8f, false);
			TestEqual(TEXT("Visuals31A: Showroom suppression blocks CarSpeedMps MID writes"),
				Body->GetCarSpeedMidParamWriteCount(), uint64(0));

			Body->SetWeatherLightingState(
				0, true, 0.0f, 1.0f, /*bInShowroomSuppressed=*/false,
				-1.0f, 52.0f, false, 0.0f, false, 0.0f, 0.0f, false, 0.0f, false);
			TestEqual(TEXT("Visuals31A: Dry daylight skips CarSpeedMps MID writes"),
				Body->GetCarSpeedMidParamWriteCount(), uint64(0));

			// Wet/rain live speed pushes CarSpeedMps onto MIDs (was dead code prior to 3.1A!)
			Body->SetWeatherLightingState(
				0, true, 1.0f, 1.8f, /*bInShowroomSuppressed=*/false,
				-1.0f, 35.0f, false, 0.0f, false, 0.0f, 0.0f, false, 0.85f, false);
			TestEqual(TEXT("Visuals31A: Wet speed 35 m/s triggers CarSpeedMps MID write"),
				Body->GetCarSpeedMidParamWriteCount(), uint64(1));
			TestTrue(TEXT("Visuals31A: AppliedWetMidCarSpeedMps tracks 35.0 m/s"),
				FMath::IsNearlyEqual(Body->GetAppliedWetMidCarSpeedMps(), 35.0f, 1.e-3f));

			// Sub-epsilon speed delta (0.15 m/s < 0.35 m/s) debounces redundant writes
			Body->SetWeatherLightingState(
				0, true, 1.0f, 1.8f, /*bInShowroomSuppressed=*/false,
				-1.0f, 35.15f, false, 0.0f, false, 0.0f, 0.0f, false, 0.85f, false);
			TestEqual(TEXT("Visuals31A: Sub-epsilon speed delta skips redundant MID write"),
				Body->GetCarSpeedMidParamWriteCount(), uint64(1));

			// Significant speed change (72 m/s) updates live MIDs again
			Body->SetWeatherLightingState(
				0, true, 1.0f, 1.8f, /*bInShowroomSuppressed=*/false,
				-1.0f, 72.0f, false, 0.0f, false, 0.0f, 0.0f, false, 0.85f, false);
			TestEqual(TEXT("Visuals31A: Speed jump to 72 m/s triggers second CarSpeedMps MID write"),
				Body->GetCarSpeedMidParamWriteCount(), uint64(2));
			TestTrue(TEXT("Visuals31A: AppliedWetMidCarSpeedMps tracks 72.0 m/s"),
				FMath::IsNearlyEqual(Body->GetAppliedWetMidCarSpeedMps(), 72.0f, 1.e-3f));
		}
	}

	// =========================================================================
	// 2. Regression Fix #2: bUseCustomSolarArc propagation through LookDev
	// =========================================================================
	{
		UDirectionalLightComponent* Sun = NewObject<UDirectionalLightComponent>(GetTransientPackage());
		USkyAtmosphereComponent* Atmos = NewObject<USkyAtmosphereComponent>(GetTransientPackage());
		USkyLightComponent* Sky = NewObject<USkyLightComponent>(GetTransientPackage());
		UExponentialHeightFogComponent* Fog = NewObject<UExponentialHeightFogComponent>(GetTransientPackage());
		UVolumetricCloudComponent* Clouds = NewObject<UVolumetricCloudComponent>(GetTransientPackage());
		const FAtmosphereComponents Comps{ Sun, Atmos, Sky, Fog, Clouds };

		const FTourResolvedAtmosphere PrevActive = FTourLookDev::GetActiveAtmosphere();
		FTourResolvedAtmosphere CustomArc;
		CustomArc.TimeOfDay = ETourResolvedTimeOfDay::Noon;
		CustomArc.Weather = ETourWeather::Clear;
		CustomArc.bUseCustomSolarArc = true;
		CustomArc.SolarElevationDeg = 7.5f;
		CustomArc.SolarAzimuthDeg = -140.0f;

		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SilverstoneGP, CustomArc, true, Comps);
		TestTrue(TEXT("Visuals31A: ApplyTrackAtmosphere propagates custom solar pitch (-7.5 deg)"),
			FMath::IsNearlyEqual(static_cast<float>(Sun->GetRelativeRotation().Pitch), -7.5f, 1.e-2f));
		TestTrue(TEXT("Visuals31A: ApplyTrackAtmosphere propagates custom solar yaw (-140 deg)"),
			FMath::IsNearlyEqual(static_cast<float>(Sun->GetRelativeRotation().Yaw), -140.0f, 1.e-2f));

		FPostProcessSettings BasePP, CustomPP;
		FTourLookDev::ConfigureCameraPostProcess(BasePP);
		FTourLookDev::ApplyAtmospherePostProcess(CustomPP, EPostProcessContext::OnTrack, CustomArc, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Visuals31A: ApplyAtmospherePostProcess propagates custom low-elevation LocalExposureShadowContrast"),
			FMath::IsNearlyEqual(CustomPP.LocalExposureShadowContrastScale, TourRadiometry::DuskLocalExposureShadowContrast, 1.e-4f));
		TestTrue(TEXT("Visuals31A: ApplyAtmospherePostProcess propagates custom low-elevation exposure lift"),
			CustomPP.AutoExposureBias > BasePP.AutoExposureBias + 0.05f);

		// Restore active atmosphere state cleanly
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SilverstoneGP, PrevActive, true, Comps);
	}

	// =========================================================================
	// 3. Regression Fix #3: Dynamic Weather Bloom Continuity
	// =========================================================================
	{
		const FTourAtmosphereRecipe ClearRecipe = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SilverstoneGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear, true);
		const FTourAtmosphereRecipe HeavyRecipe = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SilverstoneGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::HeavyRain, true);
		const FTourAtmosphereRecipe MidRecipe = FTourLookDev::LerpAtmosphereRecipe(ClearRecipe, HeavyRecipe, 0.5f);

		TestTrue(TEXT("Visuals31A: Dynamic bloom interpolates smoothly mid-transition (0.22 -> 0.32 -> 0.42)"),
			MidRecipe.OnTrackBloomIntensity > ClearRecipe.OnTrackBloomIntensity + 0.05f &&
			MidRecipe.OnTrackBloomIntensity < HeavyRecipe.OnTrackBloomIntensity - 0.05f);

		FPostProcessSettings PP;
		FTourLookDev::ConfigureCameraPostProcess(PP);
		const FCameraOpticalProfile Chase = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 65.0f, false, TourSettings::EQualityPreset::Epic, 0);
		FTourLookDev::ApplyCameraOpticalProfile(PP, Chase, MidRecipe.OnTrackBloomIntensity);
		TestTrue(TEXT("Visuals31A: ApplyCameraOpticalProfile preserves live interpolated dynamic bloom"),
			FMath::IsNearlyEqual(PP.BloomIntensity, MidRecipe.OnTrackBloomIntensity, 1.e-4f));

		UTourWeatherSubsystem* WxSub = NewObject<UTourWeatherSubsystem>(GetTransientPackage());
		if (TestNotNull(TEXT("Visuals31A: Transient UTourWeatherSubsystem constructed"), WxSub))
		{
			// Before dynamic tick, ResolveLiveOnTrackBloomIntensity falls back cleanly to static recipe
			TestTrue(TEXT("Visuals31A: Static fallback bloom matches recipe when dynamic inactive"),
				FMath::IsNearlyEqual(WxSub->ResolveLiveOnTrackBloomIntensity(0.26f), 0.26f, 1.e-5f));
		}
	}

	// =========================================================================
	// 4. DLSS-G Frame-Gen Shutter Scaling (0/1=1.0x, 2=0.65x, 3/4=0.50x)
	// =========================================================================
	{
		TestTrue(TEXT("Visuals31A: FG=0 scale == 1.00"), FMath::IsNearlyEqual(ComputeFrameGenShutterScale(0), 1.0f, 1.e-5f));
		TestTrue(TEXT("Visuals31A: FG=1 scale == 1.00"), FMath::IsNearlyEqual(ComputeFrameGenShutterScale(1), 1.0f, 1.e-5f));
		TestTrue(TEXT("Visuals31A: FG=2 scale == 0.65"), FMath::IsNearlyEqual(ComputeFrameGenShutterScale(2), 0.65f, 1.e-5f));
		TestTrue(TEXT("Visuals31A: FG=3 scale == 0.50"), FMath::IsNearlyEqual(ComputeFrameGenShutterScale(3), 0.50f, 1.e-5f));
		TestTrue(TEXT("Visuals31A: FG=4 scale == 0.50"), FMath::IsNearlyEqual(ComputeFrameGenShutterScale(4), 0.50f, 1.e-5f));

		const FCameraOpticalProfile BaseChase = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 70.0f, false, TourSettings::EQualityPreset::Epic, 0);
		const FCameraOpticalProfile Fg2Chase = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 70.0f, false, TourSettings::EQualityPreset::Epic, 2);
		const FCameraOpticalProfile Fg4Chase = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 70.0f, false, TourSettings::EQualityPreset::Epic, 4);
		const FCameraOpticalProfile Fg4Showroom = ResolveCameraOpticalProfile(
			ECameraOpticalMode::Showroom, 35.0f, 500.0f, 70.0f, false, TourSettings::EQualityPreset::Epic, 4);

		TestTrue(TEXT("Visuals31A: FG=2 scales Chase MotionBlurAmount & MaxPct by 0.65x"),
			FMath::IsNearlyEqual(Fg2Chase.MotionBlurAmount, BaseChase.MotionBlurAmount * 0.65f, 1.e-4f) &&
			FMath::IsNearlyEqual(Fg2Chase.MotionBlurMaxPct, BaseChase.MotionBlurMaxPct * 0.65f, 1.e-4f));
		TestTrue(TEXT("Visuals31A: FG=4 scales Chase MotionBlurAmount & MaxPct by 0.50x"),
			FMath::IsNearlyEqual(Fg4Chase.MotionBlurAmount, BaseChase.MotionBlurAmount * 0.50f, 1.e-4f) &&
			FMath::IsNearlyEqual(Fg4Chase.MotionBlurMaxPct, BaseChase.MotionBlurMaxPct * 0.50f, 1.e-4f));
		TestEqual(TEXT("Visuals31A: FG=4 Showroom remains strictly 0.0 MotionBlur"),
			Fg4Showroom.MotionBlurAmount, 0.0f);
	}

	// =========================================================================
	// 5. Filmic Highlight Rolloff, Multi-Circuit LookDev & Storm-Deck Cloud Compaction
	// =========================================================================
	{
		FPostProcessSettings TrackPP, ShowPP;
		FTourLookDev::ConfigureCameraPostProcess(TrackPP);
		FTourLookDev::ConfigureShowroomPostProcess(ShowPP);

		TestTrue(TEXT("Visuals31A: OnTrack enables native ExpandGamut == 0.20 & BlueCorrection == 0.20"),
			TrackPP.bOverride_ExpandGamut && FMath::IsNearlyEqual(TrackPP.ExpandGamut, TourRadiometry::FilmicExpandGamut, 1.e-4f) &&
			TrackPP.bOverride_BlueCorrection && FMath::IsNearlyEqual(TrackPP.BlueCorrection, TourRadiometry::FilmicBlueCorrection, 1.e-4f));
		TestTrue(TEXT("Visuals31A: Showroom inherits ExpandGamut == 0.20 & BlueCorrection == 0.20"),
			ShowPP.bOverride_ExpandGamut && FMath::IsNearlyEqual(ShowPP.ExpandGamut, TourRadiometry::FilmicExpandGamut, 1.e-4f) &&
			ShowPP.bOverride_BlueCorrection && FMath::IsNearlyEqual(ShowPP.BlueCorrection, TourRadiometry::FilmicBlueCorrection, 1.e-4f));

		// Spa: Valley fog Z alignment (+32 m) & bounded Ardennes Dusk balance (<= 0.24 EV ceiling)
		const TourTrackRegistry::FAtmospherePreset& SpaPreset = TourTrackRegistry::ById(ETourCircuitId::SpaFrancorchamps).Atmosphere;
		TestTrue(TEXT("Visuals31A: Spa valley fog datum aligned to +3200 cm"),
			FMath::IsNearlyEqual(SpaPreset.FogBaseHeightCm, 3200.0f, 1.0f));
		const FTourAtmosphereRecipe SpaDuskCloudy = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SpaFrancorchamps, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::Cloudy, true);
		TestTrue(TEXT("Visuals31A: Spa Dusk Cloudy exposure stays within <= 0.24 EV non-whiteout invariant"),
			SpaDuskCloudy.OnTrackExposureBiasDelta <= FTourLookDev::MaxDuskDryOnTrackExposureBiasDelta + 1.e-4f);
		TestTrue(TEXT("Visuals31A: Spa Dusk lifts shadow legibility via DuskLocalExposureShadowScale < 1.0"),
			SpaDuskCloudy.LocalExposureShadowContrast < TourRadiometry::DuskLocalExposureShadowContrast);

		// Suzuka: coastal humidity haze + Crossover underpass exposure speeds + SuzukaSkyLum
		const TourTrackRegistry::FAtmospherePreset& SuzukaPreset = TourTrackRegistry::ById(ETourCircuitId::SuzukaGP).Atmosphere;
		TestTrue(TEXT("Visuals31A: Suzuka uses dedicated SuzukaSkyLum and coastal Mie haze"),
			SuzukaPreset.BaseSkyLuminance.Equals(TourCircuit::TrackPalette::SuzukaSkyLum, 1.e-4f) &&
			SuzukaPreset.BaseMieScatteringScale >= 0.0018f &&
			FMath::IsNearlyEqual(SuzukaPreset.OnTrackAutoExposureSpeedUp, 1.7f, 1.e-3f) &&
			FMath::IsNearlyEqual(SuzukaPreset.OnTrackAutoExposureMinBrightness, -0.68f, 1.e-3f));

		// Monza: warm Lombardy golden-hour Morning/Dusk tints while preserving Noon exact
		const FTourAtmosphereRecipe MonzaDusk = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::MonzaGP, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::Clear, true);
		const FTourAtmosphereRecipe SilvDusk = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SilverstoneGP, ETourResolvedTimeOfDay::Dusk, ETourResolvedWeatherState::Clear, true);
		TestTrue(TEXT("Visuals31A: Monza Dusk has warmer Lombardy golden-hour tint than Silverstone"),
			MonzaDusk.SunColor.B < SilvDusk.SunColor.B &&
			MonzaDusk.HighlightGainTint.R > SilvDusk.HighlightGainTint.R);

		// Storm-deck cloud layer compaction in HeavyRain (CirrusCoverage <= 0.15)
		UDirectionalLightComponent* Sun = NewObject<UDirectionalLightComponent>(GetTransientPackage());
		USkyAtmosphereComponent* Atmos = NewObject<USkyAtmosphereComponent>(GetTransientPackage());
		USkyLightComponent* Sky = NewObject<USkyLightComponent>(GetTransientPackage());
		UExponentialHeightFogComponent* Fog = NewObject<UExponentialHeightFogComponent>(GetTransientPackage());
		UVolumetricCloudComponent* Clouds = NewObject<UVolumetricCloudComponent>(GetTransientPackage());
		const FAtmosphereComponents Comps{ Sun, Atmos, Sky, Fog, Clouds };

		const FTourResolvedAtmosphere PrevActive = FTourLookDev::GetActiveAtmosphere();
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SpaFrancorchamps,
			{ ETourResolvedTimeOfDay::Dusk, ETourWeather::HeavyRain, false, false, -1 }, true, Comps);
		TestTrue(TEXT("Visuals31A: Spa ApplyTrackAtmosphere moves Fog relative Z to +3200 cm"),
			FMath::IsNearlyEqual(static_cast<float>(Fog->GetRelativeLocation().Z), 3200.0f, 1.0f));
		TestTrue(TEXT("Visuals31A: HeavyRain compacts volumetric cloud LayerHeight to 4.0 km (cures grazing banding)"),
			FMath::IsNearlyEqual(Clouds->LayerHeight, 4.0f, 1.e-2f) &&
			FMath::IsNearlyEqual(Clouds->LayerBottomAltitude, 1.45f, 1.e-2f));
		FTourLookDev::ApplyTrackAtmosphere(nullptr, ETourCircuitId::SilverstoneGP, PrevActive, true, Comps);
	}

	// =========================================================================
	// 6. Track 3.0 Horizon Master Material, Suzuka Dusk Glass & Wet Dry-Line Contracts
	// =========================================================================
	{
		UMaterial* HorizonMaster = LoadObject<UMaterial>(
			nullptr, TEXT("/Game/Track/ArchKit/Materials/M_TrackSkylineHorizon.M_TrackSkylineHorizon"));
		if (TestNotNull(TEXT("Visuals31A: M_TrackSkylineHorizon loads cleanly"), HorizonMaster))
		{
			TestTrue(TEXT("Visuals31A: M_TrackSkylineHorizon uses MSM_DefaultLit"),
				HorizonMaster->GetShadingModels().HasShadingModel(MSM_DefaultLit));
			for (const TCHAR* SkylineMiPath : {
				TEXT("/Game/Track/ArchKit/Materials/MI_Arch_SkylineArdennes.MI_Arch_SkylineArdennes"),
				TEXT("/Game/Track/ArchKit/Materials/MI_Arch_SkylineSuzukaMtn.MI_Arch_SkylineSuzukaMtn"),
				TEXT("/Game/Track/ArchKit/Materials/MI_Arch_SkylineIseBay.MI_Arch_SkylineIseBay"),
				TEXT("/Game/Track/ArchKit/Materials/MI_Arch_SkylineBrianza.MI_Arch_SkylineBrianza") })
			{
				UMaterialInstanceConstant* MI = LoadObject<UMaterialInstanceConstant>(nullptr, SkylineMiPath);
				TestTrue(FString::Printf(TEXT("Visuals31A: %s reparented cleanly to M_TrackSkylineHorizon"), SkylineMiPath),
					MI != nullptr && MI->Parent == HorizonMaster);
			}
		}

		// Suzuka Race Control Dusk glass luminance cap (prevents near-white window blowout)
		UMaterialInstanceConstant* SuzukaGlass = LoadObject<UMaterialInstanceConstant>(
			nullptr, TEXT("/Game/Track/ArchKit/Materials/MI_Suzuka_GlassParallax.MI_Suzuka_GlassParallax"));
		if (TestNotNull(TEXT("Visuals31A: MI_Suzuka_GlassParallax loads cleanly"), SuzukaGlass))
		{
			float InteriorLightScale = 1.0f;
			TestTrue(TEXT("Visuals31A: MI_Suzuka_GlassParallax caps InteriorLightScale <= 0.22"),
				SuzukaGlass->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("InteriorLightScale")), InteriorLightScale) &&
				InteriorLightScale > 0.05f && InteriorLightScale <= 0.22f);
		}

		// All 4 circuit asphalt materials cook cleanly with updated dry-line reduction (0.84)
		for (const TCHAR* AsphaltPath : {
			TEXT("/Game/Track/M_Circuit.M_Circuit"),
			TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"),
			TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt"),
			TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt") })
		{
			UMaterial* AspMat = LoadObject<UMaterial>(nullptr, AsphaltPath);
			if (TestNotNull(FString::Printf(TEXT("Visuals31A: %s loads cleanly"), AsphaltPath), AspMat))
			{
				bool bHasUpdatedDryLine = false;
				for (const UMaterialExpression* Expr : AspMat->GetExpressions())
				{
					if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
					{
						if (Custom->Code.Contains(TEXT("0.84")) && Custom->Code.Contains(TEXT("effWet")))
						{
							bHasUpdatedDryLine = true;
							break;
						}
					}
				}
				TestTrue(FString::Printf(TEXT("Visuals31A: %s embeds upgraded 0.84 dry-line wetness reduction"), AsphaltPath),
					bHasUpdatedDryLine);
			}
		}
	}

	return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
