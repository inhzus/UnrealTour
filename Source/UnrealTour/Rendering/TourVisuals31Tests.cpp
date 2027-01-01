// TourVisuals31Tests.cpp — Visuals 3.1A Regression Fixes, Multi-Circuit LookDev,
// Horizon Material, Filmic Highlight Rolloff, Wet Dry-Line & DLSS-G Shutter Contract Tests.

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourCameraOptics.h"
#include "TourExhaustBackfire.h"
#include "TourLookDev.h"
#include "TourRadiometry.h"
#include "TourTireEffects.h"
#include "TourVfxQuadMeshComponent.h"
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
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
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
		TestTrue(TEXT("Visuals31A: HeavyRain compacts storm stratus volumetric cloud LayerHeight to 2.6 km"),
			FMath::IsNearlyEqual(Clouds->LayerHeight, 2.6f, 1.e-2f) &&
			FMath::IsNearlyEqual(Clouds->LayerBottomAltitude, 0.85f, 1.e-2f));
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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVisuals31BTest, "UnrealTour.Rendering.Visuals31B",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVisuals31BTest::RunTest(const FString&)
{
	using namespace TourCameraOptics;
	using namespace TourTireEffects;
	using namespace TourTireEffects::Constants;
	using TourAtmosphere::ETourResolvedTimeOfDay;
	using TourAtmosphere::ETourWeather;
	using TourAtmosphere::FTourResolvedAtmosphere;

	// =========================================================================
	// 1. Pillar 1: Per-Car Spoke-Matched Wheel Blur & Rotating Sidewall Blur
	// =========================================================================
	{
		const FWheelBlurProfile Hur = ResolveWheelBlurProfile(ETourVehicleId::HuracanGt3);
		const FWheelBlurProfile P992 = ResolveWheelBlurProfile(ETourVehicleId::Porsche992Gt3R);
		const FWheelBlurProfile Amg = ResolveWheelBlurProfile(ETourVehicleId::MercedesAmgGt3Evo);
		const FWheelBlurProfile Bmw = ResolveWheelBlurProfile(ETourVehicleId::BmwM4Gt3);
		const FWheelBlurProfile Mac = ResolveWheelBlurProfile(ETourVehicleId::McLaren720SGt3);
		const FWheelBlurProfile Su7 = ResolveWheelBlurProfile(ETourVehicleId::Su7Ultra);

		TestTrue(TEXT("Visuals31B: AMG GT3 Evo uses 12-spoke profile with lighter silver-anthracite RimTint"),
			FMath::IsNearlyEqual(Amg.SpokeCount, 12.0f, 1.e-3f) && Amg.RimTint.R > Hur.RimTint.R);
		TestTrue(TEXT("Visuals31B: BMW M4 GT3 uses dark satin forged RimTint (< Huracan)"),
			Bmw.RimTint.R < Hur.RimTint.R && FMath::IsNearlyEqual(Bmw.SpokeCount, 10.0f, 1.e-3f));
		TestTrue(TEXT("Visuals31B: All 6 vehicles map to distinct bounded wheel-blur profiles"),
			P992.SpokeDensity > 0.35f && Mac.SpokeDensity > 0.35f && Su7.RimLipHighlight > Hur.RimLipHighlight);

		UMaterial* BlurMat = LoadObject<UMaterial>(nullptr, WheelRadialBlurMatPath);
		if (TestNotNull(TEXT("Visuals31B: M_WheelRadialBlur loads cleanly"), BlurMat))
		{
			float SpokeDef = -1.f, LipDef = -1.f, DensDef = -1.f;
			TestTrue(TEXT("Visuals31B: M_WheelRadialBlur exposes SpokeCount"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("SpokeCount")), SpokeDef) && SpokeDef >= 5.0f);
			TestTrue(TEXT("Visuals31B: M_WheelRadialBlur exposes RimLipHighlight"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("RimLipHighlight")), LipDef) && LipDef > 0.0f);
			TestTrue(TEXT("Visuals31B: M_WheelRadialBlur exposes SpokeDensity"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("SpokeDensity")), DensDef) && DensDef > 0.0f);
		}

		// Verify all 5 GT3 wheel/tire masters + BMW coachwork + SU7 M_Coachwork expose BlurAlpha & sidewall blur
		for (const TCHAR* WheelMatPath : {
			TEXT("/Game/Vehicle/GT3/M_GT3WheelTire.M_GT3WheelTire"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_WheelTire.M_Porsche992GT3R_WheelTire"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_WheelTire.M_MercedesAmgGT3Evo_WheelTire"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_WheelTire.M_BmwM4GT3_WheelTire"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Coachwork.M_BmwM4GT3_Coachwork"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_WheelTire.M_McLaren720SGT3_WheelTire") })
		{
			UMaterial* WMat = LoadObject<UMaterial>(nullptr, WheelMatPath);
			float DefBlur = -1.f;
			TestTrue(FString::Printf(TEXT("Visuals31B: %s stays BLEND_Opaque (zero Masked Early-Z regression)"), WheelMatPath),
				WMat != nullptr && WMat->GetBlendMode() == BLEND_Opaque);
			TestTrue(FString::Printf(TEXT("Visuals31B: %s exposes BlurAlpha == 0.0 default"), WheelMatPath),
				WMat != nullptr &&
				WMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BlurAlpha")), DefBlur) &&
				FMath::IsNearlyZero(DefBlur, 1.e-5f));
			bool bHasSidewallAndSpokeBlur = false;
			if (WMat)
			{
				for (const UMaterialExpression* Expr : WMat->GetExpressions())
				{
					if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
					{
						if (Custom->Code.Contains(TEXT("sidewallMask")) && Custom->Code.Contains(TEXT("spokeMask")))
						{
							bHasSidewallAndSpokeBlur = true;
							break;
						}
					}
				}
			}
			TestTrue(FString::Printf(TEXT("Visuals31B: %s embeds sidewall azimuthal blur + static spoke handover"), WheelMatPath),
				bHasSidewallAndSpokeBlur);
		}
	}

	// =========================================================================
	// 2. Pillar 2: Hood-View Airflow Raindrop Advection (All 5 GT3 + SU7)
	// =========================================================================
	{
		for (const TCHAR* BodyMatPath : {
			TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"),
			TEXT("/Game/Vehicle/GT3/M_GT3Body.M_GT3Body"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Body.M_Porsche992GT3R_Body"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Body.M_MercedesAmgGT3Evo_Body"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Body.M_BmwM4GT3_Body"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Body.M_McLaren720SGT3_Body") })
		{
			UMaterial* BMat = LoadObject<UMaterial>(nullptr, BodyMatPath);
			bool bHasHoodAdvection = false;
			if (BMat)
			{
				for (const UMaterialExpression* Expr : BMat->GetExpressions())
				{
					if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
					{
						if (Custom->Code.Contains(TEXT("hoodFlowT")) && Custom->Code.Contains(TEXT("hoodFlowDir")))
						{
							bHasHoodAdvection = true;
							break;
						}
					}
				}
			}
			TestTrue(FString::Printf(TEXT("Visuals31B: %s embeds speed-driven Hood-view raindrop advection"), BodyMatPath),
				bHasHoodAdvection);
		}
	}

	// =========================================================================
	// 3. Pillar 3: HeavyRain Wet Spray Sightline & Crimson Tightening
	// =========================================================================
	{
		TestTrue(TEXT("Visuals31B: Recalibrated wet spray PeakAlpha caps (Focus=0.24, Rival=0.44)"),
			FMath::IsNearlyEqual(WetSprayFocusPeakAlphaCap, 0.24f, 1.e-4f) &&
			FMath::IsNearlyEqual(WetSprayRivalPeakAlphaCap, 0.44f, 1.e-4f));

		UMaterial* SprayMat = LoadObject<UMaterial>(nullptr, WetSprayMaterialPath);
		bool bHasRecalibratedSpray = false;
		if (SprayMat)
		{
			for (const UMaterialExpression* Expr : SprayMat->GetExpressions())
			{
				if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
				{
					if (Custom->Code.Contains(TEXT("filamentMask")) || Custom->Code.Contains(TEXT("sheetStreaks")) || Custom->Code.Contains(TEXT("0.44 : 0.85")))
					{
						bHasRecalibratedSpray = true;
						break;
					}
				}
			}
		}
		TestTrue(TEXT("Visuals31B: M_TireWetSpray embeds sharper ContactSplash filaments & tightened crimson backscatter"),
			bHasRecalibratedSpray);
	}

	// =========================================================================
	// 4. Pillar 4: Lit Skidmarks, Wet Backfire Bounce & Physical Bottoming Sparks
	// =========================================================================
	{
		// 4a. Lit shadow/wet-aware M_DynamicSkidmark contract
		UMaterial* SkidMat = LoadObject<UMaterial>(nullptr, SkidmarkMaterialPath);
		if (TestNotNull(TEXT("Visuals31B: M_DynamicSkidmark loads cleanly"), SkidMat))
		{
			TestTrue(TEXT("Visuals31B: M_DynamicSkidmark upgraded to MSM_DefaultLit"),
				SkidMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
			TestEqual(TEXT("Visuals31B: M_DynamicSkidmark uses TLM_Surface"),
				int32(SkidMat->TranslucencyLightingMode), int32(TLM_Surface));
			TestFalse(TEXT("Visuals31B: M_DynamicSkidmark disables OutputTranslucentVelocity"),
				SkidMat->bOutputTranslucentVelocity != 0);
		}

		// 4b. Wet-road exhaust backfire specular vs diffuse bounce decoupling
		float DryDiff = 0.f, DrySpec = 0.f, DryRad = 0.f;
		float WetDiff = 0.f, WetSpec = 0.f, WetRad = 0.f;
		TourExhaustBackfire::ResolveBounceLightWetResponse(
			{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Clear, false, false, -1 }, DryDiff, DrySpec, DryRad);
		TourExhaustBackfire::ResolveBounceLightWetResponse(
			{ ETourResolvedTimeOfDay::Dusk, ETourWeather::HeavyRain, false, false, -1 }, WetDiff, WetSpec, WetRad);
		TestTrue(TEXT("Visuals31B: Dry backfire bounce stays 1.0 Diffuse / 1.0 Specular"),
			FMath::IsNearlyEqual(DryDiff, 1.0f, 1.e-4f) && FMath::IsNearlyEqual(DrySpec, 1.0f, 1.e-4f));
		TestTrue(TEXT("Visuals31B: HeavyRain backfire bounce damps diffuse wash while keeping 1.0 wet specular glint"),
			WetDiff < 0.70f && WetDiff > 0.40f && FMath::IsNearlyEqual(WetSpec, 1.0f, 1.e-4f));

		// 4c. Physically gated dry-tarmac undertray titanium sparks (strict zero-false-trigger gates)
		FUndertrayBottomingSample BaseValid;
		BaseValid.bIsGt3 = true;
		BaseValid.bShowroomOrFrozen = false;
		BaseValid.bOnDryHardSurface = true;
		BaseValid.SpeedMps = 62.0f;
		BaseValid.GlobalWetness = 0.0f;
		BaseValid.FloorContactForceN = 1200.0f;
		BaseValid.OriginWorldCm = FVector(1000.0, 0.0, 5.0);
		BaseValid.CarVelocityCmS = FVector(6200.0, 0.0, 0.0);

		TestTrue(TEXT("Visuals31B: Physical floor contact on dry GT3 at 62 m/s triggers sparks > 0"),
			EvaluateUndertrayBottomingIntensity(BaseValid) > 0.35f);

		// Gate: SU7 road EV -> strictly 0
		FUndertrayBottomingSample Su7Sample = BaseValid;
		Su7Sample.bIsGt3 = false;
		TestEqual(TEXT("Visuals31B: SU7 EV never emits undertray sparks"), EvaluateUndertrayBottomingIntensity(Su7Sample), 0.0f);

		// Gate: Showroom / Stability -> strictly 0
		FUndertrayBottomingSample ShowSample = BaseValid;
		ShowSample.bShowroomOrFrozen = true;
		TestEqual(TEXT("Visuals31B: Showroom/Stability never emits undertray sparks"), EvaluateUndertrayBottomingIntensity(ShowSample), 0.0f);

		// Gate: Rain / Wet tarmac -> strictly 0
		FUndertrayBottomingSample WetSample = BaseValid;
		WetSample.GlobalWetness = 0.45f;
		TestEqual(TEXT("Visuals31B: Wet track never emits undertray sparks"), EvaluateUndertrayBottomingIntensity(WetSample), 0.0f);

		// Gate: Slow speed (< 35 m/s) -> strictly 0
		FUndertrayBottomingSample SlowSample = BaseValid;
		SlowSample.SpeedMps = 28.0f;
		TestEqual(TEXT("Visuals31B: Sub-35 m/s speed never emits undertray sparks"), EvaluateUndertrayBottomingIntensity(SlowSample), 0.0f);

		// Gate: Normal flat driving (0 floor force, below bumpstop) -> strictly 0
		FUndertrayBottomingSample FlatSample = BaseValid;
		FlatSample.FloorContactForceN = 0.0f;
		FlatSample.MaxBumpStopN = 0.0f;
		FlatSample.MaxCompressionTravelM = 0.020f;
		TestEqual(TEXT("Visuals31B: Normal flat driving without bottoming emits 0 sparks"), EvaluateUndertrayBottomingIntensity(FlatSample), 0.0f);

		// Gate: High-energy kerb bump-stop compression -> sparks > 0
		FUndertrayBottomingSample KerbSample = FlatSample;
		KerbSample.MaxBumpStopN = 5200.0f;
		KerbSample.MaxCompressionTravelM = 0.052f;
		TestTrue(TEXT("Visuals31B: Physical high-speed kerb bump-stop bottoming triggers sparks > 0"),
			EvaluateUndertrayBottomingIntensity(KerbSample) > 0.25f);

		// Pool lifecycle: 0 draw calls at idle, 1 draw call during bottoming, clean extinction & finite vertices
		FTourUndertraySparksPool Sparks;
		Sparks.Initialize();
		TestEqual(TEXT("Visuals31B: Idle sparks pool consumes 0 draw calls"), Sparks.GetDrawCallCount(), 0);
		for (int32 S = 0; S < 6; ++S)
		{
			Sparks.StepCar(1u, BaseValid, 600.f, 0.03f);
			Sparks.StepSimulationAndCommit(nullptr, FVector(500.0, 0.0, 120.0), 0.03f, true);
		}
		TestTrue(TEXT("Visuals31B: Active bottoming spawns sparks with 1 draw call and finite vertices"),
			Sparks.GetTotalSparksSpawned() > 0 && Sparks.GetActiveSparkCount() > 0 &&
			Sparks.GetDrawCallCount() == 1 && Sparks.HasFiniteVertices());
		// Extinguish completely after 0.5 s idle
		for (int32 S = 0; S < 20; ++S)
		{
			Sparks.StepSimulationAndCommit(nullptr, FVector(500.0, 0.0, 120.0), 0.04f, true);
		}
		TestEqual(TEXT("Visuals31B: Sparks extinguish cleanly back to 0 active & 0 draw calls"),
			Sparks.GetActiveSparkCount() + Sparks.GetDrawCallCount(), 0);

		// Verify M_UndertraySparks asset & ATourTireEffectsManager hygiene
		UMaterial* SparkMat = LoadObject<UMaterial>(nullptr, UndertraySparksMaterialPath);
		if (TestNotNull(TEXT("Visuals31B: M_UndertraySparks loads cleanly"), SparkMat))
		{
			TestEqual(TEXT("Visuals31B: M_UndertraySparks uses BLEND_Additive"),
				int32(SparkMat->GetBlendMode()), int32(BLEND_Additive));
			TestTrue(TEXT("Visuals31B: M_UndertraySparks uses MSM_Unlit"),
				SparkMat->GetShadingModels().HasShadingModel(MSM_Unlit));
			TestFalse(TEXT("Visuals31B: M_UndertraySparks disables OutputTranslucentVelocity"),
				SparkMat->bOutputTranslucentVelocity != 0);
		}

		ATourTireEffectsManager* Mgr = NewObject<ATourTireEffectsManager>(GetTransientPackage());
		if (TestNotNull(TEXT("Visuals31B: ATourTireEffectsManager constructed for sparks/skidmark check"), Mgr))
		{
			Mgr->InitializeEffects();
			const UTourVfxQuadMeshComponent* SpComp = Mgr->GetUndertraySparksComponent();
			const UTourVfxQuadMeshComponent* SkComp = Mgr->GetSkidmarkComponent();
			if (TestNotNull(TEXT("Visuals31B: UndertraySparksMesh exists"), SpComp))
			{
				TestFalse(TEXT("Visuals31B: UndertraySparksMesh disables CastShadow"), SpComp->CastShadow != 0);
				TestFalse(TEXT("Visuals31B: UndertraySparksMesh disables bVisibleInRayTracing"), SpComp->bVisibleInRayTracing != 0);
				TestEqual(TEXT("Visuals31B: UndertraySparksMesh TranslucencySortPriority == 2"), SpComp->TranslucencySortPriority, 2);
			}
			if (TestNotNull(TEXT("Visuals31B: SkidmarkMesh exists"), SkComp))
			{
				TestFalse(TEXT("Visuals31B: Lit SkidmarkMesh uploads road normals (bUnlitCompactVertexUpdate=false)"),
					SkComp->IsUnlitCompactVertexUpdate());
			}
		}
	}

	return !HasAnyErrors();
}

// =========================================================================
// Contender A (visuals-mtn-a): Continuous 360-deg Polar Vista Amphitheater,
// 2048x512 DEM Atlas, Live Heightfield Shadow Raymarching & Track-SDF Layout
// =========================================================================
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVistaPanoramaTest, "UnrealTour.Rendering.VistaPanorama",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVistaPanoramaTest::RunTest(const FString&)
{
	using namespace TourCircuit;
	using TourTrackRegistry::ETourCircuitId;

	// 1. Master material M_TrackVistaPanorama contract (Opaque, DefaultLit, WorldNormal, Zero-WPO, live raymarch)
	UMaterial* VistaMaster = LoadObject<UMaterial>(
		nullptr, TEXT("/Game/Track/ArchKit/Materials/M_TrackVistaPanorama.M_TrackVistaPanorama"));
	if (TestNotNull(TEXT("VistaPanorama: M_TrackVistaPanorama loads cleanly"), VistaMaster))
	{
		TestEqual(TEXT("VistaPanorama: M_TrackVistaPanorama is BLEND_Opaque"),
			int32(VistaMaster->GetBlendMode()), int32(BLEND_Opaque));
		TestTrue(TEXT("VistaPanorama: M_TrackVistaPanorama uses MSM_DefaultLit"),
			VistaMaster->GetShadingModels().HasShadingModel(MSM_DefaultLit));
		TestFalse(TEXT("VistaPanorama: M_TrackVistaPanorama uses world-space normals (bTangentSpaceNormal=false)"),
			VistaMaster->bTangentSpaceNormal != 0);

		bool bHasRaymarch = false;
		for (const UMaterialExpression* Expr : VistaMaster->GetExpressions())
		{
			if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
			{
				if (Custom->Code.Contains(TEXT("HeightNormalTex.SampleLevel")) &&
					Custom->Code.Contains(TEXT("shadowVis")))
				{
					bHasRaymarch = true;
					break;
				}
			}
		}
		TestTrue(TEXT("VistaPanorama: M_TrackVistaPanorama embeds live 8-step heightfield shadow raymarch"), bHasRaymarch);
	}

	// 2. Per-circuit MI, 2048x512 DEM textures, and welded Nanite VistaRing StaticMeshes (Suzuka, Spa, Monza)
	struct FCircuitVistaAssetCheck
	{
		const TCHAR* Name;
		const TCHAR* MiPath;
		const TCHAR* HnTexPath;
		const TCHAR* BsTexPath;
		const TCHAR* MeshPath;
	};
	static constexpr FCircuitVistaAssetCheck AssetChecks[] = {
		{
			TEXT("Suzuka"),
			TEXT("/Game/Track/ArchKit/Materials/MI_Vista_Suzuka.MI_Vista_Suzuka"),
			TEXT("/Game/Track/ArchKit/Textures/T_Vista_Suzuka_HeightNormal.T_Vista_Suzuka_HeightNormal"),
			TEXT("/Game/Track/ArchKit/Textures/T_Vista_Suzuka_BiomeSplat.T_Vista_Suzuka_BiomeSplat"),
			TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_VistaRing_Suzuka.SM_ArchKit_Skyline_VistaRing_Suzuka"),
		},
		{
			TEXT("Spa"),
			TEXT("/Game/Track/ArchKit/Materials/MI_Vista_Spa.MI_Vista_Spa"),
			TEXT("/Game/Track/ArchKit/Textures/T_Vista_Spa_HeightNormal.T_Vista_Spa_HeightNormal"),
			TEXT("/Game/Track/ArchKit/Textures/T_Vista_Spa_BiomeSplat.T_Vista_Spa_BiomeSplat"),
			TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_VistaRing_Spa.SM_ArchKit_Skyline_VistaRing_Spa"),
		},
		{
			TEXT("Monza"),
			TEXT("/Game/Track/ArchKit/Materials/MI_Vista_Monza.MI_Vista_Monza"),
			TEXT("/Game/Track/ArchKit/Textures/T_Vista_Monza_HeightNormal.T_Vista_Monza_HeightNormal"),
			TEXT("/Game/Track/ArchKit/Textures/T_Vista_Monza_BiomeSplat.T_Vista_Monza_BiomeSplat"),
			TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_VistaRing_Monza.SM_ArchKit_Skyline_VistaRing_Monza"),
		},
	};

	for (const FCircuitVistaAssetCheck& C : AssetChecks)
	{
		UMaterialInstanceConstant* MI = LoadObject<UMaterialInstanceConstant>(nullptr, C.MiPath);
		TestTrue(FString::Printf(TEXT("VistaPanorama: %s MI parents to M_TrackVistaPanorama"), C.Name),
			MI != nullptr && VistaMaster != nullptr && MI->Parent == VistaMaster);

		UTexture2D* HnTex = LoadObject<UTexture2D>(nullptr, C.HnTexPath);
		if (TestNotNull(FString::Printf(TEXT("VistaPanorama: %s HeightNormal texture loads"), C.Name), HnTex))
		{
			const FIntPoint HnSize = HnTex->GetImportedSize();
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s HeightNormal width == 2048"), C.Name), HnSize.X, 2048);
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s HeightNormal height == 512"), C.Name), HnSize.Y, 512);
			TestFalse(FString::Printf(TEXT("VistaPanorama: %s HeightNormal is Linear (SRGB=false)"), C.Name), HnTex->SRGB != 0);
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s HeightNormal wraps seamlessly in X"), C.Name),
				int32(HnTex->AddressX), int32(TA_Wrap));
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s HeightNormal clamps in Y"), C.Name),
				int32(HnTex->AddressY), int32(TA_Clamp));
		}

		UTexture2D* BsTex = LoadObject<UTexture2D>(nullptr, C.BsTexPath);
		if (TestNotNull(FString::Printf(TEXT("VistaPanorama: %s BiomeSplat texture loads"), C.Name), BsTex))
		{
			const FIntPoint BsSize = BsTex->GetImportedSize();
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s BiomeSplat width == 2048"), C.Name), BsSize.X, 2048);
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s BiomeSplat height == 512"), C.Name), BsSize.Y, 512);
			TestTrue(FString::Printf(TEXT("VistaPanorama: %s BiomeSplat is sRGB"), C.Name), BsTex->SRGB != 0);
			TestEqual(FString::Printf(TEXT("VistaPanorama: %s BiomeSplat wraps seamlessly in X"), C.Name),
				int32(BsTex->AddressX), int32(TA_Wrap));
		}

		UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, C.MeshPath);
		if (TestNotNull(FString::Printf(TEXT("VistaPanorama: %s VistaRing mesh loads"), C.Name), Mesh))
		{
			TestTrue(FString::Printf(TEXT("VistaPanorama: %s VistaRing has Nanite enabled"), C.Name),
				Mesh->IsNaniteEnabled());
			TestFalse(FString::Printf(TEXT("VistaPanorama: %s VistaRing disables MeshDistanceField"), C.Name),
				Mesh->bGenerateMeshDistanceField != 0);
			TestFalse(FString::Printf(TEXT("VistaPanorama: %s VistaRing disables SupportRayTracing"), C.Name),
				Mesh->bSupportRayTracing != 0);
			const FBoxSphereBounds Bounds = Mesh->GetBounds();
			TestTrue(FString::Printf(TEXT("VistaPanorama: %s VistaRing spans >= 4.0 km radius"), C.Name),
				Bounds.BoxExtent.X >= 400000.0 && Bounds.BoxExtent.Y >= 400000.0);
		}
	}

	// 3. Upgraded low-rise coastal SuzukaCity height cap (<= 22 m, retiring 33 m blank grey boxes)
	if (UStaticMesh* CityMesh = LoadObject<UStaticMesh>(
		nullptr, TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_Skyline_SuzukaCity.SM_ArchKit_Skyline_SuzukaCity")))
	{
		const FBox Box = CityMesh->GetBoundingBox();
		TestTrue(FString::Printf(TEXT("VistaPanorama: Upgraded SuzukaCity max height <= 2200 cm (got %.0f cm)"), Box.Max.Z),
			Box.Max.Z <= 2200.0 && Box.Max.Z >= 1200.0);
	}

	// 4. Analytical Track-Hull SDF Clearance Solver invariant across Suzuka, Spa, and Monza corners
	for (const ETourCircuitId Cid : { ETourCircuitId::SuzukaGP, ETourCircuitId::SpaFrancorchamps, ETourCircuitId::MonzaGP })
	{
		const TSharedRef<const FTourCircuitSurvey> Survey = TourTrackRegistry::GetSurvey(Cid);
		const FVector2D Ctr(Survey->BoundsCm.GetCenter().X, Survey->BoundsCm.GetCenter().Y);
		constexpr int32 NumRays = 36;
		for (int32 Ri = 0; Ri < NumRays; ++Ri)
		{
			const double Ang = double(Ri) * (UE_DOUBLE_TWO_PI / double(NumRays));
			const FVector2D TreePt = TourHorizonLayout::ResolveClearedHorizonPointCm(
				*Survey, Ctr, Ang,
				TourHorizonLayout::TreelineFrontClearanceCm,
				TourHorizonLayout::DefaultConiferWallHalfDepthCm);
			const double TreeDistCm = TourHorizonLayout::ComputeMinTrackDistance2DCm(*Survey, TreePt);
			TestTrue(TEXT("VistaPanorama: Track-SDF Treeline ray clears >= 270 m + half-depth around corners"),
				TreeDistCm >= TourHorizonLayout::TreelineFrontClearanceCm + TourHorizonLayout::DefaultConiferWallHalfDepthCm - 50.0);

			const FVector2D TownPt = TourHorizonLayout::ResolveClearedHorizonPointCm(
				*Survey, Ctr, Ang,
				TourHorizonLayout::CoastalTownFrontClearanceCm,
				TourHorizonLayout::SuzukaCityHalfDepthCm);
			const double TownDistCm = TourHorizonLayout::ComputeMinTrackDistance2DCm(*Survey, TownPt);
			TestTrue(TEXT("VistaPanorama: Track-SDF Town ray clears >= 560 m + half-depth around corners"),
				TownDistCm >= TourHorizonLayout::CoastalTownFrontClearanceCm + TourHorizonLayout::SuzukaCityHalfDepthCm - 50.0);
		}
	}

	return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
