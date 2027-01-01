// TourVisuals30Wave34Tests.cpp — Visuals 3.0 Wave 3 & Wave 4 Contract & Asset Guardrails
//
// Verifies:
//   1. Wave 3 physical shutter Motion Blur & per-camera optical profiles (Chase ~1/120 s,
//      Hood restrained ~1/200 s, TV panning ~1/60 s, conservative telephoto DoF, strictly OFF
//      in Showroom / CircuitShowcase / Frozen / RenderStability / Low / stationary).
//   2. Wave 3 Morning/Dusk solar-elevation-gated canopy Light Shafts (occlusion + Clear-only
//      restrained bloom; strictly OFF at Noon, Overcast, Rain, Showroom, Showcase, Stability).
//   3. Wave 3 rotating wheel-blur angular velocity blend, anti-smear spin step damping, and
//      /Game/Vehicle/M_WheelRadialBlur material contract.
//   4. Wave 4 shadowed volumetric M_TireWetSpray & M_TireSmokePlume (MSM_DefaultLit +
//      TLM_VolumetricPerVertexDirectional + LUT + MPC_TourWeather FocusHeadlightPos/Dir),
//      analytic brake-disc inner-rim bounce, and bounded progressive StintGrime01 / BrakeDust01
//      (strictly 0.0 in Showroom & RenderStability).

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourCameraOptics.h"
#include "TourLookDev.h"
#include "TourTireEffects.h"
#include "TourWeatherSubsystem.h"
#include "../Vehicle/TourCarBody.h"
#include "Engine/Scene.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialParameterCollection.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/Paths.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVisuals30Wave34Test, "UnrealTour.Rendering.Visuals30Wave34",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVisuals30Wave34Test::RunTest(const FString&)
{
	using namespace TourCameraOptics;
	using TourAtmosphere::ETourResolvedWeatherState;

	// =========================================================================
	// 1. Wave 3: Physical Shutter Motion Blur & Per-Camera Optical Profiles
	// =========================================================================
	{
		// Chase Close at 70 m/s (~252 km/h): ~1/120 s shutter (0.50 @ 60 Hz), DoF OFF
		const FCameraOpticalProfile ChaseClose = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 70.0f, false, TourSettings::EQualityPreset::Epic);
		TestTrue(TEXT("Wave3: ChaseClose shutter == 1/120 s"),
			FMath::IsNearlyEqual(ChaseClose.ShutterSpeedSec, ChaseCloseShutterSpeedSec, 1.e-5f));
		TestTrue(TEXT("Wave3: ChaseClose MotionBlurAmount == 0.50 @ 60 Hz"),
			FMath::IsNearlyEqual(ChaseClose.MotionBlurAmount, 0.50f, 1.e-3f));
		TestTrue(TEXT("Wave3: ChaseClose MotionBlurMaxPct == 2.4%"),
			FMath::IsNearlyEqual(ChaseClose.MotionBlurMaxPct, ChaseCloseMaxBlurPct, 1.e-3f));
		TestFalse(TEXT("Wave3: ChaseClose disables DoF"), ChaseClose.bEnableTelephotoDof);

		// Hood at 70 m/s: restrained 1/200 s shutter (< ChaseClose), DoF OFF
		const FCameraOpticalProfile Hood = ResolveCameraOpticalProfile(
			ECameraOpticalMode::Hood, 66.0f, 180.0f, 70.0f, false, TourSettings::EQualityPreset::Epic);
		TestTrue(TEXT("Wave3: Hood blur is strictly more restrained than ChaseClose"),
			Hood.MotionBlurAmount > 0.0f && Hood.MotionBlurAmount < ChaseClose.MotionBlurAmount &&
			Hood.MotionBlurMaxPct < ChaseClose.MotionBlurMaxPct);
		TestFalse(TEXT("Wave3: Hood disables DoF"), Hood.bEnableTelephotoDof);

		// TV ApexPan at 28 deg telephoto, 28 m focus distance: ~1/65 s pan shutter + conservative telephoto DoF
		const FCameraOpticalProfile TvPan = ResolveCameraOpticalProfile(
			ECameraOpticalMode::TvApexPan, 28.0f, 2800.0f, 65.0f, false, TourSettings::EQualityPreset::Epic);
		TestTrue(TEXT("Wave3: TV ApexPan panning blur > ChaseClose"),
			TvPan.MotionBlurAmount > ChaseClose.MotionBlurAmount &&
			TvPan.MotionBlurMaxPct > ChaseClose.MotionBlurMaxPct);
		TestTrue(TEXT("Wave3: TV telephoto 28 deg enables conservative DoF at focus distance"),
			TvPan.bEnableTelephotoDof &&
			FMath::IsNearlyEqual(TvPan.FocalDistanceCm, 2800.0f, 1.0f) &&
			TvPan.ApertureFstop >= TelephotoMinFstop && TvPan.ApertureFstop <= TelephotoMaxFstop);
		TestTrue(TEXT("Wave3: 28 deg full-frame focal length > 70 mm"), TvPan.FocalLengthMm > 70.0f);

		// Close-range TV telephoto stops down aperture to keep 2-car pack crisp
		const FCameraOpticalProfile TvPanClose = ResolveCameraOpticalProfile(
			ECameraOpticalMode::TvApexPan, 26.0f, 900.0f, 65.0f, false, TourSettings::EQualityPreset::Epic);
		const FCameraOpticalProfile TvPanFar = ResolveCameraOpticalProfile(
			ECameraOpticalMode::TvApexPan, 26.0f, 3200.0f, 65.0f, false, TourSettings::EQualityPreset::Epic);
		TestTrue(TEXT("Wave3: Close TV telephoto stops down f-stop vs far telephoto to protect pack sharpness"),
			TvPanClose.bEnableTelephotoDof && TvPanFar.bEnableTelephotoDof &&
			TvPanClose.ApertureFstop > TvPanFar.ApertureFstop);

		// Wide TV FOV (> 40 deg) and TvElevatedSweep disable DoF
		const FCameraOpticalProfile TvWide = ResolveCameraOpticalProfile(
			ECameraOpticalMode::TvApexPan, 48.0f, 2500.0f, 65.0f, false, TourSettings::EQualityPreset::Epic);
		const FCameraOpticalProfile TvElev = ResolveCameraOpticalProfile(
			ECameraOpticalMode::TvElevatedSweep, 30.0f, 3500.0f, 65.0f, false, TourSettings::EQualityPreset::Epic);
		TestFalse(TEXT("Wave3: Wide TV FOV > 40 deg disables DoF"), TvWide.bEnableTelephotoDof);
		TestFalse(TEXT("Wave3: TvElevatedSweep disables DoF"), TvElev.bEnableTelephotoDof);

		// Showroom, CircuitShowcase, Frozen/RenderStability, Low quality, and stationary strictly zero MotionBlur
		const FCameraOpticalProfile Showroom = ResolveCameraOpticalProfile(
			ECameraOpticalMode::Showroom, 35.0f, 500.0f, 70.0f, false, TourSettings::EQualityPreset::Epic);
		const FCameraOpticalProfile Showcase = ResolveCameraOpticalProfile(
			ECameraOpticalMode::CircuitShowcase, 45.0f, 5000.0f, 70.0f, false, TourSettings::EQualityPreset::Epic);
		const FCameraOpticalProfile Frozen = ResolveCameraOpticalProfile(
			ECameraOpticalMode::TvApexPan, 28.0f, 2800.0f, 70.0f, true, TourSettings::EQualityPreset::Epic);
		const FCameraOpticalProfile LowQ = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 70.0f, false, TourSettings::EQualityPreset::Low);
		const FCameraOpticalProfile Stopped = ResolveCameraOpticalProfile(
			ECameraOpticalMode::ChaseClose, 75.0f, 550.0f, 0.2f, false, TourSettings::EQualityPreset::Epic);

		TestEqual(TEXT("Wave3: Showroom MotionBlurAmount == 0"), Showroom.MotionBlurAmount, 0.0f);
		TestEqual(TEXT("Wave3: CircuitShowcase MotionBlurAmount == 0"), Showcase.MotionBlurAmount, 0.0f);
		TestEqual(TEXT("Wave3: Frozen/RenderStability MotionBlurAmount == 0"), Frozen.MotionBlurAmount, 0.0f);
		TestFalse(TEXT("Wave3: Frozen/RenderStability disables DoF"), Frozen.bEnableTelephotoDof);
		TestEqual(TEXT("Wave3: Low quality MotionBlurAmount == 0"), LowQ.MotionBlurAmount, 0.0f);
		TestEqual(TEXT("Wave3: Stationary car MotionBlurAmount == 0"), Stopped.MotionBlurAmount, 0.0f);

		// ApplyCameraOpticalProfile writes non-compounding PP overrides cleanly
		FPostProcessSettings PP;
		FTourLookDev::ConfigureCameraPostProcess(PP);
		FTourLookDev::ApplyCameraOpticalProfile(PP, TvPan, 0.22f);
		TestTrue(TEXT("Wave3: ApplyCameraOpticalProfile applies TV MotionBlurAmount"),
			PP.bOverride_MotionBlurAmount && FMath::IsNearlyEqual(PP.MotionBlurAmount, TvPan.MotionBlurAmount, 1.e-4f));
		TestTrue(TEXT("Wave3: ApplyCameraOpticalProfile applies TV telephoto DoF"),
			PP.bOverride_DepthOfFieldFstop && PP.bOverride_DepthOfFieldFocalDistance &&
			FMath::IsNearlyEqual(PP.DepthOfFieldFocalDistance, 2800.0f, 1.0f));
		const float BloomAfterFirst = PP.BloomIntensity;
		FTourLookDev::ApplyCameraOpticalProfile(PP, TvPan, 0.22f);
		TestTrue(TEXT("Wave3: Repeated ApplyCameraOpticalProfile never compounds BloomIntensity"),
			FMath::IsNearlyEqual(PP.BloomIntensity, BloomAfterFirst, 1.e-5f));

		// Config INI checks
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));
		bool bMotionBlurDefault = false;
		TestTrue(TEXT("Wave3: DefaultEngine.ini enables r.DefaultFeature.MotionBlur=True"),
			EngineIni.GetBool(TEXT("/Script/Engine.RendererSettings"), TEXT("r.DefaultFeature.MotionBlur"), bMotionBlurDefault)
			&& bMotionBlurDefault);
	}

	// =========================================================================
	// 2. Wave 3: Morning / Dusk Canopy Light Shafts (Zero Whiteout / Stability Drift)
	// =========================================================================
	{
		const FLightShaftProfile MorningClear = ResolveCanopyLightShaftProfile(
			-16.0f, ETourResolvedWeatherState::Clear, false, false, false, TourSettings::EQualityPreset::Epic);
		const FLightShaftProfile DuskClear = ResolveCanopyLightShaftProfile(
			-9.5f, ETourResolvedWeatherState::Clear, false, false, false, TourSettings::EQualityPreset::Epic);
		const FLightShaftProfile DuskCloudy = ResolveCanopyLightShaftProfile(
			-9.5f, ETourResolvedWeatherState::Cloudy, false, false, false, TourSettings::EQualityPreset::Epic);
		const FLightShaftProfile NoonClear = ResolveCanopyLightShaftProfile(
			-48.0f, ETourResolvedWeatherState::Clear, false, false, false, TourSettings::EQualityPreset::Epic);
		const FLightShaftProfile DuskRain = ResolveCanopyLightShaftProfile(
			-9.5f, ETourResolvedWeatherState::HeavyRain, false, false, false, TourSettings::EQualityPreset::Epic);
		const FLightShaftProfile ShowroomDusk = ResolveCanopyLightShaftProfile(
			-9.5f, ETourResolvedWeatherState::Clear, true, false, false, TourSettings::EQualityPreset::Epic);
		const FLightShaftProfile StabilityDusk = ResolveCanopyLightShaftProfile(
			-9.5f, ETourResolvedWeatherState::Clear, false, false, true, TourSettings::EQualityPreset::Epic);

		TestTrue(TEXT("Wave3: Morning Clear enables restrained canopy occlusion + bloom"),
			MorningClear.bEnableOcclusion && MorningClear.bEnableBloom && MorningClear.BloomScale <= LightShaftClearBloomScale);
		TestTrue(TEXT("Wave3: Dusk Clear enables restrained canopy occlusion + bloom"),
			DuskClear.bEnableOcclusion && DuskClear.bEnableBloom && DuskClear.BloomScale <= LightShaftClearBloomScale);
		TestTrue(TEXT("Wave3: Dusk Cloudy uses occlusion-only shafts (bloom OFF protects Item 553 non-whiteout)"),
			DuskCloudy.bEnableOcclusion && !DuskCloudy.bEnableBloom);
		TestFalse(TEXT("Wave3: Noon Clear disables canopy light shafts"), NoonClear.bEnableOcclusion || NoonClear.bEnableBloom);
		TestFalse(TEXT("Wave3: Dusk HeavyRain disables canopy light shafts"), DuskRain.bEnableOcclusion || DuskRain.bEnableBloom);
		TestFalse(TEXT("Wave3: Showroom disables canopy light shafts"), ShowroomDusk.bEnableOcclusion || ShowroomDusk.bEnableBloom);
		TestFalse(TEXT("Wave3: RenderStability freeze disables canopy light shafts"), StabilityDusk.bEnableOcclusion || StabilityDusk.bEnableBloom);
	}

	// =========================================================================
	// 3. Wave 3: Rotating Wheel-Blur Disc & Anti-Smear Angular Velocity Blend
	// =========================================================================
	{
		TestEqual(TEXT("Wave3: WheelBlurAlpha == 0 at rest"), ComputeWheelBlurAlpha(0.0f), 0.0f);
		TestEqual(TEXT("Wave3: WheelBlurAlpha == 0 at onset 22 rad/s"), ComputeWheelBlurAlpha(WheelBlurOnsetOmegaRadS), 0.0f);
		const float MidBlur = ComputeWheelBlurAlpha(55.0f);
		TestTrue(TEXT("Wave3: WheelBlurAlpha smoothly increases across racing speeds"), MidBlur > 0.25f && MidBlur < 0.75f);
		TestEqual(TEXT("Wave3: WheelBlurAlpha == 1 at >= 95 rad/s"), ComputeWheelBlurAlpha(120.0f), 1.0f);

		// Anti-smear spin step: exact 1:1 below 24 rad/s, damped <= 3.5 deg at full speed
		TestTrue(TEXT("Wave3: Low-speed wheel rotation stays 1:1 exact"),
			FMath::IsNearlyEqual(ComputeAntiSmearWheelSpinStepDeg(12.0f, 15.0f, true), 12.0f, 1.e-4f));
		const float FastStep = ComputeAntiSmearWheelSpinStepDeg(42.0f, 180.0f, true);
		TestTrue(TEXT("Wave3: High-speed wheel visual step clamped <= 3.5 deg to prevent linear spoke smear"),
			FMath::Abs(FastStep) <= WheelBlurMaxVisualStepDeg + 1.e-3f && FastStep > 0.0f);

		UMaterial* BlurMat = LoadObject<UMaterial>(nullptr, WheelRadialBlurMatPath);
		if (TestNotNull(TEXT("Wave3: /Game/Vehicle/M_WheelRadialBlur loads cleanly"), BlurMat))
		{
			TestEqual(TEXT("Wave3: M_WheelRadialBlur is BLEND_Translucent"),
				int32(BlurMat->GetBlendMode()), int32(BLEND_Translucent));
			TestTrue(TEXT("Wave3: M_WheelRadialBlur is MSM_DefaultLit"),
				BlurMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
			TestFalse(TEXT("Wave3: M_WheelRadialBlur disables OutputTranslucentVelocity"),
				BlurMat->bOutputTranslucentVelocity != 0);
			float Dummy = -1.f;
			TestTrue(TEXT("Wave3: M_WheelRadialBlur exposes BlurAlpha"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BlurAlpha")), Dummy));
			TestTrue(TEXT("Wave3: M_WheelRadialBlur exposes SpinSpeed"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("SpinSpeed")), Dummy));
			TestTrue(TEXT("Wave3: M_WheelRadialBlur exposes BrakeDiscTempNorm"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BrakeDiscTempNorm")), Dummy));
			TestTrue(TEXT("Wave3: M_WheelRadialBlur exposes BrakeDust01"),
				BlurMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BrakeDust01")), Dummy));
		}
	}

	// =========================================================================
	// 4. Wave 4: Shadowed Volumetric Spray/Smoke, MPC Headlight Scatter & Stint Wear
	// =========================================================================
	{
		UMaterialParameterCollection* Mpc = LoadObject<UMaterialParameterCollection>(
			nullptr, TourWeather::Constants::WeatherMpcPath);
		if (TestNotNull(TEXT("Wave4: MPC_TourWeather loads cleanly"), Mpc))
		{
			bool bHasHeadPos = false;
			bool bHasHeadDir = false;
			for (const FCollectionVectorParameter& Vp : Mpc->VectorParameters)
			{
				if (Vp.ParameterName == TEXT("FocusHeadlightPos")) bHasHeadPos = true;
				if (Vp.ParameterName == TEXT("FocusHeadlightDir")) bHasHeadDir = true;
			}
			TestTrue(TEXT("Wave4: MPC_TourWeather exposes FocusHeadlightPos"), bHasHeadPos);
			TestTrue(TEXT("Wave4: MPC_TourWeather exposes FocusHeadlightDir"), bHasHeadDir);
		}

		// Verify M_TireSmokePlume uses shadowed volumetric translucency and M_TireWetSpray uses Contender A
		// MSM_Unlit analytical two-term illumination (both preserve HG headlight forward scatter & zero translucent velocity).
		for (const TCHAR* MatPath : {
			TourTireEffects::Constants::WetSprayMaterialPath,
			TourTireEffects::Constants::SmokeMaterialPath })
		{
			UMaterial* VolMat = LoadObject<UMaterial>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("Wave4: %s loads cleanly"), MatPath), VolMat))
			{
				const bool bIsWetSpray = (FCString::Strcmp(MatPath, TourTireEffects::Constants::WetSprayMaterialPath) == 0);
				if (bIsWetSpray)
				{
					TestTrue(TEXT("Contender A: M_TireWetSpray uses MSM_Unlit analytical two-term illumination"),
						VolMat->GetShadingModels().HasShadingModel(MSM_Unlit));
				}
				else
				{
					TestTrue(FString::Printf(TEXT("Wave4: %s uses MSM_DefaultLit"), MatPath),
						VolMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
					TestEqual(FString::Printf(TEXT("Wave4: %s uses TLM_VolumetricPerVertexDirectional"), MatPath),
						int32(VolMat->TranslucencyLightingMode), int32(TLM_VolumetricPerVertexDirectional));
				}
				TestFalse(FString::Printf(TEXT("Wave4: %s disables OutputTranslucentVelocity"), MatPath),
					VolMat->bOutputTranslucentVelocity != 0);
				bool bHasHeadlightScatter = false;
				for (const UMaterialExpression* Expr : VolMat->GetExpressions())
				{
					if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
					{
						if (Custom->Code.Contains(TEXT("hgPhase")) && Custom->Code.Contains(TEXT("HeadPos")))
						{
							bHasHeadlightScatter = true;
						}
					}
				}
				TestTrue(FString::Printf(TEXT("Wave4: %s implements Henyey-Greenstein headlight forward scatter"), MatPath),
					bHasHeadlightScatter);
			}
		}

		// Verify progressive stint grime & brake dust accumulation math and Showroom isolation
		float GrimeDry = 0.0f, DustDry = 0.0f;
		float GrimeWet = 0.0f, DustWet = 0.0f;
		AccumulateStintWear(60.0f, 55.0f, 0.0f, 0.0f, false, GrimeDry, DustDry);
		AccumulateStintWear(60.0f, 55.0f, 1.0f, 0.85f, false, GrimeWet, DustWet);
		TestTrue(TEXT("Wave4: Wet stint grime accumulates faster than dry and stays bounded"),
			GrimeDry > 0.0f && GrimeWet > GrimeDry && GrimeWet <= StintGrimeMaxLevel);
		TestTrue(TEXT("Wave4: Hot braking accumulates bounded brake dust"),
			DustDry == 0.0f && DustWet > 0.0f && DustWet <= BrakeDustMaxLevel);

		// Long-stint saturation clamp
		for (int32 Step = 0; Step < 200; ++Step)
		{
			AccumulateStintWear(10.0f, 80.0f, 1.0f, 1.0f, false, GrimeWet, DustWet);
		}
		TestTrue(TEXT("Wave4: Long-stint grime clamps cleanly at StintGrimeMaxLevel"),
			FMath::IsNearlyEqual(GrimeWet, StintGrimeMaxLevel, 1.e-4f));
		TestTrue(TEXT("Wave4: Long-stint brake dust clamps cleanly at BrakeDustMaxLevel"),
			FMath::IsNearlyEqual(DustWet, BrakeDustMaxLevel, 1.e-4f));

		// Showroom / Frozen resets wear strictly to 0.0
		AccumulateStintWear(10.0f, 80.0f, 1.0f, 1.0f, true, GrimeWet, DustWet);
		TestEqual(TEXT("Wave4: Showroom/Frozen forces StintGrime01 == 0"), GrimeWet, 0.0f);
		TestEqual(TEXT("Wave4: Showroom/Frozen forces BrakeDust01 == 0"), DustWet, 0.0f);

		// Verify all 6 cars' body & wheel materials expose Wave 4 parameters with pristine 0.0 defaults
		for (const TCHAR* BodyMatPath : {
			TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"),
			TEXT("/Game/Vehicle/GT3/M_GT3Body.M_GT3Body"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Body.M_Porsche992GT3R_Body"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Body.M_MercedesAmgGT3Evo_Body"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Body.M_BmwM4GT3_Body"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Body.M_McLaren720SGT3_Body") })
		{
			UMaterial* BodyMat = LoadObject<UMaterial>(nullptr, BodyMatPath);
			float DefGrime = -1.f;
			TestTrue(FString::Printf(TEXT("Wave4: %s exposes StintGrime01 == 0.0 default"), BodyMatPath),
				BodyMat != nullptr &&
				BodyMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("StintGrime01")), DefGrime) &&
				FMath::IsNearlyZero(DefGrime, 1.e-5f));
		}

		for (const TCHAR* WheelMatPath : {
			TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"),
			TEXT("/Game/Vehicle/GT3/M_GT3WheelTire.M_GT3WheelTire"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_WheelTire.M_Porsche992GT3R_WheelTire"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_WheelTire.M_MercedesAmgGT3Evo_WheelTire"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Coachwork.M_BmwM4GT3_Coachwork"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_WheelTire.M_McLaren720SGT3_WheelTire") })
		{
			UMaterial* WheelMat = LoadObject<UMaterial>(nullptr, WheelMatPath);
			float DefDust = -1.f;
			TestTrue(FString::Printf(TEXT("Wave4: %s exposes BrakeDust01 == 0.0 default"), WheelMatPath),
				WheelMat != nullptr &&
				WheelMat->GetScalarParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("BrakeDust01")), DefDust) &&
				FMath::IsNearlyZero(DefDust, 1.e-5f));
		}
	}

	return !HasAnyErrors();
}

#endif // WITH_DEV_AUTOMATION_TESTS
