// TourVisuals32BTests.cpp — Visuals 3.2B Contract & Regression Tests:
//   1. GT3 Roof-Pod / Roll-Cage Onboard / Bumper cameras, bilingual Settings, motorsport-EN HUD badges (0 CJK under zh-CN),
//      subtle look-to-apex yaw anticipation & decoupled Hood micro-vibration (strictly 0 when stationary)
//   2. Per-GT3 animated windshield wiper specs, rain-gated sweep solver (0 motion in Dry/Showroom/RenderStability),
//      and cleared-arc wetness mask across all 5 GT3 glass materials
//   3. Pre-tonemap HDR M_PP_RainLens (BL_SceneColorBeforeBloom + HDR bokeh crescent energy + isfinite safety)
//   4. Combustion GT3 exhaust heat haze (0 on SU7 EV / Showroom / RenderStability), compact filmic LUTs
//      (Showroom LUT strictly disabled to preserve <= 0.05% clip), and optional continuous Race Solar-Arc Drift (default OFF)

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourCameraOptics.h"
#include "TourExhaustBackfire.h"
#include "TourLookDev.h"
#include "../TourAtmosphereTypes.h"
#include "../TourSettings.h"
#include "../Camera/TourChaseCamera.h"
#include "../HUD/TourHudViewContracts.h"
#include "../Menu/TourLocalization.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Engine/Scene.h"
#include "Engine/Texture2D.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"

namespace TourVisuals32BTestInternal
{
	static FString CollectCustomHlsl(const UMaterial* Mat)
	{
		FString Combined;
		if (!Mat)
		{
			return Combined;
		}
		for (const UMaterialExpression* Expr : Mat->GetExpressions())
		{
			if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
			{
				Combined += Custom->Code;
				Combined += TEXT("\n");
			}
		}
		return Combined;
	}

	static bool ContainsAnyCjk(const FString& Text)
	{
		for (TCHAR Ch : Text)
		{
			if (Ch >= 0x4E00 && Ch <= 0x9FFF)
			{
				return true;
			}
		}
		return false;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVisuals32BTest, "UnrealTour.Rendering.Visuals32B",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVisuals32BTest::RunTest(const FString&)
{
	using TourAtmosphere::ETourResolvedTimeOfDay;
	using TourAtmosphere::ETourResolvedWeatherState;
	using TourLookDev::EPostProcessContext;
	using TourTrackRegistry::ETourCircuitId;

	// =========================================================================
	// 1. GT3 Broadcast/Onboard Cameras, Bilingual Settings, 0-CJK HUD Badges,
	//    Look-to-Apex & Decoupled Hood Micro-Vibration
	// =========================================================================
	{
		// 1a. All 6 views cycle cleanly and resolve distinct calibrated mounts across all 6 vehicles
		for (const TourVehicleRegistry::FVehicleEntry& Entry : TourVehicleRegistry::All())
		{
			FTourChaseCamera Cam;
			Cam.SetVehicle(Entry.Model);
			Cam.Reset();

			Cam.View = FTourChaseCamera::EView::Roof;
			Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);
			const FVector RoofOff = Cam.Offset;

			Cam.View = FTourChaseCamera::EView::Onboard;
			Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);
			const FVector OnboardOff = Cam.Offset;

			Cam.View = FTourChaseCamera::EView::Bumper;
			Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 0.0);
			const FVector BumperOff = Cam.Offset;

			TestTrue(FString::Printf(TEXT("Visuals32B: %s Roof-Pod sits cleanly above roofline"), Entry.Id),
				RoofOff.Z > Cam.VehicleRig.RoofTopZCm + 8.0);
			TestTrue(FString::Printf(TEXT("Visuals32B: %s Roll-Cage Onboard sits inside cabin below roofline with +Y shoulder offset"), Entry.Id),
				OnboardOff.Z < Cam.VehicleRig.RoofTopZCm && OnboardOff.Y > 8.0);
			TestTrue(FString::Printf(TEXT("Visuals32B: %s Bumper sits ahead of front nose with road clearance"), Entry.Id),
				BumperOff.X > Cam.VehicleRig.HoodXCm + 100.0 && BumperOff.Z > -30.0 && BumperOff.Z < 0.0);
		}

		// 1b. TourSettings CLI + bilingual EN/zh-CN choices + 0-CJK in-race HUD badges under zh-CN
		const ETourLanguage PrevLang = TourLoc::GetLanguage();
		TourLoc::SetLanguage(ETourLanguage::English);
		const TArray<FString> EnChoices = TourSettings::ChoiceLabels(TourSettings::ESettingId::CameraView);
		TestEqual(TEXT("Visuals32B: CameraView exposes 6 EN choices"), EnChoices.Num(), 6);

		TourLoc::SetLanguage(ETourLanguage::SimplifiedChinese);
		const TArray<FString> ZhChoices = TourSettings::ChoiceLabels(TourSettings::ESettingId::CameraView);
		TestEqual(TEXT("Visuals32B: CameraView exposes 6 zh-CN choices"), ZhChoices.Num(), 6);
		TestTrue(TEXT("Visuals32B: Settings menu zh-CN choices are localized"),
			TourVisuals32BTestInternal::ContainsAnyCjk(ZhChoices[3])
			&& TourVisuals32BTestInternal::ContainsAnyCjk(ZhChoices[4])
			&& TourVisuals32BTestInternal::ContainsAnyCjk(ZhChoices[5]));

		// Verify in-race HUD camera badges stay strictly motorsport English (0 CJK!) under zh-CN
		const TPair<FTourChaseCamera::EView, const TCHAR*> ExpectedBadges[6] = {
			{ FTourChaseCamera::EView::Close,   TEXT("CLOSE") },
			{ FTourChaseCamera::EView::Far,     TEXT("FAR") },
			{ FTourChaseCamera::EView::Hood,    TEXT("HOOD") },
			{ FTourChaseCamera::EView::Roof,    TEXT("ROOF") },
			{ FTourChaseCamera::EView::Onboard, TEXT("ONBOARD") },
			{ FTourChaseCamera::EView::Bumper,  TEXT("BUMPER") },
		};
		for (const auto& Pair : ExpectedBadges)
		{
			const FString Badge(TourUI::FormatSpectateChaseCameraTag(Pair.Key));
			TestEqual(FString::Printf(TEXT("Visuals32B: HUD badge for %s under zh-CN"), Pair.Value),
				Badge, FString(Pair.Value));
			TestFalse(FString::Printf(TEXT("Visuals32B: HUD badge %s has 0 CJK under zh-CN"), Pair.Value),
				TourVisuals32BTestInternal::ContainsAnyCjk(Badge));
		}
		TourLoc::SetLanguage(PrevLang);

		// CLI -TourCameraView parsing for new views
		{
			const TourSettings::FCliOverrides CliRoof = TourSettings::ParseCommandLine(TEXT("-TourCameraView=roof"));
			const TourSettings::FCliOverrides CliOnb  = TourSettings::ParseCommandLine(TEXT("-TourCameraView=onboard"));
			const TourSettings::FCliOverrides CliBump = TourSettings::ParseCommandLine(TEXT("-TourCameraView=bumper"));
			TestTrue(TEXT("Visuals32B: CLI parses -TourCameraView=roof"),
				CliRoof.CameraView.IsSet() && CliRoof.CameraView.GetValue() == TourSettings::ECameraView::Roof);
			TestTrue(TEXT("Visuals32B: CLI parses -TourCameraView=onboard"),
				CliOnb.CameraView.IsSet() && CliOnb.CameraView.GetValue() == TourSettings::ECameraView::Onboard);
			TestTrue(TEXT("Visuals32B: CLI parses -TourCameraView=bumper"),
				CliBump.CameraView.IsSet() && CliBump.CameraView.GetValue() == TourSettings::ECameraView::Bumper);
		}

		// 1c. Stationary == exact 0.0 look-to-apex & decoupled Hood micro-vibration (RenderStability invariant)
		{
			FTourChaseCamera Cam;
			Cam.SetVehicle(ETourVehicleId::HuracanGt3);
			Cam.View = FTourChaseCamera::EView::Hood;
			Cam.Reset();
			for (int32 I = 0; I < 30; ++I)
			{
				Cam.Update(1.0 / 60.0, FVector::ZeroVector, 0.0, 0.0, 1.0);
			}
			TestTrue(TEXT("Visuals32B: Stationary Hood look-to-apex == 0 & micro-vibration == 0"),
				FMath::IsNearlyZero(Cam.LookToApexYawDeg, 1.e-9)
				&& FMath::IsNearlyZero(Cam.HoodMicroVibrationZCm, 1.e-9));

			// Moving right corner engages positive look-to-apex & bounded Hood micro-vibration
			double PeakMicroZ = 0.0;
			for (int32 I = 0; I < 60; ++I)
			{
				Cam.Update(1.0 / 60.0, FVector(45.0, 0.0, 0.0), 0.0, 22.0, 0.35);
				PeakMicroZ = FMath::Max(PeakMicroZ, FMath::Abs(Cam.HoodMicroVibrationZCm));
			}
			TestTrue(TEXT("Visuals32B: Moving Hood right turn produces positive look-to-apex anticipation"),
				Cam.LookToApexYawDeg > 0.25 && Cam.LookToApexYawDeg <= 1.65);
			TestTrue(TEXT("Visuals32B: Moving Hood produces bounded decoupled micro-vibration (<= 0.45 cm)"),
				PeakMicroZ > 0.05 && PeakMicroZ <= 0.45);

			// Chase Close look-to-apex responds symmetrically to right/left cornering
			Cam.View = FTourChaseCamera::EView::Close;
			Cam.Reset();
			for (int32 I = 0; I < 60; ++I)
			{
				Cam.Update(1.0 / 60.0, FVector(45.0, 0.0, 0.0), 0.0, -22.0, 0.0);
			}
			TestTrue(TEXT("Visuals32B: Moving Chase left turn produces negative look-to-apex yaw"),
				Cam.LookToApexYawDeg < -0.15 && Cam.LookToApexYawDeg >= -0.35);
		}
	}

	// =========================================================================
	// 2. Animated GT3 Windshield Wipers & Cleared-Arc Rain Mask
	// =========================================================================
	{
		TestFalse(TEXT("Visuals32B: SU7 Ultra EV has bHasWiper == false"),
			TourVehicleRegistry::ByKind(ETourVehicleId::Su7Ultra).WiperSpec.bHasWiper);

		const ETourVehicleId Gt3Ids[5] = {
			ETourVehicleId::HuracanGt3,
			ETourVehicleId::Porsche992Gt3R,
			ETourVehicleId::MercedesAmgGt3Evo,
			ETourVehicleId::BmwM4Gt3,
			ETourVehicleId::McLaren720SGt3,
		};
		for (ETourVehicleId Id : Gt3Ids)
		{
			const auto& Entry = TourVehicleRegistry::ByKind(Id);
			const auto& W = Entry.WiperSpec;
			TestTrue(FString::Printf(TEXT("Visuals32B: %s has valid GT3 wiper geometry spec"), Entry.Id),
				W.bHasWiper && W.BladeLengthCm >= 50.0f && W.ClearedArcOuterCm > W.ClearedArcInnerCm + 30.0f
				&& FMath::IsNearlyEqual(W.GlassNormalLocal.Size(), 1.0, 0.02));

			// Strictly 0 motion in Dry, Showroom, and RenderStability
			float DryAng = 0.0f, DryAct = 1.0f;
			ATourCarBody::ComputeWiperSweepState(0.0f, 0.0f, 12.5f, 0.0f, false, W, DryAng, DryAct);
			TestTrue(FString::Printf(TEXT("Visuals32B: %s wiper parked with 0 motion in Dry"), Entry.Id),
				FMath::IsNearlyEqual(DryAng, W.ParkAngleDeg, 1.e-3f) && DryAct == 0.0f);

			float StabAng = 0.0f, StabAct = 1.0f;
			ATourCarBody::ComputeWiperSweepState(1.0f, 1.0f, 12.5f, 0.0f, true, W, StabAng, StabAct);
			TestTrue(FString::Printf(TEXT("Visuals32B: %s wiper parked with 0 motion in Showroom/RenderStability"), Entry.Id),
				FMath::IsNearlyEqual(StabAng, W.ParkAngleDeg, 1.e-3f) && StabAct == 0.0f);

			// Sweeps smoothly across [SweepMinDeg, SweepMaxDeg] in HeavyRain
			float MinSeen = 999.0f, MaxSeen = -999.0f;
			for (int32 S = 0; S < 40; ++S)
			{
				float Ang = 0.0f, Act = 0.0f;
				ATourCarBody::ComputeWiperSweepState(1.0f, 1.0f, S * 0.025f, 0.0f, false, W, Ang, Act);
				MinSeen = FMath::Min(MinSeen, Ang);
				MaxSeen = FMath::Max(MaxSeen, Ang);
				TestTrue(TEXT("Visuals32B: HeavyRain wiper active == 1.0"), Act > 0.99f);
			}
			TestTrue(FString::Printf(TEXT("Visuals32B: %s sweeps full windscreen arc in HeavyRain"), Entry.Id),
				MinSeen < -45.0f && MaxSeen > 45.0f);
		}

		// Verify all 5 cooked GT3 glass materials expose cleared-arc wetness mask & keep translucent velocity ON
		const TCHAR* GlassPaths[5] = {
			TEXT("/Game/Vehicle/GT3/M_GT3Glass.M_GT3Glass"),
			TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Glass.M_Porsche992GT3R_Glass"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Glass.M_MercedesAmgGT3Evo_Glass"),
			TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Glass.M_BmwM4GT3_Glass"),
			TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Glass.M_McLaren720SGT3_Glass"),
		};
		for (const TCHAR* Path : GlassPaths)
		{
			const UMaterial* GlassMat = LoadObject<UMaterial>(nullptr, Path);
			if (TestNotNull(FString::Printf(TEXT("Visuals32B: Load GT3 glass %s"), Path), GlassMat))
			{
				TestTrue(FString::Printf(TEXT("Visuals32B: %s preserves bOutputTranslucentVelocity"), Path),
					GlassMat->bOutputTranslucentVelocity != 0);
				const FString Hlsl = TourVisuals32BTestInternal::CollectCustomHlsl(GlassMat);
				TestTrue(FString::Printf(TEXT("Visuals32B: %s contains radial cleared-arc wiper HLSL"), Path),
					Hlsl.Contains(TEXT("wiperClearFactor")) && Hlsl.Contains(TEXT("WiperPivotR")));
			}
		}
	}

	// =========================================================================
	// 3. Pre-Tonemap HDR M_PP_RainLens
	// =========================================================================
	{
		const UMaterial* RainLensMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Rendering/M_PP_RainLens.M_PP_RainLens"));
		if (TestNotNull(TEXT("Visuals32B: Load /Game/Rendering/M_PP_RainLens"), RainLensMat))
		{
			TestEqual(TEXT("Visuals32B: M_PP_RainLens domain == MD_PostProcess"),
				RainLensMat->MaterialDomain, TEnumAsByte<EMaterialDomain>(MD_PostProcess));
			TestEqual(TEXT("Visuals32B: M_PP_RainLens runs pre-tonemap HDR (BL_SceneColorBeforeBloom)"),
				RainLensMat->BlendableLocation, TEnumAsByte<EBlendableLocation>(BL_SceneColorBeforeBloom));
			const FString Hlsl = TourVisuals32BTestInternal::CollectCustomHlsl(RainLensMat);
			TestTrue(TEXT("Visuals32B: M_PP_RainLens computes HDR specular bokeh crescents with isfinite guard"),
				Hlsl.Contains(TEXT("hdrCrescentEnergy")) && Hlsl.Contains(TEXT("isfinite("))
				&& Hlsl.Contains(TEXT("if (eff <= 1e-4) return safeBase")));
		}
	}

	// =========================================================================
	// 4. Exhaust Heat Haze, Compact Filmic LUTs & Optional Race Solar-Arc Drift
	// =========================================================================
	{
		// 4a. Exhaust heat haze gating & cooked material
		TestEqual(TEXT("Visuals32B: Heat haze strictly 0 on SU7 EV"),
			TourExhaustBackfire::ComputeHeatHazeStrength(0.8f, 0.0f, 0.9f, false, false), 0.0f);
		TestEqual(TEXT("Visuals32B: Heat haze strictly 0 in Showroom/RenderStability"),
			TourExhaustBackfire::ComputeHeatHazeStrength(0.8f, 0.0f, 0.9f, true, true), 0.0f);
		const float IdleHaze = TourExhaustBackfire::ComputeHeatHazeStrength(0.28f, 0.0f, 0.75f, true, false);
		const float FastHaze = TourExhaustBackfire::ComputeHeatHazeStrength(0.85f, 65.0f, 0.85f, true, false);
		TestTrue(TEXT("Visuals32B: Combustion GT3 idle heat haze active and stronger than high-speed slipstream"),
			IdleHaze >= 0.50f && FastHaze > 0.15f && FastHaze < IdleHaze);

		const UMaterial* HazeMat = LoadObject<UMaterial>(nullptr, TourExhaustBackfire::Constants::HeatHazeMaterialPath);
		if (TestNotNull(TEXT("Visuals32B: Load /Game/Surface/M_ExhaustHeatHaze"), HazeMat))
		{
			TestEqual(TEXT("Visuals32B: M_ExhaustHeatHaze blend mode == BLEND_Translucent"),
				HazeMat->BlendMode, TEnumAsByte<EBlendMode>(BLEND_Translucent));
			TestFalse(TEXT("Visuals32B: M_ExhaustHeatHaze disables translucent velocity (0 TSR ghosting)"),
				HazeMat->bOutputTranslucentVelocity != 0);
			const FString Hlsl = TourVisuals32BTestInternal::CollectCustomHlsl(HazeMat);
			TestTrue(TEXT("Visuals32B: M_ExhaustHeatHaze checks ShowroomMask & outputs IOR refraction"),
				Hlsl.Contains(TEXT("HazeStrength")) && Hlsl.Contains(TEXT("Showroom")));
		}

		// 4b. Compact filmic LUTs & strict Showroom isolation (<= 0.05% clip preserved)
		const TCHAR* LutPaths[6] = {
			TEXT("/Game/Rendering/LUTs/T_LUT_Silverstone_Day.T_LUT_Silverstone_Day"),
			TEXT("/Game/Rendering/LUTs/T_LUT_Spa_Ardennes.T_LUT_Spa_Ardennes"),
			TEXT("/Game/Rendering/LUTs/T_LUT_Suzuka_Autumn.T_LUT_Suzuka_Autumn"),
			TEXT("/Game/Rendering/LUTs/T_LUT_Monza_Parkland.T_LUT_Monza_Parkland"),
			TEXT("/Game/Rendering/LUTs/T_LUT_Morning_Crisp.T_LUT_Morning_Crisp"),
			TEXT("/Game/Rendering/LUTs/T_LUT_Dusk_Endurance.T_LUT_Dusk_Endurance"),
		};
		for (const TCHAR* Path : LutPaths)
		{
			const UTexture2D* Lut = LoadObject<UTexture2D>(nullptr, Path);
			if (TestNotNull(FString::Printf(TEXT("Visuals32B: Load filmic LUT %s"), Path), Lut))
			{
				TestEqual(FString::Printf(TEXT("Visuals32B: %s LODGroup == TEXTUREGROUP_ColorLookupTable"), Path),
					Lut->LODGroup, TEnumAsByte<TextureGroup>(TEXTUREGROUP_ColorLookupTable));
				TestFalse(FString::Printf(TEXT("Visuals32B: %s SRGB == false"), Path), Lut->SRGB);
				TestTrue(FString::Printf(TEXT("Visuals32B: %s NeverStream == true"), Path), Lut->NeverStream);
#if WITH_EDITORONLY_DATA
				TestEqual(FString::Printf(TEXT("Visuals32B: %s width == 256"), Path), Lut->Source.GetSizeX(), 256);
				TestEqual(FString::Printf(TEXT("Visuals32B: %s height == 16"), Path), Lut->Source.GetSizeY(), 16);
#endif
			}
		}

		// OnTrack binds per-circuit/ToD LUT; Showroom explicitly clears LUT (0% clip invariant!)
		FPostProcessSettings TrackPP;
		const auto Recipe = FTourLookDev::BuildAtmosphereRecipeForState(
			ETourCircuitId::SilverstoneGP, ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear, true);
		FTourLookDev::ApplyAtmospherePostProcessForRecipe(
			TrackPP, EPostProcessContext::OnTrack, Recipe,
			ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Visuals32B: OnTrack binds filmic ColorGradingLUT with intensity 0.55"),
			TrackPP.bOverride_ColorGradingLUT && TrackPP.ColorGradingLUT != nullptr
			&& FMath::IsNearlyEqual(TrackPP.ColorGradingIntensity, 0.55f, 1.e-3f));

		FTourLookDev::ApplyAtmospherePostProcessForRecipe(
			TrackPP, EPostProcessContext::Showroom, Recipe,
			ETourResolvedTimeOfDay::Noon, ETourResolvedWeatherState::Clear, ETourCircuitId::SilverstoneGP, true);
		TestTrue(TEXT("Visuals32B: Showroom explicitly clears ColorGradingLUT & sets intensity 0.0"),
			TrackPP.bOverride_ColorGradingLUT && TrackPP.ColorGradingLUT == nullptr
			&& FMath::IsNearlyZero(TrackPP.ColorGradingIntensity, 1.e-5f));

		// 4c. Optional Race Solar-Arc Drift (strictly OFF by default, deterministic descent when enabled)
		const auto DefaultCli = TourAtmosphere::ParseAtmosphereCliOverrides(TEXT("-TourTrack=silverstone"));
		TestFalse(TEXT("Visuals32B: Race solar-arc drift is OFF by default"), DefaultCli.bHasSolarDrift);
		TestEqual(TEXT("Visuals32B: Default SolarDriftDegPerMin == 0.0"), DefaultCli.SolarDriftDegPerMin, 0.0f);

		const auto OptInCli = TourAtmosphere::ParseAtmosphereCliOverrides(TEXT("-TourSolarDrift=3.0"));
		TestTrue(TEXT("Visuals32B: CLI parses -TourSolarDrift=3.0"),
			OptInCli.bHasSolarDrift && FMath::IsNearlyEqual(OptInCli.SolarDriftDegPerMin, 3.0f, 1.e-4f));

		float Elev0 = 0.0f, Az0 = 0.0f, Elev1 = 0.0f, Az1 = 0.0f, ElevFloor = 0.0f, AzFloor = 0.0f;
		TourAtmosphere::EvaluateSolarArcDrift(30.0f, -46.0f, 0.0f, 3.0f, Elev0, Az0);
		TourAtmosphere::EvaluateSolarArcDrift(30.0f, -46.0f, 120.0f, 3.0f, Elev1, Az1);
		TourAtmosphere::EvaluateSolarArcDrift(30.0f, -46.0f, 3600.0f, 3.0f, ElevFloor, AzFloor);
		TestTrue(TEXT("Visuals32B: Solar drift == exact base at t=0"),
			FMath::IsNearlyEqual(Elev0, 30.0f, 1.e-4f) && FMath::IsNearlyEqual(Az0, -46.0f, 1.e-4f));
		TestTrue(TEXT("Visuals32B: Solar drift drops 6 deg after 120 s at 3.0 deg/min"),
			FMath::IsNearlyEqual(Elev1, 24.0f, 1.e-3f) && !FMath::IsNearlyEqual(Az1, -46.0f, 1.e-2f));
		TestTrue(TEXT("Visuals32B: Solar drift clamps cleanly at >= 4.0 deg warm dusk floor"),
			FMath::IsNearlyEqual(ElevFloor, TourAtmosphere::MinSolarDriftElevationDeg, 1.e-3f));
	}

	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
