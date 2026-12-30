// TourPerf13GuardrailTests.cpp — Item 499 (Performance 1.3 Option B Guardrails)
//
// Dedicated regression & contract guardrails for Performance 1.3 Option B:
//   - P1.3-A1: UTourWeatherSubsystem runtime r.AnisotropicMaterials hysteresis gating
//              (> 0.015 on, <= 0.005 or Showroom off, zero redundant CVar writes, clean restore)
//   - P1.3-A2: Silverstone SM_VenueWire_* VSM shadow disable & 1100 m draw-distance alignment
//   - P1.3-A3: M_TireWetSpray 256x256 seamless LUT (T_TireWetSpray_NoiseLUT) + tightened
//              WetSprayMaxScreenRadRatio (0.19) + 45 m forward-pack density quota (focus &
//              nearest 2 rivals 100% preserved, behind-camera skip, congested pool cap 1050)
//   - P1.3-B1: M_PP_RainLens 256x256 periodic Voronoi LUT (T_RainLens_VoronoiLUT) coprime
//              multi-layer lookup preserving single SceneTexture & branch-gated bokeh
//   - P1.3-B2: TourMenuPrewarmer complete track/weather/VFX/LUT queue + async PSO precache
//              + UE 5.9 streaming copy amortization (r.Streaming.PoolSize=2048 unchanged)

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourTireEffects.h"
#include "TourWeatherSubsystem.h"
#include "../Menu/TourMenuModel.h"
#include "../Mode/TourMenuPrewarmer.h"
#include "../TourSettings.h"
#include "../Track/TourTrackRegistry.h"

#include "Engine/Texture2D.h"
#include "HAL/IConsoleManager.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialExpressionSceneTexture.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

namespace TourPerf13Guardrails
{
	// P1.3-A1 hysteresis thresholds & test probes
	inline constexpr float ExpectedAnisoEnableThresh  = 0.015f;
	inline constexpr float ExpectedAnisoDisableThresh = 0.005f;
	inline constexpr float MidHysteresisWetness       = 0.010f;

	// P1.3-A2 Silverstone wire max draw distance (aligned with Spa/Suzuka/Monza)
	inline constexpr float ExpectedWireMaxDrawDistCm  = 110000.0f;

	// P1.3-A3 wet spray overdraw bounds & LUT dimensions
	inline constexpr float MinAllowedScreenRadRatio   = 0.18f;
	inline constexpr float MaxAllowedScreenRadRatio   = 0.20f;
	inline constexpr int32 ExpectedLutDimension       = 256;
	inline constexpr int32 ExpectedCongestedPoolCap   = 1050;

	// P1.3-B2 streaming amortization constants (PoolSize strictly untouched at 2048)
	inline constexpr int32 ExpectedStreamPoolSizeMb   = 2048;
	inline constexpr int32 ExpectedMaxTexPerFrame     = 4;
	inline constexpr int32 ExpectedMaxTempMemMb       = 16;
} // namespace TourPerf13Guardrails

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerf13GuardrailTest, "UnrealTour.Perf13.Guardrails",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerf13GuardrailTest::RunTest(const FString&)
{
	using namespace TourPerf13Guardrails;

	// =========================================================================
	// 1. P1.3-A1: Runtime r.AnisotropicMaterials Hysteresis Gate
	// =========================================================================
	{
		TestTrue(TEXT("P1.3-A1: AnisoEnableWetnessThresh == 0.015"),
			FMath::IsNearlyEqual(TourWeather::Constants::AnisoEnableWetnessThresh, ExpectedAnisoEnableThresh, 1.e-5f));
		TestTrue(TEXT("P1.3-A1: AnisoDisableWetnessThresh == 0.005"),
			FMath::IsNearlyEqual(TourWeather::Constants::AnisoDisableWetnessThresh, ExpectedAnisoDisableThresh, 1.e-5f));

		// Pure hysteresis state machine checks
		TestFalse(TEXT("P1.3-A1: Dry road (0.0) disables aniso"),
			TourWeather::ResolveAnisotropicMaterialsGate(0.0f, false, false));
		TestFalse(TEXT("P1.3-A1: Rising mid-band (0.010 from off) stays off"),
			TourWeather::ResolveAnisotropicMaterialsGate(MidHysteresisWetness, false, false));
		TestTrue(TEXT("P1.3-A1: Crossing upper threshold (0.016 from off) enables aniso"),
			TourWeather::ResolveAnisotropicMaterialsGate(0.016f, false, false));
		TestTrue(TEXT("P1.3-A1: Falling mid-band (0.010 from on) stays on (hysteresis)"),
			TourWeather::ResolveAnisotropicMaterialsGate(MidHysteresisWetness, false, true));
		TestFalse(TEXT("P1.3-A1: Falling to lower threshold (0.005 from on) disables aniso"),
			TourWeather::ResolveAnisotropicMaterialsGate(ExpectedAnisoDisableThresh, false, true));
		TestFalse(TEXT("P1.3-A1: Showroom forces aniso off even at high wetness"),
			TourWeather::ResolveAnisotropicMaterialsGate(0.95f, true, true));

		// Live CVar toggle, zero steady-state redundant writes, and clean restore
		if (IConsoleVariable* AnisoVar = IConsoleManager::Get().FindConsoleVariable(TEXT("r.AnisotropicMaterials")))
		{
			const int32 OrigVal = AnisoVar->GetInt();
			UTourWeatherSubsystem* WxSub = NewObject<UTourWeatherSubsystem>(GetTransientPackage());
			if (TestNotNull(TEXT("P1.3-A1: Transient UTourWeatherSubsystem constructed"), WxSub))
			{
				WxSub->ApplyAnisotropicMaterialsGateForTest(0.0f, false);
				TestFalse(TEXT("P1.3-A1: Dry track disables gate"), WxSub->IsAnisotropicMaterialsGateEnabled());
				if ((AnisoVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode)
				{
					TestEqual(TEXT("P1.3-A1: r.AnisotropicMaterials CVar == 0 on dry track"), AnisoVar->GetInt(), 0);
				}

				const uint64 WritesAfterDry = WxSub->GetAnisoCvarWriteCount();
				for (int32 F = 0; F < 10; ++F)
				{
					WxSub->ApplyAnisotropicMaterialsGateForTest(0.0f, false);
				}
				TestEqual(TEXT("P1.3-A1: Steady-state dry frames emit 0 redundant CVar writes"),
					WxSub->GetAnisoCvarWriteCount(), WritesAfterDry);

				// DryToRain crossing above 0.015 enables aniso cleanly
				WxSub->ApplyAnisotropicMaterialsGateForTest(0.02f, false);
				TestTrue(TEXT("P1.3-A1: DryToRain > 0.015 enables gate"), WxSub->IsAnisotropicMaterialsGateEnabled());
				if ((AnisoVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode)
				{
					TestEqual(TEXT("P1.3-A1: r.AnisotropicMaterials CVar == 1 when wet"), AnisoVar->GetInt(), 1);
				}

				// Showroom isolation immediately disables aniso
				WxSub->ApplyAnisotropicMaterialsGateForTest(0.95f, true);
				TestFalse(TEXT("P1.3-A1: Showroom forces gate off"), WxSub->IsAnisotropicMaterialsGateEnabled());

				WxSub->RestoreAnisotropicMaterialsGateForTest();
				if ((AnisoVar->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode)
				{
					TestEqual(TEXT("P1.3-A1: Restore returns r.AnisotropicMaterials to original value"),
						AnisoVar->GetInt(), OrigVal);
				}
			}
		}
	}

	// =========================================================================
	// 2. P1.3-A2: Silverstone SM_VenueWire_* VSM Shadow Alignment Contract
	// =========================================================================
	{
		FString VenueSrc;
		const FString VenuePath = FPaths::ProjectDir() / TEXT("Source/UnrealTour/Track/CircuitVenue.cpp");
		if (TestTrue(TEXT("P1.3-A2: Read CircuitVenue.cpp"), FFileHelper::LoadFileToString(VenueSrc, *VenuePath)))
		{
			TestTrue(TEXT("P1.3-A2: CircuitVenue disables VSM shadow on StructWire (!bIsNearTerrain && !bIsWire)"),
				VenueSrc.Contains(TEXT("Comp->SetCastShadow(!bIsNearTerrain && !bIsWire);")));
			TestTrue(TEXT("P1.3-A2: CircuitVenue sets 1100 m cached max draw distance on StructWire"),
				VenueSrc.Contains(TEXT("SilverstoneWireMaxDrawDistanceCm = 110000.0f")) &&
				VenueSrc.Contains(TEXT("Comp->SetCachedMaxDrawDistance(SilverstoneWireMaxDrawDistanceCm);")));
		}
	}

	// =========================================================================
	// 3. P1.3-A3: M_TireWetSpray 256x256 LUT & Overdraw-Aware Pack Quota
	// =========================================================================
	{
		using namespace TourTireEffects;
		using namespace TourTireEffects::Constants;

		TestTrue(TEXT("P1.3-A3: WetSprayMaxScreenRadRatio tightened into [0.18, 0.20]"),
			WetSprayMaxScreenRadRatio >= MinAllowedScreenRadRatio - 1.e-5f &&
			WetSprayMaxScreenRadRatio <= MaxAllowedScreenRadRatio + 1.e-5f);
		TestEqual(TEXT("P1.3-A3: WetSprayCongestedActivePoolCap == 1050"),
			WetSprayCongestedActivePoolCap, ExpectedCongestedPoolCap);

		// Pack density quota invariants
		const FWetSprayPackQuota FocusInPack = EvaluateWetSprayPackQuota(true, 7, INDEX_NONE, false, MaxWetSprayPuffs);
		TestTrue(TEXT("P1.3-A3: Focus car keeps 100% spawn & radius even in 7-car congested pack"),
			FMath::IsNearlyEqual(FocusInPack.SpawnRateScale, 1.0f, 1.e-4f) &&
			FMath::IsNearlyEqual(FocusInPack.VortexRadiusScale, 1.0f, 1.e-4f) &&
			!FocusInPack.bSkipEmission &&
			FocusInPack.EffectivePoolCap == ExpectedCongestedPoolCap);

		const FWetSprayPackQuota NearestRival0 = EvaluateWetSprayPackQuota(false, 6, 0, false, MaxWetSprayPuffs);
		const FWetSprayPackQuota NearestRival1 = EvaluateWetSprayPackQuota(false, 6, 1, false, MaxWetSprayPuffs);
		TestTrue(TEXT("P1.3-A3: Nearest 2 forward rivals keep 100% full wet spray volume"),
			FMath::IsNearlyEqual(NearestRival0.SpawnRateScale, 1.0f, 1.e-4f) &&
			FMath::IsNearlyEqual(NearestRival0.VortexRadiusScale, 1.0f, 1.e-4f) &&
			FMath::IsNearlyEqual(NearestRival1.SpawnRateScale, 1.0f, 1.e-4f) &&
			FMath::IsNearlyEqual(NearestRival1.VortexRadiusScale, 1.0f, 1.e-4f));

		const FWetSprayPackQuota MidPackRival = EvaluateWetSprayPackQuota(false, 6, 3, false, MaxWetSprayPuffs);
		TestTrue(TEXT("P1.3-A3: 4th forward rival in dense pack tapers spawn rate and vortex radius"),
			MidPackRival.SpawnRateScale < 0.75f && MidPackRival.SpawnRateScale > 0.30f &&
			MidPackRival.VortexRadiusScale < 0.85f && MidPackRival.VortexRadiusScale >= 0.60f &&
			!MidPackRival.bSkipEmission);

		const FWetSprayPackQuota BehindCamRival = EvaluateWetSprayPackQuota(false, 6, INDEX_NONE, true, MaxWetSprayPuffs);
		TestTrue(TEXT("P1.3-A3: Rival strictly behind camera skips wet spray emission"),
			BehindCamRival.bSkipEmission && FMath::IsNearlyZero(BehindCamRival.SpawnRateScale));

		const FWetSprayPackQuota LightTraffic = EvaluateWetSprayPackQuota(false, 2, 1, false, MaxWetSprayPuffs);
		TestEqual(TEXT("P1.3-A3: Light traffic (< 4 rivals) keeps full quality pool budget"),
			LightTraffic.EffectivePoolCap, MaxWetSprayPuffs);

		const FWetSprayPackQuota LowPresetPack = EvaluateWetSprayPackQuota(true, 6, INDEX_NONE, false, 512);
		TestEqual(TEXT("P1.3-A3: Congested cap never exceeds lower quality preset budget"),
			LowPresetPack.EffectivePoolCap, 512);

		// Baked 256x256 T_TireWetSpray_NoiseLUT asset verification
		UTexture2D* NoiseLut = LoadObject<UTexture2D>(nullptr, WetSprayNoiseLutPath);
		if (TestNotNull(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT.uasset loads cleanly"), NoiseLut))
		{
			const FIntPoint Sz = (NoiseLut->GetSizeX() > 0 && NoiseLut->GetSizeY() > 0)
				? FIntPoint(NoiseLut->GetSizeX(), NoiseLut->GetSizeY())
				: NoiseLut->GetImportedSize();
			TestEqual(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT width == 256"), Sz.X, ExpectedLutDimension);
			TestEqual(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT height == 256"), Sz.Y, ExpectedLutDimension);
			TestFalse(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT is linear (SRGB == false)"), NoiseLut->SRGB != 0);
			TestEqual(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT uses uncompressed RGBA8 (TC_VectorDisplacementmap)"),
				int32(NoiseLut->CompressionSettings.GetValue()), int32(TC_VectorDisplacementmap));
			TestEqual(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT AddressX == TA_Wrap"),
				int32(NoiseLut->AddressX.GetValue()), int32(TA_Wrap));
			TestEqual(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT AddressY == TA_Wrap"),
				int32(NoiseLut->AddressY.GetValue()), int32(TA_Wrap));
			TestTrue(TEXT("P1.3-A3: T_TireWetSpray_NoiseLUT NeverStream == true"), NoiseLut->NeverStream != 0);
		}

		// M_TireWetSpray LUT wiring, Wave 4 volumetric lit/shadowed translucency & zero legacy sin/cos FBM
		UMaterial* SprayMat = LoadObject<UMaterial>(nullptr, WetSprayMaterialPath);
		if (TestNotNull(TEXT("P1.3-A3: M_TireWetSpray loads cleanly"), SprayMat))
		{
			TestEqual(TEXT("P1.3-A3: M_TireWetSpray keeps BLEND_Translucent"),
				int32(SprayMat->GetBlendMode()), int32(BLEND_Translucent));
			TestTrue(TEXT("Visuals 3.0 Wave 4: M_TireWetSpray uses MSM_DefaultLit volumetric shading"),
				SprayMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
			TestEqual(TEXT("Visuals 3.0 Wave 4: M_TireWetSpray uses TLM_VolumetricPerVertexDirectional"),
				int32(SprayMat->TranslucencyLightingMode), int32(TLM_VolumetricPerVertexDirectional));
			TestFalse(TEXT("P1.3-A3: M_TireWetSpray keeps OutputTranslucentVelocity == false"),
				SprayMat->bOutputTranslucentVelocity != 0);

			UTexture* BoundNoise = nullptr;
			const bool bHasNoiseParam = SprayMat->GetTextureParameterDefaultValue(
				FHashedMaterialParameterInfo(TEXT("SprayNoiseLUT")), BoundNoise);
			TestTrue(TEXT("P1.3-A3: M_TireWetSpray binds SprayNoiseLUT to T_TireWetSpray_NoiseLUT"),
				bHasNoiseParam && BoundNoise == NoiseLut);

			bool bHasLutSample = false;
			bool bHasLegacySinFbm = false;
			for (const UMaterialExpression* Expr : SprayMat->GetExpressions())
			{
				if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
				{
					if (Custom->Code.Contains(TEXT("Texture2DSampleLevel(NoiseLut, NoiseLutSampler")))
					{
						bHasLutSample = true;
					}
					if (Custom->Code.Contains(TEXT("sin(wp.x * 3.1")) || Custom->Code.Contains(TEXT("sin(sp.x * 5.3")))
					{
						bHasLegacySinFbm = true;
					}
				}
			}
			TestTrue(TEXT("P1.3-A3: M_TireWetSpray samples T_TireWetSpray_NoiseLUT via Texture2DSampleLevel"), bHasLutSample);
			TestFalse(TEXT("P1.3-A3: M_TireWetSpray removed legacy 20+ sin/cos procedural FBM"), bHasLegacySinFbm);
		}
	}

	// =========================================================================
	// 4. P1.3-B1: M_PP_RainLens 256x256 Coprime Voronoi LUT Verification
	// =========================================================================
	{
		UTexture2D* VoronoiLut = LoadObject<UTexture2D>(nullptr, TourWeather::Constants::RainLensVoronoiLutPath);
		if (TestNotNull(TEXT("P1.3-B1: T_RainLens_VoronoiLUT.uasset loads cleanly"), VoronoiLut))
		{
			const FIntPoint Sz = (VoronoiLut->GetSizeX() > 0 && VoronoiLut->GetSizeY() > 0)
				? FIntPoint(VoronoiLut->GetSizeX(), VoronoiLut->GetSizeY())
				: VoronoiLut->GetImportedSize();
			TestEqual(TEXT("P1.3-B1: T_RainLens_VoronoiLUT width == 256"), Sz.X, ExpectedLutDimension);
			TestEqual(TEXT("P1.3-B1: T_RainLens_VoronoiLUT height == 256"), Sz.Y, ExpectedLutDimension);
			TestFalse(TEXT("P1.3-B1: T_RainLens_VoronoiLUT is linear (SRGB == false)"), VoronoiLut->SRGB != 0);
			TestEqual(TEXT("P1.3-B1: T_RainLens_VoronoiLUT uses uncompressed RGBA8 (TC_VectorDisplacementmap)"),
				int32(VoronoiLut->CompressionSettings.GetValue()), int32(TC_VectorDisplacementmap));
			TestEqual(TEXT("P1.3-B1: T_RainLens_VoronoiLUT AddressX == TA_Wrap"),
				int32(VoronoiLut->AddressX.GetValue()), int32(TA_Wrap));
			TestEqual(TEXT("P1.3-B1: T_RainLens_VoronoiLUT AddressY == TA_Wrap"),
				int32(VoronoiLut->AddressY.GetValue()), int32(TA_Wrap));
			TestTrue(TEXT("P1.3-B1: T_RainLens_VoronoiLUT NeverStream == true"), VoronoiLut->NeverStream != 0);
		}

		UMaterial* LensMat = LoadObject<UMaterial>(nullptr, TourWeather::Constants::RainLensMatPath);
		if (TestNotNull(TEXT("P1.3-B1: M_PP_RainLens loads cleanly"), LensMat))
		{
			TestEqual(TEXT("P1.3-B1: M_PP_RainLens preserves MD_PostProcess"),
				int32(LensMat->MaterialDomain), int32(MD_PostProcess));

			UTexture* BoundVoronoi = nullptr;
			const bool bHasVoronoiParam = LensMat->GetTextureParameterDefaultValue(
				FHashedMaterialParameterInfo(TEXT("RainLensVoronoiLUT")), BoundVoronoi);
			TestTrue(TEXT("P1.3-B1: M_PP_RainLens binds RainLensVoronoiLUT to T_RainLens_VoronoiLUT"),
				bHasVoronoiParam && BoundVoronoi == VoronoiLut);

			int32 SceneTexCount = 0;
			bool bHasVoronoiLutSample = false;
			bool bHasGatedLookup = false;
			bool bHasRuntimeVoronoiLoop = false;
			bool bHasAtan2 = false;
			for (const UMaterialExpression* Expr : LensMat->GetExpressions())
			{
				if (Cast<UMaterialExpressionSceneTexture>(Expr) != nullptr)
				{
					++SceneTexCount;
				}
				if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
				{
					if (Custom->Code.Contains(TEXT("Texture2DSampleLevel(VoronoiLut, VoronoiLutSampler")))
					{
						bHasVoronoiLutSample = true;
					}
					if (Custom->Code.Contains(TEXT("SceneTextureLookup(ViewportUVToSceneTextureUV")))
					{
						bHasGatedLookup = true;
					}
					if (Custom->Code.Contains(TEXT("VoronoiDrops(")))
					{
						bHasRuntimeVoronoiLoop = true;
					}
					if (Custom->Code.Contains(TEXT("atan2(")))
					{
						bHasAtan2 = true;
					}
				}
			}
			TestEqual(TEXT("P1.3-B1: M_PP_RainLens preserves strictly 1 SceneTexture node"), SceneTexCount, 1);
			TestTrue(TEXT("P1.3-B1: M_PP_RainLens samples T_RainLens_VoronoiLUT"), bHasVoronoiLutSample);
			TestTrue(TEXT("P1.3-B1: M_PP_RainLens preserves gated SceneTextureLookup refraction & bokeh"), bHasGatedLookup);
			TestFalse(TEXT("P1.3-B1: M_PP_RainLens eliminates runtime VoronoiDrops neighborhood loops"), bHasRuntimeVoronoiLoop);
			TestFalse(TEXT("P1.3-B1: M_PP_RainLens keeps zero atan2 calls"), bHasAtan2);
		}
	}

	// =========================================================================
	// 5. P1.3-B2: Streaming Amortization & Complete Prewarmer Audit
	// =========================================================================
	{
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));
		FConfigFile ScalabilityIni;
		ScalabilityIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultScalability.ini"));

		int32 PoolSize = 0, Amortize = 0, MaxTex = 0, MaxTemp = 0;
		TestTrue(TEXT("P1.3-B2: DefaultEngine preserves r.Streaming.PoolSize == 2048"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streaming.PoolSize"), PoolSize) &&
			PoolSize == ExpectedStreamPoolSizeMb);
		TestTrue(TEXT("P1.3-B2: DefaultEngine preserves r.Streaming.AmortizeCPUToGPUCopy == 1"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streaming.AmortizeCPUToGPUCopy"), Amortize) &&
			Amortize == 1);
		TestTrue(TEXT("P1.3-B2: DefaultEngine sets r.Streaming.MaxNumTexturesToStreamPerFrame == 4 (activates ShouldAmortizeMipCopies)"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streaming.MaxNumTexturesToStreamPerFrame"), MaxTex) &&
			MaxTex == ExpectedMaxTexPerFrame);
		TestTrue(TEXT("P1.3-B2: DefaultEngine caps r.Streaming.MaxTempMemoryAllowed == 16 MB"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.Streaming.MaxTempMemoryAllowed"), MaxTemp) &&
			MaxTemp == ExpectedMaxTempMemMb);

		int32 EpicMaxTex = 0, CineMaxTex = 0, EpicPool = 0;
		TestTrue(TEXT("P1.3-B2: DefaultScalability TextureQuality@3 keeps PoolSize == 2048"),
			ScalabilityIni.GetInt(TEXT("TextureQuality@3"), TEXT("r.Streaming.PoolSize"), EpicPool) &&
			EpicPool == ExpectedStreamPoolSizeMb);
		TestTrue(TEXT("P1.3-B2: DefaultScalability TextureQuality@3 sets MaxNumTexturesToStreamPerFrame == 4"),
			ScalabilityIni.GetInt(TEXT("TextureQuality@3"), TEXT("r.Streaming.MaxNumTexturesToStreamPerFrame"), EpicMaxTex) &&
			EpicMaxTex == ExpectedMaxTexPerFrame);
		TestTrue(TEXT("P1.3-B2: DefaultScalability TextureQuality@Cine sets MaxNumTexturesToStreamPerFrame == 4"),
			ScalabilityIni.GetInt(TEXT("TextureQuality@Cine"), TEXT("r.Streaming.MaxNumTexturesToStreamPerFrame"), CineMaxTex) &&
			CineMaxTex == ExpectedMaxTexPerFrame);

		// Verify FTourMenuPrewarmer queues audited Rain v2.1, Perf 1.3 LUT, VFX, and grass assets.
		FTourMenuPrewarmer Prewarmer;
		TourMenu::FMenuState Menu;
		TourSettings::FTourSettings Settings;
		TourSettings::ResetToDefaults(Settings);
		Prewarmer.Tick(Menu, Settings, 0.012f);

		const TCHAR* ExpectedQueuedAssets[] = {
			TEXT("/Game/Rendering/T_TireWetSpray_NoiseLUT.T_TireWetSpray_NoiseLUT"),
			TEXT("/Game/Rendering/T_RainLens_VoronoiLUT.T_RainLens_VoronoiLUT"),
			TEXT("/Game/Rendering/T_IES_GT3_Endurance.T_IES_GT3_Endurance"),
			TEXT("/Game/Surface/M_HeadlightHalo.M_HeadlightHalo"),
			TEXT("/Game/Surface/M_DynamicSkidmark.M_DynamicSkidmark"),
			TEXT("/Game/Surface/M_TireSmokePlume.M_TireSmokePlume"),
			TEXT("/Game/Surface/M_ExhaustBackfire.M_ExhaustBackfire"),
			TEXT("/Game/UnrealTour/VFX/NS_TourRainGPU.NS_TourRainGPU"),
			TEXT("/Game/UnrealTour/VFX/M_TourRainDropParticle.M_TourRainDropParticle"),
			TEXT("/Game/UnrealTour/VFX/T_RainRipple_4Ch.T_RainRipple_4Ch"),
			TEXT("/Game/Track/MI_CatchFenceWire.MI_CatchFenceWire"),
		};
		for (const TCHAR* AssetPath : ExpectedQueuedAssets)
		{
			TestTrue(FString::Printf(TEXT("P1.3-B2: TourMenuPrewarmer queues %s"), AssetPath),
				Prewarmer.IsAssetQueuedForTest(AssetPath));
		}
		Prewarmer.Reset();
	}

	return !HasAnyErrors();
}

#endif
