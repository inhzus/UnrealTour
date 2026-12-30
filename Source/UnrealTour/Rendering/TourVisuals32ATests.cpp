// TourVisuals32ATests.cpp — Visuals 3.2A Contract & Regression Tests:
//   1. HeavyRain far wet-road roughness floor >= 0.40 (> Epic MaxRoughnessToTraceClamp 0.36)
//   2. Per-GT3 chassis contact footprint specs & DBM_Translucent M_ContactAO wet-specular grounding
//   3. Showroom floor roughness continuity (< 0.28 HWRT cutoff) & FTourAtmosphereRecipeCache
//   4. Compact 64^3 R8 3D VolumeTexture (T_CloudVolume_64) & M_TourVolumetricClouds SkyLight NaN safety

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourLookDev.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Components/DecalComponent.h"
#include "Engine/VolumeTexture.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialExpressionVolumetricAdvancedMaterialOutput.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace TourVisuals32ATestInternal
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
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVisuals32ATest, "UnrealTour.Rendering.Visuals32A",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVisuals32ATest::RunTest(const FString&)
{
	using TourAtmosphere::ETourResolvedTimeOfDay;
	using TourAtmosphere::ETourWeather;
	using TourAtmosphere::FTourResolvedAtmosphere;
	using TourLookDev::FTourAtmosphereRecipe;
	using TourLookDev::FTourAtmosphereRecipeCache;
	using TourTrackRegistry::ETourCircuitId;

	// =========================================================================
	// 1. Far Wet-Road Roughness Fix (WET_PUDDLE_FAR_MIN_ROUGH = 0.40 > 0.36)
	// =========================================================================
	{
		const TCHAR* AsphaltPaths[4] = {
			TEXT("/Game/Track/M_Circuit.M_Circuit"),
			TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"),
			TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt"),
			TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt"),
		};
		for (const TCHAR* Path : AsphaltPaths)
		{
			const UMaterial* Mat = LoadObject<UMaterial>(nullptr, Path);
			if (TestNotNull(FString::Printf(TEXT("Visuals32A: Load circuit asphalt %s"), Path), Mat))
			{
				const FString Hlsl = TourVisuals32ATestInternal::CollectCustomHlsl(Mat);
				TestTrue(FString::Printf(TEXT("Visuals32A: %s uses WET_PUDDLE_FAR_MIN_ROUGH=0.40"), Path),
					Hlsl.Contains(TEXT("max(0.4, wetFilmNearR)")) || Hlsl.Contains(TEXT("max(0.40, wetFilmNearR)")));
				TestFalse(FString::Printf(TEXT("Visuals32A: %s no longer uses stale 0.28 far roughness"), Path),
					Hlsl.Contains(TEXT("max(0.28, wetFilmNearR)")));
			}
		}
	}

	// =========================================================================
	// 2. Per-GT3 Chassis Contact Footprint Specs & M_ContactAO Wet Grounding
	// =========================================================================
	{
		const TArray<TourVehicleRegistry::FVehicleEntry>& Vehicles = TourVehicleRegistry::All();
		TestEqual(TEXT("Visuals32A: All 6 vehicles registered"), Vehicles.Num(), 6);

		for (const TourVehicleRegistry::FVehicleEntry& Entry : Vehicles)
		{
			const TourVehicleRegistry::FTourContactFootprintSpec& Fp = Entry.ContactFootprint;
			const bool bFitsBoxX = (FMath::Abs(Fp.CoreCenterXCm) + Fp.CoreHalfLengthCm) < 255.0f
				&& (FMath::Abs(Fp.FrontAxleXCm) + Fp.TirePatchHalfLengthCm) < 250.0f
				&& (FMath::Abs(Fp.RearAxleXCm) + Fp.TirePatchHalfLengthCm) < 250.0f;
			const bool bFitsBoxY = Fp.CoreHalfWidthCm < 120.0f
				&& (Fp.HalfTrackCm + Fp.TirePatchHalfWidthCm) < 125.0f;
			TestTrue(FString::Printf(TEXT("Visuals32A: %s ContactFootprint fits safely in 580x300 cm decal box"), Entry.Id),
				bFitsBoxX && bFitsBoxY && Fp.FrontAxleXCm > 80.0f && Fp.RearAxleXCm < -80.0f);
			TestTrue(FString::Printf(TEXT("Visuals32A: %s ContactFootprint enables wet-specular damping"), Entry.Id),
				Fp.WetSpecularDamp >= 0.9f && Fp.WetCoreOpacityBoost >= 0.15f && Fp.WetCoreOpacityBoost <= 0.30f);
		}

		// Mid-engine Huracan vs front-engine BMW M4 must have distinct longitudinal CG offsets
		const auto& HuracanFp = TourVehicleRegistry::ByKind(ETourVehicleId::HuracanGt3).ContactFootprint;
		const auto& BmwFp = TourVehicleRegistry::ByKind(ETourVehicleId::BmwM4Gt3).ContactFootprint;
		TestTrue(TEXT("Visuals32A: Mid-engine Huracan core center sits >25 cm ahead of front-engine BMW M4"),
			HuracanFp.CoreCenterXCm > BmwFp.CoreCenterXCm + 25.0f);

		// Verify M_ContactAO asset uses DBM_Translucent + wet-specular damping parameters
		UMaterial* ContactMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Surface/M_ContactAO.M_ContactAO"));
		if (TestNotNull(TEXT("Visuals32A: Load /Game/Surface/M_ContactAO"), ContactMat))
		{
			TestEqual(TEXT("Visuals32A: M_ContactAO domain == MD_DeferredDecal"),
				ContactMat->MaterialDomain, TEnumAsByte<EMaterialDomain>(MD_DeferredDecal));
			TestEqual(TEXT("Visuals32A: M_ContactAO blend mode == BLEND_Translucent"),
				ContactMat->BlendMode, TEnumAsByte<EBlendMode>(BLEND_Translucent));
			TestEqual(TEXT("Visuals32A: M_ContactAO decal blend mode == DBM_Translucent"),
				ContactMat->DecalBlendMode, TEnumAsByte<EDecalBlendMode>(DBM_Translucent));
			const FString ContactHlsl = TourVisuals32ATestInternal::CollectCustomHlsl(ContactMat);
			TestTrue(TEXT("Visuals32A: M_ContactAO shader drives wet roughness & specular damping"),
				ContactHlsl.Contains(TEXT("outRough")) && ContactHlsl.Contains(TEXT("outSpec"))
				&& ContactHlsl.Contains(TEXT("CoreBounds")));

			// Verify ApplyCarGroundingFootprint sets 1:1 cm box and pushes exact MID parameters
			UDecalComponent* Decal = NewObject<UDecalComponent>(GetTransientPackage());
			Decal->SetDecalMaterial(ContactMat);
			FTourLookDev::ApplyCarGroundingFootprint(Decal, HuracanFp);
			TestTrue(TEXT("Visuals32A: ApplyCarGroundingFootprint locks 1:1 scale & (0,0,-50) origin"),
				Decal->GetRelativeScale3D().Equals(FVector::OneVector, 1.e-4) &&
				Decal->GetRelativeLocation().Equals(FVector(0.0, 0.0, -50.0), 1.e-3));
			UMaterialInstanceDynamic* MID = Cast<UMaterialInstanceDynamic>(Decal->GetDecalMaterial());
			if (TestNotNull(TEXT("Visuals32A: ApplyCarGroundingFootprint creates/updates MID"), MID))
			{
				FLinearColor CoreVal = FLinearColor::Black;
				FLinearColor AxleVal = FLinearColor::Black;
				TestTrue(TEXT("Visuals32A: MID ChassisCoreBounds matches Huracan spec"),
					MID->GetVectorParameterValue(TEXT("ChassisCoreBounds"), CoreVal)
					&& FMath::IsNearlyEqual(CoreVal.R, HuracanFp.CoreCenterXCm, 1.e-3f)
					&& FMath::IsNearlyEqual(CoreVal.G, HuracanFp.CoreHalfLengthCm, 1.e-3f));
				TestTrue(TEXT("Visuals32A: MID AxleLayout matches Huracan spec"),
					MID->GetVectorParameterValue(TEXT("AxleLayout"), AxleVal)
					&& FMath::IsNearlyEqual(AxleVal.R, HuracanFp.FrontAxleXCm, 1.e-3f)
					&& FMath::IsNearlyEqual(AxleVal.G, HuracanFp.RearAxleXCm, 1.e-3f));
			}
		}
	}

	// =========================================================================
	// 3. Showroom Floor Roughness Continuity & Atmosphere Recipe Cache
	// =========================================================================
	{
		TestTrue(TEXT("Visuals32A: ShowroomMaxRoughnessToTraceReflections stays 0.28f"),
			FMath::IsNearlyEqual(FTourLookDev::ShowroomMaxRoughnessToTraceReflections, 0.28f, 1.e-4f));

		const UMaterial* FloorMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Surface/M_ShowroomFloor.M_ShowroomFloor"));
		if (TestNotNull(TEXT("Visuals32A: Load /Game/Surface/M_ShowroomFloor"), FloorMat))
		{
			const FString FloorHlsl = TourVisuals32ATestInternal::CollectCustomHlsl(FloorMat);
			TestTrue(TEXT("Visuals32A: M_ShowroomFloor clamps slab face cleanly below 0.28 HWRT cutoff (0.232..0.274)"),
				FloorHlsl.Contains(TEXT("0.232, 0.274")));
			TestFalse(TEXT("Visuals32A: M_ShowroomFloor no longer straddles 0.28 with 0.29 +/- 0.06"),
				FloorHlsl.Contains(TEXT("0.29 + (Macro - 0.5)")));
		}

		// FTourAtmosphereRecipeCache behavior
		FTourAtmosphereRecipeCache Cache;
		FTourResolvedAtmosphere AtmosA;
		AtmosA.TimeOfDay = ETourResolvedTimeOfDay::Noon;
		AtmosA.Weather = ETourWeather::Clear;

		const FTourAtmosphereRecipe& First = Cache.Resolve(ETourCircuitId::SilverstoneGP, AtmosA, true);
		TestEqual(TEXT("Visuals32A: First cache Resolve builds once"), Cache.BuildCount, uint64(1));

		const FTourAtmosphereRecipe& Second = Cache.Resolve(ETourCircuitId::SilverstoneGP, AtmosA, true);
		TestEqual(TEXT("Visuals32A: Repeated identical Resolve hits cache (BuildCount == 1)"), Cache.BuildCount, uint64(1));
		TestTrue(TEXT("Visuals32A: Cached recipe matches BuildAtmosphereRecipe exactly"),
			FMath::IsNearlyEqual(Second.OnTrackBloomIntensity, First.OnTrackBloomIntensity, 1.e-6f));

		// Circuit change invalidates cache
		Cache.Resolve(ETourCircuitId::SpaFrancorchamps, AtmosA, true);
		TestEqual(TEXT("Visuals32A: Circuit change triggers rebuild (BuildCount == 2)"), Cache.BuildCount, uint64(2));

		// Cloud toggle invalidates cache
		Cache.Resolve(ETourCircuitId::SpaFrancorchamps, AtmosA, false);
		TestEqual(TEXT("Visuals32A: Cloud toggle triggers rebuild (BuildCount == 3)"), Cache.BuildCount, uint64(3));

		// Custom solar arc elevation change invalidates cache
		FTourResolvedAtmosphere AtmosArc = AtmosA;
		AtmosArc.bUseCustomSolarArc = true;
		AtmosArc.SolarElevationDeg = 8.0f;
		const FTourAtmosphereRecipe& ArcRecipe = Cache.Resolve(ETourCircuitId::SpaFrancorchamps, AtmosArc, false);
		TestEqual(TEXT("Visuals32A: Solar arc change triggers rebuild (BuildCount == 4)"), Cache.BuildCount, uint64(4));
		const FTourAtmosphereRecipe DirectArc = FTourLookDev::BuildAtmosphereRecipe(ETourCircuitId::SpaFrancorchamps, AtmosArc, false);
		TestTrue(TEXT("Visuals32A: Cached solar arc recipe equals direct build"),
			FMath::IsNearlyEqual(ArcRecipe.SunPitchDeg, DirectArc.SunPitchDeg, 1.e-5f));
	}

	// =========================================================================
	// 4. Compact 64^3 3D VolumeTexture (T_CloudVolume_64) & Cloud NaN Safety
	// =========================================================================
	{
		const UVolumeTexture* VolTex = LoadObject<UVolumeTexture>(nullptr, TEXT("/Game/Rendering/Clouds/T_CloudVolume_64.T_CloudVolume_64"));
		if (TestNotNull(TEXT("Visuals32A: Load 3D VolumeTexture /Game/Rendering/Clouds/T_CloudVolume_64"), VolTex))
		{
			TestEqual(TEXT("Visuals32A: T_CloudVolume_64 AddressMode == TA_Wrap"),
				VolTex->AddressMode, TEnumAsByte<TextureAddress>(TA_Wrap));
			TestFalse(TEXT("Visuals32A: T_CloudVolume_64 is linear (sRGB == false)"), VolTex->SRGB);
			TestTrue(TEXT("Visuals32A: T_CloudVolume_64 NeverStream == true"), VolTex->NeverStream);
			TestEqual(TEXT("Visuals32A: T_CloudVolume_64 CompressionSettings == TC_Grayscale (R8)"),
				VolTex->CompressionSettings, TEnumAsByte<TextureCompressionSettings>(TC_Grayscale));
#if WITH_EDITORONLY_DATA
			TestEqual(TEXT("Visuals32A: T_CloudVolume_64 Source Width == 64"), static_cast<int32>(VolTex->Source.GetSizeX()), 64);
			TestEqual(TEXT("Visuals32A: T_CloudVolume_64 Source Height == 64"), static_cast<int32>(VolTex->Source.GetSizeY()), 64);
			TestEqual(TEXT("Visuals32A: T_CloudVolume_64 Source Depth == 64"), static_cast<int32>(VolTex->Source.GetNumSlices()), 64);
#endif
			const int64 MemBytes = VolTex->CalcTextureMemorySizeEnum(TMC_AllMips);
			TestTrue(FString::Printf(TEXT("Visuals32A: T_CloudVolume_64 memory (%lld B) fits <= 320 KB compact budget"), MemBytes),
				MemBytes >= 0 && MemBytes <= 320 * 1024);
		}

		const UMaterial* CloudMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Rendering/Clouds/M_TourVolumetricClouds.M_TourVolumetricClouds"));
		if (TestNotNull(TEXT("Visuals32A: Load /Game/Rendering/Clouds/M_TourVolumetricClouds"), CloudMat))
		{
			const FString CloudHlsl = TourVisuals32ATestInternal::CollectCustomHlsl(CloudMat);
			TestTrue(TEXT("Visuals32A: M_TourVolumetricClouds samples 3D VolumeTexture via Texture3DSampleLevel"),
				CloudHlsl.Contains(TEXT("Texture3DSampleLevel")));
			TestTrue(TEXT("Visuals32A: M_TourVolumetricClouds preserves isfinite() guards"),
				CloudHlsl.Contains(TEXT("isfinite(volCoarse)")) && CloudHlsl.Contains(TEXT("isfinite(rawExt)")));

			// Verify VolumetricAdvancedMaterialOutput ConservativeDensity remains unconnected (UE 5.9 SkyLight NaN fix)
			bool bFoundVolAdv = false;
			for (const UMaterialExpression* Expr : CloudMat->GetExpressions())
			{
				if (const UMaterialExpressionVolumetricAdvancedMaterialOutput* VolAdv =
					Cast<UMaterialExpressionVolumetricAdvancedMaterialOutput>(Expr))
				{
					bFoundVolAdv = true;
					TestFalse(TEXT("Visuals32A: VolumetricAdvancedOutput ConservativeDensity stays unconnected (SkyLight NaN guard)"),
						VolAdv->ConservativeDensity.IsConnected());
				}
			}
			TestTrue(TEXT("Visuals32A: M_TourVolumetricClouds contains VolumetricAdvancedMaterialOutput"), bFoundVolAdv);
		}
	}

	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
