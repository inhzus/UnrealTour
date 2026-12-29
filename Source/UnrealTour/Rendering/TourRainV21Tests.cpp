// TourRainV21Tests.cpp — Item 484 (Rain Visuals v2.1 Option C Ultra Wave 1)
//
// Dedicated regression & contract guardrails for Wave 1 deliverables:
//   - Q2: Physical horizontal URectLightComponent taillight reflection bar(s) across all 6 cars
//         (zero legacy -34 deg downward circular USpotLightComponent, separated brake & 4 Hz FIA
//          rain-light drive, zero idle red floor wash, physical inverse-squared falloff)
//   - Q3 Ultra: UE 5.9 native Niagara GPU particle rain (NS_TourRainGPU, 4 GPUComputeSim emitters,
//         20,000 Ultra particle budget, >= 1,200 GPU collision micro-splashes, zero floating white-W
//         SplashMist billboards, bVisibleInRayTracing = false / MSM_UNLIT, Clear & Showroom +0.00 ms)
//   - Q4 Asset Prep: Lagarde 4-channel 2D wave-equation concentric ripple texture T_RainRipple_4Ch
//         (512x512 linear uncompressed RGBA8, sRGB=false, Wrap UV, bilinear)

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourWeatherSubsystem.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"

#include "Components/RectLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Engine/Texture2D.h"
#include "Materials/Material.h"
#include "NiagaraComponent.h"
#include "NiagaraEmitter.h"
#include "NiagaraSystem.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRainV21Q2RectTaillightsTest, "UnrealTour.Visuals.RainV21.Q2HorizontalRectTaillights",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourRainV21Q2RectTaillightsTest::RunTest(const FString&)
{
	// 1. All 6 vehicles resolve physical horizontal URectLight specs (single full-width bar for SU7 & 992,
	//    symmetric dual narrow bars for Huracan, AMG, BMW M4, McLaren 720S; pitch strictly in [-6..0] deg).
	struct FExpectedBarLayout
	{
		ETourVehicleId Id;
		bool bDualBars;
		float MinWidthCm;
		float MaxWidthCm;
	};
	const FExpectedBarLayout Expected[] = {
		{ ETourVehicleId::Su7Ultra,          false, 130.0f, 175.0f },
		{ ETourVehicleId::Porsche992Gt3R,    false, 130.0f, 170.0f },
		{ ETourVehicleId::HuracanGt3,        true,   34.0f,  60.0f },
		{ ETourVehicleId::MercedesAmgGt3Evo, true,   36.0f,  60.0f },
		{ ETourVehicleId::BmwM4Gt3,          true,   36.0f,  60.0f },
		{ ETourVehicleId::McLaren720SGt3,    true,   34.0f,  60.0f },
	};

	for (const FExpectedBarLayout& E : Expected)
	{
		const ATourCarBody::FTourRearTaillightRectSpec Spec = ATourCarBody::ResolveRearTaillightRectSpec(E.Id);
		TestEqual(TEXT("Q2: Single vs dual bar matches real vehicle taillight geometry"), Spec.bDualBars, E.bDualBars);
		TestTrue(TEXT("Q2: Horizontal source width fits real lamp cluster"),
			Spec.SourceWidthCm >= E.MinWidthCm && Spec.SourceWidthCm <= E.MaxWidthCm);
		TestTrue(TEXT("Q2: Slim vertical height in [3.5, 6.5] cm"),
			Spec.SourceHeightCm >= 3.5f && Spec.SourceHeightCm <= 6.5f);
		TestTrue(TEXT("Q2: Low grazing rear pitch strictly in [-6, 0] deg (eliminates -34 deg floor disc)"),
			Spec.PitchDeg <= 0.0f && Spec.PitchDeg >= -6.0f);
		TestTrue(TEXT("Q2: Full SpecularScale (== 1.0) and restrained DiffuseScale (<= 0.08, >= 12:1 spec:diff ratio)"),
			Spec.SpecularScale >= 0.99f && Spec.DiffuseScale <= 0.08f && (Spec.SpecularScale / FMath::Max(Spec.DiffuseScale, 0.001f)) >= 12.0f);
		TestTrue(TEXT("Q2: Mounted rearward behind chassis CG (X < -180 cm)"), Spec.LocalOffsetCm.X < -180.0);
	}

	// 2. Separated Brake & 4 Hz FIA Rain-Light drive: strictly 0 when stationary unbraked & strobe OFF.
	TestEqual(TEXT("Q2: Stationary unbraked GT3 with strobe OFF produces 0.0 cd (no idle red floor)"),
		ATourCarBody::ComputeRearTaillightRectIntensityCandelas(0.0f, 0.0f, true, true, true), 0.0f);
	TestEqual(TEXT("Q2: SU7 EV ignores GT3 4 Hz rain strobe when unbraked (0.0 cd)"),
		ATourCarBody::ComputeRearTaillightRectIntensityCandelas(0.0f, 1.0f, false, true, false), 0.0f);
	const float Gt3StrobeCd = ATourCarBody::ComputeRearTaillightRectIntensityCandelas(0.0f, 1.0f, true, true, true);
	const float Gt3BrakeCd  = ATourCarBody::ComputeRearTaillightRectIntensityCandelas(1.0f, 0.0f, true, true, true);
	TestTrue(TEXT("Q2: GT3 4 Hz rain strobe ON-pulse emits restrained specular glint (> 0, < full brake)"),
		Gt3StrobeCd > 0.2f && Gt3StrobeCd < Gt3BrakeCd);
	TestTrue(TEXT("Q2: Full braking exceeds rain-strobe-only intensity"), Gt3BrakeCd > Gt3StrobeCd * 2.0f);

	// 3. Component-level check on ATourCarBody: URectLightComponent(s) with bUseInverseSquaredFalloff=true,
	//    ELightUnits::Candelas, zero legacy RearCrimsonBounceLight USpotLightComponent.
	ATourCarBody* Gt3Body = NewObject<ATourCarBody>(GetTransientPackage());
	Gt3Body->SetRequestedVehicle(TourVehicleRegistry::Find(TEXT("GT3")));
	// Stationary unbraked with strobe OFF -> rear rect lights strictly inactive!
	Gt3Body->SetWeatherLightingState(0, true, 1.0f, 2.6f, false, -1.0f, 0.0f, true, 0.0f, true, 0.0f, 0.0f);
	TestFalse(TEXT("Q2: Stationary unbraked car in rain (strobe OFF) keeps rear RectLights inactive"),
		Gt3Body->IsRearCrimsonBounceActive());

	// Braking -> spawns physical horizontal URectLightComponent(s) with inverse-squared Candelas!
	Gt3Body->SetWeatherLightingState(0, true, 1.0f, 2.6f, false, -1.0f, 40.0f, true, 1.0f, true, 1.0f, 0.0f);
	TestTrue(TEXT("Q2: Braking in rain activates horizontal rear URectLightComponent(s)"),
		Gt3Body->IsRearCrimsonBounceActive());
	TestTrue(TEXT("Q2: At least 1 URectLightComponent created"), Gt3Body->GetRearTaillightRectLightCount() >= 1);
	if (const URectLightComponent* Rect = Gt3Body->GetRearTaillightRectLight(0))
	{
		TestEqual(TEXT("Q2: Rear RectLight uses physical inverse-squared ELightUnits::Candelas"),
			int32(Rect->IntensityUnits), int32(ELightUnits::Candelas));
		TestTrue(TEXT("Q2: Rear RectLight physical bar height in [3.5, 6.5] cm"),
			Rect->SourceHeight >= 3.5f && Rect->SourceHeight <= 6.5f);
		TestFalse(TEXT("Q2: Rear RectLight disables shadow maps"), Rect->CastShadows != 0);
		TestTrue(TEXT("Q2: Rear RectLight enables wet-road specular reflections"), Rect->bAffectReflection != 0);
		TestTrue(TEXT("Q2: Rear RectLight DiffuseScale restrained <= 0.08"), Rect->DiffuseScale <= 0.08f);
		TestTrue(TEXT("Q2: Rear RectLight SpecularScale == 1.0 (>= 12:1 spec:diff ratio)"),
			Rect->SpecularScale >= 0.99f && (Rect->SpecularScale / FMath::Max(Rect->DiffuseScale, 0.001f)) >= 12.0f);
		TestTrue(TEXT("Q2: Rear RectLight Pitch strictly in [-6, 0] deg"),
			Rect->GetRelativeRotation().Pitch <= 0.0f && Rect->GetRelativeRotation().Pitch >= -6.0f);
	}

	// Verify NO downward -34 deg RearCrimsonBounceLight USpotLightComponent exists anywhere on ATourCarBody.
	TArray<USpotLightComponent*> Spots;
	Gt3Body->GetComponents<USpotLightComponent>(Spots);
	for (const USpotLightComponent* Spot : Spots)
	{
		TestFalse(TEXT("Q2: Zero legacy RearCrimsonBounceLight USpotLightComponent on ATourCarBody"),
			Spot && Spot->GetName().Contains(TEXT("RearCrimson")));
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourRainV21Q3Q4NiagaraAndRippleAssetsTest, "UnrealTour.Visuals.RainV21.Q3NiagaraAndQ4RippleAssets",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourRainV21Q3Q4NiagaraAndRippleAssetsTest::RunTest(const FString&)
{
	using namespace TourWeather;
	using namespace TourWeather::Constants;

	// 1. Q3 Ultra spawn-rate budget & Clear/Showroom +0.00 ms zero-cost gate.
	{
		const FRainNiagaraSpawnRates DryRates = ComputeRainNiagaraSpawnRates(
			0.0f, TourSettings::EQualityPreset::Epic, false, false, false, false);
		const FRainNiagaraSpawnRates ShowroomRates = ComputeRainNiagaraSpawnRates(
			1.0f, TourSettings::EQualityPreset::Epic, true, false, false, false);
		const FRainNiagaraSpawnRates TopDownRates = ComputeRainNiagaraSpawnRates(
			1.0f, TourSettings::EQualityPreset::Epic, false, true, true, false);
		TestEqual(TEXT("Q3: Clear weather produces 0 Niagara spawn rate (+0.00 ms)"), DryRates.MidPerSec, 0.0f);
		TestEqual(TEXT("Q3: Showroom produces 0 Niagara spawn rate (+0.00 ms)"), ShowroomRates.MidPerSec, 0.0f);
		TestEqual(TEXT("Q3: TopDown showcase produces 0 Niagara spawn rate (+0.00 ms)"), TopDownRates.MidPerSec, 0.0f);

		const FRainNiagaraSpawnRates UltraRates = ComputeRainNiagaraSpawnRates(
			1.0f, TourSettings::EQualityPreset::Epic, false, false, false, false);
		// Expected steady-state active GPU particles:
		//   Near (0.60 s) + Mid (0.80 s) + Far (1.00 s) + Splash (0.24 s) ~= 20,000
		const float ActiveNear   = UltraRates.NearPerSec   * 0.60f;
		const float ActiveMid    = UltraRates.MidPerSec    * 0.80f;
		const float ActiveFar    = UltraRates.FarPerSec    * 1.00f;
		const float ActiveSplash = UltraRates.SplashPerSec * 0.24f;
		const float ActiveTotal  = ActiveNear + ActiveMid + ActiveFar + ActiveSplash;
		TestTrue(TEXT("Q3 Ultra: Total active GPU particles ~= 20,000 (>= 19,500)"), ActiveTotal >= 19500.0f);
		TestTrue(TEXT("Q3 Ultra: GPU collision micro-splashes >= 1,200"), ActiveSplash >= float(MinCollisionMicroSplashes));
		TestTrue(TEXT("Q3 Ultra: Aero wake deflection enabled at full strength (1.0)"),
			FMath::IsNearlyEqual(UltraRates.WakeStrength, 1.0f, 1e-4f));
	}

	// 2. Q3 Runtime ATourRainVolumeActor Niagara component zero-RT / zero-shadow hygiene & Clear deactivation.
	{
		ATourRainVolumeActor* RainActor = NewObject<ATourRainVolumeActor>(GetTransientPackage());
		if (TestNotNull(TEXT("Q3: ATourRainVolumeActor created"), RainActor))
		{
			RainActor->InitializeRainMesh();
			const UNiagaraComponent* NComp = RainActor->GetRainNiagaraComponent();
			if (TestNotNull(TEXT("Q3: RainNiagaraComp exists on ATourRainVolumeActor"), NComp))
			{
				TestFalse(TEXT("Q3: RainNiagaraComp bVisibleInRayTracing == false (0.000 ms HWRT BLAS)"),
					NComp->bVisibleInRayTracing != 0);
				TestFalse(TEXT("Q3: RainNiagaraComp CastShadow == false"), NComp->CastShadow != 0);
				TestFalse(TEXT("Q3: RainNiagaraComp hidden by default in Clear/Showroom"), NComp->IsVisible());
				TestFalse(TEXT("Q3: RainNiagaraComp tick disabled when inactive (+0.00 ms)"),
					NComp->IsComponentTickEnabled());
			}
			TestEqual(TEXT("Q3: Retired SplashMistMesh draw call count strictly 0"), RainActor->GetSplashDrawCallCount(), 0);
		}
	}

	// 3. Q3 Saved Niagara GPU System asset /Game/UnrealTour/VFX/NS_TourRainGPU invariants.
	{
		UNiagaraSystem* RainSys = LoadObject<UNiagaraSystem>(nullptr, RainNiagaraSystemPath);
		if (TestNotNull(TEXT("Q3: NS_TourRainGPU.uasset loads cleanly"), RainSys))
		{
			TestEqual(TEXT("Q3: NS_TourRainGPU has 4 GPU emitters (NearBokeh, MidRain, FarCurtain, MicroSplashes)"),
				RainSys->GetNumEmitters(), 4);
			TestTrue(TEXT("Q3: NS_TourRainGPU enables WarmupTime > 0 for zero-gap activation"),
				RainSys->GetWarmupTime() >= 0.2f);
			for (const FNiagaraEmitterHandle& Handle : RainSys->GetEmitterHandles())
			{
				const FVersionedNiagaraEmitterData* Data = Handle.GetEmitterData();
				if (TestNotNull(FString::Printf(TEXT("Q3: Emitter %s has valid data"), *Handle.GetName().ToString()), Data))
				{
					TestEqual(FString::Printf(TEXT("Q3: Emitter %s runs on GPUComputeSim"), *Handle.GetName().ToString()),
						int32(Data->SimTarget), int32(ENiagaraSimTarget::GPUComputeSim));
				}
			}
		}

		for (const TCHAR* MatPath : { RainDropMatPath, RainBokehMatPath, RainMicroSplashMatPath })
		{
			UMaterial* Mat = LoadObject<UMaterial>(nullptr, MatPath);
			if (TestNotNull(FString::Printf(TEXT("Q3: Niagara sprite material loads: %s"), MatPath), Mat))
			{
				TestEqual(FString::Printf(TEXT("Q3: %s uses BLEND_Translucent"), MatPath),
					int32(Mat->GetBlendMode()), int32(BLEND_Translucent));
				TestTrue(FString::Printf(TEXT("Q3: %s uses MSM_Unlit"), MatPath),
					Mat->GetShadingModels().HasShadingModel(MSM_Unlit));
				TestFalse(FString::Printf(TEXT("Q3: %s disables OutputTranslucentVelocity"), MatPath),
					Mat->bOutputTranslucentVelocity != 0);
				TestTrue(FString::Printf(TEXT("Q3: %s enables MATUSAGE_NiagaraSprites"), MatPath),
					Mat->GetUsageByFlag(MATUSAGE_NiagaraSprites));
			}
		}
	}

	// 4. Q4 Asset Prep: Lagarde 4-channel 512x512 linear uncompressed ripple texture T_RainRipple_4Ch.
	{
		UTexture2D* RippleTex = LoadObject<UTexture2D>(nullptr, RainRipple4ChTexPath);
		if (TestNotNull(TEXT("Q4: T_RainRipple_4Ch.uasset loads cleanly"), RippleTex))
		{
			const FIntPoint TexSize = (RippleTex->GetSizeX() > 0 && RippleTex->GetSizeY() > 0)
				? FIntPoint(RippleTex->GetSizeX(), RippleTex->GetSizeY())
				: RippleTex->GetImportedSize();
			TestEqual(TEXT("Q4: T_RainRipple_4Ch width == 512"), TexSize.X, 512);
			TestEqual(TEXT("Q4: T_RainRipple_4Ch height == 512"), TexSize.Y, 512);
			TestFalse(TEXT("Q4: T_RainRipple_4Ch is strictly linear (SRGB == false)"), RippleTex->SRGB != 0);
			TestEqual(TEXT("Q4: T_RainRipple_4Ch uses uncompressed RGBA8 (TC_VectorDisplacementmap)"),
				int32(RippleTex->CompressionSettings.GetValue()), int32(TC_VectorDisplacementmap));
			TestEqual(TEXT("Q4: T_RainRipple_4Ch AddressX == TA_Wrap"),
				int32(RippleTex->AddressX.GetValue()), int32(TA_Wrap));
			TestEqual(TEXT("Q4: T_RainRipple_4Ch AddressY == TA_Wrap"),
				int32(RippleTex->AddressY.GetValue()), int32(TA_Wrap));
		}
	}

	return !HasAnyErrors();
}

#endif
