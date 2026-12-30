#include "TourTireEffects.h"
#include "TourVfxQuadMeshComponent.h"

#include "../Vehicle/TourCarBody.h"
#include "Engine/EngineTypes.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"
#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	TourSlip::FWheelSlipVfxAudioState MakeBurnoutWheel(const FVector& PosCm, float OmegaRad = 72.f,
		float RoadSpeedMps = 6.f, float TFlash = 138.f, float TireWidthM = 0.325f)
	{
		TourSlip::FWheelSlipVfxAudioState W;
		W.ContactPointCm = FVector3f(PosCm);
		W.ContactNormal = FVector3f(0.f, 0.f, 1.f);
		W.WheelLongAxis = FVector3f(1.f, 0.f, 0.f);
		W.WheelVelWorldMps = FVector3f(RoadSpeedMps, 0.f, 0.f);
		W.WheelOmegaRad = OmegaRad;
		W.RoadSpeedMps = RoadSpeedMps;
		W.WheelRadiusM = 0.340f;
		W.TireWidthM = TireWidthM;
		W.FzN = 3600.f;
		W.SlipPowerW = 48000.f;
		W.T_flash = TFlash;
		W.T_bulk = 95.f;
		W.SurfaceKind = TourSlip::ESurfaceKind::DryAsphalt;
		W.bSupported = 1;
		W.bDrivenWheel = 1;
		W.bWheelSpinning = 1;
		TourSlip::ComputeSlipVelocities(W);
		TourSlip::ComputeNormalizedIntensities(W);
		return W;
	}

	TourSlip::FWheelSlipVfxAudioState MakeSurfaceWheel(const FVector& PosCm, TourSlip::ESurfaceKind Surface, float RoadSpeedMps = 14.f)
	{
		TourSlip::FWheelSlipVfxAudioState W;
		W.ContactPointCm = FVector3f(PosCm);
		W.ContactNormal = FVector3f(0.f, 0.f, 1.f);
		W.WheelLongAxis = FVector3f(1.f, 0.f, 0.f);
		W.WheelVelWorldMps = FVector3f(RoadSpeedMps, 0.f, 0.f);
		W.WheelOmegaRad = RoadSpeedMps / 0.340f;
		W.RoadSpeedMps = RoadSpeedMps;
		W.WheelRadiusM = 0.340f;
		W.TireWidthM = 0.305f;
		W.FzN = 3400.f;
		W.SlipPowerW = 1200.f;
		W.T_flash = 82.f;
		W.T_bulk = 80.f;
		W.SurfaceKind = Surface;
		W.bSupported = 1;
		W.bDrivenWheel = 1;
		TourSlip::ComputeSlipVelocities(W);
		TourSlip::ComputeNormalizedIntensities(W);
		return W;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireEffectsRingBufferTest, "UnrealTour.Visuals.TireEffects.RingBufferAndDrawCalls",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireEffectsRingBufferTest::RunTest(const FString&)
{
	using namespace TourTireEffects::Constants;

	ATourTireEffectsManager* Mgr = NewObject<ATourTireEffectsManager>(GetTransientPackage());
	if (!TestNotNull(TEXT("Transient ATourTireEffectsManager created"), Mgr))
	{
		return false;
	}
	Mgr->InitializeEffects();

	const uint64 InitSkidBytes = Mgr->GetSkidmarkPool().GetAllocatedBytes();
	const uint64 InitSmokeBytes = Mgr->GetSmokePool().GetAllocatedBytes();
	TestTrue(TEXT("Pre-allocated skidmark buffers non-empty"), InitSkidBytes > 0);
	TestTrue(TEXT("Pre-allocated smoke buffers non-empty"), InitSmokeBytes > 0);

	// Emit well past 4,096 quads (~4,400 quads across 2 driven rear wheels) to force full ring wraparound.
	constexpr int32 Steps = 2300;
	for (int32 S = 0; S < Steps; ++S)
	{
		const double X = double(S) * 28.0; // 28 cm per step > 22 cm threshold -> 1 quad/wheel/step
		TourSlip::FWheelSlipVfxAudioState Wheels[4];
		Wheels[0] = MakeSurfaceWheel(FVector(X + 150.0, -85.0, 0.0), TourSlip::ESurfaceKind::DryAsphalt, 10.f);
		Wheels[1] = MakeSurfaceWheel(FVector(X + 150.0, +85.0, 0.0), TourSlip::ESurfaceKind::DryAsphalt, 10.f);
		Wheels[2] = MakeBurnoutWheel(FVector(X - 150.0, -85.0, 0.0), 75.f, 10.f, 140.f, 0.358f);
		Wheels[3] = MakeBurnoutWheel(FVector(X - 150.0, +85.0, 0.0), 75.f, 10.f, 140.f, 0.358f);

		Mgr->StepCar(1u, Wheels, true, 500.f, 0.032f);
		Mgr->CommitFrame(FVector(X - 600.0, 0.0, 180.0), FRotator(-10.f, 0.f, 0.f), 0.032f);
	}

	TestTrue(TEXT("Ring buffer wrapped cleanly past 4,096 quads"), Mgr->GetTotalSkidQuadsEmitted() > uint64(MaxSkidQuads));
	TestTrue(TEXT("Skidmark write cursor stays within [0, 4096)"),
		Mgr->GetSkidmarkPool().GetWriteCursor() >= 0 && Mgr->GetSkidmarkPool().GetWriteCursor() < MaxSkidQuads);
	TestTrue(TEXT("Zero NaNs/Infs in skidmark vertices after wrap"), Mgr->GetSkidmarkPool().HasFiniteVertices());
	TestTrue(TEXT("Zero NaNs/Infs in smoke vertices after wrap"), Mgr->GetSmokePool().HasFiniteVertices());

	// Draw call caps: <= 2 skidmark draw calls + <= 1 smoke draw call (<= 3 total).
	TestTrue(TEXT("Skidmark draw calls in [1, 2]"),
		Mgr->GetSkidmarkDrawCallCount() >= 1 && Mgr->GetSkidmarkDrawCallCount() <= 2);
	TestEqual(TEXT("Smoke plume uses exactly 1 draw call when active"), Mgr->GetSmokeDrawCallCount(), 1);
	TestTrue(TEXT("Total tire VFX draw calls <= 3"), Mgr->GetTotalDrawCallCount() <= 3);

	if (const UTourVfxQuadMeshComponent* SkidComp = Mgr->GetSkidmarkComponent())
	{
		TestTrue(TEXT("Skidmark VFX mesh section count <= 2"), SkidComp->GetNumSections() <= 2);
	}
	if (const UTourVfxQuadMeshComponent* SmokeComp = Mgr->GetSmokeComponent())
	{
		TestEqual(TEXT("Smoke VFX mesh section count == 1"), SmokeComp->GetNumSections(), 1);
	}

	// Strict 0 heap allocations after init.
	TestEqual(TEXT("Zero skidmark buffer reallocations after init"), Mgr->GetSkidmarkPool().GetAllocatedBytes(), InitSkidBytes);
	TestEqual(TEXT("Zero smoke buffer reallocations after init"), Mgr->GetSmokePool().GetAllocatedBytes(), InitSmokeBytes);

	// Smoke puff count never exceeds pool cap (384).
	TestTrue(TEXT("Active puff count in (0, 384]"),
		Mgr->GetActivePuffCount() > 0 && Mgr->GetActivePuffCount() <= MaxSmokePuffs);

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireEffectsContinuityAndLodTest, "UnrealTour.Visuals.TireEffects.TeleportBreakLodAndSurfaces",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireEffectsContinuityAndLodTest::RunTest(const FString&)
{
	// 1. Teleport / grid-reset (> 2.5 m jump) cleanly breaks ribbon continuity (zero stretched giant triangles!).
	{
		FTourSkidmarkRibbonPool Pool;
		Pool.Initialize();

		for (int32 S = 0; S < 6; ++S)
		{
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			Wheels[2] = MakeBurnoutWheel(FVector(double(S) * 30.0, -85.0, 0.0));
			Wheels[3] = MakeBurnoutWheel(FVector(double(S) * 30.0, +85.0, 0.0));
			Pool.StepCar(10u, Wheels, true, 400.f, 0.03f);
		}
		const uint64 QuadsBeforeJump = Pool.GetTotalQuadsEmitted();
		TestTrue(TEXT("Skidmark quads emitted before teleport"), QuadsBeforeJump >= 8);

		// Teleport car 800 m back to start/finish grid!
		for (int32 S = 0; S < 4; ++S)
		{
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			Wheels[2] = MakeBurnoutWheel(FVector(80000.0 + double(S) * 30.0, -85.0, 0.0));
			Wheels[3] = MakeBurnoutWheel(FVector(80000.0 + double(S) * 30.0, +85.0, 0.0));
			Pool.StepCar(10u, Wheels, true, 400.f, 0.03f);
		}
		TestTrue(TEXT("New ribbon resumed cleanly after teleport"), Pool.GetTotalQuadsEmitted() > QuadsBeforeJump);
		const double MaxEdgeCm = Pool.GetMaxQuadEdgeLengthCm();
		TestTrue(FString::Printf(TEXT("No stretched teleport triangle (MaxEdge=%.1f cm < 150 cm)"), MaxEdgeCm),
			MaxEdgeCm > 0.0 && MaxEdgeCm < 150.0);
	}

	// 2. Distant rivals (>= 60 m) spawn strictly 0 puffs and 0 skidmarks; close rivals (< 60 m) emit normally.
	{
		FTourSmokePlumePool Smoke;
		Smoke.Initialize();
		FTourSkidmarkRibbonPool Skids;
		Skids.Initialize();

		for (int32 S = 0; S < 30; ++S)
		{
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			Wheels[2] = MakeBurnoutWheel(FVector(double(S) * 30.0, -85.0, 0.0));
			Wheels[3] = MakeBurnoutWheel(FVector(double(S) * 30.0, +85.0, 0.0));
			Smoke.StepCar(20u, Wheels, false, 6000.f, 0.05f); // Exactly 60.0 m rival -> culled
			Smoke.StepCar(21u, Wheels, false, 9500.f, 0.05f); // 95.0 m rival -> culled
			Skids.StepCar(20u, Wheels, false, 6000.f, 0.05f);
			Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.05f, true);
		}
		TestEqual(TEXT("Rivals >= 60 m spawn strictly 0 puffs"), int32(Smoke.GetTotalPuffsSpawned()), 0);
		TestEqual(TEXT("Rivals >= 60 m emit strictly 0 skid quads"), int32(Skids.GetTotalQuadsEmitted()), 0);

		// Same car moved inside 35 m emits puffs cleanly.
		for (int32 S = 0; S < 20; ++S)
		{
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			Wheels[2] = MakeBurnoutWheel(FVector(double(S) * 30.0, -85.0, 0.0));
			Wheels[3] = MakeBurnoutWheel(FVector(double(S) * 30.0, +85.0, 0.0));
			Smoke.StepCar(20u, Wheels, false, 3500.f, 0.05f);
			Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.05f, true);
		}
		TestTrue(TEXT("Close rival (< 60 m) spawns rubber smoke puffs"),
			Smoke.GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind::RubberSmoke) > 0);
		TestTrue(FString::Printf(TEXT("Item 237: Rival rubber smoke PeakAlpha attenuated <= %.3f (got %.3f)"),
			TourTireEffects::Constants::MaxRubberPeakAlpha * TourTireEffects::Constants::RivalPeakAlphaScale,
			Smoke.GetMaxActiveRubberPeakAlpha()),
			Smoke.GetMaxActiveRubberPeakAlpha() <=
				TourTireEffects::Constants::MaxRubberPeakAlpha * TourTireEffects::Constants::RivalPeakAlphaScale + 1e-3f);
		TestTrue(FString::Printf(TEXT("Item 237: Rival rubber smoke EndRadiusCm capped <= %.1f cm (got %.1f cm)"),
			TourTireEffects::Constants::RivalMaxRubberEndRadiusCm, Smoke.GetMaxActiveRubberEndRadiusCm()),
			Smoke.GetMaxActiveRubberEndRadiusCm() > 0.f &&
			Smoke.GetMaxActiveRubberEndRadiusCm() <= TourTireEffects::Constants::RivalMaxRubberEndRadiusCm + 1e-3f);

		// Rival gravel dust also attenuates PeakAlpha by 0.65x and caps EndRadiusCm <= 120 cm.
		FTourSmokePlumePool RivalGravel;
		RivalGravel.Initialize();
		for (int32 S = 0; S < 25; ++S)
		{
			const double X = double(S) * 70.0;
			TourSlip::FWheelSlipVfxAudioState GravelWheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				const FVector P(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0);
				GravelWheels[C] = MakeSurfaceWheel(P, TourSlip::ESurfaceKind::Gravel, 18.f);
			}
			RivalGravel.StepCar(22u, GravelWheels, false, 2500.f, 0.05f);
			RivalGravel.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.05f, true);
		}
		TestTrue(TEXT("Item 237: Close rival spawns gravel dust"),
			RivalGravel.GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind::GravelDust) > 0);
		TestTrue(FString::Printf(TEXT("Item 237: Rival gravel dust PeakAlpha attenuated <= 0.26 (got %.3f)"),
			RivalGravel.GetMaxActivePeakAlphaByKind(TourTireEffects::EPuffKind::GravelDust)),
			RivalGravel.GetMaxActivePeakAlphaByKind(TourTireEffects::EPuffKind::GravelDust) <= 0.40f * TourTireEffects::Constants::RivalPeakAlphaScale + 1e-3f);
		TestTrue(FString::Printf(TEXT("Item 237: Rival gravel dust EndRadiusCm capped <= 120 cm (got %.1f cm)"),
			RivalGravel.GetMaxActiveEndRadiusCmByKind(TourTireEffects::EPuffKind::GravelDust)),
			RivalGravel.GetMaxActiveEndRadiusCmByKind(TourTireEffects::EPuffKind::GravelDust) > 0.f &&
			RivalGravel.GetMaxActiveEndRadiusCmByKind(TourTireEffects::EPuffKind::GravelDust) <= TourTireEffects::Constants::RivalMaxGravelEndRadiusCm + 1e-3f);
	}

	// 3. Gravel Option B parity: SurfaceKind == Gravel emits tan dust puffs; PavedRunoff emits 0 dust puffs.
	{
		FTourSmokePlumePool GravelSmoke;
		GravelSmoke.Initialize();
		FTourSmokePlumePool RunoffSmoke;
		RunoffSmoke.Initialize();

		for (int32 S = 0; S < 30; ++S)
		{
			const double X = double(S) * 70.0;
			TourSlip::FWheelSlipVfxAudioState GravelWheels[4];
			TourSlip::FWheelSlipVfxAudioState RunoffWheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				const FVector P(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0);
				GravelWheels[C] = MakeSurfaceWheel(P, TourSlip::ESurfaceKind::Gravel, 18.f);
				RunoffWheels[C] = MakeSurfaceWheel(P, TourSlip::ESurfaceKind::PavedRunoff, 18.f);
			}
			GravelSmoke.StepCar(30u, GravelWheels, true, 500.f, 0.05f);
			GravelSmoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.05f, true);

			RunoffSmoke.StepCar(31u, RunoffWheels, true, 500.f, 0.05f);
			RunoffSmoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.05f, true);
		}

		TestTrue(TEXT("Gravel surface emits tan GravelDust puffs"),
			GravelSmoke.GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind::GravelDust) > 0);
		TestEqual(TEXT("Gravel surface emits 0 RubberSmoke puffs while rolling"),
			int32(GravelSmoke.GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind::RubberSmoke)), 0);
		TestEqual(TEXT("PavedRunoff emits strictly 0 GravelDust puffs"),
			int32(RunoffSmoke.GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind::GravelDust)), 0);
		TestEqual(TEXT("PavedRunoff rolling cleanly emits 0 puffs"),
			int32(RunoffSmoke.GetTotalPuffsSpawned()), 0);
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireEffectsMaterialAndSheenTest, "UnrealTour.Visuals.TireEffects.MaterialsAntiGhostingAndWheelSheen",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireEffectsMaterialAndSheenTest::RunTest(const FString&)
{
	using namespace TourTireEffects::Constants;

	// 1. Verify M_DynamicSkidmark and M_TireSmokePlume assets load cleanly and obey Item 164 anti-ghosting rules.
	UMaterial* SkidMat = LoadObject<UMaterial>(nullptr, SkidmarkMaterialPath);
	if (TestNotNull(TEXT("M_DynamicSkidmark asset loads cleanly"), SkidMat))
	{
		TestEqual(TEXT("M_DynamicSkidmark uses BLEND_Translucent"),
			int32(SkidMat->GetBlendMode()), int32(BLEND_Translucent));
		TestTrue(TEXT("Visuals 3.1B: M_DynamicSkidmark uses MSM_DefaultLit for shadow & wet-sheen integration"),
			SkidMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
		TestEqual(TEXT("Visuals 3.1B: M_DynamicSkidmark uses TLM_Surface"),
			int32(SkidMat->TranslucencyLightingMode), int32(TLM_Surface));
		TestFalse(TEXT("M_DynamicSkidmark disables OutputTranslucentVelocity"),
			SkidMat->bOutputTranslucentVelocity != 0);
		TestFalse(TEXT("M_DynamicSkidmark disables ScreenSpaceReflections"),
			SkidMat->bScreenSpaceReflections != 0);
	}

	UMaterial* SmokeMat = LoadObject<UMaterial>(nullptr, SmokeMaterialPath);
	if (TestNotNull(TEXT("M_TireSmokePlume asset loads cleanly"), SmokeMat))
	{
		TestEqual(TEXT("M_TireSmokePlume uses BLEND_Translucent"),
			int32(SmokeMat->GetBlendMode()), int32(BLEND_Translucent));
		TestTrue(TEXT("Visuals 3.0 Wave 4: M_TireSmokePlume uses MSM_DefaultLit volumetric shading"),
			SmokeMat->GetShadingModels().HasShadingModel(MSM_DefaultLit));
		TestEqual(TEXT("Visuals 3.0 Wave 4: M_TireSmokePlume uses TLM_VolumetricPerVertexDirectional"),
			int32(SmokeMat->TranslucencyLightingMode), int32(TLM_VolumetricPerVertexDirectional));
		TestFalse(TEXT("M_TireSmokePlume disables OutputTranslucentVelocity (Item 164 anti-ghosting)"),
			SmokeMat->bOutputTranslucentVelocity != 0);
		TestFalse(TEXT("M_TireSmokePlume disables ScreenSpaceReflections"),
			SmokeMat->bScreenSpaceReflections != 0);
	}

	// 2. Verify ATourTireEffectsManager PMC rendering flags disable Shadows / DF / Lumen GI / Decals / RayTracing.
	ATourTireEffectsManager* Mgr = NewObject<ATourTireEffectsManager>(GetTransientPackage());
	if (TestNotNull(TEXT("ATourTireEffectsManager constructed"), Mgr))
	{
		Mgr->InitializeEffects();
		const UTourVfxQuadMeshComponent* Comps[2] = { Mgr->GetSkidmarkComponent(), Mgr->GetSmokeComponent() };
		for (int32 I = 0; I < 2; ++I)
		{
			const UTourVfxQuadMeshComponent* C = Comps[I];
			if (!TestNotNull(I == 0 ? TEXT("Skidmark PMC exists") : TEXT("Smoke PMC exists"), C)) continue;
			TestFalse(TEXT("CastShadow disabled"), C->CastShadow != 0);
			TestFalse(TEXT("bCastContactShadow disabled"), C->bCastContactShadow != 0);
			TestFalse(TEXT("bAffectDistanceFieldLighting disabled"), C->bAffectDistanceFieldLighting != 0);
			TestFalse(TEXT("bAffectDynamicIndirectLighting disabled"), C->bAffectDynamicIndirectLighting != 0);
			TestFalse(TEXT("bReceivesDecals disabled"), C->bReceivesDecals != 0);
			TestTrue(TEXT("bRenderInMainPass enabled"), C->bRenderInMainPass != 0);
			TestFalse(TEXT("bVisibleInRayTracing disabled"), C->bVisibleInRayTracing != 0);
		}
	}

	// 3. Verify ATourCarBody per-wheel spin sheen supports independent front vs rear angular speeds.
	ATourCarBody* Body = NewObject<ATourCarBody>(GetTransientPackage());
	if (TestNotNull(TEXT("ATourCarBody constructed"), Body))
	{
		const float BurnoutOmegas[4] = { 0.f, 0.f, 76.f, 78.f };
		Body->SetWheelSpinSpeeds(BurnoutOmegas);
		TestTrue(TEXT("Front-left wheel stays crisp (0 rad/s) during rear burnout"),
			FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(0), 0.f, 1e-3f));
		TestTrue(TEXT("Front-right wheel stays crisp (0 rad/s) during rear burnout"),
			FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(1), 0.f, 1e-3f));
		TestTrue(TEXT("Rear-left wheel spin sheen tracks 76 rad/s"),
			FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(2), 76.f, 1e-3f));
		TestTrue(TEXT("Rear-right wheel spin sheen tracks 78 rad/s"),
			FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(3), 78.f, 1e-3f));

		// Legacy uniform scalar overload remains backward-compatible across all 4 corners.
		Body->SetWheelSpinSpeed(42.f);
		for (int32 C = 0; C < 4; ++C)
		{
			TestTrue(FString::Printf(TEXT("Uniform SetWheelSpinSpeed updates corner %d"), C),
				FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(C), 42.f, 1e-3f));
		}

		// Negative speeds take absolute value and NaN is safely clamped to 0.
		const float MixedOmegas[4] = { -25.f, std::numeric_limits<float>::quiet_NaN(), 64.f, -80.f };
		Body->SetWheelSpinSpeeds(MixedOmegas);
		TestTrue(TEXT("Negative omega uses absolute speed"), FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(0), 25.f, 1e-3f));
		TestTrue(TEXT("NaN omega sanitized to 0"), FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(1), 0.f, 1e-3f));
		TestTrue(TEXT("Rear-right negative omega uses absolute speed"), FMath::IsNearlyEqual(Body->GetWheelSpinSpeed(3), 80.f, 1e-3f));
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireEffectsOptionBStagingTest, "UnrealTour.Visuals.TireEffects.OptionBStagingAndParity",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireEffectsOptionBStagingTest::RunTest(const FString&)
{
	using namespace TourTireEffects;
	using namespace TourTireEffects::Constants;

	auto MakeCustomWheel = [](const FVector& PosCm, float RoadSpeedMps, float DriftI, float LockupI, float BurnoutI,
		float SlipPowerW, float VSlipTotalMps, float TFlashC, uint8 bLocked)
	{
		TourSlip::FWheelSlipVfxAudioState W;
		W.ContactPointCm = FVector3f(PosCm);
		W.ContactNormal = FVector3f(0.f, 0.f, 1.f);
		W.WheelLongAxis = FVector3f(1.f, 0.f, 0.f);
		W.WheelVelWorldMps = FVector3f(RoadSpeedMps, 0.f, 0.f);
		W.RoadSpeedMps = RoadSpeedMps;
		W.WheelRadiusM = 0.340f;
		W.TireWidthM = 0.325f;
		W.FzN = 3600.f;
		W.SlipPowerW = SlipPowerW;
		W.VSlipTotalMps = VSlipTotalMps;
		W.VSlipLonMps = (BurnoutI > 0.f) ? VSlipTotalMps : (bLocked ? -VSlipTotalMps : 0.f);
		W.VSlipLatMps = (DriftI > 0.f) ? VSlipTotalMps : 0.f;
		W.SlipAngleRad = (DriftI > 0.f) ? (0.12f + 0.16f * DriftI) : 0.f;
		W.T_flash = TFlashC;
		W.T_bulk = 88.f;
		W.BurnoutIntensity = BurnoutI;
		W.DriftIntensity = DriftI;
		W.LockupIntensity = LockupI;
		W.SurfaceKind = TourSlip::ESurfaceKind::DryAsphalt;
		W.bSupported = 1;
		W.bDrivenWheel = 1;
		W.bLocked = bLocked;
		W.bWheelSpinning = (BurnoutI > 0.f) ? 1u : 0u;
		return W;
	};

	// 1. Mild/moderate cornering slip (DriftIntensity = 0.25..0.45, 0.5 s):
	//    visible dark skidmarks emitted (> 0 quads, alpha >= 0.25), asphalt white smoke == 0 puffs!
	{
		FTourSkidmarkRibbonPool Skids;
		FTourSmokePlumePool Smoke;
		Skids.Initialize();
		Smoke.Initialize();

		constexpr int32 Steps = 20; // 20 * 0.025 s = 0.50 s
		for (int32 S = 0; S < Steps; ++S)
		{
			const double X = double(S) * 45.0;
			const float DriftVal = FMath::Lerp(0.25f, 0.45f, float(S) / float(Steps - 1));
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeCustomWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0),
					24.f, DriftVal, 0.f, 0.f, 11000.f, 3.2f, 90.f, 0u);
			}
			Skids.StepCar(101u, Wheels, true, 480.f, 0.025f);
			Smoke.StepCar(101u, Wheels, true, 480.f, 0.025f);
			Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.025f, true);
		}

		TestTrue(TEXT("Mild/moderate cornering emits visible skidmarks (> 0 quads)"), Skids.GetTotalQuadsEmitted() > 0);
		TestTrue(FString::Printf(TEXT("Mild/moderate skidmark alpha >= 0.25 (got %.3f)"), Skids.GetMaxActiveQuadAlpha()),
			Skids.GetMaxActiveQuadAlpha() >= 0.25f);
		TestTrue(TEXT("Skidmark rubber tint is deep dark carbon (R <= 0.01)"),
			Skids.GetLastEmittedRubberColor().R <= 0.01f);
		TestEqual(TEXT("Mild/moderate cornering emits strictly 0 asphalt white smoke puffs"),
			int32(Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke)), 0);
		TestTrue(TEXT("Mild/moderate cornering keeps per-wheel VFX heat at 0"),
			FMath::IsNearlyZero(Smoke.GetWheelVfxHeat(101u, 2), 1e-4f));
	}

	// 2. Brief heavy twitch (DriftIntensity = 0.85, 0.15 s duration):
	//    asphalt white smoke == 0 puffs (thermal persistence blocks momentary glitches!).
	{
		FTourSkidmarkRibbonPool Skids;
		FTourSmokePlumePool Smoke;
		Skids.Initialize();
		Smoke.Initialize();

		constexpr int32 Steps = 6; // 6 * 0.025 s = 0.15 s
		for (int32 S = 0; S < Steps; ++S)
		{
			const double X = double(S) * 50.0;
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeCustomWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0),
					26.f, 0.85f, 0.f, 0.f, 32000.f, 7.8f, 132.f, 0u);
			}
			Skids.StepCar(102u, Wheels, true, 480.f, 0.025f);
			Smoke.StepCar(102u, Wheels, true, 480.f, 0.025f);
			Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.025f, true);
		}

		TestTrue(TEXT("Brief heavy twitch still lays dark skidmarks"), Skids.GetTotalQuadsEmitted() > 0);
		TestEqual(TEXT("Brief heavy twitch (0.15 s) emits strictly 0 asphalt white smoke puffs"),
			int32(Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke)), 0);
		TestTrue(TEXT("Brief heavy twitch builds partial VFX heat below smoke onset"),
			Smoke.GetWheelVfxHeat(102u, 2) > 0.05f && Smoke.GetWheelVfxHeat(102u, 2) < VfxHeatSmokeOnset);
	}

	// 3. Braking lockup (bLocked = 1, LockupIntensity = 0.90, RoadSpeedMps = 35 m/s, 0.15 s):
	//    compact crisp lockup smoke puff emitted + dark skidmarks!
	{
		FTourSkidmarkRibbonPool Skids;
		FTourSmokePlumePool Smoke;
		Skids.Initialize();
		Smoke.Initialize();

		constexpr int32 Steps = 6; // 6 * 0.025 s = 0.15 s
		for (int32 S = 0; S < Steps; ++S)
		{
			const double X = double(S) * 87.5; // 35 m/s * 0.025 s = 87.5 cm
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeCustomWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0),
					35.f, 0.f, 0.90f, 0.f, 36000.f, 12.f, 115.f, 1u);
			}
			Skids.StepCar(103u, Wheels, true, 480.f, 0.025f);
			Smoke.StepCar(103u, Wheels, true, 480.f, 0.025f);
			Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.025f, true);
		}

		TestTrue(TEXT("Braking lockup (0.15 s) emits compact crisp rubber smoke puff"),
			Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke) > 0);
		TestTrue(FString::Printf(TEXT("Lockup puff EndRadius stays compact (%.1f cm <= 100 cm)"),
			Smoke.GetMaxActiveRubberEndRadiusCm()),
			Smoke.GetMaxActiveRubberEndRadiusCm() > 0.f && Smoke.GetMaxActiveRubberEndRadiusCm() <= 100.f);
		TestTrue(FString::Printf(TEXT("Lockup puff PeakAlpha stays translucent (%.3f <= 0.30)"),
			Smoke.GetMaxActiveRubberPeakAlpha()),
			Smoke.GetMaxActiveRubberPeakAlpha() > 0.05f && Smoke.GetMaxActiveRubberPeakAlpha() <= 0.30f);
		TestTrue(TEXT("Braking lockup emits dark skidmarks (> 0 quads, alpha >= 0.70)"),
			Skids.GetTotalQuadsEmitted() > 0 && Skids.GetMaxActiveQuadAlpha() >= 0.70f);
	}

	// 4. Sustained drift (DriftIntensity = 0.85, SlipPowerW = 32 kW, 0.8 s) &
	//    Standing burnout (BurnoutIntensity = 0.95, SlipPowerW = 55 kW, 0.8 s) across BOTH GT3 and SU7 Ultra:
	//    smooth progressive alpha (no 0.32 cliff!) -> cool bluish-grey wake-hugging smoke + deep dark skidmarks!
	for (int32 CarPreset = 0; CarPreset < 2; ++CarPreset)
	{
		const bool bIsSU7 = (CarPreset == 1);
		const float CarTFlash = bIsSU7 ? 86.f : 136.f; // SU7 slow bulk T_flash alias vs GT3 fast MF6.2 flash temp
		const TCHAR* CarLabel = bIsSU7 ? TEXT("SU7") : TEXT("GT3");

		// 4a. Sustained drift (0.8 s)
		{
			FTourSkidmarkRibbonPool Skids;
			FTourSmokePlumePool Smoke;
			Skids.Initialize();
			Smoke.Initialize();

			float FirstPuffAlpha = -1.f;
			constexpr int32 Steps = 32; // 32 * 0.025 s = 0.80 s
			for (int32 S = 0; S < Steps; ++S)
			{
				const double X = double(S) * 50.0;
				TourSlip::FWheelSlipVfxAudioState Wheels[4];
				for (int32 C = 0; C < 4; ++C)
				{
					Wheels[C] = MakeCustomWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0),
						22.f, 0.85f, 0.f, 0.f, 32000.f, 7.8f, CarTFlash, 0u);
				}
				Skids.StepCar(200u + uint32(CarPreset), Wheels, true, 480.f, 0.025f);
				const uint64 BeforeSpawn = Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke);
				Smoke.StepCar(200u + uint32(CarPreset), Wheels, true, 480.f, 0.025f);
				if (FirstPuffAlpha < 0.f && Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke) > BeforeSpawn)
				{
					FirstPuffAlpha = Smoke.GetLastSpawnedRubberPeakAlpha();
				}
				Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.025f, true);
			}

			TestTrue(FString::Printf(TEXT("[%s] Sustained drift (0.8 s) spawns rubber smoke"), CarLabel),
				Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke) > 0);
			TestTrue(FString::Printf(TEXT("[%s] Sustained drift first puff has smooth onset (%.3f < 0.25, no 0.32 cliff)"), CarLabel, FirstPuffAlpha),
				FirstPuffAlpha > 0.f && FirstPuffAlpha < 0.25f);
			TestTrue(FString::Printf(TEXT("[%s] Sustained drift PeakAlpha <= 0.38 (got %.3f)"), CarLabel, Smoke.GetMaxActiveRubberPeakAlpha()),
				Smoke.GetMaxActiveRubberPeakAlpha() <= MaxRubberPeakAlpha + 1e-3f);
			const FLinearColor DriftRgb = Smoke.GetLastSpawnedRubberBaseRgb();
			TestTrue(FString::Printf(TEXT("[%s] Drift smoke is cool bluish-grey (R=%.2f G=%.2f B=%.2f, B>R, R<0.45)"),
				CarLabel, DriftRgb.R, DriftRgb.G, DriftRgb.B),
				DriftRgb.R < 0.45f && DriftRgb.G < 0.48f && DriftRgb.B > DriftRgb.R);
			TestTrue(FString::Printf(TEXT("[%s] Drift smoke stays wake-hugging (EndRadius=%.1f cm <= 145 cm)"),
				CarLabel, Smoke.GetMaxActiveRubberEndRadiusCm()),
				Smoke.GetMaxActiveRubberEndRadiusCm() <= 145.f);
			TestTrue(FString::Printf(TEXT("[%s] Sustained drift emits deep dark skidmarks (alpha=%.3f >= 0.70)"),
				CarLabel, Skids.GetMaxActiveQuadAlpha()),
				Skids.GetTotalQuadsEmitted() > 0 && Skids.GetMaxActiveQuadAlpha() >= 0.70f);
		}

		// 4b. Standing burnout (0.8 s)
		{
			FTourSkidmarkRibbonPool Skids;
			FTourSmokePlumePool Smoke;
			Skids.Initialize();
			Smoke.Initialize();

			float FirstPuffAlpha = -1.f;
			constexpr int32 Steps = 32; // 32 * 0.025 s = 0.80 s
			for (int32 S = 0; S < Steps; ++S)
			{
				const double X = double(S) * 12.0;
				TourSlip::FWheelSlipVfxAudioState Wheels[4];
				Wheels[0] = MakeSurfaceWheel(FVector(X + 150.0, -85.0, 0.0), TourSlip::ESurfaceKind::DryAsphalt, 4.f);
				Wheels[1] = MakeSurfaceWheel(FVector(X + 150.0, +85.0, 0.0), TourSlip::ESurfaceKind::DryAsphalt, 4.f);
				Wheels[2] = MakeCustomWheel(FVector(X - 150.0, -85.0, 0.0), 4.f, 0.f, 0.f, 0.95f, 55000.f, 20.f, CarTFlash, 0u);
				Wheels[3] = MakeCustomWheel(FVector(X - 150.0, +85.0, 0.0), 4.f, 0.f, 0.f, 0.95f, 55000.f, 20.f, CarTFlash, 0u);
				Skids.StepCar(300u + uint32(CarPreset), Wheels, true, 480.f, 0.025f);
				const uint64 BeforeSpawn = Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke);
				Smoke.StepCar(300u + uint32(CarPreset), Wheels, true, 480.f, 0.025f);
				if (FirstPuffAlpha < 0.f && Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke) > BeforeSpawn)
				{
					FirstPuffAlpha = Smoke.GetLastSpawnedRubberPeakAlpha();
				}
				Smoke.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.025f, true);
			}

			TestTrue(FString::Printf(TEXT("[%s] Standing burnout (0.8 s) spawns rich rubber smoke"), CarLabel),
				Smoke.GetTotalPuffsSpawnedByKind(EPuffKind::RubberSmoke) > 0);
			TestTrue(FString::Printf(TEXT("[%s] Standing burnout first puff has smooth onset (%.3f < 0.25, no 0.32 cliff)"), CarLabel, FirstPuffAlpha),
				FirstPuffAlpha > 0.f && FirstPuffAlpha < 0.25f);
			TestTrue(FString::Printf(TEXT("[%s] Standing burnout ramps to rich translucent alpha (%.3f in [0.28, 0.38])"),
				CarLabel, Smoke.GetMaxActiveRubberPeakAlpha()),
				Smoke.GetMaxActiveRubberPeakAlpha() >= 0.28f && Smoke.GetMaxActiveRubberPeakAlpha() <= MaxRubberPeakAlpha + 1e-3f);
			const FLinearColor BurnRgb = Smoke.GetLastSpawnedRubberBaseRgb();
			TestTrue(FString::Printf(TEXT("[%s] Burnout smoke is cool bluish-grey (R=%.2f G=%.2f B=%.2f, B>R, R<0.45)"),
				CarLabel, BurnRgb.R, BurnRgb.G, BurnRgb.B),
				BurnRgb.R < 0.45f && BurnRgb.G < 0.48f && BurnRgb.B > BurnRgb.R);
			TestTrue(FString::Printf(TEXT("[%s] Burnout smoke radius stays bounded (EndRadius=%.1f cm <= 165 cm)"),
				CarLabel, Smoke.GetMaxActiveRubberEndRadiusCm()),
				Smoke.GetMaxActiveRubberEndRadiusCm() <= 165.f);
			TestTrue(FString::Printf(TEXT("[%s] Standing burnout emits deep dark skidmarks (alpha=%.3f >= 0.72)"),
				CarLabel, Skids.GetMaxActiveQuadAlpha()),
				Skids.GetTotalQuadsEmitted() > 0 && Skids.GetMaxActiveQuadAlpha() >= 0.72f);
		}
	}

	return !HasAnyErrors();
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTireEffectsWetSprayPoolTest, "UnrealTour.Visuals.TireEffects.WetSprayPoolAndLiveSunSync",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourTireEffectsWetSprayPoolTest::RunTest(const FString&)
{
	using namespace TourTireEffects;
	using namespace TourTireEffects::Constants;

	auto MakeFastWetWheel = [](const FVector& PosCm, float SpeedMps)
	{
		TourSlip::FWheelSlipVfxAudioState W;
		W.ContactPointCm = FVector3f(PosCm);
		W.ContactNormal = FVector3f(0.f, 0.f, 1.f);
		W.WheelLongAxis = FVector3f(1.f, 0.f, 0.f);
		W.WheelVelWorldMps = FVector3f(SpeedMps, 0.f, 0.f);
		W.RoadSpeedMps = SpeedMps;
		W.WheelRadiusM = 0.340f;
		W.TireWidthM = 0.325f;
		W.FzN = 3600.f;
		W.SurfaceKind = TourSlip::ESurfaceKind::DryAsphalt;
		W.bSupported = 1;
		return W;
	};

	// 1. M3 ACC-Intense quality budget scales cleanly (Epic 1.0x=2048, High 0.75x=1536, Med 0.50x=1024, Low 0.25x=512)
	//    & FOV-scaled rival cull reaches 160 m.
	TestEqual(TEXT("M3: Epic WetSpray budget == 2048 (1.0x)"), ResolveQualityBudget(TourSettings::EQualityPreset::Epic).MaxWetSprayPuffs, 2048);
	TestEqual(TEXT("M3: High WetSpray budget == 1536 (0.75x)"), ResolveQualityBudget(TourSettings::EQualityPreset::High).MaxWetSprayPuffs, 1536);
	TestEqual(TEXT("M3: Medium WetSpray budget == 1024 (0.50x)"), ResolveQualityBudget(TourSettings::EQualityPreset::Medium).MaxWetSprayPuffs, 1024);
	TestEqual(TEXT("M3: Low WetSpray budget == 512 (0.25x)"), ResolveQualityBudget(TourSettings::EQualityPreset::Low).MaxWetSprayPuffs, 512);
	TestTrue(TEXT("M3: WetSpray cull @ 75 deg == 85 m"), FMath::IsNearlyEqual(ComputeWetSprayCullDistCm(75.0f), 8500.f, 10.f));
	TestTrue(TEXT("M3: WetSpray cull @ 24 deg telephoto clamped to 160 m"), FMath::IsNearlyEqual(ComputeWetSprayCullDistCm(24.0f), 16000.f, 10.f));

	// 2. Focus car emits all 3 wet spray layers (ContactSplash + RoosterTail + DiffuserVortex), drops sharply on
	//    carved Dynamic Dry Line, and respects ACC-Intense PeakAlpha <= WetSprayFocusPeakAlphaCap.
	{
		FTourWetSprayPool WetPool;
		FTourWetSprayPool DryLinePool;
		WetPool.Initialize();
		DryLinePool.Initialize();

		const float WetArr[4] = { 0.90f, 0.90f, 0.90f, 0.90f };
		const float PuddleArr[4] = { 0.45f, 0.45f, 0.45f, 0.45f };
		const float NoDryLine[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
		const float StrongDryLine[4] = { 0.92f, 0.92f, 0.92f, 0.92f };

		for (int32 S = 0; S < 25; ++S)
		{
			const double X = double(S) * 140.0;
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeFastWetWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0), 52.f);
			}
			WetPool.StepCar(1u, Wheels, true, 650.f, 75.f, WetArr, PuddleArr, NoDryLine, true, 0.04f, 1.2f);
			WetPool.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true, FVector3f(4.0f, -2.0f, 0.0f));

			DryLinePool.StepCar(2u, Wheels, true, 650.f, 75.f, WetArr, PuddleArr, StrongDryLine, true, 0.04f, 1.2f);
			DryLinePool.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true, FVector3f(4.0f, -2.0f, 0.0f));
		}

		TestTrue(TEXT("M3: Wet tarmac at 52 m/s spawns high-density 3-layer wet spray"), WetPool.GetTotalPuffsSpawned() > 60);
		TestTrue(TEXT("M3: Layer 0 (ContactSplash) spawned"), WetPool.GetTotalPuffsSpawnedByLayer(EWetSprayLayer::ContactSplash) > 0);
		TestTrue(TEXT("M3: Layer 1 (RoosterTail) spawned"), WetPool.GetTotalPuffsSpawnedByLayer(EWetSprayLayer::RoosterTail) > 0);
		TestTrue(TEXT("M3: Layer 2 (DiffuserVortex) spawned"), WetPool.GetTotalPuffsSpawnedByLayer(EWetSprayLayer::DiffuserVortex) > 0);
		TestTrue(TEXT("M3: Wet spray focus PeakAlpha <= WetSprayFocusPeakAlphaCap"),
			WetPool.GetMaxActivePeakAlpha() > 0.08f && WetPool.GetMaxActivePeakAlpha() <= WetSprayFocusPeakAlphaCap + 1e-3f);
		TestTrue(TEXT("Carved Dynamic Dry Line sharply suppresses wet spray vs off-line puddles"),
			DryLinePool.GetTotalPuffsSpawned() * 2 < WetPool.GetTotalPuffsSpawned());
		TestTrue(TEXT("WetSprayPool vertices remain finite"), WetPool.HasFiniteVertices());
	}

	// 3. ACC-Intense rival spray obeys PeakAlpha <= WetSprayRivalPeakAlphaCap and telephoto cull up to 160 m.
	{
		FTourWetSprayPool RivalWide;
		FTourWetSprayPool RivalTele;
		RivalWide.Initialize();
		RivalTele.Initialize();

		const float WetArr[4] = { 0.85f, 0.85f, 0.85f, 0.85f };
		const float PuddleArr[4] = { 0.30f, 0.30f, 0.30f, 0.30f };
		const float ZeroArr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

		for (int32 S = 0; S < 20; ++S)
		{
			const double X = double(S) * 140.0;
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeFastWetWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0), 48.f);
			}
			RivalWide.StepCar(11u, Wheels, false, 9500.f, 75.f, WetArr, PuddleArr, ZeroArr, true, 0.04f, 1.0f);
			RivalWide.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true);

			RivalTele.StepCar(12u, Wheels, false, 11500.f, 30.f, WetArr, PuddleArr, ZeroArr, true, 0.04f, 1.0f);
			RivalTele.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true);
		}

		TestEqual(TEXT("Rival @ 95 m / 75 deg FOV culled (0 spray puffs)"), int32(RivalWide.GetTotalPuffsSpawned()), 0);
		TestTrue(TEXT("Rival @ 115 m / 30 deg telephoto FOV spawns 3-layer spray puffs"), RivalTele.GetTotalPuffsSpawned() > 0);
		TestTrue(TEXT("M3: ACC-Intense rival wet spray PeakAlpha within (0.10, WetSprayRivalPeakAlphaCap]"),
			RivalTele.GetMaxActiveRivalPeakAlpha() > 0.10f &&
			RivalTele.GetMaxActiveRivalPeakAlpha() <= WetSprayRivalPeakAlphaCap + 1e-3f);
	}

	// 4. Visuals 2.2B Wave 1: Unbraked outer tire spray stays pure cool grey (zero pink contamination),
	//    while central 4 Hz FIA rain strobe tints DiffuserVortex only and braking tints outer rear plumes.
	{
		const float WetArr[4] = { 0.90f, 0.90f, 0.90f, 0.90f };
		const float PuddleArr[4] = { 0.40f, 0.40f, 0.40f, 0.40f };
		const float ZeroArr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

		// 4a. Unbraked (BrakeDrive=0.0) with 4 Hz FIA rain strobe ON (1.0): outer RoosterTail & ContactSplash stay cool grey,
		//     central DiffuserVortex picks up crimson strobe glow.
		FTourWetSprayPool UnbrakedStrobeOn;
		UnbrakedStrobeOn.Initialize();
		for (int32 S = 0; S < 20; ++S)
		{
			const double X = double(S) * 140.0;
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeFastWetWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0), 50.f);
			}
			UnbrakedStrobeOn.StepCar(41u, Wheels, true, 650.f, 75.f, WetArr, PuddleArr, ZeroArr,
				/*bRainLightTint=*/true, 0.04f, /*BrakeRedDrive=*/0.0f, FWetSprayPackQuota{}, /*RainStrobeDrive=*/1.0f);
			UnbrakedStrobeOn.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true);
		}
		const FLinearColor OuterRooster = UnbrakedStrobeOn.GetMaxRedActiveBaseRgbByLayer(EWetSprayLayer::RoosterTail);
		const FLinearColor OuterSplash  = UnbrakedStrobeOn.GetMaxRedActiveBaseRgbByLayer(EWetSprayLayer::ContactSplash);
		const FLinearColor CenterVortex = UnbrakedStrobeOn.GetMaxRedActiveBaseRgbByLayer(EWetSprayLayer::DiffuserVortex);
		TestTrue(TEXT("Visuals 2.2B: Unbraked outer RoosterTail stays pure cool grey (R < G < B, R <= 0.60)"),
			OuterRooster.R > 0.4f && OuterRooster.R <= 0.60f && OuterRooster.R < OuterRooster.G && OuterRooster.G < OuterRooster.B);
		TestTrue(TEXT("Visuals 2.2B: Unbraked ContactSplash stays pure cool grey (R < G < B, R <= 0.60)"),
			OuterSplash.R > 0.4f && OuterSplash.R <= 0.60f && OuterSplash.R < OuterSplash.G && OuterSplash.G < OuterSplash.B);
		TestTrue(TEXT("Visuals 2.2B: Central DiffuserVortex receives 4 Hz FIA rain-light crimson pulse (R > 1.0)"),
			CenterVortex.R > 1.0f);

		// 4b. Unbraked with 4 Hz FIA rain strobe OFF (0.0): ALL 3 layers remain pure cool storm grey.
		FTourWetSprayPool UnbrakedStrobeOff;
		UnbrakedStrobeOff.Initialize();
		for (int32 S = 0; S < 20; ++S)
		{
			const double X = double(S) * 140.0;
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeFastWetWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0), 50.f);
			}
			UnbrakedStrobeOff.StepCar(42u, Wheels, true, 650.f, 75.f, WetArr, PuddleArr, ZeroArr,
				/*bRainLightTint=*/true, 0.04f, /*BrakeRedDrive=*/0.0f, FWetSprayPackQuota{}, /*RainStrobeDrive=*/0.0f);
			UnbrakedStrobeOff.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true);
		}
		const FLinearColor OffVortex = UnbrakedStrobeOff.GetMaxRedActiveBaseRgbByLayer(EWetSprayLayer::DiffuserVortex);
		TestTrue(TEXT("Visuals 2.2B: Unbraked DiffuserVortex stays pure cool grey during FIA rain strobe OFF phase"),
			OffVortex.R > 0.4f && OffVortex.R <= 0.60f && OffVortex.R < OffVortex.G && OffVortex.G < OffVortex.B);

		// 4c. Hard braking (BrakeDrive=1.0): outer rear RoosterTail receives crimson brake backscatter.
		FTourWetSprayPool BrakedPool;
		BrakedPool.Initialize();
		for (int32 S = 0; S < 20; ++S)
		{
			const double X = double(S) * 140.0;
			TourSlip::FWheelSlipVfxAudioState Wheels[4];
			for (int32 C = 0; C < 4; ++C)
			{
				Wheels[C] = MakeFastWetWheel(FVector(X + (C < 2 ? 150.0 : -150.0), (C % 2) ? 85.0 : -85.0, 0.0), 50.f);
			}
			BrakedPool.StepCar(43u, Wheels, true, 650.f, 75.f, WetArr, PuddleArr, ZeroArr,
				/*bRainLightTint=*/true, 0.04f, /*BrakeRedDrive=*/1.15f, FWetSprayPackQuota{}, /*RainStrobeDrive=*/0.0f);
			BrakedPool.StepSimulationAndCommit(nullptr, FVector::ZeroVector, FRotator::ZeroRotator, 0.04f, true);
		}
		const FLinearColor BrakedRooster = BrakedPool.GetMaxRedActiveBaseRgbByLayer(EWetSprayLayer::RoosterTail);
		TestTrue(TEXT("Visuals 2.2B: Braking lights rear RoosterTail with crimson backscatter (R > 1.0)"),
			BrakedRooster.R > 1.0f);
	}

	// 5. ATourTireEffectsManager WetSprayMesh anti-ghosting hygiene & sort priority == 1.
	ATourTireEffectsManager* Mgr = NewObject<ATourTireEffectsManager>(GetTransientPackage());
	if (TestNotNull(TEXT("ATourTireEffectsManager constructed for wet spray test"), Mgr))
	{
		Mgr->InitializeEffects();
		const UTourVfxQuadMeshComponent* SprayComp = Mgr->GetWetSprayComponent();
		if (TestNotNull(TEXT("WetSpray VFX mesh exists"), SprayComp))
		{
			TestFalse(TEXT("WetSpray CastShadow disabled"), SprayComp->CastShadow != 0);
			TestFalse(TEXT("WetSpray bVisibleInRayTracing disabled"), SprayComp->bVisibleInRayTracing != 0);
			TestFalse(TEXT("WetSpray bAffectDynamicIndirectLighting disabled"), SprayComp->bAffectDynamicIndirectLighting != 0);
			TestEqual(TEXT("WetSpray TranslucencySortPriority == 1 (< Backfire 2 < Rain 3)"),
				SprayComp->TranslucencySortPriority, 1);
		}
	}

	return !HasAnyErrors();
}

#endif
