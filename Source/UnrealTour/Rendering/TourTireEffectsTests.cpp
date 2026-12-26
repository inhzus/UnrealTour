#include "TourTireEffects.h"

#include "../Vehicle/TourCarBody.h"
#include "Engine/EngineTypes.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"
#include "ProceduralMeshComponent.h"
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

	if (const UProceduralMeshComponent* SkidComp = Mgr->GetSkidmarkComponent())
	{
		TestTrue(TEXT("Skidmark PMC section count <= 2"), SkidComp->GetNumSections() <= 2);
	}
	if (const UProceduralMeshComponent* SmokeComp = Mgr->GetSmokeComponent())
	{
		TestEqual(TEXT("Smoke PMC section count == 1"), SmokeComp->GetNumSections(), 1);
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
		TestTrue(TEXT("M_DynamicSkidmark uses MSM_Unlit (zero Lumen GI/Reflections cost)"),
			SkidMat->GetShadingModels().HasShadingModel(MSM_Unlit));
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
		TestTrue(TEXT("M_TireSmokePlume uses MSM_Unlit (zero Lumen GI/Reflections)"),
			SmokeMat->GetShadingModels().HasShadingModel(MSM_Unlit));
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
		const UProceduralMeshComponent* Comps[2] = { Mgr->GetSkidmarkComponent(), Mgr->GetSmokeComponent() };
		for (int32 I = 0; I < 2; ++I)
		{
			const UProceduralMeshComponent* C = Comps[I];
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

#endif
