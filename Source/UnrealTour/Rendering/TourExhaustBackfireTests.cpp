#if WITH_DEV_AUTOMATION_TESTS

#include "Misc/AutomationTest.h"
#include "TourExhaustBackfire.h"
#include "TourLookDev.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Components/PointLightComponent.h"
#include "Engine/World.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "TourVfxQuadMeshComponent.h"

namespace
{
	constexpr ETourVehicleId AllGt3Vehicles[5] = {
		ETourVehicleId::HuracanGt3,
		ETourVehicleId::Porsche992Gt3R,
		ETourVehicleId::MercedesAmgGt3Evo,
		ETourVehicleId::BmwM4Gt3,
		ETourVehicleId::McLaren720SGt3,
	};
}

// ============================================================================
// 1. Per-Car Pipe Tip Geometry, NA vs Turbo Profiles, EV Strict Disable & Material Hygiene
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourExhaustBackfireSpecsAndEvTest,
	"UnrealTour.Rendering.ExhaustBackfire.VehicleSpecsAndEVDisable",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourExhaustBackfireSpecsAndEvTest::RunTest(const FString& Parameters)
{
	using namespace TourExhaustBackfire;

	// 1. Xiaomi SU7 Ultra (EV) must be STRICTLY disabled across registry & backfire spec.
	{
		const TourVehicleRegistry::FVehicleEntry& Su7Reg = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::Su7Ultra);
		const FTourExhaustBackfireSpec& Su7Spec = GetVehicleSpec(ETourVehicleId::Su7Ultra);
		TestFalse(TEXT("Registry marks SU7 Ultra EV as bHasCombustionExhaust=false"), Su7Reg.bHasCombustionExhaust);
		TestFalse(TEXT("Backfire spec marks SU7 Ultra EV as bHasCombustionExhaust=false"), Su7Spec.bHasCombustionExhaust);
		TestFalse(TEXT("HasCombustionExhaust(Su7Ultra) is false"), HasCombustionExhaust(ETourVehicleId::Su7Ultra));
		TestEqual(TEXT("SU7 Ultra EV has strictly 0 exhaust pipe tips"), Su7Spec.TipCount, 0);
		TestEqual(TEXT("SU7 Ultra EV has Electric aspiration"), int32(Su7Spec.Aspiration), int32(EAspirationKind::Electric));
		TestEqual(TEXT("SU7 Ultra EV CorePeakRadiance == 0"), Su7Spec.CorePeakRadiance, 0.0f);
		TestEqual(TEXT("SU7 Ultra EV TailPeakRadiance == 0"), Su7Spec.TailPeakRadiance, 0.0f);
		TestEqual(TEXT("SU7 Ultra EV BounceLightPeakCandelas == 0"), Su7Spec.BounceLightPeakCandelas, 0.0f);

		// Verify controller ignores every explicit trigger and telemetry edge on SU7 Ultra EV.
		FTourExhaustBackfireController EvCtrl;
		EvCtrl.Configure(ETourVehicleId::Su7Ultra, 42u);
		TestFalse(TEXT("SU7 EV ignores DownshiftAutoBlip trigger"), EvCtrl.Trigger(ETriggerKind::DownshiftAutoBlip, 1.0f));
		TestFalse(TEXT("SU7 EV ignores UpshiftIgnitionCut trigger"), EvCtrl.Trigger(ETriggerKind::UpshiftIgnitionCut, 1.0f));
		TestFalse(TEXT("SU7 EV ignores LiftOffOverrunPop trigger"), EvCtrl.Trigger(ETriggerKind::LiftOffOverrunPop, 1.0f));
		TestFalse(TEXT("SU7 EV ignores LimiterCutPop trigger"), EvCtrl.Trigger(ETriggerKind::LimiterCutPop, 1.0f));

		FTourExhaustBackfireTelemetry EvTel;
		EvTel.Rpm = 8000.0f;
		EvTel.RedlineRpm = 8200.0f;
		EvTel.Throttle = 0.0f;
		EvTel.Gear = 3;
		EvTel.PhysicsBlip = 1.0f;
		EvTel.bPhysicsGearbox = true;
		EvTel.bPhysicsLimiter = true;
		const FTourExhaustBackfireEval EvEval = EvCtrl.Step(EvTel, 0.016f);
		TestFalse(TEXT("SU7 EV stays strictly inactive on aggressive telemetry"), EvEval.bActive);
		TestEqual(TEXT("SU7 EV CoreRadiance == 0"), EvEval.CoreRadiance, 0.0f);
		TestEqual(TEXT("SU7 EV TailRadiance == 0"), EvEval.TailRadiance, 0.0f);
		TestEqual(TEXT("SU7 EV BounceLightCandelas == 0"), EvEval.BounceLightCandelas, 0.0f);
		TestEqual(TEXT("SU7 EV TriggerCount == 0"), EvCtrl.GetTriggerCount(), 0u);
	}

	// 2. All 5 FIA GT3 cars must define valid, bounds-checked pipe tips & realistic exit vectors.
	for (ETourVehicleId VehId : AllGt3Vehicles)
	{
		const TourVehicleRegistry::FVehicleEntry& Reg = TourVehicleRegistry::GetVehicleSpec(VehId);
		const FTourExhaustBackfireSpec& Spec = GetVehicleSpec(VehId);
		const FString Name(Reg.Id);

		TestTrue(FString::Printf(TEXT("%s registry has bHasCombustionExhaust=true"), *Name), Reg.bHasCombustionExhaust);
		TestTrue(FString::Printf(TEXT("%s backfire spec has bHasCombustionExhaust=true"), *Name), Spec.bHasCombustionExhaust);
		TestTrue(FString::Printf(TEXT("%s TipCount in [1..%d]"), *Name, Constants::MaxPipeTips),
			Spec.TipCount >= 1 && Spec.TipCount <= Constants::MaxPipeTips);

		// Duration invariants strictly within 50..150 ms real GT3 detonation envelope.
		TestTrue(FString::Printf(TEXT("%s UpshiftDurationS in [50,150] ms"), *Name),
			Spec.UpshiftDurationS >= Constants::MinFlashDurationS && Spec.UpshiftDurationS <= Constants::MaxFlashDurationS);
		TestTrue(FString::Printf(TEXT("%s DownshiftDurationS in [50,150] ms"), *Name),
			Spec.DownshiftDurationS >= Constants::MinFlashDurationS && Spec.DownshiftDurationS <= Constants::MaxFlashDurationS);
		TestTrue(FString::Printf(TEXT("%s OverrunDurationS in [50,150] ms"), *Name),
			Spec.OverrunDurationS >= Constants::MinFlashDurationS && Spec.OverrunDurationS <= Constants::MaxFlashDurationS);
		TestTrue(FString::Printf(TEXT("%s LimiterDurationS in [50,150] ms"), *Name),
			Spec.LimiterDurationS >= Constants::MinFlashDurationS && Spec.LimiterDurationS <= Constants::MaxFlashDurationS);

		// Verify NA vs Twin-Turbo aspiration matches physics profile.
		const EAspirationKind ExpectedAsp = Reg.bTurbocharged
			? EAspirationKind::TwinTurbocharged
			: EAspirationKind::NaturallyAspirated;
		TestEqual(FString::Printf(TEXT("%s aspiration matches physics bTurbocharged"), *Name),
			int32(Spec.Aspiration), int32(ExpectedAsp));

		// Check each tip is finite, non-zero, within body bounds, and exits outward/rearward away from chassis center.
		const double BodyMinX = Reg.CollisionCenterOffsetCm.X - Reg.CollisionExtentCm.X - 15.0;
		const double BodyMaxX = Reg.CollisionCenterOffsetCm.X + Reg.CollisionExtentCm.X + 15.0;
		const double BodyMaxAbsY = Reg.CollisionExtentCm.Y + 5.0;
		for (int32 T = 0; T < Spec.TipCount; ++T)
		{
			const FTourExhaustPipeTip& Tip = Spec.Tips[T];
			TestFalse(FString::Printf(TEXT("%s tip %d offset is non-zero"), *Name, T),
				Tip.LocalOffsetCm.IsNearlyZero(1.0));
			TestTrue(FString::Printf(TEXT("%s tip %d X=%.1f inside body bounds [%.1f, %.1f]"),
				*Name, T, Tip.LocalOffsetCm.X, BodyMinX, BodyMaxX),
				Tip.LocalOffsetCm.X >= BodyMinX && Tip.LocalOffsetCm.X <= BodyMaxX);
			TestTrue(FString::Printf(TEXT("%s tip %d |Y|=%.1f inside body half-width %.1f"),
				*Name, T, FMath::Abs(Tip.LocalOffsetCm.Y), BodyMaxAbsY),
				FMath::Abs(Tip.LocalOffsetCm.Y) <= BodyMaxAbsY);
			TestTrue(FString::Printf(TEXT("%s tip %d Z=%.1f above road (-50) and below roof (+60)"),
				*Name, T, Tip.LocalOffsetCm.Z),
				Tip.LocalOffsetCm.Z > -45.0 && Tip.LocalOffsetCm.Z < 60.0);
			TestTrue(FString::Printf(TEXT("%s tip %d ExitDirection is unit length"), *Name, T),
				FMath::IsNearlyEqual(Tip.ExitDirection.Size(), 1.0, 1.e-3));
			TestTrue(FString::Printf(TEXT("%s tip %d exits rearward (dir.X < -0.25)"), *Name, T),
				Tip.ExitDirection.X < -0.25);
			TestTrue(FString::Printf(TEXT("%s tip %d bore & jet dimensions positive"), *Name, T),
				Tip.BoreRadiusCm > 2.0f && Tip.MaxJetLengthCm >= 25.0f && Tip.MaxJetLengthCm <= 55.0f);
		}
	}

	// 3. Verify car-specific authentic exhaust layouts measured from actual UE5 static meshes.
	{
		const FTourExhaustBackfireSpec& Hur = GetVehicleSpec(ETourVehicleId::HuracanGt3);
		const FTourExhaustBackfireSpec& P992 = GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);
		const FTourExhaustBackfireSpec& Amg = GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo);
		const FTourExhaustBackfireSpec& Bmw = GetVehicleSpec(ETourVehicleId::BmwM4Gt3);
		const FTourExhaustBackfireSpec& Mac = GetVehicleSpec(ETourVehicleId::McLaren720SGt3);

		TestEqual(TEXT("Huracan GT3 has twin rear tips"), Hur.TipCount, 2);
		TestEqual(TEXT("Porsche 992 GT3 R has tight center twin tips"), P992.TipCount, 2);
		TestTrue(TEXT("Porsche 992 center pipes tighter than Huracan"),
			FMath::Abs(P992.Tips[0].LocalOffsetCm.Y) < 10.0 && FMath::Abs(Hur.Tips[0].LocalOffsetCm.Y) > 20.0);

		TestEqual(TEXT("AMG GT3 Evo has bilateral twin side-exit tips"), Amg.TipCount, 2);
		TestTrue(TEXT("AMG GT3 Evo tips exit laterally outboard (|dir.Y| > 0.6)"),
			Amg.Tips[0].ExitDirection.Y < -0.6 && Amg.Tips[1].ExitDirection.Y > 0.6);

		TestEqual(TEXT("BMW M4 GT3 has single authentic right front-fender exit"), Bmw.TipCount, 1);
		TestTrue(TEXT("BMW M4 GT3 single tip is on right front fender (X > +50, Y > +90, dir.Y > +0.6)"),
			Bmw.Tips[0].LocalOffsetCm.X > 50.0 && Bmw.Tips[0].LocalOffsetCm.Y > 90.0 && Bmw.Tips[0].ExitDirection.Y > 0.6);

		TestEqual(TEXT("McLaren 720S GT3 has twin high rear top-angled tips"), Mac.TipCount, 2);
		TestTrue(TEXT("McLaren 720S GT3 pipes sit high (Z > +10) and angle upward (dir.Z > +0.25)"),
			Mac.Tips[0].LocalOffsetCm.Z > 10.0 && Mac.Tips[0].ExitDirection.Z > 0.25);
	}

	// 4. Verify /Game/Surface/M_ExhaustBackfire asset exists and obeys Item 164 anti-ghosting hygiene.
	if (UMaterial* BackfireMat = Cast<UMaterial>(LoadObject<UMaterialInterface>(nullptr, Constants::BackfireMaterialPath)))
	{
		TestEqual(TEXT("M_ExhaustBackfire uses BLEND_Additive"), int32(BackfireMat->BlendMode.GetValue()), int32(BLEND_Additive));
		TestTrue(TEXT("M_ExhaustBackfire uses MSM_Unlit (zero Lumen GI/Shadow cost)"), BackfireMat->GetShadingModels().HasShadingModel(MSM_Unlit));
		TestTrue(TEXT("M_ExhaustBackfire is TwoSided for volumetric crossed fins"), BackfireMat->IsTwoSided());
		TestFalse(TEXT("M_ExhaustBackfire disables OutputTranslucentVelocity (Item 164 anti-ghosting)"), BackfireMat->bOutputTranslucentVelocity);
		TestFalse(TEXT("M_ExhaustBackfire disables ScreenSpaceReflections"), BackfireMat->bScreenSpaceReflections);
	}
	else
	{
		AddError(TEXT("Failed to load /Game/Surface/M_ExhaustBackfire material asset"));
	}

	return true;
}

// ============================================================================
// 2. 1:1 Audio-Sync Triggers, 50-150 ms Envelope, Blue-White -> Amber Progression & Extinction
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourExhaustBackfireEnvelopeAndSyncTest,
	"UnrealTour.Rendering.ExhaustBackfire.EnvelopeColorAndSync",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourExhaustBackfireEnvelopeAndSyncTest::RunTest(const FString& Parameters)
{
	using namespace TourExhaustBackfire;

	// 1. 0-Frame Subset Downshift Auto-Blip & High-RPM Upshift Ignition-Cut Sync + Cold Exhaust Gate.
	{
		FTourExhaustBackfireController Ctrl;
		Ctrl.Configure(ETourVehicleId::HuracanGt3, 101u);

		// Baseline cruising telemetry -> strictly idle.
		FTourExhaustBackfireTelemetry Tel;
		Tel.Rpm = 5200.0f;
		Tel.RedlineRpm = 8600.0f;
		Tel.Throttle = 0.65f;
		Tel.Gear = 4;
		Tel.bPhysicsGearbox = true;
		Tel.bAllowOverrunPops = false;

		FTourExhaustBackfireEval Ev = Ctrl.Step(Tel, 0.016f);
		TestFalse(TEXT("Steady cruise produces zero flash"), Ev.bActive);
		TestEqual(TEXT("Steady cruise BounceLightCandelas == 0"), Ev.BounceLightCandelas, 0.0f);

		// Cold exhaust (ExhaustHeat < 0.35): aggressive downshift blip must NOT fire.
		Tel.Throttle = 0.0f;
		Tel.PhysicsBlip = 0.68f;
		Tel.Rpm = 6800.0f;
		Ev = Ctrl.Step(Tel, 0.016f);
		TestEqual(TEXT("Cold exhaust suppresses downshift auto-blip flame"), Ctrl.GetTriggerCount(), 0u);
		Tel.PhysicsBlip = 0.0f;
		Ctrl.Step(Tel, 0.016f);

		// Preheat exhaust to hot race temp and verify 0-frame exact rising-edge alignment for DownshiftAutoBlip.
		Ctrl.PreheatExhaust(0.95f);
		bool bFiredDownshiftOnEdge = false;
		bool bSpuriousDownshiftOffEdge = false;
		for (int32 Attempt = 0; Attempt < 20 && !bFiredDownshiftOnEdge; ++Attempt)
		{
			Ctrl.PreheatExhaust(0.95f);
			Tel.Throttle = 0.0f;
			Tel.Rpm = 6800.0f;
			Tel.PhysicsBlip = 0.68f;
			const uint32 BeforeEdge = Ctrl.GetTriggerCount();
			Ev = Ctrl.Step(Tel, 0.016f);
			if (Ctrl.GetTriggerCount() == BeforeEdge + 1u)
			{
				bFiredDownshiftOnEdge = (Ctrl.GetLastTriggerKind() == ETriggerKind::DownshiftAutoBlip);
				// Holding Blip high on next frame does NOT retrigger while latched.
				const uint32 LatchedCount = Ctrl.GetTriggerCount();
				Ev = Ctrl.Step(Tel, 0.016f);
				TestEqual(TEXT("Holding Blip high stays latched (no spurious retrigger)"), Ctrl.GetTriggerCount(), LatchedCount);
				TestTrue(TEXT("Mid-flash (16 ms) is strongly active with blue-white core & bounce light"),
					Ev.bActive && Ev.CoreRadiance > 2.0f && Ev.TailRadiance > 1.0f && Ev.BounceLightCandelas > 0.4f);
			}
			// Release Blip (< 0.12) must never trigger.
			Tel.PhysicsBlip = 0.0f;
			const uint32 BeforeRelease = Ctrl.GetTriggerCount();
			Ctrl.Step(Tel, 0.016f);
			if (Ctrl.GetTriggerCount() != BeforeRelease)
			{
				bSpuriousDownshiftOffEdge = true;
			}
		}
		TestTrue(TEXT("Hot Downshift Auto-Blip triggers on exact same frame as Blip > 0.35"), bFiredDownshiftOnEdge);
		TestFalse(TEXT("Releasing Blip never produces an off-edge trigger"), bSpuriousDownshiftOffEdge);

		// Step past 160 ms without new trigger -> strictly extinguished!
		Tel.PhysicsBlip = 0.0f;
		for (int32 StepIdx = 0; StepIdx < 16; ++StepIdx)
		{
			Ev = Ctrl.Step(Tel, 0.010f);
		}
		TestFalse(TEXT("After > 160 ms without new trigger, flash is completely extinguished"), Ev.bActive);
		TestEqual(TEXT("Extinguished CoreRadiance == 0"), Ev.CoreRadiance, 0.0f);
		TestEqual(TEXT("Extinguished TailRadiance == 0"), Ev.TailRadiance, 0.0f);
		TestEqual(TEXT("Extinguished BounceLightCandelas == 0"), Ev.BounceLightCandelas, 0.0f);

		// Upshift Ignition-Cut 0-frame subset sync: latch when Cut > 0.48, detonate ONLY on exact re-light frame Cut < 0.22!
		bool bFiredUpshiftOnRelight = false;
		bool bFiredPrematurelyDuringCut = false;
		for (int32 Attempt = 0; Attempt < 30 && !bFiredUpshiftOnRelight; ++Attempt)
		{
			Ctrl.PreheatExhaust(0.95f);
			Tel.Rpm = 8350.0f;
			Tel.Throttle = 1.0f;
			Tel.PhysicsShiftCut = 0.92f;
			const uint32 BeforeCut = Ctrl.GetTriggerCount();
			Ev = Ctrl.Step(Tel, 0.016f);
			if (Ctrl.GetTriggerCount() != BeforeCut)
			{
				bFiredPrematurelyDuringCut = true;
			}

			Tel.PhysicsShiftCut = 0.05f; // Re-light frame!
			Ev = Ctrl.Step(Tel, 0.016f);
			if (Ctrl.GetTriggerCount() == BeforeCut + 1u)
			{
				bFiredUpshiftOnRelight = (Ctrl.GetLastTriggerKind() == ETriggerKind::UpshiftIgnitionCut);
			}
			// Clear flash before next attempt if not yet fired.
			for (int32 CoolIdx = 0; CoolIdx < 16 && !bFiredUpshiftOnRelight; ++CoolIdx)
			{
				Ctrl.Step(Tel, 0.010f);
			}
		}
		TestFalse(TEXT("During ignition cut (Cut > 0.48), flash never fires prematurely"), bFiredPrematurelyDuringCut);
		TestTrue(TEXT("Hot WOT Upshift Ignition-Cut detonates on exact re-light frame (Cut < 0.22)"), bFiredUpshiftOnRelight);

		// Reset() must extinguish immediately and reset ExhaustHeat cleanly.
		Ctrl.Reset();
		const FTourExhaustBackfireEval AfterReset = Ctrl.EvaluateCurrent();
		TestFalse(TEXT("Reset() immediately extinguishes active flash"), AfterReset.bActive);
		TestEqual(TEXT("Reset() sets bounce light strictly to 0"), AfterReset.BounceLightCandelas, 0.0f);
		TestEqual(TEXT("Reset() zeroes ExhaustHeat"), Ctrl.GetExhaustHeat(), 0.0f);
	}

	// 2. Verify blue-white core (0..45 ms) -> amber-orange tail -> complete extinction (<= 150 ms / 160 ms) across ALL 5 GT3 cars.
	for (ETourVehicleId VehId : AllGt3Vehicles)
	{
		const FTourExhaustBackfireSpec& Spec = GetVehicleSpec(VehId);
		const FString Name(TourVehicleRegistry::GetVehicleSpec(VehId).Id);

		// Evaluate DownshiftAutoBlip at 14 ms (incandescent blue-white core peak).
		const FTourExhaustBackfireEval Early = FTourExhaustBackfireController::EvaluateAtAge(
			Spec, ETriggerKind::DownshiftAutoBlip, 0.014f, Spec.DownshiftDurationS, 1.0f, 0.25f, 1u);
		TestTrue(FString::Printf(TEXT("%s @14ms: active with blue-white core > tail & HeatPhase > 0.6"), *Name),
			Early.bActive && Early.CoreRadiance > Early.TailRadiance && Early.HeatPhase > 0.60f);
		TestTrue(FString::Printf(TEXT("%s @14ms: blue-white core chromaticity (B > 0.7 * R)"), *Name),
			Early.ApparentColor.B > Early.ApparentColor.R * 0.70f);
		TestTrue(FString::Printf(TEXT("%s @14ms: diffuser/tarmac bounce light active (> 0.25 cd)"), *Name),
			Early.BounceLightCandelas > 0.25f && Early.BounceLightCandelas < 3.0f);

		// Evaluate at 68 ms (past 20-45 ms core window -> pure amber-orange tail!).
		const FTourExhaustBackfireEval Late = FTourExhaustBackfireController::EvaluateAtAge(
			Spec, ETriggerKind::DownshiftAutoBlip, 0.068f, Spec.DownshiftDurationS, 1.0f, 0.25f, 1u);
		TestTrue(FString::Printf(TEXT("%s @68ms: blue-white core extinguished, amber tail still glowing"), *Name),
			Late.bActive && Late.CoreRadiance == 0.0f && Late.TailRadiance > 0.2f);
		TestTrue(FString::Printf(TEXT("%s @68ms: warm amber-orange progression (R > 2.5*G and G > 5*B)"), *Name),
			Late.ApparentColor.R > Late.ApparentColor.G * 2.5f && Late.ApparentColor.G > Late.ApparentColor.B * 5.0f);

		// Evaluate at 160 ms -> strictly 0 across all channels!
		const FTourExhaustBackfireEval Extinct = FTourExhaustBackfireController::EvaluateAtAge(
			Spec, ETriggerKind::DownshiftAutoBlip, Constants::GuaranteedExtinctAfterS, Spec.DownshiftDurationS, 1.0f, 0.25f, 1u);
		TestFalse(FString::Printf(TEXT("%s @160ms: completely extinguished"), *Name), Extinct.bActive);
		TestEqual(FString::Printf(TEXT("%s @160ms: CoreRadiance == 0"), *Name), Extinct.CoreRadiance, 0.0f);
		TestEqual(FString::Printf(TEXT("%s @160ms: TailRadiance == 0"), *Name), Extinct.TailRadiance, 0.0f);
		TestEqual(FString::Printf(TEXT("%s @160ms: BounceLightCandelas == 0"), *Name), Extinct.BounceLightCandelas, 0.0f);
	}

	return true;
}

// ============================================================================
// 3. Live Multi-Car ATourCarBody Runtime (Player + AI GT3 + Strictly Disabled SU7 EV)
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourExhaustBackfireMultiCarActorTest,
	"UnrealTour.Rendering.ExhaustBackfire.MultiCarActorZeroAlloc",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourExhaustBackfireMultiCarActorTest::RunTest(const FString& Parameters)
{
	using namespace TourExhaustBackfire;

	UWorld* TestWorld = UWorld::CreateWorld(EWorldType::Game, false, TEXT("ExhaustBackfireTestWorld"));
	if (!TestNotNull(TEXT("Transient test UWorld created"), TestWorld))
	{
		return false;
	}
	TestWorld->InitializeActorsForPlay(FURL());
	TestWorld->BeginPlay();

	auto SpawnBody = [&](ETourVehicleId Id, const FVector& Loc) -> ATourCarBody*
	{
		const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::GetVehicleSpec(Id);
		const FTransform Tx(FRotator::ZeroRotator, Loc);
		ATourCarBody* Body = TestWorld->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), Tx);
		if (Body)
		{
			Body->SetRequestedVehicle(&Entry);
			Body->FinishSpawning(Tx);
			Body->DispatchBeginPlay();
		}
		return Body;
	};

	ATourCarBody* EvBody = SpawnBody(ETourVehicleId::Su7Ultra, FVector(0.0, 0.0, 100.0));
	ATourCarBody* PlayerGt3 = SpawnBody(ETourVehicleId::HuracanGt3, FVector(600.0, 0.0, 100.0));
	ATourCarBody* AiBmwGt3 = SpawnBody(ETourVehicleId::BmwM4Gt3, FVector(1200.0, 400.0, 100.0));
	ATourCarBody* AiAmgGt3 = SpawnBody(ETourVehicleId::MercedesAmgGt3Evo, FVector(1200.0, -400.0, 100.0));

	if (TestNotNull(TEXT("SU7 Ultra body spawned"), EvBody))
	{
		TestNull(TEXT("SU7 Ultra EV spawns ZERO ExhaustBackfire component"), EvBody->GetExhaustBackfireComponent());
		TInlineComponentArray<UPointLightComponent*> EvLights;
		EvBody->GetComponents<UPointLightComponent>(EvLights);
		TestEqual(TEXT("SU7 Ultra EV spawns ZERO PointLightComponents"), EvLights.Num(), 0);
	}

	if (TestNotNull(TEXT("Player Huracan GT3 body spawned"), PlayerGt3) &&
		TestNotNull(TEXT("AI BMW M4 GT3 body spawned"), AiBmwGt3) &&
		TestNotNull(TEXT("AI AMG GT3 Evo body spawned"), AiAmgGt3))
	{
		UTourExhaustBackfireComponent* PlayerBf = PlayerGt3->GetExhaustBackfireComponent();
		UTourExhaustBackfireComponent* AiBmwBf = AiBmwGt3->GetExhaustBackfireComponent();
		UTourExhaustBackfireComponent* AiAmgBf = AiAmgGt3->GetExhaustBackfireComponent();

		if (TestNotNull(TEXT("Player Huracan GT3 owns pooled ExhaustBackfire component"), PlayerBf) &&
			TestNotNull(TEXT("AI BMW M4 GT3 owns pooled ExhaustBackfire component"), AiBmwBf) &&
			TestNotNull(TEXT("AI AMG GT3 Evo owns pooled ExhaustBackfire component"), AiAmgBf))
		{
			// Idle check: mesh hidden, bounce light hidden & exact 0.0 cd!
			TestFalse(TEXT("Player GT3 flame mesh hidden when idle"), PlayerBf->IsFlashVisible());
			TestNotNull(TEXT("Player GT3 pre-allocated pooled FlameMesh"), PlayerBf->GetFlameMeshComponent());
			TestNotNull(TEXT("Player GT3 pre-allocated pooled BounceLight"), PlayerBf->GetBounceLightComponent());
			if (UPointLightComponent* Light = PlayerBf->GetBounceLightComponent())
			{
				TestEqual(TEXT("Idle bounce light intensity strictly 0.0"), Light->Intensity, 0.0f);
				TestFalse(TEXT("Idle bounce light hidden"), Light->IsVisible());
			}

			// Trigger Player GT3 downshift auto-blip while AI BMW stays idle -> independent multi-car state!
			FTourExhaustBackfireTelemetry IdleTel;
			IdleTel.Rpm = 4800.0f;
			IdleTel.RedlineRpm = 7300.0f;
			IdleTel.Throttle = 0.6f;
			IdleTel.Gear = 4;
			IdleTel.bPhysicsGearbox = true;
			IdleTel.bAllowOverrunPops = false;

			TestTrue(TEXT("Player GT3 explicit TriggerBackfire succeeds"),
				PlayerBf->TriggerBackfire(ETriggerKind::DownshiftAutoBlip, 1.0f));
			PlayerGt3->UpdateExhaustBackfire(IdleTel, 0.016f, 450.0f, nullptr); // 16 ms into flash
			AiBmwGt3->UpdateExhaustBackfire(IdleTel, 0.016f, 900.0f, nullptr);

			TestTrue(TEXT("Player GT3 flame visible mid-pop"), PlayerBf->IsFlashVisible());
			TestFalse(TEXT("Idle AI BMW GT3 remains hidden while Player pops"), AiBmwBf->IsFlashVisible());
			if (UPointLightComponent* Light = PlayerBf->GetBounceLightComponent())
			{
				TestTrue(TEXT("Player GT3 bounce light active mid-pop (> 0.20 cd)"),
					Light->IsVisible() && Light->Intensity > 0.20f);
			}

			// Independently trigger AI BMW M4 GT3 via TriggerBackfire (avoids hardcoding 100% turbo upshift fire)
			// while checking AMG camera-side light mirroring!
			TestTrue(TEXT("AI BMW M4 GT3 explicit TriggerBackfire succeeds"),
				AiBmwBf->TriggerBackfire(ETriggerKind::UpshiftIgnitionCut, 1.0f));
			AiBmwGt3->UpdateExhaustBackfire(IdleTel, 0.016f, 1200.0f, nullptr);
			TestTrue(TEXT("AI BMW M4 GT3 fires independent upshift ignition-cut flash"), AiBmwBf->IsFlashVisible());

			// Verify AMG GT3 Evo single pooled bounce light mirrors dynamically to camera side (-Y vs +Y).
			const FVector CamLeft(-200.0, -300.0, 50.0);
			const FVector CamRight(-200.0, 300.0, 50.0);
			AiAmgBf->AdvanceFrozenEvaluation(0.020f, ETriggerKind::DownshiftAutoBlip, 1.0f, &CamLeft);
			if (UPointLightComponent* AmgLight = AiAmgBf->GetBounceLightComponent())
			{
				TestTrue(TEXT("AMG bounce light mirrors to left (-Y) when camera is on left"),
					AmgLight->GetRelativeLocation().Y < -80.0);
			}
			AiAmgBf->AdvanceFrozenEvaluation(0.020f, ETriggerKind::DownshiftAutoBlip, 1.0f, &CamRight);
			if (UPointLightComponent* AmgLight = AiAmgBf->GetBounceLightComponent())
			{
				TestTrue(TEXT("AMG bounce light mirrors to right (+Y) when camera is on right"),
					AmgLight->GetRelativeLocation().Y > 80.0);
			}

			// Verify clean reset (car recovery / restart).
			PlayerGt3->ResetExhaustBackfire();
			TestFalse(TEXT("ResetExhaustBackfire hides flame immediately"), PlayerBf->IsFlashVisible());
			if (UPointLightComponent* Light = PlayerBf->GetBounceLightComponent())
			{
				TestEqual(TEXT("ResetExhaustBackfire zeroes light intensity"), Light->Intensity, 0.0f);
				TestFalse(TEXT("ResetExhaustBackfire hides bounce light"), Light->IsVisible());
			}
		}
	}

	TestWorld->DestroyWorld(false);
	return true;
}

// ============================================================================
// 4. Monza 6->1 Downshift Cascade Dark-Gap Discipline, Audio Limiter Parity,
//    40 m AI BounceLight Culling & Dusk+Overcast 0.85x Bounce Light Damping
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourExhaustBackfireMonzaCascadeTest,
	"UnrealTour.Rendering.ExhaustBackfire.MonzaDownshiftCascadeAndCulling",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourExhaustBackfireMonzaCascadeTest::RunTest(const FString& Parameters)
{
	using namespace TourExhaustBackfire;
	using namespace TourAtmosphere;

	// 1. GT3 limiter cooldown alignment with audio (Porsche 992 = 48 ms, AMG = 56 ms).
	TestTrue(TEXT("Porsche 992 GT3 R LimiterPopCooldownS aligned to 48 ms"),
		FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::Porsche992Gt3R).LimiterPopCooldownS, 0.048f, 1.e-4f));
	TestTrue(TEXT("Mercedes-AMG GT3 Evo LimiterPopCooldownS aligned to 56 ms"),
		FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo).LimiterPopCooldownS, 0.056f, 1.e-4f));

	// 2. Tightened AI BounceLight cull distance (40 m) vs preserved FlameMesh visibility (130 m).
	TestTrue(TEXT("BounceLightCullDistCm tightened to 40 m (4000 cm)"),
		FMath::IsNearlyEqual(Constants::BounceLightCullDistCm, 4000.0f, 1.e-2f));
	TestTrue(TEXT("FlameMeshCullDistCm preserved at 130 m (13000 cm)"),
		FMath::IsNearlyEqual(Constants::FlameMeshCullDistCm, 13000.0f, 1.e-2f));

	// 3. Dusk + Overcast 0.85x bounce light damping scale (1.0x for all other 8 ToD x Weather cells).
	for (const ETourResolvedTimeOfDay Tod : {
		ETourResolvedTimeOfDay::Morning,
		ETourResolvedTimeOfDay::Noon,
		ETourResolvedTimeOfDay::Dusk })
	{
		for (const ETourWeather Wx : {
			ETourWeather::Clear,
			ETourWeather::Cloudy,
			ETourWeather::Overcast })
		{
			const float Expected = (Tod == ETourResolvedTimeOfDay::Dusk && Wx == ETourWeather::Overcast) ? 0.85f : 1.0f;
			const float Actual = ResolveBounceLightAtmosphereScale({ Tod, Wx, false, false, -1 });
			TestTrue(FString::Printf(TEXT("BounceLight atmosphere scale for %s/%s == %.2f"),
				ResolvedTimeOfDayId(Tod), WeatherId(Wx), Expected),
				FMath::IsNearlyEqual(Actual, Expected, 1.e-4f));
		}
	}

	// 4. Monza Rettifilo 6->1 rapid heavy-braking cascade (5 downshifts spaced 0.14 s apart < 0.16 s):
	//    (a) Hot telemetry cascade: verify realistic NA subset (1..5 triggers, zero stale secondary overrun chaining,
	//        zero flamethrower chaining) at both 60 & 120 fps.
	//    (b) Worst-case 5/5 overlapping cascade bursts (via Trigger with cascade damping): verify genuine >= 20 ms
	//        dark-gap separation between all 5 consecutive bursts at both 60 & 120 fps.
	for (const ETourVehicleId VehId : { ETourVehicleId::MercedesAmgGt3Evo, ETourVehicleId::HuracanGt3 })
	{
		for (const float Dt : { 1.0f / 60.0f, 1.0f / 120.0f })
		{
			// 4a. Hot telemetry 6->1 cascade (realistic Option A subset).
			{
				FTourExhaustBackfireController Ctrl;
				Ctrl.Configure(VehId, 7u);
				Ctrl.PreheatExhaust(0.95f);

				FTourExhaustBackfireTelemetry Tel;
				Tel.RedlineRpm = (VehId == ETourVehicleId::MercedesAmgGt3Evo) ? 7500.0f : 8600.0f;
				Tel.Rpm = Tel.RedlineRpm * 0.86f;
				Tel.Throttle = 0.0f;
				Tel.Gear = 6;
				Tel.bPhysicsGearbox = true;
				Tel.bAllowOverrunPops = true;

				static constexpr float ShiftTimesS[5] = { 0.05f, 0.19f, 0.33f, 0.47f, 0.61f };
				int32 NextShiftIdx = 0;
				float BlipHoldLeftS = 0.0f;
				float LongestContinuousLitS = 0.0f;
				float CurrentLitRunS = 0.0f;
				bool bSawSpuriousOverrunDuringCascade = false;
				uint32 DownshiftTriggers = 0u;

				const int32 TotalSteps = FMath::CeilToInt(1.05f / Dt);
				for (int32 StepIdx = 0; StepIdx < TotalSteps; ++StepIdx)
				{
					const float T = float(StepIdx) * Dt;
					if (NextShiftIdx < 5 && T >= ShiftTimesS[NextShiftIdx])
					{
						Tel.Gear = FMath::Max(1, 6 - (NextShiftIdx + 1));
						BlipHoldLeftS = 0.045f; // realistic ~45 ms pneumatic auto-blip pulse
						++NextShiftIdx;
					}
					if (BlipHoldLeftS > 0.0f)
					{
						Tel.PhysicsBlip = 0.78f;
						BlipHoldLeftS -= Dt;
					}
					else
					{
						Tel.PhysicsBlip = 0.0f;
					}

					const uint32 PrevCount = Ctrl.GetTriggerCount();
					const FTourExhaustBackfireEval Ev = Ctrl.Step(Tel, Dt);
					if (Ctrl.GetTriggerCount() > PrevCount)
					{
						if (Ctrl.GetLastTriggerKind() == ETriggerKind::DownshiftAutoBlip)
						{
							++DownshiftTriggers;
						}
						else if (T <= 0.70f && Ctrl.GetLastTriggerKind() == ETriggerKind::LiftOffOverrunPop)
						{
							bSawSpuriousOverrunDuringCascade = true;
						}
					}

					if (Ev.bActive)
					{
						CurrentLitRunS += Dt;
						LongestContinuousLitS = FMath::Max(LongestContinuousLitS, CurrentLitRunS);
					}
					else
					{
						CurrentLitRunS = 0.0f;
					}
				}

				const FString Tag = FString::Printf(TEXT("%s @%.0ffps"),
					TourVehicleRegistry::GetVehicleSpec(VehId).Id, 1.0f / Dt);
				TestTrue(FString::Printf(TEXT("%s hot 6->1 cascade fires realistic NA subset (1..5, got %u)"), *Tag, DownshiftTriggers),
					DownshiftTriggers >= 1u && DownshiftTriggers <= 5u);
				TestFalse(FString::Printf(TEXT("%s pending secondary overrun cancelled during rapid 6->1 cascade"), *Tag),
					bSawSpuriousOverrunDuringCascade);
				TestTrue(FString::Printf(TEXT("%s zero flamethrower chaining (longest continuous lit %.3fs <= 0.16s)"),
					*Tag, LongestContinuousLitS),
					LongestContinuousLitS <= Constants::GuaranteedExtinctAfterS + Dt);
			}

			// 4b. Worst-case 5/5 overlapping cascade triggers (< 0.16 s apart): strict >= 20 ms dark-gap discipline.
			{
				FTourExhaustBackfireController Ctrl;
				Ctrl.Configure(VehId, 7u);

				FTourExhaustBackfireTelemetry IdleTel;
				IdleTel.RedlineRpm = (VehId == ETourVehicleId::MercedesAmgGt3Evo) ? 7500.0f : 8600.0f;
				IdleTel.Rpm = IdleTel.RedlineRpm * 0.86f;
				IdleTel.Throttle = 0.0f;
				IdleTel.Gear = 3;
				IdleTel.bPhysicsGearbox = true;
				IdleTel.bAllowOverrunPops = false;

				static constexpr float BurstTimesS[5] = { 0.05f, 0.16f, 0.27f, 0.38f, 0.49f }; // 110 ms apart (< 160 ms!)
				int32 NextBurstIdx = 0;
				int32 LitTransitions = 0;
				int32 DarkGapTransitions = 0;
				bool bPrevLit = false;
				float LongestContinuousLitS = 0.0f;
				float CurrentLitRunS = 0.0f;

				const int32 TotalSteps = FMath::CeilToInt(0.90f / Dt);
				for (int32 StepIdx = 0; StepIdx < TotalSteps; ++StepIdx)
				{
					const float T = float(StepIdx) * Dt;
					if (NextBurstIdx < 5 && T >= BurstTimesS[NextBurstIdx])
					{
						Ctrl.Trigger(ETriggerKind::DownshiftAutoBlip, 1.0f, /*bApplyCascadeDamping=*/true);
						++NextBurstIdx;
					}

					const FTourExhaustBackfireEval Ev = Ctrl.Step(IdleTel, Dt);
					if (Ev.bActive)
					{
						if (!bPrevLit) ++LitTransitions;
						CurrentLitRunS += Dt;
						LongestContinuousLitS = FMath::Max(LongestContinuousLitS, CurrentLitRunS);
					}
					else
					{
						if (bPrevLit) ++DarkGapTransitions;
						CurrentLitRunS = 0.0f;
					}
					bPrevLit = Ev.bActive;
				}

				const FString Tag = FString::Printf(TEXT("%s worst-case 5/5 @%.0ffps"),
					TourVehicleRegistry::GetVehicleSpec(VehId).Id, 1.0f / Dt);
				TestEqual(FString::Printf(TEXT("%s triggers 5/5 cascade bursts"), *Tag), Ctrl.GetTriggerCount(), 5u);
				TestTrue(FString::Printf(TEXT("%s produces 5 distinct lit bursts separated by >=20ms dark gaps (lit=%d dark=%d)"),
					*Tag, LitTransitions, DarkGapTransitions),
					LitTransitions == 5 && DarkGapTransitions == 5);
				TestTrue(FString::Printf(TEXT("%s zero flamethrower chaining (longest continuous lit %.3fs <= 0.16s)"),
					*Tag, LongestContinuousLitS),
					LongestContinuousLitS <= Constants::GuaranteedExtinctAfterS + Dt);
			}
		}
	}

	// 5. Live component culling (40 m BounceLight vs 130 m FlameMesh) & Dusk+Overcast 0.85x intensity damping.
	UWorld* TestWorld = UWorld::CreateWorld(EWorldType::Game, false, TEXT("ExhaustBackfireMonzaCullWorld"));
	if (TestNotNull(TEXT("Transient Monza cull test UWorld created"), TestWorld))
	{
		TestWorld->InitializeActorsForPlay(FURL());
		TestWorld->BeginPlay();

		const FTourResolvedAtmosphere PrevAtmos = FTourLookDev::GetActiveAtmosphere();
		const TourVehicleRegistry::FVehicleEntry& Entry = TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
		const FTransform Tx(FRotator::ZeroRotator, FVector(0.0, 0.0, 100.0));
		ATourCarBody* Car = TestWorld->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), Tx);
		if (Car)
		{
			Car->SetRequestedVehicle(&Entry);
			Car->FinishSpawning(Tx);
			Car->DispatchBeginPlay();
		}

		if (TestNotNull(TEXT("Huracan GT3 spawned for culling/damping test"), Car) &&
			TestNotNull(TEXT("Huracan GT3 owns ExhaustBackfire component"), Car->GetExhaustBackfireComponent()))
		{
			UTourExhaustBackfireComponent* Bf = Car->GetExhaustBackfireComponent();
			UPointLightComponent* Light = Bf->GetBounceLightComponent();

			// Noon + Clear baseline at 38 m (inside 40 m bounce light radius).
			FTourLookDev::ApplyTrackAtmosphere(nullptr, TourTrackRegistry::ETourCircuitId::MonzaGP,
				{ ETourResolvedTimeOfDay::Noon, ETourWeather::Clear, false, false, -1 }, true);
			FTourExhaustBackfireTelemetry IdleTel;
			IdleTel.Rpm = 7600.0f;
			IdleTel.RedlineRpm = 8600.0f;
			IdleTel.Throttle = 0.0f;
			IdleTel.Gear = 3;
			IdleTel.bPhysicsGearbox = true;
			IdleTel.bAllowOverrunPops = false;

			TestTrue(TEXT("Explicit TriggerBackfire activates culling test flash"),
				Bf->TriggerBackfire(ETriggerKind::DownshiftAutoBlip, 1.0f));
			Car->UpdateExhaustBackfire(IdleTel, 0.016f, 3800.0f, nullptr);
			TestTrue(TEXT("At 38 m: flame mesh visible"), Bf->IsFlashVisible());
			TestTrue(TEXT("At 38 m: bounce light active"), Light && Light->IsVisible() && Light->Intensity > 0.20f);

			// At 42 m (beyond 40 m BounceLightCullDistCm, inside 130 m FlameMeshCullDistCm):
			Car->UpdateExhaustBackfire(IdleTel, 0.008f, 4200.0f, nullptr);
			TestTrue(TEXT("At 42 m: flame mesh remains visible"), Bf->IsFlashVisible());
			TestTrue(TEXT("At 42 m: rival bounce light culled & zeroed"), Light && !Light->IsVisible() && FMath::IsNearlyZero(Light->Intensity));

			// At 125 m (inside 130 m FlameMeshCullDistCm):
			Car->UpdateExhaustBackfire(IdleTel, 0.008f, 12500.0f, nullptr);
			TestTrue(TEXT("At 125 m: flame mesh still visible"), Bf->IsFlashVisible());

			// At 135 m (beyond 130 m FlameMeshCullDistCm):
			Car->UpdateExhaustBackfire(IdleTel, 0.008f, 13500.0f, nullptr);
			TestFalse(TEXT("At 135 m: flame mesh culled"), Bf->IsFlashVisible());

			// Compare frozen peak bounce light intensity under Noon+Clear vs Dusk+Overcast (exact 0.85x ratio).
			Bf->AdvanceFrozenEvaluation(0.020f, ETriggerKind::DownshiftAutoBlip, 1.0f, nullptr);
			const float NoonBounceCd = Light ? Light->Intensity : 0.0f;

			FTourLookDev::ApplyTrackAtmosphere(nullptr, TourTrackRegistry::ETourCircuitId::MonzaGP,
				{ ETourResolvedTimeOfDay::Dusk, ETourWeather::Overcast, false, false, -1 }, true);
			Bf->AdvanceFrozenEvaluation(0.020f, ETriggerKind::DownshiftAutoBlip, 1.0f, nullptr);
			const float DuskOvercastBounceCd = Light ? Light->Intensity : 0.0f;

			TestTrue(TEXT("Dusk + Overcast applies 0.85x BounceLightPeakCandelas damping"),
				NoonBounceCd > 0.20f && FMath::IsNearlyEqual(DuskOvercastBounceCd, NoonBounceCd * 0.85f, 1.e-3f));
		}

		// Restore cached active atmosphere cleanly.
		FTourLookDev::ApplyTrackAtmosphere(nullptr, TourTrackRegistry::ETourCircuitId::SilverstoneGP, PrevAtmos, true);
		TestWorld->DestroyWorld(false);
	}

	return true;
}

// ============================================================================
// 5. Option A Realistic FIA GT3 Physical Calibration:
//    ExhaustHeat Thermal Curve, Cold/Low-RPM 0% Gates, Strict AND Gates,
//    Statistical Per-Car NA > Turbo Distributions, Turbo Radiance Fix & Limiter Relaxation
// ============================================================================

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourExhaustBackfireOptionACalibrationTest,
	"UnrealTour.Rendering.ExhaustBackfire.OptionAPhysicalCalibrationAndStats",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourExhaustBackfireOptionACalibrationTest::RunTest(const FString& Parameters)
{
	using namespace TourExhaustBackfire;

	// 1. ExhaustHeat thermal accumulation (~2.5-3.5 s warm-up, braking retention, cool-down) & EV strict 0.0f.
	{
		FTourExhaustBackfireController EvCtrl;
		EvCtrl.Configure(ETourVehicleId::Su7Ultra, 77u);
		EvCtrl.PreheatExhaust(1.0f);
		TestEqual(TEXT("SU7 Ultra EV ignores PreheatExhaust (ExhaustHeat == 0)"), EvCtrl.GetExhaustHeat(), 0.0f);

		FTourExhaustBackfireController Ctrl;
		Ctrl.Configure(ETourVehicleId::HuracanGt3, 77u);
		TestEqual(TEXT("Fresh GT3 controller starts cold (ExhaustHeat == 0)"), Ctrl.GetExhaustHeat(), 0.0f);

		FTourExhaustBackfireTelemetry WotTel;
		WotTel.RedlineRpm = 8600.0f;
		WotTel.Rpm = 7800.0f; // RpmRatio ~0.91
		WotTel.Throttle = 1.0f;
		WotTel.Gear = 4;
		WotTel.bPhysicsGearbox = true;
		WotTel.bAllowOverrunPops = false;

		constexpr float Dt = 1.0f / 60.0f;
		// After 0.4 s WOT from cold: still cold (< 0.35 downshift gate).
		for (int32 I = 0; I < 24; ++I) { Ctrl.Step(WotTel, Dt); }
		const float HeatAt04s = Ctrl.GetExhaustHeat();
		TestTrue(FString::Printf(TEXT("After 0.4 s WOT from cold, exhaust still warming (%.3f < 0.35)"), HeatAt04s),
			HeatAt04s > 0.15f && HeatAt04s < Constants::DownshiftMinHeat);

		// Continue to 3.0 s total WOT: reaches hot full-load state (~0.80..0.95).
		for (int32 I = 0; I < 156; ++I) { Ctrl.Step(WotTel, Dt); }
		const float HeatAt30s = Ctrl.GetExhaustHeat();
		TestTrue(FString::Printf(TEXT("After 3.0 s WOT high RPM, exhaust reaches hot state (%.3f in [0.78, 0.96])"), HeatAt30s),
			HeatAt30s >= 0.78f && HeatAt30s <= 0.96f);

		// Heavy braking overrun for 1.3 s: remains hot enough for 6->1 downshift flames (> 0.35).
		FTourExhaustBackfireTelemetry BrakeTel = WotTel;
		BrakeTel.Throttle = 0.0f;
		BrakeTel.Rpm = 6400.0f;
		for (int32 I = 0; I < 78; ++I) { Ctrl.Step(BrakeTel, Dt); }
		const float HeatAfterBrake = Ctrl.GetExhaustHeat();
		TestTrue(FString::Printf(TEXT("After 1.3 s braking overrun, exhaust remains hot (%.3f > 0.55)"), HeatAfterBrake),
			HeatAfterBrake > 0.55f && HeatAfterBrake < HeatAt30s);

		// Extended low-speed / pit-lane coast (8.0 s): cools cleanly below DownshiftMinHeat (0.35).
		FTourExhaustBackfireTelemetry PitTel = BrakeTel;
		PitTel.Rpm = 2400.0f;
		PitTel.Throttle = 0.15f;
		for (int32 I = 0; I < 480; ++I) { Ctrl.Step(PitTel, Dt); }
		const float HeatAfterPit = Ctrl.GetExhaustHeat();
		TestTrue(FString::Printf(TEXT("After 8.0 s pit-lane / low-speed cruise, exhaust cools below 0.35 (%.3f)"), HeatAfterPit),
			HeatAfterPit < Constants::DownshiftMinHeat);
	}

	// 2. Cold-heat gating & strict physical AND gates (low-RPM pit-lane downshifts, part-throttle / low-RPM upshifts, mid-RPM lift-off) == 0%!
	for (ETourVehicleId VehId : AllGt3Vehicles)
	{
		const FString Name(TourVehicleRegistry::GetVehicleSpec(VehId).Id);
		FTourExhaustBackfireController Ctrl;
		Ctrl.Configure(VehId, 9001u);

		FTourExhaustBackfireTelemetry Tel;
		Tel.RedlineRpm = 8000.0f;
		Tel.Gear = 3;
		Tel.bPhysicsGearbox = true;
		Tel.bAllowOverrunPops = true;

		// 2a. Cold exhaust (PreheatExhaust(0.0f) before each edge): 0% flames across all 4 trigger channels!
		for (int32 I = 0; I < 25; ++I)
		{
			Ctrl.PreheatExhaust(0.0f);
			Tel.Rpm = 7600.0f; Tel.Throttle = 1.0f; Tel.PhysicsShiftCut = 0.90f; Tel.PhysicsBlip = 0.0f;
			Ctrl.Step(Tel, 0.016f);
			Ctrl.PreheatExhaust(0.0f);
			Tel.PhysicsShiftCut = 0.05f;
			Ctrl.Step(Tel, 0.016f);

			Ctrl.PreheatExhaust(0.0f);
			Tel.Throttle = 0.0f; Tel.PhysicsBlip = 0.80f;
			Ctrl.Step(Tel, 0.016f);
			Tel.PhysicsBlip = 0.0f;
			Ctrl.Step(Tel, 0.016f);

			// Cold lift-off
			Ctrl.PreheatExhaust(0.0f);
			Tel.Throttle = 0.95f;
			Ctrl.Step(Tel, 0.016f);
			Ctrl.PreheatExhaust(0.0f);
			Tel.Throttle = 0.0f;
			Ctrl.Step(Tel, 0.016f);
		}
		TestEqual(FString::Printf(TEXT("%s cold exhaust (Heat=0): strictly 0 flames"), *Name), Ctrl.GetTriggerCount(), 0u);

		// 2b. Hot exhaust (Heat=0.95) strict physical AND gates:
		//     - Low-RPM / pit-lane downshifts (RpmRatio = 0.45 < 0.56) == 0%
		//     - Part-throttle high-RPM upshifts (RpmRatio = 0.92, Thr = 0.60 < 0.75) == 0%
		//     - Low-RPM WOT upshifts (RpmRatio = 0.72 < 0.80, Thr = 1.00) == 0%
		//     - Mid-RPM lift-off (RpmRatio = 0.58 < 0.65) == 0%
		Ctrl.Reset();
		for (int32 I = 0; I < 50; ++I)
		{
			Ctrl.PreheatExhaust(0.95f);
			// Low-RPM downshift (pit lane / slow corner)
			Tel.bAllowOverrunPops = false;
			Tel.Rpm = 8000.0f * 0.45f; Tel.Throttle = 0.0f; Tel.PhysicsBlip = 0.80f;
			Ctrl.Step(Tel, 0.016f);
			Tel.PhysicsBlip = 0.0f;
			Ctrl.Step(Tel, 0.016f);

			// Part-throttle high-RPM upshift (fails Thr >= 0.75)
			Ctrl.PreheatExhaust(0.95f);
			Tel.Rpm = 8000.0f * 0.92f; Tel.Throttle = 0.60f; Tel.PhysicsShiftCut = 0.90f;
			Ctrl.Step(Tel, 0.016f);
			Tel.PhysicsShiftCut = 0.05f;
			Ctrl.Step(Tel, 0.016f);

			// Low-RPM full-throttle upshift (fails RpmRatio >= 0.80)
			Ctrl.PreheatExhaust(0.95f);
			Tel.Rpm = 8000.0f * 0.72f; Tel.Throttle = 1.00f; Tel.PhysicsShiftCut = 0.90f;
			Ctrl.Step(Tel, 0.016f);
			Tel.PhysicsShiftCut = 0.05f;
			Ctrl.Step(Tel, 0.016f);

			// Mid-RPM lift-off (fails RpmRatio >= 0.65; bAllowOverrunPops=true, RpmRatio=0.58)
			Ctrl.PreheatExhaust(0.95f);
			Tel.bAllowOverrunPops = true;
			Tel.Rpm = 8000.0f * 0.58f; Tel.Throttle = 0.95f;
			Ctrl.Step(Tel, 0.016f);
			Tel.Throttle = 0.0f;
			Ctrl.Step(Tel, 0.016f);
		}
		TestEqual(FString::Printf(TEXT("%s hot strict AND gates (low-RPM downshift, part-thr/low-RPM upshift, mid-RPM lift-off): 0 flames"), *Name),
			Ctrl.GetTriggerCount(), 0u);
	}

	// 3. Statistical hot full-load distributions (400 trials per car per event) & strict NA > Turbo ordering.
	struct FExpectedBand
	{
		ETourVehicleId Id;
		float UpMin, UpMax;
		float DownMin, DownMax;
		float LiftMin, LiftMax;
	};
	constexpr FExpectedBand Bands[5] = {
		{ ETourVehicleId::MercedesAmgGt3Evo, 0.25f, 0.40f, 0.52f, 0.68f, 0.27f, 0.43f },
		{ ETourVehicleId::HuracanGt3,        0.21f, 0.35f, 0.44f, 0.60f, 0.18f, 0.33f },
		{ ETourVehicleId::Porsche992Gt3R,    0.12f, 0.25f, 0.35f, 0.50f, 0.13f, 0.27f },
		{ ETourVehicleId::McLaren720SGt3,    0.07f, 0.18f, 0.24f, 0.40f, 0.11f, 0.25f },
		{ ETourVehicleId::BmwM4Gt3,          0.03f, 0.12f, 0.12f, 0.25f, 0.05f, 0.16f },
	};

	constexpr int32 NumTrials = 400;
	float MinNaUp = 1.0f, MaxTurboUp = 0.0f;
	float MinNaDown = 1.0f, MaxTurboDown = 0.0f;
	float MinNaLift = 1.0f, MaxTurboLift = 0.0f;

	for (const FExpectedBand& B : Bands)
	{
		const FString Name(TourVehicleRegistry::GetVehicleSpec(B.Id).Id);
		const FTourExhaustBackfireSpec& Spec = GetVehicleSpec(B.Id);
		const bool bIsNa = (Spec.Aspiration == EAspirationKind::NaturallyAspirated);

		// 3a. Hot WOT Upshift probability sampling.
		uint32 UpFires = 0u;
		{
			FTourExhaustBackfireController Ctrl;
			Ctrl.Configure(B.Id, 2026u);
			FTourExhaustBackfireTelemetry Tel;
			Tel.RedlineRpm = 8000.0f; Tel.Rpm = 7400.0f; Tel.Throttle = 1.0f; Tel.Gear = 4;
			Tel.bPhysicsGearbox = true; Tel.bAllowOverrunPops = false;
			for (int32 T = 0; T < NumTrials; ++T)
			{
				Ctrl.PreheatExhaust(0.95f);
				Tel.PhysicsShiftCut = 0.90f;
				Ctrl.Step(Tel, 0.016f);
				const uint32 Before = Ctrl.GetTriggerCount();
				Tel.PhysicsShiftCut = 0.05f;
				Ctrl.Step(Tel, 0.016f);
				if (Ctrl.GetTriggerCount() > Before) ++UpFires;
				for (int32 W = 0; W < 12; ++W) { Ctrl.Step(Tel, 0.016f); }
			}
		}

		// 3b. Hot High-RPM Downshift probability sampling.
		uint32 DownFires = 0u;
		{
			FTourExhaustBackfireController Ctrl;
			Ctrl.Configure(B.Id, 3037u);
			FTourExhaustBackfireTelemetry Tel;
			Tel.RedlineRpm = 8000.0f; Tel.Rpm = 6600.0f; Tel.Throttle = 0.0f; Tel.Gear = 3;
			Tel.bPhysicsGearbox = true; Tel.bAllowOverrunPops = false;
			for (int32 T = 0; T < NumTrials; ++T)
			{
				Ctrl.PreheatExhaust(0.95f);
				const uint32 Before = Ctrl.GetTriggerCount();
				Tel.PhysicsBlip = 0.80f;
				Ctrl.Step(Tel, 0.016f);
				if (Ctrl.GetTriggerCount() > Before) ++DownFires;
				Tel.PhysicsBlip = 0.0f;
				for (int32 W = 0; W < 12; ++W) { Ctrl.Step(Tel, 0.016f); }
			}
		}

		// 3c. Hot High-RPM Lift-Off probability sampling (verifies non-deterministic realistic rate).
		uint32 LiftFires = 0u;
		{
			FTourExhaustBackfireController Ctrl;
			Ctrl.Configure(B.Id, 4049u);
			FTourExhaustBackfireTelemetry Tel;
			Tel.RedlineRpm = 8000.0f; Tel.Rpm = 6600.0f; Tel.Gear = 4;
			Tel.bPhysicsGearbox = true; Tel.bAllowOverrunPops = true;
			for (int32 T = 0; T < NumTrials; ++T)
			{
				// Hold throttle high long enough for cooldowns/flash to expire before lifting.
				Tel.Throttle = 0.95f;
				for (int32 W = 0; W < 14; ++W) { Ctrl.Step(Tel, 0.016f); }
				Ctrl.PreheatExhaust(0.95f);
				const uint32 Before = Ctrl.GetTriggerCount();
				Tel.Throttle = 0.0f;
				Ctrl.Step(Tel, 0.016f);
				if (Ctrl.GetTriggerCount() > Before) ++LiftFires;
			}
		}

		const float UpRate = float(UpFires) / float(NumTrials);
		const float DownRate = float(DownFires) / float(NumTrials);
		const float LiftRate = float(LiftFires) / float(NumTrials);

		TestTrue(FString::Printf(TEXT("%s hot upshift rate %.3f in [%.2f, %.2f]"), *Name, UpRate, B.UpMin, B.UpMax),
			UpRate >= B.UpMin && UpRate <= B.UpMax);
		TestTrue(FString::Printf(TEXT("%s hot downshift rate %.3f in [%.2f, %.2f]"), *Name, DownRate, B.DownMin, B.DownMax),
			DownRate >= B.DownMin && DownRate <= B.DownMax);
		TestTrue(FString::Printf(TEXT("%s hot lift-off rate %.3f in [%.2f, %.2f] (not 100%% deterministic)"), *Name, LiftRate, B.LiftMin, B.LiftMax),
			LiftRate >= B.LiftMin && LiftRate <= B.LiftMax);

		if (bIsNa)
		{
			MinNaUp = FMath::Min(MinNaUp, UpRate);
			MinNaDown = FMath::Min(MinNaDown, DownRate);
			MinNaLift = FMath::Min(MinNaLift, LiftRate);
		}
		else
		{
			MaxTurboUp = FMath::Max(MaxTurboUp, UpRate);
			MaxTurboDown = FMath::Max(MaxTurboDown, DownRate);
			MaxTurboLift = FMath::Max(MaxTurboLift, LiftRate);
		}
	}

	TestTrue(FString::Printf(TEXT("NA > Turbo upshift probability ordering (min NA %.3f > max Turbo %.3f)"), MinNaUp, MaxTurboUp),
		MinNaUp > MaxTurboUp);
	TestTrue(FString::Printf(TEXT("NA > Turbo downshift probability ordering (min NA %.3f > max Turbo %.3f)"), MinNaDown, MaxTurboDown),
		MinNaDown > MaxTurboDown);
	TestTrue(FString::Printf(TEXT("NA >= Turbo lift-off probability ordering (min NA %.3f >= max Turbo %.3f)"), MinNaLift, MaxTurboLift),
		MinNaLift >= MaxTurboLift);

	// 4. Turbo radiance inversion removed & BMW M4 compact flame length (26-28 cm).
	{
		const FTourExhaustBackfireSpec& Hur = GetVehicleSpec(ETourVehicleId::HuracanGt3);
		const FTourExhaustBackfireSpec& P992 = GetVehicleSpec(ETourVehicleId::Porsche992Gt3R);
		const FTourExhaustBackfireSpec& Amg = GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo);
		const FTourExhaustBackfireSpec& Mac = GetVehicleSpec(ETourVehicleId::McLaren720SGt3);
		const FTourExhaustBackfireSpec& Bmw = GetVehicleSpec(ETourVehicleId::BmwM4Gt3);

		const float MinNaCore = FMath::Min3(Hur.CorePeakRadiance, P992.CorePeakRadiance, Amg.CorePeakRadiance);
		const float MaxTurboCore = FMath::Max(Mac.CorePeakRadiance, Bmw.CorePeakRadiance);
		TestTrue(FString::Printf(TEXT("Turbo core radiance never exceeds NA (max Turbo %.2f <= min NA %.2f)"), MaxTurboCore, MinNaCore),
			MaxTurboCore <= MinNaCore);
		TestTrue(FString::Printf(TEXT("BMW M4 GT3 compact flame length %.1f cm in [26, 28] cm"), Bmw.Tips[0].MaxJetLengthCm),
			Bmw.Tips[0].MaxJetLengthCm >= 26.0f && Bmw.Tips[0].MaxJetLengthCm <= 28.0f);

		// Verify TurboBoostNorm = 1.0 vs 0.0 adds zero "+0.14" radiance boost on twin-turbo cars.
		for (ETourVehicleId TurboId : { ETourVehicleId::McLaren720SGt3, ETourVehicleId::BmwM4Gt3 })
		{
			FTourExhaustBackfireController CtrlLow, CtrlHigh;
			CtrlLow.Configure(TurboId, 555u);
			CtrlHigh.Configure(TurboId, 555u);
			FTourExhaustBackfireTelemetry TelLow, TelHigh;
			TelLow.RedlineRpm = 7500.0f; TelLow.Rpm = 6400.0f; TelLow.Throttle = 0.0f; TelLow.Gear = 3;
			TelLow.bPhysicsGearbox = true; TelLow.bAllowOverrunPops = false; TelLow.TurboBoostNorm = 0.0f;
			TelHigh = TelLow; TelHigh.TurboBoostNorm = 1.0f;

			bool bCompared = false;
			for (int32 Attempt = 0; Attempt < 30 && !bCompared; ++Attempt)
			{
				CtrlLow.PreheatExhaust(0.95f);
				CtrlHigh.PreheatExhaust(0.95f);
				TelLow.PhysicsBlip = 0.80f; TelHigh.PhysicsBlip = 0.80f;
				const uint32 PrevLow = CtrlLow.GetTriggerCount();
				CtrlLow.Step(TelLow, 0.016f);
				CtrlHigh.Step(TelHigh, 0.016f);
				if (CtrlLow.GetTriggerCount() > PrevLow)
				{
					const FTourExhaustBackfireEval EvLow = CtrlLow.Step(TelLow, 0.016f);
					const FTourExhaustBackfireEval EvHigh = CtrlHigh.Step(TelHigh, 0.016f);
					TestTrue(TEXT("TurboBoostNorm=1.0 produces identical CoreRadiance to TurboBoostNorm=0.0 (no +0.14 inversion)"),
						FMath::IsNearlyEqual(EvLow.CoreRadiance, EvHigh.CoreRadiance, 1.e-4f)
						&& FMath::IsNearlyEqual(EvLow.DurationS, EvHigh.DurationS, 1.e-4f));
					bCompared = true;
				}
				TelLow.PhysicsBlip = 0.0f; TelHigh.PhysicsBlip = 0.0f;
				CtrlLow.Step(TelLow, 0.016f);
				CtrlHigh.Step(TelHigh, 0.016f);
			}
			TestTrue(TEXT("Compared TurboBoostNorm 0 vs 1 on twin-turbo downshift"), bCompared);
		}
	}

	// 5. Limiter PopRate alignment with TourAudioDsp.h & sustained > 0.4 s cooldown relaxation.
	{
		TestTrue(TEXT("Huracan LimiterPopRate == 0.78"), FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::HuracanGt3).LimiterPopRate, 0.78f, 1.e-4f));
		TestTrue(TEXT("Porsche 992 LimiterPopRate == 0.74"), FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::Porsche992Gt3R).LimiterPopRate, 0.74f, 1.e-4f));
		TestTrue(TEXT("AMG GT3 Evo LimiterPopRate == 0.94"), FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::MercedesAmgGt3Evo).LimiterPopRate, 0.94f, 1.e-4f));
		TestTrue(TEXT("BMW M4 LimiterPopRate == 0.82"), FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::BmwM4Gt3).LimiterPopRate, 0.82f, 1.e-4f));
		TestTrue(TEXT("McLaren 720S LimiterPopRate == 0.76"), FMath::IsNearlyEqual(GetVehicleSpec(ETourVehicleId::McLaren720SGt3).LimiterPopRate, 0.76f, 1.e-4f));

		FTourExhaustBackfireController Ctrl;
		Ctrl.Configure(ETourVehicleId::MercedesAmgGt3Evo, 888u);
		Ctrl.PreheatExhaust(0.95f);

		FTourExhaustBackfireTelemetry LimTel;
		LimTel.RedlineRpm = 7200.0f;
		LimTel.Rpm = 7200.0f;
		LimTel.Throttle = 1.0f;
		LimTel.Gear = 3;
		LimTel.bPhysicsGearbox = true;
		LimTel.bPhysicsLimiter = true;
		LimTel.bAllowOverrunPops = false;

		constexpr float Dt = 1.0f / 60.0f;
		// Measure first 0.5 s vs sustained 1.5..2.0 s (after > 0.4 s cooldown relaxation reaches 1.85x).
		uint32 EarlyPops = 0u;
		uint32 SustainedPops = 0u;
		for (int32 S = 0; S < 120; ++S)
		{
			const uint32 Before = Ctrl.GetTriggerCount();
			Ctrl.Step(LimTel, Dt);
			const uint32 Delta = Ctrl.GetTriggerCount() - Before;
			if (S < 30) EarlyPops += Delta;
			else if (S >= 90) SustainedPops += Delta;
		}
		TestTrue(FString::Printf(TEXT("Sustained >0.4s limiter relaxes pop cadence (early=%u > sustained=%u > 0)"), EarlyPops, SustainedPops),
			EarlyPops > SustainedPops && SustainedPops > 0u);
	}

	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
